/* SPDX-License-Identifier: GPL-2.0-only */
#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "histb-vdec-rv.h"

struct cv200_rv_bits {
	const u8 *data;
	u32 pos, end;
	int error;
};

static u32 cv200_rv_get(struct cv200_rv_bits *b, unsigned int n)
{
	u32 value = 0;

	if (b->error || n > b->end - b->pos) {
		b->error = 1;
		return 0;
	}
	while (n--) {
		value = (value << 1) |
			((b->data[b->pos >> 3] >> (7 - (b->pos & 7))) & 1);
		b->pos++;
	}
	return value;
}

static void cv200_rv_word(u8 *slot, unsigned int index, u32 value)
{
	put_unaligned_le32(value, slot + index * sizeof(u32));
}

static bool cv200_rv_valid_size(u32 w, u32 h)
{
	return w >= CV200_RV_MIN_SIZE && w <= 8192 &&
	       h >= CV200_RV_MIN_SIZE && h <= 8192;
}

static bool cv200_rv_same_size(struct cv200_rv_size a, struct cv200_rv_size b)
{
	return a.width == b.width && a.height == b.height;
}

static u32 cv200_rv40_dimension(struct cv200_rv_bits *b, int height)
{
	/* Width index 1 is the FFmpeg visible width; BSP uses 176 (same MBs). */
	static const u16 widths[] = {160, 172, 240, 320, 352, 640, 704, 0};
	static const u16 heights[] = {120, 132, 144, 240, 288, 480, 180, 360, 576, 0};
	u32 index = cv200_rv_get(b, 3), value, part;

	if (height && index >= 6)
		index = (index - 6) * 2 + 6 + cv200_rv_get(b, 1);
	value = height ? heights[index] : widths[index];
	if (value)
		return value;
	do {
		part = cv200_rv_get(b, 8);
		value += part * 4;
		if (value > 8192) {
			b->error = 1;
			return 0;
		}
	} while (part == 255);
	return value;
}

static unsigned int cv200_rv_mba_bits(u32 count)
{
	static const u16 limits[] = {47, 98, 395, 1583, 6335};
	static const u8 widths[] = {6, 7, 9, 11, 13, 14};
	unsigned int i = 0;

	while (i < sizeof(limits) / sizeof(limits[0]) && count - 1 > limits[i])
		i++;
	return widths[i];
}

/* Discard out on failure. prior is the last successfully committed dimensions. */
int cv200_rv_parse(enum cv200_rv_codec codec, const u8 *packet, u32 bytes,
		   struct cv200_rv_size prior, struct cv200_rv_size max,
		   struct cv200_rv_picture *out)
{
	static const u8 pctsz_bits[] = {0, 1, 1, 2, 2, 3, 3, 3, 3};
	struct cv200_rv_size sizes[8];
	u32 prefix, data, start, end, n, count = 0, raw_type = 0, i;

	if (codec != CV200_RV30 && codec != CV200_RV40)
		return -EINVAL;
	prefix = codec == CV200_RV30 ? CV200_RV30_PREFIX : 0;
	if (bytes < prefix + 10 || bytes > CV200_RV_MAX_PACKET)
		return -EINVAL;
	if (prefix) {
		count = packet[0];
		if (!count || count > 8)
			return -EINVAL;
		for (i = 0; i < 8; i++) {
			u32 w = get_unaligned_le32(packet + 1 + i * 8);
			u32 h = get_unaligned_le32(packet + 5 + i * 8);

			if (i < count) {
				if (!cv200_rv_valid_size(w, h))
					return -EINVAL;
				sizes[i] = (struct cv200_rv_size){w, h};
			} else if (w || h) {
				return -EINVAL;
			}
		}
	}
	n = packet[prefix] + 1U;
	data = prefix + 1 + 8 * n;
	if (n > CV200_RV_MAX_SLICES || data >= bytes)
		return -EINVAL;
	for (i = 0; i < n; i++) {
		const u8 *entry = packet + prefix + 1 + 8 * i;
		u32 offset = get_unaligned_le32(entry + 4);

		if (get_unaligned_le32(entry) != 1 || offset >= bytes - data ||
		    (i && data + offset <= out->slice[i - 1].start))
			return -EINVAL;
		out->slice[i].start = data + offset;
	}
	for (i = 0; i < n; i++) {
		struct cv200_rv_slice *s = &out->slice[i];
		struct cv200_rv_bits b;
		u32 type, qp, osv = 0, dblk, tr, pctsz = 0, rtype = 0;
		u32 w, h, mw, mh, mbs, mba;

		start = s->start;
		end = i + 1 < n ? out->slice[i + 1].start : bytes;
		b = (struct cv200_rv_bits){packet + start, 0, (end - start) * 8, 0};
		if (cv200_rv_get(&b, prefix ? 3 : 1))
			return -EINVAL;
		type = cv200_rv_get(&b, 2);
		if (prefix && cv200_rv_get(&b, 1))
			return -EINVAL;
		qp = cv200_rv_get(&b, 5);
		if (!prefix) {
			if (cv200_rv_get(&b, 2))
				return -EINVAL;
			osv = cv200_rv_get(&b, 2);
		}
		dblk = cv200_rv_get(&b, 1);
		tr = cv200_rv_get(&b, 13);
		if (prefix) {
			pctsz = cv200_rv_get(&b, pctsz_bits[count]);
			if (pctsz >= count)
				return -EINVAL;
			w = sizes[pctsz].width;
			h = sizes[pctsz].height;
		} else if (type >= 2 && cv200_rv_get(&b, 1)) {
			w = i ? out->size.width : prior.width;
			h = i ? out->size.height : prior.height;
		} else {
			w = cv200_rv40_dimension(&b, 0);
			h = cv200_rv40_dimension(&b, 1);
		}
		if (b.error || !cv200_rv_valid_size(w, h))
			return -EINVAL;
		if (w > max.width || h > max.height)
			return -EOPNOTSUPP;
		mw = (w + 15) / 16;
		mh = (h + 15) / 16;
		mbs = mw * mh;
		/* MBA syntax tops out at 14 bits, although D5 has wider fields. */
		if (mbs > 16384)
			return -EOPNOTSUPP;
		mba = cv200_rv_get(&b, cv200_rv_mba_bits(mbs));
		if (prefix)
			rtype = cv200_rv_get(&b, 1);
		if (b.error || b.pos >= b.end || b.end - b.pos > 0xffffff ||
		    mba >= mbs || (!i ? mba != 0 : mba <= out->slice[i - 1].mba))
			return -EINVAL;
		if (!i) {
			raw_type = type;
			out->size = (struct cv200_rv_size){w, h};
			out->mb_width = mw;
			out->mb_height = mh;
			out->mb_count = mbs;
			out->type = type < 2 ? CV200_RV_I : type - 1;
			out->forced_i = type == 0;
			out->tr = tr;
			out->dblk = dblk;
			out->pctsz = pctsz;
			out->rtype = rtype;
		} else if (type != raw_type || tr != out->tr || w != out->size.width ||
			   h != out->size.height || pctsz != out->pctsz || rtype != out->rtype) {
			return -EINVAL;
		}
		s->header_bits = b.pos;
		s->residual_bits = b.end - b.pos;
		s->mba = mba;
		s->qp = qp;
		s->osv = osv;
	}
	out->codec = codec;
	out->slices = n;
	out->packet_bytes = bytes;
	return 0;
}

/* p must be an unmodified successful parse result. No state or MMIO writes. */
int cv200_rv_messages(const struct cv200_rv_picture *p,
		      const struct cv200_rv_surfaces *s,
		      u32 packet_dma, u32 avm_dma, u8 *avm, u32 avm_bytes,
		      u32 *stream_base)
{
	u32 needed = (p->slices + 1U) * CV200_RV_SLOT_BYTES, base;
	u32 d17 = s->current_y, d18 = s->current_y, d20 = s->current_pmv;
	u32 ratio0 = s->cached_ratio0, ratio1 = s->cached_ratio1;
	unsigned int i;

	if (!packet_dma || (packet_dma & 15) || !avm_dma || (avm_dma & 15) ||
	    p->packet_bytes - 1 > (u32)-1 - packet_dma ||
	    needed - 1 > (u32)-1 - avm_dma || avm_bytes < needed ||
	    !s->current_y || !s->current_pmv || !s->sed_top || !s->pmv_top ||
	    !s->rcn_top || !s->dblk_top || s->prev_qp > 31 || s->prev_mb0_qp > 31 ||
	    (s->latest.y && s->latest.tr > CV200_RV_TR_MASK) ||
	    (s->earlier.y && s->earlier.tr > CV200_RV_TR_MASK))
		return -EINVAL;
	if (p->type != CV200_RV_I && !s->latest.y)
		return -EINVAL;
	if (s->latest.y) {
		if (!cv200_rv_same_size(s->latest.size, p->size))
			return -EOPNOTSUPP;
		d17 = s->latest.y;
	}
	if (p->type == CV200_RV_B) {
		u32 distance, position;

		if (!s->earlier.y || !s->latest.pmv)
			return -EINVAL;
		if (!cv200_rv_same_size(s->earlier.size, p->size))
			return -EOPNOTSUPP;
		d17 = s->earlier.y;
		d18 = s->latest.y;
		d20 = s->latest.pmv;
		if (p->codec == CV200_RV30 && s->latest.intra) {
			/* RV30 averages the two predictors. The later intra
			 * anchor has no co-located motion vector to scale.
			 */
			ratio0 = ratio1 = BIT(13);
		} else {
			distance = ((u32)s->latest.tr - s->earlier.tr) & CV200_RV_TR_MASK;
			position = ((u32)p->tr - s->earlier.tr) & CV200_RV_TR_MASK;
			if (position > distance)
				position = 0;
			ratio0 = distance ? (position << 14) / distance : 0;
			ratio1 = distance ? ((distance - position) << 14) / distance : 0;
		}
	}
	base = (packet_dma + p->slice[0].start + (p->slice[0].header_bits >> 3)) & ~15U;
	memset(avm, 0, needed);
	cv200_rv_word(avm, 0, p->type);
	cv200_rv_word(avm, 1, (p->mb_width - 1U) | ((p->mb_height - 1U) << 16));
	cv200_rv_word(avm, 2, ratio0 | (ratio1 << 16));
	cv200_rv_word(avm, 4, p->slice[0].qp);
	cv200_rv_word(avm, 5, s->prev_qp);
	cv200_rv_word(avm, 6, s->prev_mb0_qp |
		      ((p->codec == CV200_RV40 && p->mb_count <= 99) << 5));
	cv200_rv_word(avm, 16, s->current_y);
	cv200_rv_word(avm, 17, d17);
	cv200_rv_word(avm, 18, d18);
	cv200_rv_word(avm, 19, s->current_pmv);
	cv200_rv_word(avm, 20, d20);
	cv200_rv_word(avm, 21, s->sed_top);
	cv200_rv_word(avm, 22, s->pmv_top);
	cv200_rv_word(avm, 23, s->rcn_top);
	cv200_rv_word(avm, 24, s->dblk_top);
	cv200_rv_word(avm, 63, avm_dma + CV200_RV_SLOT_BYTES);
	for (i = 0; i < p->slices; i++) {
		const struct cv200_rv_slice *sl = &p->slice[i];
		u8 *slot = avm + (i + 1) * CV200_RV_SLOT_BYTES;
		u32 delta = packet_dma + sl->start + (sl->header_bits >> 3) - base;
		u32 bit_offset = ((delta & 15) << 3) | (sl->header_bits & 7);
		u32 next_mba = i + 1 < p->slices ? p->slice[i + 1].mba : p->mb_count;

		cv200_rv_word(slot, 0, sl->residual_bits | (bit_offset << 24));
		cv200_rv_word(slot, 1, delta & ~15U);
		cv200_rv_word(slot, 4, (p->dblk | (sl->osv << 1) | (sl->qp << 3)) << 16);
		cv200_rv_word(slot, 5, sl->mba | ((next_mba - 1) << 16));
		if (i + 1 < p->slices)
			cv200_rv_word(slot, 63, avm_dma + (i + 2) * CV200_RV_SLOT_BYTES);
	}
	*stream_base = base;
	return 0;
}

/* The V4R3 RealVideo report describes coverage in the UP1/UP2 halfwords. */
bool cv200_rv_report_valid(const struct cv200_rv_picture *p, u32 state,
			   const __le32 *report)
{
	u32 reports = state & GENMASK(16, 0);
	u32 completion = state & ~GENMASK(16, 0);
	u32 covered = 0;
	unsigned int i;

	if ((completion != BIT(17) && completion != (BIT(17) | BIT(18))) ||
	    !reports || reports > CV200_RV_MAX_REPORTS || !p->mb_count)
		return false;

	for (i = 0; i < reports; i++) {
		u32 start = le32_to_cpu(report[4 * i + 1]) & 0xffff;
		u32 end = le32_to_cpu(report[4 * i + 2]) & 0xffff;

		if ((le32_to_cpu(report[4 * i]) & 0xffff) || start != covered ||
		    end < start || end >= p->mb_count)
			return false;
		covered = end + 1;
	}
	return covered == p->mb_count;
}
