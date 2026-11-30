// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C VDH AVS / AVS+ stateless video decoder.
 *
 * Hardware message layout and register programming for AVS / AVS+ decode.
 */

#include <linux/kernel.h>
#include <linux/string.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-vdec.h"

#define GK_AVS_SLICE_MSG_SIZE		256U

struct gk_avs_ref {
	struct gk_vdec_frame_buf *frame;
	const struct gk_vdec_avs_meta *meta;
};

static inline __le32 gk_avs_pack4(u8 b0, u8 b1, u8 b2, u8 b3)
{
	return cpu_to_le32((u32)b0 | ((u32)b1 << 8) |
			   ((u32)b2 << 16) | ((u32)b3 << 24));
}

static inline dma_addr_t gk_avs_frame_dma(struct gk_vdec_frame_buf *fb)
{
	return fb->direct_capture ?
	       vb2_dma_contig_plane_dma_addr(&fb->m2m_buf.vb.vb2_buf, 0) :
	       fb->recon.dma;
}

static inline bool gk_avs_ref_valid(const struct gk_avs_ref *r)
{
	return r->frame && r->meta;
}

static inline u32 gk_avs_ref_distance(const struct gk_avs_ref *r)
{
	return gk_avs_ref_valid(r) ? r->meta->picture_distance : 0U;
}

static inline u32 gk_avs_ref_structure(const struct gk_avs_ref *r)
{
	return (gk_avs_ref_valid(r) &&
		r->meta->picture_structure == V4L2_AVS_PICTURE_STRUCTURE_FRAME) ?
	       3U : 1U;
}

static inline u32 gk_avs_ref_tff(const struct gk_avs_ref *r)
{
	if (!gk_avs_ref_valid(r))
		return 0U;
	if (r->meta->picture_structure == V4L2_AVS_PICTURE_STRUCTURE_FIELD)
		return 1U;
	return r->meta->top_field_first ? 1U : 0U;
}

static inline dma_addr_t gk_avs_ref_tile(const struct gk_avs_ref *r)
{
	return gk_avs_ref_valid(r) ? round_down(gk_avs_frame_dma(r->frame), 16) : 0;
}

static inline u32 gk_avs_wrap_distance(s32 distance)
{
	return (u32)distance & GENMASK(8, 0);
}

static inline u32 gk_avs_scale(u32 num, u32 den)
{
	return num * (den ? 512U / den : 1U);
}

static inline u32 gk_avs_direct_scale(u32 den)
{
	return den ? 16384U / den : 32U;
}

static inline u32 gk_avs_mv_scale(s32 num, s32 den)
{
	return gk_avs_scale(gk_avs_wrap_distance(num),
			    gk_avs_wrap_distance(den)) & GENMASK(17, 0);
}

static void gk_avs_field_direct_config(const struct gk_avs_ref refs[3],
				       u32 r0, u32 direct[8])
{
	unsigned int k;

	if (gk_avs_ref_valid(&refs[1])) {
		for (k = 0; k < 4; k++) {
			const struct gk_avs_ref *r = &refs[1 + k / 2];
			u32 dist, parity = (k + 1U) & 1U;

			if (!gk_avs_ref_valid(r))
				continue;
			dist = gk_avs_wrap_distance((s32)r0 -
						    (s32)(2U * gk_avs_ref_distance(r) + parity));
			direct[k] = gk_avs_direct_scale(dist);
		}
		memcpy(direct + 4, direct, 4 * sizeof(*direct));
		return;
	}

	for (k = 0; k < 4; k++) {
		const struct gk_avs_ref *r = &refs[(k + 1U) / 2];
		u32 dist, parity = k & 1U;

		if (!gk_avs_ref_valid(r))
			continue;
		dist = gk_avs_wrap_distance((s32)(r0 + 1U) -
					    (s32)(2U * gk_avs_ref_distance(r) + parity));
		direct[k + 4] = gk_avs_direct_scale(dist);
	}
}

static void gk_avs_pmv_config(const struct gk_vdec_avs_meta *meta,
			      const struct gk_avs_ref refs[3], u32 words[32])
{
	u32 cur_dist = 2U * meta->picture_distance;
	u32 idx[8] = { };
	u32 mv[32] = { };
	u32 direct[8] = { };
	u32 bblk[8] = { };
	u32 sym[4] = { };
	u32 r0 = 2U * gk_avs_ref_distance(&refs[0]);
	u32 r1 = 2U * gk_avs_ref_distance(&refs[1]);
	s32 num, den;
	unsigned int i, j;

	memset(words, 0, sizeof(u32) * 32);

	if (meta->picture_structure == V4L2_AVS_PICTURE_STRUCTURE_FIELD) {
		unsigned int f, k;

		switch (meta->picture_coding_type) {
		case V4L2_AVS_PICTURE_TYPE_I:
			idx[4] = r0;
			mv[16] = 512;
			break;
		case V4L2_AVS_PICTURE_TYPE_P:
			if (gk_avs_ref_valid(&refs[1]))
				idx[3] = r1;
			idx[2] = idx[3] + 1;
			idx[7] = idx[2];
			idx[1] = r0;
			idx[6] = idx[1];
			idx[0] = r0 + 1;
			idx[5] = idx[0];
			idx[4] = cur_dist;
			for (f = 0; f < 2; f++)
				for (i = 0; i < 4; i++)
					for (j = 0; j < 4; j++) {
						num = (s32)(cur_dist + f) - (s32)idx[4 * f + i];
						den = (s32)(cur_dist + f) - (s32)idx[4 * f + j];
						mv[16 * f + 4 * i + j] = gk_avs_mv_scale(num, den);
					}
			break;
		case V4L2_AVS_PICTURE_TYPE_B:
			if (gk_avs_ref_valid(&refs[1]))
				idx[1] = r1;
			idx[0] = idx[1] + 1;
			idx[4] = idx[0];
			idx[5] = idx[1];
			idx[2] = r0;
			idx[6] = idx[2];
			idx[3] = r0 + 1;
			idx[7] = idx[3];
			for (f = 0; f < 2; f++) {
				for (i = 0; i < 2; i++)
					for (j = 0; j < 2; j++) {
						num = (s32)(cur_dist + f) - (s32)idx[4 * f + i];
						den = (s32)(cur_dist + f) - (s32)idx[4 * f + j];
						mv[8 * f + 2 * i + j] = gk_avs_mv_scale(num, den);
					}
				for (i = 2; i < 4; i++)
					for (j = 2; j < 4; j++) {
						num = (s32)idx[4 * f + i] - (s32)(cur_dist + f);
						den = (s32)idx[4 * f + j] - (s32)(cur_dist + f);
						mv[8 * f + 4 + 2 * (i - 2) + j - 2] =
							gk_avs_mv_scale(num, den);
					}
			}
			gk_avs_field_direct_config(refs, r0, direct);
			for (f = 0; f < 2; f++) {
				u32 pd = cur_dist + f;

				for (k = 0; k < 2; k++) {
					num = (s32)idx[4 * f + 3 - k] - (s32)pd;
					den = (s32)pd - (s32)idx[4 * f + k];
					sym[2 * f + k] = gk_avs_mv_scale(num, den);
				}
			}
			bblk[0] = gk_avs_wrap_distance((s32)cur_dist - (s32)idx[0]);
			bblk[1] = gk_avs_wrap_distance((s32)cur_dist - (s32)idx[1]);
			bblk[2] = gk_avs_wrap_distance((s32)idx[2] - (s32)cur_dist);
			bblk[3] = gk_avs_wrap_distance((s32)idx[3] - (s32)cur_dist);
			bblk[4] = gk_avs_wrap_distance((s32)(cur_dist + 1) - (s32)idx[4]);
			bblk[5] = gk_avs_wrap_distance((s32)(cur_dist + 1) - (s32)idx[5]);
			bblk[6] = gk_avs_wrap_distance((s32)idx[6] - (s32)cur_dist - 1);
			bblk[7] = gk_avs_wrap_distance((s32)idx[7] - (s32)cur_dist - 1);
			break;
		}

		if (meta->picture_coding_type != V4L2_AVS_PICTURE_TYPE_B) {
			memcpy(words, mv, sizeof(mv));
			return;
		}
		for (i = 0; i < 16; i++)
			words[i] = mv[i];
		for (i = 0; i < 8; i++)
			words[16 + i] = direct[i] & GENMASK(14, 0);
		for (i = 0; i < 4; i++)
			words[24 + i] = (bblk[2 * i] & GENMASK(8, 0)) |
					((bblk[2 * i + 1] & GENMASK(8, 0)) << 9);
		for (i = 0; i < 4; i++)
			words[28 + i] = sym[i];
		return;
	}

	if (meta->picture_coding_type == V4L2_AVS_PICTURE_TYPE_P) {
		idx[0] = 2U * gk_avs_ref_distance(&refs[0]);
		idx[1] = 2U * gk_avs_ref_distance(&refs[1]);
		for (i = 0; i < 2; i++) {
			for (j = 0; j < 2; j++) {
				num = (s32)gk_avs_wrap_distance((s32)cur_dist - (s32)idx[i]);
				den = (s32)gk_avs_wrap_distance((s32)cur_dist - (s32)idx[j]);
				words[4 * i + j] = gk_avs_scale(num, den) & GENMASK(17, 0);
			}
		}
		return;
	}

	if (meta->picture_coding_type != V4L2_AVS_PICTURE_TYPE_B)
		return;

	idx[0] = 2U * gk_avs_ref_distance(&refs[1]);
	idx[2] = 2U * gk_avs_ref_distance(&refs[0]);
	num = (s32)gk_avs_wrap_distance((s32)cur_dist - (s32)idx[0]);
	words[0] = gk_avs_scale(num, num) & GENMASK(17, 0);
	num = (s32)gk_avs_wrap_distance((s32)idx[2] - (s32)cur_dist);
	words[4] = gk_avs_scale(num, num) & GENMASK(17, 0);
	for (i = 0; i < 2; i++) {
		u32 fwd_dist;

		if (!gk_avs_ref_valid(&refs[i + 1]))
			continue;
		fwd_dist = 2U * gk_avs_ref_distance(&refs[i + 1]);
		den = (s32)gk_avs_wrap_distance((s32)idx[2] - (s32)fwd_dist);
		words[16 + i] = gk_avs_direct_scale(den) & GENMASK(14, 0);
	}
	words[24] = gk_avs_wrap_distance((s32)cur_dist - (s32)idx[0]);
	words[25] = gk_avs_wrap_distance((s32)idx[2] - (s32)cur_dist);
	if (gk_avs_ref_valid(&refs[1])) {
		num = (s32)gk_avs_wrap_distance((s32)idx[2] - (s32)cur_dist);
		den = (s32)gk_avs_wrap_distance((s32)cur_dist - (s32)idx[0]);
		words[28] = gk_avs_scale(num, den) & GENMASK(17, 0);
	}
}

static void gk_avs_write_wq_matrix(__le32 *pic,
				   const struct v4l2_ctrl_avs_picture *p)
{
	unsigned int row;

	for (row = 0; row < 16; row++)
		pic[64 + row] = cpu_to_le32(0x80808080U);
	if (!(p->flags & V4L2_AVS_PICTURE_FLAG_WEIGHTING_QUANT))
		return;
	for (row = 0; row < 8; row++) {
		const u16 *m = &p->weighting_quant_matrix[row * 8];

		pic[64 + row * 2] = gk_avs_pack4(m[0], m[2], m[4], m[6]);
		pic[65 + row * 2] = gk_avs_pack4(m[1], m[3], m[5], m[7]);
	}
}

static int gk_avs_resolve_ref(struct gk_vdec_ctx *ctx,
			      struct gk_vdec_frame_buf *cur,
			      u64 ts, struct gk_avs_ref *out)
{
	struct gk_vdec_frame_buf *ref;

	ref = gk_vdec_find_ref_by_ts(ctx, ts);
	if (!ref || ref == cur || !ref->recon_valid ||
	    !ref->avs.valid || !ref->avs.anchor)
		return -EINVAL;
	out->frame = ref;
	out->meta = &ref->avs;
	return 0;
}

static int gk_avs_build_refs(struct gk_vdec_ctx *ctx,
			     struct gk_vdec_frame_buf *cur,
			     const struct v4l2_ctrl_avs_picture *p,
			     const struct v4l2_ctrl_avs_decode_params *dec,
			     struct gk_avs_ref refs[3])
{
	unsigned int i, j;
	int ret;

	memset(refs, 0, sizeof(*refs) * 3);

	if (p->picture_coding_type == V4L2_AVS_PICTURE_TYPE_I &&
	    p->picture_structure == V4L2_AVS_PICTURE_STRUCTURE_FIELD) {
		refs[0].frame = cur;
		refs[0].meta = &cur->avs;
	}
	if (p->picture_coding_type == V4L2_AVS_PICTURE_TYPE_B &&
	    (dec->flags & V4L2_AVS_DECODE_PARAM_FLAG_BACKWARD_REF)) {
		ret = gk_avs_resolve_ref(ctx, cur, dec->backward_ref_ts, &refs[0]);
		if (ret)
			return ret;
	}
	if (dec->flags & V4L2_AVS_DECODE_PARAM_FLAG_FORWARD_REF0) {
		i = (p->picture_coding_type == V4L2_AVS_PICTURE_TYPE_B) ? 1 : 0;
		ret = gk_avs_resolve_ref(ctx, cur, dec->forward_ref_ts[0], &refs[i]);
		if (ret)
			return ret;
	}
	if (dec->flags & V4L2_AVS_DECODE_PARAM_FLAG_FORWARD_REF1) {
		i = (p->picture_coding_type == V4L2_AVS_PICTURE_TYPE_B) ? 2 : 1;
		ret = gk_avs_resolve_ref(ctx, cur, dec->forward_ref_ts[1], &refs[i]);
		if (ret)
			return ret;
	}

	for (i = 0; i < 3; i++)
		for (j = i + 1; refs[i].frame && j < 3; j++)
			if (refs[i].frame == refs[j].frame)
				return -EINVAL;
	return 0;
}

void gk_vdec_avs_commit_state(struct gk_vdec_ctx *ctx,
			      struct gk_vdec_frame_buf *frame)
{
	frame->avs.valid = true;
}

int gk_vdec_avs_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		    struct vb2_v4l2_buffer *dst, bool *run_hw)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct gk_vdec_frame_buf *frame = vb2_to_gk_frame(dst);
	const struct v4l2_ctrl_avs_sequence *seq;
	const struct v4l2_ctrl_avs_picture *p;
	const struct v4l2_ctrl_avs_decode_params *dec;
	const struct v4l2_ctrl_avs_slice_params *slices;
	struct v4l2_ctrl *slice_ctrl;
	struct gk_avs_ref refs[3];
	const struct gk_avs_ref *bwd, *fwd0, *fwd1;
	struct gk_vdec_avs_meta meta;
	const u8 *src_cpu;
	size_t payload;
	u32 width, height, w_mb, h_mb, total_mbs, num_slices;
	u32 pitch, padded_h, y_bytes, field_gap, frame_end_off;
	u32 uv_order, pub_cfg1, val, i;
	u32 pmv_words[32];
	bool progressive_seq, is_anchor, linear_en, inner_ram;
	dma_addr_t down_dma, scratch_dma, recon_dma, pmv_dma, stream_base;
	dma_addr_t bwd_dma, fwd0_dma, fwd1_dma, col_pmv_dma, core_ref[3];
	void *down;
	__le32 *pic;
	int ret;

	*run_hw = false;

	seq = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_AVS_SEQUENCE);
	p = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_AVS_PICTURE);
	dec = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_AVS_DECODE_PARAMS);
	slice_ctrl = v4l2_ctrl_find(&ctx->ctrl_handler,
				    V4L2_CID_STATELESS_AVS_SLICE_PARAMS);
	if (!seq || !p || !dec || !slice_ctrl || !slice_ctrl->p_cur.p)
		return -EINVAL;

	slices = slice_ctrl->p_cur.p;
	num_slices = slice_ctrl->elems;
	if (!num_slices || num_slices > GK_VDEC_AVS_MAX_SLICES)
		return -EINVAL;

	if (!seq->horizontal_size || !seq->vertical_size ||
	    p->picture_coding_type > V4L2_AVS_PICTURE_TYPE_B ||
	    p->picture_structure > V4L2_AVS_PICTURE_STRUCTURE_FRAME)
		return -EINVAL;

	progressive_seq = !!(seq->flags & V4L2_AVS_SEQUENCE_FLAG_PROGRESSIVE);
	w_mb = DIV_ROUND_UP(seq->horizontal_size, 16U);
	h_mb = progressive_seq ? DIV_ROUND_UP(seq->vertical_size, 16U) :
	       (2U * DIV_ROUND_UP(seq->vertical_size, 32U));
	width = w_mb * 16U;
	height = h_mb * 16U;
	total_mbs = w_mb * h_mb;
	if (width < GK_VDEC_MIN_WIDTH || width > GK_VDEC_MAX_WIDTH ||
	    height < GK_VDEC_MIN_HEIGHT || height > GK_VDEC_MAX_HEIGHT)
		return -EINVAL;

	is_anchor = (p->picture_coding_type != V4L2_AVS_PICTURE_TYPE_B);
	meta.valid = false;
	meta.anchor = is_anchor;
	meta.interlaced = !(p->flags & V4L2_AVS_PICTURE_FLAG_PROGRESSIVE_FRAME);
	meta.top_field_first = !!(p->flags & V4L2_AVS_PICTURE_FLAG_TOP_FIELD_FIRST);
	meta.picture_structure = p->picture_structure;
	meta.picture_coding_type = p->picture_coding_type;
	meta.picture_distance = p->picture_distance;

	frame->avs = meta;
	ret = gk_avs_build_refs(ctx, frame, p, dec, refs);
	if (ret)
		return ret;

	/* Protect active reference frames from CMA reclamation */
	gk_vdec_reset_apc(ctx);
	for (i = 0; i < 3; i++) {
		if (refs[i].frame && refs[i].frame != frame &&
		    refs[i].frame->apc_slot == GK_VDEC_APC_INVALID) {
			ctx->apc[i] = refs[i].frame;
			refs[i].frame->apc_slot = (s8)i;
		}
	}

	linear_en = (gk_vdec_force_linear == 1);
	ret = gk_vdec_ensure_frame_buf(ctx, frame, dst, width, height,
				       linear_en, false, false);
	if (ret)
		return ret;
	frame->monochrome = false;

	src_cpu = vb2_plane_vaddr(&src->vb2_buf, 0);
	payload = vb2_get_plane_payload(&src->vb2_buf, 0);
	if (!src_cpu || payload <= src->vb2_buf.planes[0].data_offset)
		return -EINVAL;
	src_cpu += src->vb2_buf.planes[0].data_offset;
	payload -= src->vb2_buf.planes[0].data_offset;
	if (payload < 4U ||
	    payload > GK_VDEC_MAX_BITSTREAM - 16U - GK_VDEC_STREAM_GUARD)
		return -EINVAL;

	/* Place raw AVS slices at +16 so slice offset adjustment never underflows */
	ret = gk_vdec_ensure_bitstream(ctx, payload + 16U + GK_VDEC_STREAM_GUARD, 0);
	if (ret)
		return ret;
	memset(ctx->bitstream.cpu, 0, 16U);
	memcpy(ctx->bitstream.cpu + 16U, src_cpu, payload);
	memset(ctx->bitstream.cpu + 16U + payload, 0, GK_VDEC_STREAM_GUARD);

	pitch = frame->pitch;
	padded_h = ALIGN(height, 64U);
	y_bytes = frame->y_bytes;
	field_gap = pitch * (padded_h - ALIGN(height, 2U));
	frame_end_off = y_bytes * 3U / 2U;
	inner_ram = (width <= 4096U);

	down = ctx->down_msg.cpu;
	down_dma = ctx->down_msg.dma;
	scratch_dma = vdec->ext_mem.dma + GK_VDEC_EXT_SCRATCH_OFF;
	recon_dma = gk_avs_frame_dma(frame);
	pmv_dma = frame->pmv.dma;
	stream_base = ctx->bitstream.dma;

	bwd = &refs[0];
	if (p->picture_coding_type == V4L2_AVS_PICTURE_TYPE_B) {
		fwd0 = &refs[1];
		fwd1 = &refs[2];
	} else {
		fwd0 = &refs[0];
		fwd1 = &refs[1];
	}
	bwd_dma = gk_avs_ref_tile(bwd);
	fwd0_dma = gk_avs_ref_tile(fwd0);
	fwd1_dma = gk_avs_ref_tile(fwd1);
	col_pmv_dma = gk_avs_ref_valid(&refs[0]) ? refs[0].frame->pmv.dma : pmv_dma;

	/* Clear PUB + CORE + PIC + UP report areas */
	memset(down, 0, GK_VDEC_DOWN_SLICE_OFF);
	memset(down + GK_VDEC_DOWN_REPORT_OFF, 0,
	       GK_VDEC_MAX_UP_REPORTS * 4U * sizeof(__le32));

	/* Slice list (hal_avs_write_slice_lst, 256-byte slots) */
	for (i = 0; i < num_slices; i++) {
		__le32 *slc = down + GK_VDEC_DOWN_SLICE_OFF +
			      i * GK_AVS_SLICE_MSG_SIZE;
		u32 slice_bytes = slices[i].bit_size / 8U;
		u32 end_mb = (i + 1U < num_slices) ?
			     (slices[i + 1].slice_start_mb - 1U) :
			     (total_mbs - 1U);
		u64 delta;
		u32 bit_off, bytes_pos, valid_bits;

		if (slice_bytes < 4U || (slices[i].bit_size & 7U) ||
		    (u64)slices[i].data_byte_offset + slice_bytes > payload ||
		    slices[i].slice_start_mb > end_mb || end_mb >= total_mbs)
			return -EINVAL;

		delta = 16ULL + slices[i].data_byte_offset + 4ULL;
		bit_off = (u32)((delta & 15ULL) * 8ULL);
		bytes_pos = (u32)(delta & ~15ULL);
		valid_bits = (slice_bytes - 4U) * 8U + 8U;
		if (bit_off <= 7U) {
			bytes_pos -= 4U;
			bit_off += 120U;
		} else {
			bit_off -= 8U;
		}
		if (bytes_pos > GENMASK(27, 0) || valid_bits > GENMASK(24, 0) ||
		    bit_off > GENMASK(6, 0))
			return -ERANGE;

		memset(slc, 0, GK_AVS_SLICE_MSG_SIZE);
		slc[0] = cpu_to_le32(valid_bits | (bit_off << 25));
		slc[1] = cpu_to_le32(bytes_pos >> 4);
		slc[4] = cpu_to_le32(slices[i].slice_start_mb | (end_mb << 16));
		if (i + 1U < num_slices) {
			dma_addr_t next_dma = down_dma + GK_VDEC_DOWN_SLICE_OFF +
					      (i + 1U) * GK_AVS_SLICE_MSG_SIZE;
			slc[63] = cpu_to_le32(lower_32_bits(next_dma) >> 4);
		}
	}

	/* PUB message */
	gk_vdec_down_put(down, 0x08, ((total_mbs - 1U) & 0xfffffU) | 0x41400000U);

	pub_cfg1 = 6U | (is_anchor ? BIT(15) : 0U) | 0x00030000U;
	if (linear_en)
		pub_cfg1 |= BIT(29);
	gk_vdec_down_put(down, 0x0c, pub_cfg1);

	gk_vdec_down_put(down, 0x10,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_PIC_OFF) >> 4);
	gk_vdec_down_put(down, 0x18, lower_32_bits(stream_base) >> 4);

	uv_order = (gk_vdec_uv_order_override >= 0) ?
		   (u32)gk_vdec_uv_order_override : 1U;
	gk_vdec_down_put(down, 0x20, uv_order);
	gk_vdec_down_put(down, 0x24, lower_32_bits(recon_dma) >> 4);
	gk_vdec_down_put(down, 0x28, pitch);
	gk_vdec_down_put(down, 0x30, y_bytes);
	gk_vdec_down_put(down, 0x50,
			 lower_32_bits(recon_dma + frame_end_off) >> 4);

	/* Base external scratch pointers */
	gk_vdec_down_put(down, 0x54, inner_ram ? 0U :
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_BASE_SED_OFF) >> 4);
	gk_vdec_down_put(down, 0x58,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_BASE_PMV_OFF) >> 4);
	gk_vdec_down_put(down, 0x5c, lower_32_bits(pmv_dma) >> 4);
	gk_vdec_down_put(down, 0x60,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_BASE_RCN_OFF) >> 4);
	gk_vdec_down_put(down, 0x78,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_BASE_DBLK_OFF) >> 4);
	gk_vdec_down_put(down, 0x7c, (w_mb - 1U) | ((h_mb - 1U) << 16));
	gk_vdec_down_put(down, 0x80, 0);

	/* CORE message table */
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x70,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x80,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_REPORT_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x90, num_slices);

	/* Reference slots 0..2 = bwd/fwd0/fwd1 (fallback to recon), slot 3 = recon */
	core_ref[0] = bwd_dma ?: recon_dma;
	core_ref[1] = fwd0_dma ?: recon_dma;
	core_ref[2] = fwd1_dma ?: recon_dma;
	for (i = 0; i < 3; i++) {
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x500 + i * 4,
				 lower_32_bits(core_ref[i]) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x540 + i * 4,
				 lower_32_bits(core_ref[i] + frame_end_off) >> 4);
	}
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x50c,
			 lower_32_bits(recon_dma) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x54c,
			 lower_32_bits(recon_dma + frame_end_off) >> 4);

	for (i = 0; i < 3; i++) {
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5cc + i * 4,
				 (w_mb << 4) | (h_mb << 20));
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5d8 + i * 4,
				 y_bytes);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5e4 + i * 4,
				 field_gap);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5fc + i * 4,
				 pitch);
	}
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x614,
			 lower_32_bits(recon_dma + frame_end_off) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x618, field_gap);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x61c, 0);

	/* PIC message (hal_avs_write_pic_msg) */
	pic = down + GK_VDEC_DOWN_PIC_OFF;

	pic[0] = cpu_to_le32((w_mb - 1U) | ((h_mb - 1U) << 16) |
			     ((u32)(seq->chroma_format & 3U) << 25) |
			     ((u32)(seq->sample_precision & 3U) << 27));

	val = (!!(p->flags & V4L2_AVS_PICTURE_FLAG_PROGRESSIVE_FRAME)) |
	      ((p->picture_structure ? 3U : 1U) << 1) |
	      ((u32)(p->picture_coding_type & 3U) << 3) |
	      (!!(p->flags & V4L2_AVS_PICTURE_FLAG_TOP_FIELD_FIRST) << 5) |
	      (!!(p->flags & V4L2_AVS_PICTURE_FLAG_REPEAT_FIRST_FIELD) << 6) |
	      (!!(p->flags & V4L2_AVS_PICTURE_FLAG_FIXED_QP) << 7) |
	      ((u32)(p->picture_qp & 0x3fU) << 8) |
	      (!!(p->flags & V4L2_AVS_PICTURE_FLAG_SKIP_MODE) << 14) |
	      (!!(p->flags & V4L2_AVS_PICTURE_FLAG_ADVANCED_PRED_DISABLE) << 15) |
	      (!!(p->flags & V4L2_AVS_PICTURE_FLAG_REFERENCE) << 16) |
	      (!!(p->flags & V4L2_AVS_PICTURE_FLAG_NO_FORWARD_REFERENCE) << 17) |
	      BIT(18);
	pic[1] = cpu_to_le32(val);

	val = (!!(p->flags & V4L2_AVS_PICTURE_FLAG_LOOP_FILTER_DISABLE)) |
	      (!!(p->flags & V4L2_AVS_PICTURE_FLAG_LOOP_FILTER_PARAMS) << 1) |
	      ((u32)(p->alpha_c_offset & 0x1fU) << 2) |
	      ((u32)(p->beta_offset & 0x1fU) << 7);
	pic[2] = cpu_to_le32(val);

	val = gk_avs_ref_tff(fwd0) |
	      (gk_avs_ref_structure(fwd0) << 1) |
	      (gk_avs_ref_tff(fwd1) << 3) |
	      (gk_avs_ref_structure(fwd1) << 4) |
	      (gk_avs_ref_tff(bwd) << 6) |
	      (gk_avs_ref_structure(bwd) << 7);
	pic[3] = cpu_to_le32(val);

	pic[4] = cpu_to_le32(lower_32_bits(bwd_dma) >> 4);
	pic[5] = cpu_to_le32(lower_32_bits(fwd0_dma) >> 4);
	pic[6] = cpu_to_le32(lower_32_bits(fwd1_dma) >> 4);

	val = (gk_avs_ref_structure(&refs[0]) << 24) |
	      (gk_avs_ref_valid(&refs[0]) ? !!refs[0].meta->picture_coding_type : 0U);
	pic[8] = cpu_to_le32(val);

	pic[9] = cpu_to_le32(0x00060001U);
	pic[10] = cpu_to_le32(0x00080019U);
	pic[11] = cpu_to_le32(0x00030004U);

	val = (!!(p->flags & V4L2_AVS_PICTURE_FLAG_WEIGHTING_QUANT)) |
	      (!!(p->flags & V4L2_AVS_PICTURE_FLAG_CHROMA_QP_DISABLE) << 1) |
	      ((u32)(p->chroma_qp_delta_v & 0x3fU) << 2) |
	      ((u32)(p->chroma_qp_delta_u & 0x3fU) << 8) |
	      (!!(p->flags & V4L2_AVS_PICTURE_FLAG_AEC) << 14) |
	      (!!(p->flags & V4L2_AVS_PICTURE_FLAG_P_FIELD_ENHANCED) << 15) |
	      (!!(p->flags & V4L2_AVS_PICTURE_FLAG_B_FIELD_ENHANCED) << 16);
	pic[12] = cpu_to_le32(val);

	pic[16] = cpu_to_le32(lower_32_bits(col_pmv_dma) >> 4);

	gk_avs_pmv_config(&meta, refs, pmv_words);
	for (i = 0; i < ARRAY_SIZE(pmv_words); i++)
		pic[17 + i] = cpu_to_le32(pmv_words[i]);

	pic[58] = cpu_to_le32(0xffffffffU);
	pic[59] = cpu_to_le32(0x0001ffffU);
	pic[60] = cpu_to_le32(0x00410007U);
	pic[61] = cpu_to_le32(0x00000fffU);
	pic[63] = cpu_to_le32(lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);

	gk_avs_write_wq_matrix(pic, p);

	/* Sync recon & reference buffers for device */
	if (!frame->direct_capture)
		gk_vdec_dma_sync_for_device(vdec, &frame->recon);
	for (i = 0; i < 3; i++) {
		if (refs[i].frame && refs[i].frame != frame &&
		    !refs[i].frame->direct_capture)
			gk_vdec_dma_sync_for_device(vdec, &refs[i].frame->recon);
	}

	frame->ref_ts = src->vb2_buf.timestamp;
	ctx->job_inner_ram = inner_ram;
	ctx->job_total_units = total_mbs;
	*run_hw = true;
	return 0;
}

int gk_vdec_avs_check_report(struct gk_vdec_ctx *ctx,
			     const struct gk_vdec_hw_result *res)
{
	const __le32 *rep = ctx->down_msg.cpu + GK_VDEC_DOWN_REPORT_OFF;
	u32 count = min_t(u32, res->reports, GK_VDEC_MAX_UP_REPORTS);
	u32 last_end = 0;
	unsigned int i;

	if (!count) {
		dev_dbg(ctx->vdec->dev, "AVS UP report count is 0\n");
		return 0;
	}

	for (i = 0; i < count; i++) {
		u32 end_mb = le32_to_cpu(rep[i * 4 + 2]) & GENMASK(19, 0);

		if (end_mb > last_end)
			last_end = end_mb;
	}

	if (last_end + 1U < ctx->job_total_units) {
		dev_warn_ratelimited(ctx->vdec->dev,
				     "AVS short decode: end_mb=%u expected=%u reports=%u\n",
				     last_end, ctx->job_total_units - 1U, count);
	}
	return 0;
}
