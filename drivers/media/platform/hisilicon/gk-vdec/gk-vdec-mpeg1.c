// SPDX-License-Identifier: GPL-2.0-only
/*
 * GK6323V100C Stateful MPEG-1 decoder.
 *
 * The MPEG-1 parser and the V5R6 MPEG-2 message encoding are kept verbatim
 * from the reviewed histb implementation.  The queue, surface ownership and
 * GK6323 DOWN message launch are local to gk-vdec.  The GK message words are
 * the same hal_mpeg2 contract already used by gk-vdec-mpeg2.c; in particular
 * D0[25] is the factory MPEG-1 selector.
 */

#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <media/videobuf2-dma-contig.h>

#include <media/v4l2-event.h>
#include "gk-vdec.h"
#include "../histb-vdec-mpeg1.h"
#include "../histb-vdec-v5r6.h"

/* The reviewed MV310 builder calls these two pure wire encoders. */
void histb_v5r6_encode_mpeg2_picture(__le32 *picture)
{
	unsigned int i;

	for (i = 4; i <= 7; i++)
		picture[i] = cpu_to_le32(le32_to_cpu(picture[i]) >> 4);
	picture[48] = cpu_to_le32(le32_to_cpu(picture[48]) >> 4);
	picture[63] = cpu_to_le32(le32_to_cpu(picture[63]) >> 4);
}

void histb_v5r6_encode_mpeg2_slice(__le32 *slice)
{
	slice[1] = cpu_to_le32((le32_to_cpu(slice[1]) >> 4) & 0xffffff);
	slice[3] = cpu_to_le32((le32_to_cpu(slice[3]) >> 4) & 0xffffff);
	slice[7] = cpu_to_le32(le32_to_cpu(slice[7]) >> 4);
}

/* Pull in the audited syntax parser and logical MPEG-2/MPEG-1 message builder. */
#include "../histb-vdec-mpeg1.c"

#define GK_MPEG1_SLOTS		HISTB_MPEG1_SLOTS
#define GK_MPEG1_SLICE_SIZE	(HISTB_MPEG1_SLICE_WORDS * sizeof(__le32))
#define GK_MPEG1_PMV_TOP_SIZE	SZ_512K

struct gk_vdec_mpeg1 {
	struct mutex lock;
	struct histb_mpeg1_ctx decoder;
	struct histb_mpeg1_au au;
	struct histb_mpeg1_job job;
	struct histb_mpeg1_output output;
	struct gk_vdec_frame_buf surface[GK_MPEG1_SLOTS];
	struct gk_vdec_dma_buf pmv_top;
	bool au_valid;
	bool output_valid;
	bool drain;
	bool eos;
	bool capture_configured;
	u32 cap_width;
	u32 cap_height;
	u32 cap_pixfmt;
};

static void gk_mpeg1_free_surface(struct gk_vdec_ctx *ctx,
				 struct gk_vdec_frame_buf *surface)
{
	gk_vdec_dma_free(ctx->vdec, &surface->recon);
	gk_vdec_dma_free(ctx->vdec, &surface->pmv);
	surface->recon_valid = false;
}

static void gk_mpeg1_free_surfaces(struct gk_vdec_ctx *ctx,
				  struct gk_vdec_mpeg1 *mp)
{
	unsigned int i;

	for (i = 0; i < GK_MPEG1_SLOTS; i++)
		gk_mpeg1_free_surface(ctx, &mp->surface[i]);
}

static int gk_mpeg1_ensure_surface(struct gk_vdec_ctx *ctx,
				   struct gk_vdec_mpeg1 *mp, u8 slot,
				   u32 width, u32 height)
{
	struct gk_vdec_frame_buf *surface = &mp->surface[slot];
	u32 pitch = gk_vdec_vdh_pitch(width);
	u32 padded_h = ALIGN(height, 64U);
	u32 y_bytes = pitch * padded_h;
	size_t recon_size = (size_t)y_bytes * 3U / 2U + SZ_1K;
	size_t pmv_size = ALIGN((size_t)ALIGN(width, 64U) * padded_h / 4U + 256U,
				128U);
	int ret;

	if (surface->recon_valid && surface->width == width &&
	    surface->height == height && surface->pitch == pitch &&
	    surface->recon.size >= recon_size && surface->pmv.size >= pmv_size)
		return 0;

	gk_mpeg1_free_surface(ctx, surface);
	ret = gk_vdec_dma_alloc(ctx->vdec, &surface->recon, recon_size, true);
	if (ret)
		return ret;
	ret = gk_vdec_dma_alloc(ctx->vdec, &surface->pmv, pmv_size, false);
	if (ret) {
		gk_mpeg1_free_surface(ctx, surface);
		return ret;
	}

	surface->width = width;
	surface->height = height;
	surface->pitch = pitch;
	surface->y_bytes = y_bytes;
	surface->stride_2b = 0;
	surface->offset_2b = 0;
	surface->y_bytes_2b = 0;
	surface->linear = false;
	surface->ten_bit = false;
	surface->direct_capture = false;
	surface->recon_valid = true;
	surface->monochrome = false;
	return 0;
}

static int gk_mpeg1_copy_source(struct gk_vdec_ctx *ctx,
				struct vb2_v4l2_buffer *src, u32 *used)
{
	u32 payload = vb2_get_plane_payload(&src->vb2_buf, 0);
	u32 offset = src->vb2_buf.planes[0].data_offset;
	const u8 *data;
	int ret;

	if (offset > payload || payload - offset > HISTB_MPEG1_MAX_BYTES ||
	    payload - offset > GK_VDEC_MAX_BITSTREAM - GK_VDEC_STREAM_GUARD)
		return -EINVAL;
	*used = payload - offset;
	if (!*used)
		return 0;
	data = vb2_plane_vaddr(&src->vb2_buf, 0);
	if (!data)
		return -EFAULT;
	ret = gk_vdec_ensure_bitstream(ctx, *used + GK_VDEC_STREAM_GUARD, 0);
	if (ret)
		return ret;
	memcpy(ctx->bitstream.cpu, data + offset, *used);
	memset(ctx->bitstream.cpu + *used, 0, GK_VDEC_STREAM_GUARD);
	return 0;
}

static void gk_mpeg1_init_common_msg(struct gk_vdec_ctx *ctx,
				      struct gk_vdec_mpeg1 *mp,
				      const struct gk_vdec_frame_buf *cur,
				      const struct gk_vdec_frame_buf *forward,
				      const struct gk_vdec_frame_buf *backward,
				      u32 width_mbs, u32 height_mbs, u32 slice_count,
				      u32 payload)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct gk_vdec_frame_buf *fwd = (struct gk_vdec_frame_buf *)forward;
	struct gk_vdec_frame_buf *bwd = (struct gk_vdec_frame_buf *)backward;
	dma_addr_t down_dma = ctx->down_msg.dma;
	dma_addr_t stream_base = round_down(ctx->bitstream.dma, 16);
	dma_addr_t scratch = vdec->ext_mem.dma + GK_VDEC_EXT_SCRATCH_OFF;
	dma_addr_t recon = cur->recon.dma;
	dma_addr_t fwd_dma = fwd ? fwd->recon.dma : recon;
	dma_addr_t bwd_dma = bwd ? bwd->recon.dma : recon;
	u32 pitch = cur->pitch;
	u32 y_bytes = cur->y_bytes;
	u32 padded_h = ALIGN(cur->height, 64U);
	u32 field_gap = pitch * (padded_h - ALIGN(cur->height, 2U));
	u32 frame_end = y_bytes * 3U / 2U;
	bool inner_ram = width_mbs * 16U <= 4096U;
	void *down = ctx->down_msg.cpu;
	u32 i;

	/* PUB message and external scratch layout. */
	gk_vdec_down_put(down, 0x08,
			  0x41400000U | ((width_mbs * height_mbs - 1U) & 0xfffffU));
	gk_vdec_down_put(down, 0x0c, 0x00034003U);
	gk_vdec_down_put(down, 0x10,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_PIC_OFF) >> 4);
	gk_vdec_down_put(down, 0x18, lower_32_bits(stream_base) >> 4);
	gk_vdec_down_put(down, 0x20,
			 (gk_vdec_uv_order_override >= 0) ?
			 (u32)gk_vdec_uv_order_override : 1U);
	gk_vdec_down_put(down, 0x24, lower_32_bits(recon) >> 4);
	gk_vdec_down_put(down, 0x28, pitch);
	gk_vdec_down_put(down, 0x30, y_bytes);
	gk_vdec_down_put(down, 0x50, lower_32_bits(recon + frame_end) >> 4);
	gk_vdec_down_put(down, 0x54, inner_ram ? 0U :
			 lower_32_bits(scratch + GK_VDEC_EXT_BASE_SED_OFF) >> 4);
	gk_vdec_down_put(down, 0x58, lower_32_bits(scratch +
					GK_VDEC_EXT_BASE_PMV_OFF) >> 4);
	gk_vdec_down_put(down, 0x5c, lower_32_bits(cur->pmv.dma) >> 4);
	gk_vdec_down_put(down, 0x60, lower_32_bits(scratch +
					GK_VDEC_EXT_BASE_RCN_OFF) >> 4);
	gk_vdec_down_put(down, 0x78, lower_32_bits(scratch +
					GK_VDEC_EXT_BASE_DBLK_OFF) >> 4);
	gk_vdec_down_put(down, 0x7c, (width_mbs - 1U) |
				((height_mbs - 1U) << 16));
	gk_vdec_down_put(down, 0x80, 0);

	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x70,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x80,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_REPORT_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x90, slice_count);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x500,
			 lower_32_bits(fwd_dma) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x540,
			 lower_32_bits(fwd_dma + frame_end) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x504,
			 lower_32_bits(bwd_dma) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x544,
			 lower_32_bits(bwd_dma + frame_end) >> 4);
	for (i = 0; i < 3; i++) {
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5cc + i * 4,
				 (width_mbs << 4) | (height_mbs << 20));
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5d8 + i * 4,
				 y_bytes);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5e4 + i * 4,
				 field_gap);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5fc + i * 4,
				 pitch);
	}
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x614,
			 lower_32_bits(recon + frame_end) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x618, field_gap);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x61c,
			 lower_32_bits(recon) >> 4);

	/* The factory MPEG-2 fallback stream window includes the 24-bit lookahead. */
	{
		__le32 *pic = down + GK_VDEC_DOWN_PIC_OFF;
		pic[8] = 0;
		pic[9] = cpu_to_le32((payload * 8U + 24U) |
				((u32)((ctx->bitstream.dma - stream_base) * 8U) << 24));
		pic[10] = 0;
		pic[11] = 0;
	}

	ctx->job_inner_ram = false;
	ctx->job_total_units = width_mbs * height_mbs;
	(void)mp;
}

static int gk_mpeg1_write_slices(struct gk_vdec_ctx *ctx, u32 payload,
				 u32 *count_out)
{
	const u8 *data = ctx->bitstream.cpu;
	void *down = ctx->down_msg.cpu;
	dma_addr_t down_dma = ctx->down_msg.dma;
	dma_addr_t stream_base = round_down(ctx->bitstream.dma, 16);
	size_t pos = 0;
	u32 count = 0;

	while (pos + 4U <= payload &&
	       !(data[pos] == 0 && data[pos + 1] == 0 && data[pos + 2] == 1))
		pos++;
	while (pos + 4U <= payload) {
		__le32 *slc;
		dma_addr_t data_dma, aligned;
		size_t next, slen;
		u32 bit_off, bit_len;
		u8 code;

		if (data[pos] || data[pos + 1] || data[pos + 2] != 1)
			return -EINVAL;
		code = data[pos + 3];
		if (code == 0xb7)
			break;
		if (code < 0x01 || code > 0xaf) {
			pos += 4;
			while (pos + 4U <= payload &&
			       !(data[pos] == 0 && data[pos + 1] == 0 &&
				 data[pos + 2] == 1))
				pos++;
			continue;
		}
		if (count >= GK_VDEC_MAX_UP_REPORTS)
			return -E2BIG;
		for (next = pos + 4U; next + 3U < payload; next++)
			if (data[next] == 0 && data[next + 1] == 0 &&
			    data[next + 2] == 1)
				break;
		if (next + 3U >= payload)
			next = payload;
		if (next <= pos + 3U)
			return -EINVAL;
		slen = next - (pos + 3U);
		data_dma = ctx->bitstream.dma + pos + 3U;
		aligned = round_down(data_dma, 16);
		bit_off = (u32)((data_dma - aligned) * 8U) & 0x7fU;
		bit_len = (u32)(slen * 8U) & 0xffffffU;
		slc = down + GK_VDEC_DOWN_SLICE_OFF +
		       count * GK_MPEG1_SLICE_SIZE;
		memset(slc, 0, GK_MPEG1_SLICE_SIZE);
		slc[0] = cpu_to_le32(bit_len | (bit_off << 24));
		slc[1] = cpu_to_le32(lower_32_bits(aligned - stream_base) >> 4);
		if (count) {
			__le32 *prev = down + GK_VDEC_DOWN_SLICE_OFF +
				       (count - 1U) * GK_MPEG1_SLICE_SIZE;
			dma_addr_t cur_dma = down_dma + GK_VDEC_DOWN_SLICE_OFF +
				     count * GK_MPEG1_SLICE_SIZE;

			prev[7] = cpu_to_le32(lower_32_bits(cur_dma) >> 4);
		}
		count++;
		pos = next;
	}
	if (!count)
		return -EINVAL;
	*count_out = count;
	return 0;
}

static int gk_mpeg1_build_msg(struct gk_vdec_ctx *ctx,
			       struct gk_vdec_mpeg1 *mp,
			       const struct gk_vdec_frame_buf *cur,
			       const struct gk_vdec_frame_buf *forward,
			       const struct gk_vdec_frame_buf *backward,
			       u32 payload)
{
	struct histb_mpeg1_surface surface[GK_MPEG1_SLOTS] = { };
	__le32 *pic = ctx->down_msg.cpu + GK_VDEC_DOWN_PIC_OFF;
	__le32 *slices = ctx->down_msg.cpu + GK_VDEC_DOWN_SLICE_OFF;
	dma_addr_t slice_dma = ctx->down_msg.dma + GK_VDEC_DOWN_SLICE_OFF;
	dma_addr_t pmv_top = mp->pmv_top.dma;
	u32 width_mbs = DIV_ROUND_UP(mp->au.sequence.control.horizontal_size, 16);
	u32 height_mbs = DIV_ROUND_UP(mp->au.sequence.control.vertical_size, 16);
	u32 i, hw_slices;
	int ret;

	for (i = 0; i < GK_MPEG1_SLOTS; i++) {
		surface[i].luma = lower_32_bits(mp->surface[i].recon.dma);
		surface[i].pmv = lower_32_bits(mp->surface[i].pmv.dma);
	}
	memset(ctx->down_msg.cpu, 0, GK_VDEC_DOWN_SLICE_OFF);
	memset(ctx->down_msg.cpu + GK_VDEC_DOWN_REPORT_OFF, 0,
	       GK_VDEC_MAX_UP_REPORTS * 4U * sizeof(__le32));
	ret = histb_mpeg1_build_messages(&mp->job, surface,
					 lower_32_bits(ctx->bitstream.dma),
					 lower_32_bits(slice_dma),
					 lower_32_bits(pmv_top), pic, slices);
	if (ret)
		return ret;
	ret = gk_mpeg1_write_slices(ctx, payload, &hw_slices);
	if (ret)
		return ret;
	if (!width_mbs || !height_mbs || width_mbs * height_mbs > 0x100000)
		return -EINVAL;
	gk_mpeg1_init_common_msg(ctx, mp, cur, forward, backward,
				 width_mbs, height_mbs, hw_slices, payload);
	(void)forward;
	(void)backward;
	return 0;
}

static int gk_mpeg1_check_report(struct gk_vdec_ctx *ctx,
				 const struct gk_vdec_hw_result *res)
{
	const __le32 *report = ctx->down_msg.cpu + GK_VDEC_DOWN_REPORT_OFF;
	u32 count = min_t(u32, res->reports, GK_VDEC_MAX_UP_REPORTS);
	u32 last_end = 0;
	u32 i;

	if (!count)
		return -EIO;
	for (i = 0; i < count; i++) {
		u32 end = le32_to_cpu(report[i * 4U + 2]) & GENMASK(19, 0);

		if (end > last_end)
			last_end = end;
	}
	return last_end + 1U >= ctx->job_total_units ? 0 : -EIO;
}

static bool gk_mpeg1_capture_ready(struct gk_vdec_ctx *ctx,
				   struct gk_vdec_mpeg1 *mp)
{
	struct vb2_queue *cap = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);

	if (!vb2_is_streaming(cap) || !v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx))
		return false;
	return mp->capture_configured ||
		(mp->cap_width == ctx->src_fmt.width &&
		 mp->cap_height == ctx->src_fmt.height);
}

static void gk_mpeg1_emit(struct gk_vdec_ctx *ctx, struct gk_vdec_mpeg1 *mp)
{
	struct vb2_v4l2_buffer *dst;
	struct gk_vdec_frame_buf *surface;

	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (!dst || !mp->output_valid)
		return;
	surface = &mp->surface[mp->output.slot];
	dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	gk_vdec_present_frame(ctx, surface, dst);
	dst->vb2_buf.timestamp = mp->output.timestamp;
	dst->sequence = ctx->dst_seq++;
	dst->field = V4L2_FIELD_NONE;
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
	dst->flags |= mp->output.type == V4L2_MPEG2_PIC_CODING_TYPE_I ?
		V4L2_BUF_FLAG_KEYFRAME :
		mp->output.type == V4L2_MPEG2_PIC_CODING_TYPE_B ?
		V4L2_BUF_FLAG_BFRAME : V4L2_BUF_FLAG_PFRAME;
	mp->output_valid = histb_mpeg1_next_output(&mp->decoder, mp->drain,
						   &mp->output) > 0;
	if (mp->drain && !mp->output_valid) {
		histb_mpeg1_clear_dpb(&mp->decoder);
			mp->drain = false;
			if (mp->eos) {
				dst->flags |= V4L2_BUF_FLAG_LAST;
				v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
				v4l2_event_queue_fh(&ctx->fh, &gk_vdec_eos_event);
				mp->eos = false;
			}
	}
	v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
}

int gk_vdec_mpeg1_alloc(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_mpeg1 *mp;
	int ret;

	if (ctx->mpeg1)
		return 0;
	mp = kzalloc(sizeof(*mp), GFP_KERNEL);
	if (!mp)
		return -ENOMEM;
	mutex_init(&mp->lock);
	histb_mpeg1_init(&mp->decoder);
	ret = gk_vdec_dma_alloc(ctx->vdec, &mp->pmv_top,
				GK_MPEG1_PMV_TOP_SIZE, false);
	if (ret) {
		kfree(mp);
		return ret;
	}
	memset(mp->pmv_top.cpu, 0, mp->pmv_top.size);
	ctx->mpeg1 = mp;
	return 0;
}

void gk_vdec_mpeg1_free(struct gk_vdec_ctx *ctx)
{
	if (!ctx->mpeg1)
		return;
	gk_mpeg1_free_surfaces(ctx, ctx->mpeg1);
	gk_vdec_dma_free(ctx->vdec, &ctx->mpeg1->pmv_top);
	kfree(ctx->mpeg1);
	ctx->mpeg1 = NULL;
}

void gk_vdec_mpeg1_set_capture_configured(struct gk_vdec_ctx *ctx)
{
	if (ctx->mpeg1)
		ctx->mpeg1->capture_configured = true;
}

void gk_vdec_mpeg1_start_streaming(struct gk_vdec_ctx *ctx, bool output)
{
	struct gk_vdec_mpeg1 *mp = ctx->mpeg1;

	if (!mp)
		return;
	mutex_lock(&mp->lock);
	if (!output) {
		mp->cap_width = ctx->dst_fmt.width;
		mp->cap_height = ctx->dst_fmt.height;
		mp->cap_pixfmt = ctx->dst_fmt.pixelformat;
		if (mp->cap_width == ctx->src_fmt.width &&
		    mp->cap_height == ctx->src_fmt.height)
			mp->capture_configured = true;
	}
	mutex_unlock(&mp->lock);
}

void gk_vdec_mpeg1_stop_streaming(struct gk_vdec_ctx *ctx, bool output)
{
	struct gk_vdec_mpeg1 *mp = ctx->mpeg1;

	if (!mp)
		return;
	mutex_lock(&mp->lock);
	if (output) {
		histb_mpeg1_init(&mp->decoder);
		mp->au_valid = false;
		mp->output_valid = false;
		mp->drain = false;
		mp->eos = false;
		gk_mpeg1_free_surfaces(ctx, mp);
	} else {
		mp->capture_configured = false;
	}
	mutex_unlock(&mp->lock);
}

int gk_vdec_mpeg1_job_ready(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_mpeg1 *mp = ctx->mpeg1;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (!mp || v4l2_m2m_has_stopped(m2m))
		return 0;
	if (mp->output_valid || mp->drain)
		return gk_mpeg1_capture_ready(ctx, mp);
	if (!v4l2_m2m_num_src_bufs_ready(m2m))
		return 0;
	return !mp->au_valid || gk_mpeg1_capture_ready(ctx, mp);
}

static int gk_mpeg1_parse_source(struct gk_vdec_ctx *ctx,
				 struct gk_vdec_mpeg1 *mp,
				 struct vb2_v4l2_buffer *src)
{
	u32 used;
	int ret;

	ret = gk_mpeg1_copy_source(ctx, src, &used);
	if (ret)
		return ret;
	if (!used) {
		mp->drain = true;
		mp->eos = true;
		return 0;
	}
	ret = histb_mpeg1_parse(&mp->decoder, ctx->bitstream.cpu, used, &mp->au);
	if (ret < 0)
		return ret;
	mp->au_valid = ret > 0;
	return ret;
}

void gk_vdec_mpeg1_device_run(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct gk_vdec_mpeg1 *mp = ctx->mpeg1;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src;
	struct gk_vdec_frame_buf *cur, *forward = NULL, *backward = NULL;
	struct gk_vdec_hw_result res;
	bool prepared = false;
	int ret = 0;

	if (!mp) {
		v4l2_m2m_job_finish(vdec->m2m_dev, m2m);
		return;
	}
	mutex_lock(&mp->lock);
	if (mp->output_valid) {
		gk_mpeg1_emit(ctx, mp);
		goto finish;
	}
	if (mp->drain) {
		mp->output_valid = histb_mpeg1_next_output(&mp->decoder, true,
							  &mp->output) > 0;
			if (mp->output_valid) {
				gk_mpeg1_emit(ctx, mp);
				goto finish;
			}
		histb_mpeg1_clear_dpb(&mp->decoder);
			mp->drain = false;
			if (mp->eos) {
				v4l2_m2m_mark_stopped(m2m);
				gk_vdec_complete_empty_last(ctx);
				mp->eos = false;
			}
			goto finish;
	}
	src = v4l2_m2m_next_src_buf(m2m);
	if (!src)
		goto finish;
	if (!mp->au_valid) {
		ret = gk_mpeg1_parse_source(ctx, mp, src);
		if (ret <= 0)
			goto source_done;
	}
	if (!gk_mpeg1_capture_ready(ctx, mp))
		goto finish;
	{
		u16 busy = histb_mpeg1_busy_slots(&mp->decoder);
		unsigned int slot;
		u32 width = ALIGN(mp->au.sequence.control.horizontal_size, 16U);
		u32 height = ALIGN(mp->au.sequence.control.vertical_size, 16U);

		for (slot = 0; slot < GK_MPEG1_SLOTS; slot++)
			if (!(busy & BIT(slot)))
				break;
		if (slot == GK_MPEG1_SLOTS) {
			ret = -EBUSY;
			goto source_done;
		}
		ret = histb_mpeg1_prepare(&mp->decoder, &mp->au, slot,
					 src->vb2_buf.timestamp, &mp->job);
		if (ret)
			goto source_done;
		prepared = true;
		cur = &mp->surface[mp->job.slot];
		if (mp->job.forward != HISTB_MPEG1_NO_SLOT)
			forward = &mp->surface[mp->job.forward];
		if (mp->job.backward != HISTB_MPEG1_NO_SLOT)
			backward = &mp->surface[mp->job.backward];
		ret = gk_mpeg1_ensure_surface(ctx, mp, mp->job.slot, width, height);
		if (!ret && forward)
			ret = gk_mpeg1_ensure_surface(ctx, mp, mp->job.forward,
						      width, height);
		if (!ret && backward)
			ret = gk_mpeg1_ensure_surface(ctx, mp, mp->job.backward,
						      width, height);
		if (!ret)
			ret = gk_mpeg1_build_msg(ctx, mp, cur, forward, backward,
						 mp->au.size);
		if (!ret) {
			gk_vdec_dma_sync_for_device(vdec, &cur->recon);
			gk_vdec_dma_sync_for_device(vdec, &cur->pmv);
			gk_vdec_dma_sync_for_device(vdec, &mp->pmv_top);
			if (forward) {
				gk_vdec_dma_sync_for_device(vdec, &forward->recon);
				gk_vdec_dma_sync_for_device(vdec, &forward->pmv);
			}
			if (backward && backward != forward) {
				gk_vdec_dma_sync_for_device(vdec, &backward->recon);
				gk_vdec_dma_sync_for_device(vdec, &backward->pmv);
			}
			ret = gk_vdec_hw_submit(vdec, ctx->down_msg.dma,
						ctx->job_inner_ram, &res);
			if (!ret)
				ret = gk_mpeg1_check_report(ctx, &res);
		}
	}
source_done:
	if (prepared)
		histb_mpeg1_complete(&mp->decoder, &mp->job, !ret);
	if (ret)
		dev_err_ratelimited(vdec->dev, "MPEG1 AU decode failed: %d\n", ret);
	mp->au_valid = false;
	if (src) {
		if (v4l2_m2m_is_last_draining_src_buf(m2m, src)) {
			mp->drain = true;
			mp->eos = true;
		}
		src = v4l2_m2m_src_buf_remove(m2m);
		src->sequence = ctx->src_seq++;
		v4l2_m2m_buf_done(src, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	}
	mp->output_valid = histb_mpeg1_next_output(&mp->decoder, mp->drain,
						   &mp->output) > 0;
	if (mp->output_valid && gk_mpeg1_capture_ready(ctx, mp))
		gk_mpeg1_emit(ctx, mp);
finish:
	v4l2_m2m_job_finish(vdec->m2m_dev, m2m);
	mutex_unlock(&mp->lock);
}

int gk_vdec_mpeg1_decoder_cmd(struct gk_vdec_ctx *ctx,
			       struct v4l2_decoder_cmd *dc)
{
	struct gk_vdec_mpeg1 *mp = ctx->mpeg1;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	int ret = 0;

	if (!mp)
		return -EINVAL;
	mutex_lock(&mp->lock);
	if (dc->cmd == V4L2_DEC_CMD_START) {
		if (m2m->is_draining && !v4l2_m2m_has_stopped(m2m))
			ret = -EBUSY;
		else {
			v4l2_m2m_clear_state(m2m);
			vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(m2m));
			mp->capture_configured = true;
			mp->drain = false;
			mp->eos = false;
		}
	} else if (dc->cmd == V4L2_DEC_CMD_STOP) {
		if (m2m->is_draining)
			ret = -EBUSY;
		else {
			m2m->last_src_buf = v4l2_m2m_last_src_buf(m2m);
			m2m->is_draining = true;
			if (!m2m->last_src_buf) {
				mp->drain = true;
				mp->eos = true;
			}
		}
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&mp->lock);
	if (!ret)
		v4l2_m2m_try_schedule(m2m);
	return ret;
}
