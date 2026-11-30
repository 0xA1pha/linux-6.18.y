// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C MPEG-4 Part 2 (SP/ASP) stateful decoder.
 *
 * The syntax parser and logical MPEG-4 PIC/slice builders are included from
 * the audited HiSTB implementation.  The wire conversion and the DOWN/CORE
 * launch below are the GK v6.2 contract recovered from hal_mpeg4_write_msg.
 */

#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <media/v4l2-event.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-vdec.h"
#include "../histb-vdec-mpeg4.h"

/* Keep the reviewed parser/builders in one translation unit; histb is not
 * edited and this file has no dependency on its runtime queue code. */
#include "../histb-vdec-mpeg4.c"

#define GK_MPEG4_SLOTS                 8U
#define GK_MPEG4_MAX_SLICES            HISTB_MPEG4_MAX_SLICES
#define GK_MPEG4_SLICE_MSG_SIZE        (HISTB_MPEG4_SLICE_MSG_WORDS * sizeof(__le32))

/* HiSTB's MPEG-4 auxiliary buffers are the only local size evidence for the
 * PIC fields not covered by the shared GK ext arena. */
#define GK_MPEG4_ITRANS_SIZE           45056U
#define GK_MPEG4_DNR_SIZE              SZ_64K
#define GK_MPEG4_PMV_TOP_SIZE          SZ_1M
#define GK_MPEG4_SED_TOP_SIZE          SZ_1M
#define GK_MPEG4_DNR_OFF               ALIGN(GK_MPEG4_ITRANS_SIZE, 128U)
#define GK_MPEG4_PMV_TOP_OFF           ALIGN(GK_MPEG4_DNR_OFF + GK_MPEG4_DNR_SIZE, 128U)
#define GK_MPEG4_SED_TOP_OFF           ALIGN(GK_MPEG4_PMV_TOP_OFF + GK_MPEG4_PMV_TOP_SIZE, 128U)
#define GK_MPEG4_SCRATCH_SIZE          (GK_MPEG4_SED_TOP_OFF + GK_MPEG4_SED_TOP_SIZE)

struct gk_mpeg4_output {
	u8 slot;
	u64 timestamp;
	u8 type;
	bool last;
};

struct gk_vdec_mpeg4 {
	struct mutex lock;
	struct histb_mpeg4_parser parser;
	struct histb_mpeg4_frame frame;
	struct histb_mpeg4_slice slices[GK_MPEG4_MAX_SLICES];
	struct histb_mpeg4_slice_msg slice_msgs[HISTB_MPEG4_MAX_SLICE_MSGS];
	struct histb_mpeg4_display_state display;
	struct gk_vdec_frame_buf surface[GK_MPEG4_SLOTS];
	struct gk_vdec_dma_buf scratch;
	struct gk_mpeg4_output output[2];
	u32 output_count;
	u32 au_bytes;
	u32 au_offset;
	u32 next_offset;
	u32 slice_count;
	u8 earlier_slot;
	u8 latest_slot;
	u8 pending_slot;
	u8 output_type;
	bool have_au;
	bool source_active;
	bool have_anchor;
	bool drain;
	bool eos;
	bool capture_configured;
	u32 cap_width;
	u32 cap_height;
	u32 cap_pixfmt;
	struct vb2_v4l2_buffer *source;
};

static void gk_mpeg4_free_surface(struct gk_vdec_ctx *ctx,
				 struct gk_vdec_frame_buf *surface)
{
	gk_vdec_dma_free(ctx->vdec, &surface->recon);
	gk_vdec_dma_free(ctx->vdec, &surface->pmv);
	memset(surface, 0, sizeof(*surface));
}

static void gk_mpeg4_free_surfaces(struct gk_vdec_ctx *ctx,
				  struct gk_vdec_mpeg4 *mp)
{
	unsigned int i;

	for (i = 0; i < GK_MPEG4_SLOTS; i++)
		gk_mpeg4_free_surface(ctx, &mp->surface[i]);
}

static void gk_mpeg4_reset_locked(struct gk_vdec_ctx *ctx,
				  struct gk_vdec_mpeg4 *mp)
{
	gk_mpeg4_free_surfaces(ctx, mp);
	histb_mpeg4_parser_reset(&mp->parser);
	memset(&mp->frame, 0, sizeof(mp->frame));
	memset(&mp->display, 0, sizeof(mp->display));
	mp->output_count = 0;
	mp->au_bytes = 0;
	mp->au_offset = 0;
	mp->next_offset = 0;
	mp->slice_count = 0;
	mp->earlier_slot = 0;
	mp->latest_slot = 0;
	mp->pending_slot = 0;
	mp->have_au = false;
	mp->source_active = false;
	mp->have_anchor = false;
	mp->drain = false;
	mp->eos = false;
	mp->source = NULL;
}

static int gk_mpeg4_ensure_surface(struct gk_vdec_ctx *ctx,
				   struct gk_vdec_mpeg4 *mp, u8 slot,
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

	gk_mpeg4_free_surface(ctx, surface);
	ret = gk_vdec_dma_alloc(ctx->vdec, &surface->recon, recon_size, true);
	if (ret)
		return ret;
	ret = gk_vdec_dma_alloc(ctx->vdec, &surface->pmv, pmv_size, false);
	if (ret) {
		gk_mpeg4_free_surface(ctx, surface);
		return ret;
	}
	surface->width = width;
	surface->height = height;
	surface->pitch = pitch;
	surface->y_bytes = y_bytes;
	surface->recon_valid = true;
	surface->apc_slot = GK_VDEC_APC_INVALID;
	return 0;
}

static int gk_mpeg4_copy_source(struct gk_vdec_ctx *ctx,
				struct vb2_v4l2_buffer *src, u32 *used)
{
	u32 payload = vb2_get_plane_payload(&src->vb2_buf, 0);
	u32 offset = src->vb2_buf.planes[0].data_offset;
	const u8 *data;
	int ret;

	if (offset > payload || payload - offset > GK_VDEC_MAX_BITSTREAM -
	    GK_VDEC_STREAM_GUARD || payload - offset > ~0U / 8U)
		return -E2BIG;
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

static bool gk_mpeg4_capture_ready(struct gk_vdec_ctx *ctx,
				   struct gk_vdec_mpeg4 *mp)
{
	struct vb2_queue *cap = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);

	if (!vb2_is_streaming(cap) ||
	    !v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx))
		return false;
	return mp->capture_configured ||
		(mp->cap_width == ctx->src_fmt.width &&
		 mp->cap_height == ctx->src_fmt.height);
}

static void gk_mpeg4_update_format(struct gk_vdec_ctx *ctx,
					 struct gk_vdec_mpeg4 *mp)
{
	struct v4l2_event event = { .type = V4L2_EVENT_SOURCE_CHANGE };
	u32 width = ALIGN(mp->frame.vol.width, 16U);
	u32 height = ALIGN(mp->frame.vol.height, 16U);

	if (!width || !height ||
	    (ctx->src_fmt.width == width && ctx->src_fmt.height == height))
		return;
	ctx->src_fmt.width = width;
	ctx->src_fmt.height = height;
	ctx->dst_fmt.width = width;
	ctx->dst_fmt.height = height;
	gk_vdec_fill_cap_fmt(&ctx->dst_fmt, &ctx->src_fmt);
	mp->capture_configured = false;
	event.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION;
	v4l2_event_queue_fh(&ctx->fh, &event);
}

static int gk_mpeg4_find_slot(const struct gk_vdec_mpeg4 *mp)
{
	unsigned int i;

	for (i = 0; i < GK_MPEG4_SLOTS; i++) {
		if (mp->surface[i].recon_valid &&
		    (mp->have_anchor &&
		     (i == mp->earlier_slot || i == mp->latest_slot)))
			continue;
		if (mp->output_count && i == mp->output[0].slot)
			continue;
		if (mp->output_count > 1 && i == mp->output[1].slot)
			continue;
		return i;
	}
	return -EBUSY;
}

static void gk_mpeg4_queue_output(struct gk_vdec_mpeg4 *mp, u8 slot,
					  u64 timestamp, u8 type, bool last)
{
	if (mp->output_count >= ARRAY_SIZE(mp->output))
		return;
	mp->output[mp->output_count++] = (struct gk_mpeg4_output) {
		.slot = slot,
		.timestamp = timestamp,
		.type = type,
		.last = last,
	};
}

static void gk_mpeg4_emit(struct gk_vdec_ctx *ctx, struct gk_vdec_mpeg4 *mp)
{
	struct vb2_v4l2_buffer *dst;
	struct gk_mpeg4_output out;
	struct gk_vdec_frame_buf *surface;

	if (!mp->output_count)
		return;
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (!dst)
		return;
	out = mp->output[0];
	memmove(&mp->output[0], &mp->output[1],
		(mp->output_count - 1U) * sizeof(mp->output[0]));
	mp->output_count--;
	surface = &mp->surface[out.slot];
	dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	gk_vdec_present_frame(ctx, surface, dst);
	dst->vb2_buf.timestamp = out.timestamp;
	dst->sequence = ctx->dst_seq++;
	dst->field = V4L2_FIELD_NONE;
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
	dst->flags |= out.type == HISTB_MPEG4_I_VOP ?
		V4L2_BUF_FLAG_KEYFRAME :
		out.type == HISTB_MPEG4_B_VOP ? V4L2_BUF_FLAG_BFRAME :
		V4L2_BUF_FLAG_PFRAME;
	if (out.last) {
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
		v4l2_event_queue_fh(&ctx->fh, &gk_vdec_eos_event);
		mp->eos = false;
	}
	v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
}

static void gk_mpeg4_init_common_msg(struct gk_vdec_ctx *ctx,
				      struct gk_vdec_mpeg4 *mp,
				      const struct gk_vdec_frame_buf *cur,
				      const struct gk_vdec_frame_buf *forward,
				      const struct gk_vdec_frame_buf *backward,
				      u32 width_mbs, u32 height_mbs,
				      u32 slice_count)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	dma_addr_t down_dma = ctx->down_msg.dma;
	dma_addr_t stream_base = round_down(ctx->bitstream.dma, 16);
	dma_addr_t scratch = vdec->ext_mem.dma + GK_VDEC_EXT_SCRATCH_OFF;
	dma_addr_t recon = cur->recon.dma;
	dma_addr_t fwd = forward ? forward->recon.dma : recon;
	dma_addr_t bwd = backward ? backward->recon.dma : recon;
	u32 pitch = cur->pitch;
	u32 y_bytes = cur->y_bytes;
	u32 padded_h = ALIGN(cur->height, 64U);
	u32 field_gap = pitch * (padded_h - ALIGN(cur->height, 2U));
	u32 uv_offset = y_bytes;
	u32 frame_end = y_bytes * 3U / 2U;
	bool inner_ram = width_mbs * 16U <= 4096U;
	void *down = ctx->down_msg.cpu;
	unsigned int i;

	/* PUB message. */
	gk_vdec_down_put(down, 0x08,
			  0x42400000U | ((width_mbs * height_mbs - 1U) & 0xfffffU));
	gk_vdec_down_put(down, 0x0c, 0x0001c002U);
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
	gk_vdec_down_put(down, 0x54,
			 inner_ram ? 0U :
			 lower_32_bits(scratch + GK_VDEC_EXT_BASE_SED_OFF) >> 4);
	gk_vdec_down_put(down, 0x58,
			 lower_32_bits(scratch + GK_VDEC_EXT_BASE_PMV_OFF) >> 4);
	gk_vdec_down_put(down, 0x5c, lower_32_bits(cur->pmv.dma) >> 4);
	gk_vdec_down_put(down, 0x60,
			 lower_32_bits(scratch + GK_VDEC_EXT_BASE_RCN_OFF) >> 4);
	gk_vdec_down_put(down, 0x78,
			 lower_32_bits(scratch + GK_VDEC_EXT_BASE_DBLK_OFF) >> 4);
	gk_vdec_down_put(down, 0x7c, (width_mbs - 1U) |
			 ((height_mbs - 1U) << 16));
	gk_vdec_down_put(down, 0x80, 0);

	/* CORE message table. */
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x70,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x80,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_REPORT_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x90, slice_count);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x500,
			 lower_32_bits(fwd) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x540,
			 lower_32_bits(fwd + frame_end) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x580,
			 lower_32_bits(fwd + uv_offset) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x504,
			 lower_32_bits(bwd) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x544,
			 lower_32_bits(bwd + frame_end) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x584,
			 lower_32_bits(bwd + uv_offset) >> 4);
	for (i = 0; i < 14; i++) {
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x508 + i * 4,
				 lower_32_bits(fwd) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x548 + i * 4,
				 lower_32_bits(fwd + frame_end) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x588 + i * 4,
				 lower_32_bits(fwd + uv_offset) >> 4);
	}
	for (i = 0; i < 3; i++) {
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5cc + i * 4,
				 (width_mbs << 4) | (height_mbs << 20));
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5d8 + i * 4,
				 y_bytes);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5e4 + i * 4,
				 field_gap);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5f0 + i * 4,
				 uv_offset);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5fc + i * 4,
				 pitch);
	}
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x614,
			 lower_32_bits(recon + frame_end) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x618, field_gap);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x61c,
			 lower_32_bits(recon + uv_offset) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x620, 0);
	ctx->job_inner_ram = inner_ram;
	ctx->job_total_units = width_mbs * height_mbs;
	(void)mp;
}

static int gk_mpeg4_encode_slice_messages(
					struct histb_mpeg4_slice_msg *messages,
					u32 message_count)
{
	u32 i;

	if (!messages || message_count > HISTB_MPEG4_MAX_SLICE_MSGS)
		return -EINVAL;
	for (i = 0; i < message_count; i++) {
		if ((messages[i].d[1] | messages[i].d[3] |
		     messages[i].d[7]) & 15U)
			return -EINVAL;
		messages[i].d[1] >>= 4;
		messages[i].d[3] >>= 4;
		messages[i].d[7] >>= 4;
	}
	return 0;
}

static void gk_mpeg4_encode_pic_msg(struct histb_mpeg4_pic_msg *msg)
{
	u32 i;

	for (i = 12; i <= 18; i++)
		msg->d[i] >>= 4;
	msg->d[60] >>= 4;
	msg->d[63] >>= 4;
}

static int gk_mpeg4_build_msg(struct gk_vdec_ctx *ctx,
			       struct gk_vdec_mpeg4 *mp,
			       struct gk_vdec_frame_buf *cur,
			       struct gk_vdec_frame_buf *forward,
			       struct gk_vdec_frame_buf *backward)
{
	struct histb_mpeg4_hw_picture picture = { };
	struct histb_mpeg4_pic_msg pic_msg;
	__le32 *pic = ctx->down_msg.cpu + GK_VDEC_DOWN_PIC_OFF;
	__le32 *slice_words = ctx->down_msg.cpu + GK_VDEC_DOWN_SLICE_OFF;
	dma_addr_t msg_dma = ctx->down_msg.dma + GK_VDEC_DOWN_SLICE_OFF;
	dma_addr_t stream_base = round_down(ctx->bitstream.dma, 16);
	dma_addr_t scratch = mp->scratch.dma;
	u32 width_mbs = DIV_ROUND_UP(mp->frame.vol.width, 16U);
	u32 height_mbs = DIV_ROUND_UP(mp->frame.vol.height, 16U);
	u32 message_count;
	u32 i, j;
	int ret;

	if (!width_mbs || !height_mbs || width_mbs > 512 || height_mbs > 512 ||
	    width_mbs * height_mbs > 0x100000 ||
	    mp->slice_count > GK_VDEC_MAX_UP_REPORTS)
		return -EINVAL;

	picture.frame = mp->frame;
	picture.backward_pmv_addr = lower_32_bits(backward ?
						 backward->pmv.dma : cur->pmv.dma);
	picture.backward_ref_addr = lower_32_bits(backward ?
						 backward->recon.dma : cur->recon.dma);
	picture.current_picture_addr = lower_32_bits(cur->recon.dma);
	picture.current_pmv_addr = lower_32_bits(cur->pmv.dma);
	picture.avm_addr = lower_32_bits(ctx->down_msg.dma +
					 GK_VDEC_DOWN_PIC_OFF);
	picture.dnr_mbinfo_addr = lower_32_bits(scratch + GK_MPEG4_DNR_OFF);
	picture.display_picture_addr = lower_32_bits(cur->recon.dma);
	picture.forward_ref_addr = lower_32_bits(forward ?
						forward->recon.dma : cur->recon.dma);
	picture.itrans_top_addr = lower_32_bits(scratch);
	picture.pmv_top_addr = lower_32_bits(scratch + GK_MPEG4_PMV_TOP_OFF);
	picture.sed_top_addr = lower_32_bits(scratch + GK_MPEG4_SED_TOP_OFF);
	picture.slice_msg_addr = lower_32_bits(msg_dma);
	picture.vam_addr = lower_32_bits(ctx->down_msg.dma);
	picture.y_stride = cur->pitch * 16U;
	picture.uv_offset = cur->y_bytes;
	picture.bug_edge_extend = 0;
	picture.bug_qpel_chroma = 0;
	picture.bug_qpel_chroma2 = 0;

	memset(ctx->down_msg.cpu, 0, GK_VDEC_DOWN_SLICE_OFF);
	memset(ctx->down_msg.cpu + GK_VDEC_DOWN_REPORT_OFF, 0,
	       GK_VDEC_MAX_UP_REPORTS * 4U * sizeof(__le32));
	if ((ctx->bitstream.dma & 15) || (msg_dma & 31))
		return -EINVAL;
	ret = histb_mpeg4_parse_slices(&mp->frame, ctx->bitstream.cpu,
				       mp->au_bytes, lower_32_bits(ctx->bitstream.dma),
				       mp->slices, GK_MPEG4_MAX_SLICES,
				       &mp->slice_count);
	if (ret || !mp->slice_count || mp->slice_count > GK_VDEC_MAX_UP_REPORTS)
		return ret ? -EINVAL : -E2BIG;
	ret = histb_mpeg4_build_pic_msg(&picture, &pic_msg);
	if (ret)
		return -EINVAL;
	ret = histb_mpeg4_build_slice_messages(&mp->frame, mp->slices,
					       mp->slice_count,
					       lower_32_bits(stream_base),
					       lower_32_bits(msg_dma), mp->slice_msgs,
					       HISTB_MPEG4_MAX_SLICE_MSGS,
					       &message_count);
	if (ret || !message_count || message_count > GK_VDEC_MAX_UP_REPORTS)
		return ret ? -EINVAL : -E2BIG;
	ret = gk_mpeg4_encode_slice_messages(mp->slice_msgs, message_count);
	if (ret)
		return ret;
	gk_mpeg4_encode_pic_msg(&pic_msg);
	for (i = 0; i < ARRAY_SIZE(pic_msg.d); i++)
		pic[i] = cpu_to_le32(pic_msg.d[i]);
	for (i = 0; i < message_count; i++)
		for (j = 0; j < ARRAY_SIZE(mp->slice_msgs[i].d); j++)
			slice_words[i * HISTB_MPEG4_SLICE_MSG_WORDS + j] =
				cpu_to_le32(mp->slice_msgs[i].d[j]);
	gk_mpeg4_init_common_msg(ctx, mp, cur, forward, backward,
				 width_mbs, height_mbs, mp->slice_count);
	return 0;
}

static int gk_mpeg4_check_report(struct gk_vdec_ctx *ctx,
				 const struct gk_vdec_hw_result *res)
{
	const __le32 *report = ctx->down_msg.cpu + GK_VDEC_DOWN_REPORT_OFF;
	u32 count = min_t(u32, res->reports, GK_VDEC_MAX_UP_REPORTS);
	u32 expected = ctx->job_total_units ? ctx->job_total_units - 1U : 0;
	u32 i;

	if (!count)
		return -EIO;
	for (i = 0; i < count; i++) {
		u32 end = le32_to_cpu(report[i * 4U + 2]) & GENMASK(19, 0);

		if (end >= expected)
			return 0;
	}
	return -EIO;
}

static int gk_mpeg4_parse_next(struct gk_vdec_ctx *ctx,
				       struct gk_vdec_mpeg4 *mp)
{
	struct histb_mpeg4_parser parser;
	int ret;

	for (;;) {
		parser = mp->parser;
		ret = histb_mpeg4_parse_frame_at(&parser, ctx->bitstream.cpu,
						mp->au_bytes, mp->au_offset,
						&mp->frame, &mp->next_offset);
		if (ret == HISTB_MPEG4_NO_VOP) {
			mp->parser = parser;
			mp->au_offset = mp->au_bytes;
			return 0;
		}
		if (ret == HISTB_MPEG4_END_OF_STREAM) {
			mp->parser = parser;
			mp->au_offset = mp->next_offset;
			mp->drain = true;
			mp->eos = true;
			return 0;
		}
		if (ret)
			return ret == HISTB_MPEG4_NEED_MORE ? -EAGAIN : -EINVAL;
		if (mp->next_offset <= mp->au_offset ||
		    mp->next_offset > mp->au_bytes)
			return -EINVAL;
		mp->parser = parser;
		mp->au_offset = mp->next_offset;
		if (!mp->frame.vop.coded ||
		    mp->frame.vop.coding_type == HISTB_MPEG4_N_VOP)
			continue;
		ret = histb_mpeg4_validate_stateful_frame(&parser,
						ctx->bitstream.cpu, mp->au_bytes,
						&mp->frame);
		if (ret)
			return ret == HISTB_MPEG4_UNSUPPORTED ? -EOPNOTSUPP : -EINVAL;
		mp->have_au = true;
		return 1;
	}
}

static void gk_mpeg4_finish_source(struct gk_vdec_ctx *ctx,
					struct gk_vdec_mpeg4 *mp,
					struct vb2_v4l2_buffer *src, int ret)
{
	if (v4l2_m2m_is_last_draining_src_buf(ctx->fh.m2m_ctx, src)) {
		mp->drain = true;
		mp->eos = true;
	}
	src = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	src->sequence = ctx->src_seq++;
	v4l2_m2m_buf_done(src, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	mp->source_active = false;
	mp->source = NULL;
	mp->au_bytes = 0;
	mp->au_offset = 0;
}

static int gk_mpeg4_plan_decode_output(struct gk_vdec_mpeg4 *mp,
					       u8 slot, u64 timestamp)
{
	struct histb_mpeg4_display_plan plan;
	u8 type = mp->frame.vop.coding_type;
	bool first_anchor = !mp->have_anchor;
	int ret;

	ret = histb_mpeg4_plan_display(&mp->display, type,
					mp->frame.vol.low_delay, first_anchor, false,
					&plan);
	if (ret)
		return -EINVAL;
	if (plan.current_before_pending) {
		gk_mpeg4_queue_output(mp, slot, timestamp, type, plan.current_last);
		if (plan.release_pending)
			gk_mpeg4_queue_output(mp, mp->pending_slot,
					       mp->surface[mp->pending_slot].ref_ts,
					       mp->output_type, plan.pending_last);
	} else {
		if (plan.release_pending)
			gk_mpeg4_queue_output(mp, mp->pending_slot,
					       mp->surface[mp->pending_slot].ref_ts,
					       mp->output_type, plan.pending_last);
		if (plan.release_current)
			gk_mpeg4_queue_output(mp, slot, timestamp, type, plan.current_last);
	}
	if (type != HISTB_MPEG4_B_VOP) {
		mp->earlier_slot = mp->latest_slot;
		mp->latest_slot = slot;
		mp->pending_slot = slot;
	}
	return 0;
}

int gk_vdec_mpeg4_alloc(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_mpeg4 *mp;
	int ret;

	if (ctx->mpeg4)
		return 0;
	mp = kzalloc(sizeof(*mp), GFP_KERNEL);
	if (!mp)
		return -ENOMEM;
	mutex_init(&mp->lock);
	mp->earlier_slot = 0;
	mp->latest_slot = 0;
	mp->pending_slot = 0;
	ret = gk_vdec_dma_alloc(ctx->vdec, &mp->scratch,
				GK_MPEG4_SCRATCH_SIZE, false);
	if (ret) {
		kfree(mp);
		return ret;
	}
	ctx->mpeg4 = mp;
	return 0;
}

void gk_vdec_mpeg4_free(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_mpeg4 *mp = ctx->mpeg4;

	if (!mp)
		return;
	gk_mpeg4_free_surfaces(ctx, mp);
	gk_vdec_dma_free(ctx->vdec, &mp->scratch);
	kfree(mp);
	ctx->mpeg4 = NULL;
}

void gk_vdec_mpeg4_set_capture_configured(struct gk_vdec_ctx *ctx)
{
	if (ctx->mpeg4)
		ctx->mpeg4->capture_configured = true;
}

void gk_vdec_mpeg4_start_streaming(struct gk_vdec_ctx *ctx, bool output)
{
	struct gk_vdec_mpeg4 *mp = ctx->mpeg4;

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

void gk_vdec_mpeg4_stop_streaming(struct gk_vdec_ctx *ctx, bool output)
{
	struct gk_vdec_mpeg4 *mp = ctx->mpeg4;

	if (!mp)
		return;
	mutex_lock(&mp->lock);
	if (output) {
		gk_mpeg4_reset_locked(ctx, mp);
		mp->capture_configured = false;
	} else {
		mp->capture_configured = false;
	}
	mutex_unlock(&mp->lock);
}

int gk_vdec_mpeg4_job_ready(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_mpeg4 *mp = ctx->mpeg4;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (!mp || v4l2_m2m_has_stopped(m2m))
		return 0;
	if (mp->output_count || mp->drain)
		return gk_mpeg4_capture_ready(ctx, mp);
	if (!v4l2_m2m_num_src_bufs_ready(m2m))
		return 0;
	if (mp->have_au)
		return gk_mpeg4_capture_ready(ctx, mp);
	return 1;
}

void gk_vdec_mpeg4_device_run(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct gk_vdec_mpeg4 *mp = ctx->mpeg4;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src;
	struct gk_vdec_frame_buf *cur, *forward = NULL, *backward = NULL;
	struct gk_vdec_hw_result result;
	u32 width, height;
	int slot, ret = 0;

	if (!mp) {
		v4l2_m2m_job_finish(vdec->m2m_dev, m2m);
		return;
	}
	mutex_lock(&mp->lock);
	if (mp->output_count) {
		gk_mpeg4_emit(ctx, mp);
		goto finish;
	}
	if (mp->drain) {
		struct histb_mpeg4_display_plan plan;

		if (histb_mpeg4_plan_drain(&mp->display, &plan)) {
			ret = -EINVAL;
			goto finish;
		}
		if (plan.release_pending)
			gk_mpeg4_queue_output(mp, mp->pending_slot,
					       mp->surface[mp->pending_slot].ref_ts,
					       mp->output_type, plan.pending_last);
		if (mp->output_count) {
			gk_mpeg4_emit(ctx, mp);
			goto finish;
		}
		gk_mpeg4_free_surfaces(ctx, mp);
		mp->have_anchor = false;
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
	if (mp->source_active && mp->source != src) {
		ret = -EINVAL;
		goto source_error;
	}
	if (!mp->source_active) {
		u32 used;

		ret = gk_mpeg4_copy_source(ctx, src, &used);
		if (ret)
			goto source_error;
		mp->source = src;
		mp->source_active = true;
		mp->au_bytes = used;
		mp->au_offset = 0;
		if (!used) {
			mp->drain = true;
			mp->eos = true;
			gk_mpeg4_finish_source(ctx, mp, src, 0);
			goto finish;
		}
	}
	if (!mp->have_au) {
		ret = gk_mpeg4_parse_next(ctx, mp);
		if (ret <= 0) {
			if (ret < 0)
				goto source_error;
			gk_mpeg4_finish_source(ctx, mp, src, 0);
			goto finish;
		}
		gk_mpeg4_update_format(ctx, mp);
		ret = 0;
	}
	if (!gk_mpeg4_capture_ready(ctx, mp)) {
		goto finish;
	}
	if (mp->frame.vop.coding_type == HISTB_MPEG4_P_VOP ||
	    mp->frame.vop.coding_type == HISTB_MPEG4_S_VOP) {
		if (!mp->have_anchor)
			ret = -EINVAL;
		else
			forward = &mp->surface[mp->latest_slot];
	} else if (mp->frame.vop.coding_type == HISTB_MPEG4_B_VOP) {
		if (!mp->have_anchor || mp->earlier_slot == mp->latest_slot)
			ret = -EINVAL;
		else {
			forward = &mp->surface[mp->earlier_slot];
			backward = &mp->surface[mp->latest_slot];
		}
	}
	if (ret)
		goto source_error;
	slot = gk_mpeg4_find_slot(mp);
	if (slot < 0) {
		ret = slot;
		goto source_error;
	}
	width = ALIGN(mp->frame.vol.width, 16U);
	height = ALIGN(mp->frame.vol.height, 16U);
	if (ALIGN(ctx->src_fmt.width, 16U) != width ||
	    ALIGN(ctx->src_fmt.height, 16U) != height ||
	    width < GK_VDEC_MIN_WIDTH || width > GK_VDEC_MAX_WIDTH ||
	    height < GK_VDEC_MIN_HEIGHT || height > GK_VDEC_MAX_HEIGHT) {
		ret = -EINVAL;
		goto source_error;
	}
	ret = gk_mpeg4_ensure_surface(ctx, mp, slot, width, height);
	if (ret)
		goto source_error;
	cur = &mp->surface[slot];
	ret = gk_mpeg4_build_msg(ctx, mp, cur, forward, backward);
	if (!ret) {
		gk_vdec_dma_sync_for_device(vdec, &cur->recon);
		gk_vdec_dma_sync_for_device(vdec, &cur->pmv);
		if (forward) {
			gk_vdec_dma_sync_for_device(vdec, &forward->recon);
			gk_vdec_dma_sync_for_device(vdec, &forward->pmv);
		}
		if (backward && backward != forward) {
			gk_vdec_dma_sync_for_device(vdec, &backward->recon);
			gk_vdec_dma_sync_for_device(vdec, &backward->pmv);
		}
		ret = gk_vdec_hw_submit(vdec, ctx->down_msg.dma,
					ctx->job_inner_ram, &result);
		if (!ret)
			ret = gk_mpeg4_check_report(ctx, &result);
	}
	if (!ret) {
		cur->ref_ts = src->vb2_buf.timestamp;
		ret = gk_mpeg4_plan_decode_output(mp, slot,
						   src->vb2_buf.timestamp);
		if (!ret && mp->frame.vop.coding_type != HISTB_MPEG4_B_VOP)
			mp->have_anchor = true;
	}
	mp->au_offset = mp->next_offset;
	mp->have_au = false;
	if (mp->au_offset >= mp->au_bytes)
		gk_mpeg4_finish_source(ctx, mp, src, ret);
	else if (ret)
		gk_mpeg4_finish_source(ctx, mp, src, ret);
	if (ret)
		dev_err_ratelimited(vdec->dev, "MPEG4 AU decode failed: %d\n", ret);
	if (mp->output_count && gk_mpeg4_capture_ready(ctx, mp))
		gk_mpeg4_emit(ctx, mp);
	goto finish;

source_error:
	mp->have_au = false;
	if (src)
		gk_mpeg4_finish_source(ctx, mp, src, ret ? ret : -EINVAL);
	if (ret)
		dev_err_ratelimited(vdec->dev, "MPEG4 AU parse failed: %d\n", ret);
finish:
	v4l2_m2m_job_finish(vdec->m2m_dev, m2m);
	mutex_unlock(&mp->lock);
}

int gk_vdec_mpeg4_decoder_cmd(struct gk_vdec_ctx *ctx,
				      struct v4l2_decoder_cmd *dc)
{
	struct gk_vdec_mpeg4 *mp = ctx->mpeg4;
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
