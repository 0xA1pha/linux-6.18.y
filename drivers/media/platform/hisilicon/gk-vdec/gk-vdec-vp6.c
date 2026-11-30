// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C Stateful VP6 / VP6F decoder.
 *
 * Syntax, probability-model and 4KiB worker packing are the reviewed
 * CV200 implementation.  The launch-side message is the GK VDH VP6 wire
 * contract: PUB/PIC, MDMA/reference slots, and the common CORE geometry are
 * populated here; no VP6 register programming is duplicated in this file.
 */

#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <media/v4l2-event.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-vdec.h"
#include "../histb-vdec-vp6.h"
#include "../histb-vdec-vp6.c"

#define GK_VP6_SLOTS		3U
#define GK_VP6_TOPS		3U
#define GK_VP6_TOP_SIZE		SZ_1M
#define GK_VP6_PREFIX		16U
#define GK_VP6_MAX_PACKET	(SZ_4M - 1U)
#define GK_VP6_MIN_WIDTH		48U
#define GK_VP6_MIN_HEIGHT	48U

struct gk_vdec_vp6 {
	struct mutex lock;
	struct cv200_vp6_pending model[2];
	struct gk_vdec_dma_buf worker;
	struct gk_vdec_dma_buf tops[GK_VP6_TOPS];
	struct gk_vdec_frame_buf surface[GK_VP6_SLOTS];
	unsigned int committed;
	s8 previous;
	s8 golden;
	s8 display_slot;
	bool have_model;
	bool staged;
	bool output_valid;
	bool drain;
	bool eos;
	bool capture_configured;
	u32 cap_width;
	u32 cap_height;
	u32 coded_width;
	u32 coded_height;
	u32 display_width;
	u32 display_height;
	bool bottom_up;
};

void gk_vdec_vp6_free(struct gk_vdec_ctx *ctx);

static void gk_vp6_free_surface(struct gk_vdec_ctx *ctx,
				struct gk_vdec_frame_buf *surface)
{
	gk_vdec_dma_free(ctx->vdec, &surface->recon);
	gk_vdec_dma_free(ctx->vdec, &surface->pmv);
	memset(surface, 0, sizeof(*surface));
	surface->apc_slot = GK_VDEC_APC_INVALID;
	surface->vp9_slot_id = GK_VDEC_APC_INVALID;
}

static void gk_vp6_free_surfaces(struct gk_vdec_ctx *ctx,
				 struct gk_vdec_vp6 *vp6)
{
	unsigned int i;

	for (i = 0; i < GK_VP6_SLOTS; i++)
		gk_vp6_free_surface(ctx, &vp6->surface[i]);
	vp6->previous = -1;
	vp6->golden = -1;
	vp6->display_slot = -1;
}

static void gk_vp6_reset_state(struct gk_vdec_ctx *ctx,
			       struct gk_vdec_vp6 *vp6)
{
	gk_vp6_free_surfaces(ctx, vp6);
	memset(vp6->model, 0, sizeof(vp6->model));
	vp6->committed = 0;
	vp6->have_model = false;
	vp6->staged = false;
	vp6->output_valid = false;
	vp6->drain = false;
	vp6->eos = false;
	vp6->coded_width = 0;
	vp6->coded_height = 0;
	vp6->display_width = 0;
	vp6->display_height = 0;
	vp6->bottom_up = false;
}

static int gk_vp6_ensure_surface(struct gk_vdec_ctx *ctx,
				  struct gk_vdec_vp6 *vp6, unsigned int slot,
				  u32 coded_width, u32 coded_height,
				  u32 display_width, u32 display_height)
{
	struct gk_vdec_frame_buf *surface = &vp6->surface[slot];
	u32 pitch = gk_vdec_vdh_pitch(coded_width);
	u32 padded_h = ALIGN(coded_height, 64U);
	u32 y_bytes;
	size_t recon_size;
	int ret;

	if (check_mul_overflow(pitch, padded_h, &y_bytes) ||
	    check_add_overflow((size_t)y_bytes * 3U / 2U, (size_t)0x420U,
			       &recon_size))
		return -EOVERFLOW;
	if (surface->recon_valid && surface->width == display_width &&
	    surface->height == display_height && surface->pitch == pitch &&
	    surface->recon.size >= recon_size)
		return 0;

	gk_vp6_free_surface(ctx, surface);
	ret = gk_vdec_dma_alloc(ctx->vdec, &surface->recon, recon_size, true);
	if (ret)
		return ret;

	surface->width = display_width;
	surface->height = display_height;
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

static int gk_vp6_copy_source(struct gk_vdec_ctx *ctx,
			       struct vb2_v4l2_buffer *src, size_t *used)
{
	size_t payload = vb2_get_plane_payload(&src->vb2_buf, 0);
	size_t offset = src->vb2_buf.planes[0].data_offset;
	const u8 *data;
	int ret;

	if (offset > payload || payload - offset > GK_VP6_MAX_PACKET ||
	    payload - offset > GK_VDEC_MAX_BITSTREAM - GK_VP6_PREFIX -
			    GK_VDEC_STREAM_GUARD)
		return -EINVAL;
	*used = payload - offset;
	if (!*used)
		return 0;
	data = vb2_plane_vaddr(&src->vb2_buf, 0);
	if (!data)
		return -EFAULT;
	ret = gk_vdec_ensure_bitstream(ctx, GK_VP6_PREFIX + *used +
				      GK_VDEC_STREAM_GUARD, 0);
	if (ret)
		return ret;
	memset(ctx->bitstream.cpu, 0, GK_VP6_PREFIX);
	memcpy(ctx->bitstream.cpu + GK_VP6_PREFIX, data + offset, *used);
	memset(ctx->bitstream.cpu + GK_VP6_PREFIX + *used, 0,
	       GK_VDEC_STREAM_GUARD);
	return 0;
}

static int gk_vp6_stage(struct gk_vdec_ctx *ctx, struct gk_vdec_vp6 *vp6,
			struct vb2_v4l2_buffer *src)
{
	struct cv200_vp6_pending *pending = &vp6->model[vp6->committed ^ 1U];
	const struct cv200_vp6_model *previous = vp6->have_model ?
		&vp6->model[vp6->committed].model : NULL;
	size_t used;
	int ret;

	ret = gk_vp6_copy_source(ctx, src, &used);
	if (ret)
		return ret;
	if (!used) {
		vp6->drain = true;
		vp6->eos = true;
		return 0;
	}
	ret = cv200_vp6_prepare(ctx->bitstream.cpu + GK_VP6_PREFIX, used,
				previous, pending, vp6->worker.cpu);
	if (ret)
		return ret;
	if ((u32)pending->model.coded_cols * 16U > GK_VDEC_MAX_WIDTH ||
	    (u32)pending->model.coded_rows * 16U > GK_VDEC_MAX_HEIGHT ||
	    (u32)pending->model.coded_cols * 16U < GK_VP6_MIN_WIDTH ||
	    (u32)pending->model.coded_rows * 16U < GK_VP6_MIN_HEIGHT)
		return -EINVAL;
	if (!pending->model.display_cols ||
	    pending->model.display_cols > pending->model.coded_cols)
		pending->model.display_cols = pending->model.coded_cols;
	if (!pending->model.display_rows ||
	    pending->model.display_rows > pending->model.coded_rows)
		pending->model.display_rows = pending->model.coded_rows;
	vp6->staged = true;
	return 1;
}

static void gk_vp6_set_geometry(struct gk_vdec_ctx *ctx,
				struct gk_vdec_vp6 *vp6,
				const struct cv200_vp6_pending *pending)
{
	u32 coded_width = (u32)pending->model.coded_cols * 16U;
	u32 coded_height = (u32)pending->model.coded_rows * 16U;
	u32 display_width = min((u32)pending->model.display_cols * 16U,
					coded_width);
	u32 display_height = min((u32)pending->model.display_rows * 16U,
					coded_height);
	bool coded_changed = vp6->coded_width != coded_width ||
				     vp6->coded_height != coded_height;
	bool display_changed = vp6->display_width != display_width ||
				       vp6->display_height != display_height;
	unsigned int i;

	if (!coded_changed && !display_changed)
		return;
	if (coded_changed)
		gk_vp6_free_surfaces(ctx, vp6);
	else if (display_changed)
		for (i = 0; i < GK_VP6_SLOTS; i++) {
			vp6->surface[i].width = display_width;
			vp6->surface[i].height = display_height;
		}
	vp6->coded_width = coded_width;
	vp6->coded_height = coded_height;
	vp6->display_width = display_width;
	vp6->display_height = display_height;
	ctx->src_fmt.width = coded_width;
	ctx->src_fmt.height = coded_height;
	ctx->dst_fmt.width = display_width;
	ctx->dst_fmt.height = display_height;
	gk_vdec_fill_cap_fmt(&ctx->dst_fmt, &ctx->src_fmt);
	vp6->capture_configured = vp6->cap_width == vp6->display_width &&
				  vp6->cap_height == vp6->display_height;
	v4l2_event_queue_fh(&ctx->fh, &(struct v4l2_event){
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	});
}

static void gk_vp6_write_common(struct gk_vdec_ctx *ctx,
				struct gk_vdec_vp6 *vp6,
				const struct cv200_vp6_pending *pending,
				unsigned int slot)
{
	const struct cv200_vp6_model *model = &pending->model;
	const struct cv200_vp6_picture *pic = &pending->picture;
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct gk_vdec_frame_buf *cur = &vp6->surface[slot];
	dma_addr_t down_dma = ctx->down_msg.dma;
	dma_addr_t stream = ctx->bitstream.dma + GK_VP6_PREFIX;
	dma_addr_t packet = stream;
	dma_addr_t cursor = packet + pic->cursor;
	dma_addr_t aligned = round_down(cursor, 16);
	dma_addr_t coeff = packet + pic->first_end;
	dma_addr_t stream_base = aligned - 16;
	dma_addr_t recon = cur->recon.dma;
	dma_addr_t golden = vp6->golden < 0 ? recon :
		vp6->surface[vp6->golden].recon.dma;
	dma_addr_t previous = vp6->previous < 0 ? recon :
		vp6->surface[vp6->previous].recon.dma;
	void *down = ctx->down_msg.cpu;
	__le32 *pic_msg = down + GK_VDEC_DOWN_PIC_OFF;
	u32 pitch = cur->pitch;
	u32 y_bytes = cur->y_bytes;
	u32 coded_cols = model->coded_cols;
	u32 coded_rows = model->coded_rows;
	u32 total_mbs = coded_cols * coded_rows;
	u32 chroma = y_bytes;
	u32 local = (u32)((cursor & 15) * 8);
	u32 rewind = pic->count + 8;
	unsigned int i;

 	memset(down, 0, GK_VDEC_DOWN_SLICE_OFF);
 	memset(down + GK_VDEC_DOWN_REPORT_OFF, 0,
 	       GK_VDEC_MAX_UP_REPORTS * 4U * sizeof(__le32));
 	memset(down + GK_VDEC_DOWN_PIC_OFF, 0, 0x200U);
	/* Common GK PUB (hal_vp6_write_pub_msg). */
	gk_vdec_down_put(down, 0x08, 0x41000000U | ((total_mbs - 1U) & 0xfffffU));
	gk_vdec_down_put(down, 0x0c, 0x0000c00aU);
	gk_vdec_down_put(down, 0x10,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_PIC_OFF) >> 4);
	gk_vdec_down_put(down, 0x18, lower_32_bits(stream_base) >> 4);
	gk_vdec_down_put(down, 0x20,
			 (gk_vdec_uv_order_override >= 0) ?
			 (u32)gk_vdec_uv_order_override : 1U);
	gk_vdec_down_put(down, 0x24, lower_32_bits(recon) >> 4);
	gk_vdec_down_put(down, 0x28, pitch);
	gk_vdec_down_put(down, 0x30, y_bytes);
	gk_vdec_down_put(down, 0x50,
			 lower_32_bits(recon + y_bytes * 3U / 2U) >> 4);
	gk_vdec_down_put(down, 0x54, lower_32_bits(vdec->ext_mem.dma +
					 GK_VDEC_EXT_SCRATCH_OFF +
					 GK_VDEC_EXT_BASE_SED_OFF) >> 4);
	gk_vdec_down_put(down, 0x58, lower_32_bits(vdec->ext_mem.dma +
					 GK_VDEC_EXT_SCRATCH_OFF +
					 GK_VDEC_EXT_BASE_PMV_OFF) >> 4);
 	/* VP6 has context-level top banks, not a per-surface PMV. */
 	gk_vdec_down_put(down, 0x5c, 0);
	gk_vdec_down_put(down, 0x60, lower_32_bits(vdec->ext_mem.dma +
					 GK_VDEC_EXT_SCRATCH_OFF +
					 GK_VDEC_EXT_BASE_RCN_OFF) >> 4);
	gk_vdec_down_put(down, 0x78, lower_32_bits(vdec->ext_mem.dma +
					 GK_VDEC_EXT_SCRATCH_OFF +
					 GK_VDEC_EXT_BASE_DBLK_OFF) >> 4);
	gk_vdec_down_put(down, 0x7c, (coded_cols - 1U) |
					 ((coded_rows - 1U) << 16));
	gk_vdec_down_put(down, 0x80, 0);

	/* Common CORE and the VP6 MDMA/slot planes. */
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x70,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x80,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_REPORT_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x90, 1U);
	for (i = 0; i < 16; i++) {
		dma_addr_t rdma = i == 0 ? previous : golden;

		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x500 + i * 4,
				 lower_32_bits(rdma) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x540 + i * 4,
				 lower_32_bits(rdma + y_bytes * 3U / 2U) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x580 + i * 4,
				 lower_32_bits(rdma + chroma) >> 4);
	}
	for (i = 0; i < 3; i++) {
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5c0 + i * 4, 0);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5cc + i * 4,
				 (coded_cols << 4) | (coded_rows << 20));
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5d8 + i * 4,
				 y_bytes);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5e4 + i * 4,
				 chroma);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5f0 + i * 4, 0);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5fc + i * 4,
				 pitch);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x608 + i * 4, 0);
	}
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x614,
			 lower_32_bits(recon + y_bytes * 3U / 2U) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x618, chroma);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x61c,
			 lower_32_bits(recon + chroma) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x620, 0);

	/* VP6 PIC fields (hal_vp6_write_pic_msg). */
	pic_msg[0] = cpu_to_le32(!pic->key);
	pic_msg[1] = cpu_to_le32((coded_cols - 1U) |
				 ((coded_rows - 1U) << 16));
	pic_msg[2] = cpu_to_le32(model->version | ((u32)model->profile << 5) |
					 ((u32)pic->separated << 7) |
					 ((u32)pic->huffman << 8) |
					 ((u32)((model->deblock & 2U) >> 1) << 9));
	pic_msg[3] = cpu_to_le32(model->filter_selection |
					 ((u32)model->vector << 5) |
					 ((u32)model->variance << 8) |
					 ((u32)model->filter_mode << 18));
	pic_msg[4] = cpu_to_le32((pic->quant & 0xfU) |
					 ((u32)pic->dc_quant << 4) |
					 ((u32)pic->ac_quant << 12));
	pic_msg[8] = cpu_to_le32(pic->value);
	pic_msg[9] = cpu_to_le32(pic->range | ((u32)pic->count << 16));
	pic_msg[16] = cpu_to_le32(pic->first_bits |
					 (((local + 128U - rewind) & 127U) << 25));
	pic_msg[17] = cpu_to_le32(local < rewind ? 0U : 1U);
	if (pic->second_bits) {
		pic_msg[20] = cpu_to_le32(pic->second_bits |
					 (((u32)coeff & 15U) << 28));
		pic_msg[21] = cpu_to_le32(lower_32_bits(round_down(coeff, 16) -
							stream_base) >> 4);
	}
	pic_msg[32] = cpu_to_le32(lower_32_bits(recon) >> 4);
	pic_msg[34] = cpu_to_le32(lower_32_bits(golden) >> 4);
	pic_msg[35] = cpu_to_le32(lower_32_bits(previous) >> 4);
	pic_msg[39] = cpu_to_le32(lower_32_bits(vp6->worker.dma) >> 4);
}

static int gk_vp6_check_report(struct gk_vdec_ctx *ctx,
				const struct gk_vdec_hw_result *res)
{
	const __le32 *report = ctx->down_msg.cpu + GK_VDEC_DOWN_REPORT_OFF;
	u32 count = min_t(u32, res->reports, GK_VDEC_MAX_UP_REPORTS);
	u32 covered = 0;
	unsigned int i;

	if (!count)
		return -EIO;
	for (i = 0; i < count; i++) {
		u32 status = le32_to_cpu(report[i * 4U]);
		u32 start = le32_to_cpu(report[i * 4U + 1U]) & U16_MAX;
		u32 end = le32_to_cpu(report[i * 4U + 2U]) & U16_MAX;

		if ((status & U16_MAX) || start != covered || end < start ||
		    end >= ctx->job_total_units)
			return -EIO;
		covered = end + 1U;
	}
	return covered == ctx->job_total_units ? 0 : -EIO;
}

static bool gk_vp6_capture_ready(struct gk_vdec_ctx *ctx,
				 struct gk_vdec_vp6 *vp6)
{
	struct vb2_queue *cap = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);

	if (!vb2_is_streaming(cap) || !v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx))
		return false;
	return vp6->capture_configured ||
		(vp6->cap_width == vp6->display_width &&
		 vp6->cap_height == vp6->display_height);
}

static void gk_vp6_flip_capture(struct gk_vdec_ctx *ctx,
				 struct gk_vdec_frame_buf *surface,
				 struct vb2_v4l2_buffer *dst)
{
	u8 *base = vb2_plane_vaddr(&dst->vb2_buf, 0);
	u32 stride = ctx->dst_fmt.bytesperline;
	u32 height = min(surface->height, ctx->dst_fmt.height);
	u32 chroma_height = DIV_ROUND_UP(height, 2U);
	u32 y, x;

	if (!base || !stride || !height)
		return;
	for (y = 0; y < height / 2U; y++) {
		u8 *top = base + (size_t)y * stride;
		u8 *bottom = base + (size_t)(height - 1U - y) * stride;

		for (x = 0; x < stride; x++)
			swap(top[x], bottom[x]);
	}
	base += (size_t)stride * ctx->dst_fmt.height;
	for (y = 0; y < chroma_height / 2U; y++) {
		u8 *top = base + (size_t)y * stride;
		u8 *bottom = base + (size_t)(chroma_height - 1U - y) * stride;

		for (x = 0; x < stride; x++)
			swap(top[x], bottom[x]);
	}
}

static void gk_vp6_emit(struct gk_vdec_ctx *ctx, struct gk_vdec_vp6 *vp6)
{
	struct vb2_v4l2_buffer *dst;
	struct gk_vdec_frame_buf *surface;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	dst = v4l2_m2m_next_dst_buf(m2m);
	if (!dst || !vp6->output_valid || vp6->display_slot < 0)
		return;
	surface = &vp6->surface[vp6->display_slot];
	dst = v4l2_m2m_dst_buf_remove(m2m);
	gk_vdec_present_frame(ctx, surface, dst);
 	if (vp6->bottom_up)
 		gk_vp6_flip_capture(ctx, surface, dst);
	dst->vb2_buf.timestamp = surface->ref_ts;
	dst->sequence = ctx->dst_seq++;
	dst->field = V4L2_FIELD_NONE;
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
	dst->flags |= vp6->model[vp6->committed].picture.key ?
		V4L2_BUF_FLAG_KEYFRAME : V4L2_BUF_FLAG_PFRAME;
	vp6->output_valid = false;
	vp6->display_slot = -1;
	if (vp6->drain) {
		vp6->drain = false;
		if (vp6->eos) {
			dst->flags |= V4L2_BUF_FLAG_LAST;
			v4l2_m2m_mark_stopped(m2m);
			v4l2_event_queue_fh(&ctx->fh, &gk_vdec_eos_event);
			vp6->eos = false;
		}
	}
	v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
}

int gk_vdec_vp6_alloc(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_vp6 *vp6;
	unsigned int i;
	int ret;

	if (ctx->vp6)
		return 0;
	vp6 = kzalloc(sizeof(*vp6), GFP_KERNEL);
	if (!vp6)
		return -ENOMEM;
	mutex_init(&vp6->lock);
	vp6->previous = -1;
	vp6->golden = -1;
	vp6->display_slot = -1;
 	vp6->bottom_up = ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6;
	ctx->vp6 = vp6;
	ret = gk_vdec_dma_alloc(ctx->vdec, &vp6->worker,
				CV200_VP6_WORKER_SIZE, false);
	for (i = 0; !ret && i < GK_VP6_TOPS; i++)
		ret = gk_vdec_dma_alloc(ctx->vdec, &vp6->tops[i],
					GK_VP6_TOP_SIZE, false);
	if (ret) {
		gk_vdec_vp6_free(ctx);
		return ret;
	}
	return 0;
}

void gk_vdec_vp6_free(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_vp6 *vp6 = ctx->vp6;
	unsigned int i;

	if (!vp6)
		return;
	gk_vp6_free_surfaces(ctx, vp6);
	for (i = 0; i < GK_VP6_TOPS; i++)
		gk_vdec_dma_free(ctx->vdec, &vp6->tops[i]);
	gk_vdec_dma_free(ctx->vdec, &vp6->worker);
	kfree(vp6);
	ctx->vp6 = NULL;
}

void gk_vdec_vp6_set_capture_configured(struct gk_vdec_ctx *ctx)
{
	if (ctx->vp6)
		ctx->vp6->capture_configured = true;
}

void gk_vdec_vp6_start_streaming(struct gk_vdec_ctx *ctx, bool output)
{
	struct gk_vdec_vp6 *vp6 = ctx->vp6;

	if (!vp6)
		return;
 	if (output)
 		vp6->bottom_up = ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6;
	mutex_lock(&vp6->lock);
	if (!output) {
		vp6->cap_width = ctx->dst_fmt.width;
		vp6->cap_height = ctx->dst_fmt.height;
		if (vp6->cap_width == vp6->display_width &&
		    vp6->cap_height == vp6->display_height)
			vp6->capture_configured = true;
	}
	mutex_unlock(&vp6->lock);
}

void gk_vdec_vp6_stop_streaming(struct gk_vdec_ctx *ctx, bool output)
{
	struct gk_vdec_vp6 *vp6 = ctx->vp6;

	if (!vp6)
		return;
	mutex_lock(&vp6->lock);
	if (output)
		gk_vp6_reset_state(ctx, vp6);
	else
		vp6->capture_configured = false;
	mutex_unlock(&vp6->lock);
}

int gk_vdec_vp6_job_ready(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_vp6 *vp6 = ctx->vp6;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (!vp6 || v4l2_m2m_has_stopped(m2m))
		return 0;
	if (vp6->output_valid || vp6->drain)
		return gk_vp6_capture_ready(ctx, vp6);
	if (!v4l2_m2m_num_src_bufs_ready(m2m))
		return 0;
	return !vp6->staged || gk_vp6_capture_ready(ctx, vp6);
}

void gk_vdec_vp6_device_run(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_vp6 *vp6 = ctx->vp6;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct gk_vdec_hw_result res;
	struct vb2_v4l2_buffer *src;
	const struct cv200_vp6_pending *pending;
	unsigned int slot;
	bool prepared = false;
	int ret = 0;

	if (!vp6) {
		v4l2_m2m_job_finish(ctx->vdec->m2m_dev, m2m);
		return;
	}
	mutex_lock(&vp6->lock);
	if (vp6->output_valid) {
		gk_vp6_emit(ctx, vp6);
		goto finish;
	}
	if (vp6->drain) {
		if (gk_vp6_capture_ready(ctx, vp6) && vp6->display_slot >= 0)
			gk_vp6_emit(ctx, vp6);
		else if (!vp6->output_valid) {
			vp6->drain = false;
			if (vp6->eos) {
				v4l2_m2m_mark_stopped(m2m);
				gk_vdec_complete_empty_last(ctx);
				vp6->eos = false;
			}
		}
		goto finish;
	}
	src = v4l2_m2m_next_src_buf(m2m);
	if (!src)
		goto finish;
	if (!vp6->staged) {
		ret = gk_vp6_stage(ctx, vp6, src);
		if (ret <= 0)
			goto source_done;
		pending = &vp6->model[vp6->committed ^ 1U];
		gk_vp6_set_geometry(ctx, vp6, pending);
	}
	if (!gk_vp6_capture_ready(ctx, vp6))
		goto finish;
	pending = &vp6->model[vp6->committed ^ 1U];
	for (slot = 0; slot < GK_VP6_SLOTS; slot++)
		if ((s8)slot != vp6->previous && (s8)slot != vp6->golden &&
		    (s8)slot != vp6->display_slot)
			break;
	if (slot == GK_VP6_SLOTS) {
		ret = -EBUSY;
		goto source_done;
	}
	ret = gk_vp6_ensure_surface(ctx, vp6, slot, vp6->coded_width,
					vp6->coded_height, vp6->display_width,
					vp6->display_height);
	if (ret)
		goto source_done;
	gk_vp6_write_common(ctx, vp6, pending, slot);
	gk_vdec_dma_sync_for_device(ctx->vdec, &vp6->surface[slot].recon);
	gk_vdec_dma_sync_for_device(ctx->vdec, &vp6->worker);
	for (unsigned int i = 0; i < GK_VP6_TOPS; i++)
		gk_vdec_dma_sync_for_device(ctx->vdec, &vp6->tops[i]);
	ctx->job_inner_ram = false;
	ctx->job_total_units = (u32)pending->model.coded_cols *
			       pending->model.coded_rows;
	ret = gk_vdec_hw_submit(ctx->vdec, ctx->down_msg.dma,
				ctx->job_inner_ram, &res);
	if (!ret)
		ret = gk_vp6_check_report(ctx, &res);
	prepared = true;
source_done:
	if (!ret && prepared) {
		vp6->committed ^= 1U;
		vp6->have_model = true;
		vp6->previous = slot;
		if (pending->picture.golden_refresh)
			vp6->golden = slot;
		vp6->surface[slot].ref_ts = src->vb2_buf.timestamp;
		vp6->display_slot = slot;
		vp6->output_valid = true;
		vp6->staged = false;
 	} else if (ret) {
 		/* Pending syntax/model state is scratch; retain the last commit. */
 		vp6->staged = false;
	}
	if (src) {
		if (v4l2_m2m_is_last_draining_src_buf(m2m, src)) {
			vp6->drain = true;
			vp6->eos = true;
		}
		src = v4l2_m2m_src_buf_remove(m2m);
		src->sequence = ctx->src_seq++;
		v4l2_m2m_buf_done(src, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	}
	if (vp6->output_valid && gk_vp6_capture_ready(ctx, vp6))
		gk_vp6_emit(ctx, vp6);
finish:
	v4l2_m2m_job_finish(ctx->vdec->m2m_dev, m2m);
	mutex_unlock(&vp6->lock);
}

int gk_vdec_vp6_decoder_cmd(struct gk_vdec_ctx *ctx,
				struct v4l2_decoder_cmd *dc)
{
	struct gk_vdec_vp6 *vp6 = ctx->vp6;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	int ret = 0;

	if (!vp6)
		return -EINVAL;
	mutex_lock(&vp6->lock);
	if (dc->cmd == V4L2_DEC_CMD_START) {
		if (m2m->is_draining && !v4l2_m2m_has_stopped(m2m))
			ret = -EBUSY;
		else {
			v4l2_m2m_clear_state(m2m);
			vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(m2m));
			vp6->capture_configured = true;
			vp6->drain = false;
			vp6->eos = false;
		}
	} else if (dc->cmd == V4L2_DEC_CMD_STOP) {
		if (m2m->is_draining)
			ret = -EBUSY;
		else {
			m2m->last_src_buf = v4l2_m2m_last_src_buf(m2m);
			m2m->is_draining = true;
			if (!m2m->last_src_buf) {
				vp6->drain = true;
				vp6->eos = true;
			}
		}
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&vp6->lock);
	if (!ret)
		v4l2_m2m_try_schedule(m2m);
	return ret;
}
