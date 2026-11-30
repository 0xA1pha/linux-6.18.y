// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C V4L2 M2M stateless video decoder core.
 *
 * Completely independent from HiSilicon CV200/MV310 histb-vdec so shared
 * HiSilicon platforms have zero regression surface.
 */

#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>
#if IS_ENABLED(CONFIG_VIDEOBUF2_VMALLOC)
#include <media/videobuf2-vmalloc.h>
#endif

#include "gk-vdec.h"

int gk_vdec_uv_order_override = -1;
module_param_named(uv_order, gk_vdec_uv_order_override, int, 0644);
MODULE_PARM_DESC(uv_order, "Override VDH DOWN+0x20 uv_order (-1=default NV21, 0/1/2/3=test)");

int gk_vdec_force_linear = -1;
module_param_named(force_linear, gk_vdec_force_linear, int, 0644);
MODULE_PARM_DESC(force_linear, "Override VDH linear output (-1=auto tiled, 0=tiled, 1=linear)");

static const u32 gk_vdec_out_formats[] = {
	V4L2_PIX_FMT_H264_SLICE,
	V4L2_PIX_FMT_HEVC_SLICE,
	V4L2_PIX_FMT_VP9_FRAME,
	V4L2_PIX_FMT_MPEG2_SLICE,
	V4L2_PIX_FMT_MPEG1,
	V4L2_PIX_FMT_MPEG4,
	V4L2_PIX_FMT_VC1_ANNEX_G,
	V4L2_PIX_FMT_VC1_ANNEX_L,
	V4L2_PIX_FMT_VP6,
	V4L2_PIX_FMT_VP6F,
	V4L2_PIX_FMT_VP8_FRAME,
	V4L2_PIX_FMT_AVS_SLICE,
	V4L2_PIX_FMT_AVS2,
};


static const u32 gk_vdec_cap_formats[] = {
	V4L2_PIX_FMT_NV12,
	V4L2_PIX_FMT_NV21,
	V4L2_PIX_FMT_P010,
};

const struct v4l2_event gk_vdec_eos_event = {
	.type = V4L2_EVENT_EOS,
};

bool gk_vdec_src_is_stateful(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_AVS2 ||
	       fourcc == V4L2_PIX_FMT_MPEG1 ||
	       fourcc == V4L2_PIX_FMT_MPEG4 ||
	       fourcc == V4L2_PIX_FMT_VC1_ANNEX_G ||
	       fourcc == V4L2_PIX_FMT_VC1_ANNEX_L ||
	       fourcc == V4L2_PIX_FMT_VP6 ||
	       fourcc == V4L2_PIX_FMT_VP6F;
}


static bool gk_vdec_src_supports_10bit(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_HEVC_SLICE ||
	       fourcc == V4L2_PIX_FMT_VP9_FRAME ||
	       fourcc == V4L2_PIX_FMT_AVS2;
}

/* ---------- DMA & frame buffer management ---------- */

int gk_vdec_dma_alloc(struct gk_vdec_dev *vdec, struct gk_vdec_dma_buf *buf,
		      size_t size, bool noncoherent)
{
	memset(buf, 0, sizeof(*buf));
	if (!size)
		return -EINVAL;

	if (noncoherent)
		buf->cpu = dma_alloc_noncoherent(vdec->dev, size, &buf->dma,
						 DMA_BIDIRECTIONAL, GFP_KERNEL);
	else
		buf->cpu = dma_alloc_coherent(vdec->dev, size, &buf->dma,
					      GFP_KERNEL);
	if (!buf->cpu)
		return -ENOMEM;

	if (!gk_vdec_dma_ok(buf->dma, size)) {
		dev_err(vdec->dev, "DMA allocation %pad+%#zx exceeds 2 GiB SMMU range\n",
			&buf->dma, size);
		buf->size = size;
		buf->noncoherent = noncoherent;
		gk_vdec_dma_free(vdec, buf);
		return -ERANGE;
	}

	buf->size = size;
	buf->noncoherent = noncoherent;
	return 0;
}

void gk_vdec_dma_free(struct gk_vdec_dev *vdec, struct gk_vdec_dma_buf *buf)
{
	if (!buf->cpu)
		return;
	if (buf->noncoherent)
		dma_free_noncoherent(vdec->dev, buf->size, buf->cpu, buf->dma,
				     DMA_BIDIRECTIONAL);
	else
		dma_free_coherent(vdec->dev, buf->size, buf->cpu, buf->dma);
	memset(buf, 0, sizeof(*buf));
}

void gk_vdec_dma_sync_for_device(struct gk_vdec_dev *vdec,
				 struct gk_vdec_dma_buf *buf)
{
	if (buf->noncoherent && buf->cpu)
		dma_sync_single_for_device(vdec->dev, buf->dma, buf->size,
					   DMA_BIDIRECTIONAL);
}

void gk_vdec_dma_sync_for_cpu(struct gk_vdec_dev *vdec,
			      struct gk_vdec_dma_buf *buf)
{
	if (buf->noncoherent && buf->cpu)
		dma_sync_single_for_cpu(vdec->dev, buf->dma, buf->size,
					DMA_BIDIRECTIONAL);
}

int gk_vdec_ensure_bitstream(struct gk_vdec_ctx *ctx, size_t required,
			     size_t preserve)
{
	struct gk_vdec_dma_buf repl;
	size_t alloc_size;
	int ret;

	if (ctx->bitstream.size >= required)
		return 0;

	alloc_size = ALIGN(required, SZ_64K);
	ret = gk_vdec_dma_alloc(ctx->vdec, &repl, alloc_size, false);
	if (ret)
		return ret;

	if (ctx->bitstream.cpu && preserve)
		memcpy(repl.cpu, ctx->bitstream.cpu, preserve);
	gk_vdec_dma_free(ctx->vdec, &ctx->bitstream);
	ctx->bitstream = repl;
	return 0;
}

size_t gk_vdec_ebsp_to_rbsp(u8 *dst, const u8 *src, size_t size)
{
	size_t i, start = 0, written = 0;

	for (i = 2; i + 1 < size; i++) {
		if (src[i] != 3 || src[i - 1] || src[i - 2] || src[i + 1] > 3)
			continue;
		memcpy(dst + written, src + start, i - start);
		written += i - start;
		start = i + 1;
		i += 2;
	}
	memcpy(dst + written, src + start, size - start);
	return written + size - start;
}

static void gk_vdec_reclaim_frame_bufs(struct gk_vdec_ctx *ctx,
				       struct gk_vdec_frame_buf *target,
				       size_t recon_size, size_t pmv_size,
				       bool want_direct, bool reclaim_non_apc)
{
	struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	unsigned int i;

	for (i = 0; i < cap_vq->max_num_buffers; i++) {
		struct vb2_buffer *vb = cap_vq->bufs[i];
		struct gk_vdec_frame_buf *cand;

		if (!vb)
			continue;
		cand = vb2_to_gk_frame(to_vb2_v4l2_buffer(vb));
		if (cand == target || cand->apc_slot != GK_VDEC_APC_INVALID)
			continue;
		if (!cand->recon.cpu && !cand->pmv.cpu)
			continue;
		/*
		 * For codecs where references can reappear outside the current
		 * request DPB (H.264 MMCO, VP9 8-slot DPB), only reclaim buffers
		 * that userspace has already re-queued for overwrite.
		 */
		if (!reclaim_non_apc && vb->state != VB2_BUF_STATE_QUEUED)
			continue;

		/* Steal matching recon+pmv directly into target to avoid CMA churn */
		if (!want_direct && !target->recon.cpu && !target->pmv.cpu &&
		    cand->recon.cpu && cand->recon.size >= recon_size &&
		    cand->pmv.cpu && cand->pmv.size >= pmv_size) {
			target->recon = cand->recon;
			target->pmv = cand->pmv;
			memset(&cand->recon, 0, sizeof(cand->recon));
			memset(&cand->pmv, 0, sizeof(cand->pmv));
			cand->recon_valid = false;
			cand->direct_capture = false;
			continue;
		}

		gk_vdec_release_frame_buf(ctx, cand);
	}
}

int gk_vdec_ensure_frame_buf(struct gk_vdec_ctx *ctx,
			     struct gk_vdec_frame_buf *frame,
			     struct vb2_v4l2_buffer *dst,
			     u32 width, u32 height, bool linear, bool ten_bit,
			     bool reclaim_non_apc)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	u32 pitch = gk_vdec_vdh_pitch(width);
	u32 padded_h = ALIGN(height, 64U);
	u32 y_bytes = linear ? (pitch * height) : (pitch * padded_h);
	u32 stride_2b = ten_bit ? (pitch >> 2) : 0U;
	u32 offset_2b = ten_bit ? (y_bytes * 3U / 2U) : 0U;
	u32 y_bytes_2b = ten_bit ? ((pitch * padded_h) >> 2) : 0U;
	size_t recon_size = ((size_t)y_bytes + y_bytes_2b) * 3U / 2U + SZ_1K;
	size_t pmv_size = ALIGN((size_t)ALIGN(width, 64U) * padded_h / 4U + 256U, 128U);
	dma_addr_t dst_dma = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	size_t dst_size = vb2_plane_size(&dst->vb2_buf, 0);
	bool want_direct;
	int ret;

	/*
	 * Direct zero-copy decode into CAPTURE vb2 buffer when:
	 *  - 8-bit linear output enabled
	 *  - CAPTURE format matches VDH native NV21 (or NV12 if uv_order==0 test)
	 *  - CAPTURE buffer stride == VDH pitch and size covers VDH padded layout
	 */
	want_direct = linear && !ten_bit &&
		      ctx->dst_fmt.bytesperline == pitch &&
		      dst_size >= recon_size &&
		      gk_vdec_dma_ok(dst_dma, dst_size) &&
		      IS_ALIGNED(dst_dma, 16) &&
		      (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_NV21 ||
		       (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_NV12 &&
			gk_vdec_uv_order_override == 0));

	if (frame->recon_valid &&
	    frame->width == width && frame->height == height &&
	    frame->pitch == pitch && frame->linear == linear &&
	    frame->ten_bit == ten_bit &&
	    frame->direct_capture == want_direct &&
	    frame->pmv.size >= pmv_size &&
	    (want_direct || frame->recon.size >= recon_size)) {
		gk_vdec_reclaim_frame_bufs(ctx, frame, recon_size, pmv_size,
					   want_direct, reclaim_non_apc);
		return 0;
	}

	gk_vdec_release_frame_buf(ctx, frame);
	gk_vdec_reclaim_frame_bufs(ctx, frame, recon_size, pmv_size,
				   want_direct, reclaim_non_apc);

	if (!want_direct && !frame->recon.cpu) {
		/* Cached non-coherent recon enables fast CPU detile+UV swap */
		ret = gk_vdec_dma_alloc(vdec, &frame->recon, recon_size, true);
		if (ret)
			return ret;
	}

	if (!frame->pmv.cpu) {
		ret = gk_vdec_dma_alloc(vdec, &frame->pmv, pmv_size, false);
		if (ret) {
			gk_vdec_dma_free(vdec, &frame->recon);
			return ret;
		}
	}

	frame->width = width;
	frame->height = height;
	frame->pitch = pitch;
	frame->y_bytes = y_bytes;
	frame->stride_2b = stride_2b;
	frame->offset_2b = offset_2b;
	frame->y_bytes_2b = y_bytes_2b;
	frame->linear = linear;
	frame->ten_bit = ten_bit;
	frame->direct_capture = want_direct;
	frame->recon_valid = true;
	return 0;
}

void gk_vdec_release_frame_buf(struct gk_vdec_ctx *ctx,
			       struct gk_vdec_frame_buf *frame)
{
	if (frame->apc_slot >= 0 && frame->apc_slot < GK_VDEC_DPB_SIZE &&
	    ctx->apc[frame->apc_slot] == frame)
		ctx->apc[frame->apc_slot] = NULL;
	frame->apc_slot = GK_VDEC_APC_INVALID;
	frame->vp9_slot_id = GK_VDEC_APC_INVALID;
	frame->avs.valid = false;
	frame->recon_valid = false;
	frame->direct_capture = false;
	gk_vdec_dma_free(ctx->vdec, &frame->recon);
	gk_vdec_dma_free(ctx->vdec, &frame->pmv);
}

void gk_vdec_reset_apc(struct gk_vdec_ctx *ctx)
{
	unsigned int i;

	for (i = 0; i < GK_VDEC_DPB_SIZE; i++) {
		if (ctx->apc[i]) {
			ctx->apc[i]->apc_slot = GK_VDEC_APC_INVALID;
			ctx->apc[i] = NULL;
		}
	}
}

/* Fast 64-bit SWAR byte-pair swap (VU <-> UV) */
static void gk_vdec_copy_swap_uv(u8 *dst, const u8 *src, size_t bytes)
{
	size_t i = 0;

	if (IS_ALIGNED((uintptr_t)dst | (uintptr_t)src, 8)) {
		u64 *d64 = (u64 *)dst;
		const u64 *s64 = (const u64 *)src;
		size_t n = bytes >> 3;

		for (i = 0; i < n; i++) {
			u64 v = s64[i];

			d64[i] = ((v & 0x00ff00ff00ff00ffULL) << 8) |
				 ((v >> 8) & 0x00ff00ff00ff00ffULL);
		}
		i <<= 3;
	}
	for (; i + 1 < bytes; i += 2) {
		dst[i] = src[i + 1];
		dst[i + 1] = src[i];
	}
}

/*
 * Detile GK6323 VDH 64x16 Y / 64x8 C bank-swizzled tiles (factory g_row_map_table_y/c):
 *   Y tile (tx, ty): mapped_row = (y & 15) ^ ((tx & 3) << 2)
 *   C tile (tx, ty): mapped_row = (yc & 7) ^ ((tx & 1) << 2)
 */
static void gk_vdec_detile_y(u8 *dst, u32 dst_stride, const u8 *src,
			     u32 src_pitch, u32 width, u32 height)
{
	u32 tiles_x = width >> 6;
	u32 tail = width & 63U;
	u32 y, tx;

	for (y = 0; y < height; y++) {
		u32 ty = y >> 4;
		u32 ry = y & 15U;
		const u8 *trow = src + (size_t)ty * src_pitch * 16U;
		u8 *drow = dst + (size_t)y * dst_stride;

		for (tx = 0; tx < tiles_x; tx++) {
			u32 mr = ry ^ ((tx & 3U) << 2);

			memcpy(drow + (tx << 6),
			       trow + ((size_t)tx << 10) + (mr << 6), 64);
		}
		if (tail) {
			u32 mr = ry ^ ((tiles_x & 3U) << 2);

			memcpy(drow + (tiles_x << 6),
			       trow + ((size_t)tiles_x << 10) + (mr << 6), tail);
		}
	}
}

static void gk_vdec_detile_uv(u8 *dst, u32 dst_stride, const u8 *src,
			      u32 src_pitch, u32 width, u32 c_height,
			      bool swap_uv)
{
	u32 tiles_x = width >> 6;
	u32 tail = width & 63U;
	u32 yc, tx;

	for (yc = 0; yc < c_height; yc++) {
		u32 ty = yc >> 3;
		u32 ry = yc & 7U;
		const u8 *trow = src + (size_t)ty * src_pitch * 8U;
		u8 *drow = dst + (size_t)yc * dst_stride;

		for (tx = 0; tx < tiles_x; tx++) {
			u32 mr = ry ^ ((tx & 1U) << 2);
			const u8 *s = trow + ((size_t)tx << 9) + (mr << 6);

			if (swap_uv)
				gk_vdec_copy_swap_uv(drow + (tx << 6), s, 64);
			else
				memcpy(drow + (tx << 6), s, 64);
		}
		if (tail) {
			u32 mr = ry ^ ((tiles_x & 1U) << 2);
			const u8 *s = trow + ((size_t)tiles_x << 9) + (mr << 6);

			if (swap_uv)
				gk_vdec_copy_swap_uv(drow + (tiles_x << 6), s, tail);
			else
				memcpy(drow + (tiles_x << 6), s, tail);
		}
	}
}

/*
 * Detile GK6323 VDH 10-bit 8+2b tiled NV21 -> linear P010 (16-bit LE, upper 10 bits, NV12 UV).
 * High 8-bit plane uses 64x16 Y / 64x8 C bank-swizzled tiles; low 2-bit plane uses
 * 64x2 (32-byte) blocks matching factory pdt_get_ynb_data / pdt_get_cnb_data.
 */
static void gk_vdec_detile_p010(__le16 *dst, u32 dst_stride_u16, u32 dst_h,
				const struct gk_vdec_frame_buf *frame,
				u32 copy_w, u32 copy_h, bool swap_uv)
{
	const u8 *src = frame->recon.cpu;
	const u8 *src_c = src + frame->y_bytes;
	const u8 *low_y = src + frame->offset_2b;
	const u8 *low_c = low_y + frame->y_bytes_2b;
	u32 pitch = frame->pitch;
	u32 s2b = frame->stride_2b;
	__le16 *dst_uv = dst + (size_t)dst_stride_u16 * dst_h;
	u32 y, yc, col, k;

	for (y = 0; y < copy_h; y++) {
		u32 ty = y >> 4;
		u32 ry = y & 15U;
		const u8 *htrow = src + (size_t)ty * pitch * 16U;
		const u8 *ltrow = low_y + (size_t)(y >> 1) * s2b * 2U + ((y & 1U) << 4);
		__le16 *drow = dst + (size_t)y * dst_stride_u16;

		for (col = 0; col < copy_w; col += 64U) {
			u32 tx = col >> 6;
			u32 mr = ry ^ ((tx & 3U) << 2);
			const u8 *hi = htrow + ((size_t)tx << 10) + (mr << 6);
			const u8 *lo = ltrow + ((size_t)tx << 5);
			u32 len = min_t(u32, copy_w - col, 64U);

			for (k = 0; k + 4U <= len; k += 4U) {
				u8 l = lo[k >> 2];

				drow[col + k + 0] = cpu_to_le16(((u16)hi[k + 0] << 8) |
								((u16)(l & 3U) << 6));
				drow[col + k + 1] = cpu_to_le16(((u16)hi[k + 1] << 8) |
								((u16)((l >> 2) & 3U) << 6));
				drow[col + k + 2] = cpu_to_le16(((u16)hi[k + 2] << 8) |
								((u16)((l >> 4) & 3U) << 6));
				drow[col + k + 3] = cpu_to_le16(((u16)hi[k + 3] << 8) |
								((u16)((l >> 6) & 3U) << 6));
			}
			for (; k < len; k++) {
				u8 l = (lo[k >> 2] >> ((k & 3U) * 2U)) & 3U;

				drow[col + k] = cpu_to_le16(((u16)hi[k] << 8) | ((u16)l << 6));
			}
		}
	}

	for (yc = 0; yc < DIV_ROUND_UP(copy_h, 2U); yc++) {
		u32 ty = yc >> 3;
		u32 ry = yc & 7U;
		const u8 *htrow = src_c + (size_t)ty * pitch * 8U;
		const u8 *ltrow = low_c + (size_t)(yc >> 1) * s2b * 2U + ((yc & 1U) << 4);
		__le16 *drow = dst_uv + (size_t)yc * dst_stride_u16;
		u32 c_w = ALIGN(copy_w, 2U);

		for (col = 0; col < c_w; col += 64U) {
			u32 tx = col >> 6;
			u32 mr = ry ^ ((tx & 1U) << 2);
			const u8 *hi = htrow + ((size_t)tx << 9) + (mr << 6);
			const u8 *lo = ltrow + ((size_t)tx << 5);
			u32 len = min_t(u32, c_w - col, 64U);

			for (k = 0; k + 2U <= len; k += 2U) {
				u8 l = lo[k >> 2];
				u32 sh = (k & 3U) * 2U;
				u16 s0 = ((u16)hi[k + 0] << 8) | ((u16)((l >> sh) & 3U) << 6);
				u16 s1 = ((u16)hi[k + 1] << 8) | ((u16)((l >> (sh + 2U)) & 3U) << 6);

				if (swap_uv) {
					drow[col + k + 0] = cpu_to_le16(s1);
					drow[col + k + 1] = cpu_to_le16(s0);
				} else {
					drow[col + k + 0] = cpu_to_le16(s0);
					drow[col + k + 1] = cpu_to_le16(s1);
				}
			}
		}
	}
}

void gk_vdec_present_frame(struct gk_vdec_ctx *ctx,
			   struct gk_vdec_frame_buf *frame,
			   struct vb2_v4l2_buffer *dst)
{
	u32 dst_stride = ctx->dst_fmt.bytesperline;
	u32 dst_h = ctx->dst_fmt.height;
	size_t payload = (size_t)dst_stride * (dst_h + DIV_ROUND_UP(dst_h, 2U));
	u32 copy_w = min(frame->width, ctx->dst_fmt.width);
	u32 copy_h = min(frame->height, dst_h);
	u8 *dst_cpu, *src_cpu, *src_uv, *dst_uv;
	u32 y;
	bool swap_uv;

	if (frame->direct_capture) {
		vb2_set_plane_payload(&dst->vb2_buf, 0, payload);
		return;
	}

	dst_cpu = vb2_plane_vaddr(&dst->vb2_buf, 0);
	if (!dst_cpu || !frame->recon.cpu) {
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		return;
	}

	gk_vdec_dma_sync_for_cpu(ctx->vdec, &frame->recon);

	if (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_P010 && frame->ten_bit) {
		swap_uv = (gk_vdec_uv_order_override != 0);
		gk_vdec_detile_p010((__le16 *)dst_cpu, dst_stride / sizeof(__le16),
				    dst_h, frame, copy_w, copy_h, swap_uv);
		vb2_set_plane_payload(&dst->vb2_buf, 0, payload);
		return;
	}

	src_cpu = frame->recon.cpu;
	src_uv = src_cpu + frame->y_bytes;
	dst_uv = dst_cpu + (size_t)dst_stride * dst_h;
	swap_uv = (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_NV12) &&
		  (gk_vdec_uv_order_override != 0);

	if (!frame->linear) {
		gk_vdec_detile_y(dst_cpu, dst_stride, src_cpu, frame->pitch,
				 copy_w, copy_h);
		if (frame->monochrome)
			memset(dst_uv, 0x80, (size_t)dst_stride * DIV_ROUND_UP(dst_h, 2U));
		else
			gk_vdec_detile_uv(dst_uv, dst_stride, src_uv,
					  frame->pitch, copy_w,
					  DIV_ROUND_UP(copy_h, 2U), swap_uv);
		vb2_set_plane_payload(&dst->vb2_buf, 0, payload);
		return;
	}

	if (dst_stride == frame->pitch && copy_h == frame->height) {
		memcpy(dst_cpu, src_cpu, (size_t)dst_stride * copy_h);
	} else {
		for (y = 0; y < copy_h; y++)
			memcpy(dst_cpu + (size_t)y * dst_stride,
			       src_cpu + (size_t)y * frame->pitch,
			       copy_w);
	}

	if (frame->monochrome) {
		memset(dst_uv, 0x80, (size_t)dst_stride * (dst_h / 2U));
	} else if (dst_stride == frame->pitch && copy_h == frame->height) {
		size_t uv_bytes = (size_t)dst_stride * (copy_h / 2U);

		if (swap_uv)
			gk_vdec_copy_swap_uv(dst_uv, src_uv, uv_bytes);
		else
			memcpy(dst_uv, src_uv, uv_bytes);
	} else {
		for (y = 0; y < copy_h / 2U; y++) {
			if (swap_uv)
				gk_vdec_copy_swap_uv(dst_uv + (size_t)y * dst_stride,
						     src_uv + (size_t)y * frame->pitch,
						     copy_w);
			else
				memcpy(dst_uv + (size_t)y * dst_stride,
				       src_uv + (size_t)y * frame->pitch,
				       copy_w);
		}
	}

	vb2_set_plane_payload(&dst->vb2_buf, 0, payload);
}

void *gk_vdec_find_ctrl_data(struct gk_vdec_ctx *ctx, u32 id)
{
	struct v4l2_ctrl *ctrl = v4l2_ctrl_find(&ctx->ctrl_handler, id);

	return ctrl ? ctrl->p_cur.p : NULL;
}

struct gk_vdec_frame_buf *gk_vdec_find_ref_by_ts(struct gk_vdec_ctx *ctx,
						 u64 ts)
{
	struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
	struct vb2_buffer *vb;

	vb = vb2_find_buffer(cap_vq, ts);
	if (!vb)
		return NULL;
	return vb2_to_gk_frame(to_vb2_v4l2_buffer(vb));
}

/* ---------- V4L2 Format Negotiation ---------- */

static bool gk_vdec_src_mb_aligned(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_H264_SLICE;
}

void gk_vdec_fill_cap_fmt(struct v4l2_pix_format *pix,
			  const struct v4l2_pix_format *src)
{
	bool mb_align = gk_vdec_src_mb_aligned(src->pixelformat);
	u32 w = pix->width ?: src->width;
	u32 h = pix->height ?: src->height;
	bool p010 = (pix->pixelformat == V4L2_PIX_FMT_P010) &&
		    gk_vdec_src_supports_10bit(src->pixelformat);

	if (mb_align) {
		w = ALIGN(w, 16U);
		h = ALIGN(h, 16U);
	}
	w = clamp_t(u32, w, GK_VDEC_MIN_WIDTH, GK_VDEC_MAX_WIDTH);
	h = clamp_t(u32, h, GK_VDEC_MIN_HEIGHT, GK_VDEC_MAX_HEIGHT);

	if (p010) {
		pix->pixelformat = V4L2_PIX_FMT_P010;
		pix->bytesperline = ALIGN(w, 2U) * 2U;
		pix->sizeimage = pix->bytesperline * (h + DIV_ROUND_UP(h, 2U));
	} else {
		if (pix->pixelformat != V4L2_PIX_FMT_NV21)
			pix->pixelformat = V4L2_PIX_FMT_NV12;
		if (gk_vdec_force_linear == 1) {
			u32 pitch = gk_vdec_vdh_pitch(w);
			u32 padded_h = ALIGN(h, 64U);

			pix->bytesperline = pitch;
			pix->sizeimage = pitch * padded_h * 3U / 2U + SZ_1K;
		} else {
			pix->bytesperline = ALIGN(w, 64U);
			pix->sizeimage = pix->bytesperline * (h + DIV_ROUND_UP(h, 2U));
		}
	}

	pix->width = w;
	pix->height = h;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = src->colorspace ?: V4L2_COLORSPACE_REC709;
	pix->ycbcr_enc = src->ycbcr_enc;
	pix->quantization = src->quantization;
	pix->xfer_func = src->xfer_func;
}

static void gk_vdec_fill_out_fmt(struct v4l2_pix_format *pix)
{
	u32 fourcc = pix->pixelformat;
	u32 w = pix->width ?: GK_VDEC_DEFAULT_WIDTH;
	u32 h = pix->height ?: GK_VDEC_DEFAULT_HEIGHT;
	unsigned int i;
	bool valid = false;

	for (i = 0; i < ARRAY_SIZE(gk_vdec_out_formats); i++) {
		if (gk_vdec_out_formats[i] == fourcc) {
			valid = true;
			break;
		}
	}
	if (!valid)
		fourcc = V4L2_PIX_FMT_H264_SLICE;

	if (gk_vdec_src_mb_aligned(fourcc)) {
		w = ALIGN(w, 16U);
		h = ALIGN(h, 16U);
	}
	w = clamp_t(u32, w, GK_VDEC_MIN_WIDTH, GK_VDEC_MAX_WIDTH);
	h = clamp_t(u32, h, GK_VDEC_MIN_HEIGHT, GK_VDEC_MAX_HEIGHT);

	pix->pixelformat = fourcc;
	pix->width = w;
	pix->height = h;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = 0;
	{
		u32 max_out = (w <= 1920U && h <= 1088U) ?
			      SZ_2M : (GK_VDEC_MAX_BITSTREAM / 2U);

		pix->sizeimage = clamp_t(u32,
					 pix->sizeimage ?: GK_VDEC_DEFAULT_BITSTREAM,
					 SZ_64K, max_out);
	}
	if (!pix->colorspace)
		pix->colorspace = V4L2_COLORSPACE_REC709;
}

/* ---------- V4L2 M2M device_run ---------- */

void gk_vdec_complete_empty_last(struct gk_vdec_ctx *ctx)
{
	struct vb2_v4l2_buffer *dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

	if (dst) {
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
	}
	v4l2_event_queue_fh(&ctx->fh, &gk_vdec_eos_event);
}

static int gk_vdec_job_ready(void *priv)
{
	struct gk_vdec_ctx *ctx = priv;

	switch (ctx->src_fmt.pixelformat) {
	case V4L2_PIX_FMT_AVS2:
		return gk_vdec_avs2_job_ready(ctx);
	case V4L2_PIX_FMT_MPEG1:
		return gk_vdec_mpeg1_job_ready(ctx);
	case V4L2_PIX_FMT_MPEG4:
		return gk_vdec_mpeg4_job_ready(ctx);
	case V4L2_PIX_FMT_VC1_ANNEX_G:
	case V4L2_PIX_FMT_VC1_ANNEX_L:
		return gk_vdec_vc1_job_ready(ctx);
	case V4L2_PIX_FMT_VP6:
	case V4L2_PIX_FMT_VP6F:
		return gk_vdec_vp6_job_ready(ctx);
	default:
		return 1;
	}
}

static void gk_vdec_device_run(void *priv)
{
	struct gk_vdec_ctx *ctx = priv;
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct vb2_v4l2_buffer *src, *dst;
	struct media_request *src_req;
	struct gk_vdec_hw_result res;
	bool run_hw = false;
	bool held;
	int ret;

	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_AVS2) {
		gk_vdec_avs2_device_run(ctx);
		return;
	}
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG1) {
		gk_vdec_mpeg1_device_run(ctx);
		return;
	}
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG4) {
		gk_vdec_mpeg4_device_run(ctx);
		return;
	}
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_G ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_L) {
		gk_vdec_vc1_device_run(ctx);
		return;
	}
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6 ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6F) {
		gk_vdec_vp6_device_run(ctx);
		return;
	}

	src = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (!src || !dst)
		return;

	src_req = src->vb2_buf.req_obj.req;
	if (src_req)
		v4l2_ctrl_request_setup(src_req, &ctx->ctrl_handler);

	switch (ctx->src_fmt.pixelformat) {
	case V4L2_PIX_FMT_H264_SLICE:
		ret = gk_vdec_h264_run(ctx, src, dst, &run_hw);
		break;
	case V4L2_PIX_FMT_HEVC_SLICE:
		ret = gk_vdec_hevc_run(ctx, src, dst, &run_hw);
		break;
	case V4L2_PIX_FMT_VP9_FRAME:
		ret = gk_vdec_vp9_run(ctx, src, dst, &run_hw);
		break;
	case V4L2_PIX_FMT_MPEG2_SLICE:
		ret = gk_vdec_mpeg2_run(ctx, src, dst, &run_hw);
		break;
	case V4L2_PIX_FMT_VP8_FRAME:
		ret = gk_vdec_vp8_run(ctx, src, dst, &run_hw);
		break;
	case V4L2_PIX_FMT_AVS_SLICE:
		ret = gk_vdec_avs_run(ctx, src, dst, &run_hw);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	if (src_req)
		v4l2_ctrl_request_complete(src_req, &ctx->ctrl_handler);

	if (ret) {
		dev_err_ratelimited(vdec->dev, "codec 0x%08x prepare failed: %d\n",
				    ctx->src_fmt.pixelformat, ret);
		gk_vdec_h264_reset_state(ctx);
		gk_vdec_mpeg2_reset_state(ctx);
		ctx->vp9_pending_valid = false;
		ctx->vp8_pending_valid = false;
		vb2_to_gk_frame(dst)->avs.valid = false;
		src->flags &= ~V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF;
		v4l2_m2m_buf_copy_metadata(src, dst, true);
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		v4l2_m2m_buf_done_and_job_finish(vdec->m2m_dev, ctx->fh.m2m_ctx,
						 VB2_BUF_STATE_ERROR);
		return;
	}

	if (!run_hw) {
		/* Non-final slice of multi-slice frame: hold CAPTURE, return OUTPUT */
		src->flags |= V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF;
		v4l2_m2m_buf_done_and_job_finish(vdec->m2m_dev, ctx->fh.m2m_ctx,
						 VB2_BUF_STATE_DONE);
		return;
	}

	ret = gk_vdec_hw_submit(vdec, ctx->down_msg.dma, ctx->job_inner_ram, &res);
	if (!ret) {
		switch (ctx->src_fmt.pixelformat) {
		case V4L2_PIX_FMT_HEVC_SLICE:
			gk_vdec_hevc_check_report(ctx, &res);
			break;
		case V4L2_PIX_FMT_VP9_FRAME:
			gk_vdec_vp9_check_report(ctx, &res);
			gk_vdec_vp9_commit_state(ctx);
			break;
		case V4L2_PIX_FMT_MPEG2_SLICE:
			gk_vdec_mpeg2_check_report(ctx, &res);
			break;
		case V4L2_PIX_FMT_VP8_FRAME:
			gk_vdec_vp8_check_report(ctx, &res);
			gk_vdec_vp8_commit_state(ctx);
			break;
		case V4L2_PIX_FMT_AVS_SLICE:
			gk_vdec_avs_check_report(ctx, &res);
			gk_vdec_avs_commit_state(ctx, vb2_to_gk_frame(dst));
			break;
		default:
			gk_vdec_h264_check_report(ctx, &res);
			break;
		}
	}

	held = (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_H264_SLICE) &&
	       ctx->h264_pending_field;

	v4l2_m2m_buf_copy_metadata(src, dst, true);
	src->sequence = ctx->src_seq++;

	if (!ret) {
		if (held) {
			src->flags |= V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF;
		} else {
			src->flags &= ~V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF;
			gk_vdec_present_frame(ctx, vb2_to_gk_frame(dst), dst);
			dst->sequence = ctx->dst_seq++;
		}
		v4l2_m2m_buf_done_and_job_finish(vdec->m2m_dev, ctx->fh.m2m_ctx,
						 VB2_BUF_STATE_DONE);
	} else {
		gk_vdec_h264_reset_state(ctx);
		gk_vdec_mpeg2_reset_state(ctx);
		ctx->vp9_pending_valid = false;
		ctx->vp8_pending_valid = false;
		vb2_to_gk_frame(dst)->avs.valid = false;
		src->flags &= ~V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF;
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		v4l2_m2m_buf_done_and_job_finish(vdec->m2m_dev, ctx->fh.m2m_ctx,
						 VB2_BUF_STATE_ERROR);
	}
}

static const struct v4l2_m2m_ops gk_vdec_m2m_ops = {
	.device_run	= gk_vdec_device_run,
	.job_ready	= gk_vdec_job_ready,
};

/* ---------- VB2 Queue Operations ---------- */

static int gk_vdec_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			       unsigned int *nplanes, unsigned int sizes[],
			       struct device *alloc_devs[])
{
	struct gk_vdec_ctx *ctx = vb2_get_drv_priv(vq);
	u32 size = V4L2_TYPE_IS_OUTPUT(vq->type) ?
		   ctx->src_fmt.sizeimage : ctx->dst_fmt.sizeimage;

	if (!V4L2_TYPE_IS_OUTPUT(vq->type) &&
	    gk_vdec_src_is_stateful(ctx->src_fmt.pixelformat) &&
	    !*nbuffers)
		*nbuffers = 2U;

	if (*nplanes)
		return (*nplanes == 1 && sizes[0] >= size) ? 0 : -EINVAL;

	*nplanes = 1;
	sizes[0] = size;
	return 0;
}

static int gk_vdec_buf_out_validate(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	vbuf->field = V4L2_FIELD_NONE;
	return 0;
}

static int gk_vdec_buf_prepare(struct vb2_buffer *vb)
{
	struct gk_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	u32 size = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) ?
		   ctx->src_fmt.sizeimage : ctx->dst_fmt.sizeimage;

	if (vb2_plane_size(vb, 0) < size)
		return -EINVAL;
	if (!V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
		vb2_set_plane_payload(vb, 0, size);
	return 0;
}

static void gk_vdec_buf_cleanup(struct vb2_buffer *vb)
{
	struct gk_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	if (!V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
		gk_vdec_release_frame_buf(ctx,
					  vb2_to_gk_frame(to_vb2_v4l2_buffer(vb)));
}

static int gk_vdec_buf_init(struct vb2_buffer *vb)
{
	if (!V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type)) {
		struct gk_vdec_frame_buf *frame =
			vb2_to_gk_frame(to_vb2_v4l2_buffer(vb));
		frame->apc_slot = GK_VDEC_APC_INVALID;
		frame->vp9_slot_id = GK_VDEC_APC_INVALID;
	}
	return 0;
}

static void gk_vdec_buf_queue(struct vb2_buffer *vb)
{
	struct gk_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void gk_vdec_buf_request_complete(struct vb2_buffer *vb)
{
	struct gk_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	if (vb->req_obj.req)
		v4l2_ctrl_request_complete(vb->req_obj.req, &ctx->ctrl_handler);
}

static int gk_vdec_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct gk_vdec_ctx *ctx = vb2_get_drv_priv(vq);
	bool is_output = V4L2_TYPE_IS_OUTPUT(vq->type);

	if (is_output) {
		ctx->src_seq = 0;
		gk_vdec_h264_reset_state(ctx);
		gk_vdec_vp9_reset_state(ctx);
		gk_vdec_mpeg2_reset_state(ctx);
		gk_vdec_vp8_reset_state(ctx);
		if (!ctx->down_msg.cpu) {
			int ret = gk_vdec_dma_alloc(ctx->vdec, &ctx->down_msg,
						    GK_VDEC_DOWN_SIZE, false);

			if (ret)
				return ret;
		}
		if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_AVS2) {
			int ret = gk_vdec_avs2_alloc(ctx);

			if (ret)
				return ret;
		} else if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG1) {
			int ret = gk_vdec_mpeg1_alloc(ctx);

			if (ret)
				return ret;
		} else if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG4) {
			int ret = gk_vdec_mpeg4_alloc(ctx);

			if (ret)
				return ret;
		} else if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_G ||
			   ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_L) {
			int ret = gk_vdec_vc1_alloc(ctx);

			if (ret)
				return ret;
		} else if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6 ||
			   ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6F) {
			int ret = gk_vdec_vp6_alloc(ctx);

			if (ret)
				return ret;
		}
	} else {
		ctx->dst_seq = 0;
	}

	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_AVS2)
		gk_vdec_avs2_start_streaming(ctx, is_output);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG1)
		gk_vdec_mpeg1_start_streaming(ctx, is_output);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG4)
		gk_vdec_mpeg4_start_streaming(ctx, is_output);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_G ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_L)
		gk_vdec_vc1_start_streaming(ctx, is_output);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6 ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6F)
		gk_vdec_vp6_start_streaming(ctx, is_output);
	return 0;
}

static void gk_vdec_stop_streaming(struct vb2_queue *vq)
{
	struct gk_vdec_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;
	bool is_output = V4L2_TYPE_IS_OUTPUT(vq->type);

	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_AVS2)
		gk_vdec_avs2_stop_streaming(ctx, is_output);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG1)
		gk_vdec_mpeg1_stop_streaming(ctx, is_output);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG4)
		gk_vdec_mpeg4_stop_streaming(ctx, is_output);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_G ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_L)
		gk_vdec_vc1_stop_streaming(ctx, is_output);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6 ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6F)
		gk_vdec_vp6_stop_streaming(ctx, is_output);

	if (is_output) {
		gk_vdec_h264_reset_state(ctx);
		gk_vdec_vp9_reset_state(ctx);
		gk_vdec_mpeg2_reset_state(ctx);
		gk_vdec_vp8_reset_state(ctx);
		while ((vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx))) {
			if (vbuf->vb2_buf.req_obj.req)
				v4l2_ctrl_request_complete(vbuf->vb2_buf.req_obj.req,
							   &ctx->ctrl_handler);
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
		}
		if (gk_vdec_src_is_stateful(ctx->src_fmt.pixelformat))
			v4l2_m2m_clear_state(ctx->fh.m2m_ctx);
	} else {
		gk_vdec_h264_reset_apc(ctx);
		while ((vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx))) {
			vbuf->is_held = false;
			v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
		}
	}
}


static const struct vb2_ops gk_vdec_qops = {
	.queue_setup		= gk_vdec_queue_setup,
	.buf_out_validate	= gk_vdec_buf_out_validate,
	.buf_init		= gk_vdec_buf_init,
	.buf_prepare		= gk_vdec_buf_prepare,
	.buf_cleanup		= gk_vdec_buf_cleanup,
	.buf_queue		= gk_vdec_buf_queue,
	.buf_request_complete	= gk_vdec_buf_request_complete,
	.start_streaming	= gk_vdec_start_streaming,
	.stop_streaming		= gk_vdec_stop_streaming,
	.wait_prepare		= vb2_ops_wait_prepare,
	.wait_finish		= vb2_ops_wait_finish,
};

static int gk_vdec_queue_init(void *priv, struct vb2_queue *src_vq,
			      struct vb2_queue *dst_vq)
{
	struct gk_vdec_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &gk_vdec_qops;
#if IS_ENABLED(CONFIG_VIDEOBUF2_VMALLOC)
	src_vq->mem_ops = &vb2_vmalloc_memops;
#else
	src_vq->mem_ops = &vb2_dma_contig_memops;
#endif
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->vdec->dev_mutex;
	src_vq->dev = ctx->vdec->dev;
	src_vq->supports_requests = true;
	src_vq->requires_requests = true;
	src_vq->subsystem_flags = VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct gk_vdec_frame_buf);
	dst_vq->ops = &gk_vdec_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->vdec->dev_mutex;
	dst_vq->dev = ctx->vdec->dev;

	return vb2_queue_init(dst_vq);
}

/* ---------- V4L2 IOCTLs ---------- */

static int gk_vdec_querycap(struct file *file, void *priv,
			    struct v4l2_capability *cap)
{
	strscpy(cap->driver, GK_VDEC_NAME, sizeof(cap->driver));
	strscpy(cap->card, "Goke GK6323V100C VDH decoder", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:" GK_VDEC_NAME, sizeof(cap->bus_info));
	return 0;
}

static int gk_vdec_enum_fmt_out(struct file *file, void *priv,
				struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(gk_vdec_out_formats))
		return -EINVAL;
	f->pixelformat = gk_vdec_out_formats[f->index];
	return 0;
}

static int gk_vdec_enum_fmt_cap(struct file *file, void *priv,
				struct v4l2_fmtdesc *f)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));
	u32 count = gk_vdec_src_supports_10bit(ctx->src_fmt.pixelformat) ?
		    ARRAY_SIZE(gk_vdec_cap_formats) :
		    (ARRAY_SIZE(gk_vdec_cap_formats) - 1U);

	if (f->index >= count)
		return -EINVAL;
	f->pixelformat = gk_vdec_cap_formats[f->index];
	return 0;
}

static int gk_vdec_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));

	if (V4L2_TYPE_IS_OUTPUT(f->type))
		f->fmt.pix = ctx->src_fmt;
	else
		f->fmt.pix = ctx->dst_fmt;
	return 0;
}

static int gk_vdec_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));

	if (V4L2_TYPE_IS_OUTPUT(f->type))
		gk_vdec_fill_out_fmt(&f->fmt.pix);
	else
		gk_vdec_fill_cap_fmt(&f->fmt.pix, &ctx->src_fmt);
	return 0;
}

static int gk_vdec_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);

	if (vb2_is_busy(vq))
		return -EBUSY;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		struct vb2_queue *peer_vq =
			v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);
		bool stateful;

		if (vb2_is_busy(peer_vq))
			return -EBUSY;

		gk_vdec_fill_out_fmt(&f->fmt.pix);
		ctx->src_fmt = f->fmt.pix;
		stateful = gk_vdec_src_is_stateful(ctx->src_fmt.pixelformat);
		vq->supports_requests = !stateful;
		vq->requires_requests = !stateful;
		if (stateful)
			vq->subsystem_flags &=
				~VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF;
		else
			vq->subsystem_flags |=
				VB2_V4L2_FL_SUPPORTS_M2M_HOLD_CAPTURE_BUF;

		v4l2_m2m_set_src_buffered(ctx->fh.m2m_ctx, stateful);
		v4l2_m2m_set_dst_buffered(ctx->fh.m2m_ctx, stateful);
		ctx->fh.m2m_ctx->ignore_cap_streaming = stateful;

		if (ctx->src_fmt.pixelformat != V4L2_PIX_FMT_AVS2) {
			gk_vdec_avs2_free(ctx);
			ctx->avs2_ten_bit = false;
		}
		if (ctx->src_fmt.pixelformat != V4L2_PIX_FMT_MPEG1)
			gk_vdec_mpeg1_free(ctx);
		if (ctx->src_fmt.pixelformat != V4L2_PIX_FMT_MPEG4)
			gk_vdec_mpeg4_free(ctx);
		if (ctx->src_fmt.pixelformat != V4L2_PIX_FMT_VC1_ANNEX_G &&
		    ctx->src_fmt.pixelformat != V4L2_PIX_FMT_VC1_ANNEX_L)
			gk_vdec_vc1_free(ctx);
		if (ctx->src_fmt.pixelformat != V4L2_PIX_FMT_VP6 &&
		    ctx->src_fmt.pixelformat != V4L2_PIX_FMT_VP6F)
			gk_vdec_vp6_free(ctx);

		ctx->dst_fmt.width = ctx->src_fmt.width;
		ctx->dst_fmt.height = ctx->src_fmt.height;
		gk_vdec_fill_cap_fmt(&ctx->dst_fmt, &ctx->src_fmt);
	} else {
		gk_vdec_fill_cap_fmt(&f->fmt.pix, &ctx->src_fmt);
		ctx->dst_fmt = f->fmt.pix;
		if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_AVS2)
			gk_vdec_avs2_set_capture_configured(ctx);
		if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG1)
			gk_vdec_mpeg1_set_capture_configured(ctx);
		if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG4)
			gk_vdec_mpeg4_set_capture_configured(ctx);
		if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_G ||
		    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_L)
			gk_vdec_vc1_set_capture_configured(ctx);
		if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6 ||
		    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6F)
			gk_vdec_vp6_set_capture_configured(ctx);
	}
	return 0;
}

static int gk_vdec_enum_framesizes(struct file *file, void *priv,
				   struct v4l2_frmsizeenum *fsize)
{
	unsigned int i;
	bool found = false;

	if (fsize->index != 0)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(gk_vdec_out_formats); i++)
		if (gk_vdec_out_formats[i] == fsize->pixel_format)
			found = true;
	for (i = 0; i < ARRAY_SIZE(gk_vdec_cap_formats); i++)
		if (gk_vdec_cap_formats[i] == fsize->pixel_format)
			found = true;
	if (!found)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = GK_VDEC_MIN_WIDTH;
	fsize->stepwise.max_width = GK_VDEC_MAX_WIDTH;
	fsize->stepwise.step_width = gk_vdec_src_mb_aligned(fsize->pixel_format) ? 16 : 1;
	fsize->stepwise.min_height = GK_VDEC_MIN_HEIGHT;
	fsize->stepwise.max_height = GK_VDEC_MAX_HEIGHT;
	fsize->stepwise.step_height = gk_vdec_src_mb_aligned(fsize->pixel_format) ? 16 : 1;
	return 0;
}

static int gk_vdec_g_selection(struct file *file, void *priv,
			       struct v4l2_selection *s)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));
	u32 disp_w = ctx->dst_fmt.width;
	u32 disp_h = ctx->dst_fmt.height;

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
		if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_AVS2)
			gk_vdec_avs2_get_display_size(ctx, &disp_w, &disp_h);
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = disp_w;
		s->r.height = disp_h;
		return 0;
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_COMPOSE_PADDED:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->dst_fmt.width;
		s->r.height = ctx->dst_fmt.height;
		return 0;
	default:
		return -EINVAL;
	}
}

static int gk_vdec_try_decoder_cmd(struct file *file, void *priv,
				   struct v4l2_decoder_cmd *dc)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));

	if (gk_vdec_src_is_stateful(ctx->src_fmt.pixelformat))
		return v4l2_m2m_ioctl_try_decoder_cmd(file, priv, dc);
	return v4l2_m2m_ioctl_stateless_try_decoder_cmd(file, priv, dc);
}

static int gk_vdec_decoder_cmd(struct file *file, void *priv,
			       struct v4l2_decoder_cmd *dc)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file_to_v4l2_fh(file));
	int ret;

	ret = gk_vdec_try_decoder_cmd(file, priv, dc);
	if (ret)
		return ret;

	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_AVS2)
		return gk_vdec_avs2_decoder_cmd(ctx, dc);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG1)
		return gk_vdec_mpeg1_decoder_cmd(ctx, dc);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_MPEG4)
		return gk_vdec_mpeg4_decoder_cmd(ctx, dc);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_G ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_L)
		return gk_vdec_vc1_decoder_cmd(ctx, dc);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6 ||
	    ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VP6F)
		return gk_vdec_vp6_decoder_cmd(ctx, dc);

	return v4l2_m2m_ioctl_stateless_decoder_cmd(file, priv, dc);
}

static int gk_vdec_subscribe_event(struct v4l2_fh *fh,
				   const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
	case V4L2_EVENT_SOURCE_CHANGE:
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	case V4L2_EVENT_CTRL:
		return v4l2_ctrl_subscribe_event(fh, sub);
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ioctl_ops gk_vdec_ioctl_ops = {
	.vidioc_querycap		= gk_vdec_querycap,
	.vidioc_enum_fmt_vid_out	= gk_vdec_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap	= gk_vdec_enum_fmt_cap,
	.vidioc_g_fmt_vid_out		= gk_vdec_g_fmt,
	.vidioc_g_fmt_vid_cap		= gk_vdec_g_fmt,
	.vidioc_try_fmt_vid_out		= gk_vdec_try_fmt,
	.vidioc_try_fmt_vid_cap		= gk_vdec_try_fmt,
	.vidioc_s_fmt_vid_out		= gk_vdec_s_fmt,
	.vidioc_s_fmt_vid_cap		= gk_vdec_s_fmt,
	.vidioc_enum_framesizes		= gk_vdec_enum_framesizes,
	.vidioc_g_selection		= gk_vdec_g_selection,
	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,
	.vidioc_try_decoder_cmd		= gk_vdec_try_decoder_cmd,
	.vidioc_decoder_cmd		= gk_vdec_decoder_cmd,
	.vidioc_subscribe_event		= gk_vdec_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

/* ---------- V4L2 Controls ---------- */

static const struct v4l2_ctrl_config gk_vdec_ctrls[] = {
	{ .id = V4L2_CID_STATELESS_H264_DECODE_PARAMS },
	{ .id = V4L2_CID_STATELESS_H264_SPS },
	{ .id = V4L2_CID_STATELESS_H264_PPS },
	{ .id = V4L2_CID_STATELESS_H264_SCALING_MATRIX },
	{ .id = V4L2_CID_STATELESS_H264_PRED_WEIGHTS },
	{ .id = V4L2_CID_STATELESS_H264_SLICE_PARAMS },
	{
		.id = V4L2_CID_STATELESS_H264_DECODE_MODE,
		.min = V4L2_STATELESS_H264_DECODE_MODE_SLICE_BASED,
		.max = V4L2_STATELESS_H264_DECODE_MODE_SLICE_BASED,
		.def = V4L2_STATELESS_H264_DECODE_MODE_SLICE_BASED,
	},
	{
		.id = V4L2_CID_STATELESS_H264_START_CODE,
		.min = V4L2_STATELESS_H264_START_CODE_NONE,
		.max = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
		.def = V4L2_STATELESS_H264_START_CODE_NONE,
	},
	{
		.id = V4L2_CID_MPEG_VIDEO_H264_PROFILE,
		.min = V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE,
		.max = V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
		.menu_skip_mask = BIT_ULL(V4L2_MPEG_VIDEO_H264_PROFILE_EXTENDED),
		.def = V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
	},
	{
		.id = V4L2_CID_MPEG_VIDEO_H264_LEVEL,
		.min = V4L2_MPEG_VIDEO_H264_LEVEL_1_0,
		.max = V4L2_MPEG_VIDEO_H264_LEVEL_5_1,
		.def = V4L2_MPEG_VIDEO_H264_LEVEL_5_1,
	},
	/* H.265 / HEVC stateless controls (Main 8-bit & Main10 10-bit) */
	{ .id = V4L2_CID_STATELESS_HEVC_SPS },
	{ .id = V4L2_CID_STATELESS_HEVC_PPS },
	{ .id = V4L2_CID_STATELESS_HEVC_SCALING_MATRIX },
	{ .id = V4L2_CID_STATELESS_HEVC_DECODE_PARAMS },
	{
		.id = V4L2_CID_STATELESS_HEVC_SLICE_PARAMS,
		.dims = { GK_VDEC_HEVC_MAX_SLICES },
	},
	{
		.id = V4L2_CID_STATELESS_HEVC_ENTRY_POINT_OFFSETS,
		.dims = { GK_VDEC_HEVC_MAX_ENTRY_POINTS },
		.max = U32_MAX,
		.step = 1,
	},
	{
		.id = V4L2_CID_STATELESS_HEVC_DECODE_MODE,
		.min = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
		.max = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
		.def = V4L2_STATELESS_HEVC_DECODE_MODE_FRAME_BASED,
	},
	{
		.id = V4L2_CID_STATELESS_HEVC_START_CODE,
		.min = V4L2_STATELESS_HEVC_START_CODE_NONE,
		.max = V4L2_STATELESS_HEVC_START_CODE_ANNEX_B,
		.def = V4L2_STATELESS_HEVC_START_CODE_NONE,
	},
	{
		.id = V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
		.min = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
		.max = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN_10,
		.def = V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
	},
	{
		.id = V4L2_CID_MPEG_VIDEO_HEVC_LEVEL,
		.min = V4L2_MPEG_VIDEO_HEVC_LEVEL_1,
		.max = V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1,
		.def = V4L2_MPEG_VIDEO_HEVC_LEVEL_5_1,
	},
	/* VP9 stateless controls (Profile 0 8-bit & Profile 2 10-bit) */
	{ .id = V4L2_CID_STATELESS_VP9_FRAME },
	{ .id = V4L2_CID_STATELESS_VP9_COMPRESSED_HDR },
	{
		.id = V4L2_CID_MPEG_VIDEO_VP9_PROFILE,
		.min = V4L2_MPEG_VIDEO_VP9_PROFILE_0,
		.max = V4L2_MPEG_VIDEO_VP9_PROFILE_2,
		.menu_skip_mask = BIT_ULL(V4L2_MPEG_VIDEO_VP9_PROFILE_1),
		.def = V4L2_MPEG_VIDEO_VP9_PROFILE_0,
	},
	{
		.id = V4L2_CID_MPEG_VIDEO_VP9_LEVEL,
		.min = V4L2_MPEG_VIDEO_VP9_LEVEL_1_0,
		.max = V4L2_MPEG_VIDEO_VP9_LEVEL_5_1,
		.def = V4L2_MPEG_VIDEO_VP9_LEVEL_5_1,
	},
	/* MPEG-2 / MPEG-1 stateless controls */
	{ .id = V4L2_CID_STATELESS_MPEG2_SEQUENCE },
	{ .id = V4L2_CID_STATELESS_MPEG2_PICTURE },
	{ .id = V4L2_CID_STATELESS_MPEG2_QUANTISATION },
	{
		.id = V4L2_CID_MPEG_VIDEO_MPEG2_PROFILE,
		.min = V4L2_MPEG_VIDEO_MPEG2_PROFILE_SIMPLE,
		.max = V4L2_MPEG_VIDEO_MPEG2_PROFILE_MAIN,
		.def = V4L2_MPEG_VIDEO_MPEG2_PROFILE_MAIN,
	},
	{
		.id = V4L2_CID_MPEG_VIDEO_MPEG2_LEVEL,
		.min = V4L2_MPEG_VIDEO_MPEG2_LEVEL_LOW,
		.max = V4L2_MPEG_VIDEO_MPEG2_LEVEL_HIGH,
		.def = V4L2_MPEG_VIDEO_MPEG2_LEVEL_HIGH,
	},
	/* VP8 stateless controls */
	{ .id = V4L2_CID_STATELESS_VP8_FRAME },
	{
		.id = V4L2_CID_MPEG_VIDEO_VP8_PROFILE,
		.min = V4L2_MPEG_VIDEO_VP8_PROFILE_0,
		.max = V4L2_MPEG_VIDEO_VP8_PROFILE_3,
		.def = V4L2_MPEG_VIDEO_VP8_PROFILE_0,
	},
	/* AVS / AVS+ stateless controls */
	{ .id = V4L2_CID_STATELESS_AVS_SEQUENCE },
	{ .id = V4L2_CID_STATELESS_AVS_PICTURE },
	{
		.id = V4L2_CID_STATELESS_AVS_SLICE_PARAMS,
		.dims = { GK_VDEC_AVS_MAX_SLICES },
	},
	{ .id = V4L2_CID_STATELESS_AVS_DECODE_PARAMS },
	{
		.id = V4L2_CID_STATELESS_AVS_DECODE_MODE,
		.min = V4L2_STATELESS_AVS_DECODE_MODE_FRAME_BASED,
		.max = V4L2_STATELESS_AVS_DECODE_MODE_FRAME_BASED,
		.def = V4L2_STATELESS_AVS_DECODE_MODE_FRAME_BASED,
	},
	{
		.id = V4L2_CID_STATELESS_AVS_START_CODE,
		.min = V4L2_STATELESS_AVS_START_CODE_PREFIX,
		.max = V4L2_STATELESS_AVS_START_CODE_PREFIX,
		.def = V4L2_STATELESS_AVS_START_CODE_PREFIX,
	},
};

static int gk_vdec_init_ctrls(struct gk_vdec_ctx *ctx)
{
	unsigned int i;
	int ret;

	v4l2_ctrl_handler_init(&ctx->ctrl_handler, ARRAY_SIZE(gk_vdec_ctrls));
	for (i = 0; i < ARRAY_SIZE(gk_vdec_ctrls); i++)
		v4l2_ctrl_new_custom(&ctx->ctrl_handler, &gk_vdec_ctrls[i], ctx);

	if (ctx->ctrl_handler.error) {
		ret = ctx->ctrl_handler.error;
		v4l2_ctrl_handler_free(&ctx->ctrl_handler);
		return ret;
	}

	ctx->fh.ctrl_handler = &ctx->ctrl_handler;
	ret = v4l2_ctrl_handler_setup(&ctx->ctrl_handler);
	if (ret)
		v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	return ret;
}

static int gk_vdec_open(struct file *file)
{
	struct gk_vdec_dev *vdec = video_drvdata(file);
	struct gk_vdec_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->vdec = vdec;
	gk_vdec_fill_out_fmt(&ctx->src_fmt);
	gk_vdec_fill_cap_fmt(&ctx->dst_fmt, &ctx->src_fmt);

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	file->private_data = &ctx->fh;

	ret = gk_vdec_init_ctrls(ctx);
	if (ret)
		goto err_fh;

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(vdec->m2m_dev, ctx,
					    gk_vdec_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_ctrls;
	}

	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
err_fh:
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int gk_vdec_release(struct file *file)
{
	struct gk_vdec_ctx *ctx = fh_to_gk_ctx(file->private_data);

	v4l2_fh_del(&ctx->fh, file);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	gk_vdec_vp9_free_bufs(ctx);
	gk_vdec_vp8_free_bufs(ctx);
	gk_vdec_avs2_free(ctx);
	gk_vdec_mpeg1_free(ctx);
	gk_vdec_mpeg4_free(ctx);
	gk_vdec_vc1_free(ctx);
	gk_vdec_vp6_free(ctx);
	gk_vdec_dma_free(ctx->vdec, &ctx->bitstream);
	gk_vdec_dma_free(ctx->vdec, &ctx->down_msg);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations gk_vdec_fops = {
	.owner		= THIS_MODULE,
	.open		= gk_vdec_open,
	.release	= gk_vdec_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

static const struct media_device_ops gk_vdec_media_ops = {
	.req_validate	= vb2_request_validate,
	.req_queue	= v4l2_m2m_request_queue,
};

/* ---------- Platform Driver ---------- */

static int gk_vdec_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gk_vdec_dev *vdec;
	int ret;

	vdec = devm_kzalloc(dev, sizeof(*vdec), GFP_KERNEL);
	if (!vdec)
		return -ENOMEM;

	vdec->dev = dev;
	mutex_init(&vdec->dev_mutex);
	platform_set_drvdata(pdev, vdec);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ret = gk_vdec_hw_init(vdec, pdev);
	if (ret)
		return ret;

	vdec->mdev.dev = dev;
	strscpy(vdec->mdev.model, "Goke GK6323V100C VDH", sizeof(vdec->mdev.model));
	strscpy(vdec->mdev.bus_info, "platform:" GK_VDEC_NAME, sizeof(vdec->mdev.bus_info));
	vdec->mdev.ops = &gk_vdec_media_ops;
	media_device_init(&vdec->mdev);

	vdec->v4l2_dev.mdev = &vdec->mdev;
	ret = v4l2_device_register(dev, &vdec->v4l2_dev);
	if (ret)
		goto err_mdev;

	vdec->m2m_dev = v4l2_m2m_init(&gk_vdec_m2m_ops);
	if (IS_ERR(vdec->m2m_dev)) {
		ret = PTR_ERR(vdec->m2m_dev);
		goto err_v4l2;
	}

	vdec->vdev.fops = &gk_vdec_fops;
	vdec->vdev.ioctl_ops = &gk_vdec_ioctl_ops;
	vdec->vdev.minor = -1;
	vdec->vdev.release = video_device_release_empty;
	vdec->vdev.lock = &vdec->dev_mutex;
	vdec->vdev.v4l2_dev = &vdec->v4l2_dev;
	vdec->vdev.vfl_dir = VFL_DIR_M2M;
	vdec->vdev.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	strscpy(vdec->vdev.name, GK_VDEC_NAME, sizeof(vdec->vdev.name));
	video_set_drvdata(&vdec->vdev, vdec);

	ret = video_register_device(&vdec->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;

	ret = v4l2_m2m_register_media_controller(vdec->m2m_dev, &vdec->vdev,
						 MEDIA_ENT_F_PROC_VIDEO_DECODER);
	if (ret)
		goto err_vdev;

	ret = media_device_register(&vdec->mdev);
	if (ret)
		goto err_mc;

	dev_info(dev, "registered /dev/%s and media controller\n",
		 video_device_node_name(&vdec->vdev));
	return 0;

err_mc:
	v4l2_m2m_unregister_media_controller(vdec->m2m_dev);
err_vdev:
	video_unregister_device(&vdec->vdev);
err_m2m:
	v4l2_m2m_release(vdec->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&vdec->v4l2_dev);
err_mdev:
	media_device_cleanup(&vdec->mdev);
	gk_vdec_hw_deinit(vdec);
	return ret;
}

static void gk_vdec_remove(struct platform_device *pdev)
{
	struct gk_vdec_dev *vdec = platform_get_drvdata(pdev);

	media_device_unregister(&vdec->mdev);
	v4l2_m2m_unregister_media_controller(vdec->m2m_dev);
	video_unregister_device(&vdec->vdev);
	v4l2_m2m_release(vdec->m2m_dev);
	v4l2_device_unregister(&vdec->v4l2_dev);
	media_device_cleanup(&vdec->mdev);
	gk_vdec_hw_deinit(vdec);
}

static ssize_t stats_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct gk_vdec_dev *vdec = dev_get_drvdata(dev);

	return sysfs_emit(buf, "jobs_ok=%lld jobs_err=%lld\n",
			  atomic64_read(&vdec->jobs_ok),
			  atomic64_read(&vdec->jobs_err));
}
static DEVICE_ATTR_RO(stats);

static struct attribute *gk_vdec_attrs[] = {
	&dev_attr_stats.attr,
	NULL,
};
ATTRIBUTE_GROUPS(gk_vdec);

static const struct of_device_id gk_vdec_dt_ids[] = {
	{ .compatible = "goke,gk6323v100c-vdec" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, gk_vdec_dt_ids);

static struct platform_driver gk_vdec_driver = {
	.probe	= gk_vdec_probe,
	.remove	= gk_vdec_remove,
	.driver	= {
		.name		= GK_VDEC_NAME,
		.of_match_table	= gk_vdec_dt_ids,
		.dev_groups	= gk_vdec_groups,
	},
};
module_platform_driver(gk_vdec_driver);

MODULE_DESCRIPTION("Goke GK6323V100C VDH video decoder");
MODULE_LICENSE("GPL");
