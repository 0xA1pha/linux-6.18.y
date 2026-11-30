// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C VDH VP9 stateless decoder (Profile 0 8-bit & Profile 2 10-bit).
 *
 * Hardware message layout and register programming for VP9 decode.
 *
 * Unlike earlier HiSilicon CV200/MV310 VDH cores, GK6323 VDH parses the VP9
 * compressed header (pic[41..43]) and maintains/adapts all 4 probability
 * contexts in hardware inside VP9ProbTab (pic[37..40], 4 x 4608 bytes).
 */

#include <linux/kernel.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-vdec.h"

#define GK_VP9_SEG_ID_SIZE		147456U
#define GK_VP9_SEG_STRIDE		2048U
#define GK_VP9_PROB_TAB_SIZE		18432U	/* 4 x 4608 bytes */
#define GK_VP9_PROB_CTX_SIZE		4608U
#define GK_VP9_MAX_TILES		200U

void gk_vdec_vp9_reset_state(struct gk_vdec_ctx *ctx)
{
	ctx->vp9_have_state = false;
	ctx->vp9_last_flags = 0;
	ctx->vp9_prev_w = 0;
	ctx->vp9_prev_h = 0;
	ctx->vp9_pending_valid = false;
	ctx->vp9_next_slot_id = 0;
	memset(&ctx->vp9_seg, 0, sizeof(ctx->vp9_seg));

	if (ctx->vp9_seg_id.cpu)
		memset(ctx->vp9_seg_id.cpu, 0, ctx->vp9_seg_id.size);
	if (ctx->vp9_prob_tab.cpu)
		memset(ctx->vp9_prob_tab.cpu, 0, ctx->vp9_prob_tab.size);
	if (ctx->vp9_pmv.cpu)
		memset(ctx->vp9_pmv.cpu, 0, ctx->vp9_pmv.size);
}

void gk_vdec_vp9_free_bufs(struct gk_vdec_ctx *ctx)
{
	gk_vdec_dma_free(ctx->vdec, &ctx->vp9_seg_id);
	gk_vdec_dma_free(ctx->vdec, &ctx->vp9_prob_tab);
	gk_vdec_dma_free(ctx->vdec, &ctx->vp9_pmv);
}

static int gk_vp9_ensure_chan_bufs(struct gk_vdec_ctx *ctx, u32 width, u32 height)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	size_t half_pmv = ALIGN((size_t)ALIGN(width, 64U) * ALIGN(height, 64U) / 4U + 256U, 256U);
	size_t pmv_size = half_pmv * 2U;
	int ret;

	if (!ctx->vp9_seg_id.cpu) {
		ret = gk_vdec_dma_alloc(vdec, &ctx->vp9_seg_id,
					GK_VP9_SEG_ID_SIZE, false);
		if (ret)
			return ret;
		memset(ctx->vp9_seg_id.cpu, 0, ctx->vp9_seg_id.size);
	}

	if (!ctx->vp9_prob_tab.cpu) {
		ret = gk_vdec_dma_alloc(vdec, &ctx->vp9_prob_tab,
					GK_VP9_PROB_TAB_SIZE, false);
		if (ret)
			return ret;
		memset(ctx->vp9_prob_tab.cpu, 0, ctx->vp9_prob_tab.size);
	}

	if (ctx->vp9_pmv.size < pmv_size) {
		struct gk_vdec_dma_buf repl;

		ret = gk_vdec_dma_alloc(vdec, &repl, pmv_size, false);
		if (ret)
			return ret;
		memset(repl.cpu, 0, repl.size);
		gk_vdec_dma_free(vdec, &ctx->vp9_pmv);
		ctx->vp9_pmv = repl;
	}

	return 0;
}

static u32 gk_vp9_sign_mag5(s32 val)
{
	u32 mag = min_t(u32, abs(val), 15U);

	return mag | (val < 0 ? BIT(4) : 0U);
}

static u32 gk_vp9_scale_fp(u32 ref_size, u32 cur_size)
{
	return (u32)(((u64)ref_size << 14) / cur_size);
}

/* Matches factory vp9_decode @ 0xc075584c (loop filter LUT per segment/ref/mode) */
static void gk_vp9_build_lf_lut(const struct v4l2_ctrl_vp9_frame *vp9,
				const struct v4l2_vp9_segmentation *seg,
				u8 levels[8][4][2])
{
	const struct v4l2_vp9_loop_filter *lf = &vp9->lf;
	u32 shift = lf->level >> 5;
	unsigned int s, ref, mode;

	memset(levels, 0, 8 * 4 * 2);
	if (!lf->level)
		return;

	for (s = 0; s < 8; s++) {
		s32 base = lf->level;

		if ((seg->flags & V4L2_VP9_SEGMENTATION_FLAG_ENABLED) &&
		    (seg->feature_enabled[s] & BIT(V4L2_VP9_SEG_LVL_ALT_L))) {
			s32 alt = seg->feature_data[s][V4L2_VP9_SEG_LVL_ALT_L];

			if (seg->flags & V4L2_VP9_SEGMENTATION_FLAG_ABS_OR_DELTA_UPDATE)
				base = alt;
			else
				base += alt;
		}
		base = clamp_t(s32, base, 0, 63);

		if (!(lf->flags & V4L2_VP9_LOOP_FILTER_FLAG_DELTA_ENABLED)) {
			memset(levels[s], (u8)base, sizeof(levels[s]));
			continue;
		}

		levels[s][0][0] = clamp_t(s32, base + ((s32)lf->ref_deltas[0] << shift),
					  0, 63);
		for (ref = 1; ref < 4; ref++) {
			for (mode = 0; mode < 2; mode++) {
				s32 v = base + ((s32)lf->ref_deltas[ref] << shift) +
					((s32)lf->mode_deltas[mode] << shift);
				levels[s][ref][mode] = clamp_t(s32, v, 0, 63);
			}
		}
	}
}

static int gk_vp9_write_tiles(struct gk_vdec_ctx *ctx,
			      const struct v4l2_ctrl_vp9_frame *vp9,
			      size_t payload, u32 width, u32 height,
			      dma_addr_t stream_base, u32 *num_tiles_out)
{
	void *down = ctx->down_msg.cpu;
	dma_addr_t down_dma = ctx->down_msg.dma;
	const u8 *stream = ctx->bitstream.cpu;
	u32 mi_cols = DIV_ROUND_UP(width, 8U);
	u32 mi_rows = DIV_ROUND_UP(height, 8U);
	u32 sb_cols = DIV_ROUND_UP(mi_cols, 8U);
	u32 sb_rows = DIV_ROUND_UP(mi_rows, 8U);
	u32 tcols = BIT(vp9->tile_cols_log2);
	u32 trows = BIT(vp9->tile_rows_log2);
	u32 total = tcols * trows;
	u32 tile_sb_off = 0;
	size_t offset = (size_t)vp9->uncompressed_header_size +
			(size_t)vp9->compressed_header_size;
	u32 row, col, idx = 0;

	if (!total || total > GK_VP9_MAX_TILES || offset >= payload)
		return -EINVAL;

	for (row = 0; row < trows; row++) {
		u32 r_start = min_t(u32, ((row * sb_rows) >> vp9->tile_rows_log2) * 8U,
				    mi_rows);
		u32 r_end = min_t(u32, (((row + 1U) * sb_rows) >> vp9->tile_rows_log2) * 8U,
				  mi_rows);
		u32 sb_r_start = DIV_ROUND_UP(r_start, 8U);
		u32 sb_r_end = DIV_ROUND_UP(r_end, 8U);

		for (col = 0; col < tcols; col++, idx++) {
			__le32 *tm = down + GK_VDEC_DOWN_SLICE_OFF +
				     idx * GK_VDEC_SLICE_SLOT_SIZE;
			u32 c_start = min_t(u32, ((col * sb_cols) >> vp9->tile_cols_log2) * 8U,
					    mi_cols);
			u32 c_end = min_t(u32, (((col + 1U) * sb_cols) >> vp9->tile_cols_log2) * 8U,
					  mi_cols);
			u32 sb_c_start = DIV_ROUND_UP(c_start, 8U);
			u32 sb_c_end = DIV_ROUND_UP(c_end, 8U);
			u32 tile_sb_rows, tile_sb_cols;
			size_t tile_size;
			dma_addr_t data_dma, aligned;

			if (r_start >= r_end || c_start >= c_end)
				return -EINVAL;

			tile_sb_rows = sb_r_end - sb_r_start;
			tile_sb_cols = sb_c_end - sb_c_start;

			if (idx + 1U < total) {
				if (payload - offset < 4U)
					return -EINVAL;
				tile_size = get_unaligned_be32(stream + offset);
				offset += 4U;
				if (!tile_size || tile_size > payload - offset)
					return -EINVAL;
			} else {
				tile_size = payload - offset;
				if (!tile_size)
					return -EINVAL;
			}

			data_dma = ctx->bitstream.dma + offset;
			aligned = round_down(data_dma, 16);
			if ((u64)tile_size * 8ULL + 128ULL > U32_MAX)
				return -E2BIG;

			memset(tm, 0, GK_VDEC_SLICE_SLOT_SIZE);
			tm[0] = cpu_to_le32(lower_32_bits(aligned - stream_base) >> 4);
			tm[1] = cpu_to_le32((u32)((data_dma - aligned) * 8U) & 0x7fU);
			tm[2] = cpu_to_le32((u32)tile_size * 8U + 128U);
			tm[6] = cpu_to_le32(((sb_r_end - 1U) & 0x7fU) |
					    ((sb_r_start & 0x7fU) << 16));
			tm[7] = cpu_to_le32(((sb_c_end - 1U) & 0x7fU) |
					    ((sb_c_start & 0x7fU) << 16));
			tm[8] = cpu_to_le32(((sb_r_end - 1U) * sb_cols +
					     (sb_c_end - 1U)) & 0x1ffffU);
			tm[9] = cpu_to_le32((tile_sb_off +
					     tile_sb_rows * tile_sb_cols - 1U) & 0x1ffffU);
			tm[10] = cpu_to_le32((sb_r_start * sb_cols +
					      sb_c_start) & 0x1ffffU);
			tm[11] = cpu_to_le32(tile_sb_off & 0x1ffffU);
			/* Tile coordinates packed as (row << 8) | col */
			tm[12] = cpu_to_le32(((row & 0xffU) << 8) | (col & 0xffU));
			if (idx + 1U < total) {
				dma_addr_t next_dma = down_dma + GK_VDEC_DOWN_SLICE_OFF +
						      (idx + 1U) * GK_VDEC_SLICE_SLOT_SIZE;
				tm[63] = cpu_to_le32(lower_32_bits(next_dma) >> 4);
			}

			tile_sb_off += tile_sb_rows * tile_sb_cols;
			offset += tile_size;
		}
	}

	if (offset != payload)
		return -EINVAL;

	*num_tiles_out = total;
	return 0;
}

int gk_vdec_vp9_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		    struct vb2_v4l2_buffer *dst, bool *run_hw)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct gk_vdec_frame_buf *frame = vb2_to_gk_frame(dst);
	const struct v4l2_ctrl_vp9_frame *vp9;
	struct v4l2_vp9_segmentation seg;
	struct gk_vdec_frame_buf *refs[3];
	const u64 *ref_ts;
	u8 lf_levels[8][4][2];
	const u8 *src_cpu;
	size_t payload;
	u32 width, height, mi_cols, mi_rows, sb_cols, sb_rows, total_sbs;
	u32 pitch, padded_h, y_bytes, field_gap;
	u32 stride_2b, offset_2b, y_bytes_2b, frame_end_off;
	u32 num_tiles = 0, uv_order, pub_cfg1, raw_reset, val, i;
	bool key_frame, intra_only, intra, err_res, ten_bit, linear_en, inner_ram;
	bool lossless, allow_comp, size_changed;
	u8 sb;
	dma_addr_t down_dma, ext_dma, scratch_dma, recon_dma, stream_base;
	dma_addr_t cur_pmv, col_pmv, comp_dma, comp_aligned;
	void *down;
	__le32 *pic;
	int ret;

	*run_hw = false;

	vp9 = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_VP9_FRAME);
	if (!vp9)
		return -EINVAL;

	if ((vp9->profile != 0 && vp9->profile != 2) ||
	    (vp9->bit_depth != 8 && vp9->bit_depth != 10) ||
	    (vp9->profile == 0 && vp9->bit_depth != 8) ||
	    (vp9->profile == 2 && vp9->bit_depth != 10) ||
	    !(vp9->flags & V4L2_VP9_FRAME_FLAG_X_SUBSAMPLING) ||
	    !(vp9->flags & V4L2_VP9_FRAME_FLAG_Y_SUBSAMPLING) ||
	    vp9->tile_cols_log2 > 6 || vp9->tile_rows_log2 > 2)
		return -EINVAL;

	ten_bit = (vp9->bit_depth == 10);
	if (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_P010 && !ten_bit)
		return -EINVAL;

	width = vp9->frame_width_minus_1 + 1U;
	height = vp9->frame_height_minus_1 + 1U;
	if (width < GK_VDEC_MIN_WIDTH || width > GK_VDEC_MAX_WIDTH ||
	    height < GK_VDEC_MIN_HEIGHT || height > GK_VDEC_MAX_HEIGHT)
		return -EINVAL;

	key_frame = !!(vp9->flags & V4L2_VP9_FRAME_FLAG_KEY_FRAME);
	intra_only = !!(vp9->flags & V4L2_VP9_FRAME_FLAG_INTRA_ONLY);
	intra = key_frame || intra_only;
	err_res = !!(vp9->flags & V4L2_VP9_FRAME_FLAG_ERROR_RESILIENT);

	/* Resolve 3 active reference frames (0=LAST, 1=GOLDEN, 2=ALTREF) */
	{
		const u64 ts_list[3] = {
			vp9->last_frame_ts,
			vp9->golden_frame_ts,
			vp9->alt_frame_ts,
		};
		ref_ts = ts_list;

		for (i = 0; i < 3; i++) {
			if (intra) {
				refs[i] = NULL;
			} else {
				refs[i] = gk_vdec_find_ref_by_ts(ctx, ref_ts[i]);
				if (!refs[i] || !refs[i]->recon_valid)
					return -EINVAL;
				if (2ULL * width < refs[i]->width ||
				    2ULL * height < refs[i]->height ||
				    width > 16ULL * refs[i]->width ||
				    height > 16ULL * refs[i]->height)
					return -EINVAL;
			}
		}
	}

	/* Ensure channel-wide VP9 SegId / ProbTab / PMV buffers */
	ret = gk_vp9_ensure_chan_bufs(ctx, width, height);
	if (ret)
		return ret;

	/* Always native 64x16 tiled mode for bit-exact inter prediction & 10-bit */
	linear_en = (!ten_bit && gk_vdec_force_linear == 1);

	/* Reclaim only userspace-requeued CAPTURE buffers (VP9 has 8-slot DPB) */
	ret = gk_vdec_ensure_frame_buf(ctx, frame, dst, width, height,
				       linear_en, ten_bit, false);
	if (ret)
		return ret;
	frame->monochrome = false;

	/* Assign a stable slot ID (0..7) for this decoded surface */
	if (frame->vp9_slot_id < 0 || frame->vp9_slot_id > 7) {
		frame->vp9_slot_id = (s8)(ctx->vp9_next_slot_id & 7U);
		ctx->vp9_next_slot_id = (ctx->vp9_next_slot_id + 1U) & 7U;
	}

	for (i = 0; i < 3; i++) {
		if (!refs[i])
			refs[i] = frame;
	}

	/* Copy raw VP9 frame bitstream (uncompressed + compressed hdr + tiles) */
	src_cpu = vb2_plane_vaddr(&src->vb2_buf, 0);
	payload = vb2_get_plane_payload(&src->vb2_buf, 0);
	if (!src_cpu || payload <= src->vb2_buf.planes[0].data_offset)
		return -EINVAL;
	src_cpu += src->vb2_buf.planes[0].data_offset;
	payload -= src->vb2_buf.planes[0].data_offset;
	if (payload > GK_VDEC_MAX_BITSTREAM - GK_VDEC_STREAM_GUARD)
		return -E2BIG;
	if ((size_t)vp9->uncompressed_header_size + (size_t)vp9->compressed_header_size >= payload)
		return -EINVAL;

	ret = gk_vdec_ensure_bitstream(ctx, payload + GK_VDEC_STREAM_GUARD, 0);
	if (ret)
		return ret;
	memcpy(ctx->bitstream.cpu, src_cpu, payload);
	memset(ctx->bitstream.cpu + payload, 0, GK_VDEC_STREAM_GUARD);

	/* Persist segmentation data when UPDATE_DATA is clear */
	seg = vp9->seg;
	if (!(seg.flags & V4L2_VP9_SEGMENTATION_FLAG_UPDATE_DATA)) {
		if (intra || err_res) {
			memset(seg.feature_data, 0, sizeof(seg.feature_data));
			memset(seg.feature_enabled, 0, sizeof(seg.feature_enabled));
			seg.flags &= ~V4L2_VP9_SEGMENTATION_FLAG_ABS_OR_DELTA_UPDATE;
		} else if (!memchr_inv(seg.feature_enabled, 0, sizeof(seg.feature_enabled)) &&
			   memchr_inv(ctx->vp9_seg.feature_enabled, 0,
				      sizeof(ctx->vp9_seg.feature_enabled))) {
			memcpy(seg.feature_data, ctx->vp9_seg.feature_data,
			       sizeof(seg.feature_data));
			memcpy(seg.feature_enabled, ctx->vp9_seg.feature_enabled,
			       sizeof(seg.feature_enabled));
			seg.flags = (seg.flags & ~V4L2_VP9_SEGMENTATION_FLAG_ABS_OR_DELTA_UPDATE) |
				    (ctx->vp9_seg.flags & V4L2_VP9_SEGMENTATION_FLAG_ABS_OR_DELTA_UPDATE);
		}
	}

	size_changed = ctx->vp9_have_state ?
		       (ctx->vp9_prev_w != width || ctx->vp9_prev_h != height) : true;
	if (intra || err_res || size_changed)
		memset(ctx->vp9_seg_id.cpu, 0, ctx->vp9_seg_id.size);

	mi_cols = DIV_ROUND_UP(width, 8U);
	mi_rows = DIV_ROUND_UP(height, 8U);
	sb_cols = DIV_ROUND_UP(mi_cols, 8U);
	sb_rows = DIV_ROUND_UP(mi_rows, 8U);
	total_sbs = sb_cols * sb_rows;

	pitch = frame->pitch;
	padded_h = ALIGN(height, 64U);
	y_bytes = frame->y_bytes;
	field_gap = pitch * (padded_h - ALIGN(height, 2U));
	stride_2b = frame->stride_2b;
	offset_2b = frame->offset_2b;
	y_bytes_2b = frame->y_bytes_2b;
	frame_end_off = (y_bytes + y_bytes_2b) * 3U / 2U;
	inner_ram = (width <= 4096U);

	down = ctx->down_msg.cpu;
	down_dma = ctx->down_msg.dma;
	ext_dma = vdec->ext_mem.dma;
	scratch_dma = ext_dma + GK_VDEC_EXT_SCRATCH_OFF;
	recon_dma = frame->direct_capture ?
		    vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0) :
		    frame->recon.dma;
	stream_base = round_down(ctx->bitstream.dma, 16);
	cur_pmv = round_down(ctx->vp9_pmv.dma, 16);
	col_pmv = cur_pmv + (ctx->vp9_pmv.size >> 1);

	/* Clear PUB + CORE + PIC + UP report area */
	memset(down, 0, GK_VDEC_DOWN_SLICE_OFF);
	memset(down + GK_VDEC_DOWN_REPORT_OFF, 0,
	       GK_VDEC_MAX_UP_REPORTS * 4U * sizeof(__le32));

	ret = gk_vp9_write_tiles(ctx, vp9, payload, width, height,
				 stream_base, &num_tiles);
	if (ret)
		return ret;

	/* PUB message */
	gk_vdec_down_put(down, 0x08, (total_sbs - 1U) & 0xfffffU);

	pub_cfg1 = 14U | (cur_pmv ? 0x8100U : 0x0100U) | 0x00030000U;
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
	gk_vdec_down_put(down, 0x38, stride_2b);
	gk_vdec_down_put(down, 0x3c, offset_2b);
	gk_vdec_down_put(down, 0x40, y_bytes_2b);
	gk_vdec_down_put(down, 0x50,
			 lower_32_bits(recon_dma + frame_end_off) >> 4);

	/* VP9 external scratch pointers */
	gk_vdec_down_put(down, 0x54, inner_ram ? 0U :
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_VP9_SED_OFF) >> 4);
	gk_vdec_down_put(down, 0x58,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_VP9_PMV_TOP_OFF) >> 4);
	gk_vdec_down_put(down, 0x5c, lower_32_bits(cur_pmv) >> 4);
	gk_vdec_down_put(down, 0x60,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_VP9_RCN_OFF) >> 4);
	gk_vdec_down_put(down, 0x70,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_VP9_SAO_TOP_OFF) >> 4);
	gk_vdec_down_put(down, 0x78,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_VP9_DBLK_TOP_OFF) >> 4);
	gk_vdec_down_put(down, 0x7c, (sb_cols - 1U) | ((sb_rows - 1U) << 16));
	/* dps_vp9_make_dps_pic: (num_tile_cols - 1) | ((num_tile_rows - 1) << 16) */
	gk_vdec_down_put(down, 0x80,
			 ((BIT(vp9->tile_cols_log2) - 1U) & 0xffU) |
			 (((BIT(vp9->tile_rows_log2) - 1U) & 0xffU) << 16));
	gk_vdec_down_put(down, 0x88,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_VP9_PUB34_OFF) >> 4);
	gk_vdec_down_put(down, 0x8c, 0x00043800U);

	/* CORE message table */
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x4c,
			 lower_32_bits(col_pmv) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x50, 0);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x60,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_VP9_CORE60_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x70,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x80,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_REPORT_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x90, num_tiles);

	for (i = 0; i < 3; i++) {
		struct gk_vdec_frame_buf *r = refs[i];
		dma_addr_t rdma = r->direct_capture ?
			vb2_dma_contig_plane_dma_addr(&r->m2m_buf.vb.vb2_buf, 0) :
			r->recon.dma;
		u32 rw = r->width;
		u32 rh = r->height;
		u32 rpitch = r->pitch;
		u32 rpadded_h = ALIGN(rh, 64U);
		u32 ry_bytes = r->y_bytes;
		u32 r_off_2b = rpitch * rpadded_h * 3U / 2U;
		u32 r_yb_2b = (rpitch * rpadded_h) >> 2;
		u32 r_fgap = rpitch * (rpadded_h - ALIGN(rh, 2U));

		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x500 + i * 4,
				 lower_32_bits(rdma) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x540 + i * 4,
				 lower_32_bits(rdma + ry_bytes * 3U / 2U) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x580 + i * 4,
				 lower_32_bits(rdma + r_off_2b) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5cc + i * 4,
				 rw | (rh << 16));
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5d8 + i * 4,
				 ry_bytes);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5e4 + i * 4,
				 r_fgap);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5f0 + i * 4,
				 r_yb_2b);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5fc + i * 4,
				 rpitch);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x608 + i * 4,
				 rpitch >> 2);
	}
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x614,
			 lower_32_bits(recon_dma + y_bytes * 3U / 2U) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x618, field_gap);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x61c,
			 lower_32_bits(recon_dma + offset_2b) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x620, 0);

	/* PIC message */
	pic = down + GK_VDEC_DOWN_PIC_OFF;

	/* Convert V4L2 reset_frame_context (0=NONE,1=SPEC,2=ALL) to VP9 raw (0,2,3) */
	if (key_frame || err_res)
		raw_reset = 0U;
	else
		raw_reset = vp9->reset_frame_context ? (vp9->reset_frame_context + 1U) : 0U;

	lossless = (vp9->quant.base_q_idx == 0 &&
		    vp9->quant.delta_q_y_dc == 0 &&
		    vp9->quant.delta_q_uv_dc == 0 &&
		    vp9->quant.delta_q_uv_ac == 0);
	sb = vp9->ref_frame_sign_bias & 7U;
	allow_comp = !intra && (sb != 0 && sb != 7U);

	val = (!key_frame ? 1U : 0U) |
	      (((ctx->vp9_have_state &&
		 !(ctx->vp9_last_flags & V4L2_VP9_FRAME_FLAG_KEY_FRAME)) ? 1U : 0U) << 1) |
	      (((ctx->vp9_have_state &&
		 (ctx->vp9_last_flags & V4L2_VP9_FRAME_FLAG_SHOW_FRAME)) ? 1U : 0U) << 3) |
	      ((u32)err_res << 4) |
	      (1U << 5) |
	      (1U << 6) |
	      ((u32)intra_only << 7) |
	      (!!(vp9->flags & V4L2_VP9_FRAME_FLAG_REFRESH_FRAME_CTX) << 8) |
	      (!!(vp9->flags & V4L2_VP9_FRAME_FLAG_PARALLEL_DEC_MODE) << 9) |
	      (0U << 10) | /* tx_mode parsed by HW from compressed hdr */
	      (2U << 13) | /* reference_mode default=2 (SELECT), parsed by HW */
	      ((vp9->bit_depth & 0xfU) << 15) |
	      ((raw_reset & 3U) << 19) |
	      ((vp9->frame_context_idx & 3U) << 21) |
	      ((u32)lossless << 23) |
	      ((u32)allow_comp << 24) |
	      (key_frame ? BIT(31) : 0U);
	pic[0] = cpu_to_le32(val);

	val = (intra ? 0U : (vp9->interpolation_filter & 7U)) |
	      (!!(vp9->flags & V4L2_VP9_FRAME_FLAG_ALLOW_HIGH_PREC_MV) << 3) |
	      ((u32)sb << 5) |
	      (((u32)refs[0]->vp9_slot_id & 0xfU) << 8) |
	      (((u32)refs[1]->vp9_slot_id & 0xfU) << 12) |
	      (((u32)refs[2]->vp9_slot_id & 0xfU) << 16) |
	      ((u32)size_changed << 20);
	pic[1] = cpu_to_le32(val);

	pic[2] = cpu_to_le32((mi_cols - 1U) | ((mi_rows - 1U) << 16));
	pic[3] = cpu_to_le32((vp9->lf.sharpness & 7U) |
			     ((vp9->lf.level & 0x3fU) << 8));

	gk_vp9_build_lf_lut(vp9, &seg, lf_levels);
	for (i = 0; i < 16; i++) {
		u32 s = i / 2U;
		u32 r0 = (i % 2U) * 2U;

		pic[4 + i] = cpu_to_le32(
			(u32)lf_levels[s][r0][0] |
			((u32)lf_levels[s][r0][1] << 8) |
			((u32)lf_levels[s][r0 + 1U][0] << 16) |
			((u32)lf_levels[s][r0 + 1U][1] << 24));
	}

	pic[20] = cpu_to_le32(
		(u32)vp9->quant.base_q_idx |
		(gk_vp9_sign_mag5(vp9->quant.delta_q_y_dc) << 8) |
		(gk_vp9_sign_mag5(vp9->quant.delta_q_uv_dc) << 16) |
		(gk_vp9_sign_mag5(vp9->quant.delta_q_uv_ac) << 24));

	pic[21] = cpu_to_le32(
		(!!(seg.flags & V4L2_VP9_SEGMENTATION_FLAG_ENABLED)) |
		(!!(seg.flags & V4L2_VP9_SEGMENTATION_FLAG_UPDATE_MAP) << 1) |
		(!!(seg.flags & V4L2_VP9_SEGMENTATION_FLAG_ABS_OR_DELTA_UPDATE) << 2) |
		(!!(seg.flags & V4L2_VP9_SEGMENTATION_FLAG_TEMPORAL_UPDATE) << 3));

	val = 0;
	for (i = 0; i < 8; i++)
		val |= (u32)(seg.feature_enabled[i] & 0xfU) << (i * 4U);
	pic[22] = cpu_to_le32(val);

	for (i = 0; i < 8; i++) {
		pic[23 + i / 3U] |= cpu_to_le32(
			((u32)seg.feature_data[i][V4L2_VP9_SEG_LVL_ALT_Q] & 0x1ffU) <<
			((i % 3U) * 9U));
		pic[26 + i / 4U] |= cpu_to_le32(
			((u32)seg.feature_data[i][V4L2_VP9_SEG_LVL_ALT_L] & 0xffU) <<
			((i % 4U) * 8U));
	}

	val = 0;
	for (i = 0; i < 8; i++) {
		val |= ((u32)seg.feature_data[i][V4L2_VP9_SEG_LVL_REF_FRAME] & 3U) <<
		       (i * 2U);
		if (seg.feature_enabled[i] & BIT(V4L2_VP9_SEG_LVL_SKIP))
			val |= BIT(16 + i);
	}
	pic[28] = cpu_to_le32(val);

	pic[29] = cpu_to_le32(lower_32_bits(ctx->vp9_seg_id.dma) >> 4);
	pic[30] = cpu_to_le32(GK_VP9_SEG_STRIDE);

	/* D[33]=ALTREF, D[34]=GOLDEN, D[35]=LAST */
	for (i = 0; i < 3; i++) {
		struct gk_vdec_frame_buf *r = refs[2 - i];
		dma_addr_t rdma = r->direct_capture ?
			vb2_dma_contig_plane_dma_addr(&r->m2m_buf.vb.vb2_buf, 0) :
			r->recon.dma;
		pic[33 + i] = cpu_to_le32(lower_32_bits(rdma) >> 4);
	}

	pic[36] = cpu_to_le32(lower_32_bits(col_pmv) >> 4);
	for (i = 0; i < 4; i++)
		pic[37 + i] = cpu_to_le32(
			lower_32_bits(ctx->vp9_prob_tab.dma +
				      i * GK_VP9_PROB_CTX_SIZE) >> 4);

	/* Compressed header location & bit size (D[41..43]) */
	comp_dma = ctx->bitstream.dma + vp9->uncompressed_header_size;
	comp_aligned = round_down(comp_dma, 16);
	pic[41] = cpu_to_le32(lower_32_bits(comp_aligned - stream_base) >> 4);
	pic[42] = cpu_to_le32((u32)vp9->compressed_header_size * 8U);
	pic[43] = cpu_to_le32((u32)((comp_dma - comp_aligned) * 8U) & 0x7fU);

	/* Reference scale factors, dimensions, and plane strides (D[45..72]) */
	for (i = 0; i < 3; i++) {
		struct gk_vdec_frame_buf *r = refs[i];
		u32 rw = r->width;
		u32 rh = r->height;
		u32 rpitch = r->pitch;
		u32 rpadded_h = ALIGN(rh, 64U);
		u32 xscale = gk_vp9_scale_fp(rw, width);
		u32 yscale = gk_vp9_scale_fp(rh, height);
		u32 xstep = (xscale * 16U) >> 14;
		u32 ystep = (yscale * 16U) >> 14;
		u32 head_sz = (rpadded_h >> 6) * (ALIGN(rw, 2048U) >> 2);

		pic[45 + i] = cpu_to_le32((yscale & 0xffffU) | (xscale << 16));
		pic[48] |= cpu_to_le32((ystep & 0x3fU) << (i * 8U));
		pic[49] |= cpu_to_le32((xstep & 0x3fU) << (i * 8U));
		pic[50 + i] = cpu_to_le32((rw & 0xffffU) | (rh << 16));

		pic[54 + i * 3] = cpu_to_le32(rpitch * 16U);
		pic[55 + i * 3] = cpu_to_le32(rpitch * rpadded_h);
		pic[56 + i * 3] = cpu_to_le32(head_sz);

		/* 10-bit 2-bit plane geometry (D[64..72]) */
		pic[64 + i * 3] = cpu_to_le32((rpitch >> 2) << 4);
		pic[65 + i * 3] = cpu_to_le32((rpitch * rpadded_h) * 3U / 2U);
		pic[66 + i * 3] = cpu_to_le32((rpitch * rpadded_h) >> 2);
	}
	pic[53] = cpu_to_le32((ctx->vp9_prev_w & 0xffffU) |
			      (ctx->vp9_prev_h << 16));

	/* Segmentation tree & prediction probabilities (D[76..78]) */
	pic[76] = cpu_to_le32((u32)seg.tree_probs[0] |
			      ((u32)seg.tree_probs[1] << 8) |
			      ((u32)seg.tree_probs[2] << 16) |
			      ((u32)seg.tree_probs[3] << 24));
	pic[77] = cpu_to_le32((u32)seg.tree_probs[4] |
			      ((u32)seg.tree_probs[5] << 8) |
			      ((u32)seg.tree_probs[6] << 16));
	pic[78] = cpu_to_le32((u32)seg.pred_probs[0] |
			      ((u32)seg.pred_probs[1] << 8) |
			      ((u32)seg.pred_probs[2] << 16));

	/* Sync current recon & reference surfaces for device */
	if (!frame->direct_capture)
		gk_vdec_dma_sync_for_device(vdec, &frame->recon);
	for (i = 0; i < 3; i++) {
		if (refs[i] && refs[i] != frame &&
		    !refs[i]->direct_capture && refs[i]->recon_valid)
			gk_vdec_dma_sync_for_device(vdec, &refs[i]->recon);
	}

	/* Stage state to commit on HW completion */
	ctx->vp9_pending_flags = vp9->flags;
	ctx->vp9_pending_w = width;
	ctx->vp9_pending_h = height;
	ctx->vp9_pending_seg = seg;
	ctx->vp9_pending_valid = true;

	frame->ref_ts = src->vb2_buf.timestamp;
	ctx->job_inner_ram = inner_ram;
	ctx->job_total_units = total_sbs;
	*run_hw = true;
	return 0;
}

void gk_vdec_vp9_commit_state(struct gk_vdec_ctx *ctx)
{
	if (!ctx->vp9_pending_valid)
		return;
	ctx->vp9_last_flags = ctx->vp9_pending_flags;
	ctx->vp9_prev_w = ctx->vp9_pending_w;
	ctx->vp9_prev_h = ctx->vp9_pending_h;
	ctx->vp9_seg = ctx->vp9_pending_seg;
	ctx->vp9_have_state = true;
	ctx->vp9_pending_valid = false;
}

int gk_vdec_vp9_check_report(struct gk_vdec_ctx *ctx,
			     const struct gk_vdec_hw_result *res)
{
	const __le32 *rep = ctx->down_msg.cpu + GK_VDEC_DOWN_REPORT_OFF;
	u32 count = min_t(u32, res->reports, GK_VDEC_MAX_UP_REPORTS);
	u32 last_end = 0;
	unsigned int i;

	if (!count) {
		dev_dbg(ctx->vdec->dev, "VP9 UP report count is 0\n");
		return 0;
	}

	for (i = 0; i < count; i++) {
		u32 end_sb = le32_to_cpu(rep[i * 4 + 2]) & GENMASK(19, 0);

		if (end_sb > last_end)
			last_end = end_sb;
	}

	if (last_end + 1U < ctx->job_total_units) {
		dev_warn_ratelimited(ctx->vdec->dev,
				     "VP9 short decode: end_sb=%u expected=%u reports=%u\n",
				     last_end, ctx->job_total_units - 1U, count);
	}
	return 0;
}
