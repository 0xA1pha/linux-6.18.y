// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C VDH H.265 / HEVC stateless decoder (Main 8-bit & Main10 10-bit).
 *
 * Hardware message layout and register programming for HEVC decode.
 */

#include <linux/bitfield.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-vdec.h"

#define GK_HEVC_MAX_TILE_COLS		20U
#define GK_HEVC_MAX_TILE_ROWS		22U
#define GK_HEVC_TILE_POS_SIZE		1280U

struct gk_hevc_tiles {
	u32 cols;
	u32 rows;
	u32 col_bd[GK_HEVC_MAX_TILE_COLS + 1];
	u32 row_bd[GK_HEVC_MAX_TILE_ROWS + 1];
};

struct gk_hevc_stream_seg {
	u32 data_offset;
	u32 valid_bits;
};

static inline __le32 gk_hevc_pack4(u8 a, u8 b, u8 c, u8 d)
{
	return cpu_to_le32((u32)a | ((u32)b << 8) | ((u32)c << 16) | ((u32)d << 24));
}

static inline __le32 gk_hevc_pack4_at(const u8 *m, u32 i0, u32 i1, u32 i2, u32 i3)
{
	return gk_hevc_pack4(m[i0], m[i1], m[i2], m[i3]);
}

static int gk_hevc_init_tiles(const struct v4l2_ctrl_hevc_pps *pps,
			      u32 ctb_w, u32 ctb_h, struct gk_hevc_tiles *t)
{
	bool enabled = !!(pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED);
	bool uniform = !!(pps->flags & V4L2_HEVC_PPS_FLAG_UNIFORM_SPACING);
	u32 i;

	memset(t, 0, sizeof(*t));
	t->cols = enabled ? (pps->num_tile_columns_minus1 + 1U) : 1U;
	t->rows = enabled ? (pps->num_tile_rows_minus1 + 1U) : 1U;
	if (!t->cols || t->cols > GK_HEVC_MAX_TILE_COLS || t->cols > ctb_w ||
	    !t->rows || t->rows > GK_HEVC_MAX_TILE_ROWS || t->rows > ctb_h)
		return -EINVAL;

	if (!enabled) {
		t->col_bd[1] = ctb_w;
		t->row_bd[1] = ctb_h;
	} else if (uniform) {
		for (i = 0; i <= t->cols; i++)
			t->col_bd[i] = i * ctb_w / t->cols;
		for (i = 0; i <= t->rows; i++)
			t->row_bd[i] = i * ctb_h / t->rows;
	} else {
		for (i = 0; i + 1U < t->cols; i++) {
			u32 w = pps->column_width_minus1[i] + 1U;

			if (w > ctb_w - t->col_bd[i] - (t->cols - i - 1U))
				return -EINVAL;
			t->col_bd[i + 1] = t->col_bd[i] + w;
		}
		t->col_bd[t->cols] = ctb_w;

		for (i = 0; i + 1U < t->rows; i++) {
			u32 h = pps->row_height_minus1[i] + 1U;

			if (h > ctb_h - t->row_bd[i] - (t->rows - i - 1U))
				return -EINVAL;
			t->row_bd[i + 1] = t->row_bd[i] + h;
		}
		t->row_bd[t->rows] = ctb_h;
	}

	if (t->col_bd[t->cols] != ctb_w || t->row_bd[t->rows] != ctb_h)
		return -EINVAL;
	return 0;
}

static u32 gk_hevc_rs_to_ts(const struct gk_hevc_tiles *t, u32 ctb_w, u32 rs)
{
	u32 x = rs % ctb_w;
	u32 y = rs / ctb_w;
	u32 col, row, ts, i;

	for (col = 0; col + 1U < t->cols && x >= t->col_bd[col + 1]; col++)
		;
	for (row = 0; row + 1U < t->rows && y >= t->row_bd[row + 1]; row++)
		;

	ts = t->row_bd[row] * ctb_w;
	for (i = 0; i < col; i++)
		ts += (t->col_bd[i + 1] - t->col_bd[i]) *
		      (t->row_bd[row + 1] - t->row_bd[row]);
	ts += (y - t->row_bd[row]) * (t->col_bd[col + 1] - t->col_bd[col]);
	ts += x - t->col_bd[col];
	return ts;
}

static u32 gk_hevc_ts_to_rs(const struct gk_hevc_tiles *t, u32 ctb_w, u32 ts)
{
	u32 row, col;

	for (row = 0; row < t->rows; row++) {
		u32 h = t->row_bd[row + 1] - t->row_bd[row];

		for (col = 0; col < t->cols; col++) {
			u32 w = t->col_bd[col + 1] - t->col_bd[col];
			u32 area = w * h;

			if (ts < area)
				return (t->row_bd[row] + ts / w) * ctb_w +
				       t->col_bd[col] + (ts % w);
			ts -= area;
		}
	}
	return 0;
}

/*
 * GK6323 HEVC tile position map layout:
 *   [0..511]     : tile column index per 16-pixel column
 *   [512..1023]  : tile row index per 16-pixel row
 *   [1024..1103] : 20 u32s: col_start | ((col_end) << 16)
 *   [1104..1191] : 22 u32s: row_start | ((row_end) << 16)
 */
static void gk_hevc_write_tile_pos(void *down, const struct gk_hevc_tiles *t,
				   u32 ctb_log2, bool tiles_enabled)
{
	u8 *buf = down + GK_VDEC_DOWN_TILE_POS_OFF;
	__le32 *col_pos = (__le32 *)(buf + 1024);
	__le32 *row_pos = (__le32 *)(buf + 1104);
	u32 scale = BIT(ctb_log2 - 4U);
	u32 i, j;

	memset(buf, 0, GK_HEVC_TILE_POS_SIZE);
	if (!tiles_enabled)
		return;

	for (i = 0; i < t->cols; i++) {
		u32 start = min_t(u32, t->col_bd[i] * scale, 512U);
		u32 end = min_t(u32, t->col_bd[i + 1] * scale, 512U);

		for (j = start; j < end; j++)
			buf[j] = (u8)i;
		col_pos[i] = cpu_to_le32(t->col_bd[i] |
					 ((t->col_bd[i + 1] - 1U) << 16));
	}
	for (i = 0; i < t->rows; i++) {
		u32 start = min_t(u32, t->row_bd[i] * scale, 512U);
		u32 end = min_t(u32, t->row_bd[i + 1] * scale, 512U);

		for (j = start; j < end; j++)
			buf[512U + j] = (u8)i;
		row_pos[i] = cpu_to_le32(t->row_bd[i] |
					 ((t->row_bd[i + 1] - 1U) << 16));
	}
}

/*
 * GK6323 HEVC scaling list occupies pic[128..383] (+0x200..+0x5fc),
 * 64 words later than CV200/MV310.
 */
static void gk_hevc_write_qmatrix(__le32 *pic,
				  const struct v4l2_ctrl_hevc_scaling_matrix *sc)
{
	__le32 *dst = &pic[128];
	const u8 *dc16 = sc->scaling_list_dc_coef_16x16;
	const u8 *dc32 = sc->scaling_list_dc_coef_32x32;
	unsigned int list, row, base;

	memset(dst, 0, 256U * sizeof(*dst));

	for (list = 0; list < ARRAY_SIZE(sc->scaling_list_8x8); list++) {
		const u8 *m = sc->scaling_list_8x8[list];

		base = 16U * list;
		for (row = 0; row < 8U; row++) {
			dst[base + 2U * row] =
				gk_hevc_pack4_at(m, row, 16U + row, 32U + row, 48U + row);
			dst[base + 2U * row + 1U] =
				gk_hevc_pack4_at(m, 8U + row, 24U + row, 40U + row, 56U + row);
		}
	}

	for (list = 0; list < ARRAY_SIZE(sc->scaling_list_16x16); list++) {
		const u8 *m = sc->scaling_list_16x16[list];

		base = 96U + 16U * list;
		for (row = 0; row < 8U; row++) {
			dst[base + 2U * row] =
				gk_hevc_pack4_at(m, row, 8U + row, 16U + row, 24U + row);
			dst[base + 2U * row + 1U] =
				gk_hevc_pack4_at(m, 32U + row, 40U + row, 48U + row, 56U + row);
		}
	}

	for (list = 0; list < ARRAY_SIZE(sc->scaling_list_32x32); list++) {
		const u8 *m = sc->scaling_list_32x32[list];

		base = 192U + 16U * list;
		for (row = 0; row < 8U; row++) {
			dst[base + 2U * row] =
				gk_hevc_pack4_at(m, row, 8U + row, 16U + row, 24U + row);
			dst[base + 2U * row + 1U] =
				gk_hevc_pack4_at(m, 32U + row, 40U + row, 48U + row, 56U + row);
		}
	}

	for (list = 0; list < ARRAY_SIZE(sc->scaling_list_4x4); list++) {
		const u8 *m = sc->scaling_list_4x4[list];

		base = 224U + 4U * list;
		for (row = 0; row < 4U; row++)
			dst[base + row] =
				gk_hevc_pack4_at(m, row, 8U + row, 4U + row, 12U + row);
	}

	dst[248] = gk_hevc_pack4(dc16[0], dc16[1], dc16[2], dc16[3]);
	dst[249] = gk_hevc_pack4(dc16[4], dc16[5], dc32[0], dc32[1]);
}

static void gk_hevc_write_weights(__le32 *slice_msg,
				  const struct v4l2_hevc_pred_weight_table *wt,
				  unsigned int list, unsigned int refs)
{
	const s8 *delta_y = list ? wt->delta_luma_weight_l1 : wt->delta_luma_weight_l0;
	const s8 *off_y = list ? wt->luma_offset_l1 : wt->luma_offset_l0;
	const s8 (*delta_c)[2] = list ? wt->delta_chroma_weight_l1 : wt->delta_chroma_weight_l0;
	const s8 (*off_c)[2] = list ? wt->chroma_offset_l1 : wt->chroma_offset_l0;
	s32 luma_denom = wt->luma_log2_weight_denom;
	s32 chroma_denom = luma_denom + wt->delta_chroma_log2_weight_denom;
	unsigned int i;

	for (i = 0; i < refs; i++) {
		s32 yw = BIT(luma_denom) + delta_y[i];
		s32 cw0 = BIT(chroma_denom) + delta_c[i][0];
		s32 cw1 = BIT(chroma_denom) + delta_c[i][1];
		u32 idx = list * 16U + i;

		slice_msg[64 + idx] = cpu_to_le32(
			((u32)(off_y[i] & 0xff) << 12) |
			((u32)(yw & 0x1ff) << 3) |
			((u32)luma_denom & 7U));
		slice_msg[128 + idx] = cpu_to_le32(
			((u32)(off_c[i][0] & 0xff) << 12) |
			((u32)(cw0 & 0x1ff) << 3) |
			((u32)chroma_denom & 7U));
		slice_msg[160 + idx] = cpu_to_le32(
			((u32)(cw1 & 0x1ff)) |
			((u32)(off_c[i][1] & 0xff) << 9));
	}
}

static int gk_hevc_sync_apc(struct gk_vdec_ctx *ctx,
			    struct gk_vdec_frame_buf *cur,
			    const struct v4l2_ctrl_hevc_decode_params *decode,
			    s8 *dpb_to_apc)
{
	struct gk_vdec_frame_buf *refs[V4L2_HEVC_DPB_ENTRIES_NUM_MAX] = { };
	bool keep[GK_VDEC_DPB_SIZE] = { };
	unsigned int dpb_cnt = min_t(unsigned int, decode->num_active_dpb_entries,
				     V4L2_HEVC_DPB_ENTRIES_NUM_MAX);
	unsigned int i, slot;

	memset(dpb_to_apc, GK_VDEC_APC_INVALID, V4L2_HEVC_DPB_ENTRIES_NUM_MAX);

	for (i = 0; i < dpb_cnt; i++) {
		struct gk_vdec_frame_buf *ref =
			gk_vdec_find_ref_by_ts(ctx, decode->dpb[i].timestamp);

		if (!ref || !ref->recon_valid)
			return -EINVAL;
		refs[i] = ref;
		if (ref->apc_slot >= 0 && ref->apc_slot < GK_VDEC_DPB_SIZE &&
		    ctx->apc[ref->apc_slot] == ref) {
			keep[ref->apc_slot] = true;
			dpb_to_apc[i] = ref->apc_slot;
		}
	}

	/* Evict stale APC slots not referenced by current picture */
	for (slot = 0; slot < GK_VDEC_DPB_SIZE; slot++) {
		if (!keep[slot] && ctx->apc[slot]) {
			ctx->apc[slot]->apc_slot = GK_VDEC_APC_INVALID;
			ctx->apc[slot] = NULL;
		}
	}

	/* Assign APC slots to newly referenced DPB frames */
	for (i = 0; i < dpb_cnt; i++) {
		if (dpb_to_apc[i] >= 0)
			continue;
		for (slot = 0; slot < GK_VDEC_DPB_SIZE; slot++) {
			if (!ctx->apc[slot]) {
				ctx->apc[slot] = refs[i];
				refs[i]->apc_slot = (s8)slot;
				dpb_to_apc[i] = (s8)slot;
				break;
			}
		}
		if (dpb_to_apc[i] < 0)
			return -ENOSPC;
	}

	/* Ensure current output buffer isn't stuck in an active APC slot */
	if (cur->apc_slot >= 0 && cur->apc_slot < GK_VDEC_DPB_SIZE &&
	    ctx->apc[cur->apc_slot] == cur) {
		ctx->apc[cur->apc_slot] = NULL;
		cur->apc_slot = GK_VDEC_APC_INVALID;
	}

	return 0;
}

static int gk_hevc_copy_bitstream(struct gk_vdec_ctx *ctx,
				  struct vb2_v4l2_buffer *src,
				  const struct v4l2_ctrl_hevc_slice_params *slices,
				  unsigned int num_slices,
				  struct gk_hevc_stream_seg *segs)
{
	u8 *src_cpu = vb2_plane_vaddr(&src->vb2_buf, 0);
	size_t payload = vb2_get_plane_payload(&src->vb2_buf, 0);
	size_t src_off = 0, dst_off = 0;
	unsigned int i;
	int ret;

	if (!src_cpu || !payload)
		return -EINVAL;
	src_cpu += src->vb2_buf.planes[0].data_offset;
	if (payload > GK_VDEC_MAX_BITSTREAM - GK_VDEC_STREAM_GUARD)
		return -E2BIG;

	ret = gk_vdec_ensure_bitstream(ctx, payload + GK_VDEC_STREAM_GUARD, 0);
	if (ret)
		return ret;

	/*
	 * Convert only slice_segment_data (from slice->data_byte_offset onward)
	 * from EBSP to RBSP. That avoids shifting data_byte_offset when the
	 * slice header itself contains 0x00 0x00 0x03 emulation prevention bytes.
	 */
	for (i = 0; i < num_slices; i++) {
		const struct v4l2_ctrl_hevc_slice_params *sl = &slices[i];
		size_t nal_size = DIV_ROUND_UP(sl->bit_size, 8U);
		size_t data_ebsp_len, rbsp_len;
		u64 removed_bits, hdr_bits;

		if (!nal_size || nal_size > payload - src_off ||
		    sl->data_byte_offset >= nal_size)
			return -EINVAL;

		data_ebsp_len = nal_size - sl->data_byte_offset;
		rbsp_len = gk_vdec_ebsp_to_rbsp(ctx->bitstream.cpu + dst_off,
						src_cpu + src_off + sl->data_byte_offset,
						data_ebsp_len);
		hdr_bits = (u64)sl->data_byte_offset * 8ULL;
		removed_bits = (u64)(data_ebsp_len - rbsp_len) * 8ULL;
		if (hdr_bits + removed_bits >= sl->bit_size)
			return -EINVAL;

		segs[i].data_offset = (u32)dst_off;
		segs[i].valid_bits = (u32)(sl->bit_size - hdr_bits - removed_bits);
		src_off += nal_size;
		dst_off += rbsp_len;
	}

	if (src_off != payload)
		return -EINVAL;

	memset(ctx->bitstream.cpu + dst_off, 0, GK_VDEC_STREAM_GUARD);
	return 0;
}

int gk_vdec_hevc_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		     struct vb2_v4l2_buffer *dst, bool *run_hw)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct gk_vdec_frame_buf *frame = vb2_to_gk_frame(dst);
	const struct v4l2_ctrl_hevc_decode_params *decode;
	const struct v4l2_ctrl_hevc_sps *sps;
	const struct v4l2_ctrl_hevc_pps *pps;
	const struct v4l2_ctrl_hevc_scaling_matrix *scaling;
	const struct v4l2_ctrl_hevc_slice_params *slices;
	struct v4l2_ctrl *slice_ctrl;
	unsigned int num_slices, dpb_cnt, i;
	struct gk_hevc_tiles tiles;
	struct gk_hevc_stream_seg *segs;
	s8 dpb_to_apc[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
	u32 min_cb_log2, ctb_log2, min_tb_log2, max_tb_log2;
	u32 min_pcm_log2, max_pcm_log2, pcm_bd_luma, pcm_bd_chroma;
	u32 width, height, ctb_w, ctb_h, total_ctbs;
	u32 pitch, padded_h, y_bytes, field_gap;
	u32 stride_2b, offset_2b, y_bytes_2b, frame_end_off;
	u32 uv_order, pub_cfg0, pub_cfg1, val, indep_addr = 0;
	bool ten_bit, pcm_en, scaling_en, tiles_en, linear_en, inner_ram;
	dma_addr_t down_dma, ext_dma, scratch_dma, recon_dma, cur_pmv, fallback_dma;
	dma_addr_t stream_base;
	void *down;
	__le32 *pic;
	int ret;

	*run_hw = false;

	decode = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_HEVC_DECODE_PARAMS);
	sps = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_HEVC_SPS);
	pps = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_HEVC_PPS);
	scaling = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_HEVC_SCALING_MATRIX);
	slice_ctrl = v4l2_ctrl_find(&ctx->ctrl_handler,
				    V4L2_CID_STATELESS_HEVC_SLICE_PARAMS);
	slices = slice_ctrl ? slice_ctrl->p_cur.p : NULL;
	num_slices = slice_ctrl ? slice_ctrl->elems : 0;

	if (!decode || !sps || !pps || !slices || !num_slices ||
	    num_slices > GK_VDEC_HEVC_MAX_SLICES)
		return -EINVAL;

	if (sps->chroma_format_idc != 1 ||
	    sps->bit_depth_luma_minus8 != sps->bit_depth_chroma_minus8 ||
	    (sps->bit_depth_luma_minus8 != 0 && sps->bit_depth_luma_minus8 != 2) ||
	    (sps->flags & V4L2_HEVC_SPS_FLAG_SEPARATE_COLOUR_PLANE))
		return -EINVAL;

	ten_bit = (sps->bit_depth_luma_minus8 == 2);
	if (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_P010 && !ten_bit)
		return -EINVAL;

	min_cb_log2 = sps->log2_min_luma_coding_block_size_minus3 + 3U;
	ctb_log2 = min_cb_log2 + sps->log2_diff_max_min_luma_coding_block_size;
	min_tb_log2 = sps->log2_min_luma_transform_block_size_minus2 + 2U;
	max_tb_log2 = min_tb_log2 + sps->log2_diff_max_min_luma_transform_block_size;
	if (ctb_log2 < 4U || ctb_log2 > 6U)
		return -EINVAL;

	width = sps->pic_width_in_luma_samples;
	height = sps->pic_height_in_luma_samples;
	if (width < GK_VDEC_MIN_WIDTH || width > GK_VDEC_MAX_WIDTH ||
	    height < GK_VDEC_MIN_HEIGHT || height > GK_VDEC_MAX_HEIGHT)
		return -EINVAL;

	ctb_w = DIV_ROUND_UP(width, BIT(ctb_log2));
	ctb_h = DIV_ROUND_UP(height, BIT(ctb_log2));
	total_ctbs = ctb_w * ctb_h;
	if (!total_ctbs || total_ctbs > BIT(20))
		return -EINVAL;

	ret = gk_hevc_init_tiles(pps, ctb_w, ctb_h, &tiles);
	if (ret)
		return ret;

	pcm_en = !!(sps->flags & V4L2_HEVC_SPS_FLAG_PCM_ENABLED);
	min_pcm_log2 = pcm_en ?
		(sps->log2_min_pcm_luma_coding_block_size_minus3 + 3U) : 0U;
	max_pcm_log2 = pcm_en ?
		(min_pcm_log2 + sps->log2_diff_max_min_pcm_luma_coding_block_size) : 0U;
	pcm_bd_luma = pcm_en ? (sps->pcm_sample_bit_depth_luma_minus1 + 1U) : 0U;
	pcm_bd_chroma = pcm_en ? (sps->pcm_sample_bit_depth_chroma_minus1 + 1U) : 0U;
	scaling_en = !!(sps->flags & V4L2_HEVC_SPS_FLAG_SCALING_LIST_ENABLED);
	tiles_en = !!(pps->flags & V4L2_HEVC_PPS_FLAG_TILES_ENABLED);

	/* Validate slice ordering & first slice independence */
	if (slices[0].slice_segment_addr != 0 ||
	    (slices[0].flags & V4L2_HEVC_SLICE_PARAMS_FLAG_DEPENDENT_SLICE_SEGMENT))
		return -EINVAL;

	ret = gk_hevc_sync_apc(ctx, frame, decode, dpb_to_apc);
	if (ret) {
		gk_vdec_reset_apc(ctx);
		return ret;
	}

	/* Always native 64x16 tiled mode (bit-exact across all inter frames & 10-bit) */
	linear_en = (!ten_bit && gk_vdec_force_linear == 1);

	ret = gk_vdec_ensure_frame_buf(ctx, frame, dst, width, height,
				       linear_en, ten_bit, true);
	if (ret)
		return ret;
	frame->monochrome = false;

	segs = kcalloc(num_slices, sizeof(*segs), GFP_KERNEL);
	if (!segs)
		return -ENOMEM;

	ret = gk_hevc_copy_bitstream(ctx, src, slices, num_slices, segs);
	if (ret) {
		kfree(segs);
		return ret;
	}

	down = ctx->down_msg.cpu;
	down_dma = ctx->down_msg.dma;
	ext_dma = vdec->ext_mem.dma;
	scratch_dma = ext_dma + GK_VDEC_EXT_SCRATCH_OFF;
	recon_dma = frame->direct_capture ?
		    vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0) :
		    frame->recon.dma;
	cur_pmv = round_down(frame->pmv.dma, 16);
	stream_base = round_down(ctx->bitstream.dma, 16);

	pitch = frame->pitch;
	padded_h = ALIGN(height, 64U);
	y_bytes = frame->y_bytes;
	field_gap = pitch * (padded_h - height);
	stride_2b = frame->stride_2b;
	offset_2b = frame->offset_2b;
	y_bytes_2b = frame->y_bytes_2b;
	frame_end_off = (y_bytes + y_bytes_2b) * 3U / 2U;
	inner_ram = (width <= 4096U);

	/* Clear PUB + CORE + PIC + UP report area */
	memset(down, 0, GK_VDEC_DOWN_SLICE_OFF);
	memset(down + GK_VDEC_DOWN_REPORT_OFF, 0,
	       GK_VDEC_MAX_UP_REPORTS * 4U * sizeof(__le32));

	/* PUB message */
	pub_cfg0 = ((total_ctbs - 1U) & 0xfffffU) | BIT(24);
	if (scaling_en)
		pub_cfg0 |= BIT(30);
	gk_vdec_down_put(down, 0x08, pub_cfg0);

	pub_cfg1 = 13U | (cur_pmv ? 0xc000U : 0x4000U) | 0x00030000U;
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
	gk_vdec_down_put(down, 0x34, 0);
	gk_vdec_down_put(down, 0x38, stride_2b);
	gk_vdec_down_put(down, 0x3c, offset_2b);
	gk_vdec_down_put(down, 0x40, y_bytes_2b);
	gk_vdec_down_put(down, 0x44, 0);
	gk_vdec_down_put(down, 0x50,
			 lower_32_bits(recon_dma + frame_end_off) >> 4);

	/* HEVC external scratch pointers */
	gk_vdec_down_put(down, 0x54, inner_ram ? 0U :
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_HEVC_SED_OFF) >> 4);
	gk_vdec_down_put(down, 0x58,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_HEVC_PMV_TOP_OFF) >> 4);
	gk_vdec_down_put(down, 0x5c, lower_32_bits(cur_pmv) >> 4);
	gk_vdec_down_put(down, 0x60,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_HEVC_RCN_OFF) >> 4);
	gk_vdec_down_put(down, 0x64,
			 lower_32_bits(ext_dma + GK_VDEC_EXT_HEVC_CABAC_OFF) >> 4);
	gk_vdec_down_put(down, 0x68,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_HEVC_PMV_LEFT_OFF) >> 4);
	gk_vdec_down_put(down, 0x6c,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_HEVC_SAO_LEFT_OFF) >> 4);
	gk_vdec_down_put(down, 0x70,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_HEVC_SAO_TOP_OFF) >> 4);
	gk_vdec_down_put(down, 0x74,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_HEVC_DBLK_LEFT_OFF) >> 4);
	gk_vdec_down_put(down, 0x78,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_HEVC_DBLK_TOP_OFF) >> 4);
	gk_vdec_down_put(down, 0x7c, (ctb_w - 1U) | ((ctb_h - 1U) << 16));
	gk_vdec_down_put(down, 0x80,
			 (tiles_en ? (u32)pps->num_tile_columns_minus1 : 0U) |
			 ((tiles_en ? (u32)pps->num_tile_rows_minus1 : 0U) << 16));

	/* CORE message table */
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x70,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x80,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_REPORT_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x90, num_slices);

	/* Find a valid fallback reference DMA for unused DPB slots */
	fallback_dma = recon_dma;
	for (i = 0; i < GK_VDEC_DPB_SIZE; i++) {
		if (ctx->apc[i] && ctx->apc[i]->recon_valid) {
			fallback_dma = ctx->apc[i]->direct_capture ?
				vb2_dma_contig_plane_dma_addr(
					&ctx->apc[i]->m2m_buf.vb.vb2_buf, 0) :
				ctx->apc[i]->recon.dma;
			break;
		}
	}

	pic = down + GK_VDEC_DOWN_PIC_OFF;

	for (i = 0; i < GK_VDEC_DPB_SIZE; i++) {
		struct gk_vdec_frame_buf *ref = ctx->apc[i];
		dma_addr_t rdma = fallback_dma;

		if (ref && ref->recon_valid) {
			rdma = ref->direct_capture ?
				vb2_dma_contig_plane_dma_addr(
					&ref->m2m_buf.vb.vb2_buf, 0) :
				ref->recon.dma;
		}
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x500 + i * 4,
				 lower_32_bits(rdma) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x540 + i * 4,
				 lower_32_bits(rdma + y_bytes * 3U / 2U) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x580 + i * 4,
				 lower_32_bits(rdma + offset_2b) >> 4);
		pic[8 + i] = cpu_to_le32(lower_32_bits(rdma) >> 4);
	}

	for (i = 0; i < 3; i++) {
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5cc + i * 4,
				 width | (height << 16));
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5d8 + i * 4,
				 y_bytes);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5e4 + i * 4,
				 field_gap);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5f0 + i * 4,
				 y_bytes_2b);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5fc + i * 4,
				 pitch);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x608 + i * 4,
				 stride_2b);
	}
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x614,
			 lower_32_bits(recon_dma + y_bytes * 3U / 2U) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x618, field_gap);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x61c,
			 lower_32_bits(recon_dma + offset_2b) >> 4);

	/* PIC message */
	val = (ctb_w - 1U) |
	      ((ctb_h - 1U) << 9) |
	      ((u32)pcm_en << 18) |
	      ((u32)sps->chroma_format_idc << 19) |
	      (!!(sps->flags & V4L2_HEVC_SPS_FLAG_AMP_ENABLED) << 21) |
	      (!!(sps->flags & V4L2_HEVC_SPS_FLAG_SAMPLE_ADAPTIVE_OFFSET) << 22) |
	      (!!(pcm_en && (sps->flags & V4L2_HEVC_SPS_FLAG_PCM_LOOP_FILTER_DISABLED)) << 23) |
	      ((u32)scaling_en << 24) |
	      (!!(sps->flags & V4L2_HEVC_SPS_FLAG_STRONG_INTRA_SMOOTHING_ENABLED) << 25);
	pic[0] = cpu_to_le32(val);
	pic[1] = cpu_to_le32((u32)decode->pic_order_cnt_val);

	val = ctb_log2 |
	      (min_cb_log2 << 3) |
	      ((u32)sps->log2_diff_max_min_luma_coding_block_size << 6) |
	      (max_tb_log2 << 9) |
	      (min_tb_log2 << 12) |
	      (max_pcm_log2 << 15) |
	      (min_pcm_log2 << 18) |
	      ((u32)sps->max_transform_hierarchy_depth_intra << 21) |
	      ((u32)sps->max_transform_hierarchy_depth_inter << 24) |
	      (!!(pps->flags & V4L2_HEVC_PPS_FLAG_WEIGHTED_PRED) << 27) |
	      (!!(pps->flags & V4L2_HEVC_PPS_FLAG_WEIGHTED_BIPRED) << 28) |
	      ((u32)pps->log2_parallel_merge_level_minus2 << 29);
	pic[2] = cpu_to_le32(val);

	val = (sps->bit_depth_luma_minus8 + 8U) |
	      ((sps->bit_depth_chroma_minus8 + 8U) << 4) |
	      (pcm_bd_luma << 8) |
	      (pcm_bd_chroma << 12) |
	      ((6U * sps->bit_depth_luma_minus8) << 16) |
	      ((6U * sps->bit_depth_chroma_minus8) << 22);
	pic[3] = cpu_to_le32(val);

	dpb_cnt = min_t(unsigned int, decode->num_active_dpb_entries,
			V4L2_HEVC_DPB_ENTRIES_NUM_MAX);
	for (i = 0; i < dpb_cnt; i++) {
		s8 slot = dpb_to_apc[i];

		if (slot >= 0)
			pic[26 + slot] =
				cpu_to_le32((u32)decode->dpb[i].pic_order_cnt_val);
	}

	pic[54] = cpu_to_le32(width | (height << 16));
	gk_hevc_write_tile_pos(down, &tiles, ctb_log2, tiles_en);
	pic[55] = cpu_to_le32(lower_32_bits(down_dma + GK_VDEC_DOWN_TILE_POS_OFF) >> 4);

	val = (pps->pps_cr_qp_offset & 0x1f) |
	      ((pps->pps_cb_qp_offset & 0x1f) << 5) |
	      (!!(pps->flags & V4L2_HEVC_PPS_FLAG_CONSTRAINED_INTRA_PRED) << 10) |
	      (!!(pps->flags & V4L2_HEVC_PPS_FLAG_TRANSQUANT_BYPASS_ENABLED) << 11) |
	      (!!(pps->flags & V4L2_HEVC_PPS_FLAG_CU_QP_DELTA_ENABLED) << 12) |
	      ((u32)pps->diff_cu_qp_delta_depth << 13) |
	      ((ctb_log2 - pps->diff_cu_qp_delta_depth) << 16) |
	      ((u32)tiles_en << 19) |
	      (!!(pps->flags & V4L2_HEVC_PPS_FLAG_UNIFORM_SPACING) << 20) |
	      (!!(pps->flags & V4L2_HEVC_PPS_FLAG_ENTROPY_CODING_SYNC_ENABLED) << 21) |
	      (!!(pps->flags & V4L2_HEVC_PPS_FLAG_SIGN_DATA_HIDING_ENABLED) << 22) |
	      (!!(pps->flags & V4L2_HEVC_PPS_FLAG_TRANSFORM_SKIP_ENABLED) << 23) |
	      (!!(pps->flags & V4L2_HEVC_PPS_FLAG_LOOP_FILTER_ACROSS_TILES_ENABLED) << 24);
	pic[60] = cpu_to_le32(val);
	pic[61] = cpu_to_le32((tiles_en ? (u32)pps->num_tile_columns_minus1 : 0U) |
			      ((tiles_en ? (u32)pps->num_tile_rows_minus1 : 0U) << 16));
	pic[64] = cpu_to_le32(0x40000000U);
	pic[76] = cpu_to_le32(0x08000000U);

	if (scaling_en && scaling)
		gk_hevc_write_qmatrix(pic, scaling);

	/* SLICE messages */
	for (i = 0; i < num_slices; i++) {
		const struct v4l2_ctrl_hevc_slice_params *sl = &slices[i];
		__le32 *sm = down + GK_VDEC_DOWN_SLICE_OFF +
			     i * GK_VDEC_SLICE_SLOT_SIZE;
		dma_addr_t stream_pos = ctx->bitstream.dma + segs[i].data_offset;
		dma_addr_t col_pmv = cur_pmv;
		bool pframe = (sl->slice_type == V4L2_HEVC_SLICE_TYPE_P);
		bool bframe = (sl->slice_type == V4L2_HEVC_SLICE_TYPE_B);
		bool dep = !!(sl->flags &
			      V4L2_HEVC_SLICE_PARAMS_FLAG_DEPENDENT_SLICE_SEGMENT);
		bool temporal_mvp = (pframe || bframe) &&
			!!(sl->flags &
			   V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_TEMPORAL_MVP_ENABLED);
		bool low_delay = true;
		bool end_of_indep;
		unsigned int refs_l0 = (pframe || bframe) ?
			(sl->num_ref_idx_l0_active_minus1 + 1U) : 0U;
		unsigned int refs_l1 = bframe ?
			(sl->num_ref_idx_l1_active_minus1 + 1U) : 0U;
		u32 start_ts = gk_hevc_rs_to_ts(&tiles, ctb_w,
						sl->slice_segment_addr);
		u32 end_ts, end_rs, end_row, qp;
		unsigned int j;

		if (sl->slice_type > V4L2_HEVC_SLICE_TYPE_I ||
		    sl->slice_segment_addr >= total_ctbs ||
		    refs_l0 > V4L2_HEVC_DPB_ENTRIES_NUM_MAX ||
		    refs_l1 > V4L2_HEVC_DPB_ENTRIES_NUM_MAX) {
			kfree(segs);
			return -EINVAL;
		}

		if (i + 1U < num_slices) {
			u32 next_ts = gk_hevc_rs_to_ts(&tiles, ctb_w,
						       slices[i + 1].slice_segment_addr);
			if (next_ts <= start_ts) {
				kfree(segs);
				return -EINVAL;
			}
			end_ts = next_ts - 1U;
			end_of_indep = !(slices[i + 1].flags &
				V4L2_HEVC_SLICE_PARAMS_FLAG_DEPENDENT_SLICE_SEGMENT);
		} else {
			end_ts = total_ctbs - 1U;
			end_of_indep = true;
		}
		end_rs = gk_hevc_ts_to_rs(&tiles, ctb_w, end_ts);
		end_row = end_rs / ctb_w;

		if (!dep)
			indep_addr = sl->slice_segment_addr;

		memset(sm, 0, GK_VDEC_SLICE_SLOT_SIZE);

		sm[0] = cpu_to_le32(
			lower_32_bits(round_down(stream_pos, 16) - stream_base) >> 4);
		sm[1] = cpu_to_le32((lower_32_bits(stream_pos) << 3) & 0x7fU);
		sm[2] = cpu_to_le32(segs[i].valid_bits);

		for (j = 0; j < refs_l0; j++) {
			u8 dpb_idx = sl->ref_idx_l0[j];
			s8 slot;

			if (dpb_idx >= dpb_cnt) {
				kfree(segs);
				return -EINVAL;
			}
			slot = dpb_to_apc[dpb_idx];
			if (slot < 0 || !ctx->apc[slot]) {
				kfree(segs);
				return -EINVAL;
			}
			if (decode->dpb[dpb_idx].pic_order_cnt_val >
			    decode->pic_order_cnt_val)
				low_delay = false;
			if (decode->dpb[dpb_idx].flags &
			    V4L2_HEVC_DPB_ENTRY_LONG_TERM_REFERENCE)
				sm[13] |= cpu_to_le32(BIT(j));
			sm[15 + j / 8U] |= cpu_to_le32((u32)slot << (4U * (j % 8U)));
		}

		for (j = 0; j < refs_l1; j++) {
			u8 dpb_idx = sl->ref_idx_l1[j];
			s8 slot;

			if (dpb_idx >= dpb_cnt) {
				kfree(segs);
				return -EINVAL;
			}
			slot = dpb_to_apc[dpb_idx];
			if (slot < 0 || !ctx->apc[slot]) {
				kfree(segs);
				return -EINVAL;
			}
			if (decode->dpb[dpb_idx].pic_order_cnt_val >
			    decode->pic_order_cnt_val)
				low_delay = false;
			if (decode->dpb[dpb_idx].flags &
			    V4L2_HEVC_DPB_ENTRY_LONG_TERM_REFERENCE)
				sm[14] |= cpu_to_le32(BIT(j));
			sm[17 + j / 8U] |= cpu_to_le32((u32)slot << (4U * (j % 8U)));
		}

		qp = (u32)(26 + pps->init_qp_minus26 + sl->slice_qp_delta);
		sm[6] = cpu_to_le32(
			indep_addr |
			(!!(sl->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_CABAC_INIT) << 18) |
			((qp & 0x7fU) << 19) |
			((u32)dep << 26) |
			((u32)low_delay << 27));

		/* V4L2 B=0,P=1,I=2 -> GK6323 HW B=2,P=1,I=0 (s_slice_type_map) */
		val = 2U - sl->slice_type;
		if (pframe || bframe) {
			val |= (refs_l0 << 2) |
			       (refs_l1 << 8) |
			       (!!(sl->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_MVD_L1_ZERO) << 14) |
			       ((u32)temporal_mvp << 15) |
			       ((refs_l0 ? refs_l0 - 1U : 0U) << 16) |
			       ((refs_l1 ? refs_l1 - 1U : 0U) << 20) |
			       ((5U - sl->five_minus_max_num_merge_cand) << 24);
		}
		if (temporal_mvp) {
			bool col_l0 = !!(sl->flags &
				V4L2_HEVC_SLICE_PARAMS_FLAG_COLLOCATED_FROM_L0);
			u8 col_dpb;
			s8 col_slot;

			if (col_l0) {
				if (sl->collocated_ref_idx >= refs_l0) {
					kfree(segs);
					return -EINVAL;
				}
				col_dpb = sl->ref_idx_l0[sl->collocated_ref_idx];
			} else {
				if (sl->collocated_ref_idx >= refs_l1) {
					kfree(segs);
					return -EINVAL;
				}
				col_dpb = sl->ref_idx_l1[sl->collocated_ref_idx];
			}
			col_slot = dpb_to_apc[col_dpb];
			if (col_slot < 0 || !ctx->apc[col_slot]) {
				kfree(segs);
				return -EINVAL;
			}
			col_pmv = round_down(ctx->apc[col_slot]->pmv.dma, 16);
			val |= ((u32)col_l0 << 27) | ((u32)col_slot << 28);
		}
		sm[7] = cpu_to_le32(val);

		sm[8] = cpu_to_le32(sl->slice_segment_addr);
		sm[9] = cpu_to_le32((sl->slice_segment_addr % ctb_w) |
				    ((sl->slice_segment_addr / ctb_w) << 16));
		sm[10] = cpu_to_le32(start_ts);
		sm[11] = cpu_to_le32((sl->slice_cr_qp_offset & 0x1f) |
				     ((sl->slice_cb_qp_offset & 0x1f) << 8));

		val = (!!(sl->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_LOOP_FILTER_ACROSS_SLICES_ENABLED)) |
		      (!!(sl->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_DEBLOCKING_FILTER_DISABLED) << 1) |
		      (!!(sl->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_SAO_CHROMA) << 2) |
		      (!!(sl->flags & V4L2_HEVC_SLICE_PARAMS_FLAG_SLICE_SAO_LUMA) << 3) |
		      ((sl->slice_beta_offset_div2 & 0xf) << 8) |
		      ((sl->slice_tc_offset_div2 & 0xf) << 16);
		sm[12] = cpu_to_le32(val);

		sm[23] = cpu_to_le32(lower_32_bits(col_pmv) >> 4);
		sm[24] = cpu_to_le32(0x400aU | ((3U * sps->bit_depth_luma_minus8) << 8));

		sm[43] = cpu_to_le32(end_rs);
		sm[44] = cpu_to_le32(end_ts);
		sm[62] = cpu_to_le32(end_row | (end_row << 16) |
				     ((u32)end_of_indep << 31));
		if (i + 1U < num_slices) {
			dma_addr_t next_dma = down_dma + GK_VDEC_DOWN_SLICE_OFF +
					      (i + 1U) * GK_VDEC_SLICE_SLOT_SIZE;
			sm[63] = cpu_to_le32(lower_32_bits(next_dma) >> 4);
		}

		if (pframe && (pps->flags & V4L2_HEVC_PPS_FLAG_WEIGHTED_PRED))
			gk_hevc_write_weights(sm, &sl->pred_weight_table, 0, refs_l0);
		if (bframe && (pps->flags & V4L2_HEVC_PPS_FLAG_WEIGHTED_BIPRED)) {
			gk_hevc_write_weights(sm, &sl->pred_weight_table, 0, refs_l0);
			gk_hevc_write_weights(sm, &sl->pred_weight_table, 1, refs_l1);
		}
	}

	kfree(segs);

	/* Sync current recon & all active APC reference surfaces for device */
	if (!frame->direct_capture)
		gk_vdec_dma_sync_for_device(vdec, &frame->recon);
	for (i = 0; i < GK_VDEC_DPB_SIZE; i++) {
		if (ctx->apc[i] && ctx->apc[i] != frame &&
		    !ctx->apc[i]->direct_capture && ctx->apc[i]->recon_valid)
			gk_vdec_dma_sync_for_device(vdec, &ctx->apc[i]->recon);
	}

	frame->ref_ts = src->vb2_buf.timestamp;
	ctx->job_inner_ram = inner_ram;
	ctx->job_total_units = total_ctbs;
	*run_hw = true;
	return 0;
}

int gk_vdec_hevc_check_report(struct gk_vdec_ctx *ctx,
			      const struct gk_vdec_hw_result *res)
{
	const __le32 *rep = ctx->down_msg.cpu + GK_VDEC_DOWN_REPORT_OFF;
	u32 count = min_t(u32, res->reports, GK_VDEC_MAX_UP_REPORTS);
	u32 last_end = 0;
	unsigned int i;

	if (!count) {
		dev_dbg(ctx->vdec->dev, "HEVC UP report count is 0\n");
		return 0;
	}

	for (i = 0; i < count; i++) {
		u32 end_ctb = le32_to_cpu(rep[i * 4 + 2]) & GENMASK(19, 0);

		if (end_ctb > last_end)
			last_end = end_ctb;
	}

	if (last_end + 1U < ctx->job_total_units) {
		dev_warn_ratelimited(ctx->vdec->dev,
				     "HEVC short decode: end_ctb=%u expected=%u reports=%u\n",
				     last_end, ctx->job_total_units - 1U, count);
	}
	return 0;
}
