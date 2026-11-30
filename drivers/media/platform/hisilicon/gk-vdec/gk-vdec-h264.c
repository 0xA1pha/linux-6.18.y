// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C VDH H.264 stateless decoder (Baseline, Main, High).
 *
 * Hardware message serialization for H.264 / AVC decode:
 *   hal_h264_write_slice_msg_ref_pic_frame/field, hal_h264_make_apc_2_idx_list0.
 */

#include <linux/bitfield.h>
#include <linux/kernel.h>
#include <linux/string.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-vdec.h"

/* Picture word 0 bitfields (hal_h264_write_pic_msg) */
#define GK_H264_PIC_WIDTH		GENMASK(13, 0)
#define GK_H264_PIC_STRUCTURE		GENMASK(15, 14)
#define GK_H264_PIC_HEIGHT		GENMASK(24, 16)
#define GK_H264_PIC_420			BIT(25)
#define GK_H264_PIC_CONSTRAINED_INTRA	BIT(26)
#define GK_H264_PIC_ENTROPY_CODING	BIT(27)
#define GK_H264_PIC_TRANSFORM_8X8	BIT(28)
#define GK_H264_PIC_REFERENCE		BIT(31)

/* Slice word 6 bitfields */
#define GK_H264_SLICE_FIRST_MB		GENMASK(19, 0)
#define GK_H264_SLICE_CABAC_INIT	GENMASK(25, 24)
#define GK_H264_SLICE_QP		GENMASK(31, 26)

/* Slice word 7 bitfields */
#define GK_H264_SLICE_HW_TYPE		GENMASK(1, 0)
#define GK_H264_SLICE_TYPE_I		0U
#define GK_H264_SLICE_TYPE_P		1U
#define GK_H264_SLICE_TYPE_B		2U
#define GK_H264_SLICE_LIST0_SIZE	GENMASK(7, 2)
#define GK_H264_SLICE_LIST1_SIZE	GENMASK(13, 8)
#define GK_H264_SLICE_DIRECT_8X8	BIT(14)
#define GK_H264_SLICE_DIRECT_SPATIAL	BIT(15)
#define GK_H264_SLICE_LIST0_ACTIVE	GENMASK(20, 16)
#define GK_H264_SLICE_LIST1_ACTIVE	GENMASK(25, 21)

/* Slice word 10 bitfields */
#define GK_H264_SLICE_CHROMA_QP2	GENMASK(4, 0)
#define GK_H264_SLICE_CHROMA_QP1	GENMASK(9, 5)
#define GK_H264_SLICE_WEIGHT		GENMASK(17, 16)

/* Slice word 11 bitfields */
#define GK_H264_SLICE_DEBLOCK		GENMASK(1, 0)
#define GK_H264_SLICE_BETA		GENMASK(11, 8)
#define GK_H264_SLICE_ALPHA		GENMASK(19, 16)

/* Reference flags nibble in slice words 12..19 */
#define GK_H264_REF_MBAFF		BIT(0)
#define GK_H264_REF_PAIR		BIT(1)
#define GK_H264_REF_TOP			BIT(2)
#define GK_H264_REF_LONG_TERM		BIT(3)

void gk_vdec_h264_reset_apc(struct gk_vdec_ctx *ctx)
{
	unsigned int i;

	for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
		if (ctx->apc[i]) {
			ctx->apc[i]->apc_slot = GK_VDEC_APC_INVALID;
			ctx->apc[i] = NULL;
		}
	}
}

void gk_vdec_h264_reset_state(struct gk_vdec_ctx *ctx)
{
	ctx->h264_controls_valid = false;
	ctx->h264_partial = false;
	ctx->h264_slices = 0;
	ctx->h264_stream_bytes = 0;
	ctx->h264_total_mbs = 0;
	ctx->h264_last_first_mb = 0;
	ctx->h264_cur_frame = NULL;
	ctx->h264_pending_dst = NULL;
	ctx->h264_pending_field = false;
	ctx->h264_pending_bottom = false;
	ctx->h264_pending_ts = 0;
}

static bool gk_h264_self_field(struct gk_vdec_ctx *ctx,
			       const struct gk_vdec_frame_buf *cur,
			       const struct v4l2_h264_dpb_entry *entry)
{
	return ctx->h264_pending_field &&
	       cur->recon_valid &&
	       entry->reference_ts == ctx->h264_pending_ts;
}

static int gk_h264_sync_apc(struct gk_vdec_ctx *ctx,
			    struct gk_vdec_frame_buf *cur,
			    const struct v4l2_ctrl_h264_decode_params *decode,
			    s8 dpb_to_apc[GK_VDEC_H264_DPB_SIZE])
{
	struct gk_vdec_frame_buf *active[GK_VDEC_H264_DPB_SIZE] = {};
	bool keep[GK_VDEC_H264_DPB_SIZE] = {};
	unsigned int i, j, slot;

	memset(dpb_to_apc, GK_VDEC_APC_INVALID, GK_VDEC_H264_DPB_SIZE);

	for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
		if (!(decode->dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE))
			continue;

		if (gk_h264_self_field(ctx, cur, &decode->dpb[i]))
			active[i] = cur;
		else
			active[i] = gk_vdec_find_ref_by_ts(ctx,
						decode->dpb[i].reference_ts);

		if (!active[i] || !active[i]->recon_valid)
			return -EINVAL;

		for (j = 0; j < i; j++)
			if (active[j] == active[i])
				return -EINVAL;

		if (active[i]->apc_slot >= 0 &&
		    active[i]->apc_slot < GK_VDEC_H264_DPB_SIZE &&
		    ctx->apc[active[i]->apc_slot] == active[i])
			keep[active[i]->apc_slot] = true;
		else
			active[i]->apc_slot = GK_VDEC_APC_INVALID;
	}

	/* Evict stale APC slots */
	for (slot = 0; slot < GK_VDEC_H264_DPB_SIZE; slot++) {
		if (!ctx->apc[slot] || keep[slot])
			continue;
		ctx->apc[slot]->apc_slot = GK_VDEC_APC_INVALID;
		ctx->apc[slot] = NULL;
	}

	/* Assign newly active DPB entries to free APC slots */
	for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
		if (!active[i])
			continue;
		if (active[i]->apc_slot >= 0) {
			dpb_to_apc[i] = active[i]->apc_slot;
			continue;
		}
		for (slot = 0; slot < GK_VDEC_H264_DPB_SIZE; slot++) {
			if (!ctx->apc[slot]) {
				ctx->apc[slot] = active[i];
				active[i]->apc_slot = slot;
				dpb_to_apc[i] = slot;
				break;
			}
		}
		if (dpb_to_apc[i] < 0)
			return -ENOSPC;
	}

	return 0;
}

static void gk_h264_write_qmatrix(__le32 *pic,
				  const struct v4l2_ctrl_h264_scaling_matrix *sc,
				  bool custom)
{
	unsigned int list, w, dst = 64;

	if (!custom) {
		for (; dst < 64 + 56; dst++)
			pic[dst] = cpu_to_le32(0x10101010U);
		return;
	}

	for (list = 0; list < 6; list++) {
		const u8 *m = sc->scaling_list_4x4[list];

		for (w = 0; w < 16; w += 4)
			pic[dst++] = cpu_to_le32(m[w] |
						 ((u32)m[w + 2] << 8) |
						 ((u32)m[w + 1] << 16) |
						 ((u32)m[w + 3] << 24));
	}

	/* 4:2:0 uses Intra Y (0) and Inter Y (1) 8x8 scaling lists */
	for (list = 0; list < 2; list++) {
		const u8 *m = sc->scaling_list_8x8[list];

		for (w = 0; w < 64; w += 8) {
			pic[dst++] = cpu_to_le32(m[w] |
						 ((u32)m[w + 2] << 8) |
						 ((u32)m[w + 4] << 16) |
						 ((u32)m[w + 6] << 24));
			pic[dst++] = cpu_to_le32(m[w + 1] |
						 ((u32)m[w + 3] << 8) |
						 ((u32)m[w + 5] << 16) |
						 ((u32)m[w + 7] << 24));
		}
	}
}

static u32 gk_h264_ref_flags(const struct v4l2_h264_dpb_entry *entry,
			     const struct v4l2_h264_reference *ref,
			     bool field_pic, bool sps_mbaff)
{
	u32 flags = 0;

	if (entry->flags & V4L2_H264_DPB_ENTRY_FLAG_LONG_TERM)
		flags |= GK_H264_REF_LONG_TERM;
	if (field_pic) {
		if (entry->flags & V4L2_H264_DPB_ENTRY_FLAG_FIELD)
			flags |= GK_H264_REF_PAIR;
		else if (sps_mbaff)
			flags |= GK_H264_REF_MBAFF;
		if (ref->fields == V4L2_H264_TOP_FIELD_REF)
			flags |= GK_H264_REF_TOP;
	} else if (entry->flags & V4L2_H264_DPB_ENTRY_FLAG_FIELD) {
		flags |= GK_H264_REF_PAIR;
		if (entry->fields != V4L2_H264_FRAME_REF)
			flags |= GK_H264_REF_MBAFF;
	} else if (sps_mbaff) {
		flags |= GK_H264_REF_MBAFF;
	}
	return flags;
}

static u32 gk_h264_weight_word(s16 weight, s16 offset, u16 denom)
{
	return (((u32)weight & 0x1ffU) << 3) |
	       (((u32)offset & 0xffU) << 12) |
	       (denom & 0x7U);
}

static u32 gk_h264_chroma_v_word(s16 weight, s16 offset)
{
	return ((u32)weight & 0x1ffU) |
	       (((u32)offset & 0xffU) << 9);
}

static void gk_h264_write_weights(__le32 *slice_msg,
				  const struct v4l2_ctrl_h264_pred_weights *pw,
				  unsigned int list, unsigned int refs)
{
	const struct v4l2_h264_weight_factors *f = &pw->weight_factors[list];
	unsigned int luma_base = list ? 96 : 64;
	unsigned int cu_base = list ? 160 : 128;
	unsigned int cv_base = list ? 224 : 192;
	unsigned int i;

	for (i = 0; i < refs; i++) {
		slice_msg[luma_base + i] = cpu_to_le32(gk_h264_weight_word(
			f->luma_weight[i], f->luma_offset[i],
			pw->luma_log2_weight_denom));
		slice_msg[cu_base + i] = cpu_to_le32(gk_h264_weight_word(
			f->chroma_weight[i][0], f->chroma_offset[i][0],
			pw->chroma_log2_weight_denom));
		slice_msg[cv_base + i] = cpu_to_le32(gk_h264_chroma_v_word(
			f->chroma_weight[i][1], f->chroma_offset[i][1]));
	}
}

static void gk_h264_set_slice_mb_coords(__le32 *slice_msg, u32 width_mbs,
					bool mbaff, u32 first_mb, u32 last_mb)
{
	u32 q1 = first_mb / width_mbs;
	u32 r1 = first_mb % width_mbs;
	u32 q2 = last_mb / width_mbs;
	u32 r2 = last_mb % width_mbs;

	slice_msg[44] = cpu_to_le32(last_mb);
	slice_msg[61] = cpu_to_le32((r1 & 0xffffU) | ((q1 << mbaff) << 16));
	slice_msg[62] = cpu_to_le32((r2 & 0xffffU) |
				    (((q2 << mbaff) + mbaff) << 16));
}

/* Strip optional Annex-B start code prefix if START_CODE_ANNEX_B is active */
static int gk_h264_strip_start_code(struct gk_vdec_ctx *ctx, const u8 *data,
				    size_t len, size_t *offset_out,
				    size_t *len_out)
{
	struct v4l2_ctrl *ctrl = v4l2_ctrl_find(&ctx->ctrl_handler,
					V4L2_CID_STATELESS_H264_START_CODE);
	bool annex_b = ctrl &&
		       ctrl->val == V4L2_STATELESS_H264_START_CODE_ANNEX_B;

	if (!annex_b) {
		*offset_out = 0;
		*len_out = len;
		return 0;
	}

	if (len >= 4 && !data[0] && !data[1] && !data[2] && data[3] == 1) {
		*offset_out = 4;
		*len_out = len - 4;
		return 0;
	}
	if (len >= 3 && !data[0] && !data[1] && data[2] == 1) {
		*offset_out = 3;
		*len_out = len - 3;
		return 0;
	}

	*offset_out = 0;
	*len_out = len;
	return 0;
}

static int gk_h264_append_slice_rbsp(struct gk_vdec_ctx *ctx,
				     struct vb2_v4l2_buffer *src,
				     size_t nal_off, size_t nal_len,
				     bool cabac, dma_addr_t *slice_dma,
				     size_t *rbsp_len_out, u32 *tail_bits_out)
{
	const u8 *src_cpu;
	size_t off, required, rbsp_len, tail_bytes;
	u8 *dst_cpu;
	u32 tail_bits;
	int ret;

	off = ALIGN(ctx->h264_stream_bytes, 16);
	if (check_add_overflow(off, nal_len, &required) ||
	    check_add_overflow(required, GK_VDEC_STREAM_GUARD, &required) ||
	    required > GK_VDEC_MAX_BITSTREAM)
		return -E2BIG;

	ret = gk_vdec_ensure_bitstream(ctx, required, ctx->h264_stream_bytes);
	if (ret)
		return ret;

	src_cpu = vb2_plane_vaddr(&src->vb2_buf, 0);
	if (!src_cpu)
		return -EINVAL;
	src_cpu += src->vb2_buf.planes[0].data_offset + nal_off;

	dst_cpu = ctx->bitstream.cpu;
	if (off > ctx->h264_stream_bytes)
		memset(dst_cpu + ctx->h264_stream_bytes, 0,
		       off - ctx->h264_stream_bytes);

	rbsp_len = gk_vdec_ebsp_to_rbsp(dst_cpu + off, src_cpu, nal_len);
	/* Keep speculative VDH reads inside zeroed padding */
	memset(dst_cpu + off + rbsp_len, 0,
	       min_t(size_t, GK_VDEC_STREAM_GUARD, ctx->bitstream.size - off - rbsp_len));

	tail_bytes = rbsp_len;
	while (tail_bytes && !dst_cpu[off + tail_bytes - 1])
		tail_bytes--;
	if (!tail_bytes)
		return -EINVAL;

	tail_bits = (rbsp_len - tail_bytes) * 8U +
		    __ffs(dst_cpu[off + tail_bytes - 1]) + 1U;
	if (cabac)
		tail_bits--;

	*slice_dma = ctx->bitstream.dma + off;
	*rbsp_len_out = rbsp_len;
	*tail_bits_out = tail_bits;
	ctx->h264_stream_bytes = off + rbsp_len;
	return 0;
}

int gk_vdec_h264_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		     struct vb2_v4l2_buffer *dst, bool *run_hw)
{
	const struct v4l2_ctrl_h264_decode_params *decode;
	const struct v4l2_ctrl_h264_sps *sps;
	const struct v4l2_ctrl_h264_pps *pps;
	const struct v4l2_ctrl_h264_scaling_matrix *scaling;
	const struct v4l2_ctrl_h264_slice_params *slice;
	const struct v4l2_ctrl_h264_pred_weights *pred_weights;
	struct gk_vdec_frame_buf *frame = vb2_to_gk_frame(dst);
	struct gk_vdec_dev *vdec = ctx->vdec;
	void *down = ctx->down_msg.cpu;
	__le32 *pic = down + GK_VDEC_DOWN_PIC_OFF;
	__le32 *slice_msg;
	dma_addr_t slice_rbsp_dma, stream_base, bytes_pos, recon_dma, cur_pmv;
	dma_addr_t ext_dma = vdec->ext_mem.dma;
	dma_addr_t down_dma = ctx->down_msg.dma;
	dma_addr_t slice_msg_dma;
	size_t payload, nal_off, nal_len, rbsp_len;
	s64 header_bits;
	u64 valid_bits;
	u32 width_mbs, map_h, frame_h_mbs, pic_h_mbs, width, height;
	u32 pitch, padded_h, y_bytes, field_gap, frame_end_w, last_mb;
	u32 qp, pic0, val, tail_bits, refs_l0 = 0, refs_l1 = 0;
	u32 pub_cfg1, uv_order;
	s8 dpb_to_apc[GK_VDEC_H264_DPB_SIZE];
	bool new_frame, last_slice, new_surface;
	bool pframe, bframe, field_pic, bottom_field, sps_mbaff, mbaff;
	bool cabac, is_ref, linear_en, inner_ram;
	unsigned int i, slice_idx;
	int ret;

	*run_hw = false;

	decode = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_H264_DECODE_PARAMS);
	sps = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_H264_SPS);
	pps = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_H264_PPS);
	scaling = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_H264_SCALING_MATRIX);
	slice = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_H264_SLICE_PARAMS);
	pred_weights = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_H264_PRED_WEIGHTS);
	if (!decode || !sps || !pps || !scaling || !slice)
		return -EINVAL;

	if (sps->bit_depth_luma_minus8 || sps->bit_depth_chroma_minus8) {
		dev_err_ratelimited(vdec->dev, "H.264 10-bit not supported by GK6323 VDH\n");
		return -EINVAL;
	}
	if (sps->chroma_format_idc > 1)
		return -EINVAL;

	width_mbs = sps->pic_width_in_mbs_minus1 + 1U;
	map_h = sps->pic_height_in_map_units_minus1 + 1U;
	frame_h_mbs = map_h * ((sps->flags & V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY) ? 1U : 2U);
	width = width_mbs * 16U;
	height = frame_h_mbs * 16U;
	if (!width || !height || width > GK_VDEC_MAX_WIDTH ||
	    height > GK_VDEC_MAX_HEIGHT)
		return -EINVAL;

	field_pic = !!(decode->flags & V4L2_H264_DECODE_PARAM_FLAG_FIELD_PIC);
	bottom_field = !!(decode->flags & V4L2_H264_DECODE_PARAM_FLAG_BOTTOM_FIELD);
	sps_mbaff = !!(sps->flags & V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD);
	mbaff = !field_pic && sps_mbaff;
	pic_h_mbs = field_pic ? map_h : frame_h_mbs;
	cabac = !!(pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE);
	is_ref = !!decode->nal_ref_idc;

	/* Derive slice type from slice->slice_type (mod 5) */
	switch (slice->slice_type % 5U) {
	case V4L2_H264_SLICE_TYPE_P:
	case V4L2_H264_SLICE_TYPE_SP:
		pframe = true;
		bframe = false;
		break;
	case V4L2_H264_SLICE_TYPE_B:
		pframe = false;
		bframe = true;
		break;
	default:
		pframe = false;
		bframe = false;
		break;
	}

	if (pframe || bframe)
		refs_l0 = slice->num_ref_idx_l0_active_minus1 + 1U;
	if (bframe)
		refs_l1 = slice->num_ref_idx_l1_active_minus1 + 1U;
	if (refs_l0 > 32 || refs_l1 > 32)
		return -EINVAL;

	qp = (u32)(26 + pps->pic_init_qp_minus26 + slice->slice_qp_delta);
	if (qp > 51)
		return -EINVAL;

	payload = vb2_get_plane_payload(&src->vb2_buf, 0);
	if (payload <= src->vb2_buf.planes[0].data_offset)
		return -EINVAL;
	payload -= src->vb2_buf.planes[0].data_offset;

	ret = gk_h264_strip_start_code(ctx,
		(const u8 *)vb2_plane_vaddr(&src->vb2_buf, 0) +
		src->vb2_buf.planes[0].data_offset,
		payload, &nal_off, &nal_len);
	if (ret || !nal_len)
		return -EINVAL;

	new_frame = !ctx->h264_partial;
	last_slice = !(src->flags & V4L2_BUF_FLAG_M2M_HOLD_CAPTURE_BUF);

	if (new_frame) {
		if (slice->first_mb_in_slice != 0)
			return -EINVAL;
		ctx->h264_slices = 0;
		ctx->h264_stream_bytes = 0;
		ctx->h264_decode = *decode;
		ctx->h264_sps = *sps;
		ctx->h264_pps = *pps;
		ctx->h264_scaling = *scaling;
		ctx->h264_controls_valid = true;
	} else {
		if (!ctx->h264_controls_valid ||
		    ctx->h264_slices >= GK_VDEC_H264_MAX_SLICES ||
		    slice->first_mb_in_slice <= ctx->h264_last_first_mb)
			return -EINVAL;
	}

	/*
	 * GK6323 VDH native 64x16 tiled format is bit-exact across all I/P/B
	 * reference predictions and all resolutions up to 4K; detiling in
	 * gk_vdec_present_frame converts tiled NV21 -> linear NV12/NV21.
	 */
	if (gk_vdec_force_linear >= 0)
		linear_en = !!gk_vdec_force_linear;
	else
		linear_en = false;

	/* Second field of an interlaced pair reuses the same surface */
	new_surface = new_frame &&
		      !(field_pic && ctx->h264_pending_field &&
			ctx->h264_pending_dst == dst);

	ret = gk_h264_sync_apc(ctx, frame, decode, dpb_to_apc);
	if (ret) {
		gk_vdec_h264_reset_apc(ctx);
		return ret;
	}

	if (new_surface) {
		ret = gk_vdec_ensure_frame_buf(ctx, frame, dst, width, height,
					       linear_en, false, false);
		if (ret)
			return ret;
		frame->monochrome = !sps->chroma_format_idc;
		if (field_pic) {
			if (!frame->direct_capture) {
				gk_vdec_dma_sync_for_cpu(vdec, &frame->recon);
				memset(frame->recon.cpu, 0, frame->recon.size);
				gk_vdec_dma_sync_for_device(vdec, &frame->recon);
			}
			memset(frame->pmv.cpu, 0, frame->pmv.size);
		}
	} else if (!frame->recon_valid) {
		return -EINVAL;
	}

	ret = gk_h264_append_slice_rbsp(ctx, src, nal_off, nal_len, cabac,
					&slice_rbsp_dma, &rbsp_len, &tail_bits);
	if (ret)
		return ret;

	header_bits = slice->header_bit_size;
	if (cabac)
		header_bits = ALIGN(header_bits, 8);
	if (header_bits < 0 || (u64)header_bits >= (u64)rbsp_len * 8ULL)
		return -EINVAL;

	valid_bits = (u64)rbsp_len * 8ULL - (u64)header_bits;
	if (tail_bits >= valid_bits || valid_bits - tail_bits > U32_MAX)
		return -EINVAL;
	valid_bits -= tail_bits;

	recon_dma = frame->direct_capture ?
		    vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0) :
		    frame->recon.dma;
	cur_pmv = frame->pmv.dma;
	if (field_pic && bottom_field)
		cur_pmv += frame->pmv.size / 2;

	pitch = frame->pitch;
	padded_h = ALIGN(height, 64U);
	y_bytes = linear_en ? (pitch * height) : (pitch * padded_h);
	field_gap = pitch * (padded_h - height);
	frame_end_w = lower_32_bits(recon_dma + y_bytes * 3U / 2U) >> 4;
	inner_ram = (width_mbs <= 256U) && !(width_mbs > 119U && mbaff);

	slice_idx = ctx->h264_slices;
	slice_msg = down + GK_VDEC_DOWN_SLICE_OFF +
		    slice_idx * GK_VDEC_SLICE_SLOT_SIZE;
	slice_msg_dma = down_dma + GK_VDEC_DOWN_SLICE_OFF +
			slice_idx * GK_VDEC_SLICE_SLOT_SIZE;

	if (new_frame) {
		u32 pic_struct = 0;

		memset(down, 0, GK_VDEC_DOWN_SLICE_OFF);
		memset(down + GK_VDEC_DOWN_REPORT_OFF, 0,
		       GK_VDEC_MAX_UP_REPORTS * 16U);

		/* Public DOWN message */
		gk_vdec_down_put(down, 0x08,
				 0x41000000U | (width_mbs * pic_h_mbs - 1U));

		pub_cfg1 = 0x00030000U;
		if (!field_pic || !bottom_field)
			pub_cfg1 |= BIT(14);
		if (is_ref && cur_pmv)
			pub_cfg1 |= BIT(15);
		if (linear_en)
			pub_cfg1 |= BIT(29);
		gk_vdec_down_put(down, 0x0c, pub_cfg1);

		gk_vdec_down_put(down, 0x10,
				 lower_32_bits(down_dma + GK_VDEC_DOWN_PIC_OFF) >> 4);
		gk_vdec_down_put(down, 0x18,
				 lower_32_bits(round_down(ctx->bitstream.dma, 16)) >> 4);

		uv_order = (gk_vdec_uv_order_override >= 0) ?
			   (u32)gk_vdec_uv_order_override : 1U;
		gk_vdec_down_put(down, 0x20, uv_order);
		gk_vdec_down_put(down, 0x24, lower_32_bits(recon_dma) >> 4);
		gk_vdec_down_put(down, 0x28, pitch);
		gk_vdec_down_put(down, 0x30, y_bytes);
		gk_vdec_down_put(down, 0x50, frame_end_w);
		gk_vdec_down_put(down, 0x54, inner_ram ? 0U :
				 lower_32_bits(ext_dma + GK_VDEC_EXT_H264_SED_OFF) >> 4);
		gk_vdec_down_put(down, 0x58,
				 lower_32_bits(ext_dma + GK_VDEC_EXT_H264_PMV_OFF) >> 4);
		gk_vdec_down_put(down, 0x5c, lower_32_bits(cur_pmv) >> 4);
		gk_vdec_down_put(down, 0x60,
				 lower_32_bits(ext_dma + GK_VDEC_EXT_H264_RCN_OFF) >> 4);
		gk_vdec_down_put(down, 0x64,
				 lower_32_bits(ext_dma + GK_VDEC_EXT_H264_CABAC_OFF) >> 4);
		gk_vdec_down_put(down, 0x78,
				 lower_32_bits(ext_dma + GK_VDEC_EXT_H264_DBLK_OFF) >> 4);
		gk_vdec_down_put(down, 0x7c,
				 (width_mbs - 1U) | ((pic_h_mbs - 1U) << 16));
		gk_vdec_down_put(down, 0x80, 0);

		/* Core table (GK_VDEC_DOWN_CORE_OFF) */
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x70,
				 lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x80,
				 lower_32_bits(down_dma + GK_VDEC_DOWN_REPORT_OFF) >> 4);

		/* 16 DPB reference triplets + GK_PIC[10..25] */
		{
			dma_addr_t fallback_dma = recon_dma;

			for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
				if (ctx->apc[i] && ctx->apc[i]->recon_valid) {
					fallback_dma = ctx->apc[i]->direct_capture ?
						vb2_dma_contig_plane_dma_addr(
							&ctx->apc[i]->m2m_buf.vb.vb2_buf, 0) :
						ctx->apc[i]->recon.dma;
					break;
				}
			}

			for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
				struct gk_vdec_frame_buf *ref = ctx->apc[i];
				dma_addr_t rdma = fallback_dma;
				u32 rend_w;

				if (ref && ref->recon_valid) {
					rdma = ref->direct_capture ?
						vb2_dma_contig_plane_dma_addr(
							&ref->m2m_buf.vb.vb2_buf, 0) :
						ref->recon.dma;
				}
				rend_w = lower_32_bits(rdma + y_bytes * 3U / 2U) >> 4;

				gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x500 + i * 4,
						 lower_32_bits(rdma) >> 4);
				gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x540 + i * 4,
						 rend_w);
				gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x580 + i * 4,
						 lower_32_bits(rdma) >> 4);
				pic[10 + i] = cpu_to_le32(lower_32_bits(rdma) >> 4);
			}
		}

		for (i = 0; i < 3; i++) {
			gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5cc + i * 4,
					 width | (height << 16));
			gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5d8 + i * 4,
					 y_bytes);
			gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5e4 + i * 4,
					 field_gap);
			gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5fc + i * 4,
					 pitch);
		}
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x614, frame_end_w);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x618, field_gap);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x61c,
				 lower_32_bits(recon_dma) >> 4);

		/* Picture message (GK_VDEC_DOWN_PIC_OFF) */
		if (field_pic)
			pic_struct = bottom_field ? 2U : 1U;
		else if (mbaff)
			pic_struct = 3U;

		pic0 = FIELD_PREP(GK_H264_PIC_WIDTH, width_mbs - 1U) |
		       FIELD_PREP(GK_H264_PIC_HEIGHT, pic_h_mbs - 1U) |
		       FIELD_PREP(GK_H264_PIC_STRUCTURE, pic_struct);
		if (sps->chroma_format_idc == 1)
			pic0 |= GK_H264_PIC_420;
		if (pps->flags & V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED)
			pic0 |= GK_H264_PIC_CONSTRAINED_INTRA;
		if (cabac)
			pic0 |= GK_H264_PIC_ENTROPY_CODING;
		if (pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE)
			pic0 |= GK_H264_PIC_TRANSFORM_8X8;
		if (is_ref)
			pic0 |= GK_H264_PIC_REFERENCE;
		pic[0] = cpu_to_le32(pic0);

		if (field_pic)
			pic[2] = cpu_to_le32((u32)(bottom_field ?
				decode->bottom_field_order_cnt :
				decode->top_field_order_cnt));
		else
			pic[2] = cpu_to_le32((u32)min(decode->top_field_order_cnt,
						      decode->bottom_field_order_cnt));
		if (mbaff) {
			pic[3] = cpu_to_le32((u32)decode->top_field_order_cnt);
			pic[4] = cpu_to_le32((u32)decode->bottom_field_order_cnt);
		}

		for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
			s8 slot = dpb_to_apc[i];

			if (slot < 0)
				continue;
			pic[27 + slot * 2] =
				cpu_to_le32((u32)decode->dpb[i].top_field_order_cnt);
			pic[28 + slot * 2] =
				cpu_to_le32((u32)decode->dpb[i].bottom_field_order_cnt);
		}

		gk_h264_write_qmatrix(pic, scaling,
				      !!(pps->flags &
					 V4L2_H264_PPS_FLAG_SCALING_MATRIX_PRESENT));
	}

	/* Build slice message slot */
	memset(slice_msg, 0, GK_VDEC_SLICE_SLOT_SIZE);
	stream_base = round_down(ctx->bitstream.dma, 16);
	bytes_pos = slice_rbsp_dma + (u32)(header_bits >> 3);

	slice_msg[0] = cpu_to_le32(
		lower_32_bits(round_down(bytes_pos, 16) - stream_base) >> 4);
	slice_msg[1] = cpu_to_le32(
		((lower_32_bits(bytes_pos) << 3) + (u32)(header_bits & 7)) & 0x7fU);
	slice_msg[2] = cpu_to_le32((u32)valid_bits);

	val = FIELD_PREP(GK_H264_SLICE_FIRST_MB, slice->first_mb_in_slice) |
	      FIELD_PREP(GK_H264_SLICE_CABAC_INIT, slice->cabac_init_idc) |
	      FIELD_PREP(GK_H264_SLICE_QP, qp);
	slice_msg[6] = cpu_to_le32(val);

	val = FIELD_PREP(GK_H264_SLICE_HW_TYPE,
			 bframe ? GK_H264_SLICE_TYPE_B :
			 pframe ? GK_H264_SLICE_TYPE_P :
			 GK_H264_SLICE_TYPE_I);
	if (pframe || bframe) {
		val |= FIELD_PREP(GK_H264_SLICE_LIST0_SIZE, refs_l0) |
		       FIELD_PREP(GK_H264_SLICE_LIST0_ACTIVE,
				  refs_l0 ? refs_l0 - 1U : 0U);
	}
	if (bframe) {
		val |= FIELD_PREP(GK_H264_SLICE_LIST1_SIZE, refs_l1) |
		       FIELD_PREP(GK_H264_SLICE_LIST1_ACTIVE,
				  refs_l1 ? refs_l1 - 1U : 0U);
		if (slice->flags & V4L2_H264_SLICE_FLAG_DIRECT_SPATIAL_MV_PRED)
			val |= GK_H264_SLICE_DIRECT_SPATIAL;
	}
	if (sps->flags & V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE)
		val |= GK_H264_SLICE_DIRECT_8X8;
	slice_msg[7] = cpu_to_le32(val);

	/* Reference lists L0 and L1 */
	for (i = 0; i < refs_l0; i++) {
		const struct v4l2_h264_reference *ref = &slice->ref_pic_list0[i];
		const struct v4l2_h264_dpb_entry *ent;
		s8 slot;
		u32 rcode, rflags, w;

		if (ref->index >= GK_VDEC_H264_DPB_SIZE)
			return -EINVAL;
		ent = &decode->dpb[ref->index];
		slot = dpb_to_apc[ref->index];
		if (slot < 0 || !ctx->apc[slot])
			return -EINVAL;

		rcode = ((u32)slot << 1) |
			((field_pic && ref->fields == V4L2_H264_BOTTOM_FIELD_REF) ? 1U : 0U);
		w = le32_to_cpu(slice_msg[20 + i / 4]);
		w |= rcode << (5U * (i % 4U));
		slice_msg[20 + i / 4] = cpu_to_le32(w);

		rflags = gk_h264_ref_flags(ent, ref, field_pic, sps_mbaff);
		w = le32_to_cpu(slice_msg[12 + i / 8]);
		w |= rflags << (4U * (i % 8U));
		slice_msg[12 + i / 8] = cpu_to_le32(w);
	}

	for (i = 0; i < refs_l1; i++) {
		const struct v4l2_h264_reference *ref = &slice->ref_pic_list1[i];
		const struct v4l2_h264_dpb_entry *ent;
		s8 slot;
		u32 rcode, rflags, w;

		if (ref->index >= GK_VDEC_H264_DPB_SIZE)
			return -EINVAL;
		ent = &decode->dpb[ref->index];
		slot = dpb_to_apc[ref->index];
		if (slot < 0 || !ctx->apc[slot])
			return -EINVAL;

		rcode = ((u32)slot << 1) |
			((field_pic && ref->fields == V4L2_H264_BOTTOM_FIELD_REF) ? 1U : 0U);
		w = le32_to_cpu(slice_msg[28 + i / 4]);
		w |= rcode << (5U * (i % 4U));
		slice_msg[28 + i / 4] = cpu_to_le32(w);

		rflags = gk_h264_ref_flags(ent, ref, field_pic, sps_mbaff);
		w = le32_to_cpu(slice_msg[16 + i / 8]);
		w |= rflags << (4U * (i % 8U));
		slice_msg[16 + i / 8] = cpu_to_le32(w);
	}

	/* Co-located PMV address for B slices (words 8..9, shifted >> 4) */
	if (bframe && refs_l1 > 0) {
		const struct v4l2_h264_reference *ref = &slice->ref_pic_list1[0];
		const struct v4l2_h264_dpb_entry *ent = &decode->dpb[ref->index];
		s8 slot = dpb_to_apc[ref->index];
		struct gk_vdec_frame_buf *col = ctx->apc[slot];
		dma_addr_t col_pmv = round_down(col->pmv.dma, 16);

		if (field_pic &&
		    (ent->flags & V4L2_H264_DPB_ENTRY_FLAG_FIELD) &&
		    ref->fields == V4L2_H264_BOTTOM_FIELD_REF)
			col_pmv += col->pmv.size / 2;
		slice_msg[8] = cpu_to_le32(lower_32_bits(col_pmv) >> 4);
		if (!field_pic &&
		    (ent->flags & V4L2_H264_DPB_ENTRY_FLAG_FIELD) &&
		    ent->fields == V4L2_H264_FRAME_REF)
			slice_msg[9] = cpu_to_le32(
				lower_32_bits(round_down(col->pmv.dma, 16) +
					      col->pmv.size / 2) >> 4);
	}

	/* APC -> L0 index reverse map (words 36..43, hal_h264_make_apc_2_idx_list0) */
	if (pframe || bframe) {
		for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
			unsigned int pol;

			for (pol = 0; pol < 2; pol++) {
				u32 map = 0, entry_idx = i * 2 + pol, w;
				unsigned int j;

				for (j = 0; j < refs_l0; j++) {
					const struct v4l2_h264_reference *r =
						&slice->ref_pic_list0[j];

					if (dpb_to_apc[r->index] != (s8)i)
						continue;
					if (field_pic && r->fields !=
					    (pol ? V4L2_H264_BOTTOM_FIELD_REF :
						   V4L2_H264_TOP_FIELD_REF))
						continue;
					map = j;
					break;
				}
				w = le32_to_cpu(slice_msg[36 + entry_idx / 4]);
				w |= (map & 0x1fU) << (5U * (entry_idx % 4U));
				slice_msg[36 + entry_idx / 4] = cpu_to_le32(w);
			}
		}
	}

	/* Chroma QP offsets + weighted pred mode (word 10) */
	val = FIELD_PREP(GK_H264_SLICE_CHROMA_QP1,
			 pps->chroma_qp_index_offset & 0x1f) |
	      FIELD_PREP(GK_H264_SLICE_CHROMA_QP2,
			 pps->second_chroma_qp_index_offset & 0x1f);
	if (pframe && (pps->flags & V4L2_H264_PPS_FLAG_WEIGHTED_PRED))
		val |= FIELD_PREP(GK_H264_SLICE_WEIGHT, 1U);
	else if (bframe)
		val |= FIELD_PREP(GK_H264_SLICE_WEIGHT, pps->weighted_bipred_idc);
	slice_msg[10] = cpu_to_le32(val);

	/* Deblocking filter control (word 11) */
	val = FIELD_PREP(GK_H264_SLICE_DEBLOCK, slice->disable_deblocking_filter_idc) |
	      FIELD_PREP(GK_H264_SLICE_BETA, slice->slice_beta_offset_div2 & 0xf) |
	      FIELD_PREP(GK_H264_SLICE_ALPHA, slice->slice_alpha_c0_offset_div2 & 0xf);
	slice_msg[11] = cpu_to_le32(val);

	/* Weighted prediction tables (words 64..255) */
	if (pred_weights && V4L2_H264_CTRL_PRED_WEIGHTS_REQUIRED(pps, slice)) {
		gk_h264_write_weights(slice_msg, pred_weights, 0, refs_l0);
		if (bframe)
			gk_h264_write_weights(slice_msg, pred_weights, 1, refs_l1);
	}

	/* Final MB & slice chaining (words 44, 61, 62, 63) */
	last_mb = (width_mbs * pic_h_mbs - 1U) / (mbaff ? 2U : 1U);
	gk_h264_set_slice_mb_coords(slice_msg, width_mbs, mbaff,
				    slice->first_mb_in_slice, last_mb);
	slice_msg[63] = 0;

	if (slice_idx > 0) {
		__le32 *prev = down + GK_VDEC_DOWN_SLICE_OFF +
			       (slice_idx - 1U) * GK_VDEC_SLICE_SLOT_SIZE;
		u32 prev_first = FIELD_GET(GK_H264_SLICE_FIRST_MB,
					   le32_to_cpu(prev[6]));

		gk_h264_set_slice_mb_coords(prev, width_mbs, mbaff,
					    prev_first,
					    slice->first_mb_in_slice - 1U);
		prev[63] = cpu_to_le32(lower_32_bits(slice_msg_dma) >> 4);
	}

	ctx->h264_slices = slice_idx + 1U;
	ctx->h264_last_first_mb = slice->first_mb_in_slice;
	ctx->h264_total_mbs = width_mbs * pic_h_mbs;
	ctx->h264_inner_ram = inner_ram;
	ctx->job_inner_ram = inner_ram;
	ctx->job_total_units = ctx->h264_total_mbs;
	ctx->h264_cur_frame = frame;

	if (!last_slice) {
		ctx->h264_partial = true;
		return 0;
	}

	/* Final slice of picture: finalize slice count & sync DMA buffers */
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x90, ctx->h264_slices);

	/* Sync current recon & all active APC reference surfaces for device */
	if (!frame->direct_capture)
		gk_vdec_dma_sync_for_device(vdec, &frame->recon);
	for (i = 0; i < GK_VDEC_H264_DPB_SIZE; i++) {
		if (ctx->apc[i] && ctx->apc[i] != frame &&
		    !ctx->apc[i]->direct_capture && ctx->apc[i]->recon_valid)
			gk_vdec_dma_sync_for_device(vdec, &ctx->apc[i]->recon);
	}

	/* Track pending field pair state */
	if (field_pic) {
		if (!ctx->h264_pending_field) {
			ctx->h264_pending_field = true;
			ctx->h264_pending_bottom = bottom_field;
			ctx->h264_pending_dst = dst;
			ctx->h264_pending_ts = src->vb2_buf.timestamp;
		} else {
			ctx->h264_pending_field = false;
			ctx->h264_pending_dst = NULL;
		}
	} else {
		ctx->h264_pending_field = false;
		ctx->h264_pending_dst = NULL;
	}

	frame->ref_ts = src->vb2_buf.timestamp;
	ctx->h264_partial = false;
	*run_hw = true;
	return 0;
}

int gk_vdec_h264_check_report(struct gk_vdec_ctx *ctx,
			      const struct gk_vdec_hw_result *res)
{
	const __le32 *rep = ctx->down_msg.cpu + GK_VDEC_DOWN_REPORT_OFF;
	u32 count = min_t(u32, res->reports, GK_VDEC_MAX_UP_REPORTS);
	u32 last_end = 0;
	unsigned int i;

	if (!count) {
		dev_dbg(ctx->vdec->dev, "H.264 UP report count is 0\n");
		return 0;
	}

	for (i = 0; i < count; i++) {
		u32 end_mb = le32_to_cpu(rep[i * 4 + 2]) & GENMASK(19, 0);

		if (end_mb > last_end)
			last_end = end_mb;
	}

	if (last_end + 1U < ctx->h264_total_mbs) {
		dev_warn_ratelimited(ctx->vdec->dev,
				     "H.264 short decode: end_mb=%u expected=%u reports=%u\n",
				     last_end, ctx->h264_total_mbs - 1U, count);
	}
	return 0;
}
