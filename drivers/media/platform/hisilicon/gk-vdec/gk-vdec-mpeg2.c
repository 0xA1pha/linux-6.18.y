// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C VDH MPEG-2 / MPEG-1 stateless video decoder.
 *
 * Hardware message layout and register programming for MPEG-2 decode.
 * mp2_write_slice_info_no_dec_header).
 */

#include <linux/kernel.h>
#include <linux/string.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-vdec.h"

#define GK_MPEG2_SLICE_MSG_SIZE		32U
#define GK_MPEG2_MAX_SLICES		200U

static const u8 gk_mpeg2_zigzag[64] = {
	 0,  1,  8, 16,  9,  2,  3, 10,
	17, 24, 32, 25, 18, 11,  4,  5,
	12, 19, 26, 33, 40, 48, 41, 34,
	27, 20, 13,  6,  7, 14, 21, 28,
	35, 42, 49, 56, 57, 50, 43, 36,
	29, 22, 15, 23, 30, 37, 44, 51,
	58, 59, 52, 45, 38, 31, 39, 46,
	53, 60, 61, 54, 47, 55, 62, 63,
};

void gk_vdec_mpeg2_reset_state(struct gk_vdec_ctx *ctx)
{
	ctx->mpeg2_pending_field = false;
	ctx->mpeg2_pending_dst = NULL;
	ctx->mpeg2_pending_structure = 0;
	ctx->mpeg2_pending_coding_type = 0;
	ctx->mpeg2_pending_ts = 0;
}

static inline __le32 gk_mpeg2_pack4(u8 b0, u8 b1, u8 b2, u8 b3)
{
	return cpu_to_le32((u32)b0 | ((u32)b1 << 8) |
			   ((u32)b2 << 16) | ((u32)b3 << 24));
}

/* Matches factory hal_mpeg2_write_pic_msg D[16..47] transposed 8x8 layout */
static void gk_mpeg2_write_qmatrix(__le32 *pic,
				   const struct v4l2_ctrl_mpeg2_quantisation *q)
{
	u8 intra[64], non_intra[64];
	unsigned int i;

	for (i = 0; i < 64; i++) {
		u8 r = gk_mpeg2_zigzag[i];

		intra[r] = q->intra_quantiser_matrix[i];
		non_intra[r] = q->non_intra_quantiser_matrix[i];
	}

	for (i = 0; i < 8; i++) {
		pic[16 + 2 * i] = gk_mpeg2_pack4(intra[i], intra[16 + i],
						 intra[32 + i], intra[48 + i]);
		pic[17 + 2 * i] = gk_mpeg2_pack4(intra[8 + i], intra[24 + i],
						 intra[40 + i], intra[56 + i]);
		pic[32 + 2 * i] = gk_mpeg2_pack4(non_intra[i], non_intra[16 + i],
						 non_intra[32 + i], non_intra[48 + i]);
		pic[33 + 2 * i] = gk_mpeg2_pack4(non_intra[8 + i], non_intra[24 + i],
						 non_intra[40 + i], non_intra[56 + i]);
	}
}

/*
 * Scan MPEG-1/2 slices (start codes 00 00 01 01..af) and write VDH slice list
 * directly into DOWN_SLICE_OFF (32-byte stride, hal_mpeg2_write_slice_list).
 * Factory mp2_write_slice_info_no_dec_header points each entry to start + 3
 * (slice ID byte) and lets GK6323 VDH parse slice headers in hardware.
 */
static int gk_mpeg2_write_slices(struct gk_vdec_ctx *ctx, size_t payload,
				 dma_addr_t stream_base, u32 *num_slices_out)
{
	const u8 *data = ctx->bitstream.cpu;
	void *down = ctx->down_msg.cpu;
	dma_addr_t down_dma = ctx->down_msg.dma;
	size_t pos = 0;
	u32 count = 0;

	/* Skip any leading zero padding before first start code */
	while (pos + 4U <= payload &&
	       !(data[pos] == 0 && data[pos + 1] == 0 && data[pos + 2] == 1))
		pos++;

	while (pos + 4U <= payload) {
		__le32 *slc;
		dma_addr_t data_dma, aligned;
		size_t next, slen;
		u32 bit_off, bit_len;
		u8 code;

		if (data[pos] != 0 || data[pos + 1] != 0 || data[pos + 2] != 1)
			return -EINVAL;
		code = data[pos + 3];
		if (code == 0xb7) /* sequence_end_code */
			break;
		if (code < 0x01 || code > 0xaf) {
			pos += 4;
			while (pos + 4U <= payload &&
			       !(data[pos] == 0 && data[pos + 1] == 0 && data[pos + 2] == 1))
				pos++;
			continue;
		}
		if (count >= GK_MPEG2_MAX_SLICES)
			return -E2BIG;

		for (next = pos + 4U; next + 3U < payload; next++) {
			if (data[next] == 0 && data[next + 1] == 0 &&
			    data[next + 2] == 1)
				break;
		}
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
		      count * GK_MPEG2_SLICE_MSG_SIZE;
		memset(slc, 0, GK_MPEG2_SLICE_MSG_SIZE);
		slc[0] = cpu_to_le32(bit_len | (bit_off << 24));
		slc[1] = cpu_to_le32(lower_32_bits(aligned - stream_base) >> 4);
		if (count > 0) {
			__le32 *prev = down + GK_VDEC_DOWN_SLICE_OFF +
				       (count - 1U) * GK_MPEG2_SLICE_MSG_SIZE;
			dma_addr_t cur_dma = down_dma + GK_VDEC_DOWN_SLICE_OFF +
					     count * GK_MPEG2_SLICE_MSG_SIZE;
			prev[7] = cpu_to_le32(lower_32_bits(cur_dma) >> 4);
		}
		count++;
		pos = next;
	}

	if (!count)
		return -EINVAL;

	*num_slices_out = count;
	return 0;
}

int gk_vdec_mpeg2_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		      struct vb2_v4l2_buffer *dst, bool *run_hw)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct gk_vdec_frame_buf *frame = vb2_to_gk_frame(dst);
	struct gk_vdec_frame_buf *fwd_ref = NULL, *bwd_ref = NULL;
	const struct v4l2_ctrl_mpeg2_sequence *seq;
	const struct v4l2_ctrl_mpeg2_picture *pic_ctrl;
	const struct v4l2_ctrl_mpeg2_quantisation *quant;
	const u8 *src_cpu;
	size_t payload;
	u32 width, height, w_mb, frame_h_mb, pic_h_mb, total_mbs;
	u32 pitch, padded_h, y_bytes, field_gap, frame_end_off;
	u32 num_slices = 0, uv_order, pub_cfg1, val, i;
	bool mpeg1, progressive_seq, field_pic, second_field, linear_en, inner_ram;
	dma_addr_t down_dma, scratch_dma, recon_dma, pmv_dma, stream_base;
	dma_addr_t fwd_dma, bwd_dma;
	void *down;
	__le32 *pic;
	int ret;

	*run_hw = false;

	seq = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_MPEG2_SEQUENCE);
	pic_ctrl = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_MPEG2_PICTURE);
	quant = gk_vdec_find_ctrl_data(ctx, V4L2_CID_STATELESS_MPEG2_QUANTISATION);
	if (!seq || !pic_ctrl || !quant)
		return -EINVAL;

	if (seq->chroma_format != 1 ||
	    pic_ctrl->picture_structure < V4L2_MPEG2_PIC_TOP_FIELD ||
	    pic_ctrl->picture_structure > V4L2_MPEG2_PIC_FRAME ||
	    pic_ctrl->picture_coding_type < V4L2_MPEG2_PIC_CODING_TYPE_I ||
	    pic_ctrl->picture_coding_type > V4L2_MPEG2_PIC_CODING_TYPE_B ||
	    pic_ctrl->intra_dc_precision > 3)
		return -EINVAL;

	mpeg1 = (seq->profile_and_level_indication == 0);
	progressive_seq = !!(seq->flags & V4L2_MPEG2_SEQ_FLAG_PROGRESSIVE);
	field_pic = (pic_ctrl->picture_structure != V4L2_MPEG2_PIC_FRAME);

	width = ALIGN(seq->horizontal_size, 16U);
	frame_h_mb = progressive_seq ? DIV_ROUND_UP(seq->vertical_size, 16U) :
		     (2U * DIV_ROUND_UP(seq->vertical_size, 32U));
	height = frame_h_mb * 16U;
	w_mb = width / 16U;
	pic_h_mb = field_pic ? (frame_h_mb / 2U) : frame_h_mb;
	total_mbs = w_mb * pic_h_mb;

	if (width < GK_VDEC_MIN_WIDTH || width > GK_VDEC_MAX_WIDTH ||
	    height < GK_VDEC_MIN_HEIGHT || height > GK_VDEC_MAX_HEIGHT ||
	    !pic_h_mb)
		return -EINVAL;

	/* Field-pair tracking */
	second_field = false;
	if (field_pic && ctx->mpeg2_pending_field) {
		if (ctx->mpeg2_pending_dst == dst &&
		    ctx->mpeg2_pending_ts == src->vb2_buf.timestamp &&
		    ctx->mpeg2_pending_structure != pic_ctrl->picture_structure)
			second_field = true;
		else
			gk_vdec_mpeg2_reset_state(ctx);
	} else if (!field_pic && ctx->mpeg2_pending_field) {
		gk_vdec_mpeg2_reset_state(ctx);
	}

	/* Resolve reference anchors */
	if (pic_ctrl->picture_coding_type == V4L2_MPEG2_PIC_CODING_TYPE_P ||
	    pic_ctrl->picture_coding_type == V4L2_MPEG2_PIC_CODING_TYPE_B) {
		bool self_fwd = second_field &&
				pic_ctrl->picture_coding_type == V4L2_MPEG2_PIC_CODING_TYPE_P &&
				ctx->mpeg2_pending_coding_type == V4L2_MPEG2_PIC_CODING_TYPE_I;

		if (self_fwd)
			fwd_ref = frame;
		else
			fwd_ref = gk_vdec_find_ref_by_ts(ctx, pic_ctrl->forward_ref_ts);
		if (!fwd_ref || !fwd_ref->recon_valid) {
			dev_err_ratelimited(vdec->dev,
					    "MPEG2 missing fwd ref: type=%u struct=%u second=%u fwd_ts=%llu dst_ts=%llu\n",
					    pic_ctrl->picture_coding_type,
					    pic_ctrl->picture_structure,
					    second_field,
					    (unsigned long long)pic_ctrl->forward_ref_ts,
					    (unsigned long long)src->vb2_buf.timestamp);
			return -EINVAL;
		}
	}
	if (pic_ctrl->picture_coding_type == V4L2_MPEG2_PIC_CODING_TYPE_B) {
		bwd_ref = gk_vdec_find_ref_by_ts(ctx, pic_ctrl->backward_ref_ts);
		if (!bwd_ref || !bwd_ref->recon_valid)
			return -EINVAL;
	}

	/* Mark active MPEG-2 anchors in APC slots 0..1 so CMA reclaim protects them */
	gk_vdec_reset_apc(ctx);
	if (fwd_ref && fwd_ref != frame) {
		ctx->apc[0] = fwd_ref;
		fwd_ref->apc_slot = 0;
	}
	if (bwd_ref && bwd_ref != frame && bwd_ref != fwd_ref) {
		ctx->apc[1] = bwd_ref;
		bwd_ref->apc_slot = 1;
	}

	/* Native 64x16 tiled mode for bit-exact reference & field handling */
	linear_en = (!field_pic && gk_vdec_force_linear == 1);

	if (!second_field) {
		/*
		 * MPEG-2 open-GOP B-pictures can straddle an I-picture boundary,
		 * so only reclaim CAPTURE buffers already re-queued by userspace.
		 */
		ret = gk_vdec_ensure_frame_buf(ctx, frame, dst, width, height,
					       linear_en, false, false);
		if (ret)
			return ret;
		frame->monochrome = false;
		if (field_pic) {
			if (!frame->direct_capture && frame->recon.cpu)
				memset(frame->recon.cpu, 0, frame->recon.size);
			if (frame->pmv.cpu)
				memset(frame->pmv.cpu, 0, frame->pmv.size);
		}
	} else if (!frame->recon_valid || !frame->pmv.cpu) {
		return -EINVAL;
	}

	/* Copy raw MPEG-1/2 slice payload */
	src_cpu = vb2_plane_vaddr(&src->vb2_buf, 0);
	payload = vb2_get_plane_payload(&src->vb2_buf, 0);
	if (!src_cpu || payload <= src->vb2_buf.planes[0].data_offset)
		return -EINVAL;
	src_cpu += src->vb2_buf.planes[0].data_offset;
	payload -= src->vb2_buf.planes[0].data_offset;
	if (payload > GK_VDEC_MAX_BITSTREAM - GK_VDEC_STREAM_GUARD ||
	    (u64)payload * 8ULL + 24ULL > GENMASK(23, 0))
		return -E2BIG;

	ret = gk_vdec_ensure_bitstream(ctx, payload + GK_VDEC_STREAM_GUARD, 0);
	if (ret)
		return ret;
	memcpy(ctx->bitstream.cpu, src_cpu, payload);
	memset(ctx->bitstream.cpu + payload, 0, GK_VDEC_STREAM_GUARD);

	pitch = frame->pitch;
	padded_h = ALIGN(height, 64U);
	y_bytes = frame->y_bytes;
	field_gap = pitch * (padded_h - ALIGN(height, 2U));
	frame_end_off = y_bytes * 3U / 2U;
	inner_ram = (width <= 4096U);

	down = ctx->down_msg.cpu;
	down_dma = ctx->down_msg.dma;
	scratch_dma = vdec->ext_mem.dma + GK_VDEC_EXT_SCRATCH_OFF;
	recon_dma = frame->direct_capture ?
		    vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0) :
		    frame->recon.dma;
	pmv_dma = frame->pmv.dma;
	stream_base = round_down(ctx->bitstream.dma, 16);

	fwd_dma = fwd_ref ? (fwd_ref->direct_capture ?
			     vb2_dma_contig_plane_dma_addr(&fwd_ref->m2m_buf.vb.vb2_buf, 0) :
			     fwd_ref->recon.dma) : recon_dma;
	bwd_dma = bwd_ref ? (bwd_ref->direct_capture ?
			     vb2_dma_contig_plane_dma_addr(&bwd_ref->m2m_buf.vb.vb2_buf, 0) :
			     bwd_ref->recon.dma) : recon_dma;

	/* Clear PUB + CORE + PIC + UP report areas */
	memset(down, 0, GK_VDEC_DOWN_SLICE_OFF);
	memset(down + GK_VDEC_DOWN_REPORT_OFF, 0,
	       GK_VDEC_MAX_UP_REPORTS * 4U * sizeof(__le32));

	ret = gk_mpeg2_write_slices(ctx, payload, stream_base, &num_slices);
	if (ret)
		return ret;

	/* PUB message */
	gk_vdec_down_put(down, 0x08, ((total_mbs - 1U) & 0xfffffU) | 0x41400000U);

	pub_cfg1 = 3U | 0x0003c000U;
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
	gk_vdec_down_put(down, 0x7c, (w_mb - 1U) | ((pic_h_mb - 1U) << 16));
	gk_vdec_down_put(down, 0x80, 0);

	/* CORE message table */
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x70,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x80,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_REPORT_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x90, num_slices);

	/* Reference slots: slot 0 = forward ref, slot 1 = backward ref */
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x500,
			 lower_32_bits(fwd_dma) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x540,
			 lower_32_bits(fwd_dma + frame_end_off) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x504,
			 lower_32_bits(bwd_dma) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x544,
			 lower_32_bits(bwd_dma + frame_end_off) >> 4);

	for (i = 0; i < 3; i++) {
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5cc + i * 4,
				 (w_mb << 4) | (frame_h_mb << 20));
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
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x61c,
			 lower_32_bits(recon_dma) >> 4);

	/* PIC message (hal_mpeg2_write_pic_msg) */
	pic = down + GK_VDEC_DOWN_PIC_OFF;

	pic[0] = cpu_to_le32(((w_mb - 1U) & 0x1ffU) |
			     (((pic_h_mb - 1U) & 0x1ffU) << 16) |
			     (mpeg1 ? BIT(25) : 0U));

	val = (!!(pic_ctrl->flags & V4L2_MPEG2_PIC_FLAG_FRAME_PRED_DCT)) |
	      ((u32)(pic_ctrl->picture_structure & 3U) << 8) |
	      ((u32)(!field_pic || second_field) << 10) |
	      (!!(pic_ctrl->flags & V4L2_MPEG2_PIC_FLAG_CONCEALMENT_MV) << 16) |
	      ((u32)(pic_ctrl->picture_coding_type & 7U) << 24);
	pic[1] = cpu_to_le32(val);

	val = (pic_ctrl->f_code[1][1] & 0xfU) |
	      ((u32)(pic_ctrl->f_code[1][0] & 0xfU) << 8) |
	      ((u32)(pic_ctrl->f_code[0][1] & 0xfU) << 16) |
	      ((u32)(pic_ctrl->f_code[0][0] & 0xfU) << 24) |
	      ((pic_ctrl->flags & V4L2_MPEG2_PIC_FLAG_TOP_FIELD_FIRST) ? BIT(31) : 0U);
	pic[2] = cpu_to_le32(val);

	val = (pic_ctrl->intra_dc_precision & 3U) |
	      (!!(pic_ctrl->flags & V4L2_MPEG2_PIC_FLAG_Q_SCALE_TYPE) << 8) |
	      (!!(pic_ctrl->flags & V4L2_MPEG2_PIC_FLAG_INTRA_VLC) << 16) |
	      (!!(pic_ctrl->flags & V4L2_MPEG2_PIC_FLAG_ALT_SCAN) << 24);
	pic[3] = cpu_to_le32(val);

	/* D[4]=bwd_ref, D[5]=fwd_ref, D[6]=cur_recon, D[7]=cur_pmv */
	pic[4] = cpu_to_le32(lower_32_bits(bwd_dma) >> 4);
	pic[5] = cpu_to_le32(lower_32_bits(fwd_dma) >> 4);
	pic[6] = cpu_to_le32(lower_32_bits(recon_dma) >> 4);
	pic[7] = cpu_to_le32(lower_32_bits(pmv_dma) >> 4);

	/* Fallback whole-packet stream window (D[8..11]) */
	pic[8] = 0;
	pic[9] = cpu_to_le32(((u32)payload * 8U + 24U) |
			     ((u32)((ctx->bitstream.dma - stream_base) * 8U) << 24));
	pic[10] = 0;
	pic[11] = 0;

	gk_mpeg2_write_qmatrix(pic, quant);

	pic[63] = cpu_to_le32(lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);

	/* Sync recon & reference buffers for device */
	if (!frame->direct_capture)
		gk_vdec_dma_sync_for_device(vdec, &frame->recon);
	if (fwd_ref && fwd_ref != frame && !fwd_ref->direct_capture)
		gk_vdec_dma_sync_for_device(vdec, &fwd_ref->recon);
	if (bwd_ref && bwd_ref != frame && bwd_ref != fwd_ref &&
	    !bwd_ref->direct_capture)
		gk_vdec_dma_sync_for_device(vdec, &bwd_ref->recon);

	if (field_pic && !second_field) {
		ctx->mpeg2_pending_field = true;
		ctx->mpeg2_pending_dst = dst;
		ctx->mpeg2_pending_structure = pic_ctrl->picture_structure;
		ctx->mpeg2_pending_coding_type = pic_ctrl->picture_coding_type;
		ctx->mpeg2_pending_ts = src->vb2_buf.timestamp;
	} else {
		gk_vdec_mpeg2_reset_state(ctx);
	}

	frame->ref_ts = src->vb2_buf.timestamp;
	ctx->job_inner_ram = inner_ram;
	ctx->job_total_units = total_mbs;
	*run_hw = true;
	return 0;
}

int gk_vdec_mpeg2_check_report(struct gk_vdec_ctx *ctx,
			       const struct gk_vdec_hw_result *res)
{
	const __le32 *rep = ctx->down_msg.cpu + GK_VDEC_DOWN_REPORT_OFF;
	u32 count = min_t(u32, res->reports, GK_VDEC_MAX_UP_REPORTS);
	u32 last_end = 0;
	unsigned int i;

	if (!count) {
		dev_dbg(ctx->vdec->dev, "MPEG2 UP report count is 0\n");
		return 0;
	}

	for (i = 0; i < count; i++) {
		u32 end_mb = le32_to_cpu(rep[i * 4 + 2]) & GENMASK(19, 0);

		if (end_mb > last_end)
			last_end = end_mb;
	}

	if (last_end + 1U < ctx->job_total_units) {
		dev_warn_ratelimited(ctx->vdec->dev,
				     "MPEG2 short decode: end_mb=%u expected=%u reports=%u\n",
				     last_end, ctx->job_total_units - 1U, count);
	}
	return 0;
}
