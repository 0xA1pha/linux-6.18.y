// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C Stateful VC-1 / WMV3 decoder (Annex G & Annex L).
 *
 * Uses the reviewed histb-vdec-vc1 syntax/BPD/message engine with the
 * GK6323V100C hardware BPD window at wrapper + 0x700 (0xf8c3a700) and
 * GK6323 VDH DOWN message layout (hal_vc1_write_pub_msg / hal_vc1_write_msg /
 * hal_vc1_write_pic_msg / hal_vc1_write_slice_lst).
 */

#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <media/v4l2-event.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-vdec.h"
#include "../histb-vdec-vc1.h"
#include "../histb-vdec-vc1.c"

#define GK_VC1_SLOTS			6U
#define GK_VC1_MAX_BYTES		(SZ_8M - GK_VDEC_STREAM_GUARD)
#define GK_VC1_BPD_PLANE_STRIDE		2048U
#define GK_VC1_BPD_SIZE			(HISTB_VC1_BPD_PLANES * GK_VC1_BPD_PLANE_STRIDE)
#define GK_VC1_DISPLAY_QUEUE		4U
#define GK_VC1_BPD_MODE_ROWSKIP		4U

struct gk_vc1_slot {
	struct gk_vdec_frame_buf fb;
	struct histb_vc1_intensity_map intensity;
	struct histb_vc1_entry_point range_entry;
	u64 ts;
	u16 coded_width;
	u16 coded_height;
	u16 display_width;
	u16 display_height;
	u8 fcm;
	u8 halfpel;
	u8 range_reduction;
	u8 res_pic;
	u8 ref_dist;
	u8 ptype;
	bool valid;
};

struct gk_vc1_view_storage {
	struct histb_vc1_parse_view view;
	u8 *shadow;
	u32 *u2r;
};

struct gk_vdec_vc1 {
	struct mutex lock;
	struct histb_vc1_sequence sequence;
	struct histb_vc1_entry_point entry;
	struct histb_vc1_smp_sequence smp;
	struct histb_vc1_field_transaction field_txn;
	struct histb_vc1_display_state disp_state;
	struct histb_vc1_intensity_map pending_earlier_intensity;
	struct gk_vdec_dma_buf bpd;
	struct gk_vdec_dma_buf intensity;
	struct gk_vdec_dma_buf stage;
	struct gk_vc1_slot slot[GK_VC1_SLOTS];
	s8 ref[2];		/* [0] = earlier anchor, [1] = latest anchor */
	s8 pending_disp;	/* held anchor waiting for display reorder */
	s8 out_queue[GK_VC1_DISPLAY_QUEUE];
	u8 out_head;
	u8 out_count;
	u8 smp_rounding;
	u8 smp_res_pic;
	u8 pending_halfpel;
	bool annex_l;
	bool sequence_valid;
	bool entry_valid;
	bool smp_valid;
	bool need_intra;
	bool capture_configured;
	bool drain;
	bool eos;
	bool eos_pending_last;
	u32 cap_width;
	u32 cap_height;
	u32 coded_width;
	u32 coded_height;
	u32 display_width;
	u32 display_height;
};

void gk_vdec_vc1_free(struct gk_vdec_ctx *ctx);

static int gk_vc1_result_to_errno(int result)
{
	switch (result) {
	case HISTB_VC1_OK:
		return 0;
	case HISTB_VC1_NOT_READY:
		return -ENODATA;
	case HISTB_VC1_UNSUPPORTED:
		return -EOPNOTSUPP;
	case HISTB_VC1_HW_ERROR:
		return -EIO;
	default:
		return -EINVAL;
	}
}

static void gk_vc1_free_slot(struct gk_vdec_ctx *ctx, struct gk_vc1_slot *s)
{
	gk_vdec_dma_free(ctx->vdec, &s->fb.recon);
	gk_vdec_dma_free(ctx->vdec, &s->fb.pmv);
	memset(s, 0, sizeof(*s));
	s->fb.apc_slot = GK_VDEC_APC_INVALID;
	s->fb.vp9_slot_id = GK_VDEC_APC_INVALID;
}

static void gk_vc1_free_slots(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc)
{
	unsigned int i;

	for (i = 0; i < GK_VC1_SLOTS; i++)
		gk_vc1_free_slot(ctx, &vc->slot[i]);
	vc->ref[0] = -1;
	vc->ref[1] = -1;
	vc->pending_disp = -1;
	vc->out_head = 0;
	vc->out_count = 0;
}

static void gk_vc1_reset_state(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc)
{
	gk_vc1_free_slots(ctx, vc);
	memset(&vc->sequence, 0, sizeof(vc->sequence));
	memset(&vc->entry, 0, sizeof(vc->entry));
	memset(&vc->smp, 0, sizeof(vc->smp));
	histb_vc1_field_transaction_reset(&vc->field_txn);
	memset(&vc->disp_state, 0, sizeof(vc->disp_state));
	vc->smp_rounding = 0;
	vc->smp_res_pic = 0;
	vc->sequence_valid = false;
	vc->entry_valid = false;
	vc->smp_valid = false;
	vc->need_intra = true;
	vc->drain = false;
	vc->eos = false;
	vc->eos_pending_last = false;
	vc->coded_width = 0;
	vc->coded_height = 0;
	vc->display_width = 0;
	vc->display_height = 0;
}

static bool gk_vc1_slot_busy(const struct gk_vdec_vc1 *vc, s8 idx)
{
	unsigned int i;

	if (vc->ref[0] == idx || vc->ref[1] == idx || vc->pending_disp == idx)
		return true;
	for (i = 0; i < vc->out_count; i++) {
		u8 pos = (vc->out_head + i) % GK_VC1_DISPLAY_QUEUE;

		if (vc->out_queue[pos] == idx)
			return true;
	}
	return false;
}

static int gk_vc1_alloc_slot(const struct gk_vdec_vc1 *vc)
{
	unsigned int i;

	for (i = 0; i < GK_VC1_SLOTS; i++)
		if (!gk_vc1_slot_busy(vc, (s8)i))
			return (int)i;
	return -EBUSY;
}

static void gk_vc1_queue_display(struct gk_vdec_vc1 *vc, s8 slot_idx)
{
	u8 tail;

	if (slot_idx < 0 || vc->out_count >= GK_VC1_DISPLAY_QUEUE)
		return;
	tail = (vc->out_head + vc->out_count) % GK_VC1_DISPLAY_QUEUE;
	vc->out_queue[tail] = slot_idx;
	vc->out_count++;
}

static int gk_vc1_ensure_slot(struct gk_vdec_ctx *ctx, struct gk_vc1_slot *s,
			      u32 coded_w, u32 coded_h, u32 disp_w, u32 disp_h)
{
	u32 pitch = gk_vdec_vdh_pitch(coded_w);
	u32 padded_h = ALIGN(coded_h, 64U);
	u32 mb_w = DIV_ROUND_UP(coded_w, 16U);
	u32 mb_h = DIV_ROUND_UP(coded_h, 16U);
	u32 y_bytes;
	size_t recon_size, pmv_size;
	int ret;

	if (check_mul_overflow(pitch, padded_h, &y_bytes) ||
	    check_add_overflow((size_t)y_bytes * 3U / 2U, (size_t)0x420U,
			       &recon_size))
		return -EOVERFLOW;
	pmv_size = ALIGN((size_t)mb_w * mb_h * 64U, SZ_4K);
	if (pmv_size < SZ_4K)
		pmv_size = SZ_4K;

	if (s->fb.recon_valid && s->fb.pitch == pitch &&
	    s->fb.recon.size >= recon_size && s->fb.pmv.size >= pmv_size) {
		s->fb.width = disp_w;
		s->fb.height = disp_h;
		s->coded_width = coded_w;
		s->coded_height = coded_h;
		s->display_width = disp_w;
		s->display_height = disp_h;
		return 0;
	}

	gk_vc1_free_slot(ctx, s);
	ret = gk_vdec_dma_alloc(ctx->vdec, &s->fb.recon, recon_size, true);
	if (ret)
		return ret;
	ret = gk_vdec_dma_alloc(ctx->vdec, &s->fb.pmv, pmv_size, false);
	if (ret) {
		gk_vdec_dma_free(ctx->vdec, &s->fb.recon);
		return ret;
	}
	s->fb.width = disp_w;
	s->fb.height = disp_h;
	s->fb.pitch = pitch;
	s->fb.y_bytes = y_bytes;
	s->fb.linear = false;
	s->fb.ten_bit = false;
	s->fb.direct_capture = false;
	s->fb.recon_valid = true;
	s->fb.monochrome = false;
	s->coded_width = coded_w;
	s->coded_height = coded_h;
	s->display_width = disp_w;
	s->display_height = disp_h;
	return 0;
}

static int gk_vc1_ensure_stage(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
			       size_t required)
{
	size_t alloc_size;
	struct gk_vdec_dma_buf next = { };
	int ret;

	if (required > GK_VDEC_MAX_BITSTREAM ||
	    check_add_overflow(required, (size_t)GK_VDEC_STREAM_GUARD, &required))
		return -EOVERFLOW;
	alloc_size = ALIGN(required, SZ_64K);
	if (vc->stage.size >= alloc_size)
		return 0;
	ret = gk_vdec_dma_alloc(ctx->vdec, &next, alloc_size, false);
	if (ret)
		return ret;
	gk_vdec_dma_free(ctx->vdec, &vc->stage);
	vc->stage = next;
	return 0;
}

static void gk_vc1_set_geometry(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
				u32 coded_w, u32 coded_h, u32 disp_w, u32 disp_h)
{
	u32 aligned_w = ALIGN(coded_w, 16U);
	u32 aligned_h = ALIGN(coded_h, 16U);
	bool coded_changed = vc->coded_width != aligned_w ||
			     vc->coded_height != aligned_h;
	bool display_changed = vc->display_width != disp_w ||
			       vc->display_height != disp_h;

	if (!coded_changed && !display_changed)
		return;
	if (coded_changed)
		gk_vc1_free_slots(ctx, vc);
	vc->coded_width = aligned_w;
	vc->coded_height = aligned_h;
	vc->display_width = disp_w;
	vc->display_height = disp_h;
	ctx->src_fmt.width = aligned_w;
	ctx->src_fmt.height = aligned_h;
	ctx->dst_fmt.width = disp_w;
	ctx->dst_fmt.height = disp_h;
	gk_vdec_fill_cap_fmt(&ctx->dst_fmt, &ctx->src_fmt);
	vc->capture_configured = vc->cap_width == vc->display_width &&
				 vc->cap_height == vc->display_height;
	v4l2_event_queue_fh(&ctx->fh, &(struct v4l2_event){
		.type = V4L2_EVENT_SOURCE_CHANGE,
		.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION,
	});
}

static bool gk_vc1_capture_ready(struct gk_vdec_ctx *ctx,
				 struct gk_vdec_vc1 *vc)
{
	struct vb2_queue *cap = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);

	if (!vb2_is_streaming(cap) || !v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx))
		return false;
	return vc->capture_configured ||
		(vc->cap_width == vc->display_width &&
		 vc->cap_height == vc->display_height);
}

static int gk_vc1_open_view(const u8 *raw, u32 raw_size,
			    struct gk_vc1_view_storage *storage)
{
	int ret;

	if (!raw || !raw_size || !storage)
		return -EINVAL;
	memset(storage, 0, sizeof(*storage));
	storage->shadow = kmalloc(raw_size, GFP_KERNEL);
	storage->u2r = kcalloc((size_t)raw_size + 1,
			       sizeof(*storage->u2r), GFP_KERNEL);
	if (!storage->shadow || !storage->u2r) {
		ret = -ENOMEM;
		goto err;
	}
	ret = histb_vc1_unescape_unit(raw, raw_size, storage->shadow, raw_size,
				      storage->u2r, raw_size + 1, &storage->view);
	if (ret) {
		ret = gk_vc1_result_to_errno(ret);
		goto err;
	}
	return 0;
err:
	kfree(storage->u2r);
	kfree(storage->shadow);
	memset(storage, 0, sizeof(*storage));
	return ret;
}

static void gk_vc1_close_view(struct gk_vc1_view_storage *storage)
{
	kfree(storage->u2r);
	kfree(storage->shadow);
	memset(storage, 0, sizeof(*storage));
}

static int gk_vc1_run_bpd(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
			  const struct histb_vc1_bpd_regs *in_regs,
			  u32 available_bits,
			  struct histb_vc1_bpd_result *result)
{
	struct histb_vc1_bpd_regs hw_regs = *in_regs;
	u32 state = 0, out0 = 0, out1 = 0;
	int ret;

	memset(vc->bpd.cpu, 0, vc->bpd.size);
	histb_vc1_encode_v5r6_bpd_regs(&hw_regs);
	/* Factory bpd_process sets bit 21 (bpd_mmu_en) for VDH 1:1 SMMU. */
	hw_regs.cfg[0] |= BIT(21);

	ret = gk_vdec_hw_run_bpd(ctx->vdec, hw_regs.cfg, &state, &out0, &out1);
	if (ret)
		return ret;
	ret = histb_vc1_parse_bpd_result(state, out0, out1, available_bits,
					 result);
	return gk_vc1_result_to_errno(ret);
}

static int gk_vc1_stage_bpd(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
			    const struct histb_vc1_parse_view *view,
			    u32 start_u_bit, struct histb_vc1_bpd_regs *regs,
			    u32 *available_bits)
{
	dma_addr_t cursor;
	u32 adjusted_offset;
	int ret;

	if (!view || !view->unescaped || !view->unescaped_size || !regs ||
	    !available_bits || start_u_bit >= view->unescaped_size * 8U)
		return -EINVAL;
	ret = gk_vc1_ensure_stage(ctx, vc, view->unescaped_size);
	if (ret)
		return ret;
	memset(vc->stage.cpu, 0, vc->stage.size);
	memcpy(vc->stage.cpu, view->unescaped, view->unescaped_size);
	cursor = vc->stage.dma + (start_u_bit >> 3);
	if (upper_32_bits(cursor))
		return -ERANGE;
	adjusted_offset = ((cursor & 15) << 3) | (start_u_bit & 7);
	regs->cfg[0] = (regs->cfg[0] & ~0xffU) | adjusted_offset;
	regs->cfg[1] = lower_32_bits(cursor) & ~15U;
	*available_bits = view->unescaped_size * 8U - start_u_bit;
	return 0;
}

static int gk_vc1_parse_picture_unit(struct gk_vdec_ctx *ctx,
				     struct gk_vdec_vc1 *vc,
				     const struct histb_vc1_unit *unit,
				     const struct histb_vc1_sequence *seq,
				     const struct histb_vc1_entry_point *entry,
				     const struct histb_vc1_bpd_layout *layout,
				     struct histb_vc1_parsed_picture *picture)
{
	struct gk_vc1_view_storage storage;
	struct histb_vc1_bpd_result bpd_result;
	struct histb_vc1_bpd_regs bpd_regs;
	dma_addr_t payload_dma = ctx->bitstream.dma + unit->payload_offset;
	const u8 *payload = ctx->bitstream.cpu + unit->payload_offset;
	u32 available_bits;
	int ret;

	if (upper_32_bits(payload_dma))
		return -ERANGE;
	ret = gk_vc1_open_view(payload, unit->payload_size, &storage);
	if (ret)
		return ret;
	ret = histb_vc1_parse_progressive_b_picture_view(
		&storage.view, 0, lower_32_bits(payload_dma), seq, entry,
		layout, picture);
	if (ret == HISTB_VC1_NEEDS_BPD) {
		bpd_regs = picture->bpd_regs;
		ret = gk_vc1_stage_bpd(ctx, vc, &storage.view,
				       picture->bpd_start_u_bits, &bpd_regs,
				       &available_bits);
		if (ret)
			goto out;
		ret = gk_vc1_run_bpd(ctx, vc, &bpd_regs, available_bits,
				     &bpd_result);
		if (ret)
			goto out;
		ret = gk_vc1_result_to_errno(
			histb_vc1_resume_progressive_b_picture_view(
				&storage.view, entry, &bpd_result, picture));
	} else {
		ret = gk_vc1_result_to_errno(ret);
	}
out:
	gk_vc1_close_view(&storage);
	return ret;
}

static int gk_vc1_parse_slice_unit(struct gk_vdec_ctx *ctx,
				   struct gk_vdec_vc1 *vc,
				   const struct histb_vc1_unit *unit,
				   const struct histb_vc1_sequence *seq,
				   const struct histb_vc1_entry_point *entry,
				   const struct histb_vc1_bpd_layout *layout,
				   struct histb_vc1_parsed_slice *slice)
{
	struct gk_vc1_view_storage storage;
	struct histb_vc1_bpd_result bpd_result;
	struct histb_vc1_bpd_regs bpd_regs;
	dma_addr_t payload_dma = ctx->bitstream.dma + unit->payload_offset;
	const u8 *payload = ctx->bitstream.cpu + unit->payload_offset;
	u32 available_bits;
	int ret;

	if (upper_32_bits(payload_dma))
		return -ERANGE;
	ret = gk_vc1_open_view(payload, unit->payload_size, &storage);
	if (ret)
		return ret;
	ret = histb_vc1_parse_progressive_b_slice_view(
		&storage.view, lower_32_bits(payload_dma), seq, entry,
		layout, slice);
	if (ret == HISTB_VC1_NEEDS_BPD) {
		bpd_regs = slice->picture.bpd_regs;
		ret = gk_vc1_stage_bpd(ctx, vc, &storage.view,
				       slice->picture.bpd_start_u_bits,
				       &bpd_regs, &available_bits);
		if (ret)
			goto out;
		ret = gk_vc1_run_bpd(ctx, vc, &bpd_regs, available_bits,
				     &bpd_result);
		if (ret)
			goto out;
		ret = gk_vc1_result_to_errno(
			histb_vc1_resume_progressive_b_slice_view(
				&storage.view, entry, &bpd_result, slice));
	} else {
		ret = gk_vc1_result_to_errno(ret);
	}
out:
	gk_vc1_close_view(&storage);
	return ret;
}

static int gk_vc1_parse_field_picture_unit(struct gk_vdec_ctx *ctx,
					   struct gk_vdec_vc1 *vc,
					   const struct histb_vc1_unit *unit,
					   const struct histb_vc1_sequence *seq,
					   const struct histb_vc1_entry_point *entry,
					   const struct histb_vc1_bpd_layout *layout,
					   bool second,
					   struct histb_vc1_field_transaction *txn)
{
	struct gk_vc1_view_storage storage;
	struct histb_vc1_bpd_result bpd_result;
	struct histb_vc1_bpd_regs bpd_regs;
	struct histb_vc1_parsed_picture *picture;
	dma_addr_t payload_dma = ctx->bitstream.dma + unit->payload_offset;
	const u8 *payload = ctx->bitstream.cpu + unit->payload_offset;
	u32 available_bits;
	u8 expected_state;
	int pret, ret;

	if (upper_32_bits(payload_dma))
		return -ERANGE;
	ret = gk_vc1_open_view(payload, unit->payload_size, &storage);
	if (ret)
		return ret;
	pret = second ?
		histb_vc1_parse_second_field_picture_view(
			&storage.view, 0, lower_32_bits(payload_dma), seq,
			entry, layout, txn) :
		histb_vc1_parse_first_field_picture_view(
			&storage.view, 0, lower_32_bits(payload_dma), seq,
			entry, layout, txn);
	if (pret == HISTB_VC1_NEEDS_BPD) {
		picture = &txn->field[second];
		bpd_regs = picture->bpd_regs;
		ret = gk_vc1_stage_bpd(ctx, vc, &storage.view,
				       picture->bpd_start_u_bits, &bpd_regs,
				       &available_bits);
		if (ret)
			goto out;
		ret = gk_vc1_run_bpd(ctx, vc, &bpd_regs, available_bits,
				     &bpd_result);
		if (ret)
			goto out;
		pret = histb_vc1_resume_field_picture_view(
			&storage.view, entry, &bpd_result, txn);
	}
	ret = gk_vc1_result_to_errno(pret);
	if (ret)
		goto out;
	expected_state = second ? HISTB_VC1_FIELD_TXN_COMPLETE :
		HISTB_VC1_FIELD_TXN_FIRST_COMPLETE;
	if (txn->state != expected_state)
		ret = -EINVAL;
out:
	gk_vc1_close_view(&storage);
	return ret;
}

static int gk_vc1_parse_field_slice_unit(struct gk_vdec_ctx *ctx,
					 const struct histb_vc1_unit *unit,
					 const struct histb_vc1_entry_point *entry,
					 const struct histb_vc1_field_transaction *txn,
					 u8 field_index,
					 struct histb_vc1_parsed_slice *slice)
{
	struct gk_vc1_view_storage storage;
	const u8 *payload = ctx->bitstream.cpu + unit->payload_offset;
	int pret, ret;

	ret = gk_vc1_open_view(payload, unit->payload_size, &storage);
	if (ret)
		return ret;
	pret = histb_vc1_parse_field_slice_view(&storage.view, entry, txn,
						field_index, slice);
	ret = gk_vc1_result_to_errno(pret);
	gk_vc1_close_view(&storage);
	return ret;
}

static int gk_vc1_stage_slices(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
			       u32 au_bytes, struct histb_vc1_slice_part *parts,
			       u32 count)
{
	u32 bitstream_dma;
	size_t required = 0, write_offset = 0;
	unsigned int i;
	int ret;

	if (!parts || !count || count > HISTB_VC1_MAX_SLICES ||
	    upper_32_bits(ctx->bitstream.dma))
		return -EINVAL;
	bitstream_dma = lower_32_bits(ctx->bitstream.dma);
	for (i = 0; i < count; i++) {
		u32 payload_size;

		if (parts[i].payload_dma < bitstream_dma ||
		    (parts[i].payload_raw_bits & 7))
			return -ERANGE;
		payload_size = parts[i].payload_raw_bits >> 3;
		if (!payload_size ||
		    check_add_overflow(required, ALIGN(payload_size, 16U),
				       &required))
			return -EOVERFLOW;
	}
	ret = gk_vc1_ensure_stage(ctx, vc, required);
	if (ret)
		return ret;
	memset(vc->stage.cpu, 0, vc->stage.size);

	for (i = 0; i < count; i++) {
		struct gk_vc1_view_storage storage;
		u32 payload_offset = parts[i].payload_dma - bitstream_dma;
		u32 payload_size = parts[i].payload_raw_bits >> 3;

		if (payload_offset > au_bytes ||
		    payload_size > au_bytes - payload_offset)
			return -ERANGE;
		ret = gk_vc1_open_view(ctx->bitstream.cpu + payload_offset,
				       payload_size, &storage);
		if (ret)
			return ret;
		if (parts[i].data_u_bit >= storage.view.unescaped_size * 8U ||
		    write_offset > vc->stage.size - storage.view.unescaped_size ||
		    upper_32_bits(vc->stage.dma + write_offset)) {
			gk_vc1_close_view(&storage);
			return -EINVAL;
		}
		memcpy(vc->stage.cpu + write_offset, storage.view.unescaped,
		       storage.view.unescaped_size);
		parts[i].payload_dma = lower_32_bits(vc->stage.dma + write_offset);
		parts[i].payload_raw_bits = storage.view.unescaped_size * 8U;
		parts[i].data_raw_bit = parts[i].data_u_bit;
		write_offset += ALIGN(storage.view.unescaped_size, 16U);
		gk_vc1_close_view(&storage);
	}
	return 0;
}

static int gk_vc1_apply_field_intensity(
		const struct histb_vc1_parsed_picture *picture,
		bool second_field, bool have_latest,
		struct histb_vc1_intensity_map *latest_map,
		struct histb_vc1_intensity_map *current_map)
{
	bool active[HISTB_VC1_INTENSITY_PARITIES] = { };
	u8 scale[HISTB_VC1_INTENSITY_PARITIES] = { 32, 32 };
	u8 shift[HISTB_VC1_INTENSITY_PARITIES] = { };
	unsigned int parity;
	int ret;

	if (!picture || !latest_map || !current_map ||
	    picture->current_parity >= HISTB_VC1_INTENSITY_PARITIES)
		return -EINVAL;
	if (picture->ptype != HISTB_VC1_PICTURE_P ||
	    picture->mv_mode != HISTB_VC1_MV_INTENSITY_COMP)
		return 0;
	switch (picture->intcomp_field) {
	case HISTB_VC1_INTENSITY_BOTH_FIELDS:
		active[0] = true;
		active[1] = true;
		scale[0] = picture->lum_scale;
		shift[0] = picture->lum_shift;
		scale[1] = picture->lum_scale2;
		shift[1] = picture->lum_shift2;
		break;
	case HISTB_VC1_INTENSITY_TOP_FIELD:
		active[0] = true;
		scale[0] = picture->lum_scale;
		shift[0] = picture->lum_shift;
		break;
	case HISTB_VC1_INTENSITY_BOTTOM_FIELD:
		active[1] = true;
		scale[1] = picture->lum_scale;
		shift[1] = picture->lum_shift;
		break;
	default:
		return -EINVAL;
	}
	for (parity = 0; parity < HISTB_VC1_INTENSITY_PARITIES; parity++) {
		struct histb_vc1_intensity_map *target;

		if (!active[parity])
			continue;
		target = !second_field ||
			(have_latest && parity == picture->current_parity) ?
			latest_map : current_map;
		ret = histb_vc1_intensity_compose_parity(
			target, parity, scale[parity], shift[parity], target);
		if (ret)
			return gk_vc1_result_to_errno(ret);
	}
	return 0;
}

static int gk_vc1_prepare_intensity(struct gk_vdec_vc1 *vc,
				    const struct histb_vc1_parsed_picture *pic)
{
	const struct gk_vc1_slot *earlier = vc->ref[0] >= 0 ?
		&vc->slot[vc->ref[0]] : NULL;
	const struct gk_vc1_slot *latest = vc->ref[1] >= 0 ?
		&vc->slot[vc->ref[1]] : NULL;
	struct histb_vc1_intensity_work *work = vc->intensity.cpu;
	const struct histb_vc1_intensity_map *transformed = NULL;
	u8 halfpel = 0;
	int ret;

	ret = histb_vc1_picture_halfpel(pic, latest ? latest->halfpel : 0,
					&halfpel);
	if (ret)
		return gk_vc1_result_to_errno(ret);

	if (pic->fcm == HISTB_VC1_FIELD_INTERLACED) {
		struct histb_vc1_intensity_map *latest_map = &work->ref[0];
		struct histb_vc1_intensity_map *current_map = &work->ref[2];
		unsigned int i;

		for (i = 0; i < HISTB_VC1_INTENSITY_REFS; i++)
			histb_vc1_intensity_init(&work->ref[i]);
		if (latest)
			*latest_map = latest->intensity;
		if (pic->is_second_field) {
			ret = gk_vc1_apply_field_intensity(
				&vc->field_txn.field[0], false, latest != NULL,
				latest_map, current_map);
			if (ret)
				return ret;
		}
		ret = gk_vc1_apply_field_intensity(
			pic, pic->is_second_field, latest != NULL,
			latest_map, current_map);
		if (ret)
			return ret;
		vc->pending_earlier_intensity = *latest_map;
		if (pic->ptype == HISTB_VC1_PICTURE_P) {
			work->ref[0] = latest ? *latest_map : *current_map;
		} else if (pic->ptype == HISTB_VC1_PICTURE_B) {
			if (!earlier || !latest)
				return -EINVAL;
			work->ref[0] = earlier->intensity;
			work->ref[1] = *latest_map;
		}
		vc->pending_halfpel = halfpel;
		return 0;
	}

	if (pic->ptype == HISTB_VC1_PICTURE_I) {
		if (latest)
			vc->pending_earlier_intensity = latest->intensity;
		else
			histb_vc1_intensity_init(&vc->pending_earlier_intensity);
	} else if (pic->ptype == HISTB_VC1_PICTURE_P) {
		if (!latest)
			return -EINVAL;
		vc->pending_earlier_intensity = latest->intensity;
		if (pic->mv_mode == HISTB_VC1_MV_INTENSITY_COMP) {
			ret = histb_vc1_intensity_compose(
				&latest->intensity, pic->lum_scale,
				pic->lum_shift, &vc->pending_earlier_intensity);
			if (ret)
				return gk_vc1_result_to_errno(ret);
		}
		transformed = &vc->pending_earlier_intensity;
	}

	ret = histb_vc1_pack_intensity_work(
		pic->ptype,
		earlier ? &earlier->intensity : NULL,
		latest ? &latest->intensity : NULL,
		transformed, work);
	if (ret)
		return gk_vc1_result_to_errno(ret);
	vc->pending_halfpel = halfpel;
	return 0;
}

static int gk_vc1_write_down(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
			     const struct histb_vc1_parsed_picture *syntax,
			     struct gk_vc1_slot *cur, u32 slice_count,
			     u32 stream_base)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	const struct gk_vc1_slot *earlier = vc->ref[0] >= 0 ?
		&vc->slot[vc->ref[0]] : NULL;
	const struct gk_vc1_slot *latest = vc->ref[1] >= 0 ?
		&vc->slot[vc->ref[1]] : NULL;
	struct histb_vc1_picture picture = { };
	struct histb_vc1_pic_msg message;
	void *down = ctx->down_msg.cpu;
	__le32 *pic_words = down + GK_VDEC_DOWN_PIC_OFF;
	dma_addr_t down_dma = ctx->down_msg.dma;
	dma_addr_t recon = cur->fb.recon.dma;
	dma_addr_t cur_pmv = cur->fb.pmv.dma;
	dma_addr_t fwd_dma, bwd_dma;
	u16 coded_w = vc->annex_l ? syntax->coded_width : vc->entry.coded_width;
	u16 coded_h = vc->annex_l ? syntax->coded_height : vc->entry.coded_height;
	u16 mb_w = DIV_ROUND_UP(coded_w, 16U);
	u16 mb_h = DIV_ROUND_UP(coded_h, 16U);
	u32 pitch = cur->fb.pitch;
	u32 y_bytes = cur->fb.y_bytes;
	u32 total_mbs;
	unsigned int i;
	int ret;

	if (syntax->fcm == HISTB_VC1_FIELD_INTERLACED)
		mb_h = DIV_ROUND_UP(mb_h, 2U);
	total_mbs = (u32)mb_w * mb_h;

	picture.ptype = syntax->ptype;
	picture.profile = vc->annex_l ? vc->smp.profile :
		HISTB_VC1_PROFILE_ADVANCED;
	picture.fcm = syntax->fcm;
	picture.loopfilter = vc->entry.loopfilter;
	picture.is_second_field = syntax->is_second_field;
	picture.current_parity = syntax->current_parity;
	picture.num_ref = syntax->num_ref;
	picture.rounding_control = syntax->rounding_control;
	picture.fast_uv_mc = vc->entry.fast_uv_mc;
	picture.overlap = vc->entry.overlap;
	picture.condover = syntax->condover;
	picture.pquant = syntax->pquant;
	picture.pqindex = syntax->pqindex;
	picture.altpquant = syntax->altpquant;
	picture.halfqp = syntax->halfqp;
	picture.b_uniform = syntax->pquantizer;
	picture.use_alt_qp = syntax->use_alt_qp;
	picture.dquant = vc->entry.dquant;
	picture.dqprofile = syntax->dqprofile;
	picture.dqbi_level = syntax->dqbi_level;
	picture.dquant_frame = syntax->dquant_frame;
	picture.quant_mode = syntax->quant_mode;
	picture.mv_mode = syntax->mv_mode;
	picture.mv_mode2 = syntax->mv_mode2;
	picture.current_halfpel = vc->pending_halfpel;
	if (syntax->ptype == HISTB_VC1_PICTURE_P)
		picture.colocated_halfpel = vc->pending_halfpel;
	else if (syntax->ptype == HISTB_VC1_PICTURE_B && latest)
		picture.colocated_halfpel = latest->halfpel;
	picture.mv_range = syntax->mv_range;
	picture.ref_dist = syntax->ref_dist;
	if (syntax->fcm == HISTB_VC1_FIELD_INTERLACED &&
	    syntax->ptype == HISTB_VC1_PICTURE_B && latest) {
		u32 total_ref_dist = latest->ref_dist;
		u32 forward_ref_dist = ((u32)syntax->bfraction * total_ref_dist) >> 8;

		picture.ref_dist = total_ref_dist;
		picture.forward_ref_dist = forward_ref_dist;
		picture.backward_ref_dist = total_ref_dist > forward_ref_dist ?
			total_ref_dist - forward_ref_dist - 1 : 0;
	}
	picture.dmv_range = syntax->dmv_range;
	picture.ref_field = syntax->ref_field;
	picture.trans_dc_table = syntax->trans_dc_table;
	picture.variable_transform = vc->entry.variable_transform;
	picture.ttmbf = syntax->ttmbf;
	picture.trans_ac_frame = syntax->trans_ac_frame;
	picture.trans_ac_frame2 = syntax->trans_ac_frame2;
	picture.ttfrm = syntax->ttfrm;
	picture.forward_mb_raw = syntax->forward_mb_raw;
	picture.direct_mb_raw = syntax->direct_mb_raw;
	picture.mvtype_mb_raw = syntax->mvtype_mb_raw;
	picture.fieldtx_raw = syntax->fieldtx_raw;
	picture.skip_mb_raw = syntax->skip_mb_raw;
	picture.acpred_raw = syntax->acpred_raw;
	picture.overflags_raw = syntax->overflags_raw;
	picture.mv_table = syntax->mv_table;
	picture.cbp_table = syntax->cbp_table;
	picture.mb_mode_table = syntax->mb_mode_table;
	picture.two_mv_bp_table = syntax->two_mv_bp_table;
	picture.four_mv_bp_table = syntax->four_mv_bp_table;
	picture.four_mv_switch = syntax->four_mv_switch;
	picture.b_fraction = syntax->bfraction_index;
	picture.scale_factor = syntax->bfraction;
	picture.range_map_y_flag = vc->entry.range_map_y_flag;
	picture.range_map_y = vc->entry.range_map_y;
	picture.range_map_uv_flag = vc->entry.range_map_uv_flag;
	picture.range_map_uv = vc->entry.range_map_uv;
	if (vc->annex_l) {
		picture.range_reduction = syntax->range_reduction;
		if (syntax->ptype == HISTB_VC1_PICTURE_P && latest)
			picture.range_reduction0 = latest->range_reduction;
		else if (syntax->ptype == HISTB_VC1_PICTURE_B && earlier && latest) {
			picture.range_reduction0 = earlier->range_reduction;
			picture.range_reduction1 = latest->range_reduction;
		}
		picture.postproc = 0;
		picture.codec_version = 5;
	} else {
		picture.postproc = 1;
		picture.codec_version = 6;
	}
	picture.picture_structure = syntax->fcm;
	picture.mb_width = mb_w;
	picture.mb_height = mb_h;
	picture.display_width = vc->annex_l ? vc->smp.coded_width :
		min_t(u16, vc->sequence.display_width ?: coded_w, coded_w);
	picture.display_height = vc->annex_l ? vc->smp.coded_height :
		min_t(u16, vc->sequence.display_height ?: coded_h, coded_h);
	picture.total_slices = slice_count;
	picture.bpd_mb_width = mb_w;
	picture.current_picture_addr = lower_32_bits(recon);
	picture.current_colmb_addr = lower_32_bits(cur_pmv);

	if (syntax->ptype == HISTB_VC1_PICTURE_P) {
		fwd_dma = latest ? latest->fb.recon.dma : recon;
		bwd_dma = recon;
		picture.forward_ref_addr = lower_32_bits(fwd_dma);
		picture.backward_ref_addr = lower_32_bits(bwd_dma);
		picture.backward_colmb_addr = lower_32_bits(cur_pmv);
		picture.forward_fcm = latest ? latest->fcm : syntax->fcm;
		picture.backward_fcm = syntax->fcm;
	} else if (syntax->ptype == HISTB_VC1_PICTURE_B) {
		if (!earlier || !latest)
			return -EINVAL;
		fwd_dma = earlier->fb.recon.dma;
		bwd_dma = latest->fb.recon.dma;
		picture.forward_ref_addr = lower_32_bits(fwd_dma);
		picture.backward_ref_addr = lower_32_bits(bwd_dma);
		picture.backward_colmb_addr = lower_32_bits(latest->fb.pmv.dma);
		picture.forward_fcm = earlier->fcm;
		picture.backward_fcm = latest->fcm;
	} else {
		fwd_dma = recon;
		bwd_dma = recon;
		picture.forward_ref_addr = lower_32_bits(recon);
		picture.backward_ref_addr = lower_32_bits(recon);
		picture.backward_colmb_addr = lower_32_bits(cur_pmv);
		picture.forward_fcm = syntax->fcm;
		picture.backward_fcm = syntax->fcm;
	}
	/* Pass non-zero scratch addresses to satisfy histb_vc1_build_pic_msg
	 * validation; GK6323 places top banks in PUB and clears D21..D25.
	 */
	picture.sed_top_addr = lower_32_bits(vdec->ext_mem.dma +
					     GK_VDEC_EXT_SCRATCH_OFF +
					     GK_VDEC_EXT_BASE_SED_OFF);
	picture.pmv_top_addr = lower_32_bits(vdec->ext_mem.dma +
					     GK_VDEC_EXT_SCRATCH_OFF +
					     GK_VDEC_EXT_BASE_PMV_OFF);
	picture.itrans_top_addr = lower_32_bits(vdec->ext_mem.dma +
						GK_VDEC_EXT_SCRATCH_OFF +
						GK_VDEC_EXT_BASE_RCN_OFF);
	picture.dblk_top_addr = lower_32_bits(vdec->ext_mem.dma +
					      GK_VDEC_EXT_SCRATCH_OFF +
					      GK_VDEC_EXT_BASE_DBLK_OFF);
	picture.intensity_table_addr = lower_32_bits(vc->intensity.dma);
	picture.bpd_stride = ((mb_w + 127U) >> 7) << 4;
	for (i = 0; i < HISTB_VC1_BPD_PLANES; i++)
		picture.bitplane_addr[i] = lower_32_bits(vc->bpd.dma) +
			i * GK_VC1_BPD_PLANE_STRIDE;
	picture.slice_info_addr = lower_32_bits(down_dma +
						GK_VDEC_DOWN_SLICE_OFF);

	ret = histb_vc1_build_pic_msg(&picture, &message);
	if (ret)
		return gk_vc1_result_to_errno(ret);
	histb_vc1_encode_v5r6_pic_msg(&message);
	/* Factory hal_vc1_write_pic_msg leaves D21..D25 zero (top banks in PUB). */
	for (i = 21; i <= 25; i++)
		message.d[i] = 0;

	/* Zero PUB/CORE/PIC/REPORT (slice list at DOWN_SLICE_OFF already staged). */
	memset(down, 0, GK_VDEC_DOWN_SLICE_OFF);
	memset(down + GK_VDEC_DOWN_REPORT_OFF, 0,
	       GK_VDEC_MAX_UP_REPORTS * 4U * sizeof(__le32));

	/* PUB message */
	gk_vdec_down_put(down, 0x08, 0x41000000U | ((total_mbs - 1U) & 0xfffffU));
	gk_vdec_down_put(down, 0x0c, 0x0001c001U);
	gk_vdec_down_put(down, 0x10,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_PIC_OFF) >> 4);
	gk_vdec_down_put(down, 0x18, stream_base >> 4);
	gk_vdec_down_put(down, 0x20,
			 (gk_vdec_uv_order_override >= 0) ?
			 (u32)gk_vdec_uv_order_override : 1U);
	gk_vdec_down_put(down, 0x24, lower_32_bits(recon) >> 4);
	gk_vdec_down_put(down, 0x28, pitch);
	gk_vdec_down_put(down, 0x30, y_bytes);
	gk_vdec_down_put(down, 0x50,
			 lower_32_bits(recon + y_bytes * 3U / 2U) >> 4);
	gk_vdec_down_put(down, 0x54, picture.sed_top_addr >> 4);
	gk_vdec_down_put(down, 0x58, picture.pmv_top_addr >> 4);
	gk_vdec_down_put(down, 0x5c, lower_32_bits(cur_pmv) >> 4);
	gk_vdec_down_put(down, 0x60, picture.itrans_top_addr >> 4);
	gk_vdec_down_put(down, 0x78, picture.dblk_top_addr >> 4);
	gk_vdec_down_put(down, 0x7c, (mb_w - 1U) | ((u32)(mb_h - 1U) << 16));
	gk_vdec_down_put(down, 0x80, 0);

	/* CORE (hal_vc1_write_msg) */
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x70,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x80,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_REPORT_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x90, 1U);

	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x500,
			 lower_32_bits(fwd_dma) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x540,
			 lower_32_bits(fwd_dma + y_bytes * 3U / 2U) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x504,
			 lower_32_bits(bwd_dma) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x544,
			 lower_32_bits(bwd_dma + y_bytes * 3U / 2U) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x508,
			 lower_32_bits(recon) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x548,
			 lower_32_bits(recon + y_bytes * 3U / 2U) >> 4);

	for (i = 0; i < 3; i++) {
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5cc + i * 4,
				 (u32)coded_w | ((u32)coded_h << 16));
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5d8 + i * 4,
				 y_bytes);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5e4 + i * 4,
				 y_bytes);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5fc + i * 4,
				 pitch);
	}
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x614,
			 lower_32_bits(recon + y_bytes * 3U / 2U) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x618, y_bytes);

	for (i = 0; i < ARRAY_SIZE(message.d); i++)
		pic_words[i] = cpu_to_le32(message.d[i]);

	return 0;
}

static int gk_vc1_check_report(struct gk_vdec_ctx *ctx,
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

static void gk_vc1_emit_one(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *dst;
	struct gk_vc1_slot *s;
	s8 slot_idx;

	if (!vc->out_count || !gk_vc1_capture_ready(ctx, vc))
		return;
	dst = v4l2_m2m_dst_buf_remove(m2m);
	if (!dst)
		return;
	slot_idx = vc->out_queue[vc->out_head];
	vc->out_head = (vc->out_head + 1U) % GK_VC1_DISPLAY_QUEUE;
	vc->out_count--;
	s = &vc->slot[slot_idx];

	gk_vdec_present_frame(ctx, &s->fb, dst);
	if (!vc->annex_l &&
	    (s->range_entry.range_map_y_flag || s->range_entry.range_map_uv_flag)) {
		u8 *base = vb2_plane_vaddr(&dst->vb2_buf, 0);

		if (base)
			histb_vc1_range_map_nv12(base, ctx->dst_fmt.bytesperline,
						 s->display_width,
						 s->display_height,
						 &s->range_entry);
	}
	dst->vb2_buf.timestamp = s->ts;
	dst->sequence = ctx->dst_seq++;
	dst->field = V4L2_FIELD_NONE;
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME | V4L2_BUF_FLAG_LAST);
	if (s->ptype == HISTB_VC1_PICTURE_I)
		dst->flags |= V4L2_BUF_FLAG_KEYFRAME;
	else if (s->ptype == HISTB_VC1_PICTURE_B)
		dst->flags |= V4L2_BUF_FLAG_BFRAME;
	else
		dst->flags |= V4L2_BUF_FLAG_PFRAME;

	if (vc->eos_pending_last && vc->out_count == 0) {
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_mark_stopped(m2m);
		v4l2_event_queue_fh(&ctx->fh, &gk_vdec_eos_event);
		vc->eos_pending_last = false;
		vc->drain = false;
		vc->eos = false;
	}
	v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
}

static void gk_vc1_commit_frame(struct gk_vdec_vc1 *vc,
				const struct histb_vc1_parsed_picture *pic,
				s8 slot_idx, u64 ts)
{
	struct gk_vc1_slot *cur = &vc->slot[slot_idx];
	struct histb_vc1_display_plan plan;
	bool is_anchor = pic->ptype != HISTB_VC1_PICTURE_B &&
			 pic->ptype != HISTB_VC1_PICTURE_BI_HW;
	bool first_anchor = vc->ref[1] < 0;

	cur->ts = ts;
	cur->ptype = pic->ptype;
	cur->fcm = pic->fcm;
	cur->halfpel = vc->pending_halfpel;
	cur->range_reduction = pic->range_reduction;
	cur->res_pic = pic->res_pic;
	cur->ref_dist = pic->ref_dist;
	cur->range_entry = vc->entry;
	cur->valid = true;

	if (is_anchor) {
		if (vc->ref[1] >= 0) {
			vc->ref[0] = vc->ref[1];
			vc->slot[vc->ref[0]].intensity =
				vc->pending_earlier_intensity;
		}
		vc->ref[1] = slot_idx;
		histb_vc1_intensity_init(&cur->intensity);
		vc->need_intra = false;
		if (vc->annex_l) {
			vc->smp_rounding = pic->rounding_control;
			vc->smp_res_pic = pic->res_pic;
		}
	}

	if (!histb_vc1_plan_display(&vc->disp_state, pic->ptype, first_anchor,
				    0, &plan)) {
		if (plan.current_before_pending) {
			if (plan.release_current)
				gk_vc1_queue_display(vc, slot_idx);
			if (plan.release_pending && vc->pending_disp >= 0) {
				gk_vc1_queue_display(vc, vc->pending_disp);
				vc->pending_disp = -1;
			}
		} else {
			if (plan.release_pending && vc->pending_disp >= 0) {
				gk_vc1_queue_display(vc, vc->pending_disp);
				vc->pending_disp = -1;
			}
			if (plan.release_current)
				gk_vc1_queue_display(vc, slot_idx);
		}
		if (plan.hold_current)
			vc->pending_disp = slot_idx;
	} else {
		gk_vc1_queue_display(vc, slot_idx);
	}
}

static void gk_vc1_set_smp_headers(struct gk_vdec_vc1 *vc,
				   const struct histb_vc1_smp_sequence *smp)
{
	memset(&vc->sequence, 0, sizeof(vc->sequence));
	vc->sequence.max_coded_width = smp->coded_width;
	vc->sequence.max_coded_height = smp->coded_height;
	vc->sequence.display_width = smp->coded_width;
	vc->sequence.display_height = smp->coded_height;

	memset(&vc->entry, 0, sizeof(vc->entry));
	vc->entry.loopfilter = smp->loopfilter;
	vc->entry.fast_uv_mc = smp->fast_uv_mc;
	vc->entry.extended_mv = smp->extended_mv;
	vc->entry.dquant = smp->dquant;
	vc->entry.variable_transform = smp->variable_transform;
	vc->entry.overlap = smp->overlap;
	vc->entry.quantizer_mode = smp->quantizer_mode;
	vc->entry.coded_width = smp->coded_width;
	vc->entry.coded_height = smp->coded_height;
	vc->sequence_valid = true;
	vc->entry_valid = true;
}

static int gk_vc1_copy_source(struct gk_vdec_ctx *ctx,
			      struct vb2_v4l2_buffer *src, u32 *size)
{
	u32 payload = vb2_get_plane_payload(&src->vb2_buf, 0);
	u32 offset = src->vb2_buf.planes[0].data_offset;
	const u8 *data;
	int ret;

	if (offset > payload || payload - offset > GK_VC1_MAX_BYTES)
		return -EINVAL;
	*size = payload - offset;
	if (!*size)
		return 0;
	data = vb2_plane_vaddr(&src->vb2_buf, 0);
	if (!data)
		return -EFAULT;
	ret = gk_vdec_ensure_bitstream(ctx, *size + GK_VDEC_STREAM_GUARD, 0);
	if (ret)
		return ret;
	memcpy(ctx->bitstream.cpu, data + offset, *size);
	memset(ctx->bitstream.cpu + *size, 0, GK_VDEC_STREAM_GUARD);
	gk_vdec_dma_sync_for_device(ctx->vdec, &ctx->bitstream);
	return 0;
}

static int gk_vc1_decode_smp_au(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
				u32 payload, u64 ts)
{
	struct histb_vc1_bpd_layout layout = { };
	struct histb_vc1_bpd_result bpd_result;
	struct histb_vc1_parsed_picture picture;
	struct histb_vc1_slice_part part = { };
	struct histb_vc1_slice slice;
	struct histb_vc1_slice_msg *slice_msgs;
	struct gk_vdec_hw_result hw_res;
	struct gk_vc1_slot *cur;
	dma_addr_t slice_dma;
	u16 mb_w, mb_h;
	u32 stream_base;
	bool bpd_completed = false;
	bool allow_tail_guard = false;
	unsigned int i, row;
	int slot_idx, pret, ret;

	if (!vc->smp_valid) {
		struct histb_vc1_smp_sequence smp;

		if (payload != 4)
			return -EINVAL;
		pret = histb_vc1_parse_smp_sequence(
			ctx->bitstream.cpu, payload,
			ctx->src_fmt.width, ctx->src_fmt.height, &smp);
		ret = gk_vc1_result_to_errno(pret);
		if (ret)
			return ret;
		vc->smp = smp;
		vc->smp_valid = true;
		vc->smp_res_pic = 0;
		vc->smp_rounding = 0;
		gk_vc1_set_smp_headers(vc, &smp);
		gk_vc1_set_geometry(ctx, vc, smp.coded_width, smp.coded_height,
				    smp.coded_width, smp.coded_height);
		return 0;
	}

	for (i = 0; i < HISTB_VC1_BPD_PLANES; i++)
		layout.plane_addr[i] = lower_32_bits(vc->bpd.dma) +
			i * GK_VC1_BPD_PLANE_STRIDE;

	pret = histb_vc1_parse_smp_picture(
		ctx->bitstream.cpu, payload, lower_32_bits(ctx->bitstream.dma),
		&vc->smp, vc->smp_rounding, vc->smp_res_pic, &layout, &picture);
	if (pret == HISTB_VC1_NEEDS_BPD) {
		ret = gk_vc1_run_bpd(ctx, vc, &picture.bpd_regs,
				     picture.available_raw_bits, &bpd_result);
		if (ret)
			return ret;
		pret = histb_vc1_resume_smp_picture(
			ctx->bitstream.cpu, payload, &vc->smp, &bpd_result,
			&picture);
		if (pret == HISTB_VC1_OK)
			bpd_completed = true;
	}
	ret = gk_vc1_result_to_errno(pret);
	if (ret)
		return ret;
	if (!picture.complete)
		return -EOPNOTSUPP;
	if (vc->need_intra && picture.ptype != HISTB_VC1_PICTURE_I)
		return -EINVAL;
	if (picture.ptype == HISTB_VC1_PICTURE_P && vc->ref[1] < 0)
		return -EINVAL;
	if (picture.ptype == HISTB_VC1_PICTURE_B &&
	    (vc->ref[0] < 0 || vc->ref[1] < 0))
		return -EINVAL;

	slot_idx = gk_vc1_alloc_slot(vc);
	if (slot_idx < 0)
		return slot_idx;
	cur = &vc->slot[slot_idx];
	ret = gk_vc1_ensure_slot(ctx, cur, vc->smp.coded_width,
				 vc->smp.coded_height, vc->smp.coded_width,
				 vc->smp.coded_height);
	if (ret)
		return ret;

	if (picture.skipped) {
		if (vc->ref[1] < 0)
			return -EINVAL;
		memcpy(cur->fb.recon.cpu, vc->slot[vc->ref[1]].fb.recon.cpu,
		       min(cur->fb.recon.size, vc->slot[vc->ref[1]].fb.recon.size));
		gk_vdec_dma_sync_for_device(ctx->vdec, &cur->fb.recon);
		vc->pending_earlier_intensity = vc->slot[vc->ref[1]].intensity;
		vc->pending_halfpel = vc->slot[vc->ref[1]].halfpel;
		gk_vc1_commit_frame(vc, &picture, (s8)slot_idx, ts);
		return 0;
	}

	mb_w = DIV_ROUND_UP(picture.coded_width, 16U);
	mb_h = DIV_ROUND_UP(picture.coded_height, 16U);
	part.row = 0;
	part.payload_dma = lower_32_bits(ctx->bitstream.dma);
	part.payload_raw_bits = payload * 8U;
	part.data_raw_bit = picture.header_raw_bits;
	part.data_u_bit = picture.header_u_bits;

	if (picture.ptype == HISTB_VC1_PICTURE_P && !picture.skip_mb_raw &&
	    picture.fcm == HISTB_VC1_PROGRESSIVE && bpd_completed &&
	    picture.bpd_mode[HISTB_VC1_BPD_SKIPMB] == GK_VC1_BPD_MODE_ROWSKIP &&
	    picture.bpd_start_raw_bits == picture.bpd_start_u_bits &&
	    bpd_result.eaten_bits == mb_h + 4U &&
	    picture.bpd_start_raw_bits + mb_h + 4U <= payload * 8U) {
		u32 bit = picture.bpd_start_raw_bits;

		allow_tail_guard = !!(((u8 *)ctx->bitstream.cpu)[bit >> 3] &
				      BIT(7 - (bit & 7)));
		for (row = 0; allow_tail_guard && row < mb_h; row++) {
			bit = picture.bpd_start_raw_bits + 4U + row;
			if (((u8 *)ctx->bitstream.cpu)[bit >> 3] &
			    BIT(7 - (bit & 7)))
				allow_tail_guard = false;
		}
	}
	if (allow_tail_guard && picture.header_raw_bits == payload * 8U &&
	    picture.header_u_bits == payload * 8U)
		part.payload_raw_bits++;

	pret = histb_vc1_finalize_slices(&part, 1, mb_w, mb_h, &slice, 1);
	if (pret)
		return gk_vc1_result_to_errno(pret);

	slice_dma = ctx->down_msg.dma + GK_VDEC_DOWN_SLICE_OFF;
	slice_msgs = ctx->down_msg.cpu + GK_VDEC_DOWN_SLICE_OFF;
	pret = histb_vc1_build_slice_messages(&slice, 1, mb_w, mb_h,
					      lower_32_bits(slice_dma),
					      slice_msgs, 1, &stream_base);
	if (pret)
		return gk_vc1_result_to_errno(pret);
	histb_vc1_encode_v5r6_slice_messages(slice_msgs, 1);

	ret = gk_vc1_prepare_intensity(vc, &picture);
	if (ret)
		return ret;
	ret = gk_vc1_write_down(ctx, vc, &picture, cur, 1, stream_base);
	if (ret)
		return ret;

	gk_vdec_dma_sync_for_device(ctx->vdec, &cur->fb.recon);
	ctx->job_inner_ram = false;
	ctx->job_total_units = (u32)mb_w * mb_h;
	ret = gk_vdec_hw_submit(ctx->vdec, ctx->down_msg.dma, false, &hw_res);
	if (!ret)
		ret = gk_vc1_check_report(ctx, &hw_res);
	if (ret)
		return ret;

	gk_vc1_commit_frame(vc, &picture, (s8)slot_idx, ts);
	return 0;
}

static int gk_vc1_decode_adv_au(struct gk_vdec_ctx *ctx, struct gk_vdec_vc1 *vc,
				u32 au_bytes, u64 ts)
{
	struct histb_vc1_bpd_layout layout = { };
	struct histb_vc1_slice_part *parts = NULL;
	struct histb_vc1_slice *slices = NULL;
	struct histb_vc1_unit unit;
	struct gk_vc1_view_storage storage;
	u32 cursor = 0;
	int slot_idx = -1;
	unsigned int i;
	int pret, ret = 0;

	for (i = 0; i < HISTB_VC1_BPD_PLANES; i++)
		layout.plane_addr[i] = lower_32_bits(vc->bpd.dma) +
			i * GK_VC1_BPD_PLANE_STRIDE;

	parts = kcalloc(HISTB_VC1_MAX_SLICES, sizeof(*parts), GFP_KERNEL);
	slices = kcalloc(HISTB_VC1_MAX_SLICES, sizeof(*slices), GFP_KERNEL);
	if (!parts || !slices) {
		ret = -ENOMEM;
		goto out;
	}

	while (cursor < au_bytes) {
		struct histb_vc1_parsed_picture picture;
		struct histb_vc1_slice_msg *slice_msgs;
		struct gk_vdec_hw_result hw_res;
		struct gk_vc1_slot *cur;
		bool field_picture = false;
		bool second_field = vc->field_txn.state ==
			HISTB_VC1_FIELD_TXN_FIRST_COMPLETE;
		bool field_current_ref;
		u8 field_index = 0;
		u32 part_count = 0, next_offset, stream_base;
		u16 mb_w, mb_h, disp_w, disp_h;
		dma_addr_t slice_dma;

		pret = histb_vc1_next_unit(ctx->bitstream.cpu, au_bytes,
					   &cursor, &unit);
		if (pret) {
			ret = gk_vc1_result_to_errno(pret);
			goto out;
		}

		switch (unit.type) {
		case HISTB_VC1_CODE_SEQUENCE:
			memset(&vc->entry, 0, sizeof(vc->entry));
			vc->entry_valid = false;
			ret = gk_vc1_open_view(
				ctx->bitstream.cpu + unit.payload_offset,
				unit.payload_size, &storage);
			if (ret)
				goto out;
			pret = histb_vc1_parse_sequence_view(&storage.view,
							     &vc->sequence);
			gk_vc1_close_view(&storage);
			if (pret) {
				ret = gk_vc1_result_to_errno(pret);
				goto out;
			}
			vc->sequence_valid = true;
			continue;

		case HISTB_VC1_CODE_ENTRY_POINT: {
			struct histb_vc1_entry_point parsed_entry;

			if (!vc->sequence_valid) {
				ret = -EINVAL;
				goto out;
			}
			ret = gk_vc1_open_view(
				ctx->bitstream.cpu + unit.payload_offset,
				unit.payload_size, &storage);
			if (ret)
				goto out;
			pret = histb_vc1_parse_entry_point_view(
				&storage.view, &vc->sequence, &parsed_entry);
			gk_vc1_close_view(&storage);
			if (pret) {
				ret = gk_vc1_result_to_errno(pret);
				goto out;
			}
			vc->entry = parsed_entry;
			vc->entry_valid = true;
			disp_w = min_t(u16,
				       vc->sequence.display_width ?: vc->entry.coded_width,
				       vc->entry.coded_width);
			disp_h = min_t(u16,
				       vc->sequence.display_height ?: vc->entry.coded_height,
				       vc->entry.coded_height);
			gk_vc1_set_geometry(ctx, vc, vc->entry.coded_width,
					    vc->entry.coded_height,
					    disp_w, disp_h);
			continue;
		}

		case HISTB_VC1_CODE_END_OF_SEQUENCE:
			ret = 0;
			goto out;

		case 0x1b ... 0x1f:
			continue;

		case HISTB_VC1_CODE_FRAME:
			if (!vc->entry_valid) {
				ret = -EINVAL;
				goto out;
			}
			if (vc->sequence.interlace) {
				histb_vc1_field_transaction_reset(&vc->field_txn);
				ret = gk_vc1_parse_field_picture_unit(
					ctx, vc, &unit, &vc->sequence,
					&vc->entry, &layout, false,
					&vc->field_txn);
				if (!ret) {
					field_picture = true;
					picture = vc->field_txn.field[0];
				} else if (ret != -EOPNOTSUPP) {
					goto out;
				}
			}
			if (!field_picture) {
				ret = gk_vc1_parse_picture_unit(
					ctx, vc, &unit, &vc->sequence,
					&vc->entry, &layout, &picture);
				if (ret)
					goto out;
			}
			break;

		case HISTB_VC1_CODE_FIELD:
			if (!vc->entry_valid || !second_field) {
				ret = -EINVAL;
				goto out;
			}
			field_index = 1;
			ret = gk_vc1_parse_field_picture_unit(
				ctx, vc, &unit, &vc->sequence, &vc->entry,
				&layout, true, &vc->field_txn);
			if (ret)
				goto out;
			field_picture = true;
			picture = vc->field_txn.field[1];
			break;

		default:
			ret = -EINVAL;
			goto out;
		}

		field_current_ref = field_picture && field_index &&
			vc->field_txn.first_ptype == HISTB_VC1_PICTURE_I;
		if (vc->need_intra && picture.ptype != HISTB_VC1_PICTURE_I &&
		    !field_current_ref) {
			ret = -EINVAL;
			goto out;
		}
		if (picture.ptype == HISTB_VC1_PICTURE_P &&
		    vc->ref[1] < 0 && !field_current_ref) {
			ret = -EINVAL;
			goto out;
		}
		if (picture.ptype == HISTB_VC1_PICTURE_B &&
		    (vc->ref[0] < 0 || vc->ref[1] < 0)) {
			ret = -EINVAL;
			goto out;
		}

		if (slot_idx < 0) {
			slot_idx = gk_vc1_alloc_slot(vc);
			if (slot_idx < 0) {
				ret = slot_idx;
				goto out;
			}
		}
		cur = &vc->slot[slot_idx];
		disp_w = min_t(u16,
			       vc->sequence.display_width ?: vc->entry.coded_width,
			       vc->entry.coded_width);
		disp_h = min_t(u16,
			       vc->sequence.display_height ?: vc->entry.coded_height,
			       vc->entry.coded_height);
		ret = gk_vc1_ensure_slot(ctx, cur, vc->entry.coded_width,
					 vc->entry.coded_height,
					 disp_w, disp_h);
		if (ret)
			goto out;

		next_offset = cursor;
		if (!picture.skipped) {
			parts[0].row = 0;
			parts[0].payload_dma = lower_32_bits(ctx->bitstream.dma) +
				unit.payload_offset;
			parts[0].payload_raw_bits = unit.payload_size * 8U;
			parts[0].data_raw_bit = picture.header_raw_bits;
			parts[0].data_u_bit = picture.header_u_bits;
			part_count = 1;
		}
		while (next_offset < au_bytes) {
			struct histb_vc1_parsed_slice parsed_slice;
			u32 scan = next_offset;

			pret = histb_vc1_next_unit(ctx->bitstream.cpu, au_bytes,
						   &scan, &unit);
			if (pret)
				break;
			if (unit.type != HISTB_VC1_CODE_SLICE) {
				if (unit.type == HISTB_VC1_CODE_END_OF_SEQUENCE)
					next_offset = au_bytes;
				break;
			}
			if (picture.skipped || part_count >= HISTB_VC1_MAX_SLICES) {
				ret = -EINVAL;
				goto out;
			}
			if (field_picture)
				ret = gk_vc1_parse_field_slice_unit(
					ctx, &unit, &vc->entry, &vc->field_txn,
					field_index, &parsed_slice);
			else
				ret = gk_vc1_parse_slice_unit(
					ctx, vc, &unit, &vc->sequence,
					&vc->entry, &layout, &parsed_slice);
			if (ret)
				goto out;
			parts[part_count].row = parsed_slice.address;
			parts[part_count].payload_dma =
				lower_32_bits(ctx->bitstream.dma) +
				unit.payload_offset;
			parts[part_count].payload_raw_bits =
				unit.payload_size * 8U;
			parts[part_count].data_raw_bit =
				parsed_slice.header_raw_bits;
			parts[part_count].data_u_bit =
				parsed_slice.header_u_bits;
			part_count++;
			next_offset = scan;
		}
		cursor = next_offset;

		mb_w = DIV_ROUND_UP(vc->entry.coded_width, 16U);
		mb_h = DIV_ROUND_UP(vc->entry.coded_height, 16U);
		if (field_picture)
			mb_h = DIV_ROUND_UP(mb_h, 2U);

		if (picture.skipped) {
			if (vc->ref[1] < 0) {
				ret = -EINVAL;
				goto out;
			}
			memcpy(cur->fb.recon.cpu,
			       vc->slot[vc->ref[1]].fb.recon.cpu,
			       min(cur->fb.recon.size,
				   vc->slot[vc->ref[1]].fb.recon.size));
			gk_vdec_dma_sync_for_device(ctx->vdec, &cur->fb.recon);
			vc->pending_earlier_intensity =
				vc->slot[vc->ref[1]].intensity;
			vc->pending_halfpel = vc->slot[vc->ref[1]].halfpel;
		} else {
			ret = gk_vc1_stage_slices(ctx, vc, au_bytes, parts,
						  part_count);
			if (ret)
				goto out;
			pret = histb_vc1_finalize_slices(parts, part_count,
							 mb_w, mb_h, slices,
							 HISTB_VC1_MAX_SLICES);
			if (pret) {
				ret = gk_vc1_result_to_errno(pret);
				goto out;
			}
			slice_dma = ctx->down_msg.dma + GK_VDEC_DOWN_SLICE_OFF;
			slice_msgs = ctx->down_msg.cpu + GK_VDEC_DOWN_SLICE_OFF;
			pret = histb_vc1_build_slice_messages(
				slices, part_count, mb_w, mb_h,
				lower_32_bits(slice_dma), slice_msgs,
				HISTB_VC1_MAX_SLICES, &stream_base);
			if (pret) {
				ret = gk_vc1_result_to_errno(pret);
				goto out;
			}
			histb_vc1_encode_v5r6_slice_messages(slice_msgs,
							     part_count);

			ret = gk_vc1_prepare_intensity(vc, &picture);
			if (ret)
				goto out;
			ret = gk_vc1_write_down(ctx, vc, &picture, cur,
						part_count, stream_base);
			if (ret)
				goto out;

			gk_vdec_dma_sync_for_device(ctx->vdec, &cur->fb.recon);
			ctx->job_inner_ram = false;
			ctx->job_total_units = (u32)mb_w * mb_h;
			ret = gk_vdec_hw_submit(ctx->vdec, ctx->down_msg.dma,
						false, &hw_res);
			if (!ret)
				ret = gk_vc1_check_report(ctx, &hw_res);
			if (ret)
				goto out;
		}

		if (field_picture && !field_index) {
			/* Wait for second field into the same slot. */
			continue;
		}
		if (field_picture)
			histb_vc1_field_transaction_reset(&vc->field_txn);
		gk_vc1_commit_frame(vc, &picture, (s8)slot_idx, ts);
		slot_idx = -1;
	}

out:
	kfree(slices);
	kfree(parts);
	return ret;
}

int gk_vdec_vc1_alloc(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_vc1 *vc;
	int ret;

	if (ctx->vc1)
		return 0;
	vc = kzalloc(sizeof(*vc), GFP_KERNEL);
	if (!vc)
		return -ENOMEM;
	mutex_init(&vc->lock);
	vc->ref[0] = -1;
	vc->ref[1] = -1;
	vc->pending_disp = -1;
	vc->need_intra = true;
	vc->annex_l = ctx->src_fmt.pixelformat == V4L2_PIX_FMT_VC1_ANNEX_L;
	ctx->vc1 = vc;

	ret = gk_vdec_dma_alloc(ctx->vdec, &vc->bpd, GK_VC1_BPD_SIZE, false);
	if (ret)
		goto err;
	ret = gk_vdec_dma_alloc(ctx->vdec, &vc->intensity,
				sizeof(struct histb_vc1_intensity_work), false);
	if (ret)
		goto err;
	return 0;
err:
	gk_vdec_vc1_free(ctx);
	return ret;
}

void gk_vdec_vc1_free(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_vc1 *vc = ctx->vc1;

	if (!vc)
		return;
	gk_vc1_free_slots(ctx, vc);
	gk_vdec_dma_free(ctx->vdec, &vc->stage);
	gk_vdec_dma_free(ctx->vdec, &vc->intensity);
	gk_vdec_dma_free(ctx->vdec, &vc->bpd);
	kfree(vc);
	ctx->vc1 = NULL;
}

void gk_vdec_vc1_set_capture_configured(struct gk_vdec_ctx *ctx)
{
	if (ctx->vc1)
		ctx->vc1->capture_configured = true;
}

void gk_vdec_vc1_start_streaming(struct gk_vdec_ctx *ctx, bool output)
{
	struct gk_vdec_vc1 *vc = ctx->vc1;

	if (!vc)
		return;
	mutex_lock(&vc->lock);
	if (output) {
		vc->annex_l = ctx->src_fmt.pixelformat ==
			V4L2_PIX_FMT_VC1_ANNEX_L;
	} else {
		vc->cap_width = ctx->dst_fmt.width;
		vc->cap_height = ctx->dst_fmt.height;
		if (vc->cap_width == vc->display_width &&
		    vc->cap_height == vc->display_height)
			vc->capture_configured = true;
	}
	mutex_unlock(&vc->lock);
}

void gk_vdec_vc1_stop_streaming(struct gk_vdec_ctx *ctx, bool output)
{
	struct gk_vdec_vc1 *vc = ctx->vc1;

	if (!vc)
		return;
	mutex_lock(&vc->lock);
	if (output)
		gk_vc1_reset_state(ctx, vc);
	else
		vc->capture_configured = false;
	mutex_unlock(&vc->lock);
}

int gk_vdec_vc1_job_ready(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_vc1 *vc = ctx->vc1;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (!vc || v4l2_m2m_has_stopped(m2m))
		return 0;
	if (vc->out_count > 0 || vc->drain)
		return gk_vc1_capture_ready(ctx, vc);
	if (!v4l2_m2m_num_src_bufs_ready(m2m))
		return 0;
	if (!vc->sequence_valid && !vc->smp_valid)
		return 1;
	return gk_vc1_capture_ready(ctx, vc);
}

void gk_vdec_vc1_device_run(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_vc1 *vc = ctx->vc1;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src;
	u32 size = 0;
	int ret = 0;

	if (!vc) {
		v4l2_m2m_job_finish(ctx->vdec->m2m_dev, m2m);
		return;
	}
	mutex_lock(&vc->lock);

	if (vc->out_count > 0) {
		gk_vc1_emit_one(ctx, vc);
		goto finish;
	}

	if (vc->drain) {
		struct histb_vc1_display_plan plan;

		if (vc->pending_disp >= 0 &&
		    !histb_vc1_plan_drain(&vc->disp_state, &plan) &&
		    plan.release_pending) {
			gk_vc1_queue_display(vc, vc->pending_disp);
			vc->pending_disp = -1;
			vc->eos_pending_last = vc->eos;
			gk_vc1_emit_one(ctx, vc);
		} else {
			vc->drain = false;
			if (vc->eos) {
				v4l2_m2m_mark_stopped(m2m);
				gk_vdec_complete_empty_last(ctx);
				vc->eos = false;
			}
		}
		goto finish;
	}

	src = v4l2_m2m_next_src_buf(m2m);
	if (!src)
		goto finish;

	ret = gk_vc1_copy_source(ctx, src, &size);
	if (!ret && size) {
		if (vc->annex_l)
			ret = gk_vc1_decode_smp_au(ctx, vc, size,
						   src->vb2_buf.timestamp);
		else
			ret = gk_vc1_decode_adv_au(ctx, vc, size,
						   src->vb2_buf.timestamp);
	} else if (!ret && !size) {
		vc->drain = true;
		vc->eos = true;
	}

	if (v4l2_m2m_is_last_draining_src_buf(m2m, src)) {
		vc->drain = true;
		vc->eos = true;
	}
	src = v4l2_m2m_src_buf_remove(m2m);
	src->sequence = ctx->src_seq++;
	v4l2_m2m_buf_done(src, ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);

	if (vc->out_count > 0 && gk_vc1_capture_ready(ctx, vc))
		gk_vc1_emit_one(ctx, vc);

finish:
	mutex_unlock(&vc->lock);
	v4l2_m2m_job_finish(ctx->vdec->m2m_dev, m2m);
}

int gk_vdec_vc1_decoder_cmd(struct gk_vdec_ctx *ctx,
			    struct v4l2_decoder_cmd *dc)
{
	struct gk_vdec_vc1 *vc = ctx->vc1;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	bool kick = false;
	int ret = 0;

	if (!vc)
		return -EINVAL;
	mutex_lock(&vc->lock);
	if (dc->cmd == V4L2_DEC_CMD_START) {
		if (m2m->is_draining && !v4l2_m2m_has_stopped(m2m))
			ret = -EBUSY;
		else {
			v4l2_m2m_clear_state(m2m);
			vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(m2m));
			vc->drain = false;
			vc->eos = false;
			vc->eos_pending_last = false;
		}
	} else if (dc->cmd == V4L2_DEC_CMD_STOP) {
		if (m2m->is_draining)
			ret = -EBUSY;
		else {
			m2m->last_src_buf = v4l2_m2m_last_src_buf(m2m);
			m2m->is_draining = true;
			if (!m2m->last_src_buf) {
				vc->drain = true;
				vc->eos = true;
				kick = true;
			}
		}
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&vc->lock);
	if (kick)
		v4l2_m2m_try_schedule(m2m);
	return ret;
}
