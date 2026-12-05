// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 (C2P) MHE Hardware HEVC (H.265) V4L2 M2M Video Encoder Driver
 *
 * Pure register-driven hardware encoder (zero firmware) supporting linear
 * NV12 -> HEVC/H.265 Annex-B Main Profile (32x32 CTUs) via HEV (0x1f223600),
 * MHE (0x1f223800) and HEV1 (0x1f223a00) banks.
 */

#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-direct.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include <soc/mstar/miu.h>

#include "mso9385-rc.h"
#include "mso9385-vui.h"

#define MHE_NAME		"mso9385-mhe"
#define MIU0_CPU_OFFSET		0x20000000ULL
#define MIU0_MAX_BUS_ADDR	0x40000000ULL

#define MHE_ALIGN		32
#define MHE_MIN_WIDTH		64
#define MHE_MIN_HEIGHT		64
#define MHE_MAX_WIDTH		1920
#define MHE_MAX_HEIGHT		1088
#define MHE_DEF_WIDTH		1280
#define MHE_DEF_HEIGHT		720
#define MHE_TIMEOUT_MS		2000

/* HEV Bank register indices (offset = idx * 4 from 0x1f223600) */
#define HEV_REG_CTRL		0x00
#define HEV_REG_MODE		0x01
/* MDrv_MHE_ConvertColorFormat accepts only the NV12 loader on C2P. */
#define HEV_MODE_ENCODE		BIT(1)
#define HEV_MODE_PICTURE_P	BIT(4)
#define HEV_REG_PIC_W_M1	0x02
#define HEV_REG_PIC_H_M1	0x03
#define HEV_REG_STRIDE_Y	0x04
#define HEV_REG_STRIDE_C	0x05
#define HEV_REG_CUR_Y_L		0x06
#define HEV_REG_CUR_Y_H		0x07
#define HEV_REG_CUR_UV_L	0x08
#define HEV_REG_CUR_UV_H	0x09
#define HEV_REG_CTU_TOTAL_M1	0x10
#define HEV_REG_D2_CTRL		0x11
#define HEV_REG_CONF12		0x12
#define HEV_REG_BSP_END_L	0x1a
#define HEV_REG_BSP_END_H	0x1b
#define HEV_REG_IRQ_MASK	0x1c
#define HEV_REG_IRQ_CLR		0x1d
#define HEV_REG_IRQ_STAT	0x1e
#define HEV_REG_IME_CFG0	0x20
#define HEV_REG_IME_CFG1	0x21
#define HEV_REG_ME_COST		0x22
#define HEV_REG_ME_RANGE_X	0x23
#define HEV_REG_ME_RANGE_Y	0x24
#define HEV_REG_FME_CFG		0x25
#define HEV_REG_CONF26		0x26
#define HEV_REG_REF_Y_L		0x28
#define HEV_REG_REF_Y_H		0x29
#define HEV_REG_REF_UV_L	0x2a
#define HEV_REG_REF_UV_H	0x2b
#define HEV_REG_OBUF_LATCH	0x30
#define HEV_REG_OBUF_L		0x31
#define HEV_REG_OBUF_H		0x32
#define HEV_REG_RC_EN		0x33
#define HEV_REG_CTU_RIGHT	0x35
#define HEV_REG_GN_L		0x36
#define HEV_REG_GN_H		0x37
#define HEV_REG_COLMV_REF_L	0x38
#define HEV_REG_COLMV_REF_H	0x39
#define HEV_REG_COLMV_CUR_L	0x3a
#define HEV_REG_COLMV_CUR_H	0x3b
#define HEV_REG_POC_L		0x40
#define HEV_REG_POC_H		0x41
#define HEV_REG_REFPOC_L	0x42
#define HEV_REG_REFPOC_H	0x43
#define HEV_REG_SLICE_CFG0	0x46
#define HEV_REG_SLICE_CFG1	0x47
#define HEV_REG_QP		0x48
#define HEV_REG_RATE_C1_0	0x50
#define HEV_REG_RATE_C1_1	0x51
#define HEV_REG_RATE_C1_2	0x52
#define HEV_REG_RATE_C1_3	0x53
#define HEV_REG_RATE_C0B_0	0x54
#define HEV_REG_RATE_C0B_1	0x55
#define HEV_REG_RATE_C0B_2	0x56
#define HEV_REG_RATE_C0B_3	0x57
#define HEV_REG_RATE_C0B_4	0x58
#define HEV_REG_RATE_C0B_5	0x59
#define HEV_REG_RATE_C0B_6	0x5a
#define HEV_REG_RATE_C0B_7	0x5b
#define HEV_REG_LINE0_L		0x68
#define HEV_REG_LINE0_H		0x69
#define HEV_REG_LINE1_L		0x6a
#define HEV_REG_LINE1_H		0x6b
#define HEV_REG_CTU_STRIDE	0x6f
#define HEV_REG_REC_Y_L		0x70
#define HEV_REG_REC_Y_H		0x71
#define HEV_REG_REC_UV_L	0x72
#define HEV_REG_REC_UV_H	0x73

/* MHE Bank register indices (0x1f223800) */
#define MHE_REG_D2_CTRL		0x11

/* HEV1 Bank register indices (0x1f223a00) */
#define HEV1_REG_MBR0		0x00
#define HEV1_REG_MBR1		0x01
#define HEV1_REG_HIST_WR_L	0x0e
#define HEV1_REG_HIST_WR_H	0x0f
#define HEV1_REG_HIST_RD_L	0x10
#define HEV1_REG_HIST_RD_H	0x11
#define HEV1_REG_AUX_L		0x12
#define HEV1_REG_AUX_H		0x13

#define HEV_IRQ_FRAME_DONE	BIT(0)

struct mhe_dram_layout {
	u32 gn;		/* [buf + 0] */
	u32 line0;	/* [buf + 8] */
	u32 line1;	/* [buf + 16] */
	u32 aux;	/* [buf + 24] */
	u32 hist_wr;	/* [buf + 32] */
	u32 hist_rd;	/* [buf + 40] */
	u32 rec_y[2];	/* [buf + 48, 56] */
	u32 rec_uv[2];	/* [buf + 64, 72] */
	u32 colmv[2];	/* [buf + 80, 88] */
	u32 aux_off;
	u32 hist_wr_off;
	u32 hist_rd_off;
	u32 hist_size;
	size_t total_size;
};

struct mso9385_mhe_dev {
	struct device *dev;
	struct v4l2_device v4l2_dev;
	struct v4l2_m2m_dev *m2m_dev;
	struct video_device vfd;

	void __iomem *hev_base;
	void __iomem *mhe_base;
	void __iomem *hev1_base;
	void __iomem *clkgen_base;
	void __iomem *venc_base;
	void __iomem *pws_base;
	int irq;

	struct mutex dev_mutex;
	spinlock_t job_lock;
	struct work_struct job_work;
	struct completion irq_done;
	struct mso9385_mhe_ctx *curr_ctx;
	bool job_active;
	bool job_done;
};

struct mso9385_mhe_ctx {
	struct v4l2_fh fh;
	struct mso9385_mhe_dev *dev;
	struct v4l2_ctrl_handler ctrl_hdl;

	struct v4l2_pix_format_mplane src_pix;
	struct v4l2_pix_format_mplane dst_pix;
	u32 crop_w;
	u32 crop_h;

	/* Encoder controls */
	u32 i_qp;
	u32 p_qp;
	u32 gop_size;
	struct v4l2_ctrl *level_ctrl;
	u8 level_idc;
	bool prepend_vps_sps_pps;
	bool force_keyframe;
	struct mso9385_rc rc;

	/* Per-stream state */
	u32 frame_idx;
	u32 poc;
	u32 cap_seq;
	u32 out_seq;
	bool bufs_allocated;
	u32 scratch_w;
	u32 scratch_h;

	/* Contiguous internal scratch pool in MIU0 CMA */
	void *pool_va;
	dma_addr_t pool_dma;
	size_t pool_size;
	struct mhe_dram_layout layout;

	/* Active job metadata */
	u32 curr_hdr_len;
	u32 curr_dst_miu;
	u32 curr_obuf_start;
	u32 curr_dst_size;
	u32 curr_qp;
	bool curr_is_idr;
};

static inline struct mso9385_mhe_ctx *file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct mso9385_mhe_ctx, fh);
}

static inline u16 hev_r16(struct mso9385_mhe_dev *d, u32 reg)
{
	return readw(d->hev_base + reg * 4);
}

static inline void hev_w16(struct mso9385_mhe_dev *d, u32 reg, u16 val)
{
	writew(val, d->hev_base + reg * 4);
}

static inline u16 mhe_r16(struct mso9385_mhe_dev *d, u32 reg)
{
	return readw(d->mhe_base + reg * 4);
}

static inline void mhe_w16(struct mso9385_mhe_dev *d, u32 reg, u16 val)
{
	writew(val, d->mhe_base + reg * 4);
}

static inline void hev1_w16(struct mso9385_mhe_dev *d, u32 reg, u16 val)
{
	writew(val, d->hev1_base + reg * 4);
}

static int mhe_dma_to_miu0(struct mso9385_mhe_dev *d, dma_addr_t dma, u32 *miu)
{
	phys_addr_t pa = dma_to_phys(d->dev, dma);
	u64 bus;

	if (pa < MIU0_CPU_OFFSET)
		bus = pa;
	else
		bus = pa - MIU0_CPU_OFFSET;

	if (bus >= MIU0_MAX_BUS_ADDR) {
		dev_err(d->dev, "DMA %pad (PA %pa) outside lower 1 GiB MIU0\n",
			&dma, &pa);
		return -ERANGE;
	}
	*miu = (u32)bus;
	return 0;
}

/* --------------------------------------------------------------------------
 * Compact HEVC (H.265) Annex-B Bitstream Writer (VPS / SPS / PPS / Slice)
 * -------------------------------------------------------------------------- */

struct hevc_bs {
	u8 buf[128];
	u32 bitpos;
};

static void bs_init(struct hevc_bs *bs)
{
	memset(bs, 0, sizeof(*bs));
}

static void bs_write_bits(struct hevc_bs *bs, u32 val, int nbits)
{
	int i;

	for (i = nbits - 1; i >= 0; i--) {
		u32 byte_idx = bs->bitpos >> 3;
		u32 bit_idx = 7 - (bs->bitpos & 7);

		if (byte_idx < sizeof(bs->buf)) {
			if (val & BIT(i))
				bs->buf[byte_idx] |= BIT(bit_idx);
		}
		bs->bitpos++;
	}
}

static void bs_write_ue(struct hevc_bs *bs, u32 val)
{
	u32 code = val + 1;
	int zeros = fls(code) - 1;

	bs_write_bits(bs, 0, zeros);
	bs_write_bits(bs, code, zeros + 1);
}

static void bs_write_se(struct hevc_bs *bs, s32 val)
{
	u32 mapped = (val <= 0) ? (u32)(-2 * val) : (u32)(2 * val - 1);

	bs_write_ue(bs, mapped);
}

static void bs_rbsp_trailing_bits(struct hevc_bs *bs)
{
	bs_write_bits(bs, 1, 1);
	while (bs->bitpos & 7)
		bs_write_bits(bs, 0, 1);
}

static u32 hevc_emit_nal(u8 *dst, u32 dst_max, u8 nal_type,
			 const u8 *rbsp, u32 rbsp_len)
{
	u32 pos = 0;
	u32 i;
	int zeros = 0;

	if (dst_max < 6 + rbsp_len * 2)
		return 0;

	/* Annex-B 4-byte start code + 2-byte HEVC NAL unit header */
	dst[pos++] = 0x00;
	dst[pos++] = 0x00;
	dst[pos++] = 0x00;
	dst[pos++] = 0x01;
	dst[pos++] = (u8)((nal_type & 0x3f) << 1);
	dst[pos++] = 0x01; /* nuh_layer_id=0, nuh_temporal_id_plus1=1 */

	for (i = 0; i < rbsp_len; i++) {
		u8 b = rbsp[i];

		if (zeros == 2 && b <= 0x03) {
			dst[pos++] = 0x03;
			zeros = 0;
		}
		dst[pos++] = b;
		zeros = (b == 0x00) ? (zeros + 1) : 0;
	}
	return pos;
}

static void hevc_write_ptl(struct hevc_bs *bs, const struct mso9385_mhe_ctx *ctx)
{
	u32 width = ctx->src_pix.width;
	u32 height = ctx->src_pix.height;
	u32 fps_num = ctx->rc.tpf_den ? ctx->rc.tpf_den : 30;
	u32 fps_den = ctx->rc.tpf_num ? ctx->rc.tpf_num : 1;
	u64 pps = div64_u64((u64)width * height * fps_num, fps_den);
	u32 level_idc;

	if (width * height <= 1280 * 736 && pps <= 33423360ULL)
		level_idc = 93;		/* Level 3.1 */
	else if (pps <= 66846720ULL)
		level_idc = 120;	/* Level 4.0 */
	else
		level_idc = 123;	/* Level 4.1 */
	level_idc = max_t(u32, level_idc, ctx->level_idc);

	bs_write_bits(bs, 0, 2);		/* general_profile_space = 0 */
	bs_write_bits(bs, 0, 1);		/* general_tier_flag = 0 (Main) */
	bs_write_bits(bs, 1, 5);		/* general_profile_idc = 1 (Main) */
	bs_write_bits(bs, 0x60000000U, 32);	/* compat flags [1],[2] = 1 */
	bs_write_bits(bs, 1, 1);		/* general_progressive_source_flag */
	bs_write_bits(bs, 0, 1);		/* general_interlaced_source_flag */
	bs_write_bits(bs, 0, 1);		/* general_non_packed_constraint_flag */
	bs_write_bits(bs, 1, 1);		/* general_frame_only_constraint_flag */
	bs_write_bits(bs, 0, 22);		/* general_reserved_zero_44bits[43:22] */
	bs_write_bits(bs, 0, 22);		/* general_reserved_zero_44bits[21:0] */
	bs_write_bits(bs, level_idc, 8);	/* general_level_idc */
}

static u32 hevc_build_vps_sps_pps(const struct mso9385_mhe_ctx *ctx,
				  u8 *dst, u32 dst_max)
{
	struct mso9385_vui_color color = mso9385_vui_color(&ctx->src_pix);
	struct hevc_bs bs;
	u32 w = ctx->src_pix.width;
	u32 h = ctx->src_pix.height;
	u32 crop_r = (w > ctx->crop_w) ? (w - ctx->crop_w) / 2 : 0;
	u32 crop_b = (h > ctx->crop_h) ? (h - ctx->crop_h) / 2 : 0;
	bool has_crop = (crop_r || crop_b);
	u32 pos = 0;

	/* --- VPS (NAL type 32) --- */
	bs_init(&bs);
	bs_write_bits(&bs, 0, 4);		/* vps_video_parameter_set_id */
	bs_write_bits(&bs, 3, 2);		/* vps_reserved_three_2bits */
	bs_write_bits(&bs, 0, 6);		/* vps_max_layers_minus1 */
	bs_write_bits(&bs, 0, 3);		/* vps_max_sub_layers_minus1 */
	bs_write_bits(&bs, 1, 1);		/* vps_temporal_id_nesting_flag */
	bs_write_bits(&bs, 0xffff, 16);		/* vps_reserved_0xffff_16bits */
	hevc_write_ptl(&bs, ctx);
	bs_write_bits(&bs, 1, 1);		/* vps_sub_layer_ordering_info_present */
	bs_write_ue(&bs, 1);			/* vps_max_dec_pic_buffering_minus1[0] */
	bs_write_ue(&bs, 0);			/* vps_max_num_reorder_pics[0] */
	bs_write_ue(&bs, 0);			/* vps_max_latency_increase_plus1[0] */
	bs_write_bits(&bs, 0, 6);		/* vps_max_layer_id */
	bs_write_ue(&bs, 0);			/* vps_num_layer_sets_minus1 */
	bs_write_bits(&bs, 0, 1);		/* vps_timing_info_present_flag */
	bs_write_bits(&bs, 0, 1);		/* vps_extension_flag */
	bs_rbsp_trailing_bits(&bs);
	pos += hevc_emit_nal(dst + pos, dst_max - pos, 32,
			     bs.buf, bs.bitpos >> 3);

	/* --- SPS (NAL type 33, matches MHE 32x32 CTU hardware config) --- */
	bs_init(&bs);
	bs_write_bits(&bs, 0, 4);		/* sps_video_parameter_set_id */
	bs_write_bits(&bs, 0, 3);		/* sps_max_sub_layers_minus1 */
	bs_write_bits(&bs, 1, 1);		/* sps_temporal_id_nesting_flag */
	hevc_write_ptl(&bs, ctx);
	bs_write_ue(&bs, 0);			/* sps_seq_parameter_set_id */
	bs_write_ue(&bs, 1);			/* chroma_format_idc = 1 (4:2:0) */
	bs_write_ue(&bs, w);			/* pic_width_in_luma_samples */
	bs_write_ue(&bs, h);			/* pic_height_in_luma_samples */
	bs_write_bits(&bs, has_crop ? 1 : 0, 1);
	if (has_crop) {
		bs_write_ue(&bs, 0);		/* conf_win_left_offset */
		bs_write_ue(&bs, crop_r);	/* conf_win_right_offset */
		bs_write_ue(&bs, 0);		/* conf_win_top_offset */
		bs_write_ue(&bs, crop_b);	/* conf_win_bottom_offset */
	}
	bs_write_ue(&bs, 0);			/* bit_depth_luma_minus8 */
	bs_write_ue(&bs, 0);			/* bit_depth_chroma_minus8 */
	bs_write_ue(&bs, 4);			/* log2_max_pic_order_cnt_lsb_minus4 (8b) */
	bs_write_bits(&bs, 1, 1);		/* sps_sub_layer_ordering_info_present */
	bs_write_ue(&bs, 1);			/* sps_max_dec_pic_buffering_minus1[0] */
	bs_write_ue(&bs, 0);			/* sps_max_num_reorder_pics[0] */
	bs_write_ue(&bs, 0);			/* sps_max_latency_increase_plus1[0] */
	bs_write_ue(&bs, 0);			/* log2_min_luma_coding_block_size_minus3 (8) */
	bs_write_ue(&bs, 2);			/* log2_diff_max_min_luma_cb_size (32x32 CTU) */
	bs_write_ue(&bs, 0);			/* log2_min_luma_transform_block_size_minus2 (4) */
	bs_write_ue(&bs, 3);			/* log2_diff_max_min_luma_tb_size (32) */
	bs_write_ue(&bs, 2);			/* max_transform_hierarchy_depth_inter */
	bs_write_ue(&bs, 2);			/* max_transform_hierarchy_depth_intra */
	bs_write_bits(&bs, 0, 1);		/* scaling_list_enabled_flag */
	bs_write_bits(&bs, 0, 1);		/* amp_enabled_flag */
	bs_write_bits(&bs, 0, 1);		/* sample_adaptive_offset_enabled_flag */
	bs_write_bits(&bs, 0, 1);		/* pcm_enabled_flag */
	/* 1 short-term RPS: 1 negative ref pic at delta_poc = -1 */
	bs_write_ue(&bs, 1);			/* num_short_term_ref_pic_sets */
	bs_write_ue(&bs, 1);			/* num_negative_pics */
	bs_write_ue(&bs, 0);			/* num_positive_pics */
	bs_write_ue(&bs, 0);			/* delta_poc_s0_minus1[0] */
	bs_write_bits(&bs, 1, 1);		/* used_by_curr_pic_s0_flag[0] */
	bs_write_bits(&bs, 0, 1);		/* long_term_ref_pics_present_flag */
	bs_write_bits(&bs, 0, 1);		/* sps_temporal_mvp_enabled_flag */
	bs_write_bits(&bs, 1, 1);		/* strong_intra_smoothing_enabled_flag */
	bs_write_bits(&bs, 1, 1);		/* vui_parameters_present_flag */
	bs_write_bits(&bs, 0, 2);		/* aspect ratio and overscan absent */
	bs_write_bits(&bs, 1, 1);		/* video_signal_type_present_flag */
	bs_write_bits(&bs, 5, 3);		/* video_format unspecified */
	bs_write_bits(&bs, color.full_range, 1);
	bs_write_bits(&bs, 1, 1);		/* colour_description_present_flag */
	bs_write_bits(&bs, color.primaries, 8);
	bs_write_bits(&bs, color.transfer, 8);
	bs_write_bits(&bs, color.matrix, 8);
	/* Chroma location, field flags, display window, timing, restrictions. */
	bs_write_bits(&bs, 0, 7);
	bs_write_bits(&bs, 0, 1);		/* sps_extension_flag */
	bs_rbsp_trailing_bits(&bs);
	pos += hevc_emit_nal(dst + pos, dst_max - pos, 33,
			     bs.buf, bs.bitpos >> 3);

	/* --- PPS (NAL type 34) --- */
	bs_init(&bs);
	bs_write_ue(&bs, 0);			/* pps_pic_parameter_set_id */
	bs_write_ue(&bs, 0);			/* pps_seq_parameter_set_id */
	bs_write_bits(&bs, 0, 1);		/* dependent_slice_segments_enabled */
	bs_write_bits(&bs, 0, 1);		/* output_flag_present_flag */
	bs_write_bits(&bs, 0, 3);		/* num_extra_slice_header_bits */
	bs_write_bits(&bs, 0, 1);		/* sign_data_hiding_enabled_flag */
	bs_write_bits(&bs, 0, 1);		/* cabac_init_present_flag */
	bs_write_ue(&bs, 0);			/* num_ref_idx_l0_default_active_minus1 */
	bs_write_ue(&bs, 0);			/* num_ref_idx_l1_default_active_minus1 */
	bs_write_se(&bs, 0);			/* init_qp_minus26 */
	bs_write_bits(&bs, 0, 1);		/* constrained_intra_pred_flag */
	bs_write_bits(&bs, 0, 1);		/* transform_skip_enabled_flag */
	bs_write_bits(&bs, 0, 1);		/* cu_qp_delta_enabled_flag (fixed QP) */
	bs_write_se(&bs, 0);			/* pps_cb_qp_offset */
	bs_write_se(&bs, 0);			/* pps_cr_qp_offset */
	bs_write_bits(&bs, 0, 1);		/* pps_slice_chroma_qp_offsets_present */
	bs_write_bits(&bs, 0, 1);		/* weighted_pred_flag */
	bs_write_bits(&bs, 0, 1);		/* weighted_bipred_flag */
	bs_write_bits(&bs, 0, 1);		/* transquant_bypass_enabled_flag */
	bs_write_bits(&bs, 0, 1);		/* tiles_enabled_flag */
	bs_write_bits(&bs, 0, 1);		/* entropy_coding_sync_enabled_flag */
	bs_write_bits(&bs, 1, 1);		/* pps_loop_filter_across_slices_enabled */
	bs_write_bits(&bs, 0, 1);		/* deblocking_filter_control_present */
	bs_write_bits(&bs, 0, 1);		/* pps_scaling_list_data_present_flag */
	bs_write_bits(&bs, 0, 1);		/* lists_modification_present_flag */
	bs_write_ue(&bs, 0);			/* log2_parallel_merge_level_minus2 */
	bs_write_bits(&bs, 0, 1);		/* slice_segment_header_extension_present */
	bs_write_bits(&bs, 0, 1);		/* pps_extension_flag */
	bs_rbsp_trailing_bits(&bs);
	pos += hevc_emit_nal(dst + pos, dst_max - pos, 34,
			     bs.buf, bs.bitpos >> 3);

	return pos;
}

static u32 hevc_build_slice_header(u8 *dst, u32 dst_max, bool is_idr,
				   u32 poc, u32 qp)
{
	struct hevc_bs bs;
	u8 nal_type = is_idr ? 19 : 1; /* IDR_W_RADL : TRAIL_R */

	bs_init(&bs);
	bs_write_bits(&bs, 1, 1);		/* first_slice_segment_in_pic_flag */
	if (is_idr) {
		bs_write_bits(&bs, 0, 1);	/* no_output_of_prior_pics_flag */
		bs_write_ue(&bs, 0);		/* slice_pic_parameter_set_id */
		bs_write_ue(&bs, 2);		/* slice_type = I (2) */
	} else {
		bs_write_ue(&bs, 0);		/* slice_pic_parameter_set_id */
		bs_write_ue(&bs, 1);		/* slice_type = P (1) */
		bs_write_bits(&bs, poc & 0xff, 8); /* slice_pic_order_cnt_lsb */
		bs_write_bits(&bs, 1, 1);	/* short_term_ref_pic_set_sps_flag */
		bs_write_bits(&bs, 0, 1);	/* num_ref_idx_active_override_flag */
		bs_write_ue(&bs, 0);		/* five_minus_max_num_merge_cand */
	}
	bs_write_se(&bs, (s32)qp - 26);		/* slice_qp_delta */
	bs_write_bits(&bs, 1, 1);		/* slice_loop_filter_across_slices */
	bs_rbsp_trailing_bits(&bs);		/* byte_alignment() */

	return hevc_emit_nal(dst, dst_max, nal_type, bs.buf, bs.bitpos >> 3);
}

/* --------------------------------------------------------------------------
 * MHE Hardware Power, Clock, Scratch Pool Layout & Register Programming
 * -------------------------------------------------------------------------- */

static void mhe_set_d2_mode(struct mso9385_mhe_dev *d, bool hev_d2, bool mhe_d2)
{
	u16 v;

	v = hev_r16(d, HEV_REG_D2_CTRL);
	if (hev_d2)
		v |= BIT(15);
	else
		v &= ~BIT(15);
	hev_w16(d, HEV_REG_D2_CTRL, v);

	v = mhe_r16(d, MHE_REG_D2_CTRL);
	if (mhe_d2)
		v |= BIT(15);
	else
		v &= ~BIT(15);
	mhe_w16(d, MHE_REG_D2_CTRL, v);
}

static void mhe_hw_power(struct mso9385_mhe_dev *d, bool on)
{
	u32 val;

	if (on) {
		/* Enable PWS Group 1 (shared with MFE, idempotent) */
		val = readw(d->pws_base);
		val |= BIT(5);
		writew(val, d->pws_base);
		udelay(10);
		val |= BIT(7);
		writew(val, d->pws_base);
		udelay(10);
		val |= BIT(4);
		writew(val, d->pws_base);
		udelay(10);

		/* VENC top control + MHE clock (speed 3 = 0x000c) */
		writew(0xf0f0, d->venc_base + 0x04);
		writew(0x000c, d->clkgen_base);

		/* Power on MHE SRAM: clear BIT(0) of VENC+0x40 twice */
		val = readl(d->venc_base + 0x40);
		val &= ~BIT(0);
		writel(val, d->venc_base + 0x40);
		val = readl(d->venc_base + 0x40);
		val &= ~BIT(0);
		writel(val, d->venc_base + 0x40);
		udelay(1);

		mhe_set_d2_mode(d, true, true);
	} else {
		/* Gate MHE clock and power off MHE SRAM BIT(0) only */
		writew(0x0001, d->clkgen_base);
		val = readl(d->venc_base + 0x40);
		val |= BIT(0);
		writel(val, d->venc_base + 0x40);
		udelay(1);
	}
}

static void mhe_compute_layout(u32 w, u32 h, u32 base_miu,
			       struct mhe_dram_layout *l)
{
	u32 pixels = w * h;
	u32 hist_sz = ((pixels >> 15) + 1) << 5;
	u32 y_sz = ALIGN(pixels, 512);
	u32 uv_sz = ALIGN(pixels / 2, 512);
	u32 colmv_sz = pixels >> 4;
	u32 cur;

	cur = ALIGN(base_miu, 128);
	l->gn = cur;
	l->aux = cur + w * 8;
	l->aux_off = l->aux - base_miu;
	l->hist_wr = l->aux + 0x100;
	l->hist_rd = l->hist_wr + hist_sz;
	l->hist_wr_off = l->hist_wr - base_miu;
	l->hist_rd_off = l->hist_rd - base_miu;
	l->hist_size = hist_sz;

	cur = ALIGN(l->hist_rd + hist_sz, 512);
	l->line0 = cur;
	l->line1 = l->line0 + ALIGN(w * 8, 512);
	l->rec_y[0] = l->line1 + ALIGN(h * 8, 512);
	l->rec_uv[0] = l->rec_y[0] + y_sz;
	l->rec_y[1] = l->rec_uv[0] + uv_sz;
	l->rec_uv[1] = l->rec_y[1] + y_sz;
	l->colmv[0] = l->rec_uv[1] + uv_sz;
	l->colmv[1] = l->colmv[0] + colmv_sz;
	l->total_size = ALIGN((l->colmv[1] + colmv_sz) - base_miu + 4096, 4096);
}

static void mhe_free_scratch_pool(struct mso9385_mhe_ctx *ctx)
{
	if (!ctx->bufs_allocated)
		return;

	if (ctx->pool_va) {
		dma_free_coherent(ctx->dev->dev, ctx->pool_size,
				  ctx->pool_va, ctx->pool_dma);
		ctx->pool_va = NULL;
	}
	ctx->pool_size = 0;
	ctx->scratch_w = 0;
	ctx->scratch_h = 0;
	ctx->bufs_allocated = false;
}

static int mhe_alloc_scratch_pool(struct mso9385_mhe_ctx *ctx)
{
	struct mso9385_mhe_dev *d = ctx->dev;
	struct mhe_dram_layout tmp;
	u32 base_miu;
	int ret;

	if (ctx->bufs_allocated) {
		if (ctx->scratch_w == ctx->src_pix.width &&
		    ctx->scratch_h == ctx->src_pix.height)
			return 0;
		mhe_free_scratch_pool(ctx);
	}

	mhe_compute_layout(ctx->src_pix.width, ctx->src_pix.height, 0, &tmp);

	ctx->pool_va = dma_alloc_coherent(d->dev, tmp.total_size,
					  &ctx->pool_dma, GFP_KERNEL);
	if (!ctx->pool_va)
		return -ENOMEM;

	ret = mhe_dma_to_miu0(d, ctx->pool_dma, &base_miu);
	if (ret) {
		dma_free_coherent(d->dev, tmp.total_size,
				  ctx->pool_va, ctx->pool_dma);
		ctx->pool_va = NULL;
		return ret;
	}

	ctx->pool_size = tmp.total_size;
	ctx->scratch_w = ctx->src_pix.width;
	ctx->scratch_h = ctx->src_pix.height;
	mhe_compute_layout(ctx->src_pix.width, ctx->src_pix.height,
			   base_miu, &ctx->layout);
	memset(ctx->pool_va, 0, ctx->pool_size);
	ctx->bufs_allocated = true;
	return 0;
}

/* Q16.16 RDO lambda LUT indexed by QP (0..53), matching MHE HW */
static const u32 mhe_qp_to_lambda[54] = {
	0x000009ca, 0x00000c6b, 0x00000fc1, 0x000013fd,
	0x0000195d, 0x0000202e, 0x000028d4, 0x000033cd,
	0x000041b9, 0x00005363, 0x000069cc, 0x0000863b,
	0x0000aa4f, 0x0000d814, 0x00011227, 0x00015bd6,
	0x0001b952, 0x00022fee, 0x0002c66b, 0x0003855a,
	0x0004779a, 0x0005aaf6, 0x000730ed, 0x00091fb3,
	0x000b9372, 0x000eafe9, 0x0012a26f, 0x0017a48d,
	0x001dff40, 0x00260f25, 0x003049bd, 0x003d441d,
	0x004dbb6b, 0x00629fa4, 0x007d2144, 0x009ec29e,
	0x00c96dd7, 0x00ff90d1, 0x01444091, 0x019b662e,
	0x0209f7c8, 0x029640e0, 0x03483e13, 0x042a1180,
	0x0548967b, 0x06b41cf0, 0x0881571e, 0x0aca873c,
	0x0db0fe33, 0x115f0127, 0x160a3194, 0x1bf69aeb,
	0x237a9252, 0x2d03a0e3,
};

/* HEVC Table 8-10 chroma QP mapping */
static const u8 mhe_chroma_qp[58] = {
	 0,  1,  2,  3,  4,  5,  6,  7,  8,  9,
	10, 11, 12, 13, 14, 15, 16, 17, 18, 19,
	20, 21, 22, 23, 24, 25, 26, 27, 28, 29,
	29, 30, 31, 32, 33, 33, 34, 34, 35, 35,
	36, 36, 37, 37, 38, 39, 40, 41, 42, 43,
	44, 45, 46, 47, 48, 49, 50, 51,
};

/*
 * Populate the 9-entry x 16-byte hardware quantization / RDO lambda LUT
 * pointed to by HEV1_REG_AUX_{L,H}. Hardware reads luma/chroma QP div6/mod6
 * and lambda from this table even in fixed-QP mode.
 */
static void mhe_fill_qp_lut(struct mso9385_mhe_ctx *ctx, u32 qp)
{
	__le64 *lut = (__le64 *)((u8 *)ctx->pool_va + ctx->layout.aux_off);
	u32 lqp = min_t(u32, qp, 51);
	u32 cqp = mhe_chroma_qp[lqp];
	u32 lambda = clamp_t(u32, mhe_qp_to_lambda[lqp], 0x1999U, 0x7fff0000U);
	u32 sqrt_lambda = int_sqrt64((u64)lambda << 16);
	u64 hi;
	int i;

	hi = (u64)(lqp / 6) |
	     ((u64)(lqp % 6) << 4) |
	     ((u64)(cqp / 6) << 7) |
	     ((u64)(cqp % 6) << 11) |
	     ((u64)(cqp / 6) << 14) |
	     ((u64)(cqp % 6) << 18) |
	     ((u64)lqp << 21);

	for (i = 0; i < 9; i++) {
		u32 thr = 10 - i;
		u64 lo = (u64)thr |
			 ((u64)sqrt_lambda << 13) |
			 ((u64)(lambda >> 6) << 37);

		lut[i * 2] = cpu_to_le64(lo);
		lut[i * 2 + 1] = cpu_to_le64(hi);
	}
}

static void mhe_program_and_fire(struct mso9385_mhe_ctx *ctx,
				 u32 cur_y_miu, u32 cur_uv_miu,
				 u32 obuf_start, u32 obuf_end,
				 bool is_idr, u32 poc, u32 qp)
{
	struct mso9385_mhe_dev *d = ctx->dev;
	const struct mhe_dram_layout *l = &ctx->layout;
	u32 w = ctx->src_pix.width;
	u32 h = ctx->src_pix.height;
	u32 ctu_w = w >> 5;
	u32 ctu_h = h >> 5;
	u32 ctu_w_q = DIV_ROUND_UP(ctu_w, 4);
	u32 ref_poc = is_idr ? 0 : (poc - 1);
	int cur_idx = ctx->frame_idx & 1;
	int ref_idx = cur_idx ^ 1;
	u16 reg;
	int r;

	/* Update LCU history buffer and HW QP/lambda LUT before firing */
	if (ctx->frame_idx == 0)
		memset((u8 *)ctx->pool_va + l->hist_rd_off, 1, l->hist_size);
	else
		memcpy((u8 *)ctx->pool_va + l->hist_rd_off,
		       (u8 *)ctx->pool_va + l->hist_wr_off, l->hist_size);
	mhe_fill_qp_lut(ctx, qp);

	mhe_set_d2_mode(d, false, false);

	/* Soft reset -> release reset */
	hev_w16(d, HEV_REG_CTRL, 0x0000);
	hev_w16(d, HEV_REG_CTRL, 0x0002);

	/* Picture & input parameters (linear NV12/NV12M). */
	hev_w16(d, HEV_REG_MODE, HEV_MODE_ENCODE |
		(is_idr ? 0 : HEV_MODE_PICTURE_P));
	hev_w16(d, HEV_REG_PIC_W_M1, w - 1);
	hev_w16(d, HEV_REG_PIC_H_M1, h - 1);
	hev_w16(d, HEV_REG_STRIDE_Y, ctx->src_pix.plane_fmt[0].bytesperline);
	hev_w16(d, HEV_REG_STRIDE_C,
		(ctx->src_pix.num_planes == 2) ?
		ctx->src_pix.plane_fmt[1].bytesperline :
		ctx->src_pix.plane_fmt[0].bytesperline);
	hev_w16(d, HEV_REG_CUR_Y_L, cur_y_miu & 0xffff);
	hev_w16(d, HEV_REG_CUR_Y_H, cur_y_miu >> 16);
	hev_w16(d, HEV_REG_CUR_UV_L, cur_uv_miu & 0xffff);
	hev_w16(d, HEV_REG_CUR_UV_H, cur_uv_miu >> 16);
	for (r = 0x0a; r <= 0x0f; r++)
		hev_w16(d, r, 0x0000);

	hev_w16(d, HEV_REG_CTU_TOTAL_M1, ctu_w * ctu_h - 1);
	hev_w16(d, HEV_REG_D2_CTRL, 0x0001);
	hev_w16(d, HEV_REG_CONF12, 0xffff);
	for (r = 0x13; r <= 0x1f; r++)
		hev_w16(d, r, 0x0000);

	/* IME / FME / ME range settings (matching MDrv_MHE_Initialize defaults) */
	hev_w16(d, HEV_REG_IME_CFG0, 0x0181);
	hev_w16(d, HEV_REG_IME_CFG1, 0x0001);
	hev_w16(d, HEV_REG_ME_COST, 0x005d);
	hev_w16(d, HEV_REG_ME_RANGE_X, 0x1fe0); /* [-32, +31] */
	hev_w16(d, HEV_REG_ME_RANGE_Y, 0x0ff0); /* [-16, +15] */
	hev_w16(d, HEV_REG_FME_CFG, 0x020c);
	hev_w16(d, HEV_REG_CONF26, 0x000c);
	hev_w16(d, 0x27, 0x0000);

	/* Reference picture buffer */
	hev_w16(d, HEV_REG_REF_Y_L, l->rec_y[ref_idx] & 0xffff);
	hev_w16(d, HEV_REG_REF_Y_H, l->rec_y[ref_idx] >> 16);
	hev_w16(d, HEV_REG_REF_UV_L, l->rec_uv[ref_idx] & 0xffff);
	hev_w16(d, HEV_REG_REF_UV_H, l->rec_uv[ref_idx] >> 16);
	for (r = 0x2c; r <= 0x32; r++)
		hev_w16(d, r, 0x0000);

	/* Fixed-QP mode (cu_qp_delta disabled) + CTU boundary + GN/ColMV */
	hev_w16(d, HEV_REG_RC_EN, 0x0000);
	hev_w16(d, 0x34, 0x0000);
	hev_w16(d, HEV_REG_CTU_RIGHT, ctu_w - 1);
	hev_w16(d, HEV_REG_GN_L, l->gn & 0xffff);
	hev_w16(d, HEV_REG_GN_H, l->gn >> 16);
	hev_w16(d, HEV_REG_COLMV_REF_L, (l->colmv[ref_idx] & 0xffff) | BIT(0));
	hev_w16(d, HEV_REG_COLMV_REF_H, l->colmv[ref_idx] >> 16);
	hev_w16(d, HEV_REG_COLMV_CUR_L, l->colmv[cur_idx] & 0xffff);
	hev_w16(d, HEV_REG_COLMV_CUR_H, l->colmv[cur_idx] >> 16);
	for (r = 0x3c; r <= 0x3f; r++)
		hev_w16(d, r, 0x0000);

	/* POC, slice config, QP */
	hev_w16(d, HEV_REG_POC_L, poc & 0xffff);
	hev_w16(d, HEV_REG_POC_H, poc >> 16);
	hev_w16(d, HEV_REG_REFPOC_L, ref_poc & 0xffff);
	hev_w16(d, HEV_REG_REFPOC_H, ref_poc >> 16);
	hev_w16(d, 0x44, 0x0000);
	hev_w16(d, 0x45, 0x0000);
	hev_w16(d, HEV_REG_SLICE_CFG0, 0x0050 | (poc > 1 ? BIT(0) : 0));
	reg = is_idr ? 0 : (BIT(1) | (((poc - 1) % 5) << 2));
	hev_w16(d, HEV_REG_SLICE_CFG1, reg);
	hev_w16(d, HEV_REG_QP, qp & 0x3f);
	for (r = 0x49; r <= 0x4f; r++)
		hev_w16(d, r, 0x0000);

	/* RDO rate-model LUT constants (from MDrv_MHE_Initialize) */
	hev_w16(d, HEV_REG_RATE_C1_0, 0x7571);
	hev_w16(d, HEV_REG_RATE_C1_1, 0x6851);
	hev_w16(d, HEV_REG_RATE_C1_2, 0x6143);
	hev_w16(d, HEV_REG_RATE_C1_3, 0x5548);
	hev_w16(d, HEV_REG_RATE_C0B_0, 0x5836);
	hev_w16(d, HEV_REG_RATE_C0B_1, 0x4852);
	hev_w16(d, HEV_REG_RATE_C0B_2, 0x50fc);
	hev_w16(d, HEV_REG_RATE_C0B_3, 0x48e2);
	hev_w16(d, HEV_REG_RATE_C0B_4, 0x51d3);
	hev_w16(d, HEV_REG_RATE_C0B_5, 0x48e5);
	hev_w16(d, HEV_REG_RATE_C0B_6, 0x2afc);
	hev_w16(d, HEV_REG_RATE_C0B_7, 0x6973);
	for (r = 0x5c; r <= 0x67; r++)
		hev_w16(d, r, 0x0000);

	/* Line buffers & reconstructed output buffer */
	hev_w16(d, HEV_REG_LINE0_L, l->line0 & 0xffff);
	hev_w16(d, HEV_REG_LINE0_H, l->line0 >> 16);
	hev_w16(d, HEV_REG_LINE1_L, l->line1 & 0xffff);
	hev_w16(d, HEV_REG_LINE1_H, l->line1 >> 16);
	hev_w16(d, 0x6c, 0x0000);
	hev_w16(d, 0x6d, 0x0000);
	hev_w16(d, 0x6e, 0x0000);
	hev_w16(d, HEV_REG_CTU_STRIDE, (ctu_w & 0xff) | ((ctu_w_q & 0xff) << 8));
	hev_w16(d, HEV_REG_REC_Y_L, l->rec_y[cur_idx] & 0xffff);
	hev_w16(d, HEV_REG_REC_Y_H, l->rec_y[cur_idx] >> 16);
	hev_w16(d, HEV_REG_REC_UV_L, l->rec_uv[cur_idx] & 0xffff);
	hev_w16(d, HEV_REG_REC_UV_H, l->rec_uv[cur_idx] >> 16);
	for (r = 0x74; r <= 0x7e; r++)
		hev_w16(d, r, 0x0000);

	/* HEV1 bank: fixed-QP MBR bypass + history/aux scratch pointers */
	hev1_w16(d, HEV1_REG_MBR0, 0x0000);
	hev1_w16(d, HEV1_REG_MBR1, 0x0800);
	for (r = 0x02; r <= 0x0d; r++)
		hev1_w16(d, r, 0x0000);
	hev1_w16(d, HEV1_REG_HIST_WR_L, l->hist_wr & 0xffff);
	hev1_w16(d, HEV1_REG_HIST_WR_H, l->hist_wr >> 16);
	hev1_w16(d, HEV1_REG_HIST_RD_L, l->hist_rd & 0xffff);
	hev1_w16(d, HEV1_REG_HIST_RD_H, l->hist_rd >> 16);
	hev1_w16(d, HEV1_REG_AUX_L, l->aux & 0xffff);
	hev1_w16(d, HEV1_REG_AUX_H, l->aux >> 16);

	/* Latch bitstream output buffer start & end (16-byte units) */
	hev_w16(d, HEV_REG_OBUF_L, (obuf_start >> 4) & 0xffff);
	hev_w16(d, HEV_REG_OBUF_H, (obuf_start >> 20) & 0xffff);
	hev_w16(d, HEV_REG_OBUF_LATCH, 0x000f);

	hev_w16(d, HEV_REG_OBUF_L, (obuf_end >> 4) & 0xffff);
	hev_w16(d, HEV_REG_OBUF_H, ((obuf_end >> 20) & 0x3fff) | BIT(14));
	hev_w16(d, HEV_REG_OBUF_LATCH, 0x000f);

	/* Ensure all CPU writes to header/history/input are visible to MIU0 */
	mstar_flush_miu_pipe();

	/* Trigger hardware HEVC encode */
	hev_w16(d, HEV_REG_CTRL, 0x0003);
}

static u32 mhe_get_bsp_length(struct mso9385_mhe_ctx *ctx, u8 *dst_va)
{
	struct mso9385_mhe_dev *d = ctx->dev;
	u32 end_lo = hev_r16(d, HEV_REG_BSP_END_L) & 0xfff0;
	u32 end_hi = hev_r16(d, HEV_REG_BSP_END_H);
	u32 end_miu = (end_hi << 16) | end_lo;
	u32 base_len;
	u32 tail_off;
	int i;

	if (end_miu < ctx->curr_obuf_start ||
	    end_miu >= ctx->curr_dst_miu + ctx->curr_dst_size) {
		dev_err(d->dev, "bad BSP end_miu 0x%08x (start 0x%08x)\n",
			end_miu, ctx->curr_obuf_start);
		return 0;
	}

	base_len = (end_miu - ctx->curr_obuf_start) + 16;
	tail_off = end_miu - ctx->curr_dst_miu;

	/* Trim trailing hardware zero/0x01 padding inside final 16-byte burst */
	if (tail_off + 16 <= ctx->curr_dst_size) {
		const u8 *p = dst_va + tail_off;

		for (i = 0; i < 14; i++) {
			if (p[i] == 0x00 && p[i + 1] == 0x00 && p[i + 2] <= 0x01)
				return (end_miu - ctx->curr_obuf_start) + i;
		}
	}

	return base_len;
}

static irqreturn_t mhe_irq_handler(int irq, void *priv)
{
	struct mso9385_mhe_dev *d = priv;
	unsigned long flags;
	u16 stat;

	stat = hev_r16(d, HEV_REG_IRQ_STAT);
	if (!(stat & HEV_IRQ_FRAME_DONE))
		return IRQ_NONE;

	hev_w16(d, HEV_REG_IRQ_CLR, HEV_IRQ_FRAME_DONE);

	spin_lock_irqsave(&d->job_lock, flags);
	if (d->job_active && !d->job_done) {
		d->job_done = true;
		complete(&d->irq_done);
	}
	spin_unlock_irqrestore(&d->job_lock, flags);

	return IRQ_HANDLED;
}

static void mhe_job_work_fn(struct work_struct *work)
{
	struct mso9385_mhe_dev *d =
		container_of(work, struct mso9385_mhe_dev, job_work);
	struct mso9385_mhe_ctx *ctx;
	struct vb2_v4l2_buffer *src_vb, *dst_vb;
	enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;
	unsigned long deadline = jiffies + msecs_to_jiffies(MHE_TIMEOUT_MS);
	unsigned long flags;
	bool done = false;
	u32 total_bytes = 0;

	spin_lock_irqsave(&d->job_lock, flags);
	ctx = d->curr_ctx;
	spin_unlock_irqrestore(&d->job_lock, flags);
	if (!ctx)
		return;

	/* Wait for shared IRQ or poll HEV_REG_IRQ_STAT BIT(0) like utpa2k.ko */
	while (time_before(jiffies, deadline)) {
		if (try_wait_for_completion(&d->irq_done)) {
			done = true;
			break;
		}

		if (hev_r16(d, HEV_REG_IRQ_STAT) & HEV_IRQ_FRAME_DONE) {
			hev_w16(d, HEV_REG_IRQ_CLR, HEV_IRQ_FRAME_DONE);
			spin_lock_irqsave(&d->job_lock, flags);
			d->job_done = true;
			spin_unlock_irqrestore(&d->job_lock, flags);
			done = true;
			break;
		}
		usleep_range(200, 500);
	}

	if (done) {
		u8 *dst_va;
		u32 bsp_len;

		mstar_flush_miu_pipe();
		dst_vb = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
		dst_va = dst_vb ? vb2_plane_vaddr(&dst_vb->vb2_buf, 0) : NULL;
		if (dst_va) {
			bsp_len = mhe_get_bsp_length(ctx, dst_va);
			if (bsp_len > 0 &&
			    ctx->curr_hdr_len + bsp_len <= ctx->curr_dst_size) {
				total_bytes = ctx->curr_hdr_len + bsp_len;
				state = VB2_BUF_STATE_DONE;
			}
		}
		mhe_set_d2_mode(d, true, true);
	} else {
		dev_err(d->dev, "MHE encode timeout (stat=0x%04x, frame=%u)\n",
			hev_r16(d, HEV_REG_IRQ_STAT), ctx->frame_idx);
		hev_w16(d, HEV_REG_CTRL, 0x0000);
		mhe_set_d2_mode(d, true, true);
	}

	spin_lock_irqsave(&d->job_lock, flags);
	d->job_active = false;
	d->curr_ctx = NULL;
	spin_unlock_irqrestore(&d->job_lock, flags);

	src_vb = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst_vb = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (src_vb && dst_vb) {
		v4l2_m2m_buf_copy_metadata(src_vb, dst_vb, true);
		dst_vb->flags &= ~(V4L2_BUF_FLAG_KEYFRAME |
				   V4L2_BUF_FLAG_PFRAME);
		if (ctx->curr_is_idr)
			dst_vb->flags |= V4L2_BUF_FLAG_KEYFRAME;
		else
			dst_vb->flags |= V4L2_BUF_FLAG_PFRAME;
		if (v4l2_m2m_is_last_draining_src_buf(ctx->fh.m2m_ctx, src_vb)) {
			const struct v4l2_event eos_ev = {
				.type = V4L2_EVENT_EOS,
			};

			dst_vb->flags |= V4L2_BUF_FLAG_LAST;
			v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
			v4l2_event_queue_fh(&ctx->fh, &eos_ev);
		}
		src_vb->sequence = ctx->out_seq++;
		dst_vb->sequence = ctx->cap_seq++;
		vb2_set_plane_payload(&dst_vb->vb2_buf, 0, total_bytes);
		v4l2_m2m_buf_done(src_vb, state);
		v4l2_m2m_buf_done(dst_vb, state);
	}

	if (state == VB2_BUF_STATE_DONE) {
		mso9385_rc_update(&ctx->rc, ctx->gop_size,
				  ctx->curr_is_idr, total_bytes);
		ctx->frame_idx++;
		ctx->poc++;
	}

	v4l2_m2m_job_finish(d->m2m_dev, ctx->fh.m2m_ctx);
}

static void mhe_device_run(void *priv)
{
	struct mso9385_mhe_ctx *ctx = priv;
	struct mso9385_mhe_dev *d = ctx->dev;
	struct vb2_v4l2_buffer *src_vb, *dst_vb;
	dma_addr_t src_dma, dst_dma;
	u32 src_miu, dst_miu, cur_uv_miu;
	u8 *dst_va;
	u8 slice_hdr[64];
	u32 prefix_len = 0, slice_len, pad, aligned_hdr_len;
	u32 dst_size, qp, poc;
	unsigned long flags;
	bool is_idr;
	int ret;

	src_vb = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst_vb = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (!src_vb || !dst_vb)
		return;

	src_dma = vb2_dma_contig_plane_dma_addr(&src_vb->vb2_buf, 0) +
		  src_vb->vb2_buf.planes[0].data_offset;
	dst_dma = vb2_dma_contig_plane_dma_addr(&dst_vb->vb2_buf, 0);
	dst_va = vb2_plane_vaddr(&dst_vb->vb2_buf, 0);
	dst_size = vb2_plane_size(&dst_vb->vb2_buf, 0);

	if (!dst_va || dst_size < 4096)
		goto err_fail;

	ret = mhe_dma_to_miu0(d, src_dma, &src_miu);
	if (ret)
		goto err_fail;
	ret = mhe_dma_to_miu0(d, dst_dma, &dst_miu);
	if (ret)
		goto err_fail;
	if (ctx->src_pix.num_planes == 2) {
		dma_addr_t uv_dma = vb2_dma_contig_plane_dma_addr(&src_vb->vb2_buf, 1) +
				    src_vb->vb2_buf.planes[1].data_offset;

		ret = mhe_dma_to_miu0(d, uv_dma, &cur_uv_miu);
		if (ret)
			goto err_fail;
	} else {
		cur_uv_miu = src_miu + ctx->src_pix.plane_fmt[0].bytesperline *
				       ctx->src_pix.height;
	}

	is_idr = (ctx->frame_idx == 0) ||
		 (ctx->gop_size <= 1) ||
		 (ctx->frame_idx % ctx->gop_size == 0) ||
		 ctx->force_keyframe;
	ctx->force_keyframe = false;

	if (is_idr)
		ctx->poc = 0;

	poc = ctx->poc;
	qp = mso9385_rc_pick_qp(&ctx->rc,
				ctx->src_pix.width, ctx->src_pix.height,
				ctx->gop_size, is_idr,
				ctx->i_qp, ctx->p_qp, 106);
	ctx->curr_qp = qp;

	/* Emit VPS+SPS+PPS on frame 0 and optionally on every IDR */
	if (is_idr && (ctx->prepend_vps_sps_pps || ctx->frame_idx == 0))
		prefix_len = hevc_build_vps_sps_pps(ctx, dst_va, dst_size);

	slice_len = hevc_build_slice_header(slice_hdr, sizeof(slice_hdr),
					    is_idr, poc, qp);
	if (!slice_len)
		goto err_fail;

	pad = (16 - ((prefix_len + slice_len) & 15)) & 15;
	aligned_hdr_len = prefix_len + pad + slice_len;
	if (aligned_hdr_len + 1024 >= dst_size)
		goto err_fail;

	if (pad)
		memset(dst_va + prefix_len, 0, pad);
	memcpy(dst_va + prefix_len + pad, slice_hdr, slice_len);

	ctx->curr_hdr_len = aligned_hdr_len;
	ctx->curr_dst_miu = dst_miu;
	ctx->curr_obuf_start = dst_miu + aligned_hdr_len;
	ctx->curr_dst_size = dst_size;
	ctx->curr_is_idr = is_idr;

	spin_lock_irqsave(&d->job_lock, flags);
	reinit_completion(&d->irq_done);
	d->curr_ctx = ctx;
	d->job_active = true;
	d->job_done = false;
	spin_unlock_irqrestore(&d->job_lock, flags);

	mhe_program_and_fire(ctx, src_miu, cur_uv_miu,
			     ctx->curr_obuf_start, dst_miu + dst_size - 1,
			     is_idr, poc, qp);

	schedule_work(&d->job_work);
	return;

err_fail:
	src_vb = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst_vb = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (src_vb)
		v4l2_m2m_buf_done(src_vb, VB2_BUF_STATE_ERROR);
	if (dst_vb)
		v4l2_m2m_buf_done(dst_vb, VB2_BUF_STATE_ERROR);
	v4l2_m2m_job_finish(d->m2m_dev, ctx->fh.m2m_ctx);
}

static const struct v4l2_m2m_ops mhe_m2m_ops = {
	.device_run = mhe_device_run,
};

/* --------------------------------------------------------------------------
 * V4L2 Format & Selection Helpers
 * -------------------------------------------------------------------------- */

static void mhe_fill_src_fmt(struct v4l2_pix_format_mplane *pix, u32 w, u32 h)
{
	bool is_m = (pix->pixelformat == V4L2_PIX_FMT_NV12M);
	u32 colorspace = pix->colorspace ? pix->colorspace : V4L2_COLORSPACE_REC709;
	u8 ycbcr_enc = pix->ycbcr_enc;
	u8 quantization = pix->quantization;
	u8 xfer_func = pix->xfer_func;
	u32 stride_y = pix->plane_fmt[0].bytesperline;
	u32 stride_c = pix->plane_fmt[1].bytesperline;

	w = clamp_t(u32, ALIGN(w ? w : MHE_DEF_WIDTH, MHE_ALIGN),
		    MHE_MIN_WIDTH, MHE_MAX_WIDTH);
	h = clamp_t(u32, ALIGN(h ? h : MHE_DEF_HEIGHT, MHE_ALIGN),
		    MHE_MIN_HEIGHT, MHE_MAX_HEIGHT);
	/* STRIDE_C bit 15 is a mode flag, not part of the byte pitch. */
	stride_y = ALIGN(clamp_t(u32, stride_y, w, 0x7fe0), MHE_ALIGN);
	stride_c = is_m ? ALIGN(clamp_t(u32, stride_c, w, 0x7fe0), MHE_ALIGN) :
			  stride_y;

	memset(pix, 0, sizeof(*pix));
	pix->width = w;
	pix->height = h;
	pix->pixelformat = is_m ? V4L2_PIX_FMT_NV12M : V4L2_PIX_FMT_NV12;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = colorspace;
	pix->ycbcr_enc = ycbcr_enc;
	pix->quantization = quantization;
	pix->xfer_func = xfer_func;
	mso9385_vui_normalize(pix);
	if (is_m) {
		pix->num_planes = 2;
		pix->plane_fmt[0].bytesperline = stride_y;
		pix->plane_fmt[0].sizeimage = stride_y * h;
		pix->plane_fmt[1].bytesperline = stride_c;
		pix->plane_fmt[1].sizeimage = stride_c * h / 2;
	} else {
		pix->num_planes = 1;
		pix->plane_fmt[0].bytesperline = stride_y;
		pix->plane_fmt[0].sizeimage = stride_y * h * 3 / 2;
	}
}

static void mhe_fill_dst_fmt(struct v4l2_pix_format_mplane *pix,
			     u32 w, u32 h, u32 sizeimage)
{
	u32 colorspace = pix->colorspace ? pix->colorspace : V4L2_COLORSPACE_REC709;
	u8 ycbcr_enc = pix->ycbcr_enc;
	u8 quantization = pix->quantization;
	u8 xfer_func = pix->xfer_func;
	u32 sz;

	w = clamp_t(u32, ALIGN(w, MHE_ALIGN), MHE_MIN_WIDTH, MHE_MAX_WIDTH);
	h = clamp_t(u32, ALIGN(h, MHE_ALIGN), MHE_MIN_HEIGHT, MHE_MAX_HEIGHT);
	sz = clamp_t(u32, sizeimage, max_t(u32, SZ_512K, w * h), SZ_4M);

	memset(pix, 0, sizeof(*pix));
	pix->width = w;
	pix->height = h;
	pix->pixelformat = V4L2_PIX_FMT_HEVC;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = colorspace;
	pix->ycbcr_enc = ycbcr_enc;
	pix->quantization = quantization;
	pix->xfer_func = xfer_func;
	pix->num_planes = 1;
	pix->plane_fmt[0].bytesperline = 0;
	pix->plane_fmt[0].sizeimage = ALIGN(sz, 4096);
}

/* --------------------------------------------------------------------------
 * V4L2 IOCTLs
 * -------------------------------------------------------------------------- */

static int mhe_querycap(struct file *file, void *priv,
			struct v4l2_capability *cap)
{
	strscpy(cap->driver, MHE_NAME, sizeof(cap->driver));
	strscpy(cap->card, "MStar MSO9385 MHE HEVC Encoder", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:" MHE_NAME, sizeof(cap->bus_info));
	return 0;
}

static int mhe_enum_fmt_out(struct file *file, void *priv,
			    struct v4l2_fmtdesc *f)
{
	switch (f->index) {
	case 0:
		f->pixelformat = V4L2_PIX_FMT_NV12;
		return 0;
	case 1:
		f->pixelformat = V4L2_PIX_FMT_NV12M;
		return 0;
	default:
		return -EINVAL;
	}
}

static int mhe_enum_fmt_cap(struct file *file, void *priv,
			    struct v4l2_fmtdesc *f)
{
	if (f->index != 0)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_HEVC;
	f->flags = V4L2_FMT_FLAG_COMPRESSED;
	return 0;
}

static int mhe_enum_framesizes(struct file *file, void *priv,
			       struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index != 0)
		return -EINVAL;
	if (fsize->pixel_format != V4L2_PIX_FMT_NV12 &&
	    fsize->pixel_format != V4L2_PIX_FMT_NV12M &&
	    fsize->pixel_format != V4L2_PIX_FMT_HEVC)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = MHE_MIN_WIDTH;
	fsize->stepwise.max_width = MHE_MAX_WIDTH;
	fsize->stepwise.step_width = MHE_ALIGN;
	fsize->stepwise.min_height = MHE_MIN_HEIGHT;
	fsize->stepwise.max_height = MHE_MAX_HEIGHT;
	fsize->stepwise.step_height = MHE_ALIGN;
	return 0;
}

static int mhe_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mso9385_mhe_ctx *ctx = file_to_ctx(file);

	if (V4L2_TYPE_IS_OUTPUT(f->type))
		f->fmt.pix_mp = ctx->src_pix;
	else
		f->fmt.pix_mp = ctx->dst_pix;
	return 0;
}

static int mhe_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	mhe_fill_src_fmt(&f->fmt.pix_mp,
			 f->fmt.pix_mp.width, f->fmt.pix_mp.height);
	return 0;
}

static int mhe_try_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mso9385_mhe_ctx *ctx = file_to_ctx(file);

	mhe_fill_dst_fmt(&f->fmt.pix_mp,
			 ctx->src_pix.width, ctx->src_pix.height,
			 f->fmt.pix_mp.plane_fmt[0].sizeimage);
	return 0;
}

static int mhe_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mso9385_mhe_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	u32 raw_w = f->fmt.pix_mp.width ? f->fmt.pix_mp.width : MHE_DEF_WIDTH;
	u32 raw_h = f->fmt.pix_mp.height ? f->fmt.pix_mp.height : MHE_DEF_HEIGHT;
	u32 req_w = clamp_t(u32, raw_w, MHE_MIN_WIDTH, MHE_MAX_WIDTH) & ~1U;
	u32 req_h = clamp_t(u32, raw_h, MHE_MIN_HEIGHT, MHE_MAX_HEIGHT) & ~1U;

	if (vb2_is_busy(vq))
		return -EBUSY;

	mhe_fill_src_fmt(&f->fmt.pix_mp, req_w, req_h);
	ctx->src_pix = f->fmt.pix_mp;
	ctx->crop_w = req_w;
	ctx->crop_h = req_h;
	ctx->dst_pix.colorspace = ctx->src_pix.colorspace;
	ctx->dst_pix.ycbcr_enc = ctx->src_pix.ycbcr_enc;
	ctx->dst_pix.quantization = ctx->src_pix.quantization;
	ctx->dst_pix.xfer_func = ctx->src_pix.xfer_func;
	mhe_fill_dst_fmt(&ctx->dst_pix, ctx->src_pix.width, ctx->src_pix.height,
			 ctx->dst_pix.plane_fmt[0].sizeimage);
	return 0;
}

static int mhe_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mso9385_mhe_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);

	if (vb2_is_busy(vq))
		return -EBUSY;

	f->fmt.pix_mp.colorspace = ctx->src_pix.colorspace;
	f->fmt.pix_mp.ycbcr_enc = ctx->src_pix.ycbcr_enc;
	f->fmt.pix_mp.quantization = ctx->src_pix.quantization;
	f->fmt.pix_mp.xfer_func = ctx->src_pix.xfer_func;
	mhe_fill_dst_fmt(&f->fmt.pix_mp,
			 ctx->src_pix.width, ctx->src_pix.height,
			 f->fmt.pix_mp.plane_fmt[0].sizeimage);
	ctx->dst_pix = f->fmt.pix_mp;
	return 0;
}

static int mhe_g_parm(struct file *file, void *priv,
		      struct v4l2_streamparm *parm)
{
	struct mso9385_mhe_ctx *ctx = file_to_ctx(file);

	if (!V4L2_TYPE_IS_OUTPUT(parm->type))
		return -EINVAL;

	parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	parm->parm.output.timeperframe.numerator = ctx->rc.tpf_num;
	parm->parm.output.timeperframe.denominator = ctx->rc.tpf_den;
	return 0;
}

static int mhe_s_parm(struct file *file, void *priv,
		      struct v4l2_streamparm *parm)
{
	struct mso9385_mhe_ctx *ctx = file_to_ctx(file);
	struct v4l2_fract *tpf = &parm->parm.output.timeperframe;

	if (!V4L2_TYPE_IS_OUTPUT(parm->type))
		return -EINVAL;

	if (!tpf->numerator || !tpf->denominator) {
		tpf->numerator = 1;
		tpf->denominator = 30;
	} else {
		u64 fps = div64_u64(tpf->denominator, tpf->numerator);

		if (fps < 1) {
			tpf->numerator = 1;
			tpf->denominator = 1;
		} else if (fps > 120) {
			tpf->numerator = 1;
			tpf->denominator = 120;
		}
	}

	ctx->rc.tpf_num = tpf->numerator;
	ctx->rc.tpf_den = tpf->denominator;
	parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	return 0;
}

static int mhe_subscribe_event(struct v4l2_fh *fh,
			       const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	return v4l2_ctrl_subscribe_event(fh, sub);
}

static int mhe_encoder_cmd(struct file *file, void *priv,
			   struct v4l2_encoder_cmd *ec)
{
	struct mso9385_mhe_ctx *ctx = file_to_ctx(file);
	int ret;

	ret = v4l2_m2m_ioctl_encoder_cmd(file, priv, ec);
	if (ret)
		return ret;

	if (ec->cmd == V4L2_ENC_CMD_STOP && ctx->fh.m2m_ctx->has_stopped) {
		const struct v4l2_event eos_ev = {
			.type = V4L2_EVENT_EOS,
		};

		v4l2_event_queue_fh(&ctx->fh, &eos_ev);
	}

	return 0;
}

static int mhe_g_selection(struct file *file, void *priv,
			   struct v4l2_selection *s)
{
	struct mso9385_mhe_ctx *ctx = file_to_ctx(file);

	if (!V4L2_TYPE_IS_OUTPUT(s->type))
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->crop_w;
		s->r.height = ctx->crop_h;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->src_pix.width;
		s->r.height = ctx->src_pix.height;
		return 0;
	default:
		return -EINVAL;
	}
}

static int mhe_s_selection(struct file *file, void *priv,
			   struct v4l2_selection *s)
{
	struct mso9385_mhe_ctx *ctx = file_to_ctx(file);

	if (!V4L2_TYPE_IS_OUTPUT(s->type) || s->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;

	s->r.left = 0;
	s->r.top = 0;
	s->r.width = clamp_t(u32, s->r.width & ~1U,
			     MHE_MIN_WIDTH, ctx->src_pix.width);
	s->r.height = clamp_t(u32, s->r.height & ~1U,
			      MHE_MIN_HEIGHT, ctx->src_pix.height);
	ctx->crop_w = s->r.width;
	ctx->crop_h = s->r.height;
	return 0;
}

static const struct v4l2_ioctl_ops mhe_ioctl_ops = {
	.vidioc_querycap		= mhe_querycap,
	.vidioc_enum_fmt_vid_out	= mhe_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap	= mhe_enum_fmt_cap,
	.vidioc_enum_framesizes		= mhe_enum_framesizes,
	.vidioc_g_fmt_vid_out_mplane	= mhe_g_fmt,
	.vidioc_g_fmt_vid_cap_mplane	= mhe_g_fmt,
	.vidioc_try_fmt_vid_out_mplane	= mhe_try_fmt_out,
	.vidioc_try_fmt_vid_cap_mplane	= mhe_try_fmt_cap,
	.vidioc_s_fmt_vid_out_mplane	= mhe_s_fmt_out,
	.vidioc_s_fmt_vid_cap_mplane	= mhe_s_fmt_cap,
	.vidioc_g_selection		= mhe_g_selection,
	.vidioc_s_selection		= mhe_s_selection,
	.vidioc_g_parm			= mhe_g_parm,
	.vidioc_s_parm			= mhe_s_parm,
	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,
	.vidioc_try_encoder_cmd		= v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd		= mhe_encoder_cmd,
	.vidioc_subscribe_event		= mhe_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

/* --------------------------------------------------------------------------
 * V4L2 Controls
 * -------------------------------------------------------------------------- */

static int mhe_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct mso9385_mhe_ctx *ctx =
		container_of(ctrl->handler, struct mso9385_mhe_ctx, ctrl_hdl);

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP:
		ctx->i_qp = ctrl->val;
		return 0;
	case V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP:
		ctx->p_qp = ctrl->val;
		return 0;
	case V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP:
		ctx->rc.min_qp = ctrl->val;
		return 0;
	case V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP:
		ctx->rc.max_qp = ctrl->val;
		return 0;
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
		ctx->gop_size = ctrl->val;
		return 0;
	case V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE:
		ctx->rc.enable = !!ctrl->val;
		return 0;
	case V4L2_CID_MPEG_VIDEO_BITRATE_MODE:
		ctx->rc.mode = ctrl->val;
		return 0;
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		ctx->rc.bitrate = ctrl->val;
		return 0;
	case V4L2_CID_MPEG_VIDEO_BITRATE_PEAK:
		ctx->rc.bitrate_peak = ctrl->val;
		return 0;
	case V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR:
		ctx->prepend_vps_sps_pps = !!ctrl->val;
		return 0;
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		ctx->force_keyframe = true;
		return 0;
	case V4L2_CID_MPEG_VIDEO_HEVC_LEVEL: {
		static const u8 level_idc[] = {
			[V4L2_MPEG_VIDEO_HEVC_LEVEL_3_1] = 93,
			[V4L2_MPEG_VIDEO_HEVC_LEVEL_4] = 120,
			[V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1] = 123,
		};

		ctx->level_idc = level_idc[ctrl->val];
		return 0;
	}
	case V4L2_CID_MPEG_VIDEO_B_FRAMES:
	case V4L2_CID_MPEG_VIDEO_HEADER_MODE:
	case V4L2_CID_MPEG_VIDEO_HEVC_PROFILE:
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ctrl_ops mhe_ctrl_ops = {
	.s_ctrl = mhe_s_ctrl,
};

static int mhe_init_ctrls(struct mso9385_mhe_ctx *ctx)
{
	struct v4l2_ctrl_handler *hdl = &ctx->ctrl_hdl;

	v4l2_ctrl_handler_init(hdl, 15);
	v4l2_ctrl_new_std(hdl, &mhe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_HEVC_I_FRAME_QP, 1, 51, 1, 26);
	v4l2_ctrl_new_std(hdl, &mhe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_HEVC_P_FRAME_QP, 1, 51, 1, 28);
	v4l2_ctrl_new_std(hdl, &mhe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_HEVC_MIN_QP, 1, 51, 1, 10);
	v4l2_ctrl_new_std(hdl, &mhe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_HEVC_MAX_QP, 1, 51, 1, 51);
	v4l2_ctrl_new_std(hdl, &mhe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_GOP_SIZE, 1, 300, 1, 30);
	v4l2_ctrl_new_std(hdl, &mhe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_B_FRAMES, 0, 0, 1, 0);
	v4l2_ctrl_new_std(hdl, &mhe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 0, 1, 1, 1);
	v4l2_ctrl_new_std_menu(hdl, &mhe_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
			       V4L2_MPEG_VIDEO_BITRATE_MODE_CQ,
			       0, V4L2_MPEG_VIDEO_BITRATE_MODE_CBR);
	v4l2_ctrl_new_std(hdl, &mhe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_BITRATE,
			  64000, 50000000, 1000, 2000000);
	v4l2_ctrl_new_std(hdl, &mhe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_BITRATE_PEAK,
			  64000, 60000000, 1000, 3000000);
	v4l2_ctrl_new_std(hdl, &mhe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR, 0, 1, 1, 1);
	v4l2_ctrl_new_std(hdl, &mhe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0, 0, 0, 0);
	v4l2_ctrl_new_std_menu(hdl, &mhe_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_HEADER_MODE,
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME,
			       0, V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME);
	v4l2_ctrl_new_std_menu(hdl, &mhe_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_HEVC_PROFILE,
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN,
			       ~BIT(V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN),
			       V4L2_MPEG_VIDEO_HEVC_PROFILE_MAIN);
	/* Keep automatic level selection unless userspace raises the floor. */
	ctx->level_ctrl = v4l2_ctrl_new_std_menu(hdl, &mhe_ctrl_ops,
		V4L2_CID_MPEG_VIDEO_HEVC_LEVEL, V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1,
		~(BIT(V4L2_MPEG_VIDEO_HEVC_LEVEL_3_1) |
		  BIT(V4L2_MPEG_VIDEO_HEVC_LEVEL_4) |
		  BIT(V4L2_MPEG_VIDEO_HEVC_LEVEL_4_1)),
		V4L2_MPEG_VIDEO_HEVC_LEVEL_3_1);

	if (hdl->error)
		return hdl->error;

	ctx->fh.ctrl_handler = hdl;
	return v4l2_ctrl_handler_setup(hdl);
}

/* --------------------------------------------------------------------------
 * Videobuf2 Queue Operations
 * -------------------------------------------------------------------------- */

static int mhe_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			   unsigned int *nplanes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct mso9385_mhe_ctx *ctx = vb2_get_drv_priv(vq);
	const struct v4l2_pix_format_mplane *pix =
		V4L2_TYPE_IS_OUTPUT(vq->type) ? &ctx->src_pix : &ctx->dst_pix;
	unsigned int i;

	if (*nbuffers < 1)
		*nbuffers = 1;
	if (*nbuffers > 8)
		*nbuffers = 8;

	if (*nplanes) {
		if (*nplanes != pix->num_planes)
			return -EINVAL;
		for (i = 0; i < pix->num_planes; i++) {
			if (sizes[i] < pix->plane_fmt[i].sizeimage)
				return -EINVAL;
		}
		return 0;
	}

	*nplanes = pix->num_planes;
	for (i = 0; i < pix->num_planes; i++)
		sizes[i] = pix->plane_fmt[i].sizeimage;
	return 0;
}

static int mhe_buf_prepare(struct vb2_buffer *vb)
{
	struct mso9385_mhe_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	const struct v4l2_pix_format_mplane *pix =
		V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) ?
		&ctx->src_pix : &ctx->dst_pix;
	unsigned int i;

	for (i = 0; i < pix->num_planes; i++) {
		u32 offset = V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) ?
			     vb->planes[i].data_offset : 0;

		if (offset > vb2_plane_size(vb, i) ||
		    pix->plane_fmt[i].sizeimage > vb2_plane_size(vb, i) - offset)
			return -EINVAL;
		if (V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
			vb2_set_plane_payload(vb, i,
					      offset + pix->plane_fmt[i].sizeimage);
		else
			vb2_set_plane_payload(vb, i, 0);
	}
	return 0;
}

static void mhe_buf_queue(struct vb2_buffer *vb)
{
	struct mso9385_mhe_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	if (!V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) &&
	    v4l2_m2m_dst_buf_is_last(ctx->fh.m2m_ctx)) {
		const struct v4l2_event eos_ev = {
			.type = V4L2_EVENT_EOS,
		};

		vb2_set_plane_payload(vb, 0, 0);
		v4l2_m2m_last_buffer_done(ctx->fh.m2m_ctx,
					  to_vb2_v4l2_buffer(vb));
		v4l2_event_queue_fh(&ctx->fh, &eos_ev);
		return;
	}

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static int mhe_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct mso9385_mhe_ctx *ctx = vb2_get_drv_priv(vq);
	int ret;

	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, vq);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		ctx->frame_idx = 0;
		ctx->poc = 0;
		ctx->out_seq = 0;
		mso9385_rc_reset(&ctx->rc);
	} else {
		ctx->cap_seq = 0;
	}

	ret = mhe_alloc_scratch_pool(ctx);
	if (ret) {
		struct vb2_v4l2_buffer *vb;

		while ((vb = V4L2_TYPE_IS_OUTPUT(vq->type) ?
			v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
			v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)) != NULL)
			v4l2_m2m_buf_done(vb, VB2_BUF_STATE_QUEUED);
		return ret;
	}
	if (V4L2_TYPE_IS_OUTPUT(vq->type))
		v4l2_ctrl_grab(ctx->level_ctrl, true);

	return 0;
}

static void mhe_stop_streaming(struct vb2_queue *vq)
{
	struct mso9385_mhe_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vb;

	flush_work(&ctx->dev->job_work);

	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, vq);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		while ((vb = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)) != NULL)
			v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
		v4l2_ctrl_grab(ctx->level_ctrl, false);
		mhe_free_scratch_pool(ctx);
	} else {
		while ((vb = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)) != NULL)
			v4l2_m2m_buf_done(vb, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops mhe_vb2_ops = {
	.queue_setup		= mhe_queue_setup,
	.buf_prepare		= mhe_buf_prepare,
	.buf_queue		= mhe_buf_queue,
	.start_streaming	= mhe_start_streaming,
	.stop_streaming		= mhe_stop_streaming,
};

static int mhe_queue_init(void *priv, struct vb2_queue *src_vq,
			  struct vb2_queue *dst_vq)
{
	struct mso9385_mhe_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &mhe_vb2_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->dev->dev_mutex;
	src_vq->dev = ctx->dev->dev;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &mhe_vb2_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->dev->dev_mutex;
	dst_vq->dev = ctx->dev->dev;
	return vb2_queue_init(dst_vq);
}

/* --------------------------------------------------------------------------
 * V4L2 File Operations
 * -------------------------------------------------------------------------- */

static int mhe_open(struct file *file)
{
	struct mso9385_mhe_dev *d = video_drvdata(file);
	struct mso9385_mhe_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = d;
	ctx->rc.tpf_num = 1;
	ctx->rc.tpf_den = 30;
	mhe_fill_src_fmt(&ctx->src_pix, MHE_DEF_WIDTH, MHE_DEF_HEIGHT);
	ctx->crop_w = MHE_DEF_WIDTH;
	ctx->crop_h = MHE_DEF_HEIGHT;
	mhe_fill_dst_fmt(&ctx->dst_pix, ctx->src_pix.width,
			 ctx->src_pix.height, 0);

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ret = mhe_init_ctrls(ctx);
	if (ret)
		goto err_fh;

	if (mutex_lock_interruptible(&d->dev_mutex)) {
		ret = -ERESTARTSYS;
		goto err_ctrl;
	}

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(d->m2m_dev, ctx, mhe_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		mutex_unlock(&d->dev_mutex);
		goto err_ctrl;
	}

	v4l2_fh_add(&ctx->fh, file);
	mutex_unlock(&d->dev_mutex);
	return 0;

err_ctrl:
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
err_fh:
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int mhe_release(struct file *file)
{
	struct mso9385_mhe_dev *d = video_drvdata(file);
	struct mso9385_mhe_ctx *ctx = file_to_ctx(file);

	mutex_lock(&d->dev_mutex);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mhe_free_scratch_pool(ctx);
	mutex_unlock(&d->dev_mutex);

	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations mhe_fops = {
	.owner = THIS_MODULE,
	.open = mhe_open,
	.release = mhe_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

/* --------------------------------------------------------------------------
 * Platform Driver Probe / Remove
 * -------------------------------------------------------------------------- */

static void __iomem *mhe_ioremap_byname(struct platform_device *pdev,
					const char *name, bool exclusive)
{
	struct resource *res;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res)
		return ERR_PTR(-ENODEV);
	if (exclusive)
		return devm_ioremap_resource(&pdev->dev, res);
	return devm_ioremap(&pdev->dev, res->start, resource_size(res)) ?:
		ERR_PTR(-ENOMEM);
}

static int mso9385_mhe_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mso9385_mhe_dev *d;
	int ret;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;

	d->dev = dev;
	mutex_init(&d->dev_mutex);
	spin_lock_init(&d->job_lock);
	init_completion(&d->irq_done);
	INIT_WORK(&d->job_work, mhe_job_work_fn);

	d->hev_base = mhe_ioremap_byname(pdev, "hev", true);
	if (IS_ERR(d->hev_base))
		return PTR_ERR(d->hev_base);

	d->mhe_base = mhe_ioremap_byname(pdev, "mhe", true);
	if (IS_ERR(d->mhe_base))
		return PTR_ERR(d->mhe_base);

	d->hev1_base = mhe_ioremap_byname(pdev, "hev1", true);
	if (IS_ERR(d->hev1_base))
		return PTR_ERR(d->hev1_base);

	d->clkgen_base = mhe_ioremap_byname(pdev, "clkgen", false);
	if (IS_ERR(d->clkgen_base))
		return PTR_ERR(d->clkgen_base);

	d->venc_base = mhe_ioremap_byname(pdev, "venc", false);
	if (IS_ERR(d->venc_base))
		return PTR_ERR(d->venc_base);

	d->pws_base = mhe_ioremap_byname(pdev, "pws", false);
	if (IS_ERR(d->pws_base))
		return PTR_ERR(d->pws_base);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ret = of_reserved_mem_device_init(dev);
	if (ret && ret != -ENODEV)
		return ret;

	d->irq = platform_get_irq_optional(pdev, 0);

	mhe_hw_power(d, true);

	if (d->irq > 0) {
		ret = devm_request_irq(dev, d->irq, mhe_irq_handler,
				       IRQF_SHARED, MHE_NAME, d);
		if (ret)
			goto err_pwr;
	}

	ret = v4l2_device_register(dev, &d->v4l2_dev);
	if (ret)
		goto err_pwr;

	d->m2m_dev = v4l2_m2m_init(&mhe_m2m_ops);
	if (IS_ERR(d->m2m_dev)) {
		ret = PTR_ERR(d->m2m_dev);
		goto err_v4l2;
	}

	strscpy(d->vfd.name, MHE_NAME, sizeof(d->vfd.name));
	d->vfd.fops = &mhe_fops;
	d->vfd.ioctl_ops = &mhe_ioctl_ops;
	d->vfd.minor = -1;
	d->vfd.release = video_device_release_empty;
	d->vfd.lock = &d->dev_mutex;
	d->vfd.v4l2_dev = &d->v4l2_dev;
	d->vfd.vfl_dir = VFL_DIR_M2M;
	d->vfd.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	video_set_drvdata(&d->vfd, d);

	ret = video_register_device(&d->vfd, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;

	platform_set_drvdata(pdev, d);
	dev_info(dev, "registered /dev/video%d (MHE HEVC encoder, irq %d)\n",
		 d->vfd.num, d->irq);
	return 0;

err_m2m:
	v4l2_m2m_release(d->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&d->v4l2_dev);
err_pwr:
	mhe_hw_power(d, false);
	of_reserved_mem_device_release(dev);
	return ret;
}

static void mso9385_mhe_remove(struct platform_device *pdev)
{
	struct mso9385_mhe_dev *d = platform_get_drvdata(pdev);

	cancel_work_sync(&d->job_work);
	video_unregister_device(&d->vfd);
	v4l2_m2m_release(d->m2m_dev);
	v4l2_device_unregister(&d->v4l2_dev);
	hev_w16(d, HEV_REG_CTRL, 0x0000);
	mhe_hw_power(d, false);
	of_reserved_mem_device_release(d->dev);
}

static const struct of_device_id mso9385_mhe_dt_ids[] = {
	{ .compatible = "mstar,mso9385-mhe" },
	{ }
};
MODULE_DEVICE_TABLE(of, mso9385_mhe_dt_ids);

static struct platform_driver mso9385_mhe_driver = {
	.probe = mso9385_mhe_probe,
	.remove = mso9385_mhe_remove,
	.driver = {
		.name = MHE_NAME,
		.of_match_table = mso9385_mhe_dt_ids,
	},
};
module_platform_driver(mso9385_mhe_driver);

MODULE_AUTHOR("CM311-3 Linux 6.18 Port");
MODULE_DESCRIPTION("MStar MSO9385 MHE HEVC V4L2 M2M Video Encoder Driver");
MODULE_LICENSE("GPL");
