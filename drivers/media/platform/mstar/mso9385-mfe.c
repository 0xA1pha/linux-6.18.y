// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 (C2P) MFE Hardware H.264 (AVC) V4L2 M2M Video Encoder Driver
 *
 * Pure register-driven hardware encoder (zero firmware) supporting linear
 * NV12/NV21 and packed YUYV/YVYU -> H.264 Annex-B Baseline and Main profiles
 * up to 1920x1088 via MFE Bank 0 (0x1f222000) and Bank 1 (0x1f222200).
 */

#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-direct.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/timer.h>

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

#define MFE_NAME		"mso9385-mfe"
#define MIU0_CPU_OFFSET		0x20000000ULL
#define MIU0_MAX_BUS_ADDR	0x40000000ULL

#define MFE_MIN_WIDTH		64
#define MFE_MIN_HEIGHT		64
#define MFE_MAX_WIDTH		1920
#define MFE_MAX_HEIGHT		1088
#define MFE_DEF_WIDTH		1280
#define MFE_DEF_HEIGHT		720
#define MFE_TIMEOUT_MS		2000

/* MFE Bank 0 register indices (offset = idx * 4 from 0x1f222000) */
#define MFE_REG_CTRL		0x00
#define MFE_REG_PIC_WIDTH	0x01
#define MFE_REG_PIC_HEIGHT	0x02
#define MFE_REG_MODE		0x03
#define MFE_MODE_CABAC		BIT(13)
#define MFE_REG_ER_BS		0x04
#define MFE_REG_CONF5		0x05
#define MFE_REG_CUR_Y_L		0x06
#define MFE_REG_CUR_Y_H		0x07
#define MFE_REG_CUR_UV_L	0x08
#define MFE_REG_CUR_UV_H	0x09
#define MFE_REG_REF_Y0_L	0x0a
#define MFE_REG_REF_Y0_H	0x0b
#define MFE_REG_REF_Y1_L	0x0c
#define MFE_REG_REF_Y1_H	0x0d
#define MFE_REG_REF_UV0_L	0x0e
#define MFE_REG_REF_UV0_H	0x0f
#define MFE_REG_REF_UV1_L	0x10
#define MFE_REG_REF_UV1_H	0x11
#define MFE_REG_REC_Y_L		0x12
#define MFE_REG_REC_Y_H		0x13
#define MFE_REG_REC_UV_L	0x14
#define MFE_REG_REC_UV_H	0x15
#define MFE_REG_CLKGATE		0x16
#define MFE_REG_MIU_CFG		0x17
#define MFE_REG_JPE_MODE	0x18
#define MFE_REG_CONF19		0x19
#define MFE_REG_CONF1A		0x1a
#define MFE_REG_CONF1B		0x1b
#define MFE_REG_IRQ_MASK	0x1c
#define MFE_REG_IRQ_CLR		0x1d
#define MFE_REG_IRQ_STAT	0x1e
#define MFE_REG_ME_PART		0x20
#define MFE_REG_ME_CTRL		0x21
#define MFE_REG_ME_DEPTH	0x22
#define MFE_REG_ME_MVX		0x23
#define MFE_REG_ME_MVY		0x24
#define MFE_REG_FME_CTRL	0x25
#define MFE_REG_MBR_MBBITS	0x26
#define MFE_REG_MBR_QSTEP	0x27
#define MFE_REG_QP_OFFSET	0x29
#define MFE_REG_QP_MINMAX	0x2a
#define MFE_REG_IEAP		0x2b
#define MFE_REG_LAST_ZIGZAG	0x2c
#define MFE_REG_CONF2D		0x2d
#define MFE_REG_CONF2F		0x2f
#define MFE_REG_CONF30		0x30
#define MFE_REG_CONF31		0x31
#define MFE_REG_CONF32		0x32
#define MFE_REG_CONF37		0x37
#define MFE_REG_CONF38		0x38
#define MFE_REG_H264_SLICE0	0x39
#define MFE_REG_H264_SLICE1	0x3a
#define MFE_REG_OBUF_SET	0x3b
#define MFE_REG_OBUF_L		0x3c
#define MFE_REG_OBUF_H		0x3d
#define MFE_REG_OBUF_UPD	0x3e
#define MFE_REG_OBUF_CTL	0x3f
#define MFE_REG_BS_LEN_L	0x42
#define MFE_REG_BS_LEN_H	0x43
#define MFE_REG_FDC_BS		0x46
#define MFE_REG_FDC_LEN		0x47
#define MFE_REG_FDC_ACK		0x48
#define MFE_REG_GN_L		0x4c
#define MFE_REG_GN_H		0x4d
#define MFE_REG_GN_CTL		0x4f
#define MFE_REG_CONF51		0x51
#define MFE_REG_CONF55		0x55
#define MFE_REG_CONF68		0x68
#define MFE_REG_CONF6B		0x6b
#define MFE_REG_CONF6C		0x6c
#define MFE_REG_CONF6D		0x6d
#define MFE_REG_QSTEP_MIN	0x6e
#define MFE_REG_QSTEP_MAX	0x6f
#define MFE_REG_CRC_MODE	0x73
#define MFE_REG_CONF7D		0x7d
#define MFE_REG_CONF7F		0x7f

/* MFE Bank 1 register indices (offset = idx * 4 from 0x1f222200) */
#define MFE_B1_REG_0B		0x0b
#define MFE_B1_REG_PACKED_L	0x12
#define MFE_B1_REG_PACKED_H	0x13
#define MFE_B1_REG_CABAC_BINS_L	0x30
#define MFE_B1_REG_CABAC_BINS_H	0x31
#define MFE_B1_REG_CABAC_BITS_L	0x32
#define MFE_B1_REG_CABAC_BITS_H	0x33
#define MFE_B1_REG_36		0x36
#define MFE_B1_REG_YUYV_CFG	0x52
#define MFE_B1_REG_NV12_CFG	0x56

/* IRQ status bits (MFE_REG_IRQ_STAT / MFE_REG_IRQ_CLR) */
#define MFE_IRQ_FRAME_DONE	BIT(0)
#define MFE_IRQ_BS_FULL		BIT(1)
#define MFE_IRQ_ERRORS		(BIT(2) | BIT(3) | BIT(4) | BIT(5))

struct mfe_fmt {
	u32 fourcc;
	u16 packed_cfg;
	u16 loader_cfg;
	u8 num_planes;
	u8 bytes_per_pixel;
};

/* OutputSwCfg1_H264: bank 1 0x52 packed order, 0x56 linear UV order. */
static const struct mfe_fmt mfe_formats[] = {
	{ V4L2_PIX_FMT_NV12,  0, 0x0009, 1, 1 },
	{ V4L2_PIX_FMT_NV12M, 0, 0x0009, 2, 1 },
	{ V4L2_PIX_FMT_NV21,  0, 0x0019, 1, 1 },
	{ V4L2_PIX_FMT_NV21M, 0, 0x0019, 2, 1 },
	{ V4L2_PIX_FMT_YUYV,  0x0002, 0, 1, 2 },
	{ V4L2_PIX_FMT_YVYU,  0x0012, 0, 1, 2 },
};

static const struct mfe_fmt *mfe_find_format(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mfe_formats); i++)
		if (mfe_formats[i].fourcc == fourcc)
			return &mfe_formats[i];
	return NULL;
}

struct mfe_dma_buf {
	void *va;
	dma_addr_t dma;
	size_t size;
};

struct mso9385_mfe_dev {
	struct device *dev;
	struct v4l2_device v4l2_dev;
	struct v4l2_m2m_dev *m2m_dev;
	struct video_device vfd;

	void __iomem *mfe0_base;
	void __iomem *mfe1_base;
	void __iomem *clkgen_base;
	void __iomem *sram_pwr_base;
	void __iomem *pws_base;
	int irq;

	struct mutex dev_mutex;
	spinlock_t irq_lock;
	struct timer_list watchdog;
	struct mso9385_mfe_ctx *curr_ctx;
};

struct mso9385_mfe_ctx {
	struct v4l2_fh fh;
	struct mso9385_mfe_dev *dev;
	struct v4l2_ctrl_handler ctrl_hdl;

	struct v4l2_pix_format_mplane src_pix;
	struct v4l2_pix_format_mplane dst_pix;
	u32 crop_w;
	u32 crop_h;

	/* Encoder controls */
	u32 i_qp;
	u32 p_qp;
	struct v4l2_ctrl *profile_ctrls[2];
	struct v4l2_ctrl *loop_filter_ctrls[3];
	bool main_profile;
	bool cabac;
	u8 loop_filter_mode;
	s8 loop_filter_alpha;
	s8 loop_filter_beta;
	u32 gop_size;
	struct v4l2_ctrl *level_ctrl;
	u8 level_idc;
	bool prepend_spspps;
	bool force_keyframe;
	struct mso9385_rc rc;

	/* Per-stream state */
	u32 frame_idx;
	u32 frame_num;
	u32 idr_pic_id;
	u32 cap_seq;
	u32 out_seq;
	int ref_idx;
	bool bufs_allocated;
	u32 scratch_w;
	u32 scratch_h;

	/* Internal hardware scratch buffers in MIU0 CMA */
	struct mfe_dma_buf ref_y[2];
	struct mfe_dma_buf ref_uv[2];
	struct mfe_dma_buf gn_buf;

	/* Current job metadata */
	u32 curr_hdr_len;
	u32 curr_qp;
	bool curr_is_idr;
};

static inline struct mso9385_mfe_ctx *file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct mso9385_mfe_ctx, fh);
}

static inline u16 mfe0_r16(struct mso9385_mfe_dev *d, u32 reg)
{
	return readw(d->mfe0_base + reg * 4);
}

static inline void mfe0_w16(struct mso9385_mfe_dev *d, u32 reg, u16 val)
{
	writew(val, d->mfe0_base + reg * 4);
}

static inline void mfe1_w16(struct mso9385_mfe_dev *d, u32 reg, u16 val)
{
	writew(val, d->mfe1_base + reg * 4);
}

static int mfe_dma_to_miu0(struct mso9385_mfe_dev *d, dma_addr_t dma, u32 *miu)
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
 * Compact H.264 Bitstream Writer (SPS / PPS / Slice Header for FDC)
 * -------------------------------------------------------------------------- */

struct h264_bs {
	u8 buf[128];
	u32 bitpos;
};

static void bs_init(struct h264_bs *bs)
{
	memset(bs, 0, sizeof(*bs));
}

static void bs_write_bits(struct h264_bs *bs, u32 val, int nbits)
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

static void bs_write_ue(struct h264_bs *bs, u32 val)
{
	u32 code = val + 1;
	int zeros = fls(code) - 1;

	bs_write_bits(bs, 0, zeros);
	bs_write_bits(bs, code, zeros + 1);
}

static void bs_write_se(struct h264_bs *bs, s32 val)
{
	u32 mapped = (val <= 0) ? (u32)(-2 * val) : (u32)(2 * val - 1);

	bs_write_ue(bs, mapped);
}

static void bs_rbsp_trailing(struct h264_bs *bs)
{
	bs_write_bits(bs, 1, 1);
	while (bs->bitpos & 7)
		bs_write_bits(bs, 0, 1);
}

/* Wrap RBSP bytes into Annex-B NALU with 4-byte start code and EBSP escaping */
static u32 h264_wrap_nalu(u8 *dst, u32 dst_max, u8 nal_hdr,
			  const u8 *rbsp, u32 rbsp_len)
{
	u32 pos = 0, i;
	int zeros = 0;

	if (dst_max < 5)
		return 0;

	dst[pos++] = 0x00;
	dst[pos++] = 0x00;
	dst[pos++] = 0x00;
	dst[pos++] = 0x01;
	dst[pos++] = nal_hdr;

	for (i = 0; i < rbsp_len && pos + 2 <= dst_max; i++) {
		u8 b = rbsp[i];

		if (zeros == 2 && b <= 0x03) {
			dst[pos++] = 0x03;
			zeros = 0;
		}
		dst[pos++] = b;
		zeros = (b == 0) ? (zeros + 1) : 0;
	}
	return pos;
}

static u32 h264_build_sps_pps(struct mso9385_mfe_ctx *ctx, u8 *dst, u32 dst_max)
{
	struct mso9385_vui_color color = mso9385_vui_color(&ctx->src_pix);
	struct h264_bs bs;
	u32 mb_w = ctx->src_pix.width >> 4;
	u32 mb_h = ctx->src_pix.height >> 4;
	u32 crop_r = (ctx->src_pix.width > ctx->crop_w) ?
		     (ctx->src_pix.width - ctx->crop_w) / 2 : 0;
	u32 crop_b = (ctx->src_pix.height > ctx->crop_h) ?
		     (ctx->src_pix.height - ctx->crop_h) / 2 : 0;
	bool has_crop = (crop_r > 0 || crop_b > 0);
	u32 sps_len, pps_len, total, pad;
	u32 fps_num = ctx->rc.tpf_den ? ctx->rc.tpf_den : 30;
	u32 fps_den = ctx->rc.tpf_num ? ctx->rc.tpf_num : 1;
	u64 mb_per_sec = div64_u64((u64)mb_w * mb_h * fps_num, fps_den);
	u8 level_idc = 40;
	u8 tmp[128];

	if (mb_w * mb_h <= 3600 && mb_per_sec <= 108000)
		level_idc = 31;
	else if (mb_per_sec > 245760)
		level_idc = 42;
	level_idc = max(level_idc, ctx->level_idc);

	/* Main permits CABAC; the Baseline stream also conforms to Main. */
	bs_init(&bs);
	bs_write_bits(&bs, ctx->main_profile ? 77 : 66, 8);
	bs_write_bits(&bs, ctx->main_profile ? 0x40 : 0xc0, 8);
	bs_write_bits(&bs, level_idc, 8); /* level_idc */
	bs_write_ue(&bs, 0);		/* seq_parameter_set_id */
	bs_write_ue(&bs, 2);		/* log2_max_frame_num_minus4 (6-bit frame_num) */
	bs_write_ue(&bs, 2);		/* pic_order_cnt_type = 2 (no POC in slice hdr) */
	bs_write_ue(&bs, 1);		/* max_num_ref_frames = 1 */
	bs_write_bits(&bs, 0, 1);	/* gaps_in_frame_num_value_allowed_flag */
	bs_write_ue(&bs, mb_w - 1);	/* pic_width_in_mbs_minus1 */
	bs_write_ue(&bs, mb_h - 1);	/* pic_height_in_map_units_minus1 */
	bs_write_bits(&bs, 1, 1);	/* frame_mbs_only_flag = 1 (progressive) */
	bs_write_bits(&bs, 1, 1);	/* direct_8x8_inference_flag = 1 */
	bs_write_bits(&bs, has_crop ? 1 : 0, 1);
	if (has_crop) {
		bs_write_ue(&bs, 0);
		bs_write_ue(&bs, crop_r);
		bs_write_ue(&bs, 0);
		bs_write_ue(&bs, crop_b);
	}
	bs_write_bits(&bs, 1, 1);	/* vui_parameters_present_flag */
	bs_write_bits(&bs, 0, 2);	/* aspect ratio and overscan absent */
	bs_write_bits(&bs, 1, 1);	/* video_signal_type_present_flag */
	bs_write_bits(&bs, 5, 3);	/* video_format unspecified */
	bs_write_bits(&bs, color.full_range, 1);
	bs_write_bits(&bs, 1, 1);	/* colour_description_present_flag */
	bs_write_bits(&bs, color.primaries, 8);
	bs_write_bits(&bs, color.transfer, 8);
	bs_write_bits(&bs, color.matrix, 8);
	/* Chroma location, timing, HRD, pic struct and restrictions absent. */
	bs_write_bits(&bs, 0, 6);
	bs_rbsp_trailing(&bs);
	sps_len = h264_wrap_nalu(tmp, sizeof(tmp), 0x67, bs.buf, bs.bitpos >> 3);

	/* Build PPS RBSP with deblocking filter control present. */
	bs_init(&bs);
	bs_write_ue(&bs, 0);		/* pic_parameter_set_id */
	bs_write_ue(&bs, 0);		/* seq_parameter_set_id */
	bs_write_bits(&bs, ctx->cabac, 1);	/* entropy_coding_mode_flag */
	bs_write_bits(&bs, 0, 1);	/* bottom_field_pic_order_in_frame_present */
	bs_write_ue(&bs, 0);		/* num_slice_groups_minus1 */
	bs_write_ue(&bs, 0);		/* num_ref_idx_l0_default_active_minus1 */
	bs_write_ue(&bs, 0);		/* num_ref_idx_l1_default_active_minus1 */
	bs_write_bits(&bs, 0, 1);	/* weighted_pred_flag */
	bs_write_bits(&bs, 0, 2);	/* weighted_bipred_idc */
	bs_write_se(&bs, 0);		/* pic_init_qp_minus26 */
	bs_write_se(&bs, 0);		/* pic_init_qs_minus26 */
	bs_write_se(&bs, 0);		/* chroma_qp_index_offset */
	bs_write_bits(&bs, 1, 1);	/* deblocking_filter_control_present_flag */
	bs_write_bits(&bs, 0, 1);	/* constrained_intra_pred_flag */
	bs_write_bits(&bs, 0, 1);	/* redundant_pic_cnt_present_flag */
	bs_rbsp_trailing(&bs);
	pps_len = h264_wrap_nalu(tmp + sps_len, sizeof(tmp) - sps_len,
				 0x68, bs.buf, bs.bitpos >> 3);

	total = sps_len + pps_len;
	/*
	 * Pad with Annex-B trailing zero_bytes after PPS (= leading_zero_8bits
	 * before the hardware IDR slice start code) so byte 0 always starts
	 * cleanly with 00 00 00 01 67 while hardware slice starts 8-byte aligned.
	 */
	pad = (8 - (total & 7)) & 7;
	if (total + pad > dst_max)
		return 0;

	memcpy(dst, tmp, total);
	memset(dst + total, 0, pad);
	return total + pad;
}

/*
 * Build Annex-B slice header (00 00 00 01 <nal_hdr> <slice_header_bits>)
 * with exact bit count for MFE's FDC bitstream packer.
 * For CAVLC the hardware starts the first macroblock at the next bit.
 * CABAC starts at a byte boundary after cabac_alignment_one_bit padding.
 */
static u32 h264_build_slice_header_fdc(struct mso9385_mfe_ctx *ctx,
				       bool is_idr, u32 qp,
				       u8 *out_bytes, u32 *out_total_bits)
{
	struct h264_bs bs;
	u32 full_bytes, rem_bits, i, pos = 0;
	int zeros = 0;

	bs_init(&bs);
	bs_write_ue(&bs, 0);			/* first_mb_in_slice */
	bs_write_ue(&bs, is_idr ? 2 : 0);	/* slice_type: I=2, P=0 */
	bs_write_ue(&bs, 0);			/* pic_parameter_set_id */
	bs_write_bits(&bs, ctx->frame_num & 0x3f, 6); /* frame_num (6 bits) */
	if (is_idr) {
		bs_write_ue(&bs, ctx->idr_pic_id & 1);
	} else {
		bs_write_bits(&bs, 0, 1);	/* num_ref_idx_active_override_flag */
		bs_write_bits(&bs, 0, 1);	/* ref_pic_list_modification_flag_l0 */
	}
	/* dec_ref_pic_marking */
	if (is_idr) {
		bs_write_bits(&bs, 0, 1);	/* no_output_of_prior_pics_flag */
		bs_write_bits(&bs, 0, 1);	/* long_term_reference_flag */
	} else {
		bs_write_bits(&bs, 0, 1);	/* adaptive_ref_pic_marking_mode_flag */
	}
	if (ctx->cabac && !is_idr)
		bs_write_ue(&bs, 0);		/* cabac_init_idc */
	bs_write_se(&bs, (s32)qp - 26);		/* slice_qp_delta */
	bs_write_ue(&bs, ctx->loop_filter_mode);	/* disable_deblocking_filter_idc */
	if (ctx->loop_filter_mode != V4L2_MPEG_VIDEO_H264_LOOP_FILTER_MODE_DISABLED) {
		bs_write_se(&bs, ctx->loop_filter_alpha);
		bs_write_se(&bs, ctx->loop_filter_beta);
	}
	if (ctx->cabac)
		while (bs.bitpos & 7)
			bs_write_bits(&bs, 1, 1);

	/* Prepend 00 00 00 01 + NAL header (0x65 IDR / 0x41 non-IDR ref) */
	out_bytes[pos++] = 0x00;
	out_bytes[pos++] = 0x00;
	out_bytes[pos++] = 0x00;
	out_bytes[pos++] = 0x01;
	out_bytes[pos++] = is_idr ? 0x65 : 0x41;

	full_bytes = bs.bitpos >> 3;
	rem_bits = bs.bitpos & 7;

	for (i = 0; i < full_bytes; i++) {
		u8 b = bs.buf[i];

		if (zeros == 2 && b <= 0x03) {
			out_bytes[pos++] = 0x03;
			zeros = 0;
		}
		out_bytes[pos++] = b;
		zeros = (b == 0) ? (zeros + 1) : 0;
	}

	if (rem_bits) {
		u8 tail = bs.buf[full_bytes] & (0xffU << (8 - rem_bits));

		if (zeros == 2 && tail <= 0x03)
			out_bytes[pos++] = 0x03;
		out_bytes[pos++] = tail;
	}

	*out_total_bits = (pos - (rem_bits ? 1 : 0)) * 8 + rem_bits;
	return pos;
}

/* --------------------------------------------------------------------------
 * MFE Hardware Control (Clock, SRAM Power, Reset, OBUF, FDC, Frame Encode)
 * -------------------------------------------------------------------------- */

static void mfe_hw_power(struct mso9385_mfe_dev *d, bool on)
{
	u32 pwr;

	if (on) {
		/*
		 * Power on VENC MTCMOS power domain (PWS Group 1, CHIPTOP
		 * 0x1f203c94 bits [7:4]) matching utpa2k.ko pws_en_table1:
		 * BIT(5) pwr switch -> BIT(7) -> BIT(4) iso release.
		 */
		if (d->pws_base) {
			u16 v = readw(d->pws_base);

			if ((v & 0xf0) != 0xf0) {
				writew(v | BIT(5), d->pws_base);
				udelay(10);
				v = readw(d->pws_base);
				writew(v | BIT(7), d->pws_base);
				udelay(10);
				v = readw(d->pws_base);
				writew(v | BIT(4), d->pws_base);
				udelay(10);
			}
		}

		/* CLKGEN 0x1f201440: bit 0 = 0 (un-gate), sel = 0 (fastest) */
		writew(0x0000, d->clkgen_base);
		/* VENC SRAM power 0x1f2e3040: clear BIT(1) to power on MFE SRAM */
		pwr = readl(d->sram_pwr_base);
		writel(pwr & ~BIT(1), d->sram_pwr_base);
		udelay(5);
	} else {
		writew(0x0001, d->clkgen_base);
		pwr = readl(d->sram_pwr_base);
		writel(pwr | BIT(1), d->sram_pwr_base);
		udelay(5);
	}
}

static void mfe_hw_sw_reset(struct mso9385_mfe_dev *d)
{
	u16 reg0 = mfe0_r16(d, MFE_REG_CTRL) & ~(BIT(0) | BIT(1));

	/* BIT(1) is active-low soft_rstz: pulse 0 -> 1 */
	mfe0_w16(d, MFE_REG_CTRL, reg0);
	(void)mfe0_r16(d, MFE_REG_CTRL);
	mfe0_w16(d, MFE_REG_CTRL, reg0 | BIT(1));
	(void)mfe0_r16(d, MFE_REG_CTRL);
	mfe0_w16(d, MFE_REG_IRQ_CLR, 0x7f);
}

static void mfe_set_obuf_addr(struct mso9385_mfe_dev *d, u32 start_miu, u32 size)
{
	u32 end_miu = start_miu + size - 8;

	/* Reset output bitstream FIFO before programming address pair */
	mfe0_w16(d, MFE_REG_OBUF_CTL, 0x0002);

	/* Program output bitstream start address (8-byte units) */
	mfe0_w16(d, MFE_REG_OBUF_UPD, 0x0000);
	mfe0_w16(d, MFE_REG_OBUF_L, (start_miu >> 3) & 0xffff);
	mfe0_w16(d, MFE_REG_OBUF_H, (start_miu >> 19) & 0x1fff);
	mfe0_w16(d, MFE_REG_OBUF_UPD, 0x0001);

	/* Program output bitstream end address (bits [15:14] = 1 marks end) */
	mfe0_w16(d, MFE_REG_OBUF_UPD, 0x0000);
	mfe0_w16(d, MFE_REG_OBUF_L, (end_miu >> 3) & 0xffff);
	mfe0_w16(d, MFE_REG_OBUF_H, ((end_miu >> 19) & 0x1fff) | 0x4000);
	mfe0_w16(d, MFE_REG_OBUF_UPD, 0x0001);

	/* Latch obuf address pair into hardware (bits [4:2] = 1, bit 0 = set) */
	mfe0_w16(d, MFE_REG_OBUF_SET, 0x0005);
}

/* Matches utpa2k.ko PutFDC() bit-for-bit */
static void mfe_put_fdc(struct mso9385_mfe_dev *d, const u8 *buf, u32 total_bits)
{
	u32 rounds = total_bits ? DIV_ROUND_UP(total_bits, 16) : 1;
	u16 reg47_base = ((rounds - 1) << 5) & 0x7fe0;
	u32 rem_bits = total_bits;
	u32 byte_pos = 0;

	mfe0_w16(d, MFE_REG_FDC_LEN, reg47_base);

	while (rem_bits > 16) {
		u16 word = ((u16)buf[byte_pos] << 8) | buf[byte_pos + 1];

		mfe0_w16(d, MFE_REG_FDC_BS, word);
		mfe0_w16(d, MFE_REG_FDC_LEN, reg47_base | 15);
		mfe0_w16(d, MFE_REG_FDC_ACK, BIT(11));

		byte_pos += 2;
		rem_bits -= 16;
	}

	/* Final 1..16 bits */
	{
		u16 word = 0;

		if (rem_bits > 8)
			word = ((u16)buf[byte_pos] << 8) | buf[byte_pos + 1];
		else if (rem_bits > 0)
			word = (u16)buf[byte_pos] << 8;

		mfe0_w16(d, MFE_REG_FDC_BS, word);
		mfe0_w16(d, MFE_REG_FDC_LEN, reg47_base | (rem_bits & 0x1f));
		mfe0_w16(d, MFE_REG_FDC_ACK, BIT(11));
	}
}

static u32 mfe_get_encoded_len(struct mso9385_mfe_dev *d)
{
	u32 lo = mfe0_r16(d, MFE_REG_BS_LEN_L);
	u32 hi = mfe0_r16(d, MFE_REG_BS_LEN_H);

	return (lo | (hi << 16)) >> 3;
}

static u32 mfe_cabac_stuffing(struct mso9385_mfe_ctx *ctx)
{
	void __iomem *base = ctx->dev->mfe1_base;
	u32 mbs = (ctx->src_pix.width >> 4) * (ctx->src_pix.height >> 4);
	u32 bins, bits, min_bytes, bytes;

	/* utpa2k.ko MfeDrvCabacStuffingReport, 8-bit 4:2:0 (3072 bits/MB). */
	bins = readw(base + MFE_B1_REG_CABAC_BINS_L * 4);
	bins |= (u32)readw(base + MFE_B1_REG_CABAC_BINS_H * 4) << 16;
	bits = readw(base + MFE_B1_REG_CABAC_BITS_L * 4);
	bits |= (u32)readw(base + MFE_B1_REG_CABAC_BITS_H * 4) << 16;
	if ((u64)96 * bins <= 3 * 3072 * mbs)
		return 0;

	min_bytes = DIV_ROUND_UP_ULL((u64)96 * bins - 3 * 3072 * mbs, 1024);
	bytes = DIV_ROUND_UP_ULL(bits, 8);
	return bytes < min_bytes ? DIV_ROUND_UP(min_bytes - bytes, 3) * 3 : 0;
}

static int mfe_append_cabac_stuffing(struct vb2_buffer *vb, u32 end, u32 len)
{
	struct dma_buf *dbuf = vb->planes[0].dbuf;
	u8 *dst = vb2_plane_vaddr(vb, 0);
	int ret;

	if (!dst)
		return -EFAULT;
	if (dbuf) {
		ret = dma_buf_begin_cpu_access(dbuf, DMA_BIDIRECTIONAL);
		if (ret)
			return ret;
	}

	/* Each cabac_zero_word is two zeros escaped as 00 00 03 in EBSP. */
	for (dst += end; len; dst += 3, len -= 3) {
		dst[0] = 0;
		dst[1] = 0;
		dst[2] = 3;
	}

	return dbuf ? dma_buf_end_cpu_access(dbuf, DMA_BIDIRECTIONAL) : 0;
}

static void mfe_free_scratch_bufs(struct mso9385_mfe_ctx *ctx);

static int mfe_alloc_scratch_bufs(struct mso9385_mfe_ctx *ctx)
{
	struct device *dev = ctx->dev->dev;
	u32 mb_w = ctx->src_pix.width >> 4;
	size_t y_sz = ALIGN(ctx->src_pix.width * ALIGN(ctx->src_pix.height, 32),
			    4096);
	size_t uv_sz = ALIGN(ctx->src_pix.width * ALIGN(ctx->src_pix.height, 64) / 2,
			     4096);
	size_t gn_sz = ALIGN(mb_w * 128, 4096);
	int i;

	if (ctx->bufs_allocated) {
		if (ctx->scratch_w == ctx->src_pix.width &&
		    ctx->scratch_h == ctx->src_pix.height)
			return 0;
		mfe_free_scratch_bufs(ctx);
	}

	for (i = 0; i < 2; i++) {
		ctx->ref_y[i].va = dma_alloc_coherent(dev, y_sz,
						      &ctx->ref_y[i].dma,
						      GFP_KERNEL);
		if (!ctx->ref_y[i].va)
			goto err_free;
		ctx->ref_y[i].size = y_sz;

		ctx->ref_uv[i].va = dma_alloc_coherent(dev, uv_sz,
						       &ctx->ref_uv[i].dma,
						       GFP_KERNEL);
		if (!ctx->ref_uv[i].va)
			goto err_free;
		ctx->ref_uv[i].size = uv_sz;
	}

	ctx->gn_buf.va = dma_alloc_coherent(dev, gn_sz, &ctx->gn_buf.dma,
					    GFP_KERNEL);
	if (!ctx->gn_buf.va)
		goto err_free;
	ctx->gn_buf.size = gn_sz;
	ctx->scratch_w = ctx->src_pix.width;
	ctx->scratch_h = ctx->src_pix.height;

	ctx->bufs_allocated = true;
	return 0;

err_free:
	for (i = 0; i < 2; i++) {
		if (ctx->ref_y[i].va) {
			dma_free_coherent(dev, ctx->ref_y[i].size,
					  ctx->ref_y[i].va, ctx->ref_y[i].dma);
			ctx->ref_y[i].va = NULL;
		}
		if (ctx->ref_uv[i].va) {
			dma_free_coherent(dev, ctx->ref_uv[i].size,
					  ctx->ref_uv[i].va, ctx->ref_uv[i].dma);
			ctx->ref_uv[i].va = NULL;
		}
	}
	return -ENOMEM;
}

static void mfe_free_scratch_bufs(struct mso9385_mfe_ctx *ctx)
{
	struct device *dev = ctx->dev->dev;
	int i;

	if (!ctx->bufs_allocated)
		return;

	for (i = 0; i < 2; i++) {
		if (ctx->ref_y[i].va) {
			dma_free_coherent(dev, ctx->ref_y[i].size,
					  ctx->ref_y[i].va, ctx->ref_y[i].dma);
			ctx->ref_y[i].va = NULL;
		}
		if (ctx->ref_uv[i].va) {
			dma_free_coherent(dev, ctx->ref_uv[i].size,
					  ctx->ref_uv[i].va, ctx->ref_uv[i].dma);
			ctx->ref_uv[i].va = NULL;
		}
	}
	if (ctx->gn_buf.va) {
		dma_free_coherent(dev, ctx->gn_buf.size,
				  ctx->gn_buf.va, ctx->gn_buf.dma);
		ctx->gn_buf.va = NULL;
	}
	ctx->scratch_w = 0;
	ctx->scratch_h = 0;
	ctx->bufs_allocated = false;
}

static int mfe_program_and_fire(struct mso9385_mfe_ctx *ctx,
				u32 src_y_miu, u32 src_uv_miu,
				u32 dst_miu, u32 dst_avail, u32 qp)
{
	struct mso9385_mfe_dev *d = ctx->dev;
	const struct mfe_fmt *fmt = mfe_find_format(ctx->src_pix.pixelformat);
	u32 width = ctx->src_pix.width;
	u32 height = ctx->src_pix.height;
	u32 mb_w = width >> 4;
	u32 mb_h = height >> 4;
	bool is_idr = ctx->curr_is_idr;
	u32 ref_y_miu, ref_uv_miu, rec_y_miu, rec_uv_miu, gn_miu;
	u16 reg0, reg3, reg20, reg21, reg25, reg2c, reg39, reg3a, miu_cfg;
	u8 fdc_buf[64];
	u32 fdc_bits = 0;
	int ref_slot = ctx->ref_idx ^ 1;
	int rec_slot = ctx->ref_idx;
	int ret;

	ret = mfe_dma_to_miu0(d, ctx->ref_y[ref_slot].dma, &ref_y_miu);
	ret |= mfe_dma_to_miu0(d, ctx->ref_uv[ref_slot].dma, &ref_uv_miu);
	ret |= mfe_dma_to_miu0(d, ctx->ref_y[rec_slot].dma, &rec_y_miu);
	ret |= mfe_dma_to_miu0(d, ctx->ref_uv[rec_slot].dma, &rec_uv_miu);
	ret |= mfe_dma_to_miu0(d, ctx->gn_buf.dma, &gn_miu);
	if (ret)
		return ret;

	/* Reset MFE cleanly before configuring frame (BIT(1) = active-low soft_rstz) */
	reg0 = (2 << 2) |			/* enc_mode = H.264 */
	       ((is_idr ? 0 : 1) << 4) |	/* pic_type: 0=I, 1=P */
	       ((qp & 0x3f) << 8) |		/* frame QP (fixed QP, mbr_en=0) */
	       BIT(14);				/* H.264 rec/quant enable */

	reg3 = 0x0003 |				/* er_bs_mode = disabled */
	       BIT(6) |				/* tbc_mode = 1 */
	       BIT(9);				/* non-tile YUV loader input */
	if (ctx->cabac)
		reg3 |= MFE_MODE_CABAC;

	/* reg 0x20: disable 8x4/4x8/4x4 (0x7), inter 16x16 en (BIT(7)), 1 ref */
	reg20 = 0x0187;

	/* reg 0x21: Baseline ME ctrl (bit 2 = ME enable) */
	reg21 = 0x0004;

	/* reg 0x25: FME ctrl (bit 3=1, bit 4=1 if <=396 MBs, bits[7:5]=7, bit 9=1) */
	reg25 = 0x02e8 | ((mb_w * mb_h <= 396) ? BIT(4) : 0);

	/* reg 0x2c: last_zigzag (0x3f | (mb_w << 7) | BIT(15)) */
	reg2c = 0x003f | ((mb_w & 0x7f) << 7) | BIT(15);

	/* reg 0x39: H.264 slice0 (nal_ref_idc[3:2]=3/2, is_idr[4]=1/0) */
	reg39 = is_idr ? ((3 << 2) | BIT(4)) : (2 << 2);

	/* 0x3a: IDR ID [2:0], deblock IDC [4:3], alpha [8:5], beta [12:9]. */
	reg3a = (is_idr ? (ctx->idr_pic_id & 1) : 0) |
		(ctx->loop_filter_mode << 3) | BIT(13);
	if (ctx->loop_filter_mode != V4L2_MPEG_VIDEO_H264_LOOP_FILTER_MODE_DISABLED) {
		reg3a |= ((ctx->loop_filter_alpha * 2) & 0xf) << 5;
		reg3a |= ((ctx->loop_filter_beta * 2) & 0xf) << 9;
	}

	/* On frame 0, pulse reg 0x03 tbc_mode (BIT(6)) 0 -> 1 */
	if (ctx->frame_idx == 0) {
		mfe0_w16(d, MFE_REG_MODE, reg3 & ~BIT(6));
		mfe0_w16(d, MFE_REG_MODE, reg3);
	}

	/* Pulse soft_rstz 0 -> 1 then keep BIT(1)=1 during config & encode */
	mfe0_w16(d, MFE_REG_CTRL, reg0);
	reg0 |= BIT(1);
	mfe0_w16(d, MFE_REG_CTRL, reg0);
	mfe0_w16(d, MFE_REG_PIC_WIDTH, width & 0xfff);
	mfe0_w16(d, MFE_REG_PIC_HEIGHT, height & 0xfff);
	mfe0_w16(d, MFE_REG_MODE, reg3);
	mfe0_w16(d, MFE_REG_ER_BS, 0x0000);
	mfe0_w16(d, MFE_REG_CONF5, 0x0000);

	mfe0_w16(d, MFE_REG_ME_PART, reg20);
	mfe0_w16(d, MFE_REG_ME_CTRL, reg21);
	mfe0_w16(d, MFE_REG_ME_DEPTH, 0x005f);
	mfe0_w16(d, MFE_REG_ME_MVX, 0x3e00);
	mfe0_w16(d, MFE_REG_ME_MVY, 0x1f00);
	mfe0_w16(d, MFE_REG_FME_CTRL, reg25);

	/* Clock gating & MIU interface */
	mfe0_w16(d, MFE_REG_CLKGATE, 0xffff);
	miu_cfg = mfe0_r16(d, MFE_REG_MIU_CFG) | BIT(13);
	mfe0_w16(d, MFE_REG_MIU_CFG, miu_cfg);

	/* Semi-planar input uses 256-byte units; packed input has its own port. */
	mfe0_w16(d, MFE_REG_CUR_Y_L, (src_y_miu >> 8) & 0xffff);
	mfe0_w16(d, MFE_REG_CUR_Y_H, (src_y_miu >> 24) & 0xff);
	mfe0_w16(d, MFE_REG_CUR_UV_L, (src_uv_miu >> 8) & 0xffff);
	mfe0_w16(d, MFE_REG_CUR_UV_H, (src_uv_miu >> 24) & 0xff);

	/* Reference & reconstructed Y/UV buffers (256-byte MIU0 units) */
	mfe0_w16(d, MFE_REG_REF_Y0_L, (ref_y_miu >> 8) & 0xffff);
	mfe0_w16(d, MFE_REG_REF_Y0_H, (ref_y_miu >> 24) & 0xff);
	mfe0_w16(d, MFE_REG_REF_Y1_L, (ref_y_miu >> 8) & 0xffff);
	mfe0_w16(d, MFE_REG_REF_Y1_H, (ref_y_miu >> 24) & 0xff);
	mfe0_w16(d, MFE_REG_REF_UV0_L, (ref_uv_miu >> 8) & 0xffff);
	mfe0_w16(d, MFE_REG_REF_UV0_H, (ref_uv_miu >> 24) & 0xff);
	mfe0_w16(d, MFE_REG_REF_UV1_L, (ref_uv_miu >> 8) & 0xffff);
	mfe0_w16(d, MFE_REG_REF_UV1_H, (ref_uv_miu >> 24) & 0xff);
	mfe0_w16(d, MFE_REG_REC_Y_L, (rec_y_miu >> 8) & 0xffff);
	mfe0_w16(d, MFE_REG_REC_Y_H, (rec_y_miu >> 24) & 0xff);
	mfe0_w16(d, MFE_REG_REC_UV_L, (rec_uv_miu >> 8) & 0xffff);
	mfe0_w16(d, MFE_REG_REC_UV_H, (rec_uv_miu >> 24) & 0xff);

	/* Global neighbor (GN) top-row buffer (8-byte MIU0 units) */
	mfe0_w16(d, MFE_REG_GN_L, (gn_miu >> 3) & 0xffff);
	mfe0_w16(d, MFE_REG_GN_H, (gn_miu >> 19) & 0x1fff);
	mfe0_w16(d, MFE_REG_GN_CTL, BIT(15));

	/* Rate control / QP bounds / IEAP / slice config */
	mfe0_w16(d, MFE_REG_MBR_MBBITS, 0x000f);
	mfe0_w16(d, MFE_REG_MBR_QSTEP, 0x0000);
	mfe0_w16(d, MFE_REG_QP_OFFSET, 0x0000);
	mfe0_w16(d, MFE_REG_QP_MINMAX,
		 (ctx->rc.min_qp & 0x3f) | ((ctx->rc.max_qp & 0x3f) << 6));
	mfe0_w16(d, MFE_REG_QSTEP_MIN, 0x001f);
	mfe0_w16(d, MFE_REG_QSTEP_MAX, 0x03a0);
	mfe0_w16(d, MFE_REG_H264_SLICE0, reg39);
	mfe0_w16(d, MFE_REG_CONF2F, 0x0000);
	mfe0_w16(d, MFE_REG_CONF30, 0x0000);
	mfe0_w16(d, MFE_REG_CONF31, 0x0000);
	mfe0_w16(d, MFE_REG_CONF32, 0x0000);
	mfe0_w16(d, MFE_REG_H264_SLICE1, reg3a);
	mfe0_w16(d, MFE_REG_CRC_MODE, 0x01c0);
	mfe0_w16(d, MFE_REG_LAST_ZIGZAG, reg2c);
	mfe0_w16(d, MFE_REG_IEAP, 0x02e8);
	mfe0_w16(d, MFE_REG_JPE_MODE, 0x8004);
	mfe0_w16(d, MFE_REG_CONF1B, 0x0000);
	mfe0_w16(d, MFE_REG_CONF19, 0x0000);
	mfe0_w16(d, MFE_REG_CONF1A, 0x0000);
	mfe0_w16(d, MFE_REG_CONF37, 0x0000);
	mfe0_w16(d, MFE_REG_CONF38, 0x0000);

	/* Packed input uses bank 1 0x12/0x13, in 16-byte-aligned byte units. */
	mfe1_w16(d, MFE_B1_REG_PACKED_L, src_y_miu & 0xfff8);
	mfe1_w16(d, MFE_B1_REG_PACKED_H, src_y_miu >> 16);
	mfe1_w16(d, MFE_B1_REG_YUYV_CFG, fmt->packed_cfg);
	mfe1_w16(d, MFE_B1_REG_0B, 0x0000);
	mfe1_w16(d, MFE_B1_REG_NV12_CFG, fmt->loader_cfg);
	mfe1_w16(d, MFE_B1_REG_36, 0x0000);

	/* Remaining Bank 0 H.264 registers */
	mfe0_w16(d, MFE_REG_CONF68, 0xc000);
	mfe0_w16(d, MFE_REG_CONF6B, 0x0000);
	mfe0_w16(d, MFE_REG_CONF6C, 0x0000);
	mfe0_w16(d, MFE_REG_CONF6D, 0x0000);
	mfe0_w16(d, MFE_REG_CONF2D, 0x0000);
	mfe0_w16(d, MFE_REG_CONF7F, 0x1000);
	mfe0_w16(d, MFE_REG_CONF51, 0x0000);
	mfe0_w16(d, MFE_REG_CONF55, 0x00ff);
	mfe0_w16(d, MFE_REG_CONF7D, 0x00e0);

	/* Program output bitstream buffer and unmask IRQ */
	mfe_set_obuf_addr(d, dst_miu, dst_avail);
	mfe0_w16(d, MFE_REG_IRQ_CLR, 0x7f);
	mfe0_w16(d, MFE_REG_IRQ_MASK, 0x0000);

	/* Build slice header for FDC before starting hardware */
	h264_build_slice_header_fdc(ctx, is_idr, qp, fdc_buf, &fdc_bits);

	wmb();
	mstar_flush_miu_pipe();

	/* Start MFE hardware encode, then feed slice header into FDC */
	mfe0_w16(d, MFE_REG_CTRL, reg0 | BIT(0));
	mfe_put_fdc(d, fdc_buf, fdc_bits);

	return 0;
}

/* --------------------------------------------------------------------------
 * M2M Job Execution & IRQ / Watchdog Completion
 * -------------------------------------------------------------------------- */

static void mfe_finish_job(struct mso9385_mfe_dev *d,
			   enum vb2_buffer_state state, u32 hw_bytes)
{
	struct mso9385_mfe_ctx *ctx;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	unsigned long flags;

	spin_lock_irqsave(&d->irq_lock, flags);
	ctx = d->curr_ctx;
	d->curr_ctx = NULL;
	spin_unlock_irqrestore(&d->irq_lock, flags);

	if (!ctx)
		return;

	timer_delete(&d->watchdog);

	src_buf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

	if (src_buf && dst_buf)
		v4l2_m2m_buf_copy_metadata(src_buf, dst_buf, true);

	if (dst_buf) {
		if (state == VB2_BUF_STATE_DONE) {
			u32 total = ctx->curr_hdr_len + hw_bytes;
			u32 max_sz = vb2_plane_size(&dst_buf->vb2_buf, 0);
			u32 stuffing = ctx->cabac ? mfe_cabac_stuffing(ctx) : 0;

			if (!hw_bytes || total > max_sz || stuffing > max_sz - total ||
			    (stuffing && mfe_append_cabac_stuffing(&dst_buf->vb2_buf,
								 total, stuffing))) {
				state = VB2_BUF_STATE_ERROR;
				vb2_set_plane_payload(&dst_buf->vb2_buf, 0, 0);
			} else {
				total += stuffing;
				vb2_set_plane_payload(&dst_buf->vb2_buf, 0, total);
				dst_buf->flags &= ~(V4L2_BUF_FLAG_KEYFRAME |
						    V4L2_BUF_FLAG_PFRAME);
				dst_buf->flags |= ctx->curr_is_idr ?
					V4L2_BUF_FLAG_KEYFRAME :
					V4L2_BUF_FLAG_PFRAME;
				mso9385_rc_update(&ctx->rc, ctx->gop_size,
						  ctx->curr_is_idr, total);
			}
		} else {
			vb2_set_plane_payload(&dst_buf->vb2_buf, 0, 0);
		}
		if (src_buf &&
		    v4l2_m2m_is_last_draining_src_buf(ctx->fh.m2m_ctx, src_buf)) {
			const struct v4l2_event eos_ev = {
				.type = V4L2_EVENT_EOS,
			};

			dst_buf->flags |= V4L2_BUF_FLAG_LAST;
			v4l2_m2m_mark_stopped(ctx->fh.m2m_ctx);
			v4l2_event_queue_fh(&ctx->fh, &eos_ev);
		}
		dst_buf->sequence = ctx->cap_seq++;
		dst_buf->field = V4L2_FIELD_NONE;
	}

	if (src_buf) {
		src_buf->sequence = ctx->out_seq++;
		v4l2_m2m_buf_done(src_buf, state);
	}
	if (dst_buf)
		v4l2_m2m_buf_done(dst_buf, state);

	if (state == VB2_BUF_STATE_DONE) {
		ctx->ref_idx ^= 1;
		ctx->frame_idx++;
		ctx->frame_num = (ctx->frame_num + 1) & 0x3f;
		if (ctx->curr_is_idr)
			ctx->idr_pic_id++;
	}

	v4l2_m2m_job_finish(d->m2m_dev, ctx->fh.m2m_ctx);
}

static void mfe_watchdog_cb(struct timer_list *t)
{
	struct mso9385_mfe_dev *d = container_of(t, struct mso9385_mfe_dev, watchdog);
	u16 stat = mfe0_r16(d, MFE_REG_IRQ_STAT);

	dev_err(d->dev, "encode timeout (irq_stat=%#06x bs_len=%u)\n",
		stat, mfe_get_encoded_len(d));
	mfe_hw_sw_reset(d);
	mfe_finish_job(d, VB2_BUF_STATE_ERROR, 0);
}

static irqreturn_t mfe_irq_handler(int irq, void *priv)
{
	struct mso9385_mfe_dev *d = priv;
	u16 stat;

	stat = mfe0_r16(d, MFE_REG_IRQ_STAT);
	if (!stat)
		return IRQ_NONE;

	mfe0_w16(d, MFE_REG_IRQ_CLR, stat & 0x7f);

	if (!READ_ONCE(d->curr_ctx))
		return IRQ_HANDLED;

	if (stat & (MFE_IRQ_ERRORS | MFE_IRQ_BS_FULL)) {
		dev_warn(d->dev, "encode IRQ error/overflow: stat=%#06x\n", stat);
		mfe_hw_sw_reset(d);
		mfe_finish_job(d, VB2_BUF_STATE_ERROR, 0);
		return IRQ_HANDLED;
	}

	if (stat & MFE_IRQ_FRAME_DONE) {
		u32 len = mfe_get_encoded_len(d);

		rmb();
		mfe_finish_job(d, VB2_BUF_STATE_DONE, len);
	}

	return IRQ_HANDLED;
}

static void mfe_device_run(void *priv)
{
	struct mso9385_mfe_ctx *ctx = priv;
	struct mso9385_mfe_dev *d = ctx->dev;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	dma_addr_t src_dma, dst_dma;
	u32 src_y_miu, src_uv_miu, dst_miu, dst_size, hdr_len = 0;
	u8 *dst_va;
	bool is_idr;
	unsigned long flags;
	int ret;

	src_buf = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
	if (!src_buf || !dst_buf)
		return;

	src_dma = vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 0) +
		  src_buf->vb2_buf.planes[0].data_offset;
	dst_dma = vb2_dma_contig_plane_dma_addr(&dst_buf->vb2_buf, 0);
	dst_size = vb2_plane_size(&dst_buf->vb2_buf, 0);
	dst_va = vb2_plane_vaddr(&dst_buf->vb2_buf, 0);

	ret = mfe_dma_to_miu0(d, src_dma, &src_y_miu);
	if (!ret)
		ret = mfe_dma_to_miu0(d, dst_dma, &dst_miu);
	if (ctx->src_pix.num_planes == 2) {
		dma_addr_t uv_dma = vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 1) +
				    src_buf->vb2_buf.planes[1].data_offset;

		if (!ret)
			ret = mfe_dma_to_miu0(d, uv_dma, &src_uv_miu);
	} else if (mfe_find_format(ctx->src_pix.pixelformat)->bytes_per_pixel == 2) {
		src_uv_miu = src_y_miu;
	} else {
		src_uv_miu = src_y_miu + ctx->src_pix.plane_fmt[0].bytesperline *
					 ctx->src_pix.height;
	}
	if (ret || (src_y_miu & 0xff) || (dst_miu & 0x7)) {
		dev_err(d->dev, "unaligned/out-of-range DMA: src=%#x dst=%#x\n",
			src_y_miu, dst_miu);
		goto err_fail;
	}
	if (src_uv_miu & 0xff) {
		dev_err(d->dev, "UV plane not 256-byte aligned: %#x\n",
			src_uv_miu);
		goto err_fail;
	}

	is_idr = ctx->force_keyframe ||
		 (ctx->frame_idx == 0) ||
		 (ctx->gop_size <= 1) ||
		 ((ctx->frame_idx % ctx->gop_size) == 0);
	ctx->force_keyframe = false;
	ctx->curr_is_idr = is_idr;
	if (is_idr)
		ctx->frame_num = 0;

	ctx->curr_qp = mso9385_rc_pick_qp(&ctx->rc,
					  ctx->src_pix.width,
					  ctx->src_pix.height,
					  ctx->gop_size, is_idr,
					  ctx->i_qp, ctx->p_qp, 108);

	if (is_idr && (ctx->prepend_spspps || ctx->frame_idx == 0)) {
		if (!dst_va)
			goto err_fail;
		hdr_len = h264_build_sps_pps(ctx, dst_va, dst_size);
		wmb();
		mstar_flush_miu_pipe();
	}
	ctx->curr_hdr_len = hdr_len;

	if (dst_size <= hdr_len + 64)
		goto err_fail;

	spin_lock_irqsave(&d->irq_lock, flags);
	d->curr_ctx = ctx;
	spin_unlock_irqrestore(&d->irq_lock, flags);

	mod_timer(&d->watchdog, jiffies + msecs_to_jiffies(MFE_TIMEOUT_MS));

	ret = mfe_program_and_fire(ctx, src_y_miu, src_uv_miu,
				   dst_miu + hdr_len, dst_size - hdr_len,
				   ctx->curr_qp);
	if (ret) {
		mfe_finish_job(d, VB2_BUF_STATE_ERROR, 0);
		return;
	}
	return;

err_fail:
	src_buf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (src_buf)
		v4l2_m2m_buf_done(src_buf, VB2_BUF_STATE_ERROR);
	if (dst_buf)
		v4l2_m2m_buf_done(dst_buf, VB2_BUF_STATE_ERROR);
	v4l2_m2m_job_finish(d->m2m_dev, ctx->fh.m2m_ctx);
}

static const struct v4l2_m2m_ops mfe_m2m_ops = {
	.device_run = mfe_device_run,
};

/* --------------------------------------------------------------------------
 * VB2 Queue Operations
 * -------------------------------------------------------------------------- */

static int mfe_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			   unsigned int *nplanes, unsigned int sizes[],
			   struct device *alloc_devs[])
{
	struct mso9385_mfe_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format_mplane *pix =
		V4L2_TYPE_IS_OUTPUT(vq->type) ? &ctx->src_pix : &ctx->dst_pix;
	unsigned int i;

	if (*nbuffers < 2)
		*nbuffers = 2;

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

static int mfe_buf_prepare(struct vb2_buffer *vb)
{
	struct mso9385_mfe_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct v4l2_pix_format_mplane *pix =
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

static void mfe_buf_queue(struct vb2_buffer *vb)
{
	struct mso9385_mfe_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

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

static void mfe_grab_h264_controls(struct mso9385_mfe_ctx *ctx, bool grab)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ctx->profile_ctrls); i++)
		v4l2_ctrl_grab(ctx->profile_ctrls[i], grab);
	for (i = 0; i < ARRAY_SIZE(ctx->loop_filter_ctrls); i++)
		v4l2_ctrl_grab(ctx->loop_filter_ctrls[i], grab);
	v4l2_ctrl_grab(ctx->level_ctrl, grab);
}

static int mfe_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct mso9385_mfe_ctx *ctx = vb2_get_drv_priv(vq);
	int ret;

	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, vq);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		ctx->out_seq = 0;
		ctx->frame_idx = 0;
		ctx->frame_num = 0;
		ctx->ref_idx = 0;
		mso9385_rc_reset(&ctx->rc);
		ret = mfe_alloc_scratch_bufs(ctx);
		if (ret) {
			struct vb2_v4l2_buffer *vbuf;

			while ((vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)))
				v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_QUEUED);
			return ret;
		}
		mfe_grab_h264_controls(ctx, true);
	} else {
		ctx->cap_seq = 0;
	}

	return 0;
}

static void mfe_stop_streaming(struct vb2_queue *vq)
{
	struct mso9385_mfe_ctx *ctx = vb2_get_drv_priv(vq);
	struct mso9385_mfe_dev *d = ctx->dev;
	struct vb2_v4l2_buffer *vbuf;

	if (READ_ONCE(d->curr_ctx) == ctx) {
		mfe_hw_sw_reset(d);
		mfe_finish_job(d, VB2_BUF_STATE_ERROR, 0);
	}

	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, vq);

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		mfe_grab_h264_controls(ctx, false);
		mfe_free_scratch_bufs(ctx);
	}
}

static const struct vb2_ops mfe_vb2_ops = {
	.queue_setup = mfe_queue_setup,
	.buf_prepare = mfe_buf_prepare,
	.buf_queue = mfe_buf_queue,
	.start_streaming = mfe_start_streaming,
	.stop_streaming = mfe_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static int mfe_queue_init(void *priv, struct vb2_queue *src_vq,
			  struct vb2_queue *dst_vq)
{
	struct mso9385_mfe_ctx *ctx = priv;
	struct mso9385_mfe_dev *d = ctx->dev;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &mfe_vb2_ops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &d->dev_mutex;
	src_vq->dev = d->dev;
	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &mfe_vb2_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &d->dev_mutex;
	dst_vq->dev = d->dev;
	return vb2_queue_init(dst_vq);
}

/* --------------------------------------------------------------------------
 * V4L2 IOCTLs & Controls
 * -------------------------------------------------------------------------- */

static void mfe_fill_src_pix(struct v4l2_pix_format_mplane *pix)
{
	u32 w = clamp_t(u32, pix->width ? pix->width : MFE_DEF_WIDTH,
			MFE_MIN_WIDTH, MFE_MAX_WIDTH);
	u32 h = clamp_t(u32, pix->height ? pix->height : MFE_DEF_HEIGHT,
			MFE_MIN_HEIGHT, MFE_MAX_HEIGHT);
	const struct mfe_fmt *fmt = mfe_find_format(pix->pixelformat);
	u32 stride, size;

	if (!fmt)
		fmt = &mfe_formats[0];
	pix->width = ALIGN(w, 16);
	pix->height = ALIGN(h, 16);
	pix->pixelformat = fmt->fourcc;
	pix->field = V4L2_FIELD_NONE;
	mso9385_vui_normalize(pix);
	/* MFE has no separate linear-input pitch: stride follows coded width. */
	stride = pix->width * fmt->bytes_per_pixel;
	size = stride * pix->height;
	pix->num_planes = fmt->num_planes;
	memset(pix->plane_fmt, 0, sizeof(pix->plane_fmt));
	pix->plane_fmt[0].bytesperline = stride;
	pix->plane_fmt[0].sizeimage = size;
	if (fmt->num_planes == 2) {
		pix->plane_fmt[1].bytesperline = stride;
		pix->plane_fmt[1].sizeimage = size / 2;
	} else if (fmt->bytes_per_pixel == 1) {
		pix->plane_fmt[0].sizeimage += size / 2;
	}
}

static void mfe_fill_dst_pix(struct v4l2_pix_format_mplane *pix, u32 w, u32 h)
{
	u32 sz;

	pix->width = w;
	pix->height = h;
	pix->pixelformat = V4L2_PIX_FMT_H264;
	pix->field = V4L2_FIELD_NONE;
	if (!pix->colorspace)
		pix->colorspace = V4L2_COLORSPACE_REC709;
	pix->num_planes = 1;
	pix->plane_fmt[0].bytesperline = 0;
	sz = clamp_t(u32, pix->plane_fmt[0].sizeimage,
		     max_t(u32, SZ_512K, w * h), SZ_4M);
	pix->plane_fmt[0].sizeimage = ALIGN(sz, 4096);
}

static int mfe_querycap(struct file *file, void *priv,
			struct v4l2_capability *cap)
{
	strscpy(cap->driver, MFE_NAME, sizeof(cap->driver));
	strscpy(cap->card, "MStar MSO9385 MFE H.264 Encoder",
		sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s", MFE_NAME);
	return 0;
}

static int mfe_enum_fmt_out(struct file *file, void *priv,
			    struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(mfe_formats))
		return -EINVAL;
	f->pixelformat = mfe_formats[f->index].fourcc;
	return 0;
}

static int mfe_enum_fmt_cap(struct file *file, void *priv,
			    struct v4l2_fmtdesc *f)
{
	if (f->index > 0)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_H264;
	f->flags = V4L2_FMT_FLAG_COMPRESSED;
	return 0;
}

static int mfe_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mso9385_mfe_ctx *ctx = file_to_ctx(file);

	if (V4L2_TYPE_IS_OUTPUT(f->type))
		f->fmt.pix_mp = ctx->src_pix;
	else
		f->fmt.pix_mp = ctx->dst_pix;
	return 0;
}

static int mfe_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	mfe_fill_src_pix(&f->fmt.pix_mp);
	return 0;
}

static int mfe_try_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mso9385_mfe_ctx *ctx = file_to_ctx(file);

	mfe_fill_dst_pix(&f->fmt.pix_mp, ctx->src_pix.width, ctx->src_pix.height);
	return 0;
}

static int mfe_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mso9385_mfe_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	u32 req_w = clamp_t(u32, f->fmt.pix_mp.width ? f->fmt.pix_mp.width : MFE_DEF_WIDTH,
			    MFE_MIN_WIDTH, MFE_MAX_WIDTH);
	u32 req_h = clamp_t(u32, f->fmt.pix_mp.height ? f->fmt.pix_mp.height : MFE_DEF_HEIGHT,
			    MFE_MIN_HEIGHT, MFE_MAX_HEIGHT);

	if (vb2_is_busy(vq))
		return -EBUSY;

	ctx->crop_w = ALIGN_DOWN(req_w, 2);
	ctx->crop_h = ALIGN_DOWN(req_h, 2);
	mfe_fill_src_pix(&f->fmt.pix_mp);
	ctx->src_pix = f->fmt.pix_mp;
	ctx->dst_pix.colorspace = ctx->src_pix.colorspace;
	ctx->dst_pix.ycbcr_enc = ctx->src_pix.ycbcr_enc;
	ctx->dst_pix.quantization = ctx->src_pix.quantization;
	ctx->dst_pix.xfer_func = ctx->src_pix.xfer_func;
	mfe_fill_dst_pix(&ctx->dst_pix, ctx->src_pix.width, ctx->src_pix.height);
	return 0;
}

static int mfe_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mso9385_mfe_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);

	if (vb2_is_busy(vq))
		return -EBUSY;

	f->fmt.pix_mp.colorspace = ctx->src_pix.colorspace;
	f->fmt.pix_mp.ycbcr_enc = ctx->src_pix.ycbcr_enc;
	f->fmt.pix_mp.quantization = ctx->src_pix.quantization;
	f->fmt.pix_mp.xfer_func = ctx->src_pix.xfer_func;
	mfe_fill_dst_pix(&f->fmt.pix_mp, ctx->src_pix.width, ctx->src_pix.height);
	ctx->dst_pix = f->fmt.pix_mp;
	return 0;
}

static int mfe_enum_framesizes(struct file *file, void *priv,
			       struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index != 0)
		return -EINVAL;
	if (!mfe_find_format(fsize->pixel_format) &&
	    fsize->pixel_format != V4L2_PIX_FMT_H264)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = MFE_MIN_WIDTH;
	fsize->stepwise.max_width = MFE_MAX_WIDTH;
	fsize->stepwise.step_width = 16;
	fsize->stepwise.min_height = MFE_MIN_HEIGHT;
	fsize->stepwise.max_height = MFE_MAX_HEIGHT;
	fsize->stepwise.step_height = 16;
	return 0;
}

static int mfe_g_parm(struct file *file, void *priv,
		      struct v4l2_streamparm *parm)
{
	struct mso9385_mfe_ctx *ctx = file_to_ctx(file);

	if (!V4L2_TYPE_IS_OUTPUT(parm->type))
		return -EINVAL;

	parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	parm->parm.output.timeperframe.numerator = ctx->rc.tpf_num;
	parm->parm.output.timeperframe.denominator = ctx->rc.tpf_den;
	return 0;
}

static int mfe_s_parm(struct file *file, void *priv,
		      struct v4l2_streamparm *parm)
{
	struct mso9385_mfe_ctx *ctx = file_to_ctx(file);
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

static int mfe_subscribe_event(struct v4l2_fh *fh,
			       const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	return v4l2_ctrl_subscribe_event(fh, sub);
}

static int mfe_encoder_cmd(struct file *file, void *priv,
			   struct v4l2_encoder_cmd *ec)
{
	struct mso9385_mfe_ctx *ctx = file_to_ctx(file);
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

static int mfe_g_selection(struct file *file, void *priv,
			   struct v4l2_selection *s)
{
	struct mso9385_mfe_ctx *ctx = file_to_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT &&
	    s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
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

static int mfe_s_selection(struct file *file, void *priv,
			   struct v4l2_selection *s)
{
	struct mso9385_mfe_ctx *ctx = file_to_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT &&
	    s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE)
		return -EINVAL;
	if (s->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;

	ctx->crop_w = clamp_t(u32, ALIGN_DOWN(s->r.width, 2),
			      MFE_MIN_WIDTH, ctx->src_pix.width);
	ctx->crop_h = clamp_t(u32, ALIGN_DOWN(s->r.height, 2),
			      MFE_MIN_HEIGHT, ctx->src_pix.height);
	s->r.left = 0;
	s->r.top = 0;
	s->r.width = ctx->crop_w;
	s->r.height = ctx->crop_h;
	return 0;
}

static int mfe_try_ctrl(struct v4l2_ctrl *ctrl)
{
	struct v4l2_ctrl *entropy;
	bool main;

	if (ctrl->id != V4L2_CID_MPEG_VIDEO_H264_PROFILE)
		return 0;

	entropy = ctrl->cluster[1];
	main = ctrl->val == V4L2_MPEG_VIDEO_H264_PROFILE_MAIN;
	/* Match the vendor default when switching profiles on their own. */
	if (!entropy->is_new && ctrl->val != ctrl->cur.val)
		entropy->val = main ? V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC :
				     V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CAVLC;
	if (!main && entropy->val == V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC)
		return -EINVAL;
	return 0;
}

static int mfe_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct mso9385_mfe_ctx *ctx =
		container_of(ctrl->handler, struct mso9385_mfe_ctx, ctrl_hdl);

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP:
		ctx->i_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP:
		ctx->p_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_MIN_QP:
		ctx->rc.min_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_MAX_QP:
		ctx->rc.max_qp = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
		ctx->gop_size = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE:
		ctx->rc.enable = !!ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE_MODE:
		ctx->rc.mode = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		ctx->rc.bitrate = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE_PEAK:
		ctx->rc.bitrate_peak = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR:
		ctx->prepend_spspps = !!ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		ctx->force_keyframe = true;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_PROFILE:
		ctx->main_profile = ctrl->val == V4L2_MPEG_VIDEO_H264_PROFILE_MAIN;
		ctx->cabac = ctrl->cluster[1]->val == V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_MODE:
		ctx->loop_filter_mode = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_ALPHA:
		ctx->loop_filter_alpha = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_BETA:
		ctx->loop_filter_beta = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_LEVEL: {
		static const u8 level_idc[] = {
			[V4L2_MPEG_VIDEO_H264_LEVEL_3_1] = 31,
			[V4L2_MPEG_VIDEO_H264_LEVEL_4_0] = 40,
			[V4L2_MPEG_VIDEO_H264_LEVEL_4_1] = 41,
			[V4L2_MPEG_VIDEO_H264_LEVEL_4_2] = 42,
		};

		ctx->level_idc = level_idc[ctrl->val];
		break;
	}
	default:
		break;
	}
	return 0;
}

static const struct v4l2_ctrl_ops mfe_ctrl_ops = {
	.try_ctrl = mfe_try_ctrl,
	.s_ctrl = mfe_s_ctrl,
};

static const struct v4l2_ioctl_ops mfe_ioctl_ops = {
	.vidioc_querycap = mfe_querycap,
	.vidioc_enum_fmt_vid_out = mfe_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap = mfe_enum_fmt_cap,
	.vidioc_g_fmt_vid_out_mplane = mfe_g_fmt,
	.vidioc_g_fmt_vid_cap_mplane = mfe_g_fmt,
	.vidioc_try_fmt_vid_out_mplane = mfe_try_fmt_out,
	.vidioc_try_fmt_vid_cap_mplane = mfe_try_fmt_cap,
	.vidioc_s_fmt_vid_out_mplane = mfe_s_fmt_out,
	.vidioc_s_fmt_vid_cap_mplane = mfe_s_fmt_cap,
	.vidioc_enum_framesizes = mfe_enum_framesizes,
	.vidioc_g_selection = mfe_g_selection,
	.vidioc_s_selection = mfe_s_selection,
	.vidioc_g_parm = mfe_g_parm,
	.vidioc_s_parm = mfe_s_parm,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd = mfe_encoder_cmd,
	.vidioc_subscribe_event = mfe_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* --------------------------------------------------------------------------
 * V4L2 File Operations
 * -------------------------------------------------------------------------- */

static int mfe_open(struct file *file)
{
	struct mso9385_mfe_dev *d = video_drvdata(file);
	struct mso9385_mfe_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = d;
	ctx->i_qp = 26;
	ctx->p_qp = 28;
	ctx->gop_size = 30;
	ctx->prepend_spspps = true;
	ctx->rc.enable = true;
	ctx->rc.mode = V4L2_MPEG_VIDEO_BITRATE_MODE_CBR;
	ctx->rc.bitrate = 4000000;
	ctx->rc.bitrate_peak = 6000000;
	ctx->rc.min_qp = 10;
	ctx->rc.max_qp = 51;
	ctx->rc.tpf_num = 1;
	ctx->rc.tpf_den = 30;
	ctx->crop_w = MFE_DEF_WIDTH;
	ctx->crop_h = MFE_DEF_HEIGHT;
	mfe_fill_src_pix(&ctx->src_pix);
	mfe_fill_dst_pix(&ctx->dst_pix, ctx->src_pix.width, ctx->src_pix.height);

	v4l2_ctrl_handler_init(&ctx->ctrl_hdl, 19);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &mfe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP, 1, 51, 1, 26);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &mfe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP, 1, 51, 1, 28);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &mfe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_MIN_QP, 1, 51, 1, 10);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &mfe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_H264_MAX_QP, 1, 51, 1, 51);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &mfe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_GOP_SIZE, 1, 300, 1, 30);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &mfe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_B_FRAMES, 0, 0, 1, 0);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &mfe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 0, 1, 1, 1);
	v4l2_ctrl_new_std_menu(&ctx->ctrl_hdl, &mfe_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
			       V4L2_MPEG_VIDEO_BITRATE_MODE_CQ,
			       0, V4L2_MPEG_VIDEO_BITRATE_MODE_CBR);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &mfe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_BITRATE,
			  64000, 50000000, 1000, 4000000);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &mfe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_BITRATE_PEAK,
			  64000, 60000000, 1000, 6000000);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &mfe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR, 0, 1, 1, 1);
	v4l2_ctrl_new_std(&ctx->ctrl_hdl, &mfe_ctrl_ops,
			  V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0, 0, 0, 0);
	v4l2_ctrl_new_std_menu(&ctx->ctrl_hdl, &mfe_ctrl_ops,
			       V4L2_CID_MPEG_VIDEO_HEADER_MODE,
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME,
			       0, V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME);
	ctx->profile_ctrls[0] = v4l2_ctrl_new_std_menu(&ctx->ctrl_hdl, &mfe_ctrl_ops,
		V4L2_CID_MPEG_VIDEO_H264_PROFILE, V4L2_MPEG_VIDEO_H264_PROFILE_MAIN,
		BIT(V4L2_MPEG_VIDEO_H264_PROFILE_CONSTRAINED_BASELINE),
		V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE);
	ctx->profile_ctrls[1] = v4l2_ctrl_new_std_menu(&ctx->ctrl_hdl, &mfe_ctrl_ops,
		V4L2_CID_MPEG_VIDEO_H264_ENTROPY_MODE,
		V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CABAC, 0,
		V4L2_MPEG_VIDEO_H264_ENTROPY_MODE_CAVLC);
	ctx->loop_filter_ctrls[0] = v4l2_ctrl_new_std_menu(&ctx->ctrl_hdl, &mfe_ctrl_ops,
		V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_MODE,
		V4L2_MPEG_VIDEO_H264_LOOP_FILTER_MODE_DISABLED_AT_SLICE_BOUNDARY,
		0, V4L2_MPEG_VIDEO_H264_LOOP_FILTER_MODE_ENABLED);
	/* The hardware takes doubled offsets in signed four-bit fields. */
	ctx->loop_filter_ctrls[1] = v4l2_ctrl_new_std(&ctx->ctrl_hdl, &mfe_ctrl_ops,
		V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_ALPHA, -4, 3, 1, 0);
	ctx->loop_filter_ctrls[2] = v4l2_ctrl_new_std(&ctx->ctrl_hdl, &mfe_ctrl_ops,
		V4L2_CID_MPEG_VIDEO_H264_LOOP_FILTER_BETA, -4, 3, 1, 0);
	/* Keep automatic level selection unless userspace raises the floor. */
	ctx->level_ctrl = v4l2_ctrl_new_std_menu(&ctx->ctrl_hdl, &mfe_ctrl_ops,
		V4L2_CID_MPEG_VIDEO_H264_LEVEL, V4L2_MPEG_VIDEO_H264_LEVEL_4_2,
		~(BIT(V4L2_MPEG_VIDEO_H264_LEVEL_3_1) |
		  BIT(V4L2_MPEG_VIDEO_H264_LEVEL_4_0) |
		  BIT(V4L2_MPEG_VIDEO_H264_LEVEL_4_1) |
		  BIT(V4L2_MPEG_VIDEO_H264_LEVEL_4_2)),
		V4L2_MPEG_VIDEO_H264_LEVEL_3_1);
	if (ctx->ctrl_hdl.error) {
		ret = ctx->ctrl_hdl.error;
		goto err_ctrl;
	}
	v4l2_ctrl_cluster(ARRAY_SIZE(ctx->profile_ctrls), ctx->profile_ctrls);
	ret = v4l2_ctrl_handler_setup(&ctx->ctrl_hdl);
	if (ret)
		goto err_ctrl;

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ctx->fh.ctrl_handler = &ctx->ctrl_hdl;

	if (mutex_lock_interruptible(&d->dev_mutex)) {
		ret = -ERESTARTSYS;
		goto err_fh;
	}

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(d->m2m_dev, ctx, mfe_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		mutex_unlock(&d->dev_mutex);
		goto err_fh;
	}

	v4l2_fh_add(&ctx->fh, file);
	mutex_unlock(&d->dev_mutex);
	return 0;

err_fh:
	v4l2_fh_exit(&ctx->fh);
err_ctrl:
	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	kfree(ctx);
	return ret;
}

static int mfe_release(struct file *file)
{
	struct mso9385_mfe_dev *d = video_drvdata(file);
	struct mso9385_mfe_ctx *ctx = file_to_ctx(file);

	mutex_lock(&d->dev_mutex);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mfe_free_scratch_bufs(ctx);
	mutex_unlock(&d->dev_mutex);

	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations mfe_fops = {
	.owner = THIS_MODULE,
	.open = mfe_open,
	.release = mfe_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

/* --------------------------------------------------------------------------
 * Platform Driver Probe / Remove
 * -------------------------------------------------------------------------- */

static void __iomem *mfe_ioremap_byname(struct platform_device *pdev,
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

static int mso9385_mfe_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mso9385_mfe_dev *d;
	int ret;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;

	d->dev = dev;
	mutex_init(&d->dev_mutex);
	spin_lock_init(&d->irq_lock);
	timer_setup(&d->watchdog, mfe_watchdog_cb, 0);

	d->mfe0_base = mfe_ioremap_byname(pdev, "mfe0", true);
	if (IS_ERR(d->mfe0_base))
		return PTR_ERR(d->mfe0_base);

	d->mfe1_base = mfe_ioremap_byname(pdev, "mfe1", true);
	if (IS_ERR(d->mfe1_base))
		return PTR_ERR(d->mfe1_base);

	d->clkgen_base = mfe_ioremap_byname(pdev, "clkgen", false);
	if (IS_ERR(d->clkgen_base))
		return PTR_ERR(d->clkgen_base);

	d->sram_pwr_base = mfe_ioremap_byname(pdev, "sram-pwr", false);
	if (IS_ERR(d->sram_pwr_base))
		return PTR_ERR(d->sram_pwr_base);

	d->pws_base = mfe_ioremap_byname(pdev, "pws", false);
	if (IS_ERR(d->pws_base))
		return PTR_ERR(d->pws_base);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ret = of_reserved_mem_device_init(dev);
	if (ret && ret != -ENODEV)
		return ret;

	d->irq = platform_get_irq(pdev, 0);
	if (d->irq < 0)
		return d->irq;

	mfe_hw_power(d, true);
	mfe_hw_sw_reset(d);

	ret = devm_request_threaded_irq(dev, d->irq, NULL, mfe_irq_handler,
					IRQF_ONESHOT, MFE_NAME, d);
	if (ret)
		goto err_pwr;

	ret = v4l2_device_register(dev, &d->v4l2_dev);
	if (ret)
		goto err_pwr;

	d->m2m_dev = v4l2_m2m_init(&mfe_m2m_ops);
	if (IS_ERR(d->m2m_dev)) {
		ret = PTR_ERR(d->m2m_dev);
		goto err_v4l2;
	}

	strscpy(d->vfd.name, MFE_NAME, sizeof(d->vfd.name));
	d->vfd.fops = &mfe_fops;
	d->vfd.ioctl_ops = &mfe_ioctl_ops;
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
	dev_info(dev, "registered /dev/video%d (MFE H.264 encoder, irq %d)\n",
		 d->vfd.num, d->irq);
	return 0;

err_m2m:
	v4l2_m2m_release(d->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&d->v4l2_dev);
err_pwr:
	mfe_hw_power(d, false);
	of_reserved_mem_device_release(dev);
	return ret;
}

static void mso9385_mfe_remove(struct platform_device *pdev)
{
	struct mso9385_mfe_dev *d = platform_get_drvdata(pdev);

	timer_delete_sync(&d->watchdog);
	video_unregister_device(&d->vfd);
	v4l2_m2m_release(d->m2m_dev);
	v4l2_device_unregister(&d->v4l2_dev);
	mfe_hw_sw_reset(d);
	mfe_hw_power(d, false);
	of_reserved_mem_device_release(d->dev);
}

static const struct of_device_id mso9385_mfe_dt_ids[] = {
	{ .compatible = "mstar,mso9385-mfe" },
	{ }
};
MODULE_DEVICE_TABLE(of, mso9385_mfe_dt_ids);

static struct platform_driver mso9385_mfe_driver = {
	.probe = mso9385_mfe_probe,
	.remove = mso9385_mfe_remove,
	.driver = {
		.name = MFE_NAME,
		.of_match_table = mso9385_mfe_dt_ids,
	},
};
module_platform_driver(mso9385_mfe_driver);

MODULE_AUTHOR("CM311-3 Linux 6.18 Port");
MODULE_DESCRIPTION("MStar MSO9385 MFE H.264 V4L2 M2M Video Encoder Driver");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS("DMA_BUF");
