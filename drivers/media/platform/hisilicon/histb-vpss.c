// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon Hi3798CV200 / Hi3798MV310 video post-processing subsystem
 *
 * Each SoC uses its own BSP vpss_v4_0 register/channel implementation.
 */

#include <linux/bitfield.h>
#include <linux/build_bug.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "histb-media-smmu.h"
#include "histb-vpss.h"
#include <uapi/linux/histb-vpss.h>


#define HISTB_VPSS_CTRL			0x000
#define HISTB_VPSS_CTRL2		0x004
#define HISTB_VPSS_CTRL3		0x008
#define HISTB_VPSS_IMG_SIZE		0x018
#define HISTB_VPSS_ZME_OUTPUT_SIZE	0x02c
#define HISTB_VPSS_LB_Y_ADDR		0x094
#define HISTB_VPSS_LB_C_ADDR		0x098
#define HISTB_VPSS_LB_STRIDE		0x09c
#define HISTB_VPSS_REE_Y_ADDR		0x188
#define HISTB_VPSS_REE_C_ADDR		0x18c
#define HISTB_VPSS_REE_STRIDE		0x190
#define HISTB_VPSS_PRJV_CUR_ADDR	0x194
#define HISTB_VPSS_PRJH_CUR_ADDR	0x198
#define HISTB_VPSS_PRJCUR_STRIDE	0x19c
#define HISTB_VPSS_RGMV_CUR_ADDR	0x1a0
#define HISTB_VPSS_RGMV_NX1_ADDR	0x1a4
#define HISTB_VPSS_RGMV_STRIDE		0x1a8
#define HISTB_VPSS_BLKMV_CUR_ADDR	0x1ac
#define HISTB_VPSS_BLKMV_REF_ADDR	0x1b0
#define HISTB_VPSS_BLKMV_STRIDE	0x1b4
#define HISTB_VPSS_CUE_Y_ADDR		0x1bc
#define HISTB_VPSS_CUE_C_ADDR		0x1c0
#define HISTB_VPSS_CUE_STRIDE		0x1c4
#define HISTB_VPSS_PRJV_NX2_ADDR	0x1c8
#define HISTB_VPSS_PRJH_NX2_ADDR	0x1cc
#define HISTB_VPSS_PRJNX2_STRIDE	0x1d0
#define HISTB_VPSS_RGMV_NX2_ADDR	0x1d4
#define HISTB_VPSS_RGMVNX2_STRIDE	0x1d8
#define HISTB_VPSS_BLKMV_NX1_ADDR	0x1dc
#define HISTB_VPSS_BLKMVNX1_STRIDE	0x1e0
#define HISTB_VPSS_RFR_Y_ADDR		0x144
#define HISTB_VPSS_RFR_C_ADDR		0x148
#define HISTB_VPSS_RFR_STRIDE		0x14c
#define HISTB_VPSS_CTRL_MCDI_EN		BIT(8)
#define HISTB_VPSS_CTRL_MEDS_EN		BIT(9)
#define HISTB_VPSS_STT_W_ADDR		0x170
#define HISTB_VPSS_MAD_R_ADDR		0x1e4
#define HISTB_VPSS_MAD_W_ADDR		0x1e8
#define HISTB_VPSS_SNR_MAD_R_ADDR	0x1ec
#define HISTB_VPSS_MAD_STRIDE		0x1f0
#define HISTB_VPSS_BLKMV_NX2_ADDR	0x1f4
#define HISTB_VPSS_BLKMVNX2_STRIDE	0x1f8
#define HISTB_VPSS_TNR_ADDR		0x210
#define HISTB_VPSS_TNR_CLUT_ADDR		0x214
#define HISTB_VPSS_TNR_PARAM_BASE	0x3800
#define HISTB_VPSS_TNR_CLUT_BASE		0x3b00
#define HISTB_VPSS_VHD0_CTRL		0x150
#define HISTB_VPSS_VHD0_SIZE		0x154
#define HISTB_VPSS_VHD0_Y_ADDR		0x158
#define HISTB_VPSS_VHD0_C_ADDR		0x15c
#define HISTB_VPSS_VHD0_STRIDE		0x160
#define HISTB_VPSS_CTRL2_VHD0_FORMAT	GENMASK(15, 12)
/* The hardware uses one 4:2:0 code for NV12/NV21; UV invert selects order. */
#define HISTB_VPSS_FMT_420		0
/*
 * CV200 default DEI register tuning block:
 *   0x1000 die_l_mode=0 die_c_mode=0 ma_only=0 mc_only=0 ...
 *   0x1004 chroma_mf_offset=8 rec_mode_en=1 motion_iir_en=1 frame_motion_smooth_en=1
 *   0x1008 ver_min_inten=-320 dir_inten_ver=2
 *   0x100c range_scale=2
 *   0x1010 ck1_gain=8 ck1_range_gain=2 ck1_max_range=30
 */
#define HISTB_VPSS_NODE_ID		0x0f8
#define HISTB_VPSS_INT_MASK		0x0fc
#define HISTB_VPSS_INPUT_CTRL		0x130
#define HISTB_VPSS_INPUT_Y_ADDR		0x134
#define HISTB_VPSS_INPUT_C_ADDR		0x138
#define HISTB_VPSS_INPUT_STRIDE		0x13c
#define HISTB_VPSS_OUTPUT_CTRL		0x150
#define HISTB_VPSS_OUTPUT_SIZE		0x154
#define HISTB_VPSS_OUTPUT_Y_ADDR	0x158
#define HISTB_VPSS_OUTPUT_C_ADDR	0x15c
#define HISTB_VPSS_OUTPUT_STRIDE	0x160
#define HISTB_VPSS_ZME_LH_COEF_ADDR	0x200
#define HISTB_VPSS_ZME_LV_COEF_ADDR	0x204
#define HISTB_VPSS_ZME_CH_COEF_ADDR	0x208
#define HISTB_VPSS_ZME_CV_COEF_ADDR	0x20c
#define HISTB_VPSS_RCH_BYPASS		0x280
#define HISTB_VPSS_WCH_BYPASS		0x284
#define HISTB_VPSS_SMMU_CTRL		0xf000
#define HISTB_VPSS_SMMU_SCB_TTBR	0xf208
#define HISTB_VPSS_SMMU_CB_TTBR		0xf20c
#define HISTB_VPSS_SMMU_ERR_RD_ADDR	0xf304
#define HISTB_VPSS_SMMU_ERR_WR_ADDR	0xf308
/* De-interlacer field registers, in groups of four: control, Y, C, stride. */
#define HISTB_VPSS_DEI_CUR_CTRL		0x100
#define HISTB_VPSS_DEI_CURYADDR		0x104
#define HISTB_VPSS_DEI_CURCADDR		0x108
#define HISTB_VPSS_DEI_CURSTRIDE	0x10c
#define HISTB_VPSS_DEI_REF_CTRL		0x110
#define HISTB_VPSS_DEI_REFYADDR		0x114
#define HISTB_VPSS_DEI_REFCADDR		0x118
#define HISTB_VPSS_DEI_REFSTRIDE	0x11c
#define HISTB_VPSS_DEI_NXT1_CTRL	0x120
#define HISTB_VPSS_DEI_NXT1YADDR	0x124
#define HISTB_VPSS_DEI_NXT1CADDR	0x128
#define HISTB_VPSS_DEI_NXT1STRIDE	0x12c
#define HISTB_VPSS_DEI_NXT2_CTRL	0x130
#define HISTB_VPSS_DEI_NXT2YADDR	0x134
#define HISTB_VPSS_DEI_NXT2CADDR	0x138
#define HISTB_VPSS_DEI_NXT2STRIDE	0x13c
#define HISTB_VPSS_DEI_PARAM_BASE	0x1000
/* VPSS_DIESTA: the de-interlacer's state, height and chroma counters. */
#define HISTB_VPSS_DIESTA		0x1028
#define HISTB_VPSS_DIECTRL		0x1000
#define HISTB_VPSS_DIE_RST		BIT(17)	/* DIECTRL.die_rst */
/* Port path registers VPSS_HAL_SetPortCfg() always programs. */
#define HISTB_VPSS_VHD0CROP_POS		0x024
#define HISTB_VPSS_VHD0CROP_SIZE	0x028
#define HISTB_VPSS_VHD0LBA_DSIZE	0x030
#define HISTB_VPSS_VHD0LBA_VFPOS	0x034
#define HISTB_VPSS_VHD0LBA_BK		0x038
#define HISTB_VPSS_CTRL3_VHD0_CROP_EN	BIT(17)
#define HISTB_VPSS_CTRL3_VHD0_LBA_EN	BIT(20)
/* System registers the engine may or may not copy out of the node. */
#define HISTB_VPSS_PFCNT		0x310
#define HISTB_VPSS_MACCFG		0x318
#define HISTB_VPSS_FTCONFIG		0x320
#define HISTB_VPSS_BUSCTRL		0x344
#define GK6323_VPSS_CK_GT_EN		0x348
#define GK6323_VPSS_HARD_CK_GT_EN	0x354
/* GK6323 factory VPSS node & SMMU register offsets (disassembled from OEM kernel). */
#define GK6323_VPSS_RCH_BYPASS		0x010
#define GK6323_VPSS_WCH_BYPASS		0x014
#define GK6323_VPSS_VHD0_ZME_OSIZE	0x018
#define GK6323_VPSS_VHD0_SCL_LH		0x01c
#define GK6323_VPSS_VHD0_SCL_LV		0x020
#define GK6323_VPSS_VHD0_SCL_CH		0x024
#define GK6323_VPSS_VHD0_SCL_CV		0x028
#define GK6323_VPSS_ZME_CFG_ADDR	0x03c
#define GK6323_VPSS_VHD0_CROP_SIZE	0x688
#define GK6323_VPSS_VHD0_CROP_POS	0x68c
#define GK6323_VPSS_VHD0_LBA_DSIZE	0x690
#define GK6323_VPSS_VHD0_LBA_VFPOS	0x694
#define GK6323_VPSS_VHD0_LBA_BK		0x698
#define GK6323_VPSS_SMMU_INTS		0xf014
#define GK6323_VPSS_SMMU_INTS_CLR	0xf01c
#define GK6323_VPSS_SMMU_INTNS		0xf024
#define GK6323_VPSS_SMMU_INTNS_CLR	0xf02c
#define GK6323_VPSS_RCH_EN		BIT(31)
#define GK6323_VPSS_RCH_LM_RMODE_PROG	BIT(23)
#define GK6323_VPSS_RCH_UV_INVERT	BIT(20)
#define GK6323_VPSS_WCH_EN		BIT(31)
#define GK6323_VPSS_WCH_FLIP		BIT(18)
#define GK6323_VPSS_WCH_MIRROR		BIT(17)
#define GK6323_VPSS_WCH_UV_INVERT	BIT(16)

/* VPSS_CTRL */
#define HISTB_VPSS_CTRL_DEI_EN		BIT(7)
#define HISTB_VPSS_CTRL_MCDI_EN		BIT(8)
#define HISTB_VPSS_CTRL_MEDS_EN		BIT(9)
#define HISTB_VPSS_CTRL_IFMD_EN		BIT(25)
#define HISTB_VPSS_CTRL_BFIELD_FIRST	BIT(29)
#define HISTB_VPSS_CTRL_BFIELD_MODE	BIT(30)

/* VPSS_DIECTRL */
#define HISTB_VPSS_DIE_EDGE_SMOOTH_EN	BIT(20)
#define HISTB_VPSS_DIE_L_MODE		GENMASK(27, 26)
#define HISTB_VPSS_DIE_C_MODE		GENMASK(25, 24)
#define HISTB_VPSS_DIE_OUT_SEL_C	BIT(28)
#define HISTB_VPSS_DIE_OUT_SEL_L	BIT(29)

/* Field control: bit for "this field is in the decoder's tile format". */
#define HISTB_VPSS_DEI_TILE_FORMAT	BIT(4)	/* VPSS_NXT2_CTRL.nxt2_tile_format */
#define HISTB_VPSS_DEI_DCMP_EN		BIT(31)	/* nxt2_dcmp_en: must stay clear */
#define HISTB_VPSS_CTRL2_IN_FORMAT	GENMASK(20, 16)
#define HISTB_VPSS_CTRL2_IN_PIX_BITW	BIT(21)
#define HISTB_VPSS_CTRL2_REF_NXT_BITW	BIT(22)
#define HISTB_VPSS_CTRL2_RFR_PIX_BITW	BIT(23)
#define HISTB_VPSS_CTRL3_PRE_VFIR_MODE	GENMASK(5, 4)
#define HISTB_VPSS_CTRL3_PRE_VFIR_EN	BIT(6)
#define HISTB_VPSS_CTRL3_IN_CROP_EN	BIT(16)
#define HISTB_VPSS_REFSIZE		0x014
#define HISTB_VPSS_CTRL_PROT		GENMASK(24, 23)	/* prot is 2 bits */
#define HISTB_VPSS_CTRL_PROT_NONSECURE	BIT(24)
#define HISTB_VPSS_CTRL_IMG_PRO_MODE	GENMASK(28, 27)
#define HISTB_VPSS_CTRL_IGBM_EN		BIT(26)
#define HISTB_VPSS_CTRL_BFIELD		BIT(31)
#define HISTB_VPSS_DEI_ADDR		0x258
/*
 * Algorithm parameter block addresses.  VPSS_HAL_SetAlgParaAddr() in the
 * BSP programs both of these for every node it builds, so every node that
 * enables dbm_en carries a valid address; the address it writes is the
 * offset of the block's first register inside the node image, minus one
 * word, because the block fetcher counts the register that holds the
 * address as the first word of the block.
 */
#define HISTB_VPSS_SNR_ADDR		0x218
#define HISTB_VPSS_DBM_ADDR		0x21c
#define HISTB_VPSS_DB_PARA		0x2500
#define HISTB_VPSS_SNR_PARA		0x3000
#define HISTB_VPSS_RAW_INT		0x30c
#define HISTB_VPSS_EOF_CNT		0x330
/*
 * VPSS_DIECTRL, at offset 0x1000 inside the node image; the block is handed
 * that offset through VPSS_DEI_ADDR and fetches the tuning block itself.
 * U_VPSS_DIECTRL:
 *   edge_smooth_ratio[15:8] edge_smooth_en[20] ma_only[21] mc_only[22]
 *   die_c_mode[25:24] die_l_mode[27:26] die_out_sel_c[28] die_out_sel_l[29]
 */

#define HISTB_VPSS_ST_RD_ADDR		0x164
#define HISTB_VPSS_ST_WR_ADDR		0x168
#define HISTB_VPSS_ST_STRIDE		0x16c
#define HISTB_VPSS_DEI_ST_SLOTS		3
/* One CV200 statistics-writeback image (VPSS_STTWBC_SIZE in the BSP). */
#define HISTB_VPSS_STT_W_SIZE		SZ_32K
#define HISTB_VPSS_CTRL_TNR_EN		BIT(18)
#define HISTB_VPSS_CTRL_SNR_EN		BIT(17)
#define HISTB_VPSS_CTRL_RFR_EN		BIT(19)
#define HISTB_VPSS_CTRL_DBM_EN		BIT(11)
#define HISTB_VPSS_DEI_IN_FMT_NV12_TILE	3

/* The BSP bypasses the de-interlacer above these (vpss_in_3798cv200.c). */
#define HISTB_VPSS_DEI_MAX_WIDTH	1920
#define HISTB_VPSS_DEI_MAX_HEIGHT	1088

#define HISTB_VPSS_ZME_ADDR		0x240
#define HISTB_VPSS_NEXT			0x2fc
#define HISTB_VPSS_START		0x300
#define HISTB_VPSS_INT_STATE		0x304
#define HISTB_VPSS_INT_CLEAR		0x308
#define HISTB_VPSS_MISC			0x314
#define HISTB_VPSS_TIMEOUT		0x31c

#define HISTB_VPSS_ZME_HSP		0x2000
#define HISTB_VPSS_ZME_HL_OFFSET	0x2004
#define HISTB_VPSS_ZME_HC_OFFSET	0x2008
#define HISTB_VPSS_ZME_VSP		0x200c
#define HISTB_VPSS_ZME_VSR		0x2010
#define HISTB_VPSS_ZME_V_OFFSET		0x2014

#define HISTB_VPSS_CTRL_OUTPUT_EN	BIT(3)
#define HISTB_VPSS_CTRL_FOUR_PIX	BIT(20)
#define HISTB_VPSS_CTRL3_ZME_EN		BIT(3)
#define HISTB_VPSS_CTRL_ROTATE_270	BIT(21)
#define HISTB_VPSS_CTRL_ROTATE_EN	BIT(22)
#define HISTB_VPSS_CTRL_ROTATE_Y		BIT(27)
#define HISTB_VPSS_CTRL_ROTATE_C		BIT(28)
#define HISTB_VPSS_INPUT_TILE		BIT(4)
#define HISTB_VPSS_OUTPUT_MIRROR	BIT(4)
#define HISTB_VPSS_OUTPUT_FLIP		BIT(5)
#define HISTB_VPSS_OUTPUT_10BIT		BIT(6)
#define HISTB_VPSS_OUTPUT_DITHER	BIT(7)
#define HISTB_VPSS_OUTPUT_UV_INVERT	BIT(8)
#define HISTB_VPSS_OUTPUT_DITHER_ROUND	BIT(10)

#define HISTB_VPSS_ZME_H_RATIO_PRECISION	BIT(20)
#define HISTB_VPSS_ZME_V_RATIO_PRECISION	BIT(12)
#define HISTB_VPSS_ZME_MAX_REDUCTION	16

/* CV200 linear frame node and the separately selected UHD input mode. */
#define HISTB_VPSS_CV200_MIN_DIM		64
#define HISTB_VPSS_CV200_MAX_WIDTH	1920
#define HISTB_VPSS_CV200_MAX_HEIGHT	1088
#define HISTB_VPSS_CV200_UHD_WIDTH	3840
#define HISTB_VPSS_CV200_UHD_HEIGHT	2160
#define HISTB_VPSS_CV200_IN_PITCH_ALIGN	16
#define HISTB_VPSS_CV200_UHD_PITCH_ALIGN	64
#define HISTB_VPSS_CV200_OUT_PITCH_ALIGN	64
#define HISTB_VPSS_CV200_DMA_ALIGN	64
#define HISTB_VPSS_CV200_ROTATE_ALIGN	16

#define HISTB_VPSS_ZME_H_LUMA_EN		BIT(31)
#define HISTB_VPSS_ZME_H_CHROMA_EN	BIT(30)
#define HISTB_VPSS_ZME_H_LUMA_FIR_EN	BIT(26)
#define HISTB_VPSS_ZME_H_CHROMA_FIR_EN	BIT(25)
#define HISTB_VPSS_ZME_V_LUMA_EN		BIT(31)
#define HISTB_VPSS_ZME_V_CHROMA_EN	BIT(30)
#define HISTB_VPSS_ZME_V_LUMA_FIR_EN	BIT(24)
#define HISTB_VPSS_ZME_V_CHROMA_FIR_EN	BIT(23)
#define HISTB_VPSS_ZME_FMT_420_IN	BIT(19)
#define HISTB_VPSS_ZME_FMT_420_OUT	BIT(21)

#define HISTB_VPSS_INT_EOF		BIT(0)
#define HISTB_VPSS_INT_TIMEOUT		BIT(1)
#define HISTB_VPSS_INT_BUS_WRITE	BIT(2)
#define HISTB_VPSS_INT_EOF_END		BIT(3)
#define HISTB_VPSS_INT_DCMP		BIT(5)
#define HISTB_VPSS_INT_BUS_READ		BIT(6)
#define HISTB_VPSS_INT_IP_USED		BIT(7)
#define HISTB_VPSS_INT_IP_USING	BIT(8)
#define HISTB_VPSS_INT_DONE		(HISTB_VPSS_INT_EOF_END | \
					 HISTB_VPSS_INT_IP_USED)
#define HISTB_VPSS_INT_ERROR		(HISTB_VPSS_INT_TIMEOUT | \
					 HISTB_VPSS_INT_BUS_WRITE | \
					 HISTB_VPSS_INT_DCMP | \
					 HISTB_VPSS_INT_BUS_READ | \
					 HISTB_VPSS_INT_IP_USING)
#define HISTB_VPSS_INT_ALL		GENMASK(8, 0)

#define HISTB_VPSS_NODE_SIZE		SZ_64K
#define HISTB_VPSS_ZME_COEF_SIZE		SZ_4K
#define HISTB_VPSS_ZME_COEF_SLOT_SIZE	0x100
#define HISTB_VPSS_TOTAL_NODE_SIZE		(HISTB_VPSS_NODE_SIZE + HISTB_VPSS_ZME_COEF_SIZE)
#define HISTB_VPSS_ZME_HL_UP_OFFSET	0x000
#define HISTB_VPSS_ZME_HL_EXACT_OFFSET	0x100
#define HISTB_VPSS_ZME_HL_MID_OFFSET	0x200
#define HISTB_VPSS_ZME_HL_LOW_OFFSET	0x300
#define HISTB_VPSS_ZME_4T_EXACT_OFFSET	0x400
#define HISTB_VPSS_ZME_4T_MID_OFFSET	0x500
#define HISTB_VPSS_ZME_4T_LOW_OFFSET	0x600
#define HISTB_VPSS_ZME_HL8_BYTES	(17 * 3 * sizeof(__le32))
#define HISTB_VPSS_ZME_4T_BYTES		(17 * 2 * sizeof(__le32))
#define HISTB_VPSS_MISC_DEFAULT	0x03006466
#define HISTB_VPSS_JOB_TIMEOUT_MS	1000
#define HISTB_VPSS_CORE_RATE		400000000UL

/* MV310: active common/drv/include/hi3798mv310/hi_reg_vpss.h. */
#define MV310_VPSS_DEI_ADDR		0x40
#define MV310_VPSS_NODE_ID		0x2f8
#define MV310_VPSS_INT_MASK		0x324
#define MV310_VPSS_MST_OUTSTANDING	0x400
#define MV310_VPSS_MST_CTRL		0x404
#define MV310_VPSS_CHN_CFG		0x5000
#define MV310_VPSS_STT_ADDR		0x5010
#define MV310_VPSS_CF_CTRL		0x5080
#define MV310_VPSS_CF_SIZE		0x5088
#define MV310_VPSS_CF_Y			0x5094
#define MV310_VPSS_CF_C			0x509c
#define MV310_VPSS_CF_STRIDE		0x50c8
#define MV310_VPSS_CF_LOW_Y		0x50d4
#define MV310_VPSS_CF_LOW_C		0x50dc
#define MV310_VPSS_CF_LOW_STRIDE		0x50e0
#define MV310_VPSS_P1_CTRL		0x5100
#define MV310_VPSS_P1_Y			0x5114
#define MV310_VPSS_P1_C			0x511c
#define MV310_VPSS_P1_STRIDE		0x5148
#define MV310_VPSS_P2_CTRL		0x5180
#define MV310_VPSS_P2_Y			0x5194
#define MV310_VPSS_P2_C			0x519c
#define MV310_VPSS_P2_STRIDE		0x51c8
#define MV310_VPSS_P3_CTRL		0x5200
#define MV310_VPSS_P3_Y			0x5214
#define MV310_VPSS_P3_C			0x521c
#define MV310_VPSS_P3_STRIDE		0x5248
#define MV310_VPSS_DI_RST_CTRL		0x5320
#define MV310_VPSS_DI_RST_SIZE		0x5324
#define MV310_VPSS_DI_RST_ADDR		0x532c
#define MV310_VPSS_DI_RST_STRIDE	0x5330
#define MV310_VPSS_OUT_CTRL		0x5800
#define MV310_VPSS_OUT_Y			0x580c
#define MV310_VPSS_OUT_C			0x5814
#define MV310_VPSS_OUT_STRIDE		0x5818
#define MV310_VPSS_OUT_SIZE		0x5830
#define MV310_VPSS_DI_WST_CTRL		0x58e0
#define MV310_VPSS_DI_WST_ADDR		0x58e8
#define MV310_VPSS_DI_WST_STRIDE	0x58ec
#define MV310_VPSS_DI_WST_SIZE		0x58f0
#define MV310_VPSS_INT_ALL		GENMASK(6, 0)
#define MV310_VPSS_INT_ERROR		(BIT(1) | BIT(2) | BIT(5) | BIT(6))
#define MV310_VPSS_IRQ_ENABLE		(BIT(3) | MV310_VPSS_INT_ERROR)

static_assert(HISTB_VPSS_ZME_HL8_BYTES <= HISTB_VPSS_ZME_COEF_SLOT_SIZE);
static_assert(HISTB_VPSS_ZME_4T_BYTES <= HISTB_VPSS_ZME_COEF_SLOT_SIZE);
static_assert(HISTB_VPSS_ZME_4T_LOW_OFFSET +
	      HISTB_VPSS_ZME_COEF_SLOT_SIZE <= HISTB_VPSS_ZME_COEF_SIZE);

struct histb_vpss;
struct histb_vpss_backend {
	bool mv310;
	bool gk6323;
	u32 int_mask_reg;
	u32 int_done;
	u32 int_error;
	u32 int_all;
	u32 irq_enable;
	unsigned long dma_bits;
	bool (*dma_valid)(struct histb_vpss *vpss, dma_addr_t dma, size_t size);
	void (*init)(struct histb_vpss *vpss);
	void (*load_coefficients)(struct histb_vpss *vpss);
	int (*detile)(struct histb_vpss *vpss,
			     const struct histb_vpss_frame *frame);
};

struct histb_vpss {
	const struct histb_vpss_backend *backend;
	struct device *dev;
	void __iomem *regs;
	struct clk *clock;
	struct reset_control *reset;
	int irq;
	bool mv310;
	dma_addr_t stt_dma;

	phys_addr_t regs_phys;
	__le32 *node;
	dma_addr_t node_dma;
	__le32 *zme_coef;
	dma_addr_t zme_coef_dma;
	void *staging_cpu;
	dma_addr_t staging_dma;
	size_t staging_size;

	/* Motion-statistics ring the de-interlacer reads from and writes to. */
	void *dei_st_cpu;
	dma_addr_t dei_st_dma;
	size_t dei_st_size;
	u32 dei_st_seq;

	struct histb_media_smmu smmu;
	struct mutex lock;
	struct completion completion;
	u32 irq_state;
	bool clock_enabled;
	bool engine_faulted;
	/* Protected by lock; excludes both internal callers and the video node. */
	bool quiescing;
	struct v4l2_device v4l2_dev;
	struct v4l2_m2m_dev *m2m_dev;
	struct video_device vfd;
	struct mutex dev_mutex;
};

/* Progressive frame-mode feedback belongs to one M2M stream, not the IP. */
struct histb_vpss_nr {
	void *cpu;
	dma_addr_t dma;
	size_t frame_size;
	size_t mad_size;
	u32 stride;
	u32 mad_stride;
	u8 next;
	bool valid;
};

struct histb_vpss_transform {
	u32 rotation;
	u32 flips;
	u8 input_format;
	u8 output_format;
	struct v4l2_rect crop;
};

/* CV200 VPSS_CTRL2 input codes; VHD0 accepts only the two semiplanar ones. */
enum histb_vpss_format {
	HISTB_VPSS_SP420 = 0,
	HISTB_VPSS_SP422 = 1,
	HISTB_VPSS_PACKED_YUYV = 0xb,
	HISTB_VPSS_PACKED_YVYU = 0xc,
	HISTB_VPSS_PACKED_UYVY = 0xd,
};

static enum histb_vpss_format histb_vpss_format(u32 fourcc)
{
	switch (fourcc) {
	case V4L2_PIX_FMT_NV16:
	case V4L2_PIX_FMT_NV61:
		return HISTB_VPSS_SP422;
	case V4L2_PIX_FMT_YUYV:
		return HISTB_VPSS_PACKED_YUYV;
	case V4L2_PIX_FMT_YVYU:
		return HISTB_VPSS_PACKED_YVYU;
	case V4L2_PIX_FMT_UYVY:
		return HISTB_VPSS_PACKED_UYVY;
	default:
		return HISTB_VPSS_SP420;
	}
}

static bool histb_vpss_vu(u32 fourcc)
{
	return fourcc == V4L2_PIX_FMT_NV21 || fourcc == V4L2_PIX_FMT_NV61;
}

static void histb_vpss_node_write(struct histb_vpss *vpss, u32 reg,
					  u32 value);
static void histb_vpss_load_pq(struct histb_vpss *vpss, u32 width);

static u32 histb_vpss_int_mask_reg(const struct histb_vpss *vpss)
{
	return vpss->backend->int_mask_reg;
}

static bool histb_vpss_cv200_dma_valid(struct histb_vpss *vpss,
				       dma_addr_t dma, size_t size)
{
	return histb_media_smmu_dma_range_valid(dma, size);
}

static bool histb_vpss_mv310_dma_valid(struct histb_vpss *vpss,
				       dma_addr_t dma, size_t size)
{
	return size && dma <= U32_MAX && size - 1 <= U32_MAX - dma;
}

static bool histb_vpss_dma_valid(struct histb_vpss *vpss,
			       dma_addr_t dma, size_t size)
{
	return vpss->backend->dma_valid(vpss, dma, size);
}

static void histb_vpss_mv310_init(struct histb_vpss *vpss)
{
	/* BSP SetMacCfg: read=15, write=7, arb=1, MID=1, split=256.
	 * cas_mmu_bypass also makes the linked-list fetch use physical DMA.
	 */
	writel(0x7f, vpss->regs + MV310_VPSS_MST_OUTSTANDING);
	writel(BIT(10) | BIT(8) | BIT(4) | 1,
	       vpss->regs + MV310_VPSS_MST_CTRL);
	writel(BIT(0), vpss->regs + HISTB_VPSS_SMMU_CTRL);
	writel(U32_MAX, vpss->regs + HISTB_VPSS_TIMEOUT);
	writel(vpss->backend->irq_enable,
	       vpss->regs + MV310_VPSS_INT_MASK);
	writel(vpss->backend->int_all, vpss->regs + HISTB_VPSS_INT_CLEAR);
}

static void histb_vpss_program_smmu(struct histb_vpss *vpss, bool enable)
{
	if (vpss->backend->mv310) {
		writel(BIT(0), vpss->regs + HISTB_VPSS_SMMU_CTRL);
		return;
	}

	if (!enable || !histb_media_smmu_ready(&vpss->smmu)) {
		writel(BIT(0), vpss->regs + HISTB_VPSS_SMMU_CTRL);
		return;
	}

	writel(lower_32_bits(histb_media_smmu_pt_dma(&vpss->smmu)),
	       vpss->regs + HISTB_VPSS_SMMU_SCB_TTBR);
	writel(lower_32_bits(histb_media_smmu_pt_dma(&vpss->smmu)),
	       vpss->regs + HISTB_VPSS_SMMU_CB_TTBR);
	writel(lower_32_bits(histb_media_smmu_err_rd_dma(&vpss->smmu)),
	       vpss->regs + HISTB_VPSS_SMMU_ERR_RD_ADDR);
	writel(lower_32_bits(histb_media_smmu_err_wr_dma(&vpss->smmu)),
	       vpss->regs + HISTB_VPSS_SMMU_ERR_WR_ADDR);
	wmb();
	writel(BIT(3), vpss->regs + HISTB_VPSS_SMMU_CTRL);
}

/*
 * GK6323 factory evidence establishes the VPSS register window, the 0x7e
 * interrupt mask and the linear RCH/WCH path.  It does not establish the
 * MV310 outstanding/MST programming, so do not copy those writes here.
 * The existing identity media-SMMU helper is used only for the proven
 * non-secure DMA window; compressed and private allocator contracts remain
 * outside this backend.
 */
static void histb_vpss_gk6323_init(struct histb_vpss *vpss)
{
	/* Match factory vpss_hal_set_clock_en + vpss_hal_set_mac_cfg + vpss_func_cfg_smmu. */
	writel(readl(vpss->regs + GK6323_VPSS_CK_GT_EN) | BIT(31),
	       vpss->regs + GK6323_VPSS_CK_GT_EN);
	writel((readl(vpss->regs + GK6323_VPSS_HARD_CK_GT_EN) & ~BIT(1)) | BIT(0),
	       vpss->regs + GK6323_VPSS_HARD_CK_GT_EN);
	writel(0x7f, vpss->regs + MV310_VPSS_MST_OUTSTANDING);
	writel(BIT(8) | BIT(4) | 1, vpss->regs + MV310_VPSS_MST_CTRL);
	histb_vpss_program_smmu(vpss, true);
	if (histb_media_smmu_ready(&vpss->smmu)) {
		writel((3 << 16) | BIT(3), vpss->regs + HISTB_VPSS_SMMU_CTRL);
		writel(0xf, vpss->regs + GK6323_VPSS_SMMU_INTNS_CLR);
	}
	writel(U32_MAX, vpss->regs + HISTB_VPSS_TIMEOUT);
	writel(vpss->backend->irq_enable,
	       vpss->regs + vpss->backend->int_mask_reg);
	writel(vpss->backend->int_all,
	       vpss->regs + HISTB_VPSS_INT_CLEAR);
}

static void histb_vpss_program_node_smmu(struct histb_vpss *vpss)
{
	u32 bypass = histb_media_smmu_ready(&vpss->smmu) ? 0 : U32_MAX;

	histb_vpss_node_write(vpss, HISTB_VPSS_RCH_BYPASS, bypass);
	histb_vpss_node_write(vpss, HISTB_VPSS_WCH_BYPASS, bypass);
}

/* CV200 VPSS FIR tables: 17 stored phases; hardware mirrors the other 15. */
static const s16 histb_vpss_zme_hl8_up[17][8] = {
	{ 4, -22, 40, 468, 40, -22, 4, 0 },
	{ 3, -18, 26, 468, 54, -26, 5, 0 },
	{ 2, -14, 14, 466, 68, -30, 6, 0 },
	{ 2, -11, 2, 462, 84, -34, 7, 0 },
	{ 1, -7, -9, 457, 100, -38, 8, 0 },
	{ 1, -4, -18, 450, 116, -42, 9, 0 },
	{ 1, -2, -27, 443, 133, -46, 10, 0 },
	{ 0, 2, -35, 434, 151, -50, 10, 0 },
	{ 0, 4, -42, 425, 168, -54, 11, 0 },
	{ 0, 6, -49, 414, 186, -57, 12, 0 },
	{ 0, 8, -54, 401, 204, -60, 13, 0 },
	{ 0, 10, -58, 387, 222, -62, 13, 0 },
	{ 0, 11, -62, 374, 240, -65, 14, 0 },
	{ 0, 12, -65, 359, 258, -66, 14, 0 },
	{ 0, 13, -67, 344, 276, -68, 14, 0 },
	{ 0, 14, -68, 327, 293, -68, 14, 0 },
	{ 0, 14, -68, 310, 310, -68, 14, 0 },
};

static const s16 histb_vpss_zme_hl8_exact[17][8] = {
	{ 0, 0, 0, 511, 0, 0, 0, 0 },
	{ -1, 3, -12, 511, 14, -4, 1, 0 },
	{ -2, 6, -23, 509, 28, -8, 2, 0 },
	{ -2, 9, -33, 503, 44, -12, 3, 0 },
	{ -3, 11, -41, 496, 61, -16, 4, 0 },
	{ -3, 13, -48, 488, 79, -21, 5, -1 },
	{ -3, 14, -54, 477, 98, -25, 7, -2 },
	{ -4, 16, -59, 465, 118, -30, 8, -2 },
	{ -4, 17, -63, 451, 138, -35, 9, -1 },
	{ -4, 18, -66, 437, 158, -39, 10, -2 },
	{ -4, 18, -68, 421, 180, -44, 11, -2 },
	{ -4, 18, -69, 404, 201, -48, 13, -3 },
	{ -4, 18, -70, 386, 222, -52, 14, -2 },
	{ -4, 18, -70, 368, 244, -56, 15, -3 },
	{ -4, 18, -69, 348, 265, -59, 16, -3 },
	{ -4, 18, -67, 329, 286, -63, 16, -3 },
	{ -3, 17, -65, 307, 307, -65, 17, -3 },
};

static const s16 histb_vpss_zme_hl8_mid[17][8] = {
	{ -16, 0, 145, 254, 145, 0, -16, 0 },
	{ -16, -2, 140, 253, 151, 3, -17, 0 },
	{ -15, -5, 135, 253, 157, 5, -18, 0 },
	{ -14, -7, 129, 252, 162, 8, -18, 0 },
	{ -13, -9, 123, 252, 167, 11, -19, 0 },
	{ -13, -11, 118, 250, 172, 15, -19, 0 },
	{ -12, -12, 112, 250, 177, 18, -20, -1 },
	{ -11, -14, 107, 247, 183, 21, -20, -1 },
	{ -10, -15, 101, 245, 188, 25, -21, -1 },
	{ -9, -16, 96, 243, 192, 29, -21, -2 },
	{ -8, -18, 90, 242, 197, 33, -22, -2 },
	{ -8, -19, 85, 239, 202, 37, -22, -2 },
	{ -7, -19, 80, 236, 206, 41, -22, -3 },
	{ -7, -20, 75, 233, 210, 46, -22, -3 },
	{ -6, -21, 69, 230, 215, 50, -22, -3 },
	{ -5, -21, 65, 226, 219, 55, -22, -5 },
	{ -5, -21, 60, 222, 222, 60, -21, -5 },
};

static const s16 histb_vpss_zme_hl8_low[17][8] = {
	{ -18, 18, 144, 226, 144, 19, -17, -4 },
	{ -17, 16, 139, 226, 148, 21, -17, -4 },
	{ -17, 13, 135, 227, 153, 24, -18, -5 },
	{ -17, 11, 131, 226, 157, 27, -18, -5 },
	{ -17, 9, 126, 225, 161, 30, -17, -5 },
	{ -16, 6, 122, 225, 165, 33, -17, -6 },
	{ -16, 4, 118, 224, 169, 37, -17, -7 },
	{ -16, 2, 113, 224, 173, 40, -17, -7 },
	{ -15, 0, 109, 222, 177, 43, -17, -7 },
	{ -15, -1, 104, 220, 181, 47, -16, -8 },
	{ -14, -3, 100, 218, 185, 51, -16, -9 },
	{ -14, -5, 96, 217, 188, 54, -15, -9 },
	{ -14, -6, 91, 214, 192, 58, -14, -9 },
	{ -13, -7, 87, 212, 195, 62, -14, -10 },
	{ -13, -9, 83, 210, 198, 66, -13, -10 },
	{ -12, -10, 79, 207, 201, 70, -12, -11 },
	{ -12, -11, 74, 205, 205, 74, -11, -12 },
};

static const s16 histb_vpss_zme_4t_exact[17][4] = {
	{ 0, 511, 0, 0 }, { -19, 511, 21, -1 },
	{ -37, 509, 42, -2 }, { -51, 504, 64, -5 },
	{ -64, 499, 86, -9 }, { -74, 492, 108, -14 },
	{ -82, 484, 129, -19 }, { -89, 474, 152, -25 },
	{ -94, 463, 174, -31 }, { -97, 451, 196, -38 },
	{ -98, 438, 217, -45 }, { -98, 424, 238, -52 },
	{ -98, 409, 260, -59 }, { -95, 392, 280, -65 },
	{ -92, 376, 300, -72 }, { -88, 358, 320, -78 },
	{ -83, 339, 339, -83 },
};

static const s16 histb_vpss_zme_4t_mid[17][4] = {
	{ 103, 335, 103, -29 },
	{ 92, 335, 112, -27 },
	{ 84, 335, 121, -28 },
	{ 75, 334, 131, -28 },
	{ 67, 332, 141, -28 },
	{ 59, 329, 152, -28 },
	{ 51, 326, 162, -27 },
	{ 43, 323, 173, -27 },
	{ 36, 319, 183, -26 },
	{ 30, 313, 194, -25 },
	{ 23, 308, 204, -23 },
	{ 17, 301, 215, -21 },
	{ 12, 295, 225, -20 },
	{ 6, 288, 235, -17 },
	{ 2, 280, 244, -14 },
	{ -3, 271, 254, -10 },
	{ -7, 263, 263, -7 },
};

static const s16 histb_vpss_zme_4t_low[17][4] = {
	{ 120, 281, 120, -9 }, { 113, 281, 127, -9 },
	{ 106, 280, 134, -8 }, { 99, 279, 141, -7 },
	{ 92, 277, 148, -5 }, { 85, 275, 156, -4 },
	{ 79, 273, 162, -2 }, { 72, 270, 170, 0 },
	{ 66, 267, 177, 2 }, { 61, 263, 184, 4 },
	{ 56, 259, 191, 6 }, { 50, 255, 198, 9 },
	{ 44, 251, 205, 12 }, { 40, 246, 211, 15 },
	{ 34, 241, 218, 19 }, { 31, 235, 224, 22 },
	{ 26, 230, 230, 26 },
};

static u32 histb_vpss_node_read(struct histb_vpss *vpss, u32 reg)
{
	return le32_to_cpu(vpss->node[reg / sizeof(*vpss->node)]);
}

static void histb_vpss_dump_state(struct histb_vpss *vpss, const char *tag)
{
	static const u32 words[] = {
		HISTB_VPSS_CTRL, HISTB_VPSS_CTRL2, HISTB_VPSS_CTRL3,
		HISTB_VPSS_REFSIZE, HISTB_VPSS_IMG_SIZE,
		HISTB_VPSS_VHD0CROP_POS, HISTB_VPSS_VHD0CROP_SIZE,
		HISTB_VPSS_VHD0LBA_DSIZE, HISTB_VPSS_VHD0LBA_VFPOS,
		HISTB_VPSS_VHD0LBA_BK,
		HISTB_VPSS_STT_W_ADDR, HISTB_VPSS_ST_RD_ADDR,
		HISTB_VPSS_ST_WR_ADDR, HISTB_VPSS_ST_STRIDE,
		HISTB_VPSS_NEXT, HISTB_VPSS_START, HISTB_VPSS_INT_STATE,
		HISTB_VPSS_RAW_INT, HISTB_VPSS_PFCNT, HISTB_VPSS_MACCFG,
		HISTB_VPSS_TIMEOUT, HISTB_VPSS_FTCONFIG, HISTB_VPSS_EOF_CNT,
		HISTB_VPSS_BUSCTRL, HISTB_VPSS_DIECTRL, HISTB_VPSS_DIESTA,
		HISTB_VPSS_DEI_ADDR, HISTB_VPSS_MISC, HISTB_VPSS_INT_MASK,
		HISTB_VPSS_OUTPUT_CTRL, HISTB_VPSS_OUTPUT_SIZE,
		HISTB_VPSS_RCH_BYPASS, HISTB_VPSS_WCH_BYPASS,
		HISTB_VPSS_SMMU_CTRL, HISTB_VPSS_SMMU_SCB_TTBR,
		HISTB_VPSS_SMMU_CB_TTBR, HISTB_VPSS_SMMU_ERR_RD_ADDR,
		HISTB_VPSS_SMMU_ERR_WR_ADDR,
	};
	unsigned int i, q;

	if (vpss->backend->gk6323)
		dev_err(vpss->dev,
			"gk node=%pad ctrl=%#x ctrl3=%#x crop=%#x/%#x cf_y=%#x cf_c=%#x out_y=%#x out_c=%#x zme=%#x hsp=%#x vsp=%#x vsr=%#x next=%#x\n",
			&vpss->node_dma,
			histb_vpss_node_read(vpss, HISTB_VPSS_CTRL),
			histb_vpss_node_read(vpss, HISTB_VPSS_CTRL3),
			histb_vpss_node_read(vpss, HISTB_VPSS_VHD0CROP_POS),
			histb_vpss_node_read(vpss, HISTB_VPSS_VHD0CROP_SIZE),
			histb_vpss_node_read(vpss, MV310_VPSS_CF_Y),
			histb_vpss_node_read(vpss, MV310_VPSS_CF_C),
			histb_vpss_node_read(vpss, MV310_VPSS_OUT_Y),
			histb_vpss_node_read(vpss, MV310_VPSS_OUT_C),
			histb_vpss_node_read(vpss, HISTB_VPSS_ZME_ADDR),
			histb_vpss_node_read(vpss, HISTB_VPSS_ZME_HSP),
			histb_vpss_node_read(vpss, HISTB_VPSS_ZME_VSP),
			histb_vpss_node_read(vpss, HISTB_VPSS_ZME_VSR),
			histb_vpss_node_read(vpss, HISTB_VPSS_NEXT));
	dev_err(vpss->dev, "vpss[%s] state:\n", tag);
	for (i = 0; i < ARRAY_SIZE(words); i++)
		dev_err(vpss->dev, "vpss[%s] r[%03x]=%08x\n", tag,
			words[i], readl(vpss->regs + words[i]));
	for (q = 0x4000; q < 0x4100; q += 16)
		dev_err(vpss->dev, "vpss[%s] dbg[%04x]=%08x %08x %08x %08x\n",
			tag, q, readl(vpss->regs + q), readl(vpss->regs + q + 4),
			readl(vpss->regs + q + 8), readl(vpss->regs + q + 12));
}

static void histb_vpss_node_write(struct histb_vpss *vpss, u32 reg,
				  u32 value)
{
	vpss->node[reg / sizeof(*vpss->node)] = cpu_to_le32(value);
}

static u32 histb_vpss_pack_10bit(s16 c0, s16 c1, s16 c2)
{
	return ((u16)c0 & GENMASK(9, 0)) |
	       (((u16)c1 & GENMASK(9, 0)) << 10) |
	       (((u16)c2 & GENMASK(9, 0)) << 20);
}

static u32 histb_vpss_pack_16bit(s16 c0, s16 c1)
{
	return (u16)c0 | (u32)(u16)c1 << 16;
}

static void histb_vpss_load_zme_hl8(struct histb_vpss *vpss, u32 offset,
				     const s16 coef[17][8])
{
	__le32 *dst = (__le32 *)((u8 *)vpss->zme_coef + offset);
	u32 phase;

	for (phase = 0; phase < 17; phase++) {
		const s16 *c = coef[phase];

		dst[phase * 3] =
			cpu_to_le32(histb_vpss_pack_10bit(c[0], c[1], c[2]));
		dst[phase * 3 + 1] =
			cpu_to_le32(histb_vpss_pack_10bit(c[3], c[4], c[5]));
		dst[phase * 3 + 2] =
			cpu_to_le32(histb_vpss_pack_10bit(c[6], c[7], 0));
	}
}

static void histb_vpss_load_zme_4t(struct histb_vpss *vpss, u32 offset,
				    const s16 coef[17][4])
{
	__le32 *dst = (__le32 *)((u8 *)vpss->zme_coef + offset);
	u32 phase;

	for (phase = 0; phase < 17; phase++) {
		const s16 *c = coef[phase];

		dst[phase * 2] = cpu_to_le32(histb_vpss_pack_16bit(c[0], c[1]));
		dst[phase * 2 + 1] =
			cpu_to_le32(histb_vpss_pack_16bit(c[2], c[3]));
	}
}

static void histb_vpss_load_zme_coefficients(struct histb_vpss *vpss)
{
	memset(vpss->zme_coef, 0, HISTB_VPSS_ZME_COEF_SIZE);
	histb_vpss_load_zme_hl8(vpss, HISTB_VPSS_ZME_HL_UP_OFFSET,
				 histb_vpss_zme_hl8_up);
	histb_vpss_load_zme_hl8(vpss, HISTB_VPSS_ZME_HL_EXACT_OFFSET,
				 histb_vpss_zme_hl8_exact);
	histb_vpss_load_zme_hl8(vpss, HISTB_VPSS_ZME_HL_MID_OFFSET,
				 histb_vpss_zme_hl8_mid);
	histb_vpss_load_zme_hl8(vpss, HISTB_VPSS_ZME_HL_LOW_OFFSET,
				 histb_vpss_zme_hl8_low);
	histb_vpss_load_zme_4t(vpss, HISTB_VPSS_ZME_4T_EXACT_OFFSET,
				histb_vpss_zme_4t_exact);
	histb_vpss_load_zme_4t(vpss, HISTB_VPSS_ZME_4T_MID_OFFSET,
				histb_vpss_zme_4t_mid);
	histb_vpss_load_zme_4t(vpss, HISTB_VPSS_ZME_4T_LOW_OFFSET,
				histb_vpss_zme_4t_low);
}

static u32 histb_vpss_zme_hl8_offset(u32 input, u32 output)
{
	if (output > input)
		return HISTB_VPSS_ZME_HL_UP_OFFSET;
	if (output == input)
		return HISTB_VPSS_ZME_HL_EXACT_OFFSET;
	if ((u64)output * 2 >= input)
		return HISTB_VPSS_ZME_HL_MID_OFFSET;

	return HISTB_VPSS_ZME_HL_LOW_OFFSET;
}

static u32 histb_vpss_zme_4t_offset(u32 input, u32 output)
{
	if (output == input)
		return HISTB_VPSS_ZME_4T_EXACT_OFFSET;
	if (output > input || (u64)output * 2 >= input)
		return HISTB_VPSS_ZME_4T_MID_OFFSET;

	return HISTB_VPSS_ZME_4T_LOW_OFFSET;
}

/*
 * The BSP's VPSS_HAL_SetPortCfg() runs VHD0 through the ZME for every port,
 * including a 1:1 de-interlace output.  For a 1:1 conversion the vendor PQ
 * algorithm enables the four scaler channels but puts every FIR in copy
 * mode: bZmeMdHL/HC/VL/VC are all false when the ratios are exactly 1.0 and
 * the phase is zero.  Enabling the FIRs here exposes their vertical lead-in
 * at the top of every bottom-field result.  Program the vendor copy path and
 * the full-frame crop/LBA window.
 */
static void histb_vpss_config_dei_port(struct histb_vpss *vpss, u32 in_width,
				       u32 in_height, u32 out_width, u32 out_height)
{
	u32 hratio = div_u64((u64)in_width * HISTB_VPSS_ZME_H_RATIO_PRECISION, out_width);
	u32 vratio = div_u64((u64)in_height * HISTB_VPSS_ZME_V_RATIO_PRECISION, out_height);
	u32 hl_offset = histb_vpss_zme_hl8_offset(in_width, out_width);
	u32 vc_offset = histb_vpss_zme_4t_offset(in_height, out_height);
	u32 hc_offset = histb_vpss_zme_4t_offset(in_width, out_width);
	u32 ctrl3 = histb_vpss_node_read(vpss, HISTB_VPSS_CTRL3);

	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_OUTPUT_SIZE,
			      (out_height - 1) << 16 | (out_width - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_ADDR,
			      lower_32_bits(vpss->node_dma + HISTB_VPSS_ZME_HSP));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_LH_COEF_ADDR,
			      lower_32_bits(vpss->zme_coef_dma + hl_offset));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_LV_COEF_ADDR,
			      lower_32_bits(vpss->zme_coef_dma + vc_offset));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_CH_COEF_ADDR,
			      lower_32_bits(vpss->zme_coef_dma + hc_offset));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_CV_COEF_ADDR,
			      lower_32_bits(vpss->zme_coef_dma + vc_offset));
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HSP,
			      HISTB_VPSS_ZME_H_LUMA_EN |
			      HISTB_VPSS_ZME_H_CHROMA_EN | hratio);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HL_OFFSET, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HC_OFFSET, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_VSP,
			      HISTB_VPSS_ZME_V_LUMA_EN |
			      HISTB_VPSS_ZME_V_CHROMA_EN |
			      HISTB_VPSS_ZME_FMT_420_IN |
			      HISTB_VPSS_ZME_FMT_420_OUT);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_VSR, vratio);
	histb_vpss_node_write(vpss, HISTB_VPSS_ZME_V_OFFSET, 0);

	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0CROP_POS, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0CROP_SIZE,
			      (in_height - 1) << 16 | (in_width - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_DSIZE,
			      (out_height - 1) << 16 | (out_width - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_VFPOS, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_BK, 0x02080200);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL3,
			      ctrl3 | HISTB_VPSS_CTRL3_ZME_EN |
			      HISTB_VPSS_CTRL3_VHD0_CROP_EN |
			      HISTB_VPSS_CTRL3_VHD0_LBA_EN);
}

/* PERI_CRG60.vpss_srst_req also resets the VPSS DMA engines. */
static int histb_vpss_reset(struct histb_vpss *vpss)
{
	int ret;

	disable_irq(vpss->irq);
	writel(0, vpss->regs + histb_vpss_int_mask_reg(vpss));
	writel(vpss->backend->int_all,
	       vpss->regs + HISTB_VPSS_INT_CLEAR);
	ret = reset_control_assert(vpss->reset);
	if (ret)
		goto stop_clock;
	udelay(1);
	ret = reset_control_deassert(vpss->reset);
	if (ret)
		goto stop_clock;
	udelay(1);
	vpss->backend->init(vpss);
	goto enable_irq;

stop_clock:
	/* Do not let a failed reset leave DMA running on returned surfaces. */
	clk_disable_unprepare(vpss->clock);
	vpss->clock_enabled = false;
	vpss->engine_faulted = true;
	return ret;

enable_irq:
	enable_irq(vpss->irq);
	return ret;
}

static irqreturn_t histb_vpss_irq(int irq, void *data)
{
	struct histb_vpss *vpss = data;
	u32 state, smmu_ns = 0;

	state = readl(vpss->regs + HISTB_VPSS_INT_STATE) &
		vpss->backend->int_all;
	if (vpss->backend->gk6323)
		smmu_ns = readl(vpss->regs + GK6323_VPSS_SMMU_INTNS) & 0xf;
	if (!state && !smmu_ns)
		return IRQ_NONE;

	if (state)
		writel(state, vpss->regs + HISTB_VPSS_INT_CLEAR);
	if (smmu_ns) {
		dev_err_ratelimited(vpss->dev,
				    "GK6323 VPSS SMMU NS fault=%#x rd=%#x wr=%#x\n",
				    smmu_ns,
				    readl(vpss->regs + 0xf320),
				    readl(vpss->regs + 0xf324));
		writel(smmu_ns, vpss->regs + GK6323_VPSS_SMMU_INTNS_CLR);
		state |= vpss->backend->int_error;
	}
	vpss->irq_state |= state;
	if (state & (vpss->backend->int_done | vpss->backend->int_error))
		complete(&vpss->completion);

	return IRQ_HANDLED;
}

static size_t histb_vpss_output_stride(const struct histb_vpss_frame *frame)
{
	if (frame->output_ten_bit)
		return ALIGN(DIV_ROUND_UP((size_t)frame->width, 4) * 5, 64);

	return ALIGN(frame->width, 64);
}

static int histb_vpss_output_size(const struct histb_vpss_frame *frame,
				 size_t *size)
{
	size_t rows = frame->height;

	if (!frame->output_packed_yuv &&
	    check_add_overflow(rows, (size_t)frame->height / 2, &rows))
		return -EOVERFLOW;
	if (check_mul_overflow((size_t)frame->output_stride, rows, size))
		return -EOVERFLOW;

	return 0;
}

/*
 * CV200's Main10 tile surface is two NV12-sized regions: the high eight
 * bits, followed by the packed low two bits.  Keep the arithmetic here in
 * one place so the node builder and its caller agree on the addresses of the
 * low-bit planes, and so a malformed frame cannot wrap an address register.
 */
static int histb_vpss_input_size(const struct histb_vpss_frame *frame,
				 size_t *size)
{
	u32 input_height = frame->input_height ?: frame->height;
	u32 aligned_height;
	size_t high;
	size_t low;

	if (!frame->input_height_align)
		return -EINVAL;
	if (frame->input_ten_bit && frame->input_stride % 4)
		return -EINVAL;

	aligned_height = ALIGN(input_height, frame->input_height_align);
	if (check_mul_overflow((size_t)frame->input_stride, aligned_height,
			       &high))
		return -EOVERFLOW;
	if (check_mul_overflow(high, 3, &high))
		return -EOVERFLOW;
	high /= 2;
	if (!frame->input_ten_bit) {
		*size = high;
		return 0;
	}

	if (check_mul_overflow((size_t)frame->input_stride / 4,
			       aligned_height, &low))
		return -EOVERFLOW;
	if (check_mul_overflow(low, 3, &low))
		return -EOVERFLOW;
	low /= 2;
	if (check_add_overflow(high, low, size))
		return -EOVERFLOW;

	return 0;
}

static int histb_vpss_prepare_staging(struct histb_vpss *vpss,
				      const struct histb_vpss_frame *frame)
{
	size_t stride = histb_vpss_output_stride(frame);
	size_t size;

	if (check_mul_overflow(stride, (size_t)frame->height * 3 / 2, &size))
		return -EOVERFLOW;
	if (vpss->staging_cpu && vpss->staging_size >= size)
		return 0;

	if (vpss->staging_cpu)
		dma_free_noncoherent(vpss->dev, vpss->staging_size,
				     vpss->staging_cpu, vpss->staging_dma,
				     DMA_FROM_DEVICE);
	vpss->staging_cpu = dma_alloc_noncoherent(vpss->dev, size,
						  &vpss->staging_dma,
						     DMA_FROM_DEVICE, GFP_KERNEL);
	if (!vpss->staging_cpu) {
		vpss->staging_size = 0;
		return -ENOMEM;
	}
	vpss->staging_size = size;
	if (!histb_vpss_dma_valid(vpss, vpss->staging_dma, size)) {
		dma_free_noncoherent(vpss->dev, vpss->staging_size,
				     vpss->staging_cpu, vpss->staging_dma,
				     DMA_FROM_DEVICE);
		vpss->staging_cpu = NULL;
		vpss->staging_size = 0;
		return -ERANGE;
	}

	return 0;
}

/*
 * The de-interlacer keeps per-field motion statistics in DDR: it reads the
 * previous field's block through VPSS_STRADDR and writes the current one to
 * VPSS_STWADDR, at VPSS_STSTRIDE.  The vendor sizes one block as
 * ((width + 3) / 4 * 2) rounded up to 16 and then to the 64-byte Y stride,
 * times half the woven frame height, and rotates three of them
 * (vpss_sttinf.c: VPSS_STTINFO_CalDieBufSize / VPSS_STTINFO_DieInit).
 *
 * The BSP halves the woven-frame height, leaving stride * field_height
 * bytes per motion-statistics slot.
 */
static u32 histb_vpss_dei_st_stride(u32 width)
{
	return ALIGN(((width + 3) / 4 * 2 + 15) / 16 * 16, 64);
}

static int histb_vpss_prepare_dei_st(struct histb_vpss *vpss, u32 width,
				     u32 field_height)
{
	size_t slot = (size_t)histb_vpss_dei_st_stride(width) * field_height;
	size_t size = slot * HISTB_VPSS_DEI_ST_SLOTS + HISTB_VPSS_STT_W_SIZE;

	if (!slot)
		return -EINVAL;
	if (vpss->dei_st_cpu && vpss->dei_st_size >= size)
		return 0;

	if (vpss->dei_st_cpu)
		dma_free_coherent(vpss->dev, vpss->dei_st_size,
				  vpss->dei_st_cpu, vpss->dei_st_dma);
	vpss->dei_st_cpu = dma_alloc_coherent(vpss->dev, size,
					      &vpss->dei_st_dma, GFP_KERNEL);
	if (!vpss->dei_st_cpu) {
		vpss->dei_st_size = 0;
		return -ENOMEM;
	}
	vpss->dei_st_size = size;
	vpss->dei_st_seq = 0;
	memset(vpss->dei_st_cpu, 0, size);
	if (!histb_vpss_dma_valid(vpss, vpss->dei_st_dma, size)) {
		dma_free_coherent(vpss->dev, size, vpss->dei_st_cpu,
				  vpss->dei_st_dma);
		vpss->dei_st_cpu = NULL;
		vpss->dei_st_size = 0;
		return -ERANGE;
	}

	return 0;
}

static __le64 histb_vpss_unpack_group(const u8 *src)
{
	u8 lsb[4];
	u8 msb[4];
	u64 packed;

	lsb[0] = src[0];
	msb[0] = src[1] & 3;
	lsb[1] = (src[1] >> 2) | ((src[2] & 3) << 6);
	msb[1] = (src[2] >> 2) & 3;
	lsb[2] = (src[2] >> 4) | ((src[3] & 0xf) << 4);
	msb[2] = (src[3] >> 4) & 3;
	lsb[3] = (src[3] >> 6) | ((src[4] & 0x3f) << 2);
	msb[3] = src[4] >> 6;

	packed = ((u64)(lsb[0] | (msb[0] << 8)) << 6) |
		 ((u64)(lsb[1] | (msb[1] << 8)) << 22) |
		 ((u64)(lsb[2] | (msb[2] << 8)) << 38) |
		 ((u64)(lsb[3] | (msb[3] << 8)) << 54);

	return cpu_to_le64(packed);
}

static void histb_vpss_unpack_p010(struct histb_vpss *vpss,
				   const struct histb_vpss_frame *frame)
{
	const u8 *src = vpss->staging_cpu;
	u8 *dst = frame->output_cpu;
	u32 packed_stride = histb_vpss_output_stride(frame);
	u32 plane, row, column;

	for (plane = 0; plane < 2; plane++) {
		u32 rows = plane ? frame->height / 2 : frame->height;
		u32 src_base = plane ? packed_stride * frame->height : 0;
		u32 dst_base = plane ? frame->output_stride * frame->height : 0;

		for (row = 0; row < rows; row++) {
			const u8 *src_row = src + src_base + row * packed_stride;
			u8 *dst_row = dst + dst_base + row * frame->output_stride;

			for (column = 0; column < frame->width; column += 4)
				put_unaligned(histb_vpss_unpack_group(
						      src_row + column * 5 / 4),
					      (__le64 *)(dst_row + column * 2));
		}
	}
}

static void histb_vpss_copy_nv12(struct histb_vpss *vpss,
				 const struct histb_vpss_frame *frame)
{
	const u8 *src = vpss->staging_cpu;
	u8 *dst = frame->output_cpu;
	u32 source_stride = histb_vpss_output_stride(frame);
	u32 plane, row;

	for (plane = 0; plane < 2; plane++) {
		u32 rows = plane ? frame->height / 2 : frame->height;
		u32 src_base = plane ? source_stride * frame->height : 0;
		u32 dst_base = plane ? frame->output_stride * frame->height : 0;

		for (row = 0; row < rows; row++)
			memcpy(dst + dst_base + row * frame->output_stride,
			       src + src_base + row * source_stride,
			       frame->width);
	}
}

/* MV310 VPSS ZME FIR tables: LH6/LV4/CH4/CV4, unity = 64, 17 mirrored phases. */
static const s16 histb_vpss_mv310_hcoef[6][17][6] = {
	{
		{ -4, 7, 56, 7, -4, 2 },
		{ -4, 6, 56, 9, -5, 2 },
		{ -3, 4, 55, 11, -5, 2 },
		{ -3, 3, 55, 13, -6, 2 },
		{ -2, 1, 55, 14, -6, 2 },
		{ -2, 0, 54, 16, -6, 2 },
		{ -1, -1, 53, 18, -7, 2 },
		{ -1, -2, 52, 20, -7, 2 },
		{ -1, -3, 51, 22, -7, 2 },
		{ 0, -4, 50, 24, -8, 2 },
		{ 0, -5, 49, 26, -8, 2 },
		{ 0, -6, 48, 28, -8, 2 },
		{ 1, -6, 45, 30, -8, 2 },
		{ 1, -7, 44, 32, -8, 2 },
		{ 1, -7, 42, 34, -8, 2 },
		{ 1, -8, 41, 36, -8, 2 },
		{ 2, -8, 38, 38, -8, 2 },
	},
	{
		{ 0, 0, 63, 1, 0, 0 },
		{ 0, -2, 63, 3, 0, 0 },
		{ 1, -3, 63, 4, -1, 0 },
		{ 1, -4, 62, 6, -1, 0 },
		{ 1, -5, 62, 8, -2, 0 },
		{ 1, -6, 61, 10, -2, 0 },
		{ 2, -7, 60, 12, -3, 0 },
		{ 2, -7, 58, 15, -4, 0 },
		{ 2, -8, 56, 17, -4, 1 },
		{ 2, -8, 54, 20, -5, 1 },
		{ 2, -8, 52, 22, -5, 1 },
		{ 2, -9, 51, 25, -6, 1 },
		{ 2, -9, 48, 28, -6, 1 },
		{ 2, -9, 47, 30, -7, 1 },
		{ 2, -8, 43, 33, -7, 1 },
		{ 2, -8, 41, 36, -8, 1 },
		{ 2, -8, 38, 38, -8, 2 },
	},
	{
		{ -4, 9, 53, 9, -4, 1 },
		{ -4, 8, 52, 11, -4, 1 },
		{ -4, 7, 52, 13, -5, 1 },
		{ -3, 5, 52, 14, -5, 1 },
		{ -3, 4, 51, 16, -5, 1 },
		{ -3, 3, 51, 18, -6, 1 },
		{ -2, 2, 49, 20, -6, 1 },
		{ -2, 1, 49, 21, -6, 1 },
		{ -2, 0, 48, 23, -6, 1 },
		{ -1, -1, 46, 25, -6, 1 },
		{ -1, -2, 45, 27, -6, 1 },
		{ -1, -3, 45, 28, -6, 1 },
		{ -1, -3, 43, 30, -6, 1 },
		{ 0, -4, 41, 32, -6, 1 },
		{ 0, -4, 39, 34, -6, 1 },
		{ 0, -4, 38, 36, -6, 0 },
		{ 0, -5, 37, 37, -5, 0 },
	},
	{
		{ -4, 13, 46, 13, -4, 0 },
		{ -4, 12, 46, 14, -4, 0 },
		{ -4, 11, 45, 16, -4, 0 },
		{ -3, 9, 45, 17, -4, 0 },
		{ -3, 8, 45, 18, -4, 0 },
		{ -3, 7, 44, 20, -4, 0 },
		{ -3, 6, 44, 21, -4, 0 },
		{ -3, 5, 44, 22, -4, 0 },
		{ -3, 4, 43, 24, -4, 0 },
		{ -2, 3, 42, 25, -4, 0 },
		{ -2, 2, 41, 27, -4, 0 },
		{ -2, 2, 39, 28, -3, 0 },
		{ -2, 1, 39, 29, -3, 0 },
		{ -2, 0, 39, 31, -3, -1 },
		{ -1, 0, 36, 32, -2, -1 },
		{ -1, -1, 36, 33, -2, -1 },
		{ -1, -2, 35, 35, -2, -1 },
	},
	{
		{ -2, 15, 39, 15, -2, -1 },
		{ -3, 15, 38, 17, -2, -1 },
		{ -3, 14, 38, 18, -2, -1 },
		{ -3, 13, 38, 19, -2, -1 },
		{ -3, 13, 37, 20, -2, -1 },
		{ -3, 12, 36, 21, -1, -1 },
		{ -3, 11, 36, 22, -1, -1 },
		{ -3, 10, 36, 23, -1, -1 },
		{ -3, 9, 36, 24, -1, -1 },
		{ -3, 8, 36, 25, 0, -2 },
		{ -3, 8, 35, 26, 0, -2 },
		{ -3, 7, 34, 27, 1, -2 },
		{ -3, 6, 34, 28, 1, -2 },
		{ -3, 5, 33, 29, 2, -2 },
		{ -3, 5, 33, 29, 2, -2 },
		{ -2, 4, 31, 30, 3, -2 },
		{ -2, 3, 31, 31, 3, -2 },
	},
	{
		{ -1, 17, 33, 17, -1, -1 },
		{ -1, 16, 33, 17, 0, -1 },
		{ -1, 15, 33, 18, 0, -1 },
		{ -1, 15, 32, 19, 0, -1 },
		{ -1, 14, 32, 19, 1, -1 },
		{ -2, 13, 32, 21, 1, -1 },
		{ -2, 13, 32, 22, 1, -2 },
		{ -2, 12, 32, 22, 2, -2 },
		{ -2, 11, 32, 23, 2, -2 },
		{ -2, 11, 31, 24, 2, -2 },
		{ -2, 10, 31, 24, 3, -2 },
		{ -2, 9, 31, 25, 3, -2 },
		{ -2, 8, 30, 26, 4, -2 },
		{ -2, 8, 30, 26, 4, -2 },
		{ -2, 7, 29, 27, 5, -2 },
		{ -2, 7, 28, 28, 5, -2 },
		{ -2, 6, 28, 28, 6, -2 },
	},
};

static const s16 histb_vpss_mv310_vcoef[3][17][4] = {
	{
		{ 0, 63, 1, 0 },
		{ -2, 63, 3, 0 },
		{ -4, 63, 5, 0 },
		{ -6, 63, 8, -1 },
		{ -8, 62, 11, -1 },
		{ -9, 62, 13, -2 },
		{ -10, 60, 16, -2 },
		{ -11, 59, 19, -3 },
		{ -12, 58, 22, -4 },
		{ -12, 57, 24, -5 },
		{ -12, 55, 27, -6 },
		{ -12, 52, 30, -6 },
		{ -12, 51, 32, -7 },
		{ -12, 49, 35, -8 },
		{ -12, 47, 38, -9 },
		{ -11, 45, 40, -10 },
		{ -10, 42, 42, -10 },
	},
	{
		{ 12, 44, 12, -4 },
		{ 11, 44, 13, -4 },
		{ 10, 44, 15, -5 },
		{ 9, 44, 16, -5 },
		{ 8, 43, 18, -5 },
		{ 7, 43, 19, -5 },
		{ 6, 42, 21, -5 },
		{ 5, 42, 22, -5 },
		{ 4, 41, 23, -4 },
		{ 3, 40, 25, -4 },
		{ 2, 40, 26, -4 },
		{ 1, 39, 28, -4 },
		{ 0, 39, 29, -4 },
		{ 0, 37, 30, -3 },
		{ -1, 36, 32, -3 },
		{ -1, 34, 33, -2 },
		{ -2, 34, 34, -2 },
	},
	{
		{ 15, 36, 15, -2 },
		{ 14, 36, 16, -2 },
		{ 13, 36, 17, -2 },
		{ 12, 36, 18, -2 },
		{ 11, 36, 19, -2 },
		{ 10, 35, 20, -1 },
		{ 9, 35, 21, -1 },
		{ 9, 35, 21, -1 },
		{ 8, 35, 22, -1 },
		{ 7, 34, 23, 0 },
		{ 6, 34, 24, 0 },
		{ 6, 33, 25, 0 },
		{ 5, 32, 26, 1 },
		{ 4, 32, 27, 1 },
		{ 4, 30, 28, 2 },
		{ 3, 30, 29, 2 },
		{ 3, 29, 29, 3 },
	},
};

static void histb_vpss_mv310_load_coefficients(struct histb_vpss *vpss)
{
	unsigned int table, phase, tap;

	for (table = 0; table < ARRAY_SIZE(histb_vpss_mv310_hcoef); table++) {
		__le32 *dst = (void *)vpss->zme_coef + table * 0x100;

		for (phase = 0; phase < 17; phase++)
			for (tap = 0; tap < 6; tap += 2)
				*dst++ = cpu_to_le32(histb_vpss_pack_16bit(
					histb_vpss_mv310_hcoef[table][phase][tap],
					histb_vpss_mv310_hcoef[table][phase][tap + 1]));
	}
	for (table = 0; table < ARRAY_SIZE(histb_vpss_mv310_vcoef); table++)
		histb_vpss_load_zme_4t(vpss, 0x600 + table * 0x100,
				     histb_vpss_mv310_vcoef[table]);
}

static u32 histb_vpss_mv310_hcoef_offset(u32 in, u32 out)
{
	if (out > in)
		return 0;
	if (out == in)
		return 0x100;
	if (out * 4 >= in * 3)
		return 0x200;
	if (out * 2 >= in)
		return 0x300;
	if (out * 3 >= in)
		return 0x400;
	return 0x500;
}

static u32 histb_vpss_mv310_vcoef_offset(u32 in, u32 out)
{
	return 0x600 + (out == in ? 0 : out * 2 >= in ? 1 : 2) * 0x100;
}

static void histb_vpss_mv310_build_node(struct histb_vpss *vpss,
				     const struct histb_vpss_frame *frame,
				     dma_addr_t output, u32 stride)
{
	u32 iw = frame->input_width ?: frame->width;
	u32 ih = frame->input_height ?: frame->height;
	bool tile = frame->input_layout == HISTB_VPSS_INPUT_MV310_TILE;
	bool scale = iw != frame->width || ih != frame->height;
	u32 cf = BIT(31) | BIT(28) | BIT(27) | BIT(26) | BIT(23);
	u32 out = BIT(31) | BIT(29);
	u32 ctrl = BIT(3);

	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);
	if (iw > 1920 || frame->output_ten_bit)
		ctrl |= BIT(20);
	if (tile)
		cf |= BIT(4);
	/* BSP 10->8 tiled conversion reads the high-eight-bit surface. */
	if (frame->input_ten_bit && (frame->output_ten_bit || !tile))
		cf |= BIT(12);
	if (frame->output_ten_bit)
		out |= BIT(8);
	if (frame->input_nv21)
		out |= BIT(16);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
	histb_vpss_node_write(vpss, MV310_VPSS_NODE_ID, 1);
	histb_vpss_node_write(vpss, MV310_VPSS_INT_MASK, MV310_VPSS_IRQ_ENABLE);
	histb_vpss_node_write(vpss, MV310_VPSS_CHN_CFG, 2);
	histb_vpss_node_write(vpss, 0x10, GENMASK(28, 1));
	histb_vpss_node_write(vpss, 0x14, GENMASK(16, 0));
	histb_vpss_node_write(vpss, MV310_VPSS_STT_ADDR, lower_32_bits(vpss->stt_dma));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_CTRL, cf);
	histb_vpss_node_write(vpss, MV310_VPSS_CF_SIZE, (ih - 1) << 16 | (iw - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_Y,
			      lower_32_bits(frame->input_dma + frame->input_y_offset));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_C,
			      lower_32_bits(frame->input_dma + frame->input_c_offset));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_STRIDE,
			      frame->input_c_stride << 16 | frame->input_stride);
	if (frame->input_ten_bit && tile && frame->output_ten_bit) {
		histb_vpss_node_write(vpss, MV310_VPSS_CF_LOW_Y,
			lower_32_bits(frame->input_dma + frame->input_low_y_offset));
		histb_vpss_node_write(vpss, MV310_VPSS_CF_LOW_C,
			lower_32_bits(frame->input_dma + frame->input_low_c_offset));
		histb_vpss_node_write(vpss, MV310_VPSS_CF_LOW_STRIDE,
			frame->input_low_stride << 16 | frame->input_low_stride);
	}
	if (scale) {
		u32 hcoef = histb_vpss_mv310_hcoef_offset(iw, frame->width);
		u32 vcoef = histb_vpss_mv310_vcoef_offset(ih, frame->height);
		u32 ccoef = histb_vpss_mv310_vcoef_offset(iw, frame->width);

		histb_vpss_node_write(vpss, HISTB_VPSS_CTRL3, BIT(3) | BIT(17));
		histb_vpss_node_write(vpss, 0x688, (ih - 1) << 16 | (iw - 1));
		histb_vpss_node_write(vpss, 0x18,
			(frame->height - 1) << 16 | (frame->width - 1));
		histb_vpss_node_write(vpss, 0x3c,
			lower_32_bits(vpss->node_dma + 0x2000));
		histb_vpss_node_write(vpss, 0x1c,
			lower_32_bits(vpss->zme_coef_dma + hcoef));
		histb_vpss_node_write(vpss, 0x20,
			lower_32_bits(vpss->zme_coef_dma + vcoef));
		histb_vpss_node_write(vpss, 0x24,
			lower_32_bits(vpss->zme_coef_dma + ccoef));
		histb_vpss_node_write(vpss, 0x28,
			lower_32_bits(vpss->zme_coef_dma + vcoef));
		histb_vpss_node_write(vpss, 0x2000, BIT(31) | BIT(30) |
			BIT(26) | BIT(25) | div_u64((u64)iw << 20, frame->width));
		histb_vpss_node_write(vpss, 0x200c, BIT(31) | BIT(30) |
			BIT(24) | BIT(23) | BIT(21));
		histb_vpss_node_write(vpss, 0x2010,
			div_u64((u64)ih << 12, frame->height));
	}
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_CTRL, out);
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_SIZE,
			      (frame->height - 1) << 16 | (frame->width - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_Y, lower_32_bits(output));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_C,
			      lower_32_bits(output + stride * frame->height));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_STRIDE, stride << 16 | stride);
}

static bool histb_vpss_mv310_plane_valid(const struct histb_vpss_frame *frame,
				       u32 offset, u32 stride, u32 rows)
{
	u64 end = (u64)offset + (u64)stride * rows;

	return !(offset & 15) && end <= frame->input_size;
}

static void histb_vpss_mv310_unpack_nv12(struct histb_vpss *vpss,
				       const struct histb_vpss_frame *frame,
				       u32 packed_stride)
{
	const u8 *src = vpss->staging_cpu;
	u8 *dst = frame->output_cpu;
	u32 plane, row, x;

	for (plane = 0; plane < 2; plane++) {
		u32 rows = plane ? frame->height / 2 : frame->height;
		u32 src_base = plane ? packed_stride * frame->height : 0;
		u32 dst_base = plane ? frame->output_stride * frame->height : 0;

		for (row = 0; row < rows; row++) {
			const u8 *s = src + src_base + row * packed_stride;
			u8 *d = dst + dst_base + row * frame->output_stride;

			for (x = 0; x < frame->width; x += 4, s += 5, d += 4) {
				d[0] = (s[0] >> 2) | (s[1] << 6);
				d[1] = (s[1] >> 4) | (s[2] << 4);
				d[2] = (s[2] >> 6) | (s[3] << 2);
				d[3] = s[4];
			}
		}
	}
}

static int histb_vpss_mv310_detile(struct histb_vpss *vpss,
				  const struct histb_vpss_frame *frame)
{
	struct histb_vpss_frame packed_frame;
	const struct histb_vpss_frame *hwframe = frame;
	dma_addr_t output;
	unsigned long timeout;
	u32 iw, ih, rows, crows, stride, min_stride;
	size_t required_output_size;
	bool tile, direct, downconvert;
	int ret;

	if (!frame || !frame->width || !frame->height || !frame->input_size)
		return -EINVAL;
	if (frame->input_layout != HISTB_VPSS_INPUT_MV310_TILE &&
	    frame->input_layout != HISTB_VPSS_INPUT_MV310_LINEAR)
		return -EINVAL;
	if (frame->input_packed_yuv || frame->output_packed_yuv ||
	    frame->output_packed_ten_bit ||
	    frame->output_nv21)
		return -EOPNOTSUPP;
	tile = frame->input_layout == HISTB_VPSS_INPUT_MV310_TILE;
	downconvert = !tile && frame->input_ten_bit && !frame->output_ten_bit;
	iw = frame->input_width ?: frame->width;
	ih = frame->input_height ?: frame->height;
	if (iw < 32 || ih < 16 || iw > 4096 || ih > 2304 ||
	    frame->width < 32 || frame->height < 8 ||
	    frame->width > 4096 || frame->height > 2304 ||
	    (iw | frame->width) & 3 || (ih | frame->height) & 1 ||
	    !is_power_of_2(frame->input_height_align) ||
	    frame->input_height_align > 256 ||
	    iw >= frame->width * 16 || ih >= frame->height * 16)
		return -EINVAL;
	if ((frame->output_ten_bit && !frame->input_ten_bit) ||
	    ((frame->output_ten_bit || downconvert) &&
	     (iw != frame->width || ih != frame->height)))
		return -EOPNOTSUPP;
	/* Four-pixel operation requires four-line-aligned geometry. */
	if ((iw > 1920 || frame->output_ten_bit || downconvert) &&
	    ((ih | frame->height) & 3))
		return -EINVAL;
	min_stride = !tile && frame->input_ten_bit ? iw * 5 / 4 : iw;
	if (frame->input_stride < min_stride || frame->input_stride > U16_MAX ||
	    frame->input_c_stride < min_stride || frame->input_c_stride > U16_MAX ||
	    (frame->input_stride | frame->input_c_stride) & 15 ||
	    (tile && ((frame->input_stride & 63) || frame->input_height_align < 16)))
		return -EINVAL;
	rows = ALIGN(ih, frame->input_height_align);
	crows = rows / 2;
	if (!histb_vpss_dma_valid(vpss, frame->input_dma, frame->input_size) ||
	    !histb_vpss_mv310_plane_valid(frame, frame->input_y_offset,
					frame->input_stride, rows) ||
	    !histb_vpss_mv310_plane_valid(frame, frame->input_c_offset,
					frame->input_c_stride, crows))
		return -ERANGE;
	if (tile && frame->input_ten_bit && frame->output_ten_bit &&
	    (frame->input_low_stride < DIV_ROUND_UP(iw, 4) ||
	     frame->input_low_stride > U16_MAX || frame->input_low_stride & 15 ||
	     !histb_vpss_mv310_plane_valid(frame, frame->input_low_y_offset,
					 frame->input_low_stride, rows) ||
	     !histb_vpss_mv310_plane_valid(frame, frame->input_low_c_offset,
					 frame->input_low_stride, crows)))
		return -EINVAL;
	if (frame->output_stride > U16_MAX ||
	    frame->output_stride < frame->width * (frame->output_ten_bit ? 2 : 1))
		return -EINVAL;
	ret = histb_vpss_output_size(frame, &required_output_size);
	if (ret)
		return ret;
	if (frame->output_size < required_output_size)
		return -EINVAL;
	direct = !frame->output_ten_bit && !downconvert && frame->output_dma;
	if (!direct && !frame->output_cpu)
		return -EINVAL;
	if (direct && ((frame->output_stride & 63) || frame->output_stride > U16_MAX ||
	    !histb_vpss_dma_valid(vpss, frame->output_dma,
				  required_output_size)))
		return -EINVAL;
	/* Packed linear 10-bit has no separate high-eight-bit plane to select.
	 * Keep the documented native 10->10 hardware route and truncate only
	 * after CF/OUT have produced a linear surface; never CPU-detile it.
	 */
	if (downconvert) {
		packed_frame = *frame;
		packed_frame.output_ten_bit = true;
		hwframe = &packed_frame;
	}

	mutex_lock(&vpss->lock);
	if (vpss->quiescing) {
		ret = -EBUSY;
		goto unlock;
	}
	if (direct) {
		output = frame->output_dma;
		stride = frame->output_stride;
	} else {
		ret = histb_vpss_prepare_staging(vpss, hwframe);
		if (ret)
			goto unlock;
		output = vpss->staging_dma;
		stride = histb_vpss_output_stride(hwframe);
	}
	ret = pm_runtime_resume_and_get(vpss->dev);
	if (ret < 0)
		goto unlock;
	if (vpss->engine_faulted) {
		ret = -EIO;
		goto put;
	}
	histb_vpss_mv310_build_node(vpss, hwframe, output, stride);
	reinit_completion(&vpss->completion);
	vpss->irq_state = 0;
	if (!direct)
		dma_sync_single_for_device(vpss->dev, output, vpss->staging_size,
					   DMA_FROM_DEVICE);
	writel(MV310_VPSS_INT_ALL, vpss->regs + HISTB_VPSS_INT_CLEAR);
	dma_wmb();
	writel(lower_32_bits(vpss->node_dma), vpss->regs + HISTB_VPSS_NEXT);
	wmb();
	writel(1, vpss->regs + HISTB_VPSS_START);
	timeout = wait_for_completion_timeout(&vpss->completion,
					msecs_to_jiffies(HISTB_VPSS_JOB_TIMEOUT_MS));
	ret = !timeout ? -ETIMEDOUT :
		vpss->irq_state & MV310_VPSS_INT_ERROR ? -EIO : 0;
	if (ret) {
		/* Reset quiesces DMA before returning ownership to the decoder. */
		histb_vpss_reset(vpss);
	} else if (!direct) {
		dma_sync_single_for_cpu(vpss->dev, output, vpss->staging_size,
					DMA_FROM_DEVICE);
		/* Only linear packing changes here; detiling is done by CF. */
		if (downconvert)
			histb_vpss_mv310_unpack_nv12(vpss, frame, stride);
		else if (frame->output_ten_bit)
			histb_vpss_unpack_p010(vpss, frame);
		else
			histb_vpss_copy_nv12(vpss, frame);
	}
put:
	pm_runtime_mark_last_busy(vpss->dev);
	pm_runtime_put_autosuspend(vpss->dev);
unlock:
	mutex_unlock(&vpss->lock);
	return ret;
}

/*
 * Hi3798MV310 default 4-field MA-DEI register tuning block (0x1000..0x11cc).
 */
static const struct {
	u16 reg;
	u32 val;
} histb_vpss_mv310_dei_pq[] = {
	{ 0x1000, 0x05004000 }, { 0x1004, 0x08000092 }, { 0x1008, 0x00000200 },
	{ 0x100c, 0x00000008 }, { 0x1010, 0x0004021e }, { 0x1014, 0x0004021e },
	{ 0x1018, 0x10101010 }, { 0x101c, 0x10101010 }, { 0x1020, 0x10101010 },
	{ 0x1024, 0x00000000 }, { 0x102c, 0x88766556 }, { 0x1030, 0x08888888 },
	{ 0x1034, 0x00001000 }, { 0x1038, 0x00000008 }, { 0x103c, 0x383eff00 },
	{ 0x1040, 0xffd09010 }, { 0x1044, 0x4020ffff }, { 0x1048, 0x20000081 },
	{ 0x104c, 0x40404040 }, { 0x1050, 0x000d0022 }, { 0x1054, 0x01000000 },
	{ 0x1058, 0xa0090fff }, { 0x105c, 0x00001410 }, { 0x1060, 0xffff4808 },
	{ 0x1064, 0x4000ffff }, { 0x1068, 0x00000008 }, { 0x106c, 0x40404040 },
	{ 0x1080, 0x00400040 }, { 0x109c, 0x00001800 }, { 0x10a8, 0x00080010 },
	{ 0x10ac, 0x03ff4040 }, { 0x10b0, 0x00000080 }, { 0x10b4, 0x00100000 },
	{ 0x10b8, 0x00100030 }, { 0x10bc, 0x00500070 }, { 0x10c0, 0x11c140c4 },
	{ 0x10c4, 0x00060164 }, { 0x10c8, 0x1f120f9f }, { 0x10cc, 0x0043c3c2 },
	{ 0x10d0, 0x00000008 }, { 0x1108, 0x03ffddff }, { 0x110c, 0x00907eff },
	{ 0x1110, 0x01820100 }, { 0x1114, 0x00000cff }, { 0x1118, 0x00508191 },
	{ 0x111c, 0x00045088 }, { 0x1120, 0x00000000 }, { 0x1124, 0x00064814 },
	{ 0x1128, 0x01310c10 }, { 0x112c, 0x01480f08 }, { 0x1130, 0x08410107 },
	{ 0x1134, 0x00c08808 }, { 0x1138, 0x01020040 }, { 0x113c, 0x0400c140 },
	{ 0x1140, 0x0101fea0 }, { 0x1144, 0x18704010 }, { 0x1148, 0x100040ff },
	{ 0x114c, 0x00001244 }, { 0x1150, 0x7c444412 }, { 0x1154, 0x00cc3200 },
	{ 0x1158, 0x02101120 }, { 0x115c, 0x00002410 }, { 0x1160, 0x000405fc },
	{ 0x1164, 0x038e1410 }, { 0x1168, 0x10801100 }, { 0x116c, 0x40201008 },
	{ 0x1170, 0x20402020 }, { 0x1174, 0x0001411f }, { 0x1178, 0x10824210 },
	{ 0x117c, 0x00000000 }, { 0x1180, 0x000001e8 }, { 0x1184, 0x00000488 },
	{ 0x118c, 0x00000000 }, { 0x1190, 0x20ffffff }, { 0x1194, 0x00000c10 },
	{ 0x11a0, 0x00009000 }, { 0x11a4, 0x00000000 }, { 0x11b0, 0x10000000 },
	{ 0x11b4, 0x00210100 }, { 0x11b8, 0x00000600 }, { 0x11c0, 0x00000000 },
	{ 0x11c4, 0x23108442 }, { 0x11c8, 0x02234631 }, { 0x11cc, 0x00000014 },
};

static int histb_vpss_mv310_dei(struct histb_vpss *vpss,
				const struct histb_vpss_dei_frame *frame,
				dma_addr_t output_dma)
{
	u32 stride = frame->stride;
	u32 output_stride = frame->output_stride;
	u32 frame_height = frame->height * 2;
	u32 field_stride = stride * 2;
	u32 chroma_off = stride * frame_height;
	u32 st_w, st_h, st_stride, st_slot;
	u32 read_slot, write_slot;
	u32 ctrl, cf_ctrl, cf_rmode;
	dma_addr_t nxt2_base;
	unsigned long timeout;
	unsigned int i;
	int ret;

	if (frame->ten_bit)
		return -EOPNOTSUPP;
	if (frame->width < 128 || frame->width > HISTB_VPSS_DEI_MAX_WIDTH ||
	    (frame->width & 1) ||
	    frame->height < 32 || frame->height > HISTB_VPSS_DEI_MAX_HEIGHT / 2 ||
	    (frame->height & 1))
		return -EINVAL;
	if ((stride & 15) || stride < frame->width || field_stride > U16_MAX)
		return -EINVAL;
	if ((output_stride & 15) || output_stride < frame->width ||
	    output_stride > U16_MAX)
		return -EINVAL;
	if (!frame->ref_dma || !frame->cur_dma || !frame->nxt1_dma ||
	    !frame->nxt2_dma || !output_dma)
		return -EINVAL;
	if (!histb_vpss_dma_valid(vpss, frame->ref_dma,
				  (size_t)stride * frame_height * 3 / 2) ||
	    !histb_vpss_dma_valid(vpss, frame->cur_dma,
				  (size_t)stride * frame_height * 3 / 2) ||
	    !histb_vpss_dma_valid(vpss, frame->nxt1_dma,
				  (size_t)stride * frame_height * 3 / 2) ||
	    !histb_vpss_dma_valid(vpss, frame->nxt2_dma,
				  (size_t)stride * frame_height * 3 / 2) ||
	    !histb_vpss_dma_valid(vpss, output_dma,
				  (size_t)output_stride * frame_height * 3 / 2))
		return -ERANGE;

	mutex_lock(&vpss->lock);
	if (vpss->quiescing) {
		ret = -EBUSY;
		goto unlock;
	}
	ret = pm_runtime_resume_and_get(vpss->dev);
	if (ret < 0)
		goto unlock;
	if (vpss->engine_faulted) {
		ret = -EIO;
		goto put;
	}
	ret = histb_vpss_prepare_dei_st(vpss, frame->width, frame->height);
	if (ret < 0)
		goto put;

	st_w = (frame->width + 2) / 4;
	st_h = frame->height;
	st_stride = histb_vpss_dei_st_stride(frame->width);
	st_slot = st_stride * st_h;
	read_slot = (vpss->dei_st_seq + HISTB_VPSS_DEI_ST_SLOTS - 2) %
		    HISTB_VPSS_DEI_ST_SLOTS;
	write_slot = vpss->dei_st_seq % HISTB_VPSS_DEI_ST_SLOTS;

	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);
	for (i = 0; i < ARRAY_SIZE(histb_vpss_mv310_dei_pq); i++)
		histb_vpss_node_write(vpss, histb_vpss_mv310_dei_pq[i].reg,
				      histb_vpss_mv310_dei_pq[i].val);
	/* 4-field MA-DEI (ma_only=1, die_l_mode=1, die_c_mode=1). */
	histb_vpss_node_write(vpss, HISTB_VPSS_DEI_PARAM_BASE,
			      0x05004000u | BIT(21));

	/* VPSS_CTRL: vhd0_en | dei_en | bfield_first (0=TFF, 1=BFF). */
	ctrl = BIT(3) | HISTB_VPSS_CTRL_DEI_EN;
	if (!frame->top_field_first)
		ctrl |= BIT(29);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
	histb_vpss_node_write(vpss, MV310_VPSS_DEI_ADDR,
			      lower_32_bits(vpss->node_dma +
					    HISTB_VPSS_DEI_PARAM_BASE));
	histb_vpss_node_write(vpss, MV310_VPSS_NODE_ID, 1);
	histb_vpss_node_write(vpss, MV310_VPSS_INT_MASK, MV310_VPSS_IRQ_ENABLE);
	histb_vpss_node_write(vpss, MV310_VPSS_CHN_CFG, 2);
	histb_vpss_node_write(vpss, 0x10, GENMASK(28, 1));
	histb_vpss_node_write(vpss, 0x14, GENMASK(16, 0));
	histb_vpss_node_write(vpss, MV310_VPSS_STT_ADDR,
			      lower_32_bits(vpss->stt_dma));

	/* CF = NX2 (same field parity as cur); cf_lm_rmode = 2(TOP)/3(BOTTOM). */
	nxt2_base = frame->nxt2_dma - (frame->bottom_field ? stride : 0);
	cf_rmode = frame->bottom_field ? 3U : 2U;
	cf_ctrl = BIT(31) | BIT(28) | BIT(27) | BIT(26) | (cf_rmode << 23);
	histb_vpss_node_write(vpss, MV310_VPSS_CF_CTRL, cf_ctrl);
	histb_vpss_node_write(vpss, MV310_VPSS_CF_SIZE,
			      (frame_height - 1) << 16 | (frame->width - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_Y, lower_32_bits(nxt2_base));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_C,
			      lower_32_bits(nxt2_base + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_STRIDE,
			      stride << 16 | stride);

	/* P1 = NX1, P2 = CUR, P3 = REF (woven field stride = 2 * stride). */
	histb_vpss_node_write(vpss, MV310_VPSS_P1_CTRL, BIT(31) | BIT(28));
	histb_vpss_node_write(vpss, MV310_VPSS_P1_Y,
			      lower_32_bits(frame->nxt1_dma));
	histb_vpss_node_write(vpss, MV310_VPSS_P1_C,
			      lower_32_bits(frame->nxt1_dma + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_P1_STRIDE,
			      field_stride << 16 | field_stride);

	histb_vpss_node_write(vpss, MV310_VPSS_P2_CTRL, BIT(31) | BIT(28));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_Y,
			      lower_32_bits(frame->cur_dma));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_C,
			      lower_32_bits(frame->cur_dma + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_P2_STRIDE,
			      field_stride << 16 | field_stride);

	histb_vpss_node_write(vpss, MV310_VPSS_P3_CTRL, BIT(31) | BIT(28));
	histb_vpss_node_write(vpss, MV310_VPSS_P3_Y,
			      lower_32_bits(frame->ref_dma));
	histb_vpss_node_write(vpss, MV310_VPSS_P3_C,
			      lower_32_bits(frame->ref_dma + chroma_off));
	histb_vpss_node_write(vpss, MV310_VPSS_P3_STRIDE,
			      field_stride << 16 | field_stride);

	/* Motion-history ST read (ppre) and write (cur). */
	histb_vpss_node_write(vpss, MV310_VPSS_DI_RST_CTRL, BIT(31) | BIT(28));
	histb_vpss_node_write(vpss, MV310_VPSS_DI_RST_SIZE,
			      (st_h - 1) << 16 | (st_w - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_DI_RST_ADDR,
			      lower_32_bits(vpss->dei_st_dma +
					    read_slot * st_slot));
	histb_vpss_node_write(vpss, MV310_VPSS_DI_RST_STRIDE, st_stride);

	histb_vpss_node_write(vpss, MV310_VPSS_DI_WST_CTRL, BIT(31) | BIT(29));
	histb_vpss_node_write(vpss, MV310_VPSS_DI_WST_ADDR,
			      lower_32_bits(vpss->dei_st_dma +
					    write_slot * st_slot));
	histb_vpss_node_write(vpss, MV310_VPSS_DI_WST_STRIDE, st_stride);
	histb_vpss_node_write(vpss, MV310_VPSS_DI_WST_SIZE,
			      (st_h - 1) << 16 | (st_w - 1));

	/* OUT0: full progressive NV12 frame. */
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_CTRL, BIT(31) | BIT(29));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_SIZE,
			      (frame_height - 1) << 16 | (frame->width - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_Y,
			      lower_32_bits(output_dma));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_C,
			      lower_32_bits(output_dma +
					    output_stride * frame_height));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_STRIDE,
			      output_stride << 16 | output_stride);

	reinit_completion(&vpss->completion);
	vpss->irq_state = 0;
	writel(MV310_VPSS_INT_ALL, vpss->regs + HISTB_VPSS_INT_CLEAR);
	dma_wmb();
	writel(lower_32_bits(vpss->node_dma), vpss->regs + HISTB_VPSS_NEXT);
	wmb();
	writel(1, vpss->regs + HISTB_VPSS_START);

	timeout = wait_for_completion_timeout(&vpss->completion,
					      msecs_to_jiffies(HISTB_VPSS_JOB_TIMEOUT_MS));
	ret = !timeout ? -ETIMEDOUT :
		(vpss->irq_state & MV310_VPSS_INT_ERROR) ? -EIO : 0;
	if (ret)
		histb_vpss_reset(vpss);
	else
		vpss->dei_st_seq++;

put:
	pm_runtime_mark_last_busy(vpss->dev);
	pm_runtime_put_autosuspend(vpss->dev);
unlock:
	mutex_unlock(&vpss->lock);
	return ret;
}

static bool histb_vpss_cv200_uhd_input(u32 width, u32 height)
{
	return width == HISTB_VPSS_CV200_UHD_WIDTH &&
	       height == HISTB_VPSS_CV200_UHD_HEIGHT;
}

static void histb_vpss_build_node(struct histb_vpss *vpss,
				  const struct histb_vpss_frame *frame,
				  dma_addr_t output_dma, u32 output_stride,
				  bool tnr, const struct histb_vpss_transform *transform)
{
	/*
	 * This is the CV200 BSP's single-node UHD path in Linux form.  The
	 * vendor selects VPSS_HAL_NODE_UHD for any source wider than 1920 and
	 * then programs the ordinary port ZME in that same node.  FOUR_PIX,
	 * tile input, the low-bit plane and output dither are therefore one
	 * operation for 4K Main10 -> 1080p NV12; there is no second "UHD"
	 * scaler to submit here.
	 *
	 * Do not set DCMP for every UHD frame.  The BSP only enables it for
	 * NV12/NV21 compressed-tile surfaces and supplies the corresponding
	 * header addresses/stride.  VDEC currently exports an uncompressed
	 * tile surface, so leaving nxt2_dcmp_en clear is required.
	 */
	u32 input_width = frame->input_width ?: frame->width;
	u32 input_height = frame->input_height ?: frame->height;
	u32 fmt_in = transform ? transform->input_format : HISTB_VPSS_SP420;
	u32 fmt_out = transform ? transform->output_format : HISTB_VPSS_SP420;
	bool in_420 = fmt_in == HISTB_VPSS_SP420;
	bool out_420 = fmt_out == HISTB_VPSS_SP420;
	const struct v4l2_rect *crop = transform && transform->crop.width ? &transform->crop : NULL;
	u32 scale_width = crop ? crop->width : input_width;
	u32 scale_height = crop ? crop->height : input_height;
	bool resize = scale_width != frame->width || scale_height != frame->height;
	bool scale = crop || resize || in_420 != out_420;
	u32 aligned_height = ALIGN(input_height, frame->input_height_align);
	u32 input_chroma = fmt_in > HISTB_VPSS_SP422 ? 0 :
			   frame->input_stride * aligned_height;
	bool linear = frame->input_layout == HISTB_VPSS_INPUT_CV200_LINEAR ||
		      frame->input_layout == HISTB_VPSS_INPUT_GK6323_LINEAR;
	u32 ctrl = HISTB_VPSS_CTRL_OUTPUT_EN;
	u32 ctrl3 = scale ? HISTB_VPSS_CTRL3_ZME_EN : 0;
	u32 ctrl2 = fmt_in << 16 | fmt_out << 12;
	u32 output_ctrl = HISTB_VPSS_OUTPUT_UV_INVERT;

	if (linear) {
		/*
		 * Linear NEXT2 frame node and port configuration: nonsecure,
		 * native frame mode, with no crop or letterbox for full frames.
		 * Invert UV only when input and output chroma order differ.
		 */
		ctrl |= HISTB_VPSS_CTRL_PROT_NONSECURE;
		/* SetUHDNode uses FOUR_PIX for linear NEXT2 too. */
		if (histb_vpss_cv200_uhd_input(input_width, input_height))
			ctrl |= HISTB_VPSS_CTRL_FOUR_PIX;
		if (crop)
			ctrl3 |= HISTB_VPSS_CTRL3_VHD0_CROP_EN;
		/* The packed readers normalize all three layouts to Cr,Cb. */
		if ((frame->input_nv21 || fmt_in > HISTB_VPSS_SP422) != frame->output_nv21)
			output_ctrl = HISTB_VPSS_OUTPUT_UV_INVERT;
		else
			output_ctrl = 0;
	} else {
		ctrl |= HISTB_VPSS_CTRL_FOUR_PIX;
		if (scale)
			ctrl3 |= HISTB_VPSS_CTRL3_VHD0_CROP_EN |
				 HISTB_VPSS_CTRL3_VHD0_LBA_EN;
	}

	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);
	if (tnr)
		histb_vpss_load_pq(vpss, input_width);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);

	if (frame->input_ten_bit)
		ctrl2 |= HISTB_VPSS_CTRL2_IN_PIX_BITW;
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL2, ctrl2);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL3, ctrl3);
	histb_vpss_node_write(vpss, HISTB_VPSS_IMG_SIZE,
			      (input_height - 1) << 16 | (input_width - 1));
	if (scale || linear) {
		histb_vpss_node_write(vpss, HISTB_VPSS_VHD0CROP_POS,
				      crop ? (u32)crop->top << 16 | crop->left : 0);
		histb_vpss_node_write(vpss, HISTB_VPSS_VHD0CROP_SIZE,
				      (scale_height - 1) << 16 | (scale_width - 1));
		histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_DSIZE,
				      (frame->height - 1) << 16 |
				      (frame->width - 1));
		histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_VFPOS, 0);
		histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_BK, 0x02080200);
	}
	if (scale) {
		u32 hratio = div_u64((u64)scale_width *
				     HISTB_VPSS_ZME_H_RATIO_PRECISION,
				     frame->width);
		u32 vratio = div_u64((u64)scale_height *
				     HISTB_VPSS_ZME_V_RATIO_PRECISION,
				     frame->height);
		u32 hl_offset = histb_vpss_zme_hl8_offset(scale_width,
							     frame->width);
		u32 hc_offset = histb_vpss_zme_4t_offset(scale_width,
							    frame->width);
		u32 v_offset = histb_vpss_zme_4t_offset(scale_height,
							   frame->height);

		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_OUTPUT_SIZE,
				      (frame->height - 1) << 16 |
				      (frame->width - 1));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_ADDR,
				      lower_32_bits(vpss->node_dma +
						    HISTB_VPSS_ZME_HSP));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_LH_COEF_ADDR,
				      lower_32_bits(vpss->zme_coef_dma +
						    hl_offset));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_LV_COEF_ADDR,
				      lower_32_bits(vpss->zme_coef_dma +
						    v_offset));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_CH_COEF_ADDR,
				      lower_32_bits(vpss->zme_coef_dma +
						    hc_offset));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_CV_COEF_ADDR,
				      lower_32_bits(vpss->zme_coef_dma +
						    v_offset));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HSP,
				      HISTB_VPSS_ZME_H_LUMA_EN |
				      HISTB_VPSS_ZME_H_CHROMA_EN |
				      (resize ? HISTB_VPSS_ZME_H_LUMA_FIR_EN |
						HISTB_VPSS_ZME_H_CHROMA_FIR_EN : 0) |
				      hratio);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HL_OFFSET, 0);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HC_OFFSET, 0);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_VSP,
				      HISTB_VPSS_ZME_V_LUMA_EN |
				      HISTB_VPSS_ZME_V_CHROMA_EN |
				      (resize ? HISTB_VPSS_ZME_V_LUMA_FIR_EN : 0) |
				      (resize || in_420 != out_420 ? HISTB_VPSS_ZME_V_CHROMA_FIR_EN : 0) |
				      (in_420 ? HISTB_VPSS_ZME_FMT_420_IN : 0) |
				      (out_420 ? HISTB_VPSS_ZME_FMT_420_OUT : 0));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_VSR, vratio);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_V_OFFSET, 0);
	}
	if (frame->input_ten_bit) {
		u32 input_low_y = input_chroma * 3 / 2;
		u32 input_low_c = input_low_y + frame->input_stride / 4 * aligned_height;

		histb_vpss_node_write(vpss, HISTB_VPSS_LB_Y_ADDR,
				      lower_32_bits(frame->input_dma + input_low_y));
		histb_vpss_node_write(vpss, HISTB_VPSS_LB_C_ADDR,
				      lower_32_bits(frame->input_dma + input_low_c));
		histb_vpss_node_write(vpss, HISTB_VPSS_LB_STRIDE,
				      frame->input_stride / 4);
	}
	if (frame->output_ten_bit)
		output_ctrl |= HISTB_VPSS_OUTPUT_10BIT;
	else if (scale || frame->input_ten_bit)
		output_ctrl |= HISTB_VPSS_OUTPUT_DITHER |
			       HISTB_VPSS_OUTPUT_DITHER_ROUND;
	else if (!linear)
		output_ctrl |= HISTB_VPSS_OUTPUT_DITHER;
	histb_vpss_node_write(vpss, HISTB_VPSS_INT_MASK, 0xff);
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_CTRL,
			      linear ? 0 : HISTB_VPSS_INPUT_TILE);
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_Y_ADDR,
			      lower_32_bits(frame->input_dma));
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_C_ADDR,
			      lower_32_bits(frame->input_dma + input_chroma));
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_STRIDE,
			      frame->input_stride << 16 | frame->input_stride);
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_CTRL,
			      output_ctrl | (transform ? transform->flips : 0));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_SIZE,
			      (frame->height - 1) << 16 |
				(ALIGN(frame->width, 4) - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_Y_ADDR,
			      lower_32_bits(output_dma));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_C_ADDR,
			      lower_32_bits(output_dma + output_stride * frame->height));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_STRIDE,
			      output_stride << 16 | output_stride);
	histb_vpss_program_node_smmu(vpss);
	histb_vpss_node_write(vpss, HISTB_VPSS_NEXT, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_MISC,
			      HISTB_VPSS_MISC_DEFAULT);
}

/*
 * Standalone GK6323V100C progressive linear node builder.
 *
 * Uses the GK6323-specific VPSS register layout kept separate from CV200/MV310.
 */
static void histb_vpss_gk6323_build_node(struct histb_vpss *vpss,
					 const struct histb_vpss_frame *frame,
					 dma_addr_t output_dma, u32 output_stride,
					 const struct histb_vpss_transform *transform)
{
	u32 iw = frame->input_width ?: frame->width;
	u32 ih = frame->input_height ?: frame->height;
	u32 ow = frame->width;
	u32 oh = frame->height;
	const struct v4l2_rect *crop = (transform && transform->crop.width) ?
		&transform->crop : NULL;
	u32 sw = crop ? crop->width : iw;
	u32 sh = crop ? crop->height : ih;
	bool do_crop = crop && (crop->left || crop->top ||
				crop->width != iw || crop->height != ih);
	bool do_scale = sw != ow || sh != oh;
	u32 ctrl = HISTB_VPSS_CTRL_OUTPUT_EN;
	u32 ctrl3 = 0;
	u32 wch_ctrl = GK6323_VPSS_WCH_EN;
	u32 c_off = frame->input_c_offset ?: (frame->input_stride * ih);
	u32 c_stride = frame->input_c_stride ?: frame->input_stride;

	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);

	/* 4-pixel mode is enabled when input width > 1920 or scaling down/up. */
	if (iw > 1920 || do_scale)
		ctrl |= HISTB_VPSS_CTRL_FOUR_PIX;

	if (do_crop || do_scale) {
		ctrl3 |= HISTB_VPSS_CTRL3_VHD0_CROP_EN;
		histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_CROP_POS,
				      do_crop ? (((u32)crop->top << 16) | crop->left) : 0);
		histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_CROP_SIZE,
				      ((sh - 1) << 16) | (sw - 1));
	}

	if (do_scale) {
		u32 hratio = div_u64((u64)sw * HISTB_VPSS_ZME_H_RATIO_PRECISION, ow);
		u32 vratio = div_u64((u64)sh * HISTB_VPSS_ZME_V_RATIO_PRECISION, oh);
		u32 hcoef = histb_vpss_mv310_hcoef_offset(sw, ow);
		u32 ccoef = histb_vpss_mv310_vcoef_offset(sw, ow);
		u32 vcoef = histb_vpss_mv310_vcoef_offset(sh, oh);

		ctrl3 |= HISTB_VPSS_CTRL3_ZME_EN;
		histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_ZME_OSIZE,
				      ((oh - 1) << 16) | (ow - 1));
		histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_SCL_LH,
				      lower_32_bits(vpss->zme_coef_dma + hcoef));
		histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_SCL_LV,
				      lower_32_bits(vpss->zme_coef_dma + vcoef));
		histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_SCL_CH,
				      lower_32_bits(vpss->zme_coef_dma + ccoef));
		histb_vpss_node_write(vpss, GK6323_VPSS_VHD0_SCL_CV,
				      lower_32_bits(vpss->zme_coef_dma + vcoef));
		histb_vpss_node_write(vpss, GK6323_VPSS_ZME_CFG_ADDR,
				      lower_32_bits(vpss->node_dma + HISTB_VPSS_ZME_HSP));
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HSP,
				      HISTB_VPSS_ZME_H_LUMA_EN |
				      HISTB_VPSS_ZME_H_CHROMA_EN |
				      HISTB_VPSS_ZME_H_LUMA_FIR_EN |
				      HISTB_VPSS_ZME_H_CHROMA_FIR_EN |
				      hratio);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HL_OFFSET, 0);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_HC_OFFSET, 0);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_VSP,
				      HISTB_VPSS_ZME_V_LUMA_EN |
				      HISTB_VPSS_ZME_V_CHROMA_EN |
				      HISTB_VPSS_ZME_V_LUMA_FIR_EN |
				      HISTB_VPSS_ZME_V_CHROMA_FIR_EN |
				      HISTB_VPSS_ZME_FMT_420_OUT);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_VSR, vratio);
		histb_vpss_node_write(vpss, HISTB_VPSS_ZME_V_OFFSET, 0);
	}

	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL3, ctrl3);
	/* SMMU enabled (bypass = 0) for CUR Y/C read and VHD0 Y/C write channels. */
	histb_vpss_node_write(vpss, GK6323_VPSS_RCH_BYPASS, 0);
	histb_vpss_node_write(vpss, GK6323_VPSS_WCH_BYPASS, 0);

	/* MAC config: non-secure prot=2, progressive img_pro_mode=0. */
	histb_vpss_node_write(vpss, MV310_VPSS_CHN_CFG, 2);

	/* RCH0 (CUR): linear 8-bit 4:2:0 progressive frame, SMMU translated. */
	histb_vpss_node_write(vpss, MV310_VPSS_CF_CTRL,
			      GK6323_VPSS_RCH_EN |
			      GK6323_VPSS_RCH_LM_RMODE_PROG);
	histb_vpss_node_write(vpss, MV310_VPSS_CF_SIZE,
			      ((ih - 1) << 16) | (iw - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_Y,
			      lower_32_bits(frame->input_dma + frame->input_y_offset));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_C,
			      lower_32_bits(frame->input_dma + c_off));
	histb_vpss_node_write(vpss, MV310_VPSS_CF_STRIDE,
			      (c_stride << 16) | frame->input_stride);

	/* WCH0 (VHD0): linear 8-bit 4:2:0, optional UV invert and H/V flip, SMMU translated. */
	if (frame->input_nv21 != frame->output_nv21)
		wch_ctrl |= GK6323_VPSS_WCH_UV_INVERT;
	if (transform) {
		if (transform->flips & HISTB_VPSS_OUTPUT_MIRROR)
			wch_ctrl |= GK6323_VPSS_WCH_MIRROR;
		if (transform->flips & HISTB_VPSS_OUTPUT_FLIP)
			wch_ctrl |= GK6323_VPSS_WCH_FLIP;
	}
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_CTRL, wch_ctrl);
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_SIZE,
			      ((oh - 1) << 16) | (ow - 1));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_Y,
			      lower_32_bits(output_dma));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_C,
			      lower_32_bits(output_dma + output_stride * oh));
	histb_vpss_node_write(vpss, MV310_VPSS_OUT_STRIDE,
			      (output_stride << 16) | output_stride);
	histb_vpss_node_write(vpss, HISTB_VPSS_NEXT, 0);
}

static void histb_vpss_build_rotation(struct histb_vpss *vpss,
				      const struct histb_vpss_frame *frame,
				      u32 rotate, bool chroma)
{
	u32 ctrl = HISTB_VPSS_CTRL_OUTPUT_EN | HISTB_VPSS_CTRL_PROT_NONSECURE |
		   HISTB_VPSS_CTRL_ROTATE_EN |
		   (chroma ? HISTB_VPSS_CTRL_ROTATE_C : HISTB_VPSS_CTRL_ROTATE_Y);
	u32 in_stride = frame->input_stride, out_stride = frame->output_stride;

	/* BSP SetRotateNode uses the same full-frame layout for both passes. */
	if (rotate == 270)
		ctrl |= HISTB_VPSS_CTRL_ROTATE_270;
	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
	histb_vpss_node_write(vpss, HISTB_VPSS_IMG_SIZE,
			      (frame->input_height - 1) << 16 | (frame->input_width - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_Y_ADDR,
			      lower_32_bits(frame->input_dma));
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_C_ADDR,
			      lower_32_bits(frame->input_dma + in_stride * frame->input_height));
	histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_STRIDE, in_stride << 16 | in_stride);
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_SIZE,
			      (frame->height - 1) << 16 | (frame->width - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_Y_ADDR,
			      lower_32_bits(frame->output_dma));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_C_ADDR,
			      lower_32_bits(frame->output_dma + out_stride * frame->height));
	histb_vpss_node_write(vpss, HISTB_VPSS_OUTPUT_STRIDE, out_stride << 16 | out_stride);
	histb_vpss_node_write(vpss, HISTB_VPSS_STT_W_ADDR, lower_32_bits(vpss->stt_dma));
	histb_vpss_node_write(vpss, HISTB_VPSS_INT_MASK, 0xff);
	histb_vpss_node_write(vpss, HISTB_VPSS_MISC, HISTB_VPSS_MISC_DEFAULT);
	histb_vpss_program_node_smmu(vpss);
}

/*
 * One field of the de-interlacer's four-deep history.
 *
 * A field lives inside a frame-sized surface.  VPSS_IMG_CopyAddr() advances
 * the bottom field's luma and chroma addresses by one pitch; the caller has
 * already applied that offset to @dma.  CTRL.bfield_mode still identifies the
 * parity of the field being processed.  The chroma plane sits a whole woven
 * frame height away from the luma address of the same parity.
 */
static void histb_vpss_dei_field(struct histb_vpss *vpss, u32 ctrl_off,
				 u32 y_off, u32 c_off, u32 stride_off,
				 dma_addr_t dma, u32 field_stride,
				 u32 chroma_off)
{
	histb_vpss_node_write(vpss, ctrl_off, 0 /* linear, not tiled */);
	histb_vpss_node_write(vpss, y_off, lower_32_bits(dma));
	histb_vpss_node_write(vpss, c_off, lower_32_bits(dma + chroma_off));
	histb_vpss_node_write(vpss, stride_off,
			      field_stride | field_stride << 16);
}

/*
 * Hardware de-interlace: four consecutive fields in, one progressive frame
 * out.  The block lives in the VPSS at DIECTRL (0x1000) and is switched on
 * with VPSS_CTRL bit 7; it shares the input field registers with the ZME
 * path this driver already uses, which is why it cannot run as an
 * independent node at the same time as a scaler job.
 *
 * The tuning words below are the vendor's default PQ register image, folded
 * Apply the CV200 default VPSS PQ table row by row (one row per bitfield)
 * by read-modify-writing each field into its target node register word
 * offset, so the whole table lands in the register image in table order.
 * VPSS_REG_ResetAppReg() then copies that image over every node it hands to
 * the engine (memcpy(node, pstPqCfg, sizeof(VPSS_REG_S))), which is why a
 * node carries the tuning words of *every* block the VPSS owns and not just
 * those of the block the job uses: DEI and FMD at 0x1000, DB/DM/DR/DS at
 * 0x2500, SNR at 0x3000, TNR at 0x3800.
 *
 * The rows are the ones drv_pq.c registers as REG_TYPE_VPSS - DEI, FMD, DB,
 * DM, DR, DS, SNR and TNR register blocks that reside inside the VPSS
 * node register map. The remaining VDP modules (SHARPNESS, ACM/COLOR, DCI, ARTDS, the
 * VDP's CSC) are REG_TYPE_VDP and are not part of the node.
 *
 * DM and SNR have source-size variants. This image carries the common and
 * SD words; histb_vpss_pq_hd overrides the FHD words within the 1920x1088
 * limit enforced by this driver's DEI interface.
 */
struct histb_vpss_pq_default {
	u32 reg;
	u32 value;
};

static const struct histb_vpss_pq_default histb_vpss_pq_defaults[] = {
	{ 0x0000, 0x00000800u }, { 0x1000, 0x05002000u }, { 0x1004, 0x08000092u }, { 0x1008, 0xfec00200u },
	{ 0x100c, 0x00000002u }, { 0x1010, 0x0008021eu }, { 0x1014, 0x0008021eu }, { 0x1018, 0x1b201828u },
	{ 0x101c, 0x0b0c0f12u }, { 0x1020, 0x06070809u }, { 0x1024, 0x00030505u }, { 0x102c, 0x87766556u },
	{ 0x1030, 0x08888888u }, { 0x1034, 0x13880420u }, { 0x1038, 0x00000000u }, { 0x103c, 0x183eff00u },
	{ 0x1040, 0xffd09010u }, { 0x1044, 0x4020ffffu }, { 0x1048, 0x20000081u }, { 0x104c, 0x40404030u },
	{ 0x1050, 0x000d0022u }, { 0x1054, 0x01000000u }, { 0x1058, 0xa00a0fffu }, { 0x105c, 0x00001e40u },
	{ 0x1060, 0xffff4808u }, { 0x1064, 0x4000ffffu }, { 0x1068, 0x00000008u }, { 0x106c, 0x40404040u },
	{ 0x1070, 0xffff4808u }, { 0x1074, 0x4000ffffu }, { 0x1078, 0x00000008u }, { 0x107c, 0x40404040u },
	{ 0x1080, 0x00800080u }, { 0x1084, 0x000e3000u }, { 0x1088, 0x00073088u }, { 0x108c, 0x00084086u },
	{ 0x1090, 0x4008408cu }, { 0x1094, 0x2008f08eu }, { 0x1098, 0x40086087u }, { 0x109c, 0xff020010u },
	{ 0x10a0, 0x10000600u }, { 0x10a4, 0x10104010u }, { 0x10a8, 0x40084010u }, { 0x10ac, 0x03ff4040u },
	{ 0x10b0, 0x00000080u }, { 0x10b4, 0x00100000u }, { 0x10b8, 0x00100030u }, { 0x10bc, 0x00500070u },
	{ 0x10c0, 0x11c140c4u }, { 0x10c4, 0x00060164u }, { 0x10c8, 0x20201008u }, { 0x10cc, 0x00143214u },
	{ 0x10d0, 0x00000006u }, { 0x10d4, 0x01e00000u }, { 0x10d8, 0x00402008u }, { 0x10dc, 0x0010105au },
	{ 0x10e0, 0x00000010u }, { 0x10e4, 0x80402010u }, { 0x10e8, 0x20100804u }, { 0x10ec, 0x00200f14u },
	{ 0x10f0, 0x00000020u }, { 0x10f4, 0x00000000u }, { 0x10f8, 0x00000000u }, { 0x10fc, 0x03ffddffu },
	{ 0x1100, 0x00907effu }, { 0x1104, 0x01820100u }, { 0x1108, 0x00000cffu }, { 0x110c, 0x00508191u },
	{ 0x1110, 0x00045088u }, { 0x1114, 0x00000000u }, { 0x1118, 0x00064814u }, { 0x111c, 0x01310c10u },
	{ 0x1120, 0x01480f08u }, { 0x1124, 0x08410107u }, { 0x1128, 0x00c08808u }, { 0x112c, 0x01020040u },
	{ 0x1130, 0x0400c140u }, { 0x1134, 0x0101fea0u }, { 0x1138, 0x187a4010u }, { 0x113c, 0x100040ffu },
	{ 0x1140, 0x00001244u }, { 0x1144, 0x7c444412u }, { 0x1148, 0x00cc3200u }, { 0x114c, 0x02101120u },
	{ 0x1150, 0x00002410u }, { 0x1154, 0x000405fcu }, { 0x1158, 0x038e1410u }, { 0x115c, 0x10801100u },
	{ 0x1160, 0x40201008u }, { 0x1164, 0x20402020u }, { 0x1168, 0x0001411fu }, { 0x116c, 0x10824210u },
	{ 0x1170, 0x00000000u }, { 0x1174, 0x000001e8u }, { 0x1178, 0x00041488u }, { 0x117c, 0x41000000u },
	{ 0x1180, 0x00000000u }, { 0x1184, 0x20ffffffu }, { 0x1188, 0x00000c10u }, { 0x118c, 0x00000000u },
	{ 0x1190, 0x0008408cu }, { 0x1194, 0x00001000u }, { 0x1198, 0x00000014u }, { 0x2500, 0x0225a43fu },
	{ 0x258c, 0x00000110u }, { 0x2590, 0x00063210u }, { 0x2594, 0x0c8531d0u }, { 0x2598, 0x00000044u },
	{ 0x259c, 0x16c6b9f0u }, { 0x25a0, 0x02329d2au }, { 0x25a4, 0x0000012au }, { 0x25b4, 0x18c6b9f0u },
	{ 0x25b8, 0x0a63a54bu }, { 0x25bc, 0x04221085u }, { 0x25c0, 0x00110842u }, { 0x25c4, 0x00000000u },
	{ 0x25c8, 0x21084210u }, { 0x25cc, 0x00010990u }, { 0x25d0, 0x00000000u }, { 0x25d4, 0x0c8531d0u },
	{ 0x25d8, 0x00000044u }, { 0x25dc, 0x1c180c08u }, { 0x25e0, 0x78502824u }, { 0x25e4, 0x0e0681e0u },
	{ 0x25e8, 0x06338070u }, { 0x25f0, 0x2881c200u }, { 0x25f4, 0x00000f2cu }, { 0x25f8, 0x00001020u },
	{ 0x25fc, 0x00403420u }, { 0x2600, 0x00028000u }, { 0x2604, 0x00000000u }, { 0x2608, 0x00000000u },
	{ 0x260c, 0x00000000u }, { 0x2610, 0x88888884u }, { 0x2614, 0x00246888u }, { 0x2618, 0x00002460u },
	{ 0x261c, 0x00000000u }, { 0x2620, 0x00000008u }, { 0x2624, 0x00000000u }, { 0x2628, 0x00000000u },
	{ 0x2640, 0x00202020u }, { 0x2644, 0x00101010u }, { 0x2648, 0xca752100u }, { 0x264c, 0xfffeeddcu },
	{ 0x2650, 0x00101014u }, { 0x2654, 0x03c0b45au }, { 0x2658, 0x00030010u }, { 0x265c, 0x00070050u },
	{ 0x2660, 0x000b0090u }, { 0x2664, 0x000000d0u }, { 0x2668, 0x00030010u }, { 0x266c, 0x00070050u },
	{ 0x2670, 0x000b0090u }, { 0x2674, 0x000000d0u }, { 0x2678, 0x00030010u }, { 0x267c, 0x00070050u },
	{ 0x2680, 0x000b0090u }, { 0x2684, 0x000000d0u }, { 0x2688, 0x10101006u }, { 0x2700, 0x00021498u },
	{ 0x2704, 0x02115000u }, { 0x2708, 0x20100804u }, { 0x270c, 0x00481240u }, { 0x2710, 0x56888888u },
	{ 0x2714, 0x68888888u }, { 0x2718, 0x00000011u }, { 0x271c, 0xa4480000u }, { 0x2720, 0x00100802u },
	{ 0x2724, 0x2400781eu }, { 0x2728, 0x0280c819u }, { 0x272c, 0x0a000000u }, { 0x2730, 0x0000a014u },
	{ 0x2734, 0x00000000u }, { 0x2738, 0x00006775u }, { 0x273c, 0x00060202u }, { 0x2740, 0x01802008u },
	{ 0x2760, 0x00406006u }, { 0x2764, 0x01040584u }, { 0x2768, 0x0062c287u }, { 0x276c, 0x00010506u },
	{ 0x2770, 0x0005502du }, { 0x2774, 0x000c050au }, { 0x2778, 0x00b45b00u }, { 0x277c, 0x00082605u },
	{ 0x2780, 0x000a2d05u }, { 0x2784, 0x005a5a08u }, { 0x2788, 0x00140505u }, { 0x278c, 0x01401008u },
	{ 0x2790, 0x0040120au }, { 0x2794, 0x027102d0u }, { 0x2798, 0x01600000u }, { 0x279c, 0x00000020u },
	{ 0x27a0, 0x00000001u }, { 0x27a4, 0x00004c16u }, { 0x27b8, 0x04600000u }, { 0x2800, 0x00000018u },
	{ 0x2804, 0x03206406u }, { 0x2808, 0x0020c278u }, { 0x280c, 0x0c441208u }, { 0x2810, 0x23002820u },
	{ 0x2814, 0x00803c11u }, { 0x2818, 0x00014121u }, { 0x281c, 0x000008f0u }, { 0x2820, 0x00005000u },
	{ 0x2824, 0x00302820u }, { 0x2828, 0x000c1430u }, { 0x282c, 0x000c1430u }, { 0x2830, 0x02207838u },
	{ 0x2834, 0x05032008u }, { 0x2838, 0x00007850u }, { 0x283c, 0x1045b878u }, { 0x2840, 0x001e1f20u },
	{ 0x2844, 0x03211402u }, { 0x2848, 0x00000c14u }, { 0x284c, 0x00308064u }, { 0x2850, 0x005a5080u },
	{ 0x2854, 0x00ffab00u }, { 0x2858, 0x0000003eu }, { 0x285c, 0x000000c8u }, { 0x2860, 0x01428190u },
	{ 0x2864, 0x000a0322u }, { 0x2868, 0x010228f8u }, { 0x3000, 0x08001046u }, { 0x3004, 0x0400a008u },
	{ 0x3008, 0x3ff3fc80u }, { 0x300c, 0x00102040u }, { 0x3010, 0x00002040u }, { 0x3014, 0x00000000u },
	{ 0x3018, 0x00000000u }, { 0x301c, 0x0000007fu }, { 0x3020, 0x01f03c07u }, { 0x3024, 0x0ff1fc3fu },
	{ 0x3028, 0x000ffdffu }, { 0x302c, 0x0048a100u }, { 0x3030, 0x0003fb9eu }, { 0x3034, 0x00406080u },
	{ 0x3038, 0x00112030u }, { 0x303c, 0x00000fc0u }, { 0x3040, 0x00002ce4u }, { 0x3044, 0x00000000u },
	{ 0x3048, 0x00001882u }, { 0x304c, 0x0000571bu }, { 0x3050, 0x00000421u }, { 0x3054, 0x00004ab8u },
	{ 0x3058, 0x00000020u }, { 0x305c, 0x000000ffu }, { 0x3060, 0x00000000u }, { 0x3064, 0x00000087u },
	{ 0x3068, 0x00000000u }, { 0x306c, 0x00000022u }, { 0x3070, 0x00000003u }, { 0x3074, 0x00000400u },
	{ 0x3078, 0x00000007u }, { 0x307c, 0x00000007u }, { 0x3080, 0x00000000u }, { 0x3084, 0x00000000u },
	{ 0x3088, 0x00000000u }, { 0x308c, 0x00000000u }, { 0x3090, 0x00000000u }, { 0x3094, 0x00000000u },
	{ 0x3098, 0x00000000u }, { 0x309c, 0x00000000u }, { 0x30a0, 0x00000000u }, { 0x30a4, 0x00000000u },
	{ 0x30a8, 0x00000000u }, { 0x30ac, 0x00000000u }, { 0x30b0, 0x00000000u }, { 0x30b4, 0x00000000u },
	{ 0x30b8, 0x00000000u }, { 0x30bc, 0x00000000u }, { 0x30c0, 0x00000000u }, { 0x30c4, 0x00000000u },
	{ 0x30c8, 0x00000000u }, { 0x30cc, 0x00000000u }, { 0x30d0, 0x00000000u }, { 0x3800, 0x04202bc2u },
	{ 0x3804, 0x8003fc00u }, { 0x3808, 0x0600e005u }, { 0x380c, 0x0003fc90u }, { 0x3810, 0x04008000u },
	{ 0x3814, 0x0ff3fc80u }, { 0x3818, 0x0000501au }, { 0x381c, 0x0000380cu }, { 0x3820, 0x0003fc00u },
	{ 0x3824, 0x0600e005u }, { 0x3828, 0x0003fc90u }, { 0x382c, 0x04008000u }, { 0x3830, 0x0ff3fc80u },
	{ 0x3834, 0x0000501au }, { 0x3838, 0x0000380cu }, { 0x383c, 0x000ffc00u }, { 0x3840, 0x02008078u },
	{ 0x3844, 0x00008020u }, { 0x3848, 0x10009018u }, { 0x384c, 0x3fffffffu }, { 0x3850, 0x0000038bu },
	{ 0x3854, 0x00000000u }, { 0x3858, 0x000ffc00u }, { 0x385c, 0x02008020u }, { 0x3860, 0x00008020u },
	{ 0x3864, 0x0c819001u }, { 0x3868, 0x3ff6412cu }, { 0x386c, 0x00000000u }, { 0x3870, 0x00000000u },
	{ 0x3874, 0x02190182u }, { 0x3878, 0x02190182u }, { 0x3974, 0x00008000u }, { 0x3978, 0x00200000u },
	{ 0x397c, 0x00008000u }, { 0x3980, 0x0140140au }, { 0x3984, 0x0000801bu }, { 0x3988, 0x02001000u },
	{ 0x398c, 0x03f0e82eu }, { 0x3990, 0x000027ecu }, { 0x3994, 0x00001c08u }, { 0x3998, 0x00008000u },
	{ 0x399c, 0x0140140au }, { 0x39a0, 0x0000801bu }, { 0x39a4, 0x02001000u }, { 0x39a8, 0x03f0e82eu },
	{ 0x39ac, 0x000027bau }, { 0x39b0, 0x00001c08u }, { 0x39b4, 0x69cffc20u }, { 0x39b8, 0x00000282u },
	{ 0x39bc, 0x00008000u }, { 0x39c0, 0x00000000u }, { 0x39c4, 0x00004000u }, { 0x39c8, 0x00008000u },
	{ 0x39cc, 0x00000000u }, { 0x39d0, 0x00008000u }, { 0x39d4, 0x00000000u }, { 0x39d8, 0x00006400u },
	{ 0x39dc, 0x00007000u }, { 0x39e0, 0x00004000u }, { 0x39e4, 0x02200006u }, { 0x39e8, 0x00000c00u },
	{ 0x3e40, 0x06070707u }, { 0x3e44, 0x08070706u }, { 0x3e48, 0x0c0b0a09u }, { 0x3e4c, 0x11100f0du },
	{ 0x3e50, 0x15141312u }, { 0x3e54, 0x19181716u }, { 0x3e58, 0x1d1c1b1au }, { 0x3e5c, 0x1f1f1f1eu },
	{ 0x3e60, 0x06070707u }, { 0x3e64, 0x08070706u }, { 0x3e68, 0x0c0b0a09u }, { 0x3e6c, 0x11100f0du },
	{ 0x3e70, 0x15141312u }, { 0x3e74, 0x19181716u }, { 0x3e78, 0x1d1c1b1au }, { 0x3e7c, 0x1f1f1f1eu },
};

/*
 * VPSS SNR FHD overrides: diredgesmoothen (0x3000 bit 14) and the eight
 * winmeanhordiffthrdir* window thresholds, which the HD set raises from 0 to
 * 500.  Row order matches the table's, so they are applied over the image
 * above.
 */
static const struct histb_vpss_pq_default histb_vpss_pq_hd[] = {
	{ 0x3000, 0x08005046u }, { 0x3098, 0x0007d000u }, { 0x30a0, 0x0007d000u }, { 0x30a8, 0x0007d000u },
	{ 0x30b0, 0x0007d000u }, { 0x30b8, 0x0007d000u }, { 0x30c0, 0x0007d000u }, { 0x30c8, 0x0007d000u },
	{ 0x30d0, 0x0007d000u },
};

static void histb_vpss_load_pq(struct histb_vpss *vpss, u32 width)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(histb_vpss_pq_defaults); i++)
		histb_vpss_node_write(vpss, histb_vpss_pq_defaults[i].reg,
				      histb_vpss_pq_defaults[i].value);
	if (width > 720)
		for (i = 0; i < ARRAY_SIZE(histb_vpss_pq_hd); i++)
			histb_vpss_node_write(vpss, histb_vpss_pq_hd[i].reg,
					      histb_vpss_pq_hd[i].value);
}

static void histb_vpss_cv200_init(struct histb_vpss *vpss)
{
	histb_vpss_program_smmu(vpss, true);
	writel(HISTB_VPSS_MISC_DEFAULT, vpss->regs + HISTB_VPSS_MISC);
	writel(U32_MAX, vpss->regs + HISTB_VPSS_TIMEOUT);
	writel(vpss->backend->irq_enable,
	       vpss->regs + HISTB_VPSS_INT_MASK);
	writel(vpss->backend->int_all, vpss->regs + HISTB_VPSS_INT_CLEAR);
}

static const struct histb_vpss_backend histb_vpss_cv200_backend = {
	.int_mask_reg = HISTB_VPSS_INT_MASK,
	.int_all = HISTB_VPSS_INT_ALL,
	.int_done = HISTB_VPSS_INT_DONE,
	.int_error = HISTB_VPSS_INT_ERROR,
	.irq_enable = 0xfe,
	.dma_bits = 30,
	.dma_valid = histb_vpss_cv200_dma_valid,
	.init = histb_vpss_cv200_init,
	.load_coefficients = histb_vpss_load_zme_coefficients,
};

static const struct histb_vpss_backend histb_vpss_mv310_backend = {
	.mv310 = true,
	.int_mask_reg = MV310_VPSS_INT_MASK,
	.int_all = MV310_VPSS_INT_ALL,
	.int_done = BIT(3),
	.int_error = MV310_VPSS_INT_ERROR,
	.irq_enable = MV310_VPSS_IRQ_ENABLE,
	.dma_bits = 32,
	.dma_valid = histb_vpss_mv310_dma_valid,
	.init = histb_vpss_mv310_init,
	.load_coefficients = histb_vpss_mv310_load_coefficients,
	.detile = histb_vpss_mv310_detile,
};

static const struct histb_vpss_backend histb_vpss_gk6323_backend = {
	.gk6323 = true,
	.int_mask_reg = MV310_VPSS_INT_MASK,
	.int_all = MV310_VPSS_INT_ALL,
	.int_done = BIT(3),
	.int_error = MV310_VPSS_INT_ERROR,
	.irq_enable = MV310_VPSS_IRQ_ENABLE,
	.dma_bits = 32,
	.dma_valid = histb_vpss_cv200_dma_valid,
	.init = histb_vpss_gk6323_init,
	.load_coefficients = histb_vpss_mv310_load_coefficients,
};

int histb_vpss_dei(struct histb_vpss *vpss,
		   const struct histb_vpss_dei_frame *frame,
		   dma_addr_t output_dma)
{
	u32 stride = frame ? frame->stride : 0;
	u32 output_stride = frame ? frame->output_stride : 0;
	u32 field_stride;
	u32 chroma_off;
	u32 st_stride;
	u32 st_slot;
	u32 ctrl;
	u32 pnext_ack;
	unsigned long timeout;
	int ret;

	if (!vpss || !frame || !frame->width || !frame->height || !stride ||
	    !output_stride)
		return -EINVAL;
	if (vpss->backend->mv310)
		return histb_vpss_mv310_dei(vpss, frame, output_dma);
	if (vpss->backend->gk6323)
		return -EOPNOTSUPP;
	if (frame->width > HISTB_VPSS_DEI_MAX_WIDTH || frame->width & 1 ||
	    frame->height > HISTB_VPSS_DEI_MAX_HEIGHT / 2)
		return -EINVAL;
	if (stride & 15 || stride < frame->width * (frame->ten_bit ? 2 : 1))
		return -EINVAL;
	if (output_stride & 15 ||
	    output_stride < frame->width * (frame->ten_bit ? 2 : 1))
		return -EINVAL;
	if (stride > U16_MAX || output_stride > U16_MAX)
		return -EINVAL;
	if (!frame->ref_dma || !frame->cur_dma || !frame->nxt1_dma ||
	    !frame->nxt2_dma || !output_dma)
		return -EINVAL;
	if (upper_32_bits(frame->ref_dma) || upper_32_bits(frame->cur_dma) ||
	    upper_32_bits(frame->nxt1_dma) || upper_32_bits(frame->nxt2_dma) ||
	    upper_32_bits(output_dma))
		return -EINVAL;
	if (!histb_media_smmu_dma_range_valid(frame->ref_dma,
					      (size_t)stride * frame->height * 3) ||
	    !histb_media_smmu_dma_range_valid(frame->cur_dma,
					      (size_t)stride * frame->height * 3) ||
	    !histb_media_smmu_dma_range_valid(frame->nxt1_dma,
					      (size_t)stride * frame->height * 3) ||
	    !histb_media_smmu_dma_range_valid(frame->nxt2_dma,
					      (size_t)stride * frame->height * 3) ||
	    !histb_media_smmu_dma_range_valid(output_dma,
					      (size_t)output_stride * frame->height * 3))
		return -ERANGE;

	/*
	 * frame->height is the height of one field; the block reads a field out
	 * of the woven frame that holds it, so the image it is given is the
	 * whole frame.  VPSS_HAL_SetH265DeiCfg() - the vendor's de-interlace
	 * configuration - halves this on the way in:
	 *
	 *   SetImgSize(width, stInInfo.u32Height * 2, ...)
	 *   SetImgStride(LAST/CUR/NEXT1/NEXT2, u32Stride_Y, ...)
	 *
	 * i.e. the image size counts the woven frame's lines and the line step
	 * is the frame pitch, with bfield/bfield_first/bfield_mode telling the
	 * block which of the two fields to take from it.  Passing the field
	 * height instead makes the block treat half a field as its input.
	 */
	field_stride = stride;
	chroma_off = stride * frame->height * 2;

	mutex_lock(&vpss->lock);
	if (vpss->quiescing) {
		ret = -EBUSY;
		goto unlock;
	}

	ret = pm_runtime_resume_and_get(vpss->dev);
	if (ret < 0)
		goto unlock;
	if (vpss->engine_faulted) {
		ret = -EIO;
		goto put;
	}

	ret = histb_vpss_prepare_dei_st(vpss, frame->width, frame->height);
	if (ret < 0)
		goto put;

	st_stride = histb_vpss_dei_st_stride(frame->width);
	st_slot = st_stride * frame->height;

	/* VPSS_NEXT points to the complete register image in DMA memory. */
	memset(vpss->node, 0, HISTB_VPSS_NODE_SIZE);

	/*
	 * VPSS_REG_ResetAppReg(): the BSP starts every node as a copy of the
	 * whole PQ register image, so the de-interlacer is handed a node whose
	 * DB, SNR and TNR parameter regions are filled in as well.  Those
	 * regions are what the blocks' own state machines read, and leaving
	 * them at zero is the one thing that still differed from the BSP with
	 * the whole DEI block byte for byte correct: the engine loaded the
	 * node, the DEI words appeared in the register file, and the block
	 * stayed idle - diesta (0x1028) = 0, rawint = 0, eof count = 0.
	 *
	 * Everything written after this point is one of the HAL's SetXXX()
	 * calls, which VPSS_HAL_SetNode_H265_Step2_Dei() issues *after*
	 * VPSS_REG_ResetAppReg(), so they override individual fields of this
	 * image and never the other way round.
	 */
	histb_vpss_load_pq(vpss, frame->width);

	if (frame->pq.sharpness && frame->pq.sharpness != 50) {
		u32 boost = (frame->pq.sharpness > 50) ? (frame->pq.sharpness - 50) : 0;
		histb_vpss_node_write(vpss, HISTB_VPSS_DEI_PARAM_BASE + 0x08,
				      0xfec00200u + (boost << 8));
	}
	if (frame->pq.brightness && frame->pq.brightness != 50) {
		s32 b_offset = ((s32)frame->pq.brightness - 50) * 4;
		u32 bk = 0x02080200;
		if (b_offset > 0)
			bk += (u32)b_offset;
		else
			bk -= (u32)(-b_offset);
		histb_vpss_node_write(vpss, HISTB_VPSS_VHD0LBA_BK, bk);
	}

	/*
	 * VPSS_HAL_SetH265DeiCfg() - the vendor's de-interlace configuration
	 * for this block - is what the control word below reproduces:
	 *
	 *   SetImgReadMod(TRUE)   CTRL.bfield[31]
	 *   EnDei(TRUE)           CTRL.dei_en[7]
	 *   SetDeiTopFirst()      CTRL.bfield_first[29]
	 *   SetDeiFieldMode()     CTRL.bfield_mode[30]
	 *   SetMode(4-field)      DIECTRL.die_l_mode/die_c_mode = 1
	 *   SetDeiParaAddr()      VPSS_DEI_ADDR = node + 0x1000
	 *   SetIglbEn(TRUE)       CTRL.igbm_en[26]
	 *   SetIfmdEn(TRUE)       CTRL.ifmd_en[25]
	 *
	 * and the port, dbm and four_pix bits come from the same node's
	 * SetPortCfg()/SetDbmEn()/ResetAppReg().
	 */
	ctrl = histb_vpss_node_read(vpss, HISTB_VPSS_CTRL);
	ctrl |= HISTB_VPSS_CTRL_DEI_EN | HISTB_VPSS_CTRL_OUTPUT_EN;
	/* The BSP's linear four-field node leaves four_pix_en clear. */
	ctrl &= ~(u32)HISTB_VPSS_CTRL_FOUR_PIX;
	/* The ordinary four-field mode has no motion-compensation feedback. */
	ctrl &= ~(u32)(HISTB_VPSS_CTRL_MCDI_EN | HISTB_VPSS_CTRL_MEDS_EN);
	ctrl |= HISTB_VPSS_CTRL_BFIELD;		/* SetImgReadMod(HI_TRUE) */
	ctrl |= HISTB_VPSS_CTRL_IGBM_EN;	/* SetIglbEn(HI_TRUE) */
	ctrl |= HISTB_VPSS_CTRL_IFMD_EN;	/* SetIfmdEn(HI_TRUE) */
	if (!frame->top_field_first)
		ctrl |= HISTB_VPSS_CTRL_BFIELD_FIRST;
	else
		ctrl &= ~HISTB_VPSS_CTRL_BFIELD_FIRST;
	if (frame->bottom_field)
		ctrl |= HISTB_VPSS_CTRL_BFIELD_MODE;	/* SetDeiFieldMode */
	else
		ctrl &= ~HISTB_VPSS_CTRL_BFIELD_MODE;
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);

	/* VPSS_REG_SetStRdAddr/SetStWrAddr/SetStStride - motion statistics. */
	histb_vpss_node_write(vpss, HISTB_VPSS_ST_RD_ADDR,
			      lower_32_bits(vpss->dei_st_dma +
					    (vpss->dei_st_seq % 3) * st_slot));
	histb_vpss_node_write(vpss, HISTB_VPSS_ST_WR_ADDR,
			      lower_32_bits(vpss->dei_st_dma +
					    ((vpss->dei_st_seq + 1) % 3) * st_slot));
	histb_vpss_node_write(vpss, HISTB_VPSS_ST_STRIDE, st_stride);
	vpss->dei_st_seq++;
	/*
	 * The de-interlaced frame leaves through the port - VHD0YADDR/CADDR/
	 * STRIDE/SIZE and CTRL.vhd0_en below - which is what both of the BSP's
	 * de-interlace nodes do.  VPSS_NX2Y_LB_ADDR/NX2C_LB_ADDR/NX2_LB_STRIDE
	 * are the luma/chroma low-bit planes of a 10-bit input and remain clear
	 * for an 8-bit input.
	 */
	/*
	 * SetImgSize() of the de-interlace node: the image is the woven frame
	 * the four fields live in, not one field of it.  With bfield set, the
	 * block takes the field it wants out of that frame; giving it the field
	 * height instead makes it process half a field's worth of lines.
	 */
	histb_vpss_node_write(vpss, HISTB_VPSS_IMG_SIZE,
			      ((frame->height * 2) - 1) << 16 |
			      (frame->width - 1));

	/* The four fields, in the same group-of-four layout as the registers. */
	histb_vpss_dei_field(vpss, HISTB_VPSS_DEI_REF_CTRL,
			     HISTB_VPSS_DEI_REFYADDR, HISTB_VPSS_DEI_REFCADDR,
			     HISTB_VPSS_DEI_REFSTRIDE, frame->ref_dma,
			     field_stride, chroma_off);
	histb_vpss_dei_field(vpss, HISTB_VPSS_DEI_CUR_CTRL,
			     HISTB_VPSS_DEI_CURYADDR, HISTB_VPSS_DEI_CURCADDR,
			     HISTB_VPSS_DEI_CURSTRIDE, frame->cur_dma,
			     field_stride, chroma_off);
	histb_vpss_dei_field(vpss, HISTB_VPSS_DEI_NXT1_CTRL,
			     HISTB_VPSS_DEI_NXT1YADDR, HISTB_VPSS_DEI_NXT1CADDR,
			     HISTB_VPSS_DEI_NXT1STRIDE, frame->nxt1_dma,
			     field_stride, chroma_off);
	histb_vpss_dei_field(vpss, HISTB_VPSS_DEI_NXT2_CTRL,
			     HISTB_VPSS_DEI_NXT2YADDR, HISTB_VPSS_DEI_NXT2CADDR,
			     HISTB_VPSS_DEI_NXT2STRIDE, frame->nxt2_dma,
			     field_stride, chroma_off);

	/* Follow VPSS_HAL_SetFieldNode() for field-node pipeline state. */
	histb_vpss_node_write(vpss, HISTB_VPSS_MISC, HISTB_VPSS_MISC_DEFAULT);
	histb_vpss_node_write(vpss, HISTB_VPSS_INT_MASK, 0xff);
	/*
	 * H.265 Step2 programs NEXT2_FIELD here.  The register helper maps
	 * that channel to ref_nxt_pix_bitw (bit 22), not in_pix_bitw (bit 21).
	 */
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL2,
			      frame->ten_bit ? HISTB_VPSS_CTRL2_REF_NXT_BITW : 0);
	/* CTRL3: no input crop. */
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL3, 0);

	/* The block reads its own tuning block from inside the register map. */
	/*
	 * VPSS_REG_SetDeiParaAddr(): the address the block fetches its tuning
	 * block from.  The BSP computes it as
	 *
	 *   u32AppPhy + VPSS_REG_SIZE_CALC(VPSS_CTRL, VPSS_DIECTRL)
	 *             - sizeof(HI_U32)
	 *
	 * and VPSS_REG_SIZE_CALC() adds sizeof(HI_U32) back, so the value is
	 * the plain offset of VPSS_DIECTRL inside the node: 0x1000.
	 */
	histb_vpss_node_write(vpss, HISTB_VPSS_DEI_ADDR,
			      lower_32_bits(vpss->node_dma +
					    HISTB_VPSS_DEI_PARAM_BASE));

	/* Configure the remaining field-node pipeline stages. */
	{
		u32 c = histb_vpss_node_read(vpss, HISTB_VPSS_CTRL);

		/* SetProtEn(FALSE) selects prot=2; zero is the secure encoding. */
		c &= ~(u32)(HISTB_VPSS_CTRL_PROT | HISTB_VPSS_CTRL_RFR_EN |
			    HISTB_VPSS_CTRL_TNR_EN | HISTB_VPSS_CTRL_SNR_EN);
		c |= HISTB_VPSS_CTRL_PROT_NONSECURE;
		/* Match the four-field HAL's DBM size gate. */
		c &= ~(u32)HISTB_VPSS_CTRL_DBM_EN;
		if (frame->width > 128 && frame->height > 64)
			c |= HISTB_VPSS_CTRL_DBM_EN;
		histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, c);

		/* SetDcmpEn(FALSE) - no compressed frame store. */
		histb_vpss_node_write(vpss, HISTB_VPSS_INPUT_CTRL, 0);

		/*
		 * VPSS_REG_SetAlgParaAddr(): every BSP node builder calls it,
		 * and it is what gives the DBM and SNR blocks a parameter
		 * block to fetch.  The value is the plain offset of the
		 * block's first register inside the node - VPSS_DB_CTRL at
		 * 0x2500 and VPSS_SNR_ENABLE at 0x3000 (VPSS_REG_SIZE_CALC()
		 * adds back the word it subtracts).
		 */
		histb_vpss_node_write(vpss, HISTB_VPSS_DBM_ADDR,
				      lower_32_bits(vpss->node_dma +
						    HISTB_VPSS_DB_PARA));
		histb_vpss_node_write(vpss, HISTB_VPSS_SNR_ADDR,
				      lower_32_bits(vpss->node_dma +
						    HISTB_VPSS_SNR_PARA));
	}

	/* SetRefWidth / SetRefHight encode both dimensions as value minus one. */
	histb_vpss_node_write(vpss, HISTB_VPSS_REFSIZE,
				      ((((frame->height * 2) - 1) & 0x1fff) << 16) |
				      ((frame->width - 1) & 0x1fff));

	/* IGBM/IFMD write statistics to the region after the motion ring. */
	histb_vpss_node_write(vpss, HISTB_VPSS_STT_W_ADDR,
			      lower_32_bits(vpss->dei_st_dma + vpss->dei_st_size -
					    HISTB_VPSS_STT_W_SIZE));
	u32 out_w = frame->target_width ? frame->target_width : frame->width;
	u32 out_h = frame->target_height ? frame->target_height : (frame->height * 2);

	histb_vpss_config_dei_port(vpss, frame->width, frame->height * 2,
				   out_w, out_h);
	histb_vpss_node_write(vpss, HISTB_VPSS_TNR_ADDR,
			      lower_32_bits(vpss->node_dma + 0x3800));
	histb_vpss_node_write(vpss, HISTB_VPSS_TNR_CLUT_ADDR,
			      lower_32_bits(vpss->node_dma + 0x3b00));
	/* Match the HAL's interrupt setup: EOF_END/IP_USED finish the job. */
	histb_vpss_node_write(vpss, HISTB_VPSS_INT_MASK, 0xfe);
	histb_vpss_node_write(vpss, HISTB_VPSS_NEXT, 0);

	reinit_completion(&vpss->completion);
	vpss->irq_state = 0;
	writel(HISTB_VPSS_INT_ALL, vpss->regs + HISTB_VPSS_INT_CLEAR);
	writel(HISTB_VPSS_MISC_DEFAULT, vpss->regs + HISTB_VPSS_MISC);
	/* VPSS_HAL_SetClockEn() writes the same mask to the live window. */
	writel(0xfe, vpss->regs + HISTB_VPSS_INT_MASK);
	/* The BSP submits the chain through live PNEXT and START registers. */
	/* Bypass only when no identity SMMU page tables are available. */
	histb_vpss_program_node_smmu(vpss);

	/*
	 * Port/VHD0 output: the de-interlaced frame is one progressive frame of
	 * twice the field height, written to the caller's surface at the
	 * caller's pitch.  VPSS_HAL_SetPortCfg() is the vendor's version -
	 * SetFrmSize(h, w), SetFrmAddr(Y, C), SetFrmStride(outYStride, ...),
	 * SetFrmFormat(format), EnPort(TRUE) - and it uses the *destination*
	 * stride, not the input's.
	 */
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0_SIZE,
			      ((out_h - 1) << 16) | (out_w - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0_Y_ADDR, lower_32_bits(output_dma));
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0_C_ADDR,
			      lower_32_bits(output_dma + output_stride * out_h));
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0_STRIDE,
			      output_stride << 16 | output_stride);
	{
		u32 c2 = histb_vpss_node_read(vpss, HISTB_VPSS_CTRL2) &
			 ~(u32)HISTB_VPSS_CTRL2_VHD0_FORMAT;
		histb_vpss_node_write(vpss, HISTB_VPSS_CTRL2,
				      c2 | (HISTB_VPSS_FMT_420 << 12));
	}
	histb_vpss_node_write(vpss, HISTB_VPSS_VHD0_CTRL,
			      HISTB_VPSS_OUTPUT_DITHER |
			      HISTB_VPSS_OUTPUT_DITHER_ROUND);

	/*
	 * With MCDI off the block never touches the block-motion, region-motion
	 * or projection buffers, so they stay clear: VPSS_HAL_SetNode_H265_
	 * Step2_Dei() leaves them at zero too, and only VPSS_HAL_SetMcDeiCfg()
	 * fills them in, from buffers sized by the MCDI allocator.
	 */

	/* This job has one node, at index zero, and no following node. */
	histb_vpss_node_write(vpss, HISTB_VPSS_NODE_ID, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_NEXT, 0);
	histb_vpss_node_write(vpss, HISTB_VPSS_START, 1);
	/* Keep the live window's port copy consistent as the BSP does. */
	writel(histb_vpss_node_read(vpss, HISTB_VPSS_CTRL3),
	       vpss->regs + HISTB_VPSS_CTRL3);
	writel(0, vpss->regs + HISTB_VPSS_VHD0CROP_POS);
	writel(histb_vpss_node_read(vpss, HISTB_VPSS_VHD0CROP_SIZE),
	       vpss->regs + HISTB_VPSS_VHD0CROP_SIZE);
	/* Publish the complete node before starting the engine. */
	writel(lower_32_bits(vpss->node_dma), vpss->regs + HISTB_VPSS_NEXT);
	wmb();
	writel(1, vpss->regs + HISTB_VPSS_START);
	/* Match VPSS_DRV_Set_VPSS_PNEXT()'s posted-write readback. */
	pnext_ack = readl(vpss->regs + HISTB_VPSS_NEXT);

	timeout = wait_for_completion_timeout(&vpss->completion,
					      msecs_to_jiffies(HISTB_VPSS_JOB_TIMEOUT_MS));
	if (!timeout) {
		{
			unsigned int q;

			dev_err(vpss->dev,
				"dei timed out: intstate=%#x intmask=%#x pnext=%#x ack=%#x start=%#x ctrl=%#x\n",
				readl(vpss->regs + HISTB_VPSS_INT_STATE),
				readl(vpss->regs + HISTB_VPSS_INT_MASK),
				readl(vpss->regs + HISTB_VPSS_NEXT),
				pnext_ack,
				readl(vpss->regs + HISTB_VPSS_START),
				readl(vpss->regs + HISTB_VPSS_CTRL));
			/* Record raw status and the field slots latched from the node. */
			dev_err(vpss->dev,
				"dei raw=%#x eofcnt=%#x ctrl2=%#x ctrl3=%#x imgsize=%#x refsize=%#x nodeid=%#x\n",
				readl(vpss->regs + HISTB_VPSS_RAW_INT),
				readl(vpss->regs + HISTB_VPSS_EOF_CNT),
				readl(vpss->regs + HISTB_VPSS_CTRL2),
				readl(vpss->regs + HISTB_VPSS_CTRL3),
				readl(vpss->regs + HISTB_VPSS_IMG_SIZE),
				readl(vpss->regs + HISTB_VPSS_REFSIZE),
				readl(vpss->regs + HISTB_VPSS_NODE_ID));
			dev_err(vpss->dev,
				"dei stra=%#x stwa=%#x stst=%#x stt=%#x dbm=%#x snr=%#x tnr=%#x dei=%#x zme=%#x misc=%#x to=%#x\n",
				readl(vpss->regs + HISTB_VPSS_ST_RD_ADDR),
				readl(vpss->regs + HISTB_VPSS_ST_WR_ADDR),
				readl(vpss->regs + HISTB_VPSS_ST_STRIDE),
				readl(vpss->regs + HISTB_VPSS_STT_W_ADDR),
				readl(vpss->regs + HISTB_VPSS_DBM_ADDR),
				readl(vpss->regs + HISTB_VPSS_SNR_ADDR),
				readl(vpss->regs + HISTB_VPSS_TNR_ADDR),
				readl(vpss->regs + HISTB_VPSS_DEI_ADDR),
				readl(vpss->regs + HISTB_VPSS_ZME_ADDR),
				readl(vpss->regs + HISTB_VPSS_MISC),
				readl(vpss->regs + HISTB_VPSS_TIMEOUT));
			for (q = 0x100; q < 0x140; q += 16)
				dev_err(vpss->dev,
					"fld[%03x]=%08x %08x %08x %08x\n", q,
					readl(vpss->regs + q), readl(vpss->regs + q + 4),
					readl(vpss->regs + q + 8), readl(vpss->regs + q + 12));
			for (q = 0x1000; q < 0x10d0; q += 16)
				dev_err(vpss->dev,
					"die[%03x]=%08x %08x %08x %08x\n", q,
					readl(vpss->regs + q), readl(vpss->regs + q + 4),
					readl(vpss->regs + q + 8), readl(vpss->regs + q + 12));
			for (q = 0x1100; q < 0x11a0; q += 16)
				dev_err(vpss->dev,
					"die[%03x]=%08x %08x %08x %08x\n", q,
					readl(vpss->regs + q), readl(vpss->regs + q + 4),
					readl(vpss->regs + q + 8), readl(vpss->regs + q + 12));
			/* diesta: the de-interlacer's own state machine. */
			dev_err(vpss->dev, "dei diesta=%#x\n",
				readl(vpss->regs + HISTB_VPSS_DIESTA));
			histb_vpss_dump_state(vpss, "dei");
			/* Dump the PQ parameter regions at their node offsets. */
			{
				static const u32 pq_dump[] = {
					0x2000, 0x2500, 0x2600, 0x2700,
					0x2800, 0x3000, 0x3800, 0x3b00
				};
				unsigned int d;

				for (d = 0; d < ARRAY_SIZE(pq_dump); d++)
					for (q = pq_dump[d]; q < pq_dump[d] + 0x20;
					     q += 16)
						dev_err(vpss->dev,
							"pq[%04x]=%08x %08x %08x %08x\n",
							q, readl(vpss->regs + q),
							readl(vpss->regs + q + 4),
							readl(vpss->regs + q + 8),
							readl(vpss->regs + q + 12));
			}
			/*
			 * The vendor dumps VPSS_DEBUG0 when its logic times
			 * out; DEBUG22 carries vpss_zme_done and DEBUG27 the
			 * per-channel command counters, which is where a stuck
			 * DDR access shows up.
			 */
			for (q = 0x4000; q < 0x4070; q += 16)
				dev_err(vpss->dev,
					"dbg[%04x]=%08x %08x %08x %08x\n", q,
					readl(vpss->regs + q), readl(vpss->regs + q + 4),
					readl(vpss->regs + q + 8), readl(vpss->regs + q + 12));
		}
		ret = -ETIMEDOUT;
	} else if (vpss->irq_state & HISTB_VPSS_INT_ERROR) {
		dev_err(vpss->dev, "dei failed, state=%#x raw=%#x eofcnt=%#x\n",
			vpss->irq_state,
			readl(vpss->regs + HISTB_VPSS_RAW_INT),
			readl(vpss->regs + HISTB_VPSS_EOF_CNT));
		histb_vpss_dump_state(vpss, "dei-err");
		ret = -EIO;
	} else {
		ret = 0;
	}

	/* A failed field node must stop touching the shared DMA surfaces. */
	if (ret)
		histb_vpss_reset(vpss);
	if (vpss->clock_enabled)
		writel(0, vpss->regs + HISTB_VPSS_CTRL);
put:
	pm_runtime_put(vpss->dev);
unlock:
	mutex_unlock(&vpss->lock);
	return ret;
}


static bool histb_vpss_cv200_scale_valid(u32 iw, u32 ih, u32 ow, u32 oh)
{
	/* The ZME ratio registers encode less than 16:1 in each axis. */
	return (u64)iw < (u64)ow * HISTB_VPSS_ZME_MAX_REDUCTION &&
	       (u64)ih < (u64)oh * HISTB_VPSS_ZME_MAX_REDUCTION;
}

static size_t histb_vpss_nr_size(const struct histb_vpss_nr *nr)
{
	return 2 * (nr->frame_size + nr->mad_size) + HISTB_VPSS_STT_W_SIZE;
}

static void histb_vpss_nr_free(struct histb_vpss *vpss, struct histb_vpss_nr *nr)
{
	if (nr->cpu)
		dma_free_coherent(vpss->dev, histb_vpss_nr_size(nr), nr->cpu, nr->dma);
	*nr = (struct histb_vpss_nr) { };
}

static int histb_vpss_nr_alloc(struct histb_vpss *vpss, struct histb_vpss_nr *nr,
			       u32 width, u32 height)
{
	size_t size;

	/* WBC_MODE_NORMAL and NR_MODE_FRAME on CV200 both have two slots. */
	nr->stride = ALIGN(width, 64);
	nr->mad_stride = ALIGN(DIV_ROUND_UP(width * 5, 8), 64);
	nr->frame_size = (size_t)nr->stride * (height + height / 2);
	nr->mad_size = (size_t)nr->mad_stride * height;
	size = histb_vpss_nr_size(nr);
	nr->cpu = dma_alloc_coherent(vpss->dev, size, &nr->dma, GFP_KERNEL);
	if (!nr->cpu)
		return -ENOMEM;
	if (!histb_vpss_dma_valid(vpss, nr->dma, size)) {
		histb_vpss_nr_free(vpss, nr);
		return -ERANGE;
	}

	return 0;
}

static void histb_vpss_nr_configure(struct histb_vpss *vpss,
				    const struct histb_vpss_frame *frame,
				    struct histb_vpss_nr *nr, u32 width, u32 height)
{
	dma_addr_t mad_base = nr->dma + 2 * nr->frame_size;
	dma_addr_t frame_out = nr->dma + nr->next * nr->frame_size;
	dma_addr_t mad_out = mad_base + nr->next * nr->mad_size;
	dma_addr_t mad_in = mad_base + (nr->next ^ 1) * nr->mad_size;
	dma_addr_t ref = nr->dma + (nr->next ^ 1) * nr->frame_size;
	u32 ref_stride = nr->stride;

	/* The BSP seeds CUR with NEXT2 until a reference has completed. */
	if (!nr->valid) {
		ref = frame->input_dma;
		ref_stride = frame->input_stride;
		memset(nr->cpu + 2 * nr->frame_size, 0, 2 * nr->mad_size);
	}

	histb_vpss_dei_field(vpss, HISTB_VPSS_DEI_CUR_CTRL,
			     HISTB_VPSS_DEI_CURYADDR, HISTB_VPSS_DEI_CURCADDR,
			     HISTB_VPSS_DEI_CURSTRIDE, ref, ref_stride,
			     ref_stride * height);
	histb_vpss_node_write(vpss, HISTB_VPSS_REFSIZE,
			      (height - 1) << 16 | (width - 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_RFR_Y_ADDR, lower_32_bits(frame_out));
	histb_vpss_node_write(vpss, HISTB_VPSS_RFR_C_ADDR,
			      lower_32_bits(frame_out + nr->stride * height));
	histb_vpss_node_write(vpss, HISTB_VPSS_RFR_STRIDE, nr->stride << 16 | nr->stride);
	histb_vpss_node_write(vpss, HISTB_VPSS_MAD_R_ADDR, lower_32_bits(mad_in));
	histb_vpss_node_write(vpss, HISTB_VPSS_MAD_W_ADDR, lower_32_bits(mad_out));
	histb_vpss_node_write(vpss, HISTB_VPSS_SNR_MAD_R_ADDR, lower_32_bits(mad_out));
	histb_vpss_node_write(vpss, HISTB_VPSS_MAD_STRIDE, nr->mad_stride);
	histb_vpss_node_write(vpss, HISTB_VPSS_STT_W_ADDR,
			      lower_32_bits(mad_base + 2 * nr->mad_size));
	histb_vpss_node_write(vpss, HISTB_VPSS_TNR_ADDR,
			      lower_32_bits(vpss->node_dma + HISTB_VPSS_TNR_PARAM_BASE));
	histb_vpss_node_write(vpss, HISTB_VPSS_TNR_CLUT_ADDR,
			      lower_32_bits(vpss->node_dma + HISTB_VPSS_TNR_CLUT_BASE));
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL,
			      histb_vpss_node_read(vpss, HISTB_VPSS_CTRL) |
			      HISTB_VPSS_CTRL_TNR_EN | HISTB_VPSS_CTRL_RFR_EN);
}

static bool histb_vpss_rotation_valid(u32 iw, u32 ih, u32 ow, u32 oh)
{
	return iw == oh && ih == ow &&
	       IS_ALIGNED(iw | ih, HISTB_VPSS_CV200_ROTATE_ALIGN);
}

static int histb_vpss_submit(struct histb_vpss *vpss)
{
	unsigned long timeout;

	reinit_completion(&vpss->completion);
	vpss->irq_state = 0;
	writel(vpss->backend->int_all, vpss->regs + HISTB_VPSS_INT_CLEAR);
	if (vpss->backend->gk6323)
		writel(0xf, vpss->regs + GK6323_VPSS_SMMU_INTNS_CLR);
	writel(HISTB_VPSS_MISC_DEFAULT, vpss->regs + HISTB_VPSS_MISC);
	dma_wmb();
	writel(lower_32_bits(vpss->node_dma), vpss->regs + HISTB_VPSS_NEXT);
	/* The engine must observe PNEXT only after the complete DDR node. */
	wmb();
	writel(1, vpss->regs + HISTB_VPSS_START);
	timeout = wait_for_completion_timeout(&vpss->completion,
					      msecs_to_jiffies(HISTB_VPSS_JOB_TIMEOUT_MS));
	if (!timeout) {
		histb_vpss_dump_state(vpss, "timeout");
		dev_err(vpss->dev, "post-processing timed out\n");
		return -ETIMEDOUT;
	}
	if (vpss->irq_state & vpss->backend->int_error) {
		histb_vpss_dump_state(vpss, "error");
		dev_err(vpss->dev, "post-processing failed, state=%#x\n", vpss->irq_state);
		return -EIO;
	}
	return 0;
}

static int histb_vpss_rotate(struct histb_vpss *vpss,
			     const struct histb_vpss_frame *frame, u32 rotate)
{
	int ret;

	/* Both plane nodes report statistics to the same scratch area. */
	if (!vpss->stt_dma) {
		void *cpu = dmam_alloc_coherent(vpss->dev, HISTB_VPSS_STT_W_SIZE,
					       &vpss->stt_dma, GFP_KERNEL);

		if (!cpu)
			return -ENOMEM;
		if (!histb_vpss_dma_valid(vpss, vpss->stt_dma, HISTB_VPSS_STT_W_SIZE)) {
			dmam_free_coherent(vpss->dev, HISTB_VPSS_STT_W_SIZE, cpu, vpss->stt_dma);
			vpss->stt_dma = 0;
			return -ERANGE;
		}
	}
	/* Do not publish CAPTURE until both the luma and chroma passes retire. */
	histb_vpss_build_rotation(vpss, frame, rotate, false);
	ret = histb_vpss_submit(vpss);
	if (ret)
		return ret;
	histb_vpss_build_rotation(vpss, frame, rotate, true);
	return histb_vpss_submit(vpss);
}

static int histb_vpss_process(struct histb_vpss *vpss,
			      const struct histb_vpss_frame *frame,
			      struct histb_vpss_nr *nr,
			      const struct histb_vpss_transform *transform)
{
	struct histb_media_smmu_mapping input_map = { }, output_map = { };
	struct histb_vpss_frame mapped_frame;
	const struct histb_vpss_frame *hwframe = frame;
	size_t required_input_size;
	size_t required_output_size;
	u32 input_width;
	u32 input_height;
	u32 rotate = transform ? transform->rotation : 0;
	u32 fmt_in = transform ? transform->input_format : HISTB_VPSS_SP420;
	u32 fmt_out = transform ? transform->output_format : HISTB_VPSS_SP420;
	const struct v4l2_rect *crop = transform && transform->crop.width ? &transform->crop : NULL;
	bool linear;
	bool uhd;
	bool direct_output;
	bool gk_mapped = false;
	bool pm_active = false;
	bool need_reset = false;
	dma_addr_t output_dma;
	u32 output_stride;
	int ret;

	if (vpss && vpss->backend->detile)
		return vpss->backend->detile(vpss, frame);

	if (vpss && vpss->backend->gk6323 &&
	    (!frame || frame->input_layout != HISTB_VPSS_INPUT_GK6323_LINEAR ||
	     frame->input_ten_bit || frame->output_ten_bit ||
	     frame->output_packed_ten_bit || frame->input_packed_yuv ||
	     frame->output_packed_yuv || rotate || nr))
		return -EOPNOTSUPP;

	if (!vpss || !frame || !frame->width || !frame->height ||
	    !frame->input_stride || frame->width & 3 ||
	    !is_power_of_2(frame->input_height_align) ||
	    frame->input_height_align > U16_MAX ||
	    frame->width > U16_MAX || frame->height > U16_MAX ||
	    frame->input_stride > U16_MAX ||
	    frame->input_stride < (frame->input_width ?: frame->width) ||
	    upper_32_bits(frame->input_dma))
		return -EINVAL;
	input_width = frame->input_width ?: frame->width;
	input_height = frame->input_height ?: frame->height;
	if (!input_width || !input_height || input_width & 3 ||
	    input_width > U16_MAX || input_height > U16_MAX ||
	    input_height & 1 || frame->height & 1 ||
	    (!rotate && !histb_vpss_cv200_scale_valid(crop ? crop->width : input_width,
						      crop ? crop->height : input_height,
						      frame->width, frame->height)))
		return -EINVAL;
	linear = frame->input_layout == HISTB_VPSS_INPUT_CV200_LINEAR ||
		  frame->input_layout == HISTB_VPSS_INPUT_GK6323_LINEAR;
	uhd = linear && histb_vpss_cv200_uhd_input(input_width, input_height);
	if (rotate && (!linear || uhd ||
		       !histb_vpss_rotation_valid(input_width, input_height,
						 frame->width, frame->height)))
		return -EINVAL;
	if (!linear && (frame->input_layout != HISTB_VPSS_INPUT_CV200 ||
			frame->output_nv21))
		return -EINVAL;
	if (linear && (frame->input_ten_bit || frame->output_ten_bit ||
		       frame->output_packed_ten_bit || frame->input_packed_yuv ||
		       frame->output_packed_yuv))
		return -EOPNOTSUPP;
	if ((fmt_in || fmt_out) && (!linear || rotate || uhd || nr))
		return -EINVAL;
	if (linear && (input_width < HISTB_VPSS_CV200_MIN_DIM ||
		       frame->width < HISTB_VPSS_CV200_MIN_DIM ||
		       input_height < HISTB_VPSS_CV200_MIN_DIM ||
		       frame->height < HISTB_VPSS_CV200_MIN_DIM ||
		       frame->width > HISTB_VPSS_CV200_MAX_WIDTH ||
		       (!uhd && (input_width > HISTB_VPSS_CV200_MAX_WIDTH ||
				 input_height > HISTB_VPSS_CV200_MAX_HEIGHT)) ||
		       (!rotate && frame->height > HISTB_VPSS_CV200_MAX_HEIGHT) ||
		       frame->input_height_align != 1 || !frame->input_size ||
		       !frame->output_dma ||
		       !IS_ALIGNED(frame->input_stride,
				   uhd ? HISTB_VPSS_CV200_UHD_PITCH_ALIGN :
					 HISTB_VPSS_CV200_IN_PITCH_ALIGN) ||
		       !IS_ALIGNED(frame->output_stride,
				   HISTB_VPSS_CV200_OUT_PITCH_ALIGN) ||
		       !IS_ALIGNED(frame->input_dma | frame->output_dma,
				   HISTB_VPSS_CV200_DMA_ALIGN)))
		return -EINVAL;
	/* Only the proven native CV200 ten-bit route may expose packed NV15. */
	if (frame->output_packed_ten_bit &&
	    (frame->input_layout != HISTB_VPSS_INPUT_CV200 ||
	     !frame->input_ten_bit || !frame->output_ten_bit ||
	     frame->input_packed_yuv || frame->output_packed_yuv ||
	     frame->input_nv21 || !frame->input_size ||
	     input_width != frame->width || input_height != frame->height ||
	     frame->width > 4096 || frame->height > 2304 ||
	     !frame->output_dma || (frame->output_dma & 63) ||
	     frame->output_stride != histb_vpss_output_stride(frame)))
		return -EOPNOTSUPP;
	if (fmt_in != HISTB_VPSS_SP420) {
		bool packed = fmt_in != HISTB_VPSS_SP422;

		if (frame->input_stride < input_width * (packed ? 2 : 1) ||
		    (!packed && input_height & 3))
			return -EINVAL;
		required_input_size = (size_t)frame->input_stride * input_height * (packed ? 1 : 2);
	} else {
		ret = histb_vpss_input_size(frame, &required_input_size);
		if (ret)
			return ret;
	}
	if (frame->input_size && frame->input_size < required_input_size)
		return -EINVAL;
	if (!histb_media_smmu_dma_range_valid(frame->input_dma,
					      required_input_size))
		return -ERANGE;
	if (fmt_out == HISTB_VPSS_SP422) {
		if (frame->height & 3)
			return -EINVAL;
		required_output_size = (size_t)frame->output_stride * frame->height * 2;
	} else {
		ret = histb_vpss_output_size(frame, &required_output_size);
		if (ret)
			return ret;
	}
	if (frame->output_size < required_output_size)
		return -EINVAL;
	if (frame->output_stride <
	    (frame->output_packed_ten_bit ? histb_vpss_output_stride(frame) :
	     frame->width * (frame->output_ten_bit ? 2 : 1)) ||
	    upper_32_bits(frame->output_dma))
		return -EINVAL;
	direct_output = (!frame->output_ten_bit ||
			 frame->output_packed_ten_bit) && frame->output_dma;
	if ((!direct_output && !frame->output_cpu) ||
	    (direct_output &&
	     frame->output_stride < histb_vpss_output_stride(frame)))
		return -EINVAL;
	if (histb_vpss_output_stride(frame) > U16_MAX ||
	    (direct_output &&
	     (frame->output_stride > U16_MAX ||
	      !histb_media_smmu_dma_range_valid(frame->output_dma,
					       required_output_size))))
		return -ERANGE;
	/* The linear reader and writer cannot safely operate in place. */
	if (linear && frame->input_dma < frame->output_dma + required_output_size &&
	    frame->output_dma < frame->input_dma + required_input_size)
		return -EINVAL;

	mutex_lock(&vpss->lock);
	if (vpss->quiescing) {
		ret = -EBUSY;
		goto unlock;
	}
	if (direct_output) {
		output_dma = frame->output_dma;
		output_stride = frame->output_stride;
	} else {
		ret = histb_vpss_prepare_staging(vpss, frame);
		if (ret)
			goto unlock;
		output_dma = vpss->staging_dma;
		output_stride = histb_vpss_output_stride(frame);
	}
	if (vpss->backend->gk6323) {
		ret = histb_media_smmu_map_phys(&vpss->smmu, frame->input_dma,
					required_input_size, SZ_4K, &input_map);
		if (ret)
			goto unlock;
		ret = histb_media_smmu_map_phys(&vpss->smmu, output_dma,
					required_output_size, SZ_4K, &output_map);
		if (ret) {
			histb_media_smmu_unmap(&input_map);
			goto unlock;
		}
		mapped_frame = *frame;
		mapped_frame.input_dma = input_map.iova;
		output_dma = output_map.iova;
		hwframe = &mapped_frame;
		gk_mapped = true;
	}

	ret = pm_runtime_resume_and_get(vpss->dev);
	if (ret < 0)
		goto cleanup_mapping;
	pm_active = true;
	if (vpss->engine_faulted) {
		ret = -EIO;
		goto cleanup_mapping;
	}

	if (rotate) {
		ret = histb_vpss_rotate(vpss, frame, rotate);
	} else {
		if (vpss->backend->gk6323)
			histb_vpss_gk6323_build_node(vpss, hwframe, output_dma,
							      output_stride, transform);
		else
			histb_vpss_build_node(vpss, frame, output_dma, output_stride,
					      !!nr, transform);
		if (nr)
			histb_vpss_nr_configure(vpss, frame, nr, input_width, input_height);
		if (!direct_output)
			dma_sync_single_for_device(vpss->dev, vpss->staging_dma,
						   vpss->staging_size, DMA_FROM_DEVICE);
		ret = histb_vpss_submit(vpss);
		if (!ret && !direct_output) {
			dma_sync_single_for_cpu(vpss->dev, vpss->staging_dma,
						vpss->staging_size, DMA_FROM_DEVICE);
			if (frame->output_ten_bit)
				histb_vpss_unpack_p010(vpss, frame);
			else
				histb_vpss_copy_nv12(vpss, frame);
		}
	}
	need_reset = ret != 0;
cleanup_mapping:
	if (need_reset)
		histb_vpss_reset(vpss);
	if (gk_mapped) {
		histb_media_smmu_unmap(&output_map);
		histb_media_smmu_unmap(&input_map);
	}
	if (pm_active) {
		pm_runtime_mark_last_busy(vpss->dev);
		pm_runtime_put_autosuspend(vpss->dev);
	}

unlock:
	if (nr) {
		nr->valid = !ret;
		if (!ret)
			nr->next ^= 1;
	}
	mutex_unlock(&vpss->lock);
	return ret;
}

int histb_vpss_detile(struct histb_vpss *vpss, const struct histb_vpss_frame *frame)
{
	return histb_vpss_process(vpss, frame, NULL, NULL);
}
EXPORT_SYMBOL_GPL(histb_vpss_detile);
EXPORT_SYMBOL_GPL(histb_vpss_dei);

struct histb_vpss_mcdi_bank {
	u32 offset;
	u32 slot;
	u32 pitch;
};

struct histb_vpss_mcdi {
	struct device *dev;
	void *cpu;
	dma_addr_t dma;
	u32 size;
	u32 width;
	u32 height;
	u32 stt;
	u8 head;
	bool valid;
	bool tff;
	struct histb_vpss_field history[3];
	struct histb_vpss_mcdi_bank wbc, blend, dei, mad, rgmv, blkmv, prjv, prjh;
};

static void histb_vpss_mcdi_reserve(struct histb_vpss_mcdi *mcdi,
				    struct histb_vpss_mcdi_bank *bank,
				    u32 pitch, u32 bytes, unsigned int slots)
{
	bank->offset = mcdi->size;
	bank->slot = ALIGN(bytes, 64);
	bank->pitch = pitch;
	mcdi->size += bank->slot * slots;
}

void histb_vpss_mcdi_free(struct histb_vpss_mcdi *mcdi)
{
	if (!mcdi)
		return;
	dma_free_coherent(mcdi->dev, mcdi->size, mcdi->cpu, mcdi->dma);
	put_device(mcdi->dev);
	kfree(mcdi);
}
EXPORT_SYMBOL_GPL(histb_vpss_mcdi_free);

static struct histb_vpss_mcdi *histb_vpss_mcdi_alloc(struct histb_vpss *vpss,
						    u32 width, u32 height)
{
	struct histb_vpss_mcdi *mcdi;
	u32 motion_width = width > 960 ? width / 2 : width;
	u32 cells = (motion_width + 33) / 64;
	u32 field_height = height / 2;
	u32 pitch;

	mcdi = kzalloc(sizeof(*mcdi), GFP_KERNEL);
	if (!mcdi)
		return ERR_PTR(-ENOMEM);
	mcdi->width = width;
	mcdi->height = height;
	/* CV200 4-field WBC and packed 10-bit blend WBC. */
	pitch = ALIGN(width, 64);
	histb_vpss_mcdi_reserve(mcdi, &mcdi->wbc, pitch, pitch * height * 3 / 2, 2);
	pitch = ALIGN(DIV_ROUND_UP(width * 10, 8), 64);
	histb_vpss_mcdi_reserve(mcdi, &mcdi->blend, pitch, pitch * height * 3 / 2, 1);
	pitch = histb_vpss_dei_st_stride(width);
	histb_vpss_mcdi_reserve(mcdi, &mcdi->dei, pitch, pitch * field_height, 3);
	pitch = ALIGN(DIV_ROUND_UP(width * 5, 8), 64);
	histb_vpss_mcdi_reserve(mcdi, &mcdi->mad, pitch, pitch * height, 3);

	/* MEDS halves only the motion statistics width. */
	pitch = ALIGN(cells * 16, 64);
	histb_vpss_mcdi_reserve(mcdi, &mcdi->rgmv, pitch, pitch * (field_height + 5) / 8, 3);
	pitch = ALIGN(DIV_ROUND_UP(motion_width, 8) * 4, 64);
	histb_vpss_mcdi_reserve(mcdi, &mcdi->blkmv, pitch, pitch * (field_height + 3) / 4, 4);
	pitch = cells * 64;
	histb_vpss_mcdi_reserve(mcdi, &mcdi->prjv, pitch, pitch * (field_height + 5) / 8, 3);
	pitch = cells * 256;
	histb_vpss_mcdi_reserve(mcdi, &mcdi->prjh, pitch, pitch * (field_height + 5) / 8, 3);
	mcdi->stt = mcdi->size;
	mcdi->size += HISTB_VPSS_STT_W_SIZE;

	mcdi->cpu = dma_alloc_coherent(vpss->dev, mcdi->size, &mcdi->dma, GFP_KERNEL);
	if (!mcdi->cpu) {
		kfree(mcdi);
		return ERR_PTR(-ENOMEM);
	}
	mcdi->dev = get_device(vpss->dev);
	if (!histb_vpss_dma_valid(vpss, mcdi->dma, mcdi->size)) {
		histb_vpss_mcdi_free(mcdi);
		return ERR_PTR(-ERANGE);
	}
	return mcdi;
}

static void histb_vpss_mcdi_write(struct histb_vpss *vpss,
				  const struct histb_vpss_mcdi *mcdi, u32 reg,
				  const struct histb_vpss_mcdi_bank *bank, unsigned int slot)
{
	histb_vpss_node_write(vpss, reg, lower_32_bits(mcdi->dma + bank->offset + slot * bank->slot));
}

static void histb_vpss_mcdi_motion(struct histb_vpss *vpss,
				   const struct histb_vpss_mcdi *mcdi)
{
	u32 h = mcdi->head, h3 = h % 3, next3 = (h + 1) % 3, write3 = (h + 2) % 3;
	u32 rg = mcdi->rgmv.pitch, blk = mcdi->blkmv.pitch;
	u32 prj = mcdi->prjh.pitch << 16 | mcdi->prjv.pitch;
	u32 pitch = mcdi->blend.pitch, chroma = pitch * mcdi->height;
	dma_addr_t blend = mcdi->dma + mcdi->blend.offset;
	dma_addr_t ree = blend + (h & 1) * pitch, cue = blend + ((h + 1) & 1) * pitch;

	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_RGMV_CUR_ADDR, &mcdi->rgmv, h3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_RGMV_NX1_ADDR, &mcdi->rgmv, next3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_RGMV_NX2_ADDR, &mcdi->rgmv, write3);
	histb_vpss_node_write(vpss, HISTB_VPSS_RGMV_STRIDE, rg << 16 | rg);
	histb_vpss_node_write(vpss, HISTB_VPSS_RGMVNX2_STRIDE, rg);

	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_BLKMV_REF_ADDR, &mcdi->blkmv, h & 3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_BLKMV_CUR_ADDR, &mcdi->blkmv, (h + 1) & 3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_BLKMV_NX1_ADDR, &mcdi->blkmv, (h + 2) & 3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_BLKMV_NX2_ADDR, &mcdi->blkmv, (h + 3) & 3);
	histb_vpss_node_write(vpss, HISTB_VPSS_BLKMV_STRIDE, blk << 16 | blk);
	histb_vpss_node_write(vpss, HISTB_VPSS_BLKMVNX1_STRIDE, blk);
	histb_vpss_node_write(vpss, HISTB_VPSS_BLKMVNX2_STRIDE, blk);

	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_PRJV_CUR_ADDR, &mcdi->prjv, h3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_PRJH_CUR_ADDR, &mcdi->prjh, h3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_PRJV_NX2_ADDR, &mcdi->prjv, write3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_PRJH_NX2_ADDR, &mcdi->prjh, write3);
	histb_vpss_node_write(vpss, HISTB_VPSS_PRJCUR_STRIDE, prj);
	histb_vpss_node_write(vpss, HISTB_VPSS_PRJNX2_STRIDE, prj);

	histb_vpss_node_write(vpss, HISTB_VPSS_REE_Y_ADDR, lower_32_bits(ree));
	histb_vpss_node_write(vpss, HISTB_VPSS_REE_C_ADDR, lower_32_bits(ree + chroma));
	histb_vpss_node_write(vpss, HISTB_VPSS_CUE_Y_ADDR, lower_32_bits(cue));
	histb_vpss_node_write(vpss, HISTB_VPSS_CUE_C_ADDR, lower_32_bits(cue + chroma));
	histb_vpss_node_write(vpss, HISTB_VPSS_REE_STRIDE, pitch << 16 | pitch);
	histb_vpss_node_write(vpss, HISTB_VPSS_CUE_STRIDE, pitch << 16 | pitch);
}

static dma_addr_t histb_vpss_mcdi_wbc(const struct histb_vpss_mcdi *mcdi, unsigned int i)
{
	i &= 3;
	return mcdi->dma + mcdi->wbc.offset + i / 2 * mcdi->wbc.slot + (i & 1) * mcdi->wbc.pitch;
}

static void histb_vpss_mcdi_node(struct histb_vpss *vpss, const struct histb_vpss_mcdi *mcdi,
				 const struct histb_vpss_dei_frame *dei,
				 const struct histb_vpss_field *field,
				 dma_addr_t output, bool prime)
{
	static const u32 ctrl_regs[] = {
		HISTB_VPSS_DEI_REF_CTRL, HISTB_VPSS_DEI_CUR_CTRL,
		HISTB_VPSS_DEI_NXT1_CTRL, HISTB_VPSS_DEI_NXT2_CTRL,
	};
	struct histb_vpss_frame frame = {
		.input_layout = HISTB_VPSS_INPUT_CV200_LINEAR,
		.input_dma = field->addr,
		.input_stride = dei->stride,
		.input_height_align = 1,
		.width = mcdi->width,
		.height = mcdi->height,
	};
	u32 h = mcdi->head, pitch = mcdi->wbc.pitch;
	u32 ctrl = HISTB_VPSS_CTRL_OUTPUT_EN | HISTB_VPSS_CTRL_DEI_EN |
		   HISTB_VPSS_CTRL_PROT_NONSECURE | HISTB_VPSS_CTRL_RFR_EN |
		   HISTB_VPSS_CTRL_BFIELD | HISTB_VPSS_CTRL_IGBM_EN |
		   HISTB_VPSS_CTRL_IFMD_EN | HISTB_VPSS_CTRL_MCDI_EN;
	u32 die, chroma = pitch * mcdi->height;
	dma_addr_t in = field->addr + (field->bottom ? dei->stride : 0);
	dma_addr_t write = histb_vpss_mcdi_wbc(mcdi, h + 3);

	if (mcdi->width > 960)
		ctrl |= HISTB_VPSS_CTRL_MEDS_EN;
	if (!dei->top_field_first)
		ctrl |= HISTB_VPSS_CTRL_BFIELD_FIRST;
	if (field->bottom)
		ctrl |= HISTB_VPSS_CTRL_BFIELD_MODE;

	/* The BSP startup blits NEXT2 before reading the four fields. Our
	 * CAPTURE buffers are already linear, so use the original address. */
	histb_vpss_build_node(vpss, &frame, output, dei->output_stride, true, NULL);
	histb_vpss_node_write(vpss, HISTB_VPSS_CTRL, ctrl);
	histb_vpss_node_write(vpss, HISTB_VPSS_REFSIZE,
			      (mcdi->height - 1) << 16 | (mcdi->width - 1));
	die = histb_vpss_node_read(vpss, HISTB_VPSS_DIECTRL);
	die &= ~(HISTB_VPSS_DIE_L_MODE | HISTB_VPSS_DIE_C_MODE |
		 HISTB_VPSS_DIE_OUT_SEL_L | HISTB_VPSS_DIE_OUT_SEL_C);
	histb_vpss_node_write(vpss, HISTB_VPSS_DIECTRL,
			      die | FIELD_PREP(HISTB_VPSS_DIE_L_MODE, 1) |
			      FIELD_PREP(HISTB_VPSS_DIE_C_MODE, 1));
	histb_vpss_node_write(vpss, HISTB_VPSS_DEI_ADDR,
			      lower_32_bits(vpss->node_dma + HISTB_VPSS_DEI_PARAM_BASE));

	for (unsigned int i = 0; i < ARRAY_SIZE(ctrl_regs); i++) {
		bool raw = i == 3 || (prime && !h);
		u32 reg = ctrl_regs[i], stride = raw ? dei->stride : pitch;
		unsigned int slot = h + i;

		/* Cold start: [new,new,new,new], [old,old,old,new],
		 * then [old,old,prev,new]; the normal ring takes over next. */
		if (prime && ((h == 1 && i < 3) || (h == 2 && i < 2)))
			slot = 3;
		histb_vpss_dei_field(vpss, reg, reg + 4, reg + 8, reg + 12,
				     raw ? in : histb_vpss_mcdi_wbc(mcdi, slot),
				     stride, stride * mcdi->height);
	}

	histb_vpss_node_write(vpss, HISTB_VPSS_RFR_Y_ADDR, lower_32_bits(write));
	histb_vpss_node_write(vpss, HISTB_VPSS_RFR_C_ADDR, lower_32_bits(write + chroma));
	histb_vpss_node_write(vpss, HISTB_VPSS_RFR_STRIDE, pitch << 16 | pitch);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_ST_RD_ADDR, &mcdi->dei, h % 3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_ST_WR_ADDR, &mcdi->dei, (h + 1) % 3);
	histb_vpss_node_write(vpss, HISTB_VPSS_ST_STRIDE, mcdi->dei.pitch);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_MAD_R_ADDR, &mcdi->mad, h % 3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_SNR_MAD_R_ADDR, &mcdi->mad, (h + 1) % 3);
	histb_vpss_mcdi_write(vpss, mcdi, HISTB_VPSS_MAD_W_ADDR, &mcdi->mad, (h + 2) % 3);
	histb_vpss_node_write(vpss, HISTB_VPSS_MAD_STRIDE, mcdi->mad.pitch);
	histb_vpss_node_write(vpss, HISTB_VPSS_STT_W_ADDR, lower_32_bits(mcdi->dma + mcdi->stt));

	histb_vpss_mcdi_motion(vpss, mcdi);
	histb_vpss_config_dei_port(vpss, mcdi->width, mcdi->height, mcdi->width, mcdi->height);
}

static bool histb_vpss_field_equal(const struct histb_vpss_field *a, const struct histb_vpss_field *b)
{
	return a->addr == b->addr && a->timestamp == b->timestamp && a->bottom == b->bottom;
}

int histb_vpss_mcdi_process(struct histb_vpss *vpss, struct histb_vpss_mcdi **state,
			    const struct histb_vpss_dei_frame *frame,
			    const struct histb_vpss_field fields[4], dma_addr_t output)
{
	struct histb_vpss_mcdi *mcdi = *state;
	u32 width = frame->width, height = frame->height * 2;
	bool prime;
	int ret;

	if (!vpss || vpss->backend->mv310 || vpss->backend->gk6323)
		return -EOPNOTSUPP;
	if (width < HISTB_VPSS_CV200_MIN_DIM || height < HISTB_VPSS_CV200_MIN_DIM ||
	    width > HISTB_VPSS_DEI_MAX_WIDTH || frame->height > HISTB_VPSS_DEI_MAX_HEIGHT / 2 ||
	    !IS_ALIGNED(width | height, 4) || !IS_ALIGNED(frame->stride | frame->output_stride, 64) ||
	    frame->stride < width || frame->output_stride < width ||
	    frame->stride > U16_MAX || frame->output_stride > U16_MAX ||
	    fields[2].bottom == fields[1].bottom || fields[3].bottom != fields[1].bottom)
		return -EINVAL;
	if (!output || !histb_vpss_dma_valid(vpss, output, (size_t)frame->output_stride * height * 3 / 2))
		return -ERANGE;
	for (unsigned int i = 0; i < 4; i++)
		if (!fields[i].addr || !histb_vpss_dma_valid(vpss, fields[i].addr,
							     (size_t)frame->stride * height * 3 / 2))
			return -ERANGE;

	if (!mcdi || mcdi->width != width || mcdi->height != height) {
		histb_vpss_mcdi_free(mcdi);
		*state = NULL;
		mcdi = histb_vpss_mcdi_alloc(vpss, width, height);
		if (IS_ERR(mcdi))
			return PTR_ERR(mcdi);
		*state = mcdi;
	}
	prime = !mcdi->valid || mcdi->tff != frame->top_field_first ||
		histb_vpss_field_equal(&fields[0], &fields[1]);
	for (unsigned int i = 0; !prime && i < ARRAY_SIZE(mcdi->history); i++)
		prime = !histb_vpss_field_equal(&mcdi->history[i], &fields[i]);
	if (prime) {
		memset(mcdi->cpu, 0, mcdi->size);
		mcdi->head = 0;
	}

	mutex_lock(&vpss->lock);
	if (vpss->quiescing) {
		ret = -EBUSY;
		goto unlock;
	}
	ret = pm_runtime_resume_and_get(vpss->dev);
	if (ret < 0)
		goto unlock;
	if (vpss->engine_faulted) {
		ret = -EIO;
		goto put;
	}

	/* VHD0 trails each field by two. Prime with CUR and NEXT1 so that
	 * ingesting NEXT2 writes CUR to the user's destination, including
	 * the first output. The two pre-roll outputs remain private. */
	for (unsigned int i = prime ? 1 : 3; i < 4; i++) {
		histb_vpss_mcdi_node(vpss, mcdi, frame, &fields[i], output, prime);
		ret = histb_vpss_submit(vpss);
		if (ret) {
			histb_vpss_reset(vpss);
			goto put;
		}
		/* The scratch rings contain two, three and four slots. */
		mcdi->head = (mcdi->head + 1) % 12;
	}
	memcpy(mcdi->history, fields + 1, sizeof(mcdi->history));
	mcdi->tff = frame->top_field_first;
put:
	pm_runtime_mark_last_busy(vpss->dev);
	pm_runtime_put_autosuspend(vpss->dev);
unlock:
	mcdi->valid = !ret;
	mutex_unlock(&vpss->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(histb_vpss_mcdi_process);


struct histb_vpss *histb_vpss_get(struct device *consumer)
{
	struct platform_device *pdev;
	struct device_node *node;
	struct histb_vpss *vpss;

	node = of_parse_phandle(consumer->of_node, "hisilicon,vpss", 0);
	if (!node)
		return ERR_PTR(-ENODEV);
	pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);

	vpss = platform_get_drvdata(pdev);
	if (!vpss) {
		put_device(&pdev->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}
	if (!device_link_add(consumer, &pdev->dev,
			     DL_FLAG_AUTOREMOVE_CONSUMER | DL_FLAG_PM_RUNTIME)) {
		put_device(&pdev->dev);
		return ERR_PTR(-ENOMEM);
	}

	return vpss;
}
EXPORT_SYMBOL_GPL(histb_vpss_get);

void histb_vpss_put(struct histb_vpss *vpss)
{
	if (vpss)
		put_device(vpss->dev);
}
EXPORT_SYMBOL_GPL(histb_vpss_put);

static int histb_vpss_runtime_resume(struct device *dev)
{
	struct histb_vpss *vpss = dev_get_drvdata(dev);
	int ret;

	ret = reset_control_assert(vpss->reset);
	if (ret)
		return ret;
	udelay(1);
	if (!vpss->backend->mv310 && !vpss->backend->gk6323) {
		ret = clk_set_rate(vpss->clock, HISTB_VPSS_CORE_RATE);
		if (ret)
			return ret;
		if (clk_get_rate(vpss->clock) != HISTB_VPSS_CORE_RATE) {
			dev_err(vpss->dev, "VPSS core clock did not reach %lu Hz\n",
				HISTB_VPSS_CORE_RATE);
			return -EIO;
		}
	}
	ret = clk_prepare_enable(vpss->clock);
	if (ret)
		return ret;
	vpss->clock_enabled = true;
	udelay(1);
	ret = reset_control_deassert(vpss->reset);
	if (ret) {
		clk_disable_unprepare(vpss->clock);
		vpss->clock_enabled = false;
		return ret;
	}
	udelay(1);
	vpss->engine_faulted = false;
	vpss->backend->init(vpss);
	enable_irq(vpss->irq);
	return 0;
}

static int histb_vpss_runtime_suspend(struct device *dev)
{
	struct histb_vpss *vpss = dev_get_drvdata(dev);
	int ret;

	if (!vpss->clock_enabled)
		return 0;

	disable_irq(vpss->irq);
	writel(0, vpss->regs + histb_vpss_int_mask_reg(vpss));
	writel(vpss->backend->int_all,
	       vpss->regs + HISTB_VPSS_INT_CLEAR);
	histb_vpss_program_smmu(vpss, false);
	ret = reset_control_assert(vpss->reset);
	if (ret) {
		enable_irq(vpss->irq);
		return ret;
	}
	clk_disable_unprepare(vpss->clock);
	vpss->clock_enabled = false;
	return 0;
}

static int __maybe_unused histb_vpss_suspend(struct device *dev)
{
	struct histb_vpss *vpss = dev_get_drvdata(dev);
	int ret;

	/* Do not hold lock while M2M waits: device_run itself takes it. */
	mutex_lock(&vpss->dev_mutex);
	v4l2_m2m_suspend(vpss->m2m_dev);
	/* Internal decoder calls are not M2M jobs. Join their DMA/completion
	 * owner, then reject further calls before runtime PM can reset VPSS.
	 */
	mutex_lock(&vpss->lock);
	vpss->quiescing = true;
	ret = pm_runtime_force_suspend(dev);
	mutex_unlock(&vpss->lock);
	mutex_unlock(&vpss->dev_mutex);
	return ret;
}

static int __maybe_unused histb_vpss_resume(struct device *dev)
{
	struct histb_vpss *vpss = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&vpss->lock);
	ret = pm_runtime_force_resume(dev);
	if (!ret)
		vpss->quiescing = false;
	mutex_unlock(&vpss->lock);
	/* resume may synchronously enter device_run, which needs lock. */
	if (!ret)
		v4l2_m2m_resume(vpss->m2m_dev);
	return ret;
}

static const struct dev_pm_ops histb_vpss_pm_ops = {
	SET_RUNTIME_PM_OPS(histb_vpss_runtime_suspend,
			   histb_vpss_runtime_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(histb_vpss_suspend, histb_vpss_resume)
};
struct histb_vpss_ctx {
	struct v4l2_fh fh;
	struct histb_vpss *vpss;
	struct v4l2_pix_format src_fmt;
	struct v4l2_pix_format dst_fmt;
	struct v4l2_rect crop;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *tnr;
	struct v4l2_ctrl *hflip;
	struct v4l2_ctrl *vflip;
	struct v4l2_ctrl *rotate;
	struct histb_vpss_transform transform;
	struct histb_vpss_nr nr;
	u32 src_sequence;
	u32 dst_sequence;
};

static inline struct histb_vpss_ctx *fh_to_vpss_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct histb_vpss_ctx, fh);
}

static bool histb_vpss_crop_valid(const struct v4l2_pix_format *pix,
				 const struct v4l2_rect *r)
{
	return r->left >= 0 && r->top >= 0 &&
	       IS_ALIGNED(r->left | r->width, 4) &&
	       IS_ALIGNED(r->top | r->height, 2) &&
	       r->width >= HISTB_VPSS_CV200_MIN_DIM && r->height >= HISTB_VPSS_CV200_MIN_DIM &&
	       r->width <= pix->width && r->height <= pix->height &&
	       r->left <= pix->width - r->width && r->top <= pix->height - r->height;
}

static int histb_vpss_m2m_queue_setup(struct vb2_queue *vq,
				      unsigned int *nbuffers, unsigned int *nplanes,
				      unsigned int sizes[], struct device *alloc_devs[])
{
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format *pix = V4L2_TYPE_IS_OUTPUT(vq->type) ?
				      &ctx->src_fmt : &ctx->dst_fmt;

	if (*nplanes)
		return *nplanes != 1 || sizes[0] < pix->sizeimage ? -EINVAL : 0;

	*nplanes = 1;
	sizes[0] = pix->sizeimage;
	return 0;
}

static int histb_vpss_m2m_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_queue *vq = vb->vb2_queue;
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format *pix = vq->is_output ? &ctx->src_fmt : &ctx->dst_fmt;
	dma_addr_t dma;

	if (vb2_plane_size(vb, 0) < pix->sizeimage)
		return -EINVAL;
	if (ctx->vpss->backend->mv310)
		return 0;

	if (vq->is_output) {
		struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

		if (vb2_get_plane_payload(vb, 0) < pix->sizeimage ||
		    (vbuf->field != V4L2_FIELD_ANY && vbuf->field != V4L2_FIELD_NONE))
			return -EINVAL;
		vbuf->field = V4L2_FIELD_NONE;
	}
	dma = vb2_dma_contig_plane_dma_addr(vb, 0);
	if (!IS_ALIGNED(dma, HISTB_VPSS_CV200_DMA_ALIGN) ||
	    !histb_vpss_dma_valid(ctx->vpss, dma, pix->sizeimage))
		return -ERANGE;

	return 0;
}

static void histb_vpss_m2m_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static const struct v4l2_ctrl_config histb_vpss_tnr_ctrl = {
	.id = V4L2_CID_HISTB_VPSS_TNR,
	.name = "Temporal Noise Reduction",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.max = 1,
	.step = 1,
};

static struct vb2_queue *histb_vpss_other_queue(struct histb_vpss_ctx *ctx,
					       struct vb2_queue *vq)
{
	return vq->is_output ? v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx) :
			       v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx);
}

static void histb_vpss_grab_controls(struct histb_vpss_ctx *ctx, bool grab)
{
	v4l2_ctrl_grab(ctx->tnr, grab);
	v4l2_ctrl_grab(ctx->hflip, grab);
	v4l2_ctrl_grab(ctx->vflip, grab);
	v4l2_ctrl_grab(ctx->rotate, grab);
}

static int histb_vpss_m2m_prepare_streaming(struct vb2_queue *vq)
{
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_queue *other = histb_vpss_other_queue(ctx, vq);
	const struct v4l2_pix_format *src = &ctx->src_fmt;
	const struct v4l2_pix_format *dst = &ctx->dst_fmt;
	bool gk6323 = ctx->vpss->backend->gk6323;
	bool tnr;
	u32 rotate, flips;
	enum histb_vpss_format fmt_in, fmt_out;

	if (ctx->vpss->backend->mv310)
		return 0;
	if (!vb2_is_streaming(other)) {
		if (!gk6323)
			histb_vpss_grab_controls(ctx, true);
		return 0;
	}
	if (gk6323) {
		if ((src->pixelformat != V4L2_PIX_FMT_NV12 &&
		     src->pixelformat != V4L2_PIX_FMT_NV21) ||
		    (dst->pixelformat != V4L2_PIX_FMT_NV12 &&
		     dst->pixelformat != V4L2_PIX_FMT_NV21))
			return -EOPNOTSUPP;
		if (!histb_vpss_cv200_scale_valid(ctx->crop.width ?: src->width,
						  ctx->crop.height ?: src->height,
						  dst->width, dst->height))
			return -EINVAL;
		ctx->transform = (struct histb_vpss_transform) {
			.crop = ctx->crop,
		};
		return 0;
	}

	rotate = v4l2_ctrl_g_ctrl(ctx->rotate);
	flips = (v4l2_ctrl_g_ctrl(ctx->hflip) ? HISTB_VPSS_OUTPUT_MIRROR : 0) |
		(v4l2_ctrl_g_ctrl(ctx->vflip) ? HISTB_VPSS_OUTPUT_FLIP : 0);
	tnr = v4l2_ctrl_g_ctrl(ctx->tnr);
	fmt_in = histb_vpss_format(src->pixelformat);
	fmt_out = histb_vpss_format(dst->pixelformat);
	if ((fmt_in || fmt_out) && (tnr || rotate == 90 || rotate == 270 ||
				   histb_vpss_cv200_uhd_input(src->width, src->height)))
		return -EINVAL;
	if (rotate == 180) {
		flips ^= HISTB_VPSS_OUTPUT_MIRROR | HISTB_VPSS_OUTPUT_FLIP;
		rotate = 0;
	}
	if (rotate) {
		if (flips || tnr || ctx->crop.width || src->pixelformat != dst->pixelformat ||
		    histb_vpss_cv200_uhd_input(src->width, src->height) ||
		    !histb_vpss_rotation_valid(src->width, src->height, dst->width, dst->height))
			return -EINVAL;
		ctx->transform = (struct histb_vpss_transform) { .rotation = rotate };
		return 0;
	}

	/* Check the pair when the second queue starts. Neither can then change. */
	if (!histb_vpss_cv200_scale_valid(ctx->crop.width ?: src->width,
					ctx->crop.height ?: src->height, dst->width, dst->height))
		return -EINVAL;
	ctx->transform = (struct histb_vpss_transform) {
		.flips = flips,
		.input_format = fmt_in,
		.output_format = fmt_out,
		.crop = ctx->crop,
	};
	if (tnr) {
		if (histb_vpss_cv200_uhd_input(src->width, src->height))
			return -EINVAL;
		return histb_vpss_nr_alloc(ctx->vpss, &ctx->nr, src->width, src->height);
	}

	return 0;
}

static void histb_vpss_m2m_unprepare_streaming(struct vb2_queue *vq)
{
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vq);

	if (ctx->vpss->backend->mv310 || ctx->vpss->backend->gk6323)
		return;
	/* vb2 and M2M have already drained any in-flight job for this handle. */
	histb_vpss_nr_free(ctx->vpss, &ctx->nr);
	if (!vb2_is_streaming(histb_vpss_other_queue(ctx, vq)))
		histb_vpss_grab_controls(ctx, false);
}

static int histb_vpss_m2m_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vq);

	if (vq->is_output)
		ctx->src_sequence = 0;
	else
		ctx->dst_sequence = 0;

	return 0;
}

static void histb_vpss_m2m_stop_streaming(struct vb2_queue *vq)
{
	struct histb_vpss_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(vq->type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);

		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops histb_vpss_m2m_qops = {
	.queue_setup = histb_vpss_m2m_queue_setup,
	.buf_prepare = histb_vpss_m2m_buf_prepare,
	.buf_queue = histb_vpss_m2m_buf_queue,
	.prepare_streaming = histb_vpss_m2m_prepare_streaming,
	.unprepare_streaming = histb_vpss_m2m_unprepare_streaming,
	.start_streaming = histb_vpss_m2m_start_streaming,
	.stop_streaming = histb_vpss_m2m_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static void histb_vpss_m2m_device_run(void *priv)
{
	struct histb_vpss_ctx *ctx = priv;
	struct histb_vpss *vpss = ctx->vpss;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	struct histb_vpss_frame frame = { 0 };
	int ret;

	src_buf = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
	dst_buf = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);

	frame.input_dma = vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 0);
	frame.input_size = vb2_plane_size(&src_buf->vb2_buf, 0);
	frame.output_dma = vb2_dma_contig_plane_dma_addr(&dst_buf->vb2_buf, 0);
	frame.output_size = vb2_plane_size(&dst_buf->vb2_buf, 0);
	frame.input_width = ctx->src_fmt.width;
	frame.input_height = ctx->src_fmt.height;
	frame.width = ctx->dst_fmt.width;
	frame.height = ctx->dst_fmt.height;
	frame.input_stride = ctx->src_fmt.bytesperline;
	frame.output_stride = ctx->dst_fmt.bytesperline;
	frame.input_height_align = 1;
	frame.input_nv21 = histb_vpss_vu(ctx->src_fmt.pixelformat);
	if (vpss->backend->mv310) {
		frame.input_layout = HISTB_VPSS_INPUT_MV310_LINEAR;
		frame.input_c_offset = frame.input_stride * frame.input_height;
		frame.input_c_stride = frame.input_stride;
	} else if (vpss->backend->gk6323) {
		frame.input_layout = HISTB_VPSS_INPUT_GK6323_LINEAR;
		frame.input_c_offset = frame.input_stride * frame.input_height;
		frame.input_c_stride = frame.input_stride;
		frame.output_nv21 = histb_vpss_vu(ctx->dst_fmt.pixelformat);
	} else {
		frame.input_layout = HISTB_VPSS_INPUT_CV200_LINEAR;
		frame.output_nv21 = histb_vpss_vu(ctx->dst_fmt.pixelformat);
	}

	ret = histb_vpss_process(vpss, &frame, ctx->nr.cpu ? &ctx->nr : NULL,
				 &ctx->transform);

	if (vpss->backend->mv310) {
		dst_buf->vb2_buf.timestamp = src_buf->vb2_buf.timestamp;
	} else {
		v4l2_m2m_buf_copy_metadata(src_buf, dst_buf, false);
		src_buf->sequence = ctx->src_sequence++;
		dst_buf->sequence = ctx->dst_sequence++;
		dst_buf->field = V4L2_FIELD_NONE;
		vb2_set_plane_payload(&dst_buf->vb2_buf, 0,
				      ret ? 0 : ctx->dst_fmt.sizeimage);
	}
	v4l2_m2m_buf_done_and_job_finish(vpss->m2m_dev, ctx->fh.m2m_ctx,
					ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
}

static const struct v4l2_m2m_ops histb_vpss_m2m_ops = {
	.device_run = histb_vpss_m2m_device_run,
};

static int histb_vpss_m2m_querycap(struct file *file, void *priv,
				   struct v4l2_capability *cap)
{
	struct histb_vpss *vpss = video_drvdata(file);
	const char *card = "HiSilicon Hi3798CV200 VPSS";

	if (of_device_is_compatible(vpss->dev->of_node, "goke,gk6323v100c-vpss"))
		card = "Goke GK6323V100C VPSS";
	else if (of_device_is_compatible(vpss->dev->of_node, "hisilicon,hi3798mv310-vpss"))
		card = "HiSilicon Hi3798MV310 VPSS";

	strscpy(cap->driver, "histb-vpss", sizeof(cap->driver));
	strscpy(cap->card, card, sizeof(cap->card));
	return 0;
}

static const u32 histb_vpss_formats[] = {
	V4L2_PIX_FMT_NV12, V4L2_PIX_FMT_NV21, V4L2_PIX_FMT_NV16, V4L2_PIX_FMT_NV61,
	V4L2_PIX_FMT_YUYV, V4L2_PIX_FMT_YVYU, V4L2_PIX_FMT_UYVY,
};

static unsigned int histb_vpss_num_formats(const struct histb_vpss_ctx *ctx, bool output)
{
	if (ctx->vpss->backend->gk6323)
		return 2;
	if (ctx->vpss->backend->mv310)
		return output ? 2 : 1;
	return output ? ARRAY_SIZE(histb_vpss_formats) : 4;
}

static int histb_vpss_m2m_enum_fmt(struct file *file, void *priv,
				   struct v4l2_fmtdesc *f)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file_to_v4l2_fh(file));

	if (f->index >= histb_vpss_num_formats(ctx, V4L2_TYPE_IS_OUTPUT(f->type)))
		return -EINVAL;
	f->pixelformat = histb_vpss_formats[f->index];
	return 0;
}

static void histb_vpss_m2m_capture_colorimetry(const struct histb_vpss_ctx *ctx,
					      struct v4l2_pix_format *pix)
{
	/* The standalone CV200 path resizes/reorders samples, not colors. */
	pix->colorspace = ctx->src_fmt.colorspace;
	pix->xfer_func = ctx->src_fmt.xfer_func;
	pix->ycbcr_enc = ctx->src_fmt.ycbcr_enc;
	pix->quantization = ctx->src_fmt.quantization;
}

static int histb_vpss_m2m_g_fmt(struct file *file, void *priv,
				struct v4l2_format *f)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file_to_v4l2_fh(file));

	f->fmt.pix = V4L2_TYPE_IS_OUTPUT(f->type) ? ctx->src_fmt : ctx->dst_fmt;
	if (!ctx->vpss->backend->mv310 && !V4L2_TYPE_IS_OUTPUT(f->type))
		histb_vpss_m2m_capture_colorimetry(ctx, &f->fmt.pix);
	return 0;
}

static int histb_vpss_m2m_try_fmt(struct file *file, void *priv,
				  struct v4l2_format *f)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file_to_v4l2_fh(file));
	struct v4l2_pix_format *pix = &f->fmt.pix;
	bool output = V4L2_TYPE_IS_OUTPUT(f->type);
    bool mv310 = ctx->vpss->backend->mv310;
    bool gk6323 = ctx->vpss->backend->gk6323;
	unsigned int i, rows;

	for (i = 0; i < histb_vpss_num_formats(ctx, output); i++)
		if (pix->pixelformat == histb_vpss_formats[i])
			break;
	if (i == histb_vpss_num_formats(ctx, output))
		pix->pixelformat = V4L2_PIX_FMT_NV12;
	pix->field = V4L2_FIELD_NONE;
    if (gk6323) {
        pix->width = ALIGN(clamp_t(u32, pix->width,
                                   HISTB_VPSS_CV200_MIN_DIM, 1920), 4);
        pix->height = ALIGN(clamp_t(u32, pix->height,
                                    HISTB_VPSS_CV200_MIN_DIM, 1088), 2);
        pix->bytesperline = ALIGN(pix->width, 64);
        rows = pix->height + pix->height / 2;
    } else if (mv310) {
        pix->width = clamp_t(u32, ALIGN(pix->width, 16), 32, 1920);
        pix->height = clamp_t(u32, ALIGN(pix->height, 16), 16, 1088);
        pix->bytesperline = ALIGN(pix->width, 64);
        rows = pix->height + pix->height / 2;
	} else {
		int angle = v4l2_ctrl_g_ctrl(ctx->rotate);
		bool rotate = angle == 90 || angle == 270;
		enum histb_vpss_format format = histb_vpss_format(pix->pixelformat);
		bool uhd = !format && !rotate && output &&
			   histb_vpss_cv200_uhd_input(pix->width, pix->height);
		u32 min_pitch;
		u32 align = uhd ? HISTB_VPSS_CV200_UHD_PITCH_ALIGN :
			    output ? HISTB_VPSS_CV200_IN_PITCH_ALIGN :
				     HISTB_VPSS_CV200_OUT_PITCH_ALIGN;

		if (!uhd) {
			u32 max_w = HISTB_VPSS_CV200_MAX_WIDTH;
			u32 max_h = HISTB_VPSS_CV200_MAX_HEIGHT;

			if (rotate && !output)
				swap(max_w, max_h);
			pix->width = ALIGN(clamp_t(u32, pix->width, HISTB_VPSS_CV200_MIN_DIM, max_w),
					   rotate ? HISTB_VPSS_CV200_ROTATE_ALIGN : 4);
			pix->height = ALIGN(clamp_t(u32, pix->height, HISTB_VPSS_CV200_MIN_DIM, max_h),
					    rotate ? HISTB_VPSS_CV200_ROTATE_ALIGN :
					    format == HISTB_VPSS_SP422 ? 4 : 2);
		}
		min_pitch = pix->width * (format > HISTB_VPSS_SP422 ? 2 : 1);
		pix->bytesperline = ALIGN(clamp_t(u32, pix->bytesperline, min_pitch,
						 round_down(U16_MAX, align)), align);
		rows = pix->height;
		if (format == HISTB_VPSS_SP420)
			rows += pix->height / 2;
		else if (format == HISTB_VPSS_SP422)
			rows += pix->height;
		if (!output)
			histb_vpss_m2m_capture_colorimetry(ctx, pix);
	}
	pix->sizeimage = pix->bytesperline * rows;
	return 0;
}

static int histb_vpss_m2m_s_fmt(struct file *file, void *priv,
				struct v4l2_format *f)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file_to_v4l2_fh(file));
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	int ret;

	if (vb2_is_busy(vq))
		return -EBUSY;

	ret = histb_vpss_m2m_try_fmt(file, priv, f);
	if (ret)
		return ret;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ctx->src_fmt = f->fmt.pix;
		ctx->crop = (struct v4l2_rect) { };
	} else {
		ctx->dst_fmt = f->fmt.pix;
	}

	return 0;
}

static int histb_vpss_m2m_g_selection(struct file *file, void *priv,
				     struct v4l2_selection *sel)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file_to_v4l2_fh(file));

	if (ctx->vpss->backend->mv310 || sel->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		if (ctx->crop.width) {
			sel->r = ctx->crop;
			return 0;
		}
		fallthrough;
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r = (struct v4l2_rect) { .width = ctx->src_fmt.width,
					     .height = ctx->src_fmt.height };
		return 0;
	default:
		return -EINVAL;
	}
}

static int histb_vpss_m2m_s_selection(struct file *file, void *priv,
				     struct v4l2_selection *sel)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file_to_v4l2_fh(file));
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (ctx->vpss->backend->mv310 || sel->type != V4L2_BUF_TYPE_VIDEO_OUTPUT ||
	    sel->target != V4L2_SEL_TGT_CROP || !histb_vpss_crop_valid(&ctx->src_fmt, &sel->r))
		return -EINVAL;
	if (vb2_is_streaming(v4l2_m2m_get_src_vq(m2m)) ||
	    vb2_is_streaming(v4l2_m2m_get_dst_vq(m2m)))
		return -EBUSY;

	ctx->crop = sel->r.width == ctx->src_fmt.width && sel->r.height == ctx->src_fmt.height ?
		    (struct v4l2_rect) { } : sel->r;
	return 0;
}

static const struct v4l2_ioctl_ops histb_vpss_m2m_ioctl_ops = {
	.vidioc_querycap = histb_vpss_m2m_querycap,
	.vidioc_enum_fmt_vid_cap = histb_vpss_m2m_enum_fmt,
	.vidioc_enum_fmt_vid_out = histb_vpss_m2m_enum_fmt,
	.vidioc_g_fmt_vid_cap = histb_vpss_m2m_g_fmt,
	.vidioc_g_fmt_vid_out = histb_vpss_m2m_g_fmt,
	.vidioc_try_fmt_vid_cap = histb_vpss_m2m_try_fmt,
	.vidioc_try_fmt_vid_out = histb_vpss_m2m_try_fmt,
	.vidioc_s_fmt_vid_cap = histb_vpss_m2m_s_fmt,
	.vidioc_s_fmt_vid_out = histb_vpss_m2m_s_fmt,
	.vidioc_g_selection = histb_vpss_m2m_g_selection,
	.vidioc_s_selection = histb_vpss_m2m_s_selection,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

static int histb_vpss_m2m_queue_init(void *priv, struct vb2_queue *src_vq,
				     struct vb2_queue *dst_vq)
{
	struct histb_vpss_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &histb_vpss_m2m_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->vpss->dev_mutex;
	src_vq->dev = ctx->vpss->dev;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &histb_vpss_m2m_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->vpss->dev_mutex;
	dst_vq->dev = ctx->vpss->dev;

	return vb2_queue_init(dst_vq);
}

static int histb_vpss_m2m_open(struct file *file)
{
	struct histb_vpss *vpss = video_drvdata(file);
	struct histb_vpss_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	file->private_data = &ctx->fh;
	ctx->vpss = vpss;

	ctx->src_fmt.pixelformat = V4L2_PIX_FMT_NV12;
	if (!vpss->backend->mv310)
		ctx->src_fmt.field = V4L2_FIELD_NONE;
	ctx->src_fmt.width = 1280;
	ctx->src_fmt.height = 720;
	ctx->src_fmt.bytesperline = 1280;
	ctx->src_fmt.sizeimage = 1280 * 720 * 3 / 2;
	ctx->dst_fmt = ctx->src_fmt;
    if (!vpss->backend->mv310 && !vpss->backend->gk6323) {
		v4l2_ctrl_handler_init(&ctx->ctrls, 4);
		ctx->tnr = v4l2_ctrl_new_custom(&ctx->ctrls, &histb_vpss_tnr_ctrl, NULL);
		ctx->hflip = v4l2_ctrl_new_std(&ctx->ctrls, NULL, V4L2_CID_HFLIP, 0, 1, 1, 0);
		ctx->vflip = v4l2_ctrl_new_std(&ctx->ctrls, NULL, V4L2_CID_VFLIP, 0, 1, 1, 0);
		ctx->rotate = v4l2_ctrl_new_std(&ctx->ctrls, NULL, V4L2_CID_ROTATE, 0, 270, 90, 0);
		ret = ctx->ctrls.error;
		if (ret)
			goto free_fh;
		ctx->fh.ctrl_handler = &ctx->ctrls;
	}

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(vpss->m2m_dev, ctx,
					    histb_vpss_m2m_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto free_fh;
	}

	v4l2_fh_add(&ctx->fh, file);
	return 0;

free_fh:
	v4l2_ctrl_handler_free(&ctx->ctrls);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int histb_vpss_m2m_release(struct file *file)
{
	struct histb_vpss_ctx *ctx = fh_to_vpss_ctx(file->private_data);

	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);

	return 0;
}

static const struct v4l2_file_operations histb_vpss_m2m_fops = {
	.owner = THIS_MODULE,
	.open = histb_vpss_m2m_open,
	.release = histb_vpss_m2m_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};


static int histb_vpss_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct histb_vpss *vpss;
	int ret;

	vpss = devm_kzalloc(dev, sizeof(*vpss), GFP_KERNEL);
	if (!vpss)
		return -ENOMEM;
	vpss->dev = dev;
	vpss->mv310 = of_device_is_compatible(dev->of_node,
					    "hisilicon,hi3798mv310-vpss");
	if (of_device_is_compatible(dev->of_node, "goke,gk6323v100c-vpss"))
		vpss->backend = &histb_vpss_gk6323_backend;
	else
		vpss->backend = vpss->mv310 ? &histb_vpss_mv310_backend :
					&histb_vpss_cv200_backend;
	vpss->regs = devm_platform_ioremap_resource(pdev, 0);
	{
		struct resource *res = platform_get_resource(pdev,
							     IORESOURCE_MEM, 0);

		vpss->regs_phys = res ? res->start : 0;
		if (vpss->backend->mv310 && (!res || resource_size(res) < SZ_64K))
			return dev_err_probe(dev, -EINVAL,
					     "MV310 requires a 64 KiB aperture\n");
		if (vpss->backend->gk6323 &&
		    (!res || resource_size(res) < 0xf540))
			return dev_err_probe(dev, -EINVAL,
					     "GK6323 requires the factory VPSS aperture\n");
	}
	if (IS_ERR(vpss->regs))
		return PTR_ERR(vpss->regs);
	vpss->clock = devm_clk_get(dev, "core");
	if (IS_ERR(vpss->clock))
		return dev_err_probe(dev, PTR_ERR(vpss->clock),
				     "failed to get core clock\n");
	vpss->reset = devm_reset_control_get_exclusive(dev, "core");
	if (IS_ERR(vpss->reset))
		return dev_err_probe(dev, PTR_ERR(vpss->reset),
				     "failed to get reset\n");
	vpss->irq = platform_get_irq(pdev, 0);
	if (vpss->irq < 0)
		return vpss->irq;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(vpss->backend->dma_bits));
	if (ret)
		return dev_err_probe(dev, ret, "failed to set DMA mask\n");
	if (vpss->backend->mv310) {
		if (!dmam_alloc_coherent(dev, HISTB_VPSS_STT_W_SIZE,
					 &vpss->stt_dma, GFP_KERNEL))
			return -ENOMEM;
	} else {
		ret = histb_media_smmu_prepare_identity(&vpss->smmu, dev);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to prepare media SMMU\n");
		ret = devm_add_action_or_reset(dev,
					histb_media_smmu_release_identity,
					&vpss->smmu);
		if (ret)
			return ret;
	}

	vpss->node = dma_alloc_coherent(dev, HISTB_VPSS_TOTAL_NODE_SIZE,
					&vpss->node_dma, GFP_KERNEL);
	if (!vpss->node)
		return -ENOMEM;
	if (!histb_vpss_dma_valid(vpss, vpss->node_dma,
				  HISTB_VPSS_TOTAL_NODE_SIZE)) {
		ret = -ERANGE;
		goto free_node;
	}
	vpss->zme_coef = (void *)vpss->node + HISTB_VPSS_NODE_SIZE;
	vpss->zme_coef_dma = vpss->node_dma + HISTB_VPSS_NODE_SIZE;
	vpss->backend->load_coefficients(vpss);
	mutex_init(&vpss->lock);
	init_completion(&vpss->completion);
	platform_set_drvdata(pdev, vpss);
	mutex_init(&vpss->dev_mutex);
	ret = v4l2_device_register(dev, &vpss->v4l2_dev);
	if (ret)
		goto free_node;
	vpss->m2m_dev = v4l2_m2m_init(&histb_vpss_m2m_ops);
	if (IS_ERR(vpss->m2m_dev)) {
		ret = PTR_ERR(vpss->m2m_dev);
		vpss->m2m_dev = NULL;
		goto unregister_v4l2;
	}
	strscpy(vpss->vfd.name, "histb-vpss", sizeof(vpss->vfd.name));
	vpss->vfd.fops = &histb_vpss_m2m_fops;
	vpss->vfd.ioctl_ops = &histb_vpss_m2m_ioctl_ops;
	vpss->vfd.minor = -1;
	vpss->vfd.release = video_device_release_empty;
	vpss->vfd.lock = &vpss->dev_mutex;
	vpss->vfd.v4l2_dev = &vpss->v4l2_dev;
	vpss->vfd.vfl_dir = VFL_DIR_M2M;
	vpss->vfd.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	video_set_drvdata(&vpss->vfd, vpss);
	ret = devm_request_irq(dev, vpss->irq, histb_vpss_irq,
			       IRQF_NO_AUTOEN, dev_name(dev), vpss);
	if (ret) {
		ret = dev_err_probe(dev, ret, "failed to request IRQ\n");
		goto release_m2m;
	}
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_enable(dev);
	ret = video_register_device(&vpss->vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		pm_runtime_disable(dev);
		ret = dev_err_probe(dev, ret, "failed to register video device\n");
		goto release_m2m;
	}
	dev_info(dev, "registered /dev/video%d for video post-processing\\n",
		 vpss->vfd.num);
	dev_info(dev, "registered native tile post-processor\\n");
	return 0;

release_m2m:
	v4l2_m2m_release(vpss->m2m_dev);
unregister_v4l2:
	v4l2_device_unregister(&vpss->v4l2_dev);
free_node:
	dma_free_coherent(dev, HISTB_VPSS_TOTAL_NODE_SIZE,
			  vpss->node, vpss->node_dma);
	return ret;
}

static void histb_vpss_remove(struct platform_device *pdev)
{
	struct histb_vpss *vpss = platform_get_drvdata(pdev);

	pm_runtime_disable(vpss->dev);
	if (vpss->vfd.v4l2_dev) {
		video_unregister_device(&vpss->vfd);
		v4l2_m2m_release(vpss->m2m_dev);
		v4l2_device_unregister(&vpss->v4l2_dev);
	}
	if (!pm_runtime_status_suspended(vpss->dev))
		histb_vpss_runtime_suspend(vpss->dev);
	if (vpss->staging_cpu)
		dma_free_noncoherent(vpss->dev, vpss->staging_size,
				     vpss->staging_cpu, vpss->staging_dma,
				     DMA_FROM_DEVICE);
	if (vpss->dei_st_cpu)
		dma_free_coherent(vpss->dev, vpss->dei_st_size,
				  vpss->dei_st_cpu, vpss->dei_st_dma);
	dma_free_coherent(vpss->dev, HISTB_VPSS_TOTAL_NODE_SIZE,
			  vpss->node, vpss->node_dma);
}

static const struct of_device_id histb_vpss_of_match[] = {
	{ .compatible = "hisilicon,hi3798cv200-vpss" },
	{ .compatible = "hisilicon,hi3798mv310-vpss" },
	{ .compatible = "goke,gk6323v100c-vpss" },
	{ }
};
MODULE_DEVICE_TABLE(of, histb_vpss_of_match);

static struct platform_driver histb_vpss_driver = {
	.probe = histb_vpss_probe,
	.remove = histb_vpss_remove,
	.driver = {
		.name = "histb-vpss",
		.of_match_table = histb_vpss_of_match,
		.pm = &histb_vpss_pm_ops,
	},
};
module_platform_driver(histb_vpss_driver);

MODULE_DESCRIPTION("HiSilicon Hi3798CV200 video post-processing engine");
MODULE_LICENSE("GPL");
