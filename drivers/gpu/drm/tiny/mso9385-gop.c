// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar / MediaTek MSO9385 (C2P) Multi-Plane GOP + HDMI 2.0b DRM/KMS driver
 *
 * Exposes all four hardware GOP engines (GOP0 Primary, GOP1/GOP2 OSD Overlays,
 * GOP3 Hardware Cursor) through Scaler SC0/VOP and the integrated HDMI 2.0b
 * transmitter with DDC I2C (EDID + SCDC), HPD detection, dynamic resolution
 * modesetting (480p through 4K60 4:4:4 and 4K60 4:2:0), RGB/YCbCr 4:4:4/4:2:2/
 * 4:2:0 color format & CSC switching, AVI/VSIF InfoFrames, and CEC notifier.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/gpio/consumer.h>
#include <linux/hdmi.h>
#include <linux/hrtimer.h>
#include <linux/i2c.h>
#include <linux/i2c-algo-bit.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>

#include <soc/mstar/miu.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/display/drm_hdmi_audio_helper.h>
#include <drm/display/drm_hdmi_cec_helper.h>
#include <drm/display/drm_hdmi_helper.h>
#include <drm/display/drm_hdmi_state_helper.h>
#include <drm/display/drm_scdc_helper.h>

#if IS_ENABLED(CONFIG_SND_SOC)
#include <linux/dma-direct.h>
#include <linux/firmware.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <sound/hdmi-codec.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#endif
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_color_mgmt.h>
#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_crtc_helper.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_device.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_encoder.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_modes.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_module.h>
#include <drm/drm_plane.h>
#include <drm/drm_plane_helper.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>

/* Number of hardware GOP planes (GOP0..GOP3) */
#define MSO9385_NUM_GOPS	4

/* Byte offsets inside the GOP RIU window (0x1f240400, size 0x1e00) */
#define GOP_BANK_STRIDE		0x0600
#define GOP_SUB0_OFF(id)	((id) * GOP_BANK_STRIDE + 0x0000)
#define GOP_SUB1_OFF(id)	((id) * GOP_BANK_STRIDE + 0x0200)
#define GOP_SUB2_OFF(id)	((id) * GOP_BANK_STRIDE + 0x0400)
#define GOP_MIXER_OFF		0x1a00	/* 0x1f241e00 (GOP4G / MIXER) */
#define GOP_ACK_E_OFF		0x1c00	/* 0x1f242000 */

/* Sub-bank byte offsets inside the Scaler RIU window (0x1f260000, size 0xe000) */
#define SC_BK00_OFF		0x0000
#define SC_BK01_OFF		0x0200
#define SC_BK02_OFF		0x0400
#define SC_BK0F_OFF		0x1e00
#define SC_BK10_OFF		0x2000
#define SC_BK12_OFF		0x2400
#define SC_BK20_OFF		0x4000
#define SC_BK23_OFF		0x4600
#define SC_BK2F_OFF		0x5e00
#define SC_BK50_OFF		0xa000
#define SC_BK6A_OFF		0xd400
#define SC_BK6B_OFF		0xd600

/* Sub-bank byte offsets inside HDMITX window (0x1f2e5400, size 0xe00) */
#define HDMITX_MISC_OFF		0x0000	/* 0x172a (0x1f2e5400) */
#define HDMITX_VID_OFF		0x0200	/* 0x172b (0x1f2e5600) */
#define HDMITX_PKT_OFF		0x0400	/* 0x172c (0x1f2e5800) */
#define HDMITX_AUD_OFF		0x0600	/* 0x172d (0x1f2e5a00) */
#define HDMITX_HDCP_OFF		0x0800	/* 0x172e (0x1f2e5c00) */
#define HDMITX_ATOP_OFF		0x0c00	/* 0x1730 (0x1f2e6000) */

/* CHIPTOP (0x101e, 0x1f203c00) */
#define CHIPTOP_HDMI_DDC_MUX	0x0b
#define  CHIPTOP_HDMI_DDC_EN	BIT(12)

/* CLKGEN0 (0x100b, 0x1f201600) */
#define CLKGEN0_REG_0A		0x0a
#define CLKGEN0_GOP01_CLK	0x40
#define CLKGEN0_GOP23_CLK	0x42
#define CLKGEN0_GOP_SRAM_CLK	0x43
#define CLKGEN0_MVOP_DC0	0x4c
#define  CLKGEN0_DC0_GATE	BIT(0)
#define  CLKGEN0_DC0_SYNTH	0x0004
#define CLKGEN0_MVOP_SRAM	0x4f
#define CLKGEN0_FICLK		0x51
#define  CLKGEN0_FICLK_F2_MASK	GENMASK(11, 10)
#define CLKGEN0_ODCLK		0x53
#define CLKGEN0_ODCLK_420	0x54
#define CLKGEN0_SYNTH_55	0x55
#define  CLKGEN0_IDCLK2_GATE	BIT(8)
#define  CLKGEN0_IDCLK2_MASK	GENMASK(13, 8)
#define  CLKGEN0_IDCLK2_MVOP	(3 << 10)
#define CLKGEN0_TX_CLK_58	0x58
#define CLKGEN0_TX_CLK_5A	0x5a
#define CLKGEN0_TX_CLK_5B	0x5b
#define CLKGEN0_TX_CLK_5D	0x5d
#define CLKGEN0_TX_CLK_5E	0x5e
#define CLKGEN0_MVOP_SYNTH_CTL	0x70
#define  CLKGEN0_MVOP_SYNTH_UPD	BIT(0)
#define CLKGEN0_MVOP_SYNTH_LO	0x72
#define CLKGEN0_MVOP_SYNTH_HI	0x73
#define CLKGEN0_GOP_GATE_7E	0x7e
#define CLKGEN0_GOP_GATE_7F	0x7f

/* IPMUX (0x102e, 0x1f205c00) */
#define IPMUX_MAIN_SEL		0x01
#define  IPMUX_MAIN_MASK	GENMASK(7, 4)
#define  IPMUX_MAIN_MVOP	(3 << 4)

/* MVOP Main (0x1014, 0x1f202800) */
#define MVOP_VTOTAL		0x00
#define MVOP_HTOTAL		0x01
#define MVOP_VBLANK0_STR	0x02
#define MVOP_VBLANK0_END	0x03
#define MVOP_VBLANK1_STR	0x04
#define MVOP_VBLANK1_END	0x05
#define MVOP_TOP_STR		0x06
#define MVOP_BOT_STR		0x07
#define MVOP_HACT_STR		0x08
#define MVOP_HIMG_STR		0x09
#define MVOP_VIMG_STR0		0x0a
#define MVOP_VIMG_STR1		0x0b
#define MVOP_TOP_VS		0x0c
#define MVOP_BOT_VS		0x0d
#define MVOP_HS_VTT		0x0e
#define MVOP_HS_BOT_VS		0x0f
#define MVOP_CTRL		0x11
#define  MVOP_CTRL_EN		BIT(0)
#define  MVOP_CTRL_INTERLACE	BIT(2)
#define  MVOP_CTRL_HANDSHAKE	BIT(4)
#define  MVOP_CTRL_60P		BIT(14)
#define MVOP_PAT_BG		0x12
#define  MVOP_PAT_UV_SWAP	BIT(4)
#define  MVOP_BG_Y_BLACK	0x1000
#define MVOP_BG_UV		0x13
#define  MVOP_BG_UV_NEUTRAL	0x8080
#define MVOP_STRIDE_HI		0x18
#define MVOP_INPUT_CFG		0x20
#define  MVOP_IN_DRAM		0x02
#define  MVOP_IN_PROG		BIT(2)
#define  MVOP_IN_422		BIT(4)
#define  MVOP_IN_LINEAR		BIT(5)
#define  MVOP_IN_422_PACK	BIT(7)
#define MVOP_Y_ADDR_LO		0x21
#define MVOP_Y_ADDR_HI		0x22
#define MVOP_UV_ADDR_LO		0x23
#define MVOP_UV_ADDR_HI		0x24
#define MVOP_HSIZE		0x25
#define MVOP_VSIZE		0x26
#define MVOP_LOAD_REG		0x27
#define  MVOP_LOAD_PULSE	BIT(0)
#define  MVOP_LOAD_FORCE	BIT(4)
#define MVOP_CTRL_28		0x28
#define MVOP_DC_CTRL		0x30
#define  MVOP_DC_MUTE		BIT(2)
#define  MVOP_DC_INIT		BIT(3)
#define  MVOP_DC_MIU_MASK	BIT(6)
#define MVOP_INIT_3B		0x3b
#define  MVOP_INIT_3B_DEF	0x00f8
#define  MVOP_INIT_3B_HS	BIT(12)
#define MVOP_RGB_FMT		0x3c
#define MVOP_420_CTRL		0x3d
#define MVOP_XC_SYNC		0x3e
#define  MVOP_XC_SYNC_HS	BIT(0)
#define  MVOP_XC_SYNC_TIMING	GENMASK(2, 1)
#define MVOP_OUT_FMT		0x3f
#define MVOP_STRIDE_PX		0x52
#define MVOP_4K2P_CTRL		0x53
#define  MVOP_4K2P_EN		BIT(1)
#define MVOP_CTRL_56		0x56
#define MVOP_420_BW_CTRL	0x60

/* CLKGEN2 (0x1033, 0x1f206600) */
#define CLKGEN2_HDMITX_CLK	0x28

/* LPLL (0x1031, 0x1f206200) - used for 4K (>170 MHz) timing modes */
#define LPLL_REG_00		0x00
#define LPLL_REG_03		0x03
#define LPLL_REG_06		0x06
#define LPLL_REG_07		0x07
#define LPLL_REG_08		0x08
#define LPLL_REG_09		0x09
#define LPLL_REG_0A		0x0a
#define LPLL_REG_0B		0x0b
#define LPLL_REG_0C		0x0c
#define LPLL_REG_0D		0x0d
#define LPLL_REG_0F		0x0f
#define LPLL_REG_10		0x10
#define LPLL_REG_30		0x30
#define LPLL_REG_31		0x31

/* DAC Divider (0x1121, 0x1f224200) */
#define DAC_DIV_56		0x2b
#define DAC_DIV_58		0x2c
#define DAC_DIV_5C		0x2e
#define DAC_DIV_5E		0x2f
#define DAC_DIV_70		0x38

/* SC PLL (0x1130, 0x1f226000) */
#define SC_PLL_20		0x10
#define SC_PLL_22		0x11
#define SC_PLL_68		0x34
#define SC_PLL_70		0x38
#define SC_PLL_8C		0x46
#define SC_PLL_8E		0x47

/* DAC PLL (0x1211, 0x1f242200) */
#define DAC_PLL_2C		0x16
#define DAC_PLL_SYNTH_LO	0x31
#define DAC_PLL_SYNTH_HI	0x32

/* GOPx_0 global control registers */
#define GOP0_CTRL0		0x00
#define  GOP0_CTRL0_SOFT_RST	0x4001
#define  GOP0_CTRL0_YUV_EN	BIT(10)
#define  GOP0_CTRL0_OP_EN	(BIT(14) | GOP0_CTRL0_YUV_EN | BIT(3) | BIT(2))
#define  GOP0_CTRL0_ALPHA_INV	BIT(15)
#define GOP0_DST		0x01
#define  GOP0_DST_OP0		0x4102
#define GOP0_FIFO_TH		0x02
#define GOP0_PALETTE_BG		0x03
#define GOP0_PALETTE_RA		0x04
#define GOP0_PALETTE_CTRL	0x05
#define  GOP_PALETTE_STROBE	BIT(8)
#define  GOP_PALETTE_MODE	GENMASK(13, 12)
#define GOP0_INT_CTRL		0x08
#define  GOP0_INT_VSYNC_MASK	BIT(0)
#define  GOP0_INT_OTHER_MASK	BIT(1)
#define  GOP0_INT_VSYNC_STAT	BIT(8)
#define GOP0_HDR_CTRL		0x0b
#define  GOP0_HDR_2P_EN		BIT(13)
#define GOP0_MASK_0C		0x0c
#define GOP0_MASK_0D		0x0d
#define GOP0_HTOTAL_HALF	0x0e
#define GOP0_HS_PIPE		0x0f
#define GOP0_CTRL_19		0x19
#define GOP0_CTRL_1B		0x1b
#define GOP0_CTRL_1C		0x1c
#define GOP0_CTRL_1D		0x1d
#define GOP0_STRETCH_HSIZE	0x30
#define GOP0_STRETCH_VSIZE	0x31
#define GOP0_STRETCH_HSTR	0x32
#define GOP0_STRETCH_VSTR	0x34
#define GOP0_STRETCH_HRATIO	0x35
#define GOP0_STRETCH_VRATIO	0x36
#define GOP0_STRETCH_HINI	0x38
#define GOP0_STRETCH_VINI	0x39
#define GOP0_CTRL_3B		0x3b
#define GOP0_CTRL_3C		0x3c
#define GOP0_PIXEL_MODE		0x50
#define  GOP0_PIXEL_MODE_EN	BIT(7)
#define GOP0_STRETCH_VDST	0x53
#define GOP0_2P_CTRL_6A		0x6a
#define  GOP0_2P_6A_EN		BIT(0)
#define GOP0_2P_CTRL_6B		0x6b
#define  GOP0_2P_6B_EN		(BIT(15) | BIT(13))
#define GOP0_CTRL_77		0x77
#define GOP0_CTRL_7C		0x7c
#define GOP0_CTRL_7D		0x7d
#define GOP0_MUX_SEL		0x7e
#define  GOP0_MUX_DEFAULT	0x5688
#define GOP0_WR_ACK		0x7f
#define  GOP0_WR_ACK_FWR_ALL	BIT(9)
#define  GOP0_WR_ACK_GOP(id)	BIT(12 + (id))

/* GOPx_1 (GWIN0) registers in Pixel Mode */
#define GWIN0_CTRL		0x00
#define  GWIN0_CTRL_EN		BIT(0)
#define  GWIN0_FMT_RGB565	(1 << 4)
#define  GWIN0_FMT_ARGB4444	(2 << 4)
#define  GWIN0_FMT_INDEX8	(4 << 4)
#define  GWIN0_FMT_ARGB8888	(5 << 4)
#define  GWIN0_FMT_ARGB1555	(6 << 4)
#define  GWIN0_CTRL_PIXEL_ALPHA	BIT(14)
#define GWIN0_DRAM_RBLK_STR_LO	0x01
#define GWIN0_DRAM_RBLK_STR_HI	0x02
#define GWIN0_HSTR		0x04
#define GWIN0_HEND		0x05
#define GWIN0_VSTR		0x06
#define GWIN0_VEND		0x08
#define GWIN0_PITCH		0x09
#define GWIN0_ALPHA		0x0a
#define  GWIN0_ALPHA_NEW_EN	BIT(15)
#define GWIN0_DRAM_OFFSET_LO	0x0c
#define GWIN0_DRAM_OFFSET_HI	0x0d
#define GWIN0_DRAM_OFFSET_14	0x0e
#define GWIN0_DRAM_SIZE_LO	0x10
#define GWIN0_DRAM_SIZE_HI	0x11
#define GWIN0_BGWIN_CTRL	0x16

/* GOPx_2 CSC control */
#define GOP0_CSC_CTRL		0x20
#define  GOP_CSC_ENABLE		BIT(4)
#define  GOP_CSC_YCC_OFFSETS	GENMASK(15, 13)
#define GOP_CSC_C11		0x21

/* GOP_MIXER / GOP4G (0x1f241e00) */
#define GOP_MIXER_CTRL01	0x01
#define GOP_MIXER_CTRL02	0x02
#define GOP_MIXER_CTRL10	0x10
#define GOP_MIXER_CTRL11	0x11
#define GOP_MIXER_MUX_SEL	0x12
#define GOP4G_ACTIVE_H		0x13	/* 0x1f241e4c: BIT(15) | hdisplay */
#define GOP4G_ACTIVE_V		0x14	/* 0x1f241e50: vdisplay */
#define GOP_MIXER_HDR_CSC_CTRL	0x28
#define GOP_MIXER_HDR_CSC_C11	0x29

/* GOP_ACK_E (0x1f242000) */
#define GOP_ACK_E_CTRL		0x50

/* Scaler registers */
#define SC_BK00_DBUF_TRIG	0x01
#define  SC_BK00_DBUF_LOAD	BIT(0)
#define SC_BK00_SW_RST		0x02
#define  SC_BK00_SW_RST_IP	BIT(2)
#define SC_BK00_GOP_CTRL	0x06
#define SC_BK00_DATA_PATH	0x40

/* SC_BK01: IP1 input source & capture window */
#define SC_BK01_INPUT_SRC	0x02
#define  SC_BK01_SRC_MVOP	0x0403
#define  SC_BK01_DISABLE_IN	BIT(7)
#define SC_BK01_CAP_VSTR	0x04
#define SC_BK01_CAP_HSTR	0x05
#define SC_BK01_CAP_VSIZE	0x06
#define SC_BK01_CAP_HSIZE	0x07

/* SC_BK02: IP2 pre-scaling, handshake & R2Y CSC bypass */
#define SC_BK02_CSC_CTRL	0x01
#define  SC_BK02_CSC_EN		BIT(2)
#define SC_BK02_HS_MODE		0x02
#define SC_BK02_HSD_LO		0x04
#define SC_BK02_HSD_HI		0x05
#define  SC_BK02_PRESCALE_EN	BIT(15)
#define SC_BK02_VSD_LO		0x08
#define SC_BK02_VSD_HI		0x09
#define SC_BK02_2P_CTRL		0x0a
#define SC_BK02_HANDSHAKE	0x10
#define  SC_BK02_HS_MVOP	0x0025
#define  SC_BK02_HS_MASK	0x002d
#define SC_BK02_2P_2A		0x2a
#define SC_BK02_VSD_IN_LINE	0x36
#define SC_BK02_VSD_OUT_LINE	0x37
#define  SC_BK02_VSD_LINE_EN	BIT(15)
#define SC_BK02_CSC_40		0x40
#define  SC_BK02_CSC_40_EN	BIT(3)
/* inputCscWrtite2registerManhattan: RIU 0x130256, 0x13025a..0x13026a. */
#define SC_BK02_INPUT_CSC_CTRL	0x2b
#define SC_BK02_INPUT_CSC_C11	0x2d
#define SC_BK02_INPUT_CSC_MASK	0xfe3f
#define SC_BK02_INPUT_CSC_YCC	0xe035
#define SC_BK02_INPUT_CSC_Y16	BIT(3)

#define SC_BK0F_HDISP_START	0x07
#define SC_BK0F_HDISP_END	0x08
#define SC_BK0F_VDISP_START	0x09
#define SC_BK0F_VDISP_END	0x0a
#define SC_BK0F_CTRL_57		0x57

#define SC_BK10_HSYNC_END	0x01
#define SC_BK10_VSYNC_START	0x02
#define SC_BK10_VSYNC_END	0x03
#define SC_BK10_HDE_START	0x04
#define SC_BK10_HDE_END		0x05
#define SC_BK10_VDE_START	0x06
#define SC_BK10_VDE_END		0x07
#define SC_BK10_HDISP_START	0x08
#define SC_BK10_HDISP_END	0x09
#define SC_BK10_VDISP_START	0x0a
#define SC_BK10_VDISP_END	0x0b
#define SC_BK10_HTOTAL		0x0c
#define SC_BK10_VTOTAL		0x0d
#define SC_BK10_HTOTAL_COPY	0x0e
#define SC_BK10_VOP_CTRL	0x10
#define SC_BK10_VOP_1C		0x1c
#define SC_BK10_GOP_MODE1	0x5b
#define  SC_BK10_MODE1_MUX0	BIT(4)
#define  SC_BK10_MODE1_MUX2	BIT(6)
#define  SC_BK10_MODE1_MUX3	BIT(8)
#define  SC_BK10_MODE1_MUX1	BIT(12)
#define SC_BK10_VOP_5D		0x5d
#define SC_BK10_OSD_BLEND	0x6b

/* SC_BK12: IPM/OPM Frame-Buffer-Less (FBL) control */
#define SC_BK12_MEM_FMT		0x01
#define SC_BK12_FBL_02		0x02
#define SC_BK12_FBL_03		0x03
#define SC_BK12_FBL_04		0x04
#define SC_BK12_FBL_05		0x05
#define SC_BK12_FBL_06		0x06
#define SC_BK12_FBL_07		0x07
#define SC_BK12_IPM_FETCH	0x0e
#define SC_BK12_IPM_OFFSET	0x0f
#define SC_BK12_OPM_OFFSET	0x16
#define SC_BK12_OPM_FETCH	0x17
#define SC_BK12_OPM_VLINE	0x18
#define  SC_BK12_OPM_VLINE_EN	BIT(15)
#define SC_BK12_FBL_19		0x19
#define SC_BK12_FBL_25		0x25

/* SC_BK20: OP main window enable & pipeline delays */
#define SC_BK20_MAIN_WIN_CTRL	0x10
#define  SC_BK20_MAIN_WIN_EN	BIT(0)
#define SC_BK20_SUB_WIN_CTRL	0x11
#define  SC_BK20_SUB_WIN_EN	BIT(0)
#define SC_BK20_MAIN_H_SIZE	0x15
#define SC_BK20_MAIN_V_SIZE	0x16
#define SC_BK20_REG_19		0x19
#define SC_BK20_REG_1A		0x1a
#define SC_BK20_REG_1B		0x1b
#define SC_BK20_REG_1F		0x1f
#define SC_BK20_REG_20		0x20
#define SC_BK20_REG_21		0x21
#define SC_BK20_REG_22		0x22

/* SC_BK23: HVSP post-scaling engine (main window) */
#define SC_BK23_HSP_LO		0x07
#define SC_BK23_HSP_HI		0x08
#define SC_BK23_VSP_LO		0x09
#define SC_BK23_VSP_HI		0x0a
#define  SC_BK23_POSTSCALE_EN	BIT(8)

#define SC_BK2F_FRAME_COLOR_EN	0x20
#define  SC_BK2F_MAIN_BLACK	BIT(1)
#define  SC_BK2F_FRAME_COLOR_ON	BIT(4)
#define SC_BK2F_FRAME_COLOR_YV	0x23
#define SC_BK2F_FRAME_COLOR_U	0x24
#define SC_BK2F_FRAME_COLOR_YUV	0x25
#define  SC_BK2F_YUV_BLACK	0x1080
#define SC_BK2F_GOP_MUX0	0x37
#define  SC_BK2F_MUX0_EN	BIT(3)
#define  SC_BK2F_MUX1_EN	BIT(11)
#define SC_BK2F_GOP_MUX1	0x38
#define  SC_BK2F_MUX2_EN	BIT(3)
#define  SC_BK2F_MUX3_EN	BIT(11)

/* SC_BK50: XC data path select */
#define SC_BK50_DATA_PATH	0x02

#define SC_BK6A_REG_05		0x05
#define SC_BK6A_REG_20		0x20
#define SC_BK6B_REG_01		0x01
#define SC_BK6B_REG_20		0x20

/* HDMITX_HDR / DRM InfoFrame bank (0x1738, 0x1f2e7000) */
#define HDMITX_HDR_CTRL		0x00
#define  HDMITX_HDR_CTRL_EN	BIT(0)
#define HDMITX_HDR_DATA0	0x10	/* 0x10..0x1c: PB1..PB26 */
#define HDMITX_HDR_CSUM		0x1e	/* [15:8]=csum, BIT(0)=enable */
#define HDMITX_HDR_HDR		0x1f	/* [15:8]=len (0x1a), [7:0]=ver (0x01) */

/* HDMITX_MISC (0x172a, 0x1f2e5400) */
#define HDMITX_MISC_RST		0x00
#define HDMITX_MISC_DDC		0x01
#define  HDMITX_DDC_SCL		BIT(0)
#define  HDMITX_DDC_SDA		BIT(4)
#define HDMITX_MISC_420_CTRL	0x1b
#define  HDMITX_MISC_420_EN	BIT(6)
#define HDMITX_MISC_CLK_TRIG	0x20
#define HDMITX_MISC_CLK_CNT	0x21
#define HDMITX_MISC_SCRAMBLE	0x52
#define  HDMITX_MISC_SCRAMBLE_EN BIT(0)

/* HDMITX_PKT (0x172c, 0x1f2e5800) */
#define HDMITX_PKT_MODE		0x00
#define  HDMITX_PKT_MODE_DVI	0x01
#define  HDMITX_PKT_MODE_HDMI	0x04
#define  HDMITX_PKT_DC_MASK	0xc0
#define  HDMITX_PKT_DC_8BIT	0x00
#define  HDMITX_PKT_DC_10BIT	0x40
#define  HDMITX_PKT_FIFO_RST	BIT(10)
#define HDMITX_PKT_EN		0x01
#define  HDMITX_PKT_EN_AVI	BIT(2)
#define  HDMITX_PKT_EN_AUDIO	BIT(3)
#define  HDMITX_PKT_EN_SPD	BIT(4)
#define  HDMITX_PKT_EN_VSIF	BIT(6)
#define  HDMITX_PKT_EN_MASTER	BIT(15)
#define HDMITX_PKT_GCP_CTRL	0x03
#define  HDMITX_GCP_CLEAR_AVMUTE_CYCLIC	0x2d
#define HDMITX_PKT_GCP_DEPTH	0x04
#define  HDMITX_GCP_CD_30	5
#define HDMITX_PKT_CTS_LO	0x05
#define HDMITX_PKT_CTS_HI	0x06	/* [3:0]=CTS[19:16], [11:8]=N[19:16] */
#define HDMITX_PKT_ACR_N_LO	0x07
#define HDMITX_PKT_AVI_HDR	0x08	/* BIT(8)=ACR packet enable */
#define  HDMITX_PKT_ACR_EN	BIT(8)
#define HDMITX_PKT_AVI_DATA0	0x09	/* 0x09..0x0f: PB1..PB13 + ver */
#define HDMITX_PKT_AVI_CSUM	0x10	/* [15:8]=csum, BIT(2)=cyclic, BIT(0)=enable */
#define  HDMITX_PKT_IF_EN_CYCLIC (BIT(2) | BIT(0))
#define HDMITX_PKT_AUD_DATA0	0x11	/* 0x11..0x13: PB1..PB5 */
#define HDMITX_PKT_AUD_CSUM	0x14	/* [15:8]=csum, BIT(2)=cyclic, BIT(0)=enable */
#define HDMITX_PKT_SPD_DATA0	0x15	/* 0x15..0x20: PB1..PB24 */
#define HDMITX_PKT_SPD_LAST	0x21	/* [7:0]=PB25 */
#define HDMITX_PKT_SPD_CSUM	0x22	/* [15:8]=csum, BIT(2)=cyclic, BIT(0)=enable */
#define HDMITX_PKT_VSIF_DATA0	0x27	/* 0x27..0x34: PB1..PB27 */
#define HDMITX_PKT_VSIF_CSUM	0x35	/* [15:8]=csum, BIT(2)=cyclic, BIT(0)=enable */
#define HDMITX_PKT_VSIF_LEN	0x37	/* [15:8]=payload len */
#define HDMITX_PKT_ACR_N2_LO	0x60
#define HDMITX_PKT_ACR_N2_HI	0x61

/* HDMITX_AUD / COLOR / TIMING (0x172d, 0x1f2e5a00) */
#define HDMITX_AUD_FMT_CTRL	0x00
#define HDMITX_AUD_SYNC_POL	0x01
#define HDMITX_AUD_VSYNC_W	0x02
#define HDMITX_AUD_VFP		0x05
#define HDMITX_AUD_VBP_06	0x06
#define HDMITX_AUD_HSYNC_W	0x07
#define HDMITX_AUD_HFP		0x0a
#define HDMITX_AUD_MEAS_VT	0x15
#define HDMITX_AUD_MEAS_HT	0x16
#define HDMITX_AUD_YUV422	0x17
#define  HDMITX_AUD_YUV422_EN	BIT(15)
#define HDMITX_AUD_CSC_CTRL	0x20
#define  HDMITX_AUD_CSC_EN	BIT(0)
#define HDMITX_AUD_CSC_C11	0x21	/* 0x21..0x29: 3x3 13-bit signed matrix */
#define HDMITX_AUD_VID_MUTE	0x30
#define  HDMITX_AUD_MUTE_MASK	0x0003
#define  HDMITX_AUD_INTERLACE	BIT(2)
#define HDMITX_AUD_HACT_H	0x31
#define HDMITX_AUD_HBLK_H	0x32
#define HDMITX_AUD_HFP_H	0x33
#define HDMITX_AUD_HSYNC_H	0x34
#define HDMITX_AUD_VACT		0x35
#define HDMITX_AUD_VBLK		0x36
#define HDMITX_AUD_VFP_M1	0x37
#define HDMITX_AUD_VSYNC_M1	0x38
#define HDMITX_AUD_CTRL_39	0x39

/* HDMITX_ATOP / PHY (0x1730, 0x1f2e6000) */
#define HDMITX_ATOP_SYNTH_LO	0x02
#define HDMITX_ATOP_SYNTH_HI	0x03
#define HDMITX_ATOP_RST		0x0f
#define HDMITX_ATOP_CTRL_10	0x10
#define HDMITX_ATOP_DIV_15	0x15
#define HDMITX_ATOP_CTRL_26	0x26
#define HDMITX_ATOP_TMDS_2E	0x2e
#define HDMITX_ATOP_TMDS_2F	0x2f
#define HDMITX_ATOP_DRV_30	0x30
#define HDMITX_ATOP_DRV_31	0x31
#define HDMITX_ATOP_DRV_32	0x32
#define HDMITX_ATOP_DRV_33	0x33
#define HDMITX_ATOP_DRV_35	0x35
#define HDMITX_ATOP_DRV_36	0x36
#define HDMITX_ATOP_DRV_37	0x37
#define HDMITX_ATOP_DRV_38	0x38
#define HDMITX_ATOP_TMDS_39	0x39
#define HDMITX_ATOP_DRV_3A	0x3a
#define HDMITX_ATOP_DRV_3C	0x3c
#define HDMITX_ATOP_RX_SENSE	0x3f
#define  HDMITX_ATOP_RX_NO_SENSE BIT(0)
#define HDMITX_ATOP_CTRL_40	0x40
#define HDMITX_ATOP_DRV_41	0x41
#define HDMITX_ATOP_DRV_42	0x42
#define HDMITX_ATOP_DIV_44	0x44
#define HDMITX_ATOP_CLK_RATIO	0x46
#define  HDMITX_ATOP_RATIO_1_40	BIT(8)
#define HDMITX_ATOP_PREEMP_6C	0x6c
#define HDMITX_ATOP_PREEMP_6D	0x6d
#define HDMITX_ATOP_PREEMP_6E	0x6e
#define HDMITX_ATOP_PREEMP_6F	0x6f
#define HDMITX_ATOP_CTRL_79	0x79

/* HDMITX_HDCP / Audio TX control (0x172e, 0x1f2e5c00) */
#define HDMITX_HDCP_CTRL_05	0x05
#define  HDMITX_AUD_FIFO_MUTE	BIT(0)
#define  HDMITX_AUD_ON_MASK	0x1087
#define  HDMITX_AUD_ON_VAL	0x1086
#define  HDMITX_AUD_OFF_VAL	0x1003
#define  HDMITX_AUD_CH_MASK	0x0070
#define  HDMITX_AUD_CH_2CH	0x0060
#define  HDMITX_AUD_CH_8CH	0x0010
#define  HDMITX_AUD_SRC_MASK	0x0300
#define  HDMITX_AUD_SRC_I2S	0x0000
#define  HDMITX_AUD_SRC_SPDIF	0x0100
#define HDMITX_HDCP_CS0		0x0a
#define HDMITX_HDCP_CS1		0x0b
#define HDMITX_HDCP_CS2		0x0c

/* Audio HwDma_Reader1 offsets inside aud-mad window (0x1f225200, size 0xe00) */
#define AUD_HWDMA1_OFF		0x0500	/* 0x1f225700 = bank 0x112b[0x40..0x47] */
#define HWDMA1_CTRL		0x00
#define  HWDMA1_CTRL_EN		BIT(0)
#define  HWDMA1_CTRL_LATCH_LVL	BIT(4)
#define  HWDMA1_CTRL_RUN	BIT(8)
#define  HWDMA1_CTRL_CFG	0x2402
#define  HWDMA1_CTRL_RST	0x6402
#define HWDMA1_WR_INC		0x01	/* write delta in 16-byte DMA units */
#define HWDMA1_BASE_MID		0x02	/* dma_addr[27:12] */
#define HWDMA1_SIZE		0x03	/* buffer size in 16-byte DMA units */
#define HWDMA1_OVERRUN		0x04
#define HWDMA1_UNDERRUN		0x05
#define HWDMA1_LEVEL		0x06	/* queued level in 16-byte DMA units */
#define AUD_HWDMA1_RATE_OFF	0x0640	/* 0x1f225840 = 112c[0x10] rate div */
#define AUD_HWDMA1_CFG_OFF	0x0760	/* 0x1f225960 = 112c[0x58] rate shift */

/* 256 KiB DMA ring = 16384 16-byte units = 8192 8ch (32 B/frame) frames */
#define MSO9385_AUD_DMA_BYTES		262144
#define MSO9385_AUD_MAX_FRAMES		(MSO9385_AUD_DMA_BYTES / 32)

/* Audio R2 + SE-DSP (DSP2) coprocessor firmware layout (16 MiB MIU0 pool) */
#define MSO9385_AUD_DSP_FW_NAME		"mstar/aucode_adec_r2.bin"
#define MSO9385_AUD_DSP_POOL_BYTES	SZ_16M
#define MSO9385_AUD_R2_SHM_OFF		0x006000
#define MSO9385_AUD_R2_CODE2_OFF	0x006b00
#define MSO9385_AUD_SE_DSP_OFF		0x7c0000

/* GOP0 starts 54 pixel clocks before the end of horizontal back porch. */
#define MSO9385_GOP_PIPE_DELAY	54

/* HDMI 2.0b TMDS limits */
#define MSO9385_HDMI_MIN_TMDS	25000000ULL
#define MSO9385_HDMI_MAX_TMDS	594000000ULL
#define MSO9385_HDMI_SCDC_RATE	340000000ULL

struct mso9385_gop;

struct mso9385_plane {
	struct drm_plane base;
	struct mso9385_gop *gop;
	unsigned int id;

	bool active;
	bool cur_pixel_alpha;
	dma_addr_t cur_dma_addr;
	u32 cur_pitch_px;
	u32 cur_size_bytes;
	u32 cur_fourcc;
	u16 cur_src_w, cur_src_h;
	u16 cur_x1, cur_y1, cur_x2, cur_y2;
	u8 cur_alpha;
};

struct mso9385_video_plane {
	struct drm_plane base;
	struct mso9385_gop *gop;

	bool active;
	dma_addr_t cur_y_addr;
	dma_addr_t cur_uv_addr;
	u32 cur_pitch;
	u32 cur_fourcc;
	u16 cur_src_w, cur_src_h;
	u16 cur_x1, cur_y1, cur_x2, cur_y2;
	u16 cur_h_crop;
	u8 cur_encoding, cur_range, cur_output_encoding;
};

struct mso9385_ddc {
	struct i2c_adapter adap;
	struct i2c_algo_bit_data bit;
	struct mso9385_gop *gop;
	spinlock_t lock;
	u8 scl_out;
	u8 sda_out;
};

#if IS_ENABLED(CONFIG_SND_SOC)
struct mso9385_audio {
	struct platform_device *card_pdev;
	struct snd_soc_card card;
	struct snd_soc_dai_link dai_link;
	struct snd_soc_dai_link_component cpu;
	struct snd_soc_dai_link_component codec;
	struct snd_soc_dai_link_component platform;

	void *hw_dma_area;
	dma_addr_t hw_dma_addr;
	void *dsp_dma_area;
	dma_addr_t dsp_dma_addr;
	bool dsp_from_rmem;

	struct mutex init_lock;
	spinlock_t lock;
	struct snd_pcm_substream *substream;
	struct hrtimer period_timer;
	ktime_t period_kt;
	snd_pcm_uframes_t appl_ptr;
	u64 hw_units_pushed;
	bool running;
	bool hw_inited;
	bool dsp_loaded;

	/* DAC0..3 belong to the analog mixer, not the HDMI/decoder source muxes. */
	bool lineout_powered;
	bool dac_enabled[4];
	u8 dac_route[4];		/* 0 = SE-DSP CH6, 1 = SE-DSP CH5 */
	u8 dac_volume[4];		/* 0..127, inverse hardware attenuation */

	bool tx_active;
	bool tx_muted;
	bool tx_nonpcm;
	unsigned int tx_rate;
	unsigned int tx_channels;
	u8 tx_cs0;
	u8 tx_cs3;
};
#endif

struct mso9385_gop_hdr {
	u8 eotf;
	u8 plane_mask;
	bool bt2020;
	bool mixer_dirty;
	u16 mux;
	u16 sc_mux[2];
	u16 mixer[7];
	u16 ctrl0[MSO9385_NUM_GOPS];
	u16 ctrl0b[MSO9385_NUM_GOPS];
	u16 ctrl6a[MSO9385_NUM_GOPS];
	u16 ctrl6b[MSO9385_NUM_GOPS];
	u16 csc[MSO9385_NUM_GOPS];
	u16 matrix[10];
	u16 clock[3];
	u16 format[2];
};

struct mso9385_gop {
	struct drm_device drm;
	struct drm_crtc crtc;
	struct drm_encoder encoder;
	struct drm_connector connector;
	struct mso9385_plane planes[MSO9385_NUM_GOPS];
	struct mso9385_video_plane v0;
	struct drm_display_mode boot_mode;

	void __iomem *gop_base;
	void __iomem *sc_base;
	void __iomem *clk_base;
	void __iomem *clk2_base;
	void __iomem *lpll_base;
	void __iomem *chiptop_base;
	void __iomem *dac_div_base;
	void __iomem *sc_pll_base;
	void __iomem *dac_pll_base;
	void __iomem *hdmitx_base;
	void __iomem *mvop_base;
	void __iomem *ipmux_base;
	void __iomem *hdmitx_hdr_base;
	void __iomem *gop_cfd_base;
	void __iomem *gop_cfd_clk_base;
	void __iomem *gop_cfd_fmt_base;
	struct mso9385_gop_hdr hdr;
	void __iomem *aud_mad_base;
	void __iomem *aud_clk_base;

#if IS_ENABLED(CONFIG_SND_SOC)
	struct mso9385_audio audio;
#endif

	struct mso9385_ddc ddc;
	struct gpio_desc *hpd_gpio;
	struct delayed_work hpd_work;
	int hpd_irq;
	struct work_struct link_bad_work;

	int vsync_irq;
	bool vblank_enabled;
	bool vsync_irq_broken;

	u16 hs_pipe;
	bool rgb332_loaded;
	bool rgb332_pending;
	unsigned long dirty_gops;
	bool link_failed;
	bool has_full_hdmitx;
	bool has_mvop;
};

static inline struct mso9385_gop *drm_to_gop(struct drm_device *drm)
{
	return container_of(drm, struct mso9385_gop, drm);
}

static inline struct mso9385_gop *crtc_to_gop(struct drm_crtc *crtc)
{
	return container_of(crtc, struct mso9385_gop, crtc);
}

static inline struct mso9385_gop *conn_to_gop(struct drm_connector *conn)
{
	return container_of(conn, struct mso9385_gop, connector);
}

static inline struct mso9385_plane *to_mso9385_plane(struct drm_plane *plane)
{
	return container_of(plane, struct mso9385_plane, base);
}

static inline struct mso9385_video_plane *to_mso9385_v0(struct drm_plane *plane)
{
	return container_of(plane, struct mso9385_video_plane, base);
}

static inline u16 riu_read(void __iomem *bank, unsigned int reg)
{
	return readw(bank + ((reg) << 2));
}

static inline void riu_write(void __iomem *bank, unsigned int reg, u16 val)
{
	writew(val, bank + ((reg) << 2));
}

static inline void riu_update_bits(void __iomem *bank, unsigned int reg,
				   u16 mask, u16 val)
{
	u16 orig = riu_read(bank, reg);

	riu_write(bank, reg, (orig & ~mask) | (val & mask));
}

/* -------------------------------------------------------------------------
 * DDC Bit-Bang I2C Adapter (EDID & HDMI 2.0b SCDC)
 * ------------------------------------------------------------------------- */

static void mso9385_ddc_write_lines(struct mso9385_ddc *ddc)
{
	void __iomem *misc = ddc->gop->hdmitx_base + HDMITX_MISC_OFF;
	u16 val = (ddc->sda_out ? HDMITX_DDC_SDA : 0) |
		  (ddc->scl_out ? HDMITX_DDC_SCL : 0);

	riu_write(misc, HDMITX_MISC_DDC, val);
}

static void mso9385_ddc_setscl(void *data, int state)
{
	struct mso9385_ddc *ddc = data;
	unsigned long flags;

	spin_lock_irqsave(&ddc->lock, flags);
	ddc->scl_out = !!state;
	mso9385_ddc_write_lines(ddc);
	spin_unlock_irqrestore(&ddc->lock, flags);
}

static void mso9385_ddc_setsda(void *data, int state)
{
	struct mso9385_ddc *ddc = data;
	unsigned long flags;

	spin_lock_irqsave(&ddc->lock, flags);
	ddc->sda_out = !!state;
	mso9385_ddc_write_lines(ddc);
	spin_unlock_irqrestore(&ddc->lock, flags);
}

static int mso9385_ddc_getscl(void *data)
{
	struct mso9385_ddc *ddc = data;
	void __iomem *misc = ddc->gop->hdmitx_base + HDMITX_MISC_OFF;

	return !!(riu_read(misc, HDMITX_MISC_DDC) & HDMITX_DDC_SCL);
}

static int mso9385_ddc_getsda(void *data)
{
	struct mso9385_ddc *ddc = data;
	void __iomem *misc = ddc->gop->hdmitx_base + HDMITX_MISC_OFF;

	return !!(riu_read(misc, HDMITX_MISC_DDC) & HDMITX_DDC_SDA);
}

static void mso9385_ddc_del_adapter(void *data)
{
	struct i2c_adapter *adap = data;

	i2c_del_adapter(adap);
}

static int mso9385_ddc_init(struct mso9385_gop *gop, struct device *dev)
{
	struct mso9385_ddc *ddc = &gop->ddc;
	int ret;

	/* Route external HDMI TX DDC pads through HDMITX_MISC[0x01] */
	riu_update_bits(gop->chiptop_base, CHIPTOP_HDMI_DDC_MUX,
			CHIPTOP_HDMI_DDC_EN, CHIPTOP_HDMI_DDC_EN);

	ddc->gop = gop;
	spin_lock_init(&ddc->lock);
	ddc->scl_out = 1;
	ddc->sda_out = 1;
	mso9385_ddc_write_lines(ddc);

	ddc->bit.data = ddc;
	ddc->bit.setscl = mso9385_ddc_setscl;
	ddc->bit.setsda = mso9385_ddc_setsda;
	ddc->bit.getscl = mso9385_ddc_getscl;
	ddc->bit.getsda = mso9385_ddc_getsda;
	ddc->bit.udelay = 5;
	ddc->bit.timeout = msecs_to_jiffies(100);

	ddc->adap.owner = THIS_MODULE;
	ddc->adap.dev.parent = dev;
	ddc->adap.algo_data = &ddc->bit;
	strscpy(ddc->adap.name, "mso9385-hdmi-ddc", sizeof(ddc->adap.name));

	ret = i2c_bit_add_bus(&ddc->adap);
	if (ret) {
		dev_err(dev, "failed to register HDMI DDC I2C adapter: %d\n", ret);
		return ret;
	}

	return devm_add_action_or_reset(dev, mso9385_ddc_del_adapter, &ddc->adap);
}

/* -------------------------------------------------------------------------
 * Multi-GOP Hardware Control (GOP0..GOP3)
 * ------------------------------------------------------------------------- */

static void mso9385_gop_latch(struct mso9385_gop *gop, unsigned long gop_mask,
			      bool force_all)
{
	void __iomem *gop0_0 = gop->gop_base + GOP_SUB0_OFF(0);
	void __iomem *gop_ack = gop->gop_base + GOP_ACK_E_OFF;
	u16 wr_ack = 0;
	unsigned int id;

	dma_wmb();
	mstar_flush_miu_pipe();

	riu_update_bits(gop0_0, GOP0_CTRL_7C, 0x4030, 0x4030);
	riu_update_bits(gop_ack, GOP_ACK_E_CTRL, 0x0003, 0x0003);

	for (id = 0; id < MSO9385_NUM_GOPS; id++) {
		if (gop_mask & BIT(id))
			wr_ack |= GOP0_WR_ACK_GOP(id);
	}

	if (wr_ack)
		riu_write(gop0_0, GOP0_WR_ACK, wr_ack);

	if (force_all) {
		riu_update_bits(gop0_0, GOP0_WR_ACK,
				GOP0_WR_ACK_FWR_ALL, GOP0_WR_ACK_FWR_ALL);
		riu_update_bits(gop0_0, GOP0_WR_ACK,
				GOP0_WR_ACK_FWR_ALL, 0);
	}
}

static void mso9385_gop_set_sc_mux(struct mso9385_gop *gop, unsigned int id,
				   bool enable)
{
	void __iomem *sc_bk2f = gop->sc_base + SC_BK2F_OFF;
	unsigned int reg;
	u16 bit;

	if (gop->hdr.eotf != HDMI_EOTF_TRADITIONAL_GAMMA_SDR) {
		u8 old_mask = gop->hdr.plane_mask;

		if (enable)
			gop->hdr.plane_mask |= BIT(id);
		else
			gop->hdr.plane_mask &= ~BIT(id);
		if (gop->hdr.plane_mask != old_mask)
			gop->hdr.mixer_dirty = true;
		riu_update_bits(gop->gop_base + GOP_MIXER_OFF, GOP_MIXER_CTRL11,
				0x001f, gop->hdr.plane_mask);
		riu_update_bits(sc_bk2f, SC_BK2F_GOP_MUX1, SC_BK2F_MUX3_EN,
				gop->hdr.plane_mask ? SC_BK2F_MUX3_EN : 0);
		return;
	}
	switch (id) {
	case 0:
		reg = SC_BK2F_GOP_MUX0;
		bit = SC_BK2F_MUX0_EN;
		break;
	case 1:
		reg = SC_BK2F_GOP_MUX0;
		bit = SC_BK2F_MUX1_EN;
		break;
	case 2:
		reg = SC_BK2F_GOP_MUX1;
		bit = SC_BK2F_MUX2_EN;
		break;
	case 3:
	default:
		reg = SC_BK2F_GOP_MUX1;
		bit = SC_BK2F_MUX3_EN;
		break;
	}

	riu_update_bits(sc_bk2f, reg, bit, enable ? bit : 0);
}

static u16 mso9385_gop_pipe_start(const struct drm_display_mode *mode, bool r2y)
{
	int start = mode->htotal - mode->hsync_end - MSO9385_GOP_PIPE_DELAY;

	/* The programmable GOP CSC adds eight pixels of latency. */
	if (r2y)
		start -= 8;

	/* VGA has a 48-pixel back porch: arm on the preceding line. */
	return start < 0 ? start + mode->htotal : start;
}

/* RGB input -> limited-range Cr, Y, Cb; signed Q10, Cr/Cb zero at 128. */
static const s16 mso9385_r2y_601[] = { 450, -377, -73, 263, 516, 100, -152, -298, 450 };
static const s16 mso9385_r2y_709[] = { 450, -409, -41, 187, 629,  63, -103, -347, 450 };
static const s16 mso9385_r2y_2020[] = { 450, -414, -36, 231, 596, 52, -126, -324, 450 };

static const s16 *mso9385_gop_r2y(const struct drm_connector_state *state,
				  const struct drm_display_mode *mode)
{
	if (state->hdmi.output_format == HDMI_COLORSPACE_RGB)
		return NULL;

	switch (state->colorspace) {
	case DRM_MODE_COLORIMETRY_SMPTE_170M_YCC:
		return mso9385_r2y_601;
	case DRM_MODE_COLORIMETRY_BT709_YCC:
		return mso9385_r2y_709;
	case DRM_MODE_COLORIMETRY_BT2020_RGB:
	case DRM_MODE_COLORIMETRY_BT2020_YCC:
		return mso9385_r2y_2020;
	default:
		return mode->vdisplay < 720 ? mso9385_r2y_601 : mso9385_r2y_709;
	}
}

/*
 * GOP CFD: SDR BT.709 RGB -> linear light -> output gamut -> PQ/HLG.
 * utpa2k _MHal_GOP_CFD_* supplies the ports, masks, sampling and strobes.
 * mdrv-xc MS_Cfd_GOPIP_WriteRegister selects the distinct 124-entry PQ/HLG
 * tables (.data+0x46f0/0x47e8); its SDR degamma matches utpa2k byte-for-byte.
 * Only GOP graphics pass through this block, never the V0 video underlay.
 */
#define MSO9385_OSD_SDR_WHITE_NITS 100
#define GOP_CFD_EOTF_CTRL 0x18e
#define GOP_CFD_EOTF_WRITE BIT(9)
#define GOP_CFD_EOTF_LOAD BIT(15)

static const s16 mso9385_gop_hdr_r2y_2020[] = {
	448, -412, -36, 230, 595, 52, -125, -323, 448
};

/* Q16 linear RGB gamut matrices; CFD hardware always multiplies by 0x087..0x08f. */
static const u16 mso9385_gop_r2r_identity[9] = {
	0xffff, 0x0000, 0x0000,
	0x0000, 0xffff, 0x0000,
	0x0000, 0x0000, 0xffff,
};

static const u16 mso9385_gop_r2r_709_to_2020[9] = {
	0xa09d, 0x544d, 0x0b16,
	0x11b1, 0xeb64, 0x02eb,
	0x0433, 0x1687, 0xe546,
};

struct mso9385_cfd_reg {
	u16 reg;
	u16 value;
	u16 mask;
};

static const u16 mso9385_gop_sdr_degamma[] = {
	0, 0, 0, 1, 1, 1, 2, 2, 2, 3, 3, 4,
	5, 6, 7, 8, 9, 11, 12, 14, 15, 17, 19, 21,
	23, 25, 27, 29, 32, 34, 37, 40, 43, 46, 49, 52,
	55, 59, 62, 66, 70, 73, 77, 82, 86, 90, 95, 99,
	104, 109, 114, 119, 124, 129, 135, 140, 146, 152, 158, 164,
	170, 176, 182, 189, 196, 202, 209, 216, 224, 231, 238, 246,
	254, 261, 269, 277, 286, 294, 302, 311, 320, 328, 337, 347,
	356, 365, 375, 384, 394, 404, 414, 424, 435, 445, 456, 467,
	477, 488, 500, 511, 522, 534, 545, 557, 569, 581, 594, 606,
	619, 631, 644, 657, 670, 683, 697, 710, 724, 738, 752, 766,
	780, 794, 809, 823, 838, 853, 868, 884, 899, 914, 930, 946,
	962, 978, 994, 1011, 1027, 1044, 1061, 1078, 1095, 1112, 1130, 1147,
	1165, 1183, 1201, 1219, 1237, 1256, 1274, 1293, 1312, 1331, 1350, 1370,
	1389, 1409, 1429, 1449, 1469, 1489, 1509, 1530, 1551, 1572, 1593, 1614,
	1635, 1657, 1678, 1700, 1722, 1744, 1766, 1789, 1811, 1834, 1857, 1880,
	1903, 1926, 1950, 1974, 1997, 2021, 2045, 2070, 2094, 2119, 2143, 2168,
	2193, 2219, 2244, 2270, 2295, 2321, 2347, 2373, 2400, 2426, 2453, 2479,
	2506, 2534, 2561, 2588, 2616, 2644, 2671, 2700, 2728, 2756, 2785, 2813,
	2842, 2871, 2900, 2930, 2959, 2989, 3019, 3049, 3079, 3109, 3140, 3170,
	3201, 3232, 3263, 3295, 3326, 3358, 3390, 3421, 3454, 3486, 3518, 3551,
	3584, 3617, 3650, 3683, 3716, 3750, 3784, 3818, 3852, 3886, 3920, 3955,
	3990, 4025, 4060, 4095,
};

static const u16 mso9385_gop_pq_oetf[] = {
	0, 21, 30, 37, 42, 46, 50, 54, 57, 76, 89, 100,
	109, 116, 123, 129, 135, 167, 190, 207, 221, 233, 244, 253,
	261, 269, 276, 283, 289, 295, 300, 305, 310, 327, 342, 355,
	366, 376, 386, 394, 402, 409, 416, 422, 428, 434, 439, 445,
	449, 459, 467, 475, 482, 489, 496, 502, 507, 513, 518, 523,
	528, 532, 537, 541, 545, 560, 573, 585, 595, 605, 614, 622,
	630, 637, 644, 651, 657, 662, 668, 673, 678, 696, 712, 725,
	737, 748, 758, 768, 776, 784, 791, 798, 805, 811, 817, 822,
	828, 847, 863, 877, 889, 900, 911, 920, 928, 936, 944, 951,
	957, 963, 969, 974, 980, 985, 989, 994, 998, 1002, 1006, 1010,
	1014, 1018, 1021, 1023,
};

static const u16 mso9385_gop_hlg_oetf[] = {
	0, 2, 2, 3, 3, 4, 4, 5, 5, 7, 8, 10,
	11, 12, 13, 14, 15, 20, 24, 28, 31, 34, 37, 39,
	42, 44, 46, 48, 50, 52, 54, 56, 57, 64, 69, 75,
	80, 84, 89, 93, 97, 101, 105, 108, 112, 115, 118, 122,
	125, 131, 136, 142, 147, 152, 157, 162, 167, 171, 176, 180,
	184, 188, 192, 196, 200, 215, 229, 242, 254, 266, 277, 288,
	299, 309, 318, 328, 337, 346, 355, 363, 372, 403, 433, 460,
	486, 511, 533, 553, 572, 588, 603, 617, 630, 642, 654, 664,
	674, 710, 740, 766, 788, 808, 826, 843, 858, 872, 884, 897,
	908, 919, 929, 938, 947, 956, 964, 972, 980, 987, 994, 1001,
	1007, 1013, 1020, 1023,
};

static const struct mso9385_cfd_reg mso9385_gop_cfd_setup[] = {
	{ 0x083, 0x0001, 0x0001 },
	{ 0x084, 0x0367, 0x0fff },
	{ 0x085, 0x0b71, 0x0fff },
	{ 0x086, 0x0128, 0x0fff },
	{ 0x091, 0x0000, 0x00ff },
	{ 0x083, 0x0002, 0x0002 },
	{ 0x090, 0x0000, 0x01ff },
	{ 0x083, 0x0008, 0x0008 },
	{ 0x0e2, 0x0008, 0xffff },
	{ 0x0e3, 0x0000, 0x000f },
	{ 0x0e4, 0x0048, 0xffff },
	{ 0x0e5, 0x0000, 0x000f },
	{ 0x0e6, 0x0448, 0xffff },
	{ 0x0e7, 0x0000, 0x000f },
	{ 0x0e8, 0x1448, 0xffff },
	{ 0x0e9, 0x0000, 0x000f },
	{ 0x0ea, 0x3448, 0xffff },
	{ 0x0eb, 0x0000, 0x000f },
	{ 0x0ec, 0xb448, 0xffff },
	{ 0x0ed, 0x0000, 0x000f },
	{ 0x0ee, 0xb448, 0xffff },
	{ 0x0ef, 0x0002, 0x000f },
	{ 0x0f0, 0x0000, 0x001f },
	{ 0x0f1, 0x0003, 0x001f },
	{ 0x0f2, 0x0006, 0x001f },
	{ 0x0f3, 0x0008, 0x001f },
	{ 0x0f4, 0x0009, 0x001f },
	{ 0x0f5, 0x000b, 0x001f },
	{ 0x0f6, 0x000d, 0x001f },
	{ 0x0f7, 0x000f, 0x001f },
	{ 0x0f8, 0x0000, 0x007f },
	{ 0x0f9, 0x0008, 0x007f },
	{ 0x0fa, 0x0010, 0x007f },
	{ 0x0fb, 0x0020, 0x007f },
	{ 0x0fc, 0x0030, 0x007f },
	{ 0x0fd, 0x0040, 0x007f },
	{ 0x0fe, 0x0050, 0x007f },
	{ 0x0ff, 0x0060, 0x007f },
};

static const struct mso9385_cfd_reg mso9385_gop_eotf_setup[] = {
	{ 0x18d, 0x0008, 0x0008 },
	{ 0x198, 0x0000, 0x8000 },
	{ 0x194, 0x0000, 0x00ff },
	{ 0x18f, 0x0000, 0x00ff },
	{ 0x18e, 0x8000, 0x8000 },
	{ 0x18e, 0x1000, 0x1000 },
};

static const struct mso9385_cfd_reg mso9385_gop_cfd_saturation[] = {
	{ 0x181, 0x0040, 0x007f },
	{ 0x182, 0x0040, 0x007f },
	{ 0x183, 0x0040, 0x007f },
	{ 0x184, 0x0040, 0x007f },
	{ 0x185, 0x0040, 0x007f },
	{ 0x186, 0x0040, 0x007f },
	{ 0x187, 0x0040, 0x007f },
	{ 0x188, 0x0040, 0x007f },
	{ 0x189, 0x0040, 0x007f },
	{ 0x18b, 0x0040, 0x007f },
	{ 0x18d, 0x0000, 0x0004 },
	{ 0x083, 0x0020, 0x0020 },
	{ 0x092, 0x0040, 0x007f },
	{ 0x0e1, 0x0040, 0x007f },
	{ 0x18d, 0x0000, 0x0002 },
};

static u8 mso9385_gop_output_eotf(const struct drm_connector_state *state)
{
	const struct hdr_output_metadata *metadata;

	if (!state->hdr_output_metadata)
		return HDMI_EOTF_TRADITIONAL_GAMMA_SDR;
	metadata = state->hdr_output_metadata->data;
	return metadata->hdmi_metadata_type1.eotf;
}

static bool mso9385_gop_is_bt2020(const struct drm_connector_state *state)
{
	switch (state->colorspace) {
	case DRM_MODE_COLORIMETRY_BT2020_RGB:
	case DRM_MODE_COLORIMETRY_BT2020_CYCC:
	case DRM_MODE_COLORIMETRY_BT2020_YCC:
		return true;
	default:
		return false;
	}
}

static bool mso9385_gop_has_cfd(const struct mso9385_gop *gop)
{
	return gop->gop_cfd_base && gop->gop_cfd_clk_base && gop->gop_cfd_fmt_base;
}

static void mso9385_gop_cfd_write(struct mso9385_gop *gop,
				 const struct mso9385_cfd_reg *table, size_t count)
{
	size_t i;

	for (i = 0; i < count; i++)
		riu_update_bits(gop->gop_cfd_base, table[i].reg,
				table[i].mask, table[i].value);
}

static void mso9385_gop_cfd_program(struct mso9385_gop *gop, u8 eotf,
				    bool bt2020, const s16 *r2y)
{
	void __iomem *cfd = gop->gop_cfd_base;
	void __iomem *mixer = gop->gop_base + GOP_MIXER_OFF;
	const s16 *matrix = r2y == mso9385_r2y_2020 ?
			    mso9385_gop_hdr_r2y_2020 : r2y;
	const u16 *r2r = bt2020 ? mso9385_gop_r2r_709_to_2020 :
				  mso9385_gop_r2r_identity;
	const u16 *oetf = eotf == HDMI_EOTF_BT_2100_HLG ?
			  mso9385_gop_hlg_oetf : mso9385_gop_pq_oetf;
	u16 gain = MSO9385_OSD_SDR_WHITE_NITS * 1024 /
		   (eotf == HDMI_EOTF_BT_2100_HLG ? 1000 : 10000);
	unsigned int i;

	mso9385_gop_cfd_write(gop, mso9385_gop_cfd_setup,
			       ARRAY_SIZE(mso9385_gop_cfd_setup));
	for (i = 0; i < 9; i++)
		riu_write(cfd, 0x087 + i, r2r[i]);
	/* Vendor PLUT unity profile: no peak-dependent compression of SDR OSD. */
	for (i = 0; i < 65; i++)
		riu_update_bits(cfd, 0x0a0 + i, 0x0fff, 0x0fff);
	for (i = 0; i < ARRAY_SIZE(mso9385_gop_pq_oetf); i++)
		riu_update_bits(cfd, 0x101 + i, 0x03ff, oetf[i]);

	mso9385_gop_cfd_write(gop, mso9385_gop_eotf_setup,
			       ARRAY_SIZE(mso9385_gop_eotf_setup));
	for (i = 0; i < ARRAY_SIZE(mso9385_gop_sdr_degamma); i++) {
		u16 value = mso9385_gop_sdr_degamma[i];

		riu_update_bits(cfd, 0x193, 0x0fff, value);
		riu_update_bits(cfd, 0x192, 0x0fff, value);
		riu_update_bits(cfd, 0x191, 0x0fff, value);
		riu_update_bits(cfd, GOP_CFD_EOTF_CTRL,
				GOP_CFD_EOTF_WRITE, GOP_CFD_EOTF_WRITE);
		riu_update_bits(cfd, GOP_CFD_EOTF_CTRL, GOP_CFD_EOTF_WRITE, 0);
	}
	riu_update_bits(cfd, GOP_CFD_EOTF_CTRL, GOP_CFD_EOTF_LOAD, 0);
	/* MS_Cfd_GOP_Lineargain_write: Q10, normalized to 10000/1000 nits. */
	riu_update_bits(cfd, 0x007, BIT(5), BIT(5));
	riu_update_bits(cfd, 0x18d, BIT(0), 0);
	riu_update_bits(cfd, 0x18c, 0x07ff, gain);
	mso9385_gop_cfd_write(gop, mso9385_gop_cfd_saturation,
			       ARRAY_SIZE(mso9385_gop_cfd_saturation));

	/* Same Cr,Y,Cb coefficient order as the per-GOP programmable CSC. */
	for (i = 0; i < 9; i++)
		riu_update_bits(mixer, GOP_MIXER_HDR_CSC_C11 + i,
				0x1fff, matrix[i] & 0x1fff);
	riu_write(mixer, GOP_MIXER_HDR_CSC_CTRL, 0xe070);
}

static void mso9385_gop_hdr_save(struct mso9385_gop *gop)
{
	struct mso9385_gop_hdr *hdr = &gop->hdr;
	void __iomem *mixer = gop->gop_base + GOP_MIXER_OFF;
	void __iomem *sc = gop->sc_base + SC_BK2F_OFF;
	unsigned int i;

	hdr->mux = riu_read(gop->gop_base, GOP0_MUX_SEL);
	hdr->sc_mux[0] = riu_read(sc, SC_BK2F_GOP_MUX0);
	hdr->sc_mux[1] = riu_read(sc, SC_BK2F_GOP_MUX1);
	hdr->mixer[0] = riu_read(mixer, GOP_MIXER_CTRL01);
	hdr->mixer[1] = riu_read(mixer, GOP_MIXER_CTRL02);
	hdr->mixer[2] = riu_read(mixer, GOP_MIXER_CTRL10);
	hdr->mixer[3] = riu_read(mixer, GOP_MIXER_CTRL11);
	hdr->mixer[4] = riu_read(mixer, GOP_MIXER_MUX_SEL);
	hdr->mixer[5] = riu_read(mixer, GOP4G_ACTIVE_H);
	hdr->mixer[6] = riu_read(mixer, GOP4G_ACTIVE_V);
	hdr->plane_mask = 0;
	for (i = 0; i < MSO9385_NUM_GOPS; i++) {
		void __iomem *sub0 = gop->gop_base + GOP_SUB0_OFF(i);

		hdr->ctrl0[i] = riu_read(sub0, GOP0_CTRL0);
		hdr->ctrl0b[i] = riu_read(sub0, GOP0_HDR_CTRL);
		hdr->ctrl6a[i] = riu_read(sub0, GOP0_2P_CTRL_6A);
		hdr->ctrl6b[i] = riu_read(sub0, GOP0_2P_CTRL_6B);
		hdr->csc[i] = riu_read(gop->gop_base + GOP_SUB2_OFF(i), GOP0_CSC_CTRL);
		if (gop->planes[i].active)
			hdr->plane_mask |= BIT(i);
	}
	for (i = 0; i < ARRAY_SIZE(hdr->matrix); i++)
		hdr->matrix[i] = riu_read(mixer, GOP_MIXER_HDR_CSC_CTRL + i);
	/* Initial setup in utpa2k .data+0x47708: three gates, two format words. */
	hdr->clock[0] = riu_read(gop->gop_cfd_clk_base, 0x0d);
	hdr->clock[1] = riu_read(gop->clk_base, 0x44);
	hdr->clock[2] = riu_read(gop->gop_cfd_clk_base, 0);
	hdr->format[0] = riu_read(gop->gop_cfd_fmt_base, 0);
	hdr->format[1] = riu_read(gop->gop_cfd_fmt_base, 1);
}

static void mso9385_gop_hdr_disable(struct mso9385_gop *gop)
{
	struct mso9385_gop_hdr *hdr = &gop->hdr;
	void __iomem *mixer = gop->gop_base + GOP_MIXER_OFF;
	void __iomem *sc = gop->sc_base + SC_BK2F_OFF;
	unsigned int i;

	if (!mso9385_gop_has_cfd(gop) ||
	    hdr->eotf == HDMI_EOTF_TRADITIONAL_GAMMA_SDR)
		return;
	/* Disconnect CFD before restoring its SDR output matrix and GOP CSCs. */
	riu_update_bits(sc, SC_BK2F_GOP_MUX1, SC_BK2F_MUX3_EN, 0);
	for (i = 0; i < MSO9385_NUM_GOPS; i++) {
		void __iomem *sub0 = gop->gop_base + GOP_SUB0_OFF(i);
		u16 ctrl0 = hdr->ctrl0[i];

		if (gop->planes[i].active)
			ctrl0 = GOP0_CTRL0_OP_EN |
				(gop->planes[i].cur_pixel_alpha ?
				 GOP0_CTRL0_ALPHA_INV : 0);
		riu_write(sub0, GOP0_CTRL0, ctrl0);
		riu_write(sub0, GOP0_HDR_CTRL, hdr->ctrl0b[i]);
		riu_write(sub0, GOP0_2P_CTRL_6A, hdr->ctrl6a[i]);
		riu_write(sub0, GOP0_2P_CTRL_6B, hdr->ctrl6b[i]);
		riu_write(gop->gop_base + GOP_SUB2_OFF(i), GOP0_CSC_CTRL, hdr->csc[i]);
	}
	for (i = 0; i < ARRAY_SIZE(hdr->matrix); i++)
		riu_write(mixer, GOP_MIXER_HDR_CSC_CTRL + i, hdr->matrix[i]);
	riu_update_bits(gop->gop_base, GOP0_MUX_SEL, GENMASK(11, 9), hdr->mux);
	riu_update_bits(mixer, GOP_MIXER_CTRL01, 0x0003, hdr->mixer[0]);
	riu_update_bits(mixer, GOP_MIXER_CTRL02, 0x0003, hdr->mixer[1]);
	riu_update_bits(mixer, GOP_MIXER_CTRL10, 0x1005, hdr->mixer[2]);
	riu_update_bits(mixer, GOP_MIXER_CTRL11, 0x001f, hdr->mixer[3]);
	riu_update_bits(mixer, GOP_MIXER_MUX_SEL, 0x7fff, hdr->mixer[4]);
	riu_update_bits(mixer, GOP4G_ACTIVE_H, 0x9fff, hdr->mixer[5]);
	riu_update_bits(mixer, GOP4G_ACTIVE_V, 0x1fff, hdr->mixer[6]);
	riu_write(sc, SC_BK2F_GOP_MUX0,
		  hdr->sc_mux[0] & ~(SC_BK2F_MUX0_EN | SC_BK2F_MUX1_EN));
	riu_write(sc, SC_BK2F_GOP_MUX1,
		  hdr->sc_mux[1] & ~(SC_BK2F_MUX2_EN | SC_BK2F_MUX3_EN));
	hdr->eotf = HDMI_EOTF_TRADITIONAL_GAMMA_SDR;
	hdr->bt2020 = false;
	hdr->mixer_dirty = false;
	/* Enables follow the CURRENT plane set, not the snapshot at HDR entry. */
	for (i = 0; i < MSO9385_NUM_GOPS; i++)
		mso9385_gop_set_sc_mux(gop, i, hdr->plane_mask & BIT(i));
	mso9385_gop_latch(gop, GENMASK(MSO9385_NUM_GOPS - 1, 0), true);
	riu_write(gop->gop_cfd_fmt_base, 0, hdr->format[0]);
	riu_write(gop->gop_cfd_fmt_base, 1, hdr->format[1]);
	riu_update_bits(gop->gop_cfd_clk_base, 0x0d, BIT(0), hdr->clock[0]);
	riu_update_bits(gop->clk_base, 0x44, BIT(0), hdr->clock[1]);
	riu_update_bits(gop->gop_cfd_clk_base, 0, BIT(0), hdr->clock[2]);
}

static void mso9385_gop_hdr_apply(struct mso9385_gop *gop,
				  const struct drm_connector_state *state,
				  const struct drm_display_mode *mode)
{
	struct mso9385_gop_hdr *hdr = &gop->hdr;
	void __iomem *mixer = gop->gop_base + GOP_MIXER_OFF;
	void __iomem *sc = gop->sc_base + SC_BK2F_OFF;
	const s16 *r2y = mso9385_gop_r2y(state, mode);
	u8 eotf = mso9385_gop_output_eotf(state);
	bool bt2020 = mso9385_gop_is_bt2020(state);
	unsigned int i;

	if (!mso9385_gop_has_cfd(gop))
		return;
	if (eotf == HDMI_EOTF_TRADITIONAL_GAMMA_SDR) {
		mso9385_gop_hdr_disable(gop);
		return;
	}
	if (eotf == hdr->eotf && bt2020 == hdr->bt2020)
		return;
	if (hdr->eotf == HDMI_EOTF_TRADITIONAL_GAMMA_SDR)
		mso9385_gop_hdr_save(gop);
	/* Hide graphics while streaming the non-double-buffered transfer LUTs. */
	riu_update_bits(sc, SC_BK2F_GOP_MUX0, SC_BK2F_MUX0_EN | SC_BK2F_MUX1_EN, 0);
	riu_update_bits(sc, SC_BK2F_GOP_MUX1, SC_BK2F_MUX2_EN | SC_BK2F_MUX3_EN, 0);
	riu_update_bits(gop->gop_cfd_clk_base, 0x0d, BIT(0), 0);
	riu_update_bits(gop->clk_base, 0x44, BIT(0), 0);
	riu_update_bits(gop->gop_cfd_clk_base, 0, BIT(0), 0);
	riu_write(gop->gop_cfd_fmt_base, 0, 0);
	riu_write(gop->gop_cfd_fmt_base, 1, 0);
	if (!r2y)
		r2y = mode->vdisplay < 720 ? mso9385_r2y_601 : mso9385_r2y_709;
	mso9385_gop_cfd_program(gop, eotf, bt2020, r2y);

	for (i = 0; i < MSO9385_NUM_GOPS; i++) {
		void __iomem *sub0 = gop->gop_base + GOP_SUB0_OFF(i);

		/*
		 * Route GOP0..3 as 2P RGB into GOP_MIXER -> CFD, bypassing
		 * per-GOP R2Y. Setting 0x6a[0] and 0x6b[15,13] aligns the 2P
		 * mixer path horizontally and preserves per-pixel alpha
		 * transparency against the SC0/V0 video underlay.
		 */
		riu_update_bits(sub0, GOP0_CTRL0,
				GOP0_CTRL0_YUV_EN | GOP0_CTRL0_ALPHA_INV,
				GOP0_CTRL0_ALPHA_INV);
		riu_update_bits(sub0, GOP0_HDR_CTRL, GOP0_HDR_2P_EN,
				GOP0_HDR_2P_EN);
		riu_update_bits(sub0, GOP0_2P_CTRL_6A, GOP0_2P_6A_EN,
				GOP0_2P_6A_EN);
		riu_update_bits(sub0, GOP0_2P_CTRL_6B, GOP0_2P_6B_EN,
				GOP0_2P_6B_EN);
		riu_write(gop->gop_base + GOP_SUB2_OFF(i), GOP0_CSC_CTRL, 0);
	}
	/* CFD is mux source 6, inserted once at mux3, above the V0 underlay. */
	riu_update_bits(gop->gop_base, GOP0_MUX_SEL, GENMASK(11, 9), 6 << 9);
	riu_update_bits(mixer, GOP_MIXER_CTRL01, 0x0003, 0x0000);
	riu_update_bits(mixer, GOP_MIXER_CTRL02, 0x0003, 0x0003);
	riu_update_bits(mixer, GOP_MIXER_CTRL10, 0x1005, 0x1000);
	riu_update_bits(mixer, GOP_MIXER_CTRL11, 0x001f, hdr->plane_mask);
	riu_update_bits(mixer, GOP_MIXER_MUX_SEL, 0x7fff, hdr->mux);
	riu_update_bits(mixer, GOP4G_ACTIVE_H, 0x1fff, mode->hdisplay);
	riu_update_bits(mixer, GOP4G_ACTIVE_H, BIT(15), BIT(15));
	riu_update_bits(mixer, GOP4G_ACTIVE_V, 0x1fff, mode->vdisplay);
	hdr->eotf = eotf;
	hdr->bt2020 = bt2020;
	hdr->mixer_dirty = false;
	mso9385_gop_latch(gop, GENMASK(MSO9385_NUM_GOPS - 1, 0), true);
	riu_update_bits(sc, SC_BK2F_GOP_MUX1, SC_BK2F_MUX3_EN,
			hdr->plane_mask ? SC_BK2F_MUX3_EN : 0);
}


static void mso9385_gop_init_unit(struct mso9385_gop *gop, unsigned int id,
				  const struct drm_display_mode *mode,
				  const s16 *r2y)
{
	void __iomem *sub0 = gop->gop_base + GOP_SUB0_OFF(id);
	void __iomem *sub2 = gop->gop_base + GOP_SUB2_OFF(id);
	unsigned int i;

	riu_write(sub0, GOP0_CTRL0, GOP0_CTRL0_SOFT_RST);
	udelay(10);
	riu_write(sub0, GOP0_CTRL0, GOP0_CTRL0_OP_EN);
	riu_write(sub0, GOP0_DST, GOP0_DST_OP0);
	riu_write(sub0, GOP0_FIFO_TH, 0x0018);
	riu_write(sub0, GOP0_MASK_0C, 0xffff);
	riu_write(sub0, GOP0_MASK_0D, 0xffff);
	riu_update_bits(sub0, GOP0_HTOTAL_HALF, 0x07ff, (mode->hdisplay + 3) / 2);
	riu_write(sub0, GOP0_HS_PIPE, (gop->hs_pipe + 4 * id) % mode->htotal);
	riu_write(sub0, GOP0_CTRL_19, 0x1fd0);
	riu_write(sub0, GOP0_CTRL_1B, 0x200c);
	riu_write(sub0, GOP0_CTRL_1C, 0x5300);
	riu_write(sub0, GOP0_CTRL_1D, 0x0000);

	/* 1:1 stretch window matching active VOP resolution */
	riu_write(sub0, GOP0_STRETCH_HSIZE, mode->hdisplay / 2);
	riu_write(sub0, GOP0_STRETCH_VSIZE, mode->vdisplay);
	riu_write(sub0, GOP0_STRETCH_HSTR, 0x0000);
	riu_write(sub0, GOP0_STRETCH_VSTR, 0x0000);
	riu_write(sub0, GOP0_STRETCH_HRATIO, 0x1000);
	riu_write(sub0, GOP0_STRETCH_VRATIO, 0x1000);
	riu_write(sub0, GOP0_STRETCH_HINI, 0x0000);
	riu_write(sub0, GOP0_STRETCH_VINI, 0x0000);

	riu_update_bits(sub0, GOP0_CTRL_3B, 0x0003, 0x0000);
	riu_update_bits(sub0, GOP0_CTRL_3C, 0x1800, 0x1000);
	riu_write(sub0, GOP0_PIXEL_MODE, GOP0_PIXEL_MODE_EN);
	riu_write(sub0, GOP0_STRETCH_VDST, 0x0fff);
	riu_update_bits(sub0, GOP0_CTRL_77, 0x0038, 0x0038);
	riu_update_bits(sub0, GOP0_CTRL_7C, 0x8000, 0x8000);
	riu_update_bits(sub0, GOP0_CTRL_7D, 0x7000, 0x7000);

	/* The programmable matrix overrides CTRL0's fixed RGB-to-YCC path. */
	riu_write(sub2, GOP0_CSC_CTRL, 0);
	if (r2y) {
		for (i = 0; i < 9; i++)
			riu_write(sub2, GOP_CSC_C11 + i, r2y[i] & 0x1fff);
		riu_write(sub2, GOP0_CSC_CTRL, GOP_CSC_YCC_OFFSETS | GOP_CSC_ENABLE);
	}
}

static void mso9385_gop_hw_init(struct mso9385_gop *gop,
				const struct drm_display_mode *mode,
				const struct drm_connector_state *conn_state)
{
	void __iomem *gop0_0 = gop->gop_base + GOP_SUB0_OFF(0);
	void __iomem *mixer = gop->gop_base + GOP_MIXER_OFF;
	void __iomem *sc_bk00 = gop->sc_base + SC_BK00_OFF;
	void __iomem *sc_bk10 = gop->sc_base + SC_BK10_OFF;
	void __iomem *sc_bk2f = gop->sc_base + SC_BK2F_OFF;
	const s16 *r2y = mso9385_gop_r2y(conn_state, mode);
	unsigned int id;

	gop->rgb332_loaded = false;
	gop->rgb332_pending = false;
	gop->hs_pipe = mso9385_gop_pipe_start(mode, r2y != NULL);

	/* Route all four GOP engines (GOP0..GOP3) to ODCLK ungated */
	riu_write(gop->clk_base, CLKGEN0_GOP01_CLK, 0x0000);
	riu_write(gop->clk_base, CLKGEN0_GOP23_CLK, 0x0000);
	riu_write(gop->clk_base, CLKGEN0_GOP_SRAM_CLK, 0x0000);
	riu_update_bits(gop->clk_base, CLKGEN0_GOP_GATE_7E, 0x0100, 0x0000);
	riu_update_bits(gop->clk_base, CLKGEN0_GOP_GATE_7F, 0x0004, 0x0000);

	for (id = 0; id < MSO9385_NUM_GOPS; id++)
		mso9385_gop_init_unit(gop, id, mode, r2y);

	/* Map MUX0=GOP0, MUX1=GOP1, MUX2=GOP2, MUX3=GOP3 */
	riu_write(gop0_0, GOP0_MUX_SEL, GOP0_MUX_DEFAULT);

	/* Enable GOP_MIXER SDR path */
	riu_update_bits(mixer, GOP_MIXER_CTRL11, 0x001f, 0x0000);
	riu_update_bits(mixer, GOP_MIXER_CTRL01, 0x0001, 0x0001);
	riu_update_bits(mixer, GOP_MIXER_CTRL10, 0x0001, 0x0001);

	/* Configure Scaler OP0 OSD blend & per-pixel new alpha mode */
	riu_update_bits(sc_bk00, SC_BK00_GOP_CTRL, 0xff00, 0x0000);
	riu_write(sc_bk2f, SC_BK2F_FRAME_COLOR_YUV, SC_BK2F_YUV_BLACK);
	riu_write(sc_bk2f, SC_BK2F_FRAME_COLOR_EN, 0x0000);
	/* Keep MUX0..MUX3 mode bits; planes toggle their enable bits */
	riu_write(sc_bk2f, SC_BK2F_GOP_MUX0, 0x8280);
	riu_write(sc_bk2f, SC_BK2F_GOP_MUX1, 0x8684);
	riu_write(sc_bk10, SC_BK10_GOP_MODE1,
		  SC_BK10_MODE1_MUX0 | SC_BK10_MODE1_MUX1 |
		  SC_BK10_MODE1_MUX2 | SC_BK10_MODE1_MUX3);
	riu_write(sc_bk10, SC_BK10_OSD_BLEND, 0x01ff);
}

/* -------------------------------------------------------------------------
 * HDMI 2.0b Clock, Scaler VOP, PHY, SCDC, CSC & InfoFrame Programming
 * ------------------------------------------------------------------------- */

struct mso9385_csc_coeff {
	u16 ctrl;
	u16 c[9];
};

/*
 * RGB output uses the existing fixed GOP R2Y path and HDMITX range conversion.
 * YCC output gets its requested encoding at each GOP, before alpha blending.
 */
static const struct mso9385_csc_coeff csc_yuv_lim_to_rgb_full_709 = {
	.ctrl = 0x001b,
	.c = { 0x0731, 0x04ac, 0x0000,
	       0x1ddd, 0x04ac, 0x1f25,
	       0x0000, 0x04ac, 0x0879 },
};

static const struct mso9385_csc_coeff csc_yuv_lim_to_rgb_full_601 = {
	.ctrl = 0x001b,
	.c = { 0x0662, 0x04ac, 0x0000,
	       0x1cc0, 0x04ac, 0x1e6f,
	       0x0000, 0x04ac, 0x0812 },
};

static const struct mso9385_csc_coeff csc_yuv_lim_to_rgb_lim_709 = {
	.ctrl = 0x504b,
	.c = { 0x0565, 0x036d, 0x0000,
	       0x1e66, 0x036d, 0x1f5c,
	       0x0000, 0x036d, 0x065b },
};

static const struct mso9385_csc_coeff csc_yuv_lim_to_rgb_lim_601 = {
	.ctrl = 0x504b,
	.c = { 0x04cb, 0x036d, 0x0000,
	       0x1d8d, 0x036d, 0x1ed2,
	       0x0000, 0x036d, 0x0610 },
};

static void mso9385_hdmi_set_csc(struct mso9385_gop *gop,
				 const struct drm_connector_state *conn_state,
				 const struct drm_display_mode *mode)
{
	void __iomem *aud = gop->hdmitx_base + HDMITX_AUD_OFF;
	const struct mso9385_csc_coeff *m;
	enum hdmi_colorspace fmt = conn_state->hdmi.output_format;
	bool is_limited = conn_state->hdmi.is_limited_range;
	bool is_hd = (mode->vdisplay >= 720);
	unsigned int i;

	/* YUV 4:2:2 downsampler control */
	riu_update_bits(aud, HDMITX_AUD_YUV422, HDMITX_AUD_YUV422_EN,
			(fmt == HDMI_COLORSPACE_YUV422) ? HDMITX_AUD_YUV422_EN : 0);

	if (fmt != HDMI_COLORSPACE_RGB) {
		/* SC0 already outputs YCbCr 4:4:4; bypass HDMITx CSC */
		riu_update_bits(aud, HDMITX_AUD_CSC_CTRL, HDMITX_AUD_CSC_EN, 0);
		return;
	}

	if (is_limited)
		m = is_hd ? &csc_yuv_lim_to_rgb_lim_709 :
			    &csc_yuv_lim_to_rgb_lim_601;
	else
		m = is_hd ? &csc_yuv_lim_to_rgb_full_709 :
			    &csc_yuv_lim_to_rgb_full_601;

	riu_update_bits(aud, HDMITX_AUD_CSC_CTRL, 0x7fff, m->ctrl & ~HDMITX_AUD_CSC_EN);
	for (i = 0; i < 9; i++)
		riu_update_bits(aud, HDMITX_AUD_CSC_C11 + i, 0x1fff, m->c[i]);
	riu_update_bits(aud, HDMITX_AUD_CSC_CTRL, HDMITX_AUD_CSC_EN,
			HDMITX_AUD_CSC_EN);
}

static void mso9385_hdmi_set_tmds_on(struct mso9385_gop *gop, bool on)
{
	void __iomem *atop = gop->hdmitx_base + HDMITX_ATOP_OFF;
	void __iomem *hdcp = gop->hdmitx_base + HDMITX_HDCP_OFF;

	if (on) {
		riu_update_bits(atop, HDMITX_ATOP_RST, BIT(3), BIT(3));
		riu_update_bits(atop, HDMITX_ATOP_RST, BIT(3), 0);
		riu_update_bits(atop, HDMITX_ATOP_TMDS_39, 0x0fff, 0x0000);
		/* Preserve BIT(9) (0x0200) analog bandgap enable -> 0x0a00 */
		riu_update_bits(atop, HDMITX_ATOP_TMDS_2E, 0x0800, 0x0800);
		riu_update_bits(atop, HDMITX_ATOP_TMDS_2F, 0x0700, 0x0700);
		riu_update_bits(hdcp, HDMITX_HDCP_CTRL_05, BIT(0), BIT(0));
		msleep(10);
		riu_update_bits(hdcp, HDMITX_HDCP_CTRL_05, BIT(0), 0);
	} else {
		riu_update_bits(atop, HDMITX_ATOP_TMDS_39, 0x0fff, 0x0fff);
		riu_update_bits(atop, HDMITX_ATOP_TMDS_2E, 0x0800, 0x0000);
		riu_update_bits(atop, HDMITX_ATOP_TMDS_2F, 0x0700, 0x0000);
	}
}

static void mso9385_hdmi_set_video_mute(struct mso9385_gop *gop, bool mute)
{
	void __iomem *aud = gop->hdmitx_base + HDMITX_AUD_OFF;

	riu_update_bits(aud, HDMITX_AUD_VID_MUTE, HDMITX_AUD_MUTE_MASK,
			mute ? HDMITX_AUD_MUTE_MASK : 0);
}

static void mso9385_hdmi_init_lpll_4k(struct mso9385_gop *gop)
{
	void __iomem *lpll = gop->lpll_base;

	riu_update_bits(lpll, LPLL_REG_03, 0x0010, 0x0010);
	riu_update_bits(lpll, LPLL_REG_0D, 0x1000, 0x0000);
	riu_update_bits(lpll, LPLL_REG_0C, 0x0008, 0x0000);
	riu_update_bits(lpll, LPLL_REG_30, 0x0fff, 0x0288);
	riu_write(lpll, LPLL_REG_0F, 0x9999);
	riu_write(lpll, LPLL_REG_10, 0x1999);
	riu_update_bits(lpll, LPLL_REG_03, 0xff0f, 0x0002);
	riu_write(lpll, LPLL_REG_06, 0x0100);
	riu_write(lpll, LPLL_REG_07, 0x0000);
	riu_write(lpll, LPLL_REG_08, 0x0100);
	riu_write(lpll, LPLL_REG_09, 0x0000);
	riu_write(lpll, LPLL_REG_0A, 0x8000);
	riu_write(lpll, LPLL_REG_0B, 0x0000);
	riu_update_bits(lpll, LPLL_REG_31, 0xffff, 0x3050);
	riu_update_bits(lpll, LPLL_REG_0C, 0x0007, 0x0005);
	riu_update_bits(lpll, LPLL_REG_0D, 0x0004, 0x0000);
	riu_write(lpll, LPLL_REG_00, 0x0000);
	riu_update_bits(lpll, LPLL_REG_0D, 0x1000, 0x1000);
	riu_update_bits(lpll, LPLL_REG_0C, 0x0008, 0x0008);
	riu_update_bits(lpll, LPLL_REG_03, 0x0010, 0x0000);
}

/* Keep CTA alternate-rate intent beyond DRM's integer-kHz mode clock. */
struct mso9385_pixel_clock {
	u64 numerator;
	u32 denominator;
};

static struct mso9385_pixel_clock
mso9385_pixel_clock(const struct drm_display_mode *mode)
{
	struct mso9385_pixel_clock clock = {
		.numerator = (u64)mode->clock * 1000,
		.denominator = 1,
	};
	u64 nominal;
	u32 refresh;

	/* No tolerance-based correction of arbitrary/custom timings. */
	if (!drm_match_cea_mode(mode))
		return clock;
	refresh = drm_mode_vrefresh(mode);
	if (refresh % 6)
		return clock;
	nominal = (u64)mode->htotal * mode->vtotal * refresh;
	if (mode->flags & DRM_MODE_FLAG_INTERLACE)
		nominal /= 2;
	if (mode->flags & DRM_MODE_FLAG_DBLSCAN)
		nominal *= 2;
	if (mode->vscan > 1)
		nominal *= mode->vscan;
	if (mode->clock == DIV_ROUND_CLOSEST_ULL(nominal, 1001)) {
		clock.numerator = nominal * 1000;
		clock.denominator = 1001;
	}
	return clock;
}

static void mso9385_hdmi_program_clocks(struct mso9385_gop *gop,
					const struct drm_display_mode *mode,
					const struct drm_connector_state *conn_state,
					u32 *out_synth, u8 *out_div)
{
	struct mso9385_pixel_clock clock = mso9385_pixel_clock(mode);
	u64 pixel_hz = div64_u64(clock.numerator, clock.denominator);
	u64 tmds_numerator = clock.numerator;
	u32 tmds_denominator = clock.denominator;
	u64 tmds_hz;
	bool is_420 = (conn_state->hdmi.output_format == HDMI_COLORSPACE_YUV420);
	bool is_interlace = !!(mode->flags & DRM_MODE_FLAG_INTERLACE);
	bool is_dblclk = !!(mode->flags & DRM_MODE_FLAG_DBLCLK);
	/* HDMI YCbCr 4:2:2 transmits 8/10/12-bit at 1x pixel clock (no DC packing) */
	bool is_dc_10bit = (conn_state->hdmi.output_bpc == 10 &&
			    conn_state->hdmi.output_format != HDMI_COLORSPACE_YUV422);
	/*
	 * Hardware P2I (SC_BK6B) runs SC0/VOP at full progressive frame rate
	 * (2x field clock) while HDMITx outputs interlaced fields at 1x clock
	 * (or 2x pixel-repeated clock for 480i/576i DBLCLK).
	 */
	u64 sc_pixel_hz = is_interlace ? (pixel_hz * 2) : pixel_hz;
	u64 tx_pixel_hz = is_dblclk ? (pixel_hz * 2) : pixel_hz;
	bool is_4k = (sc_pixel_hz > 170000000ULL);
	u8 div;
	u32 synth, sc_synth;
	u16 odclk_val, reg0a_val, reg58_val, reg5a_val, div70_val;

	/* Apply repetition, subsampling and packing to the rational clock, not
	 * to the already rounded HDMI-helper character rate.
	 */
	if (is_dblclk)
		tmds_numerator *= 2;
	if (is_420)
		tmds_denominator *= 2;
	if (conn_state->hdmi.output_format != HDMI_COLORSPACE_YUV422) {
		tmds_numerator *= conn_state->hdmi.output_bpc;
		tmds_denominator *= 8;
	}
	tmds_hz = div64_u64(tmds_numerator, tmds_denominator);

	/*
	 * Choose ATOP post-divider so VCO synth stays in valid lock range:
	 *   synth = (1728 MHz << 19) / (tmds_hz << div)
	 * Matches utpa2k.ko HDMITxVideoAtopSetting across 25..594 MHz.
	 */
	if (tmds_hz <= 45000000ULL)
		div = 3;	/* 25..45 MHz  (480i/p, 576i/p, 640x480) */
	else if (tmds_hz <= 105000000ULL)
		div = 2;	/* 45..105 MHz (720p, 1080i, 1080p24..30) */
	else if (tmds_hz <= 340000000ULL)
		div = 1;	/* 105..340 MHz (1080p50/60, 4K24..30, 4K60 420) */
	else
		div = 0;	/* >340 MHz    (4K50/60 4:4:4) */

	if (clock.denominator != 1) {
		synth = DIV64_U64_ROUND_CLOSEST((1728000000ULL << 19) * tmds_denominator,
						tmds_numerator << div);
		sc_synth = DIV64_U64_ROUND_CLOSEST((1728000000ULL << 19) * clock.denominator,
						   clock.numerator * (is_interlace ? 2 : 1) *
						   (sc_pixel_hz > 340000000ULL ? 1 : 2));
	} else {
		synth = div64_u64(1728000000ULL << 19, tmds_hz << div);
		sc_synth = div64_u64(1728000000ULL << 19,
				     sc_pixel_hz > 340000000ULL ? sc_pixel_hz : sc_pixel_hz * 2);
	}

	/* Enable HDMITx clock in CLKGEN2 */
	riu_update_bits(gop->clk2_base, CLKGEN2_HDMITX_CLK, 0x000c, 0);

	/* Select SC0 ODCLK / REG_0A divider tier from progressive SC pixel rate */
	if (sc_pixel_hz <= 45000000ULL) {
		odclk_val = 0x0f10;
		reg0a_val = 0x000c;
	} else if (sc_pixel_hz <= 105000000ULL) {
		odclk_val = 0x070c;
		reg0a_val = 0x0008;
	} else if (sc_pixel_hz <= 170000000ULL) {
		odclk_val = 0x0308;
		reg0a_val = 0x0004;
	} else if (sc_pixel_hz <= 340000000ULL) {
		odclk_val = 0x0104;
		reg0a_val = 0x0008;
	} else {
		odclk_val = 0x0000;
		reg0a_val = 0x0004;
	}

	/* Select HDMITx / DAC_DIV tier from TX pixel clock */
	if (tx_pixel_hz <= 45000000ULL) {
		reg58_val = 0x000c;
		reg5a_val = 0x000c;
		div70_val = is_dc_10bit ? 0x0738 : 0x0c6c;
	} else if (tx_pixel_hz <= 105000000ULL) {
		reg58_val = 0x0008;
		reg5a_val = 0x000c;
		div70_val = is_dc_10bit ? 0x2334 : 0x2464;
	} else if (tx_pixel_hz <= 170000000ULL) {
		reg58_val = 0x0004;
		reg5a_val = 0x000c;
		div70_val = is_dc_10bit ? 0x7030 : 0x6060;
	} else if (tx_pixel_hz <= 340000000ULL) {
		reg58_val = 0x0008;
		reg5a_val = 0x0008;
		div70_val = 0x6060;
	} else {
		reg58_val = 0x0004;
		reg5a_val = 0x0004;
		div70_val = 0x6060;
	}

	riu_update_bits(gop->clk_base, CLKGEN0_ODCLK, 0x1f1f, odclk_val);
	riu_update_bits(gop->clk_base, CLKGEN0_ODCLK_420, 0x0001,
			(is_420 || is_interlace) ? 1 : 0);
	riu_update_bits(gop->clk_base, CLKGEN0_REG_0A, 0x001c, reg0a_val);
	riu_update_bits(gop->clk_base, CLKGEN0_TX_CLK_58, 0x1d0c, reg58_val);
	riu_update_bits(gop->clk_base, CLKGEN0_TX_CLK_5A, 0x001d, reg5a_val);
	riu_update_bits(gop->clk_base, CLKGEN0_TX_CLK_5B, 0x0100, 0x0000);
	riu_update_bits(gop->clk_base, CLKGEN0_SYNTH_55, 0x0100, 0x0000);
	riu_update_bits(gop->clk_base, CLKGEN0_TX_CLK_5D, 0x1100, 0x0000);
	riu_update_bits(gop->clk_base, CLKGEN0_TX_CLK_5E, 0x0001, 0x0000);

	if (is_4k) {
		mso9385_hdmi_init_lpll_4k(gop);

		riu_write(gop->sc_pll_base, SC_PLL_8C, sc_synth & 0xffff);
		riu_update_bits(gop->sc_pll_base, SC_PLL_8E, 0x00ff,
				(sc_synth >> 16) & 0xff);
		riu_write(gop->sc_pll_base, SC_PLL_70, 0x0071);
		riu_write(gop->sc_pll_base, SC_PLL_68, 0x0040);

		riu_write(gop->dac_pll_base, DAC_PLL_SYNTH_LO, synth & 0xffff);
		riu_update_bits(gop->dac_pll_base, DAC_PLL_SYNTH_HI, 0x00ff,
				(synth >> 16) & 0xff);
		riu_update_bits(gop->dac_pll_base, DAC_PLL_2C, 0xf003,
				is_dc_10bit ? 0x4001 : 0x5003);
	} else {
		/* SC pixel PLL and TMDS/DAC PLL have independent deep-color ratios. */
		u32 sc_div = sc_pixel_hz <= 45000000ULL ?
			(is_dc_10bit ? 0x26666666 : 0x19999999) :
			(is_dc_10bit ? 0x1bed61be : 0x253c8253);

		riu_write(gop->sc_pll_base, SC_PLL_20, sc_div & 0xffff);
		riu_write(gop->sc_pll_base, SC_PLL_22, sc_div >> 16);
		riu_write(gop->dac_pll_base, DAC_PLL_SYNTH_LO, synth & 0xffff);
		riu_update_bits(gop->dac_pll_base, DAC_PLL_SYNTH_HI, 0x00ff,
				(synth >> 16) & 0xff);
		riu_write(gop->dac_div_base, DAC_DIV_70, div70_val);
		riu_write(gop->dac_div_base, DAC_DIV_56, 0x0000);
		riu_update_bits(gop->dac_div_base, DAC_DIV_58, 0x000f, 0x0001);
		riu_update_bits(gop->dac_div_base, DAC_DIV_5C, 0x0ff0, 0x0000);
		riu_update_bits(gop->dac_div_base, DAC_DIV_5E, 0x00ff, 0x0000);
		riu_update_bits(gop->dac_pll_base, DAC_PLL_2C, 0xf003,
				is_dc_10bit ? 0x4001 : 0x5001);
	}

	*out_synth = synth;
	*out_div = div;
}

static void mso9385_sc_program_timing(struct mso9385_gop *gop,
				      const struct drm_display_mode *mode,
				      bool is_420)
{
	void __iomem *sc_bk0f = gop->sc_base + SC_BK0F_OFF;
	void __iomem *sc_bk10 = gop->sc_base + SC_BK10_OFF;
	void __iomem *sc_bk20 = gop->sc_base + SC_BK20_OFF;
	void __iomem *sc_bk6a = gop->sc_base + SC_BK6A_OFF;
	void __iomem *sc_bk6b = gop->sc_base + SC_BK6B_OFF;
	void __iomem *mixer = gop->gop_base + GOP_MIXER_OFF;
	bool is_4k = (mode->hdisplay > 1920 || mode->vdisplay > 1080);
	u16 hsync_len = mode->hsync_end - mode->hsync_start;
	u16 vsync_start = mode->vsync_start;
	/* SC_BK10[0x02] skips bit 11 (mask 0x17ff): bit 11 is stored in BIT(12) */
	u16 vsync_start_reg = (vsync_start & 0x07ff) |
			      ((vsync_start & BIT(11)) << 1);
	u16 vsync_end = mode->vsync_end;
	u16 hde_start = mode->htotal - mode->hsync_start;
	u16 hde_end = hde_start + mode->hdisplay - 1;
	u16 vde_start = 0;
	u16 vde_end = mode->vdisplay - 1;

	/* SC_BK10 VOP timing generator */
	riu_update_bits(sc_bk10, SC_BK10_VOP_1C, 0x0100, 0x0100);
	riu_write(sc_bk10, SC_BK10_VOP_CTRL, 0x8c00);
	riu_write(sc_bk10, SC_BK10_HSYNC_END, hsync_len - 1);
	riu_write(sc_bk10, SC_BK10_VSYNC_START, vsync_start_reg);
	riu_write(sc_bk10, SC_BK10_VSYNC_END, vsync_end - 1);
	riu_write(sc_bk10, SC_BK10_HDE_START, hde_start);
	riu_write(sc_bk10, SC_BK10_HDE_END, hde_end);
	riu_write(sc_bk10, SC_BK10_VDE_START, vde_start);
	riu_write(sc_bk10, SC_BK10_VDE_END, vde_end);
	riu_write(sc_bk10, SC_BK10_HDISP_START, hde_start);
	riu_write(sc_bk10, SC_BK10_HDISP_END, hde_end);
	riu_write(sc_bk10, SC_BK10_VDISP_START, vde_start);
	riu_update_bits(sc_bk10, SC_BK10_VDISP_END, 0x0fff, vde_end);
	riu_write(sc_bk10, SC_BK10_HTOTAL, mode->htotal - 1);
	riu_write(sc_bk10, SC_BK10_VTOTAL, mode->vtotal - 1);
	riu_write(sc_bk10, SC_BK10_HTOTAL_COPY, mode->htotal - 1);
	riu_write(sc_bk10, SC_BK10_VOP_5D, is_4k ? 0x1d2a : 0x1218);

	/* SC_BK0F / SC_BK20 / SC_BK6A / SC_BK6B output pipeline */
	riu_update_bits(sc_bk0f, SC_BK0F_CTRL_57, 0x0800, 0x0800);
	riu_write(sc_bk20, SC_BK20_REG_20, 0x0400);
	riu_update_bits(sc_bk20, SC_BK20_REG_1F, 0x00ff, 0x00d2);
	riu_write(sc_bk20, SC_BK20_REG_19, 0x30f8);

	if (is_4k) {
		riu_update_bits(sc_bk20, SC_BK20_REG_21, 0x0fff, 0x0023);
		riu_update_bits(sc_bk20, SC_BK20_REG_22, 0x0fff, 0x001e);
		riu_update_bits(sc_bk20, SC_BK20_REG_1A, 0x0fff, 0x0025);
		riu_update_bits(sc_bk20, SC_BK20_REG_1B, 0x0fff, 0x0027);
		riu_update_bits(sc_bk6a, SC_BK6A_REG_20, 0x0039, 0x0011);
		riu_update_bits(sc_bk6a, SC_BK6A_REG_05, 0x1fff, mode->hdisplay);
	} else {
		riu_update_bits(sc_bk20, SC_BK20_REG_21, 0x0fff, 0x0008);
		riu_update_bits(sc_bk20, SC_BK20_REG_22, 0x0fff, 0x0005);
		riu_update_bits(sc_bk20, SC_BK20_REG_1A, 0x0fff, 0x0013);
		riu_update_bits(sc_bk20, SC_BK20_REG_1B, 0x0fff, 0x0015);
		riu_update_bits(sc_bk6a, SC_BK6A_REG_20, 0x0039, 0x0000);
	}

	riu_update_bits(sc_bk6b, SC_BK6B_REG_01, 0x001f,
			(mode->flags & DRM_MODE_FLAG_INTERLACE) ? 0x001b :
			(is_420 ? 0x0019 : 0x0010));
	riu_update_bits(sc_bk6b, SC_BK6B_REG_20, 0x0013,
			(mode->flags & DRM_MODE_FLAG_INTERLACE) ? 0x0013 : 0x0000);

	/* Update GOP4G active output dimensions */
	riu_write(mixer, GOP4G_ACTIVE_H, BIT(15) | (mode->hdisplay & 0x1fff));
	riu_write(mixer, GOP4G_ACTIVE_V, mode->vdisplay & 0x1fff);
}

/* Configure both ends while TMDS is off. Never address 0x54 on a legacy sink. */
static int mso9385_hdmi_set_scdc(struct mso9385_gop *gop, bool high)
{
	struct drm_connector *connector = &gop->connector;
	void __iomem *atop = gop->hdmitx_base + HDMITX_ATOP_OFF;
	void __iomem *misc = gop->hdmitx_base + HDMITX_MISC_OFF;
	u8 config = high ? SCDC_TMDS_BIT_CLOCK_RATIO_BY_40 | SCDC_SCRAMBLING_ENABLE : 0;
	int ret;

	riu_update_bits(atop, HDMITX_ATOP_CLK_RATIO, HDMITX_ATOP_RATIO_1_40,
			high ? HDMITX_ATOP_RATIO_1_40 : 0);
	riu_update_bits(misc, HDMITX_MISC_SCRAMBLE, HDMITX_MISC_SCRAMBLE_EN,
			high ? HDMITX_MISC_SCRAMBLE_EN : 0);
	if (!connector->display_info.hdmi.scdc.supported)
		return high ? -EINVAL : 0;

	ret = drm_scdc_writeb(connector->ddc, SCDC_TMDS_CONFIG, config);
	if (!ret)
		usleep_range(1000, 2000);
	return ret;
}

static void mso9385_hdmi_program_tx(struct mso9385_gop *gop,
				    const struct drm_display_mode *mode,
				    const struct drm_connector_state *conn_state,
				    u32 synth, u8 div)
{
	void __iomem *misc = gop->hdmitx_base + HDMITX_MISC_OFF;
	void __iomem *pkt = gop->hdmitx_base + HDMITX_PKT_OFF;
	void __iomem *aud = gop->hdmitx_base + HDMITX_AUD_OFF;
	void __iomem *atop = gop->hdmitx_base + HDMITX_ATOP_OFF;
	const struct drm_display_info *info = &gop->connector.display_info;
	bool is_hdmi = gop->connector.edid_blob_ptr ? info->is_hdmi : true;
	bool is_420 = (conn_state->hdmi.output_format == HDMI_COLORSPACE_YUV420);
	bool is_interlace = !!(mode->flags & DRM_MODE_FLAG_INTERLACE);
	bool is_dblclk = !!(mode->flags & DRM_MODE_FLAG_DBLCLK);
	bool is_dc_10bit = (conn_state->hdmi.output_bpc == 10 &&
			    conn_state->hdmi.output_format != HDMI_COLORSPACE_YUV422);
	u64 tmds_hz = conn_state->hdmi.tmds_char_rate;
	u16 h_mul = is_dblclk ? 2 : 1;
	u16 hdisplay = mode->hdisplay * h_mul;
	u16 hfp = (mode->hsync_start - mode->hdisplay) * h_mul;
	u16 hsync = (mode->hsync_end - mode->hsync_start) * h_mul;
	u16 hblank = (mode->htotal - mode->hdisplay) * h_mul;
	u16 vdisplay = is_interlace ? (mode->vdisplay / 2) : mode->vdisplay;
	u16 vfp = is_interlace ? ((mode->vsync_start - mode->vdisplay) / 2) :
				 (mode->vsync_start - mode->vdisplay);
	u16 vsync = is_interlace ? ((mode->vsync_end - mode->vsync_start) / 2) :
				   (mode->vsync_end - mode->vsync_start);
	u16 vblank = is_interlace ? ((mode->vtotal - mode->vdisplay) / 2) :
				    (mode->vtotal - mode->vdisplay);
	u16 h_shift = is_420 ? 2 : 1;
	u16 sync_pol;

	if (!tmds_hz)
		tmds_hz = is_420 ? ((u64)mode->clock * 500ULL) :
				   ((u64)mode->clock * 1000ULL * h_mul);

	/* 4:2:0 and interlaced (P2I) output path switches */
	riu_update_bits(aud, HDMITX_AUD_FMT_CTRL, 0x017f,
			is_interlace ? 0x005f : 0x004e);
	riu_update_bits(aud, HDMITX_AUD_YUV422, BIT(14), 0);
	riu_update_bits(misc, HDMITX_MISC_420_CTRL, HDMITX_MISC_420_EN,
			is_420 ? HDMITX_MISC_420_EN : 0);
	riu_update_bits(aud, HDMITX_AUD_VID_MUTE, HDMITX_AUD_INTERLACE,
			is_interlace ? HDMITX_AUD_INTERLACE : 0);

	/* Sync polarities (active-low bits in HDMITX_AUD_SYNC_POL) */
	sync_pol = 0x8001;
	if (mode->flags & DRM_MODE_FLAG_NHSYNC)
		sync_pol |= BIT(1);
	if (mode->flags & DRM_MODE_FLAG_NVSYNC)
		sync_pol |= BIT(2);
	riu_update_bits(aud, HDMITX_AUD_SYNC_POL, 0x8007, sync_pol);
	riu_update_bits(aud, HDMITX_AUD_CTRL_39, 0x00ff,
			is_dblclk ? 0x008b : 0x00ac);

	/* HDMI / DVI mode and Deep Color (8-bit vs 10-bit) */
	riu_update_bits(pkt, HDMITX_PKT_MODE, 0x00ff,
			(is_hdmi ? HDMITX_PKT_MODE_HDMI : HDMITX_PKT_MODE_DVI) |
			(is_dc_10bit ? HDMITX_PKT_DC_10BIT : HDMITX_PKT_DC_8BIT));
	riu_update_bits(pkt, HDMITX_PKT_EN, HDMITX_PKT_EN_MASTER,
			is_hdmi ? HDMITX_PKT_EN_MASTER : 0);

	/* HDMITx ATOP PLL synth & divider */
	riu_update_bits(atop, HDMITX_ATOP_CTRL_10, 0xcc0c, 0x0000);
	riu_update_bits(atop, HDMITX_ATOP_DIV_15, 0x7000, (u16)div << 12);
	riu_write(atop, HDMITX_ATOP_SYNTH_LO, synth & 0xffff);
	riu_update_bits(atop, HDMITX_ATOP_SYNTH_HI, 0x0fff, (synth >> 16) & 0x0fff);
	riu_update_bits(atop, HDMITX_ATOP_CTRL_79, 0x1003, 0x0000);
	riu_update_bits(atop, HDMITX_ATOP_CTRL_26, 0x0100, 0x0000);
	riu_update_bits(atop, HDMITX_ATOP_DRV_38, 0x0003, div);
	riu_update_bits(atop, HDMITX_ATOP_DIV_44, 0x3000, (u16)div << 12);
	riu_update_bits(atop, HDMITX_ATOP_DRV_3C, 0x3000, is_dc_10bit ? 0x1000 : 0x0000);

	/* Clear pre-emphasis overrides */
	riu_update_bits(atop, HDMITX_ATOP_DRV_35, 0x003f, 0x0000);
	riu_update_bits(atop, HDMITX_ATOP_DRV_36, 0x003f, 0x0000);
	riu_update_bits(atop, HDMITX_ATOP_DRV_37, 0x003f, 0x0000);

	/* Program HDMITx internal HV timing counters */
	riu_write(aud, HDMITX_AUD_VSYNC_W, vsync);
	riu_write(aud, HDMITX_AUD_VFP, vfp);
	riu_write(aud, HDMITX_AUD_VBP_06, 0);
	riu_write(aud, HDMITX_AUD_HSYNC_W, is_420 ? (hsync / 2) : hsync);
	riu_write(aud, HDMITX_AUD_HFP, is_420 ? (hfp / 2) : hfp);

	riu_write(aud, HDMITX_AUD_HACT_H, (hdisplay >> h_shift) - 1);
	riu_write(aud, HDMITX_AUD_HBLK_H, (hblank >> h_shift) - 1);
	riu_write(aud, HDMITX_AUD_HFP_H, (hfp >> h_shift) - 1);
	riu_write(aud, HDMITX_AUD_HSYNC_H, (hsync >> h_shift) - 1);
	riu_write(aud, HDMITX_AUD_VACT, vdisplay - 1);
	riu_write(aud, HDMITX_AUD_VBLK, vblank - 1);
	riu_write(aud, HDMITX_AUD_VFP_M1, vfp ? (vfp - 1) : 0);
	riu_write(aud, HDMITX_AUD_VSYNC_M1, vsync ? (vsync - 1) : 0);

	/* TMDS analog drive current / termination per HDMI rate tier */
	if (tmds_hz <= 149000000ULL) {
		riu_update_bits(atop, HDMITX_ATOP_DRV_30, 0x3f3f, 0x1214);
		riu_update_bits(atop, HDMITX_ATOP_DRV_31, 0x3f3f, 0x1212);
		riu_update_bits(atop, HDMITX_ATOP_DRV_3A, 0x0f00, 0x0f00);
		riu_update_bits(atop, HDMITX_ATOP_TMDS_39, 0xf000, 0x8000);
		riu_update_bits(atop, HDMITX_ATOP_DRV_32, 0x3f00, 0x0400);
		riu_update_bits(atop, HDMITX_ATOP_DRV_33, 0x3f3f, 0x0404);
		riu_update_bits(atop, HDMITX_ATOP_DRV_41, 0xff00, 0x0000);
		riu_update_bits(atop, HDMITX_ATOP_DRV_42, 0xffff, 0x0000);
		riu_update_bits(atop, HDMITX_ATOP_PREEMP_6C, 0x0004, 0x0000);
		riu_update_bits(atop, HDMITX_ATOP_PREEMP_6D, 0x0004, 0x0000);
		riu_update_bits(atop, HDMITX_ATOP_PREEMP_6E, 0x0004, 0x0000);
		riu_update_bits(atop, HDMITX_ATOP_PREEMP_6F, 0x0004, 0x0000);
	} else if (tmds_hz <= MSO9385_HDMI_SCDC_RATE) {
		riu_update_bits(atop, HDMITX_ATOP_DRV_30, 0x3f3f, 0x3814);
		riu_update_bits(atop, HDMITX_ATOP_DRV_31, 0x3f3f, 0x3838);
		riu_update_bits(atop, HDMITX_ATOP_DRV_3A, 0x0f00, 0x0800);
		riu_update_bits(atop, HDMITX_ATOP_TMDS_39, 0xf000, 0xf000);
		riu_update_bits(atop, HDMITX_ATOP_DRV_32, 0x3f00, 0x0000);
		riu_update_bits(atop, HDMITX_ATOP_DRV_33, 0x3f3f, 0x0000);
		riu_update_bits(atop, HDMITX_ATOP_DRV_41, 0xff00, 0x4400);
		riu_update_bits(atop, HDMITX_ATOP_DRV_42, 0xffff, 0x4444);
		riu_update_bits(atop, HDMITX_ATOP_PREEMP_6C, 0x0004, 0x0000);
		riu_update_bits(atop, HDMITX_ATOP_PREEMP_6D, 0x0004, 0x0000);
		riu_update_bits(atop, HDMITX_ATOP_PREEMP_6E, 0x0004, 0x0000);
		riu_update_bits(atop, HDMITX_ATOP_PREEMP_6F, 0x0004, 0x0000);
	} else {
		/* HDMI 2.0b >340 MHz (4K50/60 4:4:4) strong drive & pre-emphasis */
		riu_update_bits(atop, HDMITX_ATOP_DRV_30, 0x3f3f, 0x3c28);
		riu_update_bits(atop, HDMITX_ATOP_DRV_31, 0x3f3f, 0x3c3c);
		riu_update_bits(atop, HDMITX_ATOP_DRV_3A, 0x0f00, 0x0800);
		riu_update_bits(atop, HDMITX_ATOP_TMDS_39, 0xf000, 0xf000);
		riu_update_bits(atop, HDMITX_ATOP_DRV_32, 0x3f00, 0x0000);
		riu_update_bits(atop, HDMITX_ATOP_DRV_33, 0x3f3f, 0x0000);
		riu_update_bits(atop, HDMITX_ATOP_DRV_41, 0xff00, 0x0000);
		riu_update_bits(atop, HDMITX_ATOP_DRV_42, 0xffff, 0x0000);
		riu_update_bits(atop, HDMITX_ATOP_PREEMP_6C, 0x0004, 0x0004);
		riu_update_bits(atop, HDMITX_ATOP_PREEMP_6D, 0x0004, 0x0004);
		riu_update_bits(atop, HDMITX_ATOP_PREEMP_6E, 0x0004, 0x0004);
		riu_update_bits(atop, HDMITX_ATOP_PREEMP_6F, 0x0004, 0x0000);
	}

	/* Color Space Conversion (YUV444/422/420 bypass vs YUV->RGB matrix) */
	mso9385_hdmi_set_csc(gop, conn_state, mode);

	/* Soft-reset HDMITx packet FIFO, ATOP synth, video path & top FIFO */
	riu_update_bits(pkt, HDMITX_PKT_MODE, HDMITX_PKT_FIFO_RST, HDMITX_PKT_FIFO_RST);
	riu_update_bits(pkt, HDMITX_PKT_MODE, HDMITX_PKT_FIFO_RST, 0);
	riu_update_bits(atop, HDMITX_ATOP_RST, BIT(3), BIT(3));
	riu_update_bits(atop, HDMITX_ATOP_RST, BIT(3), 0);
	riu_update_bits(aud, HDMITX_AUD_SYNC_POL, BIT(4), 0);
	riu_update_bits(aud, HDMITX_AUD_SYNC_POL, BIT(4), BIT(4));
	riu_update_bits(misc, HDMITX_MISC_RST, BIT(4), BIT(4));
	riu_update_bits(misc, HDMITX_MISC_RST, BIT(4), 0);
}

/* -------------------------------------------------------------------------
 * Boot Mode Readback (Fallback when sink has no EDID)
 * ------------------------------------------------------------------------- */

static void mso9385_gop_read_boot_mode(struct mso9385_gop *gop)
{
	void __iomem *sc_bk10 = gop->sc_base + SC_BK10_OFF;
	struct drm_display_mode *m = &gop->boot_mode;
	u16 hde_start, hde_end, vde_start, vde_end;
	u32 width, height, htotal, vtotal;

	hde_start = riu_read(sc_bk10, SC_BK10_HDE_START);
	hde_end = riu_read(sc_bk10, SC_BK10_HDE_END);
	vde_start = riu_read(sc_bk10, SC_BK10_VDE_START);
	vde_end = riu_read(sc_bk10, SC_BK10_VDE_END);
	htotal = riu_read(sc_bk10, SC_BK10_HTOTAL) + 1;
	vtotal = riu_read(sc_bk10, SC_BK10_VTOTAL) + 1;

	width = (hde_end > hde_start) ? (hde_end - hde_start + 1) : 0;
	height = (vde_end > vde_start) ? (vde_end - vde_start + 1) : 0;

	if (width < 640 || width > 4096 || height < 480 || height > 2160 ||
	    htotal <= width || htotal > 5600 || vtotal <= height || vtotal > 2300) {
		hde_start = 260;
		width = 1280;
		height = 720;
		htotal = 1980;
		vtotal = 750;
	}

	memset(m, 0, sizeof(*m));
	m->hdisplay = width;
	m->vdisplay = height;
	m->htotal = htotal;
	m->vtotal = vtotal;
	m->flags = DRM_MODE_FLAG_PHSYNC | DRM_MODE_FLAG_PVSYNC;
	m->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;

	if (width == 1280 && height == 720 && htotal == 1980 && vtotal == 750) {
		m->clock = 74250;
		m->hsync_start = 1720;
		m->hsync_end = 1760;
		m->vsync_start = 725;
		m->vsync_end = 730;
	} else if (width == 1280 && height == 720 && htotal == 1650 && vtotal == 750) {
		m->clock = 74250;
		m->hsync_start = 1390;
		m->hsync_end = 1430;
		m->vsync_start = 725;
		m->vsync_end = 730;
	} else if (width == 1920 && height == 1080 && htotal == 2640 && vtotal == 1125) {
		m->clock = 148500;
		m->hsync_start = 2448;
		m->hsync_end = 2492;
		m->vsync_start = 1084;
		m->vsync_end = 1089;
	} else if (width == 1920 && height == 1080 && htotal == 2200 && vtotal == 1125) {
		m->clock = 148500;
		m->hsync_start = 2008;
		m->hsync_end = 2052;
		m->vsync_start = 1084;
		m->vsync_end = 1089;
	} else {
		m->clock = DIV_ROUND_CLOSEST(htotal * vtotal * 50, 1000);
		m->hsync_start = width + (htotal - width) / 3;
		m->hsync_end = min_t(u32, m->hsync_start + 40, htotal - 1);
		m->vsync_start = height + 4;
		m->vsync_end = min_t(u32, m->vsync_start + 5, vtotal - 1);
	}

	drm_mode_set_name(m);
	gop->hs_pipe = mso9385_gop_pipe_start(m, false);

	dev_info(gop->drm.dev,
		 "boot HDMI mode %ux%u@%uHz (htotal=%u vtotal=%u hde_start=%u hs_pipe=%u)\n",
		 m->hdisplay, m->vdisplay, drm_mode_vrefresh(m),
		 m->htotal, m->vtotal, hde_start, gop->hs_pipe);
}

/* -------------------------------------------------------------------------
 * V0 Hardware Video Plane (MVOP Main -> IPMUX -> XC FBL -> SC_BK2F)
 * ------------------------------------------------------------------------- */

static int mso9385_v0_calc_timing(const struct drm_display_mode *mode,
				  u16 fetch_w, u16 src_h,
				  u16 dst_y, u16 dst_h,
				  u16 *out_htotal, u16 *out_vtotal,
				  u16 *out_vimg, u32 *out_synth)
{
	struct mso9385_pixel_clock clock = mso9385_pixel_clock(mode);
	u64 sc_pixel_hz = div64_u64(clock.numerator *
				   ((mode->flags & DRM_MODE_FLAG_INTERLACE) ? 2 : 1),
				   clock.denominator);
	u64 out_frame_pix = (u64)mode->htotal * mode->vtotal;
	u64 mvop_pix_hz, syn;
	u32 vtotal, htotal, vimg;

	if (!sc_pixel_hz || !out_frame_pix || !dst_h)
		return -EINVAL;

	/*
	 * In Frame-Buffer-Less (FBL) mode MVOP streams directly into SC0/OP
	 * without a DRAM framebuffer, so MVOP's src_h active lines must match
	 * the wall-clock duration of the dst_h active output lines.
	 */
	vtotal = DIV_ROUND_CLOSEST((u32)mode->vtotal * src_h, dst_h);
	if (vtotal < src_h + 16)
		vtotal = src_h + 16;
	if (vtotal > 4095)
		return -EINVAL;

	htotal = ALIGN(fetch_w + 160, 16);
	if (fetch_w == 1920 && htotal < 2200)
		htotal = 2200;
	if (htotal > 4095)
		return -EINVAL;

	mvop_pix_hz = div64_u64((u64)htotal * vtotal * sc_pixel_hz,
				out_frame_pix);
	/* Single-pixel MVOP synth (432 MHz base) locks up to 216 MHz */
	if (!mvop_pix_hz || mvop_pix_hz > 216000000ULL)
		return -EINVAL;

	/* Compute from the same rational cadence as SC/TX, without truncating
	 * the intermediate MVOP pixel rate to integral Hz.
	 */
	if (clock.denominator == 1)
		syn = div64_u64(432000000ULL << 27, mvop_pix_hz);
	else
		syn = mul_u64_u64_div_u64(432000000ULL << 27,
					 out_frame_pix * clock.denominator,
					 (u64)htotal * vtotal * clock.numerator *
					 ((mode->flags & DRM_MODE_FLAG_INTERLACE) ? 2 : 1));
	if (syn < 0x10000000ULL || syn > U32_MAX)
		return -EINVAL;

	if (dst_y == 0 && dst_h == mode->vdisplay) {
		vimg = (vtotal - src_h) + 1;
	} else {
		u32 out_vblank = mode->vtotal - mode->vdisplay;

		vimg = ((out_vblank + dst_y) * src_h) / dst_h + 1;
		if (vimg + src_h > vtotal)
			vimg = max_t(u32, 1, vtotal - src_h);
	}

	if (out_htotal)
		*out_htotal = htotal;
	if (out_vtotal)
		*out_vtotal = vtotal;
	if (out_vimg)
		*out_vimg = vimg;
	if (out_synth)
		*out_synth = (u32)syn;

	return 0;
}

static void mso9385_v0_disable_hw(struct mso9385_gop *gop)
{
	void __iomem *sc_bk00 = gop->sc_base + SC_BK00_OFF;
	void __iomem *sc_bk01 = gop->sc_base + SC_BK01_OFF;
	void __iomem *sc_bk02 = gop->sc_base + SC_BK02_OFF;
	void __iomem *sc_bk0f = gop->sc_base + SC_BK0F_OFF;
	void __iomem *sc_bk10 = gop->sc_base + SC_BK10_OFF;
	void __iomem *sc_bk20 = gop->sc_base + SC_BK20_OFF;
	void __iomem *sc_bk23 = gop->sc_base + SC_BK23_OFF;
	void __iomem *sc_bk2f = gop->sc_base + SC_BK2F_OFF;
	u16 hde_start, hde_end, vde_start, vde_end;

	if (!gop->has_mvop)
		return;

	/* Blank SC0 main video window before stopping MVOP DMA */
	riu_update_bits(sc_bk2f, SC_BK2F_FRAME_COLOR_EN,
			SC_BK2F_MAIN_BLACK | SC_BK2F_FRAME_COLOR_ON,
			SC_BK2F_MAIN_BLACK | SC_BK2F_FRAME_COLOR_ON);
	riu_update_bits(sc_bk20, SC_BK20_MAIN_WIN_CTRL,
			SC_BK20_MAIN_WIN_EN, 0);
	riu_update_bits(sc_bk01, SC_BK01_INPUT_SRC,
			SC_BK01_DISABLE_IN, SC_BK01_DISABLE_IN);
	riu_update_bits(sc_bk02, SC_BK02_HANDSHAKE, SC_BK02_HS_MASK, 0);
	riu_write(sc_bk02, SC_BK02_HSD_HI, 0);
	riu_write(sc_bk02, SC_BK02_VSD_HI, 0);
	riu_write(sc_bk02, SC_BK02_VSD_IN_LINE, 0);
	riu_write(sc_bk02, SC_BK02_VSD_OUT_LINE, 0);
	riu_update_bits(sc_bk23, SC_BK23_HSP_HI, 0x01ff, 0);
	riu_update_bits(sc_bk23, SC_BK23_VSP_HI, 0x01ff, 0);

	/* Restore full-panel SC_BK10/0F display window */
	hde_start = riu_read(sc_bk10, SC_BK10_HDE_START);
	hde_end = riu_read(sc_bk10, SC_BK10_HDE_END);
	vde_start = riu_read(sc_bk10, SC_BK10_VDE_START);
	vde_end = riu_read(sc_bk10, SC_BK10_VDE_END);
	riu_write(sc_bk10, SC_BK10_HDISP_START, hde_start);
	riu_write(sc_bk10, SC_BK10_HDISP_END, hde_end);
	riu_write(sc_bk10, SC_BK10_VDISP_START, vde_start);
	riu_write(sc_bk10, SC_BK10_VDISP_END, vde_end & 0x0fff);
	riu_write(sc_bk0f, SC_BK0F_HDISP_START, hde_start);
	riu_write(sc_bk0f, SC_BK0F_HDISP_END, hde_end);
	riu_write(sc_bk0f, SC_BK0F_VDISP_START, vde_start);
	riu_write(sc_bk0f, SC_BK0F_VDISP_END, vde_end & 0x0fff);
	riu_update_bits(sc_bk00, SC_BK00_DBUF_TRIG,
			SC_BK00_DBUF_LOAD, SC_BK00_DBUF_LOAD);
	riu_update_bits(sc_bk00, SC_BK00_DBUF_TRIG, SC_BK00_DBUF_LOAD, 0);

	/* Stop MVOP engine and gate CLK_DC0 */
	if (!(riu_read(gop->clk_base, CLKGEN0_MVOP_DC0) & CLKGEN0_DC0_GATE)) {
		riu_update_bits(gop->mvop_base, MVOP_DC_CTRL,
				MVOP_DC_MUTE | MVOP_DC_MIU_MASK,
				MVOP_DC_MUTE | MVOP_DC_MIU_MASK);
		riu_update_bits(gop->mvop_base, MVOP_CTRL, MVOP_CTRL_EN, 0);
		riu_update_bits(gop->mvop_base, MVOP_XC_SYNC,
				MVOP_XC_SYNC_HS | MVOP_XC_SYNC_TIMING, 0);
		riu_write(gop->mvop_base, MVOP_LOAD_REG, MVOP_LOAD_PULSE);
		riu_write(gop->mvop_base, MVOP_LOAD_REG, 0);
		riu_write(gop->mvop_base, MVOP_LOAD_REG, MVOP_LOAD_FORCE);
		riu_write(gop->mvop_base, MVOP_LOAD_REG, 0);
	}
	riu_update_bits(gop->clk_base, CLKGEN0_MVOP_DC0,
			CLKGEN0_DC0_GATE, CLKGEN0_DC0_GATE);

	gop->v0.active = false;
}

/*
 * Cr,Y,Cb -> limited-range Cr,Y,Cb, signed Q10. These compose the BT.601,
 * BT.709 and BT.2020 non-constant-luminance matrices, not a gamut transform.
 * Full-range entries normalize the 8-bit MVOP input's 0..255 code range.
 * SC02's vendor input CSC supplies the input/output 128/16/128 offsets.
 * Keep identical limited-range domains in bypass, preserving existing modes.
 */
static const s16 mso9385_v0_csc[3][3][2][9] = {
	{ /* output BT.601 */
		{
			{ 1024, 0, 0, 0, 1024, 0, 0, 0, 1024 },
			{ 900, 0, 0, 0, 879, 0, 0, 0, 900 },
		}, {
			{ 1007, 0, -74, 196, 1024, 102, -113, 0, 1014 },
			{ 885, 0, -65, 172, 879, 89, -100, 0, 890 },
		}, {
			{ 1000, 0, -86, 106, 1024, 118, -61, 0, 1019 },
			{ 878, 0, -76, 93, 879, 104, -54, 0, 895 },
		},
	}, { /* output BT.709 */
		{
			{ 1050, 0, 77, -213, 1024, -118, 117, 0, 1043 },
			{ 922, 0, 68, -187, 879, -104, 103, 0, 916 },
		}, {
			{ 1024, 0, 0, 0, 1024, 0, 0, 0, 1024 },
			{ 900, 0, 0, 0, 879, 0, 0, 0, 900 },
		}, {
			{ 1021, 0, -12, -95, 1024, 18, 52, 0, 1028 },
			{ 897, 0, -10, -84, 879, 16, 46, 0, 903 },
		},
	}, { /* output BT.2020 */
		{
			{ 1054, 0, 89, -116, 1024, -128, 63, 0, 1034 },
			{ 926, 0, 78, -102, 879, -113, 55, 0, 909 },
		}, {
			{ 1027, 0, 12, 96, 1024, -17, -52, 0, 1019 },
			{ 902, 0, 10, 85, 879, -15, -46, 0, 895 },
		}, {
			{ 1024, 0, 0, 0, 1024, 0, 0, 0, 1024 },
			{ 900, 0, 0, 0, 879, 0, 0, 0, 900 },
		},
	},
};

static void mso9385_v0_set_color(struct mso9385_gop *gop,
				 const struct drm_plane_state *state,
				 const struct drm_display_mode *mode)
{
	struct mso9385_video_plane *v0 = &gop->v0;
	const s16 *output = mso9385_gop_r2y(gop->connector.state, mode);
	void __iomem *bank = gop->sc_base + SC_BK02_OFF;
	u8 target = mode->vdisplay < 720 ? DRM_COLOR_YCBCR_BT601 :
					       DRM_COLOR_YCBCR_BT709;
	u8 encoding = state->color_encoding, range = state->color_range;
	const s16 *matrix;
	u16 control = 0;
	unsigned int i;

	/* RGB output retains the HDMITx YCC domain selected by mode height. */
	if (output == mso9385_r2y_601)
		target = DRM_COLOR_YCBCR_BT601;
	else if (output == mso9385_r2y_709)
		target = DRM_COLOR_YCBCR_BT709;
	else if (output == mso9385_r2y_2020)
		target = DRM_COLOR_YCBCR_BT2020;

	if (v0->active && v0->cur_encoding == encoding && v0->cur_range == range &&
	    v0->cur_output_encoding == target)
		return;

	if (encoding != target || range == DRM_COLOR_YCBCR_FULL_RANGE) {
		matrix = mso9385_v0_csc[target][encoding][range];
		for (i = 0; i < 9; i++)
			riu_update_bits(bank, SC_BK02_INPUT_CSC_C11 + i,
					0x1fff, matrix[i] & 0x1fff);
		control = SC_BK02_INPUT_CSC_YCC;
		if (range == DRM_COLOR_YCBCR_LIMITED_RANGE)
			control |= SC_BK02_INPUT_CSC_Y16;
	}
	riu_update_bits(bank, SC_BK02_INPUT_CSC_CTRL, SC_BK02_INPUT_CSC_MASK, control);
	riu_update_bits(gop->sc_base + SC_BK00_OFF, SC_BK00_DBUF_TRIG,
			SC_BK00_DBUF_LOAD, SC_BK00_DBUF_LOAD);
	riu_update_bits(gop->sc_base + SC_BK00_OFF, SC_BK00_DBUF_TRIG,
			SC_BK00_DBUF_LOAD, 0);
	v0->cur_encoding = encoding;
	v0->cur_range = range;
	v0->cur_output_encoding = target;
}

static int mso9385_v0_atomic_check(struct drm_plane *plane,
				   struct drm_atomic_state *state)
{
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;
	const struct drm_display_mode *mode;
	struct drm_framebuffer *fb = new_state->fb;
	u32 src_w, src_h, dst_w, dst_h, fetch_w;
	u32 src_x, src_y, pitch;
	int ret;

	if (!new_state->crtc || !fb)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);
	if (WARN_ON(!crtc_state))
		return -EINVAL;

	/* SC_BK02 downscales up to 4x; SC_BK23 upscales up to 8x */
	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  DRM_PLANE_NO_SCALING / 8,
						  DRM_PLANE_NO_SCALING * 4,
						  true, true);
	if (ret || !new_state->visible)
		return ret;

	src_x = new_state->src.x1 >> 16;
	src_y = new_state->src.y1 >> 16;
	src_w = drm_rect_width(&new_state->src) >> 16;
	src_h = drm_rect_height(&new_state->src) >> 16;
	dst_w = drm_rect_width(&new_state->dst);
	dst_h = drm_rect_height(&new_state->dst);

	if (src_w < 16 || src_h < 16 || dst_w < 16 || dst_h < 16 || (dst_w & 1))
		return -EINVAL;

	pitch = fb->pitches[0];
	if ((pitch & 15) || (pitch >> 3) > 0x7ff)
		return -EINVAL;

	if (fb->format->format == DRM_FORMAT_NV12 ||
	    fb->format->format == DRM_FORMAT_NV21) {
		if (fb->pitches[1] != pitch)
			return -EINVAL;
		if ((src_y & 1) || (src_h & 1))
			return -EINVAL;
		if ((fb->offsets[0] & 7) || (fb->offsets[1] & 7))
			return -EINVAL;
	} else {
		if (fb->offsets[0] & 7)
			return -EINVAL;
	}

	/* Single-pixel MVOP fetch is limited to 1920 pixels wide */
	fetch_w = ALIGN(src_w + (src_x & 15), 16);
	if (fetch_w > 1920)
		return -EINVAL;

	mode = crtc_state->adjusted_mode.clock ?
	       &crtc_state->adjusted_mode : &crtc_state->mode;

	return mso9385_v0_calc_timing(mode, fetch_w, src_h,
				      new_state->dst.y1, dst_h,
				      NULL, NULL, NULL, NULL);
}

static void mso9385_v0_atomic_update(struct drm_plane *plane,
				     struct drm_atomic_state *state)
{
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);
	const struct drm_display_mode *mode = crtc_state->adjusted_mode.clock ?
					      &crtc_state->adjusted_mode :
					      &crtc_state->mode;
	struct mso9385_video_plane *v0 = to_mso9385_v0(plane);
	struct mso9385_gop *gop = v0->gop;
	struct drm_framebuffer *fb = new_state->fb;
	void __iomem *mvop = gop->mvop_base;
	void __iomem *sc_bk00 = gop->sc_base + SC_BK00_OFF;
	void __iomem *sc_bk01 = gop->sc_base + SC_BK01_OFF;
	void __iomem *sc_bk02 = gop->sc_base + SC_BK02_OFF;
	void __iomem *sc_bk0f = gop->sc_base + SC_BK0F_OFF;
	void __iomem *sc_bk10 = gop->sc_base + SC_BK10_OFF;
	void __iomem *sc_bk12 = gop->sc_base + SC_BK12_OFF;
	void __iomem *sc_bk20 = gop->sc_base + SC_BK20_OFF;
	void __iomem *sc_bk23 = gop->sc_base + SC_BK23_OFF;
	void __iomem *sc_bk2f = gop->sc_base + SC_BK2F_OFF;
	void __iomem *sc_bk50 = gop->sc_base + SC_BK50_OFF;
	dma_addr_t y_addr, uv_addr;
	u32 fourcc, pitch, pitch_words, pitch_px, synth = 0;
	u16 src_x, src_y, src_w, src_h, h_crop, fetch_w;
	u16 x1, y1, x2, y2, dst_w, dst_h;
	u16 htotal = 0, vtotal = 0, vimg = 0, vb_half, hs_vtt, hs_bot_vs;
	u16 hde_start, vde_start, eff_dst_w, h_after_hsd;
	u16 in_cfg, pat_bg;
	bool is_422, uv_swap;

	if (!fb || !new_state->visible) {
		mso9385_v0_disable_hw(gop);
		return;
	}

	fourcc = fb->format->format;
	is_422 = (fourcc == DRM_FORMAT_YUYV || fourcc == DRM_FORMAT_YVYU);
	uv_swap = (fourcc == DRM_FORMAT_NV21 || fourcc == DRM_FORMAT_YVYU);

	src_x = new_state->src.x1 >> 16;
	src_y = new_state->src.y1 >> 16;
	src_w = drm_rect_width(&new_state->src) >> 16;
	src_h = drm_rect_height(&new_state->src) >> 16;
	h_crop = src_x & 15;
	fetch_w = ALIGN(src_w + h_crop, 16);

	x1 = new_state->dst.x1;
	y1 = new_state->dst.y1;
	x2 = new_state->dst.x2;
	y2 = new_state->dst.y2;
	dst_w = x2 - x1;
	dst_h = y2 - y1;

	pitch = fb->pitches[0];
	pitch_words = pitch >> 3;
	pitch_px = is_422 ? (pitch >> 1) : pitch;

	if (is_422) {
		y_addr = drm_fb_dma_get_gem_obj(fb, 0)->dma_addr +
			 fb->offsets[0] + src_y * pitch +
			 ((src_x & ~15U) * 2);
		uv_addr = y_addr + 16;
	} else {
		y_addr = drm_fb_dma_get_gem_obj(fb, 0)->dma_addr +
			 fb->offsets[0] + src_y * pitch +
			 (src_x & ~15U);
		uv_addr = drm_fb_dma_get_gem_obj(fb, 1)->dma_addr +
			  fb->offsets[1] + (src_y / 2) * fb->pitches[1] +
			  (src_x & ~15U);
	}

	dma_wmb();
	mstar_flush_miu_pipe();
	mso9385_v0_set_color(gop, new_state, mode);

	/* Fast path: page flip with identical format and window geometry */
	if (v0->active &&
	    v0->cur_fourcc == fourcc &&
	    v0->cur_pitch == pitch &&
	    v0->cur_src_w == src_w && v0->cur_src_h == src_h &&
	    v0->cur_h_crop == h_crop &&
	    v0->cur_x1 == x1 && v0->cur_y1 == y1 &&
	    v0->cur_x2 == x2 && v0->cur_y2 == y2) {
		if (v0->cur_y_addr != y_addr || v0->cur_uv_addr != uv_addr) {
			u32 y_w = (u32)(y_addr >> 3);
			u32 uv_w = (u32)(uv_addr >> 3);

			riu_write(mvop, MVOP_Y_ADDR_LO, y_w & 0xffff);
			riu_write(mvop, MVOP_Y_ADDR_HI, (y_w >> 16) & 0x1fff);
			riu_write(mvop, MVOP_UV_ADDR_LO, uv_w & 0xffff);
			riu_write(mvop, MVOP_UV_ADDR_HI, (uv_w >> 16) & 0x1fff);
			riu_write(mvop, MVOP_LOAD_REG, MVOP_LOAD_PULSE);
			riu_write(mvop, MVOP_LOAD_REG, 0);
			v0->cur_y_addr = y_addr;
			v0->cur_uv_addr = uv_addr;
		}
		return;
	}

	if (mso9385_v0_calc_timing(mode, fetch_w, src_h, y1, dst_h,
				   &htotal, &vtotal, &vimg, &synth)) {
		mso9385_v0_disable_hw(gop);
		return;
	}

	/* 1. MVOP synth clock & IPMUX routing: MVOP Main -> IPMUX -> IDCLK2 -> SC0 FBL */
	riu_write(gop->clk_base, CLKGEN0_MVOP_SRAM, 0x0000);
	riu_update_bits(gop->clk_base, CLKGEN0_MVOP_DC0, 0x001f, CLKGEN0_DC0_SYNTH);
	riu_write(gop->clk_base, CLKGEN0_MVOP_SYNTH_LO, synth & 0xffff);
	riu_write(gop->clk_base, CLKGEN0_MVOP_SYNTH_HI, (synth >> 16) & 0xffff);
	riu_update_bits(gop->clk_base, CLKGEN0_MVOP_SYNTH_CTL,
			CLKGEN0_MVOP_SYNTH_UPD, CLKGEN0_MVOP_SYNTH_UPD);
	riu_update_bits(gop->clk_base, CLKGEN0_MVOP_SYNTH_CTL,
			CLKGEN0_MVOP_SYNTH_UPD, 0);
	riu_update_bits(gop->clk_base, CLKGEN0_SYNTH_55,
			CLKGEN0_IDCLK2_MASK, CLKGEN0_IDCLK2_MVOP);
	riu_update_bits(gop->clk_base, CLKGEN0_FICLK,
			CLKGEN0_FICLK_F2_MASK, 0x0000);
	riu_update_bits(gop->ipmux_base, IPMUX_MAIN_SEL,
			IPMUX_MAIN_MASK, IPMUX_MAIN_MVOP);

	/* 2. Configure MVOP Main in linear DRAM + XC TimingFromXC handshake mode */
	riu_update_bits(mvop, MVOP_CTRL, MVOP_CTRL_EN, 0);
	riu_write(mvop, MVOP_DC_CTRL, MVOP_DC_INIT | MVOP_DC_MIU_MASK);
	riu_update_bits(mvop, MVOP_INIT_3B, 0x10ff,
			MVOP_INIT_3B_DEF | MVOP_INIT_3B_HS);
	riu_update_bits(mvop, MVOP_RGB_FMT, 0x0300, 0x0000);
	riu_update_bits(mvop, MVOP_OUT_FMT, BIT(8), 0x0000);
	riu_update_bits(mvop, MVOP_CTRL_28, BIT(6), 0x0000);
	riu_update_bits(mvop, MVOP_420_CTRL, 0xc000, 0x0000);
	riu_update_bits(mvop, MVOP_CTRL_56, BIT(6), 0x0000);
	riu_update_bits(mvop, MVOP_420_BW_CTRL, BIT(0), 0x0000);
	riu_update_bits(mvop, MVOP_4K2P_CTRL, MVOP_4K2P_EN, 0x0000);

	vb_half = max_t(u16, 1, ((vimg > 1 ? (vimg - 1) : 0) >> 1) + 1);
	hs_vtt = (vtotal > 30) ? (vtotal - 30) : 1;
	hs_bot_vs = (vtotal / 2 > 30) ? (vtotal / 2 - 30) : 1;

	riu_write(mvop, MVOP_VTOTAL, vtotal);
	riu_write(mvop, MVOP_HTOTAL, htotal);
	riu_write(mvop, MVOP_VBLANK0_STR, 1);
	riu_write(mvop, MVOP_VBLANK0_END, vimg);
	riu_write(mvop, MVOP_VBLANK1_STR, 1);
	riu_write(mvop, MVOP_VBLANK1_END, vimg);
	riu_write(mvop, MVOP_TOP_STR, vb_half);
	riu_write(mvop, MVOP_BOT_STR, vb_half);
	riu_write(mvop, MVOP_HACT_STR, htotal - fetch_w);
	riu_write(mvop, MVOP_HIMG_STR, htotal - fetch_w);
	riu_write(mvop, MVOP_VIMG_STR0, vimg);
	riu_write(mvop, MVOP_VIMG_STR1, vimg);
	riu_write(mvop, MVOP_TOP_VS, vb_half);
	riu_write(mvop, MVOP_BOT_VS, vb_half);
	riu_write(mvop, MVOP_HS_VTT, hs_vtt);
	riu_write(mvop, MVOP_HS_BOT_VS, hs_bot_vs);

	pat_bg = MVOP_BG_Y_BLACK | (uv_swap ? MVOP_PAT_UV_SWAP : 0);
	riu_write(mvop, MVOP_PAT_BG, pat_bg);
	riu_write(mvop, MVOP_BG_UV, MVOP_BG_UV_NEUTRAL);

	in_cfg = MVOP_IN_DRAM | MVOP_IN_PROG | MVOP_IN_LINEAR |
		 (is_422 ? (MVOP_IN_422 | MVOP_IN_422_PACK) : 0) |
		 ((pitch_words & 0xff) << 8);
	riu_write(mvop, MVOP_INPUT_CFG, in_cfg);
	riu_update_bits(mvop, MVOP_STRIDE_HI, 0x0007, (pitch_words >> 8) & 0x07);
	riu_update_bits(mvop, MVOP_STRIDE_PX, 0x00ff, pitch_px & 0xff);

	riu_write(mvop, MVOP_Y_ADDR_LO, (u32)(y_addr >> 3) & 0xffff);
	riu_write(mvop, MVOP_Y_ADDR_HI, (u32)(y_addr >> 19) & 0x1fff);
	riu_write(mvop, MVOP_UV_ADDR_LO, (u32)(uv_addr >> 3) & 0xffff);
	riu_write(mvop, MVOP_UV_ADDR_HI, (u32)(uv_addr >> 19) & 0x1fff);
	riu_write(mvop, MVOP_HSIZE, fetch_w);
	riu_write(mvop, MVOP_VSIZE, src_h);

	/* 3. Program SC_BK01 IP1 capture window (native YCbCr 4:4:4) */
	riu_update_bits(sc_bk01, SC_BK01_INPUT_SRC, 0x048f, SC_BK01_SRC_MVOP);
	riu_write(sc_bk01, SC_BK01_CAP_VSTR, 0);
	riu_write(sc_bk01, SC_BK01_CAP_HSTR, h_crop);
	riu_write(sc_bk01, SC_BK01_CAP_VSIZE, src_h);
	riu_write(sc_bk01, SC_BK01_CAP_HSIZE, src_w);

	/* 4. Program SC_BK02 IP2 CSC bypass, handshake & pre-scaling */
	riu_update_bits(sc_bk02, SC_BK02_CSC_CTRL, SC_BK02_CSC_EN, 0);
	riu_update_bits(sc_bk02, SC_BK02_CSC_40, SC_BK02_CSC_40_EN, 0);
	riu_update_bits(sc_bk02, SC_BK02_HS_MODE, 0x0700, 0x0200);
	riu_update_bits(sc_bk02, SC_BK02_2P_CTRL, 0xc000, 0x0000);
	riu_update_bits(sc_bk02, SC_BK02_2P_2A, 0x0300, 0x0100);
	riu_update_bits(sc_bk02, SC_BK02_HANDSHAKE,
			SC_BK02_HS_MASK, SC_BK02_HS_MVOP);
	riu_update_bits(sc_bk50, SC_BK50_DATA_PATH, 0x003f, 0x0004);
	riu_update_bits(sc_bk00, SC_BK00_DATA_PATH, 0x2300, 0x0000);

	/*
	 * SC0 FBL inherently expands horizontal pixels by 2x across the
	 * IPM/OPM bypass path, so target eff_dst_w = dst_w / 2 in SC_BK02 HSD
	 * (gives exact 1-pixel sharp output at 1:1 with ratio 0x080000) and
	 * use SC_BK23 HSP only when upscaling beyond 2x horizontally.
	 */
	eff_dst_w = dst_w / 2;
	if (src_w > eff_dst_w) {
		u32 ratio = (u32)div64_u64((u64)eff_dst_w << 20, src_w);

		riu_write(sc_bk02, SC_BK02_HSD_LO, ratio & 0xffff);
		riu_write(sc_bk02, SC_BK02_HSD_HI,
			  ((ratio >> 16) & 0x000f) | SC_BK02_PRESCALE_EN);
		h_after_hsd = eff_dst_w;
	} else {
		riu_write(sc_bk02, SC_BK02_HSD_LO, 0);
		riu_write(sc_bk02, SC_BK02_HSD_HI, 0);
		h_after_hsd = src_w;
	}

	if (src_h > dst_h) {
		u32 ratio = (u32)div64_u64((u64)dst_h << 20, src_h);

		riu_write(sc_bk02, SC_BK02_VSD_LO, ratio & 0xffff);
		riu_write(sc_bk02, SC_BK02_VSD_HI,
			  ((ratio >> 16) & 0x000f) | SC_BK02_PRESCALE_EN);
		riu_write(sc_bk02, SC_BK02_VSD_IN_LINE,
			  SC_BK02_VSD_LINE_EN | (src_h & 0x1fff));
		riu_write(sc_bk02, SC_BK02_VSD_OUT_LINE,
			  SC_BK02_VSD_LINE_EN | (dst_h & 0x1fff));
	} else {
		riu_write(sc_bk02, SC_BK02_VSD_LO, 0);
		riu_write(sc_bk02, SC_BK02_VSD_HI, 0);
		riu_write(sc_bk02, SC_BK02_VSD_IN_LINE, 0);
		riu_write(sc_bk02, SC_BK02_VSD_OUT_LINE, 0);
	}

	/* 5. Program SC_BK12 Frame-Buffer-Less (FBL) 444 8-bit bypass */
	riu_write(sc_bk12, SC_BK12_MEM_FMT, 0x2100);
	riu_write(sc_bk12, SC_BK12_FBL_02, 0x0100);
	riu_write(sc_bk12, SC_BK12_FBL_03, 0x0800);
	riu_write(sc_bk12, SC_BK12_FBL_04, 0x0800);
	riu_write(sc_bk12, SC_BK12_FBL_05, 0x0200);
	riu_write(sc_bk12, SC_BK12_FBL_06, 0x1080);
	riu_write(sc_bk12, SC_BK12_FBL_07, 0x2008);
	riu_write(sc_bk12, SC_BK12_IPM_FETCH, dst_w);
	riu_write(sc_bk12, SC_BK12_IPM_OFFSET, dst_w);
	riu_write(sc_bk12, SC_BK12_OPM_OFFSET, dst_w);
	riu_write(sc_bk12, SC_BK12_OPM_FETCH, dst_w);
	riu_write(sc_bk12, SC_BK12_OPM_VLINE, SC_BK12_OPM_VLINE_EN | dst_h);
	riu_write(sc_bk12, SC_BK12_FBL_19, 0x0001);
	riu_write(sc_bk12, SC_BK12_FBL_25, 0x1010);

	/* 6. Program SC_BK23 HVSP post-scaling (H upscale >2x, V upscale >1x) */
	if (dst_w > h_after_hsd * 2) {
		u32 ratio = (u32)DIV_ROUND_CLOSEST_ULL((u64)(h_after_hsd * 2 - 1) << 20,
						       dst_w - 1);

		riu_write(sc_bk23, SC_BK23_HSP_LO, ratio & 0xffff);
		riu_update_bits(sc_bk23, SC_BK23_HSP_HI, 0x01ff,
				((ratio >> 16) & 0x00ff) | SC_BK23_POSTSCALE_EN);
	} else {
		riu_write(sc_bk23, SC_BK23_HSP_LO, 0);
		riu_update_bits(sc_bk23, SC_BK23_HSP_HI, 0x01ff, 0);
	}

	if (src_h < dst_h) {
		u32 ratio = (u32)DIV_ROUND_CLOSEST_ULL((u64)(src_h - 1) << 20,
						       dst_h - 1);

		riu_write(sc_bk23, SC_BK23_VSP_LO, ratio & 0xffff);
		riu_update_bits(sc_bk23, SC_BK23_VSP_HI, 0x01ff,
				((ratio >> 16) & 0x00ff) | SC_BK23_POSTSCALE_EN);
	} else {
		riu_write(sc_bk23, SC_BK23_VSP_LO, 0);
		riu_update_bits(sc_bk23, SC_BK23_VSP_HI, 0x01ff, 0);
	}

	/* 7. Program SC_BK20 window size and SC_BK10/0F main display window */
	riu_update_bits(sc_bk20, SC_BK20_MAIN_WIN_CTRL,
			SC_BK20_MAIN_WIN_EN, SC_BK20_MAIN_WIN_EN);
	riu_update_bits(sc_bk20, SC_BK20_SUB_WIN_CTRL, SC_BK20_SUB_WIN_EN, 0);
	riu_write(sc_bk20, SC_BK20_MAIN_H_SIZE, dst_w);
	riu_write(sc_bk20, SC_BK20_MAIN_V_SIZE, dst_h);

	hde_start = riu_read(sc_bk10, SC_BK10_HDE_START);
	vde_start = riu_read(sc_bk10, SC_BK10_VDE_START);
	riu_write(sc_bk10, SC_BK10_HDISP_START, hde_start + x1);
	riu_write(sc_bk10, SC_BK10_HDISP_END, hde_start + x2 - 1);
	riu_write(sc_bk10, SC_BK10_VDISP_START, vde_start + y1);
	riu_write(sc_bk10, SC_BK10_VDISP_END, (vde_start + y2 - 1) & 0x0fff);
	riu_write(sc_bk0f, SC_BK0F_HDISP_START, hde_start + x1);
	riu_write(sc_bk0f, SC_BK0F_HDISP_END, hde_start + x2 - 1);
	riu_write(sc_bk0f, SC_BK0F_VDISP_START, vde_start + y1);
	riu_write(sc_bk0f, SC_BK0F_VDISP_END, (vde_start + y2 - 1) & 0x0fff);

	/* 8. Arm MVOP XC handshake, unmask MIU, load registers & unblank SC0 */
	riu_update_bits(mvop, MVOP_XC_SYNC,
			MVOP_XC_SYNC_HS | MVOP_XC_SYNC_TIMING,
			MVOP_XC_SYNC_HS | MVOP_XC_SYNC_TIMING);
	riu_write(mvop, MVOP_CTRL,
		  MVOP_CTRL_EN | MVOP_CTRL_HANDSHAKE | MVOP_CTRL_60P);
	riu_write(mvop, MVOP_DC_CTRL, MVOP_DC_INIT);
	riu_write(mvop, MVOP_LOAD_REG, MVOP_LOAD_PULSE);
	riu_write(mvop, MVOP_LOAD_REG, 0);
	riu_write(mvop, MVOP_LOAD_REG, MVOP_LOAD_FORCE);
	riu_write(mvop, MVOP_LOAD_REG, 0);

	riu_write(sc_bk2f, SC_BK2F_FRAME_COLOR_YV, SC_BK2F_YUV_BLACK);
	riu_update_bits(sc_bk2f, SC_BK2F_FRAME_COLOR_U, 0x00ff, 0x0080);
	riu_update_bits(sc_bk2f, SC_BK2F_FRAME_COLOR_EN,
			SC_BK2F_MAIN_BLACK | SC_BK2F_FRAME_COLOR_ON,
			SC_BK2F_FRAME_COLOR_ON);

	/* Soft-reset IP capture and double-buffer latch SC0 registers */
	riu_update_bits(sc_bk00, SC_BK00_SW_RST,
			SC_BK00_SW_RST_IP, SC_BK00_SW_RST_IP);
	usleep_range(16000, 20000);
	riu_update_bits(sc_bk00, SC_BK00_SW_RST, SC_BK00_SW_RST_IP, 0);
	riu_update_bits(sc_bk00, SC_BK00_DBUF_TRIG,
			SC_BK00_DBUF_LOAD, SC_BK00_DBUF_LOAD);
	riu_update_bits(sc_bk00, SC_BK00_DBUF_TRIG, SC_BK00_DBUF_LOAD, 0);

	v0->active = true;
	v0->cur_y_addr = y_addr;
	v0->cur_uv_addr = uv_addr;
	v0->cur_pitch = pitch;
	v0->cur_fourcc = fourcc;
	v0->cur_src_w = src_w;
	v0->cur_src_h = src_h;
	v0->cur_h_crop = h_crop;
	v0->cur_x1 = x1;
	v0->cur_y1 = y1;
	v0->cur_x2 = x2;
	v0->cur_y2 = y2;
}

static void mso9385_v0_atomic_disable(struct drm_plane *plane,
				      struct drm_atomic_state *state)
{
	struct mso9385_video_plane *v0 = to_mso9385_v0(plane);

	mso9385_v0_disable_hw(v0->gop);
}

static const struct drm_plane_helper_funcs mso9385_v0_plane_helper_funcs = {
	.atomic_check = mso9385_v0_atomic_check,
	.atomic_update = mso9385_v0_atomic_update,
	.atomic_disable = mso9385_v0_atomic_disable,
};

static const u32 mso9385_v0_formats[] = {
	DRM_FORMAT_NV12,
	DRM_FORMAT_NV21,
	DRM_FORMAT_YUYV,
	DRM_FORMAT_YVYU,
};

/* -------------------------------------------------------------------------
 * DRM Planes (GOP0 Primary + GOP1/GOP2 OSD Overlays + GOP3 Cursor)
 * ------------------------------------------------------------------------- */

static int mso9385_plane_atomic_check(struct drm_plane *plane,
				      struct drm_atomic_state *state)
{
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state;
	u32 src_w, src_h, dst_w, dst_h;
	int ret;

	if (!new_state->crtc || !new_state->fb)
		return 0;

	if (new_state->fb->pitches[0] % new_state->fb->format->cpp[0] ||
	    new_state->fb->pitches[0] / new_state->fb->format->cpp[0] > U16_MAX)
		return -EINVAL;

	crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);
	if (WARN_ON(!crtc_state))
		return -EINVAL;

	/* GOP hardware stretch engine supports 1x..8x upscaling */
	ret = drm_atomic_helper_check_plane_state(new_state, crtc_state,
						  DRM_PLANE_NO_SCALING / 8,
						  DRM_PLANE_NO_SCALING,
						  true, true);
	if (ret || !new_state->visible)
		return ret;

	src_w = drm_rect_width(&new_state->src) >> 16;
	src_h = drm_rect_height(&new_state->src) >> 16;
	dst_w = drm_rect_width(&new_state->dst);
	dst_h = drm_rect_height(&new_state->dst);

	if (src_w != dst_w || src_h != dst_h) {
		/* GOP0_STRETCH_HSIZE is programmed in 2-pixel units */
		if (src_w < 2 || src_h < 2 || (src_w & 1))
			return -EINVAL;
	}

	return 0;
}

/*
 * A fixed palette gives the indexed fetch engine a real packed RGB332 ABI.
 * GOP0 drops palette RIU writes while GWIN0 is disabled, so populate it once
 * after GWIN0 enable has latched on VSync.
 */
static void mso9385_gop_load_rgb332(struct mso9385_gop *gop)
{
	void __iomem *bank = gop->gop_base + GOP_SUB0_OFF(0);
	u16 ctrl_3b = riu_read(bank, GOP0_CTRL_3B);
	u16 ctrl = riu_read(bank, GOP0_PALETTE_CTRL) &
		   ~(GOP_PALETTE_MODE | GOP_PALETTE_STROBE | 0xff);
	unsigned int i;

	riu_write(bank, GOP0_CTRL_3B, ctrl_3b & ~0x0003);
	for (i = 0; i < 256; i++) {
		u8 r = DIV_ROUND_CLOSEST((i >> 5) * 255, 7);
		u8 g = DIV_ROUND_CLOSEST(((i >> 2) & 7) * 255, 7);
		u8 b = (i & 3) * 85;

		riu_write(bank, GOP0_PALETTE_BG, (g << 8) | b);
		riu_write(bank, GOP0_PALETTE_RA, 0xff00 | r);
		riu_write(bank, GOP0_PALETTE_CTRL, ctrl | i);
		riu_write(bank, GOP0_PALETTE_CTRL, ctrl | i | GOP_PALETTE_STROBE);
		riu_write(bank, GOP0_PALETTE_CTRL, ctrl | i);
	}
	riu_write(bank, GOP0_CTRL_3B, ctrl_3b);
	gop->rgb332_loaded = true;
}

static void mso9385_plane_atomic_update(struct drm_plane *plane,
					struct drm_atomic_state *state)
{
	struct drm_plane_state *new_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, new_state->crtc);
	struct mso9385_plane *mp = to_mso9385_plane(plane);
	struct mso9385_gop *gop = mp->gop;
	struct drm_framebuffer *fb = new_state->fb;
	const struct drm_display_mode *mode = &crtc_state->adjusted_mode;
	void __iomem *sub0 = gop->gop_base + GOP_SUB0_OFF(mp->id);
	void __iomem *gwin = gop->gop_base + GOP_SUB1_OFF(mp->id);
	dma_addr_t dma_addr;
	u32 pitch_px, size_bytes, fourcc;
	u16 src_w, src_h, x1, y1, x2, y2, dst_w, dst_h;
	u16 gwin_ctrl, gwin_alpha;
	bool pixel_alpha, scaled;
	u8 alpha;

	if (!fb || !new_state->visible) {
		riu_write(gwin, GWIN0_CTRL, 0x0000);
		mso9385_gop_set_sc_mux(gop, mp->id, false);
		mp->active = false;
		gop->dirty_gops |= BIT(mp->id);
		return;
	}

	/* check_plane_state clipped src/dst; src_x/y still refer to the unclipped FB. */
	dma_addr = drm_fb_dma_get_gem_obj(fb, 0)->dma_addr + fb->offsets[0] +
		   (new_state->src.y1 >> 16) * fb->pitches[0] +
		   (new_state->src.x1 >> 16) * fb->format->cpp[0];
	pitch_px = fb->pitches[0] / fb->format->cpp[0];
	fourcc = fb->format->format;
	src_w = drm_rect_width(&new_state->src) >> 16;
	src_h = drm_rect_height(&new_state->src) >> 16;
	x1 = new_state->dst.x1;
	y1 = new_state->dst.y1;
	x2 = new_state->dst.x2;
	y2 = new_state->dst.y2;
	dst_w = x2 - x1;
	dst_h = y2 - y1;
	scaled = (src_w != dst_w || src_h != dst_h);
	size_bytes = fb->pitches[0] * src_h;
	alpha = new_state->alpha >> 8;

	/* Fast path for in-place fbcon / dirtyfb updates on an unchanged window */
	if (mp->active &&
	    mp->cur_dma_addr == dma_addr &&
	    mp->cur_pitch_px == pitch_px &&
	    mp->cur_size_bytes == size_bytes &&
	    mp->cur_fourcc == fourcc &&
	    mp->cur_src_w == src_w && mp->cur_src_h == src_h &&
	    mp->cur_x1 == x1 && mp->cur_y1 == y1 &&
	    mp->cur_x2 == x2 && mp->cur_y2 == y2 &&
	    mp->cur_alpha == alpha) {
		dma_wmb();
		mstar_flush_miu_pipe();
		return;
	}

	pixel_alpha = fb->format->has_alpha;

	switch (fourcc) {
	case DRM_FORMAT_RGB332:
		if (!gop->rgb332_loaded)
			gop->rgb332_pending = true;
		gwin_ctrl = GWIN0_FMT_INDEX8;
		break;
	case DRM_FORMAT_RGB565:
		gwin_ctrl = GWIN0_FMT_RGB565;
		break;
	case DRM_FORMAT_ARGB1555:
		gwin_ctrl = GWIN0_FMT_ARGB1555;
		break;
	case DRM_FORMAT_ARGB4444:
		gwin_ctrl = GWIN0_FMT_ARGB4444;
		break;
	case DRM_FORMAT_ARGB8888:
	case DRM_FORMAT_XRGB8888:
	default:
		gwin_ctrl = GWIN0_FMT_ARGB8888;
		break;
	}
	if (pixel_alpha)
		gwin_ctrl |= GWIN0_CTRL_PIXEL_ALPHA;
	gwin_ctrl |= GWIN0_CTRL_EN;

	/*
	 * Use straight (non-premultiplied) per-pixel alpha with alpha-inverse
	 * on ARGB8888/4444/1555 layers (0x00=transparent, 0xff=opaque), since
	 * GWIN0_ALPHA_NEW_EN expects premultiplied YUV pixels and overflows
	 * chroma when RGB channels exceed pixel alpha. In HDR mode, GOP feeds
	 * RGB (YUV_EN=0) with ALPHA_INV=1 into GOP_MIXER -> CFD for both
	 * ARGB and XRGB formats.
	 */
	if (gop->hdr.eotf != HDMI_EOTF_TRADITIONAL_GAMMA_SDR)
		riu_write(sub0, GOP0_CTRL0,
			  (GOP0_CTRL0_OP_EN & ~GOP0_CTRL0_YUV_EN) |
			  GOP0_CTRL0_ALPHA_INV);
	else
		riu_write(sub0, GOP0_CTRL0,
			  GOP0_CTRL0_OP_EN | (pixel_alpha ? GOP0_CTRL0_ALPHA_INV : 0));
	gwin_alpha = pixel_alpha ? alpha : (GWIN0_ALPHA_NEW_EN | alpha);

	if (scaled) {
		u16 hratio = (src_w == dst_w) ? 0x1000 :
			min_t(u32, DIV_ROUND_UP((u32)src_w << 12, dst_w), 0x1000);
		u16 vratio = (src_h == dst_h) ? 0x1000 :
			min_t(u32, DIV_ROUND_UP((u32)src_h << 12, dst_h), 0x1000);

		riu_write(sub0, GOP0_STRETCH_HSIZE, src_w / 2);
		riu_write(sub0, GOP0_STRETCH_VSIZE, src_h);
		riu_write(sub0, GOP0_STRETCH_HSTR, x1);
		riu_write(sub0, GOP0_STRETCH_VSTR, y1);
		riu_write(sub0, GOP0_STRETCH_HRATIO, hratio);
		riu_write(sub0, GOP0_STRETCH_VRATIO, vratio);
		riu_write(sub0, GOP0_STRETCH_HINI, 0);
		riu_write(sub0, GOP0_STRETCH_VINI, 0);
		riu_write(sub0, GOP0_MASK_0C, (src_w != dst_w) ? x2 : 0xffff);
		riu_write(sub0, GOP0_MASK_0D, 0xffff);
		riu_write(sub0, GOP0_STRETCH_VDST,
			  (src_h != dst_h) ? dst_h : 0x0fff);

		riu_write(gwin, GWIN0_HSTR, 0);
		riu_write(gwin, GWIN0_HEND, src_w);
		riu_write(gwin, GWIN0_VSTR, 0);
		riu_write(gwin, GWIN0_VEND, src_h);
	} else {
		riu_write(sub0, GOP0_STRETCH_HSIZE, mode->hdisplay / 2);
		riu_write(sub0, GOP0_STRETCH_VSIZE, mode->vdisplay);
		riu_write(sub0, GOP0_STRETCH_HSTR, 0);
		riu_write(sub0, GOP0_STRETCH_VSTR, 0);
		riu_write(sub0, GOP0_STRETCH_HRATIO, 0x1000);
		riu_write(sub0, GOP0_STRETCH_VRATIO, 0x1000);
		riu_write(sub0, GOP0_STRETCH_HINI, 0);
		riu_write(sub0, GOP0_STRETCH_VINI, 0);
		riu_write(sub0, GOP0_MASK_0C, 0xffff);
		riu_write(sub0, GOP0_MASK_0D, 0xffff);
		riu_write(sub0, GOP0_STRETCH_VDST, 0x0fff);

		riu_write(gwin, GWIN0_HSTR, x1);
		riu_write(gwin, GWIN0_HEND, x2);
		riu_write(gwin, GWIN0_VSTR, y1);
		riu_write(gwin, GWIN0_VEND, y2);
	}

	riu_write(gwin, GWIN0_DRAM_RBLK_STR_LO, dma_addr & 0xffff);
	riu_write(gwin, GWIN0_DRAM_RBLK_STR_HI, (dma_addr >> 16) & 0xffff);
	riu_write(gwin, GWIN0_PITCH, pitch_px);
	riu_write(gwin, GWIN0_ALPHA, gwin_alpha);
	riu_write(gwin, GWIN0_DRAM_OFFSET_LO, 0);
	riu_write(gwin, GWIN0_DRAM_OFFSET_HI, 0);
	riu_write(gwin, GWIN0_DRAM_OFFSET_14, 0);
	riu_write(gwin, GWIN0_DRAM_SIZE_LO, size_bytes & 0xffff);
	riu_write(gwin, GWIN0_DRAM_SIZE_HI, (size_bytes >> 16) & 0xffff);
	riu_write(gwin, GWIN0_BGWIN_CTRL, 0x4000);
	riu_write(gwin, GWIN0_CTRL, gwin_ctrl);

	mso9385_gop_set_sc_mux(gop, mp->id, true);

	mp->active = true;
	mp->cur_pixel_alpha = pixel_alpha;
	mp->cur_dma_addr = dma_addr;
	mp->cur_pitch_px = pitch_px;
	mp->cur_size_bytes = size_bytes;
	mp->cur_fourcc = fourcc;
	mp->cur_src_w = src_w;
	mp->cur_src_h = src_h;
	mp->cur_x1 = x1;
	mp->cur_y1 = y1;
	mp->cur_x2 = x2;
	mp->cur_y2 = y2;
	mp->cur_alpha = alpha;
	gop->dirty_gops |= BIT(mp->id);
}

static void mso9385_plane_atomic_disable(struct drm_plane *plane,
					 struct drm_atomic_state *state)
{
	struct mso9385_plane *mp = to_mso9385_plane(plane);
	struct mso9385_gop *gop = mp->gop;
	void __iomem *gwin = gop->gop_base + GOP_SUB1_OFF(mp->id);

	riu_write(gwin, GWIN0_CTRL, 0x0000);
	mso9385_gop_set_sc_mux(gop, mp->id, false);
	mp->active = false;
	gop->dirty_gops |= BIT(mp->id);
}

static const struct drm_plane_helper_funcs mso9385_plane_helper_funcs = {
	.atomic_check = mso9385_plane_atomic_check,
	.atomic_update = mso9385_plane_atomic_update,
	.atomic_disable = mso9385_plane_atomic_disable,
};

static const struct drm_plane_funcs mso9385_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	.reset = drm_atomic_helper_plane_reset,
	.atomic_duplicate_state = drm_atomic_helper_plane_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_plane_destroy_state,
};

static const u32 mso9385_gop_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_RGB565,
	DRM_FORMAT_ARGB4444,
	DRM_FORMAT_ARGB1555,
	DRM_FORMAT_RGB332,	/* Last: the primary GOP owns this palette. */
};

static const u64 mso9385_gop_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

/* -------------------------------------------------------------------------
 * DRM CRTC (SC0/VOP + GOP0..GOP3 Synchronization & VSync IRQ)
 * ------------------------------------------------------------------------- */

static int mso9385_crtc_enable_vblank(struct drm_crtc *crtc)
{
	struct mso9385_gop *gop = crtc_to_gop(crtc);
	void __iomem *gop0_0 = gop->gop_base + GOP_SUB0_OFF(0);

	if (gop->vsync_irq < 0 || gop->vsync_irq_broken)
		return -EINVAL;

	gop->vblank_enabled = true;
	/* Unmask GOP0 VSync interrupt (BIT(0)=0, keep BIT(1)=1) */
	riu_update_bits(gop0_0, GOP0_INT_CTRL,
			GOP0_INT_VSYNC_MASK | GOP0_INT_OTHER_MASK,
			GOP0_INT_OTHER_MASK);
	return 0;
}

static void mso9385_crtc_disable_vblank(struct drm_crtc *crtc)
{
	struct mso9385_gop *gop = crtc_to_gop(crtc);
	void __iomem *gop0_0 = gop->gop_base + GOP_SUB0_OFF(0);

	gop->vblank_enabled = false;
	riu_update_bits(gop0_0, GOP0_INT_CTRL,
			GOP0_INT_VSYNC_MASK | GOP0_INT_OTHER_MASK,
			GOP0_INT_VSYNC_MASK | GOP0_INT_OTHER_MASK);
}

static irqreturn_t mso9385_vsync_isr(int irq, void *dev_id)
{
	struct mso9385_gop *gop = dev_id;
	void __iomem *gop0_0 = gop->gop_base + GOP_SUB0_OFF(0);
	u16 stat;

	stat = riu_read(gop0_0, GOP0_INT_CTRL);
	if (!(stat & GOP0_INT_VSYNC_STAT))
		return IRQ_NONE;

	/* Mask & re-arm GOP0 VSync IRQ to clear latched status */
	riu_update_bits(gop0_0, GOP0_INT_CTRL,
			GOP0_INT_VSYNC_MASK | GOP0_INT_OTHER_MASK,
			GOP0_INT_VSYNC_MASK | GOP0_INT_OTHER_MASK);

	drm_crtc_handle_vblank(&gop->crtc);

	if (gop->vblank_enabled) {
		/* Guard against level-stuck VSync line during pulse width */
		if (riu_read(gop0_0, GOP0_INT_CTRL) & GOP0_INT_VSYNC_STAT) {
			gop->vsync_irq_broken = true;
			gop->vblank_enabled = false;
			dev_dbg(gop->drm.dev,
				"GOP0 VSync level stays high on ack, falling back to immediate vblank events\n");
		} else {
			riu_update_bits(gop0_0, GOP0_INT_CTRL,
					GOP0_INT_VSYNC_MASK | GOP0_INT_OTHER_MASK,
					GOP0_INT_OTHER_MASK);
		}
	}

	return IRQ_HANDLED;
}

static void mso9385_hdmi_link_bad_work(struct work_struct *work)
{
	struct mso9385_gop *gop = container_of(work, struct mso9385_gop, link_bad_work);

	if (READ_ONCE(gop->link_failed)) {
		drm_connector_set_link_status_property(&gop->connector, DRM_MODE_LINK_STATUS_BAD);
		drm_kms_helper_connector_hotplug_event(&gop->connector);
	}
}

static void mso9385_hdmi_audio_apply_tx(struct mso9385_gop *gop,
					u64 tmds_char_rate);

static void mso9385_crtc_atomic_enable(struct drm_crtc *crtc,
				       struct drm_atomic_state *state)
{
	struct mso9385_gop *gop = crtc_to_gop(crtc);
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	struct drm_connector_state *conn_state;
	const struct drm_display_mode *mode = &crtc_state->adjusted_mode;
	u32 synth = 0;
	u8 div = 2;
	unsigned int id;

	conn_state = drm_atomic_get_new_connector_state(state, &gop->connector);
	if (!conn_state)
		conn_state = gop->connector.state;

	if (gop->has_full_hdmitx) {
		mso9385_hdmi_set_video_mute(gop, true);
		mso9385_hdmi_set_tmds_on(gop, false);

		mso9385_hdmi_program_clocks(gop, mode, conn_state, &synth, &div);
		mso9385_sc_program_timing(gop, mode,
					  conn_state->hdmi.output_format == HDMI_COLORSPACE_YUV420);
		mso9385_hdmi_program_tx(gop, mode, conn_state, synth, div);
	}

	mso9385_gop_hw_init(gop, mode, conn_state);
	mso9385_v0_disable_hw(gop);

	/* Invalidate cached plane states before HDR save so plane_mask starts at 0 */
	for (id = 0; id < MSO9385_NUM_GOPS; id++)
		gop->planes[id].active = false;
	gop->dirty_gops = GENMASK(MSO9385_NUM_GOPS - 1, 0);

	mso9385_gop_hdr_apply(gop, conn_state, mode);

	if (gop->has_full_hdmitx) {
		void __iomem *pkt = gop->hdmitx_base + HDMITX_PKT_OFF;
		bool hdmi = gop->connector.display_info.is_hdmi;
		bool dc = conn_state->hdmi.output_bpc == 10 &&
			  conn_state->hdmi.output_format != HDMI_COLORSPACE_YUV422;
		int ret = mso9385_hdmi_set_scdc(gop, conn_state->hdmi.tmds_char_rate >
						      MSO9385_HDMI_SCDC_RATE);

		/*
		 * Enable TMDS and pulse HDMITX_HDCP_CTRL_05 BEFORE writing
		 * AVI/VSIF InfoFrames, as the HDCP reset pulse clears the
		 * packet enable bits in HDMITX_PKT_EN.
		 */
		if (!ret) {
			mso9385_hdmi_set_tmds_on(gop, true);
			mso9385_hdmi_audio_apply_tx(gop,
						    conn_state->hdmi.tmds_char_rate);
			riu_update_bits(pkt, HDMITX_PKT_GCP_DEPTH, 0x010f,
					hdmi && dc ? HDMITX_GCP_CD_30 : 0);
			riu_update_bits(pkt, HDMITX_PKT_GCP_CTRL, 0x007f,
					hdmi ? HDMITX_GCP_CLEAR_AVMUTE_CYCLIC : 0);
			ret = drm_atomic_helper_connector_hdmi_update_infoframes(&gop->connector,
										 state);
		}
		WRITE_ONCE(gop->link_failed, ret != 0);
		if (ret) {
			mso9385_hdmi_set_tmds_on(gop, false);
			dev_err_ratelimited(gop->drm.dev, "HDMI link configuration failed: %d\n", ret);
			schedule_work(&gop->link_bad_work);
		} else {
			mso9385_hdmi_set_video_mute(gop, false);
		}
	}

	if (gop->vsync_irq >= 0 && !gop->vsync_irq_broken)
		drm_crtc_vblank_on(crtc);

	dev_info(gop->drm.dev,
		 "HDMI mode %ux%u%s@%uHz fmt=%s bpc=%u range=%s tmds=%lluHz hs_pipe=%u\n",
		 mode->hdisplay, mode->vdisplay,
		 (mode->flags & DRM_MODE_FLAG_INTERLACE) ? "i" : "",
		 drm_mode_vrefresh(mode),
		 drm_hdmi_connector_get_output_format_name(conn_state->hdmi.output_format),
		 conn_state->hdmi.output_bpc,
		 conn_state->hdmi.is_limited_range ? "limited" : "full",
		 conn_state->hdmi.tmds_char_rate, gop->hs_pipe);
}

static void mso9385_crtc_atomic_disable(struct drm_crtc *crtc,
					struct drm_atomic_state *state)
{
	struct mso9385_gop *gop = crtc_to_gop(crtc);
	unsigned int id;
	unsigned long flags;

	mso9385_gop_hdr_disable(gop);
	if (gop->vsync_irq >= 0 && !gop->vsync_irq_broken)
		drm_crtc_vblank_off(crtc);

	gop->rgb332_pending = false;

	mso9385_v0_disable_hw(gop);

	for (id = 0; id < MSO9385_NUM_GOPS; id++) {
		void __iomem *gwin = gop->gop_base + GOP_SUB1_OFF(id);

		riu_write(gwin, GWIN0_CTRL, 0x0000);
		mso9385_gop_set_sc_mux(gop, id, false);
		gop->planes[id].active = false;
	}
	mso9385_gop_latch(gop, GENMASK(MSO9385_NUM_GOPS - 1, 0), true);

	if (gop->has_full_hdmitx) {
		mso9385_hdmi_set_video_mute(gop, true);
		mso9385_hdmi_set_tmds_on(gop, false);
	}

	spin_lock_irqsave(&gop->drm.event_lock, flags);
	if (crtc->state->event) {
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
	}
	spin_unlock_irqrestore(&gop->drm.event_lock, flags);
}

static void mso9385_crtc_atomic_flush(struct drm_crtc *crtc,
				      struct drm_atomic_state *state)
{
	struct mso9385_gop *gop = crtc_to_gop(crtc);
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	struct drm_pending_vblank_event *event = crtc_state->event;
	unsigned long flags;

	if (gop->dirty_gops || gop->hdr.mixer_dirty) {
		mso9385_gop_latch(gop, gop->dirty_gops,
				  drm_atomic_crtc_needs_modeset(crtc_state) ||
				  gop->hdr.mixer_dirty);
		gop->dirty_gops = 0;
		gop->hdr.mixer_dirty = false;
	}

	if (!event)
		return;

	crtc_state->event = NULL;
	spin_lock_irqsave(&gop->drm.event_lock, flags);
	if (gop->vsync_irq >= 0 && !gop->vsync_irq_broken &&
	    drm_crtc_vblank_get(crtc) == 0) {
		drm_crtc_arm_vblank_event(crtc, event);
	} else {
		drm_crtc_send_vblank_event(crtc, event);
	}
	spin_unlock_irqrestore(&gop->drm.event_lock, flags);
}

static const struct drm_crtc_helper_funcs mso9385_crtc_helper_funcs = {
	.atomic_enable = mso9385_crtc_atomic_enable,
	.atomic_disable = mso9385_crtc_atomic_disable,
	.atomic_flush = mso9385_crtc_atomic_flush,
};

static const struct drm_crtc_funcs mso9385_crtc_funcs = {
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.reset = drm_atomic_helper_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank = mso9385_crtc_enable_vblank,
	.disable_vblank = mso9385_crtc_disable_vblank,
};

/* -------------------------------------------------------------------------
 * HDMI 2.0b Connector (HPD, EDID, Color Format, CSC, AVI/VSIF InfoFrames)
 * ------------------------------------------------------------------------- */

static int mso9385_hdmi_read_hpd(struct mso9385_gop *gop)
{
	if (gop->hpd_gpio)
		return gpiod_get_value_cansleep(gop->hpd_gpio);

	if (gop->has_full_hdmitx) {
		void __iomem *atop = gop->hdmitx_base + HDMITX_ATOP_OFF;

		return !(riu_read(atop, HDMITX_ATOP_RX_SENSE) &
			 HDMITX_ATOP_RX_NO_SENSE);
	}

	return true;
}

static int mso9385_hdmi_detect(struct drm_connector *connector,
			       struct drm_modeset_acquire_ctx *ctx, bool force)
{
	struct mso9385_gop *gop = conn_to_gop(connector);
	enum drm_connector_status status;
	int ret = mso9385_hdmi_read_hpd(gop);

	if (ret < 0)
		return connector_status_unknown;
	status = ret ? connector_status_connected : connector_status_disconnected;
	if (!force && status == connector->status)
		return status;
	if (status != connector->status)
		dev_info(gop->drm.dev, "HDMI HPD %s\n", drm_get_connector_status_name(status));

	if (gop->has_full_hdmitx) {
		drm_atomic_helper_connector_hdmi_hotplug(connector, status);
		/* An active userspace CRTC may outlive the unplug. Re-negotiate the
		 * new sink, including its EDID limits, before sending scrambled data.
		 */
		if (status == connector_status_connected &&
		    connector->status == connector_status_disconnected && connector->state->crtc) {
			struct drm_crtc *crtc = connector->state->crtc;

			ret = drm_modeset_lock(&crtc->mutex, ctx);
			if (ret)
				return ret;
			if (crtc->state->active) {
				ret = drm_atomic_helper_reset_crtc(crtc, ctx);
				if (ret == -EDEADLK)
					return ret;
				if (ret)
					connector->state->link_status = DRM_MODE_LINK_STATUS_BAD;
			}
		}
	}

	return status;
}

static void mso9385_hdmi_connector_reset(struct drm_connector *connector)
{
	drm_atomic_helper_connector_reset(connector);
	if (connector->state)
		__drm_atomic_helper_connector_hdmi_reset(connector, connector->state);
}

static int mso9385_hdmi_get_modes(struct drm_connector *connector)
{
	struct mso9385_gop *gop = conn_to_gop(connector);
	struct drm_display_mode *mode;
	int count = 0;

	if (gop->has_full_hdmitx)
		count = drm_edid_connector_add_modes(connector);

	if (count > 0)
		return count;

	/* Fallback when sink has no EDID EEPROM */
	mode = drm_mode_duplicate(connector->dev, &gop->boot_mode);
	if (!mode)
		return 0;

	drm_mode_probed_add(connector, mode);
	return 1;
}

static enum drm_mode_status
mso9385_hdmi_tmds_char_rate_valid(const struct drm_connector *connector,
				  const struct drm_display_mode *mode,
				  unsigned long long tmds_rate)
{
	if (mode->flags & DRM_MODE_FLAG_INTERLACE) {
		if (mode->hdisplay > 1920 || mode->vdisplay > 1080 ||
		    (mode->vdisplay & 1))
			return MODE_NO_INTERLACE;
	}
	if (mode->hdisplay > 4096 || mode->vdisplay > 2160)
		return MODE_BAD_HVALUE;
	if (tmds_rate < MSO9385_HDMI_MIN_TMDS)
		return MODE_CLOCK_LOW;
	if (tmds_rate > MSO9385_HDMI_MAX_TMDS)
		return MODE_CLOCK_HIGH;
	if (tmds_rate > MSO9385_HDMI_SCDC_RATE &&
	    !connector->display_info.hdmi.scdc.supported)
		return MODE_CLOCK_HIGH;

	return MODE_OK;
}

static int mso9385_hdmi_clear_infoframe(struct drm_connector *connector,
					enum hdmi_infoframe_type type)
{
	struct mso9385_gop *gop = conn_to_gop(connector);
	void __iomem *pkt = gop->hdmitx_base + HDMITX_PKT_OFF;

	if (!gop->has_full_hdmitx)
		return 0;

	switch (type) {
	case HDMI_INFOFRAME_TYPE_AVI:
		riu_update_bits(pkt, HDMITX_PKT_EN, HDMITX_PKT_EN_AVI, 0);
		riu_update_bits(pkt, HDMITX_PKT_AVI_CSUM,
				HDMITX_PKT_IF_EN_CYCLIC, 0);
		break;
	case HDMI_INFOFRAME_TYPE_AUDIO:
		riu_update_bits(pkt, HDMITX_PKT_EN, HDMITX_PKT_EN_AUDIO, 0);
		riu_update_bits(pkt, HDMITX_PKT_AUD_CSUM,
				HDMITX_PKT_IF_EN_CYCLIC, 0);
		break;
	case HDMI_INFOFRAME_TYPE_SPD:
		riu_update_bits(pkt, HDMITX_PKT_EN, HDMITX_PKT_EN_SPD, 0);
		riu_update_bits(pkt, HDMITX_PKT_SPD_CSUM,
				HDMITX_PKT_IF_EN_CYCLIC, 0);
		break;
	case HDMI_INFOFRAME_TYPE_VENDOR:
		riu_update_bits(pkt, HDMITX_PKT_EN, HDMITX_PKT_EN_VSIF, 0);
		riu_update_bits(pkt, HDMITX_PKT_VSIF_CSUM,
				HDMITX_PKT_IF_EN_CYCLIC, 0);
		break;
	case HDMI_INFOFRAME_TYPE_DRM:
		if (gop->hdmitx_hdr_base) {
			riu_write(gop->hdmitx_hdr_base, HDMITX_HDR_CTRL, 0);
			riu_write(gop->hdmitx_hdr_base, HDMITX_HDR_CSUM, 0);
		}
		break;
	default:
		break;
	}

	return 0;
}

static int mso9385_hdmi_write_infoframe(struct drm_connector *connector,
					enum hdmi_infoframe_type type,
					const u8 *buffer, size_t len)
{
	struct mso9385_gop *gop = conn_to_gop(connector);
	void __iomem *pkt = gop->hdmitx_base + HDMITX_PKT_OFF;
	u8 ver, plen, csum;
	const u8 *pb;
	unsigned int i;

	if (!gop->has_full_hdmitx || len < 4)
		return 0;

	ver = buffer[1];
	plen = buffer[2];
	csum = buffer[3];
	pb = &buffer[4];

	switch (type) {
	case HDMI_INFOFRAME_TYPE_AVI:
		if (len < HDMI_INFOFRAME_HEADER_SIZE + HDMI_AVI_INFOFRAME_SIZE)
			return -EINVAL;
		riu_update_bits(pkt, HDMITX_PKT_AVI_HDR, 0x00ff, 0x0005);
		riu_update_bits(pkt, HDMITX_PKT_AVI_HDR, HDMITX_PKT_ACR_EN,
				HDMITX_PKT_ACR_EN);
		for (i = 0; i < 6; i++)
			riu_write(pkt, HDMITX_PKT_AVI_DATA0 + i,
				  pb[i * 2] | ((u16)pb[i * 2 + 1] << 8));
		riu_write(pkt, HDMITX_PKT_AVI_DATA0 + 6,
			  pb[12] | ((u16)(ver & 0x03) << 8));
		riu_write(pkt, HDMITX_PKT_AVI_CSUM,
			  ((u16)csum << 8) | HDMITX_PKT_IF_EN_CYCLIC);
		riu_update_bits(pkt, HDMITX_PKT_EN, HDMITX_PKT_EN_AVI,
				HDMITX_PKT_EN_AVI);
		break;

	case HDMI_INFOFRAME_TYPE_AUDIO:
		if (len < HDMI_INFOFRAME_HEADER_SIZE + HDMI_AUDIO_INFOFRAME_SIZE)
			return -EINVAL;
		riu_write(pkt, HDMITX_PKT_AUD_DATA0 + 0,
			  pb[0] | ((u16)pb[1] << 8));
		riu_write(pkt, HDMITX_PKT_AUD_DATA0 + 1,
			  pb[2] | ((u16)pb[3] << 8));
		riu_update_bits(pkt, HDMITX_PKT_AUD_DATA0 + 2, 0x00ff, pb[4]);
		riu_write(pkt, HDMITX_PKT_AUD_CSUM,
			  ((u16)csum << 8) | HDMITX_PKT_IF_EN_CYCLIC);
		riu_update_bits(pkt, HDMITX_PKT_EN, HDMITX_PKT_EN_AUDIO,
				HDMITX_PKT_EN_AUDIO);
		break;

	case HDMI_INFOFRAME_TYPE_SPD:
		if (len < HDMI_INFOFRAME_HEADER_SIZE + HDMI_SPD_INFOFRAME_SIZE)
			return -EINVAL;
		for (i = 0; i < 12; i++)
			riu_write(pkt, HDMITX_PKT_SPD_DATA0 + i,
				  pb[i * 2] | ((u16)pb[i * 2 + 1] << 8));
		riu_update_bits(pkt, HDMITX_PKT_SPD_LAST, 0x00ff, pb[24]);
		riu_write(pkt, HDMITX_PKT_SPD_CSUM,
			  ((u16)csum << 8) | HDMITX_PKT_IF_EN_CYCLIC);
		riu_update_bits(pkt, HDMITX_PKT_EN, HDMITX_PKT_EN_SPD,
				HDMITX_PKT_EN_SPD);
		break;

	case HDMI_INFOFRAME_TYPE_VENDOR: {
		size_t avail = len - 4;
		u8 tmp[28] = {};

		if (avail > sizeof(tmp))
			avail = sizeof(tmp);
		memcpy(tmp, pb, avail);

		for (i = 0; i < 14; i++)
			riu_write(pkt, HDMITX_PKT_VSIF_DATA0 + i,
				  tmp[i * 2] | ((u16)tmp[i * 2 + 1] << 8));
		riu_update_bits(pkt, HDMITX_PKT_VSIF_LEN, 0xff00,
				(u16)plen << 8);
		riu_write(pkt, HDMITX_PKT_VSIF_CSUM,
			  ((u16)csum << 8) | HDMITX_PKT_IF_EN_CYCLIC);
		riu_update_bits(pkt, HDMITX_PKT_EN, HDMITX_PKT_EN_VSIF,
				HDMITX_PKT_EN_VSIF);
		break;
	}

	case HDMI_INFOFRAME_TYPE_DRM:
		if (!gop->hdmitx_hdr_base)
			break;
		if (len < HDMI_INFOFRAME_HEADER_SIZE + HDMI_DRM_INFOFRAME_SIZE)
			return -EINVAL;
		riu_write(gop->hdmitx_hdr_base, HDMITX_HDR_HDR,
			  ((u16)plen << 8) | ver);
		for (i = 0; i < 13; i++)
			riu_write(gop->hdmitx_hdr_base, HDMITX_HDR_DATA0 + i,
				  pb[i * 2] | ((u16)pb[i * 2 + 1] << 8));
		riu_write(gop->hdmitx_hdr_base, HDMITX_HDR_CSUM,
			  ((u16)csum << 8) | HDMITX_PKT_IF_EN_CYCLIC);
		riu_write(gop->hdmitx_hdr_base, HDMITX_HDR_CTRL,
			  HDMITX_HDR_CTRL_EN);
		break;

	default:
		break;
	}

	return 0;
}

static enum drm_mode_status
mso9385_hdmi_mode_valid(struct drm_connector *connector,
			const struct drm_display_mode *mode)
{
	const struct drm_display_info *info = &connector->display_info;
	enum drm_mode_status status;
	unsigned long long tmds;

	if ((mode->flags & DRM_MODE_FLAG_INTERLACE) &&
	    (mode->hdisplay > 1920 || mode->vdisplay > 1080 ||
	     (mode->vdisplay & 1)))
		return MODE_NO_INTERLACE;

	/* Allow 4:2:0-only modes (e.g. 4K50/60 on 300 MHz HDMI sinks) */
	if (drm_mode_is_420_only(info, mode)) {
		tmds = drm_hdmi_compute_mode_clock(mode, 8, HDMI_COLORSPACE_YUV420);
		if (!tmds)
			return MODE_ERROR;
		if (info->max_tmds_clock &&
		    tmds > (u64)info->max_tmds_clock * 1000ULL)
			return MODE_CLOCK_HIGH;
		return mso9385_hdmi_tmds_char_rate_valid(connector, mode, tmds);
	}

	status = drm_hdmi_connector_mode_valid(connector, mode);
	if (status != MODE_OK && drm_mode_is_420_also(info, mode)) {
		tmds = drm_hdmi_compute_mode_clock(mode, 8, HDMI_COLORSPACE_YUV420);
		if (tmds && (!info->max_tmds_clock ||
			     tmds <= (u64)info->max_tmds_clock * 1000ULL))
			return mso9385_hdmi_tmds_char_rate_valid(connector, mode, tmds);
	}

	return status;
}

static const struct drm_connector_hdmi_funcs mso9385_hdmi_funcs = {
	.tmds_char_rate_valid = mso9385_hdmi_tmds_char_rate_valid,
	.clear_infoframe = mso9385_hdmi_clear_infoframe,
	.write_infoframe = mso9385_hdmi_write_infoframe,
};

static int mso9385_hdmi_atomic_check(struct drm_connector *connector,
				     struct drm_atomic_state *state)
{
	struct mso9385_gop *gop = conn_to_gop(connector);
	struct drm_connector_state *old = drm_atomic_get_old_connector_state(state, connector);
	struct drm_connector_state *new = drm_atomic_get_new_connector_state(state, connector);
	struct drm_crtc_state *crtc_state;
	struct hdmi_avi_infoframe *avi;
	u8 eotf = HDMI_EOTF_TRADITIONAL_GAMMA_SDR;
	int ret;

	if (new->hdr_output_metadata && !gop->hdmitx_hdr_base)
		return -EINVAL;
	if (new->hdr_output_metadata) {
		const struct hdr_output_metadata *metadata = new->hdr_output_metadata->data;

		if (metadata->metadata_type != HDMI_STATIC_METADATA_TYPE1 ||
		    metadata->hdmi_metadata_type1.metadata_type != HDMI_STATIC_METADATA_TYPE1)
			return -EINVAL;
		eotf = metadata->hdmi_metadata_type1.eotf;
		if (eotf != HDMI_EOTF_TRADITIONAL_GAMMA_SDR &&
		    eotf != HDMI_EOTF_SMPTE_ST2084 && eotf != HDMI_EOTF_BT_2100_HLG)
			return -EINVAL;
		if (eotf != HDMI_EOTF_TRADITIONAL_GAMMA_SDR &&
		    !mso9385_gop_has_cfd(gop))
			return -EINVAL;
	}
	ret = drm_atomic_helper_connector_hdmi_check(connector, state);
	if (ret || !new->crtc || !new->best_encoder)
		return ret;
	crtc_state = drm_atomic_get_new_crtc_state(state, new->crtc);
	if ((crtc_state->mode.flags & DRM_MODE_FLAG_INTERLACE) &&
	    new->hdmi.output_format == HDMI_COLORSPACE_YUV420)
		return -EINVAL;
	avi = &new->hdmi.infoframes.avi.data.avi;
	if (new->hdmi.output_format != HDMI_COLORSPACE_RGB) {
		avi->quantization_range = HDMI_QUANTIZATION_RANGE_DEFAULT;
		avi->ycc_quantization_range = HDMI_YCC_QUANTIZATION_RANGE_LIMITED;
		if (new->colorspace == DRM_MODE_COLORIMETRY_DEFAULT)
			avi->colorimetry = crtc_state->mode.vdisplay < 720 ?
				HDMI_COLORIMETRY_ITU_601 : HDMI_COLORIMETRY_ITU_709;
	} else if (new->colorspace == DRM_MODE_COLORIMETRY_SMPTE_170M_YCC ||
		   new->colorspace == DRM_MODE_COLORIMETRY_BT709_YCC) {
		avi->colorimetry = HDMI_COLORIMETRY_NONE;
	}
	if (old->colorspace != new->colorspace)
		crtc_state->mode_changed = true;
	if (mso9385_gop_output_eotf(old) != eotf)
		crtc_state->color_mgmt_changed = true;
	return 0;
}

/* -------------------------------------------------------------------------
 * HDMI Audio TX (ACR / Channel Status / InfoFrame) & HwDma_Reader1 ASoC PCM
 * ------------------------------------------------------------------------- */

#if IS_ENABLED(CONFIG_SND_SOC)

struct mso9385_aud_reg {
	u32 reg;
	u8 mask;
	u8 val;
};

#define AUD_REG_DELAY	0xffffff

static void __iomem *mso9385_aud_reg_addr(struct mso9385_gop *gop, u32 reg24)
{
	if (reg24 >= 0x112900 && reg24 < 0x113000)
		return gop->aud_mad_base + (((reg24 - 0x112900) << 1) - (reg24 & 1));
	if (reg24 >= 0x163c00 && reg24 < 0x163f00)
		return gop->aud_clk_base + (((reg24 - 0x163c00) << 1) - (reg24 & 1));

	return NULL;
}

static u8 mso9385_aud_rb(struct mso9385_gop *gop, u32 reg24)
{
	void __iomem *addr = mso9385_aud_reg_addr(gop, reg24);

	return addr ? readb(addr) : 0;
}

static void mso9385_aud_wb(struct mso9385_gop *gop, u32 reg24, u8 mask, u8 val)
{
	void __iomem *addr = mso9385_aud_reg_addr(gop, reg24);
	u8 orig;

	if (!addr)
		return;

	if (mask == 0xff) {
		writeb(val, addr);
	} else {
		orig = readb(addr);
		writeb((orig & ~mask) | (val & mask), addr);
	}
}

static void mso9385_aud_w16(struct mso9385_gop *gop, u32 reg24, u16 mask, u16 val)
{
	void __iomem *addr = mso9385_aud_reg_addr(gop, reg24 & ~1U);
	u16 orig;

	if (!addr)
		return;

	if (mask == 0xffff) {
		writew(val, addr);
	} else {
		orig = readw(addr);
		writew((orig & ~mask) | (val & mask), addr);
	}
}

static void mso9385_aud_write_tbl(struct mso9385_gop *gop,
				  const struct mso9385_aud_reg *tbl,
				  size_t count)
{
	size_t i;

	for (i = 0; i < count; i++) {
		if (tbl[i].reg == AUD_REG_DELAY) {
			if (tbl[i].val)
				msleep(tbl[i].val);
			continue;
		}
		mso9385_aud_wb(gop, tbl[i].reg, tbl[i].mask, tbl[i].val);
	}
}

/*
 * Hardware audio clock, PLL, synthesizer, MIU arbiter and output mux init
 * sequence (AudioPreInitTbl_Clock_0 + Clock_1 + AudioInitTbl subset).
 */
static const struct mso9385_aud_reg mso9385_aud_init_seq[] = {
	/* Audio PLL (345.6 MHz / 7200 = 48 kHz base) and master audio clocks */
	{ 0x112c9e, 0xff, 0x20 }, { 0x112c9f, 0xff, 0x1c },
	{ 0x112c9c, 0xff, 0x00 }, { 0x112c9d, 0xff, 0xc0 },
	{ 0x112ca0, 0xff, 0x20 }, { 0x112ca1, 0xff, 0x1c },
	{ 0x112c9c, 0xff, 0x00 }, { 0x112c9d, 0xff, 0x80 },
	{ 0x112ca2, 0x18, 0x18 },
	{ 0x112c70, 0xff, 0xd0 }, { 0x112c71, 0xff, 0x12 },
	{ 0x112c76, 0xff, 0x00 }, { 0x112c77, 0xff, 0x03 },
	{ 0x163c61, 0x1b, 0x08 }, { 0x163c60, 0x5f, 0x5f },
	{ 0x163c60, 0x80, 0x00 }, { 0x163c60, 0x80, 0x80 }, { 0x163c60, 0x80, 0x00 },
	{ 0x163c63, 0x1b, 0x0a }, { 0x163c62, 0x5f, 0x5f },
	{ 0x163c62, 0x80, 0x00 }, { 0x163c62, 0x80, 0x80 }, { 0x163c62, 0x80, 0x00 },
	{ 0x112ca4, 0xff, 0xff }, { 0x112ca5, 0xff, 0x1f },
	{ 0x112cb2, 0x90, 0x90 }, { 0x112cb3, 0x60, 0x60 },
	{ 0x112ccb, 0x3c, 0x3c },
	{ 0x163e04, 0x07, 0x05 },
	{ 0x112b58, 0xff, 0xff }, { 0x112b59, 0xff, 0x01 },
	{ 0x112b55, 0xf0, 0xf0 },
	{ 0x112b46, 0xff, 0x00 }, { 0x112b47, 0xff, 0xff },
	{ 0x112b56, 0xff, 0x30 }, { 0x112b57, 0xff, 0x00 },
	{ 0x112c6e, 0xff, 0x88 },
	{ 0x112b50, 0xff, 0x00 }, { 0x112b51, 0xff, 0x00 },
	{ 0x112b60, 0xff, 0xc0 }, { 0x112b61, 0xff, 0x38 },
	{ 0x112b62, 0xff, 0x38 }, { 0x112b63, 0xff, 0x38 },
	{ 0x112b40, 0xff, 0x4e }, { 0x112b41, 0xff, 0x00 },
	{ 0x112b54, 0xff, 0x00 }, { 0x112b55, 0xff, 0x01 },
	{ 0x112b52, 0xff, 0x00 }, { 0x112b53, 0xff, 0x00 },
	{ 0x112b40, 0xff, 0x0c }, { 0x112b41, 0xff, 0x00 },
	{ 0x112b54, 0x01, 0x01 },
	/* Master audio soft-reset release (AudioPreInitTbl_Clock_1) */
	{ 0x112c00, 0xff, 0x0d }, { 0x112c01, 0xff, 0x7f },
	{ 0x112c00, 0xff, 0x0f }, { 0x112c01, 0xff, 0x7f },
	{ 0x112c00, 0xff, 0x0d }, { 0x112c01, 0xff, 0x7f },
	{ 0x112c00, 0xff, 0x00 }, { 0x112c01, 0xff, 0x00 },
	{ 0x112cdc, 0xff, 0xf0 }, { 0x112cdd, 0xff, 0x3f },
	{ 0x112cde, 0xff, 0x00 }, { 0x112cdf, 0xff, 0x00 },
	{ 0x112ce6, 0xff, 0x01 }, { 0x112ce7, 0xff, 0x00 },
	{ 0x112ce8, 0xff, 0x00 }, { 0x112ce9, 0xff, 0x80 },
	{ 0x112cec, 0xff, 0x10 }, { 0x112ced, 0xff, 0x00 },
	{ 0x112cee, 0xff, 0x00 }, { 0x112cef, 0xff, 0x00 },
	{ AUD_REG_DELAY, 0, 1 },
	{ 0x112cde, 0xff, 0x00 }, { 0x112cdf, 0xff, 0x08 },
	{ 0x112cec, 0xff, 0x08 }, { 0x112ced, 0xff, 0x00 },
	{ 0x112cee, 0xff, 0x00 }, { 0x112cef, 0xff, 0x10 },
	{ AUD_REG_DELAY, 0, 1 },
	{ 0x112ce6, 0xff, 0x00 }, { 0x112ce7, 0xff, 0x00 },
	{ 0x112cdc, 0xff, 0x00 }, { 0x112cdd, 0xff, 0x00 },
	{ 0x112ce8, 0xff, 0x00 }, { 0x112ce9, 0xff, 0x00 },
	{ 0x112cec, 0xff, 0x00 }, { 0x112ced, 0xff, 0x00 },
	{ 0x112cee, 0xff, 0x00 }, { 0x112cef, 0xff, 0x00 },
	/* Load nominal 48 kHz synthesizers (0x1194) including HDMI-TX */
	{ 0x112bcf, 0x40, 0x40 }, { 0x112bcf, 0x80, 0x80 },
	{ 0x112bd6, 0xff, 0x94 }, { 0x112bd7, 0xff, 0x11 },
	{ 0x112bd8, 0xff, 0x00 }, { 0x112bd9, 0xff, 0x00 },
	{ 0x112c48, 0x80, 0x80 }, { 0x112bcf, 0xc0, 0x00 },
	{ 0x112c44, 0xff, 0x10 }, { 0x112c45, 0xff, 0x32 },
	{ 0x112c46, 0xff, 0x00 }, { 0x112c47, 0xff, 0x00 },
	{ 0x112c48, 0x1f, 0x18 },
	{ 0x112ca4, 0x0c, 0x0c },
	{ 0x112c02, 0xff, 0x1f }, { 0x112c03, 0xff, 0xc0 },
	{ 0x112cae, 0xff, 0x0e }, { 0x112caf, 0xff, 0x40 },
	{ 0x112c0a, 0xff, 0x70 }, { 0x112c0b, 0xff, 0x13 },
	{ 0x112cda, 0xff, 0x2b }, { 0x112cdb, 0xff, 0x03 },
	{ 0x112cda, 0xff, 0x28 }, { 0x112cdb, 0xff, 0x03 },
	{ 0x112cf2, 0xff, 0x21 }, { 0x112cf3, 0xff, 0x0f },
	/* Enable I2S/DMA/HDMI audio clocks and reset FIFOs */
	{ 0x112c90, 0x5f, 0x00 },
	{ 0x112c8c, 0x7f, 0x22 },
	{ 0x112c8d, 0xcb, 0xc8 }, { AUD_REG_DELAY, 0, 1 }, { 0x112c8d, 0x48, 0x00 },
	{ 0x112c8b, 0xbf, 0x80 },
	{ 0x112c8a, 0xff, 0xf0 }, { AUD_REG_DELAY, 0, 1 }, { 0x112c8a, 0x60, 0x00 },
	{ 0x112c5f, 0xff, 0xc0 },
	{ 0x112c5e, 0xff, 0xf0 }, { AUD_REG_DELAY, 0, 1 }, { 0x112c5e, 0x60, 0x00 },
	{ 0x112c5e, 0x90, 0x90 },
	{ 0x112cee, 0xff, 0x03 }, { 0x112cef, 0xff, 0x03 },
	{ 0x112cec, 0xff, 0x00 }, { 0x112ced, 0xff, 0x18 },
	{ 0x112c94, 0x01, 0x01 }, { 0x112c95, 0x01, 0x01 },
	{ 0x112c96, 0x01, 0x01 }, { 0x112c97, 0x01, 0x01 },
	{ 0x112c98, 0x01, 0x01 }, { 0x112c99, 0x01, 0x01 },
	{ 0x112c9a, 0x01, 0x01 }, { 0x112c9b, 0x01, 0x01 },
	/* Audio MIU arbiter & DMA request bridge (112a / 112f / 163d / 163e) */
	{ 0x112aa2, 0xe0, 0x80 },
	{ 0x112a44, 0xff, 0x00 }, { 0x112a45, 0xff, 0x80 },
	{ 0x112ac4, 0xff, 0x00 }, { 0x112ac5, 0xff, 0x80 },
	{ 0x112a21, 0x04, 0x00 }, { 0x112aa1, 0x04, 0x00 },
	{ 0x163d03, 0x60, 0x20 }, { 0x163d07, 0x60, 0x20 },
	{ 0x112940, 0x20, 0x00 },
	{ 0x163e06, 0x0f, 0x0f }, { 0x163e07, 0x0f, 0x0f },
	{ 0x112f68, 0xff, 0xff }, { 0x112f69, 0xff, 0xff },
	{ 0x112f66, 0xff, 0x00 }, { 0x112f67, 0xff, 0x00 },
	{ 0x112f64, 0xff, 0x00 }, { 0x112f65, 0xff, 0x04 },
	{ 0x112f62, 0xff, 0x08 }, { 0x112f63, 0xff, 0x20 },
	{ 0x112f60, 0xff, 0x15 }, { 0x112f61, 0xff, 0x80 },
	{ 0x112f88, 0xff, 0xff }, { 0x112f89, 0xff, 0xff },
	{ 0x112f86, 0xff, 0x00 }, { 0x112f87, 0xff, 0x00 },
	{ 0x112f84, 0xff, 0x00 }, { 0x112f85, 0xff, 0x04 },
	{ 0x112f82, 0xff, 0x08 }, { 0x112f83, 0xff, 0x20 },
	{ 0x112f80, 0xff, 0x15 }, { 0x112f81, 0xff, 0x80 },
	{ 0x163d88, 0xff, 0xff }, { 0x163d89, 0xff, 0xff },
	{ 0x163d86, 0xff, 0x00 }, { 0x163d87, 0xff, 0x00 },
	{ 0x163d84, 0xff, 0x00 }, { 0x163d85, 0xff, 0x04 },
	{ 0x163d82, 0xff, 0x08 }, { 0x163d83, 0xff, 0x20 },
	{ 0x163d80, 0xff, 0x15 }, { 0x163d81, 0xff, 0x80 },
	{ 0x163da8, 0xff, 0xff }, { 0x163da9, 0xff, 0xff },
	{ 0x163da6, 0xff, 0x00 }, { 0x163da7, 0xff, 0x00 },
	{ 0x163da4, 0xff, 0x00 }, { 0x163da5, 0xff, 0x04 },
	{ 0x163da2, 0xff, 0x08 }, { 0x163da3, 0xff, 0x20 },
	{ 0x163da0, 0xff, 0x15 }, { 0x163da1, 0xff, 0x80 },
	{ 0x163e28, 0xff, 0xff }, { 0x163e29, 0xff, 0xff },
	{ 0x163e26, 0xff, 0x00 }, { 0x163e27, 0xff, 0x00 },
	{ 0x163e24, 0xff, 0x00 }, { 0x163e25, 0xff, 0x04 },
	{ 0x163e22, 0xff, 0x08 }, { 0x163e23, 0xff, 0x20 },
	{ 0x163e20, 0xff, 0x15 }, { 0x163e21, 0xff, 0x80 },
	{ 0x112a58, 0x02, 0x00 }, { 0x112ad8, 0x02, 0x00 },
	/* Output stage & HDMI-TX internal audio path (CH6 = HwDma_Reader1) */
	{ 0x112d01, 0xff, 0x0c }, { 0x112d03, 0xff, 0x0c },
	{ 0x112d05, 0xff, 0x0c }, { 0x112d07, 0xff, 0x0c },
	{ 0x112d09, 0xff, 0x0c }, { 0x112d0b, 0xff, 0x0c },
	{ 0x112d0f, 0xff, 0x0c },
	{ 0x112d20, 0x80, 0x00 }, { 0x112d21, 0xff, 0xc8 },
	{ 0x112d22, 0x3f, 0x3f }, { 0x112d23, 0x01, 0x01 },
	{ 0x112d31, 0x02, 0x00 },
	{ 0x112b42, 0xff, 0x00 },
	{ 0x112d50, 0xff, 0xff }, { 0x112d51, 0xff, 0xff },
	{ 0x112d52, 0xff, 0xff }, { 0x112d53, 0xff, 0xff },
	{ 0x112d54, 0xff, 0x45 }, { 0x112d55, 0xff, 0x05 },
	{ 0x112d5d, 0xff, 0x0c },
	{ 0x112d8e, 0xff, 0x00 }, { 0x112d8f, 0xff, 0x00 },
	{ 0x112dc0, 0xff, 0xb5 }, { 0x112dc1, 0xff, 0x00 },
	{ 0x112c58, 0x04, 0x04 },
	/* Route HwDma_Reader1 (0x8f) to DSP2 CH6 (0x112c67) */
	{ 0x112c60, 0xff, 0x80 }, { 0x112c61, 0xff, 0x80 },
	{ 0x112c62, 0xff, 0x80 }, { 0x112c63, 0xff, 0x87 },
	{ 0x112c64, 0xff, 0x80 }, { 0x112c65, 0xff, 0x80 },
	{ 0x112c66, 0xff, 0x80 }, { 0x112c67, 0xff, 0x8f },
	{ 0x112c68, 0xff, 0x80 }, { 0x112c69, 0xff, 0x83 },
	{ 0x112c6a, 0xff, 0x80 }, { 0x112c6b, 0xff, 0x87 },
	/* Reset & enable audio MIU request interface */
	{ 0x112a20, 0x40, 0x40 }, { AUD_REG_DELAY, 0, 1 }, { 0x112a20, 0x40, 0x00 },
};

/*
 * utpa2k.ko: _HAL_AUDIO_LineOut_HwEnable (0x2e5d60), .rodata
 * AudioLineOutPowerOnTbl (0x245c8) / PowerDownTbl (0x246c0).
 * The vendor interpreter skips the two 0xffffff/0xff/1 records: only
 * marker mask 1 requests a delay. Keep the actual register-write order.
 * This block is also the DAC clock/power domain; do not gate shared DSP,
 * HwDma_Reader1, HDMI or Audio R2 clocks when switching an analog output.
 */
static const struct mso9385_aud_reg mso9385_lineout_on_seq[] = {
	{ 0x112cdc, 0xff, 0xf0 }, { 0x112cdd, 0xff, 0x3f },
	{ 0x112cde, 0xff, 0x00 }, { 0x112cdf, 0xff, 0x00 },
	{ 0x112ce6, 0xff, 0x01 }, { 0x112ce7, 0xff, 0x00 },
	{ 0x112ce8, 0xff, 0x00 }, { 0x112ce9, 0xff, 0x80 },
	{ 0x112cec, 0xff, 0x10 }, { 0x112ced, 0xff, 0x00 },
	{ 0x112cee, 0xff, 0x00 }, { 0x112cef, 0xff, 0x00 },
	{ 0x112cde, 0xff, 0x00 }, { 0x112cdf, 0xff, 0x08 },
	{ 0x112cec, 0xff, 0x08 }, { 0x112ced, 0xff, 0x00 },
	{ 0x112cee, 0xff, 0x00 }, { 0x112cef, 0xff, 0x10 },
	{ 0x112ce6, 0xff, 0x00 }, { 0x112ce7, 0xff, 0x00 },
	{ 0x112cdc, 0xff, 0x00 }, { 0x112cdd, 0xff, 0x00 },
	{ 0x112ce8, 0xff, 0x00 }, { 0x112ce9, 0xff, 0x00 },
	{ 0x112cec, 0xff, 0x00 }, { 0x112ced, 0xff, 0x00 },
	{ 0x112cee, 0xff, 0x00 }, { 0x112cef, 0xff, 0x00 },
};

static const struct mso9385_aud_reg mso9385_lineout_off_seq[] = {
	{ 0x112cec, 0x18, 0x18 }, { 0x112ce9, 0xc0, 0xc0 },
	{ 0x112ce9, 0x30, 0x20 }, { 0x112cec, 0x08, 0x00 },
	{ 0x112ce9, 0x40, 0x00 }, { 0x112ce9, 0x30, 0x00 },
	{ 0x112cdc, 0x30, 0x30 }, { 0x112cdd, 0x22, 0x22 },
	{ 0x112cdf, 0x08, 0x08 }, { 0x112ce6, 0x01, 0x01 },
};

/* init_lock protects the cached controls and analog register sequences. */
static void mso9385_audio_lineout_power(struct mso9385_gop *gop, bool enable)
{
	unsigned int i;

	/* Digital DAC mute replaces the board-specific vendor mute GPIO. */
	for (i = 0; i < ARRAY_SIZE(gop->audio.dac_enabled); i++)
		mso9385_aud_wb(gop, 0x112d01 + 2 * i, 0x80, 0x80);
	if (enable)
		mso9385_aud_write_tbl(gop, mso9385_lineout_on_seq,
				      ARRAY_SIZE(mso9385_lineout_on_seq));
	else
		mso9385_aud_write_tbl(gop, mso9385_lineout_off_seq,
				      ARRAY_SIZE(mso9385_lineout_off_seq));
	gop->audio.lineout_powered = enable;
}

static void mso9385_audio_dac_apply(struct mso9385_gop *gop, unsigned int dac)
{
	struct mso9385_audio *aud = &gop->audio;
	u32 volume_reg = 0x112d00 + 2 * dac;
	unsigned int shift = (dac & 1) * 4;
	u8 source = aud->dac_route[dac] ? 6 : 5;

	/*
	 * HAL_AUDIO_SetInternalPath (0x2e3e04): outputs 0..3 are the
	 * four nibbles in 0x112d50/51. CH6/CH5 select values are 5/6.
	 * Do not change 0x112c65/67 (source-owned DSP inputs), 0x112d54
	 * (HDMI mux), or any R2 SHM/Non-PCM state here.
	 */
	mso9385_aud_wb(gop, volume_reg + 1, 0x80, 0x80);
	mso9385_aud_wb(gop, 0x112d50 + dac / 2, 0x0f << shift,
			 source << shift);
	/* HAL_SOUND_AbsoluteVolume: coarse [14:8], fine [7:5], mute [15]. */
	mso9385_aud_wb(gop, volume_reg + 1, 0x7f, 127 - aud->dac_volume[dac]);
	mso9385_aud_wb(gop, volume_reg, 0xe0, 0);
	mso9385_aud_wb(gop, 0x112d22, BIT(dac), BIT(dac));
	mso9385_aud_wb(gop, volume_reg + 1, 0x80,
			 aud->dac_enabled[dac] &&
			 (aud->dac_route[dac] || !aud->tx_nonpcm) ? 0 : 0x80);
}

static struct mso9385_gop *mso9385_audio_control_gop(struct snd_kcontrol *kctl)
{
	return dev_get_drvdata(snd_soc_kcontrol_component(kctl)->dev);
}

static int mso9385_dac_switch_get(struct snd_kcontrol *kctl,
				struct snd_ctl_elem_value *value)
{
	struct mso9385_audio *aud = &mso9385_audio_control_gop(kctl)->audio;

	mutex_lock(&aud->init_lock);
	value->value.integer.value[0] = aud->dac_enabled[kctl->private_value];
	mutex_unlock(&aud->init_lock);
	return 0;
}

static int mso9385_dac_switch_put(struct snd_kcontrol *kctl,
				struct snd_ctl_elem_value *value)
{
	struct mso9385_gop *gop = mso9385_audio_control_gop(kctl);
	struct mso9385_audio *aud = &gop->audio;
	unsigned int dac = kctl->private_value, i;
	bool enable = !!value->value.integer.value[0], any = false;
	u8 status;
	int ret = 0;

	mutex_lock(&aud->init_lock);
	if (enable == aud->dac_enabled[dac])
		goto out;
	/*
	 * Attach to an already booted source; a mixer operation must never
	 * reset the shared DSP or start/reconfigure a decoder/HDMI stream.
	 * Start PCM or ADEC before enabling a DAC for the first time.
	 */
	status = mso9385_aud_rb(gop, 0x112eae);
	if (enable && status != 0xe3 && status != 0xf2) {
		ret = -EAGAIN;
		goto out;
	}
	aud->dac_enabled[dac] = enable;
	for (i = 0; i < ARRAY_SIZE(aud->dac_enabled); i++)
		any |= aud->dac_enabled[i];
	if (any && !aud->lineout_powered)
		mso9385_audio_lineout_power(gop, true);
	mso9385_audio_dac_apply(gop, dac);
	if (!any)
		mso9385_audio_lineout_power(gop, false);
	ret = 1;
out:
	mutex_unlock(&aud->init_lock);
	return ret;
}

static int mso9385_dac_volume_info(struct snd_kcontrol *kctl,
				 struct snd_ctl_elem_info *info)
{
	info->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	info->count = 1;
	info->value.integer.min = 0;
	info->value.integer.max = 127;
	return 0;
}

static int mso9385_dac_volume_get(struct snd_kcontrol *kctl,
				struct snd_ctl_elem_value *value)
{
	struct mso9385_audio *aud = &mso9385_audio_control_gop(kctl)->audio;

	mutex_lock(&aud->init_lock);
	value->value.integer.value[0] = aud->dac_volume[kctl->private_value];
	mutex_unlock(&aud->init_lock);
	return 0;
}

static int mso9385_dac_volume_put(struct snd_kcontrol *kctl,
				struct snd_ctl_elem_value *value)
{
	struct mso9385_gop *gop = mso9385_audio_control_gop(kctl);
	struct mso9385_audio *aud = &gop->audio;
	unsigned int dac = kctl->private_value;
	long volume = value->value.integer.value[0];
	int changed;

	if (volume < 0 || volume > 127)
		return -EINVAL;
	mutex_lock(&aud->init_lock);
	changed = volume != aud->dac_volume[dac];
	if (changed) {
		aud->dac_volume[dac] = volume;
		if (aud->dac_enabled[dac])
			mso9385_audio_dac_apply(gop, dac);
	}
	mutex_unlock(&aud->init_lock);
	return changed;
}

static int mso9385_dac_route_info(struct snd_kcontrol *kctl,
				struct snd_ctl_elem_info *info)
{
	static const char * const sources[] = { "PCM (CH6)", "DEC0 (CH5)" };

	return snd_ctl_enum_info(info, 1, ARRAY_SIZE(sources), sources);
}

static int mso9385_dac_route_get(struct snd_kcontrol *kctl,
			       struct snd_ctl_elem_value *value)
{
	struct mso9385_audio *aud = &mso9385_audio_control_gop(kctl)->audio;

	mutex_lock(&aud->init_lock);
	value->value.enumerated.item[0] = aud->dac_route[kctl->private_value];
	mutex_unlock(&aud->init_lock);
	return 0;
}

static int mso9385_dac_route_put(struct snd_kcontrol *kctl,
			       struct snd_ctl_elem_value *value)
{
	struct mso9385_gop *gop = mso9385_audio_control_gop(kctl);
	struct mso9385_audio *aud = &gop->audio;
	unsigned int dac = kctl->private_value;
	unsigned int route = value->value.enumerated.item[0];
	int changed;

	if (route > 1)
		return -EINVAL;
	mutex_lock(&aud->init_lock);
	changed = route != aud->dac_route[dac];
	if (changed) {
		aud->dac_route[dac] = route;
		if (aud->dac_enabled[dac])
			mso9385_audio_dac_apply(gop, dac);
	}
	mutex_unlock(&aud->init_lock);
	return changed;
}

/* Keep DAC numbering explicit: connector-to-DAC wiring is board-specific. */
#define MSO9385_DAC_CONTROLS(n) \
	{ .iface = SNDRV_CTL_ELEM_IFACE_MIXER, \
	  .name = "DAC" #n " Playback Switch", .private_value = n, \
	  .info = snd_ctl_boolean_mono_info, .get = mso9385_dac_switch_get, \
	  .put = mso9385_dac_switch_put }, \
	{ .iface = SNDRV_CTL_ELEM_IFACE_MIXER, \
	  .name = "DAC" #n " Playback Volume", .private_value = n, \
	  .info = mso9385_dac_volume_info, .get = mso9385_dac_volume_get, \
	  .put = mso9385_dac_volume_put }, \
	{ .iface = SNDRV_CTL_ELEM_IFACE_MIXER, \
	  .name = "DAC" #n " Playback Route", .private_value = n, \
	  .info = mso9385_dac_route_info, .get = mso9385_dac_route_get, \
	  .put = mso9385_dac_route_put }

static const struct snd_kcontrol_new mso9385_audio_controls[] = {
	MSO9385_DAC_CONTROLS(0),
	MSO9385_DAC_CONTROLS(1),
	MSO9385_DAC_CONTROLS(2),
	MSO9385_DAC_CONTROLS(3),
};

#undef MSO9385_DAC_CONTROLS

static void mso9385_audio_halt_dsp(struct mso9385_gop *gop)
{
	if (!gop->aud_mad_base || !gop->aud_clk_base)
		return;

	mso9385_aud_wb(gop, 0x112cb2, 0x01, 0x00);
	mso9385_aud_wb(gop, 0x112980, 0xff, 0x00);
	gop->audio.dsp_loaded = false;
}

static void mso9385_audio_init_r2_shm(u8 *base)
{
	static const struct {
		u16 off;
		u32 val;
	} shm_init[] = {
		{ 496, 9000 }, { 500, 6750 }, { 504, 6750 },
		{ 524, 0x11940000 }, { 528, 96 }, { 532, 96 },
		{ 540, 1 }, { 548, 4608 }, { 564, 1 },
		{ 568, 100 }, { 572, 100 }, { 580, 0x7fffffff },
		{ 996, 0x7fffffff }, { 1024, 8192 }, { 1032, 19200 },
		{ 1048, 0x12345677 }, { 1104, 256 }, { 1108, 256 },
		{ 1112, 50 }, { 1120, 2 },
	};
	unsigned int it, i;

	for (it = 0; it < 2; it++) {
		u8 *blk = base + MSO9385_AUD_R2_SHM_OFF + 0x290 * (it + 1);

		for (i = 0; i < ARRAY_SIZE(shm_init); i++)
			*(__le32 *)(blk + shm_init[i].off) = cpu_to_le32(shm_init[i].val);
	}
}

/*
 * Boot the Audio R2 coprocessor (which in turn loads the SE-DSP/DSP2 sound
 * mixer into IDMA SRAM) so HwDma_Reader1 (CH6) is mixed onto HDMI-TX I2S.
 */
static void mso9385_audio_boot_dsp(struct mso9385_gop *gop)
{
	struct mso9385_audio *aud = &gop->audio;
	struct device *dev = gop->drm.dev;
	const struct firmware *fw;
	u32 r2_miu, se_miu;
	unsigned int i;
	bool ready = false;
	int ret;

	if (aud->dsp_loaded)
		return;

	ret = request_firmware(&fw, MSO9385_AUD_DSP_FW_NAME, dev);
	if (ret) {
		dev_warn_once(dev, "Audio DSP firmware '%s' unavailable (%d); HDMI audio inactive\n",
			      MSO9385_AUD_DSP_FW_NAME, ret);
		return;
	}

	if (fw->size <= MSO9385_AUD_R2_CODE2_OFF ||
	    fw->size > MSO9385_AUD_SE_DSP_OFF) {
		dev_err(dev, "Invalid Audio DSP firmware size: %zu\n", fw->size);
		release_firmware(fw);
		return;
	}

	if (!aud->dsp_dma_area) {
		struct device_node *np;
		struct reserved_mem *rmem = NULL;

		np = of_parse_phandle(dev->of_node, "memory-region", 0);
		if (np) {
			rmem = of_reserved_mem_lookup(np);
			of_node_put(np);
		}
		if (rmem && rmem->size >= MSO9385_AUD_DSP_POOL_BYTES) {
			aud->dsp_dma_area = devm_memremap(dev, rmem->base,
							  MSO9385_AUD_DSP_POOL_BYTES,
							  MEMREMAP_WC);
			if (IS_ERR(aud->dsp_dma_area)) {
				dev_err(dev, "Failed to map Audio DSP reserved memory: %ld\n",
					PTR_ERR(aud->dsp_dma_area));
				aud->dsp_dma_area = NULL;
				release_firmware(fw);
				return;
			}
			aud->dsp_dma_addr = phys_to_dma(dev, rmem->base);
			aud->dsp_from_rmem = true;
		} else {
			aud->dsp_dma_area = dma_alloc_coherent(dev,
							       MSO9385_AUD_DSP_POOL_BYTES,
							       &aud->dsp_dma_addr,
							       GFP_KERNEL);
			if (!aud->dsp_dma_area) {
				dev_err(dev, "Failed to allocate 16 MiB Audio DSP pool\n");
				release_firmware(fw);
				return;
			}
		}
	}

	r2_miu = (u32)aud->dsp_dma_addr;
	se_miu = r2_miu + MSO9385_AUD_SE_DSP_OFF;

	/* HAL_MAD2_SetMemInfo: program DSP2 (SE) & Audio R2 MIU0 windows */
	mso9385_aud_wb(gop, 0x112b41, 0x01, 0x00);
	mso9385_aud_w16(gop, 0x112a20, 0x0001, 0x0000);
	mso9385_aud_w16(gop, 0x112ddc, 0xff00, 0x0000);
	mso9385_aud_w16(gop, 0x112aa0, 0x04ff, 0x0400);

	mso9385_aud_wb(gop, 0x112a23, 0xff, (se_miu >> 4) & 0xff);
	mso9385_aud_w16(gop, 0x112a24, 0xffff, (se_miu >> 12) & 0xffff);
	mso9385_aud_w16(gop, 0x112a48, 0xffff, (se_miu >> 28) & 0xffff);
	mso9385_aud_wb(gop, 0x112aa3, 0xff, (se_miu >> 4) & 0xff);
	mso9385_aud_w16(gop, 0x112aa4, 0xffff, (se_miu >> 12) & 0xffff);
	mso9385_aud_w16(gop, 0x112ac8, 0xffff, (se_miu >> 28) & 0xffff);
	mso9385_aud_w16(gop, 0x112aa0, 0xffff, 0x0400);

	mso9385_aud_w16(gop, 0x112a2a, 0x00ff, 0x0002);
	mso9385_aud_w16(gop, 0x112a26, 0xffff, 0x0210);
	mso9385_aud_w16(gop, 0x112a28, 0xff00, 0x1f00);
	mso9385_aud_w16(gop, 0x112a2a, 0x00ff, 0x0003);
	mso9385_aud_w16(gop, 0x112a26, 0xffff, 0x0230);
	mso9385_aud_w16(gop, 0x112a28, 0xff00, 0x1f00);
	mso9385_aud_w16(gop, 0x112aaa, 0x00ff, 0x0002);
	mso9385_aud_w16(gop, 0x112aa6, 0xffff, 0x0250);
	mso9385_aud_w16(gop, 0x112aa8, 0xff00, 0x1f00);
	mso9385_aud_w16(gop, 0x112aaa, 0x00ff, 0x0003);
	mso9385_aud_w16(gop, 0x112aa6, 0xffff, 0x0270);
	mso9385_aud_w16(gop, 0x112aa8, 0xff00, 0x1f00);

	mso9385_aud_w16(gop, 0x112a90, 0xffff, (se_miu >> 12) & 0xffff);
	mso9385_aud_wb(gop, 0x112ac0, 0x0f, (se_miu >> 28) & 0x0f);

	mso9385_aud_w16(gop, 0x112a20, 0x0040, 0x0040);
	mso9385_aud_w16(gop, 0x112a20, 0x0080, 0x0080);
	mso9385_aud_w16(gop, 0x112a20, 0x0080, 0x0000);
	mso9385_aud_w16(gop, 0x112a20, 0x0040, 0x0000);

	mso9385_aud_w16(gop, 0x112aa0, 0x0040, 0x0040);
	mso9385_aud_w16(gop, 0x112aa0, 0x0080, 0x0080);
	msleep(1);
	mso9385_aud_w16(gop, 0x112aa0, 0x0080, 0x0000);
	mso9385_aud_w16(gop, 0x112aa0, 0x0040, 0x0000);

	mso9385_aud_wb(gop, 0x112cb2, 0x01, 0x00);
	mso9385_aud_wb(gop, 0x112980, 0xff, 0x00);

	mso9385_aud_w16(gop, 0x112982, 0xffff, r2_miu & 0xffff);
	mso9385_aud_w16(gop, 0x112984, 0xffff, (r2_miu >> 16) & 0xffff);
	mso9385_aud_w16(gop, 0x112986, 0xffff, r2_miu & 0xffff);
	mso9385_aud_w16(gop, 0x112988, 0xffff, (r2_miu >> 16) & 0xffff);
	mso9385_aud_w16(gop, 0x11299a, 0xffff, 0x0000);
	mso9385_aud_w16(gop, 0x11299c, 0xffff, 0xffff);
	mso9385_aud_w16(gop, 0x11299e, 0xffff, 0x0000);
	mso9385_aud_w16(gop, 0x1129a0, 0xffff, 0xffff);
	mso9385_aud_w16(gop, 0x1129aa, 0xffff, 0x9000);
	mso9385_aud_w16(gop, 0x1129ac, 0xffff, 0xb000);
	mso9385_aud_w16(gop, 0x1129b0, 0xffff, 0x0017);
	mso9385_aud_w16(gop, 0x1129d6, 0xffff, 0x7000);

	/* Prepare DSP2 IDMA and Audio R2 mailboxes */
	mso9385_aud_wb(gop, 0x112a80, 0xff, 0x83);
	mso9385_aud_wb(gop, 0x112980, 0xff, 0x00);
	mso9385_aud_w16(gop, 0x112e9c, 0xffff, 0x0000);
	mso9385_aud_w16(gop, 0x112ddc, 0xffff, 0x0000);
	msleep(1);
	mso9385_aud_w16(gop, 0x163c44, 0xffff, 0x3213);
	mso9385_aud_wb(gop, 0x112e89, 0x01, 0x00);

	/* Populate R2 vectors, shared memory parameters, and code image */
	memcpy(aud->dsp_dma_area, fw->data, MSO9385_AUD_R2_SHM_OFF);
	memset((u8 *)aud->dsp_dma_area + MSO9385_AUD_R2_SHM_OFF, 0,
	       MSO9385_AUD_SE_DSP_OFF - MSO9385_AUD_R2_SHM_OFF);
	mso9385_audio_init_r2_shm(aud->dsp_dma_area);
	memcpy((u8 *)aud->dsp_dma_area + MSO9385_AUD_R2_CODE2_OFF,
	       fw->data + MSO9385_AUD_R2_CODE2_OFF,
	       fw->size - MSO9385_AUD_R2_CODE2_OFF);
	release_firmware(fw);

	dma_wmb();
	mstar_flush_miu_pipe();

	/* Release Audio R2 reset and wait for DSP2 load completion (0xe3) */
	mso9385_aud_wb(gop, 0x112980, 0xff, 0x27);
	mso9385_aud_wb(gop, 0x112940, 0xff, 0x10);
	mso9385_aud_wb(gop, 0x112cb2, 0x01, 0x01);

	for (i = 0; i < 250; i++) {
		if (mso9385_aud_rb(gop, 0x112eae) == 0xe3) {
			ready = true;
			break;
		}
		usleep_range(1500, 2500);
	}

	if (!ready) {
		dev_warn(dev, "Audio R2/DSP2 boot timeout (0x112eae=0x%02x, MIU=0x%08x)\n",
			 mso9385_aud_rb(gop, 0x112eae), r2_miu);
		return;
	}

	/* Complete DSP2 startup handshake (HAL_MAD2_SetMcuCmd(0xf3)) */
	mso9385_aud_w16(gop, 0x112e9c, 0xffff, 0x00f3);
	mso9385_aud_w16(gop, 0x112e9c, 0xffff, 0x00f3);
	mso9385_aud_w16(gop, 0x112ddc, 0xff00, 0xf300);

	/* Ensure CH6 (HwDma_Reader1) -> HDMI-TX/SPDIF-TX path is active & unmuted */
	mso9385_aud_wb(gop, 0x112c67, 0xff, 0x8f);
	mso9385_aud_wb(gop, 0x112d0b, 0xff, 0x0c);
	mso9385_aud_wb(gop, 0x112d0f, 0xff, 0x0c);
	mso9385_aud_wb(gop, 0x112d8e, 0xff, 0x00);
	mso9385_aud_wb(gop, 0x112d8f, 0xff, 0x00);
	mso9385_aud_wb(gop, 0x112d54, 0xff, 0x45);
	mso9385_aud_wb(gop, 0x112d55, 0xff, 0x05);

	aud->dsp_loaded = true;
	dev_info(dev, "Audio R2/DSP2 ready at MIU 0x%08x (%u ms)\n",
		 r2_miu, i * 2);
}

static void mso9385_audio_hw_init(struct mso9385_gop *gop)
{
	struct mso9385_audio *aud = &gop->audio;

	if (!gop->aud_mad_base || !gop->aud_clk_base)
		return;

	mutex_lock(&aud->init_lock);
	if (!aud->hw_inited) {
		mso9385_aud_write_tbl(gop, mso9385_aud_init_seq,
				      ARRAY_SIZE(mso9385_aud_init_seq));
		aud->hw_inited = true;
		if (aud->lineout_powered) {
			unsigned int i;

			mso9385_audio_lineout_power(gop, true);
			for (i = 0; i < ARRAY_SIZE(aud->dac_enabled); i++)
				mso9385_audio_dac_apply(gop, i);
		}
	}
	if (!aud->dsp_loaded)
		mso9385_audio_boot_dsp(gop);
	mutex_unlock(&aud->init_lock);
}

static int mso9385_audio_set_rate(struct mso9385_gop *gop, unsigned int rate,
				  unsigned int channels)
{
	u16 pll_div, dma_div;
	unsigned int pairs;

	/*
	 * Audio PLL (345.6 MHz) and HwDma_Reader1 (864.0 MHz) dividers:
	 * 32/44.1/48 kHz match HAL_AUDIO_PCM_HwDma_Reader1_Apply_Setting, and
	 * 88.2/96/176.4/192 kHz extend the same integer-floor ratios.
	 * HwDma_Reader1 clocks out one stereo pair (8 B) per dma_div tick, so
	 * multi-channel LPCM scales dma_div down by channels/2 to keep exact
	 * frame pacing.
	 */
	switch (rate) {
	case 32000:
		pll_div = 10800;	/* 345.6 MHz / 32000 */
		dma_div = 27000;	/* 864.0 MHz / 32000 */
		break;
	case 44100:
		pll_div = 7837;		/* 345.6 MHz / 44100 */
		dma_div = 19591;	/* 864.0 MHz / 44100 */
		break;
	case 48000:
		pll_div = 7200;		/* 345.6 MHz / 48000 */
		dma_div = 18000;	/* 864.0 MHz / 48000 */
		break;
	case 88200:
		pll_div = 3918;		/* 345.6 MHz / 88200 */
		dma_div = 9795;		/* 864.0 MHz / 88200 */
		break;
	case 96000:
		pll_div = 3600;		/* 345.6 MHz / 96000 */
		dma_div = 9000;		/* 864.0 MHz / 96000 */
		break;
	case 176400:
		pll_div = 1959;		/* 345.6 MHz / 176400 */
		dma_div = 4897;		/* 864.0 MHz / 176400 */
		break;
	case 192000:
		pll_div = 1800;		/* 345.6 MHz / 192000 */
		dma_div = 4500;		/* 864.0 MHz / 192000 */
		break;
	default:
		return -EINVAL;
	}

	pairs = max(channels >> 1, 1U);
	dma_div = max_t(u16, dma_div / pairs, 1);

	/* Program Audio PLL divider (sets HDMI-TX I2S MCLK/BCLK/LRCLK) */
	mso9385_aud_wb(gop, 0x112c9e, 0xff, pll_div & 0xff);
	mso9385_aud_wb(gop, 0x112c9f, 0xff, pll_div >> 8);
	mso9385_aud_wb(gop, 0x112c9c, 0xff, 0x00);
	mso9385_aud_wb(gop, 0x112c9d, 0xff, 0xc0);
	mso9385_aud_wb(gop, 0x112ca0, 0xff, pll_div & 0xff);
	mso9385_aud_wb(gop, 0x112ca1, 0xff, pll_div >> 8);
	mso9385_aud_wb(gop, 0x112c9c, 0xff, 0x00);
	mso9385_aud_wb(gop, 0x112c9d, 0xff, 0x80);

	/* Program HwDma_Reader1 sample rate divider */
	mso9385_aud_wb(gop, 0x112cb0, 0x07, 0x04);
	mso9385_aud_wb(gop, 0x112ca4, 0x20, 0x20);
	riu_update_bits(gop->aud_mad_base + AUD_HWDMA1_CFG_OFF, 0, 0x6000, 0);
	riu_write(gop->aud_mad_base + AUD_HWDMA1_RATE_OFF, 0, dma_div);

	return 0;
}

/*
 * Toggle IEC-61937 Non-PCM bitstream passthrough mode on Audio R2 SHM
 * (HAL_DEC_R2_Set_SHM_PARAM 0x4a: 1=PCM, 2=Non-PCM) and the DSP2/HDMI-TX
 * bypass registers (HAL_AUDIO_HDMI_TX_SetMode + HAL_AUDIO_HDMI_Tx_SetNonPCM).
 */
static void mso9385_audio_set_nonpcm(struct mso9385_gop *gop, bool nonpcm)
{
	struct mso9385_audio *aud = &gop->audio;
	unsigned int i;

	if (!gop->aud_mad_base || !gop->aud_clk_base)
		return;

	mutex_lock(&aud->init_lock);
	aud->tx_nonpcm = nonpcm;
	/* Never render IEC-61937 words on an analog DAC; DEC0 is independent. */
	for (i = 0; i < ARRAY_SIZE(aud->dac_enabled); i++)
		if (aud->dac_enabled[i] && !aud->dac_route[i])
			mso9385_aud_wb(gop, 0x112d01 + 2 * i, 0x80,
					 nonpcm ? 0x80 : 0);

	if (aud->dsp_dma_area) {
		u8 *shm = (u8 *)aud->dsp_dma_area + MSO9385_AUD_R2_SHM_OFF;
		__le32 mode = cpu_to_le32(nonpcm ? 2 : 1);

		*(__le32 *)(shm + 0x480 + 0x40) = mode;
		*(__le32 *)(shm + 0x710 + 0x40) = mode;
		dma_wmb();
		mstar_flush_miu_pipe();
	}

	if (nonpcm)
		mso9385_aud_wb(gop, 0x112d8e, 0x0c, 0x00);

	mso9385_aud_wb(gop, 0x112d8f, BIT(5), nonpcm ? BIT(5) : 0);
	mso9385_aud_wb(gop, 0x112c48, BIT(7), nonpcm ? BIT(7) : 0);
	mso9385_aud_wb(gop, 0x112cb1, BIT(2), nonpcm ? BIT(2) : 0);
	mutex_unlock(&aud->init_lock);
}

static void mso9385_hdmi_audio_apply_tx(struct mso9385_gop *gop,
					u64 tmds_char_rate)
{
	void __iomem *pkt = gop->hdmitx_base + HDMITX_PKT_OFF;
	void __iomem *hdcp = gop->hdmitx_base + HDMITX_HDCP_OFF;
	struct mso9385_audio *aud = &gop->audio;
	unsigned int n = 6144, cts = 0;
	u16 ch_bits, cs1;

	if (!gop->has_full_hdmitx || !aud->tx_active)
		return;

	if (!tmds_char_rate)
		tmds_char_rate = 148500000ULL;

	drm_hdmi_acr_get_n_cts(tmds_char_rate, aud->tx_rate, &n, &cts);

	ch_bits = (aud->tx_channels > 2) ? HDMITX_AUD_CH_8CH : HDMITX_AUD_CH_2CH;
	riu_update_bits(hdcp, HDMITX_HDCP_CTRL_05,
			HDMITX_AUD_SRC_MASK | HDMITX_AUD_CH_MASK,
			HDMITX_AUD_SRC_I2S | ch_bits);

	/* IEC 60958 Channel Status bytes */
	riu_write(hdcp, HDMITX_HDCP_CS0,
		  (aud->tx_nonpcm || (aud->tx_cs0 & BIT(1))) ? 0x0002 : 0x0000);
	cs1 = ((u16)(aud->tx_cs3 & 0x0f) << 8) | ((aud->tx_channels & 0x0f) << 4);
	riu_write(hdcp, HDMITX_HDCP_CS1, cs1);
	riu_write(hdcp, HDMITX_HDCP_CS2, 0x0000);

	/* Program ACR N parameter (hardware measures CTS dynamically) */
	riu_update_bits(pkt, HDMITX_PKT_CTS_HI, 0x0f00, ((n >> 16) & 0x0f) << 8);
	riu_write(pkt, HDMITX_PKT_ACR_N_LO, n & 0xffff);
	riu_update_bits(pkt, HDMITX_PKT_ACR_N2_HI, 0x000f, (n >> 16) & 0x0f);
	riu_write(pkt, HDMITX_PKT_ACR_N2_LO, n & 0xffff);
	riu_update_bits(pkt, HDMITX_PKT_AVI_HDR, HDMITX_PKT_ACR_EN, 0);
	riu_update_bits(pkt, HDMITX_PKT_AVI_HDR, HDMITX_PKT_ACR_EN,
			HDMITX_PKT_ACR_EN);

	/* Enable HDMITx audio engine (keep FIFO mute state) */
	riu_update_bits(hdcp, HDMITX_HDCP_CTRL_05, HDMITX_AUD_ON_MASK,
			aud->tx_muted ? (HDMITX_AUD_ON_VAL | HDMITX_AUD_FIFO_MUTE) :
					HDMITX_AUD_ON_VAL);
}

static int mso9385_hdmi_audio_prepare(struct drm_connector *connector,
				      struct hdmi_codec_daifmt *fmt,
				      struct hdmi_codec_params *hparms)
{
	struct mso9385_gop *gop = conn_to_gop(connector);
	struct mso9385_audio *aud = &gop->audio;
	u64 tmds_rate = connector->state ? connector->state->hdmi.tmds_char_rate : 0;
	bool nonpcm;
	int ret;

	if (!gop->has_full_hdmitx)
		return -ENODEV;

	nonpcm = (fmt && fmt->bit_fmt == SNDRV_PCM_FORMAT_IEC958_SUBFRAME_LE) ||
		 (hparms->iec.status[0] & BIT(1));
	aud->tx_rate = hparms->sample_rate;
	aud->tx_channels = hparms->channels;
	aud->tx_cs0 = hparms->iec.status[0];
	aud->tx_cs3 = hparms->iec.status[3];
	aud->tx_active = true;

	mso9385_audio_hw_init(gop);
	ret = mso9385_audio_set_rate(gop, hparms->sample_rate, hparms->channels);
	if (ret)
		return ret;
	mso9385_audio_set_nonpcm(gop, nonpcm);
	mso9385_hdmi_audio_apply_tx(gop, tmds_rate);

	return drm_atomic_helper_connector_hdmi_update_audio_infoframe(connector,
								       &hparms->cea);
}

static void mso9385_hdmi_audio_shutdown(struct drm_connector *connector)
{
	struct mso9385_gop *gop = conn_to_gop(connector);
	void __iomem *hdcp = gop->hdmitx_base + HDMITX_HDCP_OFF;

	if (!gop->has_full_hdmitx)
		return;

	mso9385_audio_set_nonpcm(gop, false);
	gop->audio.tx_active = false;
	drm_atomic_helper_connector_hdmi_clear_audio_infoframe(connector);
	riu_update_bits(hdcp, HDMITX_HDCP_CTRL_05,
			HDMITX_AUD_ON_MASK, HDMITX_AUD_OFF_VAL);
}

static int mso9385_hdmi_audio_mute_stream(struct drm_connector *connector,
					  bool enable, int direction)
{
	struct mso9385_gop *gop = conn_to_gop(connector);
	void __iomem *hdcp = gop->hdmitx_base + HDMITX_HDCP_OFF;

	if (!gop->has_full_hdmitx)
		return 0;

	gop->audio.tx_muted = enable;
	riu_update_bits(hdcp, HDMITX_HDCP_CTRL_05, HDMITX_AUD_FIFO_MUTE,
			enable ? HDMITX_AUD_FIFO_MUTE : 0);
	return 0;
}

static const struct drm_connector_hdmi_audio_funcs mso9385_hdmi_audio_funcs = {
	.prepare = mso9385_hdmi_audio_prepare,
	.shutdown = mso9385_hdmi_audio_shutdown,
	.mute_stream = mso9385_hdmi_audio_mute_stream,
};

static const unsigned int mso9385_audio_channels[] = { 2, 4, 6, 8 };

static const struct snd_pcm_hw_constraint_list mso9385_audio_ch_list = {
	.count = ARRAY_SIZE(mso9385_audio_channels),
	.list = mso9385_audio_channels,
};

static const struct snd_pcm_hardware mso9385_audio_pcm_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED |
		SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
		   SNDRV_PCM_FMTBIT_IEC958_SUBFRAME_LE,
	.rates = SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 |
		 SNDRV_PCM_RATE_48000 | SNDRV_PCM_RATE_88200 |
		 SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_176400 |
		 SNDRV_PCM_RATE_192000,
	.rate_min = 32000,
	.rate_max = 192000,
	.channels_min = 2,
	.channels_max = 8,
	.buffer_bytes_max = MSO9385_AUD_DMA_BYTES,
	.period_bytes_min = 512,
	.period_bytes_max = 65536,
	.periods_min = 2,
	.periods_max = 16,
};

static enum hrtimer_restart mso9385_audio_timer_cb(struct hrtimer *t)
{
	struct mso9385_audio *aud = container_of(t, struct mso9385_audio,
						 period_timer);
	struct snd_pcm_substream *substream = READ_ONCE(aud->substream);

	if (!READ_ONCE(aud->running) || !substream)
		return HRTIMER_NORESTART;

	hrtimer_forward_now(t, aud->period_kt);
	snd_pcm_period_elapsed(substream);

	return READ_ONCE(aud->running) ? HRTIMER_RESTART : HRTIMER_NORESTART;
}

static int mso9385_audio_pcm_open(struct snd_soc_component *comp,
				  struct snd_pcm_substream *substream)
{
	struct mso9385_gop *gop = dev_get_drvdata(comp->dev);
	struct snd_pcm_runtime *runtime = substream->runtime;
	int ret;

	snd_soc_set_runtime_hwparams(substream, &mso9385_audio_pcm_hw);

	/* Even channel counts + even frame counts guarantee whole 16-byte DMA units */
	ret = snd_pcm_hw_constraint_list(runtime, 0,
					 SNDRV_PCM_HW_PARAM_CHANNELS,
					 &mso9385_audio_ch_list);
	if (ret < 0)
		return ret;
	ret = snd_pcm_hw_constraint_step(runtime, 0,
					 SNDRV_PCM_HW_PARAM_PERIOD_SIZE, 2);
	if (ret < 0)
		return ret;
	ret = snd_pcm_hw_constraint_step(runtime, 0,
					 SNDRV_PCM_HW_PARAM_BUFFER_SIZE, 2);
	if (ret < 0)
		return ret;
	ret = snd_pcm_hw_constraint_minmax(runtime,
					   SNDRV_PCM_HW_PARAM_BUFFER_SIZE,
					   128, MSO9385_AUD_MAX_FRAMES);
	if (ret < 0)
		return ret;

	WRITE_ONCE(gop->audio.substream, substream);
	return 0;
}

static int mso9385_audio_pcm_close(struct snd_soc_component *comp,
				   struct snd_pcm_substream *substream)
{
	struct mso9385_gop *gop = dev_get_drvdata(comp->dev);

	WRITE_ONCE(gop->audio.running, false);
	hrtimer_cancel(&gop->audio.period_timer);
	mso9385_audio_set_nonpcm(gop, false);
	WRITE_ONCE(gop->audio.substream, NULL);
	return 0;
}

static int mso9385_audio_pcm_prepare(struct snd_soc_component *comp,
				     struct snd_pcm_substream *substream)
{
	struct mso9385_gop *gop = dev_get_drvdata(comp->dev);
	struct mso9385_audio *aud = &gop->audio;
	struct snd_pcm_runtime *runtime = substream->runtime;
	void __iomem *dma = gop->aud_mad_base + AUD_HWDMA1_OFF;
	u64 ring_bytes = (u64)runtime->buffer_size * runtime->channels * 4;
	dma_addr_t addr = aud->hw_dma_addr;
	u16 buf_units;
	unsigned long flags;
	int ret;

	if (ring_bytes > MSO9385_AUD_DMA_BYTES || (ring_bytes & 0xf))
		return -EINVAL;
	buf_units = ring_bytes >> 4;

	mso9385_audio_hw_init(gop);
	ret = mso9385_audio_set_rate(gop, runtime->rate, runtime->channels);
	if (ret)
		return ret;

	/* Preserve Non-PCM flag set by hdmi_audio_prepare (e.g. S16_LE + AES0=0x06) */
	mso9385_audio_set_nonpcm(gop,
			 runtime->format == SNDRV_PCM_FORMAT_IEC958_SUBFRAME_LE ||
			 aud->tx_nonpcm);

	hrtimer_cancel(&aud->period_timer);

	spin_lock_irqsave(&aud->lock, flags);
	WRITE_ONCE(aud->running, false);
	aud->appl_ptr = 0;
	aud->hw_units_pushed = 0;
	aud->period_kt = ns_to_ktime(div_u64((u64)runtime->period_size * NSEC_PER_SEC,
					     runtime->rate));

	memset(aud->hw_dma_area, 0, ring_bytes);
	dma_wmb();
	mstar_flush_miu_pipe();

	/* Configure HwDma_Reader1 MIU0 ring buffer and reset write pointer */
	riu_write(dma, HWDMA1_CTRL, HWDMA1_CTRL_CFG);
	riu_write(dma, HWDMA1_WR_INC, 0);
	mso9385_aud_wb(gop, 0x112b8e, 0xff, (addr >> 4) & 0xff);
	riu_write(dma, HWDMA1_BASE_MID, (addr >> 12) & 0xffff);
	mso9385_aud_wb(gop, 0x112b8f, 0x0f, (addr >> 28) & 0x0f);
	riu_write(dma, HWDMA1_SIZE, buf_units);
	riu_write(dma, HWDMA1_OVERRUN, buf_units > 12 ? (buf_units - 12) : 0);
	riu_write(dma, HWDMA1_UNDERRUN, 18);

	riu_write(dma, HWDMA1_CTRL, HWDMA1_CTRL_RST);
	udelay(50);
	riu_write(dma, HWDMA1_CTRL, HWDMA1_CTRL_CFG);
	spin_unlock_irqrestore(&aud->lock, flags);

	return 0;
}

static int mso9385_audio_pcm_ack(struct snd_soc_component *comp,
				 struct snd_pcm_substream *substream)
{
	struct mso9385_gop *gop = dev_get_drvdata(comp->dev);
	struct mso9385_audio *aud = &gop->audio;
	struct snd_pcm_runtime *runtime = substream->runtime;
	void __iomem *dma = gop->aud_mad_base + AUD_HWDMA1_OFF;
	unsigned int channels = runtime->channels;
	size_t frame_bytes = channels * 4;
	snd_pcm_sframes_t delta;
	snd_pcm_uframes_t pos, rem, chunk;
	u64 units;
	unsigned long flags;

	if (!runtime->dma_area)
		return 0;

	spin_lock_irqsave(&aud->lock, flags);

	delta = runtime->control->appl_ptr - aud->appl_ptr;
	if (delta < 0)
		delta += runtime->boundary;
	/* Round down to even frame count (whole 16-byte DMA units for even ch) */
	delta &= ~1L;
	if (delta <= 0) {
		spin_unlock_irqrestore(&aud->lock, flags);
		return 0;
	}

	pos = aud->appl_ptr % runtime->buffer_size;
	rem = delta;

	while (rem > 0) {
		chunk = min_t(snd_pcm_uframes_t, rem,
			      runtime->buffer_size - pos);

		if (runtime->format == SNDRV_PCM_FORMAT_S24_LE ||
		    runtime->format == SNDRV_PCM_FORMAT_IEC958_SUBFRAME_LE) {
			memcpy((u8 *)aud->hw_dma_area + pos * frame_bytes,
			       runtime->dma_area + pos * frame_bytes,
			       chunk * frame_bytes);
		} else {
			/* Expand S16_LE samples into HwDma 32-bit [0, lo, hi, 0] slots */
			const __le16 *src = (const __le16 *)
				(runtime->dma_area + pos * channels * sizeof(*src));
			__le32 *dst = (__le32 *)
				((u8 *)aud->hw_dma_area + pos * frame_bytes);
			size_t i, n = chunk * channels;

			for (i = 0; i < n; i++)
				dst[i] = cpu_to_le32((u32)le16_to_cpu(src[i]) << 8);
		}

		pos += chunk;
		if (pos >= runtime->buffer_size)
			pos = 0;
		rem -= chunk;
	}

	dma_wmb();
	mstar_flush_miu_pipe();

	units = ((u64)delta * channels) >> 2;
	riu_write(dma, HWDMA1_WR_INC, (u16)units);
	aud->appl_ptr += delta;
	if (aud->appl_ptr >= runtime->boundary)
		aud->appl_ptr -= runtime->boundary;
	aud->hw_units_pushed += units;

	spin_unlock_irqrestore(&aud->lock, flags);
	return 0;
}

static int mso9385_audio_pcm_trigger(struct snd_soc_component *comp,
				     struct snd_pcm_substream *substream,
				     int cmd)
{
	struct mso9385_gop *gop = dev_get_drvdata(comp->dev);
	struct mso9385_audio *aud = &gop->audio;
	void __iomem *dma = gop->aud_mad_base + AUD_HWDMA1_OFF;
	unsigned long flags;

	spin_lock_irqsave(&aud->lock, flags);
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		riu_write(dma, HWDMA1_CTRL,
			  HWDMA1_CTRL_CFG | HWDMA1_CTRL_RUN | HWDMA1_CTRL_EN);
		WRITE_ONCE(aud->running, true);
		hrtimer_start(&aud->period_timer, aud->period_kt,
			      HRTIMER_MODE_REL);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		WRITE_ONCE(aud->running, false);
		hrtimer_try_to_cancel(&aud->period_timer);
		riu_write(dma, HWDMA1_CTRL, HWDMA1_CTRL_CFG);
		riu_write(dma, HWDMA1_WR_INC, 0);
		break;
	default:
		spin_unlock_irqrestore(&aud->lock, flags);
		return -EINVAL;
	}
	spin_unlock_irqrestore(&aud->lock, flags);

	return 0;
}

static int mso9385_audio_pcm_sync_stop(struct snd_soc_component *comp,
				       struct snd_pcm_substream *substream)
{
	struct mso9385_gop *gop = dev_get_drvdata(comp->dev);

	hrtimer_cancel(&gop->audio.period_timer);
	return 0;
}

static snd_pcm_uframes_t
mso9385_audio_pcm_pointer(struct snd_soc_component *comp,
			  struct snd_pcm_substream *substream)
{
	struct mso9385_gop *gop = dev_get_drvdata(comp->dev);
	struct mso9385_audio *aud = &gop->audio;
	struct snd_pcm_runtime *runtime = substream->runtime;
	void __iomem *dma = gop->aud_mad_base + AUD_HWDMA1_OFF;
	unsigned long flags;
	u16 raw_lvl;
	u64 consumed;

	spin_lock_irqsave(&aud->lock, flags);
	riu_update_bits(dma, HWDMA1_CTRL,
			HWDMA1_CTRL_LATCH_LVL, HWDMA1_CTRL_LATCH_LVL);
	raw_lvl = riu_read(dma, HWDMA1_LEVEL);
	riu_update_bits(dma, HWDMA1_CTRL, HWDMA1_CTRL_LATCH_LVL, 0);

	consumed = (aud->hw_units_pushed > raw_lvl) ?
		   (aud->hw_units_pushed - raw_lvl) : 0;
	spin_unlock_irqrestore(&aud->lock, flags);

	return (snd_pcm_uframes_t)(div_u64(consumed << 2, runtime->channels) %
				   runtime->buffer_size);
}

static int mso9385_audio_pcm_new(struct snd_soc_component *comp,
				 struct snd_soc_pcm_runtime *rtd)
{
	snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_CONTINUOUS,
				       NULL, MSO9385_AUD_DMA_BYTES,
				       MSO9385_AUD_DMA_BYTES);
	return 0;
}

static const struct snd_soc_component_driver mso9385_audio_comp_drv = {
	.name = "mso9385-hdmi-hwdma",
	.controls = mso9385_audio_controls,
	.num_controls = ARRAY_SIZE(mso9385_audio_controls),
	.open = mso9385_audio_pcm_open,
	.close = mso9385_audio_pcm_close,
	.prepare = mso9385_audio_pcm_prepare,
	.trigger = mso9385_audio_pcm_trigger,
	.sync_stop = mso9385_audio_pcm_sync_stop,
	.pointer = mso9385_audio_pcm_pointer,
	.ack = mso9385_audio_pcm_ack,
	.pcm_construct = mso9385_audio_pcm_new,
};

static struct snd_soc_dai_driver mso9385_audio_cpu_dai_drv = {
	.name = "mso9385-hdmi-hwdma",
	.playback = {
		.stream_name = "HDMI Playback",
		.channels_min = 2,
		.channels_max = 8,
		.rates = SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 |
			 SNDRV_PCM_RATE_48000 | SNDRV_PCM_RATE_88200 |
			 SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_176400 |
			 SNDRV_PCM_RATE_192000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
			   SNDRV_PCM_FMTBIT_IEC958_SUBFRAME_LE,
	},
};

static int mso9385_hdmi_audio_card_probe(struct platform_device *pdev)
{
	struct mso9385_gop *gop = dev_get_drvdata(pdev->dev.parent);
	struct mso9385_audio *aud = &gop->audio;
	struct snd_soc_dai_link *link = &aud->dai_link;
	struct snd_soc_card *card = &aud->card;

	memset(card, 0, sizeof(*card));
	memset(link, 0, sizeof(*link));

	aud->cpu.name = dev_name(pdev->dev.parent);
	aud->cpu.dai_name = mso9385_audio_cpu_dai_drv.name;
	aud->platform.name = dev_name(pdev->dev.parent);
	aud->codec.name = dev_name(&gop->connector.hdmi_audio.codec_pdev->dev);
	aud->codec.dai_name = "i2s-hifi";

	link->name = "MSO9385 HDMI";
	link->stream_name = "HDMI PCM";
	link->cpus = &aud->cpu;
	link->num_cpus = 1;
	link->codecs = &aud->codec;
	link->num_codecs = 1;
	link->platforms = &aud->platform;
	link->num_platforms = 1;
	link->dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			SND_SOC_DAIFMT_CBC_CFC;

	card->name = "mso9385-hdmi";
	card->driver_name = "mso9385-hdmi";
	card->long_name = "MStar MSO9385 HDMI Audio";
	card->dev = &pdev->dev;
	card->owner = THIS_MODULE;
	card->dai_link = link;
	card->num_links = 1;
	snd_soc_card_set_drvdata(card, gop);

	return devm_snd_soc_register_card(&pdev->dev, card);
}

static struct platform_driver mso9385_hdmi_audio_card_driver = {
	.probe = mso9385_hdmi_audio_card_probe,
	.driver = {
		.name = "mso9385-hdmi-audio",
	},
};

static void mso9385_audio_fini(void *data)
{
	struct mso9385_gop *gop = data;
	struct mso9385_audio *aud = &gop->audio;

	hrtimer_cancel(&aud->period_timer);
	if (aud->card_pdev) {
		platform_device_unregister(aud->card_pdev);
		aud->card_pdev = NULL;
	}
	if (aud->lineout_powered)
		mso9385_audio_lineout_power(gop, false);
	mso9385_audio_halt_dsp(gop);
	if (aud->dsp_dma_area && !aud->dsp_from_rmem) {
		dma_free_coherent(gop->drm.dev, MSO9385_AUD_DSP_POOL_BYTES,
				  aud->dsp_dma_area, aud->dsp_dma_addr);
		aud->dsp_dma_area = NULL;
	}
}

static int mso9385_audio_init(struct mso9385_gop *gop, struct device *dev)
{
	struct mso9385_audio *aud = &gop->audio;
	int ret;

	if (!gop->has_full_hdmitx || !gop->aud_mad_base || !gop->aud_clk_base)
		return 0;

	mutex_init(&aud->init_lock);
	spin_lock_init(&aud->lock);
	hrtimer_setup(&aud->period_timer, mso9385_audio_timer_cb,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL);

	aud->hw_dma_area = dmam_alloc_coherent(dev, MSO9385_AUD_DMA_BYTES,
					       &aud->hw_dma_addr, GFP_KERNEL);
	if (!aud->hw_dma_area)
		return -ENOMEM;

	ret = drm_connector_hdmi_audio_init(&gop->connector, dev,
					    &mso9385_hdmi_audio_funcs,
					    8,
					    SNDRV_PCM_FMTBIT_S16_LE |
					    SNDRV_PCM_FMTBIT_S24_LE |
					    SNDRV_PCM_FMTBIT_IEC958_SUBFRAME_LE,
					    false, -1);
	if (ret) {
		dev_warn(dev, "HDMI audio codec init failed: %d\n", ret);
		return 0;
	}

	ret = devm_snd_soc_register_component(dev, &mso9385_audio_comp_drv,
					      &mso9385_audio_cpu_dai_drv, 1);
	if (ret) {
		dev_warn(dev, "HDMI audio CPU DAI registration failed: %d\n", ret);
		return 0;
	}

	/*
	 * Register a child platform device so the driver core can defer card
	 * binding until hdmi-audio-codec probes, without deferring DRM/fbcon.
	 */
	aud->card_pdev = platform_device_register_resndata(dev,
							   "mso9385-hdmi-audio",
							   PLATFORM_DEVID_NONE,
							   NULL, 0, NULL, 0);
	if (IS_ERR(aud->card_pdev)) {
		dev_warn(dev, "HDMI audio card device failed: %ld\n",
			 PTR_ERR(aud->card_pdev));
		aud->card_pdev = NULL;
		return 0;
	}

	return devm_add_action_or_reset(dev, mso9385_audio_fini, gop);
}

static int mso9385_audio_driver_register(void)
{
	return platform_driver_register(&mso9385_hdmi_audio_card_driver);
}

static void mso9385_audio_driver_unregister(void)
{
	platform_driver_unregister(&mso9385_hdmi_audio_card_driver);
}

#else /* !CONFIG_SND_SOC */

static void mso9385_audio_halt_dsp(struct mso9385_gop *gop)
{
}

static void mso9385_hdmi_audio_apply_tx(struct mso9385_gop *gop,
					u64 tmds_char_rate)
{
}

static int mso9385_audio_init(struct mso9385_gop *gop, struct device *dev)
{
	return 0;
}

static int mso9385_audio_driver_register(void)
{
	return 0;
}

static void mso9385_audio_driver_unregister(void)
{
}

#endif /* CONFIG_SND_SOC */

static const struct drm_connector_helper_funcs mso9385_hdmi_connector_hfuncs = {
	.detect_ctx = mso9385_hdmi_detect,
	.atomic_check = mso9385_hdmi_atomic_check,
	.get_modes = mso9385_hdmi_get_modes,
	.mode_valid = mso9385_hdmi_mode_valid,
};

static const struct drm_connector_funcs mso9385_hdmi_connector_funcs = {
	.fill_modes = drm_helper_probe_single_connector_modes,
	.force = drm_atomic_helper_connector_hdmi_force,
	.reset = mso9385_hdmi_connector_reset,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs mso9385_gop_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

static void mso9385_atomic_commit_tail(struct drm_atomic_state *state)
{
	struct drm_device *dev = state->dev;
	struct mso9385_gop *gop = drm_to_gop(dev);
	struct drm_connector_state *old_conn, *new_conn;
	struct drm_crtc_state *new_crtc;

	drm_atomic_helper_commit_modeset_disables(dev, state);

	drm_atomic_helper_commit_modeset_enables(dev, state);
	new_conn = drm_atomic_get_new_connector_state(state, &gop->connector);
	new_crtc = drm_atomic_get_new_crtc_state(state, &gop->crtc);
	if (new_conn && new_crtc && new_crtc->active &&
	    !drm_atomic_crtc_needs_modeset(new_crtc) &&
	    (mso9385_gop_output_eotf(new_conn) != gop->hdr.eotf ||
	     (gop->hdr.eotf != HDMI_EOTF_TRADITIONAL_GAMMA_SDR &&
	      mso9385_gop_is_bt2020(new_conn) != gop->hdr.bt2020))) {
		if (gop->vsync_irq >= 0 && !gop->vsync_irq_broken)
			drm_crtc_wait_one_vblank(&gop->crtc);
		mso9385_gop_hdr_apply(gop, new_conn, &new_crtc->adjusted_mode);
	}

	drm_atomic_helper_commit_planes(dev, state,
					DRM_PLANE_COMMIT_ACTIVE_ONLY);

	/* Update HDR DRM InfoFrame on-the-fly when metadata changes without modeset */
	old_conn = drm_atomic_get_old_connector_state(state, &gop->connector);
	if (gop->has_full_hdmitx && gop->hdmitx_hdr_base &&
	    old_conn && new_conn && new_crtc && new_crtc->active &&
	    !drm_atomic_crtc_needs_modeset(new_crtc) &&
	    old_conn->hdr_output_metadata != new_conn->hdr_output_metadata)
		drm_atomic_helper_connector_hdmi_update_infoframes(&gop->connector,
								   state);

	if (gop->rgb332_pending) {
		if (gop->crtc.state && gop->crtc.state->active) {
			if (gop->vsync_irq >= 0 && !gop->vsync_irq_broken) {
				drm_crtc_wait_one_vblank(&gop->crtc);
				drm_crtc_wait_one_vblank(&gop->crtc);
			} else {
				msleep(40);
			}
			mso9385_gop_load_rgb332(gop);
		}
		gop->rgb332_pending = false;
	}

	drm_atomic_helper_fake_vblank(state);

	drm_atomic_helper_commit_hw_done(state);

	drm_atomic_helper_wait_for_vblanks(dev, state);

	drm_atomic_helper_cleanup_planes(dev, state);
}

static const struct drm_mode_config_helper_funcs mso9385_gop_mode_config_helpers = {
	.atomic_commit_tail = mso9385_atomic_commit_tail,
};

DEFINE_DRM_GEM_DMA_FOPS(mso9385_gop_fops);

static const struct drm_driver mso9385_gop_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &mso9385_gop_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
	.name = "mso9385-gop",
	.desc = "MStar MSO9385 Multi-Plane GOP + HDMI 2.0b DRM driver",
	.major = 2,
	.minor = 0,
};

static irqreturn_t mso9385_hpd_irq_thread(int irq, void *dev_id)
{
	struct mso9385_gop *gop = dev_id;

	mod_delayed_work(system_wq, &gop->hpd_work, msecs_to_jiffies(50));
	return IRQ_HANDLED;
}

static void mso9385_hpd_poll_work(struct work_struct *work)
{
	struct mso9385_gop *gop = container_of(work, struct mso9385_gop,
					       hpd_work.work);

	drm_connector_helper_hpd_irq_event(&gop->connector);
	if (gop->hpd_irq < 0)
		schedule_delayed_work(&gop->hpd_work, msecs_to_jiffies(500));
}

static void __iomem *mso9385_gop_ioremap_name(struct platform_device *pdev,
					      const char *name, bool optional)
{
	struct resource *res;
	void __iomem *base;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res)
		return optional ? NULL : ERR_PTR(-EINVAL);

	/*
	 * Use non-exclusive devm_ioremap() because RIU system banks (CLKGEN0,
	 * CHIPTOP, PM) are shared with other SoC peripherals on MSO9385.
	 */
	base = devm_ioremap(&pdev->dev, res->start, resource_size(res));
	if (!base)
		return ERR_PTR(-ENOMEM);

	return base;
}

static int mso9385_gop_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mso9385_gop *gop;
	struct drm_device *drm;
	unsigned long supported_formats;
	unsigned int id;
	int ret;

	gop = devm_drm_dev_alloc(dev, &mso9385_gop_drm_driver,
				 struct mso9385_gop, drm);
	if (IS_ERR(gop))
		return PTR_ERR(gop);

	drm = &gop->drm;

	gop->gop_base = mso9385_gop_ioremap_name(pdev, "gop", false);
	if (IS_ERR(gop->gop_base))
		return PTR_ERR(gop->gop_base);

	gop->sc_base = mso9385_gop_ioremap_name(pdev, "sc", false);
	if (IS_ERR(gop->sc_base))
		return PTR_ERR(gop->sc_base);

	gop->clk_base = mso9385_gop_ioremap_name(pdev, "clkgen", false);
	if (IS_ERR(gop->clk_base))
		return PTR_ERR(gop->clk_base);

	/* Full HDMI 2.0b TX / PLL / DDC banks */
	gop->clk2_base = mso9385_gop_ioremap_name(pdev, "clkgen2", true);
	if (IS_ERR(gop->clk2_base))
		return PTR_ERR(gop->clk2_base);

	gop->lpll_base = mso9385_gop_ioremap_name(pdev, "lpll", true);
	if (IS_ERR(gop->lpll_base))
		return PTR_ERR(gop->lpll_base);

	gop->chiptop_base = mso9385_gop_ioremap_name(pdev, "chiptop", true);
	if (IS_ERR(gop->chiptop_base))
		return PTR_ERR(gop->chiptop_base);

	gop->dac_div_base = mso9385_gop_ioremap_name(pdev, "dac_div", true);
	if (IS_ERR(gop->dac_div_base))
		return PTR_ERR(gop->dac_div_base);

	gop->sc_pll_base = mso9385_gop_ioremap_name(pdev, "sc_pll", true);
	if (IS_ERR(gop->sc_pll_base))
		return PTR_ERR(gop->sc_pll_base);

	gop->dac_pll_base = mso9385_gop_ioremap_name(pdev, "dac_pll", true);
	if (IS_ERR(gop->dac_pll_base))
		return PTR_ERR(gop->dac_pll_base);

	gop->hdmitx_base = mso9385_gop_ioremap_name(pdev, "hdmitx", true);
	if (IS_ERR(gop->hdmitx_base))
		return PTR_ERR(gop->hdmitx_base);

	gop->mvop_base = mso9385_gop_ioremap_name(pdev, "mvop", true);
	if (IS_ERR(gop->mvop_base))
		return PTR_ERR(gop->mvop_base);

	gop->ipmux_base = mso9385_gop_ioremap_name(pdev, "ipmux", true);
	if (IS_ERR(gop->ipmux_base))
		return PTR_ERR(gop->ipmux_base);

	gop->hdmitx_hdr_base = mso9385_gop_ioremap_name(pdev, "hdmitx-hdr", true);
	if (IS_ERR(gop->hdmitx_hdr_base))
		return PTR_ERR(gop->hdmitx_hdr_base);

	gop->gop_cfd_base = mso9385_gop_ioremap_name(pdev, "gop-cfd", true);
	if (IS_ERR(gop->gop_cfd_base))
		return PTR_ERR(gop->gop_cfd_base);
	gop->gop_cfd_clk_base = mso9385_gop_ioremap_name(pdev, "gop-cfd-clk", true);
	if (IS_ERR(gop->gop_cfd_clk_base))
		return PTR_ERR(gop->gop_cfd_clk_base);
	gop->gop_cfd_fmt_base = mso9385_gop_ioremap_name(pdev, "gop-cfd-fmt", true);
	if (IS_ERR(gop->gop_cfd_fmt_base))
		return PTR_ERR(gop->gop_cfd_fmt_base);

	gop->aud_mad_base = mso9385_gop_ioremap_name(pdev, "aud-mad", true);
	if (IS_ERR(gop->aud_mad_base))
		return PTR_ERR(gop->aud_mad_base);

	gop->aud_clk_base = mso9385_gop_ioremap_name(pdev, "aud-clk", true);
	if (IS_ERR(gop->aud_clk_base))
		return PTR_ERR(gop->aud_clk_base);

	gop->has_full_hdmitx = (gop->clk2_base && gop->lpll_base &&
				gop->chiptop_base && gop->dac_div_base &&
				gop->sc_pll_base && gop->dac_pll_base &&
				gop->hdmitx_base);
	gop->has_mvop = (gop->mvop_base && gop->ipmux_base);

	gop->hpd_gpio = devm_gpiod_get_optional(dev, "hpd", GPIOD_IN);
	if (IS_ERR(gop->hpd_gpio))
		return dev_err_probe(dev, PTR_ERR(gop->hpd_gpio),
				     "failed to get HDMI HPD GPIO\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	mso9385_gop_read_boot_mode(gop);

	if (gop->has_full_hdmitx) {
		ret = mso9385_ddc_init(gop, dev);
		if (ret)
			return ret;
	}

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = 64;
	drm->mode_config.min_height = 64;
	drm->mode_config.max_width = 4096;
	drm->mode_config.max_height = 2160;
	drm->mode_config.cursor_width = 256;
	drm->mode_config.cursor_height = 256;
	drm->mode_config.funcs = &mso9385_gop_mode_config_funcs;
	drm->mode_config.helper_private = &mso9385_gop_mode_config_helpers;

	/* Optional V0 hardware YUV video underlay (zpos=0 beneath GOP0..3) */
	if (gop->has_mvop) {
		gop->v0.gop = gop;
		ret = drm_universal_plane_init(drm, &gop->v0.base, BIT(0),
					       &mso9385_plane_funcs,
					       mso9385_v0_formats,
					       ARRAY_SIZE(mso9385_v0_formats),
					       mso9385_gop_modifiers,
					       DRM_PLANE_TYPE_OVERLAY, "V0");
		if (ret)
			return ret;

		drm_plane_helper_add(&gop->v0.base, &mso9385_v0_plane_helper_funcs);
		drm_plane_create_zpos_immutable_property(&gop->v0.base, 0);
		drm_plane_create_color_properties(&gop->v0.base,
						  BIT(DRM_COLOR_YCBCR_BT601) |
						  BIT(DRM_COLOR_YCBCR_BT709) |
						  BIT(DRM_COLOR_YCBCR_BT2020),
						  BIT(DRM_COLOR_YCBCR_LIMITED_RANGE) |
						  BIT(DRM_COLOR_YCBCR_FULL_RANGE),
						  DRM_COLOR_YCBCR_BT709,
						  DRM_COLOR_YCBCR_LIMITED_RANGE);
	}

	/* Register all 4 hardware GOP planes (GOP0..GOP3) */
	for (id = 0; id < MSO9385_NUM_GOPS; id++) {
		struct mso9385_plane *mp = &gop->planes[id];
		enum drm_plane_type type;
		unsigned int zpos = gop->has_mvop ? (id + 1) : id;

		if (id == 0)
			type = DRM_PLANE_TYPE_PRIMARY;
		else if (id == MSO9385_NUM_GOPS - 1)
			type = DRM_PLANE_TYPE_CURSOR;
		else
			type = DRM_PLANE_TYPE_OVERLAY;

		mp->gop = gop;
		mp->id = id;

		ret = drm_universal_plane_init(drm, &mp->base, BIT(0),
					       &mso9385_plane_funcs,
					       mso9385_gop_formats,
					       ARRAY_SIZE(mso9385_gop_formats) - !!id,
					       mso9385_gop_modifiers,
					       type, "GOP%u", id);
		if (ret)
			return ret;

		drm_plane_helper_add(&mp->base, &mso9385_plane_helper_funcs);
		drm_plane_create_zpos_immutable_property(&mp->base, zpos);
		drm_plane_create_alpha_property(&mp->base);
		if (id == 0)
			drm_plane_enable_fb_damage_clips(&mp->base);
	}

	/* Initialize CRTC with GOP0 primary and GOP3 hardware cursor */
	ret = drm_crtc_init_with_planes(drm, &gop->crtc,
					&gop->planes[0].base,
					&gop->planes[MSO9385_NUM_GOPS - 1].base,
					&mso9385_crtc_funcs, "SC0-VOP");
	if (ret)
		return ret;
	drm_crtc_helper_add(&gop->crtc, &mso9385_crtc_helper_funcs);

	/* Optional hardware VSync IRQ (GIC SPI 0x14 / mstar-gflip) */
	gop->vsync_irq = platform_get_irq_byname_optional(pdev, "vsync");
	if (gop->vsync_irq >= 0) {
		/* Keep VSync masked until drm_crtc_vblank_on() */
		riu_update_bits(gop->gop_base + GOP_SUB0_OFF(0), GOP0_INT_CTRL,
				GOP0_INT_VSYNC_MASK | GOP0_INT_OTHER_MASK,
				GOP0_INT_VSYNC_MASK | GOP0_INT_OTHER_MASK);
		ret = devm_request_irq(dev, gop->vsync_irq, mso9385_vsync_isr,
				       IRQF_SHARED, "mso9385-vsync", gop);
		if (ret) {
			dev_warn(dev, "failed to request VSync IRQ %d: %d\n",
				 gop->vsync_irq, ret);
			gop->vsync_irq = -EINVAL;
		} else {
			ret = drm_vblank_init(drm, 1);
			if (ret)
				return ret;
		}
	}

	/* Initialize TMDS encoder */
	gop->encoder.possible_crtcs = drm_crtc_mask(&gop->crtc);
	ret = drm_simple_encoder_init(drm, &gop->encoder, DRM_MODE_ENCODER_TMDS);
	if (ret)
		return ret;

	/* Initialize full HDMI 2.0b connector with DDC, color formats & CEC */
	supported_formats = BIT(HDMI_COLORSPACE_RGB) |
			    BIT(HDMI_COLORSPACE_YUV444) |
			    BIT(HDMI_COLORSPACE_YUV422) |
			    BIT(HDMI_COLORSPACE_YUV420);

	gop->connector.ycbcr_420_allowed = true;
	gop->connector.interlace_allowed = true;
	/* Both GPIO IRQ and the 500-ms fallback feed the same detect cycle. */
	gop->connector.polled = DRM_CONNECTOR_POLL_HPD;

	drm_connector_helper_add(&gop->connector, &mso9385_hdmi_connector_hfuncs);
	ret = drmm_connector_hdmi_init(drm, &gop->connector,
				       "MStar", "MSO9385 HDMI",
				       &mso9385_hdmi_connector_funcs,
				       &mso9385_hdmi_funcs,
				       DRM_MODE_CONNECTOR_HDMIA,
				       gop->has_full_hdmitx ? &gop->ddc.adap : NULL,
				       supported_formats, 10);
	if (ret)
		return ret;

	if (gop->hdmitx_hdr_base) {
		ret = drm_connector_attach_hdr_output_metadata_property(&gop->connector);
		if (ret)
			return ret;
	}

	ret = drm_connector_attach_color_format_property(&gop->connector,
							 supported_formats);
	if (ret)
		return ret;

	ret = drm_connector_attach_broadcast_rgb_property(&gop->connector);
	if (ret)
		return ret;

	ret = drm_mode_create_hdmi_colorspace_property(&gop->connector,
			BIT(DRM_MODE_COLORIMETRY_SMPTE_170M_YCC) |
			BIT(DRM_MODE_COLORIMETRY_BT709_YCC) |
			BIT(DRM_MODE_COLORIMETRY_BT2020_RGB) |
			BIT(DRM_MODE_COLORIMETRY_BT2020_YCC));
	if (ret)
		return ret;
	ret = drm_connector_attach_colorspace_property(&gop->connector);
	if (ret)
		return ret;

	ret = drmm_connector_hdmi_cec_notifier_register(&gop->connector,
							NULL, dev);
	if (ret)
		dev_warn(dev, "CEC notifier registration failed: %d\n", ret);

	ret = drm_connector_attach_encoder(&gop->connector, &gop->encoder);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&gop->hpd_work, mso9385_hpd_poll_work);
	INIT_WORK(&gop->link_bad_work, mso9385_hdmi_link_bad_work);
	gop->hpd_irq = -1;

	if (gop->hpd_gpio) {
		int hpd_irq = gpiod_to_irq(gop->hpd_gpio);

		if (hpd_irq >= 0) {
			ret = devm_request_threaded_irq(dev, hpd_irq, NULL,
							mso9385_hpd_irq_thread,
							IRQF_TRIGGER_RISING |
							IRQF_TRIGGER_FALLING |
							IRQF_ONESHOT | IRQF_NO_AUTOEN,
							"mso9385-hpd", gop);
			if (!ret)
				gop->hpd_irq = hpd_irq;
		}
	}

	drm_mode_config_reset(drm);
	drm_kms_helper_poll_init(drm);

	platform_set_drvdata(pdev, gop);

	ret = mso9385_audio_init(gop, dev);
	if (ret)
		goto err_poll;

	ret = drm_dev_register(drm, 0);
	if (ret)
		goto err_poll;

	if (gop->hpd_irq >= 0)
		enable_irq(gop->hpd_irq);
	else if (gop->hpd_gpio || gop->has_full_hdmitx)
		schedule_delayed_work(&gop->hpd_work, msecs_to_jiffies(500));

	drm_client_setup_with_fourcc(drm, DRM_FORMAT_XRGB8888);

	return 0;

err_poll:
	drm_kms_helper_poll_fini(drm);
	return ret;
}

static void mso9385_gop_remove(struct platform_device *pdev)
{
	struct mso9385_gop *gop = platform_get_drvdata(pdev);

	if (gop->hpd_irq >= 0)
		disable_irq(gop->hpd_irq);
	cancel_delayed_work_sync(&gop->hpd_work);
	drm_kms_helper_poll_fini(&gop->drm);
	drm_dev_unplug(&gop->drm);
	drm_atomic_helper_shutdown(&gop->drm);
	cancel_work_sync(&gop->link_bad_work);
}

static void mso9385_gop_shutdown(struct platform_device *pdev)
{
	struct mso9385_gop *gop = platform_get_drvdata(pdev);

	if (gop->hpd_irq >= 0)
		disable_irq(gop->hpd_irq);
	cancel_delayed_work_sync(&gop->hpd_work);
	drm_atomic_helper_shutdown(&gop->drm);
	mso9385_audio_halt_dsp(gop);
	cancel_work_sync(&gop->link_bad_work);
}

static int mso9385_gop_suspend(struct device *dev)
{
	struct mso9385_gop *gop = dev_get_drvdata(dev);
	int ret;

	if (gop->hpd_irq >= 0)
		disable_irq(gop->hpd_irq);
	cancel_delayed_work_sync(&gop->hpd_work);

	ret = drm_mode_config_helper_suspend(&gop->drm);
	if (ret) {
		if (gop->hpd_irq >= 0)
			enable_irq(gop->hpd_irq);
		else if (gop->hpd_gpio || gop->has_full_hdmitx)
			schedule_delayed_work(&gop->hpd_work,
					      msecs_to_jiffies(500));
		return ret;
	}

#if IS_ENABLED(CONFIG_SND_SOC)
	mso9385_audio_halt_dsp(gop);
	gop->audio.hw_inited = false;
#endif
	return 0;
}

static int mso9385_gop_resume(struct device *dev)
{
	struct mso9385_gop *gop = dev_get_drvdata(dev);
	int ret;

	if (gop->has_full_hdmitx) {
		riu_update_bits(gop->chiptop_base, CHIPTOP_HDMI_DDC_MUX,
				CHIPTOP_HDMI_DDC_EN, CHIPTOP_HDMI_DDC_EN);
		mso9385_ddc_write_lines(&gop->ddc);
	}

	ret = drm_mode_config_helper_resume(&gop->drm);

	if (gop->hpd_irq >= 0)
		enable_irq(gop->hpd_irq);
	else if (gop->hpd_gpio || gop->has_full_hdmitx)
		schedule_delayed_work(&gop->hpd_work, msecs_to_jiffies(500));

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mso9385_gop_pm_ops,
				mso9385_gop_suspend, mso9385_gop_resume);

static const struct of_device_id mso9385_gop_of_match[] = {
	{ .compatible = "mstar,mso9385-gop" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mso9385_gop_of_match);

static struct platform_driver mso9385_gop_platform_driver = {
	.probe = mso9385_gop_probe,
	.remove = mso9385_gop_remove,
	.shutdown = mso9385_gop_shutdown,
	.driver = {
		.name = "mso9385-gop",
		.of_match_table = mso9385_gop_of_match,
		.pm = pm_sleep_ptr(&mso9385_gop_pm_ops),
	},
};

static int __init mso9385_gop_driver_init(void)
{
	int ret;

	if (drm_firmware_drivers_only())
		return -ENODEV;

	ret = mso9385_audio_driver_register();
	if (ret)
		return ret;

	ret = platform_driver_register(&mso9385_gop_platform_driver);
	if (ret) {
		mso9385_audio_driver_unregister();
		return ret;
	}

	return 0;
}

static void __exit mso9385_gop_driver_exit(void)
{
	platform_driver_unregister(&mso9385_gop_platform_driver);
	mso9385_audio_driver_unregister();
}

module_init(mso9385_gop_driver_init);
module_exit(mso9385_gop_driver_exit);

#if IS_ENABLED(CONFIG_SND_SOC)
MODULE_FIRMWARE(MSO9385_AUD_DSP_FW_NAME);
#endif
MODULE_DESCRIPTION("MStar MSO9385 Multi-Plane GOP + HDMI 2.0b DRM driver");
MODULE_LICENSE("GPL");
