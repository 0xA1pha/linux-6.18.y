// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar / MediaTek MSO9385 (C2P) GOP0 HDMI DRM/KMS driver
 *
 * Drives GOP0 (GWIN0) through the bootloader-configured Scaler (SC0/VOP)
 * and HDMI 2.0 TX pipeline in progressive pixel mode.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#include <soc/mstar/miu.h>

#include <drm/clients/drm_client_setup.h>
#include <drm/drm_atomic_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_device.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_modes.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_module.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/drm_vblank.h>

/* Sub-bank byte offsets inside the GOP RIU window (0x1f240400, size 0x1e00) */
#define GOP0_0_OFF		0x0000
#define GOP0_1_OFF		0x0200
#define GOP0_2_OFF		0x0400
#define GOP_MIXER_OFF		0x1a00
#define GOP_ACK_E_OFF		0x1c00

/* Sub-bank byte offsets inside the Scaler RIU window (0x1f260000, size 0x6000) */
#define SC_BK00_OFF		0x0000
#define SC_BK10_OFF		0x2000
#define SC_BK2F_OFF		0x5e00

/* CLKGEN0 registers (0x1f201600) */
#define CLKGEN0_GOP0_CLK	0x40
#define  CLKGEN0_GOP0_ODCLK	0x0100
#define CLKGEN0_GOP_SRAM_CLK	0x43
#define CLKGEN0_GOP_GATE_7E	0x7e
#define CLKGEN0_GOP_GATE_7F	0x7f

/* GOP0_0 global control registers */
#define GOP0_CTRL0		0x00
#define  GOP0_CTRL0_SOFT_RST	0x4001
#define  GOP0_CTRL0_OP_EN	(BIT(14) | BIT(10) | BIT(3) | BIT(2))
#define GOP0_DST		0x01
#define  GOP0_DST_OP0		0x4102
#define GOP0_FIFO_TH		0x02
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
#define GOP0_CTRL_77		0x77
#define GOP0_CTRL_7C		0x7c
#define GOP0_CTRL_7D		0x7d
#define GOP0_MUX_SEL		0x7e
#define  GOP0_MUX_DEFAULT	0x5688
#define GOP0_WR_ACK		0x7f
#define  GOP0_WR_ACK_G0_FWR	BIT(12)

/* GOP0_1 (GWIN0) registers in Pixel Mode */
#define GWIN0_CTRL		0x00
#define  GWIN0_CTRL_EN		BIT(0)
#define  GWIN0_FMT_RGB565	(1 << 4)
#define  GWIN0_FMT_ARGB8888	(5 << 4)
#define GWIN0_DRAM_RBLK_STR_LO	0x01
#define GWIN0_DRAM_RBLK_STR_HI	0x02
#define GWIN0_HSTR		0x04
#define GWIN0_HEND		0x05
#define GWIN0_VSTR		0x06
#define GWIN0_VEND		0x08
#define GWIN0_PITCH		0x09
#define GWIN0_ALPHA		0x0a
#define  GWIN0_ALPHA_NEW_OPAQUE	0x80ff
#define GWIN0_DRAM_OFFSET_LO	0x0c
#define GWIN0_DRAM_OFFSET_HI	0x0d
#define GWIN0_DRAM_OFFSET_14	0x0e
#define GWIN0_DRAM_SIZE_LO	0x10
#define GWIN0_DRAM_SIZE_HI	0x11
#define GWIN0_BGWIN_CTRL	0x16

/* GOP0_2 CSC control */
#define GOP0_CSC_CTRL		0x20

/* GOP_MIXER (SDR path) */
#define GOP_MIXER_CTRL01	0x01
#define GOP_MIXER_CTRL10	0x10
#define GOP_MIXER_CTRL11	0x11

/* GOP_ACK_E */
#define GOP_ACK_E_CTRL		0x50

/* Scaler registers */
#define SC_BK00_GOP_CTRL	0x06
#define SC_BK10_HDE_START	0x04
#define SC_BK10_HDE_END		0x05
#define SC_BK10_VDE_START	0x06
#define SC_BK10_VDE_END		0x07
#define SC_BK10_HTOTAL		0x0c
#define SC_BK10_VTOTAL		0x0d
#define SC_BK10_GOP_MODE1	0x5b
#define SC_BK10_OSD_BLEND	0x6b
#define SC_BK2F_FRAME_COLOR_EN	0x20
#define  SC_BK2F_FRAME_COLOR_ON	BIT(4)
#define SC_BK2F_FRAME_COLOR_YUV	0x25
#define  SC_BK2F_YUV_BLACK	0x1080
#define SC_BK2F_GOP_MUX0	0x37
#define SC_BK2F_GOP_MUX1	0x38

/* Empirically verified horizontal pipeline delay offset (260 - 166 = 94) */
#define MSO9385_HS_PIPE_OFFSET	94

struct mso9385_gop {
	struct drm_device drm;
	struct drm_simple_display_pipe pipe;
	struct drm_connector connector;
	struct drm_display_mode mode;

	void __iomem *gop_base;
	void __iomem *sc_base;
	void __iomem *clk_base;

	u16 hs_pipe;

	bool fb_active;
	dma_addr_t cur_dma_addr;
	u32 cur_pitch_px;
	u32 cur_size_bytes;
	u32 cur_fourcc;
};

static inline struct mso9385_gop *drm_to_gop(struct drm_device *drm)
{
	return container_of(drm, struct mso9385_gop, drm);
}

static inline struct mso9385_gop *pipe_to_gop(struct drm_simple_display_pipe *pipe)
{
	return container_of(pipe, struct mso9385_gop, pipe);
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

static void mso9385_gop_latch(struct mso9385_gop *gop)
{
	void __iomem *gop0_0 = gop->gop_base + GOP0_0_OFF;
	void __iomem *gop_ack = gop->gop_base + GOP_ACK_E_OFF;

	dma_wmb();
	mstar_flush_miu_pipe();

	riu_update_bits(gop0_0, GOP0_CTRL_7C, 0x4030, 0x4030);
	riu_update_bits(gop_ack, GOP_ACK_E_CTRL, 0x0003, 0x0003);
	riu_write(gop0_0, GOP0_WR_ACK, GOP0_WR_ACK_G0_FWR);
}

static void mso9385_gop_read_boot_mode(struct mso9385_gop *gop)
{
	void __iomem *sc_bk10 = gop->sc_base + SC_BK10_OFF;
	struct drm_display_mode *m = &gop->mode;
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

	if (width < 640 || width > 3840 || height < 480 || height > 2160 ||
	    htotal <= width || htotal > 4400 || vtotal <= height || vtotal > 2250) {
		dev_warn(gop->drm.dev,
			 "unexpected SC_BK10 timing (%ux%u, total %ux%u), falling back to 1280x720@50\n",
			 width, height, htotal, vtotal);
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
		/* CEA-861 720p50 */
		m->clock = 74250;
		m->hsync_start = 1720;
		m->hsync_end = 1760;
		m->vsync_start = 725;
		m->vsync_end = 730;
	} else if (width == 1280 && height == 720 && htotal == 1650 && vtotal == 750) {
		/* CEA-861 720p60 */
		m->clock = 74250;
		m->hsync_start = 1390;
		m->hsync_end = 1430;
		m->vsync_start = 725;
		m->vsync_end = 730;
	} else if (width == 1920 && height == 1080 && htotal == 2640 && vtotal == 1125) {
		/* CEA-861 1080p50 */
		m->clock = 148500;
		m->hsync_start = 2448;
		m->hsync_end = 2492;
		m->vsync_start = 1084;
		m->vsync_end = 1089;
	} else if (width == 1920 && height == 1080 && htotal == 2200 && vtotal == 1125) {
		/* CEA-861 1080p60 */
		m->clock = 148500;
		m->hsync_start = 2008;
		m->hsync_end = 2052;
		m->vsync_start = 1084;
		m->vsync_end = 1089;
	} else {
		/* Generic 50 Hz estimate matching bootloader VOP totals */
		m->clock = DIV_ROUND_CLOSEST(htotal * vtotal * 50, 1000);
		m->hsync_start = width + (htotal - width) / 3;
		m->hsync_end = m->hsync_start + 40;
		if (m->hsync_end >= htotal)
			m->hsync_end = htotal - 1;
		m->vsync_start = height + 4;
		m->vsync_end = m->vsync_start + 5;
		if (m->vsync_end >= vtotal)
			m->vsync_end = vtotal - 1;
	}

	drm_mode_set_name(m);

	gop->hs_pipe = (hde_start > MSO9385_HS_PIPE_OFFSET) ?
		       (hde_start - MSO9385_HS_PIPE_OFFSET) : 0;

	dev_info(gop->drm.dev,
		 "boot HDMI mode %ux%u@%uHz (htotal=%u vtotal=%u hde_start=%u hs_pipe=%u)\n",
		 m->hdisplay, m->vdisplay, drm_mode_vrefresh(m),
		 m->htotal, m->vtotal, hde_start, gop->hs_pipe);
}

static void mso9385_gop_hw_init(struct mso9385_gop *gop)
{
	void __iomem *gop0_0 = gop->gop_base + GOP0_0_OFF;
	void __iomem *gop0_2 = gop->gop_base + GOP0_2_OFF;
	void __iomem *mixer = gop->gop_base + GOP_MIXER_OFF;
	void __iomem *sc_bk00 = gop->sc_base + SC_BK00_OFF;
	void __iomem *sc_bk10 = gop->sc_base + SC_BK10_OFF;
	void __iomem *sc_bk2f = gop->sc_base + SC_BK2F_OFF;

	/* Select ODCLK for GOP0 pixel clock and ungate GOP SRAM clocks */
	riu_write(gop->clk_base, CLKGEN0_GOP0_CLK, CLKGEN0_GOP0_ODCLK);
	riu_write(gop->clk_base, CLKGEN0_GOP_SRAM_CLK, 0x0000);
	riu_update_bits(gop->clk_base, CLKGEN0_GOP_GATE_7E, 0x0100, 0x0000);
	riu_update_bits(gop->clk_base, CLKGEN0_GOP_GATE_7F, 0x0004, 0x0000);

	/* Soft-reset and initialize GOP0 in OP0 progressive R2Y pixel mode */
	riu_write(gop0_0, GOP0_CTRL0, GOP0_CTRL0_SOFT_RST);
	udelay(10);
	riu_write(gop0_0, GOP0_CTRL0, GOP0_CTRL0_OP_EN);
	riu_write(gop0_0, GOP0_DST, GOP0_DST_OP0);
	riu_write(gop0_0, GOP0_FIFO_TH, 0x0018);
	riu_write(gop0_0, GOP0_MASK_0C, 0xffff);
	riu_write(gop0_0, GOP0_MASK_0D, 0xffff);
	riu_write(gop0_0, GOP0_HTOTAL_HALF, gop->mode.htotal / 2);
	riu_write(gop0_0, GOP0_HS_PIPE, gop->hs_pipe);
	riu_write(gop0_0, GOP0_CTRL_19, 0x1fd0);
	riu_write(gop0_0, GOP0_CTRL_1B, 0x200c);
	riu_write(gop0_0, GOP0_CTRL_1C, 0x5300);
	riu_write(gop0_0, GOP0_CTRL_1D, 0x0000);

	/* 1:1 stretch window matching active VOP resolution */
	riu_write(gop0_0, GOP0_STRETCH_HSIZE, gop->mode.hdisplay / 2);
	riu_write(gop0_0, GOP0_STRETCH_VSIZE, gop->mode.vdisplay);
	riu_write(gop0_0, GOP0_STRETCH_HSTR, 0x0000);
	riu_write(gop0_0, GOP0_STRETCH_VSTR, 0x0000);
	riu_write(gop0_0, GOP0_STRETCH_HRATIO, 0x1000);
	riu_write(gop0_0, GOP0_STRETCH_VRATIO, 0x1000);
	riu_write(gop0_0, GOP0_STRETCH_HINI, 0x0000);
	riu_write(gop0_0, GOP0_STRETCH_VINI, 0x0000);

	riu_update_bits(gop0_0, GOP0_CTRL_3B, 0x0003, 0x0000);
	riu_update_bits(gop0_0, GOP0_CTRL_3C, 0x1800, 0x1000);
	riu_write(gop0_0, GOP0_PIXEL_MODE, GOP0_PIXEL_MODE_EN);
	riu_update_bits(gop0_0, GOP0_CTRL_77, 0x0038, 0x0038);
	riu_update_bits(gop0_0, GOP0_CTRL_7C, 0x8000, 0x8000);
	riu_update_bits(gop0_0, GOP0_CTRL_7D, 0x7000, 0x7000);
	riu_write(gop0_0, GOP0_MUX_SEL, GOP0_MUX_DEFAULT);

	/* Keep secondary CSC bypassed; GOP0_CTRL0 BIT(10) handles R2Y */
	riu_write(gop0_2, GOP0_CSC_CTRL, 0x0000);

	/* Enable GOP_MIXER SDR path */
	riu_update_bits(mixer, GOP_MIXER_CTRL11, 0x001f, 0x0000);
	riu_update_bits(mixer, GOP_MIXER_CTRL01, 0x0001, 0x0001);
	riu_update_bits(mixer, GOP_MIXER_CTRL10, 0x0001, 0x0001);

	/* Route GOP MUX0 into Scaler OP0 and release black-screen override */
	riu_update_bits(sc_bk00, SC_BK00_GOP_CTRL, 0xff00, 0x0000);
	riu_write(sc_bk2f, SC_BK2F_FRAME_COLOR_YUV, SC_BK2F_YUV_BLACK);
	riu_write(sc_bk2f, SC_BK2F_FRAME_COLOR_EN, 0x0000);
	riu_write(sc_bk2f, SC_BK2F_GOP_MUX0, 0x8288);
	riu_write(sc_bk2f, SC_BK2F_GOP_MUX1, 0x8684);
	riu_write(sc_bk10, SC_BK10_GOP_MODE1, 0x0010);
	riu_write(sc_bk10, SC_BK10_OSD_BLEND, 0x01ff);
}

static void mso9385_gop_program_fb(struct mso9385_gop *gop,
				   struct drm_plane_state *plane_state)
{
	struct drm_framebuffer *fb = plane_state->fb;
	void __iomem *gop0_1 = gop->gop_base + GOP0_1_OFF;
	dma_addr_t dma_addr;
	u32 pitch_px, size_bytes, fourcc;
	u16 gwin_fmt;

	if (!fb)
		return;

	dma_addr = drm_fb_dma_get_gem_addr(fb, plane_state, 0);
	pitch_px = fb->pitches[0] / fb->format->cpp[0];
	size_bytes = fb->pitches[0] * gop->mode.vdisplay;
	fourcc = fb->format->format;

	/* Fast path for in-place dirtyfb / fbcon updates on the active FB */
	if (gop->fb_active &&
	    gop->cur_dma_addr == dma_addr &&
	    gop->cur_pitch_px == pitch_px &&
	    gop->cur_size_bytes == size_bytes &&
	    gop->cur_fourcc == fourcc) {
		dma_wmb();
		mstar_flush_miu_pipe();
		return;
	}

	switch (fourcc) {
	case DRM_FORMAT_RGB565:
		gwin_fmt = GWIN0_FMT_RGB565;
		break;
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
	default:
		gwin_fmt = GWIN0_FMT_ARGB8888;
		break;
	}

	riu_write(gop0_1, GWIN0_DRAM_RBLK_STR_LO, dma_addr & 0xffff);
	riu_write(gop0_1, GWIN0_DRAM_RBLK_STR_HI, (dma_addr >> 16) & 0xffff);
	riu_write(gop0_1, GWIN0_HSTR, 0);
	riu_write(gop0_1, GWIN0_HEND, gop->mode.hdisplay);
	riu_write(gop0_1, GWIN0_VSTR, 0);
	riu_write(gop0_1, GWIN0_VEND, gop->mode.vdisplay);
	riu_write(gop0_1, GWIN0_PITCH, pitch_px);
	riu_write(gop0_1, GWIN0_ALPHA, GWIN0_ALPHA_NEW_OPAQUE);
	riu_write(gop0_1, GWIN0_DRAM_OFFSET_LO, 0);
	riu_write(gop0_1, GWIN0_DRAM_OFFSET_HI, 0);
	riu_write(gop0_1, GWIN0_DRAM_OFFSET_14, 0);
	riu_write(gop0_1, GWIN0_DRAM_SIZE_LO, size_bytes & 0xffff);
	riu_write(gop0_1, GWIN0_DRAM_SIZE_HI, (size_bytes >> 16) & 0xffff);
	riu_write(gop0_1, GWIN0_BGWIN_CTRL, 0x4000);
	riu_write(gop0_1, GWIN0_CTRL, gwin_fmt | GWIN0_CTRL_EN);

	mso9385_gop_latch(gop);

	gop->fb_active = true;
	gop->cur_dma_addr = dma_addr;
	gop->cur_pitch_px = pitch_px;
	gop->cur_size_bytes = size_bytes;
	gop->cur_fourcc = fourcc;
}

static void mso9385_gop_send_vblank_event(struct drm_crtc *crtc)
{
	struct drm_pending_vblank_event *event;

	spin_lock_irq(&crtc->dev->event_lock);
	event = crtc->state->event;
	if (event) {
		crtc->state->event = NULL;
		drm_crtc_send_vblank_event(crtc, event);
	}
	spin_unlock_irq(&crtc->dev->event_lock);
}

static enum drm_mode_status
mso9385_gop_mode_valid(struct drm_simple_display_pipe *pipe,
		       const struct drm_display_mode *mode)
{
	struct mso9385_gop *gop = pipe_to_gop(pipe);

	return drm_crtc_helper_mode_valid_fixed(&pipe->crtc, mode, &gop->mode);
}

static int mso9385_gop_pipe_check(struct drm_simple_display_pipe *pipe,
				  struct drm_plane_state *plane_state,
				  struct drm_crtc_state *crtc_state)
{
	struct drm_framebuffer *fb = plane_state->fb;

	if (fb && (fb->pitches[0] % fb->format->cpp[0]))
		return -EINVAL;

	return 0;
}

static void mso9385_gop_pipe_enable(struct drm_simple_display_pipe *pipe,
				    struct drm_crtc_state *crtc_state,
				    struct drm_plane_state *plane_state)
{
	struct mso9385_gop *gop = pipe_to_gop(pipe);
	int idx;

	if (!drm_dev_enter(&gop->drm, &idx))
		return;

	gop->fb_active = false;
	mso9385_gop_hw_init(gop);
	if (plane_state && plane_state->fb)
		mso9385_gop_program_fb(gop, plane_state);

	drm_dev_exit(idx);
}

static void mso9385_gop_pipe_disable(struct drm_simple_display_pipe *pipe)
{
	struct mso9385_gop *gop = pipe_to_gop(pipe);
	void __iomem *gop0_1 = gop->gop_base + GOP0_1_OFF;
	void __iomem *sc_bk2f = gop->sc_base + SC_BK2F_OFF;
	int idx;

	if (drm_dev_enter(&gop->drm, &idx)) {
		riu_update_bits(gop0_1, GWIN0_CTRL, GWIN0_CTRL_EN, 0);
		riu_write(sc_bk2f, SC_BK2F_FRAME_COLOR_YUV, SC_BK2F_YUV_BLACK);
		riu_write(sc_bk2f, SC_BK2F_FRAME_COLOR_EN, SC_BK2F_FRAME_COLOR_ON);
		mso9385_gop_latch(gop);
		drm_dev_exit(idx);
	}

	gop->fb_active = false;
	mso9385_gop_send_vblank_event(&pipe->crtc);
}

static void mso9385_gop_pipe_update(struct drm_simple_display_pipe *pipe,
				    struct drm_plane_state *old_state)
{
	struct mso9385_gop *gop = pipe_to_gop(pipe);
	struct drm_plane_state *new_state = pipe->plane.state;
	int idx;

	if (pipe->crtc.state->active && new_state->fb &&
	    drm_dev_enter(&gop->drm, &idx)) {
		mso9385_gop_program_fb(gop, new_state);
		drm_dev_exit(idx);
	}

	mso9385_gop_send_vblank_event(&pipe->crtc);
}

static const struct drm_simple_display_pipe_funcs mso9385_gop_pipe_funcs = {
	.mode_valid = mso9385_gop_mode_valid,
	.check = mso9385_gop_pipe_check,
	.enable = mso9385_gop_pipe_enable,
	.disable = mso9385_gop_pipe_disable,
	.update = mso9385_gop_pipe_update,
};

static int mso9385_gop_connector_get_modes(struct drm_connector *connector)
{
	struct mso9385_gop *gop = drm_to_gop(connector->dev);

	return drm_connector_helper_get_modes_fixed(connector, &gop->mode);
}

static const struct drm_connector_helper_funcs mso9385_gop_connector_hfuncs = {
	.get_modes = mso9385_gop_connector_get_modes,
};

static const struct drm_connector_funcs mso9385_gop_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs mso9385_gop_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

static const struct drm_mode_config_helper_funcs mso9385_gop_mode_config_helpers = {
	.atomic_commit_tail = drm_atomic_helper_commit_tail_rpm,
};

static const u32 mso9385_gop_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_RGB565,
};

static const u64 mso9385_gop_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID,
};

DEFINE_DRM_GEM_DMA_FOPS(mso9385_gop_fops);

static const struct drm_driver mso9385_gop_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops = &mso9385_gop_fops,
	DRM_GEM_DMA_DRIVER_OPS,
	DRM_FBDEV_DMA_DRIVER_OPS,
	.name = "mso9385-gop",
	.desc = "MStar MSO9385 GOP0 HDMI DRM driver",
	.major = 1,
	.minor = 0,
};

static void __iomem *mso9385_gop_ioremap(struct platform_device *pdev,
					 unsigned int index)
{
	struct resource *res;
	void __iomem *base;

	res = platform_get_resource(pdev, IORESOURCE_MEM, index);
	if (!res)
		return ERR_PTR(-EINVAL);

	/*
	 * Use non-exclusive devm_ioremap() because CLKGEN0 is shared with
	 * other SoC peripherals (EMAC, FCIE) on MSO9385.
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
	int ret;

	gop = devm_drm_dev_alloc(dev, &mso9385_gop_drm_driver,
				 struct mso9385_gop, drm);
	if (IS_ERR(gop))
		return PTR_ERR(gop);

	drm = &gop->drm;

	gop->gop_base = mso9385_gop_ioremap(pdev, 0);
	if (IS_ERR(gop->gop_base))
		return PTR_ERR(gop->gop_base);

	gop->sc_base = mso9385_gop_ioremap(pdev, 1);
	if (IS_ERR(gop->sc_base))
		return PTR_ERR(gop->sc_base);

	gop->clk_base = mso9385_gop_ioremap(pdev, 2);
	if (IS_ERR(gop->clk_base))
		return PTR_ERR(gop->clk_base);

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	mso9385_gop_read_boot_mode(gop);

	ret = drmm_mode_config_init(drm);
	if (ret)
		return ret;

	drm->mode_config.min_width = 64;
	drm->mode_config.min_height = 64;
	drm->mode_config.max_width = 3840;
	drm->mode_config.max_height = 2160;
	drm->mode_config.funcs = &mso9385_gop_mode_config_funcs;
	drm->mode_config.helper_private = &mso9385_gop_mode_config_helpers;

	drm_connector_helper_add(&gop->connector, &mso9385_gop_connector_hfuncs);
	ret = drm_connector_init(drm, &gop->connector,
				 &mso9385_gop_connector_funcs,
				 DRM_MODE_CONNECTOR_HDMIA);
	if (ret)
		return ret;

	ret = drm_simple_display_pipe_init(drm, &gop->pipe,
					   &mso9385_gop_pipe_funcs,
					   mso9385_gop_formats,
					   ARRAY_SIZE(mso9385_gop_formats),
					   mso9385_gop_modifiers,
					   &gop->connector);
	if (ret)
		return ret;

	drm_plane_enable_fb_damage_clips(&gop->pipe.plane);
	drm_mode_config_reset(drm);

	platform_set_drvdata(pdev, gop);

	ret = drm_dev_register(drm, 0);
	if (ret)
		return ret;

	drm_client_setup_with_fourcc(drm, DRM_FORMAT_XRGB8888);

	return 0;
}

static void mso9385_gop_remove(struct platform_device *pdev)
{
	struct mso9385_gop *gop = platform_get_drvdata(pdev);

	drm_dev_unplug(&gop->drm);
	drm_atomic_helper_shutdown(&gop->drm);
}

static void mso9385_gop_shutdown(struct platform_device *pdev)
{
	struct mso9385_gop *gop = platform_get_drvdata(pdev);

	drm_atomic_helper_shutdown(&gop->drm);
}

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
	},
};

drm_module_platform_driver(mso9385_gop_platform_driver);

MODULE_DESCRIPTION("MStar MSO9385 GOP0 HDMI DRM driver");
MODULE_LICENSE("GPL");
