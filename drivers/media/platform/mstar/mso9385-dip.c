// SPDX-License-Identifier: GPL-2.0-only
/* MStar MSO9385 (C2P) XC DIPR -> DIPW0 memory-to-memory postprocessor. */

#include <linux/delay.h>
#include <linux/dma-direct.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/mso9385-dip.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/sizes.h>
#include <linux/workqueue.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>
#include <soc/mstar/miu.h>

#define DIP_NAME		"mso9385-dip"
#define DIP_MAX_WIDTH		1920
#define DIP_MAX_HEIGHT		1088
#define DIP_MAX_READ_WIDTH	3840U
#define DIP_MAX_READ_HEIGHT	2160U
#define DIP_BURST		32
#define DIP_TIMEOUT_MS		150
#define DIP_POLL_US		100

/* XC byte-encoded register numbers as used by the factory HAL. */
#define DIP_REG(r)		(((r) - 0x3400) * 2)
#define DIP_HSD_RATIO		0x3408
#define DIP_VSD_RATIO		0x3410
#define DIP_VSD_MODE		0x3416
#define DIP_HVSP_CTRL		0x3460
#define DIP_422_CBCR_SWAP	BIT(3)
#define DIP_R2Y_CTRL		0x3462
#define DIP_AVERAGE_CTRL	0x34a0
#define DIP_CAPTURE_CTRL	0x34c0
#define DIP_CAPTURE_HSTART	0x34c2
#define DIP_CAPTURE_HEND	0x34c4
#define DIP_CAPTURE_VSTART	0x34c6
#define DIP_CAPTURE_VEND	0x34c8
#define DIP_CAPTURE_FIELD	0x34ca
#define DIP_CAPTURE_HEIGHT	0x34cc
#define DIP_CAPTURE_FIFO	0x3420
#define DIP_CAPTURE_VDELAY	0x346c
#define DIP_CAPTURE_HDELAY	0x346e
#define DIP_INPUT_MODE		0x34ce
#define DIP_INPUT_CSC		0x34d0
#define DIP_INPUT_LAYOUT	0x34d8
#define DIP_INPUT_WIDTH		0x34da
#define DIP_PROGRESSIVE		0x34dc
#define DIP_INPUT_ENABLE	0x34de
#define DIP_TRIGGER_LEGACY	0x34f8
#define DIP_PATH_STATUS		0x34fa
#define DIP_CLOCK_ENABLE	0x34fc
#define DIP_RESET		0x34fe
#define DIPW_FORMAT		0x3602
#define DIPW_ENABLE		0x3604
#define DIPW_FRAME_CTRL		0x3606
#define DIPW_FEATURES		0x3608
#define DIP_IRQ_MASK		0x3610
#define DIP_IRQ_CLEAR		0x3612
#define DIP_IRQ_STATUS		0x3614
#define DIPR_IRQ_CLEAR		0x3672
#define DIPR_IRQ_STATUS		0x3674
#define DIP_FORMAT_EXT		0x3616
#define DIPW_HFLIP		BIT(9)
#define DIPW_VFLIP		BIT(10)
#define DIPW_MODE		0x3618
#define DIPW_Y_BASE		0x3620
#define DIPR_FIFO_MODE		0x362e
#define DIPW_ARB		0x3638
#define DIPW_PITCH		0x363e
#define DIPW_UV_BASE		0x3640
#define DIPR_WIDTH		0x364e
#define DIPW_HEIGHT		0x365e
#define DIPW_END		0x3660
#define DIPR_SOURCE_MODE	0x3664
#define DIPR_HEIGHT		0x366e
#define DIPW_LINE_PIXELS	0x367e
#define DIPW_UV_END		0x3680
#define DIPW_Y_SPAN		0x36a0
#define DIPW_UV_SPAN		0x36c0
#define DIPW_ALPHA		0x36b0
#define DIPW_BURST		0x36de
#define DIPR_PITCH		0x36e8
#define DIP_MIU_SELECT		0x36ec
#define DIPR_Y_BASE		0x36f0
#define DIPR_UV_BASE		0x36f4
#define DIPR_TRIGGER		0x36f8
#define DIPR_FORMAT		0x36fa
#define DIPW_CSC		0x36fc
#define DIPR_BURST		0x36fe

#define DIP_FRAME_DONE		BIT(0)
#define DIP_IRQ_BITS		GENMASK(7, 0)
#define DIP_ADDR_BOUND_ENABLE	BIT(31)
#define DIPR_FIRE		BIT(15)
#define DIPR_START		BIT(14)
#define DIPW_STOP		GENMASK(10, 8)
#define DIPW_STOPPED		BIT(10)

#define DIP_MIRROR_H		BIT(0)
#define DIP_MIRROR_V		BIT(1)
#define DIP_MIRROR_180		(DIP_MIRROR_H | DIP_MIRROR_V)

/* CLKGEN0 resource starts at 0x1f201750 with the write clock in its high byte. */
#define DIPW_CLK		0x01
#define DIPR_CLK		0x08
#define DIP_CLK_SEL		GENMASK(5, 2)
#define DIPW_CLK_GATE		BIT(0)
#define DIPR_CLK_GATE		GENMASK(1, 0)
#define DIPW_CLK_SRC		0x04

/* XC-local clock gates toggled by the factory DIPR frame-start helper. */
#define DIPR_MIU_GATE_OFFSET	0x7100
#define DIPR_SRAM_GATE_OFFSET	0x1260c
#define DIPR_MIU_GATE		BIT(7)
#define DIPR_SRAM_GATE		BIT(0)

#define DIP_DIV_PHYS		0x1f226604
#define DIP_DIV_MASK		GENMASK(15, 8)
#define DIP_DIV_INIT		0x1300
#define DIP_IPMUX_PHYS		0x1f205cd4
#define DIP_IPMUX_GATE		BIT(7)

/* The dedicated DIP scaler is in XC bank 0xb6. */
#define DIP_HVSP_OFFSET		0x10400
#define HVSP_H_PHASE		0x02
#define HVSP_V_PHASE		0x06
#define HVSP_H_STEP		0x0e
#define HVSP_V_STEP		0x12
#define HVSP_FILTER		0x16
#define HVSP_PATH		0x18
#define HVSP_H_COEFF		0x1e
#define HVSP_V_COEFF		0x22
#define HVSP_FILTER_ENABLE	0x26
#define HVSP_SRC_WIDTH		0x50
#define HVSP_SRC_HEIGHT		0x52
#define HVSP_DST_WIDTH		0x54
#define HVSP_DST_HEIGHT		0x56
#define HVSP_MODE		0x80
#define HVSP_STEP_SHIFT		20

/* 3DDI & Mode-8 temporal DNR registers across XC banks 0x1343/46/47/b7/c0/c7. */
#define DIP_DI_WIDTH		1920U
#define DIP_DI_MAX_HEIGHT	1080U
#define DIP_DI_RING_LEN		0xbf4000U
#define DIP_DI_POOL_LEN		0xc00000U
#define DIP_DI_PRIME_PITCH	128U
#define DIP_DI_PRIME_H		32U
#define DIP_DI_PRIME_LEN	(DIP_DI_PRIME_PITCH * DIP_DI_PRIME_H * 2)
#define DIP_DI_PRIME_SLOT	0x2800U
#define DIP_DI_PRIME_OFFSET	(DIP_DI_POOL_LEN - 4 * DIP_DI_PRIME_SLOT)
#define DIP_DI_PRIME_PASSES	3U
#define DIP_DI_FCLK_PHYS	0x1f201749

#define DIP_DI_ROUTE		0x363c
#define DIP_DI_ALT_Y0		0x3644
#define DIP_DI_ALT_Y1		0x3648
#define DIP_DI_ALT_UV		0x3656
#define DIP_DI_SLOT		0x367a
#define DIP_DI_CAP_ROUTE	(BIT(7) | GENMASK(13, 12))

#define XC_DI_MODE		0x134302
#define XC_DI_FEATURES		0x134304
#define XC_DI_FILTER		0x134306
#define XC_DI_MIU		0x13430e
#define XC_DI_ACK		0x134312
#define XC_DI_STATUS		0x134314
#define XC_DI_W_Y		0x134320
#define XC_DI_CONTROL		0x134328
#define XC_DI_FIELD_CTRL	0x13432a
#define XC_DI_W_WIDTH		0x13433e
#define XC_DI_W_UV		0x134340
#define XC_DI_FILM_THRESH	0x13434c
#define XC_DI_R_WIDTH		0x13434e
#define XC_DI_W_HEIGHT		0x13435e
#define XC_DI_W_END		0x134360
#define XC_DI_R_HEIGHT		0x13436e
#define XC_DI_AUX_ACK		0x134372
#define XC_DI_PHASE		0x134376
#define XC_DI_HISTORY		0x134378
#define XC_DI_W_PITCH		0x13437e
#define XC_DI_AUX_END		0x134380
#define XC_DI_SPAN0		0x1343a0
#define XC_DI_SPAN1		0x1343c0
#define XC_DI_REQ		0x1343de
#define XC_DI_SPAN2		0x1343e0
#define XC_DI_SPAN3		0x1343e4
#define XC_DI_R_PITCH		0x1343e8
#define XC_DI_R_Y		0x1343f0
#define XC_DI_R_UV		0x1343f4
#define XC_DI_R_PHASE		0x1343f8
#define XC_DI_QUALIFIER		0x1343fa
#define XC_DI_LIMIT		0x1343fc
#define XC_DI_FIFO		0x1343fe
#define XC_DI_MADI_FILTER	0x134720
#define XC_DI_REPEAT		0x1347e4
#define XC_DI_BOB_Y		0x1347f0
#define XC_DI_BOB_C		0x1347f2
#define XC_DI_HVSP_INPUT	0x13b602
#define XC_DI_HVSP_BYPASS	0x13b680
#define XC_DI_SD_CTRL		0x13b702
#define XC_DI_SD_ENHANCE	0x13b730
#define XC_DI_FILM_CTRL		0x13c002
#define XC_DI_FILM_SELECT	0x13c020
#define XC_DI_FILM_STARTUP	0x13c02e
#define XC_DI_FILM_ENABLE	0x13c048
#define XC_DI_FILM_FIRST	0x13c0e6
#define XC_DI_WEAVE_STARTUP	0x13c0f0
#define XC_DI_FILM_PATH		0x13c70c

enum dip_di_mode {
	DIP_DI_OFF = 0,
	DIP_DI_FIELDS = 2,
	DIP_DI_MODE8 = 8,
};

enum dip_di_bank {
	DIP_DI_BANK_43,
	DIP_DI_BANK_47,
	DIP_DI_BANK_B6,
	DIP_DI_BANK_B7,
	DIP_DI_BANK_C0,
	DIP_DI_BANK_C7,
	DIP_DI_BANK_COUNT,
};

struct dip_clocks {
	u8 write;
	u8 read;
	u8 mux;
	u16 div;
	u16 miu;
	u16 sram;
};

struct dip_di_mask {
	u32 reg;
	u16 mask;
};

#define DIP_DI_WORD(r)		{ (r), U16_MAX }
#define DIP_DI_PAIR(r)		DIP_DI_WORD(r), DIP_DI_WORD((r) + 2)

static const struct dip_di_mask dip_di_restore_masks[] = {
	DIP_DI_PAIR(DIP_HSD_RATIO), DIP_DI_PAIR(DIP_VSD_RATIO),
	{ DIP_HVSP_CTRL, BIT(5) | DIP_422_CBCR_SWAP | BIT(0) }, { DIP_R2Y_CTRL, BIT(0) },
	{ DIP_AVERAGE_CTRL, BIT(15) }, { DIP_VSD_MODE, BIT(12) },
	DIP_DI_WORD(DIP_CAPTURE_HDELAY), DIP_DI_WORD(DIP_CAPTURE_VDELAY),
	DIP_DI_WORD(DIP_CAPTURE_HSTART), DIP_DI_WORD(DIP_CAPTURE_HEND),
	DIP_DI_WORD(DIP_CAPTURE_VSTART), DIP_DI_WORD(DIP_CAPTURE_VEND),
	{ DIP_CAPTURE_HEIGHT, BIT(15) | GENMASK(12, 0) },
	{ DIP_INPUT_MODE, GENMASK(4, 0) }, { DIP_INPUT_LAYOUT, BIT(10) | BIT(9) },
	{ DIP_INPUT_CSC, GENMASK(1, 0) },
	{ DIP_INPUT_WIDTH, BIT(15) | BIT(14) | GENMASK(11, 0) },
	{ DIP_TRIGGER_LEGACY, BIT(15) | BIT(14) },
	DIP_DI_PAIR(DIPR_Y_BASE), DIP_DI_PAIR(DIPR_UV_BASE),
	DIP_DI_PAIR(DIP_DI_ALT_Y0), DIP_DI_PAIR(DIP_DI_ALT_Y1), DIP_DI_PAIR(DIP_DI_ALT_UV),
	DIP_DI_PAIR(DIPW_Y_BASE), DIP_DI_PAIR(DIPW_UV_BASE),
	DIP_DI_PAIR(DIPW_END), DIP_DI_PAIR(DIPW_UV_END),
	DIP_DI_PAIR(DIPW_Y_SPAN), DIP_DI_PAIR(DIPW_UV_SPAN),
	DIP_DI_WORD(DIPR_WIDTH), DIP_DI_WORD(DIPR_HEIGHT), DIP_DI_WORD(DIPR_PITCH),
	DIP_DI_WORD(DIPW_HEIGHT), DIP_DI_WORD(DIPW_PITCH), DIP_DI_WORD(DIPW_LINE_PIXELS),
	{ DIP_MIU_SELECT, GENMASK(15, 13) | BIT(9) },
	{ DIPR_SOURCE_MODE, GENMASK(9, 0) },
	{ DIPR_BURST, BIT(15) | BIT(14) | GENMASK(6, 0) },
	{ DIPR_FIFO_MODE, BIT(15) }, { DIP_DI_SLOT, GENMASK(15, 12) },
	{ DIP_RESET, BIT(6) | GENMASK(13, 12) },
	{ DIPW_ARB, BIT(14) | GENMASK(4, 0) }, { DIPW_ALPHA, GENMASK(7, 0) },
	{ DIPW_FRAME_CTRL, BIT(14) | BIT(11) }, { DIPW_FEATURES, BIT(4) },
	{ DIP_FORMAT_EXT, GENMASK(15, 12) | BIT(10) | BIT(9) },
	{ DIPW_MODE, BIT(14) | BIT(12) | BIT(10) | BIT(7) | BIT(6) },
	{ DIPW_FORMAT, BIT(11) | BIT(6) | GENMASK(5, 4) },
	{ DIPW_BURST, BIT(13) | GENMASK(6, 0) },
	{ DIPW_CSC, BIT(14) | BIT(11) | GENMASK(6, 0) },
	{ XC_DI_MIU, BIT(15) },
	DIP_DI_PAIR(XC_DI_W_Y), DIP_DI_PAIR(XC_DI_W_UV),
	DIP_DI_PAIR(XC_DI_R_Y), DIP_DI_PAIR(XC_DI_R_UV),
	DIP_DI_PAIR(XC_DI_W_END), DIP_DI_PAIR(XC_DI_AUX_END),
	DIP_DI_PAIR(XC_DI_SPAN0), DIP_DI_PAIR(XC_DI_SPAN1),
	DIP_DI_PAIR(XC_DI_SPAN2), DIP_DI_PAIR(XC_DI_SPAN3),
	DIP_DI_WORD(XC_DI_W_WIDTH), DIP_DI_WORD(XC_DI_R_WIDTH),
	DIP_DI_WORD(XC_DI_W_HEIGHT), DIP_DI_WORD(XC_DI_R_HEIGHT),
	DIP_DI_WORD(XC_DI_W_PITCH), DIP_DI_WORD(XC_DI_R_PITCH),
	{ XC_DI_MODE, GENMASK(5, 4) | GENMASK(2, 0) },
	DIP_DI_WORD(XC_DI_FEATURES), DIP_DI_WORD(XC_DI_FILTER),
	DIP_DI_WORD(XC_DI_REQ), DIP_DI_WORD(XC_DI_CONTROL), DIP_DI_WORD(XC_DI_QUALIFIER),
	{ XC_DI_LIMIT, GENMASK(5, 0) }, { XC_DI_FIFO, GENMASK(14, 8) | GENMASK(6, 0) },
	{ XC_DI_FIELD_CTRL, BIT(13) | BIT(6) | BIT(5) | BIT(3) },
	{ XC_DI_PHASE, BIT(14) | GENMASK(9, 6) | GENMASK(3, 0) },
	{ XC_DI_R_PHASE, GENMASK(11, 6) }, { XC_DI_HISTORY, BIT(14) | GENMASK(6, 0) },
	{ XC_DI_FILM_THRESH, GENMASK(14, 8) | GENMASK(5, 0) },
	{ XC_DI_MADI_FILTER, BIT(7) }, { XC_DI_REPEAT, BIT(8) },
	{ XC_DI_BOB_Y, 0x008f }, { XC_DI_BOB_C, 0x008f },
	{ XC_DI_HVSP_INPUT, BIT(1) }, { XC_DI_HVSP_BYPASS, BIT(0) },
	{ XC_DI_SD_CTRL, BIT(3) | BIT(0) }, { XC_DI_SD_ENHANCE, BIT(0) },
	{ XC_DI_FILM_CTRL, BIT(15) | BIT(2) }, { XC_DI_FILM_SELECT, GENMASK(15, 14) },
	{ XC_DI_FILM_STARTUP, GENMASK(8, 4) }, { XC_DI_FILM_ENABLE, BIT(15) },
	{ XC_DI_FILM_FIRST, BIT(1) }, { XC_DI_WEAVE_STARTUP, GENMASK(6, 5) },
	{ XC_DI_FILM_PATH, BIT(8) },
	{ DIP_CLOCK_ENABLE, BIT(0) }, { DIP_CAPTURE_FIFO, BIT(0) },
	{ DIP_CAPTURE_CTRL, GENMASK(1, 0) }, { DIP_INPUT_ENABLE, GENMASK(1, 0) },
	{ DIP_PROGRESSIVE, BIT(11) }, { DIP_CAPTURE_FIELD, DIP_DI_CAP_ROUTE },
	{ DIP_DI_ROUTE, BIT(0) },
	{ DIPW_ENABLE, DIPW_STOP | BIT(15) | BIT(14) | GENMASK(7, 0) },
	{ DIPR_FORMAT, DIPR_START | GENMASK(7, 5) },
	{ DIPR_TRIGGER, DIPR_FIRE | BIT(7) | BIT(6) | BIT(3) },
	{ DIP_IRQ_MASK, DIP_IRQ_BITS },
};
#undef DIP_DI_WORD
#undef DIP_DI_PAIR

/* C2P_DIP v17596, DIP_NR rule 0, level 2 (bank 0x1346). */
struct dip_nr_coeff {
	u8 reg;
	u8 mask;
	u8 value;
};

static const struct dip_nr_coeff dip_nr_level2[] = {
	{ 0x44, 0x03, 0x03 }, { 0x56, 0x0f, 0x03 },
	{ 0xb0, 0xff, 0x00 }, { 0xb1, 0xff, 0x21 },
	{ 0xb2, 0xff, 0x64 }, { 0xb3, 0xff, 0xb9 },
	{ 0xb4, 0xff, 0xed }, { 0xb5, 0xff, 0xff },
	{ 0xb6, 0xff, 0xff }, { 0xb7, 0xff, 0xff },
	{ 0x42, 0x03, 0x03 }, { 0x43, 0x03, 0x03 },
	{ 0x4c, 0x0f, 0x03 }, { 0x4e, 0xfc, 0x48 },
	{ 0x4f, 0xff, 0xa0 }, { 0x4a, 0x0f, 0x0f },
	{ 0x80, 0xff, 0xdf }, { 0x81, 0xff, 0x9b },
	{ 0x82, 0xff, 0x15 }, { 0x83, 0xff, 0x00 },
	{ 0x84, 0xff, 0x00 }, { 0x85, 0xff, 0x00 },
	{ 0x86, 0xff, 0x00 }, { 0x87, 0xff, 0x00 },
	{ 0x88, 0xff, 0xdf }, { 0x89, 0xff, 0x9b },
	{ 0x8a, 0xff, 0x57 }, { 0x8b, 0xff, 0x13 },
	{ 0x8c, 0xff, 0x00 }, { 0x8d, 0xff, 0x00 },
	{ 0x8e, 0xff, 0x00 }, { 0x8f, 0xff, 0x00 },
};

static const u32 dip_di_bank_phys[DIP_DI_BANK_COUNT] = {
	0x1f268600, 0x1f268e00, 0x1f276c00, 0x1f276e00, 0x1f278000, 0x1f278e00,
};

struct dip_di_state {
	void __iomem *bank[DIP_DI_BANK_COUNT];
	void __iomem *nr;
	void __iomem *fclk;
	void *cpu;
	dma_addr_t dma;
	const void *owner;
	enum dip_di_mode mode;
	struct dip_clocks saved_clocks;
	u16 saved[ARRAY_SIZE(dip_di_restore_masks)];
	u8 saved_nr[ARRAY_SIZE(dip_nr_level2)];
	u16 filter_gate;
	u8 phase;
	u8 warm;
	bool last_bottom;
	bool filter_saved;
	bool dnr_seeded;
	bool dnr_phase;
	bool nr_saved;
};

struct dip_format {
	u32 fourcc;
	u8 cpp;
	u8 read;
	u8 write;
	u8 min_width;
	bool rgb;
	bool capture_only;
	u16 write_swap;
};

static const struct dip_format dip_formats[] = {
	{ V4L2_PIX_FMT_YUYV,        2, 0, 0,  64 },
	{ V4L2_PIX_FMT_NV12,        1, 3, 3, 128 },
	{ V4L2_PIX_FMT_NV12_16L32,  1, 3, 3, 128 },
	{ V4L2_PIX_FMT_XBGR32,      4, 2, 2,  32, true },
	{ V4L2_PIX_FMT_ABGR32,      4, 2, 2,  32, true },
	{ V4L2_PIX_FMT_RGB565,      2, 1, 1,  64, true },
	/* HAL_XC_DIP_Set{UV,YC}Swap affect DIPW, not the DIPR reader. */
	{ V4L2_PIX_FMT_YVYU,        2, 0, 0,  64, false, true, BIT(14) },
	{ V4L2_PIX_FMT_UYVY,        2, 0, 0,  64, false, true, BIT(15) },
	{ V4L2_PIX_FMT_NV21,        1, 3, 3, 128, false, true, BIT(14) },
};

struct dip_dev {
	struct device *dev;
	void __iomem *regs;
	void __iomem *clock;
	void __iomem *miu_gate;
	void __iomem *sram_gate;
	void __iomem *hvsp;
	void __iomem *divider;
	void __iomem *ipmux;
	dma_addr_t pool_base;
	size_t pool_size;
	struct mutex lock;
	struct mutex hw_lock;
	bool removing;
	struct work_struct work;
	struct v4l2_device v4l2;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m;
	struct dip_di_state di;
};

struct dip_ctx {
	struct v4l2_fh fh;
	struct dip_dev *dip;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_pix_format out;
	struct v4l2_pix_format cap;
	struct v4l2_rect crop;
	dma_addr_t mirror_dma;
	void *mirror_buf;
	unsigned int sequence;
	bool dnr;
	bool hflip;
	bool vflip;
	bool rotate_180;
	bool aborting;
};

static unsigned int dip_mirror(const struct dip_ctx *ctx)
{
	unsigned int mirror = (ctx->hflip ? DIP_MIRROR_H : 0) |
			      (ctx->vflip ? DIP_MIRROR_V : 0);

	return ctx->rotate_180 ? mirror ^ DIP_MIRROR_180 : mirror;
}

static struct dip_ctx *dip_file_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct dip_ctx, fh);
}

static u16 dip_read(struct dip_dev *dip, unsigned int reg)
{
	return readw(dip->regs + DIP_REG(reg));
}

static void dip_write(struct dip_dev *dip, unsigned int reg, u16 value)
{
	writew(value, dip->regs + DIP_REG(reg));
}

static void dip_update(struct dip_dev *dip, unsigned int reg, u16 mask, u16 value)
{
	dip_write(dip, reg, (dip_read(dip, reg) & ~mask) | (value & mask));
}

static void dip_write32(struct dip_dev *dip, unsigned int reg, u32 value)
{
	dip_write(dip, reg, lower_16_bits(value));
	dip_write(dip, reg + 2, upper_16_bits(value));
}

static void dip_update8(void __iomem *reg, u8 mask, u8 value)
{
	writeb((readb(reg) & ~mask) | value, reg);
}

static const struct dip_format *dip_find_format(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(dip_formats); i++)
		if (dip_formats[i].fourcc == fourcc)
			return &dip_formats[i];

	return &dip_formats[0];
}

static u32 dip_payload(const struct v4l2_pix_format *p)
{
	u32 size = p->bytesperline * p->height;

	return dip_find_format(p->pixelformat)->cpp == 1 ? size * 3 / 2 : size;
}

static void dip_capture_colorimetry(struct v4l2_pix_format *dst,
				   const struct v4l2_pix_format *src)
{
	bool in_rgb = dip_find_format(src->pixelformat)->rgb;
	bool out_rgb = dip_find_format(dst->pixelformat)->rgb;

	dst->colorspace = src->colorspace;
	dst->xfer_func = src->xfer_func;
	dst->ycbcr_enc = src->ycbcr_enc;
	dst->quantization = src->quantization;
	if (in_rgb == out_rgb)
		return;

	/* DIPW CSC: BT.601 limited YUV -> full RGB; full RGB -> full YUV. */
	dst->ycbcr_enc = V4L2_YCBCR_ENC_601;
	dst->colorspace = out_rgb ? V4L2_COLORSPACE_SRGB : V4L2_COLORSPACE_SMPTE170M;
	dst->quantization = V4L2_QUANTIZATION_FULL_RANGE;
}

static void dip_try_format(struct v4l2_pix_format *p, bool capture)
{
	const struct dip_format *f = dip_find_format(p->pixelformat);
	bool wide = !capture && f->fourcc == V4L2_PIX_FMT_YUYV;
	unsigned int max_width = wide ? DIP_MAX_READ_WIDTH : DIP_MAX_WIDTH;
	unsigned int max_height = wide ? DIP_MAX_READ_HEIGHT : DIP_MAX_HEIGHT;
	unsigned int height_align = f->cpp == 1 ? 64 : 1;
	bool extended = p->priv == V4L2_PIX_FMT_PRIV_MAGIC;
	bool rgb = f->rgb;
	bool alternate = !capture && (f->fourcc == V4L2_PIX_FMT_YUYV ||
				      f->fourcc == V4L2_PIX_FMT_NV12_16L32) &&
			 p->field == V4L2_FIELD_ALTERNATE;

	if (!capture && f->capture_only) {
		p->pixelformat = V4L2_PIX_FMT_YUYV;
		dip_try_format(p, false);
		return;
	}

	p->pixelformat = f->fourcc;
	if (alternate) {
		p->width = DIP_DI_WIDTH;
		p->height = round_down(clamp_t(u32, p->height, max(16U, height_align),
					      DIP_DI_MAX_HEIGHT / 2), max(2U, height_align));
		p->field = V4L2_FIELD_ALTERNATE;
	} else {
		p->width = round_down(clamp_t(u32, p->width, f->min_width, max_width),
				      DIP_BURST);
		p->height = round_down(clamp_t(u32, p->height, max(16U, height_align),
					      max_height), height_align);
		p->field = V4L2_FIELD_NONE;
	}
	p->bytesperline = p->width * f->cpp;
	/* Keep one owned burst at the DMA limit programmed for DIPW. */
	p->sizeimage = dip_payload(p) + (capture ? DIP_BURST : 0);
	if (!p->colorspace || rgb)
		p->colorspace = rgb ? V4L2_COLORSPACE_SRGB : V4L2_COLORSPACE_SMPTE170M;
	if (!extended || rgb || p->ycbcr_enc == V4L2_YCBCR_ENC_DEFAULT)
		p->ycbcr_enc = V4L2_MAP_YCBCR_ENC_DEFAULT(p->colorspace);
	if (!extended || p->quantization == V4L2_QUANTIZATION_DEFAULT)
		p->quantization = V4L2_MAP_QUANTIZATION_DEFAULT(rgb, p->colorspace,
							       p->ycbcr_enc);
	if (!extended || rgb || p->xfer_func == V4L2_XFER_FUNC_DEFAULT)
		p->xfer_func = V4L2_MAP_XFER_FUNC_DEFAULT(p->colorspace);
	p->flags = 0;
	p->priv = V4L2_PIX_FMT_PRIV_MAGIC;
}

static bool dip_dma_span(const struct dip_dev *dip, dma_addr_t addr, size_t len)
{
	/* Keep device DMA, including imported buffers, in the board's DIP pool. */
	if (!IS_ALIGNED(addr, DIP_BURST) || addr < dip->pool_base)
		return false;
	addr -= dip->pool_base;
	return addr < dip->pool_size && len <= dip->pool_size - addr;
}

static void dip_ack(struct dip_dev *dip, unsigned int reg, u8 status)
{
	if (!status)
		return;
	dip_update(dip, reg, DIP_IRQ_BITS, status);
	dip_update(dip, reg, DIP_IRQ_BITS, 0);
}

static void dip_disarm(struct dip_dev *dip)
{
	dip_update(dip, DIPR_TRIGGER, DIPR_FIRE, 0);
	dip_update(dip, DIPR_FORMAT, DIPR_START, 0);
	dip_update(dip, DIPW_ENABLE, DIPW_STOP, DIPW_STOPPED);
}

static void dip_reset(struct dip_dev *dip)
{
	dip_update(dip, DIP_RESET, BIT(0), BIT(0));
	dip_update(dip, DIP_RESET, BIT(0), 0);
}

static void dip_start_clocks(struct dip_dev *dip, struct dip_clocks *saved)
{
	/* HAL_XC_DIP_Init programs these XC select fields before the scaler. */
	saved->div = readw(dip->divider);
	writew((saved->div & ~DIP_DIV_MASK) | DIP_DIV_INIT, dip->divider);
	saved->mux = readb(dip->ipmux);
	dip_update8(dip->ipmux, DIP_IPMUX_GATE, 0);
	saved->write = readb(dip->clock + DIPW_CLK);
	writeb((saved->write & ~(DIP_CLK_SEL | DIPW_CLK_GATE)) | DIPW_CLK_SRC,
	       dip->clock + DIPW_CLK);
	saved->read = readb(dip->clock + DIPR_CLK);
	writeb(saved->read & ~DIPR_CLK_GATE, dip->clock + DIPR_CLK);
	saved->miu = readw(dip->miu_gate);
	writew(saved->miu & ~DIPR_MIU_GATE, dip->miu_gate);
	saved->sram = readw(dip->sram_gate);
	writew(saved->sram & ~DIPR_SRAM_GATE, dip->sram_gate);
}

static void dip_stop_clocks(struct dip_dev *dip, const struct dip_clocks *saved)
{
	writew((readw(dip->sram_gate) & ~DIPR_SRAM_GATE) | (saved->sram & DIPR_SRAM_GATE),
	       dip->sram_gate);
	writew((readw(dip->miu_gate) & ~DIPR_MIU_GATE) | (saved->miu & DIPR_MIU_GATE),
	       dip->miu_gate);
	dip_update8(dip->clock + DIPR_CLK, DIPR_CLK_GATE, saved->read & DIPR_CLK_GATE);
	dip_update8(dip->clock + DIPW_CLK, DIP_CLK_SEL | DIPW_CLK_GATE,
		    saved->write & (DIP_CLK_SEL | DIPW_CLK_GATE));
	dip_update8(dip->ipmux, DIP_IPMUX_GATE, saved->mux & DIP_IPMUX_GATE);
	writew((readw(dip->divider) & ~DIP_DIV_MASK) | (saved->div & DIP_DIV_MASK),
	       dip->divider);
}

static void dip_hvsp_axis(struct dip_dev *dip, unsigned int step_reg,
			  unsigned int phase_reg, unsigned int coeff_reg,
			  unsigned int src, unsigned int dst)
{
	u32 step = 0, phase = 0;
	u16 mode = BIT(4), coeff = 0, filter = 0;
	u32 numerator = src << HVSP_STEP_SHIFT;

	if (src != dst) {
		step = DIV_ROUND_CLOSEST(numerator, dst);
		phase = numerator / dst;
		if (src < dst) {
			phase = (phase + BIT(HVSP_STEP_SHIFT) + 1) >> 1;
			mode = BIT(9);
			coeff = 0x2008;
			filter = 5;
		} else {
			phase = (phase - BIT(HVSP_STEP_SHIFT) + 1) >> 1;
			mode = 0;
		}
		mode |= BIT(8);
	}
	writew(lower_16_bits(phase), dip->hvsp + phase_reg * 2);
	writew(upper_16_bits(phase), dip->hvsp + (phase_reg + 2) * 2);
	writew(lower_16_bits(step), dip->hvsp + step_reg * 2);
	writew(mode | upper_16_bits(step), dip->hvsp + (step_reg + 2) * 2);
	writew(coeff, dip->hvsp + coeff_reg * 2);
	writew(filter, dip->hvsp + (coeff_reg + 2) * 2);
}

static void dip_hvsp(struct dip_dev *dip, unsigned int width, unsigned int height,
		     const struct v4l2_pix_format *dst)
{
	writew(0, dip->hvsp + HVSP_MODE * 2);
	writew(BIT(7), dip->hvsp + HVSP_PATH * 2);
	dip_hvsp_axis(dip, HVSP_H_STEP, HVSP_H_PHASE, HVSP_H_COEFF, width, dst->width);
	dip_hvsp_axis(dip, HVSP_V_STEP, HVSP_V_PHASE, HVSP_V_COEFF, height, dst->height);
	/* Use hardware bilinear scaling; polyphase SRAM is uninitialized on cold boot. */
	writew(0, dip->hvsp + HVSP_FILTER * 2);
	writew(0, dip->hvsp + HVSP_FILTER_ENABLE * 2);
	writew(width, dip->hvsp + HVSP_SRC_WIDTH * 2);
	writew(height, dip->hvsp + HVSP_SRC_HEIGHT * 2);
	writew(dst->width, dip->hvsp + HVSP_DST_WIDTH * 2);
	writew(dst->height, dip->hvsp + HVSP_DST_HEIGHT * 2);
}

static void dip_program(struct dip_dev *dip, const struct v4l2_pix_format *s,
			const struct v4l2_pix_format *d, const struct v4l2_rect *crop,
			u32 src, u32 dst, unsigned int mirror)
{
	const struct dip_format *sf = dip_find_format(s->pixelformat);
	const struct dip_format *df = dip_find_format(d->pixelformat);
	unsigned int scale_width = min_t(unsigned int, crop->width, DIP_MAX_WIDTH);
	u32 hsd = 0;
	u32 s_y = s->bytesperline * s->height, d_y = d->bytesperline * d->height;
	bool s_420 = sf->cpp == 1, d_420 = df->cpp == 1;
	bool y2r = !sf->rgb && df->rgb;
	bool r2y = sf->rgb && !df->rgb;
	u16 source = BIT(9) | (dip_read(dip, DIP_PATH_STATUS) & BIT(15) ? 0 : BIT(8));
	unsigned int fetch = s->width;
	unsigned int burst = min_t(unsigned int, 32, d->bytesperline / 64);
	unsigned int requests, read_burst = 15, write_req = 16;
	u32 payload = d->sizeimage - DIP_BURST;
	u32 write_span = d_420 ? payload : d->width * d->height;
	u32 end = (dst + payload) / DIP_BURST | DIP_ADDR_BOUND_ENABLE;

	if (s_420) {
		fetch = min_t(unsigned int, s->width * 3 / 2, DIP_MAX_WIDTH);
		requests = fetch / DIP_BURST;
		for (read_burst = min(requests, 60U); requests % read_burst; read_burst--)
			;
		read_burst--;
	}
	if (s->width > DIP_MAX_WIDTH) {
		requests = s->bytesperline / DIP_BURST;
		for (read_burst = 60; requests % read_burst; read_burst--)
			;
		read_burst--;
	}
	if (crop->width > scale_width)
		hsd = BIT(31) | (((scale_width << HVSP_STEP_SHIFT) / crop->width) + 1);
	if (d->width <= DIP_BURST * 16) {
		requests = d->bytesperline / DIP_BURST;
		while (requests % write_req)
			write_req--;
		write_req = (write_req - 1) & ~1U;
	}

	/* Feed DIPW0 from DIPR and route through the progressive scaler. */
	dip_update(dip, DIP_CLOCK_ENABLE, BIT(0), BIT(0));
	dip_update(dip, DIP_CAPTURE_FIFO, BIT(0), BIT(0));
	dip_update(dip, DIP_PROGRESSIVE, BIT(11), 0);
	dip_update(dip, DIP_TRIGGER_LEGACY, BIT(15), d_420 ? BIT(15) : 0);
	dip_update(dip, DIP_TRIGGER_LEGACY, BIT(14), 0);
	/* DIPW alpha is constant opaque, including ABGR32 capture. */
	dip_write(dip, DIPW_ENABLE, DIPW_STOPPED | df->write_swap |
		  (df->cpp == 4 ? 0xff : 0));
	dip_write(dip, DIPW_FRAME_CTRL, BIT(11));
	dip_update(dip, DIPW_FEATURES, BIT(4), BIT(4));
	dip_update(dip, DIP_FORMAT_EXT, GENMASK(14, 12) | DIPW_VFLIP | DIPW_HFLIP,
		   (mirror == DIP_MIRROR_V ? DIPW_VFLIP : 0) |
		   (mirror == DIP_MIRROR_H ? DIPW_HFLIP : 0));
	dip_update(dip, DIPW_MODE, BIT(14) | BIT(10) | BIT(6),
		   BIT(10) | (s_420 ? BIT(6) : 0));

	/* The capture window is one-based. DIPR feeds the dedicated scaler. */
	dip_write32(dip, DIP_HSD_RATIO, hsd);
	dip_write32(dip, DIP_VSD_RATIO,
		    scale_width != d->width || crop->height != d->height ? BIT(20) : 0);
	/* Horizontal-only reversal swaps Cb and Cr in each packed pair. */
	dip_update(dip, DIP_HVSP_CTRL, BIT(5) | DIP_422_CBCR_SWAP | BIT(0),
		   BIT(0) | (!df->rgb ? BIT(5) : 0) |
		   (mirror == DIP_MIRROR_H && !df->rgb && !d_420 ?
		    DIP_422_CBCR_SWAP : 0));
	dip_update(dip, DIP_R2Y_CTRL, BIT(0), r2y ? BIT(0) : 0);
	dip_update(dip, DIP_AVERAGE_CTRL, BIT(15), 0);
	dip_update(dip, DIP_VSD_MODE, BIT(12), !df->rgb ? BIT(12) : 0);
	dip_write(dip, DIP_CAPTURE_VDELAY, 0);
	dip_write(dip, DIP_CAPTURE_HDELAY, 0);
	dip_update(dip, DIP_CAPTURE_CTRL, 3, 3);
	dip_write(dip, DIP_CAPTURE_HSTART, crop->left + 1);
	dip_write(dip, DIP_CAPTURE_HEND, crop->left + crop->width);
	dip_write(dip, DIP_CAPTURE_VSTART, crop->top + 1);
	dip_write(dip, DIP_CAPTURE_VEND, crop->top + crop->height);
	dip_update(dip, DIP_CAPTURE_FIELD, DIP_DI_CAP_ROUTE, 0);
	dip_update(dip, DIP_CAPTURE_HEIGHT, GENMASK(12, 0), crop->height);
	dip_hvsp(dip, scale_width, crop->height, d);

	/* MIU0 addresses are in 32-byte bursts; pitch is in pixels. */
	dip_update(dip, DIP_INPUT_CSC, GENMASK(1, 0), 0);
	dip_update(dip, DIP_INPUT_LAYOUT, BIT(10) | BIT(9), !sf->rgb ? BIT(9) : 0);
	dip_update(dip, DIP_INPUT_ENABLE, GENMASK(1, 0), GENMASK(1, 0));
	dip_update(dip, DIPR_SOURCE_MODE, GENMASK(9, 0), source);
	dip_update(dip, DIP_MIU_SELECT, GENMASK(15, 13) | BIT(9), 0);
	dip_write32(dip, DIPR_Y_BASE, src / DIP_BURST);
	dip_write32(dip, DIPR_UV_BASE, (s_420 ? src + s_y : src) / DIP_BURST);
	dip_write(dip, DIPR_WIDTH, fetch);
	dip_write(dip, DIPR_HEIGHT, s->height);
	dip_write(dip, DIPR_PITCH, s->bytesperline / sf->cpp);
	dip_write(dip, DIPR_FORMAT, sf->read << 6 | BIT(5));
	dip_write(dip, DIPR_TRIGGER, s_420 ? BIT(3) : 0);
	dip_write(dip, DIPR_FIFO_MODE, 0);
	dip_write(dip, DIPR_BURST, BIT(14) | read_burst);
	dip_update(dip, DIPW_MODE, BIT(12), 0);
	dip_update(dip, DIP_FORMAT_EXT, GENMASK(15, 12), 0);

	dip_write(dip, DIPW_FORMAT, BIT(11) | BIT(6) | df->write << 4);
	dip_write32(dip, DIPW_Y_BASE, dst / DIP_BURST);
	dip_write32(dip, DIPW_UV_BASE, d_420 ? (dst + d_y) / DIP_BURST : 0);
	dip_write32(dip, DIPW_END, end);
	dip_update(dip, DIPW_ARB, BIT(14) | GENMASK(4, 0), 7);
	dip_update(dip, DIP_RESET, BIT(6) | GENMASK(13, 12), BIT(6) | BIT(13));
	dip_write32(dip, DIPW_UV_END, d_420 ? end : 0);
	dip_write(dip, DIPW_PITCH, d->bytesperline / df->cpp);
	dip_write(dip, DIPW_HEIGHT, d->height);
	dip_write(dip, DIPW_LINE_PIXELS, d->width);
	dip_write32(dip, DIPW_Y_SPAN, write_span);
	dip_write32(dip, DIPW_UV_SPAN, write_span);
	dip_update(dip, DIPW_ALPHA, GENMASK(7, 0), 0xff);
	dip_write(dip, DIPW_BURST, BIT(13) | burst);
	dip_write(dip, DIPW_CSC, write_req | (y2r ? BIT(11) : 0));
	dip_update(dip, DIP_INPUT_MODE, GENMASK(4, 0), 3);
	/* The input width is staged before asserting the XC width latch. */
	dip_update(dip, DIP_INPUT_WIDTH, BIT(15) | BIT(14), 0);
	dip_update(dip, DIP_INPUT_WIDTH, GENMASK(11, 0), fetch / 2);
	dip_update(dip, DIP_INPUT_WIDTH, BIT(15), BIT(15));
}

static int dip_run(struct dip_ctx *ctx, const struct v4l2_pix_format *src_fmt,
		   const struct v4l2_rect *crop, dma_addr_t src, dma_addr_t dst,
		   unsigned int mirror)
{
	struct dip_dev *dip = ctx->dip;
	struct dip_clocks saved;
	u16 write_status, read_status;
	int ret = 0;

	dip_start_clocks(dip, &saved);
	dip_disarm(dip);
	dip_reset(dip);
	dip_program(dip, src_fmt, &ctx->cap, crop, src, dst, mirror);
	/* Poll fresh completion status from both DMA clients. */
	dip_ack(dip, DIP_IRQ_CLEAR, DIP_IRQ_BITS);
	dip_ack(dip, DIPR_IRQ_CLEAR, DIP_IRQ_BITS);
	dip_update(dip, DIP_IRQ_MASK, DIP_IRQ_BITS, DIP_IRQ_BITS & ~DIP_FRAME_DONE);
	if (!READ_ONCE(ctx->aborting) && !READ_ONCE(dip->removing)) {
		dma_wmb();
		mstar_flush_miu_pipe();
		dip_update(dip, DIPR_FORMAT, DIPR_START, DIPR_START);
		dip_update(dip, DIPW_ENABLE, DIPW_STOP, 0);
		dip_update(dip, DIPR_TRIGGER, DIPR_FIRE, DIPR_FIRE);
		ret = read_poll_timeout(dip_read, write_status,
					(write_status & DIP_FRAME_DONE &&
					 dip_read(dip, DIPR_IRQ_STATUS) & DIP_FRAME_DONE) ||
					READ_ONCE(ctx->aborting) || READ_ONCE(dip->removing),
					DIP_POLL_US, DIP_TIMEOUT_MS * USEC_PER_MSEC,
					false, dip, DIP_IRQ_STATUS);
	}
	write_status = dip_read(dip, DIP_IRQ_STATUS);
	read_status = dip_read(dip, DIPR_IRQ_STATUS);
	dip_disarm(dip);
	dip_update(dip, DIP_IRQ_MASK, DIP_IRQ_BITS, DIP_IRQ_BITS);
	dip_ack(dip, DIP_IRQ_CLEAR, DIP_IRQ_BITS);
	dip_ack(dip, DIPR_IRQ_CLEAR, DIP_IRQ_BITS);

	if (READ_ONCE(ctx->aborting) || READ_ONCE(dip->removing)) {
		ret = -ECANCELED;
	} else if (ret || !(write_status & read_status & DIP_FRAME_DONE)) {
		dev_err_ratelimited(dip->dev,
				    "DIP frame timed out: WIRQ=%04x RIRQ=%04x write=%04x read=%04x trigger=%04x fetch=%04x path=%04x source=%04x\n",
				    write_status, read_status, dip_read(dip, DIPW_ENABLE),
				    dip_read(dip, DIPR_FORMAT), dip_read(dip, DIPR_TRIGGER),
				    dip_read(dip, DIP_INPUT_WIDTH), dip_read(dip, DIP_PATH_STATUS),
				    dip_read(dip, DIPR_SOURCE_MODE));
		ret = -ETIMEDOUT;
	}
	mstar_flush_miu_pipe();
	dip_reset(dip);
	dma_rmb();
	dip_stop_clocks(dip, &saved);
	return ret;
}

static void __iomem *dip_di_xc_reg(const struct dip_di_state *di, u32 reg)
{
	unsigned int i;
	u32 phys = 0x1f000000 + 2 * reg;
	u32 base = phys & ~0x1ffU;

	for (i = 0; i < ARRAY_SIZE(dip_di_bank_phys); i++)
		if (base == dip_di_bank_phys[i] && di->bank[i])
			return di->bank[i] + (phys - base);

	return NULL;
}

static void dip_di_xc_update(const struct dip_di_state *di, u32 reg, u16 mask, u16 value)
{
	void __iomem *p = dip_di_xc_reg(di, reg);

	if (mask != U16_MAX)
		value = (readw(p) & ~mask) | (value & mask);
	writew(value, p);
}

static void dip_di_xc_write32(const struct dip_di_state *di, u32 reg, u32 value)
{
	void __iomem *p = dip_di_xc_reg(di, reg);

	writew(lower_16_bits(value), p);
	writew(upper_16_bits(value), p + 4);
}

static void dip_di_snapshot(struct dip_dev *dip, bool restore)
{
	struct dip_di_state *di = &dip->di;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(dip_di_restore_masks); i++) {
		const struct dip_di_mask *r = &dip_di_restore_masks[i];
		void __iomem *p = r->reg < 0x10000 ? NULL : dip_di_xc_reg(di, r->reg);

		if (r->reg >= 0x10000 && !p)
			continue;

		if (!restore)
			di->saved[i] = (r->reg < 0x10000 ? dip_read(dip, r->reg) :
					readw(p)) & r->mask;
		else if (r->reg < 0x10000)
			dip_update(dip, r->reg, r->mask, di->saved[i]);
		else
			dip_di_xc_update(di, r->reg, r->mask, di->saved[i]);
	}
}

static void dip_di_nr_load(struct dip_di_state *di, bool enable)
{
	unsigned int i;

	if (!di->nr)
		return;
	if (enable && !di->nr_saved) {
		for (i = 0; i < ARRAY_SIZE(dip_nr_level2); i++) {
			u8 reg = dip_nr_level2[i].reg;
			void __iomem *p = di->nr + (reg & ~1) * 2 + (reg & 1);

			di->saved_nr[i] = readb(p) & dip_nr_level2[i].mask;
		}
		di->nr_saved = true;
	}
	for (i = 0; i < ARRAY_SIZE(dip_nr_level2); i++) {
		u8 reg = dip_nr_level2[i].reg;
		void __iomem *p = di->nr + (reg & ~1) * 2 + (reg & 1);

		if (enable)
			dip_update8(p, dip_nr_level2[i].mask, dip_nr_level2[i].value);
		else if (di->nr_saved)
			dip_update8(p, dip_nr_level2[i].mask, di->saved_nr[i]);
	}
	if (!enable)
		di->nr_saved = false;
}

static void dip_di_film(const struct dip_di_state *di, bool on)
{
	dip_di_xc_update(di, XC_DI_HISTORY, BIT(14), on ? BIT(14) : 0);
	if (on) {
		dip_di_xc_update(di, XC_DI_HISTORY, BIT(0), BIT(0));
		dip_di_xc_update(di, XC_DI_FILM_THRESH, 0x7f3f, 0x400a);
	}
	dip_di_xc_update(di, XC_DI_FILM_SELECT, BIT(15), on ? BIT(15) : 0);
	if (on)
		dip_di_xc_update(di, XC_DI_FILM_SELECT, BIT(14), BIT(14));
	dip_di_xc_update(di, XC_DI_FILM_ENABLE, BIT(15), on ? BIT(15) : 0);
	dip_di_xc_update(di, XC_DI_FILM_CTRL, BIT(15) | BIT(2), on ? BIT(15) | BIT(2) : 0);
}

static void dip_di_ack_all(struct dip_dev *dip)
{
	dip_ack(dip, DIP_IRQ_CLEAR, DIP_IRQ_BITS);
	dip_ack(dip, DIPR_IRQ_CLEAR, DIP_IRQ_BITS);
	writew(0xff, dip_di_xc_reg(&dip->di, XC_DI_ACK));
	writew(0xff, dip_di_xc_reg(&dip->di, XC_DI_AUX_ACK));
}

static u32 dip_di_prime_addr(const struct dip_di_state *di, unsigned int slot)
{
	return di->dma + DIP_DI_PRIME_OFFSET + slot * DIP_DI_PRIME_SLOT;
}

static void dip_di_program_io(struct dip_dev *dip, bool prime, enum dip_di_mode mode,
			      u16 frame_h, bool bottom, bool tiled, dma_addr_t src_dma,
			      dma_addr_t dst_dma)
{
	struct dip_di_state *di = &dip->di;
	u16 w = prime ? DIP_DI_PRIME_PITCH : DIP_DI_WIDTH;
	u16 wh = prime ? DIP_DI_PRIME_H : frame_h;
	u16 rh = !prime && mode == DIP_DI_FIELDS ? wh / 2 : wh;
	u16 parity = !prime && bottom ? BIT(7) : 0;
	u32 src = prime ? dip_di_prime_addr(di, 0) : src_dma;
	u32 dst = prime ? dip_di_prime_addr(di, 2) : dst_dma;
	u32 r_uv = prime ? dip_di_prime_addr(di, 1) : src + (tiled ? (u32)w * rh : 0);
	u32 w_uv = prime ? dip_di_prime_addr(di, 3) : dst;
	u32 y_bytes = (u32)w * wh;
	u32 dst_bytes = y_bytes * 2;
	u32 w_end = ((dst + dst_bytes) / DIP_BURST) | DIP_ADDR_BOUND_ENABLE;

	dip_update(dip, DIP_CLOCK_ENABLE, BIT(0), BIT(0));
	dip_update(dip, DIP_CAPTURE_FIFO, BIT(0), BIT(0));
	dip_update(dip, DIP_PROGRESSIVE, BIT(11), 0);
	dip_update(dip, DIP_TRIGGER_LEGACY, BIT(15) | BIT(14), 0);
	dip_write32(dip, DIP_HSD_RATIO, 0);
	dip_write32(dip, DIP_VSD_RATIO, 0);
	dip_update(dip, DIP_HVSP_CTRL, BIT(5) | DIP_422_CBCR_SWAP | BIT(0),
		   prime ? 0 : BIT(5));
	dip_update(dip, DIP_R2Y_CTRL, BIT(0), 0);
	dip_update(dip, DIP_AVERAGE_CTRL, BIT(15), 0);
	dip_update(dip, DIP_VSD_MODE, BIT(12), 0);
	dip_di_xc_update(di, XC_DI_HVSP_INPUT, BIT(1), 0);
	dip_di_xc_update(di, XC_DI_HVSP_BYPASS, BIT(0), BIT(0));
	dip_di_xc_update(di, XC_DI_SD_CTRL, BIT(3) | BIT(0), 0);
	dip_di_xc_update(di, XC_DI_SD_ENHANCE, BIT(0), 0);
	dip_write(dip, DIP_CAPTURE_HDELAY, 0);
	dip_write(dip, DIP_CAPTURE_VDELAY, 0);
	dip_update(dip, DIP_CAPTURE_CTRL, GENMASK(1, 0), GENMASK(1, 0));
	dip_write(dip, DIP_CAPTURE_HSTART, 1);
	dip_write(dip, DIP_CAPTURE_HEND, w);
	dip_write(dip, DIP_CAPTURE_VSTART, 1);
	dip_write(dip, DIP_CAPTURE_VEND, rh);
	dip_update(dip, DIP_CAPTURE_HEIGHT, BIT(15) | GENMASK(12, 0),
		   rh | (prime ? 0 : BIT(15)));
	dip_update(dip, DIP_INPUT_CSC, GENMASK(1, 0), 0);
	dip_update(dip, DIP_INPUT_LAYOUT, BIT(10) | BIT(9), prime ? 0 : BIT(9));
	dip_update(dip, DIP_INPUT_MODE, GENMASK(4, 0), 3);
	dip_update(dip, DIP_INPUT_ENABLE, GENMASK(1, 0), GENMASK(1, 0));
	dip_update(dip, DIP_INPUT_WIDTH, BIT(15) | BIT(14), 0);
	dip_update(dip, DIP_INPUT_WIDTH, GENMASK(11, 0), w / 2);
	dip_update(dip, DIP_INPUT_WIDTH, BIT(15), BIT(15));

	dip_update(dip, DIPR_SOURCE_MODE, GENMASK(9, 0), BIT(9) | BIT(8));
	dip_update(dip, DIP_MIU_SELECT, GENMASK(15, 13) | BIT(9), 0);
	dip_write32(dip, DIPR_Y_BASE, src / DIP_BURST);
	dip_write32(dip, DIPR_UV_BASE, r_uv / DIP_BURST);
	dip_write32(dip, DIP_DI_ALT_Y0, src / DIP_BURST);
	dip_write32(dip, DIP_DI_ALT_Y1, src / DIP_BURST);
	dip_write32(dip, DIP_DI_ALT_UV, r_uv / DIP_BURST);
	dip_write(dip, DIPR_WIDTH, w);
	dip_write(dip, DIPR_HEIGHT, rh);
	dip_write(dip, DIPR_PITCH, w);
	dip_update(dip, DIPR_FORMAT, GENMASK(7, 5), BIT(5) | (prime || tiled ? 0xc0 : 0));
	dip_update(dip, DIPR_TRIGGER, BIT(7) | BIT(6) | BIT(3),
		   parity | (prime || tiled ? BIT(3) : 0));
	dip_update(dip, DIPR_FIFO_MODE, BIT(15), 0);
	dip_update(dip, DIPR_BURST, BIT(15) | BIT(14) | GENMASK(6, 0),
		   BIT(14) | (tiled ? 59 : 3));

	dip_update(dip, DIPW_ENABLE, BIT(15) | BIT(14) | GENMASK(7, 0), 0);
	dip_update(dip, DIPW_FRAME_CTRL, BIT(14) | BIT(11), BIT(11));
	dip_update(dip, DIPW_FEATURES, BIT(4), BIT(4));
	dip_update(dip, DIP_FORMAT_EXT, GENMASK(15, 12) | BIT(10) | BIT(9), prime ? BIT(13) : 0);
	dip_update(dip, DIPW_MODE, BIT(14) | BIT(12) | BIT(10) | BIT(7) | BIT(6),
		   BIT(10) | (tiled ? BIT(6) : 0));
	dip_update(dip, DIPW_FORMAT, BIT(11) | BIT(6) | GENMASK(5, 4), BIT(11) | BIT(6));
	dip_update(dip, DIPW_ARB, BIT(14) | GENMASK(4, 0), 7);
	dip_update(dip, DIP_RESET, BIT(6) | GENMASK(13, 12), BIT(6) | BIT(13));
	dip_write32(dip, DIPW_Y_BASE, dst / DIP_BURST);
	dip_write32(dip, DIPW_UV_BASE, w_uv / DIP_BURST);
	dip_write32(dip, DIPW_END, w_end);
	dip_write32(dip, DIPW_UV_END,
		    prime ? (((w_uv + DIP_DI_PRIME_LEN) / DIP_BURST) | DIP_ADDR_BOUND_ENABLE) :
			    w_end);
	dip_write32(dip, DIPW_Y_SPAN, y_bytes);
	dip_write32(dip, DIPW_UV_SPAN, y_bytes);
	dip_write(dip, DIPW_PITCH, w);
	dip_write(dip, DIPW_HEIGHT, wh);
	dip_write(dip, DIPW_LINE_PIXELS, w);
	dip_update(dip, DIPW_ALPHA, GENMASK(7, 0), 0xff);
	dip_update(dip, DIPW_BURST, BIT(13) | GENMASK(6, 0), BIT(13) | (prime ? 4 : 32));
	dip_update(dip, DIPW_CSC, BIT(14) | BIT(11) | GENMASK(6, 0), prime ? 6 : 16);
}

static void dip_di_program_ring(const struct dip_di_state *di, enum dip_di_mode mode,
				bool prime, u16 frame_h)
{
	u16 w = prime ? DIP_DI_PRIME_PITCH : DIP_DI_WIDTH;
	u16 h = prime ? DIP_DI_PRIME_H : (mode == DIP_DI_FIELDS ? frame_h / 2 : frame_h);
	/* Each DI span unit covers 4 bytes (24-bit pixel + motion metadata). */
	u16 pitch = prime ? DIP_DI_PRIME_PITCH : ALIGN(3 * w / 4, DIP_BURST);
	u32 span = (u32)pitch * h;
	u32 base = di->dma / DIP_BURST;
	u32 end = base + DIP_DI_RING_LEN / DIP_BURST;
	bool fields = mode == DIP_DI_FIELDS;

	dip_di_xc_update(di, XC_DI_MIU, BIT(15), 0);
	dip_di_xc_write32(di, XC_DI_W_Y, base);
	dip_di_xc_write32(di, XC_DI_W_UV, base);
	dip_di_xc_write32(di, XC_DI_R_Y, base);
	dip_di_xc_write32(di, XC_DI_R_UV, base);
	dip_di_xc_write32(di, XC_DI_W_END, end | BIT(31));
	dip_di_xc_write32(di, XC_DI_AUX_END, end);
	dip_di_xc_write32(di, XC_DI_SPAN0, span);
	dip_di_xc_write32(di, XC_DI_SPAN1, span);
	dip_di_xc_write32(di, XC_DI_SPAN2, span);
	dip_di_xc_write32(di, XC_DI_SPAN3, span);
	dip_di_xc_update(di, XC_DI_W_WIDTH, U16_MAX, w);
	dip_di_xc_update(di, XC_DI_R_WIDTH, U16_MAX, w);
	dip_di_xc_update(di, XC_DI_W_HEIGHT, U16_MAX, h);
	dip_di_xc_update(di, XC_DI_R_HEIGHT, U16_MAX, h);
	dip_di_xc_update(di, XC_DI_W_PITCH, U16_MAX, pitch);
	dip_di_xc_update(di, XC_DI_R_PITCH, U16_MAX, (fields ? 0x6000 : 0x2000) | pitch);
	dip_di_xc_update(di, XC_DI_FIFO, GENMASK(6, 0), prime ? 3 : 59);
	dip_di_xc_update(di, XC_DI_MODE, 0x0037, fields ? 0x23 : 0x21);
	dip_di_xc_update(di, XC_DI_CONTROL, BIT(2), fields ? BIT(2) : 0);
}

static void dip_di_route(struct dip_dev *dip)
{
	dip_update(dip, DIP_CAPTURE_FIELD, DIP_DI_CAP_ROUTE, BIT(7) | BIT(12));
	dip_update(dip, DIP_DI_SLOT, GENMASK(15, 12), 0);
	dip_update(dip, DIP_DI_ROUTE, BIT(0), BIT(0));
}

static int dip_di_pulse(struct dip_dev *dip, bool prime)
{
	u16 w_stat = 0, r_stat = 0, di_stat = 0;
	int ret;

	dip_di_ack_all(dip);
	dip_update(dip, DIP_IRQ_MASK, DIP_IRQ_BITS, DIP_IRQ_BITS & ~DIP_FRAME_DONE);
	dma_wmb();
	mstar_flush_miu_pipe();
	dip_update(dip, DIPR_FORMAT, DIPR_START, DIPR_START);
	dip_update(dip, DIPW_ENABLE, DIPW_STOP, 0);
	dip_update(dip, DIPR_TRIGGER, DIPR_FIRE, DIPR_FIRE);
	ret = read_poll_timeout(dip_read, w_stat,
				(r_stat = dip_read(dip, DIPR_IRQ_STATUS),
				 di_stat = readw(dip_di_xc_reg(&dip->di, XC_DI_STATUS)),
				 prime ? (r_stat && di_stat) :
					 (w_stat & r_stat & DIP_FRAME_DONE)) ||
				READ_ONCE(dip->removing),
				DIP_POLL_US, DIP_TIMEOUT_MS * USEC_PER_MSEC,
				false, dip, DIP_IRQ_STATUS);
	dip_disarm(dip);
	dip_update(dip, DIP_IRQ_MASK, DIP_IRQ_BITS, DIP_IRQ_BITS);
	dip_di_ack_all(dip);
	mstar_flush_miu_pipe();
	dma_rmb();
	if (READ_ONCE(dip->removing))
		return -ECANCELED;
	if (ret) {
		dev_err_ratelimited(dip->dev,
				    "DI %s timed out: W=%04x R=%04x DI=%04x\n",
				    prime ? "prime" : "frame", w_stat, r_stat, di_stat);
		return -ETIMEDOUT;
	}
	return 0;
}

static int dip_di_prime(struct dip_dev *dip, enum dip_di_mode mode)
{
	struct dip_di_state *di = &dip->di;
	unsigned int i;
	int ret;

	dip_di_program_io(dip, true, mode, DIP_DI_PRIME_H, false, false, 0, 0);
	dip_di_film(di, false);
	dip_di_xc_update(di, XC_DI_FEATURES, U16_MAX, 0x00ff);
	dip_di_xc_update(di, XC_DI_FILTER, U16_MAX, 0x000f);
	dip_di_xc_update(di, XC_DI_QUALIFIER, U16_MAX, 0x4f98);
	dip_di_xc_update(di, XC_DI_CONTROL, U16_MAX, 0x15af);
	dip_di_xc_update(di, XC_DI_PHASE, BIT(14) | 0x03cf, BIT(6) | BIT(0));
	dip_di_xc_update(di, XC_DI_R_PHASE, 0x0fc0,
			 BIT(8) | BIT(6) | (mode == DIP_DI_MODE8 ? BIT(9) : 0));
	dip_di_xc_update(di, XC_DI_LIMIT, 0x003f, 0x0010);
	dip_di_xc_update(di, XC_DI_REQ, U16_MAX, 0x4000);
	dip_di_program_ring(di, mode, true, DIP_DI_PRIME_H);
	dip_di_route(dip);

	for (i = 0; i < DIP_DI_PRIME_PASSES; i++) {
		ret = dip_di_pulse(dip, true);
		if (ret)
			return ret;
	}
	dip_di_xc_update(di, XC_DI_REQ, U16_MAX, 0x400a);
	return 0;
}

static void dip_di_teardown_locked(struct dip_dev *dip)
{
	struct dip_di_state *di = &dip->di;

	if (!di->owner)
		return;

	dip_disarm(dip);
	dip_update(dip, DIP_IRQ_MASK, DIP_IRQ_BITS, DIP_IRQ_BITS);
	mstar_flush_miu_pipe();
	usleep_range(2000, 3000);
	dip_reset(dip);
	dip_update(dip, DIP_DI_ROUTE, BIT(0), 0);
	dip_update(dip, DIP_CAPTURE_FIELD, DIP_DI_CAP_ROUTE, 0);
	dip_update(dip, DIPR_BURST, BIT(15), 0);
	dip_update(dip, DIPW_MODE, BIT(7), 0);
	dip_di_film(di, false);
	dip_di_nr_load(di, false);
	dip_di_xc_update(di, XC_DI_SD_CTRL, BIT(3) | BIT(0), 0);
	dip_di_xc_update(di, XC_DI_SD_ENHANCE, BIT(0), 0);
	dip_di_ack_all(dip);
	dip_di_snapshot(dip, true);
	dip_stop_clocks(dip, &di->saved_clocks);
	dma_rmb();
	if (di->cpu) {
		dma_free_coherent(dip->dev, DIP_DI_POOL_LEN, di->cpu, di->dma);
		di->cpu = NULL;
		di->dma = 0;
	}
	di->owner = NULL;
	di->mode = DIP_DI_OFF;
	di->phase = 0;
	di->warm = 0;
	di->filter_saved = false;
	di->dnr_seeded = false;
	di->dnr_phase = false;
}

static void dip_di_teardown(struct dip_dev *dip, const void *owner)
{
	mutex_lock(&dip->hw_lock);
	if (!owner || dip->di.owner == owner)
		dip_di_teardown_locked(dip);
	mutex_unlock(&dip->hw_lock);
}

static int dip_di_start_locked(struct dip_dev *dip, struct dip_ctx *ctx, enum dip_di_mode mode)
{
	struct dip_di_state *di = &dip->di;
	int ret;

	if (readb(di->fclk) & BIT(0))
		return -ENODEV;

	di->cpu = dma_alloc_coherent(dip->dev, DIP_DI_POOL_LEN, &di->dma, GFP_KERNEL);
	if (!di->cpu)
		return -ENOMEM;
	if (!dip_dma_span(dip, di->dma, DIP_DI_POOL_LEN)) {
		dma_free_coherent(dip->dev, DIP_DI_POOL_LEN, di->cpu, di->dma);
		di->cpu = NULL;
		di->dma = 0;
		return -ERANGE;
	}
	memset(di->cpu, 0, DIP_DI_POOL_LEN);

	dip_start_clocks(dip, &di->saved_clocks);
	if (dip_read(dip, DIP_PATH_STATUS) & GENMASK(15, 14)) {
		dip_stop_clocks(dip, &di->saved_clocks);
		dma_free_coherent(dip->dev, DIP_DI_POOL_LEN, di->cpu, di->dma);
		di->cpu = NULL;
		di->dma = 0;
		return -EBUSY;
	}
	dip_disarm(dip);
	dip_reset(dip);
	dip_di_snapshot(dip, false);
	di->owner = ctx;
	di->mode = mode;

	ret = dip_di_prime(dip, DIP_DI_FIELDS);
	if (ret)
		goto err;
	if (mode == DIP_DI_MODE8) {
		ret = dip_di_prime(dip, DIP_DI_MODE8);
		if (ret)
			goto err;
		dip_di_nr_load(di, true);
	}
	if (!(readw(dip_di_xc_reg(di, XC_DI_QUALIFIER)) & BIT(14))) {
		ret = -EIO;
		goto err;
	}
	return 0;

err:
	dip_di_teardown_locked(dip);
	return ret;
}

static void dip_di_stage_fields(struct dip_di_state *di, bool bottom)
{
	static const u8 phase[2][4][5] = {
		{ { 0, 2, 3, 3, 1 }, { 1, 0, 3, 2, 0 }, { 2, 0, 1, 1, 3 }, { 3, 2, 1, 0, 2 } },
		{ { 0, 3, 2, 1, 3 }, { 1, 3, 0, 0, 2 }, { 2, 1, 0, 3, 1 }, { 3, 1, 2, 2, 0 } },
	};
	const u8 *p = phase[bottom][di->phase];

	dip_di_film(di, true);
	dip_di_xc_update(di, XC_DI_PHASE, BIT(14) | BIT(6) | 0x038e,
			 BIT(14) | (p[2] << 7) | (p[0] << 1));
	dip_di_xc_update(di, XC_DI_R_PHASE, 0x0e80, (p[1] << 9) | (bottom ? BIT(7) : 0));
	dip_di_xc_update(di, XC_DI_HISTORY, 0x007e, (p[4] << 4) | (p[3] << 1));
	dip_di_xc_update(di, XC_DI_REPEAT, BIT(8), 0);
	dip_di_xc_update(di, XC_DI_FIELD_CTRL, BIT(13), BIT(13));
	dip_di_xc_update(di, XC_DI_FILM_FIRST, BIT(1), di->warm ? 0 : BIT(1));

	/*
	 * The DI read slot p[1] trails the write slot by two fields, so keep
	 * force-current Bob asserted for the first two fields (warm 0 and 1)
	 * to avoid reading unwritten history, then transition to full 3D MADi.
	 */
	if (di->warm < 3) {
		if (!di->warm) {
			di->filter_gate = readw(dip_di_xc_reg(di, XC_DI_MADI_FILTER)) & BIT(7);
			di->filter_saved = true;
		}
		dip_di_xc_update(di, XC_DI_BOB_Y, 0x008f, 0x008f);
		dip_di_xc_update(di, XC_DI_BOB_C, 0x008f, 0x008f);
		dip_di_xc_update(di, XC_DI_FIELD_CTRL, BIT(6) | BIT(5),
				 (bottom ? BIT(6) : 0) | (di->warm < 2 ? BIT(5) : 0));
		dip_di_xc_update(di, XC_DI_MADI_FILTER, BIT(7), 0);
		dip_di_xc_update(di, XC_DI_FILM_STARTUP, di->warm ? BIT(7) : 0x01f0,
				 di->warm ? 0 : 0x01c0);
		dip_di_xc_update(di, XC_DI_CONTROL, BIT(10), di->warm == 2 ? BIT(10) : 0);
	} else if (di->filter_saved) {
		dip_di_xc_update(di, XC_DI_MADI_FILTER, BIT(7), di->filter_gate);
		dip_di_xc_update(di, XC_DI_BOB_Y, BIT(7), 0);
		dip_di_xc_update(di, XC_DI_BOB_C, BIT(7), 0);
		dip_di_xc_update(di, XC_DI_CONTROL, BIT(10), BIT(10));
		dip_di_xc_update(di, XC_DI_FILM_STARTUP, 0x01f0, 0);
		dip_di_xc_update(di, XC_DI_WEAVE_STARTUP, 0x0060, 0);
		di->filter_saved = false;
	}
}

static void dip_di_stage_mode8(struct dip_di_state *di, bool seed)
{
	bool phase = !seed && di->dnr_phase;

	dip_di_film(di, false);
	dip_di_xc_update(di, XC_DI_CONTROL, 0x0007, 0x0003);
	dip_di_xc_update(di, XC_DI_PHASE, BIT(14) | 0x03cf, 0x41 | (phase << 1));
	dip_di_xc_update(di, XC_DI_R_PHASE, 0x0f80, 0x100 | ((!phase) << 9));
	dip_di_xc_update(di, XC_DI_FILTER, 0x001f, 0x000f);
	dip_di_xc_update(di, XC_DI_REQ, 0x7f3f, 0x400a);
	dip_di_xc_update(di, XC_DI_QUALIFIER, 0x1f3f, 0x0f18);
	dip_di_xc_update(di, XC_DI_FIFO, 0x7f00, 0x4000);
	dip_di_xc_update(di, XC_DI_HISTORY, 0x007e, 0);
	dip_di_xc_update(di, XC_DI_CONTROL, BIT(10), seed ? 0 : BIT(10));
	if (seed) {
		di->filter_gate = readw(dip_di_xc_reg(di, XC_DI_MADI_FILTER)) & BIT(7);
		di->filter_saved = true;
	} else if (di->filter_saved) {
		dip_di_xc_update(di, XC_DI_MADI_FILTER, BIT(7), di->filter_gate);
		di->filter_saved = false;
	}
}

static int dip_di_run_locked(struct dip_ctx *ctx, dma_addr_t src_dma, dma_addr_t dst_dma,
			     enum v4l2_field field)
{
	struct dip_dev *dip = ctx->dip;
	struct dip_di_state *di = &dip->di;
	enum dip_di_mode mode = ctx->out.field == V4L2_FIELD_ALTERNATE ?
				DIP_DI_FIELDS : DIP_DI_MODE8;
	bool bottom = field == V4L2_FIELD_BOTTOM;
	int ret;

	if (di->owner && (di->owner != ctx || di->mode != mode ||
			  (mode == DIP_DI_FIELDS && di->warm && di->last_bottom == bottom)))
		dip_di_teardown_locked(dip);

	if (!di->owner) {
		ret = dip_di_start_locked(dip, ctx, mode);
		if (ret)
			return ret;
	}

	dip_di_program_io(dip, false, mode, ctx->cap.height, bottom,
			  ctx->out.pixelformat == V4L2_PIX_FMT_NV12_16L32, src_dma, dst_dma);
	dip_di_program_ring(di, mode, false, ctx->cap.height);
	dip_di_xc_update(di, XC_DI_FEATURES, BIT(10), 0);
	dip_di_xc_update(di, XC_DI_CONTROL, BIT(12), BIT(12));
	dip_di_xc_update(di, XC_DI_FIELD_CTRL, BIT(3), 0);
	dip_di_xc_update(di, XC_DI_FILM_PATH, BIT(8), 0);
	dip_di_xc_update(di, XC_DI_QUALIFIER, BIT(14) | GENMASK(7, 6), BIT(14) | BIT(7));
	if (mode == DIP_DI_FIELDS)
		dip_di_stage_fields(di, bottom);
	else
		dip_di_stage_mode8(di, !di->dnr_seeded);
	dip_di_route(dip);
	dip_hvsp(dip, DIP_DI_WIDTH, ctx->cap.height, &ctx->cap);
	dip_write32(dip, DIP_HSD_RATIO, BIT(20));
	dip_update(dip, DIP_HVSP_CTRL, BIT(0), BIT(0));
	dip_update(dip, DIP_VSD_MODE, BIT(12), BIT(12));

	ret = dip_di_pulse(dip, false);
	if (ret) {
		dip_di_teardown_locked(dip);
		return ret;
	}

	if (mode == DIP_DI_FIELDS) {
		di->phase = (di->phase + 1) & 3;
		if (di->warm < 3)
			di->warm++;
		di->last_bottom = bottom;
	} else {
		di->dnr_phase = !di->dnr_seeded || !di->dnr_phase;
		di->dnr_seeded = true;
	}
	return 0;
}

static void dip_worker(struct work_struct *work)
{
	struct dip_dev *dip = container_of(work, struct dip_dev, work);
	struct dip_ctx *ctx = v4l2_m2m_get_curr_priv(dip->m2m);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	dma_addr_t src_dma = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	dma_addr_t dst_dma = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;
	bool use_di = ctx->out.field == V4L2_FIELD_ALTERNATE || ctx->dnr;
	int ret;

	if (READ_ONCE(ctx->aborting) || READ_ONCE(dip->removing) ||
	    (src_dma < dst_dma + ctx->cap.sizeimage && dst_dma < src_dma + ctx->out.sizeimage))
		goto done;

	mutex_lock(&dip->hw_lock);
	if (use_di) {
		ret = dip_di_run_locked(ctx, src_dma, dst_dma, src->field);
	} else {
		unsigned int mirror = dip_mirror(ctx);

		if (dip->di.owner)
			dip_di_teardown_locked(dip);
		if (mirror == DIP_MIRROR_180) {
			const struct v4l2_rect full = {
				.width = ctx->cap.width, .height = ctx->cap.height,
			};

			/* Combined DIPW mirror shifts writes by one burst. */
			ret = dip_run(ctx, &ctx->out, &ctx->crop, src_dma, ctx->mirror_dma,
				      DIP_MIRROR_V);
			if (!ret)
				ret = dip_run(ctx, &ctx->cap, &full, ctx->mirror_dma, dst_dma,
					      DIP_MIRROR_H);
		} else {
			ret = dip_run(ctx, &ctx->out, &ctx->crop, src_dma, dst_dma, mirror);
		}
	}
	mutex_unlock(&dip->hw_lock);

	if (!ret) {
		src->sequence = dst->sequence = ctx->sequence++;
		v4l2_m2m_buf_copy_metadata(src, dst, false);
		dst->field = V4L2_FIELD_NONE;
		vb2_set_plane_payload(&dst->vb2_buf, 0, dip_payload(&ctx->cap));
		state = VB2_BUF_STATE_DONE;
	}
done:
	v4l2_m2m_buf_done_and_job_finish(dip->m2m, m2m, state);
}

static void dip_device_run(void *priv)
{
	struct dip_ctx *ctx = priv;

	schedule_work(&ctx->dip->work);
}

static void dip_job_abort(void *priv)
{
	struct dip_ctx *ctx = priv;

	WRITE_ONCE(ctx->aborting, true);
}

static const struct v4l2_m2m_ops dip_m2m_ops = {
	.device_run = dip_device_run,
	.job_abort = dip_job_abort,
};

static struct v4l2_pix_format *dip_queue_format(struct dip_ctx *ctx, unsigned int type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ? &ctx->out : &ctx->cap;
}

static int dip_queue_setup(struct vb2_queue *q, unsigned int *count, unsigned int *planes,
			   unsigned int sizes[], struct device *alloc_devs[])
{
	struct dip_ctx *ctx = vb2_get_drv_priv(q);
	u32 size = dip_queue_format(ctx, q->type)->sizeimage;

	if (*planes)
		return *planes == 1 && sizes[0] >= size ? 0 : -EINVAL;
	*planes = 1;
	sizes[0] = size;
	return 0;
}

static int dip_buf_prepare(struct vb2_buffer *buf)
{
	struct dip_ctx *ctx = vb2_get_drv_priv(buf->vb2_queue);
	u32 size = dip_queue_format(ctx, buf->type)->sizeimage;
	dma_addr_t dma = vb2_dma_contig_plane_dma_addr(buf, 0);

	if (vb2_plane_size(buf, 0) < size || !dip_dma_span(ctx->dip, dma, size))
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(buf->type)) {
		struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(buf);

		if (ctx->out.field == V4L2_FIELD_ALTERNATE) {
			if (vbuf->field != V4L2_FIELD_TOP && vbuf->field != V4L2_FIELD_BOTTOM)
				vbuf->field = V4L2_FIELD_TOP;
		} else {
			vbuf->field = V4L2_FIELD_NONE;
		}
		return vb2_get_plane_payload(buf, 0) < size ? -EINVAL : 0;
	}
	vb2_set_plane_payload(buf, 0, 0);
	return 0;
}

static void dip_buf_queue(struct vb2_buffer *buf)
{
	struct dip_ctx *ctx = vb2_get_drv_priv(buf->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(buf));
}

static int dip_prepare_streaming(struct vb2_queue *q)
{
	struct dip_ctx *ctx = vb2_get_drv_priv(q);
	struct dip_dev *dip = ctx->dip;
	size_t size = ctx->cap.sizeimage;

	if (V4L2_TYPE_IS_OUTPUT(q->type) || dip_mirror(ctx) != DIP_MIRROR_180)
		return 0;

	ctx->mirror_buf = dma_alloc_coherent(dip->dev, size, &ctx->mirror_dma, GFP_KERNEL);
	if (!ctx->mirror_buf)
		return -ENOMEM;
	if (!dip_dma_span(dip, ctx->mirror_dma, size)) {
		dma_free_coherent(dip->dev, size, ctx->mirror_buf, ctx->mirror_dma);
		ctx->mirror_buf = NULL;
		return -ERANGE;
	}
	return 0;
}

static void dip_unprepare_streaming(struct vb2_queue *q)
{
	struct dip_ctx *ctx = vb2_get_drv_priv(q);

	if (!V4L2_TYPE_IS_OUTPUT(q->type) && ctx->mirror_buf) {
		dma_free_coherent(ctx->dip->dev, ctx->cap.sizeimage, ctx->mirror_buf,
				  ctx->mirror_dma);
		ctx->mirror_buf = NULL;
	}
}

static int dip_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct dip_ctx *ctx = vb2_get_drv_priv(q);

	if (!V4L2_TYPE_IS_OUTPUT(q->type))
		ctx->sequence = 0;
	WRITE_ONCE(ctx->aborting, false);
	return 0;
}

static void dip_stop_streaming(struct vb2_queue *q)
{
	struct dip_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *buf;

	dip_di_teardown(ctx->dip, ctx);
	while ((buf = V4L2_TYPE_IS_OUTPUT(q->type) ?
		v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
		v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
		v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops dip_qops = {
	.queue_setup = dip_queue_setup,
	.buf_prepare = dip_buf_prepare,
	.buf_queue = dip_buf_queue,
	.prepare_streaming = dip_prepare_streaming,
	.unprepare_streaming = dip_unprepare_streaming,
	.start_streaming = dip_start_streaming,
	.stop_streaming = dip_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static int dip_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct dip_ctx *ctx = priv;
	struct vb2_queue *queues[] = { src, dst };
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(queues); i++) {
		struct vb2_queue *q = queues[i];

		q->type = i ? V4L2_BUF_TYPE_VIDEO_CAPTURE : V4L2_BUF_TYPE_VIDEO_OUTPUT;
		q->io_modes = VB2_MMAP | VB2_DMABUF;
		q->drv_priv = ctx;
		q->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
		q->ops = &dip_qops;
		q->mem_ops = &vb2_dma_contig_memops;
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->lock = &ctx->dip->lock;
		q->dev = ctx->dip->dev;
		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}

	return 0;
}

static int dip_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, DIP_NAME, sizeof(cap->driver));
	strscpy(cap->card, "MSO9385 XC DIP", sizeof(cap->card));
	return 0;
}

static int dip_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	unsigned int i, index = 0;

	for (i = 0; i < ARRAY_SIZE(dip_formats); i++) {
		if (V4L2_TYPE_IS_OUTPUT(f->type) && dip_formats[i].capture_only)
			continue;
		if (index++ == f->index) {
			f->pixelformat = dip_formats[i].fourcc;
			return 0;
		}
	}
	return -EINVAL;
}

static int dip_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	f->fmt.pix = *dip_queue_format(dip_file_ctx(file), f->type);
	return 0;
}

static int dip_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	bool capture = !V4L2_TYPE_IS_OUTPUT(f->type);

	dip_try_format(&f->fmt.pix, capture);
	if (capture)
		dip_capture_colorimetry(&f->fmt.pix, &dip_file_ctx(file)->out);
	return 0;
}

static int dip_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct dip_ctx *ctx = dip_file_ctx(file);

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)))
		return -EBUSY;
	dip_try_fmt(file, fh, f);
	*dip_queue_format(ctx, f->type) = f->fmt.pix;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ctx->crop = (struct v4l2_rect){ .width = ctx->out.width, .height = ctx->out.height };
		dip_capture_colorimetry(&ctx->cap, &ctx->out);
	}
	return 0;
}

static bool dip_streaming(struct dip_ctx *ctx)
{
	return vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	       vb2_is_streaming(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx));
}

static bool dip_full_crop(const struct dip_ctx *ctx)
{
	return ctx->crop.width == ctx->out.width && ctx->crop.height == ctx->out.height;
}

static int dip_g_selection(struct file *file, void *fh, struct v4l2_selection *s)
{
	struct dip_ctx *ctx = dip_file_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
		s->r = ctx->crop;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r = (struct v4l2_rect){ .width = ctx->out.width, .height = ctx->out.height };
		return 0;
	default:
		return -EINVAL;
	}
}

static int dip_s_selection(struct file *file, void *fh, struct v4l2_selection *s)
{
	struct dip_ctx *ctx = dip_file_ctx(file);
	const struct v4l2_pix_format *src = &ctx->out;
	struct v4l2_rect *r = &s->r;
	const struct dip_format *fmt = dip_find_format(src->pixelformat);
	unsigned int h_align = fmt->rgb ? 1 : 2;
	unsigned int v_align = fmt->cpp == 1 ? 2 : 1;

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT || s->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;
	if (dip_streaming(ctx))
		return -EBUSY;
	if (r->left < 0 || r->top < 0 || r->left >= src->width || r->top >= src->height ||
	    r->width < h_align || r->height < v_align || r->width > src->width - r->left ||
	    r->height > src->height - r->top || !IS_ALIGNED(r->left, h_align) ||
	    !IS_ALIGNED(r->width, h_align) || !IS_ALIGNED(r->top, v_align) ||
	    !IS_ALIGNED(r->height, v_align))
		return -ERANGE;
	ctx->crop = *r;
	return 0;
}

static int dip_streamon(struct file *file, void *fh, enum v4l2_buf_type type)
{
	struct dip_ctx *ctx = dip_file_ctx(file);
	const struct v4l2_pix_format *src = &ctx->out, *dst = &ctx->cap;
	const struct dip_format *sf = dip_find_format(src->pixelformat);
	const struct dip_format *df = dip_find_format(dst->pixelformat);
	const struct v4l2_rect *crop = &ctx->crop;
	bool fields = src->field == V4L2_FIELD_ALTERNATE;
	unsigned int mirror = dip_mirror(ctx);

	if (fields || ctx->dnr) {
		if ((src->pixelformat != V4L2_PIX_FMT_YUYV &&
		     src->pixelformat != V4L2_PIX_FMT_NV12_16L32) ||
		    dst->pixelformat != V4L2_PIX_FMT_YUYV ||
		    src->width != DIP_DI_WIDTH || dst->width != DIP_DI_WIDTH ||
		    dst->height != src->height * (fields ? 2 : 1) ||
		    dst->height > DIP_DI_MAX_HEIGHT || (fields && ctx->dnr) ||
		    !dip_full_crop(ctx) || mirror)
			return -EINVAL;
		return v4l2_m2m_ioctl_streamon(file, fh, type);
	}

	/* Linear 420 needs matching reader/writer tile address generators. */
	if (src->pixelformat == V4L2_PIX_FMT_NV12 ||
	    dst->pixelformat == V4L2_PIX_FMT_NV12 || dst->pixelformat == V4L2_PIX_FMT_NV21) {
		if (src->pixelformat != V4L2_PIX_FMT_NV12 ||
		    (dst->pixelformat != V4L2_PIX_FMT_NV12 && dst->pixelformat != V4L2_PIX_FMT_NV21) ||
		    crop->width != dst->width || crop->height != dst->height ||
		    !dip_full_crop(ctx) || mirror)
			return -EINVAL;
	}
	/* The second pass of a 180-degree mirror must be DIPR-readable. */
	if (mirror == DIP_MIRROR_180 && df->capture_only)
		return -EINVAL;
	if (dst->pixelformat == V4L2_PIX_FMT_NV12_16L32 && mirror)
		return -EINVAL;
	if (crop->width > 2 * dst->width || dst->width > 2 * crop->width ||
	    crop->height > 2 * dst->height || dst->height > 2 * crop->height)
		return -ERANGE;
	/* Only the observed BT.601/range pairs are programmed by this path. */
	if (sf->rgb != df->rgb &&
	    (src->quantization != (sf->rgb ? V4L2_QUANTIZATION_FULL_RANGE :
					  V4L2_QUANTIZATION_LIM_RANGE) ||
	     (!sf->rgb && src->ycbcr_enc != V4L2_YCBCR_ENC_601)))
		return -EINVAL;
	return v4l2_m2m_ioctl_streamon(file, fh, type);
}

static const struct v4l2_ioctl_ops dip_ioctl_ops = {
	.vidioc_querycap = dip_querycap,
	.vidioc_enum_fmt_vid_cap = dip_enum_fmt,
	.vidioc_enum_fmt_vid_out = dip_enum_fmt,
	.vidioc_g_fmt_vid_cap = dip_g_fmt,
	.vidioc_g_fmt_vid_out = dip_g_fmt,
	.vidioc_try_fmt_vid_cap = dip_try_fmt,
	.vidioc_try_fmt_vid_out = dip_try_fmt,
	.vidioc_s_fmt_vid_cap = dip_s_fmt,
	.vidioc_s_fmt_vid_out = dip_s_fmt,
	.vidioc_g_selection = dip_g_selection,
	.vidioc_s_selection = dip_s_selection,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_streamon = dip_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

static int dip_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct dip_ctx *ctx = container_of(ctrl->handler, struct dip_ctx, ctrls);

	if (dip_streaming(ctx))
		return -EBUSY;
	switch (ctrl->id) {
	case V4L2_CID_MSO9385_DIP_DNR:
		ctx->dnr = ctrl->val;
		return 0;
	case V4L2_CID_HFLIP:
		ctx->hflip = ctrl->val;
		return 0;
	case V4L2_CID_VFLIP:
		ctx->vflip = ctrl->val;
		return 0;
	case V4L2_CID_ROTATE:
		ctx->rotate_180 = ctrl->val == 180;
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct v4l2_ctrl_ops dip_ctrl_ops = {
	.s_ctrl = dip_s_ctrl,
};

static const struct v4l2_ctrl_config dip_dnr_ctrl = {
	.ops = &dip_ctrl_ops,
	.id = V4L2_CID_MSO9385_DIP_DNR,
	.name = "Temporal Noise Reduction",
	.type = V4L2_CTRL_TYPE_BOOLEAN,
	.min = 0,
	.max = 1,
	.step = 1,
	.def = 0,
};

static int dip_open(struct file *file)
{
	struct video_device *vdev = video_devdata(file);
	struct dip_dev *dip = video_get_drvdata(vdev);
	struct dip_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->dip = dip;
	ctx->out.width = 640;
	ctx->out.height = 480;
	ctx->out.pixelformat = V4L2_PIX_FMT_YUYV;
	dip_try_format(&ctx->out, false);
	ctx->crop = (struct v4l2_rect){ .width = ctx->out.width, .height = ctx->out.height };
	ctx->cap = ctx->out;
	dip_try_format(&ctx->cap, true);
	v4l2_ctrl_handler_init(&ctx->ctrls, 4);
	v4l2_ctrl_new_custom(&ctx->ctrls, &dip_dnr_ctrl, NULL);
	v4l2_ctrl_new_std(&ctx->ctrls, &dip_ctrl_ops, V4L2_CID_HFLIP, 0, 1, 1, 0);
	v4l2_ctrl_new_std(&ctx->ctrls, &dip_ctrl_ops, V4L2_CID_VFLIP, 0, 1, 1, 0);
	v4l2_ctrl_new_std(&ctx->ctrls, &dip_ctrl_ops, V4L2_CID_ROTATE, 0, 180, 180, 0);
	if (ctx->ctrls.error) {
		ret = ctx->ctrls.error;
		v4l2_ctrl_handler_free(&ctx->ctrls);
		kfree(ctx);
		return ret;
	}
	v4l2_fh_init(&ctx->fh, vdev);
	ctx->fh.ctrl_handler = &ctx->ctrls;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(dip->m2m, ctx, dip_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		v4l2_fh_exit(&ctx->fh);
		v4l2_ctrl_handler_free(&ctx->ctrls);
		kfree(ctx);
		return ret;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;
}

static int dip_release(struct file *file)
{
	struct dip_ctx *ctx = dip_file_ctx(file);

	mutex_lock(&ctx->dip->lock);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	dip_di_teardown(ctx->dip, ctx);
	mutex_unlock(&ctx->dip->lock);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations dip_fops = {
	.owner = THIS_MODULE,
	.open = dip_open,
	.release = dip_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static void dip_v4l2_release(struct v4l2_device *v4l2)
{
	struct dip_dev *dip = container_of(v4l2, struct dip_dev, v4l2);

	v4l2_m2m_release(dip->m2m);
	of_reserved_mem_device_release(dip->dev);
	put_device(dip->dev);
	kfree(dip);
}

static void __iomem *dip_map(struct platform_device *pdev, const char *name,
			     resource_size_t size)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	void __iomem *regs;

	if (!res || resource_size(res) < size)
		return IOMEM_ERR_PTR(-EINVAL);
	/* XC and CLKGEN0 also contain the display controller's fields. */
	regs = devm_ioremap(&pdev->dev, res->start, size);
	return regs ?: IOMEM_ERR_PTR(-ENOMEM);
}

static int dip_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dip_dev *dip;
	struct resource *regs, pool;
	int ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(31));
	if (ret)
		return ret;
	dip = kzalloc(sizeof(*dip), GFP_KERNEL);
	if (!dip)
		return -ENOMEM;
	dip->dev = dev;
	mutex_init(&dip->lock);
	mutex_init(&dip->hw_lock);
	INIT_WORK(&dip->work, dip_worker);
	dip->regs = dip_map(pdev, "dip", 0x600);
	dip->clock = dip_map(pdev, "clk", 9);
	if (IS_ERR(dip->regs) || IS_ERR(dip->clock)) {
		ret = -EINVAL;
		goto free_dip;
	}
	regs = platform_get_resource_byname(pdev, IORESOURCE_MEM, "dip");
	dip->miu_gate = devm_ioremap(dev, regs->start + DIPR_MIU_GATE_OFFSET, sizeof(u16));
	dip->sram_gate = devm_ioremap(dev, regs->start + DIPR_SRAM_GATE_OFFSET, sizeof(u16));
	dip->hvsp = devm_ioremap(dev, regs->start + DIP_HVSP_OFFSET, 0x200);
	dip->divider = devm_ioremap(dev, DIP_DIV_PHYS, sizeof(u16));
	dip->ipmux = devm_ioremap(dev, DIP_IPMUX_PHYS, sizeof(u8));
	dip->di.nr = devm_ioremap(dev, 0x1f268c00, 0x200);
	dip->di.fclk = devm_ioremap(dev, DIP_DI_FCLK_PHYS, sizeof(u8));
	if (!dip->miu_gate || !dip->sram_gate || !dip->hvsp || !dip->divider ||
	    !dip->ipmux || !dip->di.nr || !dip->di.fclk) {
		ret = -ENOMEM;
		goto free_dip;
	}
	for (ret = 0; ret < DIP_DI_BANK_COUNT; ret++) {
		if (ret == DIP_DI_BANK_B6) {
			dip->di.bank[ret] = dip->hvsp;
			continue;
		}
		dip->di.bank[ret] = devm_ioremap(dev, dip_di_bank_phys[ret], 0x200);
		if (!dip->di.bank[ret]) {
			ret = -ENOMEM;
			goto free_dip;
		}
	}
	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &pool);
	if (ret)
		goto free_dip;
	dip->pool_base = phys_to_dma(dev, pool.start);
	dip->pool_size = resource_size(&pool);
	if (!IS_ALIGNED(dip->pool_base, DIP_BURST) || dip->pool_base >= SZ_2G ||
	    dip->pool_size > SZ_2G - dip->pool_base) {
		ret = -ERANGE;
		goto free_dip;
	}
	ret = of_reserved_mem_device_init(dev);
	if (ret)
		goto free_dip;
	dip->m2m = v4l2_m2m_init(&dip_m2m_ops);
	if (IS_ERR(dip->m2m)) {
		ret = PTR_ERR(dip->m2m);
		goto release_pool;
	}
	dip->v4l2.release = dip_v4l2_release;
	ret = v4l2_device_register(dev, &dip->v4l2);
	if (ret)
		goto release_m2m;
	get_device(dev);
	dip->vdev.fops = &dip_fops;
	dip->vdev.ioctl_ops = &dip_ioctl_ops;
	dip->vdev.v4l2_dev = &dip->v4l2;
	dip->vdev.release = video_device_release_empty;
	dip->vdev.lock = &dip->lock;
	dip->vdev.vfl_dir = VFL_DIR_M2M;
	dip->vdev.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING |
				V4L2_CAP_EXT_PIX_FORMAT;
	strscpy(dip->vdev.name, DIP_NAME, sizeof(dip->vdev.name));
	video_set_drvdata(&dip->vdev, dip);
	ret = video_register_device(&dip->vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		v4l2_device_unregister(&dip->v4l2);
		v4l2_device_put(&dip->v4l2);
		return ret;
	}
	platform_set_drvdata(pdev, dip);
	return 0;

release_m2m:
	v4l2_m2m_release(dip->m2m);
release_pool:
	of_reserved_mem_device_release(dev);
free_dip:
	kfree(dip);
	return dev_err_probe(dev, ret, "cannot initialize XC DIP\n");
}

static void dip_remove(struct platform_device *pdev)
{
	struct dip_dev *dip = platform_get_drvdata(pdev);

	WRITE_ONCE(dip->removing, true);
	video_unregister_device(&dip->vdev);
	v4l2_m2m_suspend(dip->m2m);
	flush_work(&dip->work);
	dip_di_teardown(dip, NULL);
	v4l2_device_unregister(&dip->v4l2);
	v4l2_device_put(&dip->v4l2);
}

static int dip_suspend(struct device *dev)
{
	struct dip_dev *dip = dev_get_drvdata(dev);

	v4l2_m2m_suspend(dip->m2m);
	flush_work(&dip->work);
	dip_di_teardown(dip, NULL);
	return 0;
}

static int dip_resume(struct device *dev)
{
	struct dip_dev *dip = dev_get_drvdata(dev);

	v4l2_m2m_resume(dip->m2m);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(dip_pm_ops, dip_suspend, dip_resume);

static const struct of_device_id dip_of_match[] = {
	{ .compatible = "mstar,mso9385-dip" },
	{ }
};
MODULE_DEVICE_TABLE(of, dip_of_match);

static struct platform_driver dip_driver = {
	.probe = dip_probe,
	.remove = dip_remove,
	.driver = {
		.name = DIP_NAME,
		.of_match_table = dip_of_match,
		.pm = pm_sleep_ptr(&dip_pm_ops),
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(dip_driver);

MODULE_DESCRIPTION("MStar MSO9385 XC DIP hardware postprocessor");
MODULE_LICENSE("GPL");
