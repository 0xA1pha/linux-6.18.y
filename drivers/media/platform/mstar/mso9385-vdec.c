// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 (C2P) VPU-R2 + HVD/EVD Stateful V4L2 Video Decoder Driver
 *
 * Supports hardware-accelerated decoding via the VPU-R2 coprocessor firmware
 * (mstar/fwVPU.bin) driving the HVD (H.264) and EVD (HEVC, VP9) engines.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <linux/workqueue.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-vmalloc.h>

#include <soc/mstar/miu.h>

#define VDEC_NAME		"mso9385-vdec"
#define VDEC_FW_NAME		"mstar/fwVPU.bin"

#define MIU0_CPU_OFFSET		0x20000000ULL

/* Internal hardware pool layout (inside vdec_mem reserved region) */
#define VDEC_FW_OFF		0x000000
#define VDEC_FW_MAX_SIZE	0x100000	/* 1 MiB */
#define VDEC_SHM_OFF		0x100000
#define VDEC_SHM_SIZE		0x100000	/* 1 MiB */
#define VDEC_ES_OFF		0x200000
#define VDEC_ES_SIZE		0x600000	/* 6 MiB ES ring */
#define VDEC_FB_OFF		0x800000	/* Remaining pool -> DPB */
#define VDEC_MIN_POOL_SIZE	0x01000000	/* 16 MiB minimum */

/* VPU-R2 register offsets relative to vpu base (0x1f200600) */
#define VPU_REG_PC_L		0x028
#define VPU_REG_PC_H		0x02c
#define VPU_REG_STAT_63C	0x03c
#define VPU_REG_CTRL_640	0x040
#define VPU_REG_STAT_650	0x050
#define VPU_REG_STAT_67C	0x07c
#define VPU_REG_CTRL_680	0x080
#define VPU_REG_CTRL_6A0	0x0a0
#define VPU_REG_STAT_6A4	0x0a4
#define VPU_REG_CPU_RST		0x100
#define VPU_REG_ICACHE_BASE_L	0x104
#define VPU_REG_ICACHE_BASE_H	0x108
#define VPU_REG_DCACHE_BASE_L	0x10c
#define VPU_REG_DCACHE_BASE_H	0x110
#define VPU_REG_CTRL_720	0x120
#define VPU_REG_CTRL_724	0x124
#define VPU_REG_CTRL_728	0x128
#define VPU_REG_CTRL_734	0x134
#define VPU_REG_CTRL_738	0x138
#define VPU_REG_CTRL_73C	0x13c
#define VPU_REG_CTRL_740	0x140
#define VPU_REG_CTRL_754	0x154
#define VPU_REG_CTRL_758	0x158
#define VPU_REG_CTRL_760	0x160
#define VPU_REG_IQMEM_790	0x190
#define VPU_REG_CPU_STOP	0x1ac
#define VPU_REG_IQMEM_7B0	0x1b0
#define VPU_REG_CTRL_7C8	0x1c8

/* VPU Mailbox register offsets relative to vpu base (0x1f200600) */
#define VPU_MBOX_HI0_L		0x36c
#define VPU_MBOX_HI0_H		0x370
#define VPU_MBOX_HI1_L		0x374
#define VPU_MBOX_HI1_H		0x378
#define VPU_MBOX_HI_TRIG	0x37c
#define VPU_MBOX_RI_CLR		0x39c
#define VPU_MBOX_RI_STAT	0x3a0
#define VPU_MBOX_HI_STAT	0x3a4
#define VPU_MBOX_RI0_L		0x3ac
#define VPU_MBOX_RI0_H		0x3b0
#define VPU_MBOX_RI1_L		0x3b4
#define VPU_MBOX_RI1_H		0x3b8

/* HVD (0x1f203600) & EVD (0x1f203800) core register offsets */
#define CORE_REG_CTRL		0x004
#define CORE_REG_ES_BASE_L	0x008
#define CORE_REG_ES_BASE_H	0x00c
#define CORE_REG_ES_SIZE_L	0x010
#define CORE_REG_ES_SIZE_H	0x014
#define CORE_REG_BBU_CFG	0x020
#define CORE_REG_NAL_BASE_L	0x024
#define CORE_REG_NAL_BASE_H	0x028
#define CORE_REG_ISR_CTRL	0x040
#define CORE_REG_ISR_STAT	0x044
#define CORE_REG_HVD_BBU_W0	0x064
#define CORE_REG_NAL_SIZE	0x080
#define CORE_REG_MIU_CFG	0x0b4
#define CORE_REG_HVD_BBU_W1	0x0f0
#define CORE_REG_EVD_CFG	0x100
#define CORE_REG_VP8_BBU2_CFG	0x100
#define CORE_REG_VP8_ES_BASE_L	0x108
#define CORE_REG_VP8_ES_BASE_H	0x10c
#define CORE_REG_VP8_ES_SIZE_L	0x110
#define CORE_REG_VP8_ES_SIZE_H	0x114
#define CORE_REG_VP8_BBU_CFG	0x120
#define CORE_REG_VP8_NAL0_L	0x124
#define CORE_REG_VP8_NAL0_H	0x128
#define CORE_REG_VP8_NAL0_SIZE	0x134
#define CORE_REG_VP8_NAL1_L	0x164
#define CORE_REG_VP8_NAL1_H	0x168
#define CORE_REG_VP8_NAL1_SIZE	0x174
#define CORE_REG_HVD_BBU_W2	0x130
#define CORE_REG_HVD_BBU_W3	0x16c

/* CLKGEN offsets relative to clkgen base (0x1f201400) */
#define CLK_HVD_IDB		0x068
#define CLK_AEC			0x06c
#define CLK_EVD			0x070
#define CLK_VP8			0x074
#define CLK_VPU			0x2c0
#define CLK_HVD			0x2d0
#define CLK_EVD_PPU		0x2f4

/* CHIPTOP offset relative to chiptop base (0x1f203c00) */
#define CHIPTOP_VPU_EN		0x054

/* EVD MIU gate relative to evd_miu base (0x1f221300) */
#define EVD_MIU_GATE		0x004

/* SRAM power offsets relative to sram_pwr base (0x1f2e2400) */
#define SRAM_PWR_VPU		0x040
#define SRAM_PWR_VDEC		0x240

/* VPU Firmware Codec Selection IDs */
#define VDEC_CODEC_H264		0
#define VDEC_CODEC_AVS		1
#define VDEC_CODEC_VP8		4
#define VDEC_CODEC_HEVC		7
#define VDEC_CODEC_VP9		8
#define VDEC_CODEC_AVS2		10

/* VPU Firmware Commands */
#define VPU_CMD_DUAL_MODE	0x0003010a
#define VPU_CMD_GET_FW_VER	0x0003010c
#define VPU_CMD_TASK_CREATE	0x00040102
#define VPU_CMD_TASK_DELETE	0x00040201
#define VPU_CMD_TASK_START	0x00040300
#define VPU_CMD_CODEC_KEY	0x00040301

#define HVD_CMD_PLAY		0x00020102
#define HVD_CMD_ENABLE_DISPQ	0x00020210
#define HVD_CMD_DISP_OUTSIDE	0x00020213
#define HVD_CMD_DATA_END	0x00020308
#define HVD_CMD_VIEW_FRAME	0x00020312
#define HVD_CMD_FREE_FRAME	0x0002031b

/* ShareMem offsets */
#define SHM_DISP_INFO_OFF	0x010
#define SHM_ERR_CODE_OFF	0x03c
#define SHM_INIT_DONE_OFF	0x0d4
#define SHM_DECQ_NUM_OFF	0x0e8
#define SHM_DISPQ_NUM_OFF	0x0ea
#define SHM_DISPQ_SIZE_OFF	0x1a8
#define SHM_DISPQ_BASE_OFF	0x1ac
#define SHM_DISPQ_ENTRY_SZ	60
#define SHM_DISPQ_MAX_ENTRIES	42
#define SHM_FW_STATE_OFF	0xb8c
#define SHM_DRAMQ_DESC_OFF	0xf70
#define SHM_VBBU_OFF_FIELD	4016
#define SHM_NAL_OFF_FIELD	4024

#define VBBU_RING_ENTRIES	0xfe	/* 254 entries */

#define VDEC_MIN_WIDTH		64
#define VDEC_MIN_HEIGHT		64
#define VDEC_MAX_WIDTH		3840
#define VDEC_MAX_HEIGHT		2160
#define VDEC_DEF_WIDTH		1280
#define VDEC_DEF_HEIGHT		720
#define VDEC_MIN_CAP_BUFS	4

/*
 * Minimal 84-byte AVS2 Main-profile intra frame + sequence-end code used once
 * after an EVD core soft-reset to prime the EVD AVS2 pipeline (works around an
 * EVD cold-reset erratum where the first AVS2 picture does not commit to DRAM).
 */
static const u8 avs2_evd_primer[84] = {
	0x00, 0x00, 0x01, 0xb0, 0x20, 0x4a, 0x83, 0x56,
	0x07, 0x81, 0x22, 0x40, 0x4e, 0x24, 0x00, 0x10,
	0x00, 0x01, 0x58, 0x26, 0x45, 0x10, 0x1a, 0x41,
	0x1d, 0x02, 0x49, 0x13, 0x40, 0x94, 0x49, 0x90,
	0x25, 0x89, 0x06, 0x10, 0xd0, 0xa2, 0x09, 0x02,
	0x29, 0x12, 0x43, 0x84, 0x23, 0x08, 0x00, 0x00,
	0x01, 0xb3, 0x00, 0x00, 0xff, 0xff, 0x00, 0x11,
	0x03, 0x28, 0x0c, 0x00, 0x00, 0x01, 0x00, 0x00,
	0x5a, 0x3a, 0xc0, 0x60, 0x40, 0x28, 0xa0, 0x00,
	0x00, 0x02, 0x00, 0x00, 0x02, 0x06, 0x5e, 0x02,
	0x00, 0x00, 0x01, 0xb1,
};

struct mso9385_vdec_fmt {
	u32 fourcc;
	u8 codec_sel;
	bool is_evd;
	bool is_output;
};

static const struct mso9385_vdec_fmt vdec_out_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_H264,
		.codec_sel = VDEC_CODEC_H264,
		.is_evd = false,
		.is_output = true,
	},
	{
		.fourcc = V4L2_PIX_FMT_HEVC,
		.codec_sel = VDEC_CODEC_HEVC,
		.is_evd = true,
		.is_output = true,
	},
	{
		.fourcc = V4L2_PIX_FMT_VP9,
		.codec_sel = VDEC_CODEC_VP9,
		.is_evd = true,
		.is_output = true,
	},
	{
		.fourcc = V4L2_PIX_FMT_AVS2,
		.codec_sel = VDEC_CODEC_AVS2,
		.is_evd = true,
		.is_output = true,
	},
	{
		.fourcc = V4L2_PIX_FMT_AVS,
		.codec_sel = VDEC_CODEC_AVS,
		.is_evd = false,
		.is_output = true,
	},
	{
		.fourcc = V4L2_PIX_FMT_VP8,
		.codec_sel = VDEC_CODEC_VP8,
		.is_evd = false,
		.is_output = true,
	},
};

static const struct mso9385_vdec_fmt vdec_cap_fmts[] = {
	{
		.fourcc = V4L2_PIX_FMT_NV12,
		.is_output = false,
	},
	{
		.fourcc = V4L2_PIX_FMT_NV12_16L32,
		.is_output = false,
	},
};

struct mso9385_vdec_dev {
	struct device *dev;
	struct v4l2_device v4l2_dev;
	struct v4l2_m2m_dev *m2m_dev;
	struct video_device vfd;
	struct mutex dev_mutex;		/* V4L2 ioctl / vb2 lock */
	struct mutex hw_mutex;		/* Hardware VPU-R2 ownership */

	void __iomem *vpu_base;		/* 0x1f200600 */
	void __iomem *hvd_base;		/* 0x1f203600 */
	void __iomem *evd_base;		/* 0x1f203800 */
	void __iomem *clkgen_base;	/* 0x1f201400 */
	void __iomem *chiptop_base;	/* 0x1f203c00 */
	void __iomem *evd_miu_base;	/* 0x1f221300 */
	void __iomem *sram_pwr_base;	/* 0x1f2e2400 */

	int hvd_irq;
	int evd_irq;

	/* Internal hardware pool (vdec_mem: FW + SHM + ES + DPB) */
	phys_addr_t pool_pa;
	size_t pool_size;
	void *pool_va;
	u32 fw_miu;
	u32 es_miu;
	u32 fb_miu;
	u32 fb_size;

	/* Cached firmware copy loaded once via request_firmware() */
	void *fw_cache;
	size_t fw_size;

	struct workqueue_struct *wq;
	struct mso9385_vdec_ctx *active_ctx;
	bool evd_avs2_primed;
};

struct mso9385_vdec_ctx {
	struct v4l2_fh fh;
	struct v4l2_ctrl_handler ctrl_hdl;
	struct mso9385_vdec_dev *dev;

	const struct mso9385_vdec_fmt *out_fmt;
	const struct mso9385_vdec_fmt *cap_fmt;

	struct v4l2_pix_format_mplane out_pix;
	struct v4l2_pix_format_mplane cap_pix;
	struct v4l2_rect compose;

	bool hw_started;
	bool src_parsed;
	bool drc_pending;
	bool draining;
	bool data_end_sent;
	bool eos_sent;
	bool out_streaming;
	bool cap_streaming;

	u32 vbbu_off;
	u16 dispq_size;
	u16 dispq_rd;
	u32 es_wptr;
	u32 vbbu_end_off[VBBU_RING_ENTRIES];
	u32 out_seq;
	u32 cap_seq;
	u32 idle_polls;
	u64 last_pts_ns;

	struct delayed_work worker;
};

static inline struct mso9385_vdec_ctx *file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct mso9385_vdec_ctx, fh);
}

static inline u16 vpu_r16(struct mso9385_vdec_dev *d, u32 off)
{
	return readw(d->vpu_base + off);
}

static inline void vpu_w16(struct mso9385_vdec_dev *d, u32 off, u16 v)
{
	writew(v, d->vpu_base + off);
}

static inline u16 clk_r16(struct mso9385_vdec_dev *d, u32 off)
{
	return readw(d->clkgen_base + off);
}

static inline void clk_w16(struct mso9385_vdec_dev *d, u32 off, u16 v)
{
	writew(v, d->clkgen_base + off);
}

static inline u16 core_r16(void __iomem *base, u32 off)
{
	return readw(base + off);
}

static inline void core_w16(void __iomem *base, u32 off, u16 v)
{
	writew(v, base + off);
}

/* --------------------------------------------------------------------------
 * Hardware VPU-R2 / HVD / EVD Low-Level Control
 * -------------------------------------------------------------------------- */

static void vpu_init_clocks(struct mso9385_vdec_dev *d)
{
	u16 v;

	/* CLK_VPU @ 0x16c0: clock select 12 (480 MHz) & ungate */
	v = clk_r16(d, CLK_VPU);
	clk_w16(d, CLK_VPU, v & ~BIT(1));
	v = clk_r16(d, CLK_VPU);
	clk_w16(d, CLK_VPU, (v & ~0x7c) | (12 & 0x7c));
	clk_w16(d, CLK_VPU, clk_r16(d, CLK_VPU) & ~BIT(0));
	writew(readw(d->chiptop_base + CHIPTOP_VPU_EN) | BIT(14),
	       d->chiptop_base + CHIPTOP_VPU_EN);

	/* VPU SRAM power on: clear bits 4, 5, 6 with 1 ms each */
	writew(readw(d->sram_pwr_base + SRAM_PWR_VPU) & ~BIT(4),
	       d->sram_pwr_base + SRAM_PWR_VPU);
	usleep_range(1000, 1500);
	writew(readw(d->sram_pwr_base + SRAM_PWR_VPU) & ~BIT(5),
	       d->sram_pwr_base + SRAM_PWR_VPU);
	usleep_range(1000, 1500);
	writew(readw(d->sram_pwr_base + SRAM_PWR_VPU) & ~BIT(6),
	       d->sram_pwr_base + SRAM_PWR_VPU);
	usleep_range(1000, 1500);
}

static void vpu_gate_clocks(struct mso9385_vdec_dev *d)
{
	clk_w16(d, CLK_VPU, clk_r16(d, CLK_VPU) | BIT(0));
	clk_w16(d, CLK_HVD, clk_r16(d, CLK_HVD) | BIT(0));
	clk_w16(d, CLK_EVD, clk_r16(d, CLK_EVD) | BIT(0));
	clk_w16(d, CLK_EVD_PPU, clk_r16(d, CLK_EVD_PPU) | BIT(0));
	clk_w16(d, CLK_AEC, clk_r16(d, CLK_AEC) | BIT(0));
	clk_w16(d, CLK_VP8, clk_r16(d, CLK_VP8) | BIT(0));
}

static void vpu_sw_rst(struct mso9385_vdec_dev *d)
{
	u16 v;
	int i;

	vpu_w16(d, VPU_REG_CPU_STOP, vpu_r16(d, VPU_REG_CPU_STOP) | BIT(15));
	if (vpu_r16(d, VPU_REG_CPU_RST) & 0xf) {
		vpu_w16(d, VPU_REG_CTRL_6A0, vpu_r16(d, VPU_REG_CTRL_6A0) | 0x000c);
		vpu_w16(d, VPU_REG_CTRL_640, 0);
		for (i = 0; i < 100 && !(vpu_r16(d, VPU_REG_CPU_STOP) & BIT(15)); i++)
			usleep_range(500, 800);
		for (i = 0; i < 100 && (vpu_r16(d, VPU_REG_STAT_63C) & BIT(8)); i++)
			usleep_range(500, 800);
		for (i = 0; i < 100 && !(vpu_r16(d, VPU_REG_STAT_6A4) & BIT(11)); i++)
			usleep_range(500, 800);
		for (i = 0; i < 100 && (vpu_r16(d, VPU_REG_STAT_650) & BIT(14)); i++)
			usleep_range(500, 800);
		for (i = 0; i < 100 && !(vpu_r16(d, VPU_REG_STAT_67C) & BIT(8)); i++)
			usleep_range(500, 800);
	}

	v = vpu_r16(d, VPU_REG_CPU_RST);
	vpu_w16(d, VPU_REG_CPU_RST, v & ~BIT(2));
	udelay(50);
	vpu_w16(d, VPU_REG_CPU_RST, v & ~0x7);
	udelay(50);
}

static void vpu_cpu_setting(struct mso9385_vdec_dev *d, u32 fw_miu)
{
	vpu_w16(d, VPU_REG_CTRL_720, 0xc000);
	vpu_w16(d, VPU_REG_CTRL_680, vpu_r16(d, VPU_REG_CTRL_680) & ~BIT(5));
	vpu_w16(d, VPU_REG_CPU_RST, vpu_r16(d, VPU_REG_CPU_RST) & ~BIT(4));
	vpu_w16(d, VPU_REG_CPU_RST, vpu_r16(d, VPU_REG_CPU_RST) & ~BIT(5));
	vpu_w16(d, VPU_REG_CTRL_73C, 0xc000);
	vpu_w16(d, VPU_REG_CTRL_740, 0xffff);
	vpu_w16(d, VPU_REG_CTRL_754, 0xf900);
	vpu_w16(d, VPU_REG_CTRL_758, 0xf000);
	vpu_w16(d, VPU_REG_CTRL_734, 0x0000);
	vpu_w16(d, VPU_REG_CTRL_738, 0xf200);
	vpu_w16(d, VPU_REG_CTRL_724, 0x0000);
	vpu_w16(d, VPU_REG_CTRL_728, 0xe000);
	vpu_w16(d, VPU_REG_DCACHE_BASE_L, fw_miu & 0xffff);
	vpu_w16(d, VPU_REG_DCACHE_BASE_H, fw_miu >> 16);
	vpu_w16(d, VPU_REG_ICACHE_BASE_L, fw_miu & 0xffff);
	vpu_w16(d, VPU_REG_ICACHE_BASE_H, fw_miu >> 16);
	vpu_w16(d, VPU_REG_CTRL_7C8, vpu_r16(d, VPU_REG_CTRL_7C8) & 0x0fff);
	vpu_w16(d, VPU_REG_CTRL_760, vpu_r16(d, VPU_REG_CTRL_760) | 0x0014);
}

static void vpu_sw_rst_release(struct mso9385_vdec_dev *d)
{
	u16 v;

	vpu_w16(d, VPU_REG_CPU_STOP, vpu_r16(d, VPU_REG_CPU_STOP) & ~BIT(15));
	v = vpu_r16(d, VPU_REG_CPU_RST);
	vpu_w16(d, VPU_REG_CPU_RST, v | 0x4);
	udelay(50);
	vpu_w16(d, VPU_REG_CPU_RST, v | 0x6);
	udelay(50);
	vpu_w16(d, VPU_REG_CPU_RST, v | 0x7);
}

static bool mbox_rdy(struct mso9385_vdec_dev *d, int box)
{
	switch (box) {
	case 0:
		return !(vpu_r16(d, VPU_MBOX_HI_STAT) & BIT(0));
	case 1:
		return !(vpu_r16(d, VPU_MBOX_HI_STAT) & BIT(1));
	case 2:
		return !!(vpu_r16(d, VPU_MBOX_RI_STAT) & BIT(0));
	case 3:
		return !!(vpu_r16(d, VPU_MBOX_RI_STAT) & BIT(1));
	default:
		return false;
	}
}

static void mbox_send(struct mso9385_vdec_dev *d, int box, u32 val)
{
	if (box == 0) {
		vpu_w16(d, VPU_MBOX_HI0_L, val & 0xffff);
		vpu_w16(d, VPU_MBOX_HI0_H, val >> 16);
		vpu_w16(d, VPU_MBOX_HI_TRIG, vpu_r16(d, VPU_MBOX_HI_TRIG) | BIT(0));
	} else {
		vpu_w16(d, VPU_MBOX_HI1_L, val & 0xffff);
		vpu_w16(d, VPU_MBOX_HI1_H, val >> 16);
		vpu_w16(d, VPU_MBOX_HI_TRIG, vpu_r16(d, VPU_MBOX_HI_TRIG) | BIT(1));
	}
}

static int vdec_send_cmd_mbox(struct mso9385_vdec_dev *d, u32 cmd, u32 arg,
			      int task_id)
{
	int i;

	for (i = 0; i < 10000; i++) {
		if (mbox_rdy(d, 0) && mbox_rdy(d, 1))
			break;
		udelay(10);
	}
	if (!mbox_rdy(d, 0) || !mbox_rdy(d, 1)) {
		dev_err(d->dev, "mbox arg timeout cmd=%#x stat=%#x\n",
			cmd, vpu_r16(d, VPU_MBOX_HI_STAT));
		return -ETIMEDOUT;
	}
	mbox_send(d, 1, arg);

	for (i = 0; i < 10000; i++) {
		if (mbox_rdy(d, 0))
			break;
		udelay(10);
	}
	if (!mbox_rdy(d, 0)) {
		dev_err(d->dev, "mbox cmd timeout cmd=%#x stat=%#x\n",
			cmd, vpu_r16(d, VPU_MBOX_HI_STAT));
		return -ETIMEDOUT;
	}
	mbox_send(d, 0, cmd | ((u32)task_id << 24));
	return 0;
}

static bool vdec_is_dispq_cmd(u32 cmd)
{
	if (cmd >= 0x00020102 && cmd <= 0x00020106)
		return true;
	switch (cmd) {
	case 0x00010008:
	case 0x00020301:
	case 0x0002030e:
	case 0x00020312:
	case 0x0002031b:
	case 0x00020325:
	case 0x0002032d:
	case 0x00020333:
		return true;
	default:
		return false;
	}
}

static int vdec_send_cmd_dram(struct mso9385_vdec_dev *d, u32 cmd, u32 arg,
			      int task_id)
{
	u8 *fw_buf = d->pool_va + VDEC_FW_OFF;
	u8 *shm = d->pool_va + VDEC_SHM_OFF;
	u32 *desc = (u32 *)(shm + SHM_DRAMQ_DESC_OFF);
	bool is_disp = vdec_is_dispq_cmd(cmd);
	u32 q_off = READ_ONCE(desc[is_disp ? 0 : 8]);
	u32 q_wrap = is_disp ? 0x200 : 0x100;
	int rptr_idx = is_disp ? 4 : 5;
	int wptr_idx = is_disp ? 12 : 13;
	u32 wptr, next_wptr;
	u32 *slot;
	int i;

	if (!q_off)
		return vdec_send_cmd_mbox(d, cmd, arg, task_id);

	wptr = READ_ONCE(desc[wptr_idx]);
	next_wptr = (wptr + 8 == q_wrap) ? 0 : (wptr + 8);

	/* Wait briefly if ring is temporarily full */
	for (i = 0; i < 200; i++) {
		rmb();
		if (next_wptr != READ_ONCE(desc[rptr_idx]))
			break;
		usleep_range(500, 1000);
	}
	if (next_wptr == READ_ONCE(desc[rptr_idx])) {
		dev_warn(d->dev, "DRAM CMDQ full (disp=%d cmd=%#x)\n",
			 is_disp, cmd);
		return -EBUSY;
	}

	slot = (u32 *)(fw_buf + q_off + wptr);
	WRITE_ONCE(slot[1], arg);
	wmb();
	mstar_flush_miu_pipe();
	WRITE_ONCE(slot[0], cmd | ((u32)task_id << 24));
	wmb();
	mstar_flush_miu_pipe();
	WRITE_ONCE(desc[wptr_idx], next_wptr);
	wmb();
	mstar_flush_miu_pipe();
	return 0;
}

static void evd_soft_reset(struct mso9385_vdec_dev *d)
{
	int i;

	core_w16(d->evd_base, CORE_REG_CTRL,
		 core_r16(d->evd_base, CORE_REG_CTRL) | BIT(0));
	for (i = 0; i < 1000; i++) {
		if (core_r16(d->evd_base, CORE_REG_CTRL) & BIT(2))
			break;
		udelay(2);
	}
	d->evd_avs2_primed = false;
}

static void hvd_evd_init_hw(struct mso9385_vdec_dev *d, u8 codec_sel,
			    bool is_evd, bool reset_evd)
{
	void __iomem *base = is_evd ? d->evd_base : d->hvd_base;
	u16 v;

	/* Enable both HVD and EVD clocks (required by VPU-R2 firmware) */
	clk_w16(d, CLK_HVD, clk_r16(d, CLK_HVD) & ~(BIT(0) | BIT(1) | 0x1c));
	clk_w16(d, CLK_HVD_IDB, clk_r16(d, CLK_HVD_IDB) & ~0x7);
	clk_w16(d, CLK_VP8, clk_r16(d, CLK_VP8) & ~(BIT(0) | 0xc));
	clk_w16(d, CLK_AEC, clk_r16(d, CLK_AEC) & ~(BIT(0) | 0xc));
	clk_w16(d, CLK_EVD, clk_r16(d, CLK_EVD) & ~(BIT(0) | 0x1c));
	clk_w16(d, CLK_EVD_PPU,
		(clk_r16(d, CLK_EVD_PPU) & ~(BIT(0) | 0x1c)) | 0x0c);
	writew(readw(d->evd_miu_base + EVD_MIU_GATE) & ~BIT(8),
	       d->evd_miu_base + EVD_MIU_GATE);

	/* Power on EVD(BIT0), HVD(BIT1), IMI/FBC(BIT2,BIT3) SRAMs */
	writeb(readb(d->sram_pwr_base + SRAM_PWR_VDEC) & ~BIT(0),
	       d->sram_pwr_base + SRAM_PWR_VDEC);
	usleep_range(1000, 1500);
	writeb(readb(d->sram_pwr_base + SRAM_PWR_VDEC) & ~BIT(1),
	       d->sram_pwr_base + SRAM_PWR_VDEC);
	usleep_range(1000, 1500);
	writeb(readb(d->sram_pwr_base + SRAM_PWR_VDEC) & ~(BIT(2) | BIT(3)),
	       d->sram_pwr_base + SRAM_PWR_VDEC);
	usleep_range(1000, 1500);

	/* Reset HVD BBU write pointers */
	core_w16(d->hvd_base, CORE_REG_HVD_BBU_W0, 0);
	core_w16(d->hvd_base, CORE_REG_ISR_CTRL,
		 core_r16(d->hvd_base, CORE_REG_ISR_CTRL) | BIT(3));
	core_w16(d->hvd_base, CORE_REG_HVD_BBU_W1, 0);
	core_w16(d->hvd_base, CORE_REG_ISR_CTRL,
		 core_r16(d->hvd_base, CORE_REG_ISR_CTRL) | BIT(3));
	core_w16(d->hvd_base, CORE_REG_HVD_BBU_W2, 0);
	core_w16(d->hvd_base, CORE_REG_ISR_CTRL,
		 core_r16(d->hvd_base, CORE_REG_ISR_CTRL) | BIT(3));
	core_w16(d->hvd_base, CORE_REG_HVD_BBU_W3, 0);
	core_w16(d->hvd_base, CORE_REG_ISR_CTRL,
		 core_r16(d->hvd_base, CORE_REG_ISR_CTRL) | BIT(3));

	/* HVD core reset & control bits */
	v = core_r16(d->hvd_base, CORE_REG_CTRL);
	v |= BIT(0) | BIT(1) | BIT(6) | BIT(7) | BIT(14);
	v &= ~(BIT(5) | BIT(11) | 0x0300);
	core_w16(d->hvd_base, CORE_REG_CTRL, v);
	core_w16(d->hvd_base, CORE_REG_MIU_CFG,
		 core_r16(d->hvd_base, CORE_REG_MIU_CFG) & ~0x5);

	/* EVD core reset & control bits */
	if (reset_evd) {
		v = BIT(0) | BIT(6) | BIT(10);
		if (codec_sel == VDEC_CODEC_HEVC)
			v |= BIT(8);
		core_w16(d->evd_base, CORE_REG_CTRL, v);
		evd_soft_reset(d);
	} else {
		v = core_r16(d->evd_base, CORE_REG_CTRL);
		v &= ~(BIT(0) | BIT(8));
		v |= BIT(6) | BIT(10);
		if (codec_sel == VDEC_CODEC_HEVC)
			v |= BIT(8);
		core_w16(d->evd_base, CORE_REG_CTRL, v);
	}
	core_w16(d->evd_base, CORE_REG_MIU_CFG,
		 core_r16(d->evd_base, CORE_REG_MIU_CFG) & ~0x5);
	core_w16(d->evd_base, CORE_REG_EVD_CFG, 2);

	/* Program ES bitstream buffer base & size (8-byte units) */
	core_w16(base, CORE_REG_ES_BASE_L, (d->es_miu >> 3) & 0xffff);
	core_w16(base, CORE_REG_ES_BASE_H, (d->es_miu >> 19) & 0xffff);
	core_w16(base, CORE_REG_ES_SIZE_L, (VDEC_ES_SIZE >> 3) & 0xffff);
	core_w16(base, CORE_REG_ES_SIZE_H, (VDEC_ES_SIZE >> 19) & 0xffff);
	core_w16(base, CORE_REG_BBU_CFG,
		 core_r16(base, CORE_REG_BBU_CFG) & ~(BIT(8) | 0x0e00));
	if (codec_sel == VDEC_CODEC_VP8) {
		core_w16(d->hvd_base, CORE_REG_VP8_ES_BASE_L,
			 (d->es_miu >> 3) & 0xffff);
		core_w16(d->hvd_base, CORE_REG_VP8_ES_BASE_H,
			 (d->es_miu >> 19) & 0xffff);
		core_w16(d->hvd_base, CORE_REG_VP8_ES_SIZE_L,
			 (VDEC_ES_SIZE >> 3) & 0xffff);
		core_w16(d->hvd_base, CORE_REG_VP8_ES_SIZE_H,
			 (VDEC_ES_SIZE >> 19) & 0xffff);
		core_w16(d->hvd_base, CORE_REG_VP8_BBU_CFG,
			 (core_r16(d->hvd_base, CORE_REG_VP8_BBU_CFG) & ~0x0700) |
			 0x0800);
	}

	/* Mask interrupts initially until session is ready */
	core_w16(d->hvd_base, CORE_REG_ISR_CTRL,
		 core_r16(d->hvd_base, CORE_REG_ISR_CTRL) | BIT(6));
	core_w16(d->evd_base, CORE_REG_ISR_CTRL,
		 core_r16(d->evd_base, CORE_REG_ISR_CTRL) | BIT(6));

	/* Release both HVD and EVD core reset */
	core_w16(d->hvd_base, CORE_REG_CTRL,
		 core_r16(d->hvd_base, CORE_REG_CTRL) & ~BIT(0));
	core_w16(d->evd_base, CORE_REG_CTRL,
		 core_r16(d->evd_base, CORE_REG_CTRL) & ~BIT(0));
}

static int vdec_load_firmware_cache(struct mso9385_vdec_dev *d)
{
	const struct firmware *fw;
	int ret;

	if (d->fw_cache)
		return 0;

	ret = request_firmware(&fw, VDEC_FW_NAME, d->dev);
	if (ret) {
		dev_err(d->dev, "failed to load %s: %d\n", VDEC_FW_NAME, ret);
		return ret;
	}
	if (fw->size > VDEC_FW_MAX_SIZE) {
		dev_err(d->dev, "firmware %s too large (%zu > %u)\n",
			VDEC_FW_NAME, fw->size, VDEC_FW_MAX_SIZE);
		release_firmware(fw);
		return -EINVAL;
	}

	d->fw_cache = vmalloc(fw->size);
	if (!d->fw_cache) {
		release_firmware(fw);
		return -ENOMEM;
	}
	memcpy(d->fw_cache, fw->data, fw->size);
	d->fw_size = fw->size;
	release_firmware(fw);

	dev_info(d->dev, "loaded %s (%zu bytes)\n", VDEC_FW_NAME, d->fw_size);
	return 0;
}

static int vdec_hw_boot_task(struct mso9385_vdec_ctx *ctx, bool reset_evd)
{
	struct mso9385_vdec_dev *d = ctx->dev;
	const struct mso9385_vdec_fmt *fmt = ctx->out_fmt;
	u8 *fw_buf = d->pool_va + VDEC_FW_OFF;
	u8 *shm = d->pool_va + VDEC_SHM_OFF;
	void __iomem *core_base = fmt->is_evd ? d->evd_base : d->hvd_base;
	u32 nal_off, nal_miu, st = 0;
	int i, ret;

	/* Clear FW + ShareMem region and copy VPU-R2 firmware image */
	memset(fw_buf, 0, VDEC_FW_MAX_SIZE + VDEC_SHM_SIZE);
	memcpy(fw_buf, d->fw_cache, d->fw_size);

	/* 1. Reset VPU-R2, enable clocks, configure caches & HVD/EVD */
	vpu_sw_rst(d);
	vpu_init_clocks(d);
	vpu_cpu_setting(d, d->fw_miu);
	hvd_evd_init_hw(d, fmt->codec_sel, fmt->is_evd, reset_evd);

	/* 2. Populate VPU boot header */
	*(u8 *)(fw_buf + 202) = 1;
	*(u32 *)(fw_buf + 28) = 0;
	*(u32 *)(fw_buf + 204) = 0xffffffff;
	*(u32 *)(fw_buf + 16) = 0x1c9c3800;	/* 480 MHz */
	*(u32 *)(fw_buf + 20) = 1;
	*(u32 *)(fw_buf + 208) = 0;
	*(u32 *)(fw_buf + 212) = 0;
	*(u32 *)(fw_buf + 216) = 0;
	*(u32 *)(fw_buf + 80) = 0xffffffff;

	/* 3. Populate Task 0 HVD_ShareMem */
	*(u32 *)(shm + 0) = fmt->codec_sel;
	*(u32 *)(shm + 4) = d->fb_miu;
	*(u32 *)(shm + 8) = d->fb_size;
	*(u32 *)(shm + 12) = 0x1c9c3800;
	*(u16 *)(shm + 28) = 1;
	*(u16 *)(shm + 30) = 1;
	*(u32 *)(shm + 108) = 0xffffffff;
	*(u32 *)(shm + 296) = 0xffffffff;
	*(u16 *)(shm + 416) = 60;
	*(u8 *)(shm + 217) = 2;			/* File / VBBU packet mode */
	*(u32 *)(shm + 288) = d->fw_miu;
	*(u8 *)(shm + 3356) = 1;
	*(u8 *)(shm + 3358) = 1;
	*(u8 *)(shm + 3563) = 0xff;
	*(u8 *)(shm + 3419) = 0xc4;
	*(u8 *)(shm + 3733) = 1;
	*(u32 *)(shm + 3940) = 0;		/* MIU0 */
	*(u16 *)(shm + 4068) = 0x120;
	if (fmt->is_evd)
		*(u16 *)(shm + 4070) = 0x120;

	/* DRAM CMDQ bootstrap fields */
	*(u32 *)(fw_buf + 0x115400 + 64) = d->fw_miu;
	*(u32 *)(fw_buf + 0x119400 + 0) = 0x11a400;
	*(u32 *)(fw_buf + 0x119400 + 32) = 0x11b400;

	wmb();
	mstar_flush_miu_pipe();

	/* 4. Release VPU-R2 from reset and wait for ctl_init_done */
	vpu_sw_rst_release(d);

	for (i = 0; i < 500; i++) {
		rmb();
		st = READ_ONCE(*(u32 *)(fw_buf + 28));
		if (st)
			break;
		usleep_range(1000, 1200);
	}
	if (!st) {
		dev_err(d->dev, "VPU-R2 boot timeout\n");
		ret = -ETIMEDOUT;
		goto err_stop;
	}

	/* 5. IQMem handshake if requested by firmware */
	if (READ_ONCE(fw_buf[201])) {
		vpu_w16(d, VPU_REG_IQMEM_790,
			vpu_r16(d, VPU_REG_IQMEM_790) | 0x10);
		vpu_w16(d, VPU_REG_IQMEM_7B0,
			vpu_r16(d, VPU_REG_IQMEM_7B0) | 0x20);
		WRITE_ONCE(fw_buf[200], 1);
		wmb();
		mstar_flush_miu_pipe();
		for (i = 0; i < 500; i++) {
			rmb();
			if (READ_ONCE(fw_buf[200]) == 2)
				break;
			usleep_range(1000, 1200);
		}
		vpu_w16(d, VPU_REG_IQMEM_790,
			vpu_r16(d, VPU_REG_IQMEM_790) & ~0x10);
		vpu_w16(d, VPU_REG_IQMEM_7B0,
			vpu_r16(d, VPU_REG_IQMEM_7B0) & ~0x20);
		WRITE_ONCE(fw_buf[200], 3);
		wmb();
		mstar_flush_miu_pipe();
	}

	/* 6. Create Task 0 in default dual-task VBBU mode */
	ret = vdec_send_cmd_mbox(d, VPU_CMD_DUAL_MODE, 0, 0);
	if (ret)
		goto err_stop;
	ret = vdec_send_cmd_mbox(d, VPU_CMD_TASK_CREATE, VDEC_SHM_OFF, 0);
	if (ret)
		goto err_stop;

	/* EsReader handshake: shm[3733] == 2 -> write 3 */
	for (i = 0; i < 500; i++) {
		rmb();
		if (READ_ONCE(shm[3733]) == 2)
			break;
		usleep_range(500, 1000);
	}
	if (READ_ONCE(shm[3733]) == 2) {
		WRITE_ONCE(shm[3733], 3);
		wmb();
		mstar_flush_miu_pipe();
	}

	for (i = 0; i < 500; i++) {
		rmb();
		if (READ_ONCE(fw_buf[48]) == 2 || READ_ONCE(shm[SHM_INIT_DONE_OFF]))
			break;
		usleep_range(500, 1000);
	}
	if (READ_ONCE(fw_buf[48]) == 0) {
		dev_err(d->dev, "VPU TaskCreate failed (codec=%u err=%#x)\n",
			fmt->codec_sel, *(u16 *)(shm + SHM_ERR_CODE_OFF));
		ret = -EIO;
		goto err_stop;
	}

	/* 7. Program NAL table address & size */
	nal_off = READ_ONCE(*(u32 *)(shm + SHM_NAL_OFF_FIELD));
	nal_miu = d->fw_miu + nal_off;
	if (fmt->codec_sel == VDEC_CODEC_VP8) {
		u32 nal_miu2 = nal_miu + 0x1000;

		core_w16(d->hvd_base, CORE_REG_VP8_BBU2_CFG, 2);
		core_w16(d->hvd_base, CORE_REG_VP8_NAL0_L,
			 (nal_miu >> 3) & 0xffff);
		core_w16(d->hvd_base, CORE_REG_VP8_NAL0_H,
			 (nal_miu >> 19) & 0xffff);
		core_w16(d->hvd_base, CORE_REG_VP8_NAL0_SIZE, 0x1ff);
		core_w16(d->hvd_base, CORE_REG_VP8_NAL1_L,
			 (nal_miu2 >> 3) & 0xffff);
		core_w16(d->hvd_base, CORE_REG_VP8_NAL1_H,
			 (nal_miu2 >> 19) & 0xffff);
		core_w16(d->hvd_base, CORE_REG_VP8_NAL1_SIZE, 0x1ff);
	} else {
		core_w16(core_base, CORE_REG_NAL_BASE_L,
			 (nal_miu >> 3) & 0xffff);
		core_w16(core_base, CORE_REG_NAL_BASE_H,
			 (nal_miu >> 19) & 0xffff);
		core_w16(core_base, CORE_REG_NAL_SIZE, 0x1ff);
	}

	/* 8. Send CodecKey + TaskStart */
	ret = vdec_send_cmd_mbox(d, VPU_CMD_CODEC_KEY,
				 0xfe020000 | (fmt->codec_sel & 0xf), 0);
	if (ret)
		goto err_stop;
	ret = vdec_send_cmd_mbox(d, VPU_CMD_TASK_START, 0, 0);
	if (ret)
		goto err_stop;

	for (i = 0; i < 500; i++) {
		rmb();
		if (READ_ONCE(fw_buf[48]) == 4 &&
		    READ_ONCE(shm[SHM_INIT_DONE_OFF]))
			break;
		usleep_range(500, 1000);
	}
	ctx->vbbu_off = READ_ONCE(*(u32 *)(shm + SHM_VBBU_OFF_FIELD));
	if (!READ_ONCE(shm[SHM_INIT_DONE_OFF]) || !ctx->vbbu_off) {
		dev_err(d->dev, "VPU InitDone timeout (codec=%u t0=%u err=%#x)\n",
			fmt->codec_sel, fw_buf[48],
			*(u16 *)(shm + SHM_ERR_CODE_OFF));
		ret = -ETIMEDOUT;
		goto err_stop;
	}

	/* 9. Enable DispQ outside mode and start playback */
	vdec_send_cmd_dram(d, HVD_CMD_ENABLE_DISPQ, 1, 0);
	vdec_send_cmd_dram(d, HVD_CMD_DISP_OUTSIDE, 1, 0);
	usleep_range(2000, 3000);
	shm[3415] &= ~2;
	wmb();
	mstar_flush_miu_pipe();
	vdec_send_cmd_dram(d, HVD_CMD_PLAY, 0, 0);
	usleep_range(3000, 4000);

	ctx->dispq_size = READ_ONCE(*(u16 *)(shm + SHM_DISPQ_SIZE_OFF));
	if (!ctx->dispq_size || ctx->dispq_size > SHM_DISPQ_MAX_ENTRIES)
		ctx->dispq_size = SHM_DISPQ_MAX_ENTRIES;
	ctx->dispq_rd = 0;
	ctx->es_wptr = 0;
	memset(ctx->vbbu_end_off, 0, sizeof(ctx->vbbu_end_off));
	ctx->idle_polls = 0;
	ctx->data_end_sent = false;
	ctx->eos_sent = false;
	return 0;

err_stop:
	vpu_sw_rst(d);
	vpu_gate_clocks(d);
	return ret;
}

/*
 * After an EVD core soft-reset (CORE_REG_CTRL BIT(0)), the EVD hardware skips
 * DRAM frame writes on the very first AVS2 picture. Decode a tiny 64x64 black
 * AVS2 I-frame once to prime the EVD pipeline, then restart VPU-R2 without
 * resetting EVD so the real AVS2 stream decodes frame 0 bit-exactly.
 */
static int vdec_evd_prime_avs2(struct mso9385_vdec_ctx *ctx)
{
	struct mso9385_vdec_dev *d = ctx->dev;
	u8 *fw_buf = d->pool_va + VDEC_FW_OFF;
	u8 *es_buf = d->pool_va + VDEC_ES_OFF;
	u8 *shm = d->pool_va + VDEC_SHM_OFF;
	u8 *vbbu;
	int i, ret;

	ret = vdec_hw_boot_task(ctx, true);
	if (ret)
		return ret;

	vbbu = fw_buf + ctx->vbbu_off;
	memcpy(es_buf, avs2_evd_primer, sizeof(avs2_evd_primer));
	wmb();
	mstar_flush_miu_pipe();

	*(u32 *)(vbbu + 72) = 0;
	*(u32 *)(vbbu + 76) = sizeof(avs2_evd_primer);
	*(u64 *)(vbbu + 80) = 0;
	*(u32 *)(vbbu + 88) = 0;
	*(u32 *)(vbbu + 92) = 0;
	wmb();
	mstar_flush_miu_pipe();
	WRITE_ONCE(*(u32 *)(vbbu + 0), 1);
	wmb();
	mstar_flush_miu_pipe();
	vdec_send_cmd_dram(d, HVD_CMD_DATA_END, 1, 0);

	for (i = 0; i < 100; i++) {
		rmb();
		if (READ_ONCE(*(u32 *)(shm + SHM_DISPQ_BASE_OFF + 36)) == 1)
			break;
		usleep_range(500, 1000);
	}

	vdec_send_cmd_mbox(d, VPU_CMD_TASK_DELETE, 0, 0);
	for (i = 0; i < 200; i++) {
		rmb();
		if (READ_ONCE(fw_buf[48]) == 0)
			break;
		usleep_range(500, 1000);
	}
	vpu_sw_rst(d);
	d->evd_avs2_primed = true;
	return 0;
}

static int vdec_hw_start(struct mso9385_vdec_ctx *ctx)
{
	struct mso9385_vdec_dev *d = ctx->dev;
	const struct mso9385_vdec_fmt *fmt = ctx->out_fmt;
	bool reset_evd;
	int ret;

	ret = vdec_load_firmware_cache(d);
	if (ret)
		return ret;

	if (fmt->codec_sel == VDEC_CODEC_AVS2 && !d->evd_avs2_primed) {
		ret = vdec_evd_prime_avs2(ctx);
		if (ret)
			return ret;
	}

	reset_evd = !(fmt->codec_sel == VDEC_CODEC_AVS2 && d->evd_avs2_primed);
	ret = vdec_hw_boot_task(ctx, reset_evd);
	if (ret)
		return ret;

	ctx->hw_started = true;
	dev_dbg(d->dev, "VPU started codec=%u (%.4s) fb=%u MiB dispq=%u\n",
		fmt->codec_sel, (const char *)&fmt->fourcc,
		d->fb_size >> 20, ctx->dispq_size);
	return 0;
}

static void vdec_hw_stop(struct mso9385_vdec_ctx *ctx)
{
	struct mso9385_vdec_dev *d = ctx->dev;
	u8 *fw_buf = d->pool_va + VDEC_FW_OFF;
	u8 *shm = d->pool_va + VDEC_SHM_OFF;
	int i;
	u16 v;

	if (!ctx->hw_started)
		return;

	if (ctx->cap_seq == 0 && ctx->out_seq > 0) {
		u16 err = READ_ONCE(*(u16 *)(shm + SHM_ERR_CODE_OFF));
		u32 fw_st = READ_ONCE(*(u32 *)(shm + SHM_FW_STATE_OFF));
		u16 decq = READ_ONCE(*(u16 *)(shm + SHM_DECQ_NUM_OFF));
		u16 dispq = READ_ONCE(*(u16 *)(shm + SHM_DISPQ_NUM_OFF));

		dev_dbg(d->dev,
			"VPU stopped with 0 frames (codec=%u err=%#x fw_st=%#x decq=%u dispq=%u)\n",
			ctx->out_fmt->codec_sel, err, fw_st, decq, dispq);
	}

	vdec_send_cmd_mbox(d, VPU_CMD_TASK_DELETE, 0, 0);
	for (i = 0; i < 200; i++) {
		rmb();
		if (READ_ONCE(fw_buf[48]) == 0)
			break;
		usleep_range(500, 1000);
	}

	/*
	 * Keep EVD primed across healthy AVS2 sessions; reset EVD on other
	 * codecs or if an AVS2 session failed to produce any frames.
	 */
	if (ctx->out_fmt->codec_sel != VDEC_CODEC_AVS2 ||
	    (ctx->cap_seq == 0 && ctx->out_seq > 0))
		evd_soft_reset(d);

	v = core_r16(d->hvd_base, CORE_REG_CTRL) | BIT(0);
	core_w16(d->hvd_base, CORE_REG_CTRL, v);

	vpu_sw_rst(d);
	vpu_gate_clocks(d);
	ctx->hw_started = false;
}

/* --------------------------------------------------------------------------
 * Fast Software Untilers: MStar 16x32 (HVD) & 32x16 (EVD) -> Linear NV12
 * -------------------------------------------------------------------------- */

static void untile_nv12_16x32(const u8 *src_y, const u8 *src_uv,
			      u8 *dst_y, u8 *dst_uv,
			      u32 width, u32 height,
			      u32 src_pitch, u32 dst_stride)
{
	u32 tiles_x = DIV_ROUND_UP(width, 16);
	u32 tiles_y_luma = DIV_ROUND_UP(height, 32);
	u32 uv_height = height / 2;
	u32 tiles_y_uv = DIV_ROUND_UP(uv_height, 32);
	u32 ty, tx, r;

	/* Luma: 16x32 tiles (512 bytes/tile) */
	for (ty = 0; ty < tiles_y_luma; ty++) {
		u32 y_base = ty * 32;
		u32 rows = min(32U, height - y_base);
		const u8 *tile_row = src_y + (size_t)ty * src_pitch * 32;

		for (tx = 0; tx < tiles_x; tx++) {
			const u8 *tile = tile_row + (size_t)tx * 512;
			u32 x_base = tx * 16;
			u32 copy_w = min(16U, width - x_base);
			u8 *dst = dst_y + (size_t)y_base * dst_stride + x_base;

			if (likely(copy_w == 16)) {
				for (r = 0; r < rows; r++) {
					memcpy(dst, tile, 16);
					tile += 16;
					dst += dst_stride;
				}
			} else {
				for (r = 0; r < rows; r++) {
					memcpy(dst, tile, copy_w);
					tile += 16;
					dst += dst_stride;
				}
			}
		}
	}

	/* Chroma: 16x32 tiles (512 bytes/tile, interleaved UV) */
	for (ty = 0; ty < tiles_y_uv; ty++) {
		u32 y_base = ty * 32;
		u32 rows = min(32U, uv_height - y_base);
		const u8 *tile_row = src_uv + (size_t)ty * src_pitch * 32;

		for (tx = 0; tx < tiles_x; tx++) {
			const u8 *tile = tile_row + (size_t)tx * 512;
			u32 x_base = tx * 16;
			u32 copy_w = min(16U, width - x_base);
			u8 *dst = dst_uv + (size_t)y_base * dst_stride + x_base;

			if (likely(copy_w == 16)) {
				for (r = 0; r < rows; r++) {
					memcpy(dst, tile, 16);
					tile += 16;
					dst += dst_stride;
				}
			} else {
				for (r = 0; r < rows; r++) {
					memcpy(dst, tile, copy_w);
					tile += 16;
					dst += dst_stride;
				}
			}
		}
	}
}

static void untile_nv12_32x16(const u8 *src_y, const u8 *src_uv,
			      u8 *dst_y, u8 *dst_uv,
			      u32 width, u32 height,
			      u32 src_pitch, u32 dst_stride)
{
	u32 tiles_x = DIV_ROUND_UP(width, 32);
	u32 tiles_y_luma = DIV_ROUND_UP(height, 16);
	u32 uv_height = height / 2;
	u32 tiles_y_uv = DIV_ROUND_UP(uv_height, 16);
	u32 ty, tx, r;

	/* Luma: 32x16 tiles (512 bytes/tile) */
	for (ty = 0; ty < tiles_y_luma; ty++) {
		u32 y_base = ty * 16;
		u32 rows = min(16U, height - y_base);
		const u8 *tile_row = src_y + (size_t)ty * src_pitch * 16;

		for (tx = 0; tx < tiles_x; tx++) {
			const u8 *tile = tile_row + (size_t)tx * 512;
			u32 x_base = tx * 32;
			u32 copy_w = min(32U, width - x_base);
			u8 *dst = dst_y + (size_t)y_base * dst_stride + x_base;

			if (likely(copy_w == 32)) {
				for (r = 0; r < rows; r++) {
					memcpy(dst, tile, 32);
					tile += 32;
					dst += dst_stride;
				}
			} else {
				for (r = 0; r < rows; r++) {
					memcpy(dst, tile, copy_w);
					tile += 32;
					dst += dst_stride;
				}
			}
		}
	}

	/* Chroma: 32x16 tiles (512 bytes/tile, interleaved UV) */
	for (ty = 0; ty < tiles_y_uv; ty++) {
		u32 y_base = ty * 16;
		u32 rows = min(16U, uv_height - y_base);
		const u8 *tile_row = src_uv + (size_t)ty * src_pitch * 16;

		for (tx = 0; tx < tiles_x; tx++) {
			const u8 *tile = tile_row + (size_t)tx * 512;
			u32 x_base = tx * 32;
			u32 copy_w = min(32U, width - x_base);
			u8 *dst = dst_uv + (size_t)y_base * dst_stride + x_base;

			if (likely(copy_w == 32)) {
				for (r = 0; r < rows; r++) {
					memcpy(dst, tile, 32);
					tile += 32;
					dst += dst_stride;
				}
			} else {
				for (r = 0; r < rows; r++) {
					memcpy(dst, tile, copy_w);
					tile += 32;
					dst += dst_stride;
				}
			}
		}
	}
}

/* --------------------------------------------------------------------------
 * Stateful Decode Worker (Feed ES -> VBBU & Harvest DispQ -> CAPTURE)
 * -------------------------------------------------------------------------- */

static void vdec_update_cap_fmt(struct mso9385_vdec_ctx *ctx,
				u32 width, u32 height)
{
	u32 align_w = ctx->cap_fmt->fourcc == V4L2_PIX_FMT_NV12_16L32 ? 16 : 32;
	u32 align_h = ctx->cap_fmt->fourcc == V4L2_PIX_FMT_NV12_16L32 ? 32 : 2;
	u32 stride = ALIGN(width, align_w);
	u32 coded_h = ALIGN(height, align_h);

	ctx->cap_pix.width = width;
	ctx->cap_pix.height = height;
	ctx->cap_pix.pixelformat = ctx->cap_fmt->fourcc;
	ctx->cap_pix.field = V4L2_FIELD_NONE;
	ctx->cap_pix.num_planes = 1;
	ctx->cap_pix.plane_fmt[0].bytesperline = stride;
	ctx->cap_pix.plane_fmt[0].sizeimage = stride * coded_h * 3 / 2;

	ctx->compose.left = 0;
	ctx->compose.top = 0;
	ctx->compose.width = width;
	ctx->compose.height = height;
}

static bool vdec_es_space_available(struct mso9385_vdec_ctx *ctx,
				    u32 head, u32 tail,
				    u32 *out_off, u32 req_len)
{
	u32 aligned_len = ALIGN(req_len, 16);
	u32 es_rptr;

	if (aligned_len >= VDEC_ES_SIZE - 4096)
		return false;

	if (head == tail) {
		/* Ring completely empty: reset write pointer to 0 if needed */
		if (ctx->es_wptr + aligned_len > VDEC_ES_SIZE)
			ctx->es_wptr = 0;
		*out_off = ctx->es_wptr;
		return true;
	}

	/* Oldest unconsumed ES byte starts after the previous tail's end */
	es_rptr = ctx->vbbu_end_off[(tail + VBBU_RING_ENTRIES - 1) %
				    VBBU_RING_ENTRIES];

	if (ctx->es_wptr >= es_rptr) {
		if (ctx->es_wptr + aligned_len <= VDEC_ES_SIZE) {
			*out_off = ctx->es_wptr;
			return true;
		}
		/* Wrap to 0 if enough space before es_rptr */
		if (aligned_len + 64 < es_rptr) {
			*out_off = 0;
			return true;
		}
		return false;
	}

	if (ctx->es_wptr + aligned_len + 64 < es_rptr) {
		*out_off = ctx->es_wptr;
		return true;
	}
	return false;
}

static bool vdec_feed_output(struct mso9385_vdec_ctx *ctx)
{
	struct mso9385_vdec_dev *d = ctx->dev;
	u8 *fw_buf = d->pool_va + VDEC_FW_OFF;
	u8 *es_buf = d->pool_va + VDEC_ES_OFF;
	u8 *vbbu = fw_buf + ctx->vbbu_off;
	bool fed_any = false;

	while (ctx->out_streaming) {
		struct vb2_v4l2_buffer *src_vbuf;
		u32 head, tail, next_head, es_off;
		unsigned long payload;
		void *src_va;
		u64 ts_ns;
		u8 *ent;

		src_vbuf = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
		if (!src_vbuf)
			break;

		payload = vb2_get_plane_payload(&src_vbuf->vb2_buf, 0);
		if (payload == 0) {
			/* Empty buffer signals stream end / drain */
			src_vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
			v4l2_m2m_buf_done(src_vbuf, VB2_BUF_STATE_DONE);
			ctx->draining = true;
			fed_any = true;
			continue;
		}

		rmb();
		head = READ_ONCE(*(u32 *)(vbbu + 0));
		tail = READ_ONCE(*(u32 *)(vbbu + 32));
		next_head = (head + 1) % VBBU_RING_ENTRIES;
		if (next_head == tail)
			break;

		if (!vdec_es_space_available(ctx, head, tail, &es_off, payload))
			break;

		src_vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		src_va = vb2_plane_vaddr(&src_vbuf->vb2_buf, 0);
		ts_ns = src_vbuf->vb2_buf.timestamp;
		ctx->last_pts_ns = ts_ns;

		if (src_va && payload <= VDEC_ES_SIZE - es_off) {
			u32 vbbu_len = payload;

			memcpy(es_buf + es_off, src_va, payload);
			/* AVS/AVS+ hardware requires minimum 16-byte VBBU packet */
			if (ctx->out_fmt->codec_sel == VDEC_CODEC_AVS &&
			    payload < 16 && es_off + 16 <= VDEC_ES_SIZE) {
				memset(es_buf + es_off + payload, 0, 16 - payload);
				vbbu_len = 16;
			}
			wmb();
			mstar_flush_miu_pipe();

			ent = vbbu + head * 32;
			*(u32 *)(ent + 72) = es_off;
			*(u32 *)(ent + 76) = vbbu_len;
			*(u64 *)(ent + 80) = div_u64(ts_ns, 1000);
			*(u32 *)(ent + 88) = lower_32_bits(ts_ns);
			*(u32 *)(ent + 92) = upper_32_bits(ts_ns);
			wmb();
			mstar_flush_miu_pipe();

			ctx->es_wptr = es_off + ALIGN(vbbu_len, 16);
			if (ctx->es_wptr >= VDEC_ES_SIZE)
				ctx->es_wptr = 0;
			ctx->vbbu_end_off[head] = ctx->es_wptr;

			WRITE_ONCE(*(u32 *)(vbbu + 0), next_head);
			wmb();
			mstar_flush_miu_pipe();
			ctx->out_seq++;
		}

		v4l2_m2m_buf_done(src_vbuf, VB2_BUF_STATE_DONE);
		fed_any = true;
	}

	if (ctx->draining && !ctx->data_end_sent &&
	    !v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx)) {
		vdec_send_cmd_dram(d, HVD_CMD_DATA_END, 1, 0);
		ctx->data_end_sent = true;
		ctx->idle_polls = 0;
		fed_any = true;
	}

	return fed_any;
}

static bool vdec_harvest_capture(struct mso9385_vdec_ctx *ctx)
{
	struct mso9385_vdec_dev *d = ctx->dev;
	u8 *shm = d->pool_va + VDEC_SHM_OFF;
	bool harvested = false;
	int budget = 16;

	while (budget-- > 0) {
		u8 *f = shm + SHM_DISPQ_BASE_OFF +
			ctx->dispq_rd * SHM_DISPQ_ENTRY_SZ;
		u32 fstatus, luma_miu, chroma_miu, vid, id_l, id_h;
		u16 pitch, width, height;
		u32 disp_w, disp_h;
		struct vb2_v4l2_buffer *dst_vbuf;
		u8 *dst_va;
		u32 dst_stride, dst_size, need_size;

		rmb();
		fstatus = READ_ONCE(*(u32 *)(f + 36));
		if (fstatus != 1)
			break;

		luma_miu = READ_ONCE(*(u32 *)(f + 0));
		chroma_miu = READ_ONCE(*(u32 *)(f + 4));
		id_l = READ_ONCE(*(u32 *)(f + 12));
		id_h = READ_ONCE(*(u32 *)(f + 16));
		pitch = READ_ONCE(*(u16 *)(f + 30));
		width = READ_ONCE(*(u16 *)(f + 32));
		height = READ_ONCE(*(u16 *)(f + 34));
		vid = READ_ONCE(*(u32 *)(f + 40));

		/* Read display crop if firmware populated HVD_Disp_Info */
		disp_w = width;
		disp_h = height;
		{
			u16 di_w = READ_ONCE(*(u16 *)(shm + SHM_DISP_INFO_OFF + 0));
			u16 di_h = READ_ONCE(*(u16 *)(shm + SHM_DISP_INFO_OFF + 2));
			u16 crop_r = READ_ONCE(*(u16 *)(shm + SHM_DISP_INFO_OFF + 16));
			u16 crop_l = READ_ONCE(*(u16 *)(shm + SHM_DISP_INFO_OFF + 18));
			u16 crop_b = READ_ONCE(*(u16 *)(shm + SHM_DISP_INFO_OFF + 20));
			u16 crop_t = READ_ONCE(*(u16 *)(shm + SHM_DISP_INFO_OFF + 22));

			if (di_w == width && di_h == height) {
				if (crop_l + crop_r < width)
					disp_w = width - crop_l - crop_r;
				if (crop_t + crop_b < height)
					disp_h = height - crop_t - crop_b;
			}
		}

		if (!width || !height || width > VDEC_MAX_WIDTH ||
		    height > VDEC_MAX_HEIGHT) {
			/* Discard invalid frame slot cleanly */
			WRITE_ONCE(*(u32 *)(f + 36), 2);
			wmb();
			mstar_flush_miu_pipe();
			vdec_send_cmd_dram(d, HVD_CMD_VIEW_FRAME, vid, 0);
			vdec_send_cmd_dram(d, HVD_CMD_FREE_FRAME, vid, 0);
			ctx->dispq_rd = (ctx->dispq_rd + 1) % ctx->dispq_size;
			continue;
		}

		/* Handle initial resolution detection / dynamic resolution change */
		if (!ctx->src_parsed ||
		    ctx->cap_pix.width != width ||
		    ctx->cap_pix.height != height) {
			bool size_changed =
				(ctx->cap_pix.width != width ||
				 ctx->cap_pix.height != height);
			struct v4l2_event ev = {
				.type = V4L2_EVENT_SOURCE_CHANGE,
				.u.src_change.changes =
					V4L2_EVENT_SRC_CH_RESOLUTION,
			};

			ctx->src_parsed = true;
			ctx->compose.left = 0;
			ctx->compose.top = 0;
			ctx->compose.width = disp_w;
			ctx->compose.height = disp_h;

			if (!ctx->cap_streaming || size_changed) {
				vdec_update_cap_fmt(ctx, width, height);
				ctx->compose.width = disp_w;
				ctx->compose.height = disp_h;
				v4l2_event_queue_fh(&ctx->fh, &ev);
				if (!ctx->cap_streaming) {
					ctx->drc_pending = true;
					break;
				}
			}
		}

		if (!ctx->cap_streaming)
			break;

		dst_vbuf = v4l2_m2m_next_dst_buf(ctx->fh.m2m_ctx);
		if (!dst_vbuf)
			break;

		dst_stride = ctx->cap_pix.plane_fmt[0].bytesperline;
		dst_size = vb2_plane_size(&dst_vbuf->vb2_buf, 0);
		need_size = dst_stride * height * 3 / 2;
		if (dst_size < need_size) {
			/* Wait for userspace to reallocate larger CAPTURE bufs */
			ctx->drc_pending = true;
			break;
		}

		dst_vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		dst_va = vb2_plane_vaddr(&dst_vbuf->vb2_buf, 0);

		/* Validate DPB pointers stay within internal pool */
		{
			u32 tile_h = ctx->out_fmt->is_evd ? 16 : 32;
			u64 y_need = (u64)pitch * ALIGN(height, tile_h);
			u64 uv_need = (u64)pitch * ALIGN(height / 2, tile_h);

			if (dst_va &&
			    luma_miu >= d->fb_miu &&
			    chroma_miu >= d->fb_miu &&
			    (u64)(luma_miu - d->fw_miu) + y_need <= d->pool_size &&
			    (u64)(chroma_miu - d->fw_miu) + uv_need <= d->pool_size) {
				const u8 *src_y = (const u8 *)d->pool_va + (luma_miu - d->fw_miu);
				const u8 *src_uv = (const u8 *)d->pool_va + (chroma_miu - d->fw_miu);

				if (ctx->cap_fmt->fourcc == V4L2_PIX_FMT_NV12_16L32) {
					if (y_need + uv_need <= dst_size) {
						memcpy(dst_va, src_y, y_need);
						memcpy(dst_va + y_need, src_uv, uv_need);
						need_size = y_need + uv_need;
					}
				} else if (ctx->out_fmt->is_evd) {
					untile_nv12_32x16(src_y, src_uv,
							  dst_va,
							  dst_va + (size_t)dst_stride * height,
							  width, height,
							  pitch, dst_stride);
				} else {
					untile_nv12_16x32(src_y, src_uv,
							  dst_va,
							  dst_va + (size_t)dst_stride * height,
							  width, height,
							  pitch, dst_stride);
				}
			} else {
				dev_warn_ratelimited(d->dev,
						     "DPB frame out of bounds: luma=%#x chroma=%#x pitch=%u %ux%u\n",
						     luma_miu, chroma_miu, pitch, width, height);
			}
		}

		/* Return DPB slot to VPU firmware immediately */
		WRITE_ONCE(*(u32 *)(f + 36), 2);
		wmb();
		mstar_flush_miu_pipe();
		vdec_send_cmd_dram(d, HVD_CMD_VIEW_FRAME, vid, 0);
		vdec_send_cmd_dram(d, HVD_CMD_FREE_FRAME, vid, 0);
		{
			u16 qsz = READ_ONCE(*(u16 *)(shm + SHM_DISPQ_SIZE_OFF));

			if (qsz && qsz <= SHM_DISPQ_MAX_ENTRIES)
				ctx->dispq_size = qsz;
		}
		ctx->dispq_rd = (ctx->dispq_rd + 1) % ctx->dispq_size;

		dst_vbuf->vb2_buf.timestamp = ((u64)id_h << 32) | id_l;
		dst_vbuf->sequence = ctx->cap_seq++;
		dst_vbuf->field = V4L2_FIELD_NONE;
		vb2_set_plane_payload(&dst_vbuf->vb2_buf, 0, need_size);
		v4l2_m2m_buf_done(dst_vbuf, VB2_BUF_STATE_DONE);

		harvested = true;
		ctx->idle_polls = 0;
	}

	return harvested;
}

static void vdec_check_eos(struct mso9385_vdec_ctx *ctx)
{
	struct mso9385_vdec_dev *d = ctx->dev;
	u8 *fw_buf = d->pool_va + VDEC_FW_OFF;
	u8 *shm = d->pool_va + VDEC_SHM_OFF;
	u8 *vbbu = fw_buf + ctx->vbbu_off;
	u32 head, tail;
	u16 decq, dispq;

	if (!ctx->draining || !ctx->data_end_sent || ctx->eos_sent ||
	    ctx->drc_pending || !ctx->cap_streaming)
		return;

	rmb();
	head = READ_ONCE(*(u32 *)(vbbu + 0));
	tail = READ_ONCE(*(u32 *)(vbbu + 32));
	decq = READ_ONCE(*(u16 *)(shm + SHM_DECQ_NUM_OFF));
	dispq = READ_ONCE(*(u16 *)(shm + SHM_DISPQ_NUM_OFF));

	if (head == tail && decq == 0 && dispq == 0) {
		ctx->idle_polls++;
	} else {
		ctx->idle_polls = 0;
	}

	/* Wait ~40ms of idle state after DataEnd so final B-frames flush */
	if (ctx->idle_polls >= 20) {
		struct vb2_v4l2_buffer *dst_vbuf;
		static const struct v4l2_event eos_ev = {
			.type = V4L2_EVENT_EOS,
		};

		if (ctx->cap_streaming) {
			dst_vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
			if (dst_vbuf) {
				vb2_set_plane_payload(&dst_vbuf->vb2_buf, 0, 0);
				dst_vbuf->flags |= V4L2_BUF_FLAG_LAST;
				dst_vbuf->sequence = ctx->cap_seq++;
				v4l2_m2m_buf_done(dst_vbuf, VB2_BUF_STATE_DONE);
			}
		}
		v4l2_event_queue_fh(&ctx->fh, &eos_ev);
		ctx->draining = false;
		ctx->eos_sent = true;
	}
}

static void vdec_worker(struct work_struct *work)
{
	struct mso9385_vdec_ctx *ctx =
		container_of(to_delayed_work(work), struct mso9385_vdec_ctx,
			     worker);
	struct mso9385_vdec_dev *d = ctx->dev;
	bool active;

	mutex_lock(&d->dev_mutex);
	if (!ctx->hw_started) {
		mutex_unlock(&d->dev_mutex);
		return;
	}

	active = vdec_feed_output(ctx);
	active |= vdec_harvest_capture(ctx);
	vdec_check_eos(ctx);

	if ((ctx->out_streaming || ctx->cap_streaming) && !ctx->eos_sent) {
		unsigned long delay = active ? usecs_to_jiffies(1000) :
					       usecs_to_jiffies(2000);
		queue_delayed_work(d->wq, &ctx->worker, max(delay, 1UL));
	}
	mutex_unlock(&d->dev_mutex);
}

static irqreturn_t vdec_irq_handler(int irq, void *priv)
{
	struct mso9385_vdec_dev *d = priv;
	struct mso9385_vdec_ctx *ctx = READ_ONCE(d->active_ctx);
	void __iomem *base = (irq == d->evd_irq) ? d->evd_base : d->hvd_base;

	/* Read & clear interrupt status */
	core_r16(base, CORE_REG_ISR_STAT);
	if (ctx && ctx->hw_started)
		mod_delayed_work(d->wq, &ctx->worker, 0);

	return IRQ_HANDLED;
}

/* --------------------------------------------------------------------------
 * V4L2 M2M & VB2 Operations
 * -------------------------------------------------------------------------- */

static int vdec_job_ready(void *priv)
{
	/* Stateful decoder runs asynchronously via ctx->worker, not 1:1 lockstep */
	return 0;
}

static void vdec_device_run(void *priv)
{
}

static const struct v4l2_m2m_ops vdec_m2m_ops = {
	.device_run = vdec_device_run,
	.job_ready = vdec_job_ready,
};

static int vdec_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			    unsigned int *nplanes, unsigned int sizes[],
			    struct device *alloc_devs[])
{
	struct mso9385_vdec_ctx *ctx = vb2_get_drv_priv(vq);
	struct v4l2_pix_format_mplane *pix;

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		pix = &ctx->out_pix;
		if (*nbuffers < 2)
			*nbuffers = 2;
	} else {
		pix = &ctx->cap_pix;
		if (*nbuffers < VDEC_MIN_CAP_BUFS)
			*nbuffers = VDEC_MIN_CAP_BUFS;
	}

	if (*nplanes) {
		if (*nplanes != 1 || sizes[0] < pix->plane_fmt[0].sizeimage)
			return -EINVAL;
		return 0;
	}

	*nplanes = 1;
	sizes[0] = pix->plane_fmt[0].sizeimage;
	return 0;
}

static int vdec_buf_prepare(struct vb2_buffer *vb)
{
	struct mso9385_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct v4l2_pix_format_mplane *pix =
		V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type) ?
		&ctx->out_pix : &ctx->cap_pix;

	if (vb2_plane_size(vb, 0) < pix->plane_fmt[0].sizeimage)
		return -EINVAL;

	if (!V4L2_TYPE_IS_OUTPUT(vb->vb2_queue->type))
		vb2_set_plane_payload(vb, 0, pix->plane_fmt[0].sizeimage);

	return 0;
}

static void vdec_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct mso9385_vdec_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
	if (ctx->hw_started)
		mod_delayed_work(ctx->dev->wq, &ctx->worker, 0);
}

static void vdec_return_all_buffers(struct mso9385_vdec_ctx *ctx, u32 type,
				    enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, state);
	}
}

static int vdec_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct mso9385_vdec_ctx *ctx = vb2_get_drv_priv(vq);
	struct mso9385_vdec_dev *d = ctx->dev;
	int ret = 0;

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		ctx->out_seq = 0;
		ctx->draining = false;
		ctx->data_end_sent = false;
		ctx->eos_sent = false;
		ctx->src_parsed = false;
		ctx->drc_pending = false;

		if (!ctx->hw_started) {
			mutex_lock(&d->hw_mutex);
			if (d->active_ctx && d->active_ctx != ctx) {
				mutex_unlock(&d->hw_mutex);
				ret = -EBUSY;
				goto err_ret;
			}
			ret = vdec_hw_start(ctx);
			if (ret) {
				mutex_unlock(&d->hw_mutex);
				goto err_ret;
			}
			WRITE_ONCE(d->active_ctx, ctx);
			mutex_unlock(&d->hw_mutex);
		}
		ctx->out_streaming = true;
	} else {
		ctx->cap_seq = 0;
		ctx->drc_pending = false;
		ctx->cap_streaming = true;
	}

	if (ctx->hw_started)
		mod_delayed_work(d->wq, &ctx->worker, 0);

	return 0;

err_ret:
	vdec_return_all_buffers(ctx, vq->type, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void vdec_stop_streaming(struct vb2_queue *vq)
{
	struct mso9385_vdec_ctx *ctx = vb2_get_drv_priv(vq);
	struct mso9385_vdec_dev *d = ctx->dev;

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		ctx->out_streaming = false;
		mutex_unlock(&d->dev_mutex);
		cancel_delayed_work_sync(&ctx->worker);
		mutex_lock(&d->dev_mutex);

		mutex_lock(&d->hw_mutex);
		if (d->active_ctx == ctx) {
			vdec_hw_stop(ctx);
			WRITE_ONCE(d->active_ctx, NULL);
		}
		mutex_unlock(&d->hw_mutex);

		ctx->draining = false;
		ctx->data_end_sent = false;
		ctx->eos_sent = false;
	} else {
		ctx->cap_streaming = false;
		mutex_unlock(&d->dev_mutex);
		cancel_delayed_work_sync(&ctx->worker);
		mutex_lock(&d->dev_mutex);
		if (ctx->hw_started && ctx->out_streaming)
			queue_delayed_work(d->wq, &ctx->worker,
					   usecs_to_jiffies(2000));
	}

	vdec_return_all_buffers(ctx, vq->type, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops vdec_vb2_ops = {
	.queue_setup = vdec_queue_setup,
	.buf_prepare = vdec_buf_prepare,
	.buf_queue = vdec_buf_queue,
	.start_streaming = vdec_start_streaming,
	.stop_streaming = vdec_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static int vdec_queue_init(void *priv, struct vb2_queue *src_vq,
			   struct vb2_queue *dst_vq)
{
	struct mso9385_vdec_ctx *ctx = priv;
	struct mso9385_vdec_dev *d = ctx->dev;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_USERPTR | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &vdec_vb2_ops;
	src_vq->mem_ops = &vb2_vmalloc_memops;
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
	dst_vq->ops = &vdec_vb2_ops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &d->dev_mutex;
	dst_vq->dev = d->dev;
	dst_vq->allow_cache_hints = true;
	return vb2_queue_init(dst_vq);
}

/* --------------------------------------------------------------------------
 * V4L2 IOCTLs
 * -------------------------------------------------------------------------- */

static const struct mso9385_vdec_fmt *vdec_find_out_fmt(u32 fourcc)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(vdec_out_fmts); i++)
		if (vdec_out_fmts[i].fourcc == fourcc)
			return &vdec_out_fmts[i];
	return &vdec_out_fmts[0];
}

static const struct mso9385_vdec_fmt *vdec_find_cap_fmt(
	struct mso9385_vdec_ctx *ctx, u32 fourcc)
{
	if (fourcc == V4L2_PIX_FMT_NV12_16L32 && !ctx->out_fmt->is_evd)
		return &vdec_cap_fmts[1];
	return &vdec_cap_fmts[0];
}

static int vdec_querycap(struct file *file, void *priv,
			 struct v4l2_capability *cap)
{
	strscpy(cap->driver, VDEC_NAME, sizeof(cap->driver));
	strscpy(cap->card, "MStar MSO9385 VPU-R2 Video Decoder",
		sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "platform:%s",
		 VDEC_NAME);
	return 0;
}

static int vdec_enum_fmt_out(struct file *file, void *priv,
			     struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(vdec_out_fmts))
		return -EINVAL;
	f->pixelformat = vdec_out_fmts[f->index].fourcc;
	f->flags = V4L2_FMT_FLAG_COMPRESSED |
		   V4L2_FMT_FLAG_DYN_RESOLUTION;
	return 0;
}

static int vdec_enum_fmt_cap(struct file *file, void *priv,
			     struct v4l2_fmtdesc *f)
{
	struct mso9385_vdec_ctx *ctx = file_to_ctx(file);
	unsigned int max_fmts = ctx->out_fmt->is_evd ? 1 : ARRAY_SIZE(vdec_cap_fmts);

	if (f->index >= max_fmts)
		return -EINVAL;
	f->pixelformat = vdec_cap_fmts[f->index].fourcc;
	return 0;
}

static int vdec_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mso9385_vdec_ctx *ctx = file_to_ctx(file);

	if (V4L2_TYPE_IS_OUTPUT(f->type))
		f->fmt.pix_mp = ctx->out_pix;
	else
		f->fmt.pix_mp = ctx->cap_pix;
	return 0;
}

static void vdec_fill_out_pix(struct v4l2_pix_format_mplane *pix, u32 fourcc)
{
	pix->pixelformat = fourcc;
	pix->width = clamp_t(u32, pix->width ? pix->width : VDEC_DEF_WIDTH,
			     VDEC_MIN_WIDTH, VDEC_MAX_WIDTH);
	pix->height = clamp_t(u32, pix->height ? pix->height : VDEC_DEF_HEIGHT,
			      VDEC_MIN_HEIGHT, VDEC_MAX_HEIGHT);
	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = 1;
	pix->plane_fmt[0].bytesperline = 0;
	if (pix->plane_fmt[0].sizeimage < SZ_1M)
		pix->plane_fmt[0].sizeimage = SZ_2M;
	else if (pix->plane_fmt[0].sizeimage > SZ_4M)
		pix->plane_fmt[0].sizeimage = SZ_4M;
}

static void vdec_fill_cap_pix(struct v4l2_pix_format_mplane *pix, u32 fourcc)
{
	u32 align_w = (fourcc == V4L2_PIX_FMT_NV12_16L32) ? 16 : 32;
	u32 align_h = (fourcc == V4L2_PIX_FMT_NV12_16L32) ? 32 : 2;
	u32 stride, coded_h;

	pix->pixelformat = fourcc;
	pix->width = clamp_t(u32, pix->width ? pix->width : VDEC_DEF_WIDTH,
			     VDEC_MIN_WIDTH, VDEC_MAX_WIDTH);
	pix->height = clamp_t(u32, pix->height ? pix->height : VDEC_DEF_HEIGHT,
			      VDEC_MIN_HEIGHT, VDEC_MAX_HEIGHT);
	pix->width = ALIGN(pix->width, 2);
	pix->height = ALIGN(pix->height, 2);
	stride = ALIGN(pix->width, align_w);
	coded_h = ALIGN(pix->height, align_h);

	pix->field = V4L2_FIELD_NONE;
	pix->num_planes = 1;
	pix->plane_fmt[0].bytesperline = stride;
	pix->plane_fmt[0].sizeimage = stride * coded_h * 3 / 2;
}

static int vdec_try_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	const struct mso9385_vdec_fmt *fmt =
		vdec_find_out_fmt(f->fmt.pix_mp.pixelformat);

	vdec_fill_out_pix(&f->fmt.pix_mp, fmt->fourcc);
	return 0;
}

static int vdec_try_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mso9385_vdec_ctx *ctx = file_to_ctx(file);
	const struct mso9385_vdec_fmt *fmt =
		vdec_find_cap_fmt(ctx, f->fmt.pix_mp.pixelformat);

	vdec_fill_cap_pix(&f->fmt.pix_mp, fmt->fourcc);
	return 0;
}

static int vdec_s_fmt_out(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mso9385_vdec_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);

	if (vb2_is_busy(vq))
		return -EBUSY;

	ctx->out_fmt = vdec_find_out_fmt(f->fmt.pix_mp.pixelformat);
	vdec_fill_out_pix(&f->fmt.pix_mp, ctx->out_fmt->fourcc);
	ctx->out_pix = f->fmt.pix_mp;

	/* Keep CAPTURE format compatible when switching HVD <-> EVD */
	ctx->cap_fmt = vdec_find_cap_fmt(ctx, ctx->cap_fmt->fourcc);
	ctx->cap_pix.width = ctx->out_pix.width;
	ctx->cap_pix.height = ctx->out_pix.height;
	vdec_fill_cap_pix(&ctx->cap_pix, ctx->cap_fmt->fourcc);
	ctx->compose.left = 0;
	ctx->compose.top = 0;
	ctx->compose.width = ctx->cap_pix.width;
	ctx->compose.height = ctx->cap_pix.height;
	return 0;
}

static int vdec_s_fmt_cap(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mso9385_vdec_ctx *ctx = file_to_ctx(file);
	struct vb2_queue *vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);

	if (vb2_is_busy(vq))
		return -EBUSY;

	ctx->cap_fmt = vdec_find_cap_fmt(ctx, f->fmt.pix_mp.pixelformat);
	vdec_fill_cap_pix(&f->fmt.pix_mp, ctx->cap_fmt->fourcc);
	ctx->cap_pix = f->fmt.pix_mp;
	if (!ctx->src_parsed) {
		ctx->compose.left = 0;
		ctx->compose.top = 0;
		ctx->compose.width = ctx->cap_pix.width;
		ctx->compose.height = ctx->cap_pix.height;
	}
	return 0;
}

static int vdec_enum_framesizes(struct file *file, void *priv,
				struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index != 0)
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = VDEC_MIN_WIDTH;
	fsize->stepwise.max_width = VDEC_MAX_WIDTH;
	fsize->stepwise.step_width = 2;
	fsize->stepwise.min_height = VDEC_MIN_HEIGHT;
	fsize->stepwise.max_height = VDEC_MAX_HEIGHT;
	fsize->stepwise.step_height = 2;
	return 0;
}

static int vdec_g_selection(struct file *file, void *priv,
			    struct v4l2_selection *s)
{
	struct mso9385_vdec_ctx *ctx = file_to_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE &&
	    s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
		s->r = ctx->compose;
		return 0;
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
	case V4L2_SEL_TGT_COMPOSE_PADDED:
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = ctx->cap_pix.width;
		s->r.height = ctx->cap_pix.height;
		return 0;
	default:
		return -EINVAL;
	}
}

static int vdec_try_decoder_cmd(struct file *file, void *priv,
				struct v4l2_decoder_cmd *cmd)
{
	switch (cmd->cmd) {
	case V4L2_DEC_CMD_STOP:
		cmd->flags = 0;
		cmd->stop.pts = 0;
		return 0;
	case V4L2_DEC_CMD_START:
		cmd->flags = 0;
		cmd->start.speed = 0;
		cmd->start.format = V4L2_DEC_START_FMT_NONE;
		return 0;
	default:
		return -EINVAL;
	}
}

static int vdec_decoder_cmd(struct file *file, void *priv,
			    struct v4l2_decoder_cmd *cmd)
{
	struct mso9385_vdec_ctx *ctx = file_to_ctx(file);
	int ret;

	ret = vdec_try_decoder_cmd(file, priv, cmd);
	if (ret)
		return ret;

	if (cmd->cmd == V4L2_DEC_CMD_STOP) {
		ctx->draining = true;
		if (ctx->hw_started)
			mod_delayed_work(ctx->dev->wq, &ctx->worker, 0);
	} else if (cmd->cmd == V4L2_DEC_CMD_START) {
		ctx->draining = false;
		ctx->eos_sent = false;
		if (ctx->hw_started)
			mod_delayed_work(ctx->dev->wq, &ctx->worker, 0);
	}

	return 0;
}

static int vdec_subscribe_event(struct v4l2_fh *fh,
				const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 2, NULL);
	case V4L2_EVENT_SOURCE_CHANGE:
		return v4l2_src_change_event_subscribe(fh, sub);
	default:
		return v4l2_ctrl_subscribe_event(fh, sub);
	}
}

static const struct v4l2_ioctl_ops vdec_ioctl_ops = {
	.vidioc_querycap = vdec_querycap,
	.vidioc_enum_fmt_vid_out = vdec_enum_fmt_out,
	.vidioc_enum_fmt_vid_cap = vdec_enum_fmt_cap,
	.vidioc_g_fmt_vid_out_mplane = vdec_g_fmt,
	.vidioc_g_fmt_vid_cap_mplane = vdec_g_fmt,
	.vidioc_try_fmt_vid_out_mplane = vdec_try_fmt_out,
	.vidioc_try_fmt_vid_cap_mplane = vdec_try_fmt_cap,
	.vidioc_s_fmt_vid_out_mplane = vdec_s_fmt_out,
	.vidioc_s_fmt_vid_cap_mplane = vdec_s_fmt_cap,
	.vidioc_enum_framesizes = vdec_enum_framesizes,
	.vidioc_g_selection = vdec_g_selection,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,

	.vidioc_try_decoder_cmd = vdec_try_decoder_cmd,
	.vidioc_decoder_cmd = vdec_decoder_cmd,
	.vidioc_subscribe_event = vdec_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

/* --------------------------------------------------------------------------
 * V4L2 File Operations
 * -------------------------------------------------------------------------- */

static int vdec_open(struct file *file)
{
	struct mso9385_vdec_dev *d = video_drvdata(file);
	struct mso9385_vdec_ctx *ctx;
	struct v4l2_ctrl *ctrl;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = d;
	INIT_DELAYED_WORK(&ctx->worker, vdec_worker);

	ctx->out_fmt = &vdec_out_fmts[0];
	ctx->cap_fmt = &vdec_cap_fmts[0];
	vdec_fill_out_pix(&ctx->out_pix, ctx->out_fmt->fourcc);
	vdec_fill_cap_pix(&ctx->cap_pix, ctx->cap_fmt->fourcc);
	ctx->compose.width = ctx->cap_pix.width;
	ctx->compose.height = ctx->cap_pix.height;

	v4l2_ctrl_handler_init(&ctx->ctrl_hdl, 1);
	ctrl = v4l2_ctrl_new_std(&ctx->ctrl_hdl, NULL,
				 V4L2_CID_MIN_BUFFERS_FOR_CAPTURE,
				 2, 16, 1, VDEC_MIN_CAP_BUFS);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	if (ctx->ctrl_hdl.error) {
		ret = ctx->ctrl_hdl.error;
		goto err_ctrl;
	}

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	ctx->fh.ctrl_handler = &ctx->ctrl_hdl;

	if (mutex_lock_interruptible(&d->dev_mutex)) {
		ret = -ERESTARTSYS;
		goto err_fh;
	}

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(d->m2m_dev, ctx, vdec_queue_init);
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

static int vdec_release(struct file *file)
{
	struct mso9385_vdec_dev *d = video_drvdata(file);
	struct mso9385_vdec_ctx *ctx = file_to_ctx(file);

	cancel_delayed_work_sync(&ctx->worker);

	mutex_lock(&d->dev_mutex);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	mutex_unlock(&d->dev_mutex);

	mutex_lock(&d->hw_mutex);
	if (d->active_ctx == ctx) {
		vdec_hw_stop(ctx);
		WRITE_ONCE(d->active_ctx, NULL);
	}
	mutex_unlock(&d->hw_mutex);

	v4l2_ctrl_handler_free(&ctx->ctrl_hdl);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations vdec_fops = {
	.owner = THIS_MODULE,
	.open = vdec_open,
	.release = vdec_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

/* --------------------------------------------------------------------------
 * Platform Driver Probe / Remove
 * -------------------------------------------------------------------------- */

static void __iomem *vdec_ioremap_byname(struct platform_device *pdev,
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

static int mso9385_vdec_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mso9385_vdec_dev *d;
	struct device_node *mem_np;
	struct resource mem_res;
	int ret;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;

	d->dev = dev;
	mutex_init(&d->dev_mutex);
	mutex_init(&d->hw_mutex);

	d->vpu_base = vdec_ioremap_byname(pdev, "vpu", true);
	if (IS_ERR(d->vpu_base))
		return PTR_ERR(d->vpu_base);

	d->hvd_base = vdec_ioremap_byname(pdev, "hvd", true);
	if (IS_ERR(d->hvd_base))
		return PTR_ERR(d->hvd_base);

	d->evd_base = vdec_ioremap_byname(pdev, "evd", true);
	if (IS_ERR(d->evd_base))
		return PTR_ERR(d->evd_base);

	d->sram_pwr_base = vdec_ioremap_byname(pdev, "sram-pwr", false);
	if (IS_ERR(d->sram_pwr_base))
		return PTR_ERR(d->sram_pwr_base);

	d->clkgen_base = vdec_ioremap_byname(pdev, "clkgen", false);
	if (IS_ERR(d->clkgen_base))
		return PTR_ERR(d->clkgen_base);

	d->chiptop_base = vdec_ioremap_byname(pdev, "chiptop", false);
	if (IS_ERR(d->chiptop_base))
		return PTR_ERR(d->chiptop_base);

	d->evd_miu_base = vdec_ioremap_byname(pdev, "evd-miu", false);
	if (IS_ERR(d->evd_miu_base))
		return PTR_ERR(d->evd_miu_base);

	/* Memory region 0: reusable CMA pool for V4L2 vb2 CAPTURE buffers */
	ret = of_reserved_mem_device_init_by_idx(dev, dev->of_node, 0);
	if (ret) {
		dev_err(dev, "failed to init CMA memory-region[0]: %d\n", ret);
		return ret;
	}

	/* Memory region 1: dedicated no-map pool for VPU FW + SHM + ES + DPB */
	mem_np = of_parse_phandle(dev->of_node, "memory-region", 1);
	if (!mem_np) {
		dev_err(dev, "missing internal pool memory-region[1]\n");
		ret = -ENODEV;
		goto err_rmem;
	}
	ret = of_address_to_resource(mem_np, 0, &mem_res);
	of_node_put(mem_np);
	if (ret) {
		dev_err(dev, "invalid internal pool resource: %d\n", ret);
		goto err_rmem;
	}

	d->pool_pa = mem_res.start;
	d->pool_size = resource_size(&mem_res);
	if (d->pool_pa < MIU0_CPU_OFFSET || d->pool_size < VDEC_MIN_POOL_SIZE) {
		dev_err(dev, "invalid VDEC pool %pa size %zu\n",
			&d->pool_pa, d->pool_size);
		ret = -EINVAL;
		goto err_rmem;
	}

	/* Ensure MIU0 write-protection does not block VPU/HVD/EVD */
	mstar_miu_unprotect_range(d->pool_pa, d->pool_pa + d->pool_size);

	d->pool_va = devm_memremap(dev, d->pool_pa, d->pool_size, MEMREMAP_WC);
	if (IS_ERR(d->pool_va)) {
		ret = PTR_ERR(d->pool_va);
		goto err_rmem;
	}

	d->fw_miu = (u32)(d->pool_pa - MIU0_CPU_OFFSET);
	d->es_miu = d->fw_miu + VDEC_ES_OFF;
	d->fb_miu = d->fw_miu + VDEC_FB_OFF;
	d->fb_size = d->pool_size - VDEC_FB_OFF;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		goto err_rmem;

	d->wq = alloc_workqueue(VDEC_NAME, WQ_UNBOUND | WQ_MEM_RECLAIM, 1);
	if (!d->wq) {
		ret = -ENOMEM;
		goto err_rmem;
	}

	d->hvd_irq = platform_get_irq_byname_optional(pdev, "hvd");
	if (d->hvd_irq > 0) {
		ret = devm_request_irq(dev, d->hvd_irq, vdec_irq_handler,
				       0, "mso9385-vdec-hvd", d);
		if (ret)
			dev_warn(dev, "HVD IRQ request failed (%d), polling only\n",
				 ret);
	}

	d->evd_irq = platform_get_irq_byname_optional(pdev, "evd");
	if (d->evd_irq > 0) {
		ret = devm_request_irq(dev, d->evd_irq, vdec_irq_handler,
				       0, "mso9385-vdec-evd", d);
		if (ret)
			dev_warn(dev, "EVD IRQ request failed (%d), polling only\n",
				 ret);
	}

	ret = v4l2_device_register(dev, &d->v4l2_dev);
	if (ret)
		goto err_wq;

	d->m2m_dev = v4l2_m2m_init(&vdec_m2m_ops);
	if (IS_ERR(d->m2m_dev)) {
		ret = PTR_ERR(d->m2m_dev);
		goto err_v4l2;
	}

	d->vfd.fops = &vdec_fops;
	d->vfd.ioctl_ops = &vdec_ioctl_ops;
	d->vfd.minor = -1;
	d->vfd.release = video_device_release_empty;
	d->vfd.lock = &d->dev_mutex;
	d->vfd.v4l2_dev = &d->v4l2_dev;
	d->vfd.vfl_dir = VFL_DIR_M2M;
	d->vfd.device_caps = V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING;
	strscpy(d->vfd.name, VDEC_NAME, sizeof(d->vfd.name));
	video_set_drvdata(&d->vfd, d);

	ret = video_register_device(&d->vfd, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_m2m;

	platform_set_drvdata(pdev, d);
	dev_info(dev, "registered /dev/video%d (pool %pa, %zu MiB, DPB %u MiB)\n",
		 d->vfd.num, &d->pool_pa, d->pool_size >> 20, d->fb_size >> 20);
	return 0;

err_m2m:
	v4l2_m2m_release(d->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&d->v4l2_dev);
err_wq:
	destroy_workqueue(d->wq);
err_rmem:
	of_reserved_mem_device_release(dev);
	return ret;
}

static void mso9385_vdec_remove(struct platform_device *pdev)
{
	struct mso9385_vdec_dev *d = platform_get_drvdata(pdev);

	video_unregister_device(&d->vfd);
	v4l2_m2m_release(d->m2m_dev);
	v4l2_device_unregister(&d->v4l2_dev);
	destroy_workqueue(d->wq);
	vfree(d->fw_cache);
	of_reserved_mem_device_release(&pdev->dev);
}

static const struct of_device_id mso9385_vdec_dt_ids[] = {
	{ .compatible = "mstar,mso9385-vdec" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mso9385_vdec_dt_ids);

static struct platform_driver mso9385_vdec_driver = {
	.probe = mso9385_vdec_probe,
	.remove = mso9385_vdec_remove,
	.driver = {
		.name = VDEC_NAME,
		.of_match_table = mso9385_vdec_dt_ids,
	},
};
module_platform_driver(mso9385_vdec_driver);

MODULE_DESCRIPTION("MStar MSO9385 VPU-R2 + HVD/EVD V4L2 Video Decoder");
MODULE_LICENSE("GPL");
