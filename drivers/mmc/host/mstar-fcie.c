// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 (C2P) FCIE5 eMMC Host Controller Driver
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/scatterlist.h>
#include <soc/mstar/miu.h>

/* FCIE5 registers (16-bit registers at 32-bit RIU stride, base 0x1f222600) */
#define FCIE_MIE_EVENT			0x000
#define  BIT_DMA_END			BIT(0)
#define  BIT_SD_CMD_END			BIT(1)
#define  BIT_ERR_STS			BIT(2)
#define  BIT_SD_DATA_END		BIT(3)
#define  BIT_BUSY_END_INT		BIT(4)
#define  BIT_ALL_CARD_INT_EVENTS	(BIT_DMA_END | BIT_SD_CMD_END | \
					 BIT_ERR_STS | BIT_BUSY_END_INT)

#define FCIE_MIE_INT_EN			0x004
#define FCIE_MMA_PRI_REG		0x008
#define  BIT_MIU_SEL_MASK		GENMASK(3, 2)
#define  BIT_MIU_SEL_MIU0		(0 << 2)
#define  BIT_MIU_SEL_MIU1		(1 << 2)

#define FCIE_MIU_DMA_ADDR_15_0		0x00c
#define FCIE_MIU_DMA_ADDR_31_16		0x010
#define FCIE_MIU_DMA_LEN_15_0		0x014
#define FCIE_MIU_DMA_LEN_31_16		0x018

#define FCIE_MIE_FUNC_CTL		0x01c
#define  BIT_EMMC_ACTIVE		BIT(1)
#define  BIT_EMMC_EN			BIT(12)

#define FCIE_JOB_BL_CNT			0x020
#define FCIE_BLK_SIZE			0x024
#define FCIE_CMD_RSP_SIZE		0x028
#define  CMD_SIZE_SHIFT			8
#define  RSP_SIZE_MASK			GENMASK(5, 0)

#define FCIE_SD_MODE			0x02c
#define  BIT_SD_CLK_EN			BIT(0)
#define  BIT_SD_DATA_WIDTH_1		(0 << 1)
#define  BIT_SD_DATA_WIDTH_4		(1 << 1)
#define  BIT_SD_DATA_WIDTH_8		(2 << 1)
#define  BIT_SD_DATA_WIDTH_MASK		GENMASK(2, 1)
#define  BIT_SD_CS_EN			BIT(4)

#define FCIE_SD_CTRL			0x030
#define  BIT_SD_RSPR2_EN		BIT(0)
#define  BIT_SD_RSP_EN			BIT(1)
#define  BIT_SD_CMD_EN			BIT(2)
#define  BIT_SD_DTRX_EN			BIT(3)
#define  BIT_SD_DAT_DIR_W		BIT(4)
#define  BIT_ADMA_EN			BIT(5)
#define  BIT_JOB_START			BIT(6)
#define  BIT_CHK_CMD			BIT(7)
#define  BIT_BUSY_DET_ON		BIT(8)
#define  BIT_ERR_DET_ON			BIT(9)

#define FCIE_SD_STATUS			0x034
#define  BIT_DAT_RD_CERR		BIT(0)
#define  BIT_DAT_WR_CERR		BIT(1)
#define  BIT_DAT_WR_TOUT		BIT(2)
#define  BIT_SD_NORSP			BIT(3)
#define  BIT_SD_CMDRSP_CERR		BIT(4)
#define  BIT_DAT_RD_TOUT		BIT(5)
#define  BIT_SD_R_CRCERR		(BIT_DAT_RD_CERR | BIT_DAT_RD_TOUT)
#define  BIT_SD_W_FAIL			(BIT_DAT_WR_CERR | BIT_DAT_WR_TOUT)
#define  BIT_SD_CARD_D0			BIT(8)

#define FCIE_DDR_MODE			0x03c
#define  BIT_DDR_MODE_CLEAR_MASK	0x0a7f
#define  BIT_BYPASS_MODE_EN		0xe400

#define FCIE_RD_SBIT_TIMER		0x05c
#define FCIE_WR_SBIT_TIMER		0x060
#define FCIE_CMDFIFO_BASE		0x080
#define FCIE_RST			0x0fc
#define  BIT_FCIE_SOFT_RST_N		BIT(0)
#define  BIT_RST_STS_MASK		GENMASK(3, 1)

/* MSO9385 MIU physical-to-bus address offsets */
#define MSTAR_MIU0_BUS_BASE		0x20000000ULL
#define MSTAR_MIU1_BUS_BASE		0xc0000000ULL

#define MSTAR_FCIE_MAX_BLK_COUNT	128
#define MSTAR_FCIE_BOUNCE_SIZE		(MSTAR_FCIE_MAX_BLK_COUNT * 512)
#define MSTAR_FCIE_TIMEOUT_MS		2000

struct mstar_fcie_host {
	struct mmc_host *mmc;
	struct device *dev;
	void __iomem *base;
	void __iomem *clkgen;
	void __iomem *emmc_pll;
	void __iomem *chiptop;
	int irq;

	struct completion done;
	u16 mie_event;
	u16 sd_mode;

	void *bounce_buf;
	dma_addr_t bounce_dma;
};

static inline u16 fcie_read(struct mstar_fcie_host *host, u32 reg)
{
	return readw(host->base + reg);
}

static inline void fcie_write(struct mstar_fcie_host *host, u32 reg, u16 val)
{
	writew(val, host->base + reg);
}

static void fcie_clear_events(struct mstar_fcie_host *host)
{
	u16 ev = fcie_read(host, FCIE_MIE_EVENT);

	if (ev)
		fcie_write(host, FCIE_MIE_EVENT, ev);
	fcie_write(host, FCIE_SD_STATUS, 0x007f);
}

static void fcie_pads_switch_bypass(struct mstar_fcie_host *host)
{
	u16 val;

	/* Route eMMC pads to FCIE5 in CHIPTOP */
	if (host->chiptop) {
		val = readw(host->chiptop + 0x020);
		val = (val & ~0x03f0) | 0x0001;
		writew(val, host->chiptop + 0x020);

		val = readw(host->chiptop + 0x140);
		writew(val & ~0x8000, host->chiptop + 0x140);
	}

	/* Clear HS200/HS400/DDR macro modes in FCIE5 and switch to BYPASS SDR */
	val = fcie_read(host, FCIE_DDR_MODE);
	val = (val & BIT_DDR_MODE_CLEAR_MASK) | BIT_BYPASS_MODE_EN;
	fcie_write(host, FCIE_DDR_MODE, val);

	/* Clear MBoot's EMMC_PLL macro configuration and select BYPASS pads */
	if (host->emmc_pll) {
		writew(readw(host->emmc_pll + 0x080) & ~0x0600, host->emmc_pll + 0x080);
		writew((readw(host->emmc_pll + 0x068) & ~0x0430) | 0x0400,
		       host->emmc_pll + 0x068);
		writew(readw(host->emmc_pll + 0x070) & ~0x0300, host->emmc_pll + 0x070);
		writew(readw(host->emmc_pll + 0x18c) & ~0x0001, host->emmc_pll + 0x18c);
		writew(readw(host->emmc_pll + 0x1a0) & ~0x0003, host->emmc_pll + 0x1a0);
		writew(readw(host->emmc_pll + 0x1a4) & ~0x00f8, host->emmc_pll + 0x1a4);
		writew(readw(host->emmc_pll + 0x1a8) & ~0x0003, host->emmc_pll + 0x1a8);
		writew(0x0000, host->emmc_pll + 0x1ac);
		writew(readw(host->emmc_pll + 0x1b4) & ~0x0001, host->emmc_pll + 0x1b4);
		writew(readw(host->emmc_pll + 0x1c0) & ~0x0d00, host->emmc_pll + 0x1c0);
		writew(0xffff, host->emmc_pll + 0x1c4);
		writew(0xffff, host->emmc_pll + 0x1cc);
		writew(readw(host->emmc_pll + 0x1fc) & ~0x010e, host->emmc_pll + 0x1fc);
		writew((readw(host->emmc_pll + 0x1bc) & ~0x0003) | 0x0003,
		       host->emmc_pll + 0x1bc);
	}
}

static int fcie_reset_ip(struct mstar_fcie_host *host)
{
	u16 val;
	int ret;

	fcie_write(host, FCIE_SD_CTRL, 0);
	fcie_write(host, FCIE_MIE_INT_EN, 0);
	fcie_write(host, FCIE_MIE_FUNC_CTL, BIT_EMMC_EN | BIT_EMMC_ACTIVE);

	/* Assert active-low reset */
	val = fcie_read(host, FCIE_RST) & ~BIT_FCIE_SOFT_RST_N;
	fcie_write(host, FCIE_RST, val);

	ret = readw_poll_timeout_atomic(host->base + FCIE_RST, val,
					(val & BIT_RST_STS_MASK) == BIT_RST_STS_MASK,
					1, 5000);
	if (ret)
		dev_warn(host->dev, "FCIE reset assert timeout (0x%04x)\n", val);

	/* De-assert active-low reset */
	val = fcie_read(host, FCIE_RST) | BIT_FCIE_SOFT_RST_N;
	fcie_write(host, FCIE_RST, val);

	ret = readw_poll_timeout_atomic(host->base + FCIE_RST, val,
					(val & BIT_RST_STS_MASK) == 0,
					1, 5000);
	if (ret) {
		dev_err(host->dev, "FCIE reset release timeout (0x%04x)\n", val);
		return ret;
	}

	fcie_write(host, FCIE_MIE_FUNC_CTL, BIT_EMMC_EN | BIT_EMMC_ACTIVE);
	fcie_write(host, FCIE_CMD_RSP_SIZE, (5 << CMD_SIZE_SHIFT));
	fcie_write(host, FCIE_BLK_SIZE, 512);
	fcie_write(host, FCIE_RD_SBIT_TIMER, 0x805c);
	fcie_write(host, FCIE_WR_SBIT_TIMER, 0x805c);
	fcie_pads_switch_bypass(host);
	fcie_clear_events(host);

	return 0;
}

static int fcie_wait_d0_high(struct mstar_fcie_host *host, unsigned int timeout_us)
{
	u16 sts;

	return readw_poll_timeout(host->base + FCIE_SD_STATUS, sts,
				  (sts & BIT_SD_CARD_D0), 10, timeout_us);
}

static u32 fcie_translate_dma_addr(struct mstar_fcie_host *host, dma_addr_t dma_addr)
{
	u16 pri = fcie_read(host, FCIE_MMA_PRI_REG) & ~BIT_MIU_SEL_MASK;
	u64 miu_addr;

	if (dma_addr >= MSTAR_MIU1_BUS_BASE) {
		pri |= BIT_MIU_SEL_MIU1;
		miu_addr = dma_addr - MSTAR_MIU1_BUS_BASE;
	} else {
		pri |= BIT_MIU_SEL_MIU0;
		miu_addr = dma_addr - MSTAR_MIU0_BUS_BASE;
	}

	fcie_write(host, FCIE_MMA_PRI_REG, pri);
	return (u32)miu_addr;
}

static irqreturn_t mstar_fcie_irq(int irq, void *dev_id)
{
	struct mstar_fcie_host *host = dev_id;
	u16 ev, en;

	ev = fcie_read(host, FCIE_MIE_EVENT);
	en = fcie_read(host, FCIE_MIE_INT_EN);
	if (!(ev & en))
		return IRQ_NONE;

	host->mie_event |= ev;
	fcie_write(host, FCIE_MIE_EVENT, ev);
	fcie_write(host, FCIE_MIE_INT_EN, 0);
	complete(&host->done);

	return IRQ_HANDLED;
}

static int fcie_wait_event(struct mstar_fcie_host *host, u16 wait_mask)
{
	unsigned long left;

	left = wait_for_completion_timeout(&host->done,
					   msecs_to_jiffies(MSTAR_FCIE_TIMEOUT_MS));
	if (!left) {
		u16 ev = fcie_read(host, FCIE_MIE_EVENT);

		fcie_write(host, FCIE_MIE_INT_EN, 0);
		if (ev & wait_mask) {
			host->mie_event |= ev;
			fcie_write(host, FCIE_MIE_EVENT, ev);
			return 0;
		}
		dev_err(host->dev, "event timeout wait=0x%04x ev=0x%04x sts=0x%04x\n",
			wait_mask, ev, fcie_read(host, FCIE_SD_STATUS));
		fcie_reset_ip(host);
		return -ETIMEDOUT;
	}

	return 0;
}

static void fcie_read_response(struct mstar_fcie_host *host, struct mmc_command *cmd)
{
	u8 buf[16];
	int i;

	if (!(cmd->flags & MMC_RSP_PRESENT))
		return;

	for (i = 0; i < 8; i++) {
		u16 w = fcie_read(host, FCIE_CMDFIFO_BASE + i * 4);

		buf[i * 2] = w & 0xff;
		buf[i * 2 + 1] = (w >> 8) & 0xff;
	}

	if (cmd->flags & MMC_RSP_136) {
		/* R2 response: 128-bit CID/CSD payload starts at byte 1 */
		cmd->resp[0] = (buf[1] << 24) | (buf[2] << 16) | (buf[3] << 8) | buf[4];
		cmd->resp[1] = (buf[5] << 24) | (buf[6] << 16) | (buf[7] << 8) | buf[8];
		cmd->resp[2] = (buf[9] << 24) | (buf[10] << 16) | (buf[11] << 8) | buf[12];
		cmd->resp[3] = (buf[13] << 24) | (buf[14] << 16) | (buf[15] << 8);
	} else {
		cmd->resp[0] = (buf[1] << 24) | (buf[2] << 16) | (buf[3] << 8) | buf[4];
	}
}

static void fcie_set_clock(struct mstar_fcie_host *host, unsigned int clock)
{
	u16 reg;

	/* Disable card clock while switching divider */
	host->sd_mode &= ~BIT_SD_CLK_EN;
	fcie_write(host, FCIE_SD_MODE, host->sd_mode);

	if (!clock)
		return;

	if (host->clkgen) {
		u16 sel;

		/*
		 * CLKGEN0 FCIE clock mux @ 0x1f201790 (bits [5:2] = mux << 2,
		 * bit 6 = clock enable):
		 *   0x0d (0x34) = 300 kHz, 0x00 (0x00) = 12 MHz,
		 *   0x01 (0x04) = 20 MHz,  0x0e (0x38) = 24 MHz,
		 *   0x02 (0x08) = 32 MHz,  0x04 (0x10) = 40 MHz,
		 *   0x0f (0x3c) = 48 MHz.
		 */
		if (clock <= 400000)
			sel = 0x0d << 2;
		else if (clock <= 12000000)
			sel = 0x00 << 2;
		else if (clock <= 20000000)
			sel = 0x01 << 2;
		else if (clock <= 26000000)
			sel = 0x0e << 2;
		else if (clock <= 32000000)
			sel = 0x02 << 2;
		else if (clock <= 40000000)
			sel = 0x04 << 2;
		else
			sel = 0x0f << 2;

		reg = readw(host->clkgen);
		reg &= ~BIT(6);
		writew(reg, host->clkgen);
		udelay(5);

		reg = (reg & ~0x003f) | sel;
		writew(reg, host->clkgen);
		reg |= BIT(6);
		writew(reg, host->clkgen);
	}

	fcie_write(host, FCIE_RD_SBIT_TIMER, 0x805c);
	fcie_write(host, FCIE_WR_SBIT_TIMER, 0x805c);
	host->sd_mode |= BIT_SD_CLK_EN;
	fcie_write(host, FCIE_SD_MODE, host->sd_mode);
}

static void mstar_fcie_set_ios(struct mmc_host *mmc, struct mmc_ios *ios)
{
	struct mstar_fcie_host *host = mmc_priv(mmc);

	host->sd_mode &= ~BIT_SD_DATA_WIDTH_MASK;
	switch (ios->bus_width) {
	case MMC_BUS_WIDTH_8:
		host->sd_mode |= BIT_SD_DATA_WIDTH_8;
		break;
	case MMC_BUS_WIDTH_4:
		host->sd_mode |= BIT_SD_DATA_WIDTH_4;
		break;
	default:
		host->sd_mode |= BIT_SD_DATA_WIDTH_1;
		break;
	}

	fcie_write(host, FCIE_SD_MODE, host->sd_mode);
	fcie_set_clock(host, ios->clock);
}

static int fcie_exec_cmd(struct mstar_fcie_host *host, struct mmc_command *cmd,
			 struct mmc_data *data)
{
	u16 sd_ctrl = BIT_SD_CMD_EN;
	u16 int_mask = BIT_SD_CMD_END;
	u16 rsp_len = 0;
	u16 sts;
	u32 total_bytes = 0;
	u32 miu_addr = 0;
	int ret;

	if (cmd->opcode != MMC_STOP_TRANSMISSION) {
		ret = fcie_wait_d0_high(host, 500000);
		if (ret) {
			cmd->error = -ETIMEDOUT;
			return ret;
		}
	}

	if (cmd->flags & MMC_RSP_PRESENT) {
		sd_ctrl |= BIT_SD_RSP_EN;
		if (cmd->flags & MMC_RSP_136) {
			sd_ctrl |= BIT_SD_RSPR2_EN;
			rsp_len = 16;
		} else {
			rsp_len = 5;
		}
	}

	/* Load 40-bit command packet into CMDFIFO (little-endian 16-bit words) */
	fcie_write(host, FCIE_CMD_RSP_SIZE, (5 << CMD_SIZE_SHIFT) | rsp_len);
	fcie_write(host, FCIE_SD_MODE, host->sd_mode | BIT_SD_CLK_EN);
	fcie_write(host, FCIE_CMDFIFO_BASE + 0,
		   (0x40 | (cmd->opcode & 0x3f)) | (((cmd->arg >> 24) & 0xff) << 8));
	fcie_write(host, FCIE_CMDFIFO_BASE + 4,
		   ((cmd->arg >> 16) & 0xff) | (((cmd->arg >> 8) & 0xff) << 8));
	fcie_write(host, FCIE_CMDFIFO_BASE + 8, cmd->arg & 0xff);

	if (data) {
		total_bytes = data->blksz * data->blocks;
		if (total_bytes > MSTAR_FCIE_BOUNCE_SIZE) {
			data->error = -EINVAL;
			return -EINVAL;
		}

		if (data->flags & MMC_DATA_WRITE) {
			sg_copy_to_buffer(data->sg, data->sg_len,
					  host->bounce_buf, total_bytes);
			dma_wmb();
			(void)READ_ONCE(*(volatile u32 *)(host->bounce_buf +
							  ((total_bytes - 1) & ~3U)));
			mstar_flush_miu_pipe();
		} else {
			sd_ctrl |= BIT_SD_DTRX_EN | BIT_ERR_DET_ON;
			int_mask = BIT_DMA_END | BIT_ERR_STS;
		}

		miu_addr = fcie_translate_dma_addr(host, host->bounce_dma);
		fcie_write(host, FCIE_JOB_BL_CNT, data->blocks);
		fcie_write(host, FCIE_BLK_SIZE, data->blksz);
		fcie_write(host, FCIE_MIU_DMA_ADDR_15_0, miu_addr & 0xffff);
		fcie_write(host, FCIE_MIU_DMA_ADDR_31_16, (miu_addr >> 16) & 0xffff);
		fcie_write(host, FCIE_MIU_DMA_LEN_15_0, total_bytes & 0xffff);
		fcie_write(host, FCIE_MIU_DMA_LEN_31_16, (total_bytes >> 16) & 0xffff);
	}

	reinit_completion(&host->done);
	host->mie_event = 0;
	fcie_clear_events(host);
	fcie_write(host, FCIE_MIE_INT_EN, int_mask);
	fcie_write(host, FCIE_SD_CTRL, sd_ctrl);
	fcie_write(host, FCIE_SD_CTRL, sd_ctrl | BIT_JOB_START);

	ret = fcie_wait_event(host, int_mask);
	if (ret) {
		cmd->error = ret;
		if (data)
			data->error = ret;
		return ret;
	}

	sts = fcie_read(host, FCIE_SD_STATUS);
	if ((cmd->flags & MMC_RSP_PRESENT) && (sts & BIT_SD_NORSP)) {
		cmd->error = -ETIMEDOUT;
		return cmd->error;
	}
	if ((cmd->flags & MMC_RSP_CRC) && (sts & BIT_SD_CMDRSP_CERR)) {
		cmd->error = -EILSEQ;
		return cmd->error;
	}

	fcie_read_response(host, cmd);

	if (data && (data->flags & MMC_DATA_WRITE)) {
		u16 wctrl = BIT_SD_DTRX_EN | BIT_SD_DAT_DIR_W | BIT_ERR_DET_ON;

		ret = fcie_wait_d0_high(host, 500000);
		if (ret) {
			data->error = -ETIMEDOUT;
			return data->error;
		}

		reinit_completion(&host->done);
		host->mie_event = 0;
		fcie_clear_events(host);
		fcie_write(host, FCIE_MIE_INT_EN, BIT_DMA_END | BIT_ERR_STS);
		fcie_write(host, FCIE_SD_CTRL, wctrl);
		fcie_write(host, FCIE_SD_CTRL, wctrl | BIT_JOB_START);

		ret = fcie_wait_event(host, BIT_DMA_END | BIT_ERR_STS);
		if (ret) {
			data->error = ret;
			return ret;
		}

		sts = fcie_read(host, FCIE_SD_STATUS);
	}

	if (data) {
		if (sts & (BIT_DAT_RD_TOUT | BIT_DAT_WR_TOUT)) {
			data->error = -ETIMEDOUT;
			return data->error;
		}
		if (sts & (BIT_DAT_RD_CERR | BIT_DAT_WR_CERR)) {
			data->error = -EILSEQ;
			return data->error;
		}

		if (data->flags & MMC_DATA_READ) {
			sg_copy_from_buffer(data->sg, data->sg_len,
					    host->bounce_buf, total_bytes);
		} else {
			ret = fcie_wait_d0_high(host, 1000000);
			if (ret) {
				data->error = ret;
				return ret;
			}
		}
		data->bytes_xfered = total_bytes;
	}

	if (cmd->flags & MMC_RSP_BUSY) {
		ret = fcie_wait_d0_high(host, 1000000);
		if (ret)
			cmd->error = ret;
	}

	return cmd->error;
}

static void mstar_fcie_request(struct mmc_host *mmc, struct mmc_request *mrq)
{
	struct mstar_fcie_host *host = mmc_priv(mmc);

	if (mrq->sbc) {
		if (fcie_exec_cmd(host, mrq->sbc, NULL))
			goto out;
	}

	fcie_exec_cmd(host, mrq->cmd, mrq->data);

	if (mrq->stop)
		fcie_exec_cmd(host, mrq->stop, NULL);

out:
	mmc_request_done(mmc, mrq);
}

static int mstar_fcie_card_busy(struct mmc_host *mmc)
{
	struct mstar_fcie_host *host = mmc_priv(mmc);

	return !(fcie_read(host, FCIE_SD_STATUS) & BIT_SD_CARD_D0);
}

static const struct mmc_host_ops mstar_fcie_ops = {
	.request = mstar_fcie_request,
	.set_ios = mstar_fcie_set_ios,
	.card_busy = mstar_fcie_card_busy,
};

static int mstar_fcie_probe(struct platform_device *pdev)
{
	struct mstar_fcie_host *host;
	struct mmc_host *mmc;
	struct resource *res;
	int ret;

	mmc = devm_mmc_alloc_host(&pdev->dev, sizeof(*host));
	if (!mmc)
		return -ENOMEM;

	host = mmc_priv(mmc);
	host->mmc = mmc;
	host->dev = &pdev->dev;
	init_completion(&host->done);

	host->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(host->base))
		return PTR_ERR(host->base);

	/* Optional CLKGEN0 FCIE clock register (0x1f201790) */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (res) {
		host->clkgen = devm_ioremap(&pdev->dev, res->start,
					    resource_size(res));
		if (!host->clkgen)
			return -ENOMEM;
	}

	/* Optional EMMC_PLL block (0x1f247e00) */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
	if (res) {
		host->emmc_pll = devm_ioremap(&pdev->dev, res->start,
					      resource_size(res));
		if (!host->emmc_pll)
			return -ENOMEM;
	}

	/* Optional CHIPTOP block (0x1f203c00) */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 3);
	if (res) {
		host->chiptop = devm_ioremap(&pdev->dev, res->start,
					     resource_size(res));
		if (!host->chiptop)
			return -ENOMEM;
	}

	host->irq = platform_get_irq(pdev, 0);
	if (host->irq < 0)
		return host->irq;

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	host->bounce_buf = dmam_alloc_coherent(&pdev->dev,
					       MSTAR_FCIE_BOUNCE_SIZE,
					       &host->bounce_dma, GFP_KERNEL);
	if (!host->bounce_buf)
		return -ENOMEM;

	ret = fcie_reset_ip(host);
	if (ret)
		return ret;

	ret = devm_request_irq(&pdev->dev, host->irq, mstar_fcie_irq, 0,
			       dev_name(&pdev->dev), host);
	if (ret)
		return ret;

	mmc->ops = &mstar_fcie_ops;
	mmc->f_min = 300000;
	mmc->f_max = 48000000;
	mmc->ocr_avail = MMC_VDD_32_33 | MMC_VDD_33_34 | MMC_VDD_165_195;
	mmc->caps = MMC_CAP_4_BIT_DATA | MMC_CAP_8_BIT_DATA |
		    MMC_CAP_MMC_HIGHSPEED | MMC_CAP_NONREMOVABLE;
	mmc->caps2 = MMC_CAP2_NO_SD | MMC_CAP2_NO_SDIO;
	mmc->max_segs = 16;
	mmc->max_blk_size = 512;
	mmc->max_blk_count = MSTAR_FCIE_MAX_BLK_COUNT;
	mmc->max_req_size = MSTAR_FCIE_BOUNCE_SIZE;
	mmc->max_seg_size = MSTAR_FCIE_BOUNCE_SIZE;

	ret = mmc_of_parse(mmc);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, host);

	ret = mmc_add_host(mmc);
	if (ret)
		return ret;

	dev_info(&pdev->dev, "MStar FCIE5 eMMC host initialized (irq %d)\n",
		 host->irq);
	return 0;
}

static void mstar_fcie_remove(struct platform_device *pdev)
{
	struct mstar_fcie_host *host = platform_get_drvdata(pdev);

	mmc_remove_host(host->mmc);
}

static const struct of_device_id mstar_fcie_of_match[] = {
	{ .compatible = "mstar,mso9385-fcie" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mstar_fcie_of_match);

static struct platform_driver mstar_fcie_driver = {
	.driver = {
		.name = "mstar-fcie",
		.of_match_table = mstar_fcie_of_match,
	},
	.probe = mstar_fcie_probe,
	.remove = mstar_fcie_remove,
};
module_platform_driver(mstar_fcie_driver);

MODULE_DESCRIPTION("MStar MSO9385 FCIE5 eMMC host driver");
MODULE_LICENSE("GPL");
