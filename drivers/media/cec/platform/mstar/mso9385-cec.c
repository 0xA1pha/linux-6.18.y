// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar / MediaTek MSO9385 (C2P) HDMI CEC platform driver
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/seq_file.h>
#include <linux/string.h>
#include <linux/timer.h>

#include <media/cec.h>
#include <media/cec-notifier.h>

/* PM_CEC bank (0x1100, physical 0x1f002200) byte offsets */
#define CEC_TX_CTRL0		0x000	/* message length - 1; write starts TX */
#define CEC_TX_CTRL1		0x001	/* [2:0]: hardware retry count */
#define CEC_CTRL0		0x004	/* BIT(7): CEC enable */
#define  CEC_CTRL0_EN		BIT(7)
#define CEC_FREE_TIME		0x005	/* CEC signal free-time timing (0x63) */
#define CEC_LOG_ADDR		0x008	/* [7:4]: logical addr, [3:0]: 0x7 */
#define CEC_CLK_DIV_INT		0x009	/* XTAL / 100 kHz integer divider */
#define CEC_CLK_DIV_FRAC	0x00c	/* [3:0]: fractional clock divider */
#define CEC_PWR_CTRL		0x00d	/* BIT(4): power-down / wakeup mode */
#define  CEC_PWR_PD		BIT(4)
#define CEC_RX_LEN		0x010	/* [4:0]: received byte count - 1 */
#define CEC_BUS_IDLE		0x014	/* 1 = CEC line idle */
#define CEC_TX_BUSY		0x015	/* 0 = TX engine idle */
#define CEC_RX_CLEAR		0x044	/* write 0xff to release RX FIFO */
#define CEC_IRQ_STAT		0x045	/* interrupt status bits */
#define  CEC_IRQ_RX_DONE	BIT(0)
#define  CEC_IRQ_TX_OK		BIT(1)
#define  CEC_IRQ_TX_RETRY_FAIL	BIT(2)
#define  CEC_IRQ_TX_ARB_LOST	BIT(3)
#define  CEC_IRQ_TX_MASK	(CEC_IRQ_TX_OK | CEC_IRQ_TX_RETRY_FAIL | CEC_IRQ_TX_ARB_LOST)
/* The vendor HAL clears bits 0 and 4 together after reading a frame. */
#define  CEC_IRQ_RX_CLEAR_MASK	(CEC_IRQ_RX_DONE | BIT(4))
#define  CEC_IRQ_ALL		(CEC_IRQ_RX_CLEAR_MASK | CEC_IRQ_TX_MASK)
#define CEC_IRQ_CLR		0x049	/* pulse bits high then 0x00 to ack */
#define CEC_IRQ_MASK		0x04c	/* 1 = masked */
#define  CEC_IRQ_MASK_ALL	0x1f
#define  CEC_IRQ_MASK_RX_TX	0x10	/* unmask BIT(0..3) */
#define CEC_MISC_50		0x050
#define CEC_MISC_C0		0x0c0

/* RIU byte-packed TX/RX 16-byte message buffers (2 bytes per 32-bit slot) */
#define CEC_TX_BUF(i)		(0x060 + (((i) >> 1) << 2) + ((i) & 1))
#define CEC_RX_BUF(i)		(0x080 + (((i) >> 1) << 2) + ((i) & 1))

/* Sample the latched status as a fallback for a missed TX interrupt. */
#define CEC_TX_POLL_MS		20

enum mso9385_tx_state {
	TX_IDLE,
	TX_WAIT_IDLE,
	TX_ACTIVE,
	TX_REPORTING,
	TX_DRAINING,
};

struct mso9385_cec {
	void __iomem *regs;
	struct clk *clk;
	struct cec_adapter *adap;
	struct timer_list tx_poll;
	struct mutex lock;

	int irq;
	unsigned long clk_rate;
	bool enabled;
	u8 log_addr;

	enum mso9385_tx_state tx_state;
	unsigned long tx_deadline;
	u8 deferred_len;
	u8 deferred_msg[CEC_MAX_MSG_SIZE];
};

static void mso9385_cec_clear_irq(struct mso9385_cec *cec, u8 mask)
{
	writeb(mask, cec->regs + CEC_IRQ_CLR);
	writeb(0x00, cec->regs + CEC_IRQ_CLR);
}

static void mso9385_cec_program_clock(struct mso9385_cec *cec)
{
	unsigned long rate = cec->clk_rate ? cec->clk_rate : 12000000UL;
	u32 div_int = rate / 100000UL;
	u32 rem = rate % 100000UL;
	u8 div_frac = (u8)((rem * 16UL + 50000UL) / 100000UL) & 0x0f;
	u8 reg;

	writeb((u8)div_int, cec->regs + CEC_CLK_DIV_INT);
	reg = readb(cec->regs + CEC_CLK_DIV_FRAC) & 0xf0;
	writeb(reg | div_frac, cec->regs + CEC_CLK_DIV_FRAC);
}

static void mso9385_cec_tx_poll(struct timer_list *timer)
{
	struct mso9385_cec *cec = timer_container_of(cec, timer, tx_poll);

	/* One consumer for RX, TX IRQs and TX fallback polling. */
	irq_wake_thread(cec->irq, cec);
}

static void mso9385_cec_cancel_tx(struct mso9385_cec *cec)
{
	/* The core holds adap->lock: never wait here for a CEC callback. */
	if (cec->tx_state == TX_REPORTING || cec->tx_state == TX_DRAINING)
		cec->tx_state = TX_DRAINING;
	else
		cec->tx_state = TX_IDLE;
	timer_delete(&cec->tx_poll);
}

static void mso9385_cec_hw_enable(struct mso9385_cec *cec, u8 la)
{
	u8 val;

	writeb(CEC_IRQ_MASK_ALL, cec->regs + CEC_IRQ_MASK);
	mso9385_cec_clear_irq(cec, CEC_IRQ_ALL);
	writeb(0x08, cec->regs + CEC_MISC_C0);
	writeb(0x01, cec->regs + CEC_MISC_50);

	val = readb(cec->regs + CEC_PWR_CTRL) & ~CEC_PWR_PD;
	writeb(val, cec->regs + CEC_PWR_CTRL);

	/* The HAL exposes a terminal cause, not per-attempt counters. */
	writeb(0x10, cec->regs + CEC_TX_CTRL1);
	writeb(CEC_CTRL0_EN, cec->regs + CEC_CTRL0);
	/* mhal_CEC_Init uses fixed timing; no per-message field is known. */
	writeb(0x63, cec->regs + CEC_FREE_TIME);
	writeb(((la & 0x0f) << 4) | 0x07, cec->regs + CEC_LOG_ADDR);
	mso9385_cec_program_clock(cec);

	mso9385_cec_clear_irq(cec, CEC_IRQ_ALL);
	writeb(0xff, cec->regs + CEC_RX_CLEAR);
	writeb(CEC_IRQ_MASK_RX_TX, cec->regs + CEC_IRQ_MASK);
}

static int mso9385_cec_adap_enable(struct cec_adapter *adap, bool enable)
{
	struct mso9385_cec *cec = cec_get_drvdata(adap);

	guard(mutex)(&cec->lock);
	if (!enable) {
		cec->enabled = false;
		cec->log_addr = CEC_LOG_ADDR_UNREGISTERED;
		mso9385_cec_cancel_tx(cec);
		writeb(CEC_IRQ_MASK_ALL, cec->regs + CEC_IRQ_MASK);
		writeb(0x00, cec->regs + CEC_CTRL0);
		mso9385_cec_clear_irq(cec, CEC_IRQ_ALL);
		return 0;
	}

	cec->log_addr = CEC_LOG_ADDR_UNREGISTERED;
	mso9385_cec_hw_enable(cec, cec->log_addr);
	cec->enabled = true;

	return 0;
}

static int mso9385_cec_adap_log_addr(struct cec_adapter *adap, u8 logical_addr)
{
	struct mso9385_cec *cec = cec_get_drvdata(adap);
	u8 la = (logical_addr == CEC_LOG_ADDR_INVALID) ?
		CEC_LOG_ADDR_UNREGISTERED : (logical_addr & 0x0f);
	u8 reg;

	guard(mutex)(&cec->lock);
	cec->log_addr = la;
	reg = readb(cec->regs + CEC_LOG_ADDR) & 0x0f;
	writeb((la << 4) | reg, cec->regs + CEC_LOG_ADDR);

	return 0;
}

static void mso9385_cec_adap_unconfigured(struct cec_adapter *adap)
{
	struct mso9385_cec *cec = cec_get_drvdata(adap);

	guard(mutex)(&cec->lock);
	mso9385_cec_cancel_tx(cec);
}

static bool mso9385_cec_start_tx(struct mso9385_cec *cec, const u8 *msg, u8 len)
{
	unsigned int i;

	if (readb(cec->regs + CEC_BUS_IDLE) != 1 ||
	    readb(cec->regs + CEC_TX_BUSY) != 0)
		return false;

	mso9385_cec_clear_irq(cec, CEC_IRQ_TX_MASK);
	for (i = 0; i < len; i++)
		writeb(msg[i], cec->regs + CEC_TX_BUF(i));
	writeb(len - 1, cec->regs + CEC_TX_CTRL0);
	cec->tx_state = TX_ACTIVE;
	return true;
}

static int mso9385_cec_adap_transmit(struct cec_adapter *adap, u8 attempts,
				     u32 signal_free_time, struct cec_msg *msg)
{
	struct mso9385_cec *cec = cec_get_drvdata(adap);

	if (!msg->len || msg->len > CEC_MAX_MSG_SIZE)
		return -EINVAL;

	guard(mutex)(&cec->lock);
	if (!cec->enabled)
		return -ENODEV;
	/* A completion racing a core cancellation has no transaction ID. */
	if (cec->tx_state == TX_DRAINING ||
	    (cec->tx_state == TX_REPORTING &&
	     time_after_eq(jiffies, cec->tx_deadline)))
		return -EBUSY;

	cec->tx_deadline = jiffies + msecs_to_jiffies(adap->xfer_timeout_ms);
	if (!mso9385_cec_start_tx(cec, msg->msg, msg->len)) {
		/* A busy wire is not a failed poll or an aborted transfer. */
		memcpy(cec->deferred_msg, msg->msg, msg->len);
		cec->deferred_len = msg->len;
		cec->tx_state = TX_WAIT_IDLE;
	}
	mod_timer(&cec->tx_poll, jiffies + msecs_to_jiffies(CEC_TX_POLL_MS));

	return 0;
}

static void mso9385_cec_adap_status(struct cec_adapter *adap,
				    struct seq_file *file)
{
	struct mso9385_cec *cec = cec_get_drvdata(adap);

	seq_printf(file, "ctrl0=0x%02x log_addr=0x%02x clk_div=0x%02x.%x\n",
		   readb(cec->regs + CEC_CTRL0),
		   readb(cec->regs + CEC_LOG_ADDR),
		   readb(cec->regs + CEC_CLK_DIV_INT),
		   readb(cec->regs + CEC_CLK_DIV_FRAC) & 0x0f);
	seq_printf(file, "bus_idle=%u tx_busy=%u irq_stat=0x%02x irq_mask=0x%02x\n",
		   readb(cec->regs + CEC_BUS_IDLE),
		   readb(cec->regs + CEC_TX_BUSY),
		   readb(cec->regs + CEC_IRQ_STAT),
		   readb(cec->regs + CEC_IRQ_MASK));
}

static irqreturn_t mso9385_cec_irq_thread(int irq, void *priv)
{
	struct mso9385_cec *cec = priv;
	struct cec_msg rx = {};
	u8 stat, tx_status = 0;
	unsigned int i;

	mutex_lock(&cec->lock);
	if (!cec->enabled) {
		mutex_unlock(&cec->lock);
		return IRQ_NONE;
	}

	stat = readb(cec->regs + CEC_IRQ_STAT);
	/* Do not start or report a transfer abandoned by the core watchdog. */
	if ((cec->tx_state == TX_WAIT_IDLE || cec->tx_state == TX_ACTIVE) &&
	    time_after_eq(jiffies, cec->tx_deadline))
		cec->tx_state = TX_IDLE;

	if (stat & CEC_IRQ_TX_MASK) {
		mso9385_cec_clear_irq(cec, CEC_IRQ_TX_MASK);
		if (cec->tx_state == TX_ACTIVE) {
			if (stat & CEC_IRQ_TX_OK)
				tx_status = CEC_TX_STATUS_OK;
			else if (stat & CEC_IRQ_TX_RETRY_FAIL)
				tx_status = CEC_TX_STATUS_NACK;
			else
				tx_status = CEC_TX_STATUS_ARB_LOST;
			cec->tx_state = TX_REPORTING;
		}
	}

	if (stat & CEC_IRQ_RX_DONE) {
		u8 len = (readb(cec->regs + CEC_RX_LEN) & 0x1f) + 1;

		if (len <= CEC_MAX_MSG_SIZE) {
			rx.len = len;
			for (i = 0; i < len; i++)
				rx.msg[i] = readb(cec->regs + CEC_RX_BUF(i));
		}
		mso9385_cec_clear_irq(cec, CEC_IRQ_RX_CLEAR_MASK);
		writeb(0xff, cec->regs + CEC_RX_CLEAR);
	}

	if (cec->tx_state == TX_WAIT_IDLE)
		mso9385_cec_start_tx(cec, cec->deferred_msg, cec->deferred_len);
	if (cec->tx_state == TX_WAIT_IDLE || cec->tx_state == TX_ACTIVE)
		mod_timer(&cec->tx_poll, jiffies + msecs_to_jiffies(CEC_TX_POLL_MS));
	else
		timer_delete(&cec->tx_poll);
	mutex_unlock(&cec->lock);

	/* The core must see TX completion before a possible reply. */
	if (tx_status) {
		cec_transmit_attempt_done(cec->adap, tx_status);
		mutex_lock(&cec->lock);
		if (cec->tx_state == TX_REPORTING || cec->tx_state == TX_DRAINING)
			cec->tx_state = TX_IDLE;
		mutex_unlock(&cec->lock);
	}
	if (rx.len)
		cec_received_msg(cec->adap, &rx);

	return IRQ_HANDLED;
}

static const struct cec_adap_ops mso9385_cec_ops = {
	.adap_enable = mso9385_cec_adap_enable,
	.adap_log_addr = mso9385_cec_adap_log_addr,
	.adap_unconfigured = mso9385_cec_adap_unconfigured,
	.adap_transmit = mso9385_cec_adap_transmit,
	.adap_status = mso9385_cec_adap_status,
};

static int mso9385_cec_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device *hdmi_dev;
	struct cec_notifier *notifier;
	struct mso9385_cec *cec;
	struct resource *res;
	int ret;

	hdmi_dev = cec_notifier_parse_hdmi_phandle(dev);
	if (IS_ERR(hdmi_dev))
		return PTR_ERR(hdmi_dev);

	cec = devm_kzalloc(dev, sizeof(*cec), GFP_KERNEL);
	if (!cec)
		return -ENOMEM;

	mutex_init(&cec->lock);
	timer_setup(&cec->tx_poll, mso9385_cec_tx_poll, 0);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;

	/*
	 * Use non-exclusive devm_ioremap() because PM_CEC (0x1f002200) lies
	 * inside the shared RIU register window mapped by gpio@1f000000.
	 */
	cec->regs = devm_ioremap(dev, res->start, resource_size(res));
	if (!cec->regs)
		return -ENOMEM;

	cec->clk = devm_clk_get_optional_enabled(dev, NULL);
	if (IS_ERR(cec->clk))
		return dev_err_probe(dev, PTR_ERR(cec->clk),
				     "failed to get CEC clock\n");
	cec->clk_rate = cec->clk ? clk_get_rate(cec->clk) : 12000000UL;

	cec->irq = platform_get_irq(pdev, 0);
	if (cec->irq < 0)
		return cec->irq;

	/* Ensure CEC interrupts are masked and cleared before requesting IRQ */
	writeb(CEC_IRQ_MASK_ALL, cec->regs + CEC_IRQ_MASK);
	mso9385_cec_clear_irq(cec, CEC_IRQ_ALL);

	ret = devm_request_threaded_irq(dev, cec->irq, NULL,
					mso9385_cec_irq_thread, IRQF_ONESHOT,
					"mso9385-cec", cec);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request CEC IRQ\n");

	cec->adap = cec_allocate_adapter(&mso9385_cec_ops, cec, "mso9385-cec",
					 CEC_CAP_DEFAULTS |
					 CEC_CAP_CONNECTOR_INFO, 1);
	ret = PTR_ERR_OR_ZERO(cec->adap);
	if (ret)
		return ret;

	notifier = cec_notifier_cec_adap_register(hdmi_dev, NULL, cec->adap);
	if (!notifier) {
		ret = -ENOMEM;
		goto err_delete_adapter;
	}

	ret = cec_register_adapter(cec->adap, dev);
	if (ret)
		goto err_notifier;

	platform_set_drvdata(pdev, cec);
	dev_info(dev, "MStar MSO9385 HDMI CEC initialized (clk=%lu Hz, irq=%d)\n",
		 cec->clk_rate, cec->irq);

	return 0;

err_notifier:
	cec_notifier_cec_adap_unregister(notifier, cec->adap);
err_delete_adapter:
	timer_shutdown_sync(&cec->tx_poll);
	disable_irq(cec->irq);
	cec_delete_adapter(cec->adap);
	return ret;
}

static void mso9385_cec_remove(struct platform_device *pdev)
{
	struct mso9385_cec *cec = platform_get_drvdata(pdev);

	/* No core lock held: drain all upcalls before unregister can free adap. */
	timer_shutdown_sync(&cec->tx_poll);
	disable_irq(cec->irq);
	cec_unregister_adapter(cec->adap);
}

static int mso9385_cec_suspend(struct device *dev)
{
	struct mso9385_cec *cec = dev_get_drvdata(dev);
	u8 val;

	timer_delete_sync(&cec->tx_poll);
	disable_irq(cec->irq);

	mutex_lock(&cec->lock);
	cec->tx_state = TX_IDLE;
	writeb(CEC_IRQ_MASK_ALL, cec->regs + CEC_IRQ_MASK);
	writeb(0x00, cec->regs + CEC_CTRL0);
	mso9385_cec_clear_irq(cec, CEC_IRQ_ALL);
	val = readb(cec->regs + CEC_PWR_CTRL) | CEC_PWR_PD;
	writeb(val, cec->regs + CEC_PWR_CTRL);
	mutex_unlock(&cec->lock);

	clk_disable_unprepare(cec->clk);
	return 0;
}

static int mso9385_cec_resume(struct device *dev)
{
	struct mso9385_cec *cec = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(cec->clk);
	if (ret)
		return ret;

	mutex_lock(&cec->lock);
	if (cec->enabled) {
		mso9385_cec_hw_enable(cec, cec->log_addr);
	} else {
		writeb(CEC_IRQ_MASK_ALL, cec->regs + CEC_IRQ_MASK);
		mso9385_cec_clear_irq(cec, CEC_IRQ_ALL);
	}
	mutex_unlock(&cec->lock);

	enable_irq(cec->irq);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mso9385_cec_pm_ops,
				mso9385_cec_suspend, mso9385_cec_resume);

static const struct of_device_id mso9385_cec_of_match[] = {
	{ .compatible = "mstar,mso9385-cec" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mso9385_cec_of_match);

static struct platform_driver mso9385_cec_driver = {
	.probe = mso9385_cec_probe,
	.remove = mso9385_cec_remove,
	.driver = {
		.name = "mso9385-cec",
		.of_match_table = mso9385_cec_of_match,
		.pm = pm_sleep_ptr(&mso9385_cec_pm_ops),
	},
};
module_platform_driver(mso9385_cec_driver);

MODULE_DESCRIPTION("MStar MSO9385 HDMI CEC driver");
MODULE_LICENSE("GPL");
