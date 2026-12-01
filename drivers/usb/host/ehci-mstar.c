// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 (C2P) USB 2.0 EHCI Host Controller Driver
 *
 * Initializes the on-chip UTMI PHY, USBC wrapper (MIU0/MIU1 boundary windows),
 * battery-charger disconnect, and UHC host block, then attaches the mainline
 * EHCI core using 16-bit RIU stride MMIO. MIU0 bus-address translation
 * (dma_addr = phys - 0x20000000) is provided via the parent bus dma-ranges.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/usb.h>
#include <linux/usb/hcd.h>

#include "ehci.h"

#define DRIVER_DESC "MStar MSO9385 EHCI driver"

static struct hc_driver __read_mostly ehci_mstar_hc_driver;

static void mstar_ehci_hw_init(struct device *dev, void __iomem *uhc,
			       void __iomem *utmi, void __iomem *usbc,
			       void __iomem *bc)
{
	u8 val;
	int ret;

	/* Disable battery charger detector so D+/D- lines stay free for host */
	if (bc) {
		writeb(readb(bc + 0x18) & ~0x40, bc + 0x18);
		writeb(readb(bc + 0x05) & ~0x40, bc + 0x05);
	}
	writeb(readb(utmi + 0x01) & ~0x40, utmi + 0x01);

	/* Configure USBC MIU0/MIU1 address windows */
	writeb(0x70, usbc + 0x28);
	writeb(0xef, usbc + 0x2c);
	writeb(0xef, usbc + 0x2d);
	writeb(0xef, usbc + 0x30);
	writeb(readb(usbc + 0x31) | 0x01, usbc + 0x31);
	writeb(readb(usbc + 0x1d) | 0x01, usbc + 0x1d);

	/* Power up UTMI PLL and clocks */
	writew(0x2084, utmi + 0x04);
	writew(0x8051, utmi + 0x40);
	writeb(readb(utmi + 0x00) | 0xc2, utmi + 0x00);
	writeb(readb(utmi + 0xa4) | 0x3f, utmi + 0xa4);

	/* Reset USBC/UHC wrapper and switch to host mode */
	writeb(readb(usbc + 0x00) | 0x0a, usbc + 0x00);
	writeb((readb(usbc + 0x00) & ~0x22) | 0x20, usbc + 0x00);

	/* Calibrate UTMI impedance */
	writeb(readb(utmi + 0x78) | 0x01, utmi + 0x78);
	udelay(1000);
	writeb(readb(utmi + 0x78) & ~0x01, utmi + 0x78);
	ret = readb_poll_timeout(utmi + 0x78, val, (val & BIT(1)), 10, 10000);
	if (ret)
		dev_warn(dev, "UTMI calibration timeout (0x%02x)\n", val);

	/* Release UHC and UTMI from power-down */
	writeb((readb(usbc + 0x04) & ~0x03) | 0x01, usbc + 0x04);
	writeb(readb(uhc + 0x80) & ~0x10, uhc + 0x80);
	udelay(10);
	writeb(readb(uhc + 0x80) | 0x08, uhc + 0x80);

	writeb(readb(utmi + 0x00) & 0x3d, utmi + 0x00);
	writeb(readb(utmi + 0xa4) & ~0x3f, utmi + 0xa4);

	/* Tune UHC burst and UTMI HS eye/disconnect parameters */
	writeb(readb(uhc + 0x101) | 0x8f, uhc + 0x101);
	writeb((readb(utmi + 0x0c) & ~0x60) | 0x40, utmi + 0x0c);
	writeb((readb(utmi + 0x05) & ~0x38) | 0x28, utmi + 0x05);
	writeb(readb(utmi + 0x0d) & ~0x02, utmi + 0x0d);
	writeb(readb(utmi + 0x10) | 0x08, utmi + 0x10);
	writeb(readb(utmi + 0x11) | 0x81, utmi + 0x11);
	writeb(readb(utmi + 0x15) | 0x80, utmi + 0x15);
	writeb(readb(utmi + 0x29) | 0x60, utmi + 0x29);
	writeb(readb(utmi + 0x80) & ~0x10, utmi + 0x80);

	/* Finalize UTMI clock/SOF and USBC interrupt routing */
	writeb(readb(utmi + 0x08) | 0x60, utmi + 0x08);
	writeb(readb(usbc + 0x04) | 0x40, usbc + 0x04);
	writeb(readb(usbc + 0x21) | 0x02, usbc + 0x21);
	writeb(readb(usbc + 0x14) | 0x40, usbc + 0x14);
	writeb(readb(usbc + 0x15) & ~0x1e, usbc + 0x15);
	writeb(readb(utmi + 0x7d) | 0x80, utmi + 0x7d);
	writeb(readb(usbc + 0x1d) | 0x08, usbc + 0x1d);
	writeb(readb(usbc + 0x20) | 0x03, usbc + 0x20);

	writeb(readb(uhc + 0x68) | 0x80, uhc + 0x68);
	writeb(readb(uhc + 0x105) | 0x10, uhc + 0x105);
	writeb(readb(uhc + 0x118) | 0x01, uhc + 0x118);

	writeb(readb(usbc + 0x25) | 0x01, usbc + 0x25);
	writeb(readb(usbc + 0x40) | 0x07, usbc + 0x40);
	writeb(0x05, usbc + 0x05);
	writeb(readb(usbc + 0x21) | 0x80, usbc + 0x21);
	writeb(readb(usbc + 0x44) | 0x01, usbc + 0x44);

	msleep(10);
}

static int ehci_mstar_drv_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct usb_hcd *hcd;
	struct ehci_hcd *ehci;
	struct resource *res;
	void __iomem *utmi, *usbc, *bc = NULL;
	int irq, ret;

	if (usb_disabled())
		return -ENODEV;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	hcd = usb_create_hcd(&ehci_mstar_hc_driver, dev, dev_name(dev));
	if (!hcd)
		return -ENOMEM;

	hcd->regs = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(hcd->regs)) {
		ret = PTR_ERR(hcd->regs);
		goto err_put_hcd;
	}
	hcd->rsrc_start = res->start;
	hcd->rsrc_len = resource_size(res);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (!res) {
		ret = -EINVAL;
		goto err_put_hcd;
	}
	utmi = devm_ioremap(dev, res->start, resource_size(res));
	if (!utmi) {
		ret = -ENOMEM;
		goto err_put_hcd;
	}

	res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
	if (!res) {
		ret = -EINVAL;
		goto err_put_hcd;
	}
	usbc = devm_ioremap(dev, res->start, resource_size(res));
	if (!usbc) {
		ret = -ENOMEM;
		goto err_put_hcd;
	}

	res = platform_get_resource(pdev, IORESOURCE_MEM, 3);
	if (res) {
		bc = devm_ioremap(dev, res->start, resource_size(res));
		if (!bc) {
			ret = -ENOMEM;
			goto err_put_hcd;
		}
	}

	mstar_ehci_hw_init(dev, hcd->regs, utmi, usbc, bc);

	hcd->has_tt = 1;
	ehci = hcd_to_ehci(hcd);
	ehci->mstar_riu16 = 1;
	ehci->caps = hcd->regs;

	ret = usb_add_hcd(hcd, irq, IRQF_SHARED);
	if (ret)
		goto err_put_hcd;

	device_wakeup_enable(hcd->self.controller);
	return 0;

err_put_hcd:
	usb_put_hcd(hcd);
	return ret;
}

static void ehci_mstar_drv_remove(struct platform_device *pdev)
{
	struct usb_hcd *hcd = platform_get_drvdata(pdev);

	usb_remove_hcd(hcd);
	usb_put_hcd(hcd);
}

static const struct of_device_id ehci_mstar_of_match[] = {
	{ .compatible = "mstar,mso9385-ehci" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ehci_mstar_of_match);

static struct platform_driver ehci_mstar_driver = {
	.probe		= ehci_mstar_drv_probe,
	.remove		= ehci_mstar_drv_remove,
	.shutdown	= usb_hcd_platform_shutdown,
	.driver		= {
		.name		= "mstar-ehci",
		.of_match_table	= ehci_mstar_of_match,
	},
};

static int __init ehci_mstar_init(void)
{
	if (usb_disabled())
		return -ENODEV;

	ehci_init_driver(&ehci_mstar_hc_driver, NULL);
	return platform_driver_register(&ehci_mstar_driver);
}
module_init(ehci_mstar_init);

static void __exit ehci_mstar_cleanup(void)
{
	platform_driver_unregister(&ehci_mstar_driver);
}
module_exit(ehci_mstar_cleanup);

MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL");
