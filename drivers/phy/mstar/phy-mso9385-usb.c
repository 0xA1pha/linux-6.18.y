// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 (C2P) USB 2.0 UTMI / USB 3.0 xHCI PHY Driver
 *
 * Configures UTMI power-up, PLL/impedance calibration, USBC host mode
 * routing, U3PHY analog/digital bring-up, and hardware MIU lower-bound
 * address subtraction (-0x20000000) so mainline xHCI/EHCI controllers
 * operate cleanly.
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>

/* UTMI register offsets */
#define UTMI_PWR_CTRL		0x000
#define UTMI_PLL_TEST1		0x004
#define UTMI_HS_CTRL		0x005
#define UTMI_TX_CTRL		0x00c
#define UTMI_EYESET		0x010
#define UTMI_CLK_CTRL		0x040
#define UTMI_CAL_CTRL		0x078
#define UTMI_BANDGAP		0x0a4

/* USBC register offsets */
#define USBC_RST_CTRL		0x000
#define USBC_PORT_MODE		0x004
#define USBC_MIU_SUB_CTRL	0x01d
#define USBC_MIU_SEL0		0x028
#define USBC_MIU_SEL1		0x02c
#define USBC_MIU_SEL2		0x02d
#define USBC_MIU_SEL3		0x030
#define USBC_MIU_SEL_EN		0x031

struct mso9385_usb_phy {
	struct device *dev;
	void __iomem *utmi;	/* UTMI (U2) or U3PHY_D (0x1f204000) */
	void __iomem *usbc;	/* USBC (U2) or U3PHY_A (0x1f204200) */
	void __iomem *u3top;	/* U3TOP (0x1f280400) */
	void __iomem *xhci_ext;	/* xHCI vendor regs (0x1f3c4000, size 0x3000) */
	void __iomem *u3sram;	/* USB30 MAC SRAM power control (0x1f2e2440) */
	bool is_u3;
};

static void mso9385_utmi_calibrate(struct mso9385_usb_phy *uphy)
{
	u8 val;
	int ret;

	val = readb(uphy->utmi + UTMI_CAL_CTRL);
	writeb(val | BIT(0), uphy->utmi + UTMI_CAL_CTRL);
	udelay(1000);
	writeb(val & ~BIT(0), uphy->utmi + UTMI_CAL_CTRL);

	ret = readb_poll_timeout(uphy->utmi + UTMI_CAL_CTRL, val,
				 (val & BIT(1)), 10, 10000);
	if (ret)
		dev_warn(uphy->dev, "UTMI calibration timeout (0x%02x)\n", val);
}

static void mso9385_usbc_config_miu(struct mso9385_usb_phy *uphy)
{
	u8 val;

	if (!uphy->usbc)
		return;

	writeb(0x70, uphy->usbc + USBC_MIU_SEL0);
	writeb(0xef, uphy->usbc + USBC_MIU_SEL1);
	writeb(0xef, uphy->usbc + USBC_MIU_SEL2);
	writeb(0xef, uphy->usbc + USBC_MIU_SEL3);

	val = readb(uphy->usbc + USBC_MIU_SEL_EN);
	writeb(val | BIT(0), uphy->usbc + USBC_MIU_SEL_EN);

	/* Enable hardware MIU0 lower-bound (0x20000000) address subtraction */
	val = readb(uphy->usbc + USBC_MIU_SUB_CTRL);
	writeb(val | BIT(0), uphy->usbc + USBC_MIU_SUB_CTRL);
}

static int mso9385_u3phy_init(struct mso9385_usb_phy *uphy)
{
	void __iomem *u3d = uphy->utmi;
	void __iomem *u3a = uphy->usbc;
	void __iomem *u3top = uphy->u3top;
	void __iomem *xext = uphy->xhci_ext;
	u8 val;

	if (!u3a || !u3d || !u3top)
		return -EINVAL;

	/* Wake USB3.0 MAC SRAM if powered down */
	if (uphy->u3sram)
		writew(readw(uphy->u3sram) & ~BIT(11), uphy->u3sram);

	/* Release U3PHY power-saving mode */
	if ((readb(u3d + 0x7d) & 0x0f) != 0x0f)
		writeb(0x0f, u3d + 0x7d);

	/* Configure U3PHY analog & digital power-on defaults (from Mstar_xhc_init) */
	writew(0x0104, u3a + 0x0c);
	writew(0x0000, u3a + 0x00);
	writew(0x0000, u3a + 0x04);
	writew(0x0000, u3a + 0x74);

	writew(0x0160, u3d + 0x30);
	writew(0x0000, u3d + 0x40);
	writew(0x0000, u3d + 0x44);
	writew(0x0000, u3a + 0x74);

	/* Apply default U3PHY TX/RX and analog trim values */
	writew(0x9374, u3d + 0x180);
	writeb(0x18, u3d + 0x184);
	writew(0x7002, u3d + 0x188);
	writew(0x04d8, u3d + 0x18c);

	writew(0x3939, u3a + 0xc0);
	writew(0x3924, u3a + 0xc4);
	writew(0x3932, u3a + 0xc8);
	writew(0x3939, u3a + 0xcc);

	writew(0x0400, u3a + 0x24);
	writeb(0x00, u3a + 0x141);
	writeb(0xf4, u3d + 0x24);
	writeb(readb(u3a + 0x1d) & ~0x04, u3a + 0x1d);

	/* Configure U3TOP MIU windows and enable MIU0 (-0x20000000) subtraction */
	writeb(0x70, u3top + 0x74);
	writeb(0xef, u3top + 0x6c);
	writeb(0xef, u3top + 0x6d);
	writeb(0xef, u3top + 0x70);
	val = readb(u3top + 0x71) | 0x40;
	writeb(val, u3top + 0x71);
	val = readb(u3top + 0x71) | 0x80;
	writeb(val, u3top + 0x71);

	/* Configure xHCI internal vendor extension registers (0x1f3c4000..0x1f3c7000) */
	if (xext) {
		writeb(readb(xext + 0x0308) | 0x0c, xext + 0x0308);
		writeb(readb(xext + 0x030f) | 0xc0, xext + 0x030f);
		writeb(readb(xext + 0x281a) | 0x10, xext + 0x281a);
		writeb(readb(xext + 0x0209) | 0x08, xext + 0x0209);
		writeb(readb(xext + 0x0249) | 0x08, xext + 0x0249);
		writeb(readb(xext + 0x0210) | 0x01, xext + 0x0210);
		writeb(readb(xext + 0x0291) | 0x60, xext + 0x0291);
		writeb(readb(xext + 0x2817) | 0x80, xext + 0x2817);
	}

	/* Enable U3TOP link and host clocks */
	writeb((readb(u3top + 0x48) & ~0x0f) | 0x08, u3top + 0x48);
	writeb(readb(u3top + 0x24) | 0x08, u3top + 0x24);
	writeb(readb(u3top + 0x41) | 0x08, u3top + 0x41);
	writeb(readb(u3top + 0x40) | 0x30, u3top + 0x40);
	writeb(readb(u3top + 0x1d4) | 0x01, u3top + 0x1d4);

	if (xext) {
		writeb(readb(xext + 0x0205) | 0x80, xext + 0x0205);
		writeb((readb(xext + 0x0424) & ~0x03) | 0x02, xext + 0x0424);
	}

	msleep(10);
	return 0;
}

static int mso9385_usb_phy_init(struct phy *phy)
{
	struct mso9385_usb_phy *uphy = phy_get_drvdata(phy);
	u8 val;

	if (uphy->is_u3)
		return mso9385_u3phy_init(uphy);

	mso9385_usbc_config_miu(uphy);

	writew(0x2084, uphy->utmi + UTMI_PLL_TEST1);
	writew(0x8051, uphy->utmi + UTMI_CLK_CTRL);

	val = readb(uphy->utmi + UTMI_PWR_CTRL);
	writeb(val | 0xc2, uphy->utmi + UTMI_PWR_CTRL);
	val = readb(uphy->utmi + UTMI_BANDGAP);
	writeb(val | 0x3f, uphy->utmi + UTMI_BANDGAP);

	if (uphy->usbc) {
		val = readb(uphy->usbc + USBC_RST_CTRL);
		writeb(val | 0x0a, uphy->usbc + USBC_RST_CTRL);
		val = (readb(uphy->usbc + USBC_RST_CTRL) & ~0x22) | 0x20;
		writeb(val, uphy->usbc + USBC_RST_CTRL);
	}

	mso9385_utmi_calibrate(uphy);

	val = readb(uphy->utmi + UTMI_PWR_CTRL);
	writeb(val & 0x3d, uphy->utmi + UTMI_PWR_CTRL);
	val = readb(uphy->utmi + UTMI_BANDGAP);
	writeb(val & ~0x3f, uphy->utmi + UTMI_BANDGAP);

	val = (readb(uphy->utmi + UTMI_TX_CTRL) & ~0x60) | 0x40;
	writeb(val, uphy->utmi + UTMI_TX_CTRL);
	val = (readb(uphy->utmi + UTMI_HS_CTRL) & ~0x38) | 0x28;
	writeb(val, uphy->utmi + UTMI_HS_CTRL);

	if (uphy->usbc) {
		val = (readb(uphy->usbc + USBC_PORT_MODE) & ~0x03) | 0x01;
		writeb(val, uphy->usbc + USBC_PORT_MODE);
	}

	return 0;
}

static int mso9385_usb_phy_exit(struct phy *phy)
{
	struct mso9385_usb_phy *uphy = phy_get_drvdata(phy);
	u8 val;

	if (!uphy->is_u3) {
		val = readb(uphy->utmi + UTMI_PWR_CTRL);
		writeb(val | 0xc2, uphy->utmi + UTMI_PWR_CTRL);
	}
	return 0;
}

static const struct phy_ops mso9385_usb_phy_ops = {
	.init = mso9385_usb_phy_init,
	.exit = mso9385_usb_phy_exit,
	.owner = THIS_MODULE,
};

static int mso9385_usb_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mso9385_usb_phy *uphy;
	struct phy_provider *provider;
	struct resource *res;
	struct phy *phy;

	uphy = devm_kzalloc(dev, sizeof(*uphy), GFP_KERNEL);
	if (!uphy)
		return -ENOMEM;

	uphy->dev = dev;
	uphy->is_u3 = of_device_is_compatible(dev->of_node, "mstar,mso9385-u3phy");

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	uphy->utmi = devm_ioremap(dev, res->start, resource_size(res));
	if (!uphy->utmi)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (res) {
		uphy->usbc = devm_ioremap(dev, res->start, resource_size(res));
		if (!uphy->usbc)
			return -ENOMEM;
	}

	res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
	if (res) {
		uphy->u3top = devm_ioremap(dev, res->start, resource_size(res));
		if (!uphy->u3top)
			return -ENOMEM;
	}

	res = platform_get_resource(pdev, IORESOURCE_MEM, 3);
	if (res) {
		uphy->xhci_ext = devm_ioremap(dev, res->start, resource_size(res));
		if (!uphy->xhci_ext)
			return -ENOMEM;
	}

	res = platform_get_resource(pdev, IORESOURCE_MEM, 4);
	if (res) {
		uphy->u3sram = devm_ioremap(dev, res->start, resource_size(res));
		if (!uphy->u3sram)
			return -ENOMEM;
	}

	phy = devm_phy_create(dev, NULL, &mso9385_usb_phy_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	phy_set_drvdata(phy, uphy);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	if (IS_ERR(provider))
		return PTR_ERR(provider);

	dev_info(dev, "MStar MSO9385 %s PHY registered\n",
		 uphy->is_u3 ? "USB3/U2" : "UTMI");
	return 0;
}

static const struct of_device_id mso9385_usb_phy_of_match[] = {
	{ .compatible = "mstar,mso9385-utmi-phy" },
	{ .compatible = "mstar,mso9385-u3phy" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mso9385_usb_phy_of_match);

static struct platform_driver mso9385_usb_phy_driver = {
	.driver = {
		.name = "mso9385-usb-phy",
		.of_match_table = mso9385_usb_phy_of_match,
	},
	.probe = mso9385_usb_phy_probe,
};
module_platform_driver(mso9385_usb_phy_driver);

MODULE_DESCRIPTION("MStar MSO9385 USB UTMI and xHCI PHY driver");
MODULE_LICENSE("GPL");
