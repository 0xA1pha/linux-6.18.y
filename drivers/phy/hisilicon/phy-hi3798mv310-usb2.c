// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * HiSilicon Hi3798MV310 and Goke GK6323V100C USB 2.0 PHY driver.
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>

#define MV310_USB2_PORTS		3
#define MV310_USB2_PORT_STRIDE	0x400
#define MV310_USB2_PHY_CLK	0x18
#define MV310_PERI_USB_CTRL	0x12c
#define MV310_USB_WORD_IF	BIT(0)
#define MV310_USB_INCR16	BIT(9)

/* Both reference clocks precede the eight controller clocks. */
enum mv310_usb2_clock {
	MV310_CLK_REF,
	MV310_CLK_REF2,
	MV310_CLK_BUS,
	MV310_CLK_OHCI48,
	MV310_CLK_OHCI12,
	MV310_CLK_OTG_UTMI,
	MV310_CLK_HOST_PHY,
	MV310_CLK_UTMI0,
	MV310_CLK_UTMI1,
	MV310_CLK_UTMI2,
	MV310_NUM_CLOCKS,
};

enum mv310_usb2_reset {
	MV310_RST_BUS,
	MV310_RST_UTMI0,
	MV310_RST_UTMI1,
	MV310_RST_UTMI2,
	MV310_RST_HOST_PHY,
	MV310_RST_OTG_PHY,
	MV310_RST_PORT0,
	MV310_RST_PORT1,
	MV310_RST_PORT2,
	MV310_RST_POR,
	MV310_RST_POR2,
	MV310_RST_TEST,
	MV310_RST_TEST2,
	MV310_NUM_RESETS,
};

#define MV310_CTRL_CLOCKS	(MV310_NUM_CLOCKS - MV310_CLK_BUS)
#define MV310_CTRL_RESETS	(MV310_RST_OTG_PHY + 1)
#define MV310_PHY_RESETS		(MV310_RST_TEST - MV310_RST_PORT0)
#define MV310_REF_CLOCKS		MV310_CLK_BUS

struct mv310_usb2_phy;

struct mv310_usb2_port {
	struct mv310_usb2_phy *priv;
	struct phy *phy;
	bool initialized;
	bool powered;
};

struct mv310_usb2_phy {
	struct device *dev;
	void __iomem *base;
	void __iomem *base2;
	struct regmap *peripheral;
	struct clk_bulk_data clocks[MV310_NUM_CLOCKS];
	struct reset_control_bulk_data resets[MV310_NUM_RESETS];
	struct mutex lock;
	unsigned int initialized_ports;
	unsigned int powered_ports;
	struct mv310_usb2_port ports[MV310_USB2_PORTS];
};

static void mv310_usb2_configure(struct mv310_usb2_phy *priv)
{
	static const struct {
		u8 offset;
		u8 pair_value;
		u8 port2_value;
	} settings[] = {
		{ 0x08, 0x5c, 0x5c },
		{ 0x00, 0x1c, 0x1c },
		{ 0x14, 0x84, 0x84 },
		{ 0x10, 0xd7, 0xd7 },
		{ 0x7c, 0x68, 0xe8 },
	};
	int i;

	/* The two-port block has only one clock-register write, at port 0. */
	writel(0x5, priv->base + MV310_USB2_PHY_CLK);
	for (i = 0; i < ARRAY_SIZE(settings); i++) {
		writel(settings[i].pair_value, priv->base + settings[i].offset);
		writel(settings[i].pair_value, priv->base + MV310_USB2_PORT_STRIDE +
		       settings[i].offset);
		udelay(20);
	}

	writel(0x5, priv->base2 + MV310_USB2_PHY_CLK);
	for (i = 0; i < ARRAY_SIZE(settings); i++) {
		writel(settings[i].port2_value, priv->base2 + settings[i].offset);
		udelay(20);
	}
}

static int mv310_usb2_start(struct mv310_usb2_phy *priv)
{
	int ret, cleanup_ret;

	ret = reset_control_bulk_assert(MV310_CTRL_RESETS, priv->resets);
	if (ret)
		return ret;
	udelay(200);

	ret = reset_control_bulk_assert(MV310_PHY_RESETS,
				       &priv->resets[MV310_RST_PORT0]);
	if (ret)
		return ret;
	udelay(200);

	/* MV310 ASIC interface setup; this register is not part of the CRG. */
	ret = regmap_update_bits(priv->peripheral, MV310_PERI_USB_CTRL,
				 MV310_USB_WORD_IF | MV310_USB_INCR16, 0);
	if (ret)
		return ret;
	udelay(100);

	ret = clk_bulk_enable(MV310_REF_CLOCKS, priv->clocks);
	if (ret)
		return ret;
	udelay(300);

	ret = reset_control_bulk_deassert(2, &priv->resets[MV310_RST_POR]);
	if (ret)
		goto err_reset;
	udelay(500);

	ret = reset_control_bulk_deassert(2, &priv->resets[MV310_RST_TEST]);
	if (ret)
		goto err_reset;
	udelay(200);

	mv310_usb2_configure(priv);

	ret = reset_control_bulk_deassert(MV310_USB2_PORTS,
					 &priv->resets[MV310_RST_PORT0]);
	if (ret)
		goto err_reset;
	usleep_range(2000, 2100);

	ret = clk_bulk_enable(MV310_CTRL_CLOCKS, &priv->clocks[MV310_CLK_BUS]);
	if (ret)
		goto err_reset;
	udelay(200);

	ret = reset_control_bulk_deassert(MV310_CTRL_RESETS, priv->resets);
	if (ret)
		goto err_disable_clocks;
	udelay(200);

	return 0;

err_disable_clocks:
	clk_bulk_disable(MV310_CTRL_CLOCKS, &priv->clocks[MV310_CLK_BUS]);
err_reset:
	/* No consumer is active yet; leave controller, ports and POR in reset. */
	cleanup_ret = reset_control_bulk_assert(MV310_RST_TEST, priv->resets);
	if (cleanup_ret)
		dev_err(priv->dev, "failed to reset USB2 after power-on error: %d\n",
			cleanup_ret);
	udelay(100);
	clk_bulk_disable(MV310_REF_CLOCKS, priv->clocks);
	return ret;
}

static int mv310_usb2_stop(struct mv310_usb2_phy *priv)
{
	int ret, cleanup_ret;

	/* The vendor shutdown leaves the OTG PHY system reset unchanged. */
	ret = reset_control_bulk_assert(MV310_RST_OTG_PHY, priv->resets);
	if (ret)
		return ret;
	udelay(200);

	ret = reset_control_bulk_assert(MV310_PHY_RESETS,
				       &priv->resets[MV310_RST_PORT0]);
	if (ret)
		goto err_release_controller;
	udelay(100);

	/* Gate release is the generic-PHY lifecycle, not U-Boot's stop policy. */
	clk_bulk_disable(MV310_CTRL_CLOCKS, &priv->clocks[MV310_CLK_BUS]);
	clk_bulk_disable(MV310_REF_CLOCKS, priv->clocks);
	return 0;

err_release_controller:
	cleanup_ret = reset_control_bulk_deassert(MV310_RST_OTG_PHY, priv->resets);
	if (cleanup_ret)
		dev_err(priv->dev, "failed to restore USB2 controller: %d\n",
			cleanup_ret);
	udelay(200);
	return ret;
}

static int mv310_usb2_init(struct phy *phy)
{
	struct mv310_usb2_port *port = phy_get_drvdata(phy);
	struct mv310_usb2_phy *priv = port->priv;
	int ret = 0;

	mutex_lock(&priv->lock);
	if (!priv->initialized_ports) {
		ret = clk_bulk_prepare(MV310_NUM_CLOCKS, priv->clocks);
		if (ret)
			goto out;
	}
	priv->initialized_ports++;
	port->initialized = true;
out:
	mutex_unlock(&priv->lock);
	return ret;
}

static int mv310_usb2_exit(struct phy *phy)
{
	struct mv310_usb2_port *port = phy_get_drvdata(phy);
	struct mv310_usb2_phy *priv = port->priv;
	int ret = 0;

	mutex_lock(&priv->lock);
	if (port->powered) {
		ret = -EBUSY;
		goto out;
	}
	port->initialized = false;
	if (!--priv->initialized_ports)
		clk_bulk_unprepare(MV310_NUM_CLOCKS, priv->clocks);
out:
	mutex_unlock(&priv->lock);
	return ret;
}

static int mv310_usb2_power_on(struct phy *phy)
{
	struct mv310_usb2_port *port = phy_get_drvdata(phy);
	struct mv310_usb2_phy *priv = port->priv;
	int ret = 0;

	mutex_lock(&priv->lock);
	if (!port->initialized) {
		ret = -EINVAL;
		goto out;
	}
	if (!priv->powered_ports) {
		ret = mv310_usb2_start(priv);
		if (ret)
			goto out;
	}
	priv->powered_ports++;
	port->powered = true;
out:
	mutex_unlock(&priv->lock);
	return ret;
}

static int mv310_usb2_power_off(struct phy *phy)
{
	struct mv310_usb2_port *port = phy_get_drvdata(phy);
	struct mv310_usb2_phy *priv = port->priv;
	int ret = 0;

	mutex_lock(&priv->lock);
	if (priv->powered_ports == 1) {
		ret = mv310_usb2_stop(priv);
		if (ret)
			goto out;
	}
	priv->powered_ports--;
	port->powered = false;
out:
	mutex_unlock(&priv->lock);
	return ret;
}

static const struct phy_ops mv310_usb2_ops = {
	.init = mv310_usb2_init,
	.exit = mv310_usb2_exit,
	.power_on = mv310_usb2_power_on,
	.power_off = mv310_usb2_power_off,
	.owner = THIS_MODULE,
};

static struct phy *mv310_usb2_xlate(struct device *dev,
				   const struct of_phandle_args *args)
{
	struct mv310_usb2_phy *priv = dev_get_drvdata(dev);

	if (args->args_count != 1 || args->args[0] >= MV310_USB2_PORTS)
		return ERR_PTR(-EINVAL);

	return priv->ports[args->args[0]].phy;
}

static int mv310_usb2_probe(struct platform_device *pdev)
{
	static const char * const clock_names[] = {
		"ref", "ref2", "bus", "ohci48", "ohci12", "otg-utmi",
		"host-phy", "utmi0", "utmi1", "utmi2",
	};
	static const char * const reset_names[] = {
		"bus", "utmi0", "utmi1", "utmi2", "host-phy", "otg-phy",
		"port0", "port1", "port2", "por", "por2", "phy-test", "phy-test2",
	};
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct mv310_usb2_phy *priv;
	int i, ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->base = devm_platform_ioremap_resource_byname(pdev, "phy01");
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);
	priv->base2 = devm_platform_ioremap_resource_byname(pdev, "phy2");
	if (IS_ERR(priv->base2))
		return PTR_ERR(priv->base2);

	priv->peripheral = syscon_regmap_lookup_by_phandle(dev->of_node,
						"hisilicon,peripheral-syscon");
	if (IS_ERR(priv->peripheral))
		return dev_err_probe(dev, PTR_ERR(priv->peripheral),
				     "failed to get peripheral syscon\n");

	for (i = 0; i < MV310_NUM_CLOCKS; i++)
		priv->clocks[i].id = clock_names[i];
	ret = devm_clk_bulk_get(dev, MV310_NUM_CLOCKS, priv->clocks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get clocks\n");

	for (i = 0; i < MV310_NUM_RESETS; i++)
		priv->resets[i].id = reset_names[i];
	ret = devm_reset_control_bulk_get_exclusive(dev, MV310_NUM_RESETS,
						  priv->resets);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get resets\n");

	mutex_init(&priv->lock);
	platform_set_drvdata(pdev, priv);

	for (i = 0; i < MV310_USB2_PORTS; i++) {
		struct mv310_usb2_port *port = &priv->ports[i];

		port->priv = priv;
		port->phy = devm_phy_create(dev, dev->of_node, &mv310_usb2_ops);
		if (IS_ERR(port->phy))
			return dev_err_probe(dev, PTR_ERR(port->phy),
					     "failed to create PHY %d\n", i);
		phy_set_drvdata(port->phy, port);
	}

	provider = devm_of_phy_provider_register(dev, mv310_usb2_xlate);
	return PTR_ERR_OR_ZERO(provider);
}

/* GK6323 has the same CRG offsets but different analog register windows. */
#define GK6323_USB2_CTRL	0xb8
#define GK6323_USB2_PHY		0xbc
#define GK6323_USB2_GATES	GENMASK(7, 0)
#define GK6323_USB2_HOST_GATES	(BIT(0) | GENMASK(6, 3))
#define GK6323_USB2_CTRL_RESET	GENMASK(17, 12)
#define GK6323_USB2_PORT_RESET	GENMASK(10, 8)
#define GK6323_USB2_POR		(BIT(4) | BIT(6))
#define GK6323_USB2_REF		(BIT(0) | BIT(2))
#define GK6323_USB2_TEST_RESET	(BIT(15) | BIT(16))

struct gk6323_usb2_phy {
	struct regmap *crg;
	struct regmap *peripheral;
	void __iomem *ports[3];
};

static void gk6323_usb2_update(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

static void gk6323_usb2_configure(struct gk6323_usb2_phy *priv)
{
	int i;

	/* GK6323V100C USB2 PHY initialization sequence. */
	for (i = 0; i < ARRAY_SIZE(priv->ports); i++) {
		gk6323_usb2_update(priv->ports[i] + 0x14, 0, GENMASK(1, 0));
		udelay(40);
	}
	for (i = 0; i < ARRAY_SIZE(priv->ports); i++) {
		void __iomem *base = priv->ports[i];

		gk6323_usb2_update(base, GENMASK(3, 0), 0xb);
		gk6323_usb2_update(base + 0x08, GENMASK(18, 16), 6 << 16);
		gk6323_usb2_update(base, GENMASK(11, 8), 4 << 8);
		gk6323_usb2_update(base + 0x10, GENMASK(6, 4), 5 << 4);
		gk6323_usb2_update(base, 0, BIT(5));
		gk6323_usb2_update(base + 0x08, 0, BIT(20));
		gk6323_usb2_update(base + 0x08, 0, BIT(21));
	}
}

static int gk6323_usb2_power_off(struct phy *phy)
{
	struct gk6323_usb2_phy *priv = phy_get_drvdata(phy);
	int ret;

	/* The vendor disable sequence leaves the companion clock bits intact. */
	ret = regmap_clear_bits(priv->crg, GK6323_USB2_CTRL, GK6323_USB2_HOST_GATES);
	if (ret)
		return ret;
	usleep_range(400, 500);
	ret = regmap_set_bits(priv->crg, GK6323_USB2_PHY,
			      GK6323_USB2_POR | GK6323_USB2_PORT_RESET);
	if (ret)
		return ret;
	usleep_range(200, 300);
	return 0;
}

static int gk6323_usb2_power_on(struct phy *phy)
{
	struct gk6323_usb2_phy *priv = phy_get_drvdata(phy);
	int ret;

	/* Match the GK6323 sequence, including TEST before POR release. */
	ret = regmap_set_bits(priv->crg, GK6323_USB2_CTRL, GK6323_USB2_CTRL_RESET);
	if (ret)
		return ret;
	usleep_range(400, 500);
	ret = regmap_set_bits(priv->crg, GK6323_USB2_PHY,
			      GK6323_USB2_POR | GK6323_USB2_PORT_RESET);
	if (ret)
		goto stop;
	usleep_range(400, 500);
	ret = regmap_clear_bits(priv->peripheral, MV310_PERI_USB_CTRL,
				MV310_USB_WORD_IF | MV310_USB_INCR16);
	if (ret)
		goto stop;
	usleep_range(200, 300);
	ret = regmap_set_bits(priv->crg, GK6323_USB2_PHY, GK6323_USB2_REF);
	if (ret)
		goto stop;
	usleep_range(600, 700);
	ret = regmap_clear_bits(priv->crg, GK6323_USB2_PHY, GK6323_USB2_TEST_RESET);
	if (ret)
		goto stop;
	usleep_range(200, 300);
	ret = regmap_clear_bits(priv->crg, GK6323_USB2_PHY, GK6323_USB2_POR);
	if (ret)
		goto stop;
	usleep_range(1000, 1200);
	gk6323_usb2_configure(priv);
	ret = regmap_clear_bits(priv->crg, GK6323_USB2_PHY, GK6323_USB2_PORT_RESET);
	if (ret)
		goto stop;
	usleep_range(4000, 4200);
	ret = regmap_set_bits(priv->crg, GK6323_USB2_CTRL, GK6323_USB2_GATES);
	if (ret)
		goto stop;
	usleep_range(400, 500);
	ret = regmap_clear_bits(priv->crg, GK6323_USB2_CTRL, GK6323_USB2_CTRL_RESET);
	if (ret)
		goto stop;
	usleep_range(400, 500);
	return 0;

stop:
	if (gk6323_usb2_power_off(phy))
		dev_err(&phy->dev, "could not stop USB2 after power-on failure\n");
	return ret;
}

static const struct phy_ops gk6323_usb2_ops = {
	.power_on = gk6323_usb2_power_on,
	.power_off = gk6323_usb2_power_off,
	.owner = THIS_MODULE,
};

static int gk6323_usb2_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gk6323_usb2_phy *priv;
	struct phy_provider *provider;
	struct phy *phy;
	int i;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	for (i = 0; i < ARRAY_SIZE(priv->ports); i++) {
		priv->ports[i] = devm_platform_ioremap_resource(pdev, i);
		if (IS_ERR(priv->ports[i]))
			return PTR_ERR(priv->ports[i]);
	}
	priv->crg = syscon_regmap_lookup_by_phandle(dev->of_node, "goke,crg-syscon");
	if (IS_ERR(priv->crg))
		return dev_err_probe(dev, PTR_ERR(priv->crg), "failed to get CRG syscon\n");
	priv->peripheral = syscon_regmap_lookup_by_phandle(dev->of_node, "goke,peri-syscon");
	if (IS_ERR(priv->peripheral))
		return dev_err_probe(dev, PTR_ERR(priv->peripheral),
				     "failed to get peripheral syscon\n");

	/* Both host controllers share one PHY core power reference count. */
	phy = devm_phy_create(dev, NULL, &gk6323_usb2_ops);
	if (IS_ERR(phy))
		return dev_err_probe(dev, PTR_ERR(phy), "failed to create USB2 PHY\n");
	phy_set_drvdata(phy, priv);
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(provider);
}

static int histb_usb2_probe(struct platform_device *pdev)
{
	if (of_device_is_compatible(pdev->dev.of_node, "goke,gk6323v100c-usb2-phy"))
		return gk6323_usb2_probe(pdev);
	return mv310_usb2_probe(pdev);
}

static const struct of_device_id mv310_usb2_of_match[] = {
	{ .compatible = "hisilicon,hi3798mv310-usb2-phy" },
	{ .compatible = "goke,gk6323v100c-usb2-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, mv310_usb2_of_match);

static struct platform_driver mv310_usb2_driver = {
	.probe = histb_usb2_probe,
	.driver = {
		.name = "hi3798mv310-usb2-phy",
		.of_match_table = mv310_usb2_of_match,
	},
};
module_platform_driver(mv310_usb2_driver);

MODULE_DESCRIPTION("Hi3798MV310 and GK6323V100C USB2 PHY driver");
MODULE_LICENSE("GPL");
