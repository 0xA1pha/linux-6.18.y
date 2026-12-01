// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 (C2P) Mali-450 MP3 GPU clock, MIU bridge, and power domain
 *
 * Performs the G3D PLL setup (600 MHz), clock ungate, MIU0/MIU1 client
 * unmask, and software reset release required before the mainline Lima
 * DRM driver probes the Mali-450 MP3 core at 0x1f360000.
 */

#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>

/* Offsets relative to non-PM RIU base 0x1f200000 */
#define REG_CLKGEN0_G3D			0x0014f4
#define REG_MIU0_CFG_454		0x002454
#define REG_MIU0_CFG_5A4		0x0025a4
#define REG_MIU0_CLIENT_MASK		0x003c90
#define REG_MIU1_CLIENT_MASK		0x0e2e40

#define REG_G3D_WRAP_CTRL		0x021000
#define REG_G3D_WRAP_120		0x021120
#define REG_G3D_WRAP_QUEUE		0x021184
#define REG_G3D_WRAP_1A8		0x0211a8
#define REG_G3D_WRAP_MIU0_BASE		0x0211d4
#define REG_G3D_WRAP_MIU1_BASE		0x0211d8
#define REG_G3D_WRAP_1DC		0x0211dc
#define REG_G3D_WRAP_1E0		0x0211e0
#define REG_G3D_WRAP_1EC		0x0211ec

#define REG_G3DPLL_PWR			0x0c0844
#define REG_G3DPLL_954			0x0c0954
#define REG_G3DPLL_95C			0x0c095c
#define REG_G3DPLL_960			0x0c0960
#define REG_G3DPLL_964			0x0c0964
#define REG_G3DPLL_FREQ_L		0x0c0980
#define REG_G3DPLL_FREQ_H		0x0c0984
#define REG_G3DPLL_LATCH		0x0c0988

struct mso9385_gpu_pm {
	struct generic_pm_domain genpd;
	void __iomem *riu;
	struct device *dev;
};

static inline void riu_update16(void __iomem *base, u32 off, u16 mask, u16 val)
{
	u16 reg = readw(base + off);

	reg = (reg & ~mask) | (val & mask);
	writew(reg, base + off);
}

static int mso9385_gpu_power_on(struct generic_pm_domain *domain)
{
	struct mso9385_gpu_pm *pm = container_of(domain, struct mso9385_gpu_pm, genpd);
	void __iomem *r = pm->riu;
	u16 shift, val;

	/* Configure G3D PLL to 600 MHz */
	writew(0x147a, r + REG_G3DPLL_FREQ_L);
	writew(0x002e, r + REG_G3DPLL_FREQ_H);
	riu_update16(r, REG_G3DPLL_LATCH, BIT(0), BIT(0));
	udelay(100);

	/* Program Mali MIU0/MIU1 address window split from MIU0 config */
	writew(0x0000, r + REG_G3D_WRAP_MIU0_BASE);
	shift = (readw(r + REG_MIU0_CFG_5A4) >> 12) & 0xf;
	writew(BIT(shift), r + REG_G3D_WRAP_MIU1_BASE);
	udelay(10);

	writew(0xffff, r + REG_G3D_WRAP_1DC);
	writew(0xffff, r + REG_G3D_WRAP_1E0);
	udelay(10);

	riu_update16(r, REG_G3D_WRAP_1A8, BIT(0), BIT(0));
	riu_update16(r, REG_G3D_WRAP_QUEUE, 0x00e0, 0x0040);

	val = readw(r + REG_MIU0_CFG_454);
	riu_update16(r, REG_G3D_WRAP_1EC, BIT(1), (val & BIT(15)) ? BIT(1) : 0);

	riu_update16(r, REG_G3D_WRAP_120, BIT(8), BIT(8));
	riu_update16(r, REG_G3D_WRAP_CTRL, BIT(8), 0);

	/* Power on G3D PLL and ungate G3D clock */
	riu_update16(r, REG_G3DPLL_PWR, 0xff00, 0);
	udelay(10);
	riu_update16(r, REG_CLKGEN0_G3D, BIT(0), 0);
	udelay(10);

	/* Unmask G3D MIU0/MIU1 clients */
	riu_update16(r, REG_MIU0_CLIENT_MASK, BIT(4), 0);
	riu_update16(r, REG_MIU1_CLIENT_MASK, BIT(0), 0);

	/* Pulse G3D software reset */
	riu_update16(r, REG_G3D_WRAP_CTRL, BIT(0), 0);
	riu_update16(r, REG_G3D_WRAP_CTRL, BIT(0), BIT(0));
	udelay(10);
	riu_update16(r, REG_G3D_WRAP_CTRL, BIT(0), 0);
	udelay(10);

	/* Complete G3D PLL post-init */
	riu_update16(r, REG_G3DPLL_960, BIT(0), BIT(0));
	riu_update16(r, REG_G3DPLL_954, 0x0007, 0x0006);
	riu_update16(r, REG_G3DPLL_95C, 0x00ff, 0x0008);
	riu_update16(r, REG_G3DPLL_964, BIT(12), BIT(12));

	return 0;
}

static int mso9385_gpu_power_off(struct generic_pm_domain *domain)
{
	struct mso9385_gpu_pm *pm = container_of(domain, struct mso9385_gpu_pm, genpd);

	/* Gate G3D clock while keeping PLL state safe */
	riu_update16(pm->riu, REG_CLKGEN0_G3D, BIT(0), BIT(0));
	return 0;
}

static int mso9385_gpu_pm_probe(struct platform_device *pdev)
{
	struct mso9385_gpu_pm *pm;
	struct resource *res;
	int ret;

	pm = devm_kzalloc(&pdev->dev, sizeof(*pm), GFP_KERNEL);
	if (!pm)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;

	/*
	 * The non-PM RIU aperture is shared with UART, FCIE, EMAC, and USB
	 * peripherals, so map it without claiming an exclusive mem region.
	 */
	pm->dev = &pdev->dev;
	pm->riu = devm_ioremap(&pdev->dev, res->start, resource_size(res));
	if (!pm->riu)
		return -ENOMEM;

	pm->genpd.name = "mso9385-gpu";
	pm->genpd.power_on = mso9385_gpu_power_on;
	pm->genpd.power_off = mso9385_gpu_power_off;

	/* Bring GPU up immediately so Lima sees live Mali-450 registers */
	mso9385_gpu_power_on(&pm->genpd);

	ret = pm_genpd_init(&pm->genpd, NULL, false);
	if (ret)
		return ret;

	ret = of_genpd_add_provider_simple(pdev->dev.of_node, &pm->genpd);
	if (ret) {
		pm_genpd_remove(&pm->genpd);
		return ret;
	}

	dev_info(&pdev->dev, "MSO9385 Mali-450 GPU power domain ready (600 MHz)\n");
	return 0;
}

static const struct of_device_id mso9385_gpu_pm_of_match[] = {
	{ .compatible = "mstar,mso9385-gpu-pm" },
	{ /* sentinel */ }
};

static struct platform_driver mso9385_gpu_pm_driver = {
	.driver = {
		.name = "mso9385-gpu-pm",
		.of_match_table = mso9385_gpu_pm_of_match,
	},
	.probe = mso9385_gpu_pm_probe,
};
builtin_platform_driver(mso9385_gpu_pm_driver);
