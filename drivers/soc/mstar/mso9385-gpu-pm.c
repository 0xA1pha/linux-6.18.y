// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 (C2P) Mali-450 MP3 GPU clock, MIU bridge, and power domain
 *
 * Performs the G3D PLL setup (400..600 MHz via glitch-free LPF ramp), clock
 * ungate, MIU0/MIU1 client unmask, and software reset release required before
 * the mainline Lima DRM driver probes the Mali-450 MP3 core at 0x1f360000.
 * Also registers a CCF clock provider so Lima devfreq can dynamically scale
 * the GPU clock between 400 MHz and 600 MHz.
 */

#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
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
#define REG_G3DPLL_LPF_LOW_L		0x0c0940
#define REG_G3DPLL_LPF_LOW_H		0x0c0944
#define REG_G3DPLL_LPF_HIGH_L		0x0c0948
#define REG_G3DPLL_LPF_HIGH_H		0x0c094c
#define REG_G3DPLL_LPF_TRIG		0x0c0950
#define REG_G3DPLL_954			0x0c0954
#define REG_G3DPLL_95C			0x0c095c
#define REG_G3DPLL_960			0x0c0960
#define REG_G3DPLL_964			0x0c0964
#define REG_G3DPLL_FREQ_L		0x0c0980
#define REG_G3DPLL_FREQ_H		0x0c0984
#define REG_G3DPLL_LATCH		0x0c0988

#define MSO9385_G3DPLL_NUMERATOR	0x6c000000U	/* 1811939328 MHz*DDS */
#define MSO9385_GPU_MIN_MHZ		400U
#define MSO9385_GPU_MAX_MHZ		600U

struct mso9385_gpu_pm {
	struct generic_pm_domain genpd;
	struct clk_hw clk_hw;
	struct mutex lock;
	void __iomem *riu;
	struct device *dev;
	u32 cur_mhz;
};

static inline void riu_update16(void __iomem *base, u32 off, u16 mask, u16 val)
{
	u16 reg = readw(base + off);

	reg = (reg & ~mask) | (val & mask);
	writew(reg, base + off);
}

static unsigned long mso9385_gpu_clk_recalc_rate(struct clk_hw *hw,
						 unsigned long parent_rate)
{
	struct mso9385_gpu_pm *pm = container_of(hw, struct mso9385_gpu_pm, clk_hw);

	return (unsigned long)pm->cur_mhz * 1000000UL;
}

static int mso9385_gpu_clk_determine_rate(struct clk_hw *hw,
					  struct clk_rate_request *req)
{
	unsigned long mhz = DIV_ROUND_CLOSEST(req->rate, 1000000UL);

	if (mhz <= 500)
		req->rate = MSO9385_GPU_MIN_MHZ * 1000000UL;
	else
		req->rate = MSO9385_GPU_MAX_MHZ * 1000000UL;

	return 0;
}

static int mso9385_gpu_clk_set_rate(struct clk_hw *hw, unsigned long rate,
				    unsigned long parent_rate)
{
	struct mso9385_gpu_pm *pm = container_of(hw, struct mso9385_gpu_pm, clk_hw);
	void __iomem *r = pm->riu;
	u32 target_mhz = clamp_t(u32, DIV_ROUND_CLOSEST(rate, 1000000UL),
				 MSO9385_GPU_MIN_MHZ, MSO9385_GPU_MAX_MHZ);
	u32 old_dds, new_dds;

	mutex_lock(&pm->lock);
	if (target_mhz == pm->cur_mhz) {
		mutex_unlock(&pm->lock);
		return 0;
	}

	old_dds = MSO9385_G3DPLL_NUMERATOR / pm->cur_mhz;
	new_dds = MSO9385_G3DPLL_NUMERATOR / target_mhz;

	/* Smooth glitch-free G3DPLL LPF ramp (matches vendor adjust_frequency) */
	writew(old_dds & 0xffff, r + REG_G3DPLL_LPF_LOW_L);
	writew(old_dds >> 16, r + REG_G3DPLL_LPF_LOW_H);
	writew(new_dds & 0xffff, r + REG_G3DPLL_LPF_HIGH_L);
	writew(new_dds >> 16, r + REG_G3DPLL_LPF_HIGH_H);
	riu_update16(r, REG_G3DPLL_LPF_TRIG, BIT(0), 0);
	riu_update16(r, REG_G3DPLL_LPF_TRIG, BIT(0), BIT(0));
	udelay(100);

	pm->cur_mhz = target_mhz;
	mutex_unlock(&pm->lock);

	return 0;
}

static const struct clk_ops mso9385_gpu_clk_ops = {
	.recalc_rate = mso9385_gpu_clk_recalc_rate,
	.determine_rate = mso9385_gpu_clk_determine_rate,
	.set_rate = mso9385_gpu_clk_set_rate,
};

static int mso9385_gpu_power_on(struct generic_pm_domain *domain)
{
	struct mso9385_gpu_pm *pm = container_of(domain, struct mso9385_gpu_pm, genpd);
	void __iomem *r = pm->riu;
	u32 dds;
	u16 shift, val;

	mutex_lock(&pm->lock);

	/* Configure G3D PLL to initial frequency (600 MHz) */
	if (!pm->cur_mhz)
		pm->cur_mhz = MSO9385_GPU_MAX_MHZ;
	dds = MSO9385_G3DPLL_NUMERATOR / pm->cur_mhz;
	writew(dds & 0xffff, r + REG_G3DPLL_FREQ_L);
	writew(dds >> 16, r + REG_G3DPLL_FREQ_H);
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

	/* Complete G3D PLL LPF post-init */
	riu_update16(r, REG_G3DPLL_960, BIT(0), BIT(0));
	riu_update16(r, REG_G3DPLL_954, 0x0007, 0x0006);
	riu_update16(r, REG_G3DPLL_95C, 0x00ff, 0x0008);
	riu_update16(r, REG_G3DPLL_964, BIT(12), BIT(12));

	mutex_unlock(&pm->lock);
	return 0;
}

static int mso9385_gpu_power_off(struct generic_pm_domain *domain)
{
	struct mso9385_gpu_pm *pm = container_of(domain, struct mso9385_gpu_pm, genpd);

	mutex_lock(&pm->lock);
	/* Gate G3D clock while keeping PLL state safe */
	riu_update16(pm->riu, REG_CLKGEN0_G3D, BIT(0), BIT(0));
	mutex_unlock(&pm->lock);
	return 0;
}

static int mso9385_gpu_pm_probe(struct platform_device *pdev)
{
	struct clk_init_data init = {};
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
	pm->cur_mhz = MSO9385_GPU_MAX_MHZ;
	mutex_init(&pm->lock);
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

	init.name = "mso9385-g3dpll";
	init.ops = &mso9385_gpu_clk_ops;
	pm->clk_hw.init = &init;

	ret = devm_clk_hw_register(&pdev->dev, &pm->clk_hw);
	if (ret)
		return ret;

	ret = devm_of_clk_add_hw_provider(&pdev->dev, of_clk_hw_simple_get,
					  &pm->clk_hw);
	if (ret)
		return ret;

	dev_info(&pdev->dev,
		 "MSO9385 Mali-450 GPU power domain & G3DPLL clock ready (%u..%u MHz)\n",
		 MSO9385_GPU_MIN_MHZ, MSO9385_GPU_MAX_MHZ);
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
