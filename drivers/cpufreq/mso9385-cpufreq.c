// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 (C2P) CPUFreq & AVS/DVFS Driver
 *
 * Reads the MBoot/OTP AVS mailbox (0x1f200a00..0x1f200a10, magic 0x3697)
 * and eFuse SIDD/OSC words (0x1f0040a0) to select the exact per-bin OPP
 * table (including boost frequency) and drives the ARMPLL glitch-free LPF
 * ramp (0x1f221400, DDS = 0xD8000000 / freq_mhz).
 *
 * Exposes CPUFREQ_IS_COOLING_DEV so the mainline thermal framework can
 * throttle CPU frequency automatically under thermal load.
 */

#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>

/* ARMPLL register offsets relative to 0x1f221400 (RIU bank 0x110a) */
#define REG_ARMPLL_DDS_L	0x140
#define REG_ARMPLL_DDS_H	0x144
#define REG_ARMPLL_LPF_TGT_L	0x148
#define REG_ARMPLL_LPF_TGT_H	0x14c
#define REG_ARMPLL_LPF_TRIG	0x150
#define REG_ARMPLL_LPF_STEP	0x154
#define REG_ARMPLL_LPF_RATE	0x15c
#define REG_ARMPLL_LPF_EN	0x160
#define REG_ARMPLL_LPF_CFG	0x164

/* DVFS mailbox offsets relative to 0x1f200a00 */
#define REG_DVFS_MAGIC		0x00
#define REG_DVFS_CUR_CLK	0x04
#define REG_DVFS_TEMP		0x08
#define REG_DVFS_CFG		0x0c

#define MSO9385_DVFS_MAGIC	0x3697U
#define MSO9385_ARMPLL_NUM	0xd8000000U	/* 3623878656 MHz*DDS */

/* eFuse SIDD/OSC offsets relative to 0x1f0040a0 */
#define REG_EFUSE_CTRL		0x00
#define REG_EFUSE_DATA0		0x10
#define REG_EFUSE_DATA1		0x14

struct mso9385_cpufreq {
	struct device *dev;
	void __iomem *armpll;
	void __iomem *clk_sel;
	void __iomem *mbox;
	void __iomem *efuse;
	struct cpufreq_frequency_table *freq_table;
	struct mutex lock;
	u8 avs_bin;
	u8 power_type;
	u16 sidd;
	u16 osc;
};

static struct mso9385_cpufreq *mso9385_cf;

/*
 * Per-bin OPP tables matching factory hMstarDvfsInfo[0]:
 * - Bin 0 (dedicated CPU buck): 700, 1000, 1200, 1400, 1500 (boost) MHz
 * - Bin 1 (merged CPU/Core rail, CM311-3): 700, 900, 1000, 1200 (boost) MHz
 * - Bin 2 (dedicated CPU buck): 700, 900, 1100, 1350, 1400 (boost) MHz
 */
static struct cpufreq_frequency_table mso9385_bin0_table[] = {
	{ .frequency =  700000 },
	{ .frequency = 1000000 },
	{ .frequency = 1200000 },
	{ .frequency = 1400000 },
	{ .frequency = 1500000, .flags = CPUFREQ_BOOST_FREQ },
	{ .frequency = CPUFREQ_TABLE_END },
};

static struct cpufreq_frequency_table mso9385_bin1_table[] = {
	{ .frequency =  700000 },
	{ .frequency =  900000 },
	{ .frequency = 1000000 },
	{ .frequency = 1200000, .flags = CPUFREQ_BOOST_FREQ },
	{ .frequency = CPUFREQ_TABLE_END },
};

static struct cpufreq_frequency_table mso9385_bin2_table[] = {
	{ .frequency =  700000 },
	{ .frequency =  900000 },
	{ .frequency = 1100000 },
	{ .frequency = 1350000 },
	{ .frequency = 1400000, .flags = CPUFREQ_BOOST_FREQ },
	{ .frequency = CPUFREQ_TABLE_END },
};

static unsigned int mso9385_cpufreq_get(unsigned int cpu)
{
	struct mso9385_cpufreq *cf = mso9385_cf;
	u32 dds, mhz;

	if (!cf)
		return 0;

	dds = readw(cf->armpll + REG_ARMPLL_DDS_L) |
	      ((u32)readw(cf->armpll + REG_ARMPLL_DDS_H) << 16);
	if (!dds)
		return 700000;

	mhz = DIV_ROUND_CLOSEST(MSO9385_ARMPLL_NUM, dds);
	return mhz * 1000U;
}

static int mso9385_cpufreq_set_mhz(struct mso9385_cpufreq *cf, u32 freq_mhz)
{
	u32 dds = MSO9385_ARMPLL_NUM / freq_mhz;
	u16 reg;

	mutex_lock(&cf->lock);

	/* Ensure ARMPLL is selected as CPU clock source */
	if (cf->clk_sel)
		writew(0x0001, cf->clk_sel);

	/* Program glitch-free ARMPLL LPF ramp (matches MHalDvfsCpuClockAdjustment) */
	writew(dds & 0xffff, cf->armpll + REG_ARMPLL_LPF_TGT_L);
	writew(dds >> 16, cf->armpll + REG_ARMPLL_LPF_TGT_H);
	writew(0x0001, cf->armpll + REG_ARMPLL_LPF_EN);
	writew(0x0006, cf->armpll + REG_ARMPLL_LPF_STEP);
	writew(0x0008, cf->armpll + REG_ARMPLL_LPF_RATE);
	reg = readw(cf->armpll + REG_ARMPLL_LPF_CFG);
	writew(reg | BIT(12), cf->armpll + REG_ARMPLL_LPF_CFG);

	writew(0x0000, cf->armpll + REG_ARMPLL_LPF_TRIG);
	writew(0x0001, cf->armpll + REG_ARMPLL_LPF_TRIG);
	usleep_range(200, 400);

	writew(0x0000, cf->armpll + REG_ARMPLL_LPF_TRIG);
	writew(dds & 0xffff, cf->armpll + REG_ARMPLL_DDS_L);
	writew(dds >> 16, cf->armpll + REG_ARMPLL_DDS_H);

	/* Mirror current frequency into MStar DVFS mailbox */
	if (cf->mbox) {
		reg = readw(cf->mbox + REG_DVFS_CUR_CLK);
		reg = (reg & 0xf000) | (freq_mhz & 0x0fff);
		writew(reg, cf->mbox + REG_DVFS_CUR_CLK);
	}

	mutex_unlock(&cf->lock);
	return 0;
}

static int mso9385_cpufreq_target_index(struct cpufreq_policy *policy,
					unsigned int index)
{
	struct mso9385_cpufreq *cf = mso9385_cf;
	u32 freq_khz = policy->freq_table[index].frequency;

	return mso9385_cpufreq_set_mhz(cf, freq_khz / 1000U);
}

static int mso9385_cpufreq_init(struct cpufreq_policy *policy)
{
	struct mso9385_cpufreq *cf = mso9385_cf;

	cpumask_setall(policy->cpus);
	policy->freq_table = cf->freq_table;
	policy->cpuinfo.transition_latency = 400000; /* 400 us */
	policy->boost_enabled = true;

	return 0;
}

static struct cpufreq_driver mso9385_cpufreq_driver = {
	.name		= "mso9385-cpufreq",
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK |
			  CPUFREQ_IS_COOLING_DEV,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= mso9385_cpufreq_target_index,
	.get		= mso9385_cpufreq_get,
	.init		= mso9385_cpufreq_init,
	.set_boost	= cpufreq_boost_set_sw,
	.boost_enabled	= true,
};

static void mso9385_read_avs(struct mso9385_cpufreq *cf)
{
	int i;

	cf->avs_bin = 1;	/* safe merged-rail default (700..1200 MHz) */
	cf->power_type = 2;

	if (cf->mbox) {
		u16 magic = readw(cf->mbox + REG_DVFS_MAGIC);
		u16 cfg = readw(cf->mbox + REG_DVFS_CFG);

		if (magic == MSO9385_DVFS_MAGIC) {
			cf->avs_bin = (cfg >> 2) & 0x3;
			cf->power_type = (cfg >> 8) & 0x3;
		}
	}

	if (cf->efuse) {
		u16 d0, d1;

		writew(0x01ac, cf->efuse + REG_EFUSE_CTRL);
		writew(0x21ac, cf->efuse + REG_EFUSE_CTRL);
		for (i = 0; i < 100; i++) {
			if (!(readw(cf->efuse + REG_EFUSE_CTRL) & BIT(13)))
				break;
			udelay(10);
		}
		d0 = readw(cf->efuse + REG_EFUSE_DATA0);
		d1 = readw(cf->efuse + REG_EFUSE_DATA1);
		cf->sidd = d0 & 0x3ff;
		cf->osc = ((((u32)d1 << 16) | d0) >> 10) & 0x3ff;
	}

	/*
	 * On merged-power boards (power_type == 2) without a separate CPU buck
	 * regulator, restrict frequencies to the safe merged-rail Bin 1 table
	 * (700..1200 MHz @ fixed 1.03V) even if mailbox bin differs.
	 */
	if (cf->power_type == 2 || cf->avs_bin == 1)
		cf->freq_table = mso9385_bin1_table;
	else if (cf->avs_bin == 2)
		cf->freq_table = mso9385_bin2_table;
	else
		cf->freq_table = mso9385_bin0_table;
}

static int mso9385_cpufreq_probe(struct platform_device *pdev)
{
	static const char * const pwr_names[] = { "i2c", "pwm", "merge", "unknown" };
	struct device *dev = &pdev->dev;
	struct mso9385_cpufreq *cf;
	struct resource *res;
	int ret;

	cf = devm_kzalloc(dev, sizeof(*cf), GFP_KERNEL);
	if (!cf)
		return -ENOMEM;

	cf->dev = dev;
	mutex_init(&cf->lock);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	cf->armpll = devm_ioremap(dev, res->start, resource_size(res));
	if (!cf->armpll)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (res) {
		cf->clk_sel = devm_ioremap(dev, res->start, resource_size(res));
		if (!cf->clk_sel)
			return -ENOMEM;
	}

	res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
	if (res) {
		cf->mbox = devm_ioremap(dev, res->start, resource_size(res));
		if (!cf->mbox)
			return -ENOMEM;
	}

	res = platform_get_resource(pdev, IORESOURCE_MEM, 3);
	if (res) {
		cf->efuse = devm_ioremap(dev, res->start, resource_size(res));
		if (!cf->efuse)
			return -ENOMEM;
	}

	mso9385_read_avs(cf);
	mso9385_cf = cf;

	ret = cpufreq_register_driver(&mso9385_cpufreq_driver);
	if (ret) {
		mso9385_cf = NULL;
		return ret;
	}

	dev_info(dev,
		 "MStar MSO9385 CPUFreq ready (bin=%u, power=%s, sidd=%u, osc=%u, cur=%u MHz)\n",
		 cf->avs_bin, pwr_names[cf->power_type & 3],
		 cf->sidd, cf->osc, mso9385_cpufreq_get(0) / 1000U);

	return 0;
}

static void mso9385_cpufreq_remove(struct platform_device *pdev)
{
	cpufreq_unregister_driver(&mso9385_cpufreq_driver);
	mso9385_cf = NULL;
}

static const struct of_device_id mso9385_cpufreq_of_match[] = {
	{ .compatible = "mstar,mso9385-cpufreq" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mso9385_cpufreq_of_match);

static struct platform_driver mso9385_cpufreq_driver_plat = {
	.probe = mso9385_cpufreq_probe,
	.remove = mso9385_cpufreq_remove,
	.driver = {
		.name = "mso9385-cpufreq",
		.of_match_table = mso9385_cpufreq_of_match,
	},
};
module_platform_driver(mso9385_cpufreq_driver_plat);

MODULE_DESCRIPTION("MStar MSO9385 CPUFreq and AVS/DVFS Driver");
MODULE_LICENSE("GPL");
