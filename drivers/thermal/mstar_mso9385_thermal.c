// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 (C2P) On-Chip Thermal Sensor and CPU VSense Monitor
 *
 * - Temperature: PM SAR ADC channel 7 together with the per-chip factory
 *   calibration value in eFuse (0x1f2e2aa0[9:0], fallback 400):
 *     temp_mC = (efuse_ref - sar_raw) * 1250 + 31000
 * - CPU core voltage (VSense): PM SAR ADC channel 0 (0x1f002900[9:0]):
 *     vcpu_mV = (((sar_raw * 3300) + 512) >> 10) + 6
 */

#include <linux/delay.h>
#include <linux/hwmon.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

#include "thermal_hwmon.h"

#define SAR_CTRL0		0x000
#define SAR_CTRL_CH0_SEL	0x008
#define SAR_CTRL_PD		0x040
#define SAR_CTRL_MISC		0x064
#define SAR_CH0_DATA		0x100
#define SAR_CH7_DATA		0x11c

#define SAR_TRIG_TEMP		0x0a20
#define SAR_TRIG_VSENSE		0x0ab0
#define SAR_CH0_SEL_VSENSE	0x0100
#define SAR_TRIG_START		BIT(14)

#define PM_SLEEP_TSEN_CTRL0	0x000	/* 0x1f001c64 */
#define PM_SLEEP_TSEN_CTRL1	0x004	/* 0x1f001c68 */

#define EFUSE_REF_MASK		0x3ff
#define EFUSE_REF_DEFAULT	400

#define MSO9385_TEMP_SAMPLES	4
#define MSO9385_TEMP_BASE_MC	31000
#define MSO9385_TEMP_SLOPE_MC	1250

struct mso9385_thermal {
	struct device *dev;
	void __iomem *sar;
	void __iomem *pm_sleep;
	void __iomem *efuse;
	struct mutex lock;
	u32 efuse_ref;
};

static void mso9385_sar_ensure_powered(struct mso9385_thermal *mt)
{
	if (readw(mt->sar + SAR_CTRL_PD) & BIT(0)) {
		writew(readw(mt->sar + SAR_CTRL_MISC) & ~BIT(7),
		       mt->sar + SAR_CTRL_MISC);
		writew(readw(mt->sar + SAR_CTRL_PD) & ~BIT(0),
		       mt->sar + SAR_CTRL_PD);
		if (mt->pm_sleep) {
			writew(readw(mt->pm_sleep + PM_SLEEP_TSEN_CTRL0) | BIT(15),
			       mt->pm_sleep + PM_SLEEP_TSEN_CTRL0);
			writew(readw(mt->pm_sleep + PM_SLEEP_TSEN_CTRL1) | BIT(8),
			       mt->pm_sleep + PM_SLEEP_TSEN_CTRL1);
		}
	}
}

static int mso9385_thermal_sample_once(struct mso9385_thermal *mt)
{
	int retry;
	u16 val;

	mso9385_sar_ensure_powered(mt);

	for (retry = 0; retry < 2; retry++) {
		writew(SAR_TRIG_TEMP, mt->sar + SAR_CTRL0);
		writew(readw(mt->sar + SAR_CTRL0) | SAR_TRIG_START,
		       mt->sar + SAR_CTRL0);
		usleep_range(500, 1000);
		val = readw(mt->sar + SAR_CH7_DATA) & EFUSE_REF_MASK;
		if (val)
			return val;
	}

	return -EIO;
}

static int mso9385_vsense_read_mv(struct mso9385_thermal *mt, long *mv)
{
	u16 saved_sel;
	int i, sum = 0;

	mutex_lock(&mt->lock);
	mso9385_sar_ensure_powered(mt);
	saved_sel = readw(mt->sar + SAR_CTRL_CH0_SEL);

	writew(SAR_TRIG_VSENSE, mt->sar + SAR_CTRL0);
	writew(SAR_CH0_SEL_VSENSE, mt->sar + SAR_CTRL_CH0_SEL);

	/* Discard first conversion while the SAR CH0 VSense mux settles */
	writew(SAR_TRIG_VSENSE | SAR_TRIG_START, mt->sar + SAR_CTRL0);
	usleep_range(1000, 1500);
	(void)readw(mt->sar + SAR_CH0_DATA);

	for (i = 0; i < MSO9385_TEMP_SAMPLES; i++) {
		writew(SAR_TRIG_VSENSE | SAR_TRIG_START, mt->sar + SAR_CTRL0);
		usleep_range(1000, 1500);
		sum += readw(mt->sar + SAR_CH0_DATA) & EFUSE_REF_MASK;
	}

	writew(saved_sel, mt->sar + SAR_CTRL_CH0_SEL);
	mutex_unlock(&mt->lock);

	if (!sum)
		return -EIO;

	*mv = ((((long)(sum / MSO9385_TEMP_SAMPLES) * 3300L) + 512L) >> 10) + 6L;
	return 0;
}

static int mso9385_thermal_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct mso9385_thermal *mt = thermal_zone_device_priv(tz);
	int i, raw, sum = 0;

	mutex_lock(&mt->lock);
	for (i = 0; i < MSO9385_TEMP_SAMPLES; i++) {
		raw = mso9385_thermal_sample_once(mt);
		if (raw < 0) {
			mutex_unlock(&mt->lock);
			return raw;
		}
		sum += raw;
	}
	mutex_unlock(&mt->lock);

	raw = sum / MSO9385_TEMP_SAMPLES;
	*temp = ((int)mt->efuse_ref - raw) * MSO9385_TEMP_SLOPE_MC +
		MSO9385_TEMP_BASE_MC;

	return 0;
}

static const struct thermal_zone_device_ops mso9385_thermal_ops = {
	.get_temp = mso9385_thermal_get_temp,
};

static umode_t mso9385_vsense_is_visible(const void *drvdata,
					 enum hwmon_sensor_types type,
					 u32 attr, int channel)
{
	if (type == hwmon_in && channel == 0 &&
	    (attr == hwmon_in_input || attr == hwmon_in_label))
		return 0444;
	return 0;
}

static int mso9385_vsense_read(struct device *dev,
			       enum hwmon_sensor_types type,
			       u32 attr, int channel, long *val)
{
	struct mso9385_thermal *mt = dev_get_drvdata(dev);

	if (type == hwmon_in && channel == 0 && attr == hwmon_in_input)
		return mso9385_vsense_read_mv(mt, val);
	return -EOPNOTSUPP;
}

static int mso9385_vsense_read_string(struct device *dev,
				      enum hwmon_sensor_types type,
				      u32 attr, int channel, const char **str)
{
	if (type == hwmon_in && channel == 0 && attr == hwmon_in_label) {
		*str = "vdd_cpu";
		return 0;
	}
	return -EOPNOTSUPP;
}

static const struct hwmon_ops mso9385_vsense_hwmon_ops = {
	.is_visible = mso9385_vsense_is_visible,
	.read = mso9385_vsense_read,
	.read_string = mso9385_vsense_read_string,
};

static const struct hwmon_channel_info *const mso9385_vsense_info[] = {
	HWMON_CHANNEL_INFO(in, HWMON_I_INPUT | HWMON_I_LABEL),
	NULL
};

static const struct hwmon_chip_info mso9385_vsense_chip_info = {
	.ops = &mso9385_vsense_hwmon_ops,
	.info = mso9385_vsense_info,
};

static int mso9385_thermal_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct thermal_zone_device *tz;
	struct device *hwmon_dev;
	struct mso9385_thermal *mt;
	struct resource *res;
	long vcpu_mv = 0;
	int ret, temp;

	mt = devm_kzalloc(dev, sizeof(*mt), GFP_KERNEL);
	if (!mt)
		return -ENOMEM;

	mt->dev = dev;
	mutex_init(&mt->lock);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	mt->sar = devm_ioremap(dev, res->start, resource_size(res));
	if (!mt->sar)
		return -ENOMEM;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (res) {
		mt->pm_sleep = devm_ioremap(dev, res->start, resource_size(res));
		if (!mt->pm_sleep)
			return -ENOMEM;
	}

	res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
	if (res) {
		mt->efuse = devm_ioremap(dev, res->start, resource_size(res));
		if (!mt->efuse)
			return -ENOMEM;
		mt->efuse_ref = readw(mt->efuse) & EFUSE_REF_MASK;
	}
	if (!mt->efuse_ref)
		mt->efuse_ref = EFUSE_REF_DEFAULT;

	tz = devm_thermal_of_zone_register(dev, 0, mt, &mso9385_thermal_ops);
	if (IS_ERR(tz))
		return PTR_ERR(tz);

	ret = devm_thermal_add_hwmon_sysfs(dev, tz);
	if (ret)
		dev_warn(dev, "failed to add hwmon sysfs (%d)\n", ret);

	if (IS_REACHABLE(CONFIG_HWMON)) {
		hwmon_dev = devm_hwmon_device_register_with_info(dev,
				"mso9385_vsense", mt,
				&mso9385_vsense_chip_info, NULL);
		if (IS_ERR(hwmon_dev))
			dev_warn(dev, "failed to register vsense hwmon (%ld)\n",
				 PTR_ERR(hwmon_dev));
	}

	if (mso9385_thermal_get_temp(tz, &temp) == 0) {
		mso9385_vsense_read_mv(mt, &vcpu_mv);
		dev_info(dev, "MStar MSO9385 thermal sensor ready (efuse=%u, temp=%d.%02d C, vcpu=%ld mV)\n",
			 mt->efuse_ref, temp / 1000, abs(temp % 1000) / 10, vcpu_mv);
	}

	return 0;
}

static const struct of_device_id mso9385_thermal_of_match[] = {
	{ .compatible = "mstar,mso9385-thermal" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mso9385_thermal_of_match);

static struct platform_driver mso9385_thermal_driver = {
	.probe = mso9385_thermal_probe,
	.driver = {
		.name = "mso9385-thermal",
		.of_match_table = mso9385_thermal_of_match,
	},
};
module_platform_driver(mso9385_thermal_driver);

MODULE_DESCRIPTION("MStar MSO9385 On-Chip Thermal Sensor Driver");
MODULE_LICENSE("GPL");
