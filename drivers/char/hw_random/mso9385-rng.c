// SPDX-License-Identifier: GPL-2.0-only
/* MStar MSO9385 register-interface random number generator. */
#include <linux/bitops.h>
#include <linux/hw_random.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#define MSO9385_RNG_REQUEST	BIT(31)
#define MSO9385_RNG_READY	BIT(16)
#define MSO9385_RNG_TIMEOUT_US	1000

struct mso9385_rng {
	void __iomem *base;
	struct hwrng rng;
	u16 previous;
};

static int mso9385_rng_init(struct hwrng *rng)
{
	struct mso9385_rng *priv = container_of(rng, struct mso9385_rng, rng);

	/*
	 * Registration replaces quality=0 with the core's default (normally
	 * 1024). The init callback runs after that normalization, but before
	 * any reads or entropy credit. Keep this uncharacterized source at
	 * zero credit without changing the policy for other hwrng devices.
	 */
	rng->quality = 0;
	priv->previous = readl(priv->base);
	return 0;
}

static u32 mso9385_rng_sample(struct mso9385_rng *priv)
{
	u32 value = readl(priv->base);

	/* HAL_CIPHER_Misc_Random requests a sample by toggling bit 31. */
	writel(value ^ MSO9385_RNG_REQUEST, priv->base);
	return readl(priv->base);
}

static int mso9385_rng_read(struct hwrng *rng, void *data, size_t max,
			    bool wait)
{
	struct mso9385_rng *priv = container_of(rng, struct mso9385_rng, rng);
	u8 *out = data;
	u32 value;
	int ret;

	if (!max)
		return 0;

	/* hwrng core serializes read callbacks, including the previous sample. */
	if (wait) {
		ret = read_poll_timeout(mso9385_rng_sample, value,
			(value & MSO9385_RNG_READY) &&
			(u16)value != priv->previous,
			10, MSO9385_RNG_TIMEOUT_US, false, priv);
		if (ret)
			return ret;
	} else {
		value = mso9385_rng_sample(priv);
		if (!(value & MSO9385_RNG_READY) ||
		    (u16)value == priv->previous)
			return 0;
	}

	/* Preserve the vendor's consecutive-sample rejection and byte order. */
	priv->previous = value;
	out[0] = value;
	if (max == 1)
		return 1;
	out[1] = value >> 8;
	return 2;
}

static int mso9385_rng_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mso9385_rng *priv;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->rng.name = dev_name(dev);
	priv->rng.init = mso9385_rng_init;
	priv->rng.read = mso9385_rng_read;
	/* Admission value only; init sets the actual, zero-credit quality. */
	priv->rng.quality = 1;
	return devm_hwrng_register(dev, &priv->rng);
}

static const struct of_device_id mso9385_rng_of_match[] = {
	{ .compatible = "mstar,mso9385-rng" },
	{ }
};
MODULE_DEVICE_TABLE(of, mso9385_rng_of_match);

static struct platform_driver mso9385_rng_driver = {
	.probe = mso9385_rng_probe,
	.driver = {
		.name = "mso9385-rng",
		.of_match_table = mso9385_rng_of_match,
	},
};
module_platform_driver(mso9385_rng_driver);

MODULE_DESCRIPTION("MStar MSO9385 hardware random number generator");
MODULE_LICENSE("GPL");
