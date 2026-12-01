// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 (C2P) SoC identification driver
 */

#include <linux/bits.h>
#include <linux/export.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/processor.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/sys_soc.h>
#include <soc/mstar/miu.h>

#define PM_TOP_CHIP_ID_REG	0x000
#define PM_TOP_CHIP_REV_REG	0x004

#define MIU_PIPE_PHYS_BASE	0x1f203000
#define MIU_PIPE_SIZE		0x200
#define MIU_PIPE_FLUSH_CTRL	0x114
#define  MIU_PIPE_FLUSH_TRIG	BIT(0)
#define MIU_PIPE_FLUSH_STAT	0x140
#define  MIU_PIPE_FLUSH_DONE	BIT(12)

static void __iomem *miu_pipe_base;
static DEFINE_RAW_SPINLOCK(miu_pipe_lock);

void mstar_flush_miu_pipe(void)
{
	unsigned long flags;
	u16 val;
	int i;

	if (!miu_pipe_base)
		return;

	raw_spin_lock_irqsave(&miu_pipe_lock, flags);
	val = readw(miu_pipe_base + MIU_PIPE_FLUSH_CTRL);
	writew(val & ~MIU_PIPE_FLUSH_TRIG, miu_pipe_base + MIU_PIPE_FLUSH_CTRL);
	val = readw(miu_pipe_base + MIU_PIPE_FLUSH_CTRL);
	writew(val | MIU_PIPE_FLUSH_TRIG, miu_pipe_base + MIU_PIPE_FLUSH_CTRL);
	for (i = 0; i < 10000; i++) {
		if (readw(miu_pipe_base + MIU_PIPE_FLUSH_STAT) & MIU_PIPE_FLUSH_DONE)
			break;
		cpu_relax();
	}
	raw_spin_unlock_irqrestore(&miu_pipe_lock, flags);
}
EXPORT_SYMBOL_GPL(mstar_flush_miu_pipe);

static int mso9385_socinfo_probe(struct platform_device *pdev)
{
	struct soc_device_attribute *attr;
	struct soc_device *soc_dev;
	struct resource *res;
	void __iomem *base;
	u16 chip_id, chip_rev;
	const char *machine = NULL;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (res)
		miu_pipe_base = devm_ioremap(&pdev->dev, res->start,
					     resource_size(res));
	else
		miu_pipe_base = devm_ioremap(&pdev->dev, MIU_PIPE_PHYS_BASE,
					     MIU_PIPE_SIZE);

	chip_id = readw(base + PM_TOP_CHIP_ID_REG);
	chip_rev = readw(base + PM_TOP_CHIP_REV_REG);

	attr = devm_kzalloc(&pdev->dev, sizeof(*attr), GFP_KERNEL);
	if (!attr)
		return -ENOMEM;

	of_property_read_string(of_root, "model", &machine);

	attr->family = "MStar STB";
	attr->machine = machine ? devm_kstrdup(&pdev->dev, machine, GFP_KERNEL) : "MSO9385";
	attr->soc_id = devm_kasprintf(&pdev->dev, GFP_KERNEL, "MSO9385 (C2P id=0x%04x)", chip_id);
	attr->revision = devm_kasprintf(&pdev->dev, GFP_KERNEL, "0x%02x", (chip_rev >> 8) & 0xff);

	soc_dev = soc_device_register(attr);
	if (IS_ERR(soc_dev))
		return PTR_ERR(soc_dev);

	platform_set_drvdata(pdev, soc_dev);
	dev_info(&pdev->dev, "MStar %s rev %s\n", attr->soc_id, attr->revision);

	return 0;
}

static void mso9385_socinfo_remove(struct platform_device *pdev)
{
	struct soc_device *soc_dev = platform_get_drvdata(pdev);

	if (soc_dev)
		soc_device_unregister(soc_dev);
}

static const struct of_device_id mso9385_socinfo_of_match[] = {
	{ .compatible = "mstar,mso9385-socinfo" },
	{ /* sentinel */ }
};

static struct platform_driver mso9385_socinfo_driver = {
	.driver = {
		.name = "mso9385-socinfo",
		.of_match_table = mso9385_socinfo_of_match,
	},
	.probe = mso9385_socinfo_probe,
	.remove = mso9385_socinfo_remove,
};
builtin_platform_driver(mso9385_socinfo_driver);
