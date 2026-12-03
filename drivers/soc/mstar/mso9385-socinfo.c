// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 (C2P) SoC identification driver
 */

#include <linux/align.h>
#include <linux/bits.h>
#include <linux/export.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/processor.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/sys_soc.h>
#include <soc/mstar/miu.h>

#define PM_TOP_CHIP_ID_REG	0x000
#define PM_TOP_CHIP_REV_REG	0x004

#define MIU0_CPU_PHYS_BASE	0x20000000ULL
#define MIU0_PROTECT_PHYS_BASE	0x1f202400
#define MIU0_PROTECT_SIZE	0x200
#define MIU0_PROTECT_START(i)	(0x180 + (i) * 8)
#define MIU0_PROTECT_END(i)	(0x184 + (i) * 8)
#define MIU0_PROTECT_HI		0x1a0
#define MIU0_PROTECT_EN		0x1a4
#define MIU0_PROTECT_LOG_CLR	0x1bc
#define MIU0_PROTECT_GRAN	0x2000ULL	/* 8 KiB units */
#define MIU0_PROTECT_BLOCKS	4

#define MIU_PIPE_PHYS_BASE	0x1f203000
#define MIU_PIPE_SIZE		0x200
#define MIU_PIPE_FLUSH_CTRL	0x114
#define  MIU_PIPE_FLUSH_TRIG	BIT(0)
#define MIU_PIPE_FLUSH_STAT	0x140
#define  MIU_PIPE_FLUSH_DONE	BIT(12)

static void __iomem *miu_pipe_base;
static void __iomem *miu0_prot_base;
static DEFINE_RAW_SPINLOCK(miu_pipe_lock);
static DEFINE_RAW_SPINLOCK(miu0_prot_lock);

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

static int mstar_miu_unprotect_range_locked(u64 start_miu, u64 end_miu)
{
	u16 en = readw(miu0_prot_base + MIU0_PROTECT_EN);
	u16 hi = readw(miu0_prot_base + MIU0_PROTECT_HI);
	int changed = 0;
	int i;

	for (i = 0; i < MIU0_PROTECT_BLOCKS; i++) {
		u16 s_lo, e_lo, new_s_lo, new_e_lo;
		u64 s_hi, e_hi, blk_start, blk_end, new_start, new_end;
		bool disable_blk = false;

		if (!(en & BIT(i)))
			continue;

		s_lo = readw(miu0_prot_base + MIU0_PROTECT_START(i));
		e_lo = readw(miu0_prot_base + MIU0_PROTECT_END(i));
		s_hi = (hi >> (4 * i)) & 0x3;
		e_hi = (hi >> (4 * i + 2)) & 0x3;
		blk_start = (s_hi << 29) + ((u64)s_lo << 13);
		blk_end = (e_hi << 29) + (((u64)e_lo + 1) << 13);

		if (end_miu <= blk_start || start_miu >= blk_end)
			continue;

		new_start = blk_start;
		new_end = blk_end;
		if (start_miu <= blk_start && end_miu >= blk_end) {
			disable_blk = true;
		} else if (start_miu > blk_start && end_miu >= blk_end) {
			new_end = start_miu;
		} else if (start_miu <= blk_start && end_miu < blk_end) {
			new_start = end_miu;
		} else {
			/* Interior hole not directly representable in-place */
			continue;
		}

		/* Disable block while updating bounds (matches HAL_MIU_Protect) */
		en &= ~BIT(i);
		writew(en, miu0_prot_base + MIU0_PROTECT_EN);

		if (!disable_blk) {
			s_hi = (new_start >> 29) & 0x3;
			e_hi = ((new_end - 1) >> 29) & 0x3;
			new_s_lo = (new_start >> 13) & 0xffff;
			new_e_lo = ((new_end >> 13) - 1) & 0xffff;

			hi &= ~(0xf << (4 * i));
			hi |= (s_hi << (4 * i)) | (e_hi << (4 * i + 2));
			writew(hi, miu0_prot_base + MIU0_PROTECT_HI);
			writew(new_s_lo, miu0_prot_base + MIU0_PROTECT_START(i));
			writew(new_e_lo, miu0_prot_base + MIU0_PROTECT_END(i));

			en |= BIT(i);
			writew(en, miu0_prot_base + MIU0_PROTECT_EN);
		}

		writew(readw(miu0_prot_base + MIU0_PROTECT_LOG_CLR) | BIT(0),
		       miu0_prot_base + MIU0_PROTECT_LOG_CLR);
		writew(readw(miu0_prot_base + MIU0_PROTECT_LOG_CLR) & ~BIT(0),
		       miu0_prot_base + MIU0_PROTECT_LOG_CLR);

		pr_info("mso9385-miu: trimmed protect block %d: PA %#llx..%#llx -> %s (%#llx..%#llx)\n",
			i, blk_start + MIU0_CPU_PHYS_BASE,
			blk_end + MIU0_CPU_PHYS_BASE,
			disable_blk ? "disabled" : "active",
			new_start + MIU0_CPU_PHYS_BASE,
			new_end + MIU0_CPU_PHYS_BASE);
		changed = 1;
	}

	return changed;
}

int mstar_miu_unprotect_range(phys_addr_t start_pa, phys_addr_t end_pa)
{
	unsigned long flags;
	u64 start_miu, end_miu;
	int ret;

	if (!miu0_prot_base)
		return -ENODEV;
	if (end_pa <= start_pa || start_pa < MIU0_CPU_PHYS_BASE)
		return -EINVAL;

	start_miu = ALIGN_DOWN(start_pa - MIU0_CPU_PHYS_BASE, MIU0_PROTECT_GRAN);
	end_miu = ALIGN(end_pa - MIU0_CPU_PHYS_BASE, MIU0_PROTECT_GRAN);

	raw_spin_lock_irqsave(&miu0_prot_lock, flags);
	ret = mstar_miu_unprotect_range_locked(start_miu, end_miu);
	raw_spin_unlock_irqrestore(&miu0_prot_lock, flags);

	return ret;
}
EXPORT_SYMBOL_GPL(mstar_miu_unprotect_range);

static void mso9385_unprotect_dt_reserved(void)
{
	struct device_node *rmem, *child;
	bool progress;
	int pass;

	rmem = of_find_node_by_path("/reserved-memory");
	if (!rmem)
		return;

	/* Repeat passes so adjacent reserved pools trim a protect block in any DT order */
	for (pass = 0; pass < 8; pass++) {
		progress = false;
		for_each_available_child_of_node(rmem, child) {
			struct resource res;

			if (of_address_to_resource(child, 0, &res))
				continue;
			if (mstar_miu_unprotect_range(res.start, res.end + 1) > 0)
				progress = true;
		}
		if (!progress)
			break;
	}

	of_node_put(rmem);
}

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

	miu0_prot_base = devm_ioremap(&pdev->dev, MIU0_PROTECT_PHYS_BASE,
				      MIU0_PROTECT_SIZE);
	if (miu0_prot_base)
		mso9385_unprotect_dt_reserved();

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
