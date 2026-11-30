// SPDX-License-Identifier: GPL-2.0-only
/*
 * SoC identification driver for HiSilicon HiSTB and Goke GK6323 platforms.
 *
 * Exposes standardized family, soc_id, and board model metadata through
 * /sys/devices/soc0/.
 */

#include <linux/init.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/sys_soc.h>

struct histb_soc_desc {
	const char *family;
	const char *soc_id;
};

static const struct histb_soc_desc hi3798cv200_desc = {
	.family = "HiSilicon HiSTB",
	.soc_id = "Hi3798CV200",
};

static const struct histb_soc_desc hi3798mv310_desc = {
	.family = "HiSilicon HiSTB",
	.soc_id = "Hi3798MV310",
};

static const struct histb_soc_desc gk6323v100c_desc = {
	.family = "Goke Micro",
	.soc_id = "GK6323V100C",
};

static const struct of_device_id histb_soc_matches[] __initconst = {
	{ .compatible = "hisilicon,hi3798cv200", .data = &hi3798cv200_desc },
	{ .compatible = "hisilicon,hi3798mv310", .data = &hi3798mv310_desc },
	{ .compatible = "goke,gk6323v100c", .data = &gk6323v100c_desc },
	{ /* sentinel */ }
};

static int __init histb_socinfo_init(void)
{
	struct soc_device_attribute *soc_dev_attr;
	const struct histb_soc_desc *desc;
	const struct of_device_id *match;
	struct soc_device *soc_dev;
	struct device_node *root;
	const char *model = NULL;

	root = of_find_node_by_path("/");
	if (!root)
		return 0;

	match = of_match_node(histb_soc_matches, root);
	if (!match) {
		of_node_put(root);
		return 0;
	}

	desc = match->data;
	of_property_read_string(root, "model", &model);
	of_node_put(root);

	soc_dev_attr = kzalloc(sizeof(*soc_dev_attr), GFP_KERNEL);
	if (!soc_dev_attr)
		return -ENOMEM;

	soc_dev_attr->family = desc->family;
	soc_dev_attr->soc_id = desc->soc_id;
	if (model)
		soc_dev_attr->machine = kstrdup(model, GFP_KERNEL);

	soc_dev = soc_device_register(soc_dev_attr);
	if (IS_ERR(soc_dev)) {
		kfree(soc_dev_attr->machine);
		kfree(soc_dev_attr);
		return PTR_ERR(soc_dev);
	}

	pr_info("histb-socinfo: %s %s (%s)\n",
		soc_dev_attr->family, soc_dev_attr->soc_id,
		soc_dev_attr->machine ?: "unknown");

	return 0;
}
subsys_initcall(histb_socinfo_init);
