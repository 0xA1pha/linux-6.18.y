/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MSO9385_IMAGE_DMA_H
#define _MSO9385_IMAGE_DMA_H

#include <linux/device.h>
#include <linux/of_reserved_mem.h>

static inline void mso9385_image_dma_release(void *data)
{
	of_reserved_mem_device_release(data);
}

static inline int mso9385_image_dma_init(struct device *dev)
{
	int ret;

	/* The board's MIU policy can reject writes to general-purpose RAM. */
	ret = of_reserved_mem_device_init(dev);
	if (ret)
		return dev_err_probe(dev, ret, "cannot attach image DMA pool\n");

	return devm_add_action_or_reset(dev, mso9385_image_dma_release, dev);
}

#endif
