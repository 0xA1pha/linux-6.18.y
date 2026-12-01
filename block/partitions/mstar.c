// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar / MediaTek STB eMMC partition table parser
 *
 * MStar MBoot stores a driver descriptor at LBA 0 (magic 0x1630, optional
 * partition table version 0x2000/0x4000 and partition count at offset 0x12)
 * followed by one 512-byte partition entry per LBA starting at LBA 1
 * (magic 0x5840, start LBA at +0x08, sector count at +0x0c, ASCII name at +0x10).
 */

#include <linux/string.h>
#include "check.h"

#define MSTAR_EMMC_DRIVER_MAGIC		0x1630
#define MSTAR_EMMC_PART_MAGIC		0x5840
#define MSTAR_EMMC_DEFAULT_PARTS	10
#define MSTAR_EMMC_MAX_PARTS		64

struct mstar_emmc_driver_desc {
	__le16 signature;
	__le16 blk_size;
	__le32 blk_count;
	__le16 dev_type;
	__le16 dev_id;
	__le32 data;
	__le16 version;
	__le16 part_count;
} __packed;

struct mstar_emmc_part_entry {
	__le16 signature;
	__le16 pad;
	__le32 map_blk_cnt;
	__le32 start_block;
	__le32 block_count;
	u8 name[32];
	u8 type[32];
} __packed;

int mstar_emmc_partition(struct parsed_partitions *state)
{
	Sector sect;
	unsigned char *data;
	struct mstar_emmc_driver_desc *desc;
	u16 ver, max_parts;
	int slot;

	if (get_capacity(state->disk) < 2)
		return 0;

	data = read_part_sector(state, 0, &sect);
	if (!data)
		return -1;

	desc = (struct mstar_emmc_driver_desc *)data;
	if (le16_to_cpu(desc->signature) != MSTAR_EMMC_DRIVER_MAGIC) {
		put_dev_sector(sect);
		return 0;
	}

	ver = le16_to_cpu(desc->version);
	if (ver == 0x2000 || ver == 0x4000)
		max_parts = le16_to_cpu(desc->part_count);
	else
		max_parts = MSTAR_EMMC_DEFAULT_PARTS;
	put_dev_sector(sect);

	if (max_parts == 0 || max_parts > MSTAR_EMMC_MAX_PARTS)
		max_parts = MSTAR_EMMC_MAX_PARTS;

	/* Verify LBA 1 carries the MStar partition entry signature */
	data = read_part_sector(state, 1, &sect);
	if (!data)
		return -1;

	if (le16_to_cpu(((struct mstar_emmc_part_entry *)data)->signature) !=
	    MSTAR_EMMC_PART_MAGIC) {
		put_dev_sector(sect);
		return 0;
	}
	put_dev_sector(sect);

	for (slot = 1; slot <= max_parts && slot < state->limit; slot++) {
		struct mstar_emmc_part_entry *pe;
		u32 start, count;

		if (slot >= get_capacity(state->disk))
			break;

		data = read_part_sector(state, slot, &sect);
		if (!data)
			return -1;

		pe = (struct mstar_emmc_part_entry *)data;
		if (le16_to_cpu(pe->signature) != MSTAR_EMMC_PART_MAGIC) {
			put_dev_sector(sect);
			break;
		}

		start = le32_to_cpu(pe->start_block);
		count = le32_to_cpu(pe->block_count);
		if (count) {
			put_partition(state, slot, start, count);
			strscpy(state->parts[slot].info.volname, pe->name,
				min(sizeof(state->parts[slot].info.volname),
				    sizeof(pe->name)));
			state->parts[slot].has_info = true;
		}

		put_dev_sector(sect);
	}

	strlcat(state->pp_buf, "\n", PAGE_SIZE);
	return 1;
}
