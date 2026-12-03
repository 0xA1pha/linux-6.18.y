// SPDX-License-Identifier: GPL-2.0-only
/* MSO9385 GPD PNG decoder. Register offsets and sequencing are from the
 * board's utpa2k.ko (gpd_reg_*, PngProcess and gpdinflate).
 */
#include <linux/bitfield.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/dma-direct.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <soc/mstar/miu.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-vmalloc.h>

#define GPD_PNG_FOURCC v4l2_fourcc('P', 'N', 'G', ' ')
#define GPD_MAX_DIM		8191U
#define GPD_MAX_PNG		(SZ_4M - 64)
#define GPD_MAX_PIXELS_BYTES	SZ_8M
#define GPD_WORK_SIZE		SZ_1M
#define GPD_BITSTREAM_PAD	32
#define GPD_TIMEOUT_MS		10000
#define GPD_MIU0_PHYS		0x20000000ULL

#define GPD_CTRL		0x000
#define GPD_BSADDR_GO		BIT(2)
#define GPD_RESET		BIT(3)
#define GPD_PNG_GO		BIT(4)
#define GPD_BLOCK_GO		BIT(5)
#define GPD_IFIFO_EMPTY		BIT(13)
#define GPD_BITPOS_DSIZE	0x004
#define GPD_PITCH		0x00c
#define GPD_WIDTH		0x010
#define GPD_HEIGHT		0x014
#define GPD_BSTART		0x018
#define GPD_BEND		0x020
#define GPD_ISTART		0x028
#define GPD_SPARE1		0x030
#define GPD_BOFFSET		0x038
#define GPD_ROI_ALPHA		0x054
#define GPD_BLK_STATUS		0x060
#define GPD_BLK_DONE		BIT(0)
#define GPD_OUTPUT_MODE		GENMASK(5, 3)
#define GPD_ENABLE		0x068
#define GPD_MIU_EMPTY		BIT(8)
#define GPD_EOB_SCA_LSIZE	0x06c
#define GPD_EOB			BIT(15)
#define GPD_LTABLE_SIZE		GENMASK(8, 0)
#define GPD_SCAN_FLAGS		GENMASK(14, 10)
#define GPD_SCAN_WIDTH		0x0e8
#define GPD_SCAN_HEIGHT		0x104
#define GPD_MINCODE_VALID	0x120
#define GPD_PNG_TYPE		0x128
#define GPD_PNG_DONE		BIT(1)
#define GPD_PNG_COLOUR		GENMASK(4, 2)
#define GPD_PNG_DEPTH		GENMASK(13, 11)
#define GPD_PNG_DEPTH_8		3
#define GPD_PNG_COMPRESS	GENMASK(10, 9)
#define GPD_FRUN_CNT		0x140
#define GPD_STATUS		0x14c
#define GPD_PGEND		GENMASK(14, 13)
#define GPD_CBUF_BASE		0x168
#define GPD_ZBUF_BASE		0x170
#define GPD_INT_CTRL		0x180
#define GPD_INT_MASK		GENMASK(4, 0)
#define GPD_SCALE		0x184
#define GPD_SCALE_EN		BIT(13)
#define GPD_LTABLE		0x1a4
#define GPD_DTABLE		0x1ac
#define GPD_FIFO_POP(n)		(0x240 + 4 * ((n) - 1))

#define GPD_MIU_CLIENT		BIT(3) /* bit 11 in the shared RIU word */
#define GPD_MAX_BITS		15
#define GPD_LIT_COUNT		288
#define GPD_DIST_COUNT		32
#define PNG_PLTE 0x504c5445U
#define PNG_TRNS 0x74524e53U
#define PNG_IHDR 0x49484452U
#define PNG_IDAT 0x49444154U
#define PNG_IEND 0x49454e44U

struct gpd_png_image {
	u32 width, height;
	u8 colour, channels;
	u32 zlib_bytes;
};

struct gpd_dev {
	struct device *dev;
	void __iomem *regs;
	void __iomem *clock;
	void __iomem *miu_select;
	void __iomem *miu_mask[2];
	void *workspace;
	dma_addr_t workspace_dma;
	u32 workspace_bus;
	struct mutex lock;
	struct work_struct work;
	bool removing;
	struct v4l2_device v4l2;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m;
};

struct gpd_ctx {
	struct v4l2_fh fh;
	struct gpd_dev *gpd;
	struct v4l2_pix_format out, cap;
	u32 sequence;
	bool aborting;
};

static struct gpd_ctx *to_ctx(void *priv)
{
	return container_of(priv, struct gpd_ctx, fh);
}

/* RIU registers hold 16 bits at four-byte intervals. Only touch the
 * second word of a field when the field actually crosses the split.
 */
static void gpd_update(struct gpd_dev *gpd, u16 reg, u32 mask, u32 value)
{
	if (mask & 0xffff) {
		u16 lo = readw(gpd->regs + reg);

		writew((lo & ~mask) | (value & mask), gpd->regs + reg);
	}
	if (mask >> 16) {
		u16 hi = readw(gpd->regs + reg + 4);

		writew((hi & ~(mask >> 16)) | ((value & mask) >> 16),
		       gpd->regs + reg + 4);
	}
}

static void gpd_toggle(struct gpd_dev *gpd, u16 bit)
{
	writew(readw(gpd->regs + GPD_CTRL) ^ bit, gpd->regs + GPD_CTRL);
}

static void gpd_miu_client(void __iomem *reg, bool set)
{
	u8 val = readb(reg + 1);

	writeb((val & ~GPD_MIU_CLIENT) | (set ? GPD_MIU_CLIENT : 0), reg + 1);
}

/* drv_gpd_Init and hal_gpd_SetMIUProtectMask */
static void gpd_reset(struct gpd_dev *gpd)
{
	unsigned int i;

	gpd_miu_client(gpd->miu_mask[1], true);
	gpd_miu_client(gpd->miu_mask[0], true);
	for (i = 0; i < 3; i++)
		gpd_update(gpd, GPD_CTRL, GPD_RESET, GPD_RESET);
	gpd_update(gpd, GPD_CTRL, GPD_RESET, 0);
}

static int gpd_miu0(struct device *dev, dma_addr_t dma, size_t size, u32 *bus)
{
	phys_addr_t phys = dma_to_phys(dev, dma);
	u64 offset = phys - GPD_MIU0_PHYS;

	if (offset >= BIT_ULL(31) || size > BIT_ULL(31) - offset)
		return -ERANGE;
	*bus = offset;
	return 0;
}

static bool png_letter(u8 c)
{
	return (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z');
}

static int gpd_parse_png(const u8 *data, size_t size, struct gpd_png_image *im,
			 u8 *zlib)
{
	static const u8 sig[] = { 137, 'P', 'N', 'G', 13, 10, 26, 10 };
	bool idat = false, ended_idat = false;
	size_t pos = sizeof(sig);

	im->zlib_bytes = 0;
	if (size < sizeof(sig) || size > GPD_MAX_PNG || memcmp(data, sig, sizeof(sig)))
		return -EINVAL;
	while (size - pos >= 12) {
		const u8 *c = data + pos, *payload = c + 8;
		u32 len = get_unaligned_be32(c);
		u32 type = get_unaligned_be32(c + 4);
		u32 expected_crc, crc;
		u8 name[4], ihdr[13];
		unsigned int i;

		if (len > size - pos - 12 || (type == PNG_IHDR) != (pos == sizeof(sig)))
			return -EINVAL;
		put_unaligned_be32(type, name);
		for (i = 0; i < sizeof(name); i++)
			if (!png_letter(name[i]))
				return -EINVAL;
		if (name[2] & 0x20)
			return -EINVAL;
		expected_crc = get_unaligned_be32(payload + len);
		if (idat && type != PNG_IDAT)
			ended_idat = true;
		if (type == PNG_IDAT) {
			if (ended_idat)
				return -EINVAL;
			/* Inspect the exact bytes DMA will read, even if the mapped
			 * OUTPUT buffer is modified after it has been queued.
			 */
			memcpy(zlib + im->zlib_bytes, payload, len);
			payload = zlib + im->zlib_bytes;
			im->zlib_bytes += len;
			idat = true;
		} else if (type == PNG_IHDR) {
			if (len != sizeof(ihdr))
				return -EINVAL;
			memcpy(ihdr, payload, len);
			payload = ihdr;
		}
		crc = crc32_le(~0U, name, sizeof(name));
		if ((crc32_le(crc, payload, len) ^ ~0U) != expected_crc)
			return -EBADMSG;

		switch (type) {
		case PNG_IHDR:
			im->width = get_unaligned_be32(ihdr);
			im->height = get_unaligned_be32(ihdr + 4);
			im->colour = ihdr[9];
			if (!im->width || !im->height || im->width > GPD_MAX_DIM ||
			    im->height > GPD_MAX_DIM)
				return -EINVAL;
			if (ihdr[8] != 8 || ihdr[10] || ihdr[11] || ihdr[12])
				return -EOPNOTSUPP;
			switch (im->colour) {
			case 0: im->channels = 1; break;
			case 2: im->channels = 3; break;
			case 4: im->channels = 2; break;
			case 6: im->channels = 4; break;
			default: return -EOPNOTSUPP;
			}
			break;
		case PNG_IDAT:
			break;
		case PNG_IEND:
			return !len && pos + 12 == size && im->zlib_bytes >= 7 ? 0 : -EINVAL;
		case PNG_PLTE:
			if (idat || !len || len > 768 || len % 3 || !(im->colour & 2))
				return -EINVAL;
			break;
		case PNG_TRNS:
			return -EOPNOTSUPP;
		default:
			if (!(name[0] & 0x20))
				return -EOPNOTSUPP;
			break;
		}
		pos += len + 12;
	}
	return -EINVAL;
}

struct gpd_bits {
	const u8 *data;
	u32 pos;
	u32 end;
};

struct gpd_huffman {
	u16 count[GPD_MAX_BITS + 1];
	u16 first[GPD_MAX_BITS + 1];
	u16 base[GPD_MAX_BITS + 1];
	u16 symbol[GPD_LIT_COUNT + 1]; /* one spare for the final table write */
	u16 used;
	u16 valid;
	u8 max_len;
};

struct gpd_deflate {
	struct gpd_huffman lit, dist;
	u8 lengths[GPD_LIT_COUNT + GPD_DIST_COUNT];
};

/* Padded before use, including for the final unaligned load. */
static u32 gpd_bits_peek(const struct gpd_bits *bits)
{
	return get_unaligned_le32(bits->data + bits->pos / 8) >> (bits->pos % 8);
}

static int gpd_bits_get(struct gpd_bits *bits, unsigned int n)
{
	u32 val;

	if (n > bits->end - bits->pos)
		return -EBADMSG;
	val = gpd_bits_peek(bits) & (BIT(n) - 1);
	bits->pos += n;
	return val;
}

static int gpd_huff_build(struct gpd_huffman *h, const u8 *lens,
			  unsigned int n, bool complete)
{
	u16 next[GPD_MAX_BITS + 1];
	unsigned int i, len, code = 0, base = 0;

	memset(h->count, 0, sizeof(h->count));
	h->max_len = 0;
	h->valid = 0;
	for (i = 0; i < n; i++)
		if (lens[i])
			h->count[lens[i]]++;
	for (len = 1; len <= GPD_MAX_BITS; len++) {
		code = (code + h->count[len - 1]) << 1;
		h->first[len] = code;
		h->base[len] = base;
		next[len] = base;
		base += h->count[len];
		if (h->count[len]) {
			h->max_len = len;
			h->valid |= BIT(len - 1);
		}
		if (code + h->count[len] > BIT(len))
			return -EBADMSG;
	}
	if (code + h->count[GPD_MAX_BITS] != BIT(GPD_MAX_BITS) &&
	    (complete || h->max_len > 1))
		return -EBADMSG;
	for (i = 0; i < n; i++)
		if (lens[i])
			h->symbol[next[lens[i]]++] = i;
	h->used = base;
	h->symbol[base] = 0;
	return 0;
}

static int gpd_huff_symbol(struct gpd_bits *bits, const struct gpd_huffman *h)
{
	unsigned int len, code = 0, val = gpd_bits_peek(bits);
	unsigned int max_len = min_t(u32, h->max_len, bits->end - bits->pos);

	for (len = 1; len <= max_len; len++, val >>= 1) {
		unsigned int idx;

		code = (code << 1) | (val & 1);
		idx = code - h->first[len];
		if (idx < h->count[len]) {
			bits->pos += len;
			return h->symbol[h->base[len] + idx];
		}
	}
	return -EBADMSG;
}

static void gpd_huff_fixed(struct gpd_deflate *deflate)
{
	u8 *lens = deflate->lengths;

	memset(lens, 8, 144);
	memset(lens + 144, 9, 112);
	memset(lens + 256, 7, 24);
	memset(lens + 280, 8, 8);
	gpd_huff_build(&deflate->lit, lens, GPD_LIT_COUNT, true);
	memset(lens, 5, GPD_DIST_COUNT);
	gpd_huff_build(&deflate->dist, lens, GPD_DIST_COUNT, true);
}

static int gpd_huff_dynamic(struct gpd_bits *bits, struct gpd_deflate *deflate)
{
	static const u8 order[] = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5,
				   11, 4, 12, 3, 13, 2, 14, 1, 15};
	u8 clens[ARRAY_SIZE(order)] = {};
	u8 *lens = deflate->lengths;
	unsigned int nlit, ndist, nclen, i;
	int v, ret;

	v = gpd_bits_get(bits, 14);
	if (v < 0)
		return v;
	nlit = 257 + (v & 31);
	ndist = 1 + ((v >> 5) & 31);
	nclen = 4 + (v >> 10);
	if (nlit > 286 || ndist > 30)
		return -EBADMSG;
	for (i = 0; i < nclen; i++) {
		v = gpd_bits_get(bits, 3);
		if (v < 0)
			return v;
		clens[order[i]] = v;
	}
	ret = gpd_huff_build(&deflate->lit, clens, ARRAY_SIZE(clens), true);
	if (ret)
		return ret;
	for (i = 0; i < nlit + ndist;) {
		unsigned int extra, count;
		u8 len = 0;

		v = gpd_huff_symbol(bits, &deflate->lit);
		if (v < 0)
			return v;
		if (v < 16) {
			lens[i++] = v;
			continue;
		}
		if (v == 16) {
			if (!i)
				return -EBADMSG;
			len = lens[i - 1];
		}
		extra = v == 18 ? 7 : v - 14;
		count = v == 18 ? 11 : 3;
		v = gpd_bits_get(bits, extra);
		if (v < 0)
			return v;
		count += v;
		if (count > nlit + ndist - i)
			return -EBADMSG;
		memset(lens + i, len, count);
		i += count;
	}
	if (!lens[256])
		return -EBADMSG;
	ret = gpd_huff_build(&deflate->lit, lens, nlit, false);
	if (ret)
		return ret;
	return gpd_huff_build(&deflate->dist, lens + nlit, ndist, false);
}

static int gpd_check_job(struct gpd_ctx *ctx, unsigned long deadline)
{
	if (READ_ONCE(ctx->gpd->removing) || READ_ONCE(ctx->aborting))
		return -ECANCELED;
	return time_after_eq(jiffies, deadline) ? -ETIMEDOUT : 0;
}

/* Validate the output extent and LZ77 window before the engine can execute
 * the block. No bytes are expanded and no pixels are generated here.
 */
static int gpd_check_codes(struct gpd_ctx *ctx, struct gpd_bits *bits,
			   const struct gpd_deflate *deflate, u32 *out, u32 limit,
			   u32 window, unsigned long deadline)
{
	unsigned int budget = 4096;

	for (;;) {
		unsigned int length, distance, extra;
		int v = gpd_huff_symbol(bits, &deflate->lit);

		if (v < 0)
			return v;
		if (v == 256)
			return 0;
		if (v < 256) {
			length = 1;
		} else {
			if (v > 285)
				return -EBADMSG;
			if (v < 265) {
				length = v - 254;
			} else if (v == 285) {
				length = 258;
			} else {
				v -= 257;
				extra = (v >> 2) - 1;
				length = 3 + ((4 + (v & 3)) << extra);
				v = gpd_bits_get(bits, extra);
				if (v < 0)
					return v;
				length += v;
			}
			v = gpd_huff_symbol(bits, &deflate->dist);
			if (v < 0 || v >= 30)
				return -EBADMSG;
			if (v < 4) {
				distance = v + 1;
			} else {
				extra = (v >> 1) - 1;
				distance = 1 + ((2 + (v & 1)) << extra);
				v = gpd_bits_get(bits, extra);
				if (v < 0)
					return v;
				distance += v;
			}
			if (distance > min(*out, window))
				return -EBADMSG;
		}
		if (length > limit - *out)
			return -EBADMSG;
		*out += length;
		if (!--budget) {
			v = gpd_check_job(ctx, deadline);
			if (v)
				return v;
			cond_resched();
			budget = 4096;
		}
	}
}

struct gpd_table_field {
	u16 reg;
	u8 shift;
};

/* reg_png_{lbase,mincode} and reg_png_{dbase,2_mincode}. The index
 * denotes the canonical code length, starting with length 2 for bases
 * (length 1 starts at index zero) or length 1 for minimum codes.
 */
static const struct gpd_table_field gpd_lbase[] = {
	{0x0b0, 0}, {0x0b0, 9}, {0x0b4, 2}, {0x0b8, 0}, {0x0b8, 9},
	{0x0bc, 2}, {0x0c0, 0}, {0x0c0, 9}, {0x0c4, 2}, {0x0c8, 0},
	{0x0c8, 9}, {0x0cc, 2}, {0x0d0, 0}, {0x0d0, 9},
};
static const struct gpd_table_field gpd_dbase[] = {
	{0x0d4, 2}, {0x0d4, 7}, {0x0d8, 0}, {0x0d8, 5}, {0x0d8, 10},
	{0x0d8, 15}, {0x0dc, 4}, {0x0dc, 9}, {0x0e0, 0}, {0x0e0, 5},
	{0x0e0, 10}, {0x0e0, 15}, {0x0e4, 4}, {0x0e4, 9},
};
static const struct gpd_table_field gpd_lmin[] = {
	{0x060, 1}, {0x060, 2}, {0x060, 4}, {0x060, 7}, {0x060, 11},
	{0x064, 0}, {0x064, 6}, {0x070, 0}, {0x070, 8}, {0x074, 1},
	{0x078, 0}, {0x078, 11}, {0x080, 0}, {0x080, 13}, {0x088, 0},
};
static const struct gpd_table_field gpd_dmin[] = {
	{0x088, 15}, {0x08c, 0}, {0x08c, 2}, {0x08c, 5}, {0x08c, 9},
	{0x090, 0}, {0x090, 6}, {0x090, 13}, {0x094, 5}, {0x098, 0},
	{0x098, 10}, {0x0a0, 0}, {0x0a0, 12}, {0x0a8, 0}, {0x0a8, 14},
};

static void gpd_load_huff(struct gpd_dev *gpd, const struct gpd_huffman *h,
			  bool distance, bool fixed)
{
	const struct gpd_table_field *base = distance ? gpd_dbase : gpd_lbase;
	const struct gpd_table_field *mincode = distance ? gpd_dmin : gpd_lmin;
	unsigned int i, width = distance ? 5 : 9;
	unsigned int shift = distance ? 15 : 0;
	u16 reg = distance ? GPD_DTABLE : GPD_LTABLE;

	if (!fixed || !distance) {
		for (i = 0; i < ARRAY_SIZE(gpd_lbase); i++) {
			u32 index = i + 2 <= h->max_len + 1 ? h->base[i + 2] : 0;

			gpd_update(gpd, base[i].reg, GENMASK(width - 1, 0) << base[i].shift,
				   index << base[i].shift);
		}
		gpd_update(gpd, GPD_MINCODE_VALID, GENMASK(14, 0) << shift,
			   h->valid << shift);
		for (i = 0; i < h->used; i += 2)
			gpd_update(gpd, reg, GENMASK(2 * width - 1, 0),
				   h->symbol[i] | (h->symbol[i + 1] << width));
	}
	for (i = 0; i < GPD_MAX_BITS; i++) {
		u32 first = (!fixed || !distance) && i < h->max_len ? h->first[i + 1] : 0;

		gpd_update(gpd, mincode[i].reg, GENMASK(i, 0) << mincode[i].shift,
			   first << mincode[i].shift);
	}
}

static int gpd_wait(struct gpd_ctx *ctx, u16 reg, u16 mask, u16 value,
		    unsigned long deadline)
{
	struct gpd_dev *gpd = ctx->gpd;
	int ret;

	for (;;) {
		ret = gpd_check_job(ctx, deadline);
		if (ret)
			return ret;
		if ((readw(gpd->regs + reg) & mask) == value)
			return 0;
		usleep_range(10, 30);
	}
}

/* Match PngProcess's read_fifo advancement. Software can validate/build
 * tables ahead of the engine, but only the RIU port advances its cursor.
 */
static int gpd_fifo_header(struct gpd_ctx *ctx, struct gpd_bits *bits,
			   u32 end, unsigned long deadline)
{
	while (bits->pos < end) {
		unsigned int n = min(16U, end - bits->pos);
		int ret = gpd_wait(ctx, GPD_CTRL, GPD_IFIFO_EMPTY, 0, deadline);
		u16 expected, actual;

		if (ret)
			return ret;
		expected = gpd_bits_get(bits, n);
		actual = readw(ctx->gpd->regs + GPD_FIFO_POP(n)) & (BIT(n) - 1);
		if (actual != expected) {
			dev_err_ratelimited(ctx->gpd->dev,
				"FIFO at bit %u (%u bits): got %#x, expected %#x\n",
				bits->pos - n, n, actual, expected);
			return -EIO;
		}
	}
	return 0;
}

static int gpd_run_blocks(struct gpd_ctx *ctx, const struct gpd_png_image *im,
			 const u8 *data, struct gpd_deflate *deflate,
			 unsigned long deadline)
{
	struct gpd_dev *gpd = ctx->gpd;
	struct gpd_bits bits = { .data = data, .end = (im->zlib_bytes - 4) * 8 };
	u32 limit = (im->width * im->channels + 1) * im->height;
	u32 window = 1U << ((data[0] >> 4) + 8), out = 0;
	int ret, header, previous = -1;

	ret = gpd_fifo_header(ctx, &bits, 16, deadline);
	if (ret)
		return ret;
	do {
		struct gpd_bits fifo = bits;
		unsigned int type, payload;

		ret = gpd_check_job(ctx, deadline);
		if (ret)
			return ret;
		header = gpd_bits_get(&bits, 3);
		if (header < 0)
			return header;
		type = header >> 1;
		switch (type) {
		case 0: {
			int len, nlen;

			/* Hardware consumes LEN, NLEN and the stored bytes itself. */
			bits.pos = ALIGN(bits.pos, 8);
			payload = bits.pos;
			len = gpd_bits_get(&bits, 16);
			nlen = gpd_bits_get(&bits, 16);
			if (len < 0 || nlen < 0 || (len ^ nlen) != 0xffff ||
			    len > limit - out || len > (bits.end - bits.pos) / 8)
				return -EBADMSG;
			bits.pos += len * 8;
			out += len;
			break;
		}
		case 1:
		case 2:
			if (type == 1) {
				if (previous != 1)
					gpd_huff_fixed(deflate);
			} else {
				ret = gpd_huff_dynamic(&bits, deflate);
				if (ret)
					return ret;
			}
			payload = bits.pos;
			ret = gpd_check_codes(ctx, &bits, deflate, &out, limit, window,
					      deadline);
			if (ret)
				return ret;
			break;
		default:
			return -EBADMSG;
		}

		if ((header & 1) && (out != limit || ALIGN(bits.pos, 8) != bits.end))
			return -EBADMSG;
		ret = gpd_fifo_header(ctx, &fifo, fifo.pos + 3, deadline);
		if (ret)
			return ret;
		/* gpdinflate selects dynamic mode before consuming its tables. */
		if (type == 2)
			gpd_update(gpd, GPD_PNG_TYPE, GPD_PNG_COMPRESS,
				   FIELD_PREP(GPD_PNG_COMPRESS, 3));
		ret = gpd_fifo_header(ctx, &fifo, payload, deadline);
		if (ret)
			return ret;
		if (type == 2 || (type == 1 && previous != 1)) {
			gpd_load_huff(gpd, &deflate->lit, false, type == 1);
			if (type == 1) {
				/* gpdfixedtables uses ten dimension writes as NOPs. */
				unsigned int i;

				for (i = 0; i < 10; i++) {
					writew(im->width, gpd->regs + GPD_WIDTH);
					writew(im->height, gpd->regs + GPD_HEIGHT);
				}
			}
			gpd_load_huff(gpd, &deflate->dist, true, type == 1);
		}
		if (type != 2)
			gpd_update(gpd, GPD_PNG_TYPE, GPD_PNG_COMPRESS,
				   FIELD_PREP(GPD_PNG_COMPRESS, type ? 2 : 0));
		gpd_toggle(gpd, GPD_BLOCK_GO);
		ret = gpd_wait(ctx, GPD_EOB_SCA_LSIZE, GPD_EOB, GPD_EOB, deadline);
		if (!ret)
			ret = gpd_wait(ctx, GPD_BLK_STATUS, GPD_BLK_DONE, GPD_BLK_DONE,
				       deadline);
		if (ret)
			return ret;
		previous = type;
	} while (!(header & 1));

	return 0;
}

static int gpd_decode(struct gpd_ctx *ctx, const struct gpd_png_image *im,
		      const u8 *data, u32 in_bus, u32 out_bus)
{
	struct gpd_dev *gpd = ctx->gpd;
	struct gpd_deflate *deflate;
	unsigned long deadline = jiffies + msecs_to_jiffies(GPD_TIMEOUT_MS);
	bool select, mask0, mask1;
	u16 clock;
	unsigned int i;
	int ret;

	if ((data[0] & 15) != 8 || (data[0] >> 4) > 7 || (data[1] & BIT(5)) ||
	    get_unaligned_be16(data) % 31)
		return -EBADMSG;
	ret = gpd_check_job(ctx, deadline);
	if (ret)
		return ret;
	deflate = kmalloc(sizeof(*deflate), GFP_KERNEL);
	if (!deflate)
		return -ENOMEM;

	select = readb(gpd->miu_select + 1) & GPD_MIU_CLIENT;
	mask0 = readb(gpd->miu_mask[0] + 1) & GPD_MIU_CLIENT;
	mask1 = readb(gpd->miu_mask[1] + 1) & GPD_MIU_CLIENT;
	clock = readw(gpd->clock);
	gpd_miu_client(gpd->miu_select, true);
	writew(clock & ~GENMASK(4, 0), gpd->clock);
	gpd_update(gpd, GPD_ENABLE, BIT(6), BIT(6));
	gpd_reset(gpd);
	gpd_update(gpd, GPD_INT_CTRL, GPD_INT_MASK, GPD_INT_MASK);
	gpd_miu_client(gpd->miu_mask[0], false);
	gpd_miu_client(gpd->miu_mask[1], false);

	/* PngProcess uses mode 0 (ARGB8888) and pitch in 8-byte units. */
	gpd_update(gpd, GPD_ENABLE, BIT(6) | GPD_OUTPUT_MODE, BIT(6));
	gpd_update(gpd, GPD_SPARE1, U32_MAX, 1);
	gpd_update(gpd, GPD_CBUF_BASE, GENMASK(27, 0), gpd->workspace_bus >> 3);
	gpd_update(gpd, GPD_ZBUF_BASE, GENMASK(27, 0),
		   (gpd->workspace_bus + SZ_512K) >> 3);
	gpd_update(gpd, GPD_ISTART, GENMASK(30, 0), out_bus);
	gpd_update(gpd, GPD_PITCH, GENMASK(14, 0), ctx->cap.bytesperline / 8);
	writew(im->width, gpd->regs + GPD_WIDTH);
	writew(im->height, gpd->regs + GPD_HEIGHT);
	writew(im->width * im->channels - 1, gpd->regs + GPD_SCAN_WIDTH);
	writew(im->height - 1, gpd->regs + GPD_SCAN_HEIGHT);
	gpd_update(gpd, GPD_SCALE, GPD_SCALE_EN, 0);
	gpd_update(gpd, GPD_ROI_ALPHA, GENMASK(8, 0), 0xff << 1);
	gpd_update(gpd, GPD_BITPOS_DSIZE, GENMASK(15, 10), 32 << 10);
	writew(FIELD_PREP(GPD_PNG_COLOUR, im->colour) |
	       FIELD_PREP(GPD_PNG_DEPTH, GPD_PNG_DEPTH_8),
	       gpd->regs + GPD_PNG_TYPE);
	gpd_update(gpd, GPD_EOB_SCA_LSIZE, GPD_SCAN_FLAGS | GPD_LTABLE_SIZE,
		   GPD_LIT_COUNT);
	gpd_update(gpd, GPD_FRUN_CNT, GENMASK(25, 0), GENMASK(25, 0));
	gpd_update(gpd, GPD_STATUS, GPD_PGEND, 0);
	gpd_update(gpd, GPD_BSTART, GENMASK(30, 0), in_bus);
	gpd_update(gpd, GPD_BEND, GENMASK(30, 0),
		   in_bus + im->zlib_bytes + GPD_BITSTREAM_PAD - 1);
	gpd_update(gpd, GPD_BOFFSET, GENMASK(8, 0), 0);
	dma_wmb();
	mstar_flush_miu_pipe();
	gpd_toggle(gpd, GPD_BSADDR_GO);
	/* PngProcess primes the bit reader with four discarded reads. */
	for (i = 0; i < 4; i++) {
		ret = gpd_wait(ctx, GPD_CTRL, GPD_IFIFO_EMPTY, 0, deadline);
		if (ret)
			break;
		readw(gpd->regs + GPD_FIFO_POP(16));
	}
	if (!ret) {
		gpd_toggle(gpd, GPD_PNG_GO);
		ret = gpd_run_blocks(ctx, im, data, deflate, deadline);
	}
	if (!ret) {
		gpd_update(gpd, GPD_PNG_TYPE, GPD_PNG_DONE, GPD_PNG_DONE);
		ret = gpd_wait(ctx, GPD_ENABLE, GPD_MIU_EMPTY, GPD_MIU_EMPTY, deadline);
	}
	if (ret && ret != -ECANCELED)
		dev_err_ratelimited(gpd->dev,
			"decode failed (%d): ctrl=%#06x eob=%#06x block=%#06x status=%#06x\n",
			ret, readw(gpd->regs + GPD_CTRL),
			readw(gpd->regs + GPD_EOB_SCA_LSIZE),
			readw(gpd->regs + GPD_BLK_STATUS),
			readw(gpd->regs + GPD_STATUS));
	gpd_reset(gpd);
	mstar_flush_miu_pipe();
	dma_rmb();
	writew(clock, gpd->clock);
	gpd_miu_client(gpd->miu_select, select);
	gpd_miu_client(gpd->miu_mask[0], mask0);
	gpd_miu_client(gpd->miu_mask[1], mask1);
	kfree(deflate);
	return ret;
}

static void gpd_worker(struct work_struct *work)
{
	struct gpd_dev *gpd = container_of(work, struct gpd_dev, work);
	struct gpd_ctx *ctx = v4l2_m2m_get_curr_priv(gpd->m2m);
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);
	const u8 *data = vb2_plane_vaddr(&src->vb2_buf, 0);
	size_t size = vb2_get_plane_payload(&src->vb2_buf, 0);
	size_t in_size = ALIGN(size + GPD_BITSTREAM_PAD, GPD_BITSTREAM_PAD);
	struct gpd_png_image im;
	dma_addr_t dma;
	u32 in_bus, out_bus;
	u8 *input;
	int ret;

	ret = gpd_miu0(gpd->dev, vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0),
		       ctx->cap.sizeimage, &out_bus);
	if (ret || !data || !IS_ALIGNED(out_bus, 8) ||
	    READ_ONCE(ctx->aborting) || READ_ONCE(gpd->removing))
		goto fail;
	input = dma_alloc_coherent(gpd->dev, in_size, &dma, GFP_KERNEL);
	if (!input)
		goto fail;
	ret = gpd_miu0(gpd->dev, dma, in_size, &in_bus);
	if (ret)
		goto free_input;
	if (!IS_ALIGNED(in_bus, GPD_BITSTREAM_PAD)) {
		ret = -EINVAL;
		goto free_input;
	}
	ret = gpd_parse_png(data, size, &im, input);
	if (ret)
		goto free_input;
	if (im.width != ctx->out.width || im.height != ctx->out.height ||
	    im.width != ctx->cap.width || im.height != ctx->cap.height) {
		ret = -EINVAL;
		goto free_input;
	}
	memset(input + im.zlib_bytes, 0,
	       ALIGN(im.zlib_bytes + GPD_BITSTREAM_PAD, GPD_BITSTREAM_PAD) - im.zlib_bytes);
	ret = gpd_decode(ctx, &im, input, in_bus, out_bus);
free_input:
	dma_free_coherent(gpd->dev, in_size, input, dma);
	if (!ret) {
		vb2_set_plane_payload(&dst->vb2_buf, 0, ctx->cap.sizeimage);
		src->sequence = dst->sequence = ctx->sequence++;
		v4l2_m2m_buf_done_and_job_finish(gpd->m2m, m2m, VB2_BUF_STATE_DONE);
		return;
	}
fail:
	v4l2_m2m_buf_done_and_job_finish(gpd->m2m, m2m, VB2_BUF_STATE_ERROR);
}

static void gpd_device_run(void *priv)
{
	struct gpd_ctx *ctx = priv;

	schedule_work(&ctx->gpd->work);
}

static void gpd_job_abort(void *priv)
{
	struct gpd_ctx *ctx = priv;

	WRITE_ONCE(ctx->aborting, true);
}

static const struct v4l2_m2m_ops gpd_m2m_ops = {
	.device_run = gpd_device_run,
	.job_abort = gpd_job_abort,
};

static int gpd_queue_setup(struct vb2_queue *q, unsigned int *count,
				 unsigned int *planes, unsigned int sizes[],
				 struct device *alloc_devs[])
{
	struct gpd_ctx *ctx = vb2_get_drv_priv(q);
	u32 size = V4L2_TYPE_IS_OUTPUT(q->type) ? ctx->out.sizeimage : ctx->cap.sizeimage;

	if (*planes)
		return *planes == 1 && sizes[0] >= size ? 0 : -EINVAL;
	*planes = 1;
	sizes[0] = size;
	return 0;
}

static int gpd_buf_prepare(struct vb2_buffer *vb)
{
	struct gpd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	u32 size = V4L2_TYPE_IS_OUTPUT(vb->type) ? ctx->out.sizeimage : ctx->cap.sizeimage;

	if (vb2_plane_size(vb, 0) < size || vb->planes[0].data_offset)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(vb->type))
		return vb2_get_plane_payload(vb, 0) && vb2_get_plane_payload(vb, 0) <= size ? 0 : -EINVAL;
	vb2_set_plane_payload(vb, 0, 0);
	return 0;
}

static void gpd_buf_queue(struct vb2_buffer *vb)
{
	struct gpd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static int gpd_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct gpd_ctx *ctx = vb2_get_drv_priv(q);

	WRITE_ONCE(ctx->aborting, false);
	return 0;
}

static void gpd_stop_streaming(struct vb2_queue *q)
{
	struct gpd_ctx *ctx = vb2_get_drv_priv(q);
	struct vb2_v4l2_buffer *buf;

	while ((buf = V4L2_TYPE_IS_OUTPUT(q->type) ?
		v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx) :
		v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
		v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops gpd_qops = {
	.queue_setup = gpd_queue_setup,
	.buf_prepare = gpd_buf_prepare,
	.buf_queue = gpd_buf_queue,
	.start_streaming = gpd_start_streaming,
	.stop_streaming = gpd_stop_streaming,

	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static int gpd_queue_init(void *priv, struct vb2_queue *src, struct vb2_queue *dst)
{
	struct gpd_ctx *ctx = priv;
	struct vb2_queue *queues[] = { src, dst };
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(queues); i++) {
		struct vb2_queue *q = queues[i];
		q->type = i ? V4L2_BUF_TYPE_VIDEO_CAPTURE : V4L2_BUF_TYPE_VIDEO_OUTPUT;
		q->io_modes = VB2_MMAP;
		q->drv_priv = ctx;
		q->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
		q->ops = &gpd_qops;
		q->mem_ops = i ? &vb2_dma_contig_memops : &vb2_vmalloc_memops;
		q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		q->lock = &ctx->gpd->lock;
		q->dev = ctx->gpd->dev;
		ret = vb2_queue_init(q);
		if (ret)
			return ret;
	}
	return 0;
}

static int gpd_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "mso9385-gpd", sizeof(cap->driver));
	strscpy(cap->card, "MSO9385 GPD PNG", sizeof(cap->card));
	return 0;
}

static int gpd_enum_fmt(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		f->pixelformat = GPD_PNG_FOURCC;
		f->flags = V4L2_FMT_FLAG_COMPRESSED;
		strscpy(f->description, "PNG", sizeof(f->description));
	} else {
		f->pixelformat = V4L2_PIX_FMT_ABGR32; /* BGRA bytes */
	}
	return 0;
}

static int gpd_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format *p = &f->fmt.pix;
	u32 stride;

	p->width = clamp_t(u32, p->width, 1, GPD_MAX_DIM);
	stride = ALIGN(p->width * 4, 8);
	p->height = clamp_t(u32, p->height, 1,
			    min(GPD_MAX_DIM, GPD_MAX_PIXELS_BYTES / stride));
	p->field = V4L2_FIELD_NONE;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		p->pixelformat = GPD_PNG_FOURCC;
		p->bytesperline = 0;
		p->sizeimage = clamp_t(u32, p->sizeimage, 67, GPD_MAX_PNG);
	} else {
		p->pixelformat = V4L2_PIX_FMT_ABGR32;
		p->bytesperline = stride;
		p->sizeimage = p->bytesperline * p->height;
	}
	return 0;
}

static int gpd_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gpd_ctx *ctx = container_of(file_to_v4l2_fh(file),
					   struct gpd_ctx, fh);

	f->fmt.pix = V4L2_TYPE_IS_OUTPUT(f->type) ? ctx->out : ctx->cap;
	return 0;
}

static int gpd_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct gpd_ctx *ctx = container_of(file_to_v4l2_fh(file),
					   struct gpd_ctx, fh);
	struct v4l2_pix_format p;

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)))
		return -EBUSY;
	gpd_try_fmt(file, priv, f);
	p = f->fmt.pix;
	if (V4L2_TYPE_IS_OUTPUT(f->type))
		ctx->out = p;
	else
		ctx->cap = p;
	return 0;
}

static const struct v4l2_ioctl_ops gpd_ioctl_ops = {
	.vidioc_querycap = gpd_querycap,
	.vidioc_enum_fmt_vid_cap = gpd_enum_fmt,
	.vidioc_enum_fmt_vid_out = gpd_enum_fmt,
	.vidioc_g_fmt_vid_cap = gpd_g_fmt,
	.vidioc_g_fmt_vid_out = gpd_g_fmt,
	.vidioc_try_fmt_vid_cap = gpd_try_fmt,
	.vidioc_try_fmt_vid_out = gpd_try_fmt,
	.vidioc_s_fmt_vid_cap = gpd_s_fmt,
	.vidioc_s_fmt_vid_out = gpd_s_fmt,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

static int gpd_open(struct file *file)
{
	struct gpd_dev *gpd = video_drvdata(file);
	struct gpd_ctx *ctx;
	struct v4l2_format f = { .type = V4L2_BUF_TYPE_VIDEO_OUTPUT };
	int ret;

	if (READ_ONCE(gpd->removing))
		return -ENODEV;
	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->gpd = gpd;
	v4l2_fh_init(&ctx->fh, &gpd->vdev);
	file->private_data = &ctx->fh;
	f.fmt.pix.width = 640;
	f.fmt.pix.height = 480;
	f.fmt.pix.sizeimage = SZ_1M;
	gpd_try_fmt(file, &ctx->fh, &f);
	ctx->out = f.fmt.pix;
	f.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	gpd_try_fmt(file, &ctx->fh, &f);
	ctx->cap = f.fmt.pix;
	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(gpd->m2m, ctx, gpd_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		v4l2_fh_exit(&ctx->fh);
		kfree(ctx);
		return ret;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;
}

static int gpd_release(struct file *file)
{
	struct gpd_ctx *ctx = to_ctx(file->private_data);

	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations gpd_fops = {
	.owner = THIS_MODULE,
	.open = gpd_open,
	.release = gpd_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = v4l2_m2m_fop_poll,
	.mmap = v4l2_m2m_fop_mmap,
};

static void gpd_v4l2_release(struct v4l2_device *v4l2)
{
	struct gpd_dev *gpd = container_of(v4l2, struct gpd_dev, v4l2);

	v4l2_m2m_release(gpd->m2m);
	dma_free_coherent(gpd->dev, GPD_WORK_SIZE, gpd->workspace, gpd->workspace_dma);
	of_reserved_mem_device_release(gpd->dev);
	put_device(gpd->dev);
	kfree(gpd);
}

static void __iomem *gpd_map(struct platform_device *pdev, const char *name,
			     resource_size_t size)
{
	struct resource *res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	void __iomem *regs;

	if (!res || resource_size(res) < size)
		return IOMEM_ERR_PTR(-EINVAL);
	/* The clock and MIU fields share RIU words with other clients. */
	regs = devm_ioremap(&pdev->dev, res->start, size);
	return regs ?: IOMEM_ERR_PTR(-ENOMEM);
}

static int gpd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct gpd_dev *gpd;
	int ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(31));
	if (ret)
		return ret;
	gpd = kzalloc(sizeof(*gpd), GFP_KERNEL);
	if (!gpd)
		return -ENOMEM;
	gpd->dev = dev;
	mutex_init(&gpd->lock);
	INIT_WORK(&gpd->work, gpd_worker);
	gpd->regs = gpd_map(pdev, "gpd", 0x280);
	gpd->clock = gpd_map(pdev, "clk", 2);
	gpd->miu_select = gpd_map(pdev, "miu-select", 2);
	gpd->miu_mask[0] = gpd_map(pdev, "miu0-mask", 2);
	gpd->miu_mask[1] = gpd_map(pdev, "miu1-mask", 2);
	if (IS_ERR(gpd->regs) || IS_ERR(gpd->clock) || IS_ERR(gpd->miu_select) ||
	    IS_ERR(gpd->miu_mask[0]) || IS_ERR(gpd->miu_mask[1])) {
		ret = -ENODEV;
		goto free_gpd;
	}

	/* MMAP buffers can still be freed after platform remove. Keep the
	 * coherent pool attached until the last video file and mapping close.
	 */
	ret = of_reserved_mem_device_init(dev);
	if (ret)
		goto free_gpd;
	gpd->workspace = dma_alloc_coherent(dev, GPD_WORK_SIZE, &gpd->workspace_dma,
					    GFP_KERNEL);
	if (!gpd->workspace) {
		ret = -ENOMEM;
		goto release_pool;
	}
	ret = gpd_miu0(dev, gpd->workspace_dma, GPD_WORK_SIZE, &gpd->workspace_bus);
	if (ret)
		goto free_workspace;
	if (!IS_ALIGNED(gpd->workspace_bus, SZ_512K)) {
		ret = -EINVAL;
		goto free_workspace;
	}
	gpd->m2m = v4l2_m2m_init(&gpd_m2m_ops);
	if (IS_ERR(gpd->m2m)) {
		ret = PTR_ERR(gpd->m2m);
		goto free_workspace;
	}
	gpd->v4l2.release = gpd_v4l2_release;
	ret = v4l2_device_register(dev, &gpd->v4l2);
	if (ret)
		goto put_m2m;
	get_device(dev);
	gpd->vdev.fops = &gpd_fops;
	gpd->vdev.ioctl_ops = &gpd_ioctl_ops;
	gpd->vdev.v4l2_dev = &gpd->v4l2;
	gpd->vdev.release = video_device_release_empty;
	gpd->vdev.lock = &gpd->lock;
	gpd->vdev.vfl_dir = VFL_DIR_M2M;
	gpd->vdev.device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	strscpy(gpd->vdev.name, "mso9385-gpd", sizeof(gpd->vdev.name));
	video_set_drvdata(&gpd->vdev, gpd);
	ret = video_register_device(&gpd->vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		v4l2_device_unregister(&gpd->v4l2);
		v4l2_device_put(&gpd->v4l2);
		return ret;
	}
	platform_set_drvdata(pdev, gpd);
	return 0;

put_m2m:
	v4l2_m2m_release(gpd->m2m);
free_workspace:
	dma_free_coherent(dev, GPD_WORK_SIZE, gpd->workspace, gpd->workspace_dma);
release_pool:
	of_reserved_mem_device_release(dev);
free_gpd:
	kfree(gpd);
	return dev_err_probe(dev, ret, "cannot initialize GPD\n");
}

static void gpd_remove(struct platform_device *pdev)
{
	struct gpd_dev *gpd = platform_get_drvdata(pdev);

	WRITE_ONCE(gpd->removing, true);
	video_unregister_device(&gpd->vdev);
	v4l2_m2m_suspend(gpd->m2m);
	flush_work(&gpd->work);
	v4l2_device_unregister(&gpd->v4l2);
	v4l2_device_put(&gpd->v4l2);
}

static const struct of_device_id gpd_of_match[] = {
	{ .compatible = "mstar,mso9385-gpd" },
	{ .compatible = "mstar,gpd" },
	{ }
};
MODULE_DEVICE_TABLE(of, gpd_of_match);

static struct platform_driver gpd_driver = {
	.probe = gpd_probe,
	.remove = gpd_remove,
	.driver = {
		.name = "mso9385-gpd",
		.of_match_table = gpd_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(gpd_driver);
MODULE_DESCRIPTION("MStar MSO9385 GPD PNG hardware decoder");
MODULE_LICENSE("GPL");
