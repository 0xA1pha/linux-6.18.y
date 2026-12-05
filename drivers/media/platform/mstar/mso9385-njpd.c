// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 NJPD baseline JPEG V4L2 mem2mem decoder.
 *
 * The register sequence below is the primary NJPD path recovered from
 * utpa2k.ko. Parse the JPEG in software and submit its entropy stream and
 * tables to NJPD for hardware decoding into packed YUV422.
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/gfp.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <soc/mstar/miu.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-jpeg.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-vmalloc.h>

#include "mso9385-image-dma.h"

#define NJPD_NAME                    "mso9385-njpd"
#define NJPD_MIU0_BUS_SIZE          BIT_ULL(31)
#define NJPD_MAX_WIDTH              8192
#define NJPD_MAX_HEIGHT             8192
#define NJPD_MAX_JPEG_SIZE          (SZ_2M - 32)
#define NJPD_TIMEOUT_US             2000000
#define NJPD_MRC_ALIGN              16
#define NJPD_TABLE_BYTES            SZ_4K
#define NJPD_H_TABLE_OFF            0x400
#define NJPD_Q_TABLE_OFF            0x800

/* Register byte offsets within the primary NJPD bank. */
#define NJPD_G00                    0x000
#define NJPD_G01                    0x004
#define NJPD_G02                    0x008
#define NJPD_RESTART_INTERVAL       0x014
#define NJPD_PIC_H                  0x018
#define NJPD_PIC_V                  0x01c
#define NJPD_VALID_START            0x020
#define NJPD_AUTO_CLOCK_GATE        0x034
#define NJPD_MIU_PACK               0x038
#define NJPD_MRC_RING_START_LO      0x040
#define NJPD_MRC0_START_LO          0x048
#define NJPD_MRC0_END_LO            0x050
#define NJPD_MRC1_START_LO          0x058
#define NJPD_MRC1_END_LO            0x060
#define NJPD_MWC_START_LO           0x068
#define NJPD_H_TABLE_LO             0x080
#define NJPD_G_TABLE_LO             0x088
#define NJPD_Q_TABLE_LO             0x090
#define NJPD_H_TABLE_SIZE           0x098
#define NJPD_IBUF_READ_LENGTH       0x0a0
#define NJPD_EVENT_CLEAR            0x0a4
#define NJPD_EVENT_MASK             0x0ac
#define NJPD_EVENT                  0x0b0
#define NJPD_SPARE0                 0x120
#define NJPD_WPEN_UPPER_LO          0x160
#define NJPD_WPEN_LOWER_LO          0x168
#define NJPD_AUTO_PROTECT           0x16c
#define NJPD_CRC_READ_MODE          0x1b4
#define NJPD_MARB_RESET             0x1d0
#define NJPD_CTRL                   0x1d8

enum njpd_shared_reg {
	NJPD_BANK_GATE,
	NJPD_MIU_SELECT,
	NJPD_MIU_MASK0,
	NJPD_MIU_MASK1,
	NJPD_NUM_SHARED_REGS,
};

#define NJPD_G00_COLOR              BIT(3)
#define NJPD_G00_ENABLE             BIT(4)
#define NJPD_G00_RESTART            BIT(5)

#define NJPD_EVENT_DONE             BIT(0)
#define NJPD_EVENT_ERRORS           0x0a3e
#define NJPD_EVENT_MRC_EMPTY        (BIT(6) | BIT(7))
#define NJPD_EVENT_WRITE_PROTECT    BIT(8)

#define NJPD_CMD_DECODE             BIT(0)
#define NJPD_CMD_TABLES             BIT(1)
#define NJPD_CMD_MRC0_VALID         BIT(3)
#define NJPD_CMD_MRC1_VALID         BIT(4)
#define NJPD_CMD_MRC_LAST           BIT(5)

struct njpd_jpeg {
	struct v4l2_jpeg_header header;
	struct v4l2_jpeg_scan_header scan;
	struct v4l2_jpeg_reference quant[V4L2_JPEG_MAX_TABLES];
	struct v4l2_jpeg_reference huff[V4L2_JPEG_MAX_TABLES];
	const u8 *entropy;
	size_t entropy_len;
};

struct njpd_frame {
	struct v4l2_pix_format pix;
};

struct njpd_dev;

struct njpd_ctx {
	struct v4l2_fh fh;
	struct njpd_dev *njpd;
	struct v4l2_m2m_ctx *m2m_ctx;
	struct njpd_frame src;
	struct njpd_frame dst;
	unsigned int sequence;
};

struct njpd_dev {
	struct device *dev;
	void __iomem *base;
	void __iomem *clock;
	void __iomem *shared[NJPD_NUM_SHARED_REGS];
	struct mutex mutex;
	struct work_struct job;
	u8 *tables;
	dma_addr_t tables_dma;
	struct njpd_ctx *curr;
	struct v4l2_device v4l2_dev;
	struct video_device *vdev;
	struct v4l2_m2m_dev *m2m_dev;
};

static inline struct njpd_ctx *fh_to_njpd_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct njpd_ctx, fh);
}

static inline void __iomem *njpd_reg(struct njpd_dev *njpd, unsigned int reg)
{
	return njpd->base + reg;
}

static inline u16 njpd_read(struct njpd_dev *njpd, unsigned int reg)
{
	return readw(njpd_reg(njpd, reg));
}

static inline void njpd_write(struct njpd_dev *njpd, unsigned int reg, u16 val)
{
	writew(val, njpd_reg(njpd, reg));
}

static void njpd_clock(struct njpd_dev *njpd, bool enable)
{
	u16 value = readw(njpd->clock);

	value = (value & 0xfff2) | (enable ? 0x000c : 0x000d);
	writew(value, njpd->clock);
}

static void njpd_update_byte(void __iomem *addr, u8 mask, u8 value)
{
	writeb((readb(addr) & ~mask) | value, addr);
}

static void njpd_select_primary(struct njpd_dev *njpd)
{
	/* The recovered primary sequence selects only the requested instance. */
	njpd_update_byte(njpd->shared[NJPD_BANK_GATE], BIT(7), 0);
	njpd_update_byte(njpd_reg(njpd, NJPD_CTRL), GENMASK(7, 4) | GENMASK(2, 0),
			 GENMASK(7, 4) | BIT(0) | BIT(1));
	njpd_update_byte(njpd_reg(njpd, NJPD_CTRL + 1), BIT(0) | BIT(1), BIT(0) | BIT(1));
}

static void njpd_mask_requests(struct njpd_dev *njpd, bool mask)
{
	u8 value = mask ? BIT(7) : 0;

	njpd_update_byte(njpd->shared[NJPD_MIU_MASK0], BIT(7), value);
	njpd_update_byte(njpd->shared[NJPD_MIU_MASK1], BIT(7), value);
}

static void njpd_hw_stop(struct njpd_dev *njpd)
{
	/* HAL_NJPD_Rst holds the MIU request mask across the MARB reset. */
	njpd_mask_requests(njpd, true);
	njpd_write(njpd, NJPD_EVENT_CLEAR, 0x0fff);
	njpd_write(njpd, NJPD_G00, 0);
	njpd_update_byte(njpd_reg(njpd, NJPD_MARB_RESET), BIT(0), 0);
	njpd_update_byte(njpd_reg(njpd, NJPD_MARB_RESET), BIT(0), BIT(0));
	njpd_update_byte(njpd_reg(njpd, NJPD_MARB_RESET), BIT(1), 0);
	njpd_update_byte(njpd_reg(njpd, NJPD_MARB_RESET), BIT(1), BIT(1));
}

static void njpd_hw_reset(struct njpd_dev *njpd)
{
	njpd_hw_stop(njpd);
	njpd_write(njpd, NJPD_G01, njpd_read(njpd, NJPD_G01) & BIT(10));
	njpd_write(njpd, NJPD_G02, 0x1702);
	njpd_write(njpd, NJPD_G00, NJPD_G00_ENABLE);
	njpd_write(njpd, NJPD_EVENT_MASK, 0xf400);
	njpd_write(njpd, NJPD_SPARE0, 0x02fb);
	njpd_write(njpd, NJPD_MIU_PACK,
		   (njpd_read(njpd, NJPD_MIU_PACK) & ~GENMASK(9, 8)) | BIT(8));
	njpd_update_byte(njpd->shared[NJPD_MIU_SELECT], BIT(7), BIT(7));
	njpd_write(njpd, NJPD_IBUF_READ_LENGTH,
		   (njpd_read(njpd, NJPD_IBUF_READ_LENGTH) & GENMASK(15, 12)) | 0x021f);
	njpd_write(njpd, NJPD_CRC_READ_MODE, 0x0200);
}

static bool njpd_miu0_valid(dma_addr_t addr, size_t size)
{
	return IS_ALIGNED(addr, NJPD_MRC_ALIGN) && addr < NJPD_MIU0_BUS_SIZE &&
	       size <= NJPD_MIU0_BUS_SIZE - addr;
}

static void njpd_addr(struct njpd_dev *njpd, unsigned int lo, u32 addr)
{
	njpd_write(njpd, lo, addr);
	njpd_write(njpd, lo + 4, addr >> 16);
}

static void njpd_write_bounds(struct njpd_dev *njpd, u32 dst, size_t size)
{
	/* WPEN uses eight-byte units. The lower high word shares the mode bits. */
	njpd_addr(njpd, NJPD_WPEN_UPPER_LO, (dst + size - 1) >> 3);
	njpd_write(njpd, NJPD_WPEN_LOWER_LO, dst >> 3);
	njpd_write(njpd, NJPD_AUTO_PROTECT, dst >> 19);
}

static int njpd_program(struct njpd_dev *njpd, u32 src, size_t half,
			u32 dst, const struct v4l2_pix_format *pix,
			const struct njpd_jpeg *jpeg, int h_table_size)
{
	const struct v4l2_jpeg_frame_header *frame = &jpeg->header.frame;
	unsigned int h = frame->component[0].horizontal_sampling_factor;
	unsigned int v = frame->component[0].vertical_sampling_factor;
	u16 g00 = NJPD_G00_ENABLE | (h - 1) | ((v - 1) << 2);
	u16 event;
	int ret;

	njpd_hw_reset(njpd);
	njpd_addr(njpd, NJPD_MRC_RING_START_LO, src);
	njpd_addr(njpd, NJPD_MRC0_START_LO, src);
	njpd_addr(njpd, NJPD_MRC0_END_LO, src + half - 1);
	njpd_addr(njpd, NJPD_MRC1_START_LO, src + half);
	njpd_addr(njpd, NJPD_MRC1_END_LO, src + 2 * half - 1);
	njpd_addr(njpd, NJPD_MWC_START_LO, dst);
	njpd_write_bounds(njpd, dst, pix->sizeimage);
	njpd_addr(njpd, NJPD_G_TABLE_LO, njpd->tables_dma);
	njpd_addr(njpd, NJPD_H_TABLE_LO, njpd->tables_dma + NJPD_H_TABLE_OFF);
	njpd_addr(njpd, NJPD_Q_TABLE_LO, njpd->tables_dma + NJPD_Q_TABLE_OFF);
	njpd_write(njpd, NJPD_H_TABLE_SIZE, h_table_size);
	njpd_write(njpd, NJPD_PIC_H, ALIGN(pix->width, 8 * h) / 8);
	njpd_write(njpd, NJPD_PIC_V, ALIGN(pix->height, 8 * v) / 8);
	if (frame->num_components == 3)
		g00 |= NJPD_G00_COLOR;
	if (jpeg->header.restart_interval) {
		njpd_write(njpd, NJPD_RESTART_INTERVAL, jpeg->header.restart_interval);
		g00 |= NJPD_G00_RESTART;
	}
	njpd_write(njpd, NJPD_G01, GENMASK(13, 10));
	dma_wmb();
	njpd_mask_requests(njpd, false);
	mstar_flush_miu_pipe();
	njpd_write(njpd, NJPD_VALID_START, NJPD_CMD_TABLES);
	njpd_write(njpd, NJPD_VALID_START, NJPD_CMD_MRC0_VALID);
	udelay(100);
	njpd_write(njpd, NJPD_VALID_START, NJPD_CMD_MRC1_VALID);
	/* MDrv_NJPD_EnablePowerSaving: gate the datapath automatically when idle. */
	njpd_write(njpd, NJPD_AUTO_CLOCK_GATE, 0xff);
	njpd_write(njpd, NJPD_G00, g00);
	njpd_write(njpd, NJPD_VALID_START, NJPD_CMD_DECODE);

	ret = read_poll_timeout(njpd_read, event,
				event & (NJPD_EVENT_DONE | NJPD_EVENT_ERRORS |
					 NJPD_EVENT_WRITE_PROTECT | NJPD_EVENT_MRC_EMPTY),
				20, NJPD_TIMEOUT_US, false, njpd, NJPD_EVENT);
	if (!ret && (event & NJPD_EVENT_MRC_EMPTY) &&
	    !(event & (NJPD_EVENT_DONE | NJPD_EVENT_ERRORS | NJPD_EVENT_WRITE_PROTECT))) {
		njpd_write(njpd, NJPD_EVENT_CLEAR, event & NJPD_EVENT_MRC_EMPTY);
		njpd_write(njpd, NJPD_VALID_START, NJPD_CMD_MRC_LAST);
		ret = read_poll_timeout(njpd_read, event,
					event & (NJPD_EVENT_DONE | NJPD_EVENT_ERRORS |
						 NJPD_EVENT_WRITE_PROTECT),
					20, NJPD_TIMEOUT_US, false, njpd, NJPD_EVENT);
	}
	if (ret || (event & (NJPD_EVENT_ERRORS | NJPD_EVENT_WRITE_PROTECT))) {
		dev_err_ratelimited(njpd->dev, "decode failed: event %#x, wait %d\n", event, ret);
		ret = ret ?: -EIO;
	} else {
		mstar_flush_miu_pipe();
	}

	/* Stop MRC/MWC before the CPU touches CAPTURE or frees either buffer. */
	njpd_hw_stop(njpd);
	mstar_flush_miu_pipe();
	return ret;
}

static int njpd_parse_jpeg(u8 *data, size_t len, struct njpd_jpeg *jpeg)
{
	struct v4l2_jpeg_frame_header *frame = &jpeg->header.frame;
	struct v4l2_jpeg_scan_header *scan = &jpeg->scan;
	size_t start, end;
	unsigned int i, restarts = 0, expected_restarts = 0;
	int ret;

	jpeg->header.scan = scan;
	jpeg->header.quantization_tables = jpeg->quant;
	jpeg->header.huffman_tables = jpeg->huff;
	ret = v4l2_jpeg_parse_header(data, len, &jpeg->header);
	if (ret)
		return ret;
	start = jpeg->header.ecs_offset;
	if (!jpeg->header.sof.start || jpeg->header.sof.start[-1] != 0xc0 ||
	    start < 3 || start > len || data[start - 3] ||
	    data[start - 2] != 63 || data[start - 1] ||
	    (jpeg->header.app14_tf != V4L2_JPEG_APP14_TF_UNKNOWN &&
	     jpeg->header.app14_tf != V4L2_JPEG_APP14_TF_YCBCR) ||
	    frame->precision != 8 ||
	    (frame->num_components != 1 && frame->num_components != 3) ||
	    scan->num_components != frame->num_components)
		return -EINVAL;

	if (frame->num_components == 1) {
		/* A one-component scan uses one 8x8 data unit per MCU. */
		if (!frame->component[0].horizontal_sampling_factor ||
		    frame->component[0].horizontal_sampling_factor > 4 ||
		    !frame->component[0].vertical_sampling_factor ||
		    frame->component[0].vertical_sampling_factor > 4)
			return -EINVAL;
		frame->component[0].horizontal_sampling_factor = 1;
		frame->component[0].vertical_sampling_factor = 1;
	} else if (frame->subsampling != V4L2_JPEG_CHROMA_SUBSAMPLING_420 &&
		   frame->subsampling != V4L2_JPEG_CHROMA_SUBSAMPLING_422 &&
		   frame->subsampling != V4L2_JPEG_CHROMA_SUBSAMPLING_444) {
		return -EINVAL;
	}

	for (i = 0; i < frame->num_components; i++) {
		const struct v4l2_jpeg_scan_component_spec *sc = &scan->component[i];

		if (sc->component_selector != frame->component[i].component_identifier ||
		    sc->dc_entropy_coding_table_selector > 1 ||
		    sc->ac_entropy_coding_table_selector > 1 ||
		    frame->component[i].quantization_table_selector >= ARRAY_SIZE(jpeg->quant))
			return -EINVAL;
	}
	if (frame->num_components == 3 &&
	    (scan->component[1].dc_entropy_coding_table_selector !=
	     scan->component[2].dc_entropy_coding_table_selector ||
	     scan->component[1].ac_entropy_coding_table_selector !=
	     scan->component[2].ac_entropy_coding_table_selector))
		return -EINVAL;

	if (jpeg->header.restart_interval) {
		unsigned int cols = DIV_ROUND_UP(frame->width,
						8 * frame->component[0].horizontal_sampling_factor);
		unsigned int rows = DIV_ROUND_UP(frame->height,
						8 * frame->component[0].vertical_sampling_factor);

		expected_restarts = (cols * rows - 1) / jpeg->header.restart_interval;
	}

	/* One scan: stuffed bytes and optional ordered RST markers before EOI. */
	for (end = start; end + 1 < len; end++) {
		if (data[end] != 0xff || data[end + 1] == 0xff)
			continue;
		if (!data[end + 1]) {
			end++;
			continue;
		}
		if (data[end + 1] == 0xd0 + (restarts & 7) && restarts < expected_restarts) {
			restarts++;
			end++;
			continue;
		}
		if (data[end + 1] != 0xd9 || end == start || restarts != expected_restarts)
			return -EINVAL;
		jpeg->entropy = data + start;
		jpeg->entropy_len = end + 2 - start;
		return 0;
	}
	return -EINVAL;
}

/* G records hold the first symbol index and canonical code for each length. */
static int njpd_huffman_table(u8 *group, u8 *symbols,
			      const struct v4l2_jpeg_reference *table,
			      unsigned int index, bool ac)
{
	unsigned int code = 0, len, count;
	const u8 *data = table->start;
	unsigned int first = index;

	if (!data || table->length <= 16 || table->length > (ac ? 178 : 28))
		return -EINVAL;
	for (len = 0; len < 16; len++, group += 4) {
		count = data[len];
		if (count > table->length - 16 - (index - first) ||
		    code + count >= BIT(len + 1))
			return -EINVAL;
		group[0] = index;
		if (count) {
			put_unaligned_le16(code, group + 1);
			group[3] = 1;
		}
		while (count--) {
			u8 symbol = data[16 + index - first];

			if ((!ac && symbol > 11) ||
			    (ac && ((symbol & 0xf) > 10 ||
			     (!(symbol & 0xf) && symbol && symbol != 0xf0))))
				return -EINVAL;
			symbols[4 * index++] = symbol;
			code++;
		}
		code <<= 1;
	}
	return index - first == table->length - 16 ? index : -EINVAL;
}

static int njpd_pack_tables(u8 *tables, const struct njpd_jpeg *jpeg)
{
	static const u8 iq_order[64] = {
		 0,  2,  3,  9, 10, 20, 21, 35,
		 1,  4,  8, 11, 19, 22, 34, 36,
		 5,  7, 12, 18, 23, 33, 37, 48,
		 6, 13, 17, 24, 32, 38, 47, 49,
		14, 16, 25, 31, 39, 46, 50, 57,
		15, 26, 30, 40, 45, 51, 56, 58,
		27, 29, 41, 44, 52, 55, 59, 62,
		28, 42, 43, 53, 54, 60, 61, 63,
	};
	u8 *symbols = tables + NJPD_H_TABLE_OFF;
	u8 *quant = tables + NJPD_Q_TABLE_OFF;
	unsigned int component, i;
	int n, height = 0;

	memset(tables, 0, NJPD_TABLE_BYTES);
	for (component = 0; component < jpeg->header.frame.num_components; component++) {
		const struct v4l2_jpeg_scan_component_spec *sc = &jpeg->scan.component[component];
		unsigned int qi = jpeg->header.frame.component[component].quantization_table_selector;
		const struct v4l2_jpeg_reference *qt = &jpeg->quant[qi];

		if (!qt->start || qt->length != ARRAY_SIZE(iq_order) ||
		    memchr(qt->start, 0, qt->length))
			return -EINVAL;
		for (i = 0; i < ARRAY_SIZE(iq_order); i++)
			quant[i * 4 + component] = qt->start[iq_order[i]];

		if (component == 2) {
			for (i = 0; i < height; i++)
				symbols[i * 4 + 2] = symbols[i * 4 + 1];
			break;
		}
		n = njpd_huffman_table(tables + 128 * component, symbols + component,
				       &jpeg->huff[sc->dc_entropy_coding_table_selector], 0, false);
		if (n < 0)
			return n;
		n = njpd_huffman_table(tables + 128 * component + 64, symbols + component,
				       &jpeg->huff[2 + sc->ac_entropy_coding_table_selector], n, true);
		if (n < 0)
			return n;
		height = max(height, n);
	}
	return height;
}

/* CAPTURE pitch is negotiated before the JPEG's MCU width is known. */
static void njpd_expand_pitch(struct vb2_buffer *vb, const struct v4l2_pix_format *pix,
			      const struct v4l2_jpeg_frame_header *frame)
{
	unsigned int pitch = ALIGN(pix->width, 8 * frame->component[0].horizontal_sampling_factor) * 2;
	u8 *data;
	unsigned int y;

	if (pitch == pix->bytesperline)
		return;

	/* CAPTURE uses coherent, CPU-mapped MMAP buffers. Move rows backwards. */
	data = vb2_plane_vaddr(vb, 0);
	for (y = pix->height; y-- > 0;) {
		u8 *row = data + y * pix->bytesperline;

		if (y)
			memmove(row, data + y * pitch, pitch);
		memset(row + pitch, 0, pix->bytesperline - pitch);
	}
}

static void njpd_job(struct work_struct *work)
{
	struct njpd_dev *njpd = container_of(work, struct njpd_dev, job);
	struct njpd_ctx *ctx = njpd->curr;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->m2m_ctx);
	dma_addr_t dst_dma = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	size_t len = vb2_get_plane_payload(&src->vb2_buf, 0);
	const struct v4l2_pix_format *pix = &ctx->dst.pix;
	enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;
	struct njpd_jpeg jpeg = {};
	dma_addr_t input_dma;
	u8 *input, *data;
	size_t half;
	int h_table_size, ret;

	data = vb2_plane_vaddr(&src->vb2_buf, 0);
	if (!data || njpd_parse_jpeg(data, len, &jpeg) ||
	    jpeg.header.frame.width != pix->width || jpeg.header.frame.height != pix->height ||
	    !njpd_miu0_valid(dst_dma, pix->sizeimage))
		goto finish;
	h_table_size = njpd_pack_tables(njpd->tables, &jpeg);
	if (h_table_size < 0)
		goto finish;

	/* Both MRC halves must be valid, including final burst padding. */
	half = ALIGN(jpeg.entropy_len + 32, NJPD_MRC_ALIGN);
	input = dma_alloc_coherent(njpd->dev, 2 * half, &input_dma, GFP_KERNEL);
	if (!input)
		goto finish;
	if (njpd_miu0_valid(input_dma, 2 * half)) {
		memcpy(input, jpeg.entropy, jpeg.entropy_len);
		ret = njpd_program(njpd, input_dma, half, dst_dma, pix, &jpeg, h_table_size);
		if (!ret) {
			njpd_expand_pitch(&dst->vb2_buf, pix, &jpeg.header.frame);
			v4l2_m2m_buf_copy_metadata(src, dst, true);
			vb2_set_plane_payload(&dst->vb2_buf, 0, pix->sizeimage);
			src->sequence = dst->sequence = ctx->sequence++;
			state = VB2_BUF_STATE_DONE;
		}
	}
	dma_free_coherent(njpd->dev, 2 * half, input, input_dma);
finish:
	v4l2_m2m_buf_done_and_job_finish(njpd->m2m_dev, ctx->m2m_ctx, state);
}

static void njpd_device_run(void *priv)
{
	struct njpd_ctx *ctx = priv;

	ctx->njpd->curr = ctx;
	schedule_work(&ctx->njpd->job);
}

static const struct v4l2_m2m_ops njpd_m2m_ops = {
	.device_run = njpd_device_run,
};

static struct njpd_frame *njpd_frame(struct njpd_ctx *ctx,
				     enum v4l2_buf_type type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ? &ctx->src : &ctx->dst;
}

static int njpd_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
				unsigned int *nplanes, unsigned int sizes[],
				struct device *alloc_devs[])
{
	struct njpd_ctx *ctx = vb2_get_drv_priv(vq);
	struct njpd_frame *frame = njpd_frame(ctx, vq->type);

	if (*nplanes)
		return *nplanes != 1 || sizes[0] < frame->pix.sizeimage ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = frame->pix.sizeimage;
	return 0;
}

static int njpd_buf_prepare(struct vb2_buffer *vb)
{
	struct njpd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct njpd_frame *frame = njpd_frame(ctx, vb->vb2_queue->type);

	if (vb2_plane_size(vb, 0) < frame->pix.sizeimage)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(vb->type)) {
		if (!vb2_get_plane_payload(vb, 0) ||
		    vb2_get_plane_payload(vb, 0) > frame->pix.sizeimage)
			return -EINVAL;
	} else {
		vb2_set_plane_payload(vb, 0, 0);
	}
	return 0;
}

static void njpd_buf_queue(struct vb2_buffer *vb)
{
	struct njpd_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void njpd_stop_streaming(struct vb2_queue *vq)
{
	struct njpd_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *buf;

	while ((buf = V4L2_TYPE_IS_OUTPUT(vq->type) ?
		v4l2_m2m_src_buf_remove(ctx->m2m_ctx) :
		v4l2_m2m_dst_buf_remove(ctx->m2m_ctx)))
		v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops njpd_qops = {
	.queue_setup = njpd_queue_setup,
	.buf_prepare = njpd_buf_prepare,
	.buf_queue = njpd_buf_queue,
	.stop_streaming = njpd_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static int njpd_queue_init(void *priv, struct vb2_queue *src,
				 struct vb2_queue *dst)
{
	struct njpd_ctx *ctx = priv;
	int ret;

	memset(src, 0, sizeof(*src));
	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src->io_modes = VB2_MMAP;
	src->drv_priv = ctx;
	src->ops = &njpd_qops;
	src->mem_ops = &vb2_vmalloc_memops;
	src->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src->lock = &ctx->njpd->mutex;
	src->dev = ctx->njpd->dev;
	ret = vb2_queue_init(src);
	if (ret)
		return ret;

	memset(dst, 0, sizeof(*dst));
	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst->io_modes = VB2_MMAP;
	dst->drv_priv = ctx;
	dst->ops = &njpd_qops;
	dst->mem_ops = &vb2_dma_contig_memops;
	dst->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst->lock = &ctx->njpd->mutex;
	dst->dev = ctx->njpd->dev;
	return vb2_queue_init(dst);
}

static void njpd_try_fmt(struct v4l2_pix_format *pix, bool capture)
{
	u32 max_height;

	pix->field = V4L2_FIELD_NONE;
	pix->width = clamp_t(u32, pix->width, 8, NJPD_MAX_WIDTH);
	/* Keep the CAPTURE footprint within the driver's 8 MiB limit. */
	max_height = round_down(SZ_8M / (ALIGN(pix->width, 16) * 2), 16);
	pix->height = clamp_t(u32, pix->height, 8, min(max_height, NJPD_MAX_HEIGHT));
	if (capture) {
		pix->pixelformat = V4L2_PIX_FMT_YUYV;
		pix->bytesperline = ALIGN(pix->width, 16) * 2;
		pix->sizeimage = pix->bytesperline * ALIGN(pix->height, 16);
		pix->colorspace = V4L2_COLORSPACE_JPEG;
	} else {
		pix->pixelformat = V4L2_PIX_FMT_JPEG;
		pix->bytesperline = 0;
		pix->sizeimage = pix->sizeimage ?
			clamp_t(u32, pix->sizeimage, SZ_4K, NJPD_MAX_JPEG_SIZE) : SZ_1M;
		pix->colorspace = V4L2_COLORSPACE_JPEG;
	}
}

static int njpd_querycap(struct file *file, void *fh,
			 struct v4l2_capability *cap)
{
	strscpy(cap->driver, NJPD_NAME, sizeof(cap->driver));
	strscpy(cap->card, "MSO9385 NJPD JPEG decoder", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:mso9385-njpd", sizeof(cap->bus_info));
	cap->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	cap->capabilities = cap->device_caps | V4L2_CAP_DEVICE_CAPS;
	return 0;
}

static int njpd_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	if (f->index > 0)
		return -EINVAL;
	f->pixelformat = V4L2_TYPE_IS_CAPTURE(f->type) ?
		V4L2_PIX_FMT_YUYV : V4L2_PIX_FMT_JPEG;
	return 0;
}

static int njpd_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct njpd_ctx *ctx = fh_to_njpd_ctx(file);

	f->fmt.pix = njpd_frame(ctx, f->type)->pix;
	return 0;
}

static int njpd_try_fmt_ioctl(struct file *file, void *fh,
			       struct v4l2_format *f)
{
	njpd_try_fmt(&f->fmt.pix, V4L2_TYPE_IS_CAPTURE(f->type));
	return 0;
}

static int njpd_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct njpd_ctx *ctx = fh_to_njpd_ctx(file);
	struct njpd_frame *frame = njpd_frame(ctx, f->type);
	int ret;

	ret = njpd_try_fmt_ioctl(file, fh, f);
	if (ret)
		return ret;
	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->m2m_ctx, f->type)))
		return -EBUSY;
	frame->pix = f->fmt.pix;
	return 0;
}

static const struct v4l2_ioctl_ops njpd_ioctl_ops = {
	.vidioc_querycap = njpd_querycap,
	.vidioc_enum_fmt_vid_cap = njpd_enum_fmt,
	.vidioc_enum_fmt_vid_out = njpd_enum_fmt,
	.vidioc_g_fmt_vid_cap = njpd_g_fmt,
	.vidioc_g_fmt_vid_out = njpd_g_fmt,
	.vidioc_try_fmt_vid_cap = njpd_try_fmt_ioctl,
	.vidioc_try_fmt_vid_out = njpd_try_fmt_ioctl,
	.vidioc_s_fmt_vid_cap = njpd_s_fmt,
	.vidioc_s_fmt_vid_out = njpd_s_fmt,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

static int njpd_open(struct file *file)
{
	struct video_device *vdev = video_devdata(file);
	struct njpd_dev *njpd = video_get_drvdata(vdev);
	struct njpd_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->njpd = njpd;
	ctx->src.pix.width = 640;
	ctx->src.pix.height = 480;
	ctx->dst.pix.width = 640;
	ctx->dst.pix.height = 480;
	njpd_try_fmt(&ctx->src.pix, false);
	njpd_try_fmt(&ctx->dst.pix, true);
	v4l2_fh_init(&ctx->fh, vdev);
	file->private_data = &ctx->fh;
	ctx->m2m_ctx = v4l2_m2m_ctx_init(njpd->m2m_dev, ctx, njpd_queue_init);
	ctx->fh.m2m_ctx = ctx->m2m_ctx;
	if (IS_ERR(ctx->m2m_ctx)) {
		ret = PTR_ERR(ctx->m2m_ctx);
		v4l2_fh_exit(&ctx->fh);
		kfree(ctx);
		return ret;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;
}

static int njpd_release(struct file *file)
{
	struct njpd_ctx *ctx = fh_to_njpd_ctx(file);

	v4l2_m2m_ctx_release(ctx->m2m_ctx);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations njpd_fops = {
	.owner = THIS_MODULE,
	.open = njpd_open,
	.release = njpd_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static int njpd_probe(struct platform_device *pdev)
{
	static const char * const shared_names[NJPD_NUM_SHARED_REGS] = {
		[NJPD_BANK_GATE] = "miu-client-select",
		[NJPD_MIU_SELECT] = "miu-select",
		[NJPD_MIU_MASK0] = "miu0-mask",
		[NJPD_MIU_MASK1] = "miu1-mask",
	};
	struct njpd_dev *njpd;
	struct resource *res;
	unsigned int i;
	int ret;

	njpd = devm_kzalloc(&pdev->dev, sizeof(*njpd), GFP_KERNEL);
	if (!njpd)
		return -ENOMEM;
	njpd->dev = &pdev->dev;
	mutex_init(&njpd->mutex);
	INIT_WORK(&njpd->job, njpd_job);
	platform_set_drvdata(pdev, njpd);
	njpd->base = devm_platform_ioremap_resource_byname(pdev, "njpd");
	if (IS_ERR(njpd->base))
		return PTR_ERR(njpd->base);
	njpd->clock = devm_platform_ioremap_resource_byname(pdev, "clk");
	if (IS_ERR(njpd->clock))
		return PTR_ERR(njpd->clock);
	/* MIU words are shared with other clients. NJPD owns only the low byte. */
	for (i = 0; i < ARRAY_SIZE(shared_names); i++) {
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, shared_names[i]);
		if (!res)
			return -EINVAL;
		njpd->shared[i] = devm_ioremap(njpd->dev, res->start, resource_size(res));
		if (!njpd->shared[i])
			return -ENOMEM;
	}
	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(31));
	if (ret)
		return ret;
	ret = mso9385_image_dma_init(njpd->dev);
	if (ret)
		return ret;
	njpd->tables = dmam_alloc_coherent(&pdev->dev, NJPD_TABLE_BYTES,
					  &njpd->tables_dma, GFP_KERNEL);
	if (!njpd->tables)
		return -ENOMEM;
	if (!njpd_miu0_valid(njpd->tables_dma, NJPD_TABLE_BYTES))
		return -ERANGE;
	njpd_clock(njpd, true);
	njpd_select_primary(njpd);
	njpd->m2m_dev = v4l2_m2m_init(&njpd_m2m_ops);
	if (IS_ERR(njpd->m2m_dev)) {
		ret = PTR_ERR(njpd->m2m_dev);
		goto err_clock;
	}
	ret = v4l2_device_register(&pdev->dev, &njpd->v4l2_dev);
	if (ret)
		goto err_m2m;
	njpd->vdev = video_device_alloc();
	if (!njpd->vdev) {
		ret = -ENOMEM;
		goto err_v4l2;
	}
	strscpy(njpd->vdev->name, NJPD_NAME, sizeof(njpd->vdev->name));
	njpd->vdev->fops = &njpd_fops;
	njpd->vdev->ioctl_ops = &njpd_ioctl_ops;
	njpd->vdev->v4l2_dev = &njpd->v4l2_dev;
	njpd->vdev->vfl_dir = VFL_DIR_M2M;
	njpd->vdev->release = video_device_release;
	njpd->vdev->lock = &njpd->mutex;
	njpd->vdev->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	video_set_drvdata(njpd->vdev, njpd);
	ret = video_register_device(njpd->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_vdev;
	return 0;
err_vdev:
	video_device_release(njpd->vdev);
err_v4l2:
	v4l2_device_unregister(&njpd->v4l2_dev);
err_m2m:
	v4l2_m2m_release(njpd->m2m_dev);
err_clock:
	njpd_clock(njpd, false);
	return ret;
}

static void njpd_remove(struct platform_device *pdev)
{
	struct njpd_dev *njpd = platform_get_drvdata(pdev);

	v4l2_m2m_suspend(njpd->m2m_dev);
	flush_work(&njpd->job);
	video_unregister_device(njpd->vdev);
	v4l2_device_unregister(&njpd->v4l2_dev);
	v4l2_m2m_release(njpd->m2m_dev);
	njpd_clock(njpd, false);
}

static const struct of_device_id njpd_of_match[] = {
	{ .compatible = "mstar,mso9385-njpd" },
	{ }
};
MODULE_DEVICE_TABLE(of, njpd_of_match);

static struct platform_driver njpd_driver = {
	.probe = njpd_probe,
	.remove = njpd_remove,
	.driver = {
		.name = NJPD_NAME,
		.of_match_table = njpd_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(njpd_driver);

MODULE_DESCRIPTION("MStar MSO9385 NJPD baseline JPEG decoder");
MODULE_LICENSE("GPL");
