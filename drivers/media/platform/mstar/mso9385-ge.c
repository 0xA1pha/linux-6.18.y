// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 Graphics Engine V4L2 mem2mem driver.
 */

#include <linux/bitops.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mso9385-ge.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/swab.h>
#include <linux/workqueue.h>

#include <soc/mstar/miu.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "mso9385-image-dma.h"

#define MSO9385_GE_NAME             "mso9385-ge"

#define GE_REG(n)                   ((n) * 4)
#define GE_REG_EN                   0x00
#define GE_REG_CONFIG               0x01
#define GE_REG_STATUS               0x07
#define GE_REG_BLEND_COEF           0x11
#define GE_REG_BLEND_ALPHA          0x12
#define GE_REG_ALPHA_CONST          0x13
#define GE_REG_MIU_SELECT           0x1f
#define GE_REG_SRC_ADDR_LO          0x20
#define GE_REG_SRC_ADDR_HI          0x21
#define GE_REG_DST_ADDR_LO          0x26
#define GE_REG_DST_ADDR_HI          0x27
#define GE_REG_SRC_STRIDE           0x30
#define GE_REG_TAG                  0x32
#define GE_REG_DST_STRIDE           0x33
#define GE_REG_FORMAT               0x34
#define GE_REG_CMD                  0x60
#define GE_REG_RESET_CFG            0x62
#define GE_REG_X_RATIO              0x64
#define GE_REG_Y_RATIO              0x65
#define GE_REG_CLIP_LEFT            0x55
#define GE_REG_CLIP_RIGHT           0x56
#define GE_REG_CLIP_TOP             0x57
#define GE_REG_CLIP_BOTTOM          0x58
#define GE_REG_ROTATE               0x59
#define GE_REG_X_PHASE              0x5e
#define GE_REG_Y_PHASE              0x5f
#define GE_REG_DST_X0               0x68
#define GE_REG_DST_Y0               0x69
#define GE_REG_DST_X1               0x6a
#define GE_REG_DST_Y1               0x6b
#define GE_REG_SRC_X                0x6c
#define GE_REG_SRC_Y                0x6d
#define GE_REG_SRC_WIDTH            0x6e
#define GE_REG_SRC_HEIGHT           0x6f
#define GE_REG_COLOR_BG             0x70
#define GE_REG_COLOR_AR             0x71

#define GE_ENABLE                   BIT(0)
#define GE_ENABLE_BLEND             BIT(2)
#define GE_CONFIG_SCALE             BIT(4)
#define GE_CONFIG_INIT              BIT(15)
#define GE_CALC_SRC_SIZE            BIT(13)
#define GE_EXT_PIXEL_MODE           BIT(14)
#define GE_ONE_PIXEL                BIT(15)
#define GE_STATUS_IDLE_MASK         (GENMASK(7, 3) | BIT(0))
#define GE_STATUS_IDLE              BIT(7)
#define GE_STATUS_FIFO_SLOTS        GENMASK(15, 11)
#define GE_STATUS_FIFO_EMPTY        BIT(15)
#define GE_FORMAT_RGB565            8
#define GE_FORMAT_YUV422            0x0e
#define GE_FORMAT_ARGB8888          0x0f
#define GE_FORMAT_ABGR8888          0x1e
#define GE_BLEND_COPY               0
#define GE_BLEND_SRC_ALPHA          2
#define GE_DST_ALPHA_SOURCE         BIT(8)
#define GE_ALPHA_OPAQUE             0xff
#define GE_CSC_RGB_TO_YUV_FULL       BIT(0)
#define GE_CSC_SRC_YUYV              BIT(4)
#define GE_CSC_DST_YUYV              BIT(6)
#define GE_CSC_CONVERT               BIT(8)
#define GE_ROTATE_DEFAULT           BIT(6)
#define GE_CMD_FILL                 0x30
#define GE_CMD_BITBLT               BIT(6)
#define GE_CMD_SCALE                BIT(15)
#define GE_SCALE_FRAC_BITS          12
#define GE_SCALE_ONE                (1 << GE_SCALE_FRAC_BITS)
#define GE_SCALE_PHASE_MASK         (GE_SCALE_ONE - 1)
#define GE_SCALE_MAX_DOWNSCALE      32
#define GE_SCALE_MAX_STEP           (GE_SCALE_MAX_DOWNSCALE * GE_SCALE_ONE - 1)
#define GE_MAX_DIM                  4096
#define GE_TIMEOUT_US               500000

#define MIU0_BUS_SIZE               BIT_ULL(31)

struct mso9385_ge;

struct mso9385_ge_frame {
	struct v4l2_pix_format pix;
};

static const struct mso9385_ge_format {
	u32 fourcc;
	u8 hw_format;
	u8 bytes_per_pixel;
	bool has_alpha;
	bool yuv;
} mso9385_ge_formats[] = {
	{ V4L2_PIX_FMT_RGB565, GE_FORMAT_RGB565, 2, false },
	{ V4L2_PIX_FMT_ABGR32, GE_FORMAT_ARGB8888, 4, true },
	{ V4L2_PIX_FMT_XBGR32, GE_FORMAT_ARGB8888, 4, false },
	{ V4L2_PIX_FMT_RGBA32, GE_FORMAT_ABGR8888, 4, true },
	{ V4L2_PIX_FMT_YUYV, GE_FORMAT_YUV422, 2, false, true },
};

struct mso9385_ge_buffer {
	struct v4l2_m2m_buffer m2m_buf;
	u32 bg_color;
	u8 operation;
	u8 rotation;
};

struct mso9385_ge_ctx {
	struct v4l2_fh fh;
	struct mso9385_ge *ge;
	struct v4l2_m2m_ctx *m2m_ctx;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *operation;
	struct v4l2_ctrl *bg_color;
	struct v4l2_ctrl *rotate;
	struct v4l2_rect crop;
	struct mso9385_ge_frame src;
	struct mso9385_ge_frame dst;
	unsigned int sequence;
};

struct mso9385_ge {
	struct device *dev;
	void __iomem *clock;
	void __iomem *regs;
	struct mutex mutex;
	struct work_struct job;
	struct mso9385_ge_ctx *curr;
	struct v4l2_device v4l2_dev;
	struct video_device *vdev;
	struct v4l2_m2m_dev *m2m_dev;
};

static inline struct mso9385_ge_ctx *fh_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct mso9385_ge_ctx, fh);
}

static inline u16 ge_read(struct mso9385_ge *ge, unsigned int reg)
{
	return readw(ge->regs + GE_REG(reg));
}

static inline void ge_write(struct mso9385_ge *ge, unsigned int reg, u16 val)
{
	writew(val, ge->regs + GE_REG(reg));
}

static const struct mso9385_ge_format *mso9385_ge_find_format(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mso9385_ge_formats); i++)
		if (mso9385_ge_formats[i].fourcc == fourcc)
			return &mso9385_ge_formats[i];
	return &mso9385_ge_formats[0];
}

static void mso9385_ge_clock(struct mso9385_ge *ge, bool on)
{
	u16 v = readw(ge->clock);

	if (on)
		v &= ~BIT(0);
	else
		v |= BIT(0);
	writew(v, ge->clock);
}

static int mso9385_ge_wait_idle(struct mso9385_ge *ge)
{
	u16 status;

	/* Match the factory fence: command FIFO, 2D queue and busy bit 0. */
	return readw_poll_timeout(ge->regs + GE_REG(GE_REG_STATUS), status,
				  (status & GE_STATUS_IDLE_MASK) == GE_STATUS_IDLE &&
				  (status & GE_STATUS_FIFO_SLOTS) >= GE_STATUS_FIFO_EMPTY,
				  10, GE_TIMEOUT_US);
}

static void mso9385_ge_reset(struct mso9385_ge *ge)
{
	/* GE_WaitIdle recovers a stuck engine by clearing registers 0 and 1. */
	ge_write(ge, GE_REG_EN, 0);
	ge_write(ge, GE_REG_CONFIG, 0);
	ge_write(ge, GE_REG_CONFIG, GE_ENABLE);
	ge_write(ge, GE_REG_EN, GE_ENABLE);
	ge_write(ge, GE_REG_RESET_CFG, 0x0100);
	ge_write(ge, GE_REG_ROTATE, GE_ROTATE_DEFAULT);
	ge_write(ge, GE_REG_BLEND_COEF, 0xff00);
	ge_write(ge, 3, 0x000d);
	ge_write(ge, 0x1e, 0x00c0);
	ge_write(ge, GE_REG_CONFIG, GE_CONFIG_INIT | GE_ENABLE);
}

static bool mso9385_ge_miu0_valid(dma_addr_t dma, size_t len)
{
	/* display-bus dma-ranges maps MIU0 into the low 31 bits. */
	return dma < MIU0_BUS_SIZE && len <= MIU0_BUS_SIZE - dma &&
	       IS_ALIGNED(dma, 2);
}

static void mso9385_ge_program_axis(struct mso9385_ge *ge,
				    unsigned int ratio_reg, unsigned int phase_reg,
				    unsigned int src, unsigned int dst)
{
	u32 step = GE_SCALE_ONE;
	u16 phase = 0;

	/* GE_CalcBltScaleRatio and GE_Divide2Fixed use truncating Q12. */
	if (src != dst) {
		int center = ((int)src - (int)dst) * GE_SCALE_ONE / (2 * (int)dst);

		step = min(src * GE_SCALE_ONE / dst, (u32)GE_SCALE_MAX_STEP);
		phase = center & GE_SCALE_PHASE_MASK;
		if (src < dst)
			phase |= GE_SCALE_ONE;
	}

	/* The top bit of the U5.12 step is stored in phase bit 15. */
	ge_write(ge, ratio_reg, step & 0xffff);
	ge_write(ge, phase_reg, phase | ((step >> 16) << 15));
}

/* The destination command uses pre-rotation dimensions and a rotated origin. */
static void mso9385_ge_dst_window(struct mso9385_ge *ge, unsigned int w,
				  unsigned int h, unsigned int rotation)
{
	u16 x = 0, y = 0;

	if (rotation == 1)
		x = h - 1;
	else if (rotation == 2) {
		x = w - 1;
		y = h - 1;
	} else if (rotation == 3) {
		y = w - 1;
	}
	ge_write(ge, GE_REG_DST_X0, x);
	ge_write(ge, GE_REG_DST_Y0, y);
	ge_write(ge, GE_REG_DST_X1, x + w - 1);
	ge_write(ge, GE_REG_DST_Y1, y + h - 1);
}

static void mso9385_ge_program(struct mso9385_ge *ge,
			       const struct mso9385_ge_ctx *ctx,
			       const struct mso9385_ge_buffer *buf, bool fill,
			       u32 src, u32 dst)
{
	const struct v4l2_pix_format *in = &ctx->src.pix;
	const struct v4l2_pix_format *out = &ctx->dst.pix;
	const struct mso9385_ge_format *in_fmt = mso9385_ge_find_format(in->pixelformat);
	const struct mso9385_ge_format *out_fmt = mso9385_ge_find_format(out->pixelformat);
	const struct v4l2_rect *crop = &ctx->crop;
	unsigned int dst_w = out->width, dst_h = out->height;
	unsigned int rotation = fill ? 0 : buf->rotation;
	bool blend = !fill && buf->operation == V4L2_MSO9385_GE_ALPHA_BLEND;
	bool copy_alpha = !fill && out_fmt->has_alpha;
	bool scale;
	u16 config = GE_CONFIG_INIT | GE_ENABLE;
	u16 enable = GE_ENABLE;
	u16 cmd = GE_CMD_BITBLT;
	u16 csc = (!fill && in_fmt->yuv ? GE_CSC_SRC_YUYV : 0) |
		  (out_fmt->yuv ? GE_CSC_DST_YUYV : 0);

	if (rotation & 1)
		swap(dst_w, dst_h);
	scale = !fill && (crop->width != dst_w || crop->height != dst_h);
	if (fill) {
		cmd = GE_CMD_FILL;
	} else {
		/* GE_NonOnePixelModeCaps requires one-pixel mode on upscale. */
		if (rotation || !IS_ALIGNED(in->bytesperline | out->bytesperline, 32) ||
		    crop->width < dst_w || crop->height < dst_h) {
			config |= GE_EXT_PIXEL_MODE;
			enable |= GE_EXT_PIXEL_MODE | GE_ONE_PIXEL;
		}
		/* MDrv_GE_BitBltEX selects stretch and uses explicit source size. */
		if (scale) {
			config |= GE_EXT_PIXEL_MODE | GE_CONFIG_SCALE;
			cmd |= GE_CMD_SCALE;
		}
	}
	if (blend || copy_alpha) {
		ge_write(ge, GE_REG_BLEND_COEF, 0xff00 |
			 (blend ? GE_BLEND_SRC_ALPHA : GE_BLEND_COPY));
		ge_write(ge, GE_REG_BLEND_ALPHA,
			 !blend && in_fmt->has_alpha ? GE_DST_ALPHA_SOURCE : 0);
		ge_write(ge, GE_REG_ALPHA_CONST, GE_ALPHA_OPAQUE);
		enable |= GE_ENABLE_BLEND;
	}
	ge_write(ge, GE_REG_CONFIG, config);
	ge_write(ge, GE_REG_EN, enable);
	if (!rotation && !scale && (enable & GE_ONE_PIXEL) &&
	    (ge_read(ge, GE_REG_EN) & GE_EXT_PIXEL_MODE))
		ge_write(ge, GE_REG_EN, enable | GE_CALC_SRC_SIZE);

	/*
	 * MDrv_GE_SetYUVMode packs CSC in the low byte of register 0x1f.
	 * The finite C2P patch probe establishes BT.601 limited YUYV -> RGB
	 * and RGB -> limited/full YUYV. Bit 2 clamps; it is not a matrix select.
	 * MDrv_GE_BitBltEX bypasses CSC only for YUV422 -> YUV422.
	 */
	if (fill || !(in_fmt->yuv && out_fmt->yuv))
		csc |= GE_CSC_CONVERT;
	if (!in_fmt->yuv && out_fmt->yuv &&
	    out->quantization == V4L2_QUANTIZATION_FULL_RANGE)
		csc |= GE_CSC_RGB_TO_YUV_FULL;
	/* GE_ConvertAPIAddr2HAL leaves bit 31 clear for MIU0. */
	ge_write(ge, GE_REG_MIU_SELECT,
		 (ge_read(ge, GE_REG_MIU_SELECT) &
		  ~(GENMASK(8, 0) | BIT(13) | BIT(14))) | csc);
	ge_write(ge, GE_REG_DST_ADDR_LO, dst);
	ge_write(ge, GE_REG_DST_ADDR_HI, dst >> 16);
	ge_write(ge, GE_REG_DST_STRIDE, out->bytesperline);
	/* MDrv_GE_Set{Src,Dst}Buffer format programming: 0x34 low/high 5 bits. */
	ge_write(ge, GE_REG_FORMAT,
		 (out_fmt->hw_format << 8) | (fill ? out_fmt : in_fmt)->hw_format);
	ge_write(ge, GE_REG_CLIP_LEFT, 0);
	ge_write(ge, GE_REG_CLIP_RIGHT, out->width - 1);
	ge_write(ge, GE_REG_CLIP_TOP, 0);
	ge_write(ge, GE_REG_CLIP_BOTTOM, out->height - 1);
	ge_write(ge, GE_REG_ROTATE, GE_ROTATE_DEFAULT | rotation);
	mso9385_ge_dst_window(ge, dst_w, dst_h, rotation);

	if (fill) {
		/* MDrv_GE_FillRect writes opaque ARGB8888 to the color registers. */
		u32 argb = 0xff000000 | (swab32(buf->bg_color) >> 8);

		ge_write(ge, GE_REG_SRC_WIDTH, out->width);
		ge_write(ge, GE_REG_SRC_HEIGHT, out->height);
		ge_write(ge, GE_REG_COLOR_BG, argb);
		ge_write(ge, GE_REG_COLOR_AR, argb >> 16);
	} else {
		ge_write(ge, GE_REG_SRC_ADDR_LO, src);
		ge_write(ge, GE_REG_SRC_ADDR_HI, src >> 16);
		ge_write(ge, GE_REG_SRC_STRIDE, in->bytesperline);
		ge_write(ge, GE_REG_SRC_X, crop->left);
		ge_write(ge, GE_REG_SRC_Y, crop->top);
		ge_write(ge, GE_REG_SRC_WIDTH, crop->width);
		ge_write(ge, GE_REG_SRC_HEIGHT, crop->height);
		mso9385_ge_program_axis(ge, GE_REG_X_RATIO, GE_REG_X_PHASE,
					crop->width, dst_w);
		mso9385_ge_program_axis(ge, GE_REG_Y_RATIO, GE_REG_Y_PHASE,
					crop->height, dst_h);
	}
	mstar_flush_miu_pipe();
	ge_write(ge, GE_REG_CMD, cmd);
}

static struct mso9385_ge_frame *mso9385_ge_frame(struct mso9385_ge_ctx *ctx,
					 enum v4l2_buf_type type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ? &ctx->src : &ctx->dst;
}

static int mso9385_ge_run(struct mso9385_ge *ge, const struct mso9385_ge_ctx *ctx,
			  const struct mso9385_ge_buffer *buf, bool fill, u32 src, u32 dst)
{
	/* GE reads back the processed tag, which follows the drawing command. */
	u16 tag = ge_read(ge, GE_REG_TAG) + 1;
	u16 done;
	unsigned int i;
	int ret;

	mso9385_ge_program(ge, ctx, buf, fill, src, dst);
	for (i = 0; i < 8; i++)
		ge_write(ge, GE_REG_TAG, tag);
	ret = readw_poll_timeout(ge->regs + GE_REG(GE_REG_TAG), done,
				 done == tag, 10, GE_TIMEOUT_US);
	if (!ret)
		ret = mso9385_ge_wait_idle(ge);
	return ret;
}

static void mso9385_ge_job(struct work_struct *work)
{
	struct mso9385_ge *ge = container_of(work, struct mso9385_ge, job);
	struct mso9385_ge_ctx *ctx = ge->curr;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(ctx->m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(ctx->m2m_ctx);
	struct mso9385_ge_buffer *buf = container_of(src, struct mso9385_ge_buffer,
						     m2m_buf.vb);
	dma_addr_t src_dma = 0;
	dma_addr_t dst_dma = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	enum vb2_buffer_state state = VB2_BUF_STATE_ERROR;
	bool fill = buf->operation == V4L2_MSO9385_GE_SOLID_FILL;
	int ret;

	if (!mso9385_ge_miu0_valid(dst_dma, ctx->dst.pix.sizeimage))
		goto finish;
	if (!fill) {
		src_dma = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
		if (!mso9385_ge_miu0_valid(src_dma, ctx->src.pix.sizeimage) ||
		    (src_dma < dst_dma + ctx->dst.pix.sizeimage &&
		     dst_dma < src_dma + ctx->src.pix.sizeimage))
			goto finish;
	}

	ret = 0;
	if (buf->operation == V4L2_MSO9385_GE_ALPHA_BLEND)
		ret = mso9385_ge_run(ge, ctx, buf, true, 0, dst_dma);
	if (!ret)
		ret = mso9385_ge_run(ge, ctx, buf, fill, src_dma, dst_dma);
	if (ret) {
		dev_err_ratelimited(ge->dev, "GE operation timed out\n");
		mso9385_ge_reset(ge);
		goto finish;
	}
	mstar_flush_miu_pipe();
	v4l2_m2m_buf_copy_metadata(src, dst, true);
	vb2_set_plane_payload(&dst->vb2_buf, 0, ctx->dst.pix.sizeimage);
	src->sequence = dst->sequence = ctx->sequence++;
	state = VB2_BUF_STATE_DONE;

finish:
	v4l2_m2m_buf_done_and_job_finish(ge->m2m_dev, ctx->m2m_ctx, state);
}

static void mso9385_ge_device_run(void *priv)
{
	struct mso9385_ge_ctx *ctx = priv;
	struct mso9385_ge *ge = ctx->ge;

	ge->curr = ctx;
	schedule_work(&ge->job);
}

static const struct v4l2_m2m_ops mso9385_ge_m2m_ops = {
	.device_run = mso9385_ge_device_run,
};

static int mso9385_ge_queue_setup(struct vb2_queue *vq,
					 unsigned int *nbuffers,
					 unsigned int *nplanes,
					 unsigned int sizes[],
					 struct device *alloc_devs[])
{
	struct mso9385_ge_ctx *ctx = vb2_get_drv_priv(vq);
	struct mso9385_ge_frame *f = mso9385_ge_frame(ctx, vq->type);

	if (*nplanes)
		return *nplanes != 1 || sizes[0] < f->pix.sizeimage ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = f->pix.sizeimage;
	return 0;
}

static int mso9385_ge_buf_prepare(struct vb2_buffer *vb)
{
	struct mso9385_ge_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct mso9385_ge_frame *f = mso9385_ge_frame(ctx, vb->vb2_queue->type);

	if (vb2_plane_size(vb, 0) < f->pix.sizeimage)
		return -EINVAL;
	if (V4L2_TYPE_IS_OUTPUT(vb->type)) {
		if (vb2_get_plane_payload(vb, 0) < f->pix.sizeimage)
			return -EINVAL;
	} else {
		vb2_set_plane_payload(vb, 0, 0);
	}
	return 0;
}

static void mso9385_ge_buf_queue(struct vb2_buffer *vb)
{
	struct mso9385_ge_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void mso9385_ge_stop_streaming(struct vb2_queue *vq)
{
	struct mso9385_ge_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *buf;

	while ((buf = V4L2_TYPE_IS_OUTPUT(vq->type) ?
		v4l2_m2m_src_buf_remove(ctx->m2m_ctx) :
		v4l2_m2m_dst_buf_remove(ctx->m2m_ctx)))
		v4l2_m2m_buf_done(buf, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops mso9385_ge_qops = {
	.queue_setup = mso9385_ge_queue_setup,
	.buf_prepare = mso9385_ge_buf_prepare,
	.buf_queue = mso9385_ge_buf_queue,
	.stop_streaming = mso9385_ge_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

static int mso9385_ge_queue_init(void *priv, struct vb2_queue *src,
				 struct vb2_queue *dst)
{
	struct mso9385_ge_ctx *ctx = priv;
	int ret;

	memset(src, 0, sizeof(*src));
	src->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src->io_modes = VB2_MMAP;
	src->drv_priv = ctx;
	src->ops = &mso9385_ge_qops;
	src->mem_ops = &vb2_dma_contig_memops;
	src->buf_struct_size = sizeof(struct mso9385_ge_buffer);
	src->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src->lock = &ctx->ge->mutex;
	src->dev = ctx->ge->dev;
	ret = vb2_queue_init(src);
	if (ret)
		return ret;

	memset(dst, 0, sizeof(*dst));
	dst->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst->io_modes = VB2_MMAP;
	dst->drv_priv = ctx;
	dst->ops = &mso9385_ge_qops;
	dst->mem_ops = &vb2_dma_contig_memops;
	dst->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst->lock = &ctx->ge->mutex;
	dst->dev = ctx->ge->dev;
	return vb2_queue_init(dst);
}

static int mso9385_ge_enum_fmt(struct file *file, void *fh,
				       struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(mso9385_ge_formats))
		return -EINVAL;
	f->pixelformat = mso9385_ge_formats[f->index].fourcc;
	return 0;
}

static void mso9385_ge_try_fmt(struct v4l2_pix_format *pix)
{
	const struct mso9385_ge_format *fmt = mso9385_ge_find_format(pix->pixelformat);

	pix->pixelformat = fmt->fourcc;
	pix->width = clamp_t(u32, pix->width, 1, GE_MAX_DIM);
	if (fmt->yuv)
		pix->width = max(pix->width & ~1U, 2U);
	pix->height = clamp_t(u32, pix->height, 1, GE_MAX_DIM);
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = pix->width * fmt->bytes_per_pixel;
	pix->sizeimage = pix->bytesperline * pix->height;
	if (fmt->yuv) {
		if (!pix->colorspace)
			pix->colorspace = V4L2_COLORSPACE_SMPTE170M;
		if (!pix->ycbcr_enc)
			pix->ycbcr_enc = V4L2_MAP_YCBCR_ENC_DEFAULT(pix->colorspace);
		if (!pix->quantization)
			pix->quantization = V4L2_MAP_QUANTIZATION_DEFAULT(false,
						pix->colorspace, pix->ycbcr_enc);
	} else {
		pix->colorspace = V4L2_COLORSPACE_SRGB;
		pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
		if (!pix->quantization)
			pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	}
	if (!pix->xfer_func)
		pix->xfer_func = V4L2_MAP_XFER_FUNC_DEFAULT(pix->colorspace);
}

static int mso9385_ge_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mso9385_ge_ctx *ctx = fh_to_ctx(file);
	struct mso9385_ge_frame *frame = mso9385_ge_frame(ctx, f->type);

	f->fmt.pix = frame->pix;
	return 0;
}

static int mso9385_ge_try_fmt_ioctl(struct file *file, void *fh,
					struct v4l2_format *f)
{
	mso9385_ge_try_fmt(&f->fmt.pix);
	return 0;
}

static int mso9385_ge_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mso9385_ge_ctx *ctx = fh_to_ctx(file);
	struct mso9385_ge_frame *frame = mso9385_ge_frame(ctx, f->type);

	mso9385_ge_try_fmt(&f->fmt.pix);
	if (vb2_is_busy(v4l2_m2m_get_src_vq(ctx->m2m_ctx)) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->m2m_ctx)))
		return -EBUSY;
	frame->pix = f->fmt.pix;
	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ctx->crop = (struct v4l2_rect){
			.width = frame->pix.width, .height = frame->pix.height,
		};
	}
	return 0;
}

static int mso9385_ge_g_selection(struct file *file, void *fh, struct v4l2_selection *s)
{
	struct mso9385_ge_ctx *ctx = fh_to_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;
	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
		s->r = ctx->crop;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r = (struct v4l2_rect){
			.width = ctx->src.pix.width, .height = ctx->src.pix.height,
		};
		return 0;
	default:
		return -EINVAL;
	}
}

static int mso9385_ge_s_selection(struct file *file, void *fh, struct v4l2_selection *s)
{
	struct mso9385_ge_ctx *ctx = fh_to_ctx(file);
	const struct v4l2_pix_format *src = &ctx->src.pix;
	const struct v4l2_rect *r = &s->r;

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT || s->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;
	if (vb2_is_busy(v4l2_m2m_get_src_vq(ctx->m2m_ctx)))
		return -EBUSY;
	if (r->left < 0 || r->top < 0 || r->left >= src->width || r->top >= src->height ||
	    !r->width || !r->height || r->width > src->width - r->left ||
	    r->height > src->height - r->top)
		return -ERANGE;
	if (mso9385_ge_find_format(src->pixelformat)->yuv &&
	    !IS_ALIGNED(r->left | r->width, 2))
		return -EINVAL;
	ctx->crop = *r;
	return 0;
}

static int mso9385_ge_check_color(const struct mso9385_ge_ctx *ctx,
				  const struct mso9385_ge_buffer *buf)
{
	const struct v4l2_pix_format *src = &ctx->src.pix;
	const struct v4l2_pix_format *dst = &ctx->dst.pix;
	bool src_yuv = buf->operation != V4L2_MSO9385_GE_SOLID_FILL &&
		       mso9385_ge_find_format(src->pixelformat)->yuv;
	bool dst_yuv = mso9385_ge_find_format(dst->pixelformat)->yuv;

	if (!src_yuv && !dst_yuv)
		return buf->operation == V4L2_MSO9385_GE_SOLID_FILL ||
		       src->quantization == dst->quantization ? 0 : -EINVAL;
	/* Fill and alpha compositing are currently RGB-only operations. */
	if (buf->operation != V4L2_MSO9385_GE_COPY_OR_SCALE)
		return -EINVAL;
	if (src_yuv && dst_yuv)
		return src->colorspace == dst->colorspace &&
		       src->ycbcr_enc == dst->ycbcr_enc &&
		       src->quantization == dst->quantization &&
		       src->xfer_func == dst->xfer_func ? 0 : -EINVAL;
	/* No programmable GE matrix or full-range YUV input mode is established. */
	if (src_yuv)
		return src->ycbcr_enc == V4L2_YCBCR_ENC_601 &&
		       src->quantization == V4L2_QUANTIZATION_LIM_RANGE &&
		       dst->quantization == V4L2_QUANTIZATION_FULL_RANGE ? 0 : -EINVAL;
	return src->quantization == V4L2_QUANTIZATION_FULL_RANGE &&
	       dst->ycbcr_enc == V4L2_YCBCR_ENC_601 &&
	       (dst->quantization == V4L2_QUANTIZATION_LIM_RANGE ||
		dst->quantization == V4L2_QUANTIZATION_FULL_RANGE) ? 0 : -EINVAL;
}

static int mso9385_ge_qbuf(struct file *file, void *fh, struct v4l2_buffer *b)
{
	struct mso9385_ge_ctx *ctx = fh_to_ctx(file);
	struct mso9385_ge_buffer *buf;
	struct vb2_buffer *vb;
	unsigned int dst_w = ctx->dst.pix.width, dst_h = ctx->dst.pix.height;

	if (b->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return v4l2_m2m_ioctl_qbuf(file, fh, b);

	vb = vb2_get_buffer(v4l2_m2m_get_src_vq(ctx->m2m_ctx), b->index);
	if (!vb || vb->state != VB2_BUF_STATE_DEQUEUED)
		return v4l2_m2m_ioctl_qbuf(file, fh, b);

	/*
	 * Snapshot before vb2 publishes the buffer. The job never takes a lock
	 * held by STREAMOFF while it waits for that job to finish.
	 */
	buf = container_of(to_vb2_v4l2_buffer(vb), struct mso9385_ge_buffer,
			   m2m_buf.vb);
	mutex_lock(ctx->ctrl_handler.lock);
	buf->operation = ctx->operation->cur.val;
	buf->rotation = ctx->rotate->cur.val / 90;
	buf->bg_color = ctx->bg_color->cur.val;
	mutex_unlock(ctx->ctrl_handler.lock);
	if (mso9385_ge_check_color(ctx, buf))
		return -EINVAL;
	if (buf->operation != V4L2_MSO9385_GE_SOLID_FILL) {
		if (buf->operation == V4L2_MSO9385_GE_ALPHA_BLEND &&
		    !mso9385_ge_find_format(ctx->src.pix.pixelformat)->has_alpha)
			return -EINVAL;
		if (buf->rotation & 1)
			swap(dst_w, dst_h);
		/* GE_SetBltScaleRatio rejects (source - 1) >= (destination << 5). */
		if (ctx->crop.width > dst_w * GE_SCALE_MAX_DOWNSCALE ||
		    ctx->crop.height > dst_h * GE_SCALE_MAX_DOWNSCALE)
			return -ERANGE;
	}

	return v4l2_m2m_ioctl_qbuf(file, fh, b);
}

static int mso9385_ge_querycap(struct file *file, void *fh,
			       struct v4l2_capability *cap)
{
	strscpy(cap->driver, MSO9385_GE_NAME, sizeof(cap->driver));
	strscpy(cap->card, "MSO9385 GE", sizeof(cap->card));
	strscpy(cap->bus_info, "platform:mso9385-ge", sizeof(cap->bus_info));
	cap->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	cap->capabilities = cap->device_caps | V4L2_CAP_DEVICE_CAPS;
	return 0;
}

static const struct v4l2_ioctl_ops mso9385_ge_ioctl_ops = {
	.vidioc_querycap = mso9385_ge_querycap,
	.vidioc_enum_fmt_vid_cap = mso9385_ge_enum_fmt,
	.vidioc_enum_fmt_vid_out = mso9385_ge_enum_fmt,
	.vidioc_g_fmt_vid_cap = mso9385_ge_g_fmt,
	.vidioc_g_fmt_vid_out = mso9385_ge_g_fmt,
	.vidioc_try_fmt_vid_cap = mso9385_ge_try_fmt_ioctl,
	.vidioc_try_fmt_vid_out = mso9385_ge_try_fmt_ioctl,
	.vidioc_s_fmt_vid_cap = mso9385_ge_s_fmt,
	.vidioc_s_fmt_vid_out = mso9385_ge_s_fmt,
	.vidioc_g_selection = mso9385_ge_g_selection,
	.vidioc_s_selection = mso9385_ge_s_selection,
	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf = mso9385_ge_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
};

static const char * const mso9385_ge_menu[] = {
	[V4L2_MSO9385_GE_COPY_OR_SCALE] = "Copy or Scale",
	[V4L2_MSO9385_GE_SOLID_FILL] = "Solid Fill",
	[V4L2_MSO9385_GE_ALPHA_BLEND] = "Alpha Blend",
	NULL,
};

static const struct v4l2_ctrl_config mso9385_ge_operation = {
	.id = V4L2_CID_MSO9385_GE_OPERATION,
	.name = "GE Operation",
	.type = V4L2_CTRL_TYPE_MENU,
	.max = V4L2_MSO9385_GE_ALPHA_BLEND,
	.def = V4L2_MSO9385_GE_COPY_OR_SCALE,
	.qmenu = mso9385_ge_menu,
};

static int mso9385_ge_open(struct file *file)
{
	struct video_device *vdev = video_devdata(file);
	struct mso9385_ge *ge = video_get_drvdata(vdev);
	struct mso9385_ge_ctx *ctx;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;
	ctx->ge = ge;
	ctx->src.pix.width = 640;
	ctx->src.pix.height = 480;
	ctx->dst.pix = ctx->src.pix;
	mso9385_ge_try_fmt(&ctx->src.pix);
	mso9385_ge_try_fmt(&ctx->dst.pix);
	ctx->crop = (struct v4l2_rect){ .width = ctx->src.pix.width, .height = ctx->src.pix.height };
	v4l2_ctrl_handler_init(&ctx->ctrl_handler, 3);
	ctx->operation = v4l2_ctrl_new_custom(&ctx->ctrl_handler,
					      &mso9385_ge_operation, NULL);
	ctx->bg_color = v4l2_ctrl_new_std(&ctx->ctrl_handler, NULL,
					  V4L2_CID_BG_COLOR, 0, 0xffffff, 1, 0);
	ctx->rotate = v4l2_ctrl_new_std(&ctx->ctrl_handler, NULL,
					V4L2_CID_ROTATE, 0, 270, 90, 0);
	if (ctx->ctrl_handler.error) {
		ret = ctx->ctrl_handler.error;
		goto err_ctrls;
	}
	v4l2_fh_init(&ctx->fh, vdev);
	ctx->fh.ctrl_handler = &ctx->ctrl_handler;
	file->private_data = &ctx->fh;
	ctx->m2m_ctx = v4l2_m2m_ctx_init(ge->m2m_dev, ctx,
					 mso9385_ge_queue_init);
	ctx->fh.m2m_ctx = ctx->m2m_ctx;
	if (IS_ERR(ctx->m2m_ctx)) {
		ret = PTR_ERR(ctx->m2m_ctx);
		v4l2_fh_exit(&ctx->fh);
		goto err_ctrls;
	}
	v4l2_fh_add(&ctx->fh, file);
	return 0;

err_ctrls:
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	kfree(ctx);
	return ret;
}

static int mso9385_ge_release(struct file *file)
{
	struct mso9385_ge_ctx *ctx = fh_to_ctx(file);

	v4l2_m2m_ctx_release(ctx->m2m_ctx);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->ctrl_handler);
	kfree(ctx);
	return 0;
}

static const struct v4l2_file_operations mso9385_ge_fops = {
	.owner = THIS_MODULE,
	.open = mso9385_ge_open,
	.release = mso9385_ge_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

static int mso9385_ge_probe(struct platform_device *pdev)
{
	struct mso9385_ge *ge;
	int ret;

	ge = devm_kzalloc(&pdev->dev, sizeof(*ge), GFP_KERNEL);
	if (!ge)
		return -ENOMEM;
	ge->dev = &pdev->dev;
	mutex_init(&ge->mutex);
	INIT_WORK(&ge->job, mso9385_ge_job);
	platform_set_drvdata(pdev, ge);

	ge->regs = devm_platform_ioremap_resource_byname(pdev, "ge");
	if (IS_ERR(ge->regs))
		return PTR_ERR(ge->regs);
	ge->clock = devm_platform_ioremap_resource_byname(pdev, "clk");
	if (IS_ERR(ge->clock))
		return PTR_ERR(ge->clock);

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(31));
	if (ret)
		return ret;
	ret = mso9385_image_dma_init(ge->dev);
	if (ret)
		return ret;

	mso9385_ge_clock(ge, true);
	mso9385_ge_reset(ge);
	ret = mso9385_ge_wait_idle(ge);
	if (ret) {
		dev_err(&pdev->dev, "GE did not reach idle after initialization\n");
		goto err_clock;
	}
	ge->m2m_dev = v4l2_m2m_init(&mso9385_ge_m2m_ops);
	if (IS_ERR(ge->m2m_dev)) {
		ret = PTR_ERR(ge->m2m_dev);
		goto err_clock;
	}
	ret = v4l2_device_register(&pdev->dev, &ge->v4l2_dev);
	if (ret)
		goto err_m2m;
	ge->vdev = video_device_alloc();
	if (!ge->vdev) {
		ret = -ENOMEM;
		goto err_v4l2;
	}
	strscpy(ge->vdev->name, MSO9385_GE_NAME, sizeof(ge->vdev->name));
	ge->vdev->fops = &mso9385_ge_fops;
	ge->vdev->ioctl_ops = &mso9385_ge_ioctl_ops;
	ge->vdev->lock = &ge->mutex;
	ge->vdev->v4l2_dev = &ge->v4l2_dev;
	ge->vdev->vfl_dir = VFL_DIR_M2M;
	ge->vdev->release = video_device_release;
	ge->vdev->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	video_set_drvdata(ge->vdev, ge);
	ret = video_register_device(ge->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_vdev;
	return 0;

err_vdev:
	video_device_release(ge->vdev);
err_v4l2:
	v4l2_device_unregister(&ge->v4l2_dev);
err_m2m:
	v4l2_m2m_release(ge->m2m_dev);
err_clock:
	mso9385_ge_clock(ge, false);
	return ret;
}

static void mso9385_ge_remove(struct platform_device *pdev)
{
	struct mso9385_ge *ge = platform_get_drvdata(pdev);

	v4l2_m2m_suspend(ge->m2m_dev);
	flush_work(&ge->job);
	video_unregister_device(ge->vdev);
	v4l2_device_unregister(&ge->v4l2_dev);
	v4l2_m2m_release(ge->m2m_dev);
	mso9385_ge_clock(ge, false);
}

static const struct of_device_id mso9385_ge_of_match[] = {
	{ .compatible = "mstar,mso9385-ge" },
	{ }
};
MODULE_DEVICE_TABLE(of, mso9385_ge_of_match);

static struct platform_driver mso9385_ge_driver = {
	.probe = mso9385_ge_probe,
	.remove = mso9385_ge_remove,
	.driver = {
		.name = MSO9385_GE_NAME,
		.of_match_table = mso9385_ge_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(mso9385_ge_driver);

MODULE_DESCRIPTION("MStar MSO9385 GE RGB/YUYV V4L2 mem2mem driver");
MODULE_LICENSE("GPL");
