/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Goke GK6323V100C VDH (V5R7B5) video decoder.
 * Standalone driver isolated from HiSilicon CV200/MV310 histb-vdec.
 */
#ifndef GK_VDEC_H
#define GK_VDEC_H

#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/videodev2.h>
#include <media/media-device.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fh.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>

#define GK_VDEC_NAME			"gk-vdec"

#define GK_VDEC_MIN_WIDTH		64U
#define GK_VDEC_MIN_HEIGHT		64U
#define GK_VDEC_MAX_WIDTH		4096U
#define GK_VDEC_MAX_HEIGHT		2304U
#define GK_VDEC_DEFAULT_WIDTH		1280U
#define GK_VDEC_DEFAULT_HEIGHT		720U
#define GK_VDEC_DEFAULT_BITSTREAM	SZ_1M
#define GK_VDEC_MAX_BITSTREAM		SZ_8M
#define GK_VDEC_STREAM_GUARD		64U

/* Unified DOWN message arena layout */
#define GK_VDEC_DOWN_SIZE		0x3dc00U /* 252928 bytes */
#define GK_VDEC_DOWN_CORE_OFF		0x00100U
#define GK_VDEC_DOWN_PIC_OFF		0x00800U
#define GK_VDEC_DOWN_SLICE_OFF		0x00e00U
#define GK_VDEC_DOWN_REPORT_OFF		0x32e80U
#define GK_VDEC_DOWN_TILE_POS_OFF	0x33b00U
#define GK_VDEC_SLICE_SLOT_SIZE		0x00400U
#define GK_VDEC_H264_MAX_SLICES		136U
#define GK_VDEC_HEVC_MAX_SLICES		200U
#define GK_VDEC_HEVC_MAX_ENTRY_POINTS	256U
#define GK_VDEC_AVS_MAX_SLICES		200U
#define GK_VDEC_MAX_UP_REPORTS		200U

/* Shared VDH external scratch layout (512 KiB) */
#define GK_VDEC_EXT_SIZE		SZ_512K
#define GK_VDEC_EXT_H264_CABAC_OFF	0x00000U
#define GK_VDEC_EXT_HEVC_CABAC_OFF	0x01800U
#define GK_VDEC_EXT_SCRATCH_OFF		0x02000U
/* Base scratch offsets relative to EXT_SCRATCH_OFF */
#define GK_VDEC_EXT_BASE_SED_OFF	0x00000U
#define GK_VDEC_EXT_BASE_PMV_OFF	0x02d00U
#define GK_VDEC_EXT_BASE_RCN_OFF	0x06900U
#define GK_VDEC_EXT_BASE_DBLK_OFF	0x0a500U
/* H.264 top-line scratch offsets relative to EXT_SCRATCH_OFF */
#define GK_VDEC_EXT_H264_SED_OFF	(GK_VDEC_EXT_SCRATCH_OFF + 0x00000U)
#define GK_VDEC_EXT_H264_PMV_OFF	(GK_VDEC_EXT_SCRATCH_OFF + 0x06000U)
#define GK_VDEC_EXT_H264_RCN_OFF	(GK_VDEC_EXT_SCRATCH_OFF + 0x0e000U)
#define GK_VDEC_EXT_H264_DBLK_OFF	(GK_VDEC_EXT_SCRATCH_OFF + 0x1e000U)
/* HEVC scratch offsets relative to EXT_SCRATCH_OFF */
#define GK_VDEC_EXT_HEVC_SED_OFF	0x00000U
#define GK_VDEC_EXT_HEVC_PMV_TOP_OFF	0x01000U
#define GK_VDEC_EXT_HEVC_PMV_LEFT_OFF	0x04000U
#define GK_VDEC_EXT_HEVC_RCN_OFF	0x05b00U
#define GK_VDEC_EXT_HEVC_DBLK_TOP_OFF	0x08300U
#define GK_VDEC_EXT_HEVC_SAO_TOP_OFF	0x13400U
#define GK_VDEC_EXT_HEVC_DBLK_LEFT_OFF	0x19700U
#define GK_VDEC_EXT_HEVC_SAO_LEFT_OFF	0x1cf00U
/* VP9 scratch offsets relative to EXT_SCRATCH_OFF */
#define GK_VDEC_EXT_VP9_SED_OFF		0x00000U
#define GK_VDEC_EXT_VP9_PMV_TOP_OFF	0x01000U
#define GK_VDEC_EXT_VP9_RCN_OFF		0x05800U
#define GK_VDEC_EXT_VP9_DBLK_TOP_OFF	0x08800U
#define GK_VDEC_EXT_VP9_SAO_TOP_OFF	0x1c8f0U
#define GK_VDEC_EXT_VP9_PUB34_OFF	0x285f0U
#define GK_VDEC_EXT_VP9_CORE60_OFF	0x6bdf0U
/* AVS2 scratch offsets relative to EXT_SCRATCH_OFF */
#define GK_VDEC_EXT_AVS2_SED_OFF	0x00000U
#define GK_VDEC_EXT_AVS2_PMV_TOP_OFF	0x01000U
#define GK_VDEC_EXT_AVS2_RCN_OFF	0x04000U
#define GK_VDEC_EXT_AVS2_DBLK_TOP_OFF	0x06800U
#define GK_VDEC_EXT_AVS2_SAO_TOP_OFF	0x11900U
#define GK_VDEC_EXT_AVS2_SAO_LEFT_OFF	0x17c00U

/* SMMU 1:1 identity table covering 2 GiB physical RAM (4 KiB pages) */
#define GK_VDEC_SMMU_MAX_PHYS		0x80000000ULL
#define GK_VDEC_SMMU_PT_SIZE		SZ_2M

/* Shared DPB / APC constants */
#define GK_VDEC_DPB_SIZE		16U
#define GK_VDEC_H264_DPB_SIZE		GK_VDEC_DPB_SIZE
#define GK_VDEC_APC_INVALID		(-1)

struct gk_vdec_dma_buf {
	void *cpu;
	dma_addr_t dma;
	size_t size;
	bool noncoherent;
};

struct gk_vdec_avs_meta {
	bool valid;
	bool anchor;
	bool interlaced;
	bool top_field_first;
	u8 picture_structure;
	u8 picture_coding_type;
	u32 picture_distance;
};

struct gk_vdec_frame_buf {
	struct v4l2_m2m_buffer m2m_buf;
	struct gk_vdec_dma_buf recon;
	struct gk_vdec_dma_buf pmv;
	struct gk_vdec_avs_meta avs;
	s8 apc_slot;
	s8 vp9_slot_id;
	u64 ref_ts;
	u32 width;
	u32 height;
	u32 pitch;
	u32 y_bytes;
	u32 stride_2b;
	u32 offset_2b;
	u32 y_bytes_2b;
	bool linear;
	bool ten_bit;
	bool direct_capture;
	bool recon_valid;
	bool monochrome;
};

struct gk_vdec_hw_result {
	u32 pxp_status;
	u32 reports;
	u32 mmu_fault;
	bool timed_out;
};

struct gk_vdec_dev {
	struct device *dev;
	struct regmap *crg;
	void __iomem *core;
	void __iomem *wrap;
	void __iomem *mmu;

	int pxp_irq;
	int smmu_irq;

	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m_dev;
	struct mutex dev_mutex;

	struct mutex hw_lock;
	spinlock_t irq_lock;
	struct completion job_done;
	u32 irq_pxp_status;
	u32 irq_reports;
	u32 irq_mmu_fault;
	bool irq_active;
	u16 job_seq;

	/* Shared local SMMU page table & fault sinks */
	struct gk_vdec_dma_buf smmu_pt;
	struct gk_vdec_dma_buf smmu_rd_sink;
	struct gk_vdec_dma_buf smmu_wr_sink;
	/* Shared VDH external scratch + CABAC tables */
	struct gk_vdec_dma_buf ext_mem;

	/* Diagnostics counters */
	atomic64_t jobs_ok;
	atomic64_t jobs_err;
};

struct gk_vdec_ctx {
	struct v4l2_fh fh;
	struct gk_vdec_dev *vdec;
	struct v4l2_ctrl_handler ctrl_handler;

	struct v4l2_pix_format src_fmt;
	struct v4l2_pix_format dst_fmt;
	u32 dst_seq;
	u32 src_seq;

	/* Per-context DOWN message & RBSP bitstream buffers */
	struct gk_vdec_dma_buf down_msg;
	struct gk_vdec_dma_buf bitstream;

	/* Shared per-job metadata */
	bool job_inner_ram;
	u32 job_total_units;

	/* H.264 per-stream & multi-slice state */
	struct gk_vdec_frame_buf *apc[GK_VDEC_DPB_SIZE];
	struct v4l2_ctrl_h264_decode_params h264_decode;
	struct v4l2_ctrl_h264_sps h264_sps;
	struct v4l2_ctrl_h264_pps h264_pps;
	struct v4l2_ctrl_h264_scaling_matrix h264_scaling;
	bool h264_controls_valid;
	bool h264_partial;
	u32 h264_slices;
	u32 h264_stream_bytes;
	u32 h264_total_mbs;
	u32 h264_last_first_mb;
	bool h264_inner_ram;
	struct gk_vdec_frame_buf *h264_cur_frame;
	struct vb2_v4l2_buffer *h264_pending_dst;
	bool h264_pending_field;
	bool h264_pending_bottom;
	u64 h264_pending_ts;

	/* VP9 per-context persistent buffers & frame state */
	struct gk_vdec_dma_buf vp9_seg_id;
	struct gk_vdec_dma_buf vp9_prob_tab;
	struct gk_vdec_dma_buf vp9_pmv;
	struct v4l2_vp9_segmentation vp9_seg;
	struct v4l2_vp9_segmentation vp9_pending_seg;
	bool vp9_have_state;
	bool vp9_pending_valid;
	u32 vp9_last_flags;
	u32 vp9_pending_flags;
	u32 vp9_prev_w;
	u32 vp9_prev_h;
	u32 vp9_pending_w;
	u32 vp9_pending_h;
	u8 vp9_next_slot_id;

	/* MPEG-2 / MPEG-1 interlaced field-pair state */
	struct vb2_v4l2_buffer *mpeg2_pending_dst;
	bool mpeg2_pending_field;
	u8 mpeg2_pending_structure;
	u8 mpeg2_pending_coding_type;
	u64 mpeg2_pending_ts;


	/* MPEG-1 stateful M2M decoder state */
	struct gk_vdec_mpeg1 *mpeg1;
	struct gk_vdec_mpeg4 *mpeg4;
	struct gk_vdec_vc1 *vc1;
	struct gk_vdec_vp6 *vp6;
	/* VP8 per-context persistent buffers & frame state */
	struct gk_vdec_dma_buf vp8_seg_id;
	struct gk_vdec_dma_buf vp8_prob_tab;
	bool vp8_have_state;
	bool vp8_pending_valid;
	u8 vp8_last_frame_type;
	u8 vp8_last_filter_type;
	u8 vp8_last_sharpness;
	u8 vp8_pending_frame_type;
	u8 vp8_pending_filter_type;
	u8 vp8_pending_sharpness;

	/* AVS2 stateful M2M decoder state */
	struct gk_vdec_avs2 *avs2;
	bool avs2_ten_bit;
};

extern int gk_vdec_uv_order_override;
extern int gk_vdec_force_linear;

static inline struct gk_vdec_ctx *fh_to_gk_ctx(struct v4l2_fh *fh)
{
	return container_of(fh, struct gk_vdec_ctx, fh);
}

static inline struct gk_vdec_frame_buf *
vb2_to_gk_frame(struct vb2_v4l2_buffer *vb)
{
	return container_of(vb, struct gk_vdec_frame_buf, m2m_buf.vb);
}

/* Factory pdt_get_dec_size pitch rule: 256/512 alignment */
static inline u32 gk_vdec_vdh_pitch(u32 width)
{
	if (width & 255U)
		return (width & ~255U) + ((width & 256U) ? 512U : 256U);
	return width;
}

static inline bool gk_vdec_dma_ok(dma_addr_t dma, size_t size)
{
	return dma && size && (u64)dma + size <= GK_VDEC_SMMU_MAX_PHYS;
}

static inline void gk_vdec_down_put(void *down, u32 offset, u32 val)
{
	((__le32 *)down)[offset / sizeof(__le32)] = cpu_to_le32(val);
}

static inline u32 gk_vdec_down_get(const void *down, u32 offset)
{
	return le32_to_cpu(((__le32 *)down)[offset / sizeof(__le32)]);
}

/* Hardware engine interface (gk-vdec-hw.c) */
int gk_vdec_hw_init(struct gk_vdec_dev *vdec, struct platform_device *pdev);
void gk_vdec_hw_deinit(struct gk_vdec_dev *vdec);
int gk_vdec_hw_reset(struct gk_vdec_dev *vdec);
int gk_vdec_hw_submit(struct gk_vdec_dev *vdec, dma_addr_t down_dma,
		      bool inner_ram, struct gk_vdec_hw_result *res);

/* Core DMA & frame buffer helpers (gk-vdec-core.c) */
int gk_vdec_dma_alloc(struct gk_vdec_dev *vdec, struct gk_vdec_dma_buf *buf,
		      size_t size, bool noncoherent);
void gk_vdec_dma_free(struct gk_vdec_dev *vdec, struct gk_vdec_dma_buf *buf);
void gk_vdec_dma_sync_for_device(struct gk_vdec_dev *vdec,
				 struct gk_vdec_dma_buf *buf);
void gk_vdec_dma_sync_for_cpu(struct gk_vdec_dev *vdec,
			      struct gk_vdec_dma_buf *buf);
int gk_vdec_ensure_frame_buf(struct gk_vdec_ctx *ctx,
			     struct gk_vdec_frame_buf *frame,
			     struct vb2_v4l2_buffer *dst,
			     u32 width, u32 height, bool linear, bool ten_bit,
			     bool reclaim_non_apc);
void gk_vdec_release_frame_buf(struct gk_vdec_ctx *ctx,
			       struct gk_vdec_frame_buf *frame);
void gk_vdec_reset_apc(struct gk_vdec_ctx *ctx);
void gk_vdec_present_frame(struct gk_vdec_ctx *ctx,
			   struct gk_vdec_frame_buf *frame,
			   struct vb2_v4l2_buffer *dst);
void *gk_vdec_find_ctrl_data(struct gk_vdec_ctx *ctx, u32 id);
struct gk_vdec_frame_buf *gk_vdec_find_ref_by_ts(struct gk_vdec_ctx *ctx,
						 u64 ts);
size_t gk_vdec_ebsp_to_rbsp(u8 *dst, const u8 *src, size_t size);
int gk_vdec_ensure_bitstream(struct gk_vdec_ctx *ctx, size_t required,
			     size_t preserve);
bool gk_vdec_src_is_stateful(u32 fourcc);
void gk_vdec_fill_cap_fmt(struct v4l2_pix_format *pix,
			  const struct v4l2_pix_format *src);
void gk_vdec_complete_empty_last(struct gk_vdec_ctx *ctx);
extern const struct v4l2_event gk_vdec_eos_event;

/* H.264 stateless decoder (gk-vdec-h264.c) */
void gk_vdec_h264_reset_state(struct gk_vdec_ctx *ctx);
void gk_vdec_h264_reset_apc(struct gk_vdec_ctx *ctx);
int gk_vdec_h264_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		     struct vb2_v4l2_buffer *dst, bool *run_hw);
int gk_vdec_h264_check_report(struct gk_vdec_ctx *ctx,
			      const struct gk_vdec_hw_result *res);

/* H.265 / HEVC stateless decoder (gk-vdec-hevc.c) */
int gk_vdec_hevc_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		     struct vb2_v4l2_buffer *dst, bool *run_hw);
int gk_vdec_hevc_check_report(struct gk_vdec_ctx *ctx,
			      const struct gk_vdec_hw_result *res);

/* VP9 stateless decoder (gk-vdec-vp9.c) */
void gk_vdec_vp9_reset_state(struct gk_vdec_ctx *ctx);
void gk_vdec_vp9_free_bufs(struct gk_vdec_ctx *ctx);
int gk_vdec_vp9_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		    struct vb2_v4l2_buffer *dst, bool *run_hw);
void gk_vdec_vp9_commit_state(struct gk_vdec_ctx *ctx);
int gk_vdec_vp9_check_report(struct gk_vdec_ctx *ctx,
			     const struct gk_vdec_hw_result *res);

/* MPEG-2 / MPEG-1 stateless decoder (gk-vdec-mpeg2.c) */
void gk_vdec_mpeg2_reset_state(struct gk_vdec_ctx *ctx);
int gk_vdec_mpeg2_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		      struct vb2_v4l2_buffer *dst, bool *run_hw);
int gk_vdec_mpeg2_check_report(struct gk_vdec_ctx *ctx,
			       const struct gk_vdec_hw_result *res);

/* MPEG-1 stateful M2M decoder (gk-vdec-mpeg1.c) */
int gk_vdec_mpeg1_alloc(struct gk_vdec_ctx *ctx);
void gk_vdec_mpeg1_free(struct gk_vdec_ctx *ctx);
void gk_vdec_mpeg1_set_capture_configured(struct gk_vdec_ctx *ctx);
void gk_vdec_mpeg1_start_streaming(struct gk_vdec_ctx *ctx, bool output);
void gk_vdec_mpeg1_stop_streaming(struct gk_vdec_ctx *ctx, bool output);
int gk_vdec_mpeg1_job_ready(struct gk_vdec_ctx *ctx);
void gk_vdec_mpeg1_device_run(struct gk_vdec_ctx *ctx);
int gk_vdec_mpeg1_decoder_cmd(struct gk_vdec_ctx *ctx,
			       struct v4l2_decoder_cmd *dc);

/* MPEG-4 Part 2 stateful M2M decoder (gk-vdec-mpeg4.c) */
int gk_vdec_mpeg4_alloc(struct gk_vdec_ctx *ctx);
void gk_vdec_mpeg4_free(struct gk_vdec_ctx *ctx);
void gk_vdec_mpeg4_set_capture_configured(struct gk_vdec_ctx *ctx);
void gk_vdec_mpeg4_start_streaming(struct gk_vdec_ctx *ctx, bool output);
void gk_vdec_mpeg4_stop_streaming(struct gk_vdec_ctx *ctx, bool output);
int gk_vdec_mpeg4_job_ready(struct gk_vdec_ctx *ctx);
void gk_vdec_mpeg4_device_run(struct gk_vdec_ctx *ctx);
int gk_vdec_mpeg4_decoder_cmd(struct gk_vdec_ctx *ctx,
			       struct v4l2_decoder_cmd *dc);

/* VC-1 / WMV3 stateful M2M decoder (gk-vdec-vc1.c) */
int gk_vdec_hw_run_bpd(struct gk_vdec_dev *vdec, const u32 cfg[12],
		       u32 *state, u32 *out0, u32 *out1);
int gk_vdec_vc1_alloc(struct gk_vdec_ctx *ctx);
void gk_vdec_vc1_free(struct gk_vdec_ctx *ctx);
void gk_vdec_vc1_set_capture_configured(struct gk_vdec_ctx *ctx);
void gk_vdec_vc1_start_streaming(struct gk_vdec_ctx *ctx, bool output);
void gk_vdec_vc1_stop_streaming(struct gk_vdec_ctx *ctx, bool output);
int gk_vdec_vc1_job_ready(struct gk_vdec_ctx *ctx);
void gk_vdec_vc1_device_run(struct gk_vdec_ctx *ctx);
int gk_vdec_vc1_decoder_cmd(struct gk_vdec_ctx *ctx,
			    struct v4l2_decoder_cmd *dc);

/* VP6 / VP6F stateful M2M decoder (gk-vdec-vp6.c) */
int gk_vdec_vp6_alloc(struct gk_vdec_ctx *ctx);
void gk_vdec_vp6_free(struct gk_vdec_ctx *ctx);
void gk_vdec_vp6_set_capture_configured(struct gk_vdec_ctx *ctx);
void gk_vdec_vp6_start_streaming(struct gk_vdec_ctx *ctx, bool output);
void gk_vdec_vp6_stop_streaming(struct gk_vdec_ctx *ctx, bool output);
int gk_vdec_vp6_job_ready(struct gk_vdec_ctx *ctx);
void gk_vdec_vp6_device_run(struct gk_vdec_ctx *ctx);
int gk_vdec_vp6_decoder_cmd(struct gk_vdec_ctx *ctx,
			    struct v4l2_decoder_cmd *dc);

/* VP8 stateless decoder (gk-vdec-vp8.c) */
void gk_vdec_vp8_reset_state(struct gk_vdec_ctx *ctx);
void gk_vdec_vp8_free_bufs(struct gk_vdec_ctx *ctx);
void gk_vdec_vp8_commit_state(struct gk_vdec_ctx *ctx);
int gk_vdec_vp8_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		    struct vb2_v4l2_buffer *dst, bool *run_hw);
int gk_vdec_vp8_check_report(struct gk_vdec_ctx *ctx,
			     const struct gk_vdec_hw_result *res);

/* AVS / AVS+ stateless decoder (gk-vdec-avs.c) */
void gk_vdec_avs_commit_state(struct gk_vdec_ctx *ctx,
			      struct gk_vdec_frame_buf *frame);
int gk_vdec_avs_run(struct gk_vdec_ctx *ctx, struct vb2_v4l2_buffer *src,
		    struct vb2_v4l2_buffer *dst, bool *run_hw);
int gk_vdec_avs_check_report(struct gk_vdec_ctx *ctx,
			     const struct gk_vdec_hw_result *res);

/* AVS2 stateful M2M decoder (gk-vdec-avs2.c) */
int gk_vdec_avs2_alloc(struct gk_vdec_ctx *ctx);
void gk_vdec_avs2_free(struct gk_vdec_ctx *ctx);
void gk_vdec_avs2_set_capture_configured(struct gk_vdec_ctx *ctx);
void gk_vdec_avs2_start_streaming(struct gk_vdec_ctx *ctx, bool output);
void gk_vdec_avs2_stop_streaming(struct gk_vdec_ctx *ctx, bool output);
int gk_vdec_avs2_job_ready(struct gk_vdec_ctx *ctx);
void gk_vdec_avs2_device_run(struct gk_vdec_ctx *ctx);
int gk_vdec_avs2_decoder_cmd(struct gk_vdec_ctx *ctx,
			     struct v4l2_decoder_cmd *dc);
bool gk_vdec_avs2_get_display_size(struct gk_vdec_ctx *ctx, u32 *w, u32 *h);

#endif /* GK_VDEC_H */
