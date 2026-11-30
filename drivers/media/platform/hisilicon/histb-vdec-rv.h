/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __HISTB_VDEC_RV_H__
#define __HISTB_VDEC_RV_H__

#include <linux/types.h>

#define CV200_RV_MAX_PACKET	0x2fffffU
#define CV200_RV_MAX_SLICES	132U
#define CV200_RV_MAX_REPORTS	200U
#define CV200_RV_SLOT_BYTES	256U
#define CV200_RV30_PREFIX	65U
#define CV200_RV_TR_MASK		8191U
#define CV200_RV_MIN_SIZE	48U
#define CV200_RV_MAX_WIDTH	1920U
#define CV200_RV_MAX_HEIGHT	1088U

/* V4R3 hardware standard and normalized picture type. */
enum cv200_rv_codec { CV200_RV30 = 8, CV200_RV40 = 9 };
enum cv200_rv_type { CV200_RV_I, CV200_RV_P, CV200_RV_B };

struct cv200_rv_size {
	u16 width, height;
};

struct cv200_rv_slice {
	u32 start, header_bits, residual_bits;
	u16 mba;
	u8 qp, osv;
};

struct cv200_rv_picture {
	struct cv200_rv_size size;
	u32 packet_bytes, mb_count;
	u16 mb_width, mb_height, tr, slices;
	u8 codec, type, forced_i, dblk, pctsz, rtype;
	struct cv200_rv_slice slice[CV200_RV_MAX_SLICES];
};

struct cv200_rv_anchor {
	struct cv200_rv_size size;
	u32 y, pmv;
	u16 tr;
	bool intra;
};

struct cv200_rv_surfaces {
	struct cv200_rv_anchor earlier, latest;
	u32 current_y, current_pmv;
	u32 sed_top, pmv_top, rcn_top, dblk_top;
	u16 cached_ratio0, cached_ratio1;
	u8 prev_qp, prev_mb0_qp;
};

/* prior is the last successfully decoded geometry, or zero. */
int cv200_rv_parse(enum cv200_rv_codec codec, const u8 *packet, u32 bytes,
		   struct cv200_rv_size prior, struct cv200_rv_size max,
		   struct cv200_rv_picture *out);
int cv200_rv_messages(const struct cv200_rv_picture *p,
		      const struct cv200_rv_surfaces *s,
		      u32 packet_dma, u32 avm_dma, u8 *avm, u32 avm_bytes,
		      u32 *stream_base);
bool cv200_rv_report_valid(const struct cv200_rv_picture *p, u32 state,
			   const __le32 *report);

#endif
