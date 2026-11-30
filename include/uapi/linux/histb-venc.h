/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_HISTB_VENC_H
#define _UAPI_LINUX_HISTB_VENC_H

#include <linux/types.h>
#include <linux/v4l2-controls.h>

#define V4L2_CID_HISTB_VENC_ROI_REGIONS (V4L2_CID_USER_HISTB_VENC_BASE + 0)
#define HISTB_VENC_ROI_COUNT 8
#define HISTB_VENC_ROI_WORDS 5

/* Fixed U32-array control containing HISTB_VENC_ROI_COUNT records.
 * Positions and extents are counted in 16x16 macroblocks of the encoded
 * picture, relative to its crop origin. Regions must not overlap.
 * qp_delta is a signed delta in [-30, 30]; unused records are all zero.
 * Set the control before starting either queue.
 */
struct histb_venc_roi_region {
	__u32 x;
	__u32 y;
	__u32 width;
	__u32 height;
	__s32 qp_delta;
};

#endif
