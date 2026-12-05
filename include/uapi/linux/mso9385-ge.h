/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_MSO9385_GE_H
#define _UAPI_LINUX_MSO9385_GE_H

#include <linux/v4l2-controls.h>

#define V4L2_CID_MSO9385_GE_OPERATION (V4L2_CID_USER_MSO9385_GE_BASE + 0)

/*
 * The operation, V4L2_CID_BG_COLOR and V4L2_CID_ROTATE are sampled when an
 * OUTPUT buffer is queued. The queues can use different RGB formats and sizes.
 *
 * COPY_OR_SCALE processes the OUTPUT crop and fills the full CAPTURE frame.
 * For 90/270 degree rotation, scaling uses the swapped CAPTURE dimensions.
 * OUTPUT QBUF returns ERANGE if an axis would need more than 32:1 downscaling.
 *
 * SOLID_FILL still consumes one full-size OUTPUT buffer per CAPTURE buffer,
 * but ignores its pixels. V4L2_CID_BG_COLOR is 0x00BBGGRR (red is 0x0000ff).
 *
 * ALPHA_BLEND composites straight-alpha OUTPUT pixels over the opaque
 * V4L2_CID_BG_COLOR. It uses the same crop, scale and rotation as COPY_OR_SCALE.
 */
enum v4l2_mso9385_ge_operation {
	V4L2_MSO9385_GE_COPY_OR_SCALE = 0,
	V4L2_MSO9385_GE_SOLID_FILL = 1,
	V4L2_MSO9385_GE_ALPHA_BLEND = 2,
};

#endif
