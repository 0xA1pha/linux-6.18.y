/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_MSO9385_DIP_H
#define _UAPI_LINUX_MSO9385_DIP_H

#include <linux/v4l2-controls.h>

/*
 * Enable Mode 8 temporal noise reduction (DNR) on progressive 1920-wide
 * YUYV or NV12_16L32 input with YUYV capture of the same size.
 * 0 = off (default), 1 = C2P_DIP level 2 DNR.
 */
#define V4L2_CID_MSO9385_DIP_DNR (V4L2_CID_USER_MSO9385_DIP_BASE + 0)

#endif
