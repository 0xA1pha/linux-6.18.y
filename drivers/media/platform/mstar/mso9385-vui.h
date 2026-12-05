/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MSO9385_VUI_H
#define _MSO9385_VUI_H

#include <linux/videodev2.h>

struct mso9385_vui_color {
	u8 primaries;
	u8 transfer;
	u8 matrix;
	bool full_range;
};

static inline void
mso9385_vui_normalize(struct v4l2_pix_format_mplane *pix)
{
	if (!pix->colorspace)
		pix->colorspace = V4L2_COLORSPACE_REC709;
	if (!pix->xfer_func)
		pix->xfer_func = V4L2_MAP_XFER_FUNC_DEFAULT(pix->colorspace);
	if (!pix->ycbcr_enc)
		pix->ycbcr_enc = V4L2_MAP_YCBCR_ENC_DEFAULT(pix->colorspace);
	if (!pix->quantization)
		pix->quantization = V4L2_MAP_QUANTIZATION_DEFAULT(false,
				pix->colorspace, pix->ycbcr_enc);
}

/* H.264 and HEVC use the same H.273 values for video signal type. */
static inline struct mso9385_vui_color
mso9385_vui_color(const struct v4l2_pix_format_mplane *pix)
{
	u32 colorspace = pix->colorspace;
	u8 xfer = pix->xfer_func;
	u8 ycbcr = pix->ycbcr_enc;
	u8 quant = pix->quantization;
	struct mso9385_vui_color color = { 2, 2, 2 };

	if (!xfer)
		xfer = V4L2_MAP_XFER_FUNC_DEFAULT(colorspace);
	if (!ycbcr)
		ycbcr = V4L2_MAP_YCBCR_ENC_DEFAULT(colorspace);
	if (!quant)
		quant = V4L2_MAP_QUANTIZATION_DEFAULT(false, colorspace, ycbcr);
	color.full_range = quant == V4L2_QUANTIZATION_FULL_RANGE;

	switch (colorspace) {
	case V4L2_COLORSPACE_REC709:
	case V4L2_COLORSPACE_SRGB:
	case V4L2_COLORSPACE_JPEG:
		color.primaries = 1;
		break;
	case V4L2_COLORSPACE_470_SYSTEM_M:
		color.primaries = 4;
		break;
	case V4L2_COLORSPACE_470_SYSTEM_BG:
		color.primaries = 5;
		break;
	case V4L2_COLORSPACE_SMPTE170M:
		color.primaries = 6;
		break;
	case V4L2_COLORSPACE_SMPTE240M:
		color.primaries = 7;
		break;
	case V4L2_COLORSPACE_BT2020:
		color.primaries = 9;
		break;
	case V4L2_COLORSPACE_DCI_P3:
		color.primaries = 11;
		break;
	}

	switch (xfer) {
	case V4L2_XFER_FUNC_709:
		color.transfer = colorspace == V4L2_COLORSPACE_SMPTE170M ? 6 : 1;
		break;
	case V4L2_XFER_FUNC_SMPTE240M:
		color.transfer = 7;
		break;
	case V4L2_XFER_FUNC_NONE:
		color.transfer = 8;
		break;
	case V4L2_XFER_FUNC_SRGB:
		color.transfer = 13;
		break;
	case V4L2_XFER_FUNC_SMPTE2084:
		color.transfer = 16;
		break;
	case V4L2_XFER_FUNC_DCI_P3:
		color.transfer = 17;
		break;
	case V4L2_XFER_FUNC_ARIB_STD_B67:
		color.transfer = 18;
		break;
	}

	switch (ycbcr) {
	case V4L2_YCBCR_ENC_709:
	case V4L2_YCBCR_ENC_XV709:
		color.matrix = 1;
		break;
	case V4L2_YCBCR_ENC_601:
	case V4L2_YCBCR_ENC_XV601:
		color.matrix = colorspace == V4L2_COLORSPACE_SMPTE170M ? 6 : 5;
		break;
	case V4L2_YCBCR_ENC_SMPTE240M:
		color.matrix = 7;
		break;
	case V4L2_YCBCR_ENC_BT2020:
		color.matrix = 9;
		break;
	case V4L2_YCBCR_ENC_BT2020_CONST_LUM:
		color.matrix = 10;
		break;
	}

	return color;
}

#endif /* _MSO9385_VUI_H */
