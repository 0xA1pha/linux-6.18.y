// SPDX-License-Identifier: GPL-2.0-only
/*
 * Hi3798CV200 VDP HDR and 10-bit pixel format helpers.
 *
 * Linear 10-bit SP420 (NV15) packs four 10-bit samples LSB-first into five
 * bytes with 16-byte aligned row strides. Separate low-2-bit planes are used
 * only for tiled fetch, not linear NV15.
 *
 * BT.2020 limited-range YCbCr to full-range RGB conversion uses Q13 fixed-
 * point coefficients and 14-bit internal DC offsets. Matching HDR10/HLG
 * pass-through bypasses transfer/tone-mapping stages while applying the
 * nonlinear YCbCr-to-RGB matrix for RGB HDMI output.
 * Neither HDR transfer needs a LUT in this route. SDR graphics GDM, HDR
 * tone mapping and HDR10/HLG cross-conversion are deliberately not enabled.
 */

#include <linux/bitops.h>
#include <linux/io.h>
#include <linux/unaligned.h>

#include "histb-vdp-hdr.h"

#define CV200_V0_CSC_IDC		0x0880
#define CV200_VDM_CTRL		0x3400
#define CV200_VDM_YUV2RGB_CTRL	0x3500
#define CV200_VDM_YUV2RGB_COEF	0x3504
#define CV200_VDM_YUV2RGB_SCALE	0x354c
#define CV200_VDM_YUV2RGB_IN_DC	0x3550
#define CV200_VDM_YUV2RGB_OUT_DC	0x355c

void histb_vdp_cv200_p010_to_nv15(u8 *dst, u32 dst_pitch,
			       const u8 *src, u32 src_pitch,
			       u32 width, u32 rows)
{
	u32 y;

	for (y = 0; y < rows; y++) {
		const u8 *in = src;
		u8 *out = dst;
		u32 x = 0;

		for (; x + 4 <= width; x += 4) {
			u32 a = get_unaligned_le16(in) >> 6;
			u32 b = get_unaligned_le16(in + 2) >> 6;
			u32 c = get_unaligned_le16(in + 4) >> 6;
			u32 d = get_unaligned_le16(in + 6) >> 6;

			put_unaligned_le32(a | b << 10 | c << 20 | d << 30,
					   out);
			out[4] = d >> 2;
			in += 8;
			out += 5;
		}
		/* SP420 has even width: the only partial group has two samples. */
		if (x < width) {
			u32 a = get_unaligned_le16(in) >> 6;
			u32 b = get_unaligned_le16(in + 2) >> 6;

			put_unaligned_le32(a | b << 10, out);
			out[4] = 0;
		}
		src += src_pitch;
		dst += dst_pitch;
	}
}

void histb_vdp_cv200_hdr_bt2020_csc(void __iomem *base)
{
	static const s16 q10[9] = {
		1192, 0, 1719,
		1192, -192, -666,
		1192, 2193, 0,
	};
	static const s16 dc[3] = { -1024, -8192, -8192 };
	unsigned int i;

	for (i = 0; i < 9; i++)
		writel((q10[i] * 8) & 0xffff,
		       base + CV200_VDM_YUV2RGB_COEF + i * 4);
	writel(13, base + CV200_VDM_YUV2RGB_SCALE);
	for (i = 0; i < 3; i++) {
		writel(dc[i] & 0x3fff, base + CV200_VDM_YUV2RGB_IN_DC + i * 4);
		writel(0, base + CV200_VDM_YUV2RGB_OUT_DC + i * 4);
	}
	writel(0, base + CV200_V0_CSC_IDC);
	writel(BIT(0) | BIT(1), base + CV200_VDM_YUV2RGB_CTRL);
	/* VDM + YCbCr input + internal 14-bit; transfer/normalization OFF. */
	writel(BIT(0) | BIT(4) | BIT(6), base + CV200_VDM_CTRL);
}
