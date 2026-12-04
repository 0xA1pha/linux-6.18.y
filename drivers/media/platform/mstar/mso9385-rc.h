/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Frame-level CBR / VBR / Fixed-QP Rate Control helper for
 * MStar MSO9385 MFE (H.264) and MHE (H.265/HEVC) V4L2 M2M encoders.
 */
#ifndef _MSO9385_RC_H
#define _MSO9385_RC_H

#include <linux/bitops.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/types.h>
#include <uapi/linux/v4l2-controls.h>

struct mso9385_rc {
	bool enable;
	bool initialized;
	u32 mode;		/* V4L2_MPEG_VIDEO_BITRATE_MODE_{VBR,CBR,CQ} */
	u32 bitrate;		/* target average bitrate (bps) */
	u32 bitrate_peak;	/* VBR peak bitrate (bps) */
	u32 min_qp;
	u32 max_qp;
	u32 tpf_num;		/* timeperframe numerator (default 1) */
	u32 tpf_den;		/* timeperframe denominator (default 30) */

	s32 qp_q8;		/* running smoothed QP in Q8 fixed-point */
	s64 vbv_buf_bits;	/* virtual buffer fullness (signed, 0 = on target) */
};

static inline s32 mso9385_rc_log2_q8(u64 val)
{
	int msb;
	u32 frac;

	if (val <= 1)
		return 0;

	msb = fls64(val) - 1;
	if (msb >= 8)
		frac = (u32)((val >> (msb - 8)) & 0xff);
	else
		frac = (u32)((val << (8 - msb)) & 0xff);

	return (msb << 8) + (s32)frac;
}

static inline u64 mso9385_rc_avg_frame_bits(const struct mso9385_rc *rc)
{
	u32 num = rc->tpf_num ? rc->tpf_num : 1;
	u32 den = rc->tpf_den ? rc->tpf_den : 30;

	return max_t(u64, div64_u64((u64)rc->bitrate * num, den), 1024);
}

static inline void mso9385_rc_reset(struct mso9385_rc *rc)
{
	rc->initialized = false;
	rc->vbv_buf_bits = 0;
}

static inline void mso9385_rc_init_state(struct mso9385_rc *rc,
					 u32 width, u32 height,
					 u32 base_qp_offset)
{
	u32 lo = clamp_t(u32, min(rc->min_qp, rc->max_qp), 1, 51);
	u32 hi = clamp_t(u32, max(rc->min_qp, rc->max_qp), 1, 51);
	u64 pixels = max_t(u64, (u64)width * height, 4096);
	u64 avg_bits = mso9385_rc_avg_frame_bits(rc);
	u64 bpp_q16 = max_t(u64, div64_u64(avg_bits << 16, pixels), 1);
	s32 init_q8 = ((s32)base_qp_offset << 8) - mso9385_rc_log2_q8(bpp_q16) * 6;

	rc->qp_q8 = clamp_t(s32, init_q8, (s32)(lo << 8), (s32)(hi << 8));
	rc->vbv_buf_bits = 0;
	rc->initialized = true;
}

static inline u32 mso9385_rc_pick_qp(struct mso9385_rc *rc,
				     u32 width, u32 height, u32 gop_size,
				     bool is_idr, u32 i_qp, u32 p_qp,
				     u32 base_qp_offset)
{
	u32 lo, hi;
	u64 avg_bits;
	s64 vbv_cap;
	s32 qp_q8, gain_q8, vbv_corr;
	bool is_cbr;

	if (!rc->enable || rc->mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CQ)
		return clamp_t(u32, is_idr ? i_qp : p_qp, 1, 51);

	lo = clamp_t(u32, min(rc->min_qp, rc->max_qp), 1, 51);
	hi = clamp_t(u32, max(rc->min_qp, rc->max_qp), 1, 51);

	if (!rc->initialized)
		mso9385_rc_init_state(rc, width, height, base_qp_offset);

	is_cbr = (rc->mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CBR);
	avg_bits = mso9385_rc_avg_frame_bits(rc);
	vbv_cap = is_cbr ?
		  max_t(s64, (s64)rc->bitrate / 2, (s64)avg_bits * 6) :
		  max_t(s64, (s64)rc->bitrate * 2, (s64)avg_bits * 16);

	qp_q8 = rc->qp_q8;
	if (is_idr && gop_size > 1)
		qp_q8 += is_cbr ? (2 << 8) : (1 << 8);

	if (rc->vbv_buf_bits >= 0)
		gain_q8 = is_cbr ? (18 << 8) : (9 << 8);
	else
		gain_q8 = is_cbr ? (10 << 8) : (5 << 8);

	vbv_corr = (s32)div64_s64(rc->vbv_buf_bits * gain_q8, vbv_cap);
	vbv_corr = clamp_t(s32, vbv_corr, -(10 << 8), +(20 << 8));

	return (u32)clamp_t(s32, (qp_q8 + vbv_corr + 128) >> 8,
			    (s32)lo, (s32)hi);
}

static inline void mso9385_rc_update(struct mso9385_rc *rc, u32 gop_size,
				     bool is_idr, u32 encoded_bytes)
{
	u32 lo, hi, gop;
	u64 avg_bits, target_bits, actual_bits;
	s64 vbv_cap;
	s32 err_q8, step_q8, int_q8;
	bool is_cbr;

	if (!rc->enable || rc->mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CQ ||
	    !rc->initialized)
		return;

	lo = clamp_t(u32, min(rc->min_qp, rc->max_qp), 1, 51);
	hi = clamp_t(u32, max(rc->min_qp, rc->max_qp), 1, 51);

	is_cbr = (rc->mode == V4L2_MPEG_VIDEO_BITRATE_MODE_CBR);
	avg_bits = mso9385_rc_avg_frame_bits(rc);
	gop = max_t(u32, gop_size, 1);

	if (gop == 1)
		target_bits = avg_bits;
	else if (is_idr)
		target_bits = div64_u64(avg_bits * gop * 4, gop + 3);
	else
		target_bits = div64_u64(avg_bits * gop, gop + 3);

	actual_bits = max_t(u64, (u64)encoded_bytes * 8, 64);
	vbv_cap = is_cbr ?
		  max_t(s64, (s64)rc->bitrate / 2, (s64)avg_bits * 6) :
		  max_t(s64, (s64)rc->bitrate * 2, (s64)avg_bits * 16);

	rc->vbv_buf_bits += (s64)actual_bits - (s64)avg_bits;
	rc->vbv_buf_bits = clamp_t(s64, rc->vbv_buf_bits,
				   -(vbv_cap / 2), vbv_cap * 2);

	err_q8 = (mso9385_rc_log2_q8(actual_bits) -
		  mso9385_rc_log2_q8(target_bits)) * 6;

	if (is_cbr) {
		step_q8 = clamp_t(s32, err_q8 / 2, -(4 << 8), +(6 << 8));
	} else {
		u32 num = rc->tpf_num ? rc->tpf_num : 1;
		u32 den = rc->tpf_den ? rc->tpf_den : 30;
		u32 peak = max(rc->bitrate_peak, rc->bitrate);
		u64 peak_bits = max_t(u64, div64_u64((u64)peak * num, den),
				      avg_bits);

		step_q8 = clamp_t(s32, err_q8 / 4, -(2 << 8), +(3 << 8));
		if (!is_idr && actual_bits > peak_bits)
			step_q8 += (1 << 8);
	}

	int_q8 = (s32)div64_s64(rc->vbv_buf_bits * (is_cbr ? 512 : 192),
				vbv_cap);
	int_q8 = clamp_t(s32, int_q8, -(3 << 8), +(4 << 8));

	rc->qp_q8 = clamp_t(s32, rc->qp_q8 + step_q8 + int_q8,
			    (s32)(lo << 8), (s32)(hi << 8));
}

#endif /* _MSO9385_RC_H */
