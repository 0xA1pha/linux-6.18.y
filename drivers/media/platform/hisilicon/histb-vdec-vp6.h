// SPDX-License-Identifier: GPL-2.0-only
#ifndef HISTB_VDEC_VP6_H
#define HISTB_VDEC_VP6_H

#include <linux/types.h>

#define CV200_VP6_WORKER_SIZE 4096

/* Private model storage; initialize only by a successful prepare. */
struct cv200_vp6_model {
	u8 mode_stats[60], same[3][10], mode_tree[30][9];
	u8 mv_short[2], mv_sign[2], mv_nodes[14], mv_long[16];
	u8 dc[22], zrl[28], ac[396], scan_band[64];
	u8 version, profile, coded_rows, coded_cols, display_rows, display_cols;
	u8 filter_mode, variance, vector, filter_selection, deblock;
	bool have_huff_aux;
	u8 huff_aux[960];
};

struct cv200_vp6_picture {
	bool key, golden_refresh, separated, huffman;
	u8 quant, loop_limit, scale, dc_quant; /* scale valid for key only */
	u16 ac_quant;
	u16 range, count;
	u32 value, first_bits, second_bits;
	size_t cursor, first_end; /* byte offsets relative to the elementary payload */
};

struct cv200_vp6_pending {
	struct cv200_vp6_model model;
	struct cv200_vp6_picture picture;
};

/*
 * previous is NULL for cold start or discontinuity. Otherwise it is the
 * immutable model of the last successfully decoded picture in this stream.
 * Packet, previous, pending and worker must not overlap. Pending is scratch
 * on any error; worker is written only on success. Commit by retaining/swapping
 * pending on verified decode success, not merely on parser success.
 */
int cv200_vp6_prepare(const u8 *packet, size_t size,
		      const struct cv200_vp6_model *previous,
		      struct cv200_vp6_pending *pending, u8 *worker);

#endif
