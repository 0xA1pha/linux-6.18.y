// SPDX-License-Identifier: GPL-2.0-only
/*
 * Progressive VP6 / VP6F bitstream parser and VDH parameter preparation.
 */
#include <linux/errno.h>
#include <linux/minmax.h>
#include <linux/stddef.h>
#include <linux/string.h>

#include "histb-vdec-vp6.h"
#include "histb-vdec-vp6-tables.inc"

#define PARTITION_MAX_BITS 0x1ffffffU
#define EQUAL (-1)

struct reader {
	const u8 *packet;
	size_t cursor, end;
	u32 value, range, count;
	bool exhausted;
};

/* VP6 DecodeBool128 is not DecodeBool with the table probability 128. */
static unsigned int decision(struct reader *r, int prob)
{
	u32 split, boundary;
	unsigned int bit;

	if (r->exhausted)
		return 0;
	split = prob == EQUAL ? (r->range + 1) >> 1 :
			1 + (((r->range - 1) * (unsigned int)prob) >> 8);
	boundary = split << 16;
	bit = r->value >= boundary;
	if (bit) {
		r->value -= boundary;
		r->range -= split;
	} else {
		r->range = split;
	}
	if (prob != EQUAL && r->range >= 128)
		return bit;
	do {
		r->range <<= 1;
		r->value <<= 1;
		if (--r->count == 0) {
			if (r->cursor == r->end) {
				r->exhausted = true;
				return 0;
			}
			r->value |= r->packet[r->cursor++];
			r->count = 8;
		}
	} while (prob != EQUAL && r->range < 128);
	return bit;
}

static unsigned int literal(struct reader *r, unsigned int n)
{
	unsigned int value = 0;

	while (n--)
		value = (value << 1) | decision(r, EQUAL);
	return value;
}

static u8 prob7(struct reader *r)
{
	unsigned int v = literal(r, 7) << 1;

	return v ? v : 1;
}

static int parse_header(struct cv200_vp6_model *m,
			struct cv200_vp6_picture *pic, struct reader *r,
			const u8 *packet, size_t size, bool have_previous)
{
	size_t start = 1, end = size;
	bool parse_filter;

	if (!size)
		return -ENODATA;
	pic->key = !(packet[0] & 0x80);
	pic->separated = !!(packet[0] & 1);
	pic->quant = (packet[0] >> 1) & 63;
	pic->loop_limit = loop_limit[pic->quant];
	pic->dc_quant = dc_quant[pic->quant];
	pic->ac_quant = ac_quant[pic->quant];
	if (pic->key) {
		if (size < 2)
			return -ENODATA;
		if (packet[1] & 1)
			return -EOPNOTSUPP;
		m->version = packet[1] >> 3;
		m->profile = (packet[1] >> 1) & 3;
		if (m->version > 8)
			return -EINVAL;
		start++;
	} else if (!have_previous || !m->version || !m->coded_rows || !m->coded_cols) {
		return -EPIPE;
	}
	if (!m->profile && !pic->separated)
		return -EINVAL;
	if (pic->separated) {
		if (size - start < 2)
			return -ENODATA;
		end = (unsigned int)packet[start] << 8 | packet[start + 1];
		start += 2;
		if (end < start || end >= size)
			return -EINVAL;
	}
	if (end - start < 3)
		return -ENODATA;
	pic->first_end = end;
	*r = (struct reader){
		.packet = packet, .cursor = start + 3, .end = end,
		.value = (u32)packet[start] << 16 |
				 (u32)packet[start + 1] << 8 | packet[start + 2],
		.range = 255, .count = 8,
	};
	if (r->value >= (r->range << 16))
		return -EINVAL;

	pic->scale = 0;
	if (pic->key) {
		m->coded_rows = literal(r, 8);
		m->coded_cols = literal(r, 8);
		m->display_rows = literal(r, 8);
		m->display_cols = literal(r, 8);
		if (r->exhausted)
			return -ENODATA;
		if (m->coded_rows < 3 || m->coded_cols < 3)
			return -EINVAL;
		pic->scale = literal(r, 2);
		parse_filter = m->profile != 0;
		pic->golden_refresh = true;
	} else {
		pic->golden_refresh = decision(r, EQUAL);
		parse_filter = false;
		if (m->profile) {
			m->deblock = decision(r, EQUAL);
			if (m->deblock)
				m->deblock = 2 | decision(r, EQUAL);
			if (m->version > 7)
				parse_filter = decision(r, EQUAL);
		}
	}
	if (!m->profile) {
		m->filter_mode = 0;
		m->filter_selection = 14;
	} else if (parse_filter) {
		if (decision(r, EQUAL)) {
			m->filter_mode = 2;
			m->variance = (u8)(literal(r, 5) << (m->version <= 7 ? 5 : 0));
			m->vector = literal(r, 3);
		} else {
			m->filter_mode = decision(r, EQUAL);
		}
		m->filter_selection = m->version > 7 ? literal(r, 4) : 16;
	} else if (m->version <= 7) {
		m->filter_selection = 16;
	}
	pic->huffman = decision(r, EQUAL);
	if (r->exhausted)
		return -ENODATA;
	if (pic->huffman && !pic->separated)
		return -EOPNOTSUPP;
	if (pic->separated && !pic->huffman && size - end < 3)
		return -ENODATA;
	return 0;
}

static int mode_delta(struct reader *r)
{
	int sign, n;

	if (!decision(r, 205))
		return 0;
	sign = decision(r, EQUAL) ? -1 : 1;
	if (!decision(r, 171))
		n = decision(r, 83) ? 4 : 8;
	else if (decision(r, 199))
		n = 4 * literal(r, 7);
	else if (decision(r, 140))
		n = 12;
	else if (decision(r, 125))
		n = 16;
	else
		n = decision(r, 104) ? 20 : 24;
	return sign * n;
}

static u8 branch(unsigned int numerator, unsigned int denominator)
{
	return 1 + 255 * numerator / (1 + denominator);
}

static void mode_rows(struct cv200_vp6_model *m, unsigned int ctx)
{
	const u8 *stats = m->mode_stats + 20 * ctx;
	unsigned int w[10], total = 0;
	unsigned int i;

	for (i = 0; i < 10; i++) {
		unsigned int same = stats[2 * i], next = stats[2 * i + 1];

		m->same[ctx][i] = 255 - 255 * same / (1 + same + next);
		w[i] = 100 * next;
		total += w[i];
	}
	for (i = 0; i < 10; i++) {
		u8 *row = m->mode_tree[ctx * 10 + i];
		unsigned int weight = w[i];
		unsigned int a, b, c, d, e;

		w[i] = 0;
		a = w[0] + w[2];
		b = w[3] + w[4];
		c = w[1] + w[7];
		d = w[5] + w[6];
		e = w[8] + w[9];
		row[0] = branch(a + b, total - weight);
		row[1] = branch(a, a + b);
		row[2] = branch(c, c + d + e);
		row[3] = branch(w[0], a);
		row[4] = branch(w[3], b);
		row[5] = branch(w[1], c);
		row[6] = branch(d, d + e);
		row[7] = branch(w[5], d);
		row[8] = branch(w[8], e);
		w[i] = weight;
	}
}

static void update(struct reader *r, u8 *dst, unsigned int prob)
{
	if (decision(r, prob))
		*dst = prob7(r);
}

static void update_coeff(struct reader *r, u8 *dst, const u8 *probs,
			 unsigned int size, u8 defaults[11], bool key)
{
	unsigned int i;

	for (i = 0; i < size; i++) {
		if (decision(r, probs[i]))
			defaults[i % 11] = dst[i] = prob7(r);
		else if (key)
			dst[i] = defaults[i % 11];
	}
}

static void update_models(struct cv200_vp6_model *m, struct reader *r, bool key)
{
	u8 defaults[11];
	unsigned int c, i;

	if (key) {
		memcpy(m->mode_stats, mode_default, sizeof(m->mode_stats));
		memcpy(m->mv_short, mv_short, sizeof(m->mv_short));
		memcpy(m->mv_sign, mv_sign, sizeof(m->mv_sign));
		memcpy(m->mv_nodes, mv_nodes, sizeof(m->mv_nodes));
		memcpy(m->mv_long, mv_long, sizeof(m->mv_long));
		memcpy(m->scan_band, scan_default, sizeof(m->scan_band));
		memcpy(m->zrl, zrl_default, sizeof(m->zrl));
		/* Packed mode rows are retained when a later key resets mode counts. */
	} else {
		for (c = 0; c < 3; c++) {
			u8 *stats = m->mode_stats + 20 * c;

			if (decision(r, 174)) {
				unsigned int index = 16 * c + literal(r, 4);

				memcpy(stats, mode_vq + 20 * index, 20);
			}
			if (decision(r, 254))
				for (i = 0; i < 20; i++)
					stats[i] = clamp(stats[i] + mode_delta(r), 0, 255);
			mode_rows(m, c);
		}
		for (c = 0; c < 2; c++) {
			update(r, m->mv_short + c, mv_update[17 * c]);
			update(r, m->mv_sign + c, mv_update[17 * c + 1]);
		}
		for (c = 0; c < 2; c++)
			for (i = 0; i < 7; i++)
				update(r, m->mv_nodes + 7 * c + i, mv_update[17 * c + 2 + i]);
		for (c = 0; c < 2; c++)
			for (i = 0; i < 8; i++)
				update(r, m->mv_long + 8 * c + i, mv_update[17 * c + 9 + i]);
	}
	memset(defaults, 128, sizeof(defaults));
	update_coeff(r, m->dc, dc_update, sizeof(m->dc), defaults, key);
	if (decision(r, EQUAL))
		for (i = 1; i < 64; i++)
			if (decision(r, scan_update[i]))
				m->scan_band[i] = literal(r, 4);
	for (i = 0; i < sizeof(m->zrl); i++)
		update(r, m->zrl + i, zrl_update[i]);
	update_coeff(r, m->ac, ac_update, sizeof(m->ac), defaults, key);
}

/* Binary probability trees, in weight-distribution order. */
static const u8 coeff_edges[22] = {
	13, 14, 11, 0, 1, 15, 16, 18, 2, 17, 3, 4, 19, 20, 5, 6, 21, 22, 7, 8, 9, 10,
};
static const u8 zrl_edges[16] = {
	10, 13, 11, 12, 0, 1, 2, 3, 14, 8, 15, 16, 4, 5, 6, 7,
};

struct vp6_huff_node {
	u16 weight;
	u8 next, descriptor;
};

static void huff_insert(struct vp6_huff_node *nodes, u8 *link, u8 index)
{
	/* Insert before equal weights, as in VP6_InsertSorted. */
	while (*link != 0xff && nodes[*link].weight < nodes[index].weight)
		link = &nodes[*link].next;
	nodes[index].next = *link;
	*link = index;
}

static unsigned int huff_pair_offset(unsigned int pair)
{
	return 2 * pair + (pair >= 6 ? 4 : 0);
}

static void huff_row(const u8 *probs, const u8 *edges, unsigned int leaves,
		     u8 *tree, u8 *lut)
{
	struct vp6_huff_node nodes[23] = { };
	u8 head = 0xff;
	unsigned int i;
	int pair;

	nodes[leaves].weight = 256;
	for (i = 0; i + 1 < leaves; i++) {
		u16 weight = nodes[leaves + i].weight;

		nodes[edges[2 * i]].weight = (weight * probs[i]) >> 8;
		nodes[edges[2 * i + 1]].weight = (weight * (255 - probs[i])) >> 8;
	}
	for (i = 0; i < leaves; i++) {
		nodes[i].weight = max_t(u16, nodes[i].weight, 1);
		nodes[i].descriptor = 2 * i + 1;
		huff_insert(nodes, &head, i);
	}
	for (pair = leaves - 2, i = leaves; pair >= 0; pair--, i++) {
		u8 left = head, right = nodes[left].next;
		unsigned int offset = huff_pair_offset(pair);

		head = nodes[right].next;
		/* Leaf flag in bit 0, symbol/pair in bits 4:1. */
		tree[offset] = nodes[left].descriptor;
		tree[offset + 1] = nodes[right].descriptor;
		nodes[i].weight = nodes[left].weight + nodes[right].weight;
		nodes[i].descriptor = 2 * pair;
		huff_insert(nodes, &head, i);
	}
	for (i = 0; i < 64; i++) {
		unsigned int depth, node = 0;
		u8 desc;

		for (depth = 1; depth <= 6; depth++) {
			desc = tree[huff_pair_offset(node) + ((i >> (6 - depth)) & 1)];
			node = desc >> 1;
			if ((desc & 1) || depth == 6)
				break;
		}
		lut[i] = (node << 4) | (depth << 1) | (desc & 1);
	}
}

static void pack_huffman(struct cv200_vp6_model *m, u8 *worker)
{
	unsigned int plane, ctx, g;

	memset(m->huff_aux, 0, sizeof(m->huff_aux));
	for (plane = 0; plane < 2; plane++) {
		huff_row(m->dc + plane * 11, coeff_edges, 12,
			 m->huff_aux + 768 + plane * 32, worker + 2304 + plane * 64);
		huff_row(m->zrl + plane * 14, zrl_edges, 9,
			 m->huff_aux + 832 + plane * 64, worker + 2432 + plane * 64);
		for (ctx = 0; ctx < 3; ctx++) {
			for (g = 0; g < 4; g++) {
				unsigned int row = (plane * 3 + ctx) * 4 + g;

				huff_row(m->ac + (ctx * 2 + plane) * 66 + g * 11,
					 coeff_edges, 12, m->huff_aux + row * 32,
					 worker + 768 + row * 64);
			}
		}
	}
	m->have_huff_aux = true;
}

static void pack_arithmetic(const struct cv200_vp6_model *m, u8 *worker)
{
	unsigned int plane, ctx, g, i;

	for (plane = 0; plane < 2; plane++) {
		const u8 *dc = m->dc + 11 * plane;

		for (ctx = 0; ctx < 3; ctx++) {
			u8 *dst = worker + 768 + (plane * 3 + ctx) * 16;

			for (i = 0; i < 5; i++) {
				const s16 *eq = dc_eq + 10 * ctx + 2 * i;

				dst[i] = clamp((eq[0] * dc[i] + 128) / 256 + eq[1], 1, 255);
			}
			memcpy(dst + 5, dc + 5, 6);
		}
		memcpy(worker + 864 + plane * 16, m->zrl + plane * 14, 14);
		for (g = 0; g < 6; g++)
			for (ctx = 0; ctx < 3; ctx++)
				memcpy(worker + 896 + ((plane * 6 + g) * 3 + ctx) * 16,
				       m->ac + (ctx * 2 + plane) * 66 + g * 11, 11);
	}
}

static void pack_worker(struct cv200_vp6_model *m,
			const struct cv200_vp6_model *previous, bool huffman, u8 *worker)
{
	unsigned int pos = 1, peak = 0;
	unsigned int band, c, i, row;

	memset(worker, 0, CV200_VP6_WORKER_SIZE);
	for (c = 0; c < 3; c++)
		memcpy(worker + c * 16, m->same[c], 10);
	for (row = 0; row < 30; row++)
		memcpy(worker + 64 + row * 16, m->mode_tree[row], 9);
	for (c = 0; c < 2; c++) {
		u8 *mv = worker + 704 + c * 32;

		mv[0] = mv[16] = m->mv_sign[c];
		mv[1] = m->mv_short[c];
		memcpy(mv + 2, m->mv_nodes + 7 * c, 7);
		memcpy(mv + 17, m->mv_long + 8 * c, 8);
	}
	if (huffman) {
		pack_huffman(m, worker);
	} else {
		pack_arithmetic(m, worker);
		if (m->have_huff_aux)
			memcpy(m->huff_aux, previous->huff_aux, sizeof(m->huff_aux));
	}
	/* Init and the bounded 4-bit updates guarantee all entries are in range. */
	for (band = 0; band < 16; band++)
		for (i = 1; i < 64; i++)
			if (m->scan_band[i] == band)
				worker[2560 + pos++] = i;
	for (i = 0; i < 64; i++) {
		unsigned int v = worker[2560 + i];

		if (peak < v)
			peak = v;
		worker[2624 + i] = peak + (m->version > 6);
	}
	if (m->have_huff_aux) {
		/* The two V4R3 continuation banks intentionally overlap. */
		memcpy(worker + 2688, m->huff_aux, 128);
		memcpy(worker + 2816, m->huff_aux, sizeof(m->huff_aux));
	}
}

int cv200_vp6_prepare(const u8 *packet, size_t size,
		      const struct cv200_vp6_model *previous,
		      struct cv200_vp6_pending *pending, u8 *worker)
{
	struct cv200_vp6_picture *pic;
	struct reader r;
	int ret;
	size_t first_bytes, second_bytes;
	u32 lookbehind;
	const size_t model_bytes = offsetof(struct cv200_vp6_model, huff_aux);

	if (previous)
		memcpy(&pending->model, previous, model_bytes);
	else
		memset(&pending->model, 0, model_bytes);
	pic = &pending->picture;
	ret = parse_header(&pending->model, pic, &r, packet, size, previous != NULL);
	if (ret)
		return ret;
	update_models(&pending->model, &r, pic->key);
	if (r.exhausted)
		return -ENODATA;
	if (r.range < 128 || r.range > 255 || r.value >= (r.range << 16))
		return -EINVAL;

	lookbehind = r.count + 8;
	first_bytes = pic->first_end - r.cursor;
	second_bytes = size - pic->first_end;
	if (first_bytes > (PARTITION_MAX_BITS - lookbehind) / 8 ||
		second_bytes > PARTITION_MAX_BITS / 8)
		return -EINVAL;
	pic->first_bits = (u32)first_bytes * 8 + lookbehind;
	pic->second_bits = (u32)second_bytes * 8;
	pic->range = r.range;
	pic->count = r.count;
	pic->value = r.value;
	pic->cursor = r.cursor;
	pack_worker(&pending->model, previous, pic->huffman, worker);
	return 0;
}
