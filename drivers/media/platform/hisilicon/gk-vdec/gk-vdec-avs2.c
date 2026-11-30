// SPDX-License-Identifier: GPL-2.0-only
/*
 * Goke GK6323V100C VDH AVS2 (Main 8-bit & Main10 10-bit) stateful M2M decoder.
 *
 * Hardware message layout and register programming for AVS2 decode.
 */

#include <linux/bitops.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <media/v4l2-event.h>
#include <media/videobuf2-dma-contig.h>

#include "gk-vdec.h"

#define GK_AVS2_SLOTS			16U
#define GK_AVS2_REFS			7U
#define GK_AVS2_RCS			32U
#define GK_AVS2_SLICES			256U
#define GK_AVS2_SLICE_MSG_SIZE		256U
#define GK_AVS2_SLICE_WORDS		64U

enum gk_avs2_pic_type {
	GK_AVS2_I  = 0,
	GK_AVS2_P  = 1,
	GK_AVS2_B  = 2,
	GK_AVS2_F  = 3,
	GK_AVS2_S  = 4,
	GK_AVS2_G  = 5,
	GK_AVS2_GB = 6,
};

enum gk_avs2_tool {
	GK_AVS2_SCENE = 0,
	GK_AVS2_MH_SKIP = 1,
	GK_AVS2_DH_PRED = 2,
	GK_AVS2_W_SKIP = 3,
	GK_AVS2_AMP = 4,
	GK_AVS2_NSQT = 5,
	GK_AVS2_NSIP = 6,
	GK_AVS2_SECONDARY = 7,
	GK_AVS2_SAO = 8,
	GK_AVS2_ALF = 9,
	GK_AVS2_PMVR = 10,
};

struct gk_avs2_rcs {
	bool referred;
	u8 count;
	u8 delta[GK_AVS2_REFS];
	u8 remove_count;
	u8 remove[GK_AVS2_REFS];
};

struct gk_avs2_sequence {
	u8 profile;
	u8 level;
	bool progressive;
	bool field_coded;
	u16 display_width;
	u16 display_height;
	u16 width;
	u16 height;
	u8 chroma_format;
	u8 sample_depth;
	u8 bit_depth;
	u8 aspect_ratio;
	u8 frame_rate_code;
	bool low_delay;
	bool temporal_id_enable;
	u8 lcu_log2;
	bool weight_quant;
	bool load_wq;
	u8 wq4[16];
	u8 wq8[64];
	u32 tools;
	u8 rcs_count;
	struct gk_avs2_rcs rcs[GK_AVS2_RCS];
	u8 reorder_delay;
	bool cross_slice_filter;
	u8 max_dpb;
};

struct gk_avs2_picture {
	bool intra;
	enum gk_avs2_pic_type type;
	bool scene_reference;
	u8 doi;
	u8 temporal_id;
	u8 output_delay;
	struct gk_avs2_rcs rcs;
	bool progressive;
	u8 structure;
	bool top_first;
	bool repeat_first;
	bool top_field;
	bool fixed_qp;
	u8 qp;
	bool skip;
	bool random_access;
	bool loop_disable;
	bool loop_parameters;
	s8 alpha;
	s8 beta;
	bool chroma_disable;
	s8 chroma_cb;
	s8 chroma_cr;
	bool weight_quant;
	u8 wq_shift;
	u8 wq4[16];
	u8 wq8[64];
	bool alf_enable[3];
	s16 alf_luma[16][9];
	s16 alf_chroma[2][9];
};

struct gk_avs2_slice {
	u32 offset;
	u32 size;
	u32 first_lcu;
	u16 x;
	u16 y;
};

struct gk_avs2_au {
	struct gk_avs2_sequence sequence;
	struct gk_avs2_picture picture;
	bool sequence_present;
	bool picture_present;
	bool sequence_end;
	bool video_edit;
	bool reset_before;
	u32 size;
	u32 slice_count;
	struct gk_avs2_slice slice[GK_AVS2_SLICES];
};

struct gk_avs2_frame {
	s32 doi;
	s32 poi;
	s32 output_at;
	enum gk_avs2_pic_type type;
	bool top_field;
	u8 structure;
	bool progressive;
	bool top_first;
	bool reference;
	bool scene;
	bool output;
	u64 timestamp;
	u8 ref_top_field[GK_AVS2_REFS];
	u16 distance[GK_AVS2_REFS];
	u16 reciprocal[GK_AVS2_REFS];
};

struct gk_avs2_job {
	const struct gk_avs2_au *au;
	u8 slot;
	u8 ref_count;
	u8 ref[GK_AVS2_REFS];
	u8 ref_flags[GK_AVS2_REFS];
	u8 col_top_field[GK_AVS2_REFS];
	u16 distance[GK_AVS2_REFS];
	u16 col_distance[GK_AVS2_REFS];
	u16 reciprocal[GK_AVS2_REFS];
	u16 col_reciprocal[GK_AVS2_REFS];
	u16 references;
	u16 remove;
	struct gk_avs2_frame frame;
};

struct gk_avs2_output {
	u8 slot;
	u64 timestamp;
	s32 poi;
	enum gk_avs2_pic_type type;
	bool top_field;
	u8 structure;
	bool progressive;
	bool top_first;
};

struct gk_avs2_dpb {
	struct gk_avs2_sequence sequence;
	bool sequence_valid;
	bool reset_required;
	bool pending;
	s32 doi_epoch;
	s32 last_doi;
	s32 current_doi;
	struct gk_avs2_frame frame[GK_AVS2_SLOTS];
};

struct gk_vdec_avs2 {
	struct mutex lock; /* serializes AVS2 DPB and V4L2 stateful transitions */
	struct gk_avs2_dpb dpb;
	struct gk_avs2_au au;
	struct gk_avs2_job job;
	struct gk_avs2_output output;
	struct gk_vdec_frame_buf surface[GK_AVS2_SLOTS];
	bool au_valid;
	bool output_valid;
	bool drain;
	bool eos;
	bool barrier;
	bool source_change;
	bool capture_configured;
	u32 cap_width;
	u32 cap_height;
	u32 cap_pixfmt;
};

struct gk_avs2_bits {
	const u8 *data;
	u32 size;
	u32 byte;
	u8 bit;
	bool epb;
	int error;
};

static const u8 gk_avs2_wq_m8x8_idx_model0[] = {
	0, 0, 0, 4, 4, 4, 5, 5, 0, 0, 3, 3, 3, 3, 5, 5,
	0, 3, 2, 2, 1, 1, 5, 5, 4, 3, 2, 2, 1, 5, 5, 5,
	4, 3, 1, 1, 5, 5, 5, 5, 4, 3, 1, 5, 5, 5, 5, 5,
	5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5,
};

static const u8 gk_avs2_wq_m4x4_idx_model0[] = {
	0, 4, 3, 5, 4, 2, 1, 5, 3, 1, 1, 5, 5, 5, 5, 5,
};

static const u8 gk_avs2_wq_m8x8_idx_model1[] = {
	0, 0, 0, 4, 4, 4, 5, 5, 0, 0, 4, 4, 4, 4, 5, 5,
	0, 3, 2, 2, 2, 1, 5, 5, 3, 3, 2, 2, 1, 5, 5, 5,
	3, 3, 2, 1, 5, 5, 5, 5, 3, 3, 1, 5, 5, 5, 5, 5,
	5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5,
};

static const u8 gk_avs2_wq_m4x4_idx_model1[] = {
	0, 4, 4, 5, 3, 2, 2, 5, 3, 2, 1, 5, 5, 5, 5, 5,
};

static const u8 gk_avs2_wq_m8x8_idx_model2[] = {
	0, 0, 0, 4, 4, 3, 5, 5, 0, 0, 4, 4, 3, 2, 5, 5,
	0, 4, 4, 3, 2, 1, 5, 5, 4, 4, 3, 2, 1, 5, 5, 5,
	4, 3, 2, 1, 5, 5, 5, 5, 3, 2, 1, 5, 5, 5, 5, 5,
	5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5, 5,
};

static const u8 gk_avs2_wq_m4x4_idx_model2[] = {
	0, 4, 3, 5, 4, 3, 2, 5, 3, 2, 1, 5, 5, 5, 5, 5,
};

static const u8 gk_avs2_wqm_4x4_default[] = {
	64, 64, 64, 68, 64, 64, 68, 72, 64, 68, 76, 80, 72, 76, 84, 96,
};

static const u8 gk_avs2_wqm_8x8_default[] = {
	64, 64, 64, 64, 68, 68, 72, 76, 64, 64, 64, 68, 72, 76, 84, 92,
	64, 64, 68, 72, 76, 80, 88, 100, 64, 68, 72, 80, 84, 92, 100, 112,
	68, 72, 80, 84, 92, 104, 112, 128, 76, 80, 84, 92, 104, 116, 132, 152,
	96, 100, 104, 116, 124, 140, 164, 188, 104, 108, 116, 128, 152, 172, 192, 216,
};

static const u8 gk_avs2_wq_param_default[] = {
	64, 49, 53, 58, 58, 64,
};

static const u8 gk_avs2_wq_param_base1[] = {
	67, 71, 71, 80, 80, 106,
};

static const u8 gk_avs2_alf_region_table[] = {
	0, 1, 4, 5, 15, 2, 3, 6, 14, 11, 10, 7, 13, 12, 9, 8,
};

/* ---------- AVS2 Annex-B Bitstream Parser ---------- */

static u32 gk_avs2_get_bits(struct gk_avs2_bits *b, unsigned int n)
{
	u32 value = 0;

	while (n--) {
		unsigned int bits;

		if (b->byte >= b->size) {
			b->error = -EINVAL;
			return 0;
		}
		bits = b->epb && b->byte >= 2 && !b->data[b->byte - 1] &&
		       !b->data[b->byte - 2] && b->data[b->byte] == 2 ? 6 : 8;
		value = (value << 1) | ((b->data[b->byte] >> (7 - b->bit)) & 1);
		if (++b->bit == bits) {
			b->byte++;
			b->bit = 0;
		}
	}
	return value;
}

static u32 gk_avs2_ue(struct gk_avs2_bits *b)
{
	unsigned int zeros = 0;

	while (!b->error && !gk_avs2_get_bits(b, 1)) {
		if (++zeros > 30) {
			b->error = -EINVAL;
			return 0;
		}
	}
	return ((1U << zeros) - 1U) + gk_avs2_get_bits(b, zeros);
}

static s32 gk_avs2_se(struct gk_avs2_bits *b)
{
	u32 value = gk_avs2_ue(b);

	return (value & 1U) ? (s32)((value + 1U) >> 1) : -(s32)(value >> 1);
}

static inline bool gk_avs2_tool(const struct gk_avs2_sequence *s,
				unsigned int tool)
{
	return !!(s->tools & BIT(tool));
}

static int gk_avs2_parse_rcs(struct gk_avs2_bits *b, struct gk_avs2_rcs *r)
{
	unsigned int i;

	r->referred = gk_avs2_get_bits(b, 1);
	r->count = gk_avs2_get_bits(b, 3);
	for (i = 0; i < r->count; i++)
		r->delta[i] = gk_avs2_get_bits(b, 6);
	r->remove_count = gk_avs2_get_bits(b, 3);
	for (i = 0; i < r->remove_count; i++)
		r->remove[i] = gk_avs2_get_bits(b, 6);
	gk_avs2_get_bits(b, 1);
	return b->error;
}

static int gk_avs2_parse_matrix(struct gk_avs2_bits *b, u8 *matrix,
				unsigned int count)
{
	unsigned int i;

	for (i = 0; i < count; i++) {
		u32 value = gk_avs2_ue(b);

		if (!value || value > 255)
			return -EINVAL;
		matrix[i] = value;
	}
	return b->error;
}

static int gk_avs2_parse_sequence(struct gk_avs2_bits *b,
				  struct gk_avs2_sequence *s)
{
	u32 value, pixels, limit;
	unsigned int i;
	int ret;

	memset(s, 0, sizeof(*s));
	s->profile = gk_avs2_get_bits(b, 8);
	if (s->profile != 0x12 && s->profile != 0x20 && s->profile != 0x22)
		return -EOPNOTSUPP;
	s->level = gk_avs2_get_bits(b, 8);
	if (!s->level)
		return -EINVAL;
	s->progressive = gk_avs2_get_bits(b, 1);
	s->field_coded = gk_avs2_get_bits(b, 1);
	if (s->progressive && s->field_coded)
		return -EINVAL;
	s->display_width = gk_avs2_get_bits(b, 14);
	s->display_height = gk_avs2_get_bits(b, 14);
	if (!s->display_width || !s->display_height ||
	    s->display_width > GK_VDEC_MAX_WIDTH ||
	    s->display_height > GK_VDEC_MAX_HEIGHT)
		return -EOPNOTSUPP;
	s->width = ALIGN(s->display_width, 8);
	s->height = ALIGN(s->display_height, 8);
	s->chroma_format = gk_avs2_get_bits(b, 2);
	s->sample_depth = 6 + 2 * gk_avs2_get_bits(b, 3);
	s->bit_depth = s->profile == 0x22 ? 6 + 2 * gk_avs2_get_bits(b, 3) : 8;
	if (s->chroma_format != 1 ||
	    (s->sample_depth != 8 && s->sample_depth != 10) ||
	    (s->bit_depth != 8 && s->bit_depth != 10) ||
	    s->sample_depth > s->bit_depth)
		return -EOPNOTSUPP;
	s->aspect_ratio = gk_avs2_get_bits(b, 4);
	s->frame_rate_code = gk_avs2_get_bits(b, 4);
	gk_avs2_get_bits(b, 18); /* bit_rate_lower */
	gk_avs2_get_bits(b, 1);
	gk_avs2_get_bits(b, 12); /* bit_rate_upper */
	s->low_delay = gk_avs2_get_bits(b, 1);
	gk_avs2_get_bits(b, 1);
	s->temporal_id_enable = gk_avs2_get_bits(b, 1);
	gk_avs2_get_bits(b, 18); /* bbv_buffer_size */
	s->lcu_log2 = gk_avs2_get_bits(b, 3);
	if (s->lcu_log2 < 4 || s->lcu_log2 > 6)
		return -EOPNOTSUPP;
	s->weight_quant = gk_avs2_get_bits(b, 1);
	if (s->weight_quant) {
		s->load_wq = gk_avs2_get_bits(b, 1);
		if (s->load_wq) {
			ret = gk_avs2_parse_matrix(b, s->wq4, 16);
			if (ret)
				return ret;
			ret = gk_avs2_parse_matrix(b, s->wq8, 64);
			if (ret)
				return ret;
		}
	}
	for (i = GK_AVS2_SCENE; i <= GK_AVS2_W_SKIP; i++)
		s->tools |= gk_avs2_get_bits(b, 1) << i;
	for (i = GK_AVS2_AMP; i <= GK_AVS2_PMVR; i++)
		s->tools |= gk_avs2_get_bits(b, 1) << i;
	gk_avs2_get_bits(b, 1);
	value = gk_avs2_get_bits(b, 6);
	if (value > GK_AVS2_RCS)
		return -EINVAL;
	s->rcs_count = value;
	for (i = 0; i < s->rcs_count; i++) {
		ret = gk_avs2_parse_rcs(b, &s->rcs[i]);
		if (ret)
			return ret;
	}
	if (!s->low_delay)
		s->reorder_delay = gk_avs2_get_bits(b, 5);
	s->cross_slice_filter = gk_avs2_get_bits(b, 1);
	pixels = (u32)s->width * s->height;
	if (s->level < 0x23) {
		s->max_dpb = 15;
	} else {
		limit = s->level < 0x4b ? 0xcc0000U :
			s->level < 0x5b ? 0x3600000U : 0xcc00000U;
		s->max_dpb = clamp_t(u32, min_t(u32, limit / pixels, 16) - 1,
				     pixels < 0x1fe001U ? 7 : 6,
				     pixels < 0x1fe001U ? 15 : 10);
	}
	return b->error;
}

static int gk_avs2_parse_wq(struct gk_avs2_bits *b,
			    const struct gk_avs2_sequence *s,
			    struct gk_avs2_picture *p)
{
	const u8 *m4, *m8, *base;
	u8 params[6];
	unsigned int index, model, mode, i;

	p->wq_shift = 2;
	p->weight_quant = s->weight_quant ? gk_avs2_get_bits(b, 1) : 0;
	if (!p->weight_quant) {
		memset(p->wq4, 64, sizeof(p->wq4));
		memset(p->wq8, 64, sizeof(p->wq8));
		return b->error;
	}
	index = gk_avs2_get_bits(b, 2);
	if (!index) {
		memcpy(p->wq4, s->load_wq ? s->wq4 : gk_avs2_wqm_4x4_default, 16);
		memcpy(p->wq8, s->load_wq ? s->wq8 : gk_avs2_wqm_8x8_default, 64);
		return b->error;
	}
	if (index == 2) {
		int ret = gk_avs2_parse_matrix(b, p->wq4, 16);

		return ret ? ret : gk_avs2_parse_matrix(b, p->wq8, 64);
	}
	if (index != 1)
		return -EINVAL;
	gk_avs2_get_bits(b, 1);
	mode = gk_avs2_get_bits(b, 2);
	model = gk_avs2_get_bits(b, 2);
	if (mode > 2 || model > 2)
		return -EINVAL;
	base = mode == 1 ? gk_avs2_wq_param_base1 : gk_avs2_wq_param_default;
	for (i = 0; i < 6; i++) {
		int value = base[i] + (mode ? gk_avs2_se(b) : 0);

		if (value < 1 || value > 255)
			return -EINVAL;
		params[i] = value;
	}
	m4 = model == 0 ? gk_avs2_wq_m4x4_idx_model0 :
	     model == 1 ? gk_avs2_wq_m4x4_idx_model1 :
	     gk_avs2_wq_m4x4_idx_model2;
	m8 = model == 0 ? gk_avs2_wq_m8x8_idx_model0 :
	     model == 1 ? gk_avs2_wq_m8x8_idx_model1 :
	     gk_avs2_wq_m8x8_idx_model2;
	for (i = 0; i < 16; i++)
		p->wq4[i] = params[m4[i]];
	for (i = 0; i < 64; i++)
		p->wq8[i] = params[m8[i]];
	return b->error;
}

static int gk_avs2_parse_alf_coeff(struct gk_avs2_bits *b, s16 *coeff)
{
	int sum = 0, value;
	unsigned int i;

	for (i = 0; i < 8; i++) {
		value = gk_avs2_se(b);
		if (value < -64 || value > 63)
			return -EINVAL;
		coeff[i] = value;
		sum += value;
	}
	value = gk_avs2_se(b);
	if (value < -1088 || value > 1071)
		return -EINVAL;
	coeff[8] = value + 64 - 2 * sum;
	return b->error;
}

static int gk_avs2_parse_alf(struct gk_avs2_bits *b,
			     const struct gk_avs2_sequence *s,
			     struct gk_avs2_picture *p)
{
	s16 coeff[16][9];
	u8 region[16] = { };
	unsigned int count, group, boundary = 0, i;
	int ret;

	if (!gk_avs2_tool(s, GK_AVS2_ALF))
		return 0;
	for (i = 0; i < 3; i++)
		p->alf_enable[i] = gk_avs2_get_bits(b, 1);
	if (p->alf_enable[0]) {
		count = gk_avs2_ue(b) + 1;
		if (!count || count > 16)
			return -EINVAL;
		for (group = 0; group < count; group++) {
			if (group) {
				u32 distance = count == 16 ? 1 : gk_avs2_ue(b);

				if (!distance || distance > 15 ||
				    boundary + distance > 15)
					return -EINVAL;
				boundary += distance;
			}
			for (i = boundary; i < 16; i++)
				region[i] = group;
			ret = gk_avs2_parse_alf_coeff(b, coeff[group]);
			if (ret)
				return ret;
		}
		for (i = 0; i < 16; i++)
			memcpy(p->alf_luma[i],
			       coeff[region[gk_avs2_alf_region_table[i]]],
			       sizeof(p->alf_luma[i]));
	}
	for (i = 0; i < 2; i++) {
		if (!p->alf_enable[i + 1])
			continue;
		ret = gk_avs2_parse_alf_coeff(b, p->alf_chroma[i]);
		if (ret)
			return ret;
	}
	return b->error;
}

static int gk_avs2_parse_picture(struct gk_avs2_bits *b,
				 const struct gk_avs2_sequence *s,
				 struct gk_avs2_picture *p, bool intra)
{
	unsigned int coding = 0, scene = 0, scene_output = 0, scene_pred = 0;
	u32 index;
	int value, ret;

	memset(p, 0, sizeof(*p));
	p->intra = intra;
	b->epb = true;
	gk_avs2_get_bits(b, 32); /* bbv_delay */
	if (intra) {
		if (gk_avs2_get_bits(b, 1))
			gk_avs2_get_bits(b, 24);
		if (!gk_avs2_tool(s, GK_AVS2_SCENE)) {
			scene = gk_avs2_get_bits(b, 1);
			if (scene)
				scene_output = gk_avs2_get_bits(b, 1);
		}
	} else {
		coding = gk_avs2_get_bits(b, 2);
		if (!coding)
			return -EINVAL;
		if (!gk_avs2_tool(s, GK_AVS2_SCENE) && coding == 1)
			scene_pred = gk_avs2_get_bits(b, 1);
		if (!gk_avs2_tool(s, GK_AVS2_SCENE) && coding != 2 && !scene_pred)
			p->scene_reference = gk_avs2_get_bits(b, 1);
	}
	p->doi = gk_avs2_get_bits(b, 8);
	if (s->temporal_id_enable)
		p->temporal_id = gk_avs2_get_bits(b, 3);
	if (!s->low_delay && (!intra || !scene || scene_output)) {
		index = gk_avs2_ue(b);
		if (index > 63)
			return -EINVAL;
		p->output_delay = index;
	}
	if (gk_avs2_get_bits(b, 1)) {
		index = gk_avs2_get_bits(b, 5);
		if (index >= s->rcs_count)
			return -EINVAL;
		p->rcs = s->rcs[index];
	} else {
		ret = gk_avs2_parse_rcs(b, &p->rcs);
		if (ret)
			return ret;
	}
	if (s->low_delay)
		gk_avs2_ue(b); /* bbv_check_times */
	p->progressive = gk_avs2_get_bits(b, 1);
	if (s->progressive && !p->progressive)
		return -EINVAL;
	if (s->field_coded && p->progressive)
		return -EINVAL;
	p->structure = p->progressive ? 1 : gk_avs2_get_bits(b, 1);
	p->top_first = gk_avs2_get_bits(b, 1);
	p->repeat_first = gk_avs2_get_bits(b, 1);
	p->top_field = 1;
	if (s->field_coded) {
		p->top_field = gk_avs2_get_bits(b, 1);
		gk_avs2_get_bits(b, 1);
	}
	p->fixed_qp = gk_avs2_get_bits(b, 1);
	p->qp = gk_avs2_get_bits(b, 7);
	if (p->qp > 8 * s->bit_depth - 1)
		return -EINVAL;
	if (!intra) {
		if (coding != 2 || p->structure != 1)
			p->skip = gk_avs2_get_bits(b, 1);
		p->random_access = gk_avs2_get_bits(b, 1);
	}
	p->loop_disable = gk_avs2_get_bits(b, 1);
	if (!p->loop_disable) {
		p->loop_parameters = gk_avs2_get_bits(b, 1);
		if (p->loop_parameters) {
			value = gk_avs2_se(b);
			if (value < -8 || value > 8)
				return -EINVAL;
			p->alpha = value;
			value = gk_avs2_se(b);
			if (value < -8 || value > 8)
				return -EINVAL;
			p->beta = value;
		}
	}
	p->chroma_disable = gk_avs2_get_bits(b, 1);
	if (!p->chroma_disable) {
		value = gk_avs2_se(b);
		if (value < -16 || value > 16)
			return -EINVAL;
		p->chroma_cb = value;
		value = gk_avs2_se(b);
		if (value < -16 || value > 16)
			return -EINVAL;
		p->chroma_cr = value;
	}
	ret = gk_avs2_parse_wq(b, s, p);
	if (ret)
		return ret;
	ret = gk_avs2_parse_alf(b, s, p);
	if (ret)
		return ret;
	p->type = intra ? (scene ? (scene_output ? GK_AVS2_G : GK_AVS2_GB) :
			   GK_AVS2_I) :
			  (scene_pred ? GK_AVS2_S : coding);
	if (!intra && !p->rcs.count && p->type != GK_AVS2_S)
		return -EINVAL;
	return b->error;
}

static u32 gk_avs2_find_start(const u8 *data, u32 size, u32 pos)
{
	while (pos < size && size - pos >= 4) {
		if (!data[pos] && !data[pos + 1] && data[pos + 2] == 1)
			return pos;
		pos++;
	}
	return size;
}

static void gk_avs2_dpb_init(struct gk_avs2_dpb *dpb)
{
	memset(dpb, 0, sizeof(*dpb));
	dpb->last_doi = -1;
}

static void gk_avs2_dpb_clear(struct gk_avs2_dpb *dpb)
{
	memset(dpb->frame, 0, sizeof(dpb->frame));
	dpb->doi_epoch = 0;
	dpb->last_doi = -1;
	dpb->current_doi = 0;
	dpb->pending = false;
	dpb->reset_required = false;
}

static u16 gk_avs2_busy_slots(const struct gk_avs2_dpb *dpb)
{
	u16 mask = 0;
	unsigned int i;

	for (i = 0; i < GK_AVS2_SLOTS; i++) {
		const struct gk_avs2_frame *f = &dpb->frame[i];

		if (f->reference || f->scene || f->output)
			mask |= BIT(i);
	}
	return mask;
}

static int gk_avs2_parse_au(struct gk_avs2_dpb *dpb, const u8 *data, u32 size,
			    struct gk_avs2_au *au)
{
	u32 pos, end, next, i;
	bool valid = dpb->sequence_valid;
	int ret;

	if (!data || !size || size > U32_MAX / 8 || dpb->pending)
		return -EINVAL;
	memset(au, 0, sizeof(*au));
	au->sequence = dpb->sequence;
	au->size = size;
	pos = gk_avs2_find_start(data, size, 0);
	if (pos >= size)
		return -EINVAL;
	/* Accept optional leading zero padding (e.g. 4-byte 00 00 00 01 start code) */
	for (i = 0; i < pos; i++)
		if (data[i])
			return -EINVAL;

	while (pos < size) {
		struct gk_avs2_bits b;
		u8 code = data[pos + 3];

		next = gk_avs2_find_start(data, size, pos + 4);
		end = next;
		b = (struct gk_avs2_bits) {
			.data = data + pos + 4,
			.size = end - pos - 4,
		};
		if (code == 0xb0) {
			if (au->picture_present)
				return -EINVAL;
			ret = gk_avs2_parse_sequence(&b, &au->sequence);
			if (ret)
				return ret;
			au->sequence_present = true;
			if (!dpb->sequence_valid ||
			    au->sequence.width != dpb->sequence.width ||
			    au->sequence.height != dpb->sequence.height ||
			    au->sequence.bit_depth != dpb->sequence.bit_depth ||
			    au->sequence.field_coded != dpb->sequence.field_coded ||
			    au->sequence.lcu_log2 != dpb->sequence.lcu_log2)
				au->reset_before = true;
			valid = true;
		} else if (code == 0xb3 || code == 0xb6) {
			if (!valid || au->picture_present)
				return -EINVAL;
			ret = gk_avs2_parse_picture(&b, &au->sequence,
						    &au->picture, code == 0xb3);
			if (ret)
				return ret;
			au->picture_present = true;
		} else if (code < 0x90) {
			struct gk_avs2_slice *sl;
			u32 x, y, lcu_w, lcu_h;

			if (!au->picture_present ||
			    au->slice_count >= GK_AVS2_SLICES)
				return -EINVAL;
			y = code;
			if (au->sequence.height > (0x90U << au->sequence.lcu_log2))
				y += gk_avs2_get_bits(&b, 3) << 7;
			x = gk_avs2_get_bits(&b, 8);
			if (au->sequence.width > (0xffU << au->sequence.lcu_log2))
				x += gk_avs2_get_bits(&b, 2) << 8;
			lcu_w = DIV_ROUND_UP(au->sequence.width,
					     1U << au->sequence.lcu_log2);
			lcu_h = DIV_ROUND_UP(au->sequence.height,
					     1U << au->sequence.lcu_log2);
			if (b.error || x >= lcu_w || y >= lcu_h || end - pos < 4)
				return -EINVAL;
			sl = &au->slice[au->slice_count];
			sl->first_lcu = y * lcu_w + x;
			if ((!au->slice_count && sl->first_lcu) ||
			    (au->slice_count &&
			     sl->first_lcu <= sl[-1].first_lcu))
				return -EINVAL;
			sl->x = x;
			sl->y = y;
			sl->offset = pos;
			sl->size = end - pos;
			au->slice_count++;
		} else if (code == 0xb1) {
			au->sequence_end = true;
		} else if (code == 0xb7) {
			au->video_edit = true;
			au->reset_before |= !au->picture_present;
		} else if (code != 0xb2 && code != 0xb5) {
			return -EINVAL;
		}
		pos = next;
	}
	if (au->picture_present && !au->slice_count)
		return -EINVAL;
	if (au->sequence_present) {
		dpb->sequence = au->sequence;
		dpb->sequence_valid = true;
	}
	if (au->reset_before) {
		if (gk_avs2_busy_slots(dpb))
			dpb->reset_required = true;
		else
			gk_avs2_dpb_clear(dpb);
	}
	return au->picture_present ? 1 : 0;
}

/* ---------- AVS2 DPB & Reordering State Machine ---------- */

static int gk_avs2_find_ref(const struct gk_avs2_dpb *dpb, s32 doi)
{
	unsigned int i;

	for (i = 0; i < GK_AVS2_SLOTS; i++) {
		const struct gk_avs2_frame *f = &dpb->frame[i];

		if (f->reference && f->doi == doi && f->type != GK_AVS2_GB)
			return i;
	}
	return -ENOENT;
}

static int gk_avs2_find_scene_ref(const struct gk_avs2_dpb *dpb)
{
	unsigned int i;

	for (i = 0; i < GK_AVS2_SLOTS; i++)
		if (dpb->frame[i].scene)
			return i;
	return -ENOENT;
}

static int gk_avs2_prepare_job(struct gk_avs2_dpb *dpb,
			       const struct gk_avs2_au *au,
			       u8 slot, u64 timestamp,
			       struct gk_avs2_job *job)
{
	const struct gk_avs2_picture *p = &au->picture;
	const struct gk_avs2_sequence *s = &au->sequence;
	struct gk_avs2_frame *f = &job->frame;
	s32 epoch = dpb->doi_epoch, doi;
	unsigned int i, regular;
	bool reuse = false;
	int ref;

	if (dpb->pending || !dpb->sequence_valid || !au->picture_present ||
	    !au->slice_count || slot >= GK_AVS2_SLOTS)
		return -EINVAL;
	if (dpb->reset_required)
		return -EPIPE;
	if (dpb->last_doi >= 0 && p->doi < dpb->last_doi) {
		if (epoch > S32_MAX - 256)
			return -EOVERFLOW;
		epoch += 256;
	}
	if (epoch > S32_MAX - p->doi - p->output_delay)
		return -EOVERFLOW;
	doi = epoch + p->doi;

	if (p->type == GK_AVS2_GB) {
		for (i = 0; i < GK_AVS2_SLOTS; i++) {
			if (dpb->frame[i].scene &&
			    dpb->frame[i].type == GK_AVS2_GB &&
			    dpb->frame[i].doi == doi) {
				slot = i;
				reuse = true;
				break;
			}
		}
	}
	if (!reuse && (gk_avs2_busy_slots(dpb) & BIT(slot)))
		return -EBUSY;

	memset(job, 0, sizeof(*job));
	job->au = au;
	job->slot = slot;
	f->doi = doi;
	f->poi = doi + p->output_delay - s->reorder_delay;
	f->output_at = doi + p->output_delay;
	f->type = p->type;
	f->top_field = p->top_field;
	f->structure = p->structure;
	f->progressive = p->progressive;
	f->top_first = p->top_first;
	f->reference = p->rcs.referred;
	f->scene = p->type == GK_AVS2_G || p->type == GK_AVS2_GB;
	f->output = p->type != GK_AVS2_GB;
	f->timestamp = timestamp;

	job->ref_count = p->intra ? 0 : p->type == GK_AVS2_S ? 1 : p->rcs.count;
	if (job->ref_count > GK_AVS2_REFS)
		return -EINVAL;
	regular = job->ref_count;
	if (!p->intra && (p->scene_reference || p->type == GK_AVS2_S)) {
		if (!regular)
			return -EINVAL;
		regular--;
		ref = gk_avs2_find_scene_ref(dpb);
		if (ref < 0)
			return ref;
		job->ref[regular] = ref;
		job->references |= BIT(ref);
	}
	for (i = 0; i < regular; i++) {
		if (!p->rcs.delta[i])
			return -EINVAL;
		ref = gk_avs2_find_ref(dpb, doi - p->rcs.delta[i]);
		if (ref < 0)
			return ref;
		job->ref[i] = ref;
		job->references |= BIT(ref);
	}
	for (i = 0; !p->intra && i < GK_AVS2_REFS; i++) {
		s32 distance = 1;

		if (i < job->ref_count) {
			const struct gk_avs2_frame *r = &dpb->frame[job->ref[i]];
			s64 cur_idx = 2LL * f->poi +
				      (s->field_coded && !f->top_field);
			s64 ref_idx = 2LL * r->poi +
				      (s->field_coded && !r->top_field);

			f->ref_top_field[i] = r->top_field;
			job->ref_flags[i] = r->top_field |
					    (r->structure << 1) |
					    (r->top_first << 3);
			distance = (r->poi < f->poi ? cur_idx - ref_idx :
				    ref_idx - cur_idx) % 512;
			if (!distance)
				distance = 1;
		}
		f->distance[i] = distance;
		f->reciprocal[i] = 0x4000 / distance;
		job->distance[i] = distance;
		job->reciprocal[i] = f->reciprocal[i];
		if (job->ref_count) {
			const struct gk_avs2_frame *col =
				&dpb->frame[job->ref[0]];

			job->col_top_field[i] = col->ref_top_field[i];
			job->col_distance[i] = col->distance[i];
			job->col_reciprocal[i] = col->reciprocal[i];
		}
	}
	if (p->intra)
		job->col_top_field[0] = p->top_field;
	if (p->scene_reference) {
		if (job->ref_count == 1) {
			for (i = 0; i < GK_AVS2_REFS; i++) {
				job->distance[i] = 1;
				job->col_distance[i] = 1;
				job->reciprocal[i] = 0x4000;
				job->col_reciprocal[i] = 0x4000;
			}
		} else {
			i = job->ref_count - 1;
			job->distance[i] = 1;
			job->reciprocal[i] = 0x4000;
		}
	}
	for (i = 0; i < p->rcs.remove_count; i++) {
		s32 removed_doi = doi - p->rcs.remove[i];
		unsigned int j;

		for (j = 0; j < GK_AVS2_SLOTS; j++)
			if (dpb->frame[j].doi == removed_doi)
				job->remove |= BIT(j);
	}
	dpb->pending = true;
	return 0;
}

static void gk_avs2_complete_job(struct gk_avs2_dpb *dpb,
				 const struct gk_avs2_job *job, bool success)
{
	unsigned int i;

	if (!dpb->pending)
		return;
	dpb->pending = false;
	if (!success)
		return;
	for (i = 0; i < GK_AVS2_SLOTS; i++) {
		struct gk_avs2_frame *f = &dpb->frame[i];

		if (job->remove & BIT(i))
			f->reference = false;
		if (job->frame.scene)
			f->scene = false;
	}
	dpb->frame[job->slot] = job->frame;
	dpb->last_doi = job->au->picture.doi;
	dpb->doi_epoch = job->frame.doi - dpb->last_doi;
	dpb->current_doi = job->frame.doi;
}

static int gk_avs2_next_output(struct gk_avs2_dpb *dpb, bool drain,
			       struct gk_avs2_output *output)
{
	int best = -1;
	unsigned int i;

	if (dpb->pending)
		return -EBUSY;
	for (i = 0; i < GK_AVS2_SLOTS; i++) {
		const struct gk_avs2_frame *f = &dpb->frame[i];

		if (!f->output || (!drain && f->output_at > dpb->current_doi))
			continue;
		if (best < 0 || f->poi < dpb->frame[best].poi)
			best = i;
	}
	if (best < 0)
		return 0;
	output->slot = best;
	output->timestamp = dpb->frame[best].timestamp;
	output->poi = dpb->frame[best].poi;
	output->type = dpb->frame[best].type;
	output->top_field = dpb->frame[best].top_field;
	output->structure = dpb->frame[best].structure;
	output->progressive = dpb->frame[best].progressive;
	output->top_first = dpb->frame[best].top_first;
	dpb->frame[best].output = false;
	return 1;
}

/* ---------- GK6323 V5R7B5 Surface & Message Builder ---------- */

static void gk_avs2_free_slot_buf(struct gk_vdec_ctx *ctx,
				  struct gk_vdec_frame_buf *fb)
{
	gk_vdec_dma_free(ctx->vdec, &fb->recon);
	gk_vdec_dma_free(ctx->vdec, &fb->pmv);
	fb->recon_valid = false;
}

static void gk_avs2_free_all_surfaces(struct gk_vdec_ctx *ctx,
				      struct gk_vdec_avs2 *avs)
{
	unsigned int i;

	for (i = 0; i < GK_AVS2_SLOTS; i++)
		gk_avs2_free_slot_buf(ctx, &avs->surface[i]);
}

static int gk_avs2_ensure_slot_buf(struct gk_vdec_ctx *ctx,
				   struct gk_vdec_avs2 *avs,
				   u8 slot, u32 width, u32 height,
				   bool linear, bool ten_bit)
{
	struct gk_vdec_frame_buf *fb = &avs->surface[slot];
	u32 pitch = gk_vdec_vdh_pitch(width);
	u32 padded_h = ALIGN(height, 64U);
	u32 y_bytes = linear ? (pitch * height) : (pitch * padded_h);
	u32 stride_2b = ten_bit ? (pitch >> 2) : 0U;
	u32 offset_2b = ten_bit ? (y_bytes * 3U / 2U) : 0U;
	u32 y_bytes_2b = ten_bit ? ((pitch * padded_h) >> 2) : 0U;
	size_t recon_size = ((size_t)y_bytes + y_bytes_2b) * 3U / 2U + SZ_1K;
	size_t pmv_size = ALIGN((size_t)ALIGN(width, 64U) * padded_h / 4U + 256U, 128U);
	u16 busy = gk_avs2_busy_slots(&avs->dpb) | BIT(slot);
	unsigned int i;
	int ret;

	if (fb->recon_valid && fb->width == width && fb->height == height &&
	    fb->pitch == pitch && fb->linear == linear && fb->ten_bit == ten_bit &&
	    fb->recon.size >= recon_size && fb->pmv.size >= pmv_size)
		return 0;

	gk_avs2_free_slot_buf(ctx, fb);

	/* Reuse or reclaim idle DPB slots to minimize CMA footprint */
	for (i = 0; i < GK_AVS2_SLOTS; i++) {
		struct gk_vdec_frame_buf *cand = &avs->surface[i];

		if (busy & BIT(i))
			continue;
		if (!cand->recon.cpu && !cand->pmv.cpu)
			continue;
		if (!fb->recon.cpu && !fb->pmv.cpu &&
		    cand->recon.cpu && cand->recon.size >= recon_size &&
		    cand->pmv.cpu && cand->pmv.size >= pmv_size) {
			fb->recon = cand->recon;
			fb->pmv = cand->pmv;
			memset(&cand->recon, 0, sizeof(cand->recon));
			memset(&cand->pmv, 0, sizeof(cand->pmv));
			cand->recon_valid = false;
			continue;
		}
		gk_avs2_free_slot_buf(ctx, cand);
	}

	if (!fb->recon.cpu) {
		ret = gk_vdec_dma_alloc(ctx->vdec, &fb->recon, recon_size, true);
		if (ret)
			return ret;
	}
	if (!fb->pmv.cpu) {
		ret = gk_vdec_dma_alloc(ctx->vdec, &fb->pmv, pmv_size, false);
		if (ret) {
			gk_avs2_free_slot_buf(ctx, fb);
			return ret;
		}
	}

	fb->width = width;
	fb->height = height;
	fb->pitch = pitch;
	fb->y_bytes = y_bytes;
	fb->stride_2b = stride_2b;
	fb->offset_2b = offset_2b;
	fb->y_bytes_2b = y_bytes_2b;
	fb->linear = linear;
	fb->ten_bit = ten_bit;
	fb->direct_capture = false;
	fb->monochrome = false;
	fb->recon_valid = true;
	return 0;
}

static void gk_avs2_pack_alf(__le32 *dest, const s16 *coeff)
{
	u32 w0 = ((u32)coeff[0] & 0x7fU) |
		 (((u32)coeff[1] & 0x7fU) << 7) |
		 (((u32)coeff[2] & 0x7fU) << 14) |
		 (((u32)coeff[3] & 0x7fU) << 21) |
		 ((u32)coeff[8] << 28);
	u32 w1 = ((u32)coeff[4] & 0x7fU) |
		 (((u32)coeff[5] & 0x7fU) << 7) |
		 (((u32)coeff[6] & 0x7fU) << 14) |
		 (((u32)coeff[7] & 0x7fU) << 21) |
		 (((u32)coeff[8] & 0x70U) << 24);

	dest[0] = cpu_to_le32(w0);
	dest[1] = cpu_to_le32(w1);
}

static int gk_avs2_build_hw_msg(struct gk_vdec_ctx *ctx,
				struct gk_vdec_avs2 *avs,
				const struct gk_avs2_job *job,
				bool linear_en)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	const struct gk_avs2_au *au = job->au;
	const struct gk_avs2_sequence *s = &au->sequence;
	const struct gk_avs2_picture *p = &au->picture;
	struct gk_vdec_frame_buf *cur = &avs->surface[job->slot];
	u32 width = s->width;
	u32 height = s->height;
	u32 lcu_w = DIV_ROUND_UP(width, 1U << s->lcu_log2);
	u32 lcu_h = DIV_ROUND_UP(height, 1U << s->lcu_log2);
	u32 total_lcus = lcu_w * lcu_h;
	u32 structure = s->field_coded ? (p->top_field ? 1U : 2U) : 0U;
	u32 pitch = cur->pitch;
	u32 padded_h = ALIGN(height, 64U);
	u32 y_bytes = cur->y_bytes;
	u32 field_gap = pitch * (padded_h - height);
	u32 stride_2b = cur->stride_2b;
	u32 offset_2b = cur->offset_2b;
	u32 y_bytes_2b = cur->y_bytes_2b;
	u32 frame_end_off = (y_bytes + y_bytes_2b) * 3U / 2U;
	u32 pad_h_field = linear_en ? ((ALIGN(height, 8U) - height) << 16) : 0U;
	u32 uv_order, pub_cfg0, pub_cfg1, val;
	bool inner_ram = (width <= 4096U);
	dma_addr_t down_dma = ctx->down_msg.dma;
	dma_addr_t scratch_dma = vdec->ext_mem.dma + GK_VDEC_EXT_SCRATCH_OFF;
	dma_addr_t stream_base = round_down(ctx->bitstream.dma, 16);
	dma_addr_t recon_dma = cur->recon.dma;
	dma_addr_t cur_pmv = cur->pmv.dma;
	dma_addr_t col_pmv;
	void *down = ctx->down_msg.cpu;
	__le32 *pic = down + GK_VDEC_DOWN_PIC_OFF;
	unsigned int i;

	if (!au->slice_count || au->slice_count > GK_AVS2_SLICES ||
	    !total_lcus || (ctx->bitstream.dma & 15) ||
	    (recon_dma & 15) || (cur_pmv & 15))
		return -EINVAL;

	gk_vdec_dma_sync_for_device(vdec, &cur->recon);
	for (i = 0; i < job->ref_count; i++) {
		struct gk_vdec_frame_buf *rf = &avs->surface[job->ref[i]];

		if (!rf->recon_valid || (rf->recon.dma & 15) || (rf->pmv.dma & 15))
			return -EINVAL;
		gk_vdec_dma_sync_for_device(vdec, &rf->recon);
	}

	memset(down, 0, GK_VDEC_DOWN_SLICE_OFF);
	memset(down + GK_VDEC_DOWN_REPORT_OFF, 0,
	       GK_VDEC_MAX_UP_REPORTS * 4U * sizeof(__le32));

	/* PUB message */
	pub_cfg0 = 0x41000000U | ((total_lcus - 1U) & 0xfffffU);
	gk_vdec_down_put(down, 0x08, pub_cfg0);

	pub_cfg1 = 15U | (cur_pmv ? 0x8000U : 0U) | 0x00030000U;
	if (linear_en)
		pub_cfg1 |= BIT(29);
	gk_vdec_down_put(down, 0x0c, pub_cfg1);

	gk_vdec_down_put(down, 0x10,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_PIC_OFF) >> 4);
	gk_vdec_down_put(down, 0x18, lower_32_bits(stream_base) >> 4);

	uv_order = (gk_vdec_uv_order_override >= 0) ?
		   (u32)gk_vdec_uv_order_override : 1U;
	gk_vdec_down_put(down, 0x20, uv_order);
	gk_vdec_down_put(down, 0x24, lower_32_bits(recon_dma) >> 4);
	gk_vdec_down_put(down, 0x28, pitch);
	gk_vdec_down_put(down, 0x30, y_bytes);
	gk_vdec_down_put(down, 0x34, 0);
	gk_vdec_down_put(down, 0x38, stride_2b);
	gk_vdec_down_put(down, 0x3c, offset_2b);
	gk_vdec_down_put(down, 0x40, y_bytes_2b);
	gk_vdec_down_put(down, 0x44, 0);
	gk_vdec_down_put(down, 0x50,
			 lower_32_bits(recon_dma + frame_end_off) >> 4);

	/* AVS2 external scratch pointers */
	gk_vdec_down_put(down, 0x54, inner_ram ? 0U :
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_AVS2_SED_OFF) >> 4);
	gk_vdec_down_put(down, 0x58,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_AVS2_PMV_TOP_OFF) >> 4);
	gk_vdec_down_put(down, 0x5c, lower_32_bits(cur_pmv) >> 4);
	gk_vdec_down_put(down, 0x60,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_AVS2_RCN_OFF) >> 4);
	gk_vdec_down_put(down, 0x70,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_AVS2_SAO_TOP_OFF) >> 4);
	gk_vdec_down_put(down, 0x74,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_AVS2_SAO_LEFT_OFF) >> 4);
	gk_vdec_down_put(down, 0x78,
			 lower_32_bits(scratch_dma + GK_VDEC_EXT_AVS2_DBLK_TOP_OFF) >> 4);
	gk_vdec_down_put(down, 0x7c, (lcu_w - 1U) | ((lcu_h - 1U) << 16));
	gk_vdec_down_put(down, 0x80, 0);

	/* CORE message */
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x50, 0);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x70,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_SLICE_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x80,
			 lower_32_bits(down_dma + GK_VDEC_DOWN_REPORT_OFF) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x90, au->slice_count);

	for (i = 0; i < GK_VDEC_DPB_SIZE; i++) {
		dma_addr_t rdma = (i < job->ref_count) ?
				  avs->surface[job->ref[i]].recon.dma : recon_dma;

		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x500 + i * 4,
				 lower_32_bits(rdma) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x540 + i * 4,
				 lower_32_bits(rdma + y_bytes * 3U / 2U) >> 4);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x580 + i * 4,
				 lower_32_bits(rdma + offset_2b) >> 4);
	}

	for (i = 0; i < 3; i++) {
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5c0 + i * 4,
				 pad_h_field);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5cc + i * 4,
				 width | (height << 16));
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5d8 + i * 4,
				 y_bytes);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5e4 + i * 4,
				 field_gap);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5f0 + i * 4,
				 y_bytes_2b);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x5fc + i * 4,
				 pitch);
		gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x608 + i * 4,
				 stride_2b);
	}
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x614,
			 lower_32_bits(recon_dma + y_bytes * 3U / 2U) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x618, field_gap);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x61c,
			 lower_32_bits(recon_dma + offset_2b) >> 4);
	gk_vdec_down_put(down, GK_VDEC_DOWN_CORE_OFF + 0x620, pad_h_field);

	/* PIC message */
	pic[0] = cpu_to_le32(((lcu_w - 1U) & 0x1ffU) |
			     (((lcu_h - 1U) & 0x1ffU) << 16));
	pic[1] = cpu_to_le32(((u32)p->top_field << 20) |
			     (((u32)s->bit_depth & 0xfU) << 16) |
			     (((u32)p->qp & 0x7fU) << 9) |
			     ((u32)p->fixed_qp << 8) |
			     (((u32)p->type & 7U) << 3) |
			     ((structure & 3U) << 1));
	pic[2] = cpu_to_le32(((u32)s->cross_slice_filter << 19) |
			     ((u32)gk_avs2_tool(s, GK_AVS2_NSQT) << 18) |
			     (((u32)s->chroma_format & 3U) << 16) |
			     ((u32)gk_avs2_tool(s, GK_AVS2_NSIP) << 15) |
			     ((u32)gk_avs2_tool(s, GK_AVS2_MH_SKIP) << 14) |
			     ((u32)gk_avs2_tool(s, GK_AVS2_W_SKIP) << 13) |
			     ((u32)gk_avs2_tool(s, GK_AVS2_DH_PRED) << 12) |
			     (((u32)job->ref_count & 7U) << 9) |
			     ((u32)gk_avs2_tool(s, GK_AVS2_AMP) << 8) |
			     (((u32)p->alf_enable[0] |
			       ((u32)p->alf_enable[1] << 1) |
			       ((u32)p->alf_enable[2] << 2)) << 5) |
			     ((u32)gk_avs2_tool(s, GK_AVS2_SAO) << 4) |
			     ((u32)gk_avs2_tool(s, GK_AVS2_ALF) << 3) |
			     ((u32)s->lcu_log2 & 7U));
	pic[3] = cpu_to_le32(((u32)gk_avs2_tool(s, GK_AVS2_SECONDARY) << 15) |
			     ((u32)s->weight_quant << 14) |
			     (((u32)p->chroma_cr & 0x3fU) << 8) |
			     (((u32)p->chroma_cb & 0x3fU) << 2) |
			     ((u32)p->chroma_disable << 1) |
			     (u32)p->weight_quant);
	pic[4] = cpu_to_le32((((u32)p->beta & 0x1fU) << 7) |
			     (((u32)p->alpha & 0x1fU) << 2) |
			     ((u32)p->loop_parameters << 1) |
			     (u32)p->loop_disable);

	val = ((u32)p->top_field << 3) | (u32)p->top_first;
	for (i = 0; i < GK_AVS2_REFS; i++) {
		dma_addr_t raddr = (p->intra && !i) ? recon_dma : 0;

		if (i < job->ref_count)
			raddr = avs->surface[job->ref[i]].recon.dma;
		pic[6 + i] = cpu_to_le32(lower_32_bits(raddr) >> 4);
		if (i < job->ref_count || (p->intra && !i)) {
			u32 rf = p->intra ?
				 ((u32)p->top_field | ((u32)p->structure << 1) |
				  ((u32)p->top_first << 3)) :
				 job->ref_flags[i];

			val |= ((rf & 1U) << (7 + 4 * i)) |
			       (((rf >> 1) & 3U) << (5 + 4 * i)) |
			       (((rf >> 3) & 1U) << (4 + 4 * i));
		}
	}
	pic[5] = cpu_to_le32(val);

	pic[13] = cpu_to_le32((width & 0x3fffU) | ((height & 0x3fffU) << 16));
	pic[14] = cpu_to_le32(((DIV_ROUND_UP(width, 8U) - 1U) & 0x3ffU) |
			      (((DIV_ROUND_UP(height, 8U) - 1U) & 0x3ffU) << 16));

	col_pmv = job->ref_count ? avs->surface[job->ref[0]].pmv.dma : cur_pmv;
	if (!col_pmv)
		col_pmv = cur_pmv;
	pic[21] = cpu_to_le32(lower_32_bits(col_pmv) >> 4);

	for (i = 0; i < 16; i++)
		gk_avs2_pack_alf(&pic[0x16 + i * 2], p->alf_luma[i]);
	for (i = 0; i < 2; i++)
		gk_avs2_pack_alf(&pic[0x36 + i * 2], p->alf_chroma[i]);

	for (i = 0; i < 4; i++) {
		u32 d0 = job->distance[2 * i] & 0x3ffU;
		u32 d1 = (2 * i + 1 < GK_AVS2_REFS) ?
			 (job->distance[2 * i + 1] & 0x3ffU) : 0;
		u32 cd0 = job->col_distance[2 * i] & 0x3ffU;
		u32 cd1 = (2 * i + 1 < GK_AVS2_REFS) ?
			  (job->col_distance[2 * i + 1] & 0x3ffU) : 0;
		u32 r0 = job->reciprocal[2 * i] & 0x7fffU;
		u32 r1 = (2 * i + 1 < GK_AVS2_REFS) ?
			 (job->reciprocal[2 * i + 1] & 0x7fffU) : 0;
		u32 cr0 = job->col_reciprocal[2 * i] & 0x7fffU;
		u32 cr1 = (2 * i + 1 < GK_AVS2_REFS) ?
			  (job->col_reciprocal[2 * i + 1] & 0x7fffU) : 0;

		pic[0x40 + i] = cpu_to_le32(d0 | (d1 << 16));
		pic[0x44 + i] = cpu_to_le32(cd0 | (cd1 << 16));
		pic[0x48 + i] = cpu_to_le32(r0 | (r1 << 16));
		pic[0x4c + i] = cpu_to_le32(cr0 | (cr1 << 16));
	}

	val = (((u32)p->wq_shift & 3U) << 9) |
	      ((u32)gk_avs2_tool(s, GK_AVS2_PMVR) << 8) |
	      ((u32)p->scene_reference << 7);
	for (i = 0; i < GK_AVS2_REFS; i++)
		val |= ((u32)job->col_top_field[i] & 1U) << i;
	pic[0x59] = cpu_to_le32(val);

	for (i = 0; i < 4; i++) {
		pic[0x5a + i * 2] = cpu_to_le32(p->wq4[i] |
						((u32)p->wq4[i + 8] << 8));
		pic[0x5b + i * 2] = cpu_to_le32(p->wq4[i + 4] |
						((u32)p->wq4[i + 12] << 8));
	}
	for (i = 0; i < 8; i++) {
		pic[0x62 + i * 4] = cpu_to_le32(p->wq8[i] |
						((u32)p->wq8[i + 16] << 8));
		pic[0x63 + i * 4] = cpu_to_le32(p->wq8[i + 32] |
						((u32)p->wq8[i + 48] << 8));
		pic[0x64 + i * 4] = cpu_to_le32(p->wq8[i + 8] |
						((u32)p->wq8[i + 24] << 8));
		pic[0x65 + i * 4] = cpu_to_le32(p->wq8[i + 40] |
						((u32)p->wq8[i + 56] << 8));
		pic[0x82 + i * 4] = cpu_to_le32(p->wq8[i] |
						((u32)p->wq8[i + 8] << 8));
		pic[0x83 + i * 4] = cpu_to_le32(p->wq8[i + 16] |
						((u32)p->wq8[i + 24] << 8));
		pic[0x84 + i * 4] = cpu_to_le32(p->wq8[i + 32] |
						((u32)p->wq8[i + 40] << 8));
		pic[0x85 + i * 4] = cpu_to_le32(p->wq8[i + 48] |
						((u32)p->wq8[i + 56] << 8));
	}
	memcpy(&pic[0xc0], &pic[0x5a], 0x120);

	/* SLICE messages */
	for (i = 0; i < au->slice_count; i++) {
		const struct gk_avs2_slice *sl = &au->slice[i];
		__le32 *sm = down + GK_VDEC_DOWN_SLICE_OFF +
			     i * GK_AVS2_SLICE_MSG_SIZE;
		u32 end_lcu = (i + 1U < au->slice_count) ?
			      (au->slice[i + 1U].first_lcu - 1U) :
			      (total_lcus - 1U);
		u32 end_x = end_lcu % lcu_w;
		u32 end_y = end_lcu / lcu_w;
		dma_addr_t next_dma = (i + 1U < au->slice_count) ?
			(down_dma + GK_VDEC_DOWN_SLICE_OFF +
			 (i + 1U) * GK_AVS2_SLICE_MSG_SIZE) : 0;

		if (sl->offset > au->size || sl->size < 3 ||
		    sl->size > au->size - sl->offset ||
		    sl->offset > U32_MAX - 3 ||
		    sl->size - 3 > U32_MAX / 8 ||
		    sl->x >= lcu_w || sl->y >= lcu_h ||
		    sl->first_lcu != sl->y * lcu_w + sl->x ||
		    end_lcu < sl->first_lcu)
			return -EINVAL;

		memset(sm, 0, GK_AVS2_SLICE_MSG_SIZE);
		sm[0] = cpu_to_le32((sl->offset + 3U) >> 4);
		sm[1] = cpu_to_le32(((sl->offset + 3U) & 15U) << 3);
		sm[2] = cpu_to_le32((sl->size - 3U) * 8U);
		sm[7] = cpu_to_le32(sl->first_lcu & 0x3ffffU);
		sm[8] = cpu_to_le32((sl->x & 0x1ffU) | ((sl->y & 0x1ffU) << 16));
		sm[9] = cpu_to_le32(end_lcu & 0x3ffffU);
		sm[62] = cpu_to_le32((end_x & 0x3ffU) | ((end_y & 0x3ffU) << 16));
		sm[63] = cpu_to_le32(lower_32_bits(next_dma) >> 4);
	}

	ctx->job_inner_ram = inner_ram;
	ctx->job_total_units = total_lcus;
	return 0;
}

static int gk_avs2_check_report(struct gk_vdec_ctx *ctx,
				const struct gk_vdec_hw_result *res)
{
	u32 reports = min_t(u32, res->reports, GK_VDEC_MAX_UP_REPORTS);
	u32 expected_last = ctx->job_total_units ? ctx->job_total_units - 1U : 0;
	u32 i;
	bool covered = false;

	for (i = 0; i < reports; i++) {
		u32 off = GK_VDEC_DOWN_REPORT_OFF + i * 16U;
		u32 w0 = gk_vdec_down_get(ctx->down_msg.cpu, off);
		u32 w1 = gk_vdec_down_get(ctx->down_msg.cpu, off + 4U);
		u32 end = w1 & 0xfffffU;

		if (end >= expected_last ||
		    ((w0 & 0xfffffU) == 0 && end >= expected_last))
			covered = true;
	}
	if (!covered && reports) {
		dev_dbg(ctx->vdec->dev,
			"AVS2 UP reports=%u did not reach last LCU %u\n",
			reports, expected_last);
	}
	return 0;
}

/* ---------- V4L2 Stateful M2M Lifecycle ---------- */

int gk_vdec_avs2_alloc(struct gk_vdec_ctx *ctx)
{
	if (ctx->avs2)
		return 0;

	ctx->avs2 = kzalloc(sizeof(*ctx->avs2), GFP_KERNEL);
	if (!ctx->avs2)
		return -ENOMEM;

	mutex_init(&ctx->avs2->lock);
	gk_avs2_dpb_init(&ctx->avs2->dpb);
	return 0;
}

void gk_vdec_avs2_free(struct gk_vdec_ctx *ctx)
{
	if (!ctx->avs2)
		return;
	gk_avs2_free_all_surfaces(ctx, ctx->avs2);
	kfree(ctx->avs2);
	ctx->avs2 = NULL;
}

void gk_vdec_avs2_set_capture_configured(struct gk_vdec_ctx *ctx)
{
	if (ctx->avs2)
		ctx->avs2->capture_configured = true;
}

bool gk_vdec_avs2_get_display_size(struct gk_vdec_ctx *ctx, u32 *w, u32 *h)
{
	if (!ctx->avs2 || !ctx->avs2->dpb.sequence_valid)
		return false;
	*w = ctx->avs2->dpb.sequence.display_width;
	*h = ctx->avs2->dpb.sequence.display_height;
	return true;
}

void gk_vdec_avs2_start_streaming(struct gk_vdec_ctx *ctx, bool output)
{
	struct gk_vdec_avs2 *avs = ctx->avs2;

	if (!avs)
		return;
	mutex_lock(&avs->lock);
	if (!output) {
		avs->cap_width = ctx->dst_fmt.width;
		avs->cap_height = ctx->dst_fmt.height;
		avs->cap_pixfmt = ctx->dst_fmt.pixelformat;
		if (avs->cap_width == ctx->src_fmt.width &&
		    avs->cap_height == ctx->src_fmt.height)
			avs->capture_configured = true;
	}
	mutex_unlock(&avs->lock);
}

void gk_vdec_avs2_stop_streaming(struct gk_vdec_ctx *ctx, bool output)
{
	struct gk_vdec_avs2 *avs = ctx->avs2;

	if (!avs)
		return;
	mutex_lock(&avs->lock);
	if (output) {
		gk_avs2_dpb_clear(&avs->dpb);
		avs->au_valid = false;
		avs->output_valid = false;
		avs->drain = false;
		avs->eos = false;
		avs->barrier = false;
		avs->source_change = false;
	} else if (!avs->source_change && !avs->au_valid) {
		gk_avs2_dpb_clear(&avs->dpb);
		avs->output_valid = false;
	}
	mutex_unlock(&avs->lock);
}

static bool gk_avs2_capture_ready(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_avs2 *avs = ctx->avs2;
	struct vb2_queue *cap_vq = v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx);

	if (!vb2_is_streaming(cap_vq) ||
	    !v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx))
		return false;

	if (avs->cap_width != ctx->dst_fmt.width ||
	    avs->cap_height != ctx->dst_fmt.height ||
	    avs->cap_pixfmt != ctx->dst_fmt.pixelformat)
		return false;

	return avs->capture_configured ||
	       (ctx->dst_fmt.width == ctx->src_fmt.width &&
		ctx->dst_fmt.height == ctx->src_fmt.height);
}

int gk_vdec_avs2_job_ready(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_avs2 *avs = ctx->avs2;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;

	if (!avs || v4l2_m2m_has_stopped(m2m))
		return 0;
	if (avs->output_valid || avs->drain)
		return gk_avs2_capture_ready(ctx);
	if (!v4l2_m2m_num_src_bufs_ready(m2m))
		return 0;
	return !avs->au_valid || gk_avs2_capture_ready(ctx);
}

static void gk_avs2_update_format(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_avs2 *avs = ctx->avs2;
	const struct gk_avs2_sequence *seq = &avs->dpb.sequence;
	struct v4l2_event event = { .type = V4L2_EVENT_SOURCE_CHANGE };

	gk_avs2_free_all_surfaces(ctx, avs);
	ctx->src_fmt.width = seq->width;
	ctx->src_fmt.height = seq->height;
	ctx->avs2_ten_bit = (seq->bit_depth == 10);

	ctx->dst_fmt.width = seq->width;
	ctx->dst_fmt.height = seq->height;
	if (ctx->avs2_ten_bit)
		ctx->dst_fmt.pixelformat = V4L2_PIX_FMT_P010;
	else if (ctx->dst_fmt.pixelformat == V4L2_PIX_FMT_P010)
		ctx->dst_fmt.pixelformat = V4L2_PIX_FMT_NV12;
	gk_vdec_fill_cap_fmt(&ctx->dst_fmt, &ctx->src_fmt);

	event.u.src_change.changes = V4L2_EVENT_SRC_CH_RESOLUTION;
	avs->capture_configured = false;
	v4l2_event_queue_fh(&ctx->fh, &event);
	avs->source_change = false;
}

static int gk_avs2_parse_source(struct gk_vdec_ctx *ctx,
				struct vb2_v4l2_buffer *src)
{
	struct gk_vdec_avs2 *avs = ctx->avs2;
	bool first = !avs->dpb.sequence_valid;
	u32 old_w = ctx->src_fmt.width;
	u32 old_h = ctx->src_fmt.height;
	u32 used = vb2_get_plane_payload(&src->vb2_buf, 0);
	u32 offset = src->vb2_buf.planes[0].data_offset;
	u8 *data;
	int ret;

	if (offset > used || used - offset > GK_VDEC_MAX_BITSTREAM - SZ_4K)
		return -EINVAL;
	used -= offset;
	if (!used) {
		avs->drain = true;
		avs->eos = true;
		return 0;
	}
	data = vb2_plane_vaddr(&src->vb2_buf, 0);
	if (!data)
		return -EFAULT;

	ret = gk_vdec_ensure_bitstream(ctx, used + SZ_4K, 0);
	if (ret)
		return ret;
	memcpy(ctx->bitstream.cpu, data + offset, used);
	memset(ctx->bitstream.cpu + used, 0, SZ_4K);

	ret = gk_avs2_parse_au(&avs->dpb, ctx->bitstream.cpu, used, &avs->au);
	if (ret < 0)
		return ret;

	if (avs->au.sequence_present) {
		bool seq_10bit = avs->au.sequence.bit_depth == 10;

		if (first || old_w != avs->au.sequence.width ||
		    old_h != avs->au.sequence.height ||
		    ctx->avs2_ten_bit != seq_10bit) {
			avs->source_change = true;
			if (gk_avs2_busy_slots(&avs->dpb)) {
				avs->drain = true;
				avs->barrier = true;
			} else {
				gk_avs2_update_format(ctx);
			}
		}
	}
	if (ret) {
		avs->au_valid = true;
		if (avs->au.reset_before && gk_avs2_busy_slots(&avs->dpb)) {
			avs->drain = true;
			avs->barrier = true;
		}
	} else if (avs->au.sequence_end || avs->au.video_edit) {
		avs->drain = true;
		avs->barrier = true;
	}
	return ret;
}

static void gk_avs2_emit(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_avs2 *avs = ctx->avs2;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m);

	if (!dst || !avs->output_valid)
		return;

	dst = v4l2_m2m_dst_buf_remove(m2m);
	gk_vdec_present_frame(ctx, &avs->surface[avs->output.slot], dst);
	dst->vb2_buf.timestamp = avs->output.timestamp;
	dst->sequence = ctx->dst_seq++;
	dst->field = !avs->output.structure ?
		(avs->output.top_field ? V4L2_FIELD_TOP : V4L2_FIELD_BOTTOM) :
		avs->output.progressive ? V4L2_FIELD_NONE :
		(avs->output.top_first ? V4L2_FIELD_INTERLACED_TB :
		 V4L2_FIELD_INTERLACED_BT);
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME |
			V4L2_BUF_FLAG_BFRAME);
	dst->flags |= avs->output.type == GK_AVS2_I ? V4L2_BUF_FLAG_KEYFRAME :
		      avs->output.type == GK_AVS2_B ? V4L2_BUF_FLAG_BFRAME :
		      V4L2_BUF_FLAG_PFRAME;

	avs->output_valid = gk_avs2_next_output(&avs->dpb, avs->drain,
						&avs->output) > 0;
	if (avs->drain && !avs->output_valid) {
		gk_avs2_dpb_clear(&avs->dpb);
		avs->drain = false;
		avs->barrier = false;
		if (avs->eos) {
			dst->flags |= V4L2_BUF_FLAG_LAST;
			v4l2_m2m_mark_stopped(m2m);
			v4l2_event_queue_fh(&ctx->fh, &gk_vdec_eos_event);
			avs->eos = false;
		}
		if (avs->source_change)
			gk_avs2_update_format(ctx);
	}
	v4l2_m2m_buf_done(dst, VB2_BUF_STATE_DONE);
}

void gk_vdec_avs2_device_run(struct gk_vdec_ctx *ctx)
{
	struct gk_vdec_dev *vdec = ctx->vdec;
	struct gk_vdec_avs2 *avs = ctx->avs2;
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m);
	struct gk_vdec_hw_result res;
	bool prepared = false;
	bool linear_en, ten_bit;
	u16 busy;
	unsigned int slot;
	int ret = 0;

	if (!avs) {
		v4l2_m2m_job_finish(vdec->m2m_dev, m2m);
		return;
	}

	mutex_lock(&avs->lock);
	if (avs->output_valid) {
		gk_avs2_emit(ctx);
		goto finish;
	}
	if (avs->drain) {
		avs->output_valid = gk_avs2_next_output(&avs->dpb, true,
							&avs->output) > 0;
		if (avs->output_valid) {
			gk_avs2_emit(ctx);
			goto finish;
		}
		gk_avs2_dpb_clear(&avs->dpb);
		avs->drain = false;
		avs->barrier = false;
		if (avs->eos) {
			v4l2_m2m_mark_stopped(m2m);
			gk_vdec_complete_empty_last(ctx);
			avs->eos = false;
			goto finish;
		}
		if (avs->source_change)
			gk_avs2_update_format(ctx);
	}
	if (!src)
		goto finish;
	if (!avs->au_valid) {
		ret = gk_avs2_parse_source(ctx, src);
		if (ret <= 0)
			goto source_done;
	}
	if (avs->drain || !gk_avs2_capture_ready(ctx))
		goto finish;

	ten_bit = (avs->au.sequence.bit_depth == 10);
	ctx->avs2_ten_bit = ten_bit;
	linear_en = (!ten_bit && gk_vdec_force_linear == 1);

	busy = gk_avs2_busy_slots(&avs->dpb);
	for (slot = 0; slot < GK_AVS2_SLOTS; slot++)
		if (!(busy & BIT(slot)))
			break;
	if (slot == GK_AVS2_SLOTS)
		slot = 0; /* prepare_job can still reuse an existing GB slot */

	ret = gk_avs2_prepare_job(&avs->dpb, &avs->au, slot,
				  src->vb2_buf.timestamp, &avs->job);
	if (ret == -EPIPE) {
		avs->drain = true;
		avs->barrier = true;
		goto finish;
	}
	if (ret)
		goto source_done;
	prepared = true;

	ret = gk_avs2_ensure_slot_buf(ctx, avs, avs->job.slot,
				      avs->au.sequence.width,
				      avs->au.sequence.height,
				      linear_en, ten_bit);
	if (ret)
		goto source_done;

	ret = gk_avs2_build_hw_msg(ctx, avs, &avs->job, linear_en);
	if (ret)
		goto source_done;

	ret = gk_vdec_hw_submit(vdec, ctx->down_msg.dma, ctx->job_inner_ram, &res);
	if (!ret)
		gk_avs2_check_report(ctx, &res);

source_done:
	if (ret)
		dev_err_ratelimited(vdec->dev, "AVS2 AU decode failed: %d\n", ret);
	if (prepared)
		gk_avs2_complete_job(&avs->dpb, &avs->job, !ret);
	if (ret || prepared)
		avs->au_valid = false;
	if (src) {
		if (v4l2_m2m_is_last_draining_src_buf(m2m, src)) {
			avs->drain = true;
			avs->eos = true;
		}
		src = v4l2_m2m_src_buf_remove(m2m);
		src->sequence = ctx->src_seq++;
		v4l2_m2m_buf_done(src, ret ? VB2_BUF_STATE_ERROR :
					     VB2_BUF_STATE_DONE);
	}
	avs->output_valid = gk_avs2_next_output(&avs->dpb, avs->drain,
						&avs->output) > 0;
	if (avs->output_valid && gk_avs2_capture_ready(ctx))
		gk_avs2_emit(ctx);

finish:
	mutex_unlock(&avs->lock);
	v4l2_m2m_job_finish(vdec->m2m_dev, m2m);
}

int gk_vdec_avs2_decoder_cmd(struct gk_vdec_ctx *ctx,
			     struct v4l2_decoder_cmd *dc)
{
	struct v4l2_m2m_ctx *m2m = ctx->fh.m2m_ctx;
	struct gk_vdec_avs2 *avs = ctx->avs2;
	int ret = 0;

	if (!avs)
		return -EINVAL;

	mutex_lock(&avs->lock);
	if (dc->cmd == V4L2_DEC_CMD_START) {
		if (m2m->is_draining && !v4l2_m2m_has_stopped(m2m)) {
			ret = -EBUSY;
		} else {
			v4l2_m2m_clear_state(m2m);
			vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(m2m));
			avs->capture_configured = true;
			avs->eos = false;
			avs->drain = false;
		}
	} else if (dc->cmd == V4L2_DEC_CMD_STOP) {
		if (m2m->is_draining) {
			ret = -EBUSY;
		} else {
			m2m->last_src_buf = v4l2_m2m_last_src_buf(m2m);
			m2m->is_draining = true;
			if (!m2m->last_src_buf) {
				avs->eos = true;
				avs->drain = true;
			}
		}
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&avs->lock);

	if (!ret)
		v4l2_m2m_try_schedule(m2m);
	return ret;
}
