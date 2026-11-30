/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Built-in static tables for the HiSilicon Hi3798CV200 VDH video decoder.
 */
#ifndef _HISTB_VDEC_TABLES_H
#define _HISTB_VDEC_TABLES_H

#include <linux/types.h>

#define HISTB_VDEC_H264_CABAC_SIZE	5120U
#define HISTB_VDEC_HEVC_CABAC_SIZE	928U
#define HISTB_VDEC_AVSP_TABLE_SIZE	17920U

extern const u8 histb_vdec_h264_cabac_table[HISTB_VDEC_H264_CABAC_SIZE];
extern const u8 histb_vdec_hevc_cabac_table[HISTB_VDEC_HEVC_CABAC_SIZE];
extern const u32 histb_vdec_avsp_table[HISTB_VDEC_AVSP_TABLE_SIZE / sizeof(u32)];

#endif /* _HISTB_VDEC_TABLES_H */
