// SPDX-License-Identifier: GPL-2.0-only
/*
 * MStar MSO9385 Audio R2 Hardware Audio Decoder Driver
 *
 * Interfaces with the MSO9385 Audio R2 coprocessor (mstar/aucode_adec_r2.bin)
 * and SE-DSP (DSP2) mixer over shared DRAM (16 MiB audio_dsp_mem pool) and
 * audio RIU banks 0x1129..0x112f / 0x163c..0x163e:
 *
 *  - ALSA Compress Offload Playback (comprC*D0):
 *    Feeds compressed bitstreams into Audio R2 DEC0 ES0 ring (128 KiB at
 *    se_base + 0x210000 / r2_base + 0x9d0000), supporting AAC/HE-AAC,
 *    MPEG-1/2 Layer 1/2/3 (MP1/MP2/MP3), FLAC, Vorbis, WMA/WMA Pro,
 *    RA8LBR, Opus, and (when licensed by SoC OTP) AC-3, E-AC-3, and DTS,
 *    routed via SE-DSP CH5 to HDMI-TX.
 *    Userspace supplies complete Ogg for Vorbis, deinterleaved fixed-size
 *    Cook packets, or firmware-framed payloads for WMA and Opus:
 *    WMA: LE32 0x7ffd8002, LE32 size, 8 zero bytes, payload.
 *    Opus: "OpusH" + BE16 size + OpusHead fields excluding signature,
 *    version and original sample rate, then "OpusP" + BE16 size + packet.
 *
 *  - ALSA PCM Capture (pcmC*D0c):
 *    Reads hardware-decoded 48 kHz, 16-bit signed LE stereo PCM directly
 *    from the SE-DSP PCM Capture0 ring (48 KiB at se_base + 0x2f0000).
 *
 *  - Native PCM capture (pcmC*D1c/pcmC*D2c) for DEC0/DEC1 via UNI.
 *    Enable DEC0 Native PCM Switch before opening comprC*D0 to bypass
 *    the SE-DSP mixer. comprC*D1 only uses UNI, leaving HDMI routing alone.
 *    Configure capture for the decoded sample rate and set codec.ch_out
 *    to 2 (stereo) or 10 (firmware multichannel slot layout).
 */

#include <linux/delay.h>
#include <linux/dma-direct.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/hrtimer.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#include <soc/mstar/miu.h>

#include <sound/compress_driver.h>
#include <sound/compress_params.h>
#include <sound/control.h>
#include <sound/core.h>
#include <sound/info.h>
#include <sound/initval.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>

#define ADEC_DRV_NAME			"mso9385-adec"
#define ADEC_FW_NAME			"mstar/aucode_adec_r2.bin"

/* Shared DRAM pool layout (16 MiB audio_dsp_mem) */
#define ADEC_POOL_SIZE			(16 * 1024 * 1024)
#define ADEC_R2_SHM_OFF			0x006000
#define ADEC_R2_CODE2_OFF		0x006b00
#define ADEC_SE_DSP_OFF			0x7c0000
#define ADEC_ES0_OFF			(ADEC_SE_DSP_OFF + 0x210000)
#define ADEC_ES0_SIZE			0x020000	/* 128 KiB */
#define ADEC_ES0_USABLE			0x01e000	/* 120 KiB max compr ring */
#define ADEC_ES2_OFF			(ADEC_SE_DSP_OFF + 0x250000)
#define ADEC_UNI0_OFF			(ADEC_SE_DSP_OFF + 0x308000)
#define ADEC_UNI1_OFF			(ADEC_SE_DSP_OFF + 0x407000)
#define ADEC_UNI_SIZE			0x0ff000
#define ADEC_UNI_STEREO			2
#define ADEC_UNI_MULTICH		10
#define ADEC_UNI_STEREO_BYTES		(ADEC_UNI_STEREO * sizeof(__le16))
#define ADEC_UNI_MULTICH_BYTES		(ADEC_UNI_MULTICH * sizeof(__le16))
#define ADEC_ES_COPY_SIZE		16384
#define ADEC_CAP0_OFF			(ADEC_SE_DSP_OFF + 0x2f0000)
#define ADEC_CAP0_SIZE			0x00c000	/* 48 KiB (0x0c00 * 16 B) */
#define ADEC_CAP0_UNITS			(ADEC_CAP0_SIZE >> 4)

/* SHM offsets relative to r2_base + 0x6000 (DEC0 / ES0) */
#define SHM_ES0_LEVEL			0x000
#define SHM_ES0_RPTR			0x004
#define SHM_ES0_WPTR_INFO		0x008
#define SHM_ES0_PTS			0x080
#define SHM_ES0_WPTR			0x084
#define SHM_ES2_LEVEL			0x040
#define SHM_ES2_RPTR			0x044
#define SHM_ES2_WPTR			0x0bc
#define SHM_DEC1_INFO_STRIDE		0x1c8
#define SHM_DEC1_PARAM_STRIDE		0x290
#define SHM_DEC0_MM_THRESH		0x0fc
#define SHM_DEC0_SAMPLE_RATE		0x104
#define SHM_DEC0_BIT_RATE		0x110
#define SHM_DEC0_ACMOD			0x118
#define SHM_DEC0_PSTATE			0x15c
#define SHM_DEC0_CODEC_TYPE		0x160
#define SHM_DEC0_FRAME_CNT		0x174
#define SHM_DEC0_ERR_CNT		0x178
#define SHM_DEC0_UNI_TAG		0x194
#define SHM_DEC0_UNI_OFF		0x198
#define SHM_DEC0_UNI_BYTES		0x19c
#define SHM_DEC0_UNI_CHANNELS		0x264
#define SHM_DEC0_MAIN_VOL		0x4a0
#define SHM_DEC0_AD_VOL			0x4a4
#define SHM_DEC0_UNI_FRAMES		0x4ac
#define SHM_DEC0_UNI_MODE		0x4b0
#define  UNI_MODE_OUTPUT		(BIT(0) | BIT(1))
#define SHM_DEC0_HDMI_MODE		0x4c0
#define SHM_DEC0_AC3P_DRC		0x4c4
#define SHM_DEC0_AC3P_P9		0x4dc
#define SHM_DEC0_AC3P_P14		0x4e4
#define SHM_DEC0_WMA_BASE		0x510
#define SHM_DEC0_COOK_CODECS		0x5a8
#define SHM_DEC0_COOK_SAMPLES		0x5ac
#define SHM_DEC0_COOK_RATE		0x5b0
#define SHM_DEC0_COOK_CHANNELS		0x5b4
#define SHM_DEC0_COOK_REGIONS		0x5c8
#define SHM_DEC0_COOK_COUPLING_START	0x5dc
#define SHM_DEC0_COOK_COUPLING_BITS	0x5f0
#define SHM_DEC0_COOK_FRAME_SIZE		0x604
#define SHM_DEC0_MM_FLAGS		0x6a4
#define SHM_DEC0_VALID_MAGIC_OFF	0x6a8
#define SHM_DEC0_CTRL_FLAGS		0x6ac
#define  SHM_CTRL_MM_START		BIT(5)	/* Set_SHM_PARAM 0x14 (SetCommAudioInfo 0x7c) */
#define  SHM_CTRL_PES_BYPASS		BIT(7)	/* Set_SHM_PARAM 0x12 (ParserPES_Bypass) */
#define  SHM_CTRL_MM_SRC		BIT(10)	/* Set_SHM_PARAM 0x51 (eSrcType=MM) */
#define SHM_VALID_MAGIC			0x12345677U
#define SHM_DEC0_FORCE_MCH		0x6bc
#define SHM_DEC1_ES_SELECT		0xa70
#define  DEC1_ES2_FILE			0

/* Audio R2 hardware codec bytes (RIU 0x112e98 for DEC0) */
#define R2_CODEC_AC3_EAC3		0x01
#define R2_CODEC_MPEG_MP3		0x03
#define R2_CODEC_DTS			0x04
#define R2_CODEC_XPCM			0x07
#define R2_CODEC_VORBIS			0x08
#define R2_CODEC_FLAC			0x09
#define R2_CODEC_WMA			0x0a
#define R2_CODEC_WMA_PRO		0x0b
#define R2_CODEC_RA8LBR			0x0c
#define R2_CODEC_AAC			0x0d
#define R2_CODEC_OPUS			0x15

/* Bespoke profile IDs under SND_AUDIOCODEC_BESPOKE */
#define MSO9385_BESPOKE_RAW		0
#define MSO9385_BESPOKE_AC3		1
#define MSO9385_BESPOKE_EAC3		2
#define MSO9385_BESPOKE_DTS		3
#define MSO9385_BESPOKE_MP2		4

/* Audio R2 mailbox commands (HAL_DEC_R2_SetCommInfo) */
#define R2_MBOX_CMD_SET_PTS		0x0000
#define R2_MBOX_CMD_ES_WPTR		0x0001
#define R2_MBOX_CMD_UNI_ACK		0x0002

#define REG_R2_DEC_CODEC(id)		(0x112e98 + 2 * (id))
#define REG_R2_DEC_CMD(id)		(0x112e99 + 2 * (id))

/* Audio R2 decoder command byte */
#define R2_CMD_STOP			0x00
#define R2_CMD_PLAY			0x01
#define R2_CMD_PLAYFILE			0x02
#define R2_CMD_PLAY_UNI			0x03
#define R2_CMD_PLAY_MM2			0x04	/* MM2 DRAM ES0 (HAL_AUDIO_SetDecCmd 0x0b) */
#define R2_CMD_MAD2_EN			BIT(4)
#define R2_CMD_RESUME_BIT		BIT(5)
#define R2_CMD_PAUSE_BIT		BIT(6)
#define R2_CMD_FREERUN_BIT		BIT(7)

/* SE-DSP PCM Capture0 registers */
#define REG_CAP0_SRC_MUX		0x112d4a
#define REG_CAP0_RPTR			0x112dd4
#define REG_CAP0_SIZE			0x112dd6
#define REG_CAP0_WPTR			0x112df0

#define AUD_REG_DELAY			0xffffffU

struct mso9385_aud_reg {
	u32 reg;
	u8 mask;
	u8 val;
};

struct mso9385_adec;

struct mso9385_r2_dec {
	struct mso9385_adec *adec;
	struct snd_compr compr;
	struct snd_compr_stream *cstream;
	struct snd_codec codec;
	u8 *bounce;
	u8 id;
	bool uni;

	spinlock_t es_lock;
	u32 es_wptr;
	u32 es_last_rptr;
	u64 copied_total;
	u64 consumed_total;
	u32 last_frame_cnt;
	unsigned int idle_polls;
	bool running;
	bool paused;
	bool draining;
	struct delayed_work poll_work;

	/* Capture PCM state is protected by es_lock. */
	struct snd_pcm_substream *uni_substream;
	snd_pcm_uframes_t uni_hw_ptr;
	u16 uni_tag;
	bool uni_running;
};

struct mso9385_adec {
	struct device *dev;
	struct snd_card *card;
	struct mso9385_r2_dec dec[2];

	void __iomem *aud_mad_base;	/* 0x1f225200 (RIU 0x112900..0x112fff) */
	void __iomem *aud_clk_base;	/* 0x1f2c7800 (RIU 0x163c00..0x163eff) */
	void *dsp_va;			/* 16 MiB MEMREMAP_WC audio_dsp_mem */
	dma_addr_t dsp_miu;		/* MIU0 address (e.g. 0x3b158000) */

	struct mutex hw_lock;		/* serializes DSP boot & mailbox */
	bool dsp_ready;

	u8 saved_hdmitx_mux;
	bool saved_mux_valid;

	/* PCM Capture0 stream (SE-DSP -> S16_LE 2ch 48kHz) */
	spinlock_t cap_lock;
	struct snd_pcm_substream *cap_substream;
	struct hrtimer cap_timer;
	ktime_t cap_period_kt;
	u32 cap_src;			/* 1=CH5(DEC0), 2=CH6(PCM), 3=CH7, 4=CH8 */
	u32 cap_rptr_bytes;		/* hardware ring read pointer */
	size_t cap_dma_pos;		/* byte offset in ALSA capture buffer */
	size_t cap_period_acc;		/* bytes accumulated toward period */
	bool cap_running;
};

/* --------------------------------------------------------------------------
 * Audio RIU Register & SHM Helpers
 * -------------------------------------------------------------------------- */

static void __iomem *aud_reg_addr(struct mso9385_adec *adec, u32 reg24)
{
	if (reg24 >= 0x112900 && reg24 < 0x113000)
		return adec->aud_mad_base + (((reg24 - 0x112900) << 1) - (reg24 & 1));
	if (reg24 >= 0x163c00 && reg24 < 0x163f00)
		return adec->aud_clk_base + (((reg24 - 0x163c00) << 1) - (reg24 & 1));
	return NULL;
}

static u8 aud_rb(struct mso9385_adec *adec, u32 reg24)
{
	void __iomem *addr = aud_reg_addr(adec, reg24);

	return addr ? readb(addr) : 0;
}

static void aud_wb(struct mso9385_adec *adec, u32 reg24, u8 mask, u8 val)
{
	void __iomem *addr = aud_reg_addr(adec, reg24);
	u8 cur;

	if (!addr)
		return;
	if (mask == 0xff) {
		writeb(val, addr);
		return;
	}
	cur = readb(addr);
	writeb((cur & ~mask) | (val & mask), addr);
}

static u16 aud_r16(struct mso9385_adec *adec, u32 reg24)
{
	void __iomem *addr = aud_reg_addr(adec, reg24 & ~1U);

	return addr ? readw(addr) : 0;
}

static void aud_w16(struct mso9385_adec *adec, u32 reg24, u16 mask, u16 val)
{
	void __iomem *addr = aud_reg_addr(adec, reg24 & ~1U);
	u16 cur;

	if (!addr)
		return;
	if (mask == 0xffff) {
		writew(val, addr);
		return;
	}
	cur = readw(addr);
	writew((cur & ~mask) | (val & mask), addr);
}

static u32 shm_r32(struct mso9385_adec *adec, u32 off)
{
	u8 *shm = (u8 *)adec->dsp_va + ADEC_R2_SHM_OFF;

	dma_rmb();
	return le32_to_cpu(READ_ONCE(*(__le32 *)(shm + off)));
}

static void shm_w32(struct mso9385_adec *adec, u32 off, u32 val)
{
	u8 *shm = (u8 *)adec->dsp_va + ADEC_R2_SHM_OFF;

	WRITE_ONCE(*(__le32 *)(shm + off), cpu_to_le32(val));
	dma_wmb();
	mstar_flush_miu_pipe();
}

static u32 adec_info(struct mso9385_r2_dec *dec, u32 off)
{
	return shm_r32(dec->adec, off + dec->id * SHM_DEC1_INFO_STRIDE);
}

static u32 adec_param(struct mso9385_r2_dec *dec, u32 off)
{
	return shm_r32(dec->adec, off + dec->id * SHM_DEC1_PARAM_STRIDE);
}

static void adec_set_param(struct mso9385_r2_dec *dec, u32 off, u32 val)
{
	shm_w32(dec->adec, off + dec->id * SHM_DEC1_PARAM_STRIDE, val);
}

static u32 adec_es_level(struct mso9385_r2_dec *dec)
{
	return shm_r32(dec->adec, dec->id ? SHM_ES2_LEVEL : SHM_ES0_LEVEL);
}

static u32 adec_es_rptr(struct mso9385_r2_dec *dec)
{
	return shm_r32(dec->adec, dec->id ? SHM_ES2_RPTR : SHM_ES0_RPTR);
}

static void adec_es_wptr(struct mso9385_r2_dec *dec, u32 pos)
{
	shm_w32(dec->adec, dec->id ? SHM_ES2_WPTR : SHM_ES0_WPTR, pos);
}

static u8 *adec_es_buf(struct mso9385_r2_dec *dec)
{
	return dec->adec->dsp_va + (dec->id ? ADEC_ES2_OFF : ADEC_ES0_OFF);
}

static int adec_r2_mbox_set(struct mso9385_adec *adec, u16 cmd, u8 id,
			    u16 p1, u16 p2)
{
	u8 old_ack;
	unsigned int i;

	mutex_lock(&adec->hw_lock);
	old_ack = aud_rb(adec, 0x112ea3);
	aud_w16(adec, 0x112e84, 0xffff, p1);
	aud_w16(adec, 0x112e86, 0xffff, p2);
	aud_w16(adec, 0x112e82, 0xffff, 0x0100 | id);
	aud_w16(adec, 0x112e80, 0xffff, cmd);

	for (i = 0; i < 500; i++) {
		if (aud_rb(adec, 0x112ea3) != old_ack) {
			mutex_unlock(&adec->hw_lock);
			return 0;
		}
		udelay(20);
	}
	mutex_unlock(&adec->hw_lock);

	dev_warn_ratelimited(adec->dev,
			     "R2 mailbox timeout cmd=0x%04x id=%u ack=0x%02x\n",
			     cmd, id, old_ack);
	return -ETIMEDOUT;
}

/* --------------------------------------------------------------------------
 * Audio R2 / SE-DSP Cold-Boot (Used if GOP ALSA has not booted R2 yet)
 * -------------------------------------------------------------------------- */

static const struct mso9385_aud_reg adec_aud_init_seq[] = {
	{ 0x112c9e, 0xff, 0x20 }, { 0x112c9f, 0xff, 0x1c },
	{ 0x112c9c, 0xff, 0x00 }, { 0x112c9d, 0xff, 0xc0 },
	{ 0x112ca0, 0xff, 0x20 }, { 0x112ca1, 0xff, 0x1c },
	{ 0x112c9c, 0xff, 0x00 }, { 0x112c9d, 0xff, 0x80 },
	{ 0x112ca2, 0x18, 0x18 },
	{ 0x112c70, 0xff, 0xd0 }, { 0x112c71, 0xff, 0x12 },
	{ 0x112c76, 0xff, 0x00 }, { 0x112c77, 0xff, 0x03 },
	{ 0x163c61, 0x1b, 0x08 }, { 0x163c60, 0x5f, 0x5f },
	{ 0x163c60, 0x80, 0x00 }, { 0x163c60, 0x80, 0x80 }, { 0x163c60, 0x80, 0x00 },
	{ 0x163c63, 0x1b, 0x0a }, { 0x163c62, 0x5f, 0x5f },
	{ 0x163c62, 0x80, 0x00 }, { 0x163c62, 0x80, 0x80 }, { 0x163c62, 0x80, 0x00 },
	{ 0x112ca4, 0xff, 0xff }, { 0x112ca5, 0xff, 0x1f },
	{ 0x112cb2, 0x90, 0x90 }, { 0x112cb3, 0x60, 0x60 },
	{ 0x112ccb, 0x3c, 0x3c },
	{ 0x163e04, 0x07, 0x05 },
	{ 0x112b58, 0xff, 0xff }, { 0x112b59, 0xff, 0x01 },
	{ 0x112b55, 0xf0, 0xf0 },
	{ 0x112b46, 0xff, 0x00 }, { 0x112b47, 0xff, 0xff },
	{ 0x112b56, 0xff, 0x30 }, { 0x112b57, 0xff, 0x00 },
	{ 0x112c6e, 0xff, 0x88 },
	{ 0x112b50, 0xff, 0x00 }, { 0x112b51, 0xff, 0x00 },
	{ 0x112b60, 0xff, 0xc0 }, { 0x112b61, 0xff, 0x38 },
	{ 0x112b62, 0xff, 0x38 }, { 0x112b63, 0xff, 0x38 },
	{ 0x112b40, 0xff, 0x4e }, { 0x112b41, 0xff, 0x00 },
	{ 0x112b54, 0xff, 0x00 }, { 0x112b55, 0xff, 0x01 },
	{ 0x112b52, 0xff, 0x00 }, { 0x112b53, 0xff, 0x00 },
	{ 0x112b40, 0xff, 0x0c }, { 0x112b41, 0xff, 0x00 },
	{ 0x112b54, 0x01, 0x01 },
	{ 0x112c00, 0xff, 0x0d }, { 0x112c01, 0xff, 0x7f },
	{ 0x112c00, 0xff, 0x0f }, { 0x112c01, 0xff, 0x7f },
	{ 0x112c00, 0xff, 0x0d }, { 0x112c01, 0xff, 0x7f },
	{ 0x112c00, 0xff, 0x00 }, { 0x112c01, 0xff, 0x00 },
	{ 0x112cdc, 0xff, 0xf0 }, { 0x112cdd, 0xff, 0x3f },
	{ 0x112cde, 0xff, 0x00 }, { 0x112cdf, 0xff, 0x00 },
	{ 0x112ce6, 0xff, 0x01 }, { 0x112ce7, 0xff, 0x00 },
	{ 0x112ce8, 0xff, 0x00 }, { 0x112ce9, 0xff, 0x80 },
	{ 0x112cec, 0xff, 0x10 }, { 0x112ced, 0xff, 0x00 },
	{ 0x112cee, 0xff, 0x00 }, { 0x112cef, 0xff, 0x00 },
	{ AUD_REG_DELAY, 0, 1 },
	{ 0x112cde, 0xff, 0x00 }, { 0x112cdf, 0xff, 0x08 },
	{ 0x112cec, 0xff, 0x08 }, { 0x112ced, 0xff, 0x00 },
	{ 0x112cee, 0xff, 0x00 }, { 0x112cef, 0xff, 0x10 },
	{ AUD_REG_DELAY, 0, 1 },
	{ 0x112ce6, 0xff, 0x00 }, { 0x112ce7, 0xff, 0x00 },
	{ 0x112cdc, 0xff, 0x00 }, { 0x112cdd, 0xff, 0x00 },
	{ 0x112ce8, 0xff, 0x00 }, { 0x112ce9, 0xff, 0x00 },
	{ 0x112cec, 0xff, 0x00 }, { 0x112ced, 0xff, 0x00 },
	{ 0x112cee, 0xff, 0x00 }, { 0x112cef, 0xff, 0x00 },
	{ 0x112bcf, 0x40, 0x40 }, { 0x112bcf, 0x80, 0x80 },
	{ 0x112bd6, 0xff, 0x94 }, { 0x112bd7, 0xff, 0x11 },
	{ 0x112bd8, 0xff, 0x00 }, { 0x112bd9, 0xff, 0x00 },
	{ 0x112c48, 0x80, 0x80 }, { 0x112bcf, 0xc0, 0x00 },
	{ 0x112c44, 0xff, 0x10 }, { 0x112c45, 0xff, 0x32 },
	{ 0x112c46, 0xff, 0x00 }, { 0x112c47, 0xff, 0x00 },
	{ 0x112c48, 0x1f, 0x18 },
	{ 0x112ca4, 0x0c, 0x0c },
	{ 0x112c02, 0xff, 0x1f }, { 0x112c03, 0xff, 0xc0 },
	{ 0x112cae, 0xff, 0x0e }, { 0x112caf, 0xff, 0x40 },
	{ 0x112c0a, 0xff, 0x70 }, { 0x112c0b, 0xff, 0x13 },
	{ 0x112cda, 0xff, 0x2b }, { 0x112cdb, 0xff, 0x03 },
	{ 0x112cda, 0xff, 0x28 }, { 0x112cdb, 0xff, 0x03 },
	{ 0x112cf2, 0xff, 0x21 }, { 0x112cf3, 0xff, 0x0f },
	{ 0x112c90, 0x5f, 0x00 },
	{ 0x112c8c, 0x7f, 0x22 },
	{ 0x112c8d, 0xcb, 0xc8 }, { AUD_REG_DELAY, 0, 1 }, { 0x112c8d, 0x48, 0x00 },
	{ 0x112c8b, 0xbf, 0x80 },
	{ 0x112c8a, 0xff, 0xf0 }, { AUD_REG_DELAY, 0, 1 }, { 0x112c8a, 0x60, 0x00 },
	{ 0x112c5f, 0xff, 0xc0 },
	{ 0x112c5e, 0xff, 0xf0 }, { AUD_REG_DELAY, 0, 1 }, { 0x112c5e, 0x60, 0x00 },
	{ 0x112c5e, 0x90, 0x90 },
	{ 0x112cee, 0xff, 0x03 }, { 0x112cef, 0xff, 0x03 },
	{ 0x112cec, 0xff, 0x00 }, { 0x112ced, 0xff, 0x18 },
	{ 0x112c94, 0x01, 0x01 }, { 0x112c95, 0x01, 0x01 },
	{ 0x112c96, 0x01, 0x01 }, { 0x112c97, 0x01, 0x01 },
	{ 0x112c98, 0x01, 0x01 }, { 0x112c99, 0x01, 0x01 },
	{ 0x112c9a, 0x01, 0x01 }, { 0x112c9b, 0x01, 0x01 },
	{ 0x112aa2, 0xe0, 0x80 },
	{ 0x112a44, 0xff, 0x00 }, { 0x112a45, 0xff, 0x80 },
	{ 0x112ac4, 0xff, 0x00 }, { 0x112ac5, 0xff, 0x80 },
	{ 0x112a21, 0x04, 0x00 }, { 0x112aa1, 0x04, 0x00 },
	{ 0x163d03, 0x60, 0x20 }, { 0x163d07, 0x60, 0x20 },
	{ 0x112940, 0x20, 0x00 },
	{ 0x163e06, 0x0f, 0x0f }, { 0x163e07, 0x0f, 0x0f },
	{ 0x112f68, 0xff, 0xff }, { 0x112f69, 0xff, 0xff },
	{ 0x112f66, 0xff, 0x00 }, { 0x112f67, 0xff, 0x00 },
	{ 0x112f64, 0xff, 0x00 }, { 0x112f65, 0xff, 0x04 },
	{ 0x112f62, 0xff, 0x08 }, { 0x112f63, 0xff, 0x20 },
	{ 0x112f60, 0xff, 0x15 }, { 0x112f61, 0xff, 0x80 },
	{ 0x112f88, 0xff, 0xff }, { 0x112f89, 0xff, 0xff },
	{ 0x112f86, 0xff, 0x00 }, { 0x112f87, 0xff, 0x00 },
	{ 0x112f84, 0xff, 0x00 }, { 0x112f85, 0xff, 0x04 },
	{ 0x112f82, 0xff, 0x08 }, { 0x112f83, 0xff, 0x20 },
	{ 0x112f80, 0xff, 0x15 }, { 0x112f81, 0xff, 0x80 },
	{ 0x163d88, 0xff, 0xff }, { 0x163d89, 0xff, 0xff },
	{ 0x163d86, 0xff, 0x00 }, { 0x163d87, 0xff, 0x00 },
	{ 0x163d84, 0xff, 0x00 }, { 0x163d85, 0xff, 0x04 },
	{ 0x163d82, 0xff, 0x08 }, { 0x163d83, 0xff, 0x20 },
	{ 0x163d80, 0xff, 0x15 }, { 0x163d81, 0xff, 0x80 },
	{ 0x163da8, 0xff, 0xff }, { 0x163da9, 0xff, 0xff },
	{ 0x163da6, 0xff, 0x00 }, { 0x163da7, 0xff, 0x00 },
	{ 0x163da4, 0xff, 0x00 }, { 0x163da5, 0xff, 0x04 },
	{ 0x163da2, 0xff, 0x08 }, { 0x163da3, 0xff, 0x20 },
	{ 0x163da0, 0xff, 0x15 }, { 0x163da1, 0xff, 0x80 },
	{ 0x163e28, 0xff, 0xff }, { 0x163e29, 0xff, 0xff },
	{ 0x163e26, 0xff, 0x00 }, { 0x163e27, 0xff, 0x00 },
	{ 0x163e24, 0xff, 0x00 }, { 0x163e25, 0xff, 0x04 },
	{ 0x163e22, 0xff, 0x08 }, { 0x163e23, 0xff, 0x20 },
	{ 0x163e20, 0xff, 0x15 }, { 0x163e21, 0xff, 0x80 },
	{ 0x112a58, 0x02, 0x00 }, { 0x112ad8, 0x02, 0x00 },
	{ 0x112d01, 0xff, 0x0c }, { 0x112d03, 0xff, 0x0c },
	{ 0x112d05, 0xff, 0x0c }, { 0x112d07, 0xff, 0x0c },
	{ 0x112d09, 0xff, 0x0c }, { 0x112d0b, 0xff, 0x0c },
	{ 0x112d0f, 0xff, 0x0c },
	{ 0x112d20, 0x80, 0x00 }, { 0x112d21, 0xff, 0xc8 },
	{ 0x112d22, 0x3f, 0x3f }, { 0x112d23, 0x01, 0x01 },
	{ 0x112d31, 0x02, 0x00 },
	{ 0x112b42, 0xff, 0x00 },
	{ 0x112d50, 0xff, 0xff }, { 0x112d51, 0xff, 0xff },
	{ 0x112d52, 0xff, 0xff }, { 0x112d53, 0xff, 0xff },
	{ 0x112d54, 0xff, 0x45 }, { 0x112d55, 0xff, 0x05 },
	{ 0x112d5d, 0xff, 0x0c },
	{ 0x112d8e, 0xff, 0x00 }, { 0x112d8f, 0xff, 0x00 },
	{ 0x112dc0, 0xff, 0xb5 }, { 0x112dc1, 0xff, 0x00 },
	{ 0x112c58, 0x04, 0x04 },
	{ 0x112c60, 0xff, 0x80 }, { 0x112c61, 0xff, 0x80 },
	{ 0x112c62, 0xff, 0x80 }, { 0x112c63, 0xff, 0x87 },
	{ 0x112c64, 0xff, 0x80 }, { 0x112c65, 0xff, 0x80 },
	{ 0x112c66, 0xff, 0x80 }, { 0x112c67, 0xff, 0x8f },
	{ 0x112c68, 0xff, 0x80 }, { 0x112c69, 0xff, 0x83 },
	{ 0x112c6a, 0xff, 0x80 }, { 0x112c6b, 0xff, 0x87 },
	{ 0x112a20, 0x40, 0x40 }, { AUD_REG_DELAY, 0, 1 }, { 0x112a20, 0x40, 0x00 },
};

static void adec_init_r2_shm(u8 *base)
{
	static const struct {
		u16 off;
		u32 val;
	} shm_init[] = {
		{ 496, 9000 }, { 500, 6750 }, { 504, 6750 },
		{ 524, 0x11940000 }, { 528, 96 }, { 532, 96 },
		{ 540, 1 }, { 548, 4608 }, { 564, 1 },
		{ 568, 100 }, { 572, 100 }, { 580, 0x7fffffff },
		{ 996, 0x7fffffff }, { 1024, 8192 }, { 1032, 19200 },
		{ 1048, SHM_VALID_MAGIC }, { 1104, 256 }, { 1108, 256 },
		{ 1112, 50 }, { 1120, 2 },
	};
	unsigned int it, i;

	for (it = 0; it < 2; it++) {
		u8 *blk = base + ADEC_R2_SHM_OFF + 0x290 * (it + 1);

		for (i = 0; i < ARRAY_SIZE(shm_init); i++)
			*(__le32 *)(blk + shm_init[i].off) =
				cpu_to_le32(shm_init[i].val);
	}
}

static int adec_ensure_dsp_ready(struct mso9385_adec *adec)
{
	const struct firmware *fw;
	u32 r2_miu, se_miu;
	unsigned int i;
	bool ready = false;
	int ret;

	mutex_lock(&adec->hw_lock);

	/* Attach without resetting if GOP ALSA already booted Audio R2/SE-DSP */
	if ((aud_rb(adec, 0x112eae) == 0xe3 || aud_rb(adec, 0x112eae) == 0xf2) &&
	    shm_r32(adec, SHM_DEC0_VALID_MAGIC_OFF) == SHM_VALID_MAGIC) {
		adec->dsp_ready = true;
		mutex_unlock(&adec->hw_lock);
		return 0;
	}

	ret = request_firmware(&fw, ADEC_FW_NAME, adec->dev);
	if (ret) {
		dev_err(adec->dev, "failed to load %s (%d)\n", ADEC_FW_NAME, ret);
		mutex_unlock(&adec->hw_lock);
		return ret;
	}

	if (fw->size <= ADEC_R2_CODE2_OFF || fw->size > ADEC_SE_DSP_OFF) {
		dev_err(adec->dev, "invalid %s size %zu\n", ADEC_FW_NAME, fw->size);
		release_firmware(fw);
		mutex_unlock(&adec->hw_lock);
		return -EINVAL;
	}

	for (i = 0; i < ARRAY_SIZE(adec_aud_init_seq); i++) {
		if (adec_aud_init_seq[i].reg == AUD_REG_DELAY)
			msleep(adec_aud_init_seq[i].val);
		else
			aud_wb(adec, adec_aud_init_seq[i].reg,
			       adec_aud_init_seq[i].mask,
			       adec_aud_init_seq[i].val);
	}

	r2_miu = (u32)adec->dsp_miu;
	se_miu = r2_miu + ADEC_SE_DSP_OFF;

	aud_wb(adec, 0x112b41, 0x01, 0x00);
	aud_w16(adec, 0x112a20, 0x0001, 0x0000);
	aud_w16(adec, 0x112ddc, 0xff00, 0x0000);
	aud_w16(adec, 0x112aa0, 0x04ff, 0x0400);

	aud_wb(adec, 0x112a23, 0xff, (se_miu >> 4) & 0xff);
	aud_w16(adec, 0x112a24, 0xffff, (se_miu >> 12) & 0xffff);
	aud_w16(adec, 0x112a48, 0xffff, (se_miu >> 28) & 0xffff);
	aud_wb(adec, 0x112aa3, 0xff, (se_miu >> 4) & 0xff);
	aud_w16(adec, 0x112aa4, 0xffff, (se_miu >> 12) & 0xffff);
	aud_w16(adec, 0x112ac8, 0xffff, (se_miu >> 28) & 0xffff);
	aud_w16(adec, 0x112aa0, 0xffff, 0x0400);

	aud_w16(adec, 0x112a2a, 0x00ff, 0x0002);
	aud_w16(adec, 0x112a26, 0xffff, 0x0210);
	aud_w16(adec, 0x112a28, 0xff00, 0x1f00);
	aud_w16(adec, 0x112a2a, 0x00ff, 0x0003);
	aud_w16(adec, 0x112a26, 0xffff, 0x0230);
	aud_w16(adec, 0x112a28, 0xff00, 0x1f00);
	aud_w16(adec, 0x112aaa, 0x00ff, 0x0002);
	aud_w16(adec, 0x112aa6, 0xffff, 0x0250);
	aud_w16(adec, 0x112aa8, 0xff00, 0x1f00);
	aud_w16(adec, 0x112aaa, 0x00ff, 0x0003);
	aud_w16(adec, 0x112aa6, 0xffff, 0x0270);
	aud_w16(adec, 0x112aa8, 0xff00, 0x1f00);

	aud_w16(adec, 0x112a90, 0xffff, (se_miu >> 12) & 0xffff);
	aud_wb(adec, 0x112ac0, 0x0f, (se_miu >> 28) & 0x0f);

	aud_w16(adec, 0x112a20, 0x0040, 0x0040);
	aud_w16(adec, 0x112a20, 0x0080, 0x0080);
	aud_w16(adec, 0x112a20, 0x0080, 0x0000);
	aud_w16(adec, 0x112a20, 0x0040, 0x0000);

	aud_w16(adec, 0x112aa0, 0x0040, 0x0040);
	aud_w16(adec, 0x112aa0, 0x0080, 0x0080);
	msleep(1);
	aud_w16(adec, 0x112aa0, 0x0080, 0x0000);
	aud_w16(adec, 0x112aa0, 0x0040, 0x0000);

	aud_wb(adec, 0x112cb2, 0x01, 0x00);
	aud_wb(adec, 0x112980, 0xff, 0x00);

	aud_w16(adec, 0x112982, 0xffff, r2_miu & 0xffff);
	aud_w16(adec, 0x112984, 0xffff, (r2_miu >> 16) & 0xffff);
	aud_w16(adec, 0x112986, 0xffff, r2_miu & 0xffff);
	aud_w16(adec, 0x112988, 0xffff, (r2_miu >> 16) & 0xffff);
	aud_w16(adec, 0x11299a, 0xffff, 0x0000);
	aud_w16(adec, 0x11299c, 0xffff, 0xffff);
	aud_w16(adec, 0x11299e, 0xffff, 0x0000);
	aud_w16(adec, 0x1129a0, 0xffff, 0xffff);
	aud_w16(adec, 0x1129aa, 0xffff, 0x9000);
	aud_w16(adec, 0x1129ac, 0xffff, 0xb000);
	aud_w16(adec, 0x1129b0, 0xffff, 0x0017);
	aud_w16(adec, 0x1129d6, 0xffff, 0x7000);

	aud_wb(adec, 0x112a80, 0xff, 0x83);
	aud_wb(adec, 0x112980, 0xff, 0x00);
	aud_w16(adec, 0x112e9c, 0xffff, 0x0000);
	aud_w16(adec, 0x112ddc, 0xffff, 0x0000);
	msleep(1);
	aud_w16(adec, 0x163c44, 0xffff, 0x3213);
	aud_wb(adec, 0x112e89, 0x01, 0x00);

	memcpy(adec->dsp_va, fw->data, ADEC_R2_SHM_OFF);
	memset((u8 *)adec->dsp_va + ADEC_R2_SHM_OFF, 0,
	       ADEC_SE_DSP_OFF - ADEC_R2_SHM_OFF);
	adec_init_r2_shm(adec->dsp_va);
	memcpy((u8 *)adec->dsp_va + ADEC_R2_CODE2_OFF,
	       fw->data + ADEC_R2_CODE2_OFF,
	       fw->size - ADEC_R2_CODE2_OFF);
	release_firmware(fw);

	dma_wmb();
	mstar_flush_miu_pipe();

	aud_wb(adec, 0x112980, 0xff, 0x27);
	aud_wb(adec, 0x112940, 0xff, 0x10);
	aud_wb(adec, 0x112cb2, 0x01, 0x01);

	for (i = 0; i < 250; i++) {
		if (aud_rb(adec, 0x112eae) == 0xe3) {
			ready = true;
			break;
		}
		usleep_range(1500, 2500);
	}

	if (!ready) {
		dev_err(adec->dev,
			"Audio R2/DSP2 boot timeout (0x112eae=0x%02x MIU=0x%08x)\n",
			aud_rb(adec, 0x112eae), r2_miu);
		mutex_unlock(&adec->hw_lock);
		return -ETIMEDOUT;
	}

	aud_w16(adec, 0x112e9c, 0xffff, 0x00f3);
	aud_w16(adec, 0x112e9c, 0xffff, 0x00f3);
	aud_w16(adec, 0x112ddc, 0xff00, 0xf300);

	aud_wb(adec, 0x112c65, 0xff, 0x80);
	aud_wb(adec, 0x112c67, 0xff, 0x8f);
	aud_wb(adec, 0x112d0b, 0xff, 0x0c);
	aud_wb(adec, 0x112d0f, 0xff, 0x0c);
	aud_wb(adec, 0x112d8e, 0xff, 0x00);
	aud_wb(adec, 0x112d8f, 0xff, 0x00);
	aud_wb(adec, 0x112d54, 0xff, 0x45);
	aud_wb(adec, 0x112d55, 0xff, 0x05);

	adec->dsp_ready = true;
	dev_info(adec->dev, "Audio R2/DSP2 booted at MIU 0x%08x (%u ms)\n",
		 r2_miu, i * 2);

	mutex_unlock(&adec->hw_lock);
	return 0;
}

/* --------------------------------------------------------------------------
 * Audio R2 DEC0 Codec Selection & State Control
 * -------------------------------------------------------------------------- */

static int adec_map_codec(const struct snd_codec *codec, u8 *r2_codec)
{
	switch (codec->id) {
	case SND_AUDIOCODEC_MP3:
		*r2_codec = R2_CODEC_MPEG_MP3;
		return 0;
	case SND_AUDIOCODEC_AAC:
		*r2_codec = R2_CODEC_AAC;
		return 0;
	case SND_AUDIOCODEC_WMA:
		*r2_codec = (codec->profile == SND_AUDIOPROFILE_WMA9_PRO) ?
			    R2_CODEC_WMA_PRO : R2_CODEC_WMA;
		return 0;
	case SND_AUDIOCODEC_REAL:
		*r2_codec = R2_CODEC_RA8LBR;
		return 0;
	case SND_AUDIOCODEC_VORBIS:
		*r2_codec = R2_CODEC_VORBIS;
		return 0;
	case SND_AUDIOCODEC_FLAC:
		*r2_codec = R2_CODEC_FLAC;
		return 0;
	case SND_AUDIOCODEC_OPUS_RAW:
		*r2_codec = R2_CODEC_OPUS;
		return 0;
	case SND_AUDIOCODEC_BESPOKE:
		switch (codec->profile) {
		case MSO9385_BESPOKE_AC3:
		case MSO9385_BESPOKE_EAC3:
			*r2_codec = R2_CODEC_AC3_EAC3;
			return 0;
		case MSO9385_BESPOKE_DTS:
			*r2_codec = R2_CODEC_DTS;
			return 0;
		case MSO9385_BESPOKE_MP2:
			*r2_codec = R2_CODEC_MPEG_MP3;
			return 0;
		case MSO9385_BESPOKE_RAW:
			switch (codec->format) {
			case R2_CODEC_AC3_EAC3:
			case R2_CODEC_MPEG_MP3:
			case R2_CODEC_DTS:
			case R2_CODEC_XPCM:
			case R2_CODEC_VORBIS:
			case R2_CODEC_FLAC:
			case R2_CODEC_WMA:
			case R2_CODEC_WMA_PRO:
			case R2_CODEC_RA8LBR:
			case R2_CODEC_AAC:
			case R2_CODEC_OPUS:
				*r2_codec = (u8)codec->format;
				return 0;
			default:
				return -EINVAL;
			}
		default:
			return -EINVAL;
		}
	default:
		return -EINVAL;
	}
}

static int adec_check_codec_params(const struct snd_codec *codec, u8 r2_codec)
{
	const struct snd_dec_wma *wma = &codec->options.wma_d;
	const struct snd_dec_real *real = &codec->options.real_d;

	switch (r2_codec) {
	case R2_CODEC_WMA:
	case R2_CODEC_WMA_PRO:
		if (!codec->align || codec->align > U16_MAX ||
		    !codec->bit_rate || !codec->sample_rate || codec->sample_rate > 96000 ||
		    !codec->ch_in || codec->ch_in > (r2_codec == R2_CODEC_WMA_PRO ? 8 : 2) ||
		    wma->encoder_option > U16_MAX)
			return -EINVAL;
		if (r2_codec == R2_CODEC_WMA_PRO &&
		    (wma->bits_per_sample < 16 || wma->bits_per_sample > 24 ||
		     hweight32(wma->channel_mask) != codec->ch_in))
			return -EINVAL;
		break;
	case R2_CODEC_RA8LBR:
		if (!codec->align || codec->align > 800 ||
		    !codec->sample_rate || codec->sample_rate > U16_MAX ||
		    !codec->ch_in || codec->ch_in > 2 ||
		    (real->samples_per_channel != 256 && real->samples_per_channel != 512 &&
		     real->samples_per_channel != 1024) ||
		    !real->num_regions || real->num_regions > 51 ||
		    real->start_region > real->num_regions ||
		    (real->quant_bits && (real->quant_bits < 2 || real->quant_bits > 6)))
			return -EINVAL;
		break;
	}

	return 0;
}

static void adec_write_codec_params(struct mso9385_r2_dec *dec, const struct snd_codec *codec,
				   u8 r2_codec)
{
	const struct snd_dec_wma *wma = &codec->options.wma_d;
	const struct snd_dec_real *real = &codec->options.real_d;
	bool pro = r2_codec == R2_CODEC_WMA_PRO;

	if (r2_codec == R2_CODEC_WMA || pro) {
		/* HAL_MAD_WMA_SetASFParm: SHM params 0x33 through 0x41. */
		const u32 words[15] = {
			pro ? 3 : codec->profile == SND_AUDIOPROFILE_WMA7 ? 1 : 2,
			codec->ch_in, codec->sample_rate, codec->bit_rate / 8,
			codec->align, wma->encoder_option, 1, /* parsed by app */
			pro ? wma->bits_per_sample : 0, pro ? wma->channel_mask : 0,
		};
		__le32 *dst = dec->adec->dsp_va + ADEC_R2_SHM_OFF + SHM_DEC0_WMA_BASE +
			      dec->id * SHM_DEC1_PARAM_STRIDE;
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(words); i++)
			WRITE_ONCE(dst[i], cpu_to_le32(words[i]));
		dma_wmb();
		mstar_flush_miu_pipe();
	} else if (r2_codec == R2_CODEC_RA8LBR) {
		/* HAL_MAD_RA8_setParam, one Cook substream; frame size is in bytes. */
		adec_set_param(dec, SHM_DEC0_COOK_CODECS, 1);
		adec_set_param(dec, SHM_DEC0_COOK_SAMPLES, real->samples_per_channel);
		adec_set_param(dec, SHM_DEC0_COOK_RATE, codec->sample_rate);
		adec_set_param(dec, SHM_DEC0_COOK_CHANNELS, codec->ch_in);
		adec_set_param(dec, SHM_DEC0_COOK_REGIONS, real->num_regions);
		adec_set_param(dec, SHM_DEC0_COOK_COUPLING_START, real->start_region);
		adec_set_param(dec, SHM_DEC0_COOK_COUPLING_BITS, real->quant_bits);
		adec_set_param(dec, SHM_DEC0_COOK_FRAME_SIZE, codec->align);
	}
}

static int adec_wait_pstate(struct mso9385_r2_dec *dec, u32 target,
			    unsigned int timeout_ms)
{
	unsigned int i;

	for (i = 0; i < timeout_ms; i++) {
		if ((adec_info(dec, SHM_DEC0_PSTATE) & 0xffffff) == target)
			return 0;
		usleep_range(900, 1200);
	}
	return -ETIMEDOUT;
}

static void adec_dec_stop_hw(struct mso9385_r2_dec *dec)
{
	adec_set_param(dec, SHM_DEC0_MM_FLAGS, 0);
	/* The next START publishes the new write pointer via the mailbox. */
	aud_wb(dec->adec, REG_R2_DEC_CMD(dec->id), 0x7f, R2_CMD_STOP);
	adec_wait_pstate(dec, 0, 100);
	if (dec->uni) {
		adec_set_param(dec, SHM_DEC0_FORCE_MCH, 0);
		adec_set_param(dec, SHM_DEC0_UNI_MODE,
			       adec_param(dec, SHM_DEC0_UNI_MODE) & ~UNI_MODE_OUTPUT);
	}
	adec_es_wptr(dec, 0);
}

static void adec_route_dec0_hdmi(struct mso9385_adec *adec, bool enable)
{
	if (enable) {
		if (!adec->saved_mux_valid) {
			adec->saved_hdmitx_mux = aud_rb(adec, 0x112d54);
			adec->saved_mux_valid = true;
		}
		/* DEC0 -> SE-DSP CH5 */
		aud_wb(adec, 0x112c65, 0x9f, 0x80);
		aud_wb(adec, 0x112c60, 0x07, 0x00);
		/* SE-DSP CH5 -> HDMI-TX (PCM mode, unmuted) */
		aud_wb(adec, 0x112d54, 0x0f, 0x06);
		shm_w32(adec, SHM_DEC0_HDMI_MODE, 1);
		aud_wb(adec, 0x112d8f, 0xa0, 0x00);
		aud_wb(adec, 0x112d0f, 0x80, 0x00);
		aud_wb(adec, 0x112cb1, 0x04, 0x00);
		aud_wb(adec, 0x112c48, 0x80, 0x00);
	} else if (adec->saved_mux_valid) {
		aud_wb(adec, 0x112d54, 0xff, adec->saved_hdmitx_mux);
		adec->saved_mux_valid = false;
	}
}

/* --------------------------------------------------------------------------
 * Compress Playback Progress Worker & Ops
 * -------------------------------------------------------------------------- */

static void adec_update_consumed_locked(struct mso9385_r2_dec *dec)
{
	u32 rptr, delta;

	if (!dec->running)
		return;

	rptr = adec_es_rptr(dec);
	if (rptr >= ADEC_ES0_SIZE)
		return;

	delta = (rptr - dec->es_last_rptr) & (ADEC_ES0_SIZE - 1);
	if (delta > 0) {
		u64 max_delta = dec->copied_total - dec->consumed_total;

		if (delta > max_delta)
			delta = (u32)max_delta;
		dec->consumed_total += delta;
		dec->es_last_rptr = rptr;
	}
}

static void adec_uni_copy(u8 *dst, size_t dst_size, size_t dst_off,
			  const u8 *src, size_t src_off, size_t bytes,
			  bool project_stereo)
{
	if (project_stereo) {
		/* Slots 0/1 are the firmware's stereo pair in each 20-byte frame. */
		for (; bytes; bytes -= ADEC_UNI_MULTICH_BYTES) {
			memcpy(dst + dst_off, src + src_off, ADEC_UNI_STEREO_BYTES);
			src_off += ADEC_UNI_MULTICH_BYTES;
			if (src_off >= ADEC_UNI_SIZE)
				src_off -= ADEC_UNI_SIZE;
			dst_off += ADEC_UNI_STEREO_BYTES;
			if (dst_off == dst_size)
				dst_off = 0;
		}
		return;
	}

	while (bytes) {
		size_t chunk = min3(bytes, ADEC_UNI_SIZE - src_off, dst_size - dst_off);

		memcpy(dst + dst_off, src + src_off, chunk);
		bytes -= chunk;
		src_off += chunk;
		if (src_off == ADEC_UNI_SIZE)
			src_off = 0;
		dst_off += chunk;
		if (dst_off == dst_size)
			dst_off = 0;
	}
}

/* The producer holds each tagged PCM batch until its byte-count ACK. */
static void adec_uni_poll(struct mso9385_r2_dec *dec)
{
	struct snd_pcm_substream *substream = NULL;
	struct snd_pcm_runtime *runtime;
	struct mso9385_adec *adec = dec->adec;
	const u8 *base = adec->dsp_va + (dec->id ? ADEC_UNI1_OFF : ADEC_UNI0_OFF);
	snd_pcm_uframes_t appl, frames, pos, used;
	size_t src_stride;
	unsigned long flags;
	u32 off, bytes, slots;
	u16 tag;
	bool project_stereo;
	bool elapsed = false;
	bool xrun = false;

	spin_lock_irqsave(&dec->es_lock, flags);
	if (!dec->running || dec->paused)
		goto out_unlock;

	tag = adec_info(dec, SHM_DEC0_UNI_TAG);
	if (tag == dec->uni_tag)
		goto out_unlock;
	off = adec_info(dec, SHM_DEC0_UNI_OFF);
	bytes = adec_info(dec, SHM_DEC0_UNI_BYTES);
	if (tag != (u16)adec_info(dec, SHM_DEC0_UNI_TAG))
		goto out_unlock;
	if (off >= ADEC_UNI_SIZE || bytes > ADEC_UNI_SIZE)
		goto out_unlock;

	if (!bytes || !dec->uni_running)
		goto consume;

	substream = dec->uni_substream;
	if (!substream)
		goto consume;
	runtime = substream->runtime;
	slots = adec_info(dec, SHM_DEC0_UNI_CHANNELS);
	project_stereo = slots == ADEC_UNI_MULTICH && runtime->channels == ADEC_UNI_STEREO;
	src_stride = slots * sizeof(__le16);
	if ((slots != ADEC_UNI_STEREO && slots != ADEC_UNI_MULTICH) ||
	    runtime->rate != adec_info(dec, SHM_DEC0_SAMPLE_RATE) ||
	    (runtime->channels != slots && !project_stereo) ||
	    bytes % src_stride || (project_stereo && off % ADEC_UNI_STEREO_BYTES)) {
		xrun = true;
		goto consume;
	}
	frames = bytes / src_stride;
	if (frames >= runtime->buffer_size) {
		xrun = true;
		goto consume;
	}

	appl = READ_ONCE(runtime->control->appl_ptr);
	used = dec->uni_hw_ptr >= appl ? dec->uni_hw_ptr - appl :
		runtime->boundary - (appl - dec->uni_hw_ptr);
	/* Backpressure: don't ACK a batch we cannot copy without overwriting. */
	if (used > runtime->buffer_size - frames)
		goto out_unlock;

	pos = dec->uni_hw_ptr % runtime->buffer_size;
	dma_rmb();
	adec_uni_copy(runtime->dma_area, frames_to_bytes(runtime, runtime->buffer_size),
		      frames_to_bytes(runtime, pos), base, off, bytes, project_stereo);
	dec->uni_hw_ptr += frames;
	if (dec->uni_hw_ptr >= runtime->boundary)
		dec->uni_hw_ptr -= runtime->boundary;
	elapsed = frames >= runtime->period_size - pos % runtime->period_size;

consume:
	dec->uni_tag = tag;
	spin_unlock_irqrestore(&dec->es_lock, flags);
	if (adec_r2_mbox_set(adec, R2_MBOX_CMD_UNI_ACK, dec->id, bytes >> 16, bytes))
		xrun = true;
	if (substream && (xrun || elapsed)) {
		bool notify;

		/* sync_stop waits for this callback before ALSA frees the runtime. */
		snd_pcm_stream_lock_irqsave(substream, flags);
		spin_lock(&dec->es_lock);
		notify = dec->uni_running;
		spin_unlock(&dec->es_lock);
		if (notify && snd_pcm_running(substream)) {
			if (xrun)
				snd_pcm_stop(substream, SNDRV_PCM_STATE_XRUN);
			else
				snd_pcm_period_elapsed_under_stream_lock(substream);
		}
		snd_pcm_stream_unlock_irqrestore(substream, flags);
	}
	return;

out_unlock:
	spin_unlock_irqrestore(&dec->es_lock, flags);
}

static void adec_poll_work(struct work_struct *work)
{
	struct mso9385_r2_dec *dec = container_of(work, struct mso9385_r2_dec,
						 poll_work.work);
	struct snd_compr_stream *stream;
	unsigned long flags;
	u64 prev_consumed, cur_consumed;
	u32 fcnt, es_lvl;
	bool notify_frag = false;
	bool notify_drain = false;
	bool reschedule;

	if (dec->uni)
		adec_uni_poll(dec);

	spin_lock_irqsave(&dec->es_lock, flags);
	stream = dec->cstream;
	if (!stream || !dec->running) {
		spin_unlock_irqrestore(&dec->es_lock, flags);
		return;
	}

	prev_consumed = dec->consumed_total;
	adec_update_consumed_locked(dec);
	cur_consumed = dec->consumed_total;
	fcnt = adec_info(dec, SHM_DEC0_FRAME_CNT);
	es_lvl = adec_es_level(dec);

	if (cur_consumed > prev_consumed) {
		notify_frag = true;
		dec->idle_polls = 0;
	} else if (fcnt != dec->last_frame_cnt) {
		dec->last_frame_cnt = fcnt;
		dec->idle_polls = 0;
	} else if (dec->draining && !dec->paused) {
		u32 rptr = adec_es_rptr(dec);

		dec->idle_polls++;
		/*
		 * Wait for R2 to finish decoding queued ES0 frames and flush
		 * its internal PCM FIFO to SE-DSP/HDMI (~500ms after last
		 * frame advance when ES0 is empty, or ~1000ms hard idle cap).
		 */
		if ((es_lvl == 0 && rptr == dec->es_wptr && dec->idle_polls >= 50) ||
		    dec->idle_polls >= 100) {
			dec->consumed_total = dec->copied_total;
			dec->draining = false;
			dec->running = false;
			notify_drain = true;
		}
	}

	reschedule = dec->running;
	spin_unlock_irqrestore(&dec->es_lock, flags);

	if (notify_frag)
		snd_compr_fragment_elapsed(stream);
	if (notify_drain)
		snd_compr_drain_notify(stream);
	if (reschedule)
		schedule_delayed_work(&dec->poll_work, msecs_to_jiffies(10));
}

static int adec_compr_open(struct snd_compr_stream *stream)
{
	struct mso9385_r2_dec *dec = stream->device->private_data;
	int ret;

	if (stream->direction != SND_COMPRESS_PLAYBACK)
		return -EINVAL;

	if (dec->cstream)
		return -EBUSY;

	ret = adec_ensure_dsp_ready(dec->adec);
	if (ret)
		return ret;

	dec->cstream = stream;
	dec->running = false;
	dec->paused = false;
	dec->draining = false;
	return 0;
}

static int adec_compr_free(struct snd_compr_stream *stream)
{
	struct mso9385_r2_dec *dec = stream->device->private_data;
	unsigned long flags;

	mutex_lock(&dec->compr.lock);

	spin_lock_irqsave(&dec->es_lock, flags);
	dec->running = false;
	dec->draining = false;
	dec->paused = false;
	spin_unlock_irqrestore(&dec->es_lock, flags);

	cancel_delayed_work_sync(&dec->poll_work);
	adec_dec_stop_hw(dec);
	if (!dec->id && !dec->uni)
		adec_route_dec0_hdmi(dec->adec, false);
	dec->cstream = NULL;
	mutex_unlock(&dec->compr.lock);
	return 0;
}

static int adec_compr_set_params(struct snd_compr_stream *stream,
				 struct snd_compr_params *params)
{
	struct mso9385_r2_dec *dec = stream->device->private_data;
	struct mso9385_adec *adec = dec->adec;
	struct snd_compr_runtime *runtime = stream->runtime;
	u8 r2_codec;
	unsigned long flags;
	int ret;

	ret = adec_map_codec(&params->codec, &r2_codec);
	if (ret)
		return ret;
	if (dec->uni) {
		if (r2_codec == R2_CODEC_AC3_EAC3 || r2_codec == R2_CODEC_DTS)
			return -EINVAL;
		if (params->codec.ch_out != ADEC_UNI_STEREO &&
		    params->codec.ch_out != ADEC_UNI_MULTICH)
			return -EINVAL;
	}
	ret = adec_check_codec_params(&params->codec, r2_codec);
	if (ret)
		return ret;

	if (params->buffer.fragment_size < 1024 ||
	    params->buffer.fragment_size > 32768 ||
	    params->buffer.fragments < 2 ||
	    (u64)params->buffer.fragment_size * params->buffer.fragments > ADEC_ES0_USABLE)
		return -EINVAL;

	cancel_delayed_work_sync(&dec->poll_work);
	adec_dec_stop_hw(dec);

	dec->codec = params->codec;
	runtime->fragment_size = params->buffer.fragment_size;
	runtime->fragments = params->buffer.fragments;
	runtime->buffer_size = (u64)runtime->fragment_size * runtime->fragments;

	/* Set decoder output volume to 0 dB (unmuted) */
	adec_set_param(dec, SHM_DEC0_MAIN_VOL, 0x00);
	adec_write_codec_params(dec, &params->codec, r2_codec);

	/* HAL_AUDIO_ADEC3_Apply_Setting selects ES2 for a file source. */
	if (dec->id)
		shm_w32(adec, SHM_DEC1_ES_SELECT, DEC1_ES2_FILE);

	/* Select MM/file source type (0x51) + MM2 ES start (0x14). */
	adec_set_param(dec, SHM_DEC0_CTRL_FLAGS,
		       adec_param(dec, SHM_DEC0_CTRL_FLAGS) |
		       SHM_CTRL_MM_SRC | SHM_CTRL_MM_START);

	/* Select codec & side-effect registers (HAL_AUDIO_SetSystem2) */
	if (r2_codec == R2_CODEC_DTS) {
		aud_wb(adec, 0x112d8e, 0x08, 0x00);
		msleep(1);
		aud_wb(adec, 0x112e8c, 0xff, 0x00);
	} else if (r2_codec == R2_CODEC_AC3_EAC3) {
		aud_wb(adec, 0x112e8c, 0xff, 0x00);
		/* Standard AC3P init defaults from mik.ko (SetAC3PInfo 5/9/14) */
		shm_w32(adec, SHM_DEC0_AC3P_DRC, 1);
		shm_w32(adec, SHM_DEC0_AC3P_P9, 1);
		shm_w32(adec, SHM_DEC0_AC3P_P14, 1);
		aud_wb(adec, 0x112d8f, 0x40, 0x40);
		aud_wb(adec, 0x112d99, 0x80, 0x80);
	}
	aud_wb(adec, REG_R2_DEC_CODEC(dec->id), 0xff, r2_codec);

	/* Enable FREE_RUN so MM playback does not stall waiting on DTV STC */
	aud_wb(dec->adec, REG_R2_DEC_CMD(dec->id), R2_CMD_FREERUN_BIT, R2_CMD_FREERUN_BIT);

	if (!dec->id && !dec->uni)
		adec_route_dec0_hdmi(adec, true);

	spin_lock_irqsave(&dec->es_lock, flags);
	dec->es_wptr = 0;
	dec->es_last_rptr = 0;
	dec->copied_total = 0;
	dec->consumed_total = 0;
	dec->last_frame_cnt = 0;
	dec->idle_polls = 0;
	dec->running = false;
	dec->paused = false;
	dec->draining = false;
	spin_unlock_irqrestore(&dec->es_lock, flags);

	return 0;
}

static int adec_compr_get_params(struct snd_compr_stream *stream,
				 struct snd_codec *params)
{
	struct mso9385_r2_dec *dec = stream->device->private_data;
	u32 sr = adec_info(dec, SHM_DEC0_SAMPLE_RATE);
	u32 br = adec_info(dec, SHM_DEC0_BIT_RATE);

	*params = dec->codec;
	if (sr)
		params->sample_rate = sr;
	if (br)
		params->bit_rate = br;
	return 0;
}

static int adec_compr_copy(struct snd_compr_stream *stream,
			   char __user *buf, size_t count)
{
	struct mso9385_r2_dec *dec = stream->device->private_data;
	u8 *es = adec_es_buf(dec);
	size_t remaining = count;
	size_t done = 0;
	u32 wptr;
	unsigned long flags;
	bool running;

	if (!count)
		return 0;

	spin_lock_irqsave(&dec->es_lock, flags);
	wptr = dec->es_wptr;
	spin_unlock_irqrestore(&dec->es_lock, flags);

	while (remaining > 0) {
		size_t chunk = min_t(size_t, remaining, ADEC_ES_COPY_SIZE);
		size_t first = min_t(size_t, chunk, ADEC_ES0_SIZE - wptr);

		if (copy_from_user(dec->bounce, buf + done, chunk))
			return -EFAULT;

		memcpy(es + wptr, dec->bounce, first);
		if (chunk > first)
			memcpy(es, dec->bounce + first, chunk - first);

		wptr = (wptr + chunk) & (ADEC_ES0_SIZE - 1);
		done += chunk;
		remaining -= chunk;
	}

	dma_wmb();
	mstar_flush_miu_pipe();

	spin_lock_irqsave(&dec->es_lock, flags);
	dec->es_wptr = wptr;
	dec->copied_total += done;
	running = dec->running;
	spin_unlock_irqrestore(&dec->es_lock, flags);

	adec_es_wptr(dec, wptr);
	if (running)
		adec_r2_mbox_set(dec->adec, R2_MBOX_CMD_ES_WPTR, dec->id, 0, 0);

	return (int)done;
}

static void adec_push_eos_zeros(struct mso9385_r2_dec *dec)
{
	u8 *es = adec_es_buf(dec);
	u32 thresh, pad, free_bytes, wptr, first, es_lvl;
	unsigned long flags;

	/*
	 * Match MStar _MI_AUDIO_EndOfStream: pad ES0 with zeros up to the
	 * codec's MM request threshold (SHM[0x0fc], e.g. 512..16384 bytes)
	 * so Audio R2 flushes its last queued frame(s) out of the parser.
	 */
	thresh = adec_info(dec, SHM_DEC0_MM_THRESH);
	pad = clamp_t(u32, thresh, 512, 16384);
	es_lvl = adec_es_level(dec);
	if (es_lvl >= ADEC_ES0_SIZE - 512)
		return;
	free_bytes = ADEC_ES0_SIZE - 512 - es_lvl;
	pad = min(pad, free_bytes);
	if (!pad)
		return;

	spin_lock_irqsave(&dec->es_lock, flags);
	wptr = dec->es_wptr;
	spin_unlock_irqrestore(&dec->es_lock, flags);

	first = min(pad, ADEC_ES0_SIZE - wptr);
	memset(es + wptr, 0, first);
	if (pad > first)
		memset(es, 0, pad - first);

	dma_wmb();
	mstar_flush_miu_pipe();

	wptr = (wptr + pad) & (ADEC_ES0_SIZE - 1);
	spin_lock_irqsave(&dec->es_lock, flags);
	dec->es_wptr = wptr;
	spin_unlock_irqrestore(&dec->es_lock, flags);

	adec_es_wptr(dec, wptr);
	adec_r2_mbox_set(dec->adec, R2_MBOX_CMD_ES_WPTR, dec->id, 0, 0);
}

static int adec_compr_trigger(struct snd_compr_stream *stream, int cmd)
{
	struct mso9385_r2_dec *dec = stream->device->private_data;
	unsigned long flags;
	int ret = 0;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
		if (dec->uni) {
			dec->uni_tag = adec_info(dec, SHM_DEC0_UNI_TAG);
			adec_set_param(dec, SHM_DEC0_UNI_FRAMES, 2);
			adec_set_param(dec, SHM_DEC0_FORCE_MCH,
				       dec->codec.ch_out == ADEC_UNI_MULTICH);
			adec_set_param(dec, SHM_DEC0_UNI_MODE,
				       adec_param(dec, SHM_DEC0_UNI_MODE) | UNI_MODE_OUTPUT);
		}

		spin_lock_irqsave(&dec->es_lock, flags);
		dec->es_last_rptr = 0;
		dec->consumed_total = 0;
		dec->last_frame_cnt = adec_info(dec, SHM_DEC0_FRAME_CNT);
		dec->idle_polls = 0;
		dec->running = true;
		dec->paused = false;
		dec->draining = false;
		spin_unlock_irqrestore(&dec->es_lock, flags);

		aud_wb(dec->adec, REG_R2_DEC_CMD(dec->id), 0x7f,
		       dec->uni ? R2_CMD_PLAY_UNI : R2_CMD_PLAY_MM2);
		ret = adec_wait_pstate(dec, 2, 100);
		if (ret) {
			dev_warn(dec->adec->dev,
				 "DEC%u START wait pState=2 timed out (pState=0x%x)\n", dec->id,
				 adec_info(dec, SHM_DEC0_PSTATE));
			spin_lock_irqsave(&dec->es_lock, flags);
			dec->running = false;
			spin_unlock_irqrestore(&dec->es_lock, flags);
			adec_dec_stop_hw(dec);
			return ret;
		}
		/* Publish prefilled ES after switching firmware to playback. */
		if (dec->es_wptr) {
			adec_es_wptr(dec, dec->es_wptr);
			adec_r2_mbox_set(dec->adec, R2_MBOX_CMD_ES_WPTR, dec->id, 0, 0);
		}
		schedule_delayed_work(&dec->poll_work, msecs_to_jiffies(10));
		return 0;

	case SNDRV_PCM_TRIGGER_STOP:
		spin_lock_irqsave(&dec->es_lock, flags);
		dec->running = false;
		dec->paused = false;
		dec->draining = false;
		spin_unlock_irqrestore(&dec->es_lock, flags);

		cancel_delayed_work_sync(&dec->poll_work);
		adec_dec_stop_hw(dec);
		return 0;

	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		spin_lock_irqsave(&dec->es_lock, flags);
		dec->paused = true;
		spin_unlock_irqrestore(&dec->es_lock, flags);

		aud_wb(dec->adec, REG_R2_DEC_CMD(dec->id), R2_CMD_PAUSE_BIT, R2_CMD_PAUSE_BIT);
		adec_wait_pstate(dec, 1, 100);
		return 0;

	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		aud_wb(dec->adec, REG_R2_DEC_CMD(dec->id), 0x7f,
		       dec->uni ? R2_CMD_PLAY_UNI : R2_CMD_PLAY_MM2);
		adec_wait_pstate(dec, 2, 100);

		spin_lock_irqsave(&dec->es_lock, flags);
		dec->paused = false;
		spin_unlock_irqrestore(&dec->es_lock, flags);
		return 0;

	case SND_COMPR_TRIGGER_DRAIN:
		spin_lock_irqsave(&dec->es_lock, flags);
		dec->draining = true;
		dec->idle_polls = 0;
		if (!dec->running) {
			/* Stream never started before drain: complete immediately */
			dec->consumed_total = dec->copied_total;
			spin_unlock_irqrestore(&dec->es_lock, flags);
			snd_compr_drain_notify(stream);
			return 0;
		}
		spin_unlock_irqrestore(&dec->es_lock, flags);
		adec_push_eos_zeros(dec);
		mod_delayed_work(system_wq, &dec->poll_work, msecs_to_jiffies(10));
		return 0;

	default:
		return -EINVAL;
	}
}

static int adec_compr_pointer(struct snd_compr_stream *stream,
			      struct snd_compr_tstamp64 *tstamp)
{
	struct mso9385_r2_dec *dec = stream->device->private_data;
	unsigned long flags;
	u32 sr, fcnt;

	spin_lock_irqsave(&dec->es_lock, flags);
	adec_update_consumed_locked(dec);
	tstamp->copied_total = dec->consumed_total;
	spin_unlock_irqrestore(&dec->es_lock, flags);

	sr = adec_info(dec, SHM_DEC0_SAMPLE_RATE);
	fcnt = adec_info(dec, SHM_DEC0_FRAME_CNT);
	tstamp->sampling_rate = sr ? sr : (dec->codec.sample_rate ? dec->codec.sample_rate : 48000);
	tstamp->pcm_frames = fcnt;
	tstamp->pcm_io_frames = fcnt;
	return 0;
}

static int adec_compr_get_caps(struct snd_compr_stream *stream,
			       struct snd_compr_caps *caps)
{
	struct mso9385_r2_dec *dec = stream->device->private_data;

	memset(caps, 0, sizeof(*caps));
	caps->direction = SND_COMPRESS_PLAYBACK;
	caps->min_fragment_size = 1024;
	caps->max_fragment_size = 32768;
	caps->min_fragments = 2;
	caps->max_fragments = 30;
	caps->num_codecs = dec->id ? 7 : 8;
	caps->codecs[0] = SND_AUDIOCODEC_MP3;
	caps->codecs[1] = SND_AUDIOCODEC_AAC;
	caps->codecs[2] = SND_AUDIOCODEC_WMA;
	caps->codecs[3] = SND_AUDIOCODEC_REAL;
	caps->codecs[4] = SND_AUDIOCODEC_VORBIS;
	caps->codecs[5] = SND_AUDIOCODEC_FLAC;
	caps->codecs[6] = SND_AUDIOCODEC_OPUS_RAW;
	if (!dec->id)
		caps->codecs[7] = SND_AUDIOCODEC_BESPOKE;
	return 0;
}

static int adec_compr_get_codec_caps(struct snd_compr_stream *stream,
				     struct snd_compr_codec_caps *codec)
{
	static const u32 rates[] = {
		8000, 11025, 12000, 16000, 22050, 24000,
		32000, 44100, 48000, 88200, 96000, 192000,
	};
	struct snd_codec_desc *d = &codec->descriptor[0];

	memset(d, 0, sizeof(*d));
	codec->num_descriptors = 1;
	d->max_ch = 8;
	d->num_sample_rates = ARRAY_SIZE(rates);
	memcpy(d->sample_rates, rates, sizeof(rates));
	d->bit_rate[0] = 32000;
	d->bit_rate[1] = 6144000;
	d->num_bitrates = 2;
	d->formats = SND_AUDIOSTREAMFORMAT_RAW |
		     SND_AUDIOSTREAMFORMAT_MP4ADTS |
		     SND_AUDIOSTREAMFORMAT_MP4LOAS;
	return 0;
}

static struct snd_compr_ops adec_compr_ops = {
	.open = adec_compr_open,
	.free = adec_compr_free,
	.set_params = adec_compr_set_params,
	.get_params = adec_compr_get_params,
	.trigger = adec_compr_trigger,
	.pointer = adec_compr_pointer,
	.copy = adec_compr_copy,
	.get_caps = adec_compr_get_caps,
	.get_codec_caps = adec_compr_get_codec_caps,
};

/* --------------------------------------------------------------------------
 * SE-DSP PCM Capture0 ALSA PCM Driver (48 kHz, S16_LE, 2ch)
 * -------------------------------------------------------------------------- */

static const struct snd_pcm_hardware adec_cap_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED |
		SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = 48000,
	.rate_max = 48000,
	.channels_min = 2,
	.channels_max = 2,
	.buffer_bytes_max = 256 * 1024,
	.period_bytes_min = 1024,
	.period_bytes_max = 32768,
	.periods_min = 2,
	.periods_max = 32,
};

static void adec_cap0_stop_hw(struct mso9385_adec *adec)
{
	aud_w16(adec, REG_CAP0_SIZE, 0xffff, 0);
	aud_w16(adec, REG_CAP0_RPTR, 0xffff, 0);
}

static void adec_cap0_drain_locked(struct mso9385_adec *adec, bool *elapsed)
{
	struct snd_pcm_substream *substream = adec->cap_substream;
	struct snd_pcm_runtime *runtime;
	u8 *cap0 = (u8 *)adec->dsp_va + ADEC_CAP0_OFF;
	u32 wptr_bytes, rptr_bytes, avail;
	size_t buf_bytes, period_bytes;

	if (!adec->cap_running || !substream || !substream->runtime ||
	    !substream->runtime->dma_area)
		return;

	runtime = substream->runtime;
	buf_bytes = frames_to_bytes(runtime, runtime->buffer_size);
	period_bytes = frames_to_bytes(runtime, runtime->period_size);
	if (!buf_bytes || !period_bytes)
		return;

	rptr_bytes = adec->cap_rptr_bytes;
	wptr_bytes = ((u32)aud_r16(adec, REG_CAP0_WPTR) << 4) % ADEC_CAP0_SIZE;

	if (wptr_bytes >= rptr_bytes)
		avail = wptr_bytes - rptr_bytes;
	else
		avail = ADEC_CAP0_SIZE - rptr_bytes + wptr_bytes;

	/* Overflow protection matching HAL_AUDIO_PCM_Capture1_Read */
	if (avail > ADEC_CAP0_SIZE - 16) {
		adec_cap0_stop_hw(adec);
		adec->cap_rptr_bytes = 0;
		aud_w16(adec, REG_CAP0_SIZE, 0xffff, ADEC_CAP0_UNITS);
		return;
	}

	avail &= ~15U;
	if (!avail)
		return;

	dma_rmb();

	while (avail > 0) {
		size_t src_contig = ADEC_CAP0_SIZE - rptr_bytes;
		size_t dst_contig = buf_bytes - adec->cap_dma_pos;
		size_t chunk = min3((size_t)avail, src_contig, dst_contig);

		memcpy(runtime->dma_area + adec->cap_dma_pos,
		       cap0 + rptr_bytes, chunk);

		rptr_bytes = (rptr_bytes + chunk) % ADEC_CAP0_SIZE;
		adec->cap_dma_pos = (adec->cap_dma_pos + chunk) % buf_bytes;
		adec->cap_period_acc += chunk;
		avail -= (u32)chunk;
	}

	adec->cap_rptr_bytes = rptr_bytes;
	aud_w16(adec, REG_CAP0_RPTR, 0xffff, (u16)(rptr_bytes >> 4));

	if (adec->cap_period_acc >= period_bytes) {
		adec->cap_period_acc %= period_bytes;
		*elapsed = true;
	}
}

static enum hrtimer_restart adec_cap_timer_cb(struct hrtimer *t)
{
	struct mso9385_adec *adec = container_of(t, struct mso9385_adec,
						 cap_timer);
	struct snd_pcm_substream *substream;
	unsigned long flags;
	bool elapsed = false;
	bool running;

	spin_lock_irqsave(&adec->cap_lock, flags);
	substream = adec->cap_substream;
	adec_cap0_drain_locked(adec, &elapsed);
	running = adec->cap_running;
	spin_unlock_irqrestore(&adec->cap_lock, flags);

	if (elapsed && substream)
		snd_pcm_period_elapsed(substream);

	if (!running)
		return HRTIMER_NORESTART;

	hrtimer_forward_now(t, adec->cap_period_kt);
	return HRTIMER_RESTART;
}

static int adec_cap_open(struct snd_pcm_substream *substream)
{
	struct mso9385_adec *adec = snd_pcm_substream_chip(substream);
	int ret;

	ret = adec_ensure_dsp_ready(adec);
	if (ret)
		return ret;

	substream->runtime->hw = adec_cap_hw;
	snd_pcm_hw_constraint_step(substream->runtime, 0,
				   SNDRV_PCM_HW_PARAM_PERIOD_BYTES, 16);
	snd_pcm_hw_constraint_step(substream->runtime, 0,
				   SNDRV_PCM_HW_PARAM_BUFFER_BYTES, 16);
	adec->cap_substream = substream;
	return 0;
}

static int adec_cap_close(struct snd_pcm_substream *substream)
{
	struct mso9385_adec *adec = snd_pcm_substream_chip(substream);
	unsigned long flags;

	spin_lock_irqsave(&adec->cap_lock, flags);
	adec->cap_running = false;
	spin_unlock_irqrestore(&adec->cap_lock, flags);

	hrtimer_cancel(&adec->cap_timer);
	adec_cap0_stop_hw(adec);
	adec->cap_substream = NULL;
	return 0;
}

static int adec_cap_prepare(struct snd_pcm_substream *substream)
{
	struct mso9385_adec *adec = snd_pcm_substream_chip(substream);
	unsigned long flags;
	unsigned int i;

	hrtimer_cancel(&adec->cap_timer);

	/* Select capture source (default 1 = SE-DSP CH5 / Audio R2 DEC0) */
	aud_wb(adec, REG_CAP0_SRC_MUX, 0xff, (u8)adec->cap_src);

	/* Reset Capture0 ring and wait for SE-DSP write pointer to return to 0 */
	adec_cap0_stop_hw(adec);
	for (i = 0; i < 50; i++) {
		if (aud_r16(adec, REG_CAP0_WPTR) == 0)
			break;
		usleep_range(500, 1000);
	}

	spin_lock_irqsave(&adec->cap_lock, flags);
	adec->cap_rptr_bytes = 0;
	adec->cap_dma_pos = 0;
	adec->cap_period_acc = 0;
	adec->cap_running = false;
	adec->cap_period_kt = ns_to_ktime(5 * NSEC_PER_MSEC);
	spin_unlock_irqrestore(&adec->cap_lock, flags);

	return 0;
}

static int adec_cap_trigger(struct snd_pcm_substream *substream, int cmd)
{
	struct mso9385_adec *adec = snd_pcm_substream_chip(substream);
	unsigned long flags;

	spin_lock_irqsave(&adec->cap_lock, flags);
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		adec->cap_running = true;
		aud_w16(adec, REG_CAP0_RPTR, 0xffff, 0);
		aud_w16(adec, REG_CAP0_SIZE, 0xffff, ADEC_CAP0_UNITS);
		hrtimer_start(&adec->cap_timer, adec->cap_period_kt,
			      HRTIMER_MODE_REL);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		adec->cap_running = false;
		hrtimer_try_to_cancel(&adec->cap_timer);
		adec_cap0_stop_hw(adec);
		break;
	default:
		spin_unlock_irqrestore(&adec->cap_lock, flags);
		return -EINVAL;
	}
	spin_unlock_irqrestore(&adec->cap_lock, flags);
	return 0;
}

static int adec_cap_sync_stop(struct snd_pcm_substream *substream)
{
	struct mso9385_adec *adec = snd_pcm_substream_chip(substream);

	hrtimer_cancel(&adec->cap_timer);
	return 0;
}

static snd_pcm_uframes_t adec_cap_pointer(struct snd_pcm_substream *substream)
{
	struct mso9385_adec *adec = snd_pcm_substream_chip(substream);
	unsigned long flags;
	size_t pos;

	spin_lock_irqsave(&adec->cap_lock, flags);
	pos = adec->cap_dma_pos;
	spin_unlock_irqrestore(&adec->cap_lock, flags);

	return bytes_to_frames(substream->runtime, pos);
}

static const struct snd_pcm_ops adec_cap_ops = {
	.open = adec_cap_open,
	.close = adec_cap_close,
	.prepare = adec_cap_prepare,
	.trigger = adec_cap_trigger,
	.sync_stop = adec_cap_sync_stop,
	.pointer = adec_cap_pointer,
};

/* PCM1 exposes the decoder's native interleaved S16_LE output. */
static const struct snd_pcm_hardware adec_uni_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_MMAP_VALID | SNDRV_PCM_INFO_BATCH,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_8000_192000,
	.rate_min = 8000,
	.rate_max = 192000,
	.channels_min = ADEC_UNI_STEREO,
	.channels_max = ADEC_UNI_MULTICH,
	.buffer_bytes_max = 256 * 1024,
	.period_bytes_min = 1024,
	.period_bytes_max = 64 * 1024,
	.periods_min = 2,
	.periods_max = 32,
};

/* Audio R2 publishes a fixed ten-slot layout, not a packed 5.1/7.1 layout. */
static const unsigned int adec_uni_channels[] = { ADEC_UNI_STEREO, ADEC_UNI_MULTICH };

static const struct snd_pcm_hw_constraint_list adec_uni_channel_list = {
	.count = ARRAY_SIZE(adec_uni_channels),
	.list = adec_uni_channels,
};

static int adec_uni_open(struct snd_pcm_substream *substream)
{
	struct mso9385_r2_dec *dec = snd_pcm_substream_chip(substream);
	unsigned long flags;
	int ret;

	substream->runtime->hw = adec_uni_hw;
	ret = snd_pcm_hw_constraint_integer(substream->runtime, SNDRV_PCM_HW_PARAM_PERIODS);
	if (ret < 0)
		return ret;
	ret = snd_pcm_hw_constraint_list(substream->runtime, 0,
					 SNDRV_PCM_HW_PARAM_CHANNELS, &adec_uni_channel_list);
	if (ret)
		return ret;

	spin_lock_irqsave(&dec->es_lock, flags);
	dec->uni_substream = substream;
	spin_unlock_irqrestore(&dec->es_lock, flags);
	return 0;
}

static int adec_uni_close(struct snd_pcm_substream *substream)
{
	struct mso9385_r2_dec *dec = snd_pcm_substream_chip(substream);
	unsigned long flags;

	spin_lock_irqsave(&dec->es_lock, flags);
	dec->uni_running = false;
	dec->uni_substream = NULL;
	spin_unlock_irqrestore(&dec->es_lock, flags);
	return 0;
}

static int adec_uni_sync_stop(struct snd_pcm_substream *substream)
{
	struct mso9385_r2_dec *dec = snd_pcm_substream_chip(substream);

	/*
	 * STOP clears uni_running under es_lock. Drain any poll that already
	 * took a snapshot of uni_substream before ALSA frees the runtime.
	 * Leave decoder polling enabled so it can still ACK PCM batches.
	 */
	flush_work(&dec->poll_work.work);
	return 0;
}

static int adec_uni_prepare(struct snd_pcm_substream *substream)
{
	struct mso9385_r2_dec *dec = snd_pcm_substream_chip(substream);
	unsigned long flags;

	spin_lock_irqsave(&dec->es_lock, flags);
	dec->uni_hw_ptr = 0;
	spin_unlock_irqrestore(&dec->es_lock, flags);
	return 0;
}

static int adec_uni_trigger(struct snd_pcm_substream *substream, int cmd)
{
	struct mso9385_r2_dec *dec = snd_pcm_substream_chip(substream);
	unsigned long flags;
	bool start;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
		start = true;
		break;
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_STOP:
		start = false;
		break;
	default:
		return -EINVAL;
	}

	spin_lock_irqsave(&dec->es_lock, flags);
	if (start && (!dec->uni || dec->uni_substream != substream)) {
		spin_unlock_irqrestore(&dec->es_lock, flags);
		return -EBADFD;
	}
	dec->uni_running = start;
	spin_unlock_irqrestore(&dec->es_lock, flags);
	return 0;
}

static snd_pcm_uframes_t adec_uni_pointer(struct snd_pcm_substream *substream)
{
	struct mso9385_r2_dec *dec = snd_pcm_substream_chip(substream);
	unsigned long flags;
	snd_pcm_uframes_t pos;

	spin_lock_irqsave(&dec->es_lock, flags);
	pos = dec->uni_hw_ptr;
	spin_unlock_irqrestore(&dec->es_lock, flags);
	return pos % substream->runtime->buffer_size;
}

static const struct snd_pcm_ops adec_uni_ops = {
	.open = adec_uni_open,
	.close = adec_uni_close,
	.prepare = adec_uni_prepare,
	.trigger = adec_uni_trigger,
	.sync_stop = adec_uni_sync_stop,
	.pointer = adec_uni_pointer,
};

/* --------------------------------------------------------------------------
 * ALSA Mixer Control & Procfs Telemetry
 * -------------------------------------------------------------------------- */

static const char *const adec_cap_src_texts[] = {
	"CH5 (Audio R2 DEC0)",
	"CH6 (HDMI PCM)",
	"CH7",
	"CH8",
};

static int adec_cap_src_info(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_info *uinfo)
{
	return snd_ctl_enum_info(uinfo, 1, ARRAY_SIZE(adec_cap_src_texts),
				 adec_cap_src_texts);
}

static int adec_cap_src_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct mso9385_adec *adec = snd_kcontrol_chip(kcontrol);

	ucontrol->value.enumerated.item[0] =
		clamp_t(u32, adec->cap_src, 1, 4) - 1;
	return 0;
}

static int adec_cap_src_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct mso9385_adec *adec = snd_kcontrol_chip(kcontrol);
	u32 val = ucontrol->value.enumerated.item[0] + 1;

	if (val < 1 || val > 4)
		return -EINVAL;
	if (adec->cap_src == val)
		return 0;

	adec->cap_src = val;
	aud_wb(adec, REG_CAP0_SRC_MUX, 0xff, (u8)val);
	return 1;
}

static const struct snd_kcontrol_new adec_cap_src_ctl = {
	.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
	.name = "Capture Source",
	.info = adec_cap_src_info,
	.get = adec_cap_src_get,
	.put = adec_cap_src_put,
};

static int adec_uni_get(struct snd_kcontrol *kcontrol,
			struct snd_ctl_elem_value *ucontrol)
{
	struct mso9385_r2_dec *dec = snd_kcontrol_chip(kcontrol);

	ucontrol->value.integer.value[0] = READ_ONCE(dec->uni);
	return 0;
}

static int adec_uni_put(struct snd_kcontrol *kcontrol,
			struct snd_ctl_elem_value *ucontrol)
{
	struct mso9385_r2_dec *dec = snd_kcontrol_chip(kcontrol);
	bool enable = ucontrol->value.integer.value[0];
	unsigned long flags;
	int ret = 0;

	mutex_lock(&dec->compr.lock);
	spin_lock_irqsave(&dec->es_lock, flags);
	if (enable != dec->uni) {
		if (dec->cstream || dec->uni_running) {
			ret = -EBUSY;
		} else {
			WRITE_ONCE(dec->uni, enable);
			ret = 1;
		}
	}
	spin_unlock_irqrestore(&dec->es_lock, flags);
	mutex_unlock(&dec->compr.lock);
	return ret;
}

static const struct snd_kcontrol_new adec_dec0_uni_ctl = {
	.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
	.name = "DEC0 Native PCM Switch",
	.info = snd_ctl_boolean_mono_info,
	.get = adec_uni_get,
	.put = adec_uni_put,
};

static void adec_proc_read(struct snd_info_entry *entry,
			   struct snd_info_buffer *buf)
{
	struct mso9385_adec *adec = entry->private_data;
	struct mso9385_r2_dec *dec = &adec->dec[0];

	snd_iprintf(buf, "dsp_ready: %u (0x112eae=0x%02x magic=0x%08x)\n",
		    adec->dsp_ready, aud_rb(adec, 0x112eae),
		    shm_r32(adec, SHM_DEC0_VALID_MAGIC_OFF));
	snd_iprintf(buf, "dec0_reg_codec: 0x%02x dec0_reg_cmd: 0x%02x\n",
		    aud_rb(adec, 0x112e98), aud_rb(adec, 0x112e99));
	snd_iprintf(buf, "pState: %u codec_type: 0x%02x sample_rate: %u bit_rate: %u acmod: 0x%x\n",
		    shm_r32(adec, SHM_DEC0_PSTATE) & 0xffffff,
		    shm_r32(adec, SHM_DEC0_CODEC_TYPE),
		    shm_r32(adec, SHM_DEC0_SAMPLE_RATE),
		    shm_r32(adec, SHM_DEC0_BIT_RATE),
		    shm_r32(adec, SHM_DEC0_ACMOD));
	snd_iprintf(buf, "frame_count: %u error_count: %u\n",
		    shm_r32(adec, SHM_DEC0_FRAME_CNT),
		    shm_r32(adec, SHM_DEC0_ERR_CNT));
	snd_iprintf(buf, "es0_level: %u es0_rptr: 0x%x es0_wptr_shm: 0x%x es0_wptr: 0x%x copied: %llu consumed: %llu\n",
		    adec_es_level(dec),
		    adec_es_rptr(dec),
		    shm_r32(adec, SHM_ES0_WPTR),
		    dec->es_wptr,
		    dec->copied_total, dec->consumed_total);
	snd_iprintf(buf, "cap0_src: %u cap0_size: 0x%04x cap0_rptr: 0x%04x cap0_wptr: 0x%04x\n",
		    aud_rb(adec, REG_CAP0_SRC_MUX),
		    aud_r16(adec, REG_CAP0_SIZE),
		    aud_r16(adec, REG_CAP0_RPTR),
		    aud_r16(adec, REG_CAP0_WPTR));
	dec = &adec->dec[1];
	snd_iprintf(buf, "dec1_reg_codec: 0x%02x dec1_reg_cmd: 0x%02x\n",
		    aud_rb(adec, REG_R2_DEC_CODEC(1)), aud_rb(adec, REG_R2_DEC_CMD(1)));
	snd_iprintf(buf, "dec1_pState: %u sample_rate: %u frame_count: %u error_count: %u\n",
		    adec_info(dec, SHM_DEC0_PSTATE) & 0xffffff,
		    adec_info(dec, SHM_DEC0_SAMPLE_RATE), adec_info(dec, SHM_DEC0_FRAME_CNT),
		    adec_info(dec, SHM_DEC0_ERR_CNT));
	for (dec = adec->dec; dec < adec->dec + ARRAY_SIZE(adec->dec); dec++)
		snd_iprintf(buf, "dec%u_uni: %u channels: %u tag: %u offset: %#x bytes: %u\n", dec->id,
			    READ_ONCE(dec->uni), adec_info(dec, SHM_DEC0_UNI_CHANNELS),
			    (u16)adec_info(dec, SHM_DEC0_UNI_TAG), adec_info(dec, SHM_DEC0_UNI_OFF),
			    adec_info(dec, SHM_DEC0_UNI_BYTES));
}

/* --------------------------------------------------------------------------
 * Platform Probe / Remove & DT Resource Lookup
 * -------------------------------------------------------------------------- */

static bool adec_dt_probed;
static struct platform_device *adec_compat_pdev;

static void __iomem *adec_ioremap_of_name(struct device *dev,
					  struct device_node *np,
					  const char *name)
{
	int idx = of_property_match_string(np, "reg-names", name);
	struct resource res;

	if (idx < 0)
		return ERR_PTR(-ENOENT);
	if (of_address_to_resource(np, idx, &res))
		return ERR_PTR(-EINVAL);

	return devm_ioremap(dev, res.start, resource_size(&res));
}

static int adec_register_dec(struct mso9385_adec *adec, struct mso9385_r2_dec *dec,
			     unsigned int id)
{
	struct device *dev = adec->dev;
	const char *name = id ? "Audio R2 DEC1" : "Audio R2 DEC0";
	struct snd_pcm *pcm;
	int ret;

	dec->adec = adec;
	dec->id = id;
	dec->uni = id != 0;
	dec->bounce = devm_kmalloc(dev, ADEC_ES_COPY_SIZE, GFP_KERNEL);
	if (!dec->bounce)
		return -ENOMEM;

	spin_lock_init(&dec->es_lock);
	INIT_DELAYED_WORK(&dec->poll_work, adec_poll_work);
	dec->compr.name = name;
	dec->compr.dev = dev;
	dec->compr.ops = &adec_compr_ops;
	dec->compr.private_data = dec;
	dec->compr.direction = SND_COMPRESS_PLAYBACK;
	mutex_init(&dec->compr.lock);
	ret = snd_compress_new(adec->card, id, SND_COMPRESS_PLAYBACK, name, &dec->compr);
	if (ret)
		return ret;

	ret = snd_pcm_new(adec->card, name, id + 1, 0, 1, &pcm);
	if (ret)
		return ret;
	pcm->private_data = dec;
	snprintf(pcm->name, sizeof(pcm->name), "%s Native PCM", name);
	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_CAPTURE, &adec_uni_ops);
	return snd_pcm_set_managed_buffer_all(pcm, SNDRV_DMA_TYPE_VMALLOC, dev,
					      0, adec_uni_hw.buffer_bytes_max);
}

static int mso9385_adec_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct device_node *mem_np;
	struct reserved_mem *rmem;
	struct mso9385_adec *adec;
	struct snd_card *card;
	struct snd_pcm *pcm;
	unsigned int i;
	int ret;

	if (!np && dev_get_platdata(dev))
		np = *(struct device_node **)dev_get_platdata(dev);
	if (!np)
		return -ENODEV;

	adec = devm_kzalloc(dev, sizeof(*adec), GFP_KERNEL);
	if (!adec)
		return -ENOMEM;

	adec->dev = dev;
	adec->cap_src = 1; /* Default: SE-DSP CH5 (Audio R2 DEC0) */
	mutex_init(&adec->hw_lock);
	spin_lock_init(&adec->cap_lock);
	hrtimer_setup(&adec->cap_timer, adec_cap_timer_cb,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL);

	adec->aud_mad_base = adec_ioremap_of_name(dev, np, "aud-mad");
	if (IS_ERR_OR_NULL(adec->aud_mad_base))
		return IS_ERR(adec->aud_mad_base) ? PTR_ERR(adec->aud_mad_base) : -ENOMEM;

	adec->aud_clk_base = adec_ioremap_of_name(dev, np, "aud-clk");
	if (IS_ERR_OR_NULL(adec->aud_clk_base))
		return IS_ERR(adec->aud_clk_base) ? PTR_ERR(adec->aud_clk_base) : -ENOMEM;

	mem_np = of_parse_phandle(np, "memory-region", 0);
	if (!mem_np) {
		dev_err(dev, "missing audio_dsp_mem memory-region\n");
		return -ENODEV;
	}
	rmem = of_reserved_mem_lookup(mem_np);
	of_node_put(mem_np);
	if (!rmem || rmem->size < ADEC_POOL_SIZE) {
		dev_err(dev, "invalid audio_dsp_mem reserved region\n");
		return -EINVAL;
	}

	adec->dsp_va = devm_memremap(dev, rmem->base, ADEC_POOL_SIZE,
				     MEMREMAP_WC);
	if (IS_ERR(adec->dsp_va))
		return PTR_ERR(adec->dsp_va);

	/* MSO9385 MIU0 offset: CPU PA 0x20000000 -> MIU0 0x00000000 */
	adec->dsp_miu = phys_to_dma(dev, rmem->base);
	if (adec->dsp_miu == rmem->base && rmem->base >= 0x20000000ULL)
		adec->dsp_miu = rmem->base - 0x20000000ULL;

	ret = snd_card_new(dev, SNDRV_DEFAULT_IDX1, "MSO9385ADEC",
			   THIS_MODULE, 0, &card);
	if (ret)
		return ret;

	strscpy(card->driver, ADEC_DRV_NAME, sizeof(card->driver));
	strscpy(card->shortname, "MSO9385 Audio R2", sizeof(card->shortname));
	snprintf(card->longname, sizeof(card->longname),
		 "MStar MSO9385 Audio R2 Hardware Decoder (MIU 0x%08x)",
		 (u32)adec->dsp_miu);
	adec->card = card;

	for (i = 0; i < ARRAY_SIZE(adec->dec); i++) {
		ret = adec_register_dec(adec, &adec->dec[i], i);
		if (ret)
			goto err_card;
	}

	/* Register ALSA PCM Capture device (SE-DSP PCM Capture0) */
	ret = snd_pcm_new(card, "SE-DSP Capture0", 0, 0, 1, &pcm);
	if (ret)
		goto err_card;

	pcm->private_data = adec;
	strscpy(pcm->name, "SE-DSP PCM Capture0", sizeof(pcm->name));
	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_CAPTURE, &adec_cap_ops);
	snd_pcm_set_managed_buffer_all(pcm, SNDRV_DMA_TYPE_VMALLOC, dev,
				       64 * 1024, 256 * 1024);

	ret = snd_ctl_add(card, snd_ctl_new1(&adec_cap_src_ctl, adec));
	if (ret)
		goto err_card;
	ret = snd_ctl_add(card, snd_ctl_new1(&adec_dec0_uni_ctl, &adec->dec[0]));
	if (ret)
		goto err_card;

	snd_card_ro_proc_new(card, "r2_status", adec, adec_proc_read);

	ret = snd_card_register(card);
	if (ret)
		goto err_card;

	platform_set_drvdata(pdev, adec);
	if (dev->of_node)
		adec_dt_probed = true;

	dev_info(dev, "registered ALSA card %d (DEC0/DEC1, pool PA %pa MIU 0x%08x)\n",
		 card->number, &rmem->base, (u32)adec->dsp_miu);
	return 0;

err_card:
	snd_card_free(card);
	return ret;
}

static void mso9385_adec_remove(struct platform_device *pdev)
{
	struct mso9385_adec *adec = platform_get_drvdata(pdev);
	unsigned int i;

	if (!adec)
		return;

	/* Close ALSA entry points before draining work and releasing the pool. */
	snd_card_disconnect(adec->card);

	for (i = 0; i < ARRAY_SIZE(adec->dec); i++) {
		struct mso9385_r2_dec *dec = &adec->dec[i];

		cancel_delayed_work_sync(&dec->poll_work);
		if (dec->cstream)
			adec_dec_stop_hw(dec);
	}
	hrtimer_cancel(&adec->cap_timer);
	adec_cap0_stop_hw(adec);
	adec_route_dec0_hdmi(adec, false);
	snd_card_free(adec->card);
}

static const struct of_device_id mso9385_adec_of_match[] = {
	{ .compatible = "mstar,mso9385-adec" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mso9385_adec_of_match);

static const struct platform_device_id mso9385_adec_id_table[] = {
	{ .name = "mso9385-adec-compat" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(platform, mso9385_adec_id_table);

static struct platform_driver mso9385_adec_driver = {
	.probe = mso9385_adec_probe,
	.remove = mso9385_adec_remove,
	.id_table = mso9385_adec_id_table,
	.driver = {
		.name = ADEC_DRV_NAME,
		.of_match_table = mso9385_adec_of_match,
		.suppress_bind_attrs = true,
	},
};

static int __init mso9385_adec_init(void)
{
	int ret;

	ret = platform_driver_register(&mso9385_adec_driver);
	if (ret)
		return ret;

	/*
	 * When running on an older DTB that only carries the GOP node with
	 * aud-mad / aud-clk / audio_dsp_mem, bind via a compat platform device
	 * referencing those exact live DT resources.
	 */
	if (!adec_dt_probed) {
		struct device_node *gop_np;

		gop_np = of_find_compatible_node(NULL, NULL, "mstar,mso9385-gop");
		if (gop_np) {
			adec_compat_pdev = platform_device_register_data(
				NULL, "mso9385-adec-compat",
				PLATFORM_DEVID_NONE, &gop_np, sizeof(gop_np));
			if (IS_ERR(adec_compat_pdev)) {
				adec_compat_pdev = NULL;
				of_node_put(gop_np);
			}
		}
	}

	return 0;
}

static void __exit mso9385_adec_exit(void)
{
	if (adec_compat_pdev) {
		struct device_node *gop_np =
			*(struct device_node **)dev_get_platdata(&adec_compat_pdev->dev);

		platform_device_unregister(adec_compat_pdev);
		adec_compat_pdev = NULL;
		of_node_put(gop_np);
	}
	platform_driver_unregister(&mso9385_adec_driver);
}

module_init(mso9385_adec_init);
module_exit(mso9385_adec_exit);

MODULE_DESCRIPTION("MStar MSO9385 Audio R2 Hardware Audio Decoder Driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(ADEC_FW_NAME);
