// SPDX-License-Identifier: GPL-2.0-only
/*
 * ABOX lite A2 test (device/r0s/audio/PLAN.md, milestone A2): play a short,
 * quiet 1 kHz sine from a coherent buffer through RDMA0 -> SPUS -> SIFS0 ->
 * UAIF1 to the amplifiers, without ALSA, one stage at a time, so that the
 * integrator can isolate the first step that fails. The ABOX DSP cores stay
 * powered off throughout.
 *
 * It does nothing unless loaded with stop_after >= 1; it runs once, at
 * load, and is removed with rmmod. Stages (stop_after=N runs 1..N):
 *
 *  0  find the ABOX core, RDMA0 and UAIF1 (no hardware access)
 *  1  ABOX enable sequence (runtime resume of the core; see
 *     abox-lite-core.c init_stop_after and trace_delay_ms), then allocate
 *     and fill the buffer in the 32-bit DMA window
 *  2  UAIF1: AUDIF and bit clock rates, clocks on, pads active, Q-channel
 *     off, CTRL1 (dsp_a, 4 x 32-bit slots, ABOX clock provider) and CTRL0
 *     with both enables off
 *  3  route: SPUS FC_SRC of RDMA0 to SIFS0, MIXP/STMIX format, SIFS0
 *     channel count, SIFS0 count 0, ROUTE_CTRL0 UAIF1 SPK = SIFS0
 *  4  RDMA0 buffer, format and enable-off CTRL
 *  5  RDMA0 enable with UAIF1 still off: PROGRESS is polled (100 ms) and
 *     STATUS sampled five times 20 ms apart, then RDMA0 disable
 *  6  the tone: UAIF1 SPK_ENABLE, RDMA0 enable (PROGRESS polled), STATUS
 *     sampled every 50 ms for duration_ms with the measured frame rate,
 *     then RDMA0 disable, UAIF1 SPK off. Stage 5 is not run on its own
 *     when stop_after = 6. With errata=1 the vendor's AP-only SIFS count
 *     sequence (abox.c: abox_cleanup_sifs_cnt_val(), for SIFS0, RDMA0 and
 *     UAIF1) runs first, between SPK_ENABLE and the real start.
 *
 * Afterwards everything is undone in reverse (routes idle, UAIF off,
 * buffer freed, the domain released), unless hold=1 and stop_after < 6, in
 * which case the state is kept until rmmod.
 *
 * Safety: the tone is at most -20 dBFS (level_db >= 20 of attenuation), at
 * most 2 s, only in the slots of slot_mask (default slot 1, the bottom
 * loudspeaker's amplifier, cs35l41 at 0x40, ASPRX1 = slot 1 on stock). The
 * amplifiers are not touched here: the test script refuses stage 6 unless
 * snd-soc-cs35l41 runs with boost_en=0.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/bitfield.h>
#include <sound/soc.h>

#include "abox-lite-priv.h"
#include "abox-lite-regs.h"

#define TONE_RATE		48000
#define TONE_RDMA		0
#define TONE_SIFS		0
#define TONE_UAIF		1
#define TONE_SLOTS		4
#define TONE_SLOT_WIDTH		32
/* 1 kHz at 48 kHz: 48 frames a cycle; a period of 10 cycles (10 ms) */
#define TONE_CYCLE		48
#define TONE_PERIOD_FRAMES	(TONE_CYCLE * 10)
#define TONE_PERIODS		32

static unsigned int stop_after;
module_param(stop_after, uint, 0444);
MODULE_PARM_DESC(stop_after,
		 "Last stage: 0 find only, 1 enable+buffer, 2 UAIF1, 3 route, 4 RDMA0 registers, 5 RDMA0 alone, 6 tone");

static unsigned int duration_ms = 1000;
module_param(duration_ms, uint, 0444);
MODULE_PARM_DESC(duration_ms, "Tone length at stage 6, 100-2000 ms (default 1000)");

static unsigned int level_db = 20;
module_param(level_db, uint, 0444);
MODULE_PARM_DESC(level_db, "Attenuation of the tone in dB, 20-60 (default 20: -20 dBFS)");

static unsigned int slot_mask = 0x2;
module_param(slot_mask, uint, 0444);
MODULE_PARM_DESC(slot_mask,
		 "Channels that carry the tone (default 0x2: slot 1, bottom loudspeaker)");

static unsigned int channels = 4;
module_param(channels, uint, 0444);
MODULE_PARM_DESC(channels, "RDMA0 channels: 4 (default, as the UAIF frame) or 2");

static unsigned int width = 32;
module_param(width, uint, 0444);
MODULE_PARM_DESC(width, "RDMA0 sample width: 32 (default, as the UAIF slots) or 16");

static bool errata;
module_param(errata, bool, 0444);
MODULE_PARM_DESC(errata, "Run the vendor's SIFS count sequence before the tone");

static bool hold;
module_param(hold, bool, 0444);
MODULE_PARM_DESC(hold, "Below stage 6, keep the state until rmmod");

/* sin(2 pi k / 48) in Q31 */
static const s32 tone_sine[TONE_CYCLE] = {
	0, 280302863, 555809667, 821806413,
	1073741823, 1307305214, 1518500249, 1703713325,
	1859775393, 1984016188, 2074309916, 2129111627,
	2147483647, 2129111627, 2074309916, 1984016188,
	1859775393, 1703713325, 1518500249, 1307305214,
	1073741823, 821806413, 555809667, 280302863,
	0, -280302863, -555809667, -821806413,
	-1073741823, -1307305214, -1518500249, -1703713325,
	-1859775393, -1984016188, -2074309916, -2129111627,
	-2147483647, -2129111627, -2074309916, -1984016188,
	-1859775393, -1703713325, -1518500249, -1307305214,
	-1073741824, -821806413, -555809667, -280302863,
};

/* 10^(-n / 20) in Q16 for n = 20..60, rounded down at 20 dB (<= -20 dBFS) */
static const u16 tone_gain[] = {
	6553, 5841, 5206, 4640, 4135, 3685, 3285, 2927, 2609, 2325, 2072,
	1847, 1646, 1467, 1308, 1165, 1039, 926, 825, 735, 655, 584, 521,
	464, 414, 369, 328, 293, 261, 233, 207, 185, 165, 147, 131, 117,
	104, 93, 83, 74, 66,
};

struct tone {
	struct abox_lite *abox;
	struct abox_lite_dma *rdma;
	struct abox_lite_uaif *uaif;
	struct device *dev;		/* the core's: buffer and log */
	void *buf;
	dma_addr_t addr;
	size_t bytes;
	size_t period_bytes;
	bool claimed_dma;
	bool claimed_uaif;
	bool pm;
	bool uaif_setup;
	bool routed;
	bool dma_setup;
};

static struct tone tone;

static void tone_fill(struct tone *t, unsigned int gain)
{
	unsigned int frames = t->bytes / (channels * width / 8);
	unsigned int f, c;
	s32 *p32 = t->buf;
	s16 *p16 = t->buf;
	s32 v;

	for (f = 0; f < frames; f++) {
		v = ((s64)tone_sine[f % TONE_CYCLE] * gain) >> 16;
		for (c = 0; c < channels; c++) {
			s32 s = (slot_mask & BIT(c)) ? v : 0;

			if (width == 32)
				*p32++ = s;
			else
				*p16++ = s >> 16;
		}
	}
}

static void tone_sample(struct tone *t, const char *what, unsigned int n,
			unsigned int gap_ms)
{
	unsigned int i;
	u32 status;

	for (i = 0; i < n; i++) {
		if (i)
			msleep(gap_ms);
		abox_lite_dma_status(t->rdma, &status);
		dev_info(t->dev, "%s: RDMA0 STATUS %#010x: PROGRESS %lu, period %lu, byte %lu\n",
			 what, status, FIELD_GET(ABOX_LITE_DMA_PROGRESS, status),
			 FIELD_GET(ABOX_LITE_DMA_BUF_OFFSET_CNT, status),
			 FIELD_GET(ABOX_LITE_DMA_BUF_CNT, status));
	}
}

/* abox.c: abox_cleanup_sifs_cnt_val(), the per-SIFS part, for SIFS0/RDMA0 */
static void tone_errata(struct tone *t)
{
	dev_info(t->dev, "errata: SIFS0 count all ones, RDMA0 on, count 0, RDMA0 off\n");
	abox_lite_write(t->abox, ABOX_LITE_SPUS_SIFS_CNT(TONE_SIFS),
			ABOX_LITE_SIFS_CNT_MASK, "SPUS_CTRL_SIFS_CNT0");
	abox_lite_dma_start(t->rdma, true);
	/* "wait for low aclk_cnt_ack" */
	udelay(1);
	abox_lite_write(t->abox, ABOX_LITE_SPUS_SIFS_CNT(TONE_SIFS), 0,
			"SPUS_CTRL_SIFS_CNT0");
	abox_lite_dma_stop(t->rdma, true);
}

static void tone_play(struct tone *t)
{
	size_t total = 0, pos, last = 0;
	unsigned int frame_bytes = channels * width / 8;
	ktime_t start, now;
	s64 us;
	u32 status;
	int err;

	dev_info(t->dev, "stage 6: UAIF1 SPK_ENABLE\n");
	err = abox_lite_uaif_enable(t->uaif, false, true);
	if (err)
		return;

	if (errata)
		tone_errata(t);

	dev_info(t->dev, "stage 6: RDMA0 enable, %u ms at -%u dBFS, slots %#x\n",
		 duration_ms, level_db, slot_mask);
	err = abox_lite_dma_start(t->rdma, true);
	start = ktime_get();
	if (err)
		dev_err(t->dev, "stage 6: RDMA0 did not start (no PROGRESS)\n");

	do {
		msleep(50);
		abox_lite_dma_status(t->rdma, &status);
		now = ktime_get();
		pos = abox_lite_dma_status_to_pos(t->rdma, status);
		total += (pos + t->bytes - last) % t->bytes;
		last = pos;
		dev_info(t->dev, "stage 6: %lld ms: STATUS %#010x, position %zu\n",
			 ktime_ms_delta(now, start), status, pos);
	} while (ktime_ms_delta(now, start) < duration_ms);

	us = ktime_us_delta(now, start);
	dev_info(t->dev, "stage 6: %zu bytes in %lld us: %llu frames/s (48000 expected)\n",
		 total, us, us ? div64_u64((u64)total * USEC_PER_SEC, (u64)us * frame_bytes) : 0);

	abox_lite_dma_stop(t->rdma, true);
	abox_lite_uaif_enable(t->uaif, false, false);
	dev_info(t->dev, "stage 6: tone stopped\n");
}

static void tone_undo(struct tone *t)
{
	if (t->dma_setup && READ_ONCE(t->abox->powered))
		abox_lite_dma_stop(t->rdma, true);
	t->dma_setup = false;
	if (t->routed)
		abox_lite_unroute_playback(t->abox, TONE_RDMA, TONE_SIFS, TONE_UAIF);
	t->routed = false;
	if (t->uaif_setup)
		abox_lite_uaif_teardown(t->uaif);
	t->uaif_setup = false;
	if (t->buf)
		dma_free_coherent(t->dev, t->bytes, t->buf, t->addr);
	t->buf = NULL;
	if (t->pm)
		abox_lite_pm_put(t->abox);
	t->pm = false;
	if (t->claimed_uaif)
		abox_lite_uaif_release(t->uaif);
	t->claimed_uaif = false;
	if (t->claimed_dma)
		abox_lite_dma_release(t->rdma);
	t->claimed_dma = false;
	dev_info(t->dev, "undone: routes idle, UAIF1 off, buffer freed, domain released\n");
}

static int tone_run(struct tone *t)
{
	struct abox_lite_uaif_cfg cfg = {
		.daifmt = SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_NB_NF |
			  SND_SOC_DAIFMT_CBC_CFC,
		.rate = TONE_RATE,
		.slots = TONE_SLOTS,
		.slot_width = TONE_SLOT_WIDTH,
	};
	struct abox_lite_fmt fmt = {
		.rate = TONE_RATE, .channels = channels, .width = width,
	};
	int err;

	/* Stage 1 */
	err = abox_lite_dma_claim(t->rdma);
	if (err) {
		dev_err(t->dev, "stage 1: RDMA0 in use (an ALSA stream?)\n");
		return err;
	}
	t->claimed_dma = true;
	err = abox_lite_uaif_claim(t->uaif);
	if (err) {
		dev_err(t->dev, "stage 1: UAIF1 in use\n");
		return err;
	}
	t->claimed_uaif = true;

	dev_info(t->dev, "stage 1: ABOX enable sequence\n");
	err = abox_lite_pm_get(t->abox);
	if (err) {
		dev_err(t->dev, "stage 1: enable failed: %d\n", err);
		return err;
	}
	t->pm = true;
	if (!t->abox->init_done) {
		dev_info(t->dev, "stage 1: enable sequence stopped early (init_stop_after): holding the domain\n");
		return 0;
	}

	t->period_bytes = TONE_PERIOD_FRAMES * channels * width / 8;
	t->bytes = t->period_bytes * TONE_PERIODS;
	t->buf = dma_alloc_coherent(t->dev, t->bytes, &t->addr, GFP_KERNEL);
	if (!t->buf)
		return -ENOMEM;
	if (upper_32_bits(t->addr + t->bytes - 1)) {
		dev_err(t->dev, "stage 1: buffer %pad above 4 GiB\n", &t->addr);
		return -EINVAL;
	}
	tone_fill(t, tone_gain[level_db - 20]);
	dev_info(t->dev, "stage 1: buffer %pad, %zu bytes (%u periods of %zu), %u x %u bit, -%u dBFS in slots %#x\n",
		 &t->addr, t->bytes, TONE_PERIODS, t->period_bytes, channels,
		 width, level_db, slot_mask);
	if (stop_after < 2)
		return 0;

	/* Stage 2 */
	dev_info(t->dev, "stage 2: UAIF1 clocks and CTRL (expect CTRL1 0x1bcdf7df, CTRL0 0x01880014)\n");
	err = abox_lite_uaif_setup(t->uaif, &cfg, false);
	if (err) {
		dev_err(t->dev, "stage 2: %d\n", err);
		return err;
	}
	t->uaif_setup = true;
	dev_info(t->dev, "stage 2: done, BCLK/LRCLK should run on gpb1 now\n");
	if (stop_after < 3)
		return 0;

	/* Stage 3 */
	err = abox_lite_route_playback(t->abox, TONE_RDMA, TONE_SIFS, TONE_UAIF,
				       &t->uaif->frame);
	if (err) {
		dev_err(t->dev, "stage 3: %d\n", err);
		return err;
	}
	t->routed = true;
	dev_info(t->dev, "stage 3: done\n");
	if (stop_after < 4)
		return 0;

	/* Stage 4 */
	err = abox_lite_dma_setup(t->rdma, t->addr, t->bytes, t->period_bytes,
				  &fmt, TONE_SLOT_WIDTH);
	if (err) {
		dev_err(t->dev, "stage 4: %d\n", err);
		return err;
	}
	t->dma_setup = true;
	dev_info(t->dev, "stage 4: done\n");
	if (stop_after < 5)
		return 0;

	if (stop_after == 5) {
		dev_info(t->dev, "stage 5: RDMA0 enable with UAIF1 off\n");
		err = abox_lite_dma_start(t->rdma, true);
		tone_sample(t, "stage 5", 5, 20);
		abox_lite_dma_stop(t->rdma, true);
		dev_info(t->dev, "stage 5: done%s\n", err ? " (no PROGRESS)" : "");
		return 0;
	}

	tone_play(t);
	return 0;
}

static int __init tone_init(void)
{
	struct tone *t = &tone;
	int err;

	if (channels != 2 && channels != 4)
		channels = 4;
	if (width != 16 && width != 32)
		width = 32;
	level_db = clamp(level_db, 20U, 60U);
	duration_ms = clamp(duration_ms, 100U, 2000U);
	slot_mask &= GENMASK(channels - 1, 0);

	t->abox = abox_lite_find();
	if (!t->abox) {
		pr_err("abox-lite-tone: no ABOX core bound (snd-soc-abox-lite, -audio DTB)\n");
		return -ENODEV;
	}
	t->dev = abox_lite_dma_dev(t->abox);
	t->rdma = abox_lite_get_dma(t->abox, false, TONE_RDMA);
	t->uaif = abox_lite_get_uaif(t->abox, TONE_UAIF);
	if (!t->rdma || !t->uaif || t->uaif->dma != t->rdma) {
		dev_err(t->dev, "stage 0: RDMA0 or UAIF1 missing, or UAIF1 not on RDMA0\n");
		put_device(t->dev);
		return -ENODEV;
	}
	dev_info(t->dev, "stage 0: RDMA0 and UAIF1 found; stop_after=%u duration_ms=%u level=-%u dBFS slot_mask=%#x %ux%u errata=%d hold=%d\n",
		 stop_after, duration_ms, level_db, slot_mask, channels, width,
		 errata, hold);
	if (!stop_after)
		return 0;

	err = tone_run(t);
	if (err || stop_after >= 6 || !hold)
		tone_undo(t);
	else
		dev_info(t->dev, "holding the state of stage %u until rmmod\n", stop_after);

	dev_info(t->dev, "A2 test done (stop_after=%u): %d\n", stop_after, err);
	return 0;
}
module_init(tone_init);

static void __exit tone_exit(void)
{
	struct tone *t = &tone;

	if (!t->abox)
		return;
	tone_undo(t);
	put_device(t->dev);
}
module_exit(tone_exit);

MODULE_DESCRIPTION("Exynos2200 ABOX lite A2 test tone (no ALSA)");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS(ABOX_LITE_NS);
