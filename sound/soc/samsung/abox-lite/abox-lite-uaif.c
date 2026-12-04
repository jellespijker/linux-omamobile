// SPDX-License-Identifier: GPL-2.0-only
/*
 * ABOX lite: the UAIF serial ports as ASoC CPU DAIs.
 *
 * Register layout and writes follow the vendor's abox_if.c, which drives
 * the UAIF from the AP on stock too (no IPC): set_fmt and hw_params build
 * CTRL1, the bit clock comes from the clock API (the port's mux at the
 * AUDIF rate and its divider at rate x slots x width for a clock master,
 * both at the 100 MHz pad clock for a consumer), the port's Q-channel is
 * disabled while it runs (the "BCLK" DAPM supply) and mute_stream sets the
 * speaker or microphone enable of CTRL0.
 *
 * Each port names the DMA engine of its fixed route (samsung,abox-dma);
 * the engine's PCM is registered on the port's device, which
 * audio-graph-card2 takes as the link's platform. hw_params of the port
 * also programs the fixed route between the engine and the port
 * (abox_lite_route_playback/capture()).
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "abox-lite-priv.h"
#include "abox-lite-regs.h"

#define ABOX_LITE_UAIF_BASE		0x0c00
#define ABOX_LITE_UAIF_STRIDE		0x20	/* 4.0.1 (abox_soc_4.h:436-440) */
/* abox_soc_4.h:1827 UAIF_RATE_MUX_SLAVE: the pad clock of a consumer port */
#define ABOX_LITE_UAIF_RATE_SLAVE	100000000UL
/* The playback route's mixer (SPEC ADR-4) */
#define ABOX_LITE_PLAYBACK_SIFS		0

static int abox_lite_uaif_wr(struct abox_lite_uaif *uaif, unsigned int reg,
			     u32 val, const char *what)
{
	char name[24];

	snprintf(name, sizeof(name), "UAIF%u %s", uaif->id, what);
	return abox_lite_write(uaif->abox, uaif->base + reg, val, name);
}

int abox_lite_uaif_claim(struct abox_lite_uaif *uaif)
{
	int err = 0;

	mutex_lock(&uaif->abox->lock);
	if (uaif->busy)
		err = -EBUSY;
	else
		uaif->busy = true;
	mutex_unlock(&uaif->abox->lock);
	return err;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_uaif_claim, ABOX_LITE_NS);

void abox_lite_uaif_release(struct abox_lite_uaif *uaif)
{
	mutex_lock(&uaif->abox->lock);
	uaif->busy = false;
	mutex_unlock(&uaif->abox->lock);
}
EXPORT_SYMBOL_NS_GPL(abox_lite_uaif_release, ABOX_LITE_NS);

/* abox_if.c: abox_uaif_set_fmt() and abox_uaif_hw_params() */
static int abox_lite_uaif_ctrl1(const struct abox_lite_uaif_cfg *cfg, u32 *ctrl1)
{
	unsigned int width = cfg->slot_width;
	bool i2s;
	u32 val;

	switch (cfg->daifmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
		i2s = true;
		val = 0;
		break;
	case SND_SOC_DAIFMT_DSP_A:
		i2s = false;
		val = ABOX_LITE_WS_MODE_DSP;
		break;
	default:
		return -EINVAL;
	}

	switch (cfg->daifmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_NF:
		val |= ABOX_LITE_BCLK_POLARITY;
		break;
	case SND_SOC_DAIFMT_NB_IF:
		val |= ABOX_LITE_BCLK_POLARITY | ABOX_LITE_WS_POLAR;
		break;
	case SND_SOC_DAIFMT_IB_NF:
		break;
	case SND_SOC_DAIFMT_IB_IF:
		val |= ABOX_LITE_WS_POLAR;
		break;
	default:
		return -EINVAL;
	}

	if (cfg->slots < 1 || cfg->slots > 8 ||
	    (width != 16 && width != 24 && width != 32))
		return -EINVAL;

	val |= FIELD_PREP(ABOX_LITE_UAIF_FORMAT, abox_lite_format(width, cfg->slots)) |
	       FIELD_PREP(ABOX_LITE_SLOT_MAX, cfg->slots - 1) |
	       FIELD_PREP(ABOX_LITE_SBIT_MAX, width - 1);
	if (!i2s)
		val |= FIELD_PREP(ABOX_LITE_VALID_STR, width - 1) |
		       FIELD_PREP(ABOX_LITE_VALID_END, width - 1);
	*ctrl1 = val;
	return 0;
}

/*
 * The clock role reaches a CPU DAI from its own point of view: ASoC flips
 * a link's codec-centric dai_fmt for CPU DAIs and passes a DAI's own
 * ext_fmt unflipped (soc-core.c: snd_soc_runtime_set_dai_fmt();
 * audio-graph-card2 sets ext_fmt from "bitclock-master"/"frame-master" on
 * the DAI's endpoint). So SND_SOC_DAIFMT_BP_FP means this UAIF drives
 * both clocks (CTRL0 MODE 1); the vendor's CBS_CFS (abox_if.c:436-445)
 * is the same thing in the old codec-centric naming.
 */
static bool abox_lite_uaif_is_master(unsigned int daifmt)
{
	return (daifmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) == SND_SOC_DAIFMT_BP_FP;
}

static void abox_lite_uaif_clocks_off(struct abox_lite_uaif *uaif)
{
	if (!uaif->clocks_on)
		return;
	clk_disable_unprepare(uaif->clk_bclk_gate);
	clk_disable_unprepare(uaif->clk_bclk);
	uaif->clocks_on = false;
}

/* abox_if.c: abox_uaif_hw_params() rates, abox_if_startup() enables */
static int abox_lite_uaif_clocks_on(struct abox_lite_uaif *uaif,
				    const struct abox_lite_uaif_cfg *cfg,
				    bool master)
{
	struct abox_lite *abox = uaif->abox;
	unsigned long mux_rate, bclk_rate, got;
	struct clk *parent;
	int err;

	if (master) {
		bclk_rate = cfg->bclk;
		err = abox_lite_set_audif_rate(abox, cfg->rate, bclk_rate);
		if (err)
			return err;
		mux_rate = clk_get_rate(abox_lite_audif_clk(abox));
	} else {
		mux_rate = bclk_rate = ABOX_LITE_UAIF_RATE_SLAVE;
	}

	abox_lite_trace(abox, "set clock UAIF%u mux to %lu Hz", uaif->id, mux_rate);
	err = clk_set_rate(uaif->clk_mux, mux_rate);
	if (err) {
		dev_err(uaif->dev, "mux rate %lu: %d\n", mux_rate, err);
		return err;
	}
	abox_lite_trace(abox, "set clock UAIF%u bclk to %lu Hz", uaif->id, bclk_rate);
	err = clk_set_rate(uaif->clk_bclk, bclk_rate);
	if (err) {
		dev_err(uaif->dev, "bclk rate %lu: %d\n", bclk_rate, err);
		return err;
	}

	got = clk_get_rate(uaif->clk_bclk);
	parent = clk_get_parent(uaif->clk_mux);
	/* A consumer must sample through IOCLK_AUDIOCDCLKn (HW.md 5.3, mux index 4) */
	dev_info(uaif->dev, "UAIF%u: mux %lu Hz from %s, bclk %lu Hz (asked %lu)\n",
		 uaif->id, clk_get_rate(uaif->clk_mux),
		 parent ? __clk_get_name(parent) : "?", got, bclk_rate);
	if (master && (got > bclk_rate + bclk_rate / 1000 ||
		       got < bclk_rate - bclk_rate / 1000))
		dev_warn(uaif->dev, "UAIF%u: bit clock off by more than 0.1%%: the pitch will be wrong\n",
			 uaif->id);
	/*
	 * A consumer port samples the codec's bit clock through its pad
	 * clock, IOCLK_AUDIOCDCLKn (100 MHz, the only 100 MHz parent of
	 * MUX_CLK_AUD_UAIFn; HW.md 5.3): the rate request selects it, as on
	 * stock (abox_if.c: abox_uaif_hw_params() with data->slave).
	 */
	if (!master && clk_get_rate(uaif->clk_mux) != ABOX_LITE_UAIF_RATE_SLAVE)
		dev_warn(uaif->dev, "UAIF%u: mux not on the pad clock (IOCLK_AUDIOCDCLK%u)\n",
			 uaif->id, uaif->id);

	abox_lite_trace(abox, "enable clock UAIF%u bclk", uaif->id);
	err = clk_prepare_enable(uaif->clk_bclk);
	if (err)
		return err;
	abox_lite_trace(abox, "enable clock UAIF%u bclk_gate", uaif->id);
	err = clk_prepare_enable(uaif->clk_bclk_gate);
	if (err) {
		clk_disable_unprepare(uaif->clk_bclk);
		return err;
	}
	uaif->clocks_on = true;
	return 0;
}

/*
 * Clocks, pads, Q-channel, CTRL1 and CTRL0 (both enables off) for a frame;
 * the port is ready for abox_lite_uaif_enable().
 */
int abox_lite_uaif_setup(struct abox_lite_uaif *uaif,
			 const struct abox_lite_uaif_cfg *cfg, bool capture)
{
	struct abox_lite *abox = uaif->abox;
	bool master = abox_lite_uaif_is_master(cfg->daifmt);
	struct abox_lite_uaif_cfg c = *cfg;
	u32 ctrl0, ctrl1;
	int err;

	if (!abox->init_done)
		return -EPERM;
	if (!c.bclk)
		c.bclk = c.rate * c.slots * c.slot_width;
	err = abox_lite_uaif_ctrl1(&c, &ctrl1);
	if (err) {
		dev_err(uaif->dev, "UAIF%u: format %#x, %u x %u bit: not supported\n",
			uaif->id, c.daifmt, c.slots, c.slot_width);
		return err;
	}

	dev_info(uaif->dev, "UAIF%u: %s, %u slots x %u bit, %u Hz, bclk %u Hz, ABOX clock %s\n",
		 uaif->id, capture ? "capture" : "playback", c.slots,
		 c.slot_width, c.rate, c.bclk, master ? "provider" : "consumer");

	if (!uaif->clocks_on) {
		err = abox_lite_uaif_clocks_on(uaif, &c, master);
		if (err)
			return err;
	}

	/* abox_if.c abox_if_pinctrl_widgets: "active" while the port runs */
	if (uaif->pins_active) {
		abox_lite_trace(abox, "select UAIF%u pins active", uaif->id);
		err = pinctrl_select_state(uaif->pinctrl, uaif->pins_active);
		if (err)
			dev_warn(uaif->dev, "active pins: %d\n", err);
	}

	/* abox_if.c: abox_if_bclk_event() PRE_PMU -> abox_disable_qchannel(BCLK_UAIFn, 1) */
	if (!uaif->qch_disabled) {
		err = abox_lite_update(abox, ABOX_LITE_QCHANNEL_DISABLE,
				       ABOX_LITE_QCH_BCLK_UAIF(uaif->id),
				       ABOX_LITE_QCH_BCLK_UAIF(uaif->id),
				       "QCHANNEL_DISABLE BCLK_UAIF");
		if (err)
			goto err_clocks;
		uaif->qch_disabled = true;
	}

	err = abox_lite_uaif_wr(uaif, ABOX_LITE_UAIF_CTRL1, ctrl1, "CTRL1");
	if (err)
		goto err_clocks;

	/*
	 * Start FIFO sizes 64 bytes, speaker FIFO difference 1, DATA_MODE 1
	 * (abox.c:3209-3210 writes 0x01880015 to UAIF5 CTRL0 for its AP-only
	 * playback; abox_if.c: abox_uaif_startup() sets DATA_MODE 1 and
	 * IRQ_MODE 0 for capture), MODE from the clock role
	 * (abox_uaif_set_fmt()), both enables off until mute_stream.
	 */
	ctrl0 = FIELD_PREP(ABOX_LITE_START_FIFO_DIFF_SPK, 1) |
		FIELD_PREP(ABOX_LITE_START_FIFO_SIZE_MIC, 8) |
		FIELD_PREP(ABOX_LITE_START_FIFO_SIZE_SPK, 8) |
		ABOX_LITE_DATA_MODE | (master ? ABOX_LITE_MODE_MASTER : 0);
	err = abox_lite_uaif_wr(uaif, ABOX_LITE_UAIF_CTRL0, ctrl0, "CTRL0");
	if (err)
		goto err_clocks;
	uaif->ctrl0 = ctrl0;

	uaif->frame.rate = c.rate;
	uaif->frame.channels = c.slots;
	uaif->frame.width = c.slot_width;
	uaif->frame.packed = false;
	return 0;

err_clocks:
	abox_lite_uaif_teardown(uaif);
	return err;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_uaif_setup, ABOX_LITE_NS);

/*
 * abox_if.c: abox_uaif_mute_stream(). For a consumer port (UAIF6 from the
 * Serial LIF) the enable comes before the codec's clock: ASoC unmutes the
 * CPU DAI before the codec DAI of a link at prepare, and the vendor's SLIF
 * starts in its own mute_stream (slif/slif.c: slif_dai_mute_stream() ->
 * slif_soc_dma_en()), so on stock too MIC_ENABLE is set while the port has
 * no bit clock yet; the port waits for it. Nothing here polls the port.
 */
int abox_lite_uaif_enable(struct abox_lite_uaif *uaif, bool capture, bool on)
{
	u32 bit = capture ? ABOX_LITE_MIC_ENABLE : ABOX_LITE_SPK_ENABLE;
	u32 ctrl0;
	int err;

	if (!READ_ONCE(uaif->abox->powered))
		return on ? -EPERM : 0;
	ctrl0 = on ? uaif->ctrl0 | bit : uaif->ctrl0 & ~bit;
	if (ctrl0 == uaif->ctrl0)
		return 0;

	/* Delay to flush FIFO in UAIF */
	if (!on)
		usleep_range(600, 1000);

	err = abox_lite_uaif_wr(uaif, ABOX_LITE_UAIF_CTRL0, ctrl0, "CTRL0");
	if (!err)
		uaif->ctrl0 = ctrl0;
	return err;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_uaif_enable, ABOX_LITE_NS);

/* Undo abox_lite_uaif_setup() */
void abox_lite_uaif_teardown(struct abox_lite_uaif *uaif)
{
	struct abox_lite *abox = uaif->abox;

	if (READ_ONCE(abox->powered)) {
		abox_lite_uaif_enable(uaif, false, false);
		abox_lite_uaif_enable(uaif, true, false);
		if (uaif->qch_disabled) {
			/* abox.c: abox_disable_qchannel() waits 10 ms before enabling it */
			usleep_range(10000, 11000);
			abox_lite_update(abox, ABOX_LITE_QCHANNEL_DISABLE,
					 ABOX_LITE_QCH_BCLK_UAIF(uaif->id), 0,
					 "QCHANNEL_DISABLE BCLK_UAIF");
		}
	}
	uaif->qch_disabled = false;
	uaif->ctrl0 = 0;

	abox_lite_uaif_clocks_off(uaif);
	if (uaif->pins_idle)
		pinctrl_select_state(uaif->pinctrl, uaif->pins_idle);
	memset(&uaif->frame, 0, sizeof(uaif->frame));
}
EXPORT_SYMBOL_NS_GPL(abox_lite_uaif_teardown, ABOX_LITE_NS);

/* ---------------------------------------------------------------------- */
/* DAI */

static int abox_lite_uaif_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct abox_lite_uaif *uaif = snd_soc_dai_get_drvdata(dai);
	struct abox_lite_uaif_cfg cfg = {
		.daifmt = fmt, .rate = 48000, .slots = 2, .slot_width = 32,
	};
	u32 ctrl1;

	/* This DAI's own role: BP_FP provider, BC_FC consumer; no mixed modes */
	switch (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) {
	case SND_SOC_DAIFMT_BP_FP:
	case SND_SOC_DAIFMT_BC_FC:
		break;
	default:
		dev_err(uaif->dev, "UAIF%u: clock role %#x not supported\n",
			uaif->id, fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK);
		return -EINVAL;
	}
	/* Checked now, written at hw_params when the block is powered */
	if (abox_lite_uaif_ctrl1(&cfg, &ctrl1))
		return -EINVAL;
	uaif->daifmt = fmt;
	dev_info(uaif->dev, "UAIF%u: format %#x, ABOX clock %s\n", uaif->id, fmt,
		 abox_lite_uaif_is_master(fmt) ? "provider" : "consumer");
	return 0;
}

static int abox_lite_uaif_set_tdm_slot(struct snd_soc_dai *dai,
				       unsigned int tx_mask, unsigned int rx_mask,
				       int slots, int slot_width)
{
	struct abox_lite_uaif *uaif = snd_soc_dai_get_drvdata(dai);

	if (slots < 0 || slots > 8)
		return -EINVAL;
	if (slots && slot_width != 16 && slot_width != 24 && slot_width != 32)
		return -EINVAL;
	uaif->slots = slots;
	uaif->slot_width = slots ? slot_width : 0;
	return 0;
}

/* The card's mclk-fs: the bit clock of the frame (mclk-fs = slots x width) */
static int abox_lite_uaif_set_sysclk(struct snd_soc_dai *dai, int clk_id,
				     unsigned int freq, int dir)
{
	struct abox_lite_uaif *uaif = snd_soc_dai_get_drvdata(dai);

	uaif->sysclk = freq;
	return 0;
}

static int abox_lite_uaif_startup(struct snd_pcm_substream *substream,
				  struct snd_soc_dai *dai)
{
	struct abox_lite_uaif *uaif = snd_soc_dai_get_drvdata(dai);
	int err;

	err = abox_lite_uaif_claim(uaif);
	if (err)
		return err;
	/*
	 * Playback: at most one channel per slot; SPUS spreads 1-N stream
	 * channels over the frame (2 x S16 into 4 x 32 played right, A3).
	 * Capture: exactly the frame's slots. SIFM and the WDMA carry whole
	 * frames: on stock the SIFM takes the UAIF's channel count
	 * (abox_cmpnt.c sifm_hw_params_fixup() -> abox_if_hw_params_fixup(),
	 * set_sif_params() -> update_ch_num()) and fewer channels are picked
	 * by the DSP or the SIFM channel-select switches; a 2-channel capture
	 * of the 4-slot UAIF6 frame recorded at half speed (A4).
	 */
	if (uaif->slots) {
		bool capture = substream->stream == SNDRV_PCM_STREAM_CAPTURE;

		err = snd_pcm_hw_constraint_minmax(substream->runtime,
						   SNDRV_PCM_HW_PARAM_CHANNELS,
						   capture ? uaif->slots : 1,
						   uaif->slots);
		/* Capture also at the slot width: no WDMA width conversion is verified */
		if (err >= 0 && capture && uaif->slot_width)
			err = snd_pcm_hw_constraint_minmax(substream->runtime,
							   SNDRV_PCM_HW_PARAM_SAMPLE_BITS,
							   uaif->slot_width,
							   uaif->slot_width);
		if (err < 0)
			goto err_release;
	}
	err = abox_lite_pm_get(uaif->abox);
	if (err)
		goto err_release;
	return 0;

err_release:
	abox_lite_uaif_release(uaif);
	return err;
}

static void abox_lite_uaif_shutdown(struct snd_pcm_substream *substream,
				    struct snd_soc_dai *dai)
{
	struct abox_lite_uaif *uaif = snd_soc_dai_get_drvdata(dai);

	abox_lite_pm_put(uaif->abox);
	abox_lite_uaif_release(uaif);
}

static void abox_lite_uaif_unroute(struct abox_lite_uaif *uaif)
{
	struct abox_lite_dma *dma = uaif->dma;

	if (!uaif->routed)
		return;
	if (dma->capture)
		abox_lite_unroute_capture(uaif->abox, uaif->id, dma->id, dma->id);
	else
		abox_lite_unroute_playback(uaif->abox, dma->id,
					   ABOX_LITE_PLAYBACK_SIFS, uaif->id);
	uaif->routed = false;
}

static int abox_lite_uaif_hw_params(struct snd_pcm_substream *substream,
				    struct snd_pcm_hw_params *params,
				    struct snd_soc_dai *dai)
{
	struct abox_lite_uaif *uaif = snd_soc_dai_get_drvdata(dai);
	struct abox_lite_dma *dma = uaif->dma;
	bool capture = substream->stream == SNDRV_PCM_STREAM_CAPTURE;
	struct abox_lite_uaif_cfg cfg = {
		.daifmt = uaif->daifmt,
		.rate = params_rate(params),
		.slots = uaif->slots ?: params_channels(params),
		.slot_width = uaif->slot_width ?: params_physical_width(params),
		/* mclk-fs is the bit clock; a consumer port takes the codec's */
		.bclk = abox_lite_uaif_is_master(uaif->daifmt) ? uaif->sysclk : 0,
	};
	int err;

	if (params_channels(params) > cfg.slots ||
	    (capture && params_channels(params) != cfg.slots))
		return -EINVAL;

	err = abox_lite_uaif_setup(uaif, &cfg, capture);
	if (err)
		return err;

	if (capture)
		err = abox_lite_route_capture(uaif->abox, uaif->id, dma->id,
					      dma->id, &uaif->frame);
	else
		err = abox_lite_route_playback(uaif->abox, dma->id,
					       ABOX_LITE_PLAYBACK_SIFS,
					       uaif->id, &uaif->frame);
	if (err) {
		abox_lite_uaif_teardown(uaif);
		return err;
	}
	uaif->routed = true;
	return 0;
}

static int abox_lite_uaif_hw_free(struct snd_pcm_substream *substream,
				  struct snd_soc_dai *dai)
{
	struct abox_lite_uaif *uaif = snd_soc_dai_get_drvdata(dai);

	abox_lite_uaif_unroute(uaif);
	abox_lite_uaif_teardown(uaif);
	return 0;
}

static int abox_lite_uaif_mute_stream(struct snd_soc_dai *dai, int mute,
				      int stream)
{
	struct abox_lite_uaif *uaif = snd_soc_dai_get_drvdata(dai);

	if (!uaif->clocks_on)
		return 0;
	return abox_lite_uaif_enable(uaif, stream == SNDRV_PCM_STREAM_CAPTURE,
				     !mute);
}

static const struct snd_soc_dai_ops abox_lite_uaif_dai_ops = {
	.set_fmt = abox_lite_uaif_set_fmt,
	.set_tdm_slot = abox_lite_uaif_set_tdm_slot,
	.set_sysclk = abox_lite_uaif_set_sysclk,
	.startup = abox_lite_uaif_startup,
	.shutdown = abox_lite_uaif_shutdown,
	.hw_params = abox_lite_uaif_hw_params,
	.hw_free = abox_lite_uaif_hw_free,
	.mute_stream = abox_lite_uaif_mute_stream,
};

static const struct snd_soc_component_driver abox_lite_uaif_component = {
	.name = "abox-lite-uaif",
	.legacy_dai_naming = 1,
};

/* The stream formats the DMA engines carry correctly (abox-lite-dma.c) */
#define ABOX_LITE_UAIF_FORMATS	(SNDRV_PCM_FMTBIT_S16_LE | \
				 SNDRV_PCM_FMTBIT_S32_LE)

/* ---------------------------------------------------------------------- */
/* Platform driver: no hardware access at probe */

static struct abox_lite_dma *abox_lite_uaif_find_dma(struct device *dev)
{
	struct platform_device *pdev;
	struct abox_lite_dma *dma;
	struct device_node *np;

	np = of_parse_phandle(dev->of_node, "samsung,abox-dma", 0);
	if (!np)
		return ERR_PTR(-EINVAL);
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return ERR_PTR(-EPROBE_DEFER);
	dma = platform_get_drvdata(pdev);
	put_device(&pdev->dev);
	return dma ?: ERR_PTR(-EPROBE_DEFER);
}

static int abox_lite_uaif_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct snd_soc_pcm_stream *stream;
	struct snd_soc_dai_driver *drv;
	struct abox_lite_uaif *uaif;
	struct abox_lite *abox;
	int off, err;

	abox = abox_lite_from_child(dev);
	if (IS_ERR(abox))
		return PTR_ERR(abox);

	uaif = devm_kzalloc(dev, sizeof(*uaif), GFP_KERNEL);
	drv = devm_kzalloc(dev, sizeof(*drv), GFP_KERNEL);
	if (!uaif || !drv)
		return -ENOMEM;
	uaif->dev = dev;
	uaif->abox = abox;

	off = abox_lite_child_offset(abox, dev);
	if (off < 0)
		return dev_err_probe(dev, off, "reg outside the ABOX window\n");
	if (off < ABOX_LITE_UAIF_BASE || (off - ABOX_LITE_UAIF_BASE) % ABOX_LITE_UAIF_STRIDE ||
	    (off - ABOX_LITE_UAIF_BASE) / ABOX_LITE_UAIF_STRIDE >= ABOX_LITE_NUM_UAIF)
		return dev_err_probe(dev, -EINVAL, "reg %#x is not a UAIF block\n", off);
	uaif->base = off;
	uaif->id = (off - ABOX_LITE_UAIF_BASE) / ABOX_LITE_UAIF_STRIDE;

	uaif->dma = abox_lite_uaif_find_dma(dev);
	if (IS_ERR(uaif->dma))
		return dev_err_probe(dev, PTR_ERR(uaif->dma), "samsung,abox-dma\n");

	uaif->clk_bclk = devm_clk_get(dev, "bclk");
	if (IS_ERR(uaif->clk_bclk))
		return dev_err_probe(dev, PTR_ERR(uaif->clk_bclk), "bclk\n");
	uaif->clk_bclk_gate = devm_clk_get(dev, "bclk_gate");
	if (IS_ERR(uaif->clk_bclk_gate))
		return dev_err_probe(dev, PTR_ERR(uaif->clk_bclk_gate), "bclk_gate\n");
	uaif->clk_mux = devm_clk_get(dev, "mux");
	if (IS_ERR(uaif->clk_mux))
		return dev_err_probe(dev, PTR_ERR(uaif->clk_mux), "mux\n");

	/* No "default" state: nothing touches the pads before a stream */
	uaif->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(uaif->pinctrl)) {
		if (PTR_ERR(uaif->pinctrl) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		uaif->pinctrl = NULL;
	} else {
		uaif->pins_active = pinctrl_lookup_state(uaif->pinctrl, "active");
		uaif->pins_idle = pinctrl_lookup_state(uaif->pinctrl, "idle");
		if (IS_ERR(uaif->pins_active) || IS_ERR(uaif->pins_idle))
			uaif->pins_active = uaif->pins_idle = NULL;
	}

	drv->name = devm_kasprintf(dev, GFP_KERNEL, "UAIF%u", uaif->id);
	if (!drv->name)
		return -ENOMEM;
	stream = uaif->dma->capture ? &drv->capture : &drv->playback;
	stream->stream_name = devm_kasprintf(dev, GFP_KERNEL, "UAIF%u %s",
					     uaif->id, uaif->dma->capture ?
					     "Capture" : "Playback");
	if (!stream->stream_name)
		return -ENOMEM;
	stream->channels_min = 1;
	stream->channels_max = 8;
	stream->rates = SNDRV_PCM_RATE_48000;
	stream->formats = ABOX_LITE_UAIF_FORMATS;
	drv->ops = &abox_lite_uaif_dai_ops;
	drv->symmetric_rate = 1;

	platform_set_drvdata(pdev, uaif);
	err = abox_lite_register_uaif(abox, uaif);
	if (err)
		return dev_err_probe(dev, err, "UAIF%u registered twice\n", uaif->id);

	err = devm_snd_soc_register_component(dev, &abox_lite_uaif_component,
					      drv, 1);
	if (err)
		goto err_unregister;
	err = abox_lite_dma_register_pcm(dev, uaif->dma);
	if (err)
		goto err_unregister;

	dev_info(dev, "UAIF%u with %s%u\n", uaif->id,
		 uaif->dma->capture ? "WDMA" : "RDMA", uaif->dma->id);
	return 0;

err_unregister:
	abox_lite_unregister_uaif(abox, uaif);
	return dev_err_probe(dev, err, "registering the DAI or the PCM\n");
}

static void abox_lite_uaif_remove(struct platform_device *pdev)
{
	struct abox_lite_uaif *uaif = platform_get_drvdata(pdev);

	abox_lite_unregister_uaif(uaif->abox, uaif);
}

static const struct of_device_id abox_lite_uaif_of_match[] = {
	{ .compatible = "samsung,exynos2200-abox-uaif" },
	{ }
};
MODULE_DEVICE_TABLE(of, abox_lite_uaif_of_match);

struct platform_driver abox_lite_uaif_driver = {
	.probe = abox_lite_uaif_probe,
	.remove = abox_lite_uaif_remove,
	.driver = {
		.name = "exynos2200-abox-lite-uaif",
		.of_match_table = abox_lite_uaif_of_match,
		.suppress_bind_attrs = true,
	},
};
