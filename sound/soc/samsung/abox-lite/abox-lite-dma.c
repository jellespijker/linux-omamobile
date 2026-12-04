// SPDX-License-Identifier: GPL-2.0-only
/*
 * ABOX lite: the RDMA and WDMA engines and their PCM component.
 *
 * The AP programs the engine registers itself, as the vendor's
 * abox_dma.c does for the debug and UDMA engines and as abox.c:
 * abox_cleanup_sifs_cnt_val() does for RDMA11 (on stock the normal RDMA
 * front end hands buffer and format to the DSP firmware by IPC instead).
 * Periods are timed by an hrtimer and the position is read from the
 * engine's STATUS register (SPEC ADR-5): the ABOX GIC, through which the
 * engines' interrupts reach the AP, is secure and comes later (WS-G).
 *
 * The PCM component is registered on the device of the UAIF whose fixed
 * route uses the engine, because audio-graph-card2 takes a link's CPU DAI
 * node as its platform (abox-lite-uaif.c).
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "abox-lite-priv.h"
#include "abox-lite-regs.h"

static bool pcm_diag;
module_param(pcm_diag, bool, 0644);
MODULE_PARM_DESC(pcm_diag,
		 "Dump the stream's DMA, UAIF and route registers at start, after 100 ms and at stop (reads only)");

#define ABOX_LITE_RDMA_BASE		0x1000
#define ABOX_LITE_WDMA_BASE		0x3000
/* abox_dma.c: abox_dma_barrier() waits 10 ms */
#define ABOX_LITE_DMA_BARRIER_US	10000
/* abox.c: abox_cleanup_sifs_cnt_val() polls PROGRESS for 100 ms */
#define ABOX_LITE_DMA_PROGRESS_US	100000
/* BUF_OFFSET 15:4 and the 8-bit period index of STATUS */
#define ABOX_LITE_DMA_PERIOD_MAX	0xfff0
#define ABOX_LITE_DMA_PERIODS_MAX	256

static const char *abox_lite_dma_name(struct abox_lite_dma *dma)
{
	return dma->capture ? "WDMA" : "RDMA";
}

static int abox_lite_dma_wr(struct abox_lite_dma *dma, unsigned int reg,
			    u32 val, const char *what)
{
	char name[32];

	snprintf(name, sizeof(name), "%s%u %s", abox_lite_dma_name(dma),
		 dma->id, what);
	return abox_lite_write(dma->abox, dma->base + reg, val, name);
}

int abox_lite_dma_claim(struct abox_lite_dma *dma)
{
	int err = 0;

	mutex_lock(&dma->abox->lock);
	if (dma->busy)
		err = -EBUSY;
	else
		dma->busy = true;
	mutex_unlock(&dma->abox->lock);
	return err;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_dma_claim, ABOX_LITE_NS);

void abox_lite_dma_release(struct abox_lite_dma *dma)
{
	mutex_lock(&dma->abox->lock);
	dma->busy = false;
	mutex_unlock(&dma->abox->lock);
}
EXPORT_SYMBOL_NS_GPL(abox_lite_dma_release, ABOX_LITE_NS);

/*
 * Buffer and format, engine disabled. Register values as abox_dma.c:
 * abox_dma_hw_params() (BUF_STR, BUF_END, BUF_OFFSET = period bytes,
 * STR_POINT, CTRL width/packed/channels), abox_rdma.c:1508-1521 (BURST_LEN
 * 4), abox_dma.c: abox_dma_set_dst_bit_width() (the router-side width), and
 * the vendor defaults for AXCACHE and VOL_FACTOR (abox_soc_4.c
 * reg_patch_evt1, reg_default_evt1). abox.c:3199-3203 writes the same set
 * for RDMA11 in its AP-only playback.
 */
int abox_lite_dma_setup(struct abox_lite_dma *dma, dma_addr_t addr,
			size_t bytes, size_t period_bytes,
			const struct abox_lite_fmt *fmt, unsigned int dst_width)
{
	struct abox_lite *abox = dma->abox;
	u32 ctrl;
	int err;

	if (!abox->init_done)
		return -EPERM;
	if ((addr | bytes | period_bytes) & 0xf || !period_bytes ||
	    period_bytes > ABOX_LITE_DMA_PERIOD_MAX ||
	    bytes % period_bytes || bytes / period_bytes > ABOX_LITE_DMA_PERIODS_MAX ||
	    addr + bytes > SZ_4G) {
		dev_err(dma->dev, "buffer %pad + %zu, period %zu: not usable\n",
			&addr, bytes, period_bytes);
		return -EINVAL;
	}
	/* 24-bit DMA formats are not known to work (see abox_lite_dma_hw) */
	if (fmt->channels < 1 || fmt->channels > 8 ||
	    (fmt->width != 16 && fmt->width != 32) || fmt->packed ||
	    (dst_width != 16 && dst_width != 24 && dst_width != 32))
		return -EINVAL;

	dma->buf_addr = addr;
	dma->buf_bytes = bytes;
	dma->period_bytes = period_bytes;

	dev_info(dma->dev, "%s%u: buffer %pad, %zu bytes, period %zu, %u x %u bit%s, to %u bit\n",
		 abox_lite_dma_name(dma), dma->id, &addr, bytes, period_bytes,
		 fmt->channels, fmt->width, fmt->packed ? " packed" : "",
		 dst_width);

	ctrl = FIELD_PREP(ABOX_LITE_DMA_AXCACHE, dma->capture ?
			  ABOX_LITE_WDMA_AXCACHE_DEFAULT : ABOX_LITE_RDMA_AXCACHE_DEFAULT) |
	       FIELD_PREP(ABOX_LITE_DMA_BURST_LEN, 4) |
	       FIELD_PREP(ABOX_LITE_DMA_FORMAT, abox_lite_format(fmt->width, fmt->channels)) |
	       (fmt->packed ? ABOX_LITE_DMA_PACKED : 0);

	err = abox_lite_dma_wr(dma, ABOX_LITE_DMA_CTRL, ctrl, "CTRL");
	if (err)
		return err;
	dma->ctrl = ctrl;
	err = abox_lite_dma_wr(dma, ABOX_LITE_DMA_BUF_STR,
			       lower_32_bits(addr) & ABOX_LITE_DMA_ADDR_MASK, "BUF_STR");
	if (err)
		return err;
	err = abox_lite_dma_wr(dma, ABOX_LITE_DMA_BUF_END,
			       lower_32_bits(addr + bytes) & ABOX_LITE_DMA_ADDR_MASK,
			       "BUF_END");
	if (err)
		return err;
	err = abox_lite_dma_wr(dma, ABOX_LITE_DMA_BUF_OFFSET,
			       period_bytes & ABOX_LITE_DMA_PERIOD_MASK, "BUF_OFFSET");
	if (err)
		return err;
	err = abox_lite_dma_wr(dma, ABOX_LITE_DMA_STR_POINT,
			       lower_32_bits(addr) & ABOX_LITE_DMA_ADDR_MASK, "STR_POINT");
	if (err)
		return err;
	err = abox_lite_dma_wr(dma, ABOX_LITE_DMA_VOL_FACTOR,
			       ABOX_LITE_DMA_VOL_UNITY, "VOL_FACTOR");
	if (err)
		return err;
	return abox_lite_dma_wr(dma, ABOX_LITE_DMA_BIT_CTRL,
				FIELD_PREP(ABOX_LITE_DMA_DST_BIT_WIDTH, dst_width / 8 - 1),
				"BIT_CTRL");
}
EXPORT_SYMBOL_NS_GPL(abox_lite_dma_setup, ABOX_LITE_NS);

int abox_lite_dma_status(struct abox_lite_dma *dma, u32 *status)
{
	return abox_lite_read_atomic(dma->abox, dma->base + ABOX_LITE_DMA_STATUS,
				     status);
}
EXPORT_SYMBOL_NS_GPL(abox_lite_dma_status, ABOX_LITE_NS);

/*
 * abox_dma.c: abox_dma_read_pointer(): with an 8-bit BUF_OFFSET_CNT the
 * position is the period index times the period size plus BUF_CNT.
 */
size_t abox_lite_dma_status_to_pos(struct abox_lite_dma *dma, u32 status)
{
	size_t pos;

	if (!dma->period_bytes || !dma->buf_bytes)
		return 0;
	pos = FIELD_GET(ABOX_LITE_DMA_BUF_OFFSET_CNT, status) * dma->period_bytes;
	if (dma->period_bytes <= ABOX_LITE_DMA_BUF_CNT + 1)
		pos += FIELD_GET(ABOX_LITE_DMA_BUF_CNT, status);
	return pos % dma->buf_bytes;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_dma_status_to_pos, ABOX_LITE_NS);

/* Busy-wait for PROGRESS == want, up to timeout_us; usable in atomic context */
static int abox_lite_dma_wait(struct abox_lite_dma *dma, bool want,
			      unsigned int timeout_us, u32 *last)
{
	ktime_t end = ktime_add_us(ktime_get(), timeout_us);
	u32 status = 0;
	int err;

	for (;;) {
		err = abox_lite_dma_status(dma, &status);
		if (!err && !!(status & ABOX_LITE_DMA_PROGRESS) == want)
			break;
		if (ktime_after(ktime_get(), end)) {
			err = -ETIMEDOUT;
			break;
		}
		udelay(10);
	}
	if (last)
		*last = status;
	return err;
}

/*
 * abox_dma.c: abox_dma_trigger(START): wait for PROGRESS to clear, then
 * set ENABLE. With may_sleep (the tone test) also wait for PROGRESS to
 * rise, as abox.c:3236-3246 does.
 */
int abox_lite_dma_start(struct abox_lite_dma *dma, bool may_sleep)
{
	u32 status;
	int err;

	if (abox_lite_dma_wait(dma, false, ABOX_LITE_DMA_BARRIER_US, &status))
		dev_warn_ratelimited(dma->dev, "%s%u: still in progress before start: %#x\n",
				     abox_lite_dma_name(dma), dma->id, status);

	dma->ctrl |= ABOX_LITE_DMA_ENABLE;
	if (may_sleep) {
		err = abox_lite_dma_wr(dma, ABOX_LITE_DMA_CTRL, dma->ctrl, "CTRL");
		if (err)
			return err;
		abox_lite_trace(dma->abox, "poll %s%u STATUS for PROGRESS",
				abox_lite_dma_name(dma), dma->id);
		err = abox_lite_dma_wait(dma, true, ABOX_LITE_DMA_PROGRESS_US, &status);
		dev_info(dma->dev, "%s%u enabled: STATUS %#010x%s\n",
			 abox_lite_dma_name(dma), dma->id, status,
			 err ? " (no PROGRESS after 100 ms)" : "");
		return err;
	}
	return abox_lite_write_atomic(dma->abox, dma->base + ABOX_LITE_DMA_CTRL,
				      dma->ctrl);
}
EXPORT_SYMBOL_NS_GPL(abox_lite_dma_start, ABOX_LITE_NS);

/*
 * abox_dma.c: abox_dma_trigger(STOP): wait for PROGRESS (10 ms), then
 * clear ENABLE. With may_sleep also wait for PROGRESS to clear
 * (abox.c:3256-3266) and force the engine off if it does not, as
 * abox_dma_barrier() does.
 */
int abox_lite_dma_stop(struct abox_lite_dma *dma, bool may_sleep)
{
	u32 status;
	int err;

	if (!READ_ONCE(dma->abox->powered))
		return 0;

	abox_lite_dma_wait(dma, true, ABOX_LITE_DMA_BARRIER_US, NULL);
	dma->ctrl &= ~ABOX_LITE_DMA_ENABLE;
	if (!may_sleep)
		return abox_lite_write_atomic(dma->abox,
					      dma->base + ABOX_LITE_DMA_CTRL,
					      dma->ctrl);

	err = abox_lite_dma_wr(dma, ABOX_LITE_DMA_CTRL, dma->ctrl, "CTRL");
	if (err)
		return err;
	err = abox_lite_dma_wait(dma, false, ABOX_LITE_DMA_PROGRESS_US, &status);
	if (err) {
		dev_warn(dma->dev, "%s%u disable timeout: STATUS %#010x, forcing\n",
			 abox_lite_dma_name(dma), dma->id, status);
		abox_lite_write_atomic(dma->abox, dma->base + ABOX_LITE_DMA_CTRL,
				       dma->ctrl | ABOX_LITE_DMA_ENABLE);
		abox_lite_write_atomic(dma->abox, dma->base + ABOX_LITE_DMA_CTRL,
				       dma->ctrl);
	} else {
		dev_info(dma->dev, "%s%u disabled: STATUS %#010x\n",
			 abox_lite_dma_name(dma), dma->id, status);
	}
	return err;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_dma_stop, ABOX_LITE_NS);

/*
 * pcm_diag: the registers of a running stream, read raw while the block is
 * powered (abox_lite_diag_read()); the vendor dumps the whole sfr window
 * at the same moments (abox_dbg.c abox_dbg_dump_simple() on DMA timeouts).
 * Never sleeps: also called from the trigger.
 */
static void abox_lite_dma_diag(struct abox_lite_dma *dma, const char *when)
{
	static const struct {
		unsigned int off;
		const char *name;
	} dregs[] = {
		{ ABOX_LITE_DMA_CTRL, "CTRL" },
		{ ABOX_LITE_DMA_BUF_CTRL, "BUF_CTRL" },
		{ ABOX_LITE_DMA_BUF_STR, "BUF_STR" },
		{ ABOX_LITE_DMA_BUF_END, "BUF_END" },
		{ ABOX_LITE_DMA_BUF_OFFSET, "BUF_OFFSET" },
		{ ABOX_LITE_DMA_STR_POINT, "STR_POINT" },
		{ ABOX_LITE_DMA_VOL_FACTOR, "VOL_FACTOR" },
		{ ABOX_LITE_DMA_BIT_CTRL, "BIT_CTRL" },
		{ ABOX_LITE_DMA_STATUS, "STATUS" },
		{ ABOX_LITE_DMA_STATUS_ADD, "STATUS_ADD" },
	}, sregs[] = {
		{ ABOX_LITE_SYSPOWER_STATUS, "SYSPOWER_STATUS" },
		{ ABOX_LITE_QCHANNEL_DISABLE, "QCHANNEL_DISABLE" },
		{ ABOX_LITE_ROUTE_CTRL0, "ROUTE_CTRL0" },
		{ ABOX_LITE_ROUTE_CTRL3, "ROUTE_CTRL3" },
		{ ABOX_LITE_ROUTE_CTRL_CONNECT, "ROUTE_CTRL_CONNECT" },
		{ ABOX_LITE_SPUS_CTRL_FC0, "SPUS_CTRL_FC0" },
		{ ABOX_LITE_SPUS_MIXP_FORMAT, "SPUS_CTRL_MIXP_FORMAT" },
		{ ABOX_LITE_SPUS_SIFS_CH_CTRL0, "SPUS_CTRL_SIFS_CH_CTRL0" },
		{ ABOX_LITE_SPUM_CTRL_FC0, "SPUM_CTRL_FC0" },
		{ ABOX_LITE_SPUM_SIFM_CH_CTRL0, "SPUM_CTRL_SIFM_CH_CTRL0" },
		{ ABOX_LITE_SPUS_SBANK_RDMA(0), "SPUS_SBANK_RDMA0" },
		{ ABOX_LITE_SPUM_SBANK_NSRC(0), "SPUM_SBANK_NSRC0" },
	};
	struct abox_lite *abox = dma->abox;
	unsigned int i, base;
	u32 v;

	if (!READ_ONCE(pcm_diag) || !READ_ONCE(abox->powered))
		return;
	for (i = 0; i < ARRAY_SIZE(dregs); i++) {
		abox_lite_diag_read(abox, dma->base + dregs[i].off, &v);
		dev_info(dma->dev, "diag %s: %s%u %-10s %#010x\n", when,
			 abox_lite_dma_name(dma), dma->id, dregs[i].name, v);
	}
	if (dma->uaif) {
		base = dma->uaif->base;
		abox_lite_diag_read(abox, base + ABOX_LITE_UAIF_CTRL0, &v);
		dev_info(dma->dev, "diag %s: UAIF%u CTRL0      %#010x\n", when, dma->uaif->id, v);
		abox_lite_diag_read(abox, base + ABOX_LITE_UAIF_CTRL1, &v);
		dev_info(dma->dev, "diag %s: UAIF%u CTRL1      %#010x\n", when, dma->uaif->id, v);
		abox_lite_diag_read(abox, base + ABOX_LITE_UAIF_CTRL2, &v);
		dev_info(dma->dev, "diag %s: UAIF%u CTRL2      %#010x\n", when, dma->uaif->id, v);
		abox_lite_diag_read(abox, base + ABOX_LITE_UAIF_STATUS, &v);
		dev_info(dma->dev, "diag %s: UAIF%u STATUS     %#010x (bit 1 MIC, bit 0 SPK overflow/underflow)\n",
			 when, dma->uaif->id, v);
	}
	for (i = 0; i < ARRAY_SIZE(sregs); i++) {
		abox_lite_diag_read(abox, sregs[i].off, &v);
		dev_info(dma->dev, "diag %s: %-24s %#010x\n", when, sregs[i].name, v);
	}
	/* abox_core.c reads 0x400; slif_soc.c writes 0x520 (abox_write_sysreg) */
	dev_info(dma->dev, "diag %s: SYSREG_AUD 0x400 %#010x, 0x520 %#010x\n", when,
		 readl(abox->sysreg + 0x400), readl(abox->sysreg + 0x520));
}

static void abox_lite_dma_diag_work(struct work_struct *work)
{
	struct abox_lite_dma *dma = container_of(to_delayed_work(work),
						 struct abox_lite_dma, diag_work);

	if (READ_ONCE(dma->running))
		abox_lite_dma_diag(dma, "100 ms");
}

/* ---------------------------------------------------------------------- */
/* PCM component */

struct abox_lite_dma_pcm {
	struct snd_soc_component component;
	struct abox_lite_dma *dma;
	struct abox_lite_uaif *uaif;
};

static struct abox_lite_dma_pcm *to_dma_pcm(struct snd_soc_component *component)
{
	return container_of(component, struct abox_lite_dma_pcm, component);
}

static const struct snd_pcm_hardware abox_lite_dma_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID,
	/*
	 * S16_LE and S32_LE only. A 24-bit stream needs the DMA's 24-bit
	 * WIDTH, whose sample alignment in memory is set by the DSP firmware
	 * on stock (abox_rdma.c:1530-1544, IPC PCM_PLTDAI_HW_PARAMS); with
	 * the AP's encoding (abox_dma.c abox_dma_hw_params(): WIDTH 24,
	 * PACKED 0) an S24_LE stream played silent on the phone while the same
	 * content as S16_LE played. S32_LE is the format A2's tone moved
	 * through RDMA0 at 48 kHz.
	 */
	.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S32_LE,
	/* No ASRC: the serial port's clock sets the rate */
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = 48000,
	.rate_max = 48000,
	/* Up to the serial frame's slots (UAIF1 4 x 32, UAIF6 4-8 x 16) */
	.channels_min = 1,
	.channels_max = 8,
	.buffer_bytes_max = SZ_512K,
	.period_bytes_min = 256,
	.period_bytes_max = ABOX_LITE_DMA_PERIOD_MAX,
	.periods_min = 2,
	.periods_max = ABOX_LITE_DMA_PERIODS_MAX,
};

static enum hrtimer_restart abox_lite_dma_timer(struct hrtimer *timer)
{
	struct abox_lite_dma *dma = container_of(timer, struct abox_lite_dma, timer);
	struct snd_pcm_substream *substream = READ_ONCE(dma->substream);
	unsigned int period;
	u32 status;

	if (!READ_ONCE(dma->running) || !substream)
		return HRTIMER_NORESTART;

	if (!abox_lite_dma_status(dma, &status) &&
	    (status & ABOX_LITE_DMA_PROGRESS)) {
		period = abox_lite_dma_status_to_pos(dma, status) / dma->period_bytes;
		if (period != dma->last_period) {
			dma->last_period = period;
			snd_pcm_period_elapsed(substream);
		}
	}

	if (!READ_ONCE(dma->running))
		return HRTIMER_NORESTART;
	hrtimer_forward_now(timer, dma->timer_period);
	return HRTIMER_RESTART;
}

static int abox_lite_dma_pcm_open(struct snd_soc_component *component,
				  struct snd_pcm_substream *substream)
{
	struct abox_lite_dma *dma = to_dma_pcm(component)->dma;
	struct snd_pcm_runtime *runtime = substream->runtime;
	int err;

	if ((substream->stream == SNDRV_PCM_STREAM_CAPTURE) != dma->capture)
		return -EINVAL;

	err = abox_lite_dma_claim(dma);
	if (err)
		return err;
	err = abox_lite_pm_get(dma->abox);
	if (err)
		goto err_release;

	snd_soc_set_runtime_hwparams(substream, &abox_lite_dma_hw);
	/* BUF_STR/END/OFFSET hold 16-byte units */
	err = snd_pcm_hw_constraint_step(runtime, 0,
					 SNDRV_PCM_HW_PARAM_PERIOD_BYTES, 16);
	if (!err)
		err = snd_pcm_hw_constraint_step(runtime, 0,
						 SNDRV_PCM_HW_PARAM_BUFFER_BYTES, 16);
	if (!err)
		err = snd_pcm_hw_constraint_integer(runtime,
						    SNDRV_PCM_HW_PARAM_PERIODS);
	if (err < 0)
		goto err_put;

	WRITE_ONCE(dma->substream, substream);
	return 0;

err_put:
	abox_lite_pm_put(dma->abox);
err_release:
	abox_lite_dma_release(dma);
	return err;
}

static int abox_lite_dma_pcm_close(struct snd_soc_component *component,
				   struct snd_pcm_substream *substream)
{
	struct abox_lite_dma *dma = to_dma_pcm(component)->dma;

	hrtimer_cancel(&dma->timer);
	cancel_delayed_work_sync(&dma->diag_work);
	WRITE_ONCE(dma->substream, NULL);
	abox_lite_pm_put(dma->abox);
	abox_lite_dma_release(dma);
	return 0;
}

static int abox_lite_dma_pcm_hw_params(struct snd_soc_component *component,
				       struct snd_pcm_substream *substream,
				       struct snd_pcm_hw_params *params)
{
	struct abox_lite_dma_pcm *pcm = to_dma_pcm(component);
	struct abox_lite_dma *dma = pcm->dma;
	struct snd_pcm_runtime *runtime = substream->runtime;
	struct abox_lite_fmt fmt = {
		.rate = params_rate(params),
		.channels = params_channels(params),
		.width = params_width(params),
		.packed = params_physical_width(params) == 24,
	};
	unsigned int dst_width;

	/* The router side runs at the serial frame's slot width (abox_cmpnt.c rdma_hw_params_fixup) */
	dst_width = pcm->uaif->frame.width ?: params_width(params);

	return abox_lite_dma_setup(dma, runtime->dma_addr,
				   params_buffer_bytes(params),
				   params_period_bytes(params), &fmt, dst_width);
}

static int abox_lite_dma_pcm_prepare(struct snd_soc_component *component,
				     struct snd_pcm_substream *substream)
{
	struct abox_lite_dma *dma = to_dma_pcm(component)->dma;
	struct snd_pcm_runtime *runtime = substream->runtime;

	dma->last_period = 0;
	/* Look twice per period */
	dma->timer_period = ns_to_ktime(div_u64((u64)NSEC_PER_SEC * runtime->period_size,
					       runtime->rate * 2));
	return 0;
}

static int abox_lite_dma_pcm_trigger(struct snd_soc_component *component,
				     struct snd_pcm_substream *substream, int cmd)
{
	struct abox_lite_dma *dma = to_dma_pcm(component)->dma;
	int err;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		dma->last_period = 0;
		WRITE_ONCE(dma->running, true);
		err = abox_lite_dma_start(dma, false);
		if (err) {
			WRITE_ONCE(dma->running, false);
			return err;
		}
		hrtimer_start(&dma->timer, dma->timer_period, HRTIMER_MODE_REL_SOFT);
		if (READ_ONCE(pcm_diag)) {
			abox_lite_dma_diag(dma, "start");
			schedule_delayed_work(&dma->diag_work, msecs_to_jiffies(100));
		}
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		WRITE_ONCE(dma->running, false);
		hrtimer_try_to_cancel(&dma->timer);
		abox_lite_dma_diag(dma, "stop");
		return abox_lite_dma_stop(dma, false);
	default:
		return -EINVAL;
	}
}

static int abox_lite_dma_pcm_sync_stop(struct snd_soc_component *component,
				       struct snd_pcm_substream *substream)
{
	struct abox_lite_dma *dma = to_dma_pcm(component)->dma;

	hrtimer_cancel(&dma->timer);
	cancel_delayed_work_sync(&dma->diag_work);
	if (READ_ONCE(dma->abox->powered) &&
	    abox_lite_dma_wait(dma, false, ABOX_LITE_DMA_PROGRESS_US, NULL))
		dev_warn(dma->dev, "%s%u: PROGRESS still set after stop\n",
			 abox_lite_dma_name(dma), dma->id);
	return 0;
}

static snd_pcm_uframes_t abox_lite_dma_pcm_pointer(struct snd_soc_component *component,
						   struct snd_pcm_substream *substream)
{
	struct abox_lite_dma *dma = to_dma_pcm(component)->dma;
	u32 status;

	/* abox_dma.c: abox_dma_pointer(): 0 while the engine does not run */
	if (abox_lite_dma_status(dma, &status) ||
	    !(status & ABOX_LITE_DMA_PROGRESS))
		return 0;
	return bytes_to_frames(substream->runtime,
			       abox_lite_dma_status_to_pos(dma, status));
}

static int abox_lite_dma_pcm_new(struct snd_soc_component *component,
				       struct snd_soc_pcm_runtime *rtd)
{
	struct abox_lite_dma *dma = to_dma_pcm(component)->dma;

	snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_DEV,
				       abox_lite_dma_dev(dma->abox),
				       SZ_64K, SZ_512K);
	return 0;
}

static const struct snd_soc_component_driver abox_lite_dma_component = {
	.name = "abox-lite-dma",
	.open = abox_lite_dma_pcm_open,
	.close = abox_lite_dma_pcm_close,
	.hw_params = abox_lite_dma_pcm_hw_params,
	.prepare = abox_lite_dma_pcm_prepare,
	.trigger = abox_lite_dma_pcm_trigger,
	.sync_stop = abox_lite_dma_pcm_sync_stop,
	.pointer = abox_lite_dma_pcm_pointer,
	.pcm_new = abox_lite_dma_pcm_new,
};

static void abox_lite_dma_unregister_pcm(void *data)
{
	struct device *dev = data;

	snd_soc_unregister_component_by_driver(dev, &abox_lite_dma_component);
}

/* Register the engine's PCM on @dev, the device of the UAIF that uses it */
int abox_lite_dma_register_pcm(struct device *dev, struct abox_lite_dma *dma)
{
	struct abox_lite_dma_pcm *pcm;
	int err;

	pcm = devm_kzalloc(dev, sizeof(*pcm), GFP_KERNEL);
	if (!pcm)
		return -ENOMEM;
	pcm->dma = dma;
	pcm->uaif = dev_get_drvdata(dev);
	dma->uaif = pcm->uaif;

	pcm->component.dev = dev;
	/* Its own name: the UAIF's DAI component has the device's name */
	pcm->component.name = devm_kasprintf(dev, GFP_KERNEL, "%s-%s%u",
					     dev_name(dev), dma->capture ? "wdma" : "rdma",
					     dma->id);
	if (!pcm->component.name)
		return -ENOMEM;
	err = snd_soc_register_component(&pcm->component,
					 &abox_lite_dma_component, NULL, 0);
	if (err)
		return err;
	return devm_add_action_or_reset(dev, abox_lite_dma_unregister_pcm, dev);
}

/* ---------------------------------------------------------------------- */
/* Platform driver: an engine, no hardware access */

static int abox_lite_dma_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct abox_lite_dma *dma;
	struct abox_lite *abox;
	unsigned int base;
	int off, err;

	abox = abox_lite_from_child(dev);
	if (IS_ERR(abox))
		return PTR_ERR(abox);

	dma = devm_kzalloc(dev, sizeof(*dma), GFP_KERNEL);
	if (!dma)
		return -ENOMEM;
	dma->dev = dev;
	dma->abox = abox;
	dma->capture = of_device_is_compatible(dev->of_node,
					       "samsung,exynos2200-abox-wdma");
	base = dma->capture ? ABOX_LITE_WDMA_BASE : ABOX_LITE_RDMA_BASE;

	off = abox_lite_child_offset(abox, dev);
	if (off < 0)
		return dev_err_probe(dev, off, "reg outside the ABOX window\n");
	if (off < base || (off - base) % ABOX_LITE_DMA_BLOCK_SIZE ||
	    (off - base) / ABOX_LITE_DMA_BLOCK_SIZE >= ABOX_LITE_NUM_DMA)
		return dev_err_probe(dev, -EINVAL, "reg %#x is not a %s block\n",
				     off, abox_lite_dma_name(dma));
	dma->base = off;
	dma->id = (off - base) / ABOX_LITE_DMA_BLOCK_SIZE;
	hrtimer_setup(&dma->timer, abox_lite_dma_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_SOFT);
	INIT_DELAYED_WORK(&dma->diag_work, abox_lite_dma_diag_work);

	platform_set_drvdata(pdev, dma);
	err = abox_lite_register_dma(abox, dma);
	if (err)
		return dev_err_probe(dev, err, "%s%u registered twice\n",
				     abox_lite_dma_name(dma), dma->id);

	dev_dbg(dev, "%s%u at offset %#x\n", abox_lite_dma_name(dma), dma->id,
		dma->base);
	return 0;
}

static void abox_lite_dma_remove(struct platform_device *pdev)
{
	struct abox_lite_dma *dma = platform_get_drvdata(pdev);

	hrtimer_cancel(&dma->timer);
	cancel_delayed_work_sync(&dma->diag_work);
	abox_lite_unregister_dma(dma->abox, dma);
}

static const struct of_device_id abox_lite_dma_of_match[] = {
	{ .compatible = "samsung,exynos2200-abox-rdma" },
	{ .compatible = "samsung,exynos2200-abox-wdma" },
	{ }
};
MODULE_DEVICE_TABLE(of, abox_lite_dma_of_match);

struct platform_driver abox_lite_dma_driver = {
	.probe = abox_lite_dma_probe,
	.remove = abox_lite_dma_remove,
	.driver = {
		.name = "exynos2200-abox-lite-dma",
		.of_match_table = abox_lite_dma_of_match,
		.suppress_bind_attrs = true,
	},
};
