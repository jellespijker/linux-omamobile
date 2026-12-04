/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * ABOX lite: internals shared by the core, the DMA and UAIF components and
 * the A2 test module (abox-lite-tone.c). Not a stable interface; the
 * contract with other streams is abox-lite.h.
 */

#ifndef __SND_SOC_SAMSUNG_ABOX_LITE_PRIV_H
#define __SND_SOC_SAMSUNG_ABOX_LITE_PRIV_H

#include <linux/hrtimer.h>
#include <linux/mutex.h>
#include <linux/workqueue.h>
#include <linux/types.h>

#include "abox-lite.h"

#define ABOX_LITE_NS			"SND_SOC_ABOX_LITE"
#define ABOX_LITE_NUM_DMA		12
#define ABOX_LITE_NUM_UAIF		7

struct clk;
struct pinctrl;
struct pinctrl_state;
struct platform_device;
struct snd_pcm_substream;

struct abox_lite_dma;
struct abox_lite_uaif;

struct abox_lite {
	struct device *dev;
	struct regmap *regmap;
	void __iomem *sfr;
	phys_addr_t sfr_phys;
	resource_size_t sfr_size;
	void __iomem *sysreg;
	phys_addr_t sysreg_phys;
	struct regmap *pmu;
	struct clk *clk_audif;
	struct clk *clk_bus;
	struct clk *clk_cnt;
	/* DSP SRAM, optional reg "sram"; only abox-lite-fw.c touches it */
	void __iomem *sram;
	phys_addr_t sram_phys;
	resource_size_t sram_size;

	/* Serialises the route registers and the child tables */
	struct mutex lock;
	/* The sfr window may be accessed (set and cleared by runtime PM) */
	bool powered;
	/* The whole enable sequence ran (not stopped by init_stop_after) */
	bool init_done;
	bool clocks_on;
	bool acp_on;
	bool syspower_on;

	struct abox_lite_dma *rdma[ABOX_LITE_NUM_DMA];
	struct abox_lite_dma *wdma[ABOX_LITE_NUM_DMA];
	struct abox_lite_uaif *uaif[ABOX_LITE_NUM_UAIF];
};

/* One RDMA or WDMA engine (abox-lite-dma.c) */
struct abox_lite_dma {
	struct device *dev;
	struct abox_lite *abox;
	unsigned int id;
	bool capture;
	unsigned int base;		/* block offset in the sfr window */
	bool busy;			/* claimed by a PCM or the tone test */

	u32 ctrl;			/* last value written to CTRL */
	dma_addr_t buf_addr;
	size_t buf_bytes;
	size_t period_bytes;

	/* PCM state */
	struct snd_pcm_substream *substream;
	struct hrtimer timer;
	ktime_t timer_period;
	unsigned int last_period;
	bool running;
	struct abox_lite_uaif *uaif;	/* the port whose PCM this is */
	struct delayed_work diag_work;	/* pcm_diag: the 100 ms dump */
};

/* One UAIF serial port (abox-lite-uaif.c) */
struct abox_lite_uaif {
	struct device *dev;
	struct abox_lite *abox;
	unsigned int id;
	unsigned int base;		/* block offset in the sfr window */
	struct abox_lite_dma *dma;	/* the engine of the fixed route */
	struct clk *clk_bclk;
	struct clk *clk_bclk_gate;
	struct clk *clk_mux;
	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_active;
	struct pinctrl_state *pins_idle;
	bool busy;

	/* From set_fmt / set_tdm_slot / set_sysclk */
	unsigned int daifmt;
	unsigned int slots;
	unsigned int slot_width;
	unsigned int sysclk;

	/* Hardware state */
	bool clocks_on;
	bool qch_disabled;
	bool routed;
	u32 ctrl0;			/* last value written to CTRL0 */
	struct abox_lite_fmt frame;	/* the serial frame in use */
};

/* Configuration of a UAIF frame for abox_lite_uaif_setup() */
struct abox_lite_uaif_cfg {
	unsigned int daifmt;	/* SND_SOC_DAIFMT_* format, inversion, provider */
	unsigned int rate;
	unsigned int slots;
	unsigned int slot_width;
	unsigned int bclk;	/* 0: rate * slots * slot_width */
};

/* Register access, traced (trace_delay_ms) when the caller may sleep */
int abox_lite_write(struct abox_lite *abox, unsigned int reg, u32 val,
		    const char *name);
int abox_lite_update(struct abox_lite *abox, unsigned int reg, u32 mask,
		     u32 val, const char *name);
int abox_lite_read(struct abox_lite *abox, unsigned int reg, u32 *val,
		   const char *name);
/* SYSREG_AUD access for the A2 experiments (traced) */
u32 abox_lite_sysreg_read(struct abox_lite *abox, unsigned int off);
void abox_lite_sysreg_write(struct abox_lite *abox, unsigned int off, u32 val);
/* Read any sfr register while powered, for the A2 diagnostic dump */
int abox_lite_diag_read(struct abox_lite *abox, unsigned int reg, u32 *val);
/* Not traced and never sleeping: trigger, pointer and timer paths */
int abox_lite_write_atomic(struct abox_lite *abox, unsigned int reg, u32 val);
int abox_lite_read_atomic(struct abox_lite *abox, unsigned int reg, u32 *val);
/* Announce a non-SFR access and wait trace_delay_ms */
void abox_lite_trace(struct abox_lite *abox, const char *fmt, ...) __printf(2, 3);

/* Core */
struct abox_lite *abox_lite_find(void);
int abox_lite_pm_get(struct abox_lite *abox);
void abox_lite_pm_put(struct abox_lite *abox);
int abox_lite_set_audif_rate(struct abox_lite *abox, unsigned int rate,
			     unsigned long bclk_rate);
struct clk *abox_lite_audif_clk(struct abox_lite *abox);
int abox_lite_register_dma(struct abox_lite *abox, struct abox_lite_dma *dma);
void abox_lite_unregister_dma(struct abox_lite *abox, struct abox_lite_dma *dma);
int abox_lite_register_uaif(struct abox_lite *abox, struct abox_lite_uaif *uaif);
void abox_lite_unregister_uaif(struct abox_lite *abox, struct abox_lite_uaif *uaif);
struct abox_lite_dma *abox_lite_get_dma(struct abox_lite *abox, bool capture,
					unsigned int id);
struct abox_lite_uaif *abox_lite_get_uaif(struct abox_lite *abox,
					  unsigned int id);

/* Parking the DSP cores in a WFI loop, opt-in (abox-lite-cpu.c) */
void abox_lite_cpu_enable(struct abox_lite *abox);
void abox_lite_cpu_disable(struct abox_lite *abox);

/* Signed firmware hand-off to the hypervisor (abox-lite-fw.c) */
int abox_lite_fw_probe(struct abox_lite *abox, struct platform_device *pdev);
void abox_lite_fw_enable(struct abox_lite *abox);
const char *abox_lite_fw_status(void);
bool abox_lite_fw_verified(void);

/* DMA engine */
int abox_lite_dma_claim(struct abox_lite_dma *dma);
void abox_lite_dma_release(struct abox_lite_dma *dma);
int abox_lite_dma_setup(struct abox_lite_dma *dma, dma_addr_t addr,
			size_t bytes, size_t period_bytes,
			const struct abox_lite_fmt *fmt, unsigned int dst_width);
int abox_lite_dma_start(struct abox_lite_dma *dma, bool may_sleep);
int abox_lite_dma_stop(struct abox_lite_dma *dma, bool may_sleep);
int abox_lite_dma_status(struct abox_lite_dma *dma, u32 *status);
size_t abox_lite_dma_status_to_pos(struct abox_lite_dma *dma, u32 status);
int abox_lite_dma_register_pcm(struct device *dev, struct abox_lite_dma *dma);
extern struct platform_driver abox_lite_dma_driver;

/* UAIF */
int abox_lite_uaif_claim(struct abox_lite_uaif *uaif);
void abox_lite_uaif_release(struct abox_lite_uaif *uaif);
int abox_lite_uaif_setup(struct abox_lite_uaif *uaif,
			 const struct abox_lite_uaif_cfg *cfg, bool capture);
int abox_lite_uaif_enable(struct abox_lite_uaif *uaif, bool capture, bool on);
void abox_lite_uaif_teardown(struct abox_lite_uaif *uaif);
extern struct platform_driver abox_lite_uaif_driver;

#endif /* __SND_SOC_SAMSUNG_ABOX_LITE_PRIV_H */
