// SPDX-License-Identifier: GPL-2.0-only
/*
 * ABOX lite A2 test (device/r0s/audio/PLAN.md, milestone A2): play a short,
 * quiet 1 kHz sine from a coherent buffer through RDMA0 -> SPUS -> SIFS0 ->
 * UAIF1 to the amplifiers, without ALSA, one stage at a time, so that the
 * integrator can isolate the first step that fails. No DSP firmware runs;
 * the core's enable sequence parks DSP core 0 in a WFI loop (cpu_park).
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
#include <linux/gfp.h>
#include <linux/io.h>
#include <linux/mm.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/sizes.h>
#include <linux/soc/samsung/exynos2200-sysmmu-aud.h>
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

static bool diag;
module_param(diag, bool, 0444);
MODULE_PARM_DESC(diag, "Stages 5 and 6: dump the path's registers before the start, after it and after 500 ms (reads only)");

/*
 * Fix candidates for "RDMA0 PROGRESS but no data" (A2 run 2057), one per
 * run, all off by default. Each is applied after stage 4 and before
 * RDMA0 is enabled.
 */
static bool fix_buf_update;
module_param(fix_buf_update, bool, 0444);
MODULE_PARM_DESC(fix_buf_update, "Write RDMA0 BUF_CTRL BUF_UPDATE (bit 0) after the buffer registers");

static bool fix_sidetone_width;
module_param(fix_sidetone_width, bool, 0444);
MODULE_PARM_DESC(fix_sidetone_width, "SIDETONE_CTRL OUT_BITWIDTH = slot width (STMIX output width, as format_put_ipc)");

static bool fix_spus_flush;
module_param(fix_spus_flush, bool, 0444);
MODULE_PARM_DESC(fix_spus_flush, "Flush MIXP, STMIX and SIFS1-6 before the start (abox_cleanup_spus_flush)");

static int fix_axcache = -1;
module_param(fix_axcache, int, 0444);
MODULE_PARM_DESC(fix_axcache, "RDMA0 AXCACHE 0-15 instead of the vendor default 0xb (-1: default)");

static bool fix_burst1;
module_param(fix_burst1, bool, 0444);
MODULE_PARM_DESC(fix_burst1, "RDMA0 BURST_LEN 1 instead of 4 (abox_rdma.c small-bank/sync value)");

static bool fix_qch_bus;
module_param(fix_qch_bus, bool, 0444);
MODULE_PARM_DESC(fix_qch_bus, "Disable the ACLK and XCLK0-2 Q-channels (keep the bus/DMA master clocks requested) during the run");

static bool diag_cmu;
module_param(diag_cmu, bool, 0444);
MODULE_PARM_DESC(diag_cmu, "With diag: also read the CMU_AUD gates, Q-channels and memory power gating of the DMA master path and SYSREG_AUD 0x400/0x404 (reads only)");

static bool fix_qch_acp;
module_param(fix_qch_acp, bool, 0444);
MODULE_PARM_DESC(fix_qch_acp, "Disable the ABOX CCLK_ACP Q-channel during the run (abox.c 4.0.1 early cleanup)");

static bool fix_acp_inactive;
module_param(fix_acp_inactive, bool, 0444);
MODULE_PARM_DESC(fix_acp_inactive, "Set SYSREG_AUD 0x404 AINACT (ACP inactive) during the run, the vendor's DSP-off value");

static bool fix_buf_window;
module_param(fix_buf_window, bool, 0444);
MODULE_PARM_DESC(fix_buf_window, "Place the buffer in 0x80000000-0x9fffffff, the stock IOVA window of the ABOX DMAs");

static bool iova_window;
module_param(iova_window, bool, 0444);
MODULE_PARM_DESC(iova_window, "Give RDMA0 the stock IOVA 0x91000000 for a 1 MiB aligned buffer, mapped by exynos2200-sysmmu-aud mode=4 (WS-I)");

static bool fix_cmu_qch;
module_param(fix_cmu_qch, bool, 0444);
MODULE_PARM_DESC(fix_cmu_qch, "Force CLOCK_REQ on the CMU_AUD Q-channels of the DMA master path during the run (restored after)");

static unsigned int fix_sifs_cnt;
module_param(fix_sifs_cnt, uint, 0444);
MODULE_PARM_DESC(fix_sifs_cnt, "SIFS0 count value instead of 0 (767: abox_cmpnt.c set_cnt_val() for 73.728 MHz, 4 x 32 bit, 48 kHz)");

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
	bool qch_bus;
	bool qch_acp;
	bool acp_inactive;
	struct page *win_page;		/* fix_buf_window */
	dma_addr_t hw_addr;		/* what BUF_STR gets: t->addr or the IOVA */
	int (*map_window)(phys_addr_t phys, size_t size, u32 *iova);	/* iova_window */
	unsigned int win_order;
	void __iomem *cmu;		/* diag_cmu, fix_cmu_qch */
	u32 cmu_saved[14];
	bool cmu_forced;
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

static const struct {
	unsigned int reg;
	const char *name;
} tone_diag_regs[] = {
	{ ABOX_LITE_IP_INDEX, "IP_INDEX" },
	{ ABOX_LITE_VERSION, "VERSION" },
	{ ABOX_LITE_SYSTEM_CONFIG0, "SYSTEM_CONFIG0" },
	{ ABOX_LITE_SYSTEM_CONFIG1, "SYSTEM_CONFIG1" },
	{ ABOX_LITE_REMAP_MASK, "REMAP_MASK" },
	{ ABOX_LITE_REMAP_ADDR, "REMAP_ADDR" },
	{ ABOX_LITE_SYSPOWER_CTRL, "SYSPOWER_CTRL" },
	{ ABOX_LITE_SYSPOWER_STATUS, "SYSPOWER_STATUS" },
	{ ABOX_LITE_DYN_CLOCK_OFF, "DYN_CLOCK_OFF" },
	{ ABOX_LITE_DYN_CLOCK_OFF1, "DYN_CLOCK_OFF1" },
	{ ABOX_LITE_DYN_CLOCK_OFF2, "DYN_CLOCK_OFF2" },
	{ ABOX_LITE_QCHANNEL_DISABLE, "QCHANNEL_DISABLE" },
	{ ABOX_LITE_TICK_DIV_RATIO, "TICK_DIV_RATIO" },
	{ ABOX_LITE_TICK_GEN, "TICK_GEN" },
	{ ABOX_LITE_ROUTE_CTRL0, "ROUTE_CTRL0" },
	{ ABOX_LITE_SPUS_CTRL_FC0, "SPUS_CTRL_FC0" },
	{ ABOX_LITE_SPUS_MIXP_FORMAT, "SPUS_CTRL_MIXP_FORMAT" },
	{ ABOX_LITE_SPUS_SIFS_CH_CTRL0, "SPUS_CTRL_SIFS_CH_CTRL0" },
	{ ABOX_LITE_SPUS_SIFS_CNT(0), "SPUS_CTRL_SIFS_CNT0" },
	{ ABOX_LITE_SPUS_LATENCY_CTRL0, "SPUS_LATENCY_CTRL0" },
	{ ABOX_LITE_SPUS_LATENCY_CTRL0 + 4, "SPUS_LATENCY_CTRL1" },
	{ ABOX_LITE_SPUS_SBANK_RDMA(0), "SPUS_SBANK_RDMA0" },
	{ ABOX_LITE_SPUS_SBANK_MIXP, "SPUS_SBANK_MIXP" },
	{ ABOX_LITE_SPUS_SBANK_STMIX, "SPUS_SBANK_STMIX" },
	{ 0x0c20 + ABOX_LITE_UAIF_CTRL0, "UAIF1_CTRL0" },
	{ 0x0c20 + ABOX_LITE_UAIF_CTRL1, "UAIF1_CTRL1" },
	{ 0x0c20 + ABOX_LITE_UAIF_CTRL2, "UAIF1_CTRL2" },
	{ 0x0c20 + ABOX_LITE_UAIF_STATUS, "UAIF1_STATUS" },
	{ 0x1000 + ABOX_LITE_DMA_CTRL, "RDMA0_CTRL0" },
	{ 0x1000 + ABOX_LITE_DMA_BUF_CTRL, "RDMA0_BUF_CTRL" },
	{ 0x1000 + ABOX_LITE_DMA_BUF_STR, "RDMA0_BUF_STR" },
	{ 0x1000 + ABOX_LITE_DMA_BUF_END, "RDMA0_BUF_END" },
	{ 0x1000 + ABOX_LITE_DMA_BUF_OFFSET, "RDMA0_BUF_OFFSET" },
	{ 0x1000 + ABOX_LITE_DMA_STR_POINT, "RDMA0_STR_POINT" },
	{ 0x1000 + ABOX_LITE_DMA_VOL_FACTOR, "RDMA0_VOL_FACTOR" },
	{ 0x1000 + ABOX_LITE_DMA_SBANK_LIMIT, "RDMA0_SBANK_LIMIT" },
	{ 0x1000 + ABOX_LITE_DMA_BIT_CTRL, "RDMA0_BIT_CTRL" },
	{ 0x1000 + ABOX_LITE_DMA_RAW_CNT, "RDMA0_RAW_CNT" },
	{ 0x1000 + ABOX_LITE_DMA_STATUS, "RDMA0_STATUS" },
	{ 0x1000 + ABOX_LITE_DMA_STATUS_ADD, "RDMA0_STATUS_ADD" },
	{ ABOX_LITE_SIDETONE_CTRL, "SIDETONE_CTRL" },
};

static void tone_diag_cmu(struct tone *t, const char *when);

/* Read-only register dump of the path (abox_soc_4.h registers) */
static void tone_diag(struct tone *t, const char *when)
{
	unsigned int i;
	u32 val;
	int err;

	if (!diag)
		return;
	for (i = 0; i < ARRAY_SIZE(tone_diag_regs); i++) {
		err = abox_lite_diag_read(t->abox, tone_diag_regs[i].reg, &val);
		dev_info(t->dev, "diag %s: %#06x %-24s %#010x%s\n", when,
			 tone_diag_regs[i].reg, tone_diag_regs[i].name, val,
			 err ? " (not read)" : "");
	}
	tone_diag_cmu(t, when);
}

/*
 * CMU_AUD (0x18c00000) registers on the ABOX DMA master path, from the
 * vendor cmucal-sfr.c (CLK_CON_GAT_CLK_BLK_AUD_UID_*, QCH_CON_*,
 * MEMPG_CON_*, CLK_CON_MUX/DIV) and the pmucal aud_save list, which reads
 * every one of them (QCH_CON and MEMPG as SAVE_RESTORE, the DBG_NFO
 * Q-channel states at QCH_CON + 0x4000 as PMUCAL_READ) before each power
 * down (flexpmu_cal_local_s5e9925.h:50-269).
 */
static const struct {
	unsigned int off;
	const char *name;
} tone_cmu_regs[] = {
	{ 0x0100, "PLL_CON0_PLL_AUD" },
	{ 0x0620, "PLL_CON0_MUX_CLKCMU_AUD_CPU_USER" },
	{ 0x0630, "PLL_CON0_MUX_CLKCMU_AUD_NOC_USER" },
	{ 0x0800, "CONTROLLER_OPTION" },
	{ 0x0850, "HCHGEN_CLKMUX" },
	{ 0x1004, "MUX_CLK_AUD_CPU" },
	{ 0x100c, "MUX_CLK_AUD_NOC" },
	{ 0x1804, "DIV_CLK_AUD_CPU_ACP" },
	{ 0x1828, "DIV_CLK_AUD_NOC" },
	{ 0x2000, "GAT ABOX ACLK" },
	{ 0x2044, "GAT ABOX XCLK0" },
	{ 0x2048, "GAT ABOX XCLK1" },
	{ 0x204c, "GAT ABOX XCLK2" },
	{ 0x202c, "GAT ABOX C2A0" },
	{ 0x2030, "GAT ABOX C2A1" },
	{ 0x2034, "GAT ABOX CCLK_ASB" },
	{ 0x20b0, "GAT ABOX ACLK_ASB" },
	{ 0x2070, "GAT ABOX ACLK_ACP" },
	{ 0x20b4, "GAT ABOX CCLK_ACP" },
	{ 0x2064, "GAT AXI_US_32TO128 ACLK" },
	{ 0x209c, "GAT LH_QDI_SI_D_AUD" },
	{ 0x2180, "GAT SMMU_AUD CLK_S1" },
	{ 0x2184, "GAT SMMU_AUD CLK_S2" },
	{ 0x218c, "GAT TREX_AUD CLK" },
	{ 0x20b8, "GAT PPMU_AUD ACLK" },
	{ 0x20d0, "GAT RSTNSYNC CPU_ACLK" },
	{ 0x21b8, "GAT RSTNSYNC CPU_ACP" },
	{ 0x20ec, "GAT RSTNSYNC NOCD" },
	{ 0x3080, "QCH ABOX ACLK" },
	{ 0x30d4, "QCH ABOX XCLK0" },
	{ 0x30d8, "QCH ABOX XCLK1" },
	{ 0x30dc, "QCH ABOX XCLK2" },
	{ 0x30a4, "QCH ABOX C2A0" },
	{ 0x30a8, "QCH ABOX C2A1" },
	{ 0x30ac, "QCH ABOX CCLK_ASB" },
	{ 0x3160, "QCH ABOX ACLK_ASB" },
	{ 0x315c, "QCH ABOX ACLK_ACP" },
	{ 0x3164, "QCH ABOX CCLK_ACP" },
	{ 0x30c0, "QCH ABOX L2" },
	{ 0x30f8, "QCH LH_QDI_SI_D_AUD" },
	{ 0x313c, "QCH SMMU_AUD S1" },
	{ 0x3140, "QCH SMMU_AUD S2" },
	{ 0x3148, "QCH TREX_AUD" },
	{ 0x7080, "DBG_NFO QCH ABOX ACLK" },
	{ 0x70d4, "DBG_NFO QCH ABOX XCLK0" },
	{ 0x70d8, "DBG_NFO QCH ABOX XCLK1" },
	{ 0x70dc, "DBG_NFO QCH ABOX XCLK2" },
	{ 0x70a4, "DBG_NFO QCH ABOX C2A0" },
	{ 0x70a8, "DBG_NFO QCH ABOX C2A1" },
	{ 0x70ac, "DBG_NFO QCH ABOX CCLK_ASB" },
	{ 0x7160, "DBG_NFO QCH ABOX ACLK_ASB" },
	{ 0x715c, "DBG_NFO QCH ABOX ACLK_ACP" },
	{ 0x7164, "DBG_NFO QCH ABOX CCLK_ACP" },
	{ 0x70b4, "DBG_NFO QCH ABOX CPU0" },
	{ 0x70c0, "DBG_NFO QCH ABOX L2" },
	{ 0x70f8, "DBG_NFO QCH LH_QDI_SI_D_AUD" },
	{ 0x713c, "DBG_NFO QCH SMMU_AUD S1" },
	{ 0x7140, "DBG_NFO QCH SMMU_AUD S2" },
	{ 0x7148, "DBG_NFO QCH TREX_AUD" },
	{ 0x3018, "MEMPG_CON_ABOX_0" },
	{ 0x301c, "MEMPG_CON_ABOX_1" },
	{ 0x3020, "MEMPG_CON_ABOX_10" },
	{ 0x3024, "MEMPG_CON_ABOX_15" },
	{ 0x3028, "MEMPG_CON_ABOX_16" },
	{ 0x302c, "MEMPG_CON_ABOX_17" },
	{ 0x3030, "MEMPG_CON_ABOX_2" },
	{ 0x3034, "MEMPG_CON_ABOX_3" },
	{ 0x3038, "MEMPG_CON_ABOX_4" },
	{ 0x303c, "MEMPG_CON_ABOX_5" },
	{ 0x3040, "MEMPG_CON_ABOX_6" },
	{ 0x3044, "MEMPG_CON_ABOX_7" },
	{ 0x3048, "MEMPG_CON_ABOX_8" },
	{ 0x304c, "MEMPG_CON_ABOX_9" },
	{ 0x305c, "MEMPG_CON_SMMU_AUD_12" },
};

/* The bus-path Q-channels fix_cmu_qch forces (QCH_CON: ENABLE 0, CLOCK_REQ 1) */
static const unsigned int tone_cmu_qch[] = {
	0x3080, 0x30d4, 0x30d8, 0x30dc, 0x30a4, 0x30a8, 0x30ac, 0x3160,
	0x315c, 0x3164, 0x30f8, 0x313c, 0x3140, 0x3148,
};

static int tone_map_cmu(struct tone *t)
{
	struct device_node *np;

	if (t->cmu)
		return 0;
	np = of_find_compatible_node(NULL, NULL, "samsung,exynos2200-cmu-aud");
	if (!np)
		return -ENODEV;
	t->cmu = of_iomap(np, 0);
	of_node_put(np);
	return t->cmu ? 0 : -ENOMEM;
}

static void tone_diag_cmu(struct tone *t, const char *when)
{
	unsigned int i;

	if (!diag || !diag_cmu || !READ_ONCE(t->abox->powered))
		return;
	if (tone_map_cmu(t)) {
		dev_err(t->dev, "diag: no CMU_AUD node\n");
		return;
	}
	for (i = 0; i < ARRAY_SIZE(tone_cmu_regs); i++)
		dev_info(t->dev, "diag %s: CMU_AUD %#06x %-32s %#010x\n", when,
			 tone_cmu_regs[i].off, tone_cmu_regs[i].name,
			 readl(t->cmu + tone_cmu_regs[i].off));
	/* abox_core.c:151 reads 0x400 (core standby), abox.c:2526 reads 0x404 */
	dev_info(t->dev, "diag %s: SYSREG_AUD 0x400 CA32 standby %#010x\n", when,
		 abox_lite_sysreg_read(t->abox, 0x400));
	dev_info(t->dev, "diag %s: SYSREG_AUD 0x404 CA32_CON1     %#010x\n", when,
		 abox_lite_sysreg_read(t->abox, 0x404));
}

/* The fix candidates, after stage 4, before RDMA0 starts */
static void tone_fixes(struct tone *t)
{
	struct abox_lite *abox = t->abox;
	u32 ctrl = t->rdma->ctrl;

	if (fix_buf_update) {
		/* soc_4.h ABOX_DMA_BUF_UPDATE; no vendor AP code writes it (firmware's) */
		dev_info(t->dev, "fix: RDMA0 BUF_CTRL BUF_UPDATE\n");
		abox_lite_write(abox, 0x1000 + ABOX_LITE_DMA_BUF_CTRL, BIT(0),
				"RDMA0 BUF_CTRL");
	}
	if (fix_sidetone_width) {
		/* abox_cmpnt.c:456-459 format_put_ipc() for SET_SIFS0_FORMAT */
		dev_info(t->dev, "fix: SIDETONE_CTRL OUT_BITWIDTH %u bit\n", TONE_SLOT_WIDTH);
		abox_lite_write(abox, ABOX_LITE_SIDETONE_CTRL,
				FIELD_PREP(ABOX_LITE_SDTN_OUT_BITWIDTH, TONE_SLOT_WIDTH / 8 - 1),
				"SIDETONE_CTRL");
	}
	if (fix_spus_flush) {
		/* abox.c: abox_cleanup_spus_flush() (4.0.0 cleanup) */
		dev_info(t->dev, "fix: SPUS flush\n");
		abox_lite_write(abox, ABOX_LITE_SPUS_CTRL_FLUSH,
				ABOX_LITE_MIXP_LD_FLUSH | ABOX_LITE_MIXP_FLUSH |
				ABOX_LITE_STMIX_LD_FLUSH | ABOX_LITE_STMIX_FLUSH |
				ABOX_LITE_SIFS_FLUSH(1) | ABOX_LITE_SIFS_FLUSH(2) |
				ABOX_LITE_SIFS_FLUSH(3) | ABOX_LITE_SIFS_FLUSH(4) |
				ABOX_LITE_SIFS_FLUSH(5) | ABOX_LITE_SIFS_FLUSH(6),
				"SPUS_CTRL_FLUSH");
	}
	if (fix_axcache >= 0 && fix_axcache <= 15) {
		dev_info(t->dev, "fix: RDMA0 AXCACHE %#x\n", fix_axcache);
		ctrl = (ctrl & ~ABOX_LITE_DMA_AXCACHE) |
		       FIELD_PREP(ABOX_LITE_DMA_AXCACHE, fix_axcache);
	}
	if (fix_burst1) {
		dev_info(t->dev, "fix: RDMA0 BURST_LEN 1\n");
		ctrl = (ctrl & ~ABOX_LITE_DMA_BURST_LEN) |
		       FIELD_PREP(ABOX_LITE_DMA_BURST_LEN, 1);
	}
	if (ctrl != t->rdma->ctrl) {
		abox_lite_write(abox, 0x1000 + ABOX_LITE_DMA_CTRL, ctrl, "RDMA0 CTRL");
		t->rdma->ctrl = ctrl;
	}
	if (fix_qch_bus) {
		/* enum qchannel (abox.h:322-340); the vendor writes only BCLK_UAIFn and CCLK_ACP */
		dev_info(t->dev, "fix: Q-channels ACLK, XCLK0-2 disabled\n");
		abox_lite_update(abox, ABOX_LITE_QCHANNEL_DISABLE,
				 ABOX_LITE_QCH_ACLK | ABOX_LITE_QCH_XCLK(0) |
				 ABOX_LITE_QCH_XCLK(1) | ABOX_LITE_QCH_XCLK(2),
				 ABOX_LITE_QCH_ACLK | ABOX_LITE_QCH_XCLK(0) |
				 ABOX_LITE_QCH_XCLK(1) | ABOX_LITE_QCH_XCLK(2),
				 "QCHANNEL_DISABLE bus");
		t->qch_bus = true;
	}
	if (fix_qch_acp) {
		/* abox.c:3298-3322: 4.0.1 disables the CCLK_ACP Q-channel before the DSP goes down */
		dev_info(t->dev, "fix: Q-channel CCLK_ACP disabled\n");
		abox_lite_update(abox, ABOX_LITE_QCHANNEL_DISABLE, ABOX_LITE_QCH_CCLK_ACP,
				 ABOX_LITE_QCH_CCLK_ACP, "QCHANNEL_DISABLE CCLK_ACP");
		t->qch_acp = true;
	}
	if (fix_acp_inactive) {
		/* abox.c:2517-2532 abox_control_acp(false): AINACT set, as with the DSP off */
		u32 v = abox_lite_sysreg_read(abox, 0x404);

		dev_info(t->dev, "fix: SYSREG_AUD 0x404 AINACT set (was %#x)\n", v);
		abox_lite_sysreg_write(abox, 0x404, v | BIT(16));
		t->acp_inactive = true;
	}
	if (fix_cmu_qch) {
		unsigned int i;

		if (!tone_map_cmu(t)) {
			/*
			 * QCH_CON ENABLE 0, CLOCK_REQ 1: the clock stays requested
			 * (cmucal-qch.c fields; cal-if ra.c forces CLOCK_REQ the same
			 * way when a Q-channel vclk is enabled with ENABLE clear).
			 */
			for (i = 0; i < ARRAY_SIZE(tone_cmu_qch); i++) {
				t->cmu_saved[i] = readl(t->cmu + tone_cmu_qch[i]);
				u32 v = (t->cmu_saved[i] & ~BIT(0)) | BIT(1);

				abox_lite_trace(abox, "write CMU_AUD %#x = %#x",
						tone_cmu_qch[i], v);
				writel(v, t->cmu + tone_cmu_qch[i]);
			}
			t->cmu_forced = true;
			dev_info(t->dev, "fix: %zu CMU_AUD Q-channels forced on\n",
				 ARRAY_SIZE(tone_cmu_qch));
		}
	}
	if (fix_sifs_cnt) {
		/* abox_cmpnt.c:3264-3307 sifsx_cnt_val(), set_cnt_val() */
		dev_info(t->dev, "fix: SIFS0 count %u\n", fix_sifs_cnt);
		abox_lite_write(abox, ABOX_LITE_SPUS_SIFS_CNT(TONE_SIFS),
				fix_sifs_cnt & ABOX_LITE_SIFS_CNT_MASK,
				"SPUS_CTRL_SIFS_CNT0");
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
	bool diag_done;
	s64 us;
	u32 status;
	int err;

	dev_info(t->dev, "stage 6: UAIF1 SPK_ENABLE\n");
	err = abox_lite_uaif_enable(t->uaif, false, true);
	if (err)
		return;

	if (errata)
		tone_errata(t);

	tone_diag(t, "before start");
	dev_info(t->dev, "stage 6: RDMA0 enable, %u ms at -%u dBFS, slots %#x\n",
		 duration_ms, level_db, slot_mask);
	err = abox_lite_dma_start(t->rdma, true);
	start = ktime_get();
	if (err)
		dev_err(t->dev, "stage 6: RDMA0 did not start (no PROGRESS)\n");
	tone_diag(t, "after start");
	diag_done = false;

	do {
		msleep(50);
		abox_lite_dma_status(t->rdma, &status);
		now = ktime_get();
		pos = abox_lite_dma_status_to_pos(t->rdma, status);
		total += (pos + t->bytes - last) % t->bytes;
		last = pos;
		dev_info(t->dev, "stage 6: %lld ms: STATUS %#010x, position %zu\n",
			 ktime_ms_delta(now, start), status, pos);
		if (!diag_done && ktime_ms_delta(now, start) >= 500) {
			tone_diag(t, "500 ms");
			diag_done = true;
		}
	} while (ktime_ms_delta(now, start) < duration_ms);

	us = ktime_us_delta(now, start);
	dev_info(t->dev, "stage 6: %zu bytes in %lld us: %llu frames/s (48000 expected)\n",
		 total, us, us ? div64_u64((u64)total * USEC_PER_SEC, (u64)us * frame_bytes) : 0);

	abox_lite_dma_stop(t->rdma, true);
	tone_diag(t, "after stop");
	abox_lite_uaif_enable(t->uaif, false, false);
	dev_info(t->dev, "stage 6: tone stopped\n");
}

static void tone_undo(struct tone *t)
{
	if (t->dma_setup && READ_ONCE(t->abox->powered))
		abox_lite_dma_stop(t->rdma, true);
	t->dma_setup = false;
	if (t->qch_bus && READ_ONCE(t->abox->powered)) {
		usleep_range(10000, 11000);
		abox_lite_update(t->abox, ABOX_LITE_QCHANNEL_DISABLE,
				 ABOX_LITE_QCH_ACLK | ABOX_LITE_QCH_XCLK(0) |
				 ABOX_LITE_QCH_XCLK(1) | ABOX_LITE_QCH_XCLK(2), 0,
				 "QCHANNEL_DISABLE bus");
	}
	t->qch_bus = false;
	if (t->qch_acp && READ_ONCE(t->abox->powered)) {
		usleep_range(10000, 11000);
		abox_lite_update(t->abox, ABOX_LITE_QCHANNEL_DISABLE,
				 ABOX_LITE_QCH_CCLK_ACP, 0, "QCHANNEL_DISABLE CCLK_ACP");
	}
	t->qch_acp = false;
	if (t->acp_inactive && READ_ONCE(t->abox->powered))
		abox_lite_sysreg_write(t->abox, 0x404,
				       abox_lite_sysreg_read(t->abox, 0x404) & ~BIT(16));
	t->acp_inactive = false;
	if (t->cmu_forced && READ_ONCE(t->abox->powered)) {
		unsigned int i;

		for (i = 0; i < ARRAY_SIZE(tone_cmu_qch); i++)
			writel(t->cmu_saved[i], t->cmu + tone_cmu_qch[i]);
	}
	t->cmu_forced = false;
	if (t->routed)
		abox_lite_unroute_playback(t->abox, TONE_RDMA, TONE_SIFS, TONE_UAIF);
	t->routed = false;
	if (t->uaif_setup)
		abox_lite_uaif_teardown(t->uaif);
	t->uaif_setup = false;
	if (t->map_window) {
		t->map_window(0, 0, NULL);
		symbol_put(exynos2200_sysmmu_aud_map_window);
		t->map_window = NULL;
		dma_free_coherent(t->dev, SZ_1M, t->buf, t->addr);
	} else if (t->win_page) {
		dma_unmap_page(t->dev, t->addr, t->bytes, DMA_TO_DEVICE);
		__free_pages(t->win_page, t->win_order);
		t->win_page = NULL;
	} else if (t->buf) {
		dma_free_coherent(t->dev, t->bytes, t->buf, t->addr);
	}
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

/*
 * fix_buf_window: pages whose physical address lies in 0x80000000-
 * 0x9fffffff, where every stock ABOX DMA buffer IOVA is (abox.h:38-60:
 * IOVA_DRAM_FIRMWARE 0x80000000, IOVA_RDMA_BUFFER 0x91000000 + n MiB). With
 * the SysMMU in bypass (or WS-I's identity table) the bus address is the
 * physical one. Allocates until a block lands there, then frees the rest.
 */
static int tone_alloc_window(struct tone *t)
{
	struct page *pages[64];
	unsigned int i, n = 0;
	dma_addr_t addr;
	phys_addr_t pa;
	struct page *p;

	t->win_order = get_order(t->bytes);
	for (i = 0; i < ARRAY_SIZE(pages); i++) {
		p = alloc_pages(GFP_KERNEL | __GFP_NOWARN | __GFP_NORETRY, t->win_order);
		if (!p)
			break;
		pa = page_to_phys(p);
		if (pa >= 0x80000000ULL && pa + t->bytes <= 0xa0000000ULL) {
			t->win_page = p;
			break;
		}
		pages[n++] = p;
	}
	while (n--)
		__free_pages(pages[n], t->win_order);
	if (!t->win_page) {
		dev_err(t->dev, "stage 1: no free block in 0x80000000-0x9fffffff after %u tries\n", i);
		return -ENOMEM;
	}
	addr = dma_map_page(t->dev, t->win_page, 0, t->bytes, DMA_TO_DEVICE);
	if (dma_mapping_error(t->dev, addr)) {
		__free_pages(t->win_page, t->win_order);
		t->win_page = NULL;
		return -ENOMEM;
	}
	t->addr = addr;
	t->buf = page_address(t->win_page);
	dev_info(t->dev, "stage 1: window buffer at physical %pa, bus %pad (after %u tries)\n",
		 &pa, &t->addr, i + 1);
	return 0;
}

/*
 * iova_window (WS-I): a 1 MiB aligned buffer mapped by the audio SysMMU
 * (exynos2200-sysmmu-aud mode=4) at IOVA 0x91000000, the stock RDMA0
 * buffer address (abox.h IOVA_RDMA_BUFFER(0)); BUF_STR gets the IOVA.
 */
static int tone_alloc_iova(struct tone *t)
{
	int (*map)(phys_addr_t phys, size_t size, u32 *iova);
	u32 iova;
	int err;

	t->buf = dma_alloc_coherent(t->dev, SZ_1M, &t->addr, GFP_KERNEL);
	if (!t->buf)
		return -ENOMEM;
	if (!IS_ALIGNED(t->addr, SZ_1M)) {
		dev_err(t->dev, "stage 1: iova_window: buffer %pad not 1 MiB aligned\n",
			&t->addr);
		dma_free_coherent(t->dev, SZ_1M, t->buf, t->addr);
		t->buf = NULL;
		return -EINVAL;
	}
	map = symbol_get(exynos2200_sysmmu_aud_map_window);
	if (!map) {
		dev_err(t->dev, "stage 1: iova_window: load exynos2200-sysmmu-aud mode=4 first\n");
		dma_free_coherent(t->dev, SZ_1M, t->buf, t->addr);
		t->buf = NULL;
		return -ENODEV;
	}
	err = map(t->addr, SZ_1M, &iova);
	if (err) {
		symbol_put(exynos2200_sysmmu_aud_map_window);
		dma_free_coherent(t->dev, SZ_1M, t->buf, t->addr);
		t->buf = NULL;
		return err;
	}
	t->map_window = map;
	t->hw_addr = iova;
	dev_info(t->dev, "stage 1: iova_window: buffer physical %pad, IOVA %pad (BUF_STR %#x, STATUS_ADD then %#x)\n",
		 &t->addr, &t->hw_addr, iova, (u32)(BIT(31) | (iova >> 4)));
	return 0;
}

static int tone_run(struct tone *t)
{
	struct abox_lite_uaif_cfg cfg = {
		/* UAIF1 drives BCLK and LRCLK (its own view: BP_FP) */
		.daifmt = SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_NB_NF |
			  SND_SOC_DAIFMT_BP_FP,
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
	if (iova_window) {
		err = tone_alloc_iova(t);
		if (err)
			return err;
	} else if (fix_buf_window) {
		err = tone_alloc_window(t);
		if (err)
			return err;
	} else {
		t->buf = dma_alloc_coherent(t->dev, t->bytes, &t->addr, GFP_KERNEL);
		if (!t->buf)
			return -ENOMEM;
	}
	if (!t->map_window)
		t->hw_addr = t->addr;
	if (upper_32_bits(t->addr + t->bytes - 1)) {
		dev_err(t->dev, "stage 1: buffer %pad above 4 GiB\n", &t->addr);
		return -EINVAL;
	}
	tone_fill(t, tone_gain[level_db - 20]);
	if (t->win_page)
		dma_sync_single_for_device(t->dev, t->addr, t->bytes, DMA_TO_DEVICE);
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
	err = abox_lite_dma_setup(t->rdma, t->hw_addr, t->bytes, t->period_bytes,
				  &fmt, TONE_SLOT_WIDTH);
	if (err) {
		dev_err(t->dev, "stage 4: %d\n", err);
		return err;
	}
	t->dma_setup = true;
	dev_info(t->dev, "stage 4: done\n");
	if (stop_after < 5)
		return 0;

	tone_fixes(t);

	if (stop_after == 5) {
		dev_info(t->dev, "stage 5: RDMA0 enable with UAIF1 off\n");
		tone_diag(t, "before start");
		err = abox_lite_dma_start(t->rdma, true);
		tone_diag(t, "after start");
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
	dev_info(t->dev, "stage 0: diag=%d fix_buf_update=%d fix_sidetone_width=%d fix_spus_flush=%d fix_axcache=%d fix_burst1=%d fix_qch_bus=%d fix_sifs_cnt=%u\n",
		 diag, fix_buf_update, fix_sidetone_width, fix_spus_flush,
		 fix_axcache, fix_burst1, fix_qch_bus, fix_sifs_cnt);
	dev_info(t->dev, "stage 0: diag_cmu=%d fix_qch_acp=%d fix_acp_inactive=%d fix_buf_window=%d fix_cmu_qch=%d iova_window=%d\n",
		 diag_cmu, fix_qch_acp, fix_acp_inactive, fix_buf_window, fix_cmu_qch,
		 iova_window);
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
	if (t->cmu)
		iounmap(t->cmu);
	put_device(t->dev);
}
module_exit(tone_exit);

MODULE_DESCRIPTION("Exynos2200 ABOX lite A2 test tone (no ALSA)");
MODULE_LICENSE("GPL");
MODULE_IMPORT_NS(ABOX_LITE_NS);
