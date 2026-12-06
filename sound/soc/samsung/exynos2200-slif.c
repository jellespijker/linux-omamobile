// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos2200 Serial LIF: the digital microphone interface of the Galaxy S22
 *
 * The Serial LIF (SLIF 1.1.2, 0x18f50000) takes up to three PDM microphones
 * through the VTS block's pads (gpv0-0..5), decimates them in three DMIC_AUD
 * blocks (0x18f60000, 0x18f70000, 0x18f80000) and sends the samples to ABOX
 * UAIF6 as TDM, as bit and frame clock master. It is a codec with one capture
 * DAI. It sits in the AUD power domain, but its microphone clocks (CMU_VTS),
 * its pads (GPIO_VTS) and their routing (SYSREG_VTS) are in the VTS domain,
 * so it attaches itself to both.
 *
 * Every register value and the order of the accesses follow the Samsung
 * vendor driver of the S22 kernel (sound/soc/samsung/slif/ and vts/ of the
 * s5e9925 tree, CONFIG_SND_SOC_SAMSUNG_SLIF_VERSION=0x10102 and
 * CONFIG_SND_SOC_SAMSUNG_VTS_V2); "V" below is that tree's sound/soc/samsung/.
 * The VTS firmware is never booted: on that path the vendor VTS driver only
 * powers its domain (V vts/vts.c: vts_runtime_resume()). The bring-up runs in
 * stages, as the vendor's slif_soc_startup(), slif_soc_hw_params() and
 * slif_soc_dma_en() (V slif/slif_soc.c) do them:
 *
 *  1. power:   the AUD domain, then the VTS domain, through runtime PM of the
 *              two genpd devices (slif_soc_startup: pm_runtime_get_sync() of
 *              the SLIF, then of the VTS device). No register access.
 *  2. clocks:  clk_prepare_enable() of mux_serial_lif, mux_dmic_aud0 and
 *              mux_dmic_aud1 (slif_soc_mux_clk_enable()), then 73.728 MHz on
 *              clk_slif_src, mux_dmic_aud and mux_serial_lif
 *              (slif_soc_startup()). CMU writes through the clock framework.
 *  3. regs:    the first SLIF writes: the register shadow is written back
 *              (slif_restore_register(): regcache_sync() of the three
 *              DMIC_AUD maps, then of the SFR map; only values that differ
 *              from the reset values of V slif/slif.c: slif_reg_defaults[]
 *              and slif_reg_dmic_aud_defaults[]). With the vendor defaults
 *              (slif_soc_set_default_gain(), slif.h SLIF_DEFAULT_*) that is
 *              per DMIC_AUD: CONTROL 0x8f2300cc (the vendor's 0x8c6300cc
 *              with more gain, see slif_dm_regs[]), GAIN_MODE 0x1717,
 *              MAX_SCALE_GAIN 0x85; and CHANNEL_MAP 0x73516420, stock's
 *              "VTS Channel Map0..7" = 0 2 4 6 1 5 3 7 (vendor
 *              etc/mixer_paths.xml), so TDM slots 0, 1 and 2 carry DMIC1,
 *              DMIC2 and DMIC3.
 *  4. pads:    the pinctrl state "active" (the pads of all three
 *              microphones; the vendor selects vts dmicN_default per
 *              microphone in vts_port_cfg(), V vts/vts_res.c). GPIO_VTS
 *              writes. With the card, DAPM switches the microphone bias
 *              (micbias-supply) on in this window; the self test does it
 *              here.
 *  5. params:  CONFIG_MASTER/CONFIG_SLAVE OP_D = 1 (16 bit) and OP_C =
 *              slots - 1, DMIC_AUD CONTROL SYS_SEL from the rate, the
 *              clock rates of V slif/slif_clk_table.c (48 kHz: dmic_aud
 *              12.288 MHz, dmic_aud_div2 3.072 MHz, serial_lif 6.144 MHz x
 *              slots / 8), dmic_aud_div2 and serial_lif enabled
 *              (slif_soc_hw_params()).
 *  6. config:  slif_soc_dma_en(1), first half: CONFIG_MASTER polarity
 *              (slif_soc_set_fmt_master()), CONFIG_DONE MASTER_CONFIG and
 *              ALL_CONFIG, SYSREG_VTS SEL_PAD_AUD = 7, SEL_PDM_REQ = 7,
 *              SEL_PDM = 0 (vts_set_sel_pad()), SYSREG_AUD 0x520 = 7
 *              (abox_write_sysreg(0x7, 0x520)), PMU 0x30a0 bit 11, the VTS
 *              pads out of retention (vts_pad_retention(false),
 *              V vts/vts_soc_v2.c and vts_soc_v2.h PAD_RETENTION_VTS_OPTION).
 *  7. run:     second half: DMIC_AUD ENABLE = 0xa0030000 for all three
 *              (slif_soc_set_dmic_aud()), CTRL MASTER_IF_EN | SPU_EN
 *              (the bit clock to UAIF6 starts), and INPUT_EN EN0..2 after
 *              "VTS INIT MUTE MS" (250 ms by default; the vendor's
 *              slif_soc_mute_func()), while the decimators settle.
 *
 * Stopping undoes them in the vendor's order (slif_soc_dma_en(0),
 * slif_soc_shutdown()). With the card, stages 1-4 run in the DAI's startup,
 * 5 in hw_params and 6-7 when the capture is unmuted (prepare).
 *
 * Differences from the vendor driver, each on purpose:
 *  - CONFIG_MASTER WS_MODE (bit 20) is set (0x0010200b for the UAIF6 link):
 *    without it UAIF6 never received a frame on the phone; the vendor's
 *    VTS-side Serial LIF reference sets it (see slif_sfr_regs[]).
 *  - "VTS INIT MUTE MS" defaults to 250 ms (vendor default 0; stock never
 *    sets it): the first ~200 ms after the decimators' enable are full
 *    scale, decaying, on this phone.
 *  - DMIC_AUD CONTROL GAIN defaults to 57 (vendor 35), see slif_dm_regs[].
 *  - vts_clk_aud_set_rate(5) in slif_soc_dma_en() sets rates of the VTS
 *    driver's own clocks (stock vts node: clk_sys, dmic_if, dmic_sync), which
 *    feed the VTS DMIC_IF blocks and not this path; the binding has none of
 *    them, so it is not done. vts_set_clk_src() and vts_chk_dmic_clk_mode()
 *    only keep the VTS firmware's state and are not done either.
 *  - The optional "dmic_pad" clock: this kernel's CMU_VTS gates are under
 *    manual control, where the vendor's run in hardware auto gating, so the
 *    VTS glue gate of the AUD DMIC clock to the pads
 *    (CLK_CON_GAT_..._SS_VTS_GLUE_..._DMIC_AUD_DIV2_CLK) is enabled with
 *    dmic_aud_div2. That it is the pads' clock is inferred from its name and
 *    parent.
 *  - Microphone bias: stock switches LDO26 per microphone from the machine
 *    driver (DMIC1..3 widgets, MICBIAS1..3-supply); here it is one DAPM supply
 *    of the codec under three "DMICn Capture Switch" controls.
 *  - The pads: one "active" state for the three microphones; when stopping,
 *    an "idle" state if the device tree has one, and the pinctrl handle is
 *    released, so that the next start writes the pads again after the VTS
 *    domain lost them.
 *
 * Bring-up aids (module parameters): stop_after=N stops after stage N (the
 * card's startup then fails with -ECANCELED and undoes its stages; the self
 * test holds the hardware at stage N); trace_delay_ms=M announces every
 * register, clock, domain and pad access and waits M ms before making it, so
 * that the last line that leaves the phone names an access that hung.
 * debugfs exynos2200-slif/test runs the stages without a card (write N to run
 * up to stage N with 48 kHz, 16 bit, 4 slots; 0 to stop) and regs reads the
 * registers back (only from stage 3, with both domains on): the ones the
 * vendor's debug dump reads (slif_check_reg(): SFR 0x100-0x138 and 0x150,
 * DMIC_AUD 0x0-0x10; SYSREG_AUD 0x504-0x53c), CMU_AUD's muxes, dividers and
 * Q-channels of this path with their DBG_NFO state (read by the vendor's
 * aud_save, cal-if pmucal), and with read_fifo=1 also the MSIF FIFO words
 * 0x200-0x21c, which no vendor code reads. The same readback goes to the log
 * dump_ms and 8 x dump_ms after stage 7, so that a stream that dies early
 * still leaves it. The microphone bias switches are logged.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/kstrtox.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>
#include <linux/soc/samsung/exynos-pmu.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

static unsigned int stop_after;
module_param(stop_after, uint, 0644);
MODULE_PARM_DESC(stop_after, "Stop after this bring-up stage (1-7); 0: run all");

static unsigned int trace_delay_ms;
module_param(trace_delay_ms, uint, 0644);
MODULE_PARM_DESC(trace_delay_ms, "Announce each hardware access and wait this long first");

static bool read_fifo;
module_param(read_fifo, bool, 0644);
MODULE_PARM_DESC(read_fifo, "debugfs regs: also read the MSIF FIFO words (not read by the vendor)");

static unsigned int dump_ms = 20;
module_param(dump_ms, uint, 0644);
MODULE_PARM_DESC(dump_ms, "Log the registers this long and 8x this long after stage 7; 0: never");

/*
 * Experiments, all 0 by default because the vendor's AUD path never sets
 * them: bits ORed into CONFIG_MASTER (0x104) and CTRL (0x100) at stage 6/7.
 * The vendor's VTS-side Serial LIF reference (V vts/vts.c, the commented
 * writes to sfr_slif_vts) uses CONFIG_MASTER 0x00102009, i.e. WS_MODE
 * (bit 20) set, and CTRL 0x1111.
 */
static unsigned int config_master_or;
module_param(config_master_or, uint, 0644);
MODULE_PARM_DESC(config_master_or, "Experiment: OR into CONFIG_MASTER (e.g. 0x100000 WS_MODE, 0x10000 BCLK_SEL)");

static unsigned int ctrl_or;
module_param(ctrl_or, uint, 0644);
MODULE_PARM_DESC(ctrl_or, "Experiment: OR into CTRL at stage 7 (e.g. 0x10 SLAVE_IF_EN)");

static bool test_micbias = true;
module_param(test_micbias, bool, 0644);
MODULE_PARM_DESC(test_micbias, "debugfs test: switch the microphone bias on at stage 4");

/* Serial LIF ("sfr"), V slif/slif.h, SLIF 1.1.2 fields */
#define SLIF_CTRL			0x100
#define  SLIF_CTRL_MASTER_IF_EN		BIT(0)
#define  SLIF_CTRL_SPU_EN		BIT(8)
#define SLIF_CONFIG_MASTER		0x104
#define SLIF_CONFIG_SLAVE		0x108
#define  SLIF_CONFIG_BCLK_POLAR		BIT(24)
#define  SLIF_CONFIG_WS_MODE		BIT(20)
#define  SLIF_CONFIG_WS_POLAR		BIT(8)
#define  SLIF_CONFIG_OP_D		GENMASK(4, 3)
#define  SLIF_CONFIG_OP_C		GENMASK(2, 0)
#define SLIF_CONFIG_DONE		0x10c
#define  SLIF_CONFIG_DONE_ALL		BIT(0)
#define  SLIF_CONFIG_DONE_MASTER	BIT(4)
#define SLIF_SAMPLE_PCNT		0x110
#define SLIF_INPUT_EN			0x114
#define  SLIF_INPUT_EN_DMIC		GENMASK(2, 0)	/* EN0..EN2 */
#define SLIF_VOL_SET(n)			(0x118 + 4 * (n))
#define SLIF_VOL_CHANGE(n)		(0x128 + 4 * (n))
#define SLIF_CHANNEL_MAP		0x138
#define SLIF_DBG_INFO0			0x150
#define SLIF_MSIF_FIFO(n)		(0x200 + 4 * (n))

/* DMIC_AUD decimators, V slif/slif.h "2. DMIC AUD register base" */
#define DMIC_AUD_ENABLE			0x0
#define DMIC_AUD_CONTROL		0x4
#define  DMIC_AUD_CONTROL_HPF_EN	BIT(31)
#define  DMIC_AUD_CONTROL_GAIN		GENMASK(26, 21)
#define  DMIC_AUD_CONTROL_SYS_SEL	GENMASK(14, 12)
#define  DMIC_AUD_CONTROL_HPF_SEL	GENMASK(6, 1)
#define DMIC_AUD_GAIN_MODE		0x8
#define DMIC_AUD_MAX_SCALE_MODE		0xc
#define DMIC_AUD_MAX_SCALE_GAIN		0x10
/* slif_soc_set_dmic_aud(), SLIF 1.1.1 and later */
#define DMIC_AUD_ENABLE_ON		0xa0030000

/* SYSREG_VTS (stock vts "sfr" 0x15310000), V vts/vts_res.c: vts_set_sel_pad() */
#define SYSREG_VTS_SEL_PDM		0x940
#define SYSREG_VTS_SEL_PDM_REQ		0x944
#define SYSREG_VTS_SEL_PAD_AUD		0x1010
#define SYSREG_VTS_SEL_ON		0x7	/* the three pads to AUD */

/* SYSREG_AUD, slif_soc_dma_en(): abox_write_sysreg(0x7, 0x520), meaning unknown */
#define SYSREG_AUD_SLIF			0x520
#define SYSREG_AUD_SLIF_VAL		0x7

/* PMU, V vts/vts_soc_v2.h: PAD_RETENTION_VTS_OPTION, "VTS_OUT : PAD__RTO" */
#define PMU_VTS_OUT			0x30a0
#define  PMU_VTS_OUT_PAD_NORMAL		BIT(11)

#define SLIF_NUM_DMIC			3
#define SLIF_MAX_SLOTS			8
#define SLIF_SRC_RATE			73728000	/* slif_soc_startup() */

enum slif_stage {
	SLIF_STAGE_OFF,
	SLIF_STAGE_POWER,
	SLIF_STAGE_CLOCKS,
	SLIF_STAGE_REGS,
	SLIF_STAGE_PADS,
	SLIF_STAGE_PARAMS,
	SLIF_STAGE_CONFIG,
	SLIF_STAGE_RUN,
};

static const char * const slif_stage_names[] = {
	"off", "power", "clocks", "regs", "pads", "params", "config", "run",
};

/* The SFR registers the driver writes, in address order (regcache_sync()) */
enum slif_sfr {
	SFR_CTRL,
	SFR_CONFIG_MASTER,
	SFR_CONFIG_SLAVE,
	SFR_CONFIG_DONE,
	SFR_INPUT_EN,
	SFR_VOL_SET0,
	SFR_VOL_SET1,
	SFR_VOL_SET2,
	SFR_VOL_SET3,
	SFR_VOL_CHANGE0,
	SFR_VOL_CHANGE1,
	SFR_VOL_CHANGE2,
	SFR_VOL_CHANGE3,
	SFR_CHANNEL_MAP,
	SFR_NUM,
};

struct slif_reg {
	u16 off;
	u32 reset;	/* reset value, V slif/slif.c: slif_reg_defaults[] */
	u32 init;	/* the driver's first value */
};

static const struct slif_reg slif_sfr_regs[SFR_NUM] = {
	[SFR_CTRL]		= { SLIF_CTRL, 0x0, 0x0 },
	/*
	 * WS_MODE (bit 20) set: the vendor's AUD driver never sets it, but
	 * without it UAIF6 (dsp_a) never saw a frame on the phone, and with it
	 * all three microphones recorded (2026-12-04). The vendor's VTS-side
	 * Serial LIF reference sets it too: CONFIG_MASTER 0x00102009 in the
	 * commented sfr_slif_vts writes of V vts/vts.c. For this link the
	 * register reads 0x0010200b from stage 5.
	 */
	[SFR_CONFIG_MASTER]	= { SLIF_CONFIG_MASTER, 0x2010,
				    0x2010 | SLIF_CONFIG_WS_MODE },
	[SFR_CONFIG_SLAVE]	= { SLIF_CONFIG_SLAVE, 0x2010, 0x2010 },
	[SFR_CONFIG_DONE]	= { SLIF_CONFIG_DONE, 0x0, 0x0 },
	[SFR_INPUT_EN]		= { SLIF_INPUT_EN, 0x0, 0x0 },
	[SFR_VOL_SET0]		= { SLIF_VOL_SET(0), 0x800000, 0x800000 },
	[SFR_VOL_SET1]		= { SLIF_VOL_SET(1), 0x800000, 0x800000 },
	[SFR_VOL_SET2]		= { SLIF_VOL_SET(2), 0x800000, 0x800000 },
	[SFR_VOL_SET3]		= { SLIF_VOL_SET(3), 0x800000, 0x800000 },
	[SFR_VOL_CHANGE0]	= { SLIF_VOL_CHANGE(0), 0x1, 0x1 },
	[SFR_VOL_CHANGE1]	= { SLIF_VOL_CHANGE(1), 0x1, 0x1 },
	[SFR_VOL_CHANGE2]	= { SLIF_VOL_CHANGE(2), 0x1, 0x1 },
	[SFR_VOL_CHANGE3]	= { SLIF_VOL_CHANGE(3), 0x1, 0x1 },
	/* stock mixer_paths.xml "VTS Channel Map0..7" = 0 2 4 6 1 5 3 7 */
	[SFR_CHANNEL_MAP]	= { SLIF_CHANNEL_MAP, 0x76543210, 0x73516420 },
};

/* The DMIC_AUD registers kept in the shadow, in address order (ENABLE is not) */
enum slif_dm {
	DM_CONTROL,
	DM_GAIN_MODE,
	DM_MAX_SCALE_MODE,
	DM_MAX_SCALE_GAIN,
	DM_NUM,
};

/*
 * Reset values: V slif/slif.c slif_reg_dmic_aud_defaults[]; first values:
 * slif_soc_set_default_gain() with slif.h SLIF_DEFAULT_CONTROL_DMIC_AUD,
 * SLIF_DEFAULT_GAIN_MODE, SLIF_DEFAULT_MAX_SCALE_GAIN.
 */
static const struct slif_reg slif_dm_regs[DM_NUM] = {
	/*
	 * CONTROL: the vendor default 0x8c6300cc with GAIN (26:21) raised from
	 * 35 to 57. GAIN is read as the VTS DMIC_IF field split: 26:24 in 6 dB
	 * steps, 23:21 in 1 dB steps (V vts/vts.c: DECLARE_TLV_DB_SCALE(0, 6),
	 * "1DB GAIN"; stock mixer_gains.xml never uses a fine value above 5,
	 * as that split implies); inferred, not documented. 35 = 27 dB left a
	 * voice at 30 cm near -42 dBFS on the phone (2026-12-04); 57 = 43 dB,
	 * +16 dB, aims at -25 dBFS. Stock reaches its level through the ABOX
	 * DSP's capture chain, which this port does not run.
	 */
	[DM_CONTROL]		= { DMIC_AUD_CONTROL, 0x84630000, 0x8f2300cc },
	[DM_GAIN_MODE]		= { DMIC_AUD_GAIN_MODE, 0x1818, 0x1717 },
	[DM_MAX_SCALE_MODE]	= { DMIC_AUD_MAX_SCALE_MODE, 0x0, 0x0 },
	[DM_MAX_SCALE_GAIN]	= { DMIC_AUD_MAX_SCALE_GAIN, 0x28, 0x85 },
};

/* V slif/slif_clk_table.c clk_table_normal[], the 16-bit rows */
struct slif_clk_cfg {
	unsigned int rate;
	unsigned long dmic_aud;
	unsigned long dmic_aud_div2;
	unsigned long serial_lif_8ch;	/* for 8 slots; scaled by slots / 8 */
	unsigned int sys_sel;
};

static const struct slif_clk_cfg slif_clk_table[] = {
	{  8000,  2048000, 2048000,  1024000, 2 },
	{ 16000,  4096000, 2048000,  2048000, 1 },
	{ 48000, 12288000, 3072000,  6144000, 0 },
	{ 96000, 24576000, 3072000, 12288000, 5 },
};

enum slif_clk_id {
	CLK_SLIF_SRC,
	CLK_MUX_DMIC_AUD0,
	CLK_MUX_DMIC_AUD1,
	CLK_MUX_DMIC_AUD,
	CLK_DMIC_AUD,
	CLK_DMIC_AUD_DIV2,
	CLK_MUX_SERIAL_LIF,
	CLK_SERIAL_LIF,
	CLK_DMIC_PAD,
	CLK_NUM,
};

static const char * const slif_clk_names[CLK_NUM] = {
	[CLK_SLIF_SRC]		= "clk_slif_src",
	[CLK_MUX_DMIC_AUD0]	= "mux_dmic_aud0",
	[CLK_MUX_DMIC_AUD1]	= "mux_dmic_aud1",
	[CLK_MUX_DMIC_AUD]	= "mux_dmic_aud",
	[CLK_DMIC_AUD]		= "dmic_aud",
	[CLK_DMIC_AUD_DIV2]	= "dmic_aud_div2",
	[CLK_MUX_SERIAL_LIF]	= "mux_serial_lif",
	[CLK_SERIAL_LIF]	= "serial_lif",
	[CLK_DMIC_PAD]		= "dmic_pad",
};

/* slif_soc_mux_clk_enable() order, and slif_soc_div_clk_enable()'s */
static const enum slif_clk_id slif_mux_clks[] = {
	CLK_MUX_SERIAL_LIF, CLK_MUX_DMIC_AUD0, CLK_MUX_DMIC_AUD1,
};

static const enum slif_clk_id slif_div_clks[] = {
	CLK_DMIC_AUD_DIV2, CLK_SERIAL_LIF, CLK_DMIC_PAD,
};

struct slif {
	struct device *dev;
	void __iomem *sfr_base;
	void __iomem *dm_base[SLIF_NUM_DMIC];
	struct regmap *sysreg_vts;
	struct regmap *sysreg_aud;
	struct regmap *pmu;
	struct clk *clks[CLK_NUM];
	struct dev_pm_domain_list *pds;
	struct pinctrl *pinctrl;
	struct regmap *cmu_aud;		/* optional, readback only */
	struct regulator *micbias;
	bool micbias_on;
	bool test_micbias_on;
	struct dentry *debugfs;
	struct delayed_work dump_work;
	unsigned int dumps;
	struct delayed_work mute_work;
	unsigned int mute_ms;

	/* Serialises the stages, the shadow and the controls */
	struct mutex lock;
	enum slif_stage stage;
	bool live;		/* the shadow is in the hardware (stages 3-7) */
	bool div_clks_on;
	bool card_open;
	bool test_open;
	unsigned int fmt;
	unsigned int tdm_slots;
	const struct slif_clk_cfg *cfg;
	unsigned int slots;

	u32 sfr[SFR_NUM];
	u32 dm[SLIF_NUM_DMIC][DM_NUM];
};

/* ---- traced accesses ---- */

static void slif_announce(struct slif *slif, const char *fmt, ...)
	__printf(2, 3);

static void slif_announce(struct slif *slif, const char *fmt, ...)
{
	struct va_format vaf;
	va_list args;

	if (!trace_delay_ms)
		return;

	va_start(args, fmt);
	vaf.fmt = fmt;
	vaf.va = &args;
	dev_info(slif->dev, "trace: %pV\n", &vaf);
	va_end(args);
	msleep(trace_delay_ms);
}

static void slif_writel(struct slif *slif, void __iomem *base, const char *blk,
			u32 off, u32 val)
{
	slif_announce(slif, "write %s+0x%03x = 0x%08x", blk, off, val);
	writel(val, base + off);
}

static u32 slif_readl(struct slif *slif, void __iomem *base, const char *blk,
		      u32 off)
{
	u32 val;

	slif_announce(slif, "read %s+0x%03x", blk, off);
	val = readl(base + off);
	if (trace_delay_ms)
		dev_info(slif->dev, "trace: read %s+0x%03x: 0x%08x\n", blk, off, val);
	return val;
}

static int slif_sys_write(struct slif *slif, struct regmap *map,
			  const char *blk, u32 off, u32 val)
{
	int ret;

	slif_announce(slif, "write %s+0x%04x = 0x%08x", blk, off, val);
	ret = regmap_write(map, off, val);
	if (ret)
		dev_err(slif->dev, "%s+0x%04x: write failed: %d\n", blk, off, ret);
	return ret;
}

/* vts_set_sel_pad() reads each of its writes back */
static void slif_sys_readback(struct slif *slif, struct regmap *map,
			      const char *blk, u32 off)
{
	unsigned int val;

	slif_announce(slif, "read %s+0x%04x", blk, off);
	if (!regmap_read(map, off, &val))
		dev_info(slif->dev, "%s+0x%04x: 0x%08x\n", blk, off, val);
}

static const char *const slif_dm_blk[SLIF_NUM_DMIC] = {
	"DMIC_AUD0", "DMIC_AUD1", "DMIC_AUD2",
};

/* ---- register shadow ---- */

static void slif_sfr_hw(struct slif *slif, enum slif_sfr r)
{
	slif_writel(slif, slif->sfr_base, "SLIF", slif_sfr_regs[r].off,
		    slif->sfr[r]);
}

/* regmap_write(): the shadow always, the hardware while live */
static void slif_sfr_write(struct slif *slif, enum slif_sfr r, u32 val)
{
	slif->sfr[r] = val;
	if (slif->live)
		slif_sfr_hw(slif, r);
}

/* regmap_update_bits(): the hardware only on a change */
static void slif_sfr_update(struct slif *slif, enum slif_sfr r, u32 mask, u32 val)
{
	u32 new = (slif->sfr[r] & ~mask) | (val & mask);

	if (new == slif->sfr[r])
		return;
	slif_sfr_write(slif, r, new);
}

static void slif_dm_write(struct slif *slif, unsigned int d, enum slif_dm r, u32 val)
{
	slif->dm[d][r] = val;
	if (slif->live)
		slif_writel(slif, slif->dm_base[d], slif_dm_blk[d],
			    slif_dm_regs[r].off, val);
}

/* slif_restore_register(): the DMIC_AUD maps, then the SFR map */
static void slif_sync(struct slif *slif)
{
	unsigned int d, r;

	slif->live = true;

	for (d = 0; d < SLIF_NUM_DMIC; d++)
		for (r = 0; r < DM_NUM; r++)
			if (slif->dm[d][r] != slif_dm_regs[r].reset)
				slif_writel(slif, slif->dm_base[d], slif_dm_blk[d],
					    slif_dm_regs[r].off, slif->dm[d][r]);

	for (r = 0; r < SFR_NUM; r++)
		if (slif->sfr[r] != slif_sfr_regs[r].reset)
			slif_sfr_hw(slif, r);
}

/* ---- clocks, domains, pads ---- */

static int slif_clk_enable(struct slif *slif, enum slif_clk_id id)
{
	int ret;

	if (!slif->clks[id])
		return 0;
	slif_announce(slif, "enable clock %s", slif_clk_names[id]);
	ret = clk_prepare_enable(slif->clks[id]);
	if (ret)
		dev_err(slif->dev, "clock %s: enable failed: %d\n",
			slif_clk_names[id], ret);
	return ret;
}

static void slif_clk_disable(struct slif *slif, enum slif_clk_id id)
{
	if (!slif->clks[id])
		return;
	slif_announce(slif, "disable clock %s", slif_clk_names[id]);
	clk_disable_unprepare(slif->clks[id]);
}

/*
 * The vendor's clk_set_rate() on a mux is cal-if's ra_set_mux_rate()
 * (drivers/soc/samsung/cal-if/ra.c): it selects the parent whose rate equals
 * the request, else the nearest one. This kernel registers most of these
 * muxes with CLK_SET_RATE_NO_REPARENT, where clk_set_rate() leaves the parent
 * alone: the CMU_AUD DMIC0/1 USER muxes stayed on OSC (76.8 MHz, aud_cmu_init
 * PLL_CON0 0x640/0x650 bit 4 = 0) and the decimators never saw the VTS DMIC
 * clock. So pick the parent the same way, then set the rate.
 */
static int slif_mux_select(struct slif *slif, enum slif_clk_id id,
			   unsigned long rate)
{
	struct clk_hw *hw = __clk_get_hw(slif->clks[id]);
	struct clk_hw *parent, *best = NULL;
	unsigned long prate, diff, best_diff = ULONG_MAX;
	unsigned int i, n = clk_hw_get_num_parents(hw);
	struct clk *pclk;
	int ret;

	for (i = 0; i < n; i++) {
		parent = clk_hw_get_parent_by_index(hw, i);
		if (!parent)
			continue;
		prate = clk_hw_get_rate(parent);
		diff = prate > rate ? prate - rate : rate - prate;
		if (diff < best_diff) {
			best_diff = diff;
			best = parent;
		}
		if (!diff)
			break;
	}
	if (!best || best == clk_hw_get_parent(hw))
		return 0;

	slif_announce(slif, "clock %s: parent %s", slif_clk_names[id],
		      clk_hw_get_name(best));
	pclk = clk_hw_get_clk(best, "slif");
	if (IS_ERR(pclk))
		return PTR_ERR(pclk);
	ret = clk_set_parent(slif->clks[id], pclk);
	clk_put(pclk);
	dev_info(slif->dev, "clock %s: parent %s (%lu Hz)%s\n", slif_clk_names[id],
		 clk_hw_get_name(best), clk_hw_get_rate(best),
		 ret ? ": set_parent failed" : "");
	return ret;
}

static bool slif_clk_is_mux(enum slif_clk_id id)
{
	switch (id) {
	case CLK_SLIF_SRC:
	case CLK_MUX_DMIC_AUD0:
	case CLK_MUX_DMIC_AUD1:
	case CLK_MUX_DMIC_AUD:
	case CLK_MUX_SERIAL_LIF:
		return true;
	default:
		return false;
	}
}

static int slif_clk_set_rate(struct slif *slif, enum slif_clk_id id,
			     unsigned long rate)
{
	unsigned long got;
	int ret;

	if (slif_clk_is_mux(id)) {
		ret = slif_mux_select(slif, id, rate);
		if (ret)
			return ret;
	}

	slif_announce(slif, "clock %s: set rate %lu", slif_clk_names[id], rate);
	ret = clk_set_rate(slif->clks[id], rate);
	got = clk_get_rate(slif->clks[id]);
	dev_info(slif->dev, "clock %s: asked %lu Hz, now %lu Hz%s\n",
		 slif_clk_names[id], rate, got, ret ? " (set_rate failed)" : "");
	if (ret)
		dev_err(slif->dev, "clock %s: set_rate failed: %d\n",
			slif_clk_names[id], ret);
	else if ((got > rate ? got - rate : rate - got) > rate / 1000)
		dev_warn(slif->dev, "clock %s: off by more than 0.1%%\n",
			 slif_clk_names[id]);
	return ret;
}

static void slif_mux_clks_disable(struct slif *slif)
{
	int i;

	for (i = ARRAY_SIZE(slif_mux_clks) - 1; i >= 0; i--)
		slif_clk_disable(slif, slif_mux_clks[i]);
}

static void slif_div_clks_disable(struct slif *slif)
{
	int i;

	if (!slif->div_clks_on)
		return;
	/* slif_soc_div_clk_disable(): serial_lif, then dmic_aud_div2 */
	for (i = ARRAY_SIZE(slif_div_clks) - 1; i >= 0; i--)
		slif_clk_disable(slif, slif_div_clks[i]);
	slif->div_clks_on = false;
}

static int slif_domains_get(struct slif *slif)
{
	static const char * const names[] = { "aud", "vts" };
	unsigned int i;
	int ret;

	/* slif_soc_startup(): the SLIF's domain, then the VTS device's */
	for (i = 0; i < slif->pds->num_pds; i++) {
		slif_announce(slif, "power domain %s on", names[i]);
		ret = pm_runtime_resume_and_get(slif->pds->pd_devs[i]);
		if (ret) {
			dev_err(slif->dev, "power domain %s: %d\n", names[i], ret);
			while (i--)
				pm_runtime_put_sync(slif->pds->pd_devs[i]);
			return ret;
		}
	}
	return 0;
}

static void slif_domains_put(struct slif *slif)
{
	unsigned int i;

	/* slif_soc_shutdown(): the SLIF's domain, then the VTS device's */
	for (i = 0; i < slif->pds->num_pds; i++) {
		slif_announce(slif, "power domain %u off (if unused)", i);
		pm_runtime_put_sync(slif->pds->pd_devs[i]);
	}
}

static int slif_pads_active(struct slif *slif)
{
	struct pinctrl_state *state;
	int ret;

	slif->pinctrl = pinctrl_get(slif->dev);
	if (IS_ERR(slif->pinctrl)) {
		ret = PTR_ERR(slif->pinctrl);
		slif->pinctrl = NULL;
		dev_err(slif->dev, "no pin control: %d\n", ret);
		return ret;
	}

	state = pinctrl_lookup_state(slif->pinctrl, "active");
	if (IS_ERR(state)) {
		dev_err(slif->dev, "no \"active\" pin state\n");
		ret = PTR_ERR(state);
		goto err;
	}

	slif_announce(slif, "pads: state active (GPIO_VTS)");
	ret = pinctrl_select_state(slif->pinctrl, state);
	if (ret) {
		dev_err(slif->dev, "pads: %d\n", ret);
		goto err;
	}
	return 0;

err:
	pinctrl_put(slif->pinctrl);
	slif->pinctrl = NULL;
	return ret;
}

static void slif_pads_release(struct slif *slif)
{
	struct pinctrl_state *state;

	if (!slif->pinctrl)
		return;

	/* slif_soc_shutdown(): vts_port_cfg(.., 0) selects dmicN_idle */
	state = pinctrl_lookup_state(slif->pinctrl, "idle");
	if (!IS_ERR(state)) {
		slif_announce(slif, "pads: state idle (GPIO_VTS)");
		pinctrl_select_state(slif->pinctrl, state);
	}
	pinctrl_put(slif->pinctrl);
	slif->pinctrl = NULL;
}

/* The microphone bias, from DAPM (card) or the self test; logged */
static int slif_micbias_set(struct slif *slif, bool on, const char *who)
{
	int ret = 0;

	if (on == slif->micbias_on)
		return 0;
	slif_announce(slif, "microphone bias %s", on ? "on" : "off");
	if (on)
		ret = regulator_enable(slif->micbias);
	else
		regulator_disable(slif->micbias);
	if (ret) {
		dev_err(slif->dev, "microphone bias: %d\n", ret);
		return ret;
	}
	slif->micbias_on = on;
	dev_info(slif->dev, "microphone bias %s (%s), regulator reads %d\n",
		 on ? "on" : "off", who, regulator_is_enabled(slif->micbias));
	return 0;
}

/* ---- stages ---- */

static int slif_stage_check(struct slif *slif, enum slif_stage next)
{
	if (stop_after && next > stop_after) {
		dev_info(slif->dev, "stopping after stage %u (%s) as asked\n",
			 stop_after, slif_stage_names[min(stop_after,
					(unsigned int)SLIF_STAGE_RUN)]);
		return -ECANCELED;
	}
	return 0;
}

static void slif_stage_done(struct slif *slif, enum slif_stage stage)
{
	slif->stage = stage;
	dev_info(slif->dev, "stage %d: %s done\n", stage, slif_stage_names[stage]);
}

/* Stages 1-4: slif_soc_startup() */
static int slif_open(struct slif *slif, enum slif_stage last)
{
	static const enum slif_clk_id rate_clks[] = {
		CLK_SLIF_SRC, CLK_MUX_DMIC_AUD, CLK_MUX_SERIAL_LIF,
	};
	unsigned int i;
	int ret;

	if (slif->stage < SLIF_STAGE_POWER && last >= SLIF_STAGE_POWER) {
		ret = slif_stage_check(slif, SLIF_STAGE_POWER);
		if (ret)
			return ret;
		ret = slif_domains_get(slif);
		if (ret)
			return ret;
		slif_stage_done(slif, SLIF_STAGE_POWER);
	}

	if (slif->stage < SLIF_STAGE_CLOCKS && last >= SLIF_STAGE_CLOCKS) {
		ret = slif_stage_check(slif, SLIF_STAGE_CLOCKS);
		if (ret)
			return ret;
		for (i = 0; i < ARRAY_SIZE(slif_mux_clks); i++) {
			ret = slif_clk_enable(slif, slif_mux_clks[i]);
			if (ret)
				goto err_mux;
		}
		for (i = 0; i < ARRAY_SIZE(rate_clks); i++) {
			ret = slif_clk_set_rate(slif, rate_clks[i], SLIF_SRC_RATE);
			if (ret) {
				i = ARRAY_SIZE(slif_mux_clks);
				goto err_mux;
			}
		}
		slif_stage_done(slif, SLIF_STAGE_CLOCKS);
	}

	if (slif->stage < SLIF_STAGE_REGS && last >= SLIF_STAGE_REGS) {
		ret = slif_stage_check(slif, SLIF_STAGE_REGS);
		if (ret)
			return ret;
		slif_sync(slif);
		slif_stage_done(slif, SLIF_STAGE_REGS);
	}

	if (slif->stage < SLIF_STAGE_PADS && last >= SLIF_STAGE_PADS) {
		ret = slif_stage_check(slif, SLIF_STAGE_PADS);
		if (ret)
			return ret;
		ret = slif_pads_active(slif);
		if (ret)
			return ret;
		slif_stage_done(slif, SLIF_STAGE_PADS);
	}

	return 0;

err_mux:
	while (i--)
		slif_clk_disable(slif, slif_mux_clks[i]);
	return ret;
}

static const struct slif_clk_cfg *slif_find_cfg(unsigned int rate)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(slif_clk_table); i++)
		if (slif_clk_table[i].rate == rate)
			return &slif_clk_table[i];
	return NULL;
}

/* Stage 5: slif_soc_hw_params() */
static int slif_params(struct slif *slif, unsigned int rate, unsigned int slots)
{
	const struct slif_clk_cfg *cfg;
	u32 master, slave, opmask, op;
	unsigned int d;
	int i, ret;

	ret = slif_stage_check(slif, SLIF_STAGE_PARAMS);
	if (ret)
		return ret;

	cfg = slif_find_cfg(rate);
	if (!cfg || !slots || slots > SLIF_MAX_SLOTS) {
		dev_err(slif->dev, "%u Hz, %u slots: not supported\n", rate, slots);
		return -EINVAL;
	}
	slif->cfg = cfg;
	slif->slots = slots;
	dev_info(slif->dev, "stage 5: %u Hz, 16 bit, %u slots\n", rate, slots);

	/* OP_D 1: 16 bit; OP_C: channels - 1 */
	opmask = SLIF_CONFIG_OP_D | SLIF_CONFIG_OP_C;
	op = FIELD_PREP(SLIF_CONFIG_OP_D, 1) | FIELD_PREP(SLIF_CONFIG_OP_C, slots - 1);
	master = (slif->sfr[SFR_CONFIG_MASTER] & ~opmask) | op;
	slave = (slif->sfr[SFR_CONFIG_SLAVE] & ~opmask) | op;

	/* slif_soc_dmic_aud_control_sys_sel_put() for each DMIC_AUD */
	for (d = 0; d < SLIF_NUM_DMIC; d++)
		slif_dm_write(slif, d, DM_CONTROL,
			      (slif->dm[d][DM_CONTROL] & ~DMIC_AUD_CONTROL_SYS_SEL) |
			      FIELD_PREP(DMIC_AUD_CONTROL_SYS_SEL, cfg->sys_sel));

	ret = slif_clk_set_rate(slif, CLK_DMIC_AUD, cfg->dmic_aud);
	if (ret)
		return ret;
	ret = slif_clk_set_rate(slif, CLK_MUX_DMIC_AUD0,
				clk_get_rate(slif->clks[CLK_DMIC_AUD]));
	if (ret)
		return ret;
	ret = slif_clk_set_rate(slif, CLK_DMIC_AUD_DIV2, cfg->dmic_aud_div2);
	if (ret)
		return ret;
	ret = slif_clk_set_rate(slif, CLK_MUX_DMIC_AUD1,
				clk_get_rate(slif->clks[CLK_DMIC_AUD_DIV2]));
	if (ret)
		return ret;
	/* Scaled to the slots in use; the vendor only logs a failure here */
	slif_clk_set_rate(slif, CLK_SERIAL_LIF,
			  cfg->serial_lif_8ch * slots / SLIF_MAX_SLOTS);

	if (!slif->div_clks_on) {
		for (i = 0; i < ARRAY_SIZE(slif_div_clks); i++) {
			ret = slif_clk_enable(slif, slif_div_clks[i]);
			if (ret) {
				while (i--)
					slif_clk_disable(slif, slif_div_clks[i]);
				return ret;
			}
		}
		slif->div_clks_on = true;
	}

	slif_sfr_write(slif, SFR_CONFIG_MASTER, master);
	slif_sfr_write(slif, SFR_CONFIG_SLAVE, slave);

	slif_stage_done(slif, SLIF_STAGE_PARAMS);
	return 0;
}

/* slif_soc_set_fmt_master(), SLIF 1.1.2 */
static void slif_set_fmt_master(struct slif *slif)
{
	u32 ctrl = slif->sfr[SFR_CONFIG_MASTER];

	ctrl &= ~(SLIF_CONFIG_WS_POLAR | SLIF_CONFIG_BCLK_POLAR);
	switch (slif->fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_IF:
	case SND_SOC_DAIFMT_IB_IF:
		ctrl |= SLIF_CONFIG_WS_POLAR | SLIF_CONFIG_BCLK_POLAR;
		break;
	default:	/* NB_NF, IB_NF: both 0 */
		break;
	}
	if (config_master_or && slif->stage < SLIF_STAGE_CONFIG)
		dev_info(slif->dev, "experiment: CONFIG_MASTER |= 0x%x\n",
			 config_master_or);
	slif_sfr_write(slif, SFR_CONFIG_MASTER, ctrl | config_master_or);
}

/* vts_set_sel_pad() */
static void slif_sel_pad(struct slif *slif, bool on)
{
	slif_sys_write(slif, slif->sysreg_vts, "SYSREG_VTS",
		       SYSREG_VTS_SEL_PAD_AUD, on ? SYSREG_VTS_SEL_ON : 0);
	slif_sys_readback(slif, slif->sysreg_vts, "SYSREG_VTS",
			  SYSREG_VTS_SEL_PAD_AUD);
	slif_sys_write(slif, slif->sysreg_vts, "SYSREG_VTS",
		       SYSREG_VTS_SEL_PDM_REQ, on ? SYSREG_VTS_SEL_ON : 0);
	slif_sys_readback(slif, slif->sysreg_vts, "SYSREG_VTS",
			  SYSREG_VTS_SEL_PDM_REQ);
	slif_sys_write(slif, slif->sysreg_vts, "SYSREG_VTS",
		       SYSREG_VTS_SEL_PDM, 0);
	slif_sys_readback(slif, slif->sysreg_vts, "SYSREG_VTS",
			  SYSREG_VTS_SEL_PDM);
}

/* Stages 6 and 7: slif_soc_dma_en(1), master mode, no initial mute */
static int slif_start(struct slif *slif, enum slif_stage last)
{
	unsigned int d;
	int ret;

	if (slif->stage < SLIF_STAGE_CONFIG && last >= SLIF_STAGE_CONFIG) {
		ret = slif_stage_check(slif, SLIF_STAGE_CONFIG);
		if (ret)
			return ret;
		slif_set_fmt_master(slif);
		slif_sfr_update(slif, SFR_CONFIG_DONE,
				SLIF_CONFIG_DONE_MASTER | SLIF_CONFIG_DONE_ALL,
				SLIF_CONFIG_DONE_MASTER | SLIF_CONFIG_DONE_ALL);
		slif_sel_pad(slif, true);
		slif_sys_write(slif, slif->sysreg_aud, "SYSREG_AUD",
			       SYSREG_AUD_SLIF, SYSREG_AUD_SLIF_VAL);
		/* vts_pad_retention(false): exynos_pmu_update() */
		slif_announce(slif, "update PMU+0x%04x bit 11 = 1", PMU_VTS_OUT);
		ret = regmap_update_bits(slif->pmu, PMU_VTS_OUT,
					 PMU_VTS_OUT_PAD_NORMAL,
					 PMU_VTS_OUT_PAD_NORMAL);
		if (ret)
			dev_err(slif->dev, "PMU+0x%04x: %d\n", PMU_VTS_OUT, ret);
		slif_stage_done(slif, SLIF_STAGE_CONFIG);
	}

	if (slif->stage < SLIF_STAGE_RUN && last >= SLIF_STAGE_RUN) {
		ret = slif_stage_check(slif, SLIF_STAGE_RUN);
		if (ret)
			return ret;
		/* Written past the register map in the vendor driver too */
		for (d = 0; d < SLIF_NUM_DMIC; d++)
			slif_writel(slif, slif->dm_base[d], slif_dm_blk[d],
				    DMIC_AUD_ENABLE, DMIC_AUD_ENABLE_ON);
		/*
		 * slif_soc_dma_en(): with an initial mute the inputs are enabled
		 * by slif_soc_mute_func() mute_ms later, else now. The decimators
		 * settle for ~200 ms after their enable (full scale, decaying;
		 * measured on the phone), so the default is 250 ms.
		 */
		if (slif->mute_ms) {
			schedule_delayed_work(&slif->mute_work,
					      msecs_to_jiffies(slif->mute_ms));
		} else {
			slif_sfr_update(slif, SFR_INPUT_EN, SLIF_INPUT_EN_DMIC,
					SLIF_INPUT_EN_DMIC);
		}
		if (ctrl_or)
			dev_info(slif->dev, "experiment: CTRL |= 0x%x\n", ctrl_or);
		slif_sfr_update(slif, SFR_CTRL,
				SLIF_CTRL_MASTER_IF_EN | SLIF_CTRL_SPU_EN | ctrl_or,
				SLIF_CTRL_MASTER_IF_EN | SLIF_CTRL_SPU_EN | ctrl_or);
		slif_stage_done(slif, SLIF_STAGE_RUN);
		if (dump_ms) {
			slif->dumps = 0;
			schedule_delayed_work(&slif->dump_work,
					      msecs_to_jiffies(dump_ms));
		}
	}

	return 0;
}

/* slif_soc_dma_en(0): back to stage 5 */
static void slif_stop(struct slif *slif)
{
	if (slif->stage < SLIF_STAGE_CONFIG)
		return;

	slif_set_fmt_master(slif);
	slif_sfr_update(slif, SFR_CONFIG_DONE,
			SLIF_CONFIG_DONE_MASTER | SLIF_CONFIG_DONE_ALL, 0);
	slif_sel_pad(slif, false);
	slif_sys_write(slif, slif->sysreg_aud, "SYSREG_AUD",
		       SYSREG_AUD_SLIF, SYSREG_AUD_SLIF_VAL);
	/* No pad retention change and no DMIC_AUD write when disabling */
	slif_sfr_update(slif, SFR_INPUT_EN, SLIF_INPUT_EN_DMIC, 0);
	slif_sfr_update(slif, SFR_CTRL, ~0u, 0);
	cancel_delayed_work(&slif->dump_work);
	cancel_delayed_work(&slif->mute_work);
	slif->stage = SLIF_STAGE_PARAMS;
	dev_info(slif->dev, "stopped\n");
}

/* slif_soc_shutdown(): everything back off, from any stage */
static void slif_close(struct slif *slif)
{
	slif_stop(slif);

	if (slif->test_micbias_on) {
		slif_micbias_set(slif, false, "test");
		slif->test_micbias_on = false;
	}

	slif_pads_release(slif);
	slif->live = false;	/* slif_save_register() */
	slif_div_clks_disable(slif);
	if (slif->stage >= SLIF_STAGE_CLOCKS)
		slif_mux_clks_disable(slif);
	if (slif->stage >= SLIF_STAGE_POWER)
		slif_domains_put(slif);
	if (slif->stage != SLIF_STAGE_OFF)
		dev_info(slif->dev, "closed (from stage %d)\n", slif->stage);
	slif->stage = SLIF_STAGE_OFF;
}

/* slif_soc_mute_func(): the inputs on once the initial mute is over */
static void slif_mute_work(struct work_struct *work)
{
	struct slif *slif = container_of(to_delayed_work(work), struct slif,
					 mute_work);

	guard(mutex)(&slif->lock);
	if (slif->stage != SLIF_STAGE_RUN)
		return;
	slif_sfr_update(slif, SFR_INPUT_EN, SLIF_INPUT_EN_DMIC,
			SLIF_INPUT_EN_DMIC);
	dev_info(slif->dev, "inputs on after %u ms of initial mute\n",
		 slif->mute_ms);
}

/* ---- DAI ---- */

static int slif_dai_startup(struct snd_pcm_substream *substream,
			    struct snd_soc_dai *dai)
{
	struct slif *slif = snd_soc_dai_get_drvdata(dai);
	int ret;

	guard(mutex)(&slif->lock);
	if (slif->test_open)
		return -EBUSY;

	ret = slif_open(slif, SLIF_STAGE_PADS);
	if (ret) {
		slif_close(slif);
		return ret;
	}
	slif->card_open = true;
	return 0;
}

static void slif_dai_shutdown(struct snd_pcm_substream *substream,
			      struct snd_soc_dai *dai)
{
	struct slif *slif = snd_soc_dai_get_drvdata(dai);

	guard(mutex)(&slif->lock);
	slif_close(slif);
	slif->card_open = false;
}

static int slif_dai_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct slif *slif = snd_soc_dai_get_drvdata(dai);

	/* Only what the UAIF6 link uses: SLIF clock and frame provider, dsp_a */
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBP_CFP ||
	    (fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_DSP_A) {
		dev_err(slif->dev, "format 0x%x: not supported\n", fmt);
		return -EINVAL;
	}

	dev_info(slif->dev, "format 0x%x: dsp_a, %s bit clock, SLIF clock provider\n",
		 fmt, (fmt & SND_SOC_DAIFMT_INV_MASK) == SND_SOC_DAIFMT_IB_NF ?
		 "inverted" : "normal");
	guard(mutex)(&slif->lock);
	slif->fmt = fmt;
	return 0;
}

static int slif_dai_set_tdm_slot(struct snd_soc_dai *dai, unsigned int tx_mask,
				 unsigned int rx_mask, int slots, int slot_width)
{
	struct slif *slif = snd_soc_dai_get_drvdata(dai);

	if (slots < 0 || slots > SLIF_MAX_SLOTS ||
	    (slots && slot_width != 16))
		return -EINVAL;

	guard(mutex)(&slif->lock);
	slif->tdm_slots = slots;
	return 0;
}

static int slif_dai_hw_params(struct snd_pcm_substream *substream,
			      struct snd_pcm_hw_params *params,
			      struct snd_soc_dai *dai)
{
	struct slif *slif = snd_soc_dai_get_drvdata(dai);
	unsigned int channels = params_channels(params);
	unsigned int slots;

	if (params_width(params) != 16)
		return -EINVAL;

	guard(mutex)(&slif->lock);
	slots = slif->tdm_slots ? slif->tdm_slots : channels;
	if (channels > slots)
		return -EINVAL;
	if (slif->stage < SLIF_STAGE_PADS)
		return -EIO;

	return slif_params(slif, params_rate(params), slots);
}

static int slif_dai_mute_stream(struct snd_soc_dai *dai, int mute, int stream)
{
	struct slif *slif = snd_soc_dai_get_drvdata(dai);

	guard(mutex)(&slif->lock);
	if (mute) {
		slif_stop(slif);
		return 0;
	}
	if (slif->stage < SLIF_STAGE_PARAMS)
		return -EIO;
	return slif_start(slif, SLIF_STAGE_RUN);
}

static const struct snd_soc_dai_ops slif_dai_ops = {
	.startup	= slif_dai_startup,
	.shutdown	= slif_dai_shutdown,
	.set_fmt	= slif_dai_set_fmt,
	.set_tdm_slot	= slif_dai_set_tdm_slot,
	.hw_params	= slif_dai_hw_params,
	.mute_stream	= slif_dai_mute_stream,
};

static struct snd_soc_dai_driver slif_dai = {
	.name = "slif",
	.capture = {
		.stream_name = "SLIF Capture",
		.channels_min = 1,
		.channels_max = SLIF_MAX_SLOTS,
		.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |
			 SNDRV_PCM_RATE_48000 | SNDRV_PCM_RATE_96000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
		.sig_bits = 16,
	},
	.ops = &slif_dai_ops,
};

/* ---- controls ---- */

/*
 * The vendor's raw gain controls (V slif/slif.c slif_controls[]), under their
 * names so that the stock gain tables (etc/mixer_gains.xml) map 1:1. The
 * control's reg is the DMIC_AUD, TDM channel or volume index, its shift the
 * kind of field.
 */
enum slif_ctl_kind {
	CTL_GAIN_MODE,
	CTL_MAX_SCALE_GAIN,
	CTL_GAIN,
	CTL_HPF_SEL,
	CTL_HPF_EN,
	CTL_CHMAP,
	CTL_VOL_SET,
};

static u32 slif_ctl_read(struct slif *slif, unsigned int idx,
			 enum slif_ctl_kind kind)
{
	u32 ctrl = slif->dm[idx][DM_CONTROL];

	switch (kind) {
	case CTL_GAIN_MODE:
		return slif->dm[idx][DM_GAIN_MODE];
	case CTL_MAX_SCALE_GAIN:
		return slif->dm[idx][DM_MAX_SCALE_GAIN];
	case CTL_GAIN:
		return FIELD_GET(DMIC_AUD_CONTROL_GAIN, ctrl);
	case CTL_HPF_SEL:
		return FIELD_GET(DMIC_AUD_CONTROL_HPF_SEL, ctrl);
	case CTL_HPF_EN:
		return FIELD_GET(DMIC_AUD_CONTROL_HPF_EN, ctrl);
	case CTL_CHMAP:
		return (slif->sfr[SFR_CHANNEL_MAP] >> (4 * idx)) & 0xf;
	case CTL_VOL_SET:
		return slif->sfr[SFR_VOL_SET0 + idx] & GENMASK(23, 0);
	}
	return 0;
}

static void slif_ctl_write(struct slif *slif, unsigned int idx,
			   enum slif_ctl_kind kind, u32 val)
{
	u32 ctrl = slif->dm[idx][DM_CONTROL];

	switch (kind) {
	case CTL_GAIN_MODE:
		slif_dm_write(slif, idx, DM_GAIN_MODE, val);
		break;
	case CTL_MAX_SCALE_GAIN:
		slif_dm_write(slif, idx, DM_MAX_SCALE_GAIN, val);
		break;
	case CTL_GAIN:
		ctrl &= ~DMIC_AUD_CONTROL_GAIN;
		ctrl |= FIELD_PREP(DMIC_AUD_CONTROL_GAIN, val);
		slif_dm_write(slif, idx, DM_CONTROL, ctrl);
		break;
	case CTL_HPF_SEL:
		ctrl &= ~DMIC_AUD_CONTROL_HPF_SEL;
		ctrl |= FIELD_PREP(DMIC_AUD_CONTROL_HPF_SEL, val);
		slif_dm_write(slif, idx, DM_CONTROL, ctrl);
		break;
	case CTL_HPF_EN:
		ctrl &= ~DMIC_AUD_CONTROL_HPF_EN;
		ctrl |= FIELD_PREP(DMIC_AUD_CONTROL_HPF_EN, val);
		slif_dm_write(slif, idx, DM_CONTROL, ctrl);
		break;
	case CTL_CHMAP:
		slif_sfr_update(slif, SFR_CHANNEL_MAP, 0xf << (4 * idx),
				val << (4 * idx));
		break;
	case CTL_VOL_SET:
		slif_sfr_update(slif, SFR_VOL_SET0 + idx, GENMASK(23, 0), val);
		break;
	}
}

static int slif_ctl_get(struct snd_kcontrol *kcontrol,
			struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct slif *slif = snd_soc_component_get_drvdata(cmpnt);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;

	guard(mutex)(&slif->lock);
	ucontrol->value.integer.value[0] = slif_ctl_read(slif, mc->reg, mc->shift);
	return 0;
}

static int slif_ctl_put(struct snd_kcontrol *kcontrol,
			struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct slif *slif = snd_soc_component_get_drvdata(cmpnt);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	long val = ucontrol->value.integer.value[0];

	if (val < 0 || val > mc->max)
		return -EINVAL;

	guard(mutex)(&slif->lock);
	if (slif_ctl_read(slif, mc->reg, mc->shift) == val)
		return 0;
	slif_ctl_write(slif, mc->reg, mc->shift, val);
	return 1;
}

/* slif_init_mute_ms_get/put(): 0, or at least 10 ms */
static int slif_mute_ms_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct slif *slif = snd_soc_component_get_drvdata(cmpnt);

	guard(mutex)(&slif->lock);
	ucontrol->value.integer.value[0] = slif->mute_ms;
	return 0;
}

static int slif_mute_ms_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_kcontrol_chip(kcontrol);
	struct slif *slif = snd_soc_component_get_drvdata(cmpnt);
	long val = ucontrol->value.integer.value[0];

	if (val < 0 || val > 0xff)
		return -EINVAL;
	if (val && val < 10)
		val = 10;

	guard(mutex)(&slif->lock);
	if (slif->mute_ms == val)
		return 0;
	slif->mute_ms = val;
	return 1;
}

#define SLIF_CTL(name, idx, kind, max) \
	SOC_SINGLE_EXT(name, idx, kind, max, 0, slif_ctl_get, slif_ctl_put)

static const struct snd_kcontrol_new slif_controls[] = {
	SLIF_CTL("VTS DMIC GAIN MODE0", 0, CTL_GAIN_MODE, 0xffff),
	SLIF_CTL("VTS DMIC GAIN MODE1", 1, CTL_GAIN_MODE, 0xffff),
	SLIF_CTL("VTS DMIC GAIN MODE2", 2, CTL_GAIN_MODE, 0xffff),
	SLIF_CTL("VTS MAX SCALE GAIN0", 0, CTL_MAX_SCALE_GAIN, 0xff),
	SLIF_CTL("VTS MAX SCALE GAIN1", 1, CTL_MAX_SCALE_GAIN, 0xff),
	SLIF_CTL("VTS MAX SCALE GAIN2", 2, CTL_MAX_SCALE_GAIN, 0xff),
	SLIF_CTL("VTS CONTROL DMIC AUD GAIN0", 0, CTL_GAIN, 0x3f),
	SLIF_CTL("VTS CONTROL DMIC AUD GAIN1", 1, CTL_GAIN, 0x3f),
	SLIF_CTL("VTS CONTROL DMIC AUD GAIN2", 2, CTL_GAIN, 0x3f),
	SLIF_CTL("VTS HPF SEL0", 0, CTL_HPF_SEL, 0x3f),
	SLIF_CTL("VTS HPF SEL1", 1, CTL_HPF_SEL, 0x3f),
	SLIF_CTL("VTS HPF SEL2", 2, CTL_HPF_SEL, 0x3f),
	SLIF_CTL("VTS HPF EN0 Switch", 0, CTL_HPF_EN, 1),
	SLIF_CTL("VTS HPF EN1 Switch", 1, CTL_HPF_EN, 1),
	SLIF_CTL("VTS HPF EN2 Switch", 2, CTL_HPF_EN, 1),
	SLIF_CTL("VTS Channel Map0", 0, CTL_CHMAP, 7),
	SLIF_CTL("VTS Channel Map1", 1, CTL_CHMAP, 7),
	SLIF_CTL("VTS Channel Map2", 2, CTL_CHMAP, 7),
	SLIF_CTL("VTS Channel Map3", 3, CTL_CHMAP, 7),
	SLIF_CTL("VTS Channel Map4", 4, CTL_CHMAP, 7),
	SLIF_CTL("VTS Channel Map5", 5, CTL_CHMAP, 7),
	SLIF_CTL("VTS Channel Map6", 6, CTL_CHMAP, 7),
	SLIF_CTL("VTS Channel Map7", 7, CTL_CHMAP, 7),
	SLIF_CTL("VTS VOL SET0", 0, CTL_VOL_SET, 0xffffff),
	SLIF_CTL("VTS VOL SET1", 1, CTL_VOL_SET, 0xffffff),
	SLIF_CTL("VTS VOL SET2", 2, CTL_VOL_SET, 0xffffff),
	SLIF_CTL("VTS VOL SET3", 3, CTL_VOL_SET, 0xffffff),
	SOC_SINGLE_EXT("VTS INIT MUTE MS", 0, 0, 0xff, 0,
		       slif_mute_ms_get, slif_mute_ms_put),
};

/*
 * DAPM: the three microphones, each behind a switch, all biased by
 * micbias-supply (stock: DMIC1..3 <- MICBIAS1..3, all l26_reg, DTBO7 card
 * node; "PAD DPDM" -> "VTS Serial LIF Capture", V slif/slif.c).
 */
static const struct snd_kcontrol_new slif_dmic_switch[SLIF_NUM_DMIC] = {
	SOC_DAPM_SINGLE_VIRT("Switch", 1),
	SOC_DAPM_SINGLE_VIRT("Switch", 1),
	SOC_DAPM_SINGLE_VIRT("Switch", 1),
};

static int slif_micbias_event(struct snd_soc_dapm_widget *w,
			      struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct slif *slif = snd_soc_component_get_drvdata(cmpnt);

	guard(mutex)(&slif->lock);
	return slif_micbias_set(slif, SND_SOC_DAPM_EVENT_ON(event), "DAPM");
}

static const struct snd_soc_dapm_widget slif_dapm_widgets[] = {
	SND_SOC_DAPM_SUPPLY("micbias", SND_SOC_NOPM, 0, 0, slif_micbias_event,
			    SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_INPUT("DMIC1"),
	SND_SOC_DAPM_INPUT("DMIC2"),
	SND_SOC_DAPM_INPUT("DMIC3"),
	SND_SOC_DAPM_SWITCH("DMIC1 Capture", SND_SOC_NOPM, 0, 0,
			    &slif_dmic_switch[0]),
	SND_SOC_DAPM_SWITCH("DMIC2 Capture", SND_SOC_NOPM, 0, 0,
			    &slif_dmic_switch[1]),
	SND_SOC_DAPM_SWITCH("DMIC3 Capture", SND_SOC_NOPM, 0, 0,
			    &slif_dmic_switch[2]),
};

static const struct snd_soc_dapm_route slif_dapm_routes[] = {
	{ "DMIC1", NULL, "micbias" },
	{ "DMIC2", NULL, "micbias" },
	{ "DMIC3", NULL, "micbias" },
	{ "DMIC1 Capture", "Switch", "DMIC1" },
	{ "DMIC2 Capture", "Switch", "DMIC2" },
	{ "DMIC3 Capture", "Switch", "DMIC3" },
	{ "SLIF Capture", NULL, "DMIC1 Capture" },
	{ "SLIF Capture", NULL, "DMIC2 Capture" },
	{ "SLIF Capture", NULL, "DMIC3 Capture" },
};

static const struct snd_soc_component_driver slif_component = {
	.name			= "exynos2200-slif",
	.controls		= slif_controls,
	.num_controls		= ARRAY_SIZE(slif_controls),
	.dapm_widgets		= slif_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(slif_dapm_widgets),
	.dapm_routes		= slif_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(slif_dapm_routes),
};

/* ---- debugfs: the stages without a card, and the register readback ---- */

static int slif_test_get(void *data, u64 *val)
{
	struct slif *slif = data;

	guard(mutex)(&slif->lock);
	*val = slif->test_open ? slif->stage : 0;
	return 0;
}

static int slif_test_run(struct slif *slif, u64 val)
{
	int ret;

	ret = slif_open(slif, min_t(u64, val, SLIF_STAGE_PADS));
	if (ret)
		return ret;

	if (slif->stage >= SLIF_STAGE_PADS && test_micbias && !slif->test_micbias_on) {
		ret = slif_micbias_set(slif, true, "test");
		if (ret)
			return ret;
		slif->test_micbias_on = true;
	}

	if (val >= SLIF_STAGE_PARAMS && slif->stage < SLIF_STAGE_PARAMS) {
		/* The UAIF6 link: dsp_a, inverted bit clock, SLIF provider */
		slif->fmt = SND_SOC_DAIFMT_DSP_A | SND_SOC_DAIFMT_IB_NF |
			    SND_SOC_DAIFMT_CBP_CFP;
		ret = slif_params(slif, 48000, 4);
		if (ret)
			return ret;
	}

	return slif_start(slif, val);
}

/* Write N: run up to stage N and hold there; 0: back off */
static int slif_test_set(void *data, u64 val)
{
	struct slif *slif = data;
	int ret;

	if (val > SLIF_STAGE_RUN)
		return -EINVAL;

	guard(mutex)(&slif->lock);
	if (slif->card_open)
		return -EBUSY;

	if (!val) {
		slif_close(slif);
		slif->test_open = false;
		return 0;
	}

	if (val < slif->stage) {
		dev_err(slif->dev, "test: at stage %d already; write 0 first\n",
			slif->stage);
		return -EINVAL;
	}

	slif->test_open = true;
	dev_info(slif->dev, "test: up to stage %llu\n", val);
	ret = slif_test_run(slif, val);
	/* A stop asked for by stop_after holds the stages done so far */
	return ret == -ECANCELED ? 0 : ret;
}

DEFINE_DEBUGFS_ATTRIBUTE(slif_test_fops, slif_test_get, slif_test_set, "%llu\n");

/* One sink for the readback: debugfs (seq_file) or the kernel log */
struct slif_out {
	struct seq_file *m;
	struct device *dev;
	const char *tag;
};

static void slif_out(struct slif_out *o, const char *fmt, ...)
	__printf(2, 3);

static void slif_out(struct slif_out *o, const char *fmt, ...)
{
	struct va_format vaf;
	va_list args;

	va_start(args, fmt);
	if (o->m) {
		seq_vprintf(o->m, fmt, args);
	} else {
		vaf.fmt = fmt;
		vaf.va = &args;
		dev_info(o->dev, "%s: %pV", o->tag, &vaf);
	}
	va_end(args);
}

/*
 * CMU_AUD registers of this path that the vendor reads: the aud_save list
 * (cal-if/s5e9925/pmucal/flexpmu_cal_local_s5e9925.h) saves the muxes,
 * dividers and Q-channel controls and reads (PMUCAL_READ) the Q-channels'
 * DBG_NFO state at +0x4000.
 */
static const u16 slif_cmu_aud_regs[] = {
	0x0640, 0x0650,		/* PLL_CON0 MUX_CLKVTS_AUD_DMIC0/1_USER */
	0x0660,			/* PLL_CON0 MUX_CLK_AUD_RCO_USER (core clock) */
	0x1018, 0x101c,		/* MUX_CLK_AUD_SERIAL_LIF, _CORE */
	0x1038,			/* MUX_CLK_AUD_UAIF6 */
	0x1838, 0x183c,		/* DIV_CLK_AUD_SERIAL_LIF, _CORE */
	0x1858,			/* DIV_CLK_AUD_UAIF6 */
	0x3008, 0x300c, 0x3010,	/* DMYQCH_CON_DMIC_AUD0..2_QCH_DMIC */
	0x3014,			/* QCH_CON_SERIAL_LIF_QCH_BCLK */
	0x309c,			/* QCH_CON_ABOX_QCH_BCLK6 */
	0x30e8, 0x30ec, 0x30f0,	/* QCH_CON_DMIC_AUD0..2_QCH_PCLK */
	0x3120, 0x3124, 0x317c,	/* QCH_CON_SERIAL_LIF_QCH_ACLK, PCLK, CCLK */
};

/*
 * CMU_AUD gate controls (CG_VAL bit 21, MANUAL bit 20; cmucal-sfr.c) of the
 * Serial LIF, its reset synchronisers and UAIF6's bit clock. The vendor does
 * not read these; they sit in the same powered CMU as the Q-channels above.
 */
static const u16 slif_cmu_aud_gates[] = {
	0x2028,			/* ABOX BCLK_UAIF6 */
	0x2118, 0x2158,		/* RSTNSYNC (SR) CLK_AUD_UAIF6 */
	0x20f8, 0x20fc,		/* RSTNSYNC CLK_AUD_SERIAL_LIF_CORE, SERIAL_LIF */
	0x2138, 0x213c,		/* RSTNSYNC_SR CLK_AUD_SERIAL_LIF_CORE, SERIAL_LIF */
	0x215c, 0x2160, 0x2164, 0x2168,	/* SERIAL_LIF ACLK, BCLK, CCLK, PCLK */
};

/* slif_check_reg() reads these of SYSREG_AUD */
static const u16 slif_sysreg_aud_regs[] = {
	0x504, 0x508, 0x50c, 0x520, 0x530, 0x534, 0x538, 0x53c,
};

static void slif_dump(struct slif *slif, struct slif_out *o)
{
	unsigned int off, d, val;
	int ret;

	slif_out(o, "stage %d (%s)\n", slif->stage, slif_stage_names[slif->stage]);
	if (slif->stage < SLIF_STAGE_REGS) {
		slif_out(o, "registers not read: both domains on from stage 3\n");
		return;
	}

	/* slif_check_reg(): SFR 0x100-0x138, 0x150; DMIC_AUD 0x0-0x10 */
	for (off = SLIF_CTRL; off <= SLIF_CHANNEL_MAP; off += 4)
		slif_out(o, "SLIF+0x%03x: 0x%08x\n", off,
			 slif_readl(slif, slif->sfr_base, "SLIF", off));
	slif_out(o, "SLIF+0x%03x: 0x%08x\n", SLIF_DBG_INFO0,
		 slif_readl(slif, slif->sfr_base, "SLIF", SLIF_DBG_INFO0));

	if (read_fifo)
		for (off = 0; off < 8; off++)
			slif_out(o, "SLIF+0x%03x: 0x%08x\n", SLIF_MSIF_FIFO(off),
				 slif_readl(slif, slif->sfr_base, "SLIF",
					    SLIF_MSIF_FIFO(off)));

	for (d = 0; d < SLIF_NUM_DMIC; d++)
		for (off = DMIC_AUD_ENABLE; off <= DMIC_AUD_MAX_SCALE_GAIN; off += 4)
			slif_out(o, "%s+0x%02x: 0x%08x\n", slif_dm_blk[d], off,
				 slif_readl(slif, slif->dm_base[d],
					    slif_dm_blk[d], off));

	for (d = 0; d < ARRAY_SIZE(slif_sysreg_aud_regs); d++) {
		off = slif_sysreg_aud_regs[d];
		slif_announce(slif, "read SYSREG_AUD+0x%03x", off);
		if (!regmap_read(slif->sysreg_aud, off, &val))
			slif_out(o, "SYSREG_AUD+0x%03x: 0x%08x\n", off, val);
	}

	if (slif->cmu_aud)
		for (d = 0; d < ARRAY_SIZE(slif_cmu_aud_regs); d++) {
			off = slif_cmu_aud_regs[d];
			slif_announce(slif, "read CMU_AUD+0x%04x", off);
			if (regmap_read(slif->cmu_aud, off, &val))
				continue;
			if (off >= 0x3000) {
				unsigned int dbg = 0;

				slif_announce(slif, "read CMU_AUD+0x%04x", off + 0x4000);
				regmap_read(slif->cmu_aud, off + 0x4000, &dbg);
				slif_out(o, "CMU_AUD+0x%04x: 0x%08x  DBG_NFO+0x%04x: 0x%08x\n",
					 off, val, off + 0x4000, dbg);
			} else {
				slif_out(o, "CMU_AUD+0x%04x: 0x%08x\n", off, val);
			}
		}

	if (slif->cmu_aud)
		for (d = 0; d < ARRAY_SIZE(slif_cmu_aud_gates); d++) {
			off = slif_cmu_aud_gates[d];
			slif_announce(slif, "read CMU_AUD+0x%04x", off);
			if (!regmap_read(slif->cmu_aud, off, &val))
				slif_out(o, "CMU_AUD+0x%04x: 0x%08x (gate)\n", off, val);
		}

	/*
	 * Does the master FIFO move at the frame rate (20.8 us)? Four reads of
	 * MSIF_FIFO00 and SAMPLE_PCNT 50 us apart.
	 */
	if (read_fifo && slif->stage == SLIF_STAGE_RUN) {
		u32 f[4], c[4];

		slif_announce(slif, "read SLIF+0x200 and +0x110 four times");

		for (d = 0; d < 4; d++) {
			f[d] = readl(slif->sfr_base + SLIF_MSIF_FIFO(0));
			c[d] = readl(slif->sfr_base + SLIF_SAMPLE_PCNT);
			udelay(50);
		}
		slif_out(o, "MSIF_FIFO00 every 50 us: 0x%08x 0x%08x 0x%08x 0x%08x\n",
			 f[0], f[1], f[2], f[3]);
		slif_out(o, "SAMPLE_PCNT every 50 us: 0x%08x 0x%08x 0x%08x 0x%08x\n",
			 c[0], c[1], c[2], c[3]);
	}

	/* The clock framework's view: rates and parents */
	for (d = 0; d < CLK_NUM; d++) {
		struct clk_hw *hw;

		if (!slif->clks[d])
			continue;
		hw = __clk_get_hw(slif->clks[d]);
		slif_out(o, "clock %s: %lu Hz, parent %s\n", slif_clk_names[d],
			 clk_get_rate(slif->clks[d]),
			 clk_hw_get_parent(hw) ?
			 clk_hw_get_name(clk_hw_get_parent(hw)) : "none");
	}

	ret = regulator_is_enabled(slif->micbias);
	slif_out(o, "micbias: driver %s, regulator %s\n",
		 slif->micbias_on ? "on" : "off",
		 ret > 0 ? "on" : ret ? "error" : "off");
	slif_out(o, "format 0x%x, %u TDM slots, %s\n", slif->fmt, slif->slots,
		 slif->card_open ? "card stream" : "self test");
}

static int slif_regs_show(struct seq_file *m, void *unused)
{
	struct slif *slif = m->private;
	struct slif_out o = { .m = m };

	guard(mutex)(&slif->lock);
	slif_dump(slif, &o);
	return 0;
}

/* dump_ms after stage 7, and again 8 x dump_ms after it, into the log */
static void slif_dump_work(struct work_struct *work)
{
	struct slif *slif = container_of(to_delayed_work(work), struct slif,
					 dump_work);
	char tag[24];
	struct slif_out o = { .dev = slif->dev, .tag = tag };

	guard(mutex)(&slif->lock);
	if (slif->stage != SLIF_STAGE_RUN)
		return;
	snprintf(tag, sizeof(tag), "dump %u ms", dump_ms * (slif->dumps ? 8 : 1));
	slif_dump(slif, &o);
	if (!slif->dumps++)
		schedule_delayed_work(&slif->dump_work, msecs_to_jiffies(7 * dump_ms));
}
DEFINE_SHOW_ATTRIBUTE(slif_regs);

static void slif_debugfs_remove(void *data)
{
	struct slif *slif = data;

	debugfs_remove_recursive(slif->debugfs);
	cancel_delayed_work_sync(&slif->dump_work);
	cancel_delayed_work_sync(&slif->mute_work);
	guard(mutex)(&slif->lock);
	slif_close(slif);
}

/* ---- probe: no hardware access at all ---- */

static int slif_probe(struct platform_device *pdev)
{
	static const char * const pd_names[] = { "aud", "vts" };
	static const struct dev_pm_domain_attach_data pd_data = {
		.pd_names = pd_names,
		.num_pd_names = ARRAY_SIZE(pd_names),
		.pd_flags = PD_FLAG_NO_DEV_LINK,
	};
	struct device *dev = &pdev->dev;
	struct slif *slif;
	unsigned int i, r;
	int ret;

	slif = devm_kzalloc(dev, sizeof(*slif), GFP_KERNEL);
	if (!slif)
		return -ENOMEM;
	slif->dev = dev;
	platform_set_drvdata(pdev, slif);

	ret = devm_mutex_init(dev, &slif->lock);
	if (ret)
		return ret;

	slif->sfr_base = devm_platform_ioremap_resource_byname(pdev, "sfr");
	if (IS_ERR(slif->sfr_base))
		return PTR_ERR(slif->sfr_base);
	for (i = 0; i < SLIF_NUM_DMIC; i++) {
		char name[] = "dmic_audN";

		name[8] = '0' + i;
		slif->dm_base[i] = devm_platform_ioremap_resource_byname(pdev, name);
		if (IS_ERR(slif->dm_base[i]))
			return PTR_ERR(slif->dm_base[i]);
	}

	for (i = 0; i < CLK_NUM; i++) {
		if (i == CLK_DMIC_PAD)
			slif->clks[i] = devm_clk_get_optional(dev, slif_clk_names[i]);
		else
			slif->clks[i] = devm_clk_get(dev, slif_clk_names[i]);
		if (IS_ERR(slif->clks[i]))
			return dev_err_probe(dev, PTR_ERR(slif->clks[i]),
					     "clock %s\n", slif_clk_names[i]);
	}
	if (!slif->clks[CLK_DMIC_PAD])
		dev_warn(dev, "no dmic_pad clock: the pads' clock gate is left as it is\n");

	slif->sysreg_vts = syscon_regmap_lookup_by_compatible("samsung,exynos2200-vts-sysreg");
	if (IS_ERR(slif->sysreg_vts))
		return dev_err_probe(dev, PTR_ERR(slif->sysreg_vts), "SYSREG_VTS\n");
	slif->sysreg_aud = syscon_regmap_lookup_by_compatible("samsung,exynos2200-aud-sysreg");
	if (IS_ERR(slif->sysreg_aud))
		return dev_err_probe(dev, PTR_ERR(slif->sysreg_aud), "SYSREG_AUD\n");
	slif->cmu_aud = syscon_regmap_lookup_by_compatible("samsung,exynos2200-cmu-aud");
	if (IS_ERR(slif->cmu_aud)) {
		dev_warn(dev, "no CMU_AUD syscon: its readback is left out\n");
		slif->cmu_aud = NULL;
	}
	slif->micbias = devm_regulator_get(dev, "micbias");
	if (IS_ERR(slif->micbias))
		return dev_err_probe(dev, PTR_ERR(slif->micbias), "micbias\n");
	INIT_DELAYED_WORK(&slif->dump_work, slif_dump_work);
	INIT_DELAYED_WORK(&slif->mute_work, slif_mute_work);
	slif->mute_ms = 250;
	slif->pmu = exynos_get_pmu_regmap();
	if (IS_ERR(slif->pmu))
		return dev_err_probe(dev, PTR_ERR(slif->pmu), "PMU\n");

	/* Two domains: the platform core attaches none, and nothing powers on */
	ret = devm_pm_domain_attach_list(dev, &pd_data, &slif->pds);
	if (ret < 0)
		return dev_err_probe(dev, ret, "power domains\n");
	if (ret != ARRAY_SIZE(pd_names))
		return dev_err_probe(dev, -ENODEV, "need the aud and vts power domains\n");

	for (r = 0; r < SFR_NUM; r++)
		slif->sfr[r] = slif_sfr_regs[r].init;
	for (i = 0; i < SLIF_NUM_DMIC; i++)
		for (r = 0; r < DM_NUM; r++)
			slif->dm[i][r] = slif_dm_regs[r].init;

	slif->debugfs = debugfs_create_dir("exynos2200-slif", NULL);
	debugfs_create_file_unsafe("test", 0600, slif->debugfs, slif,
				   &slif_test_fops);
	debugfs_create_file("regs", 0400, slif->debugfs, slif, &slif_regs_fops);
	ret = devm_add_action_or_reset(dev, slif_debugfs_remove, slif);
	if (ret)
		return ret;

	ret = devm_snd_soc_register_component(dev, &slif_component, &slif_dai, 1);
	if (ret)
		return dev_err_probe(dev, ret, "component\n");

	dev_info(dev, "probed: nothing powered, stop_after=%u trace_delay_ms=%u\n",
		 stop_after, trace_delay_ms);
	return 0;
}

static const struct of_device_id slif_of_match[] = {
	{ .compatible = "samsung,exynos2200-slif" },
	{ }
};
MODULE_DEVICE_TABLE(of, slif_of_match);

static struct platform_driver slif_driver = {
	.probe = slif_probe,
	.driver = {
		.name = "exynos2200-slif",
		.of_match_table = slif_of_match,
	},
};
module_platform_driver(slif_driver);

MODULE_DESCRIPTION("Exynos2200 Serial LIF digital microphone interface");
MODULE_LICENSE("GPL");
