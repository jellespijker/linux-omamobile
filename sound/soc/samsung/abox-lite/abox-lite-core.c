// SPDX-License-Identifier: GPL-2.0-only
/*
 * ABOX (Exynos2200, ABOX 4.0.1) driven by the AP without the DSP firmware:
 * the core. It owns the register map of the "sfr" window, the AUD power
 * domain through runtime PM on its own device, the fixed routes through
 * SPUS (playback) and SPUM (capture), and creates its children (RDMA, WDMA,
 * UAIF), whose drivers are in this module too.
 *
 * Nothing touches the hardware at probe. Runtime resume runs the part of
 * the vendor's abox_enable() (sound/soc/samsung/abox/abox.c) that does not
 * concern the DSP cores, in the order the A0 test proved on the phone
 * (WS-P exynos2200-audtest): clocks, SYSREG_AUD ACP, PMU pad retention, then
 * the SFR state the vendor writes at probe and restores at every enable
 * (abox_soc_4.c apply_patch(), abox_restore_register()), the idle routes of
 * the stock mixer paths, and the DRAM (system power) request
 * (abox_request_dram_on()), then core 0 of the DSP is parked in a WFI loop
 * (abox-lite-cpu.c; the ABOX DMAs reach DRAM only with it powered). No
 * firmware runs, no IPC, no ABOX GIC (the
 * optional fw_verify hand-off only places the signed image in SRAM for the
 * hypervisor's check).
 *
 * Bring-up aids, as module parameters (writable at run time):
 *  trace_delay_ms   announce each SFR, SYSREG, PMU and clock access ("about
 *                   to write 0x18c51000: RDMA0 CTRL = ...") and wait this
 *                   long before making it, so the last line that leaves the
 *                   phone names an access that hung. Applies to sleepable
 *                   paths; the PCM trigger, pointer and timer are untraced.
 *  init_stop_after  stop the enable sequence after step N (1 clocks, 2 ACP,
 *                   3 pad retention, 4 SFR defaults, 5 idle routes,
 *                   6 system power); 0 runs it all. A stopped sequence leaves
 *                   the block unusable for streams until the next resume.
 *  syspower         make the DRAM request (default on, as the vendor).
 *  cpu_park,        (abox-lite-cpu.c) park DSP core 0 in a WFI loop at the
 *  cpu_stop_after   end of the enable sequence (default on, stage 2).
 *  fw_verify,       (abox-lite-fw.c) hand the stock signed calliope_sram.bin
 *  fw_stop_after    to the hypervisor between steps 5 and 6, once per boot,
 *                   for the AUD S2MPU; the DSP cores still stay off.
 *
 * Every register write cites its vendor source; the register definitions
 * are in abox-lite-regs.h.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "abox-lite-priv.h"
#include "abox-lite-regs.h"

static unsigned int trace_delay_ms;
module_param(trace_delay_ms, uint, 0644);
MODULE_PARM_DESC(trace_delay_ms,
		 "Log each hardware access and wait this many ms before it (0: off)");

static unsigned int init_stop_after;
module_param(init_stop_after, uint, 0644);
MODULE_PARM_DESC(init_stop_after,
		 "Stop the enable sequence after step N: 1 clocks, 2 ACP, 3 pads, 4 SFR defaults, 5 idle routes, 6 system power (0: all)");

static bool syspower = true;
module_param(syspower, bool, 0644);
MODULE_PARM_DESC(syspower, "Request DRAM access (SYSPOWER_CTRL) at enable, as the vendor (default on)");

/* PMU (vendor abox.c:68-69): audio pad retention release */
#define ABOX_LITE_PMU_PAD_NORMAL	0x18a0
#define ABOX_LITE_PMU_PAD_NORMAL_MASK	BIT(11)
/* SYSREG_AUD (stock DT samsung,sys_acp_con = <0x404 0x10000>) */
#define ABOX_LITE_SYSREG_CA32_CON1	0x0404
#define ABOX_LITE_SYSREG_AINACT		BIT(16)
/* abox.c: DRAM_TIMEOUT_NS */
#define ABOX_LITE_SYSPOWER_TIMEOUT_US	10000

static DEFINE_MUTEX(abox_lite_instance_lock);
static struct abox_lite *abox_lite_instance;
static struct platform_driver abox_lite_core_driver;

/* ---------------------------------------------------------------------- */
/* Register access */

void abox_lite_trace(struct abox_lite *abox, const char *fmt, ...)
{
	unsigned int ms = READ_ONCE(trace_delay_ms);
	struct va_format vaf;
	va_list args;

	if (!ms)
		return;

	va_start(args, fmt);
	vaf.fmt = fmt;
	vaf.va = &args;
	dev_info(abox->dev, "about to %pV\n", &vaf);
	va_end(args);
	msleep(ms);
}
EXPORT_SYMBOL_NS_GPL(abox_lite_trace, ABOX_LITE_NS);

int abox_lite_write(struct abox_lite *abox, unsigned int reg, u32 val,
		    const char *name)
{
	int err;

	abox_lite_trace(abox, "write %#llx: %s = %#010x",
			(unsigned long long)abox->sfr_phys + reg, name, val);
	err = regmap_write(abox->regmap, reg, val);
	if (err)
		dev_err(abox->dev, "write %s (%#x) = %#x: %d\n", name, reg, val,
			err);
	return err;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_write, ABOX_LITE_NS);

int abox_lite_update(struct abox_lite *abox, unsigned int reg, u32 mask,
		     u32 val, const char *name)
{
	int err;

	abox_lite_trace(abox, "update %#llx: %s mask %#010x = %#010x",
			(unsigned long long)abox->sfr_phys + reg, name, mask,
			val);
	err = regmap_update_bits(abox->regmap, reg, mask, val);
	if (err)
		dev_err(abox->dev, "update %s (%#x): %d\n", name, reg, err);
	return err;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_update, ABOX_LITE_NS);

int abox_lite_read(struct abox_lite *abox, unsigned int reg, u32 *val,
		   const char *name)
{
	unsigned int v = 0;
	int err;

	abox_lite_trace(abox, "read %#llx: %s",
			(unsigned long long)abox->sfr_phys + reg, name);
	err = regmap_read(abox->regmap, reg, &v);
	if (err)
		dev_err(abox->dev, "read %s (%#x): %d\n", name, reg, err);
	*val = v;
	return err;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_read, ABOX_LITE_NS);

/*
 * Diagnostic read of any register of the sfr window, bypassing the
 * register map's read list. Only for registers abox_soc_4.h defines, and
 * only while the window is powered: the vendor reads the whole window at
 * these points itself (abox_dbg.c: abox_dbg_dump_simple(), memcpy_fromio
 * of sfr_base, called on an RDMA disable timeout, abox_rdma.c:1410, and a
 * SYSPOWER timeout, abox.c:1096).
 */
int abox_lite_diag_read(struct abox_lite *abox, unsigned int reg, u32 *val)
{
	*val = 0;
	if (!READ_ONCE(abox->powered))
		return -EPERM;
	if (reg & 3 || reg >= abox->sfr_size)
		return -EINVAL;
	*val = readl(abox->sfr + reg);
	return 0;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_diag_read, ABOX_LITE_NS);

u32 abox_lite_sysreg_read(struct abox_lite *abox, unsigned int off)
{
	abox_lite_trace(abox, "read %#llx: SYSREG_AUD",
			(unsigned long long)abox->sysreg_phys + off);
	return readl(abox->sysreg + off);
}
EXPORT_SYMBOL_NS_GPL(abox_lite_sysreg_read, ABOX_LITE_NS);

void abox_lite_sysreg_write(struct abox_lite *abox, unsigned int off, u32 val)
{
	abox_lite_trace(abox, "write %#llx: SYSREG_AUD = %#x",
			(unsigned long long)abox->sysreg_phys + off, val);
	writel(val, abox->sysreg + off);
}
EXPORT_SYMBOL_NS_GPL(abox_lite_sysreg_write, ABOX_LITE_NS);

int abox_lite_write_atomic(struct abox_lite *abox, unsigned int reg, u32 val)
{
	return regmap_write(abox->regmap, reg, val);
}
EXPORT_SYMBOL_NS_GPL(abox_lite_write_atomic, ABOX_LITE_NS);

int abox_lite_read_atomic(struct abox_lite *abox, unsigned int reg, u32 *val)
{
	unsigned int v = 0;
	int err;

	err = regmap_read(abox->regmap, reg, &v);
	*val = v;
	return err;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_read_atomic, ABOX_LITE_NS);

/*
 * The register map. The route registers are cached with a reset value of
 * 0 (the stock mixer paths' idle state, "RESERVED") so that a route can be
 * changed field by field without reading the hardware; they are written
 * with 0 at every enable so that cache and hardware agree. Everything else
 * is uncached. Only the registers this driver reads are readable (a
 * debugfs dump then cannot read anything else), only the blocks it writes
 * are writable, and the map is cache-only while the domain is off: a stray
 * access then fails instead of hanging the bus.
 */
static const struct reg_default abox_lite_route_defaults[] = {
	{ ABOX_LITE_ROUTE_CTRL0, 0 },
	{ ABOX_LITE_ROUTE_CTRL1, 0 },
	{ ABOX_LITE_ROUTE_CTRL3, 0 },
	{ ABOX_LITE_ROUTE_CTRL4, 0 },
	{ ABOX_LITE_ROUTE_CTRL5, 0 },
	{ ABOX_LITE_ROUTE_CTRL_CONNECT, 0 },
	{ ABOX_LITE_SPUS_CTRL_FC0 + 0x00, 0 },
	{ ABOX_LITE_SPUS_CTRL_FC0 + 0x04, 0 },
	{ ABOX_LITE_SPUS_CTRL_FC0 + 0x08, 0 },
	{ ABOX_LITE_SPUS_CTRL_FC0 + 0x0c, 0 },
	{ ABOX_LITE_SPUS_CTRL_FC0 + 0x10, 0 },
	{ ABOX_LITE_SPUS_CTRL_FC0 + 0x14, 0 },
	{ ABOX_LITE_SPUS_CTRL_SIFS_SEL0, 0 },
	{ ABOX_LITE_SPUS_CTRL_SIFS_SEL0 + 0x04, 0 },
	{ ABOX_LITE_SPUS_MIXP_FORMAT, 0 },
	{ ABOX_LITE_SPUS_SIFS_CH_CTRL0, 0 },
	{ ABOX_LITE_SPUS_SIFS_CH_CTRL1, 0 },
	{ ABOX_LITE_SPUM_CTRL_FC0 + 0x00, 0 },
	{ ABOX_LITE_SPUM_CTRL_FC0 + 0x04, 0 },
	{ ABOX_LITE_SPUM_CTRL_FC0 + 0x08, 0 },
	{ ABOX_LITE_SPUM_CTRL_FC0 + 0x0c, 0 },
	{ ABOX_LITE_SPUM_CTRL_FC0 + 0x10, 0 },
	{ ABOX_LITE_SPUM_CTRL_FC0 + 0x14, 0 },
	{ ABOX_LITE_SPUM_SIFM_CH_CTRL0, 0 },
	{ ABOX_LITE_SPUM_SIFM_CH_CTRL0 + 0x04, 0 },
	{ ABOX_LITE_SPUM_SIFM_CH_CTRL0 + 0x08, 0 },
};

static bool abox_lite_is_route_reg(unsigned int reg)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(abox_lite_route_defaults); i++)
		if (abox_lite_route_defaults[i].reg == reg)
			return true;
	return false;
}

static bool abox_lite_is_dma_reg(unsigned int reg, unsigned int base)
{
	unsigned int off;

	if (reg < base || reg >= base + ABOX_LITE_NUM_DMA * ABOX_LITE_DMA_BLOCK_SIZE)
		return false;
	off = (reg - base) % ABOX_LITE_DMA_BLOCK_SIZE;
	switch (off) {
	case ABOX_LITE_DMA_CTRL:
	case ABOX_LITE_DMA_BUF_CTRL:
	case ABOX_LITE_DMA_BUF_STR:
	case ABOX_LITE_DMA_BUF_END:
	case ABOX_LITE_DMA_BUF_OFFSET:
	case ABOX_LITE_DMA_STR_POINT:
	case ABOX_LITE_DMA_VOL_FACTOR:
	case ABOX_LITE_DMA_BIT_CTRL:
		return true;
	default:
		return false;
	}
}

static bool abox_lite_is_dma_status(unsigned int reg)
{
	unsigned int base;

	if (reg >= 0x1000 && reg < 0x1000 + ABOX_LITE_NUM_DMA * ABOX_LITE_DMA_BLOCK_SIZE)
		base = 0x1000;
	else if (reg >= 0x3000 && reg < 0x3000 + ABOX_LITE_NUM_DMA * ABOX_LITE_DMA_BLOCK_SIZE)
		base = 0x3000;
	else
		return false;
	return (reg - base) % ABOX_LITE_DMA_BLOCK_SIZE == ABOX_LITE_DMA_STATUS;
}

static bool abox_lite_readable(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case ABOX_LITE_VERSION:
	case ABOX_LITE_SYSPOWER_STATUS:
	case ABOX_LITE_QCHANNEL_DISABLE:
		return true;
	}
	return abox_lite_is_route_reg(reg) || abox_lite_is_dma_status(reg);
}

static bool abox_lite_writeable(struct device *dev, unsigned int reg)
{
	unsigned int off;

	switch (reg) {
	case ABOX_LITE_SYSPOWER_CTRL:
	case ABOX_LITE_DYN_CLOCK_OFF:
	case ABOX_LITE_DYN_CLOCK_OFF1:
	case ABOX_LITE_DYN_CLOCK_OFF2:
	case ABOX_LITE_QCHANNEL_DISABLE:
	case ABOX_LITE_SPUS_LATENCY_CTRL0:
	case ABOX_LITE_SPUS_CTRL_FLUSH:
	case ABOX_LITE_SIDETONE_CTRL:
		return true;
	}
	if (abox_lite_is_route_reg(reg))
		return true;
	if (reg >= ABOX_LITE_SPUS_SIFS_CNT(0) && reg <= ABOX_LITE_SPUS_SIFS_CNT(6))
		return true;
	if (reg >= 0x0300 && reg <= ABOX_LITE_SPUS_SBANK_DSG)
		return true;
	if (reg >= 0x0500 && reg <= ABOX_LITE_SPUM_SBANK_DSG)
		return true;
	if (reg >= 0x0c00 && reg < 0x0c00 + ABOX_LITE_NUM_UAIF * 0x20) {
		off = (reg - 0x0c00) % 0x20;
		return off == ABOX_LITE_UAIF_CTRL0 || off == ABOX_LITE_UAIF_CTRL1;
	}
	return abox_lite_is_dma_reg(reg, 0x1000) || abox_lite_is_dma_reg(reg, 0x3000);
}

static bool abox_lite_volatile(struct device *dev, unsigned int reg)
{
	return !abox_lite_is_route_reg(reg);
}

static const struct regmap_config abox_lite_regmap_config = {
	.name = "sfr",
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = 0x3fffc,
	.readable_reg = abox_lite_readable,
	.writeable_reg = abox_lite_writeable,
	.volatile_reg = abox_lite_volatile,
	.reg_defaults = abox_lite_route_defaults,
	.num_reg_defaults = ARRAY_SIZE(abox_lite_route_defaults),
	.cache_type = REGCACHE_MAPLE,
	.fast_io = true,
};

/* ---------------------------------------------------------------------- */
/* The enable sequence (runtime resume) */

/*
 * Vendor abox_soc_4.c reg_patch_evt1[] and reg_default_evt1[], written by
 * apply_patch() at probe and restored by regcache_sync() at every
 * abox_enable(): bus attributes and default volume of every DMA, and the
 * SRAM bank layout of SPUS and SPUM. Left out: the default buffer
 * addresses (the vendor's IOVAs; every stream programs its own), UDMA,
 * WDMA_DEBUG and ATUNE, which this path does not use.
 */
static int abox_lite_write_defaults(struct abox_lite *abox)
{
	static const struct {
		unsigned int reg;
		u32 val;
		const char *name;
	} sys[] = {
		{ ABOX_LITE_DYN_CLOCK_OFF, 0x6, "DYN_CLOCK_OFF" },
		{ ABOX_LITE_DYN_CLOCK_OFF1, 0x10000000, "DYN_CLOCK_OFF1" },
		{ ABOX_LITE_DYN_CLOCK_OFF2, 0x0, "DYN_CLOCK_OFF2" },
		{ ABOX_LITE_SPUS_SBANK_ASRC(0), (0x340 << 16) | (0x1800 + 0x000), "SPUS_SBANK_ASRC0" },
		{ ABOX_LITE_SPUS_SBANK_ASRC(1), (0x220 << 16) | (0x1800 + 0x340), "SPUS_SBANK_ASRC1" },
		{ ABOX_LITE_SPUS_SBANK_ASRC(2), (0x220 << 16) | (0x1800 + 0x560), "SPUS_SBANK_ASRC2" },
		{ ABOX_LITE_SPUS_SBANK_ASRC(3), (0x190 << 16) | (0x1800 + 0x780), "SPUS_SBANK_ASRC3" },
		{ ABOX_LITE_SPUS_SBANK_ASRC(4), (0x340 << 16) | (0x2200 + 0x000), "SPUS_SBANK_ASRC4" },
		{ ABOX_LITE_SPUS_SBANK_ASRC(5), (0x220 << 16) | (0x2200 + 0x340), "SPUS_SBANK_ASRC5" },
		{ ABOX_LITE_SPUS_SBANK_ASRC(6), (0x220 << 16) | (0x2200 + 0x560), "SPUS_SBANK_ASRC6" },
		{ ABOX_LITE_SPUS_SBANK_ASRC(7), (0x190 << 16) | (0x2200 + 0x780), "SPUS_SBANK_ASRC7" },
		{ ABOX_LITE_SPUS_SBANK_MIXP, (SZ_128 << 16) | (0x2c00 + 0x000), "SPUS_SBANK_MIXP" },
		{ ABOX_LITE_SPUS_SBANK_SIDETONE, (SZ_128 << 16) | (0x2c00 + 0x080), "SPUS_SBANK_SIDETONE" },
		{ ABOX_LITE_SPUS_SBANK_STMIX, (SZ_128 << 16) | (0x2c00 + 0x100), "SPUS_SBANK_STMIX" },
		{ ABOX_LITE_SPUS_SBANK_USG, (SZ_128 << 16) | (0x2e00 + 0x000), "SPUS_SBANK_USG0" },
		{ ABOX_LITE_SPUS_SBANK_BQF, (SZ_128 << 16) | (0x2e00 + 0x080), "SPUS_SBANK_BQF0" },
		{ ABOX_LITE_SPUS_SBANK_DRC, (SZ_128 << 16) | (0x2e00 + 0x100), "SPUS_SBANK_DRC0" },
		{ ABOX_LITE_SPUS_SBANK_DSG, (SZ_128 << 16) | (0x2e00 + 0x180), "SPUS_SBANK_DSG0" },
		{ ABOX_LITE_SPUM_SBANK_ASRC(0), (0x2c0 << 16) | (0x1800 + 0x000), "SPUM_SBANK_ASRC0" },
		{ ABOX_LITE_SPUM_SBANK_ASRC(1), (0x1a0 << 16) | (0x1800 + 0x2c0), "SPUM_SBANK_ASRC1" },
		{ ABOX_LITE_SPUM_SBANK_ASRC(2), (0x1a0 << 16) | (0x1800 + 0x460), "SPUM_SBANK_ASRC2" },
		{ ABOX_LITE_SPUM_SBANK_ASRC(3), (0x190 << 16) | (0x1800 + 0x600), "SPUM_SBANK_ASRC3" },
		{ ABOX_LITE_SPUM_SBANK_USG, (SZ_128 << 16) | (0x2000 + 0x000), "SPUM_SBANK_USG0" },
		{ ABOX_LITE_SPUM_SBANK_BQF, (SZ_128 << 16) | (0x2000 + 0x080), "SPUM_SBANK_BQF0" },
		{ ABOX_LITE_SPUM_SBANK_DRC, (SZ_128 << 16) | (0x2000 + 0x100), "SPUM_SBANK_DRC0" },
		{ ABOX_LITE_SPUM_SBANK_DSG, (SZ_128 << 16) | (0x2000 + 0x180), "SPUM_SBANK_DSG0" },
	};
	char name[32];
	unsigned int i, b;
	int err;

	for (i = 0; i < ARRAY_SIZE(sys); i++) {
		err = abox_lite_write(abox, sys[i].reg, sys[i].val, sys[i].name);
		if (err)
			return err;
	}

	for (i = 0; i < ABOX_LITE_NUM_DMA; i++) {
		/* 512 bytes of SPUS/SPUM SRAM per RDMA/NSRC (reg_default_evt1) */
		snprintf(name, sizeof(name), "SPUS_SBANK_RDMA%u", i);
		err = abox_lite_write(abox, ABOX_LITE_SPUS_SBANK_RDMA(i),
				      (SZ_512 << 16) | (i * SZ_512), name);
		if (err)
			return err;
		snprintf(name, sizeof(name), "SPUM_SBANK_NSRC%u", i);
		err = abox_lite_write(abox, ABOX_LITE_SPUM_SBANK_NSRC(i),
				      (SZ_512 << 16) | (i * SZ_512), name);
		if (err)
			return err;
	}

	for (i = 0; i < ABOX_LITE_NUM_DMA; i++) {
		/* RDMA: reg_patch_evt1 CTRL, reg_default_evt1 VOL_FACTOR, BIT_CTRL */
		b = 0x1000 + i * ABOX_LITE_DMA_BLOCK_SIZE;
		snprintf(name, sizeof(name), "RDMA%u CTRL", i);
		err = abox_lite_write(abox, b + ABOX_LITE_DMA_CTRL,
				      FIELD_PREP(ABOX_LITE_DMA_AXCACHE, ABOX_LITE_RDMA_AXCACHE_DEFAULT) |
				      FIELD_PREP(ABOX_LITE_DMA_BURST_LEN, 4), name);
		if (err)
			return err;
		snprintf(name, sizeof(name), "RDMA%u VOL_FACTOR", i);
		err = abox_lite_write(abox, b + ABOX_LITE_DMA_VOL_FACTOR,
				      ABOX_LITE_DMA_VOL_UNITY, name);
		if (err)
			return err;
		snprintf(name, sizeof(name), "RDMA%u BIT_CTRL", i);
		err = abox_lite_write(abox, b + ABOX_LITE_DMA_BIT_CTRL,
				      FIELD_PREP(ABOX_LITE_DMA_DST_BIT_WIDTH, 1), name);
		if (err)
			return err;

		/* WDMA: the same, AXCACHE 0x7 */
		b = 0x3000 + i * ABOX_LITE_DMA_BLOCK_SIZE;
		snprintf(name, sizeof(name), "WDMA%u CTRL", i);
		err = abox_lite_write(abox, b + ABOX_LITE_DMA_CTRL,
				      FIELD_PREP(ABOX_LITE_DMA_AXCACHE, ABOX_LITE_WDMA_AXCACHE_DEFAULT) |
				      FIELD_PREP(ABOX_LITE_DMA_BURST_LEN, 4), name);
		if (err)
			return err;
		snprintf(name, sizeof(name), "WDMA%u VOL_FACTOR", i);
		err = abox_lite_write(abox, b + ABOX_LITE_DMA_VOL_FACTOR,
				      ABOX_LITE_DMA_VOL_UNITY, name);
		if (err)
			return err;
		snprintf(name, sizeof(name), "WDMA%u BIT_CTRL", i);
		err = abox_lite_write(abox, b + ABOX_LITE_DMA_BIT_CTRL,
				      FIELD_PREP(ABOX_LITE_DMA_DST_BIT_WIDTH, 1), name);
		if (err)
			return err;
	}

	/*
	 * The clean state the vendor's abox_cleanup() leaves on 4.0.1
	 * (abox.c: abox_cleanup_dummy_start(), abox_cleanup_sidetone()): no
	 * DUMMY_START (the RDMA CTRL writes above clear it too) and the
	 * sidetone off.
	 */
	err = abox_lite_write(abox, ABOX_LITE_SPUS_LATENCY_CTRL0, 0,
			      "SPUS_LATENCY_CTRL0");
	if (err)
		return err;
	return abox_lite_write(abox, ABOX_LITE_SIDETONE_CTRL, 0, "SIDETONE_CTRL");
}

/* The stock mixer paths' idle routing: every SPUS OUT, UAIF SPK, NSRC "RESERVED" */
static int abox_lite_write_idle_routes(struct abox_lite *abox)
{
	char name[32];
	unsigned int i;
	int err;

	for (i = 0; i < ARRAY_SIZE(abox_lite_route_defaults); i++) {
		snprintf(name, sizeof(name), "route %#x", abox_lite_route_defaults[i].reg);
		err = abox_lite_write(abox, abox_lite_route_defaults[i].reg, 0, name);
		if (err)
			return err;
	}
	return 0;
}

/* abox.c: abox_request_dram_on(), abox_check_dram_status() */
static int abox_lite_syspower(struct abox_lite *abox, bool on)
{
	u32 val = 0;
	ktime_t end;
	int err;

	err = abox_lite_write(abox, ABOX_LITE_SYSPOWER_CTRL,
			      on ? ABOX_LITE_SYSPOWER_BIT : 0, "SYSPOWER_CTRL");
	if (err)
		return err;

	end = ktime_add_us(ktime_get(), ABOX_LITE_SYSPOWER_TIMEOUT_US);
	abox_lite_trace(abox, "poll %#llx: SYSPOWER_STATUS for %d",
			(unsigned long long)abox->sfr_phys + ABOX_LITE_SYSPOWER_STATUS, on);
	for (;;) {
		err = abox_lite_read_atomic(abox, ABOX_LITE_SYSPOWER_STATUS, &val);
		if (!err && !!(val & ABOX_LITE_SYSPOWER_BIT) == on)
			break;
		if (ktime_after(ktime_get(), end)) {
			/* The vendor warns and goes on */
			dev_warn(abox->dev, "SYSPOWER_STATUS %#x: not %s after 10 ms\n",
				 val, on ? "granted" : "released");
			return 0;
		}
		udelay(10);
	}
	dev_info(abox->dev, "SYSPOWER_STATUS %#x: %s\n", val,
		 on ? "granted" : "released");
	return 0;
}

static void abox_lite_clocks_off(struct abox_lite *abox)
{
	if (!abox->clocks_on)
		return;
	clk_disable_unprepare(abox->clk_cnt);
	clk_disable_unprepare(abox->clk_bus);
	clk_disable_unprepare(abox->clk_audif);
	abox->clocks_on = false;
}

static int abox_lite_clocks_on(struct abox_lite *abox)
{
	int err;

	/* abox.c: abox_enable() clk_enable(audif); samsung_abox_probe() prepares bus, cnt */
	abox_lite_trace(abox, "enable clock audif");
	err = clk_prepare_enable(abox->clk_audif);
	if (err)
		return err;
	abox_lite_trace(abox, "enable clock bus");
	err = clk_prepare_enable(abox->clk_bus);
	if (err)
		goto err_audif;
	abox_lite_trace(abox, "enable clock cnt");
	err = clk_prepare_enable(abox->clk_cnt);
	if (err)
		goto err_bus;
	abox->clocks_on = true;
	return 0;

err_bus:
	clk_disable_unprepare(abox->clk_bus);
err_audif:
	clk_disable_unprepare(abox->clk_audif);
	return err;
}

/* abox.c: abox_control_acp() with stock samsung,sys_acp_con = <0x404 0x10000> */
static void abox_lite_acp(struct abox_lite *abox, bool enable)
{
	u32 val;

	abox_lite_trace(abox, "read %#llx: SYSREG_AUD CA32_CON1",
			(unsigned long long)abox->sysreg_phys + ABOX_LITE_SYSREG_CA32_CON1);
	val = readl(abox->sysreg + ABOX_LITE_SYSREG_CA32_CON1);
	if (enable)
		val &= ~ABOX_LITE_SYSREG_AINACT;
	else
		val |= ABOX_LITE_SYSREG_AINACT;
	abox_lite_trace(abox, "write %#llx: SYSREG_AUD CA32_CON1 = %#x",
			(unsigned long long)abox->sysreg_phys + ABOX_LITE_SYSREG_CA32_CON1, val);
	writel(val, abox->sysreg + ABOX_LITE_SYSREG_CA32_CON1);
	abox->acp_on = enable;
}

static int abox_lite_runtime_resume(struct device *dev)
{
	struct abox_lite *abox = dev_get_drvdata(dev);
	unsigned int stop = READ_ONCE(init_stop_after);
	int err;

	abox->init_done = false;
	dev_info(dev, "enable: AUD domain on%s\n",
		 stop ? ", stopping early as asked" : "");

	/* 1. Clocks */
	err = abox_lite_clocks_on(abox);
	if (err) {
		dev_err(dev, "enable: clocks: %d\n", err);
		return err;
	}
	dev_info(dev, "enable 1: clocks on, audif %lu Hz, bus %lu Hz, cnt %lu Hz\n",
		 clk_get_rate(abox->clk_audif), clk_get_rate(abox->clk_bus),
		 clk_get_rate(abox->clk_cnt));
	if (stop == 1)
		return 0;

	/* 2. ACP (SYSREG_AUD) */
	abox_lite_acp(abox, true);
	dev_info(dev, "enable 2: SYSREG_AUD AINACT cleared\n");
	if (stop == 2)
		return 0;

	/* 3. Pad retention release, abox.c: abox_pad_retention(false) */
	abox_lite_trace(abox, "update PMU %#x: ABOX_PAD_NORMAL bit 11",
			ABOX_LITE_PMU_PAD_NORMAL);
	err = regmap_update_bits(abox->pmu, ABOX_LITE_PMU_PAD_NORMAL,
				 ABOX_LITE_PMU_PAD_NORMAL_MASK,
				 ABOX_LITE_PMU_PAD_NORMAL_MASK);
	if (err) {
		dev_err(dev, "enable: pad retention: %d\n", err);
		goto err_acp;
	}
	dev_info(dev, "enable 3: pad retention released\n");
	if (stop == 3)
		return 0;

	/* From here on the sfr window is written */
	regcache_cache_only(abox->regmap, false);
	WRITE_ONCE(abox->powered, true);

	/* 4. SFR defaults (abox_soc_4.c apply_patch, abox.c abox_restore_register) */
	err = abox_lite_write_defaults(abox);
	if (err)
		goto err_sfr;
	dev_info(dev, "enable 4: SFR defaults written\n");
	if (stop == 4)
		return 0;

	/* 5. Idle routes */
	err = abox_lite_write_idle_routes(abox);
	if (err)
		goto err_sfr;
	dev_info(dev, "enable 5: routes idle\n");
	if (stop == 5)
		return 0;

	/*
	 * 5b. Optional signed-firmware hand-off to the hypervisor
	 * (abox-lite-fw.c, fw_verify=1), in the vendor's place: abox.c
	 * abox_enable() downloads the firmware after abox_restore_register()
	 * and before abox_request_dram_on(). Never powers the DSP cores.
	 */
	abox_lite_fw_enable(abox);

	/* 6. System (DRAM) power request, abox.c:3419 */
	if (READ_ONCE(syspower)) {
		err = abox_lite_syspower(abox, true);
		if (err)
			goto err_sfr;
		abox->syspower_on = true;
		dev_info(dev, "enable 6: system power requested\n");
	} else {
		dev_info(dev, "enable 6: system power request skipped (syspower=0)\n");
	}

	/*
	 * 7. Optional, cpu_park=1 (abox-lite-cpu.c): the cores in a WFI loop,
	 * where abox_enable() powers them (abox.c:3422-3423, after the DRAM
	 * request).
	 */
	abox_lite_cpu_enable(abox);

	abox->init_done = true;
	return 0;

err_sfr:
	WRITE_ONCE(abox->powered, false);
	regcache_cache_only(abox->regmap, true);
err_acp:
	if (abox->acp_on)
		abox_lite_acp(abox, false);
	abox_lite_clocks_off(abox);
	return err;
}

/* The vendor's abox_disable() without the DSP and IPC parts */
static int abox_lite_runtime_suspend(struct device *dev)
{
	struct abox_lite *abox = dev_get_drvdata(dev);

	dev_info(dev, "disable\n");

	/* Parked cores off first, while the DRAM request still stands */
	if (READ_ONCE(abox->powered))
		abox_lite_cpu_disable(abox);

	if (abox->syspower_on) {
		/* abox.c:3454 abox_request_dram_on(false) */
		abox_lite_syspower(abox, false);
		abox->syspower_on = false;
	}
	abox->init_done = false;
	WRITE_ONCE(abox->powered, false);
	regcache_cache_only(abox->regmap, true);
	regcache_mark_dirty(abox->regmap);

	/* abox.c:3449 abox_control_acp(false); pad retention is left to the PMU */
	if (abox->acp_on)
		abox_lite_acp(abox, false);
	abox_lite_clocks_off(abox);
	return 0;
}

static const struct dev_pm_ops abox_lite_pm_ops = {
	RUNTIME_PM_OPS(abox_lite_runtime_suspend, abox_lite_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

/* ---------------------------------------------------------------------- */
/* Interface for the children (abox-lite.h, abox-lite-priv.h) */

struct abox_lite *abox_lite_from_child(struct device *child)
{
	struct device *parent = child->parent;
	struct abox_lite *abox;

	if (!parent || parent->driver != &abox_lite_core_driver.driver)
		return ERR_PTR(-EPROBE_DEFER);
	abox = dev_get_drvdata(parent);
	return abox ?: ERR_PTR(-EPROBE_DEFER);
}
EXPORT_SYMBOL_NS_GPL(abox_lite_from_child, ABOX_LITE_NS);

int abox_lite_child_offset(struct abox_lite *abox, struct device *child)
{
	struct resource res;
	int err;

	err = of_address_to_resource(child->of_node, 0, &res);
	if (err)
		return err;
	if (res.start < abox->sfr_phys ||
	    res.end >= abox->sfr_phys + abox->sfr_size)
		return -EINVAL;
	return res.start - abox->sfr_phys;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_child_offset, ABOX_LITE_NS);

struct regmap *abox_lite_regmap(struct abox_lite *abox)
{
	return abox->regmap;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_regmap, ABOX_LITE_NS);

struct device *abox_lite_dma_dev(struct abox_lite *abox)
{
	return abox->dev;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_dma_dev, ABOX_LITE_NS);

struct abox_lite *abox_lite_find(void)
{
	struct abox_lite *abox;

	mutex_lock(&abox_lite_instance_lock);
	abox = abox_lite_instance;
	if (abox)
		get_device(abox->dev);
	mutex_unlock(&abox_lite_instance_lock);
	return abox;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_find, ABOX_LITE_NS);

int abox_lite_pm_get(struct abox_lite *abox)
{
	return pm_runtime_resume_and_get(abox->dev);
}
EXPORT_SYMBOL_NS_GPL(abox_lite_pm_get, ABOX_LITE_NS);

void abox_lite_pm_put(struct abox_lite *abox)
{
	pm_runtime_mark_last_busy(abox->dev);
	pm_runtime_put_autosuspend(abox->dev);
}
EXPORT_SYMBOL_NS_GPL(abox_lite_pm_put, ABOX_LITE_NS);

struct clk *abox_lite_audif_clk(struct abox_lite *abox)
{
	return abox->clk_audif;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_audif_clk, ABOX_LITE_NS);

/*
 * abox.c: abox_register_bclk_usage() with samsung,uaif-max-div = 0x200:
 * AUDIF = 384 kHz (352.8 kHz) x 96 x 2 = 73.728 MHz (67.7376 MHz), or the
 * bit clock if that is higher.
 */
int abox_lite_set_audif_rate(struct abox_lite *abox, unsigned int rate,
			     unsigned long bclk_rate)
{
	unsigned long audif;
	int err;

	audif = (rate % 44100 == 0) ? 352800UL * 96 * 2 : 384000UL * 96 * 2;
	if (audif < bclk_rate)
		audif = bclk_rate;

	abox_lite_trace(abox, "set clock audif to %lu Hz", audif);
	err = clk_set_rate(abox->clk_audif, audif);
	dev_info(abox->dev, "audif clock: %lu Hz (asked %lu): %d\n",
		 clk_get_rate(abox->clk_audif), audif, err);
	return err;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_set_audif_rate, ABOX_LITE_NS);

int abox_lite_register_dma(struct abox_lite *abox, struct abox_lite_dma *dma)
{
	struct abox_lite_dma **tab = dma->capture ? abox->wdma : abox->rdma;
	int err = 0;

	if (dma->id >= ABOX_LITE_NUM_DMA)
		return -EINVAL;
	mutex_lock(&abox->lock);
	if (tab[dma->id])
		err = -EBUSY;
	else
		tab[dma->id] = dma;
	mutex_unlock(&abox->lock);
	return err;
}

void abox_lite_unregister_dma(struct abox_lite *abox, struct abox_lite_dma *dma)
{
	struct abox_lite_dma **tab = dma->capture ? abox->wdma : abox->rdma;

	mutex_lock(&abox->lock);
	if (tab[dma->id] == dma)
		tab[dma->id] = NULL;
	mutex_unlock(&abox->lock);
}

int abox_lite_register_uaif(struct abox_lite *abox, struct abox_lite_uaif *uaif)
{
	int err = 0;

	if (uaif->id >= ABOX_LITE_NUM_UAIF)
		return -EINVAL;
	mutex_lock(&abox->lock);
	if (abox->uaif[uaif->id])
		err = -EBUSY;
	else
		abox->uaif[uaif->id] = uaif;
	mutex_unlock(&abox->lock);
	return err;
}

void abox_lite_unregister_uaif(struct abox_lite *abox, struct abox_lite_uaif *uaif)
{
	mutex_lock(&abox->lock);
	if (abox->uaif[uaif->id] == uaif)
		abox->uaif[uaif->id] = NULL;
	mutex_unlock(&abox->lock);
}

struct abox_lite_dma *abox_lite_get_dma(struct abox_lite *abox, bool capture,
					unsigned int id)
{
	struct abox_lite_dma *dma;

	if (id >= ABOX_LITE_NUM_DMA)
		return NULL;
	mutex_lock(&abox->lock);
	dma = capture ? abox->wdma[id] : abox->rdma[id];
	mutex_unlock(&abox->lock);
	return dma;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_get_dma, ABOX_LITE_NS);

struct abox_lite_uaif *abox_lite_get_uaif(struct abox_lite *abox,
					  unsigned int id)
{
	struct abox_lite_uaif *uaif;

	if (id >= ABOX_LITE_NUM_UAIF)
		return NULL;
	mutex_lock(&abox->lock);
	uaif = abox->uaif[id];
	mutex_unlock(&abox->lock);
	return uaif;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_get_uaif, ABOX_LITE_NS);

/* ---------------------------------------------------------------------- */
/* Fixed routes */

static int abox_lite_check_fmt(const struct abox_lite_fmt *fmt)
{
	if (!fmt || fmt->channels < 1 || fmt->channels > 8)
		return -EINVAL;
	if (fmt->width != 16 && fmt->width != 24 && fmt->width != 32)
		return -EINVAL;
	return 0;
}

int abox_lite_route_playback(struct abox_lite *abox, unsigned int rdma,
			     unsigned int sifs, unsigned int uaif,
			     const struct abox_lite_fmt *fmt)
{
	u32 code;
	int err;

	if (rdma >= ABOX_LITE_NUM_DMA || sifs > 6 || uaif >= ABOX_LITE_NUM_UAIF)
		return -EINVAL;
	err = abox_lite_check_fmt(fmt);
	if (err)
		return err;
	if (!abox->init_done)
		return -EPERM;
	code = abox_lite_format(fmt->width, fmt->channels);

	dev_info(abox->dev, "route RDMA%u -> SPUS -> SIFS%u -> UAIF%u, %u x %u bit, %u Hz, no ASRC\n",
		 rdma, sifs, uaif, fmt->channels, fmt->width, fmt->rate);

	mutex_lock(&abox->lock);

	/*
	 * The RDMA's function chain: output to SIFS k, input from the RDMA,
	 * ASRC and every effect off (abox_cmpnt.c spus_outx_values,
	 * spus_inx_texts; abox.c:3217-3219 abox_cleanup_sifs_cnt_val()).
	 */
	err = abox_lite_update(abox, ABOX_LITE_SPUS_FC_SRC(rdma),
			       ABOX_LITE_SPUS_FC_MASK(rdma),
			       ABOX_LITE_SPUS_FC_OUT(sifs) << ABOX_LITE_SPUS_FC_SHIFT(rdma),
			       "SPUS_CTRL_FC_SRC");
	if (err)
		goto out;

	if (sifs) {
		/* The RDMA feeding mux SIFS k (abox.c:3221-3223) */
		err = abox_lite_update(abox, ABOX_LITE_SPUS_SIFS_OUT_SEL(sifs),
				       ABOX_LITE_SPUS_SIFS_OUT_SEL_MASK(sifs),
				       rdma << ABOX_LITE_SPUS_SIFS_OUT_SEL_SHIFT(sifs),
				       "SPUS_CTRL_SIFS_OUT_SEL");
	} else {
		/*
		 * SIFS0 is the mixer: MIXP and STMIX format (abox_cmpnt.c:
		 * format_put_ipc() for SET_SIFS0_FORMAT; abox.c:3207 writes
		 * 0x00090009 for 16-bit stereo).
		 */
		err = abox_lite_write(abox, ABOX_LITE_SPUS_MIXP_FORMAT,
				      (code << ABOX_LITE_MIXP_FORMAT_SHIFT) |
				      (code << ABOX_LITE_STMIX_FORMAT_SHIFT),
				      "SPUS_CTRL_MIXP_FORMAT");
	}
	if (err)
		goto out;

	/* Output channel count, no channel selection (abox_cmpnt.c: update_ch_num()) */
	err = abox_lite_update(abox, ABOX_LITE_SPUS_SIFS_CH_NUM(sifs),
			       ABOX_LITE_SPUS_SIFS_CH_MASK(sifs),
			       (fmt->channels - 1) << ABOX_LITE_SPUS_SIFS_CH_SHIFT(sifs),
			       "SPUS_CTRL_SIFS_CH_CTRL");
	if (err)
		goto out;

	/*
	 * A SIFS that feeds a UAIF is paced by it: count value 0
	 * (abox_if.c:585-586 -> abox_cmpnt.c: abox_cmpnt_reset_cnt_val()).
	 */
	err = abox_lite_write(abox, ABOX_LITE_SPUS_SIFS_CNT(sifs), 0,
			      "SPUS_CTRL_SIFS_CNT");
	if (err)
		goto out;

	/* UAIF speaker source = SIFS k (abox_cmpnt.c uaif_spkx_texts; abox.c:3225-3227) */
	err = abox_lite_update(abox, ABOX_LITE_ROUTE_UAIF_SPK(uaif),
			       ABOX_LITE_ROUTE_UAIF_SPK_MASK(uaif),
			       (sifs + 1) << ABOX_LITE_ROUTE_UAIF_SPK_SHIFT(uaif),
			       "ROUTE_CTRL UAIF_SPK");
out:
	mutex_unlock(&abox->lock);
	return err;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_route_playback, ABOX_LITE_NS);

void abox_lite_unroute_playback(struct abox_lite *abox, unsigned int rdma,
				unsigned int sifs, unsigned int uaif)
{
	if (rdma >= ABOX_LITE_NUM_DMA || sifs > 6 || uaif >= ABOX_LITE_NUM_UAIF)
		return;
	if (!READ_ONCE(abox->powered))
		return;

	mutex_lock(&abox->lock);
	/* Back to "RESERVED" (stock mixer_paths.xml initial values) */
	abox_lite_update(abox, ABOX_LITE_ROUTE_UAIF_SPK(uaif),
			 ABOX_LITE_ROUTE_UAIF_SPK_MASK(uaif), 0,
			 "ROUTE_CTRL UAIF_SPK");
	abox_lite_update(abox, ABOX_LITE_SPUS_FC_SRC(rdma),
			 ABOX_LITE_SPUS_FC_MASK(rdma), 0, "SPUS_CTRL_FC_SRC");
	mutex_unlock(&abox->lock);
}
EXPORT_SYMBOL_NS_GPL(abox_lite_unroute_playback, ABOX_LITE_NS);

int abox_lite_route_capture(struct abox_lite *abox, unsigned int uaif,
			    unsigned int nsrc, unsigned int wdma,
			    const struct abox_lite_fmt *fmt)
{
	int err;

	/* SIFM n feeds WDMA n (abox_cmpnt.c sifmx_texts "WDMA") */
	if (uaif >= ABOX_LITE_NUM_UAIF || nsrc >= ABOX_LITE_NUM_DMA || wdma != nsrc)
		return -EINVAL;
	err = abox_lite_check_fmt(fmt);
	if (err)
		return err;
	if (!abox->init_done)
		return -EPERM;

	dev_info(abox->dev, "route UAIF%u -> NSRC%u -> SPUM -> SIFM%u -> WDMA%u, %u x %u bit, %u Hz, no ASRC\n",
		 uaif, nsrc, nsrc, wdma, fmt->channels, fmt->width, fmt->rate);

	mutex_lock(&abox->lock);

	/* Direct connection (abox_cmpnt.c nsrc_event(), nsrc_bridge 0) */
	err = abox_lite_update(abox, ABOX_LITE_ROUTE_CTRL_CONNECT,
			       ABOX_LITE_NSRC_CONNECTION(nsrc), 0,
			       "ROUTE_CTRL_CONNECT");
	if (err)
		goto out;

	/* Function chain: output to the WDMA, ASRC and effects off (abox_cmpnt.c sifmx_texts) */
	err = abox_lite_update(abox, ABOX_LITE_SPUM_FC_NSRC(nsrc),
			       ABOX_LITE_SPUM_FC_MASK(nsrc), 0, "SPUM_CTRL_FC_NSRC");
	if (err)
		goto out;

	/* SIFM channel count (abox_cmpnt.c: update_ch_num()) */
	err = abox_lite_update(abox, ABOX_LITE_SPUM_SIFM_CH_NUM(nsrc),
			       ABOX_LITE_SPUM_SIFM_CH_MASK(nsrc),
			       (fmt->channels - 1) << ABOX_LITE_SPUM_SIFM_CH_SHIFT(nsrc),
			       "SPUM_CTRL_SIFM_CH_CTRL");
	if (err)
		goto out;

	/* NSRC source = UAIF u (abox_cmpnt.c nsrcx_values, stock MP:673-690) */
	err = abox_lite_update(abox, ABOX_LITE_ROUTE_NSRC(nsrc),
			       ABOX_LITE_ROUTE_NSRC_MASK(nsrc),
			       ABOX_LITE_ROUTE_NSRC_UAIF(uaif) << ABOX_LITE_ROUTE_NSRC_SHIFT(nsrc),
			       "ROUTE_CTRL NSRC");
out:
	mutex_unlock(&abox->lock);
	return err;
}
EXPORT_SYMBOL_NS_GPL(abox_lite_route_capture, ABOX_LITE_NS);

void abox_lite_unroute_capture(struct abox_lite *abox, unsigned int uaif,
			       unsigned int nsrc, unsigned int wdma)
{
	if (nsrc >= ABOX_LITE_NUM_DMA || !READ_ONCE(abox->powered))
		return;

	mutex_lock(&abox->lock);
	abox_lite_update(abox, ABOX_LITE_ROUTE_NSRC(nsrc),
			 ABOX_LITE_ROUTE_NSRC_MASK(nsrc), 0, "ROUTE_CTRL NSRC");
	mutex_unlock(&abox->lock);
}
EXPORT_SYMBOL_NS_GPL(abox_lite_unroute_capture, ABOX_LITE_NS);

/* ---------------------------------------------------------------------- */
/* Probe: no hardware access */

static int abox_lite_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct abox_lite *abox;
	struct resource *res;
	void __iomem *sfr;
	int err;

	abox = devm_kzalloc(dev, sizeof(*abox), GFP_KERNEL);
	if (!abox)
		return -ENOMEM;
	abox->dev = dev;
	mutex_init(&abox->lock);

	sfr = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(sfr))
		return PTR_ERR(sfr);
	abox->sfr = sfr;
	abox->sfr_phys = res->start;
	abox->sfr_size = resource_size(res);

	/* Mapped, not requested: the A0 test module maps it too */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sysreg");
	if (!res)
		return dev_err_probe(dev, -EINVAL, "no sysreg\n");
	abox->sysreg_phys = res->start;
	abox->sysreg = devm_ioremap(dev, res->start, resource_size(res));
	if (!abox->sysreg)
		return -ENOMEM;

	/* DSP SRAM for the optional firmware hand-off; mapped, not accessed */
	err = abox_lite_fw_probe(abox, pdev);
	if (err)
		return dev_err_probe(dev, err, "sram\n");

	abox->pmu = syscon_regmap_lookup_by_phandle(dev->of_node,
						    "samsung,pmu-syscon");
	if (IS_ERR(abox->pmu))
		return dev_err_probe(dev, PTR_ERR(abox->pmu), "no PMU\n");

	abox->clk_audif = devm_clk_get(dev, "audif");
	if (IS_ERR(abox->clk_audif))
		return dev_err_probe(dev, PTR_ERR(abox->clk_audif), "audif clock\n");
	abox->clk_bus = devm_clk_get(dev, "bus");
	if (IS_ERR(abox->clk_bus))
		return dev_err_probe(dev, PTR_ERR(abox->clk_bus), "bus clock\n");
	abox->clk_cnt = devm_clk_get(dev, "cnt");
	if (IS_ERR(abox->clk_cnt))
		return dev_err_probe(dev, PTR_ERR(abox->clk_cnt), "cnt clock\n");

	abox->regmap = devm_regmap_init_mmio(dev, sfr, &abox_lite_regmap_config);
	if (IS_ERR(abox->regmap))
		return dev_err_probe(dev, PTR_ERR(abox->regmap), "regmap\n");
	regcache_cache_only(abox->regmap, true);

	/*
	 * BUF_STR and friends hold 32-bit addresses (bits 31:4); the node's
	 * DMA window is the 32-bit one of soc@0 (SPEC S9, phase 1).
	 */
	err = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (err)
		return dev_err_probe(dev, err, "32-bit DMA\n");

	platform_set_drvdata(pdev, abox);

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	err = devm_pm_runtime_enable(dev);
	if (err)
		return err;

	mutex_lock(&abox_lite_instance_lock);
	if (!abox_lite_instance)
		abox_lite_instance = abox;
	mutex_unlock(&abox_lite_instance_lock);

	err = of_platform_populate(dev->of_node, NULL, NULL, dev);
	if (err) {
		dev_err(dev, "children: %d\n", err);
		goto err_instance;
	}

	dev_info(dev, "ABOX lite at %pa: no hardware access until first use\n",
		 &abox->sfr_phys);
	return 0;

err_instance:
	mutex_lock(&abox_lite_instance_lock);
	if (abox_lite_instance == abox)
		abox_lite_instance = NULL;
	mutex_unlock(&abox_lite_instance_lock);
	return err;
}

static void abox_lite_remove(struct platform_device *pdev)
{
	struct abox_lite *abox = platform_get_drvdata(pdev);

	of_platform_depopulate(&pdev->dev);
	mutex_lock(&abox_lite_instance_lock);
	if (abox_lite_instance == abox)
		abox_lite_instance = NULL;
	mutex_unlock(&abox_lite_instance_lock);
	pm_runtime_dont_use_autosuspend(&pdev->dev);
}

static const struct of_device_id abox_lite_of_match[] = {
	{ .compatible = "samsung,exynos2200-abox" },
	{ }
};
MODULE_DEVICE_TABLE(of, abox_lite_of_match);

static struct platform_driver abox_lite_core_driver = {
	.probe = abox_lite_probe,
	.remove = abox_lite_remove,
	.driver = {
		.name = "exynos2200-abox-lite",
		.of_match_table = abox_lite_of_match,
		.pm = pm_ptr(&abox_lite_pm_ops),
		.suppress_bind_attrs = true,
	},
};

static struct platform_driver * const abox_lite_drivers[] = {
	&abox_lite_core_driver,
	&abox_lite_dma_driver,
	&abox_lite_uaif_driver,
};

static int __init abox_lite_init(void)
{
	return platform_register_drivers(abox_lite_drivers,
					 ARRAY_SIZE(abox_lite_drivers));
}
module_init(abox_lite_init);

static void __exit abox_lite_exit(void)
{
	platform_unregister_drivers(abox_lite_drivers,
				    ARRAY_SIZE(abox_lite_drivers));
}
module_exit(abox_lite_exit);

MODULE_DESCRIPTION("Exynos2200 ABOX driven by the AP without the DSP firmware");
MODULE_LICENSE("GPL");
