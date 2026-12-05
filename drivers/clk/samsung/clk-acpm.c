// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos ACPM protocol based clock driver.
 *
 * Copyright 2025 Linaro Ltd.
 */

#include <linux/array_size.h>
#include <linux/clk-provider.h>
#include <linux/container_of.h>
#include <linux/device/devres.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/sort.h>
#include <linux/types.h>
#include <linux/units.h>

struct acpm_clk_variant;

struct acpm_clk {
	u32 id;
	struct clk_hw hw;
	unsigned int mbox_chan_id;
	struct acpm_handle *handle;
	const struct acpm_clk_variant *variant;
	struct device *dev;
	u32 cur_khz;
	/* The rates that may be requested: the variant's, or the firmware's */
	const u32 *rates;
	unsigned int nr_rates;
	/* For a domain with a floor: the levels of the firmware's table */
	u32 *fw_levels;
	unsigned int nr_fw_levels;
};

/**
 * struct acpm_clk_variant - one DVFS domain.
 * @name:	clock name.
 * @rates:	optional table of the only rates that may be requested, in
 *		kHz and in ascending order.
 * @nr_rates:	number of entries in @rates.
 * @max_khz:	with @rates, cap on the rate, in kHz. If it points to 0, the
 *		clock is read-only.
 * @read_only:	the rate can be read but never requested.
 * @absent:	a DVFS domain that is not registered: its clock index is left
 *		empty, so that the indices stay those of the firmware.
 * @fvmap_rates: instead of @rates, the levels of the firmware's own DVFS table
 *		for the domain (in the ACPM SRAM) between @floor_khz and
 *		@ceil_khz. Without that table the clock is read-only.
 * @floor_khz:	with @fvmap_rates, lowest level used, in kHz.
 * @ceil_khz:	with @fvmap_rates, highest level used, in kHz.
 * @no_freq_get: never ask the firmware for the rate (FREQ_GET).
 * @floor:	index into acpm_clk_floors[] of a read-only domain that may be
 *		given one fixed rate request (a floor), plus one; 0 for none.
 */
struct acpm_clk_variant {
	const char *name;
	const u32 *rates;
	unsigned int nr_rates;
	const unsigned int *max_khz;
	bool read_only;
	bool absent;
	bool fvmap_rates;
	u32 floor_khz;
	u32 ceil_khz;
	bool no_freq_get;
	unsigned int floor;
};

/**
 * struct acpm_clk_pair - one operating point of a two-domain clock.
 * @rate:	rate of the clock (the primary domain), in kHz.
 * @rate2:	rate of the secondary domain at that point, in kHz.
 */
struct acpm_clk_pair {
	u32 rate;
	u32 rate2;
};

/**
 * struct acpm_clk_paired - a clock that moves two DVFS domains together.
 * @name:	clock name.
 * @id:		DVFS domain whose rate is the clock's rate.
 * @id2:	DVFS domain set to the paired rate. Its rate is never below
 *		the primary domain's: it is raised first and lowered last.
 * @pairs:	operating points, in ascending order of @rate.
 * @nr_pairs:	number of operating points.
 * @max_khz:	optional cap on the rate, in kHz. If it points to 0, the
 *		clock is read-only.
 */
struct acpm_clk_paired {
	const char *name;
	u32 id;
	u32 id2;
	const struct acpm_clk_pair *pairs;
	unsigned int nr_pairs;
	const unsigned int *max_khz;
};

struct acpm_clk_driver_data {
	const struct acpm_clk_variant *clks;
	unsigned int nr_clks;
	const struct acpm_clk_paired *paired;
	unsigned int nr_paired;
	unsigned long flags;
	unsigned int mbox_chan_id;
};

struct acpm_clk_paired_hw {
	struct clk_hw hw;
	const struct acpm_clk_paired *data;
	unsigned int mbox_chan_id;
	struct acpm_handle *handle;
	struct device *dev;
};

#define to_acpm_clk_paired(clk) container_of(clk, struct acpm_clk_paired_hw, hw)

#define to_acpm_clk(clk) container_of(clk, struct acpm_clk, hw)

#define ACPM_CLK(cname)					\
	{						\
		.name		= cname,		\
	}

static const struct acpm_clk_variant gs101_acpm_clks[] = {
	ACPM_CLK("mif"),
	ACPM_CLK("int"),
	ACPM_CLK("cpucl0"),
	ACPM_CLK("cpucl1"),
	ACPM_CLK("cpucl2"),
	ACPM_CLK("g3d"),
	ACPM_CLK("g3dl2"),
	ACPM_CLK("tpu"),
	ACPM_CLK("intcam"),
	ACPM_CLK("tnr"),
	ACPM_CLK("cam"),
	ACPM_CLK("mfc"),
	ACPM_CLK("disp"),
	ACPM_CLK("bo"),
};

/*
 * gs101 GPU operating points: shader (G3D) rate and the top/L2 (G3DL2) rate
 * paired with it, in kHz, from Google's gs101 GPU DVFS table
 * (gpu_dvfs_table_v2 in gs101-gpu.dtsi, the levels up to its
 * gpu_dvfs_max_freq of 800 MHz). Stock's gpu_dvfs_min_freq of 250 MHz
 * leaves out the 151 and 202 MHz rows; they are kept, as gs201's are.
 */
static const struct acpm_clk_pair gs101_gpu_pairs[] = {
	{ 151000, 302000 },
	{ 202000, 302000 },
	{ 251000, 434000 },
	{ 302000, 434000 },
	{ 351000, 603000 },
	{ 400000, 603000 },
	{ 471000, 603000 },
	{ 510000, 750000 },
	{ 572000, 750000 },
	{ 701000, 885000 },
	{ 762000, 996000 },
};

static const struct acpm_clk_paired gs101_acpm_paired[] = {
	{
		.name = "gpu",
		.id = 5,	/* G3D: shader cores */
		.id2 = 6,	/* G3DL2: top level and L2 */
		.pairs = gs101_gpu_pairs,
		.nr_pairs = ARRAY_SIZE(gs101_gpu_pairs),
	},
};

static const struct acpm_clk_driver_data acpm_clk_gs101 = {
	.clks = gs101_acpm_clks,
	.nr_clks = ARRAY_SIZE(gs101_acpm_clks),
	.paired = gs101_acpm_paired,
	.nr_paired = ARRAY_SIZE(gs101_acpm_paired),
	.mbox_chan_id = 0,
};

/*
 * gs201 GPU operating points: shader (G3D) rate and the top/L2 (G3DL2) rate
 * paired with it, in kHz. 202-848 MHz are Google's gs201 GPU DVFS table
 * (gpu_dvfs_table_v1 in gs201-gpu.dtsi; its v2 table needs 633 and 434 MHz
 * levels that the Pixel 7 ECT does not have). 151 MHz is the boot and resume
 * level of both domains in the ECT (MINMAX_G3D, MINMAX_G3DL2).
 */
static const struct acpm_clk_pair gs201_gpu_pairs[] = {
	{ 151000, 151000 },
	{ 202000, 302000 },
	{ 251000, 302000 },
	{ 302000, 470000 },
	{ 351000, 470000 },
	{ 400000, 603000 },
	{ 471000, 603000 },
	{ 510000, 750000 },
	{ 572000, 750000 },
	{ 701000, 885000 },
	{ 762000, 996000 },
	{ 848000, 996000 },
};

/*
 * Staged bring-up: the GPU clock never goes above this rate. 0 (the default)
 * makes the clock read-only: every request rounds to the lowest point and
 * none reaches the firmware. Set it at runtime through
 * /sys/module/clk_acpm/parameters/gs201_gpu_max_khz.
 */
static unsigned int gs201_gpu_max_khz;
module_param(gs201_gpu_max_khz, uint, 0644);
MODULE_PARM_DESC(gs201_gpu_max_khz,
		 "gs201: highest GPU shader rate in kHz, 0 = read-only (default)");

static const struct acpm_clk_paired gs201_acpm_paired[] = {
	{
		.name = "gpu",
		.id = 5,	/* G3D: shader cores */
		.id2 = 6,	/* G3DL2: top level and L2 */
		.pairs = gs201_gpu_pairs,
		.nr_pairs = ARRAY_SIZE(gs201_gpu_pairs),
		.max_khz = &gs201_gpu_max_khz,
	},
};

/* The DVFS domains are the same as gs101's, in the same order. */
static const struct acpm_clk_driver_data acpm_clk_gs201 = {
	.clks = gs101_acpm_clks,
	.nr_clks = ARRAY_SIZE(gs101_acpm_clks),
	.paired = gs201_acpm_paired,
	.nr_paired = ARRAY_SIZE(gs201_acpm_paired),
	/* Show the firmware's rate, not the last one asked for. */
	.flags = CLK_GET_RATE_NOCACHE,
	.mbox_chan_id = 0,
};

/*
 * Tensor G4 (zumapro) DVFS domains, in the ACPM firmware's order: there are
 * 17, with DSU, BCI, AOC and BW among them, so the indices differ from gs101.
 */
static const struct acpm_clk_variant zumapro_acpm_clks[] = {
	ACPM_CLK("mif"),
	ACPM_CLK("int"),
	ACPM_CLK("cpucl0"),
	ACPM_CLK("cpucl1"),
	ACPM_CLK("cpucl2"),
	ACPM_CLK("dsu"),
	ACPM_CLK("bci"),
	ACPM_CLK("g3d"),
	ACPM_CLK("g3dl2"),
	ACPM_CLK("tpu"),
	ACPM_CLK("intcam"),
	ACPM_CLK("tnr"),
	ACPM_CLK("cam"),
	ACPM_CLK("mfc"),
	ACPM_CLK("disp"),
	ACPM_CLK("aoc"),
	ACPM_CLK("bw"),
};

/*
 * zumapro GPU operating points: shader (G3D) rate and the top/L2 (G3DL2)
 * rate paired with it, in kHz, from the Pixel 9a's GPU DVFS table (its
 * gpu_dvfs_table_v2). 940 MHz is the top level (gpu_dvfs_max_freq in
 * Google's zumapro-gpu.dtsi).
 */
static const struct acpm_clk_pair zumapro_gpu_pairs[] = {
	{ 150000, 160000 },
	{ 302000, 386000 },
	{ 337000, 430000 },
	{ 376000, 531000 },
	{ 419000, 531000 },
	{ 467000, 659000 },
	{ 521000, 659000 },
	{ 580000, 749000 },
	{ 649000, 749000 },
	{ 723000, 900000 },
	{ 807000, 900000 },
	{ 850000, 900000 },
	{ 890000, 900000 },
	/* zuma's table stops above 890 MHz: keep this level last. */
	{ 940000, 950000 },
};

/* As gs201_gpu_max_khz: 0 (the default) leaves the GPU clock read-only. */
static unsigned int zumapro_gpu_max_khz;
module_param(zumapro_gpu_max_khz, uint, 0644);
MODULE_PARM_DESC(zumapro_gpu_max_khz,
		 "zumapro: highest GPU shader rate in kHz, 0 = read-only (default)");

static const struct acpm_clk_paired zumapro_acpm_paired[] = {
	{
		.name = "gpu",
		.id = 7,	/* G3D: shader cores */
		.id2 = 8,	/* G3DL2: top level and L2 */
		.pairs = zumapro_gpu_pairs,
		.nr_pairs = ARRAY_SIZE(zumapro_gpu_pairs),
		.max_khz = &zumapro_gpu_max_khz,
	},
};

static const struct acpm_clk_driver_data acpm_clk_zumapro = {
	.clks = zumapro_acpm_clks,
	.nr_clks = ARRAY_SIZE(zumapro_acpm_clks),
	.paired = zumapro_acpm_paired,
	.nr_paired = ARRAY_SIZE(zumapro_acpm_paired),
	/* Show the firmware's rate, not the last one asked for. */
	.flags = CLK_GET_RATE_NOCACHE,
	.mbox_chan_id = 0,
};

/*
 * Tensor G3 (zuma): the same 17 DVFS domains as zumapro (Google's
 * enum acpm_dvfs_id is zuma's), and the Pixel 8 Pro's GPU DVFS table (its
 * stock gpu_dvfs_table_v2) is the 9a's, pair for pair. Stock stops at
 * 890 MHz (gpu_dvfs_max_freq in Google's zuma-gpu.dtsi), so the 940 MHz
 * level is left out.
 */
static unsigned int zuma_gpu_max_khz;
module_param(zuma_gpu_max_khz, uint, 0644);
MODULE_PARM_DESC(zuma_gpu_max_khz,
		 "zuma: highest GPU shader rate in kHz, 0 = read-only (default)");

static const struct acpm_clk_paired zuma_acpm_paired[] = {
	{
		.name = "gpu",
		.id = 7,	/* G3D: shader cores */
		.id2 = 8,	/* G3DL2: top level and L2 */
		.pairs = zumapro_gpu_pairs,
		.nr_pairs = ARRAY_SIZE(zumapro_gpu_pairs) - 1, /* not 940 MHz */
		.max_khz = &zuma_gpu_max_khz,
	},
};

static const struct acpm_clk_driver_data acpm_clk_zuma = {
	.clks = zumapro_acpm_clks,
	.nr_clks = ARRAY_SIZE(zumapro_acpm_clks),
	.paired = zuma_acpm_paired,
	.nr_paired = ARRAY_SIZE(zuma_acpm_paired),
	/* Show the firmware's rate, not the last one asked for. */
	.flags = CLK_GET_RATE_NOCACHE,
	.mbox_chan_id = 0,
};

/*
 * Exynos 2200 (s5e9925). The DVFS domains are the vendor kernel's
 * enum acpm_dvfs_id (drivers/soc/samsung/cal-if/s5e9925/acpm_dvfs_s5e9925.h):
 * MIF, INT, CPUCL0, CPUCL1, CPUCL2 and 24 more, and the request is the one
 * above (exynos_acpm_set_rate() in cal-if/acpm_dvfs.c: the domain index, the
 * rate in kHz, FREQ_REQ) on channel 0 (stock Galaxy S22 device tree, cal_if
 * node: acpm-ipc-channel = <0x00>). The first five domains and G3D (13) are
 * registered, each at its domain index; the indices between are left empty.
 * MIF and INT can only be read.
 *
 * The vendor kernel never asks the firmware for a rate: nothing calls its
 * exynos_acpm_get_rate(). It reads a domain's rate back from the clock
 * controller (vclk_recalc_rate() in cal-if/vclk.c) and takes the boot rate
 * from its tables, and this phone's firmware answers FREQ_GET with zero. So
 * the rate of these clocks is the last one requested, and before the first
 * request the rate the firmware's own table starts the domain at (init_rate
 * of struct fvmap_header, include/soc/samsung/fvmap.h).
 *
 * The firmware chooses the voltage for a rate, so the only rates this driver
 * will ever request for a CPU cluster are those of the stock Galaxy S22
 * device tree (exynos-acme, freq-table of domain@0, domain@1 and domain@2),
 * whatever a consumer asks for.
 */
static const u32 exynos2200_cpucl0_rates[] = {
	 400000,  576000,  672000,  768000,  864000,  960000, 1056000,
	1152000, 1248000, 1344000, 1440000, 1536000, 1632000, 1728000,
	1824000,
};

static const u32 exynos2200_cpucl1_rates[] = {
	 576000,  672000,  768000,  864000,  960000, 1056000, 1152000,
	1248000, 1344000, 1440000, 1536000, 1632000, 1728000, 1824000,
	1920000, 2016000, 2112000, 2208000, 2304000, 2400000, 2515000,
};

static const u32 exynos2200_cpucl2_rates[] = {
	 576000,  672000,  768000,  864000,  960000, 1056000, 1152000,
	1248000, 1344000, 1440000, 1536000, 1632000, 1728000, 1824000,
	1920000, 2016000, 2112000, 2208000, 2304000, 2400000, 2515000,
	2611000, 2707000, 2803000,
};

/*
 * Staged bring-up: no CPU cluster is ever asked for more than this rate. 0
 * (the default) makes the CPU clocks read-only: a request rounds to the
 * rate the clock already has and none reaches the firmware. Set it when
 * loading the module or at runtime through
 * /sys/module/clk_acpm/parameters/exynos2200_cpu_max_khz; 2803000 is the
 * whole stock range.
 */
static unsigned int exynos2200_cpu_max_khz;
module_param(exynos2200_cpu_max_khz, uint, 0644);
MODULE_PARM_DESC(exynos2200_cpu_max_khz,
		 "exynos2200: highest CPU cluster rate in kHz, 0 = read-only (default)");

#define EXYNOS2200_ACPM_CPU_CLK(cname, table)		\
	{						\
		.name		= cname,		\
		.rates		= table,		\
		.nr_rates	= ARRAY_SIZE(table),	\
		.max_khz	= &exynos2200_cpu_max_khz, \
	}

/*
 * The GPU (G3D, DVFS domain 13; the stock sgpu node's g3d_cmu_cal_id =
 * <0xb04000d> is the same domain as a cal-if id). The vendor kernel's GPU
 * driver takes its levels from the firmware's own table
 * (cal_dfs_get_rate_asv_table() in sgpu_devfreq_data_init(),
 * drivers/gpu/drm/samsung/sgpu/sgpu_governor.c) and keeps those between the
 * stock sgpu node's min_freq = <0x49f98> (302 MHz) and max_freq =
 * <0x13ed90> (1306 MHz); so does this driver. It requests a rate as for the
 * CPUs (__cal_dfs_set_rate() in cal-if/cal-if.c: exynos_acpm_set_rate() with
 * the domain index and the rate in kHz) and never sends FREQ_GET, which the
 * vendor kernel never sends.
 *
 * Staged bring-up, as for the CPUs: no GPU rate above this cap is ever
 * requested, and 0 (the default) makes the GPU clock read-only. Set it
 * through /sys/module/clk_acpm/parameters/exynos2200_gpu_max_khz.
 */
static unsigned int exynos2200_gpu_max_khz;
module_param(exynos2200_gpu_max_khz, uint, 0644);
MODULE_PARM_DESC(exynos2200_gpu_max_khz,
		 "exynos2200: highest GPU (G3D) rate in kHz, 0 = read-only (default)");

/*
 * Exynos 2200 MIF and INT floors. The vendor kernel holds the bus domains up
 * while storage is busy: the UFS driver asks PM_QOS_DEVICE_THROUGHPUT (INT)
 * for freq-int of its "ufs-pm-qos" node (stock Galaxy S22 device tree:
 * 0x510e0 = 332000 kHz) whenever its clocks are on (exynos_ufs_setup_clocks()
 * in drivers/scsi/ufs/ufs-exynos.c), and its perf module asks
 * PM_QOS_BUS_THROUGHPUT (MIF) for perf-mif (0x3066a0 = 3172000 kHz) under
 * load (ufs-exynos-perf.c). Those requests end in exynos_devfreq_set_freq()
 * -> cal_dfs_set_rate() -> exynos_acpm_set_rate(): the same FREQ_REQ as
 * above, for DVFS domain 0 (MIF) or 1 (INT).
 *
 * This kernel has no bus DVFS, so nothing requests either domain, and the
 * firmware answers FREQ_GET with zero: the rate is unknown. A nonzero floor
 * sends one request for the lowest level of the firmware's table at or above
 * it, at probe and whenever the parameter is written. 0 (default) sends
 * nothing. The firmware picks the voltage. Writing a lower value requests
 * that level instead: it is a fixed request, not a minimum among others.
 */
static unsigned int acpm_clk_floor_khz[2];
static struct acpm_clk *acpm_clk_floor_clk[2];
static DEFINE_MUTEX(acpm_clk_floor_lock);

static int acpm_clk_floor_apply(struct acpm_clk *clk, unsigned int want)
{
	u32 pick = 0, top = 0;
	unsigned int i;
	int ret;

	if (!want || !clk->nr_fw_levels)
		return 0;

	for (i = 0; i < clk->nr_fw_levels; i++) {
		u32 khz = clk->fw_levels[i];

		top = max(top, khz);
		if (khz >= want && (!pick || khz < pick))
			pick = khz;
	}
	if (!pick)
		pick = top;

	ret = clk->handle->ops->dvfs.set_rate(clk->handle, clk->mbox_chan_id,
					      clk->id, (unsigned long)pick * HZ_PER_KHZ);
	dev_info(clk->dev, "%s (domain %u): floor %u kHz: requested level %u kHz: %d\n",
		 clk->variant->name, clk->id, want, pick, ret);
	if (!ret)
		WRITE_ONCE(clk->cur_khz, pick);
	return ret;
}

/* The device is going: forget its clock */
static void acpm_clk_floor_forget(void *data)
{
	unsigned long idx = (unsigned long)data;

	mutex_lock(&acpm_clk_floor_lock);
	acpm_clk_floor_clk[idx] = NULL;
	mutex_unlock(&acpm_clk_floor_lock);
}

static int acpm_clk_floor_set(const char *val, const struct kernel_param *kp)
{
	unsigned int *p = kp->arg;
	unsigned int idx = p - acpm_clk_floor_khz;
	unsigned int khz;
	int ret;

	ret = kstrtouint(val, 0, &khz);
	if (ret)
		return ret;

	mutex_lock(&acpm_clk_floor_lock);
	*p = khz;
	if (idx < ARRAY_SIZE(acpm_clk_floor_clk) && acpm_clk_floor_clk[idx])
		ret = acpm_clk_floor_apply(acpm_clk_floor_clk[idx], khz);
	mutex_unlock(&acpm_clk_floor_lock);

	return ret;
}

static const struct kernel_param_ops acpm_clk_floor_ops = {
	.set = acpm_clk_floor_set,
	.get = param_get_uint,
};

module_param_cb(exynos2200_mif_floor_khz, &acpm_clk_floor_ops,
		&acpm_clk_floor_khz[0], 0644);
MODULE_PARM_DESC(exynos2200_mif_floor_khz,
		 "exynos2200: request this MIF (DVFS domain 0) level, kHz (stock UFS busy: 3172000); 0 = never request (default)");
module_param_cb(exynos2200_int_floor_khz, &acpm_clk_floor_ops,
		&acpm_clk_floor_khz[1], 0644);
MODULE_PARM_DESC(exynos2200_int_floor_khz,
		 "exynos2200: request the INT (DVFS domain 1) level at or above this, kHz (stock UFS busy: 332000); 0 = never request (default)");

/* Domains between the CPUs and the GPU that are not registered */
#define EXYNOS2200_ACPM_ABSENT(cname)			\
	{						\
		.name		= cname,		\
		.absent		= true,			\
	}

static const struct acpm_clk_variant exynos2200_acpm_clks[] = {
	{ .name = "mif", .read_only = true, .floor = 1 },
	{ .name = "int", .read_only = true, .floor = 2 },
	EXYNOS2200_ACPM_CPU_CLK("cpucl0", exynos2200_cpucl0_rates),
	EXYNOS2200_ACPM_CPU_CLK("cpucl1", exynos2200_cpucl1_rates),
	EXYNOS2200_ACPM_CPU_CLK("cpucl2", exynos2200_cpucl2_rates),
	EXYNOS2200_ACPM_ABSENT("npu"),
	EXYNOS2200_ACPM_ABSENT("dsu"),
	EXYNOS2200_ACPM_ABSENT("disp"),
	EXYNOS2200_ACPM_ABSENT("aud"),
	EXYNOS2200_ACPM_ABSENT("cp_cpu"),
	EXYNOS2200_ACPM_ABSENT("cp"),
	EXYNOS2200_ACPM_ABSENT("cp_em"),
	EXYNOS2200_ACPM_ABSENT("cp_mcw"),
	{
		.name		= "g3d",
		.fvmap_rates	= true,
		.floor_khz	= 302000,
		.ceil_khz	= 1306000,
		.max_khz	= &exynos2200_gpu_max_khz,
		.no_freq_get	= true,
	},
};

static const struct acpm_clk_driver_data acpm_clk_exynos2200 = {
	.clks = exynos2200_acpm_clks,
	.nr_clks = ARRAY_SIZE(exynos2200_acpm_clks),
	.flags = CLK_GET_RATE_NOCACHE,
	.mbox_chan_id = 0,
};

static unsigned long acpm_clk_recalc_rate(struct clk_hw *hw,
					  unsigned long parent_rate)
{
	struct acpm_clk *clk = to_acpm_clk(hw);

	return clk->handle->ops->dvfs.get_rate(clk->handle, clk->mbox_chan_id,
					       clk->id);
}

static int acpm_clk_set_rate(struct clk_hw *hw, unsigned long rate,
			     unsigned long parent_rate)
{
	struct acpm_clk *clk = to_acpm_clk(hw);

	return clk->handle->ops->dvfs.set_rate(clk->handle, clk->mbox_chan_id,
					       clk->id, rate);
}

static const struct clk_ops acpm_clk_ops = {
	.recalc_rate = acpm_clk_recalc_rate,
	.determine_rate = clk_determine_rate_noop,
	.set_rate = acpm_clk_set_rate,
};

/* The last rate requested, or the one found when the clock was registered. */
static unsigned long acpm_clk_tracked_recalc_rate(struct clk_hw *hw,
						  unsigned long parent_rate)
{
	struct acpm_clk *clk = to_acpm_clk(hw);

	return (unsigned long)READ_ONCE(clk->cur_khz) * HZ_PER_KHZ;
}

/* A domain whose rate is only ever read. */
static const struct clk_ops acpm_clk_ro_ops = {
	.recalc_rate = acpm_clk_tracked_recalc_rate,
};

/*
 * The highest rate of the table at or below @rate and the cap, else the
 * lowest, in kHz.
 */
static u32 acpm_clk_table_find(const struct acpm_clk *clk, unsigned long rate)
{
	unsigned long khz = rate / HZ_PER_KHZ;
	u32 found = clk->rates[0];
	unsigned int i;

	khz = min_t(unsigned long, khz, READ_ONCE(*clk->variant->max_khz));

	for (i = 1; i < clk->nr_rates; i++)
		if (clk->rates[i] <= khz)
			found = clk->rates[i];

	return found;
}

static int acpm_clk_table_determine_rate(struct clk_hw *hw,
					 struct clk_rate_request *req)
{
	struct acpm_clk *clk = to_acpm_clk(hw);

	/* Read-only: the rate stays what it is. */
	if (!READ_ONCE(*clk->variant->max_khz)) {
		req->rate = acpm_clk_tracked_recalc_rate(hw, 0);
		return 0;
	}

	req->rate = (unsigned long)acpm_clk_table_find(clk, req->rate) *
		    HZ_PER_KHZ;

	return 0;
}

static int acpm_clk_table_set_rate(struct clk_hw *hw, unsigned long rate,
				   unsigned long parent_rate)
{
	struct acpm_clk *clk = to_acpm_clk(hw);
	int ret;

	/* Read-only: leave the firmware's state alone. */
	if (!READ_ONCE(*clk->variant->max_khz)) {
		dev_dbg(clk->dev, "%s: read-only, %lu kHz not sent\n",
			clk->variant->name, rate / HZ_PER_KHZ);
		return 0;
	}

	/* Nothing but a rate of the table, at or below the cap, is sent. */
	if ((unsigned long)acpm_clk_table_find(clk, rate) *
	    HZ_PER_KHZ != rate)
		return -EINVAL;

	ret = clk->handle->ops->dvfs.set_rate(clk->handle, clk->mbox_chan_id,
					      clk->id, rate);
	if (ret) {
		dev_err(clk->dev, "%s: setting %lu kHz failed: %d\n",
			clk->variant->name, rate / HZ_PER_KHZ, ret);
		return ret;
	}

	WRITE_ONCE(clk->cur_khz, rate / HZ_PER_KHZ);

	return 0;
}

static bool acpm_clk_table_has(const struct acpm_clk *clk, u32 khz)
{
	unsigned int i;

	for (i = 0; i < clk->nr_rates; i++)
		if (clk->rates[i] == khz)
			return true;

	return false;
}

static int acpm_clk_cmp_u32(const void *a, const void *b)
{
	u32 x = *(const u32 *)a, y = *(const u32 *)b;

	return x < y ? -1 : x > y;
}

/*
 * The rates of a domain that takes its levels from the firmware's table:
 * those between the variant's floor and ceiling, in ascending order and
 * each once. Only reads the table that was copied from the SRAM.
 */
static void acpm_clk_fvmap_table(struct acpm_clk *clk,
				 const struct acpm_dvfs_domain_info *info)
{
	const struct acpm_clk_variant *variant = clk->variant;
	unsigned int i, n = 0;
	u32 *rates;

	rates = devm_kcalloc(clk->dev, max_t(u32, info->nr_levels, 1),
			     sizeof(*rates), GFP_KERNEL);
	if (!rates)
		return;

	for (i = 0; i < info->nr_levels; i++) {
		u32 khz = info->levels_khz[i];

		dev_info(clk->dev, "%s: level %u: %u kHz%s\n", variant->name,
			 i, khz,
			 khz < variant->floor_khz || khz > variant->ceil_khz ?
			 " (not used)" : "");
		if (khz && khz >= variant->floor_khz && khz <= variant->ceil_khz)
			rates[n++] = khz;
	}

	sort(rates, n, sizeof(*rates), acpm_clk_cmp_u32, NULL);
	for (i = 1; i < n; ) {
		if (rates[i] == rates[i - 1]) {
			memmove(&rates[i], &rates[i + 1],
				(n - i - 1) * sizeof(*rates));
			n--;
		} else {
			i++;
		}
	}

	if (!n) {
		dev_warn(clk->dev, "%s: no level in the firmware's table, read-only\n",
			 variant->name);
		return;
	}

	clk->rates = rates;
	clk->nr_rates = n;
	dev_info(clk->dev, "%s: %u levels %u..%u kHz may be requested, below the cap\n",
		 variant->name, n, rates[0], rates[n - 1]);
}

/*
 * Find the rate a tracked clock starts with, and say once what the firmware
 * answers and what its table holds. Only reads: one FREQ_GET and the table
 * in the SRAM.
 */
static void acpm_clk_tracked_init(struct acpm_clk *clk)
{
	const struct acpm_clk_variant *variant = clk->variant;
	struct acpm_dvfs_domain_info info = {};
	const struct acpm_dvfs_ops *ops = &clk->handle->ops->dvfs;
	u32 reply[4] = {};
	int ret, info_ret;
	u32 khz = 0;

	if (variant->no_freq_get)
		ret = -EOPNOTSUPP;
	else
		ret = ops->get_rate_raw(clk->handle, clk->mbox_chan_id,
					clk->id, reply);
	info_ret = ops->get_domain_info(clk->handle, clk->id, &info);

	dev_info(clk->dev,
		 "%s (domain %u): FREQ_GET ret %d, reply %#x %#x %#x %#x\n",
		 variant->name, clk->id, ret, reply[0], reply[1], reply[2],
		 reply[3]);
	dev_info(clk->dev,
		 "%s: table ret %d, id %#x, %u levels %u..%u kHz, init %u, min %u, max %u kHz\n",
		 variant->name, info_ret, info.domain_id, info.num_lv,
		 info.first_khz, info.last_khz, info.init_khz, info.min_khz,
		 info.max_khz);

	if (variant->fvmap_rates && !info_ret)
		acpm_clk_fvmap_table(clk, &info);

	if (variant->floor && !info_ret && info.nr_levels) {
		unsigned int i;

		clk->fw_levels = devm_kmemdup(clk->dev, info.levels_khz,
					      info.nr_levels * sizeof(u32),
					      GFP_KERNEL);
		if (clk->fw_levels)
			clk->nr_fw_levels = info.nr_levels;
		for (i = 0; i < info.nr_levels; i++)
			dev_info(clk->dev, "%s: level %u: %u kHz\n",
				 variant->name, i, info.levels_khz[i]);
	}

	if (!ret && reply[1] &&
	    (!clk->rates || acpm_clk_table_has(clk, reply[1])))
		khz = reply[1];
	else if (!info_ret && info.init_khz &&
		 (!clk->rates || acpm_clk_table_has(clk, info.init_khz)))
		khz = info.init_khz;

	if (!khz && clk->rates) {
		khz = clk->rates[0];
		dev_warn(clk->dev,
			 "%s: current rate unknown, reported as %u kHz\n",
			 variant->name, khz);
	}

	clk->cur_khz = khz;

	if (variant->floor && variant->floor <= ARRAY_SIZE(acpm_clk_floor_clk)) {
		mutex_lock(&acpm_clk_floor_lock);
		acpm_clk_floor_clk[variant->floor - 1] = clk;
		acpm_clk_floor_apply(clk, acpm_clk_floor_khz[variant->floor - 1]);
		mutex_unlock(&acpm_clk_floor_lock);
		devm_add_action(clk->dev, acpm_clk_floor_forget,
				(void *)(unsigned long)(variant->floor - 1));
	}
}

static const struct clk_ops acpm_clk_table_ops = {
	.recalc_rate = acpm_clk_tracked_recalc_rate,
	.determine_rate = acpm_clk_table_determine_rate,
	.set_rate = acpm_clk_table_set_rate,
};

static int acpm_clk_register(struct device *dev, struct acpm_clk *aclk,
			     const char *name, unsigned long flags)
{
	struct clk_init_data init = {};

	init.name = name;
	aclk->rates = aclk->variant->rates;
	aclk->nr_rates = aclk->variant->nr_rates;
	if (aclk->variant->read_only || aclk->variant->rates ||
	    aclk->variant->fvmap_rates)
		acpm_clk_tracked_init(aclk);

	/* A firmware table that could not be read leaves it read-only. */
	if (aclk->variant->read_only ||
	    (aclk->variant->fvmap_rates && !aclk->rates))
		init.ops = &acpm_clk_ro_ops;
	else if (aclk->rates)
		init.ops = &acpm_clk_table_ops;
	else
		init.ops = &acpm_clk_ops;
	init.flags = flags;
	aclk->hw.init = &init;

	return devm_clk_hw_register(dev, &aclk->hw);
}

static unsigned long acpm_clk_paired_recalc_rate(struct clk_hw *hw,
						 unsigned long parent_rate)
{
	struct acpm_clk_paired_hw *clk = to_acpm_clk_paired(hw);

	return clk->handle->ops->dvfs.get_rate(clk->handle, clk->mbox_chan_id,
					       clk->data->id);
}

/* The highest operating point at or below @rate and the cap, else the lowest. */
static const struct acpm_clk_pair *
acpm_clk_paired_find(const struct acpm_clk_paired *data, unsigned long rate)
{
	const struct acpm_clk_pair *pair = &data->pairs[0];
	unsigned long khz = rate / HZ_PER_KHZ;
	unsigned int i;

	if (data->max_khz)
		khz = min_t(unsigned long, khz, READ_ONCE(*data->max_khz));

	for (i = 1; i < data->nr_pairs; i++)
		if (data->pairs[i].rate <= khz)
			pair = &data->pairs[i];

	return pair;
}

static int acpm_clk_paired_determine_rate(struct clk_hw *hw,
					  struct clk_rate_request *req)
{
	struct acpm_clk_paired_hw *clk = to_acpm_clk_paired(hw);

	req->rate = acpm_clk_paired_find(clk->data, req->rate)->rate *
		    HZ_PER_KHZ;

	return 0;
}

static int acpm_clk_paired_set_rate(struct clk_hw *hw, unsigned long rate,
				    unsigned long parent_rate)
{
	struct acpm_clk_paired_hw *clk = to_acpm_clk_paired(hw);
	const struct acpm_clk_paired *data = clk->data;
	const struct acpm_clk_pair *pair = acpm_clk_paired_find(data, rate);
	struct acpm_handle *handle = clk->handle;
	unsigned int chan = clk->mbox_chan_id;
	unsigned long cur;
	int ret;

	if (pair->rate * HZ_PER_KHZ != rate)
		return -EINVAL;

	/* Read-only: leave the firmware's state alone. */
	if (data->max_khz && !READ_ONCE(*data->max_khz)) {
		dev_dbg(clk->dev, "%s: read-only, %u kHz not sent\n",
			data->name, pair->rate);
		return 0;
	}

	cur = handle->ops->dvfs.get_rate(handle, chan, data->id);

	dev_dbg(clk->dev, "%s: %lu -> %u kHz (%u kHz on domain %u)\n",
		data->name, cur / HZ_PER_KHZ, pair->rate, pair->rate2,
		data->id2);

	/*
	 * Keep the secondary domain at or above the primary one throughout:
	 * raise it first when going up, lower it last when going down. If the
	 * second request fails, the domains are left in an allowed state.
	 */
	if (rate > cur) {
		ret = handle->ops->dvfs.set_rate(handle, chan, data->id2,
						 pair->rate2 * HZ_PER_KHZ);
		if (!ret)
			ret = handle->ops->dvfs.set_rate(handle, chan, data->id,
							 rate);
	} else {
		ret = handle->ops->dvfs.set_rate(handle, chan, data->id, rate);
		if (!ret)
			ret = handle->ops->dvfs.set_rate(handle, chan,
							 data->id2,
							 pair->rate2 * HZ_PER_KHZ);
	}

	if (ret)
		dev_err(clk->dev, "%s: setting %u kHz failed: %d\n",
			data->name, pair->rate, ret);

	return ret;
}

static const struct clk_ops acpm_clk_paired_ops = {
	.recalc_rate = acpm_clk_paired_recalc_rate,
	.determine_rate = acpm_clk_paired_determine_rate,
	.set_rate = acpm_clk_paired_set_rate,
};

static int acpm_clk_paired_register(struct device *dev,
				    struct acpm_clk_paired_hw *clk,
				    unsigned long flags)
{
	struct clk_init_data init = {};

	init.name = clk->data->name;
	init.ops = &acpm_clk_paired_ops;
	init.flags = flags;
	clk->hw.init = &init;

	return devm_clk_hw_register(dev, &clk->hw);
}

static int acpm_clk_probe(struct platform_device *pdev)
{
	const struct acpm_clk_driver_data *drv_data;
	struct acpm_clk_paired_hw *paired = NULL;
	struct acpm_handle *acpm_handle;
	struct clk_hw_onecell_data *clk_data;
	struct clk_hw **hws;
	struct device *dev = &pdev->dev;
	struct acpm_clk *aclks;
	unsigned int mbox_chan_id;
	int i, err, count;

	drv_data = (const struct acpm_clk_driver_data *)
		   platform_get_device_id(pdev)->driver_data;

	acpm_handle = devm_acpm_get_by_node(dev, dev->parent->of_node);
	if (IS_ERR(acpm_handle))
		return dev_err_probe(dev, PTR_ERR(acpm_handle),
				     "Failed to get acpm handle\n");

	count = drv_data->nr_clks + drv_data->nr_paired;
	mbox_chan_id = drv_data->mbox_chan_id;

	clk_data = devm_kzalloc(dev, struct_size(clk_data, hws, count),
				GFP_KERNEL);
	if (!clk_data)
		return -ENOMEM;

	clk_data->num = count;
	hws = clk_data->hws;

	aclks = devm_kcalloc(dev, drv_data->nr_clks, sizeof(*aclks),
			     GFP_KERNEL);
	if (!aclks)
		return -ENOMEM;

	for (i = 0; i < drv_data->nr_clks; i++) {
		struct acpm_clk *aclk = &aclks[i];

		/*
		 * The code assumes the clock IDs start from zero,
		 * are sequential and do not have gaps.
		 */
		aclk->id = i;
		aclk->handle = acpm_handle;
		aclk->mbox_chan_id = mbox_chan_id;
		aclk->variant = &drv_data->clks[i];
		aclk->dev = dev;

		if (drv_data->clks[i].absent) {
			hws[i] = ERR_PTR(-ENOENT);
			continue;
		}

		hws[i] = &aclk->hw;

		err = acpm_clk_register(dev, aclk, drv_data->clks[i].name,
					drv_data->flags);
		if (err)
			return dev_err_probe(dev, err,
					     "Failed to register clock\n");
	}

	/* Paired clocks follow the DVFS domains in the clock index space. */
	if (drv_data->nr_paired) {
		paired = devm_kcalloc(dev, drv_data->nr_paired,
				      sizeof(*paired), GFP_KERNEL);
		if (!paired)
			return -ENOMEM;
	}

	for (i = 0; i < drv_data->nr_paired; i++) {
		struct acpm_clk_paired_hw *clk = &paired[i];

		clk->data = &drv_data->paired[i];
		clk->handle = acpm_handle;
		clk->mbox_chan_id = mbox_chan_id;
		clk->dev = dev;

		hws[drv_data->nr_clks + i] = &clk->hw;

		err = acpm_clk_paired_register(dev, clk, drv_data->flags);
		if (err)
			return dev_err_probe(dev, err,
					     "Failed to register clock\n");
	}

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get,
					   clk_data);
}

static const struct platform_device_id acpm_clk_id[] = {
	{
		.name = "gs101-acpm-clk",
		.driver_data = (kernel_ulong_t)&acpm_clk_gs101,
	}, {
		.name = "gs201-acpm-clk",
		.driver_data = (kernel_ulong_t)&acpm_clk_gs201,
	}, {
		.name = "zuma-acpm-clk",
		.driver_data = (kernel_ulong_t)&acpm_clk_zuma,
	}, {
		.name = "zumapro-acpm-clk",
		.driver_data = (kernel_ulong_t)&acpm_clk_zumapro,
	}, {
		.name = "exynos2200-acpm-clk",
		.driver_data = (kernel_ulong_t)&acpm_clk_exynos2200,
	},
	{ }
};
MODULE_DEVICE_TABLE(platform, acpm_clk_id);

static struct platform_driver acpm_clk_driver = {
	.driver	= {
		.name = "acpm-clocks",
	},
	.probe = acpm_clk_probe,
	.id_table = acpm_clk_id,
};
module_platform_driver(acpm_clk_driver);

MODULE_AUTHOR("Tudor Ambarus <tudor.ambarus@linaro.org>");
MODULE_DESCRIPTION("Samsung Exynos ACPM clock driver");
MODULE_LICENSE("GPL");
