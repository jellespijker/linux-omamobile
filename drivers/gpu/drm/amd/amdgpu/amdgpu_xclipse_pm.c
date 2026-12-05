// SPDX-License-Identifier: MIT
/*
 * Samsung Xclipse 920 (Exynos 2200): GPU power management (WS-D).
 *
 * Three parts, all through generic kernel interfaces (SPEC ADR-2):
 *
 * 1. Busy accounting. The GPU counts as busy from the moment a fence is
 *    emitted on any ring until every ring's last emitted fence has
 *    signalled. This is what the vendor driver measures for its DVFS
 *    (sgpu sgpu_utilization.c: sgpu_utilization_job_start() from
 *    amdgpu_ib_schedule(), sgpu_utilization_job_end() from
 *    amdgpu_fence_process(), "active" count, SGPU_TIMEINFO_SW busy/total
 *    time); here the hooks sit in amdgpu_fence_emit() and
 *    amdgpu_fence_process(). No register is read for it, so sampling costs
 *    nothing while the GPU is idle or off.
 *
 * 2. devfreq on the G3D clock (clk-acpm, DVFS domain 13). The operating
 *    points are the ACPM levels the clock driver accepts (its table between
 *    the stock min_freq/max_freq and below clk_acpm.exynos2200_gpu_max_khz),
 *    found with clk_round_rate(); the governor is simple_ondemand on the busy
 *    time above. The vendor polls every 32 ms with its own governor
 *    (sgpu_governor.c: DEFAULT_POLLING_MS, sgpu_governor_init()) and sets a
 *    rate with cal_dfs_set_rate() (sgpu_devfreq.c: sgpu_devfreq_target());
 *    here clk_set_rate() reaches the same ACPM request. The devfreq device
 *    is also the cooling device of the g3d thermal zone (devfreq core,
 *    is_cooling_device; the node's #cooling-cells, stock map0 of
 *    gpu_thermal: cooling-device = <&sgpu 0 0>).
 *
 *    Not ported: the vendor switches the BG3D_DVFS_CTL block (pm window +
 *    0x58) off around each rate change and on after it (sgpu_devfreq.c:
 *    sgpu_devfreq_target(), "BG3D_DVFS_CTL (EVT1) 0x058 disable/enable",
 *    with a busy poll of bit 12), having switched it on once in
 *    sgpu_governor_init(). Nothing in this port ever switches it on, so it
 *    is left alone; the MIF floor per GPU rate (stock mif_min_lock) is not
 *    applied either.
 *
 * 3. Runtime PM (opt-in, amdgpu.xclipse_runpm=1, default off). When the GPU
 *    has been idle for amdgpu.xclipse_runpm_delay_ms, the whole driver
 *    suspends (amdgpu_device_suspend()) and the G3D power domain may switch
 *    off (only if exynos_pm_domains.g3d_off_allowed=1; otherwise the domain
 *    stays on and only the software side cycles). On the next use it
 *    resumes with the full re-init the vendor does on runtime resume
 *    (sgpu amdgpu_drv.c: amdgpu_pmops_runtime_resume() ->
 *    amdgpu_device_resume() -> amdgpu_device_fw_loading() ->
 *    gfx_v10_0_fw_init(): the firmware start SMC 0x82000520(0, 0, 0) again,
 *    with no new hypervisor verify, which the vendor makes only once, from
 *    gfx_v10_0_rlc_backdoor_autoload_buffer_init() in early init; then
 *    amdgpu_device_ip_resume() of COMMON, GMC, IH and GFX). The vendor's
 *    runtime PM is on by default (amdgpu_drv.c: amdgpu_runtime_pm = 1,
 *    autosuspend 50 ms in amdgpu_kms.c: amdgpu_driver_load_kms()).
 *
 *    The vendor's IFPO (inter-frame power off, vangogh_lite_gc.c) is not
 *    used: it is off by default in the vendor driver too (amdgpu_drv.c:
 *    sgpu_ifpo = 0, "should be change default value after power on/off
 *    bug"), it powers the core off behind the driver's back between jobs, so
 *    every register access path needs a power-on call first (the vendor adds
 *    them to the ctx, fence, job and kms paths), and its power-on busy-waits
 *    on BG3D_PWRCTL_STATUS.GPU_READY with no timeout.
 *
 *    While suspended, adev->no_hw_access is set: every RREG32/WREG32 and
 *    doorbell write is skipped (amdgpu_device_skip_hw_access()), because on
 *    this SoC a read of the GC window with the core off or in reset hangs
 *    the bus (M0), unlike a PCI GPU in D3 that reads all ones. The GPU's
 *    interrupt line is masked as well.
 */
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/devfreq.h>
#include <linux/interrupt.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/pm_domain.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <drm/drm_managed.h>

#include "amdgpu.h"
#include "amdgpu_bus.h"
#include "amdgpu_ring.h"
#include "xclipse.h"

static bool xclipse_devfreq = true;
module_param(xclipse_devfreq, bool, 0444);
MODULE_PARM_DESC(xclipse_devfreq,
		 "Xclipse 920: scale the G3D clock with GPU load (devfreq, simple_ondemand; default on)");

static unsigned int xclipse_devfreq_ms = 50;
module_param(xclipse_devfreq_ms, uint, 0444);
MODULE_PARM_DESC(xclipse_devfreq_ms,
		 "Xclipse 920: devfreq sampling period in ms (default 50; vendor 32)");

static unsigned int xclipse_devfreq_up = 70;
module_param(xclipse_devfreq_up, uint, 0444);
MODULE_PARM_DESC(xclipse_devfreq_up,
		 "Xclipse 920: busy percentage above which the clock goes to the highest level (simple_ondemand upthreshold, default 70)");

static unsigned int xclipse_devfreq_down = 20;
module_param(xclipse_devfreq_down, uint, 0444);
MODULE_PARM_DESC(xclipse_devfreq_down,
		 "Xclipse 920: simple_ondemand downdifferential in percent (default 20)");

static bool xclipse_runpm;
module_param(xclipse_runpm, bool, 0444);
MODULE_PARM_DESC(xclipse_runpm,
		 "Xclipse 920: suspend the GPU when idle and re-initialise it on use (runtime PM; default off). The power domain switches off only with exynos_pm_domains.g3d_off_allowed=1.");

static unsigned int xclipse_runpm_delay_ms = 2000;
module_param(xclipse_runpm_delay_ms, uint, 0444);
MODULE_PARM_DESC(xclipse_runpm_delay_ms,
		 "Xclipse 920: idle time before a runtime suspend in ms (default 2000; vendor 50)");

/* sgpu gfx_v10_0_fw_init(): retry = 10 */
#define XCLIPSE_PM_BOOT_TRIES	10

struct xclipse_pm {
	struct amdgpu_device *adev;

	/* busy accounting, see the top of the file */
	spinlock_t busy_lock;
	DECLARE_BITMAP(active, AMDGPU_MAX_RINGS);
	ktime_t busy_since;		/* valid while @active is not empty */
	ktime_t last_sample;
	u64 busy_ns;			/* since the last devfreq sample */
	u64 busy_total_ns;		/* since probe, for debugfs */
	unsigned int last_load;		/* percent, last devfreq sample */

	/* devfreq */
	struct devfreq *df;
	struct devfreq_dev_profile profile;
	struct devfreq_simple_ondemand_data ondemand;
	unsigned long *freqs;		/* Hz, ascending */
	unsigned int nr_freqs;
	struct mutex clk_lock;		/* rate changes against power-off */
	bool clk_off;			/* runtime suspended: no ACPM request */
	unsigned long cur_freq;		/* Hz, last rate requested */
	unsigned long off_freq;		/* Hz, rate to restore on resume */
	unsigned int rate_changes;

	/* runtime PM */
	struct notifier_block genpd_nb;
	bool genpd_nb_added;
	atomic_t domain_offs;		/* GENPD_NOTIFY_OFF seen */
	int offs_at_suspend;
	unsigned int suspends, resumes, cold_resumes, busy_refusals, failures;
	unsigned int job_resumes;
	s64 last_suspend_us, last_resume_us;
	/* per-step timestamps of the last resume (xclipse_pm_mark()) */
	ktime_t t_start, t_mark[XCLIPSE_PM_T_COUNT];
	s64 last_step_us[XCLIPSE_PM_T_COUNT];
	int last_error;

	/* system sleep (xclipse_pm_system_suspend()) */
	bool sys_parked;		/* clock parked by a system suspend */
	unsigned int sys_suspends, sys_refusals;
};

static struct xclipse_pm *xclipse_pm_of(struct device *dev)
{
	struct drm_device *ddev = dev_get_drvdata(dev);

	return ddev ? drm_to_adev(ddev)->xclipse_pm : NULL;
}

/* ---- busy accounting ---------------------------------------------------- */

/* amdgpu_fence_emit(): a fence was emitted on @ring */
void xclipse_pm_fence_emitted(struct amdgpu_ring *ring)
{
	struct xclipse_pm *pm = ring->adev->xclipse_pm;
	unsigned long flags;

	if (!pm || ring->idx >= AMDGPU_MAX_RINGS)
		return;

	spin_lock_irqsave(&pm->busy_lock, flags);
	if (bitmap_empty(pm->active, AMDGPU_MAX_RINGS))
		pm->busy_since = ktime_get();
	__set_bit(ring->idx, pm->active);
	spin_unlock_irqrestore(&pm->busy_lock, flags);
}

/*
 * amdgpu_fence_process(): @seq is the ring's last signalled sequence
 * number. The ring is idle once it has reached the last one emitted.
 */
void xclipse_pm_fence_signaled(struct amdgpu_ring *ring, u32 seq)
{
	struct xclipse_pm *pm = ring->adev->xclipse_pm;
	unsigned long flags;
	u64 ns;

	if (!pm || ring->idx >= AMDGPU_MAX_RINGS)
		return;

	spin_lock_irqsave(&pm->busy_lock, flags);
	if (test_bit(ring->idx, pm->active) &&
	    seq == READ_ONCE(ring->fence_drv.sync_seq)) {
		__clear_bit(ring->idx, pm->active);
		if (bitmap_empty(pm->active, AMDGPU_MAX_RINGS)) {
			ns = ktime_to_ns(ktime_sub(ktime_get(), pm->busy_since));
			pm->busy_ns += ns;
			pm->busy_total_ns += ns;
		}
	}
	spin_unlock_irqrestore(&pm->busy_lock, flags);
}

/* busy and total time since the last call, in ns */
static void xclipse_pm_sample(struct xclipse_pm *pm, u64 *busy, u64 *total)
{
	unsigned long flags;
	ktime_t now;
	u64 ns;

	spin_lock_irqsave(&pm->busy_lock, flags);
	now = ktime_get();
	if (!bitmap_empty(pm->active, AMDGPU_MAX_RINGS)) {
		ns = ktime_to_ns(ktime_sub(now, pm->busy_since));
		pm->busy_ns += ns;
		pm->busy_total_ns += ns;
		pm->busy_since = now;
	}
	*total = max_t(s64, ktime_to_ns(ktime_sub(now, pm->last_sample)), 1);
	*busy = min(pm->busy_ns, *total);
	pm->busy_ns = 0;
	pm->last_sample = now;
	spin_unlock_irqrestore(&pm->busy_lock, flags);
}

/* ---- devfreq ------------------------------------------------------------- */

static int xclipse_pm_set_rate(struct xclipse_pm *pm, unsigned long hz)
{
	struct clk *clk = xclipse_clk_get();
	int r;

	lockdep_assert_held(&pm->clk_lock);

	if (!clk)
		return -ENODEV;

	/*
	 * No short cut on pm->cur_freq: the debugfs knob
	 * (amdgpu_xclipse_gpu_khz) may have changed the rate behind devfreq's
	 * back. The clock core itself skips a request for its current rate.
	 */
	r = clk_set_rate(clk, hz);
	if (r) {
		dev_err(pm->adev->dev, "xclipse pm: G3D clock %lu kHz: %d\n",
			hz / 1000, r);
		return r;
	}
	if (hz != pm->cur_freq)
		pm->rate_changes++;
	pm->cur_freq = hz;
	dev_dbg(pm->adev->dev, "xclipse pm: G3D clock now %lu kHz\n", hz / 1000);
	return 0;
}

static int xclipse_pm_df_target(struct device *dev, unsigned long *freq,
				u32 flags)
{
	struct xclipse_pm *pm = xclipse_pm_of(dev);
	struct dev_pm_opp *opp;
	int r = 0;

	if (!pm)
		return -ENODEV;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	dev_pm_opp_put(opp);

	mutex_lock(&pm->clk_lock);
	if (pm->clk_off)
		/*
		 * Powered off: no ACPM request for the domain (the vendor
		 * keeps the old rate while suspended, sgpu_devfreq_target():
		 * "in suspend or power_off"); applied on resume instead.
		 */
		pm->off_freq = *freq;
	else
		r = xclipse_pm_set_rate(pm, *freq);
	if (r)
		*freq = pm->cur_freq;
	mutex_unlock(&pm->clk_lock);
	return r;
}

static int xclipse_pm_df_status(struct device *dev,
				struct devfreq_dev_status *stat)
{
	struct xclipse_pm *pm = xclipse_pm_of(dev);
	u64 busy, total;

	if (!pm)
		return -ENODEV;

	xclipse_pm_sample(pm, &busy, &total);
	stat->busy_time = busy;
	stat->total_time = total;
	stat->current_frequency = READ_ONCE(pm->cur_freq);
	pm->last_load = div64_u64(busy * 100, total);
	return 0;
}

static int xclipse_pm_df_cur_freq(struct device *dev, unsigned long *freq)
{
	struct xclipse_pm *pm = xclipse_pm_of(dev);

	if (!pm)
		return -ENODEV;
	*freq = READ_ONCE(pm->cur_freq);
	return 0;
}

static void xclipse_pm_opp_remove(void *data)
{
	dev_pm_opp_remove_all_dynamic(data);
}

/*
 * The rates the G3D clock accepts, highest first: clk-acpm rounds a request
 * down to a level of the firmware's table at or below its cap, or to the
 * lowest level (clk-acpm.c: acpm_clk_table_find()).
 */
static int xclipse_pm_find_rates(struct xclipse_pm *pm, struct clk *clk)
{
	struct device *dev = pm->adev->dev;
	unsigned long tmp[32];
	long hz, prev;
	unsigned int n = 0, i;

	prev = clk_round_rate(clk, ULONG_MAX);
	while (prev > 0 && n < ARRAY_SIZE(tmp)) {
		tmp[n++] = prev;
		hz = clk_round_rate(clk, prev - 1);
		if (hz <= 0 || hz >= prev)
			break;
		prev = hz;
	}

	if (n < 2)
		return -ENODATA;

	pm->freqs = devm_kcalloc(dev, n, sizeof(*pm->freqs), GFP_KERNEL);
	if (!pm->freqs)
		return -ENOMEM;
	for (i = 0; i < n; i++)
		pm->freqs[i] = tmp[n - 1 - i];
	pm->nr_freqs = n;
	return 0;
}

/**
 * xclipse_pm_devfreq_init - G3D clock scaling and thermal cooling
 * @adev: amdgpu device, first init only, after xclipse_clk_init()
 *
 * Failure is not fatal: the GPU then keeps the rate xclipse_clk_init() set.
 */
void xclipse_pm_devfreq_init(struct amdgpu_device *adev)
{
	struct xclipse_pm *pm = adev->xclipse_pm;
	struct device *dev = adev->dev;
	struct clk *clk = xclipse_clk_get();
	struct devfreq *df;
	unsigned int i;
	int r;

	if (!pm || pm->df)
		return;
	if (!xclipse_devfreq) {
		dev_info(dev, "xclipse pm: G3D clock scaling off (amdgpu.xclipse_devfreq=0)\n");
		return;
	}
	if (!clk) {
		dev_warn(dev, "xclipse pm: no G3D clock, no clock scaling\n");
		return;
	}

	r = xclipse_pm_find_rates(pm, clk);
	if (r) {
		dev_warn(dev, "xclipse pm: the G3D clock offers fewer than two levels (clk_acpm.exynos2200_gpu_max_khz unset?): no clock scaling\n");
		return;
	}

	r = devm_add_action_or_reset(dev, xclipse_pm_opp_remove, dev);
	if (r)
		return;
	for (i = 0; i < pm->nr_freqs; i++) {
		/* the firmware picks the voltage; none is known here */
		r = dev_pm_opp_add(dev, pm->freqs[i], 0);
		if (r) {
			dev_err(dev, "xclipse pm: OPP %lu kHz: %d\n",
				pm->freqs[i] / 1000, r);
			return;
		}
	}

	pm->cur_freq = clk_get_rate(clk);
	pm->profile.initial_freq = pm->cur_freq;
	pm->profile.polling_ms = clamp(xclipse_devfreq_ms, 10U, 1000U);
	pm->profile.timer = DEVFREQ_TIMER_DEFERRABLE;
	pm->profile.target = xclipse_pm_df_target;
	pm->profile.get_dev_status = xclipse_pm_df_status;
	pm->profile.get_cur_freq = xclipse_pm_df_cur_freq;
	pm->profile.is_cooling_device = true;
	pm->ondemand.upthreshold = clamp(xclipse_devfreq_up, 10U, 100U);
	pm->ondemand.downdifferential = min(xclipse_devfreq_down,
					    pm->ondemand.upthreshold - 1);

	xclipse_pm_sample(pm, &(u64){ 0 }, &(u64){ 0 });

	df = devm_devfreq_add_device(dev, &pm->profile,
				     DEVFREQ_GOV_SIMPLE_ONDEMAND, &pm->ondemand);
	if (IS_ERR(df)) {
		dev_err(dev, "xclipse pm: devfreq: %ld\n", PTR_ERR(df));
		return;
	}
	pm->df = df;

	dev_info(dev, "xclipse pm: G3D clock scaling: %u levels %lu..%lu kHz, now %lu kHz, simple_ondemand up %u%% down %u%% every %u ms; cooling device %s\n",
		 pm->nr_freqs, pm->freqs[0] / 1000,
		 pm->freqs[pm->nr_freqs - 1] / 1000, pm->cur_freq / 1000,
		 pm->ondemand.upthreshold, pm->ondemand.downdifferential,
		 pm->profile.polling_ms,
		 df->cdev ? "registered" : "NOT registered");
}

/* ---- runtime PM ---------------------------------------------------------- */

static int xclipse_pm_genpd_notify(struct notifier_block *nb,
				   unsigned long action, void *data)
{
	struct xclipse_pm *pm = container_of(nb, struct xclipse_pm, genpd_nb);

	if (action == GENPD_NOTIFY_OFF)
		atomic_inc(&pm->domain_offs);
	return NOTIFY_OK;
}

static void xclipse_pm_genpd_remove(void *data)
{
	struct xclipse_pm *pm = data;

	dev_pm_genpd_remove_notifier(pm->adev->dev);
	pm->genpd_nb_added = false;
}

/*
 * Refuse a runtime suspend so that it is tried again: rpm_suspend()
 * reschedules an autosuspend after -EBUSY only if last_busy has moved.
 */
static int xclipse_pm_refuse(struct amdgpu_device *adev)
{
	adev->xclipse_pm->busy_refusals++;
	pm_runtime_mark_last_busy(adev->dev);
	return -EBUSY;
}

/**
 * xclipse_pm_job_get - power reference for a job the scheduler runs
 * @adev: amdgpu device
 *
 * From amdgpu_job_run(). A job can become runnable long after the ioctl
 * that queued it returned its reference, so it takes one itself and
 * resumes the GPU if needed (sgpu amdgpu_job.c: amdgpu_job_run(),
 * pm_runtime_get_sync() ... pm_runtime_put_autosuspend()). The fence it
 * emits holds its own reference until it signals.
 *
 * Returns 1 if a reference is held (xclipse_pm_job_put() drops it), 0 if
 * runtime PM is off, or a negative error if the GPU could not be resumed.
 */
int xclipse_pm_job_get(struct amdgpu_device *adev)
{
	struct xclipse_pm *pm = adev->xclipse_pm;
	bool was_suspended;
	int r;

	if (!pm || !adev->plat || !adev->plat->runpm)
		return 0;

	was_suspended = pm_runtime_suspended(adev->dev);
	r = pm_runtime_resume_and_get(adev->dev);
	if (r < 0) {
		dev_err(adev->dev, "xclipse pm: cannot resume the GPU for a job: %d\n",
			r);
		return r;
	}
	if (was_suspended)
		pm->job_resumes++;
	return 1;
}

void xclipse_pm_job_put(struct amdgpu_device *adev)
{
	pm_runtime_put_autosuspend(adev->dev);
}

/**
 * xclipse_pm_mark - timestamp a step of the runtime resume
 * @adev: amdgpu device
 * @step: the step just finished
 *
 * Called from the generic resume path (amdgpu_device.c) as well; a no-op
 * outside a runtime resume.
 */
void xclipse_pm_mark(struct amdgpu_device *adev, enum xclipse_pm_step step)
{
	struct xclipse_pm *pm = adev->xclipse_pm;

	if (pm && adev->in_runpm && step < XCLIPSE_PM_T_COUNT)
		pm->t_mark[step] = ktime_get();
}

static const char * const xclipse_pm_step_names[XCLIPSE_PM_T_COUNT] = {
	[XCLIPSE_PM_T_MGCG] = "mgcg",
	[XCLIPSE_PM_T_BOOT] = "fw-start",
	[XCLIPSE_PM_T_PHASE1] = "common+gmc+ih",
	[XCLIPSE_PM_T_PHASE2] = "gfx+fences",
	[XCLIPSE_PM_T_LATE] = "late-init",
	[XCLIPSE_PM_T_DONE] = "rest",
};

/* "step=us ..." of the last resume, each step from the one before */
static void xclipse_pm_steps(struct xclipse_pm *pm, char *buf, size_t len)
{
	ktime_t prev = pm->t_start;
	size_t n = 0;
	int i;

	buf[0] = 0;
	for (i = 0; i < XCLIPSE_PM_T_COUNT; i++) {
		if (!pm->t_mark[i])
			continue;
		pm->last_step_us[i] = ktime_us_delta(pm->t_mark[i], prev);
		prev = pm->t_mark[i];
		n += scnprintf(buf + n, len - n, " %s=%lld",
			       xclipse_pm_step_names[i], pm->last_step_us[i]);
	}
}

bool xclipse_pm_runtime_wanted(struct amdgpu_device *adev)
{
	return adev->xclipse_pm && xclipse_runpm;
}

unsigned int xclipse_pm_runtime_delay_ms(void)
{
	return xclipse_runpm_delay_ms;
}

/**
 * xclipse_pm_runtime_suspend - quiesce the GPU before its domain may go off
 * @adev: amdgpu device
 *
 * Returns -EBUSY while work is queued or running, so the device stays on.
 */
int xclipse_pm_runtime_suspend(struct amdgpu_device *adev)
{
	struct drm_device *ddev = adev_to_drm(adev);
	struct xclipse_pm *pm = adev->xclipse_pm;
	ktime_t t0 = ktime_get();
	int i, r, irq;

	if (!pm)
		return -ENODEV;

	/* a wedged GPU (xclipse_job_timedout()) stays as it is */
	if (!adev->accel_working)
		return -EBUSY;

	/*
	 * Only work already on a ring keeps the GPU up: wait for its last
	 * fence, as mainline amdgpu_pmops_runtime_suspend() and the vendor's
	 * amdgpu_pmops_runtime_suspend() do (sgpu amdgpu_drv.c; its
	 * amdgpu_pmops_runtime_idle() looks only at displays). Every emitted
	 * fence also holds a runtime-PM reference until it signals
	 * (amdgpu_fence_emit()), so this rarely waits.
	 *
	 * Jobs still queued in a scheduler are not counted: they take their
	 * own reference, resuming the GPU if needed, when the scheduler runs
	 * them (xclipse_pm_job_get(), as sgpu amdgpu_job_run() does with
	 * pm_runtime_get_sync()). The scheduler's score is no measure of
	 * queued work: it also counts every entity that is on a run queue
	 * (sched_rq.c: drm_sched_rq_add_entity()), and an entity stays there
	 * from its first job until it is destroyed, so a compositor's
	 * contexts kept it above zero for good.
	 */
	for (i = 0; i < AMDGPU_MAX_RINGS; i++) {
		struct amdgpu_ring *ring = adev->rings[i];

		if (!ring || !ring->sched.ready)
			continue;
		if (amdgpu_fence_wait_empty(ring))
			return xclipse_pm_refuse(adev);
	}

	if (pm->df)
		devfreq_suspend_device(pm->df);

	/*
	 * Leave the domain at the lowest level, and send no rate request
	 * until resume (the vendor suspends its devfreq device the same way,
	 * suspend_freq = the boot level, sgpu_devfreq.c: sgpu_devfreq_init()).
	 */
	mutex_lock(&pm->clk_lock);
	pm->off_freq = pm->cur_freq;
	if (pm->nr_freqs)
		xclipse_pm_set_rate(pm, pm->freqs[0]);
	pm->clk_off = true;
	mutex_unlock(&pm->clk_lock);

	adev->in_runpm = true;
	r = amdgpu_device_suspend(ddev, false);
	if (r) {
		dev_err(adev->dev, "xclipse pm: runtime suspend failed: %d\n", r);
		adev->in_runpm = false;
		mutex_lock(&pm->clk_lock);
		pm->clk_off = false;
		xclipse_pm_set_rate(pm, pm->off_freq);
		mutex_unlock(&pm->clk_lock);
		if (pm->df)
			devfreq_resume_device(pm->df);
		pm->failures++;
		pm->last_error = r;
		return r;
	}

	irq = amdgpu_bus_irq(adev);
	if (irq > 0)
		disable_irq(irq);
	/* from here every register and doorbell access is skipped */
	adev->no_hw_access = true;

	pm->offs_at_suspend = atomic_read(&pm->domain_offs);
	pm->suspends++;
	pm->last_suspend_us = ktime_us_delta(ktime_get(), t0);
	dev_dbg(adev->dev, "xclipse pm: runtime suspended in %lld us\n",
		pm->last_suspend_us);
	return 0;
}

/**
 * xclipse_pm_runtime_resume - bring the GPU back after a runtime suspend
 * @adev: amdgpu device; its power domain is on again
 *
 * The vendor's order (sgpu amdgpu_pmops_resume(): vangogh_lite_gc_set_sysregs();
 * amdgpu_device_resume(): amdgpu_device_fw_loading() before
 * amdgpu_device_ip_resume()): MGCG, the firmware start SMC, then the IP
 * blocks. The firmware start must come first because the SMC releases the
 * GC from reset, and the COMMON, GMC and IH blocks access the GC.
 */
int xclipse_pm_runtime_resume(struct amdgpu_device *adev)
{
	struct drm_device *ddev = adev_to_drm(adev);
	struct xclipse_pm *pm = adev->xclipse_pm;
	ktime_t t0 = ktime_get();
	char steps[160];
	bool cold;
	int r, irq;

	if (!pm)
		return -ENODEV;

	/*
	 * Did the domain really switch off? Without the notifier, assume it
	 * did: that only changes how an ALREADY_DONE answer of the start SMC
	 * is handled (xclipse_fw_smc_boot_cold()).
	 */
	cold = !pm->genpd_nb_added ||
	       atomic_read(&pm->domain_offs) != pm->offs_at_suspend;

	adev->no_hw_access = false;
	memset(pm->t_mark, 0, sizeof(pm->t_mark));
	pm->t_start = t0;

	r = xclipse_sysreg_mgcg(adev);
	xclipse_pm_mark(adev, XCLIPSE_PM_T_MGCG);
	if (!r)
		r = gfx_v10_0_xclipse_runtime_boot(adev, cold,
						   XCLIPSE_PM_BOOT_TRIES);
	xclipse_pm_mark(adev, XCLIPSE_PM_T_BOOT);
	if (r) {
		dev_err(adev->dev, "xclipse pm: firmware start after %s power-off failed: %d; the GPU stays off\n",
			cold ? "a real" : "a software", r);
		adev->no_hw_access = true;
		pm->failures++;
		pm->last_error = r;
		return r;
	}

	irq = amdgpu_bus_irq(adev);
	if (irq > 0)
		enable_irq(irq);

	r = amdgpu_device_resume(ddev, false);
	xclipse_pm_mark(adev, XCLIPSE_PM_T_DONE);
	adev->in_runpm = false;
	if (r) {
		dev_err(adev->dev, "xclipse pm: runtime resume failed: %d\n", r);
		pm->failures++;
		pm->last_error = r;
		/* keep the core quiet; the device is unusable now */
		adev->accel_working = false;
		return r;
	}

	mutex_lock(&pm->clk_lock);
	pm->clk_off = false;
	/*
	 * The domain left the clock at the lowest level; ask for the rate
	 * devfreq wants again. A request for the current rate is skipped by
	 * the clock core, which is right after a software cycle; after a real
	 * power-off the power domain restores PLL_G3D (exynos-pm-domains.c,
	 * g3dcore_save list).
	 */
	if (pm->off_freq)
		xclipse_pm_set_rate(pm, pm->off_freq);
	mutex_unlock(&pm->clk_lock);
	if (pm->df)
		devfreq_resume_device(pm->df);

	pm->resumes++;
	if (cold)
		pm->cold_resumes++;
	pm->last_resume_us = ktime_us_delta(ktime_get(), t0);
	xclipse_pm_steps(pm, steps, sizeof(steps));
	/* the first of each kind is logged, the rest are in debugfs */
	if (pm->resumes == 1 || (cold && pm->cold_resumes == 1))
		dev_info(adev->dev, "xclipse pm: runtime resumed (%s) in %lld us (us:%s), last suspend took %lld us\n",
			 cold ? "the domain was off" : "the domain stayed on",
			 pm->last_resume_us, steps, pm->last_suspend_us);
	else
		dev_dbg(adev->dev, "xclipse pm: runtime resumed (%s) in %lld us (us:%s)\n",
			cold ? "domain was off" : "domain stayed on",
			pm->last_resume_us, steps);
	return 0;
}

/* ---- system sleep ---------------------------------------------------------- */

/* How long a system suspend waits for the rings to drain */
#define XCLIPSE_PM_SYS_IDLE_MS	1000

/**
 * xclipse_pm_system_suspend - quiesce the GPU for suspend-to-idle
 * @adev: amdgpu device; not runtime suspended
 *
 * Exynos 2200 has suspend-to-idle only, and the power domain driver keeps
 * pd_g3dcore on through it (exynos-pm-domains.c, sleep_off_allowed), so
 * the GPU keeps its state: no IP block is suspended and nothing is
 * re-initialised at resume. This only makes sure no job is on a ring when
 * the device interrupts are switched off for the sleep (a fence that
 * signals then is seen only at resume, and a sleep longer than the job
 * timeout would wedge the GPU), stops devfreq and parks the G3D clock at
 * its lowest rate. Userspace is frozen by now, so no new work comes in.
 *
 * Returns -EBUSY, which aborts the sleep, if the rings don't drain within
 * a second.
 */
int xclipse_pm_system_suspend(struct amdgpu_device *adev)
{
	struct xclipse_pm *pm = adev->xclipse_pm;
	unsigned long deadline;
	unsigned int pending;
	int i;

	if (!pm)
		return 0;

	/* a wedged GPU (xclipse_job_timedout()) runs nothing: leave it */
	if (adev->accel_working) {
		deadline = jiffies + msecs_to_jiffies(XCLIPSE_PM_SYS_IDLE_MS);
		for (;;) {
			pending = 0;
			for (i = 0; i < AMDGPU_MAX_RINGS; i++) {
				struct amdgpu_ring *ring = adev->rings[i];

				if (ring && ring->sched.ready)
					pending += amdgpu_fence_count_emitted(ring);
			}
			if (!pending)
				break;
			if (time_after(jiffies, deadline)) {
				pm->sys_refusals++;
				dev_warn(adev->dev,
					 "xclipse pm: %u fences still pending, refusing the system sleep\n",
					 pending);
				return -EBUSY;
			}
			msleep(5);
		}
	}

	if (pm->df)
		devfreq_suspend_device(pm->df);

	mutex_lock(&pm->clk_lock);
	pm->off_freq = pm->cur_freq;
	if (pm->nr_freqs)
		xclipse_pm_set_rate(pm, pm->freqs[0]);
	pm->clk_off = true;
	pm->sys_parked = true;
	mutex_unlock(&pm->clk_lock);

	pm->sys_suspends++;
	dev_dbg(adev->dev, "xclipse pm: system suspend, clock parked at %lu kHz\n",
		pm->cur_freq / 1000);
	return 0;
}

/**
 * xclipse_pm_system_resume - undo xclipse_pm_system_suspend()
 * @adev: amdgpu device
 */
int xclipse_pm_system_resume(struct amdgpu_device *adev)
{
	struct xclipse_pm *pm = adev->xclipse_pm;

	if (!pm || !pm->sys_parked)
		return 0;

	mutex_lock(&pm->clk_lock);
	pm->sys_parked = false;
	pm->clk_off = false;
	if (pm->off_freq)
		xclipse_pm_set_rate(pm, pm->off_freq);
	mutex_unlock(&pm->clk_lock);

	if (pm->df)
		devfreq_resume_device(pm->df);
	return 0;
}

/* ---- setup and debugfs ---------------------------------------------------- */

/**
 * xclipse_pm_init - allocate the power-management state
 * @adev: amdgpu device, from xclipse_set_ip_blocks()
 *
 * Lives as long as the drm device, so the fence hooks can use it until the
 * last fence is gone.
 */
int xclipse_pm_init(struct amdgpu_device *adev)
{
	struct xclipse_pm *pm;
	int r;

	pm = drmm_kzalloc(adev_to_drm(adev), sizeof(*pm), GFP_KERNEL);
	if (!pm)
		return -ENOMEM;

	pm->adev = adev;
	spin_lock_init(&pm->busy_lock);
	mutex_init(&pm->clk_lock);
	pm->last_sample = ktime_get();
	atomic_set(&pm->domain_offs, 0);

	pm->genpd_nb.notifier_call = xclipse_pm_genpd_notify;
	r = dev_pm_genpd_add_notifier(adev->dev, &pm->genpd_nb);
	if (!r) {
		pm->genpd_nb_added = true;
		r = devm_add_action_or_reset(adev->dev, xclipse_pm_genpd_remove,
					     pm);
		if (r)
			return r;
	} else {
		dev_info(adev->dev, "xclipse pm: no power-domain notifier (%d)\n",
			 r);
	}

	adev->xclipse_pm = pm;
	return 0;
}

#if defined(CONFIG_DEBUG_FS)
static int xclipse_pm_show(struct seq_file *m, void *unused)
{
	struct amdgpu_device *adev = m->private;
	struct xclipse_pm *pm = adev->xclipse_pm;
	unsigned int i;

	if (!pm)
		return -ENODEV;

	seq_printf(m, "clock: %lu kHz (%u changes)%s\n", pm->cur_freq / 1000,
		   pm->rate_changes, pm->clk_off ? ", domain suspended" : "");
	seq_puts(m, "levels kHz:");
	for (i = 0; i < pm->nr_freqs; i++)
		seq_printf(m, " %lu", pm->freqs[i] / 1000);
	seq_printf(m, "\ndevfreq: %s, last load %u%%, busy total %llu ms\n",
		   pm->df ? "on" : "off", pm->last_load,
		   pm->busy_total_ns / NSEC_PER_MSEC);
	seq_printf(m, "runtime pm: %s (delay %u ms), %s\n",
		   xclipse_runpm ? "on" : "off", xclipse_runpm_delay_ms,
		   pm_runtime_suspended(adev->dev) ? "suspended" : "active");
	seq_printf(m, "suspends %u, resumes %u (domain really off: %u), refused busy %u, failures %u (last %d)\n",
		   pm->suspends, pm->resumes, pm->cold_resumes,
		   pm->busy_refusals, pm->failures, pm->last_error);
	seq_printf(m, "last suspend %lld us, last resume %lld us, domain off events %d, resumes for a queued job %u\n",
		   pm->last_suspend_us, pm->last_resume_us,
		   atomic_read(&pm->domain_offs), pm->job_resumes);
	seq_puts(m, "last resume steps (us):");
	for (i = 0; i < XCLIPSE_PM_T_COUNT; i++)
		seq_printf(m, " %s=%lld", xclipse_pm_step_names[i],
			   pm->last_step_us[i]);
	seq_printf(m, "\nusage count %d\n",
		   atomic_read(&adev->dev->power.usage_count));
	seq_printf(m, "system sleeps %u, refused (rings busy) %u\n",
		   pm->sys_suspends, pm->sys_refusals);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(xclipse_pm);
#endif

void xclipse_pm_debugfs_init(struct amdgpu_device *adev)
{
#if defined(CONFIG_DEBUG_FS)
	debugfs_create_file("amdgpu_xclipse_pm", 0444,
			    adev_to_drm(adev)->primary->debugfs_root, adev,
			    &xclipse_pm_fops);
#endif
}
