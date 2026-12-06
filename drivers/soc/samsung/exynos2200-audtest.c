// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 2200 (Galaxy S22) audio block bring-up test (milestone A0), without
 * any audio driver: switch the AUD power domain on through runtime PM, then,
 * one stage at a time, enable the ABOX node's clocks, make the two writes
 * the vendor ABOX driver makes before it touches the ABOX registers, and
 * read one ABOX register, ABOX_VERSION. Optionally switch the domain off and
 * on again and read it once more.
 *
 * It binds to the ABOX node ("samsung,exynos2200-abox") only when loaded
 * with bind=1 and has no device table, so it is never loaded by itself. It
 * must not be loaded while an ABOX driver is bound.
 *
 * The order is that of the vendor driver's abox_enable() (sound/soc/samsung/
 * abox/abox.c), which runtime resume calls once the domain is on:
 *
 *  0. At module load, before the driver is registered: the PMU's AUD_STATUS,
 *     VTS_STATUS and ABOX_PAD_NORMAL are read (the PMU is always on).
 *  1. The domain on. The platform core switches it on when it binds this
 *     driver, before the probe (genpd: PMU, TrustZone access controller
 *     SMC, S2MPU HVC, cmu_init or restore; see exynos-pm-domains.c, whose
 *     seq_stop_after and trace_delay_ms stage and trace it); the probe then
 *     holds it with runtime PM. If CMU_AUD is enabled in the device tree,
 *     its probe has already switched the domain on at boot.
 *  2. clk_prepare_enable() of the node's clocks ("audif", "bus", "cnt"):
 *     abox_enable() enables "cpu" (not used without the DSP) and "audif";
 *     abox_probe() prepares "bus" and "cnt". The rates are logged.
 *  3. abox_control_acp(true): SYSREG_AUD + 0x404 (stock
 *     samsung,sys_acp_con = <0x404 0x10000>), bit 16 (AINACT) cleared, as
 *     readl() then writel().
 *  4. abox_pad_retention(false): bit 11 of the PMU's ABOX_PAD_NORMAL
 *     (0x18a0) set, exynos_pmu_update(ABOX_PAD_NORMAL, 0x800, 0x800).
 *     It releases the audio pads from retention after a power-down.
 *  5. One read of ABOX_VERSION, SFR + 0x4 (abox_soc_4.h; bits 31:8 are the
 *     version, 0x040001 expected for ABOX 4.0.1). abox_enable() then writes
 *     the SFRs (regcache_sync() in abox_restore_register()); the vendor
 *     never reads the version at this point, so this is the first read of
 *     the block from the AP in this port.
 *
 * abox_silent_reset(false) comes first in abox_enable() but writes nothing
 * on the first call (its "last" state starts false), so it is left out.
 *
 * Optional, after stage 5: read_sysmmu reads the CTRL register (offset 0) of
 * the node's IOMMU, the audio SysMMU at 0x18d50000, which is in the same
 * domain; cycles switches the domain off and on that many times, each time
 * redoing stages 4 and 5 (needs exynos_pm_domains.audio_off_allowed=1).
 * trace_delay_ms announces each access and waits before making it, so that
 * the last line that leaves the phone names the access that hung.
 *
 * vts_cycles, independent of bind: switch the VTS domain off and on that
 * many times through a device of this module's own added to it (the domain
 * has no other user that runtime-suspends unless CMU_VTS is in it), reading
 * only the PMU's VTS_STATUS; needs exynos_pm_domains.audio_off_allowed=1,
 * and nothing may read CMU_VTS or GPIO_VTS (clk_summary, pinctrl) while the
 * domain is off. The domain is left on.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>

/* PMU, from 0x15860000 (flexpmu_cal_local_s5e9925.h, abox.c) */
#define AUDTEST_PMU_AUD_STATUS		0x1884
#define AUDTEST_PMU_VTS_STATUS		0x3084
#define AUDTEST_PMU_ABOX_PAD_NORMAL	0x18a0
#define AUDTEST_PMU_ABOX_PAD_NORMAL_BIT	BIT(11)

/* SYSREG_AUD: stock samsung,sys_acp_con = <0x404 0x10000> */
#define AUDTEST_SYSREG_CA32_CON1	0x404
#define AUDTEST_SYSREG_AINACT		BIT(16)

/* ABOX SFR (abox_soc_4.h) */
#define AUDTEST_ABOX_VERSION		0x0004
#define AUDTEST_ABOX_VERSION_MASK	GENMASK(31, 8)

static bool bind;
module_param(bind, bool, 0444);
MODULE_PARM_DESC(bind, "Bind to the ABOX node (default: do nothing)");

static unsigned int stop_after = 5;
module_param(stop_after, uint, 0444);
MODULE_PARM_DESC(stop_after,
		 "Last stage: 0 PMU read only (no bind), 1 domain on, 2 clocks, 3 ACP, 4 pad retention, 5 ABOX_VERSION (default)");

static bool read_sysmmu;
module_param(read_sysmmu, bool, 0444);
MODULE_PARM_DESC(read_sysmmu, "After stage 5, read the audio SysMMU's CTRL");

static unsigned int cycles;
module_param(cycles, uint, 0444);
MODULE_PARM_DESC(cycles,
		 "After stage 5, switch the domain off and on this many times");

static unsigned int trace_delay_ms;
module_param(trace_delay_ms, uint, 0444);
MODULE_PARM_DESC(trace_delay_ms,
		 "Delay in ms after announcing each access, before making it");

static unsigned int vts_cycles;
module_param(vts_cycles, uint, 0444);
MODULE_PARM_DESC(vts_cycles,
		 "Switch the VTS domain off and on this many times (needs audio_off_allowed)");

static bool keep_on;
module_param(keep_on, bool, 0444);
MODULE_PARM_DESC(keep_on, "Keep the domain and clocks on until the module is removed (default: release them at the end of the probe)");

struct audtest {
	struct device *dev;
	struct regmap *pmu;
	void __iomem *sfr;
	void __iomem *sysreg;
	struct clk_bulk_data *clks;
	int num_clks;
	bool pm_on;
	bool clks_on;
};

static void audtest_trace(struct audtest *t, const char *what)
{
	if (!trace_delay_ms)
		return;

	dev_info(t->dev, "about to %s\n", what);
	msleep(trace_delay_ms);
}

static void audtest_pmu_status(struct audtest *t, const char *when)
{
	unsigned int aud = 0, vts = 0, pad = 0;

	audtest_trace(t, "read the PMU's AUD_STATUS, VTS_STATUS and ABOX_PAD_NORMAL");
	regmap_read(t->pmu, AUDTEST_PMU_AUD_STATUS, &aud);
	regmap_read(t->pmu, AUDTEST_PMU_VTS_STATUS, &vts);
	regmap_read(t->pmu, AUDTEST_PMU_ABOX_PAD_NORMAL, &pad);
	dev_info(t->dev, "%s: PMU AUD_STATUS %#x, VTS_STATUS %#x, ABOX_PAD_NORMAL %#x\n",
		 when, aud, vts, pad);
}

/* Stages 4 and 5, also after each power cycle */
static int audtest_pads_and_version(struct audtest *t)
{
	u32 ver;
	int err;

	if (stop_after < 4)
		return 0;

	audtest_trace(t, "set bit 11 of the PMU's ABOX_PAD_NORMAL (0x18a0)");
	err = regmap_update_bits(t->pmu, AUDTEST_PMU_ABOX_PAD_NORMAL,
				 AUDTEST_PMU_ABOX_PAD_NORMAL_BIT,
				 AUDTEST_PMU_ABOX_PAD_NORMAL_BIT);
	if (err)
		return err;
	dev_info(t->dev, "stage 4: pad retention released\n");

	if (stop_after < 5)
		return 0;

	audtest_trace(t, "read ABOX_VERSION (0x18c50004)");
	ver = readl(t->sfr + AUDTEST_ABOX_VERSION);
	dev_info(t->dev, "stage 5: ABOX_VERSION %#010x: version %#08lx (0x040001 expected)\n",
		 ver, FIELD_GET(AUDTEST_ABOX_VERSION_MASK, ver));

	return 0;
}

static void audtest_sysmmu(struct audtest *t)
{
	struct of_phandle_args args;
	void __iomem *base;
	u32 ctrl;

	if (of_parse_phandle_with_args(t->dev->of_node, "iommus",
				       "#iommu-cells", 0, &args)) {
		dev_info(t->dev, "no IOMMU in the node: SysMMU not read\n");
		return;
	}

	base = of_iomap(args.np, 0);
	of_node_put(args.np);
	if (!base) {
		dev_err(t->dev, "cannot map the SysMMU\n");
		return;
	}

	audtest_trace(t, "read the audio SysMMU's CTRL (offset 0)");
	ctrl = readl(base);
	dev_info(t->dev, "SysMMU CTRL %#x (bit 0 ENABLE, bit 1 BLOCK)\n", ctrl);
	iounmap(base);
}

static void audtest_release(struct audtest *t)
{
	if (t->clks_on) {
		clk_bulk_disable_unprepare(t->num_clks, t->clks);
		t->clks_on = false;
	}
	if (t->pm_on) {
		pm_runtime_put_sync(t->dev);
		t->pm_on = false;
	}
}

static int audtest_run(struct audtest *t)
{
	struct device *dev = t->dev;
	unsigned int i;
	u32 val;
	int err;

	dev_info(dev, "stage 1: holding the AUD domain on\n");
	err = pm_runtime_resume_and_get(dev);
	if (err) {
		dev_err(dev, "stage 1: domain on failed: %d\n", err);
		return err;
	}
	t->pm_on = true;
	audtest_pmu_status(t, "stage 1, domain on");
	if (stop_after < 2)
		return 0;

	for (i = 0; i < t->num_clks; i++) {
		audtest_trace(t, "enable a clock");
		err = clk_prepare_enable(t->clks[i].clk);
		if (err) {
			dev_err(dev, "stage 2: clock %s: %d\n", t->clks[i].id,
				err);
			while (i--)
				clk_disable_unprepare(t->clks[i].clk);
			return err;
		}
		dev_info(dev, "stage 2: clock %s on, %lu Hz\n", t->clks[i].id,
			 clk_get_rate(t->clks[i].clk));
	}
	t->clks_on = true;
	if (stop_after < 3)
		return 0;

	audtest_trace(t, "clear bit 16 of SYSREG_AUD + 0x404");
	val = readl(t->sysreg + AUDTEST_SYSREG_CA32_CON1);
	writel(val & ~AUDTEST_SYSREG_AINACT,
	       t->sysreg + AUDTEST_SYSREG_CA32_CON1);
	dev_info(dev, "stage 3: SYSREG_AUD 0x404 was %#x, AINACT cleared\n",
		 val);

	err = audtest_pads_and_version(t);
	if (err)
		return err;

	if (stop_after < 5)
		return 0;

	if (read_sysmmu)
		audtest_sysmmu(t);

	for (i = 0; i < cycles; i++) {
		dev_info(dev, "cycle %u: switching the domain off\n", i + 1);
		clk_bulk_disable_unprepare(t->num_clks, t->clks);
		t->clks_on = false;
		pm_runtime_put_sync(dev);
		t->pm_on = false;
		audtest_pmu_status(t, "after the power-off");

		dev_info(dev, "cycle %u: switching the domain on\n", i + 1);
		err = pm_runtime_resume_and_get(dev);
		if (err) {
			dev_err(dev, "cycle %u: domain on failed: %d\n", i + 1,
				err);
			return err;
		}
		t->pm_on = true;
		err = clk_bulk_prepare_enable(t->num_clks, t->clks);
		if (err)
			return err;
		t->clks_on = true;
		audtest_pmu_status(t, "after the power-on");

		err = audtest_pads_and_version(t);
		if (err)
			return err;
	}

	return 0;
}

static int audtest_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct audtest *t;
	int err;

	t = devm_kzalloc(dev, sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->dev = dev;
	platform_set_drvdata(pdev, t);

	t->pmu = syscon_regmap_lookup_by_phandle(dev->of_node,
						 "samsung,pmu-syscon");
	if (IS_ERR(t->pmu))
		return dev_err_probe(dev, PTR_ERR(t->pmu), "no PMU\n");

	/* Mappings only, not requested: other drivers map these too */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sfr");
	if (!res)
		return dev_err_probe(dev, -EINVAL, "no sfr\n");
	t->sfr = devm_ioremap(dev, res->start, resource_size(res));
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sysreg");
	if (!res)
		return dev_err_probe(dev, -EINVAL, "no sysreg\n");
	t->sysreg = devm_ioremap(dev, res->start, resource_size(res));
	if (!t->sfr || !t->sysreg)
		return -ENOMEM;

	/* Not before stage 2: CMU_AUD may be disabled in the device tree */
	if (stop_after >= 2) {
		t->num_clks = devm_clk_bulk_get_all(dev, &t->clks);
		if (t->num_clks < 0)
			return dev_err_probe(dev, t->num_clks, "clocks\n");
	}

	devm_pm_runtime_enable(dev);

	err = audtest_run(t);
	if (err || !keep_on)
		audtest_release(t);
	if (err)
		return err;

	dev_info(dev, "done (stop_after=%u)%s\n", stop_after,
		 keep_on ? ": domain and clocks kept until removal" : "");

	return 0;
}

static void audtest_remove(struct platform_device *pdev)
{
	audtest_release(platform_get_drvdata(pdev));
}

static const struct of_device_id audtest_of_match[] = {
	{ .compatible = "samsung,exynos2200-abox" },
	{ }
};

static struct platform_driver audtest_driver = {
	.probe = audtest_probe,
	.remove = audtest_remove,
	.driver = {
		.name = "exynos2200-audtest",
		.of_match_table = audtest_of_match,
		.suppress_bind_attrs = true,
	},
};

/* Stage 0: the PMU only, before anything can switch the domain on */
static void __init audtest_stage0(void)
{
	struct device_node *np;
	struct regmap *pmu;
	unsigned int aud = 0, vts = 0, pad = 0;

	np = of_find_compatible_node(NULL, NULL, "samsung,exynos2200-abox");
	if (!np) {
		pr_err("exynos2200-audtest: no ABOX node\n");
		return;
	}
	pmu = syscon_regmap_lookup_by_phandle(np, "samsung,pmu-syscon");
	of_node_put(np);
	if (IS_ERR(pmu)) {
		pr_err("exynos2200-audtest: no PMU: %ld\n", PTR_ERR(pmu));
		return;
	}

	regmap_read(pmu, AUDTEST_PMU_AUD_STATUS, &aud);
	regmap_read(pmu, AUDTEST_PMU_VTS_STATUS, &vts);
	regmap_read(pmu, AUDTEST_PMU_ABOX_PAD_NORMAL, &pad);
	pr_info("exynos2200-audtest: stage 0: PMU AUD_STATUS %#x, VTS_STATUS %#x, ABOX_PAD_NORMAL %#x\n",
		aud, vts, pad);
}

static void __init audtest_vts(void)
{
	struct of_phandle_args spec = { };
	struct platform_device *pdev;
	struct device_node *np;
	struct regmap *pmu;
	unsigned int i, st = 0;
	int err;

	np = of_find_compatible_node(NULL, NULL, "samsung,exynos2200-vts-pd");
	if (!np || !of_device_is_available(np)) {
		pr_err("exynos2200-audtest: no VTS domain\n");
		of_node_put(np);
		return;
	}
	pmu = syscon_node_to_regmap(np->parent);
	if (IS_ERR(pmu)) {
		of_node_put(np);
		return;
	}

	pdev = platform_device_register_simple("exynos2200-audtest-vts", -1,
					       NULL, 0);
	if (IS_ERR(pdev)) {
		of_node_put(np);
		return;
	}

	spec.np = np;
	err = of_genpd_add_device(&spec, &pdev->dev);
	of_node_put(np);
	if (err) {
		pr_err("exynos2200-audtest: VTS domain: %d\n", err);
		platform_device_unregister(pdev);
		return;
	}
	pm_runtime_enable(&pdev->dev);

	for (i = 0; i < vts_cycles; i++) {
		err = pm_runtime_resume_and_get(&pdev->dev);
		regmap_read(pmu, AUDTEST_PMU_VTS_STATUS, &st);
		pr_info("exynos2200-audtest: VTS cycle %u: on (%d), VTS_STATUS %#x\n",
			i + 1, err, st);
		if (err)
			break;
		if (trace_delay_ms)
			msleep(trace_delay_ms);
		pm_runtime_put_sync(&pdev->dev);
		regmap_read(pmu, AUDTEST_PMU_VTS_STATUS, &st);
		pr_info("exynos2200-audtest: VTS cycle %u: released, VTS_STATUS %#x\n",
			i + 1, st);
		if (trace_delay_ms)
			msleep(trace_delay_ms);
	}

	/* Leave the domain on: removing the device does not switch it off */
	err = pm_runtime_resume_and_get(&pdev->dev);
	regmap_read(pmu, AUDTEST_PMU_VTS_STATUS, &st);
	pr_info("exynos2200-audtest: VTS left on (%d), VTS_STATUS %#x\n", err,
		st);
	pm_runtime_disable(&pdev->dev);
	pm_genpd_remove_device(&pdev->dev);
	platform_device_unregister(pdev);
}

static int __init audtest_init(void)
{
	audtest_stage0();

	if (vts_cycles)
		audtest_vts();

	if (!bind || stop_after < 1) {
		pr_info("exynos2200-audtest: not binding (load with bind=1 and stop_after >= 1)\n");
		return 0;
	}

	return platform_driver_register(&audtest_driver);
}
module_init(audtest_init);

static void __exit audtest_exit(void)
{
	if (bind && stop_after >= 1)
		platform_driver_unregister(&audtest_driver);
}
module_exit(audtest_exit);

MODULE_DESCRIPTION("Exynos 2200 audio power and clock bring-up test");
MODULE_LICENSE("GPL");
