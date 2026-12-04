// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 2200 (Galaxy S22) GPU bring-up test, without the GPU driver: power
 * the GPU's domain on through runtime PM, read one identification register
 * of the graphics core, optionally set the GPU clock and switch the domain
 * off and on again.
 *
 * It binds to the GPU's node only when loaded with bind=1 and has no device
 * table, so it is never loaded by itself. It must not be loaded while the
 * GPU driver is.
 *
 * Registers, all read only:
 *  - GRBM_CHIP_REVISION, GC register 0x0dc1 of segment 0 (gc_10_4_0_offset.h
 *    of the vendor kernel's sgpu), GC segment 0 at dword 0x1260
 *    (GC_BASE in vangogh_lite_ip_offset.h): byte 0x8084 of the stock sgpu
 *    node's first window, "gpu_smntarg" at 0x16e00000. The vendor driver
 *    reads it first of all GC registers, in nv_common_early_init()
 *    (amdgpu_get_grbm_chip_rev() in sgpu's nv.c, through
 *    nbio_v2_3_get_chip_revision()); its fields are in sgpu's amdgpu.h
 *    (MGFX_GEN, MGFX_MOD, MGFX_EVT, MGFX_MINOR): an Exynos 2200 GPU is
 *    model 0x60, generation 0 (MGFX0), and EVT1.1 is EVT 2, minor 1.
 *  - BG3D_PWRCTL_STATUS, 0x8 of the "gpu_pm" window at 0x16cd0000
 *    (vangogh_lite_reg.h): bit 1 is what the power-on sequence waits for,
 *    bit 31 GPU_READY.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/units.h>

#define G3D_TEST_SMN_PA			0x16e00000
#define G3D_TEST_PWRCTL_PA		0x16cd0000

#define G3D_TEST_GC_SEG0		0x1260
#define G3D_TEST_GRBM_CHIP_REVISION	((G3D_TEST_GC_SEG0 + 0x0dc1) * 4)

#define G3D_TEST_PWRCTL_STATUS		0x8
#define G3D_TEST_PWRCTL_ON		BIT(1)
#define G3D_TEST_PWRCTL_GPU_READY	BIT(31)

static bool bind;
module_param(bind, bool, 0444);
MODULE_PARM_DESC(bind, "Bind to the GPU node (default: do nothing)");

static bool read_id = true;
module_param(read_id, bool, 0444);
MODULE_PARM_DESC(read_id, "Read GRBM_CHIP_REVISION once the domain is on (default: yes)");

static unsigned int rate_khz;
module_param(rate_khz, uint, 0444);
MODULE_PARM_DESC(rate_khz, "Ask for this GPU clock rate after power-on, in kHz (0: leave it)");

static unsigned int cycles;
module_param(cycles, uint, 0444);
MODULE_PARM_DESC(cycles, "Switch the domain off and on this many times (needs exynos_pm_domains.g3d_off_allowed=1)");

static bool keep_on;
module_param(keep_on, bool, 0444);
MODULE_PARM_DESC(keep_on, "Keep the domain on until the module is removed");

struct g3d_test {
	struct device *dev;
	void __iomem *smn;
	void __iomem *pwrctl;
	struct clk *clk;
	bool held;
};

/* The window of the node that holds @pa, mapped without claiming it */
static void __iomem *g3d_test_map(struct platform_device *pdev,
				  phys_addr_t pa, resource_size_t size)
{
	unsigned int i;

	for (i = 0; i < pdev->num_resources; i++) {
		struct resource *r = &pdev->resource[i];

		if (resource_type(r) == IORESOURCE_MEM && r->start <= pa &&
		    pa + size - 1 <= r->end)
			return devm_ioremap(&pdev->dev, pa, size);
	}

	return NULL;
}

static void g3d_test_read(struct g3d_test *t, const char *when)
{
	u32 pwr, rev;

	pwr = readl(t->pwrctl + G3D_TEST_PWRCTL_STATUS);
	dev_info(t->dev, "%s: BG3D_PWRCTL_STATUS %#x (on %u, GPU_READY %u)\n",
		 when, pwr, !!(pwr & G3D_TEST_PWRCTL_ON),
		 !!(pwr & G3D_TEST_PWRCTL_GPU_READY));

	if (!read_id)
		return;

	if (!(pwr & G3D_TEST_PWRCTL_ON)) {
		dev_err(t->dev, "%s: the GPU's power controller is not on; GC not read\n",
			when);
		return;
	}

	rev = readl(t->smn + G3D_TEST_GRBM_CHIP_REVISION);
	dev_info(t->dev, "%s: GRBM_CHIP_REVISION %#010x: generation %lu, model %#lx, EVT %lu, minor %lu%s\n",
		 when, rev, FIELD_GET(GENMASK(31, 24), rev),
		 FIELD_GET(GENMASK(23, 16), rev), FIELD_GET(GENMASK(15, 8), rev),
		 FIELD_GET(GENMASK(7, 0), rev),
		 FIELD_GET(GENMASK(23, 16), rev) == 0x60 ? "" :
		 " (not an Xclipse model 0x60)");
}

static int g3d_test_get(struct g3d_test *t, const char *when)
{
	int ret = pm_runtime_resume_and_get(t->dev);

	if (ret)
		dev_err(t->dev, "%s: power-on failed: %d\n", when, ret);
	else
		t->held = true;

	return ret;
}

static void g3d_test_put(struct g3d_test *t, const char *when)
{
	int ret;

	if (!t->held)
		return;

	t->held = false;
	ret = pm_runtime_put_sync(t->dev);
	dev_info(t->dev, "%s: released (%d); the domain logs whether it went off\n",
		 when, ret);
}

static int g3d_test_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct g3d_test *t;
	unsigned int i;
	int ret;

	t = devm_kzalloc(dev, sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->dev = dev;
	platform_set_drvdata(pdev, t);

	t->smn = g3d_test_map(pdev, G3D_TEST_SMN_PA,
			      G3D_TEST_GRBM_CHIP_REVISION + 4);
	t->pwrctl = g3d_test_map(pdev, G3D_TEST_PWRCTL_PA, 0x10);
	if (!t->smn || !t->pwrctl)
		return dev_err_probe(dev, -ENODEV,
				     "node lacks the windows at %#x and %#x\n",
				     G3D_TEST_SMN_PA, G3D_TEST_PWRCTL_PA);

	t->clk = devm_clk_get_optional(dev, NULL);
	if (IS_ERR(t->clk))
		return dev_err_probe(dev, PTR_ERR(t->clk), "no GPU clock\n");

	/* The platform bus already switched the domain on to probe us */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = g3d_test_get(t, "probe");
	if (ret)
		return ret;

	g3d_test_read(t, "probe");

	if (t->clk) {
		dev_info(dev, "GPU clock %lu kHz\n",
			 clk_get_rate(t->clk) / HZ_PER_KHZ);
		if (rate_khz) {
			ret = clk_set_rate(t->clk,
					   (unsigned long)rate_khz * HZ_PER_KHZ);
			dev_info(dev, "asked for %u kHz: %d, now %lu kHz\n",
				 rate_khz, ret,
				 clk_get_rate(t->clk) / HZ_PER_KHZ);
			g3d_test_read(t, "after the rate");
		}
	}

	for (i = 0; i < cycles; i++) {
		char when[16];

		snprintf(when, sizeof(when), "cycle %u", i + 1);
		g3d_test_put(t, when);
		ret = g3d_test_get(t, when);
		if (ret)
			return ret;
		g3d_test_read(t, when);
	}

	if (!keep_on)
		g3d_test_put(t, "done");

	dev_info(dev, "done%s\n", keep_on ? ", domain held until removal" : "");
	return 0;
}

static void g3d_test_remove(struct platform_device *pdev)
{
	g3d_test_put(platform_get_drvdata(pdev), "remove");
}

/* No MODULE_DEVICE_TABLE: never loaded automatically */
static const struct of_device_id g3d_test_of_match[] = {
	{ .compatible = "samsung,exynos2200-xclipse920" },
	{ }
};

static struct platform_driver g3d_test_driver = {
	.probe = g3d_test_probe,
	.remove = g3d_test_remove,
	.driver = {
		.name = "exynos2200-g3d-test",
		.of_match_table = g3d_test_of_match,
		.suppress_bind_attrs = true,
	},
};

static int __init g3d_test_init(void)
{
	if (!bind) {
		pr_info("exynos2200-g3d-test: not binding (load with bind=1)\n");
		return 0;
	}

	return platform_driver_register(&g3d_test_driver);
}
module_init(g3d_test_init);

static void __exit g3d_test_exit(void)
{
	if (bind)
		platform_driver_unregister(&g3d_test_driver);
}
module_exit(g3d_test_exit);

MODULE_DESCRIPTION("Exynos 2200 GPU power and clock bring-up test");
MODULE_LICENSE("GPL");
