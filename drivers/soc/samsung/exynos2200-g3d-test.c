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
 *
 * When the vendor driver first touches the graphics core (M0 finding: a
 * read right after power-on hangs the bus). amdgpu_device_init() in sgpu's
 * amdgpu_device.c, platform branch: map the windows, then
 * vangogh_lite_gc_set_sysregs() (sysreg + 0x8 = 0x6, "MGCG clock setting
 * for POR", vangogh_lite_gc.c); amdgpu_device_ip_early_init(), whose
 * early_init callbacks (nv_common, gmc_v10_0, vangogh_lite_ih, gfx_v10_0)
 * touch no register; then amdgpu_device_fw_loading(), i.e.
 * gfx_v10_0_fw_init(): the firmware SMC 0x82000520 and only after it
 * returns 0 the first GC reads, CP_STAT and RLC_RLCS_BOOTLOAD_STATUS
 * (gfx_v10_0_wait_for_rlc_autoload_complete()). GRBM_CHIP_REVISION is read
 * later still, in nv_common_hw_init(). When the SMC fails, the driver holds
 * the core in reset by writing 0 to RSMU_HARD_RESETB_GC (GC window +
 * 0x40008, vangogh_lite_reg.h) through the secure monitor (SMC_CMD_REG,
 * SMC_REG_ID_SFR_W) and calls the SMC again, which must release it; a GPU
 * hard reset (vangogh_lite_gpu_hard_reset() in vangogh_lite_reg_init.c)
 * writes 0 and then 1 there the same way. So the core is not reachable
 * from the normal world between power-on and that SMC: it is in reset, or
 * its register security (RSMU) is set up by the secure firmware.
 *
 * The test therefore never reads the core unless one of the steps below has
 * made it reachable, each enabled by its own parameter:
 *  - mgcg: the sysreg write above (driver side, done before the SMC).
 *  - rsmu_read: read RSMU_HARD_RESETB_GC through the secure monitor
 *    (exynos_smc_readsfr() of include/soc/samsung/exynos-smc.h); the
 *    monitor refuses an address it does not allow, with an error.
 *  - rsmu_release: write 1 to RSMU_HARD_RESETB_GC through the secure
 *    monitor, the second half of vangogh_lite_gpu_hard_reset(), after
 *    SMC_SAFE_WAIT_US (1000 us).
 *  - gc_ready: the caller says the core was made reachable otherwise (the
 *    firmware SMC of WS-F's test, run before this module).
 *  - dump: read-only registers outside the core, in two levels (see
 *    g3d_test_dump()).
 *  - trace_delay_ms: every access is announced and delayed before it is
 *    made.
 */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/delay.h>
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

#define G3D_TEST_SYSREG_PA		0x16c00000
#define G3D_TEST_SYSREG_MGCG		0x8	/* vangogh_lite_gc_set_sysregs() */
#define G3D_TEST_SYSREG_MGCG_VAL	0x6
#define G3D_TEST_CMU_G3DCORE_PA		0x16c30000
#define G3D_TEST_CMU_G3DCORE_SIZE	0x3000

/* RSMU_HARD_RESETB_GC_OFFSET of vangogh_lite_reg.h */
#define G3D_TEST_RSMU_HARD_RESETB_PA	(G3D_TEST_SMN_PA + 0x40008)
/* include/soc/samsung/exynos-smc.h */
#define G3D_TEST_SMC_CMD_REG		((unsigned long)-101)
#define G3D_TEST_SMC_SFR_W(a)		((0x1UL << 30) | ((a) >> 2))
#define G3D_TEST_SMC_SFR_R(a)		((0x3UL << 30) | ((a) >> 2))
#define G3D_TEST_SMC_SAFE_WAIT_US	1000

#define G3D_TEST_PWRCTL_CTL1		0x0
#define G3D_TEST_PWRCTL_CTL2		0x4
#define G3D_TEST_PWRCTL_LOCK		0xc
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

static bool mgcg;
module_param(mgcg, bool, 0444);
MODULE_PARM_DESC(mgcg, "Write the vendor's MGCG value 0x6 to G3D sysreg + 0x8 after power-on");

static bool rsmu_read;
module_param(rsmu_read, bool, 0444);
MODULE_PARM_DESC(rsmu_read, "Read RSMU_HARD_RESETB_GC through the secure monitor");

static bool rsmu_release;
module_param(rsmu_release, bool, 0444);
MODULE_PARM_DESC(rsmu_release, "Write 1 to RSMU_HARD_RESETB_GC through the secure monitor, then allow the GC read");

static bool gc_ready;
module_param(gc_ready, bool, 0444);
MODULE_PARM_DESC(gc_ready, "The GC was made reachable before (firmware SMC): allow the GC read");

static unsigned int dump;
module_param(dump, uint, 0444);
MODULE_PARM_DESC(dump, "Read-only dump: 1 = only what the vendor reads after power-on, 2 = also registers the vendor never reads before the firmware SMC");

static unsigned int trace_delay_ms;
module_param(trace_delay_ms, uint, 0444);
MODULE_PARM_DESC(trace_delay_ms, "Log each register or SMC access before making it and wait this long (bring-up)");

static bool keep_on;
module_param(keep_on, bool, 0444);
MODULE_PARM_DESC(keep_on, "Keep the domain on until the module is removed");

struct g3d_test {
	struct device *dev;
	void __iomem *smn;
	void __iomem *pwrctl;
	void __iomem *sysreg;
	void __iomem *cmu;
	struct clk *clk;
	bool held;
	/* The GC may be read: released here, or gc_ready before the first */
	bool gc_ok;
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

/*
 * Every access of the test goes through these: with trace_delay_ms the line
 * naming the access is printed, and given time to leave the phone, before it
 * is made, so a hang is pinned on the last line.
 */
static void g3d_test_trace(struct g3d_test *t, const char *what,
			   phys_addr_t pa, const char *name)
{
	if (!trace_delay_ms)
		return;
	dev_info(t->dev, "about to %s %pa: %s\n", what, &pa, name);
	msleep(trace_delay_ms);
}

static u32 g3d_test_rd(struct g3d_test *t, void __iomem *base,
		       phys_addr_t base_pa, u32 off, const char *name)
{
	phys_addr_t pa = base_pa + off;
	u32 val;

	g3d_test_trace(t, "read", pa, name);
	val = readl(base + off);
	if (trace_delay_ms)
		dev_info(t->dev, "read %pa: %s = %#x\n", &pa, name, val);

	return val;
}

static void g3d_test_wr(struct g3d_test *t, void __iomem *base,
			phys_addr_t base_pa, u32 off, u32 val,
			const char *name)
{
	phys_addr_t pa = base_pa + off;

	g3d_test_trace(t, "write", pa, name);
	writel(val, base + off);
	if (trace_delay_ms)
		dev_info(t->dev, "wrote %pa: %s = %#x\n", &pa, name, val);
}

#define G3D_RD_PWRCTL(t, off, name)					\
	g3d_test_rd(t, (t)->pwrctl, G3D_TEST_PWRCTL_PA, off, name)
#define G3D_RD_SYSREG(t, off, name)					\
	g3d_test_rd(t, (t)->sysreg, G3D_TEST_SYSREG_PA, off, name)
#define G3D_RD_CMU(t, off, name)					\
	g3d_test_rd(t, (t)->cmu, G3D_TEST_CMU_G3DCORE_PA, off, name)

/*
 * dump=1: only registers the vendor kernel itself reads with the domain on
 * and before the firmware SMC, all in its power-on sequence
 * (g3dcore_on_evt1_1 of flexpmu_cal_local_s5e9925.h; the power domain makes
 * the same reads): BG3D_PWRCTL_CTL2 (COND_WRITE condition) and
 * BG3D_PWRCTL_STATUS (WAIT), and, read-modify-write, PLL_CON0_PLL_G3D and
 * G3D_HCHGEN_CLKMUX_CORE of CMU_G3DCORE.
 *
 * dump=2 adds registers the vendor never reads before the SMC, each of
 * which may hang: BG3D_PWRCTL CTL1 and LOCK (never read by sgpu, only
 * defined in vangogh_lite_reg.h), the G3D sysreg (only written, by
 * vangogh_lite_gc_set_sysregs()), and the other CMU_G3DCORE registers
 * (written by the ACPM firmware or saved at power-off only).
 */
static void g3d_test_dump(struct g3d_test *t, const char *when)
{
	static const struct {
		u32 off;
		const char *name;
	} cmu2[] = {
		{ 0x104, "PLL_CON1_PLL_G3D" },
		{ 0x10c, "PLL_CON3_PLL_G3D" },
		{ 0x600, "PLL_CON0_MUX_CLKCMU_G3D_SWITCH_USER" },
		{ 0x604, "PLL_CON1_MUX_CLKCMU_G3D_SWITCH_USER" },
		{ 0x1000, "CLK_CON_MUX_MUX_CLK_G3D_CORE" },
		{ 0x1004, "CLK_CON_MUX_MUX_CLK_G3D_DDD" },
		{ 0x1008, "CLK_CON_MUX_MUX_CLK_G3D_DELAYCHAIN" },
		{ 0x100c, "CLK_CON_MUX_MUX_CLK_G3D_DELAYMUX" },
		{ 0x1010, "CLK_CON_MUX_MUX_CLK_G3D_STRMUX" },
		{ 0x1014, "CLK_CON_MUX_MUX_CLK_G3D_PLL" },
		{ 0x2028, "CLK_CON_GAT_CLK_BLK_G3DCORE_UID_GPU_IPCLKPORT_PCLK" },
	};
	unsigned int i;
	u32 lock;

	if (!dump)
		return;

	dev_info(t->dev, "%s: dump level %u\n", when, dump);
	dev_info(t->dev, "%s: BG3D_PWRCTL_CTL2 %#x\n", when,
		 G3D_RD_PWRCTL(t, G3D_TEST_PWRCTL_CTL2, "BG3D_PWRCTL_CTL2"));
	dev_info(t->dev, "%s: BG3D_PWRCTL_STATUS %#x\n", when,
		 G3D_RD_PWRCTL(t, G3D_TEST_PWRCTL_STATUS, "BG3D_PWRCTL_STATUS"));
	dev_info(t->dev, "%s: PLL_CON0_PLL_G3D %#x\n", when,
		 G3D_RD_CMU(t, 0x100, "PLL_CON0_PLL_G3D"));
	dev_info(t->dev, "%s: G3D_HCHGEN_CLKMUX_CORE %#x\n", when,
		 G3D_RD_CMU(t, 0x860, "G3D_HCHGEN_CLKMUX_CORE"));

	if (dump < 2)
		return;

	dev_info(t->dev, "%s: BG3D_PWRCTL_CTL1 %#x\n", when,
		 G3D_RD_PWRCTL(t, G3D_TEST_PWRCTL_CTL1, "BG3D_PWRCTL_CTL1"));
	lock = G3D_RD_PWRCTL(t, G3D_TEST_PWRCTL_LOCK, "BG3D_PWRCTL_LOCK");
	dev_info(t->dev, "%s: BG3D_PWRCTL_LOCK %#x (GPU_RESET %u)\n", when,
		 lock, lock & 1);
	for (i = 0; i < 0x10; i += 4)
		dev_info(t->dev, "%s: G3D sysreg %#x = %#x\n", when, i,
			 G3D_RD_SYSREG(t, i, "G3D sysreg"));
	for (i = 0; i < ARRAY_SIZE(cmu2); i++)
		dev_info(t->dev, "%s: %s %#x\n", when, cmu2[i].name,
			 G3D_RD_CMU(t, cmu2[i].off, cmu2[i].name));
}

/* RSMU_HARD_RESETB_GC through the secure monitor, as sgpu does */
static long g3d_test_rsmu(struct g3d_test *t, bool write, u32 val)
{
	struct arm_smccc_res res;
	unsigned long id = write ?
		G3D_TEST_SMC_SFR_W(G3D_TEST_RSMU_HARD_RESETB_PA) :
		G3D_TEST_SMC_SFR_R(G3D_TEST_RSMU_HARD_RESETB_PA);

	dev_info(t->dev, "SMC %#lx (SFR %s %#x%s)\n", id,
		 write ? "write" : "read", G3D_TEST_RSMU_HARD_RESETB_PA,
		 write ? (val ? " = 1" : " = 0") : "");
	g3d_test_trace(t, write ? "SMC-write" : "SMC-read",
		       G3D_TEST_RSMU_HARD_RESETB_PA, "RSMU_HARD_RESETB_GC");
	arm_smccc_smc(G3D_TEST_SMC_CMD_REG, id, val, 0, 0, 0, 0, 0, &res);
	dev_info(t->dev, "SMC returned %#lx, value %#lx\n", res.a0, res.a2);

	return res.a0;
}

/* The vendor's steps between power-on and the first GC access, as asked */
static void g3d_test_prepare(struct g3d_test *t, const char *when)
{
	struct device *dev = t->dev;

	if (dump)
		g3d_test_dump(t, when);

	if (mgcg) {
		/* A plain write, as vangogh_lite_gc_set_sysregs(); no read */
		dev_info(dev, "%s: MGCG: writing %#x to sysreg + 0x8\n",
			 when, G3D_TEST_SYSREG_MGCG_VAL);
		g3d_test_wr(t, t->sysreg, G3D_TEST_SYSREG_PA,
			    G3D_TEST_SYSREG_MGCG, G3D_TEST_SYSREG_MGCG_VAL,
			    "G3D sysreg MGCG");
		if (dump >= 2)
			dev_info(dev, "%s: MGCG: sysreg + 0x8 now %#x\n", when,
				 G3D_RD_SYSREG(t, G3D_TEST_SYSREG_MGCG,
					       "G3D sysreg MGCG"));
	}

	if (rsmu_read)
		g3d_test_rsmu(t, false, 0);

	if (!rsmu_release)
		return;

	fsleep(G3D_TEST_SMC_SAFE_WAIT_US);
	if (g3d_test_rsmu(t, true, 1)) {
		dev_err(dev, "%s: the secure monitor refused the reset release\n",
			when);
		return;
	}
	fsleep(G3D_TEST_SMC_SAFE_WAIT_US);
	t->gc_ok = true;

	if (rsmu_read)
		g3d_test_rsmu(t, false, 0);
	if (dump)
		g3d_test_dump(t, "after the reset release");
}

static void g3d_test_read(struct g3d_test *t, const char *when)
{
	u32 pwr, rev;

	pwr = G3D_RD_PWRCTL(t, G3D_TEST_PWRCTL_STATUS, "BG3D_PWRCTL_STATUS");
	dev_info(t->dev, "%s: BG3D_PWRCTL_STATUS %#x (on %u, GPU_READY %u)\n",
		 when, pwr, !!(pwr & G3D_TEST_PWRCTL_ON),
		 !!(pwr & G3D_TEST_PWRCTL_GPU_READY));

	if (!read_id)
		return;

	if (!t->gc_ok) {
		dev_info(t->dev, "%s: GC not read: the vendor reaches it only after the firmware SMC (set rsmu_release or gc_ready)\n",
			 when);
		return;
	}

	if (!(pwr & G3D_TEST_PWRCTL_ON)) {
		dev_err(t->dev, "%s: the GPU's power controller is not on; GC not read\n",
			when);
		return;
	}

	rev = g3d_test_rd(t, t->smn, G3D_TEST_SMN_PA,
			  G3D_TEST_GRBM_CHIP_REVISION, "GRBM_CHIP_REVISION");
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
	t->sysreg = g3d_test_map(pdev, G3D_TEST_SYSREG_PA, 0x10);
	if (!t->smn || !t->pwrctl || !t->sysreg)
		return dev_err_probe(dev, -ENODEV,
				     "node lacks the windows at %#x, %#x and %#x\n",
				     G3D_TEST_SMN_PA, G3D_TEST_PWRCTL_PA,
				     G3D_TEST_SYSREG_PA);

	/* Not a window of the node: the power domain's own CMU syscon */
	if (dump) {
		t->cmu = devm_ioremap(dev, G3D_TEST_CMU_G3DCORE_PA,
				      G3D_TEST_CMU_G3DCORE_SIZE);
		if (!t->cmu)
			return -ENOMEM;
	}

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

	t->gc_ok = gc_ready;
	g3d_test_prepare(t, "probe");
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
		/* A new power-on: the core is unreachable again */
		t->gc_ok = false;
		ret = g3d_test_get(t, when);
		if (ret)
			return ret;
		g3d_test_prepare(t, when);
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
