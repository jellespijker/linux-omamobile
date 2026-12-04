// SPDX-License-Identifier: MIT
/*
 * Bring-up test for the Xclipse 920 (Exynos 2200) firmware load, without
 * amdgpu: takes the GPU node's platform device, powers it through runtime
 * PM (the pd_g3dcore genpd, when one is attached), copies the signed unified
 * image into the TMR, has the hypervisor verify it and the secure monitor
 * start the RLC, exactly as xclipse_fw.c does for amdgpu (it is the same
 * code: this file includes xclipse_fw.c).
 *
 * Nothing binds automatically: the module has no device table. On load it
 * looks up the node by compatible, sets the platform device's
 * driver_override and attaches itself, so the device must exist (node
 * status "okay", as in exynos2200-r0s-gpu.dtb) and be unbound.
 *
 * Stages (stop_after=N ends after stage N; default 0):
 *   0 resources  node, platform device, memory-region, image parsed
 *   1 copy       image into the TMR, read back (RAM only, no GPU access)
 *   2 power      pm_runtime_resume_and_get() on the GPU device
 *   3 id         first GPU register reads: GRBM_CHIP_REVISION, RLC, CP
 *   4 verify     HVC 0xc6000110 verify G3D_TMR + HVC 0xc6000111 stage-2
 *                (auth=smc: SMC 0x82000520(0x10000, base, size); auth=none)
 *   5 boot       SMC 0x82000520(0, 0, 0), poll BOOTLOAD_COMPLETE
 *
 * Example:
 *   modprobe xclipse_fwtest stop_after=3 trace=1
 *   modprobe -r xclipse_fwtest   (drops the power reference)
 *
 * Expected lines (dmesg), a stage at a time:
 *   0: "xclipse fw: TMR 0x000000008ff00000, 0xe0000 bytes"
 *      "xclipse fw: amdgpu/xclipse920_unified.bin 2.15.1, 901120 bytes, chip-rev field 0x600201, rlc 0x2e pfp 0x19 me 0x16 mec 0x19, CL 135533, RLC_G at 0 (0x4000 bytes)"
 *   1: "xclipse fw: image copied to the TMR and read back"
 *   2: "power: domain on (pm_domain attached)"
 *   3: "GRBM_CHIP_REVISION 0x...: MGFX0 EVT1..." (any value with byte 2 = 0x60)
 *   4: "xclipse fw: G3D_TMR verified", "xclipse fw: G3D_TMR stage-2 access allowed"
 *   5: "xclipse fw: SMC returned 0", "xclipse fw: RLC autoload complete ..."
 *   each stage: "stage N (<name>) done", at the end "stopped after stage N"
 * Failure lines:
 *   "has no platform device" / "is bound to <driver>": wrong dtb or busy
 *   "cannot load amdgpu/xclipse920_unified.bin": firmware not installed
 *   "it must be no-map" / "read-back ... differs": reserved-memory problem
 *   "no power domain attached": stage 2 does nothing, stages 3+ may hang
 *   GRBM_CHIP_REVISION 0x0 or 0xffffffff: GPU not powered or clocked
 *   "signature check failed: 0x..." / "stage-2 access request failed": M1 risk
 *   "SMC ... failed" / "RLC autoload timeout": RLC did not start
 */
#define XCLIPSE_FW_STANDALONE
#include "xclipse_fw.c"

#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#define XCLIPSE_FWTEST_NAME	"xclipse_fwtest"

enum xclipse_fwtest_stage {
	XCLIPSE_STAGE_RESOURCES,
	XCLIPSE_STAGE_COPY,
	XCLIPSE_STAGE_POWER,
	XCLIPSE_STAGE_ID,
	XCLIPSE_STAGE_VERIFY,
	XCLIPSE_STAGE_BOOT,
};

static const char * const xclipse_stage_names[] = {
	[XCLIPSE_STAGE_RESOURCES]	= "resources",
	[XCLIPSE_STAGE_COPY]		= "copy",
	[XCLIPSE_STAGE_POWER]		= "power",
	[XCLIPSE_STAGE_ID]		= "id",
	[XCLIPSE_STAGE_VERIFY]		= "verify",
	[XCLIPSE_STAGE_BOOT]		= "boot",
};

static char *compatible = "samsung,exynos2200-xclipse920";
module_param(compatible, charp, 0444);
MODULE_PARM_DESC(compatible, "GPU node to bind to (default samsung,exynos2200-xclipse920)");

static unsigned int stop_after = XCLIPSE_STAGE_RESOURCES;
module_param(stop_after, uint, 0444);
MODULE_PARM_DESC(stop_after,
		 "End after this stage: 0 resources (default), 1 copy to TMR, 2 power on, 3 first GPU register reads, 4 hypervisor verify, 5 SMC RLC start");

static bool trace;
module_param(trace, bool, 0644);
MODULE_PARM_DESC(trace, "Log every hardware step before doing it (bring-up)");

static unsigned int trace_delay_ms = 20;
module_param(trace_delay_ms, uint, 0644);
MODULE_PARM_DESC(trace_delay_ms, "Sleep after each trace line, in ms (default 20)");

static bool power = true;
module_param(power, bool, 0444);
MODULE_PARM_DESC(power, "Stage 2 takes a runtime PM reference on the GPU device (default true)");

static char *auth = "hvc";
module_param(auth, charp, 0444);
MODULE_PARM_DESC(auth, "Stage 4: hvc (stock: hypervisor verify + stage-2), smc (SMC 0x82000520 0x10000, vendor build without S2MPU), none");

static unsigned int smc_tries = 1;
module_param(smc_tries, uint, 0444);
MODULE_PARM_DESC(smc_tries, "Stage 5 attempts; above 1 adds the vendor's RSMU_HARD_RESETB_GC reset-hold between them (vendor: 10, default 1)");

static unsigned int timeout_us = 100000;
module_param(timeout_us, uint, 0444);
MODULE_PARM_DESC(timeout_us, "Stage 5 RLC autoload poll, in us (default 100000, amdgpu's usec_timeout)");

static unsigned int mmio_index;
module_param(mmio_index, uint, 0444);
MODULE_PARM_DESC(mmio_index, "reg entry of the GC window 0x16e00000 when there is no reg-names \"smn\" (default 0)");

struct xclipse_fwtest {
	struct device *dev;
	struct xclipse_fw_info info;
	void __iomem *mmio;
	phys_addr_t mmio_phys;
	bool powered;
};

static struct platform_device *xclipse_pdev;

static __printf(2, 3) void xclipse_trace(struct device *dev, const char *fmt, ...)
{
	struct va_format vaf;
	va_list args;

	if (!trace)
		return;

	va_start(args, fmt);
	vaf.fmt = fmt;
	vaf.va = &args;
	dev_info(dev, "trace: %pV\n", &vaf);
	va_end(args);

	if (trace_delay_ms)
		msleep(trace_delay_ms);
}

static bool xclipse_stage_done(struct device *dev, unsigned int stage)
{
	dev_info(dev, "stage %u (%s) done\n", stage, xclipse_stage_names[stage]);
	if (stage < stop_after)
		return false;
	dev_info(dev, "stopped after stage %u (%s)\n", stage,
		 xclipse_stage_names[stage]);
	return true;
}

/* sgpu amdgpu.h MGFX_* and AMDGPU_IS_MGFX*_EVT* */
static void xclipse_print_chip_rev(struct device *dev, u32 rev)
{
	u32 gen = (rev >> 24) & 0xff, mod = (rev >> 16) & 0xff;
	u32 evt = (rev >> 8) & 0xff, minor = rev & 0xff;
	const char *evt_name = "unknown EVT";

	if (mod != 0x60) {
		dev_warn(dev, "GRBM_CHIP_REVISION %#x: not an MGFX revision (byte 2 is not 0x60): GPU off or not clocked?\n",
			 rev);
		return;
	}
	if (evt == 1)
		evt_name = "EVT0";
	else if (evt == 2 && minor == 0)
		evt_name = "EVT1";
	else if (evt == 2 && minor == 1)
		evt_name = "EVT1.1";
	dev_info(dev, "GRBM_CHIP_REVISION %#x: MGFX%u %s (gen %u, evt %u, minor %u)\n",
		 rev, gen, evt_name, gen, evt, minor);
}

static int xclipse_fwtest_run(struct xclipse_fwtest *t)
{
	struct device *dev = t->dev;
	enum xclipse_fw_auth how;
	const struct firmware *fw;
	u32 rev;
	int r;

	if (!strcmp(auth, "hvc"))
		how = XCLIPSE_FW_AUTH_HVC;
	else if (!strcmp(auth, "smc"))
		how = XCLIPSE_FW_AUTH_SMC;
	else if (!strcmp(auth, "none"))
		how = XCLIPSE_FW_AUTH_NONE;
	else
		return dev_err_probe(dev, -EINVAL, "auth=%s: use hvc, smc or none\n", auth);

	/* Stage 0: resources, no hardware access */
	r = xclipse_fw_region(dev, &t->info);
	if (r)
		return r;
	r = request_firmware(&fw, XCLIPSE_FW_NAME, dev);
	if (r)
		return dev_err_probe(dev, r, "xclipse fw: cannot load %s (run r0s-gpu-fw-extract.sh)\n",
				     XCLIPSE_FW_NAME);
	r = xclipse_fw_parse(dev, fw, &t->info);
	if (r)
		goto out_fw;
	if (xclipse_stage_done(dev, XCLIPSE_STAGE_RESOURCES))
		goto out_fw;

	/* Stage 1: image into the TMR (reserved RAM, no GPU access) */
	xclipse_trace(dev, "about to map the TMR %pa write-combined and copy %zu bytes",
		      &t->info.base, fw->size);
	r = xclipse_fw_copy(dev, fw, &t->info);
	release_firmware(fw);
	fw = NULL;
	if (r)
		return r;
	if (xclipse_stage_done(dev, XCLIPSE_STAGE_COPY))
		return 0;

	/* Stage 2: power */
	if (power) {
		if (!dev->pm_domain)
			dev_warn(dev, "power: no power domain attached; runtime PM powers nothing\n");
		xclipse_trace(dev, "about to pm_runtime_resume_and_get() (pd_g3dcore on)");
		r = pm_runtime_resume_and_get(dev);
		if (r)
			return dev_err_probe(dev, r, "power: runtime resume failed\n");
		t->powered = true;
		dev_info(dev, "power: domain on (%s)\n",
			 dev->pm_domain ? "pm_domain attached" : "no pm_domain");
	} else {
		dev_info(dev, "power: skipped (power=0), assuming the GPU is powered\n");
	}
	if (xclipse_stage_done(dev, XCLIPSE_STAGE_POWER))
		return 0;

	/* Stage 3: first GPU register reads */
	xclipse_trace(dev, "about to read GRBM_CHIP_REVISION (%#llx, first GPU access)",
		      (u64)t->mmio_phys + XCLIPSE_GRBM_CHIP_REVISION);
	rev = readl(t->mmio + XCLIPSE_GRBM_CHIP_REVISION);
	xclipse_print_chip_rev(dev, rev);
	/*
	 * Only one image exists (no EVT variants are ever requested by the
	 * vendor driver), so the revision selects nothing; a mismatch with the
	 * image's chip-rev field (inferred meaning) is reported, not acted on.
	 */
	if (rev != t->info.chip_rev)
		dev_warn(dev, "GRBM_CHIP_REVISION %#x differs from the image's chip-rev field %#x\n",
			 rev, t->info.chip_rev);
	xclipse_trace(dev, "about to read RLC_RLCS_BOOTLOAD_STATUS and CP_STAT");
	dev_info(dev, "before boot: RLC_RLCS_BOOTLOAD_STATUS %#x CP_STAT %#x\n",
		 readl(t->mmio + XCLIPSE_RLC_RLCS_BOOTLOAD_STATUS),
		 readl(t->mmio + XCLIPSE_CP_STAT));
	if (xclipse_stage_done(dev, XCLIPSE_STAGE_ID))
		return 0;

	/* Stage 4: hand the TMR to the secure side */
	xclipse_trace(dev, "about to authenticate the TMR (auth=%s)", auth);
	r = xclipse_fw_authenticate(dev, &t->info, how);
	if (r)
		return r;
	if (xclipse_stage_done(dev, XCLIPSE_STAGE_VERIFY))
		return 0;

	/* Stage 5: secure monitor starts the RLC */
	xclipse_trace(dev, "about to SMC %#x(0, 0, 0) (RLC start), %u tries",
		      XCLIPSE_SMC_G3D, smc_tries);
	r = xclipse_fw_smc_boot(dev, t->mmio, t->mmio_phys, max(smc_tries, 1U),
				timeout_us);
	dev_info(dev, "after boot: RLC_RLCS_BOOTLOAD_STATUS %#x CP_STAT %#x GRBM_CHIP_REVISION %#x\n",
		 readl(t->mmio + XCLIPSE_RLC_RLCS_BOOTLOAD_STATUS),
		 readl(t->mmio + XCLIPSE_CP_STAT),
		 readl(t->mmio + XCLIPSE_GRBM_CHIP_REVISION));
	if (r)
		return r;
	xclipse_stage_done(dev, XCLIPSE_STAGE_BOOT);
	return 0;

out_fw:
	release_firmware(fw);
	return r;
}

static int xclipse_fwtest_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct xclipse_fwtest *t;
	struct resource *res;
	int r;

	t = devm_kzalloc(dev, sizeof(*t), GFP_KERNEL);
	if (!t)
		return -ENOMEM;
	t->dev = dev;

	/* WS-0 binding: reg-names "smn" (the GC window), else mmio_index */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "smn");
	if (!res)
		res = platform_get_resource(pdev, IORESOURCE_MEM, mmio_index);
	if (!res)
		return dev_err_probe(dev, -EINVAL, "no reg entry \"smn\" or %u\n", mmio_index);
	if (res->start != XCLIPSE_GC_MMIO_PHYS)
		return dev_err_probe(dev, -EINVAL, "reg entry %u is %pR, not the GC window %#x\n",
				     mmio_index, res, XCLIPSE_GC_MMIO_PHYS);
	t->mmio_phys = res->start;
	/* mapping only; nothing is accessed before stage 3 */
	t->mmio = devm_ioremap(dev, res->start, resource_size(res));
	if (!t->mmio)
		return -ENOMEM;

	platform_set_drvdata(pdev, t);
	pm_runtime_enable(dev);

	dev_info(dev, "%s: stop_after=%u power=%d auth=%s smc_tries=%u\n",
		 XCLIPSE_FWTEST_NAME, stop_after, power, auth, smc_tries);
	r = xclipse_fwtest_run(t);
	if (r) {
		dev_err(dev, "failed: %d\n", r);
		if (t->powered)
			pm_runtime_put_sync(dev);
		pm_runtime_disable(dev);
	}
	return r;
}

static void xclipse_fwtest_remove(struct platform_device *pdev)
{
	struct xclipse_fwtest *t = platform_get_drvdata(pdev);

	/*
	 * The TMR stays verified and open to the GPU: the vendor driver never
	 * releases it (HVC_FID_RELEASE_FW_STAGE2_AP is unused by sgpu).
	 */
	if (t->powered)
		pm_runtime_put_sync(&pdev->dev);
	pm_runtime_disable(&pdev->dev);
	dev_info(&pdev->dev, "%s: removed\n", XCLIPSE_FWTEST_NAME);
}

/* No of_match_table and no MODULE_DEVICE_TABLE: never bound automatically */
static struct platform_driver xclipse_fwtest_driver = {
	.probe = xclipse_fwtest_probe,
	.remove = xclipse_fwtest_remove,
	.driver = {
		.name = XCLIPSE_FWTEST_NAME,
	},
};

static int __init xclipse_fwtest_init(void)
{
	struct device_node *np;
	struct device *dev;
	int r;

	if (stop_after > XCLIPSE_STAGE_BOOT) {
		pr_err("%s: stop_after=%u, the last stage is %u\n",
		       XCLIPSE_FWTEST_NAME, stop_after, XCLIPSE_STAGE_BOOT);
		return -EINVAL;
	}

	np = of_find_compatible_node(NULL, NULL, compatible);
	if (!np) {
		pr_err("%s: no device tree node is compatible with \"%s\"\n",
		       XCLIPSE_FWTEST_NAME, compatible);
		return -ENODEV;
	}
	xclipse_pdev = of_find_device_by_node(np);
	if (!xclipse_pdev) {
		pr_err("%s: %pOF has no platform device (status disabled? boot exynos2200-r0s-gpu.dtb)\n",
		       XCLIPSE_FWTEST_NAME, np);
		of_node_put(np);
		return -ENODEV;
	}
	of_node_put(np);
	dev = &xclipse_pdev->dev;

	if (dev->driver) {
		dev_err(dev, "%s: is bound to %s; unbind it first\n",
			XCLIPSE_FWTEST_NAME, dev->driver->name);
		r = -EBUSY;
		goto err_put;
	}

	r = platform_driver_register(&xclipse_fwtest_driver);
	if (r)
		goto err_put;

	/* bind by name only to this device, and keep other drivers off it */
	r = device_set_driver_override(dev, XCLIPSE_FWTEST_NAME);
	if (r)
		goto err_unregister;
	r = device_driver_attach(&xclipse_fwtest_driver.driver, dev);
	if (r)
		goto err_override;
	return 0;

err_override:
	device_set_driver_override(dev, NULL);
err_unregister:
	platform_driver_unregister(&xclipse_fwtest_driver);
err_put:
	put_device(dev);
	xclipse_pdev = NULL;
	return r;
}
module_init(xclipse_fwtest_init);

static void __exit xclipse_fwtest_exit(void)
{
	platform_driver_unregister(&xclipse_fwtest_driver);
	if (xclipse_pdev) {
		device_set_driver_override(&xclipse_pdev->dev, NULL);
		put_device(&xclipse_pdev->dev);
	}
}
module_exit(xclipse_fwtest_exit);

MODULE_DESCRIPTION("Xclipse 920 firmware load bring-up test (no amdgpu)");
MODULE_LICENSE("Dual MIT/GPL");
MODULE_FIRMWARE(XCLIPSE_FW_NAME);
