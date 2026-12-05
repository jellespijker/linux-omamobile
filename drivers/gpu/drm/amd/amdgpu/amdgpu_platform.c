// SPDX-License-Identifier: MIT
/*
 * amdgpu on a platform bus: GPUs described by the device tree instead of
 * found on PCI, starting with the Samsung Exynos 2200's Xclipse 920 (r0s).
 *
 * The probe does only what PCI enumeration does for a PCI GPU: find the
 * register windows and the IRQ, power the device, and hand over to the
 * shared amdgpu_drv_probe_common(). adev->pdev stays NULL; adev->plat
 * carries the windows (see amdgpu_bus.h).
 *
 * The register window names are those of the S1 binding draft
 * (device/r0s/gpu/HW.md, "New node"): smn, doorbell, debug, pm, sysreg, in
 * the stock node's order. The vendor driver (Samsung sgpu,
 * drivers/gpu/drm/samsung/sgpu/amdgpu_device.c) takes them by index: 0
 * registers, 1 doorbells, 3 PMU, 4 sysreg; a node without reg-names is
 * read in that order. Index 2 ("debug") is not mapped by sgpu.
 */

#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include <drm/drm_drv.h>

#include "amdgpu.h"
#include "amdgpu_bus.h"
#include "xclipse.h"

static const struct {
	const char *name;
	bool required;
} amdgpu_platform_windows[AMDGPU_BUS_WIN_COUNT] = {
	[AMDGPU_BUS_WIN_MMIO]		= { "smn", true },
	[AMDGPU_BUS_WIN_DOORBELL]	= { "doorbell", true },
	[AMDGPU_BUS_WIN_VRAM]		= { NULL, false },	/* no VRAM aperture */
	[AMDGPU_BUS_WIN_DEBUG]		= { "debug", false },
	[AMDGPU_BUS_WIN_PM]		= { "pm", false },
	[AMDGPU_BUS_WIN_SYSREG]		= { "sysreg", false },
};

/* sgpu's index order, for a node without reg-names */
static const int amdgpu_platform_window_index[AMDGPU_BUS_WIN_COUNT] = {
	[AMDGPU_BUS_WIN_MMIO]		= 0,
	[AMDGPU_BUS_WIN_DOORBELL]	= 1,
	[AMDGPU_BUS_WIN_VRAM]		= -1,
	[AMDGPU_BUS_WIN_DEBUG]		= 2,
	[AMDGPU_BUS_WIN_PM]		= 3,
	[AMDGPU_BUS_WIN_SYSREG]		= 4,
};

/*
 * Exynos 2200 Xclipse 920. The device ID is the one the vendor driver
 * reports to user space (sgpu amdgpu_drv.c, sgpu_kms_probe(): 0x73A0 for
 * CHIP_VANGOGH_LITE); the vendor ID is Samsung's, so that amdgpu's
 * PCI-ID quirks for AMD parts (0x1002:0x73A0 is a Sienna Cichlid ID) never
 * match. sgpu reports no PCI revision, hence 0.
 */
static const struct amdgpu_platform_desc amdgpu_xclipse920_desc = {
	.name = "xclipse920",
	/*
	 * No flag bits: sgpu's DT "flags" = 0x1e carries no AMD_IS_APU, and
	 * user space must not see FUSION (UAPI.md S3.1). The chip code is in
	 * xclipse.c and behind amdgpu_is_xclipse().
	 */
	.asic_flags = CHIP_XCLIPSE920,
	.vendor = PCI_VENDOR_ID_SAMSUNG,
	.device = 0x73a0,
	.subsystem_vendor = PCI_VENDOR_ID_SAMSUNG,
	.subsystem_device = 0x73a0,
	.revision = 0,
};

static const struct of_device_id amdgpu_platform_of_match[] = {
	{ .compatible = "samsung,exynos2200-xclipse920", .data = &amdgpu_xclipse920_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, amdgpu_platform_of_match);

static int amdgpu_platform_get_windows(struct platform_device *pdev,
				       struct amdgpu_bus_platform *plat)
{
	bool by_name = of_property_present(pdev->dev.of_node, "reg-names");
	struct resource *res;
	int i;

	for (i = 0; i < AMDGPU_BUS_WIN_COUNT; i++) {
		const char *name = amdgpu_platform_windows[i].name;

		if (!name)
			continue;

		if (by_name)
			res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
		else
			res = platform_get_resource(pdev, IORESOURCE_MEM,
						    amdgpu_platform_window_index[i]);
		if (!res) {
			if (amdgpu_platform_windows[i].required)
				return dev_err_probe(&pdev->dev, -ENODEV,
						     "no \"%s\" register window\n", name);
			continue;
		}

		plat->win[i] = res;
		dev_dbg(&pdev->dev, "%s window %pR\n", name, res);
	}

	return 0;
}

static void amdgpu_platform_plat_release(struct device *dev, void *res)
{
}

/*
 * The bus data of a bound device, or NULL. It is released after the power
 * reference (registered before it), so it is valid in every runtime PM
 * callback; plat->adev only while plat->runpm is set.
 */
static struct amdgpu_bus_platform *amdgpu_platform_of(struct device *dev)
{
	return devres_find(dev, amdgpu_platform_plat_release, NULL, NULL);
}

static void amdgpu_platform_runpm_start(struct amdgpu_device *adev);

static void amdgpu_platform_pm_put(void *data)
{
	pm_runtime_put_sync(data);
}

static int amdgpu_platform_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct amdgpu_platform_desc *desc;
	struct amdgpu_bus_platform *plat;
	struct amdgpu_device *adev;
	struct drm_device *ddev;
	int ret;

	desc = of_device_get_match_data(dev);
	if (!desc)
		return -ENODEV;

	/*
	 * A devres of its own, so the runtime PM callbacks find it without
	 * the drvdata, which points at a drm device that may already be gone
	 * when devres drops the power reference (see amdgpu_platform_of()).
	 */
	plat = devres_alloc(amdgpu_platform_plat_release, sizeof(*plat),
			    GFP_KERNEL);
	if (!plat)
		return -ENOMEM;
	devres_add(dev, plat);

	plat->pdev = pdev;
	plat->desc = desc;

	ret = amdgpu_platform_get_windows(pdev, plat);
	if (ret)
		return ret;

	plat->irq = platform_get_irq(pdev, 0);
	if (plat->irq < 0)
		return plat->irq;

	/*
	 * The power domain (pd_g3dcore) and its SMC sequence are the genpd
	 * driver's business; the GPU only asks for power (SPEC S2). Hold a
	 * reference for as long as the driver is bound, unless the chip
	 * supports runtime PM and it is asked for: then the reference is
	 * dropped once probe has finished (amdgpu_platform_runpm_start()).
	 */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return dev_err_probe(dev, ret, "cannot power the GPU on\n");

	/*
	 * Registered before the drm device is allocated, so devres drops
	 * power only after the drm device's last reference (and
	 * amdgpu_device_fini_sw()) is gone.
	 */
	ret = devm_add_action_or_reset(dev, amdgpu_platform_pm_put, dev);
	if (ret)
		return ret;

	if (desc->asic_flags == AMDGPU_PLATFORM_ASIC_UNSUPPORTED) {
		/* a platform GPU amdgpu has no chip support for stops here */
		dev_err(dev, "%s: amdgpu has no chip support for it yet, stopping after power-on\n",
			desc->name);
		return -ENODEV;
	}

	adev = amdgpu_drv_alloc(dev);
	if (IS_ERR(adev))
		return PTR_ERR(adev);

	adev->plat = plat;
	ddev = adev_to_drm(adev);

	/* No display engine on a platform GPU so far: no atomic modesetting. */
	if (!amdgpu_virtual_display)
		ddev->driver_features &= ~DRIVER_ATOMIC;

	platform_set_drvdata(pdev, ddev);

	ret = amdgpu_drv_probe_common(adev, desc->asic_flags);
	if (ret)
		return ret;

	amdgpu_platform_runpm_start(adev);
	return 0;
}

/*
 * Runtime PM, Samsung Xclipse 920 only and opt-in (amdgpu.xclipse_runpm;
 * amdgpu_xclipse_pm.c). The probe's power reference is dropped with
 * autosuspend; amdgpu's ioctls, file opens and every emitted fence take
 * their own references (amdgpu_drm_ioctl(), amdgpu_fence_emit()).
 */
static void amdgpu_platform_runpm_start(struct amdgpu_device *adev)
{
	struct device *dev = adev->dev;

	if (!amdgpu_is_xclipse(adev) || !xclipse_pm_runtime_wanted(adev))
		return;

	adev->plat->adev = adev;
	adev->plat->runpm = true;
	pm_runtime_set_autosuspend_delay(dev, xclipse_pm_runtime_delay_ms());
	pm_runtime_use_autosuspend(dev);
	pm_runtime_mark_last_busy(dev);
	pm_runtime_put_autosuspend(dev);
	dev_info(dev, "runtime PM on: suspend after %u ms idle\n",
		 xclipse_pm_runtime_delay_ms());
}

/* Take the probe's reference back, powering the GPU for teardown */
static void amdgpu_platform_runpm_stop(struct amdgpu_device *adev)
{
	struct device *dev = adev->dev;

	if (!adev->plat->runpm)
		return;

	pm_runtime_get_sync(dev);
	pm_runtime_dont_use_autosuspend(dev);
}

static int amdgpu_platform_runtime_suspend(struct device *dev)
{
	struct amdgpu_bus_platform *plat = amdgpu_platform_of(dev);

	/* before probe has finished, or after remove: power only */
	if (!plat || !plat->runpm)
		return 0;

	return xclipse_pm_runtime_suspend(plat->adev);
}

static int amdgpu_platform_runtime_resume(struct device *dev)
{
	struct amdgpu_bus_platform *plat = amdgpu_platform_of(dev);

	if (!plat || !plat->runpm)
		return 0;

	return xclipse_pm_runtime_resume(plat->adev);
}

/*
 * System sleep: suspend-to-idle with the GPU's domain kept on (Xclipse 920,
 * xclipse_pm_system_suspend()). The GPU is quiesced, not suspended. A GPU
 * runtime PM has already suspended stays so; its next job resumes it.
 */
static struct amdgpu_device *amdgpu_platform_sleep_adev(struct device *dev)
{
	struct drm_device *ddev = dev_get_drvdata(dev);
	struct amdgpu_device *adev;

	if (!ddev || pm_runtime_status_suspended(dev))
		return NULL;
	adev = drm_to_adev(ddev);
	return amdgpu_is_xclipse(adev) ? adev : NULL;
}

static int amdgpu_platform_suspend(struct device *dev)
{
	struct amdgpu_device *adev = amdgpu_platform_sleep_adev(dev);

	return adev ? xclipse_pm_system_suspend(adev) : 0;
}

static int amdgpu_platform_resume(struct device *dev)
{
	struct drm_device *ddev = dev_get_drvdata(dev);
	struct amdgpu_device *adev;

	if (!ddev)
		return 0;
	adev = drm_to_adev(ddev);
	/* a no-op unless the suspend above parked the clock */
	return amdgpu_is_xclipse(adev) ? xclipse_pm_system_resume(adev) : 0;
}

static const struct dev_pm_ops amdgpu_platform_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(amdgpu_platform_suspend, amdgpu_platform_resume)
	RUNTIME_PM_OPS(amdgpu_platform_runtime_suspend,
		       amdgpu_platform_runtime_resume, NULL)
};

static void amdgpu_platform_remove(struct platform_device *pdev)
{
	struct drm_device *ddev = platform_get_drvdata(pdev);
	struct amdgpu_device *adev = drm_to_adev(ddev);

	amdgpu_platform_runpm_stop(adev);
	/* Power is dropped by devres after the drm device is released */
	amdgpu_drv_remove_common(adev);
	adev->plat->runpm = false;
	adev->plat->adev = NULL;
}

static void amdgpu_platform_shutdown(struct platform_device *pdev)
{
	struct drm_device *ddev = platform_get_drvdata(pdev);
	struct amdgpu_device *adev;

	if (!ddev)
		return;

	adev = drm_to_adev(ddev);
	/* the hardware is touched below: it must be powered */
	if (adev->plat->runpm)
		pm_runtime_get_sync(&pdev->dev);
	amdgpu_drv_shutdown_common(adev);
}

static struct platform_driver amdgpu_platform_driver = {
	.probe = amdgpu_platform_probe,
	.remove = amdgpu_platform_remove,
	.shutdown = amdgpu_platform_shutdown,
	.driver = {
		.name = "amdgpu-platform",
		.of_match_table = amdgpu_platform_of_match,
		.pm = pm_ptr(&amdgpu_platform_pm_ops),
	},
};

int amdgpu_platform_register(void)
{
	return platform_driver_register(&amdgpu_platform_driver);
}

void amdgpu_platform_unregister(void)
{
	platform_driver_unregister(&amdgpu_platform_driver);
}
