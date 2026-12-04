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
	 * TODO(WS-C): CHIP_XCLIPSE920 (plus whatever flag bits WS-C decides;
	 * sgpu's DT "flags" = 0x1e carries no AMD_IS_APU) once
	 * amd_asic_type.h and the asic table know the chip. Until then probe
	 * stops after power-on.
	 */
	.asic_flags = AMDGPU_PLATFORM_ASIC_UNSUPPORTED,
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

	plat = devm_kzalloc(dev, sizeof(*plat), GFP_KERNEL);
	if (!plat)
		return -ENOMEM;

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
	 * reference for as long as the driver is bound: amdgpu has no runtime
	 * PM mode for this chip yet (TODO(WS-D): idle power-off).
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
		/* TODO(WS-C): remove once desc->asic_flags names the chip */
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

	return amdgpu_drv_probe_common(adev, desc->asic_flags);
}

static void amdgpu_platform_remove(struct platform_device *pdev)
{
	struct drm_device *ddev = platform_get_drvdata(pdev);

	/* Power is dropped by devres after the drm device is released */
	amdgpu_drv_remove_common(drm_to_adev(ddev));
}

static void amdgpu_platform_shutdown(struct platform_device *pdev)
{
	struct drm_device *ddev = platform_get_drvdata(pdev);

	if (ddev)
		amdgpu_drv_shutdown_common(drm_to_adev(ddev));
}

static struct platform_driver amdgpu_platform_driver = {
	.probe = amdgpu_platform_probe,
	.remove = amdgpu_platform_remove,
	.shutdown = amdgpu_platform_shutdown,
	.driver = {
		.name = "amdgpu-platform",
		.of_match_table = amdgpu_platform_of_match,
		/* TODO(WS-D): system sleep and runtime PM callbacks */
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
