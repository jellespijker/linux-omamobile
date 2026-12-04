// SPDX-License-Identifier: MIT
/*
 * amdgpu bus seam: register windows and IRQ for PCI and platform GPUs.
 * See amdgpu_bus.h for the rules.
 */

#include <linux/pci.h>
#include <linux/platform_device.h>

#include "amdgpu_bus.h"

static int amdgpu_bus_pci_bar(const struct amdgpu_device *adev,
			      enum amdgpu_bus_window win)
{
	switch (win) {
	case AMDGPU_BUS_WIN_MMIO:
		return adev->asic_type >= CHIP_BONAIRE ? 5 : 2;
	case AMDGPU_BUS_WIN_DOORBELL:
		return 2;
	case AMDGPU_BUS_WIN_VRAM:
		return 0;
	default:
		return -ENODEV;
	}
}

int amdgpu_bus_get_window(const struct amdgpu_device *adev,
			  enum amdgpu_bus_window win,
			  resource_size_t *start, resource_size_t *size)
{
	const struct resource *res;
	int bar;

	if (win < 0 || win >= AMDGPU_BUS_WIN_COUNT)
		return -EINVAL;

	if (amdgpu_bus_is_pci(adev)) {
		bar = amdgpu_bus_pci_bar(adev, win);
		if (bar < 0)
			return bar;
		*start = pci_resource_start(adev->pdev, bar);
		*size = pci_resource_len(adev->pdev, bar);
		return 0;
	}

	if (WARN_ON(!adev->plat))
		return -ENODEV;

	res = adev->plat->win[win];
	if (!res)
		return -ENODEV;

	*start = res->start;
	*size = resource_size(res);
	return 0;
}

int amdgpu_bus_irq(const struct amdgpu_device *adev)
{
	if (WARN_ON(!adev->plat))
		return -ENODEV;

	return adev->plat->irq;
}
