/* SPDX-License-Identifier: MIT */
/*
 * amdgpu bus seam: what the driver needs from the bus a GPU sits on.
 *
 * amdgpu was written for PCI and reaches into struct pci_dev directly
 * (adev->pdev). A GPU that is a platform device described by the device tree
 * (the Samsung Exynos 2200's Xclipse 920) has no pci_dev: adev->pdev stays
 * NULL and adev->plat describes the device instead. This header is the one
 * place that knows both shapes.
 *
 * Rules for code in drivers/gpu/drm/amd/amdgpu:
 *
 * - Code a platform device reaches (device init and fini, IRQ setup, register
 *   and doorbell mapping, GART/TTM/VM DMA mappings, AMDGPU_INFO and the other
 *   ioctls, debugfs, coredump, the IP blocks of a platform chip) must not
 *   dereference adev->pdev. It uses the helpers below:
 *     adev->pdev->device / ->revision / ->vendor / ->subsystem_*
 *         -> amdgpu_bus_device_id() and friends
 *     pci_resource_start/len(adev->pdev, BAR)
 *         -> amdgpu_bus_get_window()
 *     &adev->pdev->dev (DMA mapping, dev_* printing)
 *         -> amdgpu_bus_dma_dev() (always adev->dev)
 *     pci_name(adev->pdev) -> amdgpu_bus_name()
 *     pci_dev_id(adev->pdev) -> amdgpu_bus_dev_id()
 *     IRQ number -> amdgpu_bus_irq() (platform only; PCI allocates vectors)
 *
 * - PCI-only features stay as they are but behind amdgpu_bus_is_pci():
 *   AER and pci_error_handlers, ASPM, PCIe link speed/width and gen masks,
 *   BACO/BOCO/PX runtime PM, SR-IOV, resizable BAR, VGA arbitration and
 *   vga_switcheroo, PCI config space save/restore, PCI resets, P2P DMA,
 *   ACPI ATIF/ATCS, the VBIOS (there is none on a platform device), XGMI.
 *   A guarded function either returns early with the "not supported" value
 *   its callers already handle or is never reached on a platform device;
 *   the guard comment says which.
 *
 * - Chip code (nv.c, gmc_v10_0.c, gfx_v10_0.c, navi10_ih.c, ...) converts its
 *   own adev->pdev users with these helpers; it never tests adev->plat.
 *
 * adev->pdev != NULL is the definition of "on PCI". Nothing may set adev->pdev
 * for a platform device, and amdgpu_bus_is_pci() is the only test for it.
 */
#ifndef __AMDGPU_BUS_H__
#define __AMDGPU_BUS_H__

#include <linux/ioport.h>
#include <linux/pci.h>
#include <linux/types.h>

#include "amdgpu.h"

struct platform_device;

/*
 * Register windows. On PCI they are BARs; on a platform device they are the
 * named "reg" entries of its device tree node (reg-names in parentheses,
 * following the stock sgpu node; amdgpu_platform.c falls back to sgpu's
 * index order when the node has no reg-names).
 */
enum amdgpu_bus_window {
	/* GPU registers: PCI BAR 5 (BAR 2 before CIK); ("smn"), index 0 */
	AMDGPU_BUS_WIN_MMIO,
	AMDGPU_BUS_WIN_DOORBELL,	/* doorbells: PCI BAR 2; ("doorbell"), index 1 */
	AMDGPU_BUS_WIN_VRAM,		/* CPU-visible VRAM: PCI BAR 0; none on a platform device */
	AMDGPU_BUS_WIN_DEBUG,		/* platform only: ("debug"), index 2 */
	AMDGPU_BUS_WIN_PM,		/* platform only: GPU PMU block ("pm"), index 3 */
	AMDGPU_BUS_WIN_SYSREG,		/* platform only: G3D sysreg ("sysreg"), index 4 */
	AMDGPU_BUS_WIN_COUNT,
};

/*
 * What a platform GPU's of_device_id .data says about it. The IDs are what
 * user space sees in AMDGPU_INFO_DEV_INFO and debugfs, so they follow what
 * the vendor driver reports (SPEC S5).
 */
struct amdgpu_platform_desc {
	const char *name;
	/*
	 * amdgpu asic flags (asic_type | AMD_IS_APU ...), or
	 * AMDGPU_PLATFORM_ASIC_UNSUPPORTED while amdgpu has no asic_type for
	 * the chip: probe then maps the windows, takes runtime PM and stops.
	 */
	unsigned long asic_flags;
	u16 vendor;
	u16 device;
	u16 subsystem_vendor;
	u16 subsystem_device;
	u8 revision;
};

#define AMDGPU_PLATFORM_ASIC_UNSUPPORTED	(~0UL)

/* adev->plat: set only for a platform device, owned by amdgpu_platform.c. */
struct amdgpu_bus_platform {
	struct platform_device *pdev;
	const struct amdgpu_platform_desc *desc;
	struct resource *win[AMDGPU_BUS_WIN_COUNT];	/* NULL if absent */
	int irq;
	/*
	 * Runtime PM callbacks reach the driver (Xclipse: amdgpu.xclipse_runpm);
	 * set after a successful probe, cleared before the drm device goes,
	 * together with @adev.
	 */
	bool runpm;
	struct amdgpu_device *adev;
};

/* True for a PCI GPU, false for a platform device. */
static inline bool amdgpu_bus_is_pci(const struct amdgpu_device *adev)
{
	return adev->pdev != NULL;
}

static inline bool amdgpu_bus_is_platform(const struct amdgpu_device *adev)
{
	return adev->plat != NULL;
}

/* The device to give DMA API calls and dev_* messages. Same on both buses. */
static inline struct device *amdgpu_bus_dma_dev(const struct amdgpu_device *adev)
{
	return adev->dev;
}

/* Bus name for messages and sysfs keys: pci_name() on PCI. */
static inline const char *amdgpu_bus_name(const struct amdgpu_device *adev)
{
	return dev_name(adev->dev);
}

/* Identity, as PCI config space would report it. */
static inline u16 amdgpu_bus_vendor_id(const struct amdgpu_device *adev)
{
	return adev->pdev ? adev->pdev->vendor : adev->plat->desc->vendor;
}

static inline u16 amdgpu_bus_device_id(const struct amdgpu_device *adev)
{
	return adev->pdev ? adev->pdev->device : adev->plat->desc->device;
}

static inline u8 amdgpu_bus_revision(const struct amdgpu_device *adev)
{
	return adev->pdev ? adev->pdev->revision : adev->plat->desc->revision;
}

static inline u16 amdgpu_bus_subsystem_vendor_id(const struct amdgpu_device *adev)
{
	return adev->pdev ? adev->pdev->subsystem_vendor :
			    adev->plat->desc->subsystem_vendor;
}

static inline u16 amdgpu_bus_subsystem_device_id(const struct amdgpu_device *adev)
{
	return adev->pdev ? adev->pdev->subsystem_device :
			    adev->plat->desc->subsystem_device;
}

/* pci_dev_id() on PCI (bus << 8 | devfn); 0 on a platform device. */
static inline u16 amdgpu_bus_dev_id(const struct amdgpu_device *adev)
{
	return adev->pdev ? pci_dev_id(adev->pdev) : 0;
}

/* PCI domain number on PCI; 0 on a platform device. */
static inline int amdgpu_bus_domain_nr(const struct amdgpu_device *adev)
{
	return adev->pdev ? pci_domain_nr(adev->pdev->bus) : 0;
}

/*
 * The physical range of a register window. Returns 0 and fills @start and
 * @size, or -ENODEV if the device has no such window (a platform device has
 * no VRAM BAR; a PCI device has no debug, pm or sysreg window). Mapping is
 * the caller's job, as before.
 */
int amdgpu_bus_get_window(const struct amdgpu_device *adev,
			  enum amdgpu_bus_window win,
			  resource_size_t *start, resource_size_t *size);

/*
 * The platform device's interrupt (the first "interrupts" entry). Only for
 * a platform device: PCI IRQs are MSI/INTx vectors allocated by
 * amdgpu_irq_init().
 */
int amdgpu_bus_irq(const struct amdgpu_device *adev);

/* Shared probe code, in amdgpu_drv.c; used by both bus front ends. */
struct amdgpu_device *amdgpu_drv_alloc(struct device *dev);
int amdgpu_drv_probe_common(struct amdgpu_device *adev, unsigned long flags);
void amdgpu_drv_remove_common(struct amdgpu_device *adev);
void amdgpu_drv_shutdown_common(struct amdgpu_device *adev);

#if IS_ENABLED(CONFIG_DRM_AMDGPU_PLATFORM)
int amdgpu_platform_register(void);
void amdgpu_platform_unregister(void);
#else
static inline int amdgpu_platform_register(void) { return 0; }
static inline void amdgpu_platform_unregister(void) { }
#endif

#endif /* __AMDGPU_BUS_H__ */
