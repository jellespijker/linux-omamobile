/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Exynos2200 audio SysMMU bring-up driver (drivers/iommu/exynos2200-sysmmu-aud.c)
 */
#ifndef __LINUX_SOC_SAMSUNG_EXYNOS2200_SYSMMU_AUD_H
#define __LINUX_SOC_SAMSUNG_EXYNOS2200_SYSMMU_AUD_H

#include <linux/types.h>

/* the stock RDMA buffer window (vendor abox.h: IOVA_RDMA_BUFFER_BASE) */
#define EXYNOS2200_SYSMMU_AUD_WINDOW		0x91000000U
#define EXYNOS2200_SYSMMU_AUD_WINDOW_SIZE	0x01000000U

/*
 * In mode 4, map the 1 MiB aligned physical region @phys of @size bytes
 * (rounded up to 1 MiB, at most 16 MiB) at the start of the window and
 * return its IOVA in @iova. @size 0 unmaps the window. Use symbol_get():
 * the module is optional.
 */
int exynos2200_sysmmu_aud_map_window(phys_addr_t phys, size_t size, u32 *iova);

#endif
