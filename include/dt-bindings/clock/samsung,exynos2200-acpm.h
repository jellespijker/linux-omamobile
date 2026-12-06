/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
/*
 * Device Tree binding constants for the Exynos 2200 ACPM DVFS clocks.
 *
 * The indices are those of the ACPM firmware's DVFS domains.
 */

#ifndef _DT_BINDINGS_CLOCK_SAMSUNG_EXYNOS2200_ACPM_H
#define _DT_BINDINGS_CLOCK_SAMSUNG_EXYNOS2200_ACPM_H

#define EXYNOS2200_CLK_ACPM_DVFS_MIF			0
#define EXYNOS2200_CLK_ACPM_DVFS_INT			1
#define EXYNOS2200_CLK_ACPM_DVFS_CPUCL0			2
#define EXYNOS2200_CLK_ACPM_DVFS_CPUCL1			3
#define EXYNOS2200_CLK_ACPM_DVFS_CPUCL2			4
/* Domains 5 (NPU) to 12 (CP_MCW) have no clock yet. */
#define EXYNOS2200_CLK_ACPM_DVFS_G3D			13

#endif /* _DT_BINDINGS_CLOCK_SAMSUNG_EXYNOS2200_ACPM_H */
