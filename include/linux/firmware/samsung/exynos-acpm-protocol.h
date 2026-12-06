/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright 2020 Samsung Electronics Co., Ltd.
 * Copyright 2020 Google LLC.
 * Copyright 2024 Linaro Ltd.
 */

#ifndef __EXYNOS_ACPM_PROTOCOL_H
#define __EXYNOS_ACPM_PROTOCOL_H

#include <linux/types.h>

struct acpm_handle;
struct device_node;

/**
 * struct acpm_dvfs_domain_info - what the firmware's table says of a domain.
 * @domain_id:	the firmware's own id for the domain.
 * @num_lv:	number of levels.
 * @init_khz:	rate the firmware starts the domain at, in kHz.
 * @min_khz:	lowest rate of the domain, in kHz.
 * @max_khz:	highest rate of the domain, in kHz.
 * @first_khz:	rate of the first level of the table, in kHz.
 * @last_khz:	rate of the last level of the table, in kHz.
 * @nr_levels:	number of levels read into @levels_khz: @num_lv, or fewer
 *		if the table has more than ACPM_DVFS_MAX_LEVELS.
 * @levels_khz:	the rate of each level, in kHz, in the table's order
 *		(highest first in the firmwares seen so far).
 */
#define ACPM_DVFS_MAX_LEVELS	32

struct acpm_dvfs_domain_info {
	u32 domain_id;
	u32 num_lv;
	u32 init_khz;
	u32 min_khz;
	u32 max_khz;
	u32 first_khz;
	u32 last_khz;
	u32 nr_levels;
	u32 levels_khz[ACPM_DVFS_MAX_LEVELS];
};

struct acpm_dvfs_ops {
	int (*set_rate)(struct acpm_handle *handle, unsigned int acpm_chan_id,
			unsigned int clk_id, unsigned long rate);
	unsigned long (*get_rate)(struct acpm_handle *handle,
				  unsigned int acpm_chan_id,
				  unsigned int clk_id);
	int (*get_rate_raw)(struct acpm_handle *handle,
			    unsigned int acpm_chan_id, unsigned int clk_id,
			    u32 reply[4]);
	int (*get_domain_info)(struct acpm_handle *handle, unsigned int clk_id,
			       struct acpm_dvfs_domain_info *info);
};

struct acpm_pmic_ops {
	int (*read_reg)(struct acpm_handle *handle, unsigned int acpm_chan_id,
			u8 type, u8 reg, u8 chan, u8 *buf);
	int (*bulk_read)(struct acpm_handle *handle, unsigned int acpm_chan_id,
			 u8 type, u8 reg, u8 chan, u8 count, u8 *buf);
	int (*write_reg)(struct acpm_handle *handle, unsigned int acpm_chan_id,
			 u8 type, u8 reg, u8 chan, u8 value);
	int (*bulk_write)(struct acpm_handle *handle, unsigned int acpm_chan_id,
			  u8 type, u8 reg, u8 chan, u8 count, const u8 *buf);
	int (*update_reg)(struct acpm_handle *handle, unsigned int acpm_chan_id,
			  u8 type, u8 reg, u8 chan, u8 value, u8 mask);
};

struct acpm_tmu_ops {
	int (*init)(struct acpm_handle *handle, unsigned int acpm_chan_id);
	int (*read_temp)(struct acpm_handle *handle, unsigned int acpm_chan_id,
			 u8 tz, int *temp);
	int (*set_threshold)(struct acpm_handle *handle,
			     unsigned int acpm_chan_id, u8 tz,
			     const u8 temperature[8], size_t tlen);
	int (*set_interrupt_enable)(struct acpm_handle *handle,
				    unsigned int acpm_chan_id, u8 tz, u8 inten);
	int (*tz_control)(struct acpm_handle *handle, unsigned int acpm_chan_id,
			  u8 tz, bool enable);
	int (*clear_tz_irq)(struct acpm_handle *handle,
			    unsigned int acpm_chan_id, u8 tz);
	int (*suspend)(struct acpm_handle *handle, unsigned int acpm_chan_id);
	int (*resume)(struct acpm_handle *handle, unsigned int acpm_chan_id);
};

struct acpm_ops {
	struct acpm_dvfs_ops dvfs;
	struct acpm_pmic_ops pmic;
	struct acpm_tmu_ops tmu;
};

/**
 * struct acpm_handle - Reference to an initialized protocol instance
 * @ops:	pointer to the constant ACPM protocol operations.
 */
struct acpm_handle {
	const struct acpm_ops *ops;
};

struct device;

struct acpm_handle *devm_acpm_get_by_node(struct device *dev,
					  struct device_node *np);
struct acpm_handle *devm_acpm_get_by_phandle(struct device *dev);

#endif /* __EXYNOS_ACPM_PROTOCOL_H */
