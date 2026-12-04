// SPDX-License-Identifier: GPL-2.0-only
/*
 * UFS PHY driver data for the Samsung Exynos 2200 (s5e9925) SoC
 *
 * The PMA values are the EVT1 tables of drivers/scsi/ufs/s5e9925/ufs-cal.h
 * in Samsung's GPL kernel for this SoC: init_cfg_evt1, post_h8_enter and
 * pre_h8_exit. That file gives byte offsets into the PMA; the macros here
 * take 32-bit register indices, so every offset is divided by four. The
 * second lane is 0x800 bytes after the first.
 *
 * The vendor tables for the power mode changes (calib_of_pwm,
 * calib_of_hs_rate_a/b and their post_ counterparts) and for the end of
 * link startup (post_init_cfg_evt1) hold no PMA entries, so there are no
 * tables for those states.
 */

#include <linux/delay.h>
#include <linux/io.h>

#include "phy-samsung-ufs.h"

/* PMU register and bit that bypass the PHY isolation (stock "ufs-phy-iso") */
#define EXYNOS2200_PHY_CTRL		0x728
#define EXYNOS2200_PHY_CTRL_MASK	0x1
#define EXYNOS2200_PHY_CTRL_EN		BIT(0)

#define EXYNOS2200_LANE_OFFSET		0x200
#define EXYNOS2200_TRSV_REG31D		0x31d
#define EXYNOS2200_CAL_DONE		BIT(0)

#define PHY_TRSV_REG_CFG_EXYNOS2200(o, v, d) \
	PHY_TRSV_REG_CFG_OFFSET(o, v, d, EXYNOS2200_LANE_OFFSET)

/* Calibration for phy initialization: init_cfg_evt1 */
static const struct samsung_ufs_phy_cfg exynos2200_pre_init_cfg[] = {
	PHY_COMN_REG_CFG(0x050, 0x08, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x003, 0x34, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x005, 0x31, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x007, 0x3e, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x00b, 0x44, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x00c, 0xc4, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x00d, 0xc3, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x00f, 0x88, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x016, 0x1a, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x019, 0x34, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x01d, 0x00, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x047, 0x04, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x054, 0x88, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x067, 0x4c, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x068, 0x4c, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x045, 0x20, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x046, 0x00, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x201, 0x00, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x202, 0x00, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x203, 0x00, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x204, 0x18, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x205, 0xc0, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x207, 0x1c, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x2ec, 0x8c, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x27c, 0xd0, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x281, 0x48, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x288, 0xfa, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x289, 0x60, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x2ee, 0x03, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x234, 0x30, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x239, 0x05, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x23d, 0x05, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x24d, 0x1a, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x24e, 0x12, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x24f, 0x5e, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x259, 0x2a, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x260, 0x54, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x266, 0x54, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x2ab, 0x00, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x2ac, 0x00, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x050, 0x0c, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x050, 0x00, PWR_MODE_ANY),
	END_UFS_PHY_CFG,
};

/* post_h8_enter: after the link has entered Hibern8 */
static const struct samsung_ufs_phy_cfg exynos2200_post_h8_enter[] = {
	PHY_TRSV_REG_CFG_EXYNOS2200(0x27d, 0x08, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x280, 0x3a, PWR_MODE_ANY),
	PHY_COMN_REG_CFG(0x000, 0x51, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x2d9, 0x30, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x2d9, 0x33, PWR_MODE_ANY),
	END_UFS_PHY_CFG,
};

/* pre_h8_exit: before the link leaves Hibern8 */
static const struct samsung_ufs_phy_cfg exynos2200_pre_h8_exit[] = {
	PHY_COMN_REG_CFG(0x000, 0x11, PWR_MODE_ANY),
	PHY_DELAY_US_CFG(10),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x27d, 0x00, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x280, 0x30, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x2d9, 0x32, PWR_MODE_ANY),
	PHY_TRSV_REG_CFG_EXYNOS2200(0x2d9, 0x22, PWR_MODE_ANY),
	END_UFS_PHY_CFG,
};

static const struct samsung_ufs_phy_cfg *exynos2200_ufs_phy_cfgs[CFG_TAG_MAX] = {
	[CFG_PRE_INIT]		= exynos2200_pre_init_cfg,
};

static const struct samsung_ufs_phy_cfg *exynos2200_hibern8_cfgs[] = {
	[CFG_POST_HIBERN8_ENTER]	= exynos2200_post_h8_enter,
	[CFG_PRE_HIBERN8_EXIT]		= exynos2200_pre_h8_exit,
};

static const char * const exynos2200_ufs_phy_clks[] = {
	"ref_clk",
};

/*
 * The vendor table ends with a wait for bit 0 of the PMA register at byte
 * offset 0xc74 of each lane (PHY_EMB_CAL_WAIT), polled a hundred times 40 us
 * apart. The vendor kernel carries on when the bit never sets, so only warn.
 */
static int exynos2200_phy_wait_for_calibration(struct phy *phy, u8 lane)
{
	struct samsung_ufs_phy *ufs_phy = get_samsung_ufs_phy(phy);
	const unsigned int delay_us = 40;
	const unsigned int retries = 100;
	unsigned int i;
	u32 off;

	off = PHY_APB_ADDR(EXYNOS2200_TRSV_REG31D +
			   lane * EXYNOS2200_LANE_OFFSET);

	for (i = 0; i < retries; i++) {
		udelay(delay_us);
		if (readl(ufs_phy->reg_pma + off) & EXYNOS2200_CAL_DONE)
			return 0;
	}

	dev_warn(ufs_phy->dev, "lane %u calibration not done\n", lane);

	return 0;
}

const struct samsung_ufs_phy_drvdata exynos2200_ufs_phy = {
	.cfgs = exynos2200_ufs_phy_cfgs,
	.cfgs_hibern8 = exynos2200_hibern8_cfgs,
	.isol = {
		.offset = EXYNOS2200_PHY_CTRL,
		.mask = EXYNOS2200_PHY_CTRL_MASK,
		.en = EXYNOS2200_PHY_CTRL_EN,
	},
	.clk_list = exynos2200_ufs_phy_clks,
	.num_clks = ARRAY_SIZE(exynos2200_ufs_phy_clks),
	.wait_for_cal = exynos2200_phy_wait_for_calibration,
};
