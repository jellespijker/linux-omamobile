// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S2MPB02 camera PMIC: regulators
 *
 * The S2MPB02 is the camera power-management chip of the Galaxy S22
 * (Exynos 2200). It has two bucks, one buck-boost and 18 LDOs, plus a
 * flash/torch LED driver this driver does not touch. Its register map and
 * voltage steps come from Samsung's GPL kernel for the phone:
 * include/linux/mfd/samsung/s2mpb02-regulator.h (enum s2mpb02_reg and the
 * S2MPB02_* step, mask and enable-time macros) and
 * drivers/regulator/s2mpb02-regulator.c (regulators[]: which register holds
 * which output's voltage and enable bits).
 *
 *   0x0b/0x0c  BUCK1 control (enable bits 7:6, mode bits 3:2) / voltage
 *   0x0d/0x0e  BUCK2 control / voltage          0.4 V + 6.25 mV steps
 *   0x0f/0x10  BB control / voltage             2.6 V + 12.5 mV steps
 *   0x1e-0x2f  LDO1-LDO18: enable bit 7, voltage bits 6:0
 *              LDO1-5 0.6 V + 12.5 mV steps, LDO6-18 0.6 V + 25 mV steps
 *
 * The bucks and the buck-boost have an operating mode in bits 3:2 of their
 * control register: 3 forced PWM, 2 automatic PWM/PFM (vendor
 * S2MPB02_BUCK_MODE_FPWM/_AUTO, s2m_set_buck_mode(), built with
 * CONFIG_SEC_PM as the phone's kernel is). The device tree's
 * regulator-initial-mode and -allowed-modes take the vendor's numbers,
 * 1 forced PWM (REGULATOR_MODE_FAST) and 2 automatic (REGULATOR_MODE_NORMAL);
 * stock sets the wide camera's core supply, BUCK1, to forced PWM.
 *
 * Only outputs described in the device tree are registered; the others,
 * and the LED registers, are never written. The chip has no interrupt
 * line in the stock device tree and none is used here. At probe the driver logs every
 * described output's register as the bootloader left it, before the
 * regulator core applies the device tree constraints.
 */

#include <linux/bits.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

/* enum s2mpb02_reg (vendor s2mpb02-regulator.h) */
#define S2MPB02_REG_ID		0x00
#define S2MPB02_REG_B1CTRL1	0x0b
#define S2MPB02_REG_B1CTRL2	0x0c
#define S2MPB02_REG_B2CTRL1	0x0d
#define S2MPB02_REG_B2CTRL2	0x0e
#define S2MPB02_REG_BB1CTRL1	0x0f
#define S2MPB02_REG_BB1CTRL2	0x10
#define S2MPB02_REG_BST_CTRL2	0x1d
#define S2MPB02_REG_L1CTRL	0x1e
#define S2MPB02_REG_LDO_DSCH3	0x32

/* S2MPB02_* macros (vendor s2mpb02-regulator.h) */
#define S2MPB02_BUCK_MIN1	400000
#define S2MPB02_BUCK_MIN2	2600000
#define S2MPB02_LDO_MIN1	600000
#define S2MPB02_BUCK_STEP1	6250
#define S2MPB02_BUCK_STEP2	12500
#define S2MPB02_LDO_STEP1	12500
#define S2MPB02_LDO_STEP2	25000
#define S2MPB02_LDO_VSEL_MASK	0x7f
#define S2MPB02_BUCK_VSEL_MASK	0xff
#define S2MPB02_BUCK_ENABLE_MASK 0xc0
#define S2MPB02_BUCK_MODE_MASK	GENMASK(3, 2)
#define S2MPB02_BUCK_MODE_FPWM	(3 << 2)
#define S2MPB02_BUCK_MODE_AUTO	(2 << 2)
#define S2MPB02_LDO_ENABLE_MASK	0x80
#define S2MPB02_RAMP_DELAY	12000	/* uV/us */
#define S2MPB02_ENABLE_TIME_LDO	180	/* us */
#define S2MPB02_ENABLE_TIME_BUCK 100
#define S2MPB02_ENABLE_TIME_BB	210

enum s2mpb02_regulator_id {
	S2MPB02_LDO1, S2MPB02_LDO2, S2MPB02_LDO3, S2MPB02_LDO4, S2MPB02_LDO5,
	S2MPB02_LDO6, S2MPB02_LDO7, S2MPB02_LDO8, S2MPB02_LDO9, S2MPB02_LDO10,
	S2MPB02_LDO11, S2MPB02_LDO12, S2MPB02_LDO13, S2MPB02_LDO14,
	S2MPB02_LDO15, S2MPB02_LDO16, S2MPB02_LDO17, S2MPB02_LDO18,
	S2MPB02_BUCK1, S2MPB02_BUCK2, S2MPB02_BB,
	S2MPB02_NR_REGULATORS,
};

static const struct regulator_ops s2mpb02_ops = {
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.is_enabled		= regulator_is_enabled_regmap,
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
	.set_voltage_time_sel	= regulator_set_voltage_time_sel,
};

/* Vendor s2m_set_buck_mode() */
static int s2mpb02_buck_set_mode(struct regulator_dev *rdev, unsigned int mode)
{
	unsigned int val;

	switch (mode) {
	case REGULATOR_MODE_FAST:
		val = S2MPB02_BUCK_MODE_FPWM;
		break;
	case REGULATOR_MODE_NORMAL:
		val = S2MPB02_BUCK_MODE_AUTO;
		break;
	default:
		return -EINVAL;
	}

	return regmap_update_bits(rdev->regmap, rdev->desc->enable_reg,
				  S2MPB02_BUCK_MODE_MASK, val);
}

/* Vendor s2m_get_buck_mode(); the other two codes are not named there */
static unsigned int s2mpb02_buck_get_mode(struct regulator_dev *rdev)
{
	unsigned int val;

	if (regmap_read(rdev->regmap, rdev->desc->enable_reg, &val))
		return REGULATOR_MODE_INVALID;

	switch (val & S2MPB02_BUCK_MODE_MASK) {
	case S2MPB02_BUCK_MODE_FPWM:
		return REGULATOR_MODE_FAST;
	case S2MPB02_BUCK_MODE_AUTO:
		return REGULATOR_MODE_NORMAL;
	default:
		return REGULATOR_MODE_INVALID;
	}
}

/* Vendor s2mpb02_of_map_mode(): 1 forced PWM, 2 automatic */
static unsigned int s2mpb02_buck_of_map_mode(unsigned int mode)
{
	switch (mode) {
	case 1:
		return REGULATOR_MODE_FAST;
	case 2:
		return REGULATOR_MODE_NORMAL;
	default:
		return REGULATOR_MODE_INVALID;
	}
}

static const struct regulator_ops s2mpb02_buck_ops = {
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.is_enabled		= regulator_is_enabled_regmap,
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
	.set_voltage_time_sel	= regulator_set_voltage_time_sel,
	.set_mode		= s2mpb02_buck_set_mode,
	.get_mode		= s2mpb02_buck_get_mode,
};

#define S2MPB02_LDO(_n, _step) {					\
	.name		= "ldo" #_n,					\
	.of_match	= of_match_ptr("ldo" #_n),			\
	.regulators_node = of_match_ptr("regulators"),			\
	.id		= S2MPB02_LDO##_n,				\
	.ops		= &s2mpb02_ops,					\
	.type		= REGULATOR_VOLTAGE,				\
	.owner		= THIS_MODULE,					\
	.min_uV		= S2MPB02_LDO_MIN1,				\
	.uV_step	= _step,					\
	.n_voltages	= S2MPB02_LDO_VSEL_MASK + 1,			\
	.vsel_reg	= S2MPB02_REG_L1CTRL + (_n) - 1,		\
	.vsel_mask	= S2MPB02_LDO_VSEL_MASK,			\
	.enable_reg	= S2MPB02_REG_L1CTRL + (_n) - 1,		\
	.enable_mask	= S2MPB02_LDO_ENABLE_MASK,			\
	.enable_time	= S2MPB02_ENABLE_TIME_LDO,			\
	.ramp_delay	= S2MPB02_RAMP_DELAY,				\
}

#define S2MPB02_BUCK(_name, _id, _min, _step, _ctrl1, _ctrl2, _time) {	\
	.name		= _name,					\
	.of_match	= of_match_ptr(_name),				\
	.regulators_node = of_match_ptr("regulators"),			\
	.id		= _id,						\
	.ops		= &s2mpb02_buck_ops,				\
	.of_map_mode	= s2mpb02_buck_of_map_mode,			\
	.type		= REGULATOR_VOLTAGE,				\
	.owner		= THIS_MODULE,					\
	.min_uV		= _min,						\
	.uV_step	= _step,					\
	.n_voltages	= S2MPB02_BUCK_VSEL_MASK + 1,			\
	.vsel_reg	= _ctrl2,					\
	.vsel_mask	= S2MPB02_BUCK_VSEL_MASK,			\
	.enable_reg	= _ctrl1,					\
	.enable_mask	= S2MPB02_BUCK_ENABLE_MASK,			\
	.enable_time	= _time,					\
	.ramp_delay	= S2MPB02_RAMP_DELAY,				\
}

/* Vendor s2mpb02-regulator.c regulators[] */
static const struct regulator_desc s2mpb02_regulators[] = {
	S2MPB02_LDO(1, S2MPB02_LDO_STEP1),
	S2MPB02_LDO(2, S2MPB02_LDO_STEP1),
	S2MPB02_LDO(3, S2MPB02_LDO_STEP1),
	S2MPB02_LDO(4, S2MPB02_LDO_STEP1),
	S2MPB02_LDO(5, S2MPB02_LDO_STEP1),
	S2MPB02_LDO(6, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(7, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(8, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(9, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(10, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(11, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(12, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(13, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(14, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(15, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(16, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(17, S2MPB02_LDO_STEP2),
	S2MPB02_LDO(18, S2MPB02_LDO_STEP2),
	S2MPB02_BUCK("buck1", S2MPB02_BUCK1, S2MPB02_BUCK_MIN1,
		     S2MPB02_BUCK_STEP1, S2MPB02_REG_B1CTRL1,
		     S2MPB02_REG_B1CTRL2, S2MPB02_ENABLE_TIME_BUCK),
	S2MPB02_BUCK("buck2", S2MPB02_BUCK2, S2MPB02_BUCK_MIN1,
		     S2MPB02_BUCK_STEP1, S2MPB02_REG_B2CTRL1,
		     S2MPB02_REG_B2CTRL2, S2MPB02_ENABLE_TIME_BUCK),
	S2MPB02_BUCK("bb", S2MPB02_BB, S2MPB02_BUCK_MIN2,
		     S2MPB02_BUCK_STEP2, S2MPB02_REG_BB1CTRL1,
		     S2MPB02_REG_BB1CTRL2, S2MPB02_ENABLE_TIME_BB),
};

static_assert(ARRAY_SIZE(s2mpb02_regulators) == S2MPB02_NR_REGULATORS);

static const struct regmap_config s2mpb02_regmap_config = {
	.reg_bits	= 8,
	.val_bits	= 8,
	.max_register	= S2MPB02_REG_LDO_DSCH3,
	.cache_type	= REGCACHE_NONE,
};

/* Log what the bootloader left in a described output's registers. */
static void s2mpb02_log_boot_state(struct device *dev, struct regmap *map,
				   const struct regulator_desc *desc)
{
	unsigned int ctrl, vsel;
	int uV;

	if (regmap_read(map, desc->enable_reg, &ctrl) ||
	    regmap_read(map, desc->vsel_reg, &vsel)) {
		dev_warn(dev, "%s: registers unreadable\n", desc->name);
		return;
	}

	vsel &= desc->vsel_mask;
	uV = desc->min_uV + vsel * desc->uV_step;
	dev_info(dev, "%s at boot: ctrl[0x%02x]=0x%02x vsel[0x%02x]=0x%02x (%d uV) %s\n",
		 desc->name, desc->enable_reg, ctrl, desc->vsel_reg, vsel, uV,
		 (ctrl & desc->enable_mask) == desc->enable_mask ? "on" : "off");
}

static bool s2mpb02_described(struct device_node *np, const char *name)
{
	struct device_node *child = of_get_child_by_name(np, name);

	of_node_put(child);
	return child != NULL;
}

static int s2mpb02_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct regulator_config config = { };
	struct device_node *regs_np;
	struct regmap *map;
	bool described[S2MPB02_NR_REGULATORS];
	unsigned int id, bst;
	int i, ret;

	map = devm_regmap_init_i2c(client, &s2mpb02_regmap_config);
	if (IS_ERR(map))
		return dev_err_probe(dev, PTR_ERR(map), "regmap\n");

	/*
	 * The vendor probe reads BST_CTRL2 to find the chip (0x90 = rev 1,
	 * s2mpb02-core.c s2mpb02_i2c_probe); the ID register is read too.
	 */
	ret = regmap_read(map, S2MPB02_REG_ID, &id);
	if (!ret)
		ret = regmap_read(map, S2MPB02_REG_BST_CTRL2, &bst);
	if (ret)
		return dev_err_probe(dev, ret, "no answer at 0x%02x\n", client->addr);
	dev_info(dev, "ID 0x%02x, BST_CTRL2 0x%02x (rev %d)\n", id, bst,
		 bst == 0x90 ? 1 : 0);

	regs_np = of_get_child_by_name(dev->of_node, "regulators");
	if (!regs_np)
		return dev_err_probe(dev, -ENODEV, "no regulators node\n");

	/* Log all described outputs first: nothing has been written yet. */
	for (i = 0; i < ARRAY_SIZE(s2mpb02_regulators); i++)
		described[i] = s2mpb02_described(regs_np,
						 s2mpb02_regulators[i].of_match);
	of_node_put(regs_np);

	for (i = 0; i < ARRAY_SIZE(s2mpb02_regulators); i++)
		if (described[i])
			s2mpb02_log_boot_state(dev, map, &s2mpb02_regulators[i]);

	config.dev = dev;
	config.regmap = map;

	for (i = 0; i < ARRAY_SIZE(s2mpb02_regulators); i++) {
		const struct regulator_desc *desc = &s2mpb02_regulators[i];
		struct regulator_dev *rdev;

		if (!described[i])
			continue;

		rdev = devm_regulator_register(dev, desc, &config);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev), "%s\n", desc->name);
	}

	return 0;
}

static const struct of_device_id s2mpb02_of_match[] = {
	{ .compatible = "samsung,s2mpb02" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mpb02_of_match);

static const struct i2c_device_id s2mpb02_i2c_id[] = {
	{ "s2mpb02" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, s2mpb02_i2c_id);

static struct i2c_driver s2mpb02_driver = {
	.driver = {
		.name = "s2mpb02-regulator",
		.of_match_table = s2mpb02_of_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = s2mpb02_probe,
	.id_table = s2mpb02_i2c_id,
};
module_i2c_driver(s2mpb02_driver);

MODULE_DESCRIPTION("Samsung S2MPB02 camera PMIC regulator driver");
MODULE_LICENSE("GPL");
