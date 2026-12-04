// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S2MPS25 (main) and S2MPS26 (sub) PMIC regulators on Exynos 2200
 *
 * The AP has no bus to these PMICs: the ACPM firmware owns it and takes
 * register accesses as IPC messages. This driver knows only the LDOs listed
 * in its tables, and for those it reads the control register and sets or
 * clears the enable bits. It never writes a voltage: a rail whose voltage,
 * as the bootloader left it, is outside its device tree constraints fails to
 * register and stays untouched.
 *
 * Every register, mask and value is from the vendor kernel for this SoC
 * (GPL-2.0): include/linux/mfd/samsung/s2mps25-regulator.h and
 * s2mps26-regulator.h, drivers/regulator/s2mps25_regulator.c and
 * s2mps26_regulator.c, drivers/mfd/s2mps25_core.c and s2mps26_core.c.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/device.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

/* Stock device tree, both PMIC nodes: acpm-ipc-channel = <0x02> */
#define S2MPS2X_ACPM_CHAN		2

/* SPMI slave ids: MAIN_CHANNEL in s2mps25_core.c, SUB_CHANNEL in s2mps26_core.c */
#define S2MPS25_SID			0
#define S2MPS26_SID			1

/* Register pages: I2C_ADDR_COM and I2C_ADDR_PMIC1 in both core drivers */
#define S2MPS2X_PAGE_COMMON		0x03
#define S2MPS2X_PAGE_PMIC1		0x05

/* S2MPS25_REG_CHIP_ID and S2MPS26_REG_CHIP_ID, on the common page */
#define S2MPS2X_REG_CHIP_ID		0x0e

/*
 * S2MPS25_REG_LDO3M_CTRL, S2MPS25_REG_LDO23M_CTRL, S2MPS25_REG_LDO25M_CTRL,
 * S2MPS25_REG_LDO26M_CTRL, S2MPS25_REG_LDO28M_CTRL
 */
#define S2MPS25_REG_LDO3M_CTRL		0xb1
#define S2MPS25_REG_LDO23M_CTRL		0xcf
#define S2MPS25_REG_LDO25M_CTRL		0xd1
#define S2MPS25_REG_LDO26M_CTRL		0xd2
#define S2MPS25_REG_LDO28M_CTRL		0xd4
/* S2MPS26_REG_LDO17S_CTRL */
#define S2MPS26_REG_LDO17S_CTRL		0xec

/*
 * An LDO control register holds the enable field in bits 7:6 and the
 * voltage selector in bits 5:0: S2MPS2x_ENABLE_MASK (0x03 << 6) and
 * S2MPS2x_LDO_VSEL_MASK2 (0x3f). The vendor driver enables with all of
 * S2MPS2x_ENABLE_MASK ("ON in Normal Mode", regulator-initial-mode = <3> in
 * the stock device tree) and disables with zero.
 */
#define S2MPS2X_LDO_ENABLE_MASK		GENMASK(7, 6)
#define S2MPS2X_LDO_VSEL_MASK		GENMASK(5, 0)

/* S2MPS25_ENABLE_TIME_LDO and S2MPS26_ENABLE_TIME_LDO, microseconds */
#define S2MPS2X_LDO_ENABLE_TIME		128

struct s2mps2x_chip {
	const char *name;
	u8 sid;
	const struct regulator_desc *descs;
	unsigned int num_descs;
};

struct s2mps2x {
	struct device *dev;
	struct acpm_handle *acpm;
	const struct s2mps2x_chip *chip;
};

static int s2mps2x_read(struct s2mps2x *pmic, u8 page, u8 reg, u8 *val)
{
	return pmic->acpm->ops->pmic.read_reg(pmic->acpm, S2MPS2X_ACPM_CHAN,
					      page, reg, pmic->chip->sid, val);
}

static int s2mps2x_ldo_is_enabled(struct regulator_dev *rdev)
{
	struct s2mps2x *pmic = rdev_get_drvdata(rdev);
	u8 val;
	int ret;

	ret = s2mps2x_read(pmic, S2MPS2X_PAGE_PMIC1, rdev->desc->enable_reg,
			   &val);
	if (ret)
		return ret;

	return (val & rdev->desc->enable_mask) != 0;
}

static int s2mps2x_ldo_set_enable(struct regulator_dev *rdev, bool enable)
{
	struct s2mps2x *pmic = rdev_get_drvdata(rdev);
	u8 mask = rdev->desc->enable_mask;

	return pmic->acpm->ops->pmic.update_reg(pmic->acpm, S2MPS2X_ACPM_CHAN,
						S2MPS2X_PAGE_PMIC1,
						rdev->desc->enable_reg,
						pmic->chip->sid,
						enable ? mask : 0, mask);
}

static int s2mps2x_ldo_enable(struct regulator_dev *rdev)
{
	return s2mps2x_ldo_set_enable(rdev, true);
}

static int s2mps2x_ldo_disable(struct regulator_dev *rdev)
{
	return s2mps2x_ldo_set_enable(rdev, false);
}

static int s2mps2x_ldo_get_voltage_sel(struct regulator_dev *rdev)
{
	struct s2mps2x *pmic = rdev_get_drvdata(rdev);
	u8 val;
	int ret;

	ret = s2mps2x_read(pmic, S2MPS2X_PAGE_PMIC1, rdev->desc->vsel_reg,
			   &val);
	if (ret)
		return ret;

	return val & rdev->desc->vsel_mask;
}

/* No set_voltage_sel: the voltage is only ever read back. */
static const struct regulator_ops s2mps2x_ldo_ops = {
	.list_voltage		= regulator_list_voltage_linear,
	.is_enabled		= s2mps2x_ldo_is_enabled,
	.enable			= s2mps2x_ldo_enable,
	.disable		= s2mps2x_ldo_disable,
	.get_voltage_sel	= s2mps2x_ldo_get_voltage_sel,
};

#define S2MPS2X_LDO(_name, _match, _reg, _min, _step) {		\
	.name		= _name,				\
	.of_match	= _match,				\
	.regulators_node = "regulators",			\
	.ops		= &s2mps2x_ldo_ops,			\
	.type		= REGULATOR_VOLTAGE,			\
	.owner		= THIS_MODULE,				\
	.min_uV		= _min,					\
	.uV_step	= _step,				\
	.n_voltages	= S2MPS2X_LDO_VSEL_MASK + 1,		\
	.vsel_reg	= _reg,					\
	.vsel_mask	= S2MPS2X_LDO_VSEL_MASK,		\
	.enable_reg	= _reg,					\
	.enable_mask	= S2MPS2X_LDO_ENABLE_MASK,		\
	.enable_time	= S2MPS2X_LDO_ENABLE_TIME,		\
}

/*
 * LDO3M, LDO23M, LDO25M, LDO26M and LDO28M are in the vendor driver's
 * voltage group 2 (LDO_DESC(..., 2, _REG(_LDOxxM_CTRL), 2, ...) in
 * s2mps25_regulator.c, both the EVT0 and the later table):
 * S2MPS25_LDO_MIN2 (1500000) and S2MPS25_LDO_STEP2 (12500), so 1.8 V is
 * selector 24. LDO23M and LDO25M feed the rear light sensor (stock
 * vbus_1p8-supply and vdd_1p8-supply of als_rear@29); LDO23M is also the
 * NFC controller's pvdd in stock. LDO3M ("vdd_ldo3", always on in stock) is
 * the VA supply of both CS35L41 amplifiers, LDO26M ("vdd_ldo26") the bias of
 * the three microphones (MICBIAS1..3 of the stock sound card).
 */
static const struct regulator_desc s2mps25_descs[] = {
	S2MPS2X_LDO("LDO3M", "ldo3", S2MPS25_REG_LDO3M_CTRL, 1500000, 12500),
	S2MPS2X_LDO("LDO23M", "ldo23", S2MPS25_REG_LDO23M_CTRL, 1500000, 12500),
	S2MPS2X_LDO("LDO25M", "ldo25", S2MPS25_REG_LDO25M_CTRL, 1500000, 12500),
	S2MPS2X_LDO("LDO26M", "ldo26", S2MPS25_REG_LDO26M_CTRL, 1500000, 12500),
	S2MPS2X_LDO("LDO28M", "ldo28", S2MPS25_REG_LDO28M_CTRL, 1500000, 12500),
};

/*
 * LDO17S is one of the vendor driver's "MV" LDOs (14S to 20S):
 * S2MPS26_LDO_MIN2 (1800000) and S2MPS26_LDO_STEP2 (25000), so 3.0 V is
 * selector 48.
 */
static const struct regulator_desc s2mps26_descs[] = {
	S2MPS2X_LDO("LDO17S", "ldo17", S2MPS26_REG_LDO17S_CTRL, 1800000, 25000),
};

static const struct s2mps2x_chip s2mps25_chip = {
	.name = "S2MPS25",
	.sid = S2MPS25_SID,
	.descs = s2mps25_descs,
	.num_descs = ARRAY_SIZE(s2mps25_descs),
};

static const struct s2mps2x_chip s2mps26_chip = {
	.name = "S2MPS26",
	.sid = S2MPS26_SID,
	.descs = s2mps26_descs,
	.num_descs = ARRAY_SIZE(s2mps26_descs),
};

static int s2mps2x_probe(struct platform_device *pdev)
{
	struct regulator_config config = {};
	struct device *dev = &pdev->dev;
	struct s2mps2x *pmic;
	unsigned int i;
	u8 val;
	int ret;

	pmic = devm_kzalloc(dev, sizeof(*pmic), GFP_KERNEL);
	if (!pmic)
		return -ENOMEM;

	pmic->dev = dev;
	pmic->chip = device_get_match_data(dev);
	if (!pmic->chip)
		return -ENODEV;

	pmic->acpm = devm_acpm_get_by_node(dev, dev->parent->of_node);
	if (IS_ERR(pmic->acpm))
		return dev_err_probe(dev, PTR_ERR(pmic->acpm),
				     "failed to get the ACPM interface\n");

	/* Reads only until the firmware has answered for this PMIC. */
	ret = s2mps2x_read(pmic, S2MPS2X_PAGE_COMMON, S2MPS2X_REG_CHIP_ID,
			   &val);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the chip id\n");

	dev_info(dev, "%s revision 0x%02x\n", pmic->chip->name, val);

	config.dev = dev;
	config.driver_data = pmic;

	for (i = 0; i < pmic->chip->num_descs; i++) {
		const struct regulator_desc *desc = &pmic->chip->descs[i];
		struct regulator_dev *rdev;

		ret = s2mps2x_read(pmic, S2MPS2X_PAGE_PMIC1, desc->enable_reg,
				   &val);
		if (ret)
			return dev_err_probe(dev, ret, "failed to read %s\n",
					     desc->name);

		dev_info(dev, "%s: control 0x%02x, %s, %lu uV\n", desc->name,
			 val, (val & desc->enable_mask) ? "on" : "off",
			 desc->min_uV +
			 FIELD_GET(S2MPS2X_LDO_VSEL_MASK, val) * desc->uV_step);

		/*
		 * One rail that fails to register (a voltage outside its
		 * constraints, say) must not take the others down with it:
		 * its consumers simply never find their supply.
		 */
		rdev = devm_regulator_register(dev, desc, &config);
		if (IS_ERR(rdev))
			dev_err(dev, "failed to register %s: %pe\n",
				desc->name, rdev);
	}

	return 0;
}

static const struct of_device_id s2mps2x_of_match[] = {
	{ .compatible = "samsung,s2mps25-pmic", .data = &s2mps25_chip },
	{ .compatible = "samsung,s2mps26-pmic", .data = &s2mps26_chip },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mps2x_of_match);

static struct platform_driver s2mps2x_driver = {
	.probe = s2mps2x_probe,
	.driver = {
		.name = "s2mps25-acpm-regulator",
		.of_match_table = s2mps2x_of_match,
	},
};
module_platform_driver(s2mps2x_driver);

MODULE_DESCRIPTION("Samsung S2MPS25/S2MPS26 regulators through ACPM");
MODULE_LICENSE("GPL");
