// SPDX-License-Identifier: GPL-2.0-only
/*
 * GPIOs of the Samsung S2MPS26 sub-PMIC on Exynos 2200, through ACPM
 *
 * The AP has no bus to the PMIC: the ACPM firmware owns it and takes
 * register accesses as IPC messages. A pin of this PMIC has two halves, as
 * in the vendor kernel for this SoC (GPL-2.0),
 * drivers/pinctrl/pinctrl-samsung-s2mps26.c:
 *
 *  - Its configuration is a PMIC register on the GPIO page (I2C_ADDR_GPIO
 *    in drivers/mfd/s2mps26_core.c): S2MPS26_PMIC_GPIO_SET0 + pin, with the
 *    output enable in bit 6 (PMIC_GPIO_OEN_SHIFT), the pull in bits 4:3
 *    and the drive strength in bits 2:0.
 *  - Its output level is not a PMIC register. The SoC forwards it to the
 *    PMIC as a "virtual GPIO": vgpio_write() sets it in the ALIVE system
 *    register block (SYSREG_ALIVE), in the register at VGPIO_RX_R11 +
 *    4 * (pin / 4), with the level in bit pin % 4 and an enable in bit
 *    pin % 4 + 4 (SYSREG_ENABLE). The vendor driver maps 0x24 bytes there,
 *    so nine registers, of which 26 pins use the first seven.
 *  - Its level is read back from the PMIC: S2MPS26_REG_GPIO_STATUS1 +
 *    pin / 8, bit pin % 8.
 *
 * This driver changes two things only: the output enable bit of a pin's
 * configuration register, and the pin's two bits in the virtual GPIO
 * register. Pulls and drive strength stay as the bootloader left them.
 */

#include <linux/bits.h>
#include <linux/device.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/gpio/driver.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

/* Stock device tree, s2mps26mfd node: acpm-ipc-channel = <0x02> */
#define S2MPS26_ACPM_CHAN		2
/* SPMI slave id: SUB_CHANNEL in s2mps26_core.c */
#define S2MPS26_SID			1
/* Register page: I2C_ADDR_GPIO in s2mps26_core.c */
#define S2MPS26_PAGE_GPIO		0x0b

/* S2MPS26_REG_GPIO_STATUS1 and GPIO_RANGE */
#define S2MPS26_REG_GPIO_STATUS1	0x0e
#define S2MPS26_GPIO_STATUS_PINS	8
/* S2MPS26_PMIC_GPIO_SET0 */
#define S2MPS26_REG_GPIO_SET0		0x12
/* PMIC_GPIO_OEN_MASK << PMIC_GPIO_OEN_SHIFT */
#define S2MPS26_GPIO_SET_OEN		BIT(6)

/*
 * VGPIO_RX_R11, an offset in SYSREG_ALIVE (0x15820000 in the vendor driver),
 * and the layout of one of its registers: four pins, a level bit each in
 * bits 3:0 and an enable bit each in bits 7:4 (SYSREG_ENABLE is 4).
 */
#define S2MPS26_VGPIO_RX_R11		0x82c
#define S2MPS26_VGPIO_PINS_PER_REG	4
#define S2MPS26_VGPIO_ENABLE_SHIFT	4

/* GPIO_DEFAULT_NUM; samsung,npins = <0x1a> in the stock device tree */
#define S2MPS26_NGPIO			26

struct s2mps26_gpio {
	struct gpio_chip gc;
	struct acpm_handle *acpm;
	struct regmap *sysreg;
	/* Serialises the read-modify-write of a virtual GPIO register */
	struct mutex vgpio_lock;
};

/* pmic_gpio_groups[] in the vendor driver */
static const char * const s2mps26_gpio_names[S2MPS26_NGPIO] = {
	"gpio_s0", "gpio_s1", "gpio_s2", "gpio_s3", "gpio_s4", "gpio_s5",
	"gpio_s6", "gpio_s7", "gpio_s8", "gpio_s9", "gpio_s10", "gpio_s11",
	"gpio_s12", "gpio_s13", "gpio_s14", "gpio_s15", "gpio_s16", "gpio_s17",
	"gpio_s18", "gpio_s19", "gpio_s20", "gpio_s21", "gpio_s22", "gpio_s23",
	"gpio_s24", "gpio_shv",
};

static int s2mps26_gpio_read(struct s2mps26_gpio *chip, u8 reg, u8 *val)
{
	return chip->acpm->ops->pmic.read_reg(chip->acpm, S2MPS26_ACPM_CHAN,
					      S2MPS26_PAGE_GPIO, reg,
					      S2MPS26_SID, val);
}

static int s2mps26_gpio_set_oen(struct s2mps26_gpio *chip, unsigned int pin,
				bool out)
{
	return chip->acpm->ops->pmic.update_reg(chip->acpm, S2MPS26_ACPM_CHAN,
						S2MPS26_PAGE_GPIO,
						S2MPS26_REG_GPIO_SET0 + pin,
						S2MPS26_SID,
						out ? S2MPS26_GPIO_SET_OEN : 0,
						S2MPS26_GPIO_SET_OEN);
}

/*
 * vgpio_write() of the vendor driver: read the register, set or clear the
 * pin's level bit, set its enable bit, and write the register back whether
 * or not it changed. The other pins' bits are written as they were read.
 */
static int s2mps26_gpio_vgpio_write(struct s2mps26_gpio *chip,
				    unsigned int pin, bool level)
{
	unsigned int reg = S2MPS26_VGPIO_RX_R11 +
			   4 * (pin / S2MPS26_VGPIO_PINS_PER_REG);
	unsigned int bit = pin % S2MPS26_VGPIO_PINS_PER_REG;
	unsigned int val;
	int ret;

	guard(mutex)(&chip->vgpio_lock);

	ret = regmap_read(chip->sysreg, reg, &val);
	if (ret)
		return ret;

	if (level)
		val |= BIT(bit);
	else
		val &= ~BIT(bit);
	val |= BIT(bit + S2MPS26_VGPIO_ENABLE_SHIFT);

	return regmap_write(chip->sysreg, reg, val);
}

static int s2mps26_gpio_get_direction(struct gpio_chip *gc, unsigned int pin)
{
	struct s2mps26_gpio *chip = gpiochip_get_data(gc);
	u8 val;
	int ret;

	ret = s2mps26_gpio_read(chip, S2MPS26_REG_GPIO_SET0 + pin, &val);
	if (ret)
		return ret;

	return (val & S2MPS26_GPIO_SET_OEN) ? GPIO_LINE_DIRECTION_OUT :
					      GPIO_LINE_DIRECTION_IN;
}

static int s2mps26_gpio_direction_input(struct gpio_chip *gc, unsigned int pin)
{
	return s2mps26_gpio_set_oen(gpiochip_get_data(gc), pin, false);
}

static int s2mps26_gpio_direction_output(struct gpio_chip *gc,
					 unsigned int pin, int value)
{
	struct s2mps26_gpio *chip = gpiochip_get_data(gc);
	int ret;

	/*
	 * The order of the vendor driver's pmic_gpio_pin_config_set(): the
	 * PMIC's configuration register first, then the level.
	 */
	ret = s2mps26_gpio_set_oen(chip, pin, true);
	if (ret)
		return ret;

	return s2mps26_gpio_vgpio_write(chip, pin, value);
}

static int s2mps26_gpio_get(struct gpio_chip *gc, unsigned int pin)
{
	struct s2mps26_gpio *chip = gpiochip_get_data(gc);
	u8 val;
	int ret;

	ret = s2mps26_gpio_read(chip, S2MPS26_REG_GPIO_STATUS1 +
				pin / S2MPS26_GPIO_STATUS_PINS, &val);
	if (ret)
		return ret;

	return !!(val & BIT(pin % S2MPS26_GPIO_STATUS_PINS));
}

static int s2mps26_gpio_set(struct gpio_chip *gc, unsigned int pin, int value)
{
	return s2mps26_gpio_vgpio_write(gpiochip_get_data(gc), pin, value);
}

static int s2mps26_gpio_probe(struct platform_device *pdev)
{
	u8 status[DIV_ROUND_UP(S2MPS26_NGPIO, S2MPS26_GPIO_STATUS_PINS)];
	struct device *dev = &pdev->dev;
	struct s2mps26_gpio *chip;
	unsigned int i;
	u8 val;
	int ret;

	chip = devm_kzalloc(dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &chip->vgpio_lock);
	if (ret)
		return ret;

	chip->acpm = devm_acpm_get_by_node(dev, dev->parent->of_node);
	if (IS_ERR(chip->acpm))
		return dev_err_probe(dev, PTR_ERR(chip->acpm),
				     "failed to get the ACPM interface\n");

	chip->sysreg = syscon_regmap_lookup_by_phandle(dev->of_node,
						       "samsung,sysreg");
	if (IS_ERR(chip->sysreg))
		return dev_err_probe(dev, PTR_ERR(chip->sysreg),
				     "failed to get the ALIVE system registers\n");

	/* Reads of the PMIC only: how the bootloader left every pin. */
	for (i = 0; i < ARRAY_SIZE(status); i++) {
		ret = s2mps26_gpio_read(chip, S2MPS26_REG_GPIO_STATUS1 + i,
					&status[i]);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to read status %u\n", i);
	}

	for (i = 0; i < S2MPS26_NGPIO; i++) {
		ret = s2mps26_gpio_read(chip, S2MPS26_REG_GPIO_SET0 + i, &val);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to read pin %u\n", i);

		dev_dbg(dev, "%s: config 0x%02x, level %u\n",
			s2mps26_gpio_names[i], val,
			!!(status[i / S2MPS26_GPIO_STATUS_PINS] &
			   BIT(i % S2MPS26_GPIO_STATUS_PINS)));
	}

	dev_info(dev, "%u GPIOs, levels %*ph\n", S2MPS26_NGPIO,
		 (int)ARRAY_SIZE(status), status);

	chip->gc.label = dev_name(dev);
	chip->gc.parent = dev;
	chip->gc.owner = THIS_MODULE;
	chip->gc.base = -1;
	chip->gc.ngpio = S2MPS26_NGPIO;
	chip->gc.names = s2mps26_gpio_names;
	chip->gc.can_sleep = true;
	chip->gc.get_direction = s2mps26_gpio_get_direction;
	chip->gc.direction_input = s2mps26_gpio_direction_input;
	chip->gc.direction_output = s2mps26_gpio_direction_output;
	chip->gc.get = s2mps26_gpio_get;
	chip->gc.set = s2mps26_gpio_set;

	return devm_gpiochip_add_data(dev, &chip->gc, chip);
}

static const struct of_device_id s2mps26_gpio_of_match[] = {
	{ .compatible = "samsung,s2mps26-gpio" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mps26_gpio_of_match);

static struct platform_driver s2mps26_gpio_driver = {
	.probe = s2mps26_gpio_probe,
	.driver = {
		.name = "s2mps26-acpm-gpio",
		.of_match_table = s2mps26_gpio_of_match,
	},
};
module_platform_driver(s2mps26_gpio_driver);

MODULE_DESCRIPTION("Samsung S2MPS26 GPIOs through ACPM");
MODULE_LICENSE("GPL");
