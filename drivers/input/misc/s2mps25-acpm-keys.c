// SPDX-License-Identifier: GPL-2.0-only
/*
 * Power and volume-down keys of the Samsung S2MPS25 main PMIC on Exynos 2200
 *
 * The AP has no bus to the PMIC: the ACPM firmware owns it and takes
 * register accesses as IPC messages. The two keys are pins of the PMIC,
 * whose state it shows in its STATUS1 register. This driver polls that
 * register and writes nothing.
 *
 * The vendor kernel is told of key edges by the PMIC's interrupt instead,
 * which takes writes to the PMIC's interrupt mask, TX_MASK and OFF_CTRL1
 * registers and to two system registers outside it to set up and to
 * acknowledge (drivers/mfd/s2mps25_irq.c). It then reads STATUS1 to tell
 * which way a key went, with the two bits used here.
 *
 * Every register, mask and value is from the vendor kernel for this SoC
 * (GPL-2.0): drivers/mfd/s2mps25_irq.c, drivers/mfd/s2mps25_core.c and
 * include/linux/mfd/samsung/s2mps25-regulator.h. The key codes are those of
 * the stock device tree's s2mps25-keys node.
 */

#include <linux/bits.h>
#include <linux/device.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/input.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>

/* Stock device tree, s2mps25mfd node: acpm-ipc-channel = <0x02> */
#define S2MPS25_ACPM_CHAN		2
/* SPMI slave id: MAIN_CHANNEL in s2mps25_core.c */
#define S2MPS25_SID			0
/* Register page: I2C_ADDR_PMIC1 in s2mps25_core.c */
#define S2MPS25_PAGE_PMIC1		0x05

/* S2MPS25_REG_STATUS1 */
#define S2MPS25_REG_STATUS1		0x10
/*
 * S2MPS25_STATUS1_PWRON and S2MPS25_STATUS1_MRB. In s2mps25_key_detection()
 * a set bit means the key is down: with both edges pending and the bit set,
 * the vendor driver reports the release first and the press last.
 */
#define S2MPS25_STATUS1_PWRON		BIT(0)
#define S2MPS25_STATUS1_MRB		BIT(4)

#define S2MPS25_KEYS_POLL_MS		50

struct s2mps25_keys {
	struct device *dev;
	struct acpm_handle *acpm;
	bool read_failed;
};

static int s2mps25_keys_read(struct s2mps25_keys *keys, u8 *val)
{
	return keys->acpm->ops->pmic.read_reg(keys->acpm, S2MPS25_ACPM_CHAN,
					      S2MPS25_PAGE_PMIC1,
					      S2MPS25_REG_STATUS1, S2MPS25_SID,
					      val);
}

static void s2mps25_keys_poll(struct input_dev *input)
{
	struct s2mps25_keys *keys = input_get_drvdata(input);
	u8 val;
	int ret;

	ret = s2mps25_keys_read(keys, &val);
	if (ret) {
		if (!keys->read_failed)
			dev_err(keys->dev, "failed to read STATUS1: %d\n", ret);
		keys->read_failed = true;
		return;
	}
	keys->read_failed = false;

	input_report_key(input, KEY_POWER, val & S2MPS25_STATUS1_PWRON);
	input_report_key(input, KEY_VOLUMEDOWN, val & S2MPS25_STATUS1_MRB);
	input_sync(input);
}

static int s2mps25_keys_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct s2mps25_keys *keys;
	struct input_dev *input;
	u32 interval = S2MPS25_KEYS_POLL_MS;
	u8 val;
	int ret;

	keys = devm_kzalloc(dev, sizeof(*keys), GFP_KERNEL);
	if (!keys)
		return -ENOMEM;

	keys->dev = dev;
	keys->acpm = devm_acpm_get_by_node(dev, dev->parent->of_node);
	if (IS_ERR(keys->acpm))
		return dev_err_probe(dev, PTR_ERR(keys->acpm),
				     "failed to get the ACPM interface\n");

	ret = s2mps25_keys_read(keys, &val);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read STATUS1\n");

	dev_info(dev, "STATUS1 0x%02x\n", val);

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	input->name = "s2mps25-keys";
	input->phys = "s2mps25-keys/input0";
	input->id.bustype = BUS_HOST;
	input_set_capability(input, EV_KEY, KEY_POWER);
	input_set_capability(input, EV_KEY, KEY_VOLUMEDOWN);
	input_set_drvdata(input, keys);

	ret = input_setup_polling(input, s2mps25_keys_poll);
	if (ret)
		return ret;

	device_property_read_u32(dev, "poll-interval", &interval);
	input_set_poll_interval(input, interval);

	return input_register_device(input);
}

static const struct of_device_id s2mps25_keys_of_match[] = {
	{ .compatible = "samsung,s2mps25-keys" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mps25_keys_of_match);

static struct platform_driver s2mps25_keys_driver = {
	.probe = s2mps25_keys_probe,
	.driver = {
		.name = "s2mps25-acpm-keys",
		.of_match_table = s2mps25_keys_of_match,
	},
};
module_platform_driver(s2mps25_keys_driver);

MODULE_DESCRIPTION("Samsung S2MPS25 power and volume-down keys through ACPM");
MODULE_LICENSE("GPL");
