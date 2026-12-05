// SPDX-License-Identifier: GPL-2.0-only
/*
 * Power and volume-down keys of the Samsung S2MPS25 main PMIC on Exynos 2200,
 * and the PMIC's interrupt
 *
 * The AP has no bus to the PMIC: the ACPM firmware owns it and takes
 * register accesses as IPC messages. The two keys are pins of the PMIC,
 * whose state it shows in its STATUS1 register. This driver polls that
 * register, as it always has.
 *
 * With an interrupt in the device tree it also takes the PMIC's interrupt,
 * as the vendor kernel does (drivers/mfd/s2mps25_irq.c): the PMIC raises
 * it in-band on the bus ACPM drives, and the SoC turns that into a level
 * interrupt from its virtual-GPIO block (GIC SPI 37). That interrupt is a
 * wake source, which the polling isn't: a poll runs off a timer, and the
 * timers stop in suspend-to-idle. So the power key can wake the phone. The
 * interrupt is also offered as an interrupt controller for the PMIC's other
 * sources (hwirq = 8 * (INTn - 1) + bit), for the RTC alarm (INT2 bit 2).
 *
 * Set-up, as s2mps25_irq_init(): every source masked in INT1M..INT8M except
 * the power key's press and release (INT1 bits 1 and 0) and the sources a
 * consumer unmasks, the pending sources read (INTn clear on read), then
 * the main PMIC's interrupt let through to the bus in TX_MASK (PM_IRQM
 * clear, IRQ_TX_EN set). The power-meter ADC's interrupt stays masked
 * (ADC_IRQM set) and the volume-down interrupt off (OFF_CTRL1 is left
 * alone), unlike the vendor's. The handler, as s2mps25_irq_thread():
 * acknowledge the virtual-GPIO pending bits by writing back what they read,
 * then read INT1..INT8.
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
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>

/* Stock device tree, s2mps25mfd node: acpm-ipc-channel = <0x02> */
#define S2MPS25_ACPM_CHAN		2
/* SPMI slave id: MAIN_CHANNEL in s2mps25_core.c */
#define S2MPS25_SID			0
/* Register pages: I2C_ADDR_COM and I2C_ADDR_PMIC1 in s2mps25_core.c */
#define S2MPS25_PAGE_COM		0x03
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

/* S2MPS25_REG_INT1 .. INT8 and INT1M .. INT8M, page PMIC1 */
#define S2MPS25_REG_INT1		0x00
#define S2MPS25_REG_INT1M		0x08
#define S2MPS25_NR_INT			8
/* S2MPS25_PMIC_IRQ_PWRONR_INT1 and S2MPS25_PMIC_IRQ_PWRONP_INT1 */
#define S2MPS25_INT1_PWRONR		BIT(0)
#define S2MPS25_INT1_PWRONP		BIT(1)
#define S2MPS25_INT1_PWRON		(S2MPS25_INT1_PWRONR | S2MPS25_INT1_PWRONP)

/* S2MPS25_REG_TX_MASK, page COM, and its bits */
#define S2MPS25_REG_TX_MASK		0x16
#define S2MPS25_TX_IRQ_EN		BIT(7)
#define S2MPS25_TX_ADC_IRQM		BIT(1)
#define S2MPS25_TX_PM_IRQM		BIT(0)

/*
 * VGPIO_I3C_BASE + VGPIO_MONITOR_ADDR (VGPIO_RX_MONITOR), and
 * SYSREG_VGPIO2AP / SYSREG_VGPIO2PMU + INTC0_IPRIO_PEND. The monitor holds a
 * nibble per virtual GPIO input; the second (bits 11:8) has the main PMIC's
 * interrupt in bit 2 (S2MPS25_VGI0_IRQ_M) and the sub PMIC's in bit 3.
 */
#define S2MPS25_VGPIO_MONITOR		0x15960000
#define S2MPS25_VGPIO2AP_PEND		0x15980290
#define S2MPS25_VGPIO2PMU_PEND		0x159a0290
#define S2MPS25_VGI1(v)			(((v) >> 8) & 0xf)
#define S2MPS25_VGI_IRQ_M		BIT(2)

/* An interrupt that keeps coming with nothing pending is switched off */
#define S2MPS25_IRQ_EMPTY_MAX		64

struct s2mps25_keys {
	struct device *dev;
	struct acpm_handle *acpm;
	struct input_dev *input;
	bool read_failed;

	/* the PMIC interrupt, if the device tree has one */
	int irq;
	void __iomem *monitor;
	void __iomem *pend_ap;
	void __iomem *pend_pmu;
	struct irq_domain *domain;
	struct mutex mask_lock;		/* the INTnM registers */
	u8 masks[S2MPS25_NR_INT];	/* what the PMIC has */
	u8 masks_cur[S2MPS25_NR_INT];	/* what the consumers asked for */
	unsigned int empty;
	unsigned int irqs, key_irqs;
	unsigned int nested_wake;	/* consumers that asked for a wake */
	bool wake_armed;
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

/* ---- the PMIC interrupt ---------------------------------------------------- */

/* INT1M: the power key's two sources are always on */
static u8 s2mps25_keys_fixed_unmask(unsigned int i)
{
	return i == 0 ? S2MPS25_INT1_PWRON : 0;
}

static int s2mps25_keys_write_masks(struct s2mps25_keys *keys, bool all)
{
	unsigned int i;
	int ret;

	for (i = 0; i < S2MPS25_NR_INT; i++) {
		u8 m = keys->masks_cur[i] & ~s2mps25_keys_fixed_unmask(i);

		if (!all && m == keys->masks[i])
			continue;
		ret = keys->acpm->ops->pmic.write_reg(keys->acpm,
						      S2MPS25_ACPM_CHAN,
						      S2MPS25_PAGE_PMIC1,
						      S2MPS25_REG_INT1M + i,
						      S2MPS25_SID, m);
		if (ret)
			return ret;
		keys->masks[i] = m;
	}
	return 0;
}

static void s2mps25_irq_lock(struct irq_data *d)
{
	struct s2mps25_keys *keys = irq_data_get_irq_chip_data(d);

	mutex_lock(&keys->mask_lock);
}

static void s2mps25_irq_sync_unlock(struct irq_data *d)
{
	struct s2mps25_keys *keys = irq_data_get_irq_chip_data(d);
	int ret;

	ret = s2mps25_keys_write_masks(keys, false);
	if (ret)
		dev_err(keys->dev, "failed to write the interrupt masks: %d\n",
			ret);
	mutex_unlock(&keys->mask_lock);
}

static void s2mps25_irq_mask(struct irq_data *d)
{
	struct s2mps25_keys *keys = irq_data_get_irq_chip_data(d);

	keys->masks_cur[d->hwirq / 8] |= BIT(d->hwirq % 8);
}

static void s2mps25_irq_unmask(struct irq_data *d)
{
	struct s2mps25_keys *keys = irq_data_get_irq_chip_data(d);

	keys->masks_cur[d->hwirq / 8] &= ~BIT(d->hwirq % 8);
}

/* Counted only: the parent's wake is set by this driver's suspend */
static int s2mps25_irq_set_wake(struct irq_data *d, unsigned int on)
{
	struct s2mps25_keys *keys = irq_data_get_irq_chip_data(d);

	if (on)
		keys->nested_wake++;
	else if (keys->nested_wake)
		keys->nested_wake--;
	return 0;
}

static const struct irq_chip s2mps25_irq_chip = {
	.name			= "s2mps25",
	.irq_bus_lock		= s2mps25_irq_lock,
	.irq_bus_sync_unlock	= s2mps25_irq_sync_unlock,
	.irq_mask		= s2mps25_irq_mask,
	.irq_unmask		= s2mps25_irq_unmask,
	.irq_set_wake		= s2mps25_irq_set_wake,
};

static int s2mps25_irq_map(struct irq_domain *d, unsigned int virq,
			   irq_hw_number_t hw)
{
	struct s2mps25_keys *keys = d->host_data;

	irq_set_chip_data(virq, keys);
	irq_set_chip_and_handler(virq, &s2mps25_irq_chip, handle_simple_irq);
	irq_set_nested_thread(virq, true);
	irq_set_noprobe(virq);
	return 0;
}

static const struct irq_domain_ops s2mps25_irq_domain_ops = {
	.map	= s2mps25_irq_map,
	.xlate	= irq_domain_xlate_onecell,
};

/* s2mps25_key_detection(): both edges pending, STATUS1 tells the order */
static void s2mps25_keys_report_power(struct s2mps25_keys *keys, u8 int1)
{
	struct input_dev *input = keys->input;
	bool press = int1 & S2MPS25_INT1_PWRONP;
	bool release = int1 & S2MPS25_INT1_PWRONR;
	u8 status;

	if (press && release) {
		bool down = !s2mps25_keys_read(keys, &status) &&
			    (status & S2MPS25_STATUS1_PWRON);

		input_report_key(input, KEY_POWER, !down);
		input_sync(input);
		input_report_key(input, KEY_POWER, down);
	} else {
		input_report_key(input, KEY_POWER, press);
	}
	input_sync(input);
}

static irqreturn_t s2mps25_keys_irq(int irq, void *data)
{
	struct s2mps25_keys *keys = data;
	u8 ints[S2MPS25_NR_INT];
	bool any = false;
	unsigned int i;
	u32 val, mon;
	int ret;

	/* s2mps25_pending_clear() */
	val = readl(keys->pend_ap);
	writel(val, keys->pend_ap);
	val = readl(keys->pend_pmu);
	writel(val, keys->pend_pmu);
	mon = readl(keys->monitor);

	ret = keys->acpm->ops->pmic.bulk_read(keys->acpm, S2MPS25_ACPM_CHAN,
					      S2MPS25_PAGE_PMIC1,
					      S2MPS25_REG_INT1, S2MPS25_SID,
					      S2MPS25_NR_INT, ints);
	if (ret) {
		dev_err_ratelimited(keys->dev,
				    "failed to read the interrupts: %d\n", ret);
		goto check_storm;
	}

	keys->irqs++;
	dev_dbg(keys->dev, "monitor %#x, INT1..8 %*ph\n", mon,
		S2MPS25_NR_INT, ints);

	if (ints[0] & S2MPS25_INT1_PWRON) {
		keys->key_irqs++;
		/* a press while the system goes to sleep aborts it */
		if (ints[0] & S2MPS25_INT1_PWRONP)
			pm_wakeup_dev_event(keys->dev, 0, true);
		s2mps25_keys_report_power(keys, ints[0]);
		any = true;
	}

	for (i = 0; i < S2MPS25_NR_INT; i++) {
		unsigned long pending = ints[i] & ~keys->masks_cur[i] &
					~s2mps25_keys_fixed_unmask(i);
		unsigned int bit;

		for_each_set_bit(bit, &pending, 8) {
			unsigned int virq = irq_find_mapping(keys->domain,
							     i * 8 + bit);

			if (virq) {
				handle_nested_irq(virq);
				any = true;
			}
		}
	}

check_storm:
	if (any || (S2MPS25_VGI1(mon) & S2MPS25_VGI_IRQ_M)) {
		keys->empty = 0;
	} else if (++keys->empty >= S2MPS25_IRQ_EMPTY_MAX) {
		dev_err(keys->dev,
			"interrupt with nothing pending %u times (monitor %#x): switching it off, the keys stay polled\n",
			keys->empty, mon);
		disable_irq_nosync(irq);
	}

	return IRQ_HANDLED;
}

static int s2mps25_keys_irq_init(struct s2mps25_keys *keys)
{
	struct device *dev = keys->dev;
	u8 ints[S2MPS25_NR_INT], tx;
	int ret;

	keys->monitor = devm_ioremap(dev, S2MPS25_VGPIO_MONITOR, 4);
	keys->pend_ap = devm_ioremap(dev, S2MPS25_VGPIO2AP_PEND, 4);
	keys->pend_pmu = devm_ioremap(dev, S2MPS25_VGPIO2PMU_PEND, 4);
	if (!keys->monitor || !keys->pend_ap || !keys->pend_pmu)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &keys->mask_lock);
	if (ret)
		return ret;

	/* Every source masked but the power key's */
	memset(keys->masks_cur, 0xff, sizeof(keys->masks_cur));
	ret = s2mps25_keys_write_masks(keys, true);
	if (ret)
		return dev_err_probe(dev, ret, "failed to write INT1M..INT8M\n");

	/* Pending sources are cleared on read */
	ret = keys->acpm->ops->pmic.bulk_read(keys->acpm, S2MPS25_ACPM_CHAN,
					      S2MPS25_PAGE_PMIC1,
					      S2MPS25_REG_INT1, S2MPS25_SID,
					      S2MPS25_NR_INT, ints);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read INT1..INT8\n");
	dev_info(dev, "pending at probe: INT1..8 %*ph\n", S2MPS25_NR_INT, ints);

	keys->domain = irq_domain_create_linear(dev_fwnode(dev),
						S2MPS25_NR_INT * 8,
						&s2mps25_irq_domain_ops, keys);
	if (!keys->domain)
		return -ENOMEM;

	ret = devm_request_threaded_irq(dev, keys->irq, NULL, s2mps25_keys_irq,
					IRQF_ONESHOT, "s2mps25-irq", keys);
	if (ret) {
		irq_domain_remove(keys->domain);
		keys->domain = NULL;
		return dev_err_probe(dev, ret, "failed to request the interrupt\n");
	}

	/* Let the main PMIC's interrupt through, the ADC's stays masked */
	ret = keys->acpm->ops->pmic.read_reg(keys->acpm, S2MPS25_ACPM_CHAN,
					     S2MPS25_PAGE_COM,
					     S2MPS25_REG_TX_MASK, S2MPS25_SID,
					     &tx);
	if (!ret) {
		u8 new = (tx & ~S2MPS25_TX_PM_IRQM) | S2MPS25_TX_ADC_IRQM |
			 S2MPS25_TX_IRQ_EN;

		ret = keys->acpm->ops->pmic.write_reg(keys->acpm,
						      S2MPS25_ACPM_CHAN,
						      S2MPS25_PAGE_COM,
						      S2MPS25_REG_TX_MASK,
						      S2MPS25_SID, new);
		dev_info(dev, "TX_MASK %#04x -> %#04x, interrupt %d\n", tx, new,
			 keys->irq);
	}
	if (ret) {
		devm_free_irq(dev, keys->irq, keys);
		irq_domain_remove(keys->domain);
		keys->domain = NULL;
		return dev_err_probe(dev, ret, "failed to set TX_MASK\n");
	}

	device_init_wakeup(dev, true);
	return 0;
}

/*
 * Runs before devres frees the interrupt: stop the handler first. The RTC's
 * alarm interrupt comes from this domain, so the RTC module goes first.
 */
static void s2mps25_keys_irq_exit(void *data)
{
	struct s2mps25_keys *keys = data;

	disable_irq(keys->irq);
	irq_domain_remove(keys->domain);
	keys->domain = NULL;
}

static ssize_t irq_stats_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct s2mps25_keys *keys = dev_get_drvdata(dev);

	return sysfs_emit(buf, "irq %d, handled %u, power key %u, masks %*ph\n",
			  keys->irq, keys->irqs, keys->key_irqs,
			  S2MPS25_NR_INT, keys->masks);
}
static DEVICE_ATTR_RO(irq_stats);

static struct attribute *s2mps25_keys_attrs[] = {
	&dev_attr_irq_stats.attr,
	NULL
};
ATTRIBUTE_GROUPS(s2mps25_keys);

/* ---- probe and sleep --------------------------------------------------------- */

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
	platform_set_drvdata(pdev, keys);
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
	keys->input = input;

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

	ret = input_register_device(input);
	if (ret)
		return ret;

	/*
	 * The interrupt is optional: without it, or if it can't be set up,
	 * the keys work as before, polled, and can't wake the system.
	 */
	keys->irq = platform_get_irq_optional(pdev, 0);
	if (keys->irq == -EPROBE_DEFER)
		return keys->irq;
	if (keys->irq > 0) {
		ret = s2mps25_keys_irq_init(keys);
		if (ret) {
			dev_warn(dev, "no PMIC interrupt (%d): polled only\n", ret);
			keys->irq = 0;
		} else {
			ret = devm_add_action_or_reset(dev, s2mps25_keys_irq_exit,
						       keys);
			if (ret)
				return ret;
		}
	}

	return 0;
}

/*
 * The PMIC interrupt wakes the system if the power key may (this device's
 * power/wakeup) or a consumer armed its source (the RTC alarm). The RTC
 * device is a sibling, suspended before or after this one, so this runs at
 * the late stage, after every suspend callback and before the interrupts
 * are suspended (suspend_device_irqs() looks at the wake flag only then).
 */
static int s2mps25_keys_suspend_late(struct device *dev)
{
	struct s2mps25_keys *keys = dev_get_drvdata(dev);

	keys->wake_armed = keys->irq > 0 &&
			   (device_may_wakeup(dev) || keys->nested_wake);
	if (keys->wake_armed)
		enable_irq_wake(keys->irq);
	return 0;
}

static int s2mps25_keys_resume_early(struct device *dev)
{
	struct s2mps25_keys *keys = dev_get_drvdata(dev);

	if (keys->wake_armed)
		disable_irq_wake(keys->irq);
	keys->wake_armed = false;
	return 0;
}

static const struct dev_pm_ops s2mps25_keys_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(s2mps25_keys_suspend_late,
				 s2mps25_keys_resume_early)
};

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
		.dev_groups = s2mps25_keys_groups,
		.pm = pm_sleep_ptr(&s2mps25_keys_pm_ops),
		/* the RTC asks for its alarm interrupt here */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(s2mps25_keys_driver);

MODULE_DESCRIPTION("Samsung S2MPS25 power and volume-down keys, and the PMIC interrupt, through ACPM");
MODULE_LICENSE("GPL");
