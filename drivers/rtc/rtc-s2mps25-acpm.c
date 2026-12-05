// SPDX-License-Identifier: GPL-2.0-only
/*
 * Real-time clock of the Samsung S2MPS25 main PMIC on Exynos 2200
 *
 * The AP has no bus to the PMIC: the ACPM firmware owns it and takes
 * register accesses as IPC messages. This driver reads and sets the time,
 * and alarm 0 when the device tree gives it the alarm's interrupt (INT2
 * RTCA0, from the PMIC interrupt the s2mps25-keys driver demultiplexes).
 * It leaves the control, WTSR/SMPL, oscillator and "secure" registers and
 * alarm 1 (the vendor's power-on "boot alarm") as the bootloader and the
 * stock system left them. A clock that is not in the binary, 24-hour format the
 * vendor kernel sets up is refused rather than reprogrammed.
 *
 * Every register, mask and value is from the vendor kernel for this SoC
 * (GPL-2.0): drivers/rtc/rtc-s2mps25.c, include/linux/mfd/samsung/rtc-s2mp.h
 * and drivers/mfd/s2mps25_core.c.
 */

#include <linux/bitops.h>
#include <linux/interrupt.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware/samsung/exynos-acpm-protocol.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/rtc.h>

/* Stock device tree, s2mps25mfd node: acpm-ipc-channel = <0x02> */
#define S2MPS25_ACPM_CHAN		2
/* SPMI slave id: MAIN_CHANNEL in s2mps25_core.c */
#define S2MPS25_SID			0
/* Register page: I2C_ADDR_RTC in s2mps25_core.c */
#define S2MPS25_PAGE_RTC		0x04

/*
 * rtc-s2mp.h, the register map used when CONFIG_RTC_DRV_S2MP is not set,
 * which is the case for this SoC (its defconfig has RTC_DRV_S2MPS25 only):
 * S2MP_RTC_REG_CTRL, S2MP_RTC_REG_UPDATE and S2MP_RTC_REG_SEC, the first of
 * the seven time registers (NR_RTC_CNT_REGS).
 */
#define S2MPS25_RTC_REG_CTRL		0x00
#define S2MPS25_RTC_REG_UPDATE		0x02
#define S2MPS25_RTC_REG_SEC		0x05
/* S2MP_RTC_REG_A0SEC: alarm 0, the same seven registers */
#define S2MPS25_RTC_REG_A0SEC		0x0c
/* ALARM_ENABLE_MASK: each alarm register takes part in the match if set */
#define S2MPS25_RTC_ALARM_EN		BIT(7)

/* BCD_EN_MASK and MODEL24_MASK */
#define S2MPS25_RTC_CTRL_BCD_EN		BIT(0)
#define S2MPS25_RTC_CTRL_MODEL24	BIT(1)

/*
 * RTC_RUDR_MASK, RTC_WUDR_MASK_REV, RTC_FREEZE_MASK and RTC_AUDR_MASK_REV.
 * The vendor driver latches the time into the registers by writing the
 * update register with RUDR set, and the registers into the clock with WUDR
 * set, in both cases with the other three of these bits clear and the rest
 * of the register as it was (s2m_rtc_update(), s2m_rtc_init_reg()).
 */
#define S2MPS25_RTC_UPDATE_RUDR		BIT(0)
#define S2MPS25_RTC_UPDATE_WUDR		BIT(1)
#define S2MPS25_RTC_UPDATE_FREEZE	BIT(2)
#define S2MPS25_RTC_UPDATE_AUDR		BIT(4)
#define S2MPS25_RTC_UPDATE_MASK		(S2MPS25_RTC_UPDATE_RUDR | \
					 S2MPS25_RTC_UPDATE_WUDR | \
					 S2MPS25_RTC_UPDATE_FREEZE | \
					 S2MPS25_RTC_UPDATE_AUDR)

/* HOUR_PM_MASK */
#define S2MPS25_RTC_HOUR_PM		BIT(6)

/* The order of the time registers: the RTC_* enumeration in rtc-s2mp.h */
enum {
	S2MPS25_RTC_SEC,
	S2MPS25_RTC_MIN,
	S2MPS25_RTC_HOUR,
	S2MPS25_RTC_WEEKDAY,
	S2MPS25_RTC_DATE,
	S2MPS25_RTC_MONTH,
	S2MPS25_RTC_YEAR,
	S2MPS25_RTC_NR_REGS,
};

struct s2mps25_rtc {
	struct device *dev;
	struct acpm_handle *acpm;
	/* An update request and the access that goes with it */
	struct mutex lock;
	int irq;
	bool alarm_enabled;
	struct rtc_device *rtc_dev;
};

/* The vendor driver sleeps usleep_range(1000, 1005) after an update. */
static int s2mps25_rtc_update(struct s2mps25_rtc *rtc, u8 op)
{
	int ret;

	ret = rtc->acpm->ops->pmic.update_reg(rtc->acpm, S2MPS25_ACPM_CHAN,
					      S2MPS25_PAGE_RTC,
					      S2MPS25_RTC_REG_UPDATE,
					      S2MPS25_SID, op,
					      S2MPS25_RTC_UPDATE_MASK);
	if (ret)
		return ret;

	usleep_range(1000, 1100);

	return 0;
}

/* s2m_data_to_tm() */
static int s2mps25_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct s2mps25_rtc *rtc = dev_get_drvdata(dev);
	u8 data[S2MPS25_RTC_NR_REGS];
	int ret;

	mutex_lock(&rtc->lock);
	ret = s2mps25_rtc_update(rtc, S2MPS25_RTC_UPDATE_RUDR);
	if (!ret)
		ret = rtc->acpm->ops->pmic.bulk_read(rtc->acpm,
						     S2MPS25_ACPM_CHAN,
						     S2MPS25_PAGE_RTC,
						     S2MPS25_RTC_REG_SEC,
						     S2MPS25_SID,
						     S2MPS25_RTC_NR_REGS, data);
	mutex_unlock(&rtc->lock);
	if (ret)
		return ret;

	tm->tm_sec = data[S2MPS25_RTC_SEC] & 0x7f;
	tm->tm_min = data[S2MPS25_RTC_MIN] & 0x7f;
	tm->tm_hour = data[S2MPS25_RTC_HOUR] & 0x1f;
	tm->tm_wday = fls(data[S2MPS25_RTC_WEEKDAY] & 0x7f) - 1;
	tm->tm_mday = data[S2MPS25_RTC_DATE] & 0x1f;
	tm->tm_mon = (data[S2MPS25_RTC_MONTH] & 0x0f) - 1;
	tm->tm_year = (data[S2MPS25_RTC_YEAR] & 0x7f) + 100;

	return 0;
}

/* s2m_tm_to_data() */
static int s2mps25_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct s2mps25_rtc *rtc = dev_get_drvdata(dev);
	u8 data[S2MPS25_RTC_NR_REGS];
	int ret;

	data[S2MPS25_RTC_SEC] = tm->tm_sec;
	data[S2MPS25_RTC_MIN] = tm->tm_min;
	data[S2MPS25_RTC_HOUR] = tm->tm_hour;
	if (tm->tm_hour >= 12)
		data[S2MPS25_RTC_HOUR] |= S2MPS25_RTC_HOUR_PM;
	data[S2MPS25_RTC_WEEKDAY] = BIT(tm->tm_wday);
	data[S2MPS25_RTC_DATE] = tm->tm_mday;
	data[S2MPS25_RTC_MONTH] = tm->tm_mon + 1;
	data[S2MPS25_RTC_YEAR] = tm->tm_year - 100;

	mutex_lock(&rtc->lock);
	ret = rtc->acpm->ops->pmic.bulk_write(rtc->acpm, S2MPS25_ACPM_CHAN,
					      S2MPS25_PAGE_RTC,
					      S2MPS25_RTC_REG_SEC, S2MPS25_SID,
					      S2MPS25_RTC_NR_REGS, data);
	if (!ret)
		ret = s2mps25_rtc_update(rtc, S2MPS25_RTC_UPDATE_WUDR);
	mutex_unlock(&rtc->lock);

	return ret;
}

static void s2mps25_rtc_data_to_tm(const u8 *data, struct rtc_time *tm)
{
	tm->tm_sec = data[S2MPS25_RTC_SEC] & 0x7f;
	tm->tm_min = data[S2MPS25_RTC_MIN] & 0x7f;
	tm->tm_hour = data[S2MPS25_RTC_HOUR] & 0x1f;
	tm->tm_wday = fls(data[S2MPS25_RTC_WEEKDAY] & 0x7f) - 1;
	tm->tm_mday = data[S2MPS25_RTC_DATE] & 0x1f;
	tm->tm_mon = (data[S2MPS25_RTC_MONTH] & 0x0f) - 1;
	tm->tm_year = (data[S2MPS25_RTC_YEAR] & 0x7f) + 100;
}

static void s2mps25_rtc_tm_to_data(const struct rtc_time *tm, u8 *data)
{
	data[S2MPS25_RTC_SEC] = tm->tm_sec;
	data[S2MPS25_RTC_MIN] = tm->tm_min;
	data[S2MPS25_RTC_HOUR] = tm->tm_hour;
	if (tm->tm_hour >= 12)
		data[S2MPS25_RTC_HOUR] |= S2MPS25_RTC_HOUR_PM;
	data[S2MPS25_RTC_WEEKDAY] = BIT(tm->tm_wday);
	data[S2MPS25_RTC_DATE] = tm->tm_mday;
	data[S2MPS25_RTC_MONTH] = tm->tm_mon + 1;
	data[S2MPS25_RTC_YEAR] = tm->tm_year - 100;
}

/*
 * Alarm 0, as s2m_rtc_read_alarm() and s2m_rtc_set_alarm(): the seven alarm
 * registers, each with ALARM_ENABLE_MASK, then an update with AUDR. Unlike
 * the vendor, which leaves the enable bits set and only masks the
 * interrupt, a disabled alarm has them clear, so it can't go off at all.
 */
static int s2mps25_rtc_read_alarm_regs(struct s2mps25_rtc *rtc, u8 *data)
{
	int ret;

	ret = s2mps25_rtc_update(rtc, S2MPS25_RTC_UPDATE_RUDR);
	if (ret)
		return ret;
	return rtc->acpm->ops->pmic.bulk_read(rtc->acpm, S2MPS25_ACPM_CHAN,
					      S2MPS25_PAGE_RTC,
					      S2MPS25_RTC_REG_A0SEC,
					      S2MPS25_SID, S2MPS25_RTC_NR_REGS,
					      data);
}

static int s2mps25_rtc_write_alarm_regs(struct s2mps25_rtc *rtc, u8 *data,
					bool enabled)
{
	int i, ret;

	for (i = 0; i < S2MPS25_RTC_NR_REGS; i++) {
		if (enabled)
			data[i] |= S2MPS25_RTC_ALARM_EN;
		else
			data[i] &= ~S2MPS25_RTC_ALARM_EN;
	}

	ret = rtc->acpm->ops->pmic.bulk_write(rtc->acpm, S2MPS25_ACPM_CHAN,
					      S2MPS25_PAGE_RTC,
					      S2MPS25_RTC_REG_A0SEC,
					      S2MPS25_SID, S2MPS25_RTC_NR_REGS,
					      data);
	if (ret)
		return ret;
	return s2mps25_rtc_update(rtc, S2MPS25_RTC_UPDATE_AUDR);
}

/* With the lock held */
static int s2mps25_rtc_set_alarm_enabled(struct s2mps25_rtc *rtc, bool enabled)
{
	u8 data[S2MPS25_RTC_NR_REGS];
	int ret;

	ret = s2mps25_rtc_read_alarm_regs(rtc, data);
	if (!ret)
		ret = s2mps25_rtc_write_alarm_regs(rtc, data, enabled);
	if (ret)
		return ret;

	if (enabled && !rtc->alarm_enabled)
		enable_irq(rtc->irq);
	else if (!enabled && rtc->alarm_enabled)
		disable_irq(rtc->irq);
	rtc->alarm_enabled = enabled;
	return 0;
}

static int s2mps25_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct s2mps25_rtc *rtc = dev_get_drvdata(dev);
	u8 data[S2MPS25_RTC_NR_REGS];
	int ret;

	mutex_lock(&rtc->lock);
	ret = s2mps25_rtc_read_alarm_regs(rtc, data);
	alrm->enabled = rtc->alarm_enabled;
	mutex_unlock(&rtc->lock);
	if (ret)
		return ret;

	s2mps25_rtc_data_to_tm(data, &alrm->time);
	alrm->pending = 0;
	return 0;
}

static int s2mps25_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct s2mps25_rtc *rtc = dev_get_drvdata(dev);
	u8 data[S2MPS25_RTC_NR_REGS];
	int ret;

	s2mps25_rtc_tm_to_data(&alrm->time, data);

	mutex_lock(&rtc->lock);
	/* off first, so the old alarm can't match while the new one is written */
	ret = s2mps25_rtc_set_alarm_enabled(rtc, false);
	if (!ret)
		ret = s2mps25_rtc_write_alarm_regs(rtc, data, false);
	if (!ret && alrm->enabled)
		ret = s2mps25_rtc_set_alarm_enabled(rtc, true);
	mutex_unlock(&rtc->lock);

	return ret;
}

static int s2mps25_rtc_alarm_irq_enable(struct device *dev,
					unsigned int enabled)
{
	struct s2mps25_rtc *rtc = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&rtc->lock);
	ret = s2mps25_rtc_set_alarm_enabled(rtc, enabled);
	mutex_unlock(&rtc->lock);

	return ret;
}

/* s2m_rtc_alarm_irq(); a nested thread of the PMIC interrupt */
static irqreturn_t s2mps25_rtc_alarm_irq(int irq, void *data)
{
	struct s2mps25_rtc *rtc = data;

	dev_dbg(rtc->dev, "alarm\n");
	rtc_update_irq(rtc->rtc_dev, 1, RTC_IRQF | RTC_AF);
	pm_wakeup_dev_event(rtc->dev, 500, false);
	return IRQ_HANDLED;
}

static const struct rtc_class_ops s2mps25_rtc_ops = {
	.read_time = s2mps25_rtc_read_time,
	.set_time = s2mps25_rtc_set_time,
};

static const struct rtc_class_ops s2mps25_rtc_alarm_ops = {
	.read_time = s2mps25_rtc_read_time,
	.set_time = s2mps25_rtc_set_time,
	.read_alarm = s2mps25_rtc_read_alarm,
	.set_alarm = s2mps25_rtc_set_alarm,
	.alarm_irq_enable = s2mps25_rtc_alarm_irq_enable,
};

static int s2mps25_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rtc_device *rtc_dev;
	struct s2mps25_rtc *rtc;
	u8 ctrl, update;
	int ret;

	rtc = devm_kzalloc(dev, sizeof(*rtc), GFP_KERNEL);
	if (!rtc)
		return -ENOMEM;

	rtc->dev = dev;
	ret = devm_mutex_init(dev, &rtc->lock);
	if (ret)
		return ret;

	rtc->acpm = devm_acpm_get_by_node(dev, dev->parent->of_node);
	if (IS_ERR(rtc->acpm))
		return dev_err_probe(dev, PTR_ERR(rtc->acpm),
				     "failed to get the ACPM interface\n");

	ret = rtc->acpm->ops->pmic.read_reg(rtc->acpm, S2MPS25_ACPM_CHAN,
					    S2MPS25_PAGE_RTC,
					    S2MPS25_RTC_REG_CTRL, S2MPS25_SID,
					    &ctrl);
	if (!ret)
		ret = rtc->acpm->ops->pmic.read_reg(rtc->acpm,
						    S2MPS25_ACPM_CHAN,
						    S2MPS25_PAGE_RTC,
						    S2MPS25_RTC_REG_UPDATE,
						    S2MPS25_SID, &update);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the RTC\n");

	dev_info(dev, "control 0x%02x, update 0x%02x\n", ctrl, update);

	/*
	 * The vendor driver runs the clock in binary, 24-hour mode (control
	 * register = MODEL24_MASK) and takes anything else to mean the RTC
	 * was reset, upon which it rewrites the control and oscillator
	 * registers. That is left to the stock system.
	 */
	if ((ctrl & S2MPS25_RTC_CTRL_BCD_EN) ||
	    !(ctrl & S2MPS25_RTC_CTRL_MODEL24))
		return dev_err_probe(dev, -ENODEV,
				     "RTC is not in binary 24-hour mode, leaving it alone\n");

	platform_set_drvdata(pdev, rtc);

	/* The alarm's interrupt comes from the s2mps25-keys driver */
	rtc->irq = platform_get_irq_optional(pdev, 0);
	if (rtc->irq == -EPROBE_DEFER)
		return rtc->irq;

	rtc_dev = devm_rtc_allocate_device(dev);
	if (IS_ERR(rtc_dev))
		return PTR_ERR(rtc_dev);
	rtc->rtc_dev = rtc_dev;

	/* A seven-bit year counted from 2000; the vendor driver refuses earlier */
	rtc_dev->range_min = RTC_TIMESTAMP_BEGIN_2000;
	rtc_dev->range_max = RTC_TIMESTAMP_END_2099;
	clear_bit(RTC_FEATURE_UPDATE_INTERRUPT, rtc_dev->features);

	if (rtc->irq > 0) {
		ret = devm_request_threaded_irq(dev, rtc->irq, NULL,
						s2mps25_rtc_alarm_irq,
						IRQF_ONESHOT | IRQF_NO_AUTOEN,
						"rtc-alarm0", rtc);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to request the alarm interrupt\n");
		/* No alarm left over from another system goes off here */
		mutex_lock(&rtc->lock);
		ret = s2mps25_rtc_set_alarm_enabled(rtc, false);
		mutex_unlock(&rtc->lock);
		if (ret)
			return dev_err_probe(dev, ret, "failed to clear alarm 0\n");
		rtc_dev->ops = &s2mps25_rtc_alarm_ops;
		device_init_wakeup(dev, true);
	} else {
		rtc_dev->ops = &s2mps25_rtc_ops;
		clear_bit(RTC_FEATURE_ALARM, rtc_dev->features);
	}

	return devm_rtc_register_device(rtc_dev);
}

static const struct of_device_id s2mps25_rtc_of_match[] = {
	{ .compatible = "samsung,s2mps25-rtc" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mps25_rtc_of_match);

/* An enabled alarm wakes the system (the PMIC interrupt, s2mps25-keys) */
static int s2mps25_rtc_suspend(struct device *dev)
{
	struct s2mps25_rtc *rtc = dev_get_drvdata(dev);

	if (rtc->irq > 0 && device_may_wakeup(dev))
		enable_irq_wake(rtc->irq);
	return 0;
}

static int s2mps25_rtc_resume(struct device *dev)
{
	struct s2mps25_rtc *rtc = dev_get_drvdata(dev);

	if (rtc->irq > 0 && device_may_wakeup(dev))
		disable_irq_wake(rtc->irq);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(s2mps25_rtc_pm_ops, s2mps25_rtc_suspend,
				s2mps25_rtc_resume);

static struct platform_driver s2mps25_rtc_driver = {
	.probe = s2mps25_rtc_probe,
	.driver = {
		.name = "rtc-s2mps25-acpm",
		.of_match_table = s2mps25_rtc_of_match,
		.pm = pm_sleep_ptr(&s2mps25_rtc_pm_ops),
	},
};
module_platform_driver(s2mps25_rtc_driver);

MODULE_DESCRIPTION("Samsung S2MPS25 real-time clock through ACPM");
MODULE_LICENSE("GPL");
