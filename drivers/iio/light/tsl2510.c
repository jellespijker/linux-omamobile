// SPDX-License-Identifier: GPL-2.0-only
/*
 * ams TSL2510 ambient light (clear + wideband) sensor
 *
 * Minimal polled driver: the two ALS photodiode channels and a rough lux
 * value. The flicker detector, the FIFO and the interrupt are not used.
 *
 * Registers, bits and the start-up sequence are from Samsung's GPL vendor
 * driver for the Galaxy S22 (drivers/optics/tsl2510.c and tsl2510.h in the
 * s5e9925 kernel): deviceRegisterDefinition[], the _2510_regOptions and
 * _2510_regMasks enums, ams_deviceInit(), ams_deviceSoftReset(),
 * ccb_alsInit(), ams_sensor_mode_set() with sensor_mode 1 ("ALS only, two
 * photodiodes"), ams_devicePollingHandler() and ccb_alsHandle().
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iio/iio.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/units.h>

#define TSL2510_REG_ENABLE		0x80
#define   TSL2510_ENABLE_PON		BIT(0)
#define   TSL2510_ENABLE_AEN		BIT(1)
#define TSL2510_REG_SAMPLE_TIME0	0x83
#define TSL2510_REG_SAMPLE_TIME1	0x84
#define TSL2510_REG_ALS_NR_SAMPLES0	0x85
#define TSL2510_REG_ALS_NR_SAMPLES1	0x86
#define TSL2510_REG_AILT0		0x8a	/* 0x8a-0x8c, low byte first */
#define TSL2510_REG_AIHT0		0x8d	/* 0x8d-0x8f */
#define TSL2510_REG_REVID		0x91
#define TSL2510_REG_ID			0x92
#define   TSL2510_ID			0x5c
#define TSL2510_REG_ALS_STATUS		0x94
#define   TSL2510_ALS_DATA1_SCALED	BIT(1)
#define   TSL2510_ALS_DATA0_SCALED	BIT(2)
#define TSL2510_REG_ALS_DATAL0		0x95	/* data0 L/H, data1 L/H */
#define TSL2510_REG_ALS_STATUS2		0x9b
#define   TSL2510_ALS_GAIN0		GENMASK(3, 0)
#define   TSL2510_ALS_GAIN1		GENMASK(7, 4)
#define TSL2510_REG_STATUS2		0x9d
#define   TSL2510_STATUS2_AVALID	BIT(6)
#define TSL2510_REG_CFG5		0xa6
#define   TSL2510_CFG5_APERS		GENMASK(3, 0)
#define TSL2510_REG_CFG8		0xa9
#define   TSL2510_CFG8_MAX_MOD_GAIN	GENMASK(7, 4)
#define TSL2510_REG_AGC_NR_SAMPLES_LO	0xac
#define TSL2510_REG_AGC_NR_SAMPLES_HI	0xad
#define TSL2510_REG_CONTROL		0xb1
#define   TSL2510_CONTROL_SOFT_RESET	BIT(3)
#define TSL2510_REG_INTENAB		0xba
#define TSL2510_REG_STEP0_MOD_GAINX_L	0xd4
#define   TSL2510_MOD_GAIN0		GENMASK(3, 0)
#define   TSL2510_MOD_GAIN1		GENMASK(7, 4)
#define TSL2510_REG_STEP0_PHDX_SMUX_L	0xdc
#define TSL2510_REG_STEP0_PHDX_SMUX_H	0xdd
#define TSL2510_REG_STEP1_PHDX_SMUX_H	0xdf
#define   TSL2510_AGC_ASAT		GENMASK(7, 4)
#define TSL2510_REG_STEP2_PHDX_SMUX_H	0xe1
#define   TSL2510_AGC_PREDICT		GENMASK(7, 4)
#define TSL2510_REG_MOD_CALIB_CFG0	0xe4
#define TSL2510_REG_MOD_CALIB_CFG2	0xe6
#define   TSL2510_NTH_ITERATION_AGC	BIT(5)

/*
 * Sample time: AMS_SAMPLING_TIME (976 us) in ticks of 1.388889 us
 * (AMS_USEC_PER_TICK), as alsSampleTimeUsToReg() computes it.
 */
#define TSL2510_SAMPLE_TIME_REG		702
#define TSL2510_SAMPLE_US		976
/* Gain codes: 0 is 0.5x, n is 2^(n-1)x (alsGain_conversion[]) */
#define TSL2510_GAIN_16X		5
#define TSL2510_GAIN_4096X		13
/* AMS_AGC_NUM_SAMPLES */
#define TSL2510_AGC_NR_SAMPLES		20
/* Integration time of the vendor driver, AMS_ALS_ATIME */
#define TSL2510_DEFAULT_INT_US		50000
/* Power-up wait after vdd in tsl2510_power_ctrl() */
#define TSL2510_POWER_UP_MS		40

/* amsAlg_als_processData(): coef_a and coef_b, x1000 */
#define TSL2510_COEF_A			61
#define TSL2510_COEF_B			45

static const int tsl2510_int_time_avail[] = {
	0, 25000,
	0, 50000,
	0, 100000,
	0, 200000,
	0, 400000,
};

struct tsl2510 {
	struct regmap *regmap;
	struct device *dev;
	struct regulator_bulk_data supplies[2];
	/* Serialises register access and int_us */
	struct mutex lock;
	unsigned int int_us;
};

static unsigned int tsl2510_nr_samples(unsigned int int_us)
{
	/* alsTimeUsToReg() */
	return int_us / TSL2510_SAMPLE_US - 1;
}

static int tsl2510_set_int_time(struct tsl2510 *tsl, unsigned int int_us)
{
	unsigned int n = tsl2510_nr_samples(int_us);
	int ret;

	ret = regmap_write(tsl->regmap, TSL2510_REG_ALS_NR_SAMPLES0, n & 0xff);
	if (ret)
		return ret;

	return regmap_write(tsl->regmap, TSL2510_REG_ALS_NR_SAMPLES1, n >> 8);
}

static int tsl2510_soft_reset(struct tsl2510 *tsl)
{
	int ret;

	/* ams_deviceSoftReset(): PON must be set for the reset */
	ret = regmap_write(tsl->regmap, TSL2510_REG_ENABLE, TSL2510_ENABLE_PON);
	if (ret)
		return ret;

	ret = regmap_set_bits(tsl->regmap, TSL2510_REG_CONTROL,
			      TSL2510_CONTROL_SOFT_RESET);
	if (ret)
		return ret;

	usleep_range(1000, 1100);

	return regmap_write(tsl->regmap, TSL2510_REG_ENABLE, 0);
}

static int tsl2510_chip_init(struct tsl2510 *tsl)
{
	struct regmap *map = tsl->regmap;
	int ret;

	ret = tsl2510_soft_reset(tsl);
	if (ret)
		return ret;

	ret = regmap_write(map, TSL2510_REG_SAMPLE_TIME0,
			   TSL2510_SAMPLE_TIME_REG & 0xff);
	if (ret)
		return ret;
	ret = regmap_write(map, TSL2510_REG_SAMPLE_TIME1,
			   TSL2510_SAMPLE_TIME_REG >> 8);
	if (ret)
		return ret;

	/* Automatic gain control, as ams_deviceInit() with ctx->agc */
	ret = regmap_set_bits(map, TSL2510_REG_STEP1_PHDX_SMUX_H,
			      TSL2510_AGC_ASAT);
	if (ret)
		return ret;
	ret = regmap_set_bits(map, TSL2510_REG_STEP2_PHDX_SMUX_H,
			      TSL2510_AGC_PREDICT);
	if (ret)
		return ret;
	ret = regmap_write(map, TSL2510_REG_MOD_CALIB_CFG0, 0x01);
	if (ret)
		return ret;
	ret = regmap_set_bits(map, TSL2510_REG_MOD_CALIB_CFG2,
			      TSL2510_NTH_ITERATION_AGC);
	if (ret)
		return ret;
	ret = regmap_update_bits(map, TSL2510_REG_CFG8,
				 TSL2510_CFG8_MAX_MOD_GAIN,
				 FIELD_PREP(TSL2510_CFG8_MAX_MOD_GAIN,
					    TSL2510_GAIN_4096X));
	if (ret)
		return ret;
	ret = regmap_write(map, TSL2510_REG_AGC_NR_SAMPLES_LO,
			   (TSL2510_AGC_NR_SAMPLES - 1) & 0xff);
	if (ret)
		return ret;
	ret = regmap_write(map, TSL2510_REG_AGC_NR_SAMPLES_HI,
			   (TSL2510_AGC_NR_SAMPLES - 1) >> 8);
	if (ret)
		return ret;

	/* Two photodiodes, clear and wideband: AMS_ALS_SENSOR_2PD_TURNON */
	ret = regmap_write(map, TSL2510_REG_STEP0_PHDX_SMUX_L, 0x06);
	if (ret)
		return ret;
	ret = regmap_write(map, TSL2510_REG_STEP0_PHDX_SMUX_H, 0x00);
	if (ret)
		return ret;

	/* ccb_alsInit() for sensor_mode 1 */
	ret = tsl2510_set_int_time(tsl, tsl->int_us);
	if (ret)
		return ret;
	ret = regmap_update_bits(map, TSL2510_REG_CFG5, TSL2510_CFG5_APERS, 0);
	if (ret)
		return ret;
	ret = regmap_bulk_write(map, TSL2510_REG_AILT0,
				(u8[]){ 0xff, 0xff, 0xff }, 3);
	if (ret)
		return ret;
	ret = regmap_bulk_write(map, TSL2510_REG_AIHT0,
				(u8[]){ 0x00, 0x00, 0x00 }, 3);
	if (ret)
		return ret;
	ret = regmap_write(map, TSL2510_REG_STEP0_MOD_GAINX_L,
			   FIELD_PREP(TSL2510_MOD_GAIN0, TSL2510_GAIN_16X) |
			   FIELD_PREP(TSL2510_MOD_GAIN1, TSL2510_GAIN_16X));
	if (ret)
		return ret;

	/* Polled: no interrupt sources */
	ret = regmap_write(map, TSL2510_REG_INTENAB, 0);
	if (ret)
		return ret;

	return regmap_write(map, TSL2510_REG_ENABLE,
			    TSL2510_ENABLE_PON | TSL2510_ENABLE_AEN);
}

static int tsl2510_power_on(struct tsl2510 *tsl)
{
	int ret;

	/* vbus (I/O) before vdd, as tsl2510_power_ctrl() */
	ret = regulator_enable(tsl->supplies[0].consumer);
	if (ret)
		return ret;

	ret = regulator_enable(tsl->supplies[1].consumer);
	if (ret) {
		regulator_disable(tsl->supplies[0].consumer);
		return ret;
	}

	msleep(TSL2510_POWER_UP_MS);

	return 0;
}

static void tsl2510_power_off(struct tsl2510 *tsl)
{
	regulator_disable(tsl->supplies[1].consumer);
	regulator_disable(tsl->supplies[0].consumer);
}

/*
 * One channel's count with the gain divided out, as ccb_alsHandle():
 * an unscaled value is shifted up by four bits, then the count is
 * multiplied by two and divided by 2^code. The result is kept 2^12 times
 * larger than the vendor's, so that high gains keep their low bits.
 */
static u64 tsl2510_normalise(u16 data, bool scaled, unsigned int code)
{
	u64 v = data;

	if (!scaled)
		v <<= 4;

	return (v << 13) >> code;
}

static int tsl2510_measure(struct tsl2510 *tsl, u64 *clear, u64 *wide,
			   unsigned int *gain0, unsigned int *gain1)
{
	unsigned int status, als_status, als_status2;
	__le16 data[2];
	int ret;

	/* Up to three integration periods, for the gain control to settle */
	ret = regmap_read_poll_timeout(tsl->regmap, TSL2510_REG_STATUS2, status,
				       status & TSL2510_STATUS2_AVALID,
				       5000, 3 * tsl->int_us + 50000);
	if (ret)
		return ret;

	ret = regmap_read(tsl->regmap, TSL2510_REG_ALS_STATUS, &als_status);
	if (ret)
		return ret;
	ret = regmap_read(tsl->regmap, TSL2510_REG_ALS_STATUS2, &als_status2);
	if (ret)
		return ret;
	ret = regmap_bulk_read(tsl->regmap, TSL2510_REG_ALS_DATAL0, data,
			       sizeof(data));
	if (ret)
		return ret;

	*gain0 = FIELD_GET(TSL2510_ALS_GAIN0, als_status2);
	*gain1 = FIELD_GET(TSL2510_ALS_GAIN1, als_status2);
	*clear = tsl2510_normalise(le16_to_cpu(data[0]),
				   als_status & TSL2510_ALS_DATA0_SCALED,
				   *gain0);
	*wide = tsl2510_normalise(le16_to_cpu(data[1]),
				  als_status & TSL2510_ALS_DATA1_SCALED,
				  *gain1);

	return 0;
}

/*
 * amsAlg_als_processData(), the only lux formula in the vendor driver,
 * on counts scaled to its 50 ms integration time. The vendor driver only
 * logs the result; Samsung's userspace calibrates. Treat it as a relative
 * light level, not as calibrated lux: the sensor sits behind the back
 * glass.
 */
static u64 tsl2510_lux(struct tsl2510 *tsl, u64 clear, u64 wide)
{
	u64 c, w, ratio;

	/* Back to the vendor's units, at 50 ms */
	c = div_u64(clear * TSL2510_DEFAULT_INT_US, tsl->int_us) >> 12;
	w = div_u64(wide * TSL2510_DEFAULT_INT_US, tsl->int_us) >> 12;

	ratio = w ? div64_u64(c, w) : 15;
	if (ratio > 15)
		ratio = 15;

	if (!ratio)
		return (c * (div64_u64(TSL2510_COEF_A * c, w) +
			     TSL2510_COEF_B)) >> 10;

	return (c * (TSL2510_COEF_A * ratio + TSL2510_COEF_B)) >> 10;
}

/* Gain code to IIO_VAL_INT_PLUS_MICRO */
static void tsl2510_gain_val(unsigned int code, int *val, int *val2)
{
	if (code == 0) {
		*val = 0;
		*val2 = 500000;
	} else {
		*val = 1 << (code - 1);
		*val2 = 0;
	}
}

enum {
	TSL2510_CH_LUX,
	TSL2510_CH_CLEAR,
	TSL2510_CH_WIDE,
};

static int tsl2510_read_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan,
			    int *val, int *val2, long mask)
{
	struct tsl2510 *tsl = iio_priv(indio_dev);
	unsigned int gain0, gain1;
	u64 clear, wide;
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_INT_TIME:
		*val = 0;
		*val2 = tsl->int_us;
		return IIO_VAL_INT_PLUS_MICRO;
	case IIO_CHAN_INFO_RAW:
	case IIO_CHAN_INFO_PROCESSED:
	case IIO_CHAN_INFO_HARDWAREGAIN:
		break;
	default:
		return -EINVAL;
	}

	ret = pm_runtime_resume_and_get(tsl->dev);
	if (ret)
		return ret;

	mutex_lock(&tsl->lock);
	ret = tsl2510_measure(tsl, &clear, &wide, &gain0, &gain1);
	mutex_unlock(&tsl->lock);

	pm_runtime_put_autosuspend(tsl->dev);

	if (ret)
		return ret;

	switch (mask) {
	case IIO_CHAN_INFO_PROCESSED:
		*val = min_t(u64, tsl2510_lux(tsl, clear, wide), INT_MAX);
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_RAW:
		/* The vendor driver's units (its AdcClear / AdcWb) */
		*val = min_t(u64, (chan->address == TSL2510_CH_CLEAR ?
				   clear : wide) >> 12, INT_MAX);
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_HARDWAREGAIN:
		tsl2510_gain_val(chan->address == TSL2510_CH_CLEAR ?
				 gain0 : gain1, val, val2);
		return IIO_VAL_INT_PLUS_MICRO;
	default:
		return -EINVAL;
	}
}

static int tsl2510_write_raw(struct iio_dev *indio_dev,
			     struct iio_chan_spec const *chan,
			     int val, int val2, long mask)
{
	struct tsl2510 *tsl = iio_priv(indio_dev);
	unsigned int i;
	int ret;

	if (mask != IIO_CHAN_INFO_INT_TIME || val != 0)
		return -EINVAL;

	for (i = 1; i < ARRAY_SIZE(tsl2510_int_time_avail); i += 2)
		if (tsl2510_int_time_avail[i] == val2)
			break;
	if (i >= ARRAY_SIZE(tsl2510_int_time_avail))
		return -EINVAL;

	ret = pm_runtime_resume_and_get(tsl->dev);
	if (ret)
		return ret;

	mutex_lock(&tsl->lock);
	/* The sequencer takes the new count while ALS is off */
	ret = regmap_clear_bits(tsl->regmap, TSL2510_REG_ENABLE,
				TSL2510_ENABLE_AEN);
	if (!ret)
		ret = tsl2510_set_int_time(tsl, val2);
	if (!ret) {
		tsl->int_us = val2;
		ret = regmap_set_bits(tsl->regmap, TSL2510_REG_ENABLE,
				      TSL2510_ENABLE_AEN);
	}
	mutex_unlock(&tsl->lock);

	pm_runtime_put_autosuspend(tsl->dev);

	return ret;
}

static int tsl2510_write_raw_get_fmt(struct iio_dev *indio_dev,
				     struct iio_chan_spec const *chan,
				     long mask)
{
	return IIO_VAL_INT_PLUS_MICRO;
}

static int tsl2510_read_avail(struct iio_dev *indio_dev,
			      struct iio_chan_spec const *chan,
			      const int **vals, int *type, int *length,
			      long mask)
{
	if (mask != IIO_CHAN_INFO_INT_TIME)
		return -EINVAL;

	*vals = tsl2510_int_time_avail;
	*type = IIO_VAL_INT_PLUS_MICRO;
	*length = ARRAY_SIZE(tsl2510_int_time_avail);

	return IIO_AVAIL_LIST;
}

static const struct iio_info tsl2510_info = {
	.read_raw = tsl2510_read_raw,
	.write_raw = tsl2510_write_raw,
	.write_raw_get_fmt = tsl2510_write_raw_get_fmt,
	.read_avail = tsl2510_read_avail,
};

static const struct iio_chan_spec tsl2510_channels[] = {
	{
		.type = IIO_LIGHT,
		.address = TSL2510_CH_LUX,
		.info_mask_separate = BIT(IIO_CHAN_INFO_PROCESSED),
		.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_INT_TIME),
		.info_mask_shared_by_all_available = BIT(IIO_CHAN_INFO_INT_TIME),
	},
	{
		.type = IIO_INTENSITY,
		.address = TSL2510_CH_CLEAR,
		.modified = 1,
		.channel2 = IIO_MOD_LIGHT_CLEAR,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_HARDWAREGAIN),
		.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_INT_TIME),
		.info_mask_shared_by_all_available = BIT(IIO_CHAN_INFO_INT_TIME),
	},
	{
		/* Wideband: visible and infrared */
		.type = IIO_INTENSITY,
		.address = TSL2510_CH_WIDE,
		.modified = 1,
		.channel2 = IIO_MOD_LIGHT_BOTH,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_HARDWAREGAIN),
		.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_INT_TIME),
		.info_mask_shared_by_all_available = BIT(IIO_CHAN_INFO_INT_TIME),
	},
};

static const struct regmap_config tsl2510_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
};

static int tsl2510_runtime_suspend(struct device *dev)
{
	struct tsl2510 *tsl = iio_priv(dev_get_drvdata(dev));

	regmap_write(tsl->regmap, TSL2510_REG_ENABLE, 0);
	tsl2510_power_off(tsl);

	return 0;
}

static int tsl2510_runtime_resume(struct device *dev)
{
	struct tsl2510 *tsl = iio_priv(dev_get_drvdata(dev));
	int ret;

	ret = tsl2510_power_on(tsl);
	if (ret)
		return ret;

	mutex_lock(&tsl->lock);
	ret = tsl2510_chip_init(tsl);
	mutex_unlock(&tsl->lock);
	if (ret)
		tsl2510_power_off(tsl);

	return ret;
}

static void tsl2510_disable(void *data)
{
	struct tsl2510 *tsl = data;

	/* Runtime PM is disabled by now; power off unless it already did */
	if (pm_runtime_status_suspended(tsl->dev))
		return;

	regmap_write(tsl->regmap, TSL2510_REG_ENABLE, 0);
	tsl2510_power_off(tsl);
	pm_runtime_set_suspended(tsl->dev);
}

static int tsl2510_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	unsigned int id, rev;
	struct tsl2510 *tsl;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*tsl));
	if (!indio_dev)
		return -ENOMEM;

	tsl = iio_priv(indio_dev);
	tsl->dev = dev;
	tsl->int_us = TSL2510_DEFAULT_INT_US;
	i2c_set_clientdata(client, indio_dev);

	ret = devm_mutex_init(dev, &tsl->lock);
	if (ret)
		return ret;

	tsl->regmap = devm_regmap_init_i2c(client, &tsl2510_regmap_config);
	if (IS_ERR(tsl->regmap))
		return dev_err_probe(dev, PTR_ERR(tsl->regmap),
				     "failed to set up regmap\n");

	tsl->supplies[0].supply = "vddio";
	tsl->supplies[1].supply = "vdd";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(tsl->supplies),
				      tsl->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ret = tsl2510_power_on(tsl);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = regmap_read(tsl->regmap, TSL2510_REG_ID, &id);
	if (!ret)
		ret = regmap_read(tsl->regmap, TSL2510_REG_REVID, &rev);
	if (ret) {
		tsl2510_power_off(tsl);
		return dev_err_probe(dev, ret, "failed to read the chip id\n");
	}
	if (id != TSL2510_ID) {
		tsl2510_power_off(tsl);
		return dev_err_probe(dev, -ENODEV,
				     "unknown chip id 0x%02x\n", id);
	}
	dev_info(dev, "TSL2510 revision 0x%02x%s\n", rev,
		 (rev & 0x10) ? "" : " (untrimmed)");

	ret = tsl2510_chip_init(tsl);
	if (ret) {
		tsl2510_power_off(tsl);
		return dev_err_probe(dev, ret, "failed to initialise\n");
	}

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	ret = devm_add_action_or_reset(dev, tsl2510_disable, tsl);
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;
	pm_runtime_set_autosuspend_delay(dev, 5000);
	pm_runtime_use_autosuspend(dev);

	indio_dev->name = "tsl2510";
	indio_dev->info = &tsl2510_info;
	indio_dev->channels = tsl2510_channels;
	indio_dev->num_channels = ARRAY_SIZE(tsl2510_channels);
	indio_dev->modes = INDIO_DIRECT_MODE;

	ret = devm_iio_device_register(dev, indio_dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register\n");

	pm_runtime_put_autosuspend(dev);

	return 0;
}

static DEFINE_RUNTIME_DEV_PM_OPS(tsl2510_pm_ops, tsl2510_runtime_suspend,
				 tsl2510_runtime_resume, NULL);

static const struct i2c_device_id tsl2510_id[] = {
	{ "tsl2510" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, tsl2510_id);

static const struct of_device_id tsl2510_of_match[] = {
	{ .compatible = "ams,tsl2510" },
	{ }
};
MODULE_DEVICE_TABLE(of, tsl2510_of_match);

static struct i2c_driver tsl2510_driver = {
	.driver = {
		.name = "tsl2510",
		.of_match_table = tsl2510_of_match,
		.pm = pm_ptr(&tsl2510_pm_ops),
	},
	.probe = tsl2510_probe,
	.id_table = tsl2510_id,
};
module_i2c_driver(tsl2510_driver);

MODULE_DESCRIPTION("ams TSL2510 ambient light sensor");
MODULE_LICENSE("GPL");
