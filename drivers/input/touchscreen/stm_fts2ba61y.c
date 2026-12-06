// SPDX-License-Identifier: GPL-2.0-only
/*
 * STMicroelectronics FTS2BA61Y SPI touchscreen
 *
 * The controller of Samsung's Galaxy S22 panels. This is a minimal driver:
 * it powers the controller up, resets it, starts scanning and reports
 * fingers. It does not update the firmware and does not calibrate.
 *
 * The protocol is from the vendor kernel for Exynos 2200 (GPL-2.0),
 * drivers/input/sec_input/stm/: stm_spi.c for the SPI framing, stm_reg.h
 * for the commands, stm_core.c and stm_fn.c for the sequences and the
 * event layout (stm_dev.h).
 *
 * SPI framing (stm_ts_spi_read, stm_ts_no_lock_spi_write), every exchange
 * in its own chip select frame:
 *  - a register, system or scan command (0xfa, 0xfb, 0xa4, 0xa0) and the
 *    event read (0x87) go out as they are;
 *  - any other command is prefixed with 0xc0;
 *  - a read clocks its header, one dummy byte and then the data in a single
 *    full duplex transfer. The header is the command itself for 0x87 and
 *    0xfb, and 0xd1 0x00 0x00, after the command was written, for the rest.
 *
 * No exchange is longer than 32 bytes, which the Samsung SPI controller
 * driver still moves by polling its FIFO.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/time.h>

/* stm_reg.h: STM_TS_CMD_* and STM_TS_READ_* */
#define FTS_CMD_SENSE_ON		0x10
#define FTS_CMD_READ_DEVICE_ID		0x22
#define FTS_CMD_READ_PANEL_INFO		0x23
#define FTS_CMD_READ_FW_VERSION		0x24
#define FTS_CMD_TOUCHTYPE		0x30
#define FTS_CMD_CLEAR_ALL_EVENT		0x62
#define FTS_CMD_READ_EVENT		0x87
#define FTS_CMD_SCAN_MODE		0xa0
#define FTS_CMD_CUSTOM_W		0xc0
#define FTS_CMD_CUSTOM_R		0xd1
#define FTS_CMD_REG_W			0xfa
#define FTS_CMD_REG_R			0xfb

/* STM_TS_TOUCHTYPE_DEFAULT_ENABLE: touch, palm and wet */
#define FTS_TOUCHTYPE_DEFAULT		(BIT(0) | BIT(5) | BIT(6))
/* STM_TS_SCAN_MODE_DEFAULT: mutual and self sensing */
#define FTS_SCAN_MODE_DEFAULT		BIT(0)

#define FTS_EVENT_SIZE			16
/* Events of one interrupt, MAX_EVENT_COUNT */
#define FTS_MAX_EVENTS			31
#define FTS_MAX_SLOTS			10
/* STM_TS_MAX_X_RESOLUTION, also sec,max_coords in the stock device tree */
#define FTS_MAX_COORD			4096

/* Byte 0 of an event: kind in bits 1:0 */
#define FTS_EVENT_ID(b)			((b) & 0x03)
#define FTS_EID_COORDINATE		0
/* Coordinate event: touch id in bits 5:2, action in bits 7:6 */
#define FTS_COORD_TID(b)		(((b) >> 2) & 0x0f)
#define FTS_COORD_ACTION(b)		((b) >> 6)
#define FTS_ACTION_PRESS		1
#define FTS_ACTION_MOVE			2
#define FTS_ACTION_RELEASE		3
/* Touch types reported as fingers: normal, glove, palm, wet */
#define FTS_TTYPE_FINGER_MASK		(BIT(0) | BIT(3) | BIT(5) | BIT(6))
/* Status event: type in bits 5:2 of byte 0, id in byte 1 */
#define FTS_STATUS_TYPE(b)		(((b) >> 2) & 0x0f)
#define FTS_STATUS_TYPE_INFO		2
#define FTS_INFO_READY			0x00
/* Whole first bytes: command echo and error report */
#define FTS_EVENT_STATUS_REPORT		0x43
#define FTS_EVENT_ERROR_REPORT		0xf3
#define FTS_STATUS_ECHO			0x01
/* Events still queued, in byte 7 of every event */
#define FTS_EVENT_LEFT(b)		((b) & 0x1f)

/* sec_input_power() and TOUCH_POWER_ON_DWORK_TIME */
#define FTS_VDD_DELAY_MS		1
#define FTS_POWER_ON_DELAY_MS		35
#define FTS_POWER_OFF_DELAY_MS		4

#define FTS_XFER_MAX			32
/* Empty interrupts in a row before the line is given up on */
#define FTS_MAX_EMPTY_IRQS		50

struct fts2ba61y {
	struct spi_device *spi;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct regulator *vdd;
	struct regulator *avdd;
	struct mutex lock;	/* serialises SPI exchanges and their buffers */
	u32 raw_max_x;
	u32 raw_max_y;
	unsigned int empty_irqs;
	u8 tx[FTS_XFER_MAX] ____cacheline_aligned;
	u8 rx[FTS_XFER_MAX];
};

static int fts_write(struct fts2ba61y *ts, const u8 *buf, size_t len)
{
	if (len > sizeof(ts->tx))
		return -EINVAL;

	guard(mutex)(&ts->lock);

	memcpy(ts->tx, buf, len);

	return spi_write(ts->spi, ts->tx, len);
}

/* Header, one dummy byte, then @len bytes of data, in one transfer. */
static int fts_read(struct fts2ba61y *ts, const u8 *hdr, size_t hdr_len,
		    u8 *buf, size_t len)
{
	struct spi_transfer xfer = {
		.tx_buf = ts->tx,
		.rx_buf = ts->rx,
		.len = hdr_len + 1 + len,
	};
	int ret;

	if (xfer.len > sizeof(ts->tx))
		return -EINVAL;

	guard(mutex)(&ts->lock);

	memset(ts->tx, 0, xfer.len);
	memcpy(ts->tx, hdr, hdr_len);

	ret = spi_sync_transfer(ts->spi, &xfer, 1);
	if (ret)
		return ret;

	memcpy(buf, &ts->rx[hdr_len + 1], len);

	return 0;
}

/* A command with the custom prefix, and up to two bytes of arguments. */
static int fts_command(struct fts2ba61y *ts, u8 cmd, const u8 *args, size_t len)
{
	u8 buf[4] = { FTS_CMD_CUSTOM_W, cmd };

	if (len > sizeof(buf) - 2)
		return -EINVAL;

	if (len)
		memcpy(&buf[2], args, len);

	return fts_write(ts, buf, len + 2);
}

/* Read the answer to a custom command. */
static int fts_query(struct fts2ba61y *ts, u8 cmd, u8 *buf, size_t len)
{
	static const u8 hdr[] = { FTS_CMD_CUSTOM_R, 0x00, 0x00 };
	int ret;

	ret = fts_command(ts, cmd, NULL, 0);
	if (ret)
		return ret;

	return fts_read(ts, hdr, sizeof(hdr), buf, len);
}

static int fts_read_event(struct fts2ba61y *ts, u8 *event)
{
	static const u8 hdr[] = { FTS_CMD_READ_EVENT };

	return fts_read(ts, hdr, sizeof(hdr), event, FTS_EVENT_SIZE);
}

/*
 * stm_ts_wait_for_ready: after a reset the controller queues an information
 * status event with id "ready".
 */
static int fts_wait_for_ready(struct fts2ba61y *ts)
{
	struct device *dev = &ts->spi->dev;
	unsigned int errors = 0;
	u8 ev[FTS_EVENT_SIZE];
	int tries, ret;

	for (tries = 0; tries < 150; tries++) {
		ret = fts_read_event(ts, ev);
		if (ret)
			return ret;

		if (FTS_STATUS_TYPE(ev[0]) == FTS_STATUS_TYPE_INFO &&
		    ev[1] == FTS_INFO_READY)
			return 0;

		if (ev[0] == 0xff && ev[1] == 0xff && ev[2] == 0xff)
			return dev_err_probe(dev, -ENODEV,
					     "no answer (all ones)\n");

		if (ev[0] == FTS_EVENT_ERROR_REPORT) {
			dev_err(dev, "error event %*ph\n", 8, ev);
			if (++errors > 32)
				return -EIO;
			continue;
		}

		msleep(20);
	}

	return dev_err_probe(dev, -ETIMEDOUT, "not ready, last event %*ph\n",
			     8, ev);
}

/* stm_ts_systemreset: write 0x81 to hardware register 0x20000024. */
static int fts_system_reset(struct fts2ba61y *ts)
{
	static const u8 reset[] = { FTS_CMD_REG_W, 0x20, 0x00, 0x00, 0x24, 0x81 };
	int ret;

	ret = fts_write(ts, reset, sizeof(reset));
	if (ret)
		return ret;

	fsleep(10 * USEC_PER_MSEC);

	return fts_wait_for_ready(ts);
}

/*
 * stm_ts_wait_for_echo_event: the controller answers a command with a status
 * report that repeats up to four of its bytes.
 */
static int fts_command_echo(struct fts2ba61y *ts, const u8 *cmd, size_t len,
			    unsigned int delay_ms)
{
	u8 ev[FTS_EVENT_SIZE];
	int tries, ret;

	if (cmd[0] == FTS_CMD_SCAN_MODE)
		ret = fts_write(ts, cmd, len);
	else
		ret = fts_command(ts, cmd[0], &cmd[1], len - 1);
	if (ret)
		return ret;

	msleep(delay_ms);

	for (tries = 0; tries < 50; tries++) {
		ret = fts_read_event(ts, ev);
		if (ret)
			return ret;

		if (ev[0] == FTS_EVENT_STATUS_REPORT &&
		    ev[1] == FTS_STATUS_ECHO &&
		    !memcmp(&ev[2], cmd, min_t(size_t, len, 4)))
			return 0;

		msleep(20);
	}

	return -ETIMEDOUT;
}

static int fts_identify(struct fts2ba61y *ts)
{
	static const u8 crc[] = { FTS_CMD_REG_R, 0x20, 0x00, 0x00, 0x78 };
	struct device *dev = &ts->spi->dev;
	u32 res_x, res_y;
	u8 buf[11];
	int ret;

	/* stm_ts_fw_corruption_check: CRC status in the low two bits */
	ret = fts_read(ts, crc, sizeof(crc), buf, 1);
	if (ret)
		return ret;
	if (buf[0] & 0x03)
		return dev_err_probe(dev, -EIO, "firmware corrupt, CRC %02x\n",
				     buf[0] & 0x03);

	/* stm_ts_read_chip_id: two letters, then the id */
	ret = fts_query(ts, FTS_CMD_READ_DEVICE_ID, buf, 5);
	if (ret)
		return ret;
	dev_info(dev, "chip id %*ph\n", 5, buf);

	/* stm_ts_get_version_info */
	ret = fts_query(ts, FTS_CMD_READ_FW_VERSION, buf, 9);
	if (ret)
		return ret;
	dev_info(dev, "firmware %02x%02x config %02x%02x main %02x%02x\n",
		 buf[0], buf[1], buf[2], buf[3], buf[5], buf[4]);

	/* stm_ts_get_channel_info: resolution, then the channel counts */
	ret = fts_query(ts, FTS_CMD_READ_PANEL_INFO, buf, 11);
	if (ret)
		return ret;

	res_x = (buf[0] << 8) | buf[1];
	res_y = (buf[2] << 8) | buf[3];
	dev_info(dev, "resolution %ux%u, %u tx %u rx channels\n", res_x, res_y,
		 buf[8], buf[9]);

	if ((!res_x && !res_y && !buf[8] && !buf[9]) ||
	    (res_x == 0xffff && res_y == 0xffff && buf[8] == 0xff &&
	     buf[9] == 0xff))
		return dev_err_probe(dev, -ENODEV, "no panel information\n");

	/* The vendor driver takes the largest coordinates from here. */
	if (res_x && res_x < FTS_MAX_COORD && res_y && res_y < FTS_MAX_COORD) {
		ts->raw_max_x = res_x;
		ts->raw_max_y = res_y;
	}

	return 0;
}

/*
 * The vendor driver's stm_ts_start_device and stm_ts_reinit without their
 * optional features: reset, set the touch types, drop stale events, start
 * scanning and sensing.
 */
static int fts_start(struct fts2ba61y *ts)
{
	static const u8 touchtype[] = { FTS_TOUCHTYPE_DEFAULT, 0x00 };
	static const u8 clear[] = { FTS_CMD_CLEAR_ALL_EVENT };
	static const u8 scan[] = { FTS_CMD_SCAN_MODE, 0x00,
				   FTS_SCAN_MODE_DEFAULT };
	struct device *dev = &ts->spi->dev;
	int ret;

	ret = fts_system_reset(ts);
	if (ret)
		return ret;

	ret = fts_identify(ts);
	if (ret)
		return ret;

	ret = fts_command(ts, FTS_CMD_TOUCHTYPE, touchtype, sizeof(touchtype));
	if (ret)
		return ret;

	fsleep(10 * USEC_PER_MSEC);

	ret = fts_command_echo(ts, clear, sizeof(clear), 100);
	if (ret)
		dev_warn(dev, "no echo for clear events: %d\n", ret);

	ret = fts_command_echo(ts, scan, sizeof(scan), 20);
	if (ret)
		dev_warn(dev, "no echo for scan mode: %d\n", ret);

	return fts_command(ts, FTS_CMD_SENSE_ON, NULL, 0);
}

static void fts_report_coordinate(struct fts2ba61y *ts, const u8 *ev)
{
	struct input_dev *input = ts->input;
	unsigned int tid = FTS_COORD_TID(ev[0]);
	unsigned int action = FTS_COORD_ACTION(ev[0]);
	unsigned int ttype = ((ev[6] >> 6) << 2) | (ev[7] >> 6);
	unsigned int x = (ev[1] << 4) | (ev[3] >> 4);
	unsigned int y = (ev[2] << 4) | (ev[3] & 0x0f);

	if (tid >= FTS_MAX_SLOTS || !(BIT(ttype) & FTS_TTYPE_FINGER_MASK))
		return;

	input_mt_slot(input, tid);

	switch (action) {
	case FTS_ACTION_PRESS:
	case FTS_ACTION_MOVE:
		input_mt_report_slot_state(input, MT_TOOL_FINGER, true);
		/* From the controller's range to the one of the panel. */
		x = min(x, ts->raw_max_x) * (ts->prop.max_x + 1) /
		    (ts->raw_max_x + 1);
		y = min(y, ts->raw_max_y) * (ts->prop.max_y + 1) /
		    (ts->raw_max_y + 1);
		touchscreen_report_pos(input, &ts->prop, x, y, true);
		input_report_abs(input, ABS_MT_TOUCH_MAJOR, ev[4]);
		input_report_abs(input, ABS_MT_TOUCH_MINOR, ev[5]);
		break;
	case FTS_ACTION_RELEASE:
		input_mt_report_slot_inactive(input);
		break;
	}
}

static irqreturn_t fts_irq(int irq, void *data)
{
	struct fts2ba61y *ts = data;
	struct device *dev = &ts->spi->dev;
	u8 ev[FTS_EVENT_SIZE];
	unsigned int left;

	if (fts_read_event(ts, ev))
		return IRQ_HANDLED;

	if (!ev[0]) {
		/* Asserted with nothing to read: do not spin on the level. */
		if (++ts->empty_irqs > FTS_MAX_EMPTY_IRQS) {
			dev_err(dev, "interrupt stuck, disabling it\n");
			disable_irq_nosync(irq);
		}
		return IRQ_HANDLED;
	}
	ts->empty_irqs = 0;

	left = FTS_EVENT_LEFT(ev[7]);
	if (left > FTS_MAX_EVENTS - 1) {
		dev_warn_ratelimited(dev, "event queue overflow\n");
		fts_command(ts, FTS_CMD_CLEAR_ALL_EVENT, NULL, 0);
		input_mt_sync_frame(ts->input);
		input_sync(ts->input);
		return IRQ_HANDLED;
	}

	for (;;) {
		if (FTS_EVENT_ID(ev[0]) == FTS_EID_COORDINATE)
			fts_report_coordinate(ts, ev);
		else
			dev_dbg(dev, "event %*ph\n", FTS_EVENT_SIZE, ev);

		if (!left--)
			break;

		if (fts_read_event(ts, ev) || !ev[0])
			break;
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	return IRQ_HANDLED;
}

static void fts_power_off(void *data)
{
	struct fts2ba61y *ts = data;

	if (ts->avdd)
		regulator_disable(ts->avdd);
	fsleep(FTS_POWER_OFF_DELAY_MS * USEC_PER_MSEC);
	if (ts->vdd)
		regulator_disable(ts->vdd);
}

/* sec_input_power: the 1.8 V supply, 1 ms, then the analog supply. */
static int fts_power_on(struct fts2ba61y *ts)
{
	struct device *dev = &ts->spi->dev;
	int ret;

	if (ts->vdd) {
		ret = regulator_enable(ts->vdd);
		if (ret)
			return dev_err_probe(dev, ret, "enabling vdd\n");
		fsleep(FTS_VDD_DELAY_MS * USEC_PER_MSEC);
	}

	if (ts->avdd) {
		ret = regulator_enable(ts->avdd);
		if (ret) {
			if (ts->vdd)
				regulator_disable(ts->vdd);
			return dev_err_probe(dev, ret, "enabling avdd\n");
		}
	}

	msleep(FTS_POWER_ON_DELAY_MS);

	return devm_add_action_or_reset(dev, fts_power_off, ts);
}

static struct regulator *fts_get_supply(struct device *dev, const char *name)
{
	struct regulator *supply = devm_regulator_get_optional(dev, name);

	return supply == ERR_PTR(-ENODEV) ? NULL : supply;
}

static int fts_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct fts2ba61y *ts;
	struct input_dev *input;
	int ret;

	if (!spi->irq)
		return dev_err_probe(dev, -EINVAL, "no interrupt\n");

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->spi = spi;
	ts->raw_max_x = FTS_MAX_COORD - 1;
	ts->raw_max_y = FTS_MAX_COORD - 1;
	ret = devm_mutex_init(dev, &ts->lock);
	if (ret)
		return ret;

	ts->vdd = fts_get_supply(dev, "vdd");
	if (IS_ERR(ts->vdd))
		return dev_err_probe(dev, PTR_ERR(ts->vdd), "getting vdd\n");

	ts->avdd = fts_get_supply(dev, "avdd");
	if (IS_ERR(ts->avdd))
		return dev_err_probe(dev, PTR_ERR(ts->avdd), "getting avdd\n");

	ret = fts_power_on(ts);
	if (ret)
		return ret;

	ret = fts_start(ts);
	if (ret)
		return dev_err_probe(dev, ret, "starting the controller\n");

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	ts->input = input;
	input->name = "STM FTS2BA61Y Touchscreen";
	input->id.bustype = BUS_SPI;

	input_set_abs_params(input, ABS_MT_POSITION_X, 0, ts->raw_max_x, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, ts->raw_max_y, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);
	/* touchscreen-size-x/y replace the controller's range, if given. */
	touchscreen_parse_properties(input, true, &ts->prop);

	ret = input_mt_init_slots(input, FTS_MAX_SLOTS,
				  INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (ret)
		return ret;

	ret = input_register_device(input);
	if (ret)
		return ret;

	/* The line is low for as long as events are queued. */
	ret = devm_request_threaded_irq(dev, spi->irq, NULL, fts_irq,
					IRQF_ONESHOT, dev_name(dev), ts);
	if (ret)
		return dev_err_probe(dev, ret, "requesting the interrupt\n");

	dev_info(dev, "controller range %ux%u reported as %ux%u\n",
		 ts->raw_max_x + 1, ts->raw_max_y + 1, ts->prop.max_x + 1,
		 ts->prop.max_y + 1);

	return 0;
}

static const struct of_device_id fts_of_match[] = {
	{ .compatible = "st,fts2ba61y" },
	{ }
};
MODULE_DEVICE_TABLE(of, fts_of_match);

static const struct spi_device_id fts_spi_ids[] = {
	{ "fts2ba61y" },
	{ }
};
MODULE_DEVICE_TABLE(spi, fts_spi_ids);

static struct spi_driver fts_driver = {
	.driver = {
		.name = "stm_fts2ba61y",
		.of_match_table = fts_of_match,
	},
	.probe = fts_probe,
	.id_table = fts_spi_ids,
};
module_spi_driver(fts_driver);

MODULE_DESCRIPTION("STMicroelectronics FTS2BA61Y SPI touchscreen driver");
MODULE_LICENSE("GPL");
