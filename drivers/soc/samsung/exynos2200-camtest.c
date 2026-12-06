// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 2200 (Galaxy S22) front camera power-up and chip-ID test (C1)
 *
 * Bring-up only, before there is an IMX374 driver. It binds to the front
 * sensor's I2C device (hsi2c_7 @ 0x10) when loaded with bind=1 and powers
 * the module up in the stock order, then reads its identification
 * registers, then powers it down again in the stock order.
 *
 * Stock power-up, is_sensor_imx374 power_seq scenario_normal_on in the
 * phone's device tree overlay (dtbo7.dts:9978-10027; the same in the GPL
 * source vendor/mcd/rsv/module_imx374.dtsi). Each step is followed by
 * udelay(<delay>) in exynos_is_module_pin_control() (setup-is-module.c),
 * and each regulator by its enable time (S2MPB02_ENABLE_TIME_LDO 180 us,
 * _BUCK 100 us) in the regulator core:
 *
 *   step  stock node                       here
 *    2     5 S2MPB02_BUCK2 on (shared)     buck2-supply    1.30 V
 *    3    10 VDDAF_2.8V_VT on              vddaf-supply    2.80 V  LDO16
 *    4    20 VDDA_2.8V_VT on               vdda-supply     2.80 V  LDO15
 *    5    30 VDDIO_1.8V_VT on              vddio-supply    1.80 V  LDO9
 *    6    40 VDDD_1.05V_VT on, 1 us        vddd-supply     1.05 V  LDO5
 *    7    50 on_i2c                        hsi2c_7 pads "on_i2c"
 *    8    60 rst_high gpg0-1               reset-gpios released (high)
 *    9    70 pin2 = sensor_mclk0_fn        pinctrl "mclk-fn" (gpg1-0 fn 2)
 *   10    80 MCLK on, 11500 us             CIS_CLK0 19.2 MHz + its Q-channel
 *   11    rev check (is-cis.c)             read 0x0000 (16 bit), 0x0002,
 *                                          0x0016 (16 bit)
 *   12    imx374 cis_check_rev_on_init     only with otp_rev=1: write
 *                                          0x0a02=0x5f, 0x0a00=0x01, read
 *                                          0x0a1e (stock rev_reg: 0x40)
 *
 * Step 1 only reads: it checks every supply's voltage against the stock
 * value in the table below and stops if one differs. Stock power-down,
 * scenario_normal_off (dtbo7.dts:10029-10089), is done for every step that
 * was done: MCLK off (1 us), pin1 = sensor_mclk0_out (gpg1-0 output, pull
 * down), reset low, off_i2c, then VDDAF, VDDD, VDDA, VDDIO, BUCK2 off.
 *
 * MCLK: the stock sensor node has mclk_ch 0, mclk_freq 19200 (kHz); stock
 * turns it on with the "DOUT_DIV_CLKCMU_CIS_CLK<ch>" rate and gate and
 * "GATE_DFTMUX_CMU_QCH_CIS_CLK<ch>" (the pattern of setup-is-sensor.c
 * exynos*_is_sensor_mclk_on, and the exynos_is clock-names in base0.dts).
 * The divider is the clock given here; the Q-channel gate is
 * DMYQCH_CON_DFTMUX_CMU_QCH_CIS_CLK0 at CMU_TOP + 0x3004 (vendor
 * cmucal-sfr.c: ENABLE bit 0, CLOCK_REQ bit 1), which the vendor turns on
 * by clearing ENABLE and setting CLOCK_REQ (composite.c cal_vclk_enable:
 * cal_qch_init(id, 0), then ra.c ra_req_enable_qch(clk, 1)) and off by
 * clearing CLOCK_REQ. Nothing in mainline owns that register.
 *
 * Parameters: bind (must be 1 to do anything), stop_after (last step,
 * default 11), otp_rev, hold_ms (wait at the last step before powering
 * down), keep (stay powered until unbind, e.g. for a bus scan from user
 * space), trace_delay_ms (announce each step and wait before it), and for
 * diagnosis: bb (switch the buck-boost on first, as stock has it on from
 * boot), mclk_first (clock before reset), id_delay_ms, id_addr,
 * id_retries. The CMU, the pads and the USI mode are logged at probe, after
 * MCLK on and before the ID reads. The sensor is only ever read, except for step
 * 12, which repeats the two writes the stock driver does to read its OTP
 * revision.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/pinctrl/consumer.h>
#include <linux/regulator/consumer.h>

static bool bind;
module_param(bind, bool, 0444);
MODULE_PARM_DESC(bind, "Bind to the sensor and run the sequence (default 0: do nothing)");

static unsigned int stop_after = 11;
module_param(stop_after, uint, 0444);
MODULE_PARM_DESC(stop_after, "Last step to run, 0-12 (default 11: chip ID)");

static bool otp_rev;
module_param(otp_rev, bool, 0444);
MODULE_PARM_DESC(otp_rev, "Allow step 12: the stock OTP revision read (two sensor writes)");

static unsigned int hold_ms;
module_param(hold_ms, uint, 0444);
MODULE_PARM_DESC(hold_ms, "Wait this long at the last step before powering down");

static bool keep;
module_param(keep, bool, 0444);
MODULE_PARM_DESC(keep, "Stay powered at the last step until the module is removed");

static bool bb;
module_param(bb, bool, 0444);
MODULE_PARM_DESC(bb, "Switch the S2MPB02 buck-boost (bb-supply, stock 3.4 V, always on in stock) on before BUCK2");

static bool mclk_first;
module_param(mclk_first, bool, 0444);
MODULE_PARM_DESC(mclk_first, "Start MCLK before releasing reset (stock releases reset first)");

static unsigned int id_delay_ms;
module_param(id_delay_ms, uint, 0444);
MODULE_PARM_DESC(id_delay_ms, "Extra wait before the chip-ID reads, in ms");

static unsigned int id_addr;
module_param(id_addr, uint, 0444);
MODULE_PARM_DESC(id_addr, "7-bit address for the chip-ID reads (default: the DT address, 0x10)");

static unsigned int id_retries = 5;
module_param(id_retries, uint, 0444);
MODULE_PARM_DESC(id_retries, "Tries per ID register, 10 ms apart (stock sensor_cis_check_rev: 5)");

static unsigned int trace_delay_ms;
module_param(trace_delay_ms, uint, 0644);
MODULE_PARM_DESC(trace_delay_ms, "Announce each step and wait this many ms before it (0: off)");

/* CMU_TOP offsets, vendor cal-if/s5e9925/cmucal/cmucal-sfr.c */
#define CMU_TOP_MUX_CIS_CLK0	0x1080
#define CMU_TOP_DIV_CIS_CLK0	0x18e0
#define CMU_TOP_GATE_CIS_CLK0	0x2030
#define CMU_TOP_QCH_CIS_CLK0	0x3004
#define QCH_ENABLE		BIT(0)
#define QCH_CLOCK_REQ		BIT(1)

#define MCLK_RATE		19200000	/* mclk_freq = <0x4b00> kHz */
#define MCLK_DELAY_US		11500		/* scenario_normal_on 80: 0x2cec */
#define VDDD_DELAY_US		1		/* scenario_normal_on 40 */
#define BB_UV			3400000		/* dtbo7.dts S2MPB02_BB 0x33e140 */

enum camtest_supply { SUP_BUCK2, SUP_VDDAF, SUP_VDDA, SUP_VDDIO, SUP_VDDD, SUP_NR };

/*
 * Stock voltages: the S2MPB02 regulator nodes of dtbo7.dts:7604-7698
 * (regulator-min/max-microvolt, equal for each), named by the pname the
 * power sequence uses.
 */
static const struct {
	const char *id;
	const char *stock_name;
	int uV;
} camtest_supplies[SUP_NR] = {
	[SUP_BUCK2] = { "buck2", "S2MPB02_BUCK2 (buck2)", 1300000 },
	[SUP_VDDAF] = { "vddaf", "VDDAF_2.8V_VT (ldo16)", 2800000 },
	[SUP_VDDA]  = { "vdda",  "VDDA_2.8V_VT (ldo15)",  2800000 },
	[SUP_VDDIO] = { "vddio", "VDDIO_1.8V_VT (ldo9)",  1800000 },
	[SUP_VDDD]  = { "vddd",  "VDDD_1.05V_VT (ldo5)",  1050000 },
};

/* Stock power-down order of the supplies (scenario_normal_off 70-140) */
static const enum camtest_supply camtest_off_order[SUP_NR] = {
	SUP_VDDAF, SUP_VDDD, SUP_VDDA, SUP_VDDIO, SUP_BUCK2,
};

struct camtest {
	struct device *dev;
	struct i2c_client *client;

	struct regulator *supply[SUP_NR];
	bool supply_on[SUP_NR];

	struct pinctrl *bus_pinctrl;	/* hsi2c_7's own pinctrl */
	struct pinctrl_state *bus_on;
	struct pinctrl_state *bus_off;
	bool bus_is_on;

	struct gpio_desc *reset;
	bool reset_released;

	struct pinctrl *pinctrl;
	struct pinctrl_state *mclk_fn;
	struct pinctrl_state *mclk_out;
	bool mclk_pad_fn;

	struct regulator *bb;
	bool bb_on;

	struct clk *mclk;
	void __iomem *cmu_top;
	void __iomem *gpio_peric0;	/* pinctrl_peric0: gpg1 */
	void __iomem *gpio_peric2;	/* pinctrl_peric2: gpp3, gpg0 */
	void __iomem *usi_mode;		/* SYSREG_PERIC2 USI03 I2C mode */
	bool mclk_on;

	unsigned int done;		/* last step done */
};

static void camtest_step(struct camtest *ct, unsigned int step, const char *what)
{
	unsigned int ms = READ_ONCE(trace_delay_ms);

	dev_info(ct->dev, "step %u: %s\n", step, what);
	if (ms)
		msleep(ms);
}

static void camtest_log_cmu(struct camtest *ct, const char *when)
{
	dev_info(ct->dev, "CMU_TOP %s: MUX_CIS_CLK0 0x%08x DIV 0x%08x GATE 0x%08x QCH 0x%08x\n",
		 when,
		 readl(ct->cmu_top + CMU_TOP_MUX_CIS_CLK0),
		 readl(ct->cmu_top + CMU_TOP_DIV_CIS_CLK0),
		 readl(ct->cmu_top + CMU_TOP_GATE_CIS_CLK0),
		 readl(ct->cmu_top + CMU_TOP_QCH_CIS_CLK0));
}

/*
 * GPIO bank registers (CON, DAT, PUD, DRV at +0/+4/+8/+0xc; offsets from
 * pinctrl-exynos-arm64.c exynos2200_pin_banks5/7): gpg1 0x100 in PERIC0
 * (MCLK0 = pin 0, CON nibble 2 = CIS_CLK0), gpp3 0x060 and gpg0 0x1c0 in
 * PERIC2 (hsi2c_7 = gpp3 pins 2/3, CON nibble 3 = I2C; reset = gpg0 pin 1).
 * USI03_I2C mode register: SYSREG_PERIC2 + 0x201c (usi3_i2c samsung,sysreg).
 */
static void camtest_log_pads(struct camtest *ct, const char *when)
{
	void __iomem *g1 = ct->gpio_peric0 + 0x100;
	void __iomem *p3 = ct->gpio_peric2 + 0x060;
	void __iomem *g0 = ct->gpio_peric2 + 0x1c0;

	dev_info(ct->dev,
		 "pads %s: gpg1 CON 0x%08x DAT 0x%02x PUD 0x%08x | gpp3 CON 0x%08x DAT 0x%02x PUD 0x%08x | gpg0 CON 0x%08x DAT 0x%02x | USI03 mode 0x%08x\n",
		 when, readl(g1), readl(g1 + 4) & 0xff, readl(g1 + 8),
		 readl(p3), readl(p3 + 4) & 0xff, readl(p3 + 8),
		 readl(g0), readl(g0 + 4) & 0xff, readl(ct->usi_mode));
}

static void camtest_qch(struct camtest *ct, bool on)
{
	u32 val = readl(ct->cmu_top + CMU_TOP_QCH_CIS_CLK0);

	if (on)
		val = (val & ~QCH_ENABLE) | QCH_CLOCK_REQ;
	else
		val &= ~QCH_CLOCK_REQ;
	writel(val, ct->cmu_top + CMU_TOP_QCH_CIS_CLK0);
}

/* A CCI read: 16-bit register address, 8- or 16-bit value, big-endian */
static int camtest_read(struct camtest *ct, u16 reg, unsigned int bytes, u32 *val)
{
	u16 dev_addr = id_addr ? id_addr : ct->client->addr;
	u8 addr[2] = { reg >> 8, reg & 0xff };
	u8 data[2] = { };
	struct i2c_msg msgs[2] = {
		{ .addr = dev_addr, .len = 2, .buf = addr },
		{ .addr = dev_addr, .flags = I2C_M_RD, .len = bytes, .buf = data },
	};
	unsigned int tries = max(id_retries, 1U);
	int ret;

	while (tries--) {
		ret = i2c_transfer(ct->client->adapter, msgs, 2);
		if (ret == 2)
			break;
		if (tries)
			usleep_range(10000, 11000);
	}
	if (ret != 2)
		return ret < 0 ? ret : -EIO;

	*val = bytes == 2 ? (data[0] << 8 | data[1]) : data[0];
	return 0;
}

static int camtest_write8(struct camtest *ct, u16 reg, u8 val)
{
	u8 buf[3] = { reg >> 8, reg & 0xff, val };
	int ret;

	ret = i2c_master_send(ct->client, buf, sizeof(buf));
	if (ret != sizeof(buf))
		return ret < 0 ? ret : -EIO;
	return 0;
}

static int camtest_check_voltages(struct camtest *ct)
{
	int i, uV, bad = 0;

	for (i = 0; i < SUP_NR; i++) {
		uV = regulator_get_voltage(ct->supply[i]);
		dev_info(ct->dev, "%s: %d uV (stock %d uV)\n",
			 camtest_supplies[i].stock_name, uV, camtest_supplies[i].uV);
		if (uV != camtest_supplies[i].uV) {
			dev_err(ct->dev, "%s is not at the stock voltage: stopping\n",
				camtest_supplies[i].stock_name);
			bad++;
		}
	}

	return bad ? -EINVAL : 0;
}

static int camtest_supply_on(struct camtest *ct, enum camtest_supply s)
{
	int ret, uV;

	/* Checked again right before it is switched on */
	uV = regulator_get_voltage(ct->supply[s]);
	if (uV != camtest_supplies[s].uV) {
		dev_err(ct->dev, "%s at %d uV, not %d: not enabling\n",
			camtest_supplies[s].stock_name, uV, camtest_supplies[s].uV);
		return -EINVAL;
	}

	ret = regulator_enable(ct->supply[s]);
	if (ret) {
		dev_err(ct->dev, "%s enable failed: %d\n",
			camtest_supplies[s].stock_name, ret);
		return ret;
	}
	ct->supply_on[s] = true;
	dev_info(ct->dev, "%s on\n", camtest_supplies[s].stock_name);

	return 0;
}

static int camtest_mclk_on(struct camtest *ct)
{
	unsigned long rate;
	int ret;

	rate = clk_get_rate(ct->mclk);
	if (rate != MCLK_RATE) {
		dev_err(ct->dev, "mclk at %lu Hz, not %u: not enabling\n",
			rate, MCLK_RATE);
		return -EINVAL;
	}

	ret = clk_prepare_enable(ct->mclk);
	if (ret) {
		dev_err(ct->dev, "mclk enable failed: %d\n", ret);
		return ret;
	}
	camtest_qch(ct, true);
	ct->mclk_on = true;
	camtest_log_cmu(ct, "mclk on");
	camtest_log_pads(ct, "mclk on");
	dev_info(ct->dev, "mclk on at %lu Hz (clk_get_rate after enable: %lu)\n",
		 rate, clk_get_rate(ct->mclk));
	fsleep(MCLK_DELAY_US);

	return 0;
}

static void camtest_read_ids(struct camtest *ct)
{
	static const struct { u16 reg; unsigned int bytes; const char *name; } ids[] = {
		{ 0x0000, 2, "model_id (is-cis-imx374.c sensor_imx374_setfile)" },
		{ 0x0002, 1, "revision_number" },
		{ 0x0016, 2, "0x0016 (SMIA model_id, for comparison)" },
	};
	u32 val;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(ids); i++) {
		ret = camtest_read(ct, ids[i].reg, ids[i].bytes, &val);
		if (ret)
			dev_err(ct->dev, "read 0x%04x %s failed: %d\n",
				ids[i].reg, ids[i].name, ret);
		else
			dev_info(ct->dev, "read 0x%04x %s = 0x%0*x\n", ids[i].reg,
				 ids[i].name, ids[i].bytes * 2, val);
	}
}

static void camtest_otp_rev(struct camtest *ct)
{
	u32 val;
	int ret;

	/* sensor_imx374_cis_check_rev_on_init, then rev_reg <0xa1e 1 0x40> */
	ret = camtest_write8(ct, 0x0a02, 0x5f);
	if (!ret)
		ret = camtest_write8(ct, 0x0a00, 0x01);
	if (!ret)
		ret = camtest_read(ct, 0x0a1e, 1, &val);
	if (ret)
		dev_err(ct->dev, "OTP revision read failed: %d\n", ret);
	else
		dev_info(ct->dev, "OTP revision 0x0a1e = 0x%02x (stock accepts 0x40)\n", val);
}

/* Stock scenario_normal_off, for whatever was turned on */
static void camtest_power_down(struct camtest *ct)
{
	int i;

	if (ct->mclk_on) {
		camtest_step(ct, 10, "off: MCLK off");
		camtest_qch(ct, false);
		clk_disable_unprepare(ct->mclk);
		ct->mclk_on = false;
		camtest_log_cmu(ct, "mclk off");
		udelay(1);
	}
	if (ct->mclk_pad_fn) {
		camtest_step(ct, 9, "off: MCLK pad to output, pulled down (pin1)");
		pinctrl_select_state(ct->pinctrl, ct->mclk_out);
		ct->mclk_pad_fn = false;
	}
	if (ct->reset_released) {
		camtest_step(ct, 8, "off: reset low");
		gpiod_set_value_cansleep(ct->reset, 1);
		ct->reset_released = false;
	}
	if (ct->bus_is_on) {
		camtest_step(ct, 7, "off: off_i2c");
		pinctrl_select_state(ct->bus_pinctrl, ct->bus_off);
		ct->bus_is_on = false;
	}
	for (i = 0; i < SUP_NR; i++) {
		enum camtest_supply s = camtest_off_order[i];

		if (!ct->supply_on[s])
			continue;
		camtest_step(ct, 2 + s, "off: supply");
		regulator_disable(ct->supply[s]);
		ct->supply_on[s] = false;
		dev_info(ct->dev, "%s off\n", camtest_supplies[s].stock_name);
	}
	if (ct->bb_on) {
		camtest_step(ct, 1, "off: buck-boost");
		regulator_disable(ct->bb);
		ct->bb_on = false;
		dev_info(ct->dev, "S2MPB02_BB off\n");
	}
	dev_info(ct->dev, "powered down\n");
}

static int camtest_run(struct camtest *ct)
{
	static const enum camtest_supply on_order[] = {
		SUP_BUCK2, SUP_VDDAF, SUP_VDDA, SUP_VDDIO, SUP_VDDD,
	};
	unsigned int last = min(stop_after, otp_rev ? 12U : 11U);
	int i, ret = 0;

	dev_info(ct->dev, "running steps 1-%u\n", last);

	if (last < 1)
		return 0;
	camtest_step(ct, 1, "check supply voltages");
	ret = camtest_check_voltages(ct);
	if (ret)
		return ret;
	if (bb) {
		/*
		 * Stock: S2MPB02_BB, regulator-always-on/boot-on at 3.4 V on
		 * this board (ro.boot.dtbo_idx 7, ro.boot.revision 28 =
		 * dtbo-hw_rev 0x1b-0x20; dtbo7.dts:7614-7623), so it is on
		 * long before any camera rail.
		 */
		int uV = regulator_get_voltage(ct->bb);

		dev_info(ct->dev, "S2MPB02_BB: %d uV (stock %d uV)\n", uV, BB_UV);
		if (uV != BB_UV) {
			dev_err(ct->dev, "S2MPB02_BB is not at the stock voltage: stopping\n");
			return -EINVAL;
		}
	}
	ct->done = 1;

	if (bb && last >= 2) {
		camtest_step(ct, 1, "S2MPB02_BB 3.4 V on (bb=1)");
		ret = regulator_enable(ct->bb);
		if (ret) {
			dev_err(ct->dev, "S2MPB02_BB enable failed: %d\n", ret);
			return ret;
		}
		ct->bb_on = true;
		dev_info(ct->dev, "S2MPB02_BB on\n");
		fsleep(1000);
	}

	for (i = 0; i < ARRAY_SIZE(on_order) && ct->done < last; i++) {
		camtest_step(ct, 2 + i, camtest_supplies[on_order[i]].stock_name);
		ret = camtest_supply_on(ct, on_order[i]);
		if (ret)
			return ret;
		if (on_order[i] == SUP_VDDD)
			udelay(VDDD_DELAY_US);
		ct->done = 2 + i;
	}
	if (ct->done >= last)
		return 0;

	camtest_step(ct, 7, "on_i2c: hsi2c_7 pads to I2C");
	ret = pinctrl_select_state(ct->bus_pinctrl, ct->bus_on);
	if (ret)
		return ret;
	ct->bus_is_on = true;
	if (++ct->done >= last)
		return 0;

	if (mclk_first) {
		/* Option: MCLK pad and clock (9, 10) before the reset (8) */
		camtest_step(ct, 9, "pin2: MCLK pad to CIS_CLK0 (gpg1-0 fn 2) [mclk_first]");
		ret = pinctrl_select_state(ct->pinctrl, ct->mclk_fn);
		if (ret)
			return ret;
		ct->mclk_pad_fn = true;
		camtest_step(ct, 10, "MCLK on, 19.2 MHz [mclk_first]");
		ret = camtest_mclk_on(ct);
		if (ret)
			return ret;
		camtest_step(ct, 8, "rst_high: release reset (gpg0-1 high) [mclk_first]");
		gpiod_set_value_cansleep(ct->reset, 0);
		ct->reset_released = true;
		fsleep(MCLK_DELAY_US);
		ct->done = 10;
		if (ct->done >= last)
			return 0;
	} else {
		camtest_step(ct, 8, "rst_high: release reset (gpg0-1 high)");
		gpiod_set_value_cansleep(ct->reset, 0);
		ct->reset_released = true;
		if (++ct->done >= last)
			return 0;

		camtest_step(ct, 9, "pin2: MCLK pad to CIS_CLK0 (gpg1-0 fn 2)");
		ret = pinctrl_select_state(ct->pinctrl, ct->mclk_fn);
		if (ret)
			return ret;
		ct->mclk_pad_fn = true;
		if (++ct->done >= last)
			return 0;

		camtest_step(ct, 10, "MCLK on, 19.2 MHz, then 11.5 ms");
		ret = camtest_mclk_on(ct);
		if (ret)
			return ret;
		if (++ct->done >= last)
			return 0;
	}

	if (id_delay_ms) {
		dev_info(ct->dev, "waiting %u ms more before the ID reads\n", id_delay_ms);
		msleep(id_delay_ms);
	}
	camtest_step(ct, 11, "read chip ID");
	camtest_log_pads(ct, "before the ID reads");
	dev_info(ct->dev, "reading at 0x%02x, %u tries each\n",
		 id_addr ? id_addr : ct->client->addr, max(id_retries, 1U));
	camtest_read_ids(ct);
	if (++ct->done >= last)
		return 0;

	camtest_step(ct, 12, "stock OTP revision read");
	camtest_otp_rev(ct);
	ct->done = 12;

	return 0;
}

/*
 * Map another node's first register range without requesting it: the
 * clock, pin and system register drivers own those regions. Used only to
 * read (and, for the CIS_CLK0 Q-channel, write) single registers.
 */
static void __iomem *camtest_iomap_phandle(struct device *dev, const char *prop, int i)
{
	struct device_node *np = of_parse_phandle(dev->of_node, prop, i);
	struct resource res;
	int ret;

	if (!np)
		return NULL;
	ret = of_address_to_resource(np, 0, &res);
	of_node_put(np);
	if (ret)
		return NULL;
	return devm_ioremap(dev, res.start, resource_size(&res));
}

static int camtest_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct camtest *ct;
	int i, ret;

	if (!bind)
		return -ENODEV;

	ct = devm_kzalloc(dev, sizeof(*ct), GFP_KERNEL);
	if (!ct)
		return -ENOMEM;
	ct->dev = dev;
	ct->client = client;
	i2c_set_clientdata(client, ct);

	for (i = 0; i < SUP_NR; i++) {
		ct->supply[i] = devm_regulator_get(dev, camtest_supplies[i].id);
		if (IS_ERR(ct->supply[i]))
			return dev_err_probe(dev, PTR_ERR(ct->supply[i]), "%s-supply\n",
					     camtest_supplies[i].id);
	}

	/* Requested asserted (low): stock requests it low at parse time. */
	ct->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ct->reset))
		return dev_err_probe(dev, PTR_ERR(ct->reset), "reset-gpios\n");

	ct->mclk = devm_clk_get(dev, NULL);
	if (IS_ERR(ct->mclk))
		return dev_err_probe(dev, PTR_ERR(ct->mclk), "mclk\n");

	ct->pinctrl = devm_pinctrl_get(dev);
	if (IS_ERR(ct->pinctrl))
		return dev_err_probe(dev, PTR_ERR(ct->pinctrl), "pinctrl\n");
	ct->mclk_fn = pinctrl_lookup_state(ct->pinctrl, "mclk-fn");
	ct->mclk_out = pinctrl_lookup_state(ct->pinctrl, "mclk-out");
	if (IS_ERR(ct->mclk_fn) || IS_ERR(ct->mclk_out))
		return dev_err_probe(dev, -EINVAL, "need pinctrl mclk-fn and mclk-out\n");

	ct->bb = devm_regulator_get_optional(dev, "bb");
	if (IS_ERR(ct->bb)) {
		if (PTR_ERR(ct->bb) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		ct->bb = NULL;
	}
	if (bb && !ct->bb)
		return dev_err_probe(dev, -ENODEV, "bb=1 needs bb-supply\n");

	ct->gpio_peric0 = camtest_iomap_phandle(dev, "samsung,dbg-regs", 0);
	ct->gpio_peric2 = camtest_iomap_phandle(dev, "samsung,dbg-regs", 1);
	ct->usi_mode = camtest_iomap_phandle(dev, "samsung,dbg-regs", 2);
	if (!ct->gpio_peric0 || !ct->gpio_peric2 || !ct->usi_mode)
		return dev_err_probe(dev, -ENODEV, "samsung,dbg-regs\n");
	ct->usi_mode += 0x201c;

	ct->cmu_top = camtest_iomap_phandle(dev, "samsung,cmu-top", 0);
	if (!ct->cmu_top)
		return dev_err_probe(dev, -ENODEV, "samsung,cmu-top\n");

	/* The bus controller's own pad states (stock on_i2c/off_i2c) */
	ct->bus_pinctrl = pinctrl_get(client->adapter->dev.parent);
	if (IS_ERR(ct->bus_pinctrl))
		return dev_err_probe(dev, PTR_ERR(ct->bus_pinctrl), "bus pinctrl\n");
	ct->bus_on = pinctrl_lookup_state(ct->bus_pinctrl, "on_i2c");
	ct->bus_off = pinctrl_lookup_state(ct->bus_pinctrl, "off_i2c");
	if (IS_ERR(ct->bus_on) || IS_ERR(ct->bus_off)) {
		pinctrl_put(ct->bus_pinctrl);
		return dev_err_probe(dev, -EINVAL, "bus needs pinctrl on_i2c and off_i2c\n");
	}

	camtest_log_cmu(ct, "at probe");
	camtest_log_pads(ct, "at probe");

	ret = camtest_run(ct);
	dev_info(dev, "stopped after step %u%s\n", ct->done, ret ? " (error)" : "");

	if (keep && !ret) {
		dev_info(dev, "keep=1: staying at step %u until removed\n", ct->done);
		return 0;
	}
	if (hold_ms && !ret) {
		dev_info(dev, "holding %u ms\n", hold_ms);
		msleep(hold_ms);
	}
	camtest_power_down(ct);

	return 0;
}

static void camtest_remove(struct i2c_client *client)
{
	struct camtest *ct = i2c_get_clientdata(client);

	camtest_power_down(ct);
	pinctrl_put(ct->bus_pinctrl);
}

static const struct of_device_id camtest_of_match[] = {
	{ .compatible = "samsung,exynos2200-camera-c1-test" },
	{ }
};
MODULE_DEVICE_TABLE(of, camtest_of_match);

static struct i2c_driver camtest_driver = {
	.driver = {
		.name = "exynos2200-camtest",
		.of_match_table = camtest_of_match,
	},
	.probe = camtest_probe,
	.remove = camtest_remove,
};
module_i2c_driver(camtest_driver);

MODULE_DESCRIPTION("Exynos 2200 front camera power-up and chip-ID test (bring-up)");
MODULE_LICENSE("GPL");
