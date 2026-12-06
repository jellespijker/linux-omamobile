// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S5K2LA image sensor driver
 *
 * The S5K2LA is the 12 MP ultrawide camera of the Samsung Galaxy S22
 * (SM-S901B, Exynos 2200): 4032x3024 active, MIPI CSI-2 C-PHY, 3 trios,
 * 19.2 MHz input clock, fixed focus. Samsung does not publish its register
 * map; everything written here comes from Samsung's GPL camera driver for
 * the phone (ExtremeXT android_kernel_samsung_s5e9925 mirror,
 * drivers/media/platform/exynos/camera/sensor/module_framework/cis/):
 *
 *  - is-cis-2la-setA-19p2.h, setting version "S5K2LA_EVT0.0_Ver_1.9_
 *    20210629", MIPI table "R0_G0__EUR_UWCAM_Adaptive MIPI Table_19.2MHz_
 *    2LA_210630": the initial sequence (soft reset, 30 ms; the host
 *    interface set-up, 10 ms), the global setting and the mode table,
 *    copied verbatim (every entry is a 16-bit write);
 *  - is-cis-2la.h: the stand-alone (no dual sync) setting of stream-on;
 *  - is-cis-2la.c: the stream, exposure, frame length, gain and test
 *    pattern registers, cited at each use.
 *
 * One mode: the vendor's "2016x1512_120fps" (setfile mode 6, stock module
 * node mode8), 2x2 binned 2016x1512 RAW10, run at 30 fps by a frame length
 * four times the table's (0x0340 = 12080 lines instead of 3020); the line
 * time and the link are the table's. C-PHY, 3 trios at 2329.6 Msps (the
 * table's OP PLL, 0x0310 = 0xb6 with 0x0312 = 0: 1164.8 MHz, reported as
 * the link frequency; the symbol rate is twice that, the vendor's
 * "2329.6 Msps" binning MIPI setting and the module node's 0x919). Stock
 * lists no binned mode at the full modes' 1446.4 Msps, and the full modes
 * send LRTE packet delimiters (module node LRTE_ENABLE), which the binned
 * ones do not. The phone's camera configuration sets no mirror or flip for
 * this sensor, so it streams with 0x0100 = 0x0100 and reports Bayer order
 * GR/BG (cis_2la_probe(); the stock camera HAL's colorFilterArrangement for
 * camera 2 is GRBG).
 *
 * Power-up follows the stock power sequence (dtbo7.dts is_sensor_2la
 * power_seq scenario_normal_on): the buck-boost if given, BUCK2,
 * VDDA_2.8V_WIDESUB, VDDD_1.05V_WIDESUB, VDDIO_1.8V_SUB, the bus pads to
 * I2C (1 ms), reset released (2.24 ms), the clock on (2.5 ms).
 * Power-down is stock's scenario_normal_off: reset (1 ms), the bus pads
 * off, clock off, VDDIO_1.8V_SUB, VDDD, VDDA, BUCK2. BUCK2 and
 * VDDIO_1.8V_SUB are shared with the other cameras; the regulator core
 * keeps them on while any of them holds them.
 */

#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/seq_file.h>

#include <media/mipi-csi2.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

/* SMIA-style registers, as is-cis-2la.c uses them */
#define S5K2LA_REG_MODEL_ID		CCI_REG16(0x0000)	/* log_2la "model_id" */
#define S5K2LA_REG_REVISION		CCI_REG16(0x0002)	/* stock rev_reg */
#define S5K2LA_REVISION			0xa202			/* rev_reg = <0x02 0x02 0xa202> */
#define S5K2LA_REG_FRAME_COUNT		CCI_REG8(0x0005)
/* stream_on: 0x0100 = 0x0100, mode_select 1 and image_orientation 0 */
#define S5K2LA_REG_MODE_ORIENT		CCI_REG16(0x0100)
#define S5K2LA_MODE_STREAMING		0x0100
#define S5K2LA_MODE_STANDBY		0x0000			/* stream_off, 16 bit */
#define S5K2LA_REG_HOLD			CCI_REG8(0x0104)	/* group_param_hold_func */
#define S5K2LA_REG_EMB			CCI_REG8(0x0118)	/* mode_change: EMB header off */
#define S5K2LA_REG_COARSE_INT		CCI_REG16(0x0202)	/* set_exposure_time */
#define S5K2LA_REG_ANALOG_GAIN		CCI_REG16(0x0204)	/* set_analog_gain */
#define S5K2LA_REG_DIGITAL_GAIN		CCI_REG16(0x020e)	/* set_digital_gain */
#define S5K2LA_REG_WDR			CCI_REG16(0x021e)	/* set_exposure_time: 0, no WDR */
#define S5K2LA_REG_FRAME_LENGTH		CCI_REG16(0x0340)	/* set_frame_duration */
#define S5K2LA_REG_TEST_PATTERN		CCI_REG16(0x0600)	/* set_test_pattern */
#define S5K2LA_REG_TP_ENABLE		CCI_REG16(0x6226)	/* set_test_pattern */
#define S5K2LA_REG_TP_B004		CCI_REG16(0xb004)	/* set_test_pattern: 0 */
#define S5K2LA_REG_FLL_SHIFT		CCI_REG8(0x0702)	/* set_frame_duration */
#define S5K2LA_REG_CIT_SHIFT		CCI_REG16(0x0704)	/* set_exposure_time */

/* is-cis-2la.h; the binned modes' integration margin (0x20) */
#define S5K2LA_EXPOSURE_MIN		0x10	/* COARSE_INTEGRATION_TIME_MIN */
#define S5K2LA_EXPOSURE_MARGIN		0x20
/* is-cis-2la.c get_min/max_analog_gain: 0x20 = 1x .. 0x200 = 16x */
#define S5K2LA_AGAIN_MIN		0x20
#define S5K2LA_AGAIN_MAX		0x200
/* is-cis-2la.c get_min/max_digital_gain: 0x100 = 1x .. 0x1000 */
#define S5K2LA_DGAIN_MIN		0x100
#define S5K2LA_DGAIN_MAX		0x1000
#define S5K2LA_FLL_MAX			0xffff

#define S5K2LA_INCK_RATE		19200000
/*
 * sensor_2la_pllinfo_A_19p2_2016x1512_120fps and the 2329.6 Msps binning
 * MIPI setting: the C-PHY symbol rate is twice the link frequency
 */
#define S5K2LA_LINK_FREQ		1164800000ULL
#define S5K2LA_PIXEL_RATE		2235700000ULL	/* pclk */
#define S5K2LA_FLL_120FPS		0x0bcc		/* frame_length_lines */
#define S5K2LA_FLL_DEFAULT		(4 * S5K2LA_FLL_120FPS)	/* 30 fps */
#define S5K2LA_LLP			0x1818		/* line_length_pck */
/* About 1/60 s in lines of 2.76 us; the vendor leaves it to its AE */
#define S5K2LA_EXPOSURE_DEFAULT		6000

/* Stock power_seq delays (us) */
#define S5K2LA_I2C_ON_DELAY_US		1000
#define S5K2LA_RESET_DELAY_US		2240
#define S5K2LA_MCLK_DELAY_US		2500
#define S5K2LA_RESET_OFF_DELAY_US	1000
/* The initial sequence's I2C_MODE_DELAYs */
#define S5K2LA_SOFT_RESET_DELAY_US	30000
#define S5K2LA_INIT_DELAY_US		10000

#define S5K2LA_WIDTH			2016
#define S5K2LA_HEIGHT			1512
#define S5K2LA_MBUS_CODE		MEDIA_BUS_FMT_SGRBG10_1X10

/*
 * is-cis-2la-setA-19p2.h: sensor_2la_setfile_A_19p2_initial_setting, in
 * three parts around its two I2C_MODE_DELAYs (30 ms after the soft reset,
 * 10 ms after the host interface set-up)
 */
static const struct cci_reg_sequence s5k2la_init_reset_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6010), 0x0001 },
};

static const struct cci_reg_sequence s5k2la_init_regs[] = {
	{ CCI_REG16(0x6012), 0x0001 },
	{ CCI_REG16(0x7002), 0x0008 },
	{ CCI_REG16(0x7004), 0x12c0 },
	{ CCI_REG16(0x700c), 0x0d06 },
	{ CCI_REG16(0x6014), 0x0001 },
};

/* The initial setting's last two writes, then sensor_2la_setfile_A_19p2_Global */
static const struct cci_reg_sequence s5k2la_global_regs[] = {
	{ CCI_REG16(0x6214), 0xf9f0 },
	{ CCI_REG16(0x6218), 0xf150 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x11ac },
	{ CCI_REG16(0x6f12), 0x2500 },
};

/*
 * is-cis-2la-setA-19p2.h: sensor_2la_setfile_A_19p2_2016x1512_120fps
 * (178 writes); 0x0340 is set again by the vertical blanking control
 */
static const struct cci_reg_sequence s5k2la_2016x1512_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x520c), 0x4b08 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0136), 0x1300 },
	{ CCI_REG16(0x013e), 0x00c8 },
	{ CCI_REG16(0xf454), 0x0011 },
	{ CCI_REG16(0xf456), 0x0011 },
	{ CCI_REG16(0xf458), 0x0018 },
	{ CCI_REG16(0xf45a), 0x0018 },
	{ CCI_REG16(0xf45c), 0x0013 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x15a4), 0x0006 },
	{ CCI_REG16(0x53c8), 0x0064 },
	{ CCI_REG16(0x53c6), 0x076c },
	{ CCI_REG16(0x53c4), 0x0530 },
	{ CCI_REG16(0x53cc), 0x06a0 },
	{ CCI_REG16(0x53c2), 0x06e9 },
	{ CCI_REG16(0x53ca), 0x076c },
	{ CCI_REG16(0x5620), 0x045b },
	{ CCI_REG16(0x5c5c), 0x0100 },
	{ CCI_REG16(0x5c5e), 0x0100 },
	{ CCI_REG16(0x5c60), 0x1000 },
	{ CCI_REG16(0x5c62), 0x1000 },
	{ CCI_REG16(0x5c64), 0x0fae },
	{ CCI_REG16(0x522e), 0x2000 },
	{ CCI_REG16(0x51d2), 0x0102 },
	{ CCI_REG16(0x5208), 0x0c02 },
	{ CCI_REG16(0x520a), 0x0418 },
	{ CCI_REG16(0x520e), 0x0806 },
	{ CCI_REG16(0x51de), 0x302e },
	{ CCI_REG16(0x51e2), 0x302e },
	{ CCI_REG16(0x51ea), 0x302e },
	{ CCI_REG16(0x5300), 0x876a },
	{ CCI_REG16(0x5302), 0x0214 },
	{ CCI_REG16(0x5304), 0x0080 },
	{ CCI_REG16(0x522a), 0x0080 },
	{ CCI_REG16(0x5232), 0x0040 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf45e), 0x0000 },
	{ CCI_REG16(0xf43e), 0x0002 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x5230), 0xaa9b },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf438), 0x0013 },
	{ CCI_REG16(0xf43a), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x51fe), 0x040a },
	{ CCI_REG16(0x51f6), 0x0404 },
	{ CCI_REG16(0x51fa), 0x0f0b },
	{ CCI_REG16(0x5202), 0x070f },
	{ CCI_REG16(0x521c), 0x4559 },
	{ CCI_REG16(0x521e), 0xfc55 },
	{ CCI_REG16(0x5220), 0xfcf3 },
	{ CCI_REG16(0x5222), 0xfcbf },
	{ CCI_REG16(0x5224), 0x0006 },
	{ CCI_REG16(0x1114), 0x0000 },
	{ CCI_REG16(0x531c), 0x000a },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xf630), 0x0fff },
	{ CCI_REG16(0xf632), 0x0fff },
	{ CCI_REG16(0x011c), 0x0101 },
	{ CCI_REG16(0x0344), 0x0010 },
	{ CCI_REG16(0x0348), 0x1f8f },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0404), 0x1000 },
	{ CCI_REG16(0x0402), 0x1010 },
	{ CCI_REG16(0x0304), 0x0003 },
	{ CCI_REG16(0x030c), 0x0000 },
	{ CCI_REG16(0x0306), 0x0106 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0300), 0x0006 },
	{ CCI_REG16(0x030e), 0x0003 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x0308), 0x0008 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0b02), 0x0100 },
	{ CCI_REG16(0x0b80), 0x0000 },
	{ CCI_REG16(0x0114), 0x0200 },
	{ CCI_REG16(0x081c), 0x0018 },
	{ CCI_REG16(0x081e), 0x0f00 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x111e), 0x0008 },
	{ CCI_REG16(0x59b0), 0x0200 },
	{ CCI_REG16(0x13c6), 0x0100 },
	{ CCI_REG16(0x5310), 0x0000 },
	{ CCI_REG16(0x5228), 0x029b },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0902), 0x0001 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x6b90), 0x0000 },
	{ CCI_REG16(0x125e), 0x0101 },
	{ CCI_REG16(0x13f4), 0x0601 },
	{ CCI_REG16(0x2890), 0x0201 },
	{ CCI_REG16(0x2892), 0x0200 },
	{ CCI_REG16(0x13f6), 0x0348 },
	{ CCI_REG16(0x55f0), 0x0040 },
	{ CCI_REG16(0x6c98), 0x0100 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0b06), 0x0101 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x6ca4), 0x0100 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0fea), 0x2040 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x53ac), 0x1001 },
	{ CCI_REG16(0x12b8), 0x0000 },
	{ CCI_REG16(0x522c), 0x0608 },
	{ CCI_REG16(0x12bc), 0x0001 },
	{ CCI_REG16(0xeea8), 0x0001 },
	{ CCI_REG16(0xeeaa), 0x06b8 },
	{ CCI_REG16(0xeeac), 0x0100 },
	{ CCI_REG16(0xeeb6), 0x0000 },
	{ CCI_REG16(0xeeb8), 0x0000 },
	{ CCI_REG16(0xeeba), 0x0000 },
	{ CCI_REG16(0xeec0), 0x0000 },
	{ CCI_REG16(0xeec8), 0x0000 },
	{ CCI_REG16(0xeece), 0x0000 },
	{ CCI_REG16(0xeee2), 0x0101 },
	{ CCI_REG16(0xeee4), 0x0100 },
	{ CCI_REG16(0xeee6), 0x0100 },
	{ CCI_REG16(0xeee8), 0x0000 },
	{ CCI_REG16(0xeeea), 0x0001 },
	{ CCI_REG16(0xeeec), 0x0200 },
	{ CCI_REG16(0xeed8), 0x0000 },
	{ CCI_REG16(0xeeda), 0x0000 },
	{ CCI_REG16(0xeedc), 0x0000 },
	{ CCI_REG16(0xeede), 0x0000 },
	{ CCI_REG16(0xeee0), 0x0000 },
	{ CCI_REG16(0xeeb0), 0x0080 },
	{ CCI_REG16(0xeeb2), 0x8d04 },
	{ CCI_REG16(0xeeb4), 0x0000 },
	{ CCI_REG16(0x1454), 0x0001 },
	{ CCI_REG16(0x1468), 0x0007 },
	{ CCI_REG16(0x146c), 0x0005 },
	{ CCI_REG16(0x1484), 0x003e },
	{ CCI_REG16(0x148c), 0x0016 },
	{ CCI_REG16(0x14ac), 0xffdb },
	{ CCI_REG16(0x14b4), 0x0006 },
	{ CCI_REG16(0x14b8), 0x0034 },
	{ CCI_REG16(0x14c0), 0x000f },
	{ CCI_REG16(0x1828), 0xfff6 },
	{ CCI_REG16(0x1848), 0x003c },
	{ CCI_REG16(0x184c), 0x003c },
	{ CCI_REG16(0x1850), 0x003c },
	{ CCI_REG16(0x1854), 0x003c },
	{ CCI_REG16(0x1b84), 0xfff8 },
	{ CCI_REG16(0x2852), 0x2020 },
	{ CCI_REG16(0x25f4), 0x0266 },
	{ CCI_REG16(0x52fe), 0x86e2 },
	{ CCI_REG16(0x51ee), 0x050a },
	{ CCI_REG16(0x51f2), 0x0504 },
	{ CCI_REG16(0x14cc), 0x0050 },
	{ CCI_REG16(0x14d0), 0x004b },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0346), 0x0000 },
	{ CCI_REG16(0x034a), 0x0bdf },
	{ CCI_REG16(0x034c), 0x07e0 },
	{ CCI_REG16(0x034e), 0x05e8 },
	{ CCI_REG16(0x0352), 0x0004 },
	{ CCI_REG16(0x0382), 0x0003 },
	{ CCI_REG16(0x0386), 0x0003 },
	{ CCI_REG16(0x0900), 0x0242 },
	{ CCI_REG16(0x0312), 0x0000 },
	{ CCI_REG16(0x0310), 0x00b6 },
	{ CCI_REG16(0x0342), 0x1818 },
	{ CCI_REG16(0x0340), 0x0bcc },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x12c8), 0x0101 },
	{ CCI_REG16(0x12ba), 0x0010 },
	{ CCI_REG16(0xeeae), 0x0178 },
	{ CCI_REG16(0x13d2), 0x0540 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6214), 0xf9f0 },
	{ CCI_REG16(0x6218), 0xf9f0 },
	{ CCI_REG16(0x6000), 0x0085 },
};

/* is-cis-2la.h: sensor_2la_cis_dual_standalone_settings (24 writes) */
static const struct cci_reg_sequence s5k2la_standalone_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0085 },
	{ CCI_REG16(0x0100), 0x0000 },
	{ CCI_REG16(0x0b30), 0x0000 },
	{ CCI_REG16(0x0b32), 0x0000 },
	{ CCI_REG16(0x0b34), 0x0000 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1140 },
	{ CCI_REG16(0x6f12), 0x1405 },
	{ CCI_REG16(0x602a), 0x114a },
	{ CCI_REG16(0x6f12), 0x0101 },
	{ CCI_REG16(0x602a), 0x1154 },
	{ CCI_REG16(0x6f12), 0x000e },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0xeeda },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0xeede },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0xeee0 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x1262 },
	{ CCI_REG16(0x6f12), 0x0300 },
	{ CCI_REG16(0x602a), 0xeee6 },
	{ CCI_REG16(0x6f12), 0x0100 },
};

/*
 * The binned mode reads the whole 4032x3024 active array (stock
 * active_width/height): 0x0346-0x034a y 0-0x0bdf, binned 2x2 (0x0900) to
 * 2016x1512 (0x034c, 0x034e). The vendor states only the active size, so
 * the native size given here is that.
 */
#define S5K2LA_NATIVE_WIDTH		4032
#define S5K2LA_NATIVE_HEIGHT		3024

/* In stock power-on order (scenario_normal_on 5, 20, 30, 40) */
static const char * const s5k2la_supply_names[] = {
	"buck2",	/* S2MPB02_BUCK2, 1.3 V */
	"vdda",		/* VDDA_2.8V_WIDESUB */
	"vddd",		/* VDDD_1.05V_WIDESUB */
	"vddio",	/* VDDIO_1.8V_SUB */
};

#define S5K2LA_NUM_SUPPLIES	ARRAY_SIZE(s5k2la_supply_names)

/* Stock scenario_normal_off 50-140: VDDIO_SUB, VDDD, VDDA, BUCK2 */
static const unsigned int s5k2la_supply_off_order[S5K2LA_NUM_SUPPLIES] = {
	3, 2, 1, 0,
};

static const s64 s5k2la_link_freqs[] = {
	S5K2LA_LINK_FREQ,
};

static const char * const s5k2la_test_pattern_menu[] = {
	"Disabled",
	"Solid Color",
	"Color Bars",
};

/*
 * sensor_2la_cis_set_test_pattern(): off is 0x6226 = 0, 0xb004 = 0,
 * 0x0600 = 0; the black pattern 0x6226 = 1, 0xb004 = 0, 0x0600 = 1. Colour
 * bars are the SMIA pattern 2 with the same enable, which the vendor does
 * not use.
 */
static const u16 s5k2la_test_pattern_val[] = {
	0x0000,
	0x0001,
	0x0002,
};

struct s5k2la {
	struct device *dev;
	struct regmap *regmap;
	struct v4l2_subdev sd;
	struct media_pad pad;

	struct regulator *bb;
	struct regulator *supplies[S5K2LA_NUM_SUPPLIES];
	struct gpio_desc *reset;
	struct clk *inck;

	/* The I2C bus's own pad states, if it has them (stock on/off_i2c) */
	struct pinctrl *bus_pinctrl;
	struct pinctrl_state *bus_on;
	struct pinctrl_state *bus_off;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vblank;

	struct dentry *debugfs;
};

static inline struct s5k2la *to_s5k2la(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k2la, sd);
}

static int s5k2la_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k2la *sensor = container_of(ctrl->handler, struct s5k2la, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		int exp_max = S5K2LA_HEIGHT + ctrl->val - S5K2LA_EXPOSURE_MARGIN;

		__v4l2_ctrl_modify_range(sensor->exposure,
					 sensor->exposure->minimum, exp_max,
					 sensor->exposure->step,
					 min(sensor->exposure->default_value,
					     (s64)exp_max));
	}

	if (!pm_runtime_get_if_in_use(sensor->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		cci_write(sensor->regmap, S5K2LA_REG_FRAME_LENGTH,
			  S5K2LA_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, S5K2LA_REG_COARSE_INT, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(sensor->regmap, S5K2LA_REG_ANALOG_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		cci_write(sensor->regmap, S5K2LA_REG_DIGITAL_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(sensor->regmap, S5K2LA_REG_TP_ENABLE, !!ctrl->val, &ret);
		cci_write(sensor->regmap, S5K2LA_REG_TP_B004, 0x0000, &ret);
		cci_write(sensor->regmap, S5K2LA_REG_TEST_PATTERN,
			  s5k2la_test_pattern_val[ctrl->val], &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(sensor->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5k2la_ctrl_ops = {
	.s_ctrl = s5k2la_s_ctrl,
};

static int s5k2la_init_controls(struct s5k2la *sensor)
{
	struct v4l2_ctrl_handler *hdl = &sensor->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int vblank = S5K2LA_FLL_DEFAULT - S5K2LA_HEIGHT;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 10);

	ctrl = v4l2_ctrl_new_int_menu(hdl, &s5k2la_ctrl_ops, V4L2_CID_LINK_FREQ,
				      ARRAY_SIZE(s5k2la_link_freqs) - 1, 0,
				      s5k2la_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &s5k2la_ctrl_ops, V4L2_CID_PIXEL_RATE,
			  S5K2LA_PIXEL_RATE, S5K2LA_PIXEL_RATE, 1,
			  S5K2LA_PIXEL_RATE);

	ctrl = v4l2_ctrl_new_std(hdl, &s5k2la_ctrl_ops, V4L2_CID_HBLANK,
				 S5K2LA_LLP - S5K2LA_WIDTH,
				 S5K2LA_LLP - S5K2LA_WIDTH, 1,
				 S5K2LA_LLP - S5K2LA_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/* No shorter frame than the table's (120 fps) */
	sensor->vblank = v4l2_ctrl_new_std(hdl, &s5k2la_ctrl_ops,
					   V4L2_CID_VBLANK,
					   S5K2LA_FLL_120FPS - S5K2LA_HEIGHT,
					   S5K2LA_FLL_MAX - S5K2LA_HEIGHT, 1,
					   vblank);

	sensor->exposure = v4l2_ctrl_new_std(hdl, &s5k2la_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K2LA_EXPOSURE_MIN,
					     S5K2LA_FLL_DEFAULT - S5K2LA_EXPOSURE_MARGIN,
					     1, S5K2LA_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std(hdl, &s5k2la_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5K2LA_AGAIN_MIN, S5K2LA_AGAIN_MAX, 1, S5K2LA_AGAIN_MIN);

	v4l2_ctrl_new_std(hdl, &s5k2la_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  S5K2LA_DGAIN_MIN, S5K2LA_DGAIN_MAX, 1, S5K2LA_DGAIN_MIN);

	v4l2_ctrl_new_std_menu_items(hdl, &s5k2la_ctrl_ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k2la_test_pattern_menu) - 1,
				     0, 0, s5k2la_test_pattern_menu);

	v4l2_ctrl_new_fwnode_properties(hdl, &s5k2la_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	sensor->sd.ctrl_handler = hdl;

	return 0;
}

/*
 * Bring-up, as in the s5k3k1 driver: trace_delay_ms announces each register
 * write of the stream-on before it is made and waits; stream_stop_after
 * ends the stream-on after a step: 1 powered, 2 initial and global
 * setting, 3 mode table and the mode's other registers, 4 controls, 0
 * (default) all, ending with streaming on.
 */
static unsigned int trace_delay_ms;
module_param(trace_delay_ms, uint, 0644);
MODULE_PARM_DESC(trace_delay_ms, "Announce each stream-on register write and sleep this many ms (0: off)");

static unsigned int stream_stop_after;
module_param(stream_stop_after, uint, 0644);
MODULE_PARM_DESC(stream_stop_after, "End the stream-on after this step (0: all)");

static void s5k2la_trace(struct s5k2la *sensor, u32 reg, u64 val)
{
	unsigned int ms = READ_ONCE(trace_delay_ms);

	if (!ms)
		return;
	dev_info(sensor->dev, "about to write 0x%04x = 0x%04llx\n",
		 (u32)(reg & CCI_REG_ADDR_MASK), val);
	msleep(ms);
}

static void s5k2la_write(struct s5k2la *sensor, u32 reg, u64 val, int *err)
{
	if (err && *err)
		return;
	s5k2la_trace(sensor, reg, val);
	cci_write(sensor->regmap, reg, val, err);
}

static void s5k2la_write_table(struct s5k2la *sensor, const char *name,
			       const struct cci_reg_sequence *regs,
			       unsigned int num, int *err)
{
	unsigned int i;

	if (err && *err)
		return;
	dev_info(sensor->dev, "writing %s (%u registers)\n", name, num);
	if (!READ_ONCE(trace_delay_ms)) {
		cci_multi_reg_write(sensor->regmap, regs, num, err);
		return;
	}
	for (i = 0; i < num; i++)
		s5k2la_write(sensor, regs[i].reg, regs[i].val, err);
}

static int s5k2la_setup(struct s5k2la *sensor)
{
	int ret = 0;

	/*
	 * sensor_2la_cis_set_global_setting(): the initial setting with its
	 * delays as stock's, then the global setting
	 */
	s5k2la_write_table(sensor, "the soft reset", s5k2la_init_reset_regs,
			   ARRAY_SIZE(s5k2la_init_reset_regs), &ret);
	if (!ret)
		fsleep(S5K2LA_SOFT_RESET_DELAY_US);
	s5k2la_write_table(sensor, "the initial setting", s5k2la_init_regs,
			   ARRAY_SIZE(s5k2la_init_regs), &ret);
	if (!ret)
		fsleep(S5K2LA_INIT_DELAY_US);
	s5k2la_write_table(sensor, "the global setting", s5k2la_global_regs,
			   ARRAY_SIZE(s5k2la_global_regs), &ret);
	if (!ret && stream_stop_after == 2)
		return -ECANCELED;
	/* sensor_2la_cis_mode_change(): the mode table, EMB header off */
	s5k2la_write_table(sensor, "the 2016x1512 mode", s5k2la_2016x1512_regs,
			   ARRAY_SIZE(s5k2la_2016x1512_regs), &ret);
	s5k2la_write(sensor, S5K2LA_REG_EMB, 0x00, &ret);
	/*
	 * sensor_2la_cis_set_exposure_time() and _set_frame_duration(),
	 * normal mode: no WDR, no shift
	 */
	s5k2la_write(sensor, S5K2LA_REG_WDR, 0x0000, &ret);
	s5k2la_write(sensor, S5K2LA_REG_FLL_SHIFT, 0x00, &ret);
	s5k2la_write(sensor, S5K2LA_REG_CIT_SHIFT, 0x0000, &ret);
	if (!ret && stream_stop_after == 3)
		return -ECANCELED;

	return ret;
}

/* Bring-up: what the sensor holds right after stream-on, read back */
static void s5k2la_log_regs(struct s5k2la *sensor)
{
	u64 page = 0, cit = 0, again = 0, dgain = 0, fll = 0, llp = 0;
	int ret = 0;

	cci_read(sensor->regmap, CCI_REG16(0xfcfc), &page, &ret);
	cci_read(sensor->regmap, S5K2LA_REG_COARSE_INT, &cit, &ret);
	cci_read(sensor->regmap, S5K2LA_REG_ANALOG_GAIN, &again, &ret);
	cci_read(sensor->regmap, S5K2LA_REG_DIGITAL_GAIN, &dgain, &ret);
	cci_read(sensor->regmap, S5K2LA_REG_FRAME_LENGTH, &fll, &ret);
	cci_read(sensor->regmap, CCI_REG16(0x0342), &llp, &ret);
	dev_info(sensor->dev, "read back (%d): page 0x%04llx coarse_int %llu analogue_gain 0x%04llx digital_gain 0x%04llx frame_length %llu line_length %llu; controls exposure %d vblank %d\n",
		 ret, page, cit, again, dgain, fll, llp,
		 sensor->exposure->val, sensor->vblank->val);
}

static int s5k2la_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k2la *sensor = to_s5k2la(sd);
	int ret;

	dev_info(sensor->dev, "stream-on: trace_delay_ms %u, stream_stop_after %u\n",
		 trace_delay_ms, stream_stop_after);
	ret = pm_runtime_resume_and_get(sensor->dev);
	if (ret < 0)
		return ret;
	if (stream_stop_after == 1) {
		ret = -ECANCELED;
		goto err_stop;
	}

	ret = s5k2la_setup(sensor);
	if (ret == -ECANCELED)
		goto err_stop;
	if (ret) {
		dev_err(sensor->dev, "failed to write the mode: %d\n", ret);
		goto err_rpm_put;
	}

	ret = __v4l2_ctrl_handler_setup(sd->ctrl_handler);
	if (ret)
		goto err_rpm_put;
	if (stream_stop_after == 4) {
		ret = -ECANCELED;
		goto err_stop;
	}

	/*
	 * sensor_2la_cis_stream_on(): hold on, the stand-alone setting,
	 * 0x0100 = 0x0100, hold off
	 */
	s5k2la_write(sensor, S5K2LA_REG_HOLD, 0x01, &ret);
	s5k2la_write_table(sensor, "the stand-alone setting",
			   s5k2la_standalone_regs,
			   ARRAY_SIZE(s5k2la_standalone_regs), &ret);
	s5k2la_write(sensor, S5K2LA_REG_MODE_ORIENT, S5K2LA_MODE_STREAMING, &ret);
	s5k2la_write(sensor, S5K2LA_REG_HOLD, 0x00, &ret);
	if (ret)
		goto err_rpm_put;
	dev_info(sensor->dev, "streaming\n");
	s5k2la_log_regs(sensor);

	return 0;

err_stop:
	dev_info(sensor->dev, "stream-on: stopped after step %u as asked\n",
		 stream_stop_after);
err_rpm_put:
	pm_runtime_put_autosuspend(sensor->dev);
	return ret;
}

static int s5k2la_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k2la *sensor = to_s5k2la(sd);
	u64 count = 0;
	int ret = 0;

	/* sensor_2la_cis_stream_off(): hold off, 0x0100 = 0 (16 bit) */
	cci_write(sensor->regmap, S5K2LA_REG_HOLD, 0x00, &ret);
	cci_read(sensor->regmap, S5K2LA_REG_FRAME_COUNT, &count, &ret);
	cci_write(sensor->regmap, S5K2LA_REG_MODE_ORIENT, S5K2LA_MODE_STANDBY,
		  &ret);
	dev_dbg(sensor->dev, "stream off, frame count %llu\n", count);

	pm_runtime_put_autosuspend(sensor->dev);

	return ret;
}

static void s5k2la_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = S5K2LA_WIDTH;
	fmt->height = S5K2LA_HEIGHT;
	fmt->code = S5K2LA_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5k2la_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = S5K2LA_MBUS_CODE;

	return 0;
}

static int s5k2la_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != S5K2LA_MBUS_CODE)
		return -EINVAL;

	fse->min_width = S5K2LA_WIDTH;
	fse->max_width = S5K2LA_WIDTH;
	fse->min_height = S5K2LA_HEIGHT;
	fse->max_height = S5K2LA_HEIGHT;

	return 0;
}

static int s5k2la_set_format(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state,
			     struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked, this is what there is */
	s5k2la_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int s5k2la_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = S5K2LA_NATIVE_WIDTH;
		sel->r.height = S5K2LA_NATIVE_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

/* The image on virtual channel 0; the PDAF data on VC 1 is not described */
static int s5k2la_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
				 struct v4l2_mbus_frame_desc *fd)
{
	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
	fd->num_entries = 1;
	fd->entry[0].pixelcode = S5K2LA_MBUS_CODE;
	fd->entry[0].stream = 0;
	fd->entry[0].bus.csi2.vc = 0;
	fd->entry[0].bus.csi2.dt = MIPI_CSI2_DT_RAW10;

	return 0;
}

static int s5k2la_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	s5k2la_fill_format(v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static const struct v4l2_subdev_video_ops s5k2la_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k2la_pad_ops = {
	.enum_mbus_code = s5k2la_enum_mbus_code,
	.enum_frame_size = s5k2la_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k2la_set_format,
	.get_selection = s5k2la_get_selection,
	.get_frame_desc = s5k2la_get_frame_desc,
	.enable_streams = s5k2la_enable_streams,
	.disable_streams = s5k2la_disable_streams,
};

static const struct v4l2_subdev_ops s5k2la_subdev_ops = {
	.video = &s5k2la_video_ops,
	.pad = &s5k2la_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k2la_internal_ops = {
	.init_state = s5k2la_init_state,
};

static void s5k2la_supplies_off(struct s5k2la *sensor)
{
	unsigned int i;

	for (i = 0; i < S5K2LA_NUM_SUPPLIES; i++)
		regulator_disable(sensor->supplies[s5k2la_supply_off_order[i]]);
	if (sensor->bb)
		regulator_disable(sensor->bb);
}

static int s5k2la_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k2la *sensor = to_s5k2la(sd);
	unsigned int i;
	int ret;

	/* Stock: BUCK2, then reset low (scenario_normal_on 5, 10) */
	gpiod_set_value_cansleep(sensor->reset, 1);

	if (sensor->bb) {
		ret = regulator_enable(sensor->bb);
		if (ret)
			return ret;
	}

	for (i = 0; i < S5K2LA_NUM_SUPPLIES; i++) {
		ret = regulator_enable(sensor->supplies[i]);
		if (ret) {
			dev_err(dev, "%s supply: %d\n", s5k2la_supply_names[i], ret);
			while (i--)
				regulator_disable(sensor->supplies[i]);
			if (sensor->bb)
				regulator_disable(sensor->bb);
			return ret;
		}
	}

	/*
	 * Stock on_i2c (scenario_normal_on 50, 1 ms): the bus's pads go to
	 * the I2C function only now that VDDIO is up; they are inputs
	 * without pull while the sensor is off.
	 */
	if (sensor->bus_on)
		pinctrl_select_state(sensor->bus_pinctrl, sensor->bus_on);
	fsleep(S5K2LA_I2C_ON_DELAY_US);

	/* Stock releases reset (2.24 ms), then starts the clock */
	gpiod_set_value_cansleep(sensor->reset, 0);
	fsleep(S5K2LA_RESET_DELAY_US);

	/*
	 * The MCLK pad to its clock function (stock pin2 = sensor_mclk1_fn
	 * before MCLK on, scenario_normal_on 70/80): "default" the clock
	 * function, "sleep" the output pulled down that stock leaves it in
	 * when off (pin1 = sensor_mclk1_out).
	 */
	pinctrl_pm_select_default_state(dev);

	ret = clk_prepare_enable(sensor->inck);
	if (ret) {
		pinctrl_pm_select_sleep_state(dev);
		gpiod_set_value_cansleep(sensor->reset, 1);
		if (sensor->bus_off)
			pinctrl_select_state(sensor->bus_pinctrl, sensor->bus_off);
		s5k2la_supplies_off(sensor);
		return ret;
	}
	fsleep(S5K2LA_MCLK_DELAY_US);

	return 0;
}

static int s5k2la_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k2la *sensor = to_s5k2la(sd);

	/* Stock scenario_normal_off: reset (1 ms), off_i2c, MCLK, pin, rails */
	gpiod_set_value_cansleep(sensor->reset, 1);
	fsleep(S5K2LA_RESET_OFF_DELAY_US);
	if (sensor->bus_off)
		pinctrl_select_state(sensor->bus_pinctrl, sensor->bus_off);
	clk_disable_unprepare(sensor->inck);
	pinctrl_pm_select_sleep_state(dev);
	s5k2la_supplies_off(sensor);

	return 0;
}

static int s5k2la_identify(struct s5k2la *sensor)
{
	unsigned int tries = 5;
	u64 id, rev = 0;
	int ret;

	/* Five tries, 10 ms apart, as stock's sensor_cis_check_rev() */
	while (true) {
		ret = cci_read(sensor->regmap, S5K2LA_REG_MODEL_ID, &id, NULL);
		if (!ret || !--tries)
			break;
		usleep_range(10000, 11000);
	}
	if (ret)
		return dev_err_probe(sensor->dev, ret, "failed to read the model ID\n");
	cci_read(sensor->regmap, S5K2LA_REG_REVISION, &rev, &ret);
	if (ret)
		return dev_err_probe(sensor->dev, ret, "failed to read the revision\n");

	/*
	 * The vendor driver checks only the revision word (stock rev_reg
	 * 0x0002 = 0xa202) and, without USE_CAMERA_CHECK_SENSOR_REV, only
	 * logs a mismatch. The model ID it never compares, so it is logged.
	 */
	if (id == 0x0000 || id == 0xffff)
		return dev_err_probe(sensor->dev, -ENODEV,
				     "model ID 0x%04llx: no sensor\n", id);
	if (rev != S5K2LA_REVISION)
		dev_warn(sensor->dev, "revision 0x%04llx, stock expects 0x%04x\n",
			 rev, S5K2LA_REVISION);

	dev_info(sensor->dev, "S5K2LA found (model ID 0x%04llx, revision 0x%04llx)\n",
		 id, rev);

	return 0;
}

/*
 * Bring-up: debugfs s5k2la-<i2c device>/regs reads the stream, exposure,
 * gain, frame timing and test pattern registers back through the driver's
 * own bus access. Only while the sensor is powered (streaming, or within
 * the autosuspend delay): powered off, its bus pads are inputs and a read
 * would time out.
 */
static const struct {
	u32 reg;
	const char *name;
} s5k2la_dbg_regs[] = {
	{ CCI_REG16(0xfcfc), "page" },
	{ CCI_REG8(0x0100), "mode_select" },
	{ CCI_REG8(0x0101), "orientation" },
	{ CCI_REG8(0x0005), "frame_count" },
	{ CCI_REG8(0x0104), "grouped_hold" },
	{ CCI_REG16(0x0202), "coarse_int_time" },
	{ CCI_REG16(0x0204), "analogue_gain" },
	{ CCI_REG16(0x020e), "digital_gain" },
	{ CCI_REG16(0x021e), "wdr" },
	{ CCI_REG16(0x0340), "frame_length" },
	{ CCI_REG16(0x0342), "line_length_pck" },
	{ CCI_REG16(0x034c), "x_output_size" },
	{ CCI_REG16(0x034e), "y_output_size" },
	{ CCI_REG16(0x0310), "op_pll_mult" },
	{ CCI_REG8(0x0702), "fll_shift" },
	{ CCI_REG16(0x0704), "cit_shift" },
	{ CCI_REG16(0x0600), "test_pattern" },
	{ CCI_REG16(0x6226), "test_pattern_en" },
};

static int s5k2la_regs_show(struct seq_file *s, void *unused)
{
	struct s5k2la *sensor = s->private;
	unsigned int i;
	u64 val;
	int ret;

	if (pm_runtime_get_if_in_use(sensor->dev) <= 0) {
		seq_puts(s, "powered off\n");
		return 0;
	}

	for (i = 0; i < ARRAY_SIZE(s5k2la_dbg_regs); i++) {
		ret = cci_read(sensor->regmap, s5k2la_dbg_regs[i].reg, &val, NULL);
		if (ret)
			seq_printf(s, "0x%04x %-16s error %d\n",
				   (u32)(s5k2la_dbg_regs[i].reg & CCI_REG_ADDR_MASK),
				   s5k2la_dbg_regs[i].name, ret);
		else
			seq_printf(s, "0x%04x %-16s 0x%04llx (%llu)\n",
				   (u32)(s5k2la_dbg_regs[i].reg & CCI_REG_ADDR_MASK),
				   s5k2la_dbg_regs[i].name, val, val);
	}

	pm_runtime_put(sensor->dev);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(s5k2la_regs);

static int s5k2la_parse_endpoint(struct s5k2la *sensor)
{
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_CPHY,
	};
	struct fwnode_handle *ep;
	unsigned long link_freq_bitmap;
	int ret;

	ep = fwnode_graph_get_next_endpoint(dev_fwnode(sensor->dev), NULL);
	if (!ep)
		return dev_err_probe(sensor->dev, -ENXIO, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &bus_cfg);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(sensor->dev, ret, "endpoint (C-PHY expected)\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != 3) {
		ret = dev_err_probe(sensor->dev, -EINVAL,
				    "3 C-PHY trios needed, %u given\n",
				    bus_cfg.bus.mipi_csi2.num_data_lanes);
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(sensor->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k2la_link_freqs,
				       ARRAY_SIZE(s5k2la_link_freqs),
				       &link_freq_bitmap);
out:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static void s5k2la_put_bus_pads(void *data)
{
	pinctrl_put(data);
}

/*
 * The adapter's "on_i2c"/"off_i2c" states, as stock names them on the
 * hsi2c node (dtbo7.dts fragment@99, hsi2c_30). Optional: without them the
 * bus's pads are left as they are.
 */
static int s5k2la_get_bus_pads(struct s5k2la *sensor, struct i2c_client *client)
{
	struct device *bus = client->adapter->dev.parent;
	struct pinctrl_state *on, *off;
	struct pinctrl *p;

	if (!bus)
		return 0;

	p = pinctrl_get(bus);
	if (IS_ERR(p))
		return PTR_ERR(p) == -EPROBE_DEFER ? -EPROBE_DEFER : 0;

	on = pinctrl_lookup_state(p, "on_i2c");
	off = pinctrl_lookup_state(p, "off_i2c");
	if (IS_ERR(on) || IS_ERR(off)) {
		pinctrl_put(p);
		return 0;
	}

	sensor->bus_pinctrl = p;
	sensor->bus_on = on;
	sensor->bus_off = off;
	dev_info(sensor->dev, "switching the bus's pads (on_i2c/off_i2c)\n");

	return devm_add_action_or_reset(sensor->dev, s5k2la_put_bus_pads, p);
}

static int s5k2la_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5k2la *sensor;
	unsigned long rate;
	unsigned int i;
	char name[32];
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	sensor->dev = dev;

	v4l2_i2c_subdev_init(&sensor->sd, client, &s5k2la_subdev_ops);
	sensor->sd.internal_ops = &s5k2la_internal_ops;

	ret = s5k2la_parse_endpoint(sensor);
	if (ret)
		return ret;

	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return PTR_ERR(sensor->regmap);

	sensor->bb = devm_regulator_get_optional(dev, "bb");
	if (IS_ERR(sensor->bb)) {
		if (PTR_ERR(sensor->bb) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(sensor->bb), "bb supply\n");
		sensor->bb = NULL;
	}

	for (i = 0; i < S5K2LA_NUM_SUPPLIES; i++) {
		sensor->supplies[i] = devm_regulator_get(dev, s5k2la_supply_names[i]);
		if (IS_ERR(sensor->supplies[i]))
			return dev_err_probe(dev, PTR_ERR(sensor->supplies[i]),
					     "%s supply\n", s5k2la_supply_names[i]);
	}

	/* Asserted (low) from the start, as stock holds it at parse time */
	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset), "reset gpio\n");

	ret = s5k2la_get_bus_pads(sensor, client);
	if (ret)
		return ret;

	sensor->inck = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->inck))
		return dev_err_probe(dev, PTR_ERR(sensor->inck), "clock\n");

	rate = clk_get_rate(sensor->inck);
	if (rate != S5K2LA_INCK_RATE)
		return dev_err_probe(dev, -EINVAL, "clock at %lu Hz, %u needed\n",
				     rate, S5K2LA_INCK_RATE);

	ret = s5k2la_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "power on\n");

	ret = s5k2la_identify(sensor);
	if (ret)
		goto err_power_off;

	ret = s5k2la_init_controls(sensor);
	if (ret)
		goto err_power_off;

	sensor->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sensor->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sensor->sd.entity, 1, &sensor->pad);
	if (ret)
		goto err_ctrls;

	sensor->sd.state_lock = sensor->ctrls.lock;
	ret = v4l2_subdev_init_finalize(&sensor->sd);
	if (ret)
		goto err_entity;

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(&sensor->sd);
	if (ret)
		goto err_pm;

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_put_autosuspend(dev);

	/* debugfs s5k2la-<i2c device>/regs, e.g. s5k2la-3-0010 */
	snprintf(name, sizeof(name), "s5k2la-%s", dev_name(dev));
	sensor->debugfs = debugfs_create_dir(name, NULL);
	debugfs_create_file("regs", 0400, sensor->debugfs, sensor,
			    &s5k2la_regs_fops);

	return 0;

err_pm:
	pm_runtime_disable(dev);
	pm_runtime_put_noidle(dev);
	v4l2_subdev_cleanup(&sensor->sd);
err_entity:
	media_entity_cleanup(&sensor->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&sensor->ctrls);
err_power_off:
	s5k2la_power_off(dev);
	return ret;
}

static void s5k2la_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k2la *sensor = to_s5k2la(sd);

	debugfs_remove_recursive(sensor->debugfs);
	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		s5k2la_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(s5k2la_pm_ops, s5k2la_power_off,
				 s5k2la_power_on, NULL);

static const struct of_device_id s5k2la_of_match[] = {
	{ .compatible = "samsung,s5k2la" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5k2la_of_match);

static struct i2c_driver s5k2la_driver = {
	.probe = s5k2la_probe,
	.remove = s5k2la_remove,
	.driver = {
		.name = "s5k2la",
		.pm = pm_ptr(&s5k2la_pm_ops),
		.of_match_table = s5k2la_of_match,
	},
};
module_i2c_driver(s5k2la_driver);

MODULE_DESCRIPTION("Samsung S5K2LA image sensor driver");
MODULE_LICENSE("GPL");
