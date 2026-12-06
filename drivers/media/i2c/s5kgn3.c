// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S5KGN3 image sensor driver
 *
 * The S5KGN3 is the 50 MP wide (main) camera of the Samsung Galaxy S22
 * (SM-S901B, Exynos 2200): 8160x6120 active, MIPI CSI-2 C-PHY, 3 trios,
 * 19.2 MHz input clock. Samsung does not publish its register map;
 * everything written here comes from Samsung's GPL camera driver for the
 * phone (ExtremeXT android_kernel_samsung_s5e9925 mirror,
 * drivers/media/platform/exynos/camera/sensor/module_framework/cis/):
 *
 *  - is-cis-gn3-setA-19p2.h, setting version "GN3_EVT0_Setfile_ver4.6":
 *    the global setting (2898 writes, with its 1 ms wait after the soft
 *    reset and 5 ms after the host interface set-up) and the mode table,
 *    copied verbatim (every entry is a 16-bit write);
 *  - is-cis-gn3.h: the dual sync master setting of stream-on and the mode
 *    attributes (integration limits, gains);
 *  - is-cis-gn3.c: the mode change, stream, exposure, frame length, gain,
 *    white balance and test pattern registers and the crosstalk
 *    calibration write (sensor_gn3_cis_set_cal()), cited at each use.
 *
 * Two modes, both RAW10 at 30 fps over the whole array: the vendor's
 * "2040x1532_30fps" (setfile mode 18, stock module node mode23), four by
 * four binned, for preview; and "4080x3060_60fps_R10" (setfile mode 5,
 * stock mode5 and stock's photo mode), two by two binned to 12.5 MP Bayer,
 * for stills. The vendor runs the 4080x3060 table at 60 fps with a
 * 0x1560 line at 3315.2 Msps (0x0310 = 0x103); here, unless binned_fast is
 * set, its line is the one stock's 4080-pixel-wide "4080x3060_30fps_CROP_R10"
 * table uses at the 2040x1532 mode's rate (0x0342 = 0x2ac0, 0x0310 = 0xca:
 * 2585.6 Msps, frame length 0x16d4 for 30 fps), so the link and the
 * receiver see the rate the smaller mode is proven at, and about half the
 * vendor's pixel rate per line. The rest of the table is the vendor's.
 * A third mode is the full 8160x6120 array (setfile 0, "8160x6120_27fps"),
 * remosaiced to Bayer on the sensor (0x2000eb60 = 0x0200, as for every
 * mode), with the module EEPROM's crosstalk calibration and the golden
 * table written after the global setting as the vendor does, and the
 * remosaic's white balance gains (V4L2 red and blue balance). Its 0x2ac0
 * line runs at the preview mode's 2585.6 Msps unless full_fast (the
 * vendor's 3046.4 Msps), at 15 fps by default.
 * About the first mode: C-PHY, 3 trios at 2585.6 Msps: the table's OP PLL
 * (0x0310 = 0xca), the module node's 0xa19 and the default of the vendor's
 * "8k_A2A2" adaptive MIPI set, the lowest rate any stock mode uses. The set
 * also has 2547.2 (0xc7) and 2483.2 Msps (0xc2), which the vendor picks
 * for some radio channels; mipi_index selects one at probe. The link
 * frequency reported is half the symbol rate. Stock streams this sensor
 * scrambled (is_sensor0 "scramble") and with LRTE packet delimiters
 * (module node LRTE_ENABLE in every mode); neither is written by the
 * vendor's sensor driver, so the tables turn them on, and the receiver
 * must be told (the CSIS node's samsung,descramble and
 * google,lrte-packet-delimiters). Stream-on writes 0x0100 = 0x0103, mirror
 * and flip, and the vendor reports Bayer order GB/RG (cis_gn3_probe(); the
 * stock camera HAL's colorFilterArrangement for the wide is GBRG).
 *
 * Not done: the calibration for the binned modes (the vendor writes it
 * for every mode; here only for the full resolution one), retention (the
 * vendor keeps the global setting in the sensor's SRAM across power
 * cycles), the dual sync pin choice, AEB and the PDAF data on virtual
 * channel 2.
 *
 * Power-up follows the stock power sequence (dtbo7.dts is_sensor_gn3
 * power_seq scenario_normal_on) for the sensor's own rails: the buck-boost
 * if given, BUCK2, VDDA_2.2V_CAM (300 us), VDDIO_1.8V_CAM, VDDIO_1.8V_SUB,
 * VDDPHY_0.92V_CAM, VDDD_0.92V_CAM, the bus pads to I2C, the clock on
 * (1.5 ms), reset released (3 ms). The autofocus actuator's and the OIS's
 * rails (VDDAF_3.2V_CAM, VDDAF_2.8V_SUB, VDDD_3.2V_OIS, VDDOIS_2.8V_SUB,
 * VDDD_1.8V_OIS; two of them from the S2MPS26) belong to devices on other
 * buses and are left off. Power-down is stock's scenario_normal_off for the
 * same rails: 250 us, the clock off, reset (10 us), VDDPHY, VDDD (10 us),
 * the bus pads off, VDDIO_CAM (10 us), VDDIO_SUB (10 us), VDDA, BUCK2.
 * BUCK2, VDDIO_1.8V_CAM and VDDIO_1.8V_SUB are shared with the other
 * cameras; the regulator core keeps them on while any of them holds them.
 */

#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/of.h>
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

/* SMIA-style registers, as is-cis-gn3.c uses them */
#define S5KGN3_REG_MODEL_ID		CCI_REG16(0x0000)	/* log_gn3 "model_id" */
#define S5KGN3_REG_REVISION		CCI_REG16(0x0002)	/* stock rev_reg */
#define S5KGN3_REVISION			0xc000			/* rev_reg = <0x02 0x02 0xc000> */
/* What the Galaxy S22 (SM-S901B) this driver was brought up on reads */
#define S5KGN3_REVISION_A0		0xa000
#define S5KGN3_REG_FRAME_COUNT		CCI_REG8(0x0005)
/* stream_on: 0x0100 = 0x0103, mode_select 1 and image_orientation 3 */
#define S5KGN3_REG_MODE_ORIENT		CCI_REG16(0x0100)
#define S5KGN3_MODE_STREAMING		0x0103
#define S5KGN3_MODE_STANDBY		0x0003			/* stream_off */
#define S5KGN3_REG_HOLD			CCI_REG8(0x0104)	/* group_param_hold_func */
#define S5KGN3_REG_COARSE_INT		CCI_REG16(0x0202)	/* set_exposure_time */
#define S5KGN3_REG_ANALOG_GAIN		CCI_REG16(0x0204)	/* set_analog_gain */
#define S5KGN3_REG_DIGITAL_GAIN		CCI_REG16(0x020e)	/* set_digital_gain */
#define S5KGN3_REG_OP_PLL_MULT		CCI_REG16(0x0310)	/* the MIPI settings */
#define S5KGN3_REG_FRAME_LENGTH		CCI_REG16(0x0340)	/* set_frame_duration */
#define S5KGN3_REG_TEST_PATTERN		CCI_REG16(0x0600)	/* set_test_pattern */
#define S5KGN3_REG_TEST_PATTERN2	CCI_REG16(0x0620)	/* set_test_pattern */
#define S5KGN3_REG_FLL_SHIFT		CCI_REG8(0x0702)	/* set_frame_duration */
#define S5KGN3_REG_CIT_SHIFT		CCI_REG8(0x0704)	/* set_exposure_time */
#define S5KGN3_REG_FAST_CHANGE		CCI_REG16(0x0b30)	/* mode_change: 0xff, off */
#define S5KGN3_REG_AEB			CCI_REG8(0x0e00)	/* mode_change: AEB off */
#define S5KGN3_REG_PAGE_UNLOCK		CCI_REG16(0x6000)
#define S5KGN3_PAGE_UNLOCKED		0x0005
#define S5KGN3_PAGE_LOCKED		0x0085

/*
 * is-cis-gn3.h sensor_gn3_common_mode_attr[]: the same gains for both modes
 * used (setfile modes 5 and 18); the integration limits are per mode
 */
#define S5KGN3_AGAIN_MIN		0x20	/* get_min_analog_gain: 1x */
#define S5KGN3_DGAIN_MIN		0x100	/* get_min_digital_gain: 1x */
#define S5KGN3_DGAIN_MAX		0x0c00
#define S5KGN3_FLL_MAX			0xffff

#define S5KGN3_INCK_RATE		19200000
/* sensor_gn3_pllinfo_A_*: the same pclk in every mode */
#define S5KGN3_PIXEL_RATE		1920000000ULL	/* pclk */
/* About 1/60 s in the preview mode's lines of 4.77 us; the vendor leaves it to its AE */
#define S5KGN3_EXPOSURE_DEFAULT		3496

/* Stock power_seq delays (us) */
#define S5KGN3_VDDA_DELAY_US		300
#define S5KGN3_VDDD_DELAY_US		1
#define S5KGN3_MCLK_DELAY_US		1500
#define S5KGN3_RESET_DELAY_US		3000
#define S5KGN3_OFF_DELAY_US		250
#define S5KGN3_OFF_STEP_US		10
/* The global setting's I2C_MODE_DELAYs */
#define S5KGN3_SOFT_RESET_DELAY_US	1000
#define S5KGN3_INIT_DELAY_US		5000

#define S5KGN3_MBUS_CODE		MEDIA_BUS_FMT_SGBRG10_1X10

/*
 * The vendor's "8k_A2A2" MIPI settings for this mode: 0x0310 and the C-PHY
 * symbol rate, reported as half that (sensor_gn3_setfile_A_19p2_mipi_
 * 8k_A2A2_2585p6/2547p2/2483p2_mhz)
 */
static const struct {
	u16 op_pll_mult;
	s64 link_freq;
} s5kgn3_mipi[] = {
	{ 0x00ca, 1292800000 },	/* 2585.6 Msps, the table's */
	{ 0x00c7, 1273600000 },	/* 2547.2 Msps */
	{ 0x00c2, 1241600000 },	/* 2483.2 Msps */
};

/* The vendor's binned 4080x3060 line at 3315.2 Msps (full12b set) */
#define S5KGN3_LINK_FREQ_FAST		1657600000
#define S5KGN3_LINK_FREQ_FAST_INDEX	3
#define S5KGN3_OP_PLL_FAST		0x0103

/* The vendor's 8160x6120 rate, 3046.4 Msps (full10b set) */
#define S5KGN3_LINK_FREQ_FULL		1523200000
#define S5KGN3_LINK_FREQ_FULL_INDEX	4
#define S5KGN3_OP_PLL_FULL		0x00ee

static const s64 s5kgn3_link_freqs[] = {
	1292800000, 1273600000, 1241600000, S5KGN3_LINK_FREQ_FAST,
	S5KGN3_LINK_FREQ_FULL,
};

static bool full_fast;
module_param(full_fast, bool, 0444);
MODULE_PARM_DESC(full_fast, "8160x6120 at the vendor's 3046.4 Msps (default: 2585.6 Msps)");

static bool xtc = true;
module_param(xtc, bool, 0644);
MODULE_PARM_DESC(xtc, "8160x6120: write the module EEPROM's crosstalk calibration and the golden table (default on)");

static bool binned_fast;
module_param(binned_fast, bool, 0444);
MODULE_PARM_DESC(binned_fast, "4080x3060 with the vendor's 60 fps line at 3315.2 Msps (default: its 30 fps line at 2585.6 Msps)");

static unsigned int mipi_index;
module_param(mipi_index, uint, 0444);
MODULE_PARM_DESC(mipi_index, "C-PHY rate at probe: 0 2585.6 Msps (default), 1 2547.2, 2 2483.2");

/*
 * is-cis-gn3-setA-19p2.h: sensor_gn3_setfile_A_19p2_Global in three parts
 * around its two I2C_MODE_DELAYs
 */
static const struct cci_reg_sequence s5kgn3_global_reset_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0x6018), 0x0001 },
};

static const struct cci_reg_sequence s5kgn3_global_init_regs[] = {
	{ CCI_REG16(0xfcfc), 0x2002 },
	{ CCI_REG16(0xb7f0), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x7002), 0x0008 },
	{ CCI_REG16(0x7004), 0x12c0 },
	{ CCI_REG16(0x70b8), 0x48c8 },
	{ CCI_REG16(0x6014), 0x0001 },
};

/* The rest of the global setting (2888 writes) */
static const struct cci_reg_sequence s5kgn3_global_regs[] = {
	{ CCI_REG16(0x6000), 0x0085 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0x6028), 0x2001 },
	{ CCI_REG16(0x602a), 0xca24 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x06bf },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0646 },
	{ CCI_REG16(0x6f12), 0xff48 },
	{ CCI_REG16(0x6f12), 0x0d46 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x4468 },
	{ CCI_REG16(0x6f12), 0x200c },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0746 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xe6fd },
	{ CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xe7fd },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xddfd },
	{ CCI_REG16(0x6f12), 0xb5f5 },
	{ CCI_REG16(0x6f12), 0x044f },
	{ CCI_REG16(0x6f12), 0x0ad1 },
	{ CCI_REG16(0x6f12), 0xf548 },
	{ CCI_REG16(0x6f12), 0x0178 },
	{ CCI_REG16(0x6f12), 0x0029 },
	{ CCI_REG16(0x6f12), 0x06d0 },
	{ CCI_REG16(0x6f12), 0xf449 },
	{ CCI_REG16(0x6f12), 0x4288 },
	{ CCI_REG16(0x6f12), 0x8a80 },
	{ CCI_REG16(0x6f12), 0x8288 },
	{ CCI_REG16(0x6f12), 0x0a81 },
	{ CCI_REG16(0x6f12), 0xc088 },
	{ CCI_REG16(0x6f12), 0x4883 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf081 },
	{ CCI_REG16(0x6f12), 0x7fb5 },
	{ CCI_REG16(0x6f12), 0x0446 },
	{ CCI_REG16(0x6f12), 0xed48 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x8568 },
	{ CCI_REG16(0x6f12), 0x280c },
	{ CCI_REG16(0x6f12), 0xa9b2 },
	{ CCI_REG16(0x6f12), 0x0646 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xc3fd },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xcafd },
	{ CCI_REG16(0x6f12), 0xa9b2 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xbbfd },
	{ CCI_REG16(0x6f12), 0xa07a },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x28d0 },
	{ CCI_REG16(0x6f12), 0xe6a0 },
	{ CCI_REG16(0x6f12), 0x0fc8 },
	{ CCI_REG16(0x6f12), 0x8de8 },
	{ CCI_REG16(0x6f12), 0x0f00 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0x2074 },
	{ CCI_REG16(0x6f12), 0x6a46 },
	{ CCI_REG16(0x6f12), 0x2318 },
	{ CCI_REG16(0x6f12), 0x217c },
	{ CCI_REG16(0x6f12), 0x83f8 },
	{ CCI_REG16(0x6f12), 0x2010 },
	{ CCI_REG16(0x6f12), 0x218b },
	{ CCI_REG16(0x6f12), 0x237c },
	{ CCI_REG16(0x6f12), 0xc140 },
	{ CCI_REG16(0x6f12), 0xc907 },
	{ CCI_REG16(0x6f12), 0x00d0 },
	{ CCI_REG16(0x6f12), 0x115c },
	{ CCI_REG16(0x6f12), 0x401c },
	{ CCI_REG16(0x6f12), 0x1944 },
	{ CCI_REG16(0x6f12), 0x2174 },
	{ CCI_REG16(0x6f12), 0x1028 },
	{ CCI_REG16(0x6f12), 0xf0d3 },
	{ CCI_REG16(0x6f12), 0xdf48 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0x1c01 },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x0dd1 },
	{ CCI_REG16(0x6f12), 0xde48 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0x840b },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x08d1 },
	{ CCI_REG16(0x6f12), 0xdc48 },
	{ CCI_REG16(0x6f12), 0xf022 },
	{ CCI_REG16(0x6f12), 0x0168 },
	{ CCI_REG16(0x6f12), 0x04f1 },
	{ CCI_REG16(0x6f12), 0x3000 },
	{ CCI_REG16(0x6f12), 0x01f5 },
	{ CCI_REG16(0x6f12), 0xd461 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x9efd },
	{ CCI_REG16(0x6f12), 0x7fbd },
	{ CCI_REG16(0x6f12), 0xd64a },
	{ CCI_REG16(0x6f12), 0xb2f8 },
	{ CCI_REG16(0x6f12), 0xb41b },
	{ CCI_REG16(0x6f12), 0x0905 },
	{ CCI_REG16(0x6f12), 0x08d5 },
	{ CCI_REG16(0x6f12), 0x92f8 },
	{ CCI_REG16(0x6f12), 0xc71b },
	{ CCI_REG16(0x6f12), 0xd2f8 },
	{ CCI_REG16(0x6f12), 0xb83b },
	{ CCI_REG16(0x6f12), 0x33f8 },
	{ CCI_REG16(0x6f12), 0x1110 },
	{ CCI_REG16(0x6f12), 0x0b0a },
	{ CCI_REG16(0x6f12), 0x8370 },
	{ CCI_REG16(0x6f12), 0x4173 },
	{ CCI_REG16(0x6f12), 0xb2f8 },
	{ CCI_REG16(0x6f12), 0xb41b },
	{ CCI_REG16(0x6f12), 0xc904 },
	{ CCI_REG16(0x6f12), 0x0ed5 },
	{ CCI_REG16(0x6f12), 0x92f8 },
	{ CCI_REG16(0x6f12), 0xc81b },
	{ CCI_REG16(0x6f12), 0xd2f8 },
	{ CCI_REG16(0x6f12), 0xb83b },
	{ CCI_REG16(0x6f12), 0x33f8 },
	{ CCI_REG16(0x6f12), 0x1120 },
	{ CCI_REG16(0x6f12), 0x491c },
	{ CCI_REG16(0x6f12), 0x33f8 },
	{ CCI_REG16(0x6f12), 0x1110 },
	{ CCI_REG16(0x6f12), 0x130a },
	{ CCI_REG16(0x6f12), 0x0372 },
	{ CCI_REG16(0x6f12), 0x4272 },
	{ CCI_REG16(0x6f12), 0x0a0a },
	{ CCI_REG16(0x6f12), 0xc274 },
	{ CCI_REG16(0x6f12), 0x0175 },
	{ CCI_REG16(0x6f12), 0x7047 },
	{ CCI_REG16(0x6f12), 0x70b5 },
	{ CCI_REG16(0x6f12), 0x0646 },
	{ CCI_REG16(0x6f12), 0xbc48 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xc468 },
	{ CCI_REG16(0x6f12), 0x200c },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0546 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x62fd },
	{ CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x73fd },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x5afd },
	{ CCI_REG16(0x6f12), 0x06f1 },
	{ CCI_REG16(0x6f12), 0xb900 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0x7040 },
	{ CCI_REG16(0x6f12), 0xc6e7 },
	{ CCI_REG16(0x6f12), 0x70b5 },
	{ CCI_REG16(0x6f12), 0xb148 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x0469 },
	{ CCI_REG16(0x6f12), 0x200c },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0546 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x4cfd },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x63fd },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x45fd },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0x7040 },
	{ CCI_REG16(0x6f12), 0xaa48 },
	{ CCI_REG16(0x6f12), 0xc830 },
	{ CCI_REG16(0x6f12), 0xb1e7 },
	{ CCI_REG16(0x6f12), 0x70b5 },
	{ CCI_REG16(0x6f12), 0xa748 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x4469 },
	{ CCI_REG16(0x6f12), 0x200c },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0546 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x37fd },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x53fd },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x30fd },
	{ CCI_REG16(0x6f12), 0xa74a },
	{ CCI_REG16(0x6f12), 0x92f8 },
	{ CCI_REG16(0x6f12), 0xa002 },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x17d0 },
	{ CCI_REG16(0x6f12), 0x9e48 },
	{ CCI_REG16(0x6f12), 0xb2f8 },
	{ CCI_REG16(0x6f12), 0xb43b },
	{ CCI_REG16(0x6f12), 0xc830 },
	{ CCI_REG16(0x6f12), 0x02f6 },
	{ CCI_REG16(0x6f12), 0x3511 },
	{ CCI_REG16(0x6f12), 0x1b05 },
	{ CCI_REG16(0x6f12), 0x03d5 },
	{ CCI_REG16(0x6f12), 0x8378 },
	{ CCI_REG16(0x6f12), 0x8b70 },
	{ CCI_REG16(0x6f12), 0x437b },
	{ CCI_REG16(0x6f12), 0x4b73 },
	{ CCI_REG16(0x6f12), 0xb2f8 },
	{ CCI_REG16(0x6f12), 0xb42b },
	{ CCI_REG16(0x6f12), 0xd204 },
	{ CCI_REG16(0x6f12), 0x07d5 },
	{ CCI_REG16(0x6f12), 0x027a },
	{ CCI_REG16(0x6f12), 0x0a72 },
	{ CCI_REG16(0x6f12), 0x427a },
	{ CCI_REG16(0x6f12), 0x4a72 },
	{ CCI_REG16(0x6f12), 0xc27c },
	{ CCI_REG16(0x6f12), 0xca74 },
	{ CCI_REG16(0x6f12), 0x007d },
	{ CCI_REG16(0x6f12), 0x0875 },
	{ CCI_REG16(0x6f12), 0x70bd },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0646 },
	{ CCI_REG16(0x6f12), 0x8f48 },
	{ CCI_REG16(0x6f12), 0x0d46 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x8469 },
	{ CCI_REG16(0x6f12), 0x200c },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0746 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x06fd },
	{ CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x25fd },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xfdfc },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x8f48 },
	{ CCI_REG16(0x6f12), 0x6ae7 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0446 },
	{ CCI_REG16(0x6f12), 0x8348 },
	{ CCI_REG16(0x6f12), 0x0e46 },
	{ CCI_REG16(0x6f12), 0x017a },
	{ CCI_REG16(0x6f12), 0xc1b3 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0xe210 },
	{ CCI_REG16(0x6f12), 0x8a4a },
	{ CCI_REG16(0x6f12), 0x8b4b },
	{ CCI_REG16(0x6f12), 0x8b4d },
	{ CCI_REG16(0x6f12), 0x59b9 },
	{ CCI_REG16(0x6f12), 0x1178 },
	{ CCI_REG16(0x6f12), 0x80f8 },
	{ CCI_REG16(0x6f12), 0xe110 },
	{ CCI_REG16(0x6f12), 0x1978 },
	{ CCI_REG16(0x6f12), 0x80f8 },
	{ CCI_REG16(0x6f12), 0xdf10 },
	{ CCI_REG16(0x6f12), 0x2978 },
	{ CCI_REG16(0x6f12), 0x80f8 },
	{ CCI_REG16(0x6f12), 0xe010 },
	{ CCI_REG16(0x6f12), 0x0121 },
	{ CCI_REG16(0x6f12), 0x80f8 },
	{ CCI_REG16(0x6f12), 0xe210 },
	{ CCI_REG16(0x6f12), 0x7f4f },
	{ CCI_REG16(0x6f12), 0x0021 },
	{ CCI_REG16(0x6f12), 0x97f8 },
	{ CCI_REG16(0x6f12), 0x9ccb },
	{ CCI_REG16(0x6f12), 0xbcf1 },
	{ CCI_REG16(0x6f12), 0x000f },
	{ CCI_REG16(0x6f12), 0x04d1 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0xdec0 },
	{ CCI_REG16(0x6f12), 0xbcf1 },
	{ CCI_REG16(0x6f12), 0x000f },
	{ CCI_REG16(0x6f12), 0x0ad0 },
	{ CCI_REG16(0x6f12), 0x97f8 },
	{ CCI_REG16(0x6f12), 0xcfc9 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0x09e0 },
	{ CCI_REG16(0x6f12), 0xf445 },
	{ CCI_REG16(0x6f12), 0x04d1 },
	{ CCI_REG16(0x6f12), 0x6181 },
	{ CCI_REG16(0x6f12), 0x1170 },
	{ CCI_REG16(0x6f12), 0x1970 },
	{ CCI_REG16(0x6f12), 0x2970 },
	{ CCI_REG16(0x6f12), 0x0be0 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0xe1c0 },
	{ CCI_REG16(0x6f12), 0x82f8 },
	{ CCI_REG16(0x6f12), 0x00c0 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0xdf20 },
	{ CCI_REG16(0x6f12), 0x1a70 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0xe020 },
	{ CCI_REG16(0x6f12), 0x2a70 },
	{ CCI_REG16(0x6f12), 0x80f8 },
	{ CCI_REG16(0x6f12), 0xe210 },
	{ CCI_REG16(0x6f12), 0x97f8 },
	{ CCI_REG16(0x6f12), 0x9c1b },
	{ CCI_REG16(0x6f12), 0x80f8 },
	{ CCI_REG16(0x6f12), 0xde10 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xdffc },
	{ CCI_REG16(0x6f12), 0xa188 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x0844 },
	{ CCI_REG16(0x6f12), 0xa080 },
	{ CCI_REG16(0x6f12), 0x6148 },
	{ CCI_REG16(0x6f12), 0xc569 },
	{ CCI_REG16(0x6f12), 0x2f0c },
	{ CCI_REG16(0x6f12), 0xa9b2 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xacfc },
	{ CCI_REG16(0x6f12), 0x3146 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xd5fc },
	{ CCI_REG16(0x6f12), 0xa9b2 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xa1bc },
	{ CCI_REG16(0x6f12), 0x70b5 },
	{ CCI_REG16(0x6f12), 0x5748 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x046a },
	{ CCI_REG16(0x6f12), 0x200c },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0546 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x98fc },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xc8fc },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x91fc },
	{ CCI_REG16(0x6f12), 0x5849 },
	{ CCI_REG16(0x6f12), 0xb1f8 },
	{ CCI_REG16(0x6f12), 0x7c0b },
	{ CCI_REG16(0x6f12), 0x20f4 },
	{ CCI_REG16(0x6f12), 0x0070 },
	{ CCI_REG16(0x6f12), 0xa1f8 },
	{ CCI_REG16(0x6f12), 0x7c0b },
	{ CCI_REG16(0x6f12), 0x91f8 },
	{ CCI_REG16(0x6f12), 0xfe23 },
	{ CCI_REG16(0x6f12), 0x002a },
	{ CCI_REG16(0x6f12), 0x07d0 },
	{ CCI_REG16(0x6f12), 0x584a },
	{ CCI_REG16(0x6f12), 0x5289 },
	{ CCI_REG16(0x6f12), 0x002a },
	{ CCI_REG16(0x6f12), 0x03d0 },
	{ CCI_REG16(0x6f12), 0x40f4 },
	{ CCI_REG16(0x6f12), 0x0070 },
	{ CCI_REG16(0x6f12), 0xa1f8 },
	{ CCI_REG16(0x6f12), 0x7c0b },
	{ CCI_REG16(0x6f12), 0x70bd },
	{ CCI_REG16(0x6f12), 0x70b5 },
	{ CCI_REG16(0x6f12), 0x0c46 },
	{ CCI_REG16(0x6f12), 0x0546 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xaffc },
	{ CCI_REG16(0x6f12), 0x524a },
	{ CCI_REG16(0x6f12), 0xd2f8 },
	{ CCI_REG16(0x6f12), 0x7c19 },
	{ CCI_REG16(0x6f12), 0xc140 },
	{ CCI_REG16(0x6f12), 0x2960 },
	{ CCI_REG16(0x6f12), 0xd2f8 },
	{ CCI_REG16(0x6f12), 0x7c09 },
	{ CCI_REG16(0x6f12), 0x2060 },
	{ CCI_REG16(0x6f12), 0x70bd },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x4e4e },
	{ CCI_REG16(0x6f12), 0x96f8 },
	{ CCI_REG16(0x6f12), 0x530a },
	{ CCI_REG16(0x6f12), 0x0128 },
	{ CCI_REG16(0x6f12), 0x30d1 },
	{ CCI_REG16(0x6f12), 0x4a48 },
	{ CCI_REG16(0x6f12), 0xdff8 },
	{ CCI_REG16(0x6f12), 0x0c81 },
	{ CCI_REG16(0x6f12), 0xd0f8 },
	{ CCI_REG16(0x6f12), 0x7c59 },
	{ CCI_REG16(0x6f12), 0xb8f8 },
	{ CCI_REG16(0x6f12), 0x5a44 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x9bfc },
	{ CCI_REG16(0x6f12), 0x08b1 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x9dfc },
	{ CCI_REG16(0x6f12), 0x0746 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x9ffc },
	{ CCI_REG16(0x6f12), 0x0744 },
	{ CCI_REG16(0x6f12), 0x3f1d },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x8cfc },
	{ CCI_REG16(0x6f12), 0x8740 },
	{ CCI_REG16(0x6f12), 0x3848 },
	{ CCI_REG16(0x6f12), 0xe219 },
	{ CCI_REG16(0x6f12), 0x4446 },
	{ CCI_REG16(0x6f12), 0x30f8 },
	{ CCI_REG16(0x6f12), 0x7e1f },
	{ CCI_REG16(0x6f12), 0x1144 },
	{ CCI_REG16(0x6f12), 0xc8f8 },
	{ CCI_REG16(0x6f12), 0xec19 },
	{ CCI_REG16(0x6f12), 0x4088 },
	{ CCI_REG16(0x6f12), 0xe919 },
	{ CCI_REG16(0x6f12), 0x081a },
	{ CCI_REG16(0x6f12), 0x4ff0 },
	{ CCI_REG16(0x6f12), 0x0008 },
	{ CCI_REG16(0x6f12), 0x401e },
	{ CCI_REG16(0x6f12), 0x4146 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x8efc },
	{ CCI_REG16(0x6f12), 0xc4f8 },
	{ CCI_REG16(0x6f12), 0xf009 },
	{ CCI_REG16(0x6f12), 0xd4f8 },
	{ CCI_REG16(0x6f12), 0xec19 },
	{ CCI_REG16(0x6f12), 0x8842 },
	{ CCI_REG16(0x6f12), 0x05d2 },
	{ CCI_REG16(0x6f12), 0x86f8 },
	{ CCI_REG16(0x6f12), 0x538a },
	{ CCI_REG16(0x6f12), 0xc4f8 },
	{ CCI_REG16(0x6f12), 0xec89 },
	{ CCI_REG16(0x6f12), 0xc4f8 },
	{ CCI_REG16(0x6f12), 0xf089 },
	{ CCI_REG16(0x6f12), 0x3448 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0x9100 },
	{ CCI_REG16(0x6f12), 0x63e6 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0646 },
	{ CCI_REG16(0x6f12), 0x2048 },
	{ CCI_REG16(0x6f12), 0x0c46 },
	{ CCI_REG16(0x6f12), 0x0d46 },
	{ CCI_REG16(0x6f12), 0x807a },
	{ CCI_REG16(0x6f12), 0x0128 },
	{ CCI_REG16(0x6f12), 0x14d1 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x5ffc },
	{ CCI_REG16(0x6f12), 0x2b4d },
	{ CCI_REG16(0x6f12), 0x234f },
	{ CCI_REG16(0x6f12), 0xd5f8 },
	{ CCI_REG16(0x6f12), 0xf819 },
	{ CCI_REG16(0x6f12), 0x8140 },
	{ CCI_REG16(0x6f12), 0xd7f8 },
	{ CCI_REG16(0x6f12), 0xe009 },
	{ CCI_REG16(0x6f12), 0x401a },
	{ CCI_REG16(0x6f12), 0xa042 },
	{ CCI_REG16(0x6f12), 0x07d3 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x53fc },
	{ CCI_REG16(0x6f12), 0xd5f8 },
	{ CCI_REG16(0x6f12), 0xf819 },
	{ CCI_REG16(0x6f12), 0x8140 },
	{ CCI_REG16(0x6f12), 0xd7f8 },
	{ CCI_REG16(0x6f12), 0xe009 },
	{ CCI_REG16(0x6f12), 0x441a },
	{ CCI_REG16(0x6f12), 0x2546 },
	{ CCI_REG16(0x6f12), 0x1248 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xc46a },
	{ CCI_REG16(0x6f12), 0x200c },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0746 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x0dfc },
	{ CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x59fc },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x02bc },
	{ CCI_REG16(0x6f12), 0x1249 },
	{ CCI_REG16(0x6f12), 0x10b5 },
	{ CCI_REG16(0x6f12), 0x0939 },
	{ CCI_REG16(0x6f12), 0x0922 },
	{ CCI_REG16(0x6f12), 0x01f1 },
	{ CCI_REG16(0x6f12), 0x8c00 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x4ffc },
	{ CCI_REG16(0x6f12), 0x1649 },
	{ CCI_REG16(0x6f12), 0x0548 },
	{ CCI_REG16(0x6f12), 0x91f8 },
	{ CCI_REG16(0x6f12), 0xf928 },
	{ CCI_REG16(0x6f12), 0x00f8 },
	{ CCI_REG16(0x6f12), 0xe32f },
	{ CCI_REG16(0x6f12), 0x91f8 },
	{ CCI_REG16(0x6f12), 0xcc17 },
	{ CCI_REG16(0x6f12), 0x4170 },
	{ CCI_REG16(0x6f12), 0x10bd },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x5540 },
	{ CCI_REG16(0x6f12), 0x2002 },
	{ CCI_REG16(0x6f12), 0x8120 },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0x8400 },
	{ CCI_REG16(0x6f12), 0x0101 },
	{ CCI_REG16(0x6f12), 0x0101 },
	{ CCI_REG16(0x6f12), 0x0101 },
	{ CCI_REG16(0x6f12), 0x0101 },
	{ CCI_REG16(0x6f12), 0x0101 },
	{ CCI_REG16(0x6f12), 0x0101 },
	{ CCI_REG16(0x6f12), 0x0201 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x0e00 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x3a50 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x0d90 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x4385 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0xe9d0 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0xe980 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0xea10 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x4d80 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x5700 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x6700 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x31f0 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x75d0 },
	{ CCI_REG16(0x6f12), 0xf748 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0xe300 },
	{ CCI_REG16(0x6f12), 0x7047 },
	{ CCI_REG16(0x6f12), 0x10b5 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x1dfc },
	{ CCI_REG16(0x6f12), 0x0446 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x1ffc },
	{ CCI_REG16(0x6f12), 0x44ea },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0xc4b2 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x1ffc },
	{ CCI_REG16(0x6f12), 0x0221 },
	{ CCI_REG16(0x6f12), 0x0322 },
	{ CCI_REG16(0x6f12), 0xa0f5 },
	{ CCI_REG16(0x6f12), 0x0060 },
	{ CCI_REG16(0x6f12), 0xe338 },
	{ CCI_REG16(0x6f12), 0x02d0 },
	{ CCI_REG16(0x6f12), 0x0228 },
	{ CCI_REG16(0x6f12), 0x1dd1 },
	{ CCI_REG16(0x6f12), 0x0ce0 },
	{ CCI_REG16(0x6f12), 0xec48 },
	{ CCI_REG16(0x6f12), 0x012c },
	{ CCI_REG16(0x6f12), 0x04d0 },
	{ CCI_REG16(0x6f12), 0x022c },
	{ CCI_REG16(0x6f12), 0x03d0 },
	{ CCI_REG16(0x6f12), 0x032c },
	{ CCI_REG16(0x6f12), 0x03d0 },
	{ CCI_REG16(0x6f12), 0x14e0 },
	{ CCI_REG16(0x6f12), 0x0121 },
	{ CCI_REG16(0x6f12), 0x8170 },
	{ CCI_REG16(0x6f12), 0x11e0 },
	{ CCI_REG16(0x6f12), 0x8270 },
	{ CCI_REG16(0x6f12), 0x0fe0 },
	{ CCI_REG16(0x6f12), 0x012c },
	{ CCI_REG16(0x6f12), 0x04d0 },
	{ CCI_REG16(0x6f12), 0x022c },
	{ CCI_REG16(0x6f12), 0x06d0 },
	{ CCI_REG16(0x6f12), 0x032c },
	{ CCI_REG16(0x6f12), 0x07d0 },
	{ CCI_REG16(0x6f12), 0x08e0 },
	{ CCI_REG16(0x6f12), 0xe249 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0x8871 },
	{ CCI_REG16(0x6f12), 0x04e0 },
	{ CCI_REG16(0x6f12), 0xe048 },
	{ CCI_REG16(0x6f12), 0x8271 },
	{ CCI_REG16(0x6f12), 0x01e0 },
	{ CCI_REG16(0x6f12), 0xdf48 },
	{ CCI_REG16(0x6f12), 0x8171 },
	{ CCI_REG16(0x6f12), 0xdd48 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0xe400 },
	{ CCI_REG16(0x6f12), 0x9fe7 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x1446 },
	{ CCI_REG16(0x6f12), 0x0e46 },
	{ CCI_REG16(0x6f12), 0x8046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xf3fb },
	{ CCI_REG16(0x6f12), 0xb0b1 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xf5fb },
	{ CCI_REG16(0x6f12), 0x0228 },
	{ CCI_REG16(0x6f12), 0x3fd0 },
	{ CCI_REG16(0x6f12), 0x0320 },
	{ CCI_REG16(0x6f12), 0xd64b },
	{ CCI_REG16(0x6f12), 0xb3f8 },
	{ CCI_REG16(0x6f12), 0x5e11 },
	{ CCI_REG16(0x6f12), 0x89b2 },
	{ CCI_REG16(0x6f12), 0x01f1 },
	{ CCI_REG16(0x6f12), 0x8041 },
	{ CCI_REG16(0x6f12), 0x4a88 },
	{ CCI_REG16(0x6f12), 0x22f0 },
	{ CCI_REG16(0x6f12), 0xe002 },
	{ CCI_REG16(0x6f12), 0x42ea },
	{ CCI_REG16(0x6f12), 0x4012 },
	{ CCI_REG16(0x6f12), 0x4a80 },
	{ CCI_REG16(0x6f12), 0xb3f8 },
	{ CCI_REG16(0x6f12), 0x6e11 },
	{ CCI_REG16(0x6f12), 0x89b2 },
	{ CCI_REG16(0x6f12), 0x01f1 },
	{ CCI_REG16(0x6f12), 0x8041 },
	{ CCI_REG16(0x6f12), 0x8880 },
	{ CCI_REG16(0x6f12), 0xce48 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xc56b },
	{ CCI_REG16(0x6f12), 0x280c },
	{ CCI_REG16(0x6f12), 0xa9b2 },
	{ CCI_REG16(0x6f12), 0x0746 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x6afb },
	{ CCI_REG16(0x6f12), 0x2246 },
	{ CCI_REG16(0x6f12), 0x3146 },
	{ CCI_REG16(0x6f12), 0x4046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xd8fb },
	{ CCI_REG16(0x6f12), 0xa9b2 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x60fb },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xd6fb },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x15d0 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xd7fb },
	{ CCI_REG16(0x6f12), 0x0128 },
	{ CCI_REG16(0x6f12), 0x11d1 },
	{ CCI_REG16(0x6f12), 0xc248 },
	{ CCI_REG16(0x6f12), 0x0421 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0x6121 },
	{ CCI_REG16(0x6f12), 0x04f8 },
	{ CCI_REG16(0x6f12), 0x382f },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0x7101 },
	{ CCI_REG16(0x6f12), 0x6070 },
	{ CCI_REG16(0x6f12), 0xbf48 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xcefb },
	{ CCI_REG16(0x6f12), 0xbe48 },
	{ CCI_REG16(0x6f12), 0x2178 },
	{ CCI_REG16(0x6f12), 0x00f8 },
	{ CCI_REG16(0x6f12), 0x311f },
	{ CCI_REG16(0x6f12), 0x6178 },
	{ CCI_REG16(0x6f12), 0x0174 },
	{ CCI_REG16(0x6f12), 0x75e5 },
	{ CCI_REG16(0x6f12), 0x0420 },
	{ CCI_REG16(0x6f12), 0xbee7 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0e46 },
	{ CCI_REG16(0x6f12), 0x0546 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xc4fb },
	{ CCI_REG16(0x6f12), 0x0528 },
	{ CCI_REG16(0x6f12), 0x12d0 },
	{ CCI_REG16(0x6f12), 0xb348 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x446d },
	{ CCI_REG16(0x6f12), 0x200c },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0746 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x33fb },
	{ CCI_REG16(0x6f12), 0x3146 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xbbfb },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x28bb },
	{ CCI_REG16(0x6f12), 0xad49 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xc878 },
	{ CCI_REG16(0x6f12), 0x10b1 },
	{ CCI_REG16(0x6f12), 0x0228 },
	{ CCI_REG16(0x6f12), 0x04d1 },
	{ CCI_REG16(0x6f12), 0x01e0 },
	{ CCI_REG16(0x6f12), 0x2868 },
	{ CCI_REG16(0x6f12), 0x00e0 },
	{ CCI_REG16(0x6f12), 0x2869 },
	{ CCI_REG16(0x6f12), 0x8208 },
	{ CCI_REG16(0x6f12), 0xa948 },
	{ CCI_REG16(0x6f12), 0x4079 },
	{ CCI_REG16(0x6f12), 0x00b1 },
	{ CCI_REG16(0x6f12), 0x5200 },
	{ CCI_REG16(0x6f12), 0x90b2 },
	{ CCI_REG16(0x6f12), 0x3080 },
	{ CCI_REG16(0x6f12), 0xc862 },
	{ CCI_REG16(0x6f12), 0x45e5 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x98fb },
	{ CCI_REG16(0x6f12), 0x9e49 },
	{ CCI_REG16(0x6f12), 0x0528 },
	{ CCI_REG16(0x6f12), 0x0fd0 },
	{ CCI_REG16(0x6f12), 0x8c6d },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x200c },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0546 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x07fb },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x96fb },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xfeba },
	{ CCI_REG16(0x6f12), 0x984e },
	{ CCI_REG16(0x6f12), 0x0025 },
	{ CCI_REG16(0x6f12), 0xf078 },
	{ CCI_REG16(0x6f12), 0x90b1 },
	{ CCI_REG16(0x6f12), 0x0546 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0xf070 },
	{ CCI_REG16(0x6f12), 0x8c6d },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x200c },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0746 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xf0fa },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x7ffb },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xe9fa },
	{ CCI_REG16(0x6f12), 0xf570 },
	{ CCI_REG16(0x6f12), 0x17e5 },
	{ CCI_REG16(0x6f12), 0x0220 },
	{ CCI_REG16(0x6f12), 0xece7 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x8d4c },
	{ CCI_REG16(0x6f12), 0xc18e },
	{ CCI_REG16(0x6f12), 0x028e },
	{ CCI_REG16(0x6f12), 0x438e },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x8f4b },
	{ CCI_REG16(0x6f12), 0x808e },
	{ CCI_REG16(0x6f12), 0x022c },
	{ CCI_REG16(0x6f12), 0x09d1 },
	{ CCI_REG16(0x6f12), 0x402a },
	{ CCI_REG16(0x6f12), 0x00d8 },
	{ CCI_REG16(0x6f12), 0x4022 },
	{ CCI_REG16(0x6f12), 0x402b },
	{ CCI_REG16(0x6f12), 0x00d8 },
	{ CCI_REG16(0x6f12), 0x4023 },
	{ CCI_REG16(0x6f12), 0x4028 },
	{ CCI_REG16(0x6f12), 0x00d8 },
	{ CCI_REG16(0x6f12), 0x4020 },
	{ CCI_REG16(0x6f12), 0x4908 },
	{ CCI_REG16(0x6f12), 0x4a43 },
	{ CCI_REG16(0x6f12), 0x4b43 },
	{ CCI_REG16(0x6f12), 0x4843 },
	{ CCI_REG16(0x6f12), 0xc2f3 },
	{ CCI_REG16(0x6f12), 0x0f24 },
	{ CCI_REG16(0x6f12), 0xc3f3 },
	{ CCI_REG16(0x6f12), 0x0f25 },
	{ CCI_REG16(0x6f12), 0xc0f3 },
	{ CCI_REG16(0x6f12), 0x0f27 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x5bfb },
	{ CCI_REG16(0x6f12), 0x7f4e },
	{ CCI_REG16(0x6f12), 0x10b9 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x2afb },
	{ CCI_REG16(0x6f12), 0x10b1 },
	{ CCI_REG16(0x6f12), 0xa6f8 },
	{ CCI_REG16(0x6f12), 0x0642 },
	{ CCI_REG16(0x6f12), 0xede4 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x56fb },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0xfad0 },
	{ CCI_REG16(0x6f12), 0xa6f8 },
	{ CCI_REG16(0x6f12), 0x0652 },
	{ CCI_REG16(0x6f12), 0xa6f8 },
	{ CCI_REG16(0x6f12), 0x1072 },
	{ CCI_REG16(0x6f12), 0xa6f8 },
	{ CCI_REG16(0x6f12), 0x1242 },
	{ CCI_REG16(0x6f12), 0xe2e4 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0546 },
	{ CCI_REG16(0x6f12), 0x6d48 },
	{ CCI_REG16(0x6f12), 0x0e46 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x046c },
	{ CCI_REG16(0x6f12), 0x200c },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0746 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xa6fa },
	{ CCI_REG16(0x6f12), 0x3146 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x42fb },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x9dfa },
	{ CCI_REG16(0x6f12), 0x012d },
	{ CCI_REG16(0x6f12), 0x0ed1 },
	{ CCI_REG16(0x6f12), 0x6048 },
	{ CCI_REG16(0x6f12), 0xc07a },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x0ad0 },
	{ CCI_REG16(0x6f12), 0x0120 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x39fb },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xe902 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x48f2 },
	{ CCI_REG16(0x6f12), 0x2010 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x8cba },
	{ CCI_REG16(0x6f12), 0xbbe4 },
	{ CCI_REG16(0x6f12), 0x70b5 },
	{ CCI_REG16(0x6f12), 0x0646 },
	{ CCI_REG16(0x6f12), 0x5748 },
	{ CCI_REG16(0x6f12), 0xc07a },
	{ CCI_REG16(0x6f12), 0x28b1 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0xd102 },
	{ CCI_REG16(0x6f12), 0x48f2 },
	{ CCI_REG16(0x6f12), 0x2010 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x80fa },
	{ CCI_REG16(0x6f12), 0x5548 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x446c },
	{ CCI_REG16(0x6f12), 0x200c },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0546 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x78fa },
	{ CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x1ffb },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0x7040 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x6eba },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf047 },
	{ CCI_REG16(0x6f12), 0x534d },
	{ CCI_REG16(0x6f12), 0x8246 },
	{ CCI_REG16(0x6f12), 0x4ff0 },
	{ CCI_REG16(0x6f12), 0x0008 },
	{ CCI_REG16(0x6f12), 0x95f8 },
	{ CCI_REG16(0x6f12), 0x5b0e },
	{ CCI_REG16(0x6f12), 0x4646 },
	{ CCI_REG16(0x6f12), 0x4446 },
	{ CCI_REG16(0x6f12), 0x80b3 },
	{ CCI_REG16(0x6f12), 0x444f },
	{ CCI_REG16(0x6f12), 0xbaf1 },
	{ CCI_REG16(0x6f12), 0x000f },
	{ CCI_REG16(0x6f12), 0x09d1 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x0cfb },
	{ CCI_REG16(0x6f12), 0x401c },
	{ CCI_REG16(0x6f12), 0x02d1 },
	{ CCI_REG16(0x6f12), 0x0120 },
	{ CCI_REG16(0x6f12), 0x87f8 },
	{ CCI_REG16(0x6f12), 0xe500 },
	{ CCI_REG16(0x6f12), 0x95f8 },
	{ CCI_REG16(0x6f12), 0x5b0e },
	{ CCI_REG16(0x6f12), 0x10b3 },
	{ CCI_REG16(0x6f12), 0xbaf1 },
	{ CCI_REG16(0x6f12), 0x010f },
	{ CCI_REG16(0x6f12), 0x2dd1 },
	{ CCI_REG16(0x6f12), 0x97f8 },
	{ CCI_REG16(0x6f12), 0xe500 },
	{ CCI_REG16(0x6f12), 0x4ff0 },
	{ CCI_REG16(0x6f12), 0x0108 },
	{ CCI_REG16(0x6f12), 0x4cf2 },
	{ CCI_REG16(0x6f12), 0x5824 },
	{ CCI_REG16(0x6f12), 0x4ff0 },
	{ CCI_REG16(0x6f12), 0x0009 },
	{ CCI_REG16(0x6f12), 0xb8b1 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x83fa },
	{ CCI_REG16(0x6f12), 0x08b1 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x85fa },
	{ CCI_REG16(0x6f12), 0x0646 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x78fa },
	{ CCI_REG16(0x6f12), 0xd5f8 },
	{ CCI_REG16(0x6f12), 0x281e },
	{ CCI_REG16(0x6f12), 0x361d },
	{ CCI_REG16(0x6f12), 0x0e44 },
	{ CCI_REG16(0x6f12), 0x8640 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xedfa },
	{ CCI_REG16(0x6f12), 0x0446 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x6dfa },
	{ CCI_REG16(0x6f12), 0x8440 },
	{ CCI_REG16(0x6f12), 0xa41b },
	{ CCI_REG16(0x6f12), 0x2646 },
	{ CCI_REG16(0x6f12), 0x0be0 },
	{ CCI_REG16(0x6f12), 0x0ce0 },
	{ CCI_REG16(0x6f12), 0x2046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xe2fa },
	{ CCI_REG16(0x6f12), 0x0446 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x62fa },
	{ CCI_REG16(0x6f12), 0x8440 },
	{ CCI_REG16(0x6f12), 0x3348 },
	{ CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0xf000 },
	{ CCI_REG16(0x6f12), 0x261a },
	{ CCI_REG16(0x6f12), 0x87f8 },
	{ CCI_REG16(0x6f12), 0xe590 },
	{ CCI_REG16(0x6f12), 0x2748 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xc76c },
	{ CCI_REG16(0x6f12), 0x380c },
	{ CCI_REG16(0x6f12), 0xb9b2 },
	{ CCI_REG16(0x6f12), 0x8146 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x1cfa },
	{ CCI_REG16(0x6f12), 0x5046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xd2fa },
	{ CCI_REG16(0x6f12), 0xb9b2 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x4846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x14fa },
	{ CCI_REG16(0x6f12), 0xb8f1 },
	{ CCI_REG16(0x6f12), 0x000f },
	{ CCI_REG16(0x6f12), 0x08d0 },
	{ CCI_REG16(0x6f12), 0x2148 },
	{ CCI_REG16(0x6f12), 0xc5f8 },
	{ CCI_REG16(0x6f12), 0x544e },
	{ CCI_REG16(0x6f12), 0xc0f8 },
	{ CCI_REG16(0x6f12), 0x7442 },
	{ CCI_REG16(0x6f12), 0xc5f8 },
	{ CCI_REG16(0x6f12), 0x506e },
	{ CCI_REG16(0x6f12), 0xc0f8 },
	{ CCI_REG16(0x6f12), 0x7062 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf087 },
	{ CCI_REG16(0x6f12), 0x70b5 },
	{ CCI_REG16(0x6f12), 0x1848 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x046d },
	{ CCI_REG16(0x6f12), 0x200c },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0546 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xfdf9 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xb9fa },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xf6f9 },
	{ CCI_REG16(0x6f12), 0x1a48 },
	{ CCI_REG16(0x6f12), 0x1b49 },
	{ CCI_REG16(0x6f12), 0x2c22 },
	{ CCI_REG16(0x6f12), 0xd0f8 },
	{ CCI_REG16(0x6f12), 0xa000 },
	{ CCI_REG16(0x6f12), 0xc98f },
	{ CCI_REG16(0x6f12), 0x0024 },
	{ CCI_REG16(0x6f12), 0xa0fb },
	{ CCI_REG16(0x6f12), 0x0103 },
	{ CCI_REG16(0x6f12), 0xa0fb },
	{ CCI_REG16(0x6f12), 0x0215 },
	{ CCI_REG16(0x6f12), 0x03fb },
	{ CCI_REG16(0x6f12), 0x0252 },
	{ CCI_REG16(0x6f12), 0x00fb },
	{ CCI_REG16(0x6f12), 0x0420 },
	{ CCI_REG16(0x6f12), 0x2246 },
	{ CCI_REG16(0x6f12), 0x4ff4 },
	{ CCI_REG16(0x6f12), 0x9663 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xa5fa },
	{ CCI_REG16(0x6f12), 0x8204 },
	{ CCI_REG16(0x6f12), 0x42ea },
	{ CCI_REG16(0x6f12), 0x9130 },
	{ CCI_REG16(0x6f12), 0x0849 },
	{ CCI_REG16(0x6f12), 0xa1f8 },
	{ CCI_REG16(0x6f12), 0xcc04 },
	{ CCI_REG16(0x6f12), 0x70bd },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x2002 },
	{ CCI_REG16(0x6f12), 0x8120 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0xea10 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x2010 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x5540 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x2500 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x07c0 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x3080 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x2ff0 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0xa1f0 },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0xc000 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x6700 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x5700 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x5090 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0xfb90 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xfc5f },
	{ CCI_REG16(0x6f12), 0x8346 },
	{ CCI_REG16(0x6f12), 0xcb48 },
	{ CCI_REG16(0x6f12), 0xdde9 },
	{ CCI_REG16(0x6f12), 0x0c68 },
	{ CCI_REG16(0x6f12), 0xc56d },
	{ CCI_REG16(0x6f12), 0x1446 },
	{ CCI_REG16(0x6f12), 0x8a46 },
	{ CCI_REG16(0x6f12), 0x280c },
	{ CCI_REG16(0x6f12), 0x9946 },
	{ CCI_REG16(0x6f12), 0xa9b2 },
	{ CCI_REG16(0x6f12), 0x0746 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xacf9 },
	{ CCI_REG16(0x6f12), 0xcde9 },
	{ CCI_REG16(0x6f12), 0x0068 },
	{ CCI_REG16(0x6f12), 0x4b46 },
	{ CCI_REG16(0x6f12), 0x2246 },
	{ CCI_REG16(0x6f12), 0x5146 },
	{ CCI_REG16(0x6f12), 0x5846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x6cfa },
	{ CCI_REG16(0x6f12), 0xa9b2 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x9ff9 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x6afa },
	{ CCI_REG16(0x6f12), 0x28b9 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x6cfa },
	{ CCI_REG16(0x6f12), 0x10b9 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xbff9 },
	{ CCI_REG16(0x6f12), 0xc8b1 },
	{ CCI_REG16(0x6f12), 0xba4e },
	{ CCI_REG16(0x6f12), 0xbb4d },
	{ CCI_REG16(0x6f12), 0x96f8 },
	{ CCI_REG16(0x6f12), 0x7f01 },
	{ CCI_REG16(0x6f12), 0x60b1 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xb7f9 },
	{ CCI_REG16(0x6f12), 0x618a },
	{ CCI_REG16(0x6f12), 0x96f8 },
	{ CCI_REG16(0x6f12), 0x2124 },
	{ CCI_REG16(0x6f12), 0x1144 },
	{ CCI_REG16(0x6f12), 0x0844 },
	{ CCI_REG16(0x6f12), 0x0021 },
	{ CCI_REG16(0x6f12), 0x25f8 },
	{ CCI_REG16(0x6f12), 0xf01f },
	{ CCI_REG16(0x6f12), 0x218a },
	{ CCI_REG16(0x6f12), 0x0844 },
	{ CCI_REG16(0x6f12), 0x06e0 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xaaf9 },
	{ CCI_REG16(0x6f12), 0x618a },
	{ CCI_REG16(0x6f12), 0x0844 },
	{ CCI_REG16(0x6f12), 0x25f8 },
	{ CCI_REG16(0x6f12), 0xf00f },
	{ CCI_REG16(0x6f12), 0x208a },
	{ CCI_REG16(0x6f12), 0x6880 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xa2f9 },
	{ CCI_REG16(0x6f12), 0x28b1 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x9ff9 },
	{ CCI_REG16(0x6f12), 0xad49 },
	{ CCI_REG16(0x6f12), 0x4a89 },
	{ CCI_REG16(0x6f12), 0x1044 },
	{ CCI_REG16(0x6f12), 0x4881 },
	{ CCI_REG16(0x6f12), 0xac4e },
	{ CCI_REG16(0x6f12), 0x3078 },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x19d0 },
	{ CCI_REG16(0x6f12), 0xab4d },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0x02eb },
	{ CCI_REG16(0x6f12), 0x8203 },
	{ CCI_REG16(0x6f12), 0x0146 },
	{ CCI_REG16(0x6f12), 0x06eb },
	{ CCI_REG16(0x6f12), 0x4304 },
	{ CCI_REG16(0x6f12), 0x04eb },
	{ CCI_REG16(0x6f12), 0x4007 },
	{ CCI_REG16(0x6f12), 0x01eb },
	{ CCI_REG16(0x6f12), 0x430c },
	{ CCI_REG16(0x6f12), 0xac44 },
	{ CCI_REG16(0x6f12), 0xbf8e },
	{ CCI_REG16(0x6f12), 0xacf8 },
	{ CCI_REG16(0x6f12), 0x7a77 },
	{ CCI_REG16(0x6f12), 0x401c },
	{ CCI_REG16(0x6f12), 0x891c },
	{ CCI_REG16(0x6f12), 0x80b2 },
	{ CCI_REG16(0x6f12), 0x89b2 },
	{ CCI_REG16(0x6f12), 0x0528 },
	{ CCI_REG16(0x6f12), 0xf1d3 },
	{ CCI_REG16(0x6f12), 0x521c },
	{ CCI_REG16(0x6f12), 0x92b2 },
	{ CCI_REG16(0x6f12), 0x042a },
	{ CCI_REG16(0x6f12), 0xe7d3 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xfc9f },
	{ CCI_REG16(0x6f12), 0x9e48 },
	{ CCI_REG16(0x6f12), 0x0068 },
	{ CCI_REG16(0x6f12), 0x0088 },
	{ CCI_REG16(0x6f12), 0x7047 },
	{ CCI_REG16(0x6f12), 0x70b5 },
	{ CCI_REG16(0x6f12), 0x9c4c },
	{ CCI_REG16(0x6f12), 0x0220 },
	{ CCI_REG16(0x6f12), 0x4ff4 },
	{ CCI_REG16(0x6f12), 0x0c45 },
	{ CCI_REG16(0x6f12), 0x04f8 },
	{ CCI_REG16(0x6f12), 0x580f },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x7df9 },
	{ CCI_REG16(0x6f12), 0x0146 },
	{ CCI_REG16(0x6f12), 0xe06a },
	{ CCI_REG16(0x6f12), 0xc840 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x18fa },
	{ CCI_REG16(0x6f12), 0x2846 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0x7040 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xe6b9 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x4ff4 },
	{ CCI_REG16(0x6f12), 0x0c46 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x12fa },
	{ CCI_REG16(0x6f12), 0x8046 },
	{ CCI_REG16(0x6f12), 0x4ff0 },
	{ CCI_REG16(0x6f12), 0xff30 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x08fa },
	{ CCI_REG16(0x6f12), 0x8e4c },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x5810 },
	{ CCI_REG16(0x6f12), 0x0025 },
	{ CCI_REG16(0x6f12), 0x0129 },
	{ CCI_REG16(0x6f12), 0x02d0 },
	{ CCI_REG16(0x6f12), 0x0229 },
	{ CCI_REG16(0x6f12), 0x2ed1 },
	{ CCI_REG16(0x6f12), 0x06e0 },
	{ CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xcff9 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x04fa },
	{ CCI_REG16(0x6f12), 0xc4f8 },
	{ CCI_REG16(0x6f12), 0x8000 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x00fa },
	{ CCI_REG16(0x6f12), 0xd4f8 },
	{ CCI_REG16(0x6f12), 0x8010 },
	{ CCI_REG16(0x6f12), 0x4ff4 },
	{ CCI_REG16(0x6f12), 0x7a72 },
	{ CCI_REG16(0x6f12), 0x401a },
	{ CCI_REG16(0x6f12), 0x7c49 },
	{ CCI_REG16(0x6f12), 0x0027 },
	{ CCI_REG16(0x6f12), 0x4b6f },
	{ CCI_REG16(0x6f12), 0xb1f8 },
	{ CCI_REG16(0x6f12), 0xaa14 },
	{ CCI_REG16(0x6f12), 0xa0fb },
	{ CCI_REG16(0x6f12), 0x0106 },
	{ CCI_REG16(0x6f12), 0xa0fb },
	{ CCI_REG16(0x6f12), 0x021c },
	{ CCI_REG16(0x6f12), 0x06fb },
	{ CCI_REG16(0x6f12), 0x02c2 },
	{ CCI_REG16(0x6f12), 0x00fb },
	{ CCI_REG16(0x6f12), 0x0720 },
	{ CCI_REG16(0x6f12), 0x3a46 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xf0f9 },
	{ CCI_REG16(0x6f12), 0x7b48 },
	{ CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0xbe00 },
	{ CCI_REG16(0x6f12), 0x8842 },
	{ CCI_REG16(0x6f12), 0x02d9 },
	{ CCI_REG16(0x6f12), 0x401a },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xa7f9 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xebf9 },
	{ CCI_REG16(0x6f12), 0x4046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xedf9 },
	{ CCI_REG16(0x6f12), 0x8008 },
	{ CCI_REG16(0x6f12), 0xc4f8 },
	{ CCI_REG16(0x6f12), 0x8c00 },
	{ CCI_REG16(0x6f12), 0x84f8 },
	{ CCI_REG16(0x6f12), 0x5850 },
	{ CCI_REG16(0x6f12), 0xc2e4 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0646 },
	{ CCI_REG16(0x6f12), 0x6848 },
	{ CCI_REG16(0x6f12), 0x0d46 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xc46e },
	{ CCI_REG16(0x6f12), 0x200c },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0746 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xebf8 },
	{ CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xdcf9 },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xe2f8 },
	{ CCI_REG16(0x6f12), 0x684a },
	{ CCI_REG16(0x6f12), 0x6948 },
	{ CCI_REG16(0x6f12), 0x4ff6 },
	{ CCI_REG16(0x6f12), 0xff73 },
	{ CCI_REG16(0x6f12), 0xb2f8 },
	{ CCI_REG16(0x6f12), 0xd816 },
	{ CCI_REG16(0x6f12), 0x21b1 },
	{ CCI_REG16(0x6f12), 0x8182 },
	{ CCI_REG16(0x6f12), 0x8183 },
	{ CCI_REG16(0x6f12), 0x03ea },
	{ CCI_REG16(0x6f12), 0x4101 },
	{ CCI_REG16(0x6f12), 0x8184 },
	{ CCI_REG16(0x6f12), 0xb2f8 },
	{ CCI_REG16(0x6f12), 0xda16 },
	{ CCI_REG16(0x6f12), 0x11b1 },
	{ CCI_REG16(0x6f12), 0xc182 },
	{ CCI_REG16(0x6f12), 0xc183 },
	{ CCI_REG16(0x6f12), 0xc184 },
	{ CCI_REG16(0x6f12), 0xb2f8 },
	{ CCI_REG16(0x6f12), 0xdc16 },
	{ CCI_REG16(0x6f12), 0x21b1 },
	{ CCI_REG16(0x6f12), 0x0183 },
	{ CCI_REG16(0x6f12), 0x0184 },
	{ CCI_REG16(0x6f12), 0x03ea },
	{ CCI_REG16(0x6f12), 0x4101 },
	{ CCI_REG16(0x6f12), 0x0185 },
	{ CCI_REG16(0x6f12), 0xb2f8 },
	{ CCI_REG16(0x6f12), 0xde16 },
	{ CCI_REG16(0x6f12), 0x11b1 },
	{ CCI_REG16(0x6f12), 0x4183 },
	{ CCI_REG16(0x6f12), 0x4184 },
	{ CCI_REG16(0x6f12), 0x4185 },
	{ CCI_REG16(0x6f12), 0x5a49 },
	{ CCI_REG16(0x6f12), 0x828c },
	{ CCI_REG16(0x6f12), 0x8b89 },
	{ CCI_REG16(0x6f12), 0x1a44 },
	{ CCI_REG16(0x6f12), 0x8284 },
	{ CCI_REG16(0x6f12), 0xc28c },
	{ CCI_REG16(0x6f12), 0xcb89 },
	{ CCI_REG16(0x6f12), 0x1a44 },
	{ CCI_REG16(0x6f12), 0xc284 },
	{ CCI_REG16(0x6f12), 0x028d },
	{ CCI_REG16(0x6f12), 0x0b8a },
	{ CCI_REG16(0x6f12), 0x1a44 },
	{ CCI_REG16(0x6f12), 0x0285 },
	{ CCI_REG16(0x6f12), 0x428d },
	{ CCI_REG16(0x6f12), 0x498a },
	{ CCI_REG16(0x6f12), 0x1144 },
	{ CCI_REG16(0x6f12), 0x4185 },
	{ CCI_REG16(0x6f12), 0x7be4 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0646 },
	{ CCI_REG16(0x6f12), 0x4548 },
	{ CCI_REG16(0x6f12), 0x0d46 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x046f },
	{ CCI_REG16(0x6f12), 0x200c },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0746 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xa4f8 },
	{ CCI_REG16(0x6f12), 0x2946 },
	{ CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x9af9 },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x9bf8 },
	{ CCI_REG16(0x6f12), 0x474a },
	{ CCI_REG16(0x6f12), 0x4749 },
	{ CCI_REG16(0x6f12), 0x108a },
	{ CCI_REG16(0x6f12), 0x6881 },
	{ CCI_REG16(0x6f12), 0x508a },
	{ CCI_REG16(0x6f12), 0xa881 },
	{ CCI_REG16(0x6f12), 0xb1f8 },
	{ CCI_REG16(0x6f12), 0x7601 },
	{ CCI_REG16(0x6f12), 0x9389 },
	{ CCI_REG16(0x6f12), 0x80b2 },
	{ CCI_REG16(0x6f12), 0x00f1 },
	{ CCI_REG16(0x6f12), 0x8040 },
	{ CCI_REG16(0x6f12), 0x4381 },
	{ CCI_REG16(0x6f12), 0xd289 },
	{ CCI_REG16(0x6f12), 0x8281 },
	{ CCI_REG16(0x6f12), 0xb1f8 },
	{ CCI_REG16(0x6f12), 0x5e01 },
	{ CCI_REG16(0x6f12), 0x84b2 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x86f9 },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x08d1 },
	{ CCI_REG16(0x6f12), 0x04f1 },
	{ CCI_REG16(0x6f12), 0x8044 },
	{ CCI_REG16(0x6f12), 0x4434 },
	{ CCI_REG16(0x6f12), 0x2080 },
	{ CCI_REG16(0x6f12), 0x6080 },
	{ CCI_REG16(0x6f12), 0xa080 },
	{ CCI_REG16(0x6f12), 0xe080 },
	{ CCI_REG16(0x6f12), 0x6081 },
	{ CCI_REG16(0x6f12), 0xa081 },
	{ CCI_REG16(0x6f12), 0x46e4 },
	{ CCI_REG16(0x6f12), 0x7047 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x354d },
	{ CCI_REG16(0x6f12), 0x0646 },
	{ CCI_REG16(0x6f12), 0xb5f8 },
	{ CCI_REG16(0x6f12), 0x6600 },
	{ CCI_REG16(0x6f12), 0x40b9 },
	{ CCI_REG16(0x6f12), 0xb5f8 },
	{ CCI_REG16(0x6f12), 0x6800 },
	{ CCI_REG16(0x6f12), 0x28b9 },
	{ CCI_REG16(0x6f12), 0xb5f8 },
	{ CCI_REG16(0x6f12), 0x6200 },
	{ CCI_REG16(0x6f12), 0x10b9 },
	{ CCI_REG16(0x6f12), 0xb5f8 },
	{ CCI_REG16(0x6f12), 0x6400 },
	{ CCI_REG16(0x6f12), 0x90b1 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xd1f8 },
	{ CCI_REG16(0x6f12), 0x2f49 },
	{ CCI_REG16(0x6f12), 0x30b1 },
	{ CCI_REG16(0x6f12), 0xb5f8 },
	{ CCI_REG16(0x6f12), 0x6600 },
	{ CCI_REG16(0x6f12), 0xa1f8 },
	{ CCI_REG16(0x6f12), 0xfc0b },
	{ CCI_REG16(0x6f12), 0xb5f8 },
	{ CCI_REG16(0x6f12), 0x6800 },
	{ CCI_REG16(0x6f12), 0x05e0 },
	{ CCI_REG16(0x6f12), 0xb5f8 },
	{ CCI_REG16(0x6f12), 0x6200 },
	{ CCI_REG16(0x6f12), 0xa1f8 },
	{ CCI_REG16(0x6f12), 0xfc0b },
	{ CCI_REG16(0x6f12), 0xb5f8 },
	{ CCI_REG16(0x6f12), 0x6400 },
	{ CCI_REG16(0x6f12), 0xa1f8 },
	{ CCI_REG16(0x6f12), 0xfe0b },
	{ CCI_REG16(0x6f12), 0x1a48 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0x846f },
	{ CCI_REG16(0x6f12), 0x200c },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0746 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x4ff8 },
	{ CCI_REG16(0x6f12), 0x3046 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x50f9 },
	{ CCI_REG16(0x6f12), 0xa1b2 },
	{ CCI_REG16(0x6f12), 0x0122 },
	{ CCI_REG16(0x6f12), 0x3846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x47f8 },
	{ CCI_REG16(0x6f12), 0x2048 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0xf214 },
	{ CCI_REG16(0x6f12), 0x21b1 },
	{ CCI_REG16(0x6f12), 0x1f49 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0xf304 },
	{ CCI_REG16(0x6f12), 0x81f8 },
	{ CCI_REG16(0x6f12), 0xc400 },
	{ CCI_REG16(0x6f12), 0x002e },
	{ CCI_REG16(0x6f12), 0x11d0 },
	{ CCI_REG16(0x6f12), 0x95f8 },
	{ CCI_REG16(0x6f12), 0xc600 },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x0dd0 },
	{ CCI_REG16(0x6f12), 0x1048 },
	{ CCI_REG16(0x6f12), 0x0068 },
	{ CCI_REG16(0x6f12), 0x8078 },
	{ CCI_REG16(0x6f12), 0xa028 },
	{ CCI_REG16(0x6f12), 0x03d1 },
	{ CCI_REG16(0x6f12), 0x1849 },
	{ CCI_REG16(0x6f12), 0x0320 },
	{ CCI_REG16(0x6f12), 0x81f8 },
	{ CCI_REG16(0x6f12), 0x9700 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0120 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x33b9 },
	{ CCI_REG16(0x6f12), 0xe2e4 },
	{ CCI_REG16(0x6f12), 0x0e48 },
	{ CCI_REG16(0x6f12), 0x0021 },
	{ CCI_REG16(0x6f12), 0x00f8 },
	{ CCI_REG16(0x6f12), 0xe21f },
	{ CCI_REG16(0x6f12), 0xc170 },
	{ CCI_REG16(0x6f12), 0x7047 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x5540 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x3a50 },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0x8c00 },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0x8800 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x23a0 },
	{ CCI_REG16(0x6f12), 0x4001 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x0d90 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x4d80 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x30e0 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x75d0 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x3080 },
	{ CCI_REG16(0x6f12), 0x2002 },
	{ CCI_REG16(0x6f12), 0x8120 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x2010 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0xa1f0 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0xb1f0 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x5700 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x0e00 },
	{ CCI_REG16(0x6f12), 0x4bf2 },
	{ CCI_REG16(0x6f12), 0x5d1c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x41f2 },
	{ CCI_REG16(0x6f12), 0x8d4c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x43f2 },
	{ CCI_REG16(0x6f12), 0x450c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4bf2 },
	{ CCI_REG16(0x6f12), 0x374c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x44f2 },
	{ CCI_REG16(0x6f12), 0xdf1c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x44f2 },
	{ CCI_REG16(0x6f12), 0x713c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4cf6 },
	{ CCI_REG16(0x6f12), 0xe56c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x43f2 },
	{ CCI_REG16(0x6f12), 0x0f4c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f6 },
	{ CCI_REG16(0x6f12), 0xc55c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4df2 },
	{ CCI_REG16(0x6f12), 0x873c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x46f6 },
	{ CCI_REG16(0x6f12), 0x230c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4bf2 },
	{ CCI_REG16(0x6f12), 0x034c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4cf6 },
	{ CCI_REG16(0x6f12), 0x994c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4cf6 },
	{ CCI_REG16(0x6f12), 0x914c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x48f2 },
	{ CCI_REG16(0x6f12), 0x314c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4af6 },
	{ CCI_REG16(0x6f12), 0x277c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x48f2 },
	{ CCI_REG16(0x6f12), 0xcd3c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x45f6 },
	{ CCI_REG16(0x6f12), 0x355c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x040c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f6 },
	{ CCI_REG16(0x6f12), 0xd92c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f6 },
	{ CCI_REG16(0x6f12), 0xe12c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f6 },
	{ CCI_REG16(0x6f12), 0xb97c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f6 },
	{ CCI_REG16(0x6f12), 0x4b3c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x48f2 },
	{ CCI_REG16(0x6f12), 0xd72c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4bf6 },
	{ CCI_REG16(0x6f12), 0x095c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f2 },
	{ CCI_REG16(0x6f12), 0xd90c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f2 },
	{ CCI_REG16(0x6f12), 0xd30c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4bf2 },
	{ CCI_REG16(0x6f12), 0xfd2c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f6 },
	{ CCI_REG16(0x6f12), 0xf92c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x40f2 },
	{ CCI_REG16(0x6f12), 0x2b6c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x40f2 },
	{ CCI_REG16(0x6f12), 0x736c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f6 },
	{ CCI_REG16(0x6f12), 0x013c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f6 },
	{ CCI_REG16(0x6f12), 0x113c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x49f2 },
	{ CCI_REG16(0x6f12), 0x436c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4af6 },
	{ CCI_REG16(0x6f12), 0xcb5c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x49f2 },
	{ CCI_REG16(0x6f12), 0x8f6c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f6 },
	{ CCI_REG16(0x6f12), 0x396c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4bf2 },
	{ CCI_REG16(0x6f12), 0x911c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4cf2 },
	{ CCI_REG16(0x6f12), 0xa33c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x43f6 },
	{ CCI_REG16(0x6f12), 0x815c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x45f6 },
	{ CCI_REG16(0x6f12), 0x0f4c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x040c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x48f6 },
	{ CCI_REG16(0x6f12), 0x315c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f6 },
	{ CCI_REG16(0x6f12), 0xbd5c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f6 },
	{ CCI_REG16(0x6f12), 0xa55c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x48f2 },
	{ CCI_REG16(0x6f12), 0xf37c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4af6 },
	{ CCI_REG16(0x6f12), 0x6f5c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x48f2 },
	{ CCI_REG16(0x6f12), 0xfd7c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x45f6 },
	{ CCI_REG16(0x6f12), 0xd52c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x040c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x49f6 },
	{ CCI_REG16(0x6f12), 0x130c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x4af6 },
	{ CCI_REG16(0x6f12), 0x9f5c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x40f6 },
	{ CCI_REG16(0x6f12), 0x5d6c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x41f6 },
	{ CCI_REG16(0x6f12), 0x095c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f6 },
	{ CCI_REG16(0x6f12), 0x237c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x49f2 },
	{ CCI_REG16(0x6f12), 0xd77c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x42f6 },
	{ CCI_REG16(0x6f12), 0x931c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x0948 },
	{ CCI_REG16(0x6f12), 0x10b5 },
	{ CCI_REG16(0x6f12), 0x0749 },
	{ CCI_REG16(0x6f12), 0x094a },
	{ CCI_REG16(0x6f12), 0xc0f8 },
	{ CCI_REG16(0x6f12), 0x701b },
	{ CCI_REG16(0x6f12), 0x511a },
	{ CCI_REG16(0x6f12), 0xc0f8 },
	{ CCI_REG16(0x6f12), 0x741b },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x0ef8 },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x03d0 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0x1040 },
	{ CCI_REG16(0x6f12), 0xfff7 },
	{ CCI_REG16(0x6f12), 0xb8be },
	{ CCI_REG16(0x6f12), 0x10bd },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xd890 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0x3a50 },
	{ CCI_REG16(0x6f12), 0x2002 },
	{ CCI_REG16(0x6f12), 0x8120 },
	{ CCI_REG16(0x6f12), 0x7047 },
	{ CCI_REG16(0x6f12), 0x45f6 },
	{ CCI_REG16(0x6f12), 0xf14c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x020c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x08e3 },
	{ CCI_REG16(0x6f12), 0x054d },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x08f7 },
	{ CCI_REG16(0x6f12), 0xfbff },
	{ CCI_REG16(0x6028), 0x2002 },
	{ CCI_REG16(0x602a), 0x81e6 },
	{ CCI_REG16(0x6f12), 0x01f1 },
	{ CCI_REG16(0x602a), 0x8120 },
	{ CCI_REG16(0x6f12), 0x008e },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0bdc },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x8182 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6028), 0x2001 },
	{ CCI_REG16(0x602a), 0x1174 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x148d },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xca41 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x3045 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xca8b },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x41df },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xcb4d },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x4371 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xcb7b },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0xcee5 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xcba5 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x340f },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xcc01 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0xd387 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xcc33 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x6823 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xcce3 },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x6f12), 0x8d15 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xcd47 },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x6f12), 0x8b59 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xcd2b },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x6f12), 0x83cd },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xcdbf },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x99f1 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xce21 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x831d },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xce91 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x82d7 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xce99 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0xbd09 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xcf03 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x9643 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xd0c1 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x968f },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xd10f },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x6f12), 0xa215 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xd05b },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x6f12), 0xc3a3 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xd149 },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x6f12), 0x3d81 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xd219 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x062b },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xcf9f },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x0673 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xcffb },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x8d31 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xd2ad },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x2fb9 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xd37f },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x97d5 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xd387 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x99e5 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xd3ad },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x0e5d },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xd437 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x6f12), 0x1d09 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xd4c5 },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x6f12), 0xbf4b },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xd52f },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x6f12), 0x97d7 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xd531 },
	{ CCI_REG16(0x6000), 0x0085 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x0e1a), 0x2e00 },
	{ CCI_REG16(0x0e1c), 0x2e00 },
	{ CCI_REG16(0x0e3c), 0x7f06 },
	{ CCI_REG16(0x0e82), 0x0000 },
	{ CCI_REG16(0x0e9e), 0x4fc0 },
	{ CCI_REG16(0x0f02), 0x0200 },
	{ CCI_REG16(0x252a), 0x00ff },
	{ CCI_REG16(0x252c), 0x00ff },
	{ CCI_REG16(0x252e), 0x003f },
	{ CCI_REG16(0x253c), 0x0100 },
	{ CCI_REG16(0x253e), 0x0100 },
	{ CCI_REG16(0x2540), 0x0040 },
	{ CCI_REG16(0x2554), 0x4000 },
	{ CCI_REG16(0x2556), 0xee0c },
	{ CCI_REG16(0x25f4), 0x4000 },
	{ CCI_REG16(0x25f6), 0xfda0 },
	{ CCI_REG16(0x25fc), 0x4000 },
	{ CCI_REG16(0x25fe), 0xfda2 },
	{ CCI_REG16(0x2690), 0x0740 },
	{ CCI_REG16(0x2692), 0x049e },
	{ CCI_REG16(0x2694), 0x4000 },
	{ CCI_REG16(0x2696), 0xc40a },
	{ CCI_REG16(0x2698), 0x0740 },
	{ CCI_REG16(0x269a), 0x049e },
	{ CCI_REG16(0x269c), 0x4000 },
	{ CCI_REG16(0x269e), 0xc50a },
	{ CCI_REG16(0x26a4), 0x4000 },
	{ CCI_REG16(0x2af2), 0x0100 },
	{ CCI_REG16(0x2afa), 0x007f },
	{ CCI_REG16(0x2afc), 0x002f },
	{ CCI_REG16(0x2afe), 0x002f },
	{ CCI_REG16(0x2b0c), 0x0080 },
	{ CCI_REG16(0x2b0e), 0x0030 },
	{ CCI_REG16(0x2b10), 0x0030 },
	{ CCI_REG16(0x2b24), 0x4000 },
	{ CCI_REG16(0x2b26), 0xfdb6 },
	{ CCI_REG16(0x2b2c), 0x4000 },
	{ CCI_REG16(0x2b2e), 0xfdba },
	{ CCI_REG16(0x2b34), 0x4001 },
	{ CCI_REG16(0x2b36), 0x2c04 },
	{ CCI_REG16(0x2b30), 0x0000 },
	{ CCI_REG16(0x2b32), 0x0000 },
	{ CCI_REG16(0x2bc4), 0x4000 },
	{ CCI_REG16(0x2bc6), 0xde10 },
	{ CCI_REG16(0x2bcc), 0x4000 },
	{ CCI_REG16(0x2bce), 0xdf10 },
	{ CCI_REG16(0x2c60), 0x00b1 },
	{ CCI_REG16(0x2c62), 0x00b1 },
	{ CCI_REG16(0x2c64), 0x4000 },
	{ CCI_REG16(0x2c66), 0xfe4a },
	{ CCI_REG16(0x2c68), 0x3f3f },
	{ CCI_REG16(0x2c6a), 0x3f3f },
	{ CCI_REG16(0x2c6c), 0x4000 },
	{ CCI_REG16(0x2c6e), 0xfd9e },
	{ CCI_REG16(0x2c74), 0x4000 },
	{ CCI_REG16(0x2c76), 0xfd5a },
	{ CCI_REG16(0x2c7c), 0x4000 },
	{ CCI_REG16(0x2c7e), 0xfd5c },
	{ CCI_REG16(0x2c80), 0x0007 },
	{ CCI_REG16(0x2c82), 0x0007 },
	{ CCI_REG16(0x2c84), 0x4000 },
	{ CCI_REG16(0x2c86), 0xfd72 },
	{ CCI_REG16(0x2c88), 0x0007 },
	{ CCI_REG16(0x2c8a), 0x0007 },
	{ CCI_REG16(0x2c8c), 0x4000 },
	{ CCI_REG16(0x2c8e), 0xfd74 },
	{ CCI_REG16(0x2c94), 0x4000 },
	{ CCI_REG16(0x2c96), 0xfdd2 },
	{ CCI_REG16(0x2c9c), 0x4000 },
	{ CCI_REG16(0x2c9e), 0xee26 },
	{ CCI_REG16(0x2ca0), 0x0240 },
	{ CCI_REG16(0x2ca2), 0x0240 },
	{ CCI_REG16(0x2ca4), 0x4000 },
	{ CCI_REG16(0x2ca6), 0xfdae },
	{ CCI_REG16(0x2ca8), 0x0240 },
	{ CCI_REG16(0x2caa), 0x0240 },
	{ CCI_REG16(0x2cac), 0x4000 },
	{ CCI_REG16(0x2cae), 0xfdac },
	{ CCI_REG16(0x311a), 0x0001 },
	{ CCI_REG16(0x311c), 0x0005 },
	{ CCI_REG16(0x319c), 0x0100 },
	{ CCI_REG16(0x319e), 0x05dc },
	{ CCI_REG16(0x31a6), 0x0100 },
	{ CCI_REG16(0x31a8), 0x0101 },
	{ CCI_REG16(0x31f2), 0x10d0 },
	{ CCI_REG16(0x31f4), 0x0cb0 },
	{ CCI_REG16(0x31f6), 0x2000 },
	{ CCI_REG16(0x31f8), 0x18c0 },
	{ CCI_REG16(0x3214), 0x0004 },
	{ CCI_REG16(0x3222), 0x0004 },
	{ CCI_REG16(0x3242), 0x0000 },
	{ CCI_REG16(0x3256), 0x0000 },
	{ CCI_REG16(0x325c), 0x1930 },
	{ CCI_REG16(0x325e), 0x0010 },
	{ CCI_REG16(0x3266), 0x0804 },
	{ CCI_REG16(0x326e), 0x0800 },
	{ CCI_REG16(0x3296), 0x0001 },
	{ CCI_REG16(0x3298), 0x0001 },
	{ CCI_REG16(0x335e), 0x000c },
	{ CCI_REG16(0x3360), 0x000c },
	{ CCI_REG16(0x339a), 0x0048 },
	{ CCI_REG16(0x339c), 0x0048 },
	{ CCI_REG16(0x33a0), 0x0048 },
	{ CCI_REG16(0x33a2), 0x0048 },
	{ CCI_REG16(0x33a4), 0x0048 },
	{ CCI_REG16(0x33ac), 0x0048 },
	{ CCI_REG16(0x33c2), 0x0048 },
	{ CCI_REG16(0x33c4), 0x0048 },
	{ CCI_REG16(0x33c8), 0x0048 },
	{ CCI_REG16(0x33ca), 0x0048 },
	{ CCI_REG16(0x33cc), 0x0048 },
	{ CCI_REG16(0x33d4), 0x0048 },
	{ CCI_REG16(0x366a), 0x0020 },
	{ CCI_REG16(0x3b98), 0x02b3 },
	{ CCI_REG16(0x3b9a), 0x0811 },
	{ CCI_REG16(0x3b9c), 0x0d6f },
	{ CCI_REG16(0x3bc0), 0x02b3 },
	{ CCI_REG16(0x3bc2), 0x0811 },
	{ CCI_REG16(0x3bc4), 0x0d6f },
	{ CCI_REG16(0x3d4e), 0x0034 },
	{ CCI_REG16(0xaa36), 0x0a0e },
	{ CCI_REG16(0xaa38), 0x0e0e },
	{ CCI_REG16(0xaa3a), 0x0a0a },
	{ CCI_REG16(0xaa3c), 0x020e },
	{ CCI_REG16(0xaa4a), 0x0001 },
	{ CCI_REG16(0xaa4c), 0x0101 },
	{ CCI_REG16(0xaa50), 0x0001 },
	{ CCI_REG16(0xaa66), 0x0000 },
	{ CCI_REG16(0xaa84), 0x1313 },
	{ CCI_REG16(0xaa88), 0x1313 },
	{ CCI_REG16(0xaa8c), 0x0313 },
	{ CCI_REG16(0xaad4), 0x009d },
	{ CCI_REG16(0xaad6), 0x0083 },
	{ CCI_REG16(0xaaea), 0x90c0 },
	{ CCI_REG16(0xaaee), 0x000d },
	{ CCI_REG16(0xaaf0), 0x0100 },
	{ CCI_REG16(0xab30), 0x00b0 },
	{ CCI_REG16(0xab46), 0x0003 },
	{ CCI_REG16(0xab6c), 0x0003 },
	{ CCI_REG16(0xab92), 0x0003 },
	{ CCI_REG16(0xabb8), 0x0003 },
	{ CCI_REG16(0xabde), 0x0003 },
	{ CCI_REG16(0xac4e), 0x0100 },
	{ CCI_REG16(0xac52), 0x0000 },
	{ CCI_REG16(0xac5c), 0x000f },
	{ CCI_REG16(0xac8c), 0x0050 },
	{ CCI_REG16(0xac8e), 0x0051 },
	{ CCI_REG16(0xad60), 0x18e0 },
	{ CCI_REG16(0xad62), 0x18f0 },
	{ CCI_REG16(0xad64), 0x0080 },
	{ CCI_REG16(0xad66), 0x0090 },
	{ CCI_REG16(0xadae), 0x0000 },
	{ CCI_REG16(0xadb8), 0x0000 },
	{ CCI_REG16(0xade0), 0x000b },
	{ CCI_REG16(0xade2), 0x000b },
	{ CCI_REG16(0xade4), 0x000b },
	{ CCI_REG16(0xade6), 0x000b },
	{ CCI_REG16(0xade8), 0x000b },
	{ CCI_REG16(0xadea), 0x000b },
	{ CCI_REG16(0xadf2), 0x0233 },
	{ CCI_REG16(0xadf4), 0x0233 },
	{ CCI_REG16(0xae0a), 0x0100 },
	{ CCI_REG16(0xae0c), 0x01ff },
	{ CCI_REG16(0xae0e), 0x03ff },
	{ CCI_REG16(0xae10), 0x07ff },
	{ CCI_REG16(0xae12), 0x0fff },
	{ CCI_REG16(0xae14), 0x4000 },
	{ CCI_REG16(0xae86), 0x007f },
	{ CCI_REG16(0xae88), 0x007f },
	{ CCI_REG16(0xae8a), 0x007f },
	{ CCI_REG16(0xae8c), 0x007f },
	{ CCI_REG16(0xae8e), 0x007f },
	{ CCI_REG16(0xaea4), 0x0001 },
	{ CCI_REG16(0xaea6), 0x0001 },
	{ CCI_REG16(0xaea8), 0x0026 },
	{ CCI_REG16(0xaeaa), 0x003f },
	{ CCI_REG16(0xaeac), 0x003f },
	{ CCI_REG16(0xaeb8), 0x0000 },
	{ CCI_REG16(0xaeba), 0x0000 },
	{ CCI_REG16(0xaebc), 0x0000 },
	{ CCI_REG16(0xaebe), 0x0001 },
	{ CCI_REG16(0xaec0), 0x0001 },
	{ CCI_REG16(0xaec2), 0x0015 },
	{ CCI_REG16(0xaec4), 0x0015 },
	{ CCI_REG16(0xaec6), 0x0026 },
	{ CCI_REG16(0xaec8), 0x003f },
	{ CCI_REG16(0xaeca), 0x003f },
	{ CCI_REG16(0xaed6), 0x0015 },
	{ CCI_REG16(0xaed8), 0x0015 },
	{ CCI_REG16(0xaeda), 0x0016 },
	{ CCI_REG16(0xaedc), 0x0017 },
	{ CCI_REG16(0xaede), 0x0018 },
	{ CCI_REG16(0xaee0), 0x0015 },
	{ CCI_REG16(0xaee2), 0x0015 },
	{ CCI_REG16(0xaee4), 0x0026 },
	{ CCI_REG16(0xaee6), 0x003f },
	{ CCI_REG16(0xaee8), 0x003f },
	{ CCI_REG16(0xaef4), 0x0015 },
	{ CCI_REG16(0xaef6), 0x0015 },
	{ CCI_REG16(0xaef8), 0x0016 },
	{ CCI_REG16(0xaefa), 0x0017 },
	{ CCI_REG16(0xaefc), 0x0018 },
	{ CCI_REG16(0xaefe), 0x445f },
	{ CCI_REG16(0xaf00), 0x4455 },
	{ CCI_REG16(0xaf02), 0x4455 },
	{ CCI_REG16(0xaf04), 0x4455 },
	{ CCI_REG16(0xaf06), 0x4455 },
	{ CCI_REG16(0xaf12), 0x4455 },
	{ CCI_REG16(0xaf14), 0x4455 },
	{ CCI_REG16(0xaf16), 0x4455 },
	{ CCI_REG16(0xaf18), 0x4455 },
	{ CCI_REG16(0xaf1a), 0x4455 },
	{ CCI_REG16(0xaf26), 0x0019 },
	{ CCI_REG16(0xaf28), 0x002a },
	{ CCI_REG16(0xaf2a), 0x0033 },
	{ CCI_REG16(0xaf2c), 0x0036 },
	{ CCI_REG16(0xaf2e), 0x0036 },
	{ CCI_REG16(0xaf44), 0x0019 },
	{ CCI_REG16(0xaf46), 0x002a },
	{ CCI_REG16(0xaf48), 0x0033 },
	{ CCI_REG16(0xaf4a), 0x0036 },
	{ CCI_REG16(0xaf4c), 0x0036 },
	{ CCI_REG16(0xaf62), 0x000a },
	{ CCI_REG16(0xaf64), 0x000a },
	{ CCI_REG16(0xaf66), 0x000a },
	{ CCI_REG16(0xaf68), 0x000a },
	{ CCI_REG16(0xaf6a), 0x000a },
	{ CCI_REG16(0xaf80), 0x0000 },
	{ CCI_REG16(0xaf82), 0x0002 },
	{ CCI_REG16(0xaf84), 0x0003 },
	{ CCI_REG16(0xaf86), 0x0003 },
	{ CCI_REG16(0xaf88), 0x0003 },
	{ CCI_REG16(0xaf9e), 0x04ea },
	{ CCI_REG16(0xafa0), 0x04c7 },
	{ CCI_REG16(0xafa2), 0x04c7 },
	{ CCI_REG16(0xafa4), 0x04c7 },
	{ CCI_REG16(0xafa6), 0x04c7 },
	{ CCI_REG16(0xafb6), 0x0026 },
	{ CCI_REG16(0xafb8), 0x003f },
	{ CCI_REG16(0xafba), 0x003f },
	{ CCI_REG16(0xafd0), 0x0020 },
	{ CCI_REG16(0xafd2), 0x0020 },
	{ CCI_REG16(0xafd4), 0x0026 },
	{ CCI_REG16(0xafd6), 0x003f },
	{ CCI_REG16(0xafd8), 0x003f },
	{ CCI_REG16(0xafe4), 0x0020 },
	{ CCI_REG16(0xafe6), 0x002f },
	{ CCI_REG16(0xafe8), 0x002f },
	{ CCI_REG16(0xafea), 0x0020 },
	{ CCI_REG16(0xafec), 0x003f },
	{ CCI_REG16(0xb424), 0xab80 },
	{ CCI_REG16(0xb426), 0xab90 },
	{ CCI_REG16(0xb482), 0x0000 },
	{ CCI_REG16(0xb484), 0xab80 },
	{ CCI_REG16(0xb4b4), 0x0100 },
	{ CCI_REG16(0xbcfe), 0x0000 },
	{ CCI_REG16(0xbd00), 0x4e80 },
	{ CCI_REG16(0xbd10), 0x0000 },
	{ CCI_REG16(0xbd24), 0x0700 },
	{ CCI_REG16(0xbd2a), 0x0064 },
	{ CCI_REG16(0xc74c), 0x0100 },
	{ CCI_REG16(0xc77e), 0x0100 },
	{ CCI_REG16(0xca3c), 0x0000 },
	{ CCI_REG16(0xca3e), 0x0000 },
	{ CCI_REG16(0xca50), 0x0200 },
	{ CCI_REG16(0xcb00), 0x0001 },
	{ CCI_REG16(0xcf6e), 0x0002 },
	{ CCI_REG16(0xd15a), 0x0000 },
	{ CCI_REG16(0xd15e), 0x0000 },
	{ CCI_REG16(0xd16a), 0x0000 },
	{ CCI_REG16(0xd16e), 0x0000 },
	{ CCI_REG16(0xd25a), 0x0100 },
	{ CCI_REG16(0xda60), 0x0100 },
	{ CCI_REG16(0xda6c), 0x0001 },
	{ CCI_REG16(0xda7e), 0x0018 },
	{ CCI_REG16(0xda80), 0x0012 },
	{ CCI_REG16(0xda82), 0x0010 },
	{ CCI_REG16(0xda84), 0x0058 },
	{ CCI_REG16(0xda86), 0x00b0 },
	{ CCI_REG16(0xda88), 0x00a8 },
	{ CCI_REG16(0xda8a), 0x0010 },
	{ CCI_REG16(0xda8c), 0x0010 },
	{ CCI_REG16(0xda8e), 0x0040 },
	{ CCI_REG16(0xda90), 0x0080 },
	{ CCI_REG16(0xda96), 0x005e },
	{ CCI_REG16(0xda98), 0x0062 },
	{ CCI_REG16(0xda9a), 0x003d },
	{ CCI_REG16(0xda9c), 0x0041 },
	{ CCI_REG16(0xdaaa), 0x0100 },
	{ CCI_REG16(0xdaae), 0x0007 },
	{ CCI_REG16(0xdab0), 0xffea },
	{ CCI_REG16(0xdab2), 0xffaf },
	{ CCI_REG16(0xdab4), 0xffac },
	{ CCI_REG16(0xdab6), 0xffa9 },
	{ CCI_REG16(0xdab8), 0xffab },
	{ CCI_REG16(0xdaba), 0xffac },
	{ CCI_REG16(0xdabc), 0xffca },
	{ CCI_REG16(0xdad8), 0x0013 },
	{ CCI_REG16(0xdade), 0xffff },
	{ CCI_REG16(0xdae0), 0x003f },
	{ CCI_REG16(0xdae2), 0xf000 },
	{ CCI_REG16(0xdae4), 0xffff },
	{ CCI_REG16(0xdae6), 0x0003 },
	{ CCI_REG16(0xdae8), 0xfd00 },
	{ CCI_REG16(0xdaea), 0xbfff },
	{ CCI_REG16(0xdaec), 0x0000 },
	{ CCI_REG16(0xdaee), 0xffd0 },
	{ CCI_REG16(0xdaf0), 0x0bff },
	{ CCI_REG16(0xdaf2), 0x0000 },
	{ CCI_REG16(0xdaf4), 0xffff },
	{ CCI_REG16(0xdaf6), 0x003f },
	{ CCI_REG16(0xdaf8), 0xf000 },
	{ CCI_REG16(0xdafa), 0xffff },
	{ CCI_REG16(0xdafc), 0x0003 },
	{ CCI_REG16(0xdafe), 0x0000 },
	{ CCI_REG16(0xdb00), 0xc000 },
	{ CCI_REG16(0xdb02), 0xffff },
	{ CCI_REG16(0xdb04), 0x000f },
	{ CCI_REG16(0xdb06), 0xfc00 },
	{ CCI_REG16(0xdb08), 0xffff },
	{ CCI_REG16(0xdb0a), 0x0000 },
	{ CCI_REG16(0xdb0c), 0x0000 },
	{ CCI_REG16(0xdb0e), 0xf000 },
	{ CCI_REG16(0xdb10), 0xffff },
	{ CCI_REG16(0xdb12), 0xffff },
	{ CCI_REG16(0xdb14), 0x00ff },
	{ CCI_REG16(0xdb16), 0x8000 },
	{ CCI_REG16(0xdb18), 0xffff },
	{ CCI_REG16(0xdb1a), 0x001f },
	{ CCI_REG16(0xdb1c), 0x0000 },
	{ CCI_REG16(0xdb1e), 0x0000 },
	{ CCI_REG16(0xdb20), 0xffff },
	{ CCI_REG16(0xdb22), 0xffff },
	{ CCI_REG16(0xdb24), 0x0fff },
	{ CCI_REG16(0xdb26), 0x0000 },
	{ CCI_REG16(0xdb28), 0x0000 },
	{ CCI_REG16(0xdb2a), 0xff00 },
	{ CCI_REG16(0xdb2c), 0xffff },
	{ CCI_REG16(0xdb2e), 0xffff },
	{ CCI_REG16(0xdb30), 0x000f },
	{ CCI_REG16(0xdb32), 0x0000 },
	{ CCI_REG16(0xdb34), 0x0000 },
	{ CCI_REG16(0xdb36), 0xfd9a },
	{ CCI_REG16(0xdb38), 0x85cf },
	{ CCI_REG16(0xdb3a), 0x73fe },
	{ CCI_REG16(0xdb3c), 0x0018 },
	{ CCI_REG16(0xdb3e), 0xf789 },
	{ CCI_REG16(0xdb40), 0xcd3f },
	{ CCI_REG16(0xdb42), 0xd010 },
	{ CCI_REG16(0xdb44), 0x003a },
	{ CCI_REG16(0xdb46), 0xa214 },
	{ CCI_REG16(0xdb48), 0x0900 },
	{ CCI_REG16(0xdb4a), 0x3fd6 },
	{ CCI_REG16(0xdb4c), 0x03c9 },
	{ CCI_REG16(0xdb4e), 0x3610 },
	{ CCI_REG16(0xdb50), 0xd400 },
	{ CCI_REG16(0xdb52), 0xfff1 },
	{ CCI_REG16(0xdb54), 0xee68 },
	{ CCI_REG16(0xdb56), 0x973f },
	{ CCI_REG16(0xdb58), 0x9002 },
	{ CCI_REG16(0xdb5a), 0x017b },
	{ CCI_REG16(0xdb5c), 0xede4 },
	{ CCI_REG16(0xdb5e), 0x4cff },
	{ CCI_REG16(0xdb60), 0x4008 },
	{ CCI_REG16(0xdb62), 0xffff },
	{ CCI_REG16(0xdb64), 0x003f },
	{ CCI_REG16(0xdb66), 0xf000 },
	{ CCI_REG16(0xdb68), 0xffff },
	{ CCI_REG16(0xdb6a), 0x0003 },
	{ CCI_REG16(0xdb6c), 0xfe00 },
	{ CCI_REG16(0xdb6e), 0xbfff },
	{ CCI_REG16(0xdb70), 0x0000 },
	{ CCI_REG16(0xdb72), 0xffd0 },
	{ CCI_REG16(0xdb74), 0x0bff },
	{ CCI_REG16(0xdb76), 0x0000 },
	{ CCI_REG16(0xdb78), 0xffff },
	{ CCI_REG16(0xdb7a), 0x003f },
	{ CCI_REG16(0xdb7c), 0xf000 },
	{ CCI_REG16(0xdb7e), 0xffff },
	{ CCI_REG16(0xdb80), 0x0003 },
	{ CCI_REG16(0xdb82), 0x0000 },
	{ CCI_REG16(0xdb84), 0xc000 },
	{ CCI_REG16(0xdb86), 0xffff },
	{ CCI_REG16(0xdb88), 0x000f },
	{ CCI_REG16(0xdb8a), 0xfc00 },
	{ CCI_REG16(0xdb8c), 0xffff },
	{ CCI_REG16(0xdb8e), 0x0000 },
	{ CCI_REG16(0xdb90), 0x0000 },
	{ CCI_REG16(0xdb92), 0xf000 },
	{ CCI_REG16(0xdb94), 0xffff },
	{ CCI_REG16(0xdb96), 0xffff },
	{ CCI_REG16(0xdb98), 0x00ff },
	{ CCI_REG16(0xdb9a), 0x8000 },
	{ CCI_REG16(0xdb9c), 0xffff },
	{ CCI_REG16(0xdb9e), 0x000f },
	{ CCI_REG16(0xdba0), 0x0000 },
	{ CCI_REG16(0xdba2), 0x0000 },
	{ CCI_REG16(0xdba4), 0xffff },
	{ CCI_REG16(0xdba6), 0xffff },
	{ CCI_REG16(0xdba8), 0x0fff },
	{ CCI_REG16(0xdbaa), 0x0000 },
	{ CCI_REG16(0xdbac), 0x0000 },
	{ CCI_REG16(0xdbae), 0xff00 },
	{ CCI_REG16(0xdbb0), 0xffff },
	{ CCI_REG16(0xdbb2), 0xffff },
	{ CCI_REG16(0xdbb4), 0x000f },
	{ CCI_REG16(0xdbb6), 0x0000 },
	{ CCI_REG16(0xdbb8), 0x0000 },
	{ CCI_REG16(0xdbba), 0xfe41 },
	{ CCI_REG16(0xdbbc), 0xfa4f },
	{ CCI_REG16(0xdbbe), 0x83fe },
	{ CCI_REG16(0xdbc0), 0x000f },
	{ CCI_REG16(0xdbc2), 0xfa29 },
	{ CCI_REG16(0xdbc4), 0xd13f },
	{ CCI_REG16(0xdbc6), 0x500d },
	{ CCI_REG16(0xdbc8), 0xfffa },
	{ CCI_REG16(0xdbca), 0x8e43 },
	{ CCI_REG16(0xdbcc), 0xfd00 },
	{ CCI_REG16(0xdbce), 0x3fdd },
	{ CCI_REG16(0xdbd0), 0x016e },
	{ CCI_REG16(0xdbd2), 0x0310 },
	{ CCI_REG16(0xdbd4), 0x9400 },
	{ CCI_REG16(0xdbd6), 0x0004 },
	{ CCI_REG16(0xdbd8), 0xf839 },
	{ CCI_REG16(0xdbda), 0xb03f },
	{ CCI_REG16(0xdbdc), 0xd001 },
	{ CCI_REG16(0xdbde), 0x00f6 },
	{ CCI_REG16(0xdbe0), 0xf4f4 },
	{ CCI_REG16(0xdbe2), 0xacff },
	{ CCI_REG16(0xdbe4), 0x4005 },
	{ CCI_REG16(0xdbe6), 0x0000 },
	{ CCI_REG16(0xdbe8), 0xffc0 },
	{ CCI_REG16(0xdbea), 0x0fff },
	{ CCI_REG16(0xdbec), 0x0000 },
	{ CCI_REG16(0xdbee), 0xfffc },
	{ CCI_REG16(0xdbf0), 0xffff },
	{ CCI_REG16(0xdbf2), 0x3fff },
	{ CCI_REG16(0xdbf4), 0x0000 },
	{ CCI_REG16(0xdbf6), 0xfff0 },
	{ CCI_REG16(0xdbf8), 0x03ff },
	{ CCI_REG16(0xdbfa), 0x0000 },
	{ CCI_REG16(0xdbfc), 0x0002 },
	{ CCI_REG16(0xdbfe), 0xff40 },
	{ CCI_REG16(0xdc00), 0x2fff },
	{ CCI_REG16(0xdc02), 0x0000 },
	{ CCI_REG16(0xdc04), 0xfff4 },
	{ CCI_REG16(0xdc06), 0xffff },
	{ CCI_REG16(0xdc08), 0x3fff },
	{ CCI_REG16(0xdc0a), 0x0000 },
	{ CCI_REG16(0xdc0c), 0xfff0 },
	{ CCI_REG16(0xdc0e), 0x03ff },
	{ CCI_REG16(0xdc10), 0x0000 },
	{ CCI_REG16(0xdc12), 0xffff },
	{ CCI_REG16(0xdc14), 0xffff },
	{ CCI_REG16(0xdc16), 0x0fff },
	{ CCI_REG16(0xdc18), 0x0000 },
	{ CCI_REG16(0xdc1a), 0x0000 },
	{ CCI_REG16(0xdc1c), 0xff00 },
	{ CCI_REG16(0xdc1e), 0xffff },
	{ CCI_REG16(0xdc20), 0xffff },
	{ CCI_REG16(0xdc22), 0x000f },
	{ CCI_REG16(0xdc24), 0x0000 },
	{ CCI_REG16(0xdc26), 0x0000 },
	{ CCI_REG16(0xdc28), 0x0002 },
	{ CCI_REG16(0xdc2a), 0x0080 },
	{ CCI_REG16(0xdc2c), 0xd000 },
	{ CCI_REG16(0xdc2e), 0xffff },
	{ CCI_REG16(0xdc30), 0xfff7 },
	{ CCI_REG16(0xdc32), 0x00ff },
	{ CCI_REG16(0xdc34), 0x0000 },
	{ CCI_REG16(0xdc36), 0x0000 },
	{ CCI_REG16(0xdc38), 0xfff0 },
	{ CCI_REG16(0xdc3a), 0xffff },
	{ CCI_REG16(0xdc3c), 0xffff },
	{ CCI_REG16(0xdc3e), 0xff85 },
	{ CCI_REG16(0xdc40), 0x220f },
	{ CCI_REG16(0xdc42), 0x2400 },
	{ CCI_REG16(0xdc44), 0xffe6 },
	{ CCI_REG16(0xdc46), 0xfcf8 },
	{ CCI_REG16(0xdc48), 0xbf3f },
	{ CCI_REG16(0xdc4a), 0x9004 },
	{ CCI_REG16(0xdc4c), 0x001c },
	{ CCI_REG16(0xdc4e), 0xf604 },
	{ CCI_REG16(0xdc50), 0xb0ff },
	{ CCI_REG16(0xdc52), 0x3fec },
	{ CCI_REG16(0xdc54), 0xf250 },
	{ CCI_REG16(0xdc56), 0xa08f },
	{ CCI_REG16(0xdc58), 0x9400 },
	{ CCI_REG16(0xdc5a), 0x002e },
	{ CCI_REG16(0xdc5c), 0x488d },
	{ CCI_REG16(0xdc5e), 0x9140 },
	{ CCI_REG16(0xdc60), 0x1000 },
	{ CCI_REG16(0xdc62), 0xffe7 },
	{ CCI_REG16(0xdc64), 0x1c93 },
	{ CCI_REG16(0xdc66), 0xdd00 },
	{ CCI_REG16(0xdc68), 0x4003 },
	{ CCI_REG16(0xdc6e), 0x0020 },
	{ CCI_REG16(0xdc70), 0x0020 },
	{ CCI_REG16(0xdd00), 0x0200 },
	{ CCI_REG16(0xdd34), 0x0000 },
	{ CCI_REG16(0xe100), 0x0000 },
	{ CCI_REG16(0xe102), 0x0100 },
	{ CCI_REG16(0xe104), 0x0000 },
	{ CCI_REG16(0xe106), 0x0100 },
	{ CCI_REG16(0xe108), 0x0000 },
	{ CCI_REG16(0xe10e), 0x0000 },
	{ CCI_REG16(0xe110), 0x0000 },
	{ CCI_REG16(0xe112), 0x0000 },
	{ CCI_REG16(0xe114), 0x0000 },
	{ CCI_REG16(0xe118), 0x0000 },
	{ CCI_REG16(0xe11c), 0x0000 },
	{ CCI_REG16(0xe11e), 0x0000 },
	{ CCI_REG16(0xe120), 0x0000 },
	{ CCI_REG16(0xe124), 0x0000 },
	{ CCI_REG16(0xe126), 0x0000 },
	{ CCI_REG16(0xe128), 0x0000 },
	{ CCI_REG16(0xe12c), 0x0000 },
	{ CCI_REG16(0xeb28), 0x0000 },
	{ CCI_REG16(0xeb60), 0x0200 },
	{ CCI_REG16(0xec6e), 0x0000 },
	{ CCI_REG16(0xec86), 0x0023 },
	{ CCI_REG16(0xec8e), 0x0000 },
	{ CCI_REG16(0xec96), 0x0030 },
	{ CCI_REG16(0xec9e), 0x0020 },
	{ CCI_REG16(0xeca6), 0x0026 },
	{ CCI_REG16(0xecae), 0x0034 },
	{ CCI_REG16(0xecb6), 0x0027 },
	{ CCI_REG16(0xecc6), 0x0006 },
	{ CCI_REG16(0xece6), 0x0026 },
	{ CCI_REG16(0xedde), 0x03e5 },
	{ CCI_REG16(0xedee), 0x01d8 },
	{ CCI_REG16(0xedf6), 0x0078 },
	{ CCI_REG16(0xee06), 0x0064 },
	{ CCI_REG16(0xee4e), 0x00cc },
	{ CCI_REG16(0xee66), 0x008c },
	{ CCI_REG16(0xeece), 0x0000 },
	{ CCI_REG16(0xeefe), 0x0020 },
	{ CCI_REG16(0xef2e), 0x0001 },
	{ CCI_REG16(0xef36), 0x0000 },
	{ CCI_REG16(0xef76), 0x0128 },
	{ CCI_REG16(0xef7e), 0x01fa },
	{ CCI_REG16(0xef80), 0x01fa },
	{ CCI_REG16(0xef82), 0x01fa },
	{ CCI_REG16(0xef84), 0x01fa },
	{ CCI_REG16(0xef86), 0x01fa },
	{ CCI_REG16(0xef88), 0x01fa },
	{ CCI_REG16(0xef9a), 0x0a93 },
	{ CCI_REG16(0xef9c), 0x0a93 },
	{ CCI_REG16(0xef9e), 0x0a93 },
	{ CCI_REG16(0xefa0), 0x0a93 },
	{ CCI_REG16(0xefa2), 0x0a93 },
	{ CCI_REG16(0xefa4), 0x0a93 },
	{ CCI_REG16(0xefb6), 0x09e9 },
	{ CCI_REG16(0xefb8), 0x09e9 },
	{ CCI_REG16(0xefba), 0x09e9 },
	{ CCI_REG16(0xefbc), 0x09e9 },
	{ CCI_REG16(0xefbe), 0x09e9 },
	{ CCI_REG16(0xefc0), 0x09e9 },
	{ CCI_REG16(0xefee), 0x0074 },
	{ CCI_REG16(0xeff0), 0x002e },
	{ CCI_REG16(0xeff2), 0x002e },
	{ CCI_REG16(0xeff4), 0x002e },
	{ CCI_REG16(0xeff6), 0x002e },
	{ CCI_REG16(0xeff8), 0x002e },
	{ CCI_REG16(0xf00a), 0x0050 },
	{ CCI_REG16(0xf00c), 0x0000 },
	{ CCI_REG16(0xf00e), 0x0000 },
	{ CCI_REG16(0xf010), 0x0000 },
	{ CCI_REG16(0xf012), 0x0000 },
	{ CCI_REG16(0xf014), 0x0000 },
	{ CCI_REG16(0xf026), 0x007a },
	{ CCI_REG16(0xf028), 0x007a },
	{ CCI_REG16(0xf02a), 0x007a },
	{ CCI_REG16(0xf02c), 0x007a },
	{ CCI_REG16(0xf02e), 0x007a },
	{ CCI_REG16(0xf030), 0x007a },
	{ CCI_REG16(0xf05e), 0x1061 },
	{ CCI_REG16(0xf060), 0x1061 },
	{ CCI_REG16(0xf062), 0x1061 },
	{ CCI_REG16(0xf064), 0x1061 },
	{ CCI_REG16(0xf066), 0x1061 },
	{ CCI_REG16(0xf068), 0x1061 },
	{ CCI_REG16(0xf07a), 0x04f5 },
	{ CCI_REG16(0xf07c), 0x04f5 },
	{ CCI_REG16(0xf07e), 0x04f5 },
	{ CCI_REG16(0xf080), 0x04f5 },
	{ CCI_REG16(0xf082), 0x04f5 },
	{ CCI_REG16(0xf084), 0x04f5 },
	{ CCI_REG16(0xf096), 0x0076 },
	{ CCI_REG16(0xf098), 0x0030 },
	{ CCI_REG16(0xf09a), 0x0030 },
	{ CCI_REG16(0xf09c), 0x0030 },
	{ CCI_REG16(0xf09e), 0x0030 },
	{ CCI_REG16(0xf0a0), 0x0030 },
	{ CCI_REG16(0xf0b2), 0x0050 },
	{ CCI_REG16(0xf0b4), 0x0000 },
	{ CCI_REG16(0xf0b6), 0x0000 },
	{ CCI_REG16(0xf0b8), 0x0000 },
	{ CCI_REG16(0xf0ba), 0x0000 },
	{ CCI_REG16(0xf0bc), 0x0000 },
	{ CCI_REG16(0xf0ce), 0x008a },
	{ CCI_REG16(0xf0d0), 0x008a },
	{ CCI_REG16(0xf0d2), 0x008a },
	{ CCI_REG16(0xf0d4), 0x008a },
	{ CCI_REG16(0xf0d6), 0x008a },
	{ CCI_REG16(0xf0d8), 0x008a },
	{ CCI_REG16(0xf0ea), 0x0058 },
	{ CCI_REG16(0xf0ec), 0x0058 },
	{ CCI_REG16(0xf0ee), 0x0058 },
	{ CCI_REG16(0xf0f0), 0x0058 },
	{ CCI_REG16(0xf0f2), 0x0058 },
	{ CCI_REG16(0xf0f4), 0x0058 },
	{ CCI_REG16(0xf106), 0x129f },
	{ CCI_REG16(0xf108), 0x129f },
	{ CCI_REG16(0xf10a), 0x129f },
	{ CCI_REG16(0xf10c), 0x129f },
	{ CCI_REG16(0xf10e), 0x129f },
	{ CCI_REG16(0xf110), 0x129f },
	{ CCI_REG16(0xf122), 0x0511 },
	{ CCI_REG16(0xf124), 0x0511 },
	{ CCI_REG16(0xf126), 0x0511 },
	{ CCI_REG16(0xf128), 0x0511 },
	{ CCI_REG16(0xf12a), 0x0511 },
	{ CCI_REG16(0xf12c), 0x0511 },
	{ CCI_REG16(0xf13e), 0x0064 },
	{ CCI_REG16(0xf15a), 0x005a },
	{ CCI_REG16(0xf176), 0x009c },
	{ CCI_REG16(0xf178), 0x009c },
	{ CCI_REG16(0xf17a), 0x009c },
	{ CCI_REG16(0xf17c), 0x009c },
	{ CCI_REG16(0xf17e), 0x009c },
	{ CCI_REG16(0xf180), 0x009c },
	{ CCI_REG16(0xf192), 0x001e },
	{ CCI_REG16(0xf194), 0x001e },
	{ CCI_REG16(0xf196), 0x001e },
	{ CCI_REG16(0xf198), 0x001e },
	{ CCI_REG16(0xf19a), 0x001e },
	{ CCI_REG16(0xf19c), 0x001e },
	{ CCI_REG16(0xf258), 0x0208 },
	{ CCI_REG16(0xf25a), 0x0208 },
	{ CCI_REG16(0xf25c), 0x0208 },
	{ CCI_REG16(0xf25e), 0x0208 },
	{ CCI_REG16(0xf260), 0x0208 },
	{ CCI_REG16(0xf272), 0x015e },
	{ CCI_REG16(0xf274), 0x015e },
	{ CCI_REG16(0xf276), 0x015e },
	{ CCI_REG16(0xf278), 0x015e },
	{ CCI_REG16(0xf27a), 0x015e },
	{ CCI_REG16(0xf27c), 0x015e },
	{ CCI_REG16(0xf28e), 0x0190 },
	{ CCI_REG16(0xf290), 0x0190 },
	{ CCI_REG16(0xf292), 0x0190 },
	{ CCI_REG16(0xf294), 0x0190 },
	{ CCI_REG16(0xf296), 0x0190 },
	{ CCI_REG16(0xf298), 0x0190 },
	{ CCI_REG16(0xf2aa), 0x002d },
	{ CCI_REG16(0xf2ac), 0x002d },
	{ CCI_REG16(0xf2ae), 0x0014 },
	{ CCI_REG16(0xf2b0), 0x000a },
	{ CCI_REG16(0xf2b2), 0x0008 },
	{ CCI_REG16(0xf2b4), 0x0008 },
	{ CCI_REG16(0xf2c6), 0x0046 },
	{ CCI_REG16(0xf2c8), 0x0046 },
	{ CCI_REG16(0xf2ca), 0x0028 },
	{ CCI_REG16(0xf2cc), 0x001e },
	{ CCI_REG16(0xf2ce), 0x000f },
	{ CCI_REG16(0xf2d0), 0x000f },
	{ CCI_REG16(0xf2e2), 0x0082 },
	{ CCI_REG16(0xf2e4), 0x006e },
	{ CCI_REG16(0xf2e6), 0x0050 },
	{ CCI_REG16(0xf2e8), 0x0032 },
	{ CCI_REG16(0xf2ea), 0x001e },
	{ CCI_REG16(0xf2ec), 0x0019 },
	{ CCI_REG16(0xf2fe), 0x00b4 },
	{ CCI_REG16(0xf300), 0x0096 },
	{ CCI_REG16(0xf302), 0x0078 },
	{ CCI_REG16(0xf304), 0x0046 },
	{ CCI_REG16(0xf306), 0x0028 },
	{ CCI_REG16(0xf308), 0x0028 },
	{ CCI_REG16(0xf31a), 0x00fa },
	{ CCI_REG16(0xf31c), 0x00c8 },
	{ CCI_REG16(0xf31e), 0x008c },
	{ CCI_REG16(0xf320), 0x0078 },
	{ CCI_REG16(0xf322), 0x0046 },
	{ CCI_REG16(0xf324), 0x0031 },
	{ CCI_REG16(0xf336), 0x012c },
	{ CCI_REG16(0xf338), 0x00fa },
	{ CCI_REG16(0xf33a), 0x00c8 },
	{ CCI_REG16(0xf33c), 0x0096 },
	{ CCI_REG16(0xf33e), 0x0078 },
	{ CCI_REG16(0xf340), 0x004e },
	{ CCI_REG16(0xf352), 0x0004 },
	{ CCI_REG16(0xf354), 0x0004 },
	{ CCI_REG16(0xf356), 0x0004 },
	{ CCI_REG16(0xf358), 0x0004 },
	{ CCI_REG16(0xf35a), 0x0004 },
	{ CCI_REG16(0xf35c), 0x0004 },
	{ CCI_REG16(0xf3a6), 0x0014 },
	{ CCI_REG16(0xf3a8), 0x0014 },
	{ CCI_REG16(0xf3aa), 0x0014 },
	{ CCI_REG16(0xf3ac), 0x0014 },
	{ CCI_REG16(0xf3ae), 0x0014 },
	{ CCI_REG16(0xf3b0), 0x0014 },
	{ CCI_REG16(0xf3fa), 0x006e },
	{ CCI_REG16(0xf3fc), 0x006e },
	{ CCI_REG16(0xf3fe), 0x006e },
	{ CCI_REG16(0xf400), 0x006e },
	{ CCI_REG16(0xf402), 0x006e },
	{ CCI_REG16(0xf404), 0x006e },
	{ CCI_REG16(0xf432), 0x002d },
	{ CCI_REG16(0xf434), 0x002d },
	{ CCI_REG16(0xf436), 0x002d },
	{ CCI_REG16(0xf438), 0x002d },
	{ CCI_REG16(0xf43a), 0x002d },
	{ CCI_REG16(0xf43c), 0x002d },
	{ CCI_REG16(0xf44e), 0x0387 },
	{ CCI_REG16(0xf450), 0x0387 },
	{ CCI_REG16(0xf452), 0x0387 },
	{ CCI_REG16(0xf454), 0x0387 },
	{ CCI_REG16(0xf456), 0x0387 },
	{ CCI_REG16(0xf458), 0x0387 },
	{ CCI_REG16(0xf46a), 0x0114 },
	{ CCI_REG16(0xf46c), 0x0114 },
	{ CCI_REG16(0xf46e), 0x0114 },
	{ CCI_REG16(0xf470), 0x0114 },
	{ CCI_REG16(0xf472), 0x0114 },
	{ CCI_REG16(0xf474), 0x0114 },
	{ CCI_REG16(0xf486), 0x00d8 },
	{ CCI_REG16(0xf488), 0x00d8 },
	{ CCI_REG16(0xf48a), 0x00d8 },
	{ CCI_REG16(0xf48c), 0x00d8 },
	{ CCI_REG16(0xf48e), 0x00d8 },
	{ CCI_REG16(0xf490), 0x00d8 },
	{ CCI_REG16(0xf4a2), 0x00b6 },
	{ CCI_REG16(0xf4a4), 0x00b6 },
	{ CCI_REG16(0xf4a6), 0x00b6 },
	{ CCI_REG16(0xf4a8), 0x00b6 },
	{ CCI_REG16(0xf4aa), 0x00b6 },
	{ CCI_REG16(0xf4ac), 0x00b6 },
	{ CCI_REG16(0xf4be), 0x03f8 },
	{ CCI_REG16(0xf4c0), 0x03f8 },
	{ CCI_REG16(0xf4c2), 0x03f8 },
	{ CCI_REG16(0xf4c4), 0x03f8 },
	{ CCI_REG16(0xf4c6), 0x03f8 },
	{ CCI_REG16(0xf4c8), 0x03f8 },
	{ CCI_REG16(0xf4da), 0x0359 },
	{ CCI_REG16(0xf4dc), 0x0359 },
	{ CCI_REG16(0xf4de), 0x0359 },
	{ CCI_REG16(0xf4e0), 0x0359 },
	{ CCI_REG16(0xf4e2), 0x0359 },
	{ CCI_REG16(0xf4e4), 0x0359 },
	{ CCI_REG16(0xf4f6), 0x05a7 },
	{ CCI_REG16(0xf4f8), 0x05a7 },
	{ CCI_REG16(0xf4fa), 0x05a7 },
	{ CCI_REG16(0xf4fc), 0x05a7 },
	{ CCI_REG16(0xf4fe), 0x05a7 },
	{ CCI_REG16(0xf500), 0x05a7 },
	{ CCI_REG16(0xf512), 0x04b2 },
	{ CCI_REG16(0xf514), 0x04b2 },
	{ CCI_REG16(0xf516), 0x04b2 },
	{ CCI_REG16(0xf518), 0x04b2 },
	{ CCI_REG16(0xf51a), 0x04b2 },
	{ CCI_REG16(0xf51c), 0x04b2 },
	{ CCI_REG16(0xf52e), 0x050f },
	{ CCI_REG16(0xf530), 0x050f },
	{ CCI_REG16(0xf532), 0x050f },
	{ CCI_REG16(0xf534), 0x050f },
	{ CCI_REG16(0xf536), 0x050f },
	{ CCI_REG16(0xf538), 0x050f },
	{ CCI_REG16(0xf54a), 0x0321 },
	{ CCI_REG16(0xf54c), 0x0321 },
	{ CCI_REG16(0xf54e), 0x0321 },
	{ CCI_REG16(0xf550), 0x0321 },
	{ CCI_REG16(0xf552), 0x0321 },
	{ CCI_REG16(0xf554), 0x0321 },
	{ CCI_REG16(0xf82a), 0x00b4 },
	{ CCI_REG16(0xf82c), 0x00b4 },
	{ CCI_REG16(0xf82e), 0x008c },
	{ CCI_REG16(0xf830), 0x0064 },
	{ CCI_REG16(0xf832), 0x0050 },
	{ CCI_REG16(0xf834), 0x0050 },
	{ CCI_REG16(0xf83a), 0x00b4 },
	{ CCI_REG16(0xf83c), 0x00b4 },
	{ CCI_REG16(0xf83e), 0x008c },
	{ CCI_REG16(0xf840), 0x0064 },
	{ CCI_REG16(0xf842), 0x0050 },
	{ CCI_REG16(0xf844), 0x0050 },
	{ CCI_REG16(0xf8da), 0x005a },
	{ CCI_REG16(0xf8dc), 0x005a },
	{ CCI_REG16(0xf8de), 0x0078 },
	{ CCI_REG16(0xf8e0), 0x0096 },
	{ CCI_REG16(0xf8e2), 0x00b4 },
	{ CCI_REG16(0xf8e4), 0x00b4 },
	{ CCI_REG16(0xf8ea), 0x0064 },
	{ CCI_REG16(0xf8ec), 0x0064 },
	{ CCI_REG16(0xf8ee), 0x0085 },
	{ CCI_REG16(0xf8f0), 0x00a7 },
	{ CCI_REG16(0xf8f2), 0x00c8 },
	{ CCI_REG16(0xf8f4), 0x00c8 },
	{ CCI_REG16(0xf8fa), 0x007d },
	{ CCI_REG16(0xf8fc), 0x007d },
	{ CCI_REG16(0xf8fe), 0x00a7 },
	{ CCI_REG16(0xf900), 0x00c8 },
	{ CCI_REG16(0xf902), 0x00c8 },
	{ CCI_REG16(0xf904), 0x00c8 },
	{ CCI_REG16(0xf90a), 0x007d },
	{ CCI_REG16(0xf90c), 0x007d },
	{ CCI_REG16(0xf90e), 0x00a7 },
	{ CCI_REG16(0xf910), 0x00c8 },
	{ CCI_REG16(0xf912), 0x00c8 },
	{ CCI_REG16(0xf914), 0x00c8 },
	{ CCI_REG16(0xf91a), 0x0096 },
	{ CCI_REG16(0xf91c), 0x0096 },
	{ CCI_REG16(0xf91e), 0x00c8 },
	{ CCI_REG16(0xf920), 0x00c8 },
	{ CCI_REG16(0xf922), 0x00c8 },
	{ CCI_REG16(0xf924), 0x00c8 },
	{ CCI_REG16(0xf92a), 0x0014 },
	{ CCI_REG16(0xf92c), 0x0014 },
	{ CCI_REG16(0xf92e), 0x001b },
	{ CCI_REG16(0xf930), 0x0021 },
	{ CCI_REG16(0xf932), 0x0028 },
	{ CCI_REG16(0xf934), 0x0028 },
	{ CCI_REG16(0xf93a), 0x0014 },
	{ CCI_REG16(0xf93c), 0x0014 },
	{ CCI_REG16(0xf93e), 0x001b },
	{ CCI_REG16(0xf940), 0x0021 },
	{ CCI_REG16(0xf942), 0x0028 },
	{ CCI_REG16(0xf944), 0x0028 },
	{ CCI_REG16(0xf94a), 0x001b },
	{ CCI_REG16(0xf94c), 0x001b },
	{ CCI_REG16(0xf94e), 0x0023 },
	{ CCI_REG16(0xf950), 0x002d },
	{ CCI_REG16(0xf952), 0x0036 },
	{ CCI_REG16(0xf954), 0x0036 },
	{ CCI_REG16(0xf95a), 0x003c },
	{ CCI_REG16(0xf95c), 0x003c },
	{ CCI_REG16(0xf95e), 0x0050 },
	{ CCI_REG16(0xf960), 0x0064 },
	{ CCI_REG16(0xf962), 0x0078 },
	{ CCI_REG16(0xf964), 0x0078 },
	{ CCI_REG16(0xf96a), 0x003c },
	{ CCI_REG16(0xf96c), 0x003c },
	{ CCI_REG16(0xf96e), 0x0050 },
	{ CCI_REG16(0xf970), 0x0064 },
	{ CCI_REG16(0xf972), 0x0078 },
	{ CCI_REG16(0xf974), 0x0078 },
	{ CCI_REG16(0x30e2), 0x0100 },
	{ CCI_REG16(0xfcfc), 0x2001 },
	{ CCI_REG16(0x00c0), 0x0200 },
	{ CCI_REG16(0x0890), 0x0000 },
	{ CCI_REG16(0x0892), 0x0100 },
	{ CCI_REG16(0x1430), 0x0100 },
	{ CCI_REG16(0x1560), 0x0101 },
	{ CCI_REG16(0x1566), 0x0100 },
	{ CCI_REG16(0x1582), 0x0100 },
	{ CCI_REG16(0x1584), 0x0000 },
	{ CCI_REG16(0x1f50), 0x0000 },
	{ CCI_REG16(0x1f52), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x011c), 0x0101 },
	{ CCI_REG16(0x0136), 0x1300 },
	{ CCI_REG16(0x013e), 0x00c8 },
	{ CCI_REG16(0x0228), 0x0100 },
	{ CCI_REG16(0x0260), 0x0001 },
	{ CCI_REG16(0x0262), 0x0200 },
	{ CCI_REG16(0x0264), 0x0203 },
	{ CCI_REG16(0x0266), 0x0300 },
	{ CCI_REG16(0x0304), 0x0002 },
	{ CCI_REG16(0x0306), 0x00c8 },
	{ CCI_REG16(0x030e), 0x0003 },
	{ CCI_REG16(0x0312), 0x0000 },
	{ CCI_REG16(0x031a), 0x0003 },
	{ CCI_REG16(0x031c), 0x0031 },
	{ CCI_REG16(0x031e), 0x0001 },
	{ CCI_REG16(0x0350), 0x0000 },
	{ CCI_REG16(0x0400), 0x1010 },
	{ CCI_REG16(0x0408), 0x0100 },
	{ CCI_REG16(0x040a), 0x0100 },
	{ CCI_REG16(0x040c), 0x0000 },
	{ CCI_REG16(0x0702), 0x0000 },
	{ CCI_REG16(0x0724), 0x0000 },
	{ CCI_REG16(0x0a52), 0x0001 },
	{ CCI_REG16(0x0b04), 0x0001 },
	{ CCI_REG16(0x0b32), 0x0000 },
	{ CCI_REG16(0x0bc2), 0x0000 },
	{ CCI_REG16(0x0bc4), 0x0000 },
	{ CCI_REG16(0x0bc6), 0x0000 },
	{ CCI_REG16(0x0be2), 0x0000 },
	{ CCI_REG16(0x0be4), 0x0001 },
	{ CCI_REG16(0x0fe0), 0x0000 },
	{ CCI_REG16(0x6000), 0x0085 },
};

/*
 * is-cis-gn3-setA-19p2.h: sensor_gn3_setfile_A_2040x1532_30fps (415 writes)
 */
static const struct cci_reg_sequence s5kgn3_2040x1532_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x3656), 0x0020 },
	{ CCI_REG16(0xafb2), 0x0004 },
	{ CCI_REG16(0xafb4), 0x0003 },
	{ CCI_REG16(0xafc6), 0x0003 },
	{ CCI_REG16(0xafc8), 0x0003 },
	{ CCI_REG16(0xafca), 0x0003 },
	{ CCI_REG16(0xafcc), 0x0003 },
	{ CCI_REG16(0xafce), 0x0004 },
	{ CCI_REG16(0xcf80), 0x0000 },
	{ CCI_REG16(0xcf82), 0x0000 },
	{ CCI_REG16(0xcf84), 0x0000 },
	{ CCI_REG16(0xcf86), 0x0000 },
	{ CCI_REG16(0xcfa8), 0x0000 },
	{ CCI_REG16(0xcfaa), 0x0000 },
	{ CCI_REG16(0xcfac), 0x0000 },
	{ CCI_REG16(0xcfae), 0x0000 },
	{ CCI_REG16(0xcfd0), 0x0000 },
	{ CCI_REG16(0xcfd2), 0x0000 },
	{ CCI_REG16(0xcfd4), 0x0000 },
	{ CCI_REG16(0xcfd6), 0x0000 },
	{ CCI_REG16(0xcff8), 0x0000 },
	{ CCI_REG16(0xcffa), 0x0000 },
	{ CCI_REG16(0xcffc), 0x0000 },
	{ CCI_REG16(0xcffe), 0x0000 },
	{ CCI_REG16(0x2bc2), 0x0007 },
	{ CCI_REG16(0x2bca), 0x0007 },
	{ CCI_REG16(0x2c70), 0xa48b },
	{ CCI_REG16(0x2c72), 0xa48b },
	{ CCI_REG16(0x2c78), 0xa4ff },
	{ CCI_REG16(0x2c7a), 0xa4ff },
	{ CCI_REG16(0xb99e), 0x0001 },
	{ CCI_REG16(0xae68), 0x0003 },
	{ CCI_REG16(0xae6a), 0x0003 },
	{ CCI_REG16(0xae6c), 0x0003 },
	{ CCI_REG16(0xae6e), 0x0004 },
	{ CCI_REG16(0xae70), 0x0005 },
	{ CCI_REG16(0x0e72), 0x0000 },
	{ CCI_REG16(0x0e78), 0x0078 },
	{ CCI_REG16(0x0f76), 0x23c0 },
	{ CCI_REG16(0x0e84), 0x0101 },
	{ CCI_REG16(0x2510), 0x0000 },
	{ CCI_REG16(0x2514), 0x0000 },
	{ CCI_REG16(0x251c), 0x0000 },
	{ CCI_REG16(0x2520), 0x0001 },
	{ CCI_REG16(0x2522), 0x0000 },
	{ CCI_REG16(0x2550), 0x0002 },
	{ CCI_REG16(0x2552), 0x0003 },
	{ CCI_REG16(0x25f0), 0x0010 },
	{ CCI_REG16(0x25f2), 0x0012 },
	{ CCI_REG16(0x25f8), 0x0010 },
	{ CCI_REG16(0x25fa), 0x0012 },
	{ CCI_REG16(0x26a0), 0x0720 },
	{ CCI_REG16(0x26a2), 0x0640 },
	{ CCI_REG16(0x26a6), 0xcc0e },
	{ CCI_REG16(0x2af0), 0x0100 },
	{ CCI_REG16(0x2b20), 0x8001 },
	{ CCI_REG16(0x2b22), 0x03c1 },
	{ CCI_REG16(0x2b28), 0x00c2 },
	{ CCI_REG16(0x2b2a), 0x0000 },
	{ CCI_REG16(0x2bc0), 0x0006 },
	{ CCI_REG16(0x2bc8), 0x0006 },
	{ CCI_REG16(0x2c90), 0x0020 },
	{ CCI_REG16(0x2c92), 0x0020 },
	{ CCI_REG16(0x2c98), 0x05dc },
	{ CCI_REG16(0x2c9a), 0x05dc },
	{ CCI_REG16(0x323e), 0x0102 },
	{ CCI_REG16(0x329a), 0x0001 },
	{ CCI_REG16(0x339e), 0x0054 },
	{ CCI_REG16(0x33a6), 0x0054 },
	{ CCI_REG16(0x33a8), 0x0054 },
	{ CCI_REG16(0x33c6), 0x0060 },
	{ CCI_REG16(0x33ce), 0x0060 },
	{ CCI_REG16(0x33d0), 0x0060 },
	{ CCI_REG16(0x34ee), 0x000c },
	{ CCI_REG16(0x34f0), 0x0001 },
	{ CCI_REG16(0x34f4), 0x0001 },
	{ CCI_REG16(0x3502), 0x0012 },
	{ CCI_REG16(0x3504), 0x0013 },
	{ CCI_REG16(0x3516), 0x0000 },
	{ CCI_REG16(0x3518), 0x0005 },
	{ CCI_REG16(0x352a), 0x0000 },
	{ CCI_REG16(0x352c), 0x0005 },
	{ CCI_REG16(0x353e), 0x0000 },
	{ CCI_REG16(0x3540), 0x0005 },
	{ CCI_REG16(0x3552), 0x0000 },
	{ CCI_REG16(0x3554), 0x0005 },
	{ CCI_REG16(0x3566), 0x0000 },
	{ CCI_REG16(0x3568), 0x0005 },
	{ CCI_REG16(0x357a), 0x0000 },
	{ CCI_REG16(0x357c), 0x0005 },
	{ CCI_REG16(0x362e), 0x0010 },
	{ CCI_REG16(0x3630), 0x0020 },
	{ CCI_REG16(0x3646), 0x0020 },
	{ CCI_REG16(0x365a), 0x0020 },
	{ CCI_REG16(0x366e), 0x0020 },
	{ CCI_REG16(0x36a6), 0x007a },
	{ CCI_REG16(0x36a8), 0x0012 },
	{ CCI_REG16(0x36ac), 0x000c },
	{ CCI_REG16(0x3796), 0x000c },
	{ CCI_REG16(0x3798), 0x0010 },
	{ CCI_REG16(0x379c), 0x0010 },
	{ CCI_REG16(0x37aa), 0x0012 },
	{ CCI_REG16(0x37ac), 0x0012 },
	{ CCI_REG16(0x3b9e), 0x0004 },
	{ CCI_REG16(0x3ba0), 0x0004 },
	{ CCI_REG16(0x3bc6), 0x0004 },
	{ CCI_REG16(0x3bc8), 0x0004 },
	{ CCI_REG16(0x4d9e), 0x0068 },
	{ CCI_REG16(0x4da4), 0x0030 },
	{ CCI_REG16(0x4dda), 0x00c8 },
	{ CCI_REG16(0x4ddc), 0x0044 },
	{ CCI_REG16(0x4e02), 0x00dc },
	{ CCI_REG16(0x4e04), 0x00fd },
	{ CCI_REG16(0x4e2a), 0x0208 },
	{ CCI_REG16(0x4e2e), 0x00ad },
	{ CCI_REG16(0x6602), 0x000c },
	{ CCI_REG16(0x6616), 0x015d },
	{ CCI_REG16(0x662a), 0x0169 },
	{ CCI_REG16(0x663e), 0x02ba },
	{ CCI_REG16(0xa9e2), 0x0a00 },
	{ CCI_REG16(0xa9e4), 0x0000 },
	{ CCI_REG16(0xaaa8), 0x0080 },
	{ CCI_REG16(0xaaaa), 0x3bc0 },
	{ CCI_REG16(0xaa34), 0x040e },
	{ CCI_REG16(0xaa48), 0x0401 },
	{ CCI_REG16(0xaa52), 0x0200 },
	{ CCI_REG16(0xaa5c), 0x0204 },
	{ CCI_REG16(0xaa5e), 0x0404 },
	{ CCI_REG16(0xaa70), 0x0404 },
	{ CCI_REG16(0xaa86), 0x0b13 },
	{ CCI_REG16(0xaa8a), 0x0b0b },
	{ CCI_REG16(0xaad8), 0x4455 },
	{ CCI_REG16(0xaada), 0x34dd },
	{ CCI_REG16(0xaadc), 0xfc3f },
	{ CCI_REG16(0xaade), 0x4dd9 },
	{ CCI_REG16(0xaae2), 0x6281 },
	{ CCI_REG16(0xaae8), 0x0020 },
	{ CCI_REG16(0xaaf2), 0x0020 },
	{ CCI_REG16(0xab1a), 0x0000 },
	{ CCI_REG16(0xad6e), 0x6672 },
	{ CCI_REG16(0xad70), 0x3ed4 },
	{ CCI_REG16(0xad72), 0x1fc0 },
	{ CCI_REG16(0xad74), 0x4800 },
	{ CCI_REG16(0xad76), 0xdf6a },
	{ CCI_REG16(0xad7c), 0x06b8 },
	{ CCI_REG16(0xad7e), 0x0102 },
	{ CCI_REG16(0xadec), 0x0010 },
	{ CCI_REG16(0xadee), 0x0010 },
	{ CCI_REG16(0xadfe), 0x0020 },
	{ CCI_REG16(0xae00), 0x0026 },
	{ CCI_REG16(0xae08), 0x0100 },
	{ CCI_REG16(0xae18), 0x0000 },
	{ CCI_REG16(0xae1a), 0x0000 },
	{ CCI_REG16(0xae1c), 0x0000 },
	{ CCI_REG16(0xae1e), 0x0000 },
	{ CCI_REG16(0xae20), 0x0000 },
	{ CCI_REG16(0xae22), 0x0000 },
	{ CCI_REG16(0xae24), 0x0000 },
	{ CCI_REG16(0xae26), 0x0000 },
	{ CCI_REG16(0xae28), 0x0000 },
	{ CCI_REG16(0xae2a), 0x0000 },
	{ CCI_REG16(0xae2c), 0x0000 },
	{ CCI_REG16(0xae2e), 0x0000 },
	{ CCI_REG16(0x3462), 0x000a },
	{ CCI_REG16(0x6202), 0x01ab },
	{ CCI_REG16(0x62a2), 0x01ab },
	{ CCI_REG16(0x3454), 0x017d },
	{ CCI_REG16(0x3468), 0x000a },
	{ CCI_REG16(0x6208), 0x01ab },
	{ CCI_REG16(0x62a8), 0x01ab },
	{ CCI_REG16(0x3456), 0x017d },
	{ CCI_REG16(0x346a), 0x000a },
	{ CCI_REG16(0x620a), 0x01ab },
	{ CCI_REG16(0x62aa), 0x01ab },
	{ CCI_REG16(0x3466), 0x000a },
	{ CCI_REG16(0x6206), 0x01ab },
	{ CCI_REG16(0x62a6), 0x01ab },
	{ CCI_REG16(0xae30), 0x0000 },
	{ CCI_REG16(0xae32), 0x0000 },
	{ CCI_REG16(0xae34), 0x0000 },
	{ CCI_REG16(0xae36), 0x0000 },
	{ CCI_REG16(0xae38), 0x0000 },
	{ CCI_REG16(0xae3a), 0x0000 },
	{ CCI_REG16(0xae3c), 0x0000 },
	{ CCI_REG16(0xae3e), 0x0000 },
	{ CCI_REG16(0xae40), 0x0000 },
	{ CCI_REG16(0xae42), 0x0000 },
	{ CCI_REG16(0xae44), 0x4000 },
	{ CCI_REG16(0xae46), 0xee0c },
	{ CCI_REG16(0xae48), 0x4000 },
	{ CCI_REG16(0xae4a), 0xfdd2 },
	{ CCI_REG16(0xb408), 0x0100 },
	{ CCI_REG16(0xb422), 0x0000 },
	{ CCI_REG16(0xb4b6), 0xabe0 },
	{ CCI_REG16(0xb6ec), 0x0001 },
	{ CCI_REG16(0xb71c), 0x0000 },
	{ CCI_REG16(0xb726), 0x0180 },
	{ CCI_REG16(0xb728), 0x0180 },
	{ CCI_REG16(0xb750), 0x0001 },
	{ CCI_REG16(0xb780), 0x0000 },
	{ CCI_REG16(0xb782), 0x0000 },
	{ CCI_REG16(0xb784), 0x0000 },
	{ CCI_REG16(0xb928), 0x0022 },
	{ CCI_REG16(0xb938), 0x0001 },
	{ CCI_REG16(0xb960), 0x0000 },
	{ CCI_REG16(0xb976), 0x0001 },
	{ CCI_REG16(0xb978), 0x0000 },
	{ CCI_REG16(0xb98a), 0x0078 },
	{ CCI_REG16(0xb98c), 0x0001 },
	{ CCI_REG16(0xbd26), 0x06a4 },
	{ CCI_REG16(0xbd28), 0x06c0 },
	{ CCI_REG16(0xbd2c), 0x07ff },
	{ CCI_REG16(0xbd2e), 0x0700 },
	{ CCI_REG16(0xbd30), 0xff40 },
	{ CCI_REG16(0xbd32), 0xff40 },
	{ CCI_REG16(0xc740), 0x0080 },
	{ CCI_REG16(0xc74e), 0xff40 },
	{ CCI_REG16(0xc750), 0xff40 },
	{ CCI_REG16(0xc752), 0xff40 },
	{ CCI_REG16(0xc754), 0xff40 },
	{ CCI_REG16(0xc756), 0xff40 },
	{ CCI_REG16(0xc758), 0xff40 },
	{ CCI_REG16(0xc75a), 0xff40 },
	{ CCI_REG16(0xc75c), 0xff40 },
	{ CCI_REG16(0xc76e), 0x076c },
	{ CCI_REG16(0xc770), 0x049e },
	{ CCI_REG16(0xc77c), 0x0001 },
	{ CCI_REG16(0xc780), 0xff40 },
	{ CCI_REG16(0xc782), 0xff40 },
	{ CCI_REG16(0xc784), 0xff40 },
	{ CCI_REG16(0xc786), 0xff40 },
	{ CCI_REG16(0xc788), 0xff40 },
	{ CCI_REG16(0xc78a), 0xff40 },
	{ CCI_REG16(0xc78c), 0xff40 },
	{ CCI_REG16(0xc78e), 0xff40 },
	{ CCI_REG16(0xc7a0), 0x07f0 },
	{ CCI_REG16(0xc7a2), 0x0700 },
	{ CCI_REG16(0xc7ae), 0x0001 },
	{ CCI_REG16(0xcaaa), 0x0100 },
	{ CCI_REG16(0xcada), 0x0606 },
	{ CCI_REG16(0xcae8), 0x01e0 },
	{ CCI_REG16(0xcaea), 0x0c00 },
	{ CCI_REG16(0xcaec), 0x0010 },
	{ CCI_REG16(0xcb22), 0x0002 },
	{ CCI_REG16(0xcb2e), 0x0000 },
	{ CCI_REG16(0xcb30), 0x1fff },
	{ CCI_REG16(0xcb32), 0x0000 },
	{ CCI_REG16(0xcb34), 0x1fff },
	{ CCI_REG16(0xcf70), 0x0100 },
	{ CCI_REG16(0xcf72), 0x4000 },
	{ CCI_REG16(0xcf74), 0x1005 },
	{ CCI_REG16(0xcf76), 0x0fce },
	{ CCI_REG16(0xcf78), 0x0000 },
	{ CCI_REG16(0xcf7a), 0x0000 },
	{ CCI_REG16(0xcf7c), 0x0000 },
	{ CCI_REG16(0xcf7e), 0x0000 },
	{ CCI_REG16(0xcf98), 0x0100 },
	{ CCI_REG16(0xcf9a), 0x4000 },
	{ CCI_REG16(0xcf9c), 0x1005 },
	{ CCI_REG16(0xcf9e), 0x0fe0 },
	{ CCI_REG16(0xcfa0), 0x0000 },
	{ CCI_REG16(0xcfa2), 0x0000 },
	{ CCI_REG16(0xcfa4), 0x0000 },
	{ CCI_REG16(0xcfa6), 0x0000 },
	{ CCI_REG16(0xcfc0), 0x0100 },
	{ CCI_REG16(0xcfc2), 0x4000 },
	{ CCI_REG16(0xcfc4), 0x1010 },
	{ CCI_REG16(0xcfc6), 0x1000 },
	{ CCI_REG16(0xcfc8), 0x0000 },
	{ CCI_REG16(0xcfca), 0x0000 },
	{ CCI_REG16(0xcfcc), 0x0000 },
	{ CCI_REG16(0xcfce), 0x0000 },
	{ CCI_REG16(0xcfe8), 0x0100 },
	{ CCI_REG16(0xcfea), 0x4000 },
	{ CCI_REG16(0xcfec), 0x1005 },
	{ CCI_REG16(0xcfee), 0x0fce },
	{ CCI_REG16(0xcff0), 0x0000 },
	{ CCI_REG16(0xcff2), 0x0000 },
	{ CCI_REG16(0xcff4), 0x0000 },
	{ CCI_REG16(0xcff6), 0x0000 },
	{ CCI_REG16(0xd010), 0x0000 },
	{ CCI_REG16(0xd012), 0x0000 },
	{ CCI_REG16(0xd014), 0x0000 },
	{ CCI_REG16(0xd016), 0x0000 },
	{ CCI_REG16(0xd038), 0x0000 },
	{ CCI_REG16(0xd03a), 0x0000 },
	{ CCI_REG16(0xd03c), 0x0000 },
	{ CCI_REG16(0xd03e), 0x0000 },
	{ CCI_REG16(0xd060), 0x0000 },
	{ CCI_REG16(0xd062), 0x0000 },
	{ CCI_REG16(0xd064), 0x0000 },
	{ CCI_REG16(0xd066), 0x0000 },
	{ CCI_REG16(0xd088), 0x0000 },
	{ CCI_REG16(0xd08a), 0x0000 },
	{ CCI_REG16(0xd08c), 0x0000 },
	{ CCI_REG16(0xd08e), 0x0000 },
	{ CCI_REG16(0xd164), 0x0000 },
	{ CCI_REG16(0xd168), 0x0000 },
	{ CCI_REG16(0xd174), 0x0000 },
	{ CCI_REG16(0xd178), 0x0000 },
	{ CCI_REG16(0xd1da), 0x0014 },
	{ CCI_REG16(0xd1dc), 0x0000 },
	{ CCI_REG16(0xd1de), 0x0014 },
	{ CCI_REG16(0xd1e0), 0x0000 },
	{ CCI_REG16(0xd1e2), 0x0000 },
	{ CCI_REG16(0xd1e4), 0x0000 },
	{ CCI_REG16(0xd1e6), 0x0000 },
	{ CCI_REG16(0xd1e8), 0x0000 },
	{ CCI_REG16(0xd1ea), 0x0014 },
	{ CCI_REG16(0xd1ec), 0x0000 },
	{ CCI_REG16(0xd1ee), 0x0014 },
	{ CCI_REG16(0xd1f0), 0x0000 },
	{ CCI_REG16(0xd1f2), 0x0000 },
	{ CCI_REG16(0xd1f4), 0x0000 },
	{ CCI_REG16(0xd1f6), 0x0000 },
	{ CCI_REG16(0xd1f8), 0x0000 },
	{ CCI_REG16(0xd2dc), 0x0000 },
	{ CCI_REG16(0xd2e0), 0x0000 },
	{ CCI_REG16(0xd2ec), 0x0000 },
	{ CCI_REG16(0xd2f0), 0x0000 },
	{ CCI_REG16(0xd75e), 0x2000 },
	{ CCI_REG16(0xd762), 0x2000 },
	{ CCI_REG16(0xd768), 0x2000 },
	{ CCI_REG16(0xd76c), 0x2000 },
	{ CCI_REG16(0xd76e), 0x2000 },
	{ CCI_REG16(0xd772), 0x2000 },
	{ CCI_REG16(0xd778), 0x2000 },
	{ CCI_REG16(0xd77c), 0x2000 },
	{ CCI_REG16(0xda70), 0x0000 },
	{ CCI_REG16(0xe0e0), 0x0001 },
	{ CCI_REG16(0xe0ee), 0x07f8 },
	{ CCI_REG16(0xe0f0), 0x0600 },
	{ CCI_REG16(0xe8d8), 0xffff },
	{ CCI_REG16(0xe8dc), 0x0040 },
	{ CCI_REG16(0xe8de), 0x0040 },
	{ CCI_REG16(0xe8e4), 0x0000 },
	{ CCI_REG16(0xe8e6), 0x0000 },
	{ CCI_REG16(0xe8e8), 0x0000 },
	{ CCI_REG16(0xea60), 0x000c },
	{ CCI_REG16(0xea70), 0x0000 },
	{ CCI_REG16(0xea72), 0x0000 },
	{ CCI_REG16(0xea74), 0x0000 },
	{ CCI_REG16(0xea76), 0x0000 },
	{ CCI_REG16(0xea78), 0x0000 },
	{ CCI_REG16(0xea7a), 0x0000 },
	{ CCI_REG16(0xea7c), 0x0000 },
	{ CCI_REG16(0xea7e), 0x0020 },
	{ CCI_REG16(0xea80), 0x0020 },
	{ CCI_REG16(0xea82), 0x0020 },
	{ CCI_REG16(0xea84), 0x0020 },
	{ CCI_REG16(0xea86), 0x0020 },
	{ CCI_REG16(0xea88), 0x0020 },
	{ CCI_REG16(0xeb20), 0x0000 },
	{ CCI_REG16(0xeb2a), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x2001 },
	{ CCI_REG16(0x0896), 0x0080 },
	{ CCI_REG16(0x08aa), 0x0000 },
	{ CCI_REG16(0x08ac), 0xffff },
	{ CCI_REG16(0x08ae), 0x0206 },
	{ CCI_REG16(0x08b2), 0x0001 },
	{ CCI_REG16(0x08b8), 0x0080 },
	{ CCI_REG16(0x08c0), 0x0000 },
	{ CCI_REG16(0x08c2), 0x0020 },
	{ CCI_REG16(0x08c4), 0x0800 },
	{ CCI_REG16(0x0916), 0x1f98 },
	{ CCI_REG16(0x0918), 0x1fa0 },
	{ CCI_REG16(0x091a), 0x0006 },
	{ CCI_REG16(0x091e), 0x0008 },
	{ CCI_REG16(0x0924), 0x0000 },
	{ CCI_REG16(0x0926), 0x0080 },
	{ CCI_REG16(0x092c), 0x0080 },
	{ CCI_REG16(0x092e), 0x0000 },
	{ CCI_REG16(0x0930), 0xffff },
	{ CCI_REG16(0x1130), 0x0000 },
	{ CCI_REG16(0x156e), 0x0f85 },
	{ CCI_REG16(0x1570), 0x007b },
	{ CCI_REG16(0x1572), 0x007a },
	{ CCI_REG16(0x5670), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x2002 },
	{ CCI_REG16(0x812c), 0x0000 },
	{ CCI_REG16(0x812e), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0112), 0x0a0a },
	{ CCI_REG16(0x0118), 0x0000 },
	{ CCI_REG16(0x020c), 0x0000 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0270), 0x2b2b },
	{ CCI_REG16(0x0272), 0x2b10 },
	{ CCI_REG16(0x0310), 0x00ca },
	{ CCI_REG16(0x0340), 0x1b50 },
	{ CCI_REG16(0x0342), 0x23c0 },
	{ CCI_REG16(0x0344), 0x0020 },
	{ CCI_REG16(0x0346), 0x0040 },
	{ CCI_REG16(0x0348), 0x3fdf },
	{ CCI_REG16(0x034a), 0x187f },
	{ CCI_REG16(0x034c), 0x07f8 },
	{ CCI_REG16(0x034e), 0x05fc },
	{ CCI_REG16(0x0350), 0x0000 },
	{ CCI_REG16(0x0352), 0x000a },
	{ CCI_REG16(0x0380), 0x0002 },
	{ CCI_REG16(0x0382), 0x0006 },
	{ CCI_REG16(0x0384), 0x0002 },
	{ CCI_REG16(0x0386), 0x0006 },
	{ CCI_REG16(0x0720), 0x0001 },
	{ CCI_REG16(0x0722), 0x0000 },
	{ CCI_REG16(0x0728), 0x03f8 },
	{ CCI_REG16(0x072a), 0x017e },
	{ CCI_REG16(0x0900), 0x3344 },
	{ CCI_REG16(0x0b02), 0x0103 },
	{ CCI_REG16(0x0b08), 0x0001 },
	{ CCI_REG16(0x0b30), 0x00ff },
	{ CCI_REG16(0x6000), 0x0085 },
};

/*
 * is-cis-gn3-setA-19p2.h: sensor_gn3_setfile_A_4080x3060_60fps_R10 (415
 * writes); its line length, frame length and OP PLL are set again after it
 */
static const struct cci_reg_sequence s5kgn3_4080x3060_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x3656), 0x0006 },
	{ CCI_REG16(0xafb2), 0x0004 },
	{ CCI_REG16(0xafb4), 0x0003 },
	{ CCI_REG16(0xafc6), 0x0003 },
	{ CCI_REG16(0xafc8), 0x0003 },
	{ CCI_REG16(0xafca), 0x0003 },
	{ CCI_REG16(0xafcc), 0x0003 },
	{ CCI_REG16(0xafce), 0x0004 },
	{ CCI_REG16(0xcf80), 0x0000 },
	{ CCI_REG16(0xcf82), 0x0000 },
	{ CCI_REG16(0xcf84), 0x0000 },
	{ CCI_REG16(0xcf86), 0x0000 },
	{ CCI_REG16(0xcfa8), 0x0000 },
	{ CCI_REG16(0xcfaa), 0x0000 },
	{ CCI_REG16(0xcfac), 0x0000 },
	{ CCI_REG16(0xcfae), 0x0000 },
	{ CCI_REG16(0xcfd0), 0x0000 },
	{ CCI_REG16(0xcfd2), 0x0000 },
	{ CCI_REG16(0xcfd4), 0x0000 },
	{ CCI_REG16(0xcfd6), 0x0000 },
	{ CCI_REG16(0xcff8), 0x0000 },
	{ CCI_REG16(0xcffa), 0x0000 },
	{ CCI_REG16(0xcffc), 0x0000 },
	{ CCI_REG16(0xcffe), 0x0000 },
	{ CCI_REG16(0x2bc2), 0x0007 },
	{ CCI_REG16(0x2bca), 0x0007 },
	{ CCI_REG16(0x2c70), 0xa48b },
	{ CCI_REG16(0x2c72), 0xa48b },
	{ CCI_REG16(0x2c78), 0xa4ff },
	{ CCI_REG16(0x2c7a), 0xa4ff },
	{ CCI_REG16(0xb99e), 0x0001 },
	{ CCI_REG16(0xae68), 0x0003 },
	{ CCI_REG16(0xae6a), 0x0003 },
	{ CCI_REG16(0xae6c), 0x0003 },
	{ CCI_REG16(0xae6e), 0x0004 },
	{ CCI_REG16(0xae70), 0x0005 },
	{ CCI_REG16(0x0e72), 0x0000 },
	{ CCI_REG16(0x0e78), 0x0078 },
	{ CCI_REG16(0x0f76), 0x1560 },
	{ CCI_REG16(0x0e84), 0x0101 },
	{ CCI_REG16(0x2510), 0x0000 },
	{ CCI_REG16(0x2514), 0x0000 },
	{ CCI_REG16(0x251c), 0x0100 },
	{ CCI_REG16(0x2520), 0x0000 },
	{ CCI_REG16(0x2522), 0x0000 },
	{ CCI_REG16(0x2550), 0x0003 },
	{ CCI_REG16(0x2552), 0x0004 },
	{ CCI_REG16(0x25f0), 0x0010 },
	{ CCI_REG16(0x25f2), 0x0012 },
	{ CCI_REG16(0x25f8), 0x0010 },
	{ CCI_REG16(0x25fa), 0x0012 },
	{ CCI_REG16(0x26a0), 0x0720 },
	{ CCI_REG16(0x26a2), 0x0640 },
	{ CCI_REG16(0x26a6), 0xcc0e },
	{ CCI_REG16(0x2af0), 0x0101 },
	{ CCI_REG16(0x2b20), 0x8001 },
	{ CCI_REG16(0x2b22), 0x03c1 },
	{ CCI_REG16(0x2b28), 0x00c2 },
	{ CCI_REG16(0x2b2a), 0x0000 },
	{ CCI_REG16(0x2bc0), 0x0007 },
	{ CCI_REG16(0x2bc8), 0x0007 },
	{ CCI_REG16(0x2c90), 0x007f },
	{ CCI_REG16(0x2c92), 0x007f },
	{ CCI_REG16(0x2c98), 0x05dc },
	{ CCI_REG16(0x2c9a), 0x05dc },
	{ CCI_REG16(0x323e), 0x0101 },
	{ CCI_REG16(0x329a), 0x0001 },
	{ CCI_REG16(0x339e), 0x0054 },
	{ CCI_REG16(0x33a6), 0x0054 },
	{ CCI_REG16(0x33a8), 0x0054 },
	{ CCI_REG16(0x33c6), 0x0060 },
	{ CCI_REG16(0x33ce), 0x0060 },
	{ CCI_REG16(0x33d0), 0x0060 },
	{ CCI_REG16(0x34ee), 0x000a },
	{ CCI_REG16(0x34f0), 0x0001 },
	{ CCI_REG16(0x34f4), 0x0001 },
	{ CCI_REG16(0x3502), 0x0025 },
	{ CCI_REG16(0x3504), 0x0013 },
	{ CCI_REG16(0x3516), 0x0000 },
	{ CCI_REG16(0x3518), 0x0005 },
	{ CCI_REG16(0x352a), 0x0000 },
	{ CCI_REG16(0x352c), 0x0005 },
	{ CCI_REG16(0x353e), 0x0000 },
	{ CCI_REG16(0x3540), 0x0005 },
	{ CCI_REG16(0x3552), 0x0000 },
	{ CCI_REG16(0x3554), 0x0005 },
	{ CCI_REG16(0x3566), 0x0000 },
	{ CCI_REG16(0x3568), 0x0005 },
	{ CCI_REG16(0x357a), 0x0000 },
	{ CCI_REG16(0x357c), 0x0005 },
	{ CCI_REG16(0x362e), 0x0034 },
	{ CCI_REG16(0x3630), 0x0020 },
	{ CCI_REG16(0x3646), 0x0020 },
	{ CCI_REG16(0x365a), 0x0020 },
	{ CCI_REG16(0x366e), 0x0020 },
	{ CCI_REG16(0x36a6), 0x000c },
	{ CCI_REG16(0x36a8), 0x0012 },
	{ CCI_REG16(0x36ac), 0x000c },
	{ CCI_REG16(0x3796), 0x000c },
	{ CCI_REG16(0x3798), 0x0010 },
	{ CCI_REG16(0x379c), 0x0010 },
	{ CCI_REG16(0x37aa), 0x0012 },
	{ CCI_REG16(0x37ac), 0x0012 },
	{ CCI_REG16(0x3b9e), 0x0004 },
	{ CCI_REG16(0x3ba0), 0x0004 },
	{ CCI_REG16(0x3bc6), 0x0004 },
	{ CCI_REG16(0x3bc8), 0x0004 },
	{ CCI_REG16(0x4d9e), 0x0004 },
	{ CCI_REG16(0x4da4), 0x0030 },
	{ CCI_REG16(0x4dda), 0x0086 },
	{ CCI_REG16(0x4ddc), 0x0044 },
	{ CCI_REG16(0x4e02), 0x004d },
	{ CCI_REG16(0x4e04), 0x00fd },
	{ CCI_REG16(0x4e2a), 0x00e6 },
	{ CCI_REG16(0x4e2e), 0x00ad },
	{ CCI_REG16(0x6602), 0x000c },
	{ CCI_REG16(0x6616), 0x015d },
	{ CCI_REG16(0x662a), 0x0169 },
	{ CCI_REG16(0x663e), 0x02ba },
	{ CCI_REG16(0xa9e2), 0x0a00 },
	{ CCI_REG16(0xa9e4), 0x0000 },
	{ CCI_REG16(0xaaa8), 0x0080 },
	{ CCI_REG16(0xaaaa), 0x3bc0 },
	{ CCI_REG16(0xaa34), 0x0e0e },
	{ CCI_REG16(0xaa48), 0x0701 },
	{ CCI_REG16(0xaa52), 0x0200 },
	{ CCI_REG16(0xaa5c), 0x0204 },
	{ CCI_REG16(0xaa5e), 0x0404 },
	{ CCI_REG16(0xaa70), 0x0404 },
	{ CCI_REG16(0xaa86), 0x0b13 },
	{ CCI_REG16(0xaa8a), 0x0b0b },
	{ CCI_REG16(0xaad8), 0x445f },
	{ CCI_REG16(0xaada), 0x34dd },
	{ CCI_REG16(0xaadc), 0xfdbf },
	{ CCI_REG16(0xaade), 0x4dd9 },
	{ CCI_REG16(0xaae2), 0x6281 },
	{ CCI_REG16(0xaae8), 0x0020 },
	{ CCI_REG16(0xaaf2), 0x0020 },
	{ CCI_REG16(0xab1a), 0x0000 },
	{ CCI_REG16(0xad6e), 0x2672 },
	{ CCI_REG16(0xad70), 0x3ed4 },
	{ CCI_REG16(0xad72), 0x1fc2 },
	{ CCI_REG16(0xad74), 0x4c00 },
	{ CCI_REG16(0xad76), 0xdf6a },
	{ CCI_REG16(0xad7c), 0x06b8 },
	{ CCI_REG16(0xad7e), 0x0102 },
	{ CCI_REG16(0xadec), 0x0010 },
	{ CCI_REG16(0xadee), 0x0010 },
	{ CCI_REG16(0xadfe), 0x0010 },
	{ CCI_REG16(0xae00), 0x0016 },
	{ CCI_REG16(0xae08), 0x0100 },
	{ CCI_REG16(0xae18), 0x0000 },
	{ CCI_REG16(0xae1a), 0x0000 },
	{ CCI_REG16(0xae1c), 0x0000 },
	{ CCI_REG16(0xae1e), 0x0000 },
	{ CCI_REG16(0xae20), 0x4000 },
	{ CCI_REG16(0xae22), 0xee0c },
	{ CCI_REG16(0xae24), 0x4000 },
	{ CCI_REG16(0xae26), 0xfda0 },
	{ CCI_REG16(0xae28), 0x4000 },
	{ CCI_REG16(0xae2a), 0xfda2 },
	{ CCI_REG16(0xae2c), 0x0000 },
	{ CCI_REG16(0xae2e), 0x0000 },
	{ CCI_REG16(0x3462), 0x0048 },
	{ CCI_REG16(0x6202), 0x81e9 },
	{ CCI_REG16(0x62a2), 0x81e9 },
	{ CCI_REG16(0x3454), 0x017d },
	{ CCI_REG16(0x3468), 0x000a },
	{ CCI_REG16(0x6208), 0x01ab },
	{ CCI_REG16(0x62a8), 0x01ab },
	{ CCI_REG16(0x3456), 0x017d },
	{ CCI_REG16(0x346a), 0x000a },
	{ CCI_REG16(0x620a), 0x01ab },
	{ CCI_REG16(0x62aa), 0x01ab },
	{ CCI_REG16(0x3466), 0x000a },
	{ CCI_REG16(0x6206), 0x01ab },
	{ CCI_REG16(0x62a6), 0x01ab },
	{ CCI_REG16(0xae30), 0x0000 },
	{ CCI_REG16(0xae32), 0x0000 },
	{ CCI_REG16(0xae34), 0x0000 },
	{ CCI_REG16(0xae36), 0x0000 },
	{ CCI_REG16(0xae38), 0x0000 },
	{ CCI_REG16(0xae3a), 0x0000 },
	{ CCI_REG16(0xae3c), 0x0000 },
	{ CCI_REG16(0xae3e), 0x0000 },
	{ CCI_REG16(0xae40), 0x0000 },
	{ CCI_REG16(0xae42), 0x0000 },
	{ CCI_REG16(0xae44), 0x0000 },
	{ CCI_REG16(0xae46), 0x0000 },
	{ CCI_REG16(0xae48), 0x0000 },
	{ CCI_REG16(0xae4a), 0x0000 },
	{ CCI_REG16(0xb408), 0x0100 },
	{ CCI_REG16(0xb422), 0x0000 },
	{ CCI_REG16(0xb4b6), 0xabe0 },
	{ CCI_REG16(0xb6ec), 0x0001 },
	{ CCI_REG16(0xb71c), 0x0000 },
	{ CCI_REG16(0xb726), 0x0180 },
	{ CCI_REG16(0xb728), 0x0180 },
	{ CCI_REG16(0xb750), 0x0001 },
	{ CCI_REG16(0xb780), 0x0000 },
	{ CCI_REG16(0xb782), 0x0000 },
	{ CCI_REG16(0xb784), 0x0000 },
	{ CCI_REG16(0xb928), 0x0022 },
	{ CCI_REG16(0xb938), 0x0001 },
	{ CCI_REG16(0xb960), 0x0000 },
	{ CCI_REG16(0xb976), 0x0001 },
	{ CCI_REG16(0xb978), 0x0000 },
	{ CCI_REG16(0xb98a), 0x0078 },
	{ CCI_REG16(0xb98c), 0x0001 },
	{ CCI_REG16(0xbd26), 0x06a4 },
	{ CCI_REG16(0xbd28), 0x06c0 },
	{ CCI_REG16(0xbd2c), 0x07ff },
	{ CCI_REG16(0xbd2e), 0x0700 },
	{ CCI_REG16(0xbd30), 0xff40 },
	{ CCI_REG16(0xbd32), 0xff40 },
	{ CCI_REG16(0xc740), 0x0080 },
	{ CCI_REG16(0xc74e), 0xff40 },
	{ CCI_REG16(0xc750), 0xff40 },
	{ CCI_REG16(0xc752), 0xff40 },
	{ CCI_REG16(0xc754), 0xff40 },
	{ CCI_REG16(0xc756), 0xff40 },
	{ CCI_REG16(0xc758), 0xff40 },
	{ CCI_REG16(0xc75a), 0xff40 },
	{ CCI_REG16(0xc75c), 0xff40 },
	{ CCI_REG16(0xc76e), 0x076c },
	{ CCI_REG16(0xc770), 0x049e },
	{ CCI_REG16(0xc77c), 0x0001 },
	{ CCI_REG16(0xc780), 0xff40 },
	{ CCI_REG16(0xc782), 0xff40 },
	{ CCI_REG16(0xc784), 0xff40 },
	{ CCI_REG16(0xc786), 0xff40 },
	{ CCI_REG16(0xc788), 0xff40 },
	{ CCI_REG16(0xc78a), 0xff40 },
	{ CCI_REG16(0xc78c), 0xff40 },
	{ CCI_REG16(0xc78e), 0xff40 },
	{ CCI_REG16(0xc7a0), 0x07f0 },
	{ CCI_REG16(0xc7a2), 0x0700 },
	{ CCI_REG16(0xc7ae), 0x0001 },
	{ CCI_REG16(0xcaaa), 0x0100 },
	{ CCI_REG16(0xcada), 0x0606 },
	{ CCI_REG16(0xcae8), 0x01e0 },
	{ CCI_REG16(0xcaea), 0x0c00 },
	{ CCI_REG16(0xcaec), 0x0010 },
	{ CCI_REG16(0xcb22), 0x0002 },
	{ CCI_REG16(0xcb2e), 0x0010 },
	{ CCI_REG16(0xcb30), 0x001f },
	{ CCI_REG16(0xcb32), 0x1930 },
	{ CCI_REG16(0xcb34), 0x193f },
	{ CCI_REG16(0xcf70), 0x0100 },
	{ CCI_REG16(0xcf72), 0x03ff },
	{ CCI_REG16(0xcf74), 0x1000 },
	{ CCI_REG16(0xcf76), 0x1000 },
	{ CCI_REG16(0xcf78), 0x0400 },
	{ CCI_REG16(0xcf7a), 0x4000 },
	{ CCI_REG16(0xcf7c), 0x0fe0 },
	{ CCI_REG16(0xcf7e), 0x0fc0 },
	{ CCI_REG16(0xcf98), 0x0100 },
	{ CCI_REG16(0xcf9a), 0x03ff },
	{ CCI_REG16(0xcf9c), 0x1000 },
	{ CCI_REG16(0xcf9e), 0x1000 },
	{ CCI_REG16(0xcfa0), 0x0400 },
	{ CCI_REG16(0xcfa2), 0x4000 },
	{ CCI_REG16(0xcfa4), 0x1008 },
	{ CCI_REG16(0xcfa6), 0x0fe8 },
	{ CCI_REG16(0xcfc0), 0x0100 },
	{ CCI_REG16(0xcfc2), 0x03ff },
	{ CCI_REG16(0xcfc4), 0x1000 },
	{ CCI_REG16(0xcfc6), 0x1000 },
	{ CCI_REG16(0xcfc8), 0x0400 },
	{ CCI_REG16(0xcfca), 0x4000 },
	{ CCI_REG16(0xcfcc), 0x1008 },
	{ CCI_REG16(0xcfce), 0x0fe8 },
	{ CCI_REG16(0xcfe8), 0x0100 },
	{ CCI_REG16(0xcfea), 0x03ff },
	{ CCI_REG16(0xcfec), 0x1000 },
	{ CCI_REG16(0xcfee), 0x1000 },
	{ CCI_REG16(0xcff0), 0x0400 },
	{ CCI_REG16(0xcff2), 0x4000 },
	{ CCI_REG16(0xcff4), 0x0fe0 },
	{ CCI_REG16(0xcff6), 0x0fc0 },
	{ CCI_REG16(0xd010), 0x0000 },
	{ CCI_REG16(0xd012), 0x0000 },
	{ CCI_REG16(0xd014), 0x0000 },
	{ CCI_REG16(0xd016), 0x0000 },
	{ CCI_REG16(0xd038), 0x0000 },
	{ CCI_REG16(0xd03a), 0x0000 },
	{ CCI_REG16(0xd03c), 0x0000 },
	{ CCI_REG16(0xd03e), 0x0000 },
	{ CCI_REG16(0xd060), 0x0000 },
	{ CCI_REG16(0xd062), 0x0000 },
	{ CCI_REG16(0xd064), 0x0000 },
	{ CCI_REG16(0xd066), 0x0000 },
	{ CCI_REG16(0xd088), 0x0000 },
	{ CCI_REG16(0xd08a), 0x0000 },
	{ CCI_REG16(0xd08c), 0x0000 },
	{ CCI_REG16(0xd08e), 0x0000 },
	{ CCI_REG16(0xd164), 0x0000 },
	{ CCI_REG16(0xd168), 0x0000 },
	{ CCI_REG16(0xd174), 0x0000 },
	{ CCI_REG16(0xd178), 0x0000 },
	{ CCI_REG16(0xd1da), 0x001f },
	{ CCI_REG16(0xd1dc), 0x0000 },
	{ CCI_REG16(0xd1de), 0x001d },
	{ CCI_REG16(0xd1e0), 0x0000 },
	{ CCI_REG16(0xd1e2), 0x0000 },
	{ CCI_REG16(0xd1e4), 0x0000 },
	{ CCI_REG16(0xd1e6), 0x0000 },
	{ CCI_REG16(0xd1e8), 0x0000 },
	{ CCI_REG16(0xd1ea), 0x0020 },
	{ CCI_REG16(0xd1ec), 0x0000 },
	{ CCI_REG16(0xd1ee), 0x001f },
	{ CCI_REG16(0xd1f0), 0x0000 },
	{ CCI_REG16(0xd1f2), 0x0000 },
	{ CCI_REG16(0xd1f4), 0x0000 },
	{ CCI_REG16(0xd1f6), 0x0000 },
	{ CCI_REG16(0xd1f8), 0x0000 },
	{ CCI_REG16(0xd2dc), 0x0008 },
	{ CCI_REG16(0xd2e0), 0x0008 },
	{ CCI_REG16(0xd2ec), 0x0008 },
	{ CCI_REG16(0xd2f0), 0x0008 },
	{ CCI_REG16(0xd75e), 0x2000 },
	{ CCI_REG16(0xd762), 0x2000 },
	{ CCI_REG16(0xd768), 0x2000 },
	{ CCI_REG16(0xd76c), 0x2000 },
	{ CCI_REG16(0xd76e), 0x2000 },
	{ CCI_REG16(0xd772), 0x2000 },
	{ CCI_REG16(0xd778), 0x2000 },
	{ CCI_REG16(0xd77c), 0x2000 },
	{ CCI_REG16(0xda70), 0x0000 },
	{ CCI_REG16(0xe0e0), 0x0001 },
	{ CCI_REG16(0xe0ee), 0x0ff0 },
	{ CCI_REG16(0xe0f0), 0x0c00 },
	{ CCI_REG16(0xe8d8), 0xffff },
	{ CCI_REG16(0xe8dc), 0x0040 },
	{ CCI_REG16(0xe8de), 0x0040 },
	{ CCI_REG16(0xe8e4), 0x0000 },
	{ CCI_REG16(0xe8e6), 0x0000 },
	{ CCI_REG16(0xe8e8), 0x0000 },
	{ CCI_REG16(0xea60), 0x0018 },
	{ CCI_REG16(0xea70), 0x0100 },
	{ CCI_REG16(0xea72), 0xffc8 },
	{ CCI_REG16(0xea74), 0xffc8 },
	{ CCI_REG16(0xea76), 0x0028 },
	{ CCI_REG16(0xea78), 0x0028 },
	{ CCI_REG16(0xea7a), 0x0000 },
	{ CCI_REG16(0xea7c), 0x0000 },
	{ CCI_REG16(0xea7e), 0x0002 },
	{ CCI_REG16(0xea80), 0x0002 },
	{ CCI_REG16(0xea82), 0xfffe },
	{ CCI_REG16(0xea84), 0xfffe },
	{ CCI_REG16(0xea86), 0x0000 },
	{ CCI_REG16(0xea88), 0x0000 },
	{ CCI_REG16(0xeb20), 0x0000 },
	{ CCI_REG16(0xeb2a), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x2001 },
	{ CCI_REG16(0x0896), 0x0080 },
	{ CCI_REG16(0x08aa), 0x0000 },
	{ CCI_REG16(0x08ac), 0xffff },
	{ CCI_REG16(0x08ae), 0x0206 },
	{ CCI_REG16(0x08b2), 0x0001 },
	{ CCI_REG16(0x08b8), 0x0080 },
	{ CCI_REG16(0x08c0), 0x0000 },
	{ CCI_REG16(0x08c2), 0x0020 },
	{ CCI_REG16(0x08c4), 0x0800 },
	{ CCI_REG16(0x0916), 0x1f98 },
	{ CCI_REG16(0x0918), 0x1fa0 },
	{ CCI_REG16(0x091a), 0x0006 },
	{ CCI_REG16(0x091e), 0x0008 },
	{ CCI_REG16(0x0924), 0x0000 },
	{ CCI_REG16(0x0926), 0x0080 },
	{ CCI_REG16(0x092c), 0x0080 },
	{ CCI_REG16(0x092e), 0x0000 },
	{ CCI_REG16(0x0930), 0xffff },
	{ CCI_REG16(0x1130), 0x0000 },
	{ CCI_REG16(0x156e), 0x0f85 },
	{ CCI_REG16(0x1570), 0x007b },
	{ CCI_REG16(0x1572), 0x007a },
	{ CCI_REG16(0x5670), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x2002 },
	{ CCI_REG16(0x812c), 0x0000 },
	{ CCI_REG16(0x812e), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0112), 0x0a0a },
	{ CCI_REG16(0x0118), 0x0000 },
	{ CCI_REG16(0x020c), 0x0000 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0270), 0x2b2b },
	{ CCI_REG16(0x0272), 0x2b10 },
	{ CCI_REG16(0x0310), 0x0103 },
	{ CCI_REG16(0x0340), 0x16d4 },
	{ CCI_REG16(0x0342), 0x1560 },
	{ CCI_REG16(0x0344), 0x0020 },
	{ CCI_REG16(0x0346), 0x0040 },
	{ CCI_REG16(0x0348), 0x3fdf },
	{ CCI_REG16(0x034a), 0x187f },
	{ CCI_REG16(0x034c), 0x0ff0 },
	{ CCI_REG16(0x034e), 0x0bf4 },
	{ CCI_REG16(0x0350), 0x0000 },
	{ CCI_REG16(0x0352), 0x0016 },
	{ CCI_REG16(0x0380), 0x0002 },
	{ CCI_REG16(0x0382), 0x0002 },
	{ CCI_REG16(0x0384), 0x0002 },
	{ CCI_REG16(0x0386), 0x0002 },
	{ CCI_REG16(0x0720), 0x0001 },
	{ CCI_REG16(0x0722), 0x0000 },
	{ CCI_REG16(0x0728), 0x07f8 },
	{ CCI_REG16(0x072a), 0x02fc },
	{ CCI_REG16(0x0900), 0x2222 },
	{ CCI_REG16(0x0b02), 0x0103 },
	{ CCI_REG16(0x0b08), 0x0001 },
	{ CCI_REG16(0x0b30), 0x00ff },
	{ CCI_REG16(0x6000), 0x0085 },
};

/*
 * is-cis-gn3-setA-19p2.h: sensor_gn3_setfile_A_8160x6120_27fps (415
 * writes), full resolution with the sensor's remosaic to Bayer
 */
static const struct cci_reg_sequence s5kgn3_8160x6120_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x3656), 0x0020 },
	{ CCI_REG16(0xafb2), 0x0004 },
	{ CCI_REG16(0xafb4), 0x0003 },
	{ CCI_REG16(0xafc6), 0x0003 },
	{ CCI_REG16(0xafc8), 0x0003 },
	{ CCI_REG16(0xafca), 0x0003 },
	{ CCI_REG16(0xafcc), 0x0003 },
	{ CCI_REG16(0xafce), 0x0004 },
	{ CCI_REG16(0xcf80), 0x0000 },
	{ CCI_REG16(0xcf82), 0x0000 },
	{ CCI_REG16(0xcf84), 0x0000 },
	{ CCI_REG16(0xcf86), 0x0000 },
	{ CCI_REG16(0xcfa8), 0x0000 },
	{ CCI_REG16(0xcfaa), 0x0000 },
	{ CCI_REG16(0xcfac), 0x0000 },
	{ CCI_REG16(0xcfae), 0x0000 },
	{ CCI_REG16(0xcfd0), 0x0000 },
	{ CCI_REG16(0xcfd2), 0x0000 },
	{ CCI_REG16(0xcfd4), 0x0000 },
	{ CCI_REG16(0xcfd6), 0x0000 },
	{ CCI_REG16(0xcff8), 0x0000 },
	{ CCI_REG16(0xcffa), 0x0000 },
	{ CCI_REG16(0xcffc), 0x0000 },
	{ CCI_REG16(0xcffe), 0x0000 },
	{ CCI_REG16(0x2bc2), 0x0007 },
	{ CCI_REG16(0x2bca), 0x0007 },
	{ CCI_REG16(0x2c70), 0xa48b },
	{ CCI_REG16(0x2c72), 0xa48b },
	{ CCI_REG16(0x2c78), 0xa4ff },
	{ CCI_REG16(0x2c7a), 0xa4ff },
	{ CCI_REG16(0xb99e), 0x0001 },
	{ CCI_REG16(0xae68), 0x0003 },
	{ CCI_REG16(0xae6a), 0x0003 },
	{ CCI_REG16(0xae6c), 0x0003 },
	{ CCI_REG16(0xae6e), 0x0004 },
	{ CCI_REG16(0xae70), 0x0005 },
	{ CCI_REG16(0x0e72), 0x0000 },
	{ CCI_REG16(0x0e78), 0x003c },
	{ CCI_REG16(0x0f76), 0x2ac0 },
	{ CCI_REG16(0x0e84), 0x0101 },
	{ CCI_REG16(0x2510), 0x0000 },
	{ CCI_REG16(0x2514), 0x0000 },
	{ CCI_REG16(0x251c), 0x0000 },
	{ CCI_REG16(0x2520), 0x0001 },
	{ CCI_REG16(0x2522), 0x0000 },
	{ CCI_REG16(0x2550), 0x0002 },
	{ CCI_REG16(0x2552), 0x0003 },
	{ CCI_REG16(0x25f0), 0x0010 },
	{ CCI_REG16(0x25f2), 0x0012 },
	{ CCI_REG16(0x25f8), 0x0010 },
	{ CCI_REG16(0x25fa), 0x0012 },
	{ CCI_REG16(0x26a0), 0x0720 },
	{ CCI_REG16(0x26a2), 0x0640 },
	{ CCI_REG16(0x26a6), 0xcc0e },
	{ CCI_REG16(0x2af0), 0x0101 },
	{ CCI_REG16(0x2b20), 0x03c1 },
	{ CCI_REG16(0x2b22), 0x03c1 },
	{ CCI_REG16(0x2b28), 0x0000 },
	{ CCI_REG16(0x2b2a), 0x0000 },
	{ CCI_REG16(0x2bc0), 0x0006 },
	{ CCI_REG16(0x2bc8), 0x0006 },
	{ CCI_REG16(0x2c90), 0x007f },
	{ CCI_REG16(0x2c92), 0x007f },
	{ CCI_REG16(0x2c98), 0x0bb8 },
	{ CCI_REG16(0x2c9a), 0x0bb8 },
	{ CCI_REG16(0x323e), 0x0100 },
	{ CCI_REG16(0x329a), 0x0001 },
	{ CCI_REG16(0x339e), 0x0054 },
	{ CCI_REG16(0x33a6), 0x0054 },
	{ CCI_REG16(0x33a8), 0x0054 },
	{ CCI_REG16(0x33c6), 0x0060 },
	{ CCI_REG16(0x33ce), 0x0060 },
	{ CCI_REG16(0x33d0), 0x0060 },
	{ CCI_REG16(0x34ee), 0x000a },
	{ CCI_REG16(0x34f0), 0x0001 },
	{ CCI_REG16(0x34f4), 0x0001 },
	{ CCI_REG16(0x3502), 0x0025 },
	{ CCI_REG16(0x3504), 0x0013 },
	{ CCI_REG16(0x3516), 0x0000 },
	{ CCI_REG16(0x3518), 0x0005 },
	{ CCI_REG16(0x352a), 0x0000 },
	{ CCI_REG16(0x352c), 0x0005 },
	{ CCI_REG16(0x353e), 0x0000 },
	{ CCI_REG16(0x3540), 0x0005 },
	{ CCI_REG16(0x3552), 0x0000 },
	{ CCI_REG16(0x3554), 0x0005 },
	{ CCI_REG16(0x3566), 0x0000 },
	{ CCI_REG16(0x3568), 0x0005 },
	{ CCI_REG16(0x357a), 0x0000 },
	{ CCI_REG16(0x357c), 0x0005 },
	{ CCI_REG16(0x362e), 0x0010 },
	{ CCI_REG16(0x3630), 0x0020 },
	{ CCI_REG16(0x3646), 0x0020 },
	{ CCI_REG16(0x365a), 0x0020 },
	{ CCI_REG16(0x366e), 0x0020 },
	{ CCI_REG16(0x36a6), 0x000c },
	{ CCI_REG16(0x36a8), 0x0012 },
	{ CCI_REG16(0x36ac), 0x000c },
	{ CCI_REG16(0x3796), 0x000c },
	{ CCI_REG16(0x3798), 0x0010 },
	{ CCI_REG16(0x379c), 0x0010 },
	{ CCI_REG16(0x37aa), 0x0014 },
	{ CCI_REG16(0x37ac), 0x0012 },
	{ CCI_REG16(0x3b9e), 0x0004 },
	{ CCI_REG16(0x3ba0), 0x0004 },
	{ CCI_REG16(0x3bc6), 0x0004 },
	{ CCI_REG16(0x3bc8), 0x0004 },
	{ CCI_REG16(0x4d9e), 0x0030 },
	{ CCI_REG16(0x4da4), 0x0030 },
	{ CCI_REG16(0x4dda), 0x0030 },
	{ CCI_REG16(0x4ddc), 0x0044 },
	{ CCI_REG16(0x4e02), 0x0057 },
	{ CCI_REG16(0x4e04), 0x00fd },
	{ CCI_REG16(0x4e2a), 0x0104 },
	{ CCI_REG16(0x4e2e), 0x00ad },
	{ CCI_REG16(0x6602), 0x000c },
	{ CCI_REG16(0x6616), 0x015d },
	{ CCI_REG16(0x662a), 0x0169 },
	{ CCI_REG16(0x663e), 0x02ba },
	{ CCI_REG16(0xa9e2), 0x0a00 },
	{ CCI_REG16(0xa9e4), 0x0000 },
	{ CCI_REG16(0xaaa8), 0x0080 },
	{ CCI_REG16(0xaaaa), 0x3bc0 },
	{ CCI_REG16(0xaa34), 0x0e0e },
	{ CCI_REG16(0xaa48), 0x0701 },
	{ CCI_REG16(0xaa52), 0x0000 },
	{ CCI_REG16(0xaa5c), 0x0004 },
	{ CCI_REG16(0xaa5e), 0x0404 },
	{ CCI_REG16(0xaa70), 0x0004 },
	{ CCI_REG16(0xaa86), 0x0b13 },
	{ CCI_REG16(0xaa8a), 0x0b0b },
	{ CCI_REG16(0xaad8), 0x445f },
	{ CCI_REG16(0xaada), 0x34dd },
	{ CCI_REG16(0xaadc), 0xfc9f },
	{ CCI_REG16(0xaade), 0x4dd9 },
	{ CCI_REG16(0xaae2), 0x6281 },
	{ CCI_REG16(0xaae8), 0x0020 },
	{ CCI_REG16(0xaaf2), 0x0020 },
	{ CCI_REG16(0xab1a), 0x0000 },
	{ CCI_REG16(0xad6e), 0x2672 },
	{ CCI_REG16(0xad70), 0x3ed4 },
	{ CCI_REG16(0xad72), 0x1fc0 },
	{ CCI_REG16(0xad74), 0x5800 },
	{ CCI_REG16(0xad76), 0xdf6a },
	{ CCI_REG16(0xad7c), 0x06b8 },
	{ CCI_REG16(0xad7e), 0x0102 },
	{ CCI_REG16(0xadec), 0x0010 },
	{ CCI_REG16(0xadee), 0x0010 },
	{ CCI_REG16(0xadfe), 0x0020 },
	{ CCI_REG16(0xae00), 0x0026 },
	{ CCI_REG16(0xae08), 0x0100 },
	{ CCI_REG16(0xae18), 0x4000 },
	{ CCI_REG16(0xae1a), 0xee0c },
	{ CCI_REG16(0xae1c), 0x4000 },
	{ CCI_REG16(0xae1e), 0xfdd2 },
	{ CCI_REG16(0xae20), 0x0000 },
	{ CCI_REG16(0xae22), 0x0000 },
	{ CCI_REG16(0xae24), 0x0000 },
	{ CCI_REG16(0xae26), 0x0000 },
	{ CCI_REG16(0xae28), 0x0000 },
	{ CCI_REG16(0xae2a), 0x0000 },
	{ CCI_REG16(0xae2c), 0x0000 },
	{ CCI_REG16(0xae2e), 0x0000 },
	{ CCI_REG16(0x3462), 0x000a },
	{ CCI_REG16(0x6202), 0x01ab },
	{ CCI_REG16(0x62a2), 0x01ab },
	{ CCI_REG16(0x3454), 0x017d },
	{ CCI_REG16(0x3468), 0x000a },
	{ CCI_REG16(0x6208), 0x01ab },
	{ CCI_REG16(0x62a8), 0x01ab },
	{ CCI_REG16(0x3456), 0x017d },
	{ CCI_REG16(0x346a), 0x000a },
	{ CCI_REG16(0x620a), 0x01ab },
	{ CCI_REG16(0x62aa), 0x01ab },
	{ CCI_REG16(0x3466), 0x000a },
	{ CCI_REG16(0x6206), 0x01ab },
	{ CCI_REG16(0x62a6), 0x01ab },
	{ CCI_REG16(0xae30), 0x0000 },
	{ CCI_REG16(0xae32), 0x0000 },
	{ CCI_REG16(0xae34), 0x0000 },
	{ CCI_REG16(0xae36), 0x0000 },
	{ CCI_REG16(0xae38), 0x0000 },
	{ CCI_REG16(0xae3a), 0x0000 },
	{ CCI_REG16(0xae3c), 0x0000 },
	{ CCI_REG16(0xae3e), 0x0000 },
	{ CCI_REG16(0xae40), 0x0000 },
	{ CCI_REG16(0xae42), 0x0000 },
	{ CCI_REG16(0xae44), 0x0000 },
	{ CCI_REG16(0xae46), 0x0000 },
	{ CCI_REG16(0xae48), 0x0000 },
	{ CCI_REG16(0xae4a), 0x0000 },
	{ CCI_REG16(0xb408), 0x0000 },
	{ CCI_REG16(0xb422), 0x0100 },
	{ CCI_REG16(0xb4b6), 0x0000 },
	{ CCI_REG16(0xb6ec), 0x0001 },
	{ CCI_REG16(0xb71c), 0x0000 },
	{ CCI_REG16(0xb726), 0x0180 },
	{ CCI_REG16(0xb728), 0x0180 },
	{ CCI_REG16(0xb750), 0x0001 },
	{ CCI_REG16(0xb780), 0x0000 },
	{ CCI_REG16(0xb782), 0x0000 },
	{ CCI_REG16(0xb784), 0x0000 },
	{ CCI_REG16(0xb928), 0x0011 },
	{ CCI_REG16(0xb938), 0x0038 },
	{ CCI_REG16(0xb960), 0x0001 },
	{ CCI_REG16(0xb976), 0x0000 },
	{ CCI_REG16(0xb978), 0x0000 },
	{ CCI_REG16(0xb98a), 0x0001 },
	{ CCI_REG16(0xb98c), 0x0001 },
	{ CCI_REG16(0xbd26), 0x06a4 },
	{ CCI_REG16(0xbd28), 0x06c0 },
	{ CCI_REG16(0xbd2c), 0x07ff },
	{ CCI_REG16(0xbd2e), 0x0700 },
	{ CCI_REG16(0xbd30), 0xff40 },
	{ CCI_REG16(0xbd32), 0xff40 },
	{ CCI_REG16(0xc740), 0x0080 },
	{ CCI_REG16(0xc74e), 0xff40 },
	{ CCI_REG16(0xc750), 0xff40 },
	{ CCI_REG16(0xc752), 0xff40 },
	{ CCI_REG16(0xc754), 0xff40 },
	{ CCI_REG16(0xc756), 0xff40 },
	{ CCI_REG16(0xc758), 0xff40 },
	{ CCI_REG16(0xc75a), 0xff40 },
	{ CCI_REG16(0xc75c), 0xff40 },
	{ CCI_REG16(0xc76e), 0x076c },
	{ CCI_REG16(0xc770), 0x049e },
	{ CCI_REG16(0xc77c), 0x0001 },
	{ CCI_REG16(0xc780), 0xff40 },
	{ CCI_REG16(0xc782), 0xff40 },
	{ CCI_REG16(0xc784), 0xff40 },
	{ CCI_REG16(0xc786), 0xff40 },
	{ CCI_REG16(0xc788), 0xff40 },
	{ CCI_REG16(0xc78a), 0xff40 },
	{ CCI_REG16(0xc78c), 0xff40 },
	{ CCI_REG16(0xc78e), 0xff40 },
	{ CCI_REG16(0xc7a0), 0x07f0 },
	{ CCI_REG16(0xc7a2), 0x0700 },
	{ CCI_REG16(0xc7ae), 0x0001 },
	{ CCI_REG16(0xcaaa), 0x0100 },
	{ CCI_REG16(0xcada), 0x0606 },
	{ CCI_REG16(0xcae8), 0x01e0 },
	{ CCI_REG16(0xcaea), 0x0c00 },
	{ CCI_REG16(0xcaec), 0x0010 },
	{ CCI_REG16(0xcb22), 0x0002 },
	{ CCI_REG16(0xcb2e), 0x0000 },
	{ CCI_REG16(0xcb30), 0x1fff },
	{ CCI_REG16(0xcb32), 0x0000 },
	{ CCI_REG16(0xcb34), 0x1fff },
	{ CCI_REG16(0xcf70), 0x0100 },
	{ CCI_REG16(0xcf72), 0x1000 },
	{ CCI_REG16(0xcf74), 0x1000 },
	{ CCI_REG16(0xcf76), 0x0fe0 },
	{ CCI_REG16(0xcf78), 0x0000 },
	{ CCI_REG16(0xcf7a), 0x0000 },
	{ CCI_REG16(0xcf7c), 0x0000 },
	{ CCI_REG16(0xcf7e), 0x0000 },
	{ CCI_REG16(0xcf98), 0x0100 },
	{ CCI_REG16(0xcf9a), 0x1000 },
	{ CCI_REG16(0xcf9c), 0x1000 },
	{ CCI_REG16(0xcf9e), 0x0fe0 },
	{ CCI_REG16(0xcfa0), 0x0000 },
	{ CCI_REG16(0xcfa2), 0x0000 },
	{ CCI_REG16(0xcfa4), 0x0000 },
	{ CCI_REG16(0xcfa6), 0x0000 },
	{ CCI_REG16(0xcfc0), 0x0100 },
	{ CCI_REG16(0xcfc2), 0x1000 },
	{ CCI_REG16(0xcfc4), 0x1000 },
	{ CCI_REG16(0xcfc6), 0x0fe0 },
	{ CCI_REG16(0xcfc8), 0x0000 },
	{ CCI_REG16(0xcfca), 0x0000 },
	{ CCI_REG16(0xcfcc), 0x0000 },
	{ CCI_REG16(0xcfce), 0x0000 },
	{ CCI_REG16(0xcfe8), 0x0100 },
	{ CCI_REG16(0xcfea), 0x1000 },
	{ CCI_REG16(0xcfec), 0x1000 },
	{ CCI_REG16(0xcfee), 0x0fe0 },
	{ CCI_REG16(0xcff0), 0x0000 },
	{ CCI_REG16(0xcff2), 0x0000 },
	{ CCI_REG16(0xcff4), 0x0000 },
	{ CCI_REG16(0xcff6), 0x0000 },
	{ CCI_REG16(0xd010), 0x0000 },
	{ CCI_REG16(0xd012), 0x0000 },
	{ CCI_REG16(0xd014), 0x0000 },
	{ CCI_REG16(0xd016), 0x0000 },
	{ CCI_REG16(0xd038), 0x0000 },
	{ CCI_REG16(0xd03a), 0x0000 },
	{ CCI_REG16(0xd03c), 0x0000 },
	{ CCI_REG16(0xd03e), 0x0000 },
	{ CCI_REG16(0xd060), 0x0000 },
	{ CCI_REG16(0xd062), 0x0000 },
	{ CCI_REG16(0xd064), 0x0000 },
	{ CCI_REG16(0xd066), 0x0000 },
	{ CCI_REG16(0xd088), 0x0000 },
	{ CCI_REG16(0xd08a), 0x0000 },
	{ CCI_REG16(0xd08c), 0x0000 },
	{ CCI_REG16(0xd08e), 0x0000 },
	{ CCI_REG16(0xd164), 0x0000 },
	{ CCI_REG16(0xd168), 0x0000 },
	{ CCI_REG16(0xd174), 0x0000 },
	{ CCI_REG16(0xd178), 0x0000 },
	{ CCI_REG16(0xd1da), 0x001a },
	{ CCI_REG16(0xd1dc), 0x001a },
	{ CCI_REG16(0xd1de), 0x001a },
	{ CCI_REG16(0xd1e0), 0x001a },
	{ CCI_REG16(0xd1e2), 0x001a },
	{ CCI_REG16(0xd1e4), 0x001a },
	{ CCI_REG16(0xd1e6), 0x001a },
	{ CCI_REG16(0xd1e8), 0x001a },
	{ CCI_REG16(0xd1ea), 0x001a },
	{ CCI_REG16(0xd1ec), 0x001a },
	{ CCI_REG16(0xd1ee), 0x001a },
	{ CCI_REG16(0xd1f0), 0x001a },
	{ CCI_REG16(0xd1f2), 0x001a },
	{ CCI_REG16(0xd1f4), 0x001a },
	{ CCI_REG16(0xd1f6), 0x001a },
	{ CCI_REG16(0xd1f8), 0x001a },
	{ CCI_REG16(0xd2dc), 0x0000 },
	{ CCI_REG16(0xd2e0), 0x0000 },
	{ CCI_REG16(0xd2ec), 0x0000 },
	{ CCI_REG16(0xd2f0), 0x0000 },
	{ CCI_REG16(0xd75e), 0x2000 },
	{ CCI_REG16(0xd762), 0x2000 },
	{ CCI_REG16(0xd768), 0x2000 },
	{ CCI_REG16(0xd76c), 0x2000 },
	{ CCI_REG16(0xd76e), 0x2000 },
	{ CCI_REG16(0xd772), 0x2000 },
	{ CCI_REG16(0xd778), 0x2000 },
	{ CCI_REG16(0xd77c), 0x2000 },
	{ CCI_REG16(0xda70), 0x03c0 },
	{ CCI_REG16(0xe0e0), 0x0001 },
	{ CCI_REG16(0xe0ee), 0x1fe0 },
	{ CCI_REG16(0xe0f0), 0x1800 },
	{ CCI_REG16(0xe8d8), 0xffff },
	{ CCI_REG16(0xe8dc), 0x0040 },
	{ CCI_REG16(0xe8de), 0x0040 },
	{ CCI_REG16(0xe8e4), 0x0000 },
	{ CCI_REG16(0xe8e6), 0x0000 },
	{ CCI_REG16(0xe8e8), 0x0000 },
	{ CCI_REG16(0xea60), 0x0018 },
	{ CCI_REG16(0xea70), 0x0000 },
	{ CCI_REG16(0xea72), 0x0000 },
	{ CCI_REG16(0xea74), 0x0000 },
	{ CCI_REG16(0xea76), 0x0000 },
	{ CCI_REG16(0xea78), 0x0000 },
	{ CCI_REG16(0xea7a), 0x0000 },
	{ CCI_REG16(0xea7c), 0x0000 },
	{ CCI_REG16(0xea7e), 0x0020 },
	{ CCI_REG16(0xea80), 0x0020 },
	{ CCI_REG16(0xea82), 0x0020 },
	{ CCI_REG16(0xea84), 0x0020 },
	{ CCI_REG16(0xea86), 0x0020 },
	{ CCI_REG16(0xea88), 0x0020 },
	{ CCI_REG16(0xeb20), 0x0000 },
	{ CCI_REG16(0xeb2a), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x2001 },
	{ CCI_REG16(0x0896), 0x0080 },
	{ CCI_REG16(0x08aa), 0x0000 },
	{ CCI_REG16(0x08ac), 0xffff },
	{ CCI_REG16(0x08ae), 0x0206 },
	{ CCI_REG16(0x08b2), 0x0001 },
	{ CCI_REG16(0x08b8), 0x0080 },
	{ CCI_REG16(0x08c0), 0x0000 },
	{ CCI_REG16(0x08c2), 0x0020 },
	{ CCI_REG16(0x08c4), 0x0800 },
	{ CCI_REG16(0x0916), 0x1f98 },
	{ CCI_REG16(0x0918), 0x1fa0 },
	{ CCI_REG16(0x091a), 0x0006 },
	{ CCI_REG16(0x091e), 0x0008 },
	{ CCI_REG16(0x0924), 0x0000 },
	{ CCI_REG16(0x0926), 0x0080 },
	{ CCI_REG16(0x092c), 0x0080 },
	{ CCI_REG16(0x092e), 0x0000 },
	{ CCI_REG16(0x0930), 0xffff },
	{ CCI_REG16(0x1130), 0x0000 },
	{ CCI_REG16(0x156e), 0x0f85 },
	{ CCI_REG16(0x1570), 0x007b },
	{ CCI_REG16(0x1572), 0x007a },
	{ CCI_REG16(0x5670), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x2002 },
	{ CCI_REG16(0x812c), 0x0000 },
	{ CCI_REG16(0x812e), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0112), 0x0a0a },
	{ CCI_REG16(0x0118), 0x0000 },
	{ CCI_REG16(0x020c), 0x0000 },
	{ CCI_REG16(0x021e), 0x0000 },
	{ CCI_REG16(0x0270), 0x2b2b },
	{ CCI_REG16(0x0272), 0x2b10 },
	{ CCI_REG16(0x0310), 0x00ee },
	{ CCI_REG16(0x0340), 0x1960 },
	{ CCI_REG16(0x0342), 0x2ac0 },
	{ CCI_REG16(0x0344), 0x0020 },
	{ CCI_REG16(0x0346), 0x0040 },
	{ CCI_REG16(0x0348), 0x3fdf },
	{ CCI_REG16(0x034a), 0x187f },
	{ CCI_REG16(0x034c), 0x1fe0 },
	{ CCI_REG16(0x034e), 0x17e8 },
	{ CCI_REG16(0x0350), 0x0000 },
	{ CCI_REG16(0x0352), 0x002c },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0001 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0001 },
	{ CCI_REG16(0x0720), 0x0001 },
	{ CCI_REG16(0x0722), 0x0000 },
	{ CCI_REG16(0x0728), 0x07f8 },
	{ CCI_REG16(0x072a), 0x02fc },
	{ CCI_REG16(0x0900), 0x0011 },
	{ CCI_REG16(0x0b02), 0x0103 },
	{ CCI_REG16(0x0b08), 0x0001 },
	{ CCI_REG16(0x0b30), 0x00ff },
	{ CCI_REG16(0x6000), 0x0085 },
};

/*
 * is-cis-gn3-setA-19p2.h: sensor_gn3_setfile_A_19p2_Goldencal (214
 * writes), which sensor_gn3_cis_set_global_setting_internal() writes after
 * the crosstalk calibration
 */
static const struct cci_reg_sequence s5kgn3_golden_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0xda6c), 0x0001 },
	{ CCI_REG16(0xdaaa), 0x0100 },
	{ CCI_REG16(0xdaae), 0x0007 },
	{ CCI_REG16(0xdab0), 0xffea },
	{ CCI_REG16(0xdab2), 0xffaf },
	{ CCI_REG16(0xdab4), 0xffac },
	{ CCI_REG16(0xdab6), 0xffa9 },
	{ CCI_REG16(0xdab8), 0xffab },
	{ CCI_REG16(0xdaba), 0xffac },
	{ CCI_REG16(0xdabc), 0xffca },
	{ CCI_REG16(0xdad8), 0x0013 },
	{ CCI_REG16(0xdade), 0xffff },
	{ CCI_REG16(0xdae0), 0x003f },
	{ CCI_REG16(0xdae2), 0xf000 },
	{ CCI_REG16(0xdae4), 0xffff },
	{ CCI_REG16(0xdae6), 0x0003 },
	{ CCI_REG16(0xdae8), 0xfd00 },
	{ CCI_REG16(0xdaea), 0xbfff },
	{ CCI_REG16(0xdaec), 0x0000 },
	{ CCI_REG16(0xdaee), 0xffd0 },
	{ CCI_REG16(0xdaf0), 0x0bff },
	{ CCI_REG16(0xdaf2), 0x0000 },
	{ CCI_REG16(0xdaf4), 0xffff },
	{ CCI_REG16(0xdaf6), 0x003f },
	{ CCI_REG16(0xdaf8), 0xf000 },
	{ CCI_REG16(0xdafa), 0xffff },
	{ CCI_REG16(0xdafc), 0x0003 },
	{ CCI_REG16(0xdafe), 0x0000 },
	{ CCI_REG16(0xdb00), 0xc000 },
	{ CCI_REG16(0xdb02), 0xffff },
	{ CCI_REG16(0xdb04), 0x000f },
	{ CCI_REG16(0xdb06), 0xfc00 },
	{ CCI_REG16(0xdb08), 0xffff },
	{ CCI_REG16(0xdb0a), 0x0000 },
	{ CCI_REG16(0xdb0c), 0x0000 },
	{ CCI_REG16(0xdb0e), 0xf000 },
	{ CCI_REG16(0xdb10), 0xffff },
	{ CCI_REG16(0xdb12), 0xffff },
	{ CCI_REG16(0xdb14), 0x00ff },
	{ CCI_REG16(0xdb16), 0x8000 },
	{ CCI_REG16(0xdb18), 0xffff },
	{ CCI_REG16(0xdb1a), 0x001f },
	{ CCI_REG16(0xdb1c), 0x0000 },
	{ CCI_REG16(0xdb1e), 0x0000 },
	{ CCI_REG16(0xdb20), 0xffff },
	{ CCI_REG16(0xdb22), 0xffff },
	{ CCI_REG16(0xdb24), 0x0fff },
	{ CCI_REG16(0xdb26), 0x0000 },
	{ CCI_REG16(0xdb28), 0x0000 },
	{ CCI_REG16(0xdb2a), 0xff00 },
	{ CCI_REG16(0xdb2c), 0xffff },
	{ CCI_REG16(0xdb2e), 0xffff },
	{ CCI_REG16(0xdb30), 0x000f },
	{ CCI_REG16(0xdb32), 0x0000 },
	{ CCI_REG16(0xdb34), 0x0000 },
	{ CCI_REG16(0xdb36), 0xfd9a },
	{ CCI_REG16(0xdb38), 0x85cf },
	{ CCI_REG16(0xdb3a), 0x73fe },
	{ CCI_REG16(0xdb3c), 0x0018 },
	{ CCI_REG16(0xdb3e), 0xf789 },
	{ CCI_REG16(0xdb40), 0xcd3f },
	{ CCI_REG16(0xdb42), 0xd010 },
	{ CCI_REG16(0xdb44), 0x003a },
	{ CCI_REG16(0xdb46), 0xa214 },
	{ CCI_REG16(0xdb48), 0x0900 },
	{ CCI_REG16(0xdb4a), 0x3fd6 },
	{ CCI_REG16(0xdb4c), 0x03c9 },
	{ CCI_REG16(0xdb4e), 0x3610 },
	{ CCI_REG16(0xdb50), 0xd400 },
	{ CCI_REG16(0xdb52), 0xfff1 },
	{ CCI_REG16(0xdb54), 0xee68 },
	{ CCI_REG16(0xdb56), 0x973f },
	{ CCI_REG16(0xdb58), 0x9002 },
	{ CCI_REG16(0xdb5a), 0x017b },
	{ CCI_REG16(0xdb5c), 0xede4 },
	{ CCI_REG16(0xdb5e), 0x4cff },
	{ CCI_REG16(0xdb60), 0x4008 },
	{ CCI_REG16(0xdb62), 0xffff },
	{ CCI_REG16(0xdb64), 0x003f },
	{ CCI_REG16(0xdb66), 0xf000 },
	{ CCI_REG16(0xdb68), 0xffff },
	{ CCI_REG16(0xdb6a), 0x0003 },
	{ CCI_REG16(0xdb6c), 0xfe00 },
	{ CCI_REG16(0xdb6e), 0xbfff },
	{ CCI_REG16(0xdb70), 0x0000 },
	{ CCI_REG16(0xdb72), 0xffd0 },
	{ CCI_REG16(0xdb74), 0x0bff },
	{ CCI_REG16(0xdb76), 0x0000 },
	{ CCI_REG16(0xdb78), 0xffff },
	{ CCI_REG16(0xdb7a), 0x003f },
	{ CCI_REG16(0xdb7c), 0xf000 },
	{ CCI_REG16(0xdb7e), 0xffff },
	{ CCI_REG16(0xdb80), 0x0003 },
	{ CCI_REG16(0xdb82), 0x0000 },
	{ CCI_REG16(0xdb84), 0xc000 },
	{ CCI_REG16(0xdb86), 0xffff },
	{ CCI_REG16(0xdb88), 0x000f },
	{ CCI_REG16(0xdb8a), 0xfc00 },
	{ CCI_REG16(0xdb8c), 0xffff },
	{ CCI_REG16(0xdb8e), 0x0000 },
	{ CCI_REG16(0xdb90), 0x0000 },
	{ CCI_REG16(0xdb92), 0xf000 },
	{ CCI_REG16(0xdb94), 0xffff },
	{ CCI_REG16(0xdb96), 0xffff },
	{ CCI_REG16(0xdb98), 0x00ff },
	{ CCI_REG16(0xdb9a), 0x8000 },
	{ CCI_REG16(0xdb9c), 0xffff },
	{ CCI_REG16(0xdb9e), 0x000f },
	{ CCI_REG16(0xdba0), 0x0000 },
	{ CCI_REG16(0xdba2), 0x0000 },
	{ CCI_REG16(0xdba4), 0xffff },
	{ CCI_REG16(0xdba6), 0xffff },
	{ CCI_REG16(0xdba8), 0x0fff },
	{ CCI_REG16(0xdbaa), 0x0000 },
	{ CCI_REG16(0xdbac), 0x0000 },
	{ CCI_REG16(0xdbae), 0xff00 },
	{ CCI_REG16(0xdbb0), 0xffff },
	{ CCI_REG16(0xdbb2), 0xffff },
	{ CCI_REG16(0xdbb4), 0x000f },
	{ CCI_REG16(0xdbb6), 0x0000 },
	{ CCI_REG16(0xdbb8), 0x0000 },
	{ CCI_REG16(0xdbba), 0xfe41 },
	{ CCI_REG16(0xdbbc), 0xfa4f },
	{ CCI_REG16(0xdbbe), 0x83fe },
	{ CCI_REG16(0xdbc0), 0x000f },
	{ CCI_REG16(0xdbc2), 0xfa29 },
	{ CCI_REG16(0xdbc4), 0xd13f },
	{ CCI_REG16(0xdbc6), 0x500d },
	{ CCI_REG16(0xdbc8), 0xfffa },
	{ CCI_REG16(0xdbca), 0x8e43 },
	{ CCI_REG16(0xdbcc), 0xfd00 },
	{ CCI_REG16(0xdbce), 0x3fdd },
	{ CCI_REG16(0xdbd0), 0x016e },
	{ CCI_REG16(0xdbd2), 0x0310 },
	{ CCI_REG16(0xdbd4), 0x9400 },
	{ CCI_REG16(0xdbd6), 0x0004 },
	{ CCI_REG16(0xdbd8), 0xf839 },
	{ CCI_REG16(0xdbda), 0xb03f },
	{ CCI_REG16(0xdbdc), 0xd001 },
	{ CCI_REG16(0xdbde), 0x00f6 },
	{ CCI_REG16(0xdbe0), 0xf4f4 },
	{ CCI_REG16(0xdbe2), 0xacff },
	{ CCI_REG16(0xdbe4), 0x4005 },
	{ CCI_REG16(0xdbe6), 0x0000 },
	{ CCI_REG16(0xdbe8), 0xffc0 },
	{ CCI_REG16(0xdbea), 0x0fff },
	{ CCI_REG16(0xdbec), 0x0000 },
	{ CCI_REG16(0xdbee), 0xfffc },
	{ CCI_REG16(0xdbf0), 0xffff },
	{ CCI_REG16(0xdbf2), 0x3fff },
	{ CCI_REG16(0xdbf4), 0x0000 },
	{ CCI_REG16(0xdbf6), 0xfff0 },
	{ CCI_REG16(0xdbf8), 0x03ff },
	{ CCI_REG16(0xdbfa), 0x0000 },
	{ CCI_REG16(0xdbfc), 0x0002 },
	{ CCI_REG16(0xdbfe), 0xff40 },
	{ CCI_REG16(0xdc00), 0x2fff },
	{ CCI_REG16(0xdc02), 0x0000 },
	{ CCI_REG16(0xdc04), 0xfff4 },
	{ CCI_REG16(0xdc06), 0xffff },
	{ CCI_REG16(0xdc08), 0x3fff },
	{ CCI_REG16(0xdc0a), 0x0000 },
	{ CCI_REG16(0xdc0c), 0xfff0 },
	{ CCI_REG16(0xdc0e), 0x03ff },
	{ CCI_REG16(0xdc10), 0x0000 },
	{ CCI_REG16(0xdc12), 0xffff },
	{ CCI_REG16(0xdc14), 0xffff },
	{ CCI_REG16(0xdc16), 0xffff },
	{ CCI_REG16(0xdc18), 0x0000 },
	{ CCI_REG16(0xdc1a), 0x0000 },
	{ CCI_REG16(0xdc1c), 0xff00 },
	{ CCI_REG16(0xdc1e), 0xffff },
	{ CCI_REG16(0xdc20), 0xffff },
	{ CCI_REG16(0xdc22), 0x000f },
	{ CCI_REG16(0xdc24), 0x0000 },
	{ CCI_REG16(0xdc26), 0x0000 },
	{ CCI_REG16(0xdc28), 0x0002 },
	{ CCI_REG16(0xdc2a), 0x0080 },
	{ CCI_REG16(0xdc2c), 0xd000 },
	{ CCI_REG16(0xdc2e), 0xffff },
	{ CCI_REG16(0xdc30), 0xfff7 },
	{ CCI_REG16(0xdc32), 0x00ff },
	{ CCI_REG16(0xdc34), 0x0000 },
	{ CCI_REG16(0xdc36), 0x0000 },
	{ CCI_REG16(0xdc38), 0xfff0 },
	{ CCI_REG16(0xdc3a), 0xffff },
	{ CCI_REG16(0xdc3c), 0xffff },
	{ CCI_REG16(0xdc3e), 0xff85 },
	{ CCI_REG16(0xdc40), 0x220f },
	{ CCI_REG16(0xdc42), 0x2400 },
	{ CCI_REG16(0xdc44), 0xffe6 },
	{ CCI_REG16(0xdc46), 0xfcf8 },
	{ CCI_REG16(0xdc48), 0xbf3f },
	{ CCI_REG16(0xdc4a), 0x9004 },
	{ CCI_REG16(0xdc4c), 0x001c },
	{ CCI_REG16(0xdc4e), 0xf604 },
	{ CCI_REG16(0xdc50), 0xb0ff },
	{ CCI_REG16(0xdc52), 0x3fec },
	{ CCI_REG16(0xdc54), 0xf250 },
	{ CCI_REG16(0xdc56), 0xa08f },
	{ CCI_REG16(0xdc58), 0x9400 },
	{ CCI_REG16(0xdc5a), 0x002e },
	{ CCI_REG16(0xdc5c), 0x488d },
	{ CCI_REG16(0xdc5e), 0x9140 },
	{ CCI_REG16(0xdc60), 0x1000 },
	{ CCI_REG16(0xdc62), 0xffe7 },
	{ CCI_REG16(0xdc64), 0x1c93 },
	{ CCI_REG16(0xdc66), 0xdd00 },
	{ CCI_REG16(0xdc68), 0x4003 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0085 },
};

/*
 * is-cis-gn3.h sensor_gn3_pre_XTC_1 (GN3_BURST_WRITE), up to its
 * I2C_MODE_DELAY of 5 ms, and the rest; the calibration words follow as
 * one burst to 0x6f12 (the indirect window at 0x20028320), then
 * sensor_gn3_post_XTC_1
 */
static const struct cci_reg_sequence s5kgn3_pre_xtc_stop_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0x0100), 0x0003 },
};

static const struct cci_reg_sequence s5kgn3_pre_xtc_regs[] = {
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0xda62), 0x0000 },
	{ CCI_REG16(0xdaa4), 0x123d },
	{ CCI_REG16(0xda60), 0x0100 },
	{ CCI_REG16(0xdaa2), 0x0001 },
	{ CCI_REG16(0xdaaa), 0x0200 },
	{ CCI_REG16(0xfcfc), 0x2002 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6004), 0x0001 },
	{ CCI_REG16(0x6028), 0x2002 },
	{ CCI_REG16(0x602a), 0x8320 },
};

static const struct cci_reg_sequence s5kgn3_post_xtc_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6004), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0xfe4a), 0x00a1 },
	{ CCI_REG16(0x6000), 0x0085 },
};

/*
 * The crosstalk calibration in the module EEPROM (stock rear_eeprom@50
 * rom_xtc_cal_data_addr_list = <0x3000 0x4499 0x01>: from 0x3000 to 0x4499,
 * burst write; no rom_xtc_cal_endian_check, so big-endian words, sent as
 * they are stored)
 */
#define S5KGN3_XTC_START		0x3000
#define S5KGN3_XTC_LEN			(0x4499 - 0x3000 + 1)
#define S5KGN3_XTC_CHUNK		128
#define S5KGN3_XTC_DELAY_US		5000

/* set_wb_gain(): R, G, B at 1024 = 1.0, for the remosaic */
#define S5KGN3_REG_WB_R			CCI_REG16(0x0d82)
#define S5KGN3_REG_WB_G			CCI_REG16(0x0d84)
#define S5KGN3_REG_WB_B			CCI_REG16(0x0d86)
#define S5KGN3_WB_UNITY			1024

struct s5kgn3_mode {
	u32 width;
	u32 height;
	const char *name;
	const struct cci_reg_sequence *regs;
	unsigned int num_regs;
	u32 llp;		/* line_length_pck */
	u32 fll;		/* frame_length_lines by default */
	u32 fll_min;		/* the table's, the shortest frame */
	/* sensor_gn3_common/spec_mode_attr[] of the setfile mode */
	u32 exp_min;
	u32 exp_margin;
	u32 exp_step;
	u32 again_max;
	bool fast;		/* binned_fast: the vendor's 3315.2 Msps line */
	bool full;		/* full resolution: remosaic, calibration, WB */
};

static const struct s5kgn3_mode s5kgn3_modes[] = {
	{
		.width = 2040, .height = 1532, .name = "2040x1532",
		.regs = s5kgn3_2040x1532_regs,
		.num_regs = ARRAY_SIZE(s5kgn3_2040x1532_regs),
		.llp = 0x23c0, .fll = 0x1b50, .fll_min = 0x1b50,
		.exp_min = 0x8, .exp_margin = 0x18, .exp_step = 4,
		.again_max = 0x800,
	},
	{
		/* setfile 5 with stock's CROP_R10 line at 2585.6 Msps */
		.width = 4080, .height = 3060, .name = "4080x3060",
		.regs = s5kgn3_4080x3060_regs,
		.num_regs = ARRAY_SIZE(s5kgn3_4080x3060_regs),
		.llp = 0x2ac0, .fll = 0x16d4, .fll_min = 0x16d4,
		.exp_min = 0x4, .exp_margin = 0x24, .exp_step = 2,
		.again_max = 0x800,
	},
	{
		/* setfile 5 as the vendor's, its 60 fps frame doubled */
		.width = 4080, .height = 3060, .name = "4080x3060 (3315.2 Msps)",
		.regs = s5kgn3_4080x3060_regs,
		.num_regs = ARRAY_SIZE(s5kgn3_4080x3060_regs),
		.llp = 0x1560, .fll = 2 * 0x16d4, .fll_min = 2 * 0x16d4,
		.exp_min = 0x4, .exp_margin = 0x24, .exp_step = 2,
		.again_max = 0x800,
		.fast = true,
	},
	{
		/*
		 * setfile 0, its 0x2ac0 line at the preview mode's 2585.6 Msps
		 * (or full_fast: the vendor's 3046.4); 15 fps by default, the
		 * table's 27 fps the shortest frame. attr[0]: integration 8 ..
		 * FLL - 0x48, analogue gain up to 0x200
		 */
		.width = 8160, .height = 6120, .name = "8160x6120",
		.regs = s5kgn3_8160x6120_regs,
		.num_regs = ARRAY_SIZE(s5kgn3_8160x6120_regs),
		.llp = 0x2ac0, .fll = 0x2db0, .fll_min = 0x1960,
		.exp_min = 0x8, .exp_margin = 0x48, .exp_step = 1,
		.again_max = 0x200,
		.full = true,
	},
};

/* The modes offered: preview, one of the two 4080x3060, full resolution */
static const struct s5kgn3_mode *s5kgn3_mode(unsigned int i)
{
	return &s5kgn3_modes[i == 0 ? 0 : i == 1 ? (binned_fast ? 2 : 1) : 3];
}

#define S5KGN3_NUM_MODES	3

/* The OP PLL multiplier and link frequency index of a mode */
static unsigned int s5kgn3_link_index(const struct s5kgn3_mode *mode,
				      unsigned int mipi)
{
	if (mode->fast)
		return S5KGN3_LINK_FREQ_FAST_INDEX;
	if (mode->full && full_fast)
		return S5KGN3_LINK_FREQ_FULL_INDEX;
	return mipi;
}

/* is-cis-gn3.h: sensor_gn3_cis_dual_master_settings (20 writes) */
static const struct cci_reg_sequence s5kgn3_dual_master_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0a70), 0x0001 },
	{ CCI_REG16(0x0a72), 0x0100 },
	{ CCI_REG16(0x0a74), 0x0000 },
	{ CCI_REG16(0x0a76), 0x0000 },
	{ CCI_REG16(0x0a78), 0x0000 },
	{ CCI_REG16(0x0a7a), 0x0000 },
	{ CCI_REG16(0x0a7c), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0xfc56), 0x0000 },
	{ CCI_REG16(0xfc40), 0x0000 },
	{ CCI_REG16(0xfc42), 0x0000 },
	{ CCI_REG16(0xfcd0), 0x0000 },
	{ CCI_REG16(0xfc62), 0x0000 },
	{ CCI_REG16(0xfc64), 0x0000 },
	{ CCI_REG16(0x0f24), 0x0002 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0085 },
};

/*
 * sensor_gn3_cis_mode_change() after the table: Bayer output ("Remosaic on
 * - Bayer Pattern", 0x2000eb60 = 0x0200 through the indirect window), AEB
 * off
 */
static const struct cci_reg_sequence s5kgn3_mode_tail_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0xeb60 },
	{ CCI_REG16(0x6f12), 0x0200 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG8(0x0e00), 0x00 },
};

/*
 * sensor_gn3_cis_stream_on() outside hyperlapse and pro mode:
 * 0x2002812a = 0x0001 through the indirect window
 */
static const struct cci_reg_sequence s5kgn3_stream_regs[] = {
	{ CCI_REG16(0x6028), 0x2002 },
	{ CCI_REG16(0x602a), 0x812a },
	{ CCI_REG16(0x6f12), 0x0001 },
};

/*
 * The binned mode reads the whole active array (stock active_width/height
 * 8160x6120); the vendor states only the active size, so the native size
 * given here is that.
 */
#define S5KGN3_NATIVE_WIDTH		8160
#define S5KGN3_NATIVE_HEIGHT		6120

/* In stock power-on order (scenario_normal_on 5, 20-60) */
static const char * const s5kgn3_supply_names[] = {
	"buck2",	/* S2MPB02_BUCK2, 1.3 V */
	"vdda",		/* VDDA_2.2V_CAM */
	"vddio-cam",	/* VDDIO_1.8V_CAM */
	"vddio-sub",	/* VDDIO_1.8V_SUB */
	"vddphy",	/* VDDPHY_0.92V_CAM, 0.925 V */
	"vddd",		/* VDDD_0.92V_CAM, 0.925 V, BUCK1 in forced PWM */
};

#define S5KGN3_NUM_SUPPLIES	ARRAY_SIZE(s5kgn3_supply_names)
#define S5KGN3_SUPPLY_BUCK2	0
#define S5KGN3_SUPPLY_VDDA	1
#define S5KGN3_SUPPLY_VDDIO_CAM	2
#define S5KGN3_SUPPLY_VDDIO_SUB	3
#define S5KGN3_SUPPLY_VDDPHY	4
#define S5KGN3_SUPPLY_VDDD	5

static const char * const s5kgn3_test_pattern_menu[] = {
	"Disabled",
	"Solid Color",
	"Color Bars",
};

/*
 * sensor_gn3_cis_set_test_pattern(): off is 0x0600 = 0x0620 = 0; the black
 * pattern 1 in both. Colour bars are the SMIA pattern 2 in both, which the
 * vendor does not use.
 */
static const u16 s5kgn3_test_pattern_val[] = {
	0x0000,
	0x0001,
	0x0002,
};

struct s5kgn3 {
	struct device *dev;
	struct regmap *regmap;
	struct v4l2_subdev sd;
	struct media_pad pad;

	struct regulator *bb;
	struct regulator *supplies[S5KGN3_NUM_SUPPLIES];
	struct gpio_desc *reset;
	struct clk *inck;

	/* The I2C bus's own pad states, if it has them (stock on/off_i2c) */
	struct pinctrl *bus_pinctrl;
	struct pinctrl_state *bus_on;
	struct pinctrl_state *bus_off;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *again;
	struct v4l2_ctrl *red;
	struct v4l2_ctrl *blue;

	/* The module EEPROM's crosstalk calibration, read once */
	struct i2c_adapter *eeprom_adap;
	u16 eeprom_addr;
	u8 *xtc;
	bool xtc_ok;
	unsigned int mipi;		/* index into s5kgn3_mipi, fixed at probe */
	const struct s5kgn3_mode *mode;	/* the active format's */

	struct dentry *debugfs;
};

static inline struct s5kgn3 *to_s5kgn3(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5kgn3, sd);
}

static int s5kgn3_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5kgn3 *sensor = container_of(ctrl->handler, struct s5kgn3, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		const struct s5kgn3_mode *mode = sensor->mode;
		int exp_max = ALIGN_DOWN(mode->height + ctrl->val -
					 mode->exp_margin, mode->exp_step);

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
		cci_write(sensor->regmap, S5KGN3_REG_FRAME_LENGTH,
			  sensor->mode->height + ctrl->val, &ret);
		break;
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, S5KGN3_REG_COARSE_INT, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(sensor->regmap, S5KGN3_REG_ANALOG_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		cci_write(sensor->regmap, S5KGN3_REG_DIGITAL_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_RED_BALANCE:
	case V4L2_CID_BLUE_BALANCE:
		/* set_wb_gain(): only modes with wb_gain_support */
		if (sensor->mode->full) {
			cci_write(sensor->regmap, S5KGN3_REG_WB_R,
				  sensor->red->val, &ret);
			cci_write(sensor->regmap, S5KGN3_REG_WB_G,
				  S5KGN3_WB_UNITY, &ret);
			cci_write(sensor->regmap, S5KGN3_REG_WB_B,
				  sensor->blue->val, &ret);
		}
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(sensor->regmap, S5KGN3_REG_TEST_PATTERN,
			  s5kgn3_test_pattern_val[ctrl->val], &ret);
		cci_write(sensor->regmap, S5KGN3_REG_TEST_PATTERN2,
			  s5kgn3_test_pattern_val[ctrl->val], &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(sensor->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5kgn3_ctrl_ops = {
	.s_ctrl = s5kgn3_s_ctrl,
};

static int s5kgn3_init_controls(struct s5kgn3 *sensor)
{
	struct v4l2_ctrl_handler *hdl = &sensor->ctrls;
	struct v4l2_fwnode_device_properties props;
	const struct s5kgn3_mode *mode = sensor->mode;
	int vblank = mode->fll - mode->height;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 12);

	sensor->link_freq = v4l2_ctrl_new_int_menu(hdl, &s5kgn3_ctrl_ops,
						   V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(s5kgn3_link_freqs) - 1,
						   s5kgn3_link_index(mode, sensor->mipi),
						   s5kgn3_link_freqs);
	if (sensor->link_freq)
		sensor->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &s5kgn3_ctrl_ops, V4L2_CID_PIXEL_RATE,
			  S5KGN3_PIXEL_RATE, S5KGN3_PIXEL_RATE, 1,
			  S5KGN3_PIXEL_RATE);

	sensor->hblank = v4l2_ctrl_new_std(hdl, &s5kgn3_ctrl_ops, V4L2_CID_HBLANK,
					   mode->llp - mode->width,
					   mode->llp - mode->width, 1,
					   mode->llp - mode->width);
	if (sensor->hblank)
		sensor->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/* No shorter frame than the table's */
	sensor->vblank = v4l2_ctrl_new_std(hdl, &s5kgn3_ctrl_ops,
					   V4L2_CID_VBLANK,
					   mode->fll_min - mode->height,
					   S5KGN3_FLL_MAX - mode->height, 1,
					   vblank);

	sensor->exposure = v4l2_ctrl_new_std(hdl, &s5kgn3_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     mode->exp_min,
					     ALIGN_DOWN(mode->fll - mode->exp_margin,
							mode->exp_step),
					     mode->exp_step,
					     S5KGN3_EXPOSURE_DEFAULT);

	sensor->again = v4l2_ctrl_new_std(hdl, &s5kgn3_ctrl_ops,
					  V4L2_CID_ANALOGUE_GAIN,
					  S5KGN3_AGAIN_MIN, mode->again_max, 1,
					  S5KGN3_AGAIN_MIN);

	/* The remosaic's white balance gains (8160x6120 only), 1024 = 1x */
	sensor->red = v4l2_ctrl_new_std(hdl, &s5kgn3_ctrl_ops,
					V4L2_CID_RED_BALANCE, 256, 8191, 1,
					S5KGN3_WB_UNITY);
	sensor->blue = v4l2_ctrl_new_std(hdl, &s5kgn3_ctrl_ops,
					 V4L2_CID_BLUE_BALANCE, 256, 8191, 1,
					 S5KGN3_WB_UNITY);
	v4l2_ctrl_cluster(2, &sensor->red);

	v4l2_ctrl_new_std(hdl, &s5kgn3_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  S5KGN3_DGAIN_MIN, S5KGN3_DGAIN_MAX, 1, S5KGN3_DGAIN_MIN);

	v4l2_ctrl_new_std_menu_items(hdl, &s5kgn3_ctrl_ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5kgn3_test_pattern_menu) - 1,
				     0, 0, s5kgn3_test_pattern_menu);

	v4l2_ctrl_new_fwnode_properties(hdl, &s5kgn3_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	sensor->sd.ctrl_handler = hdl;

	return 0;
}

/*
 * Bring-up, as in the s5k3k1 and s5k2la drivers: trace_delay_ms announces
 * each register write of the stream-on before it is made and waits;
 * stream_stop_after ends the stream-on after a step: 1 powered, 2 global
 * setting, 3 mode table and the mode's other registers, 4 controls, 0
 * (default) all, ending with streaming on.
 */
static unsigned int trace_delay_ms;
module_param(trace_delay_ms, uint, 0644);
MODULE_PARM_DESC(trace_delay_ms, "Announce each stream-on register write and sleep this many ms (0: off)");

static unsigned int stream_stop_after;
module_param(stream_stop_after, uint, 0644);
MODULE_PARM_DESC(stream_stop_after, "End the stream-on after this step (0: all)");

static void s5kgn3_trace(struct s5kgn3 *sensor, u32 reg, u64 val)
{
	unsigned int ms = READ_ONCE(trace_delay_ms);

	if (!ms)
		return;
	dev_info(sensor->dev, "about to write 0x%04x = 0x%04llx\n",
		 (u32)(reg & CCI_REG_ADDR_MASK), val);
	msleep(ms);
}

static void s5kgn3_write(struct s5kgn3 *sensor, u32 reg, u64 val, int *err)
{
	if (err && *err)
		return;
	s5kgn3_trace(sensor, reg, val);
	cci_write(sensor->regmap, reg, val, err);
}

static void s5kgn3_write_table(struct s5kgn3 *sensor, const char *name,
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
		s5kgn3_write(sensor, regs[i].reg, regs[i].val, err);
}

/*
 * The crosstalk calibration from the module EEPROM, read once while the
 * sensor is powered (its rails power the EEPROM's bus): 16-bit addressed,
 * in chunks. False if there is no EEPROM or it reads blank.
 */
static bool s5kgn3_read_xtc(struct s5kgn3 *sensor)
{
	unsigned int off, i;
	int ret;

	if (sensor->xtc_ok)
		return true;
	if (!sensor->eeprom_adap)
		return false;
	if (!sensor->xtc) {
		sensor->xtc = devm_kmalloc(sensor->dev, S5KGN3_XTC_LEN, GFP_KERNEL);
		if (!sensor->xtc)
			return false;
	}

	for (off = 0; off < S5KGN3_XTC_LEN; off += S5KGN3_XTC_CHUNK) {
		u16 a = S5KGN3_XTC_START + off;
		u8 addr[2] = { a >> 8, a & 0xff };
		struct i2c_msg msg[2] = {
			{ .addr = sensor->eeprom_addr, .len = 2, .buf = addr },
			{ .addr = sensor->eeprom_addr, .flags = I2C_M_RD,
			  .len = min(S5KGN3_XTC_CHUNK, S5KGN3_XTC_LEN - off),
			  .buf = sensor->xtc + off },
		};

		ret = i2c_transfer(sensor->eeprom_adap, msg, 2);
		if (ret != 2) {
			dev_warn(sensor->dev, "EEPROM read at 0x%04x: %d: no crosstalk calibration\n",
				 a, ret < 0 ? ret : -EIO);
			return false;
		}
	}

	for (i = 0; i < 16 && sensor->xtc[i] == 0xff; i++)
		;
	if (i == 16) {
		dev_warn(sensor->dev, "EEPROM crosstalk calibration is blank\n");
		return false;
	}

	sensor->xtc_ok = true;
	dev_info(sensor->dev, "EEPROM crosstalk calibration read: %u bytes, %*ph ...\n",
		 S5KGN3_XTC_LEN, 8, sensor->xtc);
	return true;
}

/*
 * sensor_gn3_cis_set_cal() and the golden table, as
 * sensor_gn3_cis_set_global_setting_internal() does after the global
 * setting (here only for the full resolution mode, whose remosaic uses
 * them): stream off, 5 ms, the pre-XTC setting, the EEPROM words as one
 * burst to 0x6f12, the post-XTC setting, then the golden table.
 */
static void s5kgn3_write_cal(struct s5kgn3 *sensor, int *err)
{
	struct i2c_client *client = v4l2_get_subdevdata(&sensor->sd);
	struct i2c_msg msg;
	u8 *buf;
	int ret;

	if (!xtc) {
		dev_info(sensor->dev, "calibration skipped (xtc=0)\n");
		return;
	}

	if (s5kgn3_read_xtc(sensor)) {
		s5kgn3_write_table(sensor, "the pre-XTC stop", s5kgn3_pre_xtc_stop_regs,
				   ARRAY_SIZE(s5kgn3_pre_xtc_stop_regs), err);
		if (*err)
			return;
		fsleep(S5KGN3_XTC_DELAY_US);
		s5kgn3_write_table(sensor, "the pre-XTC setting", s5kgn3_pre_xtc_regs,
				   ARRAY_SIZE(s5kgn3_pre_xtc_regs), err);
		if (*err)
			return;

		buf = kmalloc(2 + S5KGN3_XTC_LEN, GFP_KERNEL);
		if (!buf) {
			*err = -ENOMEM;
			return;
		}
		buf[0] = 0x6f;
		buf[1] = 0x12;
		memcpy(buf + 2, sensor->xtc, S5KGN3_XTC_LEN);
		msg = (struct i2c_msg){ .addr = client->addr, .len = 2 + S5KGN3_XTC_LEN,
					.buf = buf };
		ret = i2c_transfer(client->adapter, &msg, 1);
		kfree(buf);
		if (ret != 1) {
			dev_err(sensor->dev, "crosstalk calibration burst: %d\n",
				ret < 0 ? ret : -EIO);
			*err = ret < 0 ? ret : -EIO;
			return;
		}
		dev_info(sensor->dev, "crosstalk calibration written (%u words)\n",
			 S5KGN3_XTC_LEN / 2);
		s5kgn3_write_table(sensor, "the post-XTC setting", s5kgn3_post_xtc_regs,
				   ARRAY_SIZE(s5kgn3_post_xtc_regs), err);
	}

	s5kgn3_write_table(sensor, "the golden calibration", s5kgn3_golden_regs,
			   ARRAY_SIZE(s5kgn3_golden_regs), err);
}

static int s5kgn3_setup(struct s5kgn3 *sensor)
{
	int ret = 0;

	/*
	 * sensor_gn3_cis_set_global_setting(), without retention: the global
	 * setting with its delays as stock's (no calibration: see above)
	 */
	s5kgn3_write_table(sensor, "the soft reset", s5kgn3_global_reset_regs,
			   ARRAY_SIZE(s5kgn3_global_reset_regs), &ret);
	if (!ret)
		fsleep(S5KGN3_SOFT_RESET_DELAY_US);
	s5kgn3_write_table(sensor, "the host interface set-up",
			   s5kgn3_global_init_regs,
			   ARRAY_SIZE(s5kgn3_global_init_regs), &ret);
	if (!ret)
		fsleep(S5KGN3_INIT_DELAY_US);
	s5kgn3_write_table(sensor, "the global setting", s5kgn3_global_regs,
			   ARRAY_SIZE(s5kgn3_global_regs), &ret);
	if (!ret && sensor->mode->full)
		s5kgn3_write_cal(sensor, &ret);
	if (!ret && stream_stop_after == 2)
		return -ECANCELED;
	/*
	 * sensor_gn3_cis_mode_change(), without retention: fast change off,
	 * the mode table, Bayer output, AEB off
	 */
	s5kgn3_write(sensor, CCI_REG16(0xfcfc), 0x4000, &ret);
	s5kgn3_write(sensor, S5KGN3_REG_PAGE_UNLOCK, S5KGN3_PAGE_UNLOCKED, &ret);
	s5kgn3_write(sensor, S5KGN3_REG_FAST_CHANGE, 0x00ff, &ret);
	s5kgn3_write_table(sensor, sensor->mode->name, sensor->mode->regs,
			   sensor->mode->num_regs, &ret);
	/*
	 * The mode's own line length (and frame length, which the vertical
	 * blanking control sets again): the 4080x3060 table's line is changed
	 * here unless binned_fast. The page is still 0x4000.
	 */
	s5kgn3_write(sensor, CCI_REG16(0xfcfc), 0x4000, &ret);
	s5kgn3_write(sensor, CCI_REG16(0x0342), sensor->mode->llp, &ret);
	s5kgn3_write(sensor, S5KGN3_REG_FRAME_LENGTH, sensor->mode->fll, &ret);
	s5kgn3_write_table(sensor, "the mode's tail", s5kgn3_mode_tail_regs,
			   ARRAY_SIZE(s5kgn3_mode_tail_regs), &ret);
	/* set_frame_duration() and set_exposure_time(): no shift */
	s5kgn3_write(sensor, S5KGN3_REG_FLL_SHIFT, 0x00, &ret);
	s5kgn3_write(sensor, S5KGN3_REG_CIT_SHIFT, 0x00, &ret);
	if (!ret && stream_stop_after == 3)
		return -ECANCELED;

	return ret;
}

/* Bring-up: what the sensor holds right after stream-on, read back */
static void s5kgn3_log_regs(struct s5kgn3 *sensor)
{
	u64 page = 0, cit = 0, again = 0, dgain = 0, fll = 0, llp = 0;
	int ret = 0;

	cci_read(sensor->regmap, CCI_REG16(0xfcfc), &page, &ret);
	cci_read(sensor->regmap, S5KGN3_REG_COARSE_INT, &cit, &ret);
	cci_read(sensor->regmap, S5KGN3_REG_ANALOG_GAIN, &again, &ret);
	cci_read(sensor->regmap, S5KGN3_REG_DIGITAL_GAIN, &dgain, &ret);
	cci_read(sensor->regmap, S5KGN3_REG_FRAME_LENGTH, &fll, &ret);
	cci_read(sensor->regmap, CCI_REG16(0x0342), &llp, &ret);
	dev_info(sensor->dev, "read back (%d): page 0x%04llx coarse_int %llu analogue_gain 0x%04llx digital_gain 0x%04llx frame_length %llu line_length %llu; controls exposure %d vblank %d\n",
		 ret, page, cit, again, dgain, fll, llp,
		 sensor->exposure->val, sensor->vblank->val);
}

static int s5kgn3_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5kgn3 *sensor = to_s5kgn3(sd);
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

	ret = s5kgn3_setup(sensor);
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
	 * sensor_gn3_cis_stream_on(): unlocked, the dual sync master setting
	 * (it locks again), 0x2002812a, the MIPI setting
	 * (is_vendor_set_mipi_clock()), locked, 0x0100 = 0x0103
	 */
	s5kgn3_write(sensor, CCI_REG16(0xfcfc), 0x4000, &ret);
	s5kgn3_write(sensor, S5KGN3_REG_PAGE_UNLOCK, S5KGN3_PAGE_UNLOCKED, &ret);
	s5kgn3_write_table(sensor, "the dual sync master setting",
			   s5kgn3_dual_master_regs,
			   ARRAY_SIZE(s5kgn3_dual_master_regs), &ret);
	s5kgn3_write_table(sensor, "the stream setting", s5kgn3_stream_regs,
			   ARRAY_SIZE(s5kgn3_stream_regs), &ret);
	s5kgn3_write(sensor, CCI_REG16(0xfcfc), 0x4000, &ret);
	s5kgn3_write(sensor, S5KGN3_REG_OP_PLL_MULT,
		     sensor->mode->fast ? S5KGN3_OP_PLL_FAST :
		     sensor->mode->full && full_fast ? S5KGN3_OP_PLL_FULL :
		     s5kgn3_mipi[sensor->mipi].op_pll_mult, &ret);
	s5kgn3_write(sensor, S5KGN3_REG_PAGE_UNLOCK, S5KGN3_PAGE_LOCKED, &ret);
	s5kgn3_write(sensor, S5KGN3_REG_MODE_ORIENT, S5KGN3_MODE_STREAMING, &ret);
	if (ret)
		goto err_rpm_put;
	dev_info(sensor->dev, "streaming\n");
	s5kgn3_log_regs(sensor);

	return 0;

err_stop:
	dev_info(sensor->dev, "stream-on: stopped after step %u as asked\n",
		 stream_stop_after);
err_rpm_put:
	pm_runtime_put_autosuspend(sensor->dev);
	return ret;
}

static int s5kgn3_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5kgn3 *sensor = to_s5kgn3(sd);
	u64 count = 0;
	int ret = 0;

	/*
	 * sensor_gn3_cis_stream_off(): hold off, unlocked and locked again,
	 * 0x0100 = 0x0003 (16 bit)
	 */
	cci_write(sensor->regmap, S5KGN3_REG_HOLD, 0x00, &ret);
	cci_read(sensor->regmap, S5KGN3_REG_FRAME_COUNT, &count, &ret);
	cci_write(sensor->regmap, CCI_REG16(0xfcfc), 0x4000, &ret);
	cci_write(sensor->regmap, S5KGN3_REG_PAGE_UNLOCK, S5KGN3_PAGE_UNLOCKED, &ret);
	cci_write(sensor->regmap, S5KGN3_REG_PAGE_UNLOCK, S5KGN3_PAGE_LOCKED, &ret);
	cci_write(sensor->regmap, S5KGN3_REG_MODE_ORIENT, S5KGN3_MODE_STANDBY,
		  &ret);
	dev_dbg(sensor->dev, "stream off, frame count %llu\n", count);

	pm_runtime_put_autosuspend(sensor->dev);

	return ret;
}

static void s5kgn3_fill_format(const struct s5kgn3_mode *mode,
			       struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = mode->width;
	fmt->height = mode->height;
	fmt->code = S5KGN3_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5kgn3_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = S5KGN3_MBUS_CODE;

	return 0;
}

static int s5kgn3_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	const struct s5kgn3_mode *mode;

	if (fse->index >= S5KGN3_NUM_MODES || fse->code != S5KGN3_MBUS_CODE)
		return -EINVAL;

	mode = s5kgn3_mode(fse->index);
	fse->min_width = mode->width;
	fse->max_width = mode->width;
	fse->min_height = mode->height;
	fse->max_height = mode->height;

	return 0;
}

/* The controls that follow the mode; the control lock (the state lock) held */
static int s5kgn3_update_controls(struct s5kgn3 *sensor)
{
	const struct s5kgn3_mode *mode = sensor->mode;
	int vblank = mode->fll - mode->height;
	int ret;

	ret = __v4l2_ctrl_s_ctrl(sensor->link_freq,
				 s5kgn3_link_index(mode, sensor->mipi));
	if (ret)
		return ret;
	ret = __v4l2_ctrl_modify_range(sensor->again, S5KGN3_AGAIN_MIN,
				       mode->again_max, 1, S5KGN3_AGAIN_MIN);
	if (ret)
		return ret;
	ret = __v4l2_ctrl_modify_range(sensor->hblank, mode->llp - mode->width,
				       mode->llp - mode->width, 1,
				       mode->llp - mode->width);
	if (ret)
		return ret;
	ret = __v4l2_ctrl_modify_range(sensor->vblank, mode->fll_min - mode->height,
				       S5KGN3_FLL_MAX - mode->height, 1, vblank);
	if (ret)
		return ret;
	ret = __v4l2_ctrl_s_ctrl(sensor->vblank, vblank);
	if (ret)
		return ret;

	return __v4l2_ctrl_modify_range(sensor->exposure, mode->exp_min,
					ALIGN_DOWN(mode->fll - mode->exp_margin,
						   mode->exp_step),
					mode->exp_step,
					min_t(s64, S5KGN3_EXPOSURE_DEFAULT,
					      ALIGN_DOWN(mode->fll - mode->exp_margin,
							 mode->exp_step)));
}

static int s5kgn3_set_format(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state,
			     struct v4l2_subdev_format *fmt)
{
	struct s5kgn3 *sensor = to_s5kgn3(sd);
	const struct s5kgn3_mode *mode = s5kgn3_mode(0);
	unsigned int i;

	/* The smallest mode that holds the size asked for, else the largest */
	for (i = 0; i < S5KGN3_NUM_MODES; i++) {
		mode = s5kgn3_mode(i);
		if (mode->width >= fmt->format.width &&
		    mode->height >= fmt->format.height)
			break;
	}

	s5kgn3_fill_format(mode, &fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && sensor->mode != mode) {
		sensor->mode = mode;
		return s5kgn3_update_controls(sensor);
	}

	return 0;
}

static int s5kgn3_get_selection(struct v4l2_subdev *sd,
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
		sel->r.width = S5KGN3_NATIVE_WIDTH;
		sel->r.height = S5KGN3_NATIVE_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

/* The image on virtual channel 0; the PDAF data on VC 1 is not described */
static int s5kgn3_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
				 struct v4l2_mbus_frame_desc *fd)
{
	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
	fd->num_entries = 1;
	fd->entry[0].pixelcode = S5KGN3_MBUS_CODE;
	fd->entry[0].stream = 0;
	fd->entry[0].bus.csi2.vc = 0;
	fd->entry[0].bus.csi2.dt = MIPI_CSI2_DT_RAW10;

	return 0;
}

static int s5kgn3_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	s5kgn3_fill_format(s5kgn3_mode(0), v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static const struct v4l2_subdev_video_ops s5kgn3_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5kgn3_pad_ops = {
	.enum_mbus_code = s5kgn3_enum_mbus_code,
	.enum_frame_size = s5kgn3_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5kgn3_set_format,
	.get_selection = s5kgn3_get_selection,
	.get_frame_desc = s5kgn3_get_frame_desc,
	.enable_streams = s5kgn3_enable_streams,
	.disable_streams = s5kgn3_disable_streams,
};

static const struct v4l2_subdev_ops s5kgn3_subdev_ops = {
	.video = &s5kgn3_video_ops,
	.pad = &s5kgn3_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5kgn3_internal_ops = {
	.init_state = s5kgn3_init_state,
};

static void s5kgn3_supply_off(struct s5kgn3 *sensor, unsigned int i,
			      unsigned int delay_us)
{
	regulator_disable(sensor->supplies[i]);
	if (delay_us)
		fsleep(delay_us);
}

static int s5kgn3_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5kgn3 *sensor = to_s5kgn3(sd);
	unsigned int i;
	int ret;

	/* Stock: BUCK2, then reset low (scenario_normal_on 5, 10) */
	gpiod_set_value_cansleep(sensor->reset, 1);

	if (sensor->bb) {
		ret = regulator_enable(sensor->bb);
		if (ret)
			return ret;
	}

	for (i = 0; i < S5KGN3_NUM_SUPPLIES; i++) {
		ret = regulator_enable(sensor->supplies[i]);
		if (ret) {
			dev_err(dev, "%s supply: %d\n", s5kgn3_supply_names[i], ret);
			while (i--)
				regulator_disable(sensor->supplies[i]);
			if (sensor->bb)
				regulator_disable(sensor->bb);
			return ret;
		}
		if (i == S5KGN3_SUPPLY_VDDA)
			fsleep(S5KGN3_VDDA_DELAY_US);
		else if (i == S5KGN3_SUPPLY_VDDD)
			fsleep(S5KGN3_VDDD_DELAY_US);
	}

	/*
	 * Stock on_i2c: the bus's pads go to the I2C function only now that
	 * VDDIO is up; they are inputs without pull while the sensor is off.
	 */
	if (sensor->bus_on)
		pinctrl_select_state(sensor->bus_pinctrl, sensor->bus_on);

	/*
	 * The MCLK pad to its clock function (stock pin2 = sensor_mclk2_fn),
	 * the clock on (1.5 ms), then reset released (3 ms): this module
	 * starts its clock before reset, unlike the other three
	 */
	pinctrl_pm_select_default_state(dev);

	ret = clk_prepare_enable(sensor->inck);
	if (ret) {
		pinctrl_pm_select_sleep_state(dev);
		if (sensor->bus_off)
			pinctrl_select_state(sensor->bus_pinctrl, sensor->bus_off);
		for (i = S5KGN3_NUM_SUPPLIES; i--;)
			regulator_disable(sensor->supplies[i]);
		if (sensor->bb)
			regulator_disable(sensor->bb);
		return ret;
	}
	fsleep(S5KGN3_MCLK_DELAY_US);

	gpiod_set_value_cansleep(sensor->reset, 0);
	fsleep(S5KGN3_RESET_DELAY_US);

	return 0;
}

static int s5kgn3_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5kgn3 *sensor = to_s5kgn3(sd);

	/*
	 * Stock scenario_normal_off for the sensor's own rails: 250 us, the
	 * clock and its pad, reset (10 us), VDDPHY, VDDD (10 us), off_i2c,
	 * VDDIO_CAM (10 us), VDDIO_SUB (10 us), VDDA, BUCK2
	 */
	fsleep(S5KGN3_OFF_DELAY_US);
	clk_disable_unprepare(sensor->inck);
	pinctrl_pm_select_sleep_state(dev);
	gpiod_set_value_cansleep(sensor->reset, 1);
	fsleep(S5KGN3_OFF_STEP_US);
	s5kgn3_supply_off(sensor, S5KGN3_SUPPLY_VDDPHY, 0);
	s5kgn3_supply_off(sensor, S5KGN3_SUPPLY_VDDD, S5KGN3_OFF_STEP_US);
	if (sensor->bus_off)
		pinctrl_select_state(sensor->bus_pinctrl, sensor->bus_off);
	s5kgn3_supply_off(sensor, S5KGN3_SUPPLY_VDDIO_CAM, S5KGN3_OFF_STEP_US);
	s5kgn3_supply_off(sensor, S5KGN3_SUPPLY_VDDIO_SUB, S5KGN3_OFF_STEP_US);
	s5kgn3_supply_off(sensor, S5KGN3_SUPPLY_VDDA, 0);
	s5kgn3_supply_off(sensor, S5KGN3_SUPPLY_BUCK2, 0);
	if (sensor->bb)
		regulator_disable(sensor->bb);

	return 0;
}

static int s5kgn3_identify(struct s5kgn3 *sensor)
{
	unsigned int tries = 5;
	u64 id, rev = 0;
	int ret;

	/* Five tries, 10 ms apart, as stock's sensor_cis_check_rev() */
	while (true) {
		ret = cci_read(sensor->regmap, S5KGN3_REG_MODEL_ID, &id, NULL);
		if (!ret || !--tries)
			break;
		usleep_range(10000, 11000);
	}
	if (ret)
		return dev_err_probe(sensor->dev, ret, "failed to read the model ID\n");
	cci_read(sensor->regmap, S5KGN3_REG_REVISION, &rev, &ret);
	if (ret)
		return dev_err_probe(sensor->dev, ret, "failed to read the revision\n");

	/*
	 * The vendor driver checks only the revision word (stock rev_reg
	 * 0x0002 = 0xc000) and, without USE_CAMERA_CHECK_SENSOR_REV, only
	 * logs a mismatch. The model ID it never compares, so it is logged.
	 * The first phone this ran on read model ID 0x08e3 and revision
	 * 0xa000, not stock's 0xc000, and streams the same tables.
	 */
	if (id == 0x0000 || id == 0xffff)
		return dev_err_probe(sensor->dev, -ENODEV,
				     "model ID 0x%04llx: no sensor\n", id);
	if (rev != S5KGN3_REVISION && rev != S5KGN3_REVISION_A0)
		dev_warn(sensor->dev, "revision 0x%04llx, stock expects 0x%04x (0x%04x also seen)\n",
			 rev, S5KGN3_REVISION, S5KGN3_REVISION_A0);

	dev_info(sensor->dev, "S5KGN3 found (model ID 0x%04llx, revision 0x%04llx)\n",
		 id, rev);

	return 0;
}

/*
 * Bring-up: debugfs s5kgn3-<i2c device>/regs reads the stream, exposure,
 * gain, frame timing and test pattern registers back through the driver's
 * own bus access. Only while the sensor is powered (streaming, or within
 * the autosuspend delay): powered off, its bus pads are inputs and a read
 * would time out.
 */
static const struct {
	u32 reg;
	const char *name;
} s5kgn3_dbg_regs[] = {
	{ CCI_REG16(0xfcfc), "page" },
	{ CCI_REG8(0x0100), "mode_select" },
	{ CCI_REG8(0x0101), "orientation" },
	{ CCI_REG8(0x0005), "frame_count" },
	{ CCI_REG8(0x0104), "grouped_hold" },
	{ CCI_REG16(0x0112), "csi_data_format" },
	{ CCI_REG16(0x0202), "coarse_int_time" },
	{ CCI_REG16(0x0204), "analogue_gain" },
	{ CCI_REG16(0x020e), "digital_gain" },
	{ CCI_REG16(0x0340), "frame_length" },
	{ CCI_REG16(0x0342), "line_length_pck" },
	{ CCI_REG16(0x034c), "x_output_size" },
	{ CCI_REG16(0x034e), "y_output_size" },
	{ CCI_REG16(0x0310), "op_pll_mult" },
	{ CCI_REG16(0x0900), "binning" },
	{ CCI_REG8(0x0702), "fll_shift" },
	{ CCI_REG8(0x0704), "cit_shift" },
	{ CCI_REG16(0x0b30), "fast_change" },
	{ CCI_REG16(0x0600), "test_pattern" },
	{ CCI_REG16(0x0620), "test_pattern2" },
};

static int s5kgn3_regs_show(struct seq_file *s, void *unused)
{
	struct s5kgn3 *sensor = s->private;
	unsigned int i;
	u64 val;
	int ret;

	if (pm_runtime_get_if_in_use(sensor->dev) <= 0) {
		seq_puts(s, "powered off\n");
		return 0;
	}

	for (i = 0; i < ARRAY_SIZE(s5kgn3_dbg_regs); i++) {
		ret = cci_read(sensor->regmap, s5kgn3_dbg_regs[i].reg, &val, NULL);
		if (ret)
			seq_printf(s, "0x%04x %-16s error %d\n",
				   (u32)(s5kgn3_dbg_regs[i].reg & CCI_REG_ADDR_MASK),
				   s5kgn3_dbg_regs[i].name, ret);
		else
			seq_printf(s, "0x%04x %-16s 0x%04llx (%llu)\n",
				   (u32)(s5kgn3_dbg_regs[i].reg & CCI_REG_ADDR_MASK),
				   s5kgn3_dbg_regs[i].name, val, val);
	}

	pm_runtime_put(sensor->dev);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(s5kgn3_regs);

static int s5kgn3_parse_endpoint(struct s5kgn3 *sensor)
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
				       s5kgn3_link_freqs,
				       ARRAY_SIZE(s5kgn3_link_freqs),
				       &link_freq_bitmap);
out:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static void s5kgn3_put_bus_pads(void *data)
{
	pinctrl_put(data);
}

/*
 * The adapter's "on_i2c"/"off_i2c" states, as stock names them on the
 * hsi2c node (dtbo7.dts fragment@95, hsi2c_16). Optional: without them the
 * bus's pads are left as they are.
 */
static int s5kgn3_get_bus_pads(struct s5kgn3 *sensor, struct i2c_client *client)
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

	return devm_add_action_or_reset(sensor->dev, s5kgn3_put_bus_pads, p);
}

static void s5kgn3_put_eeprom(void *data)
{
	i2c_put_adapter(data);
}

/*
 * The module EEPROM, for the crosstalk calibration: samsung,cal-eeprom =
 * <&i2c-adapter address>. Optional; without it the full resolution mode
 * runs uncalibrated.
 */
static int s5kgn3_get_eeprom(struct s5kgn3 *sensor)
{
	struct of_phandle_args args;
	int ret;

	ret = of_parse_phandle_with_fixed_args(sensor->dev->of_node,
					       "samsung,cal-eeprom", 1, 0, &args);
	if (ret)
		return 0;

	sensor->eeprom_adap = of_get_i2c_adapter_by_node(args.np);
	of_node_put(args.np);
	if (!sensor->eeprom_adap)
		return dev_err_probe(sensor->dev, -EPROBE_DEFER,
				     "EEPROM bus not there yet\n");
	sensor->eeprom_addr = args.args[0];

	return devm_add_action_or_reset(sensor->dev, s5kgn3_put_eeprom,
					sensor->eeprom_adap);
}

static int s5kgn3_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5kgn3 *sensor;
	unsigned long rate;
	unsigned int i;
	char name[32];
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	sensor->dev = dev;

	if (mipi_index >= ARRAY_SIZE(s5kgn3_mipi))
		return dev_err_probe(dev, -EINVAL, "mipi_index %u out of range\n",
				     mipi_index);
	sensor->mipi = mipi_index;
	sensor->mode = s5kgn3_mode(0);

	ret = s5kgn3_get_eeprom(sensor);
	if (ret)
		return ret;

	v4l2_i2c_subdev_init(&sensor->sd, client, &s5kgn3_subdev_ops);
	sensor->sd.internal_ops = &s5kgn3_internal_ops;

	ret = s5kgn3_parse_endpoint(sensor);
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

	for (i = 0; i < S5KGN3_NUM_SUPPLIES; i++) {
		sensor->supplies[i] = devm_regulator_get(dev, s5kgn3_supply_names[i]);
		if (IS_ERR(sensor->supplies[i]))
			return dev_err_probe(dev, PTR_ERR(sensor->supplies[i]),
					     "%s supply\n", s5kgn3_supply_names[i]);
	}

	/* Asserted (low) from the start, as stock holds it at parse time */
	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset), "reset gpio\n");

	ret = s5kgn3_get_bus_pads(sensor, client);
	if (ret)
		return ret;

	sensor->inck = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->inck))
		return dev_err_probe(dev, PTR_ERR(sensor->inck), "clock\n");

	rate = clk_get_rate(sensor->inck);
	if (rate != S5KGN3_INCK_RATE)
		return dev_err_probe(dev, -EINVAL, "clock at %lu Hz, %u needed\n",
				     rate, S5KGN3_INCK_RATE);

	ret = s5kgn3_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "power on\n");

	ret = s5kgn3_identify(sensor);
	if (ret)
		goto err_power_off;

	ret = s5kgn3_init_controls(sensor);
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

	dev_info(dev, "C-PHY at %lld Msps (mipi_index %u)\n",
		 2 * s5kgn3_mipi[sensor->mipi].link_freq / 1000000, sensor->mipi);

	/* debugfs s5kgn3-<i2c device>/regs, e.g. s5kgn3-2-0010 */
	snprintf(name, sizeof(name), "s5kgn3-%s", dev_name(dev));
	sensor->debugfs = debugfs_create_dir(name, NULL);
	debugfs_create_file("regs", 0400, sensor->debugfs, sensor,
			    &s5kgn3_regs_fops);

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
	s5kgn3_power_off(dev);
	return ret;
}

static void s5kgn3_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5kgn3 *sensor = to_s5kgn3(sd);

	debugfs_remove_recursive(sensor->debugfs);
	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		s5kgn3_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(s5kgn3_pm_ops, s5kgn3_power_off,
				 s5kgn3_power_on, NULL);

static const struct of_device_id s5kgn3_of_match[] = {
	{ .compatible = "samsung,s5kgn3" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5kgn3_of_match);

static struct i2c_driver s5kgn3_driver = {
	.probe = s5kgn3_probe,
	.remove = s5kgn3_remove,
	.driver = {
		.name = "s5kgn3",
		.pm = pm_ptr(&s5kgn3_pm_ops),
		.of_match_table = s5kgn3_of_match,
	},
};
module_i2c_driver(s5kgn3_driver);

MODULE_DESCRIPTION("Samsung S5KGN3 image sensor driver");
MODULE_LICENSE("GPL");
