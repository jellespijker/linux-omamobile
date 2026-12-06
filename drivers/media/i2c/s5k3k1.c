// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S5K3K1 image sensor driver
 *
 * The S5K3K1 is the 10 MP 3x tele camera of the Samsung Galaxy S22
 * (SM-S901B, Exynos 2200): 3648x2736 active, MIPI CSI-2 D-PHY, 4 lanes,
 * 19.2 MHz input clock. Samsung does not publish its register map;
 * everything written here comes from Samsung's GPL camera driver for the
 * phone (ExtremeXT android_kernel_samsung_s5e9925 mirror,
 * drivers/media/platform/exynos/camera/sensor/module_framework/cis/):
 *
 *  - is-cis-3k1-setA-19p2.h, setting version "S5K3K1_EVT0_v2.4", MIPI
 *    table "R0_G0_EUR_Tele_Adaptive MIPI Table_19p2MHz_3K1_210915": the
 *    global setting and the mode table, copied verbatim (every entry is a
 *    16-bit write; the global setting has one 5 ms wait after its soft
 *    reset);
 *  - is-cis-3k1.h: the stand-alone (no dual sync) setting of stream-on;
 *  - is-cis-3k1.c: the stream, exposure, frame length and gain registers,
 *    cited at each use.
 *
 * One mode: "1824x1368_30fps", 2x2 binned 1824x1368 RAW10 at 30 fps,
 * 4 lanes at 2304 Mbit/s (link frequency 1152 MHz: the mode table's OP
 * PLL, 19.2 MHz / 3 (0x030e) * 180 (0x0310), the vendor's default
 * "1152 Mhz" MIPI setting). The phone's camera configuration
 * (is-vendor-config_rsv_v01.h, CONFIG_CAMERA_RSV_V01 in r0s.config) sets
 * CAMERA_3K1_MIRROR_FLIP, so stock streams with 0x0101 = 3 (mirror and
 * flip, the module is mounted upside down) and reports Bayer order GB/RG
 * (cis_3k1_probe()); this driver does the same.
 *
 * As on the other cameras of the phone the sensor also sends phase
 * detection data on virtual channel 1 (stock module node mode5 vc2: VC 1,
 * RAW10 228x340); the image is RAW10 on virtual channel 0.
 *
 * Power-up follows the stock power sequence (dtbo7.dts is_sensor_3k1
 * power_seq scenario_normal_on) for the sensor's own rails: the buck-boost
 * if given, BUCK2, VDDIO_1.8V_SUB, VDDIO_1.8V_CAM, VDDA_2.8V_SUB (300 us),
 * VDDD_1.05V_SUB (1 ms), the bus pads to I2C (10 us), reset released, the
 * clock on, 9 ms. The autofocus actuator's and the OIS's rails
 * (VDDAF_2.8V_SUB, VDDAF_3.2V_CAM, VDDD_3.2V_OIS, VDDOIS_2.8V_SUB,
 * VDDD_1.8V_OIS) belong to devices on other buses and are left off.
 * Power-down is stock's scenario_normal_off for the same rails: clock off,
 * reset, the bus pads off (100 us), VDDD, VDDA, VDDIO_CAM, VDDIO_SUB, BUCK2.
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

/* SMIA-style registers, as is-cis-3k1.c uses them */
#define S5K3K1_REG_MODEL_ID		CCI_REG16(0x0000)	/* log_3k1 "model_id" */
#define S5K3K1_REG_REVISION		CCI_REG16(0x0002)	/* stock rev_reg */
#define S5K3K1_REVISION			0xa000			/* rev_reg = <0x02 0x02 0xa000> */
#define S5K3K1_REG_FRAME_COUNT		CCI_REG8(0x0005)
/* stream_on: 0x0100 = 0x0103, mode_select 1 and image_orientation 3 */
#define S5K3K1_REG_MODE_ORIENT		CCI_REG16(0x0100)
#define S5K3K1_MODE_STREAMING_FLIP	0x0103
#define S5K3K1_REG_MODE_SELECT		CCI_REG8(0x0100)	/* stream_off */
#define S5K3K1_MODE_STANDBY		0x00
#define S5K3K1_REG_HOLD			CCI_REG8(0x0104)	/* group_param_hold_func */
#define S5K3K1_REG_EMB			CCI_REG8(0x0118)	/* mode_change: EMB header off */
#define S5K3K1_REG_COARSE_INT		CCI_REG16(0x0202)	/* set_exposure_time */
#define S5K3K1_REG_ANALOG_GAIN		CCI_REG16(0x0204)	/* set_analog_gain */
#define S5K3K1_REG_DIGITAL_GAIN		CCI_REG16(0x020e)	/* set_digital_gain */
#define S5K3K1_REG_FRAME_LENGTH		CCI_REG16(0x0340)	/* set_frame_duration */
#define S5K3K1_REG_TEST_PATTERN		CCI_REG16(0x0600)	/* sensor_cis_set_test_pattern */
#define S5K3K1_REG_FLL_SHIFT		CCI_REG8(0x0702)	/* long_term_exposure */
#define S5K3K1_REG_CIT_SHIFT		CCI_REG8(0x0704)

/* is-cis-3k1.h */
#define S5K3K1_EXPOSURE_MIN		0x6	/* COARSE_INTEGRATION_TIME_MIN */
#define S5K3K1_EXPOSURE_MARGIN		0x13	/* ..._MAX_MARGIN */
/* is-cis-3k1.c get_min/max_analog_gain: 0x20 = 1x .. 0x200 = 16x */
#define S5K3K1_AGAIN_MIN		0x20
#define S5K3K1_AGAIN_MAX		0x200
/* is-cis-3k1.c get_min/max_digital_gain: 0x100 = 1x .. 0x1000 */
#define S5K3K1_DGAIN_MIN		0x100
#define S5K3K1_DGAIN_MAX		0x1000
#define S5K3K1_FLL_MAX			0xffff

#define S5K3K1_INCK_RATE		19200000
/* sensor_3k1_pllinfo_A_19p2_1824x1368_30fps and the 1152 MHz MIPI setting */
#define S5K3K1_LINK_FREQ		1152000000ULL
#define S5K3K1_PIXEL_RATE		796610000ULL	/* pclk */
#define S5K3K1_FLL_DEFAULT		0x2baa		/* frame_length_lines */
#define S5K3K1_LLP			0x0947		/* line_length_pck */
/* About 1/60 s; the vendor leaves the exposure to its AE */
#define S5K3K1_EXPOSURE_DEFAULT		5000

/* Stock power_seq delays (us) */
#define S5K3K1_VDDA_DELAY_US		300
#define S5K3K1_VDDD_DELAY_US		1000
#define S5K3K1_I2C_ON_DELAY_US		10
#define S5K3K1_MCLK_DELAY_US		9000
#define S5K3K1_I2C_OFF_DELAY_US		100
/* The global setting's I2C_MODE_DELAY after the soft reset */
#define S5K3K1_RESET_DELAY_US		5000

#define S5K3K1_WIDTH			1824
#define S5K3K1_HEIGHT			1368
#define S5K3K1_MBUS_CODE		MEDIA_BUS_FMT_SGBRG10_1X10

/* is-cis-3k1-setA-19p2.h: sensor_3k1_setfile_A_19p2_Global up to its
 * I2C_MODE_DELAY of 5000 us (the soft reset, 0x6010 = 1)
 */
static const struct cci_reg_sequence s5k3k1_global_reset_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0x6010), 0x0001 },
};

/* is-cis-3k1-setA-19p2.h: the rest of sensor_3k1_setfile_A_19p2_Global
 * (310 writes)
 */
static const struct cci_reg_sequence s5k3k1_global_regs[] = {
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0x6214), 0xff7d },
	{ CCI_REG16(0x6218), 0x0000 },
	{ CCI_REG16(0x0136), 0x1300 },
	{ CCI_REG16(0x013e), 0x00c8 },
	{ CCI_REG16(0x6000), 0x0085 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x8e70 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x82b8 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x2de9 },
	{ CCI_REG16(0x6f12), 0xf041 },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x4fd1 },
	{ CCI_REG16(0x6f12), 0x0021 },
	{ CCI_REG16(0x6f12), 0x0120 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0xb6f8 },
	{ CCI_REG16(0x6f12), 0x4d49 },
	{ CCI_REG16(0x6f12), 0xb1f8 },
	{ CCI_REG16(0x6f12), 0x8008 },
	{ CCI_REG16(0x6f12), 0x020a },
	{ CCI_REG16(0x6f12), 0x4c48 },
	{ CCI_REG16(0x6f12), 0x0068 },
	{ CCI_REG16(0x6f12), 0x80f8 },
	{ CCI_REG16(0x6f12), 0xc020 },
	{ CCI_REG16(0x6f12), 0x91f8 },
	{ CCI_REG16(0x6f12), 0x8128 },
	{ CCI_REG16(0x6f12), 0x80f8 },
	{ CCI_REG16(0x6f12), 0xc220 },
	{ CCI_REG16(0x6f12), 0x91f8 },
	{ CCI_REG16(0x6f12), 0x7828 },
	{ CCI_REG16(0x6f12), 0x00f8 },
	{ CCI_REG16(0x6f12), 0xb82f },
	{ CCI_REG16(0x6f12), 0x91f8 },
	{ CCI_REG16(0x6f12), 0x7628 },
	{ CCI_REG16(0x6f12), 0x8270 },
	{ CCI_REG16(0x6f12), 0x91f8 },
	{ CCI_REG16(0x6f12), 0x7b18 },
	{ CCI_REG16(0x6f12), 0x0171 },
	{ CCI_REG16(0x6f12), 0x0021 },
	{ CCI_REG16(0x6f12), 0x0846 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x9cf8 },
	{ CCI_REG16(0x6f12), 0x4248 },
	{ CCI_REG16(0x6f12), 0x434c },
	{ CCI_REG16(0x6f12), 0x434e },
	{ CCI_REG16(0x6f12), 0x0068 },
	{ CCI_REG16(0x6f12), 0x434a },
	{ CCI_REG16(0x6f12), 0x4ff0 },
	{ CCI_REG16(0x6f12), 0x200c },
	{ CCI_REG16(0x6f12), 0xc08a },
	{ CCI_REG16(0x6f12), 0xa51e },
	{ CCI_REG16(0x6f12), 0xb71c },
	{ CCI_REG16(0x6f12), 0x931c },
	{ CCI_REG16(0x6f12), 0x4149 },
	{ CCI_REG16(0x6f12), 0xbceb },
	{ CCI_REG16(0x6f12), 0x102f },
	{ CCI_REG16(0x6f12), 0x0fd1 },
	{ CCI_REG16(0x6f12), 0x4868 },
	{ CCI_REG16(0x6f12), 0x2080 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x2880 },
	{ CCI_REG16(0x6f12), 0x087a },
	{ CCI_REG16(0x6f12), 0x3080 },
	{ CCI_REG16(0x6f12), 0x4889 },
	{ CCI_REG16(0x6f12), 0x3880 },
	{ CCI_REG16(0x6f12), 0x087b },
	{ CCI_REG16(0x6f12), 0x18b1 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0x1080 },
	{ CCI_REG16(0x6f12), 0xc889 },
	{ CCI_REG16(0x6f12), 0x13e0 },
	{ CCI_REG16(0x6f12), 0x0120 },
	{ CCI_REG16(0x6f12), 0xfae7 },
	{ CCI_REG16(0x6f12), 0x4ff0 },
	{ CCI_REG16(0x6f12), 0x220c },
	{ CCI_REG16(0x6f12), 0xbceb },
	{ CCI_REG16(0x6f12), 0x102f },
	{ CCI_REG16(0x6f12), 0x0dd1 },
	{ CCI_REG16(0x6f12), 0x0869 },
	{ CCI_REG16(0x6f12), 0x2080 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x2880 },
	{ CCI_REG16(0x6f12), 0x087d },
	{ CCI_REG16(0x6f12), 0x3080 },
	{ CCI_REG16(0x6f12), 0xc88a },
	{ CCI_REG16(0x6f12), 0x3880 },
	{ CCI_REG16(0x6f12), 0x087e },
	{ CCI_REG16(0x6f12), 0x28b1 },
	{ CCI_REG16(0x6f12), 0x0020 },
	{ CCI_REG16(0x6f12), 0x1080 },
	{ CCI_REG16(0x6f12), 0x488b },
	{ CCI_REG16(0x6f12), 0x1880 },
	{ CCI_REG16(0x6f12), 0xbde8 },
	{ CCI_REG16(0x6f12), 0xf081 },
	{ CCI_REG16(0x6f12), 0x0120 },
	{ CCI_REG16(0x6f12), 0xf8e7 },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x06d1 },
	{ CCI_REG16(0x6f12), 0x2648 },
	{ CCI_REG16(0x6f12), 0x2449 },
	{ CCI_REG16(0x6f12), 0x0068 },
	{ CCI_REG16(0x6f12), 0xb0f8 },
	{ CCI_REG16(0x6f12), 0xe001 },
	{ CCI_REG16(0x6f12), 0xc1f8 },
	{ CCI_REG16(0x6f12), 0x7802 },
	{ CCI_REG16(0x6f12), 0x7047 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x5fb8 },
	{ CCI_REG16(0x6f12), 0x10b5 },
	{ CCI_REG16(0x6f12), 0x0128 },
	{ CCI_REG16(0x6f12), 0x13d1 },
	{ CCI_REG16(0x6f12), 0x1e4c },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x3607 },
	{ CCI_REG16(0x6f12), 0x0128 },
	{ CCI_REG16(0x6f12), 0x0ed1 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x3407 },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x0ad0 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x56f8 },
	{ CCI_REG16(0x6f12), 0x0028 },
	{ CCI_REG16(0x6f12), 0x06d0 },
	{ CCI_REG16(0x6f12), 0x94f8 },
	{ CCI_REG16(0x6f12), 0x3507 },
	{ CCI_REG16(0x6f12), 0xc007 },
	{ CCI_REG16(0x6f12), 0x02d1 },
	{ CCI_REG16(0x6f12), 0x0120 },
	{ CCI_REG16(0x6f12), 0x84f8 },
	{ CCI_REG16(0x6f12), 0x3907 },
	{ CCI_REG16(0x6f12), 0x10bd },
	{ CCI_REG16(0x6f12), 0x1348 },
	{ CCI_REG16(0x6f12), 0x10b5 },
	{ CCI_REG16(0x6f12), 0x1949 },
	{ CCI_REG16(0x6f12), 0x1a4a },
	{ CCI_REG16(0x6f12), 0xc0f8 },
	{ CCI_REG16(0x6f12), 0x0017 },
	{ CCI_REG16(0x6f12), 0x511a },
	{ CCI_REG16(0x6f12), 0xa0f8 },
	{ CCI_REG16(0x6f12), 0x0417 },
	{ CCI_REG16(0x6f12), 0x1848 },
	{ CCI_REG16(0x6f12), 0x0321 },
	{ CCI_REG16(0x6f12), 0x90f8 },
	{ CCI_REG16(0x6f12), 0xf820 },
	{ CCI_REG16(0x6f12), 0x47f6 },
	{ CCI_REG16(0x6f12), 0x0240 },
	{ CCI_REG16(0x6f12), 0x00f0 },
	{ CCI_REG16(0x6f12), 0x40f8 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x1b10 },
	{ CCI_REG16(0x6f12), 0x144c },
	{ CCI_REG16(0x6f12), 0xe062 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x7300 },
	{ CCI_REG16(0x6f12), 0x6065 },
	{ CCI_REG16(0x6f12), 0x0d48 },
	{ CCI_REG16(0x6f12), 0x0078 },
	{ CCI_REG16(0x6f12), 0x38b1 },
	{ CCI_REG16(0x6f12), 0x0022 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x6f01 },
	{ CCI_REG16(0x6f12), 0xa36e },
	{ CCI_REG16(0x6f12), 0x0f48 },
	{ CCI_REG16(0x6f12), 0x9847 },
	{ CCI_REG16(0x6f12), 0x0f49 },
	{ CCI_REG16(0x6f12), 0x0860 },
	{ CCI_REG16(0x6f12), 0xaff2 },
	{ CCI_REG16(0x6f12), 0x7700 },
	{ CCI_REG16(0x6f12), 0xe064 },
	{ CCI_REG16(0x6f12), 0x10bd },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x4740 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x5120 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x0c30 },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0xf470 },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0x9e00 },
	{ CCI_REG16(0x6f12), 0x4000 },
	{ CCI_REG16(0x6f12), 0xff00 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x9030 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x9054 },
	{ CCI_REG16(0x6f12), 0x2001 },
	{ CCI_REG16(0x6f12), 0xea00 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x13c0 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x4420 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0be7 },
	{ CCI_REG16(0x6f12), 0x2000 },
	{ CCI_REG16(0x6f12), 0x9050 },
	{ CCI_REG16(0x6f12), 0x42f2 },
	{ CCI_REG16(0x6f12), 0x5d6c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x010c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x40f6 },
	{ CCI_REG16(0x6f12), 0x693c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x40f6 },
	{ CCI_REG16(0x6f12), 0xdf1c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x48f6 },
	{ CCI_REG16(0x6f12), 0x274c },
	{ CCI_REG16(0x6f12), 0xc0f2 },
	{ CCI_REG16(0x6f12), 0x000c },
	{ CCI_REG16(0x6f12), 0x6047 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x4280 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x00a3 },
	{ CCI_REG16(0x6f12), 0x0400 },
	{ CCI_REG16(0x6f12), 0x0050 },
	{ CCI_REG16(0x6f12), 0x0018 },
	{ CCI_REG16(0x6f12), 0x4280 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x016b },
	{ CCI_REG16(0x6f12), 0x0400 },
	{ CCI_REG16(0x6f12), 0x03c0 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x602a), 0x001e },
	{ CCI_REG16(0x6f12), 0x000b },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x2ae6 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x6f12), 0x0fa0 },
	{ CCI_REG16(0x602a), 0x3a5e },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x602a), 0xfa08 },
	{ CCI_REG16(0x6f12), 0x000e },
	{ CCI_REG16(0x6f12), 0x0011 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x3716 },
	{ CCI_REG16(0x6f12), 0x00c0 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x602a), 0xf466 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x337a },
	{ CCI_REG16(0x6f12), 0x006f },
	{ CCI_REG16(0x602a), 0x32a4 },
	{ CCI_REG16(0x6f12), 0x2b0a },
	{ CCI_REG16(0x602a), 0x32a8 },
	{ CCI_REG16(0x6f12), 0xdfcd },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x602a), 0xf472 },
	{ CCI_REG16(0x6f12), 0x001f },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x3d66 },
	{ CCI_REG16(0x6f12), 0x0001 },
	{ CCI_REG16(0x602a), 0x1350 },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x6f12), 0x49f0 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x602a), 0x0118 },
	{ CCI_REG16(0x6f12), 0x0002 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x14ba },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x602a), 0x0116 },
	{ CCI_REG16(0x6f12), 0x2b00 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x1492 },
	{ CCI_REG16(0x6f12), 0x0100 },
	{ CCI_REG16(0x6028), 0x4000 },
	{ CCI_REG16(0x602a), 0x6b5e },
	{ CCI_REG16(0x6f12), 0xff00 },
	{ CCI_REG16(0x6f12), 0x0fff },
	{ CCI_REG16(0x602a), 0x6b76 },
	{ CCI_REG16(0x6f12), 0x0000 },
	{ CCI_REG16(0x602a), 0x6b72 },
	{ CCI_REG16(0x6f12), 0x3e00 },
	{ CCI_REG16(0x6028), 0x2000 },
	{ CCI_REG16(0x602a), 0x3b5a },
	{ CCI_REG16(0x6f12), 0x0201 },
	{ CCI_REG16(0x602a), 0x3a50 },
	{ CCI_REG16(0x6f12), 0x193c },
};

/* is-cis-3k1-setA-19p2.h: sensor_3k1_setfile_A_19p2_1824x1368_30fps
 * (113 writes)
 */
static const struct cci_reg_sequence s5k3k1_1824x1368_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x13de), 0xafc8 },
	{ CCI_REG16(0x1480), 0x0000 },
	{ CCI_REG16(0x1488), 0x0040 },
	{ CCI_REG16(0x2af0), 0x0010 },
	{ CCI_REG16(0x2af2), 0x000e },
	{ CCI_REG16(0x2b00), 0x0101 },
	{ CCI_REG16(0x2bac), 0x001c },
	{ CCI_REG16(0x2bae), 0x003d },
	{ CCI_REG16(0x2bb0), 0x0021 },
	{ CCI_REG16(0x2c2a), 0x0042 },
	{ CCI_REG16(0x2c2c), 0x0038 },
	{ CCI_REG16(0x327e), 0x021d },
	{ CCI_REG16(0x3288), 0x0101 },
	{ CCI_REG16(0x32a0), 0x0000 },
	{ CCI_REG16(0x32a2), 0x4480 },
	{ CCI_REG16(0x32ac), 0x038f },
	{ CCI_REG16(0x3384), 0x7c42 },
	{ CCI_REG16(0x33a8), 0x0300 },
	{ CCI_REG16(0x3706), 0x0090 },
	{ CCI_REG16(0x3708), 0x0000 },
	{ CCI_REG16(0x3710), 0x0003 },
	{ CCI_REG16(0x3ac4), 0x0720 },
	{ CCI_REG16(0x3ac8), 0x0558 },
	{ CCI_REG16(0x3bae), 0x0005 },
	{ CCI_REG16(0x3bc4), 0x000f },
	{ CCI_REG16(0x3c06), 0x0005 },
	{ CCI_REG16(0x3c1c), 0x000f },
	{ CCI_REG16(0x3c5e), 0x0005 },
	{ CCI_REG16(0x3c74), 0x000f },
	{ CCI_REG16(0x3cb6), 0x0005 },
	{ CCI_REG16(0x3ccc), 0x000f },
	{ CCI_REG16(0x3d0e), 0x0005 },
	{ CCI_REG16(0x3d24), 0x000f },
	{ CCI_REG16(0x3d60), 0x0200 },
	{ CCI_REG16(0x4172), 0x1f90 },
	{ CCI_REG16(0x4174), 0x1f90 },
	{ CCI_REG16(0x4176), 0x1f90 },
	{ CCI_REG16(0x4178), 0x1f90 },
	{ CCI_REG16(0x417a), 0x1f90 },
	{ CCI_REG16(0x417c), 0x1f90 },
	{ CCI_REG16(0x417e), 0x1f90 },
	{ CCI_REG16(0x4180), 0x1f90 },
	{ CCI_REG16(0x4182), 0x1f90 },
	{ CCI_REG16(0x4184), 0x1f90 },
	{ CCI_REG16(0x4186), 0x1f90 },
	{ CCI_REG16(0x4188), 0x1f90 },
	{ CCI_REG16(0x418a), 0x1f90 },
	{ CCI_REG16(0x418c), 0x1f90 },
	{ CCI_REG16(0x418e), 0x1f90 },
	{ CCI_REG16(0x4190), 0x1f90 },
	{ CCI_REG16(0x4218), 0x0101 },
	{ CCI_REG16(0x4260), 0x0008 },
	{ CCI_REG16(0x4262), 0x0801 },
	{ CCI_REG16(0x4264), 0x0200 },
	{ CCI_REG16(0x4268), 0x0002 },
	{ CCI_REG16(0x42d6), 0x0000 },
	{ CCI_REG16(0x42e0), 0x0100 },
	{ CCI_REG16(0x42e2), 0x0000 },
	{ CCI_REG16(0x4500), 0xf5b0 },
	{ CCI_REG16(0x4502), 0x0000 },
	{ CCI_REG16(0x4504), 0xf5b2 },
	{ CCI_REG16(0x4506), 0x0000 },
	{ CCI_REG16(0x4508), 0xf5b8 },
	{ CCI_REG16(0x450a), 0x0000 },
	{ CCI_REG16(0x4690), 0x0000 },
	{ CCI_REG16(0x4698), 0x0000 },
	{ CCI_REG16(0x9034), 0x0000 },
	{ CCI_REG16(0x9036), 0x4480 },
	{ CCI_REG16(0x9038), 0x0100 },
	{ CCI_REG16(0x903a), 0x0000 },
	{ CCI_REG16(0x903c), 0x00a7 },
	{ CCI_REG16(0x903e), 0x0040 },
	{ CCI_REG16(0x9040), 0x0000 },
	{ CCI_REG16(0x9042), 0x4480 },
	{ CCI_REG16(0x9044), 0x01ce },
	{ CCI_REG16(0x9046), 0x0000 },
	{ CCI_REG16(0x9048), 0x00ab },
	{ CCI_REG16(0x904a), 0x0040 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0114), 0x0301 },
	{ CCI_REG16(0x0300), 0x0004 },
	{ CCI_REG16(0x0302), 0x0001 },
	{ CCI_REG16(0x0304), 0x0003 },
	{ CCI_REG16(0x0306), 0x00f9 },
	{ CCI_REG16(0x0308), 0x0004 },
	{ CCI_REG16(0x030a), 0x0001 },
	{ CCI_REG16(0x030c), 0x0001 },
	{ CCI_REG16(0x030e), 0x0003 },
	{ CCI_REG16(0x0310), 0x00b4 },
	{ CCI_REG16(0x0312), 0x0000 },
	{ CCI_REG16(0x0340), 0x2baa },
	{ CCI_REG16(0x0342), 0x0947 },
	{ CCI_REG16(0x0344), 0x0058 },
	{ CCI_REG16(0x0346), 0x0040 },
	{ CCI_REG16(0x0348), 0x0eb7 },
	{ CCI_REG16(0x034a), 0x0b1f },
	{ CCI_REG16(0x034c), 0x0720 },
	{ CCI_REG16(0x034e), 0x0558 },
	{ CCI_REG16(0x0350), 0x0008 },
	{ CCI_REG16(0x0352), 0x000c },
	{ CCI_REG16(0x0380), 0x0001 },
	{ CCI_REG16(0x0382), 0x0003 },
	{ CCI_REG16(0x0384), 0x0001 },
	{ CCI_REG16(0x0386), 0x0003 },
	{ CCI_REG16(0x0404), 0x1000 },
	{ CCI_REG16(0x0900), 0x0122 },
	{ CCI_REG16(0x0d00), 0x0101 },
	{ CCI_REG16(0x0d02), 0x0101 },
	{ CCI_REG16(0x0d04), 0x0101 },
	{ CCI_REG16(0x6000), 0x0085 },
};

/* is-cis-3k1.h: sensor_3k1_cis_dual_standalone_settings, written by
 * sensor_3k1_cis_stream_on() outside live focus (21 writes)
 */
static const struct cci_reg_sequence s5k3k1_standalone_regs[] = {
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0005 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x0a70), 0x0000 },
	{ CCI_REG16(0x0a72), 0x0000 },
	{ CCI_REG16(0x0a74), 0x0000 },
	{ CCI_REG16(0x0a76), 0x0000 },
	{ CCI_REG16(0x0a78), 0x0000 },
	{ CCI_REG16(0x0a7a), 0x0001 },
	{ CCI_REG16(0x0a7c), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x2000 },
	{ CCI_REG16(0x1420), 0x0114 },
	{ CCI_REG16(0x4372), 0x0000 },
	{ CCI_REG16(0x43c2), 0x0001 },
	{ CCI_REG16(0x4360), 0x0000 },
	{ CCI_REG16(0x4362), 0x0000 },
	{ CCI_REG16(0x4364), 0x0000 },
	{ CCI_REG16(0x43c6), 0x0000 },
	{ CCI_REG16(0x14b2), 0x0000 },
	{ CCI_REG16(0xfcfc), 0x4000 },
	{ CCI_REG16(0x6000), 0x0085 },
};

/*
 * Analog crop of the mode table (0x0344-0x034a: x 0x0058-0x0eb7,
 * y 0x0040-0x0b1f), binned 2x2 (0x0900 = 0x0122) and scaled (0x0404) to
 * 1824x1368. The pixel array is at least as large as the crop's end; the
 * vendor states only the 3648x2736 active size (SENSOR_3K1_MAX_WIDTH/
 * HEIGHT), so the native size given here is the crop's bottom right.
 */
#define S5K3K1_CROP_LEFT		0x0058
#define S5K3K1_CROP_TOP			0x0040
#define S5K3K1_CROP_WIDTH		(0x0eb7 - 0x0058 + 1)
#define S5K3K1_CROP_HEIGHT		(0x0b1f - 0x0040 + 1)
#define S5K3K1_NATIVE_WIDTH		(0x0eb7 + 1)
#define S5K3K1_NATIVE_HEIGHT		(0x0b1f + 1)

/* In stock power-on order (scenario_normal_on 5, 20, 25, 30, 40) */
static const char * const s5k3k1_supply_names[] = {
	"buck2",	/* S2MPB02_BUCK2, 1.3 V */
	"vddio-sub",	/* VDDIO_1.8V_SUB */
	"vddio-cam",	/* VDDIO_1.8V_CAM */
	"vdda",		/* VDDA_2.8V_SUB */
	"vddd",		/* VDDD_1.05V_SUB */
};

#define S5K3K1_NUM_SUPPLIES	ARRAY_SIZE(s5k3k1_supply_names)
#define S5K3K1_SUPPLY_VDDA	3
#define S5K3K1_SUPPLY_VDDD	4

/* Stock scenario_normal_off 80-140: VDDD, VDDA, VDDIO_CAM, VDDIO_SUB, BUCK2 */
static const unsigned int s5k3k1_supply_off_order[S5K3K1_NUM_SUPPLIES] = {
	4, 3, 2, 1, 0,
};

static const s64 s5k3k1_link_freqs[] = {
	S5K3K1_LINK_FREQ,
};

static const char * const s5k3k1_test_pattern_menu[] = {
	"Disabled",
	"Solid Color",
	"Color Bars",
};

/*
 * sensor_cis_set_test_pattern(): 0x0600 = 0 or 1 (solid colour). 2 is the
 * SMIA colour bar pattern, which the vendor does not use.
 */
static const u16 s5k3k1_test_pattern_val[] = {
	0x0000,
	0x0001,
	0x0002,
};

struct s5k3k1 {
	struct device *dev;
	struct regmap *regmap;
	struct v4l2_subdev sd;
	struct media_pad pad;

	struct regulator *bb;
	struct regulator *supplies[S5K3K1_NUM_SUPPLIES];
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

static inline struct s5k3k1 *to_s5k3k1(struct v4l2_subdev *sd)
{
	return container_of(sd, struct s5k3k1, sd);
}

static int s5k3k1_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct s5k3k1 *sensor = container_of(ctrl->handler, struct s5k3k1, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		int exp_max = S5K3K1_HEIGHT + ctrl->val - S5K3K1_EXPOSURE_MARGIN;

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
		cci_write(sensor->regmap, S5K3K1_REG_FRAME_LENGTH,
			  S5K3K1_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, S5K3K1_REG_COARSE_INT, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(sensor->regmap, S5K3K1_REG_ANALOG_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		cci_write(sensor->regmap, S5K3K1_REG_DIGITAL_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(sensor->regmap, S5K3K1_REG_TEST_PATTERN,
			  s5k3k1_test_pattern_val[ctrl->val], &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(sensor->dev);

	return ret;
}

static const struct v4l2_ctrl_ops s5k3k1_ctrl_ops = {
	.s_ctrl = s5k3k1_s_ctrl,
};

static int s5k3k1_init_controls(struct s5k3k1 *sensor)
{
	struct v4l2_ctrl_handler *hdl = &sensor->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int vblank = S5K3K1_FLL_DEFAULT - S5K3K1_HEIGHT;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 10);

	ctrl = v4l2_ctrl_new_int_menu(hdl, &s5k3k1_ctrl_ops, V4L2_CID_LINK_FREQ,
				      ARRAY_SIZE(s5k3k1_link_freqs) - 1, 0,
				      s5k3k1_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &s5k3k1_ctrl_ops, V4L2_CID_PIXEL_RATE,
			  S5K3K1_PIXEL_RATE, S5K3K1_PIXEL_RATE, 1,
			  S5K3K1_PIXEL_RATE);

	ctrl = v4l2_ctrl_new_std(hdl, &s5k3k1_ctrl_ops, V4L2_CID_HBLANK,
				 S5K3K1_LLP - S5K3K1_WIDTH,
				 S5K3K1_LLP - S5K3K1_WIDTH, 1,
				 S5K3K1_LLP - S5K3K1_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->vblank = v4l2_ctrl_new_std(hdl, &s5k3k1_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   S5K3K1_FLL_MAX - S5K3K1_HEIGHT, 1,
					   vblank);

	sensor->exposure = v4l2_ctrl_new_std(hdl, &s5k3k1_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     S5K3K1_EXPOSURE_MIN,
					     S5K3K1_FLL_DEFAULT - S5K3K1_EXPOSURE_MARGIN,
					     1, S5K3K1_EXPOSURE_DEFAULT);

	v4l2_ctrl_new_std(hdl, &s5k3k1_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  S5K3K1_AGAIN_MIN, S5K3K1_AGAIN_MAX, 1, S5K3K1_AGAIN_MIN);

	v4l2_ctrl_new_std(hdl, &s5k3k1_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  S5K3K1_DGAIN_MIN, S5K3K1_DGAIN_MAX, 1, S5K3K1_DGAIN_MIN);

	v4l2_ctrl_new_std_menu_items(hdl, &s5k3k1_ctrl_ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(s5k3k1_test_pattern_menu) - 1,
				     0, 0, s5k3k1_test_pattern_menu);

	v4l2_ctrl_new_fwnode_properties(hdl, &s5k3k1_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	sensor->sd.ctrl_handler = hdl;

	return 0;
}

/*
 * Bring-up, as in the imx374 driver: trace_delay_ms announces each register
 * write of the stream-on before it is made and waits; stream_stop_after
 * ends the stream-on after a step: 1 powered, 2 global setting, 3 mode
 * table and the mode's other registers, 4 controls, 0 (default) all,
 * ending with streaming on.
 */
static unsigned int trace_delay_ms;
module_param(trace_delay_ms, uint, 0644);
MODULE_PARM_DESC(trace_delay_ms, "Announce each stream-on register write and sleep this many ms (0: off)");

static unsigned int stream_stop_after;
module_param(stream_stop_after, uint, 0644);
MODULE_PARM_DESC(stream_stop_after, "End the stream-on after this step (0: all)");

static void s5k3k1_trace(struct s5k3k1 *sensor, u32 reg, u64 val)
{
	unsigned int ms = READ_ONCE(trace_delay_ms);

	if (!ms)
		return;
	dev_info(sensor->dev, "about to write 0x%04x = 0x%04llx\n",
		 (u32)(reg & CCI_REG_ADDR_MASK), val);
	msleep(ms);
}

static void s5k3k1_write(struct s5k3k1 *sensor, u32 reg, u64 val, int *err)
{
	if (err && *err)
		return;
	s5k3k1_trace(sensor, reg, val);
	cci_write(sensor->regmap, reg, val, err);
}

static void s5k3k1_write_table(struct s5k3k1 *sensor, const char *name,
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
		s5k3k1_write(sensor, regs[i].reg, regs[i].val, err);
}

static int s5k3k1_setup(struct s5k3k1 *sensor)
{
	int ret = 0;

	/* sensor_3k1_cis_set_global_setting(), its delay as stock's */
	s5k3k1_write_table(sensor, "the global setting's reset",
			   s5k3k1_global_reset_regs,
			   ARRAY_SIZE(s5k3k1_global_reset_regs), &ret);
	if (!ret)
		fsleep(S5K3K1_RESET_DELAY_US);
	s5k3k1_write_table(sensor, "the global setting", s5k3k1_global_regs,
			   ARRAY_SIZE(s5k3k1_global_regs), &ret);
	if (!ret && stream_stop_after == 2)
		return -ECANCELED;
	/* sensor_3k1_cis_mode_change(): the mode table, EMB header off */
	s5k3k1_write_table(sensor, "the 1824x1368 mode", s5k3k1_1824x1368_regs,
			   ARRAY_SIZE(s5k3k1_1824x1368_regs), &ret);
	s5k3k1_write(sensor, S5K3K1_REG_EMB, 0x00, &ret);
	/* sensor_3k1_cis_long_term_exposure(), normal mode: no shift */
	s5k3k1_write(sensor, S5K3K1_REG_FLL_SHIFT, 0x00, &ret);
	s5k3k1_write(sensor, S5K3K1_REG_CIT_SHIFT, 0x00, &ret);
	if (!ret && stream_stop_after == 3)
		return -ECANCELED;

	return ret;
}

/* Bring-up: what the sensor holds right after stream-on, read back */
static void s5k3k1_log_regs(struct s5k3k1 *sensor)
{
	u64 page = 0, cit = 0, again = 0, dgain = 0, fll = 0, llp = 0;
	int ret = 0;

	cci_read(sensor->regmap, CCI_REG16(0xfcfc), &page, &ret);
	cci_read(sensor->regmap, S5K3K1_REG_COARSE_INT, &cit, &ret);
	cci_read(sensor->regmap, S5K3K1_REG_ANALOG_GAIN, &again, &ret);
	cci_read(sensor->regmap, S5K3K1_REG_DIGITAL_GAIN, &dgain, &ret);
	cci_read(sensor->regmap, S5K3K1_REG_FRAME_LENGTH, &fll, &ret);
	cci_read(sensor->regmap, CCI_REG16(0x0342), &llp, &ret);
	dev_info(sensor->dev, "read back (%d): page 0x%04llx coarse_int %llu analogue_gain 0x%04llx digital_gain 0x%04llx frame_length %llu line_length %llu; controls exposure %d vblank %d\n",
		 ret, page, cit, again, dgain, fll, llp,
		 sensor->exposure->val, sensor->vblank->val);
}

static int s5k3k1_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct s5k3k1 *sensor = to_s5k3k1(sd);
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

	ret = s5k3k1_setup(sensor);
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
	 * sensor_3k1_cis_stream_on(): hold released, the stand-alone
	 * setting, then 0x0100 = 0x0103 (CAMERA_3K1_MIRROR_FLIP)
	 */
	s5k3k1_write(sensor, S5K3K1_REG_HOLD, 0x00, &ret);
	s5k3k1_write_table(sensor, "the stand-alone setting",
			   s5k3k1_standalone_regs,
			   ARRAY_SIZE(s5k3k1_standalone_regs), &ret);
	s5k3k1_write(sensor, S5K3K1_REG_MODE_ORIENT,
		     S5K3K1_MODE_STREAMING_FLIP, &ret);
	if (ret)
		goto err_rpm_put;
	dev_info(sensor->dev, "streaming\n");
	s5k3k1_log_regs(sensor);

	return 0;

err_stop:
	dev_info(sensor->dev, "stream-on: stopped after step %u as asked\n",
		 stream_stop_after);
err_rpm_put:
	pm_runtime_put_autosuspend(sensor->dev);
	return ret;
}

static int s5k3k1_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct s5k3k1 *sensor = to_s5k3k1(sd);
	u64 count = 0;
	int ret = 0;

	/* sensor_3k1_cis_stream_off(): hold released, 0x0100 = 0 */
	cci_write(sensor->regmap, S5K3K1_REG_HOLD, 0x00, &ret);
	cci_read(sensor->regmap, S5K3K1_REG_FRAME_COUNT, &count, &ret);
	cci_write(sensor->regmap, S5K3K1_REG_MODE_SELECT, S5K3K1_MODE_STANDBY,
		  &ret);
	dev_dbg(sensor->dev, "stream off, frame count %llu\n", count);

	pm_runtime_put_autosuspend(sensor->dev);

	return ret;
}

static void s5k3k1_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = S5K3K1_WIDTH;
	fmt->height = S5K3K1_HEIGHT;
	fmt->code = S5K3K1_MBUS_CODE;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int s5k3k1_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = S5K3K1_MBUS_CODE;

	return 0;
}

static int s5k3k1_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != S5K3K1_MBUS_CODE)
		return -EINVAL;

	fse->min_width = S5K3K1_WIDTH;
	fse->max_width = S5K3K1_WIDTH;
	fse->min_height = S5K3K1_HEIGHT;
	fse->max_height = S5K3K1_HEIGHT;

	return 0;
}

static int s5k3k1_set_format(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state,
			     struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked, this is what there is */
	s5k3k1_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int s5k3k1_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r.left = S5K3K1_CROP_LEFT;
		sel->r.top = S5K3K1_CROP_TOP;
		sel->r.width = S5K3K1_CROP_WIDTH;
		sel->r.height = S5K3K1_CROP_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = S5K3K1_NATIVE_WIDTH;
		sel->r.height = S5K3K1_NATIVE_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

/* The image on virtual channel 0; the PDAF data on VC 1 is not described */
static int s5k3k1_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
				 struct v4l2_mbus_frame_desc *fd)
{
	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
	fd->num_entries = 1;
	fd->entry[0].pixelcode = S5K3K1_MBUS_CODE;
	fd->entry[0].stream = 0;
	fd->entry[0].bus.csi2.vc = 0;
	fd->entry[0].bus.csi2.dt = MIPI_CSI2_DT_RAW10;

	return 0;
}

static int s5k3k1_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	s5k3k1_fill_format(v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static const struct v4l2_subdev_video_ops s5k3k1_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops s5k3k1_pad_ops = {
	.enum_mbus_code = s5k3k1_enum_mbus_code,
	.enum_frame_size = s5k3k1_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = s5k3k1_set_format,
	.get_selection = s5k3k1_get_selection,
	.get_frame_desc = s5k3k1_get_frame_desc,
	.enable_streams = s5k3k1_enable_streams,
	.disable_streams = s5k3k1_disable_streams,
};

static const struct v4l2_subdev_ops s5k3k1_subdev_ops = {
	.video = &s5k3k1_video_ops,
	.pad = &s5k3k1_pad_ops,
};

static const struct v4l2_subdev_internal_ops s5k3k1_internal_ops = {
	.init_state = s5k3k1_init_state,
};

static void s5k3k1_supplies_off(struct s5k3k1 *sensor)
{
	unsigned int i;

	for (i = 0; i < S5K3K1_NUM_SUPPLIES; i++)
		regulator_disable(sensor->supplies[s5k3k1_supply_off_order[i]]);
	if (sensor->bb)
		regulator_disable(sensor->bb);
}

static int s5k3k1_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3k1 *sensor = to_s5k3k1(sd);
	unsigned int i;
	int ret;

	/* Held in reset while the rails come up (stock: low at parse time) */
	gpiod_set_value_cansleep(sensor->reset, 1);

	if (sensor->bb) {
		ret = regulator_enable(sensor->bb);
		if (ret)
			return ret;
	}

	for (i = 0; i < S5K3K1_NUM_SUPPLIES; i++) {
		ret = regulator_enable(sensor->supplies[i]);
		if (ret) {
			dev_err(dev, "%s supply: %d\n", s5k3k1_supply_names[i], ret);
			while (i--)
				regulator_disable(sensor->supplies[i]);
			if (sensor->bb)
				regulator_disable(sensor->bb);
			return ret;
		}
		if (i == S5K3K1_SUPPLY_VDDA)
			fsleep(S5K3K1_VDDA_DELAY_US);
		else if (i == S5K3K1_SUPPLY_VDDD)
			fsleep(S5K3K1_VDDD_DELAY_US);
	}

	/*
	 * Stock on_i2c (scenario_normal_on 50, 10 us): the bus's pads go to
	 * the I2C function only now that VDDIO is up; they are inputs
	 * without pull while the sensor is off.
	 */
	if (sensor->bus_on)
		pinctrl_select_state(sensor->bus_pinctrl, sensor->bus_on);
	fsleep(S5K3K1_I2C_ON_DELAY_US);

	/* Stock releases reset, then starts the clock */
	gpiod_set_value_cansleep(sensor->reset, 0);

	/*
	 * The MCLK pad to its clock function (stock pin2 = sensor_mclk3_fn
	 * before MCLK on, scenario_normal_on 70/80): "default" the clock
	 * function, "sleep" the output pulled down that stock leaves it in
	 * when off (pin1 = sensor_mclk3_out).
	 */
	pinctrl_pm_select_default_state(dev);

	ret = clk_prepare_enable(sensor->inck);
	if (ret) {
		pinctrl_pm_select_sleep_state(dev);
		gpiod_set_value_cansleep(sensor->reset, 1);
		if (sensor->bus_off)
			pinctrl_select_state(sensor->bus_pinctrl, sensor->bus_off);
		s5k3k1_supplies_off(sensor);
		return ret;
	}
	fsleep(S5K3K1_MCLK_DELAY_US);

	return 0;
}

static int s5k3k1_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct s5k3k1 *sensor = to_s5k3k1(sd);

	clk_disable_unprepare(sensor->inck);
	udelay(1);
	pinctrl_pm_select_sleep_state(dev);
	gpiod_set_value_cansleep(sensor->reset, 1);
	/* Stock off_i2c (scenario_normal_off 60, 100 us), before the rails */
	if (sensor->bus_off)
		pinctrl_select_state(sensor->bus_pinctrl, sensor->bus_off);
	fsleep(S5K3K1_I2C_OFF_DELAY_US);
	s5k3k1_supplies_off(sensor);

	return 0;
}

static int s5k3k1_identify(struct s5k3k1 *sensor)
{
	unsigned int tries = 5;
	u64 id, rev = 0;
	int ret;

	/* Five tries, 10 ms apart, as stock's sensor_cis_check_rev() */
	while (true) {
		ret = cci_read(sensor->regmap, S5K3K1_REG_MODEL_ID, &id, NULL);
		if (!ret || !--tries)
			break;
		usleep_range(10000, 11000);
	}
	if (ret)
		return dev_err_probe(sensor->dev, ret, "failed to read the model ID\n");
	cci_read(sensor->regmap, S5K3K1_REG_REVISION, &rev, &ret);
	if (ret)
		return dev_err_probe(sensor->dev, ret, "failed to read the revision\n");

	/*
	 * The vendor driver checks only the revision word (stock rev_reg
	 * 0x0002 = 0xa000) and, without USE_CAMERA_CHECK_SENSOR_REV, only
	 * logs a mismatch. The model ID it never compares, so it is logged.
	 */
	if (id == 0x0000 || id == 0xffff)
		return dev_err_probe(sensor->dev, -ENODEV,
				     "model ID 0x%04llx: no sensor\n", id);
	if (rev != S5K3K1_REVISION)
		dev_warn(sensor->dev, "revision 0x%04llx, stock expects 0x%04x\n",
			 rev, S5K3K1_REVISION);

	dev_info(sensor->dev, "S5K3K1 found (model ID 0x%04llx, revision 0x%04llx)\n",
		 id, rev);

	return 0;
}

/*
 * Bring-up: debugfs <i2c device>/regs reads the stream, exposure, gain and
 * frame timing registers back through the driver's own bus access. Only
 * while the sensor is powered (streaming, or within the autosuspend delay):
 * powered off, its bus pads are inputs and a read would time out.
 */
static const struct {
	u32 reg;
	const char *name;
} s5k3k1_dbg_regs[] = {
	{ CCI_REG16(0xfcfc), "page" },
	{ CCI_REG8(0x0100), "mode_select" },
	{ CCI_REG8(0x0101), "orientation" },
	{ CCI_REG8(0x0005), "frame_count" },
	{ CCI_REG8(0x0104), "grouped_hold" },
	{ CCI_REG16(0x0202), "coarse_int_time" },
	{ CCI_REG16(0x0204), "analogue_gain" },
	{ CCI_REG16(0x020e), "digital_gain" },
	{ CCI_REG16(0x0340), "frame_length" },
	{ CCI_REG16(0x0342), "line_length_pck" },
	{ CCI_REG8(0x0702), "fll_shift" },
	{ CCI_REG8(0x0704), "cit_shift" },
	{ CCI_REG8(0x0705), "cit_shift+1" },
	{ CCI_REG16(0x0600), "test_pattern" },
};

static int s5k3k1_regs_show(struct seq_file *s, void *unused)
{
	struct s5k3k1 *sensor = s->private;
	unsigned int i;
	u64 val;
	int ret;

	if (pm_runtime_get_if_in_use(sensor->dev) <= 0) {
		seq_puts(s, "powered off\n");
		return 0;
	}

	for (i = 0; i < ARRAY_SIZE(s5k3k1_dbg_regs); i++) {
		ret = cci_read(sensor->regmap, s5k3k1_dbg_regs[i].reg, &val, NULL);
		if (ret)
			seq_printf(s, "0x%04x %-16s error %d\n",
				   (u32)(s5k3k1_dbg_regs[i].reg & CCI_REG_ADDR_MASK),
				   s5k3k1_dbg_regs[i].name, ret);
		else
			seq_printf(s, "0x%04x %-16s 0x%04llx (%llu)\n",
				   (u32)(s5k3k1_dbg_regs[i].reg & CCI_REG_ADDR_MASK),
				   s5k3k1_dbg_regs[i].name, val, val);
	}

	pm_runtime_put(sensor->dev);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(s5k3k1_regs);

static int s5k3k1_parse_endpoint(struct s5k3k1 *sensor)
{
	struct v4l2_fwnode_endpoint bus_cfg = {
		.bus_type = V4L2_MBUS_CSI2_DPHY,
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
		return dev_err_probe(sensor->dev, ret, "endpoint\n");

	if (bus_cfg.bus.mipi_csi2.num_data_lanes != 4) {
		ret = dev_err_probe(sensor->dev, -EINVAL,
				    "4 data lanes needed, %u given\n",
				    bus_cfg.bus.mipi_csi2.num_data_lanes);
		goto out;
	}

	ret = v4l2_link_freq_to_bitmap(sensor->dev, bus_cfg.link_frequencies,
				       bus_cfg.nr_of_link_frequencies,
				       s5k3k1_link_freqs,
				       ARRAY_SIZE(s5k3k1_link_freqs),
				       &link_freq_bitmap);
out:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static void s5k3k1_put_bus_pads(void *data)
{
	pinctrl_put(data);
}

/*
 * The adapter's "on_i2c"/"off_i2c" states, as stock names them on the
 * hsi2c node (dtbo7.dts fragment@96, hsi2c_17). Optional: without them the
 * bus's pads are left as they are.
 */
static int s5k3k1_get_bus_pads(struct s5k3k1 *sensor, struct i2c_client *client)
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

	return devm_add_action_or_reset(sensor->dev, s5k3k1_put_bus_pads, p);
}

static int s5k3k1_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct s5k3k1 *sensor;
	unsigned long rate;
	unsigned int i;
	char name[32];
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	sensor->dev = dev;

	v4l2_i2c_subdev_init(&sensor->sd, client, &s5k3k1_subdev_ops);
	sensor->sd.internal_ops = &s5k3k1_internal_ops;

	ret = s5k3k1_parse_endpoint(sensor);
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

	for (i = 0; i < S5K3K1_NUM_SUPPLIES; i++) {
		sensor->supplies[i] = devm_regulator_get(dev, s5k3k1_supply_names[i]);
		if (IS_ERR(sensor->supplies[i]))
			return dev_err_probe(dev, PTR_ERR(sensor->supplies[i]),
					     "%s supply\n", s5k3k1_supply_names[i]);
	}

	/* Asserted (low) from the start, as stock holds it at parse time */
	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset), "reset gpio\n");

	ret = s5k3k1_get_bus_pads(sensor, client);
	if (ret)
		return ret;

	sensor->inck = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->inck))
		return dev_err_probe(dev, PTR_ERR(sensor->inck), "clock\n");

	rate = clk_get_rate(sensor->inck);
	if (rate != S5K3K1_INCK_RATE)
		return dev_err_probe(dev, -EINVAL, "clock at %lu Hz, %u needed\n",
				     rate, S5K3K1_INCK_RATE);

	ret = s5k3k1_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "power on\n");

	ret = s5k3k1_identify(sensor);
	if (ret)
		goto err_power_off;

	ret = s5k3k1_init_controls(sensor);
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

	/* debugfs s5k3k1-<i2c device>/regs, e.g. s5k3k1-0-002d */
	snprintf(name, sizeof(name), "s5k3k1-%s", dev_name(dev));
	sensor->debugfs = debugfs_create_dir(name, NULL);
	debugfs_create_file("regs", 0400, sensor->debugfs, sensor,
			    &s5k3k1_regs_fops);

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
	s5k3k1_power_off(dev);
	return ret;
}

static void s5k3k1_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct s5k3k1 *sensor = to_s5k3k1(sd);

	debugfs_remove_recursive(sensor->debugfs);
	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		s5k3k1_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(s5k3k1_pm_ops, s5k3k1_power_off,
				 s5k3k1_power_on, NULL);

static const struct of_device_id s5k3k1_of_match[] = {
	{ .compatible = "samsung,s5k3k1" },
	{ }
};
MODULE_DEVICE_TABLE(of, s5k3k1_of_match);

static struct i2c_driver s5k3k1_driver = {
	.probe = s5k3k1_probe,
	.remove = s5k3k1_remove,
	.driver = {
		.name = "s5k3k1",
		.pm = pm_ptr(&s5k3k1_pm_ops),
		.of_match_table = s5k3k1_of_match,
	},
};
module_i2c_driver(s5k3k1_driver);

MODULE_DESCRIPTION("Samsung S5K3K1 image sensor driver");
MODULE_LICENSE("GPL");
