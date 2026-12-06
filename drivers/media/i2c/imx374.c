// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sony IMX374 image sensor driver
 *
 * The IMX374 is the front camera of the Samsung Galaxy S22 (SM-S901B,
 * Exynos 2200): 3968x2736 maximum, MIPI CSI-2 D-PHY, 4 lanes, 19.2 MHz
 * input clock. Sony does not publish its register map; everything written
 * here comes from Samsung's GPL camera driver for the phone (ExtremeXT
 * android_kernel_samsung_s5e9925 mirror,
 * drivers/media/platform/exynos/camera/sensor/module_framework/cis/):
 *
 *  - is-cis-imx374-setA-19p2.h, setting version "IMX374P_SAM-DPHY-19.2M_
 *    RegisterSetting_ver6.00-2.00_b2_s22_211217_SEC": the global setting
 *    and the mode table, copied verbatim (every entry is an 8-bit write);
 *  - is-cis-imx374.c: the stream, exposure, frame length and gain
 *    registers, cited at each use.
 *
 * One mode: "11A_NML3_D1722_1824x1368_30_19", 2x2 binned 1824x1368 RAW10
 * at 30 fps, 4 lanes at 1721.6 Mbit/s (link frequency 860.8 MHz; the
 * mode's PLL table sets 0x030f = 0x0d, the vendor's default "860p8 Mhz"
 * MIPI setting). Bayer order GRBG (is-cis-imx374.c cis_imx374_probe():
 * OTF_INPUT_ORDER_BAYER_GR_BG).
 *
 * The mode is a "normal" (non-HDR) one, but the sensor also sends its
 * phase-detection data as tail PDAF on virtual channel 1 (stock
 * module_imx374.dtsi: vc2 = in 1, RAW10 1824x342, VC_TAILPDAF; PD_MOD3).
 * The vendor has no register to switch that off for this mode, so it is
 * left on: the image is RAW10 on virtual channel 0 (the frame descriptor
 * says so) and the receiver has to filter on it.
 *
 * Power-up follows the stock power sequence (dtbo7.dts is_sensor_imx374
 * power_seq scenario_normal_on): the buck-boost if given, BUCK2, VDDAF,
 * VDDA, VDDIO, VDDD (then 1 us), reset released, the clock on, 11.5 ms.
 * Stock's "on_i2c" step (the bus pads to I2C) belongs to the I2C bus node,
 * not to this driver. Power-down is stock's scenario_normal_off: clock
 * off, reset, VDDAF, VDDD, VDDA, VDDIO, BUCK2.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#include <media/mipi-csi2.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

/* SMIA-style registers, as is-cis-imx374.c uses them */
#define IMX374_REG_MODE_SELECT		CCI_REG8(0x0100)	/* stream_on/off */
#define IMX374_MODE_STANDBY		0x00
#define IMX374_MODE_STREAMING		0x01
#define IMX374_REG_FRAME_COUNT		CCI_REG8(0x0005)	/* stream_off */
#define IMX374_REG_HOLD			CCI_REG8(0x0104)	/* group_param_hold_func */
#define IMX374_REG_MODEL_ID		CCI_REG16(0x0016)
#define IMX374_MODEL_ID			0x0374
#define IMX374_REG_COARSE_INT		CCI_REG16(0x0202)	/* set_exposure_time */
#define IMX374_REG_ANALOG_GAIN		CCI_REG16(0x0204)	/* set_analog_gain */
#define IMX374_REG_DIGITAL_GAIN		CCI_REG16(0x020e)	/* set_digital_gain */
#define IMX374_REG_HDR_MODE		CCI_REG8(0x0220)	/* mode_change: HDR off */
#define IMX374_REG_FRAME_LENGTH		CCI_REG16(0x0340)	/* set_frame_duration */
#define IMX374_REG_CIT_SHIFT		CCI_REG8(0x3100)	/* long_term_exposure */
#define IMX374_REG_EMB_0		CCI_REG8(0xbcf0)	/* mode_change: EMB off */
#define IMX374_REG_EMB_1		CCI_REG8(0xbcf1)
#define IMX374_REG_TP_B000		CCI_REG8(0xb000)	/* set_test_pattern */
#define IMX374_REG_TEST_PATTERN		CCI_REG16(0x0600)

/* is-cis-imx374.h */
#define IMX374_EXPOSURE_MIN		4	/* COARSE_INTEGRATION_TIME_MIN */
#define IMX374_EXPOSURE_MARGIN		16	/* ..._MAX_MARGIN */
/* is-cis-imx374.c: analog gain code 0..0x380, gain = 1024 / (1024 - code) */
#define IMX374_AGAIN_MIN		0
#define IMX374_AGAIN_MAX		0x380
/* is-cis-imx374.c get_min/max_digital_gain: 0x100 = 1x .. 0xfd9 */
#define IMX374_DGAIN_MIN		0x100
#define IMX374_DGAIN_MAX		0xfd9
#define IMX374_FLL_MAX			0xffff

#define IMX374_INCK_RATE		19200000
/* sensor_imx374_pllinfo_A_19p2_1824x1368_30fps */
#define IMX374_LINK_FREQ		860800000ULL	/* mipi_datarate 1721.6 Mbps / 2 */
#define IMX374_PIXEL_RATE		838400000ULL	/* pclk: 209.6 MHz * 4 */
#define IMX374_FLL_DEFAULT		1432		/* frame_length_lines */
#define IMX374_LLP			19504		/* line_length_pck */

/* Stock power_seq: MCLK delay 0x2cec us; VDDD delay 1 us */
#define IMX374_MCLK_DELAY_US		11500
#define IMX374_VDDD_DELAY_US		1

#define IMX374_WIDTH			1824
#define IMX374_HEIGHT			1368

/* is-cis-imx374-setA-19p2.h: sensor_imx374_setfile_A_19p2_Global (341 writes) */
static const struct cci_reg_sequence imx374_global_regs[] = {
	{ CCI_REG8(0xf800), 0x8c },
	{ CCI_REG8(0xf801), 0x8c },
	{ CCI_REG8(0xf802), 0x19 },
	{ CCI_REG8(0xf803), 0x3f },
	{ CCI_REG8(0xf804), 0x55 },
	{ CCI_REG8(0xf805), 0xe4 },
	{ CCI_REG8(0xf806), 0x21 },
	{ CCI_REG8(0xf807), 0x00 },
	{ CCI_REG8(0xf808), 0xff },
	{ CCI_REG8(0xf809), 0x52 },
	{ CCI_REG8(0xf80a), 0xf1 },
	{ CCI_REG8(0xf80b), 0x7d },
	{ CCI_REG8(0xf884), 0x40 },
	{ CCI_REG8(0xf885), 0xba },
	{ CCI_REG8(0xf886), 0x70 },
	{ CCI_REG8(0xf887), 0x47 },
	{ CCI_REG8(0xf888), 0xc0 },
	{ CCI_REG8(0xf889), 0xba },
	{ CCI_REG8(0xf88a), 0x70 },
	{ CCI_REG8(0xf88b), 0x47 },
	{ CCI_REG8(0xf88c), 0x00 },
	{ CCI_REG8(0xf88d), 0xf0 },
	{ CCI_REG8(0xf88e), 0x02 },
	{ CCI_REG8(0xf88f), 0xf8 },
	{ CCI_REG8(0xf890), 0x82 },
	{ CCI_REG8(0xf891), 0xf6 },
	{ CCI_REG8(0xf892), 0xaa },
	{ CCI_REG8(0xf893), 0xf8 },
	{ CCI_REG8(0xf894), 0x70 },
	{ CCI_REG8(0xf895), 0xb5 },
	{ CCI_REG8(0xf896), 0x1a },
	{ CCI_REG8(0xf897), 0x4c },
	{ CCI_REG8(0xf898), 0x00 },
	{ CCI_REG8(0xf899), 0x21 },
	{ CCI_REG8(0xf89a), 0x23 },
	{ CCI_REG8(0xf89b), 0x46 },
	{ CCI_REG8(0xf89c), 0x14 },
	{ CCI_REG8(0xf89d), 0x33 },
	{ CCI_REG8(0xf89e), 0x1d },
	{ CCI_REG8(0xf89f), 0x1d },
	{ CCI_REG8(0xf8a0), 0x2a },
	{ CCI_REG8(0xf8a1), 0x7d },
	{ CCI_REG8(0xf8a2), 0x01 },
	{ CCI_REG8(0xf8a3), 0x2a },
	{ CCI_REG8(0xf8a4), 0x25 },
	{ CCI_REG8(0xf8a5), 0xd1 },
	{ CCI_REG8(0xf8a6), 0x17 },
	{ CCI_REG8(0xf8a7), 0x4a },
	{ CCI_REG8(0xf8a8), 0x12 },
	{ CCI_REG8(0xf8a9), 0x78 },
	{ CCI_REG8(0xf8aa), 0x56 },
	{ CCI_REG8(0xf8ab), 0x00 },
	{ CCI_REG8(0xf8ac), 0x16 },
	{ CCI_REG8(0xf8ad), 0x4a },
	{ CCI_REG8(0xf8ae), 0xb2 },
	{ CCI_REG8(0xf8af), 0x18 },
	{ CCI_REG8(0xf8b0), 0xff },
	{ CCI_REG8(0xf8b1), 0x32 },
	{ CCI_REG8(0xf8b2), 0x41 },
	{ CCI_REG8(0xf8b3), 0x32 },
	{ CCI_REG8(0xf8b4), 0x92 },
	{ CCI_REG8(0xf8b5), 0x8b },
	{ CCI_REG8(0xf8b6), 0x6e },
	{ CCI_REG8(0xf8b7), 0x8a },
	{ CCI_REG8(0xf8b8), 0xb2 },
	{ CCI_REG8(0xf8b9), 0x42 },
	{ CCI_REG8(0xf8ba), 0x02 },
	{ CCI_REG8(0xf8bb), 0xd3 },
	{ CCI_REG8(0xf8bc), 0x2d },
	{ CCI_REG8(0xf8bd), 0x8a },
	{ CCI_REG8(0xf8be), 0xaa },
	{ CCI_REG8(0xf8bf), 0x42 },
	{ CCI_REG8(0xf8c0), 0x16 },
	{ CCI_REG8(0xf8c1), 0xd9 },
	{ CCI_REG8(0xf8c2), 0x19 },
	{ CCI_REG8(0xf8c3), 0x88 },
	{ CCI_REG8(0xf8c4), 0x8a },
	{ CCI_REG8(0xf8c5), 0x42 },
	{ CCI_REG8(0xf8c6), 0x02 },
	{ CCI_REG8(0xf8c7), 0xd3 },
	{ CCI_REG8(0xf8c8), 0x00 },
	{ CCI_REG8(0xf8c9), 0x21 },
	{ CCI_REG8(0xf8ca), 0x61 },
	{ CCI_REG8(0xf8cb), 0x5e },
	{ CCI_REG8(0xf8cc), 0x10 },
	{ CCI_REG8(0xf8cd), 0xe0 },
	{ CCI_REG8(0xf8ce), 0x59 },
	{ CCI_REG8(0xf8cf), 0x8a },
	{ CCI_REG8(0xf8d0), 0x8a },
	{ CCI_REG8(0xf8d1), 0x42 },
	{ CCI_REG8(0xf8d2), 0x02 },
	{ CCI_REG8(0xf8d3), 0xd2 },
	{ CCI_REG8(0xf8d4), 0x12 },
	{ CCI_REG8(0xf8d5), 0x21 },
	{ CCI_REG8(0xf8d6), 0x61 },
	{ CCI_REG8(0xf8d7), 0x5e },
	{ CCI_REG8(0xf8d8), 0x0a },
	{ CCI_REG8(0xf8d9), 0xe0 },
	{ CCI_REG8(0xf8da), 0x01 },
	{ CCI_REG8(0xf8db), 0x21 },
	{ CCI_REG8(0xf8dc), 0x4d },
	{ CCI_REG8(0xf8dd), 0x00 },
	{ CCI_REG8(0xf8de), 0x5d },
	{ CCI_REG8(0xf8df), 0x5b },
	{ CCI_REG8(0xf8e0), 0xaa },
	{ CCI_REG8(0xf8e1), 0x42 },
	{ CCI_REG8(0xf8e2), 0x03 },
	{ CCI_REG8(0xf8e3), 0xd8 },
	{ CCI_REG8(0xf8e4), 0x49 },
	{ CCI_REG8(0xf8e5), 0x1c },
	{ CCI_REG8(0xf8e6), 0xc9 },
	{ CCI_REG8(0xf8e7), 0xb2 },
	{ CCI_REG8(0xf8e8), 0x0a },
	{ CCI_REG8(0xf8e9), 0x29 },
	{ CCI_REG8(0xf8ea), 0xf7 },
	{ CCI_REG8(0xf8eb), 0xd3 },
	{ CCI_REG8(0xf8ec), 0x49 },
	{ CCI_REG8(0xf8ed), 0x00 },
	{ CCI_REG8(0xf8ee), 0x61 },
	{ CCI_REG8(0xf8ef), 0x5e },
	{ CCI_REG8(0xf8f0), 0x40 },
	{ CCI_REG8(0xf8f1), 0x18 },
	{ CCI_REG8(0xf8f2), 0x06 },
	{ CCI_REG8(0xf8f3), 0x4a },
	{ CCI_REG8(0xf8f4), 0x51 },
	{ CCI_REG8(0xf8f5), 0x0c },
	{ CCI_REG8(0xf8f6), 0x87 },
	{ CCI_REG8(0xf8f7), 0xf6 },
	{ CCI_REG8(0xf8f8), 0x2b },
	{ CCI_REG8(0xf8f9), 0xf8 },
	{ CCI_REG8(0xf8fa), 0x00 },
	{ CCI_REG8(0xf8fb), 0xb2 },
	{ CCI_REG8(0xf8fc), 0x70 },
	{ CCI_REG8(0xf8fd), 0xbd },
	{ CCI_REG8(0xf8fe), 0x00 },
	{ CCI_REG8(0xf8ff), 0x00 },
	{ CCI_REG8(0xf900), 0x00 },
	{ CCI_REG8(0xf901), 0x18 },
	{ CCI_REG8(0xf902), 0x2e },
	{ CCI_REG8(0xf903), 0xb4 },
	{ CCI_REG8(0xf904), 0x00 },
	{ CCI_REG8(0xf905), 0x18 },
	{ CCI_REG8(0xf906), 0x0a },
	{ CCI_REG8(0xf907), 0x34 },
	{ CCI_REG8(0xf908), 0x00 },
	{ CCI_REG8(0xf909), 0x18 },
	{ CCI_REG8(0xf90a), 0x16 },
	{ CCI_REG8(0xf90b), 0xb8 },
	{ CCI_REG8(0xf90c), 0xff },
	{ CCI_REG8(0xf90d), 0xff },
	{ CCI_REG8(0xf90e), 0x80 },
	{ CCI_REG8(0xf90f), 0x00 },
	{ CCI_REG8(0xa950), 0x26 },
	{ CCI_REG8(0xa951), 0x48 },
	{ CCI_REG8(0xa952), 0x0d },
	{ CCI_REG8(0xa953), 0x48 },
	{ CCI_REG8(0xa954), 0x09 },
	{ CCI_REG8(0xa955), 0x60 },
	{ CCI_REG8(0xa956), 0x06 },
	{ CCI_REG8(0xa957), 0x40 },
	{ CCI_REG8(0xa958), 0x03 },
	{ CCI_REG8(0xa959), 0xb6 },
	{ CCI_REG8(0xa95a), 0x01 },
	{ CCI_REG8(0xa95b), 0x90 },
	{ CCI_REG8(0xa95c), 0x00 },
	{ CCI_REG8(0xa95d), 0x64 },
	{ CCI_REG8(0xa95e), 0x00 },
	{ CCI_REG8(0xa95f), 0x00 },
	{ CCI_REG8(0xa960), 0xff },
	{ CCI_REG8(0xa961), 0x38 },
	{ CCI_REG8(0xa962), 0xfe },
	{ CCI_REG8(0xa963), 0x0c },
	{ CCI_REG8(0xa964), 0x95 },
	{ CCI_REG8(0xa965), 0xd8 },
	{ CCI_REG8(0xa966), 0x94 },
	{ CCI_REG8(0xa967), 0x70 },
	{ CCI_REG8(0xa968), 0x90 },
	{ CCI_REG8(0xa969), 0x88 },
	{ CCI_REG8(0xa96a), 0x88 },
	{ CCI_REG8(0xa96b), 0xb8 },
	{ CCI_REG8(0xa96c), 0x7d },
	{ CCI_REG8(0xa96d), 0x00 },
	{ CCI_REG8(0xa96e), 0x6d },
	{ CCI_REG8(0xa96f), 0x60 },
	{ CCI_REG8(0xa970), 0x59 },
	{ CCI_REG8(0xa971), 0xd8 },
	{ CCI_REG8(0xa972), 0x01 },
	{ CCI_REG8(0xa973), 0x2c },
	{ CCI_REG8(0xa974), 0x00 },
	{ CCI_REG8(0xa975), 0x64 },
	{ CCI_REG8(0xa976), 0x00 },
	{ CCI_REG8(0xa977), 0x00 },
	{ CCI_REG8(0xa978), 0x59 },
	{ CCI_REG8(0xa979), 0xd8 },
	{ CCI_REG8(0xa97a), 0x01 },
	{ CCI_REG8(0xa97b), 0x2c },
	{ CCI_REG8(0xa97c), 0x01 },
	{ CCI_REG8(0x9032), 0x3a },
	{ CCI_REG8(0x9033), 0xc4 },
	{ CCI_REG8(0x4439), 0x01 },
	{ CCI_REG8(0x0136), 0x13 },
	{ CCI_REG8(0x0137), 0x33 },
	{ CCI_REG8(0x3c7e), 0x02 },
	{ CCI_REG8(0x3c7f), 0x02 },
	{ CCI_REG8(0x0111), 0x02 },
	{ CCI_REG8(0xe068), 0x03 },
	{ CCI_REG8(0xe069), 0x02 },
	{ CCI_REG8(0xe06a), 0x05 },
	{ CCI_REG8(0xe06b), 0x04 },
	{ CCI_REG8(0xe06c), 0x01 },
	{ CCI_REG8(0xe06d), 0x00 },
	{ CCI_REG8(0xe06e), 0x07 },
	{ CCI_REG8(0xe06f), 0x06 },
	{ CCI_REG8(0xe070), 0x09 },
	{ CCI_REG8(0xe071), 0x08 },
	{ CCI_REG8(0x3040), 0x01 },
	{ CCI_REG8(0x30f2), 0x01 },
	{ CCI_REG8(0x3f64), 0x00 },
	{ CCI_REG8(0x3f65), 0x50 },
	{ CCI_REG8(0x3f71), 0x01 },
	{ CCI_REG8(0x3f72), 0x00 },
	{ CCI_REG8(0x3f74), 0x07 },
	{ CCI_REG8(0x5e14), 0x01 },
	{ CCI_REG8(0x5e47), 0x00 },
	{ CCI_REG8(0x5e64), 0x01 },
	{ CCI_REG8(0x6305), 0x58 },
	{ CCI_REG8(0x6306), 0x58 },
	{ CCI_REG8(0x6307), 0x00 },
	{ CCI_REG8(0x6308), 0x6b },
	{ CCI_REG8(0x6309), 0x04 },
	{ CCI_REG8(0x630a), 0xc0 },
	{ CCI_REG8(0x630b), 0x81 },
	{ CCI_REG8(0x630c), 0x68 },
	{ CCI_REG8(0x630d), 0x28 },
	{ CCI_REG8(0x630e), 0x00 },
	{ CCI_REG8(0x630f), 0x04 },
	{ CCI_REG8(0x6310), 0x00 },
	{ CCI_REG8(0x6314), 0x06 },
	{ CCI_REG8(0x6315), 0x85 },
	{ CCI_REG8(0x6316), 0x06 },
	{ CCI_REG8(0x6317), 0xb0 },
	{ CCI_REG8(0x6318), 0x4e },
	{ CCI_REG8(0x6319), 0x2e },
	{ CCI_REG8(0x631a), 0x36 },
	{ CCI_REG8(0x631b), 0x02 },
	{ CCI_REG8(0x631c), 0x69 },
	{ CCI_REG8(0x631d), 0x21 },
	{ CCI_REG8(0x631e), 0xb8 },
	{ CCI_REG8(0x6322), 0x00 },
	{ CCI_REG8(0x6323), 0x6c },
	{ CCI_REG8(0x6324), 0x50 },
	{ CCI_REG8(0x6325), 0x4c },
	{ CCI_REG8(0x6326), 0x05 },
	{ CCI_REG8(0x6327), 0x02 },
	{ CCI_REG8(0x6328), 0xc2 },
	{ CCI_REG8(0x6329), 0x68 },
	{ CCI_REG8(0x632a), 0x28 },
	{ CCI_REG8(0x632b), 0x13 },
	{ CCI_REG8(0x632c), 0x13 },
	{ CCI_REG8(0x632d), 0xc0 },
	{ CCI_REG8(0x6331), 0x07 },
	{ CCI_REG8(0x6332), 0x27 },
	{ CCI_REG8(0x6333), 0x42 },
	{ CCI_REG8(0x6334), 0xa0 },
	{ CCI_REG8(0x6335), 0x54 },
	{ CCI_REG8(0x6336), 0x38 },
	{ CCI_REG8(0x6337), 0x15 },
	{ CCI_REG8(0x6338), 0x03 },
	{ CCI_REG8(0x6339), 0x09 },
	{ CCI_REG8(0x633a), 0x70 },
	{ CCI_REG8(0x633b), 0xfc },
	{ CCI_REG8(0x6361), 0x09 },
	{ CCI_REG8(0x6362), 0x87 },
	{ CCI_REG8(0x6363), 0x96 },
	{ CCI_REG8(0x6364), 0x03 },
	{ CCI_REG8(0x6365), 0x0f },
	{ CCI_REG8(0x6366), 0x2c },
	{ CCI_REG8(0x6367), 0x06 },
	{ CCI_REG8(0x6368), 0x1e },
	{ CCI_REG8(0x6369), 0x58 },
	{ CCI_REG8(0x636d), 0x18 },
	{ CCI_REG8(0x636e), 0x21 },
	{ CCI_REG8(0x636f), 0x60 },
	{ CCI_REG8(0x6370), 0x30 },
	{ CCI_REG8(0x6371), 0x42 },
	{ CCI_REG8(0x6372), 0xc0 },
	{ CCI_REG8(0x6373), 0x60 },
	{ CCI_REG8(0x6374), 0x85 },
	{ CCI_REG8(0x6379), 0x51 },
	{ CCI_REG8(0x637a), 0x91 },
	{ CCI_REG8(0x637b), 0x91 },
	{ CCI_REG8(0x637c), 0x92 },
	{ CCI_REG8(0x637f), 0x8c },
	{ CCI_REG8(0x6380), 0x8c },
	{ CCI_REG8(0x6381), 0x8c },
	{ CCI_REG8(0x6382), 0x90 },
	{ CCI_REG8(0x6385), 0x64 },
	{ CCI_REG8(0x6386), 0x64 },
	{ CCI_REG8(0x6387), 0x64 },
	{ CCI_REG8(0x638a), 0x23 },
	{ CCI_REG8(0x638b), 0x23 },
	{ CCI_REG8(0x638c), 0x23 },
	{ CCI_REG8(0x638d), 0x24 },
	{ CCI_REG8(0x6e5b), 0x00 },
	{ CCI_REG8(0x6f28), 0x06 },
	{ CCI_REG8(0x904a), 0x00 },
	{ CCI_REG8(0x904c), 0x00 },
	{ CCI_REG8(0x904d), 0x0a },
	{ CCI_REG8(0x904e), 0x0a },
	{ CCI_REG8(0x904f), 0x00 },
	{ CCI_REG8(0x9330), 0x00 },
	{ CCI_REG8(0x9331), 0x32 },
	{ CCI_REG8(0x9332), 0x00 },
	{ CCI_REG8(0x9333), 0x28 },
	{ CCI_REG8(0x9338), 0x00 },
	{ CCI_REG8(0x9339), 0x32 },
	{ CCI_REG8(0x933a), 0x00 },
	{ CCI_REG8(0x933b), 0x28 },
	{ CCI_REG8(0x9340), 0x00 },
	{ CCI_REG8(0x9341), 0x32 },
	{ CCI_REG8(0x9342), 0x00 },
	{ CCI_REG8(0x9343), 0x28 },
	{ CCI_REG8(0x9348), 0x00 },
	{ CCI_REG8(0x9349), 0x32 },
	{ CCI_REG8(0x934a), 0x00 },
	{ CCI_REG8(0x934b), 0x28 },
	{ CCI_REG8(0xa800), 0x08 },
	{ CCI_REG8(0xa80a), 0x02 },
	{ CCI_REG8(0xa80c), 0x0c },
	{ CCI_REG8(0xa80d), 0x00 },
	{ CCI_REG8(0xa816), 0x0a },
	{ CCI_REG8(0xa818), 0x7f },
	{ CCI_REG8(0xa819), 0xff },
	{ CCI_REG8(0xbc41), 0x01 },
	{ CCI_REG8(0xbcac), 0x00 },
	{ CCI_REG8(0xbcad), 0x10 },
	{ CCI_REG8(0xcd1c), 0x03 },
	{ CCI_REG8(0xcd1d), 0x80 },
	{ CCI_REG8(0xe013), 0x01 },
	{ CCI_REG8(0xe022), 0x01 },
	{ CCI_REG8(0xe023), 0x01 },
};

/* is-cis-imx374-setA-19p2.h: sensor_imx374_setfile_A_19p2_1824x1368_30fps (121 writes) */
static const struct cci_reg_sequence imx374_1824x1368_regs[] = {
	{ CCI_REG8(0x0112), 0x0a },
	{ CCI_REG8(0x0113), 0x0a },
	{ CCI_REG8(0x0114), 0x03 },
	{ CCI_REG8(0x0220), 0x00 },
	{ CCI_REG8(0x0221), 0x11 },
	{ CCI_REG8(0x0222), 0x01 },
	{ CCI_REG8(0x0340), 0x05 },
	{ CCI_REG8(0x0341), 0x98 },
	{ CCI_REG8(0x0342), 0x4c },
	{ CCI_REG8(0x0343), 0x30 },
	{ CCI_REG8(0x0387), 0x01 },
	{ CCI_REG8(0x0900), 0x01 },
	{ CCI_REG8(0x0901), 0x22 },
	{ CCI_REG8(0x31a0), 0x03 },
	{ CCI_REG8(0x3232), 0x01 },
	{ CCI_REG8(0x3246), 0x01 },
	{ CCI_REG8(0x3440), 0x00 },
	{ CCI_REG8(0x3f56), 0x01 },
	{ CCI_REG8(0x3f57), 0xbf },
	{ CCI_REG8(0x0344), 0x00 },
	{ CCI_REG8(0x0345), 0xa8 },
	{ CCI_REG8(0x0346), 0x00 },
	{ CCI_REG8(0x0347), 0x00 },
	{ CCI_REG8(0x0348), 0x0e },
	{ CCI_REG8(0x0349), 0xe7 },
	{ CCI_REG8(0x034a), 0x0a },
	{ CCI_REG8(0x034b), 0xaf },
	{ CCI_REG8(0x034c), 0x07 },
	{ CCI_REG8(0x034d), 0x20 },
	{ CCI_REG8(0x034e), 0x05 },
	{ CCI_REG8(0x034f), 0x58 },
	{ CCI_REG8(0x0408), 0x00 },
	{ CCI_REG8(0x0409), 0x00 },
	{ CCI_REG8(0x040a), 0x00 },
	{ CCI_REG8(0x040b), 0x00 },
	{ CCI_REG8(0x040c), 0x07 },
	{ CCI_REG8(0x040d), 0x20 },
	{ CCI_REG8(0x040e), 0x05 },
	{ CCI_REG8(0x040f), 0x58 },
	{ CCI_REG8(0x0303), 0x02 },
	{ CCI_REG8(0x0305), 0x02 },
	{ CCI_REG8(0x0306), 0x00 },
	{ CCI_REG8(0x0307), 0x83 },
	{ CCI_REG8(0x030b), 0x01 },
	{ CCI_REG8(0x030d), 0x03 },
	{ CCI_REG8(0x030e), 0x01 },
	{ CCI_REG8(0x030f), 0x0d },
	{ CCI_REG8(0x0310), 0x01 },
	{ CCI_REG8(0x31a3), 0x01 },
	{ CCI_REG8(0x3fa8), 0x03 },
	{ CCI_REG8(0x3fa9), 0x30 },
	{ CCI_REG8(0x3ff4), 0x05 },
	{ CCI_REG8(0x3ff5), 0x00 },
	{ CCI_REG8(0x4d06), 0x06 },
	{ CCI_REG8(0x4d07), 0xba },
	{ CCI_REG8(0x4d51), 0xe7 },
	{ CCI_REG8(0x4d79), 0x22 },
	{ CCI_REG8(0x4d81), 0x7a },
	{ CCI_REG8(0x4d86), 0x02 },
	{ CCI_REG8(0x4d87), 0x3a },
	{ CCI_REG8(0x4d89), 0x37 },
	{ CCI_REG8(0x4d8d), 0x74 },
	{ CCI_REG8(0x4de9), 0x37 },
	{ CCI_REG8(0x4ded), 0xf7 },
	{ CCI_REG8(0x5699), 0xb8 },
	{ CCI_REG8(0x570b), 0xf7 },
	{ CCI_REG8(0x578c), 0x07 },
	{ CCI_REG8(0x578d), 0xff },
	{ CCI_REG8(0x578e), 0x00 },
	{ CCI_REG8(0x578f), 0x00 },
	{ CCI_REG8(0x5790), 0x01 },
	{ CCI_REG8(0x5791), 0x69 },
	{ CCI_REG8(0x5792), 0x01 },
	{ CCI_REG8(0x5793), 0x82 },
	{ CCI_REG8(0x5a45), 0x7a },
	{ CCI_REG8(0x5a47), 0x74 },
	{ CCI_REG8(0x5b1b), 0x7a },
	{ CCI_REG8(0x5b1d), 0xf7 },
	{ CCI_REG8(0x5b1f), 0x74 },
	{ CCI_REG8(0x5b21), 0x7a },
	{ CCI_REG8(0x5b23), 0xf7 },
	{ CCI_REG8(0x5b25), 0x74 },
	{ CCI_REG8(0x5b27), 0x7a },
	{ CCI_REG8(0x5b29), 0xf7 },
	{ CCI_REG8(0x5b2b), 0x74 },
	{ CCI_REG8(0x5b2d), 0x7a },
	{ CCI_REG8(0x5b2f), 0xf7 },
	{ CCI_REG8(0x5b31), 0x74 },
	{ CCI_REG8(0x636e), 0x21 },
	{ CCI_REG8(0x6371), 0x42 },
	{ CCI_REG8(0x6373), 0x60 },
	{ CCI_REG8(0x6374), 0x85 },
	{ CCI_REG8(0x63b0), 0xb6 },
	{ CCI_REG8(0x63b1), 0xee },
	{ CCI_REG8(0x63b6), 0x7e },
	{ CCI_REG8(0x63b7), 0xe2 },
	{ CCI_REG8(0x63bb), 0xb7 },
	{ CCI_REG8(0x63bc), 0x5b },
	{ CCI_REG8(0x63bd), 0xad },
	{ CCI_REG8(0x63be), 0xd6 },
	{ CCI_REG8(0x63bf), 0xe0 },
	{ CCI_REG8(0x6e41), 0x04 },
	{ CCI_REG8(0x6e45), 0x08 },
	{ CCI_REG8(0x6e46), 0x02 },
	{ CCI_REG8(0x6e47), 0xff },
	{ CCI_REG8(0x6e62), 0x00 },
	{ CCI_REG8(0x934b), 0x28 },
	{ CCI_REG8(0x934d), 0x00 },
	{ CCI_REG8(0xc0a1), 0x04 },
	{ CCI_REG8(0x0202), 0x05 },
	{ CCI_REG8(0x0203), 0x88 },
	{ CCI_REG8(0x0224), 0x01 },
	{ CCI_REG8(0x0225), 0xf4 },
	{ CCI_REG8(0x0204), 0x00 },
	{ CCI_REG8(0x0205), 0x00 },
	{ CCI_REG8(0x0216), 0x00 },
	{ CCI_REG8(0x0217), 0x00 },
	{ CCI_REG8(0x020e), 0x01 },
	{ CCI_REG8(0x020f), 0x00 },
	{ CCI_REG8(0x0218), 0x01 },
	{ CCI_REG8(0x0219), 0x00 },
};

/*
 * Analog crop of the mode table (0x0344-0x034b: x 0x00a8-0x0ee7,
 * y 0x0000-0x0aaf), binned 2x2 (0x0900/0x0901) to 1824x1368. The pixel
 * array size is is-cis-imx374.h SENSOR_IMX374_MAX_WIDTH/HEIGHT.
 */
#define IMX374_NATIVE_WIDTH		3976
#define IMX374_NATIVE_HEIGHT		2736
#define IMX374_CROP_LEFT		0x00a8
#define IMX374_CROP_TOP			0x0000
#define IMX374_CROP_WIDTH		(0x0ee7 - 0x00a8 + 1)
#define IMX374_CROP_HEIGHT		(0x0aaf - 0x0000 + 1)

static const char * const imx374_supply_names[] = {
	"buck2",	/* S2MPB02_BUCK2, 1.3 V */
	"vddaf",	/* VDDAF_2.8V_VT */
	"vdda",		/* VDDA_2.8V_VT */
	"vddio",	/* VDDIO_1.8V_VT */
	"vddd",		/* VDDD_1.05V_VT */
};

#define IMX374_NUM_SUPPLIES	ARRAY_SIZE(imx374_supply_names)

/* Stock scenario_normal_off: VDDAF, VDDD, VDDA, VDDIO, BUCK2 */
static const unsigned int imx374_supply_off_order[IMX374_NUM_SUPPLIES] = {
	1, 4, 2, 3, 0,
};

static const s64 imx374_link_freqs[] = {
	IMX374_LINK_FREQ,
};

static const char * const imx374_test_pattern_menu[] = {
	"Disabled",
	"Solid Color",
};

/* is-cis-imx374.c sensor_imx374_cis_set_test_pattern(): 0x0600 = 0 or 1 */
static const u16 imx374_test_pattern_val[] = {
	0x0000,
	0x0001,
};

struct imx374 {
	struct device *dev;
	struct regmap *regmap;
	struct v4l2_subdev sd;
	struct media_pad pad;

	struct regulator *bb;
	struct regulator *supplies[IMX374_NUM_SUPPLIES];
	struct gpio_desc *reset;
	struct clk *inck;

	/* The I2C bus's own pad states, if it has them (stock on/off_i2c) */
	struct pinctrl *bus_pinctrl;
	struct pinctrl_state *bus_on;
	struct pinctrl_state *bus_off;

	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *vblank;
};

static inline struct imx374 *to_imx374(struct v4l2_subdev *sd)
{
	return container_of(sd, struct imx374, sd);
}

static int imx374_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct imx374 *sensor = container_of(ctrl->handler, struct imx374, ctrls);
	int ret = 0;

	if (ctrl->id == V4L2_CID_VBLANK) {
		int exp_max = IMX374_HEIGHT + ctrl->val - IMX374_EXPOSURE_MARGIN;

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
		cci_write(sensor->regmap, IMX374_REG_FRAME_LENGTH,
			  IMX374_HEIGHT + ctrl->val, &ret);
		break;
	case V4L2_CID_EXPOSURE:
		cci_write(sensor->regmap, IMX374_REG_COARSE_INT, ctrl->val, &ret);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		cci_write(sensor->regmap, IMX374_REG_ANALOG_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_DIGITAL_GAIN:
		cci_write(sensor->regmap, IMX374_REG_DIGITAL_GAIN, ctrl->val, &ret);
		break;
	case V4L2_CID_TEST_PATTERN:
		cci_write(sensor->regmap, IMX374_REG_TP_B000, 0x00, &ret);
		cci_write(sensor->regmap, IMX374_REG_TEST_PATTERN,
			  imx374_test_pattern_val[ctrl->val], &ret);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	pm_runtime_put(sensor->dev);

	return ret;
}

static const struct v4l2_ctrl_ops imx374_ctrl_ops = {
	.s_ctrl = imx374_s_ctrl,
};

static int imx374_init_controls(struct imx374 *sensor)
{
	struct v4l2_ctrl_handler *hdl = &sensor->ctrls;
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *ctrl;
	int vblank = IMX374_FLL_DEFAULT - IMX374_HEIGHT;
	int ret;

	ret = v4l2_fwnode_device_parse(sensor->dev, &props);
	if (ret)
		return ret;

	v4l2_ctrl_handler_init(hdl, 10);

	ctrl = v4l2_ctrl_new_int_menu(hdl, &imx374_ctrl_ops, V4L2_CID_LINK_FREQ,
				      ARRAY_SIZE(imx374_link_freqs) - 1, 0,
				      imx374_link_freqs);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	v4l2_ctrl_new_std(hdl, &imx374_ctrl_ops, V4L2_CID_PIXEL_RATE,
			  IMX374_PIXEL_RATE, IMX374_PIXEL_RATE, 1,
			  IMX374_PIXEL_RATE);

	ctrl = v4l2_ctrl_new_std(hdl, &imx374_ctrl_ops, V4L2_CID_HBLANK,
				 IMX374_LLP - IMX374_WIDTH,
				 IMX374_LLP - IMX374_WIDTH, 1,
				 IMX374_LLP - IMX374_WIDTH);
	if (ctrl)
		ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	sensor->vblank = v4l2_ctrl_new_std(hdl, &imx374_ctrl_ops,
					   V4L2_CID_VBLANK, vblank,
					   IMX374_FLL_MAX - IMX374_HEIGHT, 1,
					   vblank);

	/* The mode table's own value: 0x0202/0x0203 = 0x0588 */
	sensor->exposure = v4l2_ctrl_new_std(hdl, &imx374_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     IMX374_EXPOSURE_MIN,
					     IMX374_FLL_DEFAULT - IMX374_EXPOSURE_MARGIN,
					     1, 0x0588);

	v4l2_ctrl_new_std(hdl, &imx374_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
			  IMX374_AGAIN_MIN, IMX374_AGAIN_MAX, 1, IMX374_AGAIN_MIN);

	v4l2_ctrl_new_std(hdl, &imx374_ctrl_ops, V4L2_CID_DIGITAL_GAIN,
			  IMX374_DGAIN_MIN, IMX374_DGAIN_MAX, 1, IMX374_DGAIN_MIN);

	v4l2_ctrl_new_std_menu_items(hdl, &imx374_ctrl_ops, V4L2_CID_TEST_PATTERN,
				     ARRAY_SIZE(imx374_test_pattern_menu) - 1,
				     0, 0, imx374_test_pattern_menu);

	v4l2_ctrl_new_fwnode_properties(hdl, &imx374_ctrl_ops, &props);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	sensor->sd.ctrl_handler = hdl;

	return 0;
}

/*
 * Bring-up (C2: the first stream-on reset the phone with nothing logged).
 * trace_delay_ms announces each register write of the stream-on before it
 * is made and waits; stream_stop_after ends the stream-on after a step:
 * 1 powered, 2 global table, 3 mode table and the mode's other registers,
 * 4 controls, 0 (default) all, ending with streaming on.
 */
static unsigned int trace_delay_ms;
module_param(trace_delay_ms, uint, 0644);
MODULE_PARM_DESC(trace_delay_ms, "Announce each stream-on register write and sleep this many ms (0: off)");

static unsigned int stream_stop_after;
module_param(stream_stop_after, uint, 0644);
MODULE_PARM_DESC(stream_stop_after, "End the stream-on after this step (0: all)");

static void imx374_trace(struct imx374 *sensor, u32 reg, u64 val)
{
	unsigned int ms = READ_ONCE(trace_delay_ms);

	if (!ms)
		return;
	dev_info(sensor->dev, "about to write 0x%04x = 0x%02llx\n",
		 (u32)(reg & CCI_REG_ADDR_MASK), val);
	msleep(ms);
}

static void imx374_write(struct imx374 *sensor, u32 reg, u64 val, int *err)
{
	if (err && *err)
		return;
	imx374_trace(sensor, reg, val);
	cci_write(sensor->regmap, reg, val, err);
}

static void imx374_write_table(struct imx374 *sensor, const char *name,
			       const struct cci_reg_sequence *regs,
			       unsigned int num, int *err)
{
	unsigned int i;

	dev_info(sensor->dev, "writing %s (%u registers)\n", name, num);
	if (!READ_ONCE(trace_delay_ms)) {
		cci_multi_reg_write(sensor->regmap, regs, num, err);
		return;
	}
	for (i = 0; i < num; i++)
		imx374_write(sensor, regs[i].reg, regs[i].val, err);
}

static int imx374_setup(struct imx374 *sensor)
{
	int ret = 0;

	/* sensor_imx374_cis_set_global_setting() */
	imx374_write_table(sensor, "the global setting", imx374_global_regs,
			   ARRAY_SIZE(imx374_global_regs), &ret);
	if (!ret && stream_stop_after == 2)
		return -ECANCELED;
	/* sensor_imx374_cis_mode_change() */
	imx374_write_table(sensor, "the 1824x1368 mode", imx374_1824x1368_regs,
			   ARRAY_SIZE(imx374_1824x1368_regs), &ret);
	imx374_write(sensor, IMX374_REG_HDR_MODE, 0x00, &ret);
	imx374_write(sensor, IMX374_REG_EMB_0, 0x00, &ret);
	imx374_write(sensor, IMX374_REG_EMB_1, 0x00, &ret);
	/* sensor_imx374_cis_long_term_exposure(), normal mode */
	imx374_write(sensor, IMX374_REG_CIT_SHIFT, 0x00, &ret);
	if (!ret && stream_stop_after == 3)
		return -ECANCELED;

	return ret;
}

static int imx374_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct imx374 *sensor = to_imx374(sd);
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

	ret = imx374_setup(sensor);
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

	/* sensor_imx374_cis_stream_on(): hold, 0x0100 = 1, release */
	imx374_write(sensor, IMX374_REG_HOLD, 0x01, &ret);
	imx374_write(sensor, IMX374_REG_MODE_SELECT, IMX374_MODE_STREAMING, &ret);
	imx374_write(sensor, IMX374_REG_HOLD, 0x00, &ret);
	if (ret)
		goto err_rpm_put;
	dev_info(sensor->dev, "streaming\n");

	return 0;

err_stop:
	dev_info(sensor->dev, "stream-on: stopped after step %u as asked\n",
		 stream_stop_after);
err_rpm_put:
	pm_runtime_put_autosuspend(sensor->dev);
	return ret;
}

static int imx374_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct imx374 *sensor = to_imx374(sd);
	u64 count = 0;
	int ret = 0;

	/* sensor_imx374_cis_stream_off(): release hold, 0x0100 = 0 */
	cci_write(sensor->regmap, IMX374_REG_HOLD, 0x00, &ret);
	cci_read(sensor->regmap, IMX374_REG_FRAME_COUNT, &count, &ret);
	cci_write(sensor->regmap, IMX374_REG_MODE_SELECT, IMX374_MODE_STANDBY,
		  &ret);
	dev_dbg(sensor->dev, "stream off, frame count %llu\n", count);

	pm_runtime_put_autosuspend(sensor->dev);

	return ret;
}

static void imx374_fill_format(struct v4l2_mbus_framefmt *fmt)
{
	fmt->width = IMX374_WIDTH;
	fmt->height = IMX374_HEIGHT;
	fmt->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	fmt->field = V4L2_FIELD_NONE;
	fmt->colorspace = V4L2_COLORSPACE_RAW;
	fmt->ycbcr_enc = V4L2_YCBCR_ENC_601;
	fmt->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	fmt->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int imx374_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_SGRBG10_1X10;

	return 0;
}

static int imx374_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != MEDIA_BUS_FMT_SGRBG10_1X10)
		return -EINVAL;

	fse->min_width = IMX374_WIDTH;
	fse->max_width = IMX374_WIDTH;
	fse->min_height = IMX374_HEIGHT;
	fse->max_height = IMX374_HEIGHT;

	return 0;
}

static int imx374_set_format(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state,
			     struct v4l2_subdev_format *fmt)
{
	/* One mode only: whatever is asked, this is what there is */
	imx374_fill_format(&fmt->format);
	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;

	return 0;
}

static int imx374_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_state *state,
				struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r.left = IMX374_CROP_LEFT;
		sel->r.top = IMX374_CROP_TOP;
		sel->r.width = IMX374_CROP_WIDTH;
		sel->r.height = IMX374_CROP_HEIGHT;
		return 0;
	case V4L2_SEL_TGT_NATIVE_SIZE:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		sel->r.left = 0;
		sel->r.top = 0;
		sel->r.width = IMX374_NATIVE_WIDTH;
		sel->r.height = IMX374_NATIVE_HEIGHT;
		return 0;
	}

	return -EINVAL;
}

/* The image on virtual channel 0; the tail PDAF on VC 1 is not described */
static int imx374_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
				 struct v4l2_mbus_frame_desc *fd)
{
	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
	fd->num_entries = 1;
	fd->entry[0].pixelcode = MEDIA_BUS_FMT_SGRBG10_1X10;
	fd->entry[0].stream = 0;
	fd->entry[0].bus.csi2.vc = 0;
	fd->entry[0].bus.csi2.dt = MIPI_CSI2_DT_RAW10;

	return 0;
}

static int imx374_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	imx374_fill_format(v4l2_subdev_state_get_format(state, 0));

	return 0;
}

static const struct v4l2_subdev_video_ops imx374_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops imx374_pad_ops = {
	.enum_mbus_code = imx374_enum_mbus_code,
	.enum_frame_size = imx374_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = imx374_set_format,
	.get_selection = imx374_get_selection,
	.get_frame_desc = imx374_get_frame_desc,
	.enable_streams = imx374_enable_streams,
	.disable_streams = imx374_disable_streams,
};

static const struct v4l2_subdev_ops imx374_subdev_ops = {
	.video = &imx374_video_ops,
	.pad = &imx374_pad_ops,
};

static const struct v4l2_subdev_internal_ops imx374_internal_ops = {
	.init_state = imx374_init_state,
};

static void imx374_supplies_off(struct imx374 *sensor)
{
	unsigned int i;

	for (i = 0; i < IMX374_NUM_SUPPLIES; i++)
		regulator_disable(sensor->supplies[imx374_supply_off_order[i]]);
	if (sensor->bb)
		regulator_disable(sensor->bb);
}

static int imx374_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx374 *sensor = to_imx374(sd);
	unsigned int i;
	int ret;

	/* Held in reset while the rails come up */
	gpiod_set_value_cansleep(sensor->reset, 1);

	if (sensor->bb) {
		ret = regulator_enable(sensor->bb);
		if (ret)
			return ret;
	}

	for (i = 0; i < IMX374_NUM_SUPPLIES; i++) {
		ret = regulator_enable(sensor->supplies[i]);
		if (ret) {
			dev_err(dev, "%s supply: %d\n", imx374_supply_names[i], ret);
			while (i--)
				regulator_disable(sensor->supplies[i]);
			if (sensor->bb)
				regulator_disable(sensor->bb);
			return ret;
		}
	}
	udelay(IMX374_VDDD_DELAY_US);

	/*
	 * Stock on_i2c (scenario_normal_on 50, is_i2c_pin_control()): the
	 * bus's pads go to the I2C function only now that VDDIO is up; they
	 * are inputs without pull while the sensor is off.
	 */
	if (sensor->bus_on)
		pinctrl_select_state(sensor->bus_pinctrl, sensor->bus_on);

	/* Stock releases reset, then starts the clock */
	gpiod_set_value_cansleep(sensor->reset, 0);

	/*
	 * The MCLK pad to its clock function (stock pin2 = sensor_mclk0_fn
	 * before MCLK on, scenario_normal_on 70/80), if the node has pad
	 * states: "default" the clock function, "sleep" the output pulled
	 * down that stock leaves it in when off (pin1 = sensor_mclk0_out).
	 */
	pinctrl_pm_select_default_state(dev);

	ret = clk_prepare_enable(sensor->inck);
	if (ret) {
		pinctrl_pm_select_sleep_state(dev);
		gpiod_set_value_cansleep(sensor->reset, 1);
		if (sensor->bus_off)
			pinctrl_select_state(sensor->bus_pinctrl, sensor->bus_off);
		imx374_supplies_off(sensor);
		return ret;
	}
	fsleep(IMX374_MCLK_DELAY_US);

	return 0;
}

static int imx374_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct imx374 *sensor = to_imx374(sd);

	clk_disable_unprepare(sensor->inck);
	udelay(1);
	pinctrl_pm_select_sleep_state(dev);
	gpiod_set_value_cansleep(sensor->reset, 1);
	/* Stock off_i2c (scenario_normal_off 60), before the rails go */
	if (sensor->bus_off)
		pinctrl_select_state(sensor->bus_pinctrl, sensor->bus_off);
	imx374_supplies_off(sensor);

	return 0;
}

static int imx374_identify(struct imx374 *sensor)
{
	unsigned int tries = 5;
	u64 id;
	int ret;

	/* Five tries, 10 ms apart, as stock's sensor_cis_check_rev() */
	while (true) {
		ret = cci_read(sensor->regmap, IMX374_REG_MODEL_ID, &id, NULL);
		if (!ret || !--tries)
			break;
		usleep_range(10000, 11000);
	}
	if (ret)
		return dev_err_probe(sensor->dev, ret, "failed to read the model ID\n");

	if (id != IMX374_MODEL_ID)
		return dev_err_probe(sensor->dev, -ENODEV,
				     "model ID 0x%04llx, expected 0x%04x\n",
				     id, IMX374_MODEL_ID);

	dev_info(sensor->dev, "IMX374 found (model ID 0x%04llx)\n", id);

	return 0;
}

static int imx374_parse_endpoint(struct imx374 *sensor)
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
				       imx374_link_freqs,
				       ARRAY_SIZE(imx374_link_freqs),
				       &link_freq_bitmap);
out:
	v4l2_fwnode_endpoint_free(&bus_cfg);
	return ret;
}

static void imx374_put_bus_pads(void *data)
{
	pinctrl_put(data);
}

/*
 * The adapter's "on_i2c"/"off_i2c" states, as stock names them on the
 * hsi2c node (dtbo7.dts:10551-10566). Optional: without them the bus's
 * pads are left as they are.
 */
static int imx374_get_bus_pads(struct imx374 *sensor, struct i2c_client *client)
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

	return devm_add_action_or_reset(sensor->dev, imx374_put_bus_pads, p);
}

static int imx374_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct imx374 *sensor;
	unsigned long rate;
	unsigned int i;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;
	sensor->dev = dev;

	v4l2_i2c_subdev_init(&sensor->sd, client, &imx374_subdev_ops);
	sensor->sd.internal_ops = &imx374_internal_ops;

	ret = imx374_parse_endpoint(sensor);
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

	for (i = 0; i < IMX374_NUM_SUPPLIES; i++) {
		sensor->supplies[i] = devm_regulator_get(dev, imx374_supply_names[i]);
		if (IS_ERR(sensor->supplies[i]))
			return dev_err_probe(dev, PTR_ERR(sensor->supplies[i]),
					     "%s supply\n", imx374_supply_names[i]);
	}

	/* Asserted (low) from the start, as stock requests it */
	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return dev_err_probe(dev, PTR_ERR(sensor->reset), "reset gpio\n");

	ret = imx374_get_bus_pads(sensor, client);
	if (ret)
		return ret;

	sensor->inck = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->inck))
		return dev_err_probe(dev, PTR_ERR(sensor->inck), "clock\n");

	rate = clk_get_rate(sensor->inck);
	if (rate != IMX374_INCK_RATE)
		return dev_err_probe(dev, -EINVAL, "clock at %lu Hz, %u needed\n",
				     rate, IMX374_INCK_RATE);

	ret = imx374_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "power on\n");

	ret = imx374_identify(sensor);
	if (ret)
		goto err_power_off;

	ret = imx374_init_controls(sensor);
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
	imx374_power_off(dev);
	return ret;
}

static void imx374_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct imx374 *sensor = to_imx374(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sensor->ctrls);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		imx374_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(imx374_pm_ops, imx374_power_off,
				 imx374_power_on, NULL);

static const struct of_device_id imx374_of_match[] = {
	{ .compatible = "sony,imx374" },
	{ }
};
MODULE_DEVICE_TABLE(of, imx374_of_match);

static struct i2c_driver imx374_driver = {
	.probe = imx374_probe,
	.remove = imx374_remove,
	.driver = {
		.name = "imx374",
		.pm = pm_ptr(&imx374_pm_ops),
		.of_match_table = imx374_of_match,
	},
};
module_i2c_driver(imx374_driver);

MODULE_DESCRIPTION("Sony IMX374 image sensor driver");
MODULE_LICENSE("GPL");
