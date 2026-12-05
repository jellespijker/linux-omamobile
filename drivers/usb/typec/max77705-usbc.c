// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX77705 USB Type-C / PD controller, minimal status and role driver
 *
 * The MAX77705 combines a PMIC, a charger, a fuel gauge and a USB Type-C/PD
 * controller that runs its own firmware. The firmware does the CC state
 * machine (DRP toggling, attach, PD) on its own and reports the outcome in
 * status registers; the AP only has to follow it: switch the USB controller
 * between device and host, and turn on the charger's reverse boost (OTG) so
 * that VBUS is there when the phone is the source.
 *
 * This driver does only that, by polling the status registers. It does not
 * talk to the firmware's opcode mailbox and does not touch the PMIC's
 * interrupt masks. It binds to its own I2C address, so it needs no MFD
 * parent (the mainline max77705 MFD driver refuses this chip revision).
 *
 * With an interrupt in the device tree (gpa0-0, the MAX77705's line) the
 * driver also takes it, so that a plug or unplug wakes the system from
 * suspend-to-idle and is seen at once: the polls stop in a sleep. It then
 * owns the line: the PMIC's INTSRC_MASK (I2C 0x66, the "pmic" entry of
 * reg-names; the pmic@66 node must be disabled) lets only the USBC block
 * through, and in the USBC block only VBUSDetI (UIC_INT bit 5) and CCStatI
 * (CC_INT bit 0) are unmasked (REG_UIC_INT_M .. REG_VDM_INT_M, 0x0e..0x11).
 * The handler reads UIC_INT..VDM_INT (0x02..0x05, cleared on read) and runs
 * the poll at once. The masks are put back at remove.
 *
 * Everything that changes hardware state is opt-in, by device tree property
 * or module parameter:
 *  - maxim,enable-host-role / role_switch: follow the CC state with the USB
 *    role switch (dwc3). Off: read-only status reporting.
 *  - maxim,enable-otg-vbus / vbus: allow the charger's OTG boost (VBUS out)
 *    when the phone is the source. Off: never writes the charger.
 * A module parameter of -1 (the default) follows the device tree, 0 or 1
 * overrides it. Both can be changed at runtime; turning one off undoes what
 * it did. When in doubt the port stays in device mode with VBUS off.
 *
 * Register and value sources (Samsung's GPL kernel for the S22,
 * github.com/ExtremeXT/android_kernel_samsung_s5e9925):
 *  - I2C addresses: drivers/mfd/max77705/max77705.c I2C_ADDR_MUIC (0x4A>>1)
 *    and I2C_ADDR_CHG (0xD2>>1).
 *  - USBC registers and fields: include/linux/usb/typec/maxim/max77705.h
 *    (REG_*, BIT_*, enum max77705_cc_pin_state, enum max77705_data_role).
 *  - Attach and role logic: drivers/usb/typec/maxim/max77705_cc.c
 *    max77705_ccstat_irq_handler() (cc_SOURCE turns VBUS on, cc_SINK and
 *    cc_No_Connection turn it off) and drivers/usb/typec/maxim/max77705_pd.c
 *    max77705_datarole_irq_handler() -> max77705_notify_dr_status() (host
 *    on DFP, device on UFP).
 *  - Charger registers and OTG sequence: drivers/battery/charger/
 *    max77705_charger/max77705_charger.{c,h} max77705_set_otg(),
 *    max77705_chg_set_mode_state(), max77705_charger_initialize(),
 *    max77705_bypass_irq() (BYP_DTLS bit 0: OTG overcurrent).
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/regulator/driver.h>
#include <linux/usb/role.h>
#include <linux/usb/typec.h>
#include <linux/workqueue.h>

/* USBC block (I2C 0x25): include/linux/usb/typec/maxim/max77705.h */
#define MAX77705_USBC_HW_REV		0x00	/* REG_UIC_HW_REV */
#define MAX77705_USBC_FW_REV		0x01	/* REG_UIC_FW_REV */
#define MAX77705_USBC_STATUS1		0x06	/* REG_USBC_STATUS1 */
#define MAX77705_USBC_STATUS2		0x07	/* REG_USBC_STATUS2 */
#define MAX77705_BC_STATUS		0x08	/* REG_BC_STATUS */
#define MAX77705_USBC_FW_MINOR		0x09	/* REG_UIC_FW_MINOR */
#define MAX77705_CC_STATUS0		0x0a	/* REG_CC_STATUS0 */
#define MAX77705_CC_STATUS1		0x0b	/* REG_CC_STATUS1 */
#define MAX77705_PD_STATUS0		0x0c	/* REG_PD_STATUS0 */
#define MAX77705_PD_STATUS1		0x0d	/* REG_PD_STATUS1 */
/* 0x06..0x0d are read in one go, as max77705_sysmsg_irq() does */
#define MAX77705_STATUS_FIRST		MAX77705_USBC_STATUS1
#define MAX77705_STATUS_LEN		8

#define MAX77705_FW_MINOR_MASK		GENMASK(2, 0)	/* MINOR_VERSION_MASK */

#define BC_VBUSDET			BIT(7)		/* BIT_VBUSDet */
#define BC_PRCHGTYP			GENMASK(5, 3)	/* BIT_PrChgTyp */
#define BC_CHGTYP			GENMASK(1, 0)	/* BIT_ChgTyp */

#define CC0_CCPINSTAT			GENMASK(7, 6)	/* BIT_CCPinStat */
#define CC0_CCISTAT			GENMASK(5, 4)	/* BIT_CCIStat */
#define CC0_CCVCNSTAT			BIT(3)		/* BIT_CCVcnStat */
#define CC0_CCSTAT			GENMASK(2, 0)	/* BIT_CCStat */

#define CC1_VSAFE0V			BIT(3)		/* BIT_VSAFE0V */
#define CC1_CONNSTAT			BIT(1)		/* BIT_ConnStat (water) */

#define PD1_DATAROLE			BIT(7)		/* BIT_PD_DataRole */

/* enum max77705_cc_pin_state, the CCStat field */
enum max77705_ccstat {
	CCSTAT_NONE = 0,	/* cc_No_Connection */
	CCSTAT_SINK,		/* cc_SINK: we are the sink, partner sources */
	CCSTAT_SOURCE,		/* cc_SOURCE: we are the source */
	CCSTAT_AUDIO,		/* cc_Audio_Accessory */
	CCSTAT_DEBUG,		/* cc_Debug_Accessory */
	CCSTAT_ERROR,		/* cc_Error */
	CCSTAT_DISABLED,	/* cc_Disabled */
	CCSTAT_RFU,		/* cc_RFU */
};

static const char * const ccstat_names[] = {
	"none", "sink", "source", "audio-accessory", "debug-accessory",
	"error", "disabled", "rfu",
};

/* enum max77705_data_role: PD_STATUS1 bit 7, UFP = 0, DFP = 1 */

/* CCIStat, the current the partner's Rp advertises (CCI_500mA ...) */
static const char * const ccistat_names[] = {
	"not-ufp", "500mA", "1.5A", "3.0A",
};

/* USBC interrupts and their masks: REG_UIC_INT .. REG_VDM_INT_M */
#define MAX77705_USBC_UIC_INT		0x02
#define MAX77705_USBC_NR_INT		4	/* UIC, CC, PD, VDM */
#define MAX77705_USBC_UIC_INT_M		0x0e
#define UIC_VBUSDETI			BIT(5)		/* BIT_VBUSDetI */
#define CC_CCSTATI			BIT(0)		/* BIT_CCStatI */

/* PMIC block (I2C 0x66): max77705-private.h */
#define MAX77705_PMIC_INTSRC_MASK	0x23	/* MAX77705_PMIC_REG_INTSRC_MASK */
#define INTSRC_CHG_TOP_FG		GENMASK(2, 0)	/* MAX77705_SRC_IRQ_CHG/TOP/FG */
#define INTSRC_USBC			BIT(3)		/* MAX77705_SRC_IRQ_USBC */

/* An interrupt with nothing pending this many times in a row is dropped */
#define MAX77705_IRQ_EMPTY_MAX		64

/* Charger block (I2C 0x69): max77705_charger.h / max77705-private.h */
#define MAX77705_CHG_DETAILS_00		0xb3	/* MAX77705_CHG_REG_DETAILS_00 */
#define MAX77705_CHG_DETAILS_02		0xb5	/* MAX77705_CHG_REG_DETAILS_02 */
#define MAX77705_CHG_CNFG_00		0xb7	/* MAX77705_CHG_REG_CNFG_00 */
#define MAX77705_CHG_CNFG_02		0xb9	/* MAX77705_CHG_REG_CNFG_02 */
#define MAX77705_CHG_CNFG_06		0xbd	/* MAX77705_CHG_REG_CNFG_06 */

#define DTLS00_CHGIN			GENMASK(6, 5)	/* MAX77705_CHGIN_DTLS */
#define DTLS00_WCIN			GENMASK(4, 3)	/* MAX77705_WCIN_DTLS */
#define DTLS_VALID			3	/* "VBUS is valid" */
#define DTLS02_BYP_OTG_OC		BIT(0)	/* BYP_DTLS bit 0: OTG overcurrent */

#define CNFG00_MODE			GENMASK(3, 0)	/* CHG_CNFG_00_MODE_MASK */
#define CNFG00_OTG			BIT(1)		/* CHG_CNFG_00_OTG_MASK */
#define CNFG00_BOOST			BIT(3)		/* CHG_CNFG_00_BOOST_MASK */
#define CNFG00_OTG_CTRL			(CNFG00_OTG | CNFG00_BOOST) /* CHG_CNFG_00_OTG_CTRL */

#define CNFG02_OTG_ILIM			GENMASK(7, 6)	/* CHG_CNFG_02_OTG_ILIM_MASK */
#define OTG_ILIM_900MA			1		/* MAX77705_OTG_ILIM_900 */

#define CNFG06_CHGPROT			GENMASK(3, 2)	/* charger setting protect */

/*
 * The charger modes max77705_chg_set_mode_state() turns into an OTG mode by
 * setting OTG and BOOST (0x0 -> 0xA, 0x4 -> 0xE, 0x5 -> 0xF). Any other mode
 * (UNO/wireless power share, the reserved ones) is left alone.
 */
static bool max77705_mode_otg_capable(unsigned int mode)
{
	return mode == 0x0 || mode == 0x4 || mode == 0x5;
}

static int role_switch = -1;
module_param(role_switch, int, 0644);
MODULE_PARM_DESC(role_switch,
		 "Switch the USB controller to host when the port is the data host: -1 follow DT maxim,enable-host-role (default), 0 off, 1 on");

static int vbus = -1;
module_param(vbus, int, 0644);
MODULE_PARM_DESC(vbus,
		 "Allow the charger's OTG boost (VBUS out, 900 mA limit) when the port is the source: -1 follow DT maxim,enable-otg-vbus (default), 0 off, 1 on");

static unsigned int poll_ms = 200;
module_param(poll_ms, uint, 0644);
MODULE_PARM_DESC(poll_ms, "CC status poll interval in ms (min 20, default 200)");

/* Poll faster while we drive VBUS, so it goes off quickly on detach */
#define MAX77705_POLL_VBUS_MS		50

struct max77705_usbc_status {
	u8 regs[MAX77705_STATUS_LEN];	/* 0x06..0x0d */
};

struct max77705_usbc {
	struct device *dev;
	struct regmap *usbc;
	struct regmap *chg;
	struct i2c_client *chg_client;

	struct usb_role_switch *role_sw;
	struct regulator *vbus_reg;
	struct regulator_dev *vbus_rdev;

	struct typec_port *port;
	struct typec_partner *partner;
	struct typec_capability cap;

	struct delayed_work work;
	struct mutex lock;

	/* the interrupt, if the device tree gives one */
	struct i2c_client *client;
	struct i2c_client *pmic_client;
	int irq;
	u8 saved_intsrc_mask;
	u8 saved_int_m[MAX77705_USBC_NR_INT];
	unsigned int irqs, irq_empty;

	u8 hw_rev, fw_rev, fw_minor;
	bool dt_host_role;		/* maxim,enable-host-role */
	bool dt_otg_vbus;		/* maxim,enable-otg-vbus */

	struct max77705_usbc_status cur;	/* last read */
	struct max77705_usbc_status prev;	/* the read before */
	bool have_prev;
	bool status_ok;
	u8 logged_cc0, logged_pd1, logged_bc;
	bool logged_once;

	enum usb_role applied_role;	/* what we last asked of the switch */
	bool vbus_on;			/* VBUS consumer enabled by us */
	bool otg_on;			/* charger in OTG mode (regulator state) */
	bool vbus_fault;		/* latched until detach */
	u8 saved_mode;			/* charger mode before OTG */
};

static inline u8 st_reg(const struct max77705_usbc_status *st, u8 reg)
{
	return st->regs[reg - MAX77705_STATUS_FIRST];
}

static inline unsigned int st_ccstat(const struct max77705_usbc_status *st)
{
	return FIELD_GET(CC0_CCSTAT, st_reg(st, MAX77705_CC_STATUS0));
}

static inline bool st_dfp(const struct max77705_usbc_status *st)
{
	return st_reg(st, MAX77705_PD_STATUS1) & PD1_DATAROLE;
}

static inline bool st_vbusdet(const struct max77705_usbc_status *st)
{
	return st_reg(st, MAX77705_BC_STATUS) & BC_VBUSDET;
}

static inline bool st_water(const struct max77705_usbc_status *st)
{
	return st_reg(st, MAX77705_CC_STATUS1) & CC1_CONNSTAT;
}

/* Module parameter -1 follows the device tree; 0 and 1 override it. */
static bool max77705_role_enabled(const struct max77705_usbc *mx)
{
	int p = READ_ONCE(role_switch);

	return p < 0 ? mx->dt_host_role : p > 0;
}

static bool max77705_vbus_enabled(const struct max77705_usbc *mx)
{
	int p = READ_ONCE(vbus);

	return p < 0 ? mx->dt_otg_vbus : p > 0;
}

/*
 * The data role the vendor driver acts on: host only when the firmware
 * reports us as the source (cc_SOURCE) and the data role as DFP. A sink
 * (laptop, charger), an accessory, or a source that swapped to UFP over PD
 * stays a device. Like max77705_notify_dr_status(), nothing becomes a host
 * while the CC block reports water in the port.
 */
static enum usb_role st_wanted_role(const struct max77705_usbc_status *st)
{
	if (st_ccstat(st) == CCSTAT_SOURCE && st_dfp(st) && !st_water(st))
		return USB_ROLE_HOST;
	return USB_ROLE_DEVICE;
}

/* ---------------------------------------------------------------------- */
/* VBUS: the charger's OTG boost, as a regulator                          */
/* ---------------------------------------------------------------------- */

static int max77705_otg_enable(struct regulator_dev *rdev)
{
	struct max77705_usbc *mx = rdev_get_drvdata(rdev);
	unsigned int dtls0, cnfg0, cnfg2, cnfg6, mode;
	int ret;

	if (!max77705_vbus_enabled(mx))
		return -EPERM;

	ret = regmap_read(mx->chg, MAX77705_CHG_DETAILS_00, &dtls0);
	if (!ret)
		ret = regmap_read(mx->chg, MAX77705_CHG_CNFG_00, &cnfg0);
	if (!ret)
		ret = regmap_read(mx->chg, MAX77705_CHG_CNFG_02, &cnfg2);
	if (!ret)
		ret = regmap_read(mx->chg, MAX77705_CHG_CNFG_06, &cnfg6);
	if (ret)
		return ret;

	/*
	 * Never boost into a VBUS (or wireless input) somebody else drives:
	 * CHGIN_DTLS must read 0 ("CHGIN < CHGIN_UVLO" in
	 * max77705_get_vbus_state()).
	 */
	if (FIELD_GET(DTLS00_CHGIN, dtls0) != 0 ||
	    FIELD_GET(DTLS00_WCIN, dtls0) == DTLS_VALID) {
		dev_warn(mx->dev, "VBUS: input present (DETAILS_00 %#04x), not boosting\n",
			 dtls0);
		return -EBUSY;
	}

	mode = FIELD_GET(CNFG00_MODE, cnfg0);
	if (!max77705_mode_otg_capable(mode)) {
		dev_warn(mx->dev, "VBUS: charger mode %#x, not boosting\n", mode);
		return -EBUSY;
	}

	/*
	 * OTG current limit 900 mA, as max77705_set_otg() sets it (hp_otg
	 * off). Only bits 7:6 of CNFG_02 are written; the fast-charge
	 * current in bits 5:0 is kept. If the write does not stick (the
	 * setting protection in CNFG_06 is locked) we do not boost.
	 */
	if (FIELD_GET(CNFG02_OTG_ILIM, cnfg2) != OTG_ILIM_900MA) {
		ret = regmap_update_bits(mx->chg, MAX77705_CHG_CNFG_02,
					 CNFG02_OTG_ILIM,
					 FIELD_PREP(CNFG02_OTG_ILIM, OTG_ILIM_900MA));
		if (!ret)
			ret = regmap_read(mx->chg, MAX77705_CHG_CNFG_02, &cnfg2);
		if (ret)
			return ret;
		if (FIELD_GET(CNFG02_OTG_ILIM, cnfg2) != OTG_ILIM_900MA) {
			dev_warn(mx->dev,
				 "VBUS: OTG limit did not stick (CNFG_02 %#04x, CNFG_06 %#04x), not boosting\n",
				 cnfg2, cnfg6);
			return -EIO;
		}
	}

	/* OTG on, boost on: max77705_chg_set_mode_state(SEC_BAT_CHG_MODE_OTG_ON) */
	ret = regmap_update_bits(mx->chg, MAX77705_CHG_CNFG_00, CNFG00_OTG_CTRL,
				 CNFG00_OTG_CTRL);
	if (ret)
		return ret;

	mx->saved_mode = mode;
	mx->otg_on = true;

	ret = regmap_read(mx->chg, MAX77705_CHG_CNFG_00, &cnfg0);
	dev_info(mx->dev, "VBUS on: charger mode %#x -> %#x (CNFG_02 %#04x)\n",
		 mode, ret ? 0xff : (u8)FIELD_GET(CNFG00_MODE, cnfg0), cnfg2);
	return 0;
}

static int max77705_otg_disable(struct regulator_dev *rdev)
{
	struct max77705_usbc *mx = rdev_get_drvdata(rdev);
	unsigned int cnfg0 = 0;
	int ret;

	/*
	 * OTG off, boost off: what max77705_charger_initialize() writes
	 * (update CNFG_00, 0, CHG_CNFG_00_OTG_CTRL). Only ever undoes our own
	 * enable; this is allowed whatever the vbus parameter says.
	 */
	if (!mx->otg_on)
		return 0;

	ret = regmap_update_bits(mx->chg, MAX77705_CHG_CNFG_00, CNFG00_OTG_CTRL, 0);
	if (ret) {
		dev_err(mx->dev, "VBUS: failed to turn the boost off: %d\n", ret);
		return ret;
	}
	mx->otg_on = false;
	regmap_read(mx->chg, MAX77705_CHG_CNFG_00, &cnfg0);
	dev_info(mx->dev, "VBUS off: charger mode %#x\n",
		 (u8)FIELD_GET(CNFG00_MODE, cnfg0));
	return 0;
}

static int max77705_otg_is_enabled(struct regulator_dev *rdev)
{
	struct max77705_usbc *mx = rdev_get_drvdata(rdev);

	/*
	 * Our own state, not the hardware's: the regulator core must never
	 * find a boost it did not start and "clean it up" with a write.
	 */
	return mx->otg_on;
}

static const struct regulator_ops max77705_otg_ops = {
	.enable = max77705_otg_enable,
	.disable = max77705_otg_disable,
	.is_enabled = max77705_otg_is_enabled,
};

static const struct regulator_desc max77705_otg_desc = {
	.name = "max77705-otg-vbus",
	.of_match = "vbus-regulator",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &max77705_otg_ops,
	.n_voltages = 1,
	.fixed_uV = 5000000,
};

static void max77705_vbus_set(struct max77705_usbc *mx, bool on)
{
	int ret;

	if (!mx->vbus_reg || mx->vbus_on == on)
		return;

	if (on) {
		ret = regulator_enable(mx->vbus_reg);
		if (ret) {
			dev_warn(mx->dev, "VBUS enable failed (%d); staying off until detach\n",
				 ret);
			mx->vbus_fault = true;
			return;
		}
	} else {
		ret = regulator_disable(mx->vbus_reg);
		if (ret)
			dev_err(mx->dev, "VBUS disable failed: %d\n", ret);
	}
	mx->vbus_on = on;
}

/* Overcurrent: max77705_bypass_irq() turns OTG off on BYP_DTLS bit 0 */
static void max77705_vbus_check_fault(struct max77705_usbc *mx)
{
	unsigned int dtls2;

	if (!mx->vbus_on || regmap_read(mx->chg, MAX77705_CHG_DETAILS_02, &dtls2))
		return;
	if (dtls2 & DTLS02_BYP_OTG_OC) {
		dev_warn(mx->dev, "VBUS overcurrent (DETAILS_02 %#04x), boost off until detach\n",
			 dtls2);
		mx->vbus_fault = true;
	}
}

/* ---------------------------------------------------------------------- */
/* Role switch and Type-C class                                           */
/* ---------------------------------------------------------------------- */

static void max77705_role_set(struct max77705_usbc *mx, enum usb_role role)
{
	int ret;

	if (!mx->role_sw || mx->applied_role == role)
		return;

	ret = usb_role_switch_set_role(mx->role_sw, role);
	if (ret) {
		dev_err_ratelimited(mx->dev, "role switch to %s failed: %d\n",
				    usb_role_string(role), ret);
		return;
	}
	dev_info(mx->dev, "USB role: %s\n", usb_role_string(role));
	mx->applied_role = role;
}

static void max77705_typec_update(struct max77705_usbc *mx,
				  const struct max77705_usbc_status *st)
{
	unsigned int ccstat = st_ccstat(st);
	u8 cc0 = st_reg(st, MAX77705_CC_STATUS0);
	bool attached = ccstat != CCSTAT_NONE;

	if (!mx->port)
		return;

	if (attached && !mx->partner) {
		struct typec_partner_desc desc = {
			.accessory = ccstat == CCSTAT_AUDIO ? TYPEC_ACCESSORY_AUDIO :
				     ccstat == CCSTAT_DEBUG ? TYPEC_ACCESSORY_DEBUG :
				     TYPEC_ACCESSORY_NONE,
		};

		mx->partner = typec_register_partner(mx->port, &desc);
		if (IS_ERR(mx->partner))
			mx->partner = NULL;
	} else if (!attached && mx->partner) {
		typec_unregister_partner(mx->partner);
		mx->partner = NULL;
	}

	typec_set_pwr_role(mx->port, ccstat == CCSTAT_SOURCE ? TYPEC_SOURCE : TYPEC_SINK);
	typec_set_data_role(mx->port, attached && st_dfp(st) ? TYPEC_HOST : TYPEC_DEVICE);
	typec_set_vconn_role(mx->port, cc0 & CC0_CCVCNSTAT ? TYPEC_SOURCE : TYPEC_SINK);
	if (ccstat == CCSTAT_SINK) {
		switch (FIELD_GET(CC0_CCISTAT, cc0)) {
		case 2:
			typec_set_pwr_opmode(mx->port, TYPEC_PWR_MODE_1_5A);
			break;
		case 3:
			typec_set_pwr_opmode(mx->port, TYPEC_PWR_MODE_3_0A);
			break;
		default:
			typec_set_pwr_opmode(mx->port, TYPEC_PWR_MODE_USB);
			break;
		}
	} else {
		typec_set_pwr_opmode(mx->port, TYPEC_PWR_MODE_USB);
	}
}

/* ---------------------------------------------------------------------- */
/* Polling                                                                */
/* ---------------------------------------------------------------------- */

static void max77705_log_status(struct max77705_usbc *mx,
				const struct max77705_usbc_status *st)
{
	u8 cc0 = st_reg(st, MAX77705_CC_STATUS0);
	u8 pd1 = st_reg(st, MAX77705_PD_STATUS1);
	u8 bc = st_reg(st, MAX77705_BC_STATUS);

	if (mx->logged_once && cc0 == mx->logged_cc0 && pd1 == mx->logged_pd1 &&
	    (bc & BC_VBUSDET) == (mx->logged_bc & BC_VBUSDET))
		return;

	dev_info(mx->dev,
		 "cc: %s pin=%lu rp=%s vconn=%d data=%s vbus=%d chgtyp=%lu (cc0 %#04x cc1 %#04x pd0 %#04x pd1 %#04x bc %#04x sys %#04x)\n",
		 ccstat_names[FIELD_GET(CC0_CCSTAT, cc0)],
		 FIELD_GET(CC0_CCPINSTAT, cc0),
		 ccistat_names[FIELD_GET(CC0_CCISTAT, cc0)],
		 !!(cc0 & CC0_CCVCNSTAT), pd1 & PD1_DATAROLE ? "DFP" : "UFP",
		 !!(bc & BC_VBUSDET), FIELD_GET(BC_CHGTYP, bc), cc0,
		 st_reg(st, MAX77705_CC_STATUS1), st_reg(st, MAX77705_PD_STATUS0),
		 pd1, bc, st_reg(st, MAX77705_USBC_STATUS2));

	mx->logged_cc0 = cc0;
	mx->logged_pd1 = pd1;
	mx->logged_bc = bc;
	mx->logged_once = true;
}

static void max77705_apply(struct max77705_usbc *mx)
{
	const struct max77705_usbc_status *st = &mx->cur;
	unsigned int ccstat = st_ccstat(st);
	/* two equal reads in a row before anything is turned on */
	bool stable = mx->have_prev &&
		st_reg(st, MAX77705_CC_STATUS0) == st_reg(&mx->prev, MAX77705_CC_STATUS0) &&
		st_reg(st, MAX77705_PD_STATUS1) == st_reg(&mx->prev, MAX77705_PD_STATUS1);
	enum usb_role role;
	bool want_vbus;

	if (ccstat != CCSTAT_SOURCE)
		mx->vbus_fault = false;	/* detach (or role change) clears it */

	want_vbus = max77705_vbus_enabled(mx) && ccstat == CCSTAT_SOURCE &&
		    !st_water(st) && !mx->vbus_fault;
	role = max77705_role_enabled(mx) ? st_wanted_role(st) : USB_ROLE_DEVICE;

	/* Off is always safe and immediate; on waits for a stable state. */
	max77705_vbus_check_fault(mx);
	if (!want_vbus || mx->vbus_fault)
		max77705_vbus_set(mx, false);
	if (role == USB_ROLE_DEVICE)
		max77705_role_set(mx, role);

	if (!stable)
		return;

	/*
	 * Before the boost goes on, the CC block must not see a VBUS either
	 * (BC_STATUS VBUSDet); once on, it sees our own.
	 */
	if (want_vbus && !mx->vbus_on && st_vbusdet(st)) {
		dev_warn_ratelimited(mx->dev, "VBUS present while source; not boosting yet\n");
		want_vbus = false;
	}
	if (want_vbus)
		max77705_vbus_set(mx, true);
	if (role == USB_ROLE_HOST)
		max77705_role_set(mx, role);
}

static int max77705_read_status(struct max77705_usbc *mx,
				struct max77705_usbc_status *st)
{
	return regmap_bulk_read(mx->usbc, MAX77705_STATUS_FIRST, st->regs,
				MAX77705_STATUS_LEN);
}

static void max77705_poll(struct work_struct *work)
{
	struct max77705_usbc *mx = container_of(to_delayed_work(work),
						struct max77705_usbc, work);
	struct max77705_usbc_status st;
	unsigned int delay;
	int ret;

	mutex_lock(&mx->lock);

	ret = max77705_read_status(mx, &st);
	if (ret) {
		/* Unknown state: back to the safe defaults. */
		if (mx->status_ok)
			dev_warn(mx->dev, "status read failed: %d\n", ret);
		mx->status_ok = false;
		mx->have_prev = false;
		max77705_vbus_set(mx, false);
		max77705_role_set(mx, USB_ROLE_DEVICE);
	} else {
		mx->prev = mx->cur;
		mx->have_prev = mx->status_ok;
		mx->cur = st;
		mx->status_ok = true;

		max77705_log_status(mx, &st);
		max77705_typec_update(mx, &st);
		max77705_apply(mx);
	}

	delay = max(READ_ONCE(poll_ms), 20U);
	if (mx->vbus_on)
		delay = min(delay, (unsigned int)MAX77705_POLL_VBUS_MS);

	mutex_unlock(&mx->lock);

	queue_delayed_work(system_freezable_wq, &mx->work, msecs_to_jiffies(delay));
}

/* ---------------------------------------------------------------------- */
/* sysfs                                                                  */
/* ---------------------------------------------------------------------- */

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct max77705_usbc *mx = dev_get_drvdata(dev);
	unsigned int dtls0 = 0, dtls2 = 0, cnfg0 = 0, cnfg2 = 0, cnfg6 = 0;
	struct max77705_usbc_status st;
	ssize_t len = 0;
	u8 cc0, pd1, bc;
	bool ok;

	mutex_lock(&mx->lock);
	st = mx->cur;
	ok = mx->status_ok;
	mutex_unlock(&mx->lock);

	cc0 = st_reg(&st, MAX77705_CC_STATUS0);
	pd1 = st_reg(&st, MAX77705_PD_STATUS1);
	bc = st_reg(&st, MAX77705_BC_STATUS);

	len += sysfs_emit_at(buf, len, "firmware: hw %#04x fw %#04x.%u\n",
			     mx->hw_rev, mx->fw_rev, mx->fw_minor);
	len += sysfs_emit_at(buf, len, "status_valid: %d\n", ok);
	len += sysfs_emit_at(buf, len, "ccstat: %s\n",
			     ccstat_names[FIELD_GET(CC0_CCSTAT, cc0)]);
	len += sysfs_emit_at(buf, len, "cc_pin: %lu\n", FIELD_GET(CC0_CCPINSTAT, cc0));
	len += sysfs_emit_at(buf, len, "rp_current: %s\n",
			     ccistat_names[FIELD_GET(CC0_CCISTAT, cc0)]);
	len += sysfs_emit_at(buf, len, "vconn: %d\n", !!(cc0 & CC0_CCVCNSTAT));
	len += sysfs_emit_at(buf, len, "pd_data_role: %s\n",
			     pd1 & PD1_DATAROLE ? "DFP" : "UFP");
	len += sysfs_emit_at(buf, len, "vbus_detected: %d\n", !!(bc & BC_VBUSDET));
	len += sysfs_emit_at(buf, len, "bc12_type: %lu (pr %lu)\n",
			     FIELD_GET(BC_CHGTYP, bc), FIELD_GET(BC_PRCHGTYP, bc));
	len += sysfs_emit_at(buf, len, "water: %d\n",
			     !!(st_reg(&st, MAX77705_CC_STATUS1) & CC1_CONNSTAT));
	len += sysfs_emit_at(buf, len, "wanted_role: %s\n",
			     usb_role_string(st_wanted_role(&st)));
	len += sysfs_emit_at(buf, len, "applied_role: %s (role_switch=%d param=%d dt=%d%s)\n",
			     usb_role_string(mx->applied_role), max77705_role_enabled(mx),
			     READ_ONCE(role_switch), mx->dt_host_role,
			     mx->role_sw ? "" : ", no switch");
	len += sysfs_emit_at(buf, len, "vbus_out: %d (vbus=%d param=%d dt=%d fault=%d%s)\n",
			     mx->otg_on, max77705_vbus_enabled(mx), READ_ONCE(vbus),
			     mx->dt_otg_vbus, mx->vbus_fault,
			     mx->vbus_reg ? "" : ", no regulator");
	len += sysfs_emit_at(buf, len, "usbc_regs_06_0d: %*ph\n",
			     MAX77705_STATUS_LEN, st.regs);
	len += sysfs_emit_at(buf, len, "irq: %d, handled %u\n", mx->irq, mx->irqs);

	if (mx->chg &&
	    !regmap_read(mx->chg, MAX77705_CHG_DETAILS_00, &dtls0) &&
	    !regmap_read(mx->chg, MAX77705_CHG_DETAILS_02, &dtls2) &&
	    !regmap_read(mx->chg, MAX77705_CHG_CNFG_00, &cnfg0) &&
	    !regmap_read(mx->chg, MAX77705_CHG_CNFG_02, &cnfg2) &&
	    !regmap_read(mx->chg, MAX77705_CHG_CNFG_06, &cnfg6))
		len += sysfs_emit_at(buf, len,
				     "charger: DETAILS_00 %#04x DETAILS_02 %#04x CNFG_00 %#04x (mode %#lx) CNFG_02 %#04x (otg_ilim %lu) CNFG_06 %#04x (chgprot %lu)\n",
				     dtls0, dtls2, cnfg0, FIELD_GET(CNFG00_MODE, cnfg0),
				     cnfg2, FIELD_GET(CNFG02_OTG_ILIM, cnfg2),
				     cnfg6, FIELD_GET(CNFG06_CHGPROT, cnfg6));
	return len;
}
static DEVICE_ATTR_RO(status);

static struct attribute *max77705_usbc_attrs[] = {
	&dev_attr_status.attr,
	NULL
};
ATTRIBUTE_GROUPS(max77705_usbc);

/* ---------------------------------------------------------------------- */
/* Probe                                                                  */
/* ---------------------------------------------------------------------- */

/*
 * The USBC block is read-only to this driver, and the interrupt registers
 * (0x02..0x05, cleared on read) and the opcode mailbox are not readable
 * through it either, so that nothing (regmap debugfs included) disturbs
 * the firmware.
 */
static const struct regmap_range max77705_usbc_rd_ranges[] = {
	regmap_reg_range(MAX77705_USBC_HW_REV, MAX77705_USBC_FW_REV),
	regmap_reg_range(MAX77705_USBC_STATUS1, MAX77705_PD_STATUS1),
};

static const struct regmap_access_table max77705_usbc_rd_table = {
	.yes_ranges = max77705_usbc_rd_ranges,
	.n_yes_ranges = ARRAY_SIZE(max77705_usbc_rd_ranges),
};

static const struct regmap_access_table max77705_none_table = { };

static const struct regmap_config max77705_usbc_regmap = {
	.name = "usbc",
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = MAX77705_PD_STATUS1,
	.rd_table = &max77705_usbc_rd_table,
	.wr_table = &max77705_none_table,
	.cache_type = REGCACHE_NONE,
};

/*
 * Charger: the status and configuration registers can be read (not
 * CHG_INT 0xb0, cleared on read); only CNFG_00 (mode) and CNFG_02 (whose
 * OTG limit field alone is updated) can be written.
 */
static const struct regmap_range max77705_chg_rd_ranges[] = {
	regmap_reg_range(0xb1, 0xc6),	/* CHG_INT_MASK .. SAFEOUT_CTRL */
};

static const struct regmap_access_table max77705_chg_rd_table = {
	.yes_ranges = max77705_chg_rd_ranges,
	.n_yes_ranges = ARRAY_SIZE(max77705_chg_rd_ranges),
};

static const struct regmap_range max77705_chg_wr_ranges[] = {
	regmap_reg_range(MAX77705_CHG_CNFG_00, MAX77705_CHG_CNFG_00),
	regmap_reg_range(MAX77705_CHG_CNFG_02, MAX77705_CHG_CNFG_02),
};

static const struct regmap_access_table max77705_chg_wr_table = {
	.yes_ranges = max77705_chg_wr_ranges,
	.n_yes_ranges = ARRAY_SIZE(max77705_chg_wr_ranges),
};

static const struct regmap_config max77705_chg_regmap = {
	.name = "charger",
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xc6,	/* MAX77705_CHG_REG_SAFEOUT_CTRL */
	.rd_table = &max77705_chg_rd_table,
	.wr_table = &max77705_chg_wr_table,
	.cache_type = REGCACHE_NONE,
};

static void max77705_unregister_i2c(void *client)
{
	i2c_unregister_device(client);
}

/* ---------------------------------------------------------------------- */
/* Interrupt (optional)                                                   */
/* ---------------------------------------------------------------------- */

static irqreturn_t max77705_usbc_irq(int irq, void *data)
{
	struct max77705_usbc *mx = data;
	u8 ints[MAX77705_USBC_NR_INT];
	int ret;

	ret = i2c_smbus_read_i2c_block_data(mx->client, MAX77705_USBC_UIC_INT,
					    sizeof(ints), ints);
	if (ret != sizeof(ints)) {
		dev_err_ratelimited(mx->dev, "failed to read UIC_INT..VDM_INT: %d\n",
				    ret);
		ints[0] = ints[1] = 0;
	}

	if ((ints[0] & UIC_VBUSDETI) || (ints[1] & CC_CCSTATI)) {
		mx->irqs++;
		mx->irq_empty = 0;
		/* keep the system up while the poll looks */
		pm_wakeup_event(mx->dev, 500);
		mod_delayed_work(system_freezable_wq, &mx->work, 0);
	} else if (++mx->irq_empty >= MAX77705_IRQ_EMPTY_MAX) {
		dev_err(mx->dev, "interrupt with nothing pending %u times (%*ph): switching it off, polling only\n",
			mx->irq_empty, (int)sizeof(ints), ints);
		disable_irq_nosync(irq);
	}

	return IRQ_HANDLED;
}

static void max77705_usbc_irq_restore(void *data)
{
	struct max77705_usbc *mx = data;
	int i;

	disable_irq(mx->irq);
	/* the handler may have queued a poll after remove() cancelled it */
	cancel_delayed_work_sync(&mx->work);
	for (i = 0; i < MAX77705_USBC_NR_INT; i++)
		i2c_smbus_write_byte_data(mx->client,
					  MAX77705_USBC_UIC_INT_M + i,
					  mx->saved_int_m[i]);
	i2c_smbus_write_byte_data(mx->pmic_client, MAX77705_PMIC_INTSRC_MASK,
				  mx->saved_intsrc_mask);
}

static int max77705_usbc_setup_irq(struct max77705_usbc *mx,
				   struct i2c_client *client)
{
	static const u8 int_m[MAX77705_USBC_NR_INT] = {
		0xff & ~UIC_VBUSDETI, 0xff & ~CC_CCSTATI, 0xff, 0xff,
	};
	struct device *dev = mx->dev;
	u8 ints[MAX77705_USBC_NR_INT];
	int i, ret;

	mx->client = client;
	mx->irq = client->irq;
	if (mx->irq <= 0)
		return 0;

	mx->pmic_client = i2c_new_ancillary_device(client, "pmic", 0x66);
	if (IS_ERR(mx->pmic_client))
		return dev_err_probe(dev, PTR_ERR(mx->pmic_client),
				     "no PMIC I2C client (is pmic@66 disabled?)\n");
	ret = devm_add_action_or_reset(dev, max77705_unregister_i2c,
				       mx->pmic_client);
	if (ret)
		return ret;

	ret = i2c_smbus_read_byte_data(mx->pmic_client, MAX77705_PMIC_INTSRC_MASK);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to read INTSRC_MASK\n");
	mx->saved_intsrc_mask = ret;
	ret = i2c_smbus_read_i2c_block_data(client, MAX77705_USBC_UIC_INT_M,
					    sizeof(mx->saved_int_m),
					    mx->saved_int_m);
	if (ret != sizeof(mx->saved_int_m))
		return dev_err_probe(dev, ret < 0 ? ret : -EIO,
				     "failed to read the USBC interrupt masks\n");

	for (i = 0; i < MAX77705_USBC_NR_INT; i++) {
		ret = i2c_smbus_write_byte_data(client,
						MAX77705_USBC_UIC_INT_M + i,
						int_m[i]);
		if (ret)
			return dev_err_probe(dev, ret, "failed to write the USBC interrupt masks\n");
	}
	/* pending interrupts are cleared on read */
	i2c_smbus_read_i2c_block_data(client, MAX77705_USBC_UIC_INT,
				      sizeof(ints), ints);

	ret = i2c_smbus_write_byte_data(mx->pmic_client, MAX77705_PMIC_INTSRC_MASK,
					(mx->saved_intsrc_mask | INTSRC_CHG_TOP_FG) &
					~INTSRC_USBC);
	if (ret)
		return dev_err_probe(dev, ret, "failed to write INTSRC_MASK\n");

	ret = devm_request_threaded_irq(dev, mx->irq, NULL, max77705_usbc_irq,
					IRQF_ONESHOT, "max77705-usbc", mx);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the interrupt\n");

	ret = devm_add_action_or_reset(dev, max77705_usbc_irq_restore, mx);
	if (ret)
		return ret;

	/* "wakeup-source" in the device tree makes the I2C core arm it */
	dev_info(dev, "interrupt %d: INTSRC_MASK %#04x, USBC masks %*ph (were %*ph), wake %s\n",
		 mx->irq, (mx->saved_intsrc_mask | INTSRC_CHG_TOP_FG) & ~INTSRC_USBC,
		 MAX77705_USBC_NR_INT, int_m, MAX77705_USBC_NR_INT,
		 mx->saved_int_m, device_may_wakeup(dev) ? "on" : "off");
	return 0;
}

static int max77705_usbc_setup_vbus(struct max77705_usbc *mx,
				    struct i2c_client *client)
{
	struct device *dev = mx->dev;
	struct regulator_config cfg = { };
	int ret;

	if (!device_property_present(dev, "vbus-supply"))
		return 0;

	/* The charger at its own address ("charger" in reg-names). */
	mx->chg_client = i2c_new_ancillary_device(client, "charger", 0x69);
	if (IS_ERR(mx->chg_client))
		return dev_err_probe(dev, PTR_ERR(mx->chg_client),
				     "no charger I2C client\n");
	ret = devm_add_action_or_reset(dev, max77705_unregister_i2c, mx->chg_client);
	if (ret)
		return ret;

	mx->chg = devm_regmap_init_i2c(mx->chg_client, &max77705_chg_regmap);
	if (IS_ERR(mx->chg))
		return PTR_ERR(mx->chg);

	cfg.dev = dev;
	cfg.driver_data = mx;
	mx->vbus_rdev = devm_regulator_register(dev, &max77705_otg_desc, &cfg);
	if (IS_ERR(mx->vbus_rdev))
		return dev_err_probe(dev, PTR_ERR(mx->vbus_rdev),
				     "failed to register the VBUS regulator\n");

	mx->vbus_reg = devm_regulator_get_optional(dev, "vbus");
	if (IS_ERR(mx->vbus_reg)) {
		ret = PTR_ERR(mx->vbus_reg);
		mx->vbus_reg = NULL;
		if (ret != -ENODEV)
			return dev_err_probe(dev, ret, "no VBUS supply\n");
	}
	return 0;
}

static int max77705_usbc_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct max77705_usbc *mx;
	struct device_node *np;
	unsigned int val;
	int ret;

	mx = devm_kzalloc(dev, sizeof(*mx), GFP_KERNEL);
	if (!mx)
		return -ENOMEM;

	mx->dev = dev;
	mx->applied_role = USB_ROLE_DEVICE;	/* the dwc3 default on r0s */
	mutex_init(&mx->lock);
	INIT_DELAYED_WORK(&mx->work, max77705_poll);
	i2c_set_clientdata(client, mx);

	mx->usbc = devm_regmap_init_i2c(client, &max77705_usbc_regmap);
	if (IS_ERR(mx->usbc))
		return PTR_ERR(mx->usbc);

	ret = regmap_read(mx->usbc, MAX77705_USBC_HW_REV, &val);
	if (ret)
		return dev_err_probe(dev, -ENODEV, "no answer at %#x\n", client->addr);
	mx->hw_rev = val;
	ret = regmap_read(mx->usbc, MAX77705_USBC_FW_REV, &val);
	if (ret)
		return ret;
	mx->fw_rev = val;
	ret = regmap_read(mx->usbc, MAX77705_USBC_FW_MINOR, &val);
	if (ret)
		return ret;
	mx->fw_minor = val & MAX77705_FW_MINOR_MASK;

	mx->dt_host_role = device_property_read_bool(dev, "maxim,enable-host-role");
	mx->dt_otg_vbus = device_property_read_bool(dev, "maxim,enable-otg-vbus");

	dev_info(dev, "USB-C controller: hw rev %#04x, firmware %#04x.%u, host role %s, OTG VBUS %s\n",
		 mx->hw_rev, mx->fw_rev, mx->fw_minor,
		 max77705_role_enabled(mx) ? "on" : "off",
		 max77705_vbus_enabled(mx) ? "on" : "off");

	/*
	 * The USB controller's role switch. Looked up even with role_switch=0,
	 * as the parameter can be turned on at runtime; it is only used then.
	 */
	np = of_parse_phandle(dev->of_node, "samsung,role-switch", 0);
	if (np) {
		mx->role_sw = usb_role_switch_find_by_fwnode(of_fwnode_handle(np));
		of_node_put(np);
		if (!mx->role_sw)
			return dev_err_probe(dev, -EPROBE_DEFER,
					     "role switch not registered yet\n");
	} else {
		dev_info(dev, "no samsung,role-switch: status only\n");
	}

	ret = max77705_usbc_setup_vbus(mx, client);
	if (ret)
		goto err_put_sw;

	ret = max77705_usbc_setup_irq(mx, client);
	if (ret)
		goto err_put_sw;

	mx->cap.type = TYPEC_PORT_DRP;
	mx->cap.data = TYPEC_PORT_DRD;
	mx->cap.revision = USB_TYPEC_REV_1_2;
	mx->cap.pd_revision = 0x300;
	mx->cap.prefer_role = TYPEC_NO_PREFERRED_ROLE;
	mx->cap.driver_data = mx;
	mx->port = typec_register_port(dev, &mx->cap);
	if (IS_ERR(mx->port)) {
		dev_warn(dev, "no Type-C class port: %ld\n", PTR_ERR(mx->port));
		mx->port = NULL;
	}

	queue_delayed_work(system_freezable_wq, &mx->work, 0);
	return 0;

err_put_sw:
	usb_role_switch_put(mx->role_sw);
	return ret;
}

/* Back to the defaults: VBUS off first, then device mode. */
static void max77705_usbc_quiesce(struct max77705_usbc *mx)
{
	cancel_delayed_work_sync(&mx->work);

	mutex_lock(&mx->lock);
	max77705_vbus_set(mx, false);
	if (mx->otg_on && mx->vbus_rdev)	/* belt and braces */
		max77705_otg_disable(mx->vbus_rdev);
	max77705_role_set(mx, USB_ROLE_DEVICE);
	mutex_unlock(&mx->lock);
}

static void max77705_usbc_remove(struct i2c_client *client)
{
	struct max77705_usbc *mx = i2c_get_clientdata(client);

	max77705_usbc_quiesce(mx);

	if (mx->partner)
		typec_unregister_partner(mx->partner);
	typec_unregister_port(mx->port);
	usb_role_switch_put(mx->role_sw);
}

static void max77705_usbc_shutdown(struct i2c_client *client)
{
	max77705_usbc_quiesce(i2c_get_clientdata(client));
}

static const struct of_device_id max77705_usbc_of_match[] = {
	{ .compatible = "maxim,max77705-usbc" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77705_usbc_of_match);

static struct i2c_driver max77705_usbc_driver = {
	.driver = {
		.name = "max77705-usbc",
		.of_match_table = max77705_usbc_of_match,
		.dev_groups = max77705_usbc_groups,
	},
	.probe = max77705_usbc_probe,
	.remove = max77705_usbc_remove,
	.shutdown = max77705_usbc_shutdown,
};
module_i2c_driver(max77705_usbc_driver);

MODULE_DESCRIPTION("Maxim MAX77705 USB Type-C status, role and OTG VBUS driver");
MODULE_LICENSE("GPL");
