// SPDX-License-Identifier: GPL-2.0-only
/*
 * Brightness, display off/on and 60 Hz for the Samsung S6E3FAC panel of the
 * Galaxy S22 (r0s, Exynos 2200), on the display the bootloader left running.
 *
 * Nothing in this kernel drives DECON or DSIM: the picture is the
 * bootloader's framebuffer, shown by simpledrm, with DECON0 in command mode
 * sending a DSC frame on every TE pulse of the panel. This driver owns only
 * DSIM0's command path: it pauses DECON's hardware trigger, puts DCS packets
 * in DSIM's TX FIFOs, waits for them to leave and lets frames run again. It
 * is the kernel form of the user-space tool r0s-panel-rate.py, which was
 * verified on the phone (set60, panel-off, panel-on) and whose safety rules
 * it keeps: register allowlists, the same preflight, the same timeouts,
 * the trigger always unmasked again on error, and DSIM_RXFIFO, DSIM_PKTHDR
 * and DSIM_PAYLOAD never read. It is a backlight driver, not a drm_panel,
 * because there is no DSI host in this kernel to hang a panel on; when a
 * takeover KMS driver (gs-decon style) arrives, this goes.
 *
 * Citations (paths in the stock kernel, ExtremeXT/android_kernel_samsung_s5e9925,
 * the local sparse checkout vendor-s5e9925):
 *   R0  = drivers/gpu/drm/samsung/panel_decon/s6e3fac/s6e3fac_rainbow_r0_panel.h
 *   RD0 = .../panel_decon/s6e3fac/s6e3fac_rainbow_r0_panel_dimming.h
 *   SF  = .../panel_decon/s6e3fac/s6e3fac.c
 *   PB  = .../panel_decon/panel_bl.c, PBH = .../panel_decon/panel_bl.h
 *   PC  = .../panel_decon/panel.c
 *   RD  = drivers/gpu/drm/samsung/dpu/exynos_p1/cal_pm/regs-decon.h
 *   RS  = drivers/gpu/drm/samsung/dpu/exynos_p1/cal_pm/regs-dsim.h
 *   DS  = drivers/gpu/drm/samsung/dpu/exynos_p1/exynos_drm_dsim.c
 *   DR  = drivers/gpu/drm/samsung/dpu/exynos_p1/cal_pm/dsim_reg.c
 *   DC  = drivers/gpu/drm/samsung/dpu/exynos_p1/cal_pm/decon_reg.c
 *   CFG = arch/arm64/configs/r0s.config
 *   B0  = stock base0.dts (decompiled)
 *
 * Brightness on this panel (stock MCD driver, panel "rainbow_r0")
 * ---------------------------------------------------------------
 * The panel uses BRIGHTNESS_CONTROL_TYPE_GAMMA_MODE2 (RD0:172): the DDI
 * interpolates gamma and AOR itself from the 16-bit DCS 0x51
 * (WRDISBV) value, so the host sends no gamma table per level. Stock's
 * set-bl-seq (R0:3996-4004) is: level 1 and 2 keys on (9F A5 A5, F0 5A 5A;
 * R0:2502-2503), set-bl-1-param-seq (empty, R0:3960-3962),
 * set-bl-2-param-seq (R0:3966-3993), gamma update F7 0F (R0:2671, the
 * #else branch: CONFIG_SUPPORT_DDI_CMDLOG is not set), keys off (F0 A5 A5,
 * 9F 5A 5A; R0:2505-2506). What set-bl-2-param-seq sends at 60NS, normal
 * (non-HBM) brightness:
 *   - 93 @0x85 GLUT_CTRL (R0:3075-3077): per refresh rate only, 0x00 at
 *     60NS (R0:874-880). Not sent.
 *   - 98 @0x4E AOR manual + BD 81 / BD 03 (R0:3306-3326): manual AOR is off
 *     at 60NS (R0:517-527) and its value "don't care" (R0:185-193). Not sent.
 *   - ACL: 98 @0x147, 98 @0x156, 98 @0x14D static (R0:3156-3171); 55 OPR
 *     depends on the ACL setting and on HBM, not on the level (SF:246-264,
 *     R0:625-638). Not sent: the bootloader's ACL stays.
 *   - GLUT (A1 table, R0:3975-3977): only for 96/60/48 HS (SF:2305-2316).
 *     Not at 60NS. Neither is the analog gamma offset, which exists only
 *     for HS modes (SF:2318-2323).
 *   - smooth dimming 94 @0x0E (R0:2562-2565, 2949-2950), dimming transition
 *     53 (R0:3137-3141) and 94 @0x0D (R0:3143-3147): per rate, not per
 *     level. With smooth dimming 0x0F, 0x28, 0x28 at 60NS and 120HS; without
 *     it 0x00, 0x20, 0x20 (R0:587-623; stock drops it while the rate
 *     changes or the display is off, SF:203-229). 0x20 is the DCS BCTRL bit
 *     of WRCTRLD, 0x08 the dimming bit. Sent with every level, so BCTRL is
 *     known to be on whatever the bootloader left.
 *   - 51 hi lo (R0:3174-3178): the level, from rainbow_r0_brt_table
 *     (R0:77-130, below).
 *   - B1 @0x01 TSET (temperature, SF:469-486), 92 @0x279 IRC mode (a user
 *     setting, SF:364-369), 87 @0x09 mAFPC scale (CFG:125; the ABC
 *     anti-burn-in compensation, whose images Android uploads, SF:1519-1560).
 *     None is a function of the level alone. Not sent.
 * So at 60NS the minimal stock-equivalent sequence is: keys on, the
 * dimming trio, 51 hi lo, F7 0F, keys off. No AOR, ELVSS or gamma table
 * follows the level in normal mode.
 *
 * Range: stock's UI brightness 0..255 is the step index into the normal
 * half of rainbow_r0_brt_table (256 steps, one platform level per step,
 * RD0:31, 35, 151-153; PB:320-360), 0x0008..0x07FF, which is 2..500 nits
 * (rainbow_r0_lum_tbl, RD0:90-122). Levels above 255 are HBM, 0x0800..0x0FFF
 * up to 1000 nits (R0:131-182; PB:107-121): not exposed. Stock's default
 * level is 128 (UI_DEF_BRIGHTNESS, PBH:49), 0x0348, 205 nits. So this
 * driver registers a BACKLIGHT_RAW device with max_brightness 255 and sends
 * exactly stock's 0x51 value for each level; 0 is stock's minimum (2 nits),
 * not black: the panel goes dark through bl_power.
 *
 * Packet format (as r0s-panel-rate.py): one-byte commands as DCS short
 * write 0x05, longer ones as DCS long write 0x39 (the MCD adapter,
 * dpu/panel/mcd-panel-samsung-drv.c:1669-1673); payload words little-endian
 * before the header (DS:1631-1680, DS:2037-2039); a non-zero register
 * offset is preceded by the global-parameter pointer B0 <ofs hi> <ofs lo>
 * <reg> (DDI_SUPPORT_2BYTE_GPARA | DDI_SUPPORT_POINT_GPARA, R0:4541-4542;
 * PC:1069-1099).
 */

#include <linux/backlight.h>
#include <linux/build_bug.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <video/mipi_display.h>

/* DECON0 main block (B0:7338 drmdecon0 reg "main"), offsets from RD */
#define DECON_VERSION		0x000	/* RD:126 */
#define FRAME_COUNT		0x004	/* RD:129, decon_reg_get_frame_cnt() DC:2616 */
#define GLOBAL_CON		0x020	/* RD:132 */
#define  GC_CMD_MODE		BIT(8)	/* RD:140 OPERATION_MODE_CMD_F */
#define  GC_EN			(BIT(1) | BIT(0))	/* RD:143-144 */
#define TRIG_CON		0x030	/* RD:146 */
#define  TC_SEL_MASK		GENMASK(25, 24)	/* RD:147-149 HW_TRIG_SEL */
#define  TC_SKIP_MASK		GENMASK(23, 16)	/* RD:154-155 HW_TRIG_SKIP */
#define  TC_SW_TRIG_EN		BIT(8)	/* RD:158 */
#define  TC_MASK_DECON		BIT(4)	/* RD:161 HW_TRIG_MASK_DECON */
#define  TC_TIMER_EN		BIT(2)	/* RD:163 HW_SW_TRIG_TIMER_EN */
#define  TC_HW_TRIG_EN		BIT(0)	/* RD:165 */
#define PLL_SLEEP_CON		0x310	/* RD:561 */
#define  PLL_SLEEP_EN_OUTIF0	BIT(0)	/* RD:566 */

/* DSIM0 link block (B0:7307 drmdsim_0 reg "dsi"), offsets from RS */
#define DSIM_MIPI_STATUS	0x18	/* RS:93 */
#define  MS_FRM_PROCESSING	BIT(29)	/* RS:94 */
#define DSIM_CLK_CTRL		0x20	/* RS:118 */
#define  CC_CLOCK_SEL		BIT(26)	/* RS:119, "initialised by LK", DR:2281-2288 */
#define DSIM_CONFIG		0x4c	/* RS:203 */
#define  CF_PLL_SLEEP		BIT(29)	/* RS:205 */
#define  CF_CPRS_EN		BIT(19)	/* RS:214, DSC */
#define  CF_VIDEO_MODE		BIT(18)	/* RS:215 */
#define DSIM_INTSRC		0x50	/* RS:232, write-1-to-clear: never written */
#define DSIM_PKTHDR		0x58	/* RS:287, TX header FIFO port: write only */
#define DSIM_PAYLOAD		0x5c	/* RS:295, TX payload FIFO port: write only */
/* DSIM_RXFIFO 0x60 (RS:298): a read pops the FIFO. Never read. */
#define DSIM_FIFOCTRL		0x68	/* RS:306 */
#define  FC_FULL_PH		BIT(11)	/* RS:310 */
#define  FC_EMPTY_PH		BIT(10)	/* RS:311 */
#define  FC_FULL_PL		BIT(9)	/* RS:312 */
#define  FC_EMPTY_PL		BIT(8)	/* RS:313 */
#define DSIM_CMD_CONFIG		0x80	/* RS:356 */
#define  CMDC_PKT_GO_RDY	BIT(17)	/* RS:357 */
#define  CMDC_PKT_GO_EN		BIT(16)	/* RS:358 */
#define DSIM_CMD_STATUS		0x8c	/* RS:376 */

/* INTSRC error bits (RS:232-262), as r0s-panel-rate.py */
#define INTSRC_ERRORS	(BIT(27) | BIT(23) | BIT(22) | BIT(21) | BIT(20) | \
			 BIT(15) | BIT(14) | BIT(10) | BIT(6) | BIT(2) | \
			 BIT(1) | BIT(0))

/* Register allowlists, checked at compile time */
#define DECON_RD_OK(r)	((r) == DECON_VERSION || (r) == FRAME_COUNT || \
			 (r) == GLOBAL_CON || (r) == TRIG_CON || \
			 (r) == PLL_SLEEP_CON)
#define DECON_WR_OK(r)	((r) == TRIG_CON)
#define DSIM_RD_OK(r)	((r) == DSIM_MIPI_STATUS || (r) == DSIM_CLK_CTRL || \
			 (r) == DSIM_CONFIG || (r) == DSIM_INTSRC || \
			 (r) == DSIM_FIFOCTRL || (r) == DSIM_CMD_CONFIG || \
			 (r) == DSIM_CMD_STATUS)
#define DSIM_WR_OK(r)	((r) == DSIM_PKTHDR || (r) == DSIM_PAYLOAD || \
			 (r) == DSIM_CMD_CONFIG)

#define decon_rd(p, r) ({						\
	BUILD_BUG_ON(!DECON_RD_OK(r));					\
	readl((p)->decon + (r)); })
#define decon_wr(p, r, v) do {						\
	BUILD_BUG_ON(!DECON_WR_OK(r));					\
	writel(v, (p)->decon + (r)); } while (0)
#define dsim_rd(p, r) ({						\
	BUILD_BUG_ON(!DSIM_RD_OK(r));					\
	readl((p)->dsim + (r)); })
#define dsim_wr(p, r, v) do {						\
	BUILD_BUG_ON(!DSIM_WR_OK(r));					\
	writel(v, (p)->dsim + (r)); } while (0)
#define dsim_poll(p, r, val, cond, timeout_us) ({			\
	BUILD_BUG_ON(!DSIM_RD_OK(r));					\
	read_poll_timeout(readl, val, cond, 200, timeout_us, false,	\
			  (p)->dsim + (r)); })

/* Measured on this phone (r0s-panel-rate.py EXPECTED_DECON_VERSION) */
#define EXPECTED_DECON_VERSION	0x07000100
/* MIPI_WR_TIMEOUT with CONFIG_DRM_MCD_COMMON=y (exynos_drm_dsim.h:143), per packet */
#define TX_TIMEOUT_US		300000
/* Frames must stop within 200 ms of masking; then FRM_PROCESSING within 100 ms */
#define STOP_TIMEOUT_MS		200
#define FRM_TIMEOUT_US		100000

/* Level keys, R0:2502-2507; gamma update R0:2671 */
#define KEY1_ON		0x9f, 0xa5, 0xa5
#define KEY2_ON		0xf0, 0x5a, 0x5a
#define KEY2_OFF	0xf0, 0xa5, 0xa5
#define KEY1_OFF	0x9f, 0x5a, 0x5a
#define GAMMA_UPDATE	0xf7, 0x0f

/* Global-parameter pointer for <reg> at offset <ofs> (PC:1069-1099) */
#define GPARA(ofs, reg)	0xb0, ((ofs) >> 8) & 0xff, (ofs) & 0xff, (reg)

#define R0S_MAX_LEVEL	255
#define R0S_DEF_LEVEL	128	/* UI_DEF_BRIGHTNESS, PBH:49 */

/* rainbow_r0_brt_table, normal half (R0:79-130): DCS 0x51 value per level */
static const u16 r0s_wrdisbv[R0S_MAX_LEVEL + 1] = {
	0x0008, 0x000a, 0x000c, 0x000e, 0x0011, 0x0014, 0x0018, 0x001b,
	0x001f, 0x0022, 0x0026, 0x002a, 0x002e, 0x0033, 0x0037, 0x003b,
	0x0040, 0x0044, 0x0049, 0x004e, 0x0053, 0x0057, 0x005c, 0x0061,
	0x0066, 0x006c, 0x0071, 0x0076, 0x007b, 0x0081, 0x0086, 0x008c,
	0x0091, 0x0097, 0x009d, 0x00a2, 0x00a8, 0x00ae, 0x00b4, 0x00ba,
	0x00bf, 0x00c5, 0x00cb, 0x00d2, 0x00d8, 0x00de, 0x00e4, 0x00ea,
	0x00f1, 0x00f7, 0x00fd, 0x0104, 0x010a, 0x0111, 0x0117, 0x011e,
	0x0124, 0x012b, 0x0131, 0x0138, 0x013f, 0x0146, 0x014c, 0x0153,
	0x015a, 0x0161, 0x0168, 0x016f, 0x0176, 0x017d, 0x0184, 0x018b,
	0x0192, 0x0199, 0x01a0, 0x01a7, 0x01af, 0x01b6, 0x01bd, 0x01c4,
	0x01cc, 0x01d3, 0x01db, 0x01e2, 0x01e9, 0x01f1, 0x01f8, 0x0200,
	0x0207, 0x020f, 0x0217, 0x021e, 0x0226, 0x022d, 0x0235, 0x023d,
	0x0245, 0x024c, 0x0254, 0x025c, 0x0264, 0x026c, 0x0274, 0x027b,
	0x0283, 0x028b, 0x0293, 0x029b, 0x02a3, 0x02ab, 0x02b3, 0x02bc,
	0x02c4, 0x02cc, 0x02d4, 0x02dc, 0x02e4, 0x02ed, 0x02f5, 0x02fd,
	0x0305, 0x030e, 0x0316, 0x031e, 0x0327, 0x032f, 0x0337, 0x0340,
	0x0348, 0x0351, 0x0359, 0x0362, 0x036a, 0x0373, 0x037b, 0x0384,
	0x038d, 0x0395, 0x039e, 0x03a6, 0x03af, 0x03b8, 0x03c1, 0x03c9,
	0x03d2, 0x03db, 0x03e4, 0x03ec, 0x03f5, 0x03fe, 0x0407, 0x0410,
	0x0419, 0x0422, 0x042b, 0x0433, 0x043c, 0x0445, 0x044e, 0x0457,
	0x0460, 0x0469, 0x0473, 0x047c, 0x0485, 0x048e, 0x0497, 0x04a0,
	0x04a9, 0x04b2, 0x04bc, 0x04c5, 0x04ce, 0x04d7, 0x04e1, 0x04ea,
	0x04f3, 0x04fc, 0x0506, 0x050f, 0x0518, 0x0522, 0x052b, 0x0535,
	0x053e, 0x0548, 0x0551, 0x055a, 0x0564, 0x056d, 0x0577, 0x0580,
	0x058a, 0x0594, 0x059d, 0x05a7, 0x05b0, 0x05ba, 0x05c4, 0x05cd,
	0x05d7, 0x05e0, 0x05ea, 0x05f4, 0x05fe, 0x0607, 0x0611, 0x061b,
	0x0625, 0x062e, 0x0638, 0x0642, 0x064c, 0x0656, 0x0660, 0x0669,
	0x0673, 0x067d, 0x0687, 0x0691, 0x069b, 0x06a5, 0x06af, 0x06b9,
	0x06c3, 0x06cd, 0x06d7, 0x06e1, 0x06eb, 0x06f5, 0x06ff, 0x0709,
	0x0713, 0x071d, 0x0727, 0x0732, 0x073c, 0x0746, 0x0750, 0x075a,
	0x0764, 0x076f, 0x0779, 0x0783, 0x078d, 0x0798, 0x07a2, 0x07ac,
	0x07b7, 0x07c1, 0x07cb, 0x07d6, 0x07e0, 0x07ea, 0x07f5, 0x07ff,
};

static bool set_60hz = true;
module_param(set_60hz, bool, 0444);
MODULE_PARM_DESC(set_60hz, "Switch the panel from 120HS to 60NS at probe (default: yes)");

static int initial_brightness = -1;
module_param(initial_brightness, int, 0444);
MODULE_PARM_DESC(initial_brightness,
		 "Level 0-255 sent at probe; -1 (default) sends none and reports 128 until the first write");

static bool smooth_dimming = true;
module_param(smooth_dimming, bool, 0644);
MODULE_PARM_DESC(smooth_dimming,
		 "Let the panel fade between levels over 15 frames (stock behaviour, default: yes)");

#define R0S_PKT_MAX	34

struct r0s_pkt {
	const char *what;
	u8 len;
	u8 data[R0S_PKT_MAX];
};

#define PKT(w, ...) { .what = (w), .len = sizeof((u8[]){ __VA_ARGS__ }), .data = { __VA_ARGS__ } }

struct r0s_bl {
	struct device *dev;
	void __iomem *decon;
	void __iomem *dsim;
	struct mutex lock;	/* serialises every command send */
	bool pkt_go;		/* DSIM_CMD_CONFIG.PKT_GO_EN as found */
	bool off;		/* display off sent; trigger masked by us */
	int sent;		/* level last sent, -1 unknown */
};

/* ------------------------------------------------------------------------ */
/* Command path                                                              */
/* ------------------------------------------------------------------------ */

static int r0s_preflight(struct r0s_bl *p, bool expect_masked)
{
	u32 v, tc, cf;

	v = decon_rd(p, DECON_VERSION);
	if (v != EXPECTED_DECON_VERSION) {
		dev_err(p->dev, "DECON_VERSION %#010x, expected %#010x\n",
			v, EXPECTED_DECON_VERSION);
		return -ENODEV;
	}
	v = decon_rd(p, GLOBAL_CON);
	if (!(v & GC_CMD_MODE) || (v & GC_EN) != GC_EN) {
		dev_err(p->dev, "GLOBAL_CON %#010x: DECON not enabled in command mode\n", v);
		return -ENODEV;
	}
	/*
	 * Stock: op_mode 1, trig_mode 0 (hw), te_from 0 (B0:7352-7355); frames
	 * start on the panel's TE. Anything else: not the state this knows.
	 */
	tc = decon_rd(p, TRIG_CON);
	if (!(tc & TC_HW_TRIG_EN) ||
	    tc & (TC_SW_TRIG_EN | TC_TIMER_EN | TC_SEL_MASK | TC_SKIP_MASK)) {
		dev_err(p->dev, "TRIG_CON %#010x: not plain TE (DDI0) hardware trigger\n", tc);
		return -ENODEV;
	}
	if (!!(tc & TC_MASK_DECON) != expect_masked) {
		dev_err(p->dev, "TRIG_CON %#010x: trigger %smasked, expected %smasked\n",
			tc, tc & TC_MASK_DECON ? "" : "not ", expect_masked ? "" : "not ");
		return -EBUSY;
	}
	/* The vendor masks PLL sleep before every command (DS:1966-1969); not handled */
	if (decon_rd(p, PLL_SLEEP_CON) & PLL_SLEEP_EN_OUTIF0) {
		dev_err(p->dev, "DECON PLL sleep enabled\n");
		return -ENODEV;
	}
	v = dsim_rd(p, DSIM_CLK_CTRL);
	if (!(v & CC_CLOCK_SEL)) {
		dev_err(p->dev, "DSIM_CLK_CTRL %#010x: link clock not selected\n", v);
		return -ENODEV;
	}
	cf = dsim_rd(p, DSIM_CONFIG);
	if (cf & (CF_VIDEO_MODE | CF_PLL_SLEEP) || !(cf & CF_CPRS_EN)) {
		dev_err(p->dev, "DSIM_CONFIG %#010x: expected command mode, DSC on, no PLL sleep\n", cf);
		return -ENODEV;
	}
	v = dsim_rd(p, DSIM_FIFOCTRL);
	if ((v & (FC_EMPTY_PH | FC_EMPTY_PL)) != (FC_EMPTY_PH | FC_EMPTY_PL)) {
		dev_err(p->dev, "DSIM_FIFOCTRL %#010x: TX FIFOs not empty (someone else is sending)\n", v);
		return -EBUSY;
	}
	p->pkt_go = dsim_rd(p, DSIM_CMD_CONFIG) & CMDC_PKT_GO_EN;
	return 0;
}

static void r0s_trigger_unmask(struct r0s_bl *p)
{
	/* DC:2266-2274, decon_reg_update_req_and_unmask() DC:2285-2291 */
	decon_wr(p, TRIG_CON, decon_rd(p, TRIG_CON) & ~TC_MASK_DECON);
}

/*
 * Mask DECON's hardware trigger, as the vendor keeps it masked between
 * commits (decon_reg_set_trigger() DC:2255-2275; applied right after frame
 * start in decon_reg_wait_update_done_and_mask() DC:2309-2319, so it takes
 * effect without a shadow update), and wait for frames to stop. The panel
 * shows its own frame memory meanwhile. On failure the trigger is unmasked.
 */
static int r0s_trigger_mask(struct r0s_bl *p)
{
	ktime_t deadline;
	u32 last, cur, v;
	int same = 0, ret;

	decon_wr(p, TRIG_CON, decon_rd(p, TRIG_CON) | TC_MASK_DECON);

	/* FRAME_COUNT unchanged over 3 x 10 ms (more than a frame at 120 Hz) */
	deadline = ktime_add_ms(ktime_get(), STOP_TIMEOUT_MS);
	last = decon_rd(p, FRAME_COUNT);
	while (same < 3) {
		if (ktime_after(ktime_get(), deadline)) {
			dev_err(p->dev, "FRAME_COUNT still moving %d ms after masking the trigger\n",
				STOP_TIMEOUT_MS);
			ret = -ETIMEDOUT;
			goto err;
		}
		usleep_range(10000, 11000);
		cur = decon_rd(p, FRAME_COUNT);
		same = cur == last ? same + 1 : 0;
		last = cur;
	}
	ret = dsim_poll(p, DSIM_MIPI_STATUS, v, !(v & MS_FRM_PROCESSING), FRM_TIMEOUT_US);
	if (ret) {
		dev_err(p->dev, "DSIM_MIPI_STATUS.FRM_PROCESSING did not clear\n");
		goto err;
	}
	return 0;
err:
	r0s_trigger_unmask(p);
	return ret;
}

static int r0s_send_packet(struct r0s_bl *p, const struct r0s_pkt *pkt)
{
	unsigned int i, j;
	u32 hdr, w, v;
	int ret;

	/* Room in both FIFOs (dsim_check_ph_threshold/pl_threshold DS:1708-1744) */
	ret = dsim_poll(p, DSIM_FIFOCTRL, v, !(v & (FC_FULL_PH | FC_FULL_PL)), TX_TIMEOUT_US);
	if (ret) {
		dev_err(p->dev, "%s: TX FIFO full\n", pkt->what);
		return ret;
	}

	if (pkt->len == 1) {
		hdr = MIPI_DSI_DCS_SHORT_WRITE | pkt->data[0] << 8;
	} else {
		/* Payload before header, 32-bit little-endian words (DS:1631-1680, 2037-2039) */
		for (i = 0; i < pkt->len; i += 4) {
			w = 0;
			for (j = 0; j < 4 && i + j < pkt->len; j++)
				w |= (u32)pkt->data[i + j] << (8 * j);
			dsim_wr(p, DSIM_PAYLOAD, w);
		}
		/* Data id | word count lo | word count hi (DR:2290-2296) */
		hdr = MIPI_DSI_DCS_LONG_WRITE | (pkt->len & 0xff) << 8;
	}
	/*
	 * Bits 31:25 zero and BTA (bit 24) off. The vendor read-modify-writes
	 * this FIFO port (DR:2290-2296); gs-dsim-cmd writes it plainly, on the
	 * same DSIM layout, and so does this.
	 */
	dsim_wr(p, DSIM_PKTHDR, hdr);
	/* dsim_reg_set_packetgo_ready() DR:1277-1281, per packet with burst-cmd (DS:2050-2051) */
	if (p->pkt_go)
		dsim_wr(p, DSIM_CMD_CONFIG, dsim_rd(p, DSIM_CMD_CONFIG) | CMDC_PKT_GO_RDY);

	/* Until the packet has left (dsim_wait_fifo_empty() DS:1130-1150) */
	ret = dsim_poll(p, DSIM_FIFOCTRL, v,
			(v & (FC_EMPTY_PH | FC_EMPTY_PL)) == (FC_EMPTY_PH | FC_EMPTY_PL),
			TX_TIMEOUT_US);
	if (ret)
		dev_err(p->dev, "%s: TX FIFOs did not drain\n", pkt->what);
	return ret;
}

static int r0s_send_seq(struct r0s_bl *p, const struct r0s_pkt *seq, unsigned int n)
{
	u32 err0 = dsim_rd(p, DSIM_INTSRC), new;
	unsigned int i;
	int ret;

	for (i = 0; i < n; i++) {
		dev_dbg(p->dev, "send %s (%u bytes, %*ph)\n", seq[i].what, seq[i].len,
			seq[i].len, seq[i].data);
		ret = r0s_send_packet(p, &seq[i]);
		if (ret)
			return ret;
		new = dsim_rd(p, DSIM_INTSRC) & ~err0 & INTSRC_ERRORS;
		if (new) {
			dev_err(p->dev, "DSIM_INTSRC error bits %#010x after %s (CMD_STATUS %#010x)\n",
				new, seq[i].what, dsim_rd(p, DSIM_CMD_STATUS));
			return -EIO;
		}
	}
	return 0;
}

/* ------------------------------------------------------------------------ */
/* Panel sequences                                                           */
/* ------------------------------------------------------------------------ */

/*
 * display-mode-seq (R0:4035-4052) between 120HS and 60NS: keys,
 * set-fps-param-seq (R0:4006-4029), gamma update, keys off. As
 * r0s-panel-rate.py, which documents why set-bl-2-param-seq is left out.
 * OSC F2 (R0:3264-3266, table R0:703/705), FPS 60 (R0:3252-3254, R0:712/714),
 * TE frame select B9 (R0:2532-2537, 2826-2831, tables R0:769/771, 786/788,
 * 803/805, 820/822), VFP F2 @0x11/0x08 (R0:3268-3273, R0:721/723),
 * AOR 98 @0x6B/0x8B (R0:3278-3292, R0:729-747).
 */
#define AOR_60NS_120HS							\
	0x09, 0x40, 0x09, 0x40, 0x09, 0x40, 0x09, 0x40, 0x09, 0x40,	\
	0x09, 0x40, 0x09, 0x40, 0x09, 0x40, 0x09, 0x40, 0x09, 0x40,	\
	0x09, 0x40, 0x08, 0x54, 0x08, 0x54, 0x01, 0x7a, 0x01, 0x7a,	\
	0x01, 0x7a

#define TE_FRAME_SEL(sel, t0, t1)					\
	0xb9, 0x61, 0x00, (sel), 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,	\
	0x00, 0x00, 0x00, (t0), (t1), 0x00, 0x00, 0x00, 0x00, 0x00, 0x10

static const struct r0s_pkt r0s_seq_60ns[] = {
	PKT("level 1 key on", KEY1_ON),
	PKT("level 2 key on", KEY2_ON),
	PKT("OSC", 0xf2, 0x01),
	PKT("FPS", 0x60, 0x18),
	PKT("TE frame select", TE_FRAME_SEL(0x03, 0x02, 0x3f)),
	PKT("gpara VFP", GPARA(0x11, 0xf2)),
	PKT("VFP", 0xf2, 0x00, 0x0c),
	PKT("gpara AOR", GPARA(0x6b, 0x98)),
	PKT("AOR", 0x98, AOR_60NS_120HS),
	PKT("gamma update", GAMMA_UPDATE),
	PKT("level 2 key off", KEY2_OFF),
	PKT("level 1 key off", KEY1_OFF),
};

static const struct r0s_pkt r0s_seq_120hs[] = {
	PKT("level 1 key on", KEY1_ON),
	PKT("level 2 key on", KEY2_ON),
	PKT("OSC", 0xf2, 0x01),
	PKT("FPS", 0x60, 0x00),
	PKT("TE frame select", TE_FRAME_SEL(0x01, 0x04, 0x7e)),
	PKT("gpara VFP", GPARA(0x08, 0xf2)),
	PKT("VFP", 0xf2, 0x00, 0x0c),
	PKT("gpara AOR", GPARA(0x8b, 0x98)),
	PKT("AOR", 0x98, AOR_60NS_120HS),
	PKT("gamma update", GAMMA_UPDATE),
	PKT("level 2 key off", KEY2_OFF),
	PKT("level 1 key off", KEY1_OFF),
};

/* MIPI DCS set_display_off / set_display_on (R0:2510-2511), short writes */
static const struct r0s_pkt r0s_display_off = PKT("display off", MIPI_DCS_SET_DISPLAY_OFF);
static const struct r0s_pkt r0s_display_on = PKT("display on", MIPI_DCS_SET_DISPLAY_ON);

/* set-bl-seq at 60NS, normal brightness: see the top of this file */
static int r0s_send_level(struct r0s_bl *p, unsigned int level)
{
	u16 v = r0s_wrdisbv[level];
	u8 frames = smooth_dimming ? 0x0f : 0x00;	/* 60NS: R0:589 / R0:599 */
	u8 trans = smooth_dimming ? 0x28 : 0x20;	/* 60NS: R0:605, 616 / R0:610, 621 */
	struct r0s_pkt seq[] = {
		PKT("level 1 key on", KEY1_ON),
		PKT("level 2 key on", KEY2_ON),
		PKT("gpara smooth dimming", GPARA(0x0e, 0x94)),
		PKT("smooth dimming", 0x94, frames),
		PKT("dimming transition", MIPI_DCS_WRITE_CONTROL_DISPLAY, trans),
		PKT("gpara dimming transition 2", GPARA(0x0d, 0x94)),
		PKT("dimming transition 2", 0x94, trans),
		PKT("brightness", MIPI_DCS_SET_DISPLAY_BRIGHTNESS, v >> 8, v & 0xff),
		PKT("gamma update", GAMMA_UPDATE),
		PKT("level 2 key off", KEY2_OFF),
		PKT("level 1 key off", KEY1_OFF),
	};
	int ret;

	ret = r0s_send_seq(p, seq, ARRAY_SIZE(seq));
	p->sent = ret ? -1 : level;
	return ret;
}

/* ------------------------------------------------------------------------ */
/* Operations; all with p->lock held                                         */
/* ------------------------------------------------------------------------ */

static int r0s_set_level(struct r0s_bl *p, unsigned int level)
{
	int ret;

	ret = r0s_preflight(p, false);
	if (ret)
		return ret;
	ret = r0s_trigger_mask(p);
	if (ret)
		return ret;
	ret = r0s_send_level(p, level);
	r0s_trigger_unmask(p);
	if (!ret)
		dev_dbg(p->dev, "level %u (0x51 %#06x)\n", level, r0s_wrdisbv[level]);
	return ret;
}

/* Mask the trigger (no more frames), then display off. The trigger stays masked. */
static int r0s_panel_off(struct r0s_bl *p)
{
	int ret;

	ret = r0s_preflight(p, false);
	if (ret)
		return ret;
	ret = r0s_trigger_mask(p);
	if (ret)
		return ret;
	ret = r0s_send_seq(p, &r0s_display_off, 1);
	if (ret) {
		r0s_trigger_unmask(p);
		return ret;
	}
	p->off = true;
	dev_info(p->dev, "panel off, DECON trigger masked\n");
	return 0;
}

/* The level if it changed, display on, then unmask: always, even on error. */
static int r0s_panel_on(struct r0s_bl *p, int level)
{
	int ret;

	/* Masked as panel_off left it; after a failed "on", masked again here */
	if (!(decon_rd(p, TRIG_CON) & TC_MASK_DECON)) {
		ret = r0s_preflight(p, false);
		if (ret)
			return ret;
		ret = r0s_trigger_mask(p);
		if (ret)
			return ret;
	} else {
		ret = r0s_preflight(p, true);
		if (ret)
			return ret;
	}

	if (level >= 0 && level != p->sent) {
		ret = r0s_send_level(p, level);
		if (ret)
			dev_warn(p->dev, "level %d not set before display on\n", level);
	}
	ret = r0s_send_seq(p, &r0s_display_on, 1);
	r0s_trigger_unmask(p);
	if (ret)
		return ret;
	p->off = false;
	dev_info(p->dev, "panel on, DECON trigger unmasked\n");
	return 0;
}

static unsigned int r0s_measure_fps(struct r0s_bl *p, unsigned int ms)
{
	ktime_t t0, t1;
	u32 f0, f1;
	s64 us;

	f0 = decon_rd(p, FRAME_COUNT);
	t0 = ktime_get();
	msleep(ms);
	f1 = decon_rd(p, FRAME_COUNT);
	t1 = ktime_get();
	us = ktime_us_delta(t1, t0);
	return us > 0 ? DIV_ROUND_CLOSEST_ULL((u64)(u32)(f1 - f0) * USEC_PER_SEC, us) : 0;
}

static bool r0s_near(unsigned int fps, unsigned int hz)
{
	return abs((int)fps - (int)hz) * 10 <= hz;
}

static int r0s_send_rate(struct r0s_bl *p, bool to_60)
{
	int ret;

	ret = r0s_preflight(p, false);
	if (ret)
		return ret;
	ret = r0s_trigger_mask(p);
	if (ret)
		return ret;
	if (to_60)
		ret = r0s_send_seq(p, r0s_seq_60ns, ARRAY_SIZE(r0s_seq_60ns));
	else
		ret = r0s_send_seq(p, r0s_seq_120hs, ARRAY_SIZE(r0s_seq_120hs));
	/*
	 * The vendor waits one frame after a rate change (R0:4046,
	 * get_s6e3fac_wait_1_frame_after_changing_refresh_rate() SF:2245);
	 * two frames of the old rate here, as the tool.
	 */
	if (!ret)
		msleep(to_60 ? 17 : 34);
	r0s_trigger_unmask(p);
	return ret;
}

/* 120HS -> 60NS with the measurement and rollback of r0s-panel-rate.py set60 */
static void r0s_set_60hz(struct r0s_bl *p)
{
	unsigned int fps;
	int ret;

	fps = r0s_measure_fps(p, 500);
	if (r0s_near(fps, 60)) {
		dev_info(p->dev, "panel at %u frames/s already; rate left alone\n", fps);
		return;
	}
	if (!r0s_near(fps, 120)) {
		dev_warn(p->dev, "panel at %u frames/s, neither 60 nor 120; rate left alone\n", fps);
		return;
	}
	ret = r0s_send_rate(p, true);
	if (ret) {
		dev_err(p->dev, "60NS sequence failed (%d)\n", ret);
		return;
	}
	fps = r0s_measure_fps(p, 1000);
	if (r0s_near(fps, 60)) {
		dev_info(p->dev, "panel switched to 60NS (%u frames/s)\n", fps);
		return;
	}
	dev_err(p->dev, "after 60NS: %u frames/s; rolling back to 120HS\n", fps);
	ret = r0s_send_rate(p, false);
	fps = r0s_measure_fps(p, 1000);
	dev_err(p->dev, "after rollback (%d): %u frames/s\n", ret, fps);
}

/* ------------------------------------------------------------------------ */
/* Backlight                                                                 */
/* ------------------------------------------------------------------------ */

static int r0s_bl_update_status(struct backlight_device *bd)
{
	struct r0s_bl *p = bl_get_data(bd);
	int level = clamp(bd->props.brightness, 0, R0S_MAX_LEVEL);

	guard(mutex)(&p->lock);

	if (backlight_is_blank(bd)) {
		/* The level is kept in props and sent with the next "on" */
		return p->off ? 0 : r0s_panel_off(p);
	}
	if (p->off)
		return r0s_panel_on(p, level);
	if (level == p->sent)
		return 0;
	return r0s_set_level(p, level);
}

static int r0s_bl_get_brightness(struct backlight_device *bd)
{
	struct r0s_bl *p = bl_get_data(bd);

	guard(mutex)(&p->lock);
	return p->sent >= 0 ? p->sent : bd->props.brightness;
}

static const struct backlight_ops r0s_bl_ops = {
	.update_status = r0s_bl_update_status,
	.get_brightness = r0s_bl_get_brightness,
};

/* On unbind: never leave the panel dark with nothing left to light it */
static void r0s_bl_restore(void *data)
{
	struct r0s_bl *p = data;

	guard(mutex)(&p->lock);
	if (p->off && r0s_panel_on(p, -1))
		dev_err(p->dev, "could not turn the panel back on\n");
}

static int r0s_bl_probe(struct platform_device *pdev)
{
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = R0S_MAX_LEVEL,
		.brightness = R0S_DEF_LEVEL,
		.power = BACKLIGHT_POWER_ON,
		.scale = BACKLIGHT_SCALE_LINEAR,	/* the 0x51 values are about 4.1 per nit */
	};
	struct device *dev = &pdev->dev;
	struct backlight_device *bd;
	struct r0s_bl *p;
	int ret;

	p = devm_kzalloc(dev, sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->dev = dev;
	p->sent = -1;
	ret = devm_mutex_init(dev, &p->lock);
	if (ret)
		return ret;

	/* Claims both ranges: a second driver, or /proc/iomem-aware tools, keep off */
	p->decon = devm_platform_ioremap_resource_byname(pdev, "decon");
	if (IS_ERR(p->decon))
		return PTR_ERR(p->decon);
	p->dsim = devm_platform_ioremap_resource_byname(pdev, "dsim");
	if (IS_ERR(p->dsim))
		return PTR_ERR(p->dsim);

	scoped_guard(mutex, &p->lock) {
		ret = r0s_preflight(p, false);
		if (ret)
			return dev_err_probe(dev, ret, "display not in the expected bootloader state\n");
		dev_info(dev, "DECON0 command mode, TE trigger, DSC on, packet-go %d\n", p->pkt_go);
		if (set_60hz)
			r0s_set_60hz(p);
	}

	ret = devm_add_action_or_reset(dev, r0s_bl_restore, p);
	if (ret)
		return ret;

	if (initial_brightness >= 0)
		props.brightness = min(initial_brightness, R0S_MAX_LEVEL);
	bd = devm_backlight_device_register(dev, "s6e3fac-r0s", dev, p, &r0s_bl_ops, &props);
	if (IS_ERR(bd))
		return dev_err_probe(dev, PTR_ERR(bd), "backlight registration failed\n");
	platform_set_drvdata(pdev, bd);

	if (initial_brightness >= 0) {
		ret = backlight_update_status(bd);
		if (ret)
			dev_warn(dev, "initial level %d not set (%d)\n", props.brightness, ret);
	}
	return 0;
}

static const struct of_device_id r0s_bl_of_match[] = {
	{ .compatible = "samsung,r0s-s6e3fac-backlight" },
	{ }
};
MODULE_DEVICE_TABLE(of, r0s_bl_of_match);

static struct platform_driver r0s_bl_driver = {
	.probe = r0s_bl_probe,
	.driver = {
		.name = "s6e3fac-r0s-bl",
		.of_match_table = r0s_bl_of_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
};
module_platform_driver(r0s_bl_driver);

MODULE_DESCRIPTION("Galaxy S22 S6E3FAC panel brightness on the bootloader's display");
MODULE_LICENSE("GPL");
