// SPDX-License-Identifier: GPL-2.0-only
/*
 * Receive side of the Samsung MIPI DC-PHY on Google's gs201 (Tensor G2)
 *
 * The camera receiver block has one combined D-PHY/C-PHY slave per CSIS
 * link: links 0 and 1 have four data lanes, links 2-7 two each. An even
 * two-lane slave (2, 4, 6) and the odd one after it combine into one
 * four-lane receiver for the even link: the even slave's clock lane and
 * two data lanes, then the odd slave's two data lanes, which come first in
 * its window; the odd slave's clock lane is unused. A shared bias block
 * sits at offset 0x1000 of the PHY region, and one PMU isolation bit
 * covers all of them.
 *
 * Each slave also has a reset bit in the camera block's system registers
 * (Google's GPL DT: "samsung,reset-sysreg", bit = slave). Its lane
 * registers must not be accessed while it is held in reset, so the bits
 * are released before the lanes are programmed and set again after they
 * are turned off.
 *
 * Per-lane register layout (0x100 per lane, from Google's GPL
 * phy-exynos-mipi.c settings for DC-PHY version 0x0504):
 *   0x00 GNR_CON0 (bit 0: lane enable)  0x04 GNR_CON1
 *   0x08-0x24 ANA_CON0-7
 *   0x30 TIME_CON0 (7:0 settle count, 8: settle clock select)
 *   0x34 TIME_CON1  0x40 DESKEW_CON0 (bit 0: skew calibration)
 *   0x50 DESKEW_CON4
 * A link's clock lane comes first and its data lanes follow, except on the
 * odd two-lane links (3, 5, 7), where the two data lanes come first and the
 * clock lane is third.
 *
 * The receive settings the phone's own camera software uses aren't public
 * (Google's GPL driver has D-PHY values with different analog words, and
 * no C-PHY ones): the analog words of the bias block and of each lane, and
 * the HS settle count and skew delay, which depend on the lane rate (D-PHY)
 * or symbol rate (C-PHY) through a table. They come from a data file
 * the user generates from their own phone's software (tools/extract-camera-
 * data in the Omarchy Mobile project), named by the firmware-name property and
 * loaded when a link first powers on. Without the file no link powers on.
 *
 * zumapro (Tensor G4) has nine slaves for twelve CSIS links, all with the
 * clock lane first and up to four data lanes (three C-PHY trios) after it;
 * three are a clock lane only, which links 4, 6 and 9 enable next to their
 * own in four-lane D-PHY mode. The shared bias block, the PMU isolation word
 * and the data file are as on gs201; the reset bits are one per slave (the
 * layout from the camera HAL's register table and Google's GPL zuma DT).
 * Only the four-lane links are described; the two-lane and single-trio
 * splits (links 3, 5, 7, 8, 10, 11) and link 9 are not.
 *
 * C-PHY (Google's GPL code leaves it unimplemented): a consumer selects it
 * with phy_set_mode_ext(PHY_MODE_MIPI_DPHY, PHY_TYPE_CPHY), and the lanes
 * of phy_configure() are then trios and hs_clk_rate the symbol rate. Each
 * trio uses one data lane block; there is no clock lane.
 *
 * Exynos 2200 (Galaxy S22) has the same DC-PHY ("M0S4S4S4S4S4S4_S22" in
 * the stock device tree): a bias block at 0x1000 of the PHY region and
 * one slave per CSIS link, the clock lane first and four data lanes after
 * it, 0x100 apart. What differs, from Samsung's GPL kernel for the phone
 * (drivers/phy/samsung/phy-exynos-mipi.c and
 * drivers/media/platform/exynos/camera/csi/is-hw-phy.c):
 *  - no common isolation word: each slave has a PMU power-gating word
 *    (stock "power-gating" property, 0xa88 + 4 * slave), switched by
 *    __set_phy_power_gating(): on clears SCALL (bit 1) and waits for its
 *    feedback (bit 3) to clear, clears SCPRE (bit 0) and waits for bit 2,
 *    then clears ISO_EN (bit 4); off sets ISO_EN, then SCALL and SCPRE,
 *    each with its feedback. The vendor probe gates every slave off.
 *  - the lanes are programmed with the slave held in reset, and the reset
 *    (stock "samsung,reset-sysreg" 0x17020500, one bit per slave) is
 *    released last (csi_hw_s_phy_set(): phy_reset(), set_phy_cfg_dcphy(),
 *    then phy_configure(), which releases it).
 *  - the settings are the stock device tree's dphy_setfile, as a table of
 *    { addr, start bit, width, value, index, max lane } entries given here
 *    in the device tree (samsung,dphy-setfile-comm and -lane): "comm"
 *    entries with index 5 go to the bias block, the others to the clock
 *    lane; "lane" entries to each data lane that is below max lane, with
 *    the value fixed (index 0) or computed for the lane rate: 1 the HS
 *    settle count, 2 the settle clock select, 3 skew calibration enable,
 *    4 the skew delay select (set_common_setfile(), set_lane_setfile(),
 *    get_settle_clk_sel(), get_skew_delay_sel(), get_skew_cal(); the index
 *    names IDX_* from exynos_is_dt.h). The settle count comes from the
 *    vendor's D-PHY settle table for this process,
 *    include/is-hw-settle-4nm-lpe.h is_csi_settle_table, looked up as in
 *    is_hw_find_settle() (the rate rounded up to 10 Mbps).
 *  - C-PHY (the stock module nodes with use_cphy, e.g. the ultrawide's
 *    S5K2LA on slave 1) takes a setfile of its own per sensor, in the same
 *    format (stock cphy_2la_setfile, cphy_gn3_setfile): given here per link
 *    in a "link@N" child node (samsung,cphy-setfile-comm and -lane). The
 *    vendor programs it with the same set_phy_cfg_dcphy() as D-PHY, with
 *    PPI type 0xC (csi_hw_s_phy_set()): the clock lane is left alone (only
 *    the trios' GNR_CON0 are cleared for the analog reset; the C-PHY
 *    "comm" entries are all bias-block words), one data lane block per
 *    trio from the slave's first data lane (regs_lane = regs + 0x100), the
 *    settle count from the vendor's C-PHY table (is_csi_settle_table_cphy:
 *    8 below 1000 Msps, 7 from there to 6000), the settle clock select 0
 *    from 500 Msps (CPHY_REF_SPEED) and no skew delay
 *    (get_skew_delay_sel() returns 0 for C-PHY). Only the three combo
 *    lanes of a slave can be trios; the D-PHY-only slave (reset bit 4)
 *    takes no C-PHY. The register clear at power-on (below) does not
 *    depend on the mode in the vendor's code: the slave's type picks it.
 *  - right after the power gating is lifted, and before the setfile, every
 *    register of the slave (and of the bias block, for the first slave on)
 *    is written to zero, as the vendor's __set_phy_state() does on
 *    production silicon: the setfile only updates fields, and what the
 *    other registers hold after power gating is not defined.
 *
 * Data file layout (little endian, our own format):
 *   header   { __le32 magic "ODPH"; __le16 version (1); __le16 num_sections;
 *              __le32 reserved; }
 *   per section:
 *     { u8 type (0 D-PHY, 1 C-PHY); u8 num_cols; __le16 num_ops;
 *       __le16 num_rates; __le16 reserved; __le32 min_rate; __le32 max_rate; }
 *     num_ops   x { u8 block; u8 op; __le16 offset; __le32 value; __le32 mask; }
 *     num_rates x { __le32 min_rate; __le32 value[num_cols]; }
 * Rates are in Mbps per lane (D-PHY) or Msps per trio (C-PHY). Operations
 * run in order, grouped by block: the bias block (0), the clock lane (2,
 * D-PHY only), then each data lane or trio (1) in turn. op 0 writes value,
 * op 1 sets the bits of mask to value, op 2 sets the bits of mask to column
 * "value" of the rate table. Rate table rows ascend from min_rate; the last
 * one at or below the link's rate applies, and a rate outside
 * min_rate..max_rate is refused.
 */

#include <linux/bitfield.h>
#include <linux/debugfs.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/phy/phy-mipi-dphy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/soc/samsung/exynos-pmu.h>

#include <dt-bindings/phy/phy.h>
#include <linux/clk.h>

#define DCPHY_MAX_LINKS		12

#define DCPHY_BIAS_BASE		0x1000
#define DCPHY_M_BIAS_CON0	0x00
#define DCPHY_M_BIAS_CON1	0x04
#define DCPHY_M_BIAS_CON2	0x08
#define DCPHY_M_BIAS_CON3	0x0c
#define DCPHY_M_BIAS_CON4	0x10

#define DCPHY_LANE_STRIDE	0x100
#define DCPHY_GNR_CON0		0x00
#define DCPHY_TIME_CON0		0x30
#define DCPHY_TIME_SETTLE	GENMASK(7, 0)
/* C-PHY: up to three trios on a four-lane slave, two on a two-lane one */
#define DCPHY_CPHY_MAX_TRIOS	3

/* The data file (see the top of this file) */
#define DCPHY_FW_MAGIC		0x4850444f	/* "ODPH" */
#define DCPHY_FW_VERSION	1
#define DCPHY_FW_MAX_OPS	64
#define DCPHY_FW_MAX_RATES	256
#define DCPHY_FW_MAX_COLS	8

enum {
	DCPHY_MODE_DPHY,
	DCPHY_MODE_CPHY,
	DCPHY_NUM_MODES,
};

enum {
	DCPHY_BLOCK_BIAS,
	DCPHY_BLOCK_LANE,
	DCPHY_BLOCK_CLOCK,
};

enum {
	DCPHY_OP_WRITE,
	DCPHY_OP_UPDATE,
	DCPHY_OP_RATE,
};

struct gs201_dcphy_fw_header {
	__le32 magic;
	__le16 version;
	__le16 num_sections;
	__le32 reserved;
} __packed;

struct gs201_dcphy_fw_section {
	u8 type;
	u8 num_cols;
	__le16 num_ops;
	__le16 num_rates;
	__le16 reserved;
	__le32 min_rate;
	__le32 max_rate;
} __packed;

struct gs201_dcphy_fw_op {
	u8 block;
	u8 op;
	__le16 offset;
	__le32 value;
	__le32 mask;
} __packed;

struct gs201_dcphy_op {
	u8 block;
	u8 op;
	u16 offset;
	u32 value;
	u32 mask;
};

/* One mode's settings: operations and a rate table of num_cols columns */
struct gs201_dcphy_settings {
	struct gs201_dcphy_op *ops;
	unsigned int num_ops;
	u32 *rates;		/* num_rates rows of 1 + num_cols words */
	unsigned int num_rates;
	unsigned int num_cols;
	u32 min_rate;
	u32 max_rate;
};

/* PMU PHY_CTRL: bit 0 set = isolation bypassed (PHY usable) */
#define DCPHY_PMU_ISO_BYPASS	BIT(0)

/*
 * Exynos 2200: a slave's PMU power-gating word (vendor phy-exynos-mipi.c
 * EXYNOS_MIPI_PHY_PG_*)
 */
#define DCPHY_PG_SCPRE		BIT(0)
#define DCPHY_PG_SCALL		BIT(1)
#define DCPHY_PG_SCPRE_FB	BIT(2)
#define DCPHY_PG_SCALL_FB	BIT(3)
#define DCPHY_PG_ISO_EN		BIT(4)

/* Exynos 2200: the stock setfile's value indexes (exynos_is_dt.h IDX_*) */
enum {
	DCPHY_SF_FIX,		/* IDX_FIX_VAL */
	DCPHY_SF_SETTLE,	/* IDX_STL_VAL */
	DCPHY_SF_SETTLE_CLK,	/* IDX_STL_CLK */
	DCPHY_SF_SKEW_CAL,	/* IDX_SKW_CAL */
	DCPHY_SF_SKEW_DLY,	/* IDX_SKW_DLY */
	DCPHY_SF_BIAS,		/* IDX_BIA_VAL */
	DCPHY_SF_NUM,
};

#define DCPHY_SF_MAX		32

struct gs201_dcphy_sf {
	u32 addr;
	u32 start;
	u32 width;
	u32 val;
	u32 index;
	u32 max_lane;
};

struct gs201_dcphy;

struct gs201_dcphy_link {
	struct gs201_dcphy *dcphy;
	struct phy *phy;
	unsigned int index;
	u32 offset;		/* of the link's first lane in the PHY region */
	unsigned int max_lanes;
	bool data_first;	/* odd two-lane links: data, data, clock */
	bool can_pair;		/* even two-lane link: takes the next one's lanes */
	u32 partner_clk;	/* zumapro: a clock-only slave enabled with this one */
	u32 reset_bits;		/* the slaves' reset bits */
	bool cphy;		/* selected by the consumer with phy_set_mode_ext() */
	u32 settle;		/* TIME_CON0 settle count as last powered on */
	unsigned int lanes;	/* data lanes, or trios in C-PHY mode */
	unsigned long long rate;	/* per lane, bits/s */
	bool paired;		/* powered with the next link's data lanes */
	bool claimed;		/* data lanes in use by the link before */
	bool powered;
	u32 pg_offset;		/* Exynos 2200: PMU power-gating word */
	bool dphy_only;		/* Exynos 2200: D-PHY-only slave */
	/* Exynos 2200: the link's C-PHY setfile, from its link@N node */
	struct gs201_dcphy_sf *cphy_comm;
	unsigned int cphy_num_comm;
	struct gs201_dcphy_sf *cphy_lane;
	unsigned int cphy_num_lane;
};

struct gs201_dcphy {
	struct device *dev;
	void __iomem *base;
	struct regmap *pmu;
	u32 iso_offset;
	struct regmap *sysreg;	/* optional: per-slave reset bits */
	u32 reset_offset;
	struct mutex lock;	/* isolation refcount, the settings */
	unsigned int active;
	const char *fw_name;
	bool loaded;
	struct gs201_dcphy_settings settings[DCPHY_NUM_MODES];
	const struct gs201_dcphy_soc *soc;
	/* Exynos 2200: the stock setfile, from the device tree */
	struct gs201_dcphy_sf sf_comm[DCPHY_SF_MAX];
	unsigned int num_comm;
	struct gs201_dcphy_sf sf_lane[DCPHY_SF_MAX];
	unsigned int num_lane;
	unsigned int num_links;
	struct gs201_dcphy_link links[DCPHY_MAX_LINKS];
	struct dentry *debugfs;
	/* Exynos 2200: the CMU_TOP clocks of the PHY block, if described */
	struct clk_bulk_data *clks;
	int num_clks;
	phys_addr_t phys;
};

/*
 * Bring-up tracing (C2: the first stream-on reset the phone with nothing
 * logged). With trace_delay_ms set, every MMIO access of this driver and
 * every PMU/sysreg write of the Exynos 2200 power-on is announced with its
 * physical address before it is made, followed by a sleep so that the line
 * leaves the phone (dmesg -w over the network, or the pstore console)
 * before a possible bus hang. stop_after ends the Exynos 2200 power-on
 * after a step (and undoes it): 1 clock rates logged, 2 power gating off, 3 slave
 * reset held, 4 analog reset (GNR_CON0 cleared), 5 common setfile,
 * 6 lane setfile, 0 (default) all, ending with the reset released.
 */
static unsigned int trace_delay_ms;
module_param(trace_delay_ms, uint, 0644);
MODULE_PARM_DESC(trace_delay_ms, "Announce each register access and sleep this many ms (0: off)");

static unsigned int stop_after;
module_param(stop_after, uint, 0644);
MODULE_PARM_DESC(stop_after, "Exynos 2200: end the PHY power-on after this step (0: all)");

/*
 * Diagnosis: the D-PHY skew calibration enable the lanes get. -1 (default):
 * the vendor's choice, get_skew_cal() (is-hw-phy.c): on for every D-PHY
 * rate with CSIS v5.4 or later; 0: off, the value get_skew_cal() gives
 * older CSIS versions.
 */
static int skew_cal = -1;
module_param(skew_cal, int, 0644);
MODULE_PARM_DESC(skew_cal, "D-PHY skew calibration: -1 vendor (on), 0 off, 1 on");

/*
 * Diagnosis: the data lanes' HS settle count (field of the stock setfile
 * entry <0x30 0 8 .. index 1>) and its clock select (<0x30 8 1 .. index
 * 2>). -1: the vendor's, is_hw_find_settle() on the 4nm table and
 * get_settle_clk_sel().
 */
static int settle = -1;
module_param(settle, int, 0644);
MODULE_PARM_DESC(settle, "Data lane (C-PHY: trio) settle count, -1 vendor table, 0..255");

static int settle_clk = -1;
module_param(settle_clk, int, 0644);
MODULE_PARM_DESC(settle_clk, "Settle clock select, -1 vendor, 0 or 1");

/*
 * Exynos 2200: clear the slave's registers (and the bias block's, for the
 * first link powered) at power-on, as the vendor does on production
 * silicon. 0 skips it (the behaviour before; diagnosis only).
 */
static bool clear_regs = true;
module_param(clear_regs, bool, 0644);
MODULE_PARM_DESC(clear_regs, "Exynos 2200: zero the slave's and bias block's registers at power-on as the vendor (default on)");

static struct gs201_dcphy *gs201_dcphy_traced;

static void gs201_dcphy_trace_mmio(const char *op, const void __iomem *addr,
				   u32 val)
{
	struct gs201_dcphy *d = gs201_dcphy_traced;
	unsigned int ms = READ_ONCE(trace_delay_ms);

	if (!ms || !d)
		return;
	dev_info(d->dev, "about to %s %pa%s = 0x%08x\n", op,
		 &(phys_addr_t){ d->phys + (addr - d->base) },
		 op[0] == 'r' ? " (value is the last read)" : "", val);
	msleep(ms);
}

static void gs201_dcphy_trace(struct gs201_dcphy *d, const char *what, u32 off,
			      u32 mask, u32 val)
{
	unsigned int ms = READ_ONCE(trace_delay_ms);

	if (!ms)
		return;
	dev_info(d->dev, "about to %s 0x%x: bits 0x%x = 0x%x\n", what, off, mask, val);
	msleep(ms);
}

static u32 gs201_dcphy_readl(const void __iomem *addr)
{
	gs201_dcphy_trace_mmio("read", addr, 0);
	return readl(addr);
}

static void gs201_dcphy_writel(u32 val, void __iomem *addr)
{
	gs201_dcphy_trace_mmio("write", addr, val);
	writel(val, addr);
}

#undef readl
#undef writel
#define readl(a)	gs201_dcphy_readl(a)
#define writel(v, a)	gs201_dcphy_writel(v, a)

/* Offset of each link's lane block and its layout */
struct gs201_dcphy_layout {
	u32 offset;
	unsigned int max_lanes;	/* 0: not described */
	bool data_first;
	bool can_pair;
	u32 partner_clk;
	u32 reset_bits;
	u32 pg_offset;
	bool dphy_only;		/* Exynos 2200: a D-PHY-only slave (no combo lanes) */
};

struct gs201_dcphy_soc {
	const struct gs201_dcphy_layout *layout;
	unsigned int num_links;
	/*
	 * Exynos 2200: per-slave PMU power gating instead of one isolation
	 * word, the setfile from the device tree instead of a data file, and
	 * the lanes programmed in reset.
	 */
	bool exynos2200;
};

/* gs201 (Google's GPL DT) */
static const struct gs201_dcphy_layout gs201_dcphy_layout[] = {
	{ 0x1300, 4, false, false, 0, BIT(0) }, { 0x1b00, 4, false, false, 0, BIT(1) },
	{ 0x2300, 2, false, true, 0, BIT(2) }, { 0x2600, 2, true, false, 0, BIT(3) },
	{ 0x2b00, 2, false, true, 0, BIT(4) }, { 0x2e00, 2, true, false, 0, BIT(5) },
	{ 0x3300, 2, false, true, 0, BIT(6) }, { 0x3600, 2, true, false, 0, BIT(7) },
};

static const struct gs201_dcphy_soc gs201_dcphy_gs201 = {
	.layout = gs201_dcphy_layout,
	.num_links = ARRAY_SIZE(gs201_dcphy_layout),
};

/* zumapro: link n's clock lane, and the clock-only partner of links 4 and 6 */
static const struct gs201_dcphy_layout zumapro_dcphy_layout[] = {
	[0] = { 0x1200, 4, false, false, 0, BIT(0) },
	[1] = { 0x1700, 4, false, false, 0, BIT(1) },
	[2] = { 0x2200, 4, false, false, 0, BIT(2) },
	[4] = { 0x2700, 4, false, false, 0x2c00, BIT(3) | BIT(4) },
	[6] = { 0x3100, 4, false, false, 0x3600, BIT(5) | BIT(6) },
	[11] = { },
};

static const struct gs201_dcphy_soc gs201_dcphy_zumapro = {
	.layout = zumapro_dcphy_layout,
	.num_links = ARRAY_SIZE(zumapro_dcphy_layout),
};

/*
 * Exynos 2200, the stock device tree's mipi_phy_csis0..5_m0s4s4s4s4s4s4_s22
 * nodes (base0.dts): reg 0x170f1300 + 0x800 * n (clock lane, data lanes
 * at +0x100 each), power-gating 0xa88 + 4 * n, reset bit 0, 1, 2, 3, then
 * 7 and 4 for the two D-PHY-only slaves. The PHY region starts at
 * 0x170f0000 (the stock CSIS nodes' "phy" register range), so the bias
 * block is at 0x1000 as on gs201.
 */
static const struct gs201_dcphy_layout exynos2200_dcphy_layout[] = {
	{ 0x1300, 4, false, false, 0, BIT(0), 0xa88 },
	{ 0x1b00, 4, false, false, 0, BIT(1), 0xa8c },
	{ 0x2300, 4, false, false, 0, BIT(2), 0xa90 },
	{ 0x2b00, 4, false, false, 0, BIT(3), 0xa94 },
	{ 0x3300, 4, false, false, 0, BIT(7), 0xa98 },
	{ 0x3b00, 4, false, false, 0, BIT(4), 0xa9c, true },
};

static const struct gs201_dcphy_soc gs201_dcphy_exynos2200 = {
	.layout = exynos2200_dcphy_layout,
	.num_links = ARRAY_SIZE(exynos2200_dcphy_layout),
	.exynos2200 = true,
};

/*
 * The vendor's D-PHY HS settle counts for this process (GPL,
 * drivers/media/platform/exynos/camera/include/is-hw-settle-4nm-lpe.h,
 * is_csi_settle_table: one entry per 10 Mbps from 80 to 6500 Mbps), as the
 * lowest rate of each run of equal counts. The 5nm LPE table has the same
 * counts at 1500-6500 Mbps.
 */
static const struct {
	u16 mbps;
	u8 settle;
} exynos2200_dphy_settle[] = {
	{ 80, 5 }, { 90, 6 }, { 110, 7 }, { 130, 8 }, { 150, 9 },
	{ 170, 10 }, { 190, 11 }, { 210, 12 }, { 240, 13 }, { 260, 14 },
	{ 280, 15 }, { 300, 16 }, { 320, 17 }, { 340, 18 }, { 360, 19 },
	{ 380, 20 }, { 400, 21 }, { 420, 22 }, { 440, 23 }, { 470, 24 },
	{ 490, 25 }, { 510, 26 }, { 530, 27 }, { 550, 28 }, { 570, 29 },
	{ 590, 30 }, { 610, 31 }, { 630, 32 }, { 650, 33 }, { 670, 34 },
	{ 700, 35 }, { 720, 36 }, { 740, 37 }, { 760, 38 }, { 780, 39 },
	{ 800, 40 }, { 820, 41 }, { 840, 42 }, { 860, 43 }, { 880, 44 },
	{ 910, 45 }, { 930, 46 }, { 950, 47 }, { 970, 48 }, { 990, 49 },
	{ 1010, 50 }, { 1030, 51 }, { 1050, 52 }, { 1070, 53 }, { 1090, 54 },
	{ 1110, 55 }, { 1140, 56 }, { 1160, 57 }, { 1180, 58 }, { 1200, 59 },
	{ 1220, 60 }, { 1240, 61 }, { 1260, 62 }, { 1280, 63 }, { 1300, 64 },
	{ 1320, 65 }, { 1340, 66 }, { 1370, 67 }, { 1390, 68 }, { 1410, 69 },
	{ 1430, 70 }, { 1450, 71 }, { 1470, 72 }, { 1490, 73 }, { 1500, 7 },
	{ 1600, 8 }, { 1760, 9 }, { 1930, 10 }, { 2100, 11 }, { 2270, 12 },
	{ 2430, 13 }, { 2600, 14 }, { 2770, 15 }, { 2940, 16 }, { 3100, 17 },
	{ 3270, 18 }, { 3440, 19 }, { 3610, 20 }, { 3770, 21 }, { 3940, 22 },
	{ 4110, 23 }, { 4280, 24 }, { 4440, 25 }, { 4610, 26 }, { 4780, 27 },
	{ 4940, 28 }, { 5110, 29 }, { 5280, 30 }, { 5450, 31 }, { 5610, 32 },
	{ 5780, 33 }, { 5950, 34 }, { 6120, 35 }, { 6280, 36 }, { 6450, 37 },
};

/*
 * The vendor's C-PHY settle counts for this process
 * (is-hw-settle-4nm-lpe.h is_csi_settle_table_cphy, 80 to 6000 Msps in
 * 10 Msps steps): 8 up to 990 Msps, 7 from 1000. is_hw_find_settle() gives
 * the first entry's count above the table and the last one's below it.
 */
#define DCPHY_CPHY_SETTLE_SPLIT	1000
#define DCPHY_CPHY_SETTLE_LOW	8
#define DCPHY_CPHY_SETTLE_HIGH	7
/* is-hw-phy.c get_settle_clk_sel(): CPHY_REF_SPEED, Msps */
#define DCPHY_CPHY_REF_SPEED	500

#define DCPHY_PAIR_LANES	4

/* Data lanes the link drives as powered: its own, or four as a pair */
static unsigned int gs201_dcphy_nr_lanes(struct gs201_dcphy_link *link)
{
	return link->paired ? DCPHY_PAIR_LANES : link->max_lanes;
}

/* Reset bits of the slaves the link uses */
static u32 gs201_dcphy_reset_mask(struct gs201_dcphy_link *link)
{
	return link->paired ? link->reset_bits |
			      link->dcphy->links[link->index + 1].reset_bits :
			      link->reset_bits;
}

static int gs201_dcphy_reset(struct gs201_dcphy_link *link, bool release)
{
	struct gs201_dcphy *dcphy = link->dcphy;
	u32 mask = gs201_dcphy_reset_mask(link);

	if (!dcphy->sysreg)
		return 0;

	gs201_dcphy_trace(dcphy, "write SYSREG_CSIS (PHY reset)", dcphy->reset_offset,
			  mask, release ? mask : 0);
	return regmap_update_bits(dcphy->sysreg, dcphy->reset_offset, mask,
				  release ? mask : 0);
}

static void __iomem *gs201_dcphy_clk_lane(struct gs201_dcphy_link *link)
{
	u32 off = link->offset;

	if (link->data_first)
		off += 2 * DCPHY_LANE_STRIDE;

	return link->dcphy->base + off;
}

static void __iomem *gs201_dcphy_data_lane(struct gs201_dcphy_link *link,
					   unsigned int lane)
{
	unsigned int slot = link->data_first ? lane : lane + 1;

	return link->dcphy->base + link->offset + slot * DCPHY_LANE_STRIDE;
}

static void gs201_dcphy_update(void __iomem *reg, u32 mask, u32 val)
{
	u32 v = readl(reg);

	writel((v & ~mask) | (val & mask), reg);
}

static int gs201_dcphy_isolation(struct gs201_dcphy *dcphy, bool bypass)
{
	return regmap_update_bits(dcphy->pmu, dcphy->iso_offset,
				  DCPHY_PMU_ISO_BYPASS,
				  bypass ? DCPHY_PMU_ISO_BYPASS : 0);
}

static void gs201_dcphy_lanes_off(struct gs201_dcphy_link *link)
{
	unsigned int i;

	writel(0, gs201_dcphy_clk_lane(link) + DCPHY_GNR_CON0);
	if (link->partner_clk)
		writel(0, link->dcphy->base + link->partner_clk + DCPHY_GNR_CON0);
	for (i = 0; i < gs201_dcphy_nr_lanes(link); i++)
		writel(0, gs201_dcphy_data_lane(link, i) + DCPHY_GNR_CON0);
}

/* Exynos 2200: is_hw_find_settle() on the table above */
static u32 exynos2200_dphy_settle_count(unsigned int mbps)
{
	unsigned int i, rate = roundup(mbps, 10);

	if (rate >= 6500)
		return exynos2200_dphy_settle[ARRAY_SIZE(exynos2200_dphy_settle) - 1].settle;

	for (i = ARRAY_SIZE(exynos2200_dphy_settle) - 1; i; i--)
		if (exynos2200_dphy_settle[i].mbps <= rate)
			break;

	return exynos2200_dphy_settle[i].settle;
}

/* Exynos 2200: is_hw_find_settle(), C-PHY */
static u32 exynos2200_cphy_settle_count(unsigned int msps)
{
	return roundup(msps, 10) >= DCPHY_CPHY_SETTLE_SPLIT ?
	       DCPHY_CPHY_SETTLE_HIGH : DCPHY_CPHY_SETTLE_LOW;
}

/* Vendor is-hw-phy.c update_bits() (hardware/phy-exynos-mipi.c) */
static void exynos2200_dcphy_update_bits(void __iomem *reg, u32 start,
					 u32 width, u32 val)
{
	u32 mask = width >= 32 ? U32_MAX : (BIT(width) - 1);
	u32 v = readl(reg);

	v &= ~(mask << start);
	v |= (val & mask) << start;
	writel(v, reg);
}

/* Vendor phy-exynos-mipi.c wait_feedback_bit(): up to 1000 x 10 us */
static int exynos2200_dcphy_pg_wait(struct gs201_dcphy *dcphy, u32 ofs,
				    u32 bit, bool set)
{
	unsigned int val;

	return regmap_read_poll_timeout(dcphy->pmu, ofs, val,
					!!(val & bit) == set, 10, 10000);
}

/*
 * Vendor phy-exynos-mipi.c __set_phy_power_gating(): a slave's PMU power
 * gating (stock "power-gating" offsets in exynos2200_dcphy_layout).
 */
static int exynos2200_dcphy_power_gate(struct gs201_dcphy *dcphy, u32 ofs,
				       bool on)
{
	int ret;

	if (!on) {
		gs201_dcphy_trace(dcphy, "write PMU (ISO_EN)", ofs, DCPHY_PG_ISO_EN,
				  DCPHY_PG_ISO_EN);
		regmap_update_bits(dcphy->pmu, ofs, DCPHY_PG_ISO_EN,
				   DCPHY_PG_ISO_EN);
	}

	gs201_dcphy_trace(dcphy, "write PMU (SCALL)", ofs, DCPHY_PG_SCALL,
			  on ? 0 : DCPHY_PG_SCALL);
	regmap_update_bits(dcphy->pmu, ofs, DCPHY_PG_SCALL,
			   on ? 0 : DCPHY_PG_SCALL);
	ret = exynos2200_dcphy_pg_wait(dcphy, ofs, DCPHY_PG_SCALL_FB, !on);
	if (ret)
		dev_warn(dcphy->dev, "PMU 0x%x: SCALL feedback timed out\n", ofs);

	gs201_dcphy_trace(dcphy, "write PMU (SCPRE)", ofs, DCPHY_PG_SCPRE,
			  on ? 0 : DCPHY_PG_SCPRE);
	regmap_update_bits(dcphy->pmu, ofs, DCPHY_PG_SCPRE,
			   on ? 0 : DCPHY_PG_SCPRE);
	if (exynos2200_dcphy_pg_wait(dcphy, ofs, DCPHY_PG_SCPRE_FB, !on)) {
		dev_warn(dcphy->dev, "PMU 0x%x: SCPRE feedback timed out\n", ofs);
		ret = -ETIMEDOUT;
	}

	if (on) {
		gs201_dcphy_trace(dcphy, "write PMU (ISO_EN off)", ofs,
				  DCPHY_PG_ISO_EN, 0);
		regmap_update_bits(dcphy->pmu, ofs, DCPHY_PG_ISO_EN, 0);
	}

	return ret;
}

/*
 * Exynos 2200, production silicon: the vendor's __set_phy_state()
 * (phy-exynos-mipi.c, CONFIG_PABLO_V10_1_0, which is the S22's; v10.0.0 is
 * EVT0) zeroes the whole register map of the slave after every power-on,
 * and that of the shared bias/PLL block when it is the first one on
 * (__set_def_cfg_0800_0000_bias_pll(), _combo(), _dphy()). Only then does
 * csi_hw_s_phy_set() write the setfile, whose entries are all
 * read-modify-writes and leave every other register as found. Without the
 * clear, the registers the setfile does not name (ANA_CON5-7, TIME_CON2,
 * the deskew block, 0x5c-0xa0) keep whatever the slave came out of power
 * gating with: on the phone they read non-zero and differently per lane
 * (lane 2's TIME_CON2 0x11, the others 0) and between boots.
 *
 * Offsets within a lane block. A combo slave (reset bits other than 4) has
 * the clock lane, three combo data lanes ("CSD") and one D-PHY data lane
 * ("SD") at 0x400; a D-PHY-only slave the clock lane and four SD lanes.
 */
static const u16 exynos2200_dcphy_clr_bias[] = {
	0x000, 0x004, 0x008, 0x00c, 0x010, 0x014,
	0x100, 0x104, 0x108, 0x10c, 0x110, 0x114, 0x118, 0x11c, 0x120, 0x124,
};

static const u16 exynos2200_dcphy_clr_sc[] = {
	0x00, 0x04, 0x08, 0x0c, 0x10, 0x14, 0x18, 0x1c, 0x30, 0x40, 0x70, 0x74,
};

static const u16 exynos2200_dcphy_clr_csd[] = {
	0x00, 0x04, 0x08, 0x0c, 0x10, 0x14, 0x18, 0x1c, 0x20, 0x24,
	0x30, 0x34, 0x38, 0x40, 0x44, 0x48, 0x4c, 0x50,
	0x5c, 0x60, 0x64, 0x68, 0x6c, 0x70, 0x74, 0x78, 0x7c,
	0x80, 0x84, 0x88, 0x8c, 0x90, 0x94, 0x98, 0x9c, 0xa0,
};

static const u16 exynos2200_dcphy_clr_sd[] = {
	0x00, 0x04, 0x08, 0x0c, 0x10, 0x14, 0x18,
	0x30, 0x34, 0x38, 0x40, 0x44, 0x48, 0x4c, 0x50,
	0x70, 0x74, 0x7c, 0x84, 0x88, 0x90, 0x94, 0x98, 0xa0,
};

#define DCPHY_E2200_COMBO_LANES	3

/* Zero one lane block's registers; log those that were not zero. */
static void exynos2200_dcphy_clear_block(struct gs201_dcphy *dcphy,
					 const char *name, void __iomem *blk,
					 const u16 *offs, unsigned int n)
{
	char buf[192];
	int len = 0;
	unsigned int i;

	for (i = 0; i < n; i++) {
		u32 v = readl(blk + offs[i]);

		if (v && len < sizeof(buf) - 16)
			len += scnprintf(buf + len, sizeof(buf) - len,
					 " %02x=%x", offs[i], v);
		writel(0, blk + offs[i]);
	}
	dev_info(dcphy->dev, "cleared %s:%s\n", name, len ? buf : " (all zero)");
}

static void exynos2200_dcphy_clear(struct gs201_dcphy_link *link, bool bias)
{
	struct gs201_dcphy *dcphy = link->dcphy;
	void __iomem *base = dcphy->base + link->offset;
	char name[16];
	unsigned int l;

	if (bias)
		exynos2200_dcphy_clear_block(dcphy, "bias", dcphy->base + DCPHY_BIAS_BASE,
					     exynos2200_dcphy_clr_bias,
					     ARRAY_SIZE(exynos2200_dcphy_clr_bias));

	snprintf(name, sizeof(name), "link%u clk", link->index);
	exynos2200_dcphy_clear_block(dcphy, name, base, exynos2200_dcphy_clr_sc,
				     ARRAY_SIZE(exynos2200_dcphy_clr_sc));

	for (l = 0; l < 4; l++) {
		bool csd = !link->dphy_only && l < DCPHY_E2200_COMBO_LANES;

		snprintf(name, sizeof(name), "link%u d%u", link->index, l);
		exynos2200_dcphy_clear_block(dcphy, name,
					     base + (l + 1) * DCPHY_LANE_STRIDE,
					     csd ? exynos2200_dcphy_clr_csd :
						   exynos2200_dcphy_clr_sd,
					     csd ? ARRAY_SIZE(exynos2200_dcphy_clr_csd) :
						   ARRAY_SIZE(exynos2200_dcphy_clr_sd));
	}
}

/*
 * Exynos 2200: vendor set_phy_cfg_dcphy(), with the slave in reset: the
 * clock lane (D-PHY only) and the data lanes or trios off, 200 us, the
 * "comm" entries (bias block or clock lane), each data lane's or trio's
 * "lane" entries, 200 us. The setfile is the base dphy_setfile for D-PHY
 * and the link's own C-PHY setfile for C-PHY.
 */
static int exynos2200_dcphy_lanes_on(struct gs201_dcphy_link *link)
{
	struct gs201_dcphy *dcphy = link->dcphy;
	unsigned int mbps = div_u64(link->rate, 1000000);
	const struct gs201_dcphy_sf *sf_comm, *sf_lane;
	unsigned int num_comm, num_lane;
	u32 val[DCPHY_SF_NUM];
	unsigned int i, l;

	if (link->cphy) {
		sf_comm = link->cphy_comm;
		num_comm = link->cphy_num_comm;
		sf_lane = link->cphy_lane;
		num_lane = link->cphy_num_lane;
		if (!num_lane) {
			dev_err(dcphy->dev, "link %u: no C-PHY setfile (link@%u samsung,cphy-setfile-lane) in the device tree\n",
				link->index, link->index);
			return -EINVAL;
		}
	} else {
		sf_comm = dcphy->sf_comm;
		num_comm = dcphy->num_comm;
		sf_lane = dcphy->sf_lane;
		num_lane = dcphy->num_lane;
		if (!num_lane) {
			dev_err(dcphy->dev, "no samsung,dphy-setfile-lane in the device tree\n");
			return -EINVAL;
		}
	}

	val[DCPHY_SF_FIX] = 0;
	val[DCPHY_SF_BIAS] = 0;
	/* get_skew_cal(): CSIS v8.0 is 5.4 or later, so always on (any mode) */
	val[DCPHY_SF_SKEW_CAL] = skew_cal >= 0 ? !!skew_cal : 1;
	if (link->cphy) {
		/* mbps is the symbol rate in Msps here */
		val[DCPHY_SF_SETTLE] = settle >= 0 && settle <= 255 ? settle :
					 exynos2200_cphy_settle_count(mbps);
		/* get_settle_clk_sel(): C-PHY, CPHY_REF_SPEED 500 Msps */
		val[DCPHY_SF_SETTLE_CLK] = settle_clk >= 0 ? !!settle_clk :
					     mbps >= DCPHY_CPHY_REF_SPEED ? 0 : 1;
		/* get_skew_delay_sel(): not used in C-PHY */
		val[DCPHY_SF_SKEW_DLY] = 0;
	} else {
		val[DCPHY_SF_SETTLE] = settle >= 0 && settle <= 255 ? settle :
					 exynos2200_dphy_settle_count(mbps);
		/* get_settle_clk_sel(): D-PHY, PHY_REF_SPEED 1500 Mbps */
		val[DCPHY_SF_SETTLE_CLK] = settle_clk >= 0 ? !!settle_clk :
					     mbps >= 1500 ? 0 : 1;
		/* get_skew_delay_sel() */
		val[DCPHY_SF_SKEW_DLY] = mbps >= 4000 && mbps <= 6500 ? 0 :
					 mbps >= 3000 && mbps < 4000 ? 1 :
					 mbps >= 2000 && mbps < 3000 ? 2 :
					 mbps < 2000 ? 3 : 0;
	}

	/* reset_analog_logic(): the clock lane in D-PHY mode only */
	if (!link->cphy)
		writel(0, gs201_dcphy_clk_lane(link) + DCPHY_GNR_CON0);
	for (l = 0; l < link->lanes; l++)
		writel(0, gs201_dcphy_data_lane(link, l) + DCPHY_GNR_CON0);
	fsleep(200);
	if (stop_after == 4)
		return -ECANCELED;

	/* set_common_setfile() */
	for (i = 0; i < num_comm; i++) {
		const struct gs201_dcphy_sf *sf = &sf_comm[i];
		void __iomem *base = sf->index == DCPHY_SF_BIAS ? dcphy->base :
				     gs201_dcphy_clk_lane(link);

		exynos2200_dcphy_update_bits(base + sf->addr, sf->start,
					     sf->width, sf->val);
	}

	if (stop_after == 5)
		return -ECANCELED;

	/* set_lane_setfile(), lane (trio) by lane */
	for (l = 0; l < link->lanes; l++) {
		void __iomem *lane = gs201_dcphy_data_lane(link, l);

		for (i = 0; i < num_lane; i++) {
			const struct gs201_dcphy_sf *sf = &sf_lane[i];

			if (l + 1 > sf->max_lane)
				continue;
			val[DCPHY_SF_FIX] = sf->val;
			exynos2200_dcphy_update_bits(lane + sf->addr, sf->start,
						     sf->width, val[sf->index]);
		}
	}

	if (stop_after == 6)
		return -ECANCELED;

	link->settle = FIELD_GET(DCPHY_TIME_SETTLE,
				 readl(gs201_dcphy_data_lane(link, 0) +
				       DCPHY_TIME_CON0));
	fsleep(200);

	dev_info(dcphy->dev, "link %u: %s %u %s: settle %u (clock select %u), skew calibration %u, skew delay %u\n",
		 link->index, link->cphy ? "C-PHY" : "D-PHY", mbps,
		 link->cphy ? "Msps" : "Mbps", val[DCPHY_SF_SETTLE],
		 val[DCPHY_SF_SETTLE_CLK], val[DCPHY_SF_SKEW_CAL],
		 val[DCPHY_SF_SKEW_DLY]);

	return 0;
}

/* The stock setfile entries, checked; for the Exynos 2200 variant only */
static int exynos2200_dcphy_parse_sf(struct gs201_dcphy *dcphy,
				     struct device_node *np, const char *prop,
				     struct gs201_dcphy_sf *sf,
				     unsigned int *num, bool lane)
{
	struct device *dev = dcphy->dev;
	u32 cells[DCPHY_SF_MAX * 6];
	int n, i, ret;

	n = of_property_count_u32_elems(np, prop);
	if (n < 0)
		return dev_err_probe(dev, n, "%pOFn: no %s\n", np, prop);
	if (!n || n % 6 || n / 6 > DCPHY_SF_MAX)
		return dev_err_probe(dev, -EINVAL, "%pOFn: %s: bad size\n", np, prop);

	ret = of_property_read_u32_array(np, prop, cells, n);
	if (ret)
		return ret;

	for (i = 0; i < n / 6; i++) {
		sf[i] = (struct gs201_dcphy_sf){
			.addr = cells[6 * i], .start = cells[6 * i + 1],
			.width = cells[6 * i + 2], .val = cells[6 * i + 3],
			.index = cells[6 * i + 4], .max_lane = cells[6 * i + 5],
		};
		if (sf[i].addr % 4 || sf[i].start > 31 || !sf[i].width ||
		    sf[i].width > 32 || sf[i].start + sf[i].width > 32 ||
		    sf[i].index >= DCPHY_SF_NUM ||
		    (lane ? sf[i].addr >= DCPHY_LANE_STRIDE ||
			    sf[i].index == DCPHY_SF_BIAS :
			    (sf[i].index != DCPHY_SF_FIX &&
			     sf[i].index != DCPHY_SF_BIAS) ||
			    (sf[i].index == DCPHY_SF_FIX &&
			     sf[i].addr >= DCPHY_LANE_STRIDE) ||
			    (sf[i].index == DCPHY_SF_BIAS &&
			     (sf[i].addr < DCPHY_BIAS_BASE ||
			      sf[i].addr >= DCPHY_BIAS_BASE + 0x200))))
			return dev_err_probe(dev, -EINVAL, "%pOFn: %s: bad entry %d\n",
					     np, prop, i);
	}
	*num = n / 6;

	return 0;
}

/*
 * Exynos 2200: the C-PHY setfiles, one "link@N" child node per link that
 * runs C-PHY (reg = N), with samsung,cphy-setfile-comm and -lane in the
 * format of the D-PHY ones.
 */
static int exynos2200_dcphy_parse_cphy(struct gs201_dcphy *dcphy)
{
	struct device *dev = dcphy->dev;
	int ret;

	for_each_available_child_of_node_scoped(dev->of_node, np) {
		struct gs201_dcphy_link *link;
		u32 idx;

		if (!of_node_name_eq(np, "link"))
			continue;
		ret = of_property_read_u32(np, "reg", &idx);
		if (ret)
			return dev_err_probe(dev, ret, "%pOF: no reg\n", np);
		if (idx >= dcphy->soc->num_links ||
		    !dcphy->soc->layout[idx].max_lanes ||
		    dcphy->soc->layout[idx].dphy_only)
			return dev_err_probe(dev, -EINVAL,
					     "%pOF: link %u takes no C-PHY\n", np, idx);
		link = &dcphy->links[idx];

		link->cphy_comm = devm_kcalloc(dev, DCPHY_SF_MAX,
					       sizeof(*link->cphy_comm), GFP_KERNEL);
		link->cphy_lane = devm_kcalloc(dev, DCPHY_SF_MAX,
					       sizeof(*link->cphy_lane), GFP_KERNEL);
		if (!link->cphy_comm || !link->cphy_lane)
			return -ENOMEM;

		ret = exynos2200_dcphy_parse_sf(dcphy, np, "samsung,cphy-setfile-comm",
						link->cphy_comm,
						&link->cphy_num_comm, false);
		if (ret)
			return ret;
		ret = exynos2200_dcphy_parse_sf(dcphy, np, "samsung,cphy-setfile-lane",
						link->cphy_lane,
						&link->cphy_num_lane, true);
		if (ret)
			return ret;
		dev_info(dev, "link %u: C-PHY setfile, %u common and %u lane entries\n",
			 idx, link->cphy_num_comm, link->cphy_num_lane);
	}

	return 0;
}

/* Check one section of the data file and keep it; dcphy->lock held. */
static int gs201_dcphy_parse_section(struct gs201_dcphy *dcphy,
				     const u8 **pos, const u8 *end)
{
	const struct gs201_dcphy_fw_section *h = (const void *)*pos;
	struct gs201_dcphy_settings *set;
	const struct gs201_dcphy_fw_op *fo;
	unsigned int n_ops, n_rates, n_cols, row, i;
	const __le32 *fr;
	size_t size;

	if (end - *pos < sizeof(*h))
		return -EINVAL;
	n_ops = le16_to_cpu(h->num_ops);
	n_rates = le16_to_cpu(h->num_rates);
	n_cols = h->num_cols;
	row = 1 + n_cols;
	if (h->type >= DCPHY_NUM_MODES || !n_ops || n_ops > DCPHY_FW_MAX_OPS ||
	    !n_rates || n_rates > DCPHY_FW_MAX_RATES || n_cols > DCPHY_FW_MAX_COLS)
		return -EINVAL;
	size = sizeof(*h) + n_ops * sizeof(*fo) + n_rates * row * sizeof(*fr);
	if (end - *pos < size)
		return -EINVAL;

	set = &dcphy->settings[h->type];
	if (set->ops)
		return -EINVAL;	/* a mode twice */
	set->min_rate = le32_to_cpu(h->min_rate);
	set->max_rate = le32_to_cpu(h->max_rate);
	if (set->max_rate < set->min_rate)
		return -EINVAL;

	set->ops = devm_kcalloc(dcphy->dev, n_ops, sizeof(*set->ops), GFP_KERNEL);
	set->rates = devm_kcalloc(dcphy->dev, n_rates * row, sizeof(u32), GFP_KERNEL);
	if (!set->ops || !set->rates)
		return -ENOMEM;

	fo = (const void *)(h + 1);
	for (i = 0; i < n_ops; i++, fo++) {
		struct gs201_dcphy_op *op = &set->ops[i];

		op->block = fo->block;
		op->op = fo->op;
		op->offset = le16_to_cpu(fo->offset);
		op->value = le32_to_cpu(fo->value);
		op->mask = le32_to_cpu(fo->mask);
		if (op->block > DCPHY_BLOCK_CLOCK || op->op > DCPHY_OP_RATE ||
		    op->offset % 4 || op->offset >= DCPHY_LANE_STRIDE ||
		    (op->block == DCPHY_BLOCK_CLOCK &&
		     h->type == DCPHY_MODE_CPHY) ||
		    (op->op != DCPHY_OP_WRITE && !op->mask) ||
		    (op->op == DCPHY_OP_UPDATE && op->value & ~op->mask) ||
		    (op->op == DCPHY_OP_RATE && op->value >= n_cols))
			return -EINVAL;
		/* blocks in order: bias, clock lane, data lanes */
		if (i && (op->block == DCPHY_BLOCK_BIAS ?
			  set->ops[i - 1].block != DCPHY_BLOCK_BIAS :
			  op->block == DCPHY_BLOCK_CLOCK &&
			  set->ops[i - 1].block == DCPHY_BLOCK_LANE))
			return -EINVAL;
	}

	fr = (const void *)fo;
	for (i = 0; i < n_rates * row; i++)
		set->rates[i] = le32_to_cpu(fr[i]);
	for (i = 0; i < n_rates; i++) {
		u32 min = set->rates[i * row];

		if ((i == 0 && min != set->min_rate) ||
		    (i && min <= set->rates[(i - 1) * row]) || min > set->max_rate)
			return -EINVAL;
	}
	for (i = 0; i < n_ops; i++)
		if (set->ops[i].op == DCPHY_OP_RATE) {
			unsigned int r, col = 1 + set->ops[i].value;

			for (r = 0; r < n_rates; r++)
				if (set->rates[r * row + col] & ~set->ops[i].mask)
					return -EINVAL;
		}

	set->num_ops = n_ops;
	set->num_rates = n_rates;
	set->num_cols = n_cols;
	*pos += size;

	return 0;
}

/* Load and check the data file once; dcphy->lock held. */
static int gs201_dcphy_load(struct gs201_dcphy *dcphy)
{
	const struct gs201_dcphy_fw_header *h;
	const struct firmware *fw;
	const u8 *pos, *end;
	unsigned int i, n;
	int ret;

	if (dcphy->loaded)
		return 0;

	if (!dcphy->fw_name) {
		dev_err(dcphy->dev, "no firmware-name: the PHY settings file is needed\n");
		return -EINVAL;
	}

	ret = request_firmware(&fw, dcphy->fw_name, dcphy->dev);
	if (ret) {
		dev_err(dcphy->dev,
			"PHY settings %s not loaded (%d): generate them from your phone's software\n",
			dcphy->fw_name, ret);
		return ret;
	}

	ret = -EINVAL;
	if (fw->size < sizeof(*h))
		goto bad;
	h = (const void *)fw->data;
	n = le16_to_cpu(h->num_sections);
	if (le32_to_cpu(h->magic) != DCPHY_FW_MAGIC ||
	    le16_to_cpu(h->version) != DCPHY_FW_VERSION ||
	    !n || n > DCPHY_NUM_MODES)
		goto bad;

	pos = (const u8 *)(h + 1);
	end = fw->data + fw->size;
	for (i = 0; i < n; i++) {
		ret = gs201_dcphy_parse_section(dcphy, &pos, end);
		if (ret)
			goto bad;
	}
	if (pos != end) {
		ret = -EINVAL;
		goto bad;
	}

	dcphy->loaded = true;
	dev_info(dcphy->dev, "PHY settings from %s: D-PHY %u writes, %u rate ranges; C-PHY %u writes, %u rate ranges\n",
		 dcphy->fw_name,
		 dcphy->settings[DCPHY_MODE_DPHY].num_ops,
		 dcphy->settings[DCPHY_MODE_DPHY].num_rates,
		 dcphy->settings[DCPHY_MODE_CPHY].num_ops,
		 dcphy->settings[DCPHY_MODE_CPHY].num_rates);
	ret = 0;
	goto out;

bad:
	for (i = 0; i < DCPHY_NUM_MODES; i++)
		dcphy->settings[i] = (struct gs201_dcphy_settings){ };
	dev_err(dcphy->dev, "PHY settings %s: bad data file (%d)\n",
		dcphy->fw_name, ret);
out:
	release_firmware(fw);
	return ret;
}

/* The link's settings and rate table row, or NULL with an error logged */
static const u32 *gs201_dcphy_rate_row(struct gs201_dcphy_link *link,
				       const struct gs201_dcphy_settings *set)
{
	unsigned int rate = div_u64(link->rate, 1000000);
	unsigned int row = 1 + set->num_cols, i;

	if (!set->ops) {
		dev_err(link->dcphy->dev, "link %u: no %s settings in %s\n",
			link->index, link->cphy ? "C-PHY" : "D-PHY",
			link->dcphy->fw_name);
		return NULL;
	}
	if (rate < set->min_rate || rate > set->max_rate) {
		dev_err(link->dcphy->dev, "link %u: %u %s outside the settings' %u-%u\n",
			link->index, rate, link->cphy ? "Msps" : "Mbps",
			set->min_rate, set->max_rate);
		return NULL;
	}

	for (i = set->num_rates - 1; i && set->rates[i * row] > rate; i--)
		;

	return &set->rates[i * row + 1];
}

static void gs201_dcphy_run_block(const struct gs201_dcphy_settings *set,
				  const u32 *cols, unsigned int block,
				  void __iomem *base)
{
	unsigned int i;

	for (i = 0; i < set->num_ops; i++) {
		const struct gs201_dcphy_op *op = &set->ops[i];

		if (op->block != block)
			continue;
		switch (op->op) {
		case DCPHY_OP_WRITE:
			writel(op->value, base + op->offset);
			break;
		case DCPHY_OP_UPDATE:
			gs201_dcphy_update(base + op->offset, op->mask, op->value);
			break;
		case DCPHY_OP_RATE:
			gs201_dcphy_update(base + op->offset, op->mask,
					   cols[op->value]);
			break;
		}
	}
}

/*
 * Program the link's lanes from the data file: the lanes off, the bias
 * block, the clock lane (D-PHY), then each data lane or trio, whose last
 * operation enables it.
 */
static int gs201_dcphy_lanes_on(struct gs201_dcphy_link *link)
{
	struct gs201_dcphy *dcphy = link->dcphy;
	const struct gs201_dcphy_settings *set =
		&dcphy->settings[link->cphy ? DCPHY_MODE_CPHY : DCPHY_MODE_DPHY];
	const u32 *cols = gs201_dcphy_rate_row(link, set);
	unsigned int i;

	if (!cols)
		return -EINVAL;

	gs201_dcphy_lanes_off(link);
	fsleep(200);

	gs201_dcphy_run_block(set, cols, DCPHY_BLOCK_BIAS,
			      dcphy->base + DCPHY_BIAS_BASE);
	if (!link->cphy) {
		gs201_dcphy_run_block(set, cols, DCPHY_BLOCK_CLOCK,
				      gs201_dcphy_clk_lane(link));
		/* zumapro four-lane D-PHY: the partner's clock enable, as the link's */
		if (link->partner_clk && link->lanes > 2)
			writel(readl(gs201_dcphy_clk_lane(link) + DCPHY_GNR_CON0),
			       dcphy->base + link->partner_clk + DCPHY_GNR_CON0);
	}
	for (i = 0; i < link->lanes; i++)
		gs201_dcphy_run_block(set, cols, DCPHY_BLOCK_LANE,
				      gs201_dcphy_data_lane(link, i));

	link->settle = FIELD_GET(DCPHY_TIME_SETTLE,
				 readl(gs201_dcphy_data_lane(link, 0) +
				       DCPHY_TIME_CON0));
	fsleep(200);

	return 0;
}

static int gs201_dcphy_set_mode(struct phy *phy, enum phy_mode mode, int submode)
{
	struct gs201_dcphy_link *link = phy_get_drvdata(phy);

	if (mode != PHY_MODE_MIPI_DPHY)
		return -EINVAL;

	switch (submode) {
	case 0:
	case PHY_TYPE_DPHY:
		link->cphy = false;
		return 0;
	case PHY_TYPE_CPHY:
		link->cphy = true;
		return 0;
	default:
		return -EINVAL;
	}
}

static int gs201_dcphy_configure(struct phy *phy, union phy_configure_opts *opts)
{
	struct gs201_dcphy_link *link = phy_get_drvdata(phy);
	struct phy_configure_opts_mipi_dphy *d = &opts->mipi_dphy;

	if (link->cphy) {
		/* a trio per data lane block; no pairs in C-PHY mode */
		if (d->lanes < 1 || link->dphy_only ||
		    d->lanes > min(link->max_lanes, DCPHY_CPHY_MAX_TRIOS))
			return -EINVAL;
	} else if (d->lanes < 1 || d->lanes > (link->can_pair ? DCPHY_PAIR_LANES :
						    link->max_lanes)) {
		return -EINVAL;
	}
	if (d->hs_clk_rate < 80000000ULL || d->hs_clk_rate > 6500000000ULL)
		return -EINVAL;

	link->lanes = d->lanes;
	link->rate = d->hs_clk_rate;

	return 0;
}

/*
 * Exynos 2200, in the vendor's order (exynos_mipi_phy_power_on(), then
 * csi_hw_s_phy_set()): power gating off, reset asserted, the lanes
 * programmed, reset released. dcphy->lock held.
 */
static int exynos2200_dcphy_power_on(struct gs201_dcphy_link *link)
{
	struct gs201_dcphy *dcphy = link->dcphy;
	unsigned int pg = 0, rst = 0;
	int ret;

	if (link->lanes > link->max_lanes)
		return -EINVAL;

	gs201_dcphy_traced = dcphy;
	dev_info(dcphy->dev, "link %u: power on (trace_delay_ms %u, stop_after %u)\n",
		 link->index, trace_delay_ms, stop_after);

	/* The block's CMU_TOP clocks, on since probe */
	for (int c = 0; c < dcphy->num_clks; c++)
		dev_info(dcphy->dev, "clock %s at %lu Hz\n", dcphy->clks[c].id,
			 clk_get_rate(dcphy->clks[c].clk));
	if (stop_after == 1) {
		ret = -ECANCELED;
		goto err_clk;
	}

	ret = exynos2200_dcphy_power_gate(dcphy, link->pg_offset, true);
	if (ret)
		goto err_pg;
	dcphy->active++;

	/* __set_phy_state(): the register clear, the bias block's only if first */
	if (clear_regs)
		exynos2200_dcphy_clear(link, dcphy->active == 1);
	if (stop_after == 2) {
		ret = -ECANCELED;
		goto err_active;
	}

	ret = gs201_dcphy_reset(link, false);
	if (ret)
		goto err_active;
	if (stop_after == 3) {
		ret = -ECANCELED;
		goto err_active;
	}

	ret = exynos2200_dcphy_lanes_on(link);
	if (ret)
		goto err_active;

	ret = gs201_dcphy_reset(link, true);
	if (ret)
		goto err_lanes;
	link->powered = true;

	regmap_read(dcphy->pmu, link->pg_offset, &pg);
	if (dcphy->sysreg)
		regmap_read(dcphy->sysreg, dcphy->reset_offset, &rst);
	dev_info(dcphy->dev, "link %u: %s %u %s at %llu %s, settle %u; PMU 0x%x = 0x%x, reset 0x%x, clock lane GNR_CON0 0x%x, data lane 0 GNR_CON0 0x%x, bias 0x%x 0x%x 0x%x 0x%x 0x%x\n",
		 link->index, link->cphy ? "C-PHY" : "D-PHY", link->lanes,
		 link->cphy ? "trios" : "lanes", link->rate,
		 link->cphy ? "sps" : "bps", link->settle,
		 link->pg_offset, pg, rst,
		 readl(gs201_dcphy_clk_lane(link) + DCPHY_GNR_CON0),
		 readl(gs201_dcphy_data_lane(link, 0) + DCPHY_GNR_CON0),
		 readl(dcphy->base + DCPHY_BIAS_BASE + DCPHY_M_BIAS_CON0),
		 readl(dcphy->base + DCPHY_BIAS_BASE + DCPHY_M_BIAS_CON1),
		 readl(dcphy->base + DCPHY_BIAS_BASE + DCPHY_M_BIAS_CON2),
		 readl(dcphy->base + DCPHY_BIAS_BASE + DCPHY_M_BIAS_CON3),
		 readl(dcphy->base + DCPHY_BIAS_BASE + DCPHY_M_BIAS_CON4));

	return 0;

err_lanes:
	gs201_dcphy_lanes_off(link);
err_active:
	dcphy->active--;
err_pg:
	exynos2200_dcphy_power_gate(dcphy, link->pg_offset, false);
err_clk:
	if (ret == -ECANCELED)
		dev_info(dcphy->dev, "link %u: stopped after step %u as asked\n",
			 link->index, stop_after);
	return ret;
}

static int gs201_dcphy_power_on(struct phy *phy)
{
	struct gs201_dcphy_link *link = phy_get_drvdata(phy);
	struct gs201_dcphy *dcphy = link->dcphy;
	int ret = 0;

	if (!link->lanes) {
		dev_err(dcphy->dev, "link %u: not configured\n", link->index);
		return -EINVAL;
	}

	mutex_lock(&dcphy->lock);
	if (link->powered || link->claimed) {
		dev_err(dcphy->dev, "link %u: already in use\n", link->index);
		ret = -EBUSY;
		goto out;
	}

	if (dcphy->soc->exynos2200) {
		ret = exynos2200_dcphy_power_on(link);
		goto out;
	}

	ret = gs201_dcphy_load(dcphy);
	if (ret)
		goto out;

	if (link->lanes > link->max_lanes) {
		struct gs201_dcphy_link *next = &dcphy->links[link->index + 1];

		if (next->powered) {
			dev_err(dcphy->dev, "link %u: link %u is in use, no four-lane pair\n",
				link->index, next->index);
			ret = -EBUSY;
			goto out;
		}
		next->claimed = true;
		link->paired = true;
	}

	if (!dcphy->active) {
		ret = gs201_dcphy_isolation(dcphy, true);
		if (ret)
			goto err_unpair;
	}
	dcphy->active++;

	/* Out of reset before any lane register is touched */
	ret = gs201_dcphy_reset(link, true);
	if (ret)
		goto err_isolation;

	ret = gs201_dcphy_lanes_on(link);
	if (ret)
		goto err_reset;
	link->powered = true;

	/* Bring-up: is the isolation really released, and the lanes on? */
	{
		void __iomem *bias = dcphy->base + DCPHY_BIAS_BASE;
		unsigned int iso = 0, rst = 0;

		regmap_read(dcphy->pmu, dcphy->iso_offset, &iso);
		if (dcphy->sysreg)
			regmap_read(dcphy->sysreg, dcphy->reset_offset, &rst);
		dev_info(dcphy->dev, "link %u: %s %u %s%s at %llu %s, settle %u; PMU 0x%x = 0x%x, reset 0x%x, clock lane GNR_CON0 0x%x, bias 0x%x 0x%x 0x%x 0x%x 0x%x\n",
			 link->index, link->cphy ? "C-PHY" : "D-PHY",
			 link->lanes, link->cphy ? "trios" : "lanes",
			 link->paired ? " (with the next link's)" : "",
			 link->rate, link->cphy ? "sps" : "bps",
			 link->settle,
			 dcphy->iso_offset, iso, rst,
			 readl(gs201_dcphy_clk_lane(link) + DCPHY_GNR_CON0),
			 readl(bias + DCPHY_M_BIAS_CON0),
			 readl(bias + DCPHY_M_BIAS_CON1),
			 readl(bias + DCPHY_M_BIAS_CON2),
			 readl(bias + DCPHY_M_BIAS_CON3),
			 readl(bias + DCPHY_M_BIAS_CON4));
	}
	mutex_unlock(&dcphy->lock);
	return 0;

err_reset:
	gs201_dcphy_reset(link, false);
err_isolation:
	if (!--dcphy->active)
		gs201_dcphy_isolation(dcphy, false);
err_unpair:
	if (link->paired) {
		dcphy->links[link->index + 1].claimed = false;
		link->paired = false;
	}
out:
	mutex_unlock(&dcphy->lock);
	return ret;
}

static int gs201_dcphy_power_off(struct phy *phy)
{
	struct gs201_dcphy_link *link = phy_get_drvdata(phy);
	struct gs201_dcphy *dcphy = link->dcphy;
	int ret = 0;

	mutex_lock(&dcphy->lock);
	if (!link->powered)
		goto out;

	gs201_dcphy_lanes_off(link);
	gs201_dcphy_reset(link, false);
	link->powered = false;
	if (link->paired) {
		dcphy->links[link->index + 1].claimed = false;
		link->paired = false;
	}

	if (dcphy->soc->exynos2200) {
		dcphy->active--;
		ret = exynos2200_dcphy_power_gate(dcphy, link->pg_offset, false);
		goto out;
	}

	if (!--dcphy->active)
		ret = gs201_dcphy_isolation(dcphy, false);
out:
	mutex_unlock(&dcphy->lock);
	return ret;
}

static const struct phy_ops gs201_dcphy_ops = {
	.set_mode = gs201_dcphy_set_mode,
	.configure = gs201_dcphy_configure,
	.power_on = gs201_dcphy_power_on,
	.power_off = gs201_dcphy_power_off,
	.owner = THIS_MODULE,
};

/*
 * Bring-up: the registers of every powered link's lanes (0x00-0x6c of the
 * clock lane and of each data lane; 0x00-0xa0 on the Exynos 2200) and the
 * bias block. Only while at least one link is powered, so the isolation is
 * released.
 */
static void gs201_dcphy_dump_lane(struct seq_file *s, const char *name,
				  void __iomem *lane, unsigned int last)
{
	unsigned int off;

	seq_printf(s, "%s:", name);
	for (off = 0; off <= last; off += 4)
		seq_printf(s, " %08x", readl(lane + off));
	seq_putc(s, '\n');
}

static int gs201_dcphy_regs_show(struct seq_file *s, void *unused)
{
	struct gs201_dcphy *dcphy = s->private;
	unsigned int last = dcphy->soc->exynos2200 ? 0xa0 : 0x6c;
	unsigned int i, l, off;
	char name[24];

	mutex_lock(&dcphy->lock);
	if (!dcphy->active) {
		mutex_unlock(&dcphy->lock);
		seq_puts(s, "no link powered\n");
		return 0;
	}

	seq_puts(s, "bias:");
	for (off = 0; off <= 0x14; off += 4)
		seq_printf(s, " %08x", readl(dcphy->base + DCPHY_BIAS_BASE + off));
	/* Exynos 2200: also the PLL words the vendor clears (0x100-0x124) */
	if (dcphy->soc->exynos2200) {
		seq_puts(s, " pll:");
		for (off = 0x100; off <= 0x124; off += 4)
			seq_printf(s, " %08x",
				   readl(dcphy->base + DCPHY_BIAS_BASE + off));
	}
	seq_putc(s, '\n');

	for (i = 0; i < dcphy->num_links; i++) {
		struct gs201_dcphy_link *link = &dcphy->links[i];

		if (!link->powered)
			continue;
		snprintf(name, sizeof(name), "link%u clk", i);
		/* Exynos 2200: to 0xa0, the last register the vendor clears */
		gs201_dcphy_dump_lane(s, name, gs201_dcphy_clk_lane(link), last);
		for (l = 0; l < link->lanes; l++) {
			snprintf(name, sizeof(name), "link%u d%u", i, l);
			gs201_dcphy_dump_lane(s, name,
					      gs201_dcphy_data_lane(link, l), last);
		}
	}
	mutex_unlock(&dcphy->lock);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(gs201_dcphy_regs);

static struct phy *gs201_dcphy_xlate(struct device *dev,
				     const struct of_phandle_args *args)
{
	struct gs201_dcphy *dcphy = dev_get_drvdata(dev);

	if (args->args[0] >= dcphy->num_links ||
	    !dcphy->links[args->args[0]].phy)
		return ERR_PTR(-ENODEV);

	return dcphy->links[args->args[0]].phy;
}

static int gs201_dcphy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	const struct gs201_dcphy_soc *soc;
	struct gs201_dcphy *dcphy;
	unsigned int i;
	int ret;

	soc = of_device_get_match_data(dev);
	if (!soc || soc->num_links > DCPHY_MAX_LINKS)
		return -ENODEV;

	dcphy = devm_kzalloc(dev, sizeof(*dcphy), GFP_KERNEL);
	if (!dcphy)
		return -ENOMEM;

	dcphy->dev = dev;
	dcphy->soc = soc;
	mutex_init(&dcphy->lock);
	platform_set_drvdata(pdev, dcphy);

	{
		struct resource *res;

		dcphy->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
		if (IS_ERR(dcphy->base))
			return PTR_ERR(dcphy->base);
		dcphy->phys = res->start;
	}

	/*
	 * Optional: CMU_TOP clocks the block needs before any register
	 * access (CLKCMU_CSIS_DCPHY). On from probe to removal: the link's
	 * registers may share them, and they must not stop under it.
	 */
	dcphy->num_clks = devm_clk_bulk_get_all_enabled(dev, &dcphy->clks);
	if (dcphy->num_clks < 0)
		return dev_err_probe(dev, dcphy->num_clks, "clocks\n");

	dcphy->pmu = exynos_get_pmu_regmap_by_phandle(dev->of_node,
						      "samsung,pmu-syscon");
	if (IS_ERR(dcphy->pmu))
		return dev_err_probe(dev, PTR_ERR(dcphy->pmu), "no PMU regmap\n");

	if (soc->exynos2200) {
		ret = exynos2200_dcphy_parse_sf(dcphy, dev->of_node,
						"samsung,dphy-setfile-comm",
						dcphy->sf_comm, &dcphy->num_comm,
						false);
		if (ret)
			return ret;
		ret = exynos2200_dcphy_parse_sf(dcphy, dev->of_node,
						"samsung,dphy-setfile-lane",
						dcphy->sf_lane, &dcphy->num_lane,
						true);
		if (ret)
			return ret;
		ret = exynos2200_dcphy_parse_cphy(dcphy);
		if (ret)
			return ret;
	} else {
		ret = of_property_read_u32_index(dev->of_node,
						 "samsung,pmu-syscon", 1,
						 &dcphy->iso_offset);
		if (ret)
			return dev_err_probe(dev, ret, "no isolation offset\n");
	}

	/* Optional: without it the slaves' reset bits are left as found. */
	dcphy->sysreg = syscon_regmap_lookup_by_phandle_args(dev->of_node,
							     "google,reset-sysreg",
							     1, &dcphy->reset_offset);
	if (IS_ERR(dcphy->sysreg)) {
		if (PTR_ERR(dcphy->sysreg) != -ENOENT)
			return dev_err_probe(dev, PTR_ERR(dcphy->sysreg),
					     "reset sysreg\n");
		dcphy->sysreg = NULL;
	}

	/* The settings file; without it, no link powers on (says so then). */
	of_property_read_string(dev->of_node, "firmware-name", &dcphy->fw_name);

	dcphy->num_links = soc->num_links;
	for (i = 0; i < dcphy->num_links; i++) {
		struct gs201_dcphy_link *link = &dcphy->links[i];

		link->dcphy = dcphy;
		link->index = i;
		link->offset = soc->layout[i].offset;
		link->max_lanes = soc->layout[i].max_lanes;
		link->data_first = soc->layout[i].data_first;
		link->can_pair = soc->layout[i].can_pair;
		link->partner_clk = soc->layout[i].partner_clk;
		link->reset_bits = soc->layout[i].reset_bits;
		link->pg_offset = soc->layout[i].pg_offset;
		link->dphy_only = soc->layout[i].dphy_only;
		if (!link->max_lanes)
			continue;

		/* As the vendor probe: every slave power-gated to start with */
		if (link->pg_offset)
			exynos2200_dcphy_power_gate(dcphy, link->pg_offset, false);

		link->phy = devm_phy_create(dev, NULL, &gs201_dcphy_ops);
		if (IS_ERR(link->phy))
			return PTR_ERR(link->phy);
		phy_set_drvdata(link->phy, link);
	}

	provider = devm_of_phy_provider_register(dev, gs201_dcphy_xlate);
	if (IS_ERR(provider))
		return PTR_ERR(provider);

	dcphy->debugfs = debugfs_create_dir(dev_name(dev), NULL);
	debugfs_create_file("regs", 0400, dcphy->debugfs, dcphy,
			    &gs201_dcphy_regs_fops);

	return 0;
}

static void gs201_dcphy_remove(struct platform_device *pdev)
{
	struct gs201_dcphy *dcphy = platform_get_drvdata(pdev);

	debugfs_remove_recursive(dcphy->debugfs);
}

static const struct of_device_id gs201_dcphy_of_match[] = {
	{ .compatible = "google,gs201-mipi-dcphy-rx", .data = &gs201_dcphy_gs201 },
	{ .compatible = "google,zumapro-mipi-dcphy-rx", .data = &gs201_dcphy_zumapro },
	{ .compatible = "samsung,exynos2200-mipi-dcphy-rx", .data = &gs201_dcphy_exynos2200 },
	{ }
};
MODULE_DEVICE_TABLE(of, gs201_dcphy_of_match);

static struct platform_driver gs201_dcphy_driver = {
	.probe = gs201_dcphy_probe,
	.remove = gs201_dcphy_remove,
	.driver = {
		.name = "gs201-mipi-dcphy-rx",
		.of_match_table = gs201_dcphy_of_match,
	},
};
module_platform_driver(gs201_dcphy_driver);

MODULE_DESCRIPTION("Google gs201 MIPI DC-PHY receiver driver");
MODULE_LICENSE("GPL");
