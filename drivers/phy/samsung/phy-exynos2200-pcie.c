// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Exynos 2200 (s5e9925) PCIe PHY driver for channel 0
 *
 * The one-lane PHY of the SoC's first PCIe controller, which Samsung calls
 * "GEN2" and which carries the Wi-Fi chip on Galaxy S22 phones. It is the
 * PMA/PCS family of the Google zuma PHY in phy-zuma-pcie.c, with the same
 * reset block in the controller's sub-control space and the same lock bits.
 * It differs in its reference clock (the oscillator, selected in the HSI1
 * system registers, where zuma has an external PLL), in its PMU registers
 * and in a number of table values, so it is a driver of its own.
 *
 * Every register and value is from the vendor kernel for this SoC (GPL-2.0):
 * drivers/pci/controller/dwc/pcie-exynosS5E9925-rc-cal.c ("PCIe CAL
 * ver.0.5"), the ch_num == 0 branches of exynos_pcie_rc_phy_all_pwrdn(),
 * exynos_pcie_rc_phy_all_pwrdn_clear() and exynos_pcie_rc_pcie_phy_config(),
 * and drivers/pci/controller/dwc/pcie-exynos-rc.c, with what the Galaxy S22
 * stock device tree selects: chip-ver 1, max-link-speed 1, ep-device-type 5
 * (EP_QC_WIFI), pmu-offset 0x71c and pmu-offset2 0x3b20. Most PMA registers
 * have no public names, so the tables keep Samsung's raw offsets and values.
 *
 * The vendor's PHY configuration sets the controller's device type and
 * pulses its soft power reset in the middle, after the clock setup and
 * before the PMA resets. To keep that order the configuration is split:
 * power_on() does the part before, the host driver resets the controller,
 * and calibrate() does the rest.
 *
 * The PHY is in the HSI1 power domain, for which there is no driver. An
 * access to a block whose domain is off stops the SoC, so init() reads the
 * domain's status from the PMU, which is always on, and refuses to go on
 * if it is off.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/soc/samsung/exynos-pmu.h>

/*
 * Bring-up tracing, as in the zuma PHY driver: with trace=1 every step that
 * touches the hardware is logged before it happens, and the driver sleeps
 * trace_delay_ms after each line so that a reader of /dev/kmsg receives it
 * before a possible bus hang stops the CPU.
 */
static bool trace;
module_param(trace, bool, 0644);
MODULE_PARM_DESC(trace, "Log every hardware step before doing it (bring-up)");

static unsigned int trace_delay_ms = 20;
module_param(trace_delay_ms, uint, 0644);
MODULE_PARM_DESC(trace_delay_ms, "Sleep after each trace line, in ms (default 20)");

/*
 * PMU. HSI1_STATUS, bit 0 set while the domain is on: the hsi1_on and
 * hsi1_off sequences of the vendor's
 * drivers/soc/samsung/cal-if/s5e9925/pmucal/flexpmu_cal_local_s5e9925.h.
 */
#define E2200_PMU_HSI1_STATUS		0x2584
#define E2200_PMU_HSI1_STATUS_ON	BIT(0)
/* PCIE_PHY_CONTROL_MASK at the stock pmu-offset: 1 takes the PHY out of isolation */
#define E2200_PMU_PHY_CONTROL		0x071c
#define E2200_PMU_PHY_BYPASS		BIT(0)
/* PCIE_PHY_CONTROL_MASK2 at the stock pmu-offset2: "GPIO retention release" */
#define E2200_PMU_PHY_RETENTION		0x3b20
#define E2200_PMU_PHY_RETENTION_REL	GENMASK(16, 15)

/* PHY reset block, in the controller's sub-control (ELBI) space at +0x1400 */
#define E2200_PHY_RST_CMN		0x0
#define E2200_PHY_RST_INIT		0x4
#define E2200_PHY_RST_PORT		0x8

/* SOC block: "ELBI & Link clock switch TCXO to PCLK" */
#define E2200_SOC_CLK_MODE		0x4000
#define E2200_SOC_CLK_MODE_VAL		0x6

/* HSI1 system registers, the stock "sysreg" entry: PHY input clock select */
#define E2200_SYSREG_PHY_CLK		0x1050
#define E2200_SYSREG_PHY_CLK_TCXO	BIT(0)		/* 0: external PLL */
#define E2200_SYSREG_PHY_CLK_SEL	GENMASK(5, 4)	/* 0: TCXO */

/* UDBG block */
#define E2200_UDBG_LINK_CTRL		0xc800
#define E2200_UDBG_LINK_CTRL_BIT8	BIT(8)
#define E2200_UDBG_L2_CLK_GATE_ONLY	BIT(6)	/* 0: clock and power gating */
#define E2200_UDBG_L1SS_CLK_GATE_ONLY	BIT(5)	/* 0: clock and power gating */
#define E2200_UDBG_CLK_CTRL		0xc804
#define E2200_UDBG_CLK_CTRL_UNGATE	0x2
#define E2200_UDBG_CLK_CTRL_RUN		0x220
#define E2200_UDBG_C80C			0xc80c
#define E2200_UDBG_C80C_HI		GENMASK(31, 16)
#define E2200_UDBG_C80C_HI_VAL		(0x18 << 16)

/* PMA registers used outside the tables */
#define E2200_PMA_CMN_BIAS		0x000c
#define E2200_PMA_INPUT_CLK_GATE	0x032c
#define E2200_PMA_INPUT_CLK_UNGATE	0x3
#define E2200_PMA_PLL_STATUS		0x0a80
#define E2200_PMA_PLL_LOCK		BIT(0)
#define E2200_PMA_OC_STATUS		0x140c
#define E2200_PMA_OC_DONE		BIT(7)
#define E2200_PMA_CDR_STATUS		0x15c0
#define E2200_PMA_CDR_LOCK		BIT(4)

/* The CAL polls 1000 times, 15 us apart for the locks and 10 us for the OC */
#define E2200_PHY_LOCK_TIMEOUT_US	15000
#define E2200_PHY_OC_TIMEOUT_US		10000

struct e2200_pcie_phy_reg {
	u16 off;
	u32 val;
};

/* exynos_pcie_rc_phy_all_pwrdn(); the clear writes zero to the same five */
static const struct e2200_pcie_phy_reg e2200_pma_pwrdn[] = {
	{ 0x1044, 0x2a }, { 0x1048, 0xaa }, { 0x104c, 0xa8 }, { 0x1050, 0x80 },
	{ 0x185c, 0x0a },
};

/* The CAL's "Common" block, up to its first read-modify-write */
static const struct e2200_pcie_phy_reg e2200_pma_common[] = {
	{ 0x0000, 0x88 }, { 0x001c, 0x66 }, { 0x01f4, 0x00 }, { 0x0510, 0x81 },
	{ 0x0514, 0x59 }, { 0x051c, 0x11 }, { 0x062c, 0x0e }, { 0x0644, 0x22 },
	{ 0x0688, 0x03 }, { 0x06d4, 0x28 }, { 0x0788, 0x64 }, { 0x078c, 0x64 },
	{ 0x0790, 0x50 }, { 0x0794, 0x50 }, { 0x0944, 0x05 }, { 0x0948, 0x05 },
	{ 0x094c, 0x05 }, { 0x0950, 0x05 },
	/* Root complex: the reference clock is the oscillator */
	{ 0x0590, 0x00 }, { 0x07f8, 0xa0 }, { 0x0730, 0x09 },
	/* "test with no relation of CLKREQ @L1.2" */
	{ 0x0204, 0x03 },
	/* A delay of 7.68 us in L1.2 */
	{ 0x0344, 0xc0 },
};

/* After the read-modify-writes: the rest of "Common" and its "lane" part */
static const struct e2200_pcie_phy_reg e2200_pma_common2[] = {
	{ 0x0018, 0x01 },
	{ 0x0514, 0x5b }, { 0x0608, 0x0c }, { 0x060c, 0x0f }, { 0x0610, 0x0f },
	{ 0x0614, 0x0f }, { 0x0618, 0x0f }, { 0x0510, 0x80 }, { 0x0688, 0x03 },
	{ 0x0630, 0x04 }, { 0x06d0, 0x73 }, { 0x0644, 0x23 }, { 0x0624, 0x11 },
};

/* The lane's block, then the "override pre_post" pair */
static const struct e2200_pcie_phy_reg e2200_pma_lane[] = {
	{ 0x1140, 0x04 }, { 0x1144, 0x04 }, { 0x1148, 0x04 }, { 0x114c, 0x02 },
	{ 0x1150, 0x00 }, { 0x1154, 0x00 }, { 0x1158, 0x00 }, { 0x115c, 0x00 },
	{ 0x12cc, 0x1c }, { 0x12dc, 0x6c }, { 0x130c, 0x29 }, { 0x13b4, 0x2f },
	{ 0x1a64, 0x05 }, { 0x1a68, 0x05 }, { 0x1a84, 0x05 }, { 0x1a88, 0x05 },
	{ 0x1a98, 0x00 }, { 0x1a9c, 0x00 }, { 0x1aa8, 0x07 }, { 0x1ab8, 0x00 },
	{ 0x1abc, 0x00 }, { 0x1bb0, 0x03 }, { 0x1bb4, 0x03 }, { 0x1bc0, 0x06 },
	{ 0x1bc4, 0x06 }, { 0x1be8, 0x01 }, { 0x1bf8, 0x04 }, { 0x1c98, 0x00 },
	{ 0x1ca4, 0x81 },
	{ 0x1444, 0x20 }, { 0x1448, 0x10 },
};

/* The writes for ep_device_type == EP_QC_WIFI, around the common 0x580 */
static const struct e2200_pcie_phy_reg e2200_pma_qc_wifi[] = {
	{ 0x1818, 0x01 }, { 0x1808, 0x08 },
	{ 0x0580, 0x02 },
	{ 0x1b1c, 0x02 },
};

/* PCS: every write of the CAL in its order, several registers twice */
static const struct e2200_pcie_phy_reg e2200_pcs[] = {
	{ 0x154, 0x000700dd },
	{ 0x190, 0x100b0604 }, { 0x150, 0x000300d5 }, { 0x100, 0x16400000 },
	{ 0x104, 0x08600000 }, { 0x114, 0x18700000 }, { 0x178, 0x00000080 },
	{ 0x17c, 0x00000018 },
	/* "test with no relation of CLKREQ @L1.2" */
	{ 0x154, 0x000700d5 }, { 0x114, 0x18500000 }, { 0x124, 0x60700000 },
	{ 0x174, 0x00000007 }, { 0x178, 0x00000100 },
	/* Not a Broadcom endpoint */
	{ 0x17c, 0x00000010 },
	{ 0x158, 0x000640a5 }, { 0x15c, 0x000640a5 }, { 0x154, 0x000700d5 },
};

struct e2200_pcie_phy {
	struct device *dev;
	void __iomem *pma;
	void __iomem *pcs;
	void __iomem *rst;
	void __iomem *udbg;
	void __iomem *soc;
	struct regmap *pmu;
	struct regmap *sysreg;
};

static __printf(2, 3) void e2200_phy_trace(struct e2200_pcie_phy *ep,
					   const char *fmt, ...)
{
	struct va_format vaf;
	va_list args;

	if (!trace)
		return;

	va_start(args, fmt);
	vaf.fmt = fmt;
	vaf.va = &args;
	dev_info(ep->dev, "trace: %pV\n", &vaf);
	va_end(args);

	if (trace_delay_ms)
		msleep(trace_delay_ms);
}

static void e2200_pcie_phy_write_table(void __iomem *base,
				       const struct e2200_pcie_phy_reg *tbl,
				       size_t n)
{
	size_t i;

	for (i = 0; i < n; i++)
		writel(tbl[i].val, base + tbl[i].off);
}

static void e2200_pcie_phy_rmw(void __iomem *reg, u32 clr, u32 set)
{
	writel((readl(reg) & ~clr) | set, reg);
}

static bool e2200_pcie_phy_wait(struct e2200_pcie_phy *ep, const char *what,
				u32 off, u32 bit, unsigned int timeout_us)
{
	u32 val;

	e2200_phy_trace(ep, "about to poll PMA %#x for %s", off, what);

	return !readl_poll_timeout(ep->pma + off, val, val & bit, 10,
				   timeout_us);
}

/* Reads the PMU only, which is always on */
static int e2200_pcie_phy_check_domain(struct e2200_pcie_phy *ep)
{
	unsigned int val;
	int ret;

	ret = regmap_read(ep->pmu, E2200_PMU_HSI1_STATUS, &val);
	if (ret) {
		dev_err(ep->dev, "PMU read failed: %d\n", ret);
		return ret;
	}

	if (!(val & E2200_PMU_HSI1_STATUS_ON)) {
		dev_err(ep->dev,
			"the HSI1 power domain is off (PMU %#x = %#x): not touching the PHY\n",
			E2200_PMU_HSI1_STATUS, val);
		return -ENODEV;
	}

	return 0;
}

/* "HSI1 PCIe GPIO retention release", the first step of both power paths */
static int e2200_pcie_phy_retention_release(struct e2200_pcie_phy *ep)
{
	e2200_phy_trace(ep, "about to set PMU %#x bits 16:15 (GPIO retention release)",
			E2200_PMU_PHY_RETENTION);

	return regmap_update_bits(ep->pmu, E2200_PMU_PHY_RETENTION,
				  E2200_PMU_PHY_RETENTION_REL,
				  E2200_PMU_PHY_RETENTION_REL);
}

/* exynos_pcie_rc_phy_all_pwrdn() */
static int e2200_pcie_phy_pwrdn(struct e2200_pcie_phy *ep)
{
	int ret;

	ret = e2200_pcie_phy_retention_release(ep);
	if (ret)
		return ret;

	e2200_phy_trace(ep, "about to write PMA 0x1044 (a PMA access) and power the PHY down");
	e2200_pcie_phy_write_table(ep->pma, e2200_pma_pwrdn,
				   ARRAY_SIZE(e2200_pma_pwrdn));
	udelay(1);
	writel(0xff, ep->pma + 0x0208);
	udelay(1);
	writel(0x0a, ep->pma + 0x0580);
	writel(0xaa, ep->pma + 0x0928);
	/* Common bias and PLL off */
	writel(0x0a, ep->pma + E2200_PMA_CMN_BIAS);
	fsleep(1000);

	return 0;
}

/* exynos_pcie_rc_phy_all_pwrdn_clear() */
static int e2200_pcie_phy_pwrdn_clear(struct e2200_pcie_phy *ep)
{
	size_t i;
	int ret;

	ret = e2200_pcie_phy_retention_release(ep);
	if (ret)
		return ret;

	e2200_phy_trace(ep, "about to clear the PMA power-downs");
	fsleep(100);
	writel(0x02, ep->pma + 0x0580);
	writel(0x55, ep->pma + 0x0928);
	fsleep(1000);
	writel(0x00, ep->pma + E2200_PMA_CMN_BIAS);
	fsleep(1000);
	writel(0x00, ep->pma + 0x0208);
	for (i = 0; i < ARRAY_SIZE(e2200_pma_pwrdn); i++)
		writel(0, ep->pma + e2200_pma_pwrdn[i].off);
	fsleep(1000);

	return 0;
}

/*
 * exynos_pcie_rc_pcie_phy_config() up to its "device type setting": the link
 * clock switch, the PHY's input clock and its source
 */
static int e2200_pcie_phy_clock_setup(struct e2200_pcie_phy *ep)
{
	int ret;

	fsleep(100);
	writel(0x00, ep->pma + 0x01b4);
	writel(0x00, ep->pma + 0x0208);
	fsleep(10);

	e2200_phy_trace(ep, "about to write SOC 0x4000, PMA 0x32c, UDBG 0xc804 (first SOC and UDBG access)");
	writel(E2200_SOC_CLK_MODE_VAL, ep->soc + E2200_SOC_CLK_MODE);
	writel(E2200_PMA_INPUT_CLK_UNGATE, ep->pma + E2200_PMA_INPUT_CLK_GATE);
	writel(E2200_UDBG_CLK_CTRL_UNGATE, ep->udbg + E2200_UDBG_CLK_CTRL);

	e2200_phy_trace(ep, "about to select the oscillator as PHY clock (HSI1 sysreg %#x)",
			E2200_SYSREG_PHY_CLK);
	ret = regmap_update_bits(ep->sysreg, E2200_SYSREG_PHY_CLK,
				 E2200_SYSREG_PHY_CLK_TCXO,
				 E2200_SYSREG_PHY_CLK_TCXO);
	if (!ret)
		ret = regmap_update_bits(ep->sysreg, E2200_SYSREG_PHY_CLK,
					 E2200_SYSREG_PHY_CLK_SEL, 0);
	if (ret)
		dev_err(ep->dev, "system register write failed: %d\n", ret);

	return ret;
}

/* Pulse the PMA resets: asserted while 1 is written, then let go */
static void e2200_pcie_phy_pma_reset(struct e2200_pcie_phy *ep)
{
	e2200_phy_trace(ep, "about to assert the PMA resets (ELBI 0x1400-0x1408)");
	writel(1, ep->rst + E2200_PHY_RST_INIT);
	writel(1, ep->rst + E2200_PHY_RST_PORT);
	writel(1, ep->rst + E2200_PHY_RST_CMN);
	writel(0, ep->rst + E2200_PHY_RST_INIT);
	writel(0, ep->rst + E2200_PHY_RST_PORT);
	writel(0, ep->rst + E2200_PHY_RST_CMN);
}

static void e2200_pcie_phy_pma_release(struct e2200_pcie_phy *ep)
{
	e2200_phy_trace(ep, "about to release the PMA resets");
	writel(1, ep->rst + E2200_PHY_RST_INIT);
	fsleep(10);
	writel(1, ep->rst + E2200_PHY_RST_PORT);
	writel(1, ep->rst + E2200_PHY_RST_CMN);
}

/*
 * exynos_pcie_rc_pcie_phy_config() from its "pma rst assert" on, less the
 * last write (ELBI 0x1078), which the host driver does
 */
static void e2200_pcie_phy_config(struct e2200_pcie_phy *ep)
{
	bool pll, cdr, oc;

	e2200_pcie_phy_pma_reset(ep);

	e2200_phy_trace(ep, "about to write the PMA tables");
	e2200_pcie_phy_write_table(ep->pma, e2200_pma_common,
				   ARRAY_SIZE(e2200_pma_common));
	/* "test with no relation of CLKREQ @L1.2" */
	e2200_pcie_phy_rmw(ep->pma + 0x0040, GENMASK(3, 1), 0);
	e2200_pcie_phy_rmw(ep->pma + 0x0040, 0, BIT(2));
	e2200_pcie_phy_rmw(ep->pma + 0x02d4, BIT(1), 0);
	e2200_pcie_phy_rmw(ep->pma + 0x02d4, 0, BIT(1));
	e2200_pcie_phy_rmw(ep->pma + 0x0358, GENMASK(7, 0), 0x10);
	e2200_pcie_phy_write_table(ep->pma, e2200_pma_common2,
				   ARRAY_SIZE(e2200_pma_common2));
	e2200_pcie_phy_write_table(ep->pma, e2200_pma_lane,
				   ARRAY_SIZE(e2200_pma_lane));
	e2200_pcie_phy_write_table(ep->pma, e2200_pma_qc_wifi,
				   ARRAY_SIZE(e2200_pma_qc_wifi));

	e2200_phy_trace(ep, "about to write the PCS table (first PCS access)");
	e2200_pcie_phy_write_table(ep->pcs, e2200_pcs, ARRAY_SIZE(e2200_pcs));

	e2200_pcie_phy_pma_release(ep);

	/* As in the CAL: a check that times out is reported, no more */
	pll = e2200_pcie_phy_wait(ep, "PLL lock", E2200_PMA_PLL_STATUS,
				  E2200_PMA_PLL_LOCK, E2200_PHY_LOCK_TIMEOUT_US);
	cdr = e2200_pcie_phy_wait(ep, "CDR lock", E2200_PMA_CDR_STATUS,
				  E2200_PMA_CDR_LOCK, E2200_PHY_LOCK_TIMEOUT_US);
	oc = e2200_pcie_phy_wait(ep, "offset calibration", E2200_PMA_OC_STATUS,
				 E2200_PMA_OC_DONE, E2200_PHY_OC_TIMEOUT_US);
	dev_info(ep->dev, "PLL lock %d, CDR lock %d, offset calibration done %d\n",
		 pll, cdr, oc);

	e2200_phy_trace(ep, "about to set up UDBG 0xc800-0xc80c and release the clock override");
	writel(E2200_UDBG_CLK_CTRL_RUN, ep->udbg + E2200_UDBG_CLK_CTRL);
	e2200_pcie_phy_rmw(ep->udbg + E2200_UDBG_LINK_CTRL, 0,
			   E2200_UDBG_LINK_CTRL_BIT8);
	e2200_pcie_phy_rmw(ep->udbg + E2200_UDBG_C80C, E2200_UDBG_C80C_HI, 0);
	e2200_pcie_phy_rmw(ep->udbg + E2200_UDBG_C80C, 0, E2200_UDBG_C80C_HI_VAL);
	e2200_pcie_phy_rmw(ep->udbg + E2200_UDBG_LINK_CTRL,
			   E2200_UDBG_L2_CLK_GATE_ONLY, 0);
	e2200_pcie_phy_rmw(ep->udbg + E2200_UDBG_LINK_CTRL,
			   E2200_UDBG_L1SS_CLK_GATE_ONLY, 0);
	/* "Override release pll_ref_clk_reqn for input CLK un-gating" */
	writel(0, ep->pma + E2200_PMA_INPUT_CLK_GATE);
}

/* PMU: take the PHY out of isolation. Nothing puts it back. */
static int e2200_pcie_phy_bypass(struct e2200_pcie_phy *ep)
{
	unsigned int val;
	int ret;

	ret = regmap_read(ep->pmu, E2200_PMU_PHY_CONTROL, &val);
	if (ret) {
		dev_err(ep->dev, "PMU read failed: %d\n", ret);
		return ret;
	}
	dev_info(ep->dev, "PMU PHY control %#x\n", val);

	e2200_phy_trace(ep, "about to set PMU %#x bit 0 (PHY isolation off)",
			E2200_PMU_PHY_CONTROL);
	ret = regmap_update_bits(ep->pmu, E2200_PMU_PHY_CONTROL,
				 E2200_PMU_PHY_BYPASS, E2200_PMU_PHY_BYPASS);
	if (ret)
		dev_err(ep->dev, "PMU write failed: %d\n", ret);

	return ret;
}

/*
 * What exynos_pcie_rc_resumed_phydown() leaves behind at probe: the PHY out
 * of isolation and powered down. The vendor runs the whole configuration in
 * between; it is run when the link is brought up instead.
 */
static int e2200_pcie_phy_init(struct phy *phy)
{
	struct e2200_pcie_phy *ep = phy_get_drvdata(phy);
	int ret;

	ret = e2200_pcie_phy_check_domain(ep);
	if (ret)
		return ret;

	ret = e2200_pcie_phy_bypass(ep);
	if (ret)
		return ret;

	ret = e2200_pcie_phy_pwrdn(ep);
	if (ret)
		return ret;

	e2200_phy_trace(ep, "PHY out of isolation and powered down");

	return 0;
}

static int e2200_pcie_phy_power_on(struct phy *phy)
{
	struct e2200_pcie_phy *ep = phy_get_drvdata(phy);
	int ret;

	ret = e2200_pcie_phy_check_domain(ep);
	if (ret)
		return ret;

	ret = e2200_pcie_phy_pwrdn_clear(ep);
	if (ret)
		return ret;

	return e2200_pcie_phy_clock_setup(ep);
}

static int e2200_pcie_phy_calibrate(struct phy *phy)
{
	struct e2200_pcie_phy *ep = phy_get_drvdata(phy);

	e2200_pcie_phy_config(ep);

	return 0;
}

static int e2200_pcie_phy_power_off(struct phy *phy)
{
	struct e2200_pcie_phy *ep = phy_get_drvdata(phy);

	/*
	 * exynos_pcie_rc_poweroff(), for an endpoint that is not the modem.
	 * The vendor writes these two before it asserts PERST# and resets
	 * the controller; the host driver has done both when it gets here.
	 */
	e2200_phy_trace(ep, "about to write PMA 0x580 and PCS 0x150, then power the PHY down");
	writel(0x0a, ep->pma + 0x0580);
	writel(0x000300de, ep->pcs + 0x150);

	return e2200_pcie_phy_pwrdn(ep);
}

static const struct phy_ops e2200_pcie_phy_ops = {
	.init		= e2200_pcie_phy_init,
	.power_on	= e2200_pcie_phy_power_on,
	.calibrate	= e2200_pcie_phy_calibrate,
	.power_off	= e2200_pcie_phy_power_off,
	.owner		= THIS_MODULE,
};

static int e2200_pcie_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct e2200_pcie_phy *ep;
	struct phy *phy;

	ep = devm_kzalloc(dev, sizeof(*ep), GFP_KERNEL);
	if (!ep)
		return -ENOMEM;

	ep->dev = dev;

	/* Only mappings here: the PHY is not touched until phy_init() */
	ep->pma = devm_platform_ioremap_resource_byname(pdev, "pma");
	if (IS_ERR(ep->pma))
		return PTR_ERR(ep->pma);

	ep->pcs = devm_platform_ioremap_resource_byname(pdev, "pcs");
	if (IS_ERR(ep->pcs))
		return PTR_ERR(ep->pcs);

	ep->rst = devm_platform_ioremap_resource_byname(pdev, "rst");
	if (IS_ERR(ep->rst))
		return PTR_ERR(ep->rst);

	ep->udbg = devm_platform_ioremap_resource_byname(pdev, "udbg");
	if (IS_ERR(ep->udbg))
		return PTR_ERR(ep->udbg);

	ep->soc = devm_platform_ioremap_resource_byname(pdev, "soc");
	if (IS_ERR(ep->soc))
		return PTR_ERR(ep->soc);

	ep->pmu = exynos_get_pmu_regmap_by_phandle(dev->of_node,
						   "samsung,pmu-syscon");
	if (IS_ERR(ep->pmu))
		return dev_err_probe(dev, PTR_ERR(ep->pmu),
				     "failed to get the PMU regmap\n");

	ep->sysreg = syscon_regmap_lookup_by_phandle(dev->of_node,
						     "samsung,sysreg");
	if (IS_ERR(ep->sysreg))
		return dev_err_probe(dev, PTR_ERR(ep->sysreg),
				     "failed to get the HSI1 system registers\n");

	phy = devm_phy_create(dev, NULL, &e2200_pcie_phy_ops);
	if (IS_ERR(phy))
		return dev_err_probe(dev, PTR_ERR(phy), "failed to create PHY\n");

	phy_set_drvdata(phy, ep);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);

	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id e2200_pcie_phy_of_match[] = {
	{ .compatible = "samsung,exynos2200-pcie-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, e2200_pcie_phy_of_match);

static struct platform_driver e2200_pcie_phy_driver = {
	.probe	= e2200_pcie_phy_probe,
	.driver = {
		.name		= "exynos2200-pcie-phy",
		.of_match_table	= e2200_pcie_phy_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(e2200_pcie_phy_driver);

MODULE_DESCRIPTION("Samsung Exynos 2200 PCIe PHY driver");
MODULE_LICENSE("GPL");
