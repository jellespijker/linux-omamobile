// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 2200 (Galaxy S22) modem processor: the Samsung Shannon 5133AP
 * ("CP") inside the SoC, bring-up driver.
 *
 * Purpose: run the stock CP firmware far enough that the CP is ONLINE, so
 * that the GNSS core (Kepler) can be granted the shared S5520 RF chip. No
 * IPC client, no RFS, no data path.
 *
 * Radio: after INIT_END this CP switches its radio on by itself (it reports
 * PWR_PHONE_STATE "on" in an IPC notification, while cp2ap rat_mode stays
 * 0). With lpm_at_online the driver therefore sends exactly one IPC
 * message once the CP is ONLINE, PWR_PHONE_STATE EXEC LPM (what the stock
 * RIL sends for airplane mode), and requires the CP to report LPM within
 * lpm_timeout seconds; otherwise, or if the CP later reports its radio on,
 * the CP is reset. The IPC ring is only read, never consumed, exactly as
 * before (its read pointer is never written).
 *
 * This is a reduced port of the vendor CP interface (cpif "CPIF-20240119R1",
 * drivers/soc/samsung/cpif/ in the SM-S901B kernel source) plus the part of
 * the closed boot daemon (cbd "CBD-V3-20220120R1") that loads the images,
 * done in the kernel so that no Android userspace is needed:
 *
 *  1. power:  pmucal cp_init (cal-if/s5e9925/pmucal/pmucal_cp_s5e9925.h),
 *             preceded by cp_disable_dump_pc_no_pg, as power_on_cp() does.
 *  2. load:   SMC 0x82000700 mode 2 (CP_BOOT_RE_INIT), then the images of
 *             the radio partition's TOC (TOC, BOOT, MAIN, VSS) and the NV
 *             file copied into the CP carve-out at their TOC offsets, as
 *             cbd's load_cp_image_by_stage() stages 0-4 (IOCTL_LOAD_CP_IMAGE).
 *  3. auth:   SMC 0x82000700 modes 7 (TOC), 0xc (VSS) and 0 | cp_base
 *             (BOOT+MAIN), each between SSS clock SMCs 0x82001011 0/1,
 *             as shmem_security_request() with cbd's arguments.
 *  4. release: init_control_messages(), link_start_normal_boot()'s BOOT
 *             magic, AP2CP_CFG = 1, wait for the CP bootloader's cp_status,
 *             then ap_status and pda_active (start_normal_boot()).
 *  5. online: cbd's two boot handshake words on the boot channel (0x900D,
 *             answer 0xA00D; 0x9F00, answer 0xAF00), then INIT_START ->
 *             SBD descriptors + PIF_INIT_DONE, PHONE_START -> ONLINE
 *             (cmd_init_start_handler(), cmd_phone_start_handler()).
 *
 * Every call into the secure world is listed above; there are no others
 * (the optional CP_CTRL_S path and CP_BOOT_EXT_BAAW are off by default and
 * are also vendor calls, see the module parameters).
 *
 * Memory, from the stock device tree (cp_shmem) and the CP image's own map:
 * CP region at cp_rmem (0x8_8000_0000, the CP sees it at 0x40000000), VSS
 * at +0xd000000; IPC region at cp_rmem1 (0x8_9000_0000, 8 MiB). The CP
 * region is secure once the CP is authenticated: it is unmapped before the
 * first signature check and never touched again.
 *
 * Safety: nothing is touched at probe. The module has no device table, so
 * it is never loaded by itself. Once the CP is powered the module cannot be
 * unloaded (reboot instead), system sleep is held off unless allow_sleep
 * is set (then the stock pda_active handshake runs around each sleep and the
 * mailbox wakes the AP), and the CP is reset at shutdown as stock does.
 * Writing "off" to "stage" resets the CP (power_off_cp()); it cannot be
 * powered again in the same boot. The NV file is a RAM copy the user provides;
 * this driver never writes any partition.
 */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/crc32.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

/* PMU (0x15860000) CP registers, pmucal_cp_s5e9925.h and modem_ctrl_s5000ap.c */
#define CP_PMU_CONFIGURATION	0x3900
#define CP_PMU_STATUS		0x3904
#define CP_PMU_CTRL_NS		0x3910
#define CP_PMU_CTRL_S		0x3914
#define CP_PMU_OUT		0x3920
#define CP_PMU_IN		0x3924
#define CP_PMU_INT_IN		0x3930
#define CP_PMU_INT_EN		0x3934
#define CP_PMU_INT_TYPE		0x3938
#define CP_PMU_INT_DIR		0x393c
#define CP_PMU_V_PWREN		0x3ef0
/* PMUCAL_SET_BIT_ATOMIC: write the bit number to offset | 0xc000 */
#define CP_PMU_SET_BIT_ATOMIC	0xc000
#define CP_PMU_WAIT_US		200000	/* pmucal_rae_wait(): 1 us polls */

/* SMCs, modem_v1.h, modem_prj.h, link_device.c, pmucal_cp.h */
#define CP_SMC_ID		0x82000700
#define CP_SMC_ID_CLK		0x82001011
#define CP_SSS_CLK_ENABLE	0
#define CP_SSS_CLK_DISABLE	1
#define CP_BOOT_MODE_NORMAL	0
#define CP_BOOT_RE_INIT		2
#define CP_BOOT_MODE_MANUAL	7
#define CP_CHECK_CONTINUE	8	/* MODE_CP_CHECK_CONTINUE */
#define CP_BOOT_EXT_BAAW	11
#define CP_BOOT_MODE_VSS	12
#define CP_SMC_READ_CTRL	3	/* pmucal_cp.h READ_CTRL */
#define CP_SMC_WRITE_CTRL	4	/* pmucal_cp.h WRITE_CTRL */
#define CP_SMC_CTRL_S		0	/* enum cp_control */
#define CP_CHECK_SIGN_NOT_FINISH 0x100
#define CP_SMC_MAX_TRY		0x1000

/* CP mailbox (0x15940000), mcu_ipc_priv.h and stock cp_irq_0 sfr <0 16 0x14 0> */
#define MBOX_INTGR0		0x08
#define MBOX_INTCR0		0x0c
#define MBOX_INTMR0		0x10
#define MBOX_INTSR0		0x14
#define MBOX_RX_SHIFT		16
#define MBOX_RX_MASK		GENMASK(31, 16)
#define MBOX_TX_GR		(MBOX_INTGR0 + 0x14)
/* stock cpif node: mif,int_ap2cp_* and mif,irq_cp2ap_* */
#define INT_AP2CP_MSG		0
#define INT_AP2CP_WAKEUP	1
#define INT_AP2CP_ACTIVE	3
#define IRQ_CP2AP_MSG		0
#define IRQ_CP2AP_ACTIVE	3

/* Commands, link_device_memory.h */
#define MASK_INT_VALID		0x0080
#define MASK_CMD_VALID		0x0040
#define MASK_CMD_FIELD		0x003f
#define CMD_INIT_START		0x01
#define CMD_INIT_END		0x02
#define CMD_PHONE_START		0x08
#define CMD_CRASH_RESET		0x07
#define CMD_CRASH_EXIT		0x09
#define CMD_PIF_INIT_DONE	0x0d
#define CP_CMD(c)		(MASK_INT_VALID | MASK_CMD_VALID | (c))

/* The CP carve-outs, stock cp_shmem regions and the CP image's memory map */
#define CP_RGN_SIZE		0x0d800000	/* cp_rmem */
#define CP_VSS_OFFSET		0x0d000000
#define CP_VSS_RGN_SIZE		0x00800000
#define CP_BASE_ON_CP		0x40000000	/* TOC m_off of BOOT */
#define IPC_RGN_SIZE		0x00800000	/* cp_rmem1, first 8 MiB */

/* IPC region layout, stock cpif node */
#define IPC_MAGIC		0x00
#define IPC_MEM_ACCESS		0x04
#define IPC_FMT_HEAD_TAIL	0x10
#define IPC_RAW_HEAD_TAIL	0x20
#define IPC_RAW_BUFFER		0x3000
#define IPC_RAW_TXQ_SIZE	0x1fd000
#define IPC_RAW_RXQ_SIZE	0x200000
#define IPC_OFF_CMSG		0x60
#define IPC_OFF_SRINFO		0x64
#define IPC_OFF_CLK_TABLE	0x68
#define IPC_OFF_BUFF_DESC	0x6c
#define IPC_OFF_CAPABILITY	0x70
#define IPC_CAPABILITY		0xa0	/* AP part 0, CP part 0, AP part 1, CP part 1 */
#define IPC_CMSG		0xc0
#define IPC_AP2CP_MSG		(IPC_CMSG + 0x00)
#define IPC_CP2AP_MSG		(IPC_CMSG + 0x04)
#define IPC_AP2CP_STATUS	(IPC_CMSG + 0x08)
#define IPC_CP2AP_STATUS	(IPC_CMSG + 0x0c)
#define IPC_AP2CP_KTIME_SEC	(IPC_CMSG + 0x38)
#define IPC_AP2CP_KTIME_USEC	(IPC_CMSG + 0x3c)
#define IPC_CLK_TABLE		0x200
#define IPC_SBD_DESC		0x800	/* buff_desc_offset, DESC_RGN_OFFSET */
#define IPC_SBD_BUFF		0x10000	/* BUFF_RGN_OFFSET */
#define IPC_SRINFO		0xf800
#define IPC_BOOTLOG		0x7ff000	/* the CP bootloader's text log */
#define IPC_BOOTLOG_SIZE	0x1000

#define MEM_BOOT_MAGIC		0x424f4f54	/* "BOOT" */
#define MEM_IPC_MAGIC		0xaa

/* ap2cp/cp2ap united status fields, stock cpif node sbi_* */
#define SBI_CP_STATUS		GENMASK(4, 1)
#define SBI_AP_STATUS		BIT(1)
#define SBI_PDA_ACTIVE		BIT(5)
#define SBI_LTE_ACTIVE		BIT(5)
#define SBI_SYS_REV		GENMASK(13, 6)
#define SBI_DS_DET		GENMASK(15, 14)
#define SBI_BTL_EXT		BIT(18)
#define SBI_RAT_MODE		GENMASK(31, 26)

/* SIPC5 link header on the boot channel, include/sipc5.h */
#define SIPC5_START		0xf8
#define SIPC5_PADDING		0x04
#define SIPC5_EXT_FIELD		0x02
#define SIPC5_HDR_LEN		4
#define CP_BOOT_CH		0xd7	/* umts_boot0, iod,ch */
#define UDL_HANDSHAKE		0x900d
#define UDL_FINISH		0x9f00
#define UDL_RESP(req)		((req) + 0x1000)

/* SBD, include/sbd.h; layout checked against the stock print_sbd_config */
#define SBD_MAX_IDS		32
#define SBD_VERSION		1

struct cp_sbd_rb_desc {
	u16 ch;
	u16 reserved;
	u16 direction;
	u16 signaling;
	u32 sig_mask;
	u16 length;
	u16 id;
	u16 buff_size;
	u16 payload_offset;
} __packed;

struct cp_sbd_rb_ch {
	u32 rb_desc_offset;
	u32 buff_pos_array_offset;
} __packed;

struct cp_sbd_global_desc {
	u32 version;
	u32 num_channels;
	u32 rpwp_array_offset;
	struct cp_sbd_rb_ch rb_ch[SBD_MAX_IDS][2];
	struct cp_sbd_rb_desc rb_desc[SBD_MAX_IDS][2];
} __packed;

/*
 * The link channels, in the order init_ctrl_tables() makes them from the
 * stock io devices: {ch, UL buffers, UL size, DL buffers, DL size}.
 */
static const u16 cp_sbd_links[][5] = {
	{  35,  16, 2048,   16, 2048 },	/* umts_cass */
	{ 235,  16, 4096,   32, 4096 },	/* umts_ipc0 */
	{ 236,  16, 4096,   32, 4096 },	/* umts_ipc1 */
	{ 245,  16, 2048,  512, 2048 },	/* umts_rfs0 */
	{   1,  32, 2048,   64, 2048 },	/* umts_csd */
	{  25,  16, 2048,   16, 2048 },	/* umts_router */
	{  28,  16, 2048,  128, 2048 },	/* umts_dm0 */
	{ 244,  16, 2048,   32, 2048 },	/* ipc_loopback0 */
	{  10, 256, 2048, 1024, 2048 },	/* multipdp_hiprio */
	{  11, 512, 2048, 1024, 2048 },	/* multipdp */
};

#define SBD_NUM_CH	ARRAY_SIZE(cp_sbd_links)

/* The CP clock tables the AP hands over, stock ECT as printed by cpif */
static const u32 cp_clk_mif[] = { 421000, 546000, 676000, 845000, 1014000,
	1352000, 1539000, 1716000, 2028000, 2288000, 2535000, 2730000, 3172000 };
static const u32 cp_clk_cp_cpu[] = { 200000, 327000, 400000, 450000, 491000,
	670000, 800000, 983000, 1100000, 1350000, 1500000, 1650000, 1800000,
	1950000 };
static const u32 cp_clk_cp[] = { 246000, 492000, 656000 };
static const u32 cp_clk_cp_em[] = { 246000, 492000, 656000 };
static const u32 cp_clk_cp_mcw[] = { 983040, 1966080, 3300000, 6600000 };

/* The radio image's table of contents, shm_ipc.c struct cp_toc */
struct cp_toc {
	char name[12];
	__le32 img_offset;
	__le32 mem_offset;
	__le32 size;
	__le32 crc;
	__le32 reserved;
} __packed;

enum cp_toc_idx { TOC_TOC, TOC_BOOT, TOC_MAIN, TOC_VSS, TOC_NV, TOC_NUM };
static const char * const cp_toc_names[TOC_NUM] = { "TOC", "BOOT", "MAIN",
						    "VSS", "NV" };

enum cp_stage {
	CP_OFF,
	CP_POWERED,
	CP_LOADED,
	CP_AUTHED,
	CP_RELEASED,
	CP_BOOTING,	/* handshake done, waiting for INIT_START/PHONE_START */
	CP_ONLINE,
	CP_CRASHED,
	CP_FAILED,
	CP_STOPPED,	/* reset by "off" or the radio guard; no re-power */
};

static const char * const cp_stage_names[] = {
	[CP_OFF] = "off",
	[CP_POWERED] = "power",
	[CP_LOADED] = "load",
	[CP_AUTHED] = "auth",
	[CP_RELEASED] = "release",
	[CP_BOOTING] = "booting",
	[CP_ONLINE] = "online",
	[CP_CRASHED] = "crashed",
	[CP_FAILED] = "failed",
	[CP_STOPPED] = "off-stopped",
};

static char *fw_name = "r0s-modem/modem.bin";
module_param(fw_name, charp, 0444);
MODULE_PARM_DESC(fw_name, "Radio image (the radio partition or the stock modem.bin), firmware path");

static char *nv_name = "r0s-modem/nv_data.bin";
module_param(nv_name, charp, 0444);
MODULE_PARM_DESC(nv_name, "RAM copy of efs nv_data.bin (1 MiB), firmware path");

static bool init_end;
module_param(init_end, bool, 0644);
MODULE_PARM_DESC(init_end, "After PHONE_START write the clock table and send INIT_END (stock: once RIL opens ipc0+rfs0)");

static bool ext_baaw;
module_param(ext_baaw, bool, 0444);
MODULE_PARM_DESC(ext_baaw, "After RE_INIT, open the packet processor window with SMC mode 11 (stock: yes; unused here)");

static bool ctrl_s_smc;
module_param(ctrl_s_smc, bool, 0444);
MODULE_PARM_DESC(ctrl_s_smc, "Write CP_CTRL_S through SMC 0x82000700 WRITE_CTRL instead of the PMU regmap");

static bool radio_guard = true;
module_param(radio_guard, bool, 0644);
MODULE_PARM_DESC(radio_guard, "Reset the CP if it ever reports a radio access technology (cp2ap rat_mode != 0)");

static bool allow_sleep;
module_param(allow_sleep, bool, 0444);
MODULE_PARM_DESC(allow_sleep, "Let the system sleep with the CP up: stock pda_active handshake, mailbox as wake source (default: hold sleep off)");

static bool poweroff_at_shutdown = true;
module_param(poweroff_at_shutdown, bool, 0444);
MODULE_PARM_DESC(poweroff_at_shutdown, "Reset the CP at reboot/shutdown, as stock's power_off_cp()");

static bool lpm_at_online = true;
module_param(lpm_at_online, bool, 0444);
MODULE_PARM_DESC(lpm_at_online, "At ONLINE send PWR_PHONE_STATE LPM (radio off) once and reset the CP unless it reports LPM (needs init_end=1)");

static unsigned int lpm_timeout = 15;
module_param(lpm_timeout, uint, 0444);
MODULE_PARM_DESC(lpm_timeout, "Seconds to wait for the CP to report LPM after the request");

static unsigned int lpm_ready_timeout = 60;
module_param(lpm_ready_timeout, uint, 0444);
MODULE_PARM_DESC(lpm_ready_timeout, "Seconds to wait after INIT_END for the CP's IPC to come up (cp_active and PWR_PHONE_PWR_UP or a radio-state report) before the LPM request");

struct cp_dev {
	struct device *dev;
	struct regmap *pmu;
	void __iomem *mbox;
	void __iomem *ap2cp_cfg;
	void __iomem *ipc;		/* IPC region, uncached */
	phys_addr_t cp_phys;
	phys_addr_t ipc_phys;
	int irq_mbox;
	bool mbox_irq_on;
	int irq_wdt;
	bool wdt_enabled;

	struct mutex lock;		/* stage changes */
	enum cp_stage stage;
	bool module_held;
	bool powered_once;
	bool irq_wake_on;

	struct cp_toc toc[TOC_NUM];
	struct completion init_start;
	struct completion phone_start;
	struct work_struct cmd_work;
	struct delayed_work guard_work;
	spinlock_t cmd_lock;		/* pending_cmds, from the mailbox IRQ */
	u32 pending_cmds;		/* bitmap of received commands */

	/* counters for status */
	unsigned int n_mbox_irq;
	unsigned int n_cmd[64];
	unsigned int n_bad_int;
	unsigned int n_active_irq;
	unsigned int n_wdt;
	u32 cp_caps[2];
	u32 udl_resp[2];

	/* the radio-off request and what the CP reports (IPC ring 235) */
	bool lpm_sent;
	bool lpm_ok;
	bool ipc_full_logged;
	u16 lpm_idx;			/* DL slots before the request */
	u16 lpm_ok_idx;			/* DL slot of the confirming report */
	int radio_state;		/* last PWR_PHONE_STATE byte, -1 none */
	int lpm_gen_code;		/* GEN_PHONE_RES code for it, -1 none */
	s64 smc_ret[5];			/* re_init, toc, vss, main, ext_baaw */
};

/* ---- secure world ------------------------------------------------------ */

static unsigned long cp_smc(unsigned long fid, unsigned long a1,
			    unsigned long a2, unsigned long a3)
{
	struct arm_smccc_res res;

	arm_smccc_smc(fid, a1, a2, a3, 0, 0, 0, 0, &res);
	return res.a0;
}

/* shmem_security_request() with CONFIG_CP_SECURE_BOOT */
static long cp_security_request(struct cp_dev *cp, unsigned long mode,
				unsigned long p2, unsigned long p3)
{
	unsigned int tries = 0;
	long ret;

	cp_smc(CP_SMC_ID_CLK, CP_SSS_CLK_ENABLE, 0, 0);
	dev_info(cp->dev, "security request mode=%#lx param2=%#lx param3=%#lx\n",
		 mode, p2, p3);
	ret = (int)cp_smc(CP_SMC_ID, mode, p2, p3);
	while (ret == CP_CHECK_SIGN_NOT_FINISH && tries < CP_SMC_MAX_TRY) {
		tries++;
		ret = (int)cp_smc(CP_SMC_ID, CP_CHECK_CONTINUE, 0, 0);
	}
	cp_smc(CP_SMC_ID_CLK, CP_SSS_CLK_DISABLE, 0, 0);
	if (tries >= CP_SMC_MAX_TRY)
		dev_err(cp->dev, "signature check did not finish\n");
	dev_info(cp->dev, "security request mode=%#lx: return %ld (%u continues)\n",
		 mode, ret, tries);
	return ret;
}

/* ---- PMU ---------------------------------------------------------------- */

static int cp_pmu_wait(struct cp_dev *cp, u32 reg, u32 mask, u32 val)
{
	u32 v;
	int err;

	err = regmap_read_poll_timeout(cp->pmu, reg, v, (v & mask) == val, 1,
				       CP_PMU_WAIT_US);
	if (err)
		dev_err(cp->dev, "PMU %#x = %#x, waited for %#x/%#x\n", reg, v,
			val, mask);
	return err;
}

static bool cp_pmu_is_on(struct cp_dev *cp)
{
	u32 st = 0;

	regmap_read(cp->pmu, CP_PMU_STATUS, &st);
	return st & BIT(0);
}

static void cp_pmu_set_ctrl_s_bit3(struct cp_dev *cp)
{
	unsigned long lo, hi, v;

	if (!ctrl_s_smc) {
		regmap_update_bits(cp->pmu, CP_PMU_CTRL_S, BIT(3), BIT(3));
		return;
	}
	/* pmucal_smc_write() with a partial mask: read both halves, merge */
	lo = cp_smc(CP_SMC_ID, CP_SMC_READ_CTRL, 0, CP_SMC_CTRL_S);
	hi = cp_smc(CP_SMC_ID, CP_SMC_READ_CTRL, 1, CP_SMC_CTRL_S);
	if ((lo & 0xffff) || (hi & 0xffff)) {
		dev_err(cp->dev, "CP_CTRL_S SMC read failed: %#lx %#lx\n", lo, hi);
		return;
	}
	v = ((((hi >> 16) & 0xffff) << 16) | ((lo >> 16) & 0xffff)) | BIT(3);
	if (cp_smc(CP_SMC_ID, CP_SMC_WRITE_CTRL, v, CP_SMC_CTRL_S))
		dev_err(cp->dev, "CP_CTRL_S SMC write failed\n");
}

/* cp_disable_dump_pc_no_pg + cp_init */
static int cp_pmu_init(struct cp_dev *cp)
{
	int err;

	regmap_update_bits(cp->pmu, CP_PMU_OUT, BIT(16), 0);
	cp_pmu_set_ctrl_s_bit3(cp);
	regmap_update_bits(cp->pmu, CP_PMU_CONFIGURATION, BIT(0), BIT(0));
	err = cp_pmu_wait(cp, CP_PMU_STATUS, BIT(0), BIT(0));
	if (err)
		return err;
	return cp_pmu_wait(cp, CP_PMU_IN, BIT(4), BIT(4));
}

/* cp_disable_dump_pc_no_pg + cp_reset_assert */
static int cp_pmu_reset_assert(struct cp_dev *cp)
{
	static const u32 pwren_bits[] = { 14, 15, 16 };
	int i;

	regmap_update_bits(cp->pmu, CP_PMU_OUT, BIT(16), 0);
	for (i = 0; i < ARRAY_SIZE(pwren_bits); i++) {
		regmap_write(cp->pmu, CP_PMU_V_PWREN | CP_PMU_SET_BIT_ATOMIC,
			     pwren_bits[i]);
		usleep_range(1000, 1100);	/* pmucal PMUCAL_DELAY 0x3e8 us */
	}
	regmap_update_bits(cp->pmu, CP_PMU_INT_EN, BIT(3), 0);
	regmap_update_bits(cp->pmu, CP_PMU_INT_EN, BIT(5), 0);
	regmap_update_bits(cp->pmu, CP_PMU_CONFIGURATION, BIT(0), 0);
	return cp_pmu_wait(cp, CP_PMU_STATUS, BIT(0), 0);
}

/* ---- mailbox ------------------------------------------------------------ */

static void cp_mbox_send(struct cp_dev *cp, unsigned int num)
{
	writel(BIT(num), cp->mbox + MBOX_TX_GR);
}

static void cp_send_cmd(struct cp_dev *cp, u16 cmd)
{
	writel(CP_CMD(cmd), cp->ipc + IPC_AP2CP_MSG);
	/* the message word before the mailbox interrupt that announces it */
	wmb();
	cp_mbox_send(cp, INT_AP2CP_MSG);
}

static irqreturn_t cp_mbox_irq(int irq, void *data)
{
	struct cp_dev *cp = data;
	u32 stat, msg;
	unsigned long flags;

	stat = readl(cp->mbox + MBOX_INTSR0) & MBOX_RX_MASK;
	stat &= ~readl(cp->mbox + MBOX_INTMR0);
	if (!stat)
		return IRQ_NONE;
	writel(stat, cp->mbox + MBOX_INTCR0);
	cp->n_mbox_irq++;

	if (stat & BIT(IRQ_CP2AP_ACTIVE + MBOX_RX_SHIFT))
		cp->n_active_irq++;

	if (stat & BIT(IRQ_CP2AP_MSG + MBOX_RX_SHIFT)) {
		msg = readl(cp->ipc + IPC_CP2AP_MSG) & 0xffff;
		if ((msg & MASK_INT_VALID) && (msg & MASK_CMD_VALID)) {
			u32 cmd = msg & MASK_CMD_FIELD;

			cp->n_cmd[cmd]++;
			spin_lock_irqsave(&cp->cmd_lock, flags);
			cp->pending_cmds |= BIT(cmd & 31);
			spin_unlock_irqrestore(&cp->cmd_lock, flags);
			schedule_work(&cp->cmd_work);
		} else {
			/* data or ack interrupts: nothing here consumes them */
			cp->n_bad_int++;
		}
	}
	return IRQ_HANDLED;
}

static irqreturn_t cp_wdt_irq(int irq, void *data)
{
	struct cp_dev *cp = data;
	u32 int_in = 0;

	disable_irq_nosync(irq);
	cp->wdt_enabled = false;
	cp->n_wdt++;
	regmap_read(cp->pmu, CP_PMU_INT_IN, &int_in);
	dev_err(cp->dev, "CP watchdog / reset request (CP_INT_IN %#x)\n", int_in);
	cp->stage = CP_CRASHED;
	complete_all(&cp->phone_start);
	return IRQ_HANDLED;
}

/* ---- IPC region --------------------------------------------------------- */

static u32 ipc_rd(struct cp_dev *cp, u32 off)
{
	return readl(cp->ipc + off);
}

static void ipc_wr(struct cp_dev *cp, u32 off, u32 val)
{
	writel(val, cp->ipc + off);
}

static void ipc_update(struct cp_dev *cp, u32 off, u32 mask, u32 val)
{
	u32 v = ipc_rd(cp, off);

	ipc_wr(cp, off, (v & ~mask) | (val & mask));
}

/* init_info_region() + init_control_messages() */
static void cp_init_info_region(struct cp_dev *cp)
{
	int i;

	ipc_wr(cp, IPC_OFF_CMSG, IPC_CMSG);
	ipc_wr(cp, IPC_OFF_SRINFO, IPC_SRINFO);
	ipc_wr(cp, IPC_OFF_CLK_TABLE, IPC_CLK_TABLE);
	ipc_wr(cp, IPC_OFF_BUFF_DESC, IPC_SBD_DESC);
	ipc_wr(cp, IPC_OFF_CAPABILITY, IPC_CAPABILITY);

	ipc_wr(cp, IPC_AP2CP_STATUS, 0);
	ipc_wr(cp, IPC_CP2AP_STATUS, 0);
	ipc_wr(cp, IPC_AP2CP_MSG, 0);
	ipc_wr(cp, IPC_CP2AP_MSG, 0);
	for (i = 0; i < 4; i++)
		ipc_wr(cp, IPC_CAPABILITY + 4 * i, 0);

	/*
	 * Stock values: btl.extension_enabled 1, ds_det 1 (ds_detect 2),
	 * hw_rev 0. ap2cp_united_status 0x00044000, as stock printed.
	 */
	ipc_update(cp, IPC_AP2CP_STATUS, SBI_BTL_EXT, SBI_BTL_EXT);
	ipc_update(cp, IPC_AP2CP_STATUS, SBI_DS_DET,
		   FIELD_PREP(SBI_DS_DET, 1));
	ipc_update(cp, IPC_AP2CP_STATUS, SBI_SYS_REV, 0);
}

/* init_legacy_link() */
static void cp_init_legacy_link(struct cp_dev *cp)
{
	int i;

	ipc_wr(cp, IPC_MAGIC, 0);
	ipc_wr(cp, IPC_MEM_ACCESS, 0);
	for (i = 0; i < 4; i++) {
		ipc_wr(cp, IPC_FMT_HEAD_TAIL + 4 * i, 0);
		ipc_wr(cp, IPC_RAW_HEAD_TAIL + 4 * i, 0);
	}
	ipc_wr(cp, IPC_MAGIC, MEM_IPC_MAGIC);
	ipc_wr(cp, IPC_MEM_ACCESS, 1);
}

/* write_clk_table_to_shmem() */
static void cp_write_clk_table(struct cp_dev *cp)
{
	static const struct { char name[4]; const u32 *f; u32 n; } t[] = {
		{ "MIF",  cp_clk_mif,    ARRAY_SIZE(cp_clk_mif) },
		{ "CP_C", cp_clk_cp_cpu, ARRAY_SIZE(cp_clk_cp_cpu) },
		{ "CP",   cp_clk_cp,     ARRAY_SIZE(cp_clk_cp) },
		{ "CP_E", cp_clk_cp_em,  ARRAY_SIZE(cp_clk_cp_em) },
		{ "CP_M", cp_clk_cp_mcw, ARRAY_SIZE(cp_clk_cp_mcw) },
	};
	u32 off = IPC_CLK_TABLE, data;
	int i, j;

	memcpy_toio(cp->ipc + off, "CT1", 4);
	ipc_wr(cp, off + 4, ARRAY_SIZE(t));
	for (i = 0; i < ARRAY_SIZE(t); i++) {
		memcpy_toio(cp->ipc + off + 8 + 8 * i, t[i].name, 4);
		ipc_wr(cp, off + 12 + 8 * i, t[i].n);
	}
	data = off + 8 + 8 * ARRAY_SIZE(t);
	for (i = 0; i < ARRAY_SIZE(t); i++)
		for (j = 0; j < t[i].n; j++, data += 4)
			ipc_wr(cp, data, t[i].f[j]);
}

/* create_sbd_mem_map() + init_sbd_link(), the shared-memory part only */
static int cp_init_sbd(struct cp_dev *cp)
{
	u32 g = IPC_SBD_DESC;
	u32 rpwp = g + sizeof(struct cp_sbd_global_desc);
	u32 cell = rpwp + 2 * 2 * 2 * SBD_NUM_CH;
	u32 buff = IPC_SBD_BUFF;
	u32 i, dir, idx;

	memset_io(cp->ipc + IPC_SBD_DESC, 0, IPC_SBD_BUFF - IPC_SBD_DESC);
	ipc_wr(cp, g + offsetof(struct cp_sbd_global_desc, version), SBD_VERSION);
	ipc_wr(cp, g + offsetof(struct cp_sbd_global_desc, num_channels),
	       SBD_NUM_CH);
	ipc_wr(cp, g + offsetof(struct cp_sbd_global_desc, rpwp_array_offset),
	       rpwp);

	for (i = 0; i < SBD_NUM_CH; i++) {
		for (dir = 0; dir < 2; dir++) {
			u32 len = cp_sbd_links[i][1 + 2 * dir];
			u32 size = cp_sbd_links[i][2 + 2 * dir];
			u32 pos = cell, d, c;

			cell += len * 8;	/* buff_pos_array + buff_len_array */
			for (idx = 0; idx < len; idx++) {
				ipc_wr(cp, pos + 4 * idx, buff + idx * size);
				ipc_wr(cp, pos + 4 * (len + idx), 0);
			}
			buff += len * size;

			d = g + offsetof(struct cp_sbd_global_desc, rb_desc) +
			    (i * 2 + dir) * sizeof(struct cp_sbd_rb_desc);
			writew(cp_sbd_links[i][0], cp->ipc + d + 0);
			writew(0, cp->ipc + d + 2);
			writew(dir, cp->ipc + d + 4);
			writew(1, cp->ipc + d + 6);
			writel(MASK_INT_VALID | 0x1, cp->ipc + d + 8);
			writew(len, cp->ipc + d + 12);
			writew(i, cp->ipc + d + 14);
			writew(size, cp->ipc + d + 16);
			writew(0, cp->ipc + d + 18);

			c = g + offsetof(struct cp_sbd_global_desc, rb_ch) +
			    (i * 2 + dir) * sizeof(struct cp_sbd_rb_ch);
			ipc_wr(cp, c, d);
			ipc_wr(cp, c + 4, pos);
		}
	}
	if (cell > IPC_SRINFO || buff > IPC_BOOTLOG) {
		dev_err(cp->dev, "SBD layout overflow: desc %#x buffers %#x\n",
			cell, buff);
		return -ENOSPC;
	}
	dev_info(cp->dev, "SBD: %zu channels, rpwp %u, cells end %u, buffers end %u\n",
		 SBD_NUM_CH, rpwp, cell, buff);
	return 0;
}

/* ---- legacy boot channel ------------------------------------------------- */

static int cp_boot_send(struct cp_dev *cp, u32 word)
{
	u32 qs = IPC_RAW_TXQ_SIZE;
	u32 in = ipc_rd(cp, IPC_RAW_HEAD_TAIL + 0);
	u32 out = ipc_rd(cp, IPC_RAW_HEAD_TAIL + 4);
	u8 frame[8];
	u32 space, i;

	if (in >= qs || out >= qs)
		return -EIO;
	space = (out > in) ? out - in - 1 : qs - in + out - 1;
	if (space < sizeof(frame))
		return -ENOSPC;

	frame[0] = SIPC5_START | SIPC5_PADDING;
	frame[1] = CP_BOOT_CH;
	put_unaligned_le16(sizeof(frame), &frame[2]);
	put_unaligned_le32(word, &frame[4]);
	for (i = 0; i < sizeof(frame); i++)
		writeb(frame[i], cp->ipc + IPC_RAW_BUFFER + (in + i) % qs);
	/* the frame before the head that hands it to the CP */
	wmb();
	ipc_wr(cp, IPC_RAW_HEAD_TAIL + 0, (in + sizeof(frame)) % qs);
	return 0;
}

static u8 cp_rxq_byte(struct cp_dev *cp, u32 pos)
{
	return readb(cp->ipc + IPC_RAW_BUFFER + IPC_RAW_TXQ_SIZE +
		     pos % IPC_RAW_RXQ_SIZE);
}

/* Read the next boot-channel word from the RAW RX queue. */
static int cp_boot_recv(struct cp_dev *cp, u32 *word, unsigned int timeout_ms)
{
	unsigned long end = jiffies + msecs_to_jiffies(timeout_ms);
	u32 qs = IPC_RAW_RXQ_SIZE;

	do {
		u32 in = ipc_rd(cp, IPC_RAW_HEAD_TAIL + 8);
		u32 out = ipc_rd(cp, IPC_RAW_HEAD_TAIL + 12);

		if (in >= qs || out >= qs)
			return -EIO;
		while (in != out) {
			u32 avail = (in - out + qs) % qs;
			u8 cfg = cp_rxq_byte(cp, out);
			u8 ch = cp_rxq_byte(cp, out + 1);
			u32 len = cp_rxq_byte(cp, out + 2) |
				  cp_rxq_byte(cp, out + 3) << 8;
			u32 hdr = SIPC5_HDR_LEN, total, i;

			/* the frame header after the head that announced it */
			rmb();
			if ((cfg & SIPC5_START) != SIPC5_START) {
				dev_err(cp->dev, "boot rx: bad frame start %#x at %u\n",
					cfg, out);
				return -EPROTO;
			}
			if (cfg & SIPC5_EXT_FIELD)
				hdr = 6;	/* EXT_LEN or CTL field */
			total = len;
			if ((cfg & SIPC5_PADDING) && (len & 7))
				total += 8 - (len & 7);
			if (len < hdr || total > avail) {
				dev_err(cp->dev, "boot rx: frame len %u, %u queued\n",
					len, avail);
				return -EPROTO;
			}
			if (ch == CP_BOOT_CH && len - hdr == 4) {
				u32 w = 0;

				for (i = 0; i < 4; i++)
					w |= cp_rxq_byte(cp, out + hdr + i) << (8 * i);
				*word = w;
				ipc_wr(cp, IPC_RAW_HEAD_TAIL + 12, (out + total) % qs);
				return 0;
			}
			dev_info(cp->dev, "boot rx: skipped frame cfg %#x ch %u len %u\n",
				 cfg, ch, len);
			out = (out + total) % qs;
			ipc_wr(cp, IPC_RAW_HEAD_TAIL + 12, out);
		}
		usleep_range(1000, 2000);
	} while (time_before(jiffies, end));
	return -ETIMEDOUT;
}

/* std_udl_req_resp(): write one word, expect req + 0x1000 back */
static int cp_udl_req_resp(struct cp_dev *cp, u32 req, u32 *resp)
{
	int err;

	err = cp_boot_send(cp, req);
	if (err)
		return err;
	err = cp_boot_recv(cp, resp, 3000);
	dev_info(cp->dev, "boot handshake %#06x -> %#x (%d)\n", req,
		 err ? 0 : *resp, err);
	if (err)
		return err;
	return *resp == UDL_RESP(req) ? 0 : -EPROTO;
}

/* ---- commands from the CP ------------------------------------------------ */

static void cp_cmd_init_start(struct cp_dev *cp)
{
	int i, err;

	dev_info(cp->dev, "INIT_START <- CP\n");
	/* AP capabilities: none (no packet processor, no CH_EXTENSION) */
	for (i = 0; i < 2; i++)
		ipc_wr(cp, IPC_CAPABILITY + 8 * i, 0);
	err = cp_init_sbd(cp);
	if (err)
		return;
	cp_send_cmd(cp, CMD_PIF_INIT_DONE);
	dev_info(cp->dev, "PIF_INIT_DONE -> CP\n");
	complete_all(&cp->init_start);
}

static void cp_cmd_phone_start(struct cp_dev *cp)
{
	int i;

	for (i = 0; i < 2; i++)
		cp->cp_caps[i] = ipc_rd(cp, IPC_CAPABILITY + 8 * i + 4);
	dev_info(cp->dev, "PHONE_START <- CP (capability CP %#x %#x, AP 0 0)\n",
		 cp->cp_caps[0], cp->cp_caps[1]);
	if (cp->stage == CP_ONLINE) {
		/* stock: the CP repeats PHONE_START until it gets INIT_END */
		return;
	}
	cp_init_legacy_link(cp);
	if (init_end) {
		cp_write_clk_table(cp);
		cp_send_cmd(cp, CMD_INIT_END);
		dev_info(cp->dev, "INIT_END -> CP\n");
	}
	complete_all(&cp->phone_start);
}

static void cp_cmd_work(struct work_struct *work)
{
	struct cp_dev *cp = container_of(work, struct cp_dev, cmd_work);
	unsigned long flags;
	u32 cmds;

	spin_lock_irqsave(&cp->cmd_lock, flags);
	cmds = cp->pending_cmds;
	cp->pending_cmds = 0;
	spin_unlock_irqrestore(&cp->cmd_lock, flags);

	if (cmds & BIT(CMD_INIT_START))
		cp_cmd_init_start(cp);
	if (cmds & BIT(CMD_PHONE_START))
		cp_cmd_phone_start(cp);
	if (cmds & (BIT(CMD_CRASH_RESET) | BIT(CMD_CRASH_EXIT))) {
		dev_err(cp->dev, "CP crash command %#x\n", cmds);
		cp->stage = CP_CRASHED;
		complete_all(&cp->phone_start);
	}
	cmds &= ~(BIT(CMD_INIT_START) | BIT(CMD_PHONE_START) |
		  BIT(CMD_CRASH_RESET) | BIT(CMD_CRASH_EXIT));
	if (cmds)
		dev_info(cp->dev, "unhandled CP commands %#x\n", cmds);
}

static void cp_power_off(struct cp_dev *cp, const char *why);

/* ---- radio off: PWR_PHONE_STATE LPM on IPC ring 235 ---------------------- */

#define SBD_IPC0_ID		1	/* cp_sbd_links[1], channel 235 */
#define SBD_RPWP		(IPC_SBD_DESC + sizeof(struct cp_sbd_global_desc))
#define SBD_RP(id, dir)		(SBD_RPWP + 2 * ((2 * (dir)) * SBD_NUM_CH + (id)))
#define SBD_WP(id, dir)		(SBD_RPWP + 2 * ((2 * (dir) + 1) * SBD_NUM_CH + (id)))
#define SBD_UL			0
#define SBD_DL			1
#define MASK_SEND_DATA		0x0001
#define LPM_MSEQ		0x01

/* the CP's radio state byte as stock rild reads it (IpcRxPwrState) */
static bool pwr_state_on(int state)
{
	return state >= 2 && state <= 4;
}

/* buff_pos_array of ring (id, dir); its buff_len_array follows it */
static u32 cp_sbd_cells(unsigned int id, unsigned int dir)
{
	u32 cell = SBD_RPWP + 2 * 2 * 2 * SBD_NUM_CH;
	unsigned int i;

	for (i = 0; i < id; i++)
		cell += 8 * (cp_sbd_links[i][1] + cp_sbd_links[i][3]);
	if (dir == SBD_DL)
		cell += 8 * cp_sbd_links[id][1];
	return cell;
}

/*
 * Read, without consuming, every IPC message the CP has queued on ring 235
 * and pick out PWR_PHONE_STATE reports (group 0x01 index 0x07, NOTI or
 * RESP; the state byte follows the 7-byte IPC header) and the generic
 * answer to our request (GEN 0x80 0x01 with aseq LPM_MSEQ). Positions are
 * counted from the read pointer, which this driver never moves, so they
 * only grow. Returns the number of queued messages.
 */
static unsigned int cp_ipc0_scan(struct cp_dev *cp, int *state, int *state_pos,
				 int *gen_code, bool *pwr_up)
{
	u32 qlen = cp_sbd_links[SBD_IPC0_ID][3];
	u32 cells = cp_sbd_cells(SBD_IPC0_ID, SBD_DL);
	u16 rp = readw(cp->ipc + SBD_RP(SBD_IPC0_ID, SBD_DL));
	u16 wp = readw(cp->ipc + SBD_WP(SBD_IPC0_ID, SBD_DL));
	unsigned int n = 0, i;

	*state = -1;
	*state_pos = -1;
	*pwr_up = false;
	if (rp >= qlen || wp >= qlen)
		return 0;
	/* the CP's slot contents before its write pointer */
	rmb();
	for (i = rp; i != wp; i = (i + 1) % qlen, n++) {
		u32 pos = ipc_rd(cp, cells + 4 * i);
		u32 len = ipc_rd(cp, cells + 4 * (qlen + i)) & 0xffff;
		u8 b[16];

		if (pos < IPC_SBD_BUFF || pos + sizeof(b) > IPC_BOOTLOG ||
		    len < SIPC5_HDR_LEN + 8)
			continue;
		memcpy_fromio(b, cp->ipc + pos, sizeof(b));
		/* SIPC5 header: start, channel 235; IPC header from byte 4 */
		if ((b[0] & SIPC5_START) != SIPC5_START ||
		    b[1] != cp_sbd_links[SBD_IPC0_ID][0])
			continue;
		if (b[8] == 0x01 && b[9] == 0x01) {
			*pwr_up = true;		/* PWR_PHONE_PWR_UP */
		} else if (b[8] == 0x01 && b[9] == 0x07 &&
			   (b[10] == 3 || b[10] == 2)) {
			*state = b[11];
			*state_pos = n;
		} else if (b[8] == 0x80 && b[9] == 0x01 && b[7] == LPM_MSEQ &&
			   len >= SIPC5_HDR_LEN + 12 && b[11] == 0x01 &&
			   b[12] == 0x07) {
			*gen_code = get_unaligned_le16(b + 14);
		}
	}
	return n;
}

/* sbd_pio_tx() of one frame on ring 235, then the data interrupt */
static int cp_send_lpm(struct cp_dev *cp)
{
	/* IPC: len 9, mseq, aseq 0, PWR 0x0107, EXEC, LPM 0x0001 */
	static const u8 msg[] = { 0x09, 0x00, LPM_MSEQ, 0x00, 0x01, 0x07, 0x01,
				  0x01, 0x00 };
	u32 qlen = cp_sbd_links[SBD_IPC0_ID][1];
	u32 cells = cp_sbd_cells(SBD_IPC0_ID, SBD_UL);
	u16 rp = readw(cp->ipc + SBD_RP(SBD_IPC0_ID, SBD_UL));
	u16 wp = readw(cp->ipc + SBD_WP(SBD_IPC0_ID, SBD_UL));
	u8 hdr[SIPC5_HDR_LEN];
	u32 pos;

	if (rp >= qlen || wp >= qlen || (wp + 1) % qlen == rp)
		return -EIO;
	pos = ipc_rd(cp, cells + 4 * wp);
	if (pos < IPC_SBD_BUFF ||
	    pos + cp_sbd_links[SBD_IPC0_ID][2] > IPC_BOOTLOG)
		return -EIO;
	hdr[0] = SIPC5_START;
	hdr[1] = cp_sbd_links[SBD_IPC0_ID][0];
	put_unaligned_le16(sizeof(hdr) + sizeof(msg), hdr + 2);
	memcpy_toio(cp->ipc + pos, hdr, sizeof(hdr));
	memcpy_toio(cp->ipc + pos + sizeof(hdr), msg, sizeof(msg));
	ipc_wr(cp, cells + 4 * (qlen + wp), sizeof(hdr) + sizeof(msg));
	/* the slot and its length before the write pointer */
	wmb();
	writew((wp + 1) % qlen, cp->ipc + SBD_WP(SBD_IPC0_ID, SBD_UL));
	/* the write pointer before the message word that announces it */
	wmb();
	writel(MASK_INT_VALID | MASK_SEND_DATA, cp->ipc + IPC_AP2CP_MSG);
	/* the message word before the mailbox interrupt, as cp_send_cmd() */
	wmb();
	cp_mbox_send(cp, INT_AP2CP_MSG);
	return 0;
}

static void cp_ul_ptrs(struct cp_dev *cp, u16 *rp, u16 *wp)
{
	*rp = readw(cp->ipc + SBD_RP(SBD_IPC0_ID, SBD_UL));
	*wp = readw(cp->ipc + SBD_WP(SBD_IPC0_ID, SBD_UL));
}

/*
 * Called with cp->lock held, right after ONLINE (INIT_END already sent).
 * Stock never writes IPC before INIT_END is done and waits 150 ms after a
 * new one (ipc_io_device.c INIT_END_WAIT_MS); the RIL's first messages go
 * out once the CP's IPC is up. So: wait for cp_active and for the CP's
 * first power message (PWR_PHONE_PWR_UP, or a radio-state report), then
 * send LPM, then require a radio-state report that is not "on".
 * Every failure resets the CP.
 */
static int cp_radio_off(struct cp_dev *cp)
{
	u32 qlen = cp_sbd_links[SBD_IPC0_ID][3];
	int state, pos, gen = -1;
	unsigned int n = 0, t;
	u16 ul_rp, ul_wp, sent_wp;
	bool pwr_up = false, active = false, consumed = false;
	int err;

	if (!init_end) {
		dev_err(cp->dev, "lpm_at_online needs init_end=1: resetting the CP\n");
		cp_power_off(cp, "radio off impossible without INIT_END");
		return -EINVAL;
	}
	msleep(150);

	/* 1. the CP's IPC is up */
	for (t = 0; t < lpm_ready_timeout * 10; t++) {
		if (cp->stage != CP_ONLINE)
			return -EIO;
		active = FIELD_GET(SBI_LTE_ACTIVE, ipc_rd(cp, IPC_CP2AP_STATUS));
		n = cp_ipc0_scan(cp, &state, &pos, &gen, &pwr_up);
		cp->radio_state = state;
		if (active && (pwr_up || state >= 0))
			break;
		if (n + 2 >= qlen)
			break;
		msleep(100);
	}
	dev_info(cp->dev, "IPC ring 235 after %u ms: %u messages, cp_active %d, PWR_UP %d, radio state %d\n",
		 150 + t * 100, n, active, pwr_up, state);
	if (!active || !(pwr_up || state >= 0)) {
		dev_err(cp->dev, "RADIO: the CP's IPC did not come up within %u s: resetting the CP\n",
			lpm_ready_timeout);
		cp_power_off(cp, "CP IPC not up");
		return -ETIMEDOUT;
	}
	if (n + 2 >= qlen) {
		dev_err(cp->dev, "RADIO: IPC ring 235 nearly full, the answer would not be seen: resetting the CP\n");
		cp_power_off(cp, "radio state not observable");
		return -EIO;
	}

	/* 2. the request */
	cp->lpm_idx = n;
	cp_ul_ptrs(cp, &ul_rp, &ul_wp);
	err = cp_send_lpm(cp);
	if (err) {
		dev_err(cp->dev, "RADIO: LPM request not sent (%d, UL rp %u wp %u): resetting the CP\n",
			err, ul_rp, ul_wp);
		cp_power_off(cp, "LPM request not sent");
		return err;
	}
	cp->lpm_sent = true;
	sent_wp = (ul_wp + 1) % cp_sbd_links[SBD_IPC0_ID][1];
	dev_info(cp->dev, "PWR_PHONE_STATE LPM -> CP (UL rp %u wp %u -> %u)\n",
		 ul_rp, ul_wp, sent_wp);

	/* 3. the CP takes the frame and reports LPM */
	for (t = 0; t < lpm_timeout * 10; t++) {
		msleep(100);
		if (cp->stage != CP_ONLINE)
			return -EIO;
		cp_ul_ptrs(cp, &ul_rp, &ul_wp);
		if (!consumed && ul_rp == sent_wp) {
			consumed = true;
			dev_info(cp->dev, "LPM frame taken by the CP after %u ms (UL rp %u)\n",
				 (t + 1) * 100, ul_rp);
		}
		n = cp_ipc0_scan(cp, &state, &pos, &gen, &pwr_up);
		cp->lpm_gen_code = gen;
		if (pos >= cp->lpm_idx) {
			cp->radio_state = state;
			if (!pwr_state_on(state)) {
				cp->lpm_ok = true;
				cp->lpm_ok_idx = pos;
				dev_info(cp->dev, "radio_state LPM confirmed by the CP (state %#x, %u ms, answer %#x)\n",
					 state, (t + 1) * 100, gen);
				return 0;
			}
		}
		if (n + 1 >= qlen)
			break;
	}
	dev_err(cp->dev, "RADIO: LPM not confirmed within %u s (last state %d, answer %#x, %u messages, UL rp %u wp %u, frame %s): resetting the CP\n",
		lpm_timeout, cp->radio_state, gen, n, ul_rp, ul_wp,
		consumed ? "taken" : "NOT taken");
	cp_power_off(cp, "LPM not confirmed");
	return -ETIMEDOUT;
}

/* Reset the CP if it ever reports an active radio access technology. */
static void cp_guard_work(struct work_struct *work)
{
	struct cp_dev *cp = container_of(to_delayed_work(work), struct cp_dev,
					 guard_work);
	u32 st = ipc_rd(cp, IPC_CP2AP_STATUS);

	if (cp->stage != CP_ONLINE)
		return;
	if (cp->lpm_ok) {
		int state, pos, gen = -1;
		bool pwr_up;
		unsigned int n = cp_ipc0_scan(cp, &state, &pos, &gen, &pwr_up);

		if (pos > cp->lpm_ok_idx && state != cp->radio_state) {
			cp->radio_state = state;
			dev_info(cp->dev, "CP reports radio state %#x\n", state);
		}
		if (pos > cp->lpm_ok_idx && pwr_state_on(state)) {
			dev_err(cp->dev, "RADIO: CP reports its radio ON (state %#x) after LPM: resetting the CP\n",
				state);
			mutex_lock(&cp->lock);
			cp_power_off(cp, "radio on after LPM");
			mutex_unlock(&cp->lock);
			return;
		}
		if (n + 1 >= cp_sbd_links[SBD_IPC0_ID][3] && !cp->ipc_full_logged) {
			cp->ipc_full_logged = true;
			dev_warn(cp->dev, "IPC ring 235 full: later radio-state reports are not visible (rat_mode guard only)\n");
		}
	}
	if (FIELD_GET(SBI_RAT_MODE, st)) {
		dev_err(cp->dev, "CP reports rat_mode %lu (cp2ap %#x)%s\n",
			FIELD_GET(SBI_RAT_MODE, st), st,
			radio_guard ? ": resetting the CP" : "");
		if (radio_guard) {
			mutex_lock(&cp->lock);
			cp_power_off(cp, "radio guard");
			mutex_unlock(&cp->lock);
			return;
		}
	}
	schedule_delayed_work(&cp->guard_work, HZ);
}

/* ---- stages -------------------------------------------------------------- */

static void cp_hold_module(struct cp_dev *cp)
{
	if (cp->module_held)
		return;
	__module_get(THIS_MODULE);
	if (!allow_sleep)
		pm_stay_awake(cp->dev);
	cp->module_held = true;
}

/* power_off_cp(): wake the CP, then the reset-assert sequence */
static void cp_power_off(struct cp_dev *cp, const char *why)
{
	cancel_delayed_work(&cp->guard_work);
	if (cp->wdt_enabled) {
		disable_irq_nosync(cp->irq_wdt);
		cp->wdt_enabled = false;
	}
	dev_info(cp->dev, "resetting the CP (%s)\n", why);
	cp_mbox_send(cp, INT_AP2CP_WAKEUP);
	usleep_range(5000, 10000);
	cp_pmu_reset_assert(cp);
	cp->stage = CP_STOPPED;
	if (!allow_sleep)
		pm_relax(cp->dev);
}

static int cp_stage_power(struct cp_dev *cp)
{
	int err;

	if (cp->powered_once) {
		dev_err(cp->dev, "the CP was powered once this boot: reboot first\n");
		return -EBUSY;
	}
	if (cp_pmu_is_on(cp)) {
		dev_err(cp->dev, "CP_STATUS already on: not touching it\n");
		return -EBUSY;
	}
	cp->powered_once = true;
	/* mailbox: everything masked and cleared (mcu_ipc probe) */
	writel(MBOX_RX_MASK, cp->mbox + MBOX_INTMR0);
	writel(MBOX_RX_MASK, cp->mbox + MBOX_INTCR0);
	if (!cp->mbox_irq_on) {
		enable_irq(cp->irq_mbox);
		cp->mbox_irq_on = true;
	}

	cp_hold_module(cp);
	dev_info(cp->dev, "power: cp_init\n");
	err = cp_pmu_init(cp);
	if (err)
		return err;
	cp->stage = CP_POWERED;
	return 0;
}

static int cp_parse_toc(struct cp_dev *cp, const struct firmware *fw)
{
	int i;

	if (fw->size < sizeof(cp->toc))
		return -EINVAL;
	memcpy(cp->toc, fw->data, sizeof(cp->toc));
	for (i = 0; i < TOC_NUM; i++) {
		struct cp_toc *t = &cp->toc[i];
		u32 off = le32_to_cpu(t->img_offset);
		u32 m = le32_to_cpu(t->mem_offset);
		u32 size = le32_to_cpu(t->size);

		if (strncmp(t->name, cp_toc_names[i], sizeof(t->name))) {
			dev_err(cp->dev, "TOC[%d] is %.12s, not %s\n", i, t->name,
				cp_toc_names[i]);
			return -EINVAL;
		}
		if (m < CP_BASE_ON_CP || m - CP_BASE_ON_CP + size > CP_RGN_SIZE) {
			dev_err(cp->dev, "TOC[%d] %s at CP %#x size %#x: outside the CP region\n",
				i, cp_toc_names[i], m, size);
			return -EINVAL;
		}
		if (i != TOC_NV && (off > fw->size || size > fw->size - off)) {
			dev_err(cp->dev, "TOC[%d] %s beyond the image\n", i,
				cp_toc_names[i]);
			return -EINVAL;
		}
		if (i == TOC_BOOT || i == TOC_MAIN || i == TOC_VSS) {
			u32 crc = ~crc32_le(~0, fw->data + off, size);

			if (crc != le32_to_cpu(t->crc)) {
				dev_err(cp->dev, "TOC[%d] %s crc %#x, TOC says %#x\n",
					i, cp_toc_names[i], crc,
					le32_to_cpu(t->crc));
				return -EBADMSG;
			}
		}
		dev_info(cp->dev, "TOC[%d] %-4s file %#09x -> CP %#010x size %#09x\n",
			 i, cp_toc_names[i], off, m, size);
	}
	if (le32_to_cpu(cp->toc[TOC_BOOT].mem_offset) != CP_BASE_ON_CP ||
	    le32_to_cpu(cp->toc[TOC_VSS].mem_offset) - CP_BASE_ON_CP != CP_VSS_OFFSET ||
	    le32_to_cpu(cp->toc[TOC_VSS].size) > CP_VSS_RGN_SIZE)
		return -EINVAL;
	return 0;
}

static int cp_stage_load(struct cp_dev *cp)
{
	const struct firmware *fw = NULL, *nv = NULL;
	void *cpmem;
	long ret;
	int i, err;

	err = request_firmware_direct(&fw, fw_name, cp->dev);
	if (err) {
		dev_err(cp->dev, "no radio image %s (%d)\n", fw_name, err);
		return err;
	}
	err = cp_parse_toc(cp, fw);
	if (err)
		goto out;
	err = request_firmware_direct(&nv, nv_name, cp->dev);
	if (err) {
		dev_err(cp->dev, "no NV copy %s (%d)\n", nv_name, err);
		goto out;
	}
	if (nv->size != le32_to_cpu(cp->toc[TOC_NV].size)) {
		dev_err(cp->dev, "NV copy is %zu bytes, TOC says %u\n", nv->size,
			le32_to_cpu(cp->toc[TOC_NV].size));
		err = -EINVAL;
		goto out;
	}

	/* cbd: "Request security : non-secure mode" */
	ret = cp_security_request(cp, CP_BOOT_RE_INIT, 0, 0);
	cp->smc_ret[0] = ret;
	if (ret != 0 && ret != 11) {
		dev_err(cp->dev, "RE_INIT returned %ld (stock: 11)\n", ret);
		err = -EACCES;
		goto out;
	}
	if (ext_baaw) {
		/* shmem_security_request() for CP_BOOT_RE_INIT, without the CPIF IOMMU */
		cp_smc(CP_SMC_ID_CLK, CP_SSS_CLK_ENABLE, 0, 0);
		cp->smc_ret[4] = (int)cp_smc(CP_SMC_ID, CP_BOOT_EXT_BAAW,
					     cp->ipc_phys + IPC_RGN_SIZE, SZ_8M);
		cp_smc(CP_SMC_ID_CLK, CP_SSS_CLK_DISABLE, 0, 0);
		dev_info(cp->dev, "EXT_BAAW returned %lld\n", cp->smc_ret[4]);
	}

	cpmem = memremap(cp->cp_phys, CP_RGN_SIZE, MEMREMAP_WC);
	if (!cpmem) {
		err = -ENOMEM;
		goto out;
	}
	for (i = 0; i < TOC_NUM; i++) {
		u32 m = le32_to_cpu(cp->toc[i].mem_offset) - CP_BASE_ON_CP;
		u32 size = le32_to_cpu(cp->toc[i].size);
		const u8 *src = (i == TOC_NV) ? nv->data :
				fw->data + le32_to_cpu(cp->toc[i].img_offset);

		memcpy(cpmem + m, src, size);
	}
	/* the images in DRAM before the secure monitor reads them */
	wmb();
	/* shmem_security_request() unmaps the boot region before any check */
	memunmap(cpmem);
	dev_info(cp->dev, "load: TOC, BOOT, MAIN, VSS and NV copied\n");
	cp->stage = CP_LOADED;
	err = 0;
out:
	release_firmware(nv);
	release_firmware(fw);
	return err;
}

static int cp_stage_auth(struct cp_dev *cp)
{
	u32 toc_off = le32_to_cpu(cp->toc[TOC_TOC].mem_offset) - CP_BASE_ON_CP;
	u32 boot_size = le32_to_cpu(cp->toc[TOC_BOOT].size);
	u32 main_size = le32_to_cpu(cp->toc[TOC_MAIN].size);
	u32 vss_size = le32_to_cpu(cp->toc[TOC_VSS].size);
	long ret;

	/* cbd "security_req: 7:8000:410:0" */
	ret = cp_security_request(cp, CP_BOOT_MODE_MANUAL,
				  cp->cp_phys + toc_off,
				  le32_to_cpu(cp->toc[TOC_TOC].size));
	cp->smc_ret[1] = ret;
	if (ret)
		goto fail;
	/* cbd "security_req: c:d000000:5f03f4:0" (CONFIG_VERIFY_VSS) */
	ret = cp_security_request(cp, CP_BOOT_MODE_VSS,
				  cp->cp_phys + CP_VSS_OFFSET,
				  ((unsigned long)CP_VSS_RGN_SIZE << 32) | vss_size);
	cp->smc_ret[2] = ret;
	if (ret)
		goto fail;
	/* cbd "security_req: 0:3f2c:3f3ab6c:0", mode | cp_base (use_mem_map_on_cp) */
	ret = cp_security_request(cp, CP_BOOT_MODE_NORMAL | cp->cp_phys,
				  boot_size, main_size);
	cp->smc_ret[3] = ret;
	if (ret)
		goto fail;
	cp->stage = CP_AUTHED;
	return 0;
fail:
	cp->stage = CP_FAILED;
	return -EACCES;
}

static int cp_stage_release(struct cp_dev *cp)
{
	u32 v, st;
	int err;

	cp_init_info_region(cp);
	cp_init_legacy_link(cp);
	ipc_wr(cp, IPC_MAGIC, MEM_BOOT_MAGIC);
	if (ipc_rd(cp, IPC_MAGIC) != MEM_BOOT_MAGIC)
		return -EIO;

	/* unmask CP2AP_MSG and CP2AP_ACTIVE (cp_mbox_register_handler) */
	writel(MBOX_RX_MASK & ~(BIT(IRQ_CP2AP_MSG + MBOX_RX_SHIFT) |
				BIT(IRQ_CP2AP_ACTIVE + MBOX_RX_SHIFT)),
	       cp->mbox + MBOX_INTMR0);

	dev_info(cp->dev, "release: ap_united_status %#x, AP2CP_CFG was %#x\n",
		 ipc_rd(cp, IPC_AP2CP_STATUS), readl(cp->ap2cp_cfg));
	writel(1, cp->ap2cp_cfg);
	if (readl(cp->ap2cp_cfg) != 1) {
		dev_err(cp->dev, "AP2CP_CFG did not take 1\n");
		cp->stage = CP_FAILED;
		return -EIO;
	}
	/* start_normal_boot(): 200 polls of 10-20 ms */
	err = readx_poll_timeout(ioread32, cp->ipc + IPC_CP2AP_STATUS, st,
				 FIELD_GET(SBI_CP_STATUS, st), 10000, 4000000);
	if (err) {
		dev_err(cp->dev, "cp_status not set by the CP bootloader: cp2ap %#x\n",
			st);
		cp->stage = CP_FAILED;
		return err;
	}
	ipc_update(cp, IPC_AP2CP_STATUS, SBI_AP_STATUS, SBI_AP_STATUS);
	ipc_update(cp, IPC_AP2CP_STATUS, SBI_PDA_ACTIVE, SBI_PDA_ACTIVE);
	v = ipc_rd(cp, IPC_AP2CP_STATUS);
	dev_info(cp->dev, "release: cp_status %lu, ap_united_status %#x (stock 0x44022)\n",
		 FIELD_GET(SBI_CP_STATUS, st), v);
	cp->stage = CP_RELEASED;
	return 0;
}

static int cp_stage_online(struct cp_dev *cp)
{
	long left;
	int err;

	reinit_completion(&cp->init_start);
	reinit_completion(&cp->phone_start);

	err = cp_udl_req_resp(cp, UDL_HANDSHAKE, &cp->udl_resp[0]);
	if (!err)
		err = cp_udl_req_resp(cp, UDL_FINISH, &cp->udl_resp[1]);
	if (err) {
		cp->stage = CP_FAILED;
		return err;
	}
	cp->stage = CP_BOOTING;

	/* complete_normal_boot(): MIF_INIT_TIMEOUT, 15 s */
	left = wait_for_completion_timeout(&cp->phone_start, 15 * HZ);
	if (!left || cp->stage == CP_CRASHED) {
		dev_err(cp->dev, "no PHONE_START (INIT_START %s)\n",
			completion_done(&cp->init_start) ? "seen" : "not seen");
		if (cp->stage != CP_CRASHED)
			cp->stage = CP_FAILED;
		return -ETIMEDOUT;
	}
	cp->stage = CP_ONLINE;
	enable_irq(cp->irq_wdt);
	cp->wdt_enabled = true;
	if (allow_sleep && !enable_irq_wake(cp->irq_mbox))
		cp->irq_wake_on = true;
	dev_info(cp->dev, "CP ONLINE (cp2ap %#x)\n", ipc_rd(cp, IPC_CP2AP_STATUS));
	if (lpm_at_online) {
		err = cp_radio_off(cp);
		if (err)
			return err;
	}
	schedule_delayed_work(&cp->guard_work, HZ);
	return 0;
}

static int cp_run_to(struct cp_dev *cp, enum cp_stage target)
{
	int err = 0;

	mutex_lock(&cp->lock);
	while (!err && cp->stage < target && cp->stage < CP_BOOTING) {
		switch (cp->stage) {
		case CP_OFF:
			err = cp_stage_power(cp);
			break;
		case CP_POWERED:
			err = cp_stage_load(cp);
			break;
		case CP_LOADED:
			err = cp_stage_auth(cp);
			break;
		case CP_AUTHED:
			err = cp_stage_release(cp);
			break;
		case CP_RELEASED:
			err = cp_stage_online(cp);
			break;
		default:
			err = -EINVAL;
		}
	}
	if (!err && cp->stage >= CP_CRASHED)
		err = -EIO;
	mutex_unlock(&cp->lock);
	return err;
}

/* ---- sysfs ---------------------------------------------------------------- */

static ssize_t stage_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct cp_dev *cp = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", cp_stage_names[cp->stage]);
}

static ssize_t stage_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct cp_dev *cp = dev_get_drvdata(dev);
	int target, err;

	if (sysfs_streq(buf, "off")) {
		mutex_lock(&cp->lock);
		if (cp->stage != CP_OFF && cp->stage != CP_STOPPED)
			cp_power_off(cp, "requested");
		mutex_unlock(&cp->lock);
		return count;
	}
	target = sysfs_match_string(cp_stage_names, buf);
	if (target < CP_POWERED || target > CP_ONLINE || target == CP_BOOTING)
		return -EINVAL;
	err = cp_run_to(cp, target);
	return err ? err : count;
}
static DEVICE_ATTR_RW(stage);

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct cp_dev *cp = dev_get_drvdata(dev);
	u32 cfg = 0, st = 0, ns = 0, s = 0, out = 0, in = 0, ii = 0, ie = 0;
	u32 pw = 0, cp2ap = 0, ap2cp = 0;
	ssize_t n = 0;
	int i;

	regmap_read(cp->pmu, CP_PMU_CONFIGURATION, &cfg);
	regmap_read(cp->pmu, CP_PMU_STATUS, &st);
	regmap_read(cp->pmu, CP_PMU_CTRL_NS, &ns);
	regmap_read(cp->pmu, CP_PMU_CTRL_S, &s);
	regmap_read(cp->pmu, CP_PMU_OUT, &out);
	regmap_read(cp->pmu, CP_PMU_IN, &in);
	regmap_read(cp->pmu, CP_PMU_INT_IN, &ii);
	regmap_read(cp->pmu, CP_PMU_INT_EN, &ie);
	regmap_read(cp->pmu, CP_PMU_V_PWREN, &pw);

	n += sysfs_emit_at(buf, n, "stage %s\n", cp_stage_names[cp->stage]);
	n += sysfs_emit_at(buf, n,
			   "PMU CONFIGURATION %#x STATUS %#x CTRL_NS %#x CTRL_S %#x OUT %#x IN %#x INT_IN %#x INT_EN %#x V_PWREN %#x\n",
			   cfg, st, ns, s, out, in, ii, ie, pw);
	n += sysfs_emit_at(buf, n, "smc re_init %lld toc %lld vss %lld main %lld ext_baaw %lld\n",
			   cp->smc_ret[0], cp->smc_ret[1], cp->smc_ret[2],
			   cp->smc_ret[3], cp->smc_ret[4]);
	if (cp->stage < CP_RELEASED)
		return n;

	cp2ap = ipc_rd(cp, IPC_CP2AP_STATUS);
	ap2cp = ipc_rd(cp, IPC_AP2CP_STATUS);
	n += sysfs_emit_at(buf, n,
			   "ipc magic %#x access %u ap2cp_status %#x cp2ap_status %#x (cp_status %lu active %lu rat_mode %lu)\n",
			   ipc_rd(cp, IPC_MAGIC), ipc_rd(cp, IPC_MEM_ACCESS), ap2cp,
			   cp2ap, FIELD_GET(SBI_CP_STATUS, cp2ap),
			   FIELD_GET(SBI_LTE_ACTIVE, cp2ap),
			   FIELD_GET(SBI_RAT_MODE, cp2ap));
	/* AP2CP_CFG only while the CP is powered */
	n += sysfs_emit_at(buf, n, "ap2cp_msg %#x cp2ap_msg %#x AP2CP_CFG %#x\n",
			   ipc_rd(cp, IPC_AP2CP_MSG), ipc_rd(cp, IPC_CP2AP_MSG),
			   (st & BIT(0)) ? readl(cp->ap2cp_cfg) : 0);
	n += sysfs_emit_at(buf, n,
			   "mbox INTSR0 %#x INTMR0 %#x irqs %u active %u non-cmd %u wdt %u\n",
			   readl(cp->mbox + MBOX_INTSR0),
			   readl(cp->mbox + MBOX_INTMR0), cp->n_mbox_irq,
			   cp->n_active_irq, cp->n_bad_int, cp->n_wdt);
	n += sysfs_emit_at(buf, n,
			   "udl %#x %#x; cmds INIT_START %u PHONE_START %u CRASH %u; CP caps %#x %#x\n",
			   cp->udl_resp[0], cp->udl_resp[1],
			   cp->n_cmd[CMD_INIT_START], cp->n_cmd[CMD_PHONE_START],
			   cp->n_cmd[CMD_CRASH_RESET] + cp->n_cmd[CMD_CRASH_EXIT],
			   cp->cp_caps[0], cp->cp_caps[1]);
	n += sysfs_emit_at(buf, n,
			   "radio_state %s (state %d, lpm sent %d confirmed %d, answer %d)\n",
			   cp->radio_state < 0 ? "unknown" :
			   pwr_state_on(cp->radio_state) ? "ON" : "LPM",
			   cp->radio_state, cp->lpm_sent, cp->lpm_ok,
			   cp->lpm_gen_code);
	if (cp->stage < CP_ONLINE && cp->stage != CP_CRASHED)
		return n;
	for (i = 0; i < SBD_NUM_CH; i++) {
		u32 rpwp = IPC_SBD_DESC + sizeof(struct cp_sbd_global_desc);
		u16 ul_rp = readw(cp->ipc + rpwp + 2 * (0 * SBD_NUM_CH + i));
		u16 ul_wp = readw(cp->ipc + rpwp + 2 * (1 * SBD_NUM_CH + i));
		u16 dl_rp = readw(cp->ipc + rpwp + 2 * (2 * SBD_NUM_CH + i));
		u16 dl_wp = readw(cp->ipc + rpwp + 2 * (3 * SBD_NUM_CH + i));

		n += sysfs_emit_at(buf, n, "sbd ch %3u UL rp %u wp %u DL rp %u wp %u\n",
				   cp_sbd_links[i][0], ul_rp, ul_wp, dl_rp, dl_wp);
	}
	return n;
}
static DEVICE_ATTR_RO(status);

/*
 * The RFS requests the CP has queued for the AP (SBD channel 245, CP to AP),
 * read without consuming them: per frame its length and first 16 bytes
 * (the SIPC5 header and the start of the RFS header), for learning the RFS
 * message format. Root only: later bytes of a request can hold a file path.
 */
#define SBD_RFS_ID	3
#define RFS_PEEK_MAX	32
static ssize_t rfs_peek_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct cp_dev *cp = dev_get_drvdata(dev);
	u32 rpwp = IPC_SBD_DESC + sizeof(struct cp_sbd_global_desc);
	u32 len = cp_sbd_links[SBD_RFS_ID][3];
	u32 cell = rpwp + 2 * 2 * 2 * SBD_NUM_CH, i, n_fr = 0;
	u16 rp, wp;
	ssize_t n = 0;

	if (cp->stage != CP_ONLINE)
		return -ENODEV;
	/* the DL buff_pos/buff_len arrays of ring 3 follow rings 0-2 and 3 UL */
	for (i = 0; i < SBD_RFS_ID; i++)
		cell += 8 * (cp_sbd_links[i][1] + cp_sbd_links[i][3]);
	cell += 8 * cp_sbd_links[SBD_RFS_ID][1];
	rp = readw(cp->ipc + rpwp + 2 * (2 * SBD_NUM_CH + SBD_RFS_ID));
	wp = readw(cp->ipc + rpwp + 2 * (3 * SBD_NUM_CH + SBD_RFS_ID));
	n += sysfs_emit_at(buf, n, "rfs DL rp %u wp %u len %u\n", rp, wp, len);
	if (rp >= len || wp >= len)
		return n;
	for (i = rp; i != wp && n_fr < RFS_PEEK_MAX; i = (i + 1) % len, n_fr++) {
		u32 pos = ipc_rd(cp, cell + 4 * i);
		u32 flen = ipc_rd(cp, cell + 4 * (len + i));
		u8 b[16];

		if (pos + sizeof(b) > IPC_RGN_SIZE)
			break;
		memcpy_fromio(b, cp->ipc + pos, sizeof(b));
		n += sysfs_emit_at(buf, n, "[%u] len %u: %*ph\n", i, flen,
				   (int)sizeof(b), b);
	}
	return n;
}
static DEVICE_ATTR_ADMIN_RO(rfs_peek);

/* The CP bootloader's text log. Private: it carries the chip's lot ID. */
static ssize_t cp_bootlog_read(struct file *f, struct kobject *kobj,
			       const struct bin_attribute *attr, char *buf,
			       loff_t off, size_t count)
{
	struct cp_dev *cp = dev_get_drvdata(kobj_to_dev(kobj));

	if (cp->stage < CP_RELEASED)
		return 0;
	if (off >= IPC_BOOTLOG_SIZE)
		return 0;
	count = min_t(size_t, count, IPC_BOOTLOG_SIZE - off);
	memcpy_fromio(buf, cp->ipc + IPC_BOOTLOG + off, count);
	return count;
}
static BIN_ATTR_ADMIN_RO(cp_bootlog, IPC_BOOTLOG_SIZE);

static struct attribute *cp_attrs[] = {
	&dev_attr_stage.attr,
	&dev_attr_status.attr,
	&dev_attr_rfs_peek.attr,
	NULL,
};

static const struct bin_attribute *const cp_bin_attrs[] = {
	&bin_attr_cp_bootlog,
	NULL,
};

static const struct attribute_group cp_group = {
	.attrs = cp_attrs,
	.bin_attrs = cp_bin_attrs,
};

/* ---- platform driver ---------------------------------------------------- */

static int cp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource res;
	struct cp_dev *cp;
	u32 st = 0;
	int err;

	/* the stock layout: rpwp_array_offset 3852 with g_desc at 2048 */
	BUILD_BUG_ON(sizeof(struct cp_sbd_rb_desc) != 20);
	BUILD_BUG_ON(sizeof(struct cp_sbd_global_desc) != 3852 - 2048);
	BUILD_BUG_ON(sizeof(struct cp_toc) != 32);

	cp = devm_kzalloc(dev, sizeof(*cp), GFP_KERNEL);
	if (!cp)
		return -ENOMEM;
	cp->dev = dev;
	mutex_init(&cp->lock);
	spin_lock_init(&cp->cmd_lock);
	init_completion(&cp->init_start);
	init_completion(&cp->phone_start);
	INIT_WORK(&cp->cmd_work, cp_cmd_work);
	INIT_DELAYED_WORK(&cp->guard_work, cp_guard_work);
	cp->stage = CP_OFF;
	cp->radio_state = -1;
	cp->lpm_gen_code = -1;
	platform_set_drvdata(pdev, cp);

	cp->pmu = syscon_regmap_lookup_by_phandle(dev->of_node,
						  "samsung,pmu-syscon");
	if (IS_ERR(cp->pmu))
		return dev_err_probe(dev, PTR_ERR(cp->pmu), "no PMU\n");

	cp->mbox = devm_platform_ioremap_resource_byname(pdev, "mbox");
	if (IS_ERR(cp->mbox))
		return PTR_ERR(cp->mbox);
	cp->ap2cp_cfg = devm_platform_ioremap_resource_byname(pdev, "ap2cp_cfg");
	if (IS_ERR(cp->ap2cp_cfg))
		return PTR_ERR(cp->ap2cp_cfg);

	err = of_reserved_mem_region_to_resource(dev->of_node, 0, &res);
	if (err)
		return dev_err_probe(dev, err, "no CP memory-region\n");
	if (resource_size(&res) < CP_RGN_SIZE)
		return dev_err_probe(dev, -EINVAL, "CP region %pR is too small\n",
				     &res);
	cp->cp_phys = res.start;

	err = of_reserved_mem_region_to_resource(dev->of_node, 1, &res);
	if (err)
		return dev_err_probe(dev, err, "no IPC memory-region\n");
	if (resource_size(&res) < IPC_RGN_SIZE)
		return dev_err_probe(dev, -EINVAL, "IPC region %pR is too small\n",
				     &res);
	cp->ipc_phys = res.start;
	cp->ipc = devm_ioremap_wc(dev, cp->ipc_phys, IPC_RGN_SIZE);
	if (!cp->ipc)
		return -ENOMEM;

	cp->irq_mbox = platform_get_irq_byname(pdev, "mbox");
	if (cp->irq_mbox < 0)
		return cp->irq_mbox;
	err = devm_request_irq(dev, cp->irq_mbox, cp_mbox_irq, IRQF_NO_AUTOEN,
			       "cp_mbox_irq_0", cp);
	if (err)
		return err;

	cp->irq_wdt = platform_get_irq_byname(pdev, "cp_wdt");
	if (cp->irq_wdt < 0)
		return cp->irq_wdt;
	err = devm_request_irq(dev, cp->irq_wdt, cp_wdt_irq, IRQF_NO_AUTOEN,
			       "cp_wdt", cp);
	if (err)
		return err;

	err = devm_device_init_wakeup(dev);
	if (err)
		return err;
	err = devm_device_add_group(dev, &cp_group);
	if (err)
		return dev_err_probe(dev, err, "sysfs attributes\n");

	regmap_read(cp->pmu, CP_PMU_STATUS, &st);
	dev_info(dev, "Shannon 5133AP: CP %pa, IPC %pa, CP_STATUS %#x; not powered\n",
		 &cp->cp_phys, &cp->ipc_phys, st);
	return 0;
}

static void cp_shutdown(struct platform_device *pdev)
{
	struct cp_dev *cp = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&cp->guard_work);
	if (cp->stage == CP_OFF || cp->stage == CP_STOPPED ||
	    !poweroff_at_shutdown)
		return;
	cp_power_off(cp, "shutdown");
}

/*
 * suspend_cp() / resume_cp() of modem_ctrl_s5000ap.c, run as stock does from
 * the noirq phase: the kernel time, pda_active 0 or 1, and the mailbox
 * interrupt int_ap2cp_active. Only with allow_sleep; otherwise the wakeup
 * hold taken at power-on keeps the system awake.
 */
static void cp_set_kerneltime(struct cp_dev *cp)
{
	struct timespec64 ts;

	ktime_get_real_ts64(&ts);
	/* get_utc_time(): seconds within the hour, then microseconds */
	ipc_wr(cp, IPC_AP2CP_KTIME_SEC, ts.tv_sec % 3600);
	ipc_wr(cp, IPC_AP2CP_KTIME_USEC, ts.tv_nsec / NSEC_PER_USEC);
}

static int cp_suspend_noirq(struct device *dev)
{
	struct cp_dev *cp = dev_get_drvdata(dev);

	if (!allow_sleep || cp->stage != CP_ONLINE)
		return 0;
	cp_set_kerneltime(cp);
	ipc_update(cp, IPC_AP2CP_STATUS, SBI_PDA_ACTIVE, 0);
	cp_mbox_send(cp, INT_AP2CP_ACTIVE);
	return 0;
}

static int cp_resume_noirq(struct device *dev)
{
	struct cp_dev *cp = dev_get_drvdata(dev);

	if (!allow_sleep || cp->stage != CP_ONLINE)
		return 0;
	cp_set_kerneltime(cp);
	ipc_update(cp, IPC_AP2CP_STATUS, SBI_PDA_ACTIVE, SBI_PDA_ACTIVE);
	cp_mbox_send(cp, INT_AP2CP_ACTIVE);
	return 0;
}

static const struct dev_pm_ops cp_pm_ops = {
	NOIRQ_SYSTEM_SLEEP_PM_OPS(cp_suspend_noirq, cp_resume_noirq)
};

static void cp_remove(struct platform_device *pdev)
{
	struct cp_dev *cp = platform_get_drvdata(pdev);

	/* only reachable while the CP was never powered (module held after) */
	cancel_work_sync(&cp->cmd_work);
	cancel_delayed_work_sync(&cp->guard_work);
}

static const struct of_device_id cp_of_match[] = {
	{ .compatible = "samsung,exynos2200-cp" },
	{ }
};

/* No MODULE_DEVICE_TABLE: load it by hand. */

static struct platform_driver cp_driver = {
	.probe = cp_probe,
	.remove = cp_remove,
	.shutdown = cp_shutdown,
	.driver = {
		.name = "exynos2200-cp",
		.of_match_table = cp_of_match,
		.suppress_bind_attrs = true,
		.pm = pm_sleep_ptr(&cp_pm_ops),
	},
};
module_platform_driver(cp_driver);

MODULE_DESCRIPTION("Exynos 2200 Shannon 5133AP modem processor: power, image load, secure boot and boot to ONLINE (bring-up)");
MODULE_LICENSE("GPL");
