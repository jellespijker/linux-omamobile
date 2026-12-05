// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 2200 (Galaxy S22) GNSS: the Samsung S.LSI "Kepler" core inside the
 * SoC, bring-up driver (milestone C1).
 *
 * Kepler has its own PMU block, its own mailbox and a 6 MiB carve-out of
 * DRAM. It boots from an internal ROM; the closed GNSS daemon (stock
 * /vendor/bin/hw/gpsd) powers it on, puts it into code-load mode with
 * "boot commands" (BCMDs) through the mailbox, copies a signed patch into
 * the carve-out, has the hypervisor verify it, starts it, and then talks to
 * it through two circular queues in the carve-out. This driver gives that
 * daemon the stock character device, /dev/gnss_ipc, with the stock ioctl
 * numbers and structures, so that the unmodified daemon can run on top of
 * it. It is a port of the control and shared-memory parts of the vendor's
 * gnssif + gnss_mbox modules ("GNSSIF-20230328R1", drivers/soc/samsung/
 * gnssif/ in the SM-S901B kernel source), reduced to what the Exynos 2200
 * uses:
 *
 *  - PMU: the pmucal sequences gnss_init, gnss_reset_assert,
 *    gnss_reset_release and gnss_active_clear (cal-if/s5e9925/pmucal/
 *    pmucal_gnss_s5e9925.h), all plain PMU register writes and polls.
 *  - After the core's ROM raises SW_INIT: one TrustZone call to open the
 *    core's TZPC (SMC 0x82000710, a1 = 0: EXYNOS_GNSS << 31 |
 *    EXYNOS_SET_CONN_TZPC, pmu-gnss.c gnss_request_tzpc()), then the GNSS
 *    bus windows (BAAW at 0x147e0000, gnss_request_gnss2ap_baaw()).
 *  - LOAD_FIRMWARE: copy the daemon's image into the carve-out, then the
 *    hypervisor's subsystem firmware check and stage-2 grant, HVC
 *    0xc6000110 and 0xc6000111 with subsystem "GNSS" (index 6 of the stock
 *    s2mpu node's subsystem-names), fw_id 0, exactly as the vendor's
 *    gnss_load_firmware() calls exynos_s2mpu_verify_subsystem_fw() and
 *    exynos_s2mpu_request_fw_stage2_ap(). The same two HVCs already work
 *    for the GPU (xclipse_fw.c).
 *
 * Those three calls into the secure world and the hypervisor are the only
 * ones this driver makes. GNSS_IOCTL_SET_WATCHDOG_RESET (which on stock
 * expires the AP watchdog) and the sensor-GPIO, sensor-power and TCXO
 * ioctls (which have no implementation on the Exynos 2200 stock kernel
 * either) are refused.
 *
 * Nothing touches the hardware at probe except one read of the PMU's GNSS
 * registers: the mailbox, the bus windows and the carve-out are first
 * written by a power-on (GNSS_IOCTL_POWER_ON, or "on" written to the
 * device's sysfs "kepler_power" attribute). The module has no device table, so
 * it is never loaded by itself.
 *
 * Shared memory, from the stock device tree's gnssif node: code at offset
 * 0 (up to 3.5 MiB, also where a fault dump lands, at 0x200000), IPC area
 * at 0x380000: AP-bound queue (RX) 0x40000 bytes, GNSS-bound queue (TX)
 * 0x3ff80 bytes, then 32 words of queue registers. Every frame in a queue
 * starts with Samsung's 12-byte "EXYNOS" link header (0xabcd) and is padded
 * to 4 bytes; the daemon reads and writes the payload only. The core sees
 * the carve-out at 0x60000000 and 0xa0000000.
 */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ioctl.h>
#include <linux/mfd/syscon.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/regmap.h>
#include <linux/skbuff.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

/* PMU (0x15860000) registers, from pmucal_gnss_s5e9925.h */
#define KGNSS_PMU_CONFIGURATION		0x3940
#define KGNSS_PMU_STATUS		0x3944
#define KGNSS_PMU_CTRL_NS		0x3950
#define KGNSS_PMU_CTRL_S		0x3954
#define KGNSS_PMU_IN			0x3964

#define KGNSS_CONFIGURATION_ON		BIT(0)
#define KGNSS_STATUS_ON			BIT(0)
#define KGNSS_IN_BIT4			BIT(4)	/* waited for after power-on */
#define KGNSS_CTRL_NS_ACTIVE_CLR	BIT(8)	/* gnss_active_clear sets it */
#define KGNSS_CTRL_NS_BIT7		BIT(7)	/* set to run, cleared in reset */
#define KGNSS_CTRL_S_BIT3		BIT(3)	/* set first by gnss_init */

/* pmucal_rae_wait(): 200000 polls of 1 us */
#define KGNSS_PMU_TIMEOUT_US		200000

/* Mailbox (0x14c70000), Exynos layout as in gnss_mbox.h */
#define KGNSS_MBOX_MCUCTLR		0x00
#define KGNSS_MBOX_INTGR0		0x08
#define KGNSS_MBOX_INTCR0		0x0c
#define KGNSS_MBOX_INTMR0		0x10
#define KGNSS_MBOX_INTSR0		0x14
#define KGNSS_MBOX_INTGR1		0x1c
#define KGNSS_MBOX_INTCR1		0x20
#define KGNSS_MBOX_SR(n)		(0x100 + 4 * (n))	/* 4 shared regs */

/* AP to GNSS doorbells (mbx,int_*) */
#define KGNSS_INT_BCMD			0
#define KGNSS_INT_REQ_FAULT_INFO	1
#define KGNSS_INT_IPC_MSG		2
#define KGNSS_INT_ACK_WAKE_SET		3

/* GNSS to AP interrupts (mbx,irq_*), bits 16 + n of INTSR0/INTMR0 */
#define KGNSS_IRQ_BCMD			0
#define KGNSS_IRQ_RSP_FAULT_INFO	1
#define KGNSS_IRQ_IPC_MSG		2
#define KGNSS_IRQ_SIMPLE_LOCK		15
#define KGNSS_IRQS_USED		(BIT(KGNSS_IRQ_BCMD) | \
					 BIT(KGNSS_IRQ_RSP_FAULT_INFO) | \
					 BIT(KGNSS_IRQ_IPC_MSG) | \
					 BIT(KGNSS_IRQ_SIMPLE_LOCK))

/* BCMD parameter registers: mbx,reg_bcmd_ctrl = <0 1 2 3> */
#define KGNSS_BCMD_CTRL0		0
#define KGNSS_BCMD_CTRL1		1
#define KGNSS_BCMD_CTRL2		2
#define KGNSS_BCMD_CTRL3		3
#define KGNSS_BCMD_BRANCH		0x4	/* "BLC_Branch", no reply */
#define KGNSS_BCMD_TIMEOUT_MS		200
#define KGNSS_SW_INIT_TIMEOUT_MS	1000

/* BAAW (0x147e0000): CMGP windows at 0x00, DRAM (DBUS) windows at 0x20 */
#define KGNSS_BAAW_DBUS			0x20
#define KGNSS_BAAW_ENABLE		0x80000003
#define KGNSS_BAAW_SHIFT		12
#define KGNSS_VIEW_BASE			0x60000000	/* shmem,base_addr */
#define KGNSS_VIEW_BASE_2ND		0xa0000000	/* shmem,base_addr_2nd */

/* Shared memory layout (shmem,* and fault_info in the stock DT) */
#define KGNSS_SHM_SIZE			0x600000
#define KGNSS_CODE_OFFSET		0x0
#define KGNSS_CODE_ALLOWED		0x380000
#define KGNSS_FAULT_OFFSET		0x200000
#define KGNSS_FAULT_SIZE		0x180000
#define KGNSS_IPC_OFFSET		0x380000
#define KGNSS_IPC_SIZE			0x80000
#define KGNSS_RXQ_OFFSET		(KGNSS_IPC_OFFSET + 0x0)
#define KGNSS_RXQ_SIZE			0x40000
#define KGNSS_TXQ_OFFSET		(KGNSS_IPC_OFFSET + 0x40000)
#define KGNSS_TXQ_SIZE			0x3ff80
#define KGNSS_QREG_OFFSET		(KGNSS_IPC_OFFSET + 0x7ff80)

/* Queue registers, word index in the register block (reg_* = <1 n>) */
#define KGNSS_QREG_TX_TAIL		0
#define KGNSS_QREG_TX_HEAD		1
#define KGNSS_QREG_RX_TAIL		2
#define KGNSS_QREG_RX_HEAD		3
#define KGNSS_QREG_TX_IPC_MSG		4
#define KGNSS_QREG_RX_IPC_MSG		5
#define KGNSS_TX_IPC_MSG_VAL		0x82	/* shmem_send_ipc() */

/* EXYNOS link header (include/exynos_ipc.h) */
#define KGNSS_HDR_SIZE			12
#define KGNSS_HDR_START			0xabcd
#define KGNSS_HDR_SINGLE		(0xc0 << 8)	/* EXYNOS_SINGLE_MASK << 8 */
#define KGNSS_MAX_RXQ_LEN		2048		/* MAX_IOD_RXQ_LEN */

/* Hypervisor and secure monitor calls */
#define KGNSS_SMC_CONN_IF		0x82000710	/* SMC_CMD_CONN_IF */
#define KGNSS_SMC_CONN_TZPC_GNSS	0		/* GNSS << 31 | SET_CONN_TZPC */
#define KGNSS_HVC_VERIFY_SUBSYSTEM_FW	0xc6000110
#define KGNSS_HVC_REQUEST_FW_STAGE2_AP	0xc6000111
#define KGNSS_S2MPU_GNSS		6	/* index of "GNSS" */
#define KGNSS_S2MPU_FW_ID		0

/* Stock ioctls (gnssif/gnss_prj.h) */
struct kgnss_bcmd_args {
	u16 flags;
	u16 cmd_id;
	u32 param1;
	u32 param2;
	u32 ret_val;
};

struct kgnss_fw_args {
	u32 size;
	u32 offset;
	void __user *bin;
};

struct kgnss_apreg {
	u32 ctrl_ns;
	u32 ctrl_s;
	u32 stat;
	u32 debug;
};

#define KGNSS_IOC_MAGIC			'K'
#define KGNSS_IOCTL_RESET		_IO(KGNSS_IOC_MAGIC, 0x00)
#define KGNSS_IOCTL_LOAD_FIRMWARE	_IO(KGNSS_IOC_MAGIC, 0x01)
#define KGNSS_IOCTL_REQ_FAULT_INFO	_IO(KGNSS_IOC_MAGIC, 0x02)
#define KGNSS_IOCTL_REQ_BCMD		_IO(KGNSS_IOC_MAGIC, 0x03)
#define KGNSS_IOCTL_READ_FIRMWARE	_IO(KGNSS_IOC_MAGIC, 0x04)
#define KGNSS_IOCTL_CHANGE_SENSOR_GPIO	_IO(KGNSS_IOC_MAGIC, 0x05)
#define KGNSS_IOCTL_CHANGE_TCXO_MODE	_IO(KGNSS_IOC_MAGIC, 0x06)
#define KGNSS_IOCTL_SET_SENSOR_POWER	_IO(KGNSS_IOC_MAGIC, 0x07)
#define KGNSS_IOCTL_SET_WATCHDOG_RESET	_IO(KGNSS_IOC_MAGIC, 0x10)
#define KGNSS_IOCTL_READ_SHMEM_SIZE	_IO(KGNSS_IOC_MAGIC, 0x11)
#define KGNSS_IOCTL_READ_RESET_COUNT	_IO(KGNSS_IOC_MAGIC, 0x12)
#define KGNSS_IOCTL_RELEASE_RESET	_IO(KGNSS_IOC_MAGIC, 0x13)
#define KGNSS_IOCTL_POWER_ON		_IO(KGNSS_IOC_MAGIC, 0x14)
#define KGNSS_IOCTL_LOAD_DATA		_IOWR(KGNSS_IOC_MAGIC, 0x15, struct kgnss_fw_args)
#define KGNSS_IOCTL_GET_SWREG		_IOWR(KGNSS_IOC_MAGIC, 0x20, char *)
#define KGNSS_IOCTL_GET_APREG		_IOWR(KGNSS_IOC_MAGIC, 0x21, char *)

static bool sw_init_wait = true;
module_param(sw_init_wait, bool, 0644);
MODULE_PARM_DESC(sw_init_wait,
		 "Wait for the core's SW_INIT interrupt after power-on and reset release (stock: yes, except on EVT0 silicon)");

static bool tzpc = true;
module_param(tzpc, bool, 0644);
MODULE_PARM_DESC(tzpc,
		 "After SW_INIT, make the TZPC SMC 0x82000710 and program the bus windows (stock: yes)");

static bool fw_verify = true;
module_param(fw_verify, bool, 0644);
MODULE_PARM_DESC(fw_verify,
		 "After LOAD_FIRMWARE, have the hypervisor verify the image and grant stage 2 (HVC 0xc6000110/0xc6000111; stock: yes)");

static bool trace_ioctl = true;
module_param(trace_ioctl, bool, 0644);
MODULE_PARM_DESC(trace_ioctl, "Log every ioctl on /dev/gnss_ipc (the daemon's start-up sequence)");

static bool trace_ipc;
module_param(trace_ipc, bool, 0644);
MODULE_PARM_DESC(trace_ipc, "Hex-dump the start of every IPC frame in both directions");

enum kgnss_state {
	KGNSS_OFFLINE,
	KGNSS_HOLD_RESET,
	KGNSS_ONLINE,
	KGNSS_FAULT,
};

static const char * const kgnss_state_names[] = {
	[KGNSS_OFFLINE] = "offline",
	[KGNSS_HOLD_RESET] = "hold_reset",
	[KGNSS_ONLINE] = "online",
	[KGNSS_FAULT] = "fault",
};

struct kgnss {
	struct device *dev;
	struct regmap *pmu;
	void __iomem *mbox;
	void __iomem *baaw;
	void *shm;
	phys_addr_t shm_phys;

	int irq_active;
	int irq_wdt;
	bool irqs_on;		/* ACTIVE and WATCHDOG enabled */
	bool wdt_masked;	/* by its own handler */

	struct mutex lock;	/* state, power, BCMD, firmware load */
	enum kgnss_state state;
	bool ipc_cleared;
	u32 reset_count;
	u32 sw_init_count;

	struct completion sw_init_cmpl;
	struct completion bcmd_cmpl;
	struct completion fault_cmpl;

	spinlock_t mbox_lock;	/* INTMR0 and INTCR0 */

	struct mutex tx_lock;
	u16 frame_seq;
	u8 ch_seq;

	struct work_struct rx_work;
	struct sk_buff_head rxq;
	wait_queue_head_t wq;
	atomic_t opened;
	u32 rx_frames;
	u32 tx_frames;
	u32 mbox_irqs[16];	/* GNSS-to-AP mailbox interrupts, by bit */
	u32 rx_bad;

	struct miscdevice misc;
};

/* ---- PMU ---------------------------------------------------------------- */

static int kgnss_pmu_poll(struct kgnss *g, u32 reg, u32 mask, u32 val)
{
	u32 v;
	int err;

	err = regmap_read_poll_timeout(g->pmu, reg, v, (v & mask) == val, 1,
				       KGNSS_PMU_TIMEOUT_US);
	if (err)
		dev_err(g->dev, "PMU %#x timed out: %#x, waited for %#x/%#x\n",
			reg, v, val, mask);
	return err;
}

static void kgnss_pmu_dump(struct kgnss *g, const char *why)
{
	u32 cfg = 0, st = 0, ns = 0, s = 0, in = 0;

	regmap_read(g->pmu, KGNSS_PMU_CONFIGURATION, &cfg);
	regmap_read(g->pmu, KGNSS_PMU_STATUS, &st);
	regmap_read(g->pmu, KGNSS_PMU_CTRL_NS, &ns);
	regmap_read(g->pmu, KGNSS_PMU_CTRL_S, &s);
	regmap_read(g->pmu, KGNSS_PMU_IN, &in);
	dev_info(g->dev,
		 "%s: PMU CONFIGURATION %#x STATUS %#x CTRL_NS %#x CTRL_S %#x IN %#x\n",
		 why, cfg, st, ns, s, in);
}

static bool kgnss_pmu_is_on(struct kgnss *g)
{
	u32 st = 0;

	regmap_read(g->pmu, KGNSS_PMU_STATUS, &st);
	return st & KGNSS_STATUS_ON;
}

/* gnss_init */
static int kgnss_pmu_init(struct kgnss *g)
{
	int err;

	regmap_update_bits(g->pmu, KGNSS_PMU_CTRL_S, KGNSS_CTRL_S_BIT3,
			   KGNSS_CTRL_S_BIT3);
	regmap_update_bits(g->pmu, KGNSS_PMU_CONFIGURATION,
			   KGNSS_CONFIGURATION_ON, KGNSS_CONFIGURATION_ON);
	err = kgnss_pmu_poll(g, KGNSS_PMU_STATUS, KGNSS_STATUS_ON,
			     KGNSS_STATUS_ON);
	if (err)
		return err;
	err = kgnss_pmu_poll(g, KGNSS_PMU_IN, KGNSS_IN_BIT4, KGNSS_IN_BIT4);
	if (err)
		return err;
	regmap_update_bits(g->pmu, KGNSS_PMU_CTRL_NS, KGNSS_CTRL_NS_ACTIVE_CLR, 0);
	regmap_update_bits(g->pmu, KGNSS_PMU_CTRL_NS, KGNSS_CTRL_NS_BIT7,
			   KGNSS_CTRL_NS_BIT7);
	return 0;
}

/* gnss_reset_release: gnss_init without the CTRL_S write */
static int kgnss_pmu_reset_release(struct kgnss *g)
{
	int err;

	regmap_update_bits(g->pmu, KGNSS_PMU_CONFIGURATION,
			   KGNSS_CONFIGURATION_ON, KGNSS_CONFIGURATION_ON);
	err = kgnss_pmu_poll(g, KGNSS_PMU_STATUS, KGNSS_STATUS_ON,
			     KGNSS_STATUS_ON);
	if (err)
		return err;
	err = kgnss_pmu_poll(g, KGNSS_PMU_IN, KGNSS_IN_BIT4, KGNSS_IN_BIT4);
	if (err)
		return err;
	regmap_update_bits(g->pmu, KGNSS_PMU_CTRL_NS, KGNSS_CTRL_NS_ACTIVE_CLR, 0);
	regmap_update_bits(g->pmu, KGNSS_PMU_CTRL_NS, KGNSS_CTRL_NS_BIT7,
			   KGNSS_CTRL_NS_BIT7);
	return 0;
}

/* gnss_reset_assert */
static int kgnss_pmu_reset_assert(struct kgnss *g)
{
	regmap_update_bits(g->pmu, KGNSS_PMU_CTRL_NS, KGNSS_CTRL_NS_BIT7, 0);
	regmap_update_bits(g->pmu, KGNSS_PMU_CONFIGURATION,
			   KGNSS_CONFIGURATION_ON, 0);
	return kgnss_pmu_poll(g, KGNSS_PMU_STATUS, KGNSS_STATUS_ON, 0);
}

/* ---- Mailbox ------------------------------------------------------------- */

static u32 kgnss_sr_get(struct kgnss *g, unsigned int n)
{
	return readl(g->mbox + KGNSS_MBOX_SR(n));
}

static void kgnss_sr_set(struct kgnss *g, unsigned int n, u32 v)
{
	writel(v, g->mbox + KGNSS_MBOX_SR(n));
}

static void kgnss_mbox_ring(struct kgnss *g, unsigned int n)
{
	writel(BIT(n), g->mbox + KGNSS_MBOX_INTGR1);
}

/* gnss_mbox_clear_all_interrupt() and the unmask of the used interrupts */
static void kgnss_mbox_start(struct kgnss *g)
{
	unsigned long flags;

	spin_lock_irqsave(&g->mbox_lock, flags);
	writel(0xffff, g->mbox + KGNSS_MBOX_INTCR1);
	writel(~(u32)KGNSS_IRQS_USED << 16, g->mbox + KGNSS_MBOX_INTMR0);
	spin_unlock_irqrestore(&g->mbox_lock, flags);
}

/* gnss_mbox_sw_reset() with use_sw_reset_reg = <0> */
static void kgnss_mbox_sw_reset(struct kgnss *g)
{
	unsigned long flags;

	spin_lock_irqsave(&g->mbox_lock, flags);
	writel(~(u32)KGNSS_IRQS_USED << 16, g->mbox + KGNSS_MBOX_INTMR0);
	spin_unlock_irqrestore(&g->mbox_lock, flags);
}

static irqreturn_t kgnss_mbox_irq(int irq, void *data)
{
	struct kgnss *g = data;
	u32 stat;

	spin_lock(&g->mbox_lock);
	stat = readl(g->mbox + KGNSS_MBOX_INTSR0) & 0xffff0000;
	stat &= ~readl(g->mbox + KGNSS_MBOX_INTMR0) & 0xffff0000;
	writel(stat, g->mbox + KGNSS_MBOX_INTCR0);
	spin_unlock(&g->mbox_lock);

	if (!stat)
		return IRQ_NONE;

	for (unsigned int i = 0; i < 16; i++)
		if (stat & BIT(16 + i))
			g->mbox_irqs[i]++;

	if (stat & BIT(16 + KGNSS_IRQ_BCMD))
		complete_all(&g->bcmd_cmpl);
	if (stat & BIT(16 + KGNSS_IRQ_RSP_FAULT_INFO))
		complete_all(&g->fault_cmpl);
	if (stat & BIT(16 + KGNSS_IRQ_IPC_MSG))
		queue_work(system_highpri_wq, &g->rx_work);
	if (stat & BIT(16 + KGNSS_IRQ_SIMPLE_LOCK)) {
		dev_dbg_ratelimited(g->dev, "WAKE interrupt (mbox 15)\n");
		kgnss_mbox_ring(g, KGNSS_INT_ACK_WAKE_SET);
	}
	stat &= ~((u32)KGNSS_IRQS_USED << 16);
	if (stat)
		dev_warn_ratelimited(g->dev, "unhandled mailbox interrupts %#x\n",
				     stat);

	return IRQ_HANDLED;
}

/* ---- Core interrupts ----------------------------------------------------- */

static void kgnss_set_state(struct kgnss *g, enum kgnss_state s)
{
	if (g->state != s)
		dev_info(g->dev, "state %s -> %s\n", kgnss_state_names[g->state],
			 kgnss_state_names[s]);
	WRITE_ONCE(g->state, s);
	if (s == KGNSS_OFFLINE || s == KGNSS_FAULT)
		wake_up_interruptible(&g->wq);
}

static irqreturn_t kgnss_sw_init_irq(int irq, void *data)
{
	struct kgnss *g = data;

	g->sw_init_count++;
	dev_info_ratelimited(g->dev, "SW_INIT interrupt\n");
	complete_all(&g->sw_init_cmpl);
	return IRQ_HANDLED;
}

static irqreturn_t kgnss_active_irq(int irq, void *data)
{
	struct kgnss *g = data;

	dev_err_ratelimited(g->dev, "ACTIVE interrupt\n");
	kgnss_set_state(g, KGNSS_FAULT);
	/* gnss_active_clear */
	regmap_update_bits(g->pmu, KGNSS_PMU_CTRL_NS, KGNSS_CTRL_NS_ACTIVE_CLR,
			   KGNSS_CTRL_NS_ACTIVE_CLR);
	return IRQ_HANDLED;
}

static irqreturn_t kgnss_wdt_irq(int irq, void *data)
{
	struct kgnss *g = data;

	dev_err_ratelimited(g->dev, "WATCHDOG interrupt\n");
	/* Level-triggered and held until reset: mask it, as stock does */
	disable_irq_nosync(g->irq_wdt);
	g->wdt_masked = true;
	kgnss_set_state(g, KGNSS_FAULT);
	return IRQ_HANDLED;
}

/* ---- Secure world -------------------------------------------------------- */

static int kgnss_tzpc_and_baaw(struct kgnss *g)
{
	u32 view = KGNSS_VIEW_BASE >> KGNSS_BAAW_SHIFT;
	u32 view2 = KGNSS_VIEW_BASE_2ND >> KGNSS_BAAW_SHIFT;
	u32 pages = KGNSS_SHM_SIZE >> KGNSS_BAAW_SHIFT;
	u32 target = g->shm_phys >> KGNSS_BAAW_SHIFT;
	static const u32 cmgp[8] = {
		0x000b4c50, 0x000b4c90, 0x00014c50, KGNSS_BAAW_ENABLE,	/* mailboxes */
		0x000b1a0f, 0x000b1a10, 0x0000297f, KGNSS_BAAW_ENABLE,	/* CHUB SRAM */
	};
	u32 dbus[8] = {
		view, view + pages, target, KGNSS_BAAW_ENABLE,
		view2, view2 + pages, target, KGNSS_BAAW_ENABLE,
	};
	struct arm_smccc_res res;
	unsigned int i;
	int bad = 0;

	if (!tzpc) {
		dev_warn(g->dev, "tzpc=0: no TZPC SMC and no bus windows\n");
		return 0;
	}

	dev_info(g->dev, "SMC %#x(%#x, 0, 0): GNSS TZPC\n", KGNSS_SMC_CONN_IF,
		 KGNSS_SMC_CONN_TZPC_GNSS);
	arm_smccc_smc(KGNSS_SMC_CONN_IF, KGNSS_SMC_CONN_TZPC_GNSS, 0, 0, 0, 0,
		      0, 0, &res);
	dev_info(g->dev, "TZPC SMC returned %#lx\n", res.a0);
	if (res.a0)
		return -EIO;

	for (i = 0; i < ARRAY_SIZE(dbus); i++) {
		writel(dbus[i], g->baaw + KGNSS_BAAW_DBUS + 4 * i);
		if (readl(g->baaw + KGNSS_BAAW_DBUS + 4 * i) != dbus[i])
			bad++;
	}
	for (i = 0; i < ARRAY_SIZE(cmgp); i++) {
		writel(cmgp[i], g->baaw + 4 * i);
		if (readl(g->baaw + 4 * i) != cmgp[i])
			bad++;
	}
	dev_info(g->dev,
		 "BAAW: DRAM %#x-%#x and %#x-%#x -> %#x (pages), %d mismatches on read-back\n",
		 view, view + pages, view2, view2 + pages, target, bad);
	return 0;
}

static int kgnss_verify_fw(struct kgnss *g, u32 size)
{
	struct arm_smccc_res res;
	phys_addr_t base = g->shm_phys + KGNSS_CODE_OFFSET;

	if (!fw_verify) {
		dev_warn(g->dev, "fw_verify=0: image not verified, no stage-2 grant\n");
		return 0;
	}

	dev_info(g->dev, "HVC %#x(%#llx, %pa, %#x, %#x): verify GNSS\n",
		 KGNSS_HVC_VERIFY_SUBSYSTEM_FW,
		 ((u64)KGNSS_S2MPU_FW_ID << 32) | KGNSS_S2MPU_GNSS, &base, size,
		 KGNSS_CODE_ALLOWED);
	arm_smccc_hvc(KGNSS_HVC_VERIFY_SUBSYSTEM_FW,
		      ((u64)KGNSS_S2MPU_FW_ID << 32) | KGNSS_S2MPU_GNSS, base,
		      size, KGNSS_CODE_ALLOWED, 0, 0, 0, &res);
	dev_info(g->dev, "HVC verify returned %#lx\n", res.a0);
	if (res.a0)
		return -EIO;

	arm_smccc_hvc(KGNSS_HVC_REQUEST_FW_STAGE2_AP, KGNSS_S2MPU_GNSS, 0, 0, 0,
		      0, 0, 0, &res);
	dev_info(g->dev, "HVC %#x(%u): stage 2 returned %#lx\n",
		 KGNSS_HVC_REQUEST_FW_STAGE2_AP, KGNSS_S2MPU_GNSS, res.a0);
	return res.a0 ? -EACCES : 0;
}

/* ---- Power --------------------------------------------------------------- */

static void kgnss_core_irqs(struct kgnss *g, bool on)
{
	if (on == g->irqs_on)
		return;
	g->irqs_on = on;
	if (on) {
		enable_irq(g->irq_active);
		enable_irq(g->irq_wdt);
	} else {
		disable_irq(g->irq_active);
		/* the watchdog handler may have masked it already */
		if (!g->wdt_masked)
			disable_irq(g->irq_wdt);
		g->wdt_masked = false;
	}
}

static int kgnss_wait_sw_init(struct kgnss *g)
{
	if (!sw_init_wait)
		return 0;
	if (!wait_for_completion_timeout(&g->sw_init_cmpl,
				msecs_to_jiffies(KGNSS_SW_INIT_TIMEOUT_MS))) {
		dev_err(g->dev, "no SW_INIT within %d ms\n",
			KGNSS_SW_INIT_TIMEOUT_MS);
		return -ETIMEDOUT;
	}
	return 0;
}

/* kepler_power_on(); called with g->lock held */
static int kgnss_power_on(struct kgnss *g)
{
	int err;

	if (g->state != KGNSS_OFFLINE) {
		dev_err(g->dev, "power on: state is %s, not offline\n",
			kgnss_state_names[g->state]);
		return -EPERM;
	}

	kgnss_pmu_dump(g, "before power on");
	if (kgnss_pmu_is_on(g)) {
		/* The stock driver asserts reset here; start from off instead. */
		dev_warn(g->dev, "already powered: asserting reset first\n");
		err = kgnss_pmu_reset_assert(g);
		if (err)
			return err;
	}

	if (!g->ipc_cleared) {
		/* shmem_init_ipc_map(): the IPC area starts zeroed */
		memset(g->shm + KGNSS_IPC_OFFSET, 0, KGNSS_IPC_SIZE);
		wmb();
		g->ipc_cleared = true;
	}

	kgnss_mbox_start(g);
	reinit_completion(&g->sw_init_cmpl);

	err = kgnss_pmu_init(g);
	if (!err)
		err = kgnss_wait_sw_init(g);
	kgnss_pmu_dump(g, "after power on");
	if (err)
		goto fail;

	msleep(100);
	err = kgnss_tzpc_and_baaw(g);
	if (err)
		goto fail;
	kgnss_core_irqs(g, true);
	kgnss_set_state(g, KGNSS_ONLINE);
	return 0;

fail:
	dev_err(g->dev, "power on failed (%d), asserting reset\n", err);
	kgnss_pmu_reset_assert(g);
	return err;
}

/* kepler_hold_reset(); called with g->lock held */
static int kgnss_hold_reset(struct kgnss *g)
{
	int err;

	if (g->state == KGNSS_OFFLINE || g->state == KGNSS_HOLD_RESET) {
		dev_err(g->dev, "hold reset: state is %s\n",
			kgnss_state_names[g->state]);
		return -EPERM;
	}

	kgnss_core_irqs(g, false);
	err = kgnss_pmu_reset_assert(g);
	msleep(50);
	kgnss_mbox_sw_reset(g);
	kgnss_set_state(g, KGNSS_HOLD_RESET);
	return err;
}

/* kepler_release_reset(); called with g->lock held */
static int kgnss_release_reset(struct kgnss *g)
{
	int err;

	if (g->state != KGNSS_HOLD_RESET) {
		dev_err(g->dev, "release reset: state is %s, not hold_reset\n",
			kgnss_state_names[g->state]);
		return -EPERM;
	}

	kgnss_mbox_start(g);
	reinit_completion(&g->sw_init_cmpl);
	err = kgnss_pmu_reset_release(g);
	if (!err)
		err = kgnss_wait_sw_init(g);
	if (err) {
		kgnss_pmu_dump(g, "release reset failed");
		return -EIO;
	}
	msleep(100);
	err = kgnss_tzpc_and_baaw(g);
	if (err)
		return err;
	kgnss_core_irqs(g, true);
	g->reset_count++;
	kgnss_set_state(g, KGNSS_ONLINE);
	dev_info(g->dev, "reset count %u\n", g->reset_count);
	return 0;
}

/* kepler_power "off": from any state, so that a core left on can be stopped */
static int kgnss_power_off(struct kgnss *g)
{
	int err;

	if (g->state == KGNSS_ONLINE || g->state == KGNSS_FAULT)
		return kgnss_hold_reset(g);

	err = kgnss_pmu_reset_assert(g);
	kgnss_pmu_dump(g, "after reset assert");
	return err;
}

/* kepler_req_bcmd(); called with g->lock held */
static int kgnss_bcmd(struct kgnss *g, u16 cmd, u16 flags, u32 p1, u32 p2,
		      u32 *ret_val)
{
	long left;

	if (g->state != KGNSS_ONLINE)
		return -EPERM;

	kgnss_sr_set(g, KGNSS_BCMD_CTRL0, ((u32)flags << 16) | cmd);
	kgnss_sr_set(g, KGNSS_BCMD_CTRL1, p1);
	kgnss_sr_set(g, KGNSS_BCMD_CTRL2, p2);
	kgnss_sr_set(g, KGNSS_BCMD_CTRL3, 0xff);	/* not yet answered */
	reinit_completion(&g->bcmd_cmpl);
	kgnss_mbox_ring(g, KGNSS_INT_BCMD);

	dev_info(g->dev, "BCMD cmd %#x flags %#x param1 %#x param2 %#x\n", cmd,
		 flags, p1, p2);
	if (cmd == KGNSS_BCMD_BRANCH) {
		*ret_val = 0;
		return 0;
	}

	left = wait_for_completion_interruptible_timeout(&g->bcmd_cmpl,
				msecs_to_jiffies(KGNSS_BCMD_TIMEOUT_MS));
	if (left == 0) {
		dev_err(g->dev, "BCMD %#x timed out\n", cmd);
		return -EIO;
	}
	*ret_val = kgnss_sr_get(g, KGNSS_BCMD_CTRL3);
	dev_info(g->dev, "BCMD %#x returned %#x\n", cmd, *ret_val);
	return 0;
}

/* ---- IPC queues ---------------------------------------------------------- */

static u32 kgnss_qreg(struct kgnss *g, unsigned int n)
{
	return READ_ONCE(((u32 *)(g->shm + KGNSS_QREG_OFFSET))[n]);
}

static void kgnss_set_qreg(struct kgnss *g, unsigned int n, u32 v)
{
	WRITE_ONCE(((u32 *)(g->shm + KGNSS_QREG_OFFSET))[n], v);
}

static void kgnss_circ_read(void *dst, const u8 *q, u32 qsize, u32 out, u32 len)
{
	u32 first = min(len, qsize - out);

	memcpy(dst, q + out, first);
	if (len > first)
		memcpy(dst + first, q, len - first);
}

static void kgnss_circ_write(u8 *q, const void *src, u32 qsize, u32 in, u32 len)
{
	u32 first = min(len, qsize - in);

	memcpy(q + in, src, first);
	if (len > first)
		memcpy(q, src + first, len - first);
}

static void kgnss_rx_work(struct work_struct *work)
{
	struct kgnss *g = container_of(work, struct kgnss, rx_work);
	const u8 *q = g->shm + KGNSS_RXQ_OFFSET;
	u32 qsize = KGNSS_RXQ_SIZE, in, out, rest;
	u8 hdr[KGNSS_HDR_SIZE] = { };
	bool got = false;

	in = kgnss_qreg(g, KGNSS_QREG_RX_HEAD);
	out = kgnss_qreg(g, KGNSS_QREG_RX_TAIL);
	if (in >= qsize || out >= qsize) {
		dev_err_ratelimited(g->dev, "RX queue invalid: in %u out %u\n",
				    in, out);
		return;
	}
	dma_rmb();
	rest = in >= out ? in - out : qsize - out + in;

	while (rest > 0) {
		struct sk_buff *skb;
		u32 len, tot;

		if (rest < KGNSS_HDR_SIZE)
			goto bad;
		kgnss_circ_read(hdr, q, qsize, out, KGNSS_HDR_SIZE);
		if (get_unaligned_le16(hdr) != KGNSS_HDR_START)
			goto bad;
		len = get_unaligned_le16(hdr + 6);	/* header included */
		tot = ALIGN(len, 4);
		if (len < KGNSS_HDR_SIZE || tot > rest)
			goto bad;

		skb = alloc_skb(tot, GFP_KERNEL);
		if (!skb) {
			dev_err_ratelimited(g->dev, "RX: no memory\n");
			break;
		}
		kgnss_circ_read(skb_put(skb, tot), q, qsize, out, tot);
		/* rx_frame_with_link_header(): the padding stays */
		skb_pull(skb, KGNSS_HDR_SIZE);
		if (trace_ipc)
			print_hex_dump(KERN_INFO, "gnss rx: ", DUMP_PREFIX_OFFSET,
				       16, 1, skb->data, min(skb->len, 64u), false);

		if (skb_queue_len(&g->rxq) >= KGNSS_MAX_RXQ_LEN) {
			dev_err_ratelimited(g->dev, "RX: queue full, dropping\n");
			kfree_skb(skb);
		} else {
			skb_queue_tail(&g->rxq, skb);
			got = true;
		}
		g->rx_frames++;
		rest -= tot;
		out += tot;
		if (out >= qsize)
			out -= qsize;
	}
	kgnss_set_qreg(g, KGNSS_QREG_RX_TAIL, out);
	goto done;

bad:
	g->rx_bad++;
	dev_err_ratelimited(g->dev,
			    "RX: bad frame at %u (header %*ph, %u left), dropping the queue\n",
			    out, KGNSS_HDR_SIZE, hdr, rest);
	kgnss_set_qreg(g, KGNSS_QREG_RX_TAIL, in);
done:
	if (got)
		wake_up_interruptible(&g->wq);
}

static ssize_t kgnss_send(struct kgnss *g, const char __user *data,
			  size_t count)
{
	u8 *q = g->shm + KGNSS_TXQ_OFFSET;
	u32 qsize = KGNSS_TXQ_SIZE, in, out, space;
	size_t tot = ALIGN(KGNSS_HDR_SIZE + count, 4);
	unsigned int tries = 0;
	u8 *buf;
	int err = 0;

	if (KGNSS_HDR_SIZE + count > U16_MAX || tot >= qsize)
		return -EMSGSIZE;

	buf = kzalloc(tot, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	if (copy_from_user(buf + KGNSS_HDR_SIZE, data, count)) {
		kfree(buf);
		return -EFAULT;
	}

	mutex_lock(&g->tx_lock);
	/* exynos_build_header() */
	put_unaligned_le16(KGNSS_HDR_START, buf);
	put_unaligned_le16(++g->frame_seq, buf + 2);
	put_unaligned_le16(KGNSS_HDR_SINGLE, buf + 4);
	put_unaligned_le16(KGNSS_HDR_SIZE + count, buf + 6);
	buf[8] = 0;		/* channel */
	buf[9] = ++g->ch_seq;

	for (;;) {
		in = kgnss_qreg(g, KGNSS_QREG_TX_HEAD);
		out = kgnss_qreg(g, KGNSS_QREG_TX_TAIL);
		if (in >= qsize || out >= qsize) {
			dev_err_ratelimited(g->dev,
					    "TX queue invalid: in %u out %u, resetting\n",
					    in, out);
			kgnss_set_qreg(g, KGNSS_QREG_TX_HEAD, 0);
			kgnss_set_qreg(g, KGNSS_QREG_TX_TAIL, 0);
			err = -EIO;
			goto out;
		}
		space = in < out ? out - in - 1 : qsize + out - in - 1;
		if (space >= tot)
			break;
		if (++tries > 100) {
			dev_err_ratelimited(g->dev, "TX queue full\n");
			err = -ENOSPC;
			goto out;
		}
		usleep_range(1000, 2000);
	}

	if (trace_ipc)
		print_hex_dump(KERN_INFO, "gnss tx: ", DUMP_PREFIX_OFFSET, 16, 1,
			       buf + KGNSS_HDR_SIZE, min_t(size_t, count, 64), false);
	kgnss_circ_write(q, buf, qsize, in, tot);
	wmb();
	in += tot;
	if (in >= qsize)
		in -= qsize;
	kgnss_set_qreg(g, KGNSS_QREG_TX_HEAD, in);
	kgnss_set_qreg(g, KGNSS_QREG_TX_IPC_MSG, KGNSS_TX_IPC_MSG_VAL);
	wmb();
	kgnss_mbox_ring(g, KGNSS_INT_IPC_MSG);
	g->tx_frames++;
out:
	mutex_unlock(&g->tx_lock);
	kfree(buf);
	return err ? err : count;
}

/* ---- Character device ---------------------------------------------------- */

static struct kgnss *kgnss_from_file(struct file *f)
{
	return container_of(f->private_data, struct kgnss, misc);
}

static int kgnss_open(struct inode *inode, struct file *f)
{
	struct kgnss *g = kgnss_from_file(f);

	dev_info(g->dev, "gnss_ipc opened (%d) by %s\n",
		 atomic_inc_return(&g->opened), current->comm);
	return 0;
}

static int kgnss_release(struct inode *inode, struct file *f)
{
	struct kgnss *g = kgnss_from_file(f);

	if (atomic_dec_and_test(&g->opened))
		skb_queue_purge(&g->rxq);
	dev_info(g->dev, "gnss_ipc closed (%d) by %s\n",
		 atomic_read(&g->opened), current->comm);
	return 0;
}

static __poll_t kgnss_poll(struct file *f, poll_table *wait)
{
	struct kgnss *g = kgnss_from_file(f);
	enum kgnss_state s;

	poll_wait(f, &g->wq, wait);
	s = READ_ONCE(g->state);
	if (!skb_queue_empty(&g->rxq) && s == KGNSS_ONLINE)
		return EPOLLIN | EPOLLRDNORM;
	if (s == KGNSS_OFFLINE || s == KGNSS_FAULT)
		return EPOLLHUP;
	return 0;
}

/*
 * As in the vendor's misc_read()/misc_write(): with the core not online,
 * both return SIGHUP (1) instead of an error, and read() of an empty queue
 * returns 0; the daemon is written against that.
 */
static ssize_t kgnss_read(struct file *f, char __user *buf, size_t count,
			  loff_t *pos)
{
	struct kgnss *g = kgnss_from_file(f);
	struct sk_buff *skb;
	size_t n;

	if (READ_ONCE(g->state) != KGNSS_ONLINE)
		return SIGHUP;

	skb = skb_dequeue(&g->rxq);
	if (!skb)
		return 0;

	n = min_t(size_t, skb->len, count);
	if (copy_to_user(buf, skb->data, n)) {
		kfree_skb(skb);
		return -EFAULT;
	}
	if (skb->len > count) {
		skb_pull(skb, count);
		skb_queue_head(&g->rxq, skb);
	} else {
		kfree_skb(skb);
	}
	return n;
}

static ssize_t kgnss_write(struct file *f, const char __user *data,
			   size_t count, loff_t *pos)
{
	struct kgnss *g = kgnss_from_file(f);

	if (READ_ONCE(g->state) != KGNSS_ONLINE)
		return SIGHUP;
	return kgnss_send(g, data, count);
}

static int kgnss_copy_in(struct kgnss *g, unsigned long arg, bool verify)
{
	struct kgnss_fw_args a;
	int err;

	if (copy_from_user(&a, (void __user *)arg, sizeof(a)))
		return -EFAULT;

	dev_info(g->dev, "%s: offset %#x size %#x\n",
		 verify ? "LOAD_FIRMWARE" : "LOAD_DATA", a.offset, a.size);
	/* parsing_load_firmware()/parsing_load_data() */
	if (a.offset < KGNSS_CODE_OFFSET ||
	    a.offset - KGNSS_CODE_OFFSET > KGNSS_CODE_ALLOWED ||
	    a.size > KGNSS_CODE_ALLOWED)
		return -EFAULT;
	/* shmem_copy_reserved_from_user() */
	if (a.size > KGNSS_SHM_SIZE || a.offset > KGNSS_SHM_SIZE - a.size)
		return -EFAULT;
	if (a.offset + a.size > KGNSS_CODE_OFFSET + KGNSS_CODE_ALLOWED)
		dev_warn(g->dev, "image ends past the code area, at %#x\n",
			 a.offset + a.size);

	if (copy_from_user(g->shm + a.offset, a.bin, a.size))
		return -EFAULT;
	wmb();

	if (!verify)
		return 0;

	mutex_lock(&g->lock);
	err = kgnss_verify_fw(g, a.size);
	mutex_unlock(&g->lock);
	return err;
}

static int kgnss_copy_out(struct kgnss *g, unsigned long arg)
{
	struct kgnss_fw_args a;

	if (copy_from_user(&a, (void __user *)arg, sizeof(a)))
		return -EFAULT;
	if (a.size > KGNSS_SHM_SIZE || a.offset > KGNSS_SHM_SIZE - a.size)
		return -EFAULT;
	return copy_to_user(a.bin, g->shm + a.offset, a.size) ? -EFAULT : 0;
}

static int kgnss_ioctl_bcmd(struct kgnss *g, unsigned long arg)
{
	struct kgnss_bcmd_args a;
	u32 ret_val = 0;
	int err;

	if (copy_from_user(&a, (void __user *)arg, sizeof(a)))
		return -EFAULT;
	mutex_lock(&g->lock);
	err = kgnss_bcmd(g, a.cmd_id, a.flags, a.param1, a.param2, &ret_val);
	mutex_unlock(&g->lock);
	if (err)
		return err;
	a.ret_val = ret_val;
	return copy_to_user((void __user *)arg, &a, sizeof(a)) ? -EFAULT : 0;
}

static int kgnss_ioctl_fault(struct kgnss *g, unsigned long arg)
{
	u32 size;

	reinit_completion(&g->fault_cmpl);
	kgnss_mbox_ring(g, KGNSS_INT_REQ_FAULT_INFO);
	if (!wait_for_completion_timeout(&g->fault_cmpl, msecs_to_jiffies(1000))) {
		/*
		 * The stock ioctl returns 0 here (no dump), not an error: the
		 * core only answers once its patch runs, and the daemon asks
		 * after every failed code load.
		 */
		dev_err(g->dev, "fault info request timed out, no dump\n");
		return 0;
	}
	size = kgnss_sr_get(g, KGNSS_BCMD_CTRL3);
	dev_info(g->dev, "fault info: %#x bytes\n", size);
	if (size > KGNSS_FAULT_SIZE)
		return -EFAULT;
	if (size && copy_to_user((void __user *)arg, g->shm + KGNSS_FAULT_OFFSET,
				 size))
		return -EFAULT;
	return size;
}

static long kgnss_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct kgnss *g = kgnss_from_file(f);
	struct kgnss_apreg ap;
	int err;

	if (trace_ioctl)
		dev_info(g->dev, "ioctl %#x (nr %#x) by %s, state %s\n", cmd,
			 _IOC_NR(cmd), current->comm, kgnss_state_names[g->state]);

	switch (cmd) {
	case KGNSS_IOCTL_POWER_ON:
		dev_info(g->dev, "ioctl POWER_ON by %s\n", current->comm);
		mutex_lock(&g->lock);
		err = kgnss_power_on(g);
		mutex_unlock(&g->lock);
		return err;
	case KGNSS_IOCTL_RESET:
		dev_info(g->dev, "ioctl RESET (hold) by %s\n", current->comm);
		mutex_lock(&g->lock);
		err = kgnss_hold_reset(g);
		mutex_unlock(&g->lock);
		skb_queue_purge(&g->rxq);
		return err;
	case KGNSS_IOCTL_RELEASE_RESET:
		dev_info(g->dev, "ioctl RELEASE_RESET by %s\n", current->comm);
		mutex_lock(&g->lock);
		err = kgnss_release_reset(g);
		mutex_unlock(&g->lock);
		return err;
	case KGNSS_IOCTL_REQ_BCMD:
		return kgnss_ioctl_bcmd(g, arg);
	case KGNSS_IOCTL_LOAD_FIRMWARE:
		return kgnss_copy_in(g, arg, true);
	case KGNSS_IOCTL_LOAD_DATA:
		return kgnss_copy_in(g, arg, false);
	case KGNSS_IOCTL_READ_FIRMWARE:
		return kgnss_copy_out(g, arg);
	case KGNSS_IOCTL_REQ_FAULT_INFO:
		dev_info(g->dev, "ioctl REQ_FAULT_INFO\n");
		return kgnss_ioctl_fault(g, arg);
	case KGNSS_IOCTL_READ_SHMEM_SIZE:
		return KGNSS_SHM_SIZE;
	case KGNSS_IOCTL_READ_RESET_COUNT:
		return g->reset_count;
	case KGNSS_IOCTL_GET_APREG:
		/*
		 * The stock module reads offsets of another SoC here
		 * (pmu-gnss.h: 0x3990, 0x3994, 0x48, 0x4c); give the real
		 * CTRL_NS, CTRL_S, STATUS and GNSS_IN instead.
		 */
		regmap_read(g->pmu, KGNSS_PMU_CTRL_NS, &ap.ctrl_ns);
		regmap_read(g->pmu, KGNSS_PMU_CTRL_S, &ap.ctrl_s);
		regmap_read(g->pmu, KGNSS_PMU_STATUS, &ap.stat);
		regmap_read(g->pmu, KGNSS_PMU_IN, &ap.debug);
		return copy_to_user((void __user *)arg, &ap, sizeof(ap)) ?
		       -EFAULT : 0;
	case KGNSS_IOCTL_CHANGE_SENSOR_GPIO:
	case KGNSS_IOCTL_CHANGE_TCXO_MODE:
	case KGNSS_IOCTL_SET_SENSOR_POWER:
		/* No implementation on this SoC in the stock module either */
		dev_info(g->dev, "ioctl %#x not supported\n", cmd);
		return -EFAULT;
	case KGNSS_IOCTL_SET_WATCHDOG_RESET:
		dev_warn(g->dev, "ioctl SET_WATCHDOG_RESET refused\n");
		return -EINVAL;
	case KGNSS_IOCTL_GET_SWREG:
	default:
		dev_info(g->dev, "ioctl %#x refused\n", cmd);
		return -EINVAL;
	}
}

static const struct file_operations kgnss_fops = {
	.owner		= THIS_MODULE,
	.open		= kgnss_open,
	.release	= kgnss_release,
	.poll		= kgnss_poll,
	.read		= kgnss_read,
	.write		= kgnss_write,
	.unlocked_ioctl	= kgnss_ioctl,
	.llseek		= noop_llseek,
};

/* ---- sysfs --------------------------------------------------------------- */

static ssize_t kepler_status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct kgnss *g = dev_get_drvdata(dev);
	u32 cfg = 0, st = 0, ns = 0, s = 0, in = 0;
	int n;

	regmap_read(g->pmu, KGNSS_PMU_CONFIGURATION, &cfg);
	regmap_read(g->pmu, KGNSS_PMU_STATUS, &st);
	regmap_read(g->pmu, KGNSS_PMU_CTRL_NS, &ns);
	regmap_read(g->pmu, KGNSS_PMU_CTRL_S, &s);
	regmap_read(g->pmu, KGNSS_PMU_IN, &in);

	n = sysfs_emit(buf,
		       "state %s\nPMU CONFIGURATION %#x STATUS %#x CTRL_NS %#x CTRL_S %#x IN %#x\n"
		       "sw_init %u resets %u rx_frames %u tx_frames %u rxq %u opened %d\n",
		       kgnss_state_names[g->state], cfg, st, ns, s, in,
		       g->sw_init_count, g->reset_count, g->rx_frames,
		       g->tx_frames, skb_queue_len(&g->rxq),
		       atomic_read(&g->opened));
	n += sysfs_emit_at(buf, n,
			   "mbox irqs bcmd %u fault %u ipc %u wake_clr %u simple_lock %u; rx_bad %u\n",
			   g->mbox_irqs[KGNSS_IRQ_BCMD],
			   g->mbox_irqs[KGNSS_IRQ_RSP_FAULT_INFO],
			   g->mbox_irqs[KGNSS_IRQ_IPC_MSG], g->mbox_irqs[4],
			   g->mbox_irqs[KGNSS_IRQ_SIMPLE_LOCK], g->rx_bad);
	/* The mailbox and queues only once this driver has powered the core */
	if (g->state != KGNSS_OFFLINE)
		n += sysfs_emit_at(buf, n,
				   "mbox SR %#x %#x %#x %#x INTSR0 %#x INTMR0 %#x\n"
				   "TX head %u tail %u RX head %u tail %u tx_ipc_msg %#x rx_ipc_msg %#x\n",
				   kgnss_sr_get(g, 0), kgnss_sr_get(g, 1),
				   kgnss_sr_get(g, 2), kgnss_sr_get(g, 3),
				   readl(g->mbox + KGNSS_MBOX_INTSR0),
				   readl(g->mbox + KGNSS_MBOX_INTMR0),
				   kgnss_qreg(g, KGNSS_QREG_TX_HEAD),
				   kgnss_qreg(g, KGNSS_QREG_TX_TAIL),
				   kgnss_qreg(g, KGNSS_QREG_RX_HEAD),
				   kgnss_qreg(g, KGNSS_QREG_RX_TAIL),
				   kgnss_qreg(g, KGNSS_QREG_TX_IPC_MSG),
				   kgnss_qreg(g, KGNSS_QREG_RX_IPC_MSG));
	return n;
}
static DEVICE_ATTR_RO(kepler_status);

static ssize_t kepler_power_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct kgnss *g = dev_get_drvdata(dev);
	int err;

	mutex_lock(&g->lock);
	if (sysfs_streq(buf, "on"))
		err = kgnss_power_on(g);
	else if (sysfs_streq(buf, "off"))
		err = kgnss_power_off(g);
	else if (sysfs_streq(buf, "release"))
		err = kgnss_release_reset(g);
	else
		err = -EINVAL;
	mutex_unlock(&g->lock);
	return err ? err : count;
}
static DEVICE_ATTR_WO(kepler_power);

static struct attribute *kgnss_attrs[] = {
	&dev_attr_kepler_status.attr,
	&dev_attr_kepler_power.attr,
	NULL,
};
/*
 * Not "power"/"status": the driver core's PM directory is already called
 * "power". The group is added in probe, before /dev/gnss_ipc exists, so a
 * failure leaves nothing registered.
 */
static const struct attribute_group kgnss_group = {
	.attrs = kgnss_attrs,
};

/* ---- Probe --------------------------------------------------------------- */

static int kgnss_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct kgnss *g;
	struct resource res;
	int irq, err;

	g = devm_kzalloc(dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;
	g->dev = dev;
	mutex_init(&g->lock);
	mutex_init(&g->tx_lock);
	spin_lock_init(&g->mbox_lock);
	init_completion(&g->sw_init_cmpl);
	init_completion(&g->bcmd_cmpl);
	init_completion(&g->fault_cmpl);
	init_waitqueue_head(&g->wq);
	skb_queue_head_init(&g->rxq);
	INIT_WORK(&g->rx_work, kgnss_rx_work);
	atomic_set(&g->opened, 0);
	g->state = KGNSS_OFFLINE;
	platform_set_drvdata(pdev, g);

	g->pmu = syscon_regmap_lookup_by_phandle(dev->of_node,
						 "samsung,pmu-syscon");
	if (IS_ERR(g->pmu))
		return dev_err_probe(dev, PTR_ERR(g->pmu), "no PMU\n");

	g->mbox = devm_platform_ioremap_resource_byname(pdev, "mbox");
	if (IS_ERR(g->mbox))
		return PTR_ERR(g->mbox);
	g->baaw = devm_platform_ioremap_resource_byname(pdev, "baaw");
	if (IS_ERR(g->baaw))
		return PTR_ERR(g->baaw);

	err = of_reserved_mem_region_to_resource(dev->of_node, 0, &res);
	if (err)
		return dev_err_probe(dev, err, "no memory-region\n");
	if (resource_size(&res) != KGNSS_SHM_SIZE)
		return dev_err_probe(dev, -EINVAL, "memory-region is %pR, not 6 MiB\n",
				     &res);
	g->shm_phys = res.start;
	g->shm = devm_memremap(dev, res.start, KGNSS_SHM_SIZE, MEMREMAP_WC);
	if (IS_ERR(g->shm))
		return PTR_ERR(g->shm);

	irq = platform_get_irq_byname(pdev, "mbox");
	if (irq < 0)
		return irq;
	err = devm_request_irq(dev, irq, kgnss_mbox_irq, 0, "gnss_mailbox", g);
	if (err)
		return err;

	irq = platform_get_irq_byname(pdev, "sw_init");
	if (irq < 0)
		return irq;
	err = devm_request_irq(dev, irq, kgnss_sw_init_irq, 0,
			       "kepler_sw_init", g);
	if (err)
		return err;

	g->irq_active = platform_get_irq_byname(pdev, "active");
	if (g->irq_active < 0)
		return g->irq_active;
	err = devm_request_threaded_irq(dev, g->irq_active, NULL,
					kgnss_active_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"kepler_active", g);
	if (err)
		return err;

	g->irq_wdt = platform_get_irq_byname(pdev, "watchdog");
	if (g->irq_wdt < 0)
		return g->irq_wdt;
	err = devm_request_irq(dev, g->irq_wdt, kgnss_wdt_irq, IRQF_NO_AUTOEN,
			       "kepler_wdt", g);
	if (err)
		return err;

	err = devm_device_add_group(dev, &kgnss_group);
	if (err)
		return dev_err_probe(dev, err, "sysfs attributes\n");

	g->misc.minor = MISC_DYNAMIC_MINOR;
	g->misc.name = "gnss_ipc";
	g->misc.fops = &kgnss_fops;
	g->misc.parent = dev;
	g->misc.mode = 0660;
	err = misc_register(&g->misc);
	if (err)
		return err;

	kgnss_pmu_dump(g, "probe");
	dev_info(dev, "Kepler at %pR; /dev/gnss_ipc ready, core not powered\n",
		 &res);
	return 0;
}

static void kgnss_remove(struct platform_device *pdev)
{
	struct kgnss *g = platform_get_drvdata(pdev);

	misc_deregister(&g->misc);
	mutex_lock(&g->lock);
	if (g->state == KGNSS_ONLINE || g->state == KGNSS_FAULT)
		kgnss_hold_reset(g);
	if (g->state != KGNSS_OFFLINE)
		writel(~0u, g->mbox + KGNSS_MBOX_INTMR0);
	mutex_unlock(&g->lock);
	cancel_work_sync(&g->rx_work);
	skb_queue_purge(&g->rxq);
}

static const struct of_device_id kgnss_of_match[] = {
	{ .compatible = "samsung,exynos2200-gnss" },
	{ }
};
/* No MODULE_DEVICE_TABLE: load it by hand. */

static struct platform_driver kgnss_driver = {
	.probe = kgnss_probe,
	.remove = kgnss_remove,
	.driver = {
		.name = "exynos2200-gnss",
		.of_match_table = kgnss_of_match,
	},
};
module_platform_driver(kgnss_driver);

MODULE_DESCRIPTION("Exynos 2200 Kepler GNSS core: power, boot commands and /dev/gnss_ipc (bring-up)");
MODULE_LICENSE("GPL");
