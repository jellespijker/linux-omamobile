// SPDX-License-Identifier: GPL-2.0
//
// Exynos Generic power domain support.
//
// Copyright (c) 2012 Samsung Electronics Co., Ltd.
//		http://www.samsung.com
//
// Implementation of Exynos specific power domain control which is used in
// conjunction with runtime-pm. Support for both device-tree and non-device-tree
// based power domain support is included.

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/mfd/syscon.h>
#include <linux/pm_domain.h>
#include <linux/delay.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/pm_runtime.h>
#include <linux/suspend.h>
#include <linux/io.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#define EXYNOS_SMC_CMD_PREPARE_PD_ONOFF		0x82000410
#define EXYNOS_GET_IN_PD_DOWN			0
#define EXYNOS_WAKEUP_PD_DOWN			1
#define EXYNOS_RUNTIME_PM_TZPC_GROUP		2

/*
 * Calls into the hypervisor that the Exynos 2200 vendor kernel makes after
 * the one above, for a block with a stage-2 memory protection unit (S2MPU)
 * in front of its bus masters: HVC_FID_BACKUP_RESTORE_S2MPU and
 * HVC_FID_GET_S2MPU_PD_BITMAP of include/soc/samsung/exynos-hvc.h, used by
 * exynos_pd_backup_s2mpu(), exynos_pd_restore_s2mpu() and
 * get_s2mpu_pd_bitmap() in drivers/soc/samsung/exynos-s2mpu.c. The domain's
 * number for them is what the call above returns in its second register.
 */
#define EXYNOS_HVC_BACKUP_RESTORE_S2MPU		0xc6000108
#define EXYNOS_HVC_GET_S2MPU_PD_BITMAP		0xc6000109
#define EXYNOS_PD_S2MPU_BACKUP			0
#define EXYNOS_PD_S2MPU_RESTORE			1
#define EXYNOS_HVC_UNK				(-1UL)

/*
 * What the restore does, as far as the vendor sources show it (the
 * hypervisor itself is not public): it takes only the operation and the
 * domain number, so the hypervisor alone knows which S2MPU instances belong
 * to the domain and with which configuration (exynos_pd_restore_s2mpu() in
 * drivers/soc/samsung/exynos-s2mpu.c). The vendor kernel restores without
 * any backup before it on a domain's first power-on
 * (pmucal_local_enable(), first_on, in
 * drivers/soc/samsung/cal-if/pmucal/pmucal_local.c), so the hypervisor holds
 * a valid configuration from boot; a backup is only made at power-off, while
 * the block still has power. UFS's S2MPU is an instance of its own ("UFS",
 * 33 in the stock device tree's instance-names, HSI1's is 31) in a block
 * with no power domain, which the vendor kernel never backs up or restores.
 *
 * To see a fault instead of only its effect on the bus master, the fault
 * reporting of the vendor kernel's S2MPU driver: HVC_CMD_INIT_S2MPUFD hands
 * the hypervisor a buffer of one struct s2mpu_fault_info per instance, and
 * on an instance's interrupt HVC_CMD_GET_S2MPUFD_FAULT_INFO fills that
 * instance's entry and clears the interrupt (exynos_s2mpu_probe() and
 * exynos_s2mpu_irq_handler()). The layout is that of
 * include/soc/samsung/exynos-s2mpu.h, which the hypervisor checks by size.
 */
#define EXYNOS_HVC_INIT_S2MPUFD			0xc6000601
#define EXYNOS_HVC_GET_S2MPUFD_FAULT_INFO	0xc6000602
#define EXYNOS_S2MPU_MAX_FAULTS			8
#define EXYNOS_S2MPU_MAX_REPORTS		32

struct exynos_s2mpu_mptc {
	u32 valid;
	u32 ppn;
	u32 vid;
	u32 granule;
	u32 ap;
};

struct exynos_s2mpu_fault_mptc {
	u32 set;
	struct exynos_s2mpu_mptc mptc[4];
};

struct exynos_s2mpu_fault {
	u32 addr_low;
	u32 addr_high;
	u32 vid;
	u32 type;
	u32 rw;
	u32 len;
	u32 axid;
	u32 context;
	u32 subsystem;
	u32 blacklist_owner;
	struct exynos_s2mpu_fault_mptc mptc[2];
};

struct exynos_s2mpu_fault_info {
	u32 fault_cnt;
	struct exynos_s2mpu_fault info[EXYNOS_S2MPU_MAX_FAULTS];
};

static_assert(sizeof(struct exynos_s2mpu_fault_info) == 0x684);

/* One S2MPU instance whose fault interrupt is reported */
struct exynos_s2mpu_irq {
	struct device *dev;
	struct exynos_s2mpu_fault_info *info;
	const char *name;
	u32 instance;
	unsigned int reports;
};

#define to_exynos_pd(gpd) container_of_const(gpd, struct exynos_pm_domain, pd)

/*
 * Bring-up, for a domain with a register sequence: stop the power-on after
 * its first step (1: the PMU has switched the domain on) or its second (2:
 * the access controller is restored too), leave the domain as it then is
 * and fail the power-on. 0 runs all of it.
 */
static unsigned int seq_stop_after;
module_param(seq_stop_after, uint, 0644);
MODULE_PARM_DESC(seq_stop_after,
		 "Stop a domain's power-on sequence after step 1 (PMU) or 2 (SMC); 0 for all of it (bring-up)");

static bool skip_s2mpu;
module_param(skip_s2mpu, bool, 0644);
MODULE_PARM_DESC(skip_s2mpu,
		 "Do not ask the hypervisor to restore or save a domain's S2MPU (bring-up)");

static bool s2mpu_faults = true;
module_param(s2mpu_faults, bool, 0444);
MODULE_PARM_DESC(s2mpu_faults,
		 "Report the faults of the S2MPU instances a domain lists in its interrupts");

/*
 * Bring-up, Exynos 2200 G3D: the domain is never switched off unless this is
 * set, so that nothing switches it off by itself (genpd turns unused domains
 * off at the end of boot) before the power-off has been tried by hand.
 */
static bool g3d_off_allowed;
module_param(g3d_off_allowed, bool, 0644);
MODULE_PARM_DESC(g3d_off_allowed,
		 "Exynos 2200: let the G3D (GPU) domain be switched off (bring-up)");

/*
 * System sleep on Exynos 2200 is suspend-to-idle only: Linux has no SoC
 * sleep sequence, so no rail goes down and nothing needs a domain off. But
 * genpd switches a domain off in the noirq phase of a system suspend as soon
 * as every device in it has been suspended, whether or not the device was
 * in use (genpd_finish_suspend() -> genpd_sync_power_off()), and on again
 * at resume. Most drivers of these blocks have no system sleep callbacks
 * (the PCIe host of HSI1, amdgpu on G3D, the CSIS), so their state would be
 * lost while they think it is kept: the PCIe link would be dead at resume.
 * So from PM_SUSPEND_PREPARE to PM_POST_SUSPEND every Exynos 2200 domain
 * refuses a power-off; genpd counts it as rejected and carries on. A
 * domain that runtime PM had switched off before the sleep stays as genpd
 * leaves it.
 */
static bool sleep_off_allowed;
module_param(sleep_off_allowed, bool, 0644);
MODULE_PARM_DESC(sleep_off_allowed,
		 "Exynos 2200: let a system sleep switch power domains off (default: keep them as they are)");

static bool exynos_pd_in_sleep;

static int exynos_pd_pm_notify(struct notifier_block *nb, unsigned long action,
			       void *data)
{
	switch (action) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
		WRITE_ONCE(exynos_pd_in_sleep, true);
		break;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
		WRITE_ONCE(exynos_pd_in_sleep, false);
		break;
	}

	return NOTIFY_DONE;
}

static struct notifier_block exynos_pd_pm_nb = {
	.notifier_call = exynos_pd_pm_notify,
};

/*
 * Bring-up: with this set, each step of a domain run by exynos_pd_run_ops()
 * and each firmware call of the G3D domain is logged and then delayed this
 * many milliseconds before it is made, so that the last line that leaves the
 * phone names the access that hung.
 */
static unsigned int trace_delay_ms;
module_param(trace_delay_ms, uint, 0644);
MODULE_PARM_DESC(trace_delay_ms,
		 "Delay in ms after logging each step, before making it (bring-up)");

static void exynos_pd_trace(void)
{
	unsigned int ms = READ_ONCE(trace_delay_ms);

	if (ms)
		msleep(ms);
}

/* Read once, as the vendor kernel does at boot */
static unsigned long s2mpu_pd_bitmap = EXYNOS_HVC_UNK;

/* Which block a register of a sequence is in */
enum exynos_pd_seq_block {
	EXYNOS_PD_SEQ_CMU,
	EXYNOS_PD_SEQ_SYSREG,
	EXYNOS_PD_SEQ_PMU,
	EXYNOS_PD_SEQ_G3D,
	EXYNOS_PD_SEQ_CMU2,
	EXYNOS_PD_SEQ_NUM_BLOCKS,
};

static const char * const exynos_pd_seq_block_names[] = {
	[EXYNOS_PD_SEQ_CMU] = "CMU",
	[EXYNOS_PD_SEQ_SYSREG] = "sysreg",
	[EXYNOS_PD_SEQ_PMU] = "PMU",
	[EXYNOS_PD_SEQ_G3D] = "G3D",
	[EXYNOS_PD_SEQ_CMU2] = "CMU2",
};

/*
 * What a step of a sequence does, as the access types of the vendor kernel's
 * pmucal_rae_handle_seq() (drivers/soc/samsung/cal-if/pmucal/pmucal_rae.c):
 * WRITE sets the bits of mask to val (a plain write if mask is all ones);
 * WAIT polls until the bits of mask equal val, for up to 200000 times 1 us
 * (pmucal_rae_wait()); COND_WRITE is a WRITE done only if the bits cond_mask
 * of cond_reg equal cond_val; SET_ATOMIC writes val to the PMU register's
 * "set bits" alias, reg | 0xc000 (pmucal_set_bit_atomic(), registers below
 * 0x4000 only); DELAY waits val microseconds. Only in a vendor "save" list
 * (exynos2200_pmucal_save() and exynos2200_pmucal_restore()): SAVE_RESTORE
 * is read before power-off and written back after power-on; CHECK_SKIP skips
 * the next step of the restore if the bits of mask equal val.
 */
enum exynos_pd_seq_op {
	EXYNOS_PD_SEQ_WRITE,
	EXYNOS_PD_SEQ_WAIT,
	EXYNOS_PD_SEQ_COND_WRITE,
	EXYNOS_PD_SEQ_SET_ATOMIC,
	EXYNOS_PD_SEQ_DELAY,
	EXYNOS_PD_SEQ_SAVE_RESTORE,
	EXYNOS_PD_SEQ_CHECK_SKIP,
};

#define EXYNOS_PD_SEQ_ATOMIC_SET		0xc000
#define EXYNOS_PD_SEQ_WAIT_US			200000

struct exynos_pd_seq {
	enum exynos_pd_seq_block block;
	u32 reg;
	u32 mask;
	u32 val;
	/* Only in the sequences run by exynos_pd_run_ops() */
	enum exynos_pd_seq_op op;
	const char *name;
	enum exynos_pd_seq_block cond_block;
	u32 cond_reg;
	u32 cond_mask;
	u32 cond_val;
};

struct exynos_pm_domain;

/* The vendor pmucal sequences of a domain run by exynos2200_pmucal_power() */
struct exynos_pd_pmucal {
	const struct exynos_pd_seq *on;
	unsigned int num_on;
	const struct exynos_pd_seq *cmu_init;
	unsigned int num_cmu_init;
	const struct exynos_pd_seq *save;
	unsigned int num_save;
	const struct exynos_pd_seq *off;
	unsigned int num_off;
	/*
	 * Smallest sizes of the CMU and system register syscons; zero: the
	 * sequences do not use that block and it is not looked up. cmu2: a
	 * second CMU ("samsung,cmu2-syscon"), for a domain whose sequences
	 * set two (ALLCSIS: CMU_ALLCSIS and CMU_CSIS).
	 */
	resource_size_t cmu_size;
	resource_size_t sysreg_size;
	resource_size_t cmu2_size;
};

struct exynos_pm_domain_config {
	/* Value for LOCAL_PWR_CFG and STATUS fields for each domain */
	u32 local_pwr_cfg;
	u32 smc_offset;
	/* The firmware call takes the access controller's own address */
	bool smc_at_ac;
	bool use_parent_regmap;
	/* How long to wait for the status, zero for the 1 ms default */
	unsigned int status_timeout_us;
	/* No test call into the firmware at probe: the domain may be off */
	bool no_smc_at_probe;
	/* Never switched off by a system sleep (see sleep_off_allowed) */
	bool on_in_sleep;
	/*
	 * Register the domain with genpd as off whatever the PMU says, so
	 * that the first consumer runs the whole power-on sequence (CHUB)
	 */
	bool init_off;
	/* The block's bus masters are behind an S2MPU the hypervisor owns */
	bool s2mpu;
	/* How many S2MPU instances the hypervisor has, for fault reporting */
	unsigned int s2mpu_instances;
	/* pmucal domains: the parameter that lets the domain be switched off */
	const bool *off_allowed;
	/* Registers of the block to set after power-on and before power-off */
	const struct exynos_pd_seq *on_seq;
	unsigned int num_on_seq;
	const struct exynos_pd_seq *off_seq;
	unsigned int num_off_seq;
	/* A domain with a power sequence of its own, and what it needs */
	const struct exynos_pd_pmucal *pmucal;
	int (*power)(struct exynos_pm_domain *pd, bool power_on);
	int (*probe)(struct exynos_pm_domain *pd);
};

/*
 * Exynos specific wrapper around the generic power domain
 */
struct exynos_pm_domain {
	struct regmap *regmap;
	struct device *dev;
	struct regulator *supply;
	struct generic_pm_domain pd;
	const struct exynos_pm_domain_config *cfg;
	u32 configuration_reg;
	u32 status_reg;
	phys_addr_t ac_pa;
	struct regmap *seq_regmap[EXYNOS_PD_SEQ_NUM_BLOCKS];
	/* Physical base of each block, for the log */
	phys_addr_t seq_pa[EXYNOS_PD_SEQ_NUM_BLOCKS];
	/* Off when the driver found it: the first power-on initialises it */
	bool first_on;
	/* Exynos 2200 G3D */
	bool evt11;
	bool saved_valid;
	u32 saved[3];
	/* Exynos 2200 pmucal domains: one value per entry of the save list */
	u32 *save_buf;
};

static int exynos_pd_access_controller_power_id(struct exynos_pm_domain *pd,
						bool power_on,
						unsigned long *id)
{
	struct arm_smccc_res res;

	if (!pd->ac_pa || (!pd->cfg->smc_offset && !pd->cfg->smc_at_ac))
		return 0;

	arm_smccc_smc(EXYNOS_SMC_CMD_PREPARE_PD_ONOFF,
		      power_on ? EXYNOS_WAKEUP_PD_DOWN : EXYNOS_GET_IN_PD_DOWN,
		      pd->ac_pa + pd->cfg->smc_offset,
		      EXYNOS_RUNTIME_PM_TZPC_GROUP, 0, 0, 0, 0, &res);

	if (id)
		*id = res.a1;

	return res.a0;
}

static int exynos_pd_access_controller_power(struct exynos_pm_domain *pd,
					     bool power_on)
{
	return exynos_pd_access_controller_power_id(pd, power_on, NULL);
}

/*
 * The hypervisor's configuration of the block's S2MPU is lost with the
 * block's power, and until it is restored the block's bus masters may not
 * reach memory. A failure is reported and not fatal: the block's registers
 * do not depend on it.
 */
static void exynos_pd_s2mpu(struct exynos_pm_domain *pd, bool restore,
			    unsigned long id)
{
	struct arm_smccc_res res;

	if (!pd->cfg->s2mpu || skip_s2mpu)
		return;

	dev_info(pd->dev, "S2MPU: domain number %lu, domains with one %#lx\n",
		 id, s2mpu_pd_bitmap);
	if (s2mpu_pd_bitmap == EXYNOS_HVC_UNK || id >= BITS_PER_LONG ||
	    !(s2mpu_pd_bitmap & BIT(id)))
		return;

	dev_info(pd->dev, "S2MPU %s: HVC %#x\n", restore ? "restore" : "backup",
		 EXYNOS_HVC_BACKUP_RESTORE_S2MPU);
	exynos_pd_trace();
	arm_smccc_hvc(EXYNOS_HVC_BACKUP_RESTORE_S2MPU,
		      restore ? EXYNOS_PD_S2MPU_RESTORE : EXYNOS_PD_S2MPU_BACKUP,
		      id, 0, 0, 0, 0, 0, &res);
	if (res.a0)
		dev_err(pd->dev, "S2MPU %s failed: %#lx\n",
			restore ? "restore" : "backup", res.a0);
	else
		dev_info(pd->dev, "S2MPU %s\n",
			 restore ? "restored" : "saved");
}

static irqreturn_t exynos_s2mpu_fault_irq(int irq, void *data)
{
	struct exynos_s2mpu_irq *s = data;
	struct exynos_s2mpu_fault_info *fi = &s->info[s->instance];
	struct arm_smccc_res res;
	unsigned int i, cnt;

	/* Fills this instance's entry and clears its interrupt */
	arm_smccc_hvc(EXYNOS_HVC_GET_S2MPUFD_FAULT_INFO, s->instance, 0, 0, 0,
		      0, 0, 0, &res);
	if (res.a0) {
		dev_err(s->dev, "S2MPU %s: fault, no information (%#lx); interrupt disabled\n",
			s->name, res.a0);
		disable_irq_nosync(irq);
		return IRQ_HANDLED;
	}

	cnt = min_t(u32, fi->fault_cnt, EXYNOS_S2MPU_MAX_FAULTS);
	if (!cnt)
		dev_err(s->dev, "S2MPU %s: interrupt without a fault\n",
			s->name);

	for (i = 0; i < cnt; i++) {
		const struct exynos_s2mpu_fault *f = &fi->info[i];

		dev_err(s->dev,
			"S2MPU %s fault: %s at %#llx, length %#x, VID %u, AxID %#x, type %#x (1 table walk, 2 permission, 4 context), context %#x, subsystem %u, blocked-list owner %u\n",
			s->name, f->rw ? "write" : "read",
			(u64)f->addr_high << 32 | f->addr_low, f->len, f->vid,
			f->axid, f->type, f->context, f->subsystem,
			f->blacklist_owner);
	}

	if (++s->reports >= EXYNOS_S2MPU_MAX_REPORTS) {
		dev_err(s->dev, "S2MPU %s: %u faults reported, interrupt disabled\n",
			s->name, s->reports);
		disable_irq_nosync(irq);
	}

	return IRQ_HANDLED;
}

/*
 * Optional, for diagnosis: the domain's node may list S2MPU fault interrupts
 * with "interrupt-names" and the instances' numbers in
 * "samsung,s2mpu-instances", which may be of other blocks too. Without the
 * hypervisor's buffer nothing is reported; a failure here only logs.
 */
static void exynos_pd_s2mpu_faults_init(struct exynos_pm_domain *pd)
{
	static struct exynos_s2mpu_fault_info *info;
	struct device *dev = pd->dev;
	struct device_node *np = dev->of_node;
	unsigned int ninst = pd->cfg->s2mpu_instances;
	struct arm_smccc_res res;
	int i, n, irq, err;

	if (!s2mpu_faults || !ninst)
		return;

	n = of_property_count_u32_elems(np, "samsung,s2mpu-instances");
	if (n <= 0)
		return;

	/* One buffer for all instances, given once; each domain its interrupts */
	if (!info) {
		info = kcalloc(ninst, sizeof(*info), GFP_KERNEL);
		if (!info)
			return;

		arm_smccc_hvc(EXYNOS_HVC_INIT_S2MPUFD, virt_to_phys(info),
			      ninst, sizeof(*info), 0, 0, 0, 0, &res);
		if (res.a0) {
			dev_warn(dev, "S2MPU fault reporting refused by the hypervisor: %#lx\n",
				 res.a0);
			kfree(info);
			info = NULL;
			return;
		}
	}

	for (i = 0; i < n; i++) {
		struct exynos_s2mpu_irq *s;

		s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
		if (!s)
			return;

		s->dev = dev;
		s->info = info;
		if (of_property_read_u32_index(np, "samsung,s2mpu-instances", i,
					       &s->instance) ||
		    s->instance >= ninst ||
		    of_property_read_string_index(np, "interrupt-names", i,
						  &s->name)) {
			dev_warn(dev, "S2MPU fault interrupt %d: bad description\n",
				 i);
			continue;
		}

		irq = platform_get_irq(to_platform_device(dev), i);
		if (irq < 0)
			continue;

		err = devm_request_threaded_irq(dev, irq, NULL,
						exynos_s2mpu_fault_irq,
						IRQF_ONESHOT, s->name, s);
		if (err)
			dev_warn(dev, "S2MPU %s: no interrupt: %d\n", s->name,
				 err);
		else
			dev_info(dev, "S2MPU %s (instance %u): reporting faults\n",
				 s->name, s->instance);
	}
}

static int exynos_pd_run_seq(struct exynos_pm_domain *pd,
			     const struct exynos_pd_seq *seq, unsigned int num)
{
	unsigned int i;
	int err;

	for (i = 0; i < num; i++) {
		dev_info(pd->dev, "%s %#x: bits %#x = %#x\n",
			 seq[i].block == EXYNOS_PD_SEQ_CMU ? "CMU" : "sysreg",
			 seq[i].reg, seq[i].mask, seq[i].val);
		err = regmap_update_bits(pd->seq_regmap[seq[i].block],
					 seq[i].reg, seq[i].mask, seq[i].val);
		if (err)
			return err;
	}

	return 0;
}

/*
 * A domain whose block needs registers set once it has power: the order of
 * the vendor kernel's pmucal_local_enable() and pmucal_local_disable()
 * (drivers/soc/samsung/cal-if/pmucal/pmucal_local.c). On: the PMU's "on"
 * sequence, the firmware call that restores the block's TrustZone access
 * controller, then the block's "cmu_init" sequence. Off: the firmware call
 * that saves the access controller, then the "off" sequence, which has a
 * register of the block before the PMU's. Each step is logged: until the
 * access controller is restored, the block's registers cannot be reached.
 */
static int exynos_pd_power_seq(struct exynos_pm_domain *pd, bool power_on)
{
	const struct exynos_pm_domain_config *cfg = pd->cfg;
	u32 pwr = power_on ? cfg->local_pwr_cfg : 0;
	unsigned long id = 0;
	unsigned int val;
	int err;

	if (!power_on) {
		dev_info(pd->dev, "power off: saving the access controller\n");
		exynos_pd_trace();
		err = exynos_pd_access_controller_power_id(pd, false, &id);
		if (err) {
			dev_err(pd->dev, "SMC before power-off failed: %d\n",
				err);
			return err;
		}
		exynos_pd_s2mpu(pd, false, id);

		err = exynos_pd_run_seq(pd, cfg->off_seq, cfg->num_off_seq);
		if (err)
			return err;
	}

	dev_info(pd->dev, "PMU %#x = %#x\n", pd->configuration_reg, pwr);
	err = regmap_update_bits(pd->regmap, pd->configuration_reg,
				 cfg->local_pwr_cfg, pwr);
	if (!err)
		err = regmap_read_poll_timeout(pd->regmap, pd->status_reg, val,
					       (val & cfg->local_pwr_cfg) == pwr,
					       100, cfg->status_timeout_us);
	if (err) {
		dev_err(pd->dev, "power %s failed: %d\n",
			power_on ? "on" : "off", err);
		return err;
	}
	dev_info(pd->dev, "PMU %#x = %#x: power %s\n", pd->status_reg, val,
		 power_on ? "on" : "off");

	if (!power_on)
		return 0;

	if (seq_stop_after == 1) {
		dev_info(pd->dev, "stopping after the PMU as asked\n");
		return -ECANCELED;
	}

	dev_info(pd->dev, "restoring the access controller (SMC %#x, %d, %pa, %d)\n",
		 EXYNOS_SMC_CMD_PREPARE_PD_ONOFF, EXYNOS_WAKEUP_PD_DOWN,
		 &(phys_addr_t){ pd->ac_pa + cfg->smc_offset },
		 EXYNOS_RUNTIME_PM_TZPC_GROUP);
	exynos_pd_trace();
	err = exynos_pd_access_controller_power_id(pd, true, &id);
	if (err) {
		/*
		 * Without it the block's registers must not be touched.
		 * The PMU is always reachable: switch the domain off again.
		 */
		dev_err(pd->dev, "SMC after power-on failed: %d; powering off\n",
			err);
		regmap_update_bits(pd->regmap, pd->configuration_reg,
				   cfg->local_pwr_cfg, 0);
		return -EIO;
	}

	exynos_pd_s2mpu(pd, true, id);

	if (seq_stop_after == 2) {
		dev_info(pd->dev, "stopping after the SMC as asked\n");
		return -ECANCELED;
	}

	return exynos_pd_run_seq(pd, cfg->on_seq, cfg->num_on_seq);
}

static int exynos_pd_power(struct generic_pm_domain *domain, bool power_on)
{
	struct exynos_pm_domain *pd = to_exynos_pd(domain);
	u32 timeout, pwr;
	int err;

	if (pd->cfg->power)
		return pd->cfg->power(pd, power_on);

	if (pd->cfg->on_seq)
		return exynos_pd_power_seq(pd, power_on);

	if (!power_on) {
		err = exynos_pd_access_controller_power(pd, power_on);
		if (err) {
			dev_err(pd->dev,
				"SMC for power domain %s %sable failed: %d\n",
				domain->name, power_on ? "en" : "dis", err);
			return err;
		}
	}

	pwr = power_on ? pd->cfg->local_pwr_cfg : 0;
	err = regmap_write(pd->regmap, pd->configuration_reg, pwr);
	if (err) {
		dev_err(pd->dev,
			"Regmap write for power domain %s %sable failed: %d\n",
			domain->name, power_on ? "en" : "dis", err);
		return err;
	}

	/* Wait max 1ms */
	timeout = 10;
	while (timeout-- > 0) {
		unsigned int val;

		err = regmap_read(pd->regmap, pd->status_reg, &val);
		if (err || ((val & pd->cfg->local_pwr_cfg) != pwr)) {
			cpu_relax();
			usleep_range(80, 100);
			continue;
		}

		break;
	}

	if (!timeout && !err)
		/* Only return timeout if no other error also occurred. */
		err = -ETIMEDOUT;
	if (err) {
		dev_err(pd->dev, "Power domain %s %sable failed: %d\n",
			domain->name, power_on ? "en" : "dis", err);
		return err;
	}

	if (power_on) {
		err = exynos_pd_access_controller_power(pd, power_on);
		if (err) {
			dev_err(pd->dev,
				"SMC for power domain %s %sable failed: %d\n",
				domain->name, power_on ? "en" : "dis", err);
			return err;
		}
	}

	return err;
}

static int exynos_pd_regulator_enable(struct regulator *supply)
{
	return supply ? regulator_enable(supply) : 0;
}

static int exynos_pd_regulator_disable(struct regulator *supply)
{
	return supply ? regulator_disable(supply) : 0;
}

static int exynos_pd_power_on(struct generic_pm_domain *domain)
{
	struct exynos_pm_domain *pd = to_exynos_pd(domain);
	int ret;

	ret = exynos_pd_regulator_enable(pd->supply);
	if (ret)
		return ret;

	ret = exynos_pd_power(domain, true);
	if (ret)
		exynos_pd_regulator_disable(pd->supply);

	return ret;
}

static int exynos_pd_power_off(struct generic_pm_domain *domain)
{
	struct exynos_pm_domain *pd = to_exynos_pd(domain);
	int ret;

	if (pd->cfg->on_in_sleep && READ_ONCE(exynos_pd_in_sleep) &&
	    !sleep_off_allowed) {
		dev_dbg(pd->dev, "power-off refused: system sleep\n");
		return -EBUSY;
	}

	ret = exynos_pd_power(domain, false);
	if (ret)
		return ret;

	/* Ignore regulator errors - the domain was disabled after all. */
	exynos_pd_regulator_disable(pd->supply);

	return 0;
}

static const struct exynos_pm_domain_config exynos4210_cfg = {
	.local_pwr_cfg		= 0x7,
};

static const struct exynos_pm_domain_config exynos5433_cfg = {
	.local_pwr_cfg		= 0xf,
};

static const struct exynos_pm_domain_config gs101_cfg = {
	.local_pwr_cfg		= BIT(0),
	.smc_offset		= 0x0204,
	.use_parent_regmap	= true,
};

/*
 * Exynos 2200 (s5e9925), the HSI1 block (PCIe). Every register and value is
 * from the vendor kernel for this SoC (GPL-2.0),
 * drivers/soc/samsung/cal-if/s5e9925/pmucal/flexpmu_cal_local_s5e9925.h:
 *
 *  - hsi1_on and hsi1_off: bit 0 of HSI1_CONFIGURATION (PMU 0x2580), then
 *    wait for bit 0 of HSI1_STATUS (0x2584); the wait is 200000 times 1 us
 *    in pmucal_rae_wait(). Before the PMU, hsi1_off clears bit 24 of
 *    HSI1_CMU_HSI1_CONTROLLER_OPTION.
 *  - hsi1_cmu_init, the sequence below: the block's bus and PCIe clocks
 *    from their sources instead of the oscillator
 *    (PLL_CON0_MUX_CLKCMU_HSI1_NOC_USER and ..._PCIE_USER, bit 4), the
 *    clock controller's options, and two system registers
 *    (BUS_COMPONENT_DRCG_EN and MEMCLK).
 *
 * The firmware call is exynos_pd_tz_restore() and exynos_pd_tz_save() of
 * drivers/soc/samsung/exynos-pd/exynos-pd_el3.c with the stock device
 * tree's need_smc = <0x11210204>, which is the block's access controller
 * (D_TZPC_HSI1 at 0x11210000) plus the same 0x204 as on gs101. The vendor
 * driver only makes it around a power switch, so it is not tried at probe.
 * The hypervisor has 50 S2MPU instances (instance-num of the stock device
 * tree's s2mpu node), which the fault reporting must tell it.
 */
static const struct exynos_pd_seq exynos2200_hsi1_on_seq[] = {
	{ EXYNOS_PD_SEQ_CMU, 0x0610, BIT(4), BIT(4) },
	{ EXYNOS_PD_SEQ_CMU, 0x0620, BIT(4), BIT(4) },
	{ EXYNOS_PD_SEQ_CMU, 0x0800, GENMASK(31, 24), 0xf1 << 24 },
	{ EXYNOS_PD_SEQ_SYSREG, 0x0104, 0xffffffff, 0xffffffff },
	{ EXYNOS_PD_SEQ_SYSREG, 0x0108, BIT(0), 0 },
};

static const struct exynos_pd_seq exynos2200_hsi1_off_seq[] = {
	{ EXYNOS_PD_SEQ_CMU, 0x0800, BIT(24), 0 },
};

static const struct exynos_pm_domain_config exynos2200_hsi1_cfg = {
	.local_pwr_cfg		= BIT(0),
	.smc_offset		= 0x0204,
	.use_parent_regmap	= true,
	.status_timeout_us	= 200000,
	.no_smc_at_probe	= true,
	.on_in_sleep		= true,
	.s2mpu			= true,
	.s2mpu_instances	= 50,
	.on_seq			= exynos2200_hsi1_on_seq,
	.num_on_seq		= ARRAY_SIZE(exynos2200_hsi1_on_seq),
	.off_seq		= exynos2200_hsi1_off_seq,
	.num_off_seq		= ARRAY_SIZE(exynos2200_hsi1_off_seq),
};

/*
 * Run a sequence of the vendor kernel's kind (see enum exynos_pd_seq_op),
 * logging each step before it is made. Stops at the first step that fails.
 */
static int exynos_pd_run_ops(struct exynos_pm_domain *pd, const char *what,
			     const struct exynos_pd_seq *seq, unsigned int num)
{
	unsigned int i, val;
	int err = 0;

	for (i = 0; i < num; i++) {
		const struct exynos_pd_seq *s = &seq[i];
		struct regmap *map = pd->seq_regmap[s->block];
		phys_addr_t pa = pd->seq_pa[s->block] + s->reg;

		switch (s->op) {
		case EXYNOS_PD_SEQ_COND_WRITE:
			if (trace_delay_ms) {
				dev_info(pd->dev, "%s %u: %s: about to read %s %#x\n",
					 what, i, s->name,
					 exynos_pd_seq_block_names[s->cond_block],
					 s->cond_reg);
				exynos_pd_trace();
			}
			err = regmap_read(pd->seq_regmap[s->cond_block],
					  s->cond_reg, &val);
			if (err)
				break;
			if ((val & s->cond_mask) != s->cond_val) {
				dev_info(pd->dev, "%s %u: %s %pa: skipped, %s %#x is %#x, not bits %#x = %#x\n",
					 what, i, s->name, &pa,
					 exynos_pd_seq_block_names[s->cond_block],
					 s->cond_reg, val, s->cond_mask,
					 s->cond_val);
				break;
			}
			fallthrough;
		case EXYNOS_PD_SEQ_WRITE:
			dev_info(pd->dev, "%s %u: %s %pa: bits %#x = %#x\n",
				 what, i, s->name, &pa, s->mask, s->val);
			exynos_pd_trace();
			if (s->mask == U32_MAX)
				err = regmap_write(map, s->reg, s->val);
			else
				err = regmap_update_bits(map, s->reg, s->mask,
							 s->val);
			break;
		case EXYNOS_PD_SEQ_SET_ATOMIC:
			if (WARN_ON(s->block != EXYNOS_PD_SEQ_PMU ||
				    s->reg >= 0x4000)) {
				err = -EINVAL;
				break;
			}
			dev_info(pd->dev, "%s %u: %s %pa: set bits %#x (write to %#x)\n",
				 what, i, s->name, &pa, s->val,
				 s->reg | EXYNOS_PD_SEQ_ATOMIC_SET);
			exynos_pd_trace();
			err = regmap_write(map, s->reg | EXYNOS_PD_SEQ_ATOMIC_SET,
					   s->val);
			break;
		case EXYNOS_PD_SEQ_WAIT:
			dev_info(pd->dev, "%s %u: %s %pa: wait for bits %#x == %#x\n",
				 what, i, s->name, &pa, s->mask, s->val);
			exynos_pd_trace();
			err = regmap_read_poll_timeout(map, s->reg, val,
						       (val & s->mask) == s->val,
						       10, EXYNOS_PD_SEQ_WAIT_US);
			if (err == -ETIMEDOUT)
				dev_err(pd->dev, "%s %u: %s %pa: timed out at %#x\n",
					what, i, s->name, &pa, val);
			break;
		case EXYNOS_PD_SEQ_DELAY:
			dev_info(pd->dev, "%s %u: delay %u us\n", what, i,
				 s->val);
			fsleep(s->val);
			break;
		default:
			err = -EINVAL;
			break;
		}

		if (err) {
			dev_err(pd->dev, "%s %u: %s failed: %d\n", what, i,
				s->name, err);
			return err;
		}
	}

	return 0;
}

/*
 * Exynos 2200 (s5e9925), the GPU's core domain G3DCORE: stock
 * pd_g3dcore@15862280, cal_id = <0xb138000a> (PD_G3DCORE of the vendor
 * kernel's pmucal list), need_smc = <0x16c10204>, cmu_id = <0x16c30000>.
 *
 * Every register and value is from the vendor kernel for this SoC
 * (GPL-2.0), drivers/soc/samsung/cal-if/s5e9925/pmucal/
 * flexpmu_cal_local_s5e9925.h, and the order of the steps is that of
 * pmucal_local_enable() and pmucal_local_disable()
 * (drivers/soc/samsung/cal-if/pmucal/pmucal_local.c, with
 * CONFIG_PMUCAL_CMU_INIT=y as in s5e9925_defconfig):
 *
 *  on:  the "on" sequence; the firmware call that restores the block's
 *       TrustZone access controller and the hypervisor call that restores
 *       its S2MPU (exynos_pd_tz_restore() in exynos-pd/exynos-pd_el3.c);
 *       then, at the first power-on of a domain that was off when the
 *       driver started, the "cmu_init" sequence, else the restore of the
 *       three CMU registers saved at the last power-off.
 *  off: the save of those registers; the firmware and hypervisor calls that
 *       save the access controller and the S2MPU (exynos_pd_tz_save());
 *       then the "off" sequence.
 *
 * The chip's revision picks the sequences: with a non-zero main and sub
 * revision (EVT1.1) the vendor kernel replaces g3dcore_on and g3dcore_off
 * with g3dcore_on_evt1_1 and g3dcore_off_evt1_1 (s5e9925_cal_data_init() in
 * drivers/soc/samsung/cal-if/s5e9925/cal_data.c). Only those are here: the
 * EVT1.0 g3dcore_on holds the GPU's SRAM through the debug core
 * (PMUCAL_GPUSRAMHOLD, adv_tracer_ipc_ramhold_ctrl() in
 * drivers/soc/samsung/debug/exynos-adv-tracer.c), which this kernel cannot
 * do, so an older chip is refused. In the EVT1.1 sequences the PMU's
 * G3DCORE_CONFIGURATION is never written: the GPU's own power controller
 * (BG3D_PWRCTL, the stock sgpu node's "gpu_pm" window) asks the PMU, and the
 * off sequence waits for G3DCORE_STATUS to follow.
 *
 * The block registers (the base addresses of the steps in
 * flexpmu_cal_local_s5e9925.h) are reached through two syscons:
 * "samsung,cmu-syscon", CMU_G3DCORE at 0x16c30000 (the stock cmu_id), and
 * "samsung,sysreg", one syscon over the G3D block from 0x16c00000 that holds
 * the "dd" registers at 0x16c60000, "STR_MUX_CTRL" at 0x16c80000 and
 * BG3D_PWRCTL at 0x16cd0000. The access controller is D_TZPC_G3D at
 * 0x16c10000 ("samsung,dtzpc"), need_smc minus the same 0x204 as HSI1's.
 */
#define EXYNOS2200_G3D_DD		0x60000
#define EXYNOS2200_G3D_STR		0x80000
#define EXYNOS2200_G3D_PWRCTL		0xd0000
#define EXYNOS2200_G3D_SYSCON_SIZE	0xe0000

/* CMU_G3DCORE */
#define EXYNOS2200_G3D_PLL_CON0		0x0100
#define EXYNOS2200_G3D_PLL_CON1		0x0104
#define EXYNOS2200_G3D_HCHGEN_CLKMUX	0x0860
#define EXYNOS2200_G3D_DELAYMUX		0x100c
#define EXYNOS2200_G3D_DD_DUMP_CONFIG	(EXYNOS2200_G3D_DD + 0x0700)
#define EXYNOS2200_G3D_STR_MUX_CTRL	(EXYNOS2200_G3D_STR + 0x0000)
#define EXYNOS2200_G3D_PWRCTL_CTL2	(EXYNOS2200_G3D_PWRCTL + 0x0004)
#define EXYNOS2200_G3D_PWRCTL_STATUS	(EXYNOS2200_G3D_PWRCTL + 0x0008)
/* BG3D_PWRCTL_STATUS_GPU_READY_MASK of sgpu's vangogh_lite_reg.h */
#define EXYNOS2200_G3D_PWRCTL_GPU_READY	BIT(31)

/* PMU, from 0x15860000 */
#define EXYNOS2200_PMU_PGS_G3DRET	0x0764
#define EXYNOS2200_PMU_VGPIO_TX_MONITOR	0x0a10
#define EXYNOS2200_PMU_G3DCORE_STATUS	0x2284
#define EXYNOS2200_PMU_SPARE_CTRL	0x3c14
#define EXYNOS2200_PMU_V_PWREN		0x3ef0

/* Chip-id block at 0x10000000 (exynos-chipid_v2.c, exynos-soc.h) */
#define EXYNOS2200_CHIPID_PRO_ID	0x0
#define EXYNOS2200_CHIPID_PRO_MASK	0xfffff000	/* EXYNOS_SOC_MASK */
#define EXYNOS2200_CHIPID_S5E9925	0xe9925000	/* S5E9925_SOC_ID */
#define EXYNOS2200_CHIPID_REV		0x10
#define EXYNOS2200_CHIPID_MAIN_REV	GENMASK(23, 20)
#define EXYNOS2200_CHIPID_SUB_REV	GENMASK(19, 16)

#define G3D_SEQ(_op, _name, _blk, _reg, _mask, _val)			\
	{								\
		.block = EXYNOS_PD_SEQ_##_blk, .reg = (_reg),		\
		.mask = (_mask), .val = (_val),				\
		.op = EXYNOS_PD_SEQ_##_op, .name = (_name),		\
	}

#define G3D_SEQ_COND(_name, _blk, _reg, _mask, _val,			\
		     _cblk, _creg, _cmask, _cval)			\
	{								\
		.block = EXYNOS_PD_SEQ_##_blk, .reg = (_reg),		\
		.mask = (_mask), .val = (_val),				\
		.op = EXYNOS_PD_SEQ_COND_WRITE, .name = (_name),	\
		.cond_block = EXYNOS_PD_SEQ_##_cblk, .cond_reg = (_creg), \
		.cond_mask = (_cmask), .cond_val = (_cval),		\
	}

/* g3dcore_on_evt1_1 */
static const struct exynos_pd_seq exynos2200_g3d_on_seq[] = {
	G3D_SEQ(WRITE, "PLL_CON0_PLL_G3D", CMU, EXYNOS2200_G3D_PLL_CON0,
		BIT(4), 0),
	G3D_SEQ(WRITE, "PLL_CON1_PLL_G3D", CMU, EXYNOS2200_G3D_PLL_CON1,
		U32_MAX, 0x38000002),
	G3D_SEQ(SET_ATOMIC, "PMU_ALIVE/V_PWREN", PMU, EXYNOS2200_PMU_V_PWREN,
		U32_MAX, 0xa),
	G3D_SEQ(WAIT, "PMU_ALIVE/VGPIO_TX_MONITOR", PMU,
		EXYNOS2200_PMU_VGPIO_TX_MONITOR, BIT(7), BIT(7)),
	G3D_SEQ(DELAY, "delay", PMU, 0, 0, 0x3c),
	G3D_SEQ_COND("BG3D_PWRCTL_CTL2", G3D, EXYNOS2200_G3D_PWRCTL_CTL2,
		     0x3f, 0x12, G3D, EXYNOS2200_G3D_PWRCTL_CTL2, BIT(5), 0),
	G3D_SEQ_COND("BG3D_PWRCTL_CTL2", G3D, EXYNOS2200_G3D_PWRCTL_CTL2,
		     0x3f, 0x2a, G3D, EXYNOS2200_G3D_PWRCTL_CTL2, BIT(5),
		     BIT(5)),
	G3D_SEQ(WAIT, "BG3D_PWRCTL_STATUS", G3D, EXYNOS2200_G3D_PWRCTL_STATUS,
		BIT(1), BIT(1)),
	G3D_SEQ(WRITE, "dd_dump_config", G3D, EXYNOS2200_G3D_DD_DUMP_CONFIG,
		BIT(0), BIT(0)),
	G3D_SEQ(WRITE, "STR_MUX_CTRL_CORE_STR_MUX_CTRL", G3D,
		EXYNOS2200_G3D_STR_MUX_CTRL, BIT(0), BIT(0)),
	G3D_SEQ(WRITE, "G3D_HCHGEN_CLKMUX_CORE", CMU,
		EXYNOS2200_G3D_HCHGEN_CLKMUX, BIT(0), BIT(0)),
};

/* g3dcore_cmu_init */
static const struct exynos_pd_seq exynos2200_g3d_cmu_init_seq[] = {
	G3D_SEQ(SET_ATOMIC, "SPARE_CTRL", PMU, EXYNOS2200_PMU_SPARE_CTRL,
		U32_MAX, 0x7),
	G3D_SEQ(WAIT, "SPARE_CTRL", PMU, EXYNOS2200_PMU_SPARE_CTRL,
		BIT(7), 0),
	G3D_SEQ(WRITE, "dd_dump_config", G3D, EXYNOS2200_G3D_DD_DUMP_CONFIG,
		BIT(0), BIT(0)),
};

/* g3dcore_off_evt1_1 */
static const struct exynos_pd_seq exynos2200_g3d_off_seq[] = {
	G3D_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_G3D_DELAYMUX", CMU,
		EXYNOS2200_G3D_DELAYMUX, BIT(0), 0),
	G3D_SEQ(WRITE, "G3D_HCHGEN_CLKMUX_CORE", CMU,
		EXYNOS2200_G3D_HCHGEN_CLKMUX, BIT(0), 0),
	G3D_SEQ(WRITE, "STR_MUX_CTRL_CORE_STR_MUX_CTRL", G3D,
		EXYNOS2200_G3D_STR_MUX_CTRL, BIT(0), 0),
	G3D_SEQ_COND("PGS_G3DRET", PMU, EXYNOS2200_PMU_PGS_G3DRET,
		     0x3 << 19, 0x3 << 19,
		     PMU, EXYNOS2200_PMU_G3DCORE_STATUS, BIT(0), 0),
	G3D_SEQ(WRITE, "BG3D_PWRCTL_CTL2", G3D, EXYNOS2200_G3D_PWRCTL_CTL2,
		0x3f, 0x10),
	G3D_SEQ(WAIT, "BG3D_PWRCTL_STATUS", G3D, EXYNOS2200_G3D_PWRCTL_STATUS,
		0x3, 0),
	G3D_SEQ(WAIT, "G3DCORE_STATUS", PMU, EXYNOS2200_PMU_G3DCORE_STATUS,
		BIT(0), 0),
};

/*
 * g3dcore_save: the whole of CLK_CON_MUX_MUX_CLK_G3D_DELAYMUX, bit 4 of
 * PLL_CON0_PLL_G3D (the PLL's mux) and the whole of PLL_CON1_PLL_G3D. They
 * are read before power-off (pmucal_rae_save_seq()) and written back after
 * power-on, with a wait for bit 16 of PLL_CON0_PLL_G3D (the mux busy) to
 * clear before PLL_CON1 (pmucal_rae_restore_seq()).
 */
static const struct {
	const char *name;
	u32 reg;
	u32 mask;
} exynos2200_g3d_save[] = {
	{ "CLK_CON_MUX_MUX_CLK_G3D_DELAYMUX", EXYNOS2200_G3D_DELAYMUX, U32_MAX },
	{ "PLL_CON0_PLL_G3D", EXYNOS2200_G3D_PLL_CON0, BIT(4) },
	{ "PLL_CON1_PLL_G3D", EXYNOS2200_G3D_PLL_CON1, U32_MAX },
};

static void exynos2200_g3d_save_regs(struct exynos_pm_domain *pd)
{
	struct regmap *map = pd->seq_regmap[EXYNOS_PD_SEQ_CMU];
	unsigned int i, val;

	for (i = 0; i < ARRAY_SIZE(exynos2200_g3d_save); i++) {
		if (trace_delay_ms) {
			dev_info(pd->dev, "save %u: about to read %s\n", i,
				 exynos2200_g3d_save[i].name);
			exynos_pd_trace();
		}
		if (regmap_read(map, exynos2200_g3d_save[i].reg, &val)) {
			pd->saved_valid = false;
			return;
		}
		pd->saved[i] = val & exynos2200_g3d_save[i].mask;
		dev_info(pd->dev, "save %u: %s = %#x\n", i,
			 exynos2200_g3d_save[i].name, pd->saved[i]);
	}
	pd->saved_valid = true;
}

static int exynos2200_g3d_restore_regs(struct exynos_pm_domain *pd)
{
	static const struct exynos_pd_seq mux_wait[] = {
		G3D_SEQ(WAIT, "PLL_CON0_PLL_G3D", CMU, EXYNOS2200_G3D_PLL_CON0,
			BIT(16), 0),
	};
	struct regmap *map = pd->seq_regmap[EXYNOS_PD_SEQ_CMU];
	unsigned int i;
	int err;

	for (i = 0; i < ARRAY_SIZE(exynos2200_g3d_save); i++) {
		/* The vendor kernel's wait is the third step, always made */
		if (i == 2) {
			err = exynos_pd_run_ops(pd, "restore", mux_wait,
						ARRAY_SIZE(mux_wait));
			if (err)
				return err;
		}

		if (!pd->saved_valid)
			continue;

		dev_info(pd->dev, "restore %u: %s: bits %#x = %#x\n", i,
			 exynos2200_g3d_save[i].name,
			 exynos2200_g3d_save[i].mask, pd->saved[i]);
		exynos_pd_trace();
		if (exynos2200_g3d_save[i].mask == U32_MAX)
			err = regmap_write(map, exynos2200_g3d_save[i].reg,
					   pd->saved[i]);
		else
			err = regmap_update_bits(map,
						 exynos2200_g3d_save[i].reg,
						 exynos2200_g3d_save[i].mask,
						 pd->saved[i]);
		if (err)
			return err;
	}
	pd->saved_valid = false;

	return 0;
}

static int exynos2200_g3d_power(struct exynos_pm_domain *pd, bool power_on)
{
	struct regmap *pmu = pd->seq_regmap[EXYNOS_PD_SEQ_PMU];
	struct regmap *g3d = pd->seq_regmap[EXYNOS_PD_SEQ_G3D];
	unsigned long id = 0;
	unsigned int status, pwrctl;
	int err;

	if (!pd->evt11) {
		dev_err(pd->dev, "not a known EVT1.1 Exynos 2200 (see probe): refused\n");
		return -EOPNOTSUPP;
	}

	if (!power_on) {
		if (!g3d_off_allowed) {
			dev_info(pd->dev, "power-off refused: g3d_off_allowed is not set\n");
			return -EBUSY;
		}

		exynos2200_g3d_save_regs(pd);

		dev_info(pd->dev, "power off: saving the access controller\n");
		exynos_pd_trace();
		err = exynos_pd_access_controller_power_id(pd, false, &id);
		if (err) {
			dev_err(pd->dev, "SMC before power-off failed: %d\n",
				err);
			return err;
		}
		exynos_pd_s2mpu(pd, false, id);

		err = exynos_pd_run_ops(pd, "off", exynos2200_g3d_off_seq,
					ARRAY_SIZE(exynos2200_g3d_off_seq));
		if (err)
			return err;

		dev_info(pd->dev, "power off\n");
		return 0;
	}

	err = exynos_pd_run_ops(pd, "on", exynos2200_g3d_on_seq,
				ARRAY_SIZE(exynos2200_g3d_on_seq));
	if (err)
		return err;

	/*
	 * Read only: what the vendor kernel reads after a power-on
	 * (cal_pd_status() in exynos_pd_power_on_post(), drivers/soc/samsung/
	 * exynos-pd/exynos-pd.c), and the power controller's GPU_READY, which
	 * the vendor GPU driver polls after its own power-on
	 * (__vangogh_lite_ifpo_power_on() in sgpu's vangogh_lite_gc.c). Not
	 * waited for: the vendor's power domain does not.
	 */
	if (trace_delay_ms) {
		dev_info(pd->dev, "about to read G3DCORE_STATUS and BG3D_PWRCTL_STATUS\n");
		exynos_pd_trace();
	}
	err = regmap_read(pmu, EXYNOS2200_PMU_G3DCORE_STATUS, &status);
	if (!err)
		err = regmap_read(g3d, EXYNOS2200_G3D_PWRCTL_STATUS, &pwrctl);
	if (err)
		return err;
	dev_info(pd->dev, "G3DCORE_STATUS %#x, BG3D_PWRCTL_STATUS %#x (GPU_READY %u)\n",
		 status, pwrctl,
		 !!(pwrctl & EXYNOS2200_G3D_PWRCTL_GPU_READY));
	if (!(status & BIT(0))) {
		dev_err(pd->dev, "the PMU says the domain is off; refused\n");
		return -EIO;
	}

	if (seq_stop_after == 1) {
		dev_info(pd->dev, "stopping after the power-on sequence as asked\n");
		return -ECANCELED;
	}

	dev_info(pd->dev, "restoring the access controller (SMC %#x, %d, %pa, %d)\n",
		 EXYNOS_SMC_CMD_PREPARE_PD_ONOFF, EXYNOS_WAKEUP_PD_DOWN,
		 &(phys_addr_t){ pd->ac_pa + pd->cfg->smc_offset },
		 EXYNOS_RUNTIME_PM_TZPC_GROUP);
	exynos_pd_trace();
	err = exynos_pd_access_controller_power_id(pd, true, &id);
	if (err) {
		/*
		 * As the vendor kernel: an error, and nothing more is done.
		 * The block's registers past the access controller must not be
		 * touched; the domain is left on.
		 */
		dev_err(pd->dev, "SMC after power-on failed: %d; domain left on, refused\n",
			err);
		return -EIO;
	}

	exynos_pd_s2mpu(pd, true, id);

	if (seq_stop_after == 2) {
		dev_info(pd->dev, "stopping after the SMC as asked\n");
		return -ECANCELED;
	}

	if (pd->first_on) {
		err = exynos_pd_run_ops(pd, "cmu_init",
					exynos2200_g3d_cmu_init_seq,
					ARRAY_SIZE(exynos2200_g3d_cmu_init_seq));
		if (err)
			return err;
		pd->first_on = false;
	} else {
		err = exynos2200_g3d_restore_regs(pd);
		if (err)
			return err;
	}

	dev_info(pd->dev, "power on\n");
	return 0;
}

/* A syscon of the domain's node, and its physical base for the log */
static int exynos2200_g3d_syscon(struct exynos_pm_domain *pd,
				 enum exynos_pd_seq_block block,
				 const char *prop, resource_size_t min_size)
{
	struct device *dev = pd->dev;
	struct device_node *np;
	struct resource res;
	struct regmap *map;
	int ret;

	np = of_parse_phandle(dev->of_node, prop, 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "missing %s\n", prop);

	ret = of_address_to_resource(np, 0, &res);
	if (!ret && resource_size(&res) < min_size)
		ret = -EINVAL;
	map = ret ? NULL : syscon_node_to_regmap(np);
	of_node_put(np);
	if (ret)
		return dev_err_probe(dev, ret, "%s: bad or too small\n", prop);
	if (IS_ERR(map))
		return dev_err_probe(dev, PTR_ERR(map), "%s: no regmap\n", prop);

	pd->seq_regmap[block] = map;
	pd->seq_pa[block] = res.start;

	return 0;
}

/*
 * Mappings and reads only: the PMU (the parent's regmap), CMU_G3DCORE, the
 * G3D block's syscon, and the chip's product id and revision.
 */
static int exynos2200_g3d_probe(struct exynos_pm_domain *pd)
{
	struct device *dev = pd->dev;
	struct device_node *np;
	void __iomem *chipid;
	u32 pro_id, rev, main_rev, sub_rev;
	int ret;

	pd->seq_regmap[EXYNOS_PD_SEQ_PMU] = pd->regmap;

	ret = exynos2200_g3d_syscon(pd, EXYNOS_PD_SEQ_CMU, "samsung,cmu-syscon",
				    EXYNOS2200_G3D_DELAYMUX + 4);
	if (ret)
		return ret;

	ret = exynos2200_g3d_syscon(pd, EXYNOS_PD_SEQ_G3D, "samsung,sysreg",
				    EXYNOS2200_G3D_SYSCON_SIZE);
	if (ret)
		return ret;

	if (!of_property_present(dev->of_node, "samsung,dtzpc"))
		return dev_err_probe(dev, -EINVAL, "missing samsung,dtzpc\n");

	/*
	 * The product id and revision as the vendor kernel reads them
	 * (drv_data_s5e9925 and exynos_chipid_get_chipid_info() in
	 * drivers/soc/samsung/exynos-chipid_v2.c: PRO_ID at 0x0, masked with
	 * EXYNOS_SOC_MASK, must be S5E9925_SOC_ID; main revision in bits 23:20
	 * and sub revision in bits 19:16 of 0x10), from the always-on chip-id
	 * block at 0x10000000, read here because the chip-id driver may not
	 * have probed yet. Only a known chip whose revision selects the EVT1.1
	 * sequences in s5e9925_cal_data_init() is accepted.
	 */
	np = of_find_compatible_node(NULL, NULL, "samsung,exynos2200-chipid");
	chipid = np ? of_iomap(np, 0) : NULL;
	of_node_put(np);
	if (!chipid)
		return dev_err_probe(dev, -ENODEV, "no chip-id registers\n");
	pro_id = readl(chipid + EXYNOS2200_CHIPID_PRO_ID);
	rev = readl(chipid + EXYNOS2200_CHIPID_REV);
	iounmap(chipid);

	main_rev = FIELD_GET(EXYNOS2200_CHIPID_MAIN_REV, rev);
	sub_rev = FIELD_GET(EXYNOS2200_CHIPID_SUB_REV, rev);
	if ((pro_id & EXYNOS2200_CHIPID_PRO_MASK) != EXYNOS2200_CHIPID_S5E9925) {
		pd->evt11 = false;
		dev_err(dev, "product id %#x is not an Exynos 2200: power-on refused\n",
			pro_id);
	} else {
		pd->evt11 = main_rev && sub_rev;
		dev_info(dev, "product id %#x, revision EVT%u.%u (%#x): %s\n",
			 pro_id, main_rev, sub_rev, rev,
			 pd->evt11 ? "EVT1.1 sequences" :
			 "EVT1.0 sequences needed, not supported: power-on refused");
	}

	return 0;
}

static const struct exynos_pm_domain_config exynos2200_g3d_cfg = {
	.local_pwr_cfg		= BIT(0),
	.smc_offset		= 0x0204,
	.use_parent_regmap	= true,
	.status_timeout_us	= 200000,
	.no_smc_at_probe	= true,
	.on_in_sleep		= true,
	.s2mpu			= true,
	.s2mpu_instances	= 50,
	.power			= exynos2200_g3d_power,
	.probe			= exynos2200_g3d_probe,
};

/*
 * Exynos 2200 (s5e9925), the audio block AUD (ABOX, its DMA engines and
 * serial ports, the audio SysMMU, the serial LIF) and the voice-trigger
 * block VTS (CMU_VTS, the microphone pads): stock pd_aud@15861880
 * (cal_id = <0xb1380000>, PD_AUD, need_smc = <0x18d10204>, cmu_id =
 * <0x18c00000>) and pd_vts@15863080 (cal_id = <0xb1380017>, PD_VTS,
 * need_smc = <0x15322000>, cmu_id = <0x15300000>).
 *
 * Every register and value is from the vendor kernel for this SoC
 * (GPL-2.0), drivers/soc/samsung/cal-if/s5e9925/pmucal/
 * flexpmu_cal_local_s5e9925.h: aud_on, aud_cmu_init, aud_save, aud_off,
 * vts_on, vts_cmu_init, vts_save, vts_off. There is no revision variant of
 * them (s5e9925_cal_data_init() in cal_data.c replaces only the G3D
 * sequences). The order is that of pmucal_local_enable() and
 * pmucal_local_disable() (cal-if/pmucal/pmucal_local.c, with
 * CONFIG_PMUCAL_CMU_INIT=y):
 *
 *  on:  the "on" sequence (the PMU's CONFIGURATION and STATUS); the
 *       firmware call that restores the block's TrustZone access controller
 *       and the hypervisor call that restores its S2MPU, if the hypervisor
 *       lists the domain (exynos_pd_tz_restore() in
 *       exynos-pd/exynos-pd_el3.c, exynos_pd_restore_s2mpu() in
 *       exynos-s2mpu.c); then, at the first power-on of a domain that was
 *       off when the driver started, "cmu_init", else the restore of the
 *       registers saved at the last power-off (pmucal_rae_restore_seq() in
 *       pmucal_rae.c).
 *  off: the save of those registers (pmucal_rae_save_seq(); the vendor's
 *       PMUCAL_READ entries, debug reads of the Q-channel status, are left
 *       out); the firmware and hypervisor calls that save the access
 *       controller and the S2MPU (exynos_pd_tz_save()); the "off" sequence.
 *
 * aud_cmu_init starts with a handshake on the PMU's SPARE_CTRL (set bits
 * 0x6 through the register's "set bits" alias, wait for bit 6 to clear), as
 * g3dcore_cmu_init does, then sets CMU_AUD's muxes and dividers, its USER
 * muxes, CONTROLLER_OPTION (0xf1 << 24, the CMU's automatic clock gating)
 * and two SYSREG_AUD registers. The block registers are reached through
 * two syscons: "samsung,cmu-syscon" (CMU_AUD at 0x18c00000, CMU_VTS at
 * 0x15300000) and "samsung,sysreg" (SYSREG_AUD at 0x18c10000, SYSREG_VTS at
 * 0x15310000). The access controller is "samsung,dtzpc": for AUD
 * D_TZPC_AUD at 0x18d10000, need_smc minus the 0x204 of HSI1 and G3D; for
 * VTS need_smc itself, 0x15322000, which does not follow that pattern.
 *
 * Bring-up: the domains are never switched off unless audio_off_allowed is
 * set, as for G3D; seq_stop_after and trace_delay_ms apply as for G3D.
 */
static bool audio_off_allowed;
module_param(audio_off_allowed, bool, 0644);
MODULE_PARM_DESC(audio_off_allowed,
		 "Exynos 2200: let the AUD and VTS domains be switched off (bring-up)");

/*
 * Pasted here, not passed on to G3D_SEQ(): an argument passed on would be
 * macro-expanded first, and WRITE is a macro (linux/kernel.h).
 */
#define PD_SEQ(_op, _name, _blk, _reg, _mask, _val)			\
	{								\
		.block = EXYNOS_PD_SEQ_##_blk, .reg = (_reg),		\
		.mask = (_mask), .val = (_val),				\
		.op = EXYNOS_PD_SEQ_##_op, .name = (_name),		\
	}

/* An entry of a vendor "save" list: read at power-off, written back at on */
#define PD_SAVE(_name, _blk, _reg)					\
	PD_SEQ(SAVE_RESTORE, _name, _blk, _reg, U32_MAX, 0)

/* aud_on */
static const struct exynos_pd_seq exynos2200_aud_on_seq[] = {
	PD_SEQ(WRITE, "AUD_CONFIGURATION", PMU, 0x1880, BIT(0), 0x1),
	PD_SEQ(WAIT, "AUD_STATUS", PMU, 0x1884, BIT(0), 0x1),
};

/* aud_cmu_init */
static const struct exynos_pd_seq exynos2200_aud_cmu_init_seq[] = {
	PD_SEQ(SET_ATOMIC, "SPARE_CTRL", PMU, 0x3c14, U32_MAX, 0x6),
	PD_SEQ(WAIT, "SPARE_CTRL", PMU, 0x3c14, BIT(6), 0x0),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_AUD_DSIF", CMU, 0x1008, 0x1f, 0x2),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_AUD_PCMC", CMU, 0x1010, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_AUD_SCLK", CMU, 0x1014, 0x1f, 0x1),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_AUD_SERIAL_LIF", CMU, 0x1018, 0x1f, 0x1),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_AUD_SERIAL_LIF_CORE", CMU, 0x101c, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_AUD_UAIF0", CMU, 0x1020, 0x1f, 0x2),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_AUD_UAIF1", CMU, 0x1024, 0x1f, 0x2),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_AUD_UAIF2", CMU, 0x1028, 0x1f, 0x2),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_AUD_UAIF3", CMU, 0x102c, 0x1f, 0x2),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_AUD_UAIF4", CMU, 0x1030, 0x1f, 0x2),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_AUD_UAIF5", CMU, 0x1034, 0x1f, 0x2),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_AUD_UAIF6", CMU, 0x1038, 0x1f, 0x2),
	PD_SEQ(WRITE, "CLK_CON_DIV_CLKAUD_HSI0_NOC", CMU, 0x1800, 0x1f, 0x7),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_AUD_CPU_ACP", CMU, 0x1804, 0x1f, 0x1),
	PD_SEQ(WRITE, "CLK_CON_DIV_CLK_AUD_MCLK", CMU, 0x1808, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_AUD_CNT", CMU, 0x1810, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_AUD_DSIF", CMU, 0x1824, 0x1f, 0x2),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_AUD_PCMC", CMU, 0x1830, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_AUD_SERIAL_LIF", CMU, 0x1838, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_AUD_SERIAL_LIF_CORE", CMU, 0x183c, 0x1f, 0x8),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_AUD_UAIF0", CMU, 0x1840, 0x1f, 0x2),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_AUD_UAIF1", CMU, 0x1844, 0x1f, 0x2),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_AUD_UAIF2", CMU, 0x1848, 0x1f, 0x2),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_AUD_UAIF3", CMU, 0x184c, 0x1f, 0x2),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_AUD_UAIF4", CMU, 0x1850, 0x1f, 0x2),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_AUD_UAIF5", CMU, 0x1854, 0x1f, 0x2),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_AUD_UAIF6", CMU, 0x1858, 0x1f, 0x2),
	PD_SEQ(WRITE, "PLL_CON0_MUX_CLKCMU_AUD_AUDIF0_USER", CMU, 0x0600, BIT(4), 0x10),
	PD_SEQ(WRITE, "PLL_CON0_MUX_CLKCMU_AUD_AUDIF1_USER", CMU, 0x0610, BIT(4), 0x10),
	PD_SEQ(WRITE, "PLL_CON0_MUX_CLK_AUD_RCO_USER", CMU, 0x0660, BIT(4), 0x10),
	PD_SEQ(WRITE, "PLL_CON0_MUX_CP_PCMC_CLK_USER", CMU, 0x0670, BIT(4), 0x0),
	PD_SEQ(WRITE, "PLL_CON0_MUX_CLKVTS_AUD_DMIC0_USER", CMU, 0x0640, BIT(4), 0x0),
	PD_SEQ(WRITE, "PLL_CON0_MUX_CLKVTS_AUD_DMIC1_USER", CMU, 0x0650, BIT(4), 0x0),
	PD_SEQ(WRITE, "AUD_CMU_AUD_CONTROLLER_OPTION", CMU, 0x0800, 0xff000000, 0xf1000000),
	PD_SEQ(WRITE, "AUD_HCHGEN_CLKMUX", CMU, 0x0850, BIT(0), 0x1),
	PD_SEQ(WRITE, "BUS_COMPONENT_DRCG_EN", SYSREG, 0x0104, U32_MAX, 0xffffffff),
	PD_SEQ(WRITE, "MEMCLK", SYSREG, 0x0108, BIT(0), 0x0),
};

/* aud_save, without the PMUCAL_READ entries */
static const struct exynos_pd_seq exynos2200_aud_save_seq[] = {
	PD_SAVE("PLL_LOCKTIME_PLL_AUD", CMU, 0x0000),
	PD_SAVE("PLL_CON2_PLL_AUD", CMU, 0x0108),
	PD_SAVE("PLL_CON4_PLL_AUD", CMU, 0x0110),
	PD_SAVE("PLL_CON5_PLL_AUD", CMU, 0x0114),
	PD_SAVE("PLL_CON6_PLL_AUD", CMU, 0x0118),
	PD_SAVE("PLL_CON7_PLL_AUD", CMU, 0x011c),
	PD_SAVE("PLL_CON8_PLL_AUD", CMU, 0x0120),
	PD_SAVE("CLK_CON_DIV_CLKAUD_HSI0_NOC", CMU, 0x1800),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_AUD_CPU_ACP", CMU, 0x1804),
	PD_SAVE("CLK_CON_DIV_CLK_AUD_MCLK", CMU, 0x1808),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_AUD_AUDIF", CMU, 0x180c),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_AUD_CNT", CMU, 0x1810),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_AUD_CPU_ACLK", CMU, 0x1814),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_AUD_CPU_PCLKDBG", CMU, 0x1818),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_AUD_DSIF", CMU, 0x1824),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_AUD_NOC", CMU, 0x1828),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_AUD_NOCP", CMU, 0x182c),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_AUD_PCMC", CMU, 0x1830),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_AUD_SERIAL_LIF", CMU, 0x1838),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_AUD_SERIAL_LIF_CORE", CMU, 0x183c),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_AUD_UAIF0", CMU, 0x1840),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_AUD_UAIF1", CMU, 0x1844),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_AUD_UAIF2", CMU, 0x1848),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_AUD_UAIF3", CMU, 0x184c),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_AUD_UAIF4", CMU, 0x1850),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_AUD_UAIF5", CMU, 0x1854),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_AUD_UAIF6", CMU, 0x1858),
	PD_SAVE("CLK_CON_MUX_MUX_CLK_AUD_AUDIF", CMU, 0x1000),
	PD_SAVE("CLK_CON_MUX_MUX_CLK_AUD_CPU", CMU, 0x1004),
	PD_SAVE("CLK_CON_MUX_MUX_CLK_AUD_DSIF", CMU, 0x1008),
	PD_SAVE("CLK_CON_MUX_MUX_CLK_AUD_NOC", CMU, 0x100c),
	PD_SAVE("CLK_CON_MUX_MUX_CLK_AUD_PCMC", CMU, 0x1010),
	PD_SAVE("CLK_CON_MUX_MUX_CLK_AUD_SCLK", CMU, 0x1014),
	PD_SAVE("CLK_CON_MUX_MUX_CLK_AUD_SERIAL_LIF", CMU, 0x1018),
	PD_SAVE("CLK_CON_MUX_MUX_CLK_AUD_SERIAL_LIF_CORE", CMU, 0x101c),
	PD_SAVE("CLK_CON_MUX_MUX_CLK_AUD_UAIF0", CMU, 0x1020),
	PD_SAVE("CLK_CON_MUX_MUX_CLK_AUD_UAIF1", CMU, 0x1024),
	PD_SAVE("CLK_CON_MUX_MUX_CLK_AUD_UAIF2", CMU, 0x1028),
	PD_SAVE("CLK_CON_MUX_MUX_CLK_AUD_UAIF3", CMU, 0x102c),
	PD_SAVE("CLK_CON_MUX_MUX_CLK_AUD_UAIF4", CMU, 0x1030),
	PD_SAVE("CLK_CON_MUX_MUX_CLK_AUD_UAIF5", CMU, 0x1034),
	PD_SAVE("CLK_CON_MUX_MUX_CLK_AUD_UAIF6", CMU, 0x1038),
	PD_SAVE("CLK_CON_MUX_MUX_HCHGEN_CLK_AUD_CPU", CMU, 0x103c),
	PD_SAVE("PLL_CON0_MUX_CLKCMU_AUD_AUDIF0_USER", CMU, 0x0600),
	PD_SAVE("PLL_CON0_MUX_CLKCMU_AUD_AUDIF1_USER", CMU, 0x0610),
	PD_SAVE("PLL_CON0_MUX_CLKCMU_AUD_CPU_USER", CMU, 0x0620),
	PD_SAVE("PLL_CON0_MUX_CLKCMU_AUD_NOC_USER", CMU, 0x0630),
	PD_SAVE("PLL_CON0_MUX_CLKVTS_AUD_DMIC0_USER", CMU, 0x0640),
	PD_SAVE("PLL_CON0_MUX_CLKVTS_AUD_DMIC1_USER", CMU, 0x0650),
	PD_SAVE("PLL_CON0_MUX_CLK_AUD_RCO_USER", CMU, 0x0660),
	PD_SAVE("PLL_CON0_MUX_CP_PCMC_CLK_USER", CMU, 0x0670),
	PD_SAVE("PLL_CON3_PLL_AUD", CMU, 0x010c),
	PD_SEQ(CHECK_SKIP, "PLL_CON3_PLL_AUD", CMU, 0x010c, BIT(31), 0x0),
	PD_SEQ(WAIT, "PLL_CON3_PLL_AUD", CMU, 0x010c, BIT(29), 0x20000000),
	PD_SAVE("PLL_CON0_PLL_AUD", CMU, 0x0100),
	PD_SAVE("PLL_CON1_PLL_AUD", CMU, 0x0104),
	PD_SAVE("AUD_HCHGEN_CLKMUX", CMU, 0x0850),
	PD_SAVE("DMYQCH_CON_ABOX_QCH_CPU", CMU, 0x3000),
	PD_SAVE("DMYQCH_CON_DFTMUX_AUD_QCH", CMU, 0x3004),
	PD_SAVE("DMYQCH_CON_DMIC_AUD0_QCH_DMIC", CMU, 0x3008),
	PD_SAVE("DMYQCH_CON_DMIC_AUD1_QCH_DMIC", CMU, 0x300c),
	PD_SAVE("DMYQCH_CON_DMIC_AUD2_QCH_DMIC", CMU, 0x3010),
	PD_SAVE("QCH_CON_SERIAL_LIF_QCH_BCLK", CMU, 0x3014),
	PD_SAVE("QCH_CON_ABOX_QCH_ACLK", CMU, 0x3080),
	PD_SAVE("QCH_CON_ABOX_QCH_BCLK0", CMU, 0x3084),
	PD_SAVE("QCH_CON_ABOX_QCH_BCLK1", CMU, 0x3088),
	PD_SAVE("QCH_CON_ABOX_QCH_BCLK2", CMU, 0x308c),
	PD_SAVE("QCH_CON_ABOX_QCH_BCLK3", CMU, 0x3090),
	PD_SAVE("QCH_CON_ABOX_QCH_BCLK4", CMU, 0x3094),
	PD_SAVE("QCH_CON_ABOX_QCH_BCLK5", CMU, 0x3098),
	PD_SAVE("QCH_CON_ABOX_QCH_BCLK6", CMU, 0x309c),
	PD_SAVE("QCH_CON_ABOX_QCH_BCLK_DSIF", CMU, 0x30a0),
	PD_SAVE("QCH_CON_ABOX_QCH_C2A0", CMU, 0x30a4),
	PD_SAVE("QCH_CON_ABOX_QCH_C2A1", CMU, 0x30a8),
	PD_SAVE("QCH_CON_ABOX_QCH_CCLK_ASB", CMU, 0x30ac),
	PD_SAVE("QCH_CON_ABOX_QCH_CNT", CMU, 0x30b0),
	PD_SAVE("QCH_CON_ABOX_QCH_CPU0", CMU, 0x30b4),
	PD_SAVE("QCH_CON_ABOX_QCH_CPU1", CMU, 0x30b8),
	PD_SAVE("QCH_CON_ABOX_QCH_CPU2", CMU, 0x30bc),
	PD_SAVE("QCH_CON_ABOX_QCH_L2", CMU, 0x30c0),
	PD_SAVE("QCH_CON_ABOX_QCH_NEON0", CMU, 0x30c4),
	PD_SAVE("QCH_CON_ABOX_QCH_NEON1", CMU, 0x30c8),
	PD_SAVE("QCH_CON_ABOX_QCH_NEON2", CMU, 0x30cc),
	PD_SAVE("QCH_CON_ABOX_QCH_PCMC_CLK", CMU, 0x30d0),
	PD_SAVE("QCH_CON_ABOX_QCH_XCLK0", CMU, 0x30d4),
	PD_SAVE("QCH_CON_ABOX_QCH_XCLK1", CMU, 0x30d8),
	PD_SAVE("QCH_CON_ABOX_QCH_XCLK2", CMU, 0x30dc),
	PD_SAVE("QCH_CON_AUD_CMU_AUD_QCH", CMU, 0x30e0),
	PD_SAVE("QCH_CON_BAAW_D_AUDCHUBVTS_QCH", CMU, 0x30e4),
	PD_SAVE("QCH_CON_DMIC_AUD0_QCH_PCLK", CMU, 0x30e8),
	PD_SAVE("QCH_CON_DMIC_AUD1_QCH_PCLK", CMU, 0x30ec),
	PD_SAVE("QCH_CON_DMIC_AUD2_QCH_PCLK", CMU, 0x30f0),
	PD_SAVE("QCH_CON_D_TZPC_AUD_QCH", CMU, 0x30f4),
	PD_SAVE("QCH_CON_LH_QDI_SI_D_AUD_QCH", CMU, 0x30f8),
	PD_SAVE("QCH_CON_MAILBOX_AUD0_QCH", CMU, 0x30fc),
	PD_SAVE("QCH_CON_MAILBOX_AUD1_QCH", CMU, 0x3100),
	PD_SAVE("QCH_CON_MAILBOX_AUD2_QCH", CMU, 0x3104),
	PD_SAVE("QCH_CON_MAILBOX_AUD3_QCH", CMU, 0x3108),
	PD_SAVE("QCH_CON_PPMU_AUD_QCH", CMU, 0x310c),
	PD_SAVE("QCH_CON_RSTNSYNC_CLK_AUD_CPU0_SW_RESET_QCH", CMU, 0x3110),
	PD_SAVE("QCH_CON_RSTNSYNC_CLK_AUD_CPU1_SW_RESET_QCH", CMU, 0x3114),
	PD_SAVE("QCH_CON_RSTNSYNC_CLK_AUD_CPU2_SW_RESET_QCH", CMU, 0x3118),
	PD_SAVE("QCH_CON_RSTNSYNC_CLK_AUD_CPU_PCLKDBG_QCH", CMU, 0x311c),
	PD_SAVE("QCH_CON_SERIAL_LIF_QCH_ACLK", CMU, 0x3120),
	PD_SAVE("QCH_CON_SERIAL_LIF_QCH_PCLK", CMU, 0x3124),
	PD_SAVE("QCH_CON_SLH_AST_SI_G_PPMU_AUD_QCH", CMU, 0x3128),
	PD_SAVE("QCH_CON_SLH_AXI_MI_LD_HSI0AUD_QCH", CMU, 0x312c),
	PD_SAVE("QCH_CON_SLH_AXI_MI_P_AUD_QCH", CMU, 0x3130),
	PD_SAVE("QCH_CON_SLH_AXI_SI_LD_AUDHSI0_QCH", CMU, 0x3134),
	PD_SAVE("QCH_CON_SLH_AXI_SI_LP_AUDCHUBVTS_QCH", CMU, 0x3138),
	PD_SAVE("QCH_CON_SMMU_AUD_QCH_S1", CMU, 0x313c),
	PD_SAVE("QCH_CON_SMMU_AUD_QCH_S2", CMU, 0x3140),
	PD_SAVE("QCH_CON_SYSREG_AUD_QCH", CMU, 0x3144),
	PD_SAVE("QCH_CON_TREX_AUD_QCH", CMU, 0x3148),
	PD_SAVE("QCH_CON_VGEN_LITE_AUD_QCH", CMU, 0x314c),
	PD_SAVE("QCH_CON_WDT_AUD_QCH", CMU, 0x3150),
	PD_SAVE("QCH_CON_ABOX_QCH_ACLK_ACP", CMU, 0x315c),
	PD_SAVE("QCH_CON_ABOX_QCH_ACLK_ASB", CMU, 0x3160),
	PD_SAVE("QCH_CON_ABOX_QCH_CCLK_ACP", CMU, 0x3164),
	PD_SAVE("QCH_CON_DMAILBOX_AUD_QCH_ACLK", CMU, 0x3168),
	PD_SAVE("QCH_CON_DMAILBOX_AUD_QCH_CCLK", CMU, 0x316c),
	PD_SAVE("QCH_CON_DMAILBOX_AUD_QCH_PCLK", CMU, 0x3170),
	PD_SAVE("QCH_CON_LH_AXI_MI_PERI_ASB_QCH", CMU, 0x3174),
	PD_SAVE("QCH_CON_LH_AXI_SI_PERI_ASB_QCH", CMU, 0x3178),
	PD_SAVE("QCH_CON_SERIAL_LIF_QCH_CCLK", CMU, 0x317c),
	PD_SAVE("MEMPG_CON_ABOX_0", CMU, 0x3018),
	PD_SAVE("MEMPG_CON_ABOX_1", CMU, 0x301c),
	PD_SAVE("MEMPG_CON_ABOX_10", CMU, 0x3020),
	PD_SAVE("MEMPG_CON_ABOX_15", CMU, 0x3024),
	PD_SAVE("MEMPG_CON_ABOX_16", CMU, 0x3028),
	PD_SAVE("MEMPG_CON_ABOX_17", CMU, 0x302c),
	PD_SAVE("MEMPG_CON_ABOX_2", CMU, 0x3030),
	PD_SAVE("MEMPG_CON_ABOX_3", CMU, 0x3034),
	PD_SAVE("MEMPG_CON_ABOX_4", CMU, 0x3038),
	PD_SAVE("MEMPG_CON_ABOX_5", CMU, 0x303c),
	PD_SAVE("MEMPG_CON_ABOX_6", CMU, 0x3040),
	PD_SAVE("MEMPG_CON_ABOX_7", CMU, 0x3044),
	PD_SAVE("MEMPG_CON_ABOX_8", CMU, 0x3048),
	PD_SAVE("MEMPG_CON_ABOX_9", CMU, 0x304c),
	PD_SAVE("MEMPG_CON_DMIC_AUD0_18", CMU, 0x3050),
	PD_SAVE("MEMPG_CON_DMIC_AUD1_19", CMU, 0x3054),
	PD_SAVE("MEMPG_CON_DMIC_AUD2_20", CMU, 0x3058),
	PD_SAVE("MEMPG_CON_SMMU_AUD_12", CMU, 0x305c),
	PD_SAVE("MEMPG_CON_SMMU_AUD_13", CMU, 0x3060),
	PD_SAVE("MEMPG_CON_TREX_AUD_14", CMU, 0x3064),
	PD_SAVE("AUD_CMU_AUD_CONTROLLER_OPTION", CMU, 0x0800),
	PD_SAVE("BUS_COMPONENT_DRCG_EN", SYSREG, 0x0104),
	PD_SAVE("MEMCLK", SYSREG, 0x0108),
};

/* aud_off */
static const struct exynos_pd_seq exynos2200_aud_off_seq[] = {
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_AUD_UAIF6", CMU, 0x1038, 0x3, 0x0),
	PD_SEQ(WRITE, "AUD_CMU_AUD_CONTROLLER_OPTION", CMU, 0x0800, BIT(24), 0x0),
	PD_SEQ(WRITE, "PLL_CON0_PLL_AUD", CMU, 0x0100, BIT(4), 0x0),
	PD_SEQ(WRITE, "AUD_CONFIGURATION", PMU, 0x1880, BIT(0), 0x0),
	PD_SEQ(WAIT, "AUD_STATUS", PMU, 0x1884, BIT(0), 0x0),
};

/* vts_on */
static const struct exynos_pd_seq exynos2200_vts_on_seq[] = {
	PD_SEQ(WRITE, "VTS_CONFIGURATION", PMU, 0x3080, BIT(0), 0x1),
	PD_SEQ(WAIT, "VTS_STATUS", PMU, 0x3084, BIT(0), 0x1),
};

/* vts_cmu_init */
static const struct exynos_pd_seq exynos2200_vts_cmu_init_seq[] = {
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLKVTS_AUD_DMIC1", CMU, 0x1000, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_VTS_NOC", CMU, 0x1004, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_VTS_DMIC_PAD", CMU, 0x100c, 0x1f, 0x1),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLKVTS_AUD_DMIC0", CMU, 0x1800, 0x1f, 0x1),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLKVTS_AUD_DMIC1", CMU, 0x1804, 0x1f, 0x7),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_VTS_CPU", CMU, 0x1808, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_VTS_DMIC_IF", CMU, 0x1814, 0x1f, 0x3),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_VTS_DMIC_IF_DIV2", CMU, 0x1818, 0x1f, 0x1),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_VTS_NOC", CMU, 0x181c, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_VTS_SERIAL_LIF", CMU, 0x1820, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_VTS_SERIAL_LIF_CORE", CMU, 0x1824, 0x1f, 0x7),
	PD_SEQ(WRITE, "PLL_CON0_MUX_CLKCMU_VTS_DMIC_USER", CMU, 0x0620, BIT(4), 0x10),
	PD_SEQ(WRITE, "PLL_CON0_MUX_CLKALIVE_VTS_RCO_USER", CMU, 0x0610, BIT(4), 0x10),
	PD_SEQ(WRITE, "PLL_CON0_MUX_CLKALIVE_VTS_NOC_USER", CMU, 0x0600, BIT(4), 0x10),
	PD_SEQ(WRITE, "VTS_CMU_VTS_CONTROLLER_OPTION", CMU, 0x0800, 0xff000000, 0xf1000000),
	PD_SEQ(WRITE, "BUS_COMPONENT_DRCG_EN", SYSREG, 0x0104, U32_MAX, 0xffffffff),
	PD_SEQ(WRITE, "MEMCLK", SYSREG, 0x0108, BIT(0), 0x0),
};

/* vts_save, without the PMUCAL_READ entries */
static const struct exynos_pd_seq exynos2200_vts_save_seq[] = {
	PD_SAVE("CLK_CON_DIV_DIV_CLKVTS_AUD_DMIC0", CMU, 0x1800),
	PD_SAVE("CLK_CON_DIV_DIV_CLKVTS_AUD_DMIC1", CMU, 0x1804),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_VTS_CPU", CMU, 0x1808),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_VTS_DMIC_IF", CMU, 0x1814),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_VTS_DMIC_IF_DIV2", CMU, 0x1818),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_VTS_NOC", CMU, 0x181c),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_VTS_SERIAL_LIF", CMU, 0x1820),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_VTS_SERIAL_LIF_CORE", CMU, 0x1824),
	PD_SAVE("CLK_CON_MUX_MUX_CLKVTS_AUD_DMIC1", CMU, 0x1000),
	PD_SAVE("CLK_CON_MUX_MUX_CLK_VTS_NOC", CMU, 0x1004),
	PD_SAVE("CLK_CON_MUX_MUX_CLK_VTS_DMIC_PAD", CMU, 0x100c),
	PD_SAVE("PLL_CON0_MUX_CLKALIVE_VTS_NOC_USER", CMU, 0x0600),
	PD_SAVE("PLL_CON0_MUX_CLKALIVE_VTS_RCO_USER", CMU, 0x0610),
	PD_SAVE("PLL_CON0_MUX_CLKCMU_VTS_DMIC_USER", CMU, 0x0620),
	PD_SAVE("DMYQCH_CON_DMIC_IF0_QCH_DMIC", CMU, 0x3000),
	PD_SAVE("DMYQCH_CON_DMIC_IF1_QCH_DMIC", CMU, 0x3004),
	PD_SAVE("DMYQCH_CON_DMIC_IF2_QCH_DMIC", CMU, 0x3008),
	PD_SAVE("DMYQCH_CON_SS_VTS_GLUE_QCH_DMIC_AUD_DIV2_CLK", CMU, 0x300c),
	PD_SAVE("DMYQCH_CON_SS_VTS_GLUE_QCH_DMIC_IF_PAD0", CMU, 0x3010),
	PD_SAVE("DMYQCH_CON_SS_VTS_GLUE_QCH_DMIC_IF_PAD1", CMU, 0x3014),
	PD_SAVE("DMYQCH_CON_SS_VTS_GLUE_QCH_DMIC_IF_PAD2", CMU, 0x3018),
	PD_SAVE("QCH_CON_BAAW_VTS_QCH", CMU, 0x3038),
	PD_SAVE("QCH_CON_LH_AXI_MI_IP_VC2VTS_QCH", CMU, 0x303c),
	PD_SAVE("QCH_CON_LH_AXI_SI_ID_VTS2VC_QCH", CMU, 0x3040),
	PD_SAVE("QCH_CON_ASYNCINTERRUPT_VTS_QCH_ASYNCINTERRUPT_VT", CMU, 0x3044),
	PD_SAVE("QCH_CON_DMIC_IF0_QCH_PCLK", CMU, 0x3064),
	PD_SAVE("QCH_CON_DMIC_IF1_QCH_PCLK", CMU, 0x3068),
	PD_SAVE("QCH_CON_DMIC_IF2_QCH_PCLK", CMU, 0x306c),
	PD_SAVE("QCH_CON_GPIO_VTS_QCH", CMU, 0x3074),
	PD_SAVE("QCH_CON_INTMEM_CODE_QCH", CMU, 0x3084),
	PD_SAVE("QCH_CON_INTMEM_DATA0_QCH", CMU, 0x3088),
	PD_SAVE("QCH_CON_INTMEM_DATA1_QCH", CMU, 0x308c),
	PD_SAVE("QCH_CON_INTMEM_PCM_QCH", CMU, 0x3090),
	PD_SAVE("QCH_CON_MAILBOX_ABOX_VTS_QCH", CMU, 0x3094),
	PD_SAVE("QCH_CON_MAILBOX_AP_VTS_QCH", CMU, 0x3098),
	PD_SAVE("QCH_CON_MAILBOX_DNC_VTS_QCH", CMU, 0x309c),
	PD_SAVE("QCH_CON_SERIAL_LIF_VT_QCH_ACLK", CMU, 0x30a4),
	PD_SAVE("QCH_CON_SERIAL_LIF_VT_QCH_BCLK", CMU, 0x30a8),
	PD_SAVE("QCH_CON_SERIAL_LIF_VT_QCH_CCLK", CMU, 0x30ac),
	PD_SAVE("QCH_CON_SERIAL_LIF_VT_QCH_PCLK", CMU, 0x30b0),
	PD_SAVE("QCH_CON_SYSREG_VTS_QCH", CMU, 0x30cc),
	PD_SAVE("QCH_CON_TIMER1_QCH", CMU, 0x30d0),
	PD_SAVE("QCH_CON_TIMER2_QCH", CMU, 0x30d4),
	PD_SAVE("QCH_CON_TIMER_QCH", CMU, 0x30d8),
	PD_SAVE("QCH_CON_VTS_CMU_VTS_QCH", CMU, 0x30e0),
	PD_SAVE("QCH_CON_WDT_VTS_QCH", CMU, 0x30e4),
	PD_SAVE("QCH_CON_YAMIN_MCU_VTS_QCH_CLKIN", CMU, 0x30e8),
	PD_SAVE("QCH_CON_YAMIN_MCU_VTS_QCH_DBGCLK", CMU, 0x30ec),
	PD_SAVE("VTS_CMU_VTS_CONTROLLER_OPTION", CMU, 0x0800),
	PD_SAVE("BUS_COMPONENT_DRCG_EN", SYSREG, 0x0104),
	PD_SAVE("MEMCLK", SYSREG, 0x0108),
};

/* vts_off */
static const struct exynos_pd_seq exynos2200_vts_off_seq[] = {
	PD_SEQ(WRITE, "VTS_CMU_VTS_CONTROLLER_OPTION", CMU, 0x0800, BIT(24), 0x0),
	PD_SEQ(WRITE, "VTS_CONFIGURATION", PMU, 0x3080, BIT(0), 0x0),
	PD_SEQ(WAIT, "VTS_STATUS", PMU, 0x3084, BIT(0), 0x0),
};

static void exynos2200_pmucal_save(struct exynos_pm_domain *pd)
{
	const struct exynos_pd_pmucal *p = pd->cfg->pmucal;
	unsigned int i, val, n = 0;

	for (i = 0; i < p->num_save; i++) {
		const struct exynos_pd_seq *s = &p->save[i];

		if (s->op != EXYNOS_PD_SEQ_SAVE_RESTORE)
			continue;

		if (trace_delay_ms) {
			dev_info(pd->dev, "save %u: about to read %s %s %#x\n",
				 i, s->name, exynos_pd_seq_block_names[s->block],
				 s->reg);
			exynos_pd_trace();
		}
		if (regmap_read(pd->seq_regmap[s->block], s->reg, &val)) {
			pd->saved_valid = false;
			return;
		}
		pd->save_buf[i] = val;
		dev_dbg(pd->dev, "save %u: %s = %#x\n", i, s->name, val);
		n++;
	}

	pd->saved_valid = true;
	dev_info(pd->dev, "saved %u registers\n", n);
}

/*
 * pmucal_rae_restore_seq(): each saved register written back whole, in
 * order; a CHECK_SKIP skips the next step if its register's bits equal its
 * value (PLL_AUD: no wait for the PLL to lock when it is not enabled).
 */
static int exynos2200_pmucal_restore(struct exynos_pm_domain *pd)
{
	const struct exynos_pd_pmucal *p = pd->cfg->pmucal;
	unsigned int i, val, n = 0;
	bool skip = false;
	int err;

	for (i = 0; i < p->num_save; i++) {
		const struct exynos_pd_seq *s = &p->save[i];
		struct regmap *map = pd->seq_regmap[s->block];

		if (skip) {
			dev_info(pd->dev, "restore %u: %s: skipped\n", i,
				 s->name);
			skip = false;
			continue;
		}

		switch (s->op) {
		case EXYNOS_PD_SEQ_SAVE_RESTORE:
			if (!pd->saved_valid)
				break;
			if (trace_delay_ms) {
				dev_info(pd->dev, "restore %u: %s %s %#x = %#x\n",
					 i, s->name,
					 exynos_pd_seq_block_names[s->block],
					 s->reg, pd->save_buf[i]);
				exynos_pd_trace();
			}
			err = regmap_write(map, s->reg, pd->save_buf[i]);
			if (err)
				return err;
			n++;
			break;
		case EXYNOS_PD_SEQ_CHECK_SKIP:
			if (trace_delay_ms) {
				dev_info(pd->dev, "restore %u: %s: about to read %s %#x\n",
					 i, s->name,
					 exynos_pd_seq_block_names[s->block],
					 s->reg);
				exynos_pd_trace();
			}
			err = regmap_read(map, s->reg, &val);
			if (err)
				return err;
			skip = (val & s->mask) == s->val;
			dev_info(pd->dev, "restore %u: %s = %#x: %s the next step\n",
				 i, s->name, val, skip ? "skipping" : "making");
			break;
		default:
			err = exynos_pd_run_ops(pd, "restore", s, 1);
			if (err)
				return err;
			break;
		}
	}

	dev_info(pd->dev, "restored %u registers%s\n", n,
		 pd->saved_valid ? "" : " (nothing saved)");
	pd->saved_valid = false;

	return 0;
}

static int exynos2200_pmucal_power(struct exynos_pm_domain *pd, bool power_on)
{
	const struct exynos_pd_pmucal *p = pd->cfg->pmucal;
	unsigned long id = 0;
	int err;

	if (!power_on) {
		if (!pd->cfg->off_allowed || !*pd->cfg->off_allowed) {
			dev_info(pd->dev, "power-off refused: %s is not set\n",
				 pd->cfg->off_allowed == &audio_off_allowed ?
				 "audio_off_allowed" : "camera_off_allowed");
			return -EBUSY;
		}

		exynos2200_pmucal_save(pd);

		dev_info(pd->dev, "power off: saving the access controller (SMC %#x, %d, %pa, %d)\n",
			 EXYNOS_SMC_CMD_PREPARE_PD_ONOFF, EXYNOS_GET_IN_PD_DOWN,
			 &(phys_addr_t){ pd->ac_pa + pd->cfg->smc_offset },
			 EXYNOS_RUNTIME_PM_TZPC_GROUP);
		exynos_pd_trace();
		err = exynos_pd_access_controller_power_id(pd, false, &id);
		if (err) {
			dev_err(pd->dev, "SMC before power-off failed: %d\n",
				err);
			return err;
		}
		exynos_pd_s2mpu(pd, false, id);

		err = exynos_pd_run_ops(pd, "off", p->off, p->num_off);
		if (err)
			return err;

		dev_info(pd->dev, "power off\n");
		return 0;
	}

	err = exynos_pd_run_ops(pd, "on", p->on, p->num_on);
	if (err)
		return err;

	if (seq_stop_after == 1) {
		dev_info(pd->dev, "stopping after the PMU as asked\n");
		return -ECANCELED;
	}

	dev_info(pd->dev, "restoring the access controller (SMC %#x, %d, %pa, %d)\n",
		 EXYNOS_SMC_CMD_PREPARE_PD_ONOFF, EXYNOS_WAKEUP_PD_DOWN,
		 &(phys_addr_t){ pd->ac_pa + pd->cfg->smc_offset },
		 EXYNOS_RUNTIME_PM_TZPC_GROUP);
	exynos_pd_trace();
	err = exynos_pd_access_controller_power_id(pd, true, &id);
	if (err) {
		/*
		 * The block's registers must not be touched without it. The
		 * PMU is always reachable: switch the domain off again, as
		 * for HSI1.
		 */
		dev_err(pd->dev, "SMC after power-on failed: %d; powering off\n",
			err);
		regmap_update_bits(pd->regmap, pd->configuration_reg,
				   pd->cfg->local_pwr_cfg, 0);
		return -EIO;
	}

	exynos_pd_s2mpu(pd, true, id);

	if (seq_stop_after == 2) {
		dev_info(pd->dev, "stopping after the SMC as asked\n");
		return -ECANCELED;
	}

	if (pd->first_on) {
		err = exynos_pd_run_ops(pd, "cmu_init", p->cmu_init,
					p->num_cmu_init);
		if (err)
			return err;
		pd->first_on = false;
	} else {
		err = exynos2200_pmucal_restore(pd);
		if (err)
			return err;
	}

	dev_info(pd->dev, "power on\n");
	return 0;
}

/*
 * Mappings only: the PMU (the parent's regmap), the block's CMU and
 * system registers. Nothing of the block is read: it may be off.
 */
static int exynos2200_pmucal_probe(struct exynos_pm_domain *pd)
{
	const struct exynos_pd_pmucal *p = pd->cfg->pmucal;
	struct device *dev = pd->dev;
	int ret;

	pd->seq_regmap[EXYNOS_PD_SEQ_PMU] = pd->regmap;

	if (p->cmu_size) {
		ret = exynos2200_g3d_syscon(pd, EXYNOS_PD_SEQ_CMU,
					    "samsung,cmu-syscon", p->cmu_size);
		if (ret)
			return ret;
	}

	if (p->sysreg_size) {
		ret = exynos2200_g3d_syscon(pd, EXYNOS_PD_SEQ_SYSREG,
					    "samsung,sysreg", p->sysreg_size);
		if (ret)
			return ret;
	}

	if (p->cmu2_size) {
		ret = exynos2200_g3d_syscon(pd, EXYNOS_PD_SEQ_CMU2,
					    "samsung,cmu2-syscon", p->cmu2_size);
		if (ret)
			return ret;
	}

	if ((pd->cfg->smc_offset || pd->cfg->smc_at_ac) &&
	    !of_property_present(dev->of_node, "samsung,dtzpc"))
		return dev_err_probe(dev, -EINVAL, "missing samsung,dtzpc\n");

	pd->save_buf = devm_kcalloc(dev, p->num_save, sizeof(*pd->save_buf),
				    GFP_KERNEL);
	if (!pd->save_buf)
		return -ENOMEM;

	return 0;
}

#define EXYNOS_PD_PMUCAL(_pfx, _cmu_size, _sysreg_size)			\
	{								\
		.on = _pfx##_on_seq,					\
		.num_on = ARRAY_SIZE(_pfx##_on_seq),			\
		.cmu_init = _pfx##_cmu_init_seq,			\
		.num_cmu_init = ARRAY_SIZE(_pfx##_cmu_init_seq),	\
		.save = _pfx##_save_seq,				\
		.num_save = ARRAY_SIZE(_pfx##_save_seq),		\
		.off = _pfx##_off_seq,					\
		.num_off = ARRAY_SIZE(_pfx##_off_seq),			\
		.cmu_size = (_cmu_size),				\
		.sysreg_size = (_sysreg_size),				\
	}

/* Highest offsets used: CMU_AUD 0x317c, CMU_VTS 0x30ec, SYSREGs 0x108 */
static const struct exynos_pd_pmucal exynos2200_aud_pmucal =
	EXYNOS_PD_PMUCAL(exynos2200_aud, 0x3180, 0x10c);

static const struct exynos_pd_pmucal exynos2200_vts_pmucal =
	EXYNOS_PD_PMUCAL(exynos2200_vts, 0x30f0, 0x10c);

static const struct exynos_pm_domain_config exynos2200_aud_cfg = {
	.local_pwr_cfg		= BIT(0),
	.smc_offset		= 0x0204,
	.use_parent_regmap	= true,
	.status_timeout_us	= 200000,
	.no_smc_at_probe	= true,
	.on_in_sleep		= true,
	.s2mpu			= true,
	.s2mpu_instances	= 50,
	.off_allowed		= &audio_off_allowed,
	.pmucal			= &exynos2200_aud_pmucal,
	.power			= exynos2200_pmucal_power,
	.probe			= exynos2200_pmucal_probe,
};

static const struct exynos_pm_domain_config exynos2200_vts_cfg = {
	.local_pwr_cfg		= BIT(0),
	.smc_at_ac		= true,
	.use_parent_regmap	= true,
	.status_timeout_us	= 200000,
	.no_smc_at_probe	= true,
	.on_in_sleep		= true,
	.s2mpu			= true,
	.s2mpu_instances	= 50,
	.off_allowed		= &audio_off_allowed,
	.pmucal			= &exynos2200_vts_pmucal,
	.power			= exynos2200_pmucal_power,
	.probe			= exynos2200_pmucal_probe,
};

/*
 * Exynos 2200 (s5e9925), the camera receiver blocks: stock
 * pd_csis@15861f00 (cal_id 0xb1380004, cmu_id 0x17000000, no need_smc,
 * parent pd_nocl1c) and its child pd_allcsis@15862000 (cal_id 0xb1380006,
 * need_smc 0x17010204, cmu_id 0x170e0000), base0.dts:12105-12137. The
 * CSIS links, the DC-PHYs, the CSIS WDMA and the three CSIS SysMMUs are in
 * pd_allcsis (stock power-domains of sysmmu_d0/d1/d2_csis, base0.dts:377,
 * 392, 407). Every register and value is from the vendor kernel,
 * drivers/soc/samsung/cal-if/s5e9925/pmucal/flexpmu_cal_local_s5e9925.h:
 * csis_on, csis_off (csis_cmu_init and csis_save are empty) and
 * allcsis_on, allcsis_cmu_init, allcsis_save, allcsis_off, in the order of
 * pmucal_local_enable()/pmucal_local_disable(), as for AUD above.
 *
 * pd_csis also powers MIPI_DCPHY_M0S4S4S4S4S2 (PMU 0x0710) before CSIS
 * itself. Its parent is NOCL1C (below); as a check, its power-on still
 * refuses unless NOCL1C's status (0x1a84 bit 0) reads on.
 *
 * allcsis_cmu_init sets CMU_ALLCSIS (0x170e0000, "samsung,cmu2-syscon")
 * and CMU_CSIS (0x17000000, "samsung,cmu-syscon": in pd_csis, on by then)
 * and SYSREG_CSIS (0x17020000). In allcsis_save, the two CMU_CSIS dividers
 * are saved only while CSIS_STATUS is on (PMUCAL_SAVE_RESTORE with
 * cond 0x15860000 + 0x1f04 bit 0): pd_csis is the parent, so it always is
 * while pd_allcsis is on. The PMUCAL_READ debug reads are left out.
 *
 * The access controller of ALLCSIS is D_TZPC_CSIS at 0x17010000
 * ("samsung,dtzpc", need_smc minus 0x204 as for AUD); the hypervisor's
 * S2MPU instances CSIS_D0..D2 are numbers 4-6 of the stock s2mpu node
 * (base0.dts:9547-9553), restored through the domain's number as for AUD.
 *
 * Bring-up: neither domain is switched off unless camera_off_allowed is
 * set; seq_stop_after and trace_delay_ms apply as for AUD.
 */
static bool camera_off_allowed;
module_param(camera_off_allowed, bool, 0644);
MODULE_PARM_DESC(camera_off_allowed,
		 "Exynos 2200: let the CSIS and ALLCSIS domains be switched off (bring-up)");

/*
 * NOCL1C, the camera blocks' bus (stock pd_nocl1c@15861a80, cal_id
 * 0xb1380002, need_smc 0x1a610204, cmu_id 0x1a600000, base0.dts:12082-12090;
 * the parent of pd_csis, pd_brp, pd_cstat and others). The bootloader
 * leaves it off (C2: PMU 0x1a84 = 0). Its sequences are the vendor's
 * nocl1c_on, nocl1c_cmu_init, nocl1c_save (without PMUCAL_READ; the DIV
 * entry's condition is NOCL1C's own status, true while it is on) and
 * nocl1c_off (flexpmu_cal_local_s5e9925.h), with CMU_NOCL1C at 0x1a600000
 * ("samsung,cmu-syscon"), SYSREG_NOCL1C at 0x1a620000 ("samsung,sysreg")
 * and D_TZPC_NOCL1C at 0x1a610000 ("samsung,dtzpc", need_smc minus
 * 0x204). It has no S2MPU instance.
 */

/* nocl1c_on */
static const struct exynos_pd_seq exynos2200_nocl1c_on_seq[] = {
	PD_SEQ(WRITE, "NOCL1C_CONFIGURATION", PMU, 0x1a80, BIT(0), 0x1),
	PD_SEQ(WAIT, "NOCL1C_STATUS", PMU, 0x1a84, BIT(0), 0x1),
};

/* nocl1c_cmu_init */
static const struct exynos_pd_seq exynos2200_nocl1c_cmu_init_seq[] = {
	PD_SEQ(WRITE, "BUS_COMPONENT_DRCG_EN", SYSREG, 0x0104, U32_MAX, 0xffffffff),
	PD_SEQ(WRITE, "BUS_COMPONENT_DRCG_EN_1", SYSREG, 0x010c, U32_MAX, 0xffffffff),
	PD_SEQ(WRITE, "BUS_COMPONENT_DRCG_EN_2", SYSREG, 0x0110, U32_MAX, 0xffffffff),
	PD_SEQ(WRITE, "MEMCLK", SYSREG, 0x0108, BIT(0), 0x0),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_NOCL1C_NOCP", CMU, 0x1800, 0x7, 0x2),
	PD_SEQ(WRITE, "PLL_CON0_MUX_CLKCMU_NOCL1C_NOC_USER", CMU, 0x0600, BIT(4), 0x10),
	PD_SEQ(WRITE, "NOCL1C_CMU_NOCL1C_CONTROLLER_OPTION", CMU, 0x0800, 0xff000000, 0xf1000000),
	PD_SEQ(WRITE, "NOCL1C_HCHGEN_CLKMUX_CMUREF", CMU, 0x0840, BIT(0), 0x0),
};

/* nocl1c_save, without the PMUCAL_READ entries */
static const struct exynos_pd_seq exynos2200_nocl1c_save_seq[] = {
	PD_SAVE("CLK_CON_DIV_DIV_CLK_NOCL1C_NOCP", CMU, 0x1800),
	PD_SAVE("PLL_CON0_MUX_CLKCMU_NOCL1C_NOC_USER", CMU, 0x0600),
	PD_SAVE("DMYQCH_CON_CMU_NOCL1C_CMUREF_QCH", CMU, 0x3000),
	PD_SAVE("QCH_CON_LH_AXI_MI_D0_BRP_QCH", CMU, 0x3048),
	PD_SAVE("QCH_CON_LH_AXI_MI_D0_YUVP_QCH", CMU, 0x3054),
	PD_SAVE("QCH_CON_LH_AXI_MI_D1_BRP_QCH", CMU, 0x3058),
	PD_SAVE("QCH_CON_LH_AXI_MI_D2_BRP_QCH", CMU, 0x3060),
	PD_SAVE("QCH_CON_LH_AXI_MI_D3_MCSC_QCH", CMU, 0x307c),
	PD_SAVE("QCH_CON_LH_AXI_MI_D4_MCSC_QCH", CMU, 0x3080),
	PD_SAVE("QCH_CON_SIU_8X1_P0_NOCL1C_QCH", CMU, 0x3084),
	PD_SAVE("QCH_CON_SLH_AST_MI_G_PPMU_BRP_QCH", CMU, 0x3088),
	PD_SAVE("QCH_CON_SLH_AXI_MI_D1_YUVP_QCH", CMU, 0x308c),
	PD_SAVE("QCH_CON_SLH_AXI_SI_P_BRP_QCH", CMU, 0x3098),
	PD_SAVE("QCH_CON_D_TZPC_NOCL1C_QCH", CMU, 0x30b4),
	PD_SAVE("QCH_CON_SLH_AXI_MI_D0_MCSC_QCH", CMU, 0x30b8),
	PD_SAVE("QCH_CON_LH_AST_SI_G_NOCL1C_QCH", CMU, 0x30bc),
	PD_SAVE("QCH_CON_LH_AXI_MI_D0_CSIS_QCH", CMU, 0x30c0),
	PD_SAVE("QCH_CON_LH_AXI_MI_D1_CSIS_QCH", CMU, 0x30cc),
	PD_SAVE("QCH_CON_LH_AXI_MI_D1_MCSC_QCH", CMU, 0x30d4),
	PD_SAVE("QCH_CON_LH_AXI_MI_D2_CSIS_QCH", CMU, 0x30dc),
	PD_SAVE("QCH_CON_LH_AXI_MI_D2_MCSC_QCH", CMU, 0x30e4),
	PD_SAVE("QCH_CON_LH_AXI_MI_D_CSTAT_QCH", CMU, 0x30f4),
	PD_SAVE("QCH_CON_NOCL1C_CMU_NOCL1C_QCH", CMU, 0x30fc),
	PD_SAVE("QCH_CON_SLH_AST_MI_G_PPMU_CSIS_QCH", CMU, 0x3110),
	PD_SAVE("QCH_CON_SLH_AST_MI_G_PPMU_CSTAT_QCH", CMU, 0x3114),
	PD_SAVE("QCH_CON_SLH_AST_MI_G_PPMU_MCSC_QCH", CMU, 0x3120),
	PD_SAVE("QCH_CON_SLH_AST_MI_G_PPMU_YUVP_QCH", CMU, 0x3128),
	PD_SAVE("QCH_CON_SLH_AST_MI_IG_PPMU_NOCL1C_QCH", CMU, 0x312c),
	PD_SAVE("QCH_CON_SLH_AST_SI_G_PPMU_NOCL1C_QCH", CMU, 0x3130),
	PD_SAVE("QCH_CON_SLH_AST_SI_IG_PPMU_NOCL1C_QCH", CMU, 0x3134),
	PD_SAVE("QCH_CON_SLH_AST_MI_IG_DEBUG_MUX_NOCL1C_QCH", CMU, 0x3138),
	PD_SAVE("QCH_CON_SLH_AST_SI_IG_DEBUG_MUX_NOCL1C_QCH", CMU, 0x313c),
	PD_SAVE("QCH_CON_SLH_AXI_SI_P_CSIS_QCH", CMU, 0x3154),
	PD_SAVE("QCH_CON_SLH_AXI_SI_P_CSTAT_QCH", CMU, 0x3158),
	PD_SAVE("QCH_CON_SLH_AXI_SI_P_MCSC_QCH", CMU, 0x3164),
	PD_SAVE("QCH_CON_SLH_AXI_SI_P_YUVP_QCH", CMU, 0x316c),
	PD_SAVE("QCH_CON_SYSREG_NOCL1C_QCH", CMU, 0x3170),
	PD_SAVE("QCH_CON_TREX_D_NOCL1C_QCH", CMU, 0x3174),
	PD_SAVE("QCH_CON_TREX_P_NOCL1C_QCH", CMU, 0x3178),
	PD_SAVE("NOCL1C_HCHGEN_CLKMUX_CMUREF", CMU, 0x0840),
	PD_SAVE("NOCL1C_CMU_NOCL1C_CONTROLLER_OPTION", CMU, 0x0800),
	PD_SAVE("BUS_COMPONENT_DRCG_EN", SYSREG, 0x0104),
	PD_SAVE("BUS_COMPONENT_DRCG_EN_1", SYSREG, 0x010c),
	PD_SAVE("BUS_COMPONENT_DRCG_EN_2", SYSREG, 0x0110),
	PD_SAVE("MEMCLK", SYSREG, 0x0108),
};

/* nocl1c_off */
static const struct exynos_pd_seq exynos2200_nocl1c_off_seq[] = {
	PD_SEQ(WRITE, "NOCL1C_CMU_NOCL1C_CONTROLLER_OPTION", CMU, 0x0800, BIT(24), 0x0),
	PD_SEQ(WRITE, "NOCL1C_CONFIGURATION", PMU, 0x1a80, BIT(0), 0x0),
	PD_SEQ(WAIT, "NOCL1C_STATUS", PMU, 0x1a84, BIT(0), 0x0),
};

#define EXYNOS2200_PMU_NOCL1C_STATUS	0x1a84

/* csis_on */
static const struct exynos_pd_seq exynos2200_csis_on_seq[] = {
	PD_SEQ(WRITE, "MIPI_DCPHY_M0S4S4S4S4S2_CONFIGURATION", PMU, 0x0710, BIT(0), 0x1),
	PD_SEQ(WRITE, "CSIS_CONFIGURATION", PMU, 0x1f00, BIT(0), 0x1),
	PD_SEQ(WAIT, "CSIS_STATUS", PMU, 0x1f04, BIT(0), 0x1),
};

/* csis_cmu_init and csis_save are empty */
static const struct exynos_pd_seq exynos2200_csis_cmu_init_seq[] = { };
static const struct exynos_pd_seq exynos2200_csis_save_seq[] = { };

/* csis_off */
static const struct exynos_pd_seq exynos2200_csis_off_seq[] = {
	PD_SEQ(WRITE, "CSIS_CONFIGURATION", PMU, 0x1f00, BIT(0), 0x0),
	PD_SEQ(WAIT, "CSIS_STATUS", PMU, 0x1f04, BIT(0), 0x0),
	PD_SEQ(WRITE, "MIPI_DCPHY_M0S4S4S4S4S2_CONFIGURATION", PMU, 0x0710, BIT(0), 0x0),
};

/* allcsis_on */
static const struct exynos_pd_seq exynos2200_allcsis_on_seq[] = {
	PD_SEQ(WRITE, "ALLCSIS_CONFIGURATION", PMU, 0x2000, BIT(0), 0x1),
	PD_SEQ(WAIT, "ALLCSIS_STATUS", PMU, 0x2004, BIT(0), 0x1),
};

/* allcsis_cmu_init: CMU2 = CMU_ALLCSIS, CMU = CMU_CSIS, SYSREG = SYSREG_CSIS */
static const struct exynos_pd_seq exynos2200_allcsis_cmu_init_seq[] = {
	PD_SEQ(WRITE, "ALLCSIS_CMU_ALLCSIS_CONTROLLER_OPTION", CMU2, 0x0800, 0xff000000, 0xf1000000),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_CSIS_DCPHY", CMU, 0x1800, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_CSIS_NOCP", CMU, 0x1804, 0x1f, 0x1),
	PD_SEQ(WRITE, "PLL_CON0_MUX_CLKCMU_CSIS_NOC_USER", CMU, 0x0630, BIT(4), 0x10),
	PD_SEQ(WRITE, "PLL_CON0_MUX_CLKCMU_CSIS_DCPHY_USER", CMU, 0x0620, BIT(4), 0x10),
	PD_SEQ(WRITE, "PLL_CON0_MUX_CLKCMU_CSIS_OIS_MCU_USER", CMU, 0x0640, BIT(4), 0x10),
	PD_SEQ(WRITE, "PLL_CON0_MUX_CLKALIVE_CSIS_RCO_USER", CMU, 0x0610, BIT(4), 0x10),
	PD_SEQ(WRITE, "PLL_CON0_MUX_CLKALIVE_CSIS_NOC_USER", CMU, 0x0600, BIT(4), 0x10),
	PD_SEQ(WRITE, "CSIS_CMU_CSIS_CONTROLLER_OPTION", CMU, 0x0800, 0xff000000, 0xf1000000),
	PD_SEQ(WRITE, "BUS_COMPONENT_DRCG_EN", SYSREG, 0x0104, U32_MAX, 0xffffffff),
	PD_SEQ(WRITE, "BUS_COMPONENT_DRCG_EN_1", SYSREG, 0x0400, U32_MAX, 0xffffffff),
	PD_SEQ(WRITE, "MEMCLK", SYSREG, 0x0108, BIT(0), 0x0),
	PD_SEQ(WRITE, "QCH_CON_OIS_MCU_TOP_QCH", CMU2, 0x3090, 0x7, 0x6),
};

/* allcsis_save, without the PMUCAL_READ entries */
static const struct exynos_pd_seq exynos2200_allcsis_save_seq[] = {
	PD_SAVE("QCH_CON_ALLCSIS_CMU_ALLCSIS_QCH", CMU2, 0x3040),
	PD_SAVE("QCH_CON_CSIS_PDP_QCH_DMA", CMU2, 0x3044),
	PD_SAVE("QCH_CON_CSIS_PDP_QCH_MCB", CMU2, 0x3048),
	PD_SAVE("QCH_CON_CSIS_PDP_QCH_PDP", CMU2, 0x304c),
	PD_SAVE("QCH_CON_CSIS_PDP_QCH_PDP_VOTF", CMU2, 0x3050),
	PD_SAVE("QCH_CON_CSIS_PDP_QCH_VOTF0", CMU2, 0x3054),
	PD_SAVE("QCH_CON_CSIS_PDP_QCH_VOTF1", CMU2, 0x3058),
	PD_SAVE("QCH_CON_LH_AST_MI_OTF0_BRPCSIS_QCH", CMU2, 0x305c),
	PD_SAVE("QCH_CON_LH_AST_MI_OTF1_BRPCSIS_QCH", CMU2, 0x3060),
	PD_SAVE("QCH_CON_LH_AST_SI_OTF0_CSISCSTAT_QCH", CMU2, 0x3064),
	PD_SAVE("QCH_CON_LH_AST_SI_OTF1_CSISCSTAT_QCH", CMU2, 0x3068),
	PD_SAVE("QCH_CON_LH_AST_SI_OTF2_CSISCSTAT_QCH", CMU2, 0x306c),
	PD_SAVE("QCH_CON_LH_AST_SI_OTF3_CSISCSTAT_QCH", CMU2, 0x3070),
	PD_SAVE("QCH_CON_LH_AST_SI_OTF_CSISBRP_QCH", CMU2, 0x3074),
	PD_SAVE("QCH_CON_LH_AXI_MI_LP_INT_P0OIS_CSIS_QCH", CMU2, 0x3078),
	PD_SAVE("QCH_CON_LH_AXI_SI_D0_CSIS_QCH", CMU2, 0x307c),
	PD_SAVE("QCH_CON_LH_AXI_SI_D1_CSIS_QCH", CMU2, 0x3080),
	PD_SAVE("QCH_CON_LH_AXI_SI_D2_CSIS_QCH", CMU2, 0x3084),
	PD_SAVE("QCH_CON_LH_AXI_SI_LP_INT_P0OIS_CSIS_QCH", CMU2, 0x3088),
	PD_SAVE("QCH_CON_LH_AXI_SI_LP_INT_P0P1_CSIS_QCH", CMU2, 0x308c),
	PD_SAVE("QCH_CON_OIS_MCU_TOP_QCH", CMU2, 0x3090),
	PD_SAVE("QCH_CON_PPMU_D0_QCH", CMU2, 0x3094),
	PD_SAVE("QCH_CON_PPMU_D1_QCH", CMU2, 0x3098),
	PD_SAVE("QCH_CON_PPMU_D2_QCH", CMU2, 0x309c),
	PD_SAVE("QCH_CON_QE_CSIS_WDMA0_QCH", CMU2, 0x30a0),
	PD_SAVE("QCH_CON_QE_CSIS_WDMA1_QCH", CMU2, 0x30a4),
	PD_SAVE("QCH_CON_QE_CSIS_WDMA2_QCH", CMU2, 0x30a8),
	PD_SAVE("QCH_CON_QE_CSIS_WDMA3_QCH", CMU2, 0x30ac),
	PD_SAVE("QCH_CON_QE_CSIS_WDMA4_QCH", CMU2, 0x30b0),
	PD_SAVE("QCH_CON_QE_PDP_D0_QCH", CMU2, 0x30b4),
	PD_SAVE("QCH_CON_RSTNSYNC_CLK_ALLCSIS_NOCD_QCH", CMU2, 0x30bc),
	PD_SAVE("QCH_CON_RSTNSYNC_CLK_ALLCSIS_NOCP_QCH", CMU2, 0x30c0),
	PD_SAVE("QCH_CON_RSTNSYNC_CLK_ALLCSIS_OIS_MCU_CPU_SW_RESET_QCH", CMU2, 0x30c4),
	PD_SAVE("QCH_CON_RSTNSYNC_CLK_ALLCSIS_OIS_MCU_QCH", CMU2, 0x30c8),
	PD_SAVE("QCH_CON_RSTNSYNC_SR_CLK_ALLCSIS_NOCD_QCH", CMU2, 0x30cc),
	PD_SAVE("QCH_CON_RSTNSYNC_SR_CLK_ALLCSIS_NOCP_QCH", CMU2, 0x30d0),
	PD_SAVE("QCH_CON_RSTNSYNC_SR_CLK_ALLCSIS_OIS_MCU_QCH", CMU2, 0x30d4),
	PD_SAVE("QCH_CON_SIU_G_PPMU_CSIS_QCH", CMU2, 0x30d8),
	PD_SAVE("QCH_CON_SLH_AST_SI_G_PPMU_CSIS_QCH", CMU2, 0x30dc),
	PD_SAVE("QCH_CON_SLH_AXI_MI_P_CSIS_QCH", CMU2, 0x30e0),
	PD_SAVE("QCH_CON_SLH_AXI_SI_LP_CSISPERIC2_QCH", CMU2, 0x30e4),
	PD_SAVE("QCH_CON_SYSMMU_D0_CSIS_QCH_S1", CMU2, 0x30e8),
	PD_SAVE("QCH_CON_SYSMMU_D0_CSIS_QCH_S2", CMU2, 0x30ec),
	PD_SAVE("QCH_CON_SYSMMU_D1_CSIS_QCH_S1", CMU2, 0x30f0),
	PD_SAVE("QCH_CON_SYSMMU_D1_CSIS_QCH_S2", CMU2, 0x30f4),
	PD_SAVE("QCH_CON_SYSMMU_D2_CSIS_QCH_S1", CMU2, 0x30f8),
	PD_SAVE("QCH_CON_SYSMMU_D2_CSIS_QCH_S2", CMU2, 0x30fc),
	PD_SAVE("QCH_CON_VGEN_LITE_D0_QCH", CMU2, 0x3100),
	PD_SAVE("QCH_CON_VGEN_LITE_D1_QCH", CMU2, 0x3104),
	PD_SAVE("ALLCSIS_CMU_ALLCSIS_CONTROLLER_OPTION", CMU2, 0x0800),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_CSIS_DCPHY", CMU, 0x1800),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_CSIS_NOCP", CMU, 0x1804),
	PD_SAVE("PLL_CON0_MUX_CLKALIVE_CSIS_NOC_USER", CMU, 0x0600),
	PD_SAVE("PLL_CON0_MUX_CLKALIVE_CSIS_RCO_USER", CMU, 0x0610),
	PD_SAVE("PLL_CON0_MUX_CLKCMU_CSIS_DCPHY_USER", CMU, 0x0620),
	PD_SAVE("PLL_CON0_MUX_CLKCMU_CSIS_NOC_USER", CMU, 0x0630),
	PD_SAVE("PLL_CON0_MUX_CLKCMU_CSIS_OIS_MCU_USER", CMU, 0x0640),
	PD_SAVE("QCH_CON_CSIS_CMU_CSIS_QCH", CMU, 0x302c),
	PD_SAVE("QCH_CON_D_TZPC_CSIS_QCH", CMU, 0x3030),
	PD_SAVE("QCH_CON_LH_AXI_MI_LP_INT_P0P1_CSIS_QCH", CMU, 0x3034),
	PD_SAVE("QCH_CON_MIPI_PHY_LINK_WRAP_QCH_CSIS0", CMU, 0x3038),
	PD_SAVE("QCH_CON_MIPI_PHY_LINK_WRAP_QCH_CSIS1", CMU, 0x303c),
	PD_SAVE("QCH_CON_MIPI_PHY_LINK_WRAP_QCH_CSIS2", CMU, 0x3040),
	PD_SAVE("QCH_CON_MIPI_PHY_LINK_WRAP_QCH_CSIS3", CMU, 0x3044),
	PD_SAVE("QCH_CON_MIPI_PHY_LINK_WRAP_QCH_CSIS4", CMU, 0x3048),
	PD_SAVE("QCH_CON_MIPI_PHY_LINK_WRAP_QCH_CSIS5", CMU, 0x304c),
	PD_SAVE("QCH_CON_MIPI_PHY_LINK_WRAP_QCH_CSIS6", CMU, 0x3050),
	PD_SAVE("QCH_CON_MIPI_PHY_LINK_WRAP_QCH_UFD", CMU, 0x3054),
	PD_SAVE("QCH_CON_SLH_AST_SI_OTF_CSISUFD_QCH", CMU, 0x3058),
	PD_SAVE("QCH_CON_SLH_AXI_MI_LP_UFDCSIS_QCH", CMU, 0x305c),
	PD_SAVE("QCH_CON_SYSREG_CSIS_QCH", CMU, 0x3060),
	PD_SAVE("CSIS_CMU_CSIS_CONTROLLER_OPTION", CMU, 0x0800),
	PD_SAVE("BUS_COMPONENT_DRCG_EN", SYSREG, 0x0104),
	PD_SAVE("BUS_COMPONENT_DRCG_EN_1", SYSREG, 0x0400),
	PD_SAVE("MEMCLK", SYSREG, 0x0108),
};

/* allcsis_off */
static const struct exynos_pd_seq exynos2200_allcsis_off_seq[] = {
	PD_SEQ(WRITE, "QCH_CON_OIS_MCU_TOP_QCH", CMU2, 0x3090, 0x7, 0x4),
	PD_SEQ(WRITE, "CSIS_CMU_CSIS_CONTROLLER_OPTION", CMU, 0x0800, BIT(24), 0x0),
	PD_SEQ(WRITE, "ALLCSIS_CMU_ALLCSIS_CONTROLLER_OPTION", CMU2, 0x0800, BIT(24), 0x0),
	PD_SEQ(WRITE, "ALLCSIS_CONFIGURATION", PMU, 0x2000, BIT(0), 0x0),
	PD_SEQ(WAIT, "ALLCSIS_STATUS", PMU, 0x2004, BIT(0), 0x0),
};

static const struct exynos_pd_pmucal exynos2200_nocl1c_pmucal =
	EXYNOS_PD_PMUCAL(exynos2200_nocl1c, 0x317c, 0x114);

static const struct exynos_pd_pmucal exynos2200_csis_pmucal =
	EXYNOS_PD_PMUCAL(exynos2200_csis, 0, 0);

static const struct exynos_pd_pmucal exynos2200_allcsis_pmucal = {
	.on = exynos2200_allcsis_on_seq,
	.num_on = ARRAY_SIZE(exynos2200_allcsis_on_seq),
	.cmu_init = exynos2200_allcsis_cmu_init_seq,
	.num_cmu_init = ARRAY_SIZE(exynos2200_allcsis_cmu_init_seq),
	.save = exynos2200_allcsis_save_seq,
	.num_save = ARRAY_SIZE(exynos2200_allcsis_save_seq),
	.off = exynos2200_allcsis_off_seq,
	.num_off = ARRAY_SIZE(exynos2200_allcsis_off_seq),
	.cmu_size = 0x3064,	/* CMU_CSIS, up to QCH_CON_SYSREG_CSIS_QCH */
	.sysreg_size = 0x404,	/* SYSREG_CSIS, up to BUS_COMPONENT_DRCG_EN_1 */
	.cmu2_size = 0x3108,	/* CMU_ALLCSIS, up to QCH_CON_VGEN_LITE_D1_QCH */
};

static int exynos2200_csis_power(struct exynos_pm_domain *pd, bool power_on)
{
	unsigned int val;
	int err;

	if (power_on) {
		err = regmap_read(pd->regmap, EXYNOS2200_PMU_NOCL1C_STATUS, &val);
		if (err)
			return err;
		if (!(val & BIT(0))) {
			dev_err(pd->dev, "NOCL1C (stock parent pd_nocl1c) is off (status %#x): not powering on\n",
				val);
			return -EIO;
		}
	}

	return exynos2200_pmucal_power(pd, power_on);
}

static const struct exynos_pm_domain_config exynos2200_nocl1c_cfg = {
	.local_pwr_cfg		= BIT(0),
	.smc_offset		= 0x0204,
	.use_parent_regmap	= true,
	.status_timeout_us	= 200000,
	.no_smc_at_probe	= true,
	.on_in_sleep		= true,
	.off_allowed		= &camera_off_allowed,
	.pmucal			= &exynos2200_nocl1c_pmucal,
	.power			= exynos2200_pmucal_power,
	.probe			= exynos2200_pmucal_probe,
};

static const struct exynos_pm_domain_config exynos2200_csis_cfg = {
	.local_pwr_cfg		= BIT(0),
	.use_parent_regmap	= true,
	.status_timeout_us	= 200000,
	.no_smc_at_probe	= true,
	.on_in_sleep		= true,
	.off_allowed		= &camera_off_allowed,
	.pmucal			= &exynos2200_csis_pmucal,
	.power			= exynos2200_csis_power,
	.probe			= exynos2200_pmucal_probe,
};

static const struct exynos_pm_domain_config exynos2200_allcsis_cfg = {
	.local_pwr_cfg		= BIT(0),
	.smc_offset		= 0x0204,
	.use_parent_regmap	= true,
	.status_timeout_us	= 200000,
	.no_smc_at_probe	= true,
	.on_in_sleep		= true,
	.s2mpu			= true,
	.s2mpu_instances	= 50,
	.off_allowed		= &camera_off_allowed,
	.pmucal			= &exynos2200_allcsis_pmucal,
	.power			= exynos2200_pmucal_power,
	.probe			= exynos2200_pmucal_probe,
};

/*
 * Exynos 2200 (s5e9925), the sensor hub block CHUB with its CPU held in
 * reset: CMU_CHUB (0x14800000), its serial blocks (USI_CHUB0-3,
 * SPI_I2C_CHUB0/1, I2C_CHUB, I3C_CHUB at 0x1495xxxx-0x149cxxxx), GPIO_CHUB
 * (0x149d0000) and SYSREG_CHUB (0x149e0000). The stock tree has no
 * power-domain node for it: the vendor nanohub driver switches it on
 * itself before it starts the hub. The motion and environment sensors are
 * on CHUB's own pads and serial blocks, not on CMGP (the hub firmware's
 * USI/I2C channel tables; device/r0s/tests/sensors-s1.sh), so an AP that
 * wants to talk to them with the hub stopped needs this domain.
 *
 * Every register and value is from the vendor kernel for this SoC
 * (GPL-2.0), drivers/soc/samsung/cal-if/s5e9925/pmucal/:
 *
 *  on:  flexpmu_cal_local_s5e9925.h chub_on (CHUB_CONFIGURATION,
 *       CHUB_STATUS), then the rest of pmucal_chub_s5e9925.h
 *       chub_reset_release_config: CHUB_OPTION bit 2 cleared (the block's
 *       reset, not the CPU's) and CHUB_OUT bit 11 set (as AUD_OUT bit 11:
 *       the pads' retention released). Never chub_reset_release
 *       (CHUB_CPU_CONFIGURATION 0x3840): the hub's CPU stays in reset.
 *       Then the access controller: the vendor nanohub driver's
 *       contexthub_set_baaw() (chub_bootup.c) calls
 *       exynos_smc(SMC_CMD_CONN_IF 0x82000710, EXYNOS_CHUB 2 << 32 |
 *       EXYNOS_SET_CONN_TZPC 0, 0, 0) right after
 *       chub_reset_release_config, before it touches the block (it is
 *       not the PREPARE_PD_ONOFF call of the other domains, and there is
 *       no S2MPU call: the hypervisor's CHUB entry is the hub's own bus
 *       master, which stays stopped). Then chub_cmu_init at the first
 *       power-on, else the restore of chub_save.
 *  off: chub_save (without its PMUCAL_READ entries), then
 *       pmucal_chub_s5e9925.h chub_reset_assert's CHUB_OPTION bit 2, then
 *       flexpmu chub_off. Refused unless chub_off_allowed is set.
 *
 * The domain is registered as off, so its first consumer (pinctrl_chub)
 * runs the whole power-on sequence; it is switched on at boot since the
 * sensors run on it (2026-12-05). exynos_pm_domains.chub_on_allowed=0 on
 * the command line refuses every power-on, so that the consumers defer
 * and nothing touches CHUB (the staged bring-up test sets it later). A
 * power-on is also refused while the CHUB/VTS
 * bus domain is off (PMU CHUBVTS_STATUS 0x2184, flexpmu chubvts_status)
 * or the hub's CPU runs (CHUB_CPU_STATUS 0x3844 bit 0): that hub owns the
 * buses. seq_stop_after (1: after the PMU, 2: after the SMC) and
 * trace_delay_ms apply as for G3D.
 */
static bool chub_on_allowed = true;
module_param(chub_on_allowed, bool, 0644);
MODULE_PARM_DESC(chub_on_allowed,
		 "Exynos 2200: let the CHUB (sensor hub) domain be switched on (default on; 0 keeps it off for bring-up)");

static bool chub_off_allowed;
module_param(chub_off_allowed, bool, 0644);
MODULE_PARM_DESC(chub_off_allowed,
		 "Exynos 2200: let the CHUB (sensor hub) domain be switched off (bring-up)");

#define EXYNOS2200_SMC_CMD_CONN_IF		0x82000710
#define EXYNOS2200_CONN_IF_CHUB			2ULL
#define EXYNOS2200_CONN_IF_SET_TZPC		0

#define EXYNOS2200_PMU_CHUBVTS_STATUS		0x2184
#define EXYNOS2200_PMU_CHUB_CPU_STATUS		0x3844

/* chub_on, then chub_reset_release_config's last two steps */
static const struct exynos_pd_seq exynos2200_chub_on_seq[] = {
	PD_SEQ(WRITE, "CHUB_CONFIGURATION", PMU, 0x1b00, BIT(0), 0x1),
	PD_SEQ(WAIT, "CHUB_STATUS", PMU, 0x1b04, BIT(0), 0x1),
	PD_SEQ(WRITE, "CHUB_OPTION", PMU, 0x1b0c, BIT(2), 0x0),
	PD_SEQ(WRITE, "CHUB_OUT", PMU, 0x1b20, BIT(11), BIT(11)),
};

/* chub_cmu_init */
static const struct exynos_pd_seq exynos2200_chub_cmu_init_seq[] = {
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CHUB_TIMER", CMU, 0x1000, 0x1f, 0x1),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_CHUB_NOC", CMU, 0x1004, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_CHUB_I2C", CMU, 0x1008, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_CHUB_SPI_I2C0", CMU, 0x100c, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_CHUB_SPI_I2C1", CMU, 0x1010, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_CHUB_SPI_MS_CTRL", CMU, 0x1014, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_CHUB_USI0", CMU, 0x1018, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_CHUB_USI1", CMU, 0x101c, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_CHUB_USI2", CMU, 0x1020, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_MUX_MUX_CLK_CHUB_USI3", CMU, 0x1024, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_CHUB_I2C", CMU, 0x1804, 0x1f, 0x1),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_CHUB_NOC", CMU, 0x1808, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_CHUB_SPI_I2C0", CMU, 0x180c, 0x1f, 0x1),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_CHUB_SPI_I2C1", CMU, 0x1810, 0x1f, 0x1),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_CHUB_SPI_MS_CTRL", CMU, 0x1814, 0x1f, 0x1),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_CHUB_USI0", CMU, 0x1818, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_CHUB_USI1", CMU, 0x181c, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_CHUB_USI2", CMU, 0x1820, 0x1f, 0x0),
	PD_SEQ(WRITE, "CLK_CON_DIV_DIV_CLK_CHUB_USI3", CMU, 0x1824, 0x1f, 0x0),
	PD_SEQ(WRITE, "PLL_CON0_MUX_CLKALIVE_CHUB_NOC_USER", CMU, 0x0600, BIT(4), 0x10),
	PD_SEQ(WRITE, "PLL_CON0_MUX_CLKALIVE_CHUB_PERI_USER", CMU, 0x0610, BIT(4), 0x10),
	PD_SEQ(WRITE, "PLL_CON0_MUX_CLKALIVE_CHUB_RCO_USER", CMU, 0x0620, BIT(4), 0x10),
	PD_SEQ(WRITE, "CHUB_CMU_CHUB_CONTROLLER_OPTION", CMU, 0x0800, 0xff000000, 0xf1000000),
	PD_SEQ(WRITE, "BUS_COMPONENT_DRCG_EN", SYSREG, 0x0104, U32_MAX, 0xffffffff),
	PD_SEQ(WRITE, "MEMCLK", SYSREG, 0x0108, BIT(0), 0x0),
};

/* chub_save, without the PMUCAL_READ entries */
static const struct exynos_pd_seq exynos2200_chub_save_seq[] = {
	PD_SAVE("CLK_CON_DIV_DIV_CLK_CHUB_I2C", CMU, 0x1804),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_CHUB_NOC", CMU, 0x1808),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_CHUB_SPI_I2C0", CMU, 0x180c),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_CHUB_SPI_I2C1", CMU, 0x1810),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_CHUB_SPI_MS_CTRL", CMU, 0x1814),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_CHUB_USI0", CMU, 0x1818),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_CHUB_USI1", CMU, 0x181c),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_CHUB_USI2", CMU, 0x1820),
	PD_SAVE("CLK_CON_DIV_DIV_CLK_CHUB_USI3", CMU, 0x1824),
	PD_SAVE("PLL_CON0_MUX_CLKALIVE_CHUB_NOC_USER", CMU, 0x0600),
	PD_SAVE("PLL_CON0_MUX_CLKALIVE_CHUB_PERI_USER", CMU, 0x0610),
	PD_SAVE("PLL_CON0_MUX_CLKALIVE_CHUB_RCO_USER", CMU, 0x0620),
	PD_SAVE("QCH_CON_MAILBOX_CHUB_ABOX_QCH", CMU, 0x3018),
	PD_SAVE("QCH_CON_APBIF_CHUB_COMBINE_WAKEUP_SRC_QCH", CMU, 0x302c),
	PD_SAVE("QCH_CON_APBIF_GPIO_CHUB_QCH", CMU, 0x3030),
	PD_SAVE("QCH_CON_CHUB_CMU_CHUB_QCH", CMU, 0x3048),
	PD_SAVE("QCH_CON_CM4_CHUB_QCH_CPU", CMU, 0x304c),
	PD_SAVE("QCH_CON_I2C_CHUB_QCH", CMU, 0x305c),
	PD_SAVE("QCH_CON_I3C_CHUB_QCH_P", CMU, 0x3060),
	PD_SAVE("QCH_CON_I3C_CHUB_QCH_S", CMU, 0x3064),
	PD_SAVE("QCH_CON_MAILBOX_CHUB_DNC_QCH", CMU, 0x306c),
	PD_SAVE("QCH_CON_PWM_CHUB_QCH", CMU, 0x3070),
	PD_SAVE("QCH_CON_LH_AXI_MI_IP_VC2CHUB_QCH", CMU, 0x3078),
	PD_SAVE("QCH_CON_LH_AXI_SI_ID_CHUB2VC_QCH", CMU, 0x3080),
	PD_SAVE("QCH_CON_SPI_I2C_CHUB0_QCH", CMU, 0x3084),
	PD_SAVE("QCH_CON_SPI_I2C_CHUB1_QCH", CMU, 0x3088),
	PD_SAVE("QCH_CON_SPI_MULTI_SLV_Q_CTRL_CHUB_QCH", CMU, 0x308c),
	PD_SAVE("QCH_CON_SYSREG_CHUB_QCH", CMU, 0x3094),
	PD_SAVE("QCH_CON_SYSREG_COMBINE_CHUB2APM_QCH", CMU, 0x3098),
	PD_SAVE("QCH_CON_SYSREG_COMBINE_CHUB2AP_QCH", CMU, 0x309c),
	PD_SAVE("QCH_CON_TIMER_CHUB_QCH", CMU, 0x30a0),
	PD_SAVE("QCH_CON_USI_CHUB0_QCH", CMU, 0x30a4),
	PD_SAVE("QCH_CON_USI_CHUB1_QCH", CMU, 0x30a8),
	PD_SAVE("QCH_CON_USI_CHUB2_QCH", CMU, 0x30ac),
	PD_SAVE("QCH_CON_USI_CHUB3_QCH", CMU, 0x30b0),
	PD_SAVE("QCH_CON_WDT_CHUB_QCH", CMU, 0x30b4),
	PD_SAVE("CHUB_CMU_CHUB_CONTROLLER_OPTION", CMU, 0x0800),
	PD_SAVE("BUS_COMPONENT_DRCG_EN", SYSREG, 0x0104),
	PD_SAVE("MEMCLK", SYSREG, 0x0108),
};

/*
 * chub_off with chub_reset_assert's CHUB_OPTION bit 2 before the PMU
 * steps (the CMU is written while the block is still out of reset)
 */
static const struct exynos_pd_seq exynos2200_chub_off_seq[] = {
	PD_SEQ(WRITE, "CHUB_CMU_CHUB_CONTROLLER_OPTION", CMU, 0x0800, BIT(24), 0x0),
	PD_SEQ(WRITE, "CHUB_OPTION", PMU, 0x1b0c, BIT(2), BIT(2)),
	PD_SEQ(WRITE, "CHUB_CONFIGURATION", PMU, 0x1b00, BIT(0), 0x0),
	PD_SEQ(WAIT, "CHUB_STATUS", PMU, 0x1b04, BIT(0), 0x0),
};

/* Highest offsets used: CMU_CHUB 0x30b4, SYSREG_CHUB 0x108 */
static const struct exynos_pd_pmucal exynos2200_chub_pmucal =
	EXYNOS_PD_PMUCAL(exynos2200_chub, 0x30b8, 0x10c);

static int exynos2200_chub_power(struct exynos_pm_domain *pd, bool power_on)
{
	const struct exynos_pd_pmucal *p = pd->cfg->pmucal;
	struct arm_smccc_res res;
	unsigned int bus, cpu;
	int err;

	if (!power_on) {
		if (!chub_off_allowed) {
			dev_info(pd->dev, "power-off refused: chub_off_allowed is not set\n");
			return -EBUSY;
		}

		exynos2200_pmucal_save(pd);

		err = exynos_pd_run_ops(pd, "off", p->off, p->num_off);
		if (err)
			return err;

		dev_info(pd->dev, "power off\n");
		return 0;
	}

	if (!chub_on_allowed) {
		dev_info(pd->dev, "power-on refused: chub_on_allowed is not set\n");
		return -EAGAIN;
	}

	/* The PMU is always reachable */
	err = regmap_read(pd->regmap, EXYNOS2200_PMU_CHUBVTS_STATUS, &bus);
	if (!err)
		err = regmap_read(pd->regmap, EXYNOS2200_PMU_CHUB_CPU_STATUS,
				  &cpu);
	if (err)
		return err;

	dev_info(pd->dev, "CHUBVTS_STATUS %#x, CHUB_CPU_STATUS %#x\n", bus, cpu);
	if (!(bus & BIT(0))) {
		dev_err(pd->dev, "power-on refused: the CHUB/VTS bus domain is off\n");
		return -ENODEV;
	}
	if (cpu & BIT(0)) {
		dev_err(pd->dev, "power-on refused: the hub's CPU runs and owns the buses\n");
		return -EBUSY;
	}

	err = exynos_pd_run_ops(pd, "on", p->on, p->num_on);
	if (err)
		return err;

	if (seq_stop_after == 1) {
		dev_info(pd->dev, "stopping after the PMU as asked\n");
		return -ECANCELED;
	}

	dev_info(pd->dev, "setting the access controller (SMC %#x, %#llx, 0, 0)\n",
		 EXYNOS2200_SMC_CMD_CONN_IF,
		 EXYNOS2200_CONN_IF_CHUB << 32 | EXYNOS2200_CONN_IF_SET_TZPC);
	exynos_pd_trace();
	arm_smccc_smc(EXYNOS2200_SMC_CMD_CONN_IF,
		      EXYNOS2200_CONN_IF_CHUB << 32 | EXYNOS2200_CONN_IF_SET_TZPC,
		      0, 0, 0, 0, 0, 0, &res);
	dev_info(pd->dev, "SMC returned %#lx\n", res.a0);
	if (res.a0) {
		/*
		 * The block's registers must not be touched without it; the
		 * domain is left on (the PMU's side is harmless) and refused.
		 */
		dev_err(pd->dev, "access controller SMC failed: %#lx; refused\n",
			res.a0);
		return -EIO;
	}

	if (seq_stop_after == 2) {
		dev_info(pd->dev, "stopping after the SMC as asked\n");
		return -ECANCELED;
	}

	if (pd->first_on) {
		err = exynos_pd_run_ops(pd, "cmu_init", p->cmu_init,
					p->num_cmu_init);
		if (err)
			return err;
		pd->first_on = false;
	} else {
		err = exynos2200_pmucal_restore(pd);
		if (err)
			return err;
	}

	dev_info(pd->dev, "power on\n");
	return 0;
}

/* Mappings only, as exynos2200_pmucal_probe(), with no access controller */
static int exynos2200_chub_probe(struct exynos_pm_domain *pd)
{
	const struct exynos_pd_pmucal *p = pd->cfg->pmucal;
	struct device *dev = pd->dev;
	int ret;

	pd->seq_regmap[EXYNOS_PD_SEQ_PMU] = pd->regmap;

	ret = exynos2200_g3d_syscon(pd, EXYNOS_PD_SEQ_CMU, "samsung,cmu-syscon",
				    p->cmu_size);
	if (ret)
		return ret;

	ret = exynos2200_g3d_syscon(pd, EXYNOS_PD_SEQ_SYSREG, "samsung,sysreg",
				    p->sysreg_size);
	if (ret)
		return ret;

	pd->save_buf = devm_kcalloc(dev, p->num_save, sizeof(*pd->save_buf),
				    GFP_KERNEL);
	if (!pd->save_buf)
		return -ENOMEM;

	return 0;
}

static const struct exynos_pm_domain_config exynos2200_chub_cfg = {
	.local_pwr_cfg		= BIT(0),
	.use_parent_regmap	= true,
	.status_timeout_us	= 200000,
	.no_smc_at_probe	= true,
	.on_in_sleep		= true,
	.init_off		= true,
	.pmucal			= &exynos2200_chub_pmucal,
	.power			= exynos2200_chub_power,
	.probe			= exynos2200_chub_probe,
};

static const struct of_device_id exynos_pm_domain_of_match[] = {
	{
		.compatible = "google,gs101-pd",
		.data = &gs101_cfg,
	}, {
		.compatible = "samsung,exynos2200-hsi1-pd",
		.data = &exynos2200_hsi1_cfg,
	}, {
		.compatible = "samsung,exynos2200-g3d-pd",
		.data = &exynos2200_g3d_cfg,
	}, {
		.compatible = "samsung,exynos2200-aud-pd",
		.data = &exynos2200_aud_cfg,
	}, {
		.compatible = "samsung,exynos2200-vts-pd",
		.data = &exynos2200_vts_cfg,
	}, {
		.compatible = "samsung,exynos2200-nocl1c-pd",
		.data = &exynos2200_nocl1c_cfg,
	}, {
		.compatible = "samsung,exynos2200-csis-pd",
		.data = &exynos2200_csis_cfg,
	}, {
		.compatible = "samsung,exynos2200-allcsis-pd",
		.data = &exynos2200_allcsis_cfg,
	}, {
		.compatible = "samsung,exynos2200-chub-pd",
		.data = &exynos2200_chub_cfg,
	}, {
		.compatible = "samsung,exynos4210-pd",
		.data = &exynos4210_cfg,
	}, {
		.compatible = "samsung,exynos5433-pd",
		.data = &exynos5433_cfg,
	},
	{ },
};

static const char *exynos_get_domain_name(struct device *dev,
					  struct device_node *node)
{
	const char *name;

	if (of_property_read_string(node, "label", &name) < 0)
		name = kbasename(node->full_name);
	return devm_kstrdup_const(dev, name, GFP_KERNEL);
}

static int exynos_pd_get_access_controller(struct exynos_pm_domain *pd)
{
	struct device_node *ac_np;
	struct resource ac_res;
	int ret;

	ac_np = of_parse_phandle(pd->dev->of_node, "samsung,dtzpc", 0);
	if (!ac_np)
		return 0;

	ret = of_address_to_resource(ac_np, 0, &ac_res);
	of_node_put(ac_np);
	if (ret)
		return dev_err_probe(pd->dev, ret,
				     "failed to get access controller\n");

	pd->ac_pa = ac_res.start;

	if (pd->cfg->no_smc_at_probe)
		return 0;

	/*
	 * For some domains, TZ save/restore might not be implemented. If that
	 * is the case, simply mark it as always on, as otherwise a power cycle
	 * will lead to lost TZ configuration, making it impossible to access
	 * registers from Linux afterwards.
	 */
	if (exynos_pd_access_controller_power(pd, false) == -ENOENT) {
		pd->ac_pa = 0;
		pd->pd.flags |= GENPD_FLAG_ALWAYS_ON;
	}

	return 0;
}

static int exynos_pd_probe(struct platform_device *pdev)
{
	const struct exynos_pm_domain_config *pm_domain_cfg;
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct of_phandle_args child, parent;
	struct exynos_pm_domain *pd;
	struct resource *res;
	unsigned int val;
	int on, ret;

	pm_domain_cfg = of_device_get_match_data(dev);
	pd = devm_kzalloc(dev, sizeof(*pd), GFP_KERNEL);
	if (!pd)
		return -ENOMEM;

	pd->dev = dev;

	pd->pd.name = exynos_get_domain_name(dev, np);
	if (!pd->pd.name)
		return -ENOMEM;

	/*
	 * The resource typically points into the address space of the PMU and
	 * we have to consider two cases:
	 *   1) some implementations require a custom regmap (from PMU parent)
	 *   2) this driver might map the same addresses as the PMU driver
	 * Therefore, avoid using devm_platform_get_and_ioremap_resource() and
	 * instead use platform_get_resource() here, and below for case 1) use
	 * syscon_node_to_regmap() while for case 2) use devm_ioremap() to avoid
	 * conflicts due to address space overlap.
	 */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return dev_err_probe(dev, -ENXIO, "missing IO resources\n");

	if (pm_domain_cfg->use_parent_regmap) {
		const struct resource *pres;

		pres = platform_get_resource(to_platform_device(dev->parent),
					     IORESOURCE_MEM, 0);
		if (!pres)
			return dev_err_probe(dev, -ENXIO,
					     "missing parent IO resources\n");

		pd->regmap = syscon_node_to_regmap(dev->parent->of_node);
		if (IS_ERR(pd->regmap))
			return dev_err_probe(dev, PTR_ERR(pd->regmap),
					     "failed to acquire PMU regmap\n");

		pd->configuration_reg = res->start - pres->start;
		pd->seq_pa[EXYNOS_PD_SEQ_PMU] = pres->start;
		pd->status_reg = res->start - pres->start;
	} else {
		void __iomem *base;

		const struct regmap_config reg_config = {
			.reg_bits = 32,
			.val_bits = 32,
			.reg_stride = 4,
			.use_relaxed_mmio = true,
			.max_register = (resource_size(res)
					 - reg_config.reg_stride),
		};

		base = devm_ioremap(dev, res->start, resource_size(res));
		if (!base)
			return dev_err_probe(dev, -ENOMEM,
					     "failed to ioremap PMU regs\n");

		pd->regmap = devm_regmap_init_mmio(dev, base, &reg_config);
		if (IS_ERR(pd->regmap))
			return dev_err_probe(dev, PTR_ERR(base),
					     "failed to init regmap\n");
	}

	pd->pd.power_off = exynos_pd_power_off;
	pd->pd.power_on = exynos_pd_power_on;
	pd->cfg = pm_domain_cfg;

	/* Mappings only: the block may be off and is not touched here */
	if (pd->cfg->on_seq) {
		pd->seq_regmap[EXYNOS_PD_SEQ_CMU] =
			syscon_regmap_lookup_by_phandle(np, "samsung,cmu-syscon");
		if (IS_ERR(pd->seq_regmap[EXYNOS_PD_SEQ_CMU]))
			return dev_err_probe(dev,
					     PTR_ERR(pd->seq_regmap[EXYNOS_PD_SEQ_CMU]),
					     "failed to get the block's CMU\n");

		pd->seq_regmap[EXYNOS_PD_SEQ_SYSREG] =
			syscon_regmap_lookup_by_phandle(np, "samsung,sysreg");
		if (IS_ERR(pd->seq_regmap[EXYNOS_PD_SEQ_SYSREG]))
			return dev_err_probe(dev,
					     PTR_ERR(pd->seq_regmap[EXYNOS_PD_SEQ_SYSREG]),
					     "failed to get the block's system registers\n");

		if (!of_property_present(np, "samsung,dtzpc"))
			return dev_err_probe(dev, -EINVAL,
					     "missing samsung,dtzpc\n");
	}
	if (pd->cfg->probe) {
		ret = pd->cfg->probe(pd);
		if (ret)
			return ret;
	}
	pd->configuration_reg += 0;
	pd->status_reg += 4;

	ret = exynos_pd_get_access_controller(pd);
	if (ret)
		return ret;

	/* get the domain power supply if required */
	pd->supply = devm_regulator_get_optional(dev, "domain");
	if (IS_ERR(pd->supply)) {
		if (PTR_ERR(pd->supply) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(pd->supply),
					     "failed to get domain supply\n");

		pd->supply = NULL;
	}

	/*
	 * Some Samsung platforms with bootloaders turning on the splash-screen
	 * and handing it over to the kernel, requires the power-domains to be
	 * reset during boot.
	 */
	if (IS_ENABLED(CONFIG_ARM) &&
	    of_device_is_compatible(np, "samsung,exynos4210-pd"))
		exynos_pd_power_off(&pd->pd);

	ret = regmap_read(pd->regmap, pd->status_reg, &val);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read status\n");

	on = val & pd->cfg->local_pwr_cfg;
	pd->first_on = !on;
	if (pd->cfg->power)
		dev_info(dev, "%s at probe (status %#x)\n", on ? "on" : "off",
			 val);
	if (pd->cfg->init_off) {
		on = 0;
		pd->first_on = true;
	}

	if (pd->cfg->s2mpu && s2mpu_pd_bitmap == EXYNOS_HVC_UNK) {
		struct arm_smccc_res res;

		arm_smccc_hvc(EXYNOS_HVC_GET_S2MPU_PD_BITMAP, 0, 0, 0, 0, 0, 0,
			      0, &res);
		s2mpu_pd_bitmap = res.a0;
		dev_info(dev, "S2MPU: domains with one %#lx\n", s2mpu_pd_bitmap);
	}

	pm_genpd_init(&pd->pd, NULL, !on);
	ret = of_genpd_add_provider_simple(np, &pd->pd);
	if (ret == 0)
		exynos_pd_s2mpu_faults_init(pd);

	if (ret == 0 && of_parse_phandle_with_args(np, "power-domains",
				      "#power-domain-cells", 0, &parent) == 0) {
		child.np = np;
		child.args_count = 0;

		if (of_genpd_add_subdomain(&parent, &child))
			pr_warn("%pOF failed to add subdomain: %pOF\n",
				parent.np, child.np);
		else
			pr_info("%pOF has as child subdomain: %pOF.\n",
				parent.np, child.np);
	}

	pm_runtime_enable(dev);
	return ret;
}

static struct platform_driver exynos_pd_driver = {
	.probe	= exynos_pd_probe,
	.driver	= {
		.name		= "exynos-pd",
		.of_match_table	= exynos_pm_domain_of_match,
		.suppress_bind_attrs = true,
	}
};

static __init int exynos4_pm_init_power_domain(void)
{
	int ret;

	ret = platform_driver_register(&exynos_pd_driver);
	if (!ret)
		register_pm_notifier(&exynos_pd_pm_nb);
	return ret;
}
core_initcall(exynos4_pm_init_power_domain);
