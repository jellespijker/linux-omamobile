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

/* Read once, as the vendor kernel does at boot */
static unsigned long s2mpu_pd_bitmap = EXYNOS_HVC_UNK;

/* Which block a register of a sequence is in */
enum exynos_pd_seq_block {
	EXYNOS_PD_SEQ_CMU,
	EXYNOS_PD_SEQ_SYSREG,
	EXYNOS_PD_SEQ_NUM_BLOCKS,
};

struct exynos_pd_seq {
	enum exynos_pd_seq_block block;
	u32 reg;
	u32 mask;
	u32 val;
};

struct exynos_pm_domain_config {
	/* Value for LOCAL_PWR_CFG and STATUS fields for each domain */
	u32 local_pwr_cfg;
	u32 smc_offset;
	bool use_parent_regmap;
	/* How long to wait for the status, zero for the 1 ms default */
	unsigned int status_timeout_us;
	/* No test call into the firmware at probe: the domain may be off */
	bool no_smc_at_probe;
	/* The block's bus masters are behind an S2MPU the hypervisor owns */
	bool s2mpu;
	/* How many S2MPU instances the hypervisor has, for fault reporting */
	unsigned int s2mpu_instances;
	/* Registers of the block to set after power-on and before power-off */
	const struct exynos_pd_seq *on_seq;
	unsigned int num_on_seq;
	const struct exynos_pd_seq *off_seq;
	unsigned int num_off_seq;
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
};

static int exynos_pd_access_controller_power_id(struct exynos_pm_domain *pd,
						bool power_on,
						unsigned long *id)
{
	struct arm_smccc_res res;

	if (!pd->ac_pa || !pd->cfg->smc_offset)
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

	if (!s2mpu_faults || !ninst || info)
		return;

	n = of_property_count_u32_elems(np, "samsung,s2mpu-instances");
	if (n <= 0)
		return;

	info = kcalloc(ninst, sizeof(*info), GFP_KERNEL);
	if (!info)
		return;

	arm_smccc_hvc(EXYNOS_HVC_INIT_S2MPUFD, virt_to_phys(info), ninst,
		      sizeof(*info), 0, 0, 0, 0, &res);
	if (res.a0) {
		dev_warn(dev, "S2MPU fault reporting refused by the hypervisor: %#lx\n",
			 res.a0);
		kfree(info);
		info = NULL;
		return;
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
	.s2mpu			= true,
	.s2mpu_instances	= 50,
	.on_seq			= exynos2200_hsi1_on_seq,
	.num_on_seq		= ARRAY_SIZE(exynos2200_hsi1_on_seq),
	.off_seq		= exynos2200_hsi1_off_seq,
	.num_off_seq		= ARRAY_SIZE(exynos2200_hsi1_off_seq),
};

static const struct of_device_id exynos_pm_domain_of_match[] = {
	{
		.compatible = "google,gs101-pd",
		.data = &gs101_cfg,
	}, {
		.compatible = "samsung,exynos2200-hsi1-pd",
		.data = &exynos2200_hsi1_cfg,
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
	return platform_driver_register(&exynos_pd_driver);
}
core_initcall(exynos4_pm_init_power_domain);
