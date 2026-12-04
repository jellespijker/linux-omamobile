// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 2200 CPU power-down handshake with the EL3 firmware
 *
 * On this SoC the PSCI CPU_SUSPEND power-down state (power_state 0x10000,
 * the same value as stock's arm,psci-suspend-param) only works once the
 * kernel does what the vendor kernel's CPUPM driver does around it. Without
 * it the firmware returns at once and cpuidle counts every attempt as
 * "rejected" (tens of millions per core on r0s).
 *
 * Sources, all from the vendor kernel for this SoC (s5e9925, GPL-2.0) and
 * the stock device tree of SM-S901B firmware S901BXXSIFYI3:
 *
 * - drivers/soc/samsung/exynos-cpupm.c: notify_cpupm_init_to_el3() writes
 *   0xBABECAFE to the address in the exynos-cpupm node's
 *   cpu-state-spare-addr (stock DT: <0xbffff054>, inside the el3mon
 *   reserved region at 0xbff80000). Its comment: "The power off sequence
 *   is executed after CPU_STATE_SPARE is filled."
 * - exynos-cpupm.c: exynos_cpupm_enter()/exit(), called from the cpuidle
 *   vendor hooks for every state but C1, run cal_cpu_disable(cpu) before
 *   the PSCI call and cal_cpu_enable(cpu) after it.
 * - cal-if/pmucal/pmucal_cpu.c: pmucal_cpu_disable() writes the power-mode
 *   hint cpu_inform_c2 and runs the core's "off" sequence;
 *   pmucal_cpu_enable() clears the hint and runs the (empty) "on" sequence.
 * - cal-if/pmucal/pmucal_powermode.c: the hint goes to the core's
 *   CPU_INFORM register.
 * - cal-if/s5e9925/pmucal/flexpmu_cal_cpu_s5e9925.h: pmucal_cpuinform_list
 *   (CPU_INFORM of core n at PMU 0x15860000 + 0x860 + 4 * n) and coreNN_off
 *   (two PMUCAL_CLEAR_PEND of GRP1_INTR_BID at PMU_INTR_GEN 0x15870000:
 *   pending at 0x108, clear at 0x10c, bits n and n + 8).
 * - cal-if/s5e9925/pmucal/flexpmu_cal_define_s5e9925.h: CPU_INFORM_C2 = 1;
 *   cal-if/s5e9925/cal_data.c: cpu_inform_c2 = CPU_INFORM_C2.
 * - cal-if/pmucal/pmucal_rae.c: pmucal_clr_pend() writes
 *   (pending & cond_mask) & mask to the clear register.
 * - exynos-cpupm.c: cpuhp_cpupm_offline() runs cal_cpu_disable() before a
 *   core goes offline, cpuhp_cpupm_online() cal_cpu_enable() when it comes
 *   back, and the probe runs cal_cpu_enable() on every online core.
 *
 * Core n is the PMUCAL index (CPU_CORE00..CPU_CORE20), which on this SoC is
 * MPIDR Aff1 (reg 0x000..0x700 in the cpus node). Cluster power-down
 * (CPU_INFORM_CPD) and the system modes (SICD, SLEEP) are not handled.
 *
 * The magic word cannot be taken back, so the module cannot be unloaded.
 */

#include <linux/bits.h>
#include <linux/cpu.h>
#include <linux/cpu_pm.h>
#include <linux/cpuhotplug.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/smp.h>
#include <linux/spinlock.h>

#include <asm/cputype.h>

/* flexpmu_cal_cpu_s5e9925.h: PMUCAL_CPU_INFORM(n, 0x15860000, 0x860 + 4n) */
#define CPU_INFORM(core)		(0x860 + 4 * (core))
#define CPU_INFORM_SIZE			0x20
/* flexpmu_cal_define_s5e9925.h */
#define CPU_INFORM_C1			0
#define CPU_INFORM_C2			1

/* flexpmu_cal_cpu_s5e9925.h, coreNN_off: GRP1_INTR_BID_CLEAR */
#define GRP1_INTR_BID_PEND		0x108
#define GRP1_INTR_BID_CLEAR		0x10c

/* exynos-cpupm.c, notify_cpupm_init_to_el3() */
#define CPU_STATE_SPARE_MAGIC		0xbabecafe

#define NR_CORES			8

static bool enable = true;
module_param(enable, bool, 0444);
MODULE_PARM_DESC(enable, "Arm the firmware's CPU power-down (C2) handshake (default: on)");

struct exynos2200_cpupm {
	void __iomem *inform;		/* PMU + 0x860 */
	void __iomem *intr_gen;		/* PMU_INTR_GEN */
	enum cpuhp_state hp_state;
	struct notifier_block pm_nb;
};

static struct exynos2200_cpupm *cpupm;
static DEFINE_RAW_SPINLOCK(cpupm_lock);	/* pmucal_cpu_lock in cal-if.c */
static DEFINE_PER_CPU(int, cpupm_core) = -1;
static DEFINE_PER_CPU(bool, cpupm_dying);

/* pmucal_clr_pend(): write back the pending bits under the mask */
static void cpupm_clear_pend(u32 bit)
{
	u32 pend = readl_relaxed(cpupm->intr_gen + GRP1_INTR_BID_PEND) & bit;

	writel_relaxed(pend, cpupm->intr_gen + GRP1_INTR_BID_CLEAR);
}

/* pmucal_cpu_disable(): hint C2, then coreNN_off */
static void cpupm_core_disable(int core)
{
	raw_spin_lock(&cpupm_lock);
	writel_relaxed(CPU_INFORM_C2, cpupm->inform + 4 * core);
	cpupm_clear_pend(BIT(core));
	cpupm_clear_pend(BIT(core + 8));
	raw_spin_unlock(&cpupm_lock);
}

/* pmucal_cpu_enable(): clear the hint; coreNN_on is empty */
static void cpupm_core_enable(int core)
{
	raw_spin_lock(&cpupm_lock);
	writel_relaxed(CPU_INFORM_C1, cpupm->inform + 4 * core);
	raw_spin_unlock(&cpupm_lock);
}

static int cpupm_notify(struct notifier_block *nb, unsigned long action,
			void *data)
{
	int core = this_cpu_read(cpupm_core);

	if (core < 0)
		return NOTIFY_DONE;

	/*
	 * A core on its way offline keeps the C2 hint for PSCI CPU_OFF,
	 * as cpuhp_cpupm_offline() leaves it.
	 */
	if (this_cpu_read(cpupm_dying))
		return NOTIFY_OK;

	switch (action) {
	case CPU_PM_ENTER:
		cpupm_core_disable(core);
		break;
	case CPU_PM_ENTER_FAILED:
	case CPU_PM_EXIT:
		cpupm_core_enable(core);
		break;
	}

	return NOTIFY_OK;
}

/* Runs on the CPU coming online (CPUHP_AP_ONLINE_DYN is an AP state) */
static int cpupm_cpu_online(unsigned int cpu)
{
	int core = MPIDR_AFFINITY_LEVEL(read_cpuid_mpidr(), 1);

	if (core >= NR_CORES) {
		pr_warn("exynos2200-cpupm: cpu%u: no PMU core for MPIDR %#llx\n",
			cpu, read_cpuid_mpidr());
		return 0;
	}

	cpupm_core_enable(core);
	this_cpu_write(cpupm_dying, false);
	this_cpu_write(cpupm_core, core);

	return 0;
}

/* Runs on the CPU going offline */
static int cpupm_cpu_offline(unsigned int cpu)
{
	int core = this_cpu_read(cpupm_core);

	if (core < 0)
		return 0;

	this_cpu_write(cpupm_dying, true);
	cpupm_core_disable(core);

	return 0;
}

static int exynos2200_cpupm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *pmu_np;
	struct resource pmu_res;
	void __iomem *spare;
	u32 spare_addr, old;
	int ret;

	if (!enable) {
		dev_info(dev, "disabled by module parameter, firmware not armed\n");
		return -ENODEV;
	}

	cpupm = devm_kzalloc(dev, sizeof(*cpupm), GFP_KERNEL);
	if (!cpupm)
		return -ENOMEM;

	cpupm->intr_gen = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(cpupm->intr_gen))
		return PTR_ERR(cpupm->intr_gen);

	/* The PMU is claimed by exynos-pmu: map only CPU_INFORM0..7 */
	pmu_np = of_parse_phandle(dev->of_node, "samsung,pmu-syscon", 0);
	if (!pmu_np)
		return dev_err_probe(dev, -ENODEV, "no samsung,pmu-syscon\n");
	ret = of_address_to_resource(pmu_np, 0, &pmu_res);
	of_node_put(pmu_np);
	if (ret)
		return dev_err_probe(dev, ret, "no PMU address\n");
	cpupm->inform = devm_ioremap(dev, pmu_res.start + CPU_INFORM(0),
				     CPU_INFORM_SIZE);
	if (!cpupm->inform)
		return -ENOMEM;

	ret = of_property_read_u32(dev->of_node, "samsung,cpu-state-spare-addr",
				   &spare_addr);
	if (ret)
		return dev_err_probe(dev, ret, "no samsung,cpu-state-spare-addr\n");

	/* exynos_cpupm_probe(): "set PMU to power on" for every online core */
	ret = cpuhp_setup_state(CPUHP_AP_ONLINE_DYN, "soc/exynos2200-cpupm:online",
				cpupm_cpu_online, cpupm_cpu_offline);
	if (ret < 0)
		return dev_err_probe(dev, ret, "cpuhp setup failed\n");
	cpupm->hp_state = ret;

	cpupm->pm_nb.notifier_call = cpupm_notify;
	ret = cpu_pm_register_notifier(&cpupm->pm_nb);
	if (ret) {
		cpuhp_remove_state(cpupm->hp_state);
		return dev_err_probe(dev, ret, "cpu_pm notifier failed\n");
	}

	/*
	 * notify_cpupm_init_to_el3(): an ioremap of the word; the board
	 * reserves its region with no-map. Kick every idle core first, so
	 * none is in the firmware from before the notifier was in place.
	 */
	spare = ioremap(spare_addr, sizeof(u32));
	if (!spare) {
		cpu_pm_unregister_notifier(&cpupm->pm_nb);
		cpuhp_remove_state(cpupm->hp_state);
		return dev_err_probe(dev, -ENOMEM, "cannot map %#x\n", spare_addr);
	}
	wake_up_all_idle_cpus();
	old = readl_relaxed(spare);
	writel(CPU_STATE_SPARE_MAGIC, spare);
	iounmap(spare);
	wake_up_all_idle_cpus();

	dev_info(dev, "firmware armed for C2: CPU_STATE_SPARE %#x was %#010x, now %#x\n",
		 spare_addr, old, CPU_STATE_SPARE_MAGIC);

	return 0;
}

static const struct of_device_id exynos2200_cpupm_of_match[] = {
	{ .compatible = "samsung,exynos2200-cpupm" },
	{ }
};
MODULE_DEVICE_TABLE(of, exynos2200_cpupm_of_match);

static struct platform_driver exynos2200_cpupm_driver = {
	.probe = exynos2200_cpupm_probe,
	.driver = {
		.name = "exynos2200-cpupm",
		.of_match_table = exynos2200_cpupm_of_match,
		.suppress_bind_attrs = true,
	},
};

/* No module_exit(): the firmware stays armed, so the module stays loaded */
static int __init exynos2200_cpupm_init(void)
{
	return platform_driver_register(&exynos2200_cpupm_driver);
}
module_init(exynos2200_cpupm_init);

MODULE_DESCRIPTION("Exynos 2200 CPU power-down handshake with the EL3 firmware");
MODULE_LICENSE("GPL");
