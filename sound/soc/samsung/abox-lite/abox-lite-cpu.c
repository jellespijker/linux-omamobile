// SPDX-License-Identifier: GPL-2.0-only
/*
 * ABOX lite: park the ABOX DSP cores in a WFI loop (experiment, opt-in).
 *
 * Why: on our kernel RDMA0's first read never leaves the ABOX (A2 runs
 * 2057-2131: STATUS_ADD holds the right address, the AUD SysMMU sees no
 * request even with an empty table and faults on). The remaining
 * explanation is that the ABOX DMA masters reach DRAM through the CA32
 * cluster (its ACP and L2: SYSREG_AUD 0x404 AINACT, CMU_AUD CCLK_ACP /
 * ACLK_ACP / C2A gates), which is unpowered while the cores are off. The
 * vendor never runs a DMA with the cores off: even its AP-only errata
 * playback runs in abox_disable() before the DSP is suspended (abox.c:
 * abox_early_cleanup() before abox_cpu_pm_ipc(), :3448-3451).
 *
 * A2 confirmed it: with core 0 parked RDMA0 runs at 48 kHz; so this is
 * part of every enable (cpu_park=1, cpu_stop_after=2 by default).
 *
 * What it does, with cpu_park=1, at the end of the enable sequence, where
 * abox.c abox_enable() powers the cores (after abox_request_dram_on(),
 * :3419-3424), staged with cpu_stop_after:
 *  1  write a parking loop over the reset vectors at SRAM offset 0 and read
 *     it back. The CA32 cores boot from DSP address 0 in A32 state: the
 *     stock calliope_sram.bin, which abox_core.c abox_core_download_firmware()
 *     places at SRAM offset 0 (stock DT abox-firmware-sram0 samsung,offset
 *     0), starts with eight A32 "ldr pc, [pc, #0x1c]" (0xe59ff01c) vector
 *     entries, and abox.c abox_addr_to_phys() maps DSP addresses below
 *     IOVA_DRAM_FIRMWARE to sram_phys + addr. Words: 0x00 wfi (0xe320f003),
 *     0x04 b 0x00 (0xeafffffd), 0x08-0x1c b . (0xeafffffe).
 *  2  power core 0: PMU 0x36c0 bit 0 (stock abox-core@18c55000
 *     samsung,pmu_power = <0x36c0 1>), the write abox_core.c
 *     abox_core_power() makes with exynos_pmu_update(). The cores have no
 *     samsung,pmu_enable, so abox_cpu_enable(true) writes nothing
 *     (abox.c:2602-2608, abox_core.c abox_core_enable()); power is release.
 *  3  power cores 1 and 2 as well (0x3700, 0x3880 bit 0), all the vendor
 *     powers. Each core boots at 0 into the same loop.
 * Before and after each power write it logs the PMU configuration
 * registers and SYSREG_AUD 0x400, where abox_core.c
 * abox_core_read_standby() reads the cores' standby bits (stock
 * samsung,sys_standby = <0x400 0x10000000>, <0x400 0x20000000>,
 * <0x400 0x40080000>).
 *
 * No separate cluster or L2 power control exists in the vendor sources:
 * abox_core_power() writes the three cores' bits together, the s5e9925
 * pmucal tables have no ABOX CPU or cluster entry, and the L2 standby bit
 * (19) is only reported in core 2's standby mask. So stage 2 is the
 * smallest step.
 *
 * Teardown at runtime suspend, before the DRAM request is withdrawn: wait
 * up to 10 ms for the powered cores' standby bits (abox_core.c
 * abox_core_standby()), then clear their power bits
 * (abox_core_power(false), as abox.c's reset paths at :131-132 and
 * :181-182 do; the normal abox_disable() leaves the cores to the domain).
 *
 * Nothing else of the vendor's start: no GIC, no IPC, no bootargs, no
 * calliope_dram.bin, no CPU gear (ACPM DVFS) request. With fw_verify
 * (abox-lite-fw.c, once per boot, before this) the verified image is in
 * SRAM; the loop overwrites its reset vectors only, after the verify, as
 * the vendor writes its bootargs into SRAM after the verify, so the image
 * never runs.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/regmap.h>

#include "abox-lite-priv.h"

/*
 * On by default since A2 run "park0": with core 0 parked, RDMA0 moved
 * (47934 frames/s, clean stop, core in standby, clean power-off); without
 * it the first DMA read never leaves the ABOX.
 */
static bool cpu_park = true;
module_param(cpu_park, bool, 0644);
MODULE_PARM_DESC(cpu_park,
		 "At every enable, park ABOX DSP core 0 in a WFI loop, needed for DMA (default on)");

static unsigned int cpu_stop_after = 2;
module_param(cpu_stop_after, uint, 0644);
MODULE_PARM_DESC(cpu_stop_after,
		 "cpu_park stages: 1 write the loop to SRAM 0 only, 2 + power core 0 (default), 3 + cores 1 and 2");

/* Stock samsung,pmu_power and samsung,sys_standby of abox-core@18c55000/080/100 */
static const struct {
	unsigned int pmu;
	u32 standby;
} abox_lite_cores[] = {
	{ 0x36c0, 0x10000000 },
	{ 0x3700, 0x20000000 },
	{ 0x3880, 0x40080000 },
};

#define ABOX_LITE_CPU_PMU_POWER		BIT(0)
#define ABOX_LITE_SYSREG_CA32_STANDBY	0x0400
#define ABOX_LITE_CPU_STANDBY_US	10000

/* A32: wfi; b 0x00; then "b ." for the other six vectors */
static const u32 abox_lite_cpu_loop[8] = {
	0xe320f003, 0xeafffffd, 0xeafffffe, 0xeafffffe,
	0xeafffffe, 0xeafffffe, 0xeafffffe, 0xeafffffe,
};

static bool abox_lite_cpu_on[ARRAY_SIZE(abox_lite_cores)];

static void abox_lite_cpu_witness(struct abox_lite *abox, const char *when)
{
	u32 pmu[ARRAY_SIZE(abox_lite_cores)];
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(abox_lite_cores); i++) {
		abox_lite_trace(abox, "read PMU %#x: ABOX core %u power",
				abox_lite_cores[i].pmu, i);
		if (regmap_read(abox->pmu, abox_lite_cores[i].pmu, &pmu[i]))
			pmu[i] = ~0u;
	}
	dev_info(abox->dev,
		 "cpu: %s: PMU 0x36c0 %#x 0x3700 %#x 0x3880 %#x, SYSREG_AUD 0x400 %#x\n",
		 when, pmu[0], pmu[1], pmu[2],
		 abox_lite_sysreg_read(abox, ABOX_LITE_SYSREG_CA32_STANDBY));
}

static int abox_lite_cpu_power(struct abox_lite *abox, unsigned int i, bool on)
{
	int err;

	/* abox_core.c abox_core_power(): exynos_pmu_update(offset, mask, on ? mask : 0) */
	abox_lite_trace(abox, "update PMU %#x: ABOX core %u power bit 0 = %d",
			abox_lite_cores[i].pmu, i, on);
	err = regmap_update_bits(abox->pmu, abox_lite_cores[i].pmu,
				 ABOX_LITE_CPU_PMU_POWER,
				 on ? ABOX_LITE_CPU_PMU_POWER : 0);
	if (err)
		dev_err(abox->dev, "cpu: core %u power %d: %d\n", i, on, err);
	else
		abox_lite_cpu_on[i] = on;
	return err;
}

static int abox_lite_cpu_write_loop(struct abox_lite *abox)
{
	unsigned int i;
	u32 v;

	if (!abox->sram || abox->sram_size < sizeof(abox_lite_cpu_loop)) {
		dev_err(abox->dev, "cpu: no \"sram\" window in the device tree\n");
		return -ENODEV;
	}
	for (i = 0; i < ARRAY_SIZE(abox_lite_cpu_loop); i++) {
		abox_lite_trace(abox, "write SRAM %#llx = %#010x",
				(unsigned long long)abox->sram_phys + 4 * i,
				abox_lite_cpu_loop[i]);
		writel(abox_lite_cpu_loop[i], abox->sram + 4 * i);
	}
	for (i = 0; i < ARRAY_SIZE(abox_lite_cpu_loop); i++) {
		v = readl(abox->sram + 4 * i);
		if (v != abox_lite_cpu_loop[i]) {
			dev_err(abox->dev, "cpu: SRAM word %u reads %#x, not %#x\n",
				i, v, abox_lite_cpu_loop[i]);
			return -EIO;
		}
	}
	dev_info(abox->dev, "cpu 1: WFI loop at SRAM %pa (DSP address 0), read back\n",
		 &abox->sram_phys);
	return 0;
}

/* Called at the end of the enable sequence (abox-lite-core.c) */
void abox_lite_cpu_enable(struct abox_lite *abox)
{
	unsigned int stop = READ_ONCE(cpu_stop_after);
	unsigned int i, n;

	if (!READ_ONCE(cpu_park))
		return;

	dev_info(abox->dev, "cpu: parking the ABOX cores (cpu_stop_after=%u, firmware hand-off: %s)\n",
		 stop, abox_lite_fw_status());
	/*
	 * After a verify the AP writes over the verified image, as the vendor
	 * does with the bootargs (abox.c abox_enable() ->
	 * abox_set_calliope_bootargs(), memcpy_toio(sram_base + offset), after
	 * abox_download_firmware()). If the hypervisor protects SRAM now, the
	 * next line is the last one before the fault.
	 */
	if (abox_lite_fw_verified())
		dev_info(abox->dev, "cpu: AP write to SRAM 0 after the hypervisor verify: next, the WFI loop over the reset vectors\n");
	abox_lite_cpu_witness(abox, "before");
	if (abox_lite_cpu_write_loop(abox) || stop < 2)
		return;

	n = stop >= 3 ? ARRAY_SIZE(abox_lite_cores) : 1;
	for (i = 0; i < n; i++) {
		if (abox_lite_cpu_power(abox, i, true))
			break;
		usleep_range(1000, 2000);
		dev_info(abox->dev, "cpu %u: core %u powered\n", i ? 3 : 2, i);
		abox_lite_cpu_witness(abox, "after power");
	}
	usleep_range(10000, 11000);
	abox_lite_cpu_witness(abox, "10 ms later");
}

/* Called first in runtime suspend, while the DRAM request still stands */
void abox_lite_cpu_disable(struct abox_lite *abox)
{
	ktime_t end;
	unsigned int i;
	u32 mask = 0, v = 0;

	for (i = 0; i < ARRAY_SIZE(abox_lite_cores); i++)
		if (abox_lite_cpu_on[i])
			mask |= abox_lite_cores[i].standby;
	if (!mask)
		return;

	/* abox_core.c abox_core_standby(): wait for the standby bits */
	end = ktime_add_us(ktime_get(), ABOX_LITE_CPU_STANDBY_US);
	do {
		v = abox_lite_sysreg_read(abox, ABOX_LITE_SYSREG_CA32_STANDBY);
		if ((v & mask) == mask)
			break;
		usleep_range(100, 200);
	} while (ktime_before(ktime_get(), end));
	dev_info(abox->dev, "cpu: SYSREG_AUD 0x400 %#x before power-off (standby mask %#x%s)\n",
		 v, mask, (v & mask) == mask ? "" : ", NOT in standby");

	for (i = ARRAY_SIZE(abox_lite_cores); i--; )
		if (abox_lite_cpu_on[i])
			abox_lite_cpu_power(abox, i, false);
	abox_lite_cpu_witness(abox, "after power-off");
}
