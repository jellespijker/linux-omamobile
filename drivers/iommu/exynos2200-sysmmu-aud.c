// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos2200 audio SysMMU (sysmmu_d_aud) bring-up driver
 *
 * The ABOX's DMA engines reach DRAM through the SysMMU at 0x18d50000
 * (stock DT sysmmu_d_aud: samsung,sysmmu-v8, power-domains = <&pd_aud>).
 * Without a DSP or the DMA API in between, the DSP-less ABOX driver
 * (abox-lite) programs physical addresses below 4 GiB into BUF_STR, so all
 * this driver has to do is make those addresses reach DRAM, on every power
 * on of the AUD domain. It is not an IOMMU driver: it registers no
 * iommu_ops and the ABOX node does not use "iommus".
 *
 * It runs as the vendor's samsung-iommu.c runs: as a runtime-PM supplier of
 * the ABOX device (vendor samsung_sysmmu_probe_device(): device_link_add(..,
 * DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME)), so its runtime resume runs after
 * pd_aud is on and before the ABOX's own resume (vendor
 * samsung_sysmmu_runtime_resume() -> __sysmmu_enable()).
 *
 * The parameter "mode" selects what that resume does:
 *   0  read only (default): dump the registers the vendor reads
 *      (sysmmu_get_hw_info(), dump_sysmmu_status(), the fault handler)
 *   1  bypass: clear CTRL.ENABLE and CTRL.BLOCK if set (the vendor never
 *      does this; mainline exynos-iommu.c __sysmmu_disable() writes
 *      CTRL_DISABLE = 0, i.e. untranslated, to the same register)
 *   2  translate: the vendor's __sysmmu_enable() with a static first-level
 *      table that identity-maps 0x80000000..0xffffffff in 1 MiB sections,
 *      so a physical address below 4 GiB in BUF_STR still works unchanged;
 *      the vendor's __sysmmu_disable() at runtime suspend
 *   3  probe: as 2, but with an all-invalid table, so the master's first
 *      access must raise a page fault (or a page-table-walk fault) on the
 *      non-secure fault interrupt: proof that its requests reach the SysMMU
 *   4  window: as 2, but IOVA 0x91000000..0x91ffffff (the stock RDMA buffer
 *      window, vendor abox.h IOVA_RDMA_BUFFER_BASE) is unmapped until a
 *      client maps a buffer there with exynos2200_sysmmu_aud_map_window();
 *      tests whether the ABOX only forwards addresses in its DRAM window
 * In modes 2 and 3 the state dump before power off also reads out the TLB
 * and SBB entries as the vendor's dump_sysmmu_tlb_status() does.
 * Every access is logged; trace_delay_ms announces each one and waits.
 *
 * Register sources, all in the vendor tree for s5e9925 (Samsung OSS
 * release, same abox/ as ~/omamobile-kernel/vendor-s5e9925):
 * drivers/iommu/samsung-iommu.h (REG_MMU_*, CTRL_*, CFG_*, CAPA bits, page
 * table format), samsung-iommu.c (sysmmu_reg_set[], __sysmmu_enable(),
 * __sysmmu_disable(), __sysmmu_init_config(), __sysmmu_set_tlb(),
 * make_sysmmu_pte(), lv1set_section()), samsung-iommu-fault.c
 * (REG_MMU_INT_STATUS/CLEAR, the non-secure fault handler).
 *
 * No SMC: the vendor touches the secure bank (sysmmu,secure_base
 * 0x18d60000) only to print a secure fault (SMC_DRM_SEC_SMMU_INFO, under
 * CONFIG_EXYNOS_CONTENT_PATH_PROTECTION), and this driver does not handle
 * the secure fault interrupt (SPI 78) at all.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/soc/samsung/exynos2200-sysmmu-aud.h>

static int mode;
module_param(mode, int, 0444);
MODULE_PARM_DESC(mode, "0: read only (default), 1: bypass, 2: translate (static identity map of 0x80000000-0xffffffff), 3: translate with an empty table (fault probe), 4: as 2 with the 0x91000000 window mapped by the client");

static unsigned int trace_delay_ms;
module_param(trace_delay_ms, uint, 0644);
MODULE_PARM_DESC(trace_delay_ms, "Announce each register access and wait this many ms before it (0: off)");

#define MODE_READ	0
#define MODE_BYPASS	1
#define MODE_TRANSLATE	2
#define MODE_FAULT	3
#define MODE_WINDOW	4
#define MODE_TRANSLATES(m)	((m) >= MODE_TRANSLATE)
/* faults logged before the interrupt is masked (a stalled master re-faults) */
#define MAX_FAULTS	8

/* samsung-iommu.h */
#define REG_MMU_CTRL		0x000
#define REG_MMU_CFG		0x004
#define REG_MMU_STATUS		0x008
#define REG_MMU_VERSION		0x034
#define REG_MMU_CAPA0_V7	0x870
#define REG_MMU_CAPA1_V7	0x874
#define SYSMMU_VM_OFFSET	0x1000
#define REG_MMU_CTRL_VM(vm)	(0x8000 + (vm) * SYSMMU_VM_OFFSET)
#define REG_MMU_CFG_VM(vm)	(0x8004 + (vm) * SYSMMU_VM_OFFSET)

#define CTRL_MMU_ENABLE		BIT(0)
#define CTRL_MMU_BLOCK		BIT(1)
#define CTRL_FAULT_STALL_MODE	BIT(3)
#define CFG_QOS_OVRRIDE		BIT(11)
#define CFG_QOS(n)		(((n) & 0xf) << 7)

#define MMU_MAJ_VER(v)		((v) >> 11)
#define MMU_MIN_VER(v)		(((v) >> 4) & 0x7f)
#define MMU_REV_VER(v)		((v) & 0xf)
#define MMU_RAW_VER(reg)	(((reg) >> 17) & 0x7fff)
#define MMU_CAPA_NUM_PAGE_TABLE(reg)	(((reg) >> 16) & 0xf)
#define MMU_CAPA1_EXIST(reg)		(((reg) >> 11) & 0x1)
#define MMU_CAPA1_NO_BLOCK_MODE(reg)	(((reg) >> 15) & 0x1)
#define MMU_CAPA1_VCR_ENABLED(reg)	(((reg) >> 14) & 0x1)
#define MMU_CAPA1_NUM_TLB(reg)		(((reg) >> 4) & 0xff)
#define MMU_CAPA_NUM_SBB_ENTRY(reg)	(((reg) >> 12) & 0xf)
#define MMU_CAPA1_NUM_PORT(reg)		((reg) & 0xf)
#define MMU_VERSION(x, y, z)		((z) | ((y) << 4) | ((x) << 11))

/* samsung-iommu.c */
#define REG_MMU_TLB_CFG(n)		(0x2000 + (n) * 0x20 + 0x4)
#define REG_MMU_TLB_MATCH_CFG(n)	(0x2000 + (n) * 0x20 + 0x8)
#define REG_MMU_TLB_MATCH_ID(n)		(0x2000 + (n) * 0x20 + 0x14)
#define MMU_TLB_CFG_MASK(reg)		((reg) & (GENMASK(7, 5) | GENMASK(3, 2) | GENMASK(1, 1)))
#define MMU_TLB_MATCH_CFG_MASK(reg)	((reg) & (GENMASK(31, 16) | GENMASK(9, 8)))
/* DEFAULT_VMID_MASK: the stock node has no vmid_mask, so VM 0 only */
#define SYSMMU_VMID_MASK		0x1

/* samsung-iommu-fault.c */
#define REG_MMU_INT_STATUS	0x060
#define REG_MMU_INT_CLEAR	0x064
#define REG_MMU_TLB_INFO(n)	(0x2000 + (n) * 0x20)
#define MMU_TLB_INFO_WAY(reg)	((reg) & 0xff)
#define MMU_TLB_INFO_SET(reg)	(((reg) >> 16) & 0xff)
#define MMU_TLB_READ_ENTRY(tid, set, way, line) \
	((set) | ((way) << 8) | ((line) << 16) | ((tid) << 20))
#define MMU_V82_TLB_READ_ENTRY(tid, set, way, line) \
	((set) | ((way) << 10) | ((line) << 18) | ((tid) << 20))
#define MMU_TLB_ENTRY_VALID(reg)	((reg) >> 28)
#define MMU_SBB_ENTRY_VALID(reg)	((reg) >> 28)
#define MMU_NUM_TLB_SUBLINE	4
static const char * const fault_names[4] = {
	"PTW ACCESS FAULT", "PAGE FAULT", "RESERVED", "ACCESS FAULT",
};

/* Page table (samsung-iommu.h): 4096 x 32-bit first-level entries */
#define SECT_ORDER		20
#define SPAGE_ORDER		12
#define NUM_LV1ENTRIES		4096
#define LV1TABLE_SIZE		(NUM_LV1ENTRIES * sizeof(u32))
#define PG_ENT_SHIFT		4
#define SECT_FLAG		2
/* the identity window: DRAM below 4 GiB, where a 32-bit DMA mask puts buffers */
#define WINDOW_START		0x80000000UL
#define WINDOW_END		0x100000000ULL

/* sysmmu_reg_set[] rows: REG_IDX_DEFAULT and REG_IDX_VM */
struct aud_sysmmu_regs {
	u32 flpt_base;
	u32 all_inv;
	u32 fault_va;
	u32 fault_trans_info;
	u32 tlb_read, tlb_vpn, tlb_ppn, tlb_attr;
	u32 sbb_read, sbb_vpn, sbb_link, sbb_attr;
};

static const struct aud_sysmmu_regs regs_default = {
	.flpt_base = 0x000c, .all_inv = 0x0010,
	.fault_va = 0x0070, .fault_trans_info = 0x0078,
	.tlb_read = 0x8000, .tlb_vpn = 0x8004, .tlb_ppn = 0x8008, .tlb_attr = 0x800c,
	.sbb_read = 0x8020, .sbb_vpn = 0x8024, .sbb_link = 0x8028, .sbb_attr = 0x802c,
};

static const struct aud_sysmmu_regs regs_vm = {
	.flpt_base = 0x800c, .all_inv = 0x8010,
	.fault_va = 0x1000, .fault_trans_info = 0x1004,
	.tlb_read = 0x3000, .tlb_vpn = 0x3004, .tlb_ppn = 0x3008, .tlb_attr = 0x300c,
	.sbb_read = 0x3020, .sbb_vpn = 0x3024, .sbb_link = 0x3028, .sbb_attr = 0x302c,
};

/* struct tlb_config in samsung-iommu.h: one "sysmmu,tlb_property" entry */
struct aud_sysmmu_tlb {
	u32 index;
	u32 cfg;
	u32 match_cfg;
	u32 match_id;
};

struct aud_sysmmu {
	struct device *dev;
	void __iomem *base;
	phys_addr_t phys;
	struct clk_bulk_data *clks;
	int num_clks;
	struct device_link **links;
	int num_links;

	/* hardware info, read at each resume as sysmmu_get_hw_info() does */
	const struct aud_sysmmu_regs *regs;
	u32 version;
	u32 num_tlb;
	u32 max_vm;
	u32 capa0;
	u32 capa1;
	bool has_vcr;
	bool no_block_mode;

	/* DT: the stock node's qos, sysmmu,default_tlb, sysmmu,tlb_property */
	int qos;
	bool has_default_tlb;
	u32 default_tlb;
	struct aud_sysmmu_tlb *tlb;
	int num_tlb_props;

	/* mode 2 */
	u32 *pgtable;
	dma_addr_t pgtable_dma;
	bool enabled;

	spinlock_t lock;	/* powered, against the fault interrupt */
	bool powered;
	int irq;
	unsigned int faults;

	/* mode 4: serializes the window against resume and suspend */
	struct mutex hw_lock;
	phys_addr_t win_phys;
	size_t win_size;
};

static DEFINE_MUTEX(aud_sysmmu_instance_lock);
static struct aud_sysmmu *aud_sysmmu_instance;

static void aud_sysmmu_trace(struct aud_sysmmu *s, const char *what,
			     u32 off, const char *name)
{
	unsigned int ms = READ_ONCE(trace_delay_ms);

	if (!ms)
		return;
	dev_info(s->dev, "about to %s %#llx: %s\n", what,
		 (unsigned long long)s->phys + off, name);
	msleep(ms);
}

static u32 aud_sysmmu_read(struct aud_sysmmu *s, u32 off, const char *name)
{
	u32 val;

	aud_sysmmu_trace(s, "read", off, name);
	val = readl(s->base + off);
	dev_info(s->dev, "read  %#llx %-18s = %#010x\n",
		 (unsigned long long)s->phys + off, name, val);
	return val;
}

static void aud_sysmmu_write(struct aud_sysmmu *s, u32 off, u32 val,
			     const char *name)
{
	aud_sysmmu_trace(s, "write", off, name);
	dev_info(s->dev, "write %#llx %-18s = %#010x\n",
		 (unsigned long long)s->phys + off, name, val);
	writel(val, s->base + off);
}

/* __sysmmu_write_all_vm(): every VM in vmid_mask below max_vm */
static void aud_sysmmu_write_all_vm(struct aud_sysmmu *s, u32 off, u32 val,
				    const char *name)
{
	u32 vm;

	for (vm = 0; vm < s->max_vm; vm++)
		if (SYSMMU_VMID_MASK & BIT(vm))
			aud_sysmmu_write(s, off + vm * SYSMMU_VM_OFFSET, val, name);
}

/* sysmmu_get_hw_info() and the samsung-iommu.h inline readers */
static void aud_sysmmu_hw_info(struct aud_sysmmu *s)
{
	u32 ver, capa0, capa1;

	ver = aud_sysmmu_read(s, REG_MMU_VERSION, "VERSION");
	capa0 = aud_sysmmu_read(s, REG_MMU_CAPA0_V7, "CAPA0");
	capa1 = aud_sysmmu_read(s, REG_MMU_CAPA1_V7, "CAPA1");

	s->capa0 = capa0;
	s->capa1 = capa1;
	s->version = MMU_RAW_VER(ver);
	s->num_tlb = MMU_CAPA1_NUM_TLB(capa1);
	s->max_vm = MMU_CAPA_NUM_PAGE_TABLE(capa0);
	s->has_vcr = MMU_CAPA1_VCR_ENABLED(capa1);
	s->no_block_mode = MMU_CAPA1_NO_BLOCK_MODE(capa1);
	s->regs = s->has_vcr ? &regs_vm : &regs_default;

	dev_info(s->dev, "SysMMU %u.%u.%u, CAPA1 %s, %u TLBs, %u page tables (VMs), VCR %d, no-block mode %d\n",
		 MMU_MAJ_VER(s->version), MMU_MIN_VER(s->version),
		 MMU_REV_VER(s->version),
		 MMU_CAPA1_EXIST(capa0) ? "present" : "absent",
		 s->num_tlb, s->max_vm, s->has_vcr, s->no_block_mode);
}

/* dump_sysmmu_status() and the fault handler's reads, VM 0 */
static u32 aud_sysmmu_dump(struct aud_sysmmu *s, const char *when)
{
	u32 ctrl, ctrl_vm = 0, intr;

	dev_info(s->dev, "state %s (mode %d):\n", when, mode);
	aud_sysmmu_hw_info(s);
	ctrl = aud_sysmmu_read(s, REG_MMU_CTRL, "CTRL");
	aud_sysmmu_read(s, REG_MMU_CFG, "CFG");
	aud_sysmmu_read(s, REG_MMU_STATUS, "STATUS");
	aud_sysmmu_read(s, s->regs->flpt_base, "FLPT_BASE");
	if (s->has_vcr) {
		ctrl_vm = aud_sysmmu_read(s, REG_MMU_CTRL_VM(0), "CTRL_VM0");
		aud_sysmmu_read(s, REG_MMU_CFG_VM(0), "CFG_VM0");
	}
	intr = aud_sysmmu_read(s, REG_MMU_INT_STATUS, "INT_STATUS");
	/* read even without a fault: their reset or last values are a finding */
	aud_sysmmu_read(s, s->regs->fault_va, "FAULT_VA_VM0");
	aud_sysmmu_read(s, s->regs->fault_trans_info, "FAULT_TRANS_INFO");
	if (intr)
		dev_info(s->dev, "%s: INT_STATUS %#x: %s on VM %u\n", when, intr,
			 fault_names[__ffs(intr) % 4], (u32)__ffs(intr) / 4);
	/* samsung-iommu.h: CTRL_INT_ENABLE BIT(2), CTRL_RESP_SLAVE_ERROR 0x20 */
	dev_info(s->dev, "%s: CTRL INT_ENABLE %u, RESP_SLAVE_ERROR %u\n", when,
		 !!(ctrl & BIT(2)), !!(ctrl & BIT(5)));

	dev_info(s->dev, "%s: CTRL ENABLE %lu BLOCK %lu%s%s -> %s\n", when,
		 ctrl & CTRL_MMU_ENABLE, (ctrl & CTRL_MMU_BLOCK) >> 1,
		 s->has_vcr ? ", CTRL_VM0 ENABLE " : "",
		 s->has_vcr ? ((ctrl_vm & CTRL_MMU_ENABLE) ? "1" : "0") : "",
		 (ctrl & CTRL_MMU_BLOCK) ? "BLOCKING: DMA stalls" :
		 (ctrl & CTRL_MMU_ENABLE) ? "translating" :
		 "bypass (inferred: ENABLE and BLOCK clear)");
	return ctrl;
}

/*
 * dump_sysmmu_tlb_status(): each TLB entry and SBB entry is read by writing
 * its index to TLB_READ / SBB_READ and reading VPN, PPN and ATTR. Only the
 * valid entries are logged; the index writes are counted, not logged one by
 * one. A valid entry for VPN 0xd1040 proves that the master's request
 * reached the SysMMU and was translated.
 */
static void aud_sysmmu_dump_tlb(struct aud_sysmmu *s)
{
	const struct aud_sysmmu_regs *r = s->regs;
	unsigned int t, way, set, line, i, valid = 0, writes = 0;
	unsigned int num_tlb = MMU_CAPA1_NUM_TLB(s->capa1);
	unsigned int num_sbb = 1U << MMU_CAPA_NUM_SBB_ENTRY(s->capa0);
	bool v82 = s->version >= MMU_VERSION(8, 2, 0);

	dev_info(s->dev, "TLB dump: %u TLBs, %u ports, %u SBB entries, %s read encoding\n",
		 num_tlb, MMU_CAPA1_NUM_PORT(s->capa1), num_sbb,
		 v82 ? "v8.2" : "v8.0");

	for (t = 0; t < num_tlb; t++) {
		u32 info = aud_sysmmu_read(s, REG_MMU_TLB_INFO(t), "TLB_INFO");
		unsigned int ways = MMU_TLB_INFO_WAY(info);
		unsigned int sets = MMU_TLB_INFO_SET(info);

		for (way = 0; way < ways; way++)
			for (set = 0; set < sets; set++)
				for (line = 0; line < MMU_NUM_TLB_SUBLINE; line++) {
					u32 sel = v82 ?
						MMU_V82_TLB_READ_ENTRY(t, set, way, line) :
						MMU_TLB_READ_ENTRY(t, set, way, line);
					u32 attr;

					writel(sel, s->base + r->tlb_read);
					writes++;
					attr = readl(s->base + r->tlb_attr);
					if (!MMU_TLB_ENTRY_VALID(attr))
						continue;
					valid++;
					dev_info(s->dev, "TLB%u [%02u][%02u] line %u: VPN %#010x (+%u), PPN %#010x, ATTR %#010x\n",
						 t, way, set, line,
						 readl(s->base + r->tlb_vpn), line,
						 readl(s->base + r->tlb_ppn), attr);
				}
	}
	dev_info(s->dev, "TLB dump: %u valid entries (%u writes to TLB_READ %#llx)\n",
		 valid, writes, (unsigned long long)s->phys + r->tlb_read);

	for (i = 0, valid = 0; i < num_sbb; i++) {
		u32 vpn;

		writel(i, s->base + r->sbb_read);
		vpn = readl(s->base + r->sbb_vpn);
		if (!MMU_SBB_ENTRY_VALID(vpn))
			continue;
		valid++;
		dev_info(s->dev, "SBB [%02u]: VPN %#010x, LINK %#010x, ATTR %#010x\n",
			 i, vpn, readl(s->base + r->sbb_link),
			 readl(s->base + r->sbb_attr));
	}
	dev_info(s->dev, "SBB dump: %u valid entries (%u writes to SBB_READ %#llx)\n",
		 valid, num_sbb, (unsigned long long)s->phys + r->sbb_read);
}

/* mode 1 */
static void aud_sysmmu_bypass(struct aud_sysmmu *s, u32 ctrl)
{
	if (!(ctrl & (CTRL_MMU_ENABLE | CTRL_MMU_BLOCK))) {
		dev_info(s->dev, "bypass: CTRL already has ENABLE and BLOCK clear, nothing written\n");
		return;
	}
	aud_sysmmu_write(s, REG_MMU_CTRL,
			 ctrl & ~(CTRL_MMU_ENABLE | CTRL_MMU_BLOCK), "CTRL");
	aud_sysmmu_read(s, REG_MMU_CTRL, "CTRL");
	aud_sysmmu_read(s, REG_MMU_STATUS, "STATUS");
}

/* __sysmmu_set_tlb() */
static void aud_sysmmu_set_tlb(struct aud_sysmmu *s)
{
	int i;

	if (s->has_default_tlb)
		aud_sysmmu_write(s, REG_MMU_TLB_CFG(0),
				 MMU_TLB_CFG_MASK(s->default_tlb), "TLB0_CFG");

	for (i = 0; i < s->num_tlb_props; i++) {
		const struct aud_sysmmu_tlb *t = &s->tlb[i];

		/* sysmmu_parse_tlb_property(): an index >= num_tlb is unused */
		if (t->index >= s->num_tlb) {
			dev_info(s->dev, "TLB property %d: index %u >= %u TLBs, skipped as the vendor does\n",
				 i, t->index, s->num_tlb);
			continue;
		}
		aud_sysmmu_write(s, REG_MMU_TLB_CFG(t->index),
				 MMU_TLB_CFG_MASK(t->cfg), "TLB_CFG");
		aud_sysmmu_write(s, REG_MMU_TLB_MATCH_CFG(t->index),
				 MMU_TLB_MATCH_CFG_MASK(t->match_cfg), "TLB_MATCH_CFG");
		aud_sysmmu_write(s, REG_MMU_TLB_MATCH_ID(t->index),
				 t->match_id, "TLB_MATCH_ID");
	}
}

/* mode 2: __sysmmu_enable() with __sysmmu_init_config() inlined */
static void aud_sysmmu_enable(struct aud_sysmmu *s)
{
	u32 ctrl, cfg, ctrl_vm;

	ctrl = aud_sysmmu_read(s, REG_MMU_CTRL, "CTRL");
	if (!s->no_block_mode)
		aud_sysmmu_write(s, REG_MMU_CTRL, ctrl | CTRL_MMU_BLOCK, "CTRL");

	cfg = aud_sysmmu_read(s, REG_MMU_CFG, "CFG");
	if (s->qos >= 0) {
		cfg &= ~CFG_QOS(0xf);
		cfg |= CFG_QOS_OVRRIDE | CFG_QOS(s->qos);
	}
	aud_sysmmu_set_tlb(s);
	aud_sysmmu_write(s, REG_MMU_CFG, cfg, "CFG");

	aud_sysmmu_write_all_vm(s, s->regs->flpt_base,
				(u32)(s->pgtable_dma >> SPAGE_ORDER), "FLPT_BASE");
	/* __sysmmu_tlb_invalidate_all() */
	aud_sysmmu_write_all_vm(s, s->regs->all_inv, 0x1, "ALL_INV");

	aud_sysmmu_write(s, REG_MMU_CTRL, ctrl | CTRL_MMU_ENABLE, "CTRL");

	if (s->has_vcr) {
		ctrl_vm = aud_sysmmu_read(s, REG_MMU_CTRL_VM(0), "CTRL_VM0");
		/* no "sysmmu,async-fault" in the stock node: stall on fault */
		ctrl_vm |= CTRL_FAULT_STALL_MODE;
		aud_sysmmu_write_all_vm(s, REG_MMU_CTRL_VM(0),
					ctrl_vm | CTRL_MMU_ENABLE, "CTRL_VM");
	}
	s->enabled = true;

	aud_sysmmu_read(s, REG_MMU_STATUS, "STATUS");
	if (mode == MODE_FAULT)
		dev_info(s->dev, "translate: enabled, table %pad is EMPTY: every access must fault (CTRL INT_ENABLE %u)\n",
			 &s->pgtable_dma, !!(ctrl & BIT(2)));
	else
		dev_info(s->dev, "translate: enabled, table %pad identity-maps %#lx..%#llx%s\n",
			 &s->pgtable_dma, WINDOW_START, WINDOW_END - 1,
			 mode == MODE_WINDOW ? (s->win_size ?
				", the 0x91000000 window remapped" :
				", the 0x91000000 window unmapped (no map_window yet)") : "");
}

/* mode 2: __sysmmu_disable() */
static void aud_sysmmu_disable(struct aud_sysmmu *s)
{
	u32 ctrl;

	if (s->no_block_mode) {
		aud_sysmmu_write_all_vm(s, s->regs->all_inv, 0x1, "ALL_INV");
	} else {
		ctrl = aud_sysmmu_read(s, REG_MMU_CTRL, "CTRL");
		ctrl &= ~CTRL_MMU_ENABLE;
		aud_sysmmu_write(s, REG_MMU_CTRL, ctrl | CTRL_MMU_BLOCK, "CTRL");
	}
	s->enabled = false;
}

static int aud_sysmmu_runtime_resume(struct device *dev)
{
	struct aud_sysmmu *s = dev_get_drvdata(dev);
	unsigned long flags;
	u32 ctrl;
	int err;

	dev_info(dev, "AUD domain on: resume, mode %d\n", mode);
	err = clk_bulk_prepare_enable(s->num_clks, s->clks);
	if (err) {
		dev_err(dev, "clocks: %d\n", err);
		return err;
	}
	mutex_lock(&s->hw_lock);

	ctrl = aud_sysmmu_dump(s, "at power on");
	if (mode == MODE_BYPASS)
		aud_sysmmu_bypass(s, ctrl);
	else if (MODE_TRANSLATES(mode))
		aud_sysmmu_enable(s);

	spin_lock_irqsave(&s->lock, flags);
	s->powered = true;
	spin_unlock_irqrestore(&s->lock, flags);
	mutex_unlock(&s->hw_lock);
	return 0;
}

static int aud_sysmmu_runtime_suspend(struct device *dev)
{
	struct aud_sysmmu *s = dev_get_drvdata(dev);
	unsigned long flags;

	mutex_lock(&s->hw_lock);
	spin_lock_irqsave(&s->lock, flags);
	s->powered = false;
	spin_unlock_irqrestore(&s->lock, flags);

	aud_sysmmu_dump(s, "before power off");
	if (MODE_TRANSLATES(mode))
		aud_sysmmu_dump_tlb(s);
	if (s->enabled)
		aud_sysmmu_disable(s);

	mutex_unlock(&s->hw_lock);
	clk_bulk_disable_unprepare(s->num_clks, s->clks);
	dev_info(dev, "suspended\n");
	return 0;
}

/*
 * Mode 4: point the window's 1 MiB sections at @phys, unmap the rest of
 * the window, and, if the SysMMU is translating, invalidate its TLBs as
 * the vendor's samsung_sysmmu_iotlb_sync() path does (__sysmmu_tlb_invalidate_all()).
 */
int exynos2200_sysmmu_aud_map_window(phys_addr_t phys, size_t size, u32 *iova)
{
	struct aud_sysmmu *s;
	unsigned int first = EXYNOS2200_SYSMMU_AUD_WINDOW >> SECT_ORDER;
	unsigned int n = EXYNOS2200_SYSMMU_AUD_WINDOW_SIZE >> SECT_ORDER;
	unsigned int i, used;
	int err = 0;

	mutex_lock(&aud_sysmmu_instance_lock);
	s = aud_sysmmu_instance;
	if (!s || mode != MODE_WINDOW) {
		mutex_unlock(&aud_sysmmu_instance_lock);
		pr_err("exynos2200-sysmmu-aud: map_window: needs the module loaded with mode=4\n");
		return -ENODEV;
	}
	size = ALIGN(size, BIT(SECT_ORDER));
	if (!IS_ALIGNED(phys, BIT(SECT_ORDER)) ||
	    size > EXYNOS2200_SYSMMU_AUD_WINDOW_SIZE ||
	    (size && phys + size > BIT_ULL(32 + PG_ENT_SHIFT))) {
		dev_err(s->dev, "map_window: %pa + %#zx: not 1 MiB aligned or too large\n",
			&phys, size);
		mutex_unlock(&aud_sysmmu_instance_lock);
		return -EINVAL;
	}

	mutex_lock(&s->hw_lock);
	used = size >> SECT_ORDER;
	for (i = 0; i < n; i++)
		s->pgtable[first + i] = i < used ?
			(u32)((phys + ((phys_addr_t)i << SECT_ORDER)) >> PG_ENT_SHIFT) | SECT_FLAG : 0;
	/* the entries are in memory before the TLBs are invalidated */
	wmb();
	s->win_phys = size ? phys : 0;
	s->win_size = size;
	if (size)
		dev_info(s->dev, "map_window: IOVA %#x..%#x -> physical %pa (entries [%#x..%#x] = %#010x..)\n",
			 EXYNOS2200_SYSMMU_AUD_WINDOW,
			 EXYNOS2200_SYSMMU_AUD_WINDOW + (u32)size - 1, &phys,
			 first, first + used - 1, s->pgtable[first]);
	else
		dev_info(s->dev, "map_window: IOVA %#x..%#x unmapped\n",
			 EXYNOS2200_SYSMMU_AUD_WINDOW,
			 EXYNOS2200_SYSMMU_AUD_WINDOW + EXYNOS2200_SYSMMU_AUD_WINDOW_SIZE - 1);
	if (s->enabled)
		aud_sysmmu_write_all_vm(s, s->regs->all_inv, 0x1, "ALL_INV");
	else
		dev_info(s->dev, "map_window: SysMMU not enabled yet: no invalidation\n");
	mutex_unlock(&s->hw_lock);
	mutex_unlock(&aud_sysmmu_instance_lock);

	if (iova)
		*iova = EXYNOS2200_SYSMMU_AUD_WINDOW;
	return err;
}
EXPORT_SYMBOL_GPL(exynos2200_sysmmu_aud_map_window);

/*
 * The non-secure fault interrupt (stock SPI 77, interrupt 0). The vendor's
 * samsung_sysmmu_irq() reads INT_STATUS, the faulting VM's FAULT_VA and
 * FAULT_TRANS_INFO, then panics; sysmmu_clear_interrupt() writes INT_STATUS
 * back to INT_CLEAR. Here: log and clear, so a fault is seen, not fatal.
 */
static irqreturn_t aud_sysmmu_irq(int irq, void *data)
{
	struct aud_sysmmu *s = data;
	u32 status, vm, va, info;
	irqreturn_t ret = IRQ_NONE;

	spin_lock(&s->lock);
	if (!s->powered)
		goto out;

	status = readl(s->base + REG_MMU_INT_STATUS);
	if (!status)
		goto out;

	/* sysmmu_get_interrupt_info(): 4 fault types per VM */
	vm = __ffs(status) / 4;
	va = readl(s->base + s->regs->fault_va + vm * 0x10);
	info = readl(s->base + s->regs->fault_trans_info);
	dev_err(s->dev,
		"fault: INT_STATUS %#x (VM %u, %s), FAULT_VA %#010x, FAULT_TRANS_INFO %#010x (%s, AxID %#x, AxLEN %#x)\n",
		status, vm, fault_names[__ffs(status) % 4], va, info,
		(info & BIT(20)) ? "write" : "read", info & 0xffff,
		(info >> 16) & 0xf);
	writel(status, s->base + REG_MMU_INT_CLEAR);
	ret = IRQ_HANDLED;
	if (++s->faults == MAX_FAULTS) {
		dev_err(s->dev, "fault: %u faults, masking the interrupt until the module is reloaded\n",
			s->faults);
		disable_irq_nosync(s->irq);
	}
out:
	spin_unlock(&s->lock);
	return ret;
}

/*
 * make_sysmmu_pte(paddr, SECT_FLAG, 0): prot 0 as the vendor's
 * abox_iommu_map(). Mode 3 leaves every entry 0 (lv1ent_unmapped()).
 */
static int aud_sysmmu_build_table(struct aud_sysmmu *s)
{
	unsigned long pa;

	s->pgtable = dmam_alloc_coherent(s->dev, LV1TABLE_SIZE, &s->pgtable_dma,
					 GFP_KERNEL);
	if (!s->pgtable)
		return -ENOMEM;
	/* the vendor's flpt_cache is aligned to its size */
	if (s->pgtable_dma & (LV1TABLE_SIZE - 1)) {
		dev_err(s->dev, "page table at %pad is not 16 KiB aligned\n",
			&s->pgtable_dma);
		return -EINVAL;
	}

	memset(s->pgtable, 0, LV1TABLE_SIZE);
	if (mode == MODE_TRANSLATE || mode == MODE_WINDOW)
		for (pa = WINDOW_START; pa < WINDOW_END; pa += BIT(SECT_ORDER))
			s->pgtable[pa >> SECT_ORDER] =
				(u32)(pa >> PG_ENT_SHIFT) | SECT_FLAG;
	/* mode 4: the RDMA window stays unmapped until map_window() */
	if (mode == MODE_WINDOW)
		memset(&s->pgtable[EXYNOS2200_SYSMMU_AUD_WINDOW >> SECT_ORDER], 0,
		       (EXYNOS2200_SYSMMU_AUD_WINDOW_SIZE >> SECT_ORDER) * sizeof(u32));
	/* the table is in memory before FLPT_BASE is written (vendor: pgtable_flush()) */
	wmb();

	if (mode == MODE_FAULT) {
		dev_info(s->dev, "page table %pad: all %u entries 0 (unmapped)\n",
			 &s->pgtable_dma, NUM_LV1ENTRIES);
		return 0;
	}
	dev_info(s->dev, "page table %pad: entries %#lx..%#llx = (pa >> 4) | 2, e.g. [%#lx] = %#010x\n",
		 &s->pgtable_dma, WINDOW_START >> SECT_ORDER,
		 (WINDOW_END >> SECT_ORDER) - 1, WINDOW_START >> SECT_ORDER,
		 s->pgtable[WINDOW_START >> SECT_ORDER]);
	return 0;
}

static int aud_sysmmu_parse_dt(struct aud_sysmmu *s)
{
	struct device_node *np = s->dev->of_node;
	u32 qos;
	int n, err;

	/* sysmmu_parse_dt(): qos 0..15, else default (no CFG change) */
	s->qos = -1;
	if (!of_property_read_u32(np, "samsung,qos", &qos) && qos <= 15)
		s->qos = qos;

	s->has_default_tlb = !of_property_read_u32(np, "samsung,default-tlb",
						   &s->default_tlb);

	n = of_property_count_u32_elems(np, "samsung,tlb-property");
	if (n <= 0)
		return 0;
	if (n % 4)
		return dev_err_probe(s->dev, -EINVAL, "samsung,tlb-property: %d cells, not a multiple of 4\n", n);
	s->tlb = devm_kcalloc(s->dev, n / 4, sizeof(*s->tlb), GFP_KERNEL);
	if (!s->tlb)
		return -ENOMEM;
	err = of_property_read_u32_array(np, "samsung,tlb-property",
					 (u32 *)s->tlb, n);
	if (err)
		return err;
	s->num_tlb_props = n / 4;
	return 0;
}

/* samsung_sysmmu_probe_device(): a runtime-PM link from each master */
static int aud_sysmmu_link_masters(struct aud_sysmmu *s)
{
	struct device_node *np = s->dev->of_node;
	int i, n;

	n = of_count_phandle_with_args(np, "samsung,masters", NULL);
	if (n <= 0)
		return dev_err_probe(s->dev, -EINVAL, "no samsung,masters\n");

	s->links = devm_kcalloc(s->dev, n, sizeof(*s->links), GFP_KERNEL);
	if (!s->links)
		return -ENOMEM;

	for (i = 0; i < n; i++) {
		struct device_node *mnp = of_parse_phandle(np, "samsung,masters", i);
		struct platform_device *master;
		u32 flags = DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME;

		master = mnp ? of_find_device_by_node(mnp) : NULL;
		of_node_put(mnp);
		if (!master)
			return -EPROBE_DEFER;

		if (!pm_runtime_status_suspended(&master->dev)) {
			dev_warn(s->dev, "%s is runtime active: resuming now\n",
				 dev_name(&master->dev));
			flags |= DL_FLAG_RPM_ACTIVE;
		}
		s->links[i] = device_link_add(&master->dev, s->dev, flags);
		if (!s->links[i]) {
			dev_err(s->dev, "device link from %s failed\n",
				dev_name(&master->dev));
			put_device(&master->dev);
			return -EINVAL;
		}
		s->num_links = i + 1;
		dev_info(s->dev, "supplier of %s\n", dev_name(&master->dev));
		put_device(&master->dev);
	}
	return 0;
}

static void aud_sysmmu_unlink(struct aud_sysmmu *s)
{
	while (s->num_links > 0)
		device_link_del(s->links[--s->num_links]);
}

static int aud_sysmmu_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct aud_sysmmu *s;
	struct resource *res;
	int irq, err;

	if (mode < MODE_READ || mode > MODE_WINDOW)
		return dev_err_probe(dev, -EINVAL, "mode %d: 0..4\n", mode);

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	s->dev = dev;
	spin_lock_init(&s->lock);
	mutex_init(&s->hw_lock);

	s->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(s->base))
		return PTR_ERR(s->base);
	s->phys = res->start;

	s->num_clks = devm_clk_bulk_get_all(dev, &s->clks);
	if (s->num_clks < 0)
		return dev_err_probe(dev, s->num_clks, "clocks\n");

	err = aud_sysmmu_parse_dt(s);
	if (err)
		return err;

	err = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (err)
		return dev_err_probe(dev, err, "32-bit DMA\n");
	if (MODE_TRANSLATES(mode)) {
		err = aud_sysmmu_build_table(s);
		if (err)
			return err;
	}

	platform_set_drvdata(pdev, s);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;
	s->irq = irq;
	err = devm_request_irq(dev, irq, aud_sysmmu_irq, 0, dev_name(dev), s);
	if (err)
		return dev_err_probe(dev, err, "fault interrupt\n");

	err = devm_pm_runtime_enable(dev);
	if (err)
		return err;

	err = aud_sysmmu_link_masters(s);
	if (err) {
		aud_sysmmu_unlink(s);
		return err;
	}

	dev_info(dev, "audio SysMMU at %pa, mode %d (%s), %d clocks, qos %d, %d TLB properties: no access until the AUD domain is used\n",
		 &s->phys, mode,
		 mode == MODE_BYPASS ? "bypass" :
		 mode == MODE_TRANSLATE ? "translate" :
		 mode == MODE_FAULT ? "fault probe" :
		 mode == MODE_WINDOW ? "window" : "read only",
		 s->num_clks, s->qos, s->num_tlb_props);

	mutex_lock(&aud_sysmmu_instance_lock);
	aud_sysmmu_instance = s;
	mutex_unlock(&aud_sysmmu_instance_lock);
	return 0;
}

static void aud_sysmmu_remove(struct platform_device *pdev)
{
	struct aud_sysmmu *s = platform_get_drvdata(pdev);

	mutex_lock(&aud_sysmmu_instance_lock);
	aud_sysmmu_instance = NULL;
	mutex_unlock(&aud_sysmmu_instance_lock);
	if (!pm_runtime_status_suspended(&pdev->dev))
		dev_warn(&pdev->dev, "removed while the AUD domain is in use\n");
	aud_sysmmu_unlink(s);
	if (mode != MODE_READ)
		dev_info(&pdev->dev, "removed: the SysMMU keeps its last state until pd_aud powers off (reboot for a clean state)\n");
}

static const struct dev_pm_ops aud_sysmmu_pm_ops = {
	RUNTIME_PM_OPS(aud_sysmmu_runtime_suspend, aud_sysmmu_runtime_resume, NULL)
};

/*
 * No MODULE_DEVICE_TABLE: a bring-up module, loaded by hand with the mode
 * chosen for the run, never at boot.
 */
static const struct of_device_id aud_sysmmu_of_match[] = {
	{ .compatible = "samsung,exynos2200-sysmmu" },
	{ }
};

static struct platform_driver aud_sysmmu_driver = {
	.probe = aud_sysmmu_probe,
	.remove = aud_sysmmu_remove,
	.driver = {
		.name = "exynos2200-sysmmu-aud",
		.of_match_table = aud_sysmmu_of_match,
		.pm = pm_ptr(&aud_sysmmu_pm_ops),
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(aud_sysmmu_driver);

MODULE_DESCRIPTION("Exynos2200 audio SysMMU: state dump, bypass or static identity map for the ABOX DMA");
MODULE_LICENSE("GPL");
