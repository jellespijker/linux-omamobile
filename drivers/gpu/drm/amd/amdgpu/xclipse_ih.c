// SPDX-License-Identifier: MIT
/*
 * Samsung Xclipse 920 interrupt handler: the "gIH" inside the graphics
 * core. It replaces navi10_ih on this chip: there is no OSSSYS block, the
 * ring registers (GIH_*) sit in the GC register space, there is one ring,
 * no doorbell and no write-back pointer. The IV format and the client/
 * source IDs are those of navi10_ih (amdgpu_ih_decode_iv_helper()), except
 * that only the GFX hub exists.
 *
 * Ported from the vendor driver, sgpu/vangogh_lite_ih.c (SM-S901B kernel
 * source, drivers/gpu/drm/samsung/sgpu/); each function names its
 * counterpart there. Register offsets and fields from
 * drivers/gpu/drm/samsung/include/asic_reg/gc/gc_10_4_0_{offset,sh_mask}.h,
 * which mainline does not carry for GIH_RB_*.
 */
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>

#include "amdgpu.h"
#include "amdgpu_ih.h"
#include "soc15.h"
#include "soc15_common.h"
#include "xclipse.h"

/* gc_10_4_0_offset.h */
#define mmGIH_RB_CNTL				0x2f40
#define mmGIH_RB_CNTL_BASE_IDX			1
#define mmGIH_RB_BASE				0x2f41
#define mmGIH_RB_BASE_BASE_IDX			1
#define mmGIH_RB_RPTR				0x2f43
#define mmGIH_RB_RPTR_BASE_IDX			1
#define mmGIH_RB_WPTR				0x2f44
#define mmGIH_RB_WPTR_BASE_IDX			1
#define mmGIH_RB_WPTR_ADDR_HI			0x2f45
#define mmGIH_RB_WPTR_ADDR_HI_BASE_IDX		1
#define mmGIH_RB_WPTR_ADDR_LO			0x2f46
#define mmGIH_RB_WPTR_ADDR_LO_BASE_IDX		1

/* gc_10_4_0_sh_mask.h */
#define GIH_RB_CNTL__RB_ENABLE__SHIFT			0x0
#define GIH_RB_CNTL__RB_SIZE__SHIFT			0x1
#define GIH_RB_CNTL__WPTR_WRITEBACK_ENABLE__SHIFT	0x8
#define GIH_RB_CNTL__WPTR_OVERFLOW_ENABLE__SHIFT	0x10
#define GIH_RB_CNTL__ENABLE_INTR__SHIFT			0x11
#define GIH_RB_CNTL__WPTR_OVERFLOW_CLEAR__SHIFT		0x1f
#define GIH_RB_CNTL__RB_ENABLE_MASK			0x00000001L
#define GIH_RB_CNTL__RB_SIZE_MASK			0x0000003EL
#define GIH_RB_CNTL__WPTR_WRITEBACK_ENABLE_MASK		0x00000100L
#define GIH_RB_CNTL__WPTR_OVERFLOW_ENABLE_MASK		0x00010000L
#define GIH_RB_CNTL__ENABLE_INTR_MASK			0x00020000L
#define GIH_RB_CNTL__WPTR_OVERFLOW_CLEAR_MASK		0x80000000L
#define GIH_RB_WPTR__RB_OVERFLOW__SHIFT			0x0
#define GIH_RB_WPTR__RB_OVERFLOW_MASK			0x00000001L

/*
 * Bring-up aid: amdgpu.xclipse_ih_debug=1 logs every decoded interrupt
 * vector (rate limited) and whether a handler is registered for it. Per
 * (client, source) counts are always kept and shown in debugfs
 * (dri/<minor>/amdgpu_xclipse_ih). A GFX or compute end-of-pipe interrupt
 * is client 20 (SOC15_IH_CLIENTID_GRBM_CP), source 181
 * (GFX_10_1__SRCID__CP_EOP_INTERRUPT); ring_id bits 3:2 are the ME (0 =
 * GFX, 1 = MEC1), bits 1:0 the pipe, bits 6:4 the queue.
 */
static int xclipse_ih_debug;
module_param(xclipse_ih_debug, int, 0644);
MODULE_PARM_DESC(xclipse_ih_debug,
		 "Xclipse 920: log every interrupt vector (0 = off, default; 1 = on, rate limited)");

#define XCLIPSE_IH_CLIENTS	32
#define XCLIPSE_IH_SOURCES	256

static u32 (*xclipse_ih_counts)[XCLIPSE_IH_SOURCES];

/* sgpu vangogh_lite_ih.c: vangogh_lite_ih_sw_init(), 4 KiB ring */
#define XCLIPSE_IH_RING_SIZE	(4 * 1024)
/* mainline navi10_ih.c: IH_SW_RING_SIZE, for amdgpu_irq_delegate() */
#define XCLIPSE_IH_SW_RING_SIZE	(16 * 1024)

/* sgpu: vangogh_lite_ih_enable_interrupts() */
static void xclipse_ih_enable_interrupts(struct amdgpu_device *adev)
{
	u32 ih_rb_cntl = RREG32_SOC15(GC, 0, mmGIH_RB_CNTL);

	ih_rb_cntl = REG_SET_FIELD(ih_rb_cntl, GIH_RB_CNTL, RB_ENABLE, 1);
	ih_rb_cntl = REG_SET_FIELD(ih_rb_cntl, GIH_RB_CNTL, ENABLE_INTR, 1);
	WREG32_SOC15(GC, 0, mmGIH_RB_CNTL, ih_rb_cntl);
	adev->irq.ih.enabled = true;
}

/* sgpu: vangogh_lite_ih_disable_interrupts() */
static void xclipse_ih_disable_interrupts(struct amdgpu_device *adev)
{
	u32 ih_rb_cntl = RREG32_SOC15(GC, 0, mmGIH_RB_CNTL);

	ih_rb_cntl = REG_SET_FIELD(ih_rb_cntl, GIH_RB_CNTL, RB_ENABLE, 0);
	ih_rb_cntl = REG_SET_FIELD(ih_rb_cntl, GIH_RB_CNTL, ENABLE_INTR, 0);
	WREG32_SOC15(GC, 0, mmGIH_RB_CNTL, ih_rb_cntl);
	/* set rptr, wptr to 0 */
	WREG32_SOC15(GC, 0, mmGIH_RB_RPTR, 0);
	WREG32_SOC15(GC, 0, mmGIH_RB_WPTR, 0);
	adev->irq.ih.enabled = false;
	adev->irq.ih.rptr = 0;
}

/* sgpu: vangogh_lite_ih_rb_cntl() */
static u32 xclipse_ih_rb_cntl(struct amdgpu_ih_ring *ih, u32 ih_rb_cntl)
{
	int rb_bufsz = order_base_2(ih->ring_size / 4);

	ih_rb_cntl = REG_SET_FIELD(ih_rb_cntl, GIH_RB_CNTL,
				   WPTR_OVERFLOW_CLEAR, 1);
	ih_rb_cntl = REG_SET_FIELD(ih_rb_cntl, GIH_RB_CNTL,
				   WPTR_OVERFLOW_ENABLE, 1);
	ih_rb_cntl = REG_SET_FIELD(ih_rb_cntl, GIH_RB_CNTL, RB_SIZE, rb_bufsz);
	/* write-back is off, see xclipse_ih_sw_init() */
	ih_rb_cntl = REG_SET_FIELD(ih_rb_cntl, GIH_RB_CNTL,
				   WPTR_WRITEBACK_ENABLE, 0);

	return ih_rb_cntl;
}

/* sgpu: vangogh_lite_ih_irq_init() */
static int xclipse_ih_irq_init(struct amdgpu_device *adev)
{
	struct amdgpu_ih_ring *ih = &adev->irq.ih;
	u32 ih_rb_cntl;

	xclipse_ih_disable_interrupts(adev);

	adev->nbio.funcs->ih_control(adev);

	/* Ring Buffer base LSB. [39:8] of 40-bit address */
	WREG32_SOC15(GC, 0, mmGIH_RB_BASE, ih->gpu_addr >> 8);

	ih_rb_cntl = RREG32_SOC15(GC, 0, mmGIH_RB_CNTL);
	ih_rb_cntl = xclipse_ih_rb_cntl(ih, ih_rb_cntl);
	WREG32_SOC15(GC, 0, mmGIH_RB_CNTL, ih_rb_cntl);

	/* set rptr, wptr to 0 */
	WREG32_SOC15(GC, 0, mmGIH_RB_RPTR, 0);
	WREG32_SOC15(GC, 0, mmGIH_RB_WPTR, 0);

	xclipse_ih_enable_interrupts(adev);

	return 0;
}

/* sgpu: vangogh_lite_ih_irq_disable() */
static void xclipse_ih_irq_disable(struct amdgpu_device *adev)
{
	xclipse_ih_disable_interrupts(adev);

	/* Wait and acknowledge irq */
	mdelay(1);
}

/*
 * sgpu: vangogh_lite_ih_get_wptr(). Without write-back the pointer is read
 * from GIH_RB_WPTR; on overflow parsing restarts 32 bytes past it.
 */
static u32 xclipse_ih_get_wptr(struct amdgpu_device *adev,
			       struct amdgpu_ih_ring *ih)
{
	u32 wptr, reg, tmp;

	wptr = RREG32_NO_KIQ(SOC15_REG_OFFSET(GC, 0, mmGIH_RB_WPTR));

	if (!REG_GET_FIELD(wptr, GIH_RB_WPTR, RB_OVERFLOW))
		goto out;

	wptr = REG_SET_FIELD(wptr, GIH_RB_WPTR, RB_OVERFLOW, 0);

	tmp = (wptr + 32) & ih->ptr_mask;
	dev_warn(adev->dev, "IH ring buffer overflow (0x%08X, 0x%08X, 0x%08X)\n",
		 wptr, ih->rptr, tmp);
	ih->rptr = tmp;

	reg = SOC15_REG_OFFSET(GC, 0, mmGIH_RB_CNTL);
	tmp = RREG32_NO_KIQ(reg);
	tmp = REG_SET_FIELD(tmp, GIH_RB_CNTL, WPTR_OVERFLOW_CLEAR, 1);
	WREG32_NO_KIQ(reg, tmp);
out:
	return (wptr & ih->ptr_mask);
}

/*
 * sgpu: vangogh_lite_ih_decode_iv(). The format is navi10's; only the
 * GFX hub exists, so the VMID source is forced to it.
 */
static void xclipse_ih_decode_iv(struct amdgpu_device *adev,
				 struct amdgpu_ih_ring *ih,
				 struct amdgpu_iv_entry *entry)
{
	amdgpu_ih_decode_iv_helper(adev, ih, entry);
	entry->vmid_src = 0;

	if (xclipse_ih_counts && entry->client_id < XCLIPSE_IH_CLIENTS)
		xclipse_ih_counts[entry->client_id][entry->src_id]++;

	if (xclipse_ih_debug) {
		bool handled = entry->client_id < AMDGPU_IRQ_CLIENTID_MAX &&
			       adev->irq.client[entry->client_id].sources &&
			       adev->irq.client[entry->client_id].sources[entry->src_id];

		dev_info_ratelimited(adev->dev,
				     "xclipse ih: client %u src %u ring_id %#x vmid %u pasid %u data %#x%s\n",
				     entry->client_id, entry->src_id, entry->ring_id,
				     entry->vmid, entry->pasid, entry->src_data[0],
				     handled ? "" : " (no handler registered)");
	}
}

static int xclipse_ih_counts_show(struct seq_file *m, void *unused)
{
	struct amdgpu_device *adev = m->private;
	unsigned int c, s;

	seq_printf(m, "rptr %u, wptr register %#x, ring %u bytes\n",
		   adev->irq.ih.rptr,
		   RREG32_SOC15(GC, 0, mmGIH_RB_WPTR), adev->irq.ih.ring_size);
	seq_puts(m, "client source count\n");
	if (!xclipse_ih_counts)
		return 0;
	for (c = 0; c < XCLIPSE_IH_CLIENTS; c++)
		for (s = 0; s < XCLIPSE_IH_SOURCES; s++)
			if (xclipse_ih_counts[c][s])
				seq_printf(m, "%6u %6u %u\n", c, s,
					   xclipse_ih_counts[c][s]);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(xclipse_ih_counts);

/* from amdgpu_debugfs_init(), once the DRM minor's debugfs root exists */
void xclipse_ih_debugfs_init(struct amdgpu_device *adev)
{
#if defined(CONFIG_DEBUG_FS)
	debugfs_create_file("amdgpu_xclipse_ih", 0444,
			    adev_to_drm(adev)->primary->debugfs_root, adev,
			    &xclipse_ih_counts_fops);
#endif
}

/* sgpu: vangogh_lite_ih_set_rptr(); gIH has no doorbell */
static void xclipse_ih_set_rptr(struct amdgpu_device *adev,
				struct amdgpu_ih_ring *ih)
{
	WREG32_SOC15(GC, 0, mmGIH_RB_RPTR, ih->rptr);
}

static const struct amdgpu_ih_funcs xclipse_ih_funcs = {
	.get_wptr = xclipse_ih_get_wptr,
	.decode_iv = xclipse_ih_decode_iv,
	.decode_iv_ts = amdgpu_ih_decode_iv_ts_helper,
	.set_rptr = xclipse_ih_set_rptr,
};

static int xclipse_ih_early_init(struct amdgpu_ip_block *ip_block)
{
	struct amdgpu_device *adev = ip_block->adev;

	if (!adev->irq.ih_funcs)
		adev->irq.ih_funcs = &xclipse_ih_funcs;
	return 0;
}

/* sgpu: vangogh_lite_ih_sw_init() */
static int xclipse_ih_sw_init(struct amdgpu_ip_block *ip_block)
{
	struct amdgpu_device *adev = ip_block->adev;
	int r;

	xclipse_ih_counts = kcalloc(XCLIPSE_IH_CLIENTS, sizeof(*xclipse_ih_counts),
				    GFP_KERNEL);

	/* gIH uses system memory addresses directly */
	r = amdgpu_ih_ring_init(adev, &adev->irq.ih, XCLIPSE_IH_RING_SIZE, true);
	if (r)
		return r;

	/* gIH has no doorbell */
	adev->irq.ih.use_doorbell = false;

	adev->irq.ih1.ring_size = 0;
	adev->irq.ih2.ring_size = 0;

	/* software ring of mainline's interrupt delegation, no hardware */
	r = amdgpu_ih_ring_init(adev, &adev->irq.ih_soft, XCLIPSE_IH_SW_RING_SIZE,
				true);
	if (r)
		return r;

	return amdgpu_irq_init(adev);
}

static int xclipse_ih_sw_fini(struct amdgpu_ip_block *ip_block)
{
	amdgpu_irq_fini_sw(ip_block->adev);
	kfree(xclipse_ih_counts);
	xclipse_ih_counts = NULL;
	return 0;
}

static int xclipse_ih_hw_init(struct amdgpu_ip_block *ip_block)
{
	return xclipse_ih_irq_init(ip_block->adev);
}

static int xclipse_ih_hw_fini(struct amdgpu_ip_block *ip_block)
{
	xclipse_ih_irq_disable(ip_block->adev);
	return 0;
}

static int xclipse_ih_suspend(struct amdgpu_ip_block *ip_block)
{
	return xclipse_ih_hw_fini(ip_block);
}

static int xclipse_ih_resume(struct amdgpu_ip_block *ip_block)
{
	return xclipse_ih_hw_init(ip_block);
}

static bool xclipse_ih_is_idle(struct amdgpu_ip_block *ip_block)
{
	return true;
}

/*
 * Clock gating of the gIH (GIH_CLK_CTRL) is left at its reset value: sgpu
 * only touches it with AMD_CG_SUPPORT_IH_CG, which it never sets for this
 * chip (sgpu nv.c, nv_common_hw_init()).
 */
static int xclipse_ih_set_clockgating_state(struct amdgpu_ip_block *ip_block,
					    enum amd_clockgating_state state)
{
	return 0;
}

static int xclipse_ih_set_powergating_state(struct amdgpu_ip_block *ip_block,
					    enum amd_powergating_state state)
{
	return 0;
}

static const struct amd_ip_funcs xclipse_ih_ip_funcs = {
	.name = "xclipse_ih",
	.early_init = xclipse_ih_early_init,
	.sw_init = xclipse_ih_sw_init,
	.sw_fini = xclipse_ih_sw_fini,
	.hw_init = xclipse_ih_hw_init,
	.hw_fini = xclipse_ih_hw_fini,
	.suspend = xclipse_ih_suspend,
	.resume = xclipse_ih_resume,
	.is_idle = xclipse_ih_is_idle,
	.set_clockgating_state = xclipse_ih_set_clockgating_state,
	.set_powergating_state = xclipse_ih_set_powergating_state,
};

const struct amdgpu_ip_block_version xclipse_ih_ip_block = {
	.type = AMD_IP_BLOCK_TYPE_IH,
	.major = 1,	/* sgpu: vangogh_lite_ih_ip_block 1.0 */
	.minor = 0,
	.rev = 0,
	.funcs = &xclipse_ih_ip_funcs,
};
