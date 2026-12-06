// SPDX-License-Identifier: MIT
/*
 * Samsung Xclipse 920 (Exynos 2200): IP table, register bases, the parts of
 * NBIO the vendor driver touches, and the staged bring-up switch. See
 * xclipse.h for the overview.
 *
 * Vendor sources ("sgpu" = drivers/gpu/drm/samsung/sgpu/, "include" =
 * drivers/gpu/drm/samsung/include/ of the SM-S901B kernel source):
 *   include/vangogh_lite_ip_offset.h   GC and NBIO base tables
 *   sgpu/vangogh_lite_reg_init.c       vangogh_lite_reg_base_init()
 *   sgpu/vangogh_lite_gpu_info.h       gpu_info blob (v1.1, decoded below)
 *   sgpu/nv.c                          nv_set_ip_blocks(), CHIP_VANGOGH_LITE
 *   sgpu/nbio_v2_3.c                   the NBIO writes sgpu makes
 */
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/uaccess.h>
#include <linux/dma-fence.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/module.h>
#include <uapi/linux/kfd_ioctl.h>
#include <drm/drm_drv.h>
#if IS_ENABLED(CONFIG_ARM64)
#include <linux/arm-smccc.h>
#endif

#include "amdgpu.h"
#include "soc15.h"
#include "soc15_common.h"
#include "nv.h"
#include "gmc_v10_0.h"
#include "gfx_v10_0.h"
#include "amdgpu_bus.h"
#include "amdgpu_job.h"
#include "amdgpu_ring.h"
#include "xclipse.h"
#include "xclipse_fw.h"

#include "gc/gc_10_1_0_offset.h"
#include "nbio/nbio_2_3_offset.h"
#include "nbio/nbio_2_3_sh_mask.h"

static int xclipse_stop_after;
module_param_named(xclipse_stop_after, xclipse_stop_after, int, 0444);
MODULE_PARM_DESC(xclipse_stop_after,
		 "Xclipse 920 bring-up: stop probe after stage N (1 = MMIO and ID registers, 2 = firmware and RLC, 3 = rings mapped, 4 = ring and IB tests; 0 = run to the end, default)");

static const char * const xclipse_stage_names[] = {
	[XCLIPSE_STAGE_MMIO] = "GC out of reset, GRBM_CHIP_REVISION read",
	[XCLIPSE_STAGE_FW] = "firmware loaded, RLC started",
	[XCLIPSE_STAGE_RINGS] = "GFX and compute rings mapped",
	[XCLIPSE_STAGE_TESTS] = "ring and IB tests passed",
};

/**
 * xclipse_stage_done - log a bring-up stage and stop if asked to
 * @adev: amdgpu device
 * @stage: the stage just completed
 *
 * Returns -ECANCELED if amdgpu.xclipse_stop_after names @stage, else 0. The
 * caller returns that error, so probe unwinds what it has set up so far.
 */
int xclipse_stage_done(struct amdgpu_device *adev, enum xclipse_stage stage)
{
	dev_info(adev->dev, "xclipse: stage %d done: %s\n", stage,
		 xclipse_stage_names[stage]);

	if (xclipse_stop_after != stage)
		return 0;

	dev_warn(adev->dev, "xclipse: stopping after stage %d (amdgpu.xclipse_stop_after=%d)\n",
		 stage, xclipse_stop_after);
	return -ECANCELED;
}

/*
 * IP base tables, include/vangogh_lite_ip_offset.h (GC_BASE, NBIO_BASE),
 * installed as sgpu vangogh_lite_reg_base_init() does. GC segment 0 at
 * 0x1260 puts GB_ADDR_CONFIG at dword 0x263e, where libdrm reads it
 * (UAPI.md S3.4). Every other IP has no base: a stray access to one
 * dereferences NULL instead of writing a wrong register.
 */
static const u32 xclipse_gc_base[] = { 0x00001260, 0x0000a000, 0, 0, 0, 0 };
static const u32 xclipse_nbio_base[] = {
	0x00000000, 0x00000014, 0x00000d20, 0x00010400, 0x0241b000, 0
};

static void xclipse_reg_base_init(struct amdgpu_device *adev)
{
	adev->reg_offset[GC_HWIP][0] = (u32 *)xclipse_gc_base;
	adev->reg_offset[NBIO_HWIP][0] = (u32 *)xclipse_nbio_base;
}

/*
 * GC configuration from the vendor's gpu_info firmware
 * (sgpu/vangogh_lite_gpu_info.h, header v1.1, payload at 0x100), applied as
 * mainline amdgpu_device_parse_gpu_info_fw() applies a gpu_info file. The
 * vendor parses the same blob (sgpu amdgpu_device.c,
 * amdgpu_device_parse_gpu_info_fw()); there is no discovery table.
 */
static void xclipse_gc_info_init(struct amdgpu_device *adev)
{
	adev->gfx.config.max_shader_engines = 1;	/* gc_num_se */
	adev->gfx.config.max_cu_per_sh = 6;		/* gc_num_cu_per_sh */
	adev->gfx.config.max_sh_per_se = 1;		/* gc_num_sh_per_se */
	adev->gfx.config.max_backends_per_se = 3;	/* gc_num_rb_per_se */
	adev->gfx.config.max_texture_channel_caches = 4; /* gc_num_tccs */
	adev->gfx.config.max_gprs = 1024;		/* gc_num_gprs */
	adev->gfx.config.max_gs_threads = 32;		/* gc_num_max_gs_thds */
	adev->gfx.config.gs_vgt_table_depth = 32;	/* gc_gs_table_depth */
	adev->gfx.config.gs_prim_buffer_depth = 1792;	/* gc_gsprim_buff_depth */
	adev->gfx.config.double_offchip_lds_buf = 1;	/* gc_double_offchip_lds_buffer */
	adev->gfx.cu_info.wave_front_size = 32;		/* gc_wave_size */
	adev->gfx.cu_info.max_waves_per_simd = 16;	/* gc_max_waves_per_simd */
	adev->gfx.cu_info.max_scratch_slots_per_cu = 32; /* gc_max_scratch_slots_per_cu */
	adev->gfx.cu_info.lds_size = 64;		/* gc_lds_size */
	adev->gfx.config.num_sc_per_sh = 1;		/* v1.1 num_sc_per_sh */
	adev->gfx.config.num_packer_per_sc = 3;		/* v1.1 num_packer_per_sc */
}

/*
 * NBIO. The chip has no PCIe interface, but sgpu keeps nbio_v2_3_funcs on
 * CHIP_VANGOGH_LITE (sgpu nv.c, nv_set_ip_blocks()) and on real hardware
 * still makes the writes below into the GC register window at the NBIO base
 * offsets above; everything else of nbio_v2_3 is either skipped by sgpu
 * (init_registers returns without a pci_dev, get_memsize returns 0 for
 * VANGOGH_LITE, hdp_flush returns without an aperture) or never reached.
 * Only these are provided; the rest stay NULL so a new caller shows up as
 * an oops in testing rather than as an unknown register write.
 */
#define XCLIPSE_MMIO_REG_HOLE_OFFSET	(0x80000 - PAGE_SIZE) /* sgpu nv.c, MMIO_REG_HOLE_OFFSET */

/* sgpu nbio_v2_3.c: nbio_v2_3_get_chip_revision(); sgpu nv.c: nv_get_rev_id() */
static u32 xclipse_nbio_get_rev_id(struct amdgpu_device *adev)
{
	return RREG32_SOC15(GC, 0, mmGRBM_CHIP_REVISION);
}

/* sgpu nbio_v2_3.c: nbio_v2_3_get_memsize(), 0 for CHIP_VANGOGH_LITE */
static u32 xclipse_nbio_get_memsize(struct amdgpu_device *adev)
{
	return 0;
}

/* sgpu nbio_v2_3.c: nbio_v2_3_enable_doorbell_aperture() */
static void xclipse_nbio_enable_doorbell_aperture(struct amdgpu_device *adev,
						  bool enable)
{
	WREG32_FIELD15(NBIO, 0, RCC_DEV0_EPF0_RCC_DOORBELL_APER_EN,
		       BIF_DOORBELL_APER_EN, enable ? 1 : 0);
}

/* sgpu nbio_v2_3.c: nbio_v2_3_enable_doorbell_selfring_aperture() */
static void xclipse_nbio_enable_doorbell_selfring_aperture(struct amdgpu_device *adev,
							   bool enable)
{
	u32 tmp = 0;

	if (enable) {
		tmp = REG_SET_FIELD(tmp, BIF_BX_PF_DOORBELL_SELFRING_GPA_APER_CNTL,
				    DOORBELL_SELFRING_GPA_APER_EN, 1) |
		      REG_SET_FIELD(tmp, BIF_BX_PF_DOORBELL_SELFRING_GPA_APER_CNTL,
				    DOORBELL_SELFRING_GPA_APER_MODE, 1) |
		      REG_SET_FIELD(tmp, BIF_BX_PF_DOORBELL_SELFRING_GPA_APER_CNTL,
				    DOORBELL_SELFRING_GPA_APER_SIZE, 0);

		WREG32_SOC15(NBIO, 0, mmBIF_BX_PF_DOORBELL_SELFRING_GPA_APER_BASE_LOW,
			     lower_32_bits(adev->doorbell.base));
		WREG32_SOC15(NBIO, 0, mmBIF_BX_PF_DOORBELL_SELFRING_GPA_APER_BASE_HIGH,
			     upper_32_bits(adev->doorbell.base));
	}

	WREG32_SOC15(NBIO, 0, mmBIF_BX_PF_DOORBELL_SELFRING_GPA_APER_CNTL, tmp);
}

/*
 * sgpu nbio_v2_3.c: nbio_v2_3_ih_control(), called by sgpu
 * vangogh_lite_ih.c: vangogh_lite_ih_irq_init()
 */
static void xclipse_nbio_ih_control(struct amdgpu_device *adev)
{
	u32 interrupt_cntl;

	WREG32_SOC15(NBIO, 0, mmINTERRUPT_CNTL2, adev->dummy_page_addr >> 8);

	interrupt_cntl = RREG32_SOC15(NBIO, 0, mmINTERRUPT_CNTL);
	interrupt_cntl = REG_SET_FIELD(interrupt_cntl, INTERRUPT_CNTL,
				       IH_DUMMY_RD_OVERRIDE, 0);
	interrupt_cntl = REG_SET_FIELD(interrupt_cntl, INTERRUPT_CNTL,
				       IH_REQ_NONSNOOP_EN, 0);
	WREG32_SOC15(NBIO, 0, mmINTERRUPT_CNTL, interrupt_cntl);
}

/* sgpu nbio_v2_3.c: nbio_v2_3_init_registers() returns without a pci_dev */
static void xclipse_nbio_init_registers(struct amdgpu_device *adev)
{
}

/* sgpu nbio_v2_3.c: nbio_v2_3_remap_hdp_registers() */
static void xclipse_nbio_remap_hdp_registers(struct amdgpu_device *adev)
{
	WREG32_SOC15(NBIO, 0, mmREMAP_HDP_MEM_FLUSH_CNTL,
		     adev->rmmio_remap.reg_offset + KFD_MMIO_REMAP_HDP_MEM_FLUSH_CNTL);
	WREG32_SOC15(NBIO, 0, mmREMAP_HDP_REG_FLUSH_CNTL,
		     adev->rmmio_remap.reg_offset + KFD_MMIO_REMAP_HDP_REG_FLUSH_CNTL);
}

/*
 * sgpu nv.c: nv_common_early_init() sets rmmio_remap like mainline's
 * nbio_v2_3_set_reg_remap(). The bus address stays 0 here: nothing in this
 * port maps the register hole to user space (KFD is off), so no MMIO_REMAP
 * BO is created over the GC window.
 */
static void xclipse_nbio_set_reg_remap(struct amdgpu_device *adev)
{
	adev->rmmio_remap.reg_offset = XCLIPSE_MMIO_REG_HOLE_OFFSET;
	adev->rmmio_remap.bus_addr = 0;
}

static const struct amdgpu_nbio_funcs xclipse_nbio_funcs = {
	.get_rev_id = xclipse_nbio_get_rev_id,
	.get_memsize = xclipse_nbio_get_memsize,
	.enable_doorbell_aperture = xclipse_nbio_enable_doorbell_aperture,
	.enable_doorbell_selfring_aperture = xclipse_nbio_enable_doorbell_selfring_aperture,
	.ih_control = xclipse_nbio_ih_control,
	.init_registers = xclipse_nbio_init_registers,
	.remap_hdp_registers = xclipse_nbio_remap_hdp_registers,
	.set_reg_remap = xclipse_nbio_set_reg_remap,
};

/*
 * Power-on state, measured on the phone (M0, 2026-12-04, WS-P's
 * exynos2200-g3d-test): after the power domain is on, the GC is held in
 * reset (RSMU_HARD_RESETB_GC = 0) and ANY normal-world read of the GC
 * window, of BG3D_PWRCTL LOCK/CTL1 or of the G3D sysreg hangs the bus with a
 * silent reset. The vendor never reads there before the firmware SMC, which
 * releases the reset (sgpu amdgpu_device.c: amdgpu_device_init() runs
 * vangogh_lite_gc_set_sysregs(), then amdgpu_device_ip_early_init(), then
 * amdgpu_device_fw_loading() -> gfx_v10_0_fw_init(), and only then any IP
 * block's sw_init or hw_init). This driver keeps that order: no GC access
 * until gfx_v10_0_early_init() has started the RLC (gfx_v10_0.c).
 */

/*
 * MGCG clock setting for POR: G3D sysreg + 0x8 = 0x6, a plain write (no
 * read), right after power-on (sgpu vangogh_lite_gc.c:
 * vangogh_lite_gc_set_sysregs(), from amdgpu_device_init() and
 * amdgpu_pmops_resume()). Done with the "sysreg" window of the node.
 */
#define XCLIPSE_SYSREG_MGCG		0x8
#define XCLIPSE_SYSREG_MGCG_VAL		0x6

int xclipse_sysreg_mgcg(struct amdgpu_device *adev)
{
	resource_size_t base, size;
	void __iomem *sysreg;
	int r;

	r = amdgpu_bus_get_window(adev, AMDGPU_BUS_WIN_SYSREG, &base, &size);
	if (r || size < XCLIPSE_SYSREG_MGCG + 4) {
		dev_err(adev->dev, "xclipse: no \"sysreg\" window for the MGCG setting\n");
		return -ENODEV;
	}

	sysreg = ioremap(base, size);
	if (!sysreg)
		return -ENOMEM;
	/* once at probe; again on every runtime resume (amdgpu_xclipse_pm.c) */
	if (adev->in_suspend)
		dev_dbg(adev->dev, "xclipse: MGCG: writing %#x to sysreg %pa + %#x\n",
			XCLIPSE_SYSREG_MGCG_VAL, &base, XCLIPSE_SYSREG_MGCG);
	else
		dev_info(adev->dev, "xclipse: MGCG: writing %#x to sysreg %pa + %#x\n",
			 XCLIPSE_SYSREG_MGCG_VAL, &base, XCLIPSE_SYSREG_MGCG);
	writel(XCLIPSE_SYSREG_MGCG_VAL, sysreg + XCLIPSE_SYSREG_MGCG);
	iounmap(sysreg);
	return 0;
}

/*
 * Stage 1 only: release the GC reset through the secure monitor, the
 * sequence proven on the phone by WS-P's test module
 * (drivers/soc/samsung/exynos2200-g3d-test.c, branch gpu/wsp-power,
 * g3d_test_rsmu(): SMC_CMD_REG (-101) with SMC_REG_ID_SFR_W(0x16e40008) = 1,
 * then SMC_SAFE_WAIT_US 1 ms) and the same call sgpu makes to hold/release
 * the core (vangogh_lite_reg_init.c: vangogh_lite_gpu_hard_reset(), with
 * RSMU_HARD_RESETB_GC_OFFSET 0x40008 of vangogh_lite_reg.h;
 * include/soc/samsung/exynos-smc.h: SMC_REG_ID_SFR_W(a) = (1 << 30) | a >> 2).
 * The full probe does not use this: there the firmware start SMC releases
 * the reset, as on the vendor's path.
 */
#define XCLIPSE_RSMU_HARD_RESETB_GC	0x40008
#define XCLIPSE_SMC_CMD_REG		((unsigned long)-101L)
#define XCLIPSE_SMC_SFR_W(a)		((0x1UL << 30) | ((a) >> 2))
#define XCLIPSE_SMC_SAFE_WAIT_US	1000

static int xclipse_rsmu_release(struct amdgpu_device *adev)
{
#if IS_ENABLED(CONFIG_ARM64)
	unsigned long addr = adev->rmmio_base + XCLIPSE_RSMU_HARD_RESETB_GC;
	struct arm_smccc_res res;

	dev_info(adev->dev, "xclipse: SMC %#lx (SFR write %#lx = 1): release RSMU_HARD_RESETB_GC\n",
		 XCLIPSE_SMC_SFR_W(addr), addr);
	arm_smccc_smc(XCLIPSE_SMC_CMD_REG, XCLIPSE_SMC_SFR_W(addr), 1, 0, 0,
		      0, 0, 0, &res);
	if (res.a0) {
		dev_err(adev->dev, "xclipse: RSMU release SMC failed: %#lx\n",
			res.a0);
		return -EIO;
	}
	fsleep(XCLIPSE_SMC_SAFE_WAIT_US);
	return 0;
#else
	return -ENODEV;
#endif
}

/*
 * Stage 1: GC out of reset, then the one register the vendor and WS-P's
 * test read first. Expected 0x0060020x (MGFX0, EVT1.x); measured 0x00600201.
 */
static int xclipse_stage1(struct amdgpu_device *adev)
{
	u32 gcr;
	int r;

	r = xclipse_rsmu_release(adev);
	if (r)
		return r;

	gcr = RREG32_SOC15(GC, 0, mmGRBM_CHIP_REVISION);
	dev_info(adev->dev, "xclipse: GRBM_CHIP_REVISION %#010x (gen %u, model %#x, EVT %u, minor %u)\n",
		 gcr, XCLIPSE_GCR_GEN(gcr), XCLIPSE_GCR_MODEL(gcr),
		 XCLIPSE_GCR_EVT(gcr), XCLIPSE_GCR_MINOR(gcr));
	if ((gcr & ~0xffU) != 0x00600200) {
		dev_err(adev->dev, "xclipse: unexpected GRBM_CHIP_REVISION, want 0x0060020x\n");
		return -ENODEV;
	}

	return xclipse_stage_done(adev, XCLIPSE_STAGE_MMIO);
}

/**
 * xclipse_load_firmware - S4 load without touching the GC
 * @adev: amdgpu device; powered, GC still in reset
 *
 * The steps of WS-F's xclipse_fw_load() (region, image, copy, hypervisor
 * verify and stage-2), built from its exported core so that nothing reads
 * the GC window before the firmware SMC: xclipse_fw_load() logs
 * GRBM_CHIP_REVISION before the hand-off, which hangs the bus on this chip
 * (M0). The TMR hand-off is the stock one (HVC); WS-F's amdgpu.xclipse_fw_auth
 * switch is not available on this path.
 */
int xclipse_load_firmware(struct amdgpu_device *adev)
{
#if IS_ENABLED(CONFIG_DRM_AMDGPU_XCLIPSE_FW)
	struct xclipse_fw_info info = {};
	const struct firmware *fw;
	int r;

	r = xclipse_fw_region(adev->dev, &info);
	if (r)
		return r;

	r = request_firmware(&fw, XCLIPSE_FW_NAME, adev->dev);
	if (r) {
		dev_err(adev->dev, "xclipse: cannot load %s: %d\n",
			XCLIPSE_FW_NAME, r);
		return r;
	}
	r = xclipse_fw_parse(adev->dev, fw, &info);
	if (!r)
		r = xclipse_fw_copy(adev->dev, fw, &info);
	release_firmware(fw);
	if (r)
		return r;

	r = xclipse_fw_authenticate(adev->dev, &info, XCLIPSE_FW_AUTH_HVC);
	if (r)
		return r;

	adev->gfx.rlc.rlc_autoload_gpu_addr = info.base;
	adev->gfx.rlc.rlc_autoload_ptr = NULL;
	adev->gfx.rlc_fw_version = info.rlc_version;
	adev->gfx.rlc_feature_version = 0;
	adev->gfx.pfp_fw_version = info.pfp_version;
	adev->gfx.pfp_feature_version = 0;
	adev->gfx.me_fw_version = info.me_version;
	adev->gfx.me_feature_version = 0;
	adev->gfx.mec_fw_version = info.mec_version;
	adev->gfx.mec_feature_version = 0;
	return 0;
#else
	return -ENODEV;
#endif
}

/*
 * GPU job timeout. There is no GPU reset on this chip yet (sgpu's
 * MARINER_GOPHER reset, a GC hard reset through the secure monitor and a
 * new firmware start, is not ported). Instead of the full recovery, which
 * can only fail and leaves the device without schedulers:
 *
 * 1. Process the ring's fence and log what the CP and the interrupt path
 *    look like, so a busy GPU and a lost interrupt can be told apart.
 * 2. Give the job XCLIPSE_LATE_MS more. If it has completed (a long job,
 *    not a hang), carry on: the scheduler takes the job back.
 * 3. Otherwise the CP is stuck: halt it so it stops touching memory, fail
 *    every outstanding fence of the ring (-ETIME for the job, -ECANCELED for
 *    the rest, so user space sees an error and can restart), refuse new
 *    submissions (accel_working, CS returns -EBUSY) and tell user space the
 *    device needs rebinding (drm wedged event). Unload and reload amdgpu,
 *    or reboot, to use the GPU again.
 */
#define XCLIPSE_LATE_MS		500

bool xclipse_job_timedout(struct amdgpu_ring *ring, struct amdgpu_job *job)
{
	struct amdgpu_device *adev = ring->adev;
	struct dma_fence *hw = job->hw_fence ? &job->hw_fence->base : NULL;

	amdgpu_fence_process(ring);
	dev_err(adev->dev,
		"xclipse: %s timeout: fence in memory %u, processed %u, emitted %u; rptr %#llx wptr %#llx; CP_STAT %#x GRBM_STATUS %#x GRBM_STATUS2 %#x; IH rptr %u wptr %#x\n",
		ring->name, le32_to_cpu(*ring->fence_drv.cpu_addr),
		atomic_read(&ring->fence_drv.last_seq), ring->fence_drv.sync_seq,
		amdgpu_ring_get_rptr(ring), amdgpu_ring_get_wptr(ring),
		RREG32_SOC15(GC, 0, mmCP_STAT), RREG32_SOC15(GC, 0, mmGRBM_STATUS),
		RREG32_SOC15(GC, 0, mmGRBM_STATUS2), adev->irq.ih.rptr,
		/* GIH_RB_WPTR, 0x2f44 in GC segment 1 (gc_10_4_0_offset.h) */
		RREG32(adev->reg_offset[GC_HWIP][0][1] + 0x2f44));

	if (hw && (dma_fence_is_signaled(hw) ||
		   dma_fence_wait_timeout(hw, false,
					  msecs_to_jiffies(XCLIPSE_LATE_MS)) > 0)) {
		dev_warn(adev->dev, "xclipse: %s: the job completed late; no hang, carrying on\n",
			 ring->name);
		return true;
	}

	dev_err(adev->dev, "xclipse: %s is hung and this chip has no GPU reset: halting the CP, failing outstanding work; reload amdgpu or reboot\n",
		ring->name);
	adev->accel_working = false;
	gfx_v10_0_xclipse_halt_cp(adev);
	amdgpu_fence_driver_force_completion(ring, hw);
	drm_dev_wedged_event(adev_to_drm(adev), DRM_WEDGE_RECOVERY_REBIND, NULL);
	return true;
}

/*
 * G3D clock. After power-on PLL_G3D is bypassed (the power domain leaves
 * PLL_CON0_PLL_G3D bit 4 = 0, oscillator), and nothing raises it unless
 * the driver asks ACPM for a rate. The vendor does that once all IP blocks
 * are up, after the firmware start and before first use: sgpu
 * amdgpu_device.c amdgpu_device_init() runs amdgpu_device_fw_loading(),
 * amdgpu_device_ip_init(), then sgpu_devfreq_init() -> sgpu_governor.c
 * sgpu_governor_init(), which sets cal_dfs_set_rate(cal_id, initial_freq)
 * with initial_freq = cal_dfs_get_boot_freq() (an ECT value, not in the
 * sources). Here: GFX late_init, before the IB tests, through the node's
 * "clocks" (clk-acpm G3D domain 13). The power domain is on (held since
 * probe), as ACPM needs. The stock DT range is 303000..1306000 kHz.
 */
static unsigned int xclipse_gpu_khz = 605000;
module_param(xclipse_gpu_khz, uint, 0444);
MODULE_PARM_DESC(xclipse_gpu_khz,
		 "Xclipse 920 G3D clock to request at probe, kHz (default 605000; 0 = leave it alone). Needs clk_acpm.exynos2200_gpu_max_khz.");

#define XCLIPSE_CLK_PROBE_PACKETS	4096

static struct clk *xclipse_clk;

static s64 xclipse_clk_probe_ns(struct amdgpu_device *adev)
{
	s64 best = S64_MAX, ns;
	int i;

	/* best of three, so one scheduling hiccup does not count */
	for (i = 0; i < 3; i++) {
		ns = gfx_v10_0_xclipse_time_ib(adev, XCLIPSE_CLK_PROBE_PACKETS);
		if (ns < 0)
			return ns;
		best = min(best, ns);
	}
	return best;
}

static int xclipse_set_gpu_khz(struct amdgpu_device *adev, unsigned int khz)
{
	int r;

	if (!xclipse_clk)
		return -ENODEV;

	r = clk_set_rate(xclipse_clk, (unsigned long)khz * 1000);
	dev_info(adev->dev, "xclipse: G3D clock: requested %u kHz: %d, now reported %lu kHz\n",
		 khz, r, clk_get_rate(xclipse_clk) / 1000);
	return r;
}

struct clk *xclipse_clk_get(void)
{
	return xclipse_clk;
}

/* once, from the first GFX late_init (not on runtime resume) */
void xclipse_clk_init(struct amdgpu_device *adev)
{
	s64 before, after;
	struct clk *clk;

	clk = devm_clk_get_optional(adev->dev, NULL);
	if (IS_ERR_OR_NULL(clk)) {
		dev_warn(adev->dev, "xclipse: no G3D clock (%d): the GPU stays at its power-on clock\n",
			 PTR_ERR_OR_ZERO(clk));
		return;
	}
	xclipse_clk = clk;
	dev_info(adev->dev, "xclipse: G3D clock reported %lu kHz\n",
		 clk_get_rate(clk) / 1000);

	if (!xclipse_gpu_khz) {
		dev_info(adev->dev, "xclipse: G3D clock left alone (amdgpu.xclipse_gpu_khz=0)\n");
		return;
	}

	/* self-check: the same IB before and after the rate change */
	before = xclipse_clk_probe_ns(adev);
	xclipse_set_gpu_khz(adev, xclipse_gpu_khz);
	after = xclipse_clk_probe_ns(adev);
	dev_info(adev->dev, "xclipse: clock check, IB of %u WRITE_DATA: %lld us before, %lld us after\n",
		 XCLIPSE_CLK_PROBE_PACKETS,
		 before < 0 ? before : before / 1000, after < 0 ? after : after / 1000);
}

#if defined(CONFIG_DEBUG_FS)
/*
 * dri/<minor>/amdgpu_xclipse_gpu_khz: read the reported rate; write a rate
 * in kHz to request it, which also times the probe IB with the GFX
 * scheduler held (as amdgpu_debugfs_test_ib_show() does) and logs it.
 */
static int xclipse_gpu_khz_show(struct seq_file *m, void *unused)
{
	seq_printf(m, "%lu\n", xclipse_clk ? clk_get_rate(xclipse_clk) / 1000 : 0);
	return 0;
}

static int xclipse_gpu_khz_open(struct inode *inode, struct file *file)
{
	return single_open(file, xclipse_gpu_khz_show, inode->i_private);
}

static ssize_t xclipse_gpu_khz_write(struct file *file, const char __user *buf,
				     size_t len, loff_t *ppos)
{
	struct amdgpu_device *adev = file_inode(file)->i_private;
	struct amdgpu_ring *ring = &adev->gfx.gfx_ring[0];
	unsigned int khz;
	s64 ns;
	int r;

	r = kstrtouint_from_user(buf, len, 0, &khz);
	if (r)
		return r;

	r = pm_runtime_resume_and_get(adev->dev);
	if (r)
		return r;
	r = down_write_killable(&adev->reset_domain->sem);
	if (r)
		goto out_pm;

	r = xclipse_set_gpu_khz(adev, khz);
	if (!r && adev->accel_working && amdgpu_ring_sched_ready(ring)) {
		drm_sched_wqueue_stop(&ring->sched);
		amdgpu_fence_wait_empty(ring);
		ns = xclipse_clk_probe_ns(adev);
		drm_sched_wqueue_start(&ring->sched);
		dev_info(adev->dev, "xclipse: clock check at %u kHz: %lld us\n",
			 khz, ns < 0 ? ns : ns / 1000);
	}

	up_write(&adev->reset_domain->sem);
out_pm:
	pm_runtime_put_autosuspend(adev->dev);
	return r ? r : len;
}

/*
 * dri/<minor>/amdgpu_xclipse_dispatch: write a ring number to run the
 * compute dispatch test there (gfx_v10_0_xclipse_dispatch_test()): 0 is
 * the GFX ring, 1..4 compute rings 0..3. The ring's scheduler is held
 * meanwhile. A hang leaves that queue hung (no GPU reset): reboot after.
 */
static ssize_t xclipse_dispatch_write(struct file *file, const char __user *buf,
				      size_t len, loff_t *ppos)
{
	struct amdgpu_device *adev = file_inode(file)->i_private;
	struct amdgpu_ring *ring;
	unsigned int n;
	int r;

	r = kstrtouint_from_user(buf, len, 0, &n);
	if (r)
		return r;
	if (n > adev->gfx.num_compute_rings)
		return -EINVAL;
	ring = n ? &adev->gfx.compute_ring[n - 1] : &adev->gfx.gfx_ring[0];
	if (!adev->accel_working || !amdgpu_ring_sched_ready(ring))
		return -EBUSY;

	r = pm_runtime_resume_and_get(adev->dev);
	if (r)
		return r;
	r = down_write_killable(&adev->reset_domain->sem);
	if (r)
		goto out_pm;

	drm_sched_wqueue_stop(&ring->sched);
	amdgpu_fence_wait_empty(ring);
	r = gfx_v10_0_xclipse_dispatch_test(ring, 0xcafe0000 | n, 2000);
	drm_sched_wqueue_start(&ring->sched);

	up_write(&adev->reset_domain->sem);
out_pm:
	pm_runtime_put_autosuspend(adev->dev);
	return r ? r : len;
}

static const struct file_operations xclipse_dispatch_fops = {
	.owner = THIS_MODULE,
	.write = xclipse_dispatch_write,
	.llseek = default_llseek,
};

static const struct file_operations xclipse_gpu_khz_fops = {
	.owner = THIS_MODULE,
	.open = xclipse_gpu_khz_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
	.write = xclipse_gpu_khz_write,
};
#endif

/* from amdgpu_debugfs_init(), once the DRM minor's debugfs root exists */
void xclipse_debugfs_init(struct amdgpu_device *adev)
{
#if defined(CONFIG_DEBUG_FS)
	debugfs_create_file("amdgpu_xclipse_gpu_khz", 0644,
			    adev_to_drm(adev)->primary->debugfs_root, adev,
			    &xclipse_gpu_khz_fops);
	debugfs_create_file("amdgpu_xclipse_dispatch", 0200,
			    adev_to_drm(adev)->primary->debugfs_root, adev,
			    &xclipse_dispatch_fops);
#endif
	xclipse_ih_debugfs_init(adev);
	xclipse_pm_debugfs_init(adev);
}

/**
 * xclipse_identify - derive the user-space identity from GRBM_CHIP_REVISION
 * @adev: amdgpu device
 *
 * sgpu nv.c: nv_common_hw_init() and amdgpu_get_family_mgfx(). chip_rev is
 * the whole register (sgpu nv_get_rev_id()); MGFX0 is family VGH with
 * external revision 0x80. MGFX1 (family 147, external revision 0x0a) is the
 * Exynos 2400's GPU and not this chip; anything else fails as in sgpu.
 */
int xclipse_identify(struct amdgpu_device *adev)
{
	u32 gcr = adev->nbio.funcs->get_rev_id(adev);

	adev->rev_id = gcr;
	if (!XCLIPSE_IS_MGFX0(gcr)) {
		dev_err(adev->dev, "xclipse: GRBM_CHIP_REVISION %#x is not an MGFX0 (Exynos 2200) GPU\n",
			gcr);
		return -ENODEV;
	}

	adev->family = AMDGPU_FAMILY_VGH;
	adev->external_rev_id = 0x80;
	return 0;
}

/**
 * xclipse_set_ip_blocks - the hard-coded IP table (no IP discovery)
 * @adev: amdgpu device; registers mapped, GPU powered
 *
 * sgpu nv.c: nv_set_ip_blocks(), CHIP_VANGOGH_LITE: common, GMC (gfxhub
 * 2.1, no MMHUB), the vendor's own IH and GFX 10. No SDMA, PSP, SMU, VCN
 * or display. The virtual display block sgpu adds on request is left out.
 */
int xclipse_set_ip_blocks(struct amdgpu_device *adev)
{
	int r;

	xclipse_reg_base_init(adev);

	adev->ip_versions[GC_HWIP][0] = XCLIPSE_GC_IP_VERSION;
	adev->gfx.xcc_mask = 1;
	adev->family = AMDGPU_FAMILY_VGH;	/* checked in xclipse_identify() */
	adev->nbio.funcs = &xclipse_nbio_funcs;
	adev->nbio.hdp_flush_reg = NULL;	/* no HDP */

	/*
	 * The secure world starts the RLC on the signed image, which then
	 * loads every other microcontroller itself (sgpu amdgpu_ucode.c,
	 * amdgpu_ucode_get_load_type(): CHIP_VANGOGH_LITE).
	 */
	adev->firmware.load_type = AMDGPU_FW_LOAD_RLC_BACKDOOR_AUTO;

	xclipse_gc_info_init(adev);

	/* power management state; the fence hooks use it from the first job */
	r = xclipse_pm_init(adev);
	if (r)
		return r;

	/* first access after power-on, before anything else (see above) */
	r = xclipse_sysreg_mgcg(adev);
	if (r)
		return r;

	if (xclipse_stop_after == XCLIPSE_STAGE_MMIO)
		return xclipse_stage1(adev);

	dev_info(adev->dev, "xclipse: stage 1 skipped: the GC stays in reset until the firmware SMC\n");

	r = amdgpu_device_ip_block_add(adev, &nv_common_ip_block);
	if (r)
		return r;
	r = amdgpu_device_ip_block_add(adev, &gmc_v10_0_ip_block);
	if (r)
		return r;
	r = amdgpu_device_ip_block_add(adev, &xclipse_ih_ip_block);
	if (r)
		return r;
	return amdgpu_device_ip_block_add(adev, &gfx_v10_0_ip_block);
}
