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
#include <linux/module.h>
#include <uapi/linux/kfd_ioctl.h>

#include "amdgpu.h"
#include "soc15.h"
#include "soc15_common.h"
#include "nv.h"
#include "gmc_v10_0.h"
#include "gfx_v10_0.h"
#include "xclipse.h"

#include "gc/gc_10_1_0_offset.h"
#include "nbio/nbio_2_3_offset.h"
#include "nbio/nbio_2_3_sh_mask.h"

static int xclipse_stop_after;
module_param_named(xclipse_stop_after, xclipse_stop_after, int, 0444);
MODULE_PARM_DESC(xclipse_stop_after,
		 "Xclipse 920 bring-up: stop probe after stage N (1 = MMIO and ID registers, 2 = firmware and RLC, 3 = rings mapped, 4 = ring and IB tests; 0 = run to the end, default)");

static const char * const xclipse_stage_names[] = {
	[XCLIPSE_STAGE_MMIO] = "MMIO mapped, ID registers read",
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
 * Stage 1: read-only identification. Each register is in the GC window
 * (reg[0] "smn" of the device tree node), at the offsets of
 * include/asic_reg/gc/gc_10_4_0_offset.h, which agree with mainline's
 * gc_10_1_0_offset.h for these six. Nothing is written.
 */
static void xclipse_read_ids(struct amdgpu_device *adev)
{
	u32 gcr = RREG32_SOC15(GC, 0, mmGRBM_CHIP_REVISION);

	dev_info(adev->dev, "xclipse: GRBM_CHIP_REVISION %#010x (gen %u, model %#x, EVT %u, minor %u)\n",
		 gcr, XCLIPSE_GCR_GEN(gcr), XCLIPSE_GCR_MODEL(gcr),
		 XCLIPSE_GCR_EVT(gcr), XCLIPSE_GCR_MINOR(gcr));
	dev_info(adev->dev, "xclipse: GB_ADDR_CONFIG %#x CC_GC_SHADER_ARRAY_CONFIG %#x\n",
		 RREG32_SOC15(GC, 0, mmGB_ADDR_CONFIG),
		 RREG32_SOC15(GC, 0, mmCC_GC_SHADER_ARRAY_CONFIG));
	dev_info(adev->dev, "xclipse: GRBM_STATUS %#x CP_STAT %#x RLC_RLCS_BOOTLOAD_STATUS %#x\n",
		 RREG32_SOC15(GC, 0, mmGRBM_STATUS),
		 RREG32_SOC15(GC, 0, mmCP_STAT),
		 RREG32_SOC15(GC, 0, mmRLC_RLCS_BOOTLOAD_STATUS));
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

	xclipse_read_ids(adev);
	r = xclipse_stage_done(adev, XCLIPSE_STAGE_MMIO);
	if (r)
		return r;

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
