// SPDX-License-Identifier: MIT
/*
 * Samsung Xclipse 920 (Exynos 2200) unified firmware loader. The sequence
 * and its vendor sources are described in xclipse_fw.h.
 *
 * Every secure-world call and GPU register access below names the vendor
 * file and symbol it follows (SM-S901B kernel source, "vendor" below):
 *   sgpu   = drivers/gpu/drm/samsung/sgpu/
 *   s2mpu  = drivers/soc/samsung/exynos-s2mpu.c
 *   hvc.h  = include/soc/samsung/exynos-hvc.h
 *   smc.h  = include/soc/samsung/exynos-smc.h
 *
 * xclipse_fwtest.c includes this file with XCLIPSE_FW_STANDALONE defined to
 * get the bus-independent core without amdgpu.
 */
#include <linux/arm-smccc.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <asm/page.h>

#ifndef XCLIPSE_FW_STANDALONE
#include "amdgpu.h"
#endif
#include "xclipse_fw.h"

/*
 * Hypervisor calls, hvc.h: HVC_FID_BASE 0xC6000000,
 * HVC_FID_VERIFY_SUBSYSTEM_FW +0x110, HVC_FID_REQUEST_FW_STAGE2_AP +0x111.
 * Arguments as in s2mpu exynos_s2mpu_verify_subsystem_fw() and
 * exynos_s2mpu_request_fw_stage2_ap(): a1 = fw_id << SUBSYSTEM_FW_NUM_SHIFT
 * (32) | subsystem index << SUBSYSTEM_INDEX_SHIFT (0), a2 = image base,
 * a3 = image size, a4 = region size; 0 is success.
 */
#define XCLIPSE_HVC_VERIFY_SUBSYSTEM_FW		0xc6000110
#define XCLIPSE_HVC_REQUEST_FW_STAGE2_AP	0xc6000111
/*
 * "G3D_TMR" is entry 7 of the s2mpu node's subsystem-names in the stock
 * device tree (MFC0, MFC1, ABOX, VTS, DNC, CHUB, GNSS, G3D_TMR, ...); the
 * vendor kernel passes the index of the name in that list. fw_id 0:
 * sgpu gfx_v10_0_rlc_backdoor_autoload_buffer_init(), desc.fw_id = 0,
 * desc.name = "G3D_TMR".
 */
#define XCLIPSE_S2MPU_G3D_TMR			7
#define XCLIPSE_S2MPU_FW_ID			0
/* Kernel-side errors of s2mpu (include/soc/samsung/exynos-s2mpu.h) */
#define XCLIPSE_S2MPU_ERR_NAME			0x1
#define XCLIPSE_S2MPU_ERR_NOT_SUPPORTED		0x2
#define XCLIPSE_S2MPU_ERR_FW_BIN_INFO		0x3

/*
 * Secure monitor calls, sgpu gfx_v10_0.c:
 * gfx_v10_0_fw_init(): exynos_smc(0x82000520, 0, 0, 0) starts the RLC;
 *   returns 0, or ALREADY_DONE (65538, top of gfx_v10_0.c).
 * gfx_v10_0_rlc_backdoor_autoload_buffer_init(), !CONFIG_EXYNOS_S2MPU:
 *   exynos_smc(0x82000520, 0x10000, rmem->base, rmem->size).
 * exynos_smc() (smc.h) is arm_smccc_smc(cmd, a0, a1, a2) returning a0.
 */
#define XCLIPSE_SMC_G3D				0x82000520
#define XCLIPSE_SMC_G3D_BOOT			0x0
#define XCLIPSE_SMC_G3D_SET_TMR			0x10000
#define XCLIPSE_SMC_ALREADY_DONE		65538
/*
 * Register write through the secure monitor, smc.h: SMC_CMD_REG (-101),
 * SMC_REG_ID_SFR_W(addr) = (0x1 << 30) | (addr >> 2).
 */
#define XCLIPSE_SMC_CMD_REG			((unsigned long)-101L)
#define XCLIPSE_SMC_REG_ID_SFR_W(addr)		((0x1UL << 30) | ((addr) >> 2))

/*
 * GPU registers, as byte offsets in the GC window (stock device tree sgpu
 * reg[0], 0x16e00000, the vendor's rmmio): GC_BASE segments 0x1260 and
 * 0xa000 (dwords, include/vangogh_lite_ip_offset.h) plus the dword offsets
 * of include/asic_reg/gc/gc_10_4_0_offset.h, times four.
 */
#define XCLIPSE_GC_MMIO_PHYS			0x16e00000
#define XCLIPSE_GRBM_CHIP_REVISION		0x8084	/* (0x1260 + 0x0dc1) * 4 */
#define XCLIPSE_CP_STAT				0x8680	/* (0x1260 + 0x0f40) * 4 */
#define XCLIPSE_RLC_RLCS_BOOTLOAD_STATUS	0x3ba34	/* (0xa000 + 0x4e8d) * 4 */
/* RLC_RLCS_BOOTLOAD_STATUS__BOOTLOAD_COMPLETE_MASK, gc_10_4_0_sh_mask.h */
#define XCLIPSE_BOOTLOAD_COMPLETE		BIT(31)
/* gfx_v10_0_fw_init(), ALREADY_DONE branch: "already power on" */
#define XCLIPSE_BOOTLOAD_RUNNING_MASK		0xc0000000
/* sgpu vangogh_lite_reg.h: RSMU_HARD_RESETB_GC_OFFSET, SMC_SAFE_WAIT_US */
#define XCLIPSE_RSMU_HARD_RESETB_GC		0x40008
#define XCLIPSE_SMC_SAFE_WAIT_US		1000

/*
 * Image layout, sgpu gfx_v10_0.c: SGPU_VERSION_OFFSET 0xd8000 (version
 * bytes +3/+2/+1, gfx_v10_0_firmware_version_info_parse()),
 * CL_VERSION_OFFSET 0xd8038, RLC/PFP/ME/MEC_VERSION_OFFSET 0x18/0x20/0x28/0x30
 * (gfx_v10_0_rlc_backdoor_autoload_buffer_parse()), VANGOGH_LITE_TOC_OFFSET
 * 0x4000 with RLC_TABLE_OF_CONTENT entries (sgpu amdgpu_rlc.h: DW0 offset
 * [24:0] id [31:25], DW1 size [31:14], both in dwords; four dwords each).
 * The word at +0x10 of the version block reads 0x00600201 in 2.15.1: the
 * MGFX encoding of GRBM_CHIP_REVISION (sgpu amdgpu.h MGFX_GEN/MOD/EVT/MINOR)
 * for MGFX0 EVT1.1, so it is reported as the target chip revision.
 */
#define XCLIPSE_FW_VERSION_BLOCK		0xd8000
#define XCLIPSE_FW_CHIP_REV			0x10
#define XCLIPSE_FW_RLC_VERSION			0x18
#define XCLIPSE_FW_PFP_VERSION			0x20
#define XCLIPSE_FW_ME_VERSION			0x28
#define XCLIPSE_FW_MEC_VERSION			0x30
#define XCLIPSE_FW_CL_VERSION			0x38
#define XCLIPSE_FW_TOC				0x4000
#define XCLIPSE_FW_ID_RLC_G_UCODE		1
#define XCLIPSE_FW_ID_MAX			38

static u32 xclipse_fw_word(const struct firmware *fw, size_t off)
{
	return get_unaligned_le32(fw->data + off);
}

/**
 * xclipse_fw_region - find the TMR from the device's memory-region
 * @dev: device whose of_node has memory-region = <&sgpu_rmem>
 * @info: base and mem_size are filled in
 */
int xclipse_fw_region(struct device *dev, struct xclipse_fw_info *info)
{
	struct resource res;
	int ret;

	/* sgpu gfx_v10_0_rlc_backdoor_autoload_buffer_init(): memory-region 0 */
	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &res);
	if (ret) {
		dev_err(dev, "xclipse fw: no memory-region (sgpu_rmem): %d\n", ret);
		return ret;
	}
	info->base = res.start;
	info->mem_size = resource_size(&res);
	dev_info(dev, "xclipse fw: TMR %pa, %#zx bytes\n", &info->base,
		 info->mem_size);
	return 0;
}

/**
 * xclipse_fw_parse - check the image and read its version block and TOC
 * @dev: for messages
 * @fw: the image from request_firmware()
 * @info: the image fields are filled in
 *
 * Reads only the kernel's copy, never the TMR.
 */
int xclipse_fw_parse(struct device *dev, const struct firmware *fw,
		     struct xclipse_fw_info *info)
{
	const size_t vb = XCLIPSE_FW_VERSION_BLOCK;
	size_t off;

	if (fw->size < vb + 0x40 || fw->size % 4) {
		dev_err(dev, "xclipse fw: image of %zu bytes is not a unified image\n",
			fw->size);
		return -EINVAL;
	}
	info->bin_size = fw->size;
	info->ver_major = fw->data[vb + 3];
	info->ver_minor = fw->data[vb + 2];
	info->ver_option = fw->data[vb + 1];
	info->chip_rev = xclipse_fw_word(fw, vb + XCLIPSE_FW_CHIP_REV);
	info->rlc_version = xclipse_fw_word(fw, vb + XCLIPSE_FW_RLC_VERSION);
	info->pfp_version = xclipse_fw_word(fw, vb + XCLIPSE_FW_PFP_VERSION);
	info->me_version = xclipse_fw_word(fw, vb + XCLIPSE_FW_ME_VERSION);
	info->mec_version = xclipse_fw_word(fw, vb + XCLIPSE_FW_MEC_VERSION);
	info->cl_version = xclipse_fw_word(fw, vb + XCLIPSE_FW_CL_VERSION);

	/* sgpu gfx_v10_0_parse_rlc_toc() */
	info->rlc_g_offset = 0;
	info->rlc_g_size = 0;
	for (off = XCLIPSE_FW_TOC; off + 16 <= fw->size; off += 16) {
		u32 dw0 = xclipse_fw_word(fw, off);
		u32 dw1 = xclipse_fw_word(fw, off + 4);
		u32 id = dw0 >> 25;

		if (id == 0 || id >= XCLIPSE_FW_ID_MAX)
			break;
		if (id == XCLIPSE_FW_ID_RLC_G_UCODE) {
			info->rlc_g_offset = (dw0 & GENMASK(24, 0)) * 4;
			info->rlc_g_size = (dw1 >> 14) * 4;
		}
	}

	dev_info(dev,
		 "xclipse fw: %s %u.%u.%u, %zu bytes, chip-rev field %#x, rlc %#x pfp %#x me %#x mec %#x, CL %u, RLC_G at %#x (%#x bytes)\n",
		 XCLIPSE_FW_NAME, info->ver_major, info->ver_minor,
		 info->ver_option, info->bin_size, info->chip_rev,
		 info->rlc_version, info->pfp_version, info->me_version,
		 info->mec_version, info->cl_version, info->rlc_g_offset,
		 info->rlc_g_size);
	if (info->bin_size != XCLIPSE_FW_SIZE_2_15_1)
		dev_warn(dev, "xclipse fw: size differs from firmware 2.15.1 (%#x bytes)\n",
			 XCLIPSE_FW_SIZE_2_15_1);
	if (!info->rlc_g_size) {
		dev_err(dev, "xclipse fw: no RLC_G entry in the table of contents\n");
		return -EINVAL;
	}
	return 0;
}

/**
 * xclipse_fw_copy - copy the image into the TMR
 * @dev: for messages
 * @fw: the image
 * @info: base, mem_size and bin_size
 *
 * Maps the TMR write-combined, as the vendor's sgpu_rmem_remap() does
 * (vmap with pgprot_writecombine), copies, drains the writes and reads the
 * image back, then unmaps it again. The region must be no-map (the TMR is
 * later closed to the kernel by the hypervisor, and a cacheable linear-map
 * alias would hold stale lines). The rest of the region is left as it is,
 * as request_firmware_into_buf() in the vendor driver leaves it.
 */
int xclipse_fw_copy(struct device *dev, const struct firmware *fw,
		    const struct xclipse_fw_info *info)
{
	void *tmr;
	int diff;

	if (fw->size > info->mem_size) {
		dev_err(dev, "xclipse fw: image (%zu bytes) larger than the TMR (%zu)\n",
			fw->size, info->mem_size);
		return -ENOSPC;
	}
	if (pfn_is_map_memory(PHYS_PFN(info->base))) {
		dev_err(dev, "xclipse fw: TMR %pa is in the kernel's linear map; it must be no-map\n",
			&info->base);
		return -EINVAL;
	}

	tmr = memremap(info->base, info->mem_size, MEMREMAP_WC);
	if (!tmr) {
		dev_err(dev, "xclipse fw: cannot map the TMR %pa\n", &info->base);
		return -ENOMEM;
	}
	memcpy(tmr, fw->data, fw->size);
	/* Normal non-cacheable: drain the write buffer before anyone reads */
	wmb();
	diff = memcmp(tmr, fw->data, fw->size);
	memunmap(tmr);

	if (diff) {
		dev_err(dev, "xclipse fw: read-back of the TMR differs from the image\n");
		return -EIO;
	}
	dev_info(dev, "xclipse fw: image copied to the TMR and read back\n");
	return 0;
}

static const char *xclipse_fw_s2mpu_err(unsigned long ret)
{
	switch (ret) {
	case XCLIPSE_S2MPU_ERR_NAME:
		return "invalid sub-system name";
	case XCLIPSE_S2MPU_ERR_NOT_SUPPORTED:
		return "sub-system not supported";
	case XCLIPSE_S2MPU_ERR_FW_BIN_INFO:
		return "invalid image base/size";
	case SMCCC_RET_NOT_SUPPORTED:
		return "call not supported by the hypervisor";
	default:
		return "hypervisor error";
	}
}

/**
 * xclipse_fw_authenticate - hand the TMR to the secure side
 * @dev: for messages; should be powered (vendor: "This must be requested
 *	after power on", sgpu g3d_imgloader_verify_fw())
 * @info: base, bin_size, mem_size
 * @how: XCLIPSE_FW_AUTH_HVC is what the stock kernel does
 *
 * After success the kernel must not access the TMR any more.
 */
int xclipse_fw_authenticate(struct device *dev,
			    const struct xclipse_fw_info *info,
			    enum xclipse_fw_auth how)
{
	struct arm_smccc_res res;

	switch (how) {
	case XCLIPSE_FW_AUTH_NONE:
		dev_info(dev, "xclipse fw: not handing the TMR to the secure side\n");
		return 0;

	case XCLIPSE_FW_AUTH_SMC:
		/*
		 * sgpu gfx_v10_0_rlc_backdoor_autoload_buffer_init(), the
		 * !CONFIG_EXYNOS_S2MPU branch (not what the stock kernel runs)
		 */
		dev_info(dev, "xclipse fw: SMC %#x(%#x, %pa, %#zx)\n",
			 XCLIPSE_SMC_G3D, XCLIPSE_SMC_G3D_SET_TMR, &info->base,
			 info->mem_size);
		arm_smccc_smc(XCLIPSE_SMC_G3D, XCLIPSE_SMC_G3D_SET_TMR,
			      info->base, info->mem_size, 0, 0, 0, 0, &res);
		dev_info(dev, "xclipse fw: SMC set-TMR returned %#lx\n", res.a0);
		return res.a0 ? -EIO : 0;

	case XCLIPSE_FW_AUTH_HVC:
		break;

	default:
		return -EINVAL;
	}

	/*
	 * Stock path: imgloader_boot() with s2mpu_support (the GPU node has
	 * samsung,imgloader-s2mpu-support), 3rd step: imgloader_verify_fw() =
	 * exynos_s2mpu_verify_subsystem_fw("G3D_TMR", 0, base,
	 * sizeof(unified_firmware), rmem->size), then
	 * imgloader_allow_permission() = exynos_s2mpu_request_fw_stage2_ap().
	 * The stock kernel raises the SSS crypto clock around the verify
	 * (s2mpu_update_pm_qos_sss()); without it the check only runs slower.
	 */
	dev_info(dev, "xclipse fw: HVC %#x(%#llx, %pa, %#zx, %#zx): verify G3D_TMR\n",
		 XCLIPSE_HVC_VERIFY_SUBSYSTEM_FW,
		 ((u64)XCLIPSE_S2MPU_FW_ID << 32) | XCLIPSE_S2MPU_G3D_TMR,
		 &info->base, info->bin_size, info->mem_size);
	arm_smccc_hvc(XCLIPSE_HVC_VERIFY_SUBSYSTEM_FW,
		      ((u64)XCLIPSE_S2MPU_FW_ID << 32) | XCLIPSE_S2MPU_G3D_TMR,
		      info->base, info->bin_size, info->mem_size, 0, 0, 0, &res);
	dev_info(dev, "xclipse fw: HVC verify returned %#lx\n", res.a0);
	if (res.a0) {
		dev_err(dev, "xclipse fw: signature check failed: %#lx (%s)\n",
			res.a0, xclipse_fw_s2mpu_err(res.a0));
		return -EIO;
	}
	dev_info(dev, "xclipse fw: G3D_TMR verified\n");

	dev_info(dev, "xclipse fw: HVC %#x(%u): G3D_TMR stage-2 access\n",
		 XCLIPSE_HVC_REQUEST_FW_STAGE2_AP, XCLIPSE_S2MPU_G3D_TMR);
	arm_smccc_hvc(XCLIPSE_HVC_REQUEST_FW_STAGE2_AP, XCLIPSE_S2MPU_G3D_TMR,
		      0, 0, 0, 0, 0, 0, &res);
	dev_info(dev, "xclipse fw: HVC stage-2 returned %#lx\n", res.a0);
	if (res.a0) {
		dev_err(dev, "xclipse fw: stage-2 access request failed: %#lx (%s)\n",
			res.a0, xclipse_fw_s2mpu_err(res.a0));
		return -EIO;
	}
	dev_info(dev, "xclipse fw: G3D_TMR stage-2 access allowed\n");
	return 0;
}

/**
 * xclipse_fw_wait_autoload - wait until the RLC has loaded the microcode
 * @dev: for messages
 * @mmio: GC register window (0x16e00000)
 * @timeout_us: vendor: adev->usec_timeout
 *
 * sgpu gfx_v10_0_wait_for_rlc_autoload_complete(): CP_STAT == 0 and
 * RLC_RLCS_BOOTLOAD_STATUS.BOOTLOAD_COMPLETE, polled every microsecond. The
 * CP instruction-cache setup that follows there is skipped for
 * CHIP_VANGOGH_LITE.
 */
int xclipse_fw_wait_autoload(struct device *dev, void __iomem *mmio,
			     unsigned int timeout_us)
{
	u32 cp_stat = 0, boot = 0;
	unsigned int i;

	for (i = 0; i < timeout_us; i++) {
		cp_stat = readl(mmio + XCLIPSE_CP_STAT);
		boot = readl(mmio + XCLIPSE_RLC_RLCS_BOOTLOAD_STATUS);
		if (!cp_stat && (boot & XCLIPSE_BOOTLOAD_COMPLETE))
			break;
		udelay(1);
	}
	if (i >= timeout_us) {
		dev_err(dev, "xclipse fw: RLC autoload timeout: CP_STAT %#x RLC_RLCS_BOOTLOAD_STATUS %#x\n",
			cp_stat, boot);
		return -ETIMEDOUT;
	}
	dev_info(dev, "xclipse fw: RLC autoload complete after ~%u us: CP_STAT %#x RLC_RLCS_BOOTLOAD_STATUS %#x\n",
		 i, cp_stat, boot);
	return 0;
}

/**
 * xclipse_fw_smc_boot - have the secure monitor start the RLC on the TMR
 * @dev: for messages; must be powered
 * @mmio: GC register window
 * @mmio_phys: its physical address, for the reset-hold write
 * @tries: vendor: 10; 1 makes a single attempt with no reset writes
 * @timeout_us: for xclipse_fw_wait_autoload()
 *
 * sgpu gfx_v10_0_fw_init(), CONFIG_DRM_SGPU_EXYNOS branch, including its
 * retry: after a failed attempt the GC is held in reset with
 * exynos_smc(SMC_CMD_REG, SMC_REG_ID_SFR_W(rmmio_base +
 * RSMU_HARD_RESETB_GC_OFFSET), 0, 0) and the SMC is repeated 1 ms later.
 */
static int __xclipse_fw_smc_boot(struct device *dev, void __iomem *mmio,
				 phys_addr_t mmio_phys, unsigned int tries,
				 unsigned int timeout_us, bool cold)
{
	struct arm_smccc_res res;
	unsigned int attempt;
	int r = -EINVAL;
	u32 status;

	for (attempt = 1; attempt <= tries; attempt++) {
		dev_info(dev, "xclipse fw: SMC %#x(0, 0, 0): start the RLC (attempt %u/%u)\n",
			 XCLIPSE_SMC_G3D, attempt, tries);
		arm_smccc_smc(XCLIPSE_SMC_G3D, XCLIPSE_SMC_G3D_BOOT, 0, 0,
			      0, 0, 0, 0, &res);
		/* the vendor keeps the result in an int */
		r = (int)res.a0;
		dev_info(dev, "xclipse fw: SMC returned %#lx\n", res.a0);

		if (r == 0) {
			r = xclipse_fw_wait_autoload(dev, mmio, timeout_us);
		} else if (r == XCLIPSE_SMC_ALREADY_DONE && cold) {
			/*
			 * The domain was off, so the GC may still be in
			 * reset, where a read of its window hangs the bus
			 * (M0): treat it as a failed attempt instead of
			 * reading RLC_RLCS_BOOTLOAD_STATUS.
			 */
			dev_warn(dev, "xclipse fw: ALREADY_DONE after a power-off; not reading the GC, retrying\n");
			r = -EBUSY;
		} else if (r == XCLIPSE_SMC_ALREADY_DONE) {
			status = readl(mmio + XCLIPSE_RLC_RLCS_BOOTLOAD_STATUS);
			dev_info(dev, "xclipse fw: ALREADY_DONE, RLC_RLCS_BOOTLOAD_STATUS %#x\n",
				 status);
			if (status & XCLIPSE_BOOTLOAD_RUNNING_MASK)
				r = 0;
		} else {
			dev_err(dev, "xclipse fw: SMC %#x failed: %#lx\n",
				XCLIPSE_SMC_G3D, res.a0);
		}

		if (!r)
			return 0;
		if (attempt == tries)
			break;

		/* gpu reset hold, as the vendor's retry */
		if (mmio_phys != XCLIPSE_GC_MMIO_PHYS) {
			dev_err(dev, "xclipse fw: GC window at %pa, not %#x: no reset write\n",
				&mmio_phys, XCLIPSE_GC_MMIO_PHYS);
			break;
		}
		dev_info(dev, "xclipse fw: SMC_CMD_REG write %#x = 0 (RSMU_HARD_RESETB_GC, reset hold)\n",
			 (u32)mmio_phys + XCLIPSE_RSMU_HARD_RESETB_GC);
		arm_smccc_smc(XCLIPSE_SMC_CMD_REG,
			      XCLIPSE_SMC_REG_ID_SFR_W((u32)mmio_phys +
						       XCLIPSE_RSMU_HARD_RESETB_GC),
			      0, 0, 0, 0, 0, 0, &res);
		if (res.a0)
			dev_err(dev, "xclipse fw: reset-hold write failed: %#lx\n",
				res.a0);
		udelay(XCLIPSE_SMC_SAFE_WAIT_US);
	}

	return r < 0 ? r : -EIO;
}

int xclipse_fw_smc_boot(struct device *dev, void __iomem *mmio,
			phys_addr_t mmio_phys, unsigned int tries,
			unsigned int timeout_us)
{
	return __xclipse_fw_smc_boot(dev, mmio, mmio_phys, tries, timeout_us,
				     false);
}

/**
 * xclipse_fw_smc_boot_cold - xclipse_fw_smc_boot() after a power-off
 * @dev: for messages; must be powered
 * @mmio: GC register window
 * @mmio_phys: its physical address, for the reset-hold write
 * @tries: as xclipse_fw_smc_boot()
 * @timeout_us: as xclipse_fw_smc_boot()
 *
 * The vendor makes the same start SMC on every runtime resume, without a
 * new hypervisor verify (sgpu amdgpu_device_resume() ->
 * amdgpu_device_fw_loading() -> gfx_v10_0_fw_init()), and reads
 * RLC_RLCS_BOOTLOAD_STATUS when the secure monitor answers ALREADY_DONE.
 * After a real power-off the GC is in reset until the SMC starts it, so
 * here ALREADY_DONE is a failed attempt: hold the reset (the vendor's
 * retry) and ask again, without reading the GC.
 */
int xclipse_fw_smc_boot_cold(struct device *dev, void __iomem *mmio,
			     phys_addr_t mmio_phys, unsigned int tries,
			     unsigned int timeout_us)
{
	return __xclipse_fw_smc_boot(dev, mmio, mmio_phys, tries, timeout_us,
				     true);
}

#ifndef XCLIPSE_FW_STANDALONE
static char *xclipse_fw_auth = "hvc";
module_param(xclipse_fw_auth, charp, 0444);
MODULE_PARM_DESC(xclipse_fw_auth,
		 "Xclipse 920 TMR hand-off: hvc (stock: HVC 0xc6000110 verify + 0xc6000111 stage-2, default) or smc (SMC 0x82000520(0x10000, base, size), the vendor's non-S2MPU path)");

/**
 * xclipse_fw_load - S4: place the signed image in the TMR and have it verified
 * @adev: amdgpu device on the Xclipse platform device; GPU powered
 *
 * Call once from the GFX block's sw_init, before the GMC block programs the
 * system aperture. Sets adev->gfx.rlc.rlc_autoload_gpu_addr to the TMR base
 * (the GPU sees the image at its physical address; the GMC uses this as
 * tmr_base) and the microcode versions. rlc_autoload_ptr stays NULL: the
 * kernel may not touch the TMR after verification.
 */
int xclipse_fw_load(struct amdgpu_device *adev)
{
	struct xclipse_fw_info info = {};
	const struct firmware *fw;
	int r;

	r = xclipse_fw_region(adev->dev, &info);
	if (r)
		return r;

	r = request_firmware(&fw, XCLIPSE_FW_NAME, adev->dev);
	if (r) {
		dev_err(adev->dev, "xclipse fw: cannot load %s: %d (run r0s-gpu-fw-extract.sh)\n",
			XCLIPSE_FW_NAME, r);
		return r;
	}
	r = xclipse_fw_parse(adev->dev, fw, &info);
	if (!r)
		r = xclipse_fw_copy(adev->dev, fw, &info);
	release_firmware(fw);
	if (r)
		return r;

	if (adev->rmmio)
		dev_info(adev->dev, "xclipse fw: GRBM_CHIP_REVISION %#x (image chip-rev field %#x)\n",
			 readl(adev->rmmio + XCLIPSE_GRBM_CHIP_REVISION),
			 info.chip_rev);

	if (!strcmp(xclipse_fw_auth, "smc"))
		r = xclipse_fw_authenticate(adev->dev, &info, XCLIPSE_FW_AUTH_SMC);
	else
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
}

/**
 * xclipse_fw_boot - S4: start the RLC from the TMR
 * @adev: amdgpu device; GPU powered, adev->rmmio mapping the GC window
 *
 * Call from the GFX block's hw_init and on every resume, in place of the
 * mainline RLC resume/backdoor-autoload-enable path, after a successful
 * xclipse_fw_load(). Returns once the RLC reports BOOTLOAD_COMPLETE.
 */
int xclipse_fw_boot(struct amdgpu_device *adev)
{
	/* sgpu gfx_v10_0_fw_init(): retry = 10 */
	return xclipse_fw_smc_boot(adev->dev, adev->rmmio, adev->rmmio_base,
				   10, adev->usec_timeout);
}
#endif /* XCLIPSE_FW_STANDALONE */
