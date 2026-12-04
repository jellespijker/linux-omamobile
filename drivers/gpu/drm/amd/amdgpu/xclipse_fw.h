/* SPDX-License-Identifier: MIT */
/*
 * Samsung Xclipse 920 (Exynos 2200) unified firmware loader: the S4 seam
 * between the amdgpu GFX block and the Exynos secure world.
 *
 * Unlike a discrete Radeon, Xclipse 920 never sees its microcode from the
 * kernel directly. One signed image (RLC, PFP, ME, MEC and the RLC's
 * save/restore lists, with a table of contents at 0x4000) is placed in a
 * fixed reserved region, the trusted memory region (TMR, "sgpu_rmem" at
 * 0x8ff00000, 0xe0000 bytes in the stock device tree), the hypervisor checks
 * its signature and opens the region to the GPU, and the secure monitor then
 * starts the RLC, which loads everything else from the TMR by itself (RLC
 * backdoor autoload). This follows the vendor sgpu driver
 * (drivers/gpu/drm/samsung/sgpu/gfx_v10_0.c of the SM-S901B kernel source):
 *
 *   sw_init, GPU powered:  xclipse_fw_load()
 *     1. request_firmware(XCLIPSE_FW_NAME); no built-in copy is linked in.
 *     2. Map the device's "memory-region" (the TMR), copy the image, make it
 *        visible to non-coherent readers, unmap.
 *        (gfx_v10_0_rlc_backdoor_autoload_buffer_init(), g3d_imgloader_mem_setup())
 *     3. HVC VERIFY_SUBSYSTEM_FW("G3D_TMR", base, image size, region size),
 *        then HVC REQUEST_FW_STAGE2_AP("G3D_TMR")
 *        (imgloader_boot() with the node's samsung,imgloader-s2mpu-support,
 *        exynos_s2mpu_verify_subsystem_fw(), exynos_s2mpu_request_fw_stage2_ap()).
 *        From here on the kernel must not touch the TMR again.
 *     4. Record the TMR base as the GPU address of the image
 *        (adev->gfx.rlc.rlc_autoload_gpu_addr) and the microcode versions the
 *        image carries (adev->gfx.{rlc,pfp,me,mec}_fw_version).
 *
 *   hw_init and every resume, GPU powered:  xclipse_fw_boot()
 *     5. SMC 0x82000520(0, 0, 0): the secure monitor starts the RLC on the
 *        TMR. 0 means started, 0x10002 (ALREADY_DONE) means it already runs.
 *     6. Poll RLC_RLCS_BOOTLOAD_STATUS.BOOTLOAD_COMPLETE and CP_STAT == 0.
 *        On failure, hold the GC in reset through the secure monitor
 *        (RSMU_HARD_RESETB_GC = 0) and try again, up to ten times.
 *        (gfx_v10_0_fw_init(), gfx_v10_0_wait_for_rlc_autoload_complete())
 *
 * The GFX block must not program RLC_HYP_BOOTLOAD_* itself or call the
 * mainline rlc_backdoor_autoload_enable() path: on Exynos the vendor driver
 * replaces gfx_v10_0_rlc_resume() by step 5. It does need the TMR base
 * before the GMC block programs the system aperture
 * (gfxhub_v2_1_init_system_aperture_regs(), CHIP_VANGOGH_LITE branch), so
 * xclipse_fw_load() belongs in gfx sw_init, ahead of any hw_init.
 *
 * The bus-independent core below takes a struct device and raw MMIO, so the
 * stand-alone test module (xclipse_fwtest.c) runs the same code without
 * amdgpu.
 */
#ifndef __XCLIPSE_FW_H__
#define __XCLIPSE_FW_H__

#include <linux/errno.h>
#include <linux/types.h>

struct amdgpu_device;
struct device;
struct firmware;

/* Built by r0s-gpu-fw-extract.sh from the vendor's unified_firmware_sign.h */
#define XCLIPSE_FW_NAME			"amdgpu/xclipse920_unified.bin"

/*
 * Image size of firmware 2.15.1, FIRMWARE_SIZE 225280 words of
 * unified_firmware_sign.h; the vendor passes sizeof(unified_firmware) as the
 * image size to the hypervisor (g3d_imgloader_mem_setup(), *fw_bin_size).
 */
#define XCLIPSE_FW_SIZE_2_15_1		0xdc000

/* What the image says about itself, read from the kernel's copy */
struct xclipse_fw_info {
	phys_addr_t base;	/* TMR: CPU physical = GPU address of the image */
	size_t mem_size;	/* size of the TMR (reserved region) */
	size_t bin_size;	/* size of the image */
	u8 ver_major, ver_minor, ver_option;	/* e.g. 2.15.1 */
	u32 chip_rev;		/* GRBM_CHIP_REVISION the image was built for */
	u32 rlc_version, pfp_version, me_version, mec_version;
	u32 cl_version;		/* vendor's "Perforce RTL CL version" */
	u32 rlc_g_offset, rlc_g_size;	/* TOC entry FIRMWARE_ID_RLC_G_UCODE */
};

/* How the TMR is handed to the secure side (step 3) */
enum xclipse_fw_auth {
	/* Stock: hypervisor verifies the signature, opens the TMR (S2MPU) */
	XCLIPSE_FW_AUTH_HVC,
	/* Vendor build without S2MPU: SMC 0x82000520(0x10000, base, size) */
	XCLIPSE_FW_AUTH_SMC,
	/* Nothing: the image is copied only */
	XCLIPSE_FW_AUTH_NONE,
};

/* S4 entry points for the amdgpu GFX block (gfx_v10_0.c, owner WS-C) */
#if IS_ENABLED(CONFIG_DRM_AMDGPU_XCLIPSE_FW)
int xclipse_fw_load(struct amdgpu_device *adev);
int xclipse_fw_boot(struct amdgpu_device *adev);
#else
static inline int xclipse_fw_load(struct amdgpu_device *adev) { return -ENODEV; }
static inline int xclipse_fw_boot(struct amdgpu_device *adev) { return -ENODEV; }
#endif

/* Bus-independent core, used by the two above and by xclipse_fwtest.c */
int xclipse_fw_region(struct device *dev, struct xclipse_fw_info *info);
int xclipse_fw_parse(struct device *dev, const struct firmware *fw,
		     struct xclipse_fw_info *info);
int xclipse_fw_copy(struct device *dev, const struct firmware *fw,
		    const struct xclipse_fw_info *info);
int xclipse_fw_authenticate(struct device *dev,
			    const struct xclipse_fw_info *info,
			    enum xclipse_fw_auth how);
int xclipse_fw_smc_boot(struct device *dev, void __iomem *mmio,
			phys_addr_t mmio_phys, unsigned int tries,
			unsigned int timeout_us);
int xclipse_fw_smc_boot_cold(struct device *dev, void __iomem *mmio,
			     phys_addr_t mmio_phys, unsigned int tries,
			     unsigned int timeout_us);
int xclipse_fw_wait_autoload(struct device *dev, void __iomem *mmio,
			     unsigned int timeout_us);

#endif /* __XCLIPSE_FW_H__ */
