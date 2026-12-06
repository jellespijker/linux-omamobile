// SPDX-License-Identifier: GPL-2.0-only
/*
 * ABOX lite: hand the phone's own signed ABOX firmware image to the
 * hypervisor, for its side effect on the AUD S2MPU, without ever starting
 * the ABOX DSP cores.
 *
 * Why: RDMA0's first DRAM read never completes on our kernel with the AUD
 * SysMMU in bypass. On stock the only path that opens the AUD stage-2 MPU
 * for subsystem "ABOX" is the firmware verification that every cold
 * abox_enable() runs:
 *
 *   abox.c abox_enable() (cold start, !abox_is_timer_set())
 *     -> abox_download_firmware() -> abox_core.c abox_core_download_firmware()
 *        memset(dram_base, 0, DRAM_FIRMWARE_SIZE); memset_io(sram_base, 0,
 *        SRAM_FIRMWARE_SIZE); then per firmware child of abox-core@18c55000,
 *        in device tree order:
 *        1. calliope_sram.bin (samsung,fw-signed, fw-id 0, area SRAM,
 *           offset 0): imgloader.c imgloader_boot() with
 *           skip_request_firmware and !s2mpu_support:
 *           a. abox_core.c abox_imgloader_mem_setup(): memcpy_toio(sram_base
 *              + 0, image); fw_phys_base = sram_phys + 0, fw_bin_size =
 *              fw_mem_size = image size
 *           b. abox_core.c abox_imgloader_verify_fw():
 *              exynos_verify_subsystem_fw("ABOX", 0, fw_phys_base,
 *              fw_bin_size, ALIGN(fw_mem_size, SZ_4K)), then
 *              exynos_request_fw_stage2_ap("ABOX")
 *        2. calliope_dram.bin (area DRAM, offset 0): plain memcpy into
 *           abox_rmem, not verified
 *     -> abox_download_extra_firmware() (DSP effect blobs into DRAM)
 *     -> abox_set_calliope_bootargs(), abox_request_dram_on(),
 *        abox_cpu_power(true), abox_cpu_enable(true)   <- never done here
 *
 * This file does 1a and 1b only, once per boot, in that place of the enable sequence
 * (after the SFR state is restored, before the DRAM request). It never
 * writes the PMU core power bits (stock samsung,pmu_power 0x36c0, 0x3700,
 * 0x3880 bit 0, abox_core.c abox_core_power()), never writes bootargs, never
 * loads calliope_dram.bin and never touches the ABOX GIC: the cores stay
 * powered off, so nothing in SRAM ever runs.
 *
 * Staged with module parameters (writable at run time; take effect at the
 * next runtime resume of the ABOX device):
 *   fw_verify      0 (default): nothing; 1: run the stages below
 *   fw_stop_after  1 request_firmware only; 2 + copy into SRAM, read back
 *                  and compare; 3 + HVC verify; 4 (default) + HVC stage 2
 *
 * One hypervisor verify per boot: on the GPU the hypervisor accepted only
 * the first verify of a boot (amdgpu xclipse_fw.c). Once the verify HVC has
 * been made, later enables touch neither SRAM nor the hypervisor again,
 * with one exception: if the verify succeeded and stage 2 was not asked for
 * then, a later enable with fw_stop_after=4 makes the stage-2 HVC alone.
 * The state lives in this module: reloading snd-soc-abox-lite forgets it
 * (the test script refuses to reload it after a verify).
 *
 * Vendor sources (SM-S901B kernel source, read-only):
 *   abox      = sound/soc/samsung/abox/
 *   imgloader = drivers/soc/samsung/imgloader.c
 *   s2mpu     = drivers/soc/samsung/exynos-s2mpu.c,
 *               include/soc/samsung/exynos-s2mpu.h
 *   hvc.h     = include/soc/samsung/exynos-hvc.h
 *   stock DT  = the phone's base0.dts (abox@18c50000, s2mpu node)
 */

#include <linux/align.h>
#include <linux/arm-smccc.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <crypto/sha2.h>

#include "abox-lite-priv.h"

/*
 * On by default since A3 run 2230: without the hand-off the AUD stage-2
 * MPU allows the ABOX DMA's reads but not its writes (WDMA0: "S2MPU
 * s2mpu-aud fault: write ... (permission)"). Without the image in
 * /lib/firmware this is logged once and the enable goes on: playback
 * still works, capture writes fault.
 */
static bool fw_verify = true;
module_param(fw_verify, bool, 0644);
MODULE_PARM_DESC(fw_verify,
		 "Once per boot, hand calliope_sram.bin to the hypervisor so the AUD S2MPU allows ABOX DMA writes (default on; the image never runs)");

static unsigned int fw_stop_after = 4;
module_param(fw_stop_after, uint, 0644);
MODULE_PARM_DESC(fw_stop_after,
		 "Firmware stages: 1 request_firmware, 2 + copy to SRAM and compare, 3 + HVC verify, 4 + HVC stage 2 (default)");

/*
 * Stock DT abox-core@18c55000/abox-firmware-sram0: samsung,name,
 * samsung,area = 0 (SRAM), samsung,offset = 0, samsung,fw-signed,
 * samsung,fw-id = 0 (parsed by abox_core.c abox_core_of_parse_firmware()).
 */
#define ABOX_LITE_FW_NAME		"calliope_sram.bin"
#define ABOX_LITE_FW_SRAM_OFFSET	0
#define ABOX_LITE_FW_ID			0
/* abox_core.c abox_core_imgloader_desc_init(): desc->name = "ABOX" */
#define ABOX_LITE_FW_SUBSYSTEM		"ABOX"
/*
 * s2mpu exynos_s2mpu_verify_subsystem_fw() and
 * exynos_s2mpu_request_fw_stage2_ap() pass the index of the name in the
 * s2mpu node's subsystem-names; stock DT: "MFC0", "MFC1", "ABOX", ... so
 * ABOX is 2.
 */
#define ABOX_LITE_FW_SUBSYSTEM_IDX	2
/* exynos-s2mpu.h: SUBSYSTEM_FW_NUM_SHIFT 32, SUBSYSTEM_INDEX_SHIFT 0 */
#define ABOX_LITE_FW_HVC_ID(fw_id, idx)	(((u64)(fw_id) << 32) | ((u64)(idx) << 0))
/*
 * hvc.h: HVC_FID_BASE 0xC6000000, HVC_FID_VERIFY_SUBSYSTEM_FW +0x110,
 * HVC_FID_REQUEST_FW_STAGE2_AP +0x111. The same calls amdgpu's xclipse_fw.c
 * makes for "G3D_TMR" (index 7), which returned 0 on this phone with the
 * phone's own GPU image.
 */
#define ABOX_LITE_HVC_VERIFY_SUBSYSTEM_FW	0xc6000110
#define ABOX_LITE_HVC_REQUEST_FW_STAGE2_AP	0xc6000111
/* exynos-s2mpu.h: kernel-side error codes, for the log */
#define ABOX_LITE_S2MPU_ERR_NAME		0x1
#define ABOX_LITE_S2MPU_ERR_NOT_SUPPORTED	0x2
#define ABOX_LITE_S2MPU_ERR_FW_BIN_INFO		0x3
#define ABOX_LITE_S2MPU_ERR_PARAMETER		0x5
#define ABOX_LITE_S2MPU_ERR_NOT_INITIALIZED	0xe12e0001

/*
 * Read-only witnesses that the DSP cores stay off, logged before and after:
 * the cores' power bits (stock samsung,pmu_power = <0x36c0 1>, <0x3700 1>,
 * <0x3880 1>; abox_core.c abox_core_power() read-modify-writes them with
 * exynos_pmu_update()) and SYSREG_AUD 0x400, where the cores' standby bits
 * are (stock samsung,sys_standby = <0x400 0x10000000>, <0x400 0x20000000>,
 * <0x400 0x40080000>; abox_core.c abox_core_read_standby() reads it).
 */
static const unsigned int abox_lite_fw_pmu_core[] = { 0x36c0, 0x3700, 0x3880 };
#define ABOX_LITE_SYSREG_CA32_STATUS	0x0400

enum abox_lite_fw_state {
	ABOX_LITE_FW_NONE,		/* no HVC made in this boot (module life) */
	ABOX_LITE_FW_VERIFY_FAILED,
	ABOX_LITE_FW_VERIFIED,		/* verify returned 0, stage 2 not made */
	ABOX_LITE_FW_STAGE2_FAILED,
	ABOX_LITE_FW_STAGE2_DONE,
};

static DEFINE_MUTEX(abox_lite_fw_lock);
/* request_firmware failed once: not asked again in this module's life */
static bool abox_lite_fw_missing;
static enum abox_lite_fw_state abox_lite_fw_state;
static unsigned long abox_lite_fw_verify_ret;
static unsigned long abox_lite_fw_stage2_ret;

static const char *abox_lite_fw_err(unsigned long ret)
{
	switch (ret) {
	case 0:
		return "ok";
	case ABOX_LITE_S2MPU_ERR_NAME:
		return "invalid sub-system name";
	case ABOX_LITE_S2MPU_ERR_NOT_SUPPORTED:
		return "sub-system not supported";
	case ABOX_LITE_S2MPU_ERR_FW_BIN_INFO:
		return "invalid image base/size";
	case ABOX_LITE_S2MPU_ERR_PARAMETER:
		return "invalid parameter";
	case ABOX_LITE_S2MPU_ERR_NOT_INITIALIZED:
		return "S2MPU not initialised";
	case SMCCC_RET_NOT_SUPPORTED:
		return "call not supported by the hypervisor";
	default:
		return "hypervisor error (0x5106a was a rejected signature on the GPU)";
	}
}

static const char *abox_lite_fw_state_name(enum abox_lite_fw_state s)
{
	switch (s) {
	case ABOX_LITE_FW_NONE:
		return "none";
	case ABOX_LITE_FW_VERIFY_FAILED:
		return "verify failed";
	case ABOX_LITE_FW_VERIFIED:
		return "verified, no stage 2 yet";
	case ABOX_LITE_FW_STAGE2_FAILED:
		return "verified, stage 2 failed";
	case ABOX_LITE_FW_STAGE2_DONE:
		return "verified, stage 2 allowed";
	}
	return "?";
}

static void abox_lite_fw_witness(struct abox_lite *abox, const char *when)
{
	u32 pmu[ARRAY_SIZE(abox_lite_fw_pmu_core)] = { };
	unsigned int i;
	u32 standby;

	for (i = 0; i < ARRAY_SIZE(abox_lite_fw_pmu_core); i++) {
		abox_lite_trace(abox, "read PMU %#x: ABOX core %u power (read only)",
				abox_lite_fw_pmu_core[i], i);
		if (regmap_read(abox->pmu, abox_lite_fw_pmu_core[i], &pmu[i]))
			pmu[i] = ~0u;
	}
	standby = abox_lite_sysreg_read(abox, ABOX_LITE_SYSREG_CA32_STATUS);
	dev_info(abox->dev,
		 "fw: %s: core power PMU 0x36c0 %#x 0x3700 %#x 0x3880 %#x (bit 0 must stay 0), SYSREG_AUD 0x400 %#x\n",
		 when, pmu[0], pmu[1], pmu[2], standby);
	for (i = 0; i < ARRAY_SIZE(pmu); i++)
		if (pmu[i] != ~0u && (pmu[i] & BIT(0)))
			dev_err(abox->dev, "fw: %s: ABOX core %u power bit is SET\n",
				when, i);
}

/* Stage 3: abox_core.c abox_imgloader_verify_fw(), first call */
static unsigned long abox_lite_fw_hvc_verify(struct abox_lite *abox, size_t size)
{
	phys_addr_t base = abox->sram_phys + ABOX_LITE_FW_SRAM_OFFSET;
	size_t mem_size = ALIGN(size, SZ_4K);
	u64 id = ABOX_LITE_FW_HVC_ID(ABOX_LITE_FW_ID, ABOX_LITE_FW_SUBSYSTEM_IDX);
	struct arm_smccc_res res;

	dev_info(abox->dev,
		 "fw: stage 3: HVC %#x(%#llx, %pa, %#zx, %#zx): verify %s fw-id %u (subsystem index %u)\n",
		 ABOX_LITE_HVC_VERIFY_SUBSYSTEM_FW, id, &base, size, mem_size,
		 ABOX_LITE_FW_SUBSYSTEM, ABOX_LITE_FW_ID,
		 ABOX_LITE_FW_SUBSYSTEM_IDX);
	abox_lite_trace(abox, "HVC %#x verify", ABOX_LITE_HVC_VERIFY_SUBSYSTEM_FW);
	/* s2mpu exynos_s2mpu_verify_subsystem_fw(): exynos_hvc(fid, id, base, bin, mem) */
	arm_smccc_hvc(ABOX_LITE_HVC_VERIFY_SUBSYSTEM_FW, id, base, size,
		      mem_size, 0, 0, 0, &res);
	return res.a0;
}

/* Stage 4: abox_core.c abox_imgloader_verify_fw(), second call */
static unsigned long abox_lite_fw_hvc_stage2(struct abox_lite *abox)
{
	struct arm_smccc_res res;

	dev_info(abox->dev, "fw: stage 4: HVC %#x(%u): %s stage-2 access\n",
		 ABOX_LITE_HVC_REQUEST_FW_STAGE2_AP, ABOX_LITE_FW_SUBSYSTEM_IDX,
		 ABOX_LITE_FW_SUBSYSTEM);
	abox_lite_trace(abox, "HVC %#x stage 2", ABOX_LITE_HVC_REQUEST_FW_STAGE2_AP);
	/* s2mpu exynos_s2mpu_request_fw_stage2_ap(): exynos_hvc(fid, idx, 0, 0, 0) */
	arm_smccc_hvc(ABOX_LITE_HVC_REQUEST_FW_STAGE2_AP,
		      ABOX_LITE_FW_SUBSYSTEM_IDX, 0, 0, 0, 0, 0, 0, &res);
	return res.a0;
}

static void abox_lite_fw_do_stage2(struct abox_lite *abox)
{
	abox_lite_fw_stage2_ret = abox_lite_fw_hvc_stage2(abox);
	if (abox_lite_fw_stage2_ret) {
		abox_lite_fw_state = ABOX_LITE_FW_STAGE2_FAILED;
		dev_err(abox->dev, "fw: stage 4: HVC stage 2 returned %#lx (%s)\n",
			abox_lite_fw_stage2_ret,
			abox_lite_fw_err(abox_lite_fw_stage2_ret));
		return;
	}
	abox_lite_fw_state = ABOX_LITE_FW_STAGE2_DONE;
	dev_info(abox->dev,
		 "fw: stage 4: HVC stage 2 returned 0: %s stage-2 access allowed\n",
		 ABOX_LITE_FW_SUBSYSTEM);
}

/* Stage 2: abox_core_download_firmware() + abox_imgloader_mem_setup(), SRAM case */
static int abox_lite_fw_copy(struct abox_lite *abox, const struct firmware *fw)
{
	u8 want[SHA256_DIGEST_SIZE], got[SHA256_DIGEST_SIZE];
	void __iomem *dst = abox->sram + ABOX_LITE_FW_SRAM_OFFSET;
	size_t i;
	u8 *back;

	back = kvmalloc(fw->size, GFP_KERNEL);
	if (!back)
		return -ENOMEM;

	/* abox_core.c abox_core_download_firmware(): memset_io(sram_base, 0, SRAM_FIRMWARE_SIZE) */
	abox_lite_trace(abox, "clear SRAM %pa, %#llx bytes", &abox->sram_phys,
			(unsigned long long)abox->sram_size);
	memset_io(abox->sram, 0, abox->sram_size);
	/* abox_core.c abox_imgloader_mem_setup(): memcpy_toio(sram_base + offset, ...) */
	abox_lite_trace(abox, "copy %zu bytes to SRAM %pa + %#x", fw->size,
			&abox->sram_phys, ABOX_LITE_FW_SRAM_OFFSET);
	memcpy_toio(dst, fw->data, fw->size);
	/* Device memory: drain the writes before the read-back and the HVC */
	wmb();
	abox_lite_trace(abox, "read back %zu bytes of SRAM", fw->size);
	memcpy_fromio(back, dst, fw->size);

	sha256(fw->data, fw->size, want);
	sha256(back, fw->size, got);
	if (memcmp(want, got, sizeof(want))) {
		for (i = 0; i < fw->size - 1 && back[i] == fw->data[i]; i++)
			;
		dev_err(abox->dev,
			"fw: stage 2: SRAM read-back differs from the image (first at +%#zx: %#04x, want %#04x); sha256 %*phN\n",
			i, back[i], fw->data[i], SHA256_DIGEST_SIZE, got);
		kvfree(back);
		return -EIO;
	}
	kvfree(back);
	dev_info(abox->dev,
		 "fw: stage 2: %zu bytes in SRAM %pa + %#x (rest of the %#llx-byte SRAM cleared), read back, sha256 matches\n",
		 fw->size, &abox->sram_phys, ABOX_LITE_FW_SRAM_OFFSET,
		 (unsigned long long)abox->sram_size);
	return 0;
}

/**
 * abox_lite_fw_enable - the firmware stages, from the core's runtime resume
 * @abox: the core, with the AUD domain on, clocks on, pads released and the
 *	SFR state written (steps 1-5 of abox_lite_runtime_resume())
 *
 * Never fails the enable: the DSP-less data path does not depend on it.
 */
void abox_lite_fw_enable(struct abox_lite *abox)
{
	struct device *dev = abox->dev;
	u8 digest[SHA256_DIGEST_SIZE];
	const struct firmware *fw;
	unsigned int stop;
	int err;

	if (!READ_ONCE(fw_verify))
		return;
	stop = READ_ONCE(fw_stop_after);
	if (stop < 1 || stop > 4)
		stop = 4;

	mutex_lock(&abox_lite_fw_lock);

	if (abox_lite_fw_missing)
		goto out;

	if (abox_lite_fw_state != ABOX_LITE_FW_NONE) {
		if (abox_lite_fw_state == ABOX_LITE_FW_VERIFIED && stop >= 4) {
			dev_info(dev,
				 "fw: verify already made in this boot (returned 0); SRAM left alone, stage 2 now\n");
			abox_lite_fw_witness(abox, "before stage 2");
			abox_lite_fw_do_stage2(abox);
			abox_lite_fw_witness(abox, "after stage 2");
		} else {
			dev_info(dev,
				 "fw: already done in this boot: %s (verify %#lx, stage 2 %#lx); not touching SRAM or the hypervisor again (reboot to repeat)\n",
				 abox_lite_fw_state_name(abox_lite_fw_state),
				 abox_lite_fw_verify_ret, abox_lite_fw_stage2_ret);
		}
		goto out;
	}

	if (!abox->sram) {
		dev_err(dev, "fw: no \"sram\" reg in the device tree: firmware stages skipped\n");
		goto out;
	}

	dev_info(dev, "fw: stages 1..%u for %s (the DSP cores are never powered)\n",
		 stop, ABOX_LITE_FW_NAME);

	/* Stage 1: abox_core.c abox_core_load_firmware(): request_firmware_direct() */
	err = request_firmware_direct(&fw, ABOX_LITE_FW_NAME, dev);
	if (err) {
		dev_err(dev, "fw: stage 1: cannot load %s: %d (copy it to /lib/firmware; r0s-audio-fw-extract.sh); not trying again: playback works, capture DMA writes will fault at the AUD S2MPU\n",
			ABOX_LITE_FW_NAME, err);
		abox_lite_fw_missing = true;
		goto out;
	}
	sha256(fw->data, fw->size, digest);
	dev_info(dev, "fw: stage 1: %s, %zu bytes (%#zx), sha256 %*phN\n",
		 ABOX_LITE_FW_NAME, fw->size, fw->size, SHA256_DIGEST_SIZE, digest);
	/*
	 * exynos-s2mpu.h: the binary size must be a multiple of 4 for the
	 * signature check; abox.h SRAM_FIRMWARE_SIZE = 0x40000
	 * (CONFIG_SND_SOC_SAMSUNG_ABOX_SRAM_SIZE, s5e9925_defconfig).
	 */
	if (!fw->size || fw->size % 4 ||
	    ABOX_LITE_FW_SRAM_OFFSET + fw->size > abox->sram_size) {
		dev_err(dev, "fw: stage 1: %zu bytes do not fit the %#llx-byte SRAM or are not a multiple of 4\n",
			fw->size, (unsigned long long)abox->sram_size);
		goto release;
	}
	if (stop == 1) {
		dev_info(dev, "fw: stopped after stage 1 (fw_stop_after=1)\n");
		goto release;
	}

	abox_lite_fw_witness(abox, "before the copy");
	err = abox_lite_fw_copy(abox, fw);
	if (err)
		goto release;
	if (stop == 2) {
		dev_info(dev, "fw: stopped after stage 2 (fw_stop_after=2)\n");
		goto release;
	}

	/* From here on this boot's one verify is spent, whatever it returns */
	abox_lite_fw_verify_ret = abox_lite_fw_hvc_verify(abox, fw->size);
	if (abox_lite_fw_verify_ret) {
		abox_lite_fw_state = ABOX_LITE_FW_VERIFY_FAILED;
		dev_err(dev, "fw: stage 3: HVC verify returned %#lx (%s); no stage 2\n",
			abox_lite_fw_verify_ret,
			abox_lite_fw_err(abox_lite_fw_verify_ret));
		abox_lite_fw_witness(abox, "after the verify");
		goto release;
	}
	abox_lite_fw_state = ABOX_LITE_FW_VERIFIED;
	dev_info(dev, "fw: stage 3: HVC verify returned 0: %s fw-id %u verified\n",
		 ABOX_LITE_FW_SUBSYSTEM, ABOX_LITE_FW_ID);
	if (stop == 3) {
		abox_lite_fw_witness(abox, "after the verify");
		dev_info(dev, "fw: stopped after stage 3 (fw_stop_after=3); a later enable with fw_stop_after=4 makes the stage-2 call alone\n");
		goto release;
	}

	abox_lite_fw_do_stage2(abox);
	abox_lite_fw_witness(abox, "after stage 2");

release:
	release_firmware(fw);
out:
	mutex_unlock(&abox_lite_fw_lock);
}

/**
 * abox_lite_fw_probe - map the SRAM window; no hardware access
 * @abox: the core
 * @pdev: its platform device; reg "sram" is optional
 *
 * Stock DT abox@18c50000 reg "sram" = <0x02100000 0x40000>, mapped by
 * abox.c samsung_abox_probe() (devm_get_request_ioremap(pdev, "sram", ...)).
 */
/* For abox-lite-cpu.c: the state of this boot's hand-off, for its log */
const char *abox_lite_fw_status(void)
{
	if (abox_lite_fw_missing)
		return "no image";
	if (!READ_ONCE(fw_verify) && abox_lite_fw_state == ABOX_LITE_FW_NONE)
		return "off";
	return abox_lite_fw_state_name(abox_lite_fw_state);
}

bool abox_lite_fw_verified(void)
{
	return abox_lite_fw_state == ABOX_LITE_FW_VERIFIED ||
	       abox_lite_fw_state == ABOX_LITE_FW_STAGE2_DONE ||
	       abox_lite_fw_state == ABOX_LITE_FW_STAGE2_FAILED;
}

int abox_lite_fw_probe(struct abox_lite *abox, struct platform_device *pdev)
{
	struct resource *res;

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sram");
	if (!res)
		return 0;
	abox->sram = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(abox->sram)) {
		int err = PTR_ERR(abox->sram);

		abox->sram = NULL;
		return err;
	}
	abox->sram_phys = res->start;
	abox->sram_size = resource_size(res);
	return 0;
}
