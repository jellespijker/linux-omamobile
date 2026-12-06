/* SPDX-License-Identifier: MIT */
/*
 * Samsung Xclipse 920 (Exynos 2200, "VANGOGH_LITE" in the vendor driver):
 * chip identity, IP table and the staged bring-up switch.
 *
 * The chip is a GC 10.3 (RDNA2) graphics core without the rest of an AMD
 * SoC: no IP discovery table, no VRAM, no SDMA, PSP, SMU, VCN or display
 * engine, no PCIe (it is a platform device, see amdgpu_platform.c). The
 * vendor driver is Samsung's sgpu, a fork of 5.10-era amdgpu
 * (drivers/gpu/drm/samsung/sgpu/ in the SM-S901B kernel source, "sgpu"
 * below). Mainline's GC 10.3.1 (Van Gogh) path matches its register map
 * (sgpu builds against gc_10_4_0_offset.h; the registers mainline moves for
 * 10.3.1, such as SPI_CONFIG_CNTL and VGT_*_RING_SIZE, sit at the Van Gogh
 * offsets there), so the chip reports GC 10.3.1 and only the differences
 * are ported, each guarded by amdgpu_is_xclipse() (amdgpu.h).
 */
#ifndef __XCLIPSE_H__
#define __XCLIPSE_H__

#include <linux/types.h>

struct amdgpu_device;
struct amdgpu_ip_block_version;
struct amdgpu_ring;
struct clk;

/* GC version reported to the driver and to user space (UAPI.md S3.2) */
#define XCLIPSE_GC_IP_VERSION		IP_VERSION(10, 3, 1)

/*
 * GRBM_CHIP_REVISION layout (sgpu amdgpu.h, MGFX_* macros):
 * [31:24] generation, [23:16] model (0x60 "Premium"), [15:8] EVT, [7:0] minor
 */
#define XCLIPSE_GCR_GEN(gcr)		(((gcr) >> 24) & 0xff)
#define XCLIPSE_GCR_MODEL(gcr)		(((gcr) >> 16) & 0xff)
#define XCLIPSE_GCR_EVT(gcr)		(((gcr) >> 8) & 0xff)
#define XCLIPSE_GCR_MINOR(gcr)		((gcr) & 0xff)
/* sgpu amdgpu.h: AMDGPU_IS_MGFX0() */
#define XCLIPSE_IS_MGFX0(gcr)		(XCLIPSE_GCR_MODEL(gcr) == 0x60 && \
					 XCLIPSE_GCR_GEN(gcr) == 0)
/* sgpu amdgpu.h: AMDGPU_IS_MGFX0_EVT1() (EVT1.0 only, minor 0) */
#define XCLIPSE_IS_MGFX0_EVT1_0(gcr)	(XCLIPSE_IS_MGFX0(gcr) && \
					 XCLIPSE_GCR_EVT(gcr) == 2 && \
					 XCLIPSE_GCR_MINOR(gcr) == 0)

/*
 * Staged bring-up (amdgpu.xclipse_stop_after=N): probe stops with -ECANCELED
 * right after stage N and unwinds. 0 (default) runs to the end.
 */
enum xclipse_stage {
	XCLIPSE_STAGE_MMIO = 1,		/* MGCG, RSMU release, GRBM_CHIP_REVISION */
	XCLIPSE_STAGE_FW = 2,		/* firmware in the TMR, RLC started */
	XCLIPSE_STAGE_RINGS = 3,	/* GFX and compute queues mapped */
	XCLIPSE_STAGE_TESTS = 4,	/* ring and IB tests passed */
};

int xclipse_stage_done(struct amdgpu_device *adev, enum xclipse_stage stage);

/* amdgpu_device.c, amdgpu_device_ip_early_init(): the IP table */
int xclipse_set_ip_blocks(struct amdgpu_device *adev);

/* gfx_v10_0.c early_init: S4 load without any GC access (GC in reset) */
int xclipse_load_firmware(struct amdgpu_device *adev);

/* gfx_v10_0.c, after the RLC start: read GRBM_CHIP_REVISION and derive family/external_rev (UAPI.md) */
int xclipse_identify(struct amdgpu_device *adev);

/* xclipse_ih.c */
extern const struct amdgpu_ip_block_version xclipse_ih_ip_block;
void xclipse_ih_debugfs_init(struct amdgpu_device *adev);

/* amdgpu_job.c timeout handler: true if handled (no GPU reset exists) */
struct amdgpu_job;
bool xclipse_job_timedout(struct amdgpu_ring *ring, struct amdgpu_job *job);

/* gfx_v10_0.c: halt the CP (ME, PFP, MEC) */
void gfx_v10_0_xclipse_halt_cp(struct amdgpu_device *adev);
/* gfx_v10_0.c: one-wave compute dispatch on @ring that stores @magic */
int gfx_v10_0_xclipse_dispatch_test(struct amdgpu_ring *ring, u32 magic,
				    long timeout_ms);
/* gfx_v10_0.c: ns for an IB of n WRITE_DATA packets on the GFX ring */
s64 gfx_v10_0_xclipse_time_ib(struct amdgpu_device *adev, unsigned int n);

/* G3D clock: boot level and the debugfs knob */
void xclipse_clk_init(struct amdgpu_device *adev);
struct clk *xclipse_clk_get(void);
void xclipse_debugfs_init(struct amdgpu_device *adev);

/* xclipse.c: MGCG setting in the G3D sysreg, first write after power-on */
int xclipse_sysreg_mgcg(struct amdgpu_device *adev);

/*
 * gfx_v10_0.c: firmware start SMC and the settings after it, on runtime
 * resume. @cold: the power domain was really off, so the GC is in reset
 * and must not be read before the SMC has started it.
 */
int gfx_v10_0_xclipse_runtime_boot(struct amdgpu_device *adev, bool cold,
				   unsigned int tries);

/* amdgpu_xclipse_pm.c: busy accounting, devfreq, runtime PM (WS-D) */
struct xclipse_pm;
/* steps of a runtime resume, timed by xclipse_pm_mark() */
enum xclipse_pm_step {
	XCLIPSE_PM_T_MGCG,	/* sysreg MGCG write */
	XCLIPSE_PM_T_BOOT,	/* firmware start SMC, RLC autoload, ACEM */
	XCLIPSE_PM_T_PHASE1,	/* COMMON, GMC, IH resume */
	XCLIPSE_PM_T_PHASE2,	/* GFX resume (CP, rings, ring tests), fences */
	XCLIPSE_PM_T_LATE,	/* amdgpu_device_ip_late_init() */
	XCLIPSE_PM_T_DONE,	/* the rest of amdgpu_device_resume() */
	XCLIPSE_PM_T_COUNT,
};
void xclipse_pm_mark(struct amdgpu_device *adev, enum xclipse_pm_step step);
int xclipse_pm_job_get(struct amdgpu_device *adev);
void xclipse_pm_job_put(struct amdgpu_device *adev);
int xclipse_pm_init(struct amdgpu_device *adev);
void xclipse_pm_fence_emitted(struct amdgpu_ring *ring);
void xclipse_pm_fence_signaled(struct amdgpu_ring *ring, u32 seq);
void xclipse_pm_devfreq_init(struct amdgpu_device *adev);
void xclipse_pm_debugfs_init(struct amdgpu_device *adev);
bool xclipse_pm_runtime_wanted(struct amdgpu_device *adev);
unsigned int xclipse_pm_runtime_delay_ms(void);
int xclipse_pm_runtime_suspend(struct amdgpu_device *adev);
int xclipse_pm_runtime_resume(struct amdgpu_device *adev);
int xclipse_pm_system_suspend(struct amdgpu_device *adev);
int xclipse_pm_system_resume(struct amdgpu_device *adev);

#endif /* __XCLIPSE_H__ */
