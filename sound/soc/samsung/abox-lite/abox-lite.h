/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * ABOX (Exynos2200, ABOX 4.0.1) driven by the AP without the DSP firmware:
 * the interface between the ABOX core and its DMA and UAIF components
 * (contract S3 of device/r0s/audio/SPEC.md in the omamobile repository).
 *
 * The core is the driver of the "samsung,exynos2200-abox" node. It owns the
 * register map of the node's "sfr" window, the AUD power domain (runtime PM
 * on its own device) and the fixed routes; it creates its children's
 * devices. A child ("samsung,exynos2200-abox-rdma", "-wdma", "-uaif") maps
 * nothing itself: it takes the core with abox_lite_from_child() and writes
 * its registers through abox_lite_regmap() at the offset of its block, which
 * abox_lite_child_offset() reads from the child's reg (block base minus the
 * sfr base: RDMA n at 0x1000 + 0x100 n, WDMA n at 0x3000 + 0x100 n, UAIF n at
 * 0x0c00 + 0x20 n; vendor sound/soc/samsung/abox/abox_soc_4.h).
 *
 * DMA buffers are allocated on abox_lite_dma_dev(), the core's device,
 * whose DMA window is the 32-bit one of soc@0 (SPEC S9, phase 1): a
 * buffer's DMA address is what goes into RDMA/WDMA BUF_STR.
 */

#ifndef __SND_SOC_SAMSUNG_ABOX_LITE_H
#define __SND_SOC_SAMSUNG_ABOX_LITE_H

#include <linux/types.h>

struct abox_lite;
struct device;
struct regmap;

/*
 * Interrupt numbers of the ABOX GIC for a DMA engine (vendor abox_soc_4.h,
 * IRQ list of 4.0.1): RDMA n buffer empty and WDMA n buffer full. Used only
 * once the ABOX GIC is driven (SPEC S7); until then periods are timed.
 */
#define ABOX_LITE_GIC_IRQ_RDMA_BUF_EMPTY(n)	(52 + (n))
#define ABOX_LITE_GIC_IRQ_WDMA_BUF_FULL(n)	(76 + (n))

/* Sample stream format at a route's ends */
struct abox_lite_fmt {
	unsigned int rate;	/* Hz, 48000 for the fixed routes */
	unsigned int channels;	/* 1..8 */
	unsigned int width;	/* bits per sample: 16, 24 or 32 */
	bool packed;		/* 24-bit samples packed in 3 bytes */
};

/**
 * abox_lite_from_child() - the ABOX core of a child component
 * @child: device of an RDMA, WDMA or UAIF node under the ABOX node
 *
 * Return: the core, or ERR_PTR(-EPROBE_DEFER) while the core is not bound.
 */
struct abox_lite *abox_lite_from_child(struct device *child);

/**
 * abox_lite_child_offset() - offset of a child's block in the sfr window
 * @abox: the core
 * @child: device of an RDMA, WDMA or UAIF node under the ABOX node
 *
 * Return: the offset (>= 0), or a negative error code if the child's reg is
 * not inside the core's sfr window.
 */
int abox_lite_child_offset(struct abox_lite *abox, struct device *child);

/**
 * abox_lite_regmap() - the register map of the ABOX sfr window
 * @abox: the core
 *
 * 32-bit registers at their offsets from the window's base. Accesses are
 * valid only while the core is runtime-resumed (pm_runtime_resume_and_get()
 * on the core's device, abox_lite_dma_dev()).
 */
struct regmap *abox_lite_regmap(struct abox_lite *abox);

/**
 * abox_lite_dma_dev() - the device to allocate DMA buffers on and to keep
 *			 runtime-resumed while the hardware is in use
 * @abox: the core
 */
struct device *abox_lite_dma_dev(struct abox_lite *abox);

/**
 * abox_lite_route_playback() - connect an RDMA to a UAIF
 * @abox: the core
 * @rdma: RDMA index (0 for the fixed route)
 * @sifs: SIFS index (0 for the fixed route, the mixer)
 * @uaif: UAIF index (1 for the fixed route, the amplifiers)
 * @fmt: format of the stream between the RDMA and the UAIF
 *
 * Programs SPUS (the RDMA's FC_SRC, MIXP_FORMAT, the SIFS channel control),
 * ROUTE_CTRL0 (the UAIF's speaker source) and clears the SIFS counter, with
 * ASRC off (vendor abox_cmpnt.c, abox.c: abox_cleanup_sifs_cnt_val). Does
 * not start the RDMA or the UAIF.
 *
 * Return: 0 or a negative error code.
 */
int abox_lite_route_playback(struct abox_lite *abox, unsigned int rdma,
			     unsigned int sifs, unsigned int uaif,
			     const struct abox_lite_fmt *fmt);

/**
 * abox_lite_unroute_playback() - undo abox_lite_route_playback()
 * @abox: the core
 * @rdma: RDMA index given to abox_lite_route_playback()
 * @sifs: SIFS index given to abox_lite_route_playback()
 * @uaif: UAIF index given to abox_lite_route_playback()
 */
void abox_lite_unroute_playback(struct abox_lite *abox, unsigned int rdma,
				unsigned int sifs, unsigned int uaif);

/**
 * abox_lite_route_capture() - connect a UAIF to a WDMA
 * @abox: the core
 * @uaif: UAIF index (6 for the fixed route, the Serial LIF)
 * @nsrc: NSRC index (0 for the fixed route)
 * @wdma: WDMA index (0 for the fixed route)
 * @fmt: format of the stream between the UAIF and the WDMA
 *
 * Programs ROUTE_CTRL3..5 (the NSRC's source), SPUM (the NSRC's FC, the
 * SIFM channel control) and the WDMA selection, with ASRC off. Does not
 * start the UAIF or the WDMA.
 *
 * Return: 0 or a negative error code.
 */
int abox_lite_route_capture(struct abox_lite *abox, unsigned int uaif,
			    unsigned int nsrc, unsigned int wdma,
			    const struct abox_lite_fmt *fmt);

/**
 * abox_lite_unroute_capture() - undo abox_lite_route_capture()
 * @abox: the core
 * @uaif: UAIF index given to abox_lite_route_capture()
 * @nsrc: NSRC index given to abox_lite_route_capture()
 * @wdma: WDMA index given to abox_lite_route_capture()
 */
void abox_lite_unroute_capture(struct abox_lite *abox, unsigned int uaif,
			       unsigned int nsrc, unsigned int wdma);

#endif /* __SND_SOC_SAMSUNG_ABOX_LITE_H */
