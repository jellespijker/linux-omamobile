/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * ABOX 4.0.1 (Exynos2200) registers used by the AP-driven data path.
 *
 * Only the registers this driver touches. Every offset and field cites the
 * vendor kernel for s5e9925, sound/soc/samsung/abox/abox_soc_4.h ("soc_4.h"
 * below, the "> 4.0.0" branches, CONFIG_SND_SOC_SAMSUNG_ABOX_VERSION =
 * 0x40001), and the vendor helpers that compute per-instance places:
 * ABOX_SFR_FLD() in abox_soc.h places field x of a packed register at
 * reg + (x / fields_per_register) * 4, bit (x * width) % 32.
 */

#ifndef __SND_SOC_SAMSUNG_ABOX_LITE_REGS_H
#define __SND_SOC_SAMSUNG_ABOX_LITE_REGS_H

#include <linux/bits.h>

/* System (soc_4.h:18-31) */
#define ABOX_LITE_VERSION		0x0004	/* bits 31:8 version */
#define ABOX_LITE_SYSPOWER_CTRL		0x0010	/* bit 0: DRAM/system power request */
#define ABOX_LITE_SYSPOWER_STATUS	0x0014	/* bit 0: granted */
#define ABOX_LITE_SYSPOWER_BIT		BIT(0)	/* soc_4.h:46-56 */
#define ABOX_LITE_DYN_CLOCK_OFF		0x0030
#define ABOX_LITE_DYN_CLOCK_OFF1	0x0034
#define ABOX_LITE_DYN_CLOCK_OFF2	0x0038
#define ABOX_LITE_QCHANNEL_DISABLE	0x0048	/* one bit per enum qchannel */
/* enum qchannel (abox.h:322-340): ABOX_BCLK_UAIF0 = 2 ... ABOX_BCLK_UAIF6 = 8 */
#define ABOX_LITE_QCH_BCLK_UAIF(n)	BIT(2 + (n))
#define ABOX_LITE_QCH_ACLK		BIT(1)	/* ABOX_ACLK */
#define ABOX_LITE_QCH_XCLK(n)		BIT(18 + (n))	/* ABOX_XCLK0..2 */
#define ABOX_LITE_QCH_CCLK_ACP		BIT(21)	/* ABOX_CCLK_ACP */
#define ABOX_LITE_IP_INDEX		0x0000
#define ABOX_LITE_SYSTEM_CONFIG0	0x0020	/* soc_4.h:22-25, never written by the AP */
#define ABOX_LITE_SYSTEM_CONFIG1	0x0024
#define ABOX_LITE_REMAP_MASK		0x0028
#define ABOX_LITE_REMAP_ADDR		0x002c
#define ABOX_LITE_TICK_DIV_RATIO	0x0050	/* soc_4.h:30, never written by the AP */
#define ABOX_LITE_TICK_GEN		0x0054	/* soc_4.h:31, never written by the AP */

/*
 * Routing (soc_4.h:32-40, 67-107): ROUTE_UAIF_SPK, 8 bits per UAIF from
 * ROUTE_CTRL0 (value k + 1 = SIFS k, abox_cmpnt.c uaif_spkx_texts);
 * ROUTE_NSRC, 8 bits per NSRC from ROUTE_CTRL3 (value 0x8 + n = UAIF n,
 * abox_cmpnt.c nsrcx_values); NSRC connection type, 1 bit per NSRC.
 */
#define ABOX_LITE_ROUTE_CTRL0		0x0060
#define ABOX_LITE_ROUTE_CTRL1		0x0064
#define ABOX_LITE_ROUTE_CTRL3		0x0070
#define ABOX_LITE_ROUTE_CTRL4		0x0074
#define ABOX_LITE_ROUTE_CTRL5		0x0078
#define ABOX_LITE_ROUTE_CTRL_CONNECT	0x0080
#define ABOX_LITE_ROUTE_UAIF_SPK(u)	(ABOX_LITE_ROUTE_CTRL0 + ((u) / 4) * 4)
#define ABOX_LITE_ROUTE_UAIF_SPK_SHIFT(u) (((u) % 4) * 8)
#define ABOX_LITE_ROUTE_UAIF_SPK_MASK(u) (GENMASK(3, 0) << ABOX_LITE_ROUTE_UAIF_SPK_SHIFT(u))
#define ABOX_LITE_ROUTE_NSRC(n)		(ABOX_LITE_ROUTE_CTRL3 + ((n) / 4) * 4)
#define ABOX_LITE_ROUTE_NSRC_SHIFT(n)	(((n) % 4) * 8)
#define ABOX_LITE_ROUTE_NSRC_MASK(n)	(GENMASK(4, 0) << ABOX_LITE_ROUTE_NSRC_SHIFT(n))
#define ABOX_LITE_ROUTE_NSRC_UAIF(u)	(0x8 + (u))
#define ABOX_LITE_NSRC_CONNECTION(n)	BIT(n)

/*
 * SPUS, the playback router (soc_4.h:117-283). FC_SRC: 16 bits per RDMA
 * from FC0: ASRC bit 0, OUT bits 4:1 (SIFS0 = 0x1, SIFS k = 2k,
 * abox_cmpnt.c SPUS_OUT()), IN bits 6:5 (0 = RDMA), USG/BQF/DRC/DSG 7-10.
 */
#define ABOX_LITE_SPUS_CTRL_FC0		0x0200
#define ABOX_LITE_SPUS_FC_SRC(r)	(ABOX_LITE_SPUS_CTRL_FC0 + ((r) / 2) * 4)
#define ABOX_LITE_SPUS_FC_SHIFT(r)	(((r) % 2) * 16)
#define ABOX_LITE_SPUS_FC_MASK(r)	(GENMASK(15, 0) << ABOX_LITE_SPUS_FC_SHIFT(r))
#define ABOX_LITE_SPUS_FC_OUT(sifs)	(((sifs) ? ((sifs) << 1) : 0x1) << 1)
/* SIFS_OUT_SEL k (k >= 1): 8 bits, RDMA feeding mux SIFS k (soc_4.h:178-183, 284-285) */
#define ABOX_LITE_SPUS_CTRL_SIFS_SEL0	0x0240
#define ABOX_LITE_SPUS_SIFS_OUT_SEL(k)	(ABOX_LITE_SPUS_CTRL_SIFS_SEL0 + (((k) - 1) / 4) * 4)
#define ABOX_LITE_SPUS_SIFS_OUT_SEL_SHIFT(k) ((((k) - 1) % 4) * 8)
#define ABOX_LITE_SPUS_SIFS_OUT_SEL_MASK(k) (GENMASK(3, 0) << ABOX_LITE_SPUS_SIFS_OUT_SEL_SHIFT(k))
/* MIXP format 4:0, STMIX format 20:16 (soc_4.h:200-206) */
#define ABOX_LITE_SPUS_MIXP_FORMAT	0x0260
#define ABOX_LITE_MIXP_FORMAT_SHIFT	0
#define ABOX_LITE_STMIX_FORMAT_SHIFT	16
/* SIFS channel control: 8 bits per SIFS, CH_NUM 2:0, EN 3 (soc_4.h:207-215) */
#define ABOX_LITE_SPUS_SIFS_CH_CTRL0	0x0264
#define ABOX_LITE_SPUS_SIFS_CH_CTRL1	0x0268
#define ABOX_LITE_SPUS_SIFS_CH_NUM(k)	(ABOX_LITE_SPUS_SIFS_CH_CTRL0 + ((k) / 4) * 4)
#define ABOX_LITE_SPUS_SIFS_CH_SHIFT(k)	(((k) % 4) * 8)
#define ABOX_LITE_SPUS_SIFS_CH_MASK(k)	(GENMASK(3, 0) << ABOX_LITE_SPUS_SIFS_CH_SHIFT(k))
/* SIFS count value: one register per SIFS, bits 23:0 (soc_4.h:136-142, 251-256) */
#define ABOX_LITE_SPUS_SIFS_CNT(k)	(0x02a0 + (k) * 4)
#define ABOX_LITE_SIFS_CNT_MASK		GENMASK(23, 0)
/* Flush (soc_4.h:131, 216-235; abox.c: abox_cleanup_spus_flush()) */
#define ABOX_LITE_SPUS_CTRL_FLUSH	0x0270
#define ABOX_LITE_MIXP_LD_FLUSH		BIT(29)
#define ABOX_LITE_MIXP_FLUSH		BIT(28)
#define ABOX_LITE_STMIX_LD_FLUSH	BIT(13)
#define ABOX_LITE_STMIX_FLUSH		BIT(12)
#define ABOX_LITE_SIFS_FLUSH(k)		BIT((k) - 1)	/* k = 1..6 */
/* DUMMY_START controls (soc_4.h:143, 257-272) */
#define ABOX_LITE_SPUS_LATENCY_CTRL0	0x02d0

/* SPUS SRAM banks (soc_4.h:298-317, 425-432): SIZE 29:20, STR 13:4 */
#define ABOX_LITE_SPUS_SBANK_RDMA(r)	(0x0300 + (r) * 4)
#define ABOX_LITE_SPUS_SBANK_ASRC(a)	(0x0340 + (a) * 4)
#define ABOX_LITE_SPUS_SBANK_MIXP	0x0380
#define ABOX_LITE_SPUS_SBANK_SIDETONE	0x0390
#define ABOX_LITE_SPUS_SBANK_STMIX	0x0394
#define ABOX_LITE_SPUS_SBANK_USG	0x03a0
#define ABOX_LITE_SPUS_SBANK_BQF	0x03b0
#define ABOX_LITE_SPUS_SBANK_DRC	0x03c0
#define ABOX_LITE_SPUS_SBANK_DSG	0x03d0

/*
 * SPUM, the capture router (soc_4.h:321-403). FC_NSRC: 16 bits per NSRC
 * from FC0: ASRC bit 0, OUT bit 3 (0 = WDMA of the same index, 1 = SIFMS;
 * abox_cmpnt.c sifmx_texts). SIFM channel control as SIFS.
 */
#define ABOX_LITE_SPUM_CTRL_FC0		0x0400
#define ABOX_LITE_SPUM_FC_NSRC(n)	(ABOX_LITE_SPUM_CTRL_FC0 + ((n) / 2) * 4)
#define ABOX_LITE_SPUM_FC_SHIFT(n)	(((n) % 2) * 16)
#define ABOX_LITE_SPUM_FC_MASK(n)	(GENMASK(15, 0) << ABOX_LITE_SPUM_FC_SHIFT(n))
#define ABOX_LITE_SPUM_SIFM_CH_CTRL0	0x0464
#define ABOX_LITE_SPUM_SIFM_CH_NUM(n)	(ABOX_LITE_SPUM_SIFM_CH_CTRL0 + ((n) / 4) * 4)
#define ABOX_LITE_SPUM_SIFM_CH_SHIFT(n)	(((n) % 4) * 8)
#define ABOX_LITE_SPUM_SIFM_CH_MASK(n)	(GENMASK(3, 0) << ABOX_LITE_SPUM_SIFM_CH_SHIFT(n))
/* SPUM SRAM banks (soc_4.h:404-420) */
#define ABOX_LITE_SPUM_SBANK_NSRC(n)	(0x0500 + (n) * 4)
#define ABOX_LITE_SPUM_SBANK_ASRC(a)	(0x0540 + (a) * 4)
#define ABOX_LITE_SPUM_SBANK_USG	0x05a0
#define ABOX_LITE_SPUM_SBANK_BQF	0x05b0
#define ABOX_LITE_SPUM_SBANK_DRC	0x05c0
#define ABOX_LITE_SPUM_SBANK_DSG	0x05d0

/* Sidetone control (soc_4.h:985, 1019-1059) */
#define ABOX_LITE_SIDETONE_CTRL		0xb000
#define ABOX_LITE_SDTN_OUT_BITWIDTH	GENMASK(6, 5)	/* width / 8 - 1 */

/*
 * UAIF, relative to the UAIF's block (0x0c00 + 0x20 n on 4.0.1;
 * soc_4.h:434-566).
 */
#define ABOX_LITE_UAIF_CTRL0		0x00
#define ABOX_LITE_UAIF_CTRL1		0x04
#define ABOX_LITE_UAIF_CTRL2		0x08
#define ABOX_LITE_UAIF_STATUS		0x1c	/* 4.0.1: ERROR_OF_MIC 1, ERROR_OF_SPK 0 */
/* CTRL0 */
#define ABOX_LITE_START_FIFO_DIFF_MIC	GENMASK(31, 28)
#define ABOX_LITE_START_FIFO_DIFF_SPK	GENMASK(27, 24)
#define ABOX_LITE_START_FIFO_SIZE_MIC	GENMASK(23, 20)
#define ABOX_LITE_START_FIFO_SIZE_SPK	GENMASK(19, 16)
#define ABOX_LITE_DATA_MODE		BIT(4)
#define ABOX_LITE_IRQ_MODE		BIT(3)
#define ABOX_LITE_MODE_MASTER		BIT(2)
#define ABOX_LITE_MIC_ENABLE		BIT(1)
#define ABOX_LITE_SPK_ENABLE		BIT(0)
/* CTRL1 */
#define ABOX_LITE_UAIF_FORMAT		GENMASK(28, 24)
#define ABOX_LITE_BCLK_POLARITY		BIT(23)
#define ABOX_LITE_WS_MODE_DSP		BIT(22)
#define ABOX_LITE_WS_POLAR		BIT(21)
#define ABOX_LITE_SLOT_MAX		GENMASK(20, 18)
#define ABOX_LITE_SBIT_MAX		GENMASK(17, 12)
#define ABOX_LITE_VALID_STR		GENMASK(11, 6)
#define ABOX_LITE_VALID_END		GENMASK(5, 0)

/*
 * RDMA / WDMA, relative to the engine's block (RDMA 0x1000 + 0x100 n,
 * WDMA 0x3000 + 0x100 n; soc_4.h:602-834).
 */
#define ABOX_LITE_DMA_CTRL		0x00
#define ABOX_LITE_DMA_BUF_CTRL		0x04	/* BUF_UPDATE / RESTART bit 0 */
#define ABOX_LITE_DMA_BUF_STR		0x08
#define ABOX_LITE_DMA_BUF_END		0x0c
#define ABOX_LITE_DMA_BUF_OFFSET	0x10
#define ABOX_LITE_DMA_STR_POINT		0x14
#define ABOX_LITE_DMA_VOL_FACTOR	0x18
#define ABOX_LITE_DMA_BIT_CTRL		0x24
#define ABOX_LITE_DMA_SBANK_LIMIT	0x20
#define ABOX_LITE_DMA_RAW_CNT		0x2c
#define ABOX_LITE_DMA_STATUS		0x30
#define ABOX_LITE_DMA_STATUS_ADD	0x38	/* current address 30:0 */
#define ABOX_LITE_DMA_BLOCK_SIZE	0x100
/* CTRL */
#define ABOX_LITE_DMA_AXCACHE		GENMASK(31, 28)
#define ABOX_LITE_DMA_BURST_LEN		GENMASK(22, 19)
#define ABOX_LITE_DMA_FUNC		GENMASK(18, 16)
#define ABOX_LITE_DMA_AUTO_FADE_IN	BIT(15)
#define ABOX_LITE_DMA_PACKED		BIT(14)
#define ABOX_LITE_DMA_FORMAT		GENMASK(12, 8)	/* WIDTH 12:11, CHANNELS 10:8 */
#define ABOX_LITE_DMA_DUMMY_START	BIT(1)
#define ABOX_LITE_DMA_ENABLE		BIT(0)
/* AXCACHE defaults (soc_4.h:1814-1818) */
#define ABOX_LITE_RDMA_AXCACHE_DEFAULT	0xb	/* bufferable, RW allocate */
#define ABOX_LITE_WDMA_AXCACHE_DEFAULT	0x7	/* cacheable, RW allocate */
/* BUF_* address fields 31:4, BUF_OFFSET 15:4 */
#define ABOX_LITE_DMA_ADDR_MASK		GENMASK(31, 4)
#define ABOX_LITE_DMA_PERIOD_MASK	GENMASK(15, 4)
/* VOL_FACTOR 23:0, unity = 1 << 23 (abox_soc_4.c reg_default_evt1) */
#define ABOX_LITE_DMA_VOL_UNITY		BIT(23)
/* BIT_CTRL: DST_BIT_WIDTH 17:16 = width / 8 - 1 (abox_dma.c abox_dma_set_dst_bit_width) */
#define ABOX_LITE_DMA_DST_BIT_WIDTH	GENMASK(17, 16)
/* STATUS */
#define ABOX_LITE_DMA_PROGRESS		BIT(31)
#define ABOX_LITE_DMA_BUF_OFFSET_CNT	GENMASK(27, 20)	/* period index */
#define ABOX_LITE_DMA_BUF_CNT		GENMASK(19, 0)	/* bytes in the period */

/* Sample format code of DMA, MIXP and UAIF registers (abox.h abox_get_format) */
static inline u32 abox_lite_format(unsigned int width, unsigned int channels)
{
	return (((width / 8) - 1) << 3) | (channels - 1);
}

#endif /* __SND_SOC_SAMSUNG_ABOX_LITE_REGS_H */
