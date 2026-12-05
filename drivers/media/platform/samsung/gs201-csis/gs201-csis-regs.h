/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Google gs201 CSIS link and CSIS WDMA registers
 *
 * Sources, in order of confidence:
 *   [GPL]  Google's GPL gs201 device tree (lwis CSIS/DMA nodes: register
 *          offsets, interrupt mask/source pairs) and its lwis gs201 csi.h
 *          (interrupt bit names);
 *   [IMX]  the same receiver's older version in imx-mipi-csis.c, for link
 *          bits the GPL sources don't name;
 *   [HAL]  facts observed in the stock camera HAL's own register writes,
 *          described in CAMERA-PLAN.md section 4.
 * Unconfirmed values are marked [I] and are checked by the CAM3b/CAM4
 * runbooks before anything streams.
 */

#ifndef GS201_CSIS_REGS_H
#define GS201_CSIS_REGS_H

#include <linux/bitfield.h>
#include <linux/bits.h>

/* --- CSIS link (one 4 KiB window per link) --- */

#define CSIS_LINK_PHYS(n)		(0x1a440000 + (n) * 0x10000)	/* [GPL] */

#define CSIS_VERSION			0x00	/* 0x05040000 on gs201 */
#define CSIS_CMN_CTRL			0x04
#define CSIS_CMN_CTRL_CSI_EN		BIT(0)			/* [IMX][HAL] */
#define CSIS_CMN_CTRL_SW_RESET		BIT(1)			/* [IMX] */
#define CSIS_CMN_CTRL_LANE_NUMBER	GENMASK(9, 8)		/* [IMX][HAL] */
#define CSIS_CMN_CTRL_INTERLEAVE	GENMASK(11, 10)		/* [HAL]: 3 */
#define CSIS_CMN_CTRL_F13		GENMASK(15, 13)		/* [HAL]: 2, meaning unknown */
#define CSIS_CMN_CTRL_CPHY		BIT(21)			/* [HAL] */
#define CSIS_UPD_SDW			0x0c
#define CSIS_UPD_SDW_ALL		GENMASK(3, 0)		/* [HAL] ch0-3 */

/* Interrupt mask (1 = enabled) and source (write 1 to clear) [GPL] */
#define CSIS_INT_MSK0			0x10
#define CSIS_INT_SRC0			0x14
#define CSIS_INT_MSK1			0x18
#define CSIS_INT_SRC1			0x1c
#define CSIS_INT_MSK_FS			0x20	/* frame start, per VC */
#define CSIS_INT_SRC_FS			0x24
#define CSIS_INT_MSK_FE			0x28	/* frame end, per VC */
#define CSIS_INT_SRC_FE			0x2c

/* INT0: errors [GPL] */
#define CSIS_INT0_ERRORS		(GENMASK(6, 0) | GENMASK(23, 12))
#define  CSIS_INT0_ERR_WRONG_CONFIG	BIT(3)	/* a packet no channel takes */

/* INT1: frame events [GPL] */
#define CSIS_INT1_LINE_END		BIT(0)
#define CSIS_INT1_FRAME_END		BIT(1)
#define CSIS_INT1_FRAME_START		BIT(2)
#define CSIS_INT1_ERR_LOST_FE		BIT(3)
#define CSIS_INT1_ERR_LOST_FS		BIT(4)
#define CSIS_INT1_HRESOL_MISMATCH	BIT(5)
#define CSIS_INT1_VRESOL_MISMATCH	BIT(6)
#define CSIS_INT1_ERRORS		GENMASK(6, 3)

/* Per-channel ISP configuration and resolution [GPL offsets, HAL fields] */
#define CSIS_ISP_CONFIG_CH(n)		(0x40 + (n) * 0x10)
#define CSIS_ISPCFG_DATAFORMAT		GENMASK(7, 2)
#define CSIS_ISPCFG_DT_UNUSED		0x3f
#define CSIS_ISPCFG_PIXEL_MODE		GENMASK(13, 12)
#define CSIS_ISPCFG_PIXEL_MODE_QUAD	2
#define CSIS_ISPCFG_VC			GENMASK(20, 16)
#define CSIS_ISPCFG_VC_PARKED		15	/* unused channels: no VC a sensor sends */
#define CSIS_ISP_RESOL_CH(n)		(0x44 + (n) * 0x10)
#define CSIS_ISP_RESOL_V		GENMASK(31, 16)
#define CSIS_ISP_RESOL_H		GENMASK(15, 0)
#define CSIS_FRM_CNT_CH(n)		(0x500 + (n) * 4)	/* read only */
#define CSIS_LRTE_CONFIG		0x600
#define CSIS_LRTE_DEFAULT		0x7fff			/* [HAL] */
#define CSIS_LRTE_EPD_EN		BIT(31)
#define CSIS_LRTE_SPACERS_RESET		0x7fff7fff		/* both spacer fields */
#define CSIS_DBG_OPTION_SUITE		0x690
/*
 * [I] the last packet header the link received: word count (or frame
 * number) in 31:16, data identifier (VC 7:6, data type 5:0) in 15:8; read
 * 0x09d82b00 with the main camera's RAW10 lines (2520 bytes) arriving and
 * 0x00014100 after a VC 1 frame end
 */
#define CSIS_DBG_LAST_PKT		0x6a0
#define CSIS_DBG_OPTION_BIT23		BIT(23)			/* [HAL], meaning unknown */
#define CSIS_PHY_CMN_CTRL		0x704
#define CSIS_PHY_CMN_CTRL_ENABLE	GENMASK(4, 0)		/* [IMX] at 0x24 there */

/* --- CSIS DMA block: common page [HAL values, written once] --- */

#define CSIS_DMA_CMN_CTRL		0x08
#define CSIS_DMA_CMN_CTRL_SW_RESET	BIT(0)
#define CSIS_DMA_CMN_CTRL_VAL		0x2	/* IP processing */
#define CSIS_DMA_CMN_CLK_CTRL		0x14
#define CSIS_DMA_CMN_CLK_CTRL_VAL	0x1
#define CSIS_DMA_CMN_CFG_CSIS1		0x48
#define CSIS_DMA_CMN_CFG_CSIS1_VAL	0x100
#define CSIS_DMA_CMN_DEBUG_EN		0x100	/* [I] measured by another bring-up */
#define CSIS_DMA_CMN_DBG_VCNT(ctx)	(0x144 + 0x20 * (ctx))	/* frames */
#define CSIS_DMA_CMN_DBG_HDCNT(ctx)	(0x154 + 0x20 * (ctx))	/* lines 31:16, data 15:0 */
#define CSIS_DMA_CMN_QURGENT_EN		0xa0
#define CSIS_DMA_CMN_QURGENT_EN_VAL	0x3

/* --- CSIS WDMA context (4 KiB at 0x7000 + 0x1000 * ctx) --- */

/* per channel, at 0x100 * ch [HAL] */
#define CSIS_WDMA_CH(ch, reg)		((ch) * 0x100 + (reg))
#define CSIS_WDMA_CTRL			0x000
#define CSIS_WDMA_CTRL_EN		BIT(0)
#define CSIS_WDMA_CTRL_ON		0xf83	/* enable | bit 1 | [11:7] = 31 */
#define CSIS_WDMA_CTRL_OFF		0xf82
#define CSIS_WDMA_FMT			0x004
#define CSIS_WDMA_FMT_CODE		GENMASK(4, 0)
#define CSIS_WDMA_FMT_RAW8		0	/* 1 byte/pixel */
#define CSIS_WDMA_FMT_RAW16		6	/* 16-bit container */
#define CSIS_WDMA_FMT_RAW10		7	/* MIPI packed, 1.25 bytes/pixel */
#define CSIS_WDMA_SKIP			0x008
#define CSIS_WDMA_ADDR(n)		(0x010 + 4 * ((n) - 1))	/* n = 1..32 */
#define CSIS_WDMA_ADDR_BITS		32
#define CSIS_WDMA_RESOL			0x0a4
#define CSIS_WDMA_RESOL_H		GENMASK(14, 0)
#define CSIS_WDMA_RESOL_V		GENMASK(30, 16)	/* [I] */
#define CSIS_WDMA_STRIDE		0x0a8
#define CSIS_WDMA_FCNT_SEQ		0x0b0	/* bitmask of the slots in use */
/* per context [GPL, HAL] */
#define CSIS_WDMA_DATA_CTRL		0x400
#define CSIS_WDMA_INT_MSK		0x404
#define CSIS_WDMA_INT_SRC		0x408
#define CSIS_WDMA_FRO_FRAME_NUM		0x420
#define CSIS_WDMA_SBWC_CTRL		0x440
#define CSIS_WDMA_BW_LIMIT(n)		(0x560 + 4 * (n))	/* [HAL] names, meaning [I] */

/* WDMA interrupt bits [GPL] */
#define CSIS_WDMA_INT_LINE_END(ch)	BIT(0 + (ch))
#define CSIS_WDMA_INT_FS(ch)		BIT(4 + (ch))
#define CSIS_WDMA_INT_FE(ch)		BIT(8 + (ch))
#define CSIS_WDMA_INT_FIFO_FULL		BIT(12)
#define CSIS_WDMA_INT_LASTDATA_ERR	BIT(14)
#define CSIS_WDMA_INT_LASTADDR_ERR	BIT(15)
#define CSIS_WDMA_INT_ABORT_DONE	BIT(16)
#define CSIS_WDMA_INT_OVERLAP(ch)	BIT(20 + (ch))
#define CSIS_WDMA_INT_FRAME_DROP(ch)	BIT(24 + (ch))
#define CSIS_WDMA_INT_ERRORS		(CSIS_WDMA_INT_FIFO_FULL | \
					 CSIS_WDMA_INT_LASTDATA_ERR | \
					 CSIS_WDMA_INT_LASTADDR_ERR | \
					 GENMASK(27, 20))

/* --- EBUF (0x1a4c0000), between the links and the WDMA [GPL address] --- */

#define CSIS_EBUF_CTRL			0x00
#define CSIS_EBUF_CTRL_BYPASS		BIT(0)	/* [I] measured with the sensor streaming */

/* --- CSIS system registers (sysreg_csis, 0x1a420000) [HAL] --- */

/*
 * The stock software's "SC_CON0-2" ("PDP mux", 3 bits each). With all three
 * at 0 the WDMA gets frame and line syncs but no pixel data; any non-zero
 * value lets the data through [I, measured].
 */
#define CSIS_SYSREG_SC_CON(n)		(0x408 + 4 * (n))
#define CSIS_SYSREG_SC_CON_NUM		3
#define CSIS_SYSREG_SC_CON_PASS		1
/* WDMA slot n takes its input from link (value) */
#define CSIS_SYSREG_EBUF_IN(ebuf)	(0x430 + 4 * (ebuf))
/* stock sets bit (link + 8 * PDP channel) here, masked [HAL]; meaning [I] */
#define CSIS_SYSREG_LINK_SEL		0x488
/*
 * One bit per DC-PHY slave, named "reset" in Google's GPL DT; the PHY driver
 * owns it, this driver only logs it.
 */
#define CSIS_SYSREG_PHY_RESET		0x500

/*
 * --- Exynos 2200 (CSIS v8.0) ---
 *
 * The link has gs201's layout (vendor GPL csi/is-hw-csi-v8_0.h csi_regs[]
 * and csi_fields[]); the bits that differ in use are below. The CSIS WDMA
 * is the stock "camif-wdma" (base0.dts camif_wdma0_0..4): per context a
 * 0x100 window per virtual channel (csi_dmax_chx_regs[], gs201's
 * CSIS_WDMA_CH() layout) and a control window at +0x400
 * (csi_dmax_regs[]); the DMA common block is "camif-wdma-module"
 * (csi_dma_cmn_regs[]). The link is routed to a context by a mux word in
 * SYSREG_CSIS instead of gs201's SC_CON/EBUF_IN registers.
 */

/*
 * CMN_CTRL bits 15:12 are DESKEW_LEVEL (vendor table reset 2; it reads 5
 * after the soft reset on the Exynos 2200), never written by the vendor
 */
#define CSIS_V8_CMN_CTRL_DESKEW_LEVEL	GENMASK(15, 12)
#define CSIS_V8_CMN_CTRL_DESCRAMBLE	BIT(3)		/* csi_fields[] DESCRAMBLE_EN */

/* v8 per-VC error sources (csi_regs[] of is-hw-csi-v8_0.h); MSK at -4 */
#define CSIS_V8_ERR_LOST_FS		0x614
#define CSIS_V8_ERR_LOST_FE		0x61c
#define CSIS_V8_ERR_VRESOL		0x624
#define CSIS_V8_ERR_HRESOL		0x62c
#define CSIS_V8_INTERLEAVE_VC_ONLY	2	/* exynos_is_dt.h CSI_MODE_VC_ONLY */
#define CSIS_V8_UPD_SDW_ALL		U32_MAX	/* csi_hw_enable() */
#define CSIS_V8_PHY_CMN_ENABLE_CLK	BIT(0)
#define CSIS_V8_PHY_CMN_ENABLE_DAT	GENMASK(4, 1)

/* DMA common block (csi_dma_cmn_regs[], csi_dma_cmn_fields[]) */
#define CSIS_V8_DMA_CMN_CTRL_SW_RESET	BIT(0)
#define CSIS_V8_DMA_CMN_CTRL_IP_PROCESSING BIT(1)
#define CSIS_V8_DMA_CMN_CFG_CSIS(ctx)	(0x2c + 4 * (ctx))
#define CSIS_V8_DMA_CMN_CFG_VOTF_EN(ch)	BIT(12 + (ch))	/* VOTF_EN_CH0-3 */
#define CSIS_V8_DMA_CMN_CFG_BUSINFO	GENMASK(25, 16)
#define CSIS_V8_DMA_CMN_FRO_CSIS_MODE	0x60
#define CSIS_V8_DMA_CMN_FRO_CSIS_SEL	GENMASK(9, 8)
#define CSIS_V8_DMA_CMN_FRO_CSIS_EN	BIT(0)
#define CSIS_V8_DMA_CMN_QURGENT_DMA	BIT(0)
#define CSIS_V8_DMA_CMN_OVERFLOW_INT_EN	0xa8
#define CSIS_V8_DMA_CMN_OVERFLOW_INT_VAL 0xfff	/* csi_hw_dma_common_reset() */
#define CSIS_V8_DMA_CMN_DEBUG_ON	0x3	/* DMA_CAPTURE_ONCE | DMA_DEBUG_ENABLE */
/* per link, channel 0 (DEBUG_INFO_CSIS<n>_CH0_VCNT/HDCNT) */
#define CSIS_V8_DMA_CMN_DBG_VCNT(link)	(0x104 + 0x20 * (link))
#define CSIS_V8_DMA_CMN_DBG_HDCNT(link)	(0x114 + 0x20 * (link))

/* WDMA context, channel window (csi_dmax_chx_fields[]) */
#define CSIS_V8_WDMA_CTRL_UPDT_PTR_EN	BIT(1)
#define CSIS_V8_WDMA_CTRL_FRAMEPTR	GENMASK(6, 2)
#define CSIS_V8_WDMA_FMT_DIM_1D		BIT(6)
#define CSIS_V8_WDMA_FMT_U8BIT_PACK	0x0	/* CSIS_DMA_FMT_U8BIT_PACK */
#define CSIS_V8_WDMA_FMT_U10BIT_PACK	0x4	/* CSIS_DMA_FMT_U10BIT_PACK */
/*
 * CSIS_DMA_FMT_ANDROID10: the MIPI RAW10 byte layout (four high bytes, then
 * one byte of the four pixels' low bits), V4L2's Sxxxx10P. U10BIT_PACK is a
 * plain little-endian bit stream instead (pixel n at bits 10n..10n+9).
 */
#define CSIS_V8_WDMA_FMT_ANDROID10	0x7
#define CSIS_V8_WDMA_RESOL_V		GENMASK(31, 16)
#define CSIS_V8_WDMA_RESOL_H		GENMASK(15, 0)
#define CSIS_V8_WDMA_FRO_FRM		0x0b8

/* WDMA context, control window at +0x400 (csi_dmax_regs[]) */
#define CSIS_V8_WDMA_CMN_CTRL		0x414	/* bit 0: DMA_ABORT_REQ */
#define CSIS_V8_WDMA_FRO_NUM_CH0	GENMASK(3, 0)	/* of FRO_INT_FRAME_NUM */
#define CSIS_V8_WDMA_INT_ABORT_DONE	BIT(13)	/* CSIS_INT_DMA_ABORT_DONE */
/* CSIS_DMA_IRQ_MASK: FS, FE, FIFO full, abort done, last data/addr, overlap */
#define CSIS_V8_WDMA_INT_MASK		0x00f0fff0

/* SYSREG_CSIS: WDMA context n's input mux (stock camif-wdma "mux") */
#define CSIS_V8_SYSREG_WDMA_MUX(ctx)	((ctx) < 4 ? 0x520 + 4 * (ctx) : 0x490)
#define CSIS_V8_SYSREG_WDMA_MUX_NONE	U32_MAX	/* is_camif_wdma_init() */

#endif /* GS201_CSIS_REGS_H */
