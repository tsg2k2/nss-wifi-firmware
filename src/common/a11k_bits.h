/* SPDX-License-Identifier: GPL-2.0-only */
/* common/a11k_bits.h - named ath11k HW descriptor bitfields the DATAPATH ENGINE
 * decodes by hand (the engine is freestanding TCM code and cannot include the
 * ath11k headers). nss_ath11k_leaves.c — the ONE TU compiled against the REAL
 * backports headers — static-asserts every constant here against the HAL/HTT
 * masks, so a header bump that moves a bit fails the build instead of silently
 * disarming the wild-DMA filter or misreading TX-completion status. */
#ifndef NSS_COMMON_A11K_BITS_H
#define NSS_COMMON_A11K_BITS_H

/* REO destination ring entry info0 (wd[7]) — the wild-DMA root-fix filter:
 * a valid frame buffer needs buffer_type==0 (1 = LINK descriptor: word0 is a
 * link-desc address, NOT an MSDU buffer), push_reason==ROUTING_INSTRUCTION,
 * and error_code==0. (HAL_REO_DEST_RING_INFO0_* in hal_desc.h) */
#define A11K_REO_INFO0_BUF_TYPE_SH	8u
#define A11K_REO_INFO0_PUSH_REASON_SH	9u	/* GENMASK(10,9) */
#define A11K_REO_INFO0_PUSH_REASON_MASK	0x3u
#define A11K_REO_PUSH_ROUTING		1u	/* HAL_REO_DEST_RING_PUSH_REASON_ROUTING_INSTRUCTION */
#define A11K_REO_INFO0_ERR_CODE_SH	11u	/* GENMASK(15,11) */
#define A11K_REO_INFO0_ERR_CODE_MASK	0x1fu

/* ★ REJECT this REO entry? An ERROR or LINK-descriptor entry carries a word0 that is a
 * link-descriptor ADDRESS, not an MSDU buffer; recycling it to SW2RXDMA makes the MAC DMA into a
 * non-buffer region. buf_is_wild cannot catch it (the address is valid DDR). A macro on purpose:
 * it expands to the same expression the reap loop would otherwise spell inline. */
#define A11K_REO_ENTRY_REJECT(i0) \
	((((i0) >> A11K_REO_INFO0_BUF_TYPE_SH) & 1u) || \
	 ((((i0) >> A11K_REO_INFO0_PUSH_REASON_SH) & A11K_REO_INFO0_PUSH_REASON_MASK) != A11K_REO_PUSH_ROUTING) || \
	 (((i0) >> A11K_REO_INFO0_ERR_CODE_SH) & A11K_REO_INFO0_ERR_CODE_MASK))

/* REO destination ring entry rx_msdu_info.info0 (rd[4]): the MSDU's place in its MPDU. The
 * hardware writes the rx_desc's mpdu_start TLV for an MPDU's FIRST MSDU only; the later
 * subframes of an A-MSDU keep whatever the buffer held before. (RX_MSDU_DESC_INFO0_* in
 * hal_desc.h; the entry's rx_msdu_info sits at byte 16) */
#define A11K_REO_MSDU_INFO_OFF		16u
#define A11K_REO_MSDU_FIRST		1u	/* FIRST_MSDU_IN_MPDU */

/* buf_addr_info info1 (rd[1]) SW_COOKIE — the 21-bit rxbuf cookie (buf_id | pdev) the
 * engine slices INLINE for the exception ring (exc_produce word0) and the producer/
 * return discriminator. Sourced from the HW here rather than a bare `>>11`/`0x1fffff`
 * so a HAL layout bump fails the build instead of tearing the exc cookie (UAF class).
 * (BUFFER_ADDR_INFO1_SW_COOKIE = GENMASK(31,11) in hal_desc.h.) */
/* buffer_addr_info word1 low field = the TOP 8 bits of the 40-bit DMA address
 * (BUFFER_ADDR_INFO1_ADDR = GENMASK(7,0)). Every buffer on this platform is below
 * 4 GB, so this must be zero: a non-zero addr_hi moves the MAC's write to a wholly
 * different physical address while every low-word bounds check still passes. */
#define A11K_BUF_ADDR_HI_MASK	0xffu
#define A11K_REO_INFO1_COOKIE_SH	11u
#define A11K_REO_INFO1_COOKIE_MASK	0x1fffffu	/* 21 bits, post-shift */

/* WBM release ring entry info0 (wd[2]) — DL TX-completion status classify:
 * rel_src==FW(3) => HTT status GENMASK(12,9) (0 = OK; struct htt_tx_wbm_completion
 * overlays the desc, HTT_TX_WBM_COMP_INFO0_STATUS in dp.h), else TQM release
 * reason GENMASK(16,13) (0 = FRAME_ACKED). (HAL_WBM_RELEASE_INFO0_* in hal_desc.h) */
#define A11K_WBM_REL_SRC_MASK		0x7u	/* GENMASK(2,0) */
#define A11K_WBM_REL_SRC_FW		3u
#define A11K_WBM_HTT_STATUS_SH		9u	/* GENMASK(12,9) */
#define A11K_WBM_HTT_STATUS_MASK	0xfu
#define A11K_WBM_TQM_REASON_SH		13u	/* GENMASK(16,13) */
#define A11K_WBM_TQM_REASON_MASK	0xfu
/* TCL data cmd info2 (descriptor word 5 after the TLV header): the frame's TID */
#define A11K_TCL_INFO2_TID_SH		22u	/* GENMASK(25,22) */
#define A11K_TCL_INFO2_TID_MASK		(0xfu << A11K_TCL_INFO2_TID_SH)

#endif /* NSS_COMMON_A11K_BITS_H */
