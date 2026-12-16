/* SPDX-License-Identifier: GPL-2.0-only */
/* a11k_rx_secfail() verdict bits -- the WiFi HW per-MPDU security result.
 *
 * PRODUCER: a11k_rx_secfail() in nss_ath11k_leaves.c sets these from the
 *           rx_attention TLV (FCS / decrypt / TKIP-MIC / msdu_done / decrypt
 *           status, and the peer's cipher for the last). CONSUMER: the inject
 *           branch of the uplink reap (nss_hmt_engines.c), which drops any
 *           nonzero verdict before egress_edma.
 *
 * The producer and consumer live in SEPARATE translation units (the producer is
 * the ath11k-coupled leaves TU); this header is dependency-free (pure #defines,
 * no includes) precisely so BOTH can include it and the drop/slow-path decode
 * can never drift from the bit the producer sets. This gate is what decides
 * whether a possibly-forged frame is HW-NAT'd onto the WAN, so a mismatch here
 * is a security bug -- keep the names, not magic masks.
 */
#ifndef NSS_COMMON_RX_SECFAIL_H
#define NSS_COMMON_RX_SECFAIL_H

#define SECFAIL_FCS	(1u << 0)	/* FCS error */
#define SECFAIL_DECRYPT	(1u << 1)	/* decrypt error */
#define SECFAIL_MIC	(1u << 2)	/* TKIP MIC error */
#define SECFAIL_NOTDONE	(1u << 3)	/* !msdu_done (desc not complete) */
#define SECFAIL_NOTDEC	(1u << 4)	/* decrypt status != OK on a peer with a cipher (forged plaintext) */

/* Every bit is a drop: ath11k drops the first four itself (ath11k_dp_rx_h_attn_*), and
 * mac80211 drops an unprotected frame from a protected peer. Nothing is excepted to the
 * host on a failed verdict: a flood of forged frames would otherwise fill the exception
 * ring and starve the legitimate seeds. An open BSS's frames are not "undecrypted". */
#define SECFAIL_HARD	(SECFAIL_FCS | SECFAIL_DECRYPT | SECFAIL_MIC)	/* 0x7 */
#define SECFAIL_AMBIG	(SECFAIL_NOTDONE | SECFAIL_NOTDEC)		/* 0x18 */

#endif /* NSS_COMMON_RX_SECFAIL_H */
