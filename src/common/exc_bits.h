/* SPDX-License-Identifier: GPL-2.0-only */
/* common/exc_bits.h — the EXCEPTION-RING ENTRY payload ABI (fw producer <-> ath11k
 * consumer). exc_produce (nss_stages.c) packs each 32B slot's word0/word1 from these
 * field constants; ath11k (mac80211 patch 961) mirrors the SAME layout as GENMASK/BIT.
 *
 * This is the SECURITY-relevant decode — word0 carries the rxbuf cookie (the idr key
 * ath11k idr_find()s to deliver the EAPOL) plus the owning-device gate, and a torn
 * cookie here is the exc-UAF class. It used to be bare shifts (`>>11`, `<<24`,
 * `0x80000000`) on the fw side and independent GENMASKs on the host side with nothing
 * tying them. Now the fields live here in shift+width form (portable: the freestanding
 * BE fw has no <linux/bitops.h>), are ALIASES of the canonical host
 * nss_abi.h definitions, and the ath11k-patch GENMASK copies are
 * diffed against the canonical registry by build/check-ath11k-mbf.sh — the same
 * triple-mirror coverage the MBF_* field offsets already get. */
#ifndef NSS_COMMON_EXC_BITS_H
#define NSS_COMMON_EXC_BITS_H
#include "types.h"
#include "nss_abi.h"	/* the field layout is defined by the host contract; aliased here */

#define EXC_FIELDMASK(w)	(((w) >= 32u) ? 0xffffffffu : ((1u << (w)) - 1u))

/* word0: rxbuf SW_COOKIE (buf_id | pdev, REO info1[31:11]) | owning ath11k device slot.
 * The cookie width is the SW_COOKIE width — tied to the HW via a11k_bits.h below. */
#define EXC_W0_COOKIE_SH	NSS_EXC_W0_COOKIE_SH
#define EXC_W0_COOKIE_W	NSS_EXC_W0_COOKIE_W
#define EXC_W0_DEV_SH	NSS_EXC_W0_DEV_SH
#define EXC_W0_DEV_W	NSS_EXC_W0_DEV_W	/* 0..3 (multiple ath11k_base devices coexist) */
#define EXC_W0_COOKIE_MASK	EXC_FIELDMASK(EXC_W0_COOKIE_W)	/* 0x1fffff */
#define EXC_W0_DEV_MASK		EXC_FIELDMASK(EXC_W0_DEV_W)	/* 0x3 */

/* word1: frame length | EAPOL tag (fw-flagged, keeps the frame off the 802.3 fast-rx). */
#define EXC_W1_LEN_MASK		0xffffu
#define EXC_W1_EAPOL_SH	NSS_EXC_W1_EAPOL_SH
#define EXC_W1_REOINFO_SH	NSS_EXC_W1_REOINFO_SH	/* words 2..5 carry the REO dest desc (see nss_abi.h) */
#define EXC_W1_BUFADDR_SH	NSS_EXC_W1_BUFADDR_SH	/* word 6 carries the reaped buffer's address */
#define EXC_W_BUF_LO		NSS_EXC_W_BUF_LO

/* A host RETURN entry reuses the slot as {paddr|pdev, cookie}; its word0 is a DDR
 * paddr (or the CONSUMED marker, bit 21 set), so it has a bit set OUTSIDE the two
 * fields a producer entry carries: the cookie AND the owning-device slot. Testing
 * only "above the cookie" would read every entry stamped for
 * device 1..3 (bits 24..25) as a return: exc_reclaim would skip it as wild before the
 * host had consumed it, so the host's replacement would land in a slot the walk had
 * already passed -- one buffer lost per exception. */
#define EXC_W0_ENTRY_BITS	(EXC_W0_COOKIE_MASK | (EXC_W0_DEV_MASK << EXC_W0_DEV_SH))
#define EXC_W0_IS_RETURN(w0)	(((w0) & ~EXC_W0_ENTRY_BITS) != 0u)
_Static_assert((NSS_EXC_W0_CONSUMED & ~EXC_W0_ENTRY_BITS) != 0u,
	       "the CONSUMED marker must read as a return, or the reclaim walk stops at it for good");

/* the exc cookie IS the REO SW_COOKIE (a11k_bits.h, asserted vs the real HAL mask). */
_Static_assert(EXC_W0_COOKIE_MASK == A11K_REO_INFO1_COOKIE_MASK,
	       "exc word0 cookie width drifted from the REO SW_COOKIE width");

#endif /* NSS_COMMON_EXC_BITS_H */
