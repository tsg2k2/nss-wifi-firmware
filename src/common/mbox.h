/* SPDX-License-Identifier: GPL-2.0-only */
/* common/mbox.h - the host<->fw mailbox ABI (struct mbox) for the wifi-rxtx8 datapath.
 * Every shared offset and constant is defined once in the host contract header (nss_abi.h)
 * and aliased here; the MBOX_ABI_CHECK block cross-asserts each field offset against it.
 * Retired fields keep their offsets as reserved padding. */
#ifndef NSS_COMMON_MBOX_H
#define NSS_COMMON_MBOX_H
#include "nss_abi.h"	/* THE contract (the OpenWrt tree's kernel include): every shared offset/constant is defined there, aliased below */
#include "types.h"
#include "a11k_bits.h"	/* engine-decoded HW bitfields (asserted vs real headers in the leaves TU) */
#include "exc_bits.h"	/* exception-ring entry payload ABI (cross-asserted vs the host below) */

/* GO ownership word (mbox.go @0x000) VALUES — the REO double-own gate that governs the
 * SoC-crash class. The field OFFSET is triple-checked; name its values too so the fw
 * reader and the host writer (ath11k) can't disagree on the grant code. */
#define MB_GO_REVOKE	NSS_GO_REVOKE	/* host owns the UL REO rings natively; the fw MUST NOT reap */
#define MB_GO_GRANT	NSS_GO_GRANT	/* host granted the fw the UL REO rings (nss-wifi's relay tick) */

/* baked by gen.sh from the host contract header's md5 (0 = unstamped standalone
 * build — the host refuses to arm it, see abi_stamp below). */
#ifndef NSS_ABI_STAMP
#define NSS_ABI_STAMP 0u
#endif

/* ★ OWNERSHIP IS A TYPE, NOT A COMMENT. Every mailbox field is written by exactly one agent:
 * H2N = host writes, fw reads; N2H = fw writes, host reads. Wrapping the u32 in a struct makes
 * the two directions incompatible types, so the accessors (mb_io.h) reject the wrong one at
 * compile time; size and alignment are unchanged. */
typedef struct { volatile u32 v; } h2n_u32;	/* host writes, fw reads */
typedef struct { volatile u32 v; } n2h_u32;	/* fw writes, host reads */

#define MAX_RING	NSS_MAX_RING	/* max REO dest / SW2RXDMA refill rings the uplink reaps (IPQ8074: 4 REO_DST) */
#define REO_ESIZE	NSS_REO_ESIZE_W	/* REO dest ring entry size (words) = sizeof(hal_reo_dest_ring)/4 */
#define REF_ESIZE	NSS_REF_ESIZE_W	/* SW2RXDMA refill entry size (words) = {buf_lo, info1} */

/* DL per-lane DDR carve (ring base+stride live in region.h; these are the intra-lane
 * offsets + depth/buffer bounds), ALIASED from the host's NSS_DL_* -- the host programs
 * the EDMA SIZE regs and prefills the rings from the same definitions. */
/* ★ PER-LANE UPLINK counters, in the per-lane ring region (RING_PA is lane-derived) so they
 * cannot race. These REPLACED the shared MB->per[0..3], which every lane overwrote -- it read
 * 0 even when the datapath was healthy, and cost several wrong diagnoses. */
#define UL_CTR_REAPED	NSS_UL_CTR_REAPED	/* per-lane N2H: REO frames reaped by THIS lane */
#define UL_CTR_EXCEPTED	NSS_UL_CTR_EXCEPTED	/* per-lane N2H: frames handed to the host exception ring */
#define UL_CTR_INJECTED	NSS_UL_CTR_INJECTED	/* per-lane N2H: frames EDMA-TX'd to the WAN */
#define UL_CTR_NREO	NSS_UL_CTR_NREO	/* per-lane N2H: n_reo THIS lane owns (0 = it reaps nothing at all) */
#define UL_CTR_RECYCLED	NSS_UL_CTR_RECYCLED	/* per-lane N2H: buffers recycled back to the MAC refill ring */
#define UL_CTR_CORRECTED	NSS_UL_CTR_CORRECTED /* per-lane N2H: recycles whose reaped word0 disagreed with the host's
				  * LIVE cookie->paddr table and were CORRECTED. This is the stale-buftab
				  * tell: if it climbs with volume, the fw is handing the MAC addresses the
				  * host no longer agrees with, which is the shape of the inject-path
				  * corruption (host panics freeing an skb something DMA'd over). */
#define UL_CTR_REFGDUP	NSS_UL_CTR_REFGDUP	/* per-lane N2H: double-enqueues the refg guard REJECTED */
#define UL_CTR_FPINJ	NSS_UL_CTR_FPINJ	/* per-lane N2H: fast-path-B flow-set HITS injected. The MBOX
				 * fp_injected aggregate is published ONLY from the DL busy path
				 * (line 0x360) and reads a stale 0 on a UL-heavy arm — the same
				 * stale-counter class as dl_phase/ul_db_rung. This row is the
				 * UL-path truth. */
#define UL_CTR_FPSEED	NSS_UL_CTR_FPSEED	/* per-lane N2H: flow-set MISSES seeded to the exc ring (same rationale) */
#define UL_CTR_SECDROP	NSS_UL_CTR_SECDROP	/* per-lane N2H: injects refused by the MAC's RX security verdict */
#define UL_CTR_DBRUNG	NSS_UL_CTR_DBRUNG	/* per-lane N2H: refill-HP doorbells rung. ⚠ the MBOX ul_db_rung field is
				 * published from the DL busy-path block and reads a stale 0 in a
				 * UL-only bench -- use THIS one. */
#define UL_CTR_RBR	NSS_UL_CTR_RBR	/* per-lane N2H: rx-error buffers taken off ath11k's rbr return ring and
				 * put back into SW2RXDMA. Non-zero == the 963 contract is LIVE, i.e.
				 * ath11k is no longer freeing+reallocating fw-owned cookies (the
				 * "rbr return ring not configured" fallback in patch 982). */
#define UL_CTR_RBRBAD	NSS_UL_CTR_RBRBAD	/* per-lane N2H: rbr slots REFUSED (wild paddr / no refill ring for that
				 * pdev). Should stay 0; anything else means the host posted a return
				 * the fw could not hand back, i.e. a leaked buffer. */
#define DL_CTR_REAPED	NSS_DL_CTR_REAPED	/* per-lane N2H counter: frames reaped */
#define DL_CTR_RESOLVED	NSS_DL_CTR_RESOLVED	/* per-lane N2H counter: frames resolved->TCL */
#define DL_CTR_IDLE	NSS_DL_CTR_IDLE	/* per-lane N2H counter: idle passes */
#define DL_CTR_PASS	NSS_DL_CTR_PASS	/* per-lane N2H counter: total passes */
#define DL_CTR_DBGVAL	NSS_DL_CTR_DBGVAL	/* per-lane N2H: MISSED -- reaped frames whose dst-MAC resolve failed (dropped+recycled) */
#define DL_CTR_DBGPH	NSS_DL_CTR_DBGPH	/* per-lane N2H: THROTTLED -- frames dropped by the in-flight cap (resolved-completed >= dlcap) */
#define DL_CTR_BADBUF	NSS_DL_CTR_BADBUF	/* per-lane N2H: reaped descriptors whose buf failed buf_oob (skipped, NOT recycled).
				 * Per lane so a drop here is visible, not folded into the ~1024-batch MB aggregate. */
#define DL_CTR_SPLIT	NSS_DL_CTR_SPLIT	/* per-lane N2H: frames dropped at the reap because the EDMA spread them over
				 * more than one lane buffer (RXDESC MORE) or the descriptor length exceeded the
				 * buffer: a jumbo frame aimed at the lane. The steer keeps those on the host;
				 * this stays 0 (a backstop). */
#define DL_CTR_BADDB	NSS_DL_CTR_BADDB	/* per-lane N2H: # TCL doorbells the fw did NOT write itself: a PCIe BAR
				 * register the host kept for its relay (fw_rings=N, no db_own) or held
				 * (MBF_PCIE_HOLD). The fw writes no register the host did not hand over. */
#define DL_CTR_LASTDB	NSS_DL_CTR_LASTDB	/* per-lane N2H: the LAST refused doorbell paddr (0 = none refused) */
#define DL_CTR_RESFAIL	NSS_DL_CTR_RESFAIL	/* per-lane N2H: RETIRED (per-frame resolve gone); slot kept for the host ABI */
#define DL_CTR_RESDMAC	NSS_DL_CTR_RESDMAC	/* per-lane N2H: RETIRED with DL_CTR_RESFAIL; slot kept for the host ABI */
/* The two retired rows carry refusal counters again, fw-side names only: the host
 * zeroes both at staging (nss_peek ctr_wr) and reads them by dumppa, so the ABI is unchanged. */
#define DL_CTR_GEOMREFUSED	DL_CTR_RESFAIL	/* lane/uplink geometry words REFUSED at config:
					 * a lane that fails parks (dl_phase code 0xfb), a UL ring that
					 * fails is zeroed and skipped (counter block + 0x47c0). */
#define DL_CTR_EXCCONSAHEAD	DL_CTR_RESDMAC	/* exception produces that found the host exc_cons AHEAD of the
					 * fw head (a host tail kept across a fw reload):
					 * read as an empty ring, counted here. */
#define DL_CTR_TCLW1	NSS_DL_CTR_TCLW1	/* per-lane N2H: word1 of the descriptor a11k_build_tcl BUILT (buf paddr) */
#define DL_CTR_TCLW4	NSS_DL_CTR_TCLW4	/* per-lane N2H: word4 of the same (len/control).
				 * Silicon reads the ring slot as a valid TLV header followed by SEVEN ZERO
				 * WORDS. These two say whether the descriptor was built empty (the bug is in
				 * build_tcl / hal_tx_cmd_desc_setup) or built fine and lost in the copy. */
#define DL_CTR_TCLSEED	NSS_DL_CTR_TCLSEED	/* per-lane N2H: the TCL HP the lane ADOPTED at its first inject, read live
				 * from the ring's HP MMIO (bit31 set = the live read was refused / insane and
				 * the staging-time geom seed was kept). The staging seed (lane geom word1) is
				 * snapshotted ~19 s BEFORE ath11k's reservation latch stops round-robining
				 * frames into the reserved ring, and the host can advance the ring in between;
				 * writing from a stale seed leaves phantom (zeroed) descriptors that stall the
				 * WCSS TX pipe for every ring.
				 * bit30 = SEEDED marker: the host clears the word to 0 at arm and HP 0 is a
				 * legal seed, so without it "0" is "never injected" and "seeded at 0" alike. */
#define DL_CTR_TCLSEED_GEOM	NSS_DL_CTR_TCLSEED_GEOM
#define DL_CTR_TCLSEED_DONE	NSS_DL_CTR_TCLSEED_DONE
#define DL_CTR_FRAME0	NSS_DL_CTR_FRAME0	/* per-lane N2H: the first 4 bytes AT the payload offset (buf + dl_ph)
				 * of the last frame egressed = the destination MAC[0..3] as the MAC will
				 * see it. resfail=0 does NOT prove the frame is positioned right: with one
				 * published vdev, resolve_vdev_by_dmac returns on the fast path and never
				 * reads the DA at all, so a wrong dl_ph would sail straight through it. */
#define DL_CTR_WBMOK	NSS_DL_CTR_WBMOK	/* per-lane N2H: WBM completions whose status said SUCCESS */
#define DL_CTR_WBMALIEN	NSS_DL_CTR_WBMALIEN	/* per-lane N2H: WBM completions REJECTED by the
					 * identity check -- cookie lane/seq not ours, stale, duplicate, or a paddr
					 * that is not the buffer injected under that seq. Consumed, not recycled,
					 * not counted completed (the buffer stays in-flight). Expect 0. */
#define DL_CTR_WBMLASTALIEN	NSS_DL_CTR_WBMLASTALIEN	/* per-lane N2H: w1 (cookie word) of the last rejected completion */
/* ★ WHY a completion was rejected: every alien is a pool buffer gone for the life of the boot,
 * and the lane's usable in-flight window is lanebuf minus the alien count, so a leak shows up as
 * slowly decaying throughput.
 * One counter per clause of WBM_ID_ACCEPT, so the dump names the leak instead of its size. */
#define DL_CTR_WBMALIEN_LANE	NSS_DL_CTR_WBMALIEN_LANE	/* cookie's lane field is not this lane */
#define DL_CTR_WBMALIEN_SEQ	NSS_DL_CTR_WBMALIEN_SEQ	/* the buffer w0 names is in flight under a DIFFERENT seq (a stale
					 * completion from that buffer's previous lap) */
#define DL_CTR_WBMALIEN_SLOT	NSS_DL_CTR_WBMALIEN_SLOT	/* the buffer w0 names is not in flight (duplicate, or a phantom) */
#define DL_CTR_WBMALIEN_ADDR	NSS_DL_CTR_WBMALIEN_ADDR	/* w0 outside this lane's pool */
#define DL_CTR_WBMLASTALIEN0	NSS_DL_CTR_WBMLASTALIEN0	/* w0 (paddr) of the last rejected completion */
/* ★ THE UNCOUNTED PATH. A recycle whose cookie has no buf_table entry falls back to the raw
 * reaped word0, unvalidated; count it so it is as visible as a correction. BUFTABMISS = fell back
 * (no entry), BUFTABSKIP = pd/bid out of range so the table was not consulted. */
#define DL_CTR_BUFTABMISS	NSS_DL_CTR_BUFTABMISS	/* recycles that fell back to the unvalidated reaped word0 */
#define DL_CTR_BUFTABSKIP	NSS_DL_CTR_BUFTABSKIP	/* recycles where pd/bid was out of the table's range */
/* the host stamps this into buf_table[cookie] at every idr_remove -- "I have taken this
 * buffer back". Never a plausible pool paddr (those are 128-aligned and < 0x48000000), so
 * it cannot be mistaken for an address. Mirrors NSS_BUFTAB_HOST_OWNED in the host's
 * dp_rx.c; if the two ever drift the fw would recycle buffers the stack still holds. */
#define BUFTAB_HOST_OWNED    0xffffffffu
_Static_assert(BUFTAB_HOST_OWNED > 0x48000000u,
	       "the host-owned sentinel must not look like a pool paddr");
/* ★ LATCH THE FIRST HOST-OWNED REFUSAL: the HOSTOWNED count says it happened, these say which
 * cookie and which word0, so a double owner can be told apart from a stale table entry. */
#define DL_CTR_HOWNBID	NSS_DL_CTR_HOWNBID	/* (pd << 16) | bid of the FIRST refused recycle, +1 so 0 = never */
#define DL_CTR_HOWNPA	NSS_DL_CTR_HOWNPA	/* the reaped word0 that the refused recycle would have posted */
#define DL_CTR_EXCSTALE      NSS_DL_CTR_EXCSTALE	/* exceptions refused: cookie no longer bound to the reaped buffer */
#define DL_CTR_EXCRETOUT     NSS_DL_CTR_EXCRETOUT	/* replacements returned under a still-outstanding cookie */
#define DL_CTR_EXCRETOUT_BID NSS_DL_CTR_EXCRETOUT_BID	/* (pd<<16|bid)+1 of the first */
#define DL_CTR_EXCRETOUT_PA  NSS_DL_CTR_EXCRETOUT_PA	/* its paddr */
#define DL_CTR_EARLY16       NSS_DL_CTR_EARLY16	/* REO reaps < 16 admits after the id's admit */
#define DL_CTR_EARLY128      NSS_DL_CTR_EARLY128	/* ... < 128 */
#define DL_CTR_EARLY1024     NSS_DL_CTR_EARLY1024	/* ... < 1024 */
#define DL_CTR_EARLY_BID     NSS_DL_CTR_EARLY_BID	/* first <16: ((path<<28)|(pd<<16)|bid)+1 */
#define DL_CTR_EARLY_PA      NSS_DL_CTR_EARLY_PA	/* its reaped buffer */
#define DL_CTR_EARLY_AGE     NSS_DL_CTR_EARLY_AGE	/* its age in admits */
#define DL_CTR_REAPUNCLAIMED NSS_DL_CTR_REAPUNCLAIMED	/* REO reaps of an id with no claim */
#define DL_CTR_RBREARLY      NSS_DL_CTR_RBREARLY	/* rbr returns < 128 admits after admit */
#define DL_CTR_EXCRETOUT_EG  NSS_DL_CTR_EXCRETOUT_EG	/* excretout whose outstanding buffer the egress recycle posted */
#define DL_CTR_EXCRETOUT_EXC NSS_DL_CTR_EXCRETOUT_EXC	/* ... an exception return posted */
#define DL_CTR_EXCRETOUT_RBR NSS_DL_CTR_EXCRETOUT_RBR	/* ... an rbr return posted */
#define DL_CTR_EXCDUP        NSS_DL_CTR_EXCDUP	/* REO reaps of a cookie still with the host as an exception */
#define DL_CTR_EXCDUP_BID    NSS_DL_CTR_EXCDUP_BID	/* (pd<<16|bid)+1 of the first */
#define DL_CTR_EXCDUP_PA     NSS_DL_CTR_EXCDUP_PA	/* its reaped buffer */
#define DL_CTR_EXCDUP_REFUSED NSS_DL_CTR_EXCDUP_REFUSED	/* exceptions refused for it (refuse mode) */
#define DL_CTR_EXCOVERRUN    NSS_DL_CTR_EXCOVERRUN	/* produces that could overwrite a host return not yet reclaimed */
#define DL_CTR_EXCOVERRUN_REFUSED NSS_DL_CTR_EXCOVERRUN_REFUSED	/* ... refused (the reclaim-lapping fix) */
#define DL_CTR_EXCLAGMAX     NSS_DL_CTR_EXCLAGMAX	/* largest exc_cons - reclaim tail seen at produce */
#define DL_CTR_TCLFULL       NSS_DL_CTR_TCLFULL	/* consume stops on a full TCL ring */
#define DL_CTR_CODELDROP     NSS_DL_CTR_CODELDROP	/* frames CoDel dropped at the lane */
#define DL_CTR_AQLCAP        NSS_DL_CTR_AQLCAP	/* the lane's live in-flight cap */
#define DL_CTR_VCSTATE       NSS_DL_CTR_VCSTATE	/* per-frame vdev: multi | gens | tables */
#define DL_CTR_VCFILL        NSS_DL_CTR_VCFILL	/* per-frame vdev cache fills */
#define DL_CTR_VCW3          NSS_DL_CTR_VCW3	/* the last fill's TCL info0 */
#define DL_CTR_VCMAC         NSS_DL_CTR_VCMAC	/* the last fill's dst MAC bytes 0..3 */
#define DL_CTR_BLIN          NSS_DL_CTR_BLIN	/* frames taken into the backlog */
#define DL_CTR_BLN           NSS_DL_CTR_BLN	/* frames in the backlog */
#define DL_CTR_PRIOBYPASS    NSS_DL_CTR_PRIOBYPASS	/* priority frames sent past the cap and the backlog */
/* PERF METER: every lane publishes, at least every ~100 ms of wall time on every path
 * (idle AND busy/busy-poll), UL reaped + DL reaped, then IDLET, WAITT, then NOWT -- one consistent
 * sample. IDLET = 25 MHz mptval ticks spent suspended in dl_idle_pass; WAITT = ticks of the passes
 * that moved nothing while work was pending (the in-flight cap, a full TCL ring, a descriptor not
 * yet visible); NOWT = the mptval at the publish.
 * busy = dNOWT - dIDLET - dWAITT; busy ticks per frame = busy / d(UL + DL reaped). */
#define DL_CTR_IDLET         NSS_LANE_CTR_IDLET	/* the platform perf meter */
#define DL_CTR_WAITT         NSS_LANE_CTR_WAITT	/* ticks of the passes that moved nothing while work was pending */
#define DL_CTR_NOWT          NSS_LANE_CTR_NOWT
#define DL_PERF_PUB_TICKS    2500000u		/* 100 ms of the 25 MHz mptval */
#define DL_CTR_BADADDRHI	NSS_DL_CTR_BADADDRHI	/* refill descriptors refused for a non-zero addr_hi. word1's low 8
					 * bits are the TOP of the 40-bit DMA address, so a bad value moves
					 * the MAC's write elsewhere while every low-word bounds check still
					 * passes. `dumppa 0x4070ce40`. */
#define DL_CTR_HOSTOWNED	NSS_DL_CTR_HOSTOWNED	/* recycles refused because buf_table said the host owns it.
					 * Non-zero = the fw was about to post a buffer the stack still
					 * holds, and the MAC would have DMA'd into a live skb.
					 * `dumppa 0x4070ce00`. */
#define DL_CTR_EXCBADCAP	NSS_DL_CTR_EXCBADCAP	/* exception-ring writes REFUSED: the mailbox capmask was not a
					 * power-of-two-minus-one, or was out of range. That mask MULTIPLIES
					 * a DDR address in exc_produce, so a garbage value puts the store
					 * outside the ring. `dumppa 0x4070cdc0`. */
#define DL_CTR_WILDSTORE	NSS_DL_CTR_WILDSTORE	/* fw DDR stores REFUSED for targeting outside the nss_region window
					 * (region.h nomap_wr/nomap_pub_t). Non-zero names a firmware store
					 * that miscomputed its address -- the wild-write class, and the one
					 * thing no host-side tool can see. `dumppa 0x4070cd80`. */
#define DL_CTR_RFHPSEED	NSS_DL_CTR_RFHPSEED	/* refill-ring head seeds REFUSED: out of range, or not aligned to
					 * REF_ESIZE. A misaligned head makes refill_recycle's wrap test
					 * unreachable and the ring pointer runs off the end of the ring --
					 * the wild-write class. `dumppa 0x4070cd40`. */
#define DL_CTR_WILDTCL	NSS_DL_CTR_WILDTCL	/* TCL TRANSMIT addresses outside this lane's frame pool (count-only).
					 * The companion to WILDPOST: together they cover both addresses the
					 * fw hands hardware on the bounds-checkable DL side. `dumppa 0x4070cd00`. */
#define DL_CTR_WILDPOST	NSS_DL_CTR_WILDPOST	/* addresses REFUSED at the RXFILL post because they fall OUTSIDE this
					 * lane's contiguous frame pool. The DL pool IS a known window
					 * ([pool_base, pool_base + nbuf*bufsz)), so unlike the scattered
					 * dev_alloc_skb UL buffers, every DL address handed to the MAC can be
					 * bounds-checked. Non-zero = the fw was about to point the MAC at memory
					 * that is not its own -- the wild-write class. `dumppa 0x4070ccc0`. */
#define DL_CTR_WBMERR	NSS_DL_CTR_WBMERR	/* per-lane N2H: WBM completions whose status said error/drop.
				 * The mailbox dl_wbm_ok/err publish on the ~1024-batch boundary like every
				 * other aggregate here, and read a flat 0/0 below it -- which is how 1455
				 * drained completions still showed 'wbm_ok=0 wbm_err=0'. */
#define DL_CTR_COMPLETED	NSS_DL_CTR_COMPLETED	/* per-lane N2H: TX completions drained from THIS lane's WBM ring.
				 * The mailbox dl_completed/wbm_ok aggregates publish only on a ~1024-batch
				 * boundary and read a flat 0 below that -- which was read as "the WCSS never
				 * completes our frames" while the drain cursor showed it plainly did. */
#define SOC_MMIO_LO	NSS_SOC_MMIO_LO	/* the only window this fw may ring (ath11k mem_phys) */
#define SOC_MMIO_HI	NSS_SOC_MMIO_HI
#define DL_CTR_LASTBAD	NSS_DL_CTR_LASTBAD	/* per-lane N2H: the LAST buf value that failed buf_oob -- 0 = stale/unwritten
				 * descriptor read (EDMA writeback never landed / coherence), nonzero = torn/garbage. */
#define DL_CTR_CONSSEED	NSS_DL_CTR_CONSSEED	/* per-lane H2N: initial RXDESC cons index. The EDMA's internal PROD survives
				 * re-arms (only a HW reset clears it) -- the host reads the live PROD reg at staging and
				 * seeds the fw here so a re-arm consumes from the EDMA's REAL index instead of staring at
				 * slot0 forever. 0 for synthetic/first-boot arms. */
#define DL_RXFILL_OFF	NSS_DL_RXFILL_OFF	/* lane's own RXFILL ring */
#define DL_NENT_MIN	NSS_DL_NENT_MIN	/* dl_nent accept bounds (pow2; MAX = carve limit) */
#define DL_NENT_MAX	NSS_DL_NENT_MAX_DEEP	/* the deepest ring a lane accepts (ABI 3.7: in its deep IMEM carve) */
#define CD_TS_N		NSS_DL_NENT_MAX	/* CoDel arrival stamps per lane: one per slot up to 1024, one per
					 * 1 << cd_sh slots in a deeper ring (lane_st.cd_sh) */
/* A ring depth is usable only if it is a power of two inside the carve bounds -- the fw uses
 * it as a WRAP MASK (`x & (n-1)`), so a non-pow2 or oversized value does not merely mis-count,
 * it addresses outside the ring. */
#define DL_NENT_OK(n)	((n) >= DL_NENT_MIN && (n) <= DL_NENT_MAX && ((n) & ((n) - 1u)) == 0u)
/* ★ PER-LANE FIRST. `shared` is MB->dl_nent, one word for every lane, so it can carry another
 * lane's (larger) ring depth. Prefer this lane's own geometry entry; fall back to the shared word
 * only where there is no table. */
#define DL_NENT_PICK(lane, shared)	(DL_NENT_OK(lane) ? (lane) : (shared))

/* ★ TX in-flight, CLAMPED. `resolved - dlcompleted` is unsigned, and a PHANTOM WBM completion
 * (dl_completed=1 against a host-zeroed WBM ring with resolved=0) makes it
 * wrap to 0xFFFFFFFF -> inflight >= cap -> EVERY reaped frame throttled, injected=0, 0/8 pings.
 * dlcompleted can never legitimately lead resolved, so treat a lead as zero in flight. */
#define DL_INFLIGHT(resolved, completed)	((resolved) >= (completed) ? (resolved) - (completed) : 0u)

/* (A-MSDU gather was removed -- the TQM builds A-MSDUs itself.) Under A-MSDU one WBM
 * completion covers N frames, so `resolved - dlcompleted` (frames vs COMPLETIONS) would grow
 * ~N x faster than it drains and pin the throttle at cap forever. The A-MSDU build compares
 * frames egressed vs frames RECYCLED (both frame counts) instead. */
/* fw-side names for the host contract's values (nss_abi.h is the one definition). The lane
 * IMEM carves are lane.h's LANE_RING_IMEM_PA / LANE_RF_IMEM_PA, from the NSS_IMEM_* values. */

/* ★ TCL SW_COOKIE, partitioned by lane. The cookie is the WCSS TQM's descriptor handle and must
 * be globally unique across worker lanes: two live TX descriptors with one id corrupt TQM
 * tracking and stall the shared TX pipe for every lane. */
/* ★ The cookie must ALSO be unmistakable to ath11k: DL_TX_COOKIE_MARK sets a bit outside
 * the msdu_id range ath11k allocates from, so the host drops our completions before its idr
 * lookup and can never free a live skb for one of them. The 16-bit seq is only a generation tag
 * on a buffer-keyed slot. */
#define DL_TX_COOKIE_MARK	NSS_DL_TX_COOKIE_MARK
#define DL_TX_COOKIE(li, seq)	(DL_TX_COOKIE_MARK | (((seq) & 0xffffu) << 2) | ((li) & 0x3u))
#define DL_TX_COOKIE_SEQ(ck)	(((ck) >> 2) & 0xffffu)
#define DL_TX_COOKIE_LANE(ck)	((ck) & 0x3u)
#define DL_BUFSZ	NSS_DL_BUFSZ	/* RXFILL buffer size default (dl_rf_bufsz fallback) */
#define EXC_ENT_SZ	NSS_EXC_ENT_SZ	/* exception ring slot stride (one UBI32 cache line) */
#define RBR_ENT_SZ	NSS_RBR_ENT_SZ	/* rx-error return ring slot stride: {paddr|pdev, info1}. Packed, NOT
				 * line-aligned like the exc ring -- the host produces these under its
				 * own spinlock and the fw only ever READS them, so there is no
				 * producer-writeback-vs-consumer-write race to keep off one line. */
#define FW_PASS_IDLE_CADENCE	NSS_PASS_IDLE_CADENCE	/* publish nss_pass every 1<<6 idle passes (~2ms). MUST stay far
					 * below the host F1.2 freeze window (100ms, patch 968) or F1.2
					 * flaps — cross-asserted vs the host NSS_PASS_IDLE_CADENCE. */

struct mbox {
	/* 0x000..0x1ff: UPLINK (WiFi->WAN) H2N config — restored for the per-lane REO reap.
	 * ath11k's handoff publishes REO dest-ring + SW2RXDMA-refill geometry here; the fw reaps
	 * REO -> egress_edma to WAN -> recycles the WiFi RX buf to its pdev refill ring.
	 * isr/reap_en/bounce/hmt_n stay retired (single-role); only REO+refill+inject geometry
	 * is live. Offsets are the historical ABI. */
	h2n_u32 go;		/* 0x000 H2N: REO OWNERSHIP word. 2 = the HOST
					 * granted the fw the UL REO rings (written ONLY by the host: nss-wifi's
					 * relay tick at the grant); anything else = the host owns
					 * them natively -> the lane loop MUST NOT reap REO. dl_spsc arms the
					 * GEOMETRY, not ownership: two reapers consuming the same REO+refill
					 * rings corrupt the buffer pool and crash the SoC. The liveness fallback, a
					 * revoke and the teardown write 0; the fw re-seeds tp=live HP at
					 * every 0->2 grant (never replays a native-consumed backlog). The DL
					 * path (EDMA ring4) is fw-exclusive and stays dl_spsc-gated.
					 * A revoke takes effect at the NEXT pass's GO read; each lane
					 * acknowledges the GO it acted on in DL_PUB_GOACK. */
	h2n_u32 n_reo;		/* 0x004 H2N: num REO dest rings the fw reaps (<= MAX_RING) */
	h2n_u32 n_refill;		/* 0x008 H2N: num SW2RXDMA refill rings (per-pdev) */
	h2n_u32 test_park;		/* 0x00c H2N TEST: bit li parks worker lane li (MBF_TEST_PARK) */
	h2n_u32 shutdown;		/* 0x010 H2N (ABI 3.1): a new nonzero sequence asks for the shutdown
					 * manifest (lane_shutdown); read only under GO=0 */
	h2n_u32 pcie_hold;		/* 0x014 H2N (ABI 3.4): nonzero = no PCIe register write (MBF_PCIE_HOLD);
					 * read with GO each pass */
	h2n_u32 lane_gone;		/* 0x018 H2N (ABI 3.4): bit li = lane li's radio is gone: drain and drop
					 * (MBF_LANE_GONE); read with GO each pass */
	volatile u8  _rsv01c[0x040 - 0x01c];
	h2n_u32 reo[4][8];		/* 0x040 H2N: LEGACY one-device REO table (ABI v2 reads NSS_RGN_ULGEOM_PA) */
	h2n_u32 ref[4][8];		/* 0x0c0 H2N: LEGACY one-device refill table (ABI v2: the UL geom carve) */
	h2n_u32 dscp_tid[NSS_DSCP_TID_WORDS];	/* 0x140 H2N (ABI 3.4): DSCP -> TID, 4 bits each (MBF_DSCP_TID) */
	h2n_u32 dscp_magic;		/* 0x160 H2N: NSS_DSCP_TID_MAGIC once dscp_tid is a table */
	h2n_u32 inj_base;		/* 0x164 H2N: EDMA-TX inject ring base (0=disabled) */
	h2n_u32 inj_capmask;	/* 0x168 H2N: inject descs-1 (power of 2) */
	h2n_u32 _rsvd_inj_port;	/* 0x16c reserved (was inj_port, retired in ABI 3) */
	h2n_u32 inj_hp_pa;		/* 0x170 H2N: EDMA-TX inject ring HP doorbell paddr (fw self-rings via moveio) */
	h2n_u32 _rsvd_bounce_base;	/* 0x174 reserved (was bounce_base, retired in ABI 3) */
	h2n_u32 inj_cidx;		/* 0x178 H2N: inject ring start slot (CONS at setup) */
	h2n_u32 _rsvd_bounce_capmask;	/* 0x17c reserved (was bounce_capmask, retired in ABI 3) */
	h2n_u32 up_desc_sz;	/* 0x180 H2N: hal_rx_desc size (handoff m[20]) for frame_locate */
	h2n_u32 up_is_qcn;		/* 0x184 H2N: 0=ipq8074 SoC RX layout, 1=qcn9074 */
	h2n_u32 cmpl_prod_pa;	/* 0x188 H2N: EDMA TxCmpl ring PROD reg paddr (EDMA-written; fw reads to drain) */
	h2n_u32 cmpl_cons_pa;	/* 0x18c H2N: EDMA TxCmpl ring CONS reg paddr (fw advances = frees TX descriptors) */
	h2n_u32 ul_geom_pa;	/* 0x190 H2N (ABI v2): NSS_RGN_ULGEOM_PA once uplinkarm staged the REO/refill
				 * tables of every offloaded device there; 0 = no uplink geometry */
	volatile u8  _rsv194[0x1b8 - 0x194];
	h2n_u32 _rsvd_up_dmaprod;	/* 0x1b8 reserved (was up_dmaprod, retired in ABI 3) */
	h2n_u32 wctx_mode;		/* 0x1bc H2N: worker-context sampling policy. 0 = FROZEN-
					 * GATED (tid0 samples a worker's banked PC/trap only after its DL pass
					 * counter has not moved for 256 ticks -- a context's banked registers
					 * are read only while it is halted, so a running one is not
					 * sampled); 1 = every 64 ticks unconditionally (A/B: does the debug
					 * read itself perturb a live worker?); 2 = off. */
	volatile u8  _rsv1c0[0x200 - 0x1c0];

	/* ---- datapath liveness / throughput telemetry (N2H) ---- */
	n2h_u32 heartbeat;		/* 0x200 N2H: fw liveness counter */
	n2h_u32 done;		/* 0x204 N2H: */
	n2h_u32 total;		/* 0x208 N2H: aggregate reaped (tid0 sums per-lane counters) */
	n2h_u32 tick;		/* 0x20c N2H: tid0's ticker (ABI 3.3): [7:0] NSS_FW_TICK_SPIN (a register
				 * spin, the core never idles) or NSS_FW_TICK_HW (tid0 suspends on the
				 * realtime comparator), [31:8] the tick period in 25 MHz MPTVAL ticks */
	n2h_u32 wpc[2];		/* 0x210 N2H: banked PC of worker HW tid 2+i, sampled by tid0
					 * via nss_ctx_pc (was the RETIRED per[0..1]). 0 = never sampled. */
	n2h_u32 wtrap[2];		/* 0x218 N2H: trap_cause of worker HW tid 2+i (was per[2..3]).
					 * High bit set by tid0 = "sampled while FROZEN" (pass counter stalled). */
	n2h_u32 reo_tp[4];		/* 0x220 N2H REO TP (fw consumed index) -- unused, 4 words */
	n2h_u32 ref_hp[4];		/* 0x230 N2H refill HP (fw produced index) -- unused, 4 words */
	volatile u8  _rsv240[0x24c - 0x240];
	n2h_u32 inj_head;		/* 0x24c N2H inject descriptors produced */
	volatile u8  _rsv250[0x270 - 0x250];

	/* ---- TCL (WiFi TX) egress config: vdev ctx read by load_txv_cfg (shared);
	 * the tx_base/hp/nent/esize/rbm/hp_pa RING geometry is the N=1 shared-ring
	 * fallback (load_tcl_shared) used only when dl_lane_geom==0 ---- */
	h2n_u32 tx_base;		/* 0x270 H2N: TCL data ring base paddr */
	h2n_u32 tx_hp;		/* 0x274 H2N: current SW HP (word offset) */
	h2n_u32 tx_nent;		/* 0x278 H2N: num entries */
	h2n_u32 tx_esize;		/* 0x27c H2N: entry size (words) */
	h2n_u32 tx_rbm;		/* 0x280 H2N: RET_BUF_MGR id */
	h2n_u32 tx_hp_pa;		/* 0x284 H2N: TCL HP doorbell (MMIO phys) */
	h2n_u32 tx_tclmeta;	/* 0x288 H2N: vdev tcl_metadata (CMD_NUM) */
	h2n_u32 tx_search;		/* 0x28c H2N: search_type | addr_en<<8 | encap<<16 | encrypt<<24 */
	h2n_u32 tx_ast;		/* 0x290 H2N: ast_hash | ast_idx<<16 (bss ast) */
	h2n_u32 tx_lmac;		/* 0x294 H2N: lmac_id | pdev<<8 | tid<<16 */
	/* ---- dst-MAC -> vdev resolve tables (H2N) ---- */
	h2n_u32 tx_peer_tbl;	/* 0x298 H2N: 'PEER' table phys (per-dev slot), 0=off (was 0x2b4;
					 * moved so cache line 0x2a0 below is fw-owned end-to-end) */
	h2n_u32 tx_vdev_tbl;	/* 0x29c H2N: 'TDEV' table phys (per-dev slot) (was 0x2b8) */

	/* ---- ★ SINGLE-OWNER CACHE-LINE LAW: every 32-byte line of this struct must be written by
	 * ONE side only, or else every fw publish on it is an uncached moveio. A cached flush writes
	 * back the whole line and reverts host-written fields sharing it. build/line-lint.sh enforces
	 * it. ---- */
	n2h_u32 dl_phase;		/* 0x2a0 N2H: hot-path STEP marker (per lane li in low byte, stage in high
					 * bytes) — poll from host during bidir; where it FREEZES = the silent-hang
					 * stage. (was 0x338 — fw-flushed EVERY PASS on the dl_ddr_poll knob line!) */
	n2h_u32 dl_completed;	/* 0x2a4 N2H: TX completions reaped (was 0x320) */
	n2h_u32 dl_badbuf;		/* 0x2a8 N2H diag: SPSC/reap bufs rejected as out-of-DDR (was 0x348,
					 * sharing the dl_spsc/dl_nent/dl_lane_geom/dl_idle_io knob line) */
	n2h_u32 dl_throttled;	/* 0x2ac N2H: frames dropped by the in-flight cap (was 0x308, polluting
					 * the H2N dl_rf_bufsz/dl_wbm_* geometry line) */
	n2h_u32 int_seen[4];	/* 0x2b0 N2H diag (ABI 3.3): int_stat0..3 OR-accumulated by tid0 every tick
					 * while the idle lanes are parked: which interrupt sources ever latch */
	volatile u8  _rsv2c0[0x2d0 - 0x2c0];	/* 0x2c0 line free */

	/* ---- downlink reap/egress config + telemetry ---- */
	h2n_u32 dl_prehdr;		/* 0x2d0 H2N: EDMA RX pre-header size (bytes; 32) */
	volatile u8  _rsv2d4[0x2f0 - 0x2d4];	/* 0x2e4 was dl_rf_hp (H2N, moved to 0x308) — line
						 * 0x2e0 is now fw-owned (dl_reaped..dl_done flushes).
						 * ⚠ NOT free despite the name: the legacy dlcont/dllive
						 * synthetic arm still writes 0x2d4 (dl_hp), 0x2d8 (dl_hp_pa),
						 * 0x2dc/0x2e0/0x2e8/0x2ec from the host. Do not allocate here. */
	n2h_u32 dl_reaped;		/* 0x2f0 N2H: rxdesc entries reaped */
	n2h_u32 dl_resolved;	/* 0x2f4 N2H: frames resolved + injected */
	n2h_u32 dl_missed;		/* 0x2f8 N2H: frames dropped (no peer) */
	n2h_u32 dl_done;		/* 0x2fc N2H: 0xD10E.... when the lane armed */
	h2n_u32 dl_rf_bufsz;	/* 0x300 H2N: rxfill buffer size (word1 on recycle) */
	h2n_u32 dl_inflight_cap;	/* 0x304 H2N: max in-flight TCL descriptors (0=unbounded) */
	h2n_u32 dl_rf_hp;		/* 0x308 H2N: rxfill prefill (rf_hp prime = dlnbuf) (was 0x2e4;
					 * 0x308 was dl_throttled, moved to 0x2ac — this line is H2N geometry) */
	h2n_u32 dl_wbm_base;	/* 0x30c H2N: WBM2SW completion ring base paddr (0=off) */
	h2n_u32 dl_wbm_hp_pa;	/* 0x310 H2N: HW-produced HP shadow (coherent DDR, word off) */
	h2n_u32 dl_wbm_nent;	/* 0x314 H2N: WBM ring entries */
	h2n_u32 dl_wbm_esize;	/* 0x318 H2N: WBM ring entry size (words) */
	h2n_u32 dl_wbm_tp_pa;	/* 0x31c H2N: consumer TP doorbell (MMIO phys) */
	h2n_u32 _rsvd_exc_dup_refuse;	/* 0x320 reserved (was exc_dup_refuse, retired in ABI 3) */
	h2n_u32 ul_inflight_cap;	/* 0x324 H2N: max EDMA-TX injects per reap batch (0=unbounded). Caps the
					 * frames INJECTED per reap_pass call so a burst can't exceed the EDMA->PPE
					 * in-flight credit (~8; AXI hard-lock at ~40M UL). Host sets it
					 * at uplinkarm. (was 0x388 on the fw-flushed nss_pass line) */
	h2n_u32 _rsvd_ul_refill_db_batch;	/* 0x328 reserved (was ul_refill_db_batch, retired in ABI 3) */
	h2n_u32 _rsvd_ul_idle_reap_cadence;	/* 0x32c reserved (was ul_idle_reap_cadence, retired in ABI 3) */
	h2n_u32 _rsvd_dl_wbm_desc;	/* 0x330 reserved (was dl_wbm_desc, retired in ABI 3) */
	h2n_u32 _rsvd_dl_ddr_poll;	/* 0x334 reserved (was dl_ddr_poll, retired in ABI 3) */
	h2n_u32 _rsvd_exc_bp_reclaim;	/* 0x338 reserved (was exc_bp_reclaim, retired in ABI 3) */
	h2n_u32 _rsvd_role_sep;	/* 0x33c reserved (was role_sep, retired in ABI 3) */
	h2n_u32 dl_spsc;		/* 0x340 H2N: config-READY flag (host sets LAST; the lanes
					 * wait_config_ready() on it before egressing) */
	h2n_u32 dl_nent;		/* 0x344 H2N: DL EDMA RXDESC/RXFILL ring depth (entries, power of 2,
					 * 64..4096; 0 = legacy 512). MUST match the depth the host programmed
					 * into the EDMA ring SIZE regs — the fw wraps cons at this and masks
					 * the RXFILL HP with it; a mismatch (host dlnent=1024, fw 512) makes
					 * the reap freeze after one ring pass + posts backward RXFILL PRODs. */
	volatile u8  _rsv348[0x34c - 0x348];	/* 0x348 was dl_badbuf (fw, moved to 0x2a8 — its flush
						 * on the dl_spsc line = the "03 03" spsc-clobber class) */
	h2n_u32 dl_lane_geom;	/* 0x34c H2N: phys ptr to the per-lane {TCL,WBM} ring-geometry
					 * table (struct lane_geom[] in DDR; 0=off -> lanes use the
					 * shared tx_ + dl_wbm_ singular fields, i.e. N=1). Each worker
					 * lane li=tid-1 reads entry[li]; see struct lane_geom in
					 * nss_hmt_engines.c. The shared vdev egress ctx (tclmeta/
					 * search/ast/lmac) stays in tx_* -- only the per-lane RING
					 * geometry (base+doorbells) is tabled. */
	/* ---- EAPOL/control-frame EXCEPTION ring (offload=Y): NSS produces excepted-buf entries here
	 * (32B stride/slot, one UBI32 cache line per slot to keep the producer's writeback off the
	 * host's return writes); ath11k (patch 961 ath11k_nss_exc_deliver) idr-finds each cookie,
	 * delivers the EAPOL to mac80211 so the 4-way/GTK-rekey completes under offload=Y, and writes a
	 * replacement rxbuf {paddr|pdev, cookie} back into the consumed slot for exc_ret_reclaim. ---- */
	h2n_u32 _rsvd_dl_idle_io;	/* 0x350 reserved (was dl_idle_io, retired in ABI 3) */
	h2n_u32 dl_pool_lo;	/* 0x354 H2N: DL frame-buffer pool lower bound (INCLUSIVE) for the
					 * fw's buf_oob garbage filter. The pool is NOT always inside the
					 * nss_region carve: the 6 GHz QCN9074 (PCIe) cannot DMA nss_region,
					 * so its pool is dma_alloc_coherent and lands wherever the 32-bit DMA
					 * zone allows (e.g. 0x5cac0000); a fixed 0x40000000..0x48000000
					 * window would reject every 6 GHz frame as out-of-bounds.
					 * 0 = fall back to the legacy window (back-compat). */
	h2n_u32 dl_pool_hi;	/* 0x358 H2N: DL frame-buffer pool upper bound (EXCLUSIVE) */
	h2n_u32 exc_base;		/* 0x35c H2N: exception ring base paddr (0=off) */
	h2n_u32 exc_capmask;	/* 0x360 H2N: ring slots-1 (power of 2) */
	n2h_u32 exc_head;		/* 0x364 N2H: NSS produce index (ath11k consumes up to here) */
	n2h_u32 dl_corrected;	/* 0x368 N2H diag: reaped REO word0 != canonical buf_table[cookie] -> a
					 * torn/continuation word0 that the cookie->pool-base lookup CORRECTED
					 * before recycle (>0 under bidir on contended air, ~0 in UL-only clean air). */
	h2n_u32 buftab_base;	/* 0x36c H2N: phys base of the LIVE cookie->buffer-paddr table
					 * (NSS_RGN_BUFTAB_PA; u32[NSS_BUFTAB_PDEVS][NSS_BUFTAB_IDS]). The HOST
					 * is the single writer (stamps every SW2RXDMA refill idr_alloc, clears
					 * idr_remove), so refill_recycle recycles the paddr ath11k CURRENTLY has
					 * mapped for a cookie, never the arm-time snapshot that rots under host
					 * cookie churn (native reap / exc-replace) = the SoC heap-corruption
					 * panic. 0 => fall back to the fw's arm-time .bss buftab_build. */
	/* ---- Fast-path B flow-set: the host offloads established WiFi uplink flows into the PPE
	 * and publishes their pre-NAT 5-tuples here; the fw injects only frames whose 5-tuple is in
	 * the set and excepts everything else to the host, so a new flow's first packets still reach
	 * conntrack. ---- */
	h2n_u32 fp_set_base;	/* 0x370 H2N: flow-set table base paddr (0=off) */
	h2n_u32 fp_set_capmask;	/* 0x374 H2N: table buckets-1 (power of 2) */
	n2h_u32 fp_injected;	/* 0x378 N2H diag: frames injected (set hit) */
	n2h_u32 fp_seeded;		/* 0x37c N2H diag: unicast excepted as seed/miss */
	/* recycle-lag diagnosis: refill_recycle returns 0 for two
	 * reasons; split them so the WCSS-pool-starvation cause is measurable. */
	n2h_u32 refg_dup;		/* 0x380 N2H diag: recycles rejected by refg_admit (dup-gate) */
	n2h_u32 refill_nopd;	/* 0x384 N2H diag: recycles skipped (pd>=n_refill or !rf_base[pd]) */
	/* line 0x380 is now fw-owned N2H end-to-end: the ul_inflight_cap/ul_refill_db_batch/
	 * ul_idle_reap_cadence H2N knobs moved to the 0x320 H2N line — nss_pass is flushed
	 * every 64 passes, and its line writeback was re-publishing fw-stale knob bytes over
	 * the host's uplinkarm writes (single-owner-line law, see 0x2a0). */
	n2h_u32 fp_miss_why;	/* 0x388 N2H diag: WHY the last fp_lookup missed, so a
				 * layout reject is distinguishable from a real table
				 * miss (fp_seeded counts BOTH identically). Encoding:
				 * [7:0] reason 1=etype!=0800 2=IHL!=5 3=proto!=tcp/udp
				 * 4=5-tuple not in set 5=v6 version 6=IPv4 fragment
				 * 7=frame too short; [15:8]=b[12] [23:16]=b[13]
				 * (the observed etype) [31:24]=b[14] (ver|IHL).
				 * Last-miss-wins; 0x388 was ul_inflight_cap (moved to 0x324). */
	n2h_u32 ul_throttled;	/* 0x38c N2H diag: reap_pass calls that hit the cap (bursts bounded) */
	n2h_u32 fw_build;		/* 0x390 N2H: which BUILD-TIME variant knobs this blob was
				 * baked with, so a running box self-describes. fw_lanes
				 * already exposes LANE_COUNT, but SUSPEND/DDRPOLL/IDLEIO
				 * did not -- and the shipped filename does not match the
				 * variant (nss-wifi-3l.bin is really the -susp build), so a
				 * result could be attributed to the wrong blob. Encoding:
				 * the NSS_FWB_* bits (nss_abi_core.h) and [31:24] LANE_COUNT;
				 * [23:8] is free (the idle-I/O and DDR-poll knobs are gone).
				 * 0x390 was ul_refill_db_batch (H2N, moved to 0x328). */
	n2h_u32 nss_pass;		/* 0x394 N2H: datapath-pass counter. The host F1.2 liveness gate
					 * (ath11k dp_rx.c ath11k_nss_fw_alive) keys on THIS field: if it
					 * freezes for 8 RX polls the host quiesces the fw and resumes
					 * NATIVE reap (double-own hazard). Must advance while armed.
					 * It is a LIVENESS word, never a stop signal: every lane publishes
					 * it on every path at the idle cadence whatever GO says, so it does
					 * NOT freeze after a revoke (GO=0). The quiesce handshake is the
					 * per-lane GO ack (DL_PUB_GOACK).
					 * (ath11k-patch-pinned at 0x394 — do NOT move; the knobs moved instead.) */
	n2h_u32 ul_db_rung;	/* 0x398 N2H diag: # times the refill-HP doorbell was actually rung.
					 * Proves the ul_refill_db_batch cadence is live: with batch=1 this
					 * tracks reaping passes; with batch=32 it drops ~32x (== the WCSS-
					 * reg-port write-rate cut). Unambiguous "is the fix active" readout. */
	n2h_u32 fp_hits_base;	/* 0x39c N2H: base paddr of the per-bucket fast-path HIT COUNTERS, or 0 if
				 * this blob does not publish them. One u32 per flow-set bucket, laid
				 * out immediately after the flow-set table itself. ppe_flowtable reads
				 * its flow's bucket and refreshes the nf flowtable timeout when the
				 * count advances: the HPPE's own flow counters read 0 (their enable is
				 * unknown), so without this every offloaded flow is torn down every 30 s
				 * and each wifi teardown costs an exception seed storm (doc 6.19).
				 * (0x39c was ul_idle_reap_cadence, H2N, moved to 0x32c.) */
	h2n_u32 exc_cons;		/* 0x3a0 H2N: ath11k consume index (fw backpressure watermark) */
	h2n_u32 exc_dev;		/* 0x3a4 H2N: owning ath11k device slot (0..3) stamped into each entry */
	/* ★ RX-ERROR BUFFER RETURN RING (rbr), the ath11k-963 contract. Under offload the fw is the
	 * SOLE producer into SW2RXDMA, so ath11k's RX-error handlers must not free and reallocate the
	 * buffers they see. The host re-posts each errored {paddr|pdev, info1} into this ring with the
	 * idr frozen, and the fw returns them to the refill ring, keeping the cookie<->buffer map
	 * consistent. Host writes head/base/capmask; the fw publishes rbr_returned as its cursor. */
	h2n_u32 rbr_head;		/* 0x3a8 H2N: host produce index (monotonic) */
	h2n_u32 rbr_base;		/* 0x3ac H2N: rbr ring base paddr (0 = ring off) */
	h2n_u32 rbr_capmask;	/* 0x3b0 H2N: ring slots-1 (power of two minus 1) */
	h2n_u32 fastpath_en;	/* 0x3b4 H2N (ath11k-written, fw READ-ONLY): offload
					 * active; gates the flow-set classify (0 = except-all
					 * slow path, the proven connectivity baseline). */
	h2n_u32 fp_salt;		/* 0x3b8 H2N (qca_ppe-written): flow-set MAC-tag salt (nss_fp_mactag) */
	volatile u8  _rsv3bc[0x3c0 - 0x3bc];
	n2h_u32 rbr_returned;	/* 0x3c0 N2H: rbr slots the fw has consumed = its tail cursor.
					 * The host's fullness check is (head - rbr_returned) vs capmask,
					 * SIGNED, and it seeds rbr_head from this word at arm — so this is
					 * a contract field, not a diagnostic. It owns cache line 0x3c0
					 * alone (dl_wbm_* were moved to 0x3e0 for exactly that reason). */
	volatile u8  _rsv3c4[0x3e0 - 0x3c4];	/* 0x3c4..0x3cc was dl_wbm_ok/err/laststat — moved to
						 * 0x3e0: their fw flush shares line 0x3c0 with the
						 * ath11k-owned rbr_returned (0x3c0) = single-owner
						 * violation (host-side rbr writes could be clobbered) */
	n2h_u32 dl_wbm_ok;		/* 0x3e0 N2H DIAG: DL TX completions with success status (TQM ACKed / HTT OK) */
	n2h_u32 dl_wbm_err;	/* 0x3e4 N2H DIAG: DL TX completions with error/drop status */
	n2h_u32 dl_wbm_laststat;	/* 0x3e8 N2H DIAG: raw release-info0 word of the last DL completion */
	volatile u8  _rsv3ec[0x3f0 - 0x3ec];
	n2h_u32 abi_stamp;		/* 0x3f0 N2H: baked NSS_ABI_STAMP (md5 of the host contract
					 * header), published before wait_config_ready. The host
					 * refuses to arm a blob whose stamp != its own bake. */
	n2h_u32 fw_lanes;		/* 0x3f4 N2H: LANE_COUNT the blob was built with (the host verifies) */
	n2h_u32 abi_version;	/* 0x3f8 N2H: baked NSS_ABI_VERSION (major.minor; the host refuses another major) */
	volatile u8  _rsv3fc[0x400 - 0x3fc];	/* pad to the 0x400 control-block size */
};

/* Fast-path B flow-set entry (host writes, NSS reads): the layout and the hash are
 * defined ONCE, in the host contract (nss_abi.h: NSS_FP_W_*, nss_fp_hash), because
 * the host's copy lives in a kernel driver that cannot include this file -- two
 * hand-kept copies of a hash is how a flow-set arms the wrong bucket silently. */
#ifdef NSS_FP_FLOW_VALID
#define FP_FLOW_VALID	NSS_FP_FLOW_VALID	/* w3 bit8: entry live */
#define fp_hash		nss_fp_hash
#else
/* A contract header from before the layout moved there (the 6.12 tree's). Kept only so
 * that tree still builds, byte-identical to its golden; it goes when that tree does. */
#define FP_FLOW_VALID	(1u << 8)
static inline u32 fp_hash(u32 sip, u32 dip, u16 sp, u16 dp, u8 proto)
{
	u32 h = sip * 2654435761u + dip * 40503u +
		(((u32)sp << 16) ^ dp) + proto;
	h ^= h >> 15;
	return h;
}
#endif
#ifdef NSS_FP_FLOW_V6
#define FP_FLOW_V6	NSS_FP_FLOW_V6		/* w3 bit9: w0/w1 are folded IPv6 addresses */
#define fp_fold6	nss_fp_fold6
#else
#define FP_FLOW_V6	0u			/* a contract without IPv6 entries: v6 stays slow */
#endif
#ifdef NSS_FP_L2_PROTO
#define FP_FLOW_L2	NSS_FP_L2_PROTO		/* w3 proto byte of a layer-2 (bridged) entry */
#define FP_L2_EG	NSS_FP_L2_EG		/* w2 bit31: the egress word is live */
#define FP_L2_PORT_MASK	NSS_FP_L2_PORT_MASK
#define FP_L2_VID_SH	NSS_FP_L2_VID_SH
#define FP_L2_VID_MASK	NSS_FP_L2_VID_MASK
#else
#define FP_FLOW_L2	0u			/* a contract without layer-2 entries: bridged stays slow */
#define FP_L2_EG	0u
#define FP_L2_PORT_MASK	0u
#define FP_L2_VID_SH	0
#define FP_L2_VID_MASK	0u
#endif
#ifdef NSS_FP_TAG_SH
#define fp_mactag	nss_fp_mactag		/* w3 bits 10..31: the client MAC's salted tag */
#else
#define fp_mactag(s, h, l)	0u
#endif

/* ---- fw-internal layout pin: every surviving field static-asserted to its ABI
 * offset, so an insertion/reorder/pad miscount fails the fw build. ---- */
#define MBOX_AT(f, o) \
	_Static_assert(__builtin_offsetof(struct mbox, f) == (o), \
		       "mbox." #f " drifted from ABI offset " #o)
MBOX_AT(go,              0x000);
MBOX_AT(n_reo,           0x004);
MBOX_AT(n_refill,        0x008);
MBOX_AT(test_park,       0x00c);
MBOX_AT(shutdown,        0x010);
MBOX_AT(pcie_hold,       0x014);
MBOX_AT(lane_gone,       0x018);
MBOX_AT(reo,             0x040);
MBOX_AT(ref,             0x0c0);
MBOX_AT(dscp_tid,        0x140);
MBOX_AT(dscp_magic,      0x160);
MBOX_AT(inj_base,        0x164);
MBOX_AT(inj_capmask,     0x168);
MBOX_AT(inj_hp_pa,       0x170);
MBOX_AT(inj_cidx,        0x178);
MBOX_AT(up_desc_sz,      0x180);
MBOX_AT(up_is_qcn,       0x184);
MBOX_AT(cmpl_prod_pa,    0x188);
MBOX_AT(cmpl_cons_pa,    0x18c);
MBOX_AT(ul_geom_pa,      0x190);
MBOX_AT(heartbeat,       0x200);
MBOX_AT(tick,            0x20c);
MBOX_AT(wctx_mode,       0x1bc);
MBOX_AT(wpc,             0x210);
MBOX_AT(wtrap,           0x218);
MBOX_AT(reo_tp,          0x220);
MBOX_AT(ref_hp,          0x230);
MBOX_AT(inj_head,        0x24c);
MBOX_AT(done,            0x204);
MBOX_AT(total,           0x208);
MBOX_AT(tx_base,         0x270);
MBOX_AT(tx_hp,           0x274);
MBOX_AT(tx_nent,         0x278);
MBOX_AT(tx_esize,        0x27c);
MBOX_AT(tx_rbm,          0x280);
MBOX_AT(tx_hp_pa,        0x284);
MBOX_AT(tx_tclmeta,      0x288);
MBOX_AT(tx_search,       0x28c);
MBOX_AT(tx_ast,          0x290);
MBOX_AT(tx_lmac,         0x294);
MBOX_AT(tx_peer_tbl,     0x298);
MBOX_AT(tx_vdev_tbl,     0x29c);
MBOX_AT(dl_prehdr,       0x2d0);
MBOX_AT(dl_pool_lo,      0x354);
MBOX_AT(dl_pool_hi,      0x358);
MBOX_AT(dl_rf_hp,        0x308);
MBOX_AT(dl_reaped,       0x2f0);
MBOX_AT(dl_resolved,     0x2f4);
MBOX_AT(dl_missed,       0x2f8);
MBOX_AT(dl_done,         0x2fc);
MBOX_AT(dl_rf_bufsz,     0x300);
MBOX_AT(dl_inflight_cap, 0x304);
MBOX_AT(dl_throttled,    0x2ac);
MBOX_AT(int_seen,        0x2b0);
MBOX_AT(dl_wbm_base,     0x30c);
MBOX_AT(dl_wbm_hp_pa,    0x310);
MBOX_AT(dl_wbm_nent,     0x314);
MBOX_AT(dl_wbm_esize,    0x318);
MBOX_AT(dl_wbm_tp_pa,    0x31c);
MBOX_AT(dl_completed,    0x2a4);
MBOX_AT(dl_phase,        0x2a0);
MBOX_AT(dl_spsc,         0x340);
MBOX_AT(dl_nent,         0x344);
MBOX_AT(dl_badbuf,       0x2a8);
MBOX_AT(dl_lane_geom,    0x34c);
MBOX_AT(exc_base,        0x35c);
MBOX_AT(exc_capmask,     0x360);
MBOX_AT(exc_head,        0x364);
MBOX_AT(dl_corrected,    0x368);
MBOX_AT(buftab_base,     0x36c);
MBOX_AT(fp_set_base,     0x370);
MBOX_AT(fp_set_capmask,  0x374);
MBOX_AT(fp_injected,     0x378);
MBOX_AT(fp_seeded,       0x37c);
MBOX_AT(fp_miss_why,     0x388);
MBOX_AT(fw_build,        0x390);
MBOX_AT(refg_dup,        0x380);
MBOX_AT(refill_nopd,     0x384);
MBOX_AT(ul_inflight_cap, 0x324);
MBOX_AT(ul_throttled,    0x38c);
MBOX_AT(ul_db_rung,      0x398);
MBOX_AT(fastpath_en,     0x3b4);
MBOX_AT(fp_salt,         0x3b8);
MBOX_AT(nss_pass,        0x394);
MBOX_AT(fp_hits_base,    0x39c);
MBOX_AT(exc_cons,        0x3a0);
MBOX_AT(exc_dev,         0x3a4);
MBOX_AT(rbr_head,        0x3a8);
MBOX_AT(rbr_base,        0x3ac);
MBOX_AT(rbr_capmask,     0x3b0);
MBOX_AT(rbr_returned,    0x3c0);
MBOX_AT(dl_wbm_ok,       0x3e0);
MBOX_AT(dl_wbm_err,      0x3e4);
MBOX_AT(dl_wbm_laststat, 0x3e8);
MBOX_AT(abi_stamp,       0x3f0);
MBOX_AT(fw_lanes,        0x3f4);
MBOX_AT(abi_version,     0x3f8);
_Static_assert(sizeof(struct mbox) == 0x400, "struct mbox must span the 0x400 control block");
#undef MBOX_AT

/* core-agnostic: derive from the per-core build base NSS_BASE (-D at compile). */
#define MB	((struct mbox *)(NSS_BASE + 0x210000u))
#define LIVE	((volatile u32 *)(NSS_BASE + 0x200000u))

/* Per-HW-tid BOOT BREADCRUMB (diag; no ABI change). One u32 per HW context just past the mbox
 * struct, inside the host's mailbox mapping. Each boot milestone ORs a bit in, so a context that
 * never ran shows how far it reached. */
#define BCRUMB(hwtid) ((volatile u32 *)(NSS_BASE + NSS_MB0_OFF + NSS_CRUMB_BOOT + ((hwtid) & 0xfu) * 4u))
#define BC_DISPATCH	0x01u
#define BC_ENGTOP	0x02u
#define BC_CFGREADY	0x04u
#define BC_CFGLOADED	0x08u
#define BC_REAPLOOP	0x10u
#define BC_PARKED	0x20u	/* lane's geom-table entry was all-zero (unstaged) -> parked, no reap/egress */
#define BC_POSTCFG	0x40u	/* load_lane_cfg RETURNED (bisects a hang INSIDE load_lane_cfg vs after) */
#define BC_POSTWBM	0x80u	/* WBM_BOOTSTRAP done (bisects WBM_BOOTSTRAP vs uplink_load_cfg+reads) */
/* OR `bits` into HW-context `hwtid`'s breadcrumb + write it back to DDR so the host's
 * uncached ul_mb0 read sees it. The raw volatile/cast live here (mbox.h, NOT a linted
 * datapath .c) so call sites stay handle-clean; nss_flush (platform.h) is in scope at
 * every expansion. Boot-time only (once per milestone) -> the DDR nss_flush cost is moot. */
/* ★ MOVEIO, not a cached RMW + nss_flush: the breadcrumbs are written at points every worker
 * reaches at the same instant, and concurrent cache ops there can lose arbitration and hang a
 * thread. */
#define BCRUMB_A(hwtid) (NSS_BASE + NSS_MB0_OFF + NSS_CRUMB_BOOT + ((hwtid) & 0xfu) * 4u)
#define BC_MARK(hwtid, bits) tcm_io_write(BCRUMB_A(hwtid), tcm_io_read(BCRUMB_A(hwtid)) | (bits))
/* Second breadcrumb word per HW tid (NSS_BASE+0x210440+tid*4) for SUB-STAGE bisect
 * inside a single function (load_lane_cfg) -- same window/no-ABI rationale as BCRUMB. */
#define BCRUMB2_A(hwtid) (NSS_BASE + NSS_MB0_OFF + NSS_CRUMB_BC2 + ((hwtid) & 0xfu) * 4u)
/* MOVEIO (uncorruptible, immediately visible): a cached write plus nss_flush is
 * QUEUED, so a lane hung at a later cache op would leave its last sub-stage crumb stuck in
 * the write queue, invisible. moveio bypasses the cache
 * entirely, so the crumb pinpoints EXACTLY where a hung config thread died. */
#define BC2_INIT(hwtid, bits) tcm_io_write(BCRUMB2_A(hwtid), (bits))
#define BC2_MARK(hwtid, bits) tcm_io_write(BCRUMB2_A(hwtid), tcm_io_read(BCRUMB2_A(hwtid)) | (bits))
#if NSS_DIAG
#define DIAG_BC2_INIT(hwtid, bits)	BC2_INIT(hwtid, bits)
#define DIAG_BC2_MARK(hwtid, bits)	BC2_MARK(hwtid, bits)
#else
#define DIAG_BC2_INIT(hwtid, bits)	do { (void)(hwtid); } while (0)
#define DIAG_BC2_MARK(hwtid, bits)	do { (void)(hwtid); } while (0)
#endif
/* ★ MOVEIO diagnostic crumb rows (NSS_BASE + row + hwtid*4), one 32B line per row so a cached
 * store never touches them. Written with an uncached moveio: no cache-maintenance op, so a
 * sibling's flush/sync cannot drop the write and the diagnostic adds no cache-op traffic. */
#define CRUMB_IO(row, hwtid, v)	tcm_io_write(NSS_BASE + (row) + ((hwtid) & 0xfu) * 4u, (v))
/* Two kinds of crumb. CRUMB_IO is for ONE-SHOT events (boot, config, park): it stays in every
 * build, because a lane that never comes up is diagnosed from exactly these rows. DIAG_CRUMB is
 * for anything on the steady-state path (per pass, per frame): each one is an uncached
 * device-window moveio, i.e. a bus round-trip on a path that is packet-rate bound, so they
 * compile to nothing unless the image is a DIAG build (gen.sh DIAG=1). */
#if NSS_DIAG
#define DIAG_CRUMB(row, hwtid, v)	CRUMB_IO(row, hwtid, v)
#else
#define DIAG_CRUMB(row, hwtid, v)	do { (void)(hwtid); (void)(v); } while (0)
#endif

/* ★ LOCATION CRUMBS FOR A PRODUCTION FREEZE (FW_LOC_CRUMBS=1, a bisect build). Off in a
 * shipped blob. When on: the per-pass dl_phase marker is published in production too, and every
 * lock-acquiring function (and every CACHE_LOCK doorbell/drain on the lane's pass) writes its site
 * code into the lane's CRUMB_PHASE2 row (/proc/nss_ul "phase2 tidN=xx@yyyy") on entry, once held,
 * and on release: low byte = site code, upper 24 bits = mptval >> 8 (~10 us units, wraps ~171 s),
 * so a frozen worker shows the last site it reached AND when. The row is chosen by the HW thread
 * id (rosr), so a crumb needs no lane argument. Codes (waiting / held / released):
 *   60/61/62 exc_produce   63/64/65 exc_reclaim   66/67/68 rbr_reclaim
 *   69/6a/6b ul_refill_pool_pass (75/76 around its HP doorbell)   6c/6d/6e ul_refill_invalidate
 *   6f/70/71 refill_recycle_locked (72/73/74 retired)
 *   78/79 dl_ring_rxfill doorbell   7a/7b dl RXFILL tcm_drain   7c/7d ul_drain inject doorbell
 *   7e/7f ul_drain TxCmpl doorbell   80/81 dl_wbm_pass drain   82/83 idle suspend */
#ifndef FW_LOC_CRUMBS
#define FW_LOC_CRUMBS	0
#endif
#if FW_LOC_CRUMBS && !defined(NSS_HOST_SHIM_H)
/* ONE shared copy in fetchable TCM (a crumb per site is a movei + a call): the row is picked by the
 * HW thread id, so the per-lane engine copies share it. */
void tcm_io_write(u32 addr, u32 val);
static __attribute__((section(".tcmtext"), noinline)) void loc_crumb(u32 code)
{
	u32 t;

	__asm__ volatile ("lsr.4 %0, rosr, #0x2" : "=r"(t));
	tcm_io_write(NSS_BASE + NSS_MB0_OFF + NSS_CRUMB_PHASE2 + (t & 0xfu) * 4u,
		     code | (*(volatile const u32 *)(unsigned long)0x3c000100u & 0xffffff00u));
}
#define LOC_CRUMB(code)	loc_crumb(code)
#else
#define LOC_CRUMB(code)	do { } while (0)
#endif

/* Arm-time facts the host guarantees before a lane runs (dl_config parks the lane otherwise):
 * TX completions are armed (wbm_base && wbm_rsize), the in-flight cap is armed (cap), and one
 * vdev is published (the per-frame dst-MAC resolve is not needed). Checking them once at arm
 * replaces runtime re-tests that would run ~22x per frame. */

/* Every image has two or more workers (LANE_COUNT >= 3), all recycling into the SAME per-pdev
 * refill rings: the cursor is one shared word per pdev, advanced and doorbelled only under
 * nss_rf_lock, and the rings are filled from the recycle pool (UL_RF_POOL). The single-worker
 * shape (its own cursor, its own doorbell) and the old per-lane interleaved slots -- which
 * starved the pool whenever one lane reaped less than another -- are gone. */
#if LANE_COUNT < 3 && !defined(NSS_HOST_TEST)	/* the host tests may simulate one worker */
#error "LANE_COUNT must be >= 3 (tid0 + two or more workers): the single-worker shape is gone"
#endif
#define CRUMB_BC3	(NSS_MB0_OFF + NSS_CRUMB_BC3)
#define CRUMB_BCVAL	(NSS_MB0_OFF + NSS_CRUMB_BCVAL)
#define CRUMB_PRIME_A	(NSS_MB0_OFF + NSS_CRUMB_PRIME_A)
#define CRUMB_PRIME_C	(NSS_MB0_OFF + NSS_CRUMB_PRIME_C)
#define CRUMB_PRIME_IO	(NSS_MB0_OFF + NSS_CRUMB_PRIME_IO)
#define CRUMB_PRIME_K	(NSS_MB0_OFF + NSS_CRUMB_PRIME_K)	/* latched knobs — ddr_poll | idle_io<<8 | wbm_on<<16 | cap<<24 */
#define CRUMB_PRIME_R	(NSS_MB0_OFF + NSS_CRUMB_PRIME_R)	/* raw mmio_rd_tcm(rf_hp_db) at cfg (RXFILL PROD reg sanity) */
#define CRUMB_PRIME_P	(NSS_MB0_OFF + NSS_CRUMB_PRIME_P)	/* raw mmio_rd_tcm(prod_db) at cfg (RXDESC PROD reg sanity) */
#define CRUMB_LOOPK	(NSS_MB0_OFF + NSS_CRUMB_LOOPK)	/* LIVE loop-top republish (first 8 passes): ddr_poll<<8 | it —
					 * cfg K says the latch was right; this shows WHEN the local flips
					 * (the frame-clobber timing: which pass/stage corrupts it) */
#define CRUMB_GATE	(NSS_MB0_OFF + NSS_CRUMB_GATE)	/* gate diagnosis — releasing lane publishes its post-release
					 * moveio READBACK; a gate-waiting lane publishes the value it OBSERVES
					 * (every ~64k spins). readback=1 + observed=0 would be impossible. */
#define CRUMB_CFGX	(NSS_MB0_OFF + NSS_CRUMB_CFGX)	/* moveio sub-stage trace through load_lane_cfg (0x10 entry ..
					 * 0x17 returning) — pinpoints WHICH cache op a hung config lane died on */
#define CRUMB_LREAP	(NSS_MB0_OFF + NSS_CRUMB_LREAP)	/* per-lane REAPED count via moveio (device window LANDS, unlike the
					 * 2nd worker's ring-counter writes which don't) — real consume observability */
#define CRUMB_LRES	(NSS_MB0_OFF + NSS_CRUMB_LRES)	/* per-lane RESOLVED count via moveio */
#define CRUMB_WBM	(NSS_MB0_OFF + NSS_CRUMB_WBM)	/* per-lane MOVEIO read of the WBM ring head (wbm_base+wbm_tp*4) —
					 * is a TX completion present that the CACHED drain missed? + wbm_tp<<24 */
#define CRUMB_GEOM	(NSS_MB0_OFF + NSS_CRUMB_GEOM)	/* per-lane geom-entry base addr the fw computed (gp = geom_pa+li*48) */
#define CRUMB_GEOM2	(NSS_MB0_OFF + NSS_CRUMB_GEOM2)	/* raw geom words the fw read: (g11 & 0xff) | (g10<<8) | (g9<<16) */
#define CRUMB_DETECT	(NSS_MB0_OFF + NSS_CRUMB_DETECT)	/* detect-side {dv low16 | cons<<16 | slotidx<<24} -- compare vs CBUF */
#define CRUMB_WBMPROD	(NSS_MB0_OFF + NSS_CRUMB_WBMPROD)	/* per-lane WBM PRODUCER index -- uncached moveio read of the WBM ring
					 * HP register (c.wbm_hp_pa = ath11k we[1], a real SRNG MMIO reg like the
					 * TP at 0x0ca37xxx, so tcm_io_read is coherency-safe -- NOT the cacheable
					 * descriptor ring). Diagnoses a multi-lane TX
					 * stall: if producer (this crumb) keeps ADVANCING while the
					 * consumer wbm_tp (DL_PUB_WBMTP) FREEZES => WCSS IS producing completions
					 * and the drain is at fault. If producer ALSO freezes
					 * == consumer => the WCSS TX pipe stalled on the lane-2 descriptor. */
#define CRUMB_POOL	(NSS_MB0_OFF + NSS_CRUMB_POOL)	/* per-lane LATCHED DL frame-pool bounds, packed
					 * (pool_lo >> 16) | ((pool_hi >> 16) << 16). Two jobs:
					 * (1) DIAGNOSTIC — confirms the host's pool window actually reached the
					 *     lane (a 0 here means the fw fell back to the legacy nss_region
					 *     window and will drop every dma_alloc/pcibuf frame as buf_oob);
					 * (2) MATERIALIZATION — reading c->pool_lo/hi back through this
					 *     side-effecting moveio store makes the load_lane_cfg stores LIVE.
					 *     Without a genuine read-back the ubi32-gcc O1 optimizer DROPS
					 *     write-only stores to the escaping `c` -- the engine would then
					 *     read bounds of 0 and discard every frame. Do NOT remove. */
#define CRUMB_IDPOOL	(NSS_MB0_OFF + NSS_CRUMB_IDPOOL)	/* per-lane LATCHED identity-recycle pool, packed
					 * (pool_base >> 16) | (pool_nbuf << 16) -- the geom POOL half as the
					 * lane read it, and the MATERIALIZATION read-back for c->pool_base/
					 * pool_nbuf (the CRUMB_POOL rule: a write-only store to the escaping
					 * `c` is dropped by ubi32-gcc O1). 0 here on a wbmid blob = the host
					 * did not publish the POOL half; the lane falls back to dl_pool_lo. */
#define CRUMB_CBUF	(NSS_MB0_OFF + NSS_CRUMB_CBUF)	/* consume's FIRST buf read (low16) | rd_pa slot idx (<<16) | cons (<<24)
					 * -- to catch the detect-vs-consume discrepancy: detect saw slotN!=0,
					 * consume read the SAME addr as 0. */
#define DL_PUB_WBMTP	(NSS_MB0_OFF + NSS_CRUMB_WBMTP)	/* per-lane N2H (row = HW tid): the lane's DRAINED WBM consumer index. NOT a
					 * crumb: with fw_rings=N the host WBM-TP relay mirrors this word into the
					 * TP register (the fw writes the register itself under db_own, ABI 3.4),
					 * so it is published on EVERY drain in EVERY build. Compiling it out
					 * leaves the completion ring full after one lap and
					 * the lane pinned at its in-flight cap. */
#define DL_PUB_GOACK	(NSS_MB0_OFF + NSS_CRUMB_GOACK)	/* per-lane N2H (row = HW tid): the GO value this lane last ACTED ON.
					 * Written by dl_ul_pass at the top of the first pass that reads a
					 * changed GO, before the n_reo early-out, so EVERY running lane acks. The
					 * GO read opens each pass, so an ack of 0 proves the pass that ran under
					 * GO=2 (reap, REO TP publish, refill doorbell) has finished. The host
					 * quiesce waits on it instead of nss_pass, which never freezes. */
#define DL_PUB_TCLHP	(NSS_MB0_OFF + NSS_CRUMB_TCLHP)	/* per-lane N2H (row = HW tid): the lane's TCL head pointer, written at every
					 * doorbell point in EVERY build. With fw_rings=N the host TCL-HP relay
					 * mirrors it into the QCN9074's TCL HP register; under db_own (ABI 3.4)
					 * the fw writes that BAR register itself. A HEAD pointer is a
					 * position: republishing an unchanged value is idempotent. */
#define CRUMB_PHASE2	(NSS_MB0_OFF + NSS_CRUMB_PHASE2)	/* EVERY-pass moveio phase trace (low byte = region code, upper 24 =
					 * pass count): 01=loop-top 03=UL-done 05=WBM-drained 06=recycled
					 * 07=pre-detect 08=detect!=0 04=batch-enter 09=batch-exit. The cached
					 * dl_phase publish is invisible once a lane hangs mid-pass (flush never
					 * runs); this moveio row pins the EXACT freeze region. */
/* BC_INIT: the FIRST milestone per HW context must ASSIGN (not OR) -- the breadcrumb
 * region is uninitialised DDR (0xffffffff), and an OR can never clear those stale bits,
 * so the readout would pin at 0xff regardless of progress. hmt_thread (BC_DISPATCH) is
 * always the first writer for a context, before its engine, so it seeds the word clean;
 * every later BC_MARK then ORs correctly. */
#define BC_INIT(hwtid, bits) do { \
	volatile u32 *bc_ = BCRUMB(hwtid); *bc_ = (bits); nss_flush((void *)bc_); \
} while (0)

/* ---- host<->fw ABI cross-check. The per-lane rows and geometry constants above are aliases
 * of nss_abi.h and cannot drift; what CAN drift is the struct mbox layout (checked field by
 * field against the host's MBF_* offsets), the counter-slot collisions, the exc-ring payload
 * (exc_bits.h) and the TX-cookie layout. Any drift fails the build. */
#define MBOX_OFF_CHECK(field, macro) \
	_Static_assert(__builtin_offsetof(struct mbox, field) == (macro), \
		       "mbox." #field " offset drifted from host " #macro)
MBOX_OFF_CHECK(go,              MBF_GO);
MBOX_OFF_CHECK(shutdown,        MBF_SHUTDOWN);
MBOX_OFF_CHECK(pcie_hold,       MBF_PCIE_HOLD);
MBOX_OFF_CHECK(lane_gone,       MBF_LANE_GONE);
MBOX_OFF_CHECK(n_reo,           MBF_N_REO);
MBOX_OFF_CHECK(n_refill,        MBF_N_REFILL);
MBOX_OFF_CHECK(reo,             MBF_REO_BLOCK);
MBOX_OFF_CHECK(ref,             MBF_REF_BLOCK);
MBOX_OFF_CHECK(dscp_tid,        MBF_DSCP_TID);
MBOX_OFF_CHECK(dscp_magic,      MBF_DSCP_TID_MAGIC);
MBOX_OFF_CHECK(inj_base,        MBF_INJ_BASE);
MBOX_OFF_CHECK(inj_capmask,     MBF_INJ_CAPMASK);
MBOX_OFF_CHECK(inj_hp_pa,       MBF_INJ_HP_PA);
MBOX_OFF_CHECK(inj_cidx,        MBF_INJ_CIDX);
MBOX_OFF_CHECK(up_desc_sz,      MBF_UP_DESC_SZ);
MBOX_OFF_CHECK(up_is_qcn,       MBF_UP_IS_QCN);
MBOX_OFF_CHECK(ul_geom_pa,      MBF_UL_GEOM_PA);
MBOX_OFF_CHECK(cmpl_prod_pa,    MBF_CMPL_PROD_PA);
MBOX_OFF_CHECK(cmpl_cons_pa,    MBF_CMPL_CONS_PA);
MBOX_OFF_CHECK(heartbeat,       MBF_HEARTBEAT);
MBOX_OFF_CHECK(tick,            MBF_FW_TICK);
MBOX_OFF_CHECK(int_seen,        MBF_FW_INTSEEN);
MBOX_OFF_CHECK(done,            MBF_DONE);
MBOX_OFF_CHECK(total,           MBF_TOTAL);
MBOX_OFF_CHECK(wctx_mode,       MBF_WCTX_MODE);
MBOX_OFF_CHECK(wpc,             MBF_WPC);
MBOX_OFF_CHECK(wtrap,           MBF_WTRAP);
MBOX_OFF_CHECK(reo_tp,          MBF_REO_TP);
MBOX_OFF_CHECK(ref_hp,          MBF_REF_HP);
MBOX_OFF_CHECK(inj_head,        MBF_INJ_HEAD);
MBOX_OFF_CHECK(tx_base,         MBF_TX_BASE);
MBOX_OFF_CHECK(tx_hp,           MBF_TX_HP);
MBOX_OFF_CHECK(tx_nent,         MBF_TX_NENT);
MBOX_OFF_CHECK(tx_esize,        MBF_TX_ESIZE);
MBOX_OFF_CHECK(tx_rbm,          MBF_TX_RBM);
MBOX_OFF_CHECK(tx_hp_pa,        MBF_TX_HP_PA);
MBOX_OFF_CHECK(tx_tclmeta,      MBF_TX_TCLMETA);
MBOX_OFF_CHECK(tx_search,       MBF_TX_SEARCH);
MBOX_OFF_CHECK(tx_ast,          MBF_TX_AST);
MBOX_OFF_CHECK(tx_lmac,         MBF_TX_LMAC);
MBOX_OFF_CHECK(tx_peer_tbl,     MBF_TX_PEER_TBL);
MBOX_OFF_CHECK(tx_vdev_tbl,     MBF_TX_VDEV_TBL);
MBOX_OFF_CHECK(dl_prehdr,       MBF_DL_PREHDR);
MBOX_OFF_CHECK(dl_pool_lo,      MBF_DL_POOL_LO);
MBOX_OFF_CHECK(dl_pool_hi,      MBF_DL_POOL_HI);
MBOX_OFF_CHECK(dl_rf_hp,        MBF_DL_RF_HP);
MBOX_OFF_CHECK(dl_reaped,       MBF_DL_REAPED);
MBOX_OFF_CHECK(dl_resolved,     MBF_DL_RESOLVED);
MBOX_OFF_CHECK(dl_missed,       MBF_DL_MISSED);
MBOX_OFF_CHECK(dl_done,         MBF_DL_DONE);
MBOX_OFF_CHECK(dl_rf_bufsz,     MBF_DL_RF_BUFSZ);
MBOX_OFF_CHECK(dl_inflight_cap, MBF_DL_INFLIGHT_CAP);
MBOX_OFF_CHECK(dl_throttled,    MBF_DL_THROTTLED);
MBOX_OFF_CHECK(dl_wbm_base,     MBF_DL_WBM_BASE);
MBOX_OFF_CHECK(dl_wbm_hp_pa,    MBF_DL_WBM_HP_PA);
MBOX_OFF_CHECK(dl_wbm_nent,     MBF_DL_WBM_NENT);
MBOX_OFF_CHECK(dl_wbm_esize,    MBF_DL_WBM_ESIZE);
MBOX_OFF_CHECK(dl_wbm_tp_pa,    MBF_DL_WBM_TP_PA);
MBOX_OFF_CHECK(dl_completed,    MBF_DL_COMPLETED);
MBOX_OFF_CHECK(dl_phase,        MBF_DL_PHASE);
MBOX_OFF_CHECK(dl_spsc,         MBF_DL_SPSC);
MBOX_OFF_CHECK(dl_nent,         MBF_DL_NENT);
MBOX_OFF_CHECK(dl_badbuf,       MBF_DL_BADBUF);
MBOX_OFF_CHECK(dl_lane_geom,    MBF_DL_LANE_GEOM);
MBOX_OFF_CHECK(exc_base,        MBF_EXC_BASE);
MBOX_OFF_CHECK(exc_capmask,     MBF_EXC_CAPMASK);
MBOX_OFF_CHECK(exc_head,        MBF_EXC_HEAD);
MBOX_OFF_CHECK(dl_corrected,    MBF_DL_CORRECTED);
MBOX_OFF_CHECK(buftab_base,     MBF_BUFTAB_BASE);
MBOX_OFF_CHECK(nss_pass,        MBF_NSS_PASS);
MBOX_OFF_CHECK(exc_cons,        MBF_EXC_CONS);
MBOX_OFF_CHECK(exc_dev,         MBF_EXC_DEV);
MBOX_OFF_CHECK(rbr_head,        MBF_RBR_HEAD);
MBOX_OFF_CHECK(rbr_base,        MBF_RBR_BASE);
MBOX_OFF_CHECK(rbr_capmask,     MBF_RBR_CAPMASK);
MBOX_OFF_CHECK(rbr_returned,    MBF_RBR_RETURNED);
MBOX_OFF_CHECK(dl_wbm_ok,       MBF_DL_WBM_OK);
MBOX_OFF_CHECK(dl_wbm_err,      MBF_DL_WBM_ERR);
MBOX_OFF_CHECK(dl_wbm_laststat, MBF_DL_WBM_LASTSTAT);
MBOX_OFF_CHECK(abi_stamp,       MBF_ABI_STAMP);
MBOX_OFF_CHECK(abi_version,     MBF_ABI_VERSION);
MBOX_OFF_CHECK(fw_lanes,        MBF_FW_LANES);
MBOX_OFF_CHECK(fp_set_base,     MBF_FP_SET_BASE);
MBOX_OFF_CHECK(fp_set_capmask,  MBF_FP_SET_CAPMASK);
MBOX_OFF_CHECK(fp_injected,     MBF_FP_INJECTED);
MBOX_OFF_CHECK(fp_seeded,       MBF_FP_SEEDED);
MBOX_OFF_CHECK(fp_miss_why,     MBF_FP_MISS_WHY);
MBOX_OFF_CHECK(fw_build,        MBF_FW_BUILD);
MBOX_OFF_CHECK(refg_dup,        MBF_REFG_DUP);
MBOX_OFF_CHECK(refill_nopd,     MBF_REFILL_NOPD);
MBOX_OFF_CHECK(ul_inflight_cap,  MBF_UL_INFLIGHT_CAP);
MBOX_OFF_CHECK(ul_throttled,    MBF_UL_THROTTLED);
MBOX_OFF_CHECK(fastpath_en,     MBF_FASTPATH_EN);
MBOX_OFF_CHECK(fp_salt,         MBF_FP_SALT);
MBOX_OFF_CHECK(ul_db_rung,      MBF_UL_DB_RUNG);		/* move would not have failed the */
MBOX_OFF_CHECK(fp_hits_base,    MBF_FP_HITS_BASE);		/* build */
#undef MBOX_OFF_CHECK
/* geometry contract: the values the host programs into HW / lays out in DDR must
 * equal the values the fw wraps/masks/derives with. */
_Static_assert(DL_CTR_BADDB  == NSS_DL_CTR_BADDB,  "DL baddb offset drifted");

/* ★ NO TWO PER-LANE COUNTERS MAY SHARE A SLOT. DL_CTR_* and UL_CTR_* are numbered by hand in
 * one address space; a collision makes one family's publish overwrite the other's silently. */
#define CTR_NE(a, b)	_Static_assert((a) != (b), "per-lane counter offset COLLISION: " #a " and " #b " share a slot -- one family's publish silently overwrites the other's")
#define CTR_VS_UL(d)	CTR_NE(d, UL_CTR_REAPED); CTR_NE(d, UL_CTR_EXCEPTED); CTR_NE(d, UL_CTR_INJECTED); \
			CTR_NE(d, UL_CTR_NREO); CTR_NE(d, UL_CTR_RECYCLED); CTR_NE(d, UL_CTR_CORRECTED); \
			CTR_NE(d, UL_CTR_REFGDUP); CTR_NE(d, UL_CTR_DBRUNG); CTR_NE(d, UL_CTR_RBR); \
			CTR_NE(d, UL_CTR_RBRBAD); CTR_NE(d, UL_CTR_FPINJ); CTR_NE(d, UL_CTR_FPSEED)
CTR_VS_UL(DL_CTR_REAPED);   CTR_VS_UL(DL_CTR_RESOLVED); CTR_VS_UL(DL_CTR_IDLE);
CTR_VS_UL(DL_CTR_PASS);     CTR_VS_UL(DL_CTR_DBGVAL);   CTR_VS_UL(DL_CTR_DBGPH);
CTR_VS_UL(DL_CTR_BADBUF);   CTR_VS_UL(DL_CTR_LASTBAD);  CTR_VS_UL(DL_CTR_CONSSEED);
CTR_VS_UL(DL_CTR_BADDB);    CTR_VS_UL(DL_CTR_LASTDB);   CTR_VS_UL(DL_CTR_RESFAIL);
CTR_VS_UL(DL_CTR_RESDMAC);
CTR_VS_UL(DL_CTR_COMPLETED);
CTR_VS_UL(DL_CTR_WBMOK); CTR_VS_UL(DL_CTR_WBMERR);
CTR_VS_UL(DL_CTR_FRAME0);
CTR_VS_UL(DL_CTR_TCLW1); CTR_VS_UL(DL_CTR_TCLW4); CTR_VS_UL(DL_CTR_TCLSEED);
CTR_VS_UL(DL_CTR_IDLET); CTR_VS_UL(DL_CTR_NOWT); CTR_VS_UL(DL_CTR_WAITT);
CTR_NE(DL_CTR_WAITT, DL_CTR_IDLET); CTR_NE(DL_CTR_WAITT, DL_CTR_NOWT);
_Static_assert(DL_CTR_WAITT < DL_RXFILL_OFF, "the waiting-time row escaped into the RXFILL ring");
_Static_assert(DL_CTR_IDLET != DL_CTR_NOWT && DL_CTR_NOWT < DL_RXFILL_OFF && DL_CTR_IDLET < DL_RXFILL_OFF,
	       "perf meter rows collide or escaped into the RXFILL ring");
/* and every per-lane counter must stay below the lane's own RXFILL ring, or the publish
 * scribbles on the ring the EDMA is fetching buffers from. */
_Static_assert(DL_CTR_RESFAIL < DL_RXFILL_OFF && DL_CTR_RESDMAC < DL_RXFILL_OFF,
	       "a per-lane counter escaped into the RXFILL ring");

/* GO ownership grant/revoke codes: the fw reader (MB_GO_*) and the ath11k writer
 * (host NSS_GO_*) must agree, or the datapath silently never reaps (or double-owns). */
/* exception-ring entry payload: the fw producer (exc_bits.h) and the ath11k consumer
 * (host NSS_EXC_W0/W1 fields, mirrored again in mac80211 patch 961) must pack/unpack
 * the SAME bits -- the cookie/ownership/EAPOL decode behind the exc-UAF class. */
/* the TX-cookie ownership mark: ath11k drops a completion carrying it BEFORE the idr
 * lookup (patch 998), so if these two ever drift the host frees live skbs again. */
_Static_assert(DL_TX_COOKIE(3u, 0xffffu) == (NSS_DL_TX_COOKIE_MARK |
	       (0xffffu << NSS_DL_TX_COOKIE_SEQ_SH) | 3u),
	       "TX cookie field layout drifted from host");
_Static_assert(((1u << NSS_DL_TX_COOKIE_SEQ_W) - 1u) == 0xffffu &&
	       ((1u << NSS_DL_TX_COOKIE_LANE_W) - 1u) == 3u,
	       "TX cookie field widths drifted from host");
/* the publish interval (cadence passes * ~30us/idle-pass, in ms) must stay far
 * below the host F1.2 freeze window, or F1.2 flaps. 64 passes ~= 2ms << 100ms. */
_Static_assert((FW_PASS_IDLE_CADENCE * 30u) / 1000u * 10u <= NSS_FB_FREEZE_MS,
	       "nss_pass idle cadence too close to the F1.2 freeze window (flap risk)");

#endif /* NSS_COMMON_MBOX_H */
