/* SPDX-License-Identifier: GPL-2.0-only */
/* common/mb_io.h - typed CROSS-AGENT mailbox accessors.
 *
 * The mailbox (struct mbox, nss_region DDR) is shared host<->fw, so every access needs explicit
 * coherence. These accessors are the only sanctioned way the datapath touches it, and each names
 * its intent at the call site: a coherent read of a host field, an audited bare read of a latched
 * host field, or a publish of a fw-owned field. Include after mbox.h and region.h. */
#ifndef NSS_COMMON_MB_IO_H
#define NSS_COMMON_MB_IO_H

/* bare invalidate + plain read of ONE mailbox word (the audited latched-config escape). Body is
 * pre-poison; callers reach it only via mb_peek(field), never a naked nss_inv on &MB->field. */
static inline u32 mb_peek_pa(u32 pa) { nss_inv((void *)pa); return *(volatile u32 *)pa; }

/* AUDITED plain read of a cross-agent line that is ALREADY invalidated -- the go==10 direct-mode
 * RXDESC marker poll primes the ring invalid + re-arms each consumed slot with an invalidate, so
 * a plain read cold-misses the device's fresh DDR marker WITHOUT a per-read invalidate (the proven
 * 31 Mbit path). Pair with xline_inv (the prior prime/re-arm) -- never use standalone on a line
 * that wasn't just invalidated, or it reads stale (that is exactly the bug the gate prevents). */
static inline u32 xpeek_warm(u32 pa) { return *(volatile u32 *)pa; }

/* AUDITED bare invalidate of a cross-agent line for a SUBSEQUENT multi-field / byte-wise read
 * (a reaped frame buffer, a host-written flow-set entry) -- the cases mb_peek/nomap_rd can't
 * serve because the read isn't a single u32. Legitimate ONLY when the producer's write is
 * ALREADY ordered: either an enclosing reap batch sync already drained it (the REO descriptor we
 * synced is posted AFTER the buffer DMA, so the buffer bytes are in DDR), or the line is latched
 * host config. Named + greppable so every standalone cross-agent invalidate is intentional and
 * auditable here -- the datapath can no longer name a naked nss_inv. */
static inline void xline_inv(u32 pa) { nss_inv((void *)pa); }
/* non-blocking DDR -> cache fill of the line at pa (frame_locate's memory-level parallelism) */
static inline void xline_prefetch(u32 pa) { nss_prefetch((void *)pa); }

/* AUDITED paddr of a nss_region buffer for BYTE-WISE access -- frames + the EDMA Tx pre-header
 * are parsed/built byte-by-byte (the lifted ath11k accessors, the 32B preheader), which the
 * u32-word region accessors cannot express. Yields the paddr for a (volatile unsigned char *)
 * cast; coherence is the caller's (xline_inv before a read, nomap_flush/_pub after a write).
 * Named so byte access to a DMA buffer is intentional + greppable, not a naked nomap_pa. */
static inline u32 xbuf(nomap_t r) { return nomap_pa(r); }

/* AUDITED byte-view handle of an ALREADY-COHERENT frame buffer -- the typed sibling of xbuf for
 * passing a parsed frame between datapath helpers (classify, 5-tuple parse) without each helper
 * re-materializing a naked (volatile unsigned char *) cast. Legitimate ONLY on a buffer whose
 * producer writes are already ordered (frame_locate's invalidate, or an enclosing reap-batch
 * sync); creation goes through xbytes() so every byte-view is intentional + greppable. */
typedef volatile unsigned char *xbytes_t;
static inline xbytes_t xbytes(u32 pa) { return (xbytes_t)pa; }

/* AUDITED descriptor pointer into a nss_region ring, for a LIFTED ath11k builder that writes a
 * multi-word HW descriptor through a (volatile u32 *) it is handed (a11k_build_tcl) -- the only
 * way to feed external generated code a ring slot. The (volatile u32 *) cast lives HERE (grep-
 * excluded), so the datapath names xdesc(), never a naked cast. Pair with a nomap_t handle for
 * the post-write nomap_flush; coherence (writeback for the HW) stays the caller's. */
static inline volatile u32 *xdesc(nomap_t r) { return (volatile u32 *)r.pa; }

/* The mailbox IS a region: its base is fixed (NSS_MB_PA) and every field is addressed by its
 * struct OFFSET, never via a derefable `MB` pointer -- so `MB` is poisoned (common/poison.h) and
 * `MB->field` no longer compiles; the only way to touch the mailbox is to declare each access's
 * cross-agent semantics through one of these accessors. Offsets are __builtin_offsetof (compile
 * time, names `struct mbox` NOT `MB`, so the macros survive the MB poison). Use the _a variants
 * for a RUNTIME array index (offsetof needs a constant designator; a constant [0] is fine plain).
 *
 *   mb_rd(f)      COHERENT read of a HOST-written field (full sync barrier) -- the default read.
 *   mb_peek(f)    AUDITED bare read of a LATCHED host field (per-frame config; accept <=1 stale).
 *   mb_own(f)     FW-PRIVATE plain read: the fw is the only writer (a counter/index it owns) ->
 *                 no cross-agent coherence is needed; explicit so "plain read" is a declared choice.
 *   mb_pub(f,v)   publish a FW-written field to the host (store + writeback).
 *   mb_bump(f)    fw-owned counter ++ then publish.
 *   mb_set(f,v)   plain store, NO flush -- the caller batch-flushes later via mb_flush (e.g. zero
 *                 a counter array at loop top, publish it at the periodic boundary).
 *   mb_flush(f)   writeback a field already plain-stored (mb_set). */
/* ★ COMPILE-TIME OWNERSHIP. Each field's TYPE says who writes it (common/mbox.h). These fold an
 * ownership assertion into the address the accessor uses: _Generic has no association for the
 * wrong direction, so a fw write into a host-owned field is a compile error at the call site. The
 * assertion multiplies by zero and folds away entirely. */
#define MB_OWN_HOST(f)      (0u * (u32)_Generic(((struct mbox *)0)->f,    h2n_u32: 0))
#define MB_OWN_FW(f)        (0u * (u32)_Generic(((struct mbox *)0)->f,    n2h_u32: 0))
#define MB_OWN_HOST_A(f)    (0u * (u32)_Generic(((struct mbox *)0)->f[0], h2n_u32: 0, h2n_u32 *: 0))
#define MB_OWN_FW_A(f)      (0u * (u32)_Generic(((struct mbox *)0)->f[0], n2h_u32: 0, n2h_u32 *: 0))
/* the audited address of a field, with its ownership checked */
#define MB_PA_H(f)          ((mbaddr_t){ MB_PA(f).pa + MB_OWN_HOST(f) })
#define MB_PA_F(f)          ((mbaddr_t){ MB_PA(f).pa + MB_OWN_FW(f) })
#define MB_PA_A_H(f, i)     ((mbaddr_t){ MB_PA_A(f, (i)).pa + MB_OWN_HOST_A(f) })
#define MB_PA_A_F(f, i)     ((mbaddr_t){ MB_PA_A(f, (i)).pa + MB_OWN_FW_A(f) })

#define NSS_MB_PA	(NSS_BASE + 0x210000u)				/* mailbox region base (was: (struct mbox *)MB) */

/* ★ A MAILBOX ADDRESS IS ITS OWN TYPE, so it cannot be handed to a moveio READ. The mailbox is
 * cacheable DRAM to the fw, and a moveio read of a cacheable address can return a stale line.
 * Uncached moveio WRITES are legal, so mbaddr_t is accepted by the moveio write and by the
 * invalidate-then-read, and there is deliberately no moveio-read accessor that takes one. */
typedef struct { u32 pa; } mbaddr_t;
#define MB_PA(f)	((mbaddr_t){ NSS_MB_PA + __builtin_offsetof(struct mbox, f) })
#define MB_PA_A(f, i)	((mbaddr_t){ NSS_MB_PA + __builtin_offsetof(struct mbox, f) + (u32)(i) * 4u })
/* mailbox-only primitives: the ONLY things that accept an mbaddr_t */
static inline u32  mb_io_rd_invalidating(mbaddr_t a) { nss_inv((void *)a.pa); return *(volatile u32 *)a.pa; }
static inline void mb_io_wr_moveio(mbaddr_t a, u32 v) { tcm_io_write(a.pa, v); }
static inline u32  mb_raw(mbaddr_t a)                 { return *(volatile u32 *)a.pa; }
static inline void mb_raw_set(mbaddr_t a, u32 v)      { *(volatile u32 *)a.pa = v; }
static inline nomap_t mb_nomap(mbaddr_t a)            { return nomap_at(a.pa); }

#define mb_rd(f)      nomap_rd(mb_nomap(MB_PA_H(f)))
#define mb_peek(f)    mb_io_rd_invalidating(MB_PA_H(f))
#define mb_own(f)     mb_raw(MB_PA_F(f))
#define mb_pub(f, v)  nomap_pubf(mb_nomap(MB_PA_F(f)), (u32)(v))
/* ★ UNCACHED moveio publish (mb_pub_io below). nomap_pubf is a cached store plus a line
 * writeback, a cache op; worker lanes issuing cache ops concurrently every pass can hard-lock the
 * AXI bus. A moveio store touches no cache line. Use it for the hot per-pass publishes; low-rate
 * telemetry may stay cached. */
/* ★ SYNC-FREE READ of a HOST-written mailbox field: INVALIDATE the line, then a cached read that
 * misses and fetches the DDR word. mb_rd() issues a speculative sync, and concurrent syncs from
 * three or more threads can deadlock this core (see nss_lib.c); a bare invalidate does not.
 * Never use tcm_io_read (moveio) on the mailbox: it is cacheable DRAM to the fw. */
#define mb_peek_a(f, i)   mb_io_rd_invalidating(MB_PA_A_H(f, (i)))
/* ★ A SECOND HOST FIELD OF THE LINE JUST PEEKED: mb_peek_also(f, anchor)
 * is a plain load of host field f, legitimate ONLY right after mb_peek(anchor) and ONLY when the two
 * share a 32-B mailbox line -- which is compile-checked here (a negative array size otherwise). The
 * anchor's invalidate already dropped the line and its load refetched it from DDR, so f's word is as
 * fresh as a peek of its own; a second invalidate would only throw that fetch away and repeat it
 * (the reap's fastpath_en/fp_salt and fp_set_base/fp_set_capmask pairs, the rbr head/base/capmask
 * triple: two to three line fetches per pass per lane for one line's worth of data). */
#define MB_SAMELINE(f, anchor) \
	(0u * sizeof(char[((__builtin_offsetof(struct mbox, f) ^ __builtin_offsetof(struct mbox, anchor)) & ~31u) == 0u ? 1 : -1]))
#define mb_peek_also(f, anchor)	(mb_raw(MB_PA_H(f)) + MB_SAMELINE(f, anchor))
#define mb_pub_io(f, v)  mb_io_wr_moveio(MB_PA_F(f), (u32)(v))
/* array form of mb_pub_io: uncached moveio publish of f[i] -- no cache op, so a lane can
 * publish telemetry without becoming a sync source (see the >=3-thread collision note in
 * nss_lib.c). */
#define mb_pub_io_a(f, i, v)  mb_io_wr_moveio(MB_PA_A_F(f, (i)), (u32)(v))
#define mb_bump(f)    nomap_pubf(mb_nomap(MB_PA_F(f)), (u32)(mb_raw(MB_PA(f)) + 1u))
/* ★ SINGLE-OWNER-LINE SAFE bump/publish. mb_pub/mb_bump are a cached store plus a flush, and a
 * flush writes back the WHOLE 32-byte line, reverting any host-written field on it. These read
 * with invalidate+load (a clean line is never written back) and write with an uncached moveio, so
 * no neighbour is touched. build/line-lint.sh enforces which fields need them. */
#define mb_bump_io(f)     mb_io_wr_moveio(MB_PA_F(f), mb_io_rd_invalidating(MB_PA(f)) + 1u)
#define mb_set(f, v)  mb_raw_set(MB_PA_F(f), (u32)(v))
#define mb_flush(f)   nomap_flush(mb_nomap(MB_PA(f)))

#define mb_rd_a(f, i)     nomap_rd(mb_nomap(MB_PA_A_H(f, i)))
#define mb_own_a(f, i)    mb_raw(MB_PA_A_F(f, i))
#define mb_pub_a(f, i, v) nomap_pubf(mb_nomap(MB_PA_A_F(f, i)), (u32)(v))
#define mb_set_a(f, i, v) mb_raw_set(MB_PA_A(f, i), (u32)(v))
#define mb_flush_a(f, i)  nomap_flush(mb_nomap(MB_PA_A(f, i)))

#endif /* NSS_COMMON_MB_IO_H */
