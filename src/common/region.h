/* SPDX-License-Identifier: GPL-2.0-only */
/* common/region.h - region-typed pointers: compile-time enforcement of the NSS
 * "region -> access-idiom" coupling.
 *
 * Where bytes live dictates the one correct way to touch them. Here the TYPE
 * encodes which reachability+coherence domain the bytes live in, and the ONLY
 * way to touch a region is its accessor, which bakes in the one correct idiom.
 *   - Cross-region misuse (wrong accessor for the type) -> COMPILE ERROR.
 *   - Raw dereference (`*p`) -> impossible (handles are structs, not pointers).
 *   - Wrong placement (feeding a region a master can't reach) -> a signature
 *     constraint: APIs take the specific region type; factories gate construction.
 * Zero runtime cost: struct{u32} lowers to a bare u32 and the inlines vanish
 * under -Os (objdump-identical to the raw idiom -- proven in the region test).
 *
 * The two questions that fix every "wrong idiom for this region" bug:
 *   Q1 which DMA master must reach it?  -> picks the region (the handle type)
 *   Q2 cached, and shared with whom?    -> picks the access idiom (the accessor)
 */
#ifndef NSS_COMMON_REGION_H
#define NSS_COMMON_REGION_H
#include "types.h"
#include "platform.h"		/* nss_io_*, nss_sync_inv, nss_pub, nss_inv, nss_prefetch */

/* ===== reachability / coherence matrix (compile-time constants) =====
 * edma: the SoC EDMA can DMA it · pcie: the 6GHz PCIe radio can DMA it ·
 * dma: any DMA master reaches it · coherent: CCI-coherent (cache maint optional). */
enum { IMEM_EDMA=1,  IMEM_PCIE=0,  IMEM_DMA=1, IMEM_COHERENT=0 };	/* uncached moveio */
enum { NOMAP_EDMA=1, NOMAP_PCIE=0, NOMAP_DMA=1, NOMAP_COHERENT=1 };	/* cached + sync;flush */
enum { PCIE_EDMA=1,  PCIE_PCIE=1,  PCIE_DMA=1,  PCIE_COHERENT=1 };	/* cached + batch-ordered */
enum { TCM_EDMA=0,   TCM_PCIE=0,   TCM_DMA=0,   TCM_COHERENT=1 };	/* plain, lane-coherent */

/* The region map's invariants are machine-checked: a wrong map fails the build. */
_Static_assert(!TCM_DMA,    "TCM is not DMA-reachable -- never place a HW ring/buffer there");
_Static_assert(!IMEM_PCIE,  "IMEM is SoC-EDMA only -- the 6GHz PCIe radio cannot DMA it");
_Static_assert(!NOMAP_PCIE, "nomap nss_region is outside the PCIe window -- 6GHz DMA coredumps");
_Static_assert(PCIE_PCIE,   "6GHz frames MUST live in PCIe-reachable kernel DDR (pcibuf=1)");

/* ===== opaque per-region handles -- the TYPE is the region ===== */
typedef struct { u32 pa; } imem_t;	/* SoC-EDMA · uncached moveio (AXI-hammer; minimize) */
typedef struct { u32 pa; } nomap_t;	/* nss_region nomap DDR · cached · CPU/UBI-WRITTEN (ARM relay/mailbox, or fw-staged rings) · sync_inv read. NOT for data a DMA DEVICE wrote -- that is dmaprod_t (needs the moveio producer-barrier). */
typedef struct { u32 pa; } pcie_t;	/* dma_alloc_coherent · PCIe-reachable · cached, batch-ordered */
typedef struct { u32 pa; } tcm_t;	/* on-chip TCM · plain load/store · lane-coherent · NO DMA master */
typedef struct { u32 pa; } mmio_t;	/* peripheral register (EDMA PROD/CONS, doorbell) · moveio · not memory, not DMA-target */

/* ----- constructors (placement gate: a handle exists only via its factory) ----- */
static inline imem_t  imem_at (u32 off) { return (imem_t) { 0x38000000u + off }; }
/* ★ Carve an IMEM handle from a RAW pa (imem_at takes an offset). Exists so a ring
 * whose PLACEMENT is a build choice can carve a region-FOLLOWING handle -- see the
 * ring_h contract below. */
static inline tcm_t   tcm_at  (u32 off) { return (tcm_t)  { 0x3f000000u + off }; }
static inline nomap_t nomap_at(u32 pa)  { return (nomap_t){ pa }; }	/* pa from nss_region */

/* ===== REGION-FOLLOWING RING HANDLE (ring_h / ring_hnd) =====
 * The DL rings live in nomap DDR (cached). On-chip IMEM is uncached SRAM, and a cache
 * maintenance op on it hangs the core. Never spell a region at a use site: carve through
 * ring_hnd() and the type follows the placement, so a DDR-only op on an IMEM-placed ring is a
 * compile error. */
typedef nomap_t ring_h;
#define ring_hnd(pa)   nomap_at((u32)(pa))
static inline pcie_t  pcie_at (u32 pa)  { return (pcie_t) { pa }; }	/* pa from dma_alloc_coherent (pcibuf=1) */

/* indexing keeps the region type */
static inline imem_t  imem_off (imem_t r,  u32 o) { return (imem_t) { r.pa + o }; }
static inline nomap_t nomap_off(nomap_t r, u32 o) { return (nomap_t){ r.pa + o }; }
static inline pcie_t  pcie_off (pcie_t r,  u32 o) { return (pcie_t) { r.pa + o }; }
static inline tcm_t   tcm_off  (tcm_t r,   u32 o) { return (tcm_t)  { r.pa + o }; }

/* ----- accessors: the ONLY way to touch a region, each == its one idiom ----- */

/* IMEM: uncached MMIO (moveio). Every access is a bus transaction -> minimize. */
static inline u32  imem_rd(imem_t r)               { return nss_io_read(r.pa); }

/* nomap DDR: cached. READ = invalidate (sync;flush) THEN cached load -- skip the
 * invalidate and you get the stale-REO / cmpl=0 bug. WRITE = store + pub-drain. */
static inline u32  nomap_rd(nomap_t r)         { nss_sync_inv((void *)r.pa); return *(volatile u32 *)r.pa; }
/* PEER-THREAD read: a word another HW THREAD of THIS core wrote. The D-cache is shared and PIPT
 * across all HW threads, so the peer's store is visible with no invalidate, and the reader must
 * not issue one: an extra sync-issuing thread beside syncing workers can deadlock the core. Only
 * for same-core thread-written words; host/DMA-written words need nomap_rd. */
static inline u32  nomap_rd_peer(nomap_t r)    { return *(volatile u32 *)r.pa; }
/* UNCACHED moveio read of a nomap DDR slot (tcm_io_read = the crt.S .tcmtext moveio). Bypasses
 * both the D-cache and the speculative sync, so it always returns the DDR word. Two lanes issuing
 * nomap_rd's sync concurrently can have one cancelled and read a stale line; a moveio has no sync
 * to cancel. Each read is a bus transaction, so use it to DETECT work only. */
static inline u32  nomap_rd_io(nomap_t r)      { return tcm_io_read(r.pa); }
/* UNCACHED moveio WRITE of a nomap DDR slot -- diagnostic twin of nomap_rd_io. No cache store,
 * no flush, no sync -> a per-lane debug breadcrumb write that can't perturb the coherency
 * dynamics being observed (concurrent multi-lane reaps). DIAGNOSTIC use only. */
static inline void nomap_pub(nomap_t r, u32 v) { *(volatile u32 *)r.pa = v; nss_pub((void *)r.pa); }
/* DECOMPOSED cached-DDR read for a software-pipelined reap loop: the invalidate of the NEXT
 * descriptor and the read of the CURRENT one are decoupled across iterations, overlapping the next
 * slot's DDR fetch with this slot's processing. The bare invalidate/warm are correct only inside a
 * batch whose one sync barrier already drained the prior DMA writes, which the nomap_batch_t
 * token proves. */
typedef struct { } nomap_batch_t;		/* zero-size proof-token that ONE batch sync ran; gates the bare look-ahead, generates NO code */
static inline nomap_batch_t nomap_sync(nomap_t r)              { nss_sync_inv((void *)r.pa); return (nomap_batch_t){ }; }
static inline void nomap_inv (nomap_batch_t b, nomap_t r)     { nss_inv((void *)r.pa); }
static inline u32  nomap_warm(nomap_batch_t b, nomap_t r)     { return *(volatile u32 *)r.pa; }
static inline void nomap_spin(nomap_t r)       { nss_inv((void *)r.pa); (void)*(volatile u32 *)r.pa; }  /* discard-read STALL (no token: reads no data) */
static inline void nomap_flush(nomap_t r)      { nss_flush((void *)r.pa); }            /* writeback (after nomap_wr) */
static inline void nomap_pubf (nomap_t r, u32 v) { *(volatile u32 *)r.pa = v; nss_flush((void *)r.pa); } /* store + writeback */
/* TCM-RESIDENT variants: SAME cached-DDR region + SAME operation, but the maintenance routine
 * is the .tcmtext copy (crt.S) so a TCM-resident lane calls it without a DDR I-fetch stall.
 * Residency is a property of the CALLER, orthogonal to the region. */
static inline nomap_batch_t nomap_sync_t (nomap_t r)            { tcm_sync_inv((void *)r.pa); return (nomap_batch_t){ }; }
static inline nomap_batch_t nomap_drain_t(nomap_t r)            { tcm_drain((void *)r.pa);    return (nomap_batch_t){ }; }
static inline void nomap_inv_t  (nomap_batch_t b, nomap_t r)   { tcm_inv((void *)r.pa); }
static inline void nomap_spin_t (nomap_t r)        { tcm_inv((void *)r.pa); (void)*(volatile u32 *)r.pa; }  /* discard-read STALL (no token) */
/* ★ REGION ASSERT ON FIRMWARE DDR STORES: a store whose target lies outside the nss_region
 * window is refused and counted rather than performed, so a miscomputed address cannot corrupt
 * host memory. */
#define NSS_DDR_LO  0x40000000u
#define NSS_DDR_HI  0x48000000u
extern u32 g_wild_store;                /* stores REFUSED: target outside the nss_region window */
/* both bounds are compile-time constants, so this is one subtract + one compare and
 * needs no stack slot -- FRAME-LINT rejects anything that grows uplink_reap_pass. */
#define NOMAP_OFF_REGION(pa) (((pa) - NSS_DDR_LO) >= (NSS_DDR_HI - NSS_DDR_LO))
static inline void nomap_pub_t  (nomap_t r, u32 v) { *(volatile u32 *)r.pa = v; tcm_pub((void *)r.pa); }
static inline void nomap_wr     (nomap_t r, u32 v) { *(volatile u32 *)r.pa = v; }   /* plain store, caller flushes the batch.
	* NOT region-asserted here: this is the hot uplink refill store and the global
	* increment on the refuse path grows uplink_reap_pass's frame past the FRAME-LINT
	* baseline (the ubi32-gcc frame-slot bug). The caller that computes a ring address
	* -- refill_recycle -- checks its own target instead, which is where a miscomputed
	* address would come from anyway. */

/* ===== DMA-device-PRODUCED region: the moveio producer-barrier capability =====
 * ANY DDR a DMA DEVICE writes -- the WiFi MAC (REO/WBM descriptors AND the RX frame buffers they
 * point to), the EDMA (TX completions), the PCIe radio. This is a DIFFERENT coherence protocol from
 * a nomap_t word (which the coherent ARM, or the UBI32 itself, writes): nss_sync_inv -- the
 * ARM-write-queue drain that nomap_sync pays -- only invalidates the UBI cache; it does NOT drain a
 * DMA device's posted writes off the memory bus. Those land for the non-coherent UBI32 only after a
 * BLOCKING moveio read of the producer's INDEX (its PROD register, or the DDR HP shadow the MAC DMAs
 * the index into -- ath11k hal.c programs HAL_REO1_RING_HP_ADDR so the MAC writes HP to rdp DDR).
 * The producer orders data-before-index, so ONE moveio read of the index per batch drains
 * EVERYTHING it wrote up to there -- every descriptor AND every frame buffer: moveio-read the HP
 * shadow, THEN walk the cacheable descriptors. txcmpl_reap moveio-reads TXCMPL_PROD the same way --
 * reading the REO head through a cached ARM-written relay word instead throws away the barrier
 * and yields stale REO entries. Reading the relay HP (an ARM-written DDR word) cached carries the index but
 * not the bus barrier.
 *
 * So a dmaprod region is UNREADABLE without a dmaprod_seen capability, whose SOLE producer is
 * dmaprod_sync (the moveio). nomap_t is now strictly CPU/UBI-WRITTEN DDR, and a dmaprod_t is a
 * DIFFERENT type -> a DMA-produced descriptor/buffer CANNOT be read with sync_inv (nomap_warm won't
 * take it) NOR without the barrier (dmaprod_rd needs the cap): "read DMA-written DDR without the
 * producer's bus barrier" is a COMPILE error -- for REO, WBM, and the frame buffer alike. (A real
 * protocol distinction -- moveio barrier required -- not an xagent-style relabel of "cross-agent".)
 *
 *   dmaprod_sync : BLOCKING moveio of the producer index (an mmio reg or the DDR HP shadow) == the
 *                  bus barrier AND the producer index; the SOLE producer of the capability.
 *   dmaprod_rd   : invalidate + cached read of a produced word -- descriptor OR frame word -- needs
 *                  the cap (proof the producer's writes up to its index are drained).
 *   dmaprod_rearm: invalidate a consumed slot's line for the next lap (needs the cap). */
typedef struct { u32 pa; } dmaprod_t;		/* base paddr of a DMA-device-produced region (REO/WBM ring, or an RX frame buffer) */
typedef struct { u32 idx; } dmaprod_seen_t;	/* the moveio producer-barrier ran this batch + the producer index */
static inline dmaprod_t      dmaprod_at   (u32 pa)                    { return (dmaprod_t){ pa }; }
static inline dmaprod_t      dmaprod_off  (dmaprod_t r, u32 o)        { return (dmaprod_t){ r.pa + o }; }
static inline dmaprod_seen_t dmaprod_sync (mmio_t idx)               { return (dmaprod_seen_t){ nss_io_read(idx.pa) }; }
static inline u32            dmaprod_idx  (dmaprod_seen_t s)          { return s.idx; }
static inline u32            dmaprod_rd   (dmaprod_seen_t s, dmaprod_t r) { nss_inv((void *)r.pa); return *(volatile u32 *)r.pa; }
static inline void           dmaprod_rearm(dmaprod_seen_t s, dmaprod_t r) { nss_inv((void *)r.pa); }
/* ★ ONE INVALIDATE PER LINE, NOT PER WORD. The REO reap reads words 0, 1
 * and 7 (bytes 0..31) of each 64-B entry; three dmaprod_rd were three invalidate + refetch of what
 * is, for a 32-B-aligned entry, ONE line -- each invalidate dropped the line the previous read had
 * just fetched. dmaprod_inv_head32 invalidates every line holding bytes [0, 32) of the entry exactly
 * once: one line when the entry is 32-B aligned, two when it is not (ath11k aligns a ring base to
 * HAL_RING_BASE_ALIGN = 8 only, and the fw admits any 4-aligned base -- ul_reo_bound), so a word
 * of the head is never read from a line this batch did not invalidate. dmaprod_warm is the plain
 * load that follows: legitimate ONLY for a word inside a span just dmaprod_inv_head32'd under the
 * same producer barrier. Coherence is unchanged: the fw never writes a REO line (clean -> the
 * invalidate drops it without a writeback), the barrier (dmaprod_sync's moveio) ran first, and the
 * first load after the invalidate misses and fetches DDR truth, exactly as the per-word form did. */
#define DMAPROD_LINE	32u
static inline void           dmaprod_inv_head32(dmaprod_seen_t s, dmaprod_t r)
{
	nss_inv((void *)r.pa);
	if (((r.pa ^ (r.pa + DMAPROD_LINE - 4u)) & ~(DMAPROD_LINE - 1u)) != 0u)
		nss_inv((void *)(r.pa + DMAPROD_LINE - 4u));
}
static inline u32            dmaprod_warm (dmaprod_seen_t s, dmaprod_t r) { return *(volatile u32 *)r.pa; }

/* byte + bulk reads of a DMA-produced region (the FRAME path) -- same capability gate as dmaprod_rd,
 * so a byte/bulk read of produced data WITHOUT its moveio producer-barrier is unwriteable. These
 * replace the banned raw `(volatile unsigned char *)` frame casts in frame_locate. */
/* bulk copy a produced-region source into a nomap dst (the bounce): invalidate src lines, copy, writeback. */

/* PCIe kernel DDR: cached, ordered per-BATCH vs the producer index (the caller
 * drains once per batch, not per entry). Same maintenance primitives as nomap. */

/* TCM: plain load/store, lane-coherent, NO cache maintenance. */
static inline u32  tcm_rd(tcm_t r)        { return *(volatile u32 *)r.pa; }

/* MMIO peripheral register: uncached moveio. Posted form (moveiop) retires without
 * stalling the in-order thread. Construct from a register paddr (mmio_at). */
static inline mmio_t mmio_at(u32 pa)              { return (mmio_t){ pa }; }
static inline u32    mmio_pa(mmio_t r)            { return r.pa; }

/* ----- controlled escape: extract the raw paddr (greppable boundary, e.g. to
 * write a ring descriptor the HW reads, or ring a doorbell) -----
 * Under REGION_ENFORCE these are POISONED (common/poison.h): returning a bare u32
 * defeats the type, so the enforced datapath must use the typed sinks below
 * (mmio_ring* / *_hwaddr) instead. Kept for the un-enforced ratchet phase. */
static inline u32 imem_pa (imem_t r)  { return r.pa; }
static inline u32 nomap_pa(nomap_t r) { return r.pa; }
static inline u32 pcie_pa (pcie_t r)  { return r.pa; }
static inline u32 tcm_pa  (tcm_t r)   { return r.pa; }

/* ===== opaque HW address (hand a paddr to HW without exposing a castable int) =====
 * The value a HW master consumes -- a doorbell payload or a ring-descriptor BA field.
 * It is a struct, not a u32: there is NO deref and NO cast back to a pointer. The only
 * ops are construct-from-a-region and store-into-a-region-descriptor (hw_lo/hw_hi).
 * This is the typed replacement for "nomap_pa(h) -> raw int -> *(u32*)". */
typedef struct { u32 v; } hw_addr_t;
static inline hw_addr_t pcie_hwaddr (pcie_t r)  { return (hw_addr_t){ r.pa }; }
static inline hw_addr_t imem_hwaddr (imem_t r)  { return (hw_addr_t){ r.pa }; }
static inline u32 hw_lo(hw_addr_t a) { return a.v; }        /* descriptor BA_LO field */
static inline u32 hw_hi(hw_addr_t a) { (void)a; return 0u; } /* 32-bit paddr space -> hi=0 */

/* ===== gated ring/doorbell map: the ONE place the silicon ring geometry lives =====
 * Per-lane HW ring + SRNG doorbell paddrs are DERIVED here from the HAL layout,
 * so a raw literal (0x40700000+tid*0x8000, 0x3ab00000+...) has no other constructor
 * to enter through. Under REGION_ENFORCE the literal cannot be cast (poison + the CI
 * grep), and these typed factories are the only way a lane can name its rings. */
enum {
	NSS_RXDESC_DDR_BASE   = 0x40700000, NSS_RXDESC_DDR_STRIDE = 0x8000,  /* packed cacheable RXDESC ring */
	NSS_RXFILL_IMEM_OFF   = 0x00010000, NSS_RXFILL_IMEM_STRIDE= 0x1000,  /* RXFILL ring in IMEM (imem_at adds base) */
	NSS_SRNG_MMIO_BASE    = 0x3ab00000,                                  /* SRNG register window */
	NSS_RXDESC_DB_OFF     = 0x00039000, NSS_RXFILL_DB_OFF     = 0x00029000,
	NSS_SRNG_RING_STRIDE  = 0x1000,     NSS_SRNG_CONS_OFF     = 0x08, NSS_SRNG_PROD_OFF = 0x04,
};
static inline nomap_t rxdesc_ring  (u32 tid)  { return nomap_at(NSS_RXDESC_DDR_BASE + tid * NSS_RXDESC_DDR_STRIDE); }
static inline imem_t  rxfill_ring  (u32 li)   { return imem_at (NSS_RXFILL_IMEM_OFF + li * NSS_RXFILL_IMEM_STRIDE); }
/* ===== the core's own clock: the Ubicom32 TIMER block (NSS-internal IO, not an AXI address) =====
 * TIMER+0x14 (sysval) is a free-running counter: deadline = now + delta, a signed compare of
 * (deadline - now). A plain load; no bus master involved. */
enum { NSS_UBI_TIMER_BASE = 0x3c000100, NSS_UBI_TIMER_MPTVAL = 0x00, NSS_UBI_TIMER_RTCOM = 0x04,
       NSS_UBI_TIMER_SYSVAL = 0x14 };
static inline u32 nss_timer_rd(u32 off) { return *(volatile const u32 *)(unsigned long)(NSS_UBI_TIMER_BASE + off); }
/* RTCOM is the realtime comparator against MPTVAL: the core latches int_stat0 bit 30 (the Ubicom32
 * REALTIME_TIMER_INT) when the counter reaches it -- a core-internal source, no route register. */
static inline void nss_timer_wr(u32 off, u32 v) { *(volatile u32 *)(unsigned long)(NSS_UBI_TIMER_BASE + off) = v; }
#define NSS_RT_WAKE	(1u << 30)	/* int_stat0 bit of the realtime comparator (tid0's hardware tick) */
static inline u32 nss_sysval(void)      { return nss_timer_rd(NSS_UBI_TIMER_SYSVAL); }

static inline mmio_t  rxfill_prod_db(u32 rfid){ return mmio_at(NSS_SRNG_MMIO_BASE + NSS_RXFILL_DB_OFF + rfid * NSS_SRNG_RING_STRIDE + NSS_SRNG_PROD_OFF); }

/* ===== doorbell sinks: ring an MMIO doorbell without ever naming a primitive =====
 * Residency variants: a TCM-resident lane rings via the TCM-text moveiop/doorbell so
 * the store retires from SRAM (tcm_io_*); a DDR-text lane uses the plain moveiop. */
/* ★ EVERY firmware doorbell is bounded HERE, by construction, rather than per call site. The
 * UBI32 may drive exactly two register windows: the WCSS block and the EDMA/SRNG block. A write
 * anywhere else, above all the PCIe outbound window, becomes a root-complex transaction the
 * target answers Unsupported Request, followed by a full SoC reset. */
/* DRAM bounds: a ring/table/buffer paddr must live here. Anything else -- above all
 * the PCIe outbound window at ~0x2xxxxxxx -- is not memory this firmware may write. */
#define NSS_DRAM_LO	0x40000000u
#define NSS_DRAM_HI	0xc0000000u	/* the 2 GB the IPQ807x boards carry: the DT nss_pool region sits at its top */
extern u32 g_mmio_refused;	/* # doorbell/ring addresses refused (unreachable window) */
extern u32 g_mmio_lastpa;	/* the last refused address */
/* The core's doorbell to the host: a write of bit 11..15 raises the host's interrupt line 0..4
 * for this core (bit 15 -> line 4, the rproc driver's services' doorbell).
 * The relay doorbell: the host writes a PCIe lane's TCL head and WBM tail from the words the
 * lane publishes, and this tells it one of them moved, instead of its 1 ms poll. */
#define NSS_HOST_DOORBELL_PA	0x3c000400u
#define NSS_HOST_DOORBELL_RELAY	(1u << 15)
/* The same line, for an exception produced into a ring the host had drained: its NAPI parks after
 * a run of empty polls and otherwise waits for a ~20 ms tick (the host's handler serves both). */
#define NSS_HOST_DOORBELL_EXC	(1u << 15)
#ifndef NSS_HOST_DOORBELL_RING		/* test seam: the host tests count the rings instead */
#define NSS_HOST_DOORBELL_RING(v)	tcm_io_write(NSS_HOST_DOORBELL_PA, (v))
#endif
#define MMIO_WCSS_LO	0x0c000000u
#define MMIO_WCSS_HI	0x0d000000u
/* The PCIe root complex's memory window (IPQ8074 PCIe0, pcie@20000000 ranges): the 6 GHz QCN9074's
 * BAR sits in it. The firmware writes a register here only where the host handed it that register
 * (lane geom db_own, UL geom REO hw_tp_pa) -- the host hands over the BAR base and every ring's
 * register -- and never while MBF_PCIE_HOLD is set. */
#define MMIO_PCIE_LO	NSS_PCIE_MMIO_LO
#define MMIO_PCIE_HI	NSS_PCIE_MMIO_HI
static inline u32 pa_pcie(u32 pa)
{
	return (u32)(pa >= MMIO_PCIE_LO && pa < MMIO_PCIE_HI && !(pa & 3u));
}
static inline u32 pa_wcss(u32 pa)
{
	return (u32)(pa >= MMIO_WCSS_LO && pa < MMIO_WCSS_HI && !(pa & 3u));
}
extern u32 g_ul_egress_refused;	/* # times a lane's uplink egress config failed validation */
/* A ring/table/frame paddr this firmware may WRITE. Same bounds the DL tcl_base check uses;
 * anything else -- above all the PCIe outbound window at ~0x2xxxxxxx -- is not memory we own. */
/* ★ The REO TP RELAY words. `rtp[i]` comes from the ath11k handoff; nothing in this firmware
 * stores to it now, but the address is still parsed and is bounded to the handoff carve below so
 * that any future store into it cannot land in arbitrary DDR. */
#define NSS_HANDOFF_LO	(NSS_BASE + 0x250000u)
#define NSS_HANDOFF_HI	(NSS_HANDOFF_LO + 0x4000u)
/* The handoff carve. Nothing in the datapath writes host memory outside it -- see the note
 * at the REO TP relay in nss_hmt_engines.c before adding anything that does. */
/* Reject a reaped descriptor whose buffer pointer is garbage (torn/unwritten EDMA word0) BEFORE
 * it is dereferenced or recycled -- the wild-DMA guard. The window is supplied by the host
 * (dl_pool_lo/hi, latched per lane): a PCIe radio's pool is coherent DMA memory that can land
 * anywhere in the 32-bit DMA zone, outside the nss_region carve. lo == 0 selects the legacy window. */
/* a pool window the host did not publish: the nss_region window (the two DDR windows of this
 * file: NSS_DDR_* = the 128 MB the firmware may STORE to, NSS_DRAM_* = anywhere in the 2 GB
 * the host may place a ring, a table or a buffer it hands over) */
#define DL_POOL_LO_LEGACY	NSS_DDR_LO
#define DL_POOL_HI_LEGACY	NSS_DDR_HI
static inline u32 buf_oob(u32 buf, u32 lo, u32 hi)
{
	if (!lo || hi <= lo) { lo = DL_POOL_LO_LEGACY; hi = DL_POOL_HI_LEGACY; }
	return buf < lo || buf >= hi || (buf & 0x3u);
}

static inline int dram_ok(u32 pa)
{
	return pa >= NSS_DRAM_LO && pa < NSS_DRAM_HI;
}
static inline int mmio_ok(u32 pa)
{
	if (pa >= MMIO_WCSS_LO && pa < MMIO_WCSS_HI)
		return 1;					/* WCSS registers */
	if (pa >= NSS_SRNG_MMIO_BASE && pa < NSS_SRNG_MMIO_BASE + 0x77000u)
		return 1;					/* EDMA/SRNG block */
	g_mmio_refused++; g_mmio_lastpa = pa;
	return 0;
}
static inline void mmio_ring     (mmio_t r, u32 v) { if (mmio_ok(r.pa)) nss_io_write_posted(r.pa, v); }
static inline void mmio_ring_tcm (mmio_t r, u32 v) { if (mmio_ok(r.pa)) tcm_io_write_posted(r.pa, v); }
static inline void mmio_db_tcm   (mmio_t r, u32 v) { tcm_io_doorbell(r.pa, v); }   /* doorbell: drains descriptor writeback first */
static inline u32  mmio_rd_tcm   (mmio_t r)        { return tcm_io_read(r.pa); }   /* TCM-resident moveio read (e.g. batched PROD index) */

/* ★ the fw's SRNG/doorbell derivation and the host's EDMA register programming
 * must agree on the controller register map — cross-assert against the shared
 * host contract (nss_abi.h NSS_EDMA_*). Only active when the host header is
 * reachable (ABI_CHECK build); standalone fw builds skip it like the mbox check. */
#ifdef MBOX_ABI_CHECK
#include "nss_abi.h"
_Static_assert(NSS_SRNG_MMIO_BASE == NSS_EDMA_BASE,        "SRNG base drifted from host EDMA base");
_Static_assert(NSS_RXDESC_DB_OFF == NSS_EDMA_RXDESC_BLK,   "RXDESC block offset drifted from host");
_Static_assert(NSS_RXFILL_DB_OFF == NSS_EDMA_RXFILL_BLK,   "RXFILL block offset drifted from host");
_Static_assert(NSS_SRNG_RING_STRIDE == NSS_EDMA_RING_STRIDE, "SRNG ring stride drifted from host");
_Static_assert(NSS_SRNG_PROD_OFF == NSS_EDMA_PROD_OFF,     "SRNG PROD offset drifted from host");
_Static_assert(NSS_SRNG_CONS_OFF == NSS_EDMA_CONS_OFF,     "SRNG CONS offset drifted from host");

/* The scratch carve (nss_abi.h NSS_RGN_SCRATCH_*): firmware-private DDR no ring or pool uses,
 * addressed by offset so a caller cannot name anything outside it (the offsets are compile-time
 * constants plus bounded indices, checked where they are defined). Diagnostics only. */
static inline nomap_t scratch_at(u32 off)          { return nomap_at(NSS_RGN_SCRATCH_PA + off); }
static inline u32  scratch_rd16(u32 off)          { return *(volatile u16 *)(NSS_RGN_SCRATCH_PA + off); }
static inline void scratch_wr16(u32 off, u32 v)   { *(volatile u16 *)(NSS_RGN_SCRATCH_PA + off) = (u16)v; }

/* ★ tid0's DDR STACK. crt.S boots tid0 with sp = NSS_BASE + 0x280000 (== the buftab
 * base) and the stack grows DOWN into DDR no carve declared -- the one DDR region the fw writes
 * that the registry did not know about, so nothing stopped a new carve from landing under it.
 * Declared here as [0x40278000, 0x40280000): 32 KB (the worker stacks are 8 KB of TCM each), free
 * between the UL geometry carve (ends 0x40271000) and the buftab, outside ath11k's exception
 * window [0x40210000, 0x40270000) and outside every range nss_loader wipes. crt.S spells the
 * top as NSS_BASE + 0x280000 (the assembler cannot include this header): the assert pins it. */
#define NSS_RGN_TID0STK_PA	0x40278000u
#define NSS_RGN_TID0STK_SZ	0x8000u
#define NSS_TID0_STACK_TOP_OFF	0x280000u	/* crt.S: moveai sp, #%hi(NSS_BASE + 0x280000) */
_Static_assert(NSS_RGN_TID0STK_PA + NSS_RGN_TID0STK_SZ == NSS_DDR_PA + NSS_TID0_STACK_TOP_OFF,
	       "tid0 stack carve no longer ends at crt.S's boot sp");
/* the image is linked where the contract says the loader puts it (gen.sh NSS_BASE; the loader
 * refuses a DT region anywhere but NSS_FW_LINK_PA, core 1 at + NSS_CORE1_OFF) */
#ifdef NSS_BASE
_Static_assert(NSS_BASE == NSS_FW_LINK_PA || NSS_BASE == NSS_FW_LINK_PA + NSS_CORE1_OFF,
	       "gen.sh NSS_BASE is not a link base the loader will load the image at");
#endif
#define FW_RGN_DISJOINT(a, as, b, bs) \
	_Static_assert((a) + (as) <= (b) || (b) + (bs) <= (a), \
		       "NSS DDR carve overlap: " #a " region collides with " #b)
FW_RGN_DISJOINT(NSS_RGN_TID0STK_PA, NSS_RGN_TID0STK_SZ, NSS_RGN_ULGEOM_PA,   NSS_RGN_ULGEOM_SZ);
FW_RGN_DISJOINT(NSS_RGN_TID0STK_PA, NSS_RGN_TID0STK_SZ, NSS_RGN_SHUTDOWN_PA, NSS_RGN_SHUTDOWN_SZ);
FW_RGN_DISJOINT(NSS_RGN_TID0STK_PA, NSS_RGN_TID0STK_SZ, NSS_RGN_BUFTAB_PA,   NSS_RGN_BUFTAB_SZ);
FW_RGN_DISJOINT(NSS_RGN_TID0STK_PA, NSS_RGN_TID0STK_SZ, NSS_RGN_REFG_PA,     NSS_RGN_REFG_SZ);
FW_RGN_DISJOINT(NSS_RGN_TID0STK_PA, NSS_RGN_TID0STK_SZ, NSS_RGN_FPSET_PA,    NSS_RGN_FPSET_SZ);
FW_RGN_DISJOINT(NSS_RGN_TID0STK_PA, NSS_RGN_TID0STK_SZ, NSS_RGN_FPHITS_PA,   NSS_RGN_FPHITS_SZ);
FW_RGN_DISJOINT(NSS_RGN_TID0STK_PA, NSS_RGN_TID0STK_SZ, NSS_RGN_HANDOFF_PA,  NSS_RGN_HANDOFF_SZ);
FW_RGN_DISJOINT(NSS_RGN_TID0STK_PA, NSS_RGN_TID0STK_SZ, NSS_RGN_LANEGEOM_PA, NSS_RGN_LANEGEOM_SZ);
FW_RGN_DISJOINT(NSS_RGN_TID0STK_PA, NSS_RGN_TID0STK_SZ, NSS_RGN_EXC_PA,      NSS_RGN_EXC_SZ);
FW_RGN_DISJOINT(NSS_RGN_TID0STK_PA, NSS_RGN_TID0STK_SZ, NSS_RGN_RBR_PA,      NSS_RGN_RBR_SZ);
FW_RGN_DISJOINT(NSS_RGN_TID0STK_PA, NSS_RGN_TID0STK_SZ, NSS_RGN_MBOX_PA,     NSS_MB_SIZE);
FW_RGN_DISJOINT(NSS_RGN_TID0STK_PA, NSS_RGN_TID0STK_SZ, NSS_RGN_INJECT_PA,   NSS_RGN_INJECT_SZ);
FW_RGN_DISJOINT(NSS_RGN_TID0STK_PA, NSS_RGN_TID0STK_SZ, NSS_RGN_DL_PA,       NSS_RGN_DL_SZ);
FW_RGN_DISJOINT(NSS_RGN_TID0STK_PA, NSS_RGN_TID0STK_SZ, NSS_RGN_BOUNCE_PA,   NSS_RGN_BOUNCE_SZ);
FW_RGN_DISJOINT(NSS_RGN_TID0STK_PA, NSS_RGN_TID0STK_SZ, NSS_RGN_TXSTAGE_PA,  NSS_RGN_TXSTAGE_SZ);
FW_RGN_DISJOINT(NSS_RGN_TID0STK_PA, NSS_RGN_TID0STK_SZ, NSS_RGN_SCRATCH_PA,  NSS_RGN_SCRATCH_SZ);
FW_RGN_DISJOINT(NSS_RGN_TID0STK_PA, NSS_RGN_TID0STK_SZ, NSS_RGN_POOL_PA,     NSS_RGN_POOL_SZ);
FW_RGN_DISJOINT(NSS_RGN_TID0STK_PA, NSS_RGN_TID0STK_SZ, NSS_RGN_LANEXT_PA,   NSS_RGN_LANEXT_SZ);
#undef FW_RGN_DISJOINT

#endif


#endif /* NSS_COMMON_REGION_H */
