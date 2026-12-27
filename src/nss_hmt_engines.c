// SPDX-License-Identifier: GPL-2.0-only
/* nss_hmt_engines.c -- the lane engines (TU FRAGMENT, #included by nss_lib.c).
 *
 * Config-time helpers, the per-lane geometry load, the uplink (WiFi -> WAN) reap and its
 * egress, then the lane itself via lane.h / lane_wbm.c / lane_dl.c / lane_run.c. Not a
 * standalone translation unit: the whole firmware is one TU so the datapath inlines freely.
 */
/* UL idle is suspend-driven: on a fully drained pass a lane `suspend`s its HW thread off the
 * AXI/DDR bus, so the WCSS beacon DMA owns the bus in the idle window. A lane that spin-polled
 * instead kept the bus busy enough to starve beacon TX under load. */
/* Inter-thread wake source (global int_stat0 bits): tid0's self-timed ticker fires
 * nss_int_set0(NSS_LANE_WAKE_ALL) each tick to resume the suspended worker lanes (the QGIC H2N
 * doorbell does not reach a cold core's int_stat). int_stat0 is GLOBAL, so each lane owns its
 * own bit (20 + li) and clears ONLY that bit: a lane clearing all of them could swallow a
 * sibling's wake and leave it suspended for good. */
#define NSS_LANE_WAKE_BIT(li)	(1u << (20 + (li)))
#define NSS_LANE_WAKE_ALL	((((1u << (LANE_COUNT - 1)) - 1u)) << 20)	/* workers = tid2..LANE_COUNT = li 0..LANE_COUNT-2 */
/* The wake bits are packed at bit 20 upward in the GLOBAL int_stat0. A lane count that runs
 * them off the end of the word would silently alias one lane's wake onto another's -- and a
 * lost or stolen wake is invisible: the lane simply never runs, which this project has twice
 * mistaken for a firmware wedge. */
_Static_assert(NSS_LANE_WAKE_ALL != 0u && (20u + (LANE_COUNT - 1u)) <= 32u,
	       "per-lane wake bits do not fit int_stat0 above bit 20 at this LANE_COUNT -- lanes "
	       "would alias onto each other's wake");
#define NSS_LANE_WAKE		NSS_LANE_WAKE_ALL	/* ticker fires every lane's bit each tick */
/* What a lane may clear in the GLOBAL int_stat0 before it suspends: everything but its siblings'
 * pending wakes and tid0's realtime-timer latch (NSS_RT_WAKE): clearing that would leave tid0
 * suspended for good, and with it every lane. */
/* ★ A LANE BLOCKED ON ITS RADIO ASKS FOR A FAST TICK. Software int_stat0 bit 26 (no
 * hardware source latches in bank 0 besides the lane wakes and NSS_RT_WAKE):
 * no thread unmasks it, so raising it wakes nobody; tid0 reads and clears it at each tick and
 * makes the next tick UL_TICK_FAST_MPT away while it keeps coming. A lane at its in-flight cap
 * waits for completions the radio writes one PPDU at a time (a few hundred frames every ~1 ms on
 * 6 GHz); sleeping a whole 1 ms tick for them left the 6 GHz air 24-27 % idle under a full queue
 * (2.35-2.58 Gbit/s delivered); waking at once (polling) gave 13-16 % idle, 2.89 Gbit/s, but
 * spins the core on a slow radio. Lanes that are idle keep the 1 ms tick. */
#define NSS_FAST_TICK_REQ	(1u << 26)
_Static_assert(!(NSS_FAST_TICK_REQ & (NSS_LANE_WAKE_ALL | NSS_RT_WAKE)),
	       "the fast-tick request bit collides with a wake bit");
#ifndef UL_TICK_FAST_MPT
#define UL_TICK_FAST_MPT 2500u		/* 100 us of the 25 MHz MPT */
#endif
/* ★ A LANE WITH TRAFFIC KEEPS THE FAST TICK A WHILE. A lane that drained its ring
 * sleeps to the next 1 ms tick, so a frame that finds it idle -- a game's update, every 15-20 ms
 * -- waits ~0.5 ms for it in each direction (measured: offloaded UDP down leg 2.1 ms vs native
 * 1.3). Each TCL batch (dl_aql_start) sets g_dl_hot and tid0 ticks fast (UL_TICK_FAST_MPT) for
 * DL_HOT_TICKS ticks after the last one: ~100 ms of 100 us ticks, which a 50 Hz game keeps alive;
 * a router with no downlink falls back to the 1 ms tick within 0.1 s. A plain word: same core,
 * one D-cache, and the tick loop re-reads it across its calls (nss_int_stat0, the timer). */
#ifndef DL_HOT_TICKS
#define DL_HOT_TICKS	1000u
#endif
static u32 g_dl_hot;
#define NSS_LANE_CLR0(li)	(~((NSS_LANE_WAKE_ALL | NSS_RT_WAKE | NSS_FAST_TICK_REQ) & \
				   ~NSS_LANE_WAKE_BIT(li)))
/* tid0's tick period on the hardware timer, in 25 MHz MPTVAL ticks: 1 ms, the cadence the spin
 * ticker measured (~900 Hz); the same bounds as UL_TICK_SPIN apply. */
#ifndef UL_TICK_MPT
#define UL_TICK_MPT 25000u
#endif
_Static_assert(UL_TICK_MPT >= 5000u && UL_TICK_MPT <= 125000u, "tick period outside [0.2 ms, 5 ms]");
/* tid0 ticker period, in register-spin iterations (~2-4 cycles each; at the ~1.7GHz UBI32
 * clock 500k iters ~= 0.6-1.2ms -- anywhere in [0.2ms, 5ms] works: << the host's 100ms liveness
 * gate, and the REO/RXDESC rings absorb >>1ms of frames at any rate we care about).
 * Calibrate on hardware via the MB->heartbeat.v rate (one increment per tick). */
#ifndef UL_TICK_SPIN
#define UL_TICK_SPIN 500000u
#endif
/* Fixed datapath constants (formerly the gen.sh knobs IDLEIO / DDRPOLL / TCLDB; every
 * released image set them to exactly these values, so they are the design now). */
#define DL_IDLE_IO_FIXED	0x0f	/* idle-path I/O policy (bit2 = moveio-published pass counter) */
#define DL_DDRPOLL_FIXED	0	/* RXDESC is detected by one EDMA PROD read per pass (dl_detect), not polled */
#define DL_TCL_DB_EVERY		8	/* ring the TCL HP every 8 egressed frames (the sweep optimum) */
/* DDR buffer-pool window guard: a reaped descriptor's buf paddr must land in the packed
 * pool [0x40000000,0x48000000) and be 4-aligned. Anything else is a stale/un-DMA'd slot;
 * skip it WITHOUT recycling -- touching a garbage paddr faults the agent into the
 * 0x80000000 all-gates-off AXI wedge. (Was inlined verbatim in 2 engines.) */
/* buf_is_wild (full-DDR validity for WiFi SMMU bufs) is defined in nss_stages.c (included first). */

/* RXFILL head-pointer prime: on the FIRST consume (PROD advanced => the host has published the
 * geometry) seed rf_hp from THIS LANE'S OWN live RXFILL PROD register, the index the host
 * prefilled to. The mailbox field is shared: the host writes it for every lane it stages, so
 * its VALUE is the last lane's and must never prime another lane (it did, when this lane's
 * prefill ended exactly at the ring's wrap and its register read 0: the lane then posted from
 * another lane's index, over slots the EDMA had not fetched). A register that reads 0 once the
 * host has staged anything IS a prefill that wrapped to slot 0, which is rf_ne in the host's
 * encoding; the mailbox only tells whether the host has staged at all. */
static inline __attribute__((always_inline)) u32 prime_rf_hp(u32 rf_ne, mmio_t rf_hp_db)
{
	u32 h = mmio_rd_tcm(rf_hp_db) & 0xffffu;	/* per-lane live RXFILL PROD (host prefill index) */

	if (h == 0u) {					/* wrapped to slot 0, or nothing staged yet */
		tcm_sync_inv((void *)&MB->dl_rf_hp.v);
		h = MB->dl_rf_hp.v ? rf_ne : 0u;
	}
	/* A bad or unpublished value is NOT guessed (it was: 256). A guessed head posts over
	 * RXFILL slots the EDMA has not fetched -- two owners of one buffer. 0 = no trustworthy
	 * head; dl_prime parks the lane. rf_ne is masked back to slot 0 at the post. */
	if (h > rf_ne) h = 0u;
	return h;
}

/* Block until the host publishes the egress geometry (peer/vdev/TCL/WBM): dl_spsc is the
 * config-READY flag, set LAST by the host after every other field. Poll via cache-miss read
 * (block-MT yield so the reap lanes run meanwhile). */
static inline __attribute__((always_inline)) void wait_config_ready(void)
{
	for (;;) {
		/* ★ INVALIDATE + cached read. dl_spsc is host-written (lands in DDR); tcm_inv drops the
		 * stale line with no `sync` and outside the cache-op lock, so the cached read below
		 * fetches the host's value. A moveio read is not used: moveio is for the register
		 * window, not cacheable DRAM, and can return a stale line. */
		tcm_inv((void *)&MB->dl_spsc.v);
		if (MB->dl_spsc.v) break;
		{ u32 s; for (s = 0; s < 4096u; s++) __asm__ __volatile__(""); }
	}
}

/* Config-phase serialization gate. Two lanes running the sync-heavy arm-time config at once
 * is the vendor-documented >=3-thread speculative-sync-cancel deadlock, so lane li waits until
 * lane li-1 released the gate, runs its WHOLE config, then releases li+1. A cached .bss word:
 * the shared PIPT D-cache makes the sibling's store visible to a plain read, and the release
 * is a completion-correct writeback (nss_pub). A parked lane still releases before suspending. */
static volatile u32 cfg_gate;
/* Low half: the next lane allowed to configure (== lanes done, parked or not). High half: the
 * workers that finished config and RUN (bit li), set by the release on the success path only -- a
 * lane that parks (unstaged, 0xfb, 0xfd, 0xfe) releases without it. Once the barrier has passed,
 * every worker has released the gate one way or the other, so the high half is the set of lanes
 * that will reap and uplink_assign_reo spreads the REO rings over exactly them. Only the lane
 * holding the gate writes the word, so the read-modify-write needs no lock. */
#define CFG_GATE_LANES		0xffffu
#define CFG_GATE_LIVE_SH	16u
#define CFG_GATE_SET(li, live) do {								\
	cfg_gate = (cfg_gate & ~CFG_GATE_LANES) | ((live) ? 1u << (CFG_GATE_LIVE_SH + (li)) : 0u) |	\
		   ((li) + 1u);									\
	nss_pub((void *)&cfg_gate);								\
} while (0)
#define CFG_GATE_RELEASE(li)		CFG_GATE_SET(li, 0)	/* parked: no share of the rings */
#define CFG_GATE_RELEASE_LIVE(li)	CFG_GATE_SET(li, 1)	/* configured: this lane reaps */
#define CFG_GATE_READ()			(cfg_gate & CFG_GATE_LANES)
#define CFG_LIVE()			(cfg_gate >> CFG_GATE_LIVE_SH)
/* No live lane below li. The once-per-firmware duties (the buffer table and exception cursors at
 * config, the hit-counter publish and the refill-queue manifest at run time) belong to the FIRST
 * LIVE lane, not to lane 0: a board's lane 0 can park (a refused geometry), and its duties then
 * went undone -- no flow keepalive, no refill queues in the shutdown manifest. During the serialized
 * config the lanes below li have all released the gate, so this is already the final answer for
 * them; after the barrier it is the final answer for every lane. */
#define CFG_FIRST_LIVE(li)		((CFG_LIVE() & ((1u << (li)) - 1u)) == 0u)

/* struct lane_geom -- one DDR entry per WORKER lane, pointed to by MB->dl_lane_geom.v
 * (0=off). The per-lane {TCL,WBM} RING geometry ONLY; the vdev egress ctx (tclmeta/
 * search/ast/lmac) is shared (TX, one BSS). Indexed by the 0-based worker index `li`
 * (hmt_thread calls the engine with HW_tid-1, and the engine sets li = that - 1 =
 * HW_tid-2, so li = 0 for the first worker HW tid2), so the table has LANE_COUNT-1
 * entries. The host lays out one entry per worker in this order (12 u32 = 48 B stride). */
/* The entry is struct nss_lane_geom in nss_abi.h: read by NSS_LG_OFF(field)
 * from the entry's pa, kept in c->g[] by NSS_LG_W(field) for the DL half. */
/* c->g[] holds the DL half only (NSS_LANE_GEOM_DL_W words): an index past it would write into the
 * rest of struct lane_cfg. Checked at every use, so a reordered contract struct fails the build. */
#define LGW(f)	({ _Static_assert(NSS_LG_W(f) < NSS_LANE_GEOM_DL_W,				\
			  "lane geom field " #f " is outside the DL half c->g[] holds");	\
		   (u32)NSS_LG_W(f); })

#include "lane.h"

static u32 g_geom_refused;	/* lane / uplink geometry words refused at config (DL_CTR_GEOMREFUSED) */

_Static_assert(NSS_NWORKERS <= 16u, "the live-lane mask is the gate word's high half (cfg_gate)");
/* The worker table fits the carve the host stages it in (and rsc_table.c zeroes at every load). */
_Static_assert(NSS_NWORKERS * sizeof(struct nss_lane_geom) <= NSS_RGN_LANEGEOM_SZ,
	       "the lane geometry table does not fit NSS_RGN_LANEGEOM");

/* MB->dl_lane_geom is UNTRUSTED like every mailbox word, and every lane issues moveio reads at it
 * (uncached: a wild value reads whatever sits there, a register included). The host only ever
 * stages the table in its carve, so that address or 0 (not staged); anything else is refused and
 * counted, and the lane parks as unstaged. */
static __attribute__((noinline)) u32 lane_geom_table(void)
{
	u32 gpa = mb_peek(dl_lane_geom);

	if (gpa && gpa != NSS_RGN_LANEGEOM_PA) {
		g_geom_refused++;
		g_mmio_refused++; g_mmio_lastpa = gpa;
		return 0u;
	}
	return gpa;
}

/* The singular words load_lane_cfg takes beside the entry: the payload offset the
 * TCL descriptor adds to every buffer, the pool depth that indexes pend[]/stash[], and the shared
 * PEER/TDEV tables dl_single_vdev_ctx walks. The tables must sit inside the handoff carve like
 * the per-lane lpeer/lvdev; a bad one is dropped (the lane runs on its own context), a bad
 * offset or depth parks the lane (unstaged = 2). */
static __attribute__((noinline)) void lane_cfg_bound(struct lane_cfg *c)
{
	if ((c->dl_ph > 0x100u || c->pool_nbuf > PEND_N) && !c->unstaged) {
		c->unstaged = 2u;
		g_geom_refused++;
	}
	if (c->peer_tbl && (c->peer_tbl < NSS_RGN_HANDOFF_PA || (c->peer_tbl & 31u) ||
			    c->peer_tbl + NSS_PEER_SLOT > NSS_RGN_HANDOFF_PA + NSS_RGN_HANDOFF_SZ)) {
		c->peer_tbl = 0u;
		g_geom_refused++;
	}
	if (c->vdev_tbl && (c->vdev_tbl < NSS_RGN_HANDOFF_PA || (c->vdev_tbl & 31u) ||
			    c->vdev_tbl + NSS_VDEV_SLOT > NSS_RGN_HANDOFF_PA + NSS_RGN_HANDOFF_SZ)) {
		c->vdev_tbl = 0u;
		g_geom_refused++;
	}
}

/* ★ THE REST OF lane_geom IS UNTRUSTED TOO. load_lane_cfg bounded only the TCL
 * base; the WBM half went straight into wbm_bootstrap's zeroing loop ([wbm_base, + rsize*4): with
 * the loader's 0xa5a5a5a5 poison on a half-written entry, a multi-GB scribble), egress_tcl writes
 * 32 B at base + hp*4 BEFORE its wrap test, and a TCL entry size the fw does not write was refused
 * per frame AFTER the in-flight credit was taken -- one credit leaked per frame, the lane pinned
 * throttled. All of it is decided once, here: a lane whose geometry fails parks (code 0xfb)
 * with the config gate released, and the refusal is counted. The WBM HP word is the LMAC's DDR
 * shadow, so it is a DRAM word (dram_ok), never a register (mmio_ok). Out of line and pointer-
 * only so load_lane_cfg's frame (the retired frame-lint) does not grow. Returns 1 = usable. */
static __attribute__((noinline)) int lane_geom_ok(const struct lane_cfg *c)
{
	const u32 *g = c->g;

	/* TCL: the descriptor the fw writes is A11K_TCL_DESC_WORDS; ring [base, base + nent*esize*4) */
	if (g[LGW(tcl_esize)] != A11K_TCL_DESC_WORDS || !g[LGW(tcl_nent)] || g[LGW(tcl_nent)] >= 0x10000u ||
	    !dram_ok(g[LGW(tcl_base)] + g[LGW(tcl_nent)] * g[LGW(tcl_esize)] * 4u - 1u))
		return 0;
	if (g[LGW(tcl_hp)] >= g[LGW(tcl_nent)] * g[LGW(tcl_esize)] || (g[LGW(tcl_hp)] & (A11K_TCL_DESC_WORDS - 1u)))
		return 0;			/* the seed HP: inside the ring, on a descriptor boundary */
	/* WBM (0 base = not armed: dl_config parks 0xfe on that, loudly, as before) */
	if (g[LGW(wbm_base)]) {
		u32 es = g[LGW(wbm_esize)] ? g[LGW(wbm_esize)] : 4u;

		if ((es & (es - 1u)) || es > 32u || !g[LGW(wbm_nent)] || g[LGW(wbm_nent)] >= 0x10000u || (g[LGW(wbm_base)] & 3u) ||
		    !dram_ok(g[LGW(wbm_base)]) || !dram_ok(g[LGW(wbm_base)] + g[LGW(wbm_nent)] * es * 4u - 1u))
			return 0;
		/* The drain consumes a completion with a cached store + line writeback (the uncached
		 * form costs ~17 % per downlink frame). That is
		 * safe only when every entry owns whole 32-B lines: a 32-B-aligned ring of entries of at
		 * least 8 words. Otherwise the writeback could carry a stale copy of the NEXT entry over
		 * a completion the WCSS just wrote. ath11k's reserved WBM rings are 1 MB aligned with
		 * 8-word entries; anything else parks the lane (0xfb) instead of risking it. */
		if ((g[LGW(wbm_base)] & 31u) || es < 8u)
			return 0;
		if (g[LGW(wbm_hp_pa)] && (!dram_ok(g[LGW(wbm_hp_pa)]) || (g[LGW(wbm_hp_pa)] & 3u)))
			return 0;		/* the producer shadow: a DDR word, or none */
	}
	return 1;
}

/* Load THIS lane's egress config once: shared vdev ctx + resolve tables + prehdr/cap
 * (all singular), then the per-lane {TCL,WBM} RING geometry -- from the dl_lane_geom
 * table[w] when published (N>1), else the shared tx_ + dl_wbm_ singular fields (N=1
 * fallback, byte-behaviour of the old LOAD_DL_EGRESS_CFG). Runs ONCE per lane -> NOT
 * DLTCM (lives in DDR .text; keeps the table-parse out of the .tcmtext budget). */
__attribute__((noinline, optimize("O1", "no-crossjumping")))	/* O1 = conservative frames: kept as every
							 * certified image was built (the frame scribble
							 * it answered was the stack overlap,
							 * docs/worker-stack-overlap.md) */
/* ★ li COMES FROM *c, NOT FROM A PARAMETER -- the engine body's enum-literal law, one level down.
 * li indexes the geom table and selects which REO rings the lane owns, so a mis-homed li means
 * two lanes reap the same ring (double consume, double recycle). Hardening, not a diagnosed fix. */


static void load_lane_cfg(struct lane_cfg *c)
{
	const u32 li = c->li;


	DIAG_BC2_INIT(li + 2u, 0x01u);		/* SUB-STAGE bisect of load_lane_cfg (3-lane concurrent-sync hang) */
	DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x10u);	/* moveio trace: entered load_lane_cfg */
	load_txv_cfg();				/* shared vdev egress ctx -> TX (4x mb_rd = 4x locked nss_sync_inv) */
	dscp_tid_load();			/* the AP's DSCP -> TID table (MBF_DSCP_TID), if the host published one */
	DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x11u);	/* survived load_txv_cfg's syncs */
	DIAG_BC2_MARK(li + 2u, 0x02u);		/* load_txv_cfg done */
	tcm_sync_inv((void *)&MB->tx_peer_tbl.v);  DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x12u);
	tcm_sync_inv((void *)&MB->tx_vdev_tbl.v);  DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x13u);
	tcm_sync_inv((void *)&MB->dl_prehdr.v);    DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x14u);
	/* config-time (once per lane), so an explicit invalidate costs nothing and a stale
	 * window here would silently drop 100% of the DL traffic. */
	tcm_sync_inv((void *)&MB->dl_pool_lo.v);   tcm_sync_inv((void *)&MB->dl_pool_hi.v);
	tcm_sync_inv((void *)&MB->dl_inflight_cap.v);
	tcm_sync_inv((void *)&MB->dl_rf_hp.v);    tcm_sync_inv((void *)&MB->dl_rf_bufsz.v);
	DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x15u);
	DIAG_BC2_MARK(li + 2u, 0x04u);		/* singular-field sync block done */
	c->peer_tbl = MB->tx_peer_tbl.v; c->vdev_tbl = MB->tx_vdev_tbl.v;
	c->dl_ph = MB->dl_prehdr.v; c->cap = MB->dl_inflight_cap.v;
	c->pool_lo = MB->dl_pool_lo.v; c->pool_hi = MB->dl_pool_hi.v;
	/* ★ MANDATORY read-back: c->pool_lo/hi are otherwise WRITE-ONLY in this function (the
	 * engine reads them later). Feeding both through this side-effecting moveio store makes the
	 * stores live, so they are materialized; it doubles as a check that the host's window arrived. */
	DIAG_CRUMB(CRUMB_POOL, li + 2u, (c->pool_lo >> 16) | ((c->pool_hi >> 16) << 16));
	c->geom_pa = lane_geom_table();
	if (c->geom_pa) {				/* N>1: this worker's own {TCL,WBM} from table[li] (li = 0-based worker) */
		/* Read the 48-byte geom entry via UNCACHED moveio (tcm_io_read) rather than a cached read
		 * behind line invalidates: entries past the first are not cache-line aligned, and a
		 * cached read of one returned stale words (wbm_desc = 0), which disabled that lane's WBM
		 * drain. moveio bypasses the cache for this host-written DDR. */
		c->gp = c->geom_pa + li * (u32)sizeof(struct nss_lane_geom);

		DIAG_BC2_MARK(li + 2u, 0x08u);	/* geom-table entry read (moveio) */
#define LG_RD(f)	(c->g[LGW(f)] = tcm_io_read(c->gp + NSS_LG_OFF(f)))
		LG_RD(tcl_base); LG_RD(tcl_hp);    LG_RD(tcl_hp_pa); LG_RD(tcl_nent); LG_RD(tcl_esize); LG_RD(tcl_rbm);
		LG_RD(wbm_base); LG_RD(wbm_hp_pa); LG_RD(wbm_tp_pa); LG_RD(wbm_nent); LG_RD(wbm_esize); LG_RD(wbm_desc);
#undef LG_RD
		/* ★ VALIDATE the lane's TCL ring base, don't just test it for zero. The words come
		 * from a DDR table; garbage outside DRAM (e.g. in the PCIe outbound window) would
		 * turn egress_tcl's 32-byte descriptor write into a root-complex write to a device,
		 * which resets the SoC. A TCL ring lives in DDR: anything else parks the lane. */
		c->unstaged = (c->g[LGW(tcl_base)] == 0u) || c->g[LGW(tcl_base)] < NSS_DRAM_LO || c->g[LGW(tcl_base)] >= NSS_DRAM_HI ||
			      (c->g[LGW(tcl_base)] & 7u) != 0u;
		if (c->unstaged && c->g[LGW(tcl_base)]) {	/* staged but refused: park LOUDLY (0xfb), not as "not armed" */
			g_mmio_refused++; g_mmio_lastpa = c->g[LGW(tcl_base)];	/* visible via DL_CTR_BADDB/_LASTDB */
			c->unstaged = 2u;
		} else if (!c->unstaged && !lane_geom_ok(c)) {
			c->unstaged = 2u;
			g_geom_refused++;		/* DL_CTR_GEOMREFUSED */
			g_mmio_refused++; g_mmio_lastpa = c->g[LGW(tcl_base)];
		}
		c->tr.base  = nomap_at(c->g[LGW(tcl_base)]); c->tr.hp = c->g[LGW(tcl_hp)]; c->tr.hp_pa = mmio_at(c->g[LGW(tcl_hp_pa)]);
		/* ★ WHO WRITES THE RADIO'S POINTERS (ABI 3.4). The host names in db_own
		 * the registers the firmware writes itself -- a WCSS register or the PCIe radio's BAR --
		 * and relays the others from the published words. A SoC TCL head is
		 * always the firmware's (a WCSS register, rung since the first downlink). A PCIe
		 * register the host did not hand over, or outside the root complex's window, stays
		 * the relay's: one writer per register, never two (the fw's TCL head and the host's
		 * WBM tail on the same BAR, under load, hard-lock the SoC). */
		{
			struct lane_db *const d = &lane_dbs[li];
			u32 own = tcm_io_read(c->gp + NSS_LG_OFF(db_own));

			lane_bls[li].fc = tcm_io_read(c->gp + NSS_LG_OFF(rx_flags)) & NSS_LG_RX_FILL_FC;
			u32 hp = c->g[LGW(tcl_hp_pa)], tp = c->g[LGW(wbm_tp_pa)];

			d->tcl_pcie = pa_pcie(hp);
			d->wbm_pcie = pa_pcie(tp);
			d->fw_tcl = (u32)(pa_wcss(hp) || ((own & NSS_LG_DB_OWN_TCL) && d->tcl_pcie));
			d->fw_wbm = (u32)((own & NSS_LG_DB_OWN_WBM) && (pa_wcss(tp) || d->wbm_pcie));
			d->tcl_mine = d->fw_tcl;
			/* a PCIe lane with a pointer left to the host rings the host when it publishes */
			c->host_relayed = (u32)((d->tcl_pcie || d->wbm_pcie) && !(d->fw_tcl && d->fw_wbm));
		}
		c->tr.nent  = c->g[LGW(tcl_nent)]; c->tr.esize = c->g[LGW(tcl_esize)]; c->tr.rsize = c->g[LGW(tcl_nent)] * c->g[LGW(tcl_esize)]; c->tr.rbm = c->g[LGW(tcl_rbm)];
		c->wbm_base = c->g[LGW(wbm_base)]; c->wbm_hp_pa = c->g[LGW(wbm_hp_pa)]; c->wbm_tp_pa = c->g[LGW(wbm_tp_pa)];
		c->wbm_es   = c->g[LGW(wbm_esize)] ? c->g[LGW(wbm_esize)] : 4u;
		c->wbm_rsize = c->g[LGW(wbm_nent)] * c->wbm_es; c->wbm_esmask = c->wbm_es - 1u;
		c->wbm_desc = c->g[LGW(wbm_desc)];
		/* the RX half (this lane's OWN ring depths), by field offset like everything else */
		c->rx_nent = tcm_io_read(c->gp + NSS_LG_OFF(rxdesc_nent));
		c->rf_nent = tcm_io_read(c->gp + NSS_LG_OFF(rxfill_nent));
		c->pool_base = tcm_io_read(c->gp + NSS_LG_OFF(pool_base));
		c->pool_nbuf = tcm_io_read(c->gp + NSS_LG_OFF(pool_nbuf));
		/* the TX half: this lane's own egress ctx, already in the template's packing */
		c->tr.tclmeta = tcm_io_read(c->gp + NSS_LG_OFF(tx_tclmeta));
		c->tr.enc     = tcm_io_read(c->gp + NSS_LG_OFF(tx_search));
		c->tr.ast     = tcm_io_read(c->gp + NSS_LG_OFF(tx_ast));
		c->tr.lmac    = tcm_io_read(c->gp + NSS_LG_OFF(tx_lmac)) & 0xffu;
		c->tr.tmpl_valid = 0u;
		{	/* the TCL TP shadow is UNTRUSTED mailbox input: a word-aligned DDR address or nothing */
			u32 tp = tcm_io_read(c->gp + NSS_LG_OFF(tcl_tp_pa));

			c->tr.tp_pa = (tp && dram_ok(tp) && !(tp & 3u)) ? tp : 0u;
		}
		{	/* per-lane cap (dl_config clamps it below PEND_N); the shared word was last-writer-wins */
			u32 lc = tcm_io_read(c->gp + NSS_LG_OFF(inflight_cap));

			if (lc)
				c->cap = lc;
		}
		{	/* [30] [31]: untrusted like every mailbox word -- inside the handoff carve or nothing */
			u32 pt = tcm_io_read(c->gp + NSS_LG_OFF(peer_tbl));
			u32 vt = tcm_io_read(c->gp + NSS_LG_OFF(vdev_tbl));
			int ok = pt >= NSS_RGN_HANDOFF_PA && pt + NSS_PEER_SLOT <= NSS_RGN_HANDOFF_PA + NSS_RGN_HANDOFF_SZ &&
				 vt >= NSS_RGN_HANDOFF_PA && vt + NSS_VDEV_SLOT <= NSS_RGN_HANDOFF_PA + NSS_RGN_HANDOFF_SZ &&
				 !(pt & 31u) && !(vt & 31u);

			c->lpeer = ok ? pt : 0u;
			c->lvdev = ok ? vt : 0u;
			if (!ok && (pt || vt))
				g_geom_refused++;
			c->vc_gp = c->vc_gv = 0xffffffffu;	/* odd: never a settled generation -> first check runs */
			c->vc_multi = 0u;
			c->vc_tick = 255u;			/* ... and the first batch checks */
			c->tr.w3o = 0u;
		}
		DIAG_CRUMB(CRUMB_IDPOOL, li + 2u, (c->pool_base >> 16) | (c->pool_nbuf << 16));	/* + the read-back */
		/* ★ c->wbm_desc is WRITE-ONLY inside load_lane_cfg (unlike c->wbm_es, which
		 * c->wbm_rsize reads back), and the compiler may drop a write-only store to the
		 * escaping c; flushes and asm barriers did not prevent it. A genuine READ-BACK through
		 * the side-effecting moveio store below makes the store live, so it is materialized. */
		DIAG_CRUMB(CRUMB_GEOM,  li + 2u, c->gp);	/* entry base addr the fw computed */
		DIAG_CRUMB(CRUMB_GEOM2, li + 2u, (c->g[LGW(wbm_desc)] & 0xfu) | ((c->wbm_desc & 0xfu) << 4)	/* c->g[LGW(wbm_desc)] | c->wbm_desc read-back (the materialization forcer) */
					| ((c->g[LGW(wbm_esize)] & 0xffu) << 8) | ((c->g[LGW(wbm_nent)] & 0xffffu) << 16));
	} else {
		c->unstaged = 1u;		/* no geom table: the host did not stage this arm -> park */
	}
	DIAG_BC2_MARK(li + 2u, 0x10u);		/* geom/else branch done; entering single_vdev resolve */
	DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x16u);	/* past geom parse */
	lane_cfg_bound(c);
	if (c->peer_tbl && c->vdev_tbl)
		(void)dl_single_vdev_ctx(c->vdev_tbl);	/* a single valid vdev: its ctx into TX.* */
	/* The template's TID: 0. Every frame then gets its own from its DSCP (strip_vlan ->
	 * egress_tcl). It was (TX.tid + li), and TX.tid is the upper
	 * half of the vdev's lmac word, its vdev TYPE (AP = 1): lanes 0/1/2 sent on TIDs 1/2/3. */
	c->tr.tid = 0u;
	DIAG_BC2_MARK(li + 2u, 0x20u);		/* single_vdev done -> load_lane_cfg returning */
	DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x17u);	/* load_lane_cfg RETURNING */
}

/* ★ UPLINK (WiFi->WAN) is part of the ONE bidirectional per-lane engine: every downlink lane
 * also reaps the WiFi REO dest ring(s) it owns once per loop iteration, so a single build does
 * both directions. Inert until the host stages the REO geometry (n_reo > 0). */


/* ★ STALE-REPLAY / OWNERSHIP-GRANT SEED: at config load and at every go 0->2 grant, set each
 * owned REO ring's consumer index from the live ring state and publish it to the TP relay word.
 * The native driver consumes these rings whenever the fw does not own them; starting from 0 or
 * from a previous grant's cursor would replay that backlog (re-injected frames, double-recycled
 * cookies). Not DLTCM: runs only on rare grant transitions. */
/* The relay TP word (NSS_RELAY_PA + NSS_RELAY_TP_OFF + 4*ring) is written by reo_tp_publish
 * while granted. At a host->fw grant the HOST writes it too (ath11k 99994), with bit 31 set:
 * "the native reaper stopped HERE". Seeding from that word instead of from HP means no REO
 * entry is skipped at the handoff -- a skipped entry is a lost frame AND, in a pool build, a
 * buffer that never returns (one STA re-association under load can lose thousands of frames
 * and drain the spare queue). The flag cannot be produced by an older host
 * (it only ever reads the word) and a valid cursor never has bit 31 set. */
#define REO_TP_HOST_BIT	0x80000000u
static u32 g_reo_tp_pubd[MAX_RING];	/* last TP written to the relay word, per ring */
/* The relay carve is PER DEVICE SLOT: NSS_RELAY_PA + slot * 0x40, TP words at +0, the tick's HP
 * bridge words at +0x20 (ath11k publish_reo e[1]). The fw learns its slot only through that HP word
 * address (u->rtp[i], handoff e[3]); the TP word is the same slot's +0 + 4i. Slot 0 is the SoC,
 * slot 1 the QCN9074 (a QCN ring published at the slot-0 address is never seen: the host
 * relays TP=0 and the MAC drops everything as ring-full).
 * Returns 0 when the address is not a relay HP word of ring i in one of the 4 slots. */
static u32 reo_tp_word(const struct ulane *u, u32 i)
{
	u32 a = u->rtp[i], off;

	if (a < NSS_RELAY_PA || a >= NSS_RELAY_PA + NSS_HANDOFF_DEVS * NSS_RELAY_SLOT)
		return 0u;
	/* ABI v2: ring i is a GLOBAL index (the QCN's rings are 4..7), the relay word is per
	 * device slot and per that device's own ring 0..3 -- so check the slot against the
	 * ring's device and the offset against the four HP-bridge words, not against i
	 * (with `i` the QCN rings would never publish). */
	if ((a - NSS_RELAY_PA) / NSS_RELAY_SLOT != u->rdev[i])
		return 0u;
	off = (a - NSS_RELAY_PA) % NSS_RELAY_SLOT;
	if (off < NSS_RELAY_HP_OFF || off >= NSS_RELAY_HP_OFF + NSS_HANDOFF_REO_MAX * 4u || (off & 3u))
		return 0u;
	return a - NSS_RELAY_HP_OFF;			/* same slot, TP_OFF (0) + 4*ring */
}
static u32 g_reo_seed_host, g_reo_seed_hp;	/* grant seeds taken from the host word / from HP */

static void ulane_seed_tp(struct ulane *u)
{
	u32 i;

	for (i = 0; i < u->n_reo; i++) {
		dmaprod_seen_t seen;

		if (!u->rb[i] || !u->rrs[i]) continue;
		if (reo_tp_word(u, i)) {
			u32 w = tcm_io_read(reo_tp_word(u, i));

			if ((w & REO_TP_HOST_BIT) && (w & ~REO_TP_HOST_BIT) < u->rrs[i] &&
			    ((w & ~REO_TP_HOST_BIT) % REO_ESIZE) == 0u) {
				u->tp[i] = w & ~REO_TP_HOST_BIT;
				g_reo_tp_pubd[i] = ~0u;	/* republish the clean value on the first pass */
				g_reo_seed_host++;
				g_rg[RGR_SEED] = (g_reo_seed_host << 16) | (g_reo_seed_hp & 0xffffu);
				rg_publish();
				continue;
			}
			g_reo_seed_hp++;
		}
		seen = dmaprod_sync(mmio_at(u->rhwhp[i] ? u->rhwhp[i] : u->rrelay[i]));
		u->tp[i] = dmaprod_idx(seen) & (u->rrs[i] - 1u);
	}
	/* ★ REFILL producer HP re-seed: the native driver replenishes the SW2RXDMA rings
	 * (advancing the shared HP shadow) in every go != 2 window. Resuming from a stale rf_hp
	 * would overwrite the host's live postings and rewind the HW HP, so the RXDMA re-consumes
	 * stale paddrs. Re-read the live shadow at every grant, mirroring the REO tp seed above. */
	/* multi-worker: the shared cursors re-seed themselves from the live HW HP at the first
	 * recycle after a REVOKE (dl_ul_pass -> ul_refill_invalidate), never at the grant edge --
	 * two workers see that edge at different times, and a second seed would discard the
	 * first worker's undoorbelled entries. Nothing to do here. */
}

/* Load the uplink REO + refill + EDMA-TX-inject geometry ONCE (after wait_config_ready).
 * n_reo == 0 => uplink off; inj_base == 0 => reap + recycle only (no egress). Every worker lane
 * runs the full RX+TX datapath and only the rings are split: worker li owns REO ring i where
 * i % nworkers == li, so the barrel scheduler interleaves identical pipelines. */
__attribute__((section(".tcmtext"), noinline, optimize("O1", "no-crossjumping")))	/* TCM-resident (avoids DDR I-fetch contention); O1 as for load_lane_cfg */
/* ★ VALIDATE the uplink egress config before a single byte of it reaches the bus. These words
 * come from host-published DDR and are used raw as descriptor memory and MMIO addresses; a bad
 * one would be a wild write or an unbounded MMIO access, which resets the SoC silently. Refuse
 * as a SET: clearing inj_base disables egress for this lane only (it still reaps and recycles),
 * and mmio_ok() makes the refusal visible in g_mmio_refused/g_mmio_lastpa. */
static void ul_egress_validate(struct ulane *u)
{
	int ok;

	if (!u->inj_base)
		return;				/* egress not configured for this lane -- nothing to check */
	ok = dram_ok(u->inj_base) && mmio_ok(u->inj_hp_pa);
	/* ★ AND THE CAPMASKS, WHICH MULTIPLY THOSE BASES. A base check proves only the first
	 * byte; both rings are indexed as base + (idx & capmask) * stride with a mailbox capmask,
	 * and bounce_copy() writes up to 2 KB per slot. Require a power-of-two-minus-one and the
	 * WHOLE indexed span in DRAM. */
	ok = ok && u->inj_capmask && u->inj_capmask < 0x10000u &&
	     !(u->inj_capmask & (u->inj_capmask + 1u)) &&
	     dram_ok(u->inj_base + u->inj_capmask * 8u + 7u);
	if (u->cmpl_prod_pa || u->cmpl_cons_pa)
		ok = ok && mmio_ok(u->cmpl_prod_pa) && mmio_ok(u->cmpl_cons_pa);
	if (!ok) {
		u->inj_base = u->inj_capmask = u->inj_cidx = u->inj_hp_pa = 0;
		u->cmpl_prod_pa = u->cmpl_cons_pa = 0;
		g_ul_egress_refused++;
		/* Also bump the EXISTING published counter so a refusal is visible on the host with
		 * no ABI change: the engine publishes baddb + g_mmio_refused as DL_CTR_BADDB. A
		 * dram_ok() failure short-circuits before mmio_ok() runs, so count it here rather
		 * than relying on mmio_ok having been reached. */
		g_mmio_refused++;
	}
}

#define UL_INFL_N	64u		/* in-place injects in flight per lane (ul_infl_*, below) */
_Static_assert((UL_INFL_N & (UL_INFL_N - 1u)) == 0u, "UL_INFL_N must be a power of two");
_Static_assert(UL_INFL_N == NSS_UL_INFL_N, "the in-flight record is the contract's (the shutdown manifest)");

/* ★ THE ABI-v2 UPLINK CARVE IS UNTRUSTED INPUT. Its words become moveio targets
 * (the HP shadows), ring masks (rsize - 1: a power of two or the wrap is unreachable), store bases
 * (rf_write_entry, nomap_wr -- not region-asserted in the hot path) and doorbells (the refill HP).
 * One predicate per ring, at config: ring_geom_ok (a genuine pow2 mask < 0x10000 AND the whole
 * indexed span in DRAM) for each ring, DRAM + word alignment for each shadow word -- they are the
 * LMAC's DDR shadows, so mmio_ok would be the wrong window -- and the hal_rx_desc size frame_locate
 * adds to every buffer. A ring that fails is zeroed (every consumer already skips a zero base) and
 * counted; the rest of the lane's uplink runs. Pointer-only, out of line. */
static int ul_word_ok(u32 pa)
{
	return !pa || (dram_ok(pa) && !(pa & 3u));
}

static __attribute__((noinline)) void ul_reo_bound(struct ulane *u, u32 i, u32 dsz)
{
	u32 idx = u->rhwhp[i] ? u->rhwhp[i] : u->rrelay[i];

	if (!u->rb[i] && !u->rrs[i])
		return;						/* not staged */
	if (u->rrs[i] >= REO_ESIZE && ring_geom_ok(u->rb[i], u->rrs[i] - 1u, 4u) &&
	    idx && ul_word_ok(idx) && ul_word_ok(u->rhwhp[i]) && ul_word_ok(u->rrelay[i]) &&
	    (u->rdsz[i] ? u->rdsz[i] : dsz) - 1u < 0x200u)	/* 1..0x200: hal_rx_desc is never empty */
		return;
	u->rb[i] = u->rrs[i] = u->rhwhp[i] = u->rrelay[i] = u->rtp[i] = u->rdsz[i] = lane_dbs[u->li].rhwtp[i] = 0u;
	g_geom_refused++; g_mmio_refused++;
}

static __attribute__((noinline)) void ul_ref_bound(struct ulane *u, u32 i)
{
	if (!u->rf_base[i] && !u->rf_rsize[i])
		return;
	if (u->rf_rsize[i] >= REF_ESIZE && ring_geom_ok(u->rf_base[i], u->rf_rsize[i] - 1u, 4u) &&
	    ul_word_ok(u->rf_hp_pa[i]) && ul_word_ok(u->rf_tp_pa[i]))
		return;
	u->rf_base[i] = u->rf_rsize[i] = u->rf_hp[i] = u->rf_hp_pa[i] = u->rf_tp_pa[i] = 0u;
	g_geom_refused++; g_mmio_refused++;
}

/* ★ li COMES FROM *u, NOT FROM A PARAMETER -- see load_lane_cfg() above for why. */
static void uplink_load_cfg(struct ulane *u)
{
	/* ★ CONFIG PHASE IS SYNC-FREE: every host-written field below is read with mb_peek
	 * (invalidate + cached read), not a speculative `sync`, which can deadlock while sibling
	 * lanes wait at the config barrier. Not moveio either: the mbox is cacheable DRAM. */
	const u32 li = u->li;
	u32 i, gpa, e;

	DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x20u);	/* entered uplink_load_cfg */
	gpa = mb_peek(ul_geom_pa);
	for (i = 0; i < MAX_RING; i++) {
		u->rb[i] = u->rrs[i] = u->rhwhp[i] = u->rrelay[i] = u->rtp[i] = u->tp[i] = lane_dbs[u->li].rhwtp[i] = 0;
		u->rf_base[i] = u->rf_rsize[i] = u->rf_hp[i] = u->rf_hp_pa[i] = 0;
		u->rdev[i] = u->rlp[i] = u->rqcn[i] = u->rdsz[i] = 0;
	}
	u->cur_dev = u->cur_lp = 0;
	u->reaped = u->badbuf = u->injected = u->dropped = u->recycled = 0;
	u->n_reo = 0;			/* the REO rings are assigned after the barrier (uplink_assign_reo) */
	u->nworkers = 1u;		/* ... and the live-worker count with them */
	/* refill entry i == logical pdev i: NSS_LPDEVS of them, not MAX_RING (the per-pdev tables --
	 * refg, the pool queues, the buftab rows -- are NSS_LPDEVS deep) */
	u->n_refill = mb_peek(n_refill); if (u->n_refill > NSS_LPDEVS) u->n_refill = NSS_LPDEVS;
	for (i = 0; i < u->n_refill; i++) {
		if (!gpa)
			break;
		e = gpa + NSS_ULG_REF_OFF + i * NSS_ULG_ENT_SZ;	/* entry i == logical pdev i */
		u->rf_base[i]  = tcm_io_read(e + NSS_ULG_REF_F(base));
		u->rf_rsize[i] = tcm_io_read(e + NSS_ULG_REF_F(rsize));
		u->rf_hp[i]    = tcm_io_read(e + NSS_ULG_REF_F(hp));
		/* mbox values are untrusted: an out-of-range or REF_ESIZE-misaligned head makes
		 * refill_recycle's wrap unreachable (see the >= fix there) -- start at 0 instead. */
		if (u->rf_hp[i] >= u->rf_rsize[i] || (u->rf_hp[i] % REF_ESIZE) != 0u) {
			g_rfhp_badseed++;
			u->rf_hp[i] = 0u;
		}
		u->rf_hp_pa[i] = tcm_io_read(e + NSS_ULG_REF_F(hp_pa));	/* HW refill HP doorbell */
		u->rf_tp_pa[i] = tcm_io_read(e + NSS_ULG_REF_F(tp_pa));	/* HW refill TP shadow (refg consumed est) */
		ul_ref_bound(u, i);
		g_rf_hp_pa[i] = u->rf_hp_pa[i];		/* the shared cursors seed from these registers */
		g_rf_tp_pa[i] = u->rf_tp_pa[i];		/* the pool fill stops at TP-1 (LMAC rdp shadow) */
		g_rfp_base[i] = u->rf_base[i];
		g_rfp_rsize[i] = u->rf_rsize[i];
		g_rfp_n = u->n_refill;
	}
	ul_refill_invalidate();				/* seed at the first recycle, from the live HW HP */
	/* ★ buf_table[cookie]: build the canonical cookie->pool-base map ONCE (global, shared by all
	 * lanes) from the driver's pristine pre-filled refill ring, so refill_recycle recycles POOL BASES
	 * (not torn/continuation word0s) -> the MAC can never RX-DMA off-base under bidir = the wedge fix.
	 * The first lane to configure builds it (CFG_FIRST_LIVE: a lower lane that parks before its
	 * uplink config leaves it to the next); the single shared PIPT D-cache makes it visible to the
	 * other worker lanes. Before the barrier nothing reads it, so a second build is harmless. */
	if (CFG_FIRST_LIVE(li)) {
		buftab_base_pa = mb_peek(buftab_base);	/* the LIVE host cookie->paddr table (0 = none) */
		/* untrusted: indexed by (pd * IDS + bid) * 4 -- the whole table in DRAM, or none */
		if (buftab_base_pa && (!dram_ok(buftab_base_pa) || (buftab_base_pa & 3u) ||
		    !dram_ok(buftab_base_pa + REFG_PDEVS * BUFTAB_IDS * 4u - 1u))) {
			buftab_base_pa = 0u;
			g_geom_refused++;
		}
	}
	u->refg_tick = 0;
	u->inj_base = mb_peek(inj_base); u->inj_capmask = mb_peek(inj_capmask); u->inj_cidx = mb_peek(inj_cidx);
	u->inj_head = 0; u->inj_hp_pa = mb_peek(inj_hp_pa);
	u->cmpl_prod_pa = mb_peek(cmpl_prod_pa); u->cmpl_cons_pa = mb_peek(cmpl_cons_pa); u->cmpl_cons = 0;
	/* ★ PER-LANE uplink egress override from the geom table (see struct lane_geom). The
	 * shared MB->inj_.v* loaded just above stays as the fallback for the single-lane
	 * uplinkarm path, which still publishes only the global fields. Read via UNCACHED
	 * moveio for the same reason load_lane_cfg does: an unaligned entry reads back STALE
	 * through the cache. */
	{
		u32 gpa;

		gpa = lane_geom_table();
		if (gpa) {
			u32 gp = gpa + li * (u32)sizeof(struct nss_lane_geom);	/* this lane's entry */
			u32 ib = tcm_io_read(gp + NSS_LG_OFF(inj_base));

			if (ib) {
				u->inj_base       = ib;
				u->inj_capmask    = tcm_io_read(gp + NSS_LG_OFF(inj_capmask));
				u->inj_cidx       = tcm_io_read(gp + NSS_LG_OFF(inj_cidx));
				u->inj_hp_pa      = tcm_io_read(gp + NSS_LG_OFF(inj_hp_pa));
				u->cmpl_prod_pa   = tcm_io_read(gp + NSS_LG_OFF(cmpl_prod_pa));
				u->cmpl_cons_pa   = tcm_io_read(gp + NSS_LG_OFF(cmpl_cons_pa));
			}
		}
	}
	ul_egress_validate(u);
	/* The EDMA's TxCmpl PROD survives a stop (only an EDMA reset clears it), as the TXDESC CONS
	 * the host seeds inj_cidx from does. A cursor from 0 read a re-arm's first drain as PROD
	 * completions of this run: it retired injects never made, recycled stale in-flight entries
	 * and left completed past inj_head, so every later inject was refused (seen on
	 * the second load after an rmmod). Every completion before the arm is the previous run's. */
	if (u->cmpl_prod_pa)
		u->cmpl_cons = tcm_io_read(u->cmpl_prod_pa) & u->inj_capmask;
	u->excepted = 0;
	if (CFG_FIRST_LIVE(li))
		exc_cursors_reset();	/* shared exc cursors: reset once, by the first lane, before any reap */
	u->desc_sz = mb_peek(up_desc_sz); u->is_qcn = mb_peek(up_is_qcn); u->completed = 0;
	if (u->desc_sz - 1u >= 0x200u) {	/* 1..0x200: frame_locate adds it to every buffer (B7); the
						 * rings that relied on it were refused in ul_reo_bound */
		u->desc_sz = 0u;
		g_geom_refused++;
	}
	u->ul_cap = mb_peek(ul_inflight_cap);	/* max EDMA injects per reap batch (0=unbounded) */
	/* Each inject's buffer identity waits in a UL_INFL_N-deep table until TxCmpl: a cap of 0
	 * (unbounded) or above the table injected past it unrecorded, one MAC RX buffer leaked per
	 * overrun. */
	if (u->ul_cap == 0u || u->ul_cap > UL_INFL_N)
		u->ul_cap = UL_INFL_N;
	DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x2Fu);	/* uplink_load_cfg RETURNING */
}

/* ★ THE REO RINGS GO TO THE LANES THAT RUN. Each live worker reaps the rings
 * i % nul == its rank among the live workers (a flow hashes to one ring, so a flow stays on one
 * worker), and every worker recycles into the shared per-pdev refill rings under nss_rf_lock. The
 * count used to be PREDICTED before config, from the leading lane-geometry entries with a TCL base,
 * but a lane still parks after that test -- a refused geometry (0xfb), an unarmed WBM ring (0xfe),
 * a bad buffer size (0xfd) -- and its share of the rings was then reaped by nobody: they filled
 * during a grant and every flow hashed to them stalled. After the barrier the set is known
 * (CFG_LIVE()). Runs on every live lane at once: uncached moveio reads and bare invalidating mailbox
 * reads, as every reap pass issues -- no locked sync. Out of line, pointer-only. */
static __attribute__((noinline)) void uplink_assign_reo(struct ulane *u)
{
	const u32 li = u->li, live = CFG_LIVE();
	u32 i, k, n, nul = 0, rank = 0, gpa, e, w5;

	for (k = 0; k < NSS_NWORKERS; k++) {
		if (!(live & (1u << k)))
			continue;
		nul++;
		if (k < li)
			rank++;
	}
	if (!nul)			/* unreachable: this lane set its own bit before the barrier */
		nul = 1u;
	u->nworkers = nul;
	gpa = mb_peek(ul_geom_pa);
	n = mb_peek(n_reo); if (n > MAX_RING) n = MAX_RING;
	u->n_reo = n;
	for (i = 0, k = 0; i < n; i++, k = (k + 1u == nul) ? 0u : k + 1u) {
		if (k != rank)			/* rank owns rings i % nul == rank (k = i % nul: no
						 * divide in a freestanding image) */
			continue;
		/* ABI v2: the REO geometry of EVERY offloaded device lives in the UL geom carve
		 * (NSS_RGN_ULGEOM_PA, staged by uplinkarm), 8 words per ring, read uncached like
		 * the lane geom. No geometry staged -> this ring stays unconfigured (rb 0). */
		if (!gpa)
			continue;
		e = gpa + NSS_ULG_REO_OFF + i * NSS_ULG_ENT_SZ;
		u->rb[i]     = tcm_io_read(e + NSS_ULG_REO_F(base));
		u->rrs[i]    = tcm_io_read(e + NSS_ULG_REO_F(rsize));		/* words, power-of-2 */
		u->rrelay[i] = tcm_io_read(e + NSS_ULG_REO_F(relay_legacy));
		u->rtp[i]    = tcm_io_read(e + NSS_ULG_REO_F(relay_hp_pa));	/* reo_tp_word derives the TP word */
		u->rhwhp[i]  = tcm_io_read(e + NSS_ULG_REO_F(hw_hp_pa));	/* dmaprod moveio */
		w5           = tcm_io_read(e + NSS_ULG_REO_F(hw_tp_pa));	/* ABI 3.4: the TP register, ours */
		lane_dbs[u->li].rhwtp[i] = (pa_wcss(w5) || pa_pcie(w5)) ? w5 : 0u;	/* else: relayed */
		w5           = tcm_io_read(e + NSS_ULG_REO_F(owner));
		u->rdev[i]   = (w5 >> NSS_ULG_W5_DEV_SH) & 3u;	/* owning handoff slot (exc entries) */
		u->rlp[i]    = (w5 >> NSS_ULG_W5_LP_SH) & 3u;	/* logical-pdev base of that device */
		u->rqcn[i]   = (w5 >> NSS_ULG_W5_QCN_SH) & 1u;	/* qcn9074 rx_desc layout */
		u->rdsz[i]   = tcm_io_read(e + NSS_ULG_REO_F(rx_desc_sz));	/* for frame_locate */
		ul_reo_bound(u, i, mb_peek(up_desc_sz));
	}
	/* ★ STALE-REPLAY seed: tp = live HW HP; also re-run at EVERY go 0->2 grant
	 * (the reap gate in the lane loop) — see ulane_seed_tp above. */
	ulane_seed_tp(u);
	DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x24u);	/* REO rings assigned + seeded */
}

/* EDMA-TX inject IN PLACE: a 32-byte pre-header in the rx_desc tail in front of the frame and a
 * 2-word edma_v1 TX descriptor pointing at it (data_off=32). The EDMA reads the WiFi buffer itself.
 * A bounce copy is not needed: the hard-locks it once avoided came from re-posting a buffer
 * to the MAC while the EDMA still read it; with the recycle pool (UL_RF_POOL) a buffer waits ~3000
 * queue entries before it is re-posted, and it is recycled only at TxCmpl (below). */
/* ★ RECYCLE AT TxCmpl. The EDMA reads the WiFi buffer itself (in
 * place, no bounce copy), so it must not go back to the MAC until
 * the transmit completed. Injects in flight are bounded by ul_cap (<= UL_INFL_N), so the buffer
 * identity of each inject is kept in a small table indexed by inj_head, and ul_drain recycles the
 * slots it retires. */
static u32 g_ul_infl_buf[LANE_COUNT][UL_INFL_N] LANE_STATE, g_ul_infl_info1[LANE_COUNT][UL_INFL_N] LANE_STATE;
static u32 g_ul_infl_pd[LANE_COUNT][UL_INFL_N] LANE_STATE;	/* ABI v2: the logical pdev of each in-flight buffer */
static u32 g_ul_infl_recycled;			/* g_ul_infl_overrun lives with the pool globals (published there) */

/* Returns 0 = no room to record this inject: the caller must NOT inject it (its buffer would
 * never be recycled) but drop it and recycle the buffer now. Unreachable with the
 * config-time ul_cap clamp; kept as the proof. */
static __attribute__((noinline)) u32 ul_infl_note(struct ulane *u)
{
	u32 ix = u->inj_head & (UL_INFL_N - 1u);

	if (u->inj_head - u->completed >= UL_INFL_N) {	/* cap misconfigured above the table */
		g_ul_infl_overrun++;
		return 0u;
	}
	g_ul_infl_buf[u->li][ix] = u->rbuf;
	g_ul_infl_info1[u->li][ix] = u->rinfo1;
	g_ul_infl_pd[u->li][ix] = u->rpd;
	return 1u;
}

/* ★ THE SHUTDOWN MANIFEST (MBF_SHUTDOWN, ABI 3.1). Under GO=0 every lane has acked, and the
 * reap pass -- the only place a buffer is recycled, reclaimed or written into a refill ring -- no
 * longer runs, so this lane's in-flight record and the refill queues name exactly the ath11k RX
 * buffers the firmware holds. Each lane writes its in-flight injects; the first live lane also the
 * extent of every refill queue (under nss_rf_lock, its owner). The lane's sequence word goes last: the host
 * reads the manifest once every lane echoed it. Uncached stores: the host reads DDR. */
static __attribute__((noinline)) void lane_shutdown(u32 li, const struct ulane *u, u32 seq)
{
	const u32 sd = NSS_RGN_SHUTDOWN_PA;
	u32 i, n = 0, pd;

	if (li >= NSS_DL_LANES_MAX)
		return;
	/* every recorded inject, whether or not the lane still reaps: ul_park_seed_dead (B37) zeroes
	 * n_reo with up to ul_cap injects recorded, and nothing drains them after that. A lane that
	 * never injected has completed == inj_head, so the loop is empty. */
	for (i = u->completed; i != u->inj_head && n < NSS_UL_INFL_N; i++) {
		u32 ix = i & (UL_INFL_N - 1u), e;

		if (!g_ul_infl_buf[li][ix])
			continue;
		e = sd + NSS_SD_F(infl[li][n]);
		tcm_io_write(e, g_ul_infl_buf[li][ix]);
		tcm_io_write(e + 4u, g_ul_infl_info1[li][ix]);
		tcm_io_write(e + 8u, g_ul_infl_pd[li][ix]);
		n++;
	}
	tcm_io_write(sd + NSS_SD_F(infl_n[li]), n);
	if (CFG_FIRST_LIVE(li)) {
		nss_rf_lock();
		/* the queues are written with cached stores (one D-cache for every worker): write every
		 * line back, or the host reads what DDR had -- and a held core's dirty lines are lost */
		for (pd = 0; pd < REFG_PDEVS; pd++)
			for (i = 0; i < UL_RF_POOL; i += 32u / 8u)
				nomap_flush(rfp_at(pd, i));
		/* the same word stored back with a completing writeback: every flush above is done */
		nomap_pub_t(rfp_at(0u, 0u), nomap_rd_peer(rfp_at(0u, 0u)));
		for (pd = 0; pd < NSS_LPDEVS; pd++) {
			tcm_io_write(sd + NSS_SD_F(rfq_hd[pd]), pd < REFG_PDEVS ? g_rf_free_hd[pd] : 0u);
			tcm_io_write(sd + NSS_SD_F(rfq_n[pd]), pd < REFG_PDEVS ? g_rf_free_n[pd] : 0u);
		}
		nss_rf_unlock();
		tcm_io_write(sd + NSS_SD_F(rfq_seq), seq);
		/* ★ THE EXCEPTION RING'S RETURNS (ABI 3.11). A replacement the host wrote into
		 * a consumed slot is the firmware's only once exc_reclaim walks past it, and the reap that
		 * runs that walk has stopped: the slots in [ret_tail, head) can hold such buffers, named
		 * nowhere above. Under load that is up to a ring's worth per stop (hundreds on a busy
		 * 6 GHz radio), each one an idr id ath11k never got back, until the ids ran out and the
		 * refill ring drained. The host reclaims them from the slots. */
		nss_exc_lock();
		tcm_io_write(sd + NSS_SD_F(exc_ret_tail), g_exc_ret_tail);
		tcm_io_write(sd + NSS_SD_F(exc_head), g_exc_head);
		nss_exc_unlock();
		tcm_io_write(sd + NSS_SD_F(exc_seq), seq);
	}
	tcm_io_write(sd + NSS_SD_F(lane_seq[li]), seq);
}

/* Recycle the injects the EDMA retired: completed index range [from, to). */
static __attribute__((noinline)) void ul_infl_recycle(struct ulane *u, u32 from, u32 to)
{
	while (from != to) {
		u32 ix = from & (UL_INFL_N - 1u), b = g_ul_infl_buf[u->li][ix];

		if (b && refill_recycle(g_ul_infl_pd[u->li][ix], b,
					g_ul_infl_info1[u->li][ix], u->rf_base, u->rf_rsize, u->rf_hp,
					u->n_refill, u->li, u->nworkers)) {
			u->recycled++;
			g_ul_infl_recycled++;
		}
		g_ul_infl_buf[u->li][ix] = 0u;
		from++;
	}
}

#if FP_L2_EG
/* Insert an 802.1Q tag (TPID 0x8100, PCP 0, the given VID) after the frame's addresses, in place:
 * the 12 address bytes move 4 bytes down (a forward copy -- the destination is below the source),
 * the tag fills bytes 12..15 of the new start. Bytes below fs are the rx_desc tail, already read. */
DLTCM static void l2_vlan_push(struct frame *f, u32 vid)
{
	xbytes_t o = xbytes(f->fs), n = xbytes(f->fs - 4u);
	u32 i;

	for (i = 0; i < 12u; i++)
		n[i] = o[i];
	n[12] = 0x81u;
	n[13] = 0x00u;
	n[14] = (vid >> 8) & 0x0fu;
	n[15] = vid & 0xffu;
	f->fs -= 4u;
	f->len += 4u;
}
#endif

/* Returns 1 = injected, 0 = refused before anything was written (in place, no room to record it). */
DLTCM static u32 egress_edma(struct ulane *u, struct frame *f)
{
	u32 fh  = u->inj_head;
	u32 i2  = (u->inj_cidx + fh) & u->inj_capmask;
	nomap_t td = nomap_off(nomap_at(u->inj_base), i2 * 8u);
	u32 pho, b, doff, dinfo;

	if (!ul_infl_note(u))		/* recycled at TxCmpl, not now */
		return 0u;
#if FP_L2_EG
	/* ★ LAYER-2 HIT: straight out the entry's port, tagged with its bridge VID
	 * first when it has one -- the 12 address bytes move 4 down and the tag goes after them,
	 * into the rx_desc tail the frame no longer needs; the pre-header follows the new start.
	 * After the in-flight note: a refusal still writes nothing. */
	if ((f->eg & FP_L2_EG) && (f->eg & FP_L2_VID_MASK))
		l2_vlan_push(f, (f->eg & FP_L2_VID_MASK) >> FP_L2_VID_SH);
#endif
	pho = f->fs - 32u;		/* the pre-header: the rx_desc tail in front of the frame */
	volatile unsigned short *ph = (volatile unsigned short *)pho;
	volatile unsigned char  *pb = (volatile unsigned char *)pho;

	for (b = 0; b < 16u; b++) ph[b] = 0;			/* zero the 32B pre-header (halfword stores) */
	doff  = dp_prehdr_dstinfo_off();
	/* FLOW mode (fast-path B): dst_info=0 -> no egress directive -> the PPE runs L3/flow
	 * lookup and HW-NATs the frame (the flow-set classify guarantees a PPE entry exists). */
	dinfo = 0u;
#if FP_L2_EG
	if (f->eg & FP_L2_EG)		/* a bridged frame: its port, or (port 0) the PPE pipeline */
		dinfo = (f->eg & FP_L2_PORT_MASK) ? dp_prehdr_dstinfo(f->eg & FP_L2_PORT_MASK) : 0u;
#endif
	pb[doff]      = dinfo & 0xffu;
	pb[doff + 1u] = (dinfo >> 8) & 0xffu;
	nomap_flush(nomap_at(pho));
	nomap_flush(nomap_at(pho + 16u));
	nomap_flush(nomap_at(pho + 31u));
#if FP_L2_EG
	if ((f->eg & FP_L2_EG) && (f->eg & FP_L2_VID_MASK)) {
		nomap_flush(nomap_at(f->fs));		/* the moved addresses and the tag */
		nomap_flush(nomap_at(f->fs + 15u));
	}
#endif
	nomap_wr(td, pho);					/* word0: buffer paddr = pre-header */
	nomap_wr(nomap_off(td, 4u), dp_txd_word1(f->len));	/* word1: preheader | data_off=32 | len */
	nomap_flush(td);					/* publish the descriptor for the EDMA */
	u->inj_head = fh + 1u;
	return 1u;
}

#include "fp_classify.inc"

/* The host's flow-set table, as its two readers take it (fp_probe's indexed loads, dl_pub_fp_hits'
 * counter rows): the size the hits are counted for, with the counter rows behind it, inside DRAM.
 * Untrusted mailbox input, decided here and nowhere else. */
static __attribute__((noinline)) int fp_table_ok(u32 fpb, u32 cap)
{
	return fpb && cap + 1u == FP_HITS_N && !(cap & (cap + 1u)) &&
	       dram_ok(fpb) && dram_ok(fpb + FP_HITS_N * 16u + FP_HITS_N * 4u - 1u);
}

/* Per worker, the {base, capmask} pair last peeked and the base the reap uses for it (0 = no
 * table). The pair is validated once when it changes, not on every pass; a pair that fails is
 * counted as a refused geometry word and the lane classifies nothing until the host restages. */
static u32 fp_vbase[NSS_NWORKERS] LANE_STATE, fp_vcap[NSS_NWORKERS] LANE_STATE, fp_vuse[NSS_NWORKERS] LANE_STATE;

static __attribute__((noinline)) void fp_table_latch(struct ulane *u)
{
	const u32 li = u->li;

	fp_vbase[li] = u->fp_base;
	fp_vcap[li] = u->fp_capmask;
	fp_vuse[li] = fp_table_ok(u->fp_base, u->fp_capmask) ? u->fp_base : 0u;
	if (u->fp_base && !fp_vuse[li])
		g_geom_refused++;
}

/* ONE interleaved uplink pass (per downlink-engine loop iteration): reap REO -> frame_locate ->
 * egress_edma (bounce -> EDMA-TX to WAN) -> recycle the WiFi buf to its pdev refill ring. Rings the
 * REO TP + refill HP + inject HP doorbells after the batch. Returns entries reaped. .tcmtext. When
 * inj_base==0 it is reap+recycle only; when n_refill==0 too it is pure reap-count. */
/* Ring the inject HP doorbell (tell the EDMA to process the posted descriptors) then
 * chase TxCmpl CONS->PROD to retire them. Callable mid-batch (when in-flight nears
 * the cap) AND at batch end. tcm_io_read/doorbell are MMIO moveios (bus cost), so this
 * is invoked only per-batch or when the in-flight bound is actually reached, never per
 * idle pass. Returns the fresh in-flight (inj_head - completed). */
DLTCM static u32 ul_drain(struct ulane *u)
{
	/* mmio_ok on every use, not just at config load: these run on EVERY drain pass, so a
	 * value that goes bad after arming (a re-armed mailbox, a torn read) would otherwise get
	 * an unbounded number of chances to take the SoC down. */
	if (u->inj_hp_pa && mmio_ok(u->inj_hp_pa)) {
		LOC_CRUMB(0x7cu);
		tcm_io_doorbell(u->inj_hp_pa, (u->inj_cidx + u->inj_head) & u->inj_capmask);
		LOC_CRUMB(0x7du);
	}
	if (u->cmpl_prod_pa && u->cmpl_cons_pa &&
	    mmio_ok(u->cmpl_prod_pa) && mmio_ok(u->cmpl_cons_pa)) {
		u32 cprod = tcm_io_read(u->cmpl_prod_pa) & u->inj_capmask;

		if (cprod != u->cmpl_cons) {
			u32 n = (cprod - u->cmpl_cons) & u->inj_capmask;
			ul_infl_recycle(u, u->completed, u->completed + n);
			u->completed += n;
			u->cmpl_cons = cprod;
			LOC_CRUMB(0x7eu);
			tcm_io_doorbell(u->cmpl_cons_pa, cprod);	/* free the TX descriptors */
			LOC_CRUMB(0x7fu);
		}
	}
	return u->inj_head - u->completed;
}

/* Under GO=0 the reap pass -- and ul_drain with it -- does not run, but the EDMA still completes
 * the injects of the grant's last passes. Retire them as they complete: the buffers go to the
 * refill QUEUE (refill_recycle enqueues; only the reap pass writes the ring, which is the host's
 * until the next grant) and the TX descriptors are freed, so a re-grant starts with a true
 * in-flight count and the buffers are not stranded until then. Not after a shutdown manifest
 * (lane_shutdown listed them as in flight: moving them would hide them from the host). No inject
 * doorbell: the last pass rang it. Rare: DDR .text. */
static __attribute__((noinline)) void ul_infl_retire(struct ulane *u)
{
	u32 cprod, n;

	if (!u->cmpl_prod_pa || !u->cmpl_cons_pa || !mmio_ok(u->cmpl_prod_pa) || !mmio_ok(u->cmpl_cons_pa))
		return;
	cprod = tcm_io_read(u->cmpl_prod_pa) & u->inj_capmask;
	if (cprod == u->cmpl_cons)
		return;
	n = (cprod - u->cmpl_cons) & u->inj_capmask;
	ul_infl_recycle(u, u->completed, u->completed + n);
	u->completed += n;
	u->cmpl_cons = cprod;
	tcm_io_doorbell(u->cmpl_cons_pa, cprod);	/* free the TX descriptors */
}

/* One exception attempt for the reaped buffer, with its counters. Returns 1 when the buffer must
 * get NO egress and NO recycle: it was excepted (ath11k owns it now), or its cookie is no longer bound
 * to it (exc_identity_ok -- the host would free the wrong skb). Returns 0 when the exception ring is
 * full, so the caller falls through as before. noinline, pointer argument, and NOT DLTCM on purpose:
 * doing the identity check at the call site added a frame slot to uplink_reap_pass (the retired frame-lint
 * 64 > 60), the function where the ubi32-gcc frame-slot bug lives; exceptions are rare, so the
 * wrapper lives in DDR .text beside exc_produce. */
static __attribute__((noinline)) int exc_take(struct ulane *u, int is_eapol, int is_seed)
{
	if (!exc_identity_ok(u->rpd, u->rinfo1, u->rbuf)) {
		u->dropped++;
		return 1;
	}
	/* rd[2] mpdu info0 (seq), rd[3] mpdu meta (peer_id), rd[4] msdu info0 (first/last/continuation),
	 * rd[7] info0 (queue): the same line the reap already invalidated, still unreleased to the MAC */
	u32 reo[4] = { dmaprod_rd(u->rseen, dmaprod_off(u->rdesc, 12u)), dmaprod_rd(u->rseen, dmaprod_off(u->rdesc, 16u)),
		       dmaprod_rd(u->rseen, dmaprod_off(u->rdesc, 8u)), u->rinfo0 };
	if (!exc_produce(u->rinfo1, u->rf.len, is_eapol, u->cur_dev, reo, u->rbuf))
		return 0;
	u->excepted++;
	refg_mark_excepted(u->rpd, u->rinfo1);	/* the host owns this cookie until a replacement returns */
	if (is_seed)
		g_fp_seeded++;
	return 1;
}

/* The RX security gate's verdict for the reaped frame. The cipher it judges "not decrypted"
 * against comes from the MPDU's first MSDU and is carried, per REO ring, to the MPDU's other
 * subframes: their own mpdu_start is stale, left from the buffer's previous frame. On an open
 * BSS every frame is "not decrypted", so a stale CCMP cipher from a protected client sharing the
 * radio's buffer pool dropped 0.02-5 % of an open-SSID client's uplink (the
 * protected SSID lost none). A forged plaintext A-MSDU to a protected peer still fails: its
 * first MSDU reads the peer's cipher. noinline, pointer argument: no frame slot in the reap. */
static __attribute__((noinline)) u32 ul_secgate(struct ulane *u)
{
	u32 m = dmaprod_warm(u->rseen, dmaprod_off(u->rdesc, A11K_REO_MSDU_INFO_OFF));
	u32 *e = &ul_renc[u->li][ul_ring_of[u->li]];
	void *d = (void *)u->rbuf;

	if ((m & A11K_REO_MSDU_FIRST) || !*e)
		*e = a11k_rx_enc(d, (int)u->is_qcn) + 1u;
	return a11k_rx_secfail(d, (int)u->is_qcn, *e - 1u);
}

/* ★ HOLD AT THE IN-FLIGHT CAP, DON'T DROP. An inject completes once the PPE takes
 * the frame, and the PPE takes it only as fast as its egress drains: whenever it holds the EDMA
 * back (its buffer flow control toward a slower egress; measured with the RTL9303 pausing the
 * PPE for a 1G host) the lane reached ul_cap within one A-MPDU and dropped every further frame
 * of the burst -- 0.1 % of a 940 Mbit/s UDP stream, TCP held to 820-870 Mbit/s with ~2 k
 * retransmits / 15 s, while the PPE, the switch and the host lost nothing. Leaving the frames
 * in the REO ring instead makes the radio's ring and refill pool the queue.
 * The pass's frame budget: never more than the in-flight room, so no pass injects past the cap
 * (a frame reaped is consumed; there is no putting it back), and 0 = hold, the REO rings keep
 * their frames this pass. Bounded: an egress that completes nothing for UL_HOLD_MPT (a dead or
 * endlessly paused port) gets the full budget back and the old drop at the cap, so it cannot
 * starve the radio's RX. Once per pass, out of line: no frame slot in the reap. */
#define UL_PASS_BUDGET	128u
#define UL_HOLD_MPT	500000u		/* 20 ms of the 25 MHz MPT */
static __attribute__((noinline)) u32 ul_budget(struct ulane *u)
{
	u32 infl, now, *t0, *c0;

	if (!u->inj_base || !u->ul_cap)
		return UL_PASS_BUDGET;
	infl = u->inj_head != u->completed ? ul_drain(u) : 0u;	/* no MMIO when none in flight */
	if (infl < u->ul_cap)
		return u->ul_cap - infl < UL_PASS_BUDGET ? u->ul_cap - infl : UL_PASS_BUDGET;
	now = nss_timer_rd(NSS_UBI_TIMER_MPTVAL);
	t0 = &ul_hold_t0[u->li];
	c0 = &ul_hold_cmpl[u->li];
	if (!*t0 || *c0 != u->completed) {	/* a new hold, or the EDMA completed since */
		*t0 = now | 1u;
		*c0 = u->completed;
		return 0u;
	}
	return (now - *t0) < UL_HOLD_MPT ? 0u : UL_PASS_BUDGET;
}

/* ★ THE FW-CONSUMED REO TP, PUBLISHED. The relay word e[3] (NSS_RELAY_PA + 4*ring,
 * "fw-consumed TP (words)" in the contract) is what the host tick validates and writes to the
 * MAC's REO TP register. Nothing wrote it, so the MAC was told 0, or HP once HP was more than
 * half a ring past 0 (the relay's ahead-clamp): "nothing consumed" or "everything consumed",
 * never the truth (confirmed by MMIO samples). With a full refill pool the MAC can hold a whole
 * reorder window and release it at once, and told the ring is empty it writes a full lap over
 * entries the fw has not reaped: frame N lost, N+2048 delivered early and again at its own slot
 * (every dirty-run distance was 2047 = DP_REO_DST_RING_SIZE-1). One uncached word per ring
 * whose cursor moved, bounded to the relay carve; the host still clamps and sanity-checks it.
 * g_reo_tp_pubd is declared with ulane_seed_tp, which also reads the word at a grant. */
static __attribute__((noinline)) void reo_tp_publish(struct ulane *u)
{
	u32 i;

	for (i = 0; i < u->n_reo; i++)
		/* nss-peek fills reo[i][3] with the handoff's e[1] = the relay HP word
		 * (NSS_RELAY_PA + HP_OFF + 4i), not the TP word the
		 * host reads (+ TP_OFF + 4i). Accept exactly that and derive the TP word;
		 * anything else and nothing is written. */
		if (u->rb[i] && u->tp[i] != g_reo_tp_pubd[i] && reo_tp_word(u, i)) {
			tcm_io_write(reo_tp_word(u, i), u->tp[i]);	/* this slot's TP word */
			/* ★ the firmware's own REO tail: the register the host handed
			 * over, written with the anchored doorbell (any consume writeback in DDR first). Not
			 * while the host holds the PCIe BAR. The word above stays: the host's handoff
			 * (resync) resumes from it. */
			if (lane_dbs[u->li].rhwtp[i] && !(pa_pcie(lane_dbs[u->li].rhwtp[i]) && lane_dbs[u->li].hold))
				tcm_io_doorbell(lane_dbs[u->li].rhwtp[i], u->tp[i]);
			g_reo_tp_pubd[i] = u->tp[i];
		}
}

/* ★ SHARED-ENGINE: same reasoning as load_lane_cfg -- `u` becomes an address expression so
 * no per-lane base lands on this function's frame (the retired frame-lint caught 88>84). */
/* P1: the reap's three words (0, 1, 7) lie inside the entry's first 32 bytes, which the entry holds */
_Static_assert(REO_ESIZE * 4u >= DMAPROD_LINE, "a REO entry is shorter than the head span dmaprod_inv_head32 covers");
DLTCM static u32 uplink_reap_pass(struct ulane *u)
{
	u32 i, k, did = 0, any_inj = 0;
	u->fp_base = 0; u->fp_capmask = 0;
	u32 capped = 0;				/* hit the in-flight cap this call (diag) */
	/* ★ PER-CALL REAP BUDGET. A fresh grant can face a full backlog on every ring; draining
	 * it in one call would hold off the nss_pass liveness publish past the host's gate, and
	 * the host would resume native reap alongside the fw. A backlog drains over successive
	 * outer passes instead. Set by
	 * ul_budget before the rings: UL_PASS_BUDGET, or less at the in-flight cap. */
	u32 budget;

	/* fast-path B gate, once per pass: classify by flow-set only when the host
	 * has armed offload (fastpath_en) AND staged a table (fp_set_base). Not
	 * staged -> u->fp_base==0 -> every non-ctrl unicast is excepted as a seed
	 * (slow-path-all, the proven connectivity baseline -- never inject an
	 * unclassifiable frame; the PPE would drop it). Latched host config ->
	 * the audited mb_peek (<=1-pass staleness is harmless). */
	if (mb_peek(fastpath_en)) {
		u->fp_salt = mb_peek_also(fp_salt, fastpath_en);		/* same line: no 2nd invalidate (P5) */
		u->fp_base = mb_peek(fp_set_base);
		u->fp_capmask = mb_peek_also(fp_set_capmask, fp_set_base);	/* same line */
		if (u->fp_base != fp_vbase[u->li] || u->fp_capmask != fp_vcap[u->li])
			fp_table_latch(u);		/* a new pair: bounded once, out of line */
		u->fp_base = fp_vuse[u->li];
	}
	/* LOCK-SITE crumb (per-lane, moveio): mark ENTRY of the UL reap so a
	 * post-crash U-Boot `md` of phase2 (0x210880+(li+2)*4) shows 0x50 = "locked IN
	 * uplink_reap_pass" vs the engine-body DL codes (0x01 loop-top / 0x07 pre-detect).
	 * Coarse (once/call + once/ring), NOT per-frame, so it adds no per-frame bus
	 * traffic that could shift the AXI-contention race. */
	DIAG_CRUMB(CRUMB_PHASE2, u->li + 2u, 0x50u);

	/* ★ ROTATE THE STARTING RING EACH PASS (ABI v2). With two devices' rings on one
	 * lane and a 128-frame budget per pass, a fixed 0..n order reaps the SoC's rings first every
	 * pass and the QCN's get the leftovers: under load on all four radios the QCN refill ring runs
	 * empty while its REO rings back up. Start one ring later each pass. */
	u->rr_start = (u->n_reo > 1u && u->rr_start + 1u < u->n_reo) ? u->rr_start + 1u : 0u;
	/* Held at the in-flight cap (ul_budget 0): the REO rings keep their frames this pass. It
	 * counts as work, so the lane polls the completions again at once instead of idling to the
	 * next tick, which would cap the egress at ul_cap frames per tick. */
	budget = ul_budget(u);
	if (!budget)
		did++;
	for (k = 0; k < u->n_reo; k++) {
		i = u->rr_start + k;
		if (i >= u->n_reo)
			i -= u->n_reo;
		u32 ne = u->rrs[i], hp;
		dmaprod_seen_t seen;

		if (!u->rb[i] || !ne) continue;
		DIAG_CRUMB(CRUMB_PHASE2, u->li + 2u, 0x51u | (i << 8));	/* reaping REO ring i */
		/* ★ The REO dest ring is DMA-DEVICE-PRODUCED (the WiFi MAC writes it), so it is a
		 * dmaprod_t: ONE moveio producer barrier per batch (dmaprod_sync of the HP shadow drains
		 * the MAC's descriptor and frame writes), then invalidate-only cached reads (dmaprod_rd).
		 * No CPU write-queue `sync` is needed for MAC-written data. */
		seen = dmaprod_sync(mmio_at(u->rhwhp[i] ? u->rhwhp[i] : u->rrelay[i]));
		hp = dmaprod_idx(seen) & (ne - 1u);
		/* ABI v2: this ring's device -- rx_desc layout for frame_locate, the logical-pdev
		 * base every per-pdev table is indexed by, and the slot stamped into exc entries */
		u->is_qcn = u->rqcn[i]; u->desc_sz = u->rdsz[i] ? u->rdsz[i] : u->desc_sz;
		u->cur_dev = u->rdev[i]; u->cur_lp = u->rlp[i];
		ul_ring_of[u->li] = i;
		rfp_backlog_note((hp - u->tp[i]) & (ne - 1u));
		if (u->tp[i] == hp) continue;
		/* ★ HARD-BOUND the reap to ONE ring pass (mirrors the DL consume guard). If the MAC
		 * ever publishes an hp not aligned to REO_ESIZE, tp steps over it and `tp != hp` never
		 * closes; the stalled outer loop would stop publishing nss_pass and the host would
		 * resume native reap concurrently. A bounded pass just ends and re-reads hp next time. */
		u32 ul_guard = ne / REO_ESIZE;			/* num_entries = max frames/ring (anti-infinite-loop) */
			while (u->tp[i] != hp && ul_guard-- && budget) {
			dmaprod_t rd = dmaprod_off(dmaprod_at(u->rb[i]), u->tp[i] * 4u);

			budget--;				/* per-call frame budget (nss_pass liveness) */

			/* P1: bytes 0..31 invalidated once per distinct line, then plain loads */
			dmaprod_inv_head32(seen, rd);
			u->rbuf   = dmaprod_warm(seen, rd);			/* rd[0] = buffer paddr low (barrier already ran) */
			u->rinfo1 = dmaprod_warm(seen, dmaprod_off(rd, 4u));	/* rd[1] = addr_hi|rbm|cookie */
			u->rinfo0 = dmaprod_warm(seen, dmaprod_off(rd, 28u));	/* rd[7] = REO dest u->rinfo0 (buffer_type|push_reason|error_code) */
			u->rdesc = rd; u->rseen = seen;			/* exc_take reads rd[2..4] (rare path) */
			u->tp[i] += REO_ESIZE; if (u->tp[i] >= ne) u->tp[i] = 0;
			u->reaped++; did++;
			/* ★ A REO dest entry is a valid FRAME BUFFER only when buffer_type == 0 (not a
			 * LINK_DESC), push_reason == ROUTING_INSTRUCTION and error_code == 0. ERROR/LINK
			 * entries (frequent on a contended air, i.e. under simultaneous TX) carry a
			 * link-descriptor address in word0; recycling it to the refill ring makes the MAC
			 * RX-DMA into a non-buffer region, which buf_is_wild cannot catch (it is in DDR). */
			if (A11K_REO_ENTRY_REJECT(u->rinfo0)) {
				u->badbuf++; continue;			/* error / link-descriptor entry: NO egress, NO recycle */
			}
			if (!u->rbuf || buf_is_wild(u->rbuf)) { u->badbuf++; continue; }	/* wild/garbage: no egress/recycle */
			u->rpd = u->cur_lp + a11k_reo_buf_pdev(u->rinfo1);	/* logical pdev (ABI v2) */
			refg_reaped(u->rpd, u->rinfo1, u->rbuf);	/* the MAC gave this buffer back: the
								 * previous enqueue is provably consumed */
			if (u->inj_base) {				/* EGRESS / EXCEPTION path (offload=Y) */
				volatile unsigned char *fb;
				int is_eapol, is_ctrl;

				frame_locate((int)u->is_qcn, u->desc_sz, u->rbuf, &u->rf);	/* 0/1 SoC-layout selector */
				fb = (volatile unsigned char *)u->rf.fs;	/* frame_locate invalidated fs..fs+48 */
				int is_seed = 0;

				is_eapol = (fb[12] == 0x88u && fb[13] == 0x8eu);	/* ethertype 0x888e */
				is_ctrl  = is_eapol || (fb[0] & 0x01u);	/* EAPOL or bcast/mcast bootstrap */
				/* fast-path B classify: a non-ctrl unicast whose 5-tuple is NOT
				 * in the host flow-set is a SEED -- its first packets must reach
				 * conntrack (via the exc ring) so nf-flowtable programs the PPE
				 * SNAT entry + the set. Injecting it instead black-holes it (the
				 * PPE drops flow-misses; to-router frames NEVER get an entry). */
				if (!is_ctrl && !(u->fp_base && (u->rf.eg = fp_lookup(fb, u->rf.len, u->fp_base, u->fp_capmask, u->fp_salt))))
					is_seed = 1;
				/* ★ NO LANE-COUNT GATE: the exc cursors are shared and TAS-locked, so every
				 * worker may except. A to-router flow is a permanent SEED; with the exception
				 * path shut it would be injected to the WAN and black-holed. */
				/* A frame the gate below does not judge (excepted to the host, or
				 * dropped for its length) still passes through it for the cipher
				 * latch: when it is an MPDU's first MSDU, the other subframes must be
				 * judged against THIS MPDU's cipher, not the one the ring's last gated
				 * MPDU left (an open client's, beside a protected BSS). Rare path. */
				if (is_ctrl || is_seed || !u->rf.len || u->rf.len > 0x600u)
					(void)ul_secgate(u);
				if ((is_ctrl || is_seed) && exc_take(u, is_eapol, is_seed))
					continue;		/* excepted (ath11k owns u->rbuf) or refused as stale:
								 * either way NO egress, NO recycle */
				if (is_seed || is_ctrl) {
					u->dropped++;	/* exc full: DROP it -- L4 (or the 802.1X / ARP
							 * retry) resends. Never inject a miss, and never a
							 * control frame: it has no flow entry, and the host
							 * bridge and firewall would not see it */
				} else if (u->rf.len && u->rf.len <= 0x600u) {
					/* ★ THE RX SECURITY GATE. An inject bypasses mac80211's checks, so the
					 * MAC's own verdict stands in for them: an FCS, decrypt or TKIP-MIC error,
					 * an incomplete descriptor, or a frame the MAC did not decrypt for a peer
					 * that has a cipher (forged plaintext with a client's source MAC) is
					 * dropped here, never onto the wire -- the same frames ath11k drops. The
					 * lines it reads were invalidated and prefetched by frame_locate. */
					u32 sec = ul_secgate(u);

					/* ★ EDMA-TX in-flight BOUND: keep (inj_head - completed) under the cap.
					 * At the cap, drain once; if the EDMA frees nothing, DROP this frame
					 * (recycled below, L4 retransmits) rather than post another descriptor. */
					if (sec) {
						u->dropped++; g_sec_drop++;	/* recycled below */
					} else if (u->ul_cap && (u->inj_head - u->completed) >= u->ul_cap &&
					    ul_drain(u) >= u->ul_cap) {
						u->dropped++; capped = 1;	/* over the credit: drop, don't inject */
					} else if (egress_edma(u, &u->rf)) {
						u->injected++; any_inj = 1;
						if (u->fp_base) g_fp_injected++;
						continue;	/* the buffer returns at TxCmpl (ul_infl_recycle) */
					} else {
						u->dropped++;	/* not recordable (B26): recycled below, now */
					}
				} else
					u->dropped++;
			}
			if (refill_recycle(u->rpd, u->rbuf, u->rinfo1, u->rf_base, u->rf_rsize, u->rf_hp, u->n_refill, u->li, u->nworkers))
				u->recycled++;				/* not injected: the WiFi u->rbuf is reusable now */
			/* the WiFi u->rbuf returns regardless. In-flight stays bounded: a pass reaps
			 * no more than the room (ul_budget), and over-credit frames are dropped above
			 * only once a hold has expired. */
		}
		/* NOTE: the REO TP relay word is written only by reo_tp_publish (UL_REO_TP_PUB),
		 * after the ring loop, bounded to the exact relay-carve address the contract names;
		 * an unbounded 4-byte write into host DDR is the exact size and shape that wrecks a
		 * live skb's shinfo. Without that build flag the host tick relays 0 / HP. */
		if (!budget)						/* per-call budget spent: end the pass so the outer
									 * loop republishes nss_pass; the remaining backlog
									 * (this ring + later rings) drains next pass */
			break;
	}
	/* ★ RECLAIM ON EVERY CALL, NOT ONLY AFTER A REAP (RX stall). Under an RX-error
	 * storm the host re-posts errored buffers into rbr and replacements into the exc ring while SW2RXDMA
	 * runs dry. Once it is empty the MAC delivers nothing, so reclaims gated on a reap never ran again and
	 * the pool stayed stranded in those rings (rbr returns unconsumed, SW2RXDMA hp==tp, fw
	 * alive). Both return 0 at once when caught up. What they hand back counts as work, so the caller does
	 * not start an idle skip while a backlog drains. */
	/* ★ Reclaim ath11k's replacement rxbufs from consumed exc slots -> refill, at ANY lane count.
	 * Without it the pool bleeds one buffer per excepted frame. Safe from any lane: the cursor is
	 * shared and the body runs under the exception TAS lock; self-gates on cons == tail. */
	did += exc_reclaim(u->li, u->nworkers, u->rf_base, u->rf_rsize, u->rf_hp, u->n_refill);
	/* ★ RX-ERROR RETURNS (rbr). ath11k re-posts every errored RX buffer here with its idr kept,
	 * instead of freeing and reallocating it, so the cookie<->buffer map cannot diverge and the
	 * host is not a second producer on the refill ring. Same lock; self-gates on head == tail. */
	did += rbr_reclaim(u->li, u->nworkers, u->rf_base, u->rf_rsize, u->rf_hp, u->n_refill);
	reo_tp_publish(u);
	/* every pass, reap or not: the MAC may have consumed since the last one, so the ring
	 * is topped up to TP-1 from the queue and the HP rung if the cursor moved */
	did += ul_refill_pool_pass();
	/* TxCmpl DRAIN (per-inject-BATCH cadence): ring the inject doorbell + chase TxCmpl
	 * CONS->PROD so the EDMA can retire descriptors (else the ring fills -> TX stalls). The
	 * mid-loop ul_drain() above already did this whenever in-flight reached the cap; this
	 * end-of-batch call covers the common under-cap case. tcm_io_* are MMIO moveios (bus
	 * cost) -> gated on any_inj, never per idle pass. */
	if (any_inj)
		ul_drain(u);
	if (capped)
		g_ul_throttled++;	/* diag: this call dropped >=1 over-credit frame (in-flight held at the cap) */
	return did;
}

/* The worker lane itself: state (lane.h), TX-completion drain (lane_wbm.c), the pass phases
 * (lane_dl.c) and the per-lane engines + dispatcher (lane_run.c). */
#include "lane_wbm.c"
#include "lane_dl.c"
#include "lane_run.c"
