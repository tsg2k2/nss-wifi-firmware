/* SPDX-License-Identifier: GPL-2.0-only */
/* lane.h -- ONE worker lane's state, as one object, plus the lane-function calling convention.
 *
 * Every worker lane owns exactly one `struct lane`: its DL control/telemetry state, its armed
 * egress config, its uplink state and its WBM in-flight table, in TCM (.tcmlane) when the
 * build places lane data there. Nothing a lane mutates lives anywhere else.
 *
 * CALLING CONVENTION. A lane function is `LANEFN <ret> f(const u32 li, ...)`: always_inline,
 * O1, first parameter the 0-based worker index. There is ONE engine (lane_run.c
 * hmt_lane_engine) and `li` is a run-time value: literal-specialized copies are not needed,
 * since the "ubi32-gcc frame-slot bug" they worked around was really the crt.S worker-stack
 * overlap (docs/worker-stack-overlap.md). Stack safety is build/stack-lint.sh (the deepest chain fits
 * the per-lane stride) plus lane_stack_ok() at engine entry (the lane runs on its own stack).
 */
#ifndef NSS_LANE_H
#define NSS_LANE_H

#define NSS_NWORKERS	((u32)LANE_COUNT - 1u)	/* HW tid1 parks; workers are tid2..LANE_COUNT */
#define PEND_N		8192u			/* in-flight table depth == max lanebuf + 1 (see nss_abi_wifi.h) */
#define WBM_ID_BUSY	0x10000u		/* bit 16 of a pend[] entry: in flight; bits 0-15 = cookie seq */

#define LANEFN static inline __attribute__((always_inline, optimize("O1")))

/* Where the per-lane state lives: TCM (gen.sh TCM_LANEDATA=1: .tcmlane, above the lane stacks, zeroed by
 * the TCM scrub) or cached DDR .bss. Only this core reads it -- no host view, no DMA, no cache op. */
#if defined(NSS_LANE_TCM) && !defined(LANE_XT_SIM)
#define LANE_STATE __attribute__((section(".tcmlane")))
#else
#define LANE_STATE
#endif

/* Downlink control + telemetry state. Names carry a dl prefix where an uplink field of the
 * same meaning exists (reaped / badbuf / rf_hp), so the two cannot be confused. */
struct lane_st {
	u32 cons;		/* RXDESC consume index (seeded from the host's CONSSEED row) */
	u32 primed;		/* first consume done: dlrfhp seeded, TCL HP adopted */
	u32 wbm_tp;		/* WBM consume index (words) */
	u32 dl_ne, rf_ne;	/* RXDESC / RXFILL depth (entries) -- this lane's own, else MB->dl_nent */
	u32 rf_bsz;		/* RXFILL buffer size (the recycle's w1) */
	u32 dlcompleted;	/* TX completions accepted from THIS lane's WBM ring */
	u32 idrec;		/* buffers returned to RXFILL since the last PROD ring */
	u32 idpool;		/* pool window: this lane's pool base -- pend[]'s key AND the POST low bound */
	u32 idnbuf;		/* pool window: buffers in the pool (0 = geometry not published) */
	u32 idsh;		/* pool window: log2(rf_bsz) */
	u32 it;			/* outer pass counter (== the F1.2 liveness word) */
	u32 ul_go_prev;		/* last observed REO ownership grant state */
	u32 goack;		/* the GO value last published in DL_PUB_GOACK (0xffffffff = none yet) */
	u32 sd_seq;		/* the MBF_SHUTDOWN sequence last answered (0 = none) */
	u32 bc3, loopk_acc;	/* bring-up breadcrumbs (first 8 passes) */
	u32 dlreaped, dlrfhp, ld, resolved, throttled, missed;
	u32 dlbadbuf, lastbad, lc, hb, baddb, lastdb;
	u32 tclfull;		/* consume stops because this lane's TCL ring was full (DL_CTR_TCLFULL) */
	u32 dlsplit;		/* frames dropped at the reap for not fitting one lane buffer (DL_CTR_SPLIT, jumbo backstop) */
	u32 dlroom;		/* a buffer's payload room (rf_bsz - dl_ph) + 1: the reap's bound on the RXDESC length */
	u32 dlmax;		/* dlroom, or 0 while the pieces of a dropped frame are still arriving (every one fails) */
	/* CoDel on the lane's RXDESC backlog (Linux codel_impl.h control law; 25 MHz core clock) */
	u32 cd_stamp;		/* next RXDESC slot to timestamp (slots before it are stamped) */
	u32 cd_sh;		/* slots per arrival stamp, log2: 0 up to CD_TS_N entries, more in a deep ring */
	u32 aql_tgt, cd_tgt;	/* (ABI 3.8) the live airtime / CoDel targets in MPT ticks, 0 = the defaults */
	u32 cap_top;		/* (ABI 3.8) the live in-flight cap ceiling, 0 = the configured cap */
	u32 sparse_tid;		/* (ABI 3.9) the TID for sparse flows' frames, 0 = off */
	u32 prio_bypass;	/* (ABI 3.9) priority frames sent past the cap and the backlog (DL_CTR_PRIOBYPASS) */
	u32 dl_prod;		/* the EDMA's RXDESC PROD, read once per pass by dl_detect: the reap bound */
	u32 cd_first_above, cd_drop_next, cd_count, cd_lastcount, cd_dropping, cd_rec, cd_drops;
	u32 cap_live;		/* in-flight cap in force: the configured cap, or the AQL-style one below it */
	u32 rf_free;		/* RXFILL slots known free (EDMA CONS at the last read), counted down per post */
	u32 stash_n;		/* returned buffers waiting for an RXFILL slot (pool > ring) */
	/* PERF METER (DL_CTR_IDLET/WAITT/NOWT): ticks suspended in dl_idle_pass, the suspend's start,
	 * the mptval of the last publish (dl_perf_pub, >= every DL_PERF_PUB_TICKS on every path);
	 * ticks of the passes that moved nothing while work was pending, this pass's start, and
	 * whether the pass that just ended was one */
	u32 idlet, perf_t0, perf_pub;
	u32 waitt, pass_t0, pass_wait;
	u32 ulwork;		/* this pass's uplink reap found work: pass again at once */
	u32 blocked;		/* this pass's consume stopped at the in-flight cap or a full TCL ring */
	u32 db_rung;		/* a relayed lane published this pass: dl_host_flush rings the host once */
};

#define VC_SETS		32u		/* vdev cache: 32 sets x 2 ways (vc_mru is one bit per set) */

/* Armed egress config, filled once by load_lane_cfg (engines.c). */
struct lane_cfg {
	struct tcl_ring tr;			/* this lane's TCL ring */
	u32 peer_tbl, vdev_tbl, dl_ph, cap;
	u32 pool_lo, pool_hi;			/* host-published DL frame-pool window for buf_oob */
	u32 host_relayed;			/* the host writes this lane's TCL head or WBM tail: ring it when they move */
	u32 wbm_base, wbm_hp_pa, wbm_tp_pa, wbm_rsize, wbm_es, wbm_esmask, wbm_desc;
	u32 rx_nent, rf_nent;			/* this lane's OWN RXDESC/RXFILL depth (0 = MB->dl_nent) */
	u32 pool_base, pool_nbuf;		/* this lane's OWN frame pool (0 = dl_pool_lo) */
	u32 li;					/* the lane index, stored so load_lane_cfg needs no parameter */
	u32 rd_pa;				/* this lane's RXDESC ring, as the EDMA has it (dl_config): its
						 * DDR block or its IMEM carve -- every ring access goes here */
	u32 rf_pa;				/* its RXFILL ring, likewise (EDMA_REG_RXFILL_BA) */
	u32 g[12], gp, geom_pa;			/* geom-entry scratch (address-forming: never on a frame) */
	u32 unstaged;				/* 1: the host armed fewer lanes than LANE_COUNT: park quietly;
						 * 2: the geometry was staged but REFUSED: park with
						 * code 0xfb. Either way the config gate is released first. */
	/* PER-FRAME VDEV (dl_vc_*): this lane's device's PEER/TDEV tables, their last seen
	 * generations, whether the lane's radio has >1 AP, the check cadence, and a 2-way cache of
	 * VC_SETS sets {dst MAC lo4, hi2 | valid<<31, TCL info0 (word 3), info3 (word 6);
	 * info0 0 = the lane's own}, entry = set * 2 + way; vc_mru bit s = way 1 of set s was used last */
	u32 lpeer, lvdev, vc_gp, vc_gv, vc_multi, vc_tick, vc_fills, vc_lastw3, vc_lastmac;
	u32 vc_mru;
	u32 vc[2u * VC_SETS][4];
};

/* Uplink (WiFi -> WAN) state. Almost entirely DMA-visible addresses. */
struct ulane {
	u32 n_reo, n_refill;
	u32 rb[MAX_RING], rrs[MAX_RING], rhwhp[MAX_RING], rrelay[MAX_RING], rtp[MAX_RING], tp[MAX_RING];
	u32 rf_base[MAX_RING], rf_rsize[MAX_RING], rf_hp[MAX_RING], rf_hp_pa[MAX_RING], rf_tp_pa[MAX_RING];
	/* ABI v2: per REO ring, the device it belongs to -- handoff slot, logical-pdev base
	 * (slot*2), rx_desc layout and size -- and the current ring's values while it is being reaped */
	u32 rdev[MAX_RING], rlp[MAX_RING], rqcn[MAX_RING], rdsz[MAX_RING];
	u32 cur_dev, cur_lp;
	u32 rr_start;					/* the ring the next reap pass starts at (per-pass rotation) */
	u32 inj_base, inj_capmask, inj_cidx, inj_head, inj_hp_pa;
	u32 cmpl_prod_pa, cmpl_cons_pa, cmpl_cons, refg_tick, ul_cap;
	u32 li, nworkers;
	u32 desc_sz, is_qcn;
	u32 reaped, badbuf, injected, dropped, recycled, completed, excepted;
	struct frame rf;					/* per-frame locate result */
	u32 fp_base, fp_capmask, fp_salt;			/* host flow-set table for the seed classify */
	u32 rbuf, rinfo0, rinfo1, rpd;				/* the reaped descriptor's words */
	dmaprod_t rdesc; dmaprod_seen_t rseen;			/* ...and the descriptor itself, for exc_take */
};

struct lane {
	struct lane_st  st;
	struct lane_cfg cfg;
	struct ulane    ul;
	u32 cd_ts[CD_TS_N];	/* arrival stamp per RXDESC slot group (25 MHz ticks): slot >> st.cd_sh */
} __attribute__((aligned(32)));

static struct lane lanes[NSS_NWORKERS] LANE_STATE;

/* ★ A LANE'S TABLES AS DEEP AS ITS POOL (ABI 3.5): 8192 buffers need 112 KB per lane,
 * more than the whole image may take, so they live in the region's NSS_RGN_LANEXT carve (zeroed
 * by the image's NSS_RSC_INIT before the release; only this lane touches its stride):
 *   pend[]   the in-flight table, keyed by buffer index: WBM_ID_BUSY | seq, 0 = free
 *   stash[]  free buffer indices the RXFILL ring cannot hold yet (LIFO)
 *   bl[]     the backlog: frames taken off the RXDESC ring while the lane waits on its radio,
 *            oldest at lane_bl.hd -- {buffer index | length << 16, arrival stamp} */
struct lane_xt {
	u32 pend[PEND_N];
	u16 stash[PEND_N];
	u32 bl[PEND_N][2];
};
#ifdef LANE_XT_SIM		/* the host tests: an array of their own */
static struct lane_xt lane_xt_sim[NSS_NWORKERS];
#define LANE_XT(li)	(&lane_xt_sim[li])
#else
#define LANE_XT(li)	((struct lane_xt *)(NSS_RGN_LANEXT_PA + (li) * NSS_LANEXT_STRIDE))
#endif
#ifdef MBOX_ABI_CHECK
_Static_assert(sizeof(struct lane_xt) <= NSS_LANEXT_STRIDE, "a lane's tables overrun its NSS_RGN_LANEXT stride");
#endif

/* The backlog's state (dl_absorb / dl_bl_egress), outside struct lane so no lane's hot fields move
 * (the retired frame-lint): the oldest entry, how many, the most it may hold (0 = no backlog: the pool is too
 * shallow to leave the fill ring stocked), the frames it took (DL_CTR_BLIN), and whether the fill
 * ring's flow control holds the PPE for this lane (lane geom NSS_LG_RX_FILL_FC, load_lane_cfg). */
struct lane_bl {
	u32 hd, n, max;
	u32 absorbed;
	u32 fc;
};
static struct lane_bl lane_bls[NSS_NWORKERS] LANE_STATE;

/* Who writes each lane's radio pointers (ABI 3.4), outside struct lane so no lane's hot
 * fields move. Set at config (load_lane_cfg, uplink cfg); hold and tcl_mine each pass. */
struct lane_db {
	u32 fw_tcl, fw_wbm;		/* the firmware writes the TCL head / WBM tail register itself */
	u32 tcl_pcie, wbm_pcie;		/* ... and it is a PCIe BAR register (MBF_PCIE_HOLD stops it) */
	u32 hold;			/* MBF_PCIE_HOLD as this pass read it: no PCIe register write */
	u32 tcl_mine;			/* this pass rings the TCL head itself (fw_tcl, not held) */
	u32 gone;			/* MBF_LANE_GONE: the lane's radio is gone -- drain and drop */
	u32 gone_drops;			/* frames dropped for it */
	u32 rhwtp[MAX_RING];		/* per REO ring this lane reaps: its TP register, ours (0 = relayed) */
};
static struct lane_db lane_dbs[NSS_NWORKERS] LANE_STATE;

/* ul_secgate's state, outside struct lane so no lane's hot fields move (the retired frame-lint): per worker,
 * the REO ring being reaped and, per ring, the cipher of the MPDU in progress + 1 (0 = none) */
static u32 ul_ring_of[NSS_NWORKERS] LANE_STATE;
static u32 ul_renc[NSS_NWORKERS][MAX_RING] LANE_STATE;
/* ul_budget's hold state, likewise: per worker, when the current hold at the in-flight cap began
 * (MPTVAL | 1; 0 = none yet) and the completion count it began at */
static u32 ul_hold_t0[NSS_NWORKERS] LANE_STATE, ul_hold_cmpl[NSS_NWORKERS] LANE_STATE;
/* the airtime queue limit's sample (dl_aql_*), likewise: per worker, the egress count the sample
 * waits for, when it was taken (MPTVAL | 1; 0 = none open), and the last sojourn measured */
static u32 aql_seq[NSS_NWORKERS] LANE_STATE, aql_t0[NSS_NWORKERS] LANE_STATE, aql_soj[NSS_NWORKERS] LANE_STATE;
/* and the control interval: its start (MPTVAL | 1), the least sojourn seen in it, and whether the
 * lane was blocked on its radio at any sample in it */
static u32 aql_win0[NSS_NWORKERS] LANE_STATE, aql_min[NSS_NWORKERS] LANE_STATE, aql_blk[NSS_NWORKERS] LANE_STATE;
/* the clients the lane served in the interval: a 32-bit set of hashed destination MACs (dl_aql_peer) */
static u32 aql_peers[NSS_NWORKERS] LANE_STATE;

/* ---- per-lane fixed addresses: pure functions of li; immediates when li is a literal ---- */
#define LANE_RING_PA(li)	((u32)(NSS_RXDESC_DDR_BASE + ((li) + 1u) * NSS_RXDESC_DDR_STRIDE))
#define LANE_CTR_PA(li)		LANE_RING_PA(li)			/* the per-lane N2H counter block */
#define LANE_RFB_PA(li)		(LANE_RING_PA(li) + DL_RXFILL_OFF)	/* this lane's RXFILL ring */
#define LANE_RINGID(li)		(4u + (li))				/* EDMA RXDESC ring id */
#define LANE_CONS_DB_PA(li)	(NSS_SRNG_MMIO_BASE + NSS_RXDESC_DB_OFF + LANE_RINGID(li) * NSS_SRNG_RING_STRIDE + NSS_SRNG_CONS_OFF)
#define LANE_PROD_DB_PA(li)	(NSS_SRNG_MMIO_BASE + NSS_RXDESC_DB_OFF + LANE_RINGID(li) * NSS_SRNG_RING_STRIDE + NSS_SRNG_PROD_OFF)
#define LANE_RF_HP_DB_PA(li)	(NSS_SRNG_MMIO_BASE + NSS_RXFILL_DB_OFF + (li) * NSS_SRNG_RING_STRIDE + NSS_SRNG_PROD_OFF)
#define LANE_RF_CONS_PA(li)	(NSS_SRNG_MMIO_BASE + NSS_RXFILL_DB_OFF + (li) * NSS_SRNG_RING_STRIDE + NSS_SRNG_CONS_OFF)
/* the EDMA's base register of the lane's RXDESC ring (EDMA_REG_RXDESC_BA: the ring's block + 0), and
 * the IMEM carve the host may place the ring in (nss-wifi dl_imem): 8 KB per lane, one stride each */
#define LANE_RXDESC_BA_PA(li)	(LANE_PROD_DB_PA(li) - NSS_SRNG_PROD_OFF)
#define LANE_RING_IMEM_PA(li)	((u32)(NSS_IMEM_PA_BASE + (li) * NSS_IMEM_RING_STRIDE))
#define LANE_RF_BA_PA(li)	(LANE_RF_HP_DB_PA(li) - NSS_SRNG_PROD_OFF)	/* EDMA_REG_RXFILL_BA */
#define LANE_RF_IMEM_PA(li)	(LANE_RING_IMEM_PA(li) + NSS_IMEM_RXFILL_OFF)
/* the deep IMEM carve (ABI 3.7, NSS_CAP_DEEP_RINGS): 64 KB per lane, rings up to NSS_DL_NENT_MAX_DEEP */
#define LANE_RING_IMEM_DEEP_PA(li)	((u32)(NSS_IMEM_PA_BASE + (li) * NSS_IMEM_DEEP_STRIDE))
#define LANE_RF_IMEM_DEEP_PA(li)	(LANE_RING_IMEM_DEEP_PA(li) + NSS_IMEM_DEEP_RXFILL_OFF)

/* Publish one per-lane N2H counter row (uncached moveio: lands for every worker, no cache op). */
LANEFN void lane_ctr_pub(const u32 li, u32 off, u32 v)
{
	tcm_io_write(LANE_CTR_PA(li) + off, v);
}

/* Lane-level diagnostics shared by the WBM drain and the DL consume. */
static volatile u32 g_wbm_ok, g_wbm_err, g_wbm_laststat,
		    g_wbm_alien, g_wbm_lastalien,
		    g_wbm_alien_lane, g_wbm_alien_seq, g_wbm_alien_slot, g_wbm_alien_addr,
		    g_wbm_lastalien0,
		    g_wild_post;	/* addresses REFUSED at the RXFILL post: outside this lane's pool */

#ifdef MBOX_ABI_CHECK
_Static_assert(PEND_N == NSS_PEND_N, "in-flight table depth drifted from host");
_Static_assert(NSS_RXDESC_DDR_BASE == NSS_DL_RING_BASE &&
	       NSS_RXDESC_DDR_STRIDE == NSS_DL_RING_STRIDE,
	       "DL ring carve base/stride drifted from host");
#endif

#endif /* NSS_LANE_H */
