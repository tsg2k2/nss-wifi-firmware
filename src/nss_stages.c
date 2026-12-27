// SPDX-License-Identifier: GPL-2.0-only
/* nss_stages.c — TU FRAGMENT, #included by nss_lib.c (same translation unit,
 * shares the static DLTCM helpers, no extern surface). Per-frame datapath stages: lift/record/egress/resolve/strip/reap_snoop/txcmpl/cfg. */

/* SINGLE-ROLE reduction (wifi-rxtx8): only the TX/downlink egress helpers survive --
 * the TCL egress codec + dst-MAC->vdev resolve that hmt_tcm_reap_full composes via the
 * PL_TX_* seam. The entire uplink RX path (frame_locate/extract/egress_edma/reap_ring/
 * txcmpl_reap/refill+exc+rbr reclaim/fast-path-B classify) and the single-thread dl/rx
 * loops were removed with the go-dispatch main. */

/* ===== UPLINK (WiFi->WAN) per-frame stages ===== */

/* frame handle: where the decap'd 802.3 frame sits inside a reaped WiFi RX buffer. */
/* eg: fp_lookup's verdict for an injected frame -- 1 = a routed flow (into the PPE), or a
 * layer-2 hit's egress word (FP_L2_EG | port | vid << FP_L2_VID_SH). */
struct frame { u32 buf, fs, len, foff, decap, eg; };

/* Locate the decap'd 802.3 frame in a reaped WiFi RX buffer via ath11k's OWN hal_rx_desc
 * accessors (no hardcoded offsets). is_qcn selects ipq8074 vs qcn9074 field layout; desc_sz is
 * the hal_rx_desc size (from the handoff). f->fs = frame start (buf + desc_sz + l3_pad), 2-aligned. */
DLTCM static void frame_locate(int is_qcn, u32 desc_sz, u32 buf_lo, struct frame *f)
{
	void *desc = (void *)buf_lo;
	u32 mso = a11k_rx_msdu_start_off(is_qcn);
	u32 msdulen, l3pad, decap;

	/* ★ MEMORY-LEVEL PARALLELISM. The profiler (per-lane TCM tick tables) showed the
	 * uplink's per-frame cost dominated by SERIALIZED DDR misses: three rx_desc field loads here,
	 * then the frame-head lines in fp_lookup, then the in-place pre-header stores in egress_edma
	 * (write-allocate misses). Drop every line this frame will touch FIRST -- the three rx_desc
	 * lines, the pre-header line (fs - 32 for l3pad < 32) and the 96-byte window after the
	 * descriptor that holds the head for any l3pad < 48 -- then PREFETCH them all (non-blocking)
	 * so the misses overlap. Coherence is unchanged: the MAC's writes completed before it published
	 * the REO entry, the ring barrier (dmaprod_sync) already ran, and a prefetch after the
	 * invalidate fetches the same DDR truth the load's own miss would. The head lines are then NOT
	 * invalidated again (that would throw the prefetch away) unless l3pad pushes the head past the
	 * window, where the old per-line invalidates run. Silicon: uplink ~100 -> ~86 busy ticks/frame. */
	u32 hw = buf_lo + desc_sz;

	xline_inv(buf_lo + a11k_rx_l3pad_off(is_qcn));
	xline_inv(buf_lo + mso);
	xline_inv(buf_lo + mso + 16u);
	/* the RX security verdict a11k_rx_secfail reads before an inject: attention info1..2
	 * (12-byte TLV, may straddle a line) and the mpdu_start cipher word */
	xline_inv(buf_lo + a11k_rx_attn_off(is_qcn) + 4u);
	xline_inv(buf_lo + a11k_rx_attn_off(is_qcn) + 8u);
	xline_inv(buf_lo + a11k_rx_enc_off(is_qcn));
	xline_inv(hw - 32u);
	xline_inv(hw); xline_inv(hw + 32u); xline_inv(hw + 64u);
	xline_prefetch(buf_lo + a11k_rx_l3pad_off(is_qcn));
	xline_prefetch(buf_lo + mso);
	xline_prefetch(buf_lo + mso + 16u);
	xline_prefetch(buf_lo + a11k_rx_attn_off(is_qcn) + 4u);
	xline_prefetch(buf_lo + a11k_rx_attn_off(is_qcn) + 8u);
	xline_prefetch(buf_lo + a11k_rx_enc_off(is_qcn));
	xline_prefetch(hw - 32u);
	xline_prefetch(hw); xline_prefetch(hw + 32u); xline_prefetch(hw + 64u);
	msdulen = a11k_rx_msdu_len(desc, is_qcn);
	l3pad   = a11k_rx_l3pad(desc, is_qcn);
	decap   = a11k_rx_decap(desc, is_qcn);
	f->buf  = buf_lo;
	f->foff = desc_sz + l3pad;
	f->fs   = buf_lo + f->foff;
	f->len  = msdulen;
	f->decap = decap;
	f->eg = 0u;
	if (l3pad >= 48u) {		/* head beyond the prefetched window: the old invalidates */
		xline_inv(f->fs); xline_inv(f->fs + 16u); xline_inv(f->fs + 32u);
	}
}


/* Recycle a reaped WiFi RX buffer to its source pdev's SW2RXDMA refill ring so the MAC
 * can DMA the next frame into it. pd = pdev id (from the reaped cookie). Advances the
 * per-pdev refill HP (rf_hp[pd]) by one 2-word {buf_lo, info1} entry, wrap at rf_rsize.
 * NOT DLTCM: called per-frame but the git build kept it in .text (inlines into the reap
 * loop otherwise blow the .tcmtext budget). Returns 1 on recycle, 0 if no such refill ring. */
/* ===== refill DOUBLE-ENQUEUE gate (refg) — ported from git a4a27d1 (300M wild-DMA fix), core only.
 * A buf_id re-posted to the refill ring while its previous enqueue is still OUTSTANDING (the MAC has
 * not consumed it) makes the MAC DMA a buffer the NSS still owns -> wild-DMA panic. Stamp each
 * enqueue with a monotonic count; admit only when the prior stamp is provably consumed (refill TP
 * advanced past it). refg_update refreshes the consumed estimate from the live refill TP shadow. ===== */
#define REFG_PDEVS	NSS_LPDEVS		/* ABI v2: logical pdevs (slot*2 + mac), see nss_mbox.h */
/* REFG_IDS must span the FULL refill idr range (== the buf_table's, ath11k allocs
 * buf_id up to 3*DP_RXDMA_BUF_RING_SIZE = 12288); a smaller table made refg_admit
 * BYPASS the dup-gate for the high ~2/3 of cookies -> an un-guarded double-enqueue
 * there re-posts a still-outstanding buffer = the very wild-DMA this gate exists to
 * stop. The stamp is u16 (not u32) so 16384 ids fit the SAME 64KB .bss a u32[8192]
 * used (a u32[16384] overflows .bss into .map); the enqueue-vs-consume comparison is
 * modular in u16, valid because the outstanding window (<= refill ring ~2048) is far
 * below 2^15. Compile-asserted against the host idr max below. */
#define REFG_IDS	16384u
/* ★ ONE FLAG PER COOKIE: is this buffer enqueued in the refill ring and not yet back from the MAC?
 * Asked this way the question is exact. A watermark derived from the ring's posted-but-unconsumed
 * depth is not: a healthy refill ring runs near-full, so such a watermark lags by about the whole
 * pool and every recently posted cookie looks outstanding. */
/* ABI v2: the claim and admit-seq tables live in the fw-private REFG carve (NSS_RGN_REFG_PA), not
 * .bss -- four logical pdevs do not fit the image window. Same cached plain access as .bss; the
 * loader zeroes the carve at insmod (nss_wipe_stale_config), so they start clear like .bss did. */
#define refg_out ((u8 (*)[REFG_IDS])(NSS_RGN_REFG_PA + NSS_REFG_OUT_OFF))	/* 1 = enqueued, not yet observed coming back */
#ifdef MBOX_ABI_CHECK
_Static_assert(REFG_IDS > NSS_REFILL_BUFID_MAX,
	       "REFG_IDS too small: a refill buf_id can exceed the dup-gate table -> unguarded "
	       "double-enqueue -> wild DMA (same class as the buf_table sizing).");
#endif

/* ===== buf_table[cookie] — canonical cookie->pool-base map =====
 * The reaper derives the buffer address from buf_table[cookie], not from the reaped REO word0.
 * Under contended air (same-radio TX+RX) the MAC can emit torn/continuation word0s that pass the
 * info0/buf_is_wild/addr-hi/refg checks yet point off the buffer base; recycling such an address
 * to SW2RXDMA makes the MAC RX-DMA off-base, a silent SoC-wide wild DMA. Keying the recycle on
 * the cookie bounds every recycle to the pre-allocated pool. Same [pd][id] shape as refg_mark. */
#define BUFTAB_IDS	16384u			/* LIVE host-table span: the FULL refill idr range (ath11k allocs
						 * buf_id up to bufs_max*3+1 = 3*DP_RXDMA_BUF_RING_SIZE = 12288). */
#ifdef MBOX_ABI_CHECK
_Static_assert(BUFTAB_IDS == NSS_BUFTAB_IDS && REFG_PDEVS == NSS_BUFTAB_PDEVS,
	       "buf_table geometry drifted from host NSS_BUFTAB_*");
#endif
/* refill_recycle gates the buftab read on (bid < BUFTAB_IDS) and refg_admit on
 * (bid < REFG_IDS) for the SAME reaped bid; a divergence would leave a band of high
 * cookies dup-gated but un-canonicalized (or vice-versa). Keep the two spans equal. */
_Static_assert(REFG_IDS == BUFTAB_IDS,
	       "refg dup-gate span != buf_table span: high cookies handled inconsistently");
static u32 buftab_base_pa;			/* MBF_BUFTAB_BASE: phys of the host's LIVE u32[REFG_PDEVS][BUFTAB_IDS]
						 * cookie->paddr table (host = single writer). 0 => use buf_pa[] .bss. */
static u32 buftab_corrected;			/* N2H diag: # recycles where reaped word0 != buf_table[cookie] */
/* ★ WHO GETS REFUSED. A 3-radio arm can refuse ~30 recycles a minute whose address
 * disagrees with the host's table, nearly all on the rbr (host RX-error return) path, and each
 * refusal strands a buffer. The count alone cannot say which radio, which path or what the table
 * held instead, so every refusal also lands in a small ring in the scratch carve (read with
 * nss_peek dumppa=0x4077f500): magic, total, per-logical-pdev counts,
 * then the last 8 as {path<<28 | pd<<24 | bid, posted word0, table word (verified: uncached on
 * disagreement), running count of stale-line rescues}. Rare by
 * construction, so the uncached stores cost nothing on the hot path. */
#define CORR_RES	0x2f500u
#define CORR_MAGIC	0xc0a2e1d0u
#define CORR_RING	8u
#define CORR_HDR	7u			/* magic, total, pd0..pd3, stale-line rescues */
_Static_assert(CORR_RES >= 0x2f400u + 0x100u && CORR_RES + 4u * (CORR_HDR + 4u * CORR_RING) <= NSS_RGN_SCRATCH_SZ,
	       "refusal log overlaps the RFGEN block or leaves the scratch carve");
static u32 g_corr_pd[4];

/* ★ THE TABLE READ, VERIFIED. The cached read (nomap_rd = invalidate, then load) returned a
 * STALE line on silicon: the refusal log showed exception-return refusals whose uncached re-read of the
 * very same word held the address being posted -- the host had stamped it, the invalidate did not take
 * (the vendor-documented sync/write-queue hazard of this D-cache). The uncached value was the answer.
 *
 * ★ UNCACHED FIRST, ONLY. The verified form still paid a locked sync + flush per
 * recycled UL frame (nomap_rd) before trusting the moveio anyway -- the >=3-thread sync hazard at frame
 * rate. The table is host-written only (single writer; the fw never stores to it, so no line of it is
 * ever dirty here), exactly the shape of the exc/rbr slot reads (also uncached): ONE moveio
 * read of DDR truth, no cache op, no line to be stale. g_buftab_rescued stays in the refusal log's
 * header (always 0 now: there is no cached read left to rescue). */
static u32 g_buftab_rescued;			/* N2H diag: disagreements the uncached re-read resolved (stale line) */

static __attribute__((noinline)) u32 buftab_read(u32 pd, u32 bid, u32 want)
{
	(void)want;
	return nomap_rd_io(nomap_at(buftab_base_pa + (pd * BUFTAB_IDS + bid) * 4u));
}

static void corr_log(u32 path, u32 pd, u32 bid, u32 posted, u32 canon, u32 io)
{	/* io = g_buftab_rescued at the time of the refusal */
	u32 k = buftab_corrected & (CORR_RING - 1u);	/* buftab_corrected already counts this one */
	u32 e = CORR_RES + 4u * (CORR_HDR + 4u * k);

	if (pd < 4u)
		g_corr_pd[pd]++;
#ifndef MBOX_ABI_CHECK		/* host tests: the scratch carve (region.h) exists only in fw builds */
	(void)e; (void)path; (void)bid; (void)posted; (void)canon; (void)io;
#else
	nomap_wr(scratch_at(e),      ((path & 0xfu) << 28) | ((pd & 0xfu) << 24) | (bid & 0xffffffu));
	nomap_wr(scratch_at(e + 4u), posted);
	nomap_wr(scratch_at(e + 8u), canon);
	nomap_wr(scratch_at(e + 12u), io);
	nomap_wr(scratch_at(CORR_RES), CORR_MAGIC);
	nomap_wr(scratch_at(CORR_RES + 4u), buftab_corrected);
	nomap_wr(scratch_at(CORR_RES + 8u), g_corr_pd[0]);
	nomap_wr(scratch_at(CORR_RES + 12u), g_corr_pd[1]);
	nomap_wr(scratch_at(CORR_RES + 16u), g_corr_pd[2]);
	nomap_wr(scratch_at(CORR_RES + 20u), g_corr_pd[3]);
#endif
}
static u32 buftab_miss;				/* N2H diag: # recycles that fell back to the UNVALIDATED reaped word0 */
static u32 buftab_skip;				/* N2H diag: # recycles where pd/bid was outside the table */
/* ★ DL frame-pool window, published by the lane config. The DL pool is CONTIGUOUS, so every
 * address the fw hands the hardware on this side is bounds-checkable -- both the RXFILL post
 * (RXFILL_POST_CK) and the TCL transmit address below. The UL refill buffers cannot be checked
 * this way: they are individually dev_alloc_skb'd and scattered, so only buf_table membership
 * can validate them. lo == hi (or hi == 0) disables the test. */
u32 g_wild_store;				/* region.h: fw DDR stores refused for landing outside nss_region */
static u32 g_bad_addrhi;			/* N2H diag: refill descriptors refused for a non-zero addr_hi */
static u32 g_host_owned;			/* N2H diag: recycles REFUSED because the host owns that buffer now */
static u32 g_hown_bid;			/* N2H diag: (pd<<16)|bid + 1 of the FIRST such refusal, latched */
static u32 g_hown_pa;			/* N2H diag: the word0 that first refusal would have posted */
static u32 g_exc_badcap;				/* N2H diag: exception writes refused for an invalid mailbox capmask */
static u32 g_wild_tcl;				/* N2H diag: TCL transmit addresses OUTSIDE that window */
static u32 g_refg_dup;				/* N2H diag: recycles rejected by refg_admit (dup-gate) */
static u32 g_refill_nopd;			/* N2H diag: recycles skipped (bad pd / no rf_base) */
u32 g_tcl_w1, g_tcl_w4;				/* N2H diag: the TCL descriptor as BUILT (before the ring copy) */
/* ★ fast-path classify tallies. Counted in .bss and published on the telemetry cadence, NOT
 * touched per frame: they live on mbox line 0x360 with four HOST-written fields, so a cached
 * store there would write the host's values back from our cache (build/line-lint.sh), and a
 * read-modify-write of a host-visible field per frame is a cache-line fetch per frame on a
 * line the host also writes. Every other counter in the datapath already works this way. */
static u32 g_fp_injected, g_fp_seeded;
static u32 g_sec_drop;				/* N2H: injects refused by the RX security verdict (a11k_rx_secfail) */
u32 g_ul_throttled;				/* N2H diag: reap_pass calls that hit the UL inject cap */
u32 g_ul_db_rung;				/* N2H diag: # refill-HP doorbells actually rung (batch cadence proof) */

/* ★ EARLY-RETURN DETECTOR (count-only). exc_ret_note_outstanding only sees a double post
 * SPREAD (a replacement landing on a cookie whose older buffer the MAC still holds); it cannot see where
 * the double post STARTED. This can. The refill ring is FIFO and REO reordering only ever DELAYS a frame,
 * so a buffer posted N admits ago cannot legitimately come back until the MAC has consumed the ~ring
 * occupancy of buffers ahead of it -- a reap of an id far younger than that is the OLDER copy of a buffer
 * posted twice. Each admit stores the per-pdev admit count (u16) and the path that posted it (the claim
 * byte itself: 1 egress recycle, 2 exception return, 3 rbr return). Age buckets are published rather
 * than one threshold, because a pool that has drained shrinks every age and must not read as a
 * double post. Changes no behaviour. */
#define REFG_PATH_EGRESS	1u
#define REFG_PATH_EXC		2u
#define REFG_PATH_RBR		3u
#define REFG_WITH_HOST		4u	/* excepted to the host, not posted: a reap of it is a duplicate exception */
#define refg_seq ((u16 (*)[REFG_IDS])(NSS_RGN_REFG_PA + NSS_REFG_SEQ_OFF))	/* per-pdev admit count at this id's last admit (mod 2^16) */
static u32 g_refg_posts[REFG_PDEVS];		/* per-pdev admits so far */
static u32 g_early16, g_early128, g_early1024;	/* N2H diag: REO reaps of a claimed id < N admits after its admit */
static u32 g_early_bid;				/* N2H diag: first <16 reap: ((path << 28) | (pd << 16) | bid) + 1 */
static u32 g_early_pa, g_early_age;		/* N2H diag: its reaped buffer and age */
static u32 g_reap_unclaimed;			/* N2H diag: REO reaps of an id with no claim */
static u32 g_rbr_early128;			/* N2H diag: rbr returns < 128 admits after the id's admit */
static u32 g_exc_ret_out_by[4];			/* N2H diag: excretout split by the path that posted the outstanding buffer */
/* ★ DUPLICATE EXCEPTION. Outstanding replacements posted by the exception return itself, at a
 * backlogged host drain, with excstale 0, fit the firmware
 * excepting ONE cookie twice for the same buffer while the first exception is still queued (the
 * identity check passes both). The host takes #1, re-binds the lowest free id -- the same cookie --
 * to a fresh replacement, then takes #2 BY COOKIE and removes that replacement; the firmware later
 * posts the replacement the host already took (the double post refill_recycle refuses), and a take that finds nothing is
 * `EXC take_rxbuf MISS`. exc_take marks the claim REFG_WITH_HOST; a reap that finds the mark is the
 * duplicate, counted and released (refusing it instead was measured and was not the fix). */
static u32 g_exc_dup;				/* N2H diag: REO reaps of a cookie still with the host */
static u32 g_exc_dup_bid, g_exc_dup_pa;		/* N2H diag: first one ((pd << 16 | bid) + 1, reaped buffer) */
static u32 g_exc_dup_refused;			/* N2H diag: second exceptions of a cookie already the host's */

/* ★ POST GENERATION. The firmware re-posts a buffer under the SAME cookie, so a REO
 * completion cannot say WHICH post of that buffer the MAC filled. A design that posts a fresh pool
 * buffer each time and reuses an address only after its frame is fully consumed never needs to
 * ask. The HTT setup disables the refill ring's loop count, so the MAC itself cannot tell a slot
 * left over from an earlier lap either.
 * Here each admit bumps a 4-bit generation kept in the top of refg_seq and stamps it into cookie
 * bits 17:14 (ath11k 9999 narrows the host's buf_id to 13:0). A reap whose generation is not the
 * one last posted for that buffer is a completion of an EARLIER post (a double use of the
 * buffer). Generations run 1..15 so 0 always means a HOST post (refg_seq outlives a
 * grant; the host posts natively between grants) and is never judged. Count only, on purpose: measurement put stale
 * completions at 1.07 % of reaps on 2w (0.034 % on 1w) against ~0.03 % duplicated frames at the
 * WAN -- most stale fills land in a buffer idle in the ring and carry the ONLY copy of a frame, so
 * dropping them would lose real traffic. Age keeps the low 12 bits. */
#define RFGEN_SEQ_MASK	0xfffu
#define RFGEN_SH	12u
#define RFGEN_RES	0x2f400u		/* scratch results block (clear of PGUARD's 0x2f000..0x2f150) */
#define RFGEN_MAGIC	0x6e9e0a11u
enum {
	RGR_MAGIC, RGR_CHECKED, RGR_STALE, RGR_STALE_CLAIMED, RGR_STALE_UNCLAIMED,
	RGR_D1, RGR_D2, RGR_D3P,		/* generations behind: 1, 2, >= 3 */
	RGR_SEED, RGR_REPEAT,			/* grant seeds: host-word << 16 | from-HP (reo_tp_publish build);
						 * current-generation reaps of an unclaimed id */
	RGR_FIRST, RGR_FIRST_PA, RGR_FIRST_AGE,	/* first stale: (seen<<28)|(exp<<24)|(pd<<16)|bid, pa, age */
	RGR_LAST, RGR_LAST_PA,
	RGR_HOSTGEN,				/* reaps carrying generation 0 (host-posted), not checked */
	RGR_N
};
_Static_assert(RFGEN_RES + 4u * RGR_N <= NSS_RGN_SCRATCH_SZ, "RFGEN results do not fit the scratch carve");
static u32 g_rg[RGR_N];
static u32 g_rfgen_admit;			/* the generation refg_admit just assigned (0 = untracked id) */

static void rg_publish(void)
{
	u32 i;

	g_rg[RGR_MAGIC] = RFGEN_MAGIC;
	for (i = 0; i < RGR_N; i++)
		nomap_wr(scratch_at(RFGEN_RES + 4u * i), g_rg[i]);
}

/* The MAC (or the host, via the exc/rbr return rings) has handed this buffer BACK -- the fw
 * holds it again, so its previous enqueue is provably consumed and the claim is released.
 * Calling this at every point a buffer re-enters the fw's hands is what makes the claim below
 * exact instead of an estimate. */
static void refg_returned(u32 pd, u32 info1)
{
	u32 bid = a11k_reo_buf_id(info1);

	if (pd < REFG_PDEVS && bid < REFG_IDS)
		refg_out[pd][bid] = 0u;
}

/* 1 = admit (and CLAIM the buffer); 0 = DUPLICATE -- already enqueued with no intervening
 * return, so re-posting it would hand the MAC a buffer the fw still owns. That is the 300M
 * wild-DMA this gate exists for; with the host no longer producing into the ring (ath11k patch
 * 992), two fw paths recycling one cookie is the only way it can still happen. */
static __attribute__((noinline)) u32 refg_admit(u32 pd, u32 info1, u32 li_path)
{
	u32 bid, path;

	g_rfgen_admit = 0u;			/* an untracked id is posted as generation 0 */
	if (pd >= REFG_PDEVS)
		return 1;				/* untracked pdev: legacy admit */
	bid = a11k_reo_buf_id(info1);
	if (bid >= REFG_IDS)
		return 1;				/* past the full idr range -> unreachable */
	if (refg_out[pd][bid])
		return 0;				/* still outstanding -> DUP */
	path = (li_path >> 8) & 3u;		/* 0 from the reap loop's plain lane index = egress */
	refg_out[pd][bid] = (u8)(path ? path : REFG_PATH_EGRESS);
	g_rfgen_admit = ((refg_seq[pd][bid] >> RFGEN_SH) % 15u) + 1u;	/* 1..15: 0 = a host post */
	refg_seq[pd][bid] = (u16)((g_rfgen_admit << RFGEN_SH) | (++g_refg_posts[pd] & RFGEN_SEQ_MASK));
	return 1;
}

/* ★ REPLACEMENT UNDER A STILL-OUTSTANDING COOKIE (count-only). An exception return
 * brings a NEW replacement buffer under a freshly allocated idr id. Its duplicate-post claim should
 * already be clear: the id's previous buffer came back through the MAC (the reap loop clears the
 * claim) before the host could free and re-use the id. If the claim is still SET, the host re-used
 * an id whose previous buffer the firmware still counts as posted to the MAC -- two live buffers
 * under one cookie, the stale-descriptor origin of the refused-recycle and double-post cases
 * (2560-byte exception replacements). Count and latch the first; exc_reclaim then clears the claim
 * and recycles as before. Not applied to rbr_reclaim, whose claims are legitimately still set. */
static u32 g_exc_ret_out;		/* N2H diag: replacements returned under a still-outstanding cookie */
static u32 g_exc_ret_out_bid;		/* N2H diag: (pd << 16 | bid) + 1 of the first (0 = never) */
static u32 g_exc_ret_out_pa;		/* N2H diag: that replacement's paddr */

static __attribute__((noinline)) void exc_ret_note_outstanding(u32 pd, u32 info1, u32 pa)
{
	u32 bid = a11k_reo_buf_id(info1);

	if (pd >= REFG_PDEVS || bid >= REFG_IDS || !refg_out[pd][bid] || refg_out[pd][bid] == REFG_WITH_HOST)
		return;				/* the host re-using an id it holds as an exception is normal */
	g_exc_ret_out++;
	g_exc_ret_out_by[refg_out[pd][bid] & 3u]++;
	if (!g_exc_ret_out_bid) {
		g_exc_ret_out_bid = ((pd << 16) | bid) + 1u;
		g_exc_ret_out_pa = pa;
	}
}

/* The age of a claim, in admits on its pdev since the id was posted (mod 2^16). */
static u32 refg_age(u32 pd, u32 bid)
{
	return (g_refg_posts[pd] - refg_seq[pd][bid]) & RFGEN_SEQ_MASK;
}

/* REO reap: the MAC handed this buffer back. Release the claim as refg_returned does, but first
 * classify the return: no claim at all, or a claim far too young to have been consumed. noinline and
 * pointer-free so the reap loop's frame does not grow (the retired frame-lint). */
/* Classify one REO completion against its buffer's last post. path != WITH_HOST. */
/* Returns 1 when the completion is STALE and the id is claimed under a newer post: the caller
 * must keep the claim, so the recycle of this buffer is refused by refg_admit (dup gate) and the
 * id does not end up in the pool twice (one id circulating twice measured ~90 stale per 5 M). */
static __attribute__((noinline)) int rfgen_check(u32 pd, u32 bid, u32 info1, u32 rbuf, u32 path)
{
	u32 exp = refg_seq[pd][bid] >> RFGEN_SH, seen = a11k_reo_buf_gen(info1), d;

	if (!seen) {				/* posted by the HOST (before a grant, or natively between
						 * grants): refg_seq is never reset, so it proves nothing */
		g_rg[RGR_HOSTGEN]++;
		return 0;
	}
	g_rg[RGR_CHECKED]++;
	if (seen == exp) {
		if (!path)
			g_rg[RGR_REPEAT]++;
		if (!(g_rg[RGR_CHECKED] & 0xfffu))
			rg_publish();
		return 0;
	}
	d = (exp + 15u - seen) % 15u;		/* generations run 1..15; exp 0 = never fw-posted */
	g_rg[RGR_STALE]++;
	g_rg[path ? RGR_STALE_CLAIMED : RGR_STALE_UNCLAIMED]++;
	g_rg[d == 1u ? RGR_D1 : d == 2u ? RGR_D2 : RGR_D3P]++;
	g_rg[RGR_LAST] = (seen << 28) | (exp << 24) | (pd << 16) | bid;
	g_rg[RGR_LAST_PA] = rbuf;
	if (!g_rg[RGR_FIRST]) {
		g_rg[RGR_FIRST] = g_rg[RGR_LAST];
		g_rg[RGR_FIRST_PA] = rbuf;
		g_rg[RGR_FIRST_AGE] = refg_age(pd, bid);
	}
	rg_publish();
	return path ? 1 : 0;
}

static __attribute__((noinline)) void refg_reaped(u32 pd, u32 info1, u32 rbuf)
{
	u32 bid = a11k_reo_buf_id(info1), path, age;

	if (pd >= REFG_PDEVS || bid >= REFG_IDS)
		return;
	path = refg_out[pd][bid];
	if (path != REFG_WITH_HOST && rfgen_check(pd, bid, info1, rbuf, path))
		return;			/* stale completion of an id claimed under a newer post: keep the
					 * claim; the frame still egresses, the recycle is refused (dup gate) */
	if (!path) {
		g_reap_unclaimed++;
		return;
	}
	if (path == REFG_WITH_HOST) {
		g_exc_dup++;
		if (!g_exc_dup_bid) {
			g_exc_dup_bid = ((pd << 16) | bid) + 1u;
			g_exc_dup_pa = rbuf;
		}
		refg_out[pd][bid] = 0u;		/* count only: release exactly as before (refusing was
						 * measured and was not the fix) */
		return;
	}
	age = refg_age(pd, bid);
	if (age < 1024u) {
		g_early1024++;
		if (age < 128u) {
			g_early128++;
			if (age < 16u) {
				g_early16++;
				if (!g_early_bid) {
					g_early_bid = ((path << 28) | (pd << 16) | bid) + 1u;
					g_early_pa = rbuf;
					g_early_age = age;
				}
			}
		}
	}
	refg_out[pd][bid] = 0u;
}

/* rbr return: the same release, with the early bucket that tells a host re-post of a buffer the
 * firmware already put back from a legitimate error release. */
static __attribute__((noinline)) void refg_rbr_returned(u32 pd, u32 info1)
{
	u32 bid = a11k_reo_buf_id(info1);

	if (pd >= REFG_PDEVS || bid >= REFG_IDS)
		return;
	if (refg_out[pd][bid] && refg_out[pd][bid] != REFG_WITH_HOST && refg_age(pd, bid) < 128u)
		g_rbr_early128++;
	refg_out[pd][bid] = 0u;
}

/* exc_take: this buffer is now the host's. Mark its cookie so a second reap of it is recognised as a
 * duplicate exception. Cleared when a replacement returns under this id (exc_reclaim's refg_returned). */
static __attribute__((noinline)) void refg_mark_excepted(u32 pd, u32 info1)
{
	u32 bid = a11k_reo_buf_id(info1);

	if (pd < REFG_PDEVS && bid < REFG_IDS)
		refg_out[pd][bid] = (u8)REFG_WITH_HOST;
}

/* ===== SHARED REFILL CURSOR (multi-worker) =====
 * The SW2RXDMA refill ring of a pdev has ONE hardware HP, and under offload the firmware is
 * its sole producer. With several uplink workers the producer is several threads, so the
 * software cursor is one shared word per pdev and the whole enqueue -- dup gate, bounds,
 * the two descriptor words, the cursor advance -- runs under nss_rf_lock. The HP doorbell
 * is rung under the same lock, from the cursor, so it can never move backwards.
 *
 * Seeding: the cursor is valid only while g_rf_live. It is cleared at config and whenever a
 * lane observes the grant being revoked (the host owns the HP again and the native driver
 * advances it); the first recycle after that re-seeds every cursor from the LIVE hardware
 * HP under the lock. Nothing else may seed, and in particular the grant edge does not: two
 * workers observe it at different times, and a re-seed by the second would discard the
 * first worker's not-yet-doorbelled entries (a silent pool leak).
 *
 * Retired by this: the per-lane interleaved slots + tid0 publishing min(per-lane fill
 * counts). That scheme starved the pool whenever one lane reaped less than another (REO
 * rings partition by flow hash, so that is the normal case). */
static volatile u32 g_rf_cur[MAX_RING];		/* per-pdev refill cursor, WORD offset (nss_rf_lock) */
static volatile u32 g_rf_live;			/* cursors seeded for the current grant (nss_rf_lock) */
/* Under nss_rf_lock: the radios are granted (ul_refill_grant). The refill rings are the host's
 * otherwise, after a stop or a radio's teardown: a recycle then neither re-seeds the cursor from
 * the radio's HP register nor lets the pool pass write and ring it. A radio crash under the
 * offload retired the last grant's injects after the revoke, the recycle re-seeded, and the pool
 * pass wrote buffers into the refill ring ath11k was re-initialising: the recovered radio
 * received almost nothing until a reboot, with or without the offload. */
static u32 g_ul_granted;
static u32 g_rf_hp_pa[MAX_RING];		/* HW refill HP register paddrs (config; every lane writes the same) */
static u32 g_rf_seeds;				/* diag: (re)seeds of the shared cursors */
static volatile u32 g_rfhp_badseed;		/* refill-ring head seeds refused: out of range or misaligned */
/* ★ A SEED THAT NEVER SUCCEEDS STOPS THE UPLINK, LOUDLY. A refused seed drops the
 * recycle it was for; while every seed is refused, every reaped buffer is dropped and the pool
 * drains with nothing but g_rfhp_badseed to show for it. After RF_SEED_DEAD_N refusals in a row
 * the lanes park their uplink (n_reo = 0, dl_ul_pass) and DL_CTR_RFHPSEED carries bit 31. */
#define RF_SEED_DEAD_N	64u
static u32 g_rf_seed_run;			/* consecutive refused seeds (nss_rf_lock) */
static volatile u32 g_rf_seed_dead;		/* set once, never cleared: the uplink is parked */
#define RF_SEED_DEAD_FLAG	(g_rf_seed_dead ? 0x80000000u : 0u)

/* ===== FREE POOL + FILL TO TP-1 =====
 * Every post allocates from a free pool, the loop writes entries until next == TP-1, and a
 * reaped buffer rejoins the pool. Before this the pool was the ring itself
 * (4095 buffers, re-posted as reaped), so every buffer out in the pipeline -- REO backlog,
 * bounce, exception and rbr rings, the LMAC -- was a slot the MAC would read next holding LAST
 * lap's entry, and the MAC (LOOP_CNT_DIS) cannot tell. RFGEN measured the
 * result: 1.07 % of reaps at two workers are fills from a previous-lap slot.
 * Here a recycle QUEUES the buffer; each pass writes from the queue until the ring is full to
 * TP-1 or the queue is empty, and the host hands the firmware extra buffers through the rbr
 * ring at grant (ath11k_nss_spare_bufs), so the ring stays full while reaped buffers are away.
 * TP is the LMAC's own rdp shadow, read with an uncached moveio exactly like the REO HP shadow
 * (up_dmaprod); the "frozen 0" that sent the TP through a host relay was a CACHED read. */
/* The queue lives in the fw-private scratch carve, not .bss: the image's DDR window ends at
 * +0x20000 (.map) and has ~5 KB left. UBI-only data, both workers under nss_rf_lock, one
 * shared D-cache: plain cached stores and loads (nomap_wr / nomap_rd_peer), no flushes. */
/* ABI v2: the queues live in the REFG carve (NSS_REFG_POOL_OFF), one per logical pdev */
#define UL_RF_POOL	3072u		/* recycle-queue entries per logical pdev (a power of two is not
					 * needed; <= 4096, the REFG carve) */
_Static_assert(UL_RF_POOL == NSS_REFG_POOL_N, "the refill queue depth is the contract's (the shutdown manifest)");
_Static_assert(NSS_REFG_POOL_OFF + REFG_PDEVS * UL_RF_POOL * 8u <= NSS_RGN_REFG_SZ,
	       "UL_RF_POOL queues overrun the REFG carve (pool <= 4096)");
static inline nomap_t rfp_at(u32 pd, u32 i) { return nomap_at(NSS_RGN_REFG_PA + NSS_REFG_POOL_OFF + (pd * UL_RF_POOL + i) * 8u); }
static u32 g_rf_free_hd[REFG_PDEVS], g_rf_free_n[REFG_PDEVS];	/* oldest entry, count (nss_rf_lock) */
static u32 g_rf_tp_pa[MAX_RING];		/* LMAC TP shadow paddrs (config) */
static u32 g_rfp_base[MAX_RING], g_rfp_rsize[MAX_RING], g_rfp_n;	/* ring geometry (config), so the
									 * per-pass call takes no arguments
									 * (the retired frame-lint: uplink_reap_pass) */
static u32 g_rf_last_rung[MAX_RING];		/* cursor value last doorbelled (nss_rf_lock) */
static u32 g_rfp_written;			/* entries written into the ring from the queue */
static u32 g_rfp_full;				/* fills stopped at TP-1 with the queue non-empty */
static u32 g_rfp_tpbad;				/* passes that skipped the fill: TP out of range */
static u32 g_rfp_overflow;			/* queue full: entry written straight into the ring */
static u32 g_rfp_hiwater;			/* deepest queue seen (pdev 0) */
static u32 g_ul_infl_overrun;			/* in-place injects past the in-flight table (ul_infl_note) */
static u32 g_rfp_lasttp[MAX_RING];		/* per-pdev: the LMAC TP the last fill read */
static u32 g_rfp_fullpd[MAX_RING];		/* per-pdev: fills stopped at TP-1 */
static u32 g_rfp_pubtick;			/* POOLV publish cadence (racy by design: diagnostic) */
/* ★ PER-RADIO POOL VIEW. A 4x4 6 GHz client can drain the QCN's refill ring to empty (device
 * HP == TP) while its REO rings, the rbr ring and the exc ring are all idle, and the only other pool
 * readout (wpc/wtrap) covers pdev 0. Every 1024 pool passes this writes, per logical pdev 0..3, the queue
 * depth, the refill cursor, the TP the last fill read and the ring size (scratch + 0x2f600, dumppa
 * 0x4077f600). */
#define POOLV_RES	0x2f600u
#define POOLV_MAGIC	0x9001f00du
_Static_assert(POOLV_RES >= 0x2f500u + 0x100u && POOLV_RES + 4u * (2u + 4u * 5u) <= NSS_RGN_SCRATCH_SZ,
	       "pool view overlaps the refusal log or leaves the scratch carve");
static u32 g_rfp_blmax;				/* deepest REO backlog seen at a pass start (entries, any ring) */
static u32 g_rfp_bl1k;				/* pass starts with a ring backlog >= 1024 entries */
/* noinline + one argument so the reap loop's frame does not grow (the retired frame-lint). Words in, entries out. */
static __attribute__((noinline)) void rfp_backlog_note(u32 words)
{
	u32 e = words / REO_ESIZE;

	if (e > g_rfp_blmax)
		g_rfp_blmax = e;
	if (e >= 1024u)
		g_rfp_bl1k++;
}

static void ul_refill_invalidate(void)
{
	LOC_CRUMB(0x6cu);		/* waiting for the lock */
	nss_rf_lock();
	LOC_CRUMB(0x6du);
	g_rf_live = 0;
	g_ul_granted = 0;		/* revoked: the host owns the refill rings until the next grant */
	nss_rf_unlock(); LOC_CRUMB(0x6eu);
}

/* A fresh grant: the refill rings are the firmware's again (cursors seed lazily, rf_seed_all). */
static void ul_refill_grant(void)
{
	nss_rf_lock();
	g_ul_granted = 1;
	nss_rf_unlock();
}

/* Under nss_rf_lock. Seed every configured cursor from the live HW HP register; refuse the
 * whole set (stay not-live, the caller drops its recycle) if any register reads garbage --
 * a misaligned or out-of-range cursor is a wild write into whatever follows the ring. */
static int rf_seed_all(const u32 *rf_rsize, u32 n_refill)
{
	u32 i;

	for (i = 0; i < n_refill && i < MAX_RING; i++) {
		u32 hp;

		if (!g_rf_hp_pa[i] || !rf_rsize[i]) {
			g_rf_cur[i] = 0u;		/* unconfigured (or the host test): ring from 0 */
			continue;
		}
		hp = nomap_rd_io(nomap_at(g_rf_hp_pa[i]));	/* uncached: the host moves this word between grants */
		if (hp >= rf_rsize[i] || (hp % REF_ESIZE) != 0u) {
			g_rfhp_badseed++;
			if (++g_rf_seed_run >= RF_SEED_DEAD_N)
				g_rf_seed_dead = 1u;
			return 0;
		}
		g_rf_cur[i] = hp;
	}
	g_rf_seed_run = 0u;
	g_rf_live = 1;
	g_rf_seeds++;
	return 1;
}

/* Under nss_rf_lock: the two descriptor words at the shared cursor, then the advance. The
 * caller has bounded the cursor. Shared by the direct enqueue and the pool fill. */
static void rf_write_entry(u32 pd, u32 buf_lo, u32 info1, u32 *rf_base, u32 *rf_rsize, u32 li)
{
	nomap_t fe;
	u32 cur = g_rf_cur[pd], next;

	(void)li;
	fe = nomap_at(rf_base[pd] + cur * 4u);
	next = cur + REF_ESIZE;
	if (next >= rf_rsize[pd])
		next = 0;
	nomap_wr(fe, buf_lo);
	nomap_wr(nomap_off(fe, 4u), info1);
	nomap_flush(fe);
	g_rf_cur[pd] = next;
}

/* The multi-worker enqueue. Same checks, same words and same wrap as the single-worker
 * block in refill_recycle, on the shared cursor, under the lock. */
static int refill_recycle_locked(u32 pd, u32 buf_lo, u32 info1, u32 *rf_base,
				 u32 *rf_rsize, u32 n_refill, u32 li)
{
	u32 cur;
	int r = 0;

	LOC_CRUMB(0x6fu);		/* waiting for the lock */
	nss_rf_lock();
	LOC_CRUMB(0x70u);
	/* Not granted: the ring is the host's, and nothing here touches it or its cursor's
	 * register. The buffer still joins the queue (the last grant's injects complete under
	 * GO=0, ul_infl_retire); rf_pool_fill writes it out after the next grant. Dropping it
	 * here lost up to a lane's in-flight count of RX buffers at every revoke. */
	if (!g_rf_live && g_ul_granted && !rf_seed_all(rf_rsize, n_refill))
		goto out;			/* granted, but the cursors do not seed: drop the recycle */
	if (!refg_admit(pd, info1, li)) {	/* DUP: drop, do NOT re-enqueue (would wild the MAC) */
		g_refg_dup++;
		goto out;
	}
	if (info1 & A11K_BUF_ADDR_HI_MASK) {
		g_bad_addrhi++;
		goto out;
	}
	cur = g_rf_cur[pd];
	if (cur >= rf_rsize[pd]) {
		g_wild_store++;
		g_rf_cur[pd] = 0u;		/* resync rather than wedge the recycle */
		goto out;
	}
	if (pd < REFG_PDEVS && g_rf_free_n[pd] < UL_RF_POOL) {
		u32 ix = g_rf_free_hd[pd] + g_rf_free_n[pd];
		nomap_t e;

		if (ix >= UL_RF_POOL)
			ix -= UL_RF_POOL;
		e = rfp_at(pd, ix);
		info1 = a11k_reo_set_gen(info1, g_rfgen_admit);	/* the generation of THIS admit, stamped
								 * now: the write comes later, after other admits */
		nomap_wr(e, buf_lo);
		nomap_wr(nomap_off(e, 4u), info1);
		g_rf_free_n[pd]++;
		if (pd == 0u && g_rf_free_n[0] > g_rfp_hiwater)
			g_rfp_hiwater = g_rf_free_n[0];
		r = 1;
		goto out;			/* written into the ring by rf_pool_fill, up to TP-1 */
	}
	/* Queue full (cannot happen while spares <= UL_RF_POOL: queued <= spares) or a pdev
	 * without a queue. NEVER the direct write here: with more buffers than ring entries
	 * an unchecked enqueue overwrites an unconsumed slot. Park the buffer (a bounded,
	 * counted leak) instead. */
	g_rfp_overflow++;
	goto out;
out:
	nss_rf_unlock(); LOC_CRUMB(0x71u);
	return r;
}

/* Under nss_rf_lock. Write queued buffers until the ring is full to TP-1 or
 * the queue is empty. A TP outside the ring means the MAC's position is unknown: write nothing
 * this pass (the queue keeps the buffers; the counter names it). */
static __attribute__((noinline)) u32 rf_pool_fill(u32 pd)
{
	u32 n = 0, tp, rsize = g_rfp_rsize[pd];

	if (pd >= REFG_PDEVS || !g_rf_free_n[pd] || !rsize || !g_rf_tp_pa[pd])
		return 0;
	tp = tcm_io_read(g_rf_tp_pa[pd]);		/* the LMAC's rdp shadow, uncached */
	g_rfp_lasttp[pd] = tp;
	if (tp >= rsize || (tp % REF_ESIZE) != 0u) {
		g_rfp_tpbad++;
		return 0;
	}
	while (g_rf_free_n[pd]) {
		u32 cur = g_rf_cur[pd], next = cur + REF_ESIZE;
		nomap_t e;

		if (next >= rsize)
			next = 0;
		if (next == tp) {			/* full to TP-1 */
			g_rfp_full++;
			g_rfp_fullpd[pd]++;
			break;
		}
		if (cur >= rsize) {
			g_wild_store++;
			g_rf_cur[pd] = 0u;
			break;
		}
		e = rfp_at(pd, g_rf_free_hd[pd]);
		rf_write_entry(pd, nomap_rd_peer(e), nomap_rd_peer(nomap_off(e, 4u)),
			       g_rfp_base, g_rfp_rsize, 0u);
		if (++g_rf_free_hd[pd] >= UL_RF_POOL)
			g_rf_free_hd[pd] = 0u;
		g_rf_free_n[pd]--;
		n++;
	}
	g_rfp_written += n;
	return n;
}

/* Every pass, from every worker: fill each pdev's ring from its queue and ring the HP when the
 * cursor moved (also for entries the overflow path wrote directly). The four wpc/wtrap words are
 * free in a production blob (the wctx sampler that owns them is DIAG-only) and carry the readout:
 * dumppa 0x40210200, words 4..7. */
static __attribute__((noinline)) u32 ul_refill_pool_pass(void)
{
	u32 i, n = 0, pub;

	LOC_CRUMB(0x69u);		/* waiting for the lock */
	nss_rf_lock();
	LOC_CRUMB(0x6au);
	if (g_rf_live && g_ul_granted)
		for (i = 0; i < g_rfp_n && i < MAX_RING; i++) {
			n += rf_pool_fill(i);
			if (g_rf_hp_pa[i] && g_rf_cur[i] != g_rf_last_rung[i]) {
				LOC_CRUMB(0x75u);
				tcm_io_doorbell(g_rf_hp_pa[i], g_rf_cur[i]);
				LOC_CRUMB(0x76u);
				g_rf_last_rung[i] = g_rf_cur[i];
				g_ul_db_rung++;
			}
		}
	pub = (++g_rfp_pubtick & 0x3ffu) == 0u;	/* the forensic cadence: 1 in 1024 calls, all lanes */
#ifdef MBOX_ABI_CHECK
	if (pub) {
		for (i = 0; i < 4u && i < MAX_RING; i++) {
			u32 o = POOLV_RES + 8u + i * 20u;

			nomap_wr(scratch_at(o),       i < REFG_PDEVS ? g_rf_free_n[i] : 0u);
			nomap_wr(scratch_at(o + 4u),  g_rf_cur[i]);
			nomap_wr(scratch_at(o + 8u),  g_rfp_lasttp[i]);
			nomap_wr(scratch_at(o + 12u), g_rfp_rsize[i]);
			nomap_wr(scratch_at(o + 16u), g_rfp_fullpd[i]);
		}
		nomap_wr(scratch_at(POOLV_RES + 4u), g_rfp_pubtick);
		nomap_wr(scratch_at(POOLV_RES), POOLV_MAGIC);
	}
#endif
	nss_rf_unlock(); LOC_CRUMB(0x6bu);
	/* Mailbox line 0x200 is shared with tid0's heartbeat/total/done, so every writer of it
	 * publishes by moveio (never a cached store + line writeback, which would carry a stale copy
	 * of the other thread's words). Four moveio writes once per 1024 calls (the POOLV cadence
	 * above): a readout, not a live signal. */
	if (pub) {
		mb_pub_io_a(wpc,   0, g_rfp_written);
		mb_pub_io_a(wpc,   1, g_rf_free_n[0] | (g_rfp_hiwater << 16));
		mb_pub_io_a(wtrap, 0, (g_rfp_blmax & 0xffffu) | (g_rfp_bl1k << 16));	/* was: fills stopped at TP-1 */
		mb_pub_io_a(wtrap, 1, (g_rfp_tpbad & 0xffu) | ((g_ul_infl_overrun & 0xffu) << 8) | (g_rfp_overflow << 16));
	}
	return n;
}

/* the refill cursor as the host tests read it, whichever shape is built */
#define UL_RF_CURSOR(rf_hp, pd)	(g_rf_cur[pd])

/* li = this lane's 0-based index (high byte = refg path). Every worker recycles into the same
 * per-pdev rings, so the cursor is g_rf_cur[pd], advanced and doorbelled only under nss_rf_lock;
 * rf_hp and nw are not consulted (kept in the signature for the callers). See
 * refill_recycle_locked below. */
static int refill_recycle(u32 pd, u32 buf_lo, u32 info1, u32 *rf_base,
			  u32 *rf_rsize, u32 *rf_hp, u32 n_refill, u32 li, u32 nw)
{
	if (pd < n_refill && rf_base[pd]) {

		/* ★ WILD-DMA GUARD: force BUFFER_ADDR_INFO1_ADDR (bits[7:0] = buffer paddr-HIGH) to 0. IPQ8074 DDR is
		 * <4GB so a real buffer's addr-high is ALWAYS 0; if the reaped REO word1 (info1) is torn/stale under
		 * bidir pressure and carries a garbage addr-high, reusing it verbatim makes the recycled refill buffer
		 * address >4GB -> OUT of DDR -> the MAC RX-DMAs to bad phys -> silent AXI bus lock. buf_is_wild only
		 * validated word0, never this high byte. Keep RET_BUF_MGR[10:8] + SW_COOKIE[31:11]. */
		info1 &= 0xFFFFFF00u;


		/* ★ buf_table[cookie]: recycle the buffer paddr ath11k has mapped for this cookie, NOT the
		 * reaped word0. A torn word0 then can never send the MAC RX-DMA off-base, and the recycle
		 * tracks the host's LIVE cookie->paddr binding instead of a stale arm-time address that
		 * may name freed DDR. */
		/* ⛔ A lookup MISS falls through to the reaped word0 on purpose. Refusing the recycle
		 * instead was TRIED and is not the fix: it froze recyc at 3784, starved the pool
		 * (11 -> 4.85 Mbit/s) and the host panicked identically -- which is also the proof
		 * that the recycled ADDRESS is not the corruption source. */
		{
			u32 bid = a11k_reo_buf_id(info1);

			if (pd < REFG_PDEVS && bid < BUFTAB_IDS) {
				u32 canon = 0u;

				if (buftab_base_pa)		/* LIVE host table: verified read of the current binding */
					canon = buftab_read(pd, bid, buf_lo);
				/* ★ SPLIT THE TWO CASES. A live hit that disagrees means the host re-bound this
				 * cookie since the MAC filled it. A live entry of 0 means the host cleared it at
				 * its own idr_remove while the fw still held the cookie; an arm-time snapshot
				 * would then name whatever buffer held that id at arm time, possibly freed and
				 * reused memory. They are counted apart.
				 * ★ DO NOT GUESS: the arm-time snapshot is an identity guess and must not name a
				 * buffer handed to the MAC. The reaped word0 is the address the hardware names
				 * for this frame, so a miss uses it. */
				if (canon == BUFTAB_HOST_OWNED) {
					/* ★ THE HOST HAS TAKEN THIS BUFFER BACK (buftab_clr stamps this at every
					 * host idr_remove). Recycling it would let the MAC DMA into a live skb and
					 * corrupt its skb_shared_info. Refuse: losing one buffer is a bounded leak,
					 * writing it is silent kernel memory corruption. */
					g_host_owned++;
					if (!g_hown_bid) {	/* latch the FIRST one; later events must not overwrite it */
						g_hown_bid = ((pd << 16) | bid) + 1u;
						g_hown_pa = buf_lo;
					}
					return 0;
				}
				if (canon) {
					if (canon != buf_lo) {
						buftab_corrected++;	/* count the disagreement; we REFUSE it below */
						/* the same word again, UNCACHED: equal to buf_lo = the cached read was
						 * a stale line (coherency), equal to canon = the table itself is stale */
						corr_log(li >> 8, pd, bid, buf_lo, canon, g_buftab_rescued);
						/* ★★ REFUSING IT IS THE FIX. A disagreement means the HOST re-bound this
						 * cookie, and it re-binds by allocating a buffer, mapping it, stamping
						 * buf_table AND writing the descriptor into the SW2RXDMA ring itself
						 * (ath11k_dp_rxbufs_replenish). `canon` is therefore already in a refill
						 * slot; substituting it here would post the same buffer twice and let the
						 * MAC write two frames into one buffer. Not a leak either: the reaped
						 * word0 is the buffer the host took back, and the host has already posted
						 * the replacement. */
						return 0;
					}
					buf_lo = canon;
				} else {
					buftab_miss++;		/* ★ recycling the RAW word0: nothing proved this address */
				}
			} else {
				buftab_skip++;			/* ★ table not even consulted (pd/bid out of range) */
			}
		}

		return refill_recycle_locked(pd, buf_lo, info1, rf_base, rf_rsize, n_refill, li);
	}
	g_refill_nopd++;	/* pd out of range or this pdev has no refill ring configured */
	return 0;
}

/* ===== EAPOL/control-frame EXCEPTION ring (offload=Y): the NSS is the sole REO consumer, so a
 * control frame (EAPOL 4-way/GTK-rekey, bcast/mcast bootstrap) it egressed to the WAN would never
 * reach hostapd/mac80211 -> the client deauths. Instead the NSS EXCEPTS such frames to the host exc
 * ring; ath11k (patch 961) delivers them + replenishes. buf_is_wild lives here (before exc_reclaim)
 * so the engine sees it too (nss_stages.c is included first). ===== */
static inline u32 buf_is_wild(u32 buf) { return (buf - 0x40000000u) >= 0x80000000u; }


static inline int ring_full(u32 head, u32 tail, u32 cap) { return (u32)(head - tail) > cap; }
static inline int ring_has_pending(u32 prod, u32 cons) { return (int)(prod - cons) > 0; }

/* ★ A RING'S GEOMETRY IS UNTRUSTED INPUT. Every ring is addressed as base + (cursor & capmask) *
 * entsz with both base and capmask read from the mailbox, so the capmask multiplies a DDR address;
 * checking only `base != 0` leaves the span unbounded. Consumers matter as much as producers: an
 * invalidate at a wild address drops a dirty line, and a load landing in a device window resets the
 * SoC silently. Require a genuine power-of-two-minus-one and that the WHOLE indexed span is DRAM. */
static inline int ring_geom_ok(u32 base, u32 cap, u32 entsz)
{
	return base && cap && cap < 0x10000u && !(cap & (cap + 1u)) &&
	       dram_ok(base) && dram_ok(base + cap * entsz + entsz - 1u);
}


/* ★ EXCEPTION IDENTITY. An excepted buffer is freed by the host BY COOKIE ALONE:
 * ath11k's exc drain does idr_find(cookie) -> idr_remove -> unmap -> deliver, and the replacement it
 * allocates takes the lowest free id, so a just-freed cookie is re-bound at once. The inject path
 * proves the buffer against the live table before it recycles (refill_recycle: `corrected` refuses a
 * mismatch); the exception path proved nothing. If a stale descriptor -- one whose cookie the host has
 * already re-bound, which `corrected` shows exists under bidirectional load -- is a seed or control
 * frame, the host would deliver and later FREE whatever skb holds that cookie now, possibly a
 * replacement the MAC still has posted: the double-post shape. Same lookup, same verdicts as the
 * recycle: HOST_OWNED or a different address = refuse (count; no exception, no recycle -- the buffer is
 * leaked exactly like a `corrected` refusal); table miss = nothing proven either way, allow as before.
 * noinline for the same (retired frame-lint) reason as exc_produce. */
static u32 g_exc_stale;			/* N2H diag: exceptions refused, cookie not bound to this buffer */

static __attribute__((noinline)) int exc_identity_ok(u32 pd, u32 info1, u32 rbuf)
{
	u32 bid = a11k_reo_buf_id(info1);
	u32 canon;

	if (pd < REFG_PDEVS && bid < REFG_IDS && refg_out[pd][bid] == REFG_WITH_HOST) {
		g_exc_dup_refused++;		/* excepted and not reaped back yet: this cookie is the host's */
		return 0;
	}
	if (!buftab_base_pa || pd >= REFG_PDEVS || bid >= BUFTAB_IDS)
		return 1;
	canon = buftab_read(pd, bid, rbuf);
	if (canon == BUFTAB_HOST_OWNED || (canon && canon != rbuf)) {
		g_exc_stale++;
		return 0;
	}
	return 1;
}

/* Except a control frame to the host exc ring. Writes {cookie|dev, len|eapol} at the 32B slot (one
 * cache line per slot), then publishes exc_head. 1 = excepted (caller must NOT egress/recycle the
 * buffer: ath11k owns it and will replenish); 0 = ring off/full (caller egresses and recycles
 * normally). The slot MUST be in DRAM before exc_head advances: publish the slot with nss_pub and
 * the head with mb_pub, since two plain flushes can land out of order. */
/* ★ SHARED cursors, NOT per-lane: the exc ring is ONE ring with one produce and one reclaim
 * sequence, and ath11k's drain (patch 961) requires exc_cons to be a single in-order writer.
 * Per-lane cursors made every worker start its head at 0, so N lanes wrote the SAME slots and
 * reclaimed each return N times. Shared cursors + the hardware TAS lock are correct at any lane
 * count -- which is what let the exception path stop being single-lane-gated. */
static volatile u32 g_exc_head;		/* produce cursor  (nss_exc_lock) */
static volatile u32 g_exc_ret_tail;	/* reclaim cursor  (nss_exc_lock) */
/* ★ RECLAIM LAPPING. The producer backpressured only on the HOST consume index. But the
 * slots in [g_exc_ret_tail, exc_cons) still hold host replacement RETURNS the fw has not reclaimed yet,
 * and exc_reclaim takes at most 16 per call and runs only in passes that reaped. Once cons - ret_tail
 * passes one lap, the producer writes over an unreclaimed return: that buffer is lost from the pool, the
 * host drains the new entry and returns a fresh replacement into the same slot, and the lagging reclaim
 * posts that replacement at the old sequence and AGAIN one lap later -- a double post that goes through
 * no reap at all (outstanding cookies posted by the exception return with no duplicate
 * exception and no host wrong take). The write overwrites an unreclaimed slot exactly when
 * head - ret_tail > cap. Such a produce is refused (the fix) and counted. */
static u32 g_exc_overrun;			/* N2H diag: produces with head - reclaim tail > cap */
static u32 g_exc_overrun_refused;		/* N2H diag: ... refused */
static u32 g_exc_lag_max;			/* N2H diag: largest exc_cons - reclaim tail seen at produce */
static u32 g_exc_cons_ahead;			/* N2H diag: produces that found exc_cons AHEAD of head (B25) */

void exc_cursors_reset(void)		/* config time, the first live lane only */
{
	g_exc_head = 0; g_exc_ret_tail = 0;
}

/* noinline: this is the RARE exception path, and inlining it put its locals (and the
 * refusal counter's global address) into uplink_reap_pass's frame, which FRAME-LINT
 * rejects -- the ubi32-gcc frame-slot bug. Its own frame costs nothing here. */
static __attribute__((noinline)) int exc_produce(u32 info1, u32 len, int is_eapol, u32 dev, const u32 *reo, u32 buf_lo)
{
	u32 excb, cap, cons;
	nomap_t ent;
	int ok = 0;

	LOC_CRUMB(0x60u);		/* waiting for the lock */
	nss_exc_lock();
	LOC_CRUMB(0x61u);
	excb = mb_peek(exc_base);
	if (!excb)
		goto out;
	cap  = mb_peek(exc_capmask);
	/* ★ VALIDATE THE MASK BEFORE IT SCALES AN ADDRESS: `ent` is excb + (head & cap) * EXC_ENT_SZ
	 * and `cap` comes straight from the mailbox, so a garbage capmask would land the store outside
	 * the exception ring. Require a genuine power-of-two-minus-one and a sane size. */
	if (!ring_geom_ok(excb, cap, EXC_ENT_SZ)) {	/* mask AND the whole indexed span */
		g_exc_badcap++;
		goto out;			/* was `return 0` with the exc lock still held */
	}
	cons = mb_peek(exc_cons);
	dev &= 3u;				/* ABI v2: the reaped ring's handoff slot (per ring, not MBF_EXC_DEV) */
	/* ALWAYS backpressure (NOT the git's `cons&&` free-run): with exc_cons==0 at startup, free-running
	 * would race exc_head past cap+1, which ath11k reads as a DESYNCED ring (head-tail > cap+1) and
	 * REFUSES to drain -> exc_cons stuck at 0 -> deadlock. Bounding at cap+1 keeps the ring drainable. */
	/* ★ A HOST CONSUMER AHEAD OF THE HEAD IS NOT A FULL RING. After a fw reload the
	 * host may keep its tail while this head restarts at 0: the unsigned distance then reads as
	 * ~4 G entries in flight and the producer refused every exception forever (EAPOL included).
	 * It is a desynced ring with nothing in it: produce, and count it -- ath11k's drain sees
	 * head - tail > cap + 1 as the desync it resynchronises from. */
	if ((int)(g_exc_head - cons) < 0)
		g_exc_cons_ahead++;
	else if (ring_full(g_exc_head, cons, cap))
		goto out;
	if (cons - g_exc_ret_tail > g_exc_lag_max && cons - g_exc_ret_tail <= 0x10000u)
		g_exc_lag_max = cons - g_exc_ret_tail;
	if (ring_full(g_exc_head, g_exc_ret_tail, cap)) {	/* this slot may still hold an unreclaimed return */
		g_exc_overrun++;
		g_exc_overrun_refused++;
		goto out;			/* the caller drops/recycles the frame as for a full ring */
	}
	ent = nomap_at(excb + (g_exc_head & cap) * EXC_ENT_SZ);
	/* word0: SW_COOKIE (a11k_bits, asserted vs HAL) | owning-dev; word1: len | EAPOL.
	 * Field positions come from exc_bits.h (cross-asserted vs the host ABI), not magic. */
	nomap_wr(ent, ((info1 >> A11K_REO_INFO1_COOKIE_SH) & A11K_REO_INFO1_COOKIE_MASK)
		      | (dev << EXC_W0_DEV_SH));					/* word0: cookie | owning-dev (store into the slot line) */
	if (reo) {	/* words 2..5 before word1's publish drains the line: the REO dest desc fields */
		nomap_wr(nomap_off(ent, NSS_EXC_W_MPDU_META * 4u), reo[0]);
		nomap_wr(nomap_off(ent, NSS_EXC_W_MSDU_INFO0 * 4u), reo[1]);
		nomap_wr(nomap_off(ent, NSS_EXC_W_MPDU_INFO0 * 4u), reo[2]);
		nomap_wr(nomap_off(ent, NSS_EXC_W_REO_INFO0 * 4u), reo[3]);
	}
	if (buf_lo)	/* word 6: the buffer the cookie named when it was reaped (the host's take compares) */
		nomap_wr(nomap_off(ent, EXC_W_BUF_LO * 4u), buf_lo);
	nomap_pub(nomap_off(ent, 4u),
		  (len & EXC_W1_LEN_MASK) | (is_eapol ? (1u << EXC_W1_EAPOL_SH) : 0u)
		  | (reo ? (1u << EXC_W1_REOINFO_SH) : 0u)
		  | (buf_lo ? (1u << EXC_W1_BUFADDR_SH) : 0u));	/* word1: len | EAPOL + COMPLETION-CORRECT
										 * drain of the whole 32B slot to DRAM (see handoff note) */
	g_exc_head++;
	/* moveio, NOT mb_pub: a cached store here would dirty line 0x360, whose flush writes back
	 * this core's stale copies of the HOST-written exc_capmask/buftab_base/fp_set_* that share
	 * it. The slot itself already drained (nss_pub above), so a plain uncached publish of the
	 * head is all the ordering this needs. */
	mb_pub_io(exc_head, g_exc_head);
	/* ★ AN IDLE HOST IS WOKEN, NOT POLLED. The host's exception NAPI parks once the
	 * ring stays empty and then polls only on a ~20 ms tick: every frame the host forwards (an
	 * uplink ping to the WAN, a flow's first packets before its flow-set entry) waited 2-20 ms
	 * (5 GHz ping to the WAN 14 ms avg, native 3.8). A produce into a ring the host had drained
	 * (its consumer == the head before this entry) rings its doorbell; a busy host, still behind,
	 * is polling anyway and gets none. Rung after the head's publish: the woken drain reads the
	 * head, and one rung before it could find the ring empty and park again. */
	if (cons == g_exc_head - 1u)
		NSS_HOST_DOORBELL_RING(NSS_HOST_DOORBELL_EXC);
	ok = 1;
out:
	nss_exc_unlock(); LOC_CRUMB(0x62u);
	return ok;
}

/* Reclaim ath11k's replacement-rxbuf RETURNS from consumed exc slots -> recycle to refill (else the
 * pool bleeds one buffer per exception). A slot whose word0 cookie < 2^21 is a producer entry/empty,
 * not a return. 32B stride; bounded 16 slots/call (flat reap-loop latency). Cadenced by the caller. */
/* EXCV (diagnostic): per logical pdev, the exception RETURNS reclaimed and how many
 * refill_recycle took, plus the last return seen per pdev -- scratch + 0x2f700, dumppa-readable:
 * [0] magic, then per pd 0..3: {seen, recycled, last w0, last w1}; +0x44 {ret_tail, head, wild};
 * +0x50 a 16-entry log of every slot the walk consumed: {ret_tail, w0, w1} (12 B each). */
#define EXCV_RES	0x2f700u
#define EXCV_MAGIC	0xe8c0f00du
_Static_assert(EXCV_RES >= POOLV_RES + 0x100u && EXCV_RES + 0x50u + 16u * 12u <= NSS_RGN_SCRATCH_SZ,
	       "EXCV block overlaps POOLV or leaves the scratch carve");
static u32 g_excv[4][2];

static void excv_note(u32 w0, u32 w1, int ok)
{
	u32 pd = w0 & 3u, o = EXCV_RES + 4u + pd * 16u;

	g_excv[pd][0]++;
	if (ok)
		g_excv[pd][1]++;
	nomap_wr(scratch_at(o), g_excv[pd][0]);
	nomap_wr(scratch_at(o + 4u), g_excv[pd][1]);
	nomap_wr(scratch_at(o + 8u), w0);
	nomap_wr(scratch_at(o + 12u), w1);
	nomap_wr(scratch_at(EXCV_RES), EXCV_MAGIC);
}
static u32 g_excv_wild, g_excv_log;

static void excv_walk(u32 tail, u32 head, u32 w0, u32 w1, int wild)
{
	u32 o = EXCV_RES + 0x50u + (g_excv_log++ & 15u) * 12u;

	if (wild)
		g_excv_wild++;
	nomap_wr(scratch_at(o), tail);
	nomap_wr(scratch_at(o + 4u), w0);
	nomap_wr(scratch_at(o + 8u), w1);
	nomap_wr(scratch_at(EXCV_RES + 0x44u), tail);
	nomap_wr(scratch_at(EXCV_RES + 0x48u), head);
	nomap_wr(scratch_at(EXCV_RES + 0x4cu), g_excv_wild);
}

static __attribute__((noinline)) u32
exc_reclaim(u32 li, u32 nw, u32 *rf_base, u32 *rf_rsize, u32 *rf_hp, u32 n_refill)
{
	u32 excb, cap, done = 0;

	/* ★ NOTHING OUTSTANDING, NOTHING READ. Every lane calls this every
	 * pass; the head and the reclaim tail are fw-private .bss, so an empty ring now costs two
	 * plain loads instead of the exc TAS lock plus a mailbox invalidate + line fetch. A racy
	 * "equal" (another lane mid-produce) only defers the reclaim to the next pass; a racy
	 * "unequal" takes the lock and the locked re-test below decides. */
	if (g_exc_head == g_exc_ret_tail)
		return 0;
	LOC_CRUMB(0x63u);		/* waiting for the lock */
	nss_exc_lock();
	LOC_CRUMB(0x64u);
	excb = mb_peek(exc_base);
	if (!excb || g_exc_head == g_exc_ret_tail) {
		nss_exc_unlock(); LOC_CRUMB(0x65u);
		return 0;
	}
	cap = mb_peek(exc_capmask);
	if (!ring_geom_ok(excb, cap, EXC_ENT_SZ)) {	/* the consumer scales the same address */
		g_exc_badcap++;
		nss_exc_unlock(); LOC_CRUMB(0x65u);
		return 0;
	}
	/* ★ RECLAIM BY CONTENT, NOT BY THE HOST'S CONSUME INDEX (ABI v2). With two
	 * offloaded devices each host drain publishes exc_cons from ITS OWN tail, so the index runs
	 * past slots the slower device has snapshotted but not yet written its replacement into;
	 * the old [ret_tail, exc_cons) walk read those as "not a return" and never came back --
	 * one buffer lost per race, the QCN's whole pool within 90 s under load (refill ring empty,
	 * every claim "with host"). Now the walk covers [ret_tail, head) and each slot says what
	 * it is: a RETURN word (paddr | lp, >= 2^21) is reclaimed; the host's CONSUMED marker
	 * (NSS_EXC_W0_CONSUMED: a "return" whose paddr is wild, so the same test skips it) is a
	 * slot delivered without a replacement; anything else -- the producer entry, or the 0 the
	 * host zeroes it to while delivering -- is still pending at the host: STOP and wait. */
	while (g_exc_ret_tail != g_exc_head && done < 16u) {
		u32 a = excb + (g_exc_ret_tail & cap) * EXC_ENT_SZ;
		u32 w0, w1;

		/* ★ UNCACHED: the host-written slot is read with moveio, not an invalidate +
		 * cached load. xline_inv is a bare invalidate with no sync, and a cached read
		 * of host-written words returned the PREVIOUS lap's line (the refusal log: stale reads
		 * of buf_table and the rbr ring). A stale RETURN word here would be reclaimed twice and
		 * the new one lost. Two bus reads per slot, a few hundred slots a second. */
		w0 = nomap_rd_io(nomap_at(a)); w1 = nomap_rd_io(nomap_at(a + 4u));
		if (!EXC_W0_IS_RETURN(w0))		/* entry / zeroed: the host has not finished this slot */
			break;
		excv_walk(g_exc_ret_tail, g_exc_head, w0, w1, buf_is_wild(w0 & ~3u) != 0u);
		g_exc_ret_tail++;
		done++;
		if (buf_is_wild(w0 & ~3u))		/* the CONSUMED marker, or a torn return: nothing to hand back */
			continue;
		exc_ret_note_outstanding(w0 & 3u, w1, w0 & ~3u);	/* claim still set? (count-only) */
		refg_returned(w0 & 3u, w1);		/* back from the host: claim released */
		/* ★ Recycle on THIS LANE's refill path, not the single-writer one. rf_hp means
		 * different things in the two modes -- a word offset at nw<=1, a per-lane
		 * interleave COUNT above that -- so forcing (0,1) here while the datapath runs
		 * multi-lane would corrupt the refill ring. */
		{
			int ok = refill_recycle(w0 & 3u, w0 & ~3u, w1, rf_base, rf_rsize, rf_hp, n_refill,
						li | (REFG_PATH_EXC << 8), nw);

			excv_note(w0, w1, ok);
		}
	}
	nss_exc_unlock(); LOC_CRUMB(0x65u);
	return done;
}

/* ===== RX-ERROR BUFFER RETURN RING (rbr) — the consumer side of the ath11k-963 contract.
 * Under offload the fw is the SOLE producer into SW2RXDMA, so ath11k's RX-error handlers must
 * not free+realloc the buffers they see: that diverges the cookie<->buffer map, and a cookie the
 * fw later recycles then resolves to an already-freed skb. Instead the host re-posts each errored
 * {paddr|pdev, info1} here with its idr FROZEN and skips its replenish. Draining it is what makes
 * that contract real -- while nothing consumed the ring, ath11k fell back to free+replenish on
 * every RX error and became a second producer on the fw-owned refill HP.
 * Bounded 16 slots/call, same cadence and same TAS lock as exc_reclaim (one ring, many lanes). */
static volatile u32 g_rbr_tail;			/* fw consume cursor (nss_exc_lock) */
static u32 g_rbr_done;				/* N2H diag: buffers handed back to SW2RXDMA */
static u32 g_rbr_bad;				/* N2H diag: slots REFUSED (wild paddr / no refill ring) */

static __attribute__((noinline)) u32
rbr_reclaim(u32 li, u32 nw, u32 *rf_base, u32 *rf_rsize, u32 *rf_hp, u32 n_refill)
{
	u32 base, head, cap, done = 0;

	/* ★ ONE LINE FETCH PER PASS, NO LOCK WHEN EMPTY: the host's produce
	 * index alone says whether there is work. head/base/capmask share one mailbox line, so the
	 * head's invalidate refreshes all three (mb_peek_also); an empty ring (the common case) now
	 * costs one invalidate + fetch and no TAS lock. The locked section re-reads head, so a racy
	 * g_rbr_tail here can only defer a reclaim by one pass. */
	head = mb_peek(rbr_head);
	if (head == g_rbr_tail)
		return 0;
	LOC_CRUMB(0x66u);		/* waiting for the lock */
	nss_exc_lock();
	LOC_CRUMB(0x67u);
	head = mb_peek(rbr_head);
	base = mb_peek_also(rbr_base, rbr_head);
	if (!base || head == g_rbr_tail) {
		nss_exc_unlock(); LOC_CRUMB(0x68u);
		return 0;
	}
	cap = mb_peek_also(rbr_capmask, rbr_head);
	if (!ring_geom_ok(base, cap, RBR_ENT_SZ)) {
		g_rbr_bad++;
		nss_exc_unlock(); LOC_CRUMB(0x68u);
		return 0;
	}
	while (ring_has_pending(head, g_rbr_tail) && done < 16u) {
		u32 a = base + (g_rbr_tail & cap) * RBR_ENT_SZ;
		u32 w0, w1;

		/* ★ UNCACHED, as in exc_reclaim: the refusal log caught this ring's cached
		 * read returning the previous lap's slot -- an old buffer with its old buf_id, which the
		 * buf_table then (correctly) refused as rebound, while the real return in that slot was
		 * never seen: the buffer stranded, ~30 a minute. The host re-stamp (ath11k 99997) never
		 * fired, i.e. the table was right and the ring read was wrong. */
		w0 = nomap_rd_io(nomap_at(a)); w1 = nomap_rd_io(nomap_at(a + 4u));
		g_rbr_tail++;
		done++;
		/* word0 = buffer paddr (128-aligned) with the owning pdev stashed in the free
		 * low 2 bits, so the fw picks the refill ring without re-decoding the cookie;
		 * word1 = the untouched BUFFER_ADDR_INFO1 (addr_hi | rbm | sw_cookie). */
		if (!w0 || buf_is_wild(w0 & ~3u)) {	/* torn/garbage: never hand it to the MAC */
			g_rbr_bad++;
			continue;
		}
		refg_rbr_returned(w0 & 3u, w1);		/* back from the host: claim released (early-return bucket) */
		if (refill_recycle(w0 & 3u, w0 & ~3u, w1, rf_base, rf_rsize, rf_hp, n_refill,
				   li | (REFG_PATH_RBR << 8), nw))
			g_rbr_done++;
		else
			g_rbr_bad++;			/* no refill ring for that pdev: the buffer is lost
						 * (bounded leak) -- the host must see it */
	}
	/* the host's fullness check and its arm-time head seed both read this word */
	mb_pub_io(rbr_returned, g_rbr_tail);
	nss_exc_unlock(); LOC_CRUMB(0x68u);
	return done;
}

/* TX/downlink TCL data_cmd field encoding is now done by ath11k's OWN
 * ath11k_hal_tx_cmd_desc_setup (via a11k_build_tcl in nss_ath11k_leaves.c) +
 * the 1-word HW TLV header it pre-stamps -- no hand-rolled bit positions here.
 * The TLV header (tag=HAL_TCL_DATA_CMD, len=sizeof(hal_tcl_data_cmd)) is
 * re-stamped per inject because an injected slot may have been clobbered. */

/* Per-lane TCL ring geometry. Each worker lane owns ONE instance (a loop local),
 * sourced from this lane's dl_lane_geom table entry.
 * Only the RING (base + doorbell + wrap) differs per lane; the vdev egress ctx (TX
 * below) is shared. Made per-lane so 8 concurrent lanes never race one TX.hp. */
struct tcl_ring {
	nomap_t base;			/* TCL data ring base (region-typed: cached nss_region DDR) */
	u32 hp, nent, esize, rsize, rbm;
	u32 tid;			/* s57: this lane's WiFi TID (base_tid + li), set once at config in
					 * load_lane_cfg. Egress on a per-lane TID routes each lane's TCL ring
					 * to a DIFFERENT WCSS (peer,TID) TQM queue -> no shared-queue contention
					 * (the 2-lane concurrent-inject wal_tx_send/TX-DE stall). */
	mmio_t hp_pa;			/* TCL HP doorbell register (region-typed: moveio only) */
	/* ★ this lane's OWN egress ctx + TCL template. tclmeta 0 = the shared TX ctx
	 * (single-lane arms). The template was one global shared by every worker lane, built by
	 * whichever lane sent first -- right only while every lane transmitted for the same AP. */
	u32 tclmeta, enc, ast, lmac;
	u32 tmpl[8], tmpl_valid;
	u32 tp_pa;			/* the MAC's TP for this ring (rdp shadow, words); 0 = unbounded (old hosts) */
	u32 pool_lo, pool_hi;		/* this lane's own frame pool [lo, hi) for the wild-TCL count; hi 0 = unknown */
	u32 room;			/* descriptors known free at the last TP read */
	u32 w3o, w6o;			/* this frame's peer-vdev TCL words 3 / 6 (dl_vc_pick); w3o 0 = the template's */
	u32 stamped[16];		/* slot holds this lane's template words (512 slots, 1 bit each) */
	u32 vcw;			/* a per-peer vdev was ever written: words 3/6 go out every frame */
	u32 tidw;			/* a frame with a TID other than the template's was ever sent: word 5 too */
};

/* SHARED vdev egress ctx (one client/BSS): set once per config from the mailbox /
 * resolve, read-only during egress, so all lanes share it safely. */
static struct {
	u32 tclmeta, search, addr_en, encap, encrypt, ast_idx, ast_hash, lmac, tid;
} TX;

/* EGRESS CODEC (TX/downlink, WiFi): build a 7-word TCL data_cmd at the current TCL
 * HP slot so the WiFi HW 802.11-encaps (ENCAP_TYPE_ETHERNET => HW builds the header
 * + does the dst-MAC AST peer lookup + encrypts under the peer key) and transmits
 * the staged 802.3 frame to the client. Byte-for-byte mirror of
 * ath11k_hal_tx_cmd_desc_setup (the proven format ath11k itself uses on this chip,
 * frame_mode=ETHERNET). The HP doorbell is rung ONCE PER BATCH by tx_doorbell(). */
/* strip_vlan() -- remove an 802.1Q tag from an 802.3 frame in place. The conduit
 * (tag_8021q) adds an internal steering VLAN tag to LAN frames; the kernel bridge
 * strips it via the DSA tagger, but the NSS reaps the frame raw -> a tagged frame
 * the client's untagged netdev silently drops. Detect 0x8100 at offset 12 and
 * shift the 12-byte {dst,src} MACs forward by 4 (the ethertype at +16 + payload
 * stay put), giving an untagged {dst,src,ethertype,payload} frame at frame_pa+4.
 * The dst-MAC (offset 0) used for resolve is unchanged, so call AFTER resolve. */
/* A downlink frame's length travels with its TID in the top nibble (strip_vlan -> egress_tcl):
 * a frame is < 16 KB, and the TCL length field is 16 bits. */
#define DL_LEN_TID_SH	28u
#define DL_LEN_MASK	((1u << DL_LEN_TID_SH) - 1u)

/* ★ THE FRAME'S 802.11 TID FROM ITS DSCP, as the kernel's cfg80211_classify8021d picks
 * it for the native path (no QoS map): RFC 8325's default -- the DSCP's three MSBs -- with its
 * section-4 exceptions. Indexed by the 6-bit DSCP, packed as 4-bit TIDs, 8 per word. Before this
 * every downlink frame took one TID per lane, derived from a word whose upper half is the vdev
 * TYPE (AP = 1): the 5 and 2.4 GHz lanes sent everything as background, and DSCP was ignored. */
#define DSCP_TID_W(t0, t1, t2, t3, t4, t5, t6, t7) \
	((t0) | (t1) << 4 | (t2) << 8 | (t3) << 12 | (t4) << 16 | (t5) << 20 | (t6) << 24 | (u32)(t7) << 28)
static u32 g_dscp_tid[NSS_DSCP_TID_WORDS] = {	/* the built-in default; the host's table replaces it */
	DSCP_TID_W(0, 0, 0, 0, 0, 0, 0, 0),	/*  0..7:  DF.. */
	DSCP_TID_W(1, 1, 0, 1, 0, 1, 0, 1),	/*  8..15: CS1 1; AF11/12/13 (10/12/14) 0 */
	DSCP_TID_W(0, 2, 3, 2, 3, 2, 3, 2),	/* 16..23: CS2 0; AF21/22/23 (18/20/22) 3 */
	DSCP_TID_W(4, 3, 4, 3, 4, 3, 4, 3),	/* 24..31: CS3 4; AF31/32/33 (26/28/30) 4 */
	DSCP_TID_W(4, 4, 4, 4, 4, 4, 4, 4),	/* 32..39: CS4, AF41.. */
	DSCP_TID_W(5, 5, 5, 5, 6, 5, 6, 5),	/* 40..47: CS5; VA (44) 6; EF (46) 6 */
	DSCP_TID_W(7, 6, 6, 6, 6, 6, 6, 6),	/* 48..55: CS6 7 */
	DSCP_TID_W(7, 7, 7, 7, 7, 7, 7, 7),	/* 56..63: CS7.. */
};

/* The AP's QoS map, as the host resolved it (MBF_DSCP_TID): what mac80211 applies on the native path
 * -- OpenWrt's hostapd sets one by default (CS1 -> best effort, unlike the bare RFC). Read once per
 * lane config, uncached; without the magic the built-in RFC 8325 table above stays. */
static __attribute__((noinline)) void dscp_tid_load(void)
{
	u32 i;

	if (tcm_io_read((u32)&MB->dscp_magic.v) != NSS_DSCP_TID_MAGIC)
		return;
	for (i = 0; i < NSS_DSCP_TID_WORDS; i++)
		g_dscp_tid[i] = tcm_io_read((u32)&MB->dscp_tid[i].v);
}

/* The TID of the 802.3 frame whose bytes 12..15 are `w` (little-endian): IPv4's TOS, IPv6's
 * traffic class; anything else 0 (the kernel's default too). */
static inline u32 frame_tid(u32 w)
{
	u32 ds, d6;

	if ((w & 0xffffu) == 0x0008u)			/* 0x0800 IPv4: TOS is byte 15 */
		ds = w >> 24;
	else if ((w & 0xffffu) == 0xdd86u)		/* 0x86dd IPv6: TC = byte 14 low | byte 15 high nibble */
		ds = ((w >> 12) & 0xf0u) | (w >> 28);
	else
		return 0u;
	d6 = ds >> 2;
	return (g_dscp_tid[d6 >> 3] >> ((d6 & 7u) * 4u)) & 0xfu;
}

/* ★ A SPARSE FLOW'S FRAME AHEAD OF THE BULK (ABI 3.9, NSS_CAP_SPARSE_TID), AND A PRIORITY FLOW'S
 * (ABI 3.10, NSS_CAP_PRIO_FLOWS). The PPE gives a sparse flow's entry internal priority
 * NSS_PPE_SPARSE_PRI, and a flow the ruleset put first (a device the user chose) one from
 * NSS_PPE_PRIO_MIN up; the EDMA writes it into the frame's RX preheader (word 2) at the start of its
 * buffer `buf`. Such a frame goes out on `stid` unless its DSCP already asked for more (802.1D
 * order: 1 and 2 rank below 0 and 3, so only 6 and 7 outrank a video TID). A sparse flow's frames
 * are small by construction; a priority flow's are of any length but a bare ACK's, so every frame
 * costs one uncached read here while stid is set. `len` carries the TID in its top nibble (DL_LEN_TID_SH). */
#define PRIO_ACK_LEN_MAX	128u	/* an IPv6 TCP ACK with SACK blocks still fits */
static inline __attribute__((always_inline)) u32 sparse_tid(u32 buf, u32 len, u32 stid)
{
	u32 p;

	if (!stid || (len >> DL_LEN_TID_SH) >= 6u)
		return len;
	p = (tcm_io_read(buf + 8u) >> NSS_RXPH_W2_INT_PRI_SH) & NSS_RXPH_W2_INT_PRI_MASK;
	if (p < NSS_PPE_PRIO_MIN || p > NSS_PPE_SPARSE_PRI)
		return len;
	/* a priority flow's bare TCP acknowledgements keep their TID: on a video TID the ACKs of
	 * the device's own upload contend for the air harder than its data, and the upload loses
	 * (measured on 5 GHz 2x2: 1.58-1.62 -> 1.45 G); a sparse flow's small frames are what it
	 * exists for */
	if (p != NSS_PPE_SPARSE_PRI && (len & DL_LEN_MASK) <= PRIO_ACK_LEN_MAX)
		return len;
	return (len & DL_LEN_MASK) | (stid << DL_LEN_TID_SH);
}

DLTCM static u32 strip_vlan(u32 frame_pa, u32 *len)
{
	/* ★ MOVEIO the VLAN-TPID check (bytes 12-13 = the word at +12, little-endian). A cached read
	 * would need a pre-egress sync of the frame, and concurrent syncs from two worker lanes can
	 * hang the losing lane; uncached moveio has no cache op to collide. */
	u32 w = tcm_io_read(frame_pa + 12u);

	/* the same word (or, behind a tag, the one after it) carries the DSCP: the frame's TID
	 * rides back in *len's top nibble (DL_LEN_TID_SH), which the TCL length field never sees */
	if ((w & 0xffu) != 0x81u || ((w >> 8) & 0xffu) != 0x00u) {
		*len |= frame_tid(w) << DL_LEN_TID_SH;
		return frame_pa;		/* untagged -- nothing to do (the common downlink case) */
	}
	if (*len < 18u)			/* a tagged runt: dst + src + tag + ethertype does not fit, and
					 * len - 4 would underflow into a ~4 GB TCL length.
					 * Egress it untouched, as the untagged path does. */
		return frame_pa;
	*len |= frame_tid(tcm_io_read(frame_pa + 16u)) << DL_LEN_TID_SH;
	{
		volatile unsigned char *b = (volatile unsigned char *)frame_pa;
		int z;

		xline_inv(frame_pa);		/* tagged (rare): coherent read of b[0..11] for the shift */
		for (z = 11; z >= 0; z--)
			b[z + 4] = b[z];
		nomap_flush(nomap_at(frame_pa));	/* writeback so the WiFi HW reads the stripped frame */
	}
	*len -= 4u;
	return frame_pa + 4u;
}


DLTCM static void egress_tcl(struct tcl_ring *t, u32 frame_pa, u32 len, u32 cookie)
{
	/* ★ Is the address we are about to hand the WCSS actually one of OUR frames? The RXFILL post
	 * is checked elsewhere; this is the other address the fw gives hardware. Count only. */
	/* per lane: the global window was last-writer-wins across lanes, so every SoC-lane frame
	 * counted as wild against the QCN lane's pool */
	if (t->pool_hi && ((frame_pa - t->pool_lo) >= (t->pool_hi - t->pool_lo)))
		g_wild_tcl++;

	nomap_t dh = nomap_off(t->base, t->hp * 4u);	/* this lane's TCL ring slot (nss_region DDR) */
	u32 wr[8];					/* build the descriptor OFF-RING in a local, then write it to
							 * the ring via UNCACHED MOVEIO. A cached build + flush is a
							 * concurrent cache op, and two worker lanes flushing at once
							 * collide and hang both lanes. moveio has no cache line to
							 * flush and no sync, so nothing to collide. */
	unsigned i;
	/* Repack the resolved SHARED vdev ctx into the two words a11k_build_tcl expects:
	 *   enc = search | addr_en<<8 | encap<<16 | encrypt<<24
	 *   ast = ast_hash | ast_idx<<16 */
	u32 enc = (TX.search & 0xffu) | ((TX.addr_en & 0xffu) << 8) |
		  ((TX.encap & 0xffu) << 16) | ((TX.encrypt & 0xffu) << 24);
	u32 ast = (TX.ast_hash & 0xffffu) | ((TX.ast_idx & 0xffffu) << 16);

	/* ★ TEMPLATE PATH: only {paddr, rbm|cookie, data_len} vary per frame; the other five
	 * words are arm-time constants. Build the template on the FIRST frame after the vdev
	 * ctx is resolved (TX.* is stable from then on) and patch three words per frame after.
	 * ⚠ built lazily, not at config: the single-vdev ctx resolves only once a vdev is
	 * published, which is AFTER load_lane_cfg. */
	if (!t->tmpl_valid) {
		u32 meta = t->tclmeta ? t->tclmeta : TX.tclmeta;	/* the lane's own ctx, else the shared one */
		u32 lmac = t->tclmeta ? t->lmac : TX.lmac;

		if (t->tclmeta) { enc = t->enc; ast = t->ast; }
		a11k_tcl_template(t->tmpl, t->rbm, meta, enc, ast,
				  lmac, t->tid);
		t->tmpl_valid = 1u;
		for (i = 0; i < 16u; i++)	/* a new template: no slot holds it yet */
			t->stamped[i] = 0u;
	}
	a11k_patch_tcl(wr, t->tmpl, frame_pa, len & DL_LEN_MASK, cookie, t->rbm);
	/* the frame's own TID (strip_vlan, from its DSCP) into the template's TID field; the
	 * template keeps TID_OVERWRITE set */
	wr[5] = (wr[5] & ~A11K_TCL_INFO2_TID_MASK) | ((len >> DL_LEN_TID_SH) << A11K_TCL_INFO2_TID_SH);
	if (len >> DL_LEN_TID_SH)
		t->tidw = 1u;
	if (t->w3o) {			/* the frame's peer is on another AP of this radio (dl_vc_pick) */
		wr[3] = t->w3o;
		wr[6] = t->w6o;
	}
	/* The fixed A11K_TCL_DESC_WORDS write below stays inside the slot because t->esize equals
	 * it: lane_geom_ok parks a lane whose host-told entry size differs at CONFIG (0xfb), before
	 * any in-flight credit is taken -- a per-frame refusal here would leak one per frame. */
#if NSS_DIAG
	g_tcl_w1 = wr[1];			/* the descriptor as BUILT, before the ring copy: 'built empty' */
	g_tcl_w4 = wr[4];			/* and 'lost in the copy' stay distinguishable */
#endif
	{
		/* ★ WRITE WHAT CHANGED (profiler: this copy was ~36 of ~91 ticks per downlink
		 * frame -- eight uncached word writes). The TCL ring is a source ring: the MAC only READS
		 * it, and since the TX reservation the host never produces into this one, so a slot keeps
		 * what this lane last wrote. Once a slot holds the lane's template (full write, bit set),
		 * only the per-frame words go out: 1 buffer paddr, 2 rbm|cookie, 4 len (+ template bits),
		 * and 3/6 on a lane that has ever named a per-peer vdev, 5 on one that ever sent a frame
		 * with a non-zero TID (its DSCP). A new template clears the map. */
		u32 s = t->hp / A11K_TCL_DESC_WORDS, bit = 1u << (s & 31u);

		if (t->w3o)
			t->vcw = 1u;
		if (s < 512u && (t->stamped[s >> 5] & bit)) {
			tcm_io_write(dh.pa + 4u, wr[1]);
			tcm_io_write(dh.pa + 8u, wr[2]);
			tcm_io_write(dh.pa + 16u, wr[4]);
			if (t->vcw) {
				tcm_io_write(dh.pa + 12u, wr[3]);
				tcm_io_write(dh.pa + 24u, wr[6]);
			}
			if (t->tidw)		/* the frame's TID (word 5): a lane that ever saw a QoS mark */
				tcm_io_write(dh.pa + 20u, wr[5]);
		} else {
			for (i = 0; i < A11K_TCL_DESC_WORDS; i++)	/* uncached moveio copy -- ZERO cache op */
				tcm_io_write(dh.pa + i * 4u, wr[i]);
			if (s < 512u)
				t->stamped[s >> 5] |= bit;
		}
	}
	(void)tcm_io_read(dh.pa);		/* read-back BARRIER against a write-completion ordering
						 * stall (two lanes hang if the descriptor stores have not
						 * drained before the next access). A moveio read of the just-written
						 * slot forces the writes to complete (read-after-write to the same
						 * uncached region), with no sync/cache-op to collide. */
	t->hp += t->esize;			/* advance THIS lane's HP (words), wrap at ring size */
	if (t->hp >= t->rsize)
		t->hp = 0;
}

/* Free TCL slots, from the MAC's TP (one uncached read), keeping one slot empty so a full ring
 * never reads as an empty one. An untrustworthy TP disables the bound (as before) instead of
 * stalling the lane. */
static inline __attribute__((always_inline)) u32 tcl_room(struct tcl_ring *t)
{
	u32 tp, used;

	if (!t->tp_pa)
		return 0xffffffffu;
	tp = tcm_io_read(t->tp_pa);
	if (tp >= t->rsize || (tp & (A11K_TCL_DESC_WORDS - 1u)))
		return 0xffffffffu;
	used = (t->hp >= tp) ? t->hp - tp : t->hp + t->rsize - tp;
	return (t->rsize - used) / A11K_TCL_DESC_WORDS - 1u;
}

/* The TCL read-back barrier, once per published HP instead of once per frame (build knob
 * DLTCLRB): the WCSS -- or the host relay for a PCIe lane -- only reads descriptors behind a
 * published HP, so the stores must have drained before the doorbell / DL_PUB_TCLHP write, not
 * before the next frame. The last slot's read-after-write drains every earlier uncached store. */
static inline __attribute__((always_inline)) void tcl_barrier(struct tcl_ring *t)
{
	(void)t;
}

/* Load the SHARED vdev egress ctx (tcl_metadata + search/encap + bss ast + lmac/tid)
 * from the singular tx_* mailbox fields into TX. This is the DEFAULT ctx; resolve /
 * dl_single_vdev_ctx overwrite it per the frame's dst-MAC when the peer/vdev tables are
 * published. One-shot load -> mb_rd (coherent) every field. */
DLTCM static void load_txv_cfg(void)
{
	u32 sw, aw, lw;

	TX.tclmeta = mb_rd(tx_tclmeta);
	sw = mb_rd(tx_search);
	TX.search  = sw & 0xffu;
	TX.addr_en = (sw >> 8) & 0xffu;
	TX.encap   = (sw >> 16) & 0xffu;
	TX.encrypt = (sw >> 24) & 0xffu;
	aw = mb_rd(tx_ast);
	TX.ast_hash = aw & 0xffffu;
	TX.ast_idx  = (aw >> 16) & 0xffffu;
	lw = mb_rd(tx_lmac);
	TX.lmac    = lw & 0xffu;
	TX.tid     = (lw >> 16) & 0xffu;
}

/* TX-P2: resolve the egress vdev for a downlink frame from its dst MAC. Reads the
 * 6-byte dst MAC at frame_pa, scans the published 'PEER' table (957) for the
 * owning vdev_id, then the 'TDEV' table (954) for that vdev's TX context, and
 * loads TX.{tclmeta,search,addr_en,encap,ast,lmac} so egress_tcl encapsulates the
 * frame under the right radio/BSS (the WiFi HW then AST-resolves the actual peer
 * by dst MAC, ETHERNET encap). Returns 1 on a full resolve, 0 on a miss (no peer
 * for this MAC, or no vdev ctx) -> the caller drops the frame (never inject to a
 * dead vdev). dst MAC is read BYTE-WISE so it works for a 2-aligned live frame. */
/* The tables are struct nss_peer_tbl / struct nss_tdev in nss_abi.h; the
 * short names stay for the per-frame code below, the words are reached by NSS_OFF / NSS_W. */
#define PEER_MAGIC	NSS_PEER_MAGIC	/* 'PEER' */
#define VDEV_MAGIC	NSS_VDEV_MAGIC	/* 'TDEV' */
#define PEER_MAX	NSS_PEER_MAX
#define VDEV_MAX	NSS_VDEV_MAX

/* ★ ONE PARSER OF THE TDEV TABLE. ath11k publishes struct nss_tdev and rewrites
 * it under a seqlock: the gen word is odd while a write is in progress, and the magic is cleared
 * while the table is rebuilt. Three readers walk it -- the single-vdev resolve at config, the
 * per-lane multi-AP check and the per-MAC cache fill (lane_dl.c) -- and three hand-written copies of
 * the valid-bit / lmac tests and the header protocol is how a wrong-vdev egress happens that the
 * MAC still reports as a success. So the header and the entry tests live here, once. Every word
 * is host-written and read through an invalidate (mb_peek_pa). DDR .text: config time, or once
 * per table generation / new dst MAC. */
#define TDEV_ANY	0xffffffffu	/* tdev_scan: no lmac / vdev-id filter */
#define TDEV_TORN	0xffffffffu	/* tdev_gen: odd, so a caller's "gen & 1" catches it too */

/* The table's generation, or TDEV_TORN when it is not a settled table: the magic is cleared
 * (ath11k rebuilding it) or the gen is odd (a write in progress). */
static __attribute__((noinline)) u32 tdev_gen(u32 tbl)
{
	u32 gen;

	if (mb_peek_pa(tbl + NSS_OFF(nss_tdev, magic)) != VDEV_MAGIC)
		return TDEV_TORN;
	gen = mb_peek_pa(tbl + NSS_OFF(nss_tdev, gen));
	return (gen & 1u) ? TDEV_TORN : gen;
}

/* The VALID entries of radio `lmac` with vdev id `vdev` (either TDEV_ANY: no filter): returns how
 * many match, and the address of the first in *hit (0 = none). The count field is host input,
 * clamped to the table. The caller brackets the scan with tdev_gen() and discards a result
 * whose generation moved -- what it does then differs per caller. */
static __attribute__((noinline)) u32 tdev_scan(u32 tbl, u32 lmac, u32 vdev, u32 *hit)
{
	u32 n, k, e, nmatch = 0;

	*hit = 0u;
	n = mb_peek_pa(tbl + NSS_OFF(nss_tdev, count)); if (n > VDEV_MAX) n = VDEV_MAX;
	for (k = 0; k < n; k++) {
		e = tbl + NSS_OFF(nss_tdev, e) + k * (u32)sizeof(struct nss_tdev_entry);
		if (!(mb_peek_pa(e + NSS_OFF(nss_tdev_entry, info0)) & NSS_TDEV_INFO0_VALID))
			continue;
		if (lmac != TDEV_ANY && (mb_peek_pa(e + NSS_OFF(nss_tdev_entry, lmac)) & 0xffu) != lmac)
			continue;
		if (vdev != TDEV_ANY && mb_peek_pa(e + NSS_OFF(nss_tdev_entry, vdev_id)) != vdev)
			continue;
		if (!nmatch)
			*hit = e;
		nmatch++;
	}
	return nmatch;
}

/* The lmac word's vdev_type (bits 16..23): ath11k's WMI vdev type, as nss-wifi's NSS_TDEV_TYPE_*. */
#define TDEV_LMAC_TYPE_SH	16u
#define TDEV_TYPE_STA		2u

/* The radio's associated station: its VALID entry of type STA on radio `lmac`, or 0. ath11k
 * publishes a station's entry at association and retires it at disassociation, so a valid one
 * is an upstream this radio can reach. */
static __attribute__((noinline)) u32 tdev_sta(u32 tbl, u32 lmac)
{
	u32 n, k, e, w;

	n = mb_peek_pa(tbl + NSS_OFF(nss_tdev, count)); if (n > VDEV_MAX) n = VDEV_MAX;
	for (k = 0; k < n; k++) {
		e = tbl + NSS_OFF(nss_tdev, e) + k * (u32)sizeof(struct nss_tdev_entry);
		if (!(mb_peek_pa(e + NSS_OFF(nss_tdev_entry, info0)) & NSS_TDEV_INFO0_VALID))
			continue;
		w = mb_peek_pa(e + NSS_OFF(nss_tdev_entry, lmac));
		if ((w & 0xffu) == lmac && ((w >> TDEV_LMAC_TYPE_SH) & 0xffu) == TDEV_TYPE_STA)
			return e;
	}
	return 0u;
}

/* Load TX context from one TDEV entry (struct nss_tdev_entry) at pa e. */
static __attribute__((noinline)) void load_vdev_ctx(u32 e)
{
	u32 sw = mb_peek_pa(e + NSS_OFF(nss_tdev_entry, search)), aw = mb_peek_pa(e + NSS_OFF(nss_tdev_entry, ast));

	TX.tclmeta  = mb_peek_pa(e + NSS_OFF(nss_tdev_entry, tcl_metadata));
	TX.search   = sw & 0xffu;
	TX.addr_en  = (sw >> 8) & 0xffu;
	TX.encap    = (sw >> 16) & 0xffu;
	TX.ast_hash = aw & 0xffffu;
	TX.ast_idx  = (aw >> 16) & 0xffffu;
	TX.lmac     = mb_peek_pa(e + NSS_OFF(nss_tdev_entry, lmac)) & 0xffu;
}

/* ★ WHY the resolve failed, not just how often: resolve_vdev_by_dmac has several distinct
 * return-0 paths (unpublished vdev table, torn seqlock, dst MAC with no peer, peer with no vdev
 * ctx) that need different fixes, so the identity of the failing lookup is published, not only
 * a counter. g_dl_resdmac carries the low 4 bytes of the dst MAC the lookup used. */
u32 g_dl_frame0;				/* N2H diag: first 4 bytes at the egress payload offset */


/* PERF: for a single-BSS downlink (exactly one published
 * vdev, e.g. the 6GHz AP) the egress ctx is IDENTICAL for every frame -- the WiFi
 * HW AST resolves the actual peer from the dst MAC under ETHERNET encap. Resolve
 * it ONCE before the reap loop and cache it in TX.*, instead of re-invalidating +
 * re-reading the STATIC vdev table on EVERY frame (3 DDR invs/frame -- a large
 * slice of the measured ~2.5 us/frame budget on the 6GHz hot path). Returns 1 + loads TX.* if exactly one valid vdev, else 0 (caller
 * parks: there is no multi-vdev per-frame resolve). Does NOT invalidate the frame -- the caller does. */
/* NOT DLTCM: called ONCE per arm (result cached in TX.*), so it lives in DDR
 * .text -- keeps the valid-vdev scan loop out of the size-bounded .tcmtext. */
static __attribute__((noinline)) u32 dl_single_vdev_ctx(u32 vdev_tbl)
{
	u32 gen = tdev_gen(vdev_tbl), the_e;

	if (gen == TDEV_TORN)
		return 0;
	/* Count VALID vdevs, not the raw count field: ath11k's published count can exceed the live
	 * vdevs (a sibling AP created then downed leaves a stale slot), so scan for exactly one VALID
	 * entry. Runs once per arm, so the scan is not per-frame. */
	if (tdev_scan(vdev_tbl, TDEV_ANY, TDEV_ANY, &the_e) != 1u)
		return 0;			/* 0 or >1 valid -> per-frame multi-vdev resolve */
	if (tdev_gen(vdev_tbl) != gen)		/* C5: seqlock recheck before caching the ctx */
		return 0;
	load_vdev_ctx(the_e);
	return 1;
	/* ⚠ C6 (still open): this ctx is cached in TX.* for the whole run and never
	 * re-resolved -- a PTK/GTK rekey or channel-switch during a long session leaves
	 * the cached ast/encrypt stale. Needs a periodic re-resolve or a host go-bounce
	 * on rekey; deferred (needs a silicon rekey test to validate the refresh). */
}
