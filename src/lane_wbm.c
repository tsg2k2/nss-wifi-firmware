// SPDX-License-Identifier: GPL-2.0-only
/* lane_wbm.c -- TX-completion (WBM) drain and the buffer-identity recycle. TU fragment.
 *
 * INVARIANTS
 *  - A completion is consumed only at or before the hardware producer index (hp): the
 *    consumer can never pass the producer, so a stale or torn marker cannot make tp overshoot
 *    (measured once at 5272 descriptors ahead -- the WCSS reads TP > HP as a corrupt ring and
 *    stops producing).
 *  - The buffer a completion NAMES is recycled, never the oldest in-flight one. Completions
 *    arrive in completion order (retried MPDUs complete late), so a FIFO hands the EDMA a
 *    buffer the WCSS still has to re-fetch (client saw dup == lost in blocks of lanebuf).
 *  - The in-flight table is keyed BY BUFFER INDEX, not by inject seq: a WCSS-held retry can
 *    complete thousands of injects late, and a seq-indexed slot is overwritten by then. A
 *    buffer can only be re-injected after it was recycled, so its slot is never overwritten
 *    while its completion is pending.
 *  - w0 of a release is the FRAME address the TCL descriptor carried (buffer + dl_ph + the
 *    strip shift), not the pool buffer base; buffers are rf_bsz apart, so the shift keys
 *    exactly one buffer ("inside", never "equal").
 *  - A cookie without DL_TX_COOKIE_MARK is the host's own completion (ath11k never sets
 *    MSDU_ID bit 16); it is consumed but neither recycled nor counted.
 *  - Consuming zeroes the marker (wd[0]), the cookie word (wd[1]) and the status word (wd[2]),
 *    so a torn burst on the next lap is visibly zero rather than classified by the previous
 *    completion's status -- or proven by its COOKIE: a stale w1 under a fresh w0 was refused as
 *    an alien seq and its buffer + in-flight credit lost; a zero w1 takes the
 *    uncached re-read in wbm_id_accept instead.
 */

/* Start the consumer at the hardware producer and clear every entry's marker so a later DMA
 * write is detectable. Config-time only. */
LANEFN void wbm_bootstrap(const u32 li)
{
	struct lane_cfg *const c = &lanes[li].cfg;

	if (c->wbm_desc && c->wbm_base && c->wbm_rsize) {
		u32 j, p;

		p = 0u;
		if (c->wbm_hp_pa) {		/* optional (0 = no producer shadow published) */
			tcm_sync_inv((void *)c->wbm_hp_pa);
			p = *(volatile u32 *)c->wbm_hp_pa;
		}
		if (p >= c->wbm_rsize || (p & c->wbm_esmask) != 0u)
			p = 0u;
		lanes[li].st.wbm_tp = p;
		/* Cached stores, written back at once (tcm_flush): the ring is accessed like the drain
		 * accesses it (wbm_drain: an invalidate per entry, then cached loads and stores, then a
		 * writeback), so nothing of it stays resident across a WCSS write, and the zeroes reach
		 * DDR before the first completion lands on them. Each entry is one 32-B line: the host
		 * refuses a ring whose entries are not (stage_dl_lane), see the consume in wbm_drain. */
		for (j = 0; j < c->wbm_rsize; j += c->wbm_es) {
			volatile u32 *wd = (volatile u32 *)(c->wbm_base + j * 4u);

			wd[0] = 0u; wd[1] = 0u; wd[2] = 0u; tcm_flush((void *)wd);
		}
	}
}

/* Inject side: mark `buf` in flight under the cookie seq it went out with. */
LANEFN void wbm_id_track(const u32 li, u32 buf, u32 seq)
{
	struct lane *const l = &lanes[li];
	u32 bi = (buf - l->st.idpool) >> l->st.idsh;

	if (bi < PEND_N)
		LANE_XT(li)->pend[bi] = WBM_ID_BUSY | (seq & 0xffffu);
}

/* ---- the RXFILL give: pool > ring ----
 * A lane's pool may be deeper than its 1024-entry RXFILL ring (the 6 GHz DL was window-bound at
 * 1023 in flight). A returned buffer goes into the ring only when the EDMA's CONS says a slot
 * is free -- the hardware index, not a software count that could drift into a slot the EDMA has
 * not fetched yet -- and waits in the stash otherwise. */
LANEFN u32 dl_rf_hw_free(const u32 li)
{
	struct lane *const l = &lanes[li];
	u32 cons = tcm_io_read(LANE_RF_CONS_PA(li)) & 0xffffu;

	if (cons >= l->st.rf_ne)
		return 0u;				/* untrusted index: stash, retry next pass */
	return l->st.rf_ne - 1u - ((l->st.dlrfhp - cons) & (l->st.rf_ne - 1u));
}

/* ★ A REFUSED POST ADVANCES NOTHING. The slot at dlrfhp still holds last lap's
 * {buf, size}; moving PROD past it would hand the EDMA that buffer a second time. The refused
 * index is dropped (counted in g_wild_post) -- it named no buffer of this lane's pool. */
LANEFN void dl_rf_post(const u32 li, u32 bi)
{
	struct lane *const l = &lanes[li];

	if (RXFILL_POST_CK(l->cfg.rf_pa, l->st.dlrfhp, l->st.rf_ne,
			   BUFOWN_PROVEN(l->st.idpool + (bi << l->st.idsh)), l->st.rf_bsz,
			   l->st.idpool, l->st.idnbuf, l->st.idsh, g_wild_post)) {
		l->st.dlrfhp++; l->st.idrec++; l->st.rf_free--;
	}
}

LANEFN void dl_rf_give(const u32 li, u32 bi)
{
	struct lane *const l = &lanes[li];

	if (l->st.rf_free == 0u)
		l->st.rf_free = dl_rf_hw_free(li);
	if (l->st.rf_free)
		dl_rf_post(li, bi);
	else if (l->st.stash_n < PEND_N)
		LANE_XT(li)->stash[l->st.stash_n++] = (u16)bi;
}

/* Post stashed buffers into whatever the EDMA has freed since. */
LANEFN void dl_rf_drain(const u32 li)
{
	struct lane *const l = &lanes[li];

	if (!l->st.primed)			/* dlrfhp is not seeded from the live PROD yet */
		return;
	while (l->st.stash_n) {
		if (l->st.rf_free == 0u && (l->st.rf_free = dl_rf_hw_free(li)) == 0u)
			break;
		dl_rf_post(li, LANE_XT(li)->stash[--l->st.stash_n]);
	}
}

/* Drain side: prove the completion at (base, tp) names a buffer of ours that is in flight
 * under the seq its cookie carries; if so, post that buffer back to RXFILL and free its slot.
 * Returns 1 accepted / 0 refused (the refusing clause is counted). */
LANEFN u32 wbm_id_accept(const u32 li, u32 base, u32 tp, volatile u32 *wd, u32 w0)
{
	struct lane *const l = &lanes[li];
	u32 w1 = (wd[0] == 0u) ? tcm_io_read(base + tp * 4u + 4u) : wd[1];
	u32 ck = (w1 >> A11K_REO_INFO1_COOKIE_SH) & A11K_REO_INFO1_COOKIE_MASK;
	u32 bi = (w0 - l->st.idpool) >> l->st.idsh, st = 0u;

	/* Seq 0 is a real frame once every 65536 injects; an all-zero cookie is far more likely
	 * a torn burst (w0 landed, w1 not yet), so take w1 uncached once before deciding. */
	if (ck == 0u) {
		w1 = tcm_io_read(base + tp * 4u + 4u);
		ck = (w1 >> A11K_REO_INFO1_COOKIE_SH) & A11K_REO_INFO1_COOKIE_MASK;
	}
	if (bi < PEND_N)
		st = LANE_XT(li)->pend[bi];
	if ((ck & DL_TX_COOKIE_MARK) == 0u || DL_TX_COOKIE_LANE(ck) != (li & 0x3u)) {
		g_wbm_alien_lane++;
	} else if (bi >= PEND_N) {
		g_wbm_alien_addr++;
	} else if (st == 0u) {
		g_wbm_alien_slot++;
	} else if ((st & 0xffffu) != DL_TX_COOKIE_SEQ(ck)) {
		g_wbm_alien_seq++;
	} else {
		/* PROOF: a foreign completion named this buffer and every clause above passed. */
		LANE_XT(li)->pend[bi] = 0u;
		dl_rf_give(li, bi);
		return 1u;
	}
	g_wbm_lastalien = w1; g_wbm_lastalien0 = w0;
	return 0u;
}

#ifndef WBM_ACCEPT			/* test seam: the classifier test stubs the identity check */
#define WBM_ACCEPT(li, base, tp, wd, w0) wbm_id_accept((li), (base), (tp), (wd), (w0))
#endif

/* Drain up to 256 completions from this lane's WBM ring, bounded by the producer index hp
 * (in words). Classifies each (ok vs err), runs the identity accept, consumes the slot.
 * Returns the number consumed. */
LANEFN u32 wbm_drain(const u32 li, u32 hp)
{
	struct lane *const l = &lanes[li];
	u32 dn = 0;

	/* the slot's word o, re-derived from the lane's .bss at each use: no address held live
	 * across the calls below (the retired frame-lint: the engine frame is callee-save area only) */
	while (dn < 256u) {
		volatile u32 *wd = (volatile u32 *)(l->cfg.wbm_base + l->st.wbm_tp * 4u);
		u32 m, rel, src, st;

		if (l->st.wbm_tp == hp)
			break;					/* caught up with the producer */
		/* One plain invalidate per entry, then cached loads (not a LOCKED sync + invalidate
		 * per completion: up to 256 per pass per worker under CACHE_LOCK would be the
		 * >=3-thread sync hazard at completion rate). The invalidate drops the
		 * line the consume below left resident, so the loads fetch what the WCSS wrote; the
		 * producer barrier is the moveio read of the WBM HP shadow that bounded this drain
		 * (dl_wbm_pass: the WCSS orders the entry before the index), so the words are in DDR. */
		tcm_sync_inv((void *)wd);
		m = wd[0];
		if (m == 0u)
			break;					/* torn burst: wait for the rest of it */
		rel = wd[2];
		src = rel & A11K_WBM_REL_SRC_MASK;
		st  = (src == A11K_WBM_REL_SRC_FW)
			? ((rel >> A11K_WBM_HTT_STATUS_SH) & A11K_WBM_HTT_STATUS_MASK)
			: ((rel >> A11K_WBM_TQM_REASON_SH) & A11K_WBM_TQM_REASON_MASK);
		g_wbm_laststat = rel;
		if (st == 0u) g_wbm_ok++; else g_wbm_err++;
		if (WBM_ACCEPT(li, l->cfg.wbm_base, l->st.wbm_tp, wd, m))
			l->st.dlcompleted++;
		else
			g_wbm_alien++;
		/* consume: marker, cookie AND status, cached stores and one line writeback. The
		 * writeback covers the whole 32-B line, so the entry MUST be exactly one line: with a
		 * ring not 32-B aligned, or entries of another size, the line would hold part of the
		 * NEXT entry, and a copy fetched before the WCSS wrote it would be written back OVER the
		 * fresh completion -- a lost marker, and the drain stops at that slot for good. The host
		 * stages only 8-word entries on a 32-B aligned base (stage_dl_lane refuses the rest). */
		wd[0] = 0u; wd[1] = 0u; wd[2] = 0u; tcm_flush((void *)wd);
		l->st.wbm_tp += l->cfg.wbm_es;
		if (l->st.wbm_tp >= l->cfg.wbm_rsize)
			l->st.wbm_tp = 0u;
		dn++;
	}
	return dn;
}
