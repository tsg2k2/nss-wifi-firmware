// SPDX-License-Identifier: GPL-2.0-only
/* lane_dl.c -- the worker lane: boot publish, config, and the phases of one reap pass. TU
 * fragment; every function is LANEFN (always_inline, lane index a literal after inlining --
 * see lane.h). lane_run.c composes these into the per-lane engine.
 *
 * Fixed design: ring reads/writes and counter publishes are uncached moveio; the config
 * barrier waits for every worker before any of them reaps; the TCL doorbell rings every
 * DL_TCL_DB_EVERY frames; idle lanes suspend off the bus until tid0's tick. */

/* The per-pass hot-path stage marker (mbox dl_phase, read by nss_peek peekphase to localise a
 * silent hang). DIAG and location-crumb builds only: production does not need its five uncached
 * writes per pass (a posted doorbell is completed by crt.S tcm_io_write_posted's read-back, not
 * by a later moveio). */
#if NSS_DIAG
#define DL_PHASE(li, code)	mb_pub_io(dl_phase, ((li) << 24) | (code))
#elif FW_LOC_CRUMBS
/* the location-crumb blobs: one shared TCM copy, a movei + call per site (fetchable TCM is scarce) */
static __attribute__((section(".tcmtext"), noinline)) void dl_phase_pub(u32 v)
{
	mb_pub_io(dl_phase, v);
}
#define DL_PHASE(li, code)	dl_phase_pub(((li) << 24) | (code))
#else
#define DL_PHASE(li, code)	((void)(li), (void)(code))
#endif

/* RXDESC word1 bit 30 (qca_edma.h EDMA_RXDESC_MORE): this buffer holds a piece of a frame that continues
 * in the next descriptor. The length field below it (bits 13:0) is this piece's. */
#define DL_RXDESC_MORE		(1u << 30)

/* ---- ring / doorbell helpers (all addresses immediates once li is a literal) ---- */

/* The RXFILL PROD doorbell uses the blocking doorbell primitive (sync/flush the DDR anchor, then a blocking
 * write) -- a bare posted write froze the lane inside the write on silicon. Bounded to the SoC
 * window (an EDMA register): a write the host did not hand over is never issued. */
LANEFN void dl_ring_rxfill(const u32 li)
{
	struct lane *const l = &lanes[li];

	if (mmio_ok(LANE_RF_HP_DB_PA(li))) {
		LOC_CRUMB(0x78u);
		tcm_io_doorbell(LANE_RF_HP_DB_PA(li), l->st.dlrfhp & (l->st.rf_ne - 1u));
		LOC_CRUMB(0x79u);
	}
}

/* Same bound for the RXDESC CONS index and the TCL HP (both bare posted writes: the CONS index
 * publishes nothing the hardware reads from DDR, and the TCL descriptor was written uncached). */
LANEFN void dl_ring_cons(const u32 li)
{
	if (mmio_ok(LANE_CONS_DB_PA(li)))
		tcm_io_write_posted(LANE_CONS_DB_PA(li), lanes[li].st.cons);
}

/* Does the firmware write this lane's TCL head itself? A SoC lane's always (a WCSS
 * register); a PCIe lane's when the host handed it over (db_own), and not while the host holds the
 * BAR (MBF_PCIE_HOLD: the device is about to power down). Decided once at config (fw_tcl). */
static inline u32 dl_fw_tcl(const struct lane *l)
{
	return lane_dbs[l->cfg.li].tcl_mine;	/* fw_tcl, less the hold: set by dl_pcie_hold each pass */
}

/* ★ The firmware's own WBM tail: the blocking doorbell -- sync + flush of the DDR anchor
 * first, so the line writebacks that consumed the entries are in DDR before the WCSS may produce into
 * them again, then a blocking write. Once per pass that drained. Out of line (and, like dl_pcie_hold,
 * in DDR .text: once a pass, and the fetchable TCM has no room): inlined, its condition grew a lane
 * engine's frame (the retired frame-lint). */
LANEFN void dl_batch_end(const u32 li, u32 batch);

/* ★ A LANE WHOSE RADIO IS GONE DRAINS AND DROPS. Its buffers in the dead radio's TCL
 * ring never complete, so its RXFILL ring runs dry -- and the EDMA's one RX engine, holding a frame
 * for this lane's ring, then waits for a fill buffer for good: every RX ring stops, the host's
 * own included (measured: a QCN9074 crash under a 6 GHz flood left the router deaf on its wired
 * ports, RXFILL 2 PROD == CONS, PPE q10 1004 and q0 198 buffers frozen). Once the host marks the
 * radio gone (MBF_LANE_GONE, at its teardown) every frame the EDMA delivers goes straight back to
 * this lane's RXFILL, never to the radio, so the engine always finds a buffer.
 * dl_shed drops up to `max` frames off the head of the RXDESC ring that way; returns how many. */
static __attribute__((noinline)) u32 dl_shed(const u32 li, u32 max)
{
	struct lane *const l = &lanes[li];
	u32 n = 0;

	if (!l->st.primed || !l->st.dl_ne)
		return 0u;
	{	/* bounded by the EDMA's PROD, as every consume is (dl_detect) */
		u32 p = tcm_io_read(LANE_PROD_DB_PA(li)) & 0xffffu;
		u32 avail = p < l->st.dl_ne ? (p - l->st.cons) & (l->st.dl_ne - 1u) : 0u;

		if (max > avail)
			max = avail;
	}
	while (n < max) {
		u32 buf = tcm_io_read(l->cfg.rd_pa + l->st.cons * 8u);

		l->st.cons++; if (l->st.cons >= l->st.dl_ne) l->st.cons = 0; l->st.dlreaped++;
		if (!buf_oob(buf, l->cfg.pool_lo, l->cfg.pool_hi))
			dl_rf_give(li, (buf - l->st.idpool) >> l->st.idsh);
		n++;
	}
	if (n)
		dl_batch_end(li, 0u);			/* RXFILL PROD, then RXDESC CONS; no TCL head */
	return n;
}

/* ★ A DEEP-POOL LANE KEEPS ITS FILL RING STOCKED. A lane blocked on its radio (the
 * in-flight cap) leaves frames in its RXDESC ring, each holding a buffer; once they hold the rest of
 * the pool the RXFILL ring empties and the EDMA's one RX engine waits on it -- every other lane and
 * the host's ring stall too (silicon, a 6 GHz UDP flood: 5 GHz TCP DL 1.40 -> 0.21 Gbit/s). A lane
 * whose pool is no deeper than its fill ring is covered by the EDMA's own RXFILL flow control (the
 * host sets XOFF/XON; the PPE holds that lane's queue and drops there). A deeper pool -- the 6 GHz
 * lane, 2047 buffers on a 1024-entry ring -- is not: its RXDESC ring fills too and, silicon, its
 * fill ring still ran empty in 2 of 3 samples at every XOFF tried (16..384). So such a lane, ending a
 * pass blocked with fewer than DL_FILL_LOW buffers posted, sheds the head of its backlog until
 * DL_FILL_REFILL are: the excess its radio cannot take is dropped by this lane, not by every RX ring
 * of the SoC. Silicon, 5 GHz TCP DL under a 6 GHz UDP flood (alone 1.39 G): no keeper 0.20-0.25 G,
 * LOW/REFILL 64/128 0.64-1.34, 128/256 1.04-1.31, 256/512 1.39-1.40; a 6 GHz TCP DL alone sheds 0-400
 * frames in 10 s at 256/512 (1.41-1.50 G, as without). Only the deep lane checks: the same check on
 * the 5 GHz lane cost it 8 % alone. The frames shed are counted with the lane's CoDel drops
 * (DL_CTR_CODELDROP: dropped at the lane). */
#define DL_FILL_LOW	256u
#define DL_FILL_REFILL	512u
static __attribute__((noinline)) void dl_keep_fill(const u32 li)
{
	struct lane *const l = &lanes[li];
	u32 cons, posted;

	if (!l->st.primed || !l->st.rf_ne || l->st.idnbuf < l->st.rf_ne)
		return;
	if (lane_bls[li].max && (lane_bls[li].fc || lane_bls[li].n < lane_bls[li].max))
		return;			/* the backlog takes the ring's frames (dl_absorb); full, the flow control
					 * leaves the excess to the PPE (dl_bl_config) */
	cons = tcm_io_read(LANE_RF_CONS_PA(li)) & 0xffffu;
	if (cons >= l->st.rf_ne)
		return;					/* untrusted index */
	posted = (l->st.dlrfhp - cons) & (l->st.rf_ne - 1u);
	if (posted < DL_FILL_LOW)
		l->st.cd_drops += dl_shed(li, DL_FILL_REFILL - posted);
}

#ifdef TL_TRACE
/* TEST ONLY (-DTL_TRACE): a per-pass timeline of lane 0 in the unused lane 3's LANEXT stride, 4096
 * records of 8 words: the pass's start (MPTVAL), the lane's cumulative UL reaped / DL reaped /
 * idle ticks / wait ticks / resolved / completed, and blocked | RXDESC cons << 16. Read back with
 * test/memdump (debugfs). Splits a stall between passes into sleep, UL work and DL work. */
static u32 tl_n;
static __attribute__((noinline)) void dl_tl_rec(const u32 li)
{
	const struct lane *const l = &lanes[li];
	u32 r = NSS_RGN_LANEXT_PA + 3u * NSS_LANEXT_STRIDE + (tl_n++ & 4095u) * 32u;

	tcm_io_write(r, nss_timer_rd(NSS_UBI_TIMER_MPTVAL));
	tcm_io_write(r + 4u, l->ul.reaped);
	tcm_io_write(r + 8u, l->st.dlreaped);
	tcm_io_write(r + 12u, l->st.idlet);
	tcm_io_write(r + 16u, l->st.waitt);
	tcm_io_write(r + 20u, l->st.resolved);
	tcm_io_write(r + 24u, l->st.dlcompleted);
	tcm_io_write(r + 28u, l->st.blocked | (l->st.cons << 16));
}
#endif
static __attribute__((noinline)) u32 dl_bl_flush(const u32 li);
static __attribute__((noinline)) void dl_pcie_hold(const u32 li)
{
	struct lane_db *const d = &lane_dbs[li];

#ifdef TL_TRACE
	if (li == 0u)
		dl_tl_rec(li);
#endif
	d->hold = mb_peek_also(pcie_hold, go);	/* this pass writes no PCIe register while set */
	d->gone = (mb_peek_also(lane_gone, go) >> li) & 1u;
	d->tcl_mine = (u32)(d->fw_tcl && !(d->tcl_pcie && d->hold) && !d->gone);
	if (d->gone)
		d->gone_drops += dl_shed(li, ~0u) + (lane_bls[li].n ? dl_bl_flush(li) : 0u);	/* every frame, every pass */
	else if (lanes[li].st.blocked)
		dl_keep_fill(li);
}

static __attribute__((noinline)) void dl_ring_wbm(const u32 li)
{
	const struct lane_db *const d = &lane_dbs[li];
	const struct lane_cfg *const c = &lanes[li].cfg;

	/* not a gone lane's: its radio tore down, and ath11k re-initialises the ring (a radio crash
	 * under the offload): an old tail written into the fresh ring left the recovered radio's TX
	 * completions wedged until a reboot */
	if (d->fw_wbm && !d->gone && !(d->wbm_pcie && d->hold))
		tcm_io_doorbell(c->wbm_tp_pa, lanes[li].st.wbm_tp);
}

/* Publish the lane's TCL head pointer for the host relay (mbox.h DL_PUB_TCLHP): a lane whose
 * TCL head the firmware does not write (dl_fw_tcl: a PCIe BAR the host kept, or held) is rung by the host from this
 * word, so the refusal is by design there, not a lost frame. One uncached DDR write per doorbell
 * point; published in every build so the relay never depends on a variant knob. */
/* A relayed lane's publishes only MARK the host doorbell as wanted; dl_host_flush rings it once,
 * at the end of the pass (before the lane loops or suspends), so the one interrupt per pass
 * covers EVERY word the pass published. Ringing at the first publish instead (the WBM tail,
 * early in the pass) left the TCL head the same pass's consume published later unrung: the radio
 * finished what it had been told and waited, up to the host's 5 ms backstop poll, with up to a
 * whole TCL ring published behind it (measured relay lag avg ~95 descriptors, max 511; the
 * radio idle with work waiting in 38-63 % of samples). The relay interrupt reads both published
 * words and writes the radio's registers at once. */
static inline void dl_ring_host(const u32 li)
{
	struct lane *const l = &lanes[li];

	if (l->cfg.host_relayed)
		l->st.db_rung = 1u;		/* wanted: dl_host_flush rings it at the end of the pass */
}

LANEFN void dl_host_flush(const u32 li)
{
	struct lane *const l = &lanes[li];

	if (l->st.db_rung) {
		NSS_HOST_DOORBELL_RING(NSS_HOST_DOORBELL_RELAY);
		l->st.db_rung = 0u;
	}
}

static inline void dl_pub_tclhp(const u32 li, u32 hp)
{
	tcm_io_write(NSS_BASE + DL_PUB_TCLHP + ((li + 2u) & 0xfu) * 4u, hp);
	dl_ring_host(li);
}

LANEFN void dl_ring_tcl(const u32 li)
{
	struct lane *const l = &lanes[li];
	u32 dbpa = mmio_pa(l->cfg.tr.hp_pa);

	if (dl_fw_tcl(l))
		tcm_io_write_posted(dbpa, l->cfg.tr.hp);	/* posted + read back: complete before the next access */
	else { l->st.baddb++; l->st.lastdb = dbpa; }	/* the relay's (or held): counted, by design */
	dl_pub_tclhp(li, l->cfg.tr.hp);
}

/* Park this lane for good with a reason code the host can read in dl_phase. Cold: out of line in
 * DDR .text, so the fetchable-TCM engine copies do not each carry the loop. */
static __attribute__((noinline)) void dl_park(u32 li, u32 code)
{
	mb_pub_io(dl_phase, (li << 24) | code);
	CRUMB_IO(CRUMB_PHASE2, li + 2u, code);	/* one-shot: the park code, readable by dumppa */
	for (;;)
		nss_suspend();
}

/* Park at CONFIG time. dl_config runs one lane at a time behind cfg_gate, and every
 * lane after this one spins in "wait my turn" until it moves, every lane before it in the barrier:
 * a lane that parks while HOLDING the gate stops the whole firmware -- nothing reaps, nss_pass
 * never moves, and "park one lane loudly" reads on the host as a dead fw. Release it first.
 * Out of line and cold (DDR .text): nothing of it lands in a lane engine's frame. */
static __attribute__((noinline)) void dl_cfg_fail(u32 li, u32 code)
{
	CFG_GATE_RELEASE(li);			/* the next lane may configure; the barrier can complete */
	BC_MARK(li + 2u, BC_PARKED);
	dl_park(li, code);
}

/* ---- boot: say which blob this is, before arming is possible ---- */
LANEFN void dl_publish_build(const u32 li)
{
	*LIVE = 0xCAFE0003u; tcm_flush((void *)LIVE);
	BC_MARK(li + 2u, BC_ENGTOP | (li << 8));
	/* the baked contract hash: the host rigs refuse to arm a blob whose stamp differs */
	MB->abi_stamp.v = NSS_ABI_STAMP; tcm_flush((void *)&MB->abi_stamp.v);
	MB->abi_version.v = NSS_ABI_VERSION; tcm_flush((void *)&MB->abi_version.v);
	/* the build's fixed choices, so a running box says exactly which blob it is */
	MB->fw_build.v = ((u32)LANE_COUNT << 24) | NSS_FWB_SVC_WIFI	/* this blob carries the Wi-Fi datapath service */
		     | NSS_FWB_SUSPEND					/* suspend-driven idle */
		     | NSS_FWB_PERLANE_TID				/* per-lane WiFi TID */
#if NSS_DIAG
		     | NSS_FWB_DIAG					/* DIAG build: the crumb rows are live */
#endif
		     | NSS_FWB_CODEL					/* CoDel on the RXDESC backlog */
		     | (((u32)(DL_IDLE_IO_FIXED) & 0xffu) << 8)
		     | (((u32)(DL_DDRPOLL_FIXED) & 0xffu) << 16);
	tcm_flush((void *)&MB->fw_build.v);
	MB->fw_lanes.v = LANE_COUNT; tcm_flush((void *)&MB->fw_lanes.v);
}

/* ---- config: one lane at a time (the >=3-thread speculative-sync deadlock), then a barrier ---- */
/* ★ THE BACKLOG. A lane at its in-flight cap would otherwise leave frames in its RXDESC ring
 * until the radio took more: the ring (1024) and the pool (1023) were the router's whole buffer for
 * the flow, so a 10 Gbit/s burst from the WAN overran the PPE queue in front of the ring (q8, ~167
 * frames) within a millisecond -- silicon, a 5 GHz TCP downlink: PPE drops == the sender's
 * retransmits, 1.38 vs 1.57 Gbit/s native, whose mac80211 queues hold thousands. A lane whose pool
 * is deeper than its ring + cap now keeps taking frames off the ring while it waits (dl_absorb),
 * so the EDMA keeps the PPE queue drained, and sends them on, oldest first, before anything newer
 * (dl_bl_egress). CoDel judges a backlogged frame by its own arrival stamp, so the backlog stands
 * at the same 5 ms the ring did (for a flow that answers a drop; one that does not fills it). The
 * backlog holds at most the pool less one fill ring, the cap and DL_BL_SPARE, so the stash can always
 * restock the fill ring: a full backlog stops taking, the ring backs up, and the deep-lane keeper
 * (dl_keep_fill) sheds its head -- never an empty fill ring (that stalls the EDMA's one RX engine for
 * every ring). A lane whose fill ring has the EDMA's flow control (NSS_LG_RX_FILL_FC, the SoC's)
 * leaves that excess to the hardware instead: its backlog and in-flight frames together hold the pool
 * less half a ring, so the rest cannot fill the RXDESC ring and the FILL ring is what runs low -- the
 * flow control then holds the lane's PPE queue, which drops there (as measured for the
 * 5 GHz lane). Shed frame by frame instead, the excess cost the shared core enough to take
 * 6 GHz under a 5 GHz flood from 1.5 to 0.5 G. */
#define DL_BL_SPARE	64u
static __attribute__((noinline)) void dl_bl_config(const u32 li)
{
	struct lane *const l = &lanes[li];
	struct lane_bl *const b = &lane_bls[li];
	u32 keep = l->st.rf_ne + l->cfg.cap + DL_BL_SPARE;

	b->hd = 0u; b->n = 0u; b->absorbed = 0u;
	if (b->fc)		/* backlog + in flight: half a ring less than the pool (dl_absorb) */
		keep = l->cfg.cap + l->st.rf_ne / 2u + DL_BL_SPARE <= l->st.idnbuf ? l->st.rf_ne / 2u : ~0u;
	b->max = l->st.idnbuf > keep && l->st.idnbuf <= PEND_N ? l->st.idnbuf - keep : 0u;
}

LANEFN void dl_config(const u32 li)
{
	struct lane *const l = &lanes[li];
	struct lane_cfg *const c = &l->cfg;

	wait_config_ready();
	BC_MARK(li + 2u, BC_CFGREADY);
	{	/* wait my turn: config is serialized by lane (one syncer at a time) */
		u32 gw = 0;

		for (;;) {
			u32 gv = CFG_GATE_READ();

			if (((gw++) & 0xffu) == 0u)
				DIAG_CRUMB(CRUMB_GATE, li + 2u, 0xAA000000u | ((li & 0xffu) << 16) | (gv & 0xffffu));
			if (gv == li) break;
			nss_yield();
		}
		DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x0Fu);
	}
	c->li = li;
	load_lane_cfg(c);				/* per-lane {TCL,WBM} from table[li] (or shared N=1) */
	if (c->unstaged == 2u)				/* staged, but a geometry word was refused */
		dl_cfg_fail(li, 0xfbu);
	if (c->unstaged) {				/* the host armed fewer lanes than LANE_COUNT */
		CFG_GATE_RELEASE(li);			/* release the next lane BEFORE parking */
		BC_MARK(li + 2u, BC_PARKED);
		for (;;) nss_suspend();
	}
	BC_MARK(li + 2u, BC_POSTCFG);
	wbm_bootstrap(li);
	BC_MARK(li + 2u, BC_POSTWBM);
	MB->dl_done.v = 0xD10EF000u | (li & 0xffu); tcm_flush((void *)&MB->dl_done.v);
	l->ul.li = li;
	uplink_load_cfg(&l->ul);			/* one image, both directions */

	/* ring depths: this lane's own geometry first, the shared word only as the N=1 fallback */
	tcm_inv((void *)&MB->dl_nent.v);
	{
		u32 nent = DL_NENT_PICK(c->rx_nent, MB->dl_nent.v);

		if (DL_NENT_OK(nent)) {
			l->st.dl_ne = nent;
			l->st.rf_ne = DL_NENT_PICK(c->rf_nent, nent);
		}
		for (l->st.cd_sh = 0u; (CD_TS_N << l->st.cd_sh) < l->st.dl_ne; l->st.cd_sh++) ;
	}
	tcm_inv((void *)&MB->dl_rf_bufsz.v);
	{
		u32 b = MB->dl_rf_bufsz.v;

		if (b >= 0x100u && b <= 0x3fffu)
			l->st.rf_bsz = b;
	}
	/* the pool window: pend[]'s key and the bound on every RXFILL post */
	l->st.idpool = c->pool_base ? c->pool_base : c->pool_lo;
	l->st.idnbuf = c->pool_nbuf;
	c->tr.pool_lo = l->st.idpool;
	c->tr.pool_hi = l->st.idnbuf ? (l->st.idpool + (l->st.idnbuf * l->st.rf_bsz)) : 0u;
	/* the window is a host-written base like the rings' (lane_geom_ok): in DRAM end to end, no
	 * wrap -- it keys pend[] and bounds every RXFILL post, so a wild one is a wild DMA target */
	if (l->st.idnbuf && (c->tr.pool_hi <= l->st.idpool || !dram_ok(l->st.idpool) ||
			     !dram_ok(c->tr.pool_hi - 1u))) {
		g_geom_refused++;
		dl_cfg_fail(li, 0xfau);
	}
	/* ★ ADMIT BY THE LANE'S OWN WINDOW. dl_consume's buf_oob used the mailbox's
	 * dl_pool_lo/hi, the UNION of every lane's pool, while the RXFILL post refuses by this lane's
	 * own window: a neighbour lane's buffer was egressed and tracked, then refused at the post.
	 * With the lane window published, the admission is the post's window. */
	if (c->tr.pool_hi) {
		c->pool_lo = c->tr.pool_lo;
		c->pool_hi = c->tr.pool_hi;
	}
	for (l->st.idsh = 0u; (1u << l->st.idsh) < l->st.rf_bsz; l->st.idsh++) ;
	if ((1u << l->st.idsh) != l->st.rf_bsz)	/* a non-power-of-two stride would key the wrong buffer */
		dl_cfg_fail(li, 0xfdu);
	/* the reap's length bound (jumbo backstop): the payload room of one buffer, +1 for a >= test;
	 * a buffer with no room at all disables the bound rather than reject every frame */
	l->st.dlroom = l->st.rf_bsz > c->dl_ph ? l->st.rf_bsz - c->dl_ph + 1u : 0xffffffffu;
	l->st.dlmax = l->st.dlroom;
	/* pool > ring: the host prefilled buffers [0, rf_ne-1) and left the rest to the stash */
	l->st.rf_free = 0u; l->st.stash_n = 0u;
	if (l->st.idnbuf > l->st.rf_ne - 1u && l->st.idnbuf <= PEND_N) {
		u32 k;

		for (k = l->st.rf_ne - 1u; k < l->st.idnbuf; k++)
			LANE_XT(li)->stash[l->st.stash_n++] = (u16)k;
	}
	if (c->cap >= PEND_N && c->wbm_base)		/* pend[] backlog == inflight <= cap */
		c->cap = PEND_N - 1u;
	l->st.cap_live = c->cap;
	dl_bl_config(li);
	/* the shipping arm: WBM completions + in-flight cap must be armed, else park loudly */
	if (!(c->wbm_base && c->wbm_rsize && c->cap))
		dl_cfg_fail(li, 0xfeu);
	DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x31u);
	{	/*
		 * THE RING IS WHERE THE EDMA HAS IT. The host places it (its DDR block, or one of its
		 * IMEM carves under nss-wifi dl_imem) and programs the base; the lane adopts that base
		 * instead of computing its own. Anything but one of its carves parks the lane: a ring
		 * the lane and the EDMA disagree on starves RXFILL until the EDMA DMAs wild and locks
		 * the AXI. The depth must fit the carve named, too: only the deep IMEM carve holds more
		 * than NSS_DL_NENT_MAX rows (the DDR page has its counters at +0x4000 and the RXFILL
		 * ring at +0x6000; the small IMEM carve its RXFILL ring at +0x2000).
		 */
		u32 ba = tcm_io_read(LANE_RXDESC_BA_PA(li));

		if (ba != LANE_RING_PA(li) && ba != LANE_RING_IMEM_PA(li) &&
		    !(li < NSS_IMEM_DEEP_LANES && ba == LANE_RING_IMEM_DEEP_PA(li)))
			dl_cfg_fail(li, 0xf9u);
		if (l->st.dl_ne > NSS_DL_NENT_MAX && ba != LANE_RING_IMEM_DEEP_PA(li))
			dl_cfg_fail(li, 0xf9u);
		c->rd_pa = ba;
		ba = tcm_io_read(LANE_RF_BA_PA(li));	/* the RXFILL ring the same way (park 0xf8) */
		if (ba != LANE_RFB_PA(li) && ba != LANE_RF_IMEM_PA(li) &&
		    !(li < NSS_IMEM_DEEP_LANES && ba == LANE_RF_IMEM_DEEP_PA(li)))
			dl_cfg_fail(li, 0xf8u);
		if (l->st.rf_ne > NSS_DL_NENT_MAX && ba != LANE_RF_IMEM_DEEP_PA(li))
			dl_cfg_fail(li, 0xf8u);
		c->rf_pa = ba;
	}
	{	/* consume from the EDMA's real PROD (it survives re-arms), published by the host */
		u32 seed;

		DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x33u);
		seed = tcm_io_read(LANE_CTR_PA(li) + DL_CTR_CONSSEED);
		DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x35u);
		if (seed && seed < l->st.dl_ne)
			l->st.cons = seed;
	}
	DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x32u);
	l->st.bc3 = 0; l->st.loopk_acc = 0; l->st.dlreaped = 0; l->st.dlrfhp = 0; l->st.ld = 0;
	l->st.resolved = 0; l->st.throttled = 0; l->st.missed = 0; l->st.dlbadbuf = 0; l->st.lastbad = 0;
	l->st.lc = 0; l->st.hb = 0; l->st.baddb = 0; l->st.lastdb = 0; l->st.tclfull = 0;
	l->st.dlsplit = 0;
	l->st.ul_go_prev = 0;
	l->st.goack = 0xffffffffu;			/* nothing acked yet: the first pass publishes */
	BC_MARK(li + 2u, BC_CFGLOADED);
	{	/* serialized priming probe: what this lane's ring slot 0 and doorbells read, before concurrency */
		u32 p0_pa = c->rd_pa;

		DIAG_CRUMB(CRUMB_PRIME_A,  li + 2u, p0_pa);
		DIAG_CRUMB(CRUMB_PRIME_C,  li + 2u, tcm_io_read(p0_pa));
		DIAG_CRUMB(CRUMB_PRIME_IO, li + 2u, tcm_io_read(p0_pa));
		DIAG_CRUMB(CRUMB_PRIME_K,  li + 2u, ((c->wbm_base ? 1u : 0u) << 16) | ((c->cap & 0xffu) << 24));
		DIAG_CRUMB(CRUMB_PRIME_R,  li + 2u, tcm_io_read(LANE_RF_HP_DB_PA(li)));
		DIAG_CRUMB(CRUMB_PRIME_P,  li + 2u, tcm_io_read(LANE_PROD_DB_PA(li)));
	}
	CFG_GATE_RELEASE_LIVE(li);			/* this lane runs: it gets a share of the REO rings */
	DIAG_CRUMB(CRUMB_GATE, li + 2u, 0xBB000000u | (CFG_GATE_READ() & 0xffffu));
	{	/* barrier: no lane reaps until EVERY worker finished config. A plain cached read of
		 * the gate (shared PIPT cache) + a rare invalidate: a spinning lane must not be a
		 * cache-op source next to a still-configuring sibling. */
		u32 bw = 0;

		for (;;) {
			if ((bw & 0x3fu) == 0u)
				tcm_inv((void *)&cfg_gate);
			if (CFG_GATE_READ() >= NSS_NWORKERS) break;
			if ((bw++ & 0xffffu) == 0u)
				DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x40u | (CFG_GATE_READ() & 0xffu));
		}
		DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x50u);
	}
	uplink_assign_reo(&l->ul);			/* every worker has run or parked: CFG_LIVE() is final */
	/* touch ONLY this lane's wake bit: int_stat0 and the masks are global */
	DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x51u);
	nss_int_clr_banks(NSS_LANE_CLR0(li));
	DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x52u);
	nss_int_mask0(NSS_LANE_WAKE_BIT(li));
	DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x53u);
	nss_int_mask123_z();
	DIAG_CRUMB(CRUMB_CFGX, li + 2u, 0x54u);
}

/* Publish a changed GO ack (rare: once per grant/revoke). Out of line: one copy in DDR .text. */
static __attribute__((noinline)) void dl_goack(struct lane *l, u32 li, u32 go)
{
	CRUMB_IO(DL_PUB_GOACK, li + 2u, go);
	l->st.goack = go;
}

/* The shared refill cursor could not be seeded RF_SEED_DEAD_N times in a row: every
 * recycle is being dropped. Stop this lane's uplink for good -- n_reo = 0 (UL_CTR_NREO reads 0 at
 * once) and a one-shot 0xfa in the lane's PHASE2 row -- instead of draining the pool silently.
 * The downlink keeps running. Cold, out of line. */
static __attribute__((noinline)) void ul_park_seed_dead(struct ulane *u)
{
	u->n_reo = 0u;
	tcm_io_write(LANE_CTR_PA(u->li) + UL_CTR_NREO, 0u);
	CRUMB_IO(CRUMB_PHASE2, u->li + 2u, 0xfau);
}

/* ---- pass phase 1: uplink reap, only while the host has granted the REO rings ---- */
static __attribute__((noinline)) void dl_test_park(const u32 li);

LANEFN void dl_ul_pass(const u32 li)
{
	struct lane *const l = &lanes[li];

	u32 ul_go;

	l->st.ulwork = 0u;
	/* ★ GO ACK. Every running lane reads GO at the top of each pass -- also a lane
	 * with no REO rings -- and echoes a CHANGED value to its DL_PUB_GOACK row before acting on
	 * it. The previous pass (the one that ran under the old GO) has finished by now, so an ack
	 * of 0 tells the host's quiesce that no reap, REO TP publish or refill doorbell of this lane
	 * is still in flight. nss_pass cannot say that: it is published whatever GO is.
	 * ★ EVERY lane takes the bare invalidating read: mb_rd would be a locked
	 * sync + flush per pass on each reaping lane -- three workers issuing it every pass is the
	 * >=3-thread speculative-sync hazard tid0 was scrubbed of. The fw never stores to the GO line
	 * (line-lint), so the invalidate drops a clean line and the load fetches DDR truth; the only
	 * cost is that the host's GO write may land a pass later, and the ack protocol is unchanged
	 * by that: the ack is written when the lane first SEES a new GO, and the pass that ran under
	 * the old value has finished by then (the host's quiesce waits on the ack, >= 5 ms). */
	ul_go = mb_peek(go);
	dl_pcie_hold(li);			/* MBF_PCIE_HOLD, from the line the GO read fetched */
	if (mb_peek_also(test_park, go) & (1u << li))
		dl_test_park(li);		/* TEST: the host lane watchdog's fault injection */
	if (ul_go != l->st.goack)
		dl_goack(l, li, ul_go);
	if (ul_go != MB_GO_GRANT) {
		u32 sd = mb_peek_also(shutdown, go);

		if (sd && sd != l->st.sd_seq) {
			lane_shutdown(li, &l->ul, sd);
			l->st.sd_seq = sd;
		}
	}
	if (g_rf_seed_dead && l->ul.n_reo)
		ul_park_seed_dead(&l->ul);		/* the refill seed is refused for good */
	if (!l->ul.n_reo)
		return;
	{
		if (ul_go == MB_GO_GRANT) {
			if (l->st.ul_go_prev != MB_GO_GRANT) {
				ul_refill_grant();		/* the refill rings are ours again */
				ulane_seed_tp(&l->ul);		/* fresh grant: skip the native-consumed backlog */
			}
			l->st.ulwork = uplink_reap_pass(&l->ul);	/* every pass, idle or not */
		}
		else {
			if (l->st.ul_go_prev == MB_GO_GRANT)
				ul_refill_invalidate();	/* revoked: the host owns the refill HP until the next grant */
			if (l->ul.inj_head != l->ul.completed && !l->st.sd_seq)
				ul_infl_retire(&l->ul);	/* the last grant's injects, as the EDMA completes them */
		}
		l->st.ul_go_prev = ul_go;
	}
}

/* ---- pass phase 2: drain TX completions, recycle what they name, ring RXFILL PROD ---- */
/* Returns the completions drained (0 when the ring is not configured). */
/* ★ AIRTIME QUEUE LIMIT . cap_live, the in-flight cap in force, follows
 * how long a frame waits in the radio: the time from a batch's handoff to the completion of its
 * last frame (one sample at a time, taken at a batch end and closed when the completions pass it).
 * CoDel's rule, not a per-sample one: a queue is STANDING when even the least wait of a whole
 * interval (AQL_INTERVAL_MPT) is over the target -- then the cap shrinks by an eighth; when the
 * least wait was under half the target and the lane was blocked at the cap in that interval, it
 * grows by AQL_STEP. Within [AQL_FLOOR, the configured cap]: the configured cap is a ceiling.
 * Measured (6 GHz): a fixed 1023 left the radio short of frames under a full queue
 * and stood 10-25 ms of loaded RTT; per-sample control at a 5 ms target cost 10 % capacity, at
 * 8 ms it bloated TCP to 40 ms. Out of line, once per batch / pass: nothing in the per-frame path. */
#ifndef AQL_TARGET_US
#define AQL_TARGET_US		5000u		/* the radio sojourn target (build-time: -DAQL_TARGET_US=) */
#endif
#define AQL_TARGET_MPT		(AQL_TARGET_US * 25u)	/* in 25 MHz MPT ticks */
#define AQL_INTERVAL_MPT	2500000u	/* 100 ms */
#define AQL_FLOOR		256u
#define AQL_STEP		64u
/* ★ THE LANE'S PROFILE, LIVE (ABI 3.8, NSS_CAP_LIVE_TUNE). The host's nss_lane_tune entry for this
 * lane: each field taken when in range, else the image's default (the carve is zeroed at load).
 * Uncached reads, once per airtime-limit interval (100 ms): nothing in the per-frame path. */
static __attribute__((noinline)) void dl_tune(const u32 li)
{
	struct lane *const l = &lanes[li];
	u32 a = tcm_io_read(NSS_LANE_TUNE_PA(li) + NSS_OFF(nss_lane_tune, aql_us));
	u32 d = tcm_io_read(NSS_LANE_TUNE_PA(li) + NSS_OFF(nss_lane_tune, codel_us));
	u32 c = tcm_io_read(NSS_LANE_TUNE_PA(li) + NSS_OFF(nss_lane_tune, cap));
	u32 t = tcm_io_read(NSS_LANE_TUNE_PA(li) + NSS_OFF(nss_lane_tune, sparse_tid));

	/* 0 = the image's default, resolved where each is used */
	l->st.aql_tgt = a >= NSS_LANE_TUNE_MIN_US && a <= NSS_LANE_TUNE_MAX_US ? a * 25u : 0u;
	l->st.cd_tgt = d >= NSS_LANE_TUNE_MIN_US && d <= NSS_LANE_TUNE_MAX_US ? d * 25u : 0u;
	l->st.cap_top = c >= NSS_LANE_TUNE_CAP_MIN && c <= l->cfg.cap ? c : 0u;
	l->st.sparse_tid = t <= 7u ? t : 0u;
}

/* One frame in AQL_PEER_EVERY marks its destination in aql_peers[] (two uncached reads, out of
 * line). Group addresses are no client. The set uses dl_vc_pick's fold of the NIC bytes 3..5. */
#ifndef CD_TARGET_US
#define CD_TARGET_US	2500u		/* the lane CoDel default (see cd_seen); defined here for dl_aql_end */
#endif
#define AQL_PEER_EVERY		16u
#define AQL_PEERS_MAX		4u
static __attribute__((noinline)) void dl_aql_peer(const u32 li, const u32 fpa)
{
	u32 w0 = tcm_io_read(fpa & ~3u), w1 = tcm_io_read((fpa & ~3u) + 4u), lo, hi, x;

	if (fpa & 2u) {			/* [x x b0 b1] [b2 b3 b4 b5] */
		lo = (w0 >> 16) | (w1 << 16);
		hi = w1 >> 16;
	} else {			/* [b0 b1 b2 b3] [b4 b5 x x] */
		lo = w0;
		hi = w1 & 0xffffu;
	}
	if (lo & 1u)
		return;
	x = (lo >> 24) | (hi << 8);
	aql_peers[li] |= 1u << ((x ^ (x >> 5) ^ (x >> 10) ^ (x >> 15) ^ (x >> 20)) & 31u);
}

static __attribute__((noinline)) void dl_aql_start(const u32 li)
{
	g_dl_hot = DL_HOT_TICKS;		/* tid0 ticks fast while the downlink runs (nss_hmt_engines.c) */
	if (aql_t0[li])
		return;				/* one sample open at a time */
	aql_seq[li] = lanes[li].st.resolved;
	aql_t0[li] = nss_timer_rd(NSS_UBI_TIMER_MPTVAL) | 1u;
}

static __attribute__((noinline)) void dl_aql_end(const u32 li)
{
	struct lane *const l = &lanes[li];
	u32 now, soj, cap, top, floor, tgt;

	if (!aql_t0[li] || (s32)(l->st.dlcompleted - aql_seq[li]) < 0)
		return;				/* no sample, or its frame is not completed yet */
	now = nss_timer_rd(NSS_UBI_TIMER_MPTVAL);
	soj = now - aql_t0[li];
	aql_t0[li] = 0u;
	aql_soj[li] = soj;
	if (!aql_win0[li]) {			/* the first sample opens the first interval */
		aql_win0[li] = now | 1u;
		aql_min[li] = soj;
		aql_blk[li] = l->st.blocked;
		return;
	}
	if (soj < aql_min[li])
		aql_min[li] = soj;
	aql_blk[li] |= l->st.blocked;
	if (now - aql_win0[li] < AQL_INTERVAL_MPT)
		return;
	dl_tune(li);				/* the host's profile: this interval's targets and ceiling */
	top = l->st.cap_top ? l->st.cap_top : l->cfg.cap;
	floor = top < AQL_FLOOR ? top : AQL_FLOOR;
	tgt = l->st.aql_tgt ? l->st.aql_tgt : AQL_TARGET_MPT;
	/*
	 * The target is per client, as mac80211's airtime limit is per station: the radio serves
	 * the clients in turn, so a frame also waits through the others' transmissions and the
	 * lane's sojourn grows with the clients served. One target for the lane halved each of
	 * two clients' depth (shorter aggregates: -30 % total). Scale it by the
	 * clients seen in the interval, at most AQL_PEERS_MAX.
	 */
	{
		u32 p = aql_peers[li], n = 0u;

		for (; p; p &= p - 1u)
			n++;
		aql_peers[li] = 0u;
		if (n > AQL_PEERS_MAX)
			n = AQL_PEERS_MAX;
		if (n > 1u) {
			tgt *= n;
			/* and the lane's CoDel target, which the same turn-taking stretches: at
			 * one target for the lane, two clients' TCP saw ~13 drops a second */
			l->st.cd_tgt = (l->st.cd_tgt ? l->st.cd_tgt : CD_TARGET_US * 25u) * n;
		}
	}
	cap = l->st.cap_live;
	if (aql_min[li] > tgt)
		cap -= cap / 8u;
	else if (aql_blk[li] && aql_min[li] < tgt / 2u)
		cap += AQL_STEP;
	if (cap > top)
		cap = top;
	if (cap < floor)
		cap = floor;
	l->st.cap_live = cap;
	aql_win0[li] = now | 1u;		/* the next interval */
	aql_min[li] = 0xffffffffu;
	aql_blk[li] = 0u;
}

LANEFN u32 dl_wbm_pass(const u32 li)
{
	struct lane *const l = &lanes[li];
	struct lane_cfg *const c = &l->cfg;
	u32 dn, whp;

	if (l->st.it < 64u || (l->st.it & 0x3ffu) == 0u)
		DIAG_CRUMB(CRUMB_WBM, li + 2u, (c->wbm_rsize & 0xffffu) | ((c->wbm_base ? 1u : 0u) << 16)
					  | ((c->wbm_desc ? 1u : 0u) << 17) | ((c->wbm_es & 0xffu) << 24));
	if ((l->st.it < 64u || (l->st.it & 0xffu) == 0u) && c->wbm_hp_pa)
		DIAG_CRUMB(CRUMB_WBMPROD, li + 2u, tcm_io_read(c->wbm_hp_pa));
	if (!(c->wbm_desc && c->wbm_base && c->wbm_rsize))
		return 0u;
	/* a gone lane's ring is not ours: ath11k frees it, and the memory is soon a ring of the
	 * restarted radio. The drain zeroes each entry it consumes, and its bound, the HP shadow,
	 * is the new ring's: it wiped live entries, and the radio firmware died of a bus error */
	if (lane_dbs[li].gone)
		return 0u;
	/* the producer index bounds the drain; an untrustworthy HP disables the bound (never stalls) */
	whp = c->wbm_hp_pa ? tcm_io_read(c->wbm_hp_pa) : c->wbm_rsize;
	if (whp >= c->wbm_rsize)
		whp = c->wbm_rsize;
	LOC_CRUMB(0x80u);
	dn = wbm_drain(li, whp);
	LOC_CRUMB(0x81u);
	DIAG_CRUMB(CRUMB_PHASE2, li + 2u, 0x05u | (l->st.it << 8));
	if (dn) {	/* the host TP relay reads this row: a publish, not a crumb (mbox.h DL_PUB_WBMTP) */
		tcm_io_write(NSS_BASE + DL_PUB_WBMTP + ((li + 2u) & 0xfu) * 4u, l->st.wbm_tp);
		dl_ring_wbm(li);
		dl_ring_host(li);
		dl_aql_end(li);
	}
	DIAG_CRUMB(CRUMB_PHASE2, li + 2u, 0x0au | (l->st.it << 8));
	if (l->st.stash_n)
		dl_rf_drain(li);			/* slots the EDMA freed since: post stashed buffers */
	if (dn || l->st.idrec) {
		/* the accept hook already wrote each buffer's RXFILL slot; publish them */
		u32 rec = l->st.idrec;

		l->st.idrec = 0u;
		DIAG_CRUMB(CRUMB_PHASE2, li + 2u, 0x0bu | (l->st.it << 8));
		DIAG_CRUMB(CRUMB_PHASE2, li + 2u, 0x0cu | (l->st.it << 8));	/* the 0x0c/0x0d bracket around the doorbell */
		if (rec) {
#if NSS_DIAG
			/* the traced primitive leaves 0xc1/0xc2/0xc3 in this crumb word after lock /
			 * sync+flush / the write, naming the blocking point of a freeze */
			if (mmio_ok(LANE_RF_HP_DB_PA(li)))
				tcm_io_doorbell_tr(LANE_RF_HP_DB_PA(li), l->st.dlrfhp & (l->st.rf_ne - 1u),
						   NSS_BASE + CRUMB_PHASE2 + ((li + 2u) & 0xfu) * 4u);
#else
			dl_ring_rxfill(li);
#endif
		}
		DIAG_CRUMB(CRUMB_PHASE2, li + 2u, 0x0du | (l->st.it << 8));
		DIAG_CRUMB(CRUMB_PHASE2, li + 2u, 0x06u | (l->st.it << 8));
	}
	return dn;
}

/* ---- pass phase 3: detect -- how many descriptors the EDMA has produced past cons ----
 * ★ BY THE HARDWARE INDEX. Detecting presence as word 0 != 0 at cons would need every consume to
 * zero the slot again (two uncached writes per frame). The EDMA writes the descriptor before it
 * moves PROD: on hardware no slot below a PROD read was ever missing its word 0 in ~12 M frames
 * over the full test matrix. So one PROD read per pass
 * bounds this pass's consume (dl_consume, dl_absorb, cd_stamp) and nothing is written back.
 * Once per pass, not per spin: a per-iteration MMIO PROD read floods the AXI bus. An
 * index outside the ring is taken as nothing produced and counted in `missed`. */
LANEFN u32 dl_detect(const u32 li)
{
	struct lane *const l = &lanes[li];
	u32 p = tcm_io_read(LANE_PROD_DB_PA(li)) & 0xffffu;

	if (p >= l->st.dl_ne) {
		l->st.missed++;
		p = l->st.cons;
	}
	l->st.dl_prod = p;
	return (p - l->st.cons) & (l->st.dl_ne - 1u);
}

/* ---- PER-FRAME VDEV ----
 * A lane transmits with ONE AP's TCL context (its lanevif). Every AP of the radio can share the
 * lane -- but only if each frame names its PEER's vdev: silicon, 2.4 GHz with an open and a WPA2
 * AP, every frame for the other AP's client completed with a TX error, whichever of the two the
 * lane was bound to (a 5 GHz guest on the WPA2 AP's context happened to work). So when the
 * lane's radio has more than one AP, each frame's dst MAC picks the TCL info0/info3 words of its
 * peer's vdev from a small cache, filled from the PEER (mac -> vdev) and TDEV (vdev -> context)
 * tables ath11k publishes, and flushed when either table's generation moves (a client that
 * joined another AP, an AP added or removed). With one AP the override is that AP's current
 * entry (dl_vc_check), so a re-created vdev is followed too. One radio's lane never serves
 * another radio. */

/* DDR .text: rare. Refresh the generations; flush on a change; recount the radio's APs.
 * The tables are host-written (ath11k): every word is read through an invalidate. */
static __attribute__((noinline)) void dl_vc_check(struct lane_cfg *c)
{
	u32 gp, gv, k, e, n;

	/* A cleared magic is ath11k REWRITING a table: keep the cache and the multi-AP
	 * state as they are and look again next time. Dropping them sent every frame on the lane's
	 * own vdev -- a TX error for each client of the other AP -- for ~20k frames per peer join or
	 * leave. The cache is flushed only below, on a settled generation change. */
	if (mb_peek_pa(c->lpeer + NSS_OFF(nss_peer_tbl, magic)) != PEER_MAGIC)
		return;
	/* TDEV's gen is a seqlock (odd = write in progress; tdev_gen folds a cleared magic into it).
	 * PEER's is not: ath11k bumps it once per republish and marks the rewrite by clearing the
	 * magic (checked above) -- testing its parity stalled the check on every other republish. */
	gv = tdev_gen(c->lvdev);
	if (gv == TDEV_TORN)
		return;
	gp = mb_peek_pa(c->lpeer + NSS_OFF(nss_peer_tbl, gen));
	if (gp == c->vc_gp && gv == c->vc_gv)
		return;
	for (k = 0; k < 2u * VC_SETS; k++)
		c->vc[k][1] = 0u;
	c->vc_mru = 0u;
	n = tdev_scan(c->lvdev, c->tr.lmac, TDEV_ANY, &e);
	c->vc_multi = n > 1u;
	if (!c->vc_multi)
		c->tr.w3o = 0u;
	if (n == 1u) {
		/* The radio's one AP: its CURRENT context from the table, as the override every
		 * frame takes, not the arm-time snapshot in c->tr -- a `wifi reload` deletes the
		 * vdev (ath11k retires its entry) and creates it again with new words, and the
		 * snapshot would transmit for a vdev that no longer exists. The entry's words and
		 * the scan must come from one settled table: on a moved generation the override
		 * stays off for this frame and the next check runs the scan again. */
		u32 t[8];

		a11k_tcl_template(t, c->tr.rbm, mb_peek_pa(e + NSS_OFF(nss_tdev_entry, tcl_metadata)),
				  mb_peek_pa(e + NSS_OFF(nss_tdev_entry, search)),
				  mb_peek_pa(e + NSS_OFF(nss_tdev_entry, ast)), c->tr.lmac, c->tr.tid);
		if (tdev_gen(c->lvdev) != gv) {
			c->vc_gv = 0xffffffffu;		/* odd: never settled -> look again */
			c->vc_gp = gp;
			return;
		}
		c->tr.w3o = t[3];
		c->tr.w6o = t[6];
	}
	c->vc_gp = gp;
	c->vc_gv = gv;
}

/* DDR .text: once per new dst MAC per generation. Resolve it and cache the answer, a miss
 * included (info0 0 = the lane's own context), so an unknown MAC costs one scan, not one per frame.
 * struct nss_peer_entry / struct nss_tdev_entry: the layouts nss_peek and ath11k 952 share. */
static __attribute__((noinline)) void dl_vc_fill(struct lane_cfg *c, u32 k, u32 lo, u32 hi)
{
	u32 n, i, e, vdev = 0xffffffffu, w3 = 0u, w6 = 0u;
	u32 t[8];
	/* ★ SEQLOCK THE SCAN: both generations before, both after. A table rewritten
	 * under the scan (a gen that moved, TDEV's odd in-progress gen or cleared magic, or PEER's
	 * cleared magic) would cache a torn answer until the next flush; such a fill is discarded and
	 * this one frame goes out on the lane's own context. */
	u32 gp0 = mb_peek_pa(c->lpeer + NSS_OFF(nss_peer_tbl, gen)), gv0 = tdev_gen(c->lvdev);

	if (gv0 == TDEV_TORN || mb_peek_pa(c->lpeer + NSS_OFF(nss_peer_tbl, magic)) != PEER_MAGIC)
		goto torn;
	n = mb_peek_pa(c->lpeer + NSS_OFF(nss_peer_tbl, count)); if (n > PEER_MAX) n = PEER_MAX;
	for (i = 0; i < n; i++) {
		e = c->lpeer + NSS_OFF(nss_peer_tbl, e) + i * (u32)sizeof(struct nss_peer_entry);
		if (mb_peek_pa(e + NSS_OFF(nss_peer_entry, lo)) == lo) {
			u32 w1 = mb_peek_pa(e + NSS_OFF(nss_peer_entry, hi));

			if ((w1 & 0xffffu) == hi) {
				vdev = (w1 >> NSS_PEER_W1_VDEV_SH) & 0xffu;
				break;
			}
		}
	}
	/* ★ A MAC NO VDEV OF THIS RADIO HAS AS A PEER IS UPSTREAM. On a repeater radio
	 * (an AP and a station) a frame for the station's upstream carries the next hop's MAC, which
	 * is no peer here (the station's one peer is the AP's BSSID), so it took the lane's own
	 * context -- the AP's whenever the arm bound the lane to the AP: the routed uplink of every
	 * AP client went out to nobody (0 bits/s; ping, excepted, still worked). It is the station's,
	 * when the radio has an associated one; without one the lane's own context as before. */
	if (vdev == 0xffffffffu)
		e = tdev_sta(c->lvdev, c->tr.lmac);
	else if (!tdev_scan(c->lvdev, c->tr.lmac, vdev, &e))
		e = 0u;
	if (e) {
		a11k_tcl_template(t, c->tr.rbm, mb_peek_pa(e + NSS_OFF(nss_tdev_entry, tcl_metadata)),
				  mb_peek_pa(e + NSS_OFF(nss_tdev_entry, search)),
				  mb_peek_pa(e + NSS_OFF(nss_tdev_entry, ast)), c->tr.lmac,
				  c->tr.tid);
		w3 = t[3];
		w6 = t[6];
	}
	if (mb_peek_pa(c->lpeer + NSS_OFF(nss_peer_tbl, gen)) != gp0 || tdev_gen(c->lvdev) != gv0 ||
	    mb_peek_pa(c->lpeer + NSS_OFF(nss_peer_tbl, magic)) != PEER_MAGIC)
		goto torn;
	c->vc[k][0] = lo;
	c->vc[k][2] = w3;
	c->vc[k][3] = w6;
	c->vc[k][1] = hi | 0x80000000u;
	c->vc_fills++;
	c->vc_lastw3 = w3;
	c->vc_lastmac = lo;
	c->tr.w3o = w3;
	c->tr.w6o = w6;
	return;
torn:
	c->tr.w3o = 0u;
	c->tr.w6o = 0u;
}

/* TCM: per frame on a multi-AP radio. The dst MAC is the frame's first six bytes, read uncached
 * (moveio, little-endian words like strip_vlan's TPID read): two reads, no cache op. The frame
 * start is 2-aligned.
 * ★ 2-WAY, 32 SETS, HASHED ON THE NIC BYTES. A cache of 16 direct-mapped
 * entries keyed on (b0 ^ b2 ^ b4) & 15 -- two OUI bytes and one nibble of the NIC part, so clients
 * of one vendor collide far more often than 1/16, and two hot clients in one slot refill it on
 * EVERY frame (a PEER + TDEV scan, ~300 uncached-line fetches, per frame). So the set is a fold of
 * bytes 3..5 (the NIC-specific part), two ways per set, least-recently-used way replaced. The cache
 * lives in the lane's DDR .bss (struct lane): 1 KB per lane, fw-private, cached loads. */
DLTCM static void dl_vc_pick(struct lane_cfg *c, u32 fpa)
{
	u32 w0 = tcm_io_read(fpa & ~3u), w1 = tcm_io_read((fpa & ~3u) + 4u), lo, hi, x, set, k;

	if (fpa & 2u) {			/* [x x b0 b1] [b2 b3 b4 b5] */
		lo = (w0 >> 16) | (w1 << 16);
		hi = w1 >> 16;
	} else {			/* [b0 b1 b2 b3] [b4 b5 x x] */
		lo = w0;
		hi = w1 & 0xffffu;
	}
	x = (lo >> 24) | (hi << 8);		/* bytes 3..5 */
	set = (x ^ (x >> 5) ^ (x >> 10) ^ (x >> 15) ^ (x >> 20)) & (VC_SETS - 1u);
	k = set * 2u;
	if (c->vc[k + 1u][1] == (hi | 0x80000000u) && c->vc[k + 1u][0] == lo) {
		k++;
	} else if (!(c->vc[k][1] == (hi | 0x80000000u) && c->vc[k][0] == lo)) {
		/* miss: replace the way NOT used last */
		k += ((c->vc_mru >> set) & 1u) ^ 1u;
		c->vc_mru = (c->vc_mru & ~(1u << set)) | ((k & 1u) << set);
		dl_vc_fill(c, k, lo, hi);
		return;
	}
	c->vc_mru = (c->vc_mru & ~(1u << set)) | ((k & 1u) << set);
	c->tr.w3o = c->vc[k][2];
	c->tr.w6o = c->vc[k][3];
}

#ifndef RF_SEED_DEAD_FLAG
#define RF_SEED_DEAD_FLAG	0u		/* single-worker refill: seeded at config, no seed loop */
#endif
/* The refusal rows, out of line: dl_pub_forensic is inlined twice
 * into every engine's fetchable-TCM copy, and these are as cold as it gets. */
static __attribute__((noinline)) void dl_pub_refusals(u32 li)
{
	tcm_io_write(LANE_CTR_PA(li) + DL_CTR_RFHPSEED, g_rfhp_badseed | RF_SEED_DEAD_FLAG);	/* bit 31: uplink parked */
	tcm_io_write(LANE_CTR_PA(li) + DL_CTR_GEOMREFUSED, g_geom_refused);
	tcm_io_write(LANE_CTR_PA(li) + DL_CTR_EXCCONSAHEAD, g_exc_cons_ahead);
}

/* ★ FAST-PATH HIT COUNTERS -> DDR. Out of line in DDR .text: dl_pub_forensic is inlined twice into
 * every engine's fetchable-TCM copy, and this runs once per 1024 batches or idle passes. */
static __attribute__((noinline)) void dl_pub_fp_hits(u32 li)
{
	/* In bounded slices. ppe_flowtable reads a flow's bucket here and refreshes the
	 * nf flowtable timeout when it advances; without it
	 * the HPPE's own always-zero flow counters let nf tear every offloaded flow down every
	 * 30 s, and each wifi teardown costs an exception seed storm.
	 *
	 * The first live lane only (one writer: every lane counts into g_fp_hits, one publishes it;
	 * not lane 0, which a board can park), 64 buckets per call, rotating --
	 * so a full sweep costs 16 calls of this already-cadenced publisher and the hot path pays
	 * nothing. Uncached moveio, never a cached store + flush: this array shares no line with
	 * anything the host writes, but the publisher must stay line-safe by construction. */
	if (CFG_FIRST_LIVE(li)) {
		u32 fpb = mb_peek(fp_set_base), cap = mb_peek(fp_set_capmask), hits, k;

		/* geometry is UNTRUSTED mailbox input: publish a base only for a table the reap
		 * would take (fp_table_ok: the size we count, entirely inside DDR) */
		hits = fp_table_ok(fpb, cap) ? fpb + FP_HITS_N * 16u : 0u;
		mb_pub_io(fp_hits_base, hits);
		if (hits) {
			u32 wrote = 0;

			/* Publish the buckets that CHANGED, not a blind slice: a flow's count must reach the
			 * host well inside nf's 30 s flow timeout, and a blind 64-bucket sweep took 20-40 s
			 * per bucket on silicon. The compare against the .bss shadow is 1024 cached loads on
			 * an already rare publisher; the DDR writes are only the buckets that moved. The
			 * scan RESUMES where a bounded call stopped, so capping the writes never starves a
			 * bucket. */
			for (k = 0; k < FP_HITS_N && wrote < FP_HITS_MAXPUB; k++) {
				u32 b = (g_fp_pub_slice + k) & (FP_HITS_N - 1u);

				if (g_fp_hits[b] != g_fp_pub[b]) {
					g_fp_pub[b] = g_fp_hits[b];
					tcm_io_write(hits + b * 4u, g_fp_hits[b]);
					wrote++;
				}
			}
			g_fp_pub_slice = (g_fp_pub_slice + k) & (FP_HITS_N - 1u);
		}
	}
}

/* The forensic rows: refusal counters, aggregates and rare diagnostics. Published every 1024 DL
 * batches AND every 1024 idle passes (the counters only; the mailbox aggregates, heartbeat and
 * nss_pass stay on the batch path): a lane with no downlink traffic must still show its uplink
 * refusals, not the zeros staging wrote. */
LANEFN void dl_pub_forensic(const u32 li)
{
	struct lane *const l = &lanes[li];

	lane_ctr_pub(li, DL_CTR_DBGVAL, l->st.missed);
	lane_ctr_pub(li, DL_CTR_CODELDROP, l->st.cd_drops);
	lane_ctr_pub(li, DL_CTR_AQLCAP, l->st.cap_live);
	if (l->cfg.lpeer)			/* idle lanes too: settle before the first frame */
		dl_vc_check(&l->cfg);
	lane_ctr_pub(li, DL_CTR_VCSTATE, l->cfg.vc_multi | ((l->cfg.vc_gp & 0xffu) << 8) |
		     ((l->cfg.vc_gv & 0xffu) << 16) | (l->cfg.lpeer ? 0x80000000u : 0u));
	lane_ctr_pub(li, DL_CTR_VCFILL, l->cfg.vc_fills);
	lane_ctr_pub(li, DL_CTR_VCW3, l->cfg.vc_lastw3);
	lane_ctr_pub(li, DL_CTR_VCMAC, l->cfg.vc_lastmac);
	lane_ctr_pub(li, DL_CTR_DBGPH, l->st.throttled);
	lane_ctr_pub(li, DL_CTR_BADBUF, l->st.dlbadbuf);
	lane_ctr_pub(li, DL_CTR_SPLIT, l->st.dlsplit);
	lane_ctr_pub(li, DL_CTR_WBMOK, g_wbm_ok);
	lane_ctr_pub(li, DL_CTR_WBMERR, g_wbm_err);
	lane_ctr_pub(li, DL_CTR_WBMALIEN, g_wbm_alien);
	lane_ctr_pub(li, DL_CTR_WBMLASTALIEN, g_wbm_lastalien);
	lane_ctr_pub(li, DL_CTR_WBMALIEN_LANE, g_wbm_alien_lane);
	lane_ctr_pub(li, DL_CTR_WBMALIEN_SEQ, g_wbm_alien_seq);
	lane_ctr_pub(li, DL_CTR_WBMALIEN_SLOT, g_wbm_alien_slot);
	lane_ctr_pub(li, DL_CTR_WBMALIEN_ADDR, g_wbm_alien_addr);
	lane_ctr_pub(li, DL_CTR_WBMLASTALIEN0, g_wbm_lastalien0);
	lane_ctr_pub(li, DL_CTR_BUFTABMISS, buftab_miss);
	lane_ctr_pub(li, DL_CTR_BUFTABSKIP, buftab_skip);
	lane_ctr_pub(li, DL_CTR_WILDPOST, g_wild_post);
	lane_ctr_pub(li, DL_CTR_WILDTCL, g_wild_tcl);
	dl_pub_refusals(li);
	lane_ctr_pub(li, DL_CTR_WILDSTORE, g_wild_store);
	lane_ctr_pub(li, DL_CTR_EXCBADCAP, g_exc_badcap);
	lane_ctr_pub(li, DL_CTR_HOSTOWNED, g_host_owned);
	lane_ctr_pub(li, DL_CTR_HOWNBID, g_hown_bid);
	lane_ctr_pub(li, DL_CTR_HOWNPA, g_hown_pa);
	lane_ctr_pub(li, DL_CTR_EXCSTALE, g_exc_stale);
	lane_ctr_pub(li, DL_CTR_EXCRETOUT, g_exc_ret_out);
	lane_ctr_pub(li, DL_CTR_EXCRETOUT_BID, g_exc_ret_out_bid);
	lane_ctr_pub(li, DL_CTR_EXCRETOUT_PA, g_exc_ret_out_pa);
	lane_ctr_pub(li, DL_CTR_EARLY16, g_early16);
	lane_ctr_pub(li, DL_CTR_EARLY128, g_early128);
	lane_ctr_pub(li, DL_CTR_EARLY1024, g_early1024);
	lane_ctr_pub(li, DL_CTR_EARLY_BID, g_early_bid);
	lane_ctr_pub(li, DL_CTR_EARLY_PA, g_early_pa);
	lane_ctr_pub(li, DL_CTR_EARLY_AGE, g_early_age);
	lane_ctr_pub(li, DL_CTR_REAPUNCLAIMED, g_reap_unclaimed);
	lane_ctr_pub(li, DL_CTR_RBREARLY, g_rbr_early128);
	lane_ctr_pub(li, DL_CTR_EXCRETOUT_EG, g_exc_ret_out_by[REFG_PATH_EGRESS]);
	lane_ctr_pub(li, DL_CTR_EXCRETOUT_EXC, g_exc_ret_out_by[REFG_PATH_EXC]);
	lane_ctr_pub(li, DL_CTR_EXCRETOUT_RBR, g_exc_ret_out_by[REFG_PATH_RBR]);
	lane_ctr_pub(li, DL_CTR_EXCDUP, g_exc_dup);
	lane_ctr_pub(li, DL_CTR_EXCDUP_BID, g_exc_dup_bid);
	lane_ctr_pub(li, DL_CTR_EXCDUP_PA, g_exc_dup_pa);
	lane_ctr_pub(li, DL_CTR_EXCDUP_REFUSED, g_exc_dup_refused);
	lane_ctr_pub(li, DL_CTR_EXCOVERRUN, g_exc_overrun);
	lane_ctr_pub(li, DL_CTR_EXCOVERRUN_REFUSED, g_exc_overrun_refused);
	lane_ctr_pub(li, DL_CTR_EXCLAGMAX, g_exc_lag_max);
	lane_ctr_pub(li, DL_CTR_TCLFULL, l->st.tclfull);
	lane_ctr_pub(li, DL_CTR_BADADDRHI, g_bad_addrhi);
	lane_ctr_pub(li, DL_CTR_FRAME0, g_dl_frame0);
	lane_ctr_pub(li, DL_CTR_TCLW1, g_tcl_w1);
	lane_ctr_pub(li, DL_CTR_TCLW4, g_tcl_w4);
	lane_ctr_pub(li, DL_CTR_LASTBAD, l->st.lastbad);
	lane_ctr_pub(li, DL_CTR_BADDB, l->st.baddb + g_mmio_refused);
	lane_ctr_pub(li, DL_CTR_LASTDB, l->st.lastdb ? l->st.lastdb : g_mmio_lastpa);
	lane_ctr_pub(li, DL_CTR_IDLE, l->st.ld);
	dl_pub_fp_hits(li);
}

/* ---- PERF METER: one consistent sample per ~100 ms, on EVERY path ----
 * lane_run reads the 25 MHz mptval once per pass and calls this when DL_PERF_PUB_TICKS have gone
 * by -- a lane under UL busy-poll never idles, so the idle cadence alone would never publish it.
 * Both reaped counts first, then IDLET and WAITT, then NOWT (the sample's timestamp, written last):
 * the host reads the five rows as one sample. Five uncached moveio writes, ~10 times a second. Cold:
 * out of line in DDR .text, handed the lane by pointer, so nothing lands in an engine frame. */
static __attribute__((noinline)) void dl_perf_pub(struct lane *l, u32 li)
{
	u32 now = nss_timer_rd(NSS_UBI_TIMER_MPTVAL);

	tcm_io_write(LANE_CTR_PA(li) + UL_CTR_REAPED, l->ul.reaped);
	tcm_io_write(LANE_CTR_PA(li) + DL_CTR_REAPED, l->st.dlreaped);
	tcm_io_write(LANE_CTR_PA(li) + DL_CTR_IDLET, l->st.idlet);
	tcm_io_write(LANE_CTR_PA(li) + DL_CTR_WAITT, l->st.waitt);
	tcm_io_write(LANE_CTR_PA(li) + DL_CTR_NOWT, now);
	l->st.perf_pub = now;
}

/* One timer read per pass, from the top of every pass (lane_run): the sample goes out every
 * ~100 ms whatever path the lane is on. The same read closes the pass before it: one that moved
 * nothing while work was pending (lane_run sets pass_wait) is charged to WAITT, from its start to
 * this one. An idle pass never is: its suspend is IDLET's. */
LANEFN void dl_perf_tick(const u32 li)
{
	struct lane *const l = &lanes[li];
	u32 now = nss_timer_rd(NSS_UBI_TIMER_MPTVAL);

	if (l->st.pass_wait)
		l->st.waitt += now - l->st.pass_t0;
	l->st.pass_t0 = now;
	l->st.pass_wait = 0u;
	if (now - l->st.perf_pub >= DL_PERF_PUB_TICKS)
		dl_perf_pub(l, li);
}

/* ---- idle pass: publish liveness, suspend off the bus until tid0's tick, rare telemetry ---- */
/* ★ TEST: PARK THIS LANE (MBF_TEST_PARK). The fault the host's lane watchdog exists
 * for: a worker that stops making progress (the posted-doorbell hang class). The lane
 * sleeps on its own wake bit and publishes NOTHING -- no nss_pass, no perf clock, no GO ack -- so
 * to the host it is exactly a hung lane, while the other lanes and tid0 run on (a spinning lane
 * would also steal pipeline slots, which a hang does not have to). Clearing the bit resumes it,
 * so a test needs no reboot. Never set in production: only the host's test knob writes it. */
static __attribute__((noinline)) void dl_test_park(const u32 li)
{
	for (;;) {
		(void)mb_peek(go);			/* drops the line: the next field read is fresh */
		if (!(mb_peek_also(test_park, go) & (1u << li)))
			break;
		nss_int_clr_banks(NSS_LANE_CLR0(li));
		nss_suspend();
	}
}

/* ---- wait pass: downlink work is pending but this lane cannot move it -- every frame it may
 * have in flight is in flight (the cap), or the radio has stopped pulling its TCL ring. Only
 * the radio ends either: a completion lands in the WBM ring at the radio's pace, and this lane
 * learns of it on its next pass. Polling for it burns the core (the 2.4 GHz lane spent 65 % of a
 * download that way); a whole 1 ms tick, though, the radio CAN tell: it completes a
 * PPDU's frames at once and then waits for the refill (6 GHz air 24-27 % idle under a full
 * queue). So the lane asks tid0 for a fast tick (NSS_FAST_TICK_REQ, ~100 us) and
 * suspends; the frames wait in the RXDESC ring either way, under CoDel. The suspend is charged to WAITT (lane_run marked
 * the pass a waiting one), not to IDLET. A descriptor not yet visible is not this case: that
 * lane polls on, the frame is about to appear. */
LANEFN void dl_wait_pass(const u32 li)
{
	dl_host_flush(li);					/* nothing published stays unrung across the sleep */
	nss_int_clr_banks(NSS_LANE_CLR0(li));			/* only OUR wake bit */
	nss_int_set0(NSS_FAST_TICK_REQ);			/* the next tick comes in ~100 us */
	nss_suspend();
}

LANEFN void dl_idle_pass(const u32 li)
{
	struct lane *const l = &lanes[li];

	dl_host_flush(li);					/* nothing published stays unrung across the sleep */
	l->st.ld++;
	if (l->st.it < 8u) { l->st.bc3 |= 0x08u; DIAG_CRUMB(CRUMB_BC3, li + 2u, l->st.bc3); }
	mb_pub_io(nss_pass, l->st.it);				/* liveness FIRST, then sleep */
	nss_int_clr_banks(NSS_LANE_CLR0(li));	/* only OUR wake bit */
	l->st.perf_t0 = nss_timer_rd(NSS_UBI_TIMER_MPTVAL);	/* PERF METER: time off the pipeline */
	LOC_CRUMB(0x82u);
	nss_suspend();
	LOC_CRUMB(0x83u);
	l->st.idlet += nss_timer_rd(NSS_UBI_TIMER_MPTVAL) - l->st.perf_t0;
	if (l->st.it < 8u) { l->st.bc3 |= 0x10u; DIAG_CRUMB(CRUMB_BC3, li + 2u, l->st.bc3); }
	if ((l->st.it & 0x3ffu) == 0u) {
		lane_ctr_pub(li, DL_CTR_REAPED, l->st.dlreaped);
		/* completions keep arriving after a lane's last DL batch; without these the host's
		 * resolved - completed read as buffers stuck in flight at idle */
		lane_ctr_pub(li, DL_CTR_RESOLVED, l->st.resolved);
		lane_ctr_pub(li, DL_CTR_COMPLETED, l->st.dlcompleted);
		lane_ctr_pub(li, DL_CTR_IDLE, l->st.ld);
		lane_ctr_pub(li, DL_CTR_PASS, l->st.it);
		lane_ctr_pub(li, UL_CTR_REAPED,   l->ul.reaped);
		lane_ctr_pub(li, UL_CTR_EXCEPTED, l->ul.excepted);
		lane_ctr_pub(li, UL_CTR_INJECTED, l->ul.injected);
		lane_ctr_pub(li, UL_CTR_NREO,     l->ul.n_reo);
		lane_ctr_pub(li, UL_CTR_RECYCLED, l->ul.recycled);
		lane_ctr_pub(li, UL_CTR_CORRECTED, buftab_corrected);
		lane_ctr_pub(li, UL_CTR_REFGDUP,  g_refg_dup);
		lane_ctr_pub(li, UL_CTR_DBRUNG,   g_ul_db_rung);
		lane_ctr_pub(li, UL_CTR_RBR,      g_rbr_done);
		lane_ctr_pub(li, UL_CTR_RBRBAD,   g_rbr_bad);
		lane_ctr_pub(li, UL_CTR_FPINJ,    g_fp_injected);
		lane_ctr_pub(li, UL_CTR_FPSEED,   g_fp_seeded);
		lane_ctr_pub(li, UL_CTR_SECDROP,  g_sec_drop);
		dl_pub_forensic(li);			/* refusal rows must not depend on downlink traffic */
	}
	if ((l->st.it & (FW_PASS_IDLE_CADENCE - 1u)) == 0u)
		mb_pub_io(nss_pass, l->st.it);
}

/* ---- first consume: seed the RXFILL head from this lane's live PROD register and adopt the
 * TCL ring's live HP. Since ath11k 9993 the loader reserves the ring before it stages, so the
 * live HP equals the geom seed and this adoption is a no-op (measured: staged 0,
 * adopted 0, alien 0). It stays as the safety net: injecting from a stale seed stalls the WCSS
 * TX pipe. TCLSEED's GEOM flag means the live read was NOT possible, not that the values
 * matched -- compare the value against the loader's "live TCL HP" line. ---- */
LANEFN void dl_prime(const u32 li)
{
	struct lane *const l = &lanes[li];
	struct tcl_ring *const tr = &l->cfg.tr;
	u32 tpdb, tseed;

	l->st.dlrfhp = prime_rf_hp(l->st.rf_ne, mmio_at(LANE_RF_HP_DB_PA(li)));
	if (l->st.dlrfhp == 0u)			/* no trustworthy RXFILL PROD: posting from a guess
						 * overwrites unfetched slots. The gate
						 * was released at config, so a plain park is safe. */
		dl_park(li, 0xfcu);
	tpdb = mmio_pa(tr->hp_pa);
	tseed = DL_CTR_TCLSEED_GEOM | DL_CTR_TCLSEED_DONE | tr->hp;
	if (tpdb >= SOC_MMIO_LO && tpdb < SOC_MMIO_HI) {	/* SoC window only: a PCIe BAR read is a TLP */
		u32 h = tcm_io_read(tpdb);

		if (h < tr->rsize && (h & (tr->esize - 1u)) == 0u) {
			tr->hp = h;
			tseed = DL_CTR_TCLSEED_DONE | h;
		}
	}
	lane_ctr_pub(li, DL_CTR_TCLSEED, tseed);
	l->st.cd_stamp = l->st.cons;
	l->st.cd_first_above = l->st.cd_drop_next = l->st.cd_count = l->st.cd_lastcount = 0u;
	l->st.cd_dropping = 0u; l->st.cd_rec = 0xffffu; l->st.cd_drops = 0u;
	l->st.primed = 1u;
}

/* ---- CoDel (Linux include/net/codel_impl.h, dual BSD/GPL) on the lane's RXDESC backlog ----
 * The control law below is ported from codel_impl.h, distributed here under its GPL-2.0 option,
 * which requires its notice to be retained in full:
 *
 *  Copyright (C) 2011-2012 Kathleen Nichols <nichols@pollere.com>
 *  Copyright (C) 2011-2012 Van Jacobson <van@pollere.net>
 *  Copyright (C) 2012 Michael D. Taht <dave.taht@bufferbloat.net>
 *  Copyright (C) 2012,2015 Eric Dumazet <edumazet@google.com>
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions, and the following disclaimer,
 *    without modification.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. The names of the authors may not be used to endorse or promote products
 *    derived from this software without specific prior written permission.
 *
 * Alternatively, provided that this notice is retained in full, this
 * software may be distributed under the terms of the GNU General
 * Public License ("GPL") version 2, in which case the provisions of the
 * GPL apply INSTEAD OF those given above.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH
 * DAMAGE.
 *
 * Frames wait in RXDESC once the in-flight cap (lanecap: the AQL-style budget in the target) is
 * reached; their sojourn is now - the stamp taken when the EDMA PROD register first showed them.
 * A dropped frame is never egressed -- its buffer goes straight back to RXFILL. Times are ticks of
 * the core's 25 MHz clock; wrap-safe signed differences. No libgcc: the Q0.32 products use an
 * exact 32x32 -> high-32 multiply built from 16-bit partial products. */
/* The RXDESC backlog's CoDel target. 2.5 ms, not CoDel's usual 5: the airtime queue limit already
 * holds ~5 ms in the radio behind it, and once deep rings (ABI 3.7) stopped the burst tail drops the
 * two stacked (measured, 5 GHz self-download, offloaded UDP RTT avg: 5 ms 15.4-17.7, 2.5 ms
 * 13.1-15.8, 1 ms 11.9-15.3 but -2.5 % throughput). Build-time: -DCD_TARGET_US=. */
#ifndef CD_TARGET_US
#define CD_TARGET_US	2500u
#endif
#define CD_TARGET	(CD_TARGET_US * 25u)	/* in 25 MHz MPT ticks */
#define CD_INTERVAL	(100u * 25000u)		/* 100 ms */
#define CD_REC_SHIFT	16u

static inline __attribute__((always_inline)) u32 cd_mulhi(u32 a, u32 b)
{
	u32 al = a & 0xffffu, ah = a >> 16, bl = b & 0xffffu, bh = b >> 16;
	u32 lh = al * bh, hl = ah * bl, t;

	t = ((al * bl) >> 16) + (lh & 0xffffu) + (hl & 0xffffu);
	return ah * bh + (lh >> 16) + (hl >> 16) + (t >> 16);
}

/* rec = 1/sqrt(count) in Q0.16, one Newton step (codel_Newton_step) */
static inline __attribute__((always_inline)) void cd_newton(struct lane_st *st)
{
	u32 inv = st->cd_rec << CD_REC_SHIFT, inv2 = cd_mulhi(inv, inv);
	u32 hi = cd_mulhi(st->cd_count, inv2), lo = st->cd_count * inv2, p, val;

	p = hi >= 4u ? 0xffffffffu : (hi << 30) | (lo >> 2);	/* (count * inv2) >> 2 */
	val = p < 0xc0000000u ? 0xc0000000u - p : 0u;		/* ((3 << 32) - count * inv2) >> 2 */
	st->cd_rec = cd_mulhi(val, inv) >> 15;			/* (val * inv) >> 31, then >> 16 */
}

static inline __attribute__((always_inline)) u32 cd_law(u32 t, u32 rec)
{
	return t + cd_mulhi(CD_INTERVAL, rec << CD_REC_SHIFT);
}

/* The slot just consumed (cons - 1), against the stamped window [.., cd_stamp). Returns its
 * backlog: how many stamped slots were still queued at and after it, 0 = not stamped this lap.
 *
 * ★ A SLOT AT cd_stamp WAS PRODUCED AFTER THE BATCH'S PROD SNAPSHOT. The consume
 * loop polls word0, not PROD, so it reaches past the snapshot. Such a slot carries the previous
 * lap's stamp; it counts as just arrived, gets stamped now, and the window moves past it. Without
 * the move, the NEXT slot read backlog = ring - 1 against a lap-old stamp: a phantom sojourn of
 * one ring lap (~5 ms on a 512 ring at 100 kpps) at every batch tail, enough to start dropping
 * with no queue at all. Every consumed slot comes through here -- egressed, CoDel-dropped, or
 * skipped by buf_oob -- so the window advances one slot at a time and never falls behind the
 * consumer; an exact test, where an "ahead < half a ring" guess would misread a legitimate
 * backlog deeper than half the ring (the very queue CoDel exists for) as fresh. Wrap-safe:
 * pure masked index arithmetic. */
DLTCM static u32 cd_seen(struct lane *l)
{
	struct lane_st *const st = &l->st;
	u32 m = st->dl_ne - 1u, slot = (st->cons - 1u) & m;
	u32 backlog = (st->cd_stamp - slot) & m;

	if (backlog == 0u) {
		l->cd_ts[(slot) >> l->st.cd_sh] = nss_timer_rd(NSS_UBI_TIMER_MPTVAL);
		st->cd_stamp = (slot + 1u) & m;
	}
	return backlog;
}

/* One dequeue decision, for a frame of this sojourn with `backlog` frames queued from it on.
 * Returns 1 = drop it. */
static inline __attribute__((always_inline)) u32 cd_judge(struct lane_st *st, u32 sojourn, u32 backlog, u32 now)
{
	u32 over = 0;

	if (sojourn > 25000000u)			/* > 1 s: not a real stamp (wrap / pre-arm slot) */
		sojourn = 0u;

	if (sojourn < (st->cd_tgt ? st->cd_tgt : CD_TARGET) || backlog <= 2u) {
		st->cd_first_above = 0u;
	} else if (st->cd_first_above == 0u) {
		st->cd_first_above = (now + CD_INTERVAL) | 1u;	/* 0 means "not above" */
	} else if ((int)(now - st->cd_first_above) >= 0) {
		over = 1u;
	}
	if (st->cd_dropping) {
		if (!over) {
			st->cd_dropping = 0u;
		} else if ((int)(now - st->cd_drop_next) >= 0) {
			st->cd_count++;
			cd_newton(st);
			st->cd_drop_next = cd_law(st->cd_drop_next, st->cd_rec);
			return 1u;
		}
	} else if (over) {
		u32 delta = st->cd_count - st->cd_lastcount;

		st->cd_dropping = 1u;
		if (delta > 1u && (int)(now - st->cd_drop_next) < (int)(16u * CD_INTERVAL)) {
			st->cd_count = delta;
			cd_newton(st);
		} else {
			st->cd_count = 1u;
			st->cd_rec = 0xffffu;			/* 1.0 in Q0.16 */
		}
		st->cd_lastcount = st->cd_count;
		st->cd_drop_next = cd_law(now, st->cd_rec);
		return 1u;
	}
	return 0u;
}

/* ... for the frame just consumed from RXDESC. Out of line (TCM text) and handed the lane by pointer,
 * so none of its temporaries land in a lane engine's frame -- the retired frame-lint rule (ubi32-gcc
 * mis-homes frame slots in large functions). */
DLTCM static u32 cd_frame(struct lane *l)
{
	struct lane_st *const st = &l->st;
	u32 m = st->dl_ne - 1u, slot = (st->cons - 1u) & m;
	u32 backlog = cd_seen(l), now = nss_timer_rd(NSS_UBI_TIMER_MPTVAL);

	return cd_judge(st, backlog ? now - l->cd_ts[(slot) >> l->st.cd_sh] : 0u, backlog, now);
}

/* The same decision for a frame leaving the backlog: its sojourn from its own arrival stamp, its
 * backlog the frames still queued behind it (dl_bl_egress). */
static __attribute__((noinline)) u32 cd_bl_frame(struct lane *l, u32 ts, u32 behind)
{
	u32 now = nss_timer_rd(NSS_UBI_TIMER_MPTVAL);

	return cd_judge(&l->st, now - ts, behind + 1u, now);
}

/* Stamp every RXDESC slot the EDMA produced since the last batch (up to this pass's PROD). */
DLTCM static void cd_stamp(struct lane *l)
{
	u32 prod = l->st.dl_prod, now = nss_timer_rd(NSS_UBI_TIMER_MPTVAL);	/* this pass's PROD (dl_detect) */

	if (prod < l->st.dl_ne)
		while (l->st.cd_stamp != prod) {
			l->cd_ts[(l->st.cd_stamp) >> l->st.cd_sh] = now;
			l->st.cd_stamp = (l->st.cd_stamp + 1u) & (l->st.dl_ne - 1u);
		}
}


/* The backlog's counters, where it changes (out of the engines: the fetchable TCM has no room) */
static __attribute__((noinline)) void dl_bl_pub(const u32 li)
{
	lane_ctr_pub(li, DL_CTR_BLIN, lane_bls[li].absorbed);
	lane_ctr_pub(li, DL_CTR_BLN, lane_bls[li].n);
}

/* ★ A PRIORITY FRAME DOES NOT WAIT FOR THE BULK (ABI 3.9). The in-flight cap is the lane's, not a
 * TID's: while ~1000 of a client's download frames sit in the radio, a game's packet -- even one the
 * PPE marked sparse and dl_consume would send on a video TID -- waits in the RXDESC ring and the
 * backlog until they complete (measured: own-download down leg 8-9.5 ms whatever its TID; a
 * backlog bypass alone changed nothing either: it landed behind the bulk in the radio's
 * best-effort queue). Together they do: a small frame whose TID comes out 4-7 (the sparse mark or its
 * DSCP) goes straight to the radio when the lane is blocked, up to DL_PRIO_HEADROOM past the cap, if
 * the TCL ring has room. VLAN-tagged frames take the ordinary path (the strip rewrites the buffer).
 * Off with sparse_tid 0. Returns 1 when the frame was sent. */
#define DL_PRIO_HEADROOM	32u
static __attribute__((noinline)) u32 dl_prio_egress(const u32 li, u32 buf, u32 len)
{
	struct lane *const l = &lanes[li];
	struct lane_cfg *const c = &l->cfg;
	u32 fpa, w;

	if (!l->st.sparse_tid || len > NSS_SPARSE_LEN_MAX)
		return 0u;
	if (DL_INFLIGHT(l->st.resolved, l->st.dlcompleted) >= l->st.cap_live + DL_PRIO_HEADROOM)
		return 0u;
	if (c->tr.room == 0u && (c->tr.room = tcl_room(&c->tr)) == 0u)
		return 0u;
	fpa = buf + c->dl_ph;
	w = tcm_io_read(fpa + 12u);
	if ((w & 0xffu) == 0x81u && ((w >> 8) & 0xffu) == 0x00u)
		return 0u;
	len = sparse_tid(buf, len | (frame_tid(w) << DL_LEN_TID_SH), l->st.sparse_tid);
	if ((len >> DL_LEN_TID_SH) < 4u)
		return 0u;
	if (c->vc_multi)
		dl_vc_pick(c, fpa);
	egress_tcl(&c->tr, fpa, len, DL_TX_COOKIE(li, l->st.resolved + 1u));
	c->tr.room--;
	l->st.resolved++;
	wbm_id_track(li, buf, l->st.resolved);
	l->st.prio_bypass++;
	return 1u;
}

/* Take frames off the RXDESC ring into the backlog, up to its room or the ring's end. A frame that
 * cannot egress (a garbage buffer, a piece of an over-long frame) is settled here, as dl_consume
 * would. RXFILL PROD and RXDESC CONS every 64 frames, as dl_consume rings them (dl_shed's way). */
static __attribute__((noinline)) u32 dl_absorb(const u32 li)
{
	struct lane *const l = &lanes[li];
	struct lane_bl *const b = &lane_bls[li];
	u32 n = 0, sent = 0;

	u32 avail = (l->st.dl_prod - l->st.cons) & (l->st.dl_ne - 1u);	/* up to this pass's PROD */

	while ((b->fc ? b->n + DL_INFLIGHT(l->st.resolved, l->st.dlcompleted) : b->n) < b->max && n < avail) {
		u32 rd_pa = l->cfg.rd_pa + l->st.cons * 8u;
		u32 buf = tcm_io_read(rd_pa), len, slot, bi, t;

		len = tcm_io_read(rd_pa + 4u) & (DL_RXDESC_MORE | 0x3fffu);
		slot = l->st.cons;
		l->st.cons++; if (l->st.cons >= l->st.dl_ne) l->st.cons = 0; l->st.dlreaped++;
		n++;
		(void)cd_seen(l);			/* stamps the slot if the batch's PROD read had not */
		if (buf_oob(buf, l->cfg.pool_lo, l->cfg.pool_hi)) {
			l->st.dlbadbuf++; l->st.lastbad = buf;
			continue;
		}
		bi = (buf - l->st.idpool) >> l->st.idsh;
		if (len >= l->st.dlmax) {		/* the jumbo backstop, as dl_consume */
			if (l->st.dlmax)
				l->st.dlsplit++;
			l->st.dlmax = (len & DL_RXDESC_MORE) ? 0u : l->st.dlroom;
			dl_rf_give(li, bi);
			continue;
		}
		if (dl_prio_egress(li, buf, len)) {	/* a priority frame: to the radio now (ABI 3.9) */
			sent++;
			continue;
		}
		t = (b->hd + b->n) & (PEND_N - 1u);
		LANE_XT(li)->bl[t][0] = bi | (len << 16);
		LANE_XT(li)->bl[t][1] = l->cd_ts[(slot) >> l->st.cd_sh];
		b->n++;
		if (!(n & 63u))
			dl_batch_end(li, 0u);		/* RXFILL PROD, then RXDESC CONS; no TCL head */
	}
	b->absorbed += n;
	if (n)
		dl_bl_pub(li);
	if (sent)
		lane_ctr_pub(li, DL_CTR_PRIOBYPASS, l->st.prio_bypass);
	return sent;				/* the caller's batch: their TCL head is rung with it */
}

/* A lane whose radio is gone drops its backlog with its ring (dl_pcie_hold). */
static __attribute__((noinline)) u32 dl_bl_flush(const u32 li)
{
	struct lane_bl *const b = &lane_bls[li];
	u32 n = b->n;

	while (b->n) {
		dl_rf_give(li, LANE_XT(li)->bl[b->hd][0] & 0xffffu);
		b->hd = (b->hd + 1u) & (PEND_N - 1u);
		b->n--;
	}
	return n;
}

/* Send the backlog on, oldest first, while the cap and the TCL ring let it (the same checks, CoDel,
 * egress and in-flight tracking as dl_consume), then -- still waiting -- take the ring's new frames
 * behind it. Returns the number egressed; the caller counts them into its batch (the TCL doorbell). */
static __attribute__((noinline)) u32 dl_bl_egress(const u32 li, u32 inflight)
{
	struct lane *const l = &lanes[li];
	struct lane_cfg *const c = &l->cfg;
	struct lane_bl *const b = &lane_bls[li];
	u32 batch = 0;

	while (b->n) {
		u32 w0, ts, bi, buf, len;

		if (inflight >= l->st.cap_live) {
			l->st.throttled++;
			l->st.blocked = 1u;
			break;
		}
		if (c->tr.room == 0u && (c->tr.room = tcl_room(&c->tr)) == 0u) {
			l->st.tclfull++;
			l->st.blocked = 1u;
			break;
		}
		w0 = LANE_XT(li)->bl[b->hd][0]; ts = LANE_XT(li)->bl[b->hd][1];
		b->hd = (b->hd + 1u) & (PEND_N - 1u); b->n--;
		bi = w0 & 0xffffu; len = w0 >> 16;
		if (cd_bl_frame(l, ts, b->n)) {
			l->st.cd_drops++;
			dl_rf_give(li, bi);
			continue;
		}
		buf = l->st.idpool + (bi << l->st.idsh);
		{
			u32 efpa = strip_vlan(buf + c->dl_ph, &len);

			len = sparse_tid(buf, len, l->st.sparse_tid);

			if (c->vc_multi)
				dl_vc_pick(c, efpa);
			egress_tcl(&c->tr, efpa, len, DL_TX_COOKIE(li, l->st.resolved + 1u));
			c->tr.room--;
			l->st.resolved++; batch++; inflight++;
			if (!(batch & (DL_TCL_DB_EVERY - 1u))) {	/* paced TCL doorbell */
				u32 pdb = mmio_pa(c->tr.hp_pa);

				tcl_barrier(&c->tr);
				if (dl_fw_tcl(l))
					tcm_io_write_posted(pdb, c->tr.hp);
				dl_pub_tclhp(li, c->tr.hp);
			}
			wbm_id_track(li, buf, l->st.resolved);
		}
	}
	if (b->n)					/* still waiting: keep the ring drained (and send its */
		batch += dl_absorb(li);		/* priority frames now, in this batch: ABI 3.9) */
	else
		dl_bl_pub(li);				/* drained */
	return batch;
}

/* ---- the consume batch: reap [cons, ...) up to one ring pass, egress, recycle ----
 * Returns the number egressed this batch. Stops at the in-flight cap WITHOUT consuming the slot
 * (backpressure: the ring + the PPE queue buffer the burst; a drop would make TCP collapse). */
LANEFN u32 dl_consume(const u32 li, u32 inflight)
{
	struct lane *const l = &lanes[li];
	struct lane_cfg *const c = &l->cfg;
	u32 batch = 0, since_db = 0, guard = 0, avail;

	l->st.blocked = 0u;
	DIAG_CRUMB(CRUMB_DETECT, li + 2u, (l->st.dl_ne & 0xffffu) | ((l->st.cons & 0xffu) << 16) | (1u << 24));
	c->tr.room = tcl_room(&c->tr);			/* one TP read per batch */
	if (c->lpeer && !(++c->vc_tick & 255u))		/* the PEER/TDEV generations, now and then */
		dl_vc_check(c);
	cd_stamp(l);
	if (lane_bls[li].n) {				/* the backlog is older than the ring: it goes first */
		batch = dl_bl_egress(li, inflight);
		if (lane_bls[li].n)			/* still waiting (it took the ring's frames) */
			return batch;
		inflight += batch;
	}
	avail = (l->st.dl_prod - l->st.cons) & (l->st.dl_ne - 1u);	/* up to this pass's PROD (dl_detect) */
	while (guard++ < avail) {
		u32 rd_pa = l->cfg.rd_pa + l->st.cons * 8u;
		u32 buf, len, fpa;

		/* RXDESC w1: the length in bits 13:0 and MORE at bit 30, kept in len so one value
		 * carries both to the reject test below (bit 30 is clear in everything past it) */
		buf = tcm_io_read(rd_pa); len = tcm_io_read(rd_pa + 4u) & (DL_RXDESC_MORE | 0x3fffu);
		DIAG_CRUMB(CRUMB_PHASE2, li + 2u, 0x42u | (l->st.it << 8));
		if (guard == 1u)
			DIAG_CRUMB(CRUMB_CBUF, li + 2u,
				  (buf & 0xffffu) | ((l->st.cons & 0xffu) << 16) | (((rd_pa >> 3) & 0xffu) << 24));
		if (inflight >= l->st.cap_live) {	/* at the cap: leave the slot intact for the next pass */
			l->st.throttled++;
			l->st.blocked = 1u;
			break;
		}
		if (c->tr.room == 0u && (c->tr.room = tcl_room(&c->tr)) == 0u) {
			/* the TCL ring is full (the target stopped pulling): same backpressure as the
			 * cap -- the slot stays for the next pass. Lapping it lost a ring of frames. */
			l->st.tclfull++;
			l->st.blocked = 1u;
			break;
		}
		l->st.cons++;	/* nothing is written back: the bound is PROD, not a cleared slot */ if (l->st.cons >= l->st.dl_ne) l->st.cons = 0; l->st.dlreaped++;
		/*
		 * A garbage buf (skipped, never recycled), or a piece of a frame too long for one
		 * lane buffer: the jumbo backstop. The EDMA spreads such a frame
		 * over several buffers, one RXDESC each, every one but the last flagged MORE
		 * (measured: 2500-byte bridged frames reaped as two 'frames', both
		 * halves on the air). MORE sits at bit 30, so one compare against dlmax (the
		 * payload room + 1, or 0 while the rest of a dropped frame is still arriving)
		 * catches the flag and an over-long length alike. The cold half sorts it out.
		 */
		if (buf_oob(buf, c->pool_lo, c->pool_hi)) {	/* garbage buf: skip, never recycle it */
			l->st.dlbadbuf++; l->st.lastbad = buf;
			(void)cd_seen(l);		/* keep the stamp window on the consumer */
			continue;
		}
		if (len >= l->st.dlmax) {		/* a piece of a frame that does not fit: drop it, recycle */
			if (l->st.dlmax)
				l->st.dlsplit++;		/* once per frame: the first piece, not each */
			l->st.dlmax = (len & DL_RXDESC_MORE) ? 0u : l->st.dlroom;	/* 0 until the last piece */
			(void)cd_seen(l);
			goto give_back;			/* the one dl_rf_give below (a second inline copy costs an engine frame slot) */
		}
		if (cd_frame(l)) {			/* CoDel: never egressed, the buffer goes straight back */
			l->st.cd_drops++;
give_back:
			dl_rf_give(li, (buf - l->st.idpool) >> l->st.idsh);
			continue;
		}
		DIAG_CRUMB(CRUMB_PHASE2, li + 2u, 0x43u | (l->st.it << 8));
		fpa = buf + c->dl_ph;
#ifdef PH_PROBE		/* bench probe, never shipped: the last small / large frame's EDMA RX preheader */
		{
			u32 k, o = (len & 0x3fffu) < 300u ? 0u : 32u;

			for (k = 0; k < 8u; k++)
				tcm_io_write(LANE_RFB_PA(li) + o + k * 4u, tcm_io_read(buf + k * 4u));
		}
#endif
#if NSS_DIAG
		g_dl_frame0 = tcm_io_read(fpa);		/* what the MAC will see at the payload offset */
#endif
		DIAG_CRUMB(CRUMB_PHASE2, li + 2u, 0x44u | (l->st.it << 8));
		DIAG_CRUMB(CRUMB_PHASE2, li + 2u, 0x45u | (l->st.it << 8));
		{
			u32 efpa = strip_vlan(fpa, &len);

			len = sparse_tid(buf, len, l->st.sparse_tid);
			if (!(l->st.resolved & (AQL_PEER_EVERY - 1u)))
				dl_aql_peer(li, efpa);

			if (c->vc_multi)
				dl_vc_pick(c, efpa);

			DIAG_CRUMB(CRUMB_PHASE2, li + 2u, 0x46u | (l->st.it << 8));
			/* the cookie is unique across lanes (lane field) and carries the seq the
			 * identity recycle proves the completion by */
			egress_tcl(&c->tr, efpa, len, DL_TX_COOKIE(li, l->st.resolved + 1u));
			c->tr.room--;
			l->st.resolved++; batch++; inflight++;
			if (!(batch & (DL_TCL_DB_EVERY - 1u))) {	/* paced TCL doorbell */
				u32 pdb = mmio_pa(c->tr.hp_pa);

				tcl_barrier(&c->tr);

				if (dl_fw_tcl(l))
					tcm_io_write_posted(pdb, c->tr.hp);
				dl_pub_tclhp(li, c->tr.hp);
			}
			/* egressed: the WBM completion recycles it once the WCSS is done */
			wbm_id_track(li, buf, l->st.resolved);
		}
		if (++since_db >= 64u) {	/* mid-batch doorbells so the EDMA never underruns RXFILL */
			if (l->st.stash_n)
				dl_rf_drain(li);
			LOC_CRUMB(0x7au);
			if (l->cfg.rf_pa == LANE_RFB_PA(li))	/* IMEM: the moveio writes are complete */
				tcm_drain((void *)LANE_RFB_PA(li));
			LOC_CRUMB(0x7bu);
			dl_ring_rxfill(li);		/* RXFILL PROD -- BEFORE RXDESC CONS */
			dl_ring_cons(li);
			since_db = 0;
		}
	}
	if (l->st.blocked)				/* waiting on the radio: take the rest off the ring */
		batch += dl_absorb(li);
	return batch;
}

/* ---- batch end: doorbells, then the per-batch and per-1024-batch telemetry ---- */
LANEFN void dl_batch_end(const u32 li, u32 batch)
{
	struct lane *const l = &lanes[li];

	DL_PHASE(li, 0x05u);
	if (l->st.stash_n)
		dl_rf_drain(li);
	LOC_CRUMB(0x7au);
	if (l->cfg.rf_pa == LANE_RFB_PA(li))		/* drain RXFILL entries before the doorbell; in IMEM */
		tcm_drain((void *)LANE_RFB_PA(li));	/* the non-posted moveio writes already completed */
	LOC_CRUMB(0x7bu);
	dl_ring_rxfill(li);				/* RXFILL PROD -- BEFORE RXDESC CONS */
	dl_ring_cons(li);
	DL_PHASE(li, 0x06u);
	DIAG_CRUMB(CRUMB_PHASE2, li + 2u, 0x47u | (l->st.it << 8));
	if (batch && mmio_pa(l->cfg.tr.hp_pa)) {
		tcl_barrier(&l->cfg.tr);
		dl_ring_tcl(li);
		dl_aql_start(li);
	}
	DIAG_CRUMB(CRUMB_PHASE2, li + 2u, 0x48u | (l->st.it << 8));
	DL_PHASE(li, 0x07u);
	lane_ctr_pub(li, DL_CTR_REAPED, l->st.dlreaped);
	lane_ctr_pub(li, DL_CTR_RESOLVED, l->st.resolved);
	DIAG_CRUMB(CRUMB_PHASE2, li + 2u, 0x09u | (l->st.it << 8));
	DIAG_CRUMB(CRUMB_LREAP, li + 2u, l->st.dlreaped);
	DIAG_CRUMB(CRUMB_LRES,  li + 2u, l->st.resolved);
	lane_ctr_pub(li, DL_CTR_COMPLETED, l->st.dlcompleted);
	lane_ctr_pub(li, DL_CTR_PASS, l->st.it);
	/* everything else is forensic: refreshed every 1024 batches (and on the idle path), not
	 * per batch -- 40 uncached writes per ~80-frame batch was the last per-frame-scale bus
	 * cost left on this path */
	if ((++l->st.lc & 0x3ffu) == 0u) {
		dl_pub_forensic(li);
		/* the mailbox aggregates: uncached moveio, never a cached store + flush (three lanes
		 * flushing on their own 1024-pass boundary were the last cache-op source in the loop) */
		mb_pub_io(dl_reaped, l->st.dlreaped);
		mb_pub_io(dl_resolved, l->st.resolved);
		mb_pub_io(dl_completed, l->st.dlcompleted);
		mb_pub_io(dl_missed, l->st.missed);
		mb_pub_io(dl_throttled, l->st.throttled);
		mb_pub_io(dl_badbuf, l->st.dlbadbuf);
		mb_pub_io(dl_corrected, buftab_corrected);
		mb_pub_io(fp_injected, g_fp_injected);
		mb_pub_io(fp_seeded,   g_fp_seeded);
		mb_pub_io(refg_dup, g_refg_dup);	/* moveio too: no cache op left in the loop */
		mb_pub_io(refill_nopd, g_refill_nopd);
		mb_pub_io(ul_throttled, g_ul_throttled);
		mb_pub_io(ul_db_rung, g_ul_db_rung);
		mb_pub_io(dl_wbm_ok, g_wbm_ok);
		mb_pub_io(dl_wbm_err, g_wbm_err);
		mb_pub_io(dl_wbm_laststat, g_wbm_laststat);
		/* heartbeat is tid0's alone (nss_lib.c ticker): a second writer here made the host's
		 * readout non-monotonic */
		mb_pub_io(nss_pass, l->st.it);
	}
}
