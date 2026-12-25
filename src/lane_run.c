// SPDX-License-Identifier: GPL-2.0-only
/* lane_run.c -- the worker-lane engine: boot, config, then the reap loop forever. TU fragment.
 *
 * ONE pass = uplink reap (if granted) -> WBM drain + recycle -> detect -> either an idle
 * suspend or a bounded consume batch (reap -> egress_tcl -> track in flight) + doorbells.
 * Each lane does all of it on its OWN ring set; nothing is shared between lanes but code.
 *
 * lane_run(li) is inlined once, into hmt_lane_engine, with li at run time: every worker runs the
 * same code on its own lanes[li] (lane.h). */

LANEFN void lane_run(const u32 li)
{
	struct lane *const l = &lanes[li];

	l->st.dl_ne = 512u; l->st.rf_ne = 512u; l->st.rf_bsz = DL_BUFSZ; l->st.dlcompleted = 0u;
	dl_publish_build(li);
	dl_config(li);
	for (l->st.it = 0; ; l->st.it++) {
			u32 inflight, dv, batch, wdn;

		if (!l->st.it) BC_MARK(li + 2u, BC_REAPLOOP);
		DIAG_CRUMB(CRUMB_PHASE2, li + 2u, 0x01u | (l->st.it << 8));
		if (l->st.it < 8u) {
			l->st.bc3 |= 0x01u; DIAG_CRUMB(CRUMB_BC3, li + 2u, l->st.bc3);
			l->st.loopk_acc |= 2u << (l->st.it * 4u);
			DIAG_CRUMB(CRUMB_LOOPK, li + 2u, l->st.loopk_acc);
		}
		/* liveness on EVERY path at the idle cadence: the host's F1.2 gate resumes native
		 * reap (a double-own) if this word freezes, and a loaded pass is long */
		if ((l->st.it & (FW_PASS_IDLE_CADENCE - 1u)) == 0u)
			mb_pub_io(nss_pass, l->st.it);
		dl_perf_tick(li);			/* PERF METER: one timer read per pass */

		DL_PHASE(li, 0x02u);
		dl_ul_pass(li);
		DL_PHASE(li, 0x03u);
		DIAG_CRUMB(CRUMB_PHASE2, li + 2u, 0x03u | (l->st.it << 8));

		wdn = dl_wbm_pass(li);
		inflight = DL_INFLIGHT(l->st.resolved, l->st.dlcompleted);

		dv = dl_detect(li) | lane_bls[li].n;	/* a frame on the ring or in the backlog */
		if (dv == 0u) {
			/* The uplink had frames: reap again now instead of sleeping to the next
			 * tick, which hands the server a tick's worth of data at once (doc 6.37). */
			if (l->st.ulwork) {
				dl_host_flush(li);	/* the pass ends here: ring what it published */
				continue;
			}
			dl_idle_pass(li);
			continue;
		}
		if (l->st.it < 8u) { l->st.bc3 |= 0x20u; DIAG_CRUMB(CRUMB_BC3, li + 2u, l->st.bc3); }
		if (!l->st.primed)
			dl_prime(li);
		DIAG_CRUMB(CRUMB_PHASE2, li + 2u, 0x41u | (l->st.it << 8));
		DL_PHASE(li, 0x04u);
		DIAG_CRUMB(CRUMB_PHASE2, li + 2u, 0x04u | (l->st.it << 8));
		if (lane_dbs[li].gone) {	/* a frame that came after the shed: the next pass drops it */
			dl_host_flush(li);
			continue;
		}
		batch = dl_consume(li, inflight);
		dl_batch_end(li, batch);
		dl_host_flush(li);		/* one host ring per pass, after its last publish */
		/* PERF METER: downlink work was pending and nothing moved -- no frame egressed (the
		 * in-flight cap, a full TCL ring, a descriptor not yet visible), no completion, no
		 * uplink frame: the pass was waiting, not working (dl_perf_tick charges it to WAITT) */
		if (!batch && !wdn && !l->st.ulwork) {
			l->st.pass_wait = 1u;
			/* blocked on the radio (the cap, a full TCL ring): nothing this lane does
			 * before the next completion changes that, so wait off the pipeline */
			if (l->st.blocked)
				dl_wait_pass(li);
		}
	}
}

/* ONE engine for every worker lane: lane_run with the lane index at run time. Literal-specialized
 * copies per lane are not needed: the "frame-slot compiler bug" they guarded against was the
 * crt.S worker-stack overlap (docs/worker-stack-overlap.md). */
#define LANE_ENGINE __attribute__((section(".tcmtext"), noinline, optimize("O1")))

LANE_ENGINE static void hmt_lane_engine(const u32 li) { lane_run(li); }

/* ★ THE LANE'S STACK IS ITS OWN. crt.S gives HW thread t the stack below
 * TCM_STACK_BASE + t * stride. A reversed shift there once put every worker's stack 60 B from
 * the next one, and the lanes overwrote each other's frames (docs/worker-stack-overlap.md). Measure where this thread's frame actually is -- the address of a local,
 * not crt.S's arithmetic -- and refuse to run on a stack that is not the lane's own region.
 * build/stack-lint.sh checks the other half: the deepest call chain fits the stride. */
#ifdef TCM_STACK_BASE
static __attribute__((noinline)) u32 lane_stack_ok(u32 hwtid)
{
	u32 probe = hwtid;
	u32 here = (u32)&probe;
	u32 top = (u32)TCM_STACK_BASE + (hwtid << TCM_STACK_STRIDE_LOG2);

	return (here < top && here >= top - (1u << TCM_STACK_STRIDE_LOG2)) ? 1u : 0u;
}
#else
#define lane_stack_ok(hwtid)	1u		/* host builds: no TCM stacks */
#endif

/* hmt_thread's entry: logical lane = HW tid - 1. */
LANE_ENGINE static void hmt_tcm_reap_full(u32 tid)
{
	if (!lane_stack_ok(tid + 1u)) {
		BC_MARK(tid + 1u, 0xE1u);	/* the stack is not this lane's: park loudly */
		for (;;)
			nss_yield();
	}
	if (tid >= 1u && tid <= NSS_NWORKERS)
		hmt_lane_engine(tid - 1u);
	BC_MARK(tid + 1u, 0xE0u);		/* unspecialized tid: park loudly */
	for (;;)
		nss_yield();
}
