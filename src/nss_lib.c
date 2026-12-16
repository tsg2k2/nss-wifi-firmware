// SPDX-License-Identifier: GPL-2.0-only
/* nss_lib.c - NSS UBI firmware SHARED LIBRARY (datapath + runtime).
 *
 * This is the composable core, NOT an entry point. A variant's composition root
 * (src/mains/<variant>.c) #includes this file and then defines nss_main() -- the
 * symbol crt.S calls after boot. So "nss_main" is no longer a monolith with a
 * runtime go-dispatch; it is a per-variant main built on top of this library.
 *
 * The library provides (via TU-fragment #includes, one translation unit):
 *   globals/helpers, ISR, reap_ring, the HMT lane engines (nss_hmt_engines.c,
 *   build-selected via HMT_LANE_ENGINE), hmt_thread/hmt_aggregator, the per-frame
 *   datapath stages (nss_stages.c), and the dl_go10/rx_datapath loops (nss_dl.c).
 *   It defines NO entry point. Variant-SPECIFIC code (the lat/thru microbench bodies,
 *   each diag probe) lives in its own main (src/mains/*.c), NOT here -- the library
 *   is only the SHARED datapath+runtime.
 *
 * Original frame-extract/inject design notes follow (still the datapath contract):
 * ath11k ETHERNET decap (frame_mode=2): buffer = [hal_rx_desc][l3_pad][802.3 frame];
 * frame_start = buf + desc_sz + l3_pad, len = msdu_len; desc_sz + l3_pad/msdu_len/decap
 * field {offset,mask} are PUBLISHED by ath11k per-device (handoff) -- no hardcoded HW
 * offsets. The egress codec (wired EDMA inject vs WiFi TCL) is the pluggable seam.
 */
#include "common/types.h"

#include "common/hal_ath11k.h"

#include "common/mbox.h"

#include "common/platform.h"
#include "common/region.h"	/* region-typed access enforcement (validates the reachability map each build) */
#include "common/mb_io.h"	/* typed cross-agent mailbox accessors (mb_rd/mb_peek/mb_pub) -- the sanctioned
				 * way the datapath touches MB; bodies pre-poison so naked nss_* on &MB->f.v is banned */
#include "common/bufown.h"	/* buffer-ownership token: a pool buffer reaches RXFILL only through
				 * RXFILL_POST, which needs a bufown_t -- so a recycle must state whether it
				 * is by PROVENANCE (never handed out) or by PROOF (a foreign descriptor named
				 * it and the identity clauses passed). Encodes the "a handle is an index, not
				 * an identity" rule. */

/* TX/downlink egress helpers (the surviving stages: TCL egress codec + dst-MAC->vdev
 * resolve) that hmt_tcm_reap_full composes via the PL_TX_* seam. */
#include "nss_stages.c"	/* per-frame egress stages -- TU fragment */

/* ISR-thread context (set once at arm). Shared with thread1's handler; thread0
 * only writes it before activating thread1, so no concurrent access. */
/* crt.S runtime primitives used by the datapath below. */
void nss_suspend(void);
void nss_yield(void);


#include "nss_hmt_engines.c"	/* HMT lane engine (hmt_tcm_reap_full) -- TU fragment */

/* Doorbell-guard telemetry for mmio_ok() in common/region.h: a refused ring is
 * counted here and its address kept, so the lane engine can publish it instead of
 * the box vanishing into a PCIe Unsupported Request + SoC reset. */
u32 g_mmio_refused;
u32 g_ul_egress_refused;
u32 g_mmio_lastpa;

void hmt_thread(u32 tid)
{
	/* SINGLE-ROLE lane dispatch: worker lanes are HW tid 2..LANE_COUNT (logical lane =
	 * tid-1), fixed at BUILD -- crt.S spawned exactly tid 1..LANE_COUNT and there is no
	 * MB->hmt_n.v mode/count word any more. HW tid1 has a reset-vector
	 * activation race that never reaps on this silicon, so it parks. */
	/* ★ BOOT BREADCRUMB: stamp that THIS HW context reached the
	 * C dispatch, with its HW tid. Proves the reset-vector re-entry + tid detection routed
	 * the context here at all (the first thing to check when a worker never comes up). */
	BC_INIT(tid, BC_DISPATCH | (tid << 16));	/* ASSIGN: seed this context's word clean (stale DDR=0xff) */
	if (tid >= 2u && tid <= (u32)LANE_COUNT)
		hmt_tcm_reap_full(tid - 1u);	/* this lane's own ring-set; never returns */
	for (;;)				/* tid1 (dead context) + any stray tid: park */
		nss_suspend();
}

/* ★ WORKER-CONTEXT PROBE. tid0 reads a stalled worker context's banked PC and trap_cause
 * (nss_ctx_pc/nss_ctx_trap, crt.S) and publishes them to MB->wpc/wtrap, so a hung lane is
 * located by its PC rather than by crumb gaps. Host word wctx_mode: 0 samples a worker only
 * once its pass counter has stalled for ~3.7 s (a context's registers are read only while it
 * is halted); 1 samples every 64 ticks. The pass counter is moveio-published by the lane, so
 * tid0 invalidates before reading it. */
#if NSS_DIAG		/* the worker-context probe: a hang locator, DIAG image only */
static void wctx_sample(u32 hb)
{
	static u32 mode, last_pass[2], still[2], livepub[2];
	u32 i;

	if ((hb & 0xfffu) == 0u) {			/* rare invalidating read of the host knob */
		mode = mb_peek(wctx_mode);
		if (mode > 2u)				/* untrusted input: nomap DDR survives a warm reboot */
			mode = 0u;
	}
	if (mode == 2u)
		return;
	for (i = 0; i < 2u && 2u + i <= (u32)LANE_COUNT; i++) {
		/* engines publish to rxdesc_ring(HW_tid - 1) -- see the refill min-scan below */
		nomap_t r = nomap_off(rxdesc_ring(1u + i), DL_CTR_PASS);
		u32 pass, frozen;

		nomap_spin(r);				/* invalidate: the lane wrote it with moveio */
		pass = nomap_rd_peer(r);
		if (pass == last_pass[i]) {
			if (still[i] < 0xffffu) still[i]++;
		} else {
			still[i] = 0; last_pass[i] = pass;
		}
		/* ★ The lane publishes `pass` only every 1024 passes, which on
		 * an IDLE lane is ~0.7 s apart, while the heartbeat runs
		 * ~1132/s, so this is called every ~57 ms and a 4-sample window (~230 ms) would flag a
		 * healthy idle worker FROZEN. 64 samples = ~3.7 s > 5 publish periods: nothing a
		 * live lane does looks like that. A hung lane still surfaces within 4 s. */
		frozen = still[i] >= 64u;		/* called every 64 ticks: 64 = 4096 ticks (~3.7 s) stalled */
		if (mode == 0u && !frozen) {
			/* ★ A PARKED pre-arm lane (pass stuck at 0) trips the freeze once; if mode 0
			 * then never wrote the row again, the stale FROZEN pc/trap would survive the
			 * arm and read as a live hang. Publish the LIVE
			 * state once per un-freeze (bit30, pc cleared) so the row always describes
			 * the lane's CURRENT state; the halt/read is still only done when frozen. */
			if (livepub[i] == 0u) {
				livepub[i] = 1u;
				mb_pub_io_a(wpc,   i, 0u);		/* line 0x200: moveio, as every writer */
				mb_pub_io_a(wtrap, i, 0x40000000u);
			}
			continue;
		}
		livepub[i] = 0u;
		/* The banked read is valid only for a HALTED context (a running
		 * one returns tid0's own pc). Halt just this worker for the two reads, then resume
		 * it; in mode 0 it has not advanced in ~3.7 s anyway, in mode 1 this IS the
		 * perturbation under test. */
		{
			u32 pc, trap;

			nss_ctx_halt(1u << (2u + i));
			pc   = nss_ctx_pc(2u + i);
			trap = nss_ctx_trap(2u + i);
			nss_ctx_run(1u << (2u + i));
			mb_pub_io_a(wpc,   i, pc);
			mb_pub_io_a(wtrap, i, trap | (frozen ? 0x80000000u : 0u));
		}
	}
}
#endif /* NSS_DIAG */

void hmt_aggregator(void)
{
	u32 hb = 0, t;

	/* tid0: the single-role AGGREGATOR/keep-alive. The datapath runs on the worker lanes
	 * (hmt_tcm_reap_full, tid2..LANE_COUNT), each publishing its own telemetry to its ring
	 * diag block. tid0 just stays awake and sums the per-lane reaped counters into
	 * MB->total.v for host-side throughput sampling. No MB->hmt_n.v, no IMEM SPSC handoff, no
	 * worker "kick": the lanes cooperatively stall-yield (idle_yield), they never suspend,
	 * so there is nothing to wake -- and tid0's own nss_inv DDR-miss stalls below are the
	 * block-MT yield points that let the lanes run while tid0 loops. */
	*LIVE = 0xCAFE000Cu;    nss_flush((void *)LIVE);
	/* heartbeat/done/total share mailbox line 0x200 with the lanes' wpc/wtrap readout: every
	 * writer of the line publishes by moveio, so no thread's writeback carries a stale copy of
	 * another's words. */
	mb_pub_io(done, 0xC0DE000Cu);
	/* THE TICKER. tid0 paces the worker lanes: every tick it raises their wake bits (nss_int_set0,
	 * the proven software resume), and a lane with nothing to do suspends until the next one.
	 * Between ticks tid0 itself either suspends on the core's realtime comparator (RTCOM against
	 * the 25 MHz MPTVAL, latching int_stat0 bit 30: a core-internal source, so the route register
	 * the host doorbell lacks does not apply) -- the whole core then idles when the lanes do -- or,
	 * when the comparator did not fire at the probe below, spins bus-silently in registers as it
	 * did before (the QGIC H2N doorbell never reaches a cold-booted core's
	 * int_stat, so that wake was never an option). Either
	 * way MB->tick says which, and the lanes' clear mask (NSS_LANE_CLR0) never touches bit 30:
	 * a lane eating tid0's latch would park the core for good. */
	u32 tick_mode = NSS_FW_TICK_SPIN, deadline = 0, per;
	u32 seen0 = 0, seen1 = 0, seen2 = 0, seen3 = 0;

	nss_int_clr0(NSS_RT_WAKE);
	deadline = nss_timer_rd(NSS_UBI_TIMER_MPTVAL) + 2500u;	/* 100 us out */
	nss_timer_wr(NSS_UBI_TIMER_RTCOM, deadline);
	for (t = 0; t < 400000u; t++) {				/* a bounded ~1 ms of register spin */
		if (nss_int_stat0() & NSS_RT_WAKE) {
			tick_mode = NSS_FW_TICK_HW;
			break;
		}
	}
	mb_pub(tick, tick_mode | (UL_TICK_MPT << 8));
	if (tick_mode == NSS_FW_TICK_HW) {
		nss_int_mask0(NSS_RT_WAKE);		/* tid0 wakes on the realtime comparator alone */
		deadline = nss_timer_rd(NSS_UBI_TIMER_MPTVAL);
	}
	for (;;) {
		u32 sum = 0;

		for (t = 2u; t <= (u32)LANE_COUNT; t++)
			sum += nomap_rd_peer(nomap_off(rxdesc_ring(t), 0x4000u));	/* ★ PLAIN peer-thread read — NO sync_inv:
				* tid0 must issue ZERO `sync`s. Under bidir the worker (tid2) syncs at high rate on every
				* doorbell; a 2nd concurrent sync source (tid0's old nomap_rd sync_inv) is the ≥N-thread
				* sync-hazard -> AXI/pipeline lock. Telemetry can be cache-stale; correctness doesn't need it. */
		mb_pub_io(total, sum);
		mb_pub_io(heartbeat, ++hb);
#if NSS_DIAG
		if ((hb & 0x3fu) == 0u)
			wctx_sample(hb);
#endif
		/* DIAG for the event-wake experiments: which interrupt sources have EVER latched in the
		 * four int_stat banks, sampled here while the idle lanes are still parked (a lane clears
		 * banks 1-3 whenever it parks, so this is the window in which a peripheral latch -- an
		 * EDMA ring, the H2N doorbell -- survives long enough to be seen). OR-accumulated,
		 * published every 64 ticks to MB->int_seen[]. Costs four register reads per tick. */
		seen0 |= nss_int_stat0(); seen1 |= nss_int_stat1();
		seen2 |= nss_int_stat2(); seen3 |= nss_int_stat3();
		if ((hb & 0x3fu) == 1u) {
			mb_pub_a(int_seen, 0, seen0); mb_pub_a(int_seen, 1, seen1);
			mb_pub_a(int_seen, 2, seen2); mb_pub_a(int_seen, 3, seen3);
		}
		/* Tick: wake the worker lane(s) to drain their rings, then wait for the next tick. Between
		 * ticks the workers are suspended and tid0 touches only registers and its I-cache, so the
		 * AXI/DDR/WCSS buses stay idle for the WCSS beacon DMA. MB->heartbeat.v counts ticks. */
		/* a lane blocked on its radio since the last tick asked for the next one soon
		 * (NSS_FAST_TICK_REQ): read and clear the request BEFORE the wake, so a lane that
		 * blocks again after it asks again for the tick after */
		per = (nss_int_stat0() & NSS_FAST_TICK_REQ) ? UL_TICK_FAST_MPT : UL_TICK_MPT;
		nss_int_clr0(NSS_FAST_TICK_REQ);
		if (g_dl_hot) {			/* a lane had downlink traffic: tick fast a while */
			g_dl_hot--;
			per = UL_TICK_FAST_MPT;
		}
		nss_int_set0(NSS_LANE_WAKE);	/* proven software resume of the suspended worker(s) */
		if (tick_mode == NSS_FW_TICK_HW) {
			u32 now = nss_timer_rd(NSS_UBI_TIMER_MPTVAL);

			/* the next deadline on the same grid (no skew); one that is already near or past
			 * -- a long pass, the first tick -- is re-based from now, never left in the past */
			deadline += per;
			if ((s32)(deadline - now) < (s32)(per / 4u))
				deadline = now + per;
			/* clear the latch of the tick that woke us FIRST: RTCOM still holds that old value, and
			 * an equality match on it cannot recur for a whole MPTVAL wrap (171 s). Then arm, then
			 * make sure the armed value is still ahead of MPTVAL (the Ubicom32 port's timer_reset
			 * does the same): the comparator is an EQUALITY match, so a value already behind it
			 * would never fire and tid0 would sleep for good -- the lanes with it. */
			nss_int_clr0(NSS_RT_WAKE);
			for (;;) {
				nss_timer_wr(NSS_UBI_TIMER_RTCOM, deadline);
				if ((s32)(deadline - nss_timer_rd(NSS_UBI_TIMER_MPTVAL)) > 0)
					break;
				deadline = nss_timer_rd(NSS_UBI_TIMER_MPTVAL) + per;
			}
			do
				nss_suspend();
			while (!(nss_int_stat0() & NSS_RT_WAKE));	/* a wake by anything else: back to sleep */
		} else {
			nss_spin(UL_TICK_SPIN);		/* bus-silent register delay until the next tick */
		}
	}
}




