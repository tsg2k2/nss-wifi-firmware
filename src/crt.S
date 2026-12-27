/* SPDX-License-Identifier: GPL-2.0-only */
/* crt.S - NSS from-scratch runtime: HW bring-up + BSS-zero + C startup + cache helpers. */

/* ===== build-time layout constants =====
 * Named, single-location replacements for the formerly-scattered magic addresses.
 * Each is .ifndef-guarded so the legacy build_*.sh scripts keep working at the
 * historical defaults, while gen.sh overrides per-variant knobs via --defsym
 * (currently LANE_COUNT). The fixed on-chip TCM partition mirrors tcm.lds.inc. */
.ifndef LANE_COUNT
.set	LANE_COUNT, 9			/* HMT worker lanes tid 1..LANE_COUNT (wifi-rxtx8: tid1 parks, tid2..9 = 8 lanes) */
.endif
.ifndef TCM_BASE
.set	TCM_BASE, 0x3f000000		/* on-chip TCM base (core-local), == scrub start */
.endif
.ifndef TCM_TOP
.set	TCM_TOP, 0x3f030000		/* TCM end (192 KB), == scrub end */
.endif
.ifndef TCM_STACK_BASE
.set	TCM_STACK_BASE, 0x3f01e000	/* per-lane stack base (high TCM data bank); sp = base + tid*stride, tid9 -> 0x3f030000 */
.endif
.ifndef TCM_STACK_STRIDE_LOG2
.set	TCM_STACK_STRIDE_LOG2, 13	/* 0x2000 = 8 KB per lane */
.endif

/* ★ GLOBAL CACHE-OP LOCK: a `sync` can deadlock when concurrent speculative syncs from
 * different HW threads get canceled, so every runtime sync sequence holds a spinlock in
 * scratchpad1 (bit 26; the per-thread-atomic `bset` is hardware-arbitrated across HW threads,
 * and the bit sits above the low-16 per-thread interrupt bits). Only one thread issues a `sync`
 * at a time. The lock spans only the short sync sequence, never a yield/suspend, so a holder
 * always makes progress under block-MT round robin and releases. */
/* ★ EXCEPTION-RING LOCK: the exception ring has one produce and one reclaim sequence, and the
 * host's drain depends on exc_cons having a single in-order writer, so the workers share it
 * under mutual exclusion: the same hardware-arbitrated TAS as the cache lock, correct for any
 * worker count. Bit 25 sits beside the cache lock's 26. Lock order is exc -> cache, never the
 * reverse (the cache lock is taken and released inside each cache primitive). The exception
 * path is low rate (EAPOL, broadcast, flow seeds), so serializing it costs the datapath nothing. */
.set	NSS_EXC_LOCK_BIT, 25
	.global	nss_exc_lock
nss_exc_lock:			/* void nss_exc_lock(void) */
elk:	bset	scratchpad1, scratchpad1, #25	/* atomic TAS: flags = prior bit */
	jmpne.f	elk				/* already held -> spin (block-MT RR yields to the holder) */
	calli	a5, 0(a5)
	.global	nss_exc_unlock
nss_exc_unlock:			/* void nss_exc_unlock(void) */
	bclr	scratchpad1, scratchpad1, #25
	calli	a5, 0(a5)

/* ★ REFILL-RING LOCK: the SW2RXDMA refill rings have ONE software cursor per
 * pdev shared by every uplink worker. Same
 * TAS shape as the exception lock. Lock ORDER: exc -> rf, never the reverse (exc_reclaim
 * and rbr_reclaim hold exc while they recycle; refill_recycle never takes exc). */
.if LANE_COUNT < 3
.error "LANE_COUNT must be >= 3: every image has two or more workers"
.endif
.set	NSS_RF_LOCK_BIT, 27
	.global	nss_rf_lock
nss_rf_lock:			/* void nss_rf_lock(void) */
rlk:	bset	scratchpad1, scratchpad1, #27	/* atomic TAS: flags = prior bit */
	jmpne.f	rlk				/* already held -> spin (block-MT RR yields to the holder) */
	calli	a5, 0(a5)
	.global	nss_rf_unlock
nss_rf_unlock:			/* void nss_rf_unlock(void) */
	bclr	scratchpad1, scratchpad1, #27
	calli	a5, 0(a5)

.set	NSS_CACHE_LOCK_BIT, 26
	.macro	CACHE_LOCK
clk\@:	bset	scratchpad1, scratchpad1, #26	/* atomic TAS: flags = prior bit */
	jmpne.f	clk\@						/* already held -> spin (RR yields to holder) */
	.endm
	.macro	CACHE_UNLOCK
	bclr	scratchpad1, scratchpad1, #26
	.endm

/* HMT_SPAWN <tid>: provision HW thread context <tid> (valid per-tid stack + the
 * proven cold recipe) with PC=hmt_worker_entry, then a flushni BARRIER. The
 * barrier (drain the pipeline between consecutive setcsr context-provisions) is
 * the fix that broke the old "2-thread wall" (M1, 12 threads execute). Used only
 * in the gated HMT bench path; the default datapath boot never expands it. */
	.macro	HMT_SPAWN tid, entry
	moveai	a3, #%hi(\entry)
	lea.1	a3, %lo(\entry)(a3)
	moveai	a2, #%hi(NSS_BASE + 0x400000 + (\tid)*0x10000)
	lea.1	a2, %lo(NSS_BASE + 0x400000 + (\tid)*0x10000)(a2)
	movei	d15, #(2*(\tid)+1)
	lsl.4	d15, #14, d15			/* d15 = (tid<<15)|0x4000 selector */
	.word	0x012d910f			/* setcsr csr,d15 */
	jmpt.f	91f
91:	move.4	a0, #0
	move.4	a1, #0
	move.4	sp, a2				/* banked SP = per-tid stack top */
	move.4	a4, #0
	move.4	a5, #0
	move.4	a6, #0
	move.4	d0, #0
	move.4	d1, #0
	move.4	d2, #0
	move.4	d3, #0
	move.4	d4, #0
	move.4	d5, #0
	move.4	d6, #0
	move.4	d7, #0
	move.4	d8, #0
	move.4	d9, #0
	move.4	d10, #0
	move.4	d11, #0
	move.4	d12, #0
	move.4	d13, #0
	move.4	d14, #0
	move.4	d15, #0
	movei	i_range0_hi, #-4
	movei	i_range0_lo, #0
	movei	i_range0_en, #-1
	movei	d_range0_hi, #-4
	movei	d_range0_lo, #0
	movei	d_range0_en, #-1
	move.4	pc, a3				/* banked PC = hmt_worker_entry */
	.word	0x012d9000			/* setcsr csr,#0 (deselect) */
	jmpt.f	92f
92:	jmpt.t	93f				/* extra pipe flushes */
93:	jmpt.f	94f
94:	moveai	a0, #%hi(NSS_BASE + 0x210200)
	lea.1	a0, %lo(NSS_BASE + 0x210200)(a0)
	flushni	(a0)				/* BARRIER: pipeline drain between spawns */
	.endm

	.section .start,"ax"
	.global	_start
_start:
	nop
	jmpt.t	1f
	.word	0x00009526
	.word	NSS_BASE + 0x20000	/* meminfo map ptr (offset 0xc); .map @ BASE+0x20000 (BSS grew w/ hmt_spsc[] handoff) */
	.word	0x00009530
	.word	0, 0, 0
	.word	0x6a6d6463
	.word	0
1:	/* Secondary HW threads (tid != 0) ALSO enter here (the reset vector) when
	 * activated -- the activated thread starts at the reset vector, NOT the
	 * move.4-pc value we banked. ROLE SWAP: tid1 is the DATAPATH thread -> route it
	 * straight to nss_main (it uses the SP/ranges the activation banked, stays
	 * int-masked, and never suspends, so QGIC ints never target it). tid0 (the boot
	 * thread) falls through, activates tid1, then becomes the QGIC-woken REAPER --
	 * the ONLY suspended+unmasked thread, so no int-arbitration conflict. */
	lsr.4	d14, rosr, #0x2
	and.4	d14, #31, d14
	cmpi	d14, #0
	jmpeq.t	7f			/* tid0 -> normal boot */
	/* tid1 (datapath): the activation banked its ranges/sp/int_mask but NOT the
	 * prologue's per-thread cfg, so nss_main's cache ops (flushni/flush) misbehave/
	 * fault. Enable the write-back D-cache (prologue 0x114 `bset cfg,#0x18` does this
	 * for tid0) before entering nss_main. */
	.word	0x2168c168		/* bset cfg,cfg,#0x18 (gas rejects the mnemonic) */
	/* SINGLE-ROLE (wifi-rxtx8): tid0 ALWAYS spawns the worker lanes below, so every
	 * secondary thread that re-enters the reset vector IS a worker -> route it
	 * unconditionally to hmt_worker_entry. No MB->hmt_n read: the lane count is fixed
	 * at build (LANE_COUNT), never a runtime mode/count word.
	 * tid1 is routed here too and parks inside hmt_thread (dispatch is tid>=2). */
	jmpt.t	hmt_worker_entry
7:	.word	0x01066100
	.word	0x01076101
	call	a5, chip_init
	.word	0xc9730fff
	.word	0x2174a174
	.word	0x21740174
	.word	0x21740974
	.word	0x21741174
	.word	0x124f112e
	.word	0x490f781f
	.word	0x160f7801
	.word	0x2161f961
	.word	0xd5bfffff
	.word	0x0153610f
	.word	0xd6a00001
	.word	0xd6e00001
	.word	0xd6a00001
	.word	0xd6e00001
	.word	0xc980fffc
	.word	0xc9880000
	.word	0xc990ffff
	.word	0xc998fffc
	.word	0xc9a00000
	.word	0xc9a8ffff
	.word	0xc981fffc
	.word	0xc9890000
	.word	0xc991ffff
	.word	0xc999fffc
	.word	0xc9a10000
	.word	0xc9a9ffff
	.word	0xc982fffc
	.word	0xc98a0000
	.word	0xc992ffff
	.word	0xc99afffc
	.word	0xc9a20000
	.word	0xc9aaffff
	.word	0xc983fffc
	.word	0xc98b0000
	.word	0xc993ffff
	.word	0xc99bfffc
	.word	0xc9a30000
	.word	0xc9abffff
	.word	0xc99cfffc
	.word	0xc9a40000
	.word	0xc9acffff
	.word	0xc99dfffc
	.word	0xc9a50000
	.word	0xc9adffff
	.word	0xc9b0ffff
	.word	0xc9b1ffff
	.word	0xc9b2ffff
	.word	0xc9b3ffff
	.word	0xc9b8ffff
	.word	0xc9b9ffff
	.word	0xc9baffff
	.word	0xc9bbffff
	.word	0xc9bcffff
	.word	0xc9bdffff
	.word	0x014d6000
	.word	0x2168c168
	.word	0x014960ff
	.word	0x014a60ff
	.word	0x014b60ff
	.word	0x014c60ff
	.word	0x015760ff
	.word	0x01586000
	.word	0x01596000
	.word	0x01606000
	.word	0x01616000
	.word	0x01626000
	/* NOTE: no cache-RAM init here. Running the controller's cache-RAM init loops (0x3c000600 /
	 * 0x3c000500) at this point corrupts the already-working cache on both cores (sync hangs), so
	 * that sequence is deliberately left out. */
	/* 0x140: stack, BSS-zero, call nss_main(); spin on return.
	 * tid0's sp top: NSS_BASE + 0x280000, growing down through the DECLARED carve
	 * NSS_RGN_TID0STK [0x40278000, 0x40280000) (common/region.h; asserted there against
	 * NSS_TID0_STACK_TOP_OFF -- change both together). */
	moveai	sp, #%hi(NSS_BASE + 0x280000)
	lea.1	sp, %lo(NSS_BASE + 0x280000)(sp)
	moveai	a1, #%hi(__bss_start)
	lea.1	a1, %lo(__bss_start)(a1)
	moveai	a0, #%hi(__bss_end)
	lea.1	d0, %lo(__bss_end)(a0)
	jmpt.t	3f
2:	move.4	(a1)4++, #0
3:	sub.4	#0, a1, d0
	jmpne.t	2b
	/* TCM-BSS zero: the HMT-shared working set lives in on-chip TCM (.tcmbss
	 * @0x3f000000, NOLOAD -> not in the DDR image). Zero it here on tid0 BEFORE the
	 * HMT_SPAWN below activates any worker -> no init race. TCM is normal coherent
	 * SRAM (write+readback and cross-lane coherence verified on hardware). */
	/* SCRUB ALL TCM (0x3f000000..0x3f030000): REQUIRED -- zeroing only .tcmbss hangs
	 * the datapath early, so the full scrub is a fix, not the bug. Zero before the .tcmtext copy. */
	moveai	a1, #%hi(TCM_BASE)
	lea.1	a1, %lo(TCM_BASE)(a1)
	moveai	a0, #%hi(TCM_TOP)
	lea.1	d0, %lo(TCM_TOP)(a0)
	jmpt.t	5f
4:	move.4	(a1)4++, #0
5:	sub.4	#0, a1, d0
	jmpne.t	4b
	/* GLOBAL INTERRUPT ENABLE: the prologue set global_ctrl=0 (interrupts globally
	 * OFF) -- so a suspended thread never wakes on an int. global_ctrl bit0 must be
	 * set before the first `suspend`. Set it here so int_set/HW ints actually resume
	 * suspended threads (required for the bootstrap handshake + the ISR fire). */
	bset	global_ctrl, global_ctrl, #0x0
	/* HMT BENCH GATE: if MB->hmt_n != 0, spawn 11 worker contexts (barrier'd) +
	 * become the aggregator (tid0). Default (hmt_n==0) falls through to the
	 * validated single-thread datapath -- byte-behaviour of nss_main unchanged. */
	/* ★ CODE-FROM-TCM: copy .tcmtext (DDR LMA -> TCM VMA 0x3f004000) on tid0 unconditionally. The
	 * datapath code runs from TCM, which takes DDR instruction fetch off the NoC/AXI bus, where it
	 * contends with heavy ingress DMA and can livelock the reap loop. Then write back + invalidate
	 * the TCM range so the copied bytes reach SRAM and I-fetch reads them from TCM, not from a
	 * shadowing D-cache line, before main() runs. */
	moveai	a0, #%hi(__tcmtext_start)
	lea.1	a0, %lo(__tcmtext_start)(a0)	/* dst VMA (TCM) */
	moveai	a1, #%hi(__tcmtext_lma)
	lea.1	a1, %lo(__tcmtext_lma)(a1)	/* src LMA (DDR image, loader-placed) */
	moveai	a2, #%hi(__tcmtext_end)
	lea.1	d0, %lo(__tcmtext_end)(a2)	/* dst end VMA */
	jmpt.t	31f
30:	move.4	(a0)4++, (a1)4++		/* copy 4B (size is ALIGN(32) -> exact) */
31:	sub.4	#0, a0, d0
	jmpne.t	30b
	moveai	a0, #%hi(__tcmtext_start)
	lea.1	a0, %lo(__tcmtext_start)(a0)
	moveai	a2, #%hi(__tcmtext_end)
	lea.1	d0, %lo(__tcmtext_end)(a2)
	jmpt.t	33f
32:	flush	(a0)				/* writeback + INVALIDATE each 32B line (`flush`,
						 * NOT flushni: invalidating the D line forces I-fetch to read the
						 * code from TCM SRAM instead of a shadowing D-cache copy) */
	lea.1	a0, 32(a0)
33:	sub.4	#0, a0, d0
	jmpne.t	32b
	moveai	a0, #%hi(__tcmtext_start)	/* drain target: first line (already written back) */
	lea.1	a0, %lo(__tcmtext_start)(a0)
	nop					/* drain: pipe pad + sync-deadlock avoidance */
	nop
	nop
	nop
	nop
	.word	0x00180004			/* sync (a0) -- wait for the writebacks to drain */
	flush	(a0)				/* trailing blocking op: TCM code now in SRAM */
	/* NOTE: a full ICCR I-cache invalidate was tried here but is REVERTED -- it
	 * derailed tid0's own boot (no workers spawned). I-cache for the cold TCM region should be
	 * clean on a cold boot anyway; revisit per-line invalidate if needed. */
	/* SINGLE-ROLE SPAWN (wifi-rxtx8): UNCONDITIONALLY spawn the LANE_COUNT worker contexts + become
	 * the aggregator. The datapath is always the fixed N-lane HMT engine, selected at build, never
	 * by a runtime mode word. */
	/* (scratchpad1 is ALREADY zeroed by the reset init above, so the cache-op lock
	 * bit #26 starts clear -- no extra clear needed here; adding one right before the
	 * setcsr spawn HUNG tid0.) */
	/* spawn LANE_COUNT worker contexts (tid 1..LANE_COUNT) */
	/* Lane spawn: LANE_COUNT contexts entering hmt_worker_entry, which dispatches each
	 * tid to its stage by the compile-time scenario map (common/lanes.h + the gen.sh
	 * scenario.gen.h). HMT_SPAWN now takes a per-lane entry, so a future pipeline-parallel
	 * scenario can bank distinct stage PCs directly. */
	.set	hmt_tid, 1
	.rept	LANE_COUNT
	HMT_SPAWN hmt_tid, hmt_worker_entry
	.set	hmt_tid, hmt_tid + 1
	.endr
	movei	d6, #0
	move.4	mt_hrt, d6		/* NRT round-robin */
	movei	d7, #((1 << (LANE_COUNT + 1)) - 1)	/* contexts 0..LANE_COUNT high-priority (uniform hpri) */
	move.4	mt_hpri, d7
	movei	mt_dbg_active_set, #-1	/* COLD KEY: all contexts dbg-active */
	move.4	mt_min_delay_en, d6	/* cooperative RR (a nonzero min_delay wedges) */
	movei	d5, #((1 << (LANE_COUNT + 1)) - 2)	/* contexts 1..LANE_COUNT */
	move.4	mt_active_set, d5
	or.4	mt_en, mt_en, d5
	jmpt.f	70f			/* pipe flush x2 */
70:	jmpt.t	71f
71:	jmpt.f	72f
72:	jmpt.t	73f
	/* TCM_ALLTEXT: far calls (moveai + calli) into C, as gcc emits them: `call` reaches +-16 MB of the
	 * caller, and .tcmtext is ~16.7 MB below this DDR boot code -- the linker wraps an out-of-reach
	 * `call` silently (0x43013054 for hmt_aggregator) */
73:
	/* tid0's stack: back to the top of its declared carve (NSS_RGN_TID0STK), whatever the
	 * context provisioning above left in sp. Nothing lives on it here: hmt_aggregator
	 * never returns. */
	moveai	sp, #%hi(NSS_BASE + 0x280000)
	lea.1	sp, %lo(NSS_BASE + 0x280000)(sp)
.ifdef TCM_ALLTEXT
	moveai	a3, #%hi(hmt_aggregator)
	lea.1	a3, %lo(hmt_aggregator)(a3)
	calli	a5, 0(a3)		/* tid0 aggregates the worker counters; never returns */
.else
	call	a5, hmt_aggregator	/* tid0 aggregates the worker counters; never returns */
.endif
	jmpt.t	crt_dead
crt_dead:
	jmpt.t	crt_dead
	/* tid1_park: single-thread design parks the secondary thread. Mask ALL int
	 * sources (so the QGIC wake unambiguously targets tid0's unmasked int_mask1) then
	 * suspend forever. tid1 first fetches when tid0 yields; it parks and stays dormant.
	 * No memory/cache ops -> no uninitialized-DDR/ECC hazard. */
tid1_park:
	move.4	int_mask0, #0
	move.4	int_mask1, #0
	move.4	int_mask2, #0
	move.4	int_mask3, #0
tid1_park_loop:
	suspend
	jmpt.t	tid1_park_loop
	/* HMT worker entry (secondary thread, hmt mode): set this thread's per-tid stack then call
	 * hmt_thread(tid). ★ The per-thread stack lives in on-chip TCM (TCM_STACK_BASE + tid * stride,
	 * 8 KB per thread, growing down) in the high data bank, above the code-fetch banks, not in
	 * DDR: a worker's stack traffic then never goes through its DDR D-cache, where it would evict
	 * the lane's cross-agent descriptor reads. hmt_thread never returns (works or parks). */
hmt_worker_entry:
	lsr.4	d14, rosr, #0x2
	and.4	d14, #31, d14			/* d14 = tid */
	moveai	a2, #%hi(TCM_STACK_BASE)
	lea.1	a2, %lo(TCM_STACK_BASE)(a2)
	/* d13 = tid << STRIDE_LOG2 = tid*stride. ★ Mind the operand order: `lsl.4 d13, #LOG2, d14`
	 * computes 13 << tid instead, which puts every worker sp within ~100 B above TCM_STACK_BASE
	 * and lets the workers overwrite each other's frames (docs/worker-stack-overlap.md).
	 * The assembler wants a literal shift count, hence the .if chain. */
.if TCM_STACK_STRIDE_LOG2 == 13
	lsl.4	d13, d14, #13
.elseif TCM_STACK_STRIDE_LOG2 == 14
	lsl.4	d13, d14, #14
.elseif TCM_STACK_STRIDE_LOG2 == 12
	lsl.4	d13, d14, #12
.else
	.error	"TCM_STACK_STRIDE_LOG2: add a literal lsl.4 arm for this value"
.endif
	move.4	d12, a2
	add.4	d12, d12, d13
	movea	sp, d12				/* sp = per-tid stack top IN TCM */
	/* ★ PER-THREAD D-cache writeback enable (cfg bit 0x18). cfg is per-thread, and a worker enters
	 * here through its banked PC, bypassing the reset vector's `bset cfg,#0x18`. Without it the
	 * worker's D-cache is in the wrong mode and its flush/invalidate misbehave on DDR (stale REO
	 * descriptor reads). */
	.word	0x2168c168			/* bset cfg,cfg,#0x18 -- per-thread D-cache writeback
						 * (took lane2 recycled 1->6). The full range bank that
						 * was here gave no further help + bloated this entry; the
						 * TCM code-execution is the real lever, so keep this lean. */
	/* (reverted: bset scratchpad1,#0x1f -- untested guess; isolate the low-TCM move first) */
	move.4	d0, d14				/* arg0 = tid */
.ifdef TCM_ALLTEXT
	moveai	a3, #%hi(hmt_thread)		/* far call: see hmt_aggregator's above */
	lea.1	a3, %lo(hmt_thread)(a3)
	calli	a5, 0(a3)
.else
	call	a5, hmt_thread
.endif
	jmpt.t	tid1_park			/* safety: park if it ever returns */
	/* ★ The cache/IO helpers live in .tcmtext, so they run from TCM after
	 * the (now unconditional) boot copy. The datapath calls these per-op; keeping them in DDR
	 * would re-introduce the DDR I-fetch bus contention on every flush/inv/moveio under load.
	 * Cold/boot callers still work (the copy completes before any C runs). */
	.section .tcmtext,"ax"
	/* The nss_* cache/IO names are ALIASES of the TCM-resident tcm_* bodies below (the two
	 * sets would be byte-identical copies in the same section). */
	.global	nss_flush, nss_inv, nss_sync_inv, nss_pub, nss_io_read, nss_io_write, nss_io_write_posted
	.set	nss_flush, tcm_flush
	.set	nss_inv, tcm_inv
	.set	nss_sync_inv, tcm_sync_inv
	.set	nss_pub, tcm_pub
	.set	nss_io_read, tcm_io_read
	.set	nss_io_write, tcm_io_write
	.set	nss_io_write_posted, tcm_io_write_posted
	.global	nss_prefetch
nss_prefetch:			/* void nss_prefetch(u32 addr) */
	movea	a0, d0
	prefetch (a0)
	calli	a5, 0(a5)

	/* uncached MMIO/peripheral access. moveio = I/O space; a plain (cached)
	 * move.4 FAULTS on peripherals (EDMA/PPE @0x3axxxxxx), so every EDMA
	 * register access uses moveio.4. ABI: d0=arg0, d1=arg1, d0=ret. */
	.global	nss_io_read
nss_io_read:			/* u32 nss_io_read(u32 addr) */
	movea	a0, d0
	moveio.4 d0, (a0)
	calli	a5, 0(a5)
	.global	nss_io_write
nss_io_write:			/* void nss_io_write(u32 addr, u32 val) */
	movea	a0, d0
	moveio.4 (a0), d1
	calli	a5, 0(a5)
	/* POSTED I/O write (moveiop): the
	 * write retires without the in-order thread stalling for it or holding the
	 * AXI bus, so it can be done every iteration (e.g. the TxCmpl CONS drain)
	 * without the contention that forces the moveio-poll throttle. */
	.global	nss_io_write_posted
nss_io_write_posted:		/* void nss_io_write_posted(u32 addr, u32 val) */
	movea	a0, d0
	moveiop.4 (a0), d1
	calli	a5, 0(a5)

	/* ★ CORE1 BRING-UP: explicitly enable the write-back D-cache + set the FULL
	 * cacheable range (i_range0/d_range0 = [0, 0xfffffffc]) so normal loads from the on-chip TCM
	 * (0x3f) and IMEM (0x38) regions go through the cache instead of stalling as uncached-IO. Same
	 * config the HMT_SPAWN macro applies to worker threads; core1's tid0 boot does not set the
	 * range, so its on-chip loads would hang. Idempotent for core0 (already set). Call FIRST in nss_main. */
	/* ===== TCM-RESIDENT cache/IO helpers (run from on-chip SRAM @0x3f02xxxx) =====
	 * Byte-identical to nss_inv/nss_flush/nss_pub/nss_sync_inv/nss_io_* above, but linked
	 * into .tcmtext so they live in TCM after the boot copy. A TCM-resident reap loop
	 * (hmt_tcm_reap) calls ONLY these -> the entire hot path (loop body + every cache/IO
	 * op) fetches from TCM SRAM, never DDR. That removes the DDR I-fetch <-> D-cache write
	 * buffer arbitration (Ubicom32 Linux cachectl.c: the DDR-side write buffer is "arbitrated with
	 * the I-Cache") which is the documented root of the busy-lane stale-write wall. These
	 * are SEPARATE symbols from nss_* so the default (hmt=0, no TCM copy) datapath never
	 * calls into uninitialised TCM. ABI matches the nss_* twins. */
	.section .tcmtext,"ax"
	.global	tcm_inv
tcm_inv:			/* void tcm_inv(u32 addr) -- flush=invalidate one line */
	movea	a0, d0
	flush	(a0)
	calli	a5, 0(a5)
	.global	tcm_flush
tcm_flush:			/* void tcm_flush(u32 addr) -- flushni=writeback-keep */
	movea	a0, d0
	flushni	(a0)
	calli	a5, 0(a5)
	.global	tcm_sync_inv
tcm_sync_inv:			/* void tcm_sync_inv(u32 addr) -- read-side: nop pad + sync + flush */
	movea	a0, d0
	CACHE_LOCK		/* serialize the sync (cancel-deadlock) */
	nop
	nop
	nop
	nop
	nop
	.word	0x00180004		/* sync (a0) */
	flush	(a0)
	CACHE_UNLOCK
	calli	a5, 0(a5)
	.global	tcm_pub
tcm_pub:			/* void tcm_pub(u32 addr) -- write-side completion (handoff) */
	movea	a0, d0
	flushni	(a0)
	CACHE_LOCK		/* serialize the sync (cancel-deadlock) */
	nop
	nop
	nop
	nop
	nop
	.word	0x00180004		/* sync (a0) */
	flush	(a0)
	CACHE_UNLOCK
	calli	a5, 0(a5)
	.global	tcm_drain
tcm_drain:			/* void tcm_drain(u32 addr) -- nop pad + sync ONLY (no per-line flush) =
				 * drain the write queue to DDR at a BATCH/handoff point. nop×5 = the
				 * Ubicom32 sync-DEADLOCK avoidance (>=3 threads); use per-BATCH, never
				 * per-descriptor (per-desc completion-sync = the documented bad case). */
	movea	a0, d0
	CACHE_LOCK		/* serialize the sync (cancel-deadlock) */
	nop
	nop
	nop
	nop
	nop
	.word	0x00180004		/* sync (a0) */
	CACHE_UNLOCK
	calli	a5, 0(a5)
	.global	tcm_io_read
tcm_io_read:			/* u32 tcm_io_read(u32 addr) */
	movea	a0, d0
	moveio.4 d0, (a0)
	calli	a5, 0(a5)
	.global	tcm_io_write
tcm_io_write:			/* void tcm_io_write(u32 addr, u32 val) */
	movea	a0, d0
	moveio.4 (a0), d1
	calli	a5, 0(a5)
	.global	tcm_io_write_posted
tcm_io_write_posted:		/* void tcm_io_write_posted(u32 addr, u32 val) */
	movea	a0, d0
	moveiop.4 (a0), d1
	/* ★ READ IT BACK. A posted doorbell left in flight while the lane goes on to other uncached
	 * traffic can hang that lane for good: it freezes inside a later moveio (e.g. right after
	 * dl_ring_tcl or the counter publishes), and under a three-radio load worker lanes stop within
	 * seconds, the wired side dying behind their full rings. One uncached read of the same register
	 * completes the posted write before anything else goes out. */
	moveio.4 d0, (a0)
	calli	a5, 0(a5)
	/* ★ DOORBELL: nop×5 -> sync -> flush -> blocking moveio(doorbell). The nop pad + sync drain this
	 * HW thread's write queue, so the prior descriptor writebacks (e.g. egress_tcl's flush of the
	 * TCL data_cmd) are visible in DRAM before the doorbell tells the hardware to DMA-read them. A
	 * bare posted write skips that barrier: the hardware can then read a stale descriptor (bad
	 * frame_pa DMA -> AXI wedge). The sync/flush operand is a cacheable-DDR anchor word
	 * (nss_db_anchor), not the doorbell register; only the final write touches MMIO. The write
	 * is blocking, not posted. NSS_DIAG builds get the traced twin below. */
	.global	tcm_io_doorbell
tcm_io_doorbell:		/* void tcm_io_doorbell(u32 addr, u32 val) */
	movea	a0, d0
	moveai	a3, #%hi(nss_db_anchor)		/* a3 = DDR anchor (call-used reg, own 32B line) */
	lea.1	a3, %lo(nss_db_anchor)(a3)
	CACHE_LOCK		/* serialize the sync (cancel-deadlock) */
	nop
	nop
	nop
	nop
	nop
	.word	0x00186004		/* sync (a3) -- drain outstanding writebacks (the descriptor) */
	flush	(a3)			/* trailing blocking op: completes the sync */
	CACHE_UNLOCK
	moveio.4 (a0), d1		/* BLOCKING doorbell write (A/B) */
	calli	a5, 0(a5)
.ifdef NSS_DIAG
	/* ★ TRACED doorbell (NSS_DIAG): the SAME primitive with a stage crumb (uncached DDR moveio to
	 * crumb_pa) after each of its three blocking points, so a lane latched at PHASE2 0x0c shows
	 * which one it never came back from: 0x0c = spinning in CACHE_LOCK, 0xc1 = in sync/flush,
	 * 0xc2 = in the doorbell write itself, 0xc3 = returned (the C site then writes 0x0d). Only
	 * the 0x0c RXFILL-PROD site calls this; every other doorbell is the plain primitive. */
	.global	tcm_io_doorbell_tr
tcm_io_doorbell_tr:		/* void tcm_io_doorbell_tr(u32 addr, u32 val, u32 crumb_pa) */
	movea	a0, d0
	movea	a4, d2				/* a4 = crumb word (call-used) */
	moveai	a3, #%hi(nss_db_anchor)
	lea.1	a3, %lo(nss_db_anchor)(a3)
	CACHE_LOCK
	movei	d3, #0xc1
	moveio.4 (a4), d3			/* stage: lock held */
	nop
	nop
	nop
	nop
	nop
	.word	0x00186004		/* sync (a3) */
	flush	(a3)
	CACHE_UNLOCK
	movei	d3, #0xc2
	moveio.4 (a4), d3			/* stage: sync+flush done */
	moveio.4 (a0), d1
	movei	d3, #0xc3
	moveio.4 (a4), d3			/* stage: doorbell write issued */
	calli	a5, 0(a5)
.endif
	.text				/* back to DDR-resident code */
	/* the doorbell's DDR anchor: cacheable DDR (.bss), alone on its 32-byte line
	 * so the sync/flush never writes back or invalidates anything a lane is using. */
	.section .bss
	.balign	32
	.global	nss_db_anchor
nss_db_anchor:
	.space	32
	.previous

	/* ===== IRQ completion: ISR thread infrastructure ===== */
	/* int_set0/int_clr0 are GLOBAL: they set/clear bits in int_stat. An ENABLED
	 * thread takes the interrupt iff that bit is set in ITS per-thread int_mask0,
	 * resuming it if it was `suspend`ed. ABI: d0 = bitmask. */
	.global	nss_int_set0
nss_int_set0:			/* void nss_int_set0(u32 mask) */
	move.4	int_set0, d0
	calli	a5, 0(a5)
	.global	nss_int_stat0
nss_int_stat0:			/* u32 nss_int_stat0(void): the GLOBAL int_stat0 (latched sources) */
	move.4	d0, int_stat0
	calli	a5, 0(a5)
	.global	nss_int_stat1
nss_int_stat1:			/* u32 nss_int_stat1(void): bank 1 = sources 32..63 (HW timers syscom[n], peripherals) */
	move.4	d0, int_stat1
	calli	a5, 0(a5)
	.global	nss_int_stat2
nss_int_stat2:			/* u32 nss_int_stat2(void): bank 2 = sources 64..95 */
	move.4	d0, int_stat2
	calli	a5, 0(a5)
	.global	nss_int_stat3
nss_int_stat3:			/* u32 nss_int_stat3(void): bank 3 = sources 96..127 */
	move.4	d0, int_stat3
	calli	a5, 0(a5)
	.global	nss_int_clr0
nss_int_clr0:			/* void nss_int_clr0(u32 mask): clear ONLY these stat0 bits (tid0's
				 * realtime-timer latch; the lanes' wake bits stay as they are) */
	move.4	int_clr0, d0
	calli	a5, 0(a5)
	.global	nss_int_mask0
nss_int_mask0:			/* void nss_int_mask0(u32 mask) -- unmask int_stat0 (global) sources.
				 * int_stat0 sources are GLOBAL/shared; int_mask0 is per-thread -> a worker
				 * lane unmasks its wake bit here so tid0's nss_int_set0 resumes it. */
	move.4	int_mask0, d0
	calli	a5, 0(a5)
	.global	nss_int_mask123_z
nss_int_mask123_z:		/* void nss_int_mask123_z(void): MASK int banks 1-3 for THIS thread.
				 * A worker's spawn-default mask1-3 leaves a re-latching source
				 * unmasked -> its suspend falls through ~600x/tick (free-run). The
				 * per-lane wake is stat0-only; banks 1-3 must be fully masked. */
	movei	d15, #0
	move.4	int_mask1, d15
	move.4	int_mask2, d15
	move.4	int_mask3, d15
	calli	a5, 0(a5)
	.global	nss_int_clr_banks
nss_int_clr_banks:		/* void nss_int_clr_banks(u32 clr0): clear stat0 per d0 (caller-chosen
				 * bits ONLY -- int_stat0 is GLOBAL, so a worker must NOT clear a
				 * SIBLING's pending per-lane wake bit, or that sibling starves),
				 * stat1-3 fully (stray-latch hygiene, same as clr_all). */
	move.4	int_clr0, d0
	movei	d15, #-1
	move.4	int_clr1, d15
	move.4	int_clr2, d15
	move.4	int_clr3, d15
	calli	a5, 0(a5)
.ifdef NSS_DIAG
	/* DIAG: read another HW context's banked pc / trap_cause via the debug-read
	 * selector (ctx<<9)|0x100. For pinning where a frozen reap
	 * lane is stuck + whether it trapped. d0 = ctx index. */
	.global	nss_ctx_pc
nss_ctx_pc:			/* u32 nss_ctx_pc(u32 ctx) */
	lsl.4	d0, #9, d0		/* d0 = ctx<<9 */
	bset	d0, d0, #8		/* | 0x100 (debug-read selector) */
	.word	0x012d9100		/* setcsr csr,d0 */
	jmpt.f	1f
1:	.word	0x01006134		/* move.4 d0,pc  (selected ctx's pc -> d0) */
	.word	0x012d9000		/* setcsr csr,#0 (deselect) */
	jmpt.f	2f
2:	calli	a5, 0(a5)
	.global	nss_ctx_trap
nss_ctx_trap:			/* u32 nss_ctx_trap(u32 ctx) */
	lsl.4	d0, #9, d0
	bset	d0, d0, #8
	.word	0x012d9100		/* setcsr csr,d0 */
	jmpt.f	1f
1:	.word	0x01006135		/* move.4 d0,trap_cause -> d0 */
	.word	0x012d9000		/* setcsr csr,#0 */
	jmpt.f	2f
2:	calli	a5, 0(a5)
	/* ★ The debug-read selector returns a RUNNING context's pc as the reader's own; the banked
	 * read is valid only for a HALTED context. So bracket the read: halt the mask (fetch stops,
	 * state stays), read, re-enable. A halted context resumes where it stopped; nothing in its
	 * registers is touched. */
	.global	nss_ctx_halt
nss_ctx_halt:			/* void nss_ctx_halt(u32 mask) -- dbg-active CLEAR: fetch stops */
	move.4	mt_dbg_active_clr, d0
	jmpt.f	1f
1:	calli	a5, 0(a5)
	.global	nss_ctx_run
nss_ctx_run:			/* void nss_ctx_run(u32 mask) -- dbg-active SET: fetch resumes */
	move.4	mt_dbg_active_set, d0
	jmpt.f	1f
1:	calli	a5, 0(a5)
.endif
	/* yield the pipeline (suspend until an interrupt). thread0 has all ints masked,
	 * so this is effectively a hard yield -- used to test whether a freshly-activated
	 * thread1 only bootstraps (starts fetching) once thread0 yields. */
	.global	nss_suspend
nss_suspend:
	suspend
	calli	a5, 0(a5)

	/* nss_spin(n): bus-silent register-only delay -- the tid0 self-timed ticker's
	 * pacing loop (suspend-driven idle). Touches only d0 + flags from I-cache-resident
	 * code: zero AXI/DDR/moveio traffic, so the WCSS beacon DMA owns the bus while
	 * it runs. ~3 insns/iter. NOT a yield: the spinning thread keeps its pipeline
	 * slots (fine -- the workers it paces are suspended between ticks). */
	.global	nss_spin
nss_spin:			/* void nss_spin(u32 n) */
1:	add.4	d0, #-1, d0
	cmpi	d0, #0
	jmpne.t	1b
	calli	a5, 0(a5)

	/* nss_yield(): cooperative HMT yield. NRT is run-to-yield (no preempt), so a
	 * busy-polling reap lane that never executes a control transfer monopolizes the
	 * core and starves the other lane. A bare call+return (this) is a control
	 * transfer = a reschedule point that yields-and-auto-resumes (the same role the
	 * per-entry cache-op calls used to play before they were inlined). */
	.global	nss_yield
nss_yield:
	calli	a5, 0(a5)

chip_init:
	.word	0xc7fff940
	.word	0xd1800005
	.word	0x12408140
	.word	0x91000005
	.word	0xd1e00002
	.word	0x000038ff
	.word	0xe318000c
	.word	0x24046c04
	.word	0x24045c04
	.word	0xc9000fff
	.word	0xc9010fff
	.word	0x17c10900
	.word	0x04056101
	.word	0x24044404
	.word	0x040d6002
	.word	0x040f6002
	.word	0x240a040a
	.word	0xe318000a
	.word	0x24045c04
	.word	0x04056101
	.word	0x24044404
	.word	0xe3180000
	.word	0xce07002a
	.word	0xe3180014
	.word	0x04086000
	.word	0x04096000
.ifdef TCM_IBANKS
	/* the OCMC bank mask (0x3c000700, written below) = (1 << (code end >> 13)) - 1: bit n lets TCM
	 * bank n (8 KB) fetch instructions. The default code end is 0x3f00c000 (six banks);
	 * TCM_IBANKS moves it (7 and 15 banks are verified to run every lane) */
	.word	0xe31e0000 + (TCM_IBANKS * 0x40)	/* moveai a0,#%hi(0x3f000000 + TCM_IBANKS * 8 KB) */
.else
	.word	0xe31e0180			/* moveai a0,#%hi(0x3f00c000) */
.endif
	.word	0x0100e400
	.word	0xe31e0000
	.word	0x0101e400
	.word	0x91000900
	.word	0x12406900
	.word	0x16000001
	.word	0xe318000e
	.word	0x7c0000ff
	.word	0xd6a00001
	.word	0xd6e00001
	.word	0xf0a000a0
	.section .map,"a"
	.word	0x00009527
	.word	0x00009529
