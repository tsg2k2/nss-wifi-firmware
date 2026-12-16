/* SPDX-License-Identifier: GPL-2.0-only */
/* common/platform.h - Layer-1 platform primitives (crt.S externs).
 * UBI32-only, never portable: cache maintenance, uncached MMIO, the HMT/ISR
 * primitives, and the DLTCM (.tcmtext-resident) section attribute.
 * (Also carries a plain redeclaration of a11k_build_tcl; the leaf set proper
 * lives with the ath11k decls.) */
#ifndef NSS_COMMON_PLATFORM_H
#define NSS_COMMON_PLATFORM_H
#include "types.h"

/* ===================================================================== *
 * LAYER 1 -- PLATFORM (UBI32-only, never portable): cache maintenance     *
 * (flush/inv/prefetch), uncached MMIO (moveio), the multi-thread ISR       *
 * primitives, and the DDR mailbox.  Stable across SoCs / ath11k versions.  *
 * ===================================================================== */
void nss_flush(void *p);
void nss_inv(void *p);
void nss_sync_inv(void *p);	/* crt.S: DMA-read coherence -- sync barrier + invalidate (concurrent-safe) */
void nss_pub(void *p);		/* crt.S: completion-correct writeback for a cross-agent HANDOFF */
void tcm_sync_inv(void *p);	/* crt.S .tcmtext: same, but resident in on-chip TCM (runs from SRAM) */
void tcm_flush(void *p);	/* crt.S .tcmtext: flushni resident in TCM */
void tcm_inv(void *p);		/* crt.S .tcmtext: flush=invalidate, resident in TCM */
void tcm_pub(void *p);		/* crt.S .tcmtext: completion-correct handoff writeback, resident in TCM */
void tcm_drain(void *p);	/* crt.S .tcmtext: nop+sync only = drain write queue to DDR at a BATCH/handoff point */
u32  tcm_io_read(u32 addr);			/* crt.S .tcmtext: moveio read, resident in TCM */
void tcm_io_write(u32 addr, u32 val);		/* crt.S .tcmtext: moveio write, resident in TCM */
void tcm_io_write_posted(u32 addr, u32 val);	/* crt.S .tcmtext: moveiop write, resident in TCM */
void tcm_io_doorbell(u32 addr, u32 val);	/* crt.S .tcmtext: doorbell = nop×5;sync;flush;moveiop (drains descriptor writeback first) */
#if NSS_DIAG
void tcm_io_doorbell_tr(u32 addr, u32 val, u32 crumb_pa);	/* DB="trace": the same primitive leaving 0xc1/0xc2/0xc3 stage crumbs at crumb_pa */
#endif
void nss_prefetch(void *p);	/* crt.S: prefetch (non-blocking DDR->cache) */
u32 nss_io_read(u32 addr);
void nss_io_write(u32 addr, u32 val);
void nss_io_write_posted(u32 addr, u32 val);	/* crt.S: moveiop (posted, non-stalling) */

/* ★ Run the RX/TX datapath CODE from TCM. crt.S copies .tcmtext to TCM 0x3f004000 before main,
 * so functions tagged DLTCM execute from on-chip SRAM and their instruction fetch stays off the
 * DDR/NoC bus, where it would contend with ingress DMA. noinline keeps the tag from being lost
 * to inlining into a DDR-resident caller. */
#define DLTCM __attribute__((section(".tcmtext"), noinline))
void a11k_build_tcl(volatile u32 *slot, u32 frame_pa, u32 len, u32 cookie,
		    u32 rbm, u32 tclmeta, u32 enc, u32 ast, u32 lmac, u32 tid);	/* leaf, now DLTCM */
/* IRQ completion: ISR-thread primitives (crt.S). */
void nss_int_set0(u32 mask);			/* raise a global int source */
void nss_int_mask0(u32 mask);			/* unmask int_stat0 (global) sources for THIS thread (inter-thread wake) */
void nss_int_clr_banks(u32 clr0);		/* clear stat0 per-mask (preserve sibling wakes) + stat1-3 fully */
u32  nss_int_stat0(void);			/* the latched int_stat0 word (global) */
u32  nss_int_stat1(void);			/* banks 1..3 (sources 32..127), read-only diag */
u32  nss_int_stat2(void);
u32  nss_int_stat3(void);
void nss_int_clr0(u32 mask);			/* clear only these stat0 bits (nothing in banks 1-3) */
void nss_int_mask123_z(void);			/* mask int banks 1-3 for THIS thread (workers wake on stat0 only) */
void nss_suspend(void);				/* yield the pipeline until an interrupt */
void nss_exc_lock(void);			/* crt.S: HW-arbitrated TAS lock guarding the shared exception ring */
void nss_exc_unlock(void);
void nss_rf_lock(void);			/* crt.S: TAS lock guarding the shared refill cursors (multi-worker); order exc -> rf */
void nss_rf_unlock(void);
void nss_spin(u32 n);				/* bus-silent register delay (tid0 ticker pacing) */
u32  nss_ctx_pc(u32 ctx);			/* diag: banked pc of another HW context */
u32  nss_ctx_trap(u32 ctx);			/* diag: banked trap_cause of another context */
void nss_ctx_halt(u32 mask);			/* dbg-active CLEAR: the banked reads above are valid only for a HALTED context */
void nss_ctx_run(u32 mask);			/* dbg-active SET: resume the halted contexts */

#endif /* NSS_COMMON_PLATFORM_H */
