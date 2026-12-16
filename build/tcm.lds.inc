/* SPDX-License-Identifier: GPL-2.0-only */
/* tcm.lds.inc — SHARED fixed on-chip TCM partition (linker fragment).
 *
 * Single source of truth for the TCM section layout, spliced into every variant's
 * linker script by gen.sh at the @TCM_PARTITION@ marker. Identical across all
 * variants and both cores (TCM is core-local at 0x3f000000 on each core).
 *
 * Layout: code low in the instruction-fetchable TCM banks, per-lane stacks in the
 * high, non-fetchable data bank (build/tcm.partition holds the addresses).
 */
  . = ALIGN(32);
  __tcmtext_lma = .;	/* LMA base for .tcmtext: in the DDR image just after .map */
  /* On-chip TCM (SRAM @0x3f000000): HMT-shared working set, coherent across lanes
   * with NO cache maintenance (verified on hardware). NOLOAD -> NOBITS in
   * the output so objcopy -O binary skips it (not in the DDR image); crt.S zeroes it
   * on tid0 before workers spawn. Below NSS_LINK_BASE, hence a separate fixed VMA. */
  . = @TCM_BASE@;
  __tcmbss_start = .;
  .tcmbss (NOLOAD) : { *(.tcmbss*) }
  . = ALIGN(4);
  __tcmbss_end = .;
  /* On-chip TCM CODE (.tcmtext at TCM_TEXT_VMA): the hot reap loop + its cache/IO helpers.
   * VMA is the TCM SRAM (executed there); LMA is in the DDR image (__tcmtext_lma) so the
   * code ships in the flat binary, and crt.S copies LMA->VMA on tid0 (hmt path) before
   * workers spawn. ★ LOW TCM: the core fetches instructions only from the low TCM banks;
   * 0x3f02xxxx is data-only -- 0x3f020000 is NOT instruction-fetchable (a worker fetching
   * there runs garbage). .tcmtext sits right above .tcmbss and below the per-thread TCM
   * stacks (TCM_STACK_BASE). ALIGN(32) both ends (cache line = 32B). */
  .tcmtext @TCM_TEXT_VMA@ : AT (__tcmtext_lma) {
    . = ALIGN(32);
    __tcmtext_start = .;
    . += @TCM_TEXT_PAD@;
    *(.tcmtext*)
    @TCM_TEXT_EXTRA@
    . = ALIGN(32);
    __tcmtext_end = .;
  }
  /* Per-lane state (TCM_LANEDATA, lane.h LANE_STATE): NOLOAD above the spawned lanes' stacks;
   * crt.S's TCM scrub zeroes it before any lane runs. */
  @TCM_LANE_SECTION@
  /* SAFETY: the fixed TCM partition has NO room to grow silently.
   * .tcmbss must stay below .tcmtext, and .tcmtext must stay below the per-lane HMT
   * stacks at TCM_STACK_BASE -- as the datapath (all DLTCM=.tcmtext) grows it would
   * otherwise overflow into the lane stacks and corrupt them with no link/runtime
   * error. Catch it at LINK time instead. */
  ASSERT(__tcmbss_end <= @TCM_TEXT_VMA@,
         ".tcmbss overflowed into .tcmtext (>= TCM_TEXT_VMA) -- shrink .tcmbss. NOTE:
          .tcmtext starts at 0x3f000400, immediately after .tcmbss, to reclaim ~15 KB of the
          scarce FETCHABLE bank -- so this assert is TIGHT, not theoretical: any .tcmbss growth
          past 0x400 collides with code.")
  ASSERT(__tcmtext_end <= @TCM_STACK_BASE@,
         ".tcmtext overflowed into the HMT lane stacks (>= TCM_STACK_BASE) -- shrink the .tcmtext working set or raise the stack base")
  /* ★ THE REAL CEILING is the FETCHABLE boundary at 0x3f00c000 (the reset OCMC bank mask),
   * not the stack base: code placed above it links and loads fine and then simply
   * does not execute -- a SILENT brick, which is exactly the class this file exists to catch.
   * The stack assert above is far too generous to see it, and the code fills most of the
   * window, so this is a live constraint. */
  ASSERT(__tcmtext_end <= @TCM_FETCH_TOP@,
         ".tcmtext overflowed the FETCHABLE TCM window (TCM_IBANKS x 8 KB, default 0x3f00c000) -- code above it never executes; shrink the .tcmtext working set (drop a DLTCM, or a per-lane engine copy)")
