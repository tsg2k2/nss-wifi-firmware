# Worker stack overlap: why there is no "ubi32-gcc frame-slot bug"

## Background

During development, several multi-lane failures were attributed to ubi32-gcc "double-booking"
stack slots in the big per-lane engine. The values involved were:

- the `tid` argument;
- the `it` loop counter;
- `struct lane_cfg`;
- `rf_bsz`;
- `struct ulane`.

That diagnosis produced a set of build rules:

- per-lane values as literal-specialized engines;
- per-lane state in fixed memory, never on the engine frame;
- frame-lint, which failed any new frame local.

## What was actually wrong

`crt.S` computed each worker's stack top as `13 << tid` instead of `tid << 13`. On hardware,
tid2's sp read 0x3f01dfec and tid3's 0x3f01e028: **60 bytes apart instead of 8 KB.** The engine
frames were 448–676 bytes, so every worker's frame lay on top of its neighbour's. Every recorded
instance of the "frame-slot bug" falls inside the period that shift was in place.

The symptoms match the overlap point for point:

| Symptom (as recorded) | Under overlapping stacks |
|---|---|
| lanes=1 never fails, lanes ≥ 2 always | One worker has nothing to overlap |
| "the second lane gets another lane's value" | That is literally what happens |
| Moves with every rebuild | The layout decides which variables sit on the other lane's live words |
| Flaps across boots of the same image | Timing decides who writes last |
| A register copy right, the frame copy wrong (at -O0 too) | The other thread wrote the frame word in between |
| Moving the value to fixed memory fixes it | It leaves the overlap |

## Evidence the compiler was right

The tools are `build/slot-share.sh` and `gen.sh NSS_XFLAGS` (dumps only; the image hash is
unchanged).

1. **The build that showed the `tid` failure, rebuilt.** It reproduces the documented `tid`
   spill to `452(sp)`. The reload dump shows `%sfp+420` holding `tid`, which is last read at
   0x19f0, then `rf_hp`, zeroed at 0x1a70. Every later read is an `rf_hp` use: `rf_hp & mask`,
   `rf_hp++`, and `h = MB->dl_rf_hp`. That is a legitimate hand-off.
2. **The build that showed the `struct ulane` failure, rebuilt.** It has one intentional shared
   slot in total (`dl_idle` with a temporary), and `u` is shared with nothing. After reload, `u`
   is at `sp+32..335`, `len` at 336 and the spill slots at `340..447`, with no overlap.
3. **The fixed tree.** Engines 1–3 share 1–2 spill slots each: `whp` with `inflight`, and `whp`
   with `batch`. Each is a legitimate hand-off (`whp` dies in `dl_wbm_pass`; `inflight` and
   `batch` are born after it).
4. **Hardware, the fixed tree with `struct ulane` back on the engine frame** (frame 696 bytes,
   three lanes):
   - the full load matrix: all three lanes reaping uplink at once (li0 6.27 M, li1 4.9 M
     frames), normal rates, no reset, lane watchdog clean;
   - a 20-minute soak (2 cycles, the full matrix including bridged and WiFi to WiFi): passed,
     no alerts, normal rates.

   With the stack overlap, the same configuration reset the SoC every time at lanes ≥ 2.

The flags that would disable GCC's slot sharing (`-fno-ira-share-spill-slots`,
`-fno-ira-share-save-slots`, `-fstack-reuse=none`, `-fno-crossjumping`) are not needed. The first
one removes the legitimate sharing above at +4 or +8 bytes per engine; the other three change
nothing in the guarded functions.

## Consequences for the design

- The "no mutable state on the engine frame" rule guarded against a compiler bug that did not
  exist. Fixed per-lane memory is still good practice where the host or another lane reads the
  value. Frame-lint became a size budget (stack depth per worker, `build/stack-lint.sh`) rather
  than a correctness gate.
- The literal-specialized engines (three copies, ~39 KB) are not needed for correctness. The
  shared engine with a runtime lane index (`lane_run.c`) is a code-size and simplicity choice;
  its larger frame (52 → 128 bytes) is ordinary spilling.
- A frame change in the reap loop is not a hazard in itself.
- The suspicion that cross-jumping makes "merged code run with the other instance's frame
  offsets" has no supporting evidence: byte-identical blocks have identical offsets. It was most
  likely the same overlap.

What stays guarded is the stacks themselves: `build/stack-lint.sh` checks the deepest frame chain
against the 8 KB stride at build time, and `lane_stack_ok()` checks each lane's sp at run time.
