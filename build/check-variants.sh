#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# check-variants.sh — every shipped variant must still BUILD.
#
# gen.sh builds one .def at a time, so a change that breaks a variant nobody is currently
# benching is invisible until someone needs that image -- and the ones nobody benches are
# exactly the ones with different LANE_COUNT and knob combinations, i.e. the configurations
# where the lane-count-dependent bugs live (the nw=3 interleave collision compiled fine at
# nw<=2 for weeks). Build them all; the lints and host tests run inside each.
set -eu
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
NSS=$(CDPATH= cd -- "$HERE/.." && pwd)
OUT=$(mktemp -d); trap 'rm -rf "$OUT"' EXIT
fail=0
for d in "$NSS"/variants/*.def; do
  n=$(basename "$d" .def)
  # a variant may DECLARE that it cannot build (EXPECT_FAIL="why" in its .def). That is a
  # recorded finding -- e.g. "the full engine at 4 lanes overflows the TCM window" -- and it
  # must not leave this gate permanently red, because a red gate stops being read.
  xf=$(sed -n 's/^EXPECT_FAIL="\(.*\)"$/\1/p' "$d" | tail -1)
  if OUTDIR=$OUT "$HERE/gen.sh" "$d" >"$OUT/$n.log" 2>&1; then
    if [ -n "$xf" ]; then
      echo "check-variants FAIL $n: declared EXPECT_FAIL ($xf) but it BUILT -- drop the marker"; fail=1
    else
      echo "check-variants ok   $n"
    fi
  elif [ -n "$xf" ]; then
    echo "check-variants xfail $n: $xf"
  else
    echo "check-variants FAIL $n"; sed -n '/error:/,+3p' "$OUT/$n.log" | head -8; fail=1
  fi
done
[ "$fail" = 0 ] && echo "check-variants: PASS (all variants build)" || { echo "check-variants: FAIL"; exit 1; }
