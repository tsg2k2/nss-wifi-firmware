#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# region-lint: RATCHET the datapath's region-discipline escape hatches. The ONLY
# sanctioned home of `volatile` + raw paddr->handle factories is src/common/region.h
# (the accessor bodies). Datapath .c files must trend toward ONLY typed handles +
# typed accessors -- no volatile, no *_at(raw), no raw casts.
#   Q1 which DMA master produced it? -> dmaprod_t (moveio barrier) not nomap_t
#   Q2 byte/bulk of produced data?   -> dmaprod_rd8/dmaprod_copy, never (volatile*)
#
# A full-strict lint that always FAILs is a lint nobody reads (it ran with `|| true`
# for months). Instead: fail only on an INCREASE past the checked-in baseline, and
# nag (non-fatal) when a file improves so the baseline can be lowered. New code adds
# no escape hatches; the baseline only ever ratchets DOWN toward 0.
set -u
cd "$(dirname "$0")/.."
BASE="build/region-lint.baseline"
fail=0
count_file() {
  local body v a c
  body=$(sed -e 's,//.*,,' -e 's,/\*.*\*/,,' "$1")
  v=$(echo "$body" | grep -cw volatile)
  a=$(echo "$body" | grep -coE '(nomap|dmaprod|mmio|imem|pcie|tcm)_at\(')
  c=$(echo "$body" | grep -coE '\((volatile|u32 \*|void \*|unsigned char \*|unsigned short \*)\)')
  # ★ COMPOUND-LITERAL region construction, e.g. `(nomap_t){ RING_PA }`. If an address
  # moves into IMEM while the TYPE stays nomap_t, cache-maintenance ops (nomap_flush/
  # inv/pub) are issued against non-cacheable on-chip SRAM and the fw dies on boot. The
  # typed-region system is meant to make that a COMPILE error -- but a compound literal
  # manufactures ANY region type from ANY integer, bypassing both the typed constructors and
  # this ratchet. Count them so they can be driven to zero like every other escape hatch.
  local l
  l=$(echo "$body" | grep -coE '\((nomap_t|imem_t|dmaprod_t|mmio_t|pcie_t|tcm_t)\)[ \t]*\{')
  echo $((v + a + c + l))
}
while read -r f max; do
  case "$f" in ''|\#*) continue;; esac
  [ -f "$f" ] || { echo "REGION-LINT: baseline names missing file $f"; fail=1; continue; }
  n=$(count_file "$f")
  if [ "$n" -gt "$max" ]; then
    echo "REGION-LINT FAIL $f: $n escape hatches > baseline $max (NEW escape hatch added -- convert to typed handles/accessors, or this is a regression)"
    fail=1
  elif [ "$n" -lt "$max" ]; then
    echo "REGION-LINT nag  $f: $n < baseline $max -- progress! lower the baseline in $BASE to lock it in"
  else
    echo "REGION-LINT ok   $f: $n (at baseline)"
  fi
done < "$BASE"
[ "$fail" = 0 ] && echo "REGION-LINT: PASS (no new escape hatches)" || echo "REGION-LINT: FAIL (escape hatches increased)"
exit $fail
