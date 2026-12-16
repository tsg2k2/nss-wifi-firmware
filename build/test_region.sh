#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# test_region.sh - validate the opaque region layer:
#   (a) zero-cost: t_raw (raw idiom) and t_rgn (region accessor) objdump identical
#   (b) correct usage compiles; wrong-region usage FAILS to compile
set -e
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
NSS=$(CDPATH= cd -- "$HERE/.." && pwd)
export PATH=$NSS/toolchain/install/bin:$PATH
SRC=$NSS/src
T=$(mktemp -d)
CC="ubi32-elf-gcc -Os -ffreestanding -fno-builtin -I $SRC"

echo "== (a) zero-cost: raw idiom vs region accessor =="
$CC -c "$SRC/region_test.c" -o "$T/rt.o"
RAW=$(ubi32-elf-objdump -d "$T/rt.o" | awk '/<t_raw>:/{f=1;next} /^$/{f=0} f{print $3,$4,$5,$6}')
RGN=$(ubi32-elf-objdump -d "$T/rt.o" | awk '/<t_rgn>:/{f=1;next} /^$/{f=0} f{print $3,$4,$5,$6}')
if [ "$RAW" = "$RGN" ]; then echo "  t_raw == t_rgn instruction-identical -> ZERO COST ✓"
else echo "  DIFFER ✗"; echo "RAW:$RAW"; echo "RGN:$RGN"; fi

echo "== (b) wrong-region access must NOT compile =="
if $CC -DREGION_NEGATIVE_TEST -fsyntax-only "$SRC/region_test.c" 2>"$T/err"; then
  echo "  COMPILED ✗ (the type system failed to reject misuse)"
else
  echo "  rejected at compile time ✓ -- errors:"
  grep -E 'error:' "$T/err" | sed 's/^/    /' | head -6
fi
rm -rf "$T"
