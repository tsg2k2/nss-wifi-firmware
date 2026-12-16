#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# bench.sh — build every variant and report a comparison table.
#
# The host-side variant matrix driver. Without a board
# attached it builds each variants/*.def and reports static facts (size, HMT
# spawn count, golden match). The flash + fixed-offered-load + counter-collection
# columns (fps / loop_iters / missed / TXRING_PC) are filled in by the on-target
# runner once a board is in the loop (flash the image, read the mailbox via debugfs).
set -e
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
NSS=$(CDPATH= cd -- "$HERE/.." && pwd)
export PATH=$NSS/toolchain/install/bin:$PATH
OUT=$NSS/build/out
mkdir -p "$OUT"

# spawn count = HMT_SPAWN setcsr sites (0x012d910f) minus the 2 fixed ISR/thread1 ones
spawns() { ubi32-elf-objdump -d "$1" 2>/dev/null | grep -c '012d910f' || echo '?'; }
golden() { grep " $1\$" "$NSS/build/release.sha256" 2>/dev/null | cut -d' ' -f1; }

printf '%-20s %-5s %9s %7s  %s\n' VARIANT CORE BYTES SPAWNS GOLDEN
printf '%-20s %-5s %9s %7s  %s\n' -------- ---- ----- ------ ------
for def in "$NSS"/variants/*.def; do
  name=$(basename "$def" .def)
  "$NSS/build/gen.sh" "$def" "$OUT/nss-$name.elf" >/dev/null 2>&1 || { printf '%-20s  BUILD FAILED\n' "$name"; continue; }
  bin="$OUT/nss-$name.elf"; elf="$OUT/nss-$name.linked.elf"
  core=$(. "$def"; echo "${CORE:-0}")
  sz=$(wc -c < "$bin")
  sp=$(spawns "$elf")
  # raw HMT_SPAWN expansions = sp - 2 (the 2 non-spawn setcsr sites in crt.S)
  lanes=$((sp - 2)); [ "$lanes" -lt 0 ] 2>/dev/null && lanes='?'
  g=$(golden "nss-$name.elf")
  if [ -n "$g" ]; then
    if [ "$(sha256sum "$bin" | cut -d' ' -f1)" = "$g" ]; then gm='identical'; else gm='CHANGED'; fi
  else gm='-'; fi
  printf '%-20s %-5s %9s %7s  %s\n' "$name" "$core" "$sz" "$lanes" "$gm"
done
