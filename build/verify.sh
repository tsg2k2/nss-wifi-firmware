#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# verify.sh — the shipped images must still be the certified ones.
#
# Rebuilds every variant in variants/ (the production images, one per lane count) and checks
# them against build/release.sha256, the hashes the OpenWrt firmware package also checks. A
# change that claims "no behaviour change" (a refactor, a dropped build switch) must keep this
# PASSING. When a change INTENTIONALLY changes an image, certify it on silicon first, then
# re-bless with:  ./build/verify.sh --bless
set -e
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
NSS=$(CDPATH= cd -- "$HERE/.." && pwd)
OUT=$(mktemp -d); trap 'rm -rf "$OUT"' EXIT

for d in "$NSS"/variants/*.def; do
  n=$(basename "$d" .def)
  "$NSS/build/gen.sh" "$d" "$OUT/nss-$n.elf" >"$OUT/$n.log" 2>&1 || {
    echo "verify: FAIL — $n does not build:" >&2; tail -5 "$OUT/$n.log" >&2; exit 1; }
done

cd "$OUT"
if [ "$1" = "--bless" ]; then
  for d in "$NSS"/variants/*.def; do echo "nss-$(basename "$d" .def).elf"; done | xargs sha256sum > "$NSS/build/release.sha256"
  echo "blessed:"; cat "$NSS/build/release.sha256"
  exit 0
fi
if sha256sum -c "$NSS/build/release.sha256"; then
  echo "verify: PASS — every image matches build/release.sha256 (byte-identical)"
else
  echo "verify: FAIL — an image changed (if intended and certified on silicon: ./build/verify.sh --bless)" >&2
  exit 1
fi
