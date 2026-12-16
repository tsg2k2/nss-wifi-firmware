#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# owner-lint.sh — the ring-ownership table (docs/RING-OWNERSHIP.md) is enforced, not described.
#
#   1. Every doorbell the firmware rings (tcm_io_doorbell / tcm_io_doorbell_tr /
#      tcm_io_write_posted call sites in the datapath) must name one of the expressions
#      declared in the table's `owner-lint:fw-doorbells` block. A new doorbell target is a
#      new writer on some ring, which is exactly the class of change this table exists to
#      make deliberate.
#   2. Every host-side guard the table relies on (`owner-lint:host-guards`) must be ADDED
#      by some ath11k patch in the OpenWrt tree, or defined by the host offload driver.
#      NSS_ATH11K_PATCHES=<dir> names the patch directory
#      (<tree>/package/kernel/mac80211/patches/ath11k), NSS_HOST_SRC=<dir> the driver source
#      (<tree>/package/kernel/nss-wifi/src, optional); unset, the check is skipped.
set -u
cd "$(dirname "$0")/.."
DOC=docs/RING-OWNERSHIP.md
PATCHDIR=${NSS_ATH11K_PATCHES:-}
HOSTSRC=${NSS_HOST_SRC:-}
fail=0
block() { awk -v b="$1" '$0 == "```owner-lint:" b {f=1; next} f && /^```/ {exit} f' "$DOC"; }
allowed=$(block fw-doorbells)
[ -n "$allowed" ] || { echo "OWNER-LINT FAIL: no fw-doorbells block in $DOC"; exit 1; }
sites=$(grep -nE '\b(tcm_io_doorbell|tcm_io_doorbell_tr|tcm_io_write_posted)\(' src/lane_*.c src/nss_hmt_engines.c src/nss_stages.c src/nss_lib.c 2>/dev/null \
        | grep -vE '^\S+:[0-9]+:\s*(/\*|\*|//)')
n=0
echo "$sites" | while IFS= read -r line; do
	[ -n "$line" ] || continue
	arg=$(printf '%s' "$line" | sed -E 's/.*\b(tcm_io_doorbell|tcm_io_doorbell_tr|tcm_io_write_posted)\(//; s/,.*//; s/[[:space:]]+$//')
	ok=0
	for a in $allowed; do [ "$arg" = "$a" ] && ok=1; done
	if [ $ok = 0 ]; then
		echo "OWNER-LINT FAIL: the firmware rings an UNDECLARED doorbell: '$arg'"
		echo "    $line"
		echo "    Add the ring to docs/RING-OWNERSHIP.md (producer, consumer, writer) and its"
		echo "    call-site expression to the fw-doorbells block -- or do not ring it."
		exit 1
	fi
done || fail=1
nsites=$(echo "$sites" | grep -c .)
if [ -n "$PATCHDIR" ] && [ -d "$PATCHDIR" ]; then
	for g in $(block host-guards); do
		if ! grep -rqE "^\+.*\b$g\b" "$PATCHDIR" &&
		   ! { [ -n "$HOSTSRC" ] && grep -rqw "$g" "$HOSTSRC"; }; then
			echo "OWNER-LINT FAIL: host guard '$g' (named in $DOC) is not added by any patch in $PATCHDIR${HOSTSRC:+ nor defined in $HOSTSRC}"
			fail=1
		fi
	done
	ng=$(block host-guards | wc -w)
else
	ng="unchecked (set NSS_ATH11K_PATCHES=<ath11k patch dir> to check them)"
fi
[ "$fail" = 0 ] && echo "OWNER-LINT: PASS ($nsites fw doorbell sites all declared; host guards $ng)" || { echo "OWNER-LINT: FAIL"; exit 1; }
