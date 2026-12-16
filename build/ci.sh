#!/bin/bash
# SPDX-License-Identifier: GPL-2.0-only
# ci.sh -- the firmware repo's check on every push: build the production variant with every lint
# and the host unit tests (all of which gen.sh runs), against the OpenWrt tree's contract header.
# The ath11k layouts come from src/ath11k_lift/frozen; gen.sh checks them against the tree's
# prepared ath11k (A11K_TREE), and fails when there is none unless A11K_REQUIRE=0.
set -e
NSS=$(cd "$(dirname "$0")/.." && pwd)
TREE=${OWRT_TREE:-}
[ -n "$TREE" ] && [ -d "$TREE" ] || { echo "ci: set OWRT_TREE=<OpenWrt tree> (got '$TREE')" >&2; exit 1; }
export NSS_LOADER_SRC=${NSS_LOADER_SRC:-$TREE/package/kernel/nss-wifi/src}
export NSS_ABI_H=${NSS_ABI_H:-$TREE/target/linux/qualcommax/files/include/linux/soc/qcom/nss_abi.h}
VARIANT=${VARIANT:-wifi}
OUT=${OUT:-$(mktemp -d)/nss-$VARIANT.elf}
A11K_LIVE=$(ls -d "$TREE"/build_dir/target-*/linux-*/mac80211-regular/backports-*/drivers/net/wireless/ath/ath11k 2>/dev/null | head -1)
[ -n "$A11K_LIVE" ] && export A11K_TREE=$A11K_LIVE
# no prepared ath11k (a kernel rebuild wipes it) fails the check rather than skipping the drift
# checks quietly; A11K_REQUIRE=0 accepts the skip, which gen.sh then reports as a LINT line
export A11K_REQUIRE=${A11K_REQUIRE:-1}
log=$(mktemp)
if sh "$NSS/build/gen.sh" "$NSS/variants/$VARIANT.def" "$OUT" > "$log" 2>&1; then
	grep -E "LINT: |TEST-HOST|B @" "$log" | sed 's/^/ci: /'
	echo "ci: PASS ($VARIANT)"
else
	grep -vE "warning: 'struct|struct hal_srng|\^~~" "$log" | tail -25 | sed 's/^/ci: /'
	echo "ci: FAIL ($VARIANT)"; exit 1
fi
