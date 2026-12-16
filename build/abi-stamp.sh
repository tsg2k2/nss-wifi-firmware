#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# abi-stamp.sh <nss_abi.h> -- print the contract's ABI stamp: 0x + the first 8 hex digits of the md5
# of every nss_abi*.h beside the umbrella header (core + each service), concatenated in byte order.
#
# The one recipe in this repository: gen.sh bakes it into the image (NSS_ABI_STAMP, the manifest)
# and check-blob.sh compares a manifest against it, so the two cannot drift apart. The OpenWrt side
# computes the same value (package/kernel/nss-wifi: the Makefile's NSS_ABI_STAMP, check-blob.sh);
# a change to the recipe has to be made there too, or every image is refused at arm.
set -e
[ -f "${1:-}" ] || { echo "usage: abi-stamp.sh <nss_abi.h>" >&2; exit 2; }
cd "$(dirname "$1")"
printf '0x%s\n' "$(LC_ALL=C cat $(LC_ALL=C ls nss_abi*.h) | md5sum | cut -c1-8)"
