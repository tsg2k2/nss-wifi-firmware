#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# test_host.sh — build and run the host-side datapath tests.
#
# The fw's pure logic is arithmetic over memory; only the ubi32 cache/moveio intrinsics
# make it un-runnable off-silicon, and test/host_shim.h stubs exactly those. The region
# is mmap'd AT ITS REAL PHYSICAL ADDRESS, so region.h's accessors run verbatim and a
# wrong address is a SIGSEGV here instead of a silent SoC reset there.
#
# What this canNOT test: coherency, concurrency, and anything involving a real DMA
# master. Those still need silicon. What it CAN test is every bug class that turned out
# to be arithmetic, which is most of them.
set -e
HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
NSS=$(CDPATH= cd -- "$HERE/.." && pwd)
CC=${CC:-gcc}
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
NSS_LOADER_SRC=${NSS_LOADER_SRC:-$NSS/../openwrt/package/kernel/nss-wifi/src}
TREE=$(CDPATH= cd -- "$NSS_LOADER_SRC/../../../.." && pwd)	# the OpenWrt tree
NSS_ABI_DIR=${NSS_ABI_H:+$(dirname "$NSS_ABI_H")}; NSS_ABI_DIR=${NSS_ABI_DIR:-$TREE/target/linux/qualcommax/files/include/linux/soc/qcom}	# the contract header

# the ath11k-coupled leaves (the cookie codec the gate keys on) build against the SAME
# frozen ath11k headers the fw build uses, so the codec under test is the shipped one.
A11K=$NSS/src/ath11k_lift/frozen

# The leaves are ath11k-coupled and compile against ath11k_shim.h, whose freestanding
# typedefs clash with glibc's -- so build them as their OWN object with their own flags
# and merely LINK them. The cookie codec under test is then the shipped one.
$CC -std=gnu11 -O1 -g -w -fno-strict-aliasing \
    -I "$NSS/src" -I "$NSS/src/ath11k_lift" -I "$A11K" \
    -DNSS_HOST_TEST=1 -include ath11k_shim.h -c "$NSS/src/nss_ath11k_leaves.c" -o "$T/leaves.o" 2>"$T/cc.log" || {
  echo "BUILD FAIL leaves"; sed -n '1,20p' "$T/cc.log"; exit 1; }

# The host has no copy of the flow-set hash: qca_ppe includes
# nss_abi.h and calls nss_fp_hash() itself. The known-answer vectors in test_fastpath.c are
# what guard the hash now; the extracted-copy cross-check is the identity.
cat > "$T/fp_hash_host.h" <<'HDR'
static u32 fp_hash_host_extracted(u32 sip, u32 dip, u16 sp, u16 dp, u8 proto)
{ return nss_fp_hash(sip, dip, sp, dp, proto); }
HDR

# The WBM drain and the identity recycle are ordinary functions now (src/lane_wbm.c): the
# tests include them, so nothing is extracted or transcribed.

fail=0
# ★ SHAPE MATRIX. The datapath has no behaviour flags; what varies
# between shipped blobs is the lane count and the two structural consequences of it. Run
# every test in each shipped shape. `ref` leaves LANE_COUNT to the tests' own default so
# the lane-count sweeps run; a test marked PROFILE-SKIP sweeps LANE_COUNT itself and is
# skipped wherever the harness pins it.
run_matrix() {
  cfg_name=$1; shift
  cfg_flags=$*
  echo "--- config: $cfg_name ${cfg_flags:+[$cfg_flags]}"
  for t in "$NSS"/test/test_*.c; do
    [ -e "$t" ] || { echo "skip host datapath tests [$cfg_name]: no test/test_*.c in this tree"; return 0; }
    n=$(basename "$t" .c)
    if [ "$cfg_name" != ref ] && grep -q "PROFILE-SKIP" "$t"; then
      echo "skip $n (reference-only by declaration)"; continue
    fi
    $CC -std=gnu11 -O1 -g -fno-strict-aliasing -Wall -Wextra -Wno-unused-function \
        $cfg_flags \
        -I "$NSS" -I "$NSS/src" -I "$NSS/test" -I "$T" -I "$NSS_ABI_DIR" \
        -o "$T/$n.$cfg_name" "$t" "$T/leaves.o" 2>"$T/cc.log" || {
      echo "BUILD FAIL $n [$cfg_name]"; sed -n '1,25p' "$T/cc.log"; fail=1; continue; }
    if "$T/$n.$cfg_name" > "$T/$n.$cfg_name.out" 2>&1; then echo "ok   $n [$cfg_name]"; else
      rc=$?
      [ "$rc" = 77 ] && { echo "SKIP $n (address space unavailable)"; continue; }
      echo "FAIL $n [$cfg_name]"; sed -n '1,20p' "$T/$n.$cfg_name.out"; fail=1
    fi
  done
}

run_matrix ref -DNSS_HOST_TEST=1 -DMBOX_ABI_CHECK=1
run_matrix 2w -DNSS_HOST_TEST=1 -DMBOX_ABI_CHECK=1 -DLANE_COUNT=3
run_matrix 3w -DNSS_HOST_TEST=1 -DMBOX_ABI_CHECK=1 -DLANE_COUNT=4

# ★ BUFOWN NEGATIVE-COMPILE LINT. Every test above proves that correct code WORKS; this one
# proves that the wrong code CANNOT BE WRITTEN, which is the whole point of the bufown_t
# token (common/bufown.h). Four silicon bugs were "recycled/freed an object a descriptor
# handle named, without proving the handle named THAT object", and at the call site a checked
# and an unchecked recycle look identical -- so the guard has to be the compiler, and a guard
# nobody tests is a guard that quietly stops working. Each case below MUST fail to compile.
bufown_neg() {
  name=$1; body=$2
  cat > "$T/neg_$name.c" <<EOF
typedef unsigned int u32;
static void tcm_io_write(u32 a, u32 v) { (void)a; (void)v; }
#include "common/bufown.h"
void f(u32 raw_pa, bufown_t good) { (void)raw_pa; (void)good; $body }
EOF
  if $CC -std=gnu11 -fsyntax-only -I "$NSS/src" "$T/neg_$name.c" 2>"$T/neg_$name.log"; then
    echo "NEG-LINT FAIL $name: this COMPILED but must not -- the bufown_t guard is not holding"
    fail=1
  else
    echo "ok   neg-compile $name (rejected as required)"
  fi
}
# a bare address must not reach the ring: this is bugs 1, 2 and 4 -- recycling/freeing by a
# handle (FIFO position, sequence, cookie) with no proof that it names this buffer.
bufown_neg raw_addr        'RXFILL_POST(0x40c20000u, 0u, 512u, raw_pa, 0x800u);'
# and an integer that merely LOOKS like a token must not pass either
bufown_neg int_as_token    'RXFILL_POST(0x40c20000u, 0u, 512u, 0u, 0x800u);'
$CC -std=gnu11 -fsyntax-only -I "$NSS/src" -o /dev/null -xc - <<'EOF' 2>/dev/null && echo "ok   neg-compile positive-control (a real token still posts)" || { echo "NEG-LINT FAIL positive-control: a LEGITIMATE post stopped compiling"; fail=1; }
typedef unsigned int u32;
static void tcm_io_write(u32 a, u32 v) { (void)a; (void)v; }
#include "common/bufown.h"
void f(u32 pa) { RXFILL_POST(0x40c20000u, 0u, 512u, BUFOWN_RETAINED(pa), 0x800u); }
EOF

[ "$fail" = 0 ] && echo "TEST-HOST: PASS" || { echo "TEST-HOST: FAIL"; exit 1; }
