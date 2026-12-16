#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# gen.sh <variant.def> [out.elf|out.bin] — manifest-driven NSS firmware build.
#
# A variant is a small .def naming the image, its lane count and its core; gen.sh expands
# it into the linker script (the core's DDR base + the SHARED fixed TCM partition,
# build/tcm.lds.inc), builds the ELF with its remoteproc resource table, writes the
# identity manifest check-blob.sh verifies, and runs every lint and the host tests.
#
# Oracle: build/verify.sh rebuilds every variant (the production images, one per lane count)
# and checks them against build/release.sha256, the certified hashes.
set -e

HERE=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
NSS=$(CDPATH= cd -- "$HERE/.." && pwd)
SRC=$NSS/src
# the Ubicom32 cross toolchain: UBI32_TOOLCHAIN=<prefix> (OpenWrt builds it as the ubi32-binutils /
# ubi32-gcc host packages, staging_dir/hostpkg/ubi32), else the local build in toolchain/install
export PATH=${UBI32_TOOLCHAIN:-$NSS/toolchain/install}/bin:$PATH

DEF=$1
[ -n "$DEF" ] && [ -f "$DEF" ] || { echo "usage: gen.sh <variant.def> [out.elf|out.bin]" >&2; exit 2; }

# ---- variant inputs: the ONLY build-time choices. Everything else is fixed in the source. ----
# (There are no datapath feature switches: what every shipped image needs is plain code.)
NAME=
CORE=0			# which NSS core's half of the region the image is linked for (0 or 1)
LANE_COUNT=		# HW threads spawned: tid0 aggregator, tid1 parks, tid2..LANE_COUNT = the worker
			# lanes, one per device-tree lane (>= 3: two or more workers)
DIAG=			# DIAG=1 -> -DNSS_DIAG=1 (C) + --defsym NSS_DIAG=1 (asm): the per-frame hot crumbs
			# nss-diag reads + g_dl_frame0 + the traced RXFILL doorbell (0xc1/0xc2/0xc3 stage
			# crumbs). A debug build only: each is an uncached bus round-trip per frame.
. "$NSS/build/tcm.partition"	# fixed TCM layout (single source for lds + asm)
. "$DEF"
DIAG_DEFSYM=${DIAG:+--defsym NSS_DIAG=1}	# asm side of DIAG (the traced doorbell)
TCM_FETCH_TOP=$(printf 0x%x $((TCM_BASE + ${TCM_FETCH_BANKS:-${TCM_IBANKS:-6}} * 0x2000)))	# top of the executable TCM banks
IBANKS_DEFSYM=${TCM_IBANKS:+--defsym TCM_IBANKS=$TCM_IBANKS}
# the per-lane state carve: right above the highest spawned lane's stack (tid LANE_COUNT's top)
TCM_LANE_VMA=$(printf 0x%x $((TCM_STACK_BASE + LANE_COUNT * (1 << TCM_STACK_STRIDE_LOG2))))
LANEDATA_DEF=; TCM_LANE_SECTION=
if [ "${TCM_LANEDATA:-}" = 1 ]; then
  LANEDATA_DEF=-DNSS_LANE_TCM=1
  TCM_LANE_SECTION=".tcmlane $TCM_LANE_VMA (INFO) : { __tcmlane_start = .; *(.tcmlane*) . = ALIGN(4); __tcmlane_end = .; } ASSERT(__tcmlane_end <= $TCM_TOP, \".tcmlane overflowed the TCM top\")"
fi
if [ "${TCM_ALLTEXT:-}" = 1 ]; then
  DDR_TEXT='*.crt.o(.text*)'; TCM_TEXT_EXTRA='*(EXCLUDE_FILE(*.crt.o) .text*)'
  IBANKS_DEFSYM="$IBANKS_DEFSYM --defsym TCM_ALLTEXT=1"
else
  DDR_TEXT='*(.text*)'; TCM_TEXT_EXTRA=
fi
# the executable banks stop below the lane stacks: only 6, 7 and 15 are verified on hardware
if [ -n "$TCM_IBANKS" ] && { [ "$TCM_IBANKS" -lt 6 ] || [ $((TCM_BASE + TCM_IBANKS * 0x2000)) -gt $((TCM_STACK_BASE)) ]; }; then
  echo "gen.sh: TCM_IBANKS=$TCM_IBANKS: the code banks must cover 6..(TCM_STACK_BASE - TCM_BASE) / 8 KB" >&2; exit 1
fi
[ -n "$NAME" ] || NAME=$(basename "$DEF" .def)
case "$LANE_COUNT" in
  3 | 4 | 5) ;;
  *) echo "gen.sh: LANE_COUNT must be 3..5 (tid0 + 2..4 workers), got '$LANE_COUNT'" >&2; exit 1 ;;
esac

case "$CORE" in
  0) NSS_BASE=0x40000000 ;;
  1) NSS_BASE=0x40800000 ;;
  *) echo "gen.sh: CORE must be 0 or 1 (got '$CORE')" >&2; exit 1 ;;
esac

OUTDIR=${OUTDIR:-$NSS/build/out}
mkdir -p "$OUTDIR"
# The image is an ELF (the remoteproc loader's format: its segments say where they load, its
# .resource_table what the image needs and is). out.bin instead writes the flat image the
# pre-remoteproc loader took, for byte comparisons with old builds.
OUT=${2:-$OUTDIR/$NAME.elf}
case "$OUT" in
  *.elf | *.bin) ;;
  *) echo "gen.sh: the output must be a .elf (or a flat .bin): $OUT" >&2; exit 2 ;;
esac
# ★ A FAILED BUILD MUST NOT LEAVE A STALE BINARY. test_host/lint failures make gen.sh exit
# non-zero; if the previous run's $OUT stayed on disk, a caller that only compared sha256
# (without checking rc) would see an unchanged hash and take a broken build for a good one.
# Delete it first: a failed build then leaves NO artifact, and any sha comparison fails.
rm -f "$OUT" "${OUT}.manifest"
STEM=${OUT%.*}
LINKED=$STEM.linked.elf		# the link output, with symbols (gdb, a coredump's symbolication)
MAP=$(printf 0x%x $((NSS_BASE + 0x20000)))
MBOX=$(printf 0x%x $((NSS_BASE + 0x210000)))

# ---- linker script: per-variant DDR base + shared fixed TCM partition ----
# Substitute the TCM partition vars into the shared fragment first (sed's `r`
# inserts verbatim and won't re-process), then splice it into the DDR template.
sed -e "s/@TCM_BASE@/$TCM_BASE/g" \
    -e "s/@TCM_TOP@/$TCM_TOP/g" \
    -e "s/@TCM_TEXT_VMA@/$TCM_TEXT_VMA/g" \
    -e "s/@TCM_STACK_BASE@/$TCM_STACK_BASE/g" \
    -e "s/@TCM_FETCH_TOP@/$TCM_FETCH_TOP/g" \
    -e "s/@TCM_TEXT_PAD@/$TCM_TEXT_PAD/g" \
    -e "s/@TCM_TEXT_EXTRA@/$TCM_TEXT_EXTRA/g" \
    -e "s|@TCM_LANE_SECTION@|$TCM_LANE_SECTION|g" \
    "$NSS/build/tcm.lds.inc" > "$STEM.tcm.lds.inc"
sed -e "s/NSS_LINK_BASE/$NSS_BASE/g" \
    -e "s/@DDR_TEXT@/$DDR_TEXT/g" \
    -e "s/NSS_MAP_ADDR/$MAP/g" \
    -e "/@TCM_PARTITION@/r $STEM.tcm.lds.inc" \
    -e "/@TCM_PARTITION@/d" \
    "$NSS/build/variant.lds.in" > "$STEM.gen.lds"

# ---- compile ----
ubi32-elf-as  --defsym NSS_BASE=$NSS_BASE --defsym LANE_COUNT=$LANE_COUNT \
    --defsym TCM_BASE=$TCM_BASE --defsym TCM_TOP=$TCM_TOP \
    --defsym TCM_STACK_BASE=$TCM_STACK_BASE \
    --defsym TCM_STACK_STRIDE_LOG2=$TCM_STACK_STRIDE_LOG2 \
    $DIAG_DEFSYM $IBANKS_DEFSYM \
    -o "$STEM.crt.o" "$SRC/crt.S"
DIAG_DEF=${DIAG:+-DNSS_DIAG=1}
# ★ MANDATORY host<->fw ABI cross-check: common/mbox.h static-asserts every struct
# field offset + geometry constant against the CANONICAL contract header
# (nss_abi.h), and the fw bakes NSS_ABI_STAMP = first 8 md5 hex of that header,
# published at MBF_ABI_STAMP on boot so the host loader can refuse a stale blob.
# A missing header is a HARD FAIL: there is no standalone build.
# NSS_LOADER_SRC=<OpenWrt tree>/package/kernel/nss-wifi/src is REQUIRED: it locates the
# OpenWrt tree the contract header and the ath11k patches come from.
[ -n "${NSS_LOADER_SRC:-}" ] && [ -d "$NSS_LOADER_SRC" ] || {
  echo "gen.sh: set NSS_LOADER_SRC=<OpenWrt tree>/package/kernel/nss-wifi/src (got '${NSS_LOADER_SRC:-}')" >&2
  exit 1
}
export NSS_LOADER_SRC
# Everything else tree-coupled (the backports build, the ath11k patches) comes from the SAME
# OpenWrt tree as the header, so a blob for the 6.18 tree is never checked against the 6.12
# patches or compiled against the 6.12 ath11k headers.
OWRT_TREE=$(CDPATH= cd -- "$NSS_LOADER_SRC/../../../.." && pwd)
# The host contract header is REQUIRED: src/common/mbox.h includes it (every shared offset and
# constant is defined once, there, and aliased in the fw header). No standalone mode.
# THE contract header: one file in the OpenWrt tree's kernel include dir,
# the same file the loader, ath11k and qca_ppe include.
NSS_ABI_H=${NSS_ABI_H:-$OWRT_TREE/target/linux/qualcommax/files/include/linux/soc/qcom/nss_abi.h}
[ -f "$NSS_ABI_H" ] || {
  echo "gen.sh: ABI contract header not found: $NSS_ABI_H (set NSS_ABI_H=<file>)" >&2
  exit 1
}
# the stamp covers every nss_abi*.h next to the umbrella (core + each service): build/abi-stamp.sh,
# the recipe check-blob.sh verifies a manifest with
ABI_STAMP=$(sh "$NSS/build/abi-stamp.sh" "$NSS_ABI_H")
MBOX_CHECK="-DMBOX_ABI_CHECK -I $(dirname "$NSS_ABI_H") -DNSS_ABI_STAMP=${ABI_STAMP}u"
echo "gen.sh: ABI stamp $ABI_STAMP (md5 of nss_abi*.h)"
# Warnings-as-errors on the freestanding fw TU: catches uninitialized locals,
# discarded return values, implicit truncations -- the cheap-to-catch class. The
# -Wno-* trim the freestanding-idiom noise (volatile mbox casts, unused inlines).
# -Wconversion/-Wsign-conversion catch implicit narrowing/sign flips across the
# u32-through-volatile ABI (the signedness-as-type hazard); the datapath TU is
# clean under them, so they run as a RATCHET here (leaves.o, ath11k-coupled, keeps
# its own line without these -- kernel headers are not -Wconversion-clean).
NSS_WFLAGS="-Wall -Wextra -Werror -Wconversion -Wsign-conversion -Wno-unused-function -Wno-unused-parameter -Wno-comment"
ubi32-elf-gcc -DNSS_BASE=${NSS_BASE}u -DLANE_COUNT=$LANE_COUNT $MBOX_CHECK $DIAG_DEF $LANEDATA_DEF -I "$SRC" -Os -ffreestanding -fno-builtin ${NSS_XFLAGS:-} $NSS_WFLAGS \
    -DTCM_STACK_BASE=${TCM_STACK_BASE}u -DTCM_STACK_STRIDE_LOG2=$TCM_STACK_STRIDE_LOG2 \
    -c "$SRC/mains/rxtx8.c" -o "$STEM.main.o"
OBJS="$STEM.crt.o $STEM.main.o"
# the remoteproc resource table (nss_abi_rsc.h): its own TU, nothing in the firmware reads it
ubi32-elf-gcc -DNSS_BASE=${NSS_BASE}u -DLANE_COUNT=$LANE_COUNT $MBOX_CHECK -I "$SRC" -Os -ffreestanding -fno-builtin $NSS_WFLAGS \
    -c "$SRC/rsc_table.c" -o "$STEM.rsc.o"
OBJS="$OBJS $STEM.rsc.o"

{
  # nss_ath11k_leaves.c is the ONLY TU coupled to ath11k headers (integer-ABI a11k_*). It builds
  # against FROZEN copies of the three HAL headers it lifts (src/ath11k_lift/frozen), so
  # the firmware needs no ath11k tree. A11K_TREE=<live ath11k source dir> (the OpenWrt firmware
  # package passes it) re-checks them: any difference fails here, before an image is built
  # against layouts the host no longer has.
  A11K=$SRC/ath11k_lift/frozen
  # Without a live tree the frozen copies, the cookie layout and the HTT status field below go
  # unchecked against the host, and a layout change in an ath11k patch would build, pass and
  # verify. So the skip is said, in the LINT lines ci.sh prints, and A11K_REQUIRE=1 (ci.sh's
  # default, and the OpenWrt firmware package's) makes it a failure instead.
  if [ -n "${A11K_TREE:-}" ] && [ ! -f "$A11K_TREE/hal_desc.h" -o ! -f "$A11K_TREE/dp.h" ]; then
    echo "gen.sh: A11K_TREE=$A11K_TREE is not an ath11k source directory" >&2
    exit 1
  fi
  if [ -z "${A11K_TREE:-}" ]; then
    if [ "${A11K_REQUIRE:-0}" = 1 ]; then
      echo "gen.sh: A11K_REQUIRE=1 but no A11K_TREE: the ath11k layouts cannot be checked against the host" >&2
      echo "  (prepare mac80211 in the OpenWrt tree, or set A11K_TREE=<ath11k source dir>)" >&2
      exit 1
    fi
    echo "LINT: ath11k-drift SKIPPED -- no A11K_TREE; the frozen layouts, the rx-buf cookie and the HTT status field are unchecked against the host"
  else
    for h in hal_desc.h hal_tx.h rx_desc.h; do
      cmp -s "$A11K/$h" "$A11K_TREE/$h" || {
        echo "gen.sh: $A11K_TREE/$h differs from the frozen copy in src/ath11k_lift/frozen -- check" >&2
        echo "  the layouts the leaves lift, re-freeze (src/ath11k_lift/frozen/README) and rebuild" >&2
        exit 1
      }
    done
    echo "LINT: ath11k-drift ok -- frozen layouts match $A11K_TREE"
  fi
  ubi32-elf-gcc -Os -ffreestanding -fno-builtin -I "$SRC/ath11k_lift" -I "$A11K" \
      -include ath11k_shim.h -c "$SRC/nss_ath11k_leaves.c" -o "$STEM.leaves.o"
  OBJS="$OBJS $STEM.leaves.o"
  # Cross-check the engine's hand-decoded HW bitfields (common/a11k_bits.h: the REO
  # wild-DMA filter + WBM completion classifier) against the REAL backports masks.
  # -fsyntax-only: pure assert TU, nothing linked. A moved bit fails here instead of
  # silently disarming the AXI-wedge filter on a header bump.
  ubi32-elf-gcc -fsyntax-only -ffreestanding -fno-builtin -I "$SRC" -I "$SRC/ath11k_lift" -I "$A11K" \
      -include ath11k_shim.h "$SRC/a11k_bits_check.c" || {
    echo "gen.sh: a11k_bits.h drifted from the ath11k HAL headers (see a11k_bits_check.c)" >&2
    exit 1
  }
  # The rx-buf cookie layout the leaves carry lifted (buf_id 13:0, fw post generation 17:14,
  # pdev 20:18 -- ath11k 9999) must be the host's: a wider host buf_id would read the
  # generation as part of the id and mis-key every fw-posted buffer.
  for d in 'DP_RXDMA_BUF_COOKIE_BUF_ID[[:space:]]+GENMASK\(13, 0\)' \
	   'DP_RXDMA_BUF_COOKIE_FW_GEN[[:space:]]+GENMASK\(17, 14\)' \
	   'DP_RXDMA_BUF_COOKIE_PDEV_ID[[:space:]]+GENMASK\(20, 18\)'; do
    [ -z "${A11K_TREE:-}" ] || grep -qE "#define[[:space:]]+$d" "$A11K_TREE/dp.h" || {
      echo "gen.sh: $A11K_TREE/dp.h lacks '$d' -- the host needs ath11k 9999 (rx-buf cookie layout)" >&2
      exit 1
    }
  done
  # The one HTT-domain field (WBM FW-completion status) lives in dp.h, too heavy to
  # compile freestanding -- grep-verify its GENMASK(hi,lo) matches A11K_WBM_HTT_STATUS
  # (against a live tree only: dp.h is not frozen).
  if [ -n "${A11K_TREE:-}" ]; then
  HTT_LINE=$(grep -hE '#define[[:space:]]+HTT_TX_WBM_COMP_INFO0_STATUS' "$A11K_TREE/dp.h" | head -1)
  HTT_HI=$(printf '%s' "$HTT_LINE" | sed -nE 's/.*GENMASK\(([0-9]+),[[:space:]]*([0-9]+)\).*/\1/p')
  HTT_LO=$(printf '%s' "$HTT_LINE" | sed -nE 's/.*GENMASK\(([0-9]+),[[:space:]]*([0-9]+)\).*/\2/p')
  A_SH=$(grep -E '#define[[:space:]]+A11K_WBM_HTT_STATUS_SH' "$SRC/common/a11k_bits.h" | awk '{print $3}' | tr -dc 0-9)
  # A11K_WBM_HTT_STATUS_MASK 0xf => 4 bits => hi = lo+3
  if [ "$HTT_LO" != "$A_SH" ] || [ "$HTT_HI" != "$((A_SH + 3))" ]; then
    echo "gen.sh: HTT_TX_WBM_COMP_INFO0_STATUS GENMASK($HTT_HI,$HTT_LO) != A11K_WBM_HTT_STATUS (sh=$A_SH,width=4) -- a11k_bits.h drift" >&2
    exit 1
  fi
  fi
}

ubi32-elf-ld  -T "$STEM.gen.lds" -o "$LINKED" $OBJS
case "$OUT" in
  # stripped: the symbol table carries the build's source paths, and the shipped image must hash
  # the same wherever it is built (the firmware package checks build/release.sha256)
  *.elf) ubi32-elf-strip --strip-all -R .tcmlane -o "$OUT" "$LINKED" ;;
  *.bin) ubi32-elf-objcopy -O binary -R .resource_table "$LINKED" "$OUT" ;;
esac

# ---- BLOB IDENTITY MANIFEST (build/check-blob.sh verifies a shipped .bin against it) ----
# A firmware image is an opaque binary once it is copied into the openwrt package, and its
# filename is not evidence of which variant, lane count or ABI it was built from. Record what
# the image actually IS, next to it.
cat > "$OUT.manifest" <<EOF
# generated by gen.sh -- do not edit. Verified by build/check-blob.sh.
variant     $NAME
def         $(basename "$DEF")
lane_count  $LANE_COUNT
core        $CORE
diag        ${DIAG:-0}
abi_stamp   ${ABI_STAMP:-unstamped}
sha256      $(sha256sum "$OUT" | cut -d" " -f1)
bytes       $(wc -c < "$OUT")
EOF

echo "$OUT $(wc -c < "$OUT")B @ $NSS_BASE  (variant=$NAME core=$CORE lanes=$LANE_COUNT)"

# region-discipline RATCHET: fails only when a datapath file adds a NEW escape
# hatch past its checked-in baseline (build/region-lint.baseline). No longer
# advisory -- a regression here is a hard build failure.
"$(dirname "$0")/region-lint.sh"
# ★ stack-lint: the deepest worker call chain fits its TCM stack stride, no recursion, every call
# resolved. It replaces frame-lint: the "ubi32-gcc frame-slot bug" that guarded against was
# the crt.S worker-stack overlap (docs/worker-stack-overlap.md); the runtime half is
# lane_stack_ok().
"$(dirname "$0")/stack-lint.sh" "$LINKED" "$TCM_STACK_STRIDE_LOG2" || exit 1


# ★ CARVE-LINT: region handles must be DERIVED through a named constructor, never
# spelled at a use site. The type checker alone has a hole -- a hand-written
# `(nomap_t){pa}` type-checks even when pa moved to uncached IMEM, because then every
# op on it is consistently a nomap op. That exact literal killed the IMEM bring-up
# (a cache drain on non-cacheable SRAM; fw dead on boot, no diagnostic).
# Mutation-tested: that literal SURVIVES the compiler and is caught here.
"$(dirname "$0")/carve-lint.sh" || exit 1

# ★ line-lint: the mailbox is cacheable DDR shared with the host, and a cached store + flush
# writes back the WHOLE 32-byte line -- so a fw counter sharing a line with a host-written
# field reverts the host on every publish. That is how MBF_DL_DONE kept coming back from the
# dead, found on silicon days later. See build/line-lint.sh.
"$(dirname "$0")/line-lint.sh" || exit 1

# ★ lift-lint: nss_ath11k_leaves.c carries ath11k leaves VERBATIM, and the fw calls them with
# (struct ath11k_base *)0 -- there is no ath11k_base on the NSS. Any `ab->` in there is a read
# from physical address 0, and where it is a function-pointer call, an indirect jump through
# whatever address 0 holds. See build/lift-lint.sh.
"$(dirname "$0")/lift-lint.sh" || exit 1
# ★ owner-lint: docs/RING-OWNERSHIP.md is the statement of who writes each ring. A doorbell
# the firmware rings that the table does not declare is a new writer on some ring, which is
# the change class behind every shared-ownership wedge -- so it fails the build.
"$(dirname "$0")/owner-lint.sh" || exit 1
# ★ host tests: run the REAL datapath logic (test/ includes the source fragments, with
# only the ubi32 cache/moveio intrinsics stubbed) against the bug classes that turned out
# to be plain arithmetic -- the dup-gate, the multi-lane interleave, the ring cursors.
# Each of these classes is otherwise found only on hardware. Skips cleanly if the
# host toolchain or the address space is unavailable; a genuine FAILURE stops the build.
"$(dirname "$0")/test_host.sh" || exit 1

# (the ath11k MBF / 950-table copy checks are gone: ath11k includes nss_abi.h now)
