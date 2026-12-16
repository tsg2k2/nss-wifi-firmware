#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# ★ CARVE-LINT -- "never spell a region at a use site".
#
# WHY THIS EXISTS. The typed-region system makes an illegal op on a
# region a COMPILE error (nomap_drain_t on an imem_t won't type-check). That check
# has a HOLE: a hand-written `(nomap_t){ RING_PA }`
# compiles fine even when RING_PA is in uncached SRAM, because then EVERY op on it
# is a nomap op -- the type is SELF-CONSISTENTLY WRONG and the compiler cannot know
# the address moved. The firmware then dies on boot with no diagnostic.
#
# Mutation-tested: such a literal SURVIVES the type checker but is
# caught here. The two guards are complementary and neither is sufficient alone:
#   types  -- given a correctly-derived handle, a wrong OP is impossible
#   carve  -- forces the handle to be DERIVED, so the type follows the config
#
# Rule: in datapath sources, construct region handles ONLY through the named
# constructors (nomap_at / imem_hnd / imem_at / mmio_at / dmaprod_at / ring_hnd ...).
# region.h itself is where those constructors live, so it is exempt.
set -u
cd "$(dirname "$0")/.."
RE='\((nomap_t|imem_t|dmaprod_t|mmio_t|pcie_t|tcm_t)\)[ \t]*\{'
bad=0
for f in src/*.c src/*.inc src/common/*.h; do
	case "$f" in */region.h) continue;; esac
	[ -e "$f" ] || continue
	hits=$(grep -nE "$RE" "$f" 2>/dev/null)
	[ -z "$hits" ] && continue
	echo "CARVE-LINT: $f spells a region type at a use site:"
	echo "$hits" | sed 's/^/    /'
	bad=$((bad + $(echo "$hits" | wc -l)))
done
if [ "$bad" -ne 0 ]; then
	echo "CARVE-LINT: FAIL -- $bad hand-written region literal(s)."
	echo "  Use a named constructor so the TYPE FOLLOWS THE CONFIG; a spelled type"
	echo "  silently defeats the region checker when the address moves regions."
	exit 1
fi
echo "CARVE-LINT: OK (0 hand-written region literals; all handles derived)"
