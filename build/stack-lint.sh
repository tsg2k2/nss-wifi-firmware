#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# stack-lint -- BUILD-TIME guard: the deepest call chain of a worker lane fits its stack.
#
# Each worker thread gets 1 << TCM_STACK_STRIDE_LOG2 bytes of TCM stack (crt.S HMT_SPAWN:
# sp = TCM_STACK_BASE + tid * stride, growing down). A chain deeper than that runs into the next
# worker's frames, which presents as "the other lane's value" in a lane: a crt.S stride bug
# (13 << tid instead of tid << 13) once did exactly that and looked like a compiler bug
# (docs/worker-stack-overlap.md). This lint walks the call graph from the worker entry, sums the
# prologue reservations along every path and fails if the deepest exceeds the stride less a
# margin. It also fails on recursion and on a call it cannot resolve (the depth would be unknown).
# The runtime half is the lane's own sp check at engine entry (lane_run.c, park 0xE1).
#
# usage: stack-lint.sh <linked.elf> [stride_log2] [root]
set -e
here=$(dirname "$0")
elf=$1; log2=${2:-13}; root=${3:-hmt_thread}
[ -n "$elf" ] && [ -f "$elf" ] || { echo "stack-lint: usage: stack-lint.sh <linked.elf> [stride_log2] [root]"; exit 0; }
# the tools: OBJDUMP/NM, else the toolchain the build uses (UBI32_TOOLCHAIN), else the
# repository's own, else PATH. Without them the depth is unknown: that fails, it does not skip.
tool() {
	for t in ${UBI32_TOOLCHAIN:+$UBI32_TOOLCHAIN/bin/ubi32-elf-$1} $here/../toolchain/install/bin/ubi32-elf-$1; do
		[ -x "$t" ] && { echo "$t"; return; }
	done
	command -v ubi32-elf-$1 || true
}
OBJDUMP=${OBJDUMP:-$(tool objdump)}
NM=${NM:-$(tool nm)}
[ -n "$OBJDUMP" ] && [ -x "$OBJDUMP" ] && [ -n "$NM" ] && [ -x "$NM" ] ||
	{ echo "stack-lint: FAIL: no ubi32-elf-objdump/nm (set UBI32_TOOLCHAIN, or OBJDUMP and NM)"; exit 1; }
dis=$(mktemp); syms=$(mktemp); trap 'rm -f "$dis" "$syms"' EXIT
"$OBJDUMP" -d "$elf" > "$dis" 2>/dev/null
"$NM" -n "$elf" > "$syms" 2>/dev/null
python3 - "$dis" "$syms" "$log2" "$root" <<'EOF'
import re, sys
dis, syms, log2, root = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
STRIDE = 1 << log2
MARGIN = 256			# headroom for what the walk cannot see (compiler temporaries at call sites)
addr2fn = {}
for line in open(syms):
    p = line.split()
    if len(p) == 3 and p[1] in 'tT':
        addr2fn[int(p[0], 16)] = p[2]
frame, calls, unresolved = {}, {}, {}
fn = None
reg = {}			# register -> target address being formed (moveai %hi + lea %lo)
in_pro = False
hdr = re.compile(r'^([0-9a-f]+) <([^>]+)>:$')
for line in open(dis):
    m = hdr.match(line)
    if m:
        fn = m.group(2); frame[fn] = 0; calls[fn] = set(); in_pro = True; reg = {}
        continue
    if fn is None or '\t' not in line:
        continue
    ins = line.split('\t')[-1].strip()
    if in_pro:
        m = re.match(r'(?:pdec sp,(\d+)\(sp\)|leai sp,-(\d+)\(sp\)|move\.4 -(\d+)\(sp\)\+\+,)', ins)
        if m:
            frame[fn] += int(next(g for g in m.groups() if g))
            continue
        in_pro = False
    m = re.match(r'moveai (a\d),#%hi\(0x([0-9a-f]+)\)', ins)
    if m:
        reg[m.group(1)] = int(m.group(2), 16); continue
    m = re.match(r'lea\.1 (a\d),(-?\d*)\((a\d)\)', ins)
    if m and m.group(3) in reg:
        reg[m.group(1)] = reg[m.group(3)] + int(m.group(2) or 0); continue
    m = re.match(r'calli a\d,(-?\d+)\((a\d)\)', ins)
    if m:
        t = reg.get(m.group(2))
        if t is not None and (t + int(m.group(1))) in addr2fn:
            calls[fn].add(addr2fn[t + int(m.group(1))])
        elif t is None and m.group(2) == 'a5':
            pass			# calli a5,0(a5) on the caller's link register = the return
        else:
            unresolved.setdefault(fn, 0); unresolved[fn] += 1
        continue
    m = re.match(r'call a\d,.*<([^>+]+)>', ins)
    if m:
        calls[fn].add(m.group(1))
memo, path, bad = {}, [], []
def depth(f):
    if f in memo: return memo[f]
    if f in path:
        bad.append('recursion: ' + ' -> '.join(path[path.index(f):] + [f])); return 0
    path.append(f)
    best, via = 0, []
    for c in calls.get(f, ()):
        d, v = depth(c)
        if d > best: best, via = d, v
    path.pop()
    memo[f] = (frame.get(f, 0) + best, [f] + via)
    return memo[f]
if root not in frame:
    print(f"stack-lint: root {root} not found -- skipping"); sys.exit(0)
d, chain = depth(root)
reach = set(); todo = [root]
while todo:
    f = todo.pop()
    if f in reach: continue
    reach.add(f); todo += list(calls.get(f, ()))
for f in sorted(reach):
    if f in unresolved:
        bad.append(f"unresolved call in {f} ({unresolved[f]}x): its depth is unknown")
print(f"STACK-LINT  deepest chain from {root}: {d} B of {STRIDE} (margin {MARGIN})")
print("            " + " -> ".join(f"{c}({frame.get(c, 0)})" for c in chain))
if d > STRIDE - MARGIN:
    bad.append(f"{d} B > {STRIDE - MARGIN} B: a worker's stack would run into the next worker's")
for b in bad: print("STACK-LINT FAIL " + b)
print("STACK-LINT: " + ("FAIL" if bad else "PASS"))
sys.exit(1 if bad else 0)
EOF
