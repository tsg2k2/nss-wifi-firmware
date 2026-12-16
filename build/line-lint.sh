#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# line-lint.sh — THE SINGLE-OWNER CACHE-LINE LAW, enforced.
#
# The mailbox is cacheable DDR shared with the host. A cached store followed by a flush
# writes back the WHOLE 32-byte line, including this core's stale copies of every other field
# on it. So a firmware counter that shares a line with a HOST-written field will, on every
# publish, quietly revert whatever the host last wrote there.
#
# That is not hypothetical. It is how MBF_DL_DONE kept coming back from the dead (patch 985:
# "the lane's next counter flush rewrote the line from its cached copy and restored the stale
# 0xD10E marker"), and it is why dl_wbm_ok/err/laststat had to be relocated off 0x3c0. Both
# were found on silicon, days later, presenting as something else entirely.
#
# The law: NO 32-BYTE LINE MAY CARRY BOTH AN H2N (host-written) AND AN N2H (fw-written) FIELD
# -- unless every fw publish on that line is an uncached moveio (mb_pub_io / mb_bump_io),
# which never dirties the line and so can never write a neighbour back.
#
# Directions come from each field's own comment in common/mbox.h (the FIRST H2N/N2H token --
# later ones are historical notes about where a field used to live). Offsets come from the
# MBOX_AT list, which is itself compile-asserted against the canonical host header, so this
# lint cannot be fooled by a comment that disagrees with the struct.
set -u
cd "$(dirname "$0")/.."
MBOX=src/common/mbox.h
BASE=build/line-lint.baseline

python3 - "$MBOX" "$BASE" src/nss_stages.c src/nss_hmt_engines.c src/lane.h src/lane_wbm.c src/lane_dl.c src/lane_run.c src/nss_lib.c <<'PY'
import re, sys
mbox, baseline = sys.argv[1], sys.argv[2]
src = open(mbox).read()
code = "".join(open(f).read() for f in sys.argv[3:])

offs = {m.group(1): int(m.group(2), 16)
        for m in re.finditer(r'MBOX_AT\((\w+),\s*(0x[0-9a-f]+)\);', src)}
# ★ direction comes from the field's TYPE, not its comment. h2n_u32/n2h_u32 are distinct
# types the accessors enforce with _Generic, so a field cannot be tagged one way here and
# used the other way in the datapath -- which a comment could not prevent.
dirs = {}
for m in re.finditer(r'\b(h2n|n2h)_u32\s+(\w+)(?:\[[^\]]*\])*;', src):
    dirs[m.group(2)] = m.group(1).upper().replace('H2N', 'H2N').replace('N2H', 'N2H')

# a field is LINE-DIRTYING if the firmware publishes it with a cached store (mb_pub/mb_bump);
# the _io forms are moveio and never dirty the line.
def dirties(f):
    return re.search(r'\bmb_(pub|bump)\(\s*%s\b' % re.escape(f), code) is not None

allow = set()
try:
    for ln in open(baseline):
        ln = ln.split('#')[0].strip()
        if ln:
            allow.add(ln)
except FileNotFoundError:
    pass

lines = {}
for n, o in offs.items():
    lines.setdefault(o >> 5, []).append((n, o))

fail = 0
for ln, fields in sorted(lines.items()):
    tags = {dirs.get(n) for n, _ in fields if dirs.get(n)}
    if not ('H2N' in tags and 'N2H' in tags):
        continue
    bad = [n for n, _ in fields if dirs.get(n) == 'N2H' and dirties(n)]
    key = "0x%03x" % (ln * 32)
    if not bad:
        print("LINE-LINT ok   line %s: mixed direction, but every fw publish on it is moveio" % key)
        continue
    if key in allow:
        print("LINE-LINT nag  line %s: %s dirty the line (baselined)" % (key, ", ".join(bad)))
        continue
    hosts = [n for n, _ in fields if dirs.get(n) == 'H2N']
    print("LINE-LINT FAIL line %s: %s %s published with a CACHED store (mb_pub/mb_bump), and "
          "the flush writes the whole line back over the host-written %s on it. Use "
          "mb_pub_io/mb_bump_io, or move the field to its own line."
          % (key, ", ".join(bad), "is" if len(bad) == 1 else "are", ", ".join(hosts)))
    fail = 1

# ★ Every field must declare a direction, or the law silently stops covering it. The whole
# mailbox is annotated, so an undirected field is a NEW field whose author
# did not say who owns it -- which is exactly the question this lint exists to force.
undirected = sorted(n for n in offs if not dirs.get(n))
if undirected:
    print("LINE-LINT FAIL %d mbox field(s) declare no H2N/N2H direction, so the single-owner "
          "line law cannot be checked for them: %s. Declare each as h2n_u32 (host-written) "
          "or n2h_u32 (fw-written) in struct mbox." % (len(undirected), ", ".join(undirected)))
    fail = 1

print("LINE-LINT: PASS (single-owner cache-line law holds)" if not fail
      else "LINE-LINT: FAIL")
sys.exit(fail)
PY
