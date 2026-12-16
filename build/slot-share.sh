#!/bin/sh
# SPDX-License-Identifier: GPL-2.0-only
# slot-share -- how many values share a stack slot, per guarded function, from a gcc build's dumps.
#   reload dump (-fdump-rtl-reload): "Assigning R ... slot N of P" = spilled pseudo R reuses P's slot
#   expand dump (-fdump-rtl-expand-details): "Partition N: size S" followed by >1 variable = locals
#   sharing one stack slot
# Historical: the "ubi32-gcc frame-slot bug" (two live values in one slot) was the worker-stack
# overlap (docs/worker-stack-overlap.md); this measures what gcc itself shares. With
# no sharing at all it cannot happen through either mechanism.
# usage: slot-share.sh <dir with rxtx8.c.*r.reload and rxtx8.c.*r.expand>
d=$1
FN='hmt_lane_engine_[0-9]|uplink_reap_pass|load_lane_cfg'
awk -v FN="$FN" '/^;; Function /{fn=$3} /Assigning .* slot [0-9]+ of/ { if (fn ~ FN) s[fn]++ }
  END { for (k in s) printf "reload-share %-20s %d\n", k, s[k] }' "$d"/rxtx8.c.*r.reload | sort
awk -v FN="$FN" '/^;; Function /{fn=$3}
  /^Partition [0-9]+: size/ { getline v; n = split(v, a, /[ \t]+/); c = 0; for (i = 1; i <= n; i++) if (a[i] != "") c++;
      if (c > 1 && fn ~ FN) s[fn] += c - 1 }
  END { for (k in s) printf "stack-share  %-20s %d\n", k, s[k] }' "$d"/rxtx8.c.*r.expand | sort
