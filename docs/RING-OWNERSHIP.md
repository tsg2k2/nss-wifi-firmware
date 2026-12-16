# Ring ownership — who produces, who consumes, who rings, for the life of an arm

This is the design statement for every ring the datapath touches, with its ONE producer, ONE consumer and ONE doorbell writer
while the offload is armed. `build/owner-lint.sh` reads the machine section at the bottom and
fails the firmware build if the firmware rings a doorbell that is not declared here, or if a
host-side guard named here is missing from the ath11k patches.

The law: **a ring changes hands only at arm and at teardown, never while armed.** Every wedge
class seen during development was a ring with two writers in the same instant (host TP under a fw
consumer, native reap under a fw grant, host refill under a fw recycle, host free of a
fw-posted buffer). Where the table below still shows two agents, that is the remaining work,
listed in §3.

## 1. Downlink (WAN → client), per worker lane `li`

| Ring / object | Producer | Consumer | Doorbell writer | Static? |
|---|---|---|---|---|
| EDMA RXDESC ring `4+li` (`LANE_RING_PA`) | EDMA (PPE-steered frames) | fw lane (`dl_consume`, zero-on-consume) | CONS: fw (`LANE_CONS_DB_PA`); PROD: hardware | yes — host programs base/size/enable at arm only |
| EDMA RXFILL ring `li` (`LANE_RFB_PA`) | fw lane (`dl_consume` retained recycle, `wbm_id_accept` proven recycle); host prefills ONCE at arm from the EDMA's live fetch index | EDMA | PROD: fw (`LANE_RF_HP_DB_PA`, the sync/flush/blocking doorbell primitive) | yes |
| DL frame pool (per lane, `pool_base + n*rf_bsz`) | — (buffers circulate RXFILL → RXDESC → TCL → WBM → RXFILL) | — | — | yes — allocated by the host at arm (nss_region, or dma_alloc for the PCIe radio) and never touched by it again |
| Reserved TCL data ring (`cfg.tr`) | fw lane (`egress_tcl`) | WCSS | HP: **fw** (`dl_ring_tcl` and the paced in-batch doorbell: posted write + read-back), a SoC lane's WCSS register always, a PCIe lane's QCN9074 BAR register when the host hands it over (ABI 3.4 lane geom `db_own`, nss-wifi `fw_rings=Y`, the default: the host hands the firmware the BAR base and every ring's register); held off by `MBF_PCIE_HOLD` before the card powers down. `fw_rings=N` puts the host relay kthread back on it (from `DL_PUB_TCLHP`). Two PCIe hang causes are excluded by design: a posted doorbell left in flight (hence the read-back) and two agents on one BAR | yes after the first inject — the host advances the ring between staging and ath11k's reservation latch, so `dl_prime` adopts the live HP instead of the geom seed |
| Reserved WBM completion ring | WCSS | fw lane (`wbm_drain`, bounded by the producer index) | TP: **fw** (`dl_ring_wbm`, the blocking doorbell: DDR anchor sync+flush first, so the consume writebacks land before the WCSS may produce there again, then a blocking write; once per drain), SoC and PCIe lanes alike when `db_own` hands it over (ABI 3.4, `fw_rings=Y`); not while `MBF_PCIE_HOLD` is set. `fw_rings=N`: the host relay kthread mirrors the published tp. A lane is the firmware's whole or the relay's whole | one writer per lane |
| In-flight table `lanes[li].pend[]` | fw (`wbm_id_track`) | fw (`wbm_id_accept`) | — | yes |
| TX cookies (`DL_TX_COOKIE`) | fw | WCSS → fw | — | yes: bit 16 (`DL_TX_COOKIE_MARK`) is a bit ath11k can never allocate, so a fw completion is never decoded as a host `msdu_id` (patch 991 group), and a host completion on the fw's ring is refused by the mark (`wbm_id_accept`) |

## 2. Uplink (client → WAN)

| Ring / object | Producer | Consumer | Doorbell writer | Static? |
|---|---|---|---|---|
| REO destination rings (`n_reo`, per pdev) | WCSS MAC | **fw while granted (`MB->go == 2`), host otherwise** | TP: **fw while granted** (`reo_tp_publish`: the ring's TP register from UL geom `hw_tp_pa`, ABI 3.4, the blocking doorbell, one per moved ring per pass; a PCIe ring not under `MBF_PCIE_HOLD`); it still publishes the relay word (`NSS_RELAY_PA + slot*0x40`, `reo_tp_word`) the handoff resumes from, and the host relay only mirrors the head for such a ring (`ath11k_nss_reo_relay` with no tail words). With `fw_rings=N` the host relay tick (and ath11k's REO NAPI) writes the TP register from that word. **Handoff (ath11k 99994 + `ulane_seed_tp`): the same word carries the resume point both ways** -- at a quiesce the host adopts the fw's published TP instead of jumping to HP, and before every GO=2 it writes its own consumed index there with bit 31 set, which the fw seeds from and then overwrites clean. Neither edge skips an entry. The host also hands back, as spares over rbr, what it consumed from the fw's pool while native (`ath11k_nss_ho_deficit`) | **no — time-sliced** (§3.1) |
| SW2RXDMA refill rings (per pdev) | **fw (`refill_recycle`) while `ath11k_nss_owns_refill()`, host HOST2RXDMA otherwise**; in a multi-worker blob every worker enqueues, serialised by `nss_rf_lock` on one shared cursor per pdev (`g_rf_cur`, seeded from the live HP only after a revoke) | MAC RXDMA | HP: fw (`u->rf_hp_pa[i]`, batched; multi-worker: under `nss_rf_lock`, from the shared cursor, so it never moves backwards); TP: the LMAC's rdp shadow, published raw by ath11k 99991 and read by the fw with a moveio in the `UL_RF_POOL` build, which queues recycles and fills the ring to TP-1 each pass (`ul_refill_pool_pass`, doorbell `g_rf_hp_pa[i]` from the same shared cursor); the host relay word (`ath11k_nss_refill_tp`) is kept for other readers | **no — two producers across states** (§3.2) |
| Cookie → buffer table (`buftab`, `NSS_RGN_BUFTAB_PA`) | host (`ath11k_nss_buftab_set` at every refill alloc, `_clr` sentinel at every take-back) | fw (`refill_recycle` reads, refuses `HOST_OWNED`) | — | yes as a table; the buffers it names are the §3.2 hazard |
| RX-error return ring (`rbr`) | host (errored / monitor buffers re-posted with their idr frozen) | fw (`rbr_reclaim`) | — | yes |
| Exception ring (`exc`) | fw (`exc_produce`: EAPOL, control, flow seeds) | host (ath11k drain) | — | yes |
| Exception return (replacement buffers) | host | fw (`exc_reclaim`) | — | yes |
| EDMA TX inject ring (per lane) | fw (`egress_edma`) | EDMA | PROD: fw (`u->inj_hp_pa`) | yes |
| EDMA TxCmpl ring (per lane) | EDMA | fw (`ul_drain`) | CONS: fw (`u->cmpl_cons_pa`) | yes |
| Bounce pool (per lane) | fw | EDMA | — | yes |

## 3. What is still shared, and the change that makes it static

### 3.1 REO rings are granted and revoked at runtime — FIRST STEP DONE (ath11k patch 9992)
The liveness gate decides by the grant: with `GO == 2` a frozen pass counter is
an alarm (`NSS F1.2 alarms under grant`, soc_dp_stats) and the rings stay with the firmware;
with `GO != 2` the host owns them exactly as before. What remains of this item is the explicit
teardown path for a firmware that dies under a grant (today: operator re-arm).
The host grants (`GO=2`) from its tick, revokes on quiesce, and the F1.2 liveness gate hands
the rings back to the native reaper when the fw pass counter freezes. Every engage of that gate
manufactured the double-own it exists to prevent (several engages per run, each
`RECOVERED after 0ms`). **Static form:** grant once at arm, never revoke while armed; a fw that
stops publishing is a failed arm, handled by tearing the arm down (rings quiesced, EDMA disabled,
native resumed from a clean state) — not by resuming native reap underneath a possibly-live fw.
The `native reap while armed` counter (patch 999 group) must read 0 by construction, i.e. the
host's REO NAPI is gated off entirely under the grant rather than skipped per descriptor.

### 3.2 The refill ring has two producers over the life of a boot, and a buffer has two owners
While the fw owns the refill ring it recycles buffers by cookie through the host-written buffer
table; the host still takes buffers back (`idr_remove` → deliver or free) on its own RX error,
monitor-status, defrag and native-reap paths. The sentinel (`NSS_BUFTAB_HOST_OWNED`) stops the
fw recycling a buffer AFTER the host took it back; nothing stops the case where the fw posted it
BEFORE — the MAC then DMAs into an address the host has freed. That is the shape of finding 8
(SLUB named a ~1900-byte MAC RX-DMA on a live slab object, 8/8 samples). **Instrument:** ath11k
patch `9991` counts host take-backs while the fw owns the refill ring (`NSS host free while fw
owns refill` in `soc_dp_stats`); since `9992` the exception hand-off (the one legitimate host
clear under a grant) is excluded, so a clean run reads 0. Record it with `corrected` on every run. **Static form:** while
armed the host never takes an RX buffer back at all — every path that would (`rbr` already does
this for RX errors) re-posts through a fw-drained return ring, and the host's native REO reap is
off under the grant (§3.1). Then the buffer table becomes write-once-per-alloc and the sentinel
is unreachable.

### 3.3 The radios' ring pointers -- the firmware's
Every TCL head, WBM tail and REO tail the offload moves is written by the firmware itself, the
QCN9074's PCIe BAR included (ABI 3.4: lane geom `db_own`, UL geom REO `hw_tp_pa`; nss-wifi
`fw_rings`, default Y). Measured A/B against the 100 us adaptive relay (2 rounds interleaved): 6 GHz flood idle air 4.3-4.4 % vs 4.1-4.6 %, TCP DL 1.50-1.54 vs 1.51-1.55 G, UL
2.27-2.56 vs 2.51-2.54 G, host relay writes 0 vs ~8 k WBM + ~3-6 k TCL per second. One writer per
register in either mode. Before a PCIe card powers down the host sets `MBF_PCIE_HOLD` (reboot
notifier, device teardown): a BAR access after that is an SError (tested: a reboot under a 6 GHz
flood and a simulated QCN9074 crash under one are both clean).

### 3.4 The TCL HP seed — DONE (ath11k patch 9993)
The host used to snapshot the TCL HP at staging while ath11k kept producing into the "reserved"
ring until the relay tick latched the reservation at offload=Y. The lane adopted the moved HP at
its first inject, and the host frames' completions reached its WBM ring as host cookies: it
refused them (one run: 43 descriptors), and those skbs never saw a completion. Now ath11k exports `ath11k_nss_tx_reserve_for_stage()` (latch + drain verdict: 500 ms
minimum and an empty txbuf idr on the reserved rings), and the loader polls it before its first
live-HP read and refuses to stage without it. owner-lint requires the export. Measured on a fresh
boot under bidirectional load: latch to drain in 530 ms, staged HP 0 == adopted HP 0, `alien=0`
after 5.1 M frames. `dl_prime` keeps the adoption as a safety net; it is a no-op by construction.

## 4. Machine section (read by build/owner-lint.sh)

Every doorbell the firmware may ring, as the expression at the call site; anything else fails.

```owner-lint:fw-doorbells
LANE_RF_HP_DB_PA(li)
c->wbm_tp_pa
LANE_CONS_DB_PA(li)
dbpa
pdb
u->inj_hp_pa
u->cmpl_cons_pa
u->rf_hp_pa[i]
rf_hp_pa[i]
g_rf_hp_pa[i]
lane_dbs[u->li].rhwtp[i]
```

Host-side guards the table relies on; each must be ADDED by some ath11k patch.

```owner-lint:host-guards
ath11k_nss_owns_refill
ath11k_nss_buftab_clr
ath11k_nss_refill_tp
NSS_BUFTAB_HOST_OWNED
ATH11K_NSS_TX_COOKIE_MARK
ath11k_nss_tx_reserve_for_stage
```
