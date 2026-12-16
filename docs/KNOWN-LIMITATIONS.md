# NSS Wi-Fi offload: known limitations

What the offload does not cover today, so testers know what to expect. Each
item works; it just runs on the host CPU instead of the NSS.

## Multicast to Wi-Fi clients (IPTV) is not offloaded

Multicast and broadcast frames are always handed to the host. The bridge's
multicast-to-unicast then makes one copy per subscribed Wi-Fi client, and
ath11k transmits each copy from the ARM.

Measured: one group from a LAN port to four Wi-Fi clients on
three radios, 1316-byte UDP (the IPTV packet size).

| Group rate | Loss per client | Router idle |
|---|---|---|
| 20 Mbit/s | 0 % | 81 % |
| 50 Mbit/s | 0 % | 67 % |
| 100 Mbit/s | 10.9 % | 52 % |
| 200 Mbit/s | capped at ~74 Mbit/s | 51 % |

One or two HD streams are fine; several 4K streams to several clients are
not. The fix needs the firmware lanes to replicate a group to several radios
(a PPE rule can queue a frame to only one lane). Deferred.

Unicast streaming (HLS, DASH and most IPTV apps today) is offloaded.

## Other traffic that stays on the host

- **Control frames.** Broadcast, ARP, DHCP, mDNS and EAPOL go to the host
  on purpose: it must see them.
- **The first packets of a connection or bridged pair**, until the host
  arms it (well under a second).
- **Traffic to or from the router itself** (web UI, DNS, an iperf server
  on the router).
- **An SSID that is itself a tagged VLAN member** of a VLAN-filtering
  bridge. Untagged APs in any VLAN are offloaded.

The router as a Wi-Fi client is offloaded when it routes: a station uplink
(OpenWrt's `wwan`) forwarding for hosts behind it, and a repeater (an access
point and a station on the same radio, the clients routed out through the
station). Routed traffic between two SSIDs (a guest network and the LAN) is
offloaded too, on the same radio or across radios.

## 4-address (WDS) stations: how many are offloaded

A station in 4-address mode (`option wds 1` on both ends, bridged into the
LAN of the router it connects to) works and is offloaded at both ends, and
so are the wired and WiFi hosts behind it. The access point offloads up to
3 such stations on its 2.4/5 GHz radios and 6 on 6 GHz, and up to 64 hosts
behind them in all. Stations and hosts past those numbers still work, with
their downlink carried by the router's CPU.

## If a firmware lane stalls

A watchdog checks every firmware lane. If one stops making progress, the
router logs `LANE WATCHDOG ... STALLED` (see `logread`) and LuCI's
NSS WiFi Offload status page shows a red alert naming the radio.

By default the router does **not** recover by itself: the WiFi on that
radio, and soon the wired ports too, stop working until the offload is
restarted (`/etc/init.d/nss-offload restart`) or the router reboots. This is
deliberate during testing, so stalls get noticed. Please report one with
the output of `logread` and `cat /sys/kernel/debug/nss-wifi/status`.

To have the router recover on its own instead, tick **Settings → Automatic
fallback on a stalled lane** (or `uci set nss.offload.lane_fallback=1`).
It then switches every radio to the native ath11k datapath within about a
second of the stall, until the offload restarts.

## A radio whose firmware crashes

When a radio's own (ath11k) firmware crashes, the offload takes every
radio back to the native ath11k datapath at once, and about a minute and a half
later (it waits 75 s for the crashed radio) re-arms with the radios that
are still up. The crashed radio stays on the native path. On this board
ath11k's crash recovery does not work for either radio, with or without
the offload (the QCN9074 loops on its RDDM reset, the IPQ8074 radios
restart their Q6 but WMI stays down), so a crashed radio is back only
after a reboot. If a recovery ever completes, the offload takes the radio
back on its own.

Fixed, both found with simulated crashes under load: (1) a
radio crash no longer leaves the router deaf on its wired ports -- the dead
radio's lane kept the EDMA's one RX engine waiting on its empty fill ring;
such a lane now drains and drops (MBF_LANE_GONE); (2) an IPQ8074 radio crash
no longer panics the box -- the teardown wrote ring registers of the
powered-down WCSS (SError); ath11k's offload glue now leaves the registers of
a device it is recovering alone.

A crash in the few seconds between arming and the hand-over to the
firmware makes the arm fail; `/etc/init.d/nss-offload restart` arms again.
