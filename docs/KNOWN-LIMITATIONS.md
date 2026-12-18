# NSS Wi-Fi offload: known limitations

What the offload does not cover today, so testers know what to expect. Each
item works; it just runs on the host CPU instead of the NSS.

## Multicast to Wi-Fi clients (IPTV) is not offloaded

Multicast and broadcast frames are always handed to the host. The bridge's
multicast-to-unicast then makes one copy per subscribed Wi-Fi client, and
ath11k transmits each copy from the ARM.

Measured on release 8, the numbers in the release 9 README: one group from
a wired host to one 5 GHz client arrives without loss at 50 and 200 Mbit/s.
The router's idle time falls from 99 % to 92 % at 50 Mbit/s, 82 % at 200
Mbit/s (about 17-18 % of the CPU) and 74 % with 600 Mbit/s offered.

An older measurement (release 1) with one group to four Wi-Fi clients on
three radios, 1316-byte UDP (the IPTV packet size):

| Group rate | Loss per client | Router idle |
|---|---|---|
| 20 Mbit/s | 0 % | 81 % |
| 50 Mbit/s | 0 % | 67 % |
| 100 Mbit/s | 10.9 % | 52 % |
| 200 Mbit/s | capped at ~74 Mbit/s | 51 % |

That case has not been measured again. The CPU makes one copy per
subscribed client, so the cost grows with the number of clients: several
4K streams to several clients can still overload it. The fix needs the
firmware lanes to replicate a group to several radios (a PPE rule can
queue a frame to only one lane). Deferred.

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

## IPv6 with extension headers

IPv6 packets that carry extension headers stay on the host path. Plain IPv6
is offloaded like IPv4, routed and bridged.

## How many Wi-Fi clients are offloaded

About 40 bridged Wi-Fi clients are offloaded (measured on release 4).
More clients work; their traffic runs on the CPU.

## Jumbo frames and Wi-Fi

The wired ports and the LAN bridge can run at MTU 9000 with the offload
armed. The Wi-Fi interfaces stay at MTU 1500. A packet larger than the
Wi-Fi MTU is never offloaded to Wi-Fi (the steering rule checks the length
and the firmware drops a frame that arrives split); it goes to the host,
which handles it as Linux does: a bridged frame that is too big is
dropped, a routed packet is fragmented or answered with ICMP "too big".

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
radio back to the native ath11k datapath, ath11k restarts the radio, and the
offload re-arms by itself once the radio is back. Wi-Fi clients of the
crashed radio are disconnected and reconnect: they are back in 6 to 16 s,
depending on how fast the client reconnects (an OpenWrt station took 6 s,
a PC client 16 s). Throughput comes back: two crashes in a row gave 1.59 Gbit/s
downlink before, then 1.59 and 1.54 after.

The disconnect is on purpose. After a firmware restart, mac80211 restores
each station with its keys, but the firmware restarts its transmit packet
numbers from zero and has lost its block-ack sessions, so clients would
drop the downlink as replays. ath11k now reports every station of the
restarted radio as lost, as a firmware kick-out would, so hostapd
disconnects them and they reconnect with fresh keys. This needs hostapd's
`disassoc_low_ack` (on by default).

The forced-crash tests were on the IPQ8074 radios (2.4/5 GHz).

Fixed, both found with simulated crashes under load: (1) a
radio crash no longer leaves the router deaf on its wired ports -- the dead
radio's lane kept the EDMA's one RX engine waiting on its empty fill ring;
such a lane now drains and drops (MBF_LANE_GONE); (2) an IPQ8074 radio crash
no longer panics the box -- the teardown wrote ring registers of the
powered-down WCSS (SError); ath11k's offload glue now leaves the registers of
a device it is recovering alone.

A crash in the few seconds between arming and the hand-over to the
firmware makes the arm fail; `/etc/init.d/nss-offload restart` arms again.

## 4-stream 5 GHz clients can stay at 80 MHz

A 4-stream 5 GHz client, such as a second CR1000A as a WDS station, can
drop to 80 MHz and about 1 Gbit/s after some hours: the radio firmware's
rate control stops trying 160 MHz. Not seen with 2-stream clients.

    iw dev phy0-ap0 set bitrates

(your 5 GHz AP interface, see `iw dev`) brings 160 MHz back without
disconnecting anyone (1.18 -> 1.45 Gbit/s in a 24 h soak).

This is the radio firmware, not the offload, and the offload will not work
around it: use the command above when it happens.
