# Porting the NSS Wi-Fi offload to another IPQ807x board

The offload has no board code. A board is described by its device tree; the drivers, the
firmware and the boot scripts read everything they need from it. This page lists what a board
must provide.

## What the image needs

- The OpenWrt `qualcommax/ipq807x` target with:
  - the NSS core's remoteproc driver, `CONFIG_QCOM_NSS_RPROC` (built in on ipq807x);
  - `kmod-ath11k` built with `CONFIG_ATH11K_NSS_OFFLOAD` (the package option defaults to `y` on
    ipq807x);
  - `kmod-nss-wifi`, which pulls in `nss-wifi-firmware` (built from source by the
    `ubi32-binutils` / `ubi32-gcc` host packages);
  - the in-kernel PPE driver (`qca_ppe`), which steers downlink flows to the firmware's lanes and
    arms the uplink flows it injects;
  - `luci-app-nss` if the board should show the offload in LuCI.
- Hardware flow offloading on (LuCI: Network, Firewall, Routing/NAT offloading: Hardware). The
  offload rides the PPE flowtable and does not arm without it.

## The device tree

Include the SoC's NSS nodes and enable what the board uses:

```dts
#include "ipq8074-nss.dtsi"

&nss0 {
	status = "okay";
};
```

`ipq8074-nss.dtsi` carries both NSS cores (one remoteproc instance each), the 16 MB region at
0x40000000 they run from (the SoC's device tree reserves it on every board), their clock rates and
the image core 0 runs (`qcom/ipq8074/nss-wifi.elf`). The NPU rail stays at its boot level unless the board gives
the core an `npu-supply`. The Wi-Fi service runs on core 0; core 1 may stay disabled.

Then enable the Wi-Fi service, core 0's `wifi` child node (label `nss_wifi`), and list its lanes:
one per offloaded radio, numbered from 0. A lane is one firmware worker carrying one radio.

```dts
&nss_wifi {
	status = "okay";

	lane@0 {
		reg = <0>;
		qcom,radio = <&wifi 0>;		/* the SoC radio's pdev 0 */
	};

	lane@1 {
		reg = <1>;
		qcom,radio = <&wifi 1>;		/* the SoC radio's pdev 1 */
	};
};
```

`qcom,radio` is the radio's ath11k device node and its pdev index in that device. SoC radios:
`&wifi` with pdev 0 or 1. A PCIe radio: its node under the PCIe bridge, which needs a label (the
CR1000A's QCN9074 is `qcn9074: wifi@0,0`), and pdev 0.

That is all a board says. nss-wifi derives the rest:

| | |
|---|---|
| TCL ring | ath11k reserves a served device's last TCL data rings; the device's lanes take them in lane order. |
| frame pool | the most the lane holds: 1023 buffers in the region for a SoC radio, 2047 in DMA memory for a PCIe one (`lane_buffers_max`). |
| in-flight cap | about 5 ms of the radio's air: half the pool on a 5 or 6 GHz radio, 128 on a 2.4 GHz one. |
| spare pool | 2000 extra RX buffers for each 5 or 6 GHz radio's refill ring, given at the grant. |

The pool and the in-flight cap can be overridden per lane (`option buffers` / `option inflight`
in `/etc/config/nss`, or LuCI). The bindings are
`Documentation/devicetree/bindings/remoteproc/qcom,ipq8074-nss-rproc.yaml` and
`Documentation/devicetree/bindings/net/wireless/qcom,ipq8074-nss-wifi.yaml`.
ath11k reads the same nodes: a device that a lane names is the one whose rings the firmware
serves; any other radio stays on the normal ath11k datapath.

## The firmware image

One image, `qcom/ipq8074/nss-wifi.elf` in /lib/firmware, serves every board. It is built for the most worker lanes the NSS
core's fetchable TCM holds (three on the IPQ8074, one lane engine copy each); a board lists one
lane per radio, and a worker without a lane parks while the uplink spreads the REO rings over the
staged workers. Tested with three lanes (the CR1000A) and with two (its SoC radios only).

The image is an ELF file with a remoteproc resource table: its segments say where it loads, an
`NSS_RSC_INIT` entry lists the memory it reads before the host has written any (the remoteproc
driver writes it on every load), and an `NSS_RSC_SERVICE` entry says what it is. nss-wifi refuses
an image with fewer workers than the device tree has lanes, or built against another contract (ABI
stamp), before the core runs it. `option firmware` in `/etc/config/nss` overrides the image (the
boot arm writes it to the core's remoteproc `firmware` file).

## Lifecycle

nss-wifi boots its core when it loads (`rproc_boot`) and shuts it down when it unloads; the core
is `/sys/class/remoteproc/remoteprocN` (named after its device, `39000000.remoteproc`). A stop of the core under the service, from
its sysfs `state` or a recovery, turns the downlink steer off and hands the radios back to ath11k
first; the service then stays down (state `stopped`) until it is loaded again. A core the lane
watchdog finds dead is reported to remoteproc; it is recovered only while the lane watchdog's
fallback is on (LuCI, off by default), else it is left as `crashed` for a look.

## What is not covered yet

- IPQ6018 and other SoCs with one NSS core or different thread counts: the structure allows them,
  the firmware and the region layout do not support them yet.
- PCIe radios other than the QCN9074.
- A board whose bootloader does not leave the 0x40000000 region to the NSS.
- The RTL9303 cascade, MoCA and the other CR1000A specifics are in its own device tree and the
  generic switch code, not in the offload.
