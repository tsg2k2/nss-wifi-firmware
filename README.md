# nss-wifi-firmware

Firmware for the network subsystem (NSS) cores of the Qualcomm IPQ807x SoCs that offloads the
ath11k Wi-Fi datapath. It reaps the ath11k REO and refill rings, recycles their buffers and
injects the downlink, so Wi-Fi traffic to and from the Ethernet side no longer passes through
the host CPU. It is written from scratch for the Ubicom32 cores and contains no Qualcomm
firmware code.

The firmware is one half of the offload. The other half lives in the OpenWrt tree that builds it:
the `kmod-nss-wifi` host driver, the ath11k offload provider patches, the `qcom_nss_rproc`
remoteproc driver that loads the image, and the host/firmware contract headers
(`include/linux/soc/qcom/nss_abi*.h`). The `nss-wifi-firmware` OpenWrt package builds this
repository against those headers.

## Layout

- `src/`: the firmware (C and Ubicom32 assembly). `src/ath11k_lift/frozen/` holds copies of the
  ath11k definitions the firmware shares with the host driver; the build checks them against
  the ath11k tree it is given.
- `build/gen.sh`: builds one image from a variant file and runs the lints and host tests.
- `variants/wifi.def`: the production image (4 worker lanes).
- `build/release.sha256`: the certified hash of the production image.
- `docs/`: ring ownership, porting to another board, known limitations, a design note on the
  worker stacks.

## Building

The usual way to build it is from the CR1000A OpenWrt tree (see its `README-CR1000A.md`): the
`nss-wifi-firmware` package fetches this repository, builds it and checks the certified hash.

To build it on its own, the build needs the Ubicom32 cross toolchain and that OpenWrt tree,
prepared for the contract headers and ath11k:

```
make package/devel/ubi32-gcc/host/compile    # ubi32-binutils + ubi32-gcc
make package/kernel/mac80211/prepare         # unpacked ath11k sources
```

then, from this repository:

```
UBI32_TOOLCHAIN=<openwrt>/staging_dir/hostpkg/ubi32 \
A11K_TREE=<openwrt>/build_dir/target-*/linux-*/mac80211-regular/backports-*/drivers/net/wireless/ath/ath11k \
A11K_REQUIRE=1 \
NSS_LOADER_SRC=<openwrt>/package/kernel/nss-wifi/src \
NSS_ABI_H=<openwrt>/target/linux/qualcommax/files/include/linux/soc/qcom/nss_abi.h \
sh build/gen.sh variants/wifi.def out/nss-wifi.elf
cd out && sha256sum -c ../build/release.sha256
```

The output is an ELF image with a remoteproc resource table. A build from the same source,
contract headers and toolchain reproduces the certified hash; a mismatch means one of them
differs from what was tested.

## License

GPL-2.0-only, see `LICENSE`. That covers the firmware and the host/firmware contract headers it
builds against. The files under `src/ath11k_lift/frozen/` and the ath11k and qca-nss-dp
definitions copied into `src/` keep their original BSD-3-Clause-Clear and ISC notices; the CoDel
code in `src/lane_dl.c` keeps its BSD-3-Clause notice.
