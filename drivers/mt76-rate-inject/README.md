# mt76-rate-inject — MT7921U injects at the radiotap rate

Stock mt76 (checked on Debian 6.12.122) sends every frame injected on a
monitor interface at about 1 Mbps, whatever rate the radiotap header asks for.
This patch makes the connac2 TX path (MT7921U and its siblings) use that rate.
With it, an MT7921AU works as a fast inject radio for `vwifi-phys-bridge`
(`-M 4` → HT MCS 4 on air).

Details, the root cause and measurements are in
`docs/ar9271-phys-bridge-lab.md` §7.4.

## Files

| File | What it is |
|---|---|
| `0001-mt76-honour-injected-radiotap-rate.patch` | The patch against `drivers/net/wireless/mediatek/mt76` (`mt76.h`, `tx.c`, `mt76_connac_mac.c`) |
| `install.sh` | Cuts the mt76 tree from `/usr/src/linux-source-<series>.tar.xz`, applies the patch and installs it with DKMS. `install.sh remove` undoes it |
| `dkms.conf.in` | Template for the DKMS package. It builds only mt76, mt76-usb, mt76-connac-lib, mt792x-lib, mt792x-usb, mt7921-common and mt7921u |

## Use

```sh
sudo apt install linux-source-6.12           # must be the running kernel's version
sudo ./install.sh
sudo modprobe -r mt7921u mt792x_usb mt7921_common mt792x_lib mt76_connac_lib mt76_usb mt76
sudo modprobe mt7921u
cat /sys/module/mt76/taint                   # "OE": the patched build is loaded
```

The package is pinned to the kernel it was cut from
(`BUILD_EXCLUSIVE_KERNEL`). After a kernel upgrade, DKMS skips it and the
in-tree driver loads, which means 1 Mbps injection. Install the matching
`linux-source` and run `install.sh` again.

## Notes

- Only injected frames are affected: the driver checks a flag it records from
  mac80211's `IEEE80211_TX_CTRL_RATE_INJECT`. Normal client and AP traffic
  is unchanged.
- HT and legacy were verified over the air with a second radio as witness.
  VHT is implemented but untested.
- I found no upstream patch for this on linux-wireless or patchwork as of
  2026-12. The closest is a connac2 `spe_idx` fix for fixed-rate management
  frames (August 2026), which does not cover injection.
