# mt76x2u-inject: downlink Block Ack sessions for injected frames (MT7612U)

With this patch, an MT7612U in monitor mode can send injected frames as real
A-MPDUs inside a Block Ack session. It also reports a real TX status
(acked or not) for each of them. `vwifi-phys-bridge -U -a` uses this to
aggregate downlink traffic to physical stations, with the MT7612U as its only
card.

Stock mt76x02 can't do either for injected frames:

- Injected frames go out on the driver's global WCID (255). That WCID is not
  in the driver's table, so the frames never get a TX status. They are sent
  without the A-MPDU flag in the TXWI.
- `mt76_set_channel()` cancels the periodic MAC work, and the mt76x0/mt76x2
  `set_channel` callbacks never restart it. After the first channel change,
  stale TX statuses are no longer expired. A station's packet-id table
  (about 124 entries) then fills up for good, and every later frame to it
  gets no status. This affects stock drivers too.

## What the patch changes

- **Injection stations.** These are WCID table entries that the bridge
  manages through debugfs. An injected unicast frame whose RA matches one is
  sent on that WCID, which gives it a TX status.
- **A-MPDU for injected frames.** This applies to QoS data on a TID the
  station has a session for. The TXWI gets the A-MPDU flag, the BA window and
  the MPDU density (at least 4 µs). The MAC then builds A-MPDUs from
  consecutive frames.
- **MAC work restart.** `set_channel` restarts `mac_work` on mt76x2u,
  mt76x2e and mt76x0. This is a fix to the stock bug described above.
- **RX.** `mt76x02_rx_get_sta()` ignores WCIDs that have no mac80211 station,
  so an injection station is never treated as one.
- **Teardown.** Entries are flushed on `stop` and on USB disconnect.

### `inject_sta` debugfs file

Path: `/sys/kernel/debug/ieee80211/phyN/mt76/inject_sta` (USB devices only).

| Write | Effect |
|---|---|
| `add <mac> [<tids> [<ba_size> [<density>]]]` | Create or update an entry. `tids` is a hex bitmap of TIDs with a session (default 0). `ba_size` is the BA window minus 1 (default 63). `density` is the station's minimum MPDU start spacing code (default 6) |
| `del <mac>` | Stop using the entry. The slot is reused later |
| `flush` | Free every entry |

Reading the file lists each active entry as
`idx mac tids ba_size density pending N dma-done N [listed]`. The `pending`
counts are TX statuses still owed by the chip. They should drain to 0 within
a quarter second of traffic stopping.

## Files

| File | What it is |
|---|---|
| `0001-mt76x02-injection-stations-tx-status-and-a-mpdu.patch` | The patch against `drivers/net/wireless/mediatek/mt76`. It touches only the mt76x02, mt76x0 and mt76x2 parts |
| `install.sh` | Takes the mt76 tree from `/usr/src/linux-source-<series>.tar.xz`, applies the patches and installs them with DKMS. `install.sh remove` undoes this |
| `dkms.conf.in` | DKMS template. It builds only mt76x02-lib, mt76x02-usb, mt76x2-common, mt76x2u, mt76x2e, mt76x0-common, mt76x0u and mt76x0e. The shared mt76 core is not rebuilt |

## Use

```sh
sudo apt install linux-source-6.12           # must match the running kernel
sudo ./install.sh
sudo rmmod mt76x2u mt76x2_common mt76x02_usb mt76x02_lib && sudo modprobe mt76x2u
```

Reload with `rmmod`, not `modprobe -r`. `modprobe -r` would also try to
unload the shared `mt76`/`mt76-usb` core. Other mt76 cards, such as an MT7921
on the patched `mt76-rate-inject` core, keep running throughout.

The two packages coexist. This one builds against the stock mt76 headers.
The `mt76-rate-inject` core only adds a TX-callback flag bit and changes no
structure, so these modules load on either core. On Nyxus they run on the
patched core, next to the production MT7921.

The package is pinned to the kernel it was built from
(`BUILD_EXCLUSIVE_KERNEL`). After a kernel upgrade, install the matching
`linux-source` and run `install.sh` again. Until then, the bridge detects that
the `inject_sta` file is missing and falls back to sending without
aggregation.

## Measured (ath9k AP VM ↔ AR9271 station, HT20, through the bridge)

| Bridge | Up (Mbit/s) | Down (Mbit/s) |
|---|---|---|
| no `-a` | 12 | 15 |
| `-a`, no driver stations (`-g`) | 11 | 8–11 |
| `-a` with this driver | 21–29 | 23–33 |

A witness capture showed the station answering the downlink with BlockAcks,
mostly 64 of 64 bits set.
