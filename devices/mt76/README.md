# vwifi-mt76: emulated MediaTek MT7612U on the vwifi medium

A QEMU USB device that looks like a real MT7612U (USB `0e8d:7612`) to the
guest, so the **stock** drivers bind to it: Linux `mt76x2u` today, and
MediaTek's Windows driver (`netr28ux.sys` 5.01.38, from the Microsoft
Update Catalog). Frames go to and from a `vwifi-medium`
hub, as with `vwifi-ath9k`.

```
-chardev socket,id=wm,path=/run/vwifi/<medium>.sock
-device qemu-xhci,id=xhci
-device vwifi-mt76,id=wifi0,bus=xhci.0,chardev=wm,node_id=<name>[,macaddr=00:0c:43:..][,trace=on][,retries=off]
```

`retries` (default on): the device asks the hub for link reports and draws
each unicast frame's attempts the way the MAC makes them. It starts at the
TXWI rate, falls back one rate step per retry and stops at the retry limit
the driver set in `TX_RTY_CFG`. The status FIFO then reports the final rate,
the retry count and success or failure, and a failed frame isn't sent.
A-MPDU subframes go the same way. The QOM properties `stat-tx-modelled`,
`stat-tx-retries` and `stat-tx-failed` count them. See "Retries" in
[`medium/README.md`](../../medium/README.md#retries).

`airtime` (default on): every transmission books the radio for as long as it
would take on air: a channel access (AIFS plus the mean best-effort backoff),
the PPDU at its rate, SIFS and the ACK or BlockAck, again for each retry; an
A-MPDU pays the access and the BlockAck once. The driver may run 4 ms ahead of
that; past it the data endpoints NAK, as a real card's TX FIFO fills, and wake
when the backlog is down to 2 ms. So throughput follows the rate: two Linux
guests at 2x2 MCS 15 (144 Mbit/s) move 116 / 115 Mbit/s, and a client forced to
MCS 3 (26 Mbit/s) sends 23.9 (`airtime=off`: 497 / 287 and 456). Radios on one
channel share it: the device asks the hub for air reports (see "Shared airtime" in
[`medium/README.md`](../../medium/README.md#shared-airtime)) and never books the air
earlier than the channel's clock. Two links on one channel at once: 51.6 + 51.5
Mbit/s; on channels 1 and 6: 109 + 109; one alone: ~106 (it now also waits for the
client's TCP ACKs). `stat-air-reports` counts the reports used.
`stat-air-ns` is the airtime booked, `stat-air-waits` the times the driver was
held back.

Under libvirt, give the `-device` as JSON in `<qemu:commandline>`, like `usb-vbt`. Nyxus does
this when the radio model is `vwifi-mt76`. The VM needs a USB controller.

The guest needs `mt7662u.bin` and `mt7662u_rom_patch.bin` (Debian package
`firmware-misc-nonfree`). The driver loads them, but the device doesn't run
them.

## Status

| Milestone | State |
|---|---|
| 1. Enumeration, registers, EEPROM, ROM patch and firmware handshake: `mt76x2u` probes | done |
| 2. Data path to the hub: scan, open join, DHCP, ping, HTTP; monitor mode and injection | done |
| 3a. Hardware CCMP: WCID and shared-key tables, PN from WCID_IV or TXWI | done (WPA2-PSK tested) |
| 3b. AP mode: beacons from 0xc000 at TBTT, group frames through the beacon engine | done (hostapd WPA2, Windows client) |
| 3c. A-MPDU / block ack | done: Block Ack sessions form (ADDBA/BAR from mac80211 and the Windows driver); aggregates are gathered like the MAC does and marked on the medium; the recipient answers with BlockAck frames; RX reports A-MPDU subframes; rate control reaches MCS 15. Retries are modelled against the hub's link reports (`retries`, above) |
| 4. Windows vendor driver | done: binds, scans, open and WPA2 joins, DHCP, ping, HTTP |
| 5. Nyxus NIC model option | done: Nyxus f357ead offers `vwifi-mt76` as a Wi-Fi model (JSON on usb.0, chardev to the medium) |

Tested with Debian 13 (kernel 6.12) against `vwifi-pseudoap`:
- Open network: join in about 1 s, 20/20 pings, HTTP 200.
- WPA2-PSK CCMP/CCMP: 50/50 pings at 0.9 ms. Device counters: 78 frames encrypted, 80 decrypted, 0 MIC failures.
- Monitor mode: about 10 beacons/s heard. Injection: 100/100 injected frames reached the medium.

AP mode: hostapd (WPA2-PSK, channel 1) on the Debian guest's emulated card. The Windows guest,
also on an emulated card, joins it with CCMP, 20/20 pings. Beacons go out at the configured
interval (about 10/s at 100 TU).

Tested with Windows 10 22H2 and MediaTek 5.01.38 (install the driver with `pnputil /add-driver netr28ux.inf`):
- The driver binds ("802.11ac Wireless LAN Card", no problem code) and scans both test APs.
- Open: DHCP, 20/20 pings, HTTP 200.
- WPA2-PSK CCMP: DHCP, ping at 0.7 ms, HTTP 200. Hardware CCMP: 146 frames encrypted, 133 decrypted.
- 2-minute soak: link up throughout, 115/120 pings. The 5 losses fall in Windows' background
  scan, when the radio is off-channel; the test pseudo-AP probably doesn't buffer frames for
  power-saving stations.

Load test (`test/soaksetup.sh` + `test/soak.sh`): hostapd AP on one Debian guest, a
wpa_supplicant client on a second, the Windows client on a third, all WPA2 on one hub. Every
minute a 15 s iperf3 burst between the Linux guests, alternating direction, with pings running
throughout. Bursts run at 75-115 Mbit/s with no stalls. See the soak results below for the
full 30-minute run.

A-MPDU on the medium (2026-12-21), Linux guests on one hub:
- mt76 to mt76: 142-178 Mbit/s up, 142-150 down (the previous build: 130-176 and 135-139).
  About 9 subframes per aggregate under iperf3, one BlockAck per aggregate.
- mt76 AP with a vwifi-ath9k station (MCS 7): 126-165 Mbit/s up, 91-96 down, BlockAcks
  both ways. vwifi-ath9k on both ends: 105-142 up, 113-123 down, the same as before.
- Windows client: aggregates and BlockAcks both ways, HTTP download 52 Mbit/s as before.
- 15-minute three-guest soak: 0 ping losses (1 Windows timeout in 900), 0 MIC failures,
  7 receive-queue drops (about 1,000 before), uplink bursts 120-138 Mbit/s. Downlink
  bursts ran at 75-82 Mbit/s. That is not a regression: with the Windows client
  associated, even idle, downlink to the Linux client is about 85 Mbit/s on the previous
  build too (it is about 145 without it). Not yet explained.

## How it works

- **Descriptors** match the real card: one vendor interface, and endpoints in
  the real order. `mt76u` assigns endpoints by position.
- **Registers** start from a real card's power-on values: `src/vwifi_mt76_seed.h`.
  - That file is generated by `tools/mkseed.py` from a decoded usbmon trace of a
    cold bind (`tools/mt76trace.py`) and the card's EEPROM dump.
  - The seed leaves out counters and FIFOs, which the model implements:
    CH_IDLE/CH_BUSY, MIB, and the TX status FIFO.
- **Firmware**: ROM patch and firmware chunks on EP 0x08 are swallowed.
  - The FCE reports each chunk done in CFG 0x234 bits 31:30, which the Windows driver waits for.
  - `DEV_MODE 0x12` sets `MCU_COM_REG0` bit 0.
  - The class-type DEV_MODE sets `MCU_CLOCK_CTL` bit 0 ("patch applied").
- **MCU commands** with a sequence number are acknowledged the way the firmware does
  (`0x4a000000 | seq<<16 | len` framing).
  - Answers go on the RX endpoint 0x84 until `FUN_SET Q_SELECT=1` moves them to 0x85.
    Linux sends that first; Windows never does and reads its answers among the RX frames.
  - The leading word's low 16 bits are the DMA length, so an answer parses like a frame.
  - `DEV_MODE 0x12` also sets CFG 0x230 bit 0, the CFG view of "firmware running".
  - SWITCH_CHANNEL tunes the radio and announces the channel to the hub.
  - RANDOM_WRITE, BURST_WRITE and READ_MODIFY_WRITE update the registers.
  - RANDOM_READ answers.
- **EEPROM**: Linux reads it with `READ_EEPROM`. Windows uses the eFuse block: a write to
  EFUSE_CTRL 0x24 with KICK loads 16 bytes at AIN (bits 25:16) into 0x28-0x34
  (little-endian), clears KICK and sets AOUT to the real card's block number.
- **TX**: TXINFO + TXWI are parsed and the driver's 2-byte header pad is removed.
  - A bulk transfer may hold several frames back to back (TXINFO length rounded up to 4,
    a zero TXINFO ends the run). Linux sends one per transfer; the Windows driver packs its
    TCP ACKs, up to 32 per transfer. `stat-tx-packed` counts the frames after the first.
    Before this was read, Windows sent only the first of each run while the rest still used
    sequence numbers, and the AP's reorder buffer waited 100 ms on every hole.
  - The hardware null frame: the Windows driver writes a TXWI and a null-data frame into SRAM at
    0xb780 and sets bit 1 of PBF_CTRL (0x0410); the device sends it (`stat-tx-hw-null`). That is
    how Windows says PM=1 before a background scan and PM=0 after, so the AP holds its frames
    instead of sending them to a card that is on another channel. Linux never uses it.
  - EP 0x08 carries frames too (Windows sends probe requests there); TXINFO DPORT 0 marks them.
  - CCMP is applied when the WCID has a CCMP key. The AES-CCM transform is the one
    vwifi-ath9k uses (see "Speed" in its README): GnuTLS on AES-NI when QEMU has
    GnuTLS; `stat-ccmp-accel` / `stat-ccmp-soft` count frames each way.
  - The TXWI rate maps to the hub's rate code.
  - A TX status entry is pushed when the frame carried a packet id.
- **RX**: frames from the hub are filtered the way `MT_RX_FILTR_CFG`, the own
  address (including the MBSS mask) and the APC BSSID table say.
  - Data frames are decrypted with the WCID or shared key.
  - The CCMP header is kept and PN_LEN is reported; the driver strips it.
  - The frame is then wrapped as DMA header + RXWI + frame + FCE trailer.
  - `stat-rxq-*` show how long frames waited for the driver to read them (total, count,
    max, and a <1/<10/<50/<200/≥200 ms histogram) and the deepest the queue got.
- **Beacon engine**: a virtual-clock timer fires at each TBTT (BEACON_TIME_CFG interval in
  1/16 TU, TIMER_EN and TBTT_EN).
  - With BEACON_TX set, it sends each slot that BCN_BYPASS_MASK leaves live (slot i ↔ bit 7−i).
    A slot sits at 0xc000 + 64 × BCN_OFFSET byte i and holds TXWI + frame.
  - TBTT_TIMER (0x1124) gives the time to the next TBTT, in 32 µs units, for the driver's
    pre-TBTT refill. TSF_TIMER_DW0/1 is the virtual clock in µs.
  - Following the TXWI, frames get a hardware sequence number (ACK_CTL NSEQ) and the TSF
    in their timestamp (FLAGS TS).
- **RX filter**: every RX_FILTR_CFG bit is a *drop* bit. With PROMISC set (normal
  operation) unicast frames not addressed to the card are dropped before decryption;
  mt76 clears it for monitor mode.
- **TX status FIFO**: mt76x02 gives each frame a packet id, and the device queues a status
  for each.
  - Most ids are rate-only (bit 7 set). For a few (2-127, e.g. rate-control probes) the
    driver holds the skb until their status.
  - The driver drains the FIFO over USB much more slowly than frames go out, so statuses
    must be dropped.
  - A dropped status for a held skb is costly. mt76 never returns that frame's AQL
    airtime, and once about 12 ms has leaked, mac80211 stops the station's queue for
    good (it showed up as transfers stalling after a few seconds at full rate).
  - So rate-only statuses are dropped once 64 are queued, while held-skb statuses are
    always kept.
  - The driver reads FIFO_EXT (packet id) and then FIFO (status, which pops) in two USB
    transfers, and the model keeps the two reads paired. It never overwrites the head.
  - It also handles an EXT read that finds the FIFO empty: the next FIFO read says empty
    too. Otherwise a status pushed in between would be popped with packet id 0, which the
    driver discards as "no ack", and the held skb would never be released.
    mt76x2u's status timeout does not rescue such skbs.
  - The Windows driver doesn't read the FIFO.
- **A-MPDU**:
  - Block Ack sessions are negotiated by the drivers over the medium (ADDBA request and
    response, then a BAR), with no device involvement. Both Linux and the Windows driver set
    them up right after association.
  - While a session is up, the driver marks each frame for aggregation (TXWI flag bit 4).
  - Gathering: the driver hands over one frame per USB transfer, so the device builds the
    aggregate the way the MAC does, from what is queued when the medium is free. Frames for
    one receiver, TID and rate gather until the BA window (TXWI ack_ctl bits 7:2, plus 1;
    rate probes have 0 and go alone) or 64 KB is full, or until the radio is free: it
    counts as busy for the previous aggregate's airtime (PHY rate, preamble and BlockAck),
    and with an idle radio the aggregate goes out once the current burst of USB transfers
    is handled. Aggregates grow with load: about 9 frames under iperf3, 1-2 for pings.
  - On the medium (abi/vwifi.h), each subframe is its own message, marked
    `VWIFI_FRAME_F_AMPDU` with the aggregate's reference number, and the last one
    `VWIFI_FRAME_F_AMPDU_LAST`. Captures (`vwifi_dump.py`) show them as A-MPDUs.
  - TX statuses carry the FIFO's aggregate bit (bit 6) with every subframe acked: the
    device reports the delivery itself, as vwifi-ath9k does.
  - The aggregate bit matters. mt76x02 marks an A-MPDU frame's status as an A-MPDU status
    only when the bit is set, and minstrel_ht discards anything else for aggregated frames,
    rate probes included. Without the bit, rate control stalled at MCS 8-10 (about 85
    Mbit/s). With it, rates reach MCS 15 (HT20, 2 streams) and throughput reaches 120-140
    Mbit/s.
  - On receive, a subframe gets RXINFO's A-MPDU bit (15), and only the last one the
    RSSI-valid bit (13), which is how the chip reports them and how mt76x02 counts
    aggregates (monitor radiotap shows the A-MPDU field). A QoS data frame from a peer
    with a receive BA session for its TID also gets RXINFO's BA bit (0), which puts it
    through mt76's reorder buffer. The RXWI TID field carries the frame's TID.
  - BlockAck responder: an aggregate addressed to the device (its address filter) from a
    peer whose WCID entry has the receive BA bit for the TID (bits 16-23 of the entry's
    second word; mt76x2u and the Windows driver both set them) is answered at its end
    with a compressed BlockAck on the medium, from a per-peer scoreboard; so is a BAR
    (`abi/vwifi_ba.h`, shared with vwifi-ath9k). The receiver's RX filter drops them, as
    on the chip (Linux sets RX_FILTR_CFG's BA drop bit); they are for captures and
    monitors.
- **Counters** can be read with `qom-get` (`stat-*` properties; `test/stats.py`).
  - `tx-unsent` counts frames the driver handed over but the device did not send.
  - `tx-ampdu` counts frames sent as A-MPDU subframes, `tx-ampdu-aggs` the aggregates;
    `rx-ampdu` counts subframes received; `ba-sent` and `bar-answered` count BlockAcks
    sent for aggregates and for BARs.
  - `txs-lost` counts dropped rate-only statuses. `txs-held-lost` counts dropped
    held-skb statuses and should stay 0. It counts only once the driver has read the FIFO,
    so a Windows guest's unread statuses don't show up as losses.
  - `rx-dropped` counts frames dropped because the guest wasn't reading fast enough
    (a 256-entry queue). It should stay 0: the device takes messages from the hub only while
    the queue has room, and keeps the rest in a 4 MiB backlog (`rx-backlog-max`, bytes).
    `rx-paused` counts the times that filled too and the device stopped reading the hub's
    socket; the hub then drops for this peer (`tx_drop` in its LIST_PEERS).

## Layout

- `src/`: the device, the seed header, meson.build and Kconfig.
- `scripts/integrate.sh`: copies everything into `hw/net/vwifi-mt76` of a QEMU tree,
  including `abi/vwifi.h` and the shared `vwifi_ath9k_crypto.h`.
- `tools/`:
  - `mt76trace.py`: decodes usbmon pcaps of a real card.
  - `mkseed.py`: builds the seed header from several traces (Linux first, then Windows).
  - `replaycheck.py`: replays a trace against a Python copy of the register model and lists
    every read the emulator would answer differently. This is how the Windows gaps were found.
- `test/`: the throwaway test harness used on Nyxus, all under `/tmp/mt7612u`.
  - `hub.sh`: hub plus an open pseudo-AP.
  - `vm.sh`: boots an overlay of a test guest with the build-tree QEMU.
  - `guestsetup.sh`: firmware and `iw`/`wpa_supplicant` into the guest.
  - `wpatest.sh`, `montest.py`, `qga.py` (guest agent exec, over a socket or
    `virsh:DOMAIN`), `stats.py`.
  - `soaksetup.sh up|down`: three guests on one hub (AP, Linux client, Windows client);
    `vm.sh` takes `VM=b` for the second Linux guest, `RADIO=ath9k` for a vwifi-ath9k
    instead and `QEMU=` for another binary. `soak.sh MINUTES` runs the load test.
  - Guest-side kprobe scripts, which is how the TX status leak was found:
    - `aql.sh on|report|off`: mac80211's AQL accounting.
    - `aqlhist.sh on|show|off`: the per-station airtime balance as an in-kernel ftrace
      histogram, cheap enough for long runs.
    - `skbtrace.sh on|report|off`: follows each TX skb from dequeue through packet id,
      USB completion and status lookups, and lists the ones never released.
  - Windows: `winvm.sh` boots an overlay of a Windows guest with the driver staged.
    Also `winps.py` (PowerShell through the agent), `winjoin.sh` (join, DHCP, ping, HTTP)
    and `winsoak.sh`.
  - Disk overlays go in `/var/tmp/mt7612u`, not `/tmp`: on Nyxus /tmp is a RAM tmpfs.

## Reference

- Protocol notes, register meanings and the real card's measurements are in
  `mt7612u-evaluation.md` in the exercise notes.
- The driver source used is Linux 6.12 `drivers/net/wireless/mediatek/mt76`
  (`mt76x02_*`, `mt76x2/usb*`).
