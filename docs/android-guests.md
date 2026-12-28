# Android guests on the medium

What it takes to give students an Android VM they can use like a phone,
whose Wi-Fi is the `vwifi-medium`, without installing any driver in the
guest. Findings as of 28 December 2026.

## Summary

- **It is feasible, with no driver to install and no change to the hub.**
  Google's stock Android virtual-device images already ship
  `mac80211_hwsim`, a Wi-Fi driver that passes raw 802.11 frames to the
  host. Those map almost directly onto the medium protocol.
- **It was tested at the kernel level.** The kernel and Wi-Fi modules from
  Google's Android 16 image scanned the medium, joined open and WPA2
  networks, got a DHCP lease and pinged, through a throwaway QEMU device.
  A full Android boot has not been tried.
- **The phone UI comes from Cuttlefish**, Google's virtual Android device,
  which streams its screen to a web browser.
- **Recommended build:** a host daemon that connects Cuttlefish's existing
  external-radio socket to the medium. No custom QEMU is needed.
- **Memory:** plan on 2-4 GB per phone plus host overhead. Memory
  deduplication (KSM) does not work with Cuttlefish.
- **Decide after a pilot.** One phone, then five, on a KVM host. That
  settles the two biggest unknowns: how the phone feels to use, and the
  real cost per student.

Each claim below is marked where it matters: **tested** (run here),
**source** (read in the code or vendor docs), or **estimate**.

## The target

```
 student's browser
      |  WebRTC (screen, touch, audio, sensors)
 login layer (ours)             one student -> one phone
      |
 Cuttlefish VM                  Android; stock mac80211_hwsim driver
      |  virtio device 29, over a vhost-user socket
 hwsim daemon (to build)        netlink messages <-> medium v2 frames
      |  unix socket
 vwifi-medium                   APs, other VMs, pseudohosts, real radios
```

## Which driver

All of these are about stock Google virtual-device images.

| Option | Driver in the image? | Result | Extra files in the guest |
|---|---|---|---|
| **`mac80211_hwsim`** over virtio | yes | **Tested:** scan, open, WPA2, DHCP, ping | none |
| **`vwifi-mt76`** (exists in this repo) | yes, `mt76x2u` | **Tested:** the same, once firmware is added | `mt7662.bin`, `mt7662_rom_patch.bin` |
| `vwifi-ath9k` (exists in this repo) | no | Not tested. Android's common kernel config turns Atheros Wi-Fi off (source) | a kernel module |
| `vwifi-virt` (exists in this repo) | no | Not tested | our own driver |

`vwifi-mt76` is a real fallback. It works today, but the image lacks the
firmware, so the driver's probe fails and there is no `wlan0`. Fixing that
means rebuilding or modifying the vendor partition. The firmware is not
executed by our device; the driver just insists on loading it.

`mac80211_hwsim` needs nothing added, and it is the path Google's own
virtual devices use, so their boot scripts already create the radio.

## What was tested

Android 16 (API 36) `google_apis` x86_64 image, revision 7: kernel
`6.6.66-android15-8`, with that image's own modules. QEMU 11.2.0, software
emulation (no KVM). One hub and two `pseudoap` access points: open on
channel 6, WPA2 on channel 11.

The userspace was a small Linux initramfs with `iw` and `wpa_supplicant`,
**not Android's**. The tests therefore cover the kernel, the driver, the
device and the medium, but not the Android framework or Settings app.

| Case | Active scan | Passive scan | Join, DHCP, 10 pings: open | WPA2-PSK (CCMP) |
|---|---|---|---|---|
| hwsim | both APs | both APs | 0% loss, 3.9 ms average | 0% loss, 3.9 ms average |
| hwsim, no channel-0 announcement | both APs | **one AP missed** | not run | not run |
| mt76 with firmware | both APs | both APs | 0% loss, 5.7 ms average | 0% loss, 3.6 ms average |
| mt76 as shipped | no `wlan0` | - | - | - |

The latencies come from software emulation and say nothing about
performance on KVM.

## Building the hwsim bridge

### Daemon or QEMU device

| | vhost-user daemon (recommended) | Device inside QEMU |
|---|---|---|
| Cuttlefish on crosvm, its usual VM engine | Should work unmodified, through `--vhost_user_mac80211_hwsim=<socket>` (source, not run) | Cannot be used |
| Cuttlefish in QEMU mode | Launcher needs a patch: it attaches no hwsim device today | Launcher needs a patch, plus our QEMU |
| Fits `devices/` as it is today | New kind of component | Yes |
| Prototype exists | No | Yes, about 200 lines, not in this repo |

Cuttlefish's option exists so that an external `wmediumd` (Google's radio
simulator) can serve several VMs. The daemon would take its place. When it
is set, Cuttlefish does not start its own `wmediumd`; its documentation
also passes empty `--ap_kernel_image` and `--ap_rootfs_image` values so
that no OpenWRT access-point VM starts.

The Android Emulator is not a good target. It uses its own QEMU fork with
its own Wi-Fi device built in.

### The guest interface

Virtio device ID 29, no config space, two queues: 0 is guest to host, 1 is
host to guest. Each buffer holds one generic-netlink message: a 16-byte
`nlmsghdr`, a 4-byte `genlmsghdr`, then attributes. The `nlmsg_type` is
not used to dispatch. Definitions are in Linux's `mac80211_hwsim.h`.

| Direction | Message | Meaning |
|---|---|---|
| Guest to host | `HWSIM_CMD_FRAME` | A transmitted frame, with frequency, rates, flags and a cookie |
| Host to guest | `HWSIM_CMD_FRAME` | A received frame, with receiver radio address, rate index, signal and frequency |
| Host to guest | `HWSIM_CMD_TX_INFO_FRAME` | Transmit status for a cookie. **Always required**, or the guest's pending queue fills and frames are dropped |
| Guest to host | `HWSIM_CMD_ADD_MAC_ADDR`, `DEL_MAC_ADDR` | Extra receive addresses, such as a randomised scan address |

Mapping to `struct vwifi_frame_hdr`:

| Medium field | From the guest |
|---|---|
| `tx_mac` | the 802.11 transmitter address (addr2) |
| `channel_freq`, band flags | `HWSIM_ATTR_FREQ` |
| `rate_code` | `HWSIM_ATTR_TX_INFO` and `HWSIM_ATTR_TX_INFO_FLAGS` |
| `rssi` | becomes `HWSIM_ATTR_SIGNAL` on receive |
| payload | `HWSIM_ATTR_FRAME`, unchanged; neither side carries an FCS |

Encryption happens in the guest, so the bridge never handles keys and
captures on the medium look like real protected traffic.

### What a real implementation must handle

1. **Channel tracking.** The guest does not say when it retunes. The hub
   filters on the channel a peer last transmitted on, so a passive scan
   misses networks. After each transmission, send a channel announcement
   (a header with `frame_len` 0) with `channel_freq` 0. The hub then
   delivers every channel, and the guest discards what it is not tuned to,
   using the frequency attribute. **Tested.** Two costs: the guest receives
   more traffic on a busy medium, and the hub's per-channel air reports do
   not reach a peer on channel 0. A hello flag for "do not filter me" would
   be cleaner, but is optional.
2. **Transmit status.** The prototype reports every frame as delivered. A
   real version should ask for link reports (`abi/vwifi_link.h`), draw the
   retries itself and report the true outcome. Without that, rate control
   never learns that a link is poor.
3. **Rates.** On receive, the driver accepts only a legacy rate index, so
   the guest cannot see the HT/VHT rate of a received frame. Transmit rates
   do include HT/VHT and should be mapped fully; the prototype mapped only
   legacy ones.
4. **Large frames.** Guest receive buffers are about 3.7 KB with 4 KB
   pages. The medium allows 8 KB frames, so larger ones (big A-MSDUs) must
   be dropped and counted.
5. **Learning the radio's address.** Received frames must name the guest
   radio. The prototype learns it from the guest's first message, so a
   guest that has sent nothing hears nothing.
6. **MAC addresses.** Android builds them from an instance-based prefix
   (`02:pp:pp:00:nn:00`). Two hosts that both start at instance 1 collide
   on a bridged medium. Allocate instance numbers across all hosts.
7. **Untrusted input.** Students may have root in the guest. The daemon
   must validate every length and attribute, and should run unprivileged.

## The phone experience

- The screen is a normal Android phone screen in a browser, and students
  install nothing. The stream can also carry camera, microphone and sensor
  data (source).
- Networks on the medium should appear in Settings > Wi-Fi. Not yet tested.
- The public builds are plain open-source Android, **without Google Play**.
  Apps can be preinstalled as APKs, but those that need Google services may
  not work.

### Hosting it

- **Access control:** the built-in page lists every device on the host. A
  login layer has to map each student to one phone. Google's Cloud
  Orchestrator, a service for creating and removing instances, may be a
  starting point.
- **Ports:** TCP 8443, and TCP and UDP 15550-15599.
- **Traffic must stay on the medium:** Cuttlefish also attaches a
  mobile-data and an Ethernet interface. Unless they are disabled or
  isolated, a phone can reach the network without using the medium.
- **Root:** the usual `userdebug` builds let anyone with `adb` become root,
  and the browser page can offer ADB. Good for a security class; block it
  otherwise.
- **Resets:** each phone writes to its own disk overlay, which can be
  discarded to return it to a clean state.
- **Hosts:** x86_64 or ARM64 with KVM. In a cloud, that means nested
  virtualisation or bare metal. A GPU is optional.

## Sizing

Cuttlefish's own defaults (source):

| Build | RAM | Suitable? |
|---|---|---|
| Phone | 4 GB | Yes, the safe starting point |
| Go (low-memory Android) | 2 GB | Probably; try your apps on it |
| Slim | 2 GB | No, it is configured not to draw the screen |

Google's documentation has an example with 8 GB and 4 cores per phone.
That is an example, not a minimum.

| Phones at once | Go: guest RAM | Go: with 25% overhead | Phone: guest RAM | Phone: with 25% overhead |
|---|---|---|---|---|
| 10 | 20 GB | 25 GB | 40 GB | 50 GB |
| 20 | 40 GB | 50 GB | 80 GB | 100 GB |
| 40 | 80 GB | 100 GB | 160 GB | 200 GB |

The 25% is an **estimate** for display streaming and graphics on the host.
Add memory for the host itself. On these numbers, 20 phones at 4 GB fit on
one 128 GB server.

CPU may be the tighter limit. The default is 4 virtual CPUs per phone, but
they can share cores. Start testing at 2 virtual CPUs per phone and 2-3
virtual CPUs per physical core (**estimate**). Stagger boots, and expect
the CPU to do all the drawing if there is no GPU.

### Memory deduplication does not apply

KSM merges only private memory. Cuttlefish gives its guests shared memory
on both crosvm and QEMU, and the hwsim daemon needs it shared to read the
guest's queues. KSM could work only with plain QEMU, private memory and an
in-QEMU device, which means giving up Cuttlefish's launcher. It also costs
CPU and can leak information between VMs.

Do these instead, in this order:

1. Run on crosvm. Cuttlefish's QEMU mode reserves all guest memory at
   launch (`prealloc=on`); crosvm is expected to use it as the guest
   touches it.
2. Use the Go build if the apps run well on it.
3. Leave the memory balloon on, as it is by default.
4. Add compressed swap (zram or zswap) on the host as a safety margin.
5. Shut down idle phones; their disk overlays are kept.
6. Use this repo's `pseudohost` devices for background phones, printers and
   laptops. Only phones that students touch need to be VMs.

## Bluetooth and cellular

| Radio | What Cuttlefish provides | What it would take |
|---|---|---|
| Bluetooth | RootCanal, a host-side emulator. Instances can share it, it can link to remote RootCanals, and it can add simulated beacons and keyboards | Run it beside the medium first. Later, feed it positions and signal strength from the medium |
| Cellular | A modem simulator that answers modem commands: SIM, SMS, calls, network state | Enough for "the phone has service". It has **no radio layer**, so towers, handover or rogue base stations would be a separate, much larger project |

## Plan

| Phase | Work | Done when |
|---|---|---|
| 1. Pilot | Stock Cuttlefish on a KVM host with 32 GB or more: one phone, then five, with both the phone and Go builds | Memory (PSS), CPU and screen responsiveness are recorded, and the screen is good enough for students |
| 2. Bridge | The vhost-user daemon, with tests against the hub | A stock Cuttlefish phone joins a WPA2 network on the medium from Settings |
| 3. Fidelity | Link reports, full rate mapping, large frames, address allocation; WPA3 and hotspot tests | Moving a phone away in the hub's model degrades its link believably |
| 4. Classroom | Login layer, network isolation, resets, staggered starts | A class-sized group runs a full session |
| 5. Bluetooth | Shared RootCanal, then a link to the medium's positions | Phones discover each other and simulated devices |
| 6. Cellular | Scenarios with the modem simulator | Agreed separately |

Phase 1 needs none of our code, so it can start straight away. If the
screen is not good enough, stop there.

## Not yet verified

- A full Android boot, and joining from the Settings app
- Cuttlefish connecting to anything but its own `wmediumd`
- Anything on KVM or ARM64
- WPA3, hotspot mode, Wi-Fi Direct and roaming
- Throughput, and many phones on one medium
- Actual memory and CPU per phone
- How to disable the mobile-data and Ethernet interfaces cleanly

## Open questions

1. Where will this be hosted: own servers or a cloud provider?
2. What is the largest class, and how many phones run at once?
3. Do the planned exercises need Google Play or Google services?
4. Should students have root?
5. Must one medium span several hosts?

## Sources

- Cuttlefish docs: [Wi-Fi](https://source.android.com/docs/devices/cuttlefish/wifi),
  [multiple devices](https://source.android.com/docs/devices/cuttlefish/connectivity),
  [browser streaming](https://source.android.com/docs/devices/cuttlefish/webrtc),
  [Bluetooth](https://source.android.com/docs/devices/cuttlefish/bluetooth),
  [disk overlays](https://source.android.com/docs/devices/cuttlefish/multi-tenancy),
  [on-premises servers](https://source.android.com/docs/devices/cuttlefish/on-premises),
  [graphics](https://source.android.com/docs/devices/cuttlefish/gpu)
- Cuttlefish source: [launch options](https://android.googlesource.com/device/google/cuttlefish/+/refs/heads/main/host/commands/assemble_cvd/flags.cc),
  [crosvm launcher](https://android.googlesource.com/device/google/cuttlefish/+/refs/heads/main/host/libs/vm_manager/crosvm_manager.cpp),
  [QEMU launcher](https://android.googlesource.com/device/google/cuttlefish/+/refs/heads/main/host/libs/vm_manager/qemu_manager.cpp),
  [phone](https://android.googlesource.com/device/google/cuttlefish/+/refs/heads/main/shared/phone/config_phone.json),
  [Go](https://android.googlesource.com/device/google/cuttlefish/+/refs/heads/main/shared/go/config_go.json) and
  [Slim](https://android.googlesource.com/device/google/cuttlefish/+/refs/heads/main/shared/slim/device_vendor.mk) builds,
  [modem simulator](https://google.github.io/android-cuttlefish/cvd/classcuttlefish_1_1ModemSimulator.html)
- Android kernel: [virtual-device modules](https://android.googlesource.com/kernel/common-modules/virtual-device/+/refs/heads/android15-6.6/),
  [common x86 config](https://android.googlesource.com/kernel/common/+/refs/heads/android15-6.6/arch/x86/configs/gki_defconfig)
- Linux 6.6: [`mac80211_hwsim.c`](https://github.com/torvalds/linux/blob/v6.6/drivers/net/wireless/virtual/mac80211_hwsim.c),
  [`mac80211_hwsim.h`](https://github.com/torvalds/linux/blob/v6.6/drivers/net/wireless/virtual/mac80211_hwsim.h),
  [KSM](https://github.com/torvalds/linux/blob/v6.6/Documentation/admin-guide/mm/ksm.rst)
- crosvm: [guest memory](https://android.googlesource.com/platform/external/crosvm/+/refs/heads/main/vm_memory/src/guest_memory.rs)
- In this repo: [medium protocol](../abi/vwifi.h), [link reports](../abi/vwifi_link.h),
  [hub](../medium/README.md), [`vwifi-mt76`](../devices/mt76/README.md),
  [pseudohosts](../pseudohost/README.md)
