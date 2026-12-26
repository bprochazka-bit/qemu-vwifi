# connect — join a machine to a remote medium over TCP

`vwifi-connect` lets a machine that is **not** running the medium become a
peer on one that is, over TCP. It brings up a local emulated Wi-Fi
interface backed by that remote medium, so the machine can scan, sniff,
associate and run `hostapd` / `wpa_supplicant` against the virtual air as
if it had a real radio on it.

Where the host tools (`vwifi-ctl` + `vwifi-host-relay`) attach the machine
*running* the hub to its own Unix socket, `vwifi-connect` is the client for
a *remote* machine: one TCP connection to the hub's listen port, and one
command to set the whole thing up and tear it down.

```
   this machine                                  medium host
 ┌───────────────────────────────┐            ┌──────────────┐
 │ wlanX (mac80211)               │            │              │
 │   │  vwifi_host.ko             │            │ vwifi-medium │
 │   │  /dev/<radio>              │            │   -t <port>  │
 │   └── vwifi-connect  ──────────┼──TCP──────▶│              │
 │        (create radio,          │  frames +  │              │
 │         hello FLAG_NODE,        │   hello    │              │
 │         pump frames)           │            │              │
 └───────────────────────────────┘            └──────────────┘
```

## Layout

| Path | What it is |
|---|---|
| `linux/vwifi_connect.c` | The Linux client. Builds to `vwifi-connect`. |
| `windows/` | The Windows client: design + a blind first cut (driver + service). See [`windows/README.md`](windows/README.md). |

## Prerequisites (Linux)

- `vwifi_host.ko` built and loadable on this machine (see
  [`../host/README.md`](../host/README.md)). The client talks to it through
  `/dev/vwifi-ctl`.
- A reachable `vwifi-medium` started with a TCP listener:
  `vwifi-medium /tmp/vwifi.sock -t 5000`.
- `iw` and `iproute2` if you use `--monitor` (optional convenience).

## Build

```bash
make connect          # just this, from the repository root
make userspace        # or everything
```

## Use

```bash
# Join the medium at 192.168.1.50:5000, interface named vwm0:
sudo ./build/vwifi-connect --server 192.168.1.50:5000 --ifname vwm0

# Sniff the whole medium (monitor mode) from this machine:
sudo ./build/vwifi-connect --server 192.168.1.50:5000 --ifname vwm0 --monitor
sudo tcpdump -i vwm0 -e -n

# Scan / associate with the ordinary tools, against the created interface:
sudo iw dev vwm0 scan
sudo wpa_supplicant -i vwm0 -c /etc/wpa_supplicant.conf
```

It stays in the foreground; Ctrl-C (or SIGTERM) brings the interface down
and destroys the radio. If the TCP link drops it reconnects automatically
(use `--once` to exit on the first disconnect instead).

### Options

| Option | Meaning |
|---|---|
| `--server HOST:PORT` | Remote `vwifi-medium` TCP endpoint (its `-t` port). **Required.** IPv6 literals as `[::1]:5000`. |
| `--ifname NAME` | Netdev name to use, brought up (default `vwm0`). |
| `--dev NAME` | Data-chardev basename `/dev/NAME` (default `vc-<ifname>`). |
| `--mac AA:BB:…` | Radio MAC (default: the module derives a stable one from the name). Must be unique on the medium. On Windows the default is made up once per installation, and an address given here is kept from then on; setting a new one restarts the adapter. |
| `--node-id ID` | Identity on the medium (default `<ifname>@<hostname>`, capped at 31 chars). |
| `--monitor` | Put the interface in monitor mode after bring-up (needs `iw`). |
| `--load` | `modprobe vwifi_host` first if `/dev/vwifi-ctl` is absent. |
| `--keep` | Leave the radio in place on exit (do not destroy it). |
| `--once` | Exit on the first disconnect instead of reconnecting. |

## How it differs from the host relay — and the one protocol addition

The data path is the same length-prefixed byte pump as
`vwifi-host-relay`; only the transport (TCP) and the lifecycle around it
differ. The subtlety is **peer classification**.

The hub treats every peer arriving over TCP as an *inter-hub bridge trunk*:
a multi-channel link that it never channel-filters, because the downstream
hub does its own per-receiver filtering. That is exactly wrong for a single
emulated card — a radio only hears its own channel. So `vwifi-connect`
sends, in its registration hello, the `VWIFI_HELLO_FLAG_NODE` flag
(`abi/vwifi.h`), which tells the hub "I am one radio, not a trunk." The hub
then treats the connection as an ordinary node: channel-filtered,
physics-modelled and MAC-bound, like a local Unix-socket peer. TCP peers
that do **not** set the flag (real inter-hub bridges) are unaffected.

The kernel module itself emits no hello, so the client sends it — the same
pattern the phys bridge uses for its `FLAG_PHYSICAL` registration.

## Windows

The Windows client exposes a local card through a software WDI miniport
and speaks the same TCP + hello protocol to the medium. Its design and a
blind first cut (the driver skeleton + the userspace service, which
reuses the portable `vwifi-virt` device core) live in
[`windows/`](windows/). It is not yet buildable end to end — no Windows
toolchain here — so start with [`windows/README.md`](windows/README.md),
which lays out the architecture, what is reused vs new, the gating
dependencies, and the first experiment to run on a real WDK.
