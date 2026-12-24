# vwifi-connect for Windows — design, and a blind first cut

The Windows counterpart of the Linux [`connect/linux`](../linux/) client:
a bare Windows machine joins a remote `vwifi-medium` over TCP and gets a
real, Windows-visible Wi-Fi adapter on it — scan in the network list,
`netsh wlan` connect, monitor-mode capture.

> **Read this before trusting any code here.** None of the Windows code
> in this tree has been compiled or run — this project has no Windows
> toolchain in CI. What follows is a design that reuses as much proven
> code as possible, plus a first cut of the new pieces written to the
> documented contracts. It is a head start for someone at a WDK, not a
> shippable driver. Each file says so at its top. The honest status,
> matching the [macOS note](../../drivers/vwifi/macos/README.md)'s spirit:
> the feasibility question is real, so the design leads and the code
> follows it rather than the other way round.

## Why the existing driver is not enough on its own

`drivers/vwifi/windows` already has a WDI miniport, `vwifi.sys`. But it
binds the **QEMU `vwifi-virt` PCI device** and pulls frames over
BAR0/MSI-X/DMA. It is the driver for a Windows VM *inside* QEMU. A bare
Windows host reaching a *remote* medium has no such device.

The Linux client solved the same gap with a software radio
(`vwifi_host.ko`, no hardware) plus a userspace relay to the medium.
Windows needs the same shape: a **software-backed** card, not the PCI
one.

## The architecture: QEMU-in-a-box, split across the IOCTL boundary

The trick is that `vwifi-virt` was refactored long ago into a **portable
device core** (`devices/vwifi/src/vwifi_device.c`) behind a small backend
vtable (`vwifi_backend.h`) — explicitly so "the same code can later be
reused inside a vfio-user server without touching the device logic." We
reuse it here. The whole client is then two reuses glued by one new
transport:

```
   Windows network stack / netsh / Wi-Fi UI
            |  NDIS / WDI
   vwifi-connect.sys        REUSED: the WDI upper half of vwifi.sys
     (driver/)                      (oids, monitor, wdi_*, tlv_*)
                            NEW:    a software lower half — a register
                                    page + ring arena + two IOCTLs in
                                    place of BAR0 + DMA + MSI-X
            |  shared arena + IOCTLs  (vwifi_connect_transport.h)
   vwifi-connect.exe        REUSED: the portable vwifi-virt device core
     (service/)                     (vwifi_device.c + vwifi_crypto.c) —
                                    the SAME code QEMU runs
                            NEW:    a Windows backend (DMA->arena memcpy,
                                    raise_irq->IOCTL, medium_send->TCP,
                                    timer, logging)
            |  TCP
   vwifi-medium  -t <port>   (remote)
```

The mapping to the paravirtual device is one-to-one:

| QEMU `vwifi-virt` | vwifi-connect |
|---|---|
| BAR0 MMIO register block | a shared register page the service reads |
| guest writes to RW regs (doorbells, ring bases, reset) | `PUMP` IOCTL: the driver queues reg-writes, the service applies them via `vwifi_reg_write()` |
| DMA rings in guest RAM | a shared ring arena; the programmed "gpa" is an arena offset |
| MSI-X vector assert | `RAISE_IRQ` IOCTL: the driver sets `IRQ_STATUS` and runs its drain DPC |
| QEMU's hub chardev | the service's TCP socket (`medium_send` / RX bytes) |

So the device core on the service side cannot tell it is not inside
QEMU, and the WDI upper half cannot tell its lower edge is not a PCI
device. Both halves are reused; only the seam in the middle is new.

### The one protocol addition (already in place)

Over a TCP uplink the hub would classify the peer as an inter-hub
**bridge trunk** (never channel-filtered) unless it says otherwise — the
same issue the Linux client hit. The fix already landed: the device core
grew `vwifi_set_hello_flags()`, and the service sets
`VWIFI_HELLO_FLAG_NODE`, so the remote hub treats this single radio as a
channel-filtered node. (See `abi/vwifi.h` and the `medium_proto` test.)

## Layout

```
vwifi_connect_transport.h   the driver<->service contract (IOCTLs + the
                            shared register/arena model). One copy, shared.
service/
  vwifi_connect.c           the .exe: args, TCP+hello, attach to the driver,
                            run the device core from RX + PUMP threads, reconnect
  backend_win.c / .h        the vwifi_backend_ops implementation
  build.cmd                 clang-cl/MSVC build, links the portable core
driver/
  README.md                 reuse map, the lower-half seam, what is left to fork
  inf/vwifi-connect.inx      root-enumerated (non-PCI) net miniport INF
  src/backend_service.c      the new software lower half (control device,
                            IOCTLs, arena, pump queue, interrupt DPC)
  vwifi-connect.vcxproj      references the reused upper half + the new backend
```

## Options that were weighed (and why this one)

1. **Software WDI miniport + service (this design).** The only option
   that yields a genuine Windows Wi-Fi adapter — scan/connect through the
   OS, monitor mode, the works — and it maximally reuses tested code
   (both the WDI upper half and the device core). Cost: a kernel driver,
   and WDI is in maintenance mode (below).
2. **Userspace-only client** (a C port of `pseudohost`, speaking the
   medium protocol directly). Testable today, no driver — but it is a
   purpose-built process on the medium, **not** a Windows-visible NIC, so
   no `netsh`, no OS Wi-Fi UI. A good fallback if the driver stalls.
3. **Present as Ethernet** (a DriverKit-style L2 adapter). Supported and
   simple, but no Wi-Fi semantics at all.

Option 1 is what "expose a local emulated Wi-Fi card" asks for, so it is
what this directory pursues, with option 2 as the escape hatch.

## Two things that gate real work — be honest about them

1. **The PCI driver's data path is unfinished.** Its own README: *"No
   traffic yet … the TAL per-frame TX/RX path is still stubbed."* This
   client reuses that very path, so a Windows client that passes traffic
   is **gated on that landing first**. Until then the client can load,
   scan and associate at most — the same ceiling the PCI driver is at.
2. **WDI is deprecated.** Windows 11 is moving to a new Wi-Fi driver
   model; WDI is maintenance-only. This design inherits that clock from
   the PCI driver it reuses. A longer-lived path (or option 2) should be
   costed before investing heavily past a working prototype.

## The first experiment, before budgeting the rest

Everything above hinges on one unproven assumption: that a **root-
enumerated software WDI miniport** will load and stay loaded, and that
its control device can map its arena into the service and exchange the
two IOCTLs. Prove that end before anything else:

1. Build `vwifi-connect.sys` from the skeleton (add the forked
   `driver.c`/`data.c` create-path per `driver/README.md`).
2. Install it root-enumerated; confirm the adapter appears in
   `Get-NetAdapter` and the driver loads without a bugcheck.
3. Run `vwifi-connect.exe --server <hub>`; confirm `ATTACH` returns
   mapped VAs, the service sends its `FLAG_NODE` hello (the hub logs a
   new node), and a `SET_CHANNEL` doorbell round-trips through `PUMP`.

If a root-enumerated software miniport cannot be made to load and map,
stop and take option 2. If it can, the rest is the same per-frame TX/RX
work the PCI driver already owes — do it once, in the shared upper half,
and both drivers get it.
