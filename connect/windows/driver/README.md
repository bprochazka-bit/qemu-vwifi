# vwifi-connect.sys — software Wi-Fi miniport

The kernel half of the Windows client. It presents a Windows-visible
Wi-Fi adapter whose lower edge is the userspace service
(`vwifi-connect.exe`) rather than a PCI device.

> **Status: skeleton, written blind.** There is no Windows/WDK build in
> this project's CI, so none of this has been compiled or loaded. The
> seams are defined and the new backend is drafted; the rest is a build
> job for someone at a kit. Read [`../README.md`](../README.md) first for
> why the design is shaped this way and what has to be proven before
> trusting any of it.

## Reuse map

The PCI driver in [`../../../drivers/vwifi/windows`](../../../drivers/vwifi/windows)
is already split into a WDI upper half and a device lower half. This
driver keeps the upper half and swaps the lower half.

| Source | Here |
|---|---|
| `oids.c`, `monitor.c`, `wdi_*.c`, `tlv_mem.cpp`, `tlv_shim.cpp` | **reused verbatim** (listed in the vcxproj by relative path) |
| `hardware.c` (PCI/MMIO/MSI-X), `rings.c` (DMA rings) | **replaced** by `src/backend_service.c` |
| `driver.c` (NDIS handlers), `data.c` (TX path) | **forked** — a create-path and TX-path seam swap; see below |

## The seam

The upper half reaches the lower half through the function contract in
`drivers/vwifi/windows/src/vwifi_drv.h`:

- `VwifiRead32` / `VwifiWrite32` — register access. They read/write
  `Adapter->MmioVirtualAddress`; `backend_service.c` points that at a
  non-paged **register page** instead of a BAR, so they work unchanged.
- `VwifiRingsAllocate` / `Free` / `ProgramMmio` / `PostRxBuffers` — ring
  memory. Backed here by the shared **arena** (one non-paged block); a
  ring base register holds an **arena offset**, which is what the
  service's `dma_read`/`dma_write` treat as the "guest physical address".
- `VwifiCtrlSendSync`, `VwifiCtrlRspDrain`, `VwifiRxDrain` — control
  request/response and RX consumption. Unchanged: they walk rings in the
  arena exactly as they walked rings in guest RAM.
- `VwifiHwInitialize` / `Start` / `Stop` / `Reset` — bring-up. Software
  versions live in `backend_service.c`.

Two directions cross to userspace, and they are the whole point of
`vwifi_connect_transport.h`:

- **doorbell (driver → service).** When the stack writes a doorbell or
  other action register, `VwifiBackendDoorbell(offset, value)` queues it
  and completes the service's parked `PUMP` IOCTL. The service applies it
  with `vwifi_reg_write()`, which is where the device core does its ring
  processing. This is the one place the reused upper half must be nudged:
  doorbell writes have to call `VwifiBackendDoorbell` rather than only
  `VwifiWrite32`. Guard it with `#ifdef VWIFI_CONNECT` so the shared
  source still builds for the PCI driver.
- **interrupt (service → driver).** The service's `raise_irq` is the
  `RAISE_IRQ` IOCTL; `backend_service.c` sets the `IRQ_STATUS` bit and
  queues `VwcIrqDpc`, which runs the same `VwifiCtrlRspDrain` /
  `VwifiRxDrain` the PCI DPC runs.

So the register page + arena + two IOCTLs stand in, one-to-one, for
BAR0 + DMA + MSI-X. The device core on the far side (the service) cannot
tell it is not talking to QEMU.

## What is left to write (the forked half)

`driver.c` and `data.c` are *mostly* backend-agnostic but not fully:

1. **Adapter create.** Replace the PCI resource parse + MMIO map + DMA
   ring alloc with one call to `VwcBackendCreate()`, which allocates the
   register page and arena, publishes the RO registers, and registers the
   control device. Store the returned register VA as
   `Adapter->MmioVirtualAddress`.
2. **TX path.** `data.c` hands TX frames to the TX ring; that part is
   arena-identical. What changes is only that a doorbell write there goes
   through `VwifiBackendDoorbell`.
3. **No MSI-X / no bus.** Delete the interrupt registration and PnP
   resource handling; a root-enumerated miniport has neither.

Copy the two files into `src/` here, make those edits under
`#ifdef VWIFI_CONNECT`, and add them to the vcxproj.

## Enumeration and install

This is a **root-enumerated** virtual miniport (`root\vwifi-connect`),
not plug-and-play hardware, so installing it has two steps:

```
pnputil /add-driver vwifi-connect.inf /install
```

then create the root device node. On Windows 11 the in-box way is
`devgen`:

```
devgen /add /hardwareid "root\vwifi-connect"
```

(or the equivalent `SetupDiCreateDeviceInfo` + `DIF_REGISTERDEVICE` from
an installer). Test-signing must be on, or the `.sys` EV+attestation
signed, exactly as for the PCI driver — reuse that driver's
`guest-debug-setup.ps1` and `sign.ps1`.

## Build

EWDK or Visual Studio 2022 + WDK **10.0.22621 or newer** (the backend
uses `ExAllocatePool2`). From an x64 build prompt:

```
msbuild vwifi-connect.vcxproj /p:Configuration=Debug /p:Platform=x64
```

The vcxproj deliberately omits the forked `driver.c`/`data.c`, so it
will not yet link a complete driver — add them (above) first.
