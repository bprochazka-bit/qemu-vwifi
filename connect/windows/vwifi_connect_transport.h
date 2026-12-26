/*
 * vwifi-connect (Windows) — driver <-> service transport contract
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Shared, verbatim, between the kernel miniport (vwifi-connect.sys) and
 * the userspace service (vwifi-connect.exe). One copy, like every other
 * contract in this tree (see ../../abi/README.md).
 *
 * WHAT THIS IS
 * ------------
 * On a Windows VM running under QEMU, the vwifi-virt PCI device gives the
 * guest driver its lower edge: BAR0 MMIO registers, four DMA descriptor
 * rings in guest RAM, and an MSI-X interrupt per ring (see
 * ../../abi/vwifi_abi.h). The device itself — the 802.11 state machine and
 * the medium wire protocol — runs in QEMU.
 *
 * A bare Windows *host* has no such device. vwifi-connect recreates the
 * same split in software:
 *
 *   vwifi-connect.sys   the same WDI upper half as drivers/vwifi/windows,
 *                       but its lower edge is this transport instead of a
 *                       PCI device. It owns the shared memory below.
 *          |  (this contract)
 *   vwifi-connect.exe   the portable vwifi-virt device core
 *                       (devices/vwifi/src/vwifi_device.c) — the SAME code
 *                       QEMU runs — with a backend that reaches the driver
 *                       through this transport and the medium over TCP.
 *
 * So the mapping is one-to-one with the paravirtual device:
 *
 *   QEMU vwifi-virt            vwifi-connect
 *   ----------------           -------------------------------------------
 *   BAR0 MMIO register block   a shared register page (the service writes
 *                              RO regs; the driver reads them directly)
 *   driver writes to RW regs   PUMP: reg-write records the driver queues
 *   (doorbells, ring bases,    and the service applies via
 *    reset, head acks)         vwifi_reg_write()
 *   DMA rings in guest RAM      a shared ring arena the driver allocates
 *                              and the service maps; "gpa" == arena offset
 *   MSI-X vector assert         RAISE_IRQ: the service tells the driver to
 *                              set IRQ_STATUS and run its interrupt DPC
 *
 * Nothing here is Wi-Fi-specific; it is purely the device<->driver seam.
 * The register layout, ring descriptors, opcodes and ring sizes all come
 * from vwifi_abi.h and are not redefined.
 */

#ifndef VWIFI_CONNECT_TRANSPORT_H
#define VWIFI_CONNECT_TRANSPORT_H

#include "vwifi_abi.h"   /* VWIFI_MMIO_SIZE, ring sizes, register offsets */

/* User-visible device: the service opens \\.\vwifi-connect. The driver
 * creates this symbolic link to its control device object. */
#define VWIFI_CONNECT_DOS_NAME      L"\\\\.\\vwifi-connect"
#define VWIFI_CONNECT_NT_DEVICE     L"\\Device\\vwifi-connect"
#define VWIFI_CONNECT_NT_SYMLINK    L"\\DosDevices\\vwifi-connect"

/* This transport's own version, bumped on any layout change here. The
 * vwifi_abi.h ABI_VERSION is reported separately, in the register block. */
#define VWIFI_CONNECT_TRANSPORT_VERSION   1

/*
 * IOCTL codes. FILE_DEVICE_UNKNOWN, buffered, any access — this is a
 * trusted local control channel between the service (running elevated)
 * and its own driver, not a general-purpose API.
 */
#ifndef CTL_CODE   /* so the header also parses in non-WDK tooling */
#define CTL_CODE(DeviceType, Function, Method, Access) \
    (((DeviceType) << 16) | ((Access) << 14) | ((Function) << 2) | (Method))
#define METHOD_BUFFERED   0
#define FILE_ANY_ACCESS   0
#define FILE_DEVICE_UNKNOWN 0x22
#endif

#define VWIFI_CONNECT_IOCTL(fn) \
    CTL_CODE(FILE_DEVICE_UNKNOWN, 0x800 + (fn), METHOD_BUFFERED, FILE_ANY_ACCESS)

/* ATTACH — the service claims the adapter, passes identity, and receives
 * the shared mappings. Issued once, right after opening the device. The
 * mappings stay valid until the handle is closed (or DETACH). */
#define IOCTL_VWIFI_CONNECT_ATTACH    VWIFI_CONNECT_IOCTL(0)

/* PUMP — inverted call. The service keeps one outstanding; the driver
 * completes it when the network stack has written one or more RW
 * registers (doorbells, ring-base programming, reset, head acks). The
 * service applies each with vwifi_reg_write(), then re-posts PUMP. This
 * is the "guest MMIO write reaches the device" path. */
#define IOCTL_VWIFI_CONNECT_PUMP      VWIFI_CONNECT_IOCTL(1)

/* RAISE_IRQ — the service's raise_irq() backend op. Non-blocking: the
 * driver ORs the vector's bit into IRQ_STATUS (in the shared register
 * page) and queues its interrupt DPC to drain the ctrl-rsp / rx rings. */
#define IOCTL_VWIFI_CONNECT_RAISE_IRQ VWIFI_CONNECT_IOCTL(2)

/* DETACH — the service is going away; the driver indicates media
 * disconnect and tears down the mappings. Closing the handle does the
 * same, so this is only for an orderly stop. */
#define IOCTL_VWIFI_CONNECT_DETACH    VWIFI_CONNECT_IOCTL(3)

/*
 * The adapter's MAC address: six bytes, REG_BINARY, in the driver's service
 * key. The driver makes one up if there is none, and reads it each time the
 * adapter starts, so a change takes an adapter restart.
 */
#define VWIFI_CONNECT_SERVICE_NAME  L"vwific"
#define VWIFI_CONNECT_SERVICE_KEY   \
    L"SYSTEM\\CurrentControlSet\\Services\\" VWIFI_CONNECT_SERVICE_NAME
#define VWIFI_CONNECT_MAC_VALUE     L"StationAddress"

/* ---- ATTACH input: identity the service gives the device core ---- */
struct vwifi_connect_attach_in {
    char     node_id[32];      /* hub hello identity; NUL-terminated */
    uint8_t  sta_mac[6];       /* not used by the driver: see VWIFI_CONNECT_MAC_VALUE */
    uint8_t  hello_flags;      /* VWIFI_HELLO_FLAG_* (NODE for a TCP uplink) */
    uint8_t  verbose;          /* nonzero: core trace logging on */
};

/* ---- ATTACH output: the shared mappings + what the core needs ---- */
struct vwifi_connect_attach_out {
    uint64_t reg_user_va;      /* register page, mapped into the service */
    uint64_t arena_user_va;    /* ring arena, mapped into the service */
    uint32_t reg_size;         /* == VWIFI_MMIO_SIZE */
    uint32_t arena_size;       /* total ring-arena bytes (see below) */
    uint32_t abi_version;      /* VWIFI_ABI_VERSION the driver was built to */
    uint32_t transport_version;/* VWIFI_CONNECT_TRANSPORT_VERSION */
    uint8_t  default_mac[6];   /* MAC the driver assigned (for GET_CAPS) */
    uint8_t  _pad[2];
};

/*
 * One register-write record carried by PUMP. `offset` is a byte offset
 * into the register block (a VWIFI_REG_* value); `value` is the 32-bit
 * word the guest wrote. The driver only queues writes to RW registers
 * that the device must see; pure RO reads never travel this path.
 */
struct vwifi_connect_regwrite {
    uint32_t offset;
    uint32_t value;
};

/* PUMP completes with a count followed by that many records. Sized to
 * drain a burst (every ring doorbell plus a reset) without a round trip. */
#define VWIFI_CONNECT_PUMP_MAX   32
struct vwifi_connect_pump_out {
    uint32_t count;
    uint32_t _pad;
    struct vwifi_connect_regwrite writes[VWIFI_CONNECT_PUMP_MAX];
};

/* RAISE_IRQ input: which MSI-X-equivalent vector to assert. */
struct vwifi_connect_irq_in {
    uint32_t vector;           /* 0 .. VWIFI_NUM_VECTORS-1 */
};

/*
 * Ring-arena layout. The driver allocates one contiguous non-paged
 * block, lays the four rings and their frame buffers out in it at fixed
 * offsets, programs each ring's VWIFI_REG_*_RING_BASE register with its
 * offset (NOT a physical address — the service's dma_read/dma_write treat
 * the programmed "gpa" as an arena offset), and reports arena_size in
 * ATTACH. The offsets themselves are the driver's business; the service
 * needs only the base it reads back from the registers and the arena VA.
 *
 * Kept here as the single definition both sides agree on, so the driver's
 * allocator and any service-side sanity check cannot drift.
 */
#define VWIFI_CONNECT_FRAMEBUF_SIZE   4096   /* per TX/RX frame slot */

#endif /* VWIFI_CONNECT_TRANSPORT_H */
