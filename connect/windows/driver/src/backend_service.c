/*
 * vwifi-connect.sys — userspace-service backend (the software lower half)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This file is to vwifi-connect.sys what hardware.c + rings.c are to the
 * PCI driver in drivers/vwifi/windows: the lower edge. Where those map a
 * PCI BAR, allocate DMA rings and field MSI-X, this one allocates plain
 * non-paged memory, hands it to the userspace service, and exchanges
 * doorbells/interrupts with that service over the IOCTLs in
 * ..\..\vwifi_connect_transport.h.
 *
 * The WDI upper half (oids.c, monitor.c, wdi_*.c, tlv_*.cpp, and the
 * NDIS handlers in driver.c) is reused verbatim from
 * drivers/vwifi/windows/src via the vcxproj; it calls the same lower-half
 * seam it always has:
 *
 *     VwifiRead32 / VwifiWrite32     register access      (now the shared page)
 *     VwifiRingsAllocate / Free      ring memory          (now the shared arena)
 *     VwifiRingsProgramMmio          publish ring bases
 *     VwifiCtrlSendSync              control req/rsp       (unchanged)
 *     VwifiRxDrain / VwifiCtrlRspDrain  consume rsp/rx     (unchanged)
 *     VwifiHwInitialize / Start / Stop  bring-up           (software here)
 *
 * The one upper-half change required (see ..\README.md): doorbell writes
 * must route through VwifiBackendDoorbell() so the service is told, not
 * just left to poll the shared page. Everything else in the upper half
 * is backend-agnostic.
 */

/*
 * Pull the reused driver-private header. It brings <ntifs.h>, <ndis.h>,
 * <dot11wdi.h>, the shared ABI, the full PVWIFI_ADAPTER context, the
 * VWIFI_RING layout, the inline VwifiRead32/Write32 (which — because the
 * vcxproj defines VWIFI_CONNECT — route action-register writes through
 * VwifiBackendDoorbell, below), and every lower-half seam prototype we
 * implement here. Do NOT also include <ntddk.h>: vwifi_drv.h's <ntifs.h>
 * is a superset and the two collide.
 */
#include "vwifi_drv.h"
#include "vwifi_connect_transport.h"

#define VWC_TAG  'CfWv'   /* 'vWfC' in WinDbg */

/* Round a region length up to 64 bytes so each arena carve-out stays
 * aligned for descriptors and frame buffers. */
#define VWC_AU(n)  (((ULONG)(n) + 63u) & ~63u)

/*
 * Reserve the first page of the arena so nothing is carved at offset 0.
 * Offsets double as "guest physical addresses" for the device core, and
 * it rejects base_gpa == 0 as unprogrammed (correct for real hardware:
 * gpa 0 is never a valid ring base). Starting the carve past offset 0
 * keeps every ring/pool/payload base non-zero.
 */
#define VWC_ARENA_RESERVE  0x1000u

/*
 * Arena size: the four rings + the RX/TX frame-buffer pools + the
 * per-slot ctrl request/response payload scratch — exactly the set the
 * PCI driver took from DMA-coherent memory in rings.c, here carved from
 * one non-paged block mapped into the service. Keep in step with
 * VwifiRingsAllocate below. ~2.3 MiB with the default ring sizes.
 */
#define VWC_ARENA_SIZE ( \
    VWC_ARENA_RESERVE + \
    VWC_AU(VWIFI_CTRL_REQ_RING_SIZE * sizeof(struct vwifi_ctrl_req_desc)) + \
    VWC_AU(VWIFI_CTRL_RSP_RING_SIZE * sizeof(struct vwifi_ctrl_rsp_desc)) + \
    VWC_AU(VWIFI_TX_RING_SIZE       * sizeof(struct vwifi_tx_desc)) + \
    VWC_AU(VWIFI_RX_RING_SIZE       * sizeof(struct vwifi_rx_desc)) + \
    VWC_AU(VWIFI_RX_RING_SIZE       * VWIFI_RX_BUFFER_SIZE) + \
    VWC_AU(VWIFI_TX_RING_SIZE       * VWIFI_RX_BUFFER_SIZE) + \
    VWC_AU(VWIFI_CTRL_REQ_RING_SIZE * VWIFI_CTRL_PAYLOAD_SIZE) + \
    VWC_AU(VWIFI_CTRL_RSP_RING_SIZE * VWIFI_CTRL_PAYLOAD_SIZE))

/* ------------------------------------------------------------------
 * State, in three lifetimes.
 *
 * MEMORY (register page + arena) lasts as long as the driver. The
 * service maps it, and an adapter can be disabled under a running
 * service: were the pages freed with the adapter, the service would be
 * left writing into pool that belongs to somebody else.
 *
 * BACKEND: one adapter, HwInitialize to HwShutdown.
 *
 * SESSION: one service, ATTACH to the closing of its handle -- which the
 * system does for it if it crashes. Bound to the backend it attached to;
 * when that adapter goes away the session goes stale, its requests fail
 * with STATUS_DEVICE_REMOVED, and the service closes and starts over.
 *
 * Locks: g_sessionGate (a binary semaphore, PASSIVE_LEVEL) serialises
 * attach, detach and adapter start/stop against each other. g_lock
 * guards the pointers and the pump queue at DISPATCH_LEVEL.
 * ------------------------------------------------------------------ */
typedef struct _VWC_BACKEND {
    struct vwifi_connect_regwrite Pending[VWIFI_CONNECT_PUMP_MAX];
    ULONG   PendingCount;
    PIRP    PumpIrp;                   /* the outstanding inverted call */

    /* Interrupt DPC: the service's RAISE_IRQ queues this; it runs the
     * upper half's response/rx drains, exactly like the PCI DPC. */
    KDPC    IrqDpc;

    PDEVICE_OBJECT ControlDevice;      /* \Device\vwifi-connect */
    NDIS_HANDLE    NdisDeviceHandle;
    PVOID   Adapter;                   /* PVWIFI_ADAPTER, opaque here */

    BOOLEAN Attached;                  /* a service is there to pump */
    BOOLEAN Ready;                     /* ...and the rings are programmed */

    /* Per-session bring-up that needs the service answering (caps, MAC,
     * operation mode), so it cannot run on the ATTACH thread. */
    PIO_WORKITEM PostAttachWork;
    volatile LONG PostAttachBusy;
} VWC_BACKEND, *PVWC_BACKEND;

static PVWC_BACKEND g_backend;   /* single instance */

static struct {
    PVOID RegVa,  ArenaVa;
    PMDL  RegMdl, ArenaMdl;
} g_mem;

static struct {
    PFILE_OBJECT File;                 /* NULL: no session */
    PEPROCESS    Process;
    PVOID        RegUserVa, ArenaUserVa;
    PVWC_BACKEND Backend;              /* NULL: stale */
} g_session;

static KSPIN_LOCK g_lock;
static KEVENT     g_sessionGate;

static VOID VwcGateEnter(VOID)
{
    KeWaitForSingleObject(&g_sessionGate, Executive, KernelMode, FALSE, NULL);
}

static VOID VwcGateLeave(VOID)
{
    KeSetEvent(&g_sessionGate, IO_NO_INCREMENT, FALSE);
}

/* The WDI miniport driver handle from NdisMRegisterWdiMiniportDriver
 * (driver.c's DriverEntry). NdisRegisterDeviceEx needs it; driver.c
 * hands it over via VwcSetDriverHandle before any adapter is created. */
static NDIS_HANDLE g_vwcDriverHandle;

VOID VwcSetDriverHandle(_In_ NDIS_HANDLE DriverHandle)
{
    g_vwcDriverHandle = DriverHandle;
    KeInitializeSpinLock(&g_lock);
    KeInitializeEvent(&g_sessionGate, SynchronizationEvent, TRUE);
}

/* This installation's station address. Made up once and kept in the
 * driver's service key, so it survives reboots and driver updates;
 * vwifi-connect --mac puts one of the user's choosing there. It has
 * to differ between machines: two stations with one address on the same
 * network knock each other off it. */
static UCHAR g_stationMac[6] = { 0x02, 0x76, 0x77, 0x00, 0x00, 0x01 };

static VOID VwcLoadStationMac(VOID)
{
    static UNICODE_STRING name = RTL_CONSTANT_STRING(VWIFI_CONNECT_MAC_VALUE);
    static UNICODE_STRING path = RTL_CONSTANT_STRING(
        L"\\Registry\\Machine\\" VWIFI_CONNECT_SERVICE_KEY);
    union {
        KEY_VALUE_PARTIAL_INFORMATION info;
        UCHAR raw[sizeof(KEY_VALUE_PARTIAL_INFORMATION) + 6];
    } val;
    OBJECT_ATTRIBUTES oa;
    HANDLE key;
    NTSTATUS st;
    ULONG len, h = 2166136261u, i;
    struct { UUID id; LARGE_INTEGER ticks, time; } seed;

    InitializeObjectAttributes(&oa, &path,
                               OBJ_CASE_INSENSITIVE | OBJ_KERNEL_HANDLE,
                               NULL, NULL);
    st = ZwOpenKey(&key, KEY_READ | KEY_WRITE, &oa);
    if (!NT_SUCCESS(st)) {
        VWIFI_ERR("station address: cannot open the service key 0x%x", st);
        key = NULL;
    }
    if (key) {
        st = ZwQueryValueKey(key, &name, KeyValuePartialInformation,
                             &val, sizeof(val), &len);
        if (NT_SUCCESS(st) && val.info.Type == REG_BINARY &&
            val.info.DataLength == 6 && !(val.info.Data[0] & 1) &&
            (val.info.Data[0] | val.info.Data[1] | val.info.Data[2] |
             val.info.Data[3] | val.info.Data[4] | val.info.Data[5])) {
            RtlCopyMemory(g_stationMac, val.info.Data, 6);
            ZwClose(key);
            return;
        }
    }

    RtlZeroMemory(&seed, sizeof(seed));
    (VOID)ExUuidCreate(&seed.id);
    seed.ticks = KeQueryPerformanceCounter(NULL);
    KeQuerySystemTimePrecise(&seed.time);
    for (i = 0; i < sizeof(seed); i++) {
        h = (h ^ ((PUCHAR)&seed)[i]) * 16777619u;       /* FNV-1a */
    }
    h ^= h >> 24;
    g_stationMac[3] = (UCHAR)(h >> 16);
    g_stationMac[4] = (UCHAR)(h >> 8);
    g_stationMac[5] = (UCHAR)h;

    if (key) {
        st = ZwSetValueKey(key, &name, 0, REG_BINARY, g_stationMac, 6);
        if (!NT_SUCCESS(st))
            VWIFI_ERR("station address: not saved 0x%x", st);
        ZwClose(key);
    }
}

/* From DriverUnload. No session can exist: an open handle keeps the
 * control device, and with it the driver, in place. */
VOID VwcDriverUnload(VOID)
{
    if (g_mem.RegMdl)   IoFreeMdl(g_mem.RegMdl);
    if (g_mem.ArenaMdl) IoFreeMdl(g_mem.ArenaMdl);
    if (g_mem.RegVa)    ExFreePoolWithTag(g_mem.RegVa, VWC_TAG);
    if (g_mem.ArenaVa)  ExFreePoolWithTag(g_mem.ArenaVa, VWC_TAG);
    RtlZeroMemory(&g_mem, sizeof(g_mem));
}

/* Can a control request be answered? Asked by VwifiCtrlSendSync before
 * it posts anything. Without this, requests made while no service was
 * attached timed out one by one and stayed in the ring; after 64 of them
 * it had wrapped, and a service attaching then read from slot 0 while
 * the driver wrote somewhere else -- for good. */
BOOLEAN VwcServiceReady(VOID)
{
    PVWC_BACKEND be = g_backend;
    return (be && be->Ready) ? TRUE : FALSE;
}

/* Forward decls (definitions below). */
NTSTATUS VwcBackendCreate(_In_ NDIS_HANDLE MiniportDriverHandle,
                          _In_ PVOID Adapter, _Out_ PVOID *RegMmioVa);
VOID VwcBackendDestroy(VOID);
VOID VwcQueuePostAttach(VOID);   /* defined with the Hw* bring-up code */
static VOID VwcWaitPostAttach(_In_ PVWC_BACKEND be);

/* The DPC drains the response/RX rings through the reused upper-half
 * walkers, which are declared (with the PVWIFI_ADAPTER signature) by the
 * now-included vwifi_drv.h. */

/* ------------------------------------------------------------------
 * Register access (the inline VwifiRead32/Write32 in the reused header
 * read/write Adapter->MmioVirtualAddress; the adapter-create path below
 * points that at the register page, so they just work). Doorbell writes call
 * here so the service is actively told.
 * ------------------------------------------------------------------ */
/* Doorbells and head acknowledgements mean "look again", so only the
 * newest value matters and a queued one can be updated in place. That
 * bounds the queue whatever the service is doing. */
static BOOLEAN VwcCoalesces(_In_ ULONG Offset)
{
    return Offset == VWIFI_REG_CTRL_REQ_RING_DOORBELL ||
           Offset == VWIFI_REG_TX_RING_DOORBELL ||
           Offset == VWIFI_REG_CTRL_RSP_RING_HEAD ||
           Offset == VWIFI_REG_RX_RING_HEAD;
}

/* Take the parked PUMP, or NULL if there is none or its cancel routine
 * has already got it. g_lock held. */
static PIRP VwcTakePumpLocked(_In_ PVWC_BACKEND be)
{
    PIRP irp = be->PumpIrp;

    be->PumpIrp = NULL;
    if (irp && IoSetCancelRoutine(irp, NULL) == NULL) irp = NULL;
    return irp;
}

/* Hand the queued register writes to a PUMP. g_lock held; the caller
 * completes the IRP after dropping it. */
static VOID VwcFillPumpLocked(_In_ PVWC_BACKEND be, _In_ PIRP Irp)
{
    struct vwifi_connect_pump_out *out = Irp->AssociatedIrp.SystemBuffer;

    out->count = be->PendingCount;
    out->_pad  = 0;
    RtlCopyMemory(out->writes, be->Pending,
                  be->PendingCount * sizeof(be->Pending[0]));
    be->PendingCount = 0;
    Irp->IoStatus.Status = STATUS_SUCCESS;
    Irp->IoStatus.Information = sizeof(*out);
}

static VOID VwcCompleteIrp(_In_opt_ PIRP Irp, _In_ NTSTATUS Status)
{
    if (!Irp) return;
    Irp->IoStatus.Status = Status;
    Irp->IoStatus.Information = 0;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
}

/* Without this a dying service could not finish dying: its threads wait
 * for the PUMP, and nothing would ever complete it. */
static DRIVER_CANCEL VwcPumpCancel;
_Use_decl_annotations_
static VOID VwcPumpCancel(PDEVICE_OBJECT Dev, PIRP Irp)
{
    KIRQL irql;

    UNREFERENCED_PARAMETER(Dev);
    IoReleaseCancelSpinLock(Irp->CancelIrql);
    KeAcquireSpinLock(&g_lock, &irql);
    if (g_backend && g_backend->PumpIrp == Irp) g_backend->PumpIrp = NULL;
    KeReleaseSpinLock(&g_lock, irql);
    VwcCompleteIrp(Irp, STATUS_CANCELLED);
}

VOID VwifiBackendDoorbell(_In_ ULONG Offset, _In_ ULONG Value)
{
    PVWC_BACKEND be;
    KIRQL irql;
    PIRP irp = NULL;
    ULONG i;

    KeAcquireSpinLock(&g_lock, &irql);
    be = g_backend;
    /* With nobody attached there is nobody to tell: attaching programs
     * the device from scratch. */
    if (!be || !be->Attached) {
        KeReleaseSpinLock(&g_lock, irql);
        return;
    }
    for (i = 0; VwcCoalesces(Offset) && i < be->PendingCount; i++) {
        if (be->Pending[i].offset == Offset) break;
    }
    if (!VwcCoalesces(Offset)) i = be->PendingCount;
    if (i < VWIFI_CONNECT_PUMP_MAX) {
        be->Pending[i].offset = Offset;
        be->Pending[i].value  = Value;
        if (i == be->PendingCount) be->PendingCount++;
    } else {
        VWIFI_ERR("pump queue full: write 0x%x to 0x%x lost", Value, Offset);
    }
    irp = VwcTakePumpLocked(be);
    if (irp) VwcFillPumpLocked(be, irp);
    KeReleaseSpinLock(&g_lock, irql);

    if (irp) IoCompleteRequest(irp, IO_NO_INCREMENT);
}

/* ------------------------------------------------------------------
 * Interrupt: the service calls RAISE_IRQ; we set the status bit and
 * queue the drain DPC. Mirrors hardware.c's MSI-X ISR->DPC split.
 * ------------------------------------------------------------------ */
static VOID VwcIrqDpc(_In_ PKDPC Dpc, _In_opt_ PVOID Ctx,
                      _In_opt_ PVOID A1, _In_opt_ PVOID A2)
{
    PVWC_BACKEND   be = Ctx;
    PVWIFI_ADAPTER adapter;
    volatile ULONG *regs;
    ULONG status;

    UNREFERENCED_PARAMETER(Dpc); UNREFERENCED_PARAMETER(A1); UNREFERENCED_PARAMETER(A2);
    if (!be || !be->Adapter || !be->Attached) return;
    adapter = (PVWIFI_ADAPTER)be->Adapter;
    if (!adapter->RxRing.VirtualAddress) return;

    /* Read and clear the per-ring event bits the service set via
     * RAISE_IRQ, then run the same drains the PCI MSI-X DPC runs
     * (VwifiMessageDpc), demuxing RX by op mode. */
    regs = (volatile ULONG *)g_mem.RegVa;
    status = (ULONG)InterlockedExchange(
        (volatile LONG *)&regs[VWIFI_REG_IRQ_STATUS / 4], 0);

    if (status & (1u << VWIFI_VEC_CTRL_RSP))
        VwifiCtrlRspDrain(adapter);

    if (status & (1u << VWIFI_VEC_RX)) {
        if (adapter->OpMode == VWIFI_MODE_MONITOR)
            VwifiRxDrainMonitor(adapter);
        else if (adapter->OpMode == VWIFI_MODE_STA)
            VwifiRxDrainSta(adapter);
        else
            VwifiRxDrain(adapter);
    }
}

/* ------------------------------------------------------------------
 * Sessions
 * ------------------------------------------------------------------ */

/* Point the device at the rings and switch it on. */
static VOID VwcProgramDevice(_Inout_ PVWIFI_ADAPTER Adapter)
{
    VwifiRingsProgramMmio(Adapter);
    VwifiWrite32(Adapter, VWIFI_REG_IRQ_MASK, 0);
    VwifiWrite32(Adapter, VWIFI_REG_CTRL,
                 VWIFI_CTRL_ENABLE | VWIFI_CTRL_IRQ_ENABLE |
                 VWIFI_CTRL_RX_80211);
}

/* Both rings the driver writes start empty: a slot left owned by the
 * device would be taken for a request. */
static VOID VwcClearRings(_Inout_ PVWIFI_ADAPTER Adapter)
{
    RtlZeroMemory(Adapter->CtrlReqRing.VirtualAddress,
                  Adapter->CtrlReqRing.SizeBytes);
    RtlZeroMemory(Adapter->TxRing.VirtualAddress,
                  Adapter->TxRing.SizeBytes);
    ((volatile ULONG *)g_mem.RegVa)[VWIFI_REG_IRQ_STATUS / 4] = 0;
    VwifiRingsArmCtrlRsp(Adapter);
    VwifiRingsPostRxBuffers(Adapter);
}

/* A new service means a new device that knows nothing: start the rings
 * over so both ends begin at slot 0. Gate held, not attached yet. */
static VOID VwcResetRings(_Inout_ PVWIFI_ADAPTER Adapter)
{
    LARGE_INTEGER tick;
    ULONG i;

    KeFlushQueuedDpcs();

    /* Receive slots still lent to the network stack come back within
     * moments of the link going down; re-arming one under it would let
     * the device write into a frame being read. */
    tick.QuadPart = -10LL * 10000LL;
    for (i = 0; i < 100 && Adapter->RxOutstanding > 0; i++) {
        KeDelayExecutionThread(KernelMode, FALSE, &tick);
    }
    if (Adapter->RxOutstanding > 0) {
        VWIFI_WARN("attach: %d receive slot(s) still out",
                   Adapter->RxOutstanding);
    }

    VwcClearRings(Adapter);
    Adapter->OpMode = VWIFI_MODE_IDLE;     /* the new device's; replayed */
}

/* The service is gone, or the adapter is. Gate held. */
static VOID VwcSessionUnbind(_In_ BOOLEAN AdapterStays)
{
    PVWC_BACKEND be;
    PVWIFI_ADAPTER adapter;
    PIRP irp;
    KIRQL irql;

    KeAcquireSpinLock(&g_lock, &irql);
    be = g_session.Backend;
    g_session.Backend = NULL;
    if (!be) {
        KeReleaseSpinLock(&g_lock, irql);
        return;
    }
    be->Attached = FALSE;
    be->Ready    = FALSE;
    be->PendingCount = 0;
    irp = VwcTakePumpLocked(be);
    KeReleaseSpinLock(&g_lock, irql);

    VwcCompleteIrp(irp, STATUS_DEVICE_REMOVED);
    KeFlushQueuedDpcs();

    adapter = be->Adapter;
    VwifiCtrlFailPending(adapter);

    if (AdapterStays && adapter->Started) {
        struct vwifi_disconnect_ev ev = { 0 };
        INT32 cancelled = -125;

        /* What the device would have said had it been able to. These run
         * from the interrupt DPC normally, and expect its IRQL. */
        VWIFI_INFO("service gone -- link down until one attaches");
        ev.reason_code = 3;
        KeRaiseIrql(DISPATCH_LEVEL, &irql);
        VwifiScanOnComplete(adapter, &cancelled, sizeof(cancelled));
        VwifiConnectOnDisconnected(adapter, &ev, sizeof(ev));
        KeLowerIrql(irql);
    }
}

/* Close the session: `File` is the handle going away. */
static VOID VwcSessionEnd(_In_ PFILE_OBJECT File)
{
    VwcGateEnter();
    if (g_session.File == File) {
        KAPC_STATE apc;

        VwcSessionUnbind(TRUE);
        KeStackAttachProcess(g_session.Process, &apc);
        if (g_session.RegUserVa)
            MmUnmapLockedPages(g_session.RegUserVa, g_mem.RegMdl);
        if (g_session.ArenaUserVa)
            MmUnmapLockedPages(g_session.ArenaUserVa, g_mem.ArenaMdl);
        KeUnstackDetachProcess(&apc);
        ObDereferenceObject(g_session.Process);
        RtlZeroMemory(&g_session, sizeof(g_session));
    }
    VwcGateLeave();
}

static PVOID VwcMapUser(_In_ PMDL Mdl)
{
    PVOID va = NULL;

    /* Cached, like the kernel's own mapping of these pages: it is RAM.
     * A user-mode mapping raises rather than returning NULL. */
    __try {
        va = MmMapLockedPagesSpecifyCache(Mdl, UserMode, MmCached, NULL,
                                          FALSE, NormalPagePriority |
                                                 MdlMappingNoExecute);
    } __except (EXCEPTION_EXECUTE_HANDLER) {
        va = NULL;
    }
    return va;
}

/* Runs in the service's own context. */
static NTSTATUS VwcSessionBegin(_In_ PFILE_OBJECT File,
                                _Out_ struct vwifi_connect_attach_out *Out)
{
    PVWC_BACKEND be;
    PVWIFI_ADAPTER adapter;
    PVOID reg, arena;
    KIRQL irql;
    NTSTATUS st = STATUS_SUCCESS;

    VwcGateEnter();
    be = g_backend;
    if (g_session.File)        { st = STATUS_DEVICE_BUSY;      goto out; }
    if (!be || !g_mem.ArenaVa) { st = STATUS_DEVICE_NOT_READY; goto out; }
    adapter = be->Adapter;

    reg   = VwcMapUser(g_mem.RegMdl);
    arena = VwcMapUser(g_mem.ArenaMdl);
    if (!reg || !arena) {
        if (reg)   MmUnmapLockedPages(reg, g_mem.RegMdl);
        if (arena) MmUnmapLockedPages(arena, g_mem.ArenaMdl);
        st = STATUS_INSUFFICIENT_RESOURCES;
        goto out;
    }

    RtlZeroMemory(Out, sizeof(*Out));
    Out->reg_user_va       = (uint64_t)(ULONG_PTR)reg;
    Out->arena_user_va     = (uint64_t)(ULONG_PTR)arena;
    Out->reg_size          = VWIFI_MMIO_SIZE;
    Out->arena_size        = VWC_ARENA_SIZE;
    Out->abi_version       = VWIFI_ABI_VERSION;
    Out->transport_version = VWIFI_CONNECT_TRANSPORT_VERSION;
    RtlCopyMemory(Out->default_mac, adapter->CurrentMac, 6);

    if (adapter->Started) {
        /* The last session's bring-up must be over before requests can
         * be posted again: this thread is the one that would answer. */
        VwcWaitPostAttach(be);
        VwcResetRings(adapter);
    }

    g_session.Process     = PsGetCurrentProcess();
    ObReferenceObject(g_session.Process);
    g_session.RegUserVa   = reg;
    g_session.ArenaUserVa = arena;
    KeAcquireSpinLock(&g_lock, &irql);
    g_session.File    = File;
    g_session.Backend = be;
    be->PendingCount  = 0;
    be->Attached      = TRUE;
    KeReleaseSpinLock(&g_lock, irql);

    /* An adapter still on its way up does this in HwStart. */
    if (adapter->Started) {
        VwcProgramDevice(adapter);
        be->Ready = TRUE;
        VwcQueuePostAttach();
    }
out:
    VwcGateLeave();
    return st;
}

/* ------------------------------------------------------------------
 * IOCTL dispatch on the control device.
 * ------------------------------------------------------------------ */
static NTSTATUS VwcPump(_In_ PFILE_OBJECT File, _Inout_ PIRP Irp)
{
    PVWC_BACKEND be;
    PIRP old = NULL;
    KIRQL irql;
    NTSTATUS st;

    KeAcquireSpinLock(&g_lock, &irql);
    be = (g_session.File == File) ? g_session.Backend : NULL;
    if (!be) {
        KeReleaseSpinLock(&g_lock, irql);
        VwcCompleteIrp(Irp, STATUS_DEVICE_REMOVED);
        return STATUS_DEVICE_REMOVED;
    }
    if (be->PendingCount > 0) {
        VwcFillPumpLocked(be, Irp);
        KeReleaseSpinLock(&g_lock, irql);
        IoCompleteRequest(Irp, IO_NO_INCREMENT);
        return STATUS_SUCCESS;
    }

    /* Park it until a write lands. One at a time. */
    old = VwcTakePumpLocked(be);
    IoMarkIrpPending(Irp);
    IoSetCancelRoutine(Irp, VwcPumpCancel);
    st = STATUS_PENDING;
    if (Irp->Cancel && IoSetCancelRoutine(Irp, NULL) != NULL) {
        /* Cancelled before it was parked, and the routine will not run. */
        KeReleaseSpinLock(&g_lock, irql);
        VwcCompleteIrp(Irp, STATUS_CANCELLED);
    } else {
        be->PumpIrp = Irp;
        KeReleaseSpinLock(&g_lock, irql);
    }
    VwcCompleteIrp(old, STATUS_CANCELLED);
    return st;
}

static NTSTATUS VwcRaiseIrq(_In_ PFILE_OBJECT File, _In_ ULONG Vector)
{
    NTSTATUS st = STATUS_DEVICE_REMOVED;
    PVWC_BACKEND be;
    KIRQL irql;

    if (Vector >= VWIFI_NUM_VECTORS) return STATUS_INVALID_PARAMETER;

    KeAcquireSpinLock(&g_lock, &irql);
    be = (g_session.File == File) ? g_session.Backend : NULL;
    if (be) {
        volatile ULONG *regs = (volatile ULONG *)g_mem.RegVa;
        /* IRQ_STATUS is RO to the driver's stack but written here to
         * record which ring fired; the real signal is the DPC. */
        InterlockedOr((volatile LONG *)&regs[VWIFI_REG_IRQ_STATUS / 4],
                      (LONG)(1u << Vector));
        KeInsertQueueDpc(&be->IrqDpc, NULL, NULL);
        st = STATUS_SUCCESS;
    }
    KeReleaseSpinLock(&g_lock, irql);
    return st;
}

static NTSTATUS VwcDispatchDeviceControl(_In_ PDEVICE_OBJECT Dev, _Inout_ PIRP Irp)
{
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    ULONG inLen  = sl->Parameters.DeviceIoControl.InputBufferLength;
    ULONG outLen = sl->Parameters.DeviceIoControl.OutputBufferLength;
    PVOID buf    = Irp->AssociatedIrp.SystemBuffer;
    NTSTATUS st  = STATUS_INVALID_DEVICE_REQUEST;
    ULONG info   = 0;
    UNREFERENCED_PARAMETER(Dev);

    switch (sl->Parameters.DeviceIoControl.IoControlCode) {
    case IOCTL_VWIFI_CONNECT_ATTACH:
        if (inLen < sizeof(struct vwifi_connect_attach_in) ||
            outLen < sizeof(struct vwifi_connect_attach_out)) {
            st = STATUS_BUFFER_TOO_SMALL; break;
        }
        /* TODO(win): stash node_id/mac/flags onto the adapter. */
        st = VwcSessionBegin(sl->FileObject, buf);
        if (NT_SUCCESS(st)) info = sizeof(struct vwifi_connect_attach_out);
        break;
    case IOCTL_VWIFI_CONNECT_PUMP:
        if (outLen < sizeof(struct vwifi_connect_pump_out)) {
            st = STATUS_BUFFER_TOO_SMALL; break;
        }
        return VwcPump(sl->FileObject, Irp);
    case IOCTL_VWIFI_CONNECT_RAISE_IRQ:
        if (inLen < sizeof(struct vwifi_connect_irq_in)) {
            st = STATUS_BUFFER_TOO_SMALL; break;
        }
        st = VwcRaiseIrq(sl->FileObject,
                         ((struct vwifi_connect_irq_in *)buf)->vector);
        break;
    case IOCTL_VWIFI_CONNECT_DETACH:
        VwcSessionEnd(sl->FileObject);
        st = STATUS_SUCCESS;
        break;
    }

    Irp->IoStatus.Status = st;
    Irp->IoStatus.Information = info;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return st;
}

/* The last handle is closing -- by choice, or because the process died. */
static NTSTATUS VwcDispatchCleanup(_In_ PDEVICE_OBJECT Dev, _Inout_ PIRP Irp)
{
    UNREFERENCED_PARAMETER(Dev);
    VwcSessionEnd(IoGetCurrentIrpStackLocation(Irp)->FileObject);
    Irp->IoStatus.Status = STATUS_SUCCESS;
    Irp->IoStatus.Information = 0;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return STATUS_SUCCESS;
}

static NTSTATUS VwcDispatchCreateClose(_In_ PDEVICE_OBJECT Dev, _Inout_ PIRP Irp)
{
    UNREFERENCED_PARAMETER(Dev);
    Irp->IoStatus.Status = STATUS_SUCCESS;
    Irp->IoStatus.Information = 0;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return STATUS_SUCCESS;
}

/* ------------------------------------------------------------------
 * Backend lifecycle, called from the reused driver.c adapter-create /
 * -destroy path in place of the PCI/DMA bring-up.
 * ------------------------------------------------------------------ */
NTSTATUS VwcBackendCreate(_In_ NDIS_HANDLE MiniportDriverHandle,
                          _In_ PVOID Adapter,
                          _Out_ PVOID *RegMmioVa)
{
    PVWC_BACKEND be;
    NDIS_DEVICE_OBJECT_ATTRIBUTES devAttrs;
    UNICODE_STRING devName, symName;
    PDRIVER_DISPATCH disp[IRP_MJ_MAXIMUM_FUNCTION + 1] = { 0 };
    NTSTATUS st;

    /* Register page + ring arena, both non-paged and MDL-backed so they
     * can be mapped into the service. Once per driver load. */
    if (!g_mem.ArenaMdl) {
        g_mem.RegVa   = ExAllocatePool2(POOL_FLAG_NON_PAGED, VWIFI_MMIO_SIZE, VWC_TAG);
        g_mem.ArenaVa = ExAllocatePool2(POOL_FLAG_NON_PAGED, VWC_ARENA_SIZE, VWC_TAG);
        if (g_mem.RegVa)
            g_mem.RegMdl = IoAllocateMdl(g_mem.RegVa, VWIFI_MMIO_SIZE, FALSE, FALSE, NULL);
        if (g_mem.ArenaVa)
            g_mem.ArenaMdl = IoAllocateMdl(g_mem.ArenaVa, VWC_ARENA_SIZE, FALSE, FALSE, NULL);
        if (!g_mem.RegMdl || !g_mem.ArenaMdl) {
            VwcDriverUnload();
            return STATUS_INSUFFICIENT_RESOURCES;
        }
        MmBuildMdlForNonPagedPool(g_mem.RegMdl);
        MmBuildMdlForNonPagedPool(g_mem.ArenaMdl);
    }

    be = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*be), VWC_TAG);
    if (!be) return STATUS_INSUFFICIENT_RESOURCES;
    be->Adapter = Adapter;
    KeInitializeDpc(&be->IrqDpc, VwcIrqDpc, be);

    /* Publish the fixed RO registers the service/stack read before ATTACH. */
    {
        volatile ULONG *r = g_mem.RegVa;
        r[VWIFI_REG_SIGNATURE / 4]   = VWIFI_SIGNATURE;
        r[VWIFI_REG_ABI_VERSION / 4] = VWIFI_ABI_VERSION;
        r[VWIFI_REG_NUM_VECTORS / 4] = VWIFI_NUM_VECTORS;
        /* CAPS are filled by the service's GET_CAPS handling. */
    }
    *RegMmioVa = g_mem.RegVa;   /* driver.c stores this as MmioVirtualAddress */

    /* Control device for the service's IOCTLs. */
    RtlInitUnicodeString(&devName, VWIFI_CONNECT_NT_DEVICE);
    RtlInitUnicodeString(&symName, VWIFI_CONNECT_NT_SYMLINK);
    disp[IRP_MJ_CREATE]         = VwcDispatchCreateClose;
    disp[IRP_MJ_CLOSE]          = VwcDispatchCreateClose;
    disp[IRP_MJ_CLEANUP]        = VwcDispatchCleanup;
    disp[IRP_MJ_DEVICE_CONTROL] = VwcDispatchDeviceControl;

    RtlZeroMemory(&devAttrs, sizeof(devAttrs));
    devAttrs.Header.Type = NDIS_OBJECT_TYPE_DEVICE_OBJECT_ATTRIBUTES;
    devAttrs.Header.Revision = NDIS_DEVICE_OBJECT_ATTRIBUTES_REVISION_1;
    devAttrs.Header.Size = sizeof(devAttrs);
    devAttrs.DeviceName = &devName;
    devAttrs.SymbolicName = &symName;
    devAttrs.MajorFunctions = disp;
    st = NdisRegisterDeviceEx(MiniportDriverHandle, &devAttrs,
                              &be->ControlDevice, &be->NdisDeviceHandle);
    if (st != NDIS_STATUS_SUCCESS) {
        ExFreePoolWithTag(be, VWC_TAG);
        return st;
    }

    /* Work item for the per-session bring-up (needs a device object). */
    be->PostAttachWork = IoAllocateWorkItem(be->ControlDevice);
    if (!be->PostAttachWork) {
        NdisDeregisterDeviceEx(be->NdisDeviceHandle);
        ExFreePoolWithTag(be, VWC_TAG);
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    VwcGateEnter();
    g_backend = be;
    VwcGateLeave();
    return STATUS_SUCCESS;
}

/* Wait out the bring-up work item. Its requests have been failed, so it
 * is not waiting for anything itself. */
static VOID VwcWaitPostAttach(_In_ PVWC_BACKEND be)
{
    LARGE_INTEGER tick;

    tick.QuadPart = -10LL * 10000LL;
    while (be->PostAttachBusy) {
        KeDelayExecutionThread(KernelMode, FALSE, &tick);
    }
}

VOID VwcBackendDestroy(VOID)
{
    PVWC_BACKEND be;
    KIRQL irql;

    VwcGateEnter();
    be = g_backend;
    if (!be) { VwcGateLeave(); return; }
    VwcSessionUnbind(FALSE);           /* a service still there finds out */
    KeAcquireSpinLock(&g_lock, &irql);
    g_backend = NULL;
    KeReleaseSpinLock(&g_lock, irql);
    VwcGateLeave();

    KeRemoveQueueDpc(&be->IrqDpc);
    KeFlushQueuedDpcs();
    VwcWaitPostAttach(be);
    IoFreeWorkItem(be->PostAttachWork);
    NdisDeregisterDeviceEx(be->NdisDeviceHandle);
    ExFreePoolWithTag(be, VWC_TAG);
}

/* ==================================================================
 * Software lower half — the seam the reused upper half calls, backed by
 * the arena instead of DMA-coherent memory + real MMIO. These replace
 * hardware.c and the allocator half of rings.c (both #ifndef
 * VWIFI_CONNECT'd out). The generic ring walkers in rings.c
 * (ProgramMmio / ArmCtrlRsp / PostRxBuffers / CtrlSendSync /
 * CtrlRspDrain / RxDrain) are reused verbatim: they address memory
 * through PhysicalAddress.QuadPart, which here holds an arena offset —
 * exactly what the service's dma_read/dma_write treat as a guest
 * physical address.
 * ================================================================== */

/* Carve Len bytes from the arena; return the kernel VA and, via *Offset,
 * the arena offset that doubles as the ring/buffer "physical address". */
static PVOID VwcArenaCarve(_Inout_ PULONG Cursor, _In_ ULONG Len,
                           _Out_ ULONGLONG *Offset)
{
    ULONG o = *Cursor;
    NT_ASSERT(o + Len <= VWC_ARENA_SIZE);
    *Offset = o;
    *Cursor = VWC_AU(o + Len);
    return (PUCHAR)g_mem.ArenaVa + o;
}

static VOID VwcInitRing(_Out_ PVWIFI_RING Ring, _In_ PCSTR Name,
                        _In_ ULONG NumDescs, _In_ ULONG DescSize,
                        _In_ ULONG RegBaseLo, _In_ ULONG RegBaseHi,
                        _In_ ULONG RegSize, _In_ ULONG RegDoorbell,
                        _In_ ULONG RegHead, _Inout_ PULONG Cursor)
{
    ULONGLONG off;
    RtlZeroMemory(Ring, sizeof(*Ring));
    Ring->Name        = Name;
    Ring->NumDescs    = NumDescs;
    Ring->DescSize    = DescSize;
    Ring->Mask        = NumDescs - 1;
    Ring->SizeBytes   = NumDescs * DescSize;
    Ring->RegBaseLo   = RegBaseLo;
    Ring->RegBaseHi   = RegBaseHi;
    Ring->RegSize     = RegSize;
    Ring->RegDoorbell = RegDoorbell;
    Ring->RegHead     = RegHead;
    Ring->NextIndex   = 0;
    Ring->VirtualAddress = VwcArenaCarve(Cursor, Ring->SizeBytes, &off);
    Ring->PhysicalAddress.QuadPart = (LONGLONG)off;
}

NDIS_STATUS VwifiRingsAllocate(_Inout_ PVWIFI_ADAPTER Adapter)
{
    ULONG     cur = VWC_ARENA_RESERVE;   /* leave offset 0 unused (gpa 0 is invalid) */
    ULONGLONG off;

    if (!g_mem.ArenaVa)
        return NDIS_STATUS_RESOURCES;

    VwcInitRing(&Adapter->CtrlReqRing, "ctrl-req",
        VWIFI_CTRL_REQ_RING_SIZE, sizeof(struct vwifi_ctrl_req_desc),
        VWIFI_REG_CTRL_REQ_RING_BASE_LO, VWIFI_REG_CTRL_REQ_RING_BASE_HI,
        VWIFI_REG_CTRL_REQ_RING_SIZE, VWIFI_REG_CTRL_REQ_RING_DOORBELL, 0, &cur);
    VwcInitRing(&Adapter->CtrlRspRing, "ctrl-rsp",
        VWIFI_CTRL_RSP_RING_SIZE, sizeof(struct vwifi_ctrl_rsp_desc),
        VWIFI_REG_CTRL_RSP_RING_BASE_LO, VWIFI_REG_CTRL_RSP_RING_BASE_HI,
        VWIFI_REG_CTRL_RSP_RING_SIZE, 0, VWIFI_REG_CTRL_RSP_RING_HEAD, &cur);
    VwcInitRing(&Adapter->TxRing, "tx",
        VWIFI_TX_RING_SIZE, sizeof(struct vwifi_tx_desc),
        VWIFI_REG_TX_RING_BASE_LO, VWIFI_REG_TX_RING_BASE_HI,
        VWIFI_REG_TX_RING_SIZE, VWIFI_REG_TX_RING_DOORBELL, 0, &cur);
    VwcInitRing(&Adapter->RxRing, "rx",
        VWIFI_RX_RING_SIZE, sizeof(struct vwifi_rx_desc),
        VWIFI_REG_RX_RING_BASE_LO, VWIFI_REG_RX_RING_BASE_HI,
        VWIFI_REG_RX_RING_SIZE, 0, VWIFI_REG_RX_RING_HEAD, &cur);

    Adapter->RxBufferPoolSize = VWIFI_RX_RING_SIZE * VWIFI_RX_BUFFER_SIZE;
    Adapter->RxBufferPoolVa   = VwcArenaCarve(&cur, Adapter->RxBufferPoolSize, &off);
    Adapter->RxBufferPoolPa.QuadPart = (LONGLONG)off;

    Adapter->TxBufferPoolSize = VWIFI_TX_RING_SIZE * VWIFI_RX_BUFFER_SIZE;
    Adapter->TxBufferPoolVa   = VwcArenaCarve(&cur, Adapter->TxBufferPoolSize, &off);
    Adapter->TxBufferPoolPa.QuadPart = (LONGLONG)off;

    Adapter->CtrlReqPayloadVa = VwcArenaCarve(&cur,
        VWIFI_CTRL_REQ_RING_SIZE * VWIFI_CTRL_PAYLOAD_SIZE, &off);
    Adapter->CtrlReqPayloadPa.QuadPart = (LONGLONG)off;

    Adapter->CtrlRspPayloadVa = VwcArenaCarve(&cur,
        VWIFI_CTRL_RSP_RING_SIZE * VWIFI_CTRL_PAYLOAD_SIZE, &off);
    Adapter->CtrlRspPayloadPa.QuadPart = (LONGLONG)off;

    /* Non-DMA per-slot state, identical to the PCI allocator. */
    Adapter->RxRecvContext = NdisAllocateMemoryWithTagPriority(
        Adapter->MiniportAdapterHandle,
        VWIFI_RX_RING_SIZE * sizeof(struct DOT11_EXTSTA_RECV_CONTEXT),
        VWIFI_POOL_TAG, NormalPoolPriority);
    if (!Adapter->RxRecvContext) return NDIS_STATUS_RESOURCES;

    Adapter->RxSlotRequeues = NdisAllocateMemoryWithTagPriority(
        Adapter->MiniportAdapterHandle,
        VWIFI_RX_RING_SIZE * sizeof(UCHAR),
        VWIFI_POOL_TAG, NormalPoolPriority);
    if (!Adapter->RxSlotRequeues) return NDIS_STATUS_RESOURCES;
    RtlZeroMemory(Adapter->RxSlotRequeues, VWIFI_RX_RING_SIZE * sizeof(UCHAR));

    VWIFI_INFO("arena %u B carved: rings+pools+payload used %u B",
               (ULONG)VWC_ARENA_SIZE, cur);
    return NDIS_STATUS_SUCCESS;
}

VOID VwifiRingsFree(_Inout_ PVWIFI_ADAPTER Adapter)
{
    /* Ring/pool/payload memory lives in the arena, freed as one block in
     * VwcBackendDestroy; just drop the pointers so a second call is a
     * no-op and the generic walkers never touch a stale VA. */
    Adapter->CtrlReqRing.VirtualAddress = NULL;
    Adapter->CtrlRspRing.VirtualAddress = NULL;
    Adapter->TxRing.VirtualAddress      = NULL;
    Adapter->RxRing.VirtualAddress      = NULL;
    Adapter->RxBufferPoolVa   = NULL;
    Adapter->TxBufferPoolVa   = NULL;
    Adapter->CtrlReqPayloadVa = NULL;
    Adapter->CtrlRspPayloadVa = NULL;

    if (Adapter->RxRecvContext) {
        NdisFreeMemoryWithTagPriority(Adapter->MiniportAdapterHandle,
            Adapter->RxRecvContext, VWIFI_POOL_TAG);
        Adapter->RxRecvContext = NULL;
    }
    if (Adapter->RxSlotRequeues) {
        NdisFreeMemoryWithTagPriority(Adapter->MiniportAdapterHandle,
            Adapter->RxSlotRequeues, VWIFI_POOL_TAG);
        Adapter->RxSlotRequeues = NULL;
    }
}

/* ---- Bring-up: software versions of hardware.c's Hw* spine ---- */

NDIS_STATUS VwifiHwInitialize(_Inout_ PVWIFI_ADAPTER Adapter,
                              _In_ PNDIS_MINIPORT_INIT_PARAMETERS InitParams)
{
    PVOID    regva = NULL;
    NTSTATUS st;

    /* Root-enumerated: InitParams->AllocatedResources is empty — nothing
     * to parse, no BAR to map. The register page + arena stand in. */
    UNREFERENCED_PARAMETER(InitParams);

    /* Before a service can attach: it is given this address. */
    VwcLoadStationMac();
    RtlCopyMemory(Adapter->PermanentMac, g_stationMac, 6);
    RtlCopyMemory(Adapter->CurrentMac,   g_stationMac, 6);

    st = VwcBackendCreate(g_vwcDriverHandle, Adapter, &regva);
    if (!NT_SUCCESS(st)) {
        VWIFI_ERR("VwcBackendCreate failed 0x%x", st);
        return NDIS_STATUS_RESOURCES;
    }
    Adapter->MmioVirtualAddress = regva;
    Adapter->MmioLength         = VWIFI_MMIO_SIZE;

    VWIFI_INFO("software backend up; signature=0x%08x abi=%u",
               VwifiRead32(Adapter, VWIFI_REG_SIGNATURE),
               VwifiRead32(Adapter, VWIFI_REG_ABI_VERSION));
    return NDIS_STATUS_SUCCESS;
}

/*
 * Seed the adapter's capabilities with the exact set the vwifi device
 * core reports from GET_CAPS (see vwifi_device.c). This lets OpenAdapter
 * succeed and the WDI GET_ADAPTER_CAPABILITIES OID answer honestly even
 * before any service is attached — the adapter comes up media-
 * disconnected, like a real NIC with no network in range. When a service
 * later attaches, VwcPostAttachWorker refreshes these from the live
 * device. The MAC is a fixed locally-administered default here and is NOT
 * overwritten later (PermanentMac must be stable); SET_STA_MAC instead
 * pushes it down to the device.
 */
static VOID VwcSeedDefaultCaps(_Inout_ PVWIFI_ADAPTER Adapter)
{
    RtlZeroMemory(&Adapter->Caps, sizeof(Adapter->Caps));
    Adapter->Caps.abi_version = VWIFI_ABI_VERSION;
    Adapter->Caps.caps = VWIFI_CAP_MONITOR | VWIFI_CAP_INJECT | VWIFI_CAP_STA |
                         VWIFI_CAP_SAE_MFP | VWIFI_CAP_WPA3 |
                         VWIFI_CAP_WPA2 | VWIFI_CAP_SOFTAP;
    Adapter->Caps.supported_channels_24 = 0x3FFE;          /* channels 1..13 */
    Adapter->Caps.supported_channels_5  = 0x1FFFFFFULL;    /* 25 UNII channels */
    Adapter->Caps.max_scan_ssids = 4;
    Adapter->Caps.max_bss_entries = 64;
    RtlCopyMemory(Adapter->Caps.default_mac, Adapter->PermanentMac, 6);
    Adapter->CapsValid = TRUE;
}

/*
 * Runs on a system worker thread after ATTACH, once per session. By now
 * the service has returned from the IOCTL and is pumping, so control
 * requests get answered. Everything the device has to be told lives
 * here, because each session brings a device that has been told nothing.
 * PermanentMac/CurrentMac stay as seeded; only the features refresh.
 */
static VOID VwcPostAttachRun(_Inout_ PVWIFI_ADAPTER adapter)
{
    struct vwifi_caps live;
    ULONG out_len = sizeof(live);
    NDIS_STATUS st;
    LONG mode;

    RtlZeroMemory(&live, sizeof(live));
    st = VwifiCtrlSendSync(adapter, VWIFI_OP_GET_CAPS, NULL, 0, &live, &out_len);
    if (st != NDIS_STATUS_SUCCESS) {
        VWIFI_WARN("attach: GET_CAPS failed 0x%x", st);
        return;
    }
    adapter->Caps.caps                  = live.caps;
    adapter->Caps.supported_channels_24 = live.supported_channels_24;
    adapter->Caps.supported_channels_5  = live.supported_channels_5;
    adapter->Caps.max_scan_ssids        = live.max_scan_ssids;
    adapter->Caps.max_bss_entries       = live.max_bss_entries;

    out_len = 0;
    (VOID)VwifiCtrlSendSync(adapter, VWIFI_OP_SET_STA_MAC,
                            adapter->CurrentMac, 6, NULL, &out_len);

    /* The mode the stack last asked for, whether or not anything was
     * there to hear it. In the wrong one, frames go to the wrong drain
     * and the adapter looks alive and carries nothing. */
    mode = InterlockedCompareExchange(&adapter->DesiredOpMode, -1, -1);
    if (mode >= 0) {
        st = VwifiSetOpMode(adapter, (ULONG)mode);
        if (st == NDIS_STATUS_SUCCESS && mode == VWIFI_MODE_MONITOR) {
            if (adapter->RawFilter)
                (VOID)VwifiSetRawFilter(adapter, adapter->RawFilter);
            if (adapter->CurrentFreq)
                (VOID)VwifiSetChannel(adapter, adapter->CurrentFreq);
        }
    }
    VWIFI_INFO("attach: device ready, caps 0x%x, mode %ld (0x%x)",
               live.caps, mode, st);
}

static VOID VwcPostAttachWorker(_In_ PDEVICE_OBJECT DeviceObject, _In_opt_ PVOID Context)
{
    PVWC_BACKEND be = Context;

    UNREFERENCED_PARAMETER(DeviceObject);
    if (be->Ready) VwcPostAttachRun(be->Adapter);
    InterlockedExchange(&be->PostAttachBusy, 0);
}

/* Gate held, and the last session's worker finished. */
VOID VwcQueuePostAttach(VOID)
{
    PVWC_BACKEND be = g_backend;

    InterlockedExchange(&be->PostAttachBusy, 1);
    IoQueueWorkItem(be->PostAttachWork, VwcPostAttachWorker,
                    DelayedWorkQueue, be);
}

NDIS_STATUS VwifiHwStart(_Inout_ PVWIFI_ADAPTER Adapter)
{
    NDIS_STATUS status;
    BOOLEAN     haveService;

    if (Adapter->Started)
        return NDIS_STATUS_SUCCESS;

    VwcGateEnter();
    status = VwifiRingsAllocate(Adapter);
    if (status != NDIS_STATUS_SUCCESS) { VwcGateLeave(); return status; }
    VwcClearRings(Adapter);

    status = VwifiRxNblPoolCreate(Adapter);
    if (status != NDIS_STATUS_SUCCESS) goto fail_rings;
    status = VwifiScanTaskCreate(Adapter);
    if (status != NDIS_STATUS_SUCCESS) goto fail_nbl;
    status = VwifiConnectTaskCreate(Adapter);
    if (status != NDIS_STATUS_SUCCESS) goto fail_scan;

    /* With no service these writes go nowhere, and attaching repeats
     * them. */
    haveService = g_backend->Attached;
    if (haveService) {
        VwcProgramDevice(Adapter);
        g_backend->Ready = TRUE;
    }

    /*
     * Unlike the PCI driver, the "device" here is a userspace service that
     * may not be running when the adapter starts. Do not hard-depend on it:
     * if it is attached, query the live caps now; otherwise bring the
     * adapter up on seeded defaults (media-disconnected) and let
     * VwcPostAttachWorker refresh once the service attaches. Either way
     * OpenAdapter succeeds and the adapter stays loaded.
     */
    if (haveService) {
        ULONG out_len = sizeof(Adapter->Caps);
        status = VwifiCtrlSendSync(Adapter, VWIFI_OP_GET_CAPS, NULL, 0,
                                   &Adapter->Caps, &out_len);
        if (status == NDIS_STATUS_SUCCESS) {
            Adapter->CapsValid = TRUE;
            RtlCopyMemory(Adapter->PermanentMac, Adapter->Caps.default_mac, 6);
            RtlCopyMemory(Adapter->CurrentMac,   Adapter->Caps.default_mac, 6);
            out_len = 0;
            (VOID)VwifiCtrlSendSync(Adapter, VWIFI_OP_SET_STA_MAC,
                                    Adapter->CurrentMac, 6, NULL, &out_len);
        } else {
            VWIFI_WARN("GET_CAPS failed 0x%x though attached; using defaults", status);
            VwcSeedDefaultCaps(Adapter);
        }
    } else {
        VWIFI_INFO("no service attached; adapter up on default caps "
                   "(media disconnected) — run vwifi-connect.exe to attach");
        VwcSeedDefaultCaps(Adapter);
    }

    Adapter->Started = TRUE;
    (VOID)VwifiHeartbeatStart(Adapter);
    VwcGateLeave();
    VWIFI_INFO("software adapter started");
    return NDIS_STATUS_SUCCESS;

fail_scan:
    VwifiScanTaskDestroy(Adapter);
fail_nbl:
    VwifiRxNblPoolDestroy(Adapter);
fail_rings:
    VwifiRingsFree(Adapter);
    VwcGateLeave();
    return status;
}

VOID VwifiHwStop(_Inout_ PVWIFI_ADAPTER Adapter)
{
    if (!Adapter->Started)
        return;

    VwcGateEnter();
    Adapter->Started = FALSE;
    g_backend->Ready = FALSE;
    VwifiHeartbeatStop(Adapter);
    if (Adapter->MmioVirtualAddress) {
        VwifiWrite32(Adapter, VWIFI_REG_CTRL, 0);
        VwifiWrite32(Adapter, VWIFI_REG_RESET, 1);
    }
    VwifiCtrlFailPending(Adapter);
    VwcWaitPostAttach(g_backend);
    KeFlushQueuedDpcs();
    Adapter->OpMode = VWIFI_MODE_IDLE;     /* what the reset left it in */
    VwifiConnectTaskDestroy(Adapter);
    VwifiScanTaskDestroy(Adapter);
    VwifiRxNblPoolDestroy(Adapter);
    VwifiRingsFree(Adapter);
    VwcGateLeave();
}

VOID VwifiHwShutdown(_Inout_ PVWIFI_ADAPTER Adapter)
{
    VwifiHwStop(Adapter);
    VwcBackendDestroy();            /* the control device */
    Adapter->MmioVirtualAddress = NULL;
}

NDIS_STATUS VwifiHwReset(_Inout_ PVWIFI_ADAPTER Adapter)
{
    VWIFI_INFO("HwReset");
    VwifiWrite32(Adapter, VWIFI_REG_RESET, 1);
    VwifiRingsProgramMmio(Adapter);
    VwifiRingsArmCtrlRsp(Adapter);
    VwifiRingsPostRxBuffers(Adapter);
    VwifiWrite32(Adapter, VWIFI_REG_CTRL,
                 VWIFI_CTRL_ENABLE | VWIFI_CTRL_IRQ_ENABLE | VWIFI_CTRL_RX_80211);
    return NDIS_STATUS_SUCCESS;
}
