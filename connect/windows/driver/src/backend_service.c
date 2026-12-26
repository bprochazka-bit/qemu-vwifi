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
 *
 * STATUS: SKELETON, written blind. There is no Windows/WDK build in this
 * project's CI, so none of this has been compiled. NDIS/WDM specifics
 * (control-device registration, IRP pending, MDL mapping lifetime) are
 * written to the documented APIs but must be proven on a real kit. Every
 * place that needs a decision a compiler/debugger would force is marked
 * TODO(win).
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
 * Backend state. One instance: this is a single software adapter. A
 * pointer lives on the adapter context; the control device finds it
 * through g_backend because IRPs arrive on the device, not the adapter.
 * ------------------------------------------------------------------ */
typedef struct _VWC_BACKEND {
    /* Shared register page (VWIFI_MMIO_SIZE). The service reads it; the
     * driver's VwifiRead32/Write32 use it as the MMIO shadow. */
    PVOID   RegKernelVa;
    PMDL    RegMdl;
    PVOID   RegUserVa;                 /* mapped into the service process */

    /* Shared ring arena. The upper half lays rings out in it; the
     * programmed ring-base registers hold arena offsets. */
    PVOID   ArenaKernelVa;
    PMDL    ArenaMdl;
    PVOID   ArenaUserVa;
    ULONG   ArenaSize;

    /* The service process, so the mapping can be validated/torn down.
     * Map (ATTACH) and unmap (CLEANUP/DETACH) both run on the service's
     * own thread, i.e. already in this process context, so no
     * KeStackAttachProcess (and no ntifs.h) is needed. */
    PEPROCESS ServiceProcess;

    /* Doorbell (PUMP) queue: register writes the service has not yet
     * seen. Filled by VwifiBackendDoorbell at DISPATCH_LEVEL, drained by
     * a pended PUMP IRP. */
    KSPIN_LOCK Lock;
    struct vwifi_connect_regwrite Pending[VWIFI_CONNECT_PUMP_MAX];
    ULONG   PendingCount;
    PIRP    PumpIrp;                   /* the outstanding inverted call */

    /* Interrupt DPC: the service's RAISE_IRQ queues this; it runs the
     * upper half's response/rx drains, exactly like the PCI DPC. */
    KDPC    IrqDpc;

    PDEVICE_OBJECT ControlDevice;      /* \Device\vwifi-connect */
    NDIS_HANDLE    NdisDeviceHandle;
    PVOID   Adapter;                   /* PVWIFI_ADAPTER, opaque here */
    BOOLEAN Attached;

    /* Post-ATTACH refresh. GET_CAPS cannot run on the ATTACH IOCTL thread
     * (that thread IS the service's; it must return and start pumping
     * before any control request can be answered), so ATTACH queues this
     * work item and it drives GET_CAPS / SET_STA_MAC on a system thread.
     * PostAttachQueued makes it one-shot. */
    PIO_WORKITEM PostAttachWork;
    LONG         PostAttachQueued;
} VWC_BACKEND, *PVWC_BACKEND;

static PVWC_BACKEND g_backend;   /* single instance */

/* The WDI miniport driver handle from NdisMRegisterWdiMiniportDriver
 * (driver.c's DriverEntry). NdisRegisterDeviceEx needs it; driver.c
 * hands it over via VwcSetDriverHandle before any adapter is created. */
static NDIS_HANDLE g_vwcDriverHandle;

VOID VwcSetDriverHandle(_In_ NDIS_HANDLE DriverHandle)
{
    g_vwcDriverHandle = DriverHandle;
}

/* Forward decls (definitions below). */
VOID VwcCompletePump(_In_ PVWC_BACKEND be, _In_ PIRP Irp);
NTSTATUS VwcBackendCreate(_In_ NDIS_HANDLE MiniportDriverHandle,
                          _In_ PVOID Adapter, _Out_ PVOID *RegMmioVa);
VOID VwcBackendDestroy(VOID);
VOID VwcQueuePostAttach(VOID);   /* defined with the Hw* bring-up code */

/* The DPC drains the response/RX rings through the reused upper-half
 * walkers, which are declared (with the PVWIFI_ADAPTER signature) by the
 * now-included vwifi_drv.h. */

/* ------------------------------------------------------------------
 * Register access (the inline VwifiRead32/Write32 in the reused header
 * read/write Adapter->MmioVirtualAddress; the adapter-create path below
 * points that at RegKernelVa, so they just work). Doorbell writes call
 * here so the service is actively told.
 * ------------------------------------------------------------------ */
VOID VwifiBackendDoorbell(_In_ ULONG Offset, _In_ ULONG Value)
{
    PVWC_BACKEND be = g_backend;
    KIRQL irql;
    PIRP irp = NULL;

    if (!be) return;

    KeAcquireSpinLock(&be->Lock, &irql);
    if (be->PendingCount < VWIFI_CONNECT_PUMP_MAX) {
        be->Pending[be->PendingCount].offset = Offset;
        be->Pending[be->PendingCount].value  = Value;
        be->PendingCount++;
    }
    /* If a PUMP IRP is parked, complete it now with the drained batch. */
    if (be->PumpIrp) {
        irp = be->PumpIrp;
        be->PumpIrp = NULL;
    }
    KeReleaseSpinLock(&be->Lock, irql);

    if (irp) {
        /* The completion routine (below) copies Pending -> the IRP
         * output buffer under the lock and clears PendingCount. */
        VwcCompletePump(be, irp);
    }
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
    if (!be || !be->Adapter) return;
    adapter = (PVWIFI_ADAPTER)be->Adapter;

    /* Read and clear the per-ring event bits the service set via
     * RAISE_IRQ, then run the same drains the PCI MSI-X DPC runs
     * (VwifiMessageDpc), demuxing RX by op mode. */
    regs = (volatile ULONG *)be->RegKernelVa;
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

static VOID VwcRaiseIrq(_In_ PVWC_BACKEND be, _In_ ULONG vector)
{
    volatile ULONG *regs = (volatile ULONG *)be->RegKernelVa;
    /* IRQ_STATUS is RO to the driver's stack but written here to record
     * which ring fired; the real signal is the DPC. */
    InterlockedOr((volatile LONG *)&regs[VWIFI_REG_IRQ_STATUS / 4], (LONG)(1u << vector));
    KeInsertQueueDpc(&be->IrqDpc, NULL, NULL);
}

/* ------------------------------------------------------------------
 * PUMP completion: copy the pending reg-writes into the IRP's output
 * buffer and complete it. Called either from VwifiBackendDoorbell (a
 * write arrived while an IRP was parked) or from the IOCTL handler (a
 * write was already pending when the IRP arrived).
 * ------------------------------------------------------------------ */
VOID VwcCompletePump(_In_ PVWC_BACKEND be, _In_ PIRP Irp)
{
    struct vwifi_connect_pump_out *out = Irp->AssociatedIrp.SystemBuffer;
    KIRQL irql;

    KeAcquireSpinLock(&be->Lock, &irql);
    out->count = be->PendingCount;
    out->_pad  = 0;
    RtlCopyMemory(out->writes, be->Pending,
                  be->PendingCount * sizeof(be->Pending[0]));
    be->PendingCount = 0;
    KeReleaseSpinLock(&be->Lock, irql);

    Irp->IoStatus.Status = STATUS_SUCCESS;
    Irp->IoStatus.Information = sizeof(*out);
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
}

/* ------------------------------------------------------------------
 * IOCTL dispatch on the control device.
 * ------------------------------------------------------------------ */
static NTSTATUS VwcDispatchDeviceControl(_In_ PDEVICE_OBJECT Dev, _Inout_ PIRP Irp)
{
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    PVWC_BACKEND be = g_backend;
    ULONG code = sl->Parameters.DeviceIoControl.IoControlCode;
    NTSTATUS st = STATUS_INVALID_DEVICE_REQUEST;
    ULONG info = 0;
    UNREFERENCED_PARAMETER(Dev);

    switch (code) {
    case IOCTL_VWIFI_CONNECT_ATTACH: {
        struct vwifi_connect_attach_in  *in  = Irp->AssociatedIrp.SystemBuffer;
        struct vwifi_connect_attach_out *out = Irp->AssociatedIrp.SystemBuffer;
        if (sl->Parameters.DeviceIoControl.InputBufferLength < sizeof(*in) ||
            sl->Parameters.DeviceIoControl.OutputBufferLength < sizeof(*out)) {
            st = STATUS_BUFFER_TOO_SMALL; break;
        }
        /* TODO(win): validate single-attach; stash node_id/mac/flags onto
         * the adapter so VwifiHwStart's GET_CAPS / SET_STA_MAC reflect
         * them; call vwifi_set_hello_flags-equivalent on the service side
         * (the service already passes FLAG_NODE in its own hello). */

        /* Map the register page and arena into the calling (service)
         * process. MmMapLockedPagesSpecifyCache with UserMode requires we
         * be attached to, or running in, that process context — an IOCTL
         * handler runs in the caller's context, so this is valid here. */
        be->ServiceProcess = PsGetCurrentProcess();
        ObReferenceObject(be->ServiceProcess);
        /* Both regions are ordinary non-paged pool (cached). Map them to
         * user space MmCached too: a conflicting cache attribute on a
         * second mapping of the same physical pages is a bugcheck risk
         * and, on x64, buys nothing — the "register page" is RAM, not real
         * MMIO, and the IOCTL/PUMP round-trips provide the ordering. */
        be->RegUserVa = MmMapLockedPagesSpecifyCache(
            be->RegMdl, UserMode, MmCached, NULL, FALSE, NormalPagePriority);
        be->ArenaUserVa = MmMapLockedPagesSpecifyCache(
            be->ArenaMdl, UserMode, MmCached, NULL, FALSE, NormalPagePriority);
        if (!be->RegUserVa || !be->ArenaUserVa) { st = STATUS_INSUFFICIENT_RESOURCES; break; }

        RtlZeroMemory(out, sizeof(*out));
        out->reg_user_va       = (uint64_t)(ULONG_PTR)be->RegUserVa;
        out->arena_user_va     = (uint64_t)(ULONG_PTR)be->ArenaUserVa;
        out->reg_size          = VWIFI_MMIO_SIZE;
        out->arena_size        = be->ArenaSize;
        out->abi_version       = VWIFI_ABI_VERSION;
        out->transport_version = VWIFI_CONNECT_TRANSPORT_VERSION;
        if (be->Adapter)
            RtlCopyMemory(out->default_mac,
                          ((PVWIFI_ADAPTER)be->Adapter)->PermanentMac, 6);
        be->Attached = TRUE;
        info = sizeof(*out);
        st = STATUS_SUCCESS;
        /* The adapter was already brought up on default caps (OpenAdapter
         * cannot wait for the service). Now that a service is attached,
         * refresh caps and push our MAC — on a worker thread, because this
         * ATTACH thread must return and start pumping before any control
         * request it issues can be answered. One-shot. */
        VwcQueuePostAttach();
        break;
    }
    case IOCTL_VWIFI_CONNECT_PUMP: {
        KIRQL irql;
        if (sl->Parameters.DeviceIoControl.OutputBufferLength <
            sizeof(struct vwifi_connect_pump_out)) {
            st = STATUS_BUFFER_TOO_SMALL; break;
        }
        KeAcquireSpinLock(&be->Lock, &irql);
        if (be->PendingCount > 0) {
            KeReleaseSpinLock(&be->Lock, irql);
            VwcCompletePump(be, Irp);     /* already have work */
            return STATUS_SUCCESS;        /* completed in the helper */
        }
        /* Park it; VwifiBackendDoorbell completes it when a write lands. */
        IoMarkIrpPending(Irp);
        be->PumpIrp = Irp;
        KeReleaseSpinLock(&be->Lock, irql);
        /* TODO(win): set a cancel routine so a cancelled PUMP is pulled
         * out of be->PumpIrp cleanly. */
        return STATUS_PENDING;
    }
    case IOCTL_VWIFI_CONNECT_RAISE_IRQ: {
        struct vwifi_connect_irq_in *in = Irp->AssociatedIrp.SystemBuffer;
        if (sl->Parameters.DeviceIoControl.InputBufferLength < sizeof(*in)) {
            st = STATUS_BUFFER_TOO_SMALL; break;
        }
        if (in->vector < VWIFI_NUM_VECTORS)
            VwcRaiseIrq(be, in->vector);
        st = STATUS_SUCCESS;
        break;
    }
    case IOCTL_VWIFI_CONNECT_DETACH:
        /* TODO(win): indicate media disconnect, unmap user VAs, deref the
         * service process, flush any parked PUMP. */
        be->Attached = FALSE;
        st = STATUS_SUCCESS;
        break;
    }

    Irp->IoStatus.Status = st;
    Irp->IoStatus.Information = info;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return st;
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

    be = ExAllocatePool2(POOL_FLAG_NON_PAGED, sizeof(*be), VWC_TAG);
    if (!be) return STATUS_INSUFFICIENT_RESOURCES;
    g_backend = be;
    be->Adapter = Adapter;
    KeInitializeSpinLock(&be->Lock);
    KeInitializeDpc(&be->IrqDpc, VwcIrqDpc, be);

    /* Register page + ring arena, both non-paged and MDL-backed so they
     * can be mapped into the service. Arena sizing mirrors the PCI
     * driver's ring sizes (see vwifi_drv.h) plus frame buffers. */
    be->ArenaSize = VWC_ARENA_SIZE;   /* sized from the ring+buffer math */
    be->RegKernelVa   = ExAllocatePool2(POOL_FLAG_NON_PAGED, VWIFI_MMIO_SIZE, VWC_TAG);
    be->ArenaKernelVa = ExAllocatePool2(POOL_FLAG_NON_PAGED, be->ArenaSize, VWC_TAG);
    if (!be->RegKernelVa || !be->ArenaKernelVa) return STATUS_INSUFFICIENT_RESOURCES;
    be->RegMdl   = IoAllocateMdl(be->RegKernelVa, VWIFI_MMIO_SIZE, FALSE, FALSE, NULL);
    be->ArenaMdl = IoAllocateMdl(be->ArenaKernelVa, be->ArenaSize, FALSE, FALSE, NULL);
    if (!be->RegMdl || !be->ArenaMdl) return STATUS_INSUFFICIENT_RESOURCES;
    MmBuildMdlForNonPagedPool(be->RegMdl);
    MmBuildMdlForNonPagedPool(be->ArenaMdl);

    /* Publish the fixed RO registers the service/stack read before ATTACH. */
    {
        volatile ULONG *r = be->RegKernelVa;
        r[VWIFI_REG_SIGNATURE / 4]   = VWIFI_SIGNATURE;
        r[VWIFI_REG_ABI_VERSION / 4] = VWIFI_ABI_VERSION;
        r[VWIFI_REG_NUM_VECTORS / 4] = VWIFI_NUM_VECTORS;
        /* CAPS are filled by the service's GET_CAPS handling. */
    }
    *RegMmioVa = be->RegKernelVa;   /* driver.c stores this as MmioVirtualAddress */

    /* Control device for the service's IOCTLs. */
    RtlInitUnicodeString(&devName, VWIFI_CONNECT_NT_DEVICE);
    RtlInitUnicodeString(&symName, VWIFI_CONNECT_NT_SYMLINK);
    disp[IRP_MJ_CREATE]         = VwcDispatchCreateClose;
    disp[IRP_MJ_CLOSE]          = VwcDispatchCreateClose;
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
    if (st != NDIS_STATUS_SUCCESS) return st;

    /* Work item for the post-ATTACH caps refresh (needs a device object). */
    be->PostAttachWork = IoAllocateWorkItem(be->ControlDevice);
    if (!be->PostAttachWork) {
        NdisDeregisterDeviceEx(be->NdisDeviceHandle);
        be->NdisDeviceHandle = NULL;
        return STATUS_INSUFFICIENT_RESOURCES;
    }

    return STATUS_SUCCESS;
}

VOID VwcBackendDestroy(VOID)
{
    PVWC_BACKEND be = g_backend;
    if (!be) return;
    if (be->PostAttachWork) { IoFreeWorkItem(be->PostAttachWork); be->PostAttachWork = NULL; }
    if (be->NdisDeviceHandle) NdisDeregisterDeviceEx(be->NdisDeviceHandle);
    if (be->RegUserVa)   MmUnmapLockedPages(be->RegUserVa, be->RegMdl);
    if (be->ArenaUserVa) MmUnmapLockedPages(be->ArenaUserVa, be->ArenaMdl);
    if (be->RegMdl)   IoFreeMdl(be->RegMdl);
    if (be->ArenaMdl) IoFreeMdl(be->ArenaMdl);
    if (be->RegKernelVa)   ExFreePoolWithTag(be->RegKernelVa, VWC_TAG);
    if (be->ArenaKernelVa) ExFreePoolWithTag(be->ArenaKernelVa, VWC_TAG);
    if (be->ServiceProcess) ObDereferenceObject(be->ServiceProcess);
    ExFreePoolWithTag(be, VWC_TAG);
    g_backend = NULL;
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
    PVWC_BACKEND be = g_backend;
    ULONG o = *Cursor;
    NT_ASSERT(o + Len <= be->ArenaSize);
    *Offset = o;
    *Cursor = VWC_AU(o + Len);
    return (PUCHAR)be->ArenaKernelVa + o;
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

    if (!g_backend || !g_backend->ArenaKernelVa)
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
               g_backend->ArenaSize, cur);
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
    static const UCHAR kDefaultMac[6] = { 0x02, 0x76, 0x77, 0x00, 0x00, 0x01 };

    RtlZeroMemory(&Adapter->Caps, sizeof(Adapter->Caps));
    Adapter->Caps.abi_version = VWIFI_ABI_VERSION;
    Adapter->Caps.caps = VWIFI_CAP_MONITOR | VWIFI_CAP_INJECT | VWIFI_CAP_STA |
                         VWIFI_CAP_SAE_MFP | VWIFI_CAP_WPA3 |
                         VWIFI_CAP_WPA2 | VWIFI_CAP_SOFTAP;
    Adapter->Caps.supported_channels_24 = 0x3FFE;          /* channels 1..13 */
    Adapter->Caps.supported_channels_5  = 0x1FFFFFFULL;    /* 25 UNII channels */
    Adapter->Caps.max_scan_ssids = 4;
    Adapter->Caps.max_bss_entries = 64;
    RtlCopyMemory(Adapter->Caps.default_mac, kDefaultMac, 6);

    if (!(Adapter->CurrentMac[0] | Adapter->CurrentMac[1] | Adapter->CurrentMac[2] |
          Adapter->CurrentMac[3] | Adapter->CurrentMac[4] | Adapter->CurrentMac[5])) {
        RtlCopyMemory(Adapter->PermanentMac, kDefaultMac, 6);
        RtlCopyMemory(Adapter->CurrentMac,   kDefaultMac, 6);
    }
    Adapter->CapsValid = TRUE;
}

/*
 * Runs on a system worker thread after ATTACH. By now the service has
 * returned from the ATTACH IOCTL and is pumping, so control requests get
 * answered. Refresh the capability flags/channels from the live device
 * and tell it which MAC we use. Keep PermanentMac/CurrentMac as seeded —
 * only the feature set is refreshed.
 */
static VOID VwcPostAttachWorker(_In_ PDEVICE_OBJECT DeviceObject, _In_opt_ PVOID Context)
{
    PVWIFI_ADAPTER adapter = (PVWIFI_ADAPTER)Context;
    struct vwifi_caps live;
    ULONG out_len = sizeof(live);
    NDIS_STATUS st;

    UNREFERENCED_PARAMETER(DeviceObject);
    VWIFI_INFO("post-attach worker running (attached=%d started=%d)",
               g_backend ? g_backend->Attached : -1,
               adapter ? adapter->Started : -1);
    if (!g_backend || !g_backend->Attached || !adapter || !adapter->Started)
        return;

    RtlZeroMemory(&live, sizeof(live));
    st = VwifiCtrlSendSync(adapter, VWIFI_OP_GET_CAPS, NULL, 0, &live, &out_len);
    if (st == NDIS_STATUS_SUCCESS) {
        /* Take the device's feature set/channels; keep our MAC. */
        adapter->Caps.caps                 = live.caps;
        adapter->Caps.supported_channels_24 = live.supported_channels_24;
        adapter->Caps.supported_channels_5  = live.supported_channels_5;
        adapter->Caps.max_scan_ssids        = live.max_scan_ssids;
        adapter->Caps.max_bss_entries       = live.max_bss_entries;
        VWIFI_INFO("post-attach GET_CAPS ok: caps=0x%x", live.caps);
    } else {
        VWIFI_WARN("post-attach GET_CAPS failed 0x%x (keeping defaults)", st);
    }

    out_len = 0;
    (VOID)VwifiCtrlSendSync(adapter, VWIFI_OP_SET_STA_MAC,
                            adapter->CurrentMac, 6, NULL, &out_len);
    VWIFI_INFO("post-attach SET_STA_MAC pushed");

    /* Replay the operation mode the TAL asked for during bring-up. That
     * SET_OP_MODE ran before any service was attached, so it timed out and
     * OpMode is still VWIFI_MODE_IDLE even though the stack went on to create
     * the STA port (and may already have associated). While IDLE the IRQ-DPC
     * RX demux uses the generic drain, which never indicates associated-STA
     * data frames up to NDIS -- so e.g. DHCP OFFERs are dropped and the STA
     * never gets a lease. Now that the service is attached the control send
     * succeeds, OpMode becomes what the stack wanted, and RxDrainSta runs. */
    {
        LONG desired = InterlockedCompareExchange(&adapter->DesiredOpMode,
                                                  -1, -1);
        if (desired >= 0 && (ULONG)desired != adapter->OpMode) {
            NDIS_STATUS ost = VwifiSetOpMode(adapter, (ULONG)desired);
            if (ost == NDIS_STATUS_SUCCESS)
                VWIFI_INFO("post-attach op mode replayed -> %ld", desired);
            else
                VWIFI_WARN("post-attach op mode replay to %ld failed 0x%x",
                           desired, ost);
        }
    }
}

/* Queue the post-attach refresh once, from the ATTACH IOCTL handler. */
VOID VwcQueuePostAttach(VOID)
{
    PVWC_BACKEND be = g_backend;
    if (!be || !be->Adapter || !be->PostAttachWork) return;
    if (InterlockedCompareExchange(&be->PostAttachQueued, 1, 0) != 0) return;
    IoQueueWorkItem(be->PostAttachWork, VwcPostAttachWorker,
                    DelayedWorkQueue, be->Adapter);
}

NDIS_STATUS VwifiHwStart(_Inout_ PVWIFI_ADAPTER Adapter)
{
    NDIS_STATUS status;
    BOOLEAN     haveService;

    if (Adapter->Started)
        return NDIS_STATUS_SUCCESS;

    status = VwifiRingsAllocate(Adapter);
    if (status != NDIS_STATUS_SUCCESS) return status;
    VwifiRingsProgramMmio(Adapter);
    VwifiRingsArmCtrlRsp(Adapter);
    VwifiRingsPostRxBuffers(Adapter);

    status = VwifiRxNblPoolCreate(Adapter);
    if (status != NDIS_STATUS_SUCCESS) goto fail_rings;
    status = VwifiScanTaskCreate(Adapter);
    if (status != NDIS_STATUS_SUCCESS) goto fail_nbl;
    status = VwifiConnectTaskCreate(Adapter);
    if (status != NDIS_STATUS_SUCCESS) goto fail_scan;

    /* Enable the device. These register writes travel the PUMP path to
     * the service (via the VwifiWrite32 hook); they are queued harmlessly
     * if no service is attached yet. */
    VwifiWrite32(Adapter, VWIFI_REG_IRQ_MASK, 0);
    VwifiWrite32(Adapter, VWIFI_REG_CTRL,
                 VWIFI_CTRL_ENABLE | VWIFI_CTRL_IRQ_ENABLE | VWIFI_CTRL_RX_80211);

    /*
     * Unlike the PCI driver, the "device" here is a userspace service that
     * may not be running when the adapter starts. Do not hard-depend on it:
     * if it is attached, query the live caps now; otherwise bring the
     * adapter up on seeded defaults (media-disconnected) and let
     * VwcPostAttachWorker refresh once the service attaches. Either way
     * OpenAdapter succeeds and the adapter stays loaded.
     */
    haveService = (g_backend && g_backend->Attached);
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
    VWIFI_INFO("software adapter started");
    return NDIS_STATUS_SUCCESS;

fail_scan:
    VwifiScanTaskDestroy(Adapter);
fail_nbl:
    VwifiRxNblPoolDestroy(Adapter);
fail_rings:
    VwifiRingsFree(Adapter);
    return status;
}

VOID VwifiHwStop(_Inout_ PVWIFI_ADAPTER Adapter)
{
    if (!Adapter->Started)
        return;
    Adapter->Started = FALSE;

    VwifiHeartbeatStop(Adapter);
    if (Adapter->MmioVirtualAddress) {
        VwifiWrite32(Adapter, VWIFI_REG_CTRL, 0);
        VwifiWrite32(Adapter, VWIFI_REG_RESET, 1);
    }
    VwifiConnectTaskDestroy(Adapter);
    VwifiScanTaskDestroy(Adapter);
    VwifiRxNblPoolDestroy(Adapter);
    VwifiRingsFree(Adapter);
}

VOID VwifiHwShutdown(_Inout_ PVWIFI_ADAPTER Adapter)
{
    VwifiHwStop(Adapter);
    VwcBackendDestroy();            /* frees the arena + control device */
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
