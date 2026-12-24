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

#include <ntddk.h>
#include <ndis.h>

#include "vwifi_abi.h"
#include "vwifi_connect_transport.h"

#define VWC_TAG  'CfWv'   /* 'vWfC' in WinDbg */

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

    /* The service process, so the mappings can be torn down on detach. */
    PEPROCESS ServiceProcess;
    KAPC_STATE ApcState;               /* for Mm* that need to be attached */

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
} VWC_BACKEND, *PVWC_BACKEND;

static PVWC_BACKEND g_backend;   /* single instance */

/* Forward decls (definitions below). */
VOID VwcCompletePump(_In_ PVWC_BACKEND be, _In_ PIRP Irp);

/* Upper-half entry points we call from the DPC (declared in the reused
 * vwifi_drv.h; prototyped here to avoid pulling the whole header into a
 * file that does not need dot11wdi.h). */
VOID VwifiCtrlRspDrain(PVOID Adapter);
VOID VwifiRxDrain(PVOID Adapter);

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
    PVWC_BACKEND be = Ctx;
    UNREFERENCED_PARAMETER(Dpc); UNREFERENCED_PARAMETER(A1); UNREFERENCED_PARAMETER(A2);
    if (!be || !be->Adapter) return;
    /* Same work the PCI DPC does: hand the stack whatever the device
     * queued on the response and RX rings. */
    VwifiCtrlRspDrain(be->Adapter);
    VwifiRxDrain(be->Adapter);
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
        be->RegUserVa = MmMapLockedPagesSpecifyCache(
            be->RegMdl, UserMode, MmNonCached, NULL, FALSE, NormalPagePriority);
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
        /* TODO(win): out->default_mac = the adapter's permanent MAC. */
        be->Attached = TRUE;
        info = sizeof(*out);
        st = STATUS_SUCCESS;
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
    be->ArenaSize = 256 * 1024;   /* TODO(win): size from the ring+buf math */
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

    return STATUS_SUCCESS;
}

VOID VwcBackendDestroy(VOID)
{
    PVWC_BACKEND be = g_backend;
    if (!be) return;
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
