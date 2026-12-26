/*
 * vwifi — hardware.c
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * PCI resource parsing, MMIO mapping, MSI-X interrupt setup,
 * device reset, and top-level enable/disable sequence.
 */

#include "vwifi_drv.h"

MINIPORT_MESSAGE_INTERRUPT    VwifiMessageIsr;
MINIPORT_MESSAGE_INTERRUPT_DPC VwifiMessageDpc;
MINIPORT_ISR                  VwifiLineIsr;
MINIPORT_INTERRUPT_DPC        VwifiLineDpc;

/* ============================================================
 * Parse the assigned PCI resources list to find BAR0 (MMIO).
 * ============================================================ */
static NDIS_STATUS
VwifiParseResources(
    _Inout_ PVWIFI_ADAPTER Adapter,
    _In_ PCM_PARTIAL_RESOURCE_LIST List)
{
    ULONG i;
    BOOLEAN found_mmio = FALSE;

    for (i = 0; i < List->Count; i++) {
        PCM_PARTIAL_RESOURCE_DESCRIPTOR d = &List->PartialDescriptors[i];
        switch (d->Type) {
        case CmResourceTypeMemory:
            if (!found_mmio) {
                Adapter->MmioPhysicalAddress = d->u.Memory.Start;
                Adapter->MmioLength          = d->u.Memory.Length;
                found_mmio = TRUE;
                VWIFI_INFO("BAR0 mmio phys=0x%llx len=%u",
                           Adapter->MmioPhysicalAddress.QuadPart,
                           Adapter->MmioLength);
            }
            break;
        default:
            /* MSI-X table/PBA, interrupt messages — NDIS handles
             * these via NdisMRegisterInterruptEx below. */
            break;
        }
    }

    if (!found_mmio || Adapter->MmioLength < VWIFI_MMIO_SIZE) {
        VWIFI_ERR("BAR0 missing or too small");
        return NDIS_STATUS_RESOURCE_CONFLICT;
    }
    return NDIS_STATUS_SUCCESS;
}

/* ============================================================
 * MSI-X ISR / DPC
 *
 * The ISR runs at DEVICE IRQL; it should be short. We check the
 * per-vector status bit and schedule the DPC, which will drain
 * ctrl-rsp and rx rings.
 * ============================================================ */
/* Mask or unmask one vector.
 *
 * The register holds every vector's bit, and ISRs and DPCs for different
 * vectors run at once on different processors, so a plain
 * read-modify-write can put back a bit another one has just changed --
 * and a vector left masked is dead. The intended value lives in memory,
 * changed atomically; whoever writes it out checks that it is still
 * current, so the last write is always the right one. */
static VOID
VwifiIrqMaskVector(_Inout_ PVWIFI_ADAPTER Adapter, _In_ ULONG Vector,
                   _In_ BOOLEAN Mask)
{
    LONG now;

    if (Mask) {
        (VOID)InterlockedOr(&Adapter->IrqMask, (LONG)(1u << Vector));
    } else {
        (VOID)InterlockedAnd(&Adapter->IrqMask, (LONG)~(1u << Vector));
    }
    do {
        now = Adapter->IrqMask;
        VwifiWrite32(Adapter, VWIFI_REG_IRQ_MASK, (ULONG)now);
    } while (now != Adapter->IrqMask);
}

/* Has the device filled a slot this vector's drain has not seen? */
static BOOLEAN
VwifiVectorHasWork(_In_ PVWIFI_ADAPTER Adapter, _In_ ULONG Vector)
{
    if (Vector == VWIFI_VEC_CTRL_RSP) {
        PVWIFI_RING r = &Adapter->CtrlRspRing;
        volatile struct vwifi_ctrl_rsp_desc *d = r->VirtualAddress;

        return (d && !(d[r->NextIndex & r->Mask].flags & VWIFI_DESC_F_OWN))
                   ? TRUE : FALSE;
    }
    if (Vector == VWIFI_VEC_RX) {
        PVWIFI_RING r = &Adapter->RxRing;
        volatile struct vwifi_rx_desc *d = r->VirtualAddress;

        /* With every slot out, the next one is un-armed because the
         * component has it, not because there is a frame in it. */
        if (Adapter->RxOutstanding >= (LONG)(r->NumDescs - 1)) return FALSE;
        return (d && !(d[r->NextIndex & r->Mask].flags & VWIFI_DESC_F_OWN))
                   ? TRUE : FALSE;
    }
    return FALSE;
}

_Use_decl_annotations_
BOOLEAN
VwifiMessageIsr(
    NDIS_HANDLE MiniportInterruptContext,
    ULONG MessageId,
    PBOOLEAN QueueDefaultInterruptDpc,
    PULONG TargetProcessors)
{
    PVWIFI_ADAPTER adapter = (PVWIFI_ADAPTER)MiniportInterruptContext;
    ULONG irq_status;

    UNREFERENCED_PARAMETER(TargetProcessors);

    if (MessageId >= VWIFI_NUM_VECTORS) {
        *QueueDefaultInterruptDpc = FALSE;
        return FALSE;
    }

    /* Read & check which vectors are pending. */
    irq_status = VwifiRead32(adapter, VWIFI_REG_IRQ_STATUS);
    if (!(irq_status & (1u << MessageId))) {
        *QueueDefaultInterruptDpc = FALSE;
        return FALSE;
    }

    /* Mask this vector until the DPC has serviced it — avoids
     * IRQ storms while the DPC is still running. */
    VwifiIrqMaskVector(adapter, MessageId, TRUE);

    *QueueDefaultInterruptDpc = TRUE;
    return TRUE;
}

/* ============================================================
 * Line-based ISR/DPC — present only so registration can succeed.
 *
 * NdisMRegisterInterruptEx wants InterruptHandler filled in whether or
 * not we intend to run on a line interrupt, and NDIS decides which kind
 * we get. This claims nothing: the device is not enabled until
 * VwifiHwStart has confirmed we were given message-based interrupts, so
 * if these ever run the interrupt belongs to somebody else on a shared
 * line.
 *
 * Claiming it would be worse than useless. vwifi-virt has no working
 * INTx path -- it asserts the line and has no means to lower it -- so
 * returning TRUE here would turn a dead device into a storm.
 * ============================================================ */
_Use_decl_annotations_
BOOLEAN
VwifiLineIsr(
    NDIS_HANDLE MiniportInterruptContext,
    PBOOLEAN     QueueDefaultInterruptDpc,
    PULONG       TargetProcessors)
{
    UNREFERENCED_PARAMETER(MiniportInterruptContext);
    UNREFERENCED_PARAMETER(TargetProcessors);

    *QueueDefaultInterruptDpc = FALSE;
    return FALSE;   /* not ours */
}

_Use_decl_annotations_
VOID
VwifiLineDpc(
    NDIS_HANDLE MiniportInterruptContext,
    PVOID       MiniportDpcContext,
    PVOID       ReceiveThrottleParameters,
    PVOID       NdisReserved2)
{
    UNREFERENCED_PARAMETER(MiniportInterruptContext);
    UNREFERENCED_PARAMETER(MiniportDpcContext);
    UNREFERENCED_PARAMETER(ReceiveThrottleParameters);
    UNREFERENCED_PARAMETER(NdisReserved2);
}

_Use_decl_annotations_
VOID
VwifiMessageDpc(
    NDIS_HANDLE MiniportInterruptContext,
    ULONG MessageId,
    PVOID MiniportDpcContext,
    PULONG NdisReserved1,
    PULONG NdisReserved2)
{
    PVWIFI_ADAPTER adapter = (PVWIFI_ADAPTER)MiniportInterruptContext;
    LONG seen;

    UNREFERENCED_PARAMETER(MiniportDpcContext);
    UNREFERENCED_PARAMETER(NdisReserved1);
    UNREFERENCED_PARAMETER(NdisReserved2);

    if (MessageId >= VWIFI_NUM_VECTORS) return;

    /* One DPC per vector. The rings have one reader; if a DPC for this
     * vector is already running, it will see the count and go again. */
    if (InterlockedIncrement(&adapter->DpcPending[MessageId]) != 1) return;

again:
    seen = adapter->DpcPending[MessageId];

    switch (MessageId) {
    case VWIFI_VEC_CTRL_RSP:
        VwifiCtrlRspDrain(adapter);
        break;
    case VWIFI_VEC_RX:
        if (adapter->OpMode == VWIFI_MODE_MONITOR) {
            VwifiRxDrainMonitor(adapter);
        } else if (adapter->OpMode == VWIFI_MODE_STA) {
            VwifiRxDrainSta(adapter);
        } else {
            VwifiRxDrain(adapter);
        }
        break;
    case VWIFI_VEC_TX_COMPLETE:
        /* Phase 1: no separate TX completion processing; the TX
         * ring's OWN bit is the only signal and we reclaim lazily. */
        break;
    case VWIFI_VEC_EVENT:
        /* Link-state changes etc. come through ctrl-rsp as EV_*
         * events today; this vector is reserved. */
        break;
    default:
        break;
    }

    /* Unmask, THEN look again.
     *
     * The device discards an interrupt raised while its vector is
     * masked; it does not hold it. Anything posted between the drain's
     * last look and this write has therefore announced itself to nobody
     * and would sit in the ring until the next frame happened along.
     * Measured on a WPA2 connect: indicating message 1 sends message 2
     * from inside this DPC, the AP's message 3 was back before it ended,
     * and was not seen until the next attempt nineteen seconds later. */
    VwifiIrqMaskVector(adapter, MessageId, FALSE);
    KeMemoryBarrier();
    if (VwifiVectorHasWork(adapter, MessageId)) {
        VwifiIrqMaskVector(adapter, MessageId, TRUE);
        goto again;
    }
    if (InterlockedExchangeAdd(&adapter->DpcPending[MessageId], -seen)
            != seen) {
        goto again;
    }
}

/* ============================================================
 * Bring-up is in two halves, and the split is not cosmetic.
 *
 * VwifiHwInitialize runs inside MiniportWdiAllocateAdapter. At that
 * point the adapter is NOT yet a registered NDIS miniport: we are
 * filling in the registration attributes that the WLAN component will
 * apply *after* we return. So nothing here may call an NDIS routine
 * that needs a registered adapter.
 *
 * VwifiHwStart runs from MiniportWdiOpenAdapter, by which time the
 * attributes are live. Everything that touches NDIS-managed
 * resources — DMA rings, NBL pools, interrupts — belongs there.
 *
 * Note that the split alone did not fix the ring allocation: a
 * 1536-byte NdisMAllocateSharedMemory still returned
 * NDIS_STATUS_RESOURCES from OpenAdapter on an idle machine. The rings
 * now come from the PDO's own DMA adapter instead; see the header
 * comment on VwifiDmaAlloc in rings.c.
 * ============================================================ */

/* ============================================================
 * The PDO's DMA adapter.
 *
 * IoGetDmaAdapter and PutDmaAdapter are both PASSIVE_LEVEL-only, which
 * OpenAdapter/CloseAdapter satisfy. Every common buffer taken from this
 * adapter must be freed before it is put back, so the release below is
 * ordered after VwifiRingsFree in both the failure path and HwStop.
 * ============================================================ */
static NDIS_STATUS
VwifiDmaAdapterAcquire(_Inout_ PVWIFI_ADAPTER Adapter)
{
    DEVICE_DESCRIPTION desc = { 0 };
    PDEVICE_OBJECT     pdo  = NULL;
    ULONG              map_registers = 0;

    if (Adapter->DmaAdapter) {
        return NDIS_STATUS_SUCCESS;
    }

    NdisMGetDeviceProperty(Adapter->MiniportAdapterHandle,
                           &pdo, NULL, NULL, NULL, NULL);
    if (!pdo) {
        VWIFI_ERR("NdisMGetDeviceProperty returned no PDO");
        return NDIS_STATUS_RESOURCES;
    }

    /* VERSION1 rather than VERSION: Dma64BitAddresses is only honoured
     * from version 1 on, and the ring ABI carries 64-bit addresses. */
    desc.Version           = DEVICE_DESCRIPTION_VERSION1;
    desc.Master            = TRUE;
    desc.ScatterGather     = TRUE;
    desc.Dma64BitAddresses = TRUE;
    desc.InterfaceType     = PCIBus;
    /* Only sizes the map-register grant, which we never draw on: every
     * allocation here is a common buffer, and AllocateCommonBuffer is
     * not bounded by MaximumLength. Set to the largest region we ask
     * for so the number is at least meaningful. */
    desc.MaximumLength     = VWIFI_RX_RING_SIZE * VWIFI_RX_BUFFER_SIZE;

    Adapter->DmaAdapter = IoGetDmaAdapter(pdo, &desc, &map_registers);
    if (!Adapter->DmaAdapter) {
        VWIFI_ERR("IoGetDmaAdapter failed");
        return NDIS_STATUS_RESOURCES;
    }
    Adapter->DmaMapRegisters = map_registers;

    VWIFI_INFO("DMA adapter acquired, %u map registers", map_registers);
    return NDIS_STATUS_SUCCESS;
}

static VOID
VwifiDmaAdapterRelease(_Inout_ PVWIFI_ADAPTER Adapter)
{
    if (Adapter->DmaAdapter) {
        Adapter->DmaAdapter->DmaOperations->PutDmaAdapter(
            Adapter->DmaAdapter);
        Adapter->DmaAdapter      = NULL;
        Adapter->DmaMapRegisters = 0;
    }
}

NDIS_STATUS
VwifiHwInitialize(
    _Inout_ PVWIFI_ADAPTER Adapter,
    _In_ PNDIS_MINIPORT_INIT_PARAMETERS InitParams)
{
    NDIS_STATUS status;
    ULONG caps, sig, ver;

    status = VwifiParseResources(Adapter,
                                 InitParams->AllocatedResources);
    if (status != NDIS_STATUS_SUCCESS) return status;

    /* Map BAR0 — MmNonCached because it's MMIO. MmMapIoSpace is a
     * memory-manager call, not an NDIS one, so it is safe this early. */
    Adapter->MmioVirtualAddress = MmMapIoSpace(
        Adapter->MmioPhysicalAddress, Adapter->MmioLength, MmNonCached);
    if (!Adapter->MmioVirtualAddress) {
        VWIFI_ERR("MmMapIoSpace BAR0 failed");
        return NDIS_STATUS_RESOURCES;
    }

    /* Verify signature and ABI version. Doing this here means a wrong
     * or mismatched device is rejected before the WLAN component has
     * committed to us. */
    sig = VwifiRead32(Adapter, VWIFI_REG_SIGNATURE);
    ver = VwifiRead32(Adapter, VWIFI_REG_ABI_VERSION);
    caps = VwifiRead32(Adapter, VWIFI_REG_CAPS);
    VWIFI_INFO("device signature=0x%08x abi_version=%u caps=0x%08x",
               sig, ver, caps);
    if (sig != VWIFI_SIGNATURE) {
        VWIFI_ERR("signature mismatch — wrong device?");
        status = NDIS_STATUS_NOT_SUPPORTED;
        goto fail_mmio;
    }
    if (ver != VWIFI_ABI_VERSION) {
        VWIFI_ERR("ABI version mismatch: device=%u driver=%u",
                  ver, VWIFI_ABI_VERSION);
        status = NDIS_STATUS_NOT_SUPPORTED;
        goto fail_mmio;
    }

    /* Assert reset to start from a known state. */
    VwifiWrite32(Adapter, VWIFI_REG_RESET, 1);

    VWIFI_INFO("hardware probed; rings deferred to OpenAdapter");
    return NDIS_STATUS_SUCCESS;

fail_mmio:
    MmUnmapIoSpace(Adapter->MmioVirtualAddress, Adapter->MmioLength);
    Adapter->MmioVirtualAddress = NULL;
    return status;
}

/* ============================================================
 * VwifiHwStart — called from MiniportWdiOpenAdapter, once the
 * registration attributes are in effect.
 * ============================================================ */
NDIS_STATUS
VwifiHwStart(_Inout_ PVWIFI_ADAPTER Adapter)
{
    NDIS_STATUS status;
    NDIS_MINIPORT_INTERRUPT_CHARACTERISTICS irq_chars = { 0 };

    if (Adapter->Started) {
        return NDIS_STATUS_SUCCESS;
    }

    /* The rings are common buffers, so the DMA adapter has to exist
     * before anything tries to allocate one. */
    status = VwifiDmaAdapterAcquire(Adapter);
    if (status != NDIS_STATUS_SUCCESS) return status;

    /* Allocate and program the four rings. */
    status = VwifiRingsAllocate(Adapter);
    if (status != NDIS_STATUS_SUCCESS) goto fail_dma;
    VwifiRingsProgramMmio(Adapter);
    VwifiRingsArmCtrlRsp(Adapter);
    VwifiRingsPostRxBuffers(Adapter);

    /* RX NBL pool for monitor-mode indications. */
    status = VwifiRxNblPoolCreate(Adapter);
    if (status != NDIS_STATUS_SUCCESS) goto fail_rings;

    /* Phase 2 scan task state. */
    status = VwifiScanTaskCreate(Adapter);
    if (status != NDIS_STATUS_SUCCESS) goto fail_nbl;

    /* Phase 3 connect task state. */
    status = VwifiConnectTaskCreate(Adapter);
    if (status != NDIS_STATUS_SUCCESS) goto fail_scan;

    /* Connect MSI-X interrupts. NDIS walks the resource list to find
     * the message table and wires up the callbacks.
     *
     * MsiSupported = TRUE is not optional and not a hint about the
     * hardware: it is the request. Leave it FALSE and NDIS connects a
     * line-based interrupt no matter what the device offers or what the
     * INF granted. Both halves are needed -- the INF's MSISupported key
     * is what makes Windows assign MSI-X resources in the first place,
     * and this is what makes NDIS connect them as messages. */
    irq_chars.Header.Type     = NDIS_OBJECT_TYPE_MINIPORT_INTERRUPT;
    irq_chars.Header.Revision = NDIS_MINIPORT_INTERRUPT_REVISION_1;
    irq_chars.Header.Size     = NDIS_SIZEOF_MINIPORT_INTERRUPT_CHARACTERISTICS_REVISION_1;
    irq_chars.InterruptHandler           = VwifiLineIsr;
    irq_chars.InterruptDpcHandler        = VwifiLineDpc;
    irq_chars.MsiSupported               = TRUE;
    irq_chars.MsiSyncWithAllMessages     = TRUE;
    irq_chars.MessageInterruptHandler    = VwifiMessageIsr;
    irq_chars.MessageInterruptDpcHandler = VwifiMessageDpc;

    status = NdisMRegisterInterruptEx(
        Adapter->MiniportAdapterHandle, Adapter, &irq_chars,
        &Adapter->InterruptHandle);
    if (status != NDIS_STATUS_SUCCESS) {
        VWIFI_ERR("NdisMRegisterInterruptEx failed 0x%x", status);
        goto fail_connect;
    }
    Adapter->MessageInfo = irq_chars.MessageInfoTable;

    /* Refuse to run on a line interrupt.
     *
     * This is a hard stop and not a degraded mode. vwifi-virt asserts
     * INTx and has no way to lower it -- its interrupt status is
     * cleared by a ring-head MMIO write, which the assert path never
     * sees -- so enabling the device on a line interrupt storms the
     * host and freezes the whole VM on the first control response, with
     * no bugcheck and no dump to explain it. Failing here turns that
     * into a Code 10 with a line in the log saying why. */
    if (irq_chars.InterruptType != NDIS_CONNECT_MESSAGE_BASED) {
        VWIFI_ERR("got a line-based interrupt (type %u), not MSI-X. "
                  "Refusing to enable the device: this build of "
                  "vwifi-virt cannot deliver INTx and would hang the VM.",
                  irq_chars.InterruptType);
        VWIFI_ERR("  cause: the installed INF has no MSISupported key "
                  "under Interrupt Management. Reinstall the package "
                  "built from inf\\vwifi.inx at this revision or later.");
        status = NDIS_STATUS_RESOURCE_CONFLICT;
        goto fail_irq;
    }
    VWIFI_INFO("MSI-X connected, %u messages",
               Adapter->MessageInfo ? Adapter->MessageInfo->MessageCount : 0);

    /* Enable device: IRQs + ring processing. */
    InterlockedExchange(&Adapter->IrqMask, 0);
    VwifiWrite32(Adapter, VWIFI_REG_IRQ_MASK, 0);
    /* VWIFI_CTRL_RX_80211: see the flag's definition in the ABI header.
     * This driver is a WDI miniport and the component works in 802.11
     * MPDUs in both directions, so the device must not convert received
     * frames to 802.3 on our behalf. */
    VwifiWrite32(Adapter, VWIFI_REG_CTRL,
                 VWIFI_CTRL_ENABLE | VWIFI_CTRL_IRQ_ENABLE |
                 VWIFI_CTRL_RX_80211);

    /* GET_CAPS synchronously. Gives us the default MAC and feature
     * bits. This is the first round trip over the rings, so it is also
     * the first proof the device is answering at all. */
    {
        ULONG out_len = sizeof(Adapter->Caps);
        status = VwifiCtrlSendSync(Adapter, VWIFI_OP_GET_CAPS,
                                   NULL, 0,
                                   &Adapter->Caps, &out_len);
        if (status != NDIS_STATUS_SUCCESS) {
            VWIFI_ERR("GET_CAPS failed 0x%x — is the medium hub running?",
                      status);
            goto fail_irq;
        }
        Adapter->CapsValid = TRUE;
        RtlCopyMemory(Adapter->PermanentMac, Adapter->Caps.default_mac, 6);
        RtlCopyMemory(Adapter->CurrentMac,   Adapter->Caps.default_mac, 6);
        VWIFI_INFO("device caps=0x%08x mac=%02x:%02x:%02x:%02x:%02x:%02x",
                   Adapter->Caps.caps,
                   Adapter->CurrentMac[0], Adapter->CurrentMac[1],
                   Adapter->CurrentMac[2], Adapter->CurrentMac[3],
                   Adapter->CurrentMac[4], Adapter->CurrentMac[5]);
    }

    /* Push our MAC to the device so it stamps TX frames correctly. */
    {
        ULONG out_len = 0;
        (void)VwifiCtrlSendSync(Adapter, VWIFI_OP_SET_STA_MAC,
                                Adapter->CurrentMac, 6, NULL, &out_len);
    }

    Adapter->Started = TRUE;

    /* Last, and its failure is not this function's failure: the
     * heartbeat is a diagnostic, and an adapter that works without a
     * trace line every eight seconds is still an adapter that works. */
    (VOID)VwifiHeartbeatStart(Adapter);

    VWIFI_INFO("adapter started");
    return NDIS_STATUS_SUCCESS;

fail_irq:
    NdisMDeregisterInterruptEx(Adapter->InterruptHandle);
    Adapter->InterruptHandle = NULL;
fail_connect:
    VwifiConnectTaskDestroy(Adapter);
fail_scan:
    VwifiScanTaskDestroy(Adapter);
fail_nbl:
    VwifiRxNblPoolDestroy(Adapter);
fail_rings:
    VwifiRingsFree(Adapter);
fail_dma:
    VwifiDmaAdapterRelease(Adapter);
    return status;
}

/* ============================================================
 * VwifiHwStop — the mirror of VwifiHwStart, from CloseAdapter.
 * Leaves the MMIO mapping alone; that belongs to Initialize.
 * ============================================================ */
VOID
VwifiHwStop(_Inout_ PVWIFI_ADAPTER Adapter)
{
    if (!Adapter->Started) {
        return;
    }
    Adapter->Started = FALSE;

    /* First: the beat reads adapter state that everything below is
     * about to tear down. */
    VwifiHeartbeatStop(Adapter);

    if (Adapter->MmioVirtualAddress) {
        VwifiWrite32(Adapter, VWIFI_REG_CTRL, 0);
        VwifiWrite32(Adapter, VWIFI_REG_RESET, 1);
    }

    if (Adapter->InterruptHandle) {
        NdisMDeregisterInterruptEx(Adapter->InterruptHandle);
        Adapter->InterruptHandle = NULL;
    }

    VwifiConnectTaskDestroy(Adapter);
    VwifiScanTaskDestroy(Adapter);
    VwifiRxNblPoolDestroy(Adapter);
    VwifiRingsFree(Adapter);

    /* Strictly after VwifiRingsFree -- FreeCommonBuffer needs the
     * adapter it came from. */
    VwifiDmaAdapterRelease(Adapter);
}

/* ============================================================
 * VwifiHwShutdown
 * ============================================================ */
VOID
VwifiHwShutdown(_Inout_ PVWIFI_ADAPTER Adapter)
{
    /* Safe whether or not OpenAdapter ever ran: HwStop is a no-op when
     * the adapter was never started, which is exactly the path taken
     * when AllocateAdapter succeeded but the start failed. */
    VwifiHwStop(Adapter);

    if (Adapter->MmioVirtualAddress) {
        MmUnmapIoSpace(Adapter->MmioVirtualAddress, Adapter->MmioLength);
        Adapter->MmioVirtualAddress = NULL;
    }
}

/* ============================================================
 * VwifiHwReset
 * ============================================================ */
NDIS_STATUS
VwifiHwReset(_Inout_ PVWIFI_ADAPTER Adapter)
{
    VWIFI_INFO("HwReset");
    VwifiWrite32(Adapter, VWIFI_REG_RESET, 1);
    /* Re-enable. Rings' base addresses are still valid — the
     * device zeros only the status bits, not the ring MMIO regs. */
    VwifiRingsProgramMmio(Adapter);
    VwifiRingsArmCtrlRsp(Adapter);
    VwifiRingsPostRxBuffers(Adapter);
    /* VWIFI_CTRL_RX_80211: see the flag's definition in the ABI header.
     * This driver is a WDI miniport and the component works in 802.11
     * MPDUs in both directions, so the device must not convert received
     * frames to 802.3 on our behalf. */
    VwifiWrite32(Adapter, VWIFI_REG_CTRL,
                 VWIFI_CTRL_ENABLE | VWIFI_CTRL_IRQ_ENABLE |
                 VWIFI_CTRL_RX_80211);
    return NDIS_STATUS_SUCCESS;
}
