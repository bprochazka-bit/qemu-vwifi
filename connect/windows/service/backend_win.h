/*
 * vwifi-connect (Windows) service — backend state
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The service-side implementation of struct vwifi_backend_ops
 * (devices/vwifi/src/vwifi_backend.h). It adapts the portable device
 * core to: the driver's shared ring arena (DMA), the driver's IOCTL
 * channel (interrupts), a TCP socket (the medium), a Win32 waitable
 * timer, and stderr (logging).
 */

#ifndef VWIFI_CONNECT_BACKEND_WIN_H
#define VWIFI_CONNECT_BACKEND_WIN_H

#include <winsock2.h>
#include <windows.h>
#include <stdbool.h>

#include "vwifi_backend.h"
#include "vwifi_device.h"

struct win_backend {
    /* Driver transport. */
    HANDLE   driver;             /* \\.\vwifi-connect handle */
    HANDLE   irq_event;          /* completion of our RAISE_IRQ calls */
    uint8_t *arena;              /* mapped ring arena (user VA) */
    size_t   arena_size;
    volatile uint32_t *regs;     /* mapped register page (user VA) */

    /* Medium uplink. */
    SOCKET   sock;               /* TCP connection to vwifi-medium */

    /* Core single-threading: every entry into the device core is held
     * under this lock, because the RX, PUMP and timer threads all drive
     * the same single-threaded vwifi_dev. */
    CRITICAL_SECTION lock;

    /* One-shot timer the core arms via timer_mod(). */
    HANDLE   timer;              /* waitable timer */
    HANDLE   timer_thread;
    volatile LONG running;

    /* Back-reference so the timer thread can drive the core. */
    struct vwifi_dev *dev;

    bool verbose;
};

/* Fill `ops` with the Windows backend ops. */
/* One IOCTL on the overlapped driver handle, waited for on the caller's
 * own event. Every thread needs its own: with none, Windows signals the
 * handle itself, and the parked PUMP and a RAISE_IRQ wake each other. */
bool win_ioctl(HANDLE driver, HANDLE event, DWORD code,
               void *in, DWORD in_len, void *out, DWORD out_len, DWORD *got);

void win_backend_ops(struct vwifi_backend_ops *ops);

/* Start/stop the timer servicing thread (needs be->dev set first). */
bool win_backend_start_timer(struct win_backend *be);
void win_backend_stop_timer(struct win_backend *be);

#endif /* VWIFI_CONNECT_BACKEND_WIN_H */
