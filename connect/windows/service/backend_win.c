/*
 * vwifi-connect (Windows) service — backend implementation
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * See backend_win.h. This is the service half of the one-to-one mapping
 * described in ../vwifi_connect_transport.h: DMA becomes memcpy within
 * the shared arena, raise_irq becomes an IOCTL, medium_send becomes a
 * socket write.
 */

#include "backend_win.h"
#include "vwifi_connect_transport.h"

#include <stdio.h>
#include <stdarg.h>

/* ---- DMA: the "guest RAM" is the shared ring arena ---- */

static int win_dma_read(void *vbe, uint64_t gpa, void *buf, size_t len)
{
    struct win_backend *be = vbe;
    if (gpa + len > be->arena_size || gpa + len < gpa)
        return -1;
    memcpy(buf, be->arena + gpa, len);
    return 0;
}

static int win_dma_write(void *vbe, uint64_t gpa, const void *buf, size_t len)
{
    struct win_backend *be = vbe;
    if (gpa + len > be->arena_size || gpa + len < gpa)
        return -1;
    memcpy(be->arena + gpa, buf, len);
    return 0;
}

/* ---- Driver calls ---- */

bool win_ioctl(HANDLE driver, HANDLE event, DWORD code,
               void *in, DWORD in_len, void *out, DWORD out_len, DWORD *got)
{
    OVERLAPPED ov;
    DWORD n = 0;

    memset(&ov, 0, sizeof(ov));
    ov.hEvent = event;
    if (!DeviceIoControl(driver, code, in, in_len, out, out_len, NULL, &ov) &&
        GetLastError() != ERROR_IO_PENDING)
        return false;
    if (!GetOverlappedResult(driver, &ov, &n, TRUE))
        return false;
    if (got) *got = n;
    return true;
}

/* ---- Interrupt: ask the driver to assert a vector ---- */

static void win_raise_irq(void *vbe, unsigned vec)
{
    struct win_backend *be = vbe;
    struct vwifi_connect_irq_in in = { .vector = (uint32_t)vec };
    /* Non-blocking from the device's point of view: the driver sets the
     * IRQ_STATUS bit and queues its DPC, then completes immediately. */
    (void)win_ioctl(be->driver, be->irq_event, IOCTL_VWIFI_CONNECT_RAISE_IRQ,
                    &in, sizeof(in), NULL, 0, NULL);
}

/* ---- Medium: write framed bytes to the hub socket ---- */

static int win_medium_send(void *vbe, const void *buf, size_t len)
{
    struct win_backend *be = vbe;
    const char *p = buf;
    size_t done = 0;
    if (be->sock == INVALID_SOCKET)
        return -1;
    while (done < len) {
        int n = send(be->sock, p + done, (int)(len - done), 0);
        if (n == SOCKET_ERROR) {
            if (WSAGetLastError() == WSAEWOULDBLOCK) { Sleep(0); continue; }
            return -1;
        }
        done += (size_t)n;
    }
    return 0;
}

/* ---- Logging ---- */

static void win_log(void *vbe, const struct vwifi_dev *dev,
                    enum vwifi_log_level level, const char *fmt, va_list ap)
{
    struct win_backend *be = vbe;
    const char *tag = level == VWIFI_LOG_ERR  ? "ERR"  :
                      level == VWIFI_LOG_WARN ? "WARN" :
                      level == VWIFI_LOG_INFO ? "info" : "trace";
    (void)dev;
    if (level == VWIFI_LOG_TRACE && !be->verbose)
        return;
    fprintf(stderr, "vwifi-connect[%s]: ", tag);
    vfprintf(stderr, fmt, ap);
    fputc('\n', stderr);
}

/* ---- Time ---- */

static uint64_t win_now_us(void *vbe)
{
    (void)vbe;
    static LARGE_INTEGER freq;   /* ticks per second; fixed after boot */
    LARGE_INTEGER now;
    if (freq.QuadPart == 0)
        QueryPerformanceFrequency(&freq);
    QueryPerformanceCounter(&now);
    return (uint64_t)((now.QuadPart * 1000000ULL) / (uint64_t)freq.QuadPart);
}

/* ---- One-shot timer ---- */

static void win_timer_mod(void *vbe, uint32_t ms)
{
    struct win_backend *be = vbe;
    LARGE_INTEGER due;
    /* Negative == relative, in 100 ns units. */
    due.QuadPart = -(LONGLONG)ms * 10000LL;
    SetWaitableTimer(be->timer, &due, 0, NULL, NULL, FALSE);
}

static void win_timer_del(void *vbe)
{
    struct win_backend *be = vbe;
    CancelWaitableTimer(be->timer);
}

void win_backend_ops(struct vwifi_backend_ops *ops)
{
    ops->dma_read    = win_dma_read;
    ops->dma_write   = win_dma_write;
    ops->raise_irq   = win_raise_irq;
    ops->medium_send = win_medium_send;
    ops->log         = win_log;
    ops->now_us      = win_now_us;
    ops->timer_mod   = win_timer_mod;
    ops->timer_del   = win_timer_del;
}

/*
 * Timer thread: waits on the one-shot timer and, when it fires, drives
 * the scan-dwell state machine via vwifi_timer_expired() under the core
 * lock. A thread (rather than an APC/callback) keeps every core entry on
 * a thread that can take the same CRITICAL_SECTION the RX and PUMP
 * threads use.
 */
static DWORD WINAPI timer_proc(LPVOID arg)
{
    struct win_backend *be = arg;
    while (InterlockedCompareExchange(&be->running, 1, 1)) {
        DWORD w = WaitForSingleObject(be->timer, 250);
        if (w == WAIT_OBJECT_0) {
            EnterCriticalSection(&be->lock);
            if (be->dev)
                vwifi_timer_expired(be->dev);
            LeaveCriticalSection(&be->lock);
        }
    }
    return 0;
}

bool win_backend_start_timer(struct win_backend *be)
{
    be->timer = CreateWaitableTimer(NULL, FALSE, NULL);
    if (!be->timer)
        return false;
    InterlockedExchange(&be->running, 1);
    be->timer_thread = CreateThread(NULL, 0, timer_proc, be, 0, NULL);
    return be->timer_thread != NULL;
}

void win_backend_stop_timer(struct win_backend *be)
{
    InterlockedExchange(&be->running, 0);
    if (be->timer_thread) {
        WaitForSingleObject(be->timer_thread, INFINITE);
        CloseHandle(be->timer_thread);
        be->timer_thread = NULL;
    }
    if (be->timer) {
        CloseHandle(be->timer);
        be->timer = NULL;
    }
}
