/*
 * vwifi-connect (Windows) — userspace service
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The Windows analog of the Linux connect/linux/vwifi_connect.c client.
 * It runs the SAME portable vwifi-virt device core that QEMU runs
 * (devices/vwifi/src/vwifi_device.c), wires it to the kernel miniport
 * through the transport in ../vwifi_connect_transport.h, and gives that
 * core a TCP uplink to a remote vwifi-medium. The driver turns the core
 * into a Windows-visible Wi-Fi adapter; this service is the "device".
 *
 *     network stack / netsh / UI
 *            |  NDIS/WDI
 *     vwifi-connect.sys        (reused WDI upper half + transport backend)
 *            |  shared arena + IOCTLs  (vwifi_connect_transport.h)
 *     vwifi-connect.exe        (this) == device core + TCP uplink
 *            |  TCP
 *     vwifi-medium  -t <port>
 *
 * Usage:
 *     vwifi-connect.exe --server HOST:PORT [--node-id ID] [--mac AA:BB:..]
 *                       [--once] [--verbose]
 *
 * STATUS: written to the documented contracts but not yet compiled or
 * run (no Windows toolchain in CI). See ../README.md for what still has
 * to be proven on a real WDK build.
 *
 * Build: service/build.cmd  (clang-cl or MSVC; links the device core).
 */

#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "vwifi_device.h"
#include "vwifi_backend.h"
#include "vwifi.h"                     /* VWIFI_HELLO_FLAG_NODE */
#include "vwifi_connect_transport.h"
#include "backend_win.h"

static struct win_backend g_be;
static struct vwifi_dev  *g_dev;
static HANDLE g_stop_event;            /* set by Ctrl-C */
static HANDLE g_linkdead_event;        /* set by the RX thread on EOF/error */
static volatile LONG g_session_running;

/* ------------------------------------------------------------------ */

static BOOL WINAPI ctrl_handler(DWORD type)
{
    (void)type;
    SetEvent(g_stop_event);
    return TRUE;
}

static int parse_mac(const char *s, uint8_t mac[6])
{
    unsigned m[6];
    if (sscanf(s, "%02x:%02x:%02x:%02x:%02x:%02x",
               &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) != 6)
        return -1;
    for (int i = 0; i < 6; i++) mac[i] = (uint8_t)m[i];
    return 0;
}

/* Resolve HOST:PORT (IPv6 literal as [::1]:port) and open a TCP socket. */
static SOCKET connect_tcp(const char *server)
{
    char host[256], port[16];
    const char *colon = strrchr(server, ':');
    if (!colon || colon == server) {
        fprintf(stderr, "vwifi-connect: --server must be HOST:PORT\n");
        return INVALID_SOCKET;
    }
    size_t hlen = (size_t)(colon - server);
    const char *hstart = server;
    if (server[0] == '[' && colon[-1] == ']') { hstart = server + 1; hlen -= 2; }
    if (hlen >= sizeof(host)) return INVALID_SOCKET;
    memcpy(host, hstart, hlen); host[hlen] = '\0';
    snprintf(port, sizeof(port), "%s", colon + 1);

    struct addrinfo hints, *res = NULL, *rp;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_UNSPEC;
    hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(host, port, &hints, &res) != 0) {
        fprintf(stderr, "vwifi-connect: resolve %s:%s failed\n", host, port);
        return INVALID_SOCKET;
    }
    SOCKET s = INVALID_SOCKET;
    for (rp = res; rp; rp = rp->ai_next) {
        s = socket(rp->ai_family, rp->ai_socktype, rp->ai_protocol);
        if (s == INVALID_SOCKET) continue;
        if (connect(s, rp->ai_addr, (int)rp->ai_addrlen) == 0) break;
        closesocket(s); s = INVALID_SOCKET;
    }
    freeaddrinfo(res);
    if (s != INVALID_SOCKET) {
        BOOL one = TRUE;
        setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (char *)&one, sizeof(one));
    } else {
        fprintf(stderr, "vwifi-connect: connect %s:%s failed\n", host, port);
    }
    return s;
}

/* RX thread: pull bytes off the medium socket and feed the device core.
 * The core reframes and dispatches; we only move bytes. */
static DWORD WINAPI rx_proc(LPVOID arg)
{
    (void)arg;
    char buf[16384];
    for (;;) {
        int n = recv(g_be.sock, buf, sizeof(buf), 0);
        if (n <= 0) break;                 /* EOF or error -> link dead */
        EnterCriticalSection(&g_be.lock);
        vwifi_medium_rx_bytes(g_dev, buf, (size_t)n);
        LeaveCriticalSection(&g_be.lock);
    }
    SetEvent(g_linkdead_event);
    return 0;
}

/* PUMP thread (session-long): block in the driver until the network
 * stack writes device registers (doorbells, ring programming, reset),
 * then apply each write to the core. This is the guest-MMIO-write path. */
static DWORD WINAPI pump_proc(LPVOID arg)
{
    (void)arg;
    while (InterlockedCompareExchange(&g_session_running, 1, 1)) {
        struct vwifi_connect_pump_out out;
        DWORD got = 0;
        if (!DeviceIoControl(g_be.driver, IOCTL_VWIFI_CONNECT_PUMP,
                             NULL, 0, &out, sizeof(out), &got, NULL)) {
            if (!InterlockedCompareExchange(&g_session_running, 1, 1))
                break;
            Sleep(50);                     /* transient; the driver re-arms */
            continue;
        }
        if (got < sizeof(out.count) || out.count > VWIFI_CONNECT_PUMP_MAX)
            continue;
        EnterCriticalSection(&g_be.lock);
        for (uint32_t i = 0; i < out.count; i++)
            vwifi_reg_write(g_dev, out.writes[i].offset, out.writes[i].value, 4);
        LeaveCriticalSection(&g_be.lock);
    }
    return 0;
}

static void usage(const char *p)
{
    fprintf(stderr,
        "Usage: %s --server HOST:PORT [options]\n"
        "  --server HOST:PORT  remote vwifi-medium TCP endpoint (its -t port). Required.\n"
        "  --node-id ID        identity on the medium (default: the computer name)\n"
        "  --mac AA:BB:..      station MAC (default: derived by the driver/core)\n"
        "  --once              exit on first disconnect instead of reconnecting\n"
        "  --verbose           core trace logging\n"
        "  -h                  this help\n", p);
}

int main(int argc, char **argv)
{
    const char *server = NULL, *node_id = NULL, *macstr = NULL;
    int once = 0, verbose = 0;

    for (int i = 1; i < argc; i++) {
        if      (!strcmp(argv[i], "--server")  && i+1 < argc) server  = argv[++i];
        else if (!strcmp(argv[i], "--node-id") && i+1 < argc) node_id = argv[++i];
        else if (!strcmp(argv[i], "--mac")     && i+1 < argc) macstr  = argv[++i];
        else if (!strcmp(argv[i], "--once"))     once = 1;
        else if (!strcmp(argv[i], "--verbose"))  verbose = 1;
        else if (!strcmp(argv[i], "-h") || !strcmp(argv[i], "--help")) { usage(argv[0]); return 0; }
        else { fprintf(stderr, "vwifi-connect: unknown arg '%s'\n", argv[i]); usage(argv[0]); return 2; }
    }
    if (!server) { usage(argv[0]); return 2; }

    struct vwifi_connect_attach_in ain;
    memset(&ain, 0, sizeof(ain));
    if (node_id) snprintf(ain.node_id, sizeof(ain.node_id), "%s", node_id);
    else {
        DWORD n = sizeof(ain.node_id); GetComputerNameA(ain.node_id, &n);
    }
    if (macstr && parse_mac(macstr, ain.sta_mac) != 0) {
        fprintf(stderr, "vwifi-connect: invalid MAC '%s'\n", macstr); return 2;
    }
    ain.hello_flags = VWIFI_HELLO_FLAG_NODE;   /* single radio, not a trunk */
    ain.verbose = (uint8_t)verbose;

    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        fprintf(stderr, "vwifi-connect: WSAStartup failed\n"); return 1;
    }

    /* Open the driver and attach: this hands back the shared mappings. */
    memset(&g_be, 0, sizeof(g_be));
    g_be.sock = INVALID_SOCKET;
    g_be.verbose = verbose != 0;
    InitializeCriticalSection(&g_be.lock);

    g_be.driver = CreateFileW(VWIFI_CONNECT_DOS_NAME, GENERIC_READ | GENERIC_WRITE,
                              0, NULL, OPEN_EXISTING, FILE_FLAG_OVERLAPPED, NULL);
    if (g_be.driver == INVALID_HANDLE_VALUE) {
        fprintf(stderr, "vwifi-connect: open %ls failed (%lu). Is vwifi-connect.sys "
                "installed?\n", VWIFI_CONNECT_DOS_NAME, GetLastError());
        return 1;
    }

    struct vwifi_connect_attach_out aout;
    DWORD got = 0;
    if (!DeviceIoControl(g_be.driver, IOCTL_VWIFI_CONNECT_ATTACH,
                         &ain, sizeof(ain), &aout, sizeof(aout), &got, NULL)
        || got < sizeof(aout)) {
        fprintf(stderr, "vwifi-connect: ATTACH failed (%lu)\n", GetLastError());
        return 1;
    }
    g_be.regs       = (volatile uint32_t *)(uintptr_t)aout.reg_user_va;
    g_be.arena      = (uint8_t *)(uintptr_t)aout.arena_user_va;
    g_be.arena_size = aout.arena_size;

    /* Build the device core on top of the Windows backend. */
    struct vwifi_backend_ops ops;
    win_backend_ops(&ops);
    g_dev = malloc(vwifi_dev_sizeof());
    if (!g_dev) { fprintf(stderr, "vwifi-connect: out of memory\n"); return 1; }
    vwifi_dev_init(g_dev, &ops, &g_be, ain.node_id, verbose != 0, aout.default_mac);
    vwifi_set_hello_flags(g_dev, VWIFI_HELLO_FLAG_NODE);
    g_be.dev = g_dev;

    g_stop_event     = CreateEvent(NULL, TRUE,  FALSE, NULL);  /* manual reset */
    g_linkdead_event = CreateEvent(NULL, FALSE, FALSE, NULL);  /* auto reset */
    SetConsoleCtrlHandler(ctrl_handler, TRUE);

    InterlockedExchange(&g_session_running, 1);
    win_backend_start_timer(&g_be);
    HANDLE pump = CreateThread(NULL, 0, pump_proc, NULL, 0, NULL);

    fprintf(stderr, "vwifi-connect: adapter attached as '%s'; medium %s\n",
            ain.node_id, server);

    /* Connect / run / reconnect. */
    for (;;) {
        SOCKET s = connect_tcp(server);
        if (s == INVALID_SOCKET) {
            if (once) break;
            if (WaitForSingleObject(g_stop_event, 2000) == WAIT_OBJECT_0) break;
            continue;
        }
        EnterCriticalSection(&g_be.lock);
        g_be.sock = s;
        LeaveCriticalSection(&g_be.lock);

        HANDLE rx = CreateThread(NULL, 0, rx_proc, NULL, 0, NULL);

        EnterCriticalSection(&g_be.lock);
        vwifi_medium_link_event(g_dev, true);   /* sends hello (FLAG_NODE) */
        LeaveCriticalSection(&g_be.lock);
        fprintf(stderr, "vwifi-connect: on medium %s as '%s'\n", server, ain.node_id);

        HANDLE waits[2] = { g_stop_event, g_linkdead_event };
        DWORD w = WaitForMultipleObjects(2, waits, FALSE, INFINITE);

        EnterCriticalSection(&g_be.lock);
        vwifi_medium_link_event(g_dev, false);
        g_be.sock = INVALID_SOCKET;
        LeaveCriticalSection(&g_be.lock);
        shutdown(s, SD_BOTH);
        closesocket(s);
        if (rx) { WaitForSingleObject(rx, 1000); CloseHandle(rx); }

        if (w == WAIT_OBJECT_0 || once) break;      /* stop, or no retry */
        fprintf(stderr, "vwifi-connect: medium dropped; reconnecting\n");
    }

    fprintf(stderr, "vwifi-connect: shutting down\n");
    InterlockedExchange(&g_session_running, 0);
    DWORD junk = 0;
    DeviceIoControl(g_be.driver, IOCTL_VWIFI_CONNECT_DETACH, NULL, 0, NULL, 0, &junk, NULL);
    CancelIoEx(g_be.driver, NULL);          /* unblock the PUMP thread */
    if (pump) { WaitForSingleObject(pump, 2000); CloseHandle(pump); }
    win_backend_stop_timer(&g_be);
    CloseHandle(g_be.driver);
    free(g_dev);
    DeleteCriticalSection(&g_be.lock);
    WSACleanup();
    return 0;
}
