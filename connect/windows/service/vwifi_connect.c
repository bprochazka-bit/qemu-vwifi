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
 * Build: service/build.cmd  (clang-cl or MSVC; links the device core).
 */

#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>

#include "vwifi_device.h"
#include "vwifi_backend.h"
#include "vwifi.h"                     /* VWIFI_HELLO_FLAG_NODE */
#include "vwifi_connect_transport.h"
#include "backend_win.h"
#include <wlanapi.h>
#include <cfgmgr32.h>
#pragma comment(lib, "wlanapi.lib")
#pragma comment(lib, "cfgmgr32.lib")
#pragma comment(lib, "advapi32.lib")

static struct win_backend g_be;
static struct vwifi_dev  *g_dev;
static HANDLE g_stop_event;            /* set by Ctrl-C */
static HANDLE g_linkdead_event;        /* set by the RX thread on EOF/error */
static HANDLE g_drvdead_event;         /* set by the PUMP thread: adapter gone */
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
    int end = 0;

    if (sscanf(s, "%2x:%2x:%2x:%2x:%2x:%2x%n",
               &m[0], &m[1], &m[2], &m[3], &m[4], &m[5], &end) != 6 || s[end])
        return -1;
    for (int i = 0; i < 6; i++) mac[i] = (uint8_t)m[i];
    /* A station's own address: not a group address, not all zeroes. */
    if ((mac[0] & 1) || !(m[0] | m[1] | m[2] | m[3] | m[4] | m[5])) return -1;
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
        /* In pieces the core has room for: it discards what does not fit,
         * and the framing would never line up again. It always has room
         * after a piece, as it keeps at most one partial message. */
        for (int off = 0; off < n; ) {
            size_t room = vwifi_medium_rx_space(g_dev);
            size_t part = (size_t)(n - off) < room ? (size_t)(n - off) : room;

            if (part == 0) break;
            vwifi_medium_rx_bytes(g_dev, buf + off, part);
            off += (int)part;
        }
        LeaveCriticalSection(&g_be.lock);
    }
    SetEvent(g_linkdead_event);
    return 0;
}

/* PUMP thread (session-long): block in the driver until the network
 * stack writes device registers (doorbells, ring programming, reset),
 * then apply each write to the core. This is the guest-MMIO-write path.
 * A PUMP only fails when the session is over: we are stopping, or the
 * adapter was disabled, removed or updated. */
static DWORD WINAPI pump_proc(LPVOID arg)
{
    HANDLE event = CreateEvent(NULL, TRUE, FALSE, NULL);

    (void)arg;
    while (event && InterlockedCompareExchange(&g_session_running, 1, 1)) {
        struct vwifi_connect_pump_out out;
        DWORD got = 0;

        if (!win_ioctl(g_be.driver, event, IOCTL_VWIFI_CONNECT_PUMP,
                       NULL, 0, &out, sizeof(out), &got))
            break;
        if (got < sizeof(out.count) || out.count > VWIFI_CONNECT_PUMP_MAX)
            continue;
        EnterCriticalSection(&g_be.lock);
        for (uint32_t i = 0; i < out.count; i++)
            vwifi_reg_write(g_dev, out.writes[i].offset, out.writes[i].value, 4);
        LeaveCriticalSection(&g_be.lock);
    }
    if (event) CloseHandle(event);
    SetEvent(g_drvdead_event);
    return 0;
}

/* Sleep, or return true at once if we are asked to stop. */
static bool stopping(DWORD ms)
{
    return WaitForSingleObject(g_stop_event, ms) == WAIT_OBJECT_0;
}

/* Say something once, not every two seconds. */
static void say_once(const char *what, DWORD err)
{
    static char last[128];

    if (strcmp(last, what) == 0) return;
    snprintf(last, sizeof(last), "%s", what);
    if (*what) fprintf(stderr, "vwifi-connect: %s (%lu)\n", what, err);
}

/* Ask Windows to look for networks now. Its own scans while nothing was
 * attached failed, and it would leave the list empty until the next
 * periodic one, up to a minute away. */
static void request_scan(void)
{
    HANDLE wlan;
    DWORD ver;
    PWLAN_INTERFACE_INFO_LIST list = NULL;

    if (WlanOpenHandle(2, NULL, &ver, &wlan) != ERROR_SUCCESS) return;
    if (WlanEnumInterfaces(wlan, NULL, &list) == ERROR_SUCCESS) {
        for (DWORD i = 0; i < list->dwNumberOfItems; i++) {
            WLAN_INTERFACE_INFO *it = &list->InterfaceInfo[i];

            if (wcsncmp(it->strInterfaceDescription, L"vwifi-connect", 13) == 0)
                WlanScan(wlan, &it->InterfaceGuid, NULL, NULL, NULL);
        }
        WlanFreeMemory(list);
    }
    WlanCloseHandle(wlan, NULL);
}

/* Stop and start our adapter (no other): it reads its address when it
 * starts, and so does Windows. */
static bool restart_adapter(void)
{
    static const wchar_t svc[] = VWIFI_CONNECT_SERVICE_NAME;
    const ULONG flags = CM_GETIDLIST_FILTER_SERVICE | CM_GETIDLIST_FILTER_PRESENT;
    ULONG len = 0;
    wchar_t *ids;
    bool ok = false;

    if (CM_Get_Device_ID_List_SizeW(&len, svc, flags) != CR_SUCCESS || len < 2)
        return false;
    ids = calloc(len, sizeof(*ids));
    if (!ids) return false;
    if (CM_Get_Device_ID_ListW(svc, ids, len, flags) == CR_SUCCESS) {
        for (wchar_t *id = ids; *id; id += wcslen(id) + 1) {
            DEVINST dev;

            if (CM_Locate_DevNodeW(&dev, id, CM_LOCATE_DEVNODE_NORMAL) != CR_SUCCESS)
                continue;
            ok = CM_Disable_DevNode(dev, 0) == CR_SUCCESS;
            if (CM_Enable_DevNode(dev, 0) != CR_SUCCESS) ok = false;
        }
    }
    free(ids);
    return ok;
}

/* --mac: keep the address where the driver keeps its own. Returns true if
 * that changed anything, so that the adapter has to restart. */
static bool store_mac(const uint8_t mac[6])
{
    uint8_t cur[6];
    DWORD n = sizeof(cur);
    LONG err;

    if (RegGetValueW(HKEY_LOCAL_MACHINE, VWIFI_CONNECT_SERVICE_KEY,
                     VWIFI_CONNECT_MAC_VALUE, RRF_RT_REG_BINARY, NULL,
                     cur, &n) == ERROR_SUCCESS &&
        n == sizeof(cur) && memcmp(cur, mac, sizeof(cur)) == 0)
        return false;
    err = RegSetKeyValueW(HKEY_LOCAL_MACHINE, VWIFI_CONNECT_SERVICE_KEY,
                          VWIFI_CONNECT_MAC_VALUE, REG_BINARY, mac, 6);
    if (err != ERROR_SUCCESS) {
        fprintf(stderr, "vwifi-connect: cannot set the MAC (%ld); "
                "keeping the adapter's own\n", err);
        return false;
    }
    return true;
}

/* One attachment to the driver, from opening it until the adapter goes
 * away, we are told to stop, or (with --once) the medium drops. Returns
 * false if it never attached. */
static bool run_session(struct vwifi_connect_attach_in *ain,
                        const char *server, int once, bool *restarted)
{
    struct vwifi_connect_attach_out aout;
    struct vwifi_backend_ops ops;
    HANDLE pump, ev;
    DWORD got = 0;
    bool ok;

    g_be.sock = INVALID_SOCKET;
    g_be.driver = CreateFileW(VWIFI_CONNECT_DOS_NAME, GENERIC_READ | GENERIC_WRITE,
                              0, NULL, OPEN_EXISTING, FILE_FLAG_OVERLAPPED, NULL);
    if (g_be.driver == INVALID_HANDLE_VALUE) {
        say_once("waiting for the vwifi-connect adapter "
                 "(not installed, or disabled?)", GetLastError());
        return false;
    }

    ev = CreateEvent(NULL, TRUE, FALSE, NULL);
    ok = ev && win_ioctl(g_be.driver, ev, IOCTL_VWIFI_CONNECT_ATTACH,
                         ain, sizeof(*ain), &aout, sizeof(aout), &got) &&
         got >= sizeof(aout);
    if (!ok) {
        DWORD err = GetLastError();
        say_once(err == ERROR_BUSY
                     ? "another vwifi-connect is attached; waiting for it"
                     : "attach failed; retrying", err);
        if (ev) CloseHandle(ev);
        CloseHandle(g_be.driver);
        return false;
    }
    say_once("", 0);

    /* Only now, attached: the adapter is ours to restart, not another
     * vwifi-connect's. */
    if (ain->sta_mac[0] | ain->sta_mac[1] | ain->sta_mac[2] |
        ain->sta_mac[3] | ain->sta_mac[4] | ain->sta_mac[5]) {
        bool changed = store_mac(ain->sta_mac);

        memset(ain->sta_mac, 0, sizeof(ain->sta_mac));      /* once */
        if (changed) {
            CloseHandle(g_be.driver);
            CloseHandle(ev);
            fprintf(stderr, "vwifi-connect: MAC set; restarting the adapter\n");
            if (!restart_adapter())
                fprintf(stderr, "vwifi-connect: the adapter did not restart; "
                        "the MAC applies when it next does\n");
            *restarted = true;
            return true;
        }
    }

    g_be.regs       = (volatile uint32_t *)(uintptr_t)aout.reg_user_va;
    g_be.arena      = (uint8_t *)(uintptr_t)aout.arena_user_va;
    g_be.arena_size = aout.arena_size;
    g_be.irq_event  = ev;

    /* Build the device core on top of the Windows backend. */
    win_backend_ops(&ops);
    g_dev = malloc(vwifi_dev_sizeof());
    if (!g_dev) { fprintf(stderr, "vwifi-connect: out of memory\n"); exit(1); }
    vwifi_dev_init(g_dev, &ops, &g_be, ain->node_id, g_be.verbose, aout.default_mac);
    vwifi_set_hello_flags(g_dev, VWIFI_HELLO_FLAG_NODE);
    g_be.dev = g_dev;

    ResetEvent(g_drvdead_event);
    InterlockedExchange(&g_session_running, 1);
    win_backend_start_timer(&g_be);
    pump = CreateThread(NULL, 0, pump_proc, NULL, 0, NULL);

    fprintf(stderr, "vwifi-connect: adapter attached as '%s'; medium %s\n",
            ain->node_id, server);

    /* Connect / run / reconnect. */
    for (;;) {
        HANDLE idle[2]  = { g_stop_event, g_drvdead_event };
        HANDLE waits[3] = { g_stop_event, g_drvdead_event, g_linkdead_event };
        HANDLE rx;
        DWORD w;
        SOCKET s = connect_tcp(server);

        if (s == INVALID_SOCKET) {
            if (once) break;
            if (WaitForMultipleObjects(2, idle, FALSE, 2000) != WAIT_TIMEOUT) break;
            continue;
        }
        EnterCriticalSection(&g_be.lock);
        g_be.sock = s;
        LeaveCriticalSection(&g_be.lock);

        ResetEvent(g_linkdead_event);
        rx = CreateThread(NULL, 0, rx_proc, NULL, 0, NULL);

        EnterCriticalSection(&g_be.lock);
        vwifi_medium_link_event(g_dev, true);   /* sends hello (FLAG_NODE) */
        LeaveCriticalSection(&g_be.lock);
        fprintf(stderr, "vwifi-connect: on medium %s as '%s'\n", server, ain->node_id);

        /* A moment for the driver to finish setting the device up. */
        w = WaitForMultipleObjects(3, waits, FALSE, 1000);
        if (w == WAIT_TIMEOUT) {
            request_scan();
            w = WaitForMultipleObjects(3, waits, FALSE, INFINITE);
        }

        EnterCriticalSection(&g_be.lock);
        vwifi_medium_link_event(g_dev, false);
        g_be.sock = INVALID_SOCKET;
        LeaveCriticalSection(&g_be.lock);
        shutdown(s, SD_BOTH);
        closesocket(s);
        if (rx) { WaitForSingleObject(rx, INFINITE); CloseHandle(rx); }

        if (w != WAIT_OBJECT_0 + 2 || once) break;
        fprintf(stderr, "vwifi-connect: medium dropped; reconnecting\n");
    }

    /* Nothing may touch the core or the arena once the handle closes, so
     * every thread that could is waited for. Closing the handle is what
     * detaches: the driver unmaps the arena. */
    InterlockedExchange(&g_session_running, 0);
    CancelIoEx(g_be.driver, NULL);          /* unblock the PUMP thread */
    if (pump) { WaitForSingleObject(pump, INFINITE); CloseHandle(pump); }
    win_backend_stop_timer(&g_be);
    CloseHandle(g_be.driver);
    CloseHandle(ev);
    free(g_dev);
    g_dev = g_be.dev = NULL;
    if (!stopping(0))
        fprintf(stderr, "vwifi-connect: detached\n");
    return true;
}

static void usage(const char *p)
{
    fprintf(stderr,
        "Usage: %s --server HOST:PORT [options]\n"
        "  --server HOST:PORT  remote vwifi-medium TCP endpoint (its -t port). Required.\n"
        "  --node-id ID        identity on the medium (default: the computer name)\n"
        "  --mac AA:BB:..      station MAC, kept from then on; must be unique on\n"
        "                      the medium (default: one made up at installation)\n"
        "  --once              exit instead of waiting or reconnecting\n"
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

    memset(&g_be, 0, sizeof(g_be));
    g_be.verbose = verbose != 0;
    InitializeCriticalSection(&g_be.lock);

    g_stop_event     = CreateEvent(NULL, TRUE, FALSE, NULL);
    g_linkdead_event = CreateEvent(NULL, TRUE, FALSE, NULL);
    g_drvdead_event  = CreateEvent(NULL, TRUE, FALSE, NULL);
    SetConsoleCtrlHandler(ctrl_handler, TRUE);

    /* The adapter may not be there yet, and may come and go: installed
     * later, disabled and enabled, updated. Keep at it. */
    for (;;) {
        bool restarted = false;
        bool attached = run_session(&ain, server, once, &restarted);

        if (once && !restarted) { if (!attached) return 1; break; }
        if (stopping(attached ? 500 : 2000)) break;
    }

    fprintf(stderr, "vwifi-connect: shutting down\n");
    DeleteCriticalSection(&g_be.lock);
    WSACleanup();
    return 0;
}
