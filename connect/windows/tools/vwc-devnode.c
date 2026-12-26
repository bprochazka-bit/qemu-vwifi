/*
 * vwc-devnode.c — create / remove the root-enumerated device node for the
 * vwifi-connect virtual Wi-Fi miniport, and bind the driver to it.
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * vwifi-connect.sys has no hardware to enumerate it: it is a software
 * miniport whose lower edge is the userspace service. So something must
 * create a devnode under the root enumerator and point it at the INF.
 * The WDK ships "devgen" for this, but the build-tools-only EWDK image
 * does not include it, so this small SetupDi/newdev helper stands in.
 *
 * Build (from an EWDK / VS x64 native environment):
 *     cl /nologo /W3 /MT vwc-devnode.c /link setupapi.lib newdev.lib
 *
 * Usage (elevated):
 *     vwc-devnode add    <inf-path> [hwid]   # default hwid root\vwifi-connect
 *     vwc-devnode remove [hwid]              # remove every matching devnode
 *
 * "add" creates one devnode with the given hardware ID, registers it, then
 * installs+starts the function driver from the INF (INSTALLFLAG_FORCE so a
 * test-signed package binds). On any failure after the node is created it
 * rolls the node back, so a failed load does not leave a stray device.
 */

#include <windows.h>
#include <setupapi.h>
#include <newdev.h>
#include <cfgmgr32.h>
#include <stdio.h>
#include <wchar.h>

#pragma comment(lib, "setupapi.lib")
#pragma comment(lib, "newdev.lib")

#define DEFAULT_HWID L"root\\vwifi-connect"

static void err(const wchar_t *what)
{
    fwprintf(stderr, L"%s failed (err %lu)\n", what, GetLastError());
}

/* Build a double-NUL-terminated REG_MULTI_SZ holding one id. */
static DWORD make_multisz(const wchar_t *id, wchar_t *buf, size_t cch)
{
    size_t n = wcslen(id);
    if (n + 2 > cch) return 0;
    wmemcpy(buf, id, n);
    buf[n] = L'\0';
    buf[n + 1] = L'\0';
    return (DWORD)((n + 2) * sizeof(wchar_t));
}

static int do_add(const wchar_t *inf, const wchar_t *hwid)
{
    GUID     classGuid;
    wchar_t  className[MAX_CLASS_NAME_LEN];
    wchar_t  multi[512];
    DWORD    multiBytes;
    HDEVINFO devs;
    SP_DEVINFO_DATA did = { sizeof(did) };
    BOOL     rebootReq = FALSE;
    wchar_t  infFull[MAX_PATH];

    /* newdev wants a fully-qualified INF path. */
    if (!GetFullPathNameW(inf, MAX_PATH, infFull, NULL)) {
        err(L"GetFullPathName");
        return 2;
    }

    if (!SetupDiGetINFClassW(infFull, &classGuid, className,
                             MAX_CLASS_NAME_LEN, NULL)) {
        err(L"SetupDiGetINFClass");
        return 2;
    }

    devs = SetupDiCreateDeviceInfoList(&classGuid, NULL);
    if (devs == INVALID_HANDLE_VALUE) {
        err(L"SetupDiCreateDeviceInfoList");
        return 2;
    }

    if (!SetupDiCreateDeviceInfoW(devs, className, &classGuid, NULL, NULL,
                                  DICD_GENERATE_ID, &did)) {
        err(L"SetupDiCreateDeviceInfo");
        SetupDiDestroyDeviceInfoList(devs);
        return 2;
    }

    multiBytes = make_multisz(hwid, multi, 512);
    if (!SetupDiSetDeviceRegistryPropertyW(devs, &did, SPDRP_HARDWAREID,
                                           (const BYTE *)multi, multiBytes)) {
        err(L"SetupDiSetDeviceRegistryProperty");
        SetupDiDestroyDeviceInfoList(devs);
        return 2;
    }

    /* Register the (so far phantom) node with the PnP manager. */
    if (!SetupDiCallClassInstaller(DIF_REGISTERDEVICE, devs, &did)) {
        err(L"DIF_REGISTERDEVICE");
        SetupDiDestroyDeviceInfoList(devs);
        return 2;
    }

    wprintf(L"devnode created for %s\n", hwid);

    /* Install + start the function driver from the INF. */
    if (!UpdateDriverForPlugAndPlayDevicesW(NULL, hwid, infFull,
                                            INSTALLFLAG_FORCE, &rebootReq)) {
        err(L"UpdateDriverForPlugAndPlayDevices");
        /* roll the node back so a failed load leaves nothing behind */
        SetupDiCallClassInstaller(DIF_REMOVE, devs, &did);
        SetupDiDestroyDeviceInfoList(devs);
        return 3;
    }

    wprintf(L"driver installed and bound%s\n",
            rebootReq ? L" (reboot requested)" : L"");
    SetupDiDestroyDeviceInfoList(devs);
    return 0;
}

static int do_remove(const wchar_t *hwid)
{
    HDEVINFO devs;
    SP_DEVINFO_DATA did = { sizeof(did) };
    DWORD idx;
    int removed = 0;

    devs = SetupDiGetClassDevsW(NULL, NULL, NULL, DIGCF_ALLCLASSES);
    if (devs == INVALID_HANDLE_VALUE) {
        err(L"SetupDiGetClassDevs");
        return 2;
    }

    for (idx = 0; SetupDiEnumDeviceInfo(devs, idx, &did); idx++) {
        wchar_t buf[1024];
        DWORD   size = 0, type = 0;
        wchar_t *p;

        if (!SetupDiGetDeviceRegistryPropertyW(devs, &did, SPDRP_HARDWAREID,
                                               &type, (BYTE *)buf, sizeof(buf),
                                               &size))
            continue;

        for (p = buf; *p; p += wcslen(p) + 1) {
            if (_wcsicmp(p, hwid) == 0) {
                if (SetupDiCallClassInstaller(DIF_REMOVE, devs, &did)) {
                    wprintf(L"removed a %s devnode\n", hwid);
                    removed++;
                } else {
                    err(L"DIF_REMOVE");
                }
                break;
            }
        }
    }

    SetupDiDestroyDeviceInfoList(devs);
    if (!removed)
        wprintf(L"no %s devnode found\n", hwid);
    return 0;
}

int wmain(int argc, wchar_t **argv)
{
    if (argc >= 2 && _wcsicmp(argv[1], L"add") == 0 && argc >= 3) {
        const wchar_t *hwid = (argc >= 4) ? argv[3] : DEFAULT_HWID;
        return do_add(argv[2], hwid);
    }
    if (argc >= 2 && _wcsicmp(argv[1], L"remove") == 0) {
        const wchar_t *hwid = (argc >= 3) ? argv[2] : DEFAULT_HWID;
        return do_remove(hwid);
    }

    fwprintf(stderr,
        L"usage:\n"
        L"  %s add    <inf-path> [hwid]   (default hwid %s)\n"
        L"  %s remove [hwid]\n",
        argv[0], DEFAULT_HWID, argv[0]);
    return 1;
}
