# wpa-lab: a throwaway AP for testing WPA2/WPA3 clients

A real hostapd (OpenWrt, emulated ath9k) on its own medium, with its own
RADIUS server and certificate authority. Nothing here touches any other
medium, and the OpenWrt disk is used through a copy-on-write overlay.

    sudo ./lab.sh up personal      # or enterprise, or ent192
    sudo ./lab.sh linux            # run the Linux client's trials
    sudo ./lab.sh down

| set | SSIDs |
|---|---|
| `personal` | Lab-WPA2, Lab-Mixed (WPA2/WPA3), Lab-WPA3, Lab-WPA3-H2E |
| `enterprise` | Lab-ENT-WPA2, Lab-ENT-Mixed, Lab-ENT-WPA3 |
| `ent192` | Lab-ENT-192 (WPA3-Enterprise 192-bit) |

`ent192` runs alone because the emulated ath9k drops GCMP frames once any
other network on the same radio has a CCMP key in its key cache.

Clients join at TCP port 7780 (`vwifi-connect --server HOST:7780`), or a
VM's card at `/run/vwifi/wpalab.sock`. The AP is 192.168.7.1 and serves
DHCP. Lab credentials, good for nothing else:

- passphrase `wpa-lab-passphrase`
- PEAP/TTLS user `labuser`, password `Lab-Password-1`
- EAP-TLS: `client.p12`, import password `labtest`
- RADIUS server name `radius.lab.test`

Certificates are generated on first use in the state directory
(`/var/lib/vwifi-wpalab`) and are never committed.

## Windows clients

Copy the state directory's `windows/` folder to the client. Then, there,
elevated:

    powershell -ExecutionPolicy Bypass -File trials.ps1 -Setup
    powershell -ExecutionPolicy Bypass -File trials.ps1 -Set enterprise

`-Setup` puts the lab CA in the machine's trusted roots and the client
certificate in its store; `-Cleanup` removes both and the profiles. Use a
test machine.

Windows 10 has no `WPA3ENT` profile type. It joins a WPA3-Enterprise
network with a WPA2-Enterprise profile and shows it as WPA2-Enterprise;
the AP's log (`lab.sh log`) says which key management was really used.

## Requirements

An OpenWrt x86 disk image with `wpad-openssl` (`AP_DISK`, default the
OpenWRT-A VM's; that VM must be off), QEMU with vwifi-ath9k,
`vwifi-medium`, and `vwifi-connect` plus `wpa_supplicant` for the Linux
trials.
