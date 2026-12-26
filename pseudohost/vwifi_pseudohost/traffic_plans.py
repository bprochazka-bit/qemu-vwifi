#
# vwifi-pseudohost - shipped traffic plans
#
# SPDX-License-Identifier: GPL-2.0-or-later
#
# One plan per OS baseline and per device class.  A plan is a list of
# flows (see traffic.py for the keys) and may include other plans by
# name.  Intervals are realistic-but-dense: an exercise lasts hours, not
# weeks, so slow daily cadences (update checks, snap refreshes) are
# compressed to a few hours, and every device does its join-time burst
# (connectivity check, NTP, push channel) right after it gets a lease -
# which is also the moment a student sniffing the air sees it appear.
# --traffic-scale stretches or squeezes all of it at once.
#
# Hostnames come from vendor documentation and published traffic studies
# (see brokerage-device-inventory.md); re-verify before relying on any
# for detection content.  {org_domain} / {org_tenant} are the site's own
# (set with --traffic-var).
#

M = 60
H = 3600

WIN_UA = "Microsoft-CryptoAPI/10.0"
EDGE_UA = ("Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 "
           "(KHTML, like Gecko) Chrome/131.0.0.0 Safari/537.36 "
           "Edg/131.0.0.0")
IOS_UA = ("Mozilla/5.0 (iPhone; CPU iPhone OS 18_2 like Mac OS X) "
          "AppleWebKit/605.1.15 (KHTML, like Gecko) Version/18.2 "
          "Mobile/15E148 Safari/604.1")
IPAD_UA = IOS_UA.replace("iPhone; CPU iPhone OS", "iPad; CPU OS")
ANDROID_UA = ("Mozilla/5.0 (Linux; Android 14; SM-S911U) AppleWebKit/537.36 "
              "(KHTML, like Gecko) Chrome/131.0.6778.135 Mobile "
              "Safari/537.36")

PLANS = {
    # ------------------------------------------------------------ Windows
    "windows-baseline": [
        # NCSI: DNS then HTTP probe, plus the DNS-only probe.
        {"kind": "http", "host": "www.msftconnecttest.com",
         "path": "/connecttest.txt", "ua": "Microsoft NCSI",
         "start": [2, 6], "every": [50 * M, 70 * M]},
        {"kind": "dns", "name": "dns.msftncsi.com", "start": [2, 6],
         "every": [50 * M, 70 * M]},
        {"kind": "dns", "name": "ipv6.msftconnecttest.com", "qtype": "AAAA",
         "start": [3, 8]},
        {"kind": "ntp", "server": "time.windows.com", "start": [5, 30],
         "every": [2 * H, 4 * H]},
        # Windows Update / settings / telemetry / Defender.
        {"kind": "https", "host": ["fe2cr.update.microsoft.com",
                                   "slscr.update.microsoft.com"],
         "path": "/v6/ClientWebService/client.asmx", "ua": "Windows-Update-Agent/10.0.10011.16384 Client-Protocol/2.71",
         "body_bytes": [2000, 6000], "start": [60, 600],
         "every": [2 * H, 4 * H]},
        {"kind": "https", "host": "settings-win.data.microsoft.com",
         "path": "/settings/v3.0/wsd/muse", "ua": "MSDW",
         "start": [20, 120], "every": [25 * M, 40 * M]},
        {"kind": "https", "host": ["v10.events.data.microsoft.com",
                                   "v20.events.data.microsoft.com"],
         "path": "/OneCollector/1.0/", "ua": "MSDW", "method": "POST",
         "body_bytes": [3000, 20000], "content_type":
         "application/x-json-stream", "start": [60, 300],
         "every": [12 * M, 25 * M]},
        {"kind": "https", "host": ["wdcp.microsoft.com",
                                   "wdcpalt.microsoft.com"],
         "path": "/wdcp.svc/bond/submitreport", "ua": "MpCommunication",
         "body_bytes": [800, 4000], "start": [120, 900],
         "every": [30 * M, 60 * M]},
        {"kind": "https", "host": "go.microsoft.com",
         "path": "/fwlink/?LinkID=121721&arch=x64", "ua": "MpCommunication",
         "start": [300, 1200], "every": [3 * H, 5 * H]},
        # OCSP / CRL in the clear.
        {"kind": "http", "host": ["ocsp.digicert.com", "oneocsp.microsoft.com",
                                  "ocsp.msocsp.com"],
         "path": "/MFEwTzBNMEswSTAJBgUrDgMCGgUABBQ%2FmCO%2FmpJ", "ua": WIN_UA,
         "start": [30, 300], "every": [15 * M, 35 * M], "burst": [1, 3]},
        {"kind": "http", "host": "crl.microsoft.com",
         "path": "/pki/crl/products/MicRooCerAut2011_2011_03_22.crl",
         "ua": WIN_UA, "start": [600, 2400], "every": [3 * H, 6 * H]},
        # M365.
        {"kind": "https", "host": "login.microsoftonline.com",
         "path": "/common/oauth2/v2.0/token", "method": "POST",
         "body_bytes": [1200, 2500], "ua": EDGE_UA, "start": [15, 90],
         "every": [40 * M, 60 * M]},
        {"kind": "tls_session", "host": "outlook.office365.com", "port": 443,
         "greeting_bytes": [600, 1200], "ping_every": [240, 420],
         "start": [20, 120], "every": [60, 180]},
        {"kind": "https", "host": "{org_tenant}.sharepoint.com",
         "path": "/sites/Transactions/_api/web", "ua": EDGE_UA,
         "start": [120, 900], "every": [20 * M, 45 * M], "burst": [2, 6],
         "gap": [2, 15]},
        {"kind": "quic", "host": ["outlook.office365.com",
                                  "{org_tenant}.sharepoint.com"],
         "start": [60, 600], "every": [20 * M, 40 * M]},
        # LAN discovery chatter.
        {"kind": "llmnr", "name": ["wpad", "{hostname}", "FRONTDESK-PC"],
         "start": [5, 20], "every": [20 * M, 40 * M]},
        {"kind": "nbns", "name": ["WPAD", "WORKGROUP"], "suffix": 0,
         "start": [5, 20], "every": [20 * M, 40 * M]},
        {"kind": "mdns_query", "names": ["{hostname}.local"], "qtype": "A",
         "start": [5, 20], "every": [30 * M, 60 * M]},
        {"kind": "ssdp_search", "st": "urn:schemas-upnp-org:device:"
         "InternetGatewayDevice:1", "start": [10, 60],
         "every": [15 * M, 30 * M]},
        {"kind": "wsd_probe", "types": "wsdp:Device", "start": [10, 60],
         "every": [30 * M, 60 * M]},
    ],
    "windows-office-lan": [
        # Printer status monitor (SNMP), printing to the MFP, file shares.
        {"kind": "snmp_get", "host": "HP-OfficeJet-PH01.lan",
         "oid": "1.3.6.1.2.1.25.3.5.1.1.1", "start": [30, 120],
         "every": [3 * M, 6 * M]},
        {"kind": "print_raw", "host": "HP-OfficeJet-PH01.lan",
         "bytes": [30000, 400000], "start": [300, 1800],
         "every": [20 * M, 60 * M], "prob": 0.7},
        {"kind": "ipp_print", "host": "HP-OfficeJet-PH01.lan",
         "bytes": [30000, 250000], "start": [600, 2400],
         "every": [30 * M, 90 * M], "prob": 0.5},
        {"kind": "smb_negotiate", "host": "FRONTDESK-PC.lan",
         "start": [60, 600], "every": [15 * M, 40 * M]},
    ],
    "lenovo-laptop": [
        "windows-baseline", "windows-office-lan",
        {"kind": "https", "host": ["www.flexmls.com", "api.flexmls.com"],
         "path": "/cgi-bin/mainmenu.cgi", "ua": EDGE_UA, "start": [60, 600],
         "every": [8 * M, 20 * M], "burst": [2, 5], "gap": [5, 40]},
        {"kind": "https", "host": ["account.docusign.com", "na3.docusign.net"],
         "path": "/oauth/auth", "ua": EDGE_UA, "start": [600, 3600],
         "every": [45 * M, 120 * M], "burst": [3, 10], "gap": [3, 30]},
        {"kind": "https", "host": ["lenovo.vantage.csw.lenovo.com",
                                   "filedownload.lenovo.com"],
         "path": "/Catalog/catalogv2.xml", "ua": "Lenovo Vantage",
         "start": [900, 3600], "every": [4 * H, 6 * H]},
    ],
    "escrow-station": [
        "windows-baseline", "windows-office-lan",
        # Always on; bursty foreground work.
        {"kind": "https", "host": "secure.chase.com",
         "path": "/web/auth/dashboard", "ua": EDGE_UA, "start": [120, 900],
         "every": [25 * M, 50 * M], "burst": [4, 12], "gap": [4, 25]},
        {"kind": "https", "host": ["app.qualia.com", "api.qualia.com"],
         "path": "/orders", "ua": EDGE_UA, "start": [60, 600],
         "every": [15 * M, 35 * M], "burst": [3, 10], "gap": [3, 20]},
        {"kind": "https", "host": ["qbo.intuit.com", "accounts.intuit.com"],
         "path": "/app/homepage", "ua": EDGE_UA, "start": [300, 1800],
         "every": [30 * M, 70 * M], "burst": [3, 8], "gap": [5, 30]},
        {"kind": "https", "host": "outlook.office365.com",
         "path": "/EWS/Exchange.asmx", "method": "POST",
         "body_bytes": [20000, 900000], "ua": "Microsoft Office/16.0 "
         "(Windows NT 10.0; Microsoft Outlook 16.0.17928; Pro)",
         "start": [60, 300], "every": [4 * M, 12 * M], "burst": [1, 4],
         "gap": [2, 10]},
        {"kind": "print_raw", "host": "HP-OfficeJet-PH01.lan",
         "bytes": [80000, 900000], "start": [600, 1800],
         "every": [20 * M, 45 * M]},
    ],

    # ---------------------------------------------------------------- iOS
    "ios-baseline": [
        {"kind": "http", "host": "captive.apple.com",
         "path": "/hotspot-detect.html",
         "ua": "CaptiveNetworkSupport-481.0.1 wispr", "start": [1, 3],
         "every": [50 * M, 90 * M]},
        {"kind": "ntp", "server": "time.apple.com", "start": [2, 10],
         "every": [60 * M, 120 * M]},
        {"kind": "tls_session", "host": "{n}-courier.push.apple.com",
         "port": 5223, "alpn": ["apns-security-v3"],
         "greeting_bytes": [300, 600], "ping_every": [15 * M, 28 * M],
         "ping_bytes": [40, 90], "start": [3, 15], "every": [60, 300]},
        {"kind": "http", "host": ["ocsp.apple.com", "ocsp2.apple.com"],
         "path": "/ocsp03-wwdr02/ME4wTKADAgEAMEUwQzBBMAkGBSsOAwIaBQAEFA",
         "ua": "com.apple.trustd/2.2", "start": [10, 120],
         "every": [40 * M, 90 * M]},
        {"kind": "https", "host": ["gateway.icloud.com",
                                   "p{n}-contacts.icloud.com",
                                   "api.apple-cloudkit.com",
                                   "gsa.apple.com", "init.itunes.apple.com",
                                   "configuration.apple.com",
                                   "gspe1-ssl.ls.apple.com"],
         "path": "/", "ua": "iOS/18.2 (22C152) dataaccessd/1.0",
         "start": [10, 300], "every": [6 * M, 18 * M], "burst": [1, 4],
         "gap": [1, 8]},
        {"kind": "https", "host": "mesu.apple.com",
         "path": "/assets/com_apple_MobileAsset_SoftwareUpdate/"
         "com_apple_MobileAsset_SoftwareUpdate.xml", "ua": IOS_UA,
         "start": [600, 3600], "every": [4 * H, 8 * H]},
        {"kind": "mdns_query", "names": ["_airplay._tcp.local",
                                         "_raop._tcp.local",
                                         "_companion-link._tcp.local"],
         "start": [3, 15], "every": [8 * M, 20 * M]},
        {"kind": "quic", "host": ["gateway.icloud.com", "www.apple.com"],
         "start": [60, 600], "every": [20 * M, 45 * M]},
    ],
    "iphone-agent": [
        "ios-baseline",
        {"kind": "https", "host": ["www.flexmls.com", "api.flexmls.com"],
         "path": "/mobile/", "ua": IOS_UA, "start": [60, 600],
         "every": [6 * M, 15 * M], "burst": [2, 6], "gap": [3, 20]},
        {"kind": "https", "host": "www.sentrilock.com",
         "path": "/api/showing", "ua": IOS_UA, "start": [300, 2400],
         "every": [40 * M, 120 * M]},
        {"kind": "tls_session", "host": "outlook.office365.com",
         "greeting_bytes": [500, 900], "ping_every": [8 * M, 15 * M],
         "start": [20, 120], "every": [60, 240]},
        {"kind": "reconnect", "start": [20 * M, 50 * M],
         "every": [35 * M, 80 * M], "off_for": [5, 40]},
    ],
    "iphone-frontdesk": [
        "iphone-agent",
        # J.O.E. app talking to the coffee machine (only this phone is
        # paired with it).
        {"kind": "tcp", "host": "JURA-Z10.lan", "port": 51515,
         "label": "joe", "send": [{"bytes": [16, 48]}, {"bytes": [16, 48]}],
         "read_for": [2, 6], "start": [120, 900], "every": [25 * M, 60 * M],
         "burst": [1, 3], "gap": [5, 30]},
    ],
    "ipad-docusign": [
        "ios-baseline",
        {"kind": "https", "host": ["na3.docusign.net", "account.docusign.com",
                                   "docucdn-a.akamaihd.net"],
         "path": "/Signing/StartInSession.aspx", "ua": IPAD_UA,
         "start": [300, 1800], "every": [40 * M, 90 * M], "burst": [5, 15],
         "gap": [5, 40]},
        {"kind": "mdns_query", "names": ["_ipp._tcp.local",
                                         "_universal._sub._ipp._tcp.local"],
         "start": [30, 300], "every": [30 * M, 60 * M]},
    ],

    # ------------------------------------------------------------ Android
    "android-baseline": [
        {"kind": "http", "host": "connectivitycheck.gstatic.com",
         "path": "/generate_204", "ua": "Dalvik/2.1.0 (Linux; U; Android "
         "14; SM-S911U Build/UP1A.231005.007)", "start": [1, 3],
         "every": [30 * M, 60 * M]},
        {"kind": "https", "host": "www.google.com", "path": "/generate_204",
         "ua": "Dalvik/2.1.0 (Linux; U; Android 14)", "start": [1, 4]},
        {"kind": "ntp", "server": "time.android.com", "start": [2, 10],
         "every": [60 * M, 120 * M]},
        {"kind": "tls_session", "host": "mtalk.google.com", "port": 5228,
         "greeting_bytes": [200, 400], "ping_every": [15 * M, 28 * M],
         "ping_bytes": [8, 24], "start": [3, 20], "every": [60, 300]},
        {"kind": "https", "host": ["play.googleapis.com",
                                   "android.clients.google.com",
                                   "www.googleapis.com",
                                   "firebaseinstallations.googleapis.com",
                                   "android.googleapis.com"],
         "path": "/", "ua": "Android-Finsky/42.0.23-31", "start": [30, 600],
         "every": [10 * M, 30 * M], "burst": [1, 3], "gap": [1, 10]},
        {"kind": "quic", "host": ["www.googleapis.com", "www.google.com"],
         "start": [60, 600], "every": [15 * M, 30 * M]},
    ],
    "android-agent": [
        "android-baseline",
        {"kind": "https", "host": ["www.flexmls.com", "api.flexmls.com"],
         "path": "/mobile/", "ua": ANDROID_UA, "start": [60, 600],
         "every": [6 * M, 15 * M], "burst": [2, 6], "gap": [3, 20]},
        {"kind": "https", "host": "www.sentrilock.com",
         "path": "/api/showing", "ua": ANDROID_UA, "start": [300, 2400],
         "every": [40 * M, 120 * M]},
        {"kind": "reconnect", "start": [25 * M, 60 * M],
         "every": [40 * M, 90 * M], "off_for": [5, 30]},
    ],
    "android-kiosk": [
        "android-baseline",
        {"kind": "https", "host": "app.envoy.com",
         "path": "/api/v3/locations/checkins", "ua": ANDROID_UA,
         "start": [10, 60], "every": [50, 90]},
    ],

    # ------------------------------------------------------------ Others
    "roku": [
        {"kind": "ntp", "server": "pool.ntp.org", "start": [2, 10],
         "every": [60 * M, 120 * M]},
        {"kind": "https", "host": ["scribe.logs.roku.com",
                                   "cooper.logs.roku.com",
                                   "giga.logs.roku.com",
                                   "austin.logs.roku.com",
                                   "ravm.tts.roku.com"],
         "path": "/", "method": "POST", "body_bytes": [500, 6000],
         "ua": "Roku/DVP-14.0 (14.0.4.5245-46)", "start": [10, 60],
         "every": [60, 150], "burst": [1, 3], "gap": [1, 6]},
        {"kind": "https", "host": ["api.roku.com", "amoeba.web.roku.com",
                                   "p.ads.roku.com", "image.roku.com"],
         "path": "/", "ua": "Roku/DVP-14.0", "start": [30, 300],
         "every": [5 * M, 15 * M]},
        {"kind": "ssdp_search", "st": "urn:dial-multiscreen-org:service:"
         "dial:1", "ua": "Roku/DVP-14.0 UPnP/1.0", "start": [10, 60],
         "every": [20 * M, 40 * M]},
    ],
    "samsung-tv-acr": [
        {"kind": "https", "host": ["acr-eu-prd.samsungcloud.tv",
                                   "acr0.samsungcloudsolution.com",
                                   "log-ingestion-eu.samsungacr.com"],
         "path": "/", "method": "POST", "body_bytes": [400, 2000],
         "start": [10, 60], "every": [50, 70]},
        {"kind": "https", "host": "log-config.samsungacr.com", "path": "/",
         "start": [30, 120], "every": [30 * M, 60 * M]},
    ],
    "jura": [
        {"kind": "ntp", "server": "pool.ntp.org", "start": [2, 10],
         "every": [2 * H, 4 * H]},
        {"kind": "https", "host": "joe-cloud.jura.com",
         "path": "/api/v1/machine/status", "method": "POST",
         "body_bytes": [200, 800], "ua": "JURA-WiFi-Connect/2.1",
         "start": [10, 60], "every": [5 * M, 12 * M]},
    ],
    "ubuntu-kiosk": [
        {"kind": "http", "host": "connectivity-check.ubuntu.com",
         "path": "/", "ua": "NetworkManager/1.46", "start": [1, 5],
         "every": [290, 310]},
        {"kind": "ntp", "server": "ntp.ubuntu.com", "start": [2, 10],
         "every": [30 * M, 60 * M]},
        {"kind": "https", "host": ["api.snapcraft.io",
                                   "dashboard.snapcraft.io",
                                   "login.ubuntu.com",
                                   "api.snapcraftcontent.com",
                                   "canonical-lgw01.cdn.snapcraftcontent.com"],
         "path": "/v2/snaps/refresh", "method": "POST",
         "body_bytes": [800, 3000], "ua": "snapd/2.66.1 (series 16; "
         "classic) ubuntu/24.04 (amd64) linux/6.8.0-51-generic",
         "start": [60, 600], "every": [90 * M, 3 * H], "burst": [2, 5],
         "gap": [1, 5]},
        {"kind": "http", "host": ["archive.ubuntu.com", "security.ubuntu.com"],
         "path": "/ubuntu/dists/noble-updates/InRelease",
         "ua": "Debian APT-HTTP/1.3 (2.7.14)", "start": [300, 1800],
         "every": [3 * H, 6 * H], "burst": [2, 4], "gap": [0.2, 2]},
        {"kind": "https", "host": "listings.{org_domain}",
         "path": "/signage/feed.json", "ua": ANDROID_UA.replace(
             "Linux; Android 14; SM-S911U", "X11; Linux x86_64").replace(
             " Mobile", ""), "start": [5, 20], "every": [55, 65]},
    ],
    "hp-mfp": [
        {"kind": "ntp", "server": "pool.ntp.org", "start": [2, 10],
         "every": [2 * H, 4 * H]},
        {"kind": "tls_session", "host": "chat.hpeprint.com", "port": 5223,
         "greeting_bytes": [300, 500], "ping_every": [5 * M, 10 * M],
         "start": [10, 60], "every": [120, 300]},
        {"kind": "https", "host": ["h10141.www1.hp.com", "www.hpeprint.com"],
         "path": "/", "ua": "HP-ChaiSOE/1.0", "start": [60, 600],
         "every": [60 * M, 120 * M]},
        # Scan-to-email with the address book's stored credentials.
        {"kind": "smtp", "host": "smtp.office365.com", "port": 587,
         "user": "scanner@{org_domain}", "password": "Scan2Email!",
         "from": "scanner@{org_domain}", "to": "frontdesk@{org_domain}",
         "starttls": True, "start": [300, 1800], "every": [25 * M, 60 * M]},
        # Scan-to-folder.
        {"kind": "smb_negotiate", "host": "FRONTDESK-PC.lan",
         "start": [600, 2400], "every": [30 * M, 90 * M]},
    ],
    "polycom-ringcentral": [
        {"kind": "https", "host": "ztp.polycom.com", "path": "/",
         "ua": "FileTransport PolycomVVX-VVX_450-UA/6.4.6.2554",
         "start": [2, 10]},
        {"kind": "https", "host": "pp.ringcentral.com",
         "path": "/polycom/{mac_nocolon}.cfg",
         "ua": "FileTransport PolycomVVX-VVX_450-UA/6.4.6.2554",
         "start": [5, 20], "every": [4 * H, 8 * H]},
        {"kind": "ntp", "server": "pool.ntp.org", "start": [2, 10],
         "every": [60 * M, 120 * M]},
        {"kind": "dns", "name": "_sip._udp.sip.ringcentral.com",
         "qtype": "SRV", "start": [8, 20], "every": [30 * M, 60 * M]},
        {"kind": "sip_register", "host": "sip.ringcentral.com", "port": 5090,
         "domain": "sip.ringcentral.com", "user": "16505551212",
         "ua": "PolycomVVX-VVX_450-UA/6.4.6.2554", "expires": 600,
         "start": [10, 30], "every": [280, 320]},
        {"kind": "rtp", "host": "sip.ringcentral.com", "port": [20000, 64999],
         "seconds": [30, 240], "pps": 50, "payload_bytes": 160,
         "start": [300, 1200], "every": [15 * M, 45 * M], "prob": 0.8},
    ],
    "linux-desktop": [
        {"kind": "http", "host": "connectivity-check.ubuntu.com",
         "path": "/", "ua": "NetworkManager/1.46", "start": [1, 5],
         "every": [290, 310]},
        {"kind": "ntp", "server": "ntp.ubuntu.com", "start": [2, 10],
         "every": [30 * M, 60 * M]},
    ],
}
