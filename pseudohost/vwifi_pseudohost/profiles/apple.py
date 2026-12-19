#
# vwifi-pseudohost - Apple iPhone / iPad profiles
#
# SPDX-License-Identifier: GPL-2.0-or-later
#
# What an iOS device looks like on a LAN: a private (per-SSID random,
# locally administered) Wi-Fi address, the iOS DHCP parameter list, a
# Bonjour presence (_companion-link / _rdlink, which every iPhone and
# iPad publishes for Continuity), and the self-originated stream of the
# ios-baseline plan: captive.apple.com on join, time.apple.com, an APNs
# courier connection on 5223 held open with keepalives, iCloud/OCSP/
# Apple service lookups, and mDNS browsing for AirPlay targets.
#
from ..host import PseudoHost
from ..mdns import Advert, MDNSResponder
from ..traffic_plans import IOS_UA, IPAD_UA


def _ios_adverts(host):
    rp = host.mac.hex()[-12:].upper()
    return [
        Advert("_companion-link._tcp.local", host.hostname, 49153,
               [b"rpMac=0", ("rpHN=%s" % rp[:12]).encode(), b"rpFl=0x20000",
                b"rpHA=" + rp[:12].lower().encode(), b"rpVr=620.13.1",
                b"rpAD=" + rp[:12].lower().encode()]),
        Advert("_rdlink._tcp.local", host.hostname, 49154, []),
    ]


def _ios_mdns():
    return MDNSResponder(advert_factory=_ios_adverts, announce_period=0.0)


class IPhone(PseudoHost):
    persona = "iphone"
    os_ttl = 64
    hostname = "iPhone"
    mac_policy = "private"
    icmp = True
    dhcp_params = "macos-ios"
    user_agent = IOS_UA
    services = [_ios_mdns]
    traffic = ["iphone-agent"]


class IPhoneFrontDesk(IPhone):
    """The front desk assistant's phone - the one paired to the coffee
    machine, so it also runs J.O.E. sessions against it."""
    persona = "iphone-frontdesk"
    traffic = ["iphone-frontdesk"]


class IPad(IPhone):
    persona = "ipad"
    hostname = "iPad"
    user_agent = IPAD_UA
    traffic = ["ipad-docusign"]
