#
# vwifi-pseudohost - Ubuntu listing-display kiosk profile
#
# SPDX-License-Identifier: GPL-2.0-or-later
#
# A small form-factor PC running Ubuntu with Chromium in kiosk mode,
# showing the brokerage's listings on a window display.  Outbound it is
# all Ubuntu: NetworkManager's connectivity check every five minutes,
# snapd refreshes, APT, NTP, and Chromium polling the signage feed.
# Inbound it left SSH open - kiosks often do.
#
from ..host import PseudoHost
from ..netservices import BannerService


class UbuntuKiosk(PseudoHost):
    persona = "ubuntu-kiosk"
    os_ttl = 64
    hostname = "LISTING-DISPLAY"
    mac_oui = bytes.fromhex("444988")          # Intel Corporate (NUC)
    icmp = True
    dhcp_params = "linux"
    services = [lambda: BannerService(
        22, b"SSH-2.0-OpenSSH_9.6p1 Ubuntu-3ubuntu13.5\r\n", name="ssh")]
    traffic = ["ubuntu-kiosk"]
