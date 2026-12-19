#
# vwifi-pseudohost - Android phone / tablet profiles
#
# SPDX-License-Identifier: GPL-2.0-or-later
#
# Android on Wi-Fi: per-SSID randomized MAC (the default since Android
# 10), DHCP option 60 "android-dhcp-<ver>" with Android's parameter list,
# and the android-baseline stream: generate_204 connectivity checks on
# join, an FCM socket to mtalk.google.com:5228 held open with heartbeats,
# NTP to time.android.com, and Play Services sync.  No inbound services:
# a phone answers nothing on the LAN.
#
from ..host import PseudoHost
from ..traffic_plans import ANDROID_UA


class AndroidPhone(PseudoHost):
    persona = "android-phone"
    os_ttl = 64
    hostname = "Galaxy-S23"
    mac_policy = "private"
    icmp = True
    dhcp_vendor_class = "android-dhcp-14"
    dhcp_params = "android"
    user_agent = ANDROID_UA
    services = []
    traffic = ["android-agent"]


class AndroidKiosk(AndroidPhone):
    """A front-desk visitor check-in tablet: always on, MDM-managed (so
    it keeps its factory MAC), polling the check-in service."""
    persona = "android-kiosk"
    hostname = "Galaxy-Tab-A9"
    mac_policy = "oui"
    mac_oui = bytes.fromhex("9c73b1")          # Samsung Electronics
    traffic = ["android-kiosk"]
