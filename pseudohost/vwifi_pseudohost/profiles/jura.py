#
# vwifi-pseudohost - JURA coffee machine (Smart/WiFi Connect) profile
#
# SPDX-License-Identifier: GPL-2.0-or-later
#
# A bean-to-cup machine with JURA's Wi-Fi dongle (an ESP-class 2.4 GHz
# module, hence the Espressif OUI).  On the LAN it listens for the J.O.E.
# app on TCP 51515 and answers a UDP 51515 discovery broadcast; only the
# front desk assistant's iPhone is paired with it.  Outbound it keeps a
# vendor-cloud status upload going.  The J.O.E. payloads are opaque here
# (the real protocol obfuscates its serial commands): what matters for a
# survey is who talks to whom, on which port, and how often.
#
from ..host import PseudoHost
from ..services import TCPService, UDPService


class JoeService(TCPService):
    name = "jura-joe"
    tcp_ports = (51515,)

    def on_data(self, conn, data):
        import os
        conn.send(os.urandom(max(8, min(64, len(data)))))


class JoeDiscovery(UDPService):
    name = "jura-disc"
    port = 51515

    def handle(self, src_ip, src_port, payload):
        return ("JURA;Z10;%s;TT237W" % self.host.hostname).encode()


class JuraCoffee(PseudoHost):
    persona = "jura"
    os_ttl = 64
    hostname = "JURA-Z10"
    mac_oui = bytes.fromhex("48e729")          # Espressif
    icmp = True
    dhcp_params = "embedded"
    services = [JoeService, JoeDiscovery]
    traffic = ["jura"]
