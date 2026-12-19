#
# vwifi-pseudohost - traffic generation, wired link, reconnect pieces
#
# SPDX-License-Identifier: GPL-2.0-or-later
#
import os
import struct
import sys
import unittest
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.dirname(__file__))

from tcp_client import ServerHost                       # noqa: E402
from vwifi_pseudohost import dhcp, dnsclient, netstack  # noqa: E402
from vwifi_pseudohost import ieee80211 as dot11         # noqa: E402
from vwifi_pseudohost import link as linkmod            # noqa: E402
from vwifi_pseudohost import station as stmod           # noqa: E402
from vwifi_pseudohost import tcp                         # noqa: E402
from vwifi_pseudohost import traffic                     # noqa: E402
from vwifi_pseudohost.profiles import PROFILES          # noqa: E402
from vwifi_pseudohost.traffic_plans import PLANS        # noqa: E402

SCHED_KEYS = {"kind", "start", "every", "burst", "gap", "prob"}


class PlanTests(unittest.TestCase):
    def test_every_plan_resolves_and_every_kind_exists(self):
        for name in PLANS:
            flows = traffic.load_flows([name])
            self.assertTrue(flows, name)
            for f in flows:
                fn = "_act_" + f["kind"].replace("-", "_")
                self.assertTrue(hasattr(traffic.TrafficEngine, fn),
                                "%s: unknown kind %s" % (name, f["kind"]))

    def test_profile_default_plans_exist(self):
        for pname, cls in PROFILES.items():
            traffic.load_flows(list(getattr(cls, "traffic", ()) or ()))

    def test_unknown_plan_is_an_error(self):
        with self.assertRaises(ValueError):
            traffic.load_flows(["no-such-plan"])

    def test_json_file_plans(self):
        import json
        import tempfile
        with tempfile.NamedTemporaryFile("w", suffix=".json",
                                         delete=False) as f:
            json.dump({"plans": {"x": ["jura", {"kind": "dns",
                                                "name": "a.example"}]},
                       "use": ["x"]}, f)
        try:
            flows = traffic.load_flows([], [f.name])
            self.assertEqual(flows[-1]["name"], "a.example")
            self.assertEqual(len(flows), len(PLANS["jura"]) + 1)
        finally:
            os.unlink(f.name)


class DNSTests(unittest.TestCase):
    def test_query_and_compressed_answer(self):
        q = dnsclient.build_query(0x1234, "www.msftconnecttest.com")
        self.assertEqual(q[:2], b"\x12\x34")
        # answer with a compression pointer back to the question name
        resp = bytearray(q)
        resp[2:4] = b"\x81\x80"
        resp[6:8] = b"\x00\x01"
        resp += b"\xc0\x0c" + struct.pack(">HHIH", 1, 1, 300, 4) + \
            bytes([13, 107, 4, 52])
        qid, rcode, ans = dnsclient.parse_response(bytes(resp))
        self.assertEqual((qid, rcode), (0x1234, 0))
        self.assertEqual(ans, [(1, "13.107.4.52", 300)])


class _NoopHandler:
    def __init__(self):
        self.errors = []

    def on_error(self, conn, reason):
        self.errors.append(reason)


class TCPRetransmitTests(unittest.TestCase):
    def test_syn_is_retransmitted_then_abandoned(self):
        srv = ServerHost()
        srv.stack.arp_cache[netstack.ip_bytes("192.168.9.50")] = (
            b"\x02" * 6, 1e18)
        h = _NoopHandler()
        clock = [1000.0]
        with mock.patch.object(tcp.time, "monotonic",
                               side_effect=lambda: clock[0]):
            srv.tcp.connect("192.168.9.50", 443, h)
            syns = lambda: [s for s in srv.station.sent  # noqa: E731
                            if s[1] == dot11.ETH_P_IP]
            self.assertEqual(len(syns()), 1)
            for _ in range(tcp.MAX_RETRIES + 2):
                clock[0] += tcp.RTO_MAX + 1
                srv.tcp.tick()
        self.assertEqual(len(syns()), 1 + tcp.MAX_RETRIES)
        self.assertEqual(h.errors, ["timeout"])
        self.assertFalse(srv.tcp.conns)

    def test_syn_carries_mss_option(self):
        srv = ServerHost()
        srv.stack.arp_cache[netstack.ip_bytes("192.168.9.50")] = (
            b"\x02" * 6, 1e18)
        srv.tcp.connect("192.168.9.50", 80, _NoopHandler())
        ip = srv.station.sent[-1][2]
        seg = ip[20:]
        self.assertEqual(seg[12] >> 4, 6)              # 24-byte header
        self.assertEqual(seg[20:24], struct.pack(">BBH", 2, 4, tcp.MSS))


class PaddingTests(unittest.TestCase):
    def test_ethernet_padding_is_not_payload(self):
        srv = ServerHost()
        got = []
        srv.stack.register_udp(9, lambda *a: got.append(a[4]))
        udp = struct.pack(">HHHH", 1234, 9, 8 + 2, 0) + b"hi"
        pkt = srv.stack._build_ip(netstack.ip_bytes("192.168.9.7"),
                                  srv.stack.ip, netstack.IPPROTO_UDP, udp)
        srv.station.on_eth_rx(b"\x02" * 6, srv.mac, dot11.ETH_P_IP,
                              pkt + bytes(16))           # padded
        self.assertEqual(got, [b"hi"])


class _FakeClient:
    def __init__(self):
        self.sent = []
        self.sock = object()

    def send_frame(self, frame, tx_mac, **kw):
        self.sent.append(frame)

    def send_hello(self):
        pass

    def set_channel(self, *a, **k):
        pass

    def close(self):
        self.sock = None


class StationDeauthTests(unittest.TestCase):
    def _joined(self):
        st = stmod.Station(_FakeClient(), "Net", mac=b"\x02\x00\x00\x00\x00\x01")
        st.bssid = b"\xa0\x40\xa0\x48\x56\x01"
        st.state = stmod.ST_RUN
        return st

    def test_broadcast_deauth_from_our_ap_drops_the_link(self):
        st = self._joined()
        f = dot11.mgmt_header(dot11.STYPE_DEAUTH, dot11.BROADCAST, st.bssid,
                              st.bssid, 1) + struct.pack("<H", 7)
        st._on_mgmt(dot11.STYPE_DEAUTH, bytes(f))
        self.assertEqual(st.state, stmod.ST_FAILED)

    def test_disassoc_and_foreign_bss(self):
        st = self._joined()
        other = b"\x02\x99\x99\x99\x99\x99"
        f = dot11.mgmt_header(dot11.STYPE_DEAUTH, dot11.BROADCAST, other,
                              other, 1) + struct.pack("<H", 7)
        st._on_mgmt(dot11.STYPE_DEAUTH, bytes(f))
        self.assertEqual(st.state, stmod.ST_RUN)        # not our BSS
        f = dot11.mgmt_header(dot11.STYPE_DISASSOC, st.mac, st.bssid,
                              st.bssid, 2) + struct.pack("<H", 8)
        st._on_mgmt(dot11.STYPE_DISASSOC, bytes(f))
        self.assertEqual(st.state, stmod.ST_FAILED)

    def test_reset_forgets_the_association(self):
        st = self._joined()
        st.keys.ptk_aes = object()
        st.reset()
        self.assertIsNone(st.bssid)
        self.assertIsNone(st.keys.ptk_aes)
        self.assertEqual(st.state, stmod.ST_IDLE)


class StationAddressFilterTests(unittest.TestCase):
    def test_other_stations_eapol_is_ignored(self):
        st = stmod.Station(_FakeClient(), "Net",
                           mac=b"\x02\x00\x00\x00\x00\x01")
        st.bssid = b"\xa0\x40\xa0\x48\x56\x01"
        st.state = stmod.ST_HANDSHAKE
        seen = []
        st._on_eapol = lambda src, sdu: seen.append(src)
        other = b"\x02\x00\x00\x00\x00\x02"
        eapol = b"\x02\x03\x00\x5f" + bytes(95)
        for ra in (other, st.mac):
            f = dot11.build_data_fromds(st.bssid, st.bssid, ra,
                                        (dot11.ETH_P_PAE, eapol)) \
                if hasattr(dot11, "build_data_fromds") else None
            if f is None:
                self.skipTest("no build_data_fromds")
            st._on_data(bytes(f))
        self.assertEqual(len(seen), 1)


class DHCPFingerprintTests(unittest.TestCase):
    def test_vendor_class_and_param_list(self):
        srv = ServerHost()
        c = dhcp.DHCPClient(srv.stack, hostname="LAPTOP-1",
                            vendor_class="MSFT 5.0",
                            param_list=dhcp.PARAM_LISTS["windows"])
        c.start()
        ip = srv.station.sent[-1][2]
        opts = dhcp.DHCPClient._parse_opts(ip[28 + 240:])
        self.assertEqual(opts[dhcp.OPT_VENDOR_CLASS], b"MSFT 5.0")
        self.assertEqual(list(opts[dhcp.OPT_PARAM_LIST]),
                         dhcp.PARAM_LISTS["windows"])


class WiredLinkFramingTests(unittest.TestCase):
    def test_send_and_receive_ethernet(self):
        r, w = os.pipe()
        lk = linkmod.WiredLink("br0", b"\x02\x00\x00\x00\x00\x05",
                               ifname="t")
        lk.fd = w
        lk.state = linkmod.ST_RUN
        self.assertTrue(lk.send_eth(b"\xff" * 6, 0x0806, b"abc"))
        frame = os.read(r, 100)
        self.assertEqual(len(frame), 60)                # padded
        self.assertEqual(frame[6:12], lk.mac)
        self.assertEqual(frame[12:14], b"\x08\x06")
        got = []
        lk.on_eth_rx = lambda *a: got.append(a)
        lk._on_frame(lk.mac + b"\x02" * 6 + b"\x08\x00" + b"x" * 20)
        lk._on_frame(b"\x02\x11" * 3 + b"\x02" * 6 + b"\x08\x00" + b"y")
        self.assertEqual(len(got), 1)                   # foreign unicast
        self.assertEqual(got[0][2], 0x0800)
        os.close(r)
        os.close(w)

    def test_tap_name(self):
        self.assertEqual(linkmod.tap_name_for("escrow01"), "ph-escrow01")
        self.assertLessEqual(len(linkmod.tap_name_for("x" * 40)), 15)


if __name__ == "__main__":
    unittest.main()
