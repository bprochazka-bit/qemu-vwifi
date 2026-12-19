#
# vwifi-pseudohost - a small asynchronous DNS stub resolver
#
# SPDX-License-Identifier: GPL-2.0-or-later
#
# Client-side DNS over the netstack's UDP: build a query, send it to the
# resolver the DHCP lease handed out, match the answer by id, and call
# back with the addresses.  It is what turns a traffic plan's hostnames
# ("www.msftconnecttest.com") into the lookups a real device makes, in
# the order and with the record types it makes them - the DNS stream is
# often the single most telling thing a passive observer sees.
#
# Callbacks run from the host loop; nothing here blocks.
#
import os
import random
import struct
import time

from . import netstack

T_A = 1
T_AAAA = 28
T_SRV = 33
T_PTR = 12
T_HTTPS = 65
CLASS_IN = 1

QTYPES = {"A": T_A, "AAAA": T_AAAA, "SRV": T_SRV, "PTR": T_PTR,
          "HTTPS": T_HTTPS}


def encode_name(name):
    out = bytearray()
    for label in name.rstrip(".").split("."):
        b = label.encode("idna") if label else b""
        if b:
            out.append(len(b))
            out += b[:63]
    out.append(0)
    return bytes(out)


def build_query(qid, name, qtype=T_A, rd=True):
    hdr = struct.pack(">HHHHHH", qid, 0x0100 if rd else 0, 1, 0, 0, 0)
    return hdr + encode_name(name) + struct.pack(">HH", qtype, CLASS_IN)


def _skip_name(buf, off):
    while off < len(buf):
        n = buf[off]
        if n == 0:
            return off + 1
        if n & 0xC0 == 0xC0:
            return off + 2
        off += 1 + n
    return off


def _read_name(buf, off, depth=0):
    labels = []
    while off < len(buf) and depth < 16:
        n = buf[off]
        if n == 0:
            off += 1
            break
        if n & 0xC0 == 0xC0:
            ptr = ((n & 0x3F) << 8) | buf[off + 1]
            name, _ = _read_name(buf, ptr, depth + 1)
            labels.append(name)
            off += 2
            break
        labels.append(buf[off + 1:off + 1 + n].decode("ascii", "replace"))
        off += 1 + n
    return ".".join(l for l in labels if l), off


def parse_response(buf):
    """Return (qid, rcode, answers) where answers is a list of
    (rtype, value, ttl); value is an IP string, or (prio, weight, port,
    target) for SRV."""
    if len(buf) < 12:
        return None
    qid, flags, qd, an, _ns, _ar = struct.unpack_from(">HHHHHH", buf, 0)
    rcode = flags & 0x0F
    off = 12
    for _ in range(qd):
        off = _skip_name(buf, off) + 4
    answers = []
    for _ in range(an):
        off = _skip_name(buf, off)
        if off + 10 > len(buf):
            break
        rtype, _cls, ttl, rdlen = struct.unpack_from(">HHIH", buf, off)
        off += 10
        rdata = buf[off:off + rdlen]
        if rtype == T_A and rdlen == 4:
            answers.append((rtype, netstack.ip_str(rdata), ttl))
        elif rtype == T_AAAA and rdlen == 16:
            answers.append((rtype, rdata.hex(), ttl))
        elif rtype == T_SRV and rdlen >= 7:
            prio, weight, port = struct.unpack_from(">HHH", rdata, 0)
            target, _ = _read_name(buf, off + 6)
            answers.append((rtype, (prio, weight, port, target), ttl))
        off += rdlen
    return qid, rcode, answers


class Resolver:
    """One per host.  resolve(name, cb) -> cb(list_of_ipv4_strings)."""

    TIMEOUT = 2.0
    RETRIES = 2

    def __init__(self, host):
        self.host = host
        self.stack = host.stack
        self.cache = {}                  # (name, qtype) -> (expiry, answers)
        self.pending = {}                # qid -> dict
        self._port = None

    def _ensure_port(self):
        if self._port is None:
            self._port = self.stack.bind_ephemeral_udp(self._on_udp)
        return self._port

    def server(self):
        return self.stack.dns

    # -- public ---------------------------------------------------------------
    def resolve(self, name, callback, qtype="A", also_aaaa=False):
        """Look a name up; callback(answers) with IPv4 strings for A (or
        SRV tuples), [] on failure.  also_aaaa sends the parallel AAAA
        query dual-stack clients make (its answer is ignored)."""
        qt = QTYPES.get(qtype, qtype) if isinstance(qtype, str) else qtype
        key = (name.lower(), qt)
        hit = self.cache.get(key)
        if hit and hit[0] > time.monotonic():
            callback(hit[1])
            return
        if self.server() is None or self.stack.ip is None:
            callback([])
            return
        self._send(name, qt, callback)
        if also_aaaa and qt == T_A:
            self._send(name, T_AAAA, None)

    def query_only(self, name, qtype="A"):
        """Fire a lookup whose answer nobody needs (background chatter)."""
        self.resolve(name, lambda _a: None, qtype)

    # -- internals --------------------------------------------------------------
    def _send(self, name, qt, callback):
        qid = random.randint(1, 0xFFFF)
        while qid in self.pending:
            qid = random.randint(1, 0xFFFF)
        self.pending[qid] = {"name": name, "qt": qt, "cb": callback,
                             "sent": time.monotonic(), "tries": 0}
        self._tx(qid)

    def _tx(self, qid):
        p = self.pending[qid]
        port = self._ensure_port()
        self.stack.send_udp(self.server(), 53, build_query(qid, p["name"],
                                                           p["qt"]),
                            src_port=port)

    def _on_udp(self, src_ip, src_port, dst_ip, dst_port, payload):
        r = parse_response(payload)
        if r is None:
            return
        qid, rcode, answers = r
        p = self.pending.pop(qid, None)
        if p is None:
            return
        qt = p["qt"]
        vals = [v for (t, v, _ttl) in answers if t == qt]
        ttl = min([a[2] for a in answers] or [60])
        ttl = max(30, min(ttl, 3600))
        if vals:
            self.cache[(p["name"].lower(), qt)] = (time.monotonic() + ttl,
                                                    vals)
        if p["cb"]:
            p["cb"](vals)

    def tick(self):
        now = time.monotonic()
        for qid, p in list(self.pending.items()):
            if now - p["sent"] < self.TIMEOUT:
                continue
            if p["tries"] >= self.RETRIES:
                del self.pending[qid]
                if p["cb"]:
                    p["cb"]([])
                continue
            p["tries"] += 1
            p["sent"] = now
            self._tx(qid)


def _rand_id():
    return struct.unpack(">H", os.urandom(2))[0]
