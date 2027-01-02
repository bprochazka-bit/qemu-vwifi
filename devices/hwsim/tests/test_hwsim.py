#!/usr/bin/env python3
"""
vwifi-hwsim against the real hub, with this script as the phone: the VMM's
side of vhost-user and the guest driver's side of the two virtqueues.

    make build/vwifi-medium build/vwifi-hwsim
    python3 devices/hwsim/tests/test_hwsim.py

HWSIM_BIN / VWIFI_MEDIUM point it at other builds (an ASan one, say).
"""
import array
import os
import random
import select
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import time
import mmap
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
HWSIM = os.environ.get("HWSIM_BIN", str(ROOT / "build/vwifi-hwsim"))
HUB = os.environ.get("VWIFI_MEDIUM", str(ROOT / "build/vwifi-medium"))

RADIO = bytes.fromhex("4215b2000000")
STA = bytes.fromhex("0215b2000000")
AP = bytes.fromhex("020000000a01")
BC = b"\xff" * 6
HDR = "<IHH6sBbIIIHHHHH2s"
NUM, BUF = 256, 4096
GPA, UVA, OFF = 0x100000, 0x7f0000000000, 0x2000
SIZE = 0x400000


def attr(t, v):
    return struct.pack("<HH", len(v) + 4, t) + v + b"\0" * (-len(v) % 4)


def nl(cmd, *attrs):
    body = b"".join(attrs)
    return struct.pack("<IHHII", 20 + len(body), 0x1c, 0, 0, 0) + bytes([cmd, 1, 0, 0]) + body


def parse(b):
    n, = struct.unpack_from("<I", b)
    out, o = {}, 20
    while o + 4 <= n:
        ln, t = struct.unpack_from("<HH", b, o)
        out[t] = b[o + 4:o + ln]
        o += (ln + 3) & ~3
    return b[16], out


def frame_80211(fc, ra, ta, bssid, body=b"x" * 40):
    return struct.pack("<HH", fc, 0) + ra + ta + bssid + b"\0\0" + body


def tx_msg(frame, cookie, freq=2437, rates=((4, 2), (0, 3), (-1, 0), (-1, 0)), flags=1, rcf=(0, 0, 0, 0)):
    return nl(2, attr(2, RADIO), attr(3, frame), attr(4, struct.pack("<I", flags)),
              attr(19, struct.pack("<I", freq)),
              attr(7, b"".join(struct.pack("<bB", *r) for r in rates)),
              attr(21, b"".join(struct.pack("<bH", r[0], f) for r, f in zip(rates, rcf))),
              attr(8, struct.pack("<Q", cookie)))


class Phone:
    def __init__(self, path):
        self.s = socket.socket(socket.AF_UNIX)
        self.s.connect(path)
        self.s.settimeout(5)
        self.fd = os.memfd_create("guest")
        os.ftruncate(self.fd, OFF + SIZE)
        self.m = mmap.mmap(self.fd, OFF + SIZE)
        self.kick = [os.eventfd(0, os.EFD_NONBLOCK) for _ in range(2)]
        self.call = [os.eventfd(0, os.EFD_NONBLOCK) for _ in range(2)]
        self.avail = [0, 0]
        self.used = [0, 0]
        self.free = list(range(NUM))

    def send(self, req, body=b"", fds=(), flags=1):
        anc = [(socket.SOL_SOCKET, socket.SCM_RIGHTS, array.array("i", fds))] if fds else []
        self.s.sendmsg([struct.pack("<III", req, flags, len(body)) + body], anc)

    def ask(self, req, body=b"", fds=(), flags=1):
        self.send(req, body, fds, flags)
        r, f, n = struct.unpack("<III", self.s.recv(12, socket.MSG_WAITALL))
        assert r == req and f & 4, (r, f)
        return self.s.recv(n, socket.MSG_WAITALL)

    # layout: ring q at q*0x4000 (desc 0, avail 0x1000, used 0x2000); buffers from 0x10000
    def buf(self, q, i):
        return 0x10000 + (q * NUM + i) * BUF

    def wr(self, off, b):
        self.m[OFF + off:OFF + off + len(b)] = b

    def rd(self, off, n):
        return self.m[OFF + off:OFF + off + n]

    def start(self):
        feats, = struct.unpack("<Q", self.ask(1))
        assert feats & (1 << 32) and feats & (1 << 30)
        proto, = struct.unpack("<Q", self.ask(15))
        self.send(16, struct.pack("<Q", proto))
        assert struct.unpack("<Q", self.ask(17))[0] == 2
        self.send(3)
        self.send(2, struct.pack("<Q", feats))
        self.mem()
        for q in (0, 1):
            self.ring(q)
        for i in range(NUM):
            self.offer_rx(i)
        os.eventfd_write(self.kick[1], 1)

    def mem(self):
        r = self.ask(5, struct.pack("<IIQQQQ", 1, 0, GPA, SIZE, UVA, OFF), [self.fd], flags=9)
        assert r == b"\0" * 8

    def ring(self, q, base=0):
        b = UVA + q * 0x4000
        self.send(8, struct.pack("<II", q, NUM))
        self.send(9, struct.pack("<IIQQQQ", q, 0, b, b + 0x2000, b + 0x1000, 0))
        self.send(10, struct.pack("<II", q, base))
        self.send(13, struct.pack("<Q", q), [self.call[q]])
        self.send(12, struct.pack("<Q", q), [self.kick[q]])
        self.send(18, struct.pack("<II", q, 1))

    def desc(self, q, i, addr, ln, flags=0, nxt=0):
        self.wr(q * 0x4000 + 16 * i, struct.pack("<QIHH", addr, ln, flags, nxt))

    def offer(self, q, head):
        self.wr(q * 0x4000 + 0x1004 + 2 * (self.avail[q] % NUM), struct.pack("<H", head))
        self.avail[q] = (self.avail[q] + 1) & 0xffff
        self.wr(q * 0x4000 + 0x1002, struct.pack("<H", self.avail[q]))

    def offer_rx(self, i, ln=3700):
        self.desc(1, i, GPA + self.buf(1, i), ln, 2)
        self.offer(1, i)

    def tx(self, msg, kick=True):
        self.reap()
        i = self.free.pop(0)
        self.wr(self.buf(0, i), msg)
        self.desc(0, i, GPA + self.buf(0, i), len(msg))
        self.offer(0, i)
        if kick:
            os.eventfd_write(self.kick[0], 1)

    def used_idx(self, q):
        return struct.unpack("<H", self.rd(q * 0x4000 + 0x2002, 2))[0]

    def reap(self):
        while self.used[0] != self.used_idx(0):
            i, _ = struct.unpack("<II", self.rd(0x2004 + 8 * (self.used[0] % NUM), 8))
            self.used[0] = (self.used[0] + 1) & 0xffff
            self.free.append(i)

    def rx(self, timeout=2.0):
        """The next message from the host, or None."""
        end = time.time() + timeout
        while self.used[1] == self.used_idx(1):
            left = end - time.time()
            if left <= 0:
                return None
            if select.select([self.call[1]], [], [], min(left, 0.2))[0]:
                os.eventfd_read(self.call[1])
        i, n = struct.unpack("<II", self.rd(0x4000 + 0x2004 + 8 * (self.used[1] % NUM), 8))
        self.used[1] = (self.used[1] + 1) & 0xffff
        b = bytes(self.rd(self.buf(1, i), n))
        self.offer_rx(i)
        os.eventfd_write(self.kick[1], 1)
        return parse(b)

    def rx_cmd(self, cmd, timeout=2.0):
        end = time.time() + timeout
        while (left := end - time.time()) > 0:
            m = self.rx(left)
            if m and m[0] == cmd:
                return m[1]
        return None


class Peer:
    """Another station on the hub."""
    def __init__(self, path, name, mac, freq):
        self.s = socket.socket(socket.AF_UNIX)
        self.s.connect(path)
        self.mac, self.freq, self.b = mac, freq, b""
        p = struct.pack("<I", 0x52495756) + name.encode() + b"\0"
        self.s.sendall(struct.pack(">I", len(p)) + p)
        self.tx(frame_80211(0x80, BC, mac, mac))

    def tx(self, f, rate=0x0B, flags=0, freq=None):
        h = struct.pack(HDR, 0x46495756, 2, len(f), f[10:16], rate, -30, 0, 0, flags,
                        freq or self.freq, 5, 0, 0, 0, b"\0\0")
        self.s.sendall(struct.pack(">I", len(h) + len(f)) + h + f)

    def rx(self, timeout=2.0):
        end = time.time() + timeout
        while True:
            if len(self.b) >= 4:
                n, = struct.unpack(">I", self.b[:4])
                if len(self.b) >= 4 + n:
                    m, self.b = self.b[4:4 + n], self.b[4 + n:]
                    if n > 40:
                        return struct.unpack(HDR, m[:40]), m[40:]
                    continue
            left = end - time.time()
            if left <= 0 or not select.select([self.s], [], [], left)[0]:
                return None
            d = self.s.recv(65536)
            if not d:
                return None
            self.b += d


class Rig:
    def __init__(self, *hub_args):
        self.d = tempfile.mkdtemp(prefix="hwsim")
        self.medium, self.vu = f"{self.d}/m.sock", f"{self.d}/vu.sock"
        self.log = open(f"{self.d}/log", "w+")
        self.hub = subprocess.Popen([HUB, self.medium, "-c", f"{self.d}/ctl", *hub_args], stderr=self.log, stdout=self.log)
        self.wait(self.medium)
        self.dut = subprocess.Popen([HWSIM, "-v", "-n", "phone", self.vu, self.medium], stderr=self.log)
        self.wait(self.vu)

    @staticmethod
    def wait(p):
        end = time.time() + 5
        while not os.path.exists(p):
            assert time.time() < end, p
            time.sleep(0.02)

    def ctl(self, line):
        s = socket.socket(socket.AF_UNIX)
        s.connect(f"{self.d}/ctl")
        s.sendall(line.encode() + b"\n")
        s.settimeout(1)
        return s.recv(65536).decode()

    def phone(self):
        p = Phone(self.vu)
        p.start()
        time.sleep(0.15)
        return p

    def alive(self):
        assert self.dut.poll() is None, "vwifi-hwsim died:\n" + open(f"{self.d}/log").read()[-3000:]

    def close(self):
        for p in (self.dut, self.hub):
            p.terminate()
            p.wait(5)
        assert self.dut.returncode == 0, open(f"{self.d}/log").read()[-3000:]


def test_frames_both_ways():
    r = Rig()
    try:
        p, ap = r.phone(), Peer(r.medium, "ap", AP, 2437)
        p.tx(tx_msg(frame_80211(0x40, BC, STA, BC), 7, flags=1))
        h, f = ap.rx()
        assert (h[3], h[4], h[9]) == (STA, 0x0B, 2437) and f[0] == 0x40, h
        st = p.rx_cmd(3)
        assert st[8] == struct.pack("<Q", 7) and not struct.unpack("<I", st[4])[0] & 4
        # a unicast frame is acknowledged, at the rate it went out at
        p.tx(tx_msg(frame_80211(0x88, AP, STA, AP), 8, rates=((7, 2), (0, 1), (-1, 0), (-1, 0)), rcf=(0x28, 0, 0, 0)))
        h, f = ap.rx()
        assert h[4] == 0x97 and h[8] & 4, h
        st = p.rx_cmd(3)
        assert struct.unpack("<I", st[4])[0] & 4 and st[7][:4] == b"\x07\x01\xff\x00", st
        # and the other way: signal, rate index, frequency, body
        body = bytes(range(200))
        ap.tx(frame_80211(0x08, STA, AP, AP, body), rate=0x0C)
        m = p.rx_cmd(2)
        assert m[1] == RADIO and m[3].endswith(body)
        assert struct.unpack("<i", m[6])[0] == -30 and struct.unpack("<I", m[5])[0] == 11
        assert struct.unpack("<I", m[19])[0] == 2437
        r.alive()
    finally:
        r.close()


def test_hears_channels_it_did_not_send_on():
    r = Rig()
    try:
        p, ap = r.phone(), Peer(r.medium, "ap", AP, 5180)
        p.tx(tx_msg(frame_80211(0x40, BC, STA, BC), 1))
        assert p.rx_cmd(3)
        ap.tx(frame_80211(0x80, BC, AP, AP), rate=0x87)
        m = p.rx_cmd(2)
        assert m and struct.unpack("<I", m[19])[0] == 5180
        assert struct.unpack("<I", m[5])[0] == 7      # 65 Mbit/s HT -> 54, index 7 at 5 GHz
    finally:
        r.close()


def test_block_ack_answers_an_aggregate():
    r = Rig()
    try:
        p, ap = r.phone(), Peer(r.medium, "ap", AP, 2437)
        p.tx(tx_msg(frame_80211(0x40, BC, STA, BC), 1))
        ap.rx()
        for i in range(3):
            f = bytearray(frame_80211(0x88, STA, AP, AP, b"\0\0" + b"d" * 60))
            f[22:24] = struct.pack("<H", (100 + i) << 4)
            ap.tx(bytes(f), rate=0x87, flags=1 | (5 << 8) | (2 if i == 2 else 0))
        h, f = ap.rx()
        assert f[0] == 0x94 and f[4:10] == AP and f[10:16] == STA
        assert struct.unpack("<HQ", f[18:28]) == (100 << 4, 7)
    finally:
        r.close()


def test_a_dead_link_is_reported_and_not_sent():
    r = Rig()
    try:
        p, ap = r.phone(), Peer(r.medium, "ap", AP, 2437)
        p.tx(tx_msg(frame_80211(0x40, BC, STA, BC), 1))
        assert p.rx_cmd(3) and ap.rx()
        for c in ("SET_MODEL snr_table", "SET_LOSS phone ap 1.0"):
            out = r.ctl(c)
            assert out.startswith("OK"), (c, out)
        time.sleep(1.3)                   # the hub reports every second
        p.tx(tx_msg(frame_80211(0x08, AP, STA, AP), 2))
        st = p.rx_cmd(3)
        assert not struct.unpack("<I", st[4])[0] & 4, "dead link acknowledged"
        assert st[7][:4] == b"\x04\x02\x00\x03", st[7]
        assert ap.rx(0.4) is None
    finally:
        r.close()


def test_airtime_holds_a_flood_back():
    r = Rig()
    try:
        p, ap = r.phone(), Peer(r.medium, "ap", AP, 2437)
        f = frame_80211(0x88, AP, STA, AP, b"\0\0" + b"z" * 1474)
        n, t = 200, time.time()
        for i in range(n):
            p.tx(tx_msg(f, i, rates=((7, 1), (-1, 0), (-1, 0), (-1, 0)), rcf=(8, 0, 0, 0)), kick=i % 20 == 19)
        seen = 0
        while seen < n and p.rx_cmd(3, 2):
            seen += 1
        mbps = n * 1500 * 8 / (time.time() - t) / 1e6
        assert seen == n, seen
        assert 20 < mbps < 70, f"{mbps:.0f} Mbit/s at MCS7"
        print(f"({mbps:.0f} Mbit/s at MCS 7) ", end="")
    finally:
        r.close()


def test_guest_reconnects_and_restarts_rings():
    r = Rig()
    try:
        p = r.phone()
        p.tx(tx_msg(frame_80211(0x40, BC, STA, BC), 1))
        assert p.rx_cmd(3)
        q, base = struct.unpack("<II", p.ask(11, struct.pack("<II", 0, 0)))
        assert (q, base) == (0, 1)
        p.ring(0, base)
        p.tx(tx_msg(frame_80211(0x40, BC, STA, BC), 2))
        assert p.rx_cmd(3)[8] == struct.pack("<Q", 2)
        p.s.close()
        time.sleep(0.1)
        p2 = r.phone()
        p2.tx(tx_msg(frame_80211(0x40, BC, STA, BC), 3))
        assert p2.rx_cmd(3)[8] == struct.pack("<Q", 3)
        r.alive()
    finally:
        r.close()


def test_big_frames_are_dropped_not_truncated():
    r = Rig()
    try:
        p, ap = r.phone(), Peer(r.medium, "ap", AP, 2437)
        p.tx(tx_msg(frame_80211(0x40, BC, STA, BC), 1))
        assert p.rx_cmd(3)
        ap.tx(frame_80211(0x08, STA, AP, AP, b"B" * 5000))
        ap.tx(frame_80211(0x08, STA, AP, AP, b"after"))
        # The AP's first beacon may come late, after the probe: skip it.
        while (m := p.rx_cmd(2)) and m[3][0] == 0x80:
            pass
        assert m and m[3].endswith(b"after"), m
    finally:
        r.close()


def test_hostile_guest():
    """Random damage to messages, descriptors and ring indexes: the daemon
    may stop a ring or drop the guest, never crash; a new guest then works."""
    rng = random.Random(4)
    r = Rig()
    try:
        ap = Peer(r.medium, "ap", AP, 2437)
        good = tx_msg(frame_80211(0x88, AP, STA, AP), 9)
        end = time.time() + 12
        rounds = 0
        while time.time() < end and rounds < 60:
            rounds += 1
            p = r.phone()
            for _ in range(60):
                b = bytearray(good[:rng.choice((len(good), rng.randrange(len(good))))])
                for _ in range(rng.randrange(6)):
                    if b:
                        b[rng.randrange(len(b))] = rng.choice((0, 1, 0xff, rng.randrange(256)))
                p.tx(bytes(b), kick=False)
            k = rounds % 6
            if k == 1:
                p.desc(0, 3, rng.choice((0, GPA + SIZE - 4, 2**64 - 8)), 0xffffffff)
            elif k == 2:
                p.desc(0, 3, GPA, 16, 1, 3)               # a loop
            elif k == 3:
                p.desc(0, 3, GPA, 16, 1, 0xffff)
            elif k == 4:
                p.wr(0x1002, struct.pack("<H", rng.randrange(65536)))
            elif k == 5:
                p.desc(1, 0, 2**63, 4000, 2)
                p.desc(1, 1, GPA, 4000, 0)
            os.eventfd_write(p.kick[0], 1)
            ap.tx(frame_80211(0x08, STA, AP, AP))
            time.sleep(0.02)
            if k == 0:
                try:
                    for _ in range(20):
                        p.send(rng.randrange(40), rng.randbytes(rng.randrange(0, 80)))
                except OSError:
                    pass
            p.s.close()
            r.alive()
        time.sleep(0.2)
        p = r.phone()
        p.tx(tx_msg(frame_80211(0x40, BC, STA, BC), 77))
        assert p.rx_cmd(3)[8] == struct.pack("<Q", 77)
        r.alive()
    finally:
        r.close()


if __name__ == "__main__":
    bad = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and (len(sys.argv) < 2 or sys.argv[1] in name):
            print(f"  {name} ... ", end="", flush=True)
            try:
                fn()
                print("ok")
            except Exception as e:  # noqa: BLE001
                bad += 1
                print(f"FAIL: {type(e).__name__}: {e}")
    sys.exit(1 if bad else 0)
