#!/usr/bin/env python3
"""
Userspace regression harness for the audit fixes on this branch.

Spawns ./vwifi-medium on temporary sockets and exercises every fix that
can be exercised without a real kernel module / QEMU VM. Kernel-side
fixes (driver V1 acceptance H2, driver locking H3, relay buffer H6)
need a real kernel + module + VM and are NOT covered here -- see
tests/README.md for the manual procedure.

Usage:
    make userspace
    python3 medium/tests/harness.py
    # or
    make test

Exit code: 0 = all pass, 1 = at least one fail, 2 = harness setup error.
"""

import os
import shutil
import signal
import socket
import struct
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

# tests/ -> medium/ -> repo root
REPO_ROOT = Path(__file__).resolve().parents[2]

# The top-level Makefile builds into build/. Overridable so the harness can
# be pointed at an installed or otherwise-located hub.
MEDIUM_BIN = Path(os.environ.get('VWIFI_MEDIUM', REPO_ROOT / 'build' / 'vwifi-medium'))


# =====================================================================
# Wire-format helpers (must match vwifi.h)
# =====================================================================
VWIFI_MAGIC = 0x46495756   # "VWIF"
HDR_V2_FMT  = '<I H H 6s B b I I I H H H H H 2s'  # 40 bytes
HDR_V2_SIZE = struct.calcsize(HDR_V2_FMT)
assert HDR_V2_SIZE == 40, HDR_V2_SIZE

# Channel flags (mirror vwifi.h VWIFI_CHAN_FLAG_*)
CHF_2GHZ      = 0x0001
CHF_5GHZ      = 0x0002
CHF_HT20      = 0x0004
CHF_HT40PLUS  = 0x0008
CHF_HT40MINUS = 0x0010
CHF_VHT80     = 0x0020
CHF_VHT160    = 0x0040
CHF_VHT80_80  = 0x0080
CHF_HE20      = 0x0100
CHF_HE40      = 0x0200
CHF_HE80      = 0x0400
CHF_HE160     = 0x0800

# Common channel center frequencies (MHz)
CH1, CH6, CH11             = 2412, 2437, 2462
CH36, CH40, CH44, CH48     = 5180, 5200, 5220, 5240
CH52, CH56, CH60, CH64     = 5260, 5280, 5300, 5320
CH149                      = 5745

# VHT80 block centers (5 GHz)
VHT80_CENTER_36_48 = 5210   # block covering ch36-ch48
VHT80_CENTER_52_64 = 5290   # block covering ch52-ch64
VHT160_CENTER_36_64 = 5250  # 160 MHz block covering ch36-ch64


def make_frame(tx_mac: bytes,
               channel_freq: int = 0,
               channel_bond_freq: int = 0,
               channel_flags: int = 0,
               center_freq1: int = 0,
               center_freq2: int = 0,
               payload: bytes = b'\x00' * 32,
               rate_code: int = 0x0B,
               flags: int = 0) -> bytes:
    """Build a complete wire message: [len_be][hdr V2][payload].

    All channel fields default to 0 which is the "unknown / broadcast"
    sentinel; pass real values to exercise the hub's channel-aware
    filter.
    """
    assert len(tx_mac) == 6
    frame_len = len(payload)
    hdr = struct.pack(
        HDR_V2_FMT,
        VWIFI_MAGIC,
        2,                      # version
        frame_len,
        tx_mac,
        rate_code,
        -30,                    # rssi
        0, 0,                   # tsf_lo, tsf_hi
        flags,                  # flags (TTL=0; hub stamps it)
        channel_freq,
        channel_flags,
        channel_bond_freq,
        center_freq1,
        center_freq2,
        b'\x00\x00',            # reserved
    )
    wire = hdr + payload
    return struct.pack('!I', len(wire)) + wire


HELLO_MAGIC = 0x52495756   # "VWIR"
HELLO_FLAG_PHYSICAL = 0x01
HELLO_FLAG_LINKS = 0x02
HELLO_FLAG_NODE = 0x08
LINKS_MAGIC = 0x4c495756   # "VWIL"
HELLO_FLAG_AIR = 0x04
AIR_MAGIC = 0x41495756     # "VWIA"
FRAME_F_DELIVERED = 0x04


def make_hello(node_id: str, physical: bool = False, links: bool = False,
               air: bool = False, node: bool = False) -> bytes:
    """Build a hello/registration message: [len_be][HELLO_MAGIC][node_id\\0][flags?].

    `physical=True` appends the flag byte that marks the peer as a real
    radio (the phys bridge), so the hub exempts its links from the
    simulated physics model. `node=True` sets FLAG_NODE, which tells the
    hub a peer arriving over TCP is a single radio (vwifi-connect), to be
    channel-filtered like a local node rather than treated as an inter-hub
    trunk.
    """
    payload = struct.pack('<I', HELLO_MAGIC) + node_id.encode() + b'\x00'
    if physical or links or air or node:
        payload += bytes([(HELLO_FLAG_PHYSICAL if physical else 0) |
                          (HELLO_FLAG_LINKS if links else 0) |
                          (HELLO_FLAG_AIR if air else 0) |
                          (HELLO_FLAG_NODE if node else 0)])
    return struct.pack('!I', len(payload)) + payload


# =====================================================================
# Harness
# =====================================================================
class Harness:
    def __init__(self):
        self.tmp = Path(tempfile.mkdtemp(prefix='vwifi-test-'))
        self.sock = self.tmp / 'medium.sock'
        self.ctl  = self.tmp / 'medium.ctl'
        self.log  = self.tmp / 'hub.log'
        self.hub: subprocess.Popen | None = None
        self.tcp_port: int | None = None
        self.passed = 0
        self.failed = 0
        self.failures: list[tuple[str, str]] = []

    # ---- hub lifecycle ----
    def start_hub(self, tcp_port: int | None = None):
        binary = MEDIUM_BIN
        if not binary.exists():
            sys.exit(f'FATAL: {binary} not built. Run "make userspace" first.')
        # remove leftover sockets if a previous run died
        for p in (self.sock, self.ctl):
            if p.exists():
                p.unlink()
        self.tcp_port = tcp_port
        cmd = [str(binary), str(self.sock), '-c', str(self.ctl)]
        if tcp_port is not None:
            cmd += ['-t', str(tcp_port)]
        self.hub = subprocess.Popen(
            cmd,
            stdout=open(self.log, 'w'),
            stderr=subprocess.STDOUT,
            cwd=str(self.tmp),
        )
        # wait for both sockets to appear
        deadline = time.time() + 2.0
        while time.time() < deadline:
            if self.sock.exists() and self.ctl.exists():
                # one extra beat so listen() is in place
                time.sleep(0.05)
                return
            if self.hub.poll() is not None:
                sys.exit(f'FATAL: hub exited early. Log:\n{self.log.read_text()}')
            time.sleep(0.02)
        sys.exit(f'FATAL: hub did not bind sockets in 2s. Log:\n{self.log.read_text()}')

    def stop_hub(self):
        if not self.hub:
            return
        if self.hub.poll() is None:
            self.hub.terminate()
            try:
                self.hub.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.hub.kill()
                self.hub.wait()
        self.hub = None

    def restart_hub(self, tcp_port: int | None = None):
        self.stop_hub()
        self.start_hub(tcp_port=tcp_port)

    def bridge_conn(self) -> socket.socket:
        """Open a TCP connection to the hub's bridge port. The hub treats
        TCP peers as inter-hub bridges (is_bridge=1)."""
        assert self.tcp_port is not None, 'hub started without a TCP port'
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.connect(('127.0.0.1', self.tcp_port))
        return s

    def cleanup(self):
        self.stop_hub()
        shutil.rmtree(self.tmp, ignore_errors=True)

    # ---- control protocol ----
    def ctl_cmd(self, cmd: str, timeout: float = 2.0) -> str:
        """Send one command on the control socket; return the response text.

        Reads until the socket closes (server-side does close on QUIT)
        or until no data has arrived for ~150 ms after the first byte.
        """
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.settimeout(timeout)
        s.connect(str(self.ctl))
        s.sendall((cmd + '\n').encode())
        chunks = []
        s.settimeout(0.3)
        try:
            while True:
                d = s.recv(8192)
                if not d:
                    break
                chunks.append(d)
        except socket.timeout:
            pass
        finally:
            s.close()
        return b''.join(chunks).decode(errors='replace')

    def data_conn(self) -> socket.socket:
        s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        s.connect(str(self.sock))
        return s

    @staticmethod
    def drain(sock: socket.socket, settle: float = 0.1):
        """Drain any pending bytes on a non-blocking socket."""
        time.sleep(settle)
        sock.setblocking(False)
        try:
            while sock.recv(8192):
                pass
        except (BlockingIOError, OSError):
            pass
        sock.setblocking(True)

    # ---- assertions ----
    def expect(self, cond: bool, what: str, why: str = ''):
        if cond:
            self.passed += 1
            print(f'   PASS  {what}')
        else:
            self.failed += 1
            self.failures.append((what, why))
            print(f'   FAIL  {what}' + (f'  -- {why}' if why else ''))

    def section(self, name: str):
        print(f'\n== {name} ==')

    def report(self) -> int:
        print()
        print(f'==== {self.passed} passed, {self.failed} failed ====')
        if self.failed:
            print()
            print('Failures:')
            for what, why in self.failures:
                print(f'  - {what}: {why}')
            print()
            print(f'Hub log: {self.log}')
            return 1
        return 0


# =====================================================================
# Test cases (each takes a Harness)
# =====================================================================
def test_c4_socket_perms(h: Harness):
    h.section('C4: socket permissions')
    ctl_mode = h.ctl.stat().st_mode & 0o777
    h.expect(ctl_mode == 0o600, 'control socket is 0600',
             f'got 0{ctl_mode:o}')
    sock_mode = h.sock.stat().st_mode & 0o777
    h.expect(sock_mode == 0o666, 'data socket is 0666',
             f'got 0{sock_mode:o}')


def test_list_peers_empty(h: Harness):
    h.section('LIST_PEERS empty')
    r = h.ctl_cmd('LIST_PEERS')
    h.expect('0 nodes' in r, 'fresh hub reports 0 nodes', repr(r[:120]))


def test_l6_tx_drop_column(h: Harness):
    h.section('L6: tx_drop column visible')
    h.ctl_cmd('SET_POS testnode 1 2 3')
    r = h.ctl_cmd('LIST_PEERS')
    h.expect('tx_drop=' in r, 'tx_drop column present', repr(r[:200]))
    h.expect('testnode' in r, 'testnode visible after SET_POS', repr(r[:200]))


# 802.11 frame-control bytes for the bodies these tests send. A probe
# request is the frame a scanning station randomizes its address on; a
# ToDS data frame asserts a real identity.
FC_PROBE_REQ = b'\x40\x00'
FC_DATA_TODS = b'\x08\x01'


def _body(fc: bytes) -> bytes:
    return fc + b'\x00' * 30


def _peer_line(r: str, node: str) -> str:
    for line in r.splitlines():
        if line.strip().startswith(node):
            return line
    return ''


def test_c3_maclist_capacity(h: Harness):
    h.section('C3: LIST_PEERS reports one address per node')
    r = h.ctl_cmd('LIST_PEERS')
    if 'testnode' in r:
        line = _peer_line(r, 'testnode')
        h.expect('macs=[' in line and ']' in line,
                 'maclist brackets present and closed',
                 line[:200])
        h.expect('nmacs=' in line,
                 'nmacs count present alongside the primary address',
                 line[:200])


def test_mac1_scan_randomization_does_not_fill_the_table(h: Harness):
    h.section('MAC1: randomized probe addresses collapse to one slot')
    h.restart_hub()
    a = h.data_conn()
    try:
        a.sendall(make_hello('scanner'))
        time.sleep(0.2)
        # One real address, then a scan's worth of randomized ones.
        a.sendall(make_frame(b'\x52\x54\x00\xab\xcd\xef',
                             channel_freq=CH1, payload=_body(FC_DATA_TODS)))
        time.sleep(0.15)
        for i in range(40):
            a.sendall(make_frame(bytes.fromhex('aabbcc0000%02x' % i),
                                 channel_freq=CH1,
                                 payload=_body(FC_PROBE_REQ)))
        time.sleep(0.4)

        line = _peer_line(h.ctl_cmd('LIST_PEERS'), 'scanner')
        h.expect('macs=[52:54:00:ab:cd:ef]' in line,
                 'LIST_PEERS shows the confirmed address, not a scan one',
                 line[:200])
        h.expect('nmacs=2' in line,
                 '41 observed addresses collapse to 2 entries',
                 line[:200])

        d = h.ctl_cmd('DUMP_MACS scanner')
        h.expect(d.count('kind=probe') == 1,
                 'only the newest probe address is held',
                 repr(d[:300]))
        h.expect('52:54:00:ab:cd:ef kind=confirmed' in d.replace('  ', ' ')
                 or 'kind=confirmed' in d,
                 'the confirmed address is still on file',
                 repr(d[:300]))
    finally:
        a.close()


def test_mac2_full_table_still_learns_the_current_address(h: Harness):
    h.section('MAC2: a full MAC table evicts, it does not freeze')
    h.restart_hub()
    a = h.data_conn()
    try:
        a.sendall(make_hello('churn'))
        time.sleep(0.2)
        # More confirmed addresses than the 16-entry table holds.
        for i in range(20):
            a.sendall(make_frame(bytes.fromhex('5254000000%02x' % i),
                                 channel_freq=CH1,
                                 payload=_body(FC_DATA_TODS)))
            time.sleep(0.03)
        time.sleep(0.3)

        # The one it is using now must resolve; before eviction the table
        # froze at the first 16 and this address was never learned.
        r = h.ctl_cmd('SET_TXPOWER 52:54:00:00:00:13 9')
        h.expect(r.startswith('OK'),
                 'the most recent address resolves by MAC',
                 repr(r[:120]))
        r = h.ctl_cmd('GET_TXPOWER 52:54:00:00:00:00')
        h.expect(r.startswith('ERR'),
                 'the least recently seen address was evicted',
                 repr(r[:120]))

        d = h.ctl_cmd('DUMP_MACS churn')
        h.expect('OK 16 MAC(s)' in d, 'table stays at its 16-entry cap',
                 repr(d[:120]))
        h.expect('52:54:00:00:00:13 kind=confirmed age=0 primary=yes'
                 in ' '.join(d.split()),
                 'newest address is reported first and marked primary',
                 repr(d[:300]))
    finally:
        a.close()


def test_mac3_forget_macs_keeps_physical_state(h: Harness):
    h.section('MAC3: FORGET_MACS drops addresses, not position')
    h.restart_hub()
    a = h.data_conn()
    try:
        a.sendall(make_hello('forgetful'))
        time.sleep(0.2)
        a.sendall(make_frame(b'\x52\x54\x00\x00\xbe\xef',
                             channel_freq=CH1, payload=_body(FC_DATA_TODS)))
        time.sleep(0.3)
        h.ctl_cmd('SET_POS forgetful 4 5 6')

        r = h.ctl_cmd('FORGET_MACS forgetful')
        h.expect(r.startswith('OK forgot 1 MAC(s)'),
                 'FORGET_MACS reports what it dropped', repr(r[:120]))

        line = _peer_line(h.ctl_cmd('LIST_PEERS'), 'forgetful')
        h.expect('macs=[(none)]' in line and 'nmacs=0' in line,
                 'the learned addresses are gone', line[:200])
        h.expect('pos=(4.0,5.0,6.0)' in line,
                 'position survives — it is the operator\'s, not learned',
                 line[:200])

        # And the node relearns from its next frame.
        a.sendall(make_frame(b'\x52\x54\x00\x00\xbe\xef',
                             channel_freq=CH1, payload=_body(FC_DATA_TODS)))
        time.sleep(0.3)
        line = _peer_line(h.ctl_cmd('LIST_PEERS'), 'forgetful')
        h.expect('macs=[52:54:00:00:be:ef]' in line,
                 'the node relearns from its next frame', line[:200])

        r = h.ctl_cmd('FORGET_MACS nosuchnode')
        h.expect(r.startswith('ERR'), 'unknown node is refused', repr(r[:120]))
    finally:
        a.close()


def test_c2_load_config_recursion(h: Harness):
    h.section('C2: LOAD_CONFIG recursion cap')
    loop = h.tmp / 'loop.cfg'
    loop.write_text(f'LOAD_CONFIG {loop}\n')
    r = h.ctl_cmd(f'LOAD_CONFIG {loop}')
    h.expect('too deeply nested' in r,
             'self-referential config returns nesting error',
             repr(r[:200]))
    h.expect(h.hub.poll() is None, 'hub still running after recursion bomb',
             'hub exited')


def test_h5_quit_in_load_config(h: Harness):
    h.section('H5: QUIT inside LOAD_CONFIG terminates cleanly')
    cfg = h.tmp / 'quit.cfg'
    cfg.write_text(
        'SET_POS alice 1 2 3\n'
        'QUIT\n'
        'SET_POS bob 4 5 6\n'
    )
    h.ctl_cmd(f'LOAD_CONFIG {cfg}')
    r = h.ctl_cmd('LIST_PEERS')
    h.expect('alice' in r, 'commands before QUIT executed', repr(r[:300]))
    h.expect('bob' not in r, 'commands after QUIT did NOT execute',
             repr(r[:300]))


def test_h5_orig_large_response(h: Harness):
    h.section('H5-orig: large LIST_PEERS not truncated under EAGAIN risk')
    for i in range(120):
        h.ctl_cmd(f'SET_POS auto{i} {i} 0 0')
    r = h.ctl_cmd('LIST_PEERS', timeout=5.0)
    # one header line + at least one line per node
    lines = r.count('\n')
    h.expect(lines >= 120,
             f'LIST_PEERS returned >=120 lines (got {lines})')


def test_c1_channel_mismatch_drops(h: Harness):
    h.section('C1: channel mismatch drops frames')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x00\x00\xaa'
        mac_b = b'\x02\x00\x00\x00\x00\xbb'

        # B registers channel 11 (2462), A registers channel 1 (2412)
        b.sendall(make_frame(mac_b, channel_freq=2462))
        a.sendall(make_frame(mac_a, channel_freq=2412))
        h.drain(b)

        # A sends on ch1, B (ch11) must NOT receive
        a.sendall(make_frame(mac_a, channel_freq=2412,
                             payload=b'X' * 64))
        b.settimeout(0.3)
        try:
            got = b.recv(8192)
        except socket.timeout:
            got = b''
        h.expect(got == b'',
                 'peer on ch11 did NOT receive frame from ch1 sender',
                 f'received {len(got)} bytes')
    finally:
        a.close(); b.close()


def test_c1_channel_match_delivers(h: Harness):
    h.section('C1: channel match delivers frames')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x00\x00\xaa'
        mac_b = b'\x02\x00\x00\x00\x00\xbb'

        # Both peers on channel 1
        b.sendall(make_frame(mac_b, channel_freq=2412))
        a.sendall(make_frame(mac_a, channel_freq=2412))
        h.drain(b)

        # A sends another ch1 frame; B (ch1) must receive
        a.sendall(make_frame(mac_a, channel_freq=2412,
                             payload=b'Y' * 64))
        b.settimeout(0.5)
        try:
            got = b.recv(8192)
        except socket.timeout:
            got = b''
        h.expect(len(got) > 0,
                 'peer on ch1 received frame from ch1 sender',
                 f'received {len(got)} bytes')
    finally:
        a.close(); b.close()


def test_c1_v1_broadcast(h: Harness):
    h.section('C1: V1 senders (channel_freq=0) broadcast to all')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x00\x00\xaa'
        mac_b = b'\x02\x00\x00\x00\x00\xbb'

        # B registers ch11, A has channel_freq=0 (unknown / V1-style)
        b.sendall(make_frame(mac_b, channel_freq=2462))
        a.sendall(make_frame(mac_a, channel_freq=0))
        h.drain(b)

        # A sends with channel_freq=0 -- per spec this is broadcast;
        # B should receive even though its channel is 11.
        a.sendall(make_frame(mac_a, channel_freq=0,
                             payload=b'Z' * 64))
        b.settimeout(0.5)
        try:
            got = b.recv(8192)
        except socket.timeout:
            got = b''
        h.expect(len(got) > 0,
                 'V1/unknown sender broadcasts despite receiver channel',
                 f'received {len(got)} bytes')
    finally:
        a.close(); b.close()


# ---------------------------------------------------------------------
# Channel-filter coverage: HT40 plus/minus, VHT80 center, multi-peer
# fanout, mid-stream channel changes. The single-pair sender/receiver
# helper below keeps each test compact; each peer "tunes" by sending
# one registration frame so the hub learns its channel, and the
# receiver's pre-test backlog is drained before the assertion frame.
# ---------------------------------------------------------------------

def _tune(sock, mac, **chan_kwargs):
    """Tell the hub which channel this peer is on by transmitting one
    frame with the desired channel fields. Returns immediately; caller
    is responsible for draining the receiver afterwards."""
    sock.sendall(make_frame(mac, **chan_kwargs))


def _drain_all(socks, settle=0.1):
    """Drain any pending bytes on a list of sockets."""
    time.sleep(settle)
    for s in socks:
        s.setblocking(False)
        try:
            while s.recv(8192):
                pass
        except (BlockingIOError, OSError):
            pass
        s.setblocking(True)


def _recv_with_marker(sock, marker, timeout=0.4):
    """Read up to one chunk and return True iff `marker` appears in it."""
    sock.settimeout(timeout)
    try:
        got = sock.recv(8192)
    except socket.timeout:
        return False, 0
    return marker in got, len(got)


def test_c1_ht40_plus_minus_dont_collide(h: Harness):
    h.section('C1: HT40+ and HT40- on the same primary do NOT collide')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x00\x40\xaa'
        mac_b = b'\x02\x00\x00\x00\x40\xbb'

        # A is on ch6 HT40+ (primary=2437, bond=2457).
        # B is on ch6 HT40- (primary=2437, bond=2417).
        # Same primary, different bond pair -> filter must drop.
        _tune(a, mac_a, channel_freq=CH6, channel_bond_freq=2457,
              channel_flags=CHF_2GHZ | CHF_HT40PLUS)
        _tune(b, mac_b, channel_freq=CH6, channel_bond_freq=2417,
              channel_flags=CHF_2GHZ | CHF_HT40MINUS)
        _drain_all([a, b])

        marker = b'PLUSMINUS-NEVER-DELIVER-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH6, channel_bond_freq=2457,
                             channel_flags=CHF_2GHZ | CHF_HT40PLUS,
                             payload=marker.ljust(64, b'\x00')))

        got, n = _recv_with_marker(b, marker)
        h.expect(not got,
                 'HT40+ frame is NOT delivered to HT40- peer',
                 f'unexpectedly received {n} bytes containing marker')
    finally:
        a.close(); b.close()


def test_c1_ht40_to_ht20_delivers(h: Harness):
    h.section('C1: HT40+ frame IS delivered to a HT20 receiver on the same primary')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x00\x41\xaa'
        mac_b = b'\x02\x00\x00\x00\x41\xbb'

        # A on ch1 HT40+ (primary=2412, bond=2432). B on ch1 HT20 (bond=0).
        # Mixed width: only one side declares a bond pair, so the bond
        # check is skipped and the shared primary governs -- mirroring
        # real 802.11 where an HT20 station hears an HT40 AP on the
        # primary. The bond pair only separates two *bonded* peers
        # (see test_c1_ht40_plus_minus_dont_collide).
        _tune(a, mac_a, channel_freq=CH1, channel_bond_freq=2432,
              channel_flags=CHF_2GHZ | CHF_HT40PLUS)
        _tune(b, mac_b, channel_freq=CH1, channel_bond_freq=0,
              channel_flags=CHF_2GHZ | CHF_HT20)
        _drain_all([a, b])

        marker = b'HT40-TO-HT20-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH1, channel_bond_freq=2432,
                             channel_flags=CHF_2GHZ | CHF_HT40PLUS,
                             payload=marker.ljust(64, b'\x00')))

        got, n = _recv_with_marker(b, marker)
        h.expect(got,
                 'HT40+ frame is delivered to a HT20 receiver on shared primary',
                 f'received {n} bytes; marker not found')
    finally:
        a.close(); b.close()


def test_c1_ht40_match_delivers(h: Harness):
    h.section('C1: HT40+ peers on matching primary+bond deliver')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x00\x42\xaa'
        mac_b = b'\x02\x00\x00\x00\x42\xbb'

        # Both on ch1 HT40+ (primary=2412, bond=2432).
        _tune(a, mac_a, channel_freq=CH1, channel_bond_freq=2432,
              channel_flags=CHF_2GHZ | CHF_HT40PLUS)
        _tune(b, mac_b, channel_freq=CH1, channel_bond_freq=2432,
              channel_flags=CHF_2GHZ | CHF_HT40PLUS)
        _drain_all([a, b])

        marker = b'HT40-MATCH-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH1, channel_bond_freq=2432,
                             channel_flags=CHF_2GHZ | CHF_HT40PLUS,
                             payload=marker.ljust(64, b'\x00')))

        got, n = _recv_with_marker(b, marker)
        h.expect(got,
                 'HT40+ frame is delivered to a matching HT40+ peer',
                 f'received {n} bytes; marker not found')
    finally:
        a.close(); b.close()


def test_c1_multichannel_fanout_isolation(h: Harness):
    h.section('C1: 5-peer fanout: only same-channel receiver gets the frame')
    h.restart_hub()
    # One sender (ch1), four receivers (ch1, ch6, ch11, ch36). The
    # one on ch1 should receive; the other three should not.
    sender = h.data_conn()
    rx_ch1  = h.data_conn()
    rx_ch6  = h.data_conn()
    rx_ch11 = h.data_conn()
    rx_ch36 = h.data_conn()
    all_socks = [sender, rx_ch1, rx_ch6, rx_ch11, rx_ch36]

    try:
        macs = {
            'send':  b'\x02\x00\x00\x00\x50\x01',
            'ch1':   b'\x02\x00\x00\x00\x50\x02',
            'ch6':   b'\x02\x00\x00\x00\x50\x03',
            'ch11':  b'\x02\x00\x00\x00\x50\x04',
            'ch36':  b'\x02\x00\x00\x00\x50\x05',
        }

        _tune(sender,  macs['send'], channel_freq=CH1,  channel_flags=CHF_2GHZ | CHF_HT20)
        _tune(rx_ch1,  macs['ch1'],  channel_freq=CH1,  channel_flags=CHF_2GHZ | CHF_HT20)
        _tune(rx_ch6,  macs['ch6'],  channel_freq=CH6,  channel_flags=CHF_2GHZ | CHF_HT20)
        _tune(rx_ch11, macs['ch11'], channel_freq=CH11, channel_flags=CHF_2GHZ | CHF_HT20)
        _tune(rx_ch36, macs['ch36'], channel_freq=CH36, channel_flags=CHF_5GHZ | CHF_HT20)
        _drain_all(all_socks)

        marker = b'FANOUT-CH1-' + os.urandom(16)
        sender.sendall(make_frame(macs['send'],
                                  channel_freq=CH1,
                                  channel_flags=CHF_2GHZ | CHF_HT20,
                                  payload=marker.ljust(64, b'\x00')))

        got_ch1, _  = _recv_with_marker(rx_ch1, marker)
        got_ch6, _  = _recv_with_marker(rx_ch6, marker)
        got_ch11, _ = _recv_with_marker(rx_ch11, marker)
        got_ch36, _ = _recv_with_marker(rx_ch36, marker)

        h.expect(got_ch1,      'ch1 receiver got the frame')
        h.expect(not got_ch6,  'ch6 receiver did NOT get the frame')
        h.expect(not got_ch11, 'ch11 receiver did NOT get the frame')
        h.expect(not got_ch36, 'ch36 receiver did NOT get the frame')
    finally:
        for s in all_socks:
            s.close()


def test_c1_vht80_center_mismatch_drops(h: Harness):
    h.section('C1: VHT80 peers with same primary but different center_freq1 do NOT collide')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x00\x80\xaa'
        mac_b = b'\x02\x00\x00\x00\x80\xbb'

        # Both peers on primary=5180 declaring VHT80, but the test
        # forces different center_freq1 values. Real hardware can't
        # actually be in this state (primary determines the 80-MHz
        # block), but the filter logic must still distinguish if a
        # crafted frame arrives -- otherwise overlapping 80-MHz blocks
        # would silently cross-deliver.
        _tune(a, mac_a, channel_freq=CH36,
              channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_VHT80,
              center_freq1=VHT80_CENTER_36_48)
        _tune(b, mac_b, channel_freq=CH36,
              channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_VHT80,
              center_freq1=VHT80_CENTER_52_64)  # synthetic mismatch
        _drain_all([a, b])

        marker = b'VHT80-CENTER-MISMATCH-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH36,
                             channel_bond_freq=CH40,
                             channel_flags=CHF_5GHZ | CHF_VHT80,
                             center_freq1=VHT80_CENTER_36_48,
                             payload=marker.ljust(64, b'\x00')))

        got, n = _recv_with_marker(b, marker)
        h.expect(not got,
                 'VHT80 frame with mismatched center_freq1 is dropped',
                 f'unexpectedly received {n} bytes containing marker')
    finally:
        a.close(); b.close()


def test_c1_vht80_center_match_delivers(h: Harness):
    h.section('C1: VHT80 peers with matching primary+center_freq1 deliver')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x00\x81\xaa'
        mac_b = b'\x02\x00\x00\x00\x81\xbb'

        _tune(a, mac_a, channel_freq=CH36, channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_VHT80,
              center_freq1=VHT80_CENTER_36_48)
        _tune(b, mac_b, channel_freq=CH36, channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_VHT80,
              center_freq1=VHT80_CENTER_36_48)
        _drain_all([a, b])

        marker = b'VHT80-CENTER-MATCH-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH36,
                             channel_bond_freq=CH40,
                             channel_flags=CHF_5GHZ | CHF_VHT80,
                             center_freq1=VHT80_CENTER_36_48,
                             payload=marker.ljust(64, b'\x00')))

        got, n = _recv_with_marker(b, marker)
        h.expect(got,
                 'VHT80 frame with matching center_freq1 is delivered',
                 f'received {n} bytes; marker not found')
    finally:
        a.close(); b.close()


def test_a_vht80_mixed_bond_delivers(h: Harness):
    h.section('A: VHT80 VM-style (bond set) and bridge-style (bond=0) on the '
              'same block deliver')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x03\x80\xaa'
        mac_b = b'\x02\x00\x00\x03\x80\xbb'

        # A models the kernel driver, which sets channel_bond_freq for
        # VHT80 (the implicit HT40 secondary). B models vwifi-phys-bridge,
        # which leaves bond_freq=0 for VHT80 and relies on center_freq1.
        # Both are genuinely on the same 80-MHz block (ch36-48, center
        # 5210); they MUST hear each other. Pre-fix, the strict bond rule
        # split them apart and broke the physical bridge for VHT/HE.
        _tune(a, mac_a, channel_freq=CH36, channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_VHT80,
              center_freq1=VHT80_CENTER_36_48)
        _tune(b, mac_b, channel_freq=CH36, channel_bond_freq=0,
              channel_flags=CHF_5GHZ | CHF_VHT80,
              center_freq1=VHT80_CENTER_36_48)
        _drain_all([a, b])

        marker = b'VHT80-MIXED-BOND-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH36, channel_bond_freq=CH40,
                             channel_flags=CHF_5GHZ | CHF_VHT80,
                             center_freq1=VHT80_CENTER_36_48,
                             payload=marker.ljust(64, b'\x00')))

        got, n = _recv_with_marker(b, marker)
        h.expect(got,
                 'VHT80 frame crosses a bond_freq encoding mismatch when '
                 'center_freq1 agrees',
                 f'received {n} bytes; marker not found')
    finally:
        a.close(); b.close()


def test_a_vht80_mixed_bond_center_mismatch_still_drops(h: Harness):
    h.section('A: VHT80 mixed bond but different center_freq1 still drops '
              '(center disambiguation intact)')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x03\x81\xaa'
        mac_b = b'\x02\x00\x00\x03\x81\xbb'

        # Same primary, one side bond-set / one side bond=0, but the
        # 80-MHz centers differ. Relaxing the bond rule must NOT collapse
        # wide-channel center disambiguation: this still drops.
        _tune(a, mac_a, channel_freq=CH36, channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_VHT80,
              center_freq1=VHT80_CENTER_36_48)
        _tune(b, mac_b, channel_freq=CH36, channel_bond_freq=0,
              channel_flags=CHF_5GHZ | CHF_VHT80,
              center_freq1=VHT80_CENTER_52_64)  # synthetic center mismatch
        _drain_all([a, b])

        marker = b'VHT80-MIXED-BOND-MISMATCH-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH36, channel_bond_freq=CH40,
                             channel_flags=CHF_5GHZ | CHF_VHT80,
                             center_freq1=VHT80_CENTER_36_48,
                             payload=marker.ljust(64, b'\x00')))

        got, n = _recv_with_marker(b, marker)
        h.expect(not got,
                 'VHT80 frame with mismatched center_freq1 still drops despite '
                 'mixed bond encoding',
                 f'unexpectedly received {n} bytes containing marker')
    finally:
        a.close(); b.close()


def _count_frames_with_prefix(sock, marker_prefix, settle=0.4):
    """Drain a non-blocking socket and count occurrences of a byte
    prefix in the combined buffer. Used by statistical FER tests
    where the count of delivered frames is the assertion."""
    time.sleep(settle)
    sock.setblocking(False)
    chunks = []
    try:
        while True:
            d = sock.recv(65536)
            if not d:
                break
            chunks.append(d)
    except (BlockingIOError, OSError):
        pass
    sock.setblocking(True)
    return b''.join(chunks).count(marker_prefix)


def _mac_str(mac_bytes):
    return ':'.join(f'{b:02x}' for b in mac_bytes)


# ---------------------------------------------------------------------
# HE / VHT specific channel-filter coverage
# ---------------------------------------------------------------------

def test_c1_he80_center_match_delivers(h: Harness):
    h.section('HE80: matching primary+center_freq1 delivers')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x00\xe1\xaa'
        mac_b = b'\x02\x00\x00\x00\xe1\xbb'
        _tune(a, mac_a, channel_freq=CH36, channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_HE80,
              center_freq1=VHT80_CENTER_36_48)
        _tune(b, mac_b, channel_freq=CH36, channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_HE80,
              center_freq1=VHT80_CENTER_36_48)
        _drain_all([a, b])

        marker = b'HE80-MATCH-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH36,
                             channel_bond_freq=CH40,
                             channel_flags=CHF_5GHZ | CHF_HE80,
                             center_freq1=VHT80_CENTER_36_48,
                             rate_code=0xE0,           # HE80 NSS=1 MCS0
                             payload=marker.ljust(64, b'\x00')))
        got, n = _recv_with_marker(b, marker)
        h.expect(got, 'HE80 frame delivered to matching HE80 peer',
                 f'received {n} bytes; marker not found')
    finally:
        a.close(); b.close()


def test_c1_he80_center_mismatch_drops(h: Harness):
    h.section('HE80: same primary, different center_freq1 -> dropped')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x00\xe2\xaa'
        mac_b = b'\x02\x00\x00\x00\xe2\xbb'

        _tune(a, mac_a, channel_freq=CH36, channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_HE80,
              center_freq1=VHT80_CENTER_36_48)
        # Synthetic: same primary, different center_freq1
        _tune(b, mac_b, channel_freq=CH36, channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_HE80,
              center_freq1=VHT80_CENTER_52_64)
        _drain_all([a, b])

        marker = b'HE80-CENTER-MISMATCH-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH36,
                             channel_bond_freq=CH40,
                             channel_flags=CHF_5GHZ | CHF_HE80,
                             center_freq1=VHT80_CENTER_36_48,
                             rate_code=0xE5,           # HE80 NSS=1 MCS5
                             payload=marker.ljust(64, b'\x00')))
        got, n = _recv_with_marker(b, marker)
        h.expect(not got,
                 'HE80 frame with mismatched center_freq1 is dropped',
                 f'unexpectedly received {n} bytes')
    finally:
        a.close(); b.close()


def test_c1_he40_to_he20_delivers(h: Harness):
    h.section('HE40+ frame IS delivered to a HE20 receiver on the same primary')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x00\xe3\xaa'
        mac_b = b'\x02\x00\x00\x00\xe3\xbb'

        # A: HE40+ on ch36 (primary=5180, bond=5200)
        _tune(a, mac_a, channel_freq=CH36, channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_HE40)
        # B: HE20 on ch36 (primary=5180, no bond). Mixed width: only one
        # side sets bond, so the shared primary governs and the frame is
        # heard -- the HE analogue of test_c1_ht40_to_ht20_delivers.
        _tune(b, mac_b, channel_freq=CH36, channel_bond_freq=0,
              channel_flags=CHF_5GHZ | CHF_HE20)
        _drain_all([a, b])

        marker = b'HE40-TO-HE20-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH36,
                             channel_bond_freq=CH40,
                             channel_flags=CHF_5GHZ | CHF_HE40,
                             payload=marker.ljust(64, b'\x00')))
        got, n = _recv_with_marker(b, marker)
        h.expect(got,
                 'HE40+ frame is delivered to a HE20 receiver on shared primary',
                 f'received {n} bytes; marker not found')
    finally:
        a.close(); b.close()


def test_c1_vht160_center_match_delivers(h: Harness):
    h.section('VHT160: matching primary+center_freq1 delivers')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x01\x60\xaa'
        mac_b = b'\x02\x00\x00\x01\x60\xbb'

        # Both on ch36 VHT160 (primary=5180, bond=5200, 160-MHz center=5250)
        _tune(a, mac_a, channel_freq=CH36, channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_VHT160,
              center_freq1=VHT160_CENTER_36_64)
        _tune(b, mac_b, channel_freq=CH36, channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_VHT160,
              center_freq1=VHT160_CENTER_36_64)
        _drain_all([a, b])

        marker = b'VHT160-MATCH-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH36,
                             channel_bond_freq=CH40,
                             channel_flags=CHF_5GHZ | CHF_VHT160,
                             center_freq1=VHT160_CENTER_36_64,
                             rate_code=0xC0,           # VHT160 NSS=1 MCS0
                             payload=marker.ljust(64, b'\x00')))
        got, n = _recv_with_marker(b, marker)
        h.expect(got, 'VHT160 frame delivered to matching VHT160 peer',
                 f'received {n} bytes; marker not found')
    finally:
        a.close(); b.close()


def test_c1_vht160_center_mismatch_drops(h: Harness):
    h.section('VHT160: same primary, different center_freq1 -> dropped')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x01\x61\xaa'
        mac_b = b'\x02\x00\x00\x01\x61\xbb'

        _tune(a, mac_a, channel_freq=CH36, channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_VHT160,
              center_freq1=VHT160_CENTER_36_64)
        # Synthetic 160-MHz "block" with a different center
        _tune(b, mac_b, channel_freq=CH36, channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_VHT160,
              center_freq1=5410)
        _drain_all([a, b])

        marker = b'VHT160-MISMATCH-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH36,
                             channel_bond_freq=CH40,
                             channel_flags=CHF_5GHZ | CHF_VHT160,
                             center_freq1=VHT160_CENTER_36_64,
                             rate_code=0xC9,           # VHT160 NSS=1 MCS9
                             payload=marker.ljust(64, b'\x00')))
        got, n = _recv_with_marker(b, marker)
        h.expect(not got,
                 'VHT160 frame with mismatched center_freq1 is dropped',
                 f'unexpectedly received {n} bytes')
    finally:
        a.close(); b.close()


def test_c1_vht80_80_center2_match_delivers(h: Harness):
    h.section('VHT80+80: matching primary+center_freq1+center_freq2 delivers')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x01\x80\xaa'
        mac_b = b'\x02\x00\x00\x01\x80\xbb'

        # 80+80: primary ch36 block (center1=5210) + secondary block at ch149 (center2=5775)
        _tune(a, mac_a, channel_freq=CH36, channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_VHT80_80,
              center_freq1=VHT80_CENTER_36_48,
              center_freq2=5775)
        _tune(b, mac_b, channel_freq=CH36, channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_VHT80_80,
              center_freq1=VHT80_CENTER_36_48,
              center_freq2=5775)
        _drain_all([a, b])

        marker = b'VHT80+80-MATCH-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH36,
                             channel_bond_freq=CH40,
                             channel_flags=CHF_5GHZ | CHF_VHT80_80,
                             center_freq1=VHT80_CENTER_36_48,
                             center_freq2=5775,
                             payload=marker.ljust(64, b'\x00')))
        got, n = _recv_with_marker(b, marker)
        h.expect(got, 'VHT80+80 frame delivered to matching peer',
                 f'received {n} bytes; marker not found')
    finally:
        a.close(); b.close()


def test_c1_vht80_80_center2_mismatch_drops(h: Harness):
    h.section('VHT80+80: matching center1 but different center2 -> dropped')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x01\x81\xaa'
        mac_b = b'\x02\x00\x00\x01\x81\xbb'

        _tune(a, mac_a, channel_freq=CH36, channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_VHT80_80,
              center_freq1=VHT80_CENTER_36_48,
              center_freq2=5775)        # secondary at ch149 block
        _tune(b, mac_b, channel_freq=CH36, channel_bond_freq=CH40,
              channel_flags=CHF_5GHZ | CHF_VHT80_80,
              center_freq1=VHT80_CENTER_36_48,
              center_freq2=5530)        # secondary at ch100 block (different)
        _drain_all([a, b])

        marker = b'VHT80+80-MISMATCH-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH36,
                             channel_bond_freq=CH40,
                             channel_flags=CHF_5GHZ | CHF_VHT80_80,
                             center_freq1=VHT80_CENTER_36_48,
                             center_freq2=5775,
                             payload=marker.ljust(64, b'\x00')))
        got, n = _recv_with_marker(b, marker)
        h.expect(not got,
                 'VHT80+80 frame with mismatched center_freq2 is dropped',
                 f'unexpectedly received {n} bytes')
    finally:
        a.close(); b.close()


def test_m3_he_mcs_rate_thresholds(h: Harness):
    h.section('M3: HE MCS rate codes drive FER thresholds (MCS0 delivers, MCS9 drops)')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x02\xe0\xaa'
        mac_b = b'\x02\x00\x00\x02\xe0\xbb'

        chan_kwargs = dict(
            channel_freq=CH36,
            channel_bond_freq=CH40,
            channel_flags=CHF_5GHZ | CHF_HE80,
            center_freq1=VHT80_CENTER_36_48,
        )
        _tune(a, mac_a, **chan_kwargs)
        _tune(b, mac_b, **chan_kwargs)
        _drain_all([a, b])

        # Pin SNR to 20 dB symmetric. SET_SNR auto-switches the hub to
        # MODEL_SNR_TABLE so per-frame FER will fire.
        r = h.ctl_cmd(f'SET_SNR {_mac_str(mac_a)} {_mac_str(mac_b)} 20 20')
        h.expect('OK' in r, 'SET_SNR accepted via MAC strings', repr(r[:120]))

        # Batch 1: HE80 NSS=1 MCS0 (rate_code 0xE0, min_snr=5 dB)
        # margin = 20 - 5 = 15 dB, > 10 -> FER = 0 -> all deliver
        N = 50
        prefix0 = b'HEMCS0-'
        for i in range(N):
            payload = prefix0 + i.to_bytes(2, 'big') + b'\x00' * 32
            a.sendall(make_frame(mac_a, rate_code=0xE0, payload=payload,
                                 **chan_kwargs))
        delivered0 = _count_frames_with_prefix(b, prefix0)
        h.expect(delivered0 >= N - 2,
                 f'HE80 MCS0 (margin=+15 dB) delivers ~all frames',
                 f'got {delivered0}/{N}')

        # Batch 2: HE80 NSS=1 MCS9 (rate_code 0xE9, min_snr=30 dB)
        # margin = 20 - 30 = -10 dB, < -3 -> FER = 1 -> all drop
        prefix9 = b'HEMCS9-'
        for i in range(N):
            payload = prefix9 + i.to_bytes(2, 'big') + b'\x00' * 32
            a.sendall(make_frame(mac_a, rate_code=0xE9, payload=payload,
                                 **chan_kwargs))
        delivered9 = _count_frames_with_prefix(b, prefix9)
        h.expect(delivered9 == 0,
                 f'HE80 MCS9 (margin=-10 dB) drops every frame',
                 f'got {delivered9}/{N}')

        # Batch 3: HE80 MCS11 (rate_code 0xEB, min_snr=35 dB, 1024-QAM 5/6)
        # margin = 20 - 35 = -15 dB -> FER = 1
        prefix11 = b'HEMCS11-'
        for i in range(N):
            payload = prefix11 + i.to_bytes(2, 'big') + b'\x00' * 32
            a.sendall(make_frame(mac_a, rate_code=0xEB, payload=payload,
                                 **chan_kwargs))
        delivered11 = _count_frames_with_prefix(b, prefix11)
        h.expect(delivered11 == 0,
                 f'HE80 MCS11 (1024-QAM 5/6, margin=-15 dB) drops every frame',
                 f'got {delivered11}/{N}')
    finally:
        a.close(); b.close()


def test_c1_channel_change_mid_stream(h: Harness):
    h.section('C1: peer that changes channel starts being heard on the new channel')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x00\x60\xaa'
        mac_b = b'\x02\x00\x00\x00\x60\xbb'

        # A starts on ch1, B starts on ch6.
        _tune(a, mac_a, channel_freq=CH1,
              channel_flags=CHF_2GHZ | CHF_HT20)
        _tune(b, mac_b, channel_freq=CH6,
              channel_flags=CHF_2GHZ | CHF_HT20)
        _drain_all([a, b])

        # Frame 1: A still on ch1 -> B must NOT receive.
        m1 = b'CHANGE-PRE-CH1-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH1,
                             channel_flags=CHF_2GHZ | CHF_HT20,
                             payload=m1.ljust(64, b'\x00')))
        got1, _ = _recv_with_marker(b, m1, timeout=0.3)
        h.expect(not got1, 'B does not hear A while A is on ch1')

        # A switches to ch6 (next TX carries the new channel info).
        m2 = b'CHANGE-POST-CH6-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH6,
                             channel_flags=CHF_2GHZ | CHF_HT20,
                             payload=m2.ljust(64, b'\x00')))
        got2, _ = _recv_with_marker(b, m2, timeout=0.5)
        h.expect(got2, 'B hears A after A switches to ch6')
    finally:
        a.close(); b.close()


def test_c1_channel_announcement(h: Harness):
    h.section('C1: header-only channel announcement retunes a silent (monitor) peer')
    h.restart_hub()
    a = h.data_conn()   # transmitter on ch6
    m = h.data_conn()   # monitor: transmits nothing after its last scan
    c = h.data_conn()   # bystander on ch6
    try:
        mac_a = b'\x02\x00\x00\x00\x61\xaa'
        mac_m = b'\x02\x00\x00\x00\x61\xbb'
        mac_c = b'\x02\x00\x00\x00\x61\xcc'
        m.sendall(make_hello('annmon'))
        time.sleep(0.2)
        _tune(a, mac_a, channel_freq=CH6, channel_flags=CHF_2GHZ | CHF_HT20)
        _tune(c, mac_c, channel_freq=CH6, channel_flags=CHF_2GHZ | CHF_HT20)
        # The monitor's last transmission was a probe on ch1.
        _tune(m, mac_m, channel_freq=CH1, channel_flags=CHF_2GHZ | CHF_HT20)
        _drain_all([a, m, c])

        m1 = b'ANNOUNCE-PRE-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH6,
                             channel_flags=CHF_2GHZ | CHF_HT20,
                             payload=m1.ljust(64, b'\x00')))
        got1, _ = _recv_with_marker(m, m1, timeout=0.3)
        h.expect(not got1, 'monitor still filtered as ch1 before announcing')
        _drain_all([a, c], settle=0.2)   # c (ch6) rightly heard m1

        # Retune: header only, frame_len 0, carrying ch6.
        m.sendall(make_frame(mac_m, channel_freq=CH6,
                             channel_flags=CHF_2GHZ | CHF_HT20, payload=b''))
        for peer, name in ((a, 'transmitter'), (c, 'bystander')):
            peer.settimeout(0.3)
            try:
                leaked = peer.recv(8192)
            except socket.timeout:
                leaked = b''
            h.expect(leaked == b'', f'announcement is delivered to nobody ({name})',
                     f'{name} received {len(leaked)} bytes')

        m2 = b'ANNOUNCE-POST-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH6,
                             channel_flags=CHF_2GHZ | CHF_HT20,
                             payload=m2.ljust(64, b'\x00')))
        got2, _ = _recv_with_marker(m, m2, timeout=0.5)
        h.expect(got2, 'monitor hears ch6 after announcing ch6')
        line = _peer_line(h.ctl_cmd('LIST_PEERS'), 'annmon')
        h.expect('chan=6 ' in line, 'LIST_PEERS shows the announced channel', line)
    finally:
        a.close(); m.close(); c.close()


def test_h1h2_h7_node_recycling(h: Harness):
    h.section('H1+H2 / H7: node and peer recycling under churn')
    h.restart_hub()
    # 5 cycles of 20 connects; each connection sends one frame to be
    # auto-bound, then disconnects. After all cycles, the node table
    # should not have 100 orphaned active entries.
    for cycle in range(5):
        conns = [h.data_conn() for _ in range(20)]
        for i, c in enumerate(conns):
            mac = bytes([0x02, 0, 0, cycle, 0, i])
            c.sendall(make_frame(mac, channel_freq=0))
        time.sleep(0.1)
        for c in conns:
            c.close()
        time.sleep(0.1)

    # The hub processes disconnects asynchronously on the next poll
    # cycle. Re-query LIST_PEERS for up to 2 s until the "(N peers
    # online)" header reports zero so the test isn't racy against
    # poll scheduling.
    import re
    pattern = re.compile(r'\((\d+) peers online\)')
    deadline = time.time() + 2.0
    online = -1
    r = ''
    while time.time() < deadline:
        r = h.ctl_cmd('LIST_PEERS')
        m = pattern.search(r)
        online = int(m.group(1)) if m else -1
        if online == 0:
            break
        time.sleep(0.1)

    h.expect(online == 0,
             'all churned peers are offline after disconnect',
             f'still {online} marked online after 2 s')
    header = r.splitlines()[0] if r else ''
    h.expect('nodes' in header,
             'LIST_PEERS header has node count', repr(header))


def test_b_bridge_trunk_not_channel_filtered(h: Harness):
    h.section('B: a TCP bridge (multi-channel trunk) is not channel-filtered')
    h.restart_hub(tcp_port=54330)
    a = h.data_conn()       # local single-radio peer on ch1
    br = h.bridge_conn()    # TCP peer == inter-hub bridge (is_bridge=1)
    try:
        mac_a  = b'\x02\x00\x00\x04\x00\xaa'
        mac_br = b'\x02\x00\x00\x04\x00\xbb'

        # The bridge last relayed a ch36 frame, so the hub caches ch36 as
        # "the bridge's channel". A real trunk carries every channel, so
        # this cached value must NOT gate what the bridge receives.
        br.sendall(make_frame(mac_br, channel_freq=CH36,
                              channel_flags=CHF_5GHZ | CHF_HT20))
        # A is a single radio on ch1.
        _tune(a, mac_a, channel_freq=CH1, channel_flags=CHF_2GHZ | CHF_HT20)
        _drain_all([a, br])

        # A transmits on ch1. The bridge is on a different cached channel
        # (ch36) but must still receive it -- downstream hubs do their own
        # per-receiver filtering. Pre-fix, the frame was dropped at the
        # trunk and cross-channel multi-hub traffic vanished.
        marker = b'BRIDGE-TRUNK-CH1-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH1,
                             channel_flags=CHF_2GHZ | CHF_HT20,
                             payload=marker.ljust(64, b'\x00')))

        got, n = _recv_with_marker(br, marker, timeout=0.5)
        h.expect(got,
                 'bridge receives a ch1 frame despite its cached ch36 channel',
                 f'received {n} bytes; marker not found')
    finally:
        a.close(); br.close()


def test_node_flag_demotes_tcp_peer_to_radio(h: Harness):
    h.section('B: FLAG_NODE makes a TCP peer a channel-filtered single radio')
    h.restart_hub(tcp_port=54331)
    a  = h.data_conn()       # local single radio on ch1
    nd = h.bridge_conn()     # arrives over TCP -> a bridge trunk by default...
    try:
        mac_a  = b'\x02\x00\x00\x05\x00\xaa'
        mac_nd = b'\x02\x00\x00\x05\x00\xbb'

        # ...but it registers as a single radio (vwifi-connect), so the hub
        # must treat it as an ordinary node: channel-filtered, not a trunk.
        nd.sendall(make_hello('remote-radio', node=True))
        nd.sendall(make_frame(mac_nd, channel_freq=CH36,
                              channel_flags=CHF_5GHZ | CHF_HT20))
        _tune(a, mac_a, channel_freq=CH1, channel_flags=CHF_2GHZ | CHF_HT20)
        _drain_all([a, nd])

        # The control channel reports it as a node (bridge=0), not a trunk.
        diag = h.ctl_cmd('DIAG')
        line = next((l for l in diag.splitlines()
                     if 'node=remote-radio' in l), '')
        h.expect('bridge=0' in line,
                 'FLAG_NODE peer is a node (bridge=0) despite arriving over TCP',
                 line[:200] or repr(diag[:200]))

        # A transmits on ch1. A trunk would receive it (previous test); this
        # node is tuned to ch36 and must NOT, i.e. it is channel-filtered.
        marker = b'NODE-CH1-' + os.urandom(16)
        a.sendall(make_frame(mac_a, channel_freq=CH1,
                             channel_flags=CHF_2GHZ | CHF_HT20,
                             payload=marker.ljust(64, b'\x00')))
        got, n = _recv_with_marker(nd, marker, timeout=0.5)
        h.expect(not got,
                 'single-radio TCP peer is channel-filtered (drops cross-channel)',
                 f'unexpectedly received {n} bytes with the marker')
    finally:
        a.close(); nd.close()


def test_phys_bridge_exempt_from_physics(h: Harness):
    h.section('Bridge: a physical-radio peer is exempt from the simulated '
              'physics model')
    h.restart_hub()
    ap = h.data_conn()
    physbr = h.data_conn()
    normal = h.data_conn()
    try:
        mac_ap = b'\x02\x00\x00\x05\x00\xaa'
        mac_pb = b'\x02\x00\x00\x05\x00\xbb'
        mac_nm = b'\x02\x00\x00\x05\x00\xcc'

        # Name the nodes via hello; the bridge announces itself physical.
        ap.sendall(make_hello('apnode'))
        physbr.sendall(make_hello('physbr', physical=True))
        normal.sendall(make_hello('normalnode'))

        # Reveal channels (all ch6 HT20) so the channel filter passes.
        _tune(ap,     mac_ap, channel_freq=CH6, channel_flags=CHF_2GHZ | CHF_HT20)
        _tune(physbr, mac_pb, channel_freq=CH6, channel_flags=CHF_2GHZ | CHF_HT20)
        _tune(normal, mac_nm, channel_freq=CH6, channel_flags=CHF_2GHZ | CHF_HT20)

        # 100% simulated loss from the AP toward both receivers. Only the
        # physical peer is exempt and should still hear the frame; the
        # ordinary peer is the control that proves the loss link is live.
        r1 = h.ctl_cmd('SET_LOSS apnode physbr 1.0')
        r2 = h.ctl_cmd('SET_LOSS apnode normalnode 1.0')
        h.expect('OK' in r1 and 'OK' in r2, 'both 100% loss links set',
                 repr((r1[:60], r2[:60])))
        _drain_all([ap, physbr, normal])

        marker = b'PHYS-EXEMPT-' + os.urandom(16)
        ap.sendall(make_frame(mac_ap, channel_freq=CH6,
                              channel_flags=CHF_2GHZ | CHF_HT20,
                              payload=marker.ljust(64, b'\x00')))

        got_pb, _ = _recv_with_marker(physbr, marker, timeout=0.5)
        got_nm, _ = _recv_with_marker(normal, marker, timeout=0.5)
        h.expect(got_pb,
                 'physical-radio peer receives frame despite 100% simulated loss')
        h.expect(not got_nm,
                 'non-physical peer is dropped by the 100% loss link (control)')
    finally:
        ap.close(); physbr.close(); normal.close()


def _read_link_reports(sock, timeout):
    """Read length-prefixed messages for up to `timeout` s and return the
    link reports among them, each as {mac: (kind, value)}."""
    reports, buf = [], b''
    end = time.time() + timeout
    while time.time() < end:
        sock.settimeout(max(0.01, end - time.time()))
        try:
            chunk = sock.recv(65536)
        except socket.timeout:
            break
        if not chunk:
            break
        buf += chunk
        while len(buf) >= 4:
            (n,) = struct.unpack('!I', buf[:4])
            if len(buf) < 4 + n:
                break
            body, buf = buf[4:4 + n], buf[4 + n:]
            if n >= 6 and struct.unpack('<I', body[:4])[0] == LINKS_MAGIC:
                (count,) = struct.unpack('<H', body[4:6])
                rep = {}
                for i in range(count):
                    e = body[6 + 10 * i:16 + 10 * i]
                    rep[e[:6]] = (e[6], struct.unpack('<h', e[8:10])[0])
                reports.append(rep)
    return reports


def test_links_reports_and_delivered_frames(h: Harness):
    h.section('Retries: link reports to peers that ask, and DELIVERED frames '
              'skip the receiver\'s loss draw only')
    h.restart_hub()
    tx = h.data_conn()
    rx = h.data_conn()
    by = h.data_conn()
    plain = h.data_conn()
    try:
        mac_tx = b'\x02\x00\x00\x07\x00\x01'
        mac_rx = b'\x02\x00\x00\x07\x00\x02'
        mac_by = b'\x02\x00\x00\x07\x00\x03'
        mac_pl = b'\x02\x00\x00\x07\x00\x04'
        tx.sendall(make_hello('lktx', links=True))
        rx.sendall(make_hello('lkrx'))
        by.sendall(make_hello('lkby'))
        plain.sendall(make_hello('lkplain'))
        chan = dict(channel_freq=CH6, channel_flags=CHF_2GHZ | CHF_HT20)
        for s, m in ((tx, mac_tx), (rx, mac_rx), (by, mac_by), (plain, mac_pl)):
            _tune(s, m, **chan)
        r1 = h.ctl_cmd('SET_LOSS lktx lkrx 1.0')
        r2 = h.ctl_cmd('SET_LOSS lktx lkby 1.0')
        h.expect('OK' in r1 and 'OK' in r2, 'loss links set', repr((r1[:60], r2[:60])))
        _drain_all([rx, by, plain])

        reps = _read_link_reports(tx, 2.5)
        last = reps[-1] if reps else {}
        h.expect(bool(reps), 'a peer that asked gets link reports')
        h.expect(last.get(mac_rx) == (2, 10000),
                 'the report gives the fixed loss to the receiver (1/10000)',
                 repr(last.get(mac_rx)))
        h.expect(mac_tx not in last, 'the report leaves out the peer itself')
        h.expect(not _read_link_reports(plain, 1.2),
                 'a peer that did not ask gets no link reports')

        # An 802.11 data frame to mac_rx: FC, duration, addr1, addr2, addr3.
        def data(marker):
            hdr = b'\x08\x00\x00\x00' + mac_rx + mac_tx + mac_tx + b'\x00\x00'
            return (hdr + marker).ljust(64, b'\x00')

        m1 = b'LK-DELIVERED-' + os.urandom(12)
        tx.sendall(make_frame(mac_tx, payload=data(m1), flags=FRAME_F_DELIVERED, **chan))
        got_rx, _ = _recv_with_marker(rx, m1, timeout=0.5)
        got_by, _ = _recv_with_marker(by, m1, timeout=0.5)
        h.expect(got_rx, 'a DELIVERED frame reaches its receiver despite 100% loss')
        h.expect(not got_by, 'a bystander still draws its own loss for it')

        m2 = b'LK-PLAIN-' + os.urandom(12)
        tx.sendall(make_frame(mac_tx, payload=data(m2), **chan))
        got_rx, _ = _recv_with_marker(rx, m2, timeout=0.5)
        h.expect(not got_rx, 'without DELIVERED the hub draws the loss (control)')

        h.ctl_cmd('SET_MODEL none')
        _drain_all([tx])
        reps = _read_link_reports(tx, 1.5)
        h.expect(bool(reps) and reps[-1] == {},
                 'with the model off the reports are empty', repr(reps[-1:]))
    finally:
        tx.close(); rx.close(); by.close(); plain.close()


def test_hub_survives_garbage(h: Harness):
    h.section('Defensive: hub survives garbage on data socket')
    s = h.data_conn()
    try:
        # Bad length prefix (huge) - hub should disconnect peer, stay up
        s.sendall(b'\xff\xff\xff\xff' + b'A' * 32)
        time.sleep(0.1)
        h.expect(h.hub.poll() is None,
                 'hub survives oversized length prefix',
                 'hub exited')
    finally:
        s.close()

    s = h.data_conn()
    try:
        # Truncated header
        s.sendall(b'\x00\x00\x00\x10' + b'\x00' * 8)
        time.sleep(0.1)
        h.expect(h.hub.poll() is None,
                 'hub survives truncated message',
                 'hub exited')
    finally:
        s.close()


# =====================================================================
# Main
# =====================================================================
def test_mode_and_channel_in_list_peers(h: Harness):
    h.section('MODE+CHAN: LIST_PEERS reports inferred mode and channel')
    h.restart_hub()
    ap  = h.data_conn()
    sta = h.data_conn()
    try:
        mac_ap  = b'\x02\x00\x00\x00\x0a\xaa'
        mac_sta = b'\x02\x00\x00\x00\x0a\xbb'
        # frame-control first byte/second byte:
        beacon    = b'\x80\x00'   # mgmt subtype 8   -> AP
        data_fds  = b'\x08\x02'   # data FromDS       -> AP
        data_tods = b'\x08\x01'   # data ToDS         -> STA
        CH6 = 2437
        CHF = CHF_2GHZ | CHF_HT20
        ap.sendall(make_frame(mac_ap, channel_freq=CH6, channel_flags=CHF,
                              payload=beacon + b'\x00' * 64))
        ap.sendall(make_frame(mac_ap, channel_freq=CH6, channel_flags=CHF,
                              payload=data_fds + b'\x00' * 64))
        sta.sendall(make_frame(mac_sta, channel_freq=CH6, channel_flags=CHF,
                               payload=data_tods + b'\x00' * 64))
        h.drain(ap); h.drain(sta)

        r = h.ctl_cmd('LIST_PEERS')
        ap_line  = next((l for l in r.splitlines()
                         if '0a:aa' in l), '')
        sta_line = next((l for l in r.splitlines()
                         if '0a:bb' in l), '')
        h.expect('mode=AP' in ap_line, 'beacon/FromDS sender inferred as AP',
                 repr(ap_line))
        h.expect('mode=STA' in sta_line, 'ToDS sender inferred as STA',
                 repr(sta_line))
        h.expect('chan=6' in ap_line and 'band=2.4G' in ap_line
                 and 'width=HT20' in ap_line,
                 'AP line reports channel 6 / 2.4G / HT20', repr(ap_line))
    finally:
        ap.close(); sta.close()


def test_survey_channel_utilisation(h: Harness):
    h.section('SURVEY: per-channel utilisation report')
    h.restart_hub()
    a = h.data_conn()
    b = h.data_conn()
    try:
        mac_a = b'\x02\x00\x00\x00\x0b\xaa'
        mac_b = b'\x02\x00\x00\x00\x0b\xbb'
        CH6, CH36 = 2437, 5180
        for _ in range(10):
            a.sendall(make_frame(mac_a, channel_freq=CH6,
                                 channel_flags=CHF_2GHZ | CHF_HT20,
                                 payload=b'\x08\x02' + b'\x00' * 500))
        b.sendall(make_frame(mac_b, channel_freq=CH36,
                             channel_flags=CHF_5GHZ | CHF_HT20,
                             payload=b'\x08\x02' + b'\x00' * 100))
        h.drain(a); h.drain(b)

        r = h.ctl_cmd('SURVEY')
        h.expect(r.startswith('OK survey window='),
                 'SURVEY returns a window header', repr(r[:80]))
        h.expect('chan=6' in r and 'freq=2437MHz' in r,
                 'SURVEY lists the 2.4G channel', repr(r))
        h.expect('chan=36' in r and 'freq=5180MHz' in r,
                 'SURVEY lists the 5G channel', repr(r))
        h.expect('util=' in r and 'airtime=' in r,
                 'SURVEY reports airtime + utilisation', repr(r))

        # RESET clears the buckets.
        rr = h.ctl_cmd('SURVEY RESET')
        h.expect('OK survey reset' in rr, 'SURVEY RESET acknowledged',
                 repr(rr))
        r2 = h.ctl_cmd('SURVEY')
        h.expect('chans=0' in r2, 'SURVEY empty after reset', repr(r2))
    finally:
        a.close(); b.close()


def test_diag_reports_sender_channel(h: Harness):
    h.section('DIAG: exposes header version + raw channel of each sender')
    h.restart_hub()
    zero = h.data_conn()   # v2 header, but channel_freq=0 (buggy sender)
    good = h.data_conn()   # v2 header with a real channel
    try:
        beacon = b'\x80\x00' + b'\x00' * 64
        zero.sendall(make_frame(b'\x52\x54\x00\x00\x00\xaa',
                                channel_freq=0, payload=beacon))
        good.sendall(make_frame(b'\x52\x54\x00\x00\x00\xbb',
                                channel_freq=2462,
                                channel_flags=CHF_2GHZ | CHF_HT20,
                                payload=beacon))
        h.drain(zero); h.drain(good)

        r = h.ctl_cmd('DIAG')
        zero_line = next((l for l in r.splitlines() if '00:aa' in l or
                          'peer=0' in l), '')
        h.expect('hdrver=2' in r, 'DIAG reports header version', repr(r))
        h.expect('chan_freq=0' in r,
                 'DIAG shows the zero-channel sender as chan_freq=0', repr(r))
        h.expect('chan_freq=2462' in r,
                 'DIAG shows the good sender as chan_freq=2462', repr(r))
    finally:
        zero.close(); good.close()


def _read_air_reports(sock, timeout):
    """Read length-prefixed messages for up to `timeout` s and return the
    air reports among them as (freq, radios, backlog_us)."""
    reports, buf = [], b''
    end = time.time() + timeout
    while time.time() < end:
        sock.settimeout(max(0.01, end - time.time()))
        try:
            chunk = sock.recv(65536)
        except socket.timeout:
            break
        if not chunk:
            break
        buf += chunk
        while len(buf) >= 4:
            (n,) = struct.unpack('!I', buf[:4])
            if len(buf) < 4 + n:
                break
            body, buf = buf[4:4 + n], buf[4 + n:]
            if n >= 12 and struct.unpack('<I', body[:4])[0] == AIR_MAGIC:
                reports.append(struct.unpack('<HHI', body[4:12]))
    return reports


def test_air_reports_shared_channel(h: Harness):
    h.section('Shared airtime: the channel\'s backlog goes to the radios on '
              'it that ask, and to no one else')
    h.restart_hub()
    a, b, plain, other = (h.data_conn() for _ in range(4))
    try:
        mac_a = b'\x02\x00\x00\x08\x00\x01'
        mac_b = b'\x02\x00\x00\x08\x00\x02'
        mac_p = b'\x02\x00\x00\x08\x00\x03'
        mac_o = b'\x02\x00\x00\x08\x00\x04'
        a.sendall(make_hello('aira', air=True))
        b.sendall(make_hello('airb', air=True))
        plain.sendall(make_hello('airplain'))
        other.sendall(make_hello('airother', air=True))
        ch6 = dict(channel_freq=CH6, channel_flags=CHF_2GHZ | CHF_HT20)
        for s, m in ((a, mac_a), (b, mac_b), (plain, mac_p)):
            _tune(s, m, **ch6)
        _tune(other, mac_o, channel_freq=CH11, channel_flags=CHF_2GHZ | CHF_HT20)
        _drain_all([a, b, plain, other], settle=0.2)
        time.sleep(0.01)
        # b sends 20 unicast 1500-byte data frames at 6 Mbit/s: ~2.2 ms each.
        data = b'\x08\x00\x00\x00' + mac_a + mac_b + mac_b + b'\x00\x00'
        data += b'\x00' * (1500 - len(data))
        for _ in range(20):
            b.sendall(make_frame(mac_b, payload=data, rate_code=0x0B, **ch6))
        ra = _read_air_reports(a, 0.4)
        rp = _read_air_reports(plain, 0.2)
        ro = _read_air_reports(other, 0.2)
        h.expect(len(ra) >= 1 and ra[0][0] == CH6,
                 'a radio on the channel that asked gets an air report for it',
                 repr(ra[:3]))
        h.expect(bool(ra) and max(r[2] for r in ra) >= 10000,
                 'its backlog reflects the other radio\'s frames (>= 10 ms)',
                 repr(ra[:3]))
        h.expect(bool(ra) and ra[0][1] >= 1, 'it counts the radios sending',
                 repr(ra[:3]))
        h.expect(rp == [], 'a radio that did not ask gets none', repr(rp[:3]))
        h.expect(ro == [], 'a radio on another channel gets none', repr(ro[:3]))
        r = h.ctl_cmd('STATS')
        h.expect('air_reports=' in r, 'STATS counts air reports', repr(r[:120]))
    finally:
        a.close(); b.close(); plain.close(); other.close()


TESTS = [
    test_c4_socket_perms,
    test_list_peers_empty,
    test_l6_tx_drop_column,
    test_air_reports_shared_channel,
    test_c3_maclist_capacity,
    test_mac1_scan_randomization_does_not_fill_the_table,
    test_mac2_full_table_still_learns_the_current_address,
    test_mac3_forget_macs_keeps_physical_state,
    test_c2_load_config_recursion,
    test_h5_quit_in_load_config,
    test_h5_orig_large_response,
    # Channel-filter family
    test_c1_channel_mismatch_drops,
    test_c1_channel_match_delivers,
    test_c1_v1_broadcast,
    test_c1_ht40_plus_minus_dont_collide,
    test_c1_ht40_to_ht20_delivers,
    test_c1_ht40_match_delivers,
    test_c1_multichannel_fanout_isolation,
    test_c1_vht80_center_mismatch_drops,
    test_c1_vht80_center_match_delivers,
    # A: wide-channel bond-encoding mismatch (VM vs phys-bridge)
    test_a_vht80_mixed_bond_delivers,
    test_a_vht80_mixed_bond_center_mismatch_still_drops,
    # HE / VHT160 / VHT80+80 + rate-table physics
    test_c1_he80_center_match_delivers,
    test_c1_he80_center_mismatch_drops,
    test_c1_he40_to_he20_delivers,
    test_c1_vht160_center_match_delivers,
    test_c1_vht160_center_mismatch_drops,
    test_c1_vht80_80_center2_match_delivers,
    test_c1_vht80_80_center2_mismatch_drops,
    test_m3_he_mcs_rate_thresholds,
    test_c1_channel_change_mid_stream,
    test_c1_channel_announcement,
    # B: inter-hub bridge trunk must not be channel-filtered
    test_b_bridge_trunk_not_channel_filtered,
    test_node_flag_demotes_tcp_peer_to_radio,
    # Physical bridge: real-radio links bypass the simulated physics
    test_phys_bridge_exempt_from_physics,
    test_links_reports_and_delivered_frames,
    # Mode inference + channel utilisation ("site survey")
    test_mode_and_channel_in_list_peers,
    test_survey_channel_utilisation,
    test_diag_reports_sender_channel,
    # Resource lifecycle + defensive
    test_h1h2_h7_node_recycling,
    test_hub_survives_garbage,
]


def main():
    h = Harness()
    try:
        h.start_hub()
        for fn in TESTS:
            try:
                fn(h)
            except Exception as e:
                h.failed += 1
                h.failures.append((fn.__name__, f'crash: {e!r}'))
                print(f'   CRASH {fn.__name__}: {e!r}')
                # If the hub died, restart so subsequent tests can run
                if h.hub is None or h.hub.poll() is not None:
                    print('   (hub died; restarting)')
                    h.start_hub()
    finally:
        rc = h.report()
        h.cleanup()
    sys.exit(rc)


if __name__ == '__main__':
    main()
