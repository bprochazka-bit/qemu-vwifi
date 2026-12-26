#
# vwifi-pseudohost — a minimal server-side TCP
#
# SPDX-License-Identifier: GPL-2.0-or-later
#
# Just enough TCP for a pseudo-host or pseudo-AP to *host* services:
# passive open (listen), the three-way handshake, in-order data both
# ways, and an orderly close.  It is server-side and single-segment-at-a-
# time; the medium is virtual and effectively lossless, so there is no
# retransmission timer, no congestion control, and no reassembly of
# out-of-order segments — a gap is simply re-ACKed and the sender resends.
# That is a deliberate scope: it makes LPD, a small HTTP page, and an
# SMB-style banner work, which is what the service layer needs, without
# dragging a full stack in.
#
# A TCPService (services.py) registers its ports here; on an established
# connection the stack calls the service's on_connect/on_data/on_close,
# and the service writes back through conn.send().
#
import collections
import os
import struct
import time

from . import netstack

# flags
FIN = 0x01
SYN = 0x02
RST = 0x04
PSH = 0x08
ACK = 0x10

# connection states
LISTEN = "LISTEN"
SYN_SENT = "SYN_SENT"                       # active open, awaiting SYN|ACK
SYN_RCVD = "SYN_RCVD"
ESTABLISHED = "ESTABLISHED"
CLOSE_WAIT = "CLOSE_WAIT"
LAST_ACK = "LAST_ACK"
FIN_WAIT_1 = "FIN_WAIT_1"
CLOSED = "CLOSED"

WINDOW = 64240
# We never fragment IP (DF is set) and advertise no MSS option, so every
# outbound segment must fit a single link frame on its own: keep the
# payload comfortably under a 1500-byte MTU (1400 + 20 TCP + 20 IP = 1440).
# A response larger than this (e.g. WSD device metadata, an IPP attribute
# set) is split across several segments; without this a client such as
# Windows' WSDAPI silently drops the oversized packet and the exchange
# looks like it "completed" while the peer got nothing usable.
MSS = 1400

# Retransmission.  The air is lossless, but a client connection now runs
# through a router VM to a far-end server, and a student's deauth can drop
# a frame mid-stream; a stack that never retransmits simply hangs.  Keep it
# simple: one RTO per connection, doubled per retry, give up after a few.
RTO_INITIAL = 1.0
RTO_MAX = 16.0
MAX_RETRIES = 6
IDLE_TIMEOUT = 300.0          # drop connections silent this long


def _u32(x):
    return x & 0xFFFFFFFF


class TCPConn:
    """One TCP connection.  Handed to a service; the service calls send()
    and close()."""

    def __init__(self, stack, local_ip, local_port, remote_ip, remote_port,
                 tcpstack):
        self.stack = stack
        self.local_ip = local_ip
        self.local_port = local_port
        self.remote_ip = remote_ip
        self.remote_port = remote_port
        self._tcp = tcpstack
        self.state = LISTEN
        self.iss = struct.unpack(">I", os.urandom(4))[0]
        self.snd_nxt = self.iss
        self.snd_una = self.iss
        self.rcv_nxt = 0
        self.service = None
        self.data = {}          # opaque per-connection scratch for services
        # In-flight segments that consume sequence space, oldest first:
        # [seq, seq_end, flags, payload, sent_at, tries]
        self._unacked = collections.deque()
        self.rto = RTO_INITIAL
        self.last_activity = time.monotonic()

    @property
    def key(self):
        return (self.remote_ip, self.remote_port, self.local_port)

    # -- outbound ----------------------------------------------------------
    def _segment(self, flags, payload=b"", seq=None, options=b""):
        seq = self.snd_nxt if seq is None else seq
        seg = _build_segment(self.local_port, self.remote_port,
                             seq, self.rcv_nxt, flags, payload,
                             self.local_ip, self.remote_ip, options)
        self.stack.send_ip(self.remote_ip, netstack.IPPROTO_TCP, seg,
                           src_ip=self.local_ip)
        # Anything that consumes sequence space is tracked until ACKed.
        span = len(payload) + (1 if flags & (SYN | FIN) else 0)
        if span and (seq == self.snd_nxt):
            self._unacked.append([seq, _u32(seq + span), flags, payload,
                                  time.monotonic(), 0, options])

    def _on_ack(self, ack):
        """Retire in-flight segments covered by a cumulative ACK."""
        progressed = False
        while self._unacked and _seq_le(self._unacked[0][1], ack):
            self._unacked.popleft()
            progressed = True
        if progressed:
            self.rto = RTO_INITIAL
            if self._unacked:
                self._unacked[0][4] = time.monotonic()

    def _retransmit_due(self, now):
        """Resend the oldest unacked segment if its timer fired.
        Returns False once the connection should be abandoned."""
        if not self._unacked:
            return True
        e = self._unacked[0]
        if now - e[4] < self.rto:
            return True
        if e[5] >= MAX_RETRIES:
            return False
        e[5] += 1
        e[4] = now
        self.rto = min(self.rto * 2, RTO_MAX)
        flags = e[2]
        if not (flags & SYN) or self.state != SYN_SENT:
            flags |= ACK
        seg = _build_segment(self.local_port, self.remote_port, e[0],
                             self.rcv_nxt, flags, e[3], self.local_ip,
                             self.remote_ip, e[6])
        self.stack.send_ip(self.remote_ip, netstack.IPPROTO_TCP, seg,
                           src_ip=self.local_ip)
        return True

    def send(self, data):
        """Send application data to the peer, split into MSS-sized segments.

        The medium is lossless and in-order, so we can stream the segments
        back to back with no retransmit timer; PSH is set only on the last
        one.  Splitting is mandatory, not an optimisation: an oversized
        single segment would need IP fragmentation we do not do, and the
        peer drops it.
        """
        if self.state not in (ESTABLISHED, CLOSE_WAIT):
            return
        if not data:
            return
        off, n = 0, len(data)
        while off < n:
            chunk = data[off:off + MSS]
            off += len(chunk)
            flags = ACK | (PSH if off >= n else 0)
            self._segment(flags, chunk)
            self.snd_nxt = _u32(self.snd_nxt + len(chunk))

    def close(self):
        if self.state in (ESTABLISHED,):
            self._segment(FIN | ACK)
            self.snd_nxt = _u32(self.snd_nxt + 1)
            self.state = FIN_WAIT_1
        elif self.state == CLOSE_WAIT:
            self._segment(FIN | ACK)
            self.snd_nxt = _u32(self.snd_nxt + 1)
            self.state = LAST_ACK

    def _ack(self):
        self._segment(ACK)


class TCPStack:
    def __init__(self, stack, log=None):
        self.stack = stack
        self.log = log or (lambda *a: None)
        self.listeners = {}                    # port -> service
        self.conns = {}                        # (rip, rport, lport) -> conn
        self._ephemeral = 49152                # next outbound local port
        # 4-tuples of connections we just closed. A real stack keeps these in
        # TIME_WAIT to absorb the peer's straggling FIN/ACK retransmits; we
        # keep a small bounded history so those stragglers are ignored instead
        # of drawing a RST. That RST is not cosmetic: sent right after a clean
        # close of a WSD metadata connection, Windows reads it as the transfer
        # having been aborted and refuses to install the device.
        self._closed = collections.deque(maxlen=128)
        stack.attach_tcp(self)

    def listen(self, port, service):
        self.listeners[port] = service

    # -- active open (client) ---------------------------------------------
    def connect(self, remote_ip, remote_port, handler):
        """Open an outbound connection to remote_ip:remote_port.

        `handler` is called like a service: on_connect(conn) once the
        handshake completes (send the request there), on_data(conn, bytes)
        for the reply, on_close(conn) when the peer closes. Used to push
        WS-Eventing notifications back to a subscriber. The medium is
        lossless, so no SYN retransmit timer is needed.
        """
        remote_ip = netstack.ip_bytes(remote_ip)
        lport = self._next_ephemeral()
        conn = TCPConn(self.stack, self.stack.ip, lport, remote_ip,
                       remote_port, self)
        conn.service = handler
        conn.state = SYN_SENT
        self.conns[conn.key] = conn
        conn._segment(SYN, options=_mss_option())   # SYN, seq = iss
        conn.snd_nxt = _u32(conn.snd_nxt + 1)
        return conn

    def tick(self):
        """Run retransmission and idle timers; call from the host loop."""
        now = time.monotonic()
        for conn in list(self.conns.values()):
            if not conn._retransmit_due(now):
                self.log("tcp: %s:%d unreachable after %d retries" % (
                    netstack.ip_str(conn.remote_ip), conn.remote_port,
                    MAX_RETRIES))
                self._fail(conn, "timeout")
            elif now - conn.last_activity > IDLE_TIMEOUT and \
                    not conn._unacked:
                self._fail(conn, "idle")

    def _fail(self, conn, reason):
        self._drop(conn)
        fn = getattr(conn.service, "on_error", None)
        if fn:
            try:
                fn(conn, reason)
            except Exception as e:                      # noqa: BLE001
                self.log("tcp: on_error raised: %s" % e)

    def _next_ephemeral(self):
        for _ in range(16384):
            self._ephemeral += 1
            if self._ephemeral > 65535:
                self._ephemeral = 49152
            if not any(lport == self._ephemeral
                       for (_r, _p, lport) in self.conns):
                return self._ephemeral
        return self._ephemeral

    # -- ingress -----------------------------------------------------------
    def on_segment(self, src_ip, dst_ip, seg):
        if len(seg) < 20:
            return
        (sport, dport, seq, ack, off_flags, _win, _sum, _urg) = \
            struct.unpack_from(">HHIIHHHH", seg, 0)
        data_off = (off_flags >> 12) * 4
        flags = off_flags & 0x3F
        payload = seg[data_off:]
        key = (src_ip, sport, dport)
        conn = self.conns.get(key)

        if conn is None:
            if (flags & SYN) and not (flags & ACK) and dport in self.listeners:
                self._accept(src_ip, sport, dport, seq)
            elif flags & RST:
                pass                            # stray RST: nothing to reset
            elif not (flags & SYN) and key in self._closed:
                # A straggling FIN/ACK for a connection we just closed
                # cleanly. A real stack would swallow it in TIME_WAIT;
                # answering with a RST makes the peer believe the close was
                # an abort (fatal for a just-delivered WSD metadata fetch).
                pass
            else:
                # genuinely unknown connection (or data to a dead one) ->
                # reset the peer so it fails fast
                self._send_rst(dst_ip, src_ip, dport, sport, ack, seq,
                               flags, len(payload))
            return

        conn.last_activity = time.monotonic()
        if flags & RST:
            self._fail(conn, "reset")
            return
        self._deliver(conn, seq, ack, flags, payload)

    def _accept(self, rip, rport, lport, seq):
        conn = TCPConn(self.stack, self.stack.ip, lport, rip, rport, self)
        conn.rcv_nxt = _u32(seq + 1)
        conn.state = SYN_RCVD
        conn.service = self.listeners[lport]
        conn._segment(SYN | ACK, options=_mss_option())
        conn.snd_nxt = _u32(conn.snd_nxt + 1)
        self.conns[conn.key] = conn

    def _deliver(self, conn, seq, ack, flags, payload):
        if conn.state == SYN_SENT:
            # Expect the peer's SYN|ACK to our active open; finish the
            # handshake and hand the connection to the client handler.
            if (flags & SYN) and (flags & ACK) and ack == conn.snd_nxt:
                conn.snd_una = ack
                conn._on_ack(ack)
                conn.rcv_nxt = _u32(seq + 1)
                conn.state = ESTABLISHED
                conn._ack()
                self._call(conn, "on_connect")
            elif flags & SYN and not (flags & ACK):
                pass                            # simultaneous open: ignore
            return

        if conn.state == SYN_RCVD:
            if (flags & ACK) and ack == conn.snd_nxt:
                conn.snd_una = ack
                conn._on_ack(ack)
                conn.state = ESTABLISHED
                self._call(conn, "on_connect")
            # A client that sends data with the handshake ACK falls
            # through to the ESTABLISHED handling below.
            if conn.state != ESTABLISHED:
                return

        if flags & ACK:
            conn.snd_una = ack
            conn._on_ack(ack)

        if payload:
            if seq == conn.rcv_nxt:
                conn.rcv_nxt = _u32(conn.rcv_nxt + len(payload))
                conn._ack()
                self._call(conn, "on_data", payload)
            else:
                conn._ack()                    # out of order: re-ACK, drop

        if flags & FIN:
            fin_seq = _u32(seq + len(payload))
            if fin_seq == conn.rcv_nxt or not payload:
                conn.rcv_nxt = _u32(conn.rcv_nxt + 1)
                conn._ack()
                if conn.state == ESTABLISHED:
                    conn.state = CLOSE_WAIT
                    self._call(conn, "on_close")
                    if conn.state == CLOSE_WAIT:
                        conn.close()           # send our FIN
                elif conn.state == FIN_WAIT_1:
                    conn.state = CLOSED
                    self._drop(conn)

        if conn.state == LAST_ACK and (flags & ACK) and not payload:
            self._drop(conn)

    def _call(self, conn, hook, *args):
        svc = conn.service
        fn = getattr(svc, hook, None)
        if fn:
            try:
                fn(conn, *args)
            except Exception as e:                     # a broken service
                self.log("tcp: service %s raised: %s" % (hook, e))
                conn.close()

    def _drop(self, conn):
        conn.state = CLOSED
        self.conns.pop(conn.key, None)
        # Remember it briefly so late FIN/ACK retransmits are ignored rather
        # than answered with a RST (see on_segment / _closed).
        self._closed.append(conn.key)

    def _send_rst(self, local_ip, remote_ip, lport, rport, ack, seq, flags,
                  plen):
        # RST to a stray segment; seq/ack per RFC 793.
        if flags & ACK:
            rseq, rack, rflags = ack, 0, RST
        else:
            rseq, rack, rflags = 0, _u32(seq + plen + (1 if flags & SYN else 0)), \
                RST | ACK
        seg = _build_segment(lport, rport, rseq, rack, rflags, b"",
                             local_ip, remote_ip)
        self.stack.send_ip(remote_ip, netstack.IPPROTO_TCP, seg,
                           src_ip=local_ip)


def _seq_le(a, b):
    """a <= b in 32-bit sequence space."""
    return ((b - a) & 0xFFFFFFFF) < 0x80000000


def _mss_option():
    return struct.pack(">BBH", 2, 4, MSS)


def _build_segment(sport, dport, seq, ack, flags, payload, src_ip, dst_ip,
                   options=b""):
    if len(options) % 4:
        options += b"\x01" * (4 - len(options) % 4)      # NOP pad
    hdr = struct.pack(">HHIIHHHH", sport, dport, _u32(seq), _u32(ack),
                      ((5 + len(options) // 4) << 12) | flags, WINDOW, 0, 0)
    hdr += options
    seg = hdr + payload
    pseudo = (src_ip + dst_ip + bytes([0, netstack.IPPROTO_TCP])
              + struct.pack(">H", len(seg)))
    c = netstack._cksum(pseudo + seg)
    return seg[:16] + struct.pack(">H", c) + seg[18:]
