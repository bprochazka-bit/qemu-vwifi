#
# vwifi-pseudohost - traffic generation
#
# SPDX-License-Identifier: GPL-2.0-or-later
#
# The service framework made pseudo-hosts *answer* like the device they
# impersonate.  This module makes them *talk* like it: the DNS lookups,
# connectivity checks, push-channel keepalives, telemetry uploads, update
# checks, discovery multicasts and LAN printing a real device generates on
# its own.  To a passive observer that self-originated stream is most of
# what identifies a device, so it matters as much as the open ports.
#
# A device runs a *traffic plan*: a list of flows, each one an action
# (what to send) plus a schedule (when).  Plans are plain data
# (traffic_plans.py ships one per device class; --traffic-file adds more
# as JSON), so describing a new device's chatter needs no code:
#
#   {"kind": "https", "host": "settings-win.data.microsoft.com",
#    "path": "/settings/v2.0/wsd/muse", "every": [1500, 2100]}
#
# Schedule keys (seconds; a [lo, hi] pair means uniform random):
#   start   first run after the lease          (default: random in every)
#   every   interval between runs              (omit: run once)
#   burst   actions per run, e.g. [3, 8]       (default 1)
#   gap     spacing inside a burst             (default [1, 5])
#   prob    chance a scheduled run happens     (default 1.0)
# "host" may be a list - each run picks one.  Strings take {placeholders}:
#   hostname mac mac_nocolon ip gateway org_domain org_tenant rand8 uuid
#   n (1-50), plus any --traffic-var name=value.
#
# Everything runs on the host's single event loop; nothing blocks.
#
import json
import os
import random
import ssl
import string
import struct
import time
import uuid as uuidlib

from . import netstack
from .dnsclient import Resolver
from .services import Service

MDNS_ADDR = "224.0.0.251"
SSDP_ADDR = "239.255.255.250"
LLMNR_ADDR = "224.0.0.252"
WSD_ADDR = "239.255.255.250"

REQUEST_TIMEOUT = 25.0


def _span(v, default=None):
    """A schedule value -> a random float.  Accepts n, [lo, hi], None."""
    if v is None:
        return default
    if isinstance(v, (list, tuple)):
        lo, hi = float(v[0]), float(v[-1])
        return random.uniform(min(lo, hi), max(lo, hi))
    return float(v)


def _is_ip(s):
    parts = str(s).split(".")
    return len(parts) == 4 and all(p.isdigit() and int(p) < 256
                                   for p in parts)


class _Vars(dict):
    def __missing__(self, key):
        return "{" + key + "}"


# ---------------------------------------------------------------------------
# TCP client handlers.  Each is the `service` of one outbound TCPConn.
# ---------------------------------------------------------------------------

class _Client:
    """Base: tracks completion so the engine can reap stuck connections."""

    def __init__(self, engine, label):
        self.engine = engine
        self.label = label
        self.conn = None
        self.done = False
        self.deadline = time.monotonic() + REQUEST_TIMEOUT
        self.rx_bytes = 0
        self.tx_bytes = 0
        self.handshaken = False

    def finish(self, ok=True, why=""):
        if self.done:
            return
        self.done = True
        if self.conn is not None and self.conn.state != "CLOSED":
            self.conn.close()
        self.engine._client_done(self, ok, why)

    # TCP hooks
    def on_connect(self, conn):
        self.conn = conn

    def on_data(self, conn, data):
        self.rx_bytes += len(data)

    def on_close(self, conn):
        self.finish(True, "closed")

    def on_error(self, conn, reason):
        self.finish(False, reason)

    def send(self, data):
        self.tx_bytes += len(data)
        self.conn.send(data)


class RawTCPClient(_Client):
    """Connect, send a payload (or a script of payloads), read, close."""

    def __init__(self, engine, label, payloads, read_for=2.0, hold=0.0):
        super().__init__(engine, label)
        self.payloads = list(payloads)
        self.read_for = read_for
        self.hold = hold

    def on_connect(self, conn):
        super().on_connect(conn)
        if self.payloads:
            self.send(self.payloads.pop(0))
        self.deadline = time.monotonic() + max(self.read_for, self.hold) + 1

    def on_data(self, conn, data):
        super().on_data(conn, data)
        if self.payloads:
            self.send(self.payloads.pop(0))

    def expire(self):
        # Timed close is the normal end of a raw exchange, not a failure.
        self.finish(True, "done")


class _TLSMixin:
    def _tls_init(self, sni, alpn=("http/1.1",)):
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        ctx.check_hostname = False
        ctx.verify_mode = ssl.CERT_NONE
        if alpn:
            ctx.set_alpn_protocols(list(alpn))
        self._in = ssl.MemoryBIO()
        self._out = ssl.MemoryBIO()
        self.tls = ctx.wrap_bio(self._in, self._out,
                                server_hostname=sni if sni and not
                                _is_ip(sni) else None)
        self.handshaken = False

    def _flush(self):
        data = self._out.read()
        if data:
            self.send(data)

    def _tls_step(self, incoming=b""):
        """Feed bytes in; drive the handshake; return decrypted app data
        (b"" if none) or None when the peer closed the TLS session."""
        if incoming:
            self._in.write(incoming)
        if not self.handshaken:
            try:
                self.tls.do_handshake()
                self.handshaken = True
                self._flush()
                self.on_tls_ready()
            except ssl.SSLWantReadError:
                self._flush()
                return b""
            except ssl.SSLError as e:
                self._flush()
                self.finish(False, "tls: %s" % e.reason)
                return b""
        out = bytearray()
        while True:
            try:
                chunk = self.tls.read(65536)
            except ssl.SSLWantReadError:
                break
            except ssl.SSLZeroReturnError:
                return None
            except ssl.SSLError as e:
                self.finish(False, "tls: %s" % e.reason)
                break
            if not chunk:
                break
            out += chunk
        self._flush()
        return bytes(out)

    def tls_write(self, data):
        self.tls.write(data)
        self._flush()

    def on_tls_ready(self):
        pass


class HTTPClient(_Client, _TLSMixin):
    """One HTTP/1.1 exchange, cleartext or over TLS."""

    def __init__(self, engine, label, request, tls=False, sni=None):
        super().__init__(engine, label)
        self.request = request
        self.use_tls = tls
        self.sni = sni
        self.buf = bytearray()
        self.status = None

    def on_connect(self, conn):
        super().on_connect(conn)
        if self.use_tls:
            self._tls_init(self.sni)
            self._tls_step()
        else:
            self.send(self.request)

    def on_tls_ready(self):
        self.tls_write(self.request)

    def on_data(self, conn, data):
        super().on_data(conn, data)
        if self.use_tls:
            app = self._tls_step(data)
            if app is None:
                self.finish(True, "closed")
                return
        else:
            app = data
        if app:
            self.buf += app
            self._check_complete()

    def _check_complete(self):
        head, sep, body = bytes(self.buf).partition(b"\r\n\r\n")
        if not sep:
            return
        if self.status is None:
            try:
                self.status = int(head.split(b" ", 2)[1])
            except (IndexError, ValueError):
                self.status = 0
        h = head.lower()
        if b"transfer-encoding: chunked" in h:
            if body.endswith(b"0\r\n\r\n"):
                self.finish(True, "http %s" % self.status)
            return
        cl = None
        for line in h.split(b"\r\n"):
            if line.startswith(b"content-length:"):
                try:
                    cl = int(line.split(b":", 1)[1])
                except ValueError:
                    pass
        if cl is None or len(body) >= cl:
            self.finish(True, "http %s" % self.status)


class TLSSessionClient(_Client, _TLSMixin):
    """A long-lived TLS channel: push (APNs, FCM), IMAP/EWS keepalives,
    vendor-cloud sockets.  Sends a greeting, then a small ping every
    `ping_every` seconds until the peer drops it."""

    def __init__(self, engine, label, sni, greeting=b"", ping_bytes=48,
                 ping_every=900.0, alpn=None):
        super().__init__(engine, label)
        self.sni = sni
        self.greeting = greeting
        self.ping_bytes = ping_bytes
        self.ping_every = ping_every
        self.alpn = alpn
        self.next_ping = None
        self.deadline = time.monotonic() + REQUEST_TIMEOUT

    def on_connect(self, conn):
        super().on_connect(conn)
        self._tls_init(self.sni, self.alpn)
        self._tls_step()

    def on_tls_ready(self):
        if self.greeting:
            self.tls_write(self.greeting)
        self.next_ping = time.monotonic() + _span(self.ping_every)
        self.deadline = None                     # long-lived from here

    def on_data(self, conn, data):
        super().on_data(conn, data)
        if self._tls_step(data) is None:
            self.finish(True, "closed")

    def tick(self, now):
        if self.handshaken and self.next_ping and now >= self.next_ping \
                and not self.done:
            self.tls_write(os.urandom(self.ping_bytes))
            self.next_ping = now + _span(self.ping_every)


class SMTPClient(_Client, _TLSMixin):
    """Submission with stored credentials, as an MFP's scan-to-email or a
    line-of-business app does.  STARTTLS when asked (the normal, safe
    configuration); without it the AUTH exchange is readable on the wire,
    which is itself a finding a student can make."""

    def __init__(self, engine, label, helo, user, password, mail_from,
                 rcpt_to, body, starttls=True, sni=None):
        super().__init__(engine, label)
        self.helo, self.user, self.password = helo, user, password
        self.mail_from, self.rcpt_to, self.body = mail_from, rcpt_to, body
        self.starttls, self.sni = starttls, sni
        self.in_tls = False
        self.step = "banner"
        self.lines = b""

    def _say(self, line):
        data = line.encode() + b"\r\n"
        if self.in_tls:
            self.tls_write(data)
        else:
            self.send(data)

    def on_data(self, conn, data):
        super().on_data(conn, data)
        if self.in_tls:
            app = self._tls_step(data)
            if app is None:
                self.finish(True, "closed")
                return
            if not self.handshaken:
                return
            data = app
        self.lines += data
        while b"\r\n" in self.lines:
            line, self.lines = self.lines.split(b"\r\n", 1)
            if len(line) >= 4 and line[3:4] == b"-":
                continue                          # multi-line reply
            self._reply(line[:3], line)

    def on_tls_ready(self):
        self.step = "ehlo2"
        self._say("EHLO " + self.helo)

    def _reply(self, code, line):
        import base64
        s = self.step
        if code[:1] in (b"4", b"5"):
            self._say("QUIT")
            self.finish(False, "smtp %s" % line[:60].decode("latin1"))
            return
        if s == "banner":
            self.step = "ehlo"
            self._say("EHLO " + self.helo)
        elif s == "ehlo" and self.starttls:
            self.step = "starttls"
            self._say("STARTTLS")
        elif s == "starttls":
            self.in_tls = True
            self._tls_init(self.sni, alpn=None)
            self._tls_step()
        elif s in ("ehlo", "ehlo2"):
            self.step = "auth"
            cred = base64.b64encode(("\0%s\0%s" % (
                self.user, self.password)).encode()).decode()
            self._say("AUTH PLAIN " + cred)
        elif s == "auth":
            self.step = "from"
            self._say("MAIL FROM:<%s>" % self.mail_from)
        elif s == "from":
            self.step = "rcpt"
            self._say("RCPT TO:<%s>" % self.rcpt_to)
        elif s == "rcpt":
            self.step = "data"
            self._say("DATA")
        elif s == "data":
            self.step = "sent"
            payload = self.body.replace(b"\r\n.", b"\r\n..") + \
                b"\r\n.\r\n"
            if self.in_tls:
                self.tls_write(payload)
            else:
                self.send(payload)
        elif s == "sent":
            self.step = "quit"
            self._say("QUIT")
        elif s == "quit":
            self.finish(True, "sent")


# ---------------------------------------------------------------------------
# The engine.
# ---------------------------------------------------------------------------

class Flow:
    def __init__(self, spec, scale):
        self.spec = spec
        self.kind = spec["kind"]
        self.scale = scale
        every = spec.get("every")
        start = spec.get("start")
        if start is None:
            start = [3, max(5.0, _span(every, 30.0))] if every else [3, 20]
        self.next_due = time.monotonic() + _span(start) / scale
        self.runs = 0
        self.session = None              # long-lived client, if any

    def reschedule(self):
        every = self.spec.get("every")
        if every is None:
            self.next_due = None
        else:
            self.next_due = time.monotonic() + _span(every) / self.scale


class TrafficEngine(Service):
    """Runs a device's traffic plan.  One per host."""

    name = "traffic"

    def __init__(self, flows, scale=1.0, variables=None, log_each=False,
                 seed=None):
        super().__init__()
        self.specs = list(flows)
        self.scale = max(0.01, float(scale))
        self.extra_vars = dict(variables or {})
        self.log_each = log_each
        self.seed = seed
        self.flows = []
        self.clients = []
        self.timers = []                 # (due, fn)
        self.stats = {}
        self._next_summary = time.monotonic() + 600
        self.resolver = None
        self._was_online = False

    # -- lifecycle -------------------------------------------------------
    def on_start(self):
        if self.seed is not None:
            random.seed("%s" % self.seed)
        self.resolver = Resolver(self.host)
        self.host.resolver = self.resolver

    def _arm(self):
        self.flows = [Flow(s, self.scale) for s in self.specs]
        self.log("plan armed: %d flows" % len(self.flows))

    def on_stop(self):
        for c in list(self.clients):
            c.finish(True, "stop")

    # -- loop ------------------------------------------------------------
    def tick(self):
        try:
            self._tick()
        except Exception as e:                       # noqa: BLE001
            # A plan or client bug must never take the device off the air.
            self.log("tick failed: %s: %s" % (type(e).__name__, e))

    def _tick(self):
        online = self.host.link_up() and self.stack.ip is not None
        if online and not self._was_online:
            self._arm()                  # (re)start the plan after a lease
        if not online and self._was_online:
            for c in list(self.clients):
                c.finish(False, "link down")
            self.timers = []
        self._was_online = online
        if not online:
            return
        now = time.monotonic()
        self.resolver.tick()
        due = [t for t in self.timers if t[0] <= now]
        if due:
            self.timers = [t for t in self.timers if t[0] > now]
            for _t, fn in due:
                self._safe(fn)
        for c in list(self.clients):
            if hasattr(c, "tick"):
                self._safe(lambda c=c: c.tick(now))
            if c.deadline is not None and now > c.deadline and not c.done:
                if hasattr(c, "expire"):
                    self._safe(c.expire)
                else:
                    self._safe(lambda c=c: c.finish(False, "timeout"))
        for f in self.flows:
            if f.next_due is None or now < f.next_due:
                continue
            if f.session is not None and not f.session.done:
                f.next_due = now + 30            # still connected
                continue
            f.reschedule()
            if random.random() > float(f.spec.get("prob", 1.0)):
                continue
            n = int(round(_span(f.spec.get("burst"), 1)))
            gap = f.spec.get("gap", [1, 5])
            at = now
            for i in range(max(1, n)):
                self.timers.append((at, (lambda fl=f: self._run(fl))))
                at += _span(gap) / self.scale
        if now > self._next_summary:
            self._next_summary = now + 600
            if self.stats:
                self.log("last 10 min: " + ", ".join(
                    "%s=%d/%d" % (k, v[0], v[0] + v[1])
                    for k, v in sorted(self.stats.items())))
            self.stats = {}

    def _safe(self, fn):
        try:
            fn()
        except Exception as e:                       # noqa: BLE001
            self.log("action failed: %s: %s" % (type(e).__name__, e))

    def _count(self, kind, ok):
        s = self.stats.setdefault(kind, [0, 0])
        s[0 if ok else 1] += 1

    def _note(self, msg):
        if self.log_each or getattr(self.host, "verbose", False):
            self.log(msg)

    # -- helpers ---------------------------------------------------------
    def vars(self):
        st = self.stack
        v = _Vars(
            hostname=self.host.hostname,
            mac=":".join("%02x" % b for b in self.host.mac),
            mac_nocolon="".join("%02x" % b for b in self.host.mac),
            ip=netstack.ip_str(st.ip) if st.ip else "0.0.0.0",
            gateway=netstack.ip_str(st.gateway) if st.gateway else "",
            org_domain="example.com", org_tenant="contoso",
            rand8=os.urandom(4).hex(), uuid=str(uuidlib.uuid4()),
            n=str(random.randint(1, 50)))
        v.update(self.extra_vars)
        return v

    def fmt(self, s):
        if isinstance(s, (list, tuple)):
            s = random.choice(list(s))
        if not isinstance(s, str):
            return s
        return string.Formatter().vformat(s, (), self.vars())

    def _target(self, spec, cb, key="host"):
        """Resolve spec[key] to an IPv4 and call cb(name, ip)."""
        name = self.fmt(spec.get(key))
        if name in (None, ""):
            return
        if name == "$gateway":
            if self.stack.gateway:
                cb(netstack.ip_str(self.stack.gateway),
                   netstack.ip_str(self.stack.gateway))
            return
        if name == "$dns":
            if self.stack.dns:
                cb(netstack.ip_str(self.stack.dns),
                   netstack.ip_str(self.stack.dns))
            return
        if _is_ip(name):
            cb(name, name)
            return

        def got(ips):
            if ips:
                cb(name, random.choice(ips))
            else:
                self._count("dns", False)
                self._note("dns: %s did not resolve" % name)
        self.resolver.resolve(name, got,
                              also_aaaa=spec.get("aaaa", True))

    def _connect(self, ip, port, client):
        self.clients.append(client)
        client.conn = self.host.tcp.connect(ip, int(port), client)

    def _client_done(self, client, ok, why):
        if client in self.clients:
            self.clients.remove(client)
        self._count(client.label.split(" ")[0], ok)
        self._note("%s %s (%s, tx %d rx %d)" % (
            client.label, "ok" if ok else "failed", why, client.tx_bytes,
            client.rx_bytes))

    # -- dispatch --------------------------------------------------------
    def _run(self, flow):
        fn = getattr(self, "_act_" + flow.kind.replace("-", "_"), None)
        if fn is None:
            self.log("unknown flow kind %r" % flow.kind)
            flow.next_due = None
            return
        flow.runs += 1
        fn(flow, flow.spec)

    # -- actions ---------------------------------------------------------
    def _act_dns(self, flow, spec):
        name = self.fmt(spec["name"])
        qtype = spec.get("qtype", "A")
        self.resolver.resolve(name, lambda a: self._count("dns", True),
                              qtype=qtype)
        self._note("dns: %s %s" % (qtype, name))

    def _http_request(self, spec, host_hdr):
        method = spec.get("method", "GET")
        path = self.fmt(spec.get("path", "/"))
        ua = self.fmt(spec.get("ua", self.host_default_ua()))
        body = b""
        n = int(_span(spec.get("body_bytes"), 0) or 0)
        if n:
            body = os.urandom(n)
            if method == "GET":
                method = "POST"
        hdrs = ["%s %s HTTP/1.1" % (method, path), "Host: %s" % host_hdr,
                "User-Agent: %s" % ua, "Accept: */*",
                "Connection: close"]
        for k, v in (spec.get("headers") or {}).items():
            hdrs.append("%s: %s" % (k, self.fmt(v)))
        if body:
            hdrs.append("Content-Type: %s" % spec.get(
                "content_type", "application/octet-stream"))
            hdrs.append("Content-Length: %d" % len(body))
        return ("\r\n".join(hdrs) + "\r\n\r\n").encode() + body

    def host_default_ua(self):
        return getattr(self.host, "user_agent", None) or \
            "Mozilla/5.0"

    def _act_http(self, flow, spec, tls=False):
        port = int(spec.get("port", 443 if tls else 80))

        def go(name, ip):
            req = self._http_request(spec, name if port in (80, 443)
                                     else "%s:%d" % (name, port))
            label = "%s %s%s" % ("https" if tls else "http", name,
                                 self.fmt(spec.get("path", "/")))
            self._connect(ip, port, HTTPClient(self, label, req, tls=tls,
                                               sni=name))
        self._target(spec, go)

    def _act_https(self, flow, spec):
        self._act_http(flow, spec, tls=True)

    def _act_tls_session(self, flow, spec):
        port = int(spec.get("port", 443))

        def go(name, ip):
            greet = spec.get("greeting_bytes")
            c = TLSSessionClient(
                self, "tls %s:%d" % (name, port), sni=name,
                greeting=os.urandom(int(_span(greet))) if greet else b"",
                ping_bytes=int(_span(spec.get("ping_bytes", 48))),
                ping_every=spec.get("ping_every", 900),
                alpn=spec.get("alpn"))
            flow.session = c
            self._connect(ip, port, c)
        self._target(spec, go)

    def _act_tcp(self, flow, spec):
        port = int(spec["port"])

        def go(name, ip):
            payloads = []
            for p in spec.get("send", []):
                payloads.append(self._payload(p))
            if spec.get("send_bytes"):
                payloads.append(os.urandom(int(_span(spec["send_bytes"]))))
            c = RawTCPClient(self, "%s %s:%d" % (spec.get(
                "label", "tcp"), name, port), payloads,
                read_for=_span(spec.get("read_for", 2.0)),
                hold=_span(spec.get("hold", 0.0)))
            self._connect(ip, port, c)
        self._target(spec, go)

    def _payload(self, p):
        if isinstance(p, dict):
            if "hex" in p:
                return bytes.fromhex(p["hex"])
            if "bytes" in p:
                return os.urandom(int(_span(p["bytes"])))
            if "text" in p:
                return self.fmt(p["text"]).encode().decode(
                    "unicode_escape").encode("latin1")
            if "builtin" in p:
                return BUILTIN_PAYLOADS[p["builtin"]](self, p)
        return self.fmt(str(p)).encode()

    def _act_udp(self, flow, spec):
        port = int(spec["port"])

        def go(name, ip):
            for _ in range(int(_span(spec.get("packets", 1)))):
                data = self._payload(spec.get("payload", {"bytes": 64}))
                sport = int(spec.get("src_port", 0)) or \
                    random.randint(49152, 65535)
                self.stack.send_udp(ip, port, data, src_port=sport)
            self._count(spec.get("label", "udp"), True)
            self._note("udp %s:%d" % (name, port))
        self._target(spec, go)

    def _act_ntp(self, flow, spec):
        def go(name, ip):
            pkt = bytearray(48)
            pkt[0] = 0x23                     # LI 0, v4, client
            t = time.time() + 2208988800
            struct.pack_into(">II", pkt, 40, int(t),
                             int((t % 1) * (1 << 32)))
            sport = int(spec.get("src_port", 0)) or \
                random.randint(49152, 65535)
            self.stack.send_udp(ip, 123, bytes(pkt), src_port=sport)
            self._count("ntp", True)
            self._note("ntp: %s" % name)
        self._target(spec, go, key="server")

    def _act_mdns_query(self, flow, spec):
        from .mdns import encode_name
        qs = spec.get("names", [])
        body = struct.pack(">HHHHHH", 0, 0, len(qs), 0, 0, 0)
        for q in qs:
            body += encode_name(self.fmt(q)) + struct.pack(
                ">HH", QTYPE_NUM.get(spec.get("qtype", "PTR"), 12), 1)
        self.stack.send_udp(MDNS_ADDR, 5353, body, src_port=5353)
        self._count("mdns", True)

    def _act_ssdp_search(self, flow, spec):
        st = self.fmt(spec.get("st", "ssdp:all"))
        msg = ("M-SEARCH * HTTP/1.1\r\nHOST: 239.255.255.250:1900\r\n"
               "MAN: \"ssdp:discover\"\r\nMX: %d\r\nST: %s\r\n"
               "USER-AGENT: %s\r\n\r\n" % (
                   int(spec.get("mx", 2)), st, self.fmt(spec.get(
                       "ua", "Microsoft-Windows/10.0 UPnP/1.0"))))
        self.stack.send_udp(SSDP_ADDR, 1900, msg.encode(),
                            src_port=random.randint(49152, 65535))
        self._count("ssdp", True)

    def _act_llmnr(self, flow, spec):
        from .dnsclient import build_query
        name = self.fmt(spec["name"])
        q = build_query(random.randint(1, 0xFFFF), name, 1, rd=False)
        self.stack.send_udp(LLMNR_ADDR, 5355, q,
                            src_port=random.randint(49152, 65535))
        self._count("llmnr", True)

    def _act_nbns(self, flow, spec):
        name = self.fmt(spec["name"]).upper()[:15].ljust(15) + \
            chr(int(spec.get("suffix", 0)))
        enc = bytes([32]) + bytes(
            b for c in name.encode("latin1")
            for b in (0x41 + (c >> 4), 0x41 + (c & 0x0F))) + b"\x00"
        pkt = struct.pack(">HHHHHH", random.randint(1, 0xFFFF), 0x0110, 1,
                          0, 0, 0) + enc + struct.pack(">HH", 0x20, 1)
        bcast = self._subnet_broadcast()
        self.stack.send_udp(bcast, 137, pkt, src_port=137)
        self._count("nbns", True)

    def _subnet_broadcast(self):
        st = self.stack
        if not st.ip or not st.netmask:
            return "255.255.255.255"
        return netstack.ip_str(bytes((a | (~m & 0xFF))
                                     for a, m in zip(st.ip, st.netmask)))

    def _act_wsd_probe(self, flow, spec):
        mid = uuidlib.uuid4()
        types = spec.get("types", "wsdp:Device")
        msg = WSD_PROBE % {"mid": mid, "types": types}
        self.stack.send_udp(WSD_ADDR, 3702, msg.encode(),
                            src_port=random.randint(49152, 65535))
        self._count("wsd", True)

    def _act_snmp_get(self, flow, spec):
        from . import snmp
        builder = getattr(snmp, "build_get_request", None)
        oid = spec.get("oid", "1.3.6.1.2.1.25.3.5.1.1.1")

        def go(name, ip):
            pkt = builder(spec.get("community", "public"), oid) if builder \
                else _snmp_get(spec.get("community", "public"), oid)
            self.stack.send_udp(ip, 161, pkt,
                                src_port=random.randint(49152, 65535))
            self._count("snmp", True)
        self._target(spec, go)

    def _act_smtp(self, flow, spec):
        port = int(spec.get("port", 587))
        n = int(_span(spec.get("body_bytes", [20000, 400000])))

        def go(name, ip):
            body = _mime_message(self.fmt(spec["from"]),
                                 self.fmt(spec["to"]),
                                 self.fmt(spec.get("subject",
                                                   "Scanned document")),
                                 n)
            c = SMTPClient(self, "smtp %s:%d" % (name, port),
                           helo=self.host.hostname,
                           user=self.fmt(spec["user"]),
                           password=self.fmt(spec["password"]),
                           mail_from=self.fmt(spec["from"]),
                           rcpt_to=self.fmt(spec["to"]), body=body,
                           starttls=spec.get("starttls", True), sni=name)
            c.deadline = time.monotonic() + 60
            self._connect(ip, port, c)
        self._target(spec, go)

    def _act_sip_register(self, flow, spec):
        port = int(spec.get("port", 5060))

        def go(name, ip):
            v = self.vars()
            user = self.fmt(spec.get("user", "{hostname}"))
            dom = self.fmt(spec.get("domain", name))
            branch = "z9hG4bK" + os.urandom(5).hex()
            sport = int(spec.get("src_port", 5060))
            msg = "\r\n".join([
                "REGISTER sip:%s SIP/2.0" % dom,
                "Via: SIP/2.0/UDP %s:%d;branch=%s;rport" % (v["ip"], sport,
                                                            branch),
                "Max-Forwards: 70",
                "From: <sip:%s@%s>;tag=%s" % (user, dom, os.urandom(4).hex()),
                "To: <sip:%s@%s>" % (user, dom),
                "Call-ID: %s@%s" % (os.urandom(8).hex(), v["ip"]),
                "CSeq: %d REGISTER" % flow.runs,
                "Contact: <sip:%s@%s:%d>" % (user, v["ip"], sport),
                "Expires: %d" % int(spec.get("expires", 3600)),
                "User-Agent: %s" % self.fmt(spec.get(
                    "ua", getattr(self.host, "user_agent", "SIP-UA"))),
                "Content-Length: 0", "", ""])
            self.stack.send_udp(ip, port, msg.encode(), src_port=sport)
            self._count("sip", True)
            self._note("sip: REGISTER %s@%s via %s:%d" % (user, dom, ip,
                                                          port))
        self._target(spec, go)

    def _act_rtp(self, flow, spec):
        """A call's media: RTP at pps for `seconds`, as timers."""
        secs = _span(spec.get("seconds", [30, 180]))
        pps = float(spec.get("pps", 50))
        size = int(spec.get("payload_bytes", 160))
        port = int(_span(spec.get("port", [20000, 64999]))) & ~1

        def go(name, ip):
            ssrc = os.urandom(4)
            sport = random.randint(10000, 32766) & ~1
            state = {"seq": random.randint(0, 0xFFFF),
                     "ts": random.randint(0, 0xFFFFFFFF)}
            now = time.monotonic()
            # Group packets per timer so a call doesn't flood the queue.
            step = 0.2
            for i in range(int(secs / step)):
                def burst(st=state):
                    for _ in range(max(1, int(pps * step))):
                        hdr = struct.pack(">BBHI", 0x80, 0,
                                          st["seq"] & 0xFFFF,
                                          st["ts"] & 0xFFFFFFFF) + ssrc
                        st["seq"] += 1
                        st["ts"] += size
                        self.stack.send_udp(ip, port, hdr + os.urandom(size),
                                            src_port=sport)
                self.timers.append((now + i * step, burst))
            self._count("rtp", True)
            self._note("rtp: call to %s:%d for %ds" % (ip, port, secs))
        self._target(spec, go)

    def _act_print_raw(self, flow, spec):
        spec = dict(spec)
        spec.setdefault("port", 9100)
        n = int(_span(spec.get("bytes", [20000, 300000])))
        spec["send"] = [{"builtin": "pcl", "bytes": n}]
        spec.setdefault("read_for", 3.0)
        spec.setdefault("label", "print9100")
        self._act_tcp(flow, spec)

    def _act_ipp_print(self, flow, spec):
        n = int(_span(spec.get("bytes", [20000, 300000])))

        def go(name, ip):
            body = _ipp_print_job(ip, n, self.host.hostname)
            req = ("POST /ipp/print HTTP/1.1\r\nHost: %s:631\r\n"
                   "Content-Type: application/ipp\r\n"
                   "Content-Length: %d\r\nConnection: close\r\n\r\n" % (
                       name, len(body))).encode() + body
            self._connect(ip, 631, HTTPClient(self, "ipp %s" % name, req))
        self._target(spec, go)

    def _act_smb_negotiate(self, flow, spec):
        spec = dict(spec)
        spec.setdefault("port", 445)
        spec["send"] = [{"builtin": "smb2_negotiate"}]
        spec.setdefault("label", "smb")
        self._act_tcp(flow, spec)

    def _act_quic(self, flow, spec):
        """A QUIC v1 Initial-shaped datagram (browsers try QUIC first and
        fall back to TCP when nothing answers)."""
        def go(name, ip):
            dcid = os.urandom(8)
            hdr = bytes([0xC3]) + b"\x00\x00\x00\x01" + bytes([8]) + dcid + \
                b"\x00" + b"\x00" + struct.pack(">H", 0x4000 | 1180)
            self.stack.send_udp(ip, 443, hdr + os.urandom(1200 - len(hdr)),
                                src_port=random.randint(49152, 65535))
            self._count("quic", True)
        self._target(spec, go)

    # -- link-level ------------------------------------------------------
    def _act_reconnect(self, flow, spec):
        """Leave and rejoin the network (sleep/wake, roaming): a fresh
        four-way handshake on the air every time."""
        cycle = getattr(self.host, "cycle_link", None)
        if cycle:
            self.log("reconnecting (scheduled)")
            cycle(delay=_span(spec.get("off_for", [2, 10])))

    def _act_probe_pnl(self, flow, spec):
        probe = getattr(self.host.link, "probe_for", None)
        if probe:
            probe([self.fmt(s) for s in spec.get("ssids", [])])
            self._count("probe", True)


QTYPE_NUM = {"A": 1, "PTR": 12, "TXT": 16, "SRV": 33, "AAAA": 28,
             "ANY": 255}

WSD_PROBE = (
    '<?xml version="1.0" encoding="utf-8"?>'
    '<soap:Envelope xmlns:soap="http://www.w3.org/2003/05/soap-envelope" '
    'xmlns:wsa="http://schemas.xmlsoap.org/ws/2004/08/addressing" '
    'xmlns:wsd="http://schemas.xmlsoap.org/ws/2005/04/discovery" '
    'xmlns:wsdp="http://schemas.xmlsoap.org/ws/2006/02/devprof" '
    'xmlns:wprt="http://schemas.microsoft.com/windows/2006/08/wdp/print">'
    '<soap:Header><wsa:To>urn:schemas-xmlsoap-org:ws:2005:04:discovery'
    '</wsa:To><wsa:Action>http://schemas.xmlsoap.org/ws/2005/04/discovery/'
    'Probe</wsa:Action><wsa:MessageID>urn:uuid:%(mid)s</wsa:MessageID>'
    '</soap:Header><soap:Body><wsd:Probe><wsd:Types>%(types)s</wsd:Types>'
    '</wsd:Probe></soap:Body></soap:Envelope>')


def _ber_len(n):
    if n < 0x80:
        return bytes([n])
    b = n.to_bytes((n.bit_length() + 7) // 8, "big")
    return bytes([0x80 | len(b)]) + b


def _ber(tag, body):
    return bytes([tag]) + _ber_len(len(body)) + body


def _ber_oid(oid):
    parts = [int(x) for x in oid.split(".")]
    out = bytearray([40 * parts[0] + parts[1]])
    for p in parts[2:]:
        enc = [p & 0x7F]
        p >>= 7
        while p:
            enc.insert(0, 0x80 | (p & 0x7F))
            p >>= 7
        out += bytes(enc)
    return _ber(0x06, bytes(out))


def _snmp_get(community, oid):
    """SNMPv1 GetRequest for one OID."""
    vb = _ber(0x30, _ber_oid(oid) + b"\x05\x00")
    pdu = _ber(0xA0, _ber(0x02, os.urandom(2).lstrip(b"\x00") or b"\x01") +
               _ber(0x02, b"\x00") + _ber(0x02, b"\x00") + _ber(0x30, vb))
    return _ber(0x30, _ber(0x02, b"\x00") +
                _ber(0x04, community.encode()) + pdu)


def _mime_message(frm, to, subject, nbytes):
    import base64
    att = base64.encodebytes(os.urandom(nbytes))
    bnd = "----=_Part_%s" % os.urandom(6).hex()
    return ("From: %s\r\nTo: %s\r\nSubject: %s\r\nMIME-Version: 1.0\r\n"
            "Content-Type: multipart/mixed; boundary=\"%s\"\r\n\r\n"
            "--%s\r\nContent-Type: text/plain\r\n\r\nPlease find the "
            "attached scanned document.\r\n--%s\r\nContent-Type: "
            "application/pdf; name=\"scan_%s.pdf\"\r\n"
            "Content-Transfer-Encoding: base64\r\n\r\n" % (
                frm, to, subject, bnd, bnd, bnd, time.strftime(
                    "%Y%m%d%H%M%S"))).encode() + \
        att.replace(b"\n", b"\r\n") + ("\r\n--%s--\r\n" % bnd).encode()


def _pcl_job(engine, p):
    n = int(_span(p.get("bytes", 50000)))
    hdr = (b"\x1b%-12345X@PJL JOB NAME=\"" +
           ("%s doc" % engine.host.hostname).encode() +
           b"\"\r\n@PJL SET USERNAME=\"" + engine.host.hostname.encode() +
           b"\"\r\n@PJL ENTER LANGUAGE=PCL\r\n\x1bE")
    return hdr + os.urandom(n) + b"\x1bE\x1b%-12345X@PJL EOJ\r\n" + \
        b"\x1b%-12345X"


def _smb2_negotiate(engine, p):
    dialects = [0x0202, 0x0210, 0x0300, 0x0302, 0x0311]
    hdr = b"\xfeSMB" + struct.pack("<HHIHHIIQIIQ16s", 64, 0, 0, 0, 1, 0, 0,
                                   0, 0xFEFF, 0, 0, bytes(16))
    body = struct.pack("<HHHHI16sQ", 36, len(dialects), 1, 0, 0x7F,
                       os.urandom(16), 0)
    body += b"".join(struct.pack("<H", d) for d in dialects)
    msg = hdr + body
    return struct.pack(">I", len(msg)) + msg


def _ipp_print_job(ip, nbytes, user):
    def attr(tag, name, value):
        return bytes([tag]) + struct.pack(">H", len(name)) + name + \
            struct.pack(">H", len(value)) + value
    body = struct.pack(">BBHI", 2, 0, 0x0002, random.randint(1, 1 << 30))
    body += b"\x01"
    body += attr(0x47, b"attributes-charset", b"utf-8")
    body += attr(0x48, b"attributes-natural-language", b"en-us")
    body += attr(0x45, b"printer-uri",
                 ("ipp://%s/ipp/print" % ip).encode())
    body += attr(0x42, b"requesting-user-name", user.encode())
    body += attr(0x49, b"document-format", b"application/pdf")
    body += b"\x03"
    return body + b"%PDF-1.7\n" + os.urandom(nbytes)


BUILTIN_PAYLOADS = {
    "pcl": _pcl_job,
    "smb2_negotiate": _smb2_negotiate,
}


# ---------------------------------------------------------------------------
# Building an engine from CLI/profile input.
# ---------------------------------------------------------------------------

def load_flows(plan_names, extra_files=()):
    """Resolve plan names (and JSON files) to one flat list of flows.

    A JSON file is either a list of flows, or {"plans": {name: [flows]},
    "use": [names]}; its plans become available by name to the others."""
    from .traffic_plans import PLANS
    plans = dict(PLANS)
    use = []
    for path in extra_files:
        with open(path) as f:
            doc = json.load(f)
        if isinstance(doc, list):
            key = "file:%s" % path
            plans[key] = doc
            use.append(key)
        else:
            plans.update(doc.get("plans", {}))
            use += doc.get("use", [])
    flows = []
    seen = set()

    def add(name):
        if name in seen:
            return
        seen.add(name)
        if name not in plans:
            raise ValueError("unknown traffic plan %r (known: %s)" % (
                name, ", ".join(sorted(plans))))
        for item in plans[name]:
            if isinstance(item, str):            # include another plan
                add(item)
            else:
                if "kind" not in item:
                    raise ValueError("flow without 'kind' in plan %r" % name)
                flows.append(item)
    for n in list(plan_names) + use:
        add(n)
    return flows
