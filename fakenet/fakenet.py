#!/usr/bin/env python3
#
# fakenet - an offline "internet" for lab networks
#
# SPDX-License-Identifier: GPL-2.0-or-later
#
# Runs inside the `fakenet` network namespace that fakenet-ctl builds and
# plugs into a lab's WAN bridge as the "ISP".  Everything a lab's devices
# send upstream lands here and gets a believable answer, with no real
# internet involved:
#
#   DNS      any name resolves, to a stable address in a range that fits
#            the vendor (Apple in 17/8, Google in 142.250/15, ...), with
#            the exact answers connectivity checks expect.  In "real"
#            mode it forwards upstream instead, except --local-zone names.
#   TCP      one catch-all listener behind an nft redirect.  It sniffs the
#            first bytes: a TLS ClientHello is terminated with a leaf
#            certificate minted for the SNI and signed by fakenet's own CA
#            (trust ca.pem in a lab VM and HTTPS just works); HTTP gets
#            the right answer for NCSI / captive.apple.com / generate_204 /
#            Ubuntu checks, a plausible page otherwise; push channels
#            (APNs 5223, FCM 5228, XMPP) are held open and acknowledged;
#            SMTP (25/587 with STARTTLS, 465 implicit TLS) accepts mail.
#   UDP      NTP answers with the real time; SIP REGISTER gets 200 OK;
#            everything else (QUIC, RTP) is swallowed quietly.
#
# Every query and connection is logged one line each - the instructor's
# view of what the simulated network is doing.
#
import argparse
import datetime
import hashlib
import ipaddress
import json
import os
import random
import select
import socket
import socketserver
import ssl
import struct
import sys
import threading
import time
import urllib.parse

try:
    import fakeweb
except ImportError:                       # running without the site generator
    fakeweb = None
try:
    import fakespeed
except ImportError:                       # ... or the speed tests' servers
    fakespeed = None

SO_ORIGINAL_DST = 80
TCP_PORT = 10000
NTP_PORT = 10123
SIP_PORT = 10060
SINK_PORT = 10999

LOCK = threading.Lock()
LOGF = None


def log(msg):
    line = "%s %s" % (time.strftime("%Y-%m-%d %H:%M:%S"), msg)
    with LOCK:
        print(line, flush=True)
        if LOGF:
            LOGF.write(line + "\n")
            LOGF.flush()


# ---------------------------------------------------------------------------
# Name -> address
# ---------------------------------------------------------------------------

FIXED = {
    "dns.msftncsi.com": "131.107.255.255",
    "www.msftconnecttest.com": "13.107.4.52",
    "www.msftncsi.com": "13.107.4.52",
    "captive.apple.com": "17.253.119.201",
    "connectivitycheck.gstatic.com": "142.250.65.67",
    "connectivitycheck.android.com": "142.250.65.67",
    "clients3.google.com": "142.250.65.78",
    "connectivity-check.ubuntu.com": "185.125.190.48",
    "detectportal.firefox.com": "34.107.221.82",
    "nmcheck.gnome.org": "152.19.134.198",
}

# (keywords, prefix) - first match wins; the rest of the address is a
# stable hash of the name, so a name always gets the same address.
RANGES = [
    (("apple", "icloud", "mzstatic", "itunes", "cdn-apple"), "17."),
    (("microsoft", "msft", "office", "live.com", "windows", "azure",
      "sharepoint", "bing", "msocsp", "digicert", "msn."), "13.107."),
    (("google", "gstatic", "android", "youtube", "gvt1", "gvt2",
      "doubleclick"), "142.250."),
    (("ubuntu", "canonical", "snapcraft", "launchpad"), "185.125.190."),
    (("roku",), "52.21."),
    (("samsung",), "52.79."),
    (("akamai", "edgekey", "edgesuite"), "23.45."),
    (("docusign",), "64.207.219."),
    (("ringcentral",), "199.255.120."),
    (("polycom", "poly.com"), "65.53."),
    (("intuit",), "206.108."),
    (("hp.com", "hpeprint", "hpsmart"), "15.73."),
    (("netgear", "ngxcld"), "54.69."),
    (("no-ip", "dyndns", "ddns"), "158.247.7."),
]
GENERIC = ["34.", "35.", "44.", "52.", "54.", "104.", "151.101.", "162.",
           "185.", "199.", "204.", "208."]


def synth_ip(name):
    name = name.lower().rstrip(".")
    if name in FIXED:
        return FIXED[name]
    h = hashlib.sha256(name.encode()).digest()
    prefix = None
    for keys, pfx in RANGES:
        if any(k in name for k in keys):
            prefix = pfx
            break
    if prefix is None:
        prefix = GENERIC[h[0] % len(GENERIC)]
    octs = prefix.rstrip(".").split(".")
    while len(octs) < 4:
        octs.append(str(1 + h[len(octs) + 1] % 253))
    return ".".join(octs)


# ---------------------------------------------------------------------------
# DNS
# ---------------------------------------------------------------------------

def _read_name(buf, off):
    labels = []
    jumped = False
    end = off
    for _ in range(64):
        n = buf[off]
        if n == 0:
            off += 1
            break
        if n & 0xC0 == 0xC0:
            if not jumped:
                end = off + 2
            off = ((n & 0x3F) << 8) | buf[off + 1]
            jumped = True
            continue
        labels.append(buf[off + 1:off + 1 + n].decode("ascii", "replace"))
        off += 1 + n
    return ".".join(labels), (end if jumped else off)


def _enc_name(name):
    out = b""
    for l in name.rstrip(".").split("."):
        if l:
            out += bytes([len(l)]) + l.encode()
    return out + b"\x00"


class DNSLogic:
    def __init__(self, cfg):
        self.cfg = cfg
        self.mode = cfg.get("mode", "fake")
        self.local_zones = [z.lower().strip(".") for z in
                            cfg.get("local_zones", [])]
        self.records = {k.lower(): v for k, v in
                        cfg.get("records", {}).items()}
        self.upstream = cfg.get("upstream_dns", ["1.1.1.1", "8.8.8.8"])
        self.sink_ip = cfg.get("sink_ip", "198.51.100.10")

    def is_local(self, name):
        n = name.lower().rstrip(".")
        return any(n == z or n.endswith("." + z) for z in self.local_zones)

    def answer(self, q, client):
        if len(q) < 12:
            return None
        qid, flags, qd = struct.unpack_from(">HHH", q, 0)
        if qd < 1:
            return None
        name, off = _read_name(q, 12)
        qtype, qclass = struct.unpack_from(">HH", q, off)
        question = q[12:off + 4]
        lname = name.lower()
        if self.mode == "real" and not self.is_local(lname) \
                and lname not in self.records:
            resp = self._forward(q)
            if resp is not None:
                log("dns %s %s %s -> upstream" % (client, _qt(qtype), name))
                return resp
        answers = b""
        count = 0
        if qtype in (1, 255):
            ip = self.records.get(lname)
            if ip is None:
                ip = self.sink_ip if (self.mode == "real" and
                                      self.is_local(lname)) \
                    else synth_ip(lname)
            answers += b"\xc0\x0c" + struct.pack(">HHIH", 1, 1, 300, 4) + \
                socket.inet_aton(ip)
            count = 1
            log("dns %s A %s -> %s" % (client, name, ip))
        elif qtype == 33:                                       # SRV
            target = lname.split(".", 2)[-1] if lname.startswith("_") \
                else lname
            port = 5090 if "ringcentral" in lname else 5060
            rd = struct.pack(">HHH", 10, 10, port) + _enc_name(target)
            answers += b"\xc0\x0c" + struct.pack(">HHIH", 33, 1, 300,
                                                 len(rd)) + rd
            count = 1
            log("dns %s SRV %s -> %s:%d" % (client, name, target, port))
        elif qtype == 12:                                       # PTR
            host = "host-%s.static.fakeisp.net" % lname.split(".in-addr")[
                0].replace(".", "-")
            rd = _enc_name(host)
            answers += b"\xc0\x0c" + struct.pack(">HHIH", 12, 1, 300,
                                                 len(rd)) + rd
            count = 1
        else:
            log("dns %s %s %s -> nodata" % (client, _qt(qtype), name))
        hdr = struct.pack(">HHHHHH", qid, 0x8180 | (flags & 0x0100), 1,
                          count, 0, 0)
        return hdr + question + answers

    def _forward(self, q):
        for up in self.upstream:
            try:
                s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                s.settimeout(2.0)
                s.sendto(q, (up, 53))
                data, _ = s.recvfrom(4096)
                s.close()
                return data
            except OSError:
                continue
        return None


def _qt(t):
    return {1: "A", 28: "AAAA", 33: "SRV", 12: "PTR", 65: "HTTPS",
            5: "CNAME", 16: "TXT", 15: "MX"}.get(t, str(t))


class DNSUDP(socketserver.BaseRequestHandler):
    def handle(self):
        data, sock = self.request
        resp = self.server.logic.answer(data, self.client_address[0])
        if resp:
            sock.sendto(resp, self.client_address)


class DNSTCP(socketserver.BaseRequestHandler):
    def handle(self):
        s = self.request
        s.settimeout(5)
        try:
            ln = struct.unpack(">H", _recvn(s, 2))[0]
            resp = self.server.logic.answer(_recvn(s, ln),
                                            self.client_address[0])
            if resp:
                s.sendall(struct.pack(">H", len(resp)) + resp)
        except (OSError, struct.error):
            pass


def _recvn(s, n):
    b = b""
    while len(b) < n:
        c = s.recv(n - len(b))
        if not c:
            raise OSError("eof")
        b += c
    return b


# ---------------------------------------------------------------------------
# Certificates
# ---------------------------------------------------------------------------

class CertAuthority:
    """A local CA that mints a leaf per SNI on demand (cached)."""

    def __init__(self, state_dir):
        from cryptography import x509
        from cryptography.hazmat.primitives import hashes, serialization
        from cryptography.hazmat.primitives.asymmetric import ec
        from cryptography.x509.oid import NameOID
        self.x509, self.hashes, self.ser = x509, hashes, serialization
        self.ec, self.NameOID = ec, NameOID
        self.dir = state_dir
        os.makedirs(os.path.join(state_dir, "leaf"), exist_ok=True)
        self.ca_cert_path = os.path.join(state_dir, "ca.pem")
        self.ca_key_path = os.path.join(state_dir, "ca.key")
        if not os.path.exists(self.ca_cert_path):
            self._make_ca()
        with open(self.ca_key_path, "rb") as f:
            self.ca_key = serialization.load_pem_private_key(f.read(), None)
        with open(self.ca_cert_path, "rb") as f:
            self.ca_cert = x509.load_pem_x509_certificate(f.read())
        self._ensure_ca_ski()
        self.leaf_key = ec.generate_private_key(ec.SECP256R1())
        self.key_pem_path = os.path.join(state_dir, "leaf", "key.pem")
        with open(self.key_pem_path, "wb") as f:
            f.write(self.leaf_key.private_bytes(
                serialization.Encoding.PEM,
                serialization.PrivateFormat.PKCS8,
                serialization.NoEncryption()))
        os.chmod(self.key_pem_path, 0o600)
        self.ctx_cache = {}
        self.lock = threading.Lock()
        # One shared front context: its SNI callback swaps in the leaf
        # context for the requested name and records the name on the
        # socket itself (no per-connection state on a shared object).
        self.front = self.context_for("localhost")
        ca = self

        def _sni(sslsock, name, _ctx):
            sslsock._fakenet_sni = name
            if name:
                sslsock.context = ca.context_for(name)
        self.front.sni_callback = _sni

    def _ensure_ca_ski(self):
        """Strict verifiers (OpenSSL's X509_STRICT, the default for Python
        3.13's ssl) reject a CA without a Subject Key Identifier. CAs made
        by older fakenet lack it: re-issue the same CA (same key, name and
        validity) with one, so clients that already trust it still do."""
        x509 = self.x509
        try:
            self.ca_cert.extensions.get_extension_for_class(
                x509.SubjectKeyIdentifier)
            return
        except x509.ExtensionNotFound:
            pass
        old = self.ca_cert
        b = (x509.CertificateBuilder().subject_name(old.subject)
             .issuer_name(old.subject).public_key(self.ca_key.public_key())
             .serial_number(old.serial_number)
             .not_valid_before(old.not_valid_before_utc)
             .not_valid_after(old.not_valid_after_utc))
        for ext in old.extensions:
            b = b.add_extension(ext.value, critical=ext.critical)
        b = b.add_extension(x509.SubjectKeyIdentifier.from_public_key(
            self.ca_key.public_key()), critical=False)
        self.ca_cert = b.sign(self.ca_key, self.hashes.SHA384())
        os.replace(self.ca_cert_path, self.ca_cert_path + ".pre-ski")
        with open(self.ca_cert_path, "wb") as f:
            f.write(self.ca_cert.public_bytes(self.ser.Encoding.PEM))
        log("CA re-issued with a Subject Key Identifier (same key); "
                 "old copy kept as ca.pem.pre-ski")

    def _make_ca(self):
        x509, NameOID = self.x509, self.NameOID
        key = self.ec.generate_private_key(self.ec.SECP384R1())
        name = x509.Name([
            x509.NameAttribute(NameOID.COUNTRY_NAME, "US"),
            x509.NameAttribute(NameOID.ORGANIZATION_NAME, "DigiTrust Global"),
            x509.NameAttribute(NameOID.COMMON_NAME,
                               "DigiTrust Global Root G3")])
        now = datetime.datetime.now(datetime.timezone.utc)
        cert = (x509.CertificateBuilder().subject_name(name)
                .issuer_name(name).public_key(key.public_key())
                .serial_number(x509.random_serial_number())
                .not_valid_before(now - datetime.timedelta(days=400))
                .not_valid_after(now + datetime.timedelta(days=3650))
                .add_extension(x509.BasicConstraints(ca=True, path_length=None),
                               critical=True)
                .add_extension(x509.KeyUsage(
                    digital_signature=True, key_cert_sign=True,
                    crl_sign=True, content_commitment=False,
                    key_encipherment=False, data_encipherment=False,
                    key_agreement=False, encipher_only=False,
                    decipher_only=False), critical=True)
                .add_extension(x509.SubjectKeyIdentifier.from_public_key(
                    key.public_key()), critical=False)
                .sign(key, self.hashes.SHA384()))
        with open(self.ca_key_path, "wb") as f:
            f.write(key.private_bytes(self.ser.Encoding.PEM,
                                      self.ser.PrivateFormat.PKCS8,
                                      self.ser.NoEncryption()))
        os.chmod(self.ca_key_path, 0o600)
        with open(self.ca_cert_path, "wb") as f:
            f.write(cert.public_bytes(self.ser.Encoding.PEM))

    def context_for(self, sni):
        sni = (sni or "localhost").lower()
        with self.lock:
            ctx = self.ctx_cache.get(sni)
            if ctx:
                return ctx
            x509, NameOID = self.x509, self.NameOID
            now = datetime.datetime.now(datetime.timezone.utc)
            sans = [x509.DNSName(sni)]
            parts = sni.split(".")
            if len(parts) > 2:
                sans.append(x509.DNSName("*." + ".".join(parts[1:])))
            cert = (x509.CertificateBuilder()
                    .subject_name(x509.Name([x509.NameAttribute(
                        NameOID.COMMON_NAME, sni)]))
                    .issuer_name(self.ca_cert.subject)
                    .public_key(self.leaf_key.public_key())
                    .serial_number(x509.random_serial_number())
                    .not_valid_before(now - datetime.timedelta(days=30))
                    .not_valid_after(now + datetime.timedelta(days=90))
                    .add_extension(x509.SubjectAlternativeName(sans),
                                   critical=False)
                    .add_extension(x509.ExtendedKeyUsage(
                        [x509.oid.ExtendedKeyUsageOID.SERVER_AUTH]),
                        critical=False)
                    .add_extension(
                        x509.AuthorityKeyIdentifier.from_issuer_public_key(
                            self.ca_key.public_key()), critical=False)
                    .add_extension(x509.SubjectKeyIdentifier.from_public_key(
                        self.leaf_key.public_key()), critical=False)
                    .sign(self.ca_key, self.hashes.SHA256()))
            safe = hashlib.sha1(sni.encode()).hexdigest()
            path = os.path.join(self.dir, "leaf", safe + ".pem")
            with open(path, "wb") as f:
                f.write(cert.public_bytes(self.ser.Encoding.PEM))
                f.write(self.ca_cert.public_bytes(self.ser.Encoding.PEM))
            ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
            ctx.load_cert_chain(path, self.key_pem_path)
            ctx.set_alpn_protocols(["http/1.1", "apns-security-v3"])
            self.ctx_cache[sni] = ctx
            return ctx


# ---------------------------------------------------------------------------
# Web upstream: a site fleet (cf2 / backlot) for the hostnames it serves
# ---------------------------------------------------------------------------

# Connectivity checks are always answered here, even on hosts the fleet has
# (www.google.com/gen_204 ...): a wrong answer makes devices think they're
# behind a captive portal.
PROBE_PATHS = ("/generate_204", "/gen_204", "/connecttest.txt", "/ncsi.txt",
               "/hotspot-detect.html", "/success.txt", "/canonical.html",
               "/check_network_status.txt", "/redirect")
HOP_HEADERS = ("connection", "keep-alive", "proxy-connection", "te", "trailer",
               "transfer-encoding", "upgrade", "content-length", "host")


class WebUpstream:
    """Pass HTTP(S) for the fleet's hostnames to the fleet web service.

    fakenet still terminates TLS (with its CA, which the lab trusts) and
    answers DNS; the fleet just serves the pages. Its registry (sites.yaml)
    says which hostnames it has; www./bare variants map onto each other.
    Config: "web_upstream": {"address": "127.0.0.1:8000",
                             "registry": "/etc/backlot/sites.yaml"}
    """

    def __init__(self, cfg):
        host, _, port = cfg.get("address", "127.0.0.1:8000").rpartition(":")
        self.addr = (host or "127.0.0.1", int(port or 8000))
        self.registry = cfg.get("registry", "/etc/backlot/sites.yaml")
        self.hosts = set()
        self._mtime = None
        self._checked = 0
        self._lock = threading.Lock()
        self._reload()

    def _reload(self):
        try:
            mtime = os.path.getmtime(self.registry)
        except OSError:
            return
        if mtime == self._mtime:
            return
        try:
            import yaml
            with open(self.registry) as f:
                doc = yaml.safe_load(f) or {}
        except Exception as e:                           # noqa: BLE001
            log("web upstream: registry %s unreadable: %s" % (self.registry, e))
            return
        hosts = set()
        for site in doc.get("sites") or []:
            if site.get("enabled", True) is False:
                continue
            for h in (site.get("hostnames") or []) + \
                    (site.get("redirect_hostnames") or []):
                hosts.add(str(h).lower().strip("."))
        self.hosts, self._mtime = hosts, mtime
        log("web upstream: %d hostnames from %s -> %s:%d" % (
            len(hosts), self.registry, self.addr[0], self.addr[1]))

    def target(self, host, path):
        """The fleet hostname for this request, or None to answer here."""
        now = time.time()
        if now - self._checked > 30:
            with self._lock:
                self._checked = now
                self._reload()
        h = (host or "").lower().split(":")[0].strip(".")
        if not h or path.split("?", 1)[0] in PROBE_PATHS:
            return None
        if h in self.hosts:
            return h
        if h.startswith("www.") and h[4:] in self.hosts:
            return h[4:]
        if "www." + h in self.hosts:
            return "www." + h
        return None

    def forward(self, target, method, path, headers, body, client, scheme):
        """Returns (status, response bytes) or None if the fleet is down."""
        import http.client
        out = {k: v for k, v in headers.items() if k not in HOP_HEADERS}
        out.update({"host": target, "x-forwarded-proto": scheme,
                    "x-forwarded-host": target, "x-forwarded-for": client,
                    "x-forwarded-port": "443" if scheme == "https" else "80"})
        try:
            c = http.client.HTTPConnection(*self.addr, timeout=60)
            c.putrequest(method, path, skip_host=True, skip_accept_encoding=True)
            for k, v in out.items():
                c.putheader(k, v)
            c.putheader("Content-Length", str(len(body)))
            c.endheaders(body or None)
            r = c.getresponse()
            data = r.read()
            c.close()
        except (OSError, http.client.HTTPException) as e:
            log("web upstream %s%s: %s" % (target, path[:60], e))
            return None
        lines = ["HTTP/1.1 %d %s" % (r.status, r.reason)]
        for k, v in r.getheaders():
            if k.lower() not in HOP_HEADERS:
                lines.append("%s: %s" % (k, v))
        lines += ["Content-Length: %d" % len(data), "Connection: keep-alive"]
        head = ("\r\n".join(lines) + "\r\n\r\n").encode("latin1", "replace")
        return str(r.status), head + (b"" if method == "HEAD" else data)


# ---------------------------------------------------------------------------
# Mirror: real copies of outside files pages need (fonts, scripts, images)
# ---------------------------------------------------------------------------

class Mirror:
    """Serve files collected by fakenet-mirror at their real addresses.

    Config: "mirror": "/var/lib/fakenet/mirror" (index.json + files/). The
    index is re-read when it changes.
    """

    def __init__(self, root):
        self.root = root
        self.index = {}
        self._mtime = None
        self._checked = 0
        self._lock = threading.Lock()
        self._reload()

    def _reload(self):
        p = os.path.join(self.root, "index.json")
        try:
            mtime = os.path.getmtime(p)
            if mtime == self._mtime:
                return
            with open(p) as f:
                self.index = json.load(f)
        except (OSError, ValueError) as e:
            log("mirror: %s" % e)
            return
        self._mtime = mtime
        log("mirror: %d addresses from %s" % (len(self.index), self.root))

    def respond(self, host, path, method):
        """(status, response bytes), or None if we have no copy."""
        now = time.time()
        if now - self._checked > 30:
            with self._lock:
                self._checked = now
                self._reload()
        host = (host or "").lower().split(":")[0].strip(".")
        ent = self.index.get(host + urllib.parse.unquote(path))
        if not ent or method not in ("GET", "HEAD", "OPTIONS"):
            return None
        try:
            with open(os.path.join(self.root, "files",
                                   os.path.basename(ent["file"])), "rb") as f:
                body = f.read()
        except OSError as e:
            log("mirror %s%s: %s" % (host, path[:60], e))
            return None
        return reply("200 OK", ent["type"], body, method)


def reply(status, ctype, body, method):
    # Fonts and module scripts are fetched cross-origin: allow any site.
    head = ("HTTP/1.1 %s\r\nDate: %s\r\nContent-Type: %s\r\n"
            "Content-Length: %d\r\nAccess-Control-Allow-Origin: *\r\n"
            "Cross-Origin-Resource-Policy: cross-origin\r\n"
            "Cache-Control: public, max-age=86400\r\n"
            "Connection: keep-alive\r\n\r\n" % (
                status, time.strftime("%a, %d %b %Y %H:%M:%S GMT",
                                      time.gmtime()), ctype, len(body)))
    return status.split()[0], head.encode("latin1", "replace") + (
        b"" if method == "HEAD" else body)


# What a browser gets for a missing file of each kind. A web page in place
# of a stylesheet or script is an error at best.
MISSING = {"style": ("200 OK", "text/css; charset=utf-8", b""),
           "script": ("200 OK", "application/javascript; charset=utf-8", b""),
           "font": ("404 Not Found", "text/plain", b"")}


def missing(host, path, method, headers, resp):
    """Replace a web page sent for a style, script or font request."""
    dest = headers.get("sec-fetch-dest", "")
    kind = MISSING.get(dest)
    # fakeweb's made-up fonts are for its own sites only.
    other = dest == "font" and headers.get("sec-fetch-site") == "cross-site"
    if not kind or not (other or b"\r\nContent-Type: text/html" in
                        resp.split(b"\r\n\r\n", 1)[0]):
        return None
    log("mirror: MISSING %s %s%s" % (dest, host, path[:200]))
    return reply(kind[0], kind[1], kind[2], method)


# ---------------------------------------------------------------------------
# TCP catch-all
# ---------------------------------------------------------------------------

SMTP_PORTS = (25, 587, 2525)
PUSH_PORTS = (5222, 5223, 5228, 5229, 5230)
HTTP_METHODS = (b"GET ", b"POST", b"HEAD", b"PUT ", b"DELE", b"OPTI",
                b"PATC", b"CONN")


def waiting(s, secs):
    """Is there more to read, within secs? TLS may have it already."""
    return bool(getattr(s, "pending", int)() or
                select.select([s], [], [], secs)[0])


def original_dst(sock):
    try:
        raw = sock.getsockopt(socket.SOL_IP, SO_ORIGINAL_DST, 16)
        port = struct.unpack_from(">H", raw, 2)[0]
        ip = socket.inet_ntoa(raw[4:8])
        return ip, port
    except OSError:
        return sock.getsockname()


def http_response(host, path, method, headers):
    host = (host or "").lower().split(":")[0]
    p = path.split("?", 1)[0]
    ct = "text/html"
    status = "200 OK"
    body = None
    extra = ""
    if p == "/connecttest.txt":
        body, ct = b"Microsoft Connect Test", "text/plain"
    elif p == "/ncsi.txt":
        body, ct = b"Microsoft NCSI", "text/plain"
    elif p == "/hotspot-detect.html" or host == "captive.apple.com":
        body = (b"<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success"
                b"</BODY></HTML>")
    elif p in ("/generate_204", "/gen_204") or \
            host == "connectivity-check.ubuntu.com":
        status, body = "204 No Content", b""
    elif p == "/check_network_status.txt":
        body, ct = b"NetworkManager is online\n", "text/plain"
    elif p == "/success.txt":
        body, ct = b"success\n", "text/plain"
    elif p == "/canonical.html" and host == "detectportal.firefox.com":
        # Firefox's captive-portal probe compares this body exactly.
        body = (b'<meta http-equiv="refresh" content="0;url=https://'
                b'support.mozilla.org/kb/captive-portal"/>')
    elif "ocsp" in host or headers.get("content-type", "").startswith(
            "application/ocsp"):
        body, ct = os.urandom(random.randint(300, 1500)), \
            "application/ocsp-response"
    elif p.endswith(".crl"):
        body, ct = os.urandom(random.randint(500, 4000)), \
            "application/pkix-crl"
    elif p.endswith((".json", ".cfg", ".xml")) or "/api" in p or \
            method == "POST":
        if p.endswith(".xml") or p.endswith(".cfg"):
            ct = "application/xml"
            body = b"<?xml version=\"1.0\"?><response status=\"ok\"/>"
        else:
            ct = "application/json"
            body = json.dumps({"status": "ok", "ts": int(time.time())}
                              ).encode()
    elif p.endswith("InRelease") or p.endswith("Release"):
        body, ct = b"Origin: Ubuntu\nLabel: Ubuntu\nSuite: noble-updates\n", \
            "text/plain"
        extra = "Last-Modified: %s\r\n" % time.strftime(
            "%a, %d %b %Y %H:%M:%S GMT", time.gmtime(time.time() - 7200))
    else:
        site = None
        if fakeweb:
            try:
                site = fakeweb.respond(host, path, method, headers)
            except Exception as e:                       # noqa: BLE001
                log("fakeweb %s%s: %s" % (host, path[:60], e))
        if site:
            status, ct, body, extra = site
        else:
            title = host or "Welcome"
            body = ("<!doctype html><html><head><title>%s</title></head>"
                    "<body><h1>%s</h1></body></html>" % (title, title)
                    ).encode()
    server = "Microsoft-IIS/10.0" if "microsoft" in host or "msft" in host \
        else ("AkamaiGHost" if "apple" in host else
              ("gws" if "google" in host else "nginx"))
    hdr = ("HTTP/1.1 %s\r\nServer: %s\r\nDate: %s\r\nContent-Type: %s\r\n"
           "Content-Length: %d\r\n%sConnection: keep-alive\r\n"
           "%s\r\n" % (
               status, server, time.strftime("%a, %d %b %Y %H:%M:%S GMT",
                                              time.gmtime()), ct, len(body),
               extra, "" if "Cache-Control" in extra else
               "Cache-Control: no-cache\r\n"))
    return status.split()[0], (hdr.encode() + (b"" if method == "HEAD"
                                                else body))


class CatchAll(socketserver.BaseRequestHandler):
    def handle(self):
        s = self.request
        self.client = self.client_address[0]
        self.dst_ip, self.dst_port = original_dst(s)
        self.tag = "%s->%s:%d" % (self.client, self.dst_ip, self.dst_port)
        s.settimeout(None)
        try:
            if self.dst_port in SMTP_PORTS:
                return self.smtp(s, tls=False)
            if self.dst_port == 465:
                tls = self.wrap(s, None)
                if tls:
                    self.smtp(tls, tls=True)
                return
            if self.dst_port in (21, 110, 143):
                return self.banner(s)
            r, _, _ = select.select([s], [], [], 8)
            if not r:
                log("tcp %s silent client, holding" % self.tag)
                return self.hold(s, 120)
            first = s.recv(8, socket.MSG_PEEK)
            if not first:
                return
            if first[0] == 0x16:
                tls = self.wrap(s, first)
                if tls:
                    self.after_tls(tls)
            elif first[:4] in HTTP_METHODS:
                self.http(s, scheme="http")
            else:
                log("tcp %s raw (%d bytes)" % (self.tag, len(first)))
                self.chatter(s, idle=60)
        except (OSError, ssl.SSLError) as e:
            log("tcp %s error %s" % (self.tag, e.__class__.__name__))
        finally:
            try:
                s.close()
            except OSError:
                pass

    def wrap(self, s, first):
        try:
            tls = self.server.ca.front.wrap_socket(s, server_side=True)
        except (ssl.SSLError, OSError) as e:
            log("tls %s handshake failed: %s" % (
                self.tag, getattr(e, "reason", e)))
            return None
        self.sni = getattr(tls, "_fakenet_sni", None)
        log("tls %s sni=%s alpn=%s %s" % (self.tag, self.sni,
                                          tls.selected_alpn_protocol(),
                                          tls.version()))
        return tls

    def after_tls(self, tls):
        r, _, _ = select.select([tls], [], [], 10) if not tls.pending() \
            else ([tls], [], [])
        if not r:
            return self.hold(tls, 1800)
        data = tls.recv(65536)
        if not data:
            return
        if data[:4] in HTTP_METHODS:
            return self.http(tls, scheme="https", initial=data)
        log("push %s sni=%s session open (%d bytes)" % (
            self.tag, getattr(self, "sni", None), len(data)))
        tls.sendall(os.urandom(random.randint(8, 64)))
        self.chatter(tls, idle=3600, initial_done=True)

    def http(self, s, scheme, initial=b""):
        buf = bytearray(initial)
        s.settimeout(30)
        while True:
            while b"\r\n\r\n" not in buf:
                chunk = s.recv(65536)
                if not chunk:
                    return
                buf += chunk
            head, _, rest = bytes(buf).partition(b"\r\n\r\n")
            lines = head.decode("latin1").split("\r\n")
            parts = lines[0].split(" ")
            method = parts[0]
            path = parts[1] if len(parts) > 1 else "/"
            headers = {}
            for ln in lines[1:]:
                if ":" in ln:
                    k, v = ln.split(":", 1)
                    headers[k.strip().lower()] = v.strip()
            host = headers.get("host") or getattr(self, "sni", None) or \
                self.dst_ip
            test = fakespeed and fakespeed.match(host, method, path)
            if test:
                try:
                    code, down, up, rest = fakespeed.serve(s, test, method,
                                                           headers, rest)
                except OSError:                # its time was up: they all do
                    log("%s %s %s %s [speed]%s cut off" % (
                        scheme, self.tag, method, host, path[:80]))
                    return
                log("%s %s %s %s [speed]%s %s (%d up, %d down)" % (
                    scheme, self.tag, method, host, path[:80], code, up, down))
                if rest is None or \
                        headers.get("connection", "").lower() == "close":
                    return
                buf = bytearray(rest)
                if not buf and not waiting(s, 15):
                    return
                continue
            headers["x-client-port"] = str(self.client_address[1])
            need = int(headers.get("content-length", "0") or 0)
            while len(rest) < need:
                chunk = s.recv(65536)
                if not chunk:
                    break
                rest += chunk
            buf = bytearray(rest[need:])
            up = getattr(self.server, "web", None)
            target = up.target(host, path) if up else None
            fwd = up.forward(target, method, path, headers, bytes(rest[:need]),
                             self.client, scheme) if target else None
            mir = getattr(self.server, "mirror", None)
            copy = mir.respond(host, path, method) if mir and not fwd else None
            if fwd:
                code, resp = fwd
                host = "%s [fleet]" % host
            elif copy:
                code, resp = copy
                host = "%s [mirror]" % host
            else:
                code, resp = http_response(host, path, method, headers)
                code, resp = missing(host, path, method, headers, resp) or \
                    (code, resp)
            s.sendall(resp)
            log("%s %s %s %s%s %s (%d up) ua=%s" % (
                scheme, self.tag, method, host, path[:80], code, need,
                headers.get("user-agent", "-")[:60]))
            if headers.get("connection", "").lower() == "close":
                return
            if not buf and not waiting(s, 15):
                return

    def chatter(self, s, idle=60, initial_done=False):
        """Hold a session, answering each burst with a few bytes."""
        s.settimeout(idle)
        total = 0
        try:
            while True:
                data = s.recv(65536)
                if not data:
                    break
                total += len(data)
                s.sendall(os.urandom(random.randint(4, 48)))
        except (socket.timeout, OSError, ssl.SSLError):
            pass
        log("tcp %s session closed (%d bytes in)" % (self.tag, total))

    def hold(self, s, secs):
        s.settimeout(secs)
        try:
            while s.recv(65536):
                pass
        except (socket.timeout, OSError, ssl.SSLError):
            pass

    def banner(self, s):
        b = {21: b"220 (vsFTPd 3.0.5)\r\n", 110: b"+OK Dovecot ready.\r\n",
             143: b"* OK [CAPABILITY IMAP4rev1] Dovecot ready.\r\n"}
        s.sendall(b[self.dst_port])
        self.chatter(s, idle=30)

    def smtp(self, s, tls):
        f = s
        name = "mx.fakeisp.net"
        f.sendall(("220 %s ESMTP ready\r\n" % name).encode())
        f.settimeout(60)
        buf = b""
        in_data = False
        user = None
        size = 0
        while True:
            chunk = f.recv(65536)
            if not chunk:
                break
            buf += chunk
            while b"\r\n" in buf:
                if in_data:
                    end = buf.find(b"\r\n.\r\n")
                    if end < 0:
                        size += len(buf)
                        buf = b""
                        break
                    size += end
                    buf = buf[end + 5:]
                    in_data = False
                    f.sendall(b"250 2.0.0 OK queued\r\n")
                    log("smtp %s message accepted (%d bytes) auth=%s%s" % (
                        self.tag, size, user, " tls" if tls else
                        " CLEARTEXT"))
                    continue
                line, buf = buf.split(b"\r\n", 1)
                cmd = line[:10].upper()
                if cmd.startswith(b"EHLO") or cmd.startswith(b"HELO"):
                    caps = [name, "PIPELINING", "SIZE 35882577",
                            "AUTH LOGIN PLAIN", "8BITMIME"]
                    if not tls:
                        caps.insert(1, "STARTTLS")
                    f.sendall(("".join("250-%s\r\n" % c for c in caps[:-1])
                               + "250 %s\r\n" % caps[-1]).encode())
                elif cmd.startswith(b"STARTTLS") and not tls:
                    f.sendall(b"220 2.0.0 Ready to start TLS\r\n")
                    w = self.wrap(f, None)
                    if not w:
                        return
                    return self._smtp_after(w)
                elif cmd.startswith(b"AUTH"):
                    user = _auth_user(line)
                    log("smtp %s AUTH %s%s" % (self.tag, user,
                                               "" if tls else " CLEARTEXT"))
                    f.sendall(b"235 2.7.0 Authentication successful\r\n")
                elif cmd.startswith(b"DATA"):
                    in_data = True
                    size = 0
                    f.sendall(b"354 Start mail input\r\n")
                elif cmd.startswith(b"QUIT"):
                    f.sendall(b"221 2.0.0 Bye\r\n")
                    return
                else:
                    f.sendall(b"250 2.1.0 OK\r\n")

    def _smtp_after(self, w):
        # Continue the SMTP dialogue inside TLS (no new banner).
        orig = w.sendall

        class _Once:
            first = True
        def sendall(data, _o=orig):
            if _Once.first and data.startswith(b"220 "):
                _Once.first = False
                return
            _o(data)
        w.sendall = sendall
        self.smtp(w, tls=True)


def _auth_user(line):
    import base64
    try:
        parts = line.split()
        if len(parts) >= 3 and parts[1].upper() == b"PLAIN":
            dec = base64.b64decode(parts[2]).split(b"\0")
            return dec[1].decode("latin1")
    except Exception:                                   # noqa: BLE001
        pass
    return "?"


# ---------------------------------------------------------------------------
# UDP
# ---------------------------------------------------------------------------

class NTPHandler(socketserver.BaseRequestHandler):
    def handle(self):
        data, sock = self.request
        if len(data) < 48:
            return
        now = time.time() + 2208988800
        sec, frac = int(now), int((now % 1) * (1 << 32))
        resp = bytearray(48)
        resp[0] = 0x24                    # LI 0, v4, server
        resp[1] = 2                       # stratum
        resp[2] = data[2]
        resp[3] = 0xE9
        resp[12:16] = b"GPS\x00"
        struct.pack_into(">II", resp, 16, sec - 30, 0)    # reference
        resp[24:32] = data[40:48]                          # originate
        struct.pack_into(">IIII", resp, 32, sec, frac, sec, frac)
        sock.sendto(bytes(resp), self.client_address)
        log("ntp %s" % self.client_address[0])


class SIPHandler(socketserver.BaseRequestHandler):
    def handle(self):
        data, sock = self.request
        text = data.decode("utf-8", "replace")
        first = text.split("\r\n", 1)[0]
        method = first.split(" ", 1)[0]
        if method.startswith("SIP/"):
            return
        hdrs = {}
        for ln in text.split("\r\n")[1:]:
            if ":" in ln:
                k, v = ln.split(":", 1)
                hdrs.setdefault(k.strip().lower(), v.strip())
        resp = "\r\n".join([
            "SIP/2.0 200 OK",
            "Via: %s;received=%s" % (hdrs.get("via", ""),
                                     self.client_address[0]),
            "From: %s" % hdrs.get("from", ""),
            "To: %s;tag=%s" % (hdrs.get("to", ""), os.urandom(4).hex()),
            "Call-ID: %s" % hdrs.get("call-id", ""),
            "CSeq: %s" % hdrs.get("cseq", ""),
            "Contact: %s;expires=%s" % (hdrs.get("contact", ""),
                                        hdrs.get("expires", "600")),
            "Server: RingCentral SBC", "Content-Length: 0", "", ""])
        sock.sendto(resp.encode(), self.client_address)
        log("sip %s %s %s" % (self.client_address[0], method,
                              hdrs.get("from", "")[:60]))


class SinkHandler(socketserver.BaseRequestHandler):
    seen = {}

    def handle(self):
        key = self.client_address[0]
        n = SinkHandler.seen.get(key, 0) + 1
        SinkHandler.seen[key] = n
        if n % 500 == 1:
            log("udp %s swallowed (%d datagrams so far)" % (key, n))


class TServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    daemon_threads = True
    allow_reuse_address = True
    request_queue_size = 128


class UServer(socketserver.ThreadingMixIn, socketserver.UDPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    ap = argparse.ArgumentParser(description="offline internet for labs")
    ap.add_argument("--config", default="/etc/fakenet/fakenet.json")
    ap.add_argument("--state-dir", default="/var/lib/fakenet")
    ap.add_argument("--log", default="/var/log/fakenet/fakenet.log")
    args = ap.parse_args()
    cfg = {}
    if os.path.exists(args.config):
        with open(args.config) as f:
            cfg = json.load(f)
    global LOGF
    os.makedirs(os.path.dirname(args.log), exist_ok=True)
    LOGF = open(args.log, "a")
    listen = cfg.get("listen_ip", "203.0.113.1")
    logic = DNSLogic(cfg)
    ca = CertAuthority(args.state_dir)
    servers = []

    d = UServer(("0.0.0.0", 53), DNSUDP)
    d.logic = logic
    servers.append(d)
    dt = TServer(("0.0.0.0", 53), DNSTCP)
    dt.logic = logic
    servers.append(dt)
    t = TServer(("0.0.0.0", TCP_PORT), CatchAll)
    t.ca = ca
    t.web = WebUpstream(cfg["web_upstream"]) if cfg.get("web_upstream") else None
    t.mirror = Mirror(cfg["mirror"]) if cfg.get("mirror") else None
    servers.append(t)
    servers.append(UServer(("0.0.0.0", NTP_PORT), NTPHandler))
    servers.append(UServer(("0.0.0.0", SIP_PORT), SIPHandler))
    servers.append(UServer(("0.0.0.0", SINK_PORT), SinkHandler))
    for s in servers:
        threading.Thread(target=s.serve_forever, daemon=True).start()
    log("fakenet up: mode=%s listen=%s local_zones=%s ca=%s" % (
        logic.mode, listen, ",".join(logic.local_zones), ca.ca_cert_path))
    try:
        while True:
            time.sleep(3600)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    sys.exit(main())
