"""The servers that speed tests measure against: one backend, at the names
and addresses each of the known tests uses. Their pages are cf2's.

  speed.cloudflare.com   GET /__down?bytes=N, POST /__up
  *.nflxvideo.net        GET, POST /speedtest and /speedtest/range/A-B (fast.com)
  speedtest.*            /download?size=N, /upload, /hello, /latency.txt, and
                         the older /speedtest/random4000x4000.jpg, upload.php
  speed.googlefiber.net  the same

Bytes are sent as they are made and dropped as they come, so that the size
of a test costs no memory and the line alone sets its pace.
"""
import os
import re
import urllib.parse

CHUNK = 65536
MOST = 1 << 30
NOISE = memoryview(os.urandom(1 << 20) * 2)     # what compresses would be faster than the line
JPEG = {350: 245388, 500: 505544, 750: 1118012, 1000: 1986284, 1500: 4468241,
        2000: 7907740, 2500: 12407926, 3000: 17816816, 3500: 24262167, 4000: 31625365}
# (Pages, not servers.)
PAGES = {"speedtest.net", "speedtest.com", "speedtest.org"}
OPEN = ("Access-Control-Allow-Origin: *\r\nAccess-Control-Allow-Headers: *\r\n"
        "Access-Control-Allow-Methods: GET, POST, OPTIONS\r\nTiming-Allow-Origin: *\r\n"
        "Cache-Control: no-store, no-transform\r\nConnection: keep-alive\r\n")


def number(text, least=0):
    return min(int(text), MOST) if re.fullmatch(r"\d{1,12}", text or "") else least


def match(host, method, path):
    """What it asks for, or None if it is not for us: ("down", bytes),
    ("up", None) or ("say", text)."""
    host = (host or "").lower().split(":")[0].strip(".")
    p, _, q = path.partition("?")
    q = {k: v[0] for k, v in urllib.parse.parse_qs(q).items()}
    if host == "speed.cloudflare.com":
        if p == "/__down":
            return "down", number(q.get("bytes"))
        return ("up", None) if p == "/__up" else None
    if host.endswith(".nflxvideo.net"):
        m = re.fullmatch(r"/speedtest(?:/range/(\d{1,12})-(\d{1,12}))?/?", p)
        if not m:
            return None
        if method == "POST":
            return "up", None
        return "down", min(max(int(m[2]) - int(m[1]) + 1, 0), MOST) if m[1] else 26214400
    if host != "speed.googlefiber.net" and (not host.startswith("speedtest.") or host in PAGES):
        return None
    p = p.removeprefix("/speedtest")
    if p == "/download":
        return "down", number(q.get("size"), 25000000)
    if p in ("/upload", "/upload.php"):
        return "up", None
    if p == "/latency.txt":
        return "say", "test=test\n"
    if p in ("/hello", "/ping"):
        return "say", "hello 2.11 (2.11.0) 2026-03-18.2044.8b1f0e5\n"
    m = re.fullmatch(r"/random(\d{3,4})x\1\.jpg", p)
    return ("down", JPEG[int(m[1])]) if m and int(m[1]) in JPEG else None


def drain(s, need, rest):
    """Reads a request's body away. What came after it, or None if it ended early."""
    have = len(rest)
    if have >= need:
        return rest[need:]
    buf = memoryview(bytearray(CHUNK))
    while have < need:
        n = s.recv_into(buf[:min(CHUNK, need - have)])
        if not n:
            return None
        have += n
    return b""


def serve(s, what, method, headers, rest):
    """Answers on s. (status, bytes sent, bytes taken, what is left of the
    input or None to hang up)"""
    kind, arg = what
    need = number(headers.get("content-length"))
    if need and headers.get("expect", "").lower() == "100-continue":
        s.sendall(b"HTTP/1.1 100 Continue\r\n\r\n")
    left = drain(s, need, rest)
    if left is None:
        return "-", 0, need, None
    if headers.get("transfer-encoding"):         # (no test does that)
        s.sendall(b"HTTP/1.1 411 Length Required\r\nContent-Length: 0\r\nConnection: close\r\n\r\n")
        return "411", 0, 0, None
    if method == "OPTIONS":
        s.sendall(("HTTP/1.1 204 No Content\r\n%s\r\n" % OPEN).encode())
        return "204", 0, need, left
    if kind == "down":
        size, ctype = arg, "application/octet-stream"
        body = None
    else:
        body = (arg if kind == "say" else "size=%d" % need).encode()
        size, ctype = len(body), "text/plain"
    head = ("HTTP/1.1 200 OK\r\nContent-Type: %s\r\nContent-Length: %d\r\n%s\r\n" % (ctype, size, OPEN)).encode()
    if method == "HEAD":
        size, body = 0, b""
    if body is not None:
        s.sendall(head + body)
        return "200", size, need, left
    first = min(size, CHUNK)
    s.sendall(head + bytes(NOISE[:first]))
    sent = first
    while sent < size:
        n, at = min(CHUNK, size - sent), sent % (1 << 20)
        s.sendall(NOISE[at:at + n])
        sent += n
    return "200", size, need, left
