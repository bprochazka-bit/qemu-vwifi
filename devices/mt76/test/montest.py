#!/usr/bin/env python3
"""In the guest: count frames on a monitor iface for N s, then inject K probe requests.
usage: montest.py IFACE SECONDS COUNT"""
import socket, struct, sys, time, collections
ifc, secs, k = sys.argv[1], float(sys.argv[2]), int(sys.argv[3])
s = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(3)); s.bind((ifc, 0)); s.settimeout(0.2)
seen = collections.Counter(); end = time.time() + secs
while time.time() < end:
    try: p = s.recv(4096)
    except socket.timeout: continue
    rl = struct.unpack_from("<H", p, 2)[0]
    if len(p) <= rl:
        seen["short:%d/%d" % (len(p), rl)] += 1; continue
    fc = p[rl]
    seen[{0x80: "beacon", 0x50: "probe-resp", 0x40: "probe-req", 0xd4: "ack"}.get(fc, "type%02x" % fc)] += 1
print("heard", dict(seen))
rt = bytes([0, 0, 8, 0, 0, 0, 0, 0])
pr = bytes([0x40, 0, 0, 0]) + b"\xff" * 6 + bytes.fromhex("000c43761201") + b"\xff" * 6 + b"\0\0" + b"\0\x00" + bytes([1, 4, 2, 4, 11, 22])
for i in range(k): s.send(rt + pr)
print("injected", k)
