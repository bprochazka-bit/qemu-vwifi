#!/usr/bin/env python3
"""Print the vwifi-mt76 counters over QMP.  usage: stats.py [SOCK] [DEVICE-ID]"""
import json, socket, sys
sock = sys.argv[1] if len(sys.argv) > 1 else "/tmp/mt7612u/qmp.sock"
dev = sys.argv[2] if len(sys.argv) > 2 else "wifi0"
s = socket.socket(socket.AF_UNIX); s.connect(sock); f = s.makefile("rwb")
def call(ex, args=None):
    f.write(json.dumps({"execute": ex, **({"arguments": args} if args else {})}).encode() + b"\n"); f.flush()
    while True:
        r = json.loads(f.readline())
        if "return" in r or "error" in r: return r
f.readline(); call("qmp_capabilities")
path = "/machine/peripheral/" + dev
for p in call("qom-list", {"path": path})["return"]:
    if p["name"].startswith("stat-"):
        print(f'{p["name"][5:]:>14} {call("qom-get", {"path": path, "property": p["name"]})["return"]}')
