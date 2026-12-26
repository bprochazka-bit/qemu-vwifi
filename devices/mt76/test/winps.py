#!/usr/bin/env python3
"""Run PowerShell in the winvm.sh guest (as SYSTEM) through its guest-agent socket.
usage: winps.py 'script' [timeout]"""
import base64, json, socket, sys, time
sock = "/tmp/mt7612u/win/qga.sock"
script = ("$ProgressPreference = 'SilentlyContinue'\n& {\n" + sys.argv[1] + "\n} 2>&1 | Out-String -Width 220")
tmo = float(sys.argv[2]) if len(sys.argv) > 2 else 300
s = socket.socket(socket.AF_UNIX); s.connect(sock); f = s.makefile("rwb")
def call(ex, args=None):
    f.write(json.dumps({"execute": ex, **({"arguments": args} if args else {})}).encode() + b"\n"); f.flush()
    while True:
        r = json.loads(f.readline())
        if "return" in r or "error" in r: return r
sid = int(time.time()) & 0xffff
f.write(json.dumps({"execute": "guest-sync", "arguments": {"id": sid}}).encode() + b"\n"); f.flush()
while json.loads(f.readline()).get("return") != sid: pass
enc = base64.b64encode(script.encode("utf-16-le")).decode()
r = call("guest-exec", {"path": "powershell.exe", "arg": ["-NoProfile", "-NonInteractive", "-ExecutionPolicy", "Bypass", "-EncodedCommand", enc], "capture-output": True})
if "error" in r: sys.exit(r["error"]["desc"])
pid = r["return"]["pid"]; end = time.time() + tmo
while time.time() < end:
    st = call("guest-exec-status", {"pid": pid})["return"]
    if st["exited"]:
        for k in ("out-data", "err-data"):
            if k in st: sys.stdout.write(base64.b64decode(st[k]).decode("utf-8", "replace"))
        sys.exit(st.get("exitcode", 0))
    time.sleep(1)
sys.exit("timeout")
