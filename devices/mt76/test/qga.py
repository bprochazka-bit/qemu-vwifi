#!/usr/bin/env python3
"""Run a shell command in the guest through a QEMU guest-agent socket.
usage: qga.py SOCK 'command' [timeout] [< stdin-data]   (prints stdout+stderr, exits with its code)"""
import base64, json, socket, sys, time
use_in = "--in" in sys.argv
argv = [a for a in sys.argv[1:] if a != "--in"]
sock, cmd = argv[0], argv[1]
tmo = float(argv[2]) if len(argv) > 2 else 60
s = socket.socket(socket.AF_UNIX); s.connect(sock); f = s.makefile("rwb")
def call(ex, args=None):
    f.write(json.dumps({"execute": ex, **({"arguments": args} if args else {})}).encode() + b"\n"); f.flush()
    while True:
        r = json.loads(f.readline())
        if "return" in r or "error" in r: return r
sid = int(time.time()) & 0xffff
f.write(json.dumps({"execute": "guest-sync", "arguments": {"id": sid}}).encode() + b"\n"); f.flush()
while json.loads(f.readline()).get("return") != sid: pass
args = {"path": "/bin/sh", "arg": ["-c", cmd], "capture-output": True}
if use_in:
    data = sys.stdin.buffer.read()
    if data: args["input-data"] = base64.b64encode(data).decode()
r = call("guest-exec", args)
if "error" in r: sys.exit(r["error"]["desc"])
pid = r["return"]["pid"]; end = time.time() + tmo
while time.time() < end:
    st = call("guest-exec-status", {"pid": pid})["return"]
    if st["exited"]:
        for k in ("out-data", "err-data"):
            if k in st: sys.stdout.write(base64.b64decode(st[k]).decode(errors="replace"))
        sys.exit(st.get("exitcode", 0))
    time.sleep(0.2)
sys.exit("timeout")
