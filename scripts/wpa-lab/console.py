#!/usr/bin/env python3
"""console.py SOCKET run CMD [TIMEOUT] | put FILE GUESTPATH -- drive a root
shell on a VM's serial socket."""
import hashlib
import re
import socket
import sys
import time


def run(sock, cmd, timeout=15.0):
    s = socket.socket(socket.AF_UNIX)
    s.connect(sock)
    s.settimeout(0.5)
    s.sendall(b"\n")
    time.sleep(0.2)
    s.sendall(b"echo __BEG''IN; " + cmd.encode() + b"; echo __E''ND $?\n")
    end, buf = time.time() + timeout, b""
    while time.time() < end and not re.search(rb"__END \d+", buf):
        try:
            buf += s.recv(65536)
        except socket.timeout:
            pass
    s.close()
    text = re.sub(r"\x1b\[[0-9;?]*[A-Za-z]", "",
                  buf.decode("utf-8", "replace")).replace("\r", "")
    m = re.search(r"__BEGIN\n(.*?)__END (\d+)", text, re.S)
    return (m.group(1), int(m.group(2))) if m else (text, -1)


def put(sock, path, dest):
    with open(path, "rb") as f:
        data = f.read()
    run(sock, f": > {dest}")
    # Short lines: the console drops characters from long ones.
    for i in range(0, len(data), 50):
        chunk = "".join("\\%03o" % b for b in data[i:i + 50])
        run(sock, f"printf '{chunk}' >> {dest}", 5)
    if hashlib.md5(data).hexdigest() not in run(sock, f"md5sum {dest}")[0]:
        sys.exit(f"{path}: corrupted on the way in")


if __name__ == "__main__":
    if sys.argv[2] == "put":
        put(sys.argv[1], sys.argv[3], sys.argv[4])
    else:
        out, rc = run(sys.argv[1], sys.argv[3],
                      float(sys.argv[4]) if len(sys.argv) > 4 else 15)
        print(out, end="")
        sys.exit(rc if rc >= 0 else 1)
