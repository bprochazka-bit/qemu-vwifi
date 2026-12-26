#!/usr/bin/env python3
"""Decode a usbmon pcap (LINKTYPE_USB_LINUX_MMAPPED, from `tcpdump -i usbmonN`)
of an MT76x2U into one line per operation:

  t  RD   addr = value          (vendor read, value as returned)
  t  WR   addr = value          (vendor write)
  t  REQ  name wValue wIndex len  (other vendor requests)
  t  BULK OUT ep len  head-hex   /  t BULK IN ep len head-hex

usage: mt76trace.py FILE.pcap [--dev N] [--bulk]"""
import struct, sys

REQ = {0x01: "DEV_MODE", 0x02: "WRITE", 0x04: "POWER_ON", 0x06: "MULTI_WRITE", 0x07: "MULTI_READ",
       0x09: "READ_EEPROM", 0x42: "WRITE_FCE", 0x46: "WRITE_CFG", 0x47: "READ_CFG",
       0x63: "READ_EXT", 0x66: "WRITE_EXT", 0x91: "FEATURE_SET"}


def packets(path):
    with open(path, "rb") as f:
        gh = f.read(24)
        magic = struct.unpack("<I", gh[:4])[0]
        if magic not in (0xa1b2c3d4, 0xa1b23c4d):
            sys.exit("not a little-endian pcap")
        nano = magic == 0xa1b23c4d
        while True:
            h = f.read(16)
            if len(h) < 16:
                return
            sec, frac, caplen, _ = struct.unpack("<IIII", h)
            yield sec + frac / (1e9 if nano else 1e6), f.read(caplen)


def main():
    path = sys.argv[1]
    dev = int(sys.argv[sys.argv.index("--dev") + 1]) if "--dev" in sys.argv else None
    bulk = "--bulk" in sys.argv
    pending = {}
    t0 = None
    for ts, p in packets(path):
        if len(p) < 64:
            continue
        (uid, typ, xfer, ep, devnum, bus, fsetup, fdata, _s, _us, status, length, lcap) = \
            struct.unpack_from("<QcBBBHbbqiiII", p, 0)
        setup = p[40:48]
        data = p[64:64 + lcap]
        if dev is not None and devnum != dev:
            continue
        t0 = t0 or ts
        t = ts - t0
        if xfer == 2:                                         # control
            if typ == b"S" and fsetup == 0:
                bm, req, wv, wi, wl = struct.unpack("<BBHHH", setup)
                pending[uid] = (bm, req, wv, wi, wl, data)
            elif typ == b"C" and uid in pending:
                bm, req, wv, wi, wl, odata = pending.pop(uid)
                if (bm & 0x60) != 0x40:                       # not vendor
                    continue
                addr = (wv << 16) | wi
                if req in (0x07, 0x09, 0x47) and wl == 4 and len(data) >= 4:
                    tag = {0x07: "RD", 0x09: "EE", 0x47: "RDCFG"}[req]
                    print(f"{t:10.6f} {tag:5s} {addr:08x} = {struct.unpack('<I', data[:4])[0]:08x}"
                          + ("" if status == 0 else f"  status {status}"))
                elif req in (0x02, 0x06, 0x46) and len(odata) >= 4:
                    tag = {0x02: "WR", 0x06: "WR", 0x46: "WRCFG"}[req]
                    vals = struct.unpack(f"<{len(odata) // 4}I", odata[:len(odata) // 4 * 4])
                    if len(vals) == 1:
                        print(f"{t:10.6f} {tag:5s} {addr:08x} = {vals[0]:08x}")
                    else:                                     # burst write
                        print(f"{t:10.6f} BURST {addr:08x} x{len(vals)} = " + " ".join(f"{v:08x}" for v in vals[:8])
                              + (" ..." if len(vals) > 8 else ""))
                else:
                    extra = (" data " + odata[:16].hex()) if odata else (" -> " + data[:16].hex() if data else "")
                    print(f"{t:10.6f} REQ   {REQ.get(req, hex(req))} wValue={wv:#06x} wIndex={wi:#06x} len={wl}{extra}"
                          + ("" if status == 0 else f"  status {status}"))
        elif xfer == 3 and bulk:                              # bulk
            out = not (ep & 0x80)
            if (out and typ == b"S") or (not out and typ == b"C" and length):
                print(f"{t:10.6f} BULK  {'OUT' if out else 'IN '} ep{ep & 0x7f} len={length} {data[:32].hex()}")


if __name__ == "__main__":
    main()
