#!/usr/bin/env python3
"""Replay a decoded trace (mt76trace.py output) against a Python copy of the
vwifi-mt76 register model and report every read where the emulator would
answer differently from the real chip.

usage: replaycheck.py TRACE.txt SEED.h [--all]
  Prints, per address: reads, mismatches, first mismatch (model vs real),
  and whether the driver ever wrote the register. Keep the model in sync
  with src/vwifi_mt76_usb.c (mac_rd / mac_wr / control handlers)."""
import re, sys, collections

def load_seed(path):
    src = open(path).read()
    def arr(name):
        m = re.search(name + r"\[\]\s*=\s*\{(.*?)\};", src, re.S)
        return {int(a, 16): int(v, 16) for a, v in re.findall(r"\{\s*0x([0-9a-f]+)u?,\s*0x([0-9a-f]+)u?\s*\}", m.group(1), re.I)}
    m = re.search(r"mt76_seed_eeprom\[\d*\]\s*=\s*\{(.*?)\};", src, re.S)
    ee = bytes(int(x, 16) for x in re.findall(r"0x([0-9a-f]{2})", m.group(1), re.I))
    return arr("mt76_seed_mac"), arr("mt76_seed_cfg"), ee

class Model:
    def __init__(self, mac, cfg, ee):
        self.r = collections.defaultdict(int, mac); self.c = collections.defaultdict(int, cfg); self.ee = ee
        self.r[0x0708] &= ~1; self.r[0x0730] = 0
        self.written = set()
    # --- keep in step with the C model ---
    def rd(self, a):
        a &= ~3
        if a == 0x0208: return self.r[a] & ~0xa
        if a == 0x1350: return self.r[a] | 0x7f0000
        if a in (0x1718, 0x1798, 0x1130, 0x1134, 0x1138, 0x1140): return 0
        if a == 0x1350: return self.r[a] | 0x7f0000
        if 0x1700 <= a <= 0x177c: return 0
        return self.r[a]
    def wr(self, a, v):
        a &= ~3
        if a == 0x2610: v &= ~(1 << 25)
        if a == 0x2934: v &= ~(1 << 8)
        if a == 0x0024 and v & (1 << 30):           # eFuse kick
            ain = (v >> 16) & 0x3f0
            blk = self.ee[ain:ain + 16].ljust(16, b"\xff")
            for i in range(4): self.r[0x28 + 4 * i] = int.from_bytes(blk[4 * i:4 * i + 4], "little")
            aout = {0x00: 0x14, 0x20: 0x12, 0x30: 0x11, 0x40: 0x10, 0x50: 0x1b, 0x60: 0x0f, 0x70: 0x19,
                    0x80: 0x0e, 0x90: 0x17, 0xa0: 0x0d, 0xb0: 0x0c, 0xd0: 0x10, 0xf0: 0x16}.get(ain)
            if aout is None: aout = 0x3f if blk == b"\xff" * 16 else 0x10
            v = (v & ~(1 << 30) & ~0x3f) | aout
        self.r[a] = v; self.written.add(a)
    def wr16(self, a, v):
        w = self.r[a & ~3]; sh = 16 if a & 2 else 0
        w = (w & ~(0xffff << sh)) | (v << sh)
        if a & 2 or (a & ~3) != 0x24: self.wr(a & ~3, w)    # eFuse kicks on the high half
        else: self.r[a & ~3] = w
    def rdcfg(self, a): return self.c[a & 0xfffc]
    def wrcfg(self, a, v): self.c[a & 0xfffc] = v
    def dev_mode(self, v):
        if v == 1: self.r[0x0730] = 0
        elif v == 0x12: self.r[0x0730] |= 1
    def ep8(self, head):
        info = int.from_bytes(bytes.fromhex(head[:8]), "little") if len(head) >= 8 else 0
        if (info >> 27) & 7 == 2 and (info >> 16) & 0xf == 0 and (info >> 20) & 0x7f == 0:
            self.c[0x0234] |= 0xc0000000                 # FCE DMA done

def main():
    trace, seed = sys.argv[1], sys.argv[2]
    m = Model(*load_seed(seed))
    stats = collections.OrderedDict()
    for line in open(trace):
        f = line.split()
        if len(f) < 3: continue
        op = f[1]
        if op == "REQ" and f[2] == "WRITE":
            v = int(f[3].split("=")[1], 16); a = int(f[4].split("=")[1], 16); m.wr16(a, v)
        elif op == "REQ" and f[2] == "DEV_MODE":
            m.dev_mode(int(f[3].split("=")[1], 16))
        elif op in ("WR", "WRCFG"):
            a, v = int(f[2], 16), int(f[4], 16)
            (m.wr if op == "WR" else m.wrcfg)(a & 0xffffff if op == "WR" else a, v)
        elif op == "BURST":
            a = int(f[2], 16)
            for i, v in enumerate(f[5:]):
                if v != "...": m.wr(a + 4 * i, int(v, 16))
        elif op == "BULK" and f[2] == "OUT" and f[3] == "ep8":
            m.ep8(f[5] if len(f) > 5 else "")
        elif op in ("RD", "RDCFG"):
            a, real = int(f[2], 16), int(f[4], 16)
            got = m.rd(a) if op == "RD" else m.rdcfg(a)
            k = (op, a & ~3 if op == "RD" else a & 0xfffc)
            s = stats.setdefault(k, [0, 0, None])
            s[0] += 1
            if got != real:
                s[1] += 1
                if s[2] is None: s[2] = (f[0], got, real)
    bad = [(k, s) for k, s in stats.items() if s[1]]
    print(f"{sum(s[0] for s in stats.values())} reads of {len(stats)} registers; {len(bad)} registers differ")
    for (op, a), (n, nb, first) in bad if "--all" not in sys.argv else stats.items():
        w = "written" if a in m.written else "never written"
        fm = f"first at {first[0]}: model {first[1]:08x} real {first[2]:08x}" if first else ""
        print(f"{op:5s} {a:08x} reads {n:5d} differ {nb:5d}  ({w})  {fm}")

if __name__ == "__main__":
    main()
