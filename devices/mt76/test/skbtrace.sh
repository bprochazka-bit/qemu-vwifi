#!/bin/bash
# skb lifecycle tracing in a guest: which dequeued TX skbs never get a status.
# usage: skbtrace.sh on|report|off
T=/sys/kernel/tracing
case $1 in
on)
  echo 0 > $T/tracing_on; echo > $T/trace; [ -d $T/events/kprobes ] && echo 0 > $T/events/kprobes/enable; echo > $T/kprobe_events
  echo 'r:deq ieee80211_tx_dequeue skb=$retval:x64' >> $T/kprobe_events
  echo 'p:sts ieee80211_tx_status_ext skb=+16(%si):x64 sta=+0(%si):x64' >> $T/kprobe_events
  echo 'p:fre ieee80211_free_txskb skb=%si:x64' >> $T/kprobe_events
  echo 'p:pid mt76_tx_status_skb_add skb=%dx:x64' >> $T/kprobe_events
  echo 'r:pidr mt76_tx_status_skb_add pid=$retval:s32' >> $T/kprobe_events
  echo 'p:cmp __mt76_tx_complete_skb skb=%dx:x64 wcid=%si:u16' >> $T/kprobe_events
  echo 'p:tsg mt76_tx_status_skb_get wc=%si:x64 pktid=%dx:s32' >> $T/kprobe_events
  echo 'p:aql ieee80211_sta_update_pending_airtime ac=%dx:u8 air=%cx:u16 done=%r8:u8' >> $T/kprobe_events
  echo 65536 > $T/buffer_size_kb; echo 1 > $T/events/kprobes/enable; echo 1 > $T/tracing_on; echo on ;;
report)
  echo 0 > $T/tracing_on
  python3 - $T/trace <<'PY'
import re, sys, collections
live = {}          # skb -> (deq time, had pid)
hist = {}          # skb -> list of events since its last dequeue
lastpid = {}       # cpu -> skb given to mt76_tx_status_skb_add
leaked = []; n = collections.Counter(); pend = 0; tsg_log = []
for line in open(sys.argv[1]):
    m = re.search(r"\[(\d+)\].* (\d+\.\d+): (\w+): ", line)
    if not m: continue
    cpu, t, ev = m.group(1), float(m.group(2)), m.group(3)
    d = dict(re.findall(r"(\w+)=(\S+)", line))
    skb = d.get("skb")
    n[ev] += 1
    if ev == "pid": lastpid[cpu] = skb
    if ev == "pidr":
        skb = lastpid.get(cpu)
        if skb in hist: hist[skb].append("pid=%s@%.3f" % (d["pid"], t))
        continue
    if ev == "tsg":
        tsg_log.append((t, d["pktid"])); continue
    if ev == "cmp" and skb in hist: hist[skb].append("cmp(wcid=%s)@%.3f" % (d["wcid"], t))
    if ev == "deq":
        if skb == "0x0": continue
        if skb in live: leaked.append((skb,) + live[skb])
        live[skb] = (t, False); hist[skb] = ["deq@%.3f" % t]
    elif ev == "pid":
        if skb in live: live[skb] = (live[skb][0], True)
    elif ev in ("sts", "fre"):
        if ev == "sts" and skb == "0x0": n["sts-noskb"] += 1
        live.pop(skb, None)
    elif ev == "aql":
        pend += int(d["air"]) * (-1 if d["done"] == "1" else 1)
print("events", dict(n))
print("re-dequeued without a status:", len(leaked), " with pid:", sum(1 for l in leaked if l[2]))
last = max((v[0] for v in live.values()), default=0)
old = [(k,) + v for k, v in live.items() if v[0] < last - 1.0]
print("still unreported at end (older than 1 s):", len(old), " with pid:", sum(1 for o in old if o[2]))
print("net airtime added (all stations):", pend)
for l in (leaked + old)[:12]:
    h = hist.get(l[0], [])
    print("  ", l[0], " ".join(h))
    pids = [x.split("=")[1].split("@")[0] for x in h if x.startswith("pid=")]
    for p in pids:
        ts = [round(tt, 3) for tt, pk in tsg_log if pk == p and tt >= l[1] - 0.001][:6]
        print("      status lookups for pid %s after dequeue: %s" % (p, ts))
print("status lookups by pktid class:", collections.Counter("flush/check(<=0)" if int(pk) <= 0 else "pid" for _, pk in tsg_log))
PY
  ;;
off)
  echo 0 > $T/tracing_on; echo 0 > $T/events/kprobes/enable; echo > $T/kprobe_events; echo > $T/trace; echo 1408 > $T/buffer_size_kb; echo off ;;
esac
