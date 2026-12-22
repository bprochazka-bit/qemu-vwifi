#!/bin/bash
# AQL probe for the guest: aql.sh on|report|off
T=/sys/kernel/tracing
case $1 in
on)
  echo 0 > $T/tracing_on; echo > $T/trace; echo 0 > $T/events/kprobes/enable 2>/dev/null; echo > $T/kprobe_events
  echo 'p:aqlupd ieee80211_sta_update_pending_airtime sta=%si ac=%dx:u8 air=%cx:u16 done=%r8:u8' >> $T/kprobe_events
  echo 'r:aqlchk ieee80211_txq_airtime_check ret=$retval:u8' >> $T/kprobe_events
  echo 'r:pidadd mt76_tx_status_skb_add pid=$retval:s32' >> $T/kprobe_events
  echo 16384 > $T/buffer_size_kb; echo 1 > $T/events/kprobes/enable; echo 1 > $T/tracing_on; echo on ;;
report)
  echo 0 > $T/tracing_on
  echo "updates $(grep -c aqlupd $T/trace)"
  grep aqlchk $T/trace | grep -o 'ret=[0-9]*' | sort | uniq -c
  echo "pktids handed out (1 = no status wait):"; grep pidadd $T/trace | grep -o 'pid=[0-9-]*' | awk -F= '{print ($2 >= 2 ? "waits-for-TXS" : $0)}' | sort | uniq -c
  grep -E 'aqlupd|aqlchk' $T/trace | python3 -c '
import sys, re, collections
p = collections.Counter(); first_block = None; n = 0
for l in sys.stdin:
    t = float(re.search(r" (\d+\.\d+):", l).group(1))
    d = dict(re.findall(r"(\w+)=(\S+)", l))
    if "air" in d:
        k = (d["sta"][-4:], d["ac"])
        p[k] += int(d["air"]) * (-1 if d["done"] == "1" else 1)
    elif d.get("ret") == "0" and first_block is None:
        first_block = t
    n += 1
print("pending airtime per (sta,ac) at end (us):", dict(p))
print("first refusal at", first_block)
' ;;
off)
  echo 0 > $T/tracing_on; echo 0 > $T/events/kprobes/enable; echo > $T/kprobe_events; echo > $T/trace; echo off ;;
esac
