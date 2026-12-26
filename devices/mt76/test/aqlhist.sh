#!/bin/bash
# In-kernel AQL balance per (station, AC): aqlhist.sh on|show|off
T=/sys/kernel/tracing
case $1 in
on)
  echo 0 > $T/tracing_on; [ -d $T/events/kprobes ] && echo 0 > $T/events/kprobes/enable; echo > $T/kprobe_events
  echo 'p:aqlh ieee80211_sta_update_pending_airtime sta=%si:x64 ac=%dx:u8 air=%cx:u16 done=%r8:u8' >> $T/kprobe_events
  echo 'hist:keys=sta,ac,done:vals=hitcount,air:sort=sta' > $T/events/kprobes/aqlh/trigger
  echo 1 > $T/events/kprobes/aqlh/enable; echo on ;;
show)
  grep -E "^\{" $T/events/kprobes/aqlh/hist | python3 -c '
import sys, re, collections
bal = collections.Counter(); cnt = collections.Counter()
for l in sys.stdin:
    d = dict(re.findall(r"(\w+):\s*(\S+?),?\s", l + " "))
    k = (d["sta"][-6:], d["ac"]); s = -1 if d["done"] == "1" else 1
    bal[k] += s * int(d["air"]); cnt[k + (d["done"],)] = int(d["hitcount"])
print(" ".join("%s/ac%s:%d" % (k[0], k[1], v) for k, v in sorted(bal.items())), "| counts", dict(cnt))
' ;;
off)
  echo '!hist:keys=sta,ac,done:vals=hitcount,air:sort=sta' > $T/events/kprobes/aqlh/trigger 2>/dev/null
  echo 0 > $T/events/kprobes/aqlh/enable 2>/dev/null; echo > $T/kprobe_events; echo off ;;
esac
