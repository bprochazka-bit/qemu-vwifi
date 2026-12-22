#!/bin/bash
# Soak the three-VM setup (A: hostapd AP 10.79.0.1 + iperf3 server, B: Linux client
# 10.79.0.3, W: Windows client 10.79.0.2) for $1 minutes. Every minute: a 15 s iperf3
# burst from B (alternating direction), device counters, QEMU RSS, host memory.
# Continuous pings run throughout (B->A every 0.2 s, B->W and W->A every 1 s).
# Log: /tmp/mt7612u/soak.log
MIN=${1:-30}; SECS=$((MIN * 60)); LOG=/tmp/mt7612u/soak.log
QA="python3 /tmp/mt7612u/qga.py /tmp/mt7612u/qga.sock"
QB="python3 /tmp/mt7612u/qga.py /tmp/mt7612u/b/qga.sock"
W="python3 /tmp/mt7612u/win/winps.py"
st() { python3 /tmp/mt7612u/stats.py $1 | awk '/tx-frames|rx-frames|rx-dropped|mic-fail|tx-unsent|held-lost|beacons/{printf "%s=%s ", $1, $2}'; }
rss() { ps -o rss= -p "$(cat $1)" 2>/dev/null | awk '{printf "%dM", $1/1024}'; }
echo "soak start $(date +%T) for $MIN min" > $LOG
$QB "rm -f /root/ping-*.txt; (nohup ping -i 0.2 -w $SECS 10.79.0.1 > /root/ping-ap.txt 2>&1 &); (nohup ping -i 1 -w $SECS 10.79.0.2 > /root/ping-win.txt 2>&1 &); echo ok" 30 >> $LOG
$W "Remove-Item C:\\Windows\\Temp\\soakping.txt -EA 0; Start-Process -WindowStyle Hidden cmd -ArgumentList '/c ping -n $SECS -w 900 10.79.0.1 > C:\\Windows\\Temp\\soakping.txt'; 'win ping started'" 60 >> $LOG
T0=$(date +%s); n=0
while [ $(( $(date +%s) - T0 )) -lt $SECS ]; do
  n=$((n + 1)); R=""; [ $((n % 2)) = 0 ] && R="-R"
  bps=$($QB "iperf3 -c 10.79.0.1 -t 15 $R -J 2>/dev/null | python3 -c 'import json,sys; d=json.load(sys.stdin); print(round(d[\"end\"][\"sum_received\"][\"bits_per_second\"]/1e6,1))' 2>/dev/null || echo FAIL" 60 | tr -d '\n')
  echo "$(date +%T) t=$(( $(date +%s) - T0 ))s iperf${R:-  } ${bps}Mb | A: $(st /tmp/mt7612u/qmp.sock)| B: $(st /tmp/mt7612u/b/qmp.sock)| W: $(st /tmp/mt7612u/win/qmp.sock)| rss A=$(rss /tmp/mt7612u/qemu.pid) B=$(rss /tmp/mt7612u/b/qemu.pid) W=$(rss /tmp/mt7612u/win/qemu.pid) | avail=$(free -m | awk '/Mem:/{print $7}')M" >> $LOG
  sleep 45
done
sleep 10
echo "--- pings" >> $LOG
$QB "tail -2 /root/ping-ap.txt; tail -2 /root/ping-win.txt" 30 >> $LOG
$W "\$o = Get-Content C:\\Windows\\Temp\\soakping.txt; 'win->A replies ' + (\$o | Select-String 'Reply from 10.79.0.1' | measure).Count + ' timeouts ' + (\$o | Select-String 'timed out' | measure).Count + ' unreachable ' + (\$o | Select-String 'unreachable' | measure).Count; netsh wlan show interfaces | Select-String '^\\s+State'" 60 >> $LOG
$QA "iw dev wlx000c43761201 station dump | grep -E 'Station|tx failed|rx drop|connected time'; grep -cE 'AP-STA-DISCONNECTED' /root/hostapd.log" 30 >> $LOG
echo "soak end $(date +%T)" >> $LOG
