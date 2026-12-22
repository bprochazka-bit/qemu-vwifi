#!/bin/bash
# Bring up the three-VM soak setup on hub nxt-mt76 (hub.sh start first):
#   A: hostapd WPA2 AP "NX-MT76Soak" ch 1, 10.79.0.1, iperf3 server
#   B: wpa_supplicant client 10.79.0.3      W: Windows client 10.79.0.2
# The PSK is random, kept in /tmp/mt7612u/soak.psk (root, 0600).
# usage: [NOWIN=1] soaksetup.sh up|down   (NOWIN=1: Linux guests only)
# up only configures guests it starts: a guest already running keeps its setup.
D=/tmp/mt7612u
QA="python3 $D/qga.py $D/qga.sock";   QAI="python3 $D/qga.py --in $D/qga.sock"
QB="python3 $D/qga.py $D/b/qga.sock"; QBI="python3 $D/qga.py --in $D/b/qga.sock"
waitagent() { for i in $(seq 1 60); do timeout 5 python3 $D/qga.py $1 true 3 >/dev/null 2>&1 && return 0; sleep 3; done; return 1; }
bind='for d in /sys/bus/usb/devices/*; do [ "$(cat $d/idProduct 2>/dev/null)" = 7612 ] && echo $(basename $d):1.0 > /sys/bus/usb/drivers/mt76x2u/bind 2>/dev/null; done; sleep 6'
case "$1" in
up)
  [ -s $D/soak.psk ] || { umask 077; head -c 12 /dev/urandom | base64 | tr -dc A-Za-z0-9 > $D/soak.psk; }
  P=$(cat $D/soak.psk)
  alive() { [ -f $1/qemu.pid ] && kill -0 "$(cat $1/qemu.pid)" 2>/dev/null; }
  NEW=""
  for v in a b; do
    alive $D$([ $v = b ] && echo /b) && continue
    VM=$v bash $D/vm.sh start || exit 1; NEW="$NEW $v"
  done
  if [ -z "$NOWIN" ] && ! alive $D/win; then bash $D/win/winvm.sh start || exit 1; NEW="$NEW w"; fi
  [ -n "$NEW" ] || { echo "all guests already running; nothing configured"; exit 0; }
  waitagent $D/qga.sock && waitagent $D/b/qga.sock || { echo "linux agents not up" >&2; exit 1; }
  case $NEW in *a*)
  printf "interface=wlx000c43761201\ndriver=nl80211\nssid=NX-MT76Soak\nhw_mode=g\nchannel=1\nieee80211n=1\nwmm_enabled=1\nwpa=2\nwpa_key_mgmt=WPA-PSK\nrsn_pairwise=CCMP\nwpa_passphrase=%s\n" "$P" | $QAI "umask 077; cat > /root/hostapd.conf"
  $QA "$bind; hostapd -B -P /run/nxt-hostapd.pid -f /root/hostapd.log /root/hostapd.conf; sleep 3; ip addr add 10.79.0.1/24 dev wlx000c43761201; iperf3 -s -D --logfile /root/iperf3-server.log; tail -1 /root/hostapd.log" 60 ;;
  esac
  case $NEW in *b*)
  printf "ctrl_interface=/run/wpa_supplicant\nnetwork={\n ssid=\"NX-MT76Soak\"\n psk=\"%s\"\n key_mgmt=WPA-PSK\n}\n" "$P" | $QBI "umask 077; cat > /root/wpa.conf"
  $QB "$bind; I=wlx000c43761203; ip link set \$I up; wpa_supplicant -B -i \$I -c /root/wpa.conf -P /run/nxt-wpa.pid -f /root/wpa.log; sleep 8; grep -c CTRL-EVENT-CONNECTED /root/wpa.log; ip addr add 10.79.0.3/24 dev \$I; sleep 2; ping -c 5 -i 0.2 -q 10.79.0.1 | tail -2" 90 ;;
  esac
  case $NEW in *w*) ;; *) exit 0 ;; esac
  for i in $(seq 1 40); do timeout 10 python3 $D/win/winps.py "'up'" 8 >/dev/null 2>&1 && break; sleep 5; done
  KEEP=1 bash $D/win/winjoin.sh NX-MT76Soak "$P" 10.79.0.1 10.79.0.2 | grep -E "State|Cipher|address|ping" ;;
down)
  [ -f $D/win/qemu.pid ] && bash $D/win/winvm.sh stop; VM=b bash $D/vm.sh stop; bash $D/vm.sh stop
  rm -f $D/soak.psk ;;
esac
