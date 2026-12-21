#!/bin/bash
# Bind the driver, join NX-MT76Wpa, DHCP, ping, HTTP, then print the device counters.
Q="python3 /tmp/mt7612u/qga.py /tmp/mt7612u/qga.sock"
$Q "echo 1-1:1.0 > /sys/bus/usb/drivers/mt76x2u/bind 2>/dev/null; sleep 4; I=\$(ls /sys/class/net | grep ^wlx); \
 wpa_supplicant -B -i \$I -c /root/wpa.conf -P /run/nxt-wpa.pid -f /root/wpa.log; sleep 8; \
 grep -E 'Key negotiation' /root/wpa.log | tail -1; timeout 20 dhcpcd -4 -1 -w \$I >/dev/null 2>&1; ip -br -4 addr show \$I; \
 ping -c ${PINGS:-50} -i 0.1 -q 10.78.0.1 | tail -2; curl -s -m 5 -o /dev/null -w 'http %{http_code}\n' http://10.78.0.1/" 120
python3 /tmp/mt7612u/stats.py
