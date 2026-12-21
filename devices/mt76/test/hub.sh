#!/bin/bash
# Throwaway hub + open pseudo-AP on channel 11.  usage: hub.sh start|stop
case "$1" in
start)
  systemd-run --unit nxt-mt76-hub --collect /usr/local/bin/vwifi-medium /run/vwifi/nxt-mt76.sock -c /run/vwifi/nxt-mt76.ctl >/dev/null
  for i in $(seq 1 30); do [ -S /run/vwifi/nxt-mt76.sock ] && break; sleep 0.2; done
  systemd-run --unit nxt-mt76-ap --collect /usr/local/bin/vwifi-pseudoap --sock /run/vwifi/nxt-mt76.sock \
    --essid NX-MT76Open --channel 11 --encryption open --bssid 02:4e:58:00:20:01 \
    --subnet 10.77.0.1/24 --no-nat --services http,echo >/dev/null ;;
stop)
  systemctl stop nxt-mt76-ap nxt-mt76-hub 2>/dev/null; rm -f /run/vwifi/nxt-mt76.sock /run/vwifi/nxt-mt76.ctl ;;
esac
