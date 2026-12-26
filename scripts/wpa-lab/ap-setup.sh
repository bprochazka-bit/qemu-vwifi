#!/bin/sh
# Runs on the OpenWrt AP: configure one set of networks. ap-setup.sh SET
RADIO=
for r in $(uci show wireless | sed -n 's/^wireless\.\(radio[0-9]*\)=.*/\1/p'); do
	uci set wireless.$r.disabled=1
	case $(uci -q get wireless.$r.path) in *0000:00:04.0) RADIO=$r ;; esac
done
[ -n "$RADIO" ] || { echo "no radio at 00:04.0"; exit 1; }
while uci -q delete wireless.@wifi-iface[0]; do :; done
uci set wireless.$RADIO.disabled=0
uci set wireless.$RADIO.channel=6
uci set wireless.$RADIO.htmode=NOHT

net() { # section ssid encryption mfp mac
	uci set wireless.$1=wifi-iface
	uci set wireless.$1.device=$RADIO
	uci set wireless.$1.mode=ap
	uci set wireless.$1.network=lan
	uci set wireless.$1.ssid=$2
	uci set wireless.$1.encryption=$3
	uci set wireless.$1.ieee80211w=$4
	uci set wireless.$1.macaddr=02:11:22:33:55:$5
}
psk() { # ... [sae_pwe]
	net "$@"
	uci set wireless.$1.key=wpa-lab-passphrase
	[ -z "$6" ] || uci set wireless.$1.sae_pwe=$6
}
ent() {
	net "$@"
	uci set wireless.$1.auth_server=127.0.0.1
	uci set wireless.$1.auth_port=1812
	uci set wireless.$1.auth_secret=labsecret
}

case $1 in
personal)
	psk w2 Lab-WPA2 psk2+ccmp 0 04
	psk mix Lab-Mixed sae-mixed 1 03 2
	psk w3 Lab-WPA3 sae 2 01 2
	psk h2e Lab-WPA3-H2E sae 2 02 1 ;;
enterprise)
	ent e2 Lab-ENT-WPA2 wpa2+ccmp 0 11
	ent em Lab-ENT-Mixed wpa3-mixed+ccmp 1 12
	ent e3 Lab-ENT-WPA3 wpa3+ccmp 2 13 ;;
ent192)
	ent e192 Lab-ENT-192 wpa3-192 2 14 ;;
*)	echo "unknown set $1"; exit 1 ;;
esac
uci set network.lan.ipaddr=192.168.7.1
uci commit

# hostapd doubles as the RADIUS server. This build has no driver=none, so
# it sits on an unused wired port.
cat > /etc/wpalab/radius.conf <<C
driver=wired
interface=eth0
radius_server_clients=/etc/wpalab/clients
radius_server_auth_port=1812
eap_server=1
eap_user_file=/etc/wpalab/users
ca_cert=/etc/wpalab/ca.pem
server_cert=/etc/wpalab/server.pem
private_key=/etc/wpalab/server.key
logger_stdout=-1
logger_stdout_level=1
C
echo "127.0.0.1/32 labsecret" > /etc/wpalab/clients
cat > /etc/wpalab/users <<C
"labuser@lab.test" TLS
* PEAP,TTLS,TLS
"labuser" MSCHAPV2,TTLS-MSCHAPV2,TTLS-PAP "Lab-Password-1" [2]
C
cat > /etc/init.d/wpalab-radius <<'I'
#!/bin/sh /etc/rc.common
START=30
USE_PROCD=1
start_service() {
	ip link set eth0 up
	procd_open_instance
	procd_set_param command /usr/sbin/hostapd -t /etc/wpalab/radius.conf
	procd_set_param stdout 1
	procd_set_param stderr 1
	procd_set_param respawn
	procd_close_instance
}
I
chmod +x /etc/init.d/wpalab-radius
/etc/init.d/network restart; sleep 6
/etc/init.d/wpalab-radius restart 2>/dev/null
wifi; sleep 10
iw dev | sed -n 's/^[[:space:]]*ssid /  /p'
[ "$1" = personal ] || netstat -lnu | grep -q ':1812 ' ||
	{ echo "RADIUS is not listening"; exit 1; }
