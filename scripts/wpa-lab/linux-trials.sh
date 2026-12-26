#!/bin/bash
# linux-trials.sh IFACE PKIDIR IP SET [N] -- wpa_supplicant against the lab AP
IF=$1 C=$2 IP=$3 SET=$4 N=${5:-5}
T=/run/vwifi-wpalab; mkdir -p -m 700 $T; fails=0

t() { # yes|no label ssid key_mgmt mfp extra-lines
	local ok=0 n=$N ping w st r=PASS
	[ "$1" = no ] && n=1
	for _ in $(seq "$n"); do
		printf 'ctrl_interface=%s/ctl\nsae_pwe=2\nnetwork={\nssid="%s"\nkey_mgmt=%s\nieee80211w=%s\nproto=RSN\n%s\n}\n' \
			$T "$3" "$4" "$5" "$6" >$T/conf
		wpa_supplicant -i "$IF" -c $T/conf -Dnl80211 >$T/log 2>&1 & w=$!
		for _ in $(seq 24); do grep -q CTRL-EVENT-CONNECTED $T/log && break; sleep .5; done
		ip addr replace "$IP/24" dev "$IF"; sleep .5
		st=$(wpa_cli -p $T/ctl -i "$IF" status 2>/dev/null | sed -n 's/^\(key_mgmt\|pairwise_cipher\|pmf\)=/\1=/p' | tr '\n' ' ')
		ping=$(ping -c 3 -W 1 -I "$IF" 192.168.7.1 2>/dev/null | grep -c 'ttl=')
		[ "$ping" = 3 ] && ok=$((ok + 1))
		kill $w; wait $w 2>/dev/null; sleep 1
	done
	if [ "$1" = yes ]; then
		[ $ok = "$n" ] || r=FAIL
	else
		# Refused for the right reason, not merely absent.
		[ $ok = 0 ] && grep -qE 'EAP-FAILURE|CERT-ERROR|SSID-TEMP-DISABLED|4-Way Handshake failed' $T/log || r=FAIL
	fi
	[ $r = FAIL ] && { fails=$((fails + 1)); tail -12 $T/log; }
	printf '%s  %-30s %d/%d%s  %s\n' $r "$2" $ok "$n" "$([ "$1" = no ] && echo ' (must be refused)')" "$st"
}

PSK='psk="wpa-lab-passphrase"'
ID='identity="labuser"
password="Lab-Password-1"
ca_cert="'$C'/ca.pem"
domain_match="radius.lab.test"'
PEAP=$'eap=PEAP\nphase2="auth=MSCHAPV2"\n'$ID
TTLS=$'eap=TTLS\nphase2="auth=PAP"\n'$ID
TLS='eap=TLS
identity="labuser@lab.test"
ca_cert="'$C'/ca.pem"
domain_match="radius.lab.test"
client_cert="'$C'/client.pem"
private_key="'$C'/client.key"'

case $SET in
personal)
	t yes "WPA2" Lab-WPA2 WPA-PSK 0 "$PSK"
	t yes "WPA2 with PMF, mixed network" Lab-Mixed WPA-PSK 1 "$PSK"
	t yes "WPA3, mixed network" Lab-Mixed SAE 2 "$PSK"
	t yes "WPA3" Lab-WPA3 SAE 2 "$PSK"
	t yes "WPA3 hash-to-element only" Lab-WPA3-H2E SAE 2 "$PSK"
	t no "WPA2 wrong passphrase" Lab-WPA2 WPA-PSK 0 'psk="not-the-passphrase"' ;;
enterprise)
	t yes "WPA2-Ent PEAP" Lab-ENT-WPA2 WPA-EAP 0 "$PEAP"
	t yes "WPA2-Ent TTLS" Lab-ENT-WPA2 WPA-EAP 0 "$TTLS"
	t yes "WPA2-Ent TLS" Lab-ENT-WPA2 WPA-EAP 0 "$TLS"
	t yes "WPA3-Ent PEAP, mixed network" Lab-ENT-Mixed WPA-EAP-SHA256 1 "$PEAP"
	t yes "WPA3-Ent PEAP" Lab-ENT-WPA3 WPA-EAP-SHA256 2 "$PEAP"
	t yes "WPA3-Ent TLS" Lab-ENT-WPA3 WPA-EAP-SHA256 2 "$TLS"
	t no "wrong password" Lab-ENT-WPA2 WPA-EAP 0 "${PEAP/Lab-Password-1/wrong}"
	t no "server from another CA" Lab-ENT-WPA2 WPA-EAP 0 "${PEAP/\/ca.pem//badca.pem}" ;;
ent192)
	t yes "WPA3-Ent 192-bit TLS" Lab-ENT-192 WPA-EAP-SUITE-B-192 2 "$TLS
pairwise=GCMP-256
group=GCMP-256
group_mgmt=BIP-GMAC-256" ;;
esac
[ $fails = 0 ] && echo "all passed" || { echo "$fails failed"; exit 1; }
