#!/bin/bash
# lab.sh up SET | linux [N] | log | down -- see README.md
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
ST=${WPALAB_STATE:-/var/lib/vwifi-wpalab}
AP_DISK=${AP_DISK:-/var/lib/libvirt/images/OpenWRT-A-vda.img}
QEMU=${QEMU:-/usr/local/bin/qemu-system-x86_64}
MEDIUM=${MEDIUM:-/usr/local/bin/vwifi-medium}
CONNECT=${CONNECT:-$REPO/build/vwifi-connect}
PORT=7780 SOCK=/run/vwifi/wpalab.sock
[ "$(id -u)" = 0 ] || { echo "run as root"; exit 1; }
umask 077; mkdir -p "${ST:?}"

con() { python3 "$HERE/console.py" "$ST/con.sock" "$@"; }

# A pid file is emptied, not deleted, and trusted only while the process
# is still the program we started.
stop() { # name program
	local f="$ST/$1.pid" p
	[ -s "$f" ] || return 0
	p=$(cat "$f")
	[ "$(readlink "/proc/$p/exe" 2>/dev/null)" = "$(readlink -f "$2")" ] && kill "$p"
	: >"$f"
}
client_down() {
	ip netns pids wpalab 2>/dev/null | xargs -r kill
	stop client "$CONNECT"; sleep 1; ip netns del wpalab 2>/dev/null
}
down() { client_down; stop ap "$QEMU"; stop medium "$MEDIUM"; sleep 1; }

certs() {
	mkdir -p "$ST/pki" "$ST/windows"; cd "$ST/pki" || exit 1
	[ -f "$ST/windows/client.p12" ] || issue_all || return 1
	python3 "$HERE/windows-profiles.py" ca.pem "$ST/windows" || return 1
	cp "$HERE/trials.ps1" "$ST/windows/"
}
issue_all() {
	openssl req -x509 -newkey rsa:3072 -sha384 -nodes -days 1825 -keyout ca.key -out ca.pem \
		-subj "/O=Vwifi Lab/CN=Vwifi Lab Test CA" -addext "basicConstraints=critical,CA:TRUE" \
		-addext "keyUsage=critical,keyCertSign,cRLSign" 2>/dev/null
	issue() { # name CN usage SAN
		openssl req -newkey rsa:3072 -sha384 -nodes -keyout "$1.key" -out "$1.csr" -subj "/O=Vwifi Lab/CN=$2" 2>/dev/null
		printf 'basicConstraints=CA:FALSE\nkeyUsage=critical,digitalSignature,keyEncipherment\nextendedKeyUsage=%s\nsubjectAltName=%s\n' "$3" "$4" >"$1.ext"
		openssl x509 -req -in "$1.csr" -CA ca.pem -CAkey ca.key -CAcreateserial -sha384 -days 825 -extfile "$1.ext" -out "$1.pem" 2>/dev/null
	}
	issue server radius.lab.test serverAuth DNS:radius.lab.test
	issue client labuser@lab.test clientAuth "otherName:1.3.6.1.4.1.311.20.2.3;UTF8:labuser@lab.test"
	openssl req -x509 -newkey rsa:2048 -nodes -days 1825 -keyout /dev/null -out badca.pem -subj "/CN=Not The Lab CA" 2>/dev/null
	openssl verify -CAfile ca.pem server.pem client.pem || return 1
	openssl x509 -in ca.pem -outform der -out "$ST/windows/ca.cer"
	openssl pkcs12 -export -inkey client.key -in client.pem -certfile ca.pem \
		-out "$ST/windows/client.p12" -passout pass:labtest -name labuser
}

case ${1:-} in
up)
	SET=${2:?up personal or enterprise}
	down; (certs) || exit 1
	setsid "$MEDIUM" $SOCK -c /run/vwifi/wpalab.ctl -t $PORT >"$ST/medium.log" 2>&1 </dev/null &
	echo $! >"$ST/medium.pid"; sleep 1
	[ -f "$ST/ap.qcow2" ] || qemu-img create -q -f qcow2 -F raw -b "$AP_DISK" "$ST/ap.qcow2" || exit 1
	setsid "$QEMU" -name wpalab-ap -machine q35 -accel kvm -cpu host -m 256 -display none \
		-drive file="$ST/ap.qcow2",format=qcow2,if=none,id=d0 -device virtio-blk-pci,drive=d0,addr=2 \
		-netdev user,id=n0,restrict=on -device virtio-net-pci,netdev=n0,addr=3 \
		-chardev socket,id=med,path=$SOCK,server=off,reconnect-ms=2000 \
		-device vwifi-ath9k,node_id=wpalab-ap,macaddr=52:54:00:5a:e0:01,chardev=med,addr=4 \
		-serial unix:"$ST/con.sock",server=on,wait=off -monitor none >"$ST/ap.log" 2>&1 </dev/null &
	echo $! >"$ST/ap.pid"
	echo "booting the AP ..."; sleep 5
	for _ in $(seq 60); do con run true 2 >/dev/null 2>&1 && break; sleep 1; done
	sleep 12; con run "dmesg -n 1; mkdir -p /etc/wpalab" >/dev/null
	tar czf "$ST/push.tgz" -C "$ST/pki" ca.pem server.pem server.key -C "$HERE" ap-setup.sh
	con put "$ST/push.tgz" /tmp/push.tgz || exit 1
	con run "tar xzf /tmp/push.tgz -C /etc/wpalab && sh /etc/wpalab/ap-setup.sh $SET" 90 || exit 1
	echo "$SET" >"$ST/set"; echo "medium: TCP $PORT, $SOCK" ;;
linux)
	client_down
	setsid "$CONNECT" --server 127.0.0.1:$PORT --ifname wpalab0 --node-id wpalab-cli \
		--mac 02:5a:e0:00:00:02 >"$ST/client.log" 2>&1 </dev/null &
	echo $! >"$ST/client.pid"
	sleep 3; nmcli dev set wpalab0 managed no 2>/dev/null
	PHY=$(iw dev wpalab0 info | awk '/wiphy/{print $2}')
	[ -n "$PHY" ] || { cat "$ST/client.log"; exit 1; }
	ip netns add wpalab; iw phy "phy$PHY" set netns name wpalab
	ip netns exec wpalab bash "$HERE/linux-trials.sh" wpalab0 "$ST/pki" 192.168.7.2 "$(cat "$ST/set")" "${2:-5}"
	rc=$?; client_down; exit $rc ;;
log) con run "logread | grep hostapd | tail -${2:-40}" ;;
down) down ;;
*) sed -n 2p "$0"; exit 1 ;;
esac
