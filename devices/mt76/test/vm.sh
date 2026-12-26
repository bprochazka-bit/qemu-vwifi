#!/bin/bash
# Boot a throwaway overlay of a Debian test guest with the build-tree QEMU and a
# vwifi-mt76 on hub ${HUB:-/run/vwifi/nxt-mt76.sock}.
#   usage: [VM=a|b] [TRACE=on] [RADIO=ath9k] vm.sh start|stop
#   VM=a (default): nxtest-usbbt-a, MAC 00:0c:43:76:12:01, sockets in /tmp/mt7612u
#   VM=b:           nxtest-usbbt-b, MAC 00:0c:43:76:12:03, sockets in /tmp/mt7612u/b
#   RADIO=ath9k: a vwifi-ath9k (PCI AR9285) instead, MAC 02:76:77:00:00:1<a|b>,
#   for testing the two device models against each other.
# Disk overlays live in /var/tmp/mt7612u (on disk; Nyxus /tmp is a RAM tmpfs).
VM=${VM:-a}
case $VM in
a) D=/tmp/mt7612u;   BASE=nxtest-usbbt-a; MAC=00:0c:43:76:12:01; DISK=vm.qcow2 ;;
b) D=/tmp/mt7612u/b; BASE=nxtest-usbbt-b; MAC=00:0c:43:76:12:03; DISK=vm-b.qcow2 ;;
*) echo "VM must be a or b" >&2; exit 1 ;;
esac
V=/var/tmp/mt7612u
Q=${QEMU:-/opt/projects/qemu/build/qemu-system-x86_64}
case "$1" in
start)
  [ "$(virsh domstate $BASE)" = "shut off" ] || { echo "$BASE is running" >&2; exit 1; }
  if [ "${RADIO:-mt76}" = ath9k ]; then
    RADIODEV="-device vwifi-ath9k,id=wifi0,chardev=wm,node_id=nxt-mt76-vm-$VM,macaddr=02:76:77:00:00:1$VM"
  else
    RADIODEV="-device vwifi-mt76,id=wifi0,bus=xhci.0,chardev=wm,node_id=nxt-mt76-vm-$VM,macaddr=$MAC,trace=${TRACE:-off}"
  fi
  mkdir -p $D $V; rm -f $D/qmp.sock $D/qga.sock $D/qemu.log $D/serial.log
  [ -f $V/$DISK ] || qemu-img create -q -f qcow2 -F qcow2 -b /var/lib/libvirt/images/$BASE.qcow2 $V/$DISK
  $Q -name nxt-mt76-vm-$VM -machine q35,accel=kvm -cpu host -m 1024 -smp 2 \
    -drive file=$V/$DISK,if=virtio,format=qcow2 \
    -device qemu-xhci,id=xhci -nic none \
    -chardev socket,id=wm,path=${HUB:-/run/vwifi/nxt-mt76.sock},reconnect-ms=2000 \
    $RADIODEV \
    -chardev socket,id=qga,path=$D/qga.sock,server=on,wait=off \
    -device virtio-serial -device virtserialport,chardev=qga,name=org.qemu.guest_agent.0 \
    -qmp unix:$D/qmp.sock,server=on,wait=off \
    -display none -serial file:$D/serial.log -D $D/qemu.log -pidfile $D/qemu.pid -daemonize ;;
stop)
  [ -f $D/qemu.pid ] && kill "$(cat $D/qemu.pid)" && rm -f $D/qemu.pid ;;
esac
