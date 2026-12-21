#!/bin/bash
# Boot a throwaway overlay ($D/vm.qcow2) of nxtest-usbbt-a with the build-tree QEMU
# and a vwifi-mt76 on hub /run/vwifi/nxt-mt76.sock.  usage: vm.sh start|stop
D=/tmp/mt7612u
Q=/opt/projects/qemu/build/qemu-system-x86_64
case "$1" in
start)
  rm -f $D/qmp.sock $D/qga.sock $D/qemu.log $D/serial.log
  [ -f $D/vm.qcow2 ] || qemu-img create -q -f qcow2 -F qcow2 -b /var/lib/libvirt/images/nxtest-usbbt-a.qcow2 $D/vm.qcow2
  $Q -name nxt-mt76-vm -machine q35,accel=kvm -cpu host -m 1024 -smp 2 \
    -drive file=$D/vm.qcow2,if=virtio,format=qcow2 \
    -device qemu-xhci,id=xhci \
    -chardev socket,id=wm,path=/run/vwifi/nxt-mt76.sock \
    -device vwifi-mt76,id=wifi0,bus=xhci.0,chardev=wm,node_id=nxt-mt76-vm,macaddr=00:0c:43:76:12:01,trace=${TRACE:-off} \
    -chardev socket,id=qga,path=$D/qga.sock,server=on,wait=off \
    -device virtio-serial -device virtserialport,chardev=qga,name=org.qemu.guest_agent.0 \
    -qmp unix:$D/qmp.sock,server=on,wait=off -display none -serial file:$D/serial.log -D $D/qemu.log -pidfile $D/qemu.pid -daemonize ;;
stop)
  [ -f $D/qemu.pid ] && kill "$(cat $D/qemu.pid)" && rm -f $D/qemu.pid ;;
esac
