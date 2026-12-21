#!/bin/bash
# Boot a throwaway overlay ($V/win-vm.qcow2) of nxtest-usbbt-win (Windows 10,
# MediaTek driver 5.1.38 staged) with the build-tree QEMU and a vwifi-mt76 on
# hub /run/vwifi/nxt-mt76.sock.  nxtest-usbbt-win must stay shut off while the
# overlay exists.  usage: winvm.sh start|stop|reset-disk
D=/tmp/mt7612u/win          # sockets, logs
V=/var/tmp/mt7612u           # disk overlay: on disk, NOT tmpfs /tmp (Windows writes GBs)
Q=/opt/projects/qemu/build/qemu-system-x86_64
case "$1" in
start)
  [ "$(virsh domstate nxtest-usbbt-win)" = "shut off" ] || { echo "nxtest-usbbt-win is running" >&2; exit 1; }
  mkdir -p $V; rm -f $D/qmp.sock $D/qga.sock $D/qemu.log
  [ -f $V/win-vm.qcow2 ] || qemu-img create -q -f qcow2 -F qcow2 -b /var/lib/libvirt/images/nxtest-usbbt-win.qcow2 $V/win-vm.qcow2
  $Q -name nxt-mt76-win -machine pc-q35-11.0,accel=kvm,vmport=off,hpet=off -cpu host -m 4096 -smp 2 \
    -rtc base=localtime,driftfix=slew -global kvm-pit.lost_tick_policy=delay \
    -drive file=$V/win-vm.qcow2,if=none,id=d0,format=qcow2 -device virtio-blk-pci,drive=d0 \
    -device qemu-xhci,id=xhci,p2=15,p3=15 -device usb-tablet,bus=xhci.0 \
    -chardev socket,id=wm,path=/run/vwifi/nxt-mt76.sock \
    -device vwifi-mt76,id=wifi0,bus=xhci.0,chardev=wm,node_id=nxt-mt76-win,macaddr=00:0c:43:76:12:02,trace=${TRACE:-off} \
    -device virtio-serial-pci -chardev socket,id=qga,path=$D/qga.sock,server=on,wait=off \
    -device virtserialport,chardev=qga,name=org.qemu.guest_agent.0 \
    -nic none -qmp unix:$D/qmp.sock,server=on,wait=off -vga qxl -display none \
    -D $D/qemu.log -pidfile $D/qemu.pid -daemonize ;;
stop)
  [ -f $D/qemu.pid ] && kill "$(cat $D/qemu.pid)" && rm -f $D/qemu.pid ;;
reset-disk)
  [ -f $D/qemu.pid ] && { echo "running" >&2; exit 1; }; rm -f $V/win-vm.qcow2 ;;
esac
