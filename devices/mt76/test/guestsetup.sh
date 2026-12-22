#!/bin/bash
# One-time guest prep: MT7662U firmware + iw/wpa_supplicant from the host.
# usage: guestsetup.sh [SOCK|virsh:DOMAIN]   (default: the vm.sh guest)
G=${1:-/tmp/mt7612u/qga.sock}
Q="python3 /tmp/mt7612u/qga.py $G"
QI="python3 /tmp/mt7612u/qga.py --in $G"
for f in mt7662u.bin mt7662u_rom_patch.bin mt7662.bin mt7662_rom_patch.bin; do
  $QI "mkdir -p /lib/firmware/mediatek && cat > /lib/firmware/mediatek/$f && ln -sf mediatek/$f /lib/firmware/$f" < /lib/firmware/mediatek/$f
done
for f in /tmp/mt7612u/debs/*.deb; do $QI "cat > /tmp/$(basename $f)" < $f; done
$Q "DEBIAN_FRONTEND=noninteractive dpkg -i /tmp/*.deb >/dev/null 2>&1; command -v iw wpa_supplicant; sync" 120
