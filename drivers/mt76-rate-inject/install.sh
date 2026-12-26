#!/usr/bin/env bash
#
# Build and install the patched MT7921U driver chain with DKMS.
#
#   sudo ./install.sh            # for the running kernel
#   sudo ./install.sh remove     # back to the in-tree driver
#
# Needs the matching kernel source package (linux-source-<major.minor>) and
# headers. The mt76 tree is cut from that source, so the package is pinned to
# the kernel it was cut for; after a kernel upgrade, run this again.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
NAME=mt76-rate-inject
KVER=${KVER:-$(uname -r)}
[ "$(id -u)" = 0 ] || { echo "run with sudo" >&2; exit 1; }

if [ "${1:-}" = remove ]; then
    for v in $(dkms status "$NAME" 2>/dev/null | sed -n "s#^$NAME/\([^,]*\),.*#\1#p" | sort -u); do
        dkms remove "$NAME/$v" --all || true
        rm -rf "/usr/src/$NAME-$v"
    done
    depmod -a "$KVER"
    echo "Removed. Reload: modprobe -r mt7921u mt792x_usb mt7921_common mt792x_lib mt76_connac_lib mt76_usb mt76 && modprobe mt7921u"
    exit 0
fi

# 6.12.122+deb13-amd64 -> upstream 6.12.122, series 6.12
UPVER=${KVER%%+*}; UPVER=${UPVER%%-*}
SERIES=$(echo "$UPVER" | cut -d. -f1,2)
TARBALL=/usr/src/linux-source-$SERIES.tar.xz
[ -f "$TARBALL" ] || { echo "missing $TARBALL: apt install linux-source-$SERIES" >&2; exit 1; }
SRCVER=$(dpkg-query -W -f '${Version}' "linux-source-$SERIES")
case "$SRCVER" in
    "$UPVER"-*) ;;
    *) echo "linux-source-$SERIES is $SRCVER, kernel is $UPVER: install the matching one" >&2; exit 1 ;;
esac

PKGVER=$UPVER
DEST=/usr/src/$NAME-$PKGVER
dkms remove "$NAME/$PKGVER" --all >/dev/null 2>&1 || true
rm -rf "$DEST"; mkdir -p "$DEST"
tar -xJf "$TARBALL" -C "$DEST" --strip-components=6 \
    "linux-source-$SERIES/drivers/net/wireless/mediatek/mt76"
patch -d "$DEST" -p6 < "$HERE/0001-mt76-honour-injected-radiotap-rate.patch"
KVER_RE=$(printf '%s' "$KVER" | sed 's/[.+]/\\&/g')   # 6\.12\.122\+deb13-amd64
conf=$(<"$HERE/dkms.conf.in")
conf=${conf//@KVER_RE@/$KVER_RE}
conf=${conf//@KVER@/$KVER}
conf=${conf//@PKGVER@/$PKGVER}
printf '%s\n' "$conf" > "$DEST/dkms.conf"

dkms add "$NAME/$PKGVER"
dkms build "$NAME/$PKGVER" -k "$KVER"
dkms install "$NAME/$PKGVER" -k "$KVER" --force
depmod -a "$KVER"
echo "mt76 now resolves to: $(modinfo -k "$KVER" -n mt76)"
echo "Reload: modprobe -r mt7921u mt792x_usb mt7921_common mt792x_lib mt76_connac_lib mt76_usb mt76 && modprobe mt7921u"
