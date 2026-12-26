#!/usr/bin/env bash
#
# Build and install the patched mt76x02 driver family (MT7612U etc.) with DKMS.
#
#   sudo ./install.sh            # for the running kernel
#   sudo ./install.sh remove     # back to the in-tree driver
#
# Needs the matching kernel source package (linux-source-<major.minor>) and
# headers. Loading it reloads only the MT76x0/MT76x2 drivers, never mt76
# itself, so other mt76 cards (an MT7921) keep running.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
NAME=mt76x2u-inject
KVER=${KVER:-$(uname -r)}
# rmmod, not modprobe -r: modprobe -r would also try to unload the shared
# mt76/mt76-usb core when nothing else holds it.
RELOAD="rmmod mt76x2u mt76x2_common mt76x02_usb mt76x02_lib && modprobe mt76x2u"
[ "$(id -u)" = 0 ] || { echo "run with sudo" >&2; exit 1; }

if [ "${1:-}" = remove ]; then
    for v in $(dkms status "$NAME" 2>/dev/null | sed -n "s#^$NAME/\([^,]*\),.*#\1#p" | sort -u); do
        dkms remove "$NAME/$v" --all || true
        rm -rf "/usr/src/${NAME:?}-${v:?}"
    done
    depmod -a "$KVER"
    echo "Removed. Reload: $RELOAD"
    exit 0
fi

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
rm -rf "${DEST:?}"; mkdir -p "$DEST"
tar -xJf "$TARBALL" -C "$DEST" --strip-components=6 \
    "linux-source-$SERIES/drivers/net/wireless/mediatek/mt76"
for p in "$HERE"/0*.patch; do
    patch -d "$DEST" -p6 < "$p"
done
KVER_RE=$(printf '%s' "$KVER" | sed 's/[.+]/\\&/g')
conf=$(<"$HERE/dkms.conf.in")
conf=${conf//@KVER_RE@/$KVER_RE}
conf=${conf//@KVER@/$KVER}
conf=${conf//@PKGVER@/$PKGVER}
printf '%s\n' "$conf" > "$DEST/dkms.conf"

dkms add "$NAME/$PKGVER"
dkms build "$NAME/$PKGVER" -k "$KVER"
dkms install "$NAME/$PKGVER" -k "$KVER" --force
depmod -a "$KVER"
echo "mt76x02-lib now resolves to: $(modinfo -k "$KVER" -n mt76x02-lib)"
echo "Reload: $RELOAD"
