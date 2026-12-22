#!/bin/bash
# integrate.sh - copy vwifi-mt76 into a QEMU source tree (hw/net/vwifi-mt76)
# and hook it into hw/net/meson.build and hw/net/Kconfig. Idempotent.
# SPDX-License-Identifier: GPL-2.0-or-later
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ABI="$(cd "$HERE/../.." && pwd)/abi"
Q="${1:?usage: $0 /path/to/qemu}"
[ -f "$Q/meson.build" ] && [ -d "$Q/hw/net" ] || { echo "not a QEMU tree: $Q" >&2; exit 1; }
T="$Q/hw/net/vwifi-mt76"
mkdir -p "$T"
cp -v "$HERE"/src/vwifi_mt76_usb.c "$HERE"/src/vwifi_mt76_seed.h "$HERE"/src/meson.build "$HERE"/src/Kconfig "$T/"
cp -v "$ABI/vwifi.h" "$ABI/vwifi_ba.h" "$ABI/vwifi_link.h" "$T/"
cp -v "$HERE/../ath9k/src/vwifi_ath9k_crypto.h" "$T/"   # shared AES-CCM
grep -q "subdir('vwifi-mt76')" "$Q/hw/net/meson.build" || \
    printf "\n# Emulated MT7612U USB Wi-Fi adapter (vwifi-mt76)\nsubdir('vwifi-mt76')\n" >> "$Q/hw/net/meson.build"
grep -q "vwifi-mt76/Kconfig" "$Q/hw/net/Kconfig" || \
    printf '\nsource vwifi-mt76/Kconfig\n' >> "$Q/hw/net/Kconfig"
echo "vwifi-mt76 integrated into $Q"
