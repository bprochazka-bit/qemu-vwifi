# vwifi-mt76: emulated MT7612U USB Wi-Fi adapter.
# Placed at hw/net/vwifi-mt76/ by scripts/integrate.sh.
# SPDX-License-Identifier: GPL-2.0-or-later
system_ss.add(when: 'CONFIG_VWIFI_MT76', if_true: files('vwifi_mt76_usb.c'))
# CCMP runs through GnuTLS's AES-CCM when QEMU is built with it.
system_ss.add(when: ['CONFIG_VWIFI_MT76', gnutls], if_true: gnutls)
