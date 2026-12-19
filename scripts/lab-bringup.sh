#!/usr/bin/env bash
#
# lab-bringup.sh — single-host bring-up for "real STA joins a virtual OpenWRT
# VM AP through the vwifi medium", using the AP-opmode ACK trick on an AR9271.
#
# Architecture (see docs/ar9271-phys-bridge-lab.md):
#
#   AR9271  (ath9k_htc)  2 hostapd BSS at ...:44:00 and ...:44:03, channel 11
#                        -> chip is in AP opmode, so the PCU hardware-ACKs any
#                           frame matching the auto-computed bssidmask
#                           ff:ff:ff:ff:ff:fc, i.e. 02:11:22:33:44:00..03.
#                        -> hostapd only OWNS :00 and :FF (decoy "wrong" APs),
#                           so it never answers management for the VM BSSIDs;
#                           it just supplies the SIFS ACK for the whole range.
#   MT7921U (mt76)       monitor on channel 11: captures the STA uplink and
#                        injects the VM downlink (the vwifi-phys-bridge). Also
#                        doubles as the witness that can see the AR9271's ACKs.
#   OpenWRT VM(s)        the REAL APs at 02:11:22:33:44:01..FE (do all
#                        Auth/Assoc/EAPOL; the phone lands in the VM's table).
#
# Only the SIFS ACK is on the hardware hot path; everything else is relayed to
# the VM over the medium. Run this on the bridge HOST. Configure the VM APs
# separately (see the UCI block printed at the end, or docs/).
#
# Usage:
#   sudo ./scripts/lab-bringup.sh          # bring up + witness capture
#   sudo ./scripts/lab-bringup.sh stop     # tear everything down
#
set -euo pipefail

# ----------------------------------------------------------------------------
# Configuration — adjust the two interface names to your machine.
# ----------------------------------------------------------------------------
AR9271_IF="${AR9271_IF:-wlxc01c300da281}"   # AR9271: the AP / ACK radio
MT_IF="${MT_IF:-mon0}"                       # MT7921U: capture + inject radio

CHANNEL="${CHANNEL:-11}"                      # single lab channel
HUB_SOCK="${HUB_SOCK:-/run/vwifi/foo.sock}"   # vwifi hub socket

# BSSID plan. Two DECOY BSSIDs owned by the host bound the range so the driver's
# auto-mask spans it. Keep the span SMALL: mac80211/ath9k reject a full-byte
# spread (:00 vs :FF) and fall back to a random MAC on the 2nd vif, which breaks
# the mask. :00 + :03 gives a standard 4-BSSID mask (ff:ff:ff:ff:ff:fc) covering
# :00..:03; the VM APs live at :01/:02 (ACKed via the mask, not owned by the host).
# Need more VMs? Use :00 + :07 (mask ...:f8, covers :00..:07, VMs :01..:06).
# All overridable from the environment (a scenario wrapper sets its own plan).
BSSID_LO="${BSSID_LO:-02:11:22:33:44:00}"      # host decoy A (mask low end)
BSSID_HI="${BSSID_HI:-02:11:22:33:44:03}"      # host decoy B (mask high end)
FILTER_BASE="${FILTER_BASE:-$BSSID_LO}"        # bridge relevance-filter base
FILTER_MASK="${FILTER_MASK:-ff:ff:ff:ff:ff:fc}" # -> forwards ...:00..03

SSID_LO="${SSID_LO:-Lab-Decoy-A}"
SSID_HI="${SSID_HI:-Lab-Decoy-B}"
# Decoy security/visibility. DECOY_PSK set -> the decoys are WPA2-PSK (so a
# student can't join a radio that has no network behind it); DECOY_HIDDEN=1
# -> empty-SSID beacons (answering only directed probes), which is how a
# real router's backhaul/IoT BSSes often look.
DECOY_PSK="${DECOY_PSK:-}"
DECOY_HIDDEN="${DECOY_HIDDEN:-0}"

# Where this script lives -> find the bridge binary next to the repo root.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
BRIDGE_BIN="${BRIDGE_BIN:-$REPO_DIR/vwifi-phys-bridge}"

RUN_DIR="/run/vwifi-lab"
WITNESS_PCAP="${WITNESS_PCAP:-/tmp/lab-witness.pcap}"
PHONE_MAC="${PHONE_MAC:-}"                     # optional: for the ACK check

# ----------------------------------------------------------------------------
say()  { printf '\033[1;36m==>\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[!]\033[0m %s\n' "$*" >&2; }
die()  { printf '\033[1;31m[x]\033[0m %s\n' "$*" >&2; exit 1; }

need_root() { [ "$(id -u)" = 0 ] || die "run with sudo"; }

teardown() {
    say "Tearing down..."
    # Stop every bridge on this hub socket, not just one on $MT_IF: if the
    # inject radio changed since the last start (e.g. Realtek replugged), an
    # old bridge would survive, and two bridges sharing the capture vif
    # forward each other's injections back into the medium in a loop.
    pkill -f "^[^ ]*vwifi-phys-bridge $HUB_SOCK " 2>/dev/null || true
    pkill -f "hostapd .*$RUN_DIR/hostapd" 2>/dev/null || true
    pkill -f "tcpdump -i $MT_IF"          2>/dev/null || true
    sleep 1
    iw dev lab-decoy-b del 2>/dev/null || true
    iw dev lab-capture del 2>/dev/null || true
    ip link set "$AR9271_IF" down 2>/dev/null || true
    ip link set "$MT_IF" down 2>/dev/null || true
    say "Down. (radios left in monitor/down; re-run to bring up again)"
}

if [ "${1:-}" = "stop" ]; then need_root; teardown; exit 0; fi

# ----------------------------------------------------------------------------
# Preflight
# ----------------------------------------------------------------------------
need_root
say "Preflight checks"
for t in iw ip hostapd tcpdump; do
    command -v "$t" >/dev/null || die "missing tool: $t"
done
[ -x "$BRIDGE_BIN" ] || die "bridge binary not found/executable: $BRIDGE_BIN (run 'make' in $REPO_DIR)"
ip link show "$AR9271_IF" >/dev/null 2>&1 || die "AR9271 interface '$AR9271_IF' not found (set AR9271_IF=...)"
ip link show "$MT_IF"    >/dev/null 2>&1 || die "MT7921U interface '$MT_IF' not found (set MT_IF=...)"
[ -S "$HUB_SOCK" ] || warn "hub socket $HUB_SOCK not present yet — the bridge will retry; start the hub/VMs."

mkdir -p "$RUN_DIR"

# Stop anything that will fight hostapd for the AR9271.
say "Releasing $AR9271_IF from NetworkManager/wpa_supplicant (if present)"
nmcli device set "$AR9271_IF" managed no 2>/dev/null || true
pkill -f "wpa_supplicant.*$AR9271_IF" 2>/dev/null || true
teardown_quiet() { pkill -f "^[^ ]*vwifi-phys-bridge $HUB_SOCK " 2>/dev/null || true
                   pkill -f "hostapd .*$RUN_DIR/hostapd" 2>/dev/null || true
                   pkill -f "tcpdump -i $MT_IF" 2>/dev/null || true
                   iw dev lab-decoy-b del 2>/dev/null || true
                   iw dev lab-capture del 2>/dev/null || true; }
teardown_quiet
sleep 1

# ----------------------------------------------------------------------------
# 1. AR9271 -> AP opmode on two vifs (bssidmask covers the VM BSSID range)
#
# Both decoy APs must come up at the EXACT configured BSSIDs so the driver's
# auto-computed bssidmask spans the VM range. ath9k_htc advertises a single
# hardware address, so hostapd's own `bss=` interface creation gets a RANDOM
# MAC from mac80211 (breaks the mask). A direct `ip link set address` on a
# pre-created vif IS honored, and hostapd started with `interface=` ADOPTS an
# existing netdev without recreating it -- so we pre-create each vif, pin its
# MAC, and run a dedicated single-BSS hostapd on each via interface=.
# ----------------------------------------------------------------------------
DECOY_B_IF="lab-decoy-b"

say "Configuring AR9271 ($AR9271_IF): decoy APs $BSSID_LO / $BSSID_HI on ch $CHANNEL"
PHY=$(iw dev "$AR9271_IF" info | awk '/wiphy/{print "phy"$2}')
[ -n "$PHY" ] || die "could not determine phy for $AR9271_IF"

# Primary vif -> BSSID_LO (existing netdev; MAC set while down).
ip link set "$AR9271_IF" down
iw dev "$AR9271_IF" set type managed 2>/dev/null || true
ip link set "$AR9271_IF" address "$BSSID_LO"

# Second vif -> BSSID_HI, pre-created with an explicit (honored) MAC.
iw dev "$DECOY_B_IF" del 2>/dev/null || true
iw phy "$PHY" interface add "$DECOY_B_IF" type __ap
ip link set "$DECOY_B_IF" down 2>/dev/null || true
ip link set "$DECOY_B_IF" address "$BSSID_HI"
got=$(cat "/sys/class/net/$DECOY_B_IF/address" 2>/dev/null || echo "")
[ "$got" = "$BSSID_HI" ] || die "could not pin $DECOY_B_IF to $BSSID_HI (got '$got') -- \
driver will not accept this address; try a different BSSID_HI"

# One single-BSS hostapd per vif. interface= adopts the pre-set netdev.
#   Legacy (no HT / no WMM) => simple per-frame ACK, no Block-Ack / RTS-CTS.
#   beacon_int high => low on-air duty cycle, less desense of the co-located
#   MT7921U. These APs exist only to hold AP opmode + widen the bssidmask; they
#   also double as survey-able "wrong" decoy APs.
write_hostapd_conf() {   # $1=iface $2=ssid $3=bssid $4=conffile
    cat > "$4" <<EOF
interface=$1
driver=nl80211
hw_mode=g
channel=$CHANNEL
ieee80211n=0
wmm_enabled=0
ap_isolate=1
beacon_int=1000
ssid=$2
bssid=$3
EOF
    if [ "$DECOY_HIDDEN" = 1 ]; then echo "ignore_broadcast_ssid=1" >> "$4"; fi
    if [ -n "$DECOY_PSK" ]; then
        printf 'wpa=2\nwpa_key_mgmt=WPA-PSK\nrsn_pairwise=CCMP\nwpa_passphrase=%s\n' \
            "$DECOY_PSK" >> "$4"
    fi
}
write_hostapd_conf "$AR9271_IF"  "$SSID_LO" "$BSSID_LO" "$RUN_DIR/hostapd-a.conf"
write_hostapd_conf "$DECOY_B_IF" "$SSID_HI" "$BSSID_HI" "$RUN_DIR/hostapd-b.conf"

say "Starting hostapd A ($BSSID_LO on $AR9271_IF)"
hostapd -B -P "$RUN_DIR/hostapd-a.pid" "$RUN_DIR/hostapd-a.conf" \
    || die "hostapd A failed -- check 'hostapd $RUN_DIR/hostapd-a.conf'"
say "Starting hostapd B ($BSSID_HI on $DECOY_B_IF)"
hostapd -B -P "$RUN_DIR/hostapd-b.pid" "$RUN_DIR/hostapd-b.conf" \
    || die "hostapd B failed -- check 'hostapd $RUN_DIR/hostapd-b.conf'"
sleep 2

# Hard-fail if either vif is not at its configured BSSID: a wrong MAC means the
# bssidmask does not cover the VM BSSIDs and the AR9271 never ACKs the STA.
say "AR9271 vif addresses (expect $BSSID_LO and $BSSID_HI):"
iw dev | awk '/Interface/{i=$2} /addr/{print "    "i"  "$2}' \
    | grep -Ei "${AR9271_IF}|${DECOY_B_IF}" || true
a_mac=$(cat "/sys/class/net/$AR9271_IF/address" 2>/dev/null || echo "")
b_mac=$(cat "/sys/class/net/$DECOY_B_IF/address" 2>/dev/null || echo "")
[ "$a_mac" = "$BSSID_LO" ] || die "primary vif MAC is '$a_mac', expected '$BSSID_LO'"
if [ "$b_mac" != "$BSSID_HI" ]; then
    warn "decoy B MAC is '$b_mac', expected '$BSSID_HI' -- hostapd recreated the vif."
    die "aborting: decoy BSSID did not stick"
fi
say "=> both decoy vifs correct; bssidmask $FILTER_MASK covers $FILTER_BASE..$BSSID_HI"

# ----------------------------------------------------------------------------
# 2. MT7921U -> monitor on the same channel (capture + inject + witness)
# ----------------------------------------------------------------------------
say "Configuring MT7921U ($MT_IF): monitor on ch $CHANNEL"
ip link set "$MT_IF" down
iw dev "$MT_IF" set type monitor
# The out-of-tree Realtek driver (88XXau) accepts the nl80211 mode change
# but keeps an Ethernet link type, so nothing captures or injects 802.11.
# Its wireless-extensions path does switch to radiotap (ARPHRD 803).
if [ "$(cat /sys/class/net/$MT_IF/type)" != 803 ] && command -v iwconfig >/dev/null; then
  iwconfig "$MT_IF" mode monitor
fi
ip link set "$MT_IF" up
iw dev "$MT_IF" set channel "$CHANNEL"
[ "$(cat /sys/class/net/$MT_IF/type)" = 803 ] \
  || say "WARNING: $MT_IF is not a radiotap interface (type $(cat /sys/class/net/$MT_IF/type)); capture/inject will fail"
iw dev "$MT_IF" info | grep -E "type|channel|addr" | sed 's/^/    /'

# ----------------------------------------------------------------------------
# 3. Witness capture (mon0 sees the AR9271's ACKs to the phone) + bridge
# ----------------------------------------------------------------------------
say "Starting witness capture -> $WITNESS_PCAP"
tcpdump -i "$MT_IF" -w "$WITNESS_PCAP" -U >/dev/null 2>&1 &
sleep 1

INJECT_COPIES="${INJECT_COPIES:-3}"   # redundant injection for the lossy channel
# Injection rate mode. mt76/ath9k_htc IGNORE the rate and always inject at
# ~1 Mbps; a Realtek rtl88xxau honors it. Choose ONE:
#   INJECT_MCS=<n>    -> -M <n>  (HT MCS on a Realtek; e.g. 4 for robustness)
#   INJECT_RATELESS=1 -> -L      (rate-less; Realtek driver default MCS)
#   INJECT_RATE=<m>   -> -R <m>  (legacy Mbps; 0=auto/echo VM, the default)
INJECT_MCS="${INJECT_MCS:-}"
INJECT_RATELESS="${INJECT_RATELESS:-0}"
INJECT_RATE="${INJECT_RATE:-0}"
if [ -n "$INJECT_MCS" ]; then
    RATE_ARGS="-M $INJECT_MCS";      RATE_DESC="-M $INJECT_MCS"
elif [ "$INJECT_RATELESS" = 1 ]; then
    RATE_ARGS="-L";                  RATE_DESC="-L (rate-less)"
else
    RATE_ARGS="-R $INJECT_RATE";     RATE_DESC="-R $INJECT_RATE"
fi
# STATS_INTERVAL=<sec> adds -S: the bridge logs per-direction fps/Mbps + inject
# drop counters every <sec>s to the bridge log — read it during a phone test to
# see whether downlink (hub->phys) or uplink (phys->hub) is the throughput limit.
STATS_INTERVAL="${STATS_INTERVAL:-0}"
STATS_ARGS=""; [ "$STATS_INTERVAL" != 0 ] && STATS_ARGS="-S $STATS_INTERVAL"
# INJECT_DATA_COPIES=<n> (-D): inject each encrypted data frame n times to mask
# the NO_ACK downlink's air loss from TCP (only on a fast radio with headroom).
INJECT_DATA_COPIES="${INJECT_DATA_COPIES:-1}"
DATA_ARGS=""; [ "$INJECT_DATA_COPIES" != 1 ] && DATA_ARGS="-D $INJECT_DATA_COPIES"
# BRIDGE_VERBOSE=0 drops the per-frame log lines (keep the stats/errors) --
# for long unattended runs, where -v grows the log by megabytes an hour.
VERBOSE_ARGS="-v"; [ "${BRIDGE_VERBOSE:-1}" = 0 ] && VERBOSE_ARGS=""
# CAPTURE_ON_ACK=1 (-C): read the uplink from a monitor vif on the AR9271
# itself. It decodes every frame it ACKs, while a second radio's monitor
# capture was measured missing ~25% of a real STA's 54 Mbps OFDM uplink
# (the STA saw no retries: the frames were ACKed, so they were never resent).
# $MT_IF then only injects.
CAPTURE_ON_ACK="${CAPTURE_ON_ACK:-0}"
CAPTURE_ARGS=""
if [ "$CAPTURE_ON_ACK" = 1 ]; then
    iw dev lab-capture del 2>/dev/null || true
    if iw phy "$PHY" interface add lab-capture type monitor flags none &&
       ip link set lab-capture up; then
        CAPTURE_ARGS="-C lab-capture"
    else
        warn "could not add a monitor vif on $PHY -- capturing on $MT_IF instead"
        iw dev lab-capture del 2>/dev/null || true
    fi
fi
say "Starting bridge on $MT_IF (forwarding $FILTER_BASE / $FILTER_MASK, -r $INJECT_COPIES, $RATE_DESC $DATA_ARGS $STATS_ARGS $CAPTURE_ARGS)"
"$BRIDGE_BIN" "$HUB_SOCK" "$MT_IF" -c "$CHANNEL" \
    -b "$FILTER_BASE" -m "$FILTER_MASK" -r "$INJECT_COPIES" $RATE_ARGS $DATA_ARGS $STATS_ARGS $CAPTURE_ARGS $VERBOSE_ARGS \
    > "$RUN_DIR/bridge.log" 2>&1 &
sleep 1

if ! pgrep -f "^[^ ]*vwifi-phys-bridge $HUB_SOCK " >/dev/null; then
    warn "bridge exited — last log lines:"; tail -n 20 "$RUN_DIR/bridge.log" >&2
fi

# ----------------------------------------------------------------------------
# Ready
# ----------------------------------------------------------------------------
cat <<EOF

$(say "LAB IS UP on channel $CHANNEL")

  AR9271  : hostapd 2-BSS ($BSSID_LO / $BSSID_HI)  -> ACK for $FILTER_BASE..$BSSID_HI
  MT7921U : monitor + bridge on $MT_IF             -> capture/inject to the hub
  witness : $WITNESS_PCAP    bridge log: $RUN_DIR/bridge.log

NEXT — on the OpenWRT VM, move the AP OFF the host-owned :00 to e.g. :01 and
pin it to channel $CHANNEL, legacy mode (run inside the VM):

  uci set wireless.radio0.channel='$CHANNEL'
  uci set wireless.radio0.htmode='NONE'
  uci set wireless.default_radio0.macaddr='02:11:22:33:44:01'
  uci set wireless.default_radio0.ssid='Lab-Real'
  uci set wireless.default_radio0.encryption='psk2'
  uci set wireless.default_radio0.key='correcthorse1'
  uci commit wireless && wifi reload

Then join SSID "Lab-Real" from the phone and verify:

  # 1) Is the AR9271 finally ACKing the phone's uplink?  (>0 = YES, the fix works)
  #    Set PHONE_MAC and re-run this check, or substitute the phone's MAC:
  tshark -r $WITNESS_PCAP -Y 'wlan.fc.type_subtype==0x1d && wlan.ra==<PHONE_MAC>' | wc -l

  # 2) Did the phone land in the VM's station table (not the host's)?  Inside the VM:
  iw dev wlan0 station dump | grep -i station

  # 3) Bridge forwarding sanity:
  grep -c 'phys->hub' $RUN_DIR/bridge.log

Stop everything:  sudo $0 stop
EOF

if [ -n "$PHONE_MAC" ]; then
    say "Witnessing for 60s (PHONE_MAC=$PHONE_MAC). Join the phone now..."
    sleep 60
    n=$(tshark -r "$WITNESS_PCAP" -Y "wlan.fc.type_subtype==0x1d && wlan.ra==$PHONE_MAC" 2>/dev/null | wc -l || echo 0)
    if [ "$n" -gt 0 ]; then
        say "RESULT: $n ACKs to the phone — AR9271 AP-opmode ACK WORKS."
    else
        warn "RESULT: 0 ACKs to the phone. Check vif addresses / that the phone actually associated."
    fi
fi
