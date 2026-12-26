/*
 * vwifi-phys-bridge — Bridge a physical WiFi interface to a vwifi-medium hub
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Connects to a vwifi-medium hub as a regular peer, but instead of a
 * virtual radio it uses a real physical WiFi interface in monitor mode.
 *
 * Hub -> bridge: receives 802.11 frames, injects them over the air
 * Physical -> bridge: captures OTA frames, forwards them into the hub
 *
 * This lets a real device (e.g. a laptop) associate with a virtual AP
 * running inside a QEMU VM.
 *
 * Build:
 *   make vwifi-phys-bridge
 *
 * Usage:
 *   sudo ./vwifi-phys-bridge <hub-socket-path> <interface> -c <channel> [opts]
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <signal.h>
#include <poll.h>
#include <getopt.h>
#include <stdint.h>
#include <stdarg.h>
#include <fcntl.h>
#include <time.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <arpa/inet.h>
#include <linux/if_packet.h>
#include <linux/if_ether.h>

#include "vwifi.h"

/* ================================================================
 *  Global state
 * ================================================================ */

static volatile sig_atomic_t g_running = 1;

/* File descriptors */
static int hub_fd = -1;
static int raw_fd = -1;
/* -C: separate capture interface. raw_fd then only injects and cap_fd is
 * what we read. Typical use: a monitor vif on the ACK radio itself, which
 * by construction decodes every uplink frame it ACKs, while a second
 * radio's monitor capture can miss a share of high-rate OFDM frames. */
static const char *cap_ifname;
static int cap_fd = -1;

/* Our interface MAC (== the AP BSSID when bridging a single AP). Used by
 * the phys->hub relevance filter so a busy channel's ambient traffic
 * isn't dumped wholesale into the medium (which floods the hub and can
 * crash the USB radio firmware). */
static uint8_t own_mac[6];
static int forward_all;   /* -A: disable the relevance filter (sniff mode) */

/* -K: forward BlockAck control frames (subtype 9) whose RA is in our BSSID
 * range up to the hub, instead of dropping all control frames as PHY-local.
 * This is the downlink-ACK feedback a virtual AP needs to complete an A-MPDU
 * honestly over the lossy air injection (the phone ACKs the downlink in the
 * air; that BlockAck carries the true per-subframe delivery bitmap). Off by
 * default: the current lab relies on control frames being dropped, and the
 * AP does not yet consume real BlockAcks -- this flag is the experimental
 * first step (observe that the phone emits matchable compressed BlockAcks)
 * toward real downlink-ACK completion. Bare ACKs stay dropped: an ACK frame
 * is FC+Dur+RA only, with no TA or sequence number, so it cannot be matched
 * to a transmitted frame once its SIFS timing is gone. */
static int forward_blockack;

/* A-MPDU (802.11n Block-Ack) session control for the bridged peer. Default:
 * BLOCK it. Aggregated downlink cannot survive the single-shot monitor
 * injection -- the client decodes none of the aggregate and its BlockAcks
 * report acked=0/64 -- so we drop the ADDBA/DELBA Action frames in both
 * directions, forcing the STA<->AP link non-aggregated (the mode that works).
 * VM<->VM links never traverse this bridge, so they keep aggregating at full
 * speed. Pass -a to ALLOW A-MPDU setup (e.g. to re-run the -K BlockAck
 * experiment); a legacy AP never sends these frames, so blocking is a no-op
 * there. */
static int block_ampdu = 1;

/* -b <bssid>: address the relevance filter matches on, instead of the
 * interface MAC. Needed for the two-radio setup where a dedicated ACK
 * radio holds MAC == BSSID and a *separate* radio runs this bridge for
 * capture/injection (its MAC is not the BSSID). */
static uint8_t filter_bssid[6];
static int have_filter_bssid;

/* -m <mask>: relevance-filter address mask (1=care, 0=don't-care), mirroring
 * the hardware bssidmask. Lets one bridge forward a whole prefix-aligned set
 * of lab BSSIDs (e.g. 02:11:22:33:44:00..FF with mask ff:ff:ff:ff:ff:00)
 * instead of a single exact address. Defaults to all-ones == exact match. */
static uint8_t filter_mask[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };

/* -r <n>: inject each critical downlink frame N times (default 1). Injected
 * frames are NO_ACK single-shot with no hardware retransmit (the injector can
 * never hear "its" ACK -- the frame's source is the VM BSSID, not this radio),
 * so on a congested/co-located channel a single collision drops a handshake
 * frame with only slow ~1s EAPOL recovery. Sending 2-3 copies (retry bit set
 * on copies 2+) trades a little airtime for a much better 4-way / assoc
 * completion rate. Only association-critical frames are duplicated: management
 * and the unprotected EAPOL handshake. Beacons/probe-responses (periodic) and
 * encrypted user data are always injected once -- the latter because upper
 * layers already retransmit and injected copies are not reliably de-duplicated
 * by the receiver, so they would surface as application-level dupes (ping
 * "DUP!"). */
static int inject_copies = 1;

/* -D <n>: how many times to inject each *encrypted data* frame (default 1 =
 * single-shot). >1 masks the NO_ACK downlink's air loss from TCP at the cost
 * of airtime -- only worth it on a fast inject radio (Realtek) with headroom. */
static int data_copies = 1;
/*
 * -U: inject UNICAST frames expecting an ACK (no NO_ACK flag), one copy, and
 * let the radio's hardware retransmit until the station ACKs. Only correct
 * when the injecting radio itself recognises ACKs addressed to the BSSID,
 * i.e. it owns the BSSID - an MT7921 with the BSSIDs written into its
 * own-address table (a Nyxus "slots" single-card bridge). Measured there:
 * an ACKed frame goes out once, an unanswered one ~15 times. On any other
 * radio every frame would be retried to the limit (see the NO_ACK note at
 * build_inject_rtap). Group-addressed frames stay NO_ACK with the usual
 * copies; nobody ACKs those.
 */
static int ack_unicast = 0;
static uint64_t stats_inject_acked;     /* unicast frames sent expecting an ACK */

/*
 * Stations heard on the AIR (transmitter of an uplink frame to one of our
 * BSSIDs). -U applies only to frames for these: the AP also talks to
 * stations that exist only on the hub (simulated clients), and their
 * frames, injected so the air carries the whole network, would never be
 * ACKed - each would burn ~15 hardware retries and stall the queue.
 */
#define AIR_STA_MAX     128
#define AIR_STA_TTL_MS  60000
struct air_sta_ent {
    uint8_t  mac[6];
    uint64_t seen_ms;
    /* -T rate control (see sta_pick_mcs) */
    int      rssi_x16;          /* EWMA of uplink signal, dBm * 16 */
    int      have_rssi;
    int      mcs;               /* current choice, -1 = none yet */
    int      sig_mcs;           /* what the signal alone allows, -1 = none */
    int      penalty;           /* MCS steps subtracted after failures */
    uint64_t penalty_until;     /* no recovery step before this */
    uint64_t tx_ok, tx_fail;
    /* failure-rate window (see sta_tx_status) */
    uint64_t win_start;
    uint32_t win_ok, win_fail;
    uint32_t fail_run;          /* consecutive failures */
    uint64_t quiet_until;       /* frames queued before a drop: not counted */
    /* rates that just failed: not tried again before bad_until[m] */
    uint64_t bad_until[8];
    uint32_t hold_ms[8];
    /* driver injection station (see drv_sta_path) */
    int      drv_added;         /* registered in the driver */
    uint64_t drv_refresh_ms;    /* last add (re-sent: a chip reset clears it) */
    uint8_t  ampdu_exp;         /* HT cap: max A-MPDU length exponent (0xff ?) */
    uint8_t  ampdu_density;     /* HT cap: min MPDU start spacing (0xff ?) */
    /* downlink Block Ack sessions, AP -> this station, by TID */
    uint8_t  ba_tids;
    uint8_t  ba_win[8];         /* the station's buffer size (ADDBA Response) */
    uint8_t  ba_ta[8][6];       /* the AP address of the session (BAR TA) */
    uint8_t  bar_sent;          /* TIDs with a BAR sent: bar_ssn valid */
    uint16_t bar_ssn[8];
    uint8_t  hole;              /* TIDs with a frame dropped before sending */
    uint16_t hole_ssn[8];       /* ... the SSN a BAR must move the window to */
};
static struct air_sta_ent air_sta[AIR_STA_MAX];

/*
 * Injection stations in the driver (qemu-vwifi drivers/mt76x2u-inject, the
 * patched MT7612U driver): debugfs <phy>/mt76/inject_sta. With -U, each air
 * station is registered there, which gives the frames injected for it a
 * WCID of their own: the card reports their TX status (ACKed or not, after
 * its retries) - stock mt76x2u reports none for injected frames - and
 * aggregates QoS data into A-MPDUs for the TIDs with a Block Ack session.
 * The AP and the station negotiate those sessions themselves (with -a the
 * bridge passes ADDBA through); the bridge reads the outcome from the
 * ADDBA Response and tells the driver. The card answers the station's own
 * aggregates by itself. What the bridge adds is the originator's duty to
 * move the station's reorder window past a frame that will never come: a
 * BlockAckReq when the card gives up on a frame, or when a frame of the
 * session is dropped from the queue here. Found automatically; -g: off.
 */
static char drv_sta_path[300];          /* "" = no such driver */
static int drv_sta_off;                 /* -g */
static uint64_t stats_drv_sta_err, stats_bar_sent, stats_txs_ok, stats_txs_fail;
static uint64_t stats_txs_ampdu_ok;     /* statuses of frames in a BA session */
#define DRV_STA_REFRESH_MS 5000
#define TXQ_BURST          32           /* session frames sent back to back */
/* With a driver injection station a frame holds its send-buffer charge
 * until the chip's TX status comes back (not just until the USB transfer
 * completes), so the in-flight window must cover a status round trip of
 * A-MPDUs: the driver's packet ids (~124 per station) are the real bound. */
#define TXQ_SNDBUF_AGG     (192 * 1024) /* kernel doubles it; set with FORCE */

static int drv_sta_cmd(const char *fmt, ...)
    __attribute__((format(printf, 1, 2)));
static int drv_sta_cmd(const char *fmt, ...)
{
    char line[96];
    va_list ap;
    if (!drv_sta_path[0])
        return -1;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof line, fmt, ap);
    va_end(ap);
    int fd = open(drv_sta_path, O_WRONLY | O_CLOEXEC);
    if (fd < 0 || write(fd, line, (size_t)n) != n) {
        if (stats_drv_sta_err++ < 5)
            fprintf(stderr, "bridge: inject_sta \"%.*s\": %s\n", n - 1, line,
                    strerror(errno));
        if (fd >= 0) close(fd);
        return -1;
    }
    close(fd);
    return 0;
}

#define MAC_FMT "%02x:%02x:%02x:%02x:%02x:%02x"
#define MAC_ARG(m) (m)[0], (m)[1], (m)[2], (m)[3], (m)[4], (m)[5]

/* The station's entry as the driver should have it. */
static void drv_sta_push(struct air_sta_ent *e, uint64_t now)
{
    unsigned win = 64;
    for (int t = 0; t < 8; t++)
        if ((e->ba_tids & (1u << t)) && e->ba_win[t] && e->ba_win[t] < win)
            win = e->ba_win[t];
    if (e->ampdu_exp <= 3 && (8u << e->ampdu_exp) < win)
        win = 8u << e->ampdu_exp;
    unsigned density = e->ampdu_density <= 7 ? e->ampdu_density : 6; /* 8 us */
    if (drv_sta_cmd("add " MAC_FMT " 0x%02x %u %u\n", MAC_ARG(e->mac),
                    e->ba_tids, win - 1, density) == 0)
        e->drv_added = 1;
    e->drv_refresh_ms = now;
}

static void drv_sta_del(struct air_sta_ent *e)
{
    if (e->drv_added)
        drv_sta_cmd("del " MAC_FMT "\n", MAC_ARG(e->mac));
    e->drv_added = 0;
    e->ba_tids = e->bar_sent = e->hole = 0;
}

/* Once a second: register new stations, refresh, drop the gone. */
static void drv_sta_tick(uint64_t now)
{
    static uint64_t last;
    if (!drv_sta_path[0] || now - last < 1000)
        return;
    last = now;
    for (int i = 0; i < AIR_STA_MAX; i++) {
        struct air_sta_ent *e = &air_sta[i];
        if (!e->seen_ms)
            continue;
        if (now - e->seen_ms > AIR_STA_TTL_MS) {
            if (e->drv_added)
                drv_sta_del(e);
            continue;
        }
        if (!e->drv_added || now - e->drv_refresh_ms >= DRV_STA_REFRESH_MS)
            drv_sta_push(e, now);
    }
}

/*
 * MACs that transmit on the hub (the VM AP, VM and simulated clients). An
 * attacker on the air forges frames in their names - aireplay-ng -0 sends
 * station->AP deauths as the victim - and learning such a MAC as an air
 * station would make every frame to that virtual client wait for an ACK
 * nobody on the air sends (15 retries each, for a minute). So a MAC heard
 * on the hub is never an air station.
 */
#define HUB_STA_MAX     256
#define HUB_STA_TTL_MS  300000
static struct { uint8_t mac[6]; uint64_t seen_ms; } hub_sta[HUB_STA_MAX];
static uint64_t stats_forged_ignored;   /* air frames in a hub MAC's name */

/*
 * -T <max>: per-station HT MCS for -U frames. The bridge has two signals:
 * the station's uplink signal strength (every frame it sends), and the
 * radio's TX-status report for every injected frame - mac80211 hands it
 * back to the monitor socket with a radiotap TX_FLAGS field whose FAIL bit
 * means the card's 15 tries were all unanswered. (mt76 reports no retry
 * count, so a frame that needed retries looks the same as a clean one.)
 * The MCS follows the signal with 2 dB of hysteresis upward. Failures
 * lower it only as a rate: over windows of at least RATE_WIN_MS and
 * RATE_WIN_MIN frames, RATE_FAIL_PCT% or more failed costs one step; a
 * run of RATE_FAIL_RUN failures with nothing delivered costs two at once
 * (a station that has gone). One step comes back per RATE_RECOVER_MS
 * without a bad window.
 *
 * It used to be two steps for every single failure, recovering one per
 * 10 s. A walk test with a phone (2026-12-20) showed why that was wrong:
 * about 1 frame in 4,000 fails at any MCS and any signal -- MCS 0 at
 * -42 dBm included -- so slowing down never stops them, and the penalty
 * sat at 5-7 for the whole walk. Back beside the adapter at -30 dBm the
 * phone got half its starting download.
 *
 * Recovery alone made the rate swing at the edge of a rate (a second walk,
 * 30 ft through a wall at -58 dBm): MCS 6-7 failed in bursts, the burst
 * rule took it to 0, and 2 s steps took it straight back up to fail
 * again. So a rate that caused a drop, and every rate above it, is held
 * off for hold_ms (RATE_HOLD_MS, doubling to RATE_HOLD_MAX_MS if it fails
 * again soon after); and for RATE_QUIET_MS after a drop, failures of
 * frames already queued at the old rate are not counted again.
 */
static int rate_max_mcs = -1;
#define RATE_UP_HYST_DB    2
#define RATE_WIN_MS        500
#define RATE_WIN_MIN       20
#define RATE_FAIL_PCT      5
#define RATE_FAIL_RUN      8
#define RATE_RECOVER_MS    2000
#define RATE_QUIET_MS      300
#define RATE_HOLD_MS       5000
#define RATE_HOLD_MAX_MS   40000
static const int rate_thr_dbm[8] = { -128, -82, -79, -75, -72, -68, -65, -62 };

/*
 * -U downlink queue. With hardware retries the radio delivers almost every
 * frame, so TCP keeps it saturated, and a plain FIFO (the kernel's) makes
 * every station wait behind the busiest one's backlog - and a blocking
 * write() stalls the bridge's capture side too, dropping uplink frames.
 * Instead: one bounded queue per receiver address (group frames share one),
 * served round-robin a frame at a time, fed to a deliberately small kernel
 * send buffer with non-blocking writes. Frames older than TXQ_MAX_AGE_MS or
 * pushed out of a full queue are dropped from the head, which is the
 * congestion signal TCP needs.
 */
#define TXQ_N           32       /* distinct receivers queued at once */
#define TXQ_LEN         64       /* frames per receiver */
#define TXQ_MAX_AGE_MS  200
#define TXQ_SNDBUF      24576    /* kernel doubles it: ~20 full frames */
struct txq_ent { uint8_t *buf; uint16_t len, rtap_len; uint64_t t_ms; };
static struct txq {
    uint8_t  ra[6];
    int      used;
    unsigned head, count;
    struct txq_ent ent[TXQ_LEN];
} txqs[TXQ_N];
static unsigned txq_rr;                 /* round-robin cursor */
static unsigned txq_total;              /* frames queued across all queues */
static uint64_t stats_txq_drop_full, stats_txq_drop_age, stats_txq_drop_noq;
static uint64_t stats_txq_eagain;

/* -R <mbps>: fixed injected-downlink rate, in radiotap 500 kbps units.
 * 0 (default) = "auto": reproduce the rate the VM chose (the medium header's
 * rate_code), floored at 6 Mbps. Without a rate in the radiotap header the
 * mt76 monitor path transmits at the band's lowest basic rate (~1 Mbps in
 * 2.4 GHz), which caps downlink throughput hard. Note there is no rate
 * fallback on NO_ACK injection, so a fixed rate too high for the link SNR
 * just raises loss -- sweep to find the desense wall (24-36 Mbps is typical). */
static int inject_rate_rt;   /* 0 = auto/echo medium rate_code */

/* Injection rate mode (ath9k_htc and stock mt76 ignore the requested rate and
 * transmit at ~1 Mbps; a Realtek rtl88xxau honors these, and so does mt7921u
 * with qemu-vwifi drivers/mt76-rate-inject):
 *   inject_mcs >= 0  : -M, inject HT MCS <n> (TX_FLAGS + MCS radiotap)
 *   inject_rateless  : -R 0, inject with NO rate field so the driver picks
 *                      (rtl88xxau w/ rtw_monitor_disable_1m=1 => HT-MCS7/VHT-MCS9)
 *   otherwise        : legacy RATE (inject_rate_rt or the echoed medium rate) */
static int inject_mcs = -1;
static int inject_rateless;

/* Raise the interface MTU this high at startup so a full-size downlink
 * frame can be injected without EMSGSIZE ("Message too long"): radiotap +
 * 802.11 header + the largest A-MSDU (7935 bytes). An HT AP whose driver
 * builds A-MSDUs (mac80211 does so with or without a Block Ack session,
 * e.g. on mt76) sends 3-4 KB frames; an MTU of 2400 drops every one of
 * them and the downlink dies. Monitor interfaces created as such have no
 * MTU cap; one switched to monitor keeps the 2304 cap, hence the list. */
#define INJECT_MTU  8100

/* CLI configuration */
static const char *hub_path;
static const char *ifname;
static int         channel_num;       /* raw -c value */
static const char *bw_str = "HT20";  /* -w value */
static int         center2_mhz;      /* -s value (VHT80+80 only) */
static char        node_id[64];      /* -n value or "phys-<ifname>" */
static int         verbose;

/* Channel/bandwidth state (filled by compute_channel_config) */
static struct {
    uint16_t channel_freq;      /* primary channel center freq MHz */
    uint16_t channel_flags;
    uint16_t channel_bond_freq; /* HT40 secondary freq, else 0 */
    uint16_t center_freq1;      /* VHT/HE primary segment center */
    uint16_t center_freq2;      /* VHT80+80 secondary segment center */
    uint16_t freq_lo;           /* lowest 20MHz channel in BW range */
    uint16_t freq_hi;           /* highest 20MHz channel in BW range */
} chan_cfg;

/* Statistics. Cumulative since start; the periodic reporter (-S) prints
 * per-interval deltas so you can see live fps/throughput and, crucially,
 * whether injects are being dropped by the driver's monitor TX queue
 * (EAGAIN/ENOBUFS) -- an otherwise-silent downlink loss. */
static uint64_t stats_hub_to_phys;      /* frames injected OK (per source frame) */
static uint64_t stats_phys_to_hub;      /* frames forwarded to the hub */
static uint64_t stats_echoes;           /* own injects suppressed on capture */
static uint64_t stats_hp_bytes;         /* hub->phys GOODPUT bytes (unique frames) */
static uint64_t stats_hp_air_bytes;     /* hub->phys ON-AIR bytes (incl -r/-D copies) */
static uint64_t stats_ph_bytes;         /* bytes forwarded (phys->hub) */
static uint64_t stats_inject_writes;    /* write() calls incl. -r copies */
static uint64_t stats_drop_enobufs;     /* injects dropped: driver TX queue full */
static uint64_t stats_drop_eagain;      /* injects dropped: socket would block */
static uint64_t stats_drop_err;         /* injects dropped: other write() error */
static uint64_t stats_ba_forwarded;     /* -K: BlockAcks forwarded to the hub */
static uint64_t stats_hub_ba_dropped;   /* BlockAcks from the hub, not injected */
static uint64_t stats_ph_ampdu;         /* A-MPDU subframes heard on the air */
static uint64_t stats_cap_drops;        /* kernel drops on the capture socket */
static int is_blockack_frame(const uint8_t *frame, size_t frame_len);
static uint64_t stats_addba_blocked;
static uint64_t stats_addba_declined;   /* ADDBA Requests answered "declined" */    /* A-MPDU (ADDBA/DELBA) frames dropped */

static int stats_interval;              /* -S <sec>: periodic report (0 = off) */
static volatile sig_atomic_t stats_dump_now;  /* set by SIGUSR1 */

/* ================================================================
 *  Signal handler
 * ================================================================ */

static void sig_handler(int sig)
{
    (void)sig;
    g_running = 0;
}

static void sigusr1_handler(int sig)
{
    (void)sig;
    stats_dump_now = 1;
}

/* Print a one-line throughput report: per-interval deltas plus cumulative
 * totals. Called on the -S timer and on SIGUSR1. `elapsed_ms` is the wall
 * time since the previous report (0 => print cumulative only, no rates). */
static uint64_t now_ms(void);

static void stats_report(double elapsed_ms)
{
    static uint64_t p_hp, p_ph, p_hpb, p_hpab, p_phb, p_deno, p_deag, p_derr, p_echo, p_ba;

    uint64_t d_hp   = stats_hub_to_phys   - p_hp;
    uint64_t d_ph   = stats_phys_to_hub   - p_ph;
    uint64_t d_hpb  = stats_hp_bytes      - p_hpb;
    uint64_t d_hpab = stats_hp_air_bytes  - p_hpab;
    uint64_t d_phb  = stats_ph_bytes      - p_phb;
    uint64_t d_deno = stats_drop_enobufs  - p_deno;
    uint64_t d_deag = stats_drop_eagain   - p_deag;
    uint64_t d_derr = stats_drop_err      - p_derr;
    uint64_t d_echo = stats_echoes        - p_echo;

    if (elapsed_ms > 0) {
        double s = elapsed_ms / 1000.0;
        double good = (d_hpb * 8.0) / (s * 1e6);
        double air  = (d_hpab * 8.0) / (s * 1e6);
        char airbuf[32] = "";
        /* Only show the on-air figure when copies make it differ from goodput. */
        if (d_hpab > d_hpb)
            snprintf(airbuf, sizeof airbuf, " (air %.2f)", air);
        fprintf(stderr,
            "bridge: stats %.1fs | hub->phys %.0f fps %.2f Mbps%s "
            "drop(enobufs=%llu eagain=%llu err=%llu) | "
            "phys->hub %.0f fps %.2f Mbps | echoes %llu | ba=%llu addba-blk=%llu "
            "declined=%llu hub-ba-drop=%llu air-ampdu=%llu\n",
            s,
            d_hp / s, good, airbuf,
            (unsigned long long)d_deno, (unsigned long long)d_deag,
            (unsigned long long)d_derr,
            d_ph / s, (d_phb * 8.0) / (s * 1e6),
            (unsigned long long)d_echo,
            (unsigned long long)(stats_ba_forwarded - p_ba),
            (unsigned long long)stats_addba_blocked,
            (unsigned long long)stats_addba_declined,
            (unsigned long long)stats_hub_ba_dropped,
            (unsigned long long)stats_ph_ampdu);
    } else {
        fprintf(stderr,
            "bridge: stats (cumulative) | hub->phys %llu frames %llu bytes "
            "drop(enobufs=%llu eagain=%llu err=%llu) | phys->hub %llu frames "
            "%llu bytes | echoes %llu | ba=%llu addba-blk=%llu\n",
            (unsigned long long)stats_hub_to_phys,
            (unsigned long long)stats_hp_bytes,
            (unsigned long long)stats_drop_enobufs,
            (unsigned long long)stats_drop_eagain,
            (unsigned long long)stats_drop_err,
            (unsigned long long)stats_phys_to_hub,
            (unsigned long long)stats_ph_bytes,
            (unsigned long long)stats_echoes,
            (unsigned long long)stats_ba_forwarded,
            (unsigned long long)stats_addba_blocked);
    }

    {
        struct tpacket_stats ps;
        socklen_t pl = sizeof ps;
        int cfd = cap_fd >= 0 ? cap_fd : raw_fd;
        if (cfd >= 0 && getsockopt(cfd, SOL_PACKET, PACKET_STATISTICS, &ps, &pl) == 0)
            stats_cap_drops += ps.tp_drops;     /* reading resets them */
        if (stats_cap_drops)
            fprintf(stderr, "bridge: capture socket drops (cumulative) %llu\n",
                    (unsigned long long)stats_cap_drops);
    }
    if (ack_unicast)
        fprintf(stderr, "bridge: txq (cumulative) | queued now %u | acked-unicast "
                "%llu | dropped full=%llu age=%llu noq=%llu | waits %llu | "
                "forged-as-virtual %llu\n",
                txq_total, (unsigned long long)stats_inject_acked,
                (unsigned long long)stats_txq_drop_full,
                (unsigned long long)stats_txq_drop_age,
                (unsigned long long)stats_txq_drop_noq,
                (unsigned long long)stats_txq_eagain,
                (unsigned long long)stats_forged_ignored);
    if (drv_sta_path[0])
        fprintf(stderr, "bridge: driver stations (cumulative) | tx status ok %llu "
                "failed %llu (in BA sessions ok %llu) | BAR %llu | errors %llu\n",
                (unsigned long long)stats_txs_ok,
                (unsigned long long)stats_txs_fail,
                (unsigned long long)stats_txs_ampdu_ok,
                (unsigned long long)stats_bar_sent,
                (unsigned long long)stats_drv_sta_err);
    if (ack_unicast) {
        uint64_t now = now_ms();
        for (int i = 0; i < AIR_STA_MAX; i++) {
            struct air_sta_ent *e = &air_sta[i];
            if (!e->seen_ms || now - e->seen_ms > AIR_STA_TTL_MS)
                continue;
            fprintf(stderr, "bridge: station %02x:%02x:%02x:%02x:%02x:%02x | "
                    "signal %d dBm | MCS %d (penalty %d) | tx ok %llu failed %llu"
                    " | BA TIDs 0x%02x\n",
                    e->mac[0], e->mac[1], e->mac[2], e->mac[3], e->mac[4], e->mac[5],
                    e->have_rssi ? e->rssi_x16 / 16 : 0, e->mcs, e->penalty,
                    (unsigned long long)e->tx_ok, (unsigned long long)e->tx_fail,
                    e->ba_tids);
        }
    }

    p_hp = stats_hub_to_phys; p_ph = stats_phys_to_hub;
    p_hpb = stats_hp_bytes;   p_hpab = stats_hp_air_bytes; p_phb = stats_ph_bytes;
    p_deno = stats_drop_enobufs; p_deag = stats_drop_eagain;
    p_derr = stats_drop_err;  p_echo = stats_echoes; p_ba = stats_ba_forwarded;
}

/* ================================================================
 *  Step 2: channel/frequency helpers
 * ================================================================ */

/*
 * Convert a WiFi channel number to center frequency in MHz.
 * Returns 0 on invalid channel.
 */
static uint16_t channel_to_freq(int ch)
{
    /* 2.4 GHz band */
    if (ch >= 1 && ch <= 13)
        return 2407 + ch * 5;
    if (ch == 14)
        return 2484;

    /* 5 GHz band */
    if (ch >= 36 && ch <= 165 && (ch % 4) == 0)
        return 5000 + ch * 5;
    /* Odd 5 GHz channels (e.g. 169) */
    if (ch > 14 && ch <= 200)
        return 5000 + ch * 5;

    return 0;
}

/*
 * VHT 80 MHz channel blocks in 5 GHz.
 * Each row: {lowest_ch, highest_ch, center_freq_mhz}
 */
static const struct {
    uint16_t lo_freq;   /* lowest 20MHz channel center */
    uint16_t hi_freq;   /* highest 20MHz channel center */
    uint16_t center;    /* 80MHz block center freq */
} vht80_blocks[] = {
    { 5180, 5240, 5210 },  /* ch 36-48  */
    { 5260, 5320, 5290 },  /* ch 52-64  */
    { 5500, 5560, 5530 },  /* ch 100-112 */
    { 5580, 5640, 5610 },  /* ch 116-128 */
    { 5660, 5720, 5690 },  /* ch 132-144 */
    { 5745, 5805, 5775 },  /* ch 149-161 */
};
#define NUM_VHT80_BLOCKS (sizeof(vht80_blocks) / sizeof(vht80_blocks[0]))

/*
 * Find the VHT80 block index that contains freq.
 * Returns -1 if not found.
 */
static int find_vht80_block(uint16_t freq)
{
    for (size_t i = 0; i < NUM_VHT80_BLOCKS; i++) {
        if (freq >= vht80_blocks[i].lo_freq &&
            freq <= vht80_blocks[i].hi_freq)
            return (int)i;
    }
    return -1;
}

/*
 * Compute channel configuration from CLI args.
 * Fills chan_cfg with freq, flags, bond freq, center freqs, and
 * the acceptance range [freq_lo, freq_hi].
 * Returns 0 on success, -1 on error.
 */
static int compute_channel_config(void)
{
    uint16_t freq;
    uint16_t band_flag;

    /* Resolve channel to frequency */
    if (channel_num > 200) {
        freq = (uint16_t)channel_num;
    } else {
        freq = channel_to_freq(channel_num);
        if (freq == 0) {
            fprintf(stderr, "bridge: unknown channel number %d\n",
                    channel_num);
            return -1;
        }
    }

    chan_cfg.channel_freq = freq;
    band_flag = (freq < 5000) ? VWIFI_CHAN_FLAG_2GHZ : VWIFI_CHAN_FLAG_5GHZ;

    /* Default: single 20 MHz channel */
    chan_cfg.freq_lo = freq;
    chan_cfg.freq_hi = freq;
    chan_cfg.channel_bond_freq = 0;
    chan_cfg.center_freq1 = 0;
    chan_cfg.center_freq2 = 0;

    if (strcmp(bw_str, "HT20") == 0) {
        chan_cfg.channel_flags = band_flag | VWIFI_CHAN_FLAG_HT20;

    } else if (strcmp(bw_str, "HT40+") == 0) {
        chan_cfg.channel_flags = band_flag | VWIFI_CHAN_FLAG_HT40PLUS;
        chan_cfg.channel_bond_freq = freq + 20;
        chan_cfg.freq_hi = freq + 20;

    } else if (strcmp(bw_str, "HT40-") == 0) {
        chan_cfg.channel_flags = band_flag | VWIFI_CHAN_FLAG_HT40MINUS;
        chan_cfg.channel_bond_freq = freq - 20;
        chan_cfg.freq_lo = freq - 20;

    } else if (strcmp(bw_str, "VHT80") == 0) {
        int blk = find_vht80_block(freq);
        if (blk < 0) {
            fprintf(stderr, "bridge: freq %u MHz not in any 80MHz block\n",
                    freq);
            return -1;
        }
        chan_cfg.channel_flags = band_flag | VWIFI_CHAN_FLAG_VHT80;
        chan_cfg.center_freq1 = vht80_blocks[blk].center;
        chan_cfg.freq_lo = vht80_blocks[blk].lo_freq;
        chan_cfg.freq_hi = vht80_blocks[blk].hi_freq;

    } else if (strcmp(bw_str, "VHT160") == 0) {
        int blk = find_vht80_block(freq);
        if (blk < 0 || blk + 1 >= (int)NUM_VHT80_BLOCKS) {
            fprintf(stderr, "bridge: freq %u MHz not in a valid 160MHz block\n",
                    freq);
            return -1;
        }
        /* 160 MHz = two adjacent 80 MHz blocks */
        int blk2 = blk + 1;
        /* Verify the blocks are truly adjacent (no gap) */
        if (vht80_blocks[blk2].lo_freq - vht80_blocks[blk].hi_freq > 20) {
            fprintf(stderr,
                "bridge: freq %u MHz: adjacent 80MHz blocks are not contiguous\n",
                freq);
            return -1;
        }
        chan_cfg.channel_flags = band_flag | VWIFI_CHAN_FLAG_VHT160;
        chan_cfg.center_freq1 =
            (vht80_blocks[blk].center + vht80_blocks[blk2].center) / 2;
        chan_cfg.freq_lo = vht80_blocks[blk].lo_freq;
        chan_cfg.freq_hi = vht80_blocks[blk2].hi_freq;

    } else if (strcmp(bw_str, "VHT80+80") == 0) {
        int blk1 = find_vht80_block(freq);
        if (blk1 < 0) {
            fprintf(stderr, "bridge: freq %u MHz not in any 80MHz block\n",
                    freq);
            return -1;
        }
        if (center2_mhz == 0) {
            fprintf(stderr,
                "bridge: VHT80+80 requires -s <center2_mhz>\n");
            return -1;
        }
        /* Find the second 80 MHz block by its center freq */
        int blk2 = -1;
        for (size_t i = 0; i < NUM_VHT80_BLOCKS; i++) {
            if (vht80_blocks[i].center == (uint16_t)center2_mhz) {
                blk2 = (int)i;
                break;
            }
        }
        if (blk2 < 0) {
            fprintf(stderr,
                "bridge: -s %d does not match any 80MHz block center\n",
                center2_mhz);
            return -1;
        }
        chan_cfg.channel_flags = band_flag | VWIFI_CHAN_FLAG_VHT80_80;
        chan_cfg.center_freq1 = vht80_blocks[blk1].center;
        chan_cfg.center_freq2 = (uint16_t)center2_mhz;
        /* Acceptance range covers both blocks */
        chan_cfg.freq_lo = vht80_blocks[blk1].lo_freq < vht80_blocks[blk2].lo_freq
                        ? vht80_blocks[blk1].lo_freq : vht80_blocks[blk2].lo_freq;
        chan_cfg.freq_hi = vht80_blocks[blk1].hi_freq > vht80_blocks[blk2].hi_freq
                        ? vht80_blocks[blk1].hi_freq : vht80_blocks[blk2].hi_freq;

    } else {
        fprintf(stderr, "bridge: unknown bandwidth mode: %s\n", bw_str);
        fprintf(stderr, "bridge: valid: HT20, HT40+, HT40-, VHT80, VHT160, VHT80+80\n");
        return -1;
    }

    return 0;
}

/* ================================================================
 *  Step 3: rate mapping helpers
 * ================================================================ */

/* Radiotap uses 500 kbps units; the vwifi medium protocol uses the
 * legacy PLCP rate codes from vwifi.h. This table maps between the
 * two in both directions: the receive path (radiotap -> medium) via
 * rt_rate_to_code(), and the injection path (medium -> radiotap) via
 * code_to_rt_rate(), which lets the downlink honor the rate the VM
 * actually chose instead of the mt76 monitor default (~1 Mbps). */
static const struct {
    uint8_t rt_rate;        /* radiotap 500kbps units */
    uint8_t code;           /* medium PLCP rate code */
} rate_map[] = {
    {   2, 0x1B },  /*  1   Mbps CCK  */
    {   4, 0x1A },  /*  2   Mbps CCK  */
    {  11, 0x19 },  /*  5.5 Mbps CCK  */
    {  22, 0x18 },  /* 11   Mbps CCK  */
    {  12, 0x0B },  /*  6   Mbps OFDM */
    {  18, 0x0F },  /*  9   Mbps OFDM */
    {  24, 0x0A },  /* 12   Mbps OFDM */
    {  36, 0x0E },  /* 18   Mbps OFDM */
    {  48, 0x09 },  /* 24   Mbps OFDM */
    {  72, 0x0D },  /* 36   Mbps OFDM */
    {  96, 0x08 },  /* 48   Mbps OFDM */
    { 108, 0x0C },  /* 54   Mbps OFDM */
};
#define NUM_RATES (sizeof(rate_map) / sizeof(rate_map[0]))

/* Convert a radiotap rate (500 kbps units) to a vwifi medium rate code. */
static uint8_t rt_rate_to_code(uint8_t rt)
{
    for (size_t i = 0; i < NUM_RATES; i++) {
        if (rate_map[i].rt_rate == rt)
            return rate_map[i].code;
    }
    return VWIFI_DEFAULT_RATE;  /* 6 Mbps OFDM */
}

/* Convert a vwifi medium rate code to a radiotap rate (500 kbps units).
 * Used on the inject path to reproduce the VM's chosen TX rate over the
 * air. Falls back to 6 Mbps OFDM (rt 12) for an unknown/zero code so the
 * downlink never drops to the ~1 Mbps monitor default. */
#define INJECT_RATE_FLOOR_RT 12   /* 6 Mbps OFDM */
static uint8_t code_to_rt_rate(uint8_t code)
{
    for (size_t i = 0; i < NUM_RATES; i++) {
        if (rate_map[i].code == code)
            return rate_map[i].rt_rate;
    }
    return INJECT_RATE_FLOOR_RT;
}

/* ================================================================
 *  Step 4: echo suppression
 *
 *  When we inject a frame via monitor mode, the radio captures it
 *  back. We use an FNV-1a hash ring buffer (frame_hash) to detect and suppress
 *  these echoes.
 * ================================================================ */

#define ECHO_RING_SIZE  1024
#define ECHO_EXPIRE_MS  100
/* With a separate capture radio (-C) every injected copy comes back over
 * the air, later and more than once: keep entries for the whole window. */
#define ECHO_EXPIRE_SPLIT_MS 500

struct echo_entry {
    uint32_t hash;
    uint16_t frame_len;
    uint64_t timestamp_ms;
};

static struct echo_entry echo_ring[ECHO_RING_SIZE];
static int echo_ring_head;

static uint64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000 + (uint64_t)ts.tv_nsec / 1000000;
}

/* True if (addr & mask) == (key & mask) -- the same match the hardware
 * bssidmask uses. Lets the relevance filter accept a prefix-aligned set. */
static void air_sta_seen(const uint8_t *mac, uint64_t now, int have_sig,
                         int sig_dbm)
{
    int free_i = -1, oldest_i = 0;
    for (int i = 0; i < AIR_STA_MAX; i++) {
        if (air_sta[i].seen_ms && memcmp(air_sta[i].mac, mac, 6) == 0) {
            if (now - air_sta[i].seen_ms > AIR_STA_TTL_MS) {   /* came back */
                air_sta[i].ba_tids = air_sta[i].bar_sent = air_sta[i].hole = 0;
                air_sta[i].have_rssi = 0;
                air_sta[i].penalty = 0;
                air_sta[i].sig_mcs = -1;
                air_sta[i].win_start = 0;
                air_sta[i].win_ok = air_sta[i].win_fail = 0;
                air_sta[i].fail_run = 0;
                air_sta[i].quiet_until = 0;
                memset(air_sta[i].bad_until, 0, sizeof(air_sta[i].bad_until));
                memset(air_sta[i].hold_ms, 0, sizeof(air_sta[i].hold_ms));
            }
            air_sta[i].seen_ms = now;
            if (have_sig && sig_dbm < 0 && sig_dbm > -110) {
                if (!air_sta[i].have_rssi)
                    air_sta[i].rssi_x16 = sig_dbm * 16;
                else   /* EWMA, weight 1/8 */
                    air_sta[i].rssi_x16 += (sig_dbm * 16 - air_sta[i].rssi_x16) / 8;
                air_sta[i].have_rssi = 1;
            }
            return;
        }
        if (!air_sta[i].seen_ms || now - air_sta[i].seen_ms > AIR_STA_TTL_MS) {
            if (free_i < 0) free_i = i;
        } else if (air_sta[i].seen_ms < air_sta[oldest_i].seen_ms) {
            oldest_i = i;
        }
    }
    int k = free_i >= 0 ? free_i : oldest_i;
    drv_sta_del(&air_sta[k]);           /* the entry it replaces */
    memset(&air_sta[k], 0, sizeof(air_sta[k]));
    memcpy(air_sta[k].mac, mac, 6);
    air_sta[k].ampdu_exp = air_sta[k].ampdu_density = 0xff;
    air_sta[k].seen_ms = now;
    air_sta[k].mcs = -1;
    air_sta[k].sig_mcs = -1;
    if (have_sig && sig_dbm < 0 && sig_dbm > -110) {
        air_sta[k].rssi_x16 = sig_dbm * 16;
        air_sta[k].have_rssi = 1;
    }
    if (ack_unicast)
        fprintf(stderr, "bridge: air station %02x:%02x:%02x:%02x:%02x:%02x: "
                "unicast to it now expects an ACK\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static struct air_sta_ent *air_sta_find(const uint8_t *mac, uint64_t now)
{
    for (int i = 0; i < AIR_STA_MAX; i++)
        if (air_sta[i].seen_ms && now - air_sta[i].seen_ms <= AIR_STA_TTL_MS &&
            memcmp(air_sta[i].mac, mac, 6) == 0)
            return &air_sta[i];
    return NULL;
}

static int hub_sta_known(const uint8_t *mac, uint64_t now)
{
    for (int i = 0; i < HUB_STA_MAX; i++)
        if (hub_sta[i].seen_ms && now - hub_sta[i].seen_ms <= HUB_STA_TTL_MS &&
            memcmp(hub_sta[i].mac, mac, 6) == 0)
            return 1;
    return 0;
}

static void hub_sta_seen(const uint8_t *mac, uint64_t now)
{
    int free_i = -1, oldest_i = 0;
    for (int i = 0; i < HUB_STA_MAX; i++) {
        if (hub_sta[i].seen_ms && memcmp(hub_sta[i].mac, mac, 6) == 0) {
            hub_sta[i].seen_ms = now;
            return;
        }
        if (!hub_sta[i].seen_ms || now - hub_sta[i].seen_ms > HUB_STA_TTL_MS) {
            if (free_i < 0) free_i = i;
        } else if (hub_sta[i].seen_ms < hub_sta[oldest_i].seen_ms) {
            oldest_i = i;
        }
    }
    int k = free_i >= 0 ? free_i : oldest_i;
    memcpy(hub_sta[k].mac, mac, 6);
    hub_sta[k].seen_ms = now;
    /* learned as an air station from forged frames earlier? forget it */
    struct air_sta_ent *e = air_sta_find(mac, now);
    if (e) {
        fprintf(stderr, "bridge: %02x:%02x:%02x:%02x:%02x:%02x transmits on the "
                "hub: not an air station\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        e->seen_ms = 0;
    }
}

/* Choose (and remember) the MCS for frames to station e. */
static int sta_pick_mcs(struct air_sta_ent *e, uint64_t now)
{
    if (e->penalty && now >= e->penalty_until) {     /* recover a step */
        e->penalty--;
        e->penalty_until = now + RATE_RECOVER_MS;
    }
    if (!e->have_rssi)
        return inject_mcs < rate_max_mcs ? inject_mcs : rate_max_mcs;

    int rssi = e->rssi_x16 / 16;
    int target = 0;
    for (int m = 7; m > 0; m--)
        if (rssi >= rate_thr_dbm[m]) { target = m; break; }
    /* hysteresis: going up needs a margin over that MCS's threshold */
    if (e->sig_mcs >= 0 && target > e->sig_mcs) {
        int m = target;
        while (m > e->sig_mcs && rssi < rate_thr_dbm[m] + RATE_UP_HYST_DB)
            m--;
        target = m;
    }
    e->sig_mcs = target;
    int mcs = target - e->penalty;
    if (mcs < 0) mcs = 0;
    if (mcs > rate_max_mcs) mcs = rate_max_mcs;
    while (mcs > 0 && now < e->bad_until[mcs])       /* just failed there */
        mcs--;
    if (mcs != e->mcs) {
        fprintf(stderr, "bridge: rate %02x:%02x:%02x:%02x:%02x:%02x: MCS %d -> %d "
                "(signal %d dBm, penalty %d)\n",
                e->mac[0], e->mac[1], e->mac[2], e->mac[3], e->mac[4], e->mac[5],
                e->mcs, mcs, rssi, e->penalty);
        e->mcs = mcs;
        /* a window measures one rate: "clean at m" must mean at m */
        e->win_ok = e->win_fail = 0;
        e->win_start = now;
    }
    return mcs;
}

/* TX-status report for a frame we injected to station ra. */
static void sta_tx_status(const uint8_t *ra, int failed, uint64_t now)
{
    struct air_sta_ent *e = air_sta_find(ra, now);
    if (!e)
        return;
    if (failed) {
        e->tx_fail++;
        e->win_fail++;
        e->fail_run++;
    } else {
        e->tx_ok++;
        e->win_ok++;
        e->fail_run = 0;
    }
    if (rate_max_mcs < 0)
        return;
    if (now < e->quiet_until) {      /* sent at the old rate: already judged */
        e->fail_run = 0;
        return;
    }
    if (!e->win_start)
        e->win_start = now;

    int bump = 0;
    if (e->fail_run >= RATE_FAIL_RUN) {          /* nothing is getting through */
        bump = 2;
        e->fail_run = 0;
    } else {
        uint32_t n = e->win_ok + e->win_fail;
        if (now - e->win_start < RATE_WIN_MS || n < RATE_WIN_MIN)
            return;                              /* window still open */
        if (e->win_fail * 100 >= n * RATE_FAIL_PCT)
            bump = 1;
    }
    uint32_t n = e->win_ok + e->win_fail;
    e->win_ok = e->win_fail = 0;
    e->win_start = now;
    int m = e->mcs;
    if (m < 0 || m > 7)
        return;
    if (!bump) {
        if (n >= RATE_WIN_MIN)                /* a clean window at m */
            e->hold_ms[m] = 0;
        return;
    }
    e->penalty = e->penalty + bump > 7 ? 7 : e->penalty + bump;
    e->penalty_until = now + RATE_RECOVER_MS;
    e->quiet_until = now + RATE_QUIET_MS;
    e->fail_run = 0;
    /* hold this rate and those above it; a repeat soon after doubles it */
    uint32_t h = e->hold_ms[m];
    if (!h || now > e->bad_until[m] + 2 * (uint64_t)h)
        h = RATE_HOLD_MS;
    else
        h = 2 * h > RATE_HOLD_MAX_MS ? RATE_HOLD_MAX_MS : 2 * h;
    e->hold_ms[m] = h;
    for (int k = m; k < 8; k++)
        if (e->bad_until[k] < now + h)
            e->bad_until[k] = now + h;
}

static int addr_in_range(const uint8_t *addr, const uint8_t *key,
                         const uint8_t *mask)
{
    for (int i = 0; i < 6; i++)
        if ((addr[i] & mask[i]) != (key[i] & mask[i]))
            return 0;
    return 1;
}

/* Hash a frame with the FC retry bit masked: injected copies 2+ carry it,
 * and must still match the recorded original. Fields the inject radio
 * rewrites (timestamp, sequence number) are left out too. */
static uint32_t frame_hash(const uint8_t *frame, size_t len)
{
    uint32_t h = 0x811C9DC5;
    /* Beacon (0x80) / probe response (0x50): the radio stamps its own TSF
     * into the 8-byte timestamp at TX, so the echo differs there. */
    int tsf = len >= 32 && (frame[0] == 0x80 || frame[0] == 0x50);
    /* Sequence control (bytes 22-23, mgmt/data): rtl88xxau assigns its own
     * sequence number to every injected frame. */
    int seq = len >= 24 && ((frame[0] >> 2) & 0x3) != 1;
    for (size_t i = 0; i < len; i++) {
        if (tsf && i >= 24 && i < 32)
            continue;
        if (seq && (i == 22 || i == 23))
            continue;
        h ^= (i == 1) ? (uint8_t)(frame[i] & ~0x08) : frame[i];
        h *= 0x01000193;
    }
    return h;
}

/*
 * Record a frame hash before injection (hub->phys path).
 * Called just before writing to the raw socket so we can
 * recognise the echo when it comes back.
 */
static void echo_record(const uint8_t *frame, size_t len)
{
    struct echo_entry *e = &echo_ring[echo_ring_head];
    e->hash = frame_hash(frame, len);
    e->frame_len = (uint16_t)len;
    e->timestamp_ms = now_ms();
    echo_ring_head = (echo_ring_head + 1) % ECHO_RING_SIZE;
}

/*
 * Check if a captured frame is an echo of something we injected.
 * Returns 1 (echo, should drop) or 0 (genuine capture, forward).
 */
static int echo_check(const uint8_t *frame, size_t len)
{
    uint32_t h = frame_hash(frame, len);
    uint64_t now = now_ms();
    uint64_t expire = cap_ifname ? ECHO_EXPIRE_SPLIT_MS : ECHO_EXPIRE_MS;

    for (int i = 0; i < ECHO_RING_SIZE; i++) {
        struct echo_entry *e = &echo_ring[i];
        if (e->hash == h &&
            e->frame_len == (uint16_t)len &&
            (now - e->timestamp_ms) < expire) {
            /* Match. Single radio: one echo per inject, so retire the
             * entry. Split capture: every copy echoes, so keep it. */
            if (!cap_ifname)
                memset(e, 0, sizeof(*e));
            return 1;
        }
    }
    return 0;
}

/* ================================================================
 *  Step 5: hub connection + hello
 * ================================================================ */

/* VWIFI_HELLO_MAGIC comes from the shared abi/vwifi.h. */
#define HELLO_MAGIC VWIFI_HELLO_MAGIC

/*
 * Write all bytes to fd, retrying on EINTR.
 * Returns 0 on success, -1 on error.
 */
static int write_all(int fd, const void *buf, size_t len)
{
    const uint8_t *p = buf;
    size_t done = 0;
    while (done < len) {
        ssize_t n = write(fd, p + done, len - done);
        if (n < 0) {
            if (errno == EINTR)
                continue;
            return -1;
        }
        done += n;
    }
    return 0;
}

/*
 * Connect to the hub's Unix domain socket.
 * Returns fd on success, -1 on failure.
 */
static int connect_hub(const char *path)
{
    int fd;
    struct sockaddr_un addr;

    fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) {
        perror("bridge: socket(AF_UNIX)");
        return -1;
    }

    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", path);

    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        fprintf(stderr, "bridge: connect(%s): %s\n", path, strerror(errno));
        close(fd);
        return -1;
    }

    return fd;
}

/*
 * Send the hello/registration message to the hub.
 * Format: [uint32_t len (net order)][uint32_t HELLO_MAGIC][node_id\0][flags]
 *
 * The trailing flags byte announces this peer as a physical radio so the
 * hub exempts its links from the simulated propagation model -- real RF
 * is the only thing that should drop or attenuate these frames.
 */
static int send_hello(int fd, const char *id)
{
    size_t id_len = strlen(id) + 1;  /* include null terminator */
    uint32_t payload_len = 4 + id_len + 1;  /* + flags byte */
    uint32_t len_be = htonl(payload_len);
    uint32_t magic = HELLO_MAGIC;

    uint8_t buf[4 + 4 + 64 + 1];
    if (4 + payload_len > sizeof(buf)) {
        fprintf(stderr, "bridge: node_id too long\n");
        return -1;
    }

    memcpy(buf, &len_be, 4);
    memcpy(buf + 4, &magic, 4);
    memcpy(buf + 8, id, id_len);
    buf[8 + id_len] = VWIFI_HELLO_FLAG_PHYSICAL;

    if (write_all(fd, buf, 4 + payload_len) < 0) {
        fprintf(stderr, "bridge: send_hello: %s\n", strerror(errno));
        return -1;
    }

    return 0;
}

/* ================================================================
 *  Step 6: physical interface setup (AF_PACKET raw socket)
 * ================================================================ */

#define ARPHRD_IEEE80211_RADIOTAP 803

/*
 * Verify the interface is in monitor mode by reading its type
 * from sysfs.  Returns 0 if OK, -1 on error.
 */
static int check_monitor_mode(const char *iface)
{
    char path[256];
    FILE *fp;
    int type = -1;

    snprintf(path, sizeof(path), "/sys/class/net/%s/type", iface);
    fp = fopen(path, "r");
    if (!fp) {
        fprintf(stderr, "bridge: cannot read %s: %s\n",
                path, strerror(errno));
        fprintf(stderr, "bridge: does interface %s exist?\n", iface);
        return -1;
    }
    if (fscanf(fp, "%d", &type) != 1)
        type = -1;
    fclose(fp);

    if (type != ARPHRD_IEEE80211_RADIOTAP) {
        fprintf(stderr,
            "Error: %s is not in monitor mode (type=%d, expected %d)\n"
            "Fix: sudo ip link set %s down && "
            "sudo iw dev %s set type monitor && "
            "sudo ip link set %s up\n",
            iface, type, ARPHRD_IEEE80211_RADIOTAP,
            iface, iface, iface);
        return -1;
    }

    return 0;
}

/*
 * Open an AF_PACKET raw socket bound to the given interface.
 * Returns fd on success, -1 on failure.
 */
static int open_raw_socket(const char *iface)
{
    int fd;
    unsigned int ifindex;
    struct sockaddr_ll sll;

    ifindex = if_nametoindex(iface);
    if (ifindex == 0) {
        fprintf(stderr, "bridge: interface %s not found: %s\n",
                iface, strerror(errno));
        return -1;
    }

    fd = socket(AF_PACKET, SOCK_RAW, htons(ETH_P_ALL));
    if (fd < 0) {
        perror("bridge: socket(AF_PACKET)");
        return -1;
    }

    memset(&sll, 0, sizeof(sll));
    sll.sll_family   = AF_PACKET;
    sll.sll_protocol = htons(ETH_P_ALL);
    sll.sll_ifindex  = (int)ifindex;

    if (bind(fd, (struct sockaddr *)&sll, sizeof(sll)) < 0) {
        perror("bridge: bind(AF_PACKET)");
        close(fd);
        return -1;
    }

    if (ack_unicast) {
        /* Keep the kernel/driver queue short so the bridge's per-station
         * queues decide the order (see TXQ_*), and give the capture side
         * room for uplink bursts while the radio is busy. FORCE needs
         * CAP_NET_ADMIN; fall back to the capped plain option. */
        int sndbuf = drv_sta_path[0] ? TXQ_SNDBUF_AGG : TXQ_SNDBUF;
        int rcvbuf = 4 << 20;
        if (setsockopt(fd, SOL_SOCKET, SO_SNDBUFFORCE, &sndbuf, sizeof(sndbuf)) < 0 &&
            setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf)) < 0)
            fprintf(stderr, "bridge: SO_SNDBUF: %s\n", strerror(errno));
        if (setsockopt(fd, SOL_SOCKET, SO_RCVBUFFORCE, &rcvbuf, sizeof(rcvbuf)) < 0)
            setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
    }

    /* Read our own MAC (== the AP BSSID) for the relevance filter. */
    {
        struct ifreq ifr;
        memset(&ifr, 0, sizeof(ifr));
        strncpy(ifr.ifr_name, iface, IFNAMSIZ - 1);
        if (ioctl(fd, SIOCGIFHWADDR, &ifr) == 0) {
            memcpy(own_mac, ifr.ifr_hwaddr.sa_data, 6);
            const uint8_t *k = have_filter_bssid ? filter_bssid : own_mac;
            fprintf(stderr, "bridge: interface MAC %02x:%02x:%02x:%02x:%02x:%02x;"
                    " relevance filter %s (match %02x:%02x:%02x:%02x:%02x:%02x"
                    " mask %02x:%02x:%02x:%02x:%02x:%02x)\n",
                    own_mac[0], own_mac[1], own_mac[2],
                    own_mac[3], own_mac[4], own_mac[5],
                    forward_all ? "OFF (-A)" : "on",
                    k[0], k[1], k[2], k[3], k[4], k[5],
                    filter_mask[0], filter_mask[1], filter_mask[2],
                    filter_mask[3], filter_mask[4], filter_mask[5]);
        } else {
            fprintf(stderr, "bridge: SIOCGIFHWADDR: %s "
                    "(relevance filter disabled)\n", strerror(errno));
            forward_all = 1;
        }
    }

    fprintf(stderr, "bridge: A-MPDU to bridged peer: %s\n",
            block_ampdu
              ? "BLOCKED (forcing non-aggregated; -a to allow)"
              : "allowed (-a/-K)");

    /* Raise the MTU so full-size downlink frames can be injected. Drivers
     * cap this differently (ath9k_htc rejects 2400), so probe a descending
     * list and keep the highest the driver accepts. Best effort: if none
     * take, warn -- the operator can clamp MSS on the AP instead. */
    {
        static const int mtu_try[] = { INJECT_MTU, 4000, 2400, 2304, 2048,
                                       1800, 1600 };
        int set_mtu = 0, cur_mtu = 0;
        {
            struct ifreq ifr;
            memset(&ifr, 0, sizeof(ifr));
            strncpy(ifr.ifr_name, iface, IFNAMSIZ - 1);
            if (ioctl(fd, SIOCGIFMTU, &ifr) == 0)
                cur_mtu = ifr.ifr_mtu;
        }
        for (size_t i = 0; i < sizeof(mtu_try) / sizeof(mtu_try[0]); i++) {
            struct ifreq ifr;
            if (cur_mtu >= mtu_try[i]) {         /* already enough: keep it */
                set_mtu = cur_mtu;
                break;
            }
            memset(&ifr, 0, sizeof(ifr));
            strncpy(ifr.ifr_name, iface, IFNAMSIZ - 1);
            ifr.ifr_mtu = mtu_try[i];
            if (ioctl(fd, SIOCSIFMTU, &ifr) == 0) {
                set_mtu = mtu_try[i];
                break;
            }
        }
        if (set_mtu && set_mtu < 4000)
            fprintf(stderr, "bridge: %s MTU %d: A-MSDUs from the AP will not "
                    "fit (create the interface as a monitor interface to lift "
                    "the cap)\n", iface, set_mtu);
        else if (set_mtu)
            fprintf(stderr, "bridge: %s MTU %d\n", iface, set_mtu);
        else
            fprintf(stderr, "bridge: could not raise %s MTU (driver cap): %s "
                    "-- large downlink frames will fail; clamp MSS on the AP "
                    "(e.g. lower br-lan MTU to 1400)\n",
                    iface, strerror(errno));
    }

    return fd;
}

/* Set when the capture interface flaps (e.g. an mt76 USB reset produces
 * ENETDOWN on read). The main loop reopens the raw socket instead of exiting,
 * so a momentary radio reset is a self-healing blip rather than a full outage
 * that needs a manual restart. */
static int raw_needs_reopen;

/* Close and reopen the raw capture socket, retrying with backoff until the
 * interface comes back up (or shutdown is requested). Updates the global
 * raw_fd; the main loop rebinds its pollfd to it each iteration. */
static void reopen_raw_socket(void)
{
    if (raw_fd >= 0) {
        close(raw_fd);
        raw_fd = -1;
    }
    if (cap_fd >= 0) {
        close(cap_fd);
        cap_fd = -1;
    }
    fprintf(stderr, "bridge: radio interface down -- reopening...\n");
    int backoff_ms = 200;
    while (g_running) {
        if (cap_ifname && cap_fd < 0)
            cap_fd = open_raw_socket(cap_ifname);
        if (raw_fd < 0)
            raw_fd = open_raw_socket(ifname);
        if (raw_fd >= 0 && (!cap_ifname || cap_fd >= 0)) {
            fprintf(stderr, "bridge: %s%s%s recovered\n", ifname,
                    cap_ifname ? " + " : "", cap_ifname ? cap_ifname : "");
            return;
        }
        struct timespec ts = { backoff_ms / 1000,
                               (long)(backoff_ms % 1000) * 1000000L };
        nanosleep(&ts, NULL);
        if (backoff_ms < 2000)
            backoff_ms *= 2;
    }
}

/* ================================================================
 *  Step 7: radiotap parsing
 *
 *  Parse the variable-length radiotap header prepended by the kernel
 *  to every monitor-mode capture.  We extract rate, channel, signal,
 *  flags, and optionally TSFT.
 * ================================================================ */

/* Radiotap present-word bit numbers */
#define RT_TSFT             0
#define RT_FLAGS            1
#define RT_RATE             2
#define RT_CHANNEL          3
#define RT_FHSS             4
#define RT_DBM_ANTSIGNAL    5
#define RT_DBM_ANTNOISE     6
#define RT_MCS              19
#define RT_AMPDU_STATUS     20
#define RT_EXT              31

/* Radiotap FLAGS bits */
#define RT_FLAGS_FCS        0x10  /* FCS included at end of frame */

struct radiotap_info {
    uint8_t  rate;          /* 500 kbps units */
    uint16_t chan_freq;     /* MHz */
    uint16_t chan_flags;    /* radiotap channel flags (not vwifi flags) */
    int8_t   signal_dbm;
    uint64_t tsft;
    uint8_t  flags;         /* radiotap FLAGS field */
    int      has_rate;
    int      has_channel;
    int      has_signal;
    int      has_tsft;
    int      has_flags;
    /* HT MCS (bit 19) */
    int      has_mcs;
    uint8_t  mcs;           /* index 0-31 */
    uint8_t  mcs_bw40;
    /* A-MPDU status (bit 20): this frame was a subframe of an aggregate */
    int      has_ampdu;
    uint32_t ampdu_ref;
    uint16_t ampdu_flags;
};

#define RT_AMPDU_LAST_KNOWN 0x0004
#define RT_AMPDU_IS_LAST    0x0008

/* Field sizes for radiotap bits 0-20 (size, alignment). Every field up to
 * the last one read must be known, to find the ones after it. */
static const struct { uint8_t size; uint8_t align; } rt_fields[] = {
    [RT_TSFT]          = { 8, 8 },  /* u64 */
    [RT_FLAGS]         = { 1, 1 },  /* u8  */
    [RT_RATE]          = { 1, 1 },  /* u8  */
    [RT_CHANNEL]       = { 4, 2 },  /* u16 freq + u16 flags */
    [RT_FHSS]          = { 2, 2 },  /* u8 hop_set + u8 hop_pattern */
    [RT_DBM_ANTSIGNAL] = { 1, 1 },  /* s8  */
    [RT_DBM_ANTNOISE]  = { 1, 1 },  /* s8  */
    [7]                = { 2, 2 },  /* lock quality */
    [8]                = { 2, 2 },  /* TX attenuation */
    [9]                = { 2, 2 },  /* dB TX attenuation */
    [10]               = { 1, 1 },  /* dBm TX power */
    [11]               = { 1, 1 },  /* antenna */
    [12]               = { 1, 1 },  /* dB antenna signal */
    [13]               = { 1, 1 },  /* dB antenna noise */
    [14]               = { 2, 2 },  /* RX flags */
    [15]               = { 2, 2 },  /* TX flags */
    [16]               = { 1, 1 },  /* RTS retries */
    [17]               = { 1, 1 },  /* data retries */
    [18]               = { 8, 4 },  /* XChannel */
    [RT_MCS]           = { 3, 1 },  /* known, flags, index */
    [RT_AMPDU_STATUS]  = { 8, 4 },  /* reference, flags, delim CRC, reserved */
};
#define RT_NUM_KNOWN_FIELDS 21

/*
 * Align cursor to required boundary (relative to radiotap header start).
 */
static inline size_t rt_align(size_t cursor, uint8_t alignment)
{
    return (cursor + alignment - 1) & ~((size_t)alignment - 1);
}

/*
 * Parse a radiotap header.
 * buf points to the start of the radiotap header, len is total capture length.
 * Returns radiotap header length on success, 0 on failure.
 */
static size_t parse_radiotap(const uint8_t *buf, size_t len,
                             struct radiotap_info *info)
{
    uint16_t rt_len;
    uint32_t present;
    size_t cursor;

    memset(info, 0, sizeof(*info));

    /* Minimum radiotap header: 8 bytes */
    if (len < 8)
        return 0;

    /* Version must be 0 */
    if (buf[0] != 0)
        return 0;

    /* Total radiotap length (LE) */
    memcpy(&rt_len, buf + 2, 2);
    if (rt_len < 8 || rt_len > len)
        return 0;

    /* First present word */
    memcpy(&present, buf + 4, 4);

    /* Skip past all present words (bit 31 = extension) */
    cursor = 8;
    {
        uint32_t p = present;
        while (p & (1u << RT_EXT)) {
            if (cursor + 4 > rt_len)
                return 0;
            memcpy(&p, buf + cursor, 4);
            cursor += 4;
        }
    }

    /* Walk bits 0-6 of the first present word, skipping/reading fields */
    for (int bit = 0; bit < RT_NUM_KNOWN_FIELDS && cursor < rt_len; bit++) {
        if (!(present & (1u << bit)))
            continue;

        /* Align cursor */
        cursor = rt_align(cursor, rt_fields[bit].align);
        if (cursor + rt_fields[bit].size > rt_len)
            break;

        switch (bit) {
        case RT_TSFT:
            memcpy(&info->tsft, buf + cursor, 8);
            info->has_tsft = 1;
            break;
        case RT_FLAGS:
            info->flags = buf[cursor];
            info->has_flags = 1;
            break;
        case RT_RATE:
            info->rate = buf[cursor];
            info->has_rate = 1;
            break;
        case RT_CHANNEL:
            memcpy(&info->chan_freq, buf + cursor, 2);
            memcpy(&info->chan_flags, buf + cursor + 2, 2);
            info->has_channel = 1;
            break;
        case RT_DBM_ANTSIGNAL:
            info->signal_dbm = (int8_t)buf[cursor];
            info->has_signal = 1;
            break;
        case RT_MCS:
            if (buf[cursor] & 0x02) {           /* MCS index known */
                info->mcs = buf[cursor + 2];
                info->mcs_bw40 = (buf[cursor] & 0x01) &&
                                 (buf[cursor + 1] & 0x03) == 1;
                info->has_mcs = 1;
            }
            break;
        case RT_AMPDU_STATUS:
            memcpy(&info->ampdu_ref, buf + cursor, 4);
            memcpy(&info->ampdu_flags, buf + cursor + 4, 2);
            info->has_ampdu = 1;
            break;
        default:
            break;
        }

        cursor += rt_fields[bit].size;
    }

    return rt_len;
}

/* ================================================================
 *  Step 8: hub-to-physical path (process_hub_message)
 *
 *  Receives a complete wire-protocol message from the hub, validates
 *  it, applies the channel filter, and injects the 802.11 frame
 *  over the air via the monitor-mode interface.
 * ================================================================ */

/*
 * Radiotap header for injection.
 *
 * We MUST advertise IEEE80211_RADIOTAP_TX_FLAGS with the NO_ACK bit set.
 * Without it, mac80211 treats an injected frame as an ordinary transmit that
 * expects a hardware ACK, and when the injecting radio does not hear one it
 * retransmits the frame up to the driver's retry limit (~15x). For a virtual
 * AP whose real ACKs are produced by a *different* logical entity (the phone
 * ACKs the downlink in the air; the AR9271 ACKs the uplink), those hardware
 * retransmits are pure self-inflicted airtime: each downlink EAPOL/data frame
 * hits the air ~15 times with the retry flag set, saturating the SIFS window
 * that the station's uplink ACK needs and stalling the 4-way handshake.
 *
 * NO_ACK => inject exactly once, do not wait for an ACK, do not retransmit.
 * The medium is the retransmit authority; the air is a single-shot relay.
 *
 * The rate is set per the injection mode (see inject_mcs/inject_rateless):
 * legacy RATE (bit 2), HT MCS (bit 19), or rate-less (no rate field, driver
 * picks). All three keep TX_FLAGS=NO_ACK. build_inject_rtap() writes the right
 * header for the mode and returns its length.
 *
 *   present  = (1<<2)|(1<<15)=0x8004 legacy | (1<<15)|(1<<19)=0x88000 HT |
 *              (1<<15)=0x8000 rate-less
 *   tx_flags = 0x0008 (IEEE80211_RADIOTAP_F_TX_NOACK)
 */
#define RADIOTAP_TX_FLAG_NOACK 0x0008
#define INJECT_MAX_RTAP        13   /* largest header (HT MCS variant) */
static int build_inject_rtap_noack(uint8_t *buf, uint8_t medium_rate_code);

/* Build the injection radiotap header into buf; return its byte length. */
static int build_inject_rtap(uint8_t *buf, uint8_t medium_rate_code, int noack)
{
    int n = build_inject_rtap_noack(buf, medium_rate_code);
    if (!noack) {
        /* clear F_TX_NOACK in tx_flags (offset 8 for MCS/rate-less, 10 legacy) */
        int off = (inject_mcs >= 0 || inject_rateless) ? 8 : 10;
        buf[off] &= (uint8_t)~RADIOTAP_TX_FLAG_NOACK;
    }
    return n;
}

static int build_inject_rtap_noack(uint8_t *buf, uint8_t medium_rate_code)
{
    if (inject_mcs >= 0) {                 /* HT MCS: TX_FLAGS(15) + MCS(19) */
        static const uint8_t h[13] = {
            0x00, 0x00, 0x0d, 0x00,        /* version, pad, len=13 */
            0x00, 0x80, 0x08, 0x00,        /* present = TX_FLAGS | MCS */
            0x08, 0x00,                    /* [8]  tx_flags = NO_ACK */
            0x02, 0x00, 0x00               /* [10] mcs: known=idx, flags, index */
        };
        memcpy(buf, h, 13);
        buf[12] = (uint8_t)inject_mcs;
        return 13;
    }
    if (inject_rateless) {                 /* no rate field: driver picks */
        static const uint8_t h[10] = {
            0x00, 0x00, 0x0a, 0x00,        /* version, pad, len=10 */
            0x00, 0x80, 0x00, 0x00,        /* present = TX_FLAGS only */
            0x08, 0x00                     /* [8] tx_flags = NO_ACK */
        };
        memcpy(buf, h, 10);
        return 10;
    }
    static const uint8_t h[12] = {         /* legacy RATE(2) + TX_FLAGS(15) */
        0x00, 0x00, 0x0c, 0x00,            /* version, pad, len=12 */
        0x04, 0x80, 0x00, 0x00,            /* present = RATE | TX_FLAGS */
        0x00, 0x00,                        /* [8] rate (patched), [9] pad */
        0x08, 0x00                         /* [10] tx_flags = NO_ACK */
    };
    memcpy(buf, h, 12);
    buf[8] = inject_rate_rt ? (uint8_t)inject_rate_rt
                            : code_to_rt_rate(medium_rate_code);
    return 12;
}

/*
 * Process a single hub message (payload after the 4-byte length prefix).
 * Validates, filters by channel, and injects the frame.
 */
static void session_frame_dropped(const struct txq_ent *e);

static void txq_free_head(struct txq *q)
{
    free(q->ent[q->head].buf);
    q->ent[q->head].buf = NULL;
    q->head = (q->head + 1) % TXQ_LEN;
    q->count--;
    txq_total--;
    if (!q->count)
        q->used = 0;
}

/* Queue one ready-to-write injection buffer (radiotap + frame) for RA. */
static void txq_push(const uint8_t *ra, const uint8_t *buf, int rtap_len,
                     size_t len)
{
    static const uint8_t group[6] = { 0x01, 0, 0, 0, 0, 0 };
    const uint8_t *key = (ra[0] & 0x01) ? group : ra;
    struct txq *q = NULL, *free_q = NULL;

    for (int i = 0; i < TXQ_N; i++) {
        if (txqs[i].used && memcmp(txqs[i].ra, key, 6) == 0) { q = &txqs[i]; break; }
        if (!txqs[i].used && !free_q) free_q = &txqs[i];
    }
    if (!q) {
        if (!free_q) { stats_txq_drop_noq++; return; }
        q = free_q;
        memcpy(q->ra, key, 6);
        q->used = 1;
        q->head = q->count = 0;
    }
    if (q->count == TXQ_LEN) {          /* full: drop the oldest */
        session_frame_dropped(&q->ent[q->head]);
        txq_free_head(q);
        stats_txq_drop_full++;
        q->used = 1;                    /* still ours: count is TXQ_LEN-1 */
    }
    uint8_t *copy = malloc(len);
    if (!copy) { stats_txq_drop_noq++; return; }
    memcpy(copy, buf, len);
    struct txq_ent *e = &q->ent[(q->head + q->count) % TXQ_LEN];
    e->buf = copy; e->len = (uint16_t)len; e->rtap_len = (uint16_t)rtap_len;
    e->t_ms = now_ms();
    q->count++;
    txq_total++;
}

/* Write queued frames round-robin until the kernel's send buffer is full.
 * Returns 1 if frames remain (the caller then polls for POLLOUT). */
static int txq_flush(void)
{
    uint64_t now = now_ms();
    static int burst;
    while (txq_total && raw_fd >= 0 && !raw_needs_reopen) {
        struct txq *q = NULL;
        unsigned qi = 0;
        for (unsigned i = 0; i < TXQ_N; i++) {
            qi = (txq_rr + i) % TXQ_N;
            if (txqs[qi].used && txqs[qi].count) { q = &txqs[qi]; break; }
        }
        if (q && qi != txq_rr)
            burst = 0;
        if (!q)
            break;
        struct txq_ent *e = &q->ent[q->head];
        if (now - e->t_ms > TXQ_MAX_AGE_MS) {   /* stale: TCP has moved on */
            session_frame_dropped(e);
            txq_free_head(q);
            stats_txq_drop_age++;
            continue;
        }
        ssize_t n = send(raw_fd, e->buf, e->len, MSG_DONTWAIT);
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            stats_txq_eagain++;
            txq_rr = qi;                /* this queue goes first next time */
            return 1;
        }
        stats_inject_writes++;
        if (n < 0) {
            if (errno == ENOBUFS) {
                stats_drop_enobufs++;
            } else {
                stats_drop_err++;
                fprintf(stderr, "bridge: inject send: %s\n", strerror(errno));
                if (errno == ENETDOWN || errno == ENXIO || errno == ENODEV)
                    raw_needs_reopen = 1;
            }
        } else {
            echo_record(e->buf + e->rtap_len, e->len - e->rtap_len);
            stats_hp_air_bytes += e->len - e->rtap_len;
        }
        txq_free_head(q);
        /* Next receiver's turn - except that a station with a Block Ack
         * session keeps it for a burst, so its frames sit together in the
         * card's queue, where the MAC builds A-MPDUs from consecutive
         * frames of one station and TID. */
        if (q->used && q->count && ++burst < TXQ_BURST) {
            struct air_sta_ent *bs = air_sta_find(q->ra, now);
            if (bs && bs->ba_tids) {
                txq_rr = qi;            /* qi stays first in the scan */
                continue;
            }
        }
        burst = 0;
        txq_rr = (qi + 1) % TXQ_N;
    }
    return txq_total != 0;
}

/* ================================================================
 *  Downlink Block Ack sessions (with the driver's injection stations)
 * ================================================================ */

/* QoS data frame: its TID and sequence number. 0 if it isn't one. */
static int qos_tid_sn(const uint8_t *f, size_t len, int *tid, uint16_t *sn)
{
    if (len < 26 || (f[0] & 0x8c) != 0x88)      /* data, QoS subtype bit */
        return 0;
    size_t qo = ((f[1] & 0x03) == 0x03) ? 30 : 24;  /* 4-address: +6 */
    if (len < qo + 2)
        return 0;
    *tid = f[qo] & 0x0f;
    *sn = (uint16_t)((f[22] | (f[23] << 8)) >> 4);
    return *tid < 8;
}

/* a is at or after b in the 12-bit sequence space (within half of it) */
static int sn_at_or_after(uint16_t a, uint16_t b)
{
    return ((a - b) & 0xfff) < 2048;
}

/* Compressed BlockAckReq, RA = the station, TA = the session's AP address:
 * the station releases everything before ssn from its reorder buffer and
 * stops waiting for it. Sent twice, without ACK. */
static void send_bar(struct air_sta_ent *e, int tid, uint16_t ssn)
{
    uint8_t b[INJECT_MAX_RTAP + 20];
    int rl = build_inject_rtap_noack(b, VWIFI_DEFAULT_RATE);
    uint8_t *f = b + rl;
    f[0] = 0x84; f[1] = 0x00;                   /* control, BlockAckReq */
    f[2] = 0x00; f[3] = 0x00;
    memcpy(f + 4, e->mac, 6);
    memcpy(f + 10, e->ba_ta[tid], 6);
    uint16_t ctl = 0x0004 | (uint16_t)(tid << 12);   /* compressed */
    f[16] = (uint8_t)ctl; f[17] = (uint8_t)(ctl >> 8);
    f[18] = (uint8_t)(ssn << 4); f[19] = (uint8_t)(ssn >> 4);
    for (int c = 0; c < 2; c++)
        txq_push(e->mac, b, rl, (size_t)rl + 20);
    e->bar_sent |= (uint8_t)(1u << tid);
    e->bar_ssn[tid] = ssn;
    stats_bar_sent++;
}

/* Move the window to ssn unless a BAR already did (or went further). */
static void bar_to(struct air_sta_ent *e, int tid, uint16_t ssn)
{
    if ((e->bar_sent & (1u << tid)) &&
        sn_at_or_after(e->bar_ssn[tid], ssn))
        return;
    send_bar(e, tid, ssn);
}

/* A queued frame thrown away before it was sent (queue full / too old). If
 * it belongs to a session, the station will wait for it in vain: remember
 * the hole; the BAR goes out once a later frame of the session has gone
 * (see session_tx_status), so frames before the hole aren't skipped. */
static void session_frame_dropped(const struct txq_ent *qe)
{
    int tid; uint16_t sn;
    const uint8_t *f = qe->buf + qe->rtap_len;
    if (!drv_sta_path[0] || !qos_tid_sn(f, qe->len - qe->rtap_len, &tid, &sn))
        return;
    struct air_sta_ent *e = air_sta_find(f + 4, now_ms());
    if (!e || !(e->ba_tids & (1u << tid)))
        return;
    uint16_t next = (sn + 1) & 0xfff;
    if (!(e->hole & (1u << tid)) || sn_at_or_after(next, e->hole_ssn[tid]))
        e->hole_ssn[tid] = next;
    e->hole |= (uint8_t)(1u << tid);
}

/* TX status of an injected frame (f = the frame as sent). */
static void session_tx_status(const uint8_t *f, size_t len, int failed)
{
    int tid; uint16_t sn;
    if (failed) stats_txs_fail++; else stats_txs_ok++;
    if (!qos_tid_sn(f, len, &tid, &sn))
        return;
    struct air_sta_ent *e = air_sta_find(f + 4, now_ms());
    if (!e || !(e->ba_tids & (1u << tid)))
        return;
    if (!failed)
        stats_txs_ampdu_ok++;
    if ((e->hole & (1u << tid)) && sn_at_or_after(sn, e->hole_ssn[tid])) {
        e->hole &= (uint8_t)~(1u << tid);
        bar_to(e, tid, e->hole_ssn[tid]);
    }
    if (failed)              /* the card gave up on it: as mac80211 does */
        bar_to(e, tid, (sn + 1) & 0xfff);
}

/* Block Ack action frames seen crossing the bridge. to_air: from the hub
 * (the AP) to the air; else from the air (a station) to the hub. */
static void session_action(const uint8_t *f, size_t len, int to_air)
{
    if (!drv_sta_path[0] || len < 27 || f[24] != 3)
        return;
    const uint8_t *sta_mac = to_air ? f + 4 : f + 10;
    struct air_sta_ent *e = air_sta_find(sta_mac, now_ms());
    if (!e)
        return;
    int act = f[25];
    if (act == 1 && !to_air && len >= 33) {     /* ADDBA Response, station */
        uint16_t status = (uint16_t)(f[27] | (f[28] << 8));
        uint16_t par = (uint16_t)(f[29] | (f[30] << 8));
        int tid = (par >> 2) & 0xf;
        unsigned buf = (par >> 6) & 0x3ff;
        if (tid >= 8)
            return;
        if (status == 0) {
            e->ba_tids |= (uint8_t)(1u << tid);
            e->ba_win[tid] = (uint8_t)(buf && buf < 64 ? buf : 64);
            memcpy(e->ba_ta[tid], f + 4, 6);
            e->bar_sent &= (uint8_t)~(1u << tid);
            e->hole &= (uint8_t)~(1u << tid);
            fprintf(stderr, "bridge: Block Ack session " MAC_FMT " -> " MAC_FMT
                    " TID %d, %u frames: aggregating\n", MAC_ARG(f + 4),
                    MAC_ARG(e->mac), tid, e->ba_win[tid]);
        } else {
            e->ba_tids &= (uint8_t)~(1u << tid);
        }
        drv_sta_push(e, now_ms());
    } else if (act == 2 && len >= 28) {         /* DELBA */
        uint16_t par = (uint16_t)(f[26] | (f[27] << 8));
        int initiator = (par >> 11) & 1, tid = (par >> 12) & 0xf;
        /* the AP ending its session, or the station refusing it */
        if (tid < 8 && initiator == to_air && (e->ba_tids & (1u << tid))) {
            e->ba_tids &= (uint8_t)~(1u << tid);
            fprintf(stderr, "bridge: Block Ack session to " MAC_FMT " TID %d "
                    "ended\n", MAC_ARG(e->mac), tid);
            drv_sta_push(e, now_ms());
        }
    }
}

/* (Re)Association Request from the air: the station's A-MPDU limits. */
static void session_assoc_req(const uint8_t *f, size_t len)
{
    int sub = (f[0] >> 4) & 0xf;
    if (!drv_sta_path[0] || (f[0] & 0x0c) != 0 || (sub != 0 && sub != 2))
        return;
    struct air_sta_ent *e = air_sta_find(f + 10, now_ms());
    if (!e)
        return;
    size_t p = 24 + (sub == 2 ? 10 : 4);
    while (p + 2 <= len && p + 2 + f[p + 1] <= len) {
        if (f[p] == 45 && f[p + 1] >= 3) {     /* HT Capabilities */
            e->ampdu_exp = f[p + 4] & 0x03;
            e->ampdu_density = (f[p + 4] >> 2) & 0x07;
            break;
        }
        p += 2 + f[p + 1];
    }
    e->ba_tids = e->bar_sent = e->hole = 0;     /* a new association */
}

/*
 * A-MPDU setup on a bridged link is refused (see block_ampdu), but silently
 * dropping the ADDBA Request leaves the requester waiting ~1 s for a reply
 * with that traffic class's queue held - with an HT AP that stalled the
 * bridged station every few seconds. So answer each request for a station
 * on the air with an ADDBA Response "request declined" (status 37) from the
 * other side: the requester gives up at once, and mac80211 stops asking
 * after its retry limit. (Action frames are unprotected: no PMF here.)
 */
static int ba_bypass;           /* let our own decline through the block */

static void process_hub_message(const uint8_t *payload, uint32_t payload_len);

static void fill_hub_hdr(struct vwifi_frame_hdr *h, size_t frame_len,
                         const uint8_t *tx_mac)
{
    memset(h, 0, sizeof(*h));
    h->magic   = VWIFI_MAGIC;
    h->version = VWIFI_VERSION;
    h->frame_len = (uint16_t)frame_len;
    memcpy(h->tx_mac, tx_mac, 6);
    h->rate_code = VWIFI_DEFAULT_RATE;
    h->rssi = VWIFI_DEFAULT_RSSI;
    h->channel_freq      = chan_cfg.channel_freq;
    h->channel_flags     = chan_cfg.channel_flags;
    h->channel_bond_freq = chan_cfg.channel_bond_freq;
    h->center_freq1      = chan_cfg.center_freq1;
    h->center_freq2      = chan_cfg.center_freq2;
}

/* req is an ADDBA Request seen going one way; send the decline the other
 * way: back to the hub (request came from the hub) or onto the air. */
static void addba_decline(const uint8_t *req, size_t len, int reply_to_air)
{
    if (len < 33 || req[24] != 3 || req[25] != 0)   /* Block Ack / ADDBA Req */
        return;
    const uint8_t *key = have_filter_bssid ? filter_bssid : own_mac;
    const uint8_t *ra = req + 4, *ta = req + 10;
    uint64_t now = now_ms();
    if (reply_to_air) {         /* station -> our AP */
        if (!addr_in_range(ra, key, filter_mask) || !air_sta_find(ta, now))
            return;
    } else {                    /* our AP -> station on the air */
        if (!addr_in_range(ta, key, filter_mask) || !air_sta_find(ra, now))
            return;
    }

    uint8_t resp[33];
    resp[0] = 0xd0; resp[1] = 0x00;              /* mgmt / Action */
    resp[2] = resp[3] = 0;                       /* duration */
    memcpy(resp + 4,  ta, 6);                    /* to the requester */
    memcpy(resp + 10, ra, 6);                    /* from its peer */
    memcpy(resp + 16, req + 16, 6);              /* BSSID */
    resp[22] = resp[23] = 0;                     /* seq (set by injector) */
    resp[24] = 3;                                /* category Block Ack */
    resp[25] = 1;                                /* ADDBA Response */
    resp[26] = req[26];                          /* dialog token */
    resp[27] = 37; resp[28] = 0;                 /* status: request declined */
    resp[29] = req[27]; resp[30] = req[28];      /* BA parameter set */
    resp[31] = resp[32] = 0;                     /* timeout */

    uint8_t msg[4 + sizeof(struct vwifi_frame_hdr) + sizeof(resp)];
    struct vwifi_frame_hdr h;
    fill_hub_hdr(&h, sizeof(resp), resp + 10);
    memcpy(msg + 4, &h, sizeof(h));
    memcpy(msg + 4 + sizeof(h), resp, sizeof(resp));
    stats_addba_declined++;
    if (reply_to_air) {
        ba_bypass = 1;
        process_hub_message(msg + 4, (uint32_t)(sizeof(h) + sizeof(resp)));
        ba_bypass = 0;
    } else {
        uint32_t be = htonl((uint32_t)(sizeof(h) + sizeof(resp)));
        memcpy(msg, &be, 4);
        if (write_all(hub_fd, msg, sizeof(msg)) < 0)
            fprintf(stderr, "bridge: ADDBA decline to hub: %s\n", strerror(errno));
    }
}

static int is_ba_action_frame(const uint8_t *frame, size_t frame_len);

static void process_hub_message(const uint8_t *payload, uint32_t payload_len)
{
    const struct vwifi_frame_hdr *hdr;
    const uint8_t *frame;
    uint16_t frame_len;
    uint16_t msg_chan_freq;
    uint8_t inject_buf[INJECT_MAX_RTAP + VWIFI_MAX_FRAME_SIZE];
    int rtap_len;
    ssize_t n;

    /* Need at least a v1 header */
    if (payload_len < VWIFI_HDR_SIZE_V1) {
        if (verbose)
            fprintf(stderr, "bridge: hub->phys: short message (%u bytes)\n",
                    payload_len);
        return;
    }

    hdr = (const struct vwifi_frame_hdr *)payload;

    /* Validate magic */
    if (hdr->magic != VWIFI_MAGIC) {
        if (verbose)
            fprintf(stderr, "bridge: hub->phys: bad magic 0x%08x\n",
                    hdr->magic);
        return;
    }

    /* Extract channel frequency (v2 has it at offset 28; v1 = treat as 0) */
    if (payload_len >= VWIFI_HDR_SIZE)
        msg_chan_freq = hdr->channel_freq;
    else
        msg_chan_freq = 0;

    /* Channel filter: accept if freq==0 (broadcast) or in our range */
    if (msg_chan_freq != 0 &&
        (msg_chan_freq < chan_cfg.freq_lo || msg_chan_freq > chan_cfg.freq_hi)) {
        if (verbose)
            fprintf(stderr,
                "bridge: hub->phys: filtered freq=%u (range %u-%u)\n",
                msg_chan_freq, chan_cfg.freq_lo, chan_cfg.freq_hi);
        return;
    }

    /* Locate the 802.11 frame */
    frame_len = hdr->frame_len;
    if (payload_len >= VWIFI_HDR_SIZE)
        frame = payload + VWIFI_HDR_SIZE;
    else
        frame = payload + VWIFI_HDR_SIZE_V1;

    /* Sanity check frame length */
    if (frame_len == 0 || frame_len > VWIFI_MAX_FRAME_SIZE) {
        if (verbose)
            fprintf(stderr, "bridge: hub->phys: bad frame_len=%u\n",
                    frame_len);
        return;
    }

    /* BlockAck frames from the hub are the emulated radios' responses to
     * aggregates (abi/vwifi_ba.h): they belong within SIFS of the
     * aggregate they answer, which an injected copy cannot meet, and
     * every air station they could be meant for has its own radio to
     * answer with. Same as ACKs, which the medium does not carry. */
    if (frame_len >= 16 && is_blockack_frame(frame, frame_len)) {
        stats_hub_ba_dropped++;
        return;
    }

    /* Every transmitter on the hub is virtual (see hub_sta). Control frames
     * other than those with a TA are skipped by the length/type test. */
    if (frame_len >= 16 && ((frame[0] >> 2) & 0x3) != 1 && !(frame[10] & 0x01))
        hub_sta_seen(frame + 10, now_ms());

    /* A-MPDU suppression (downlink ADDBA/DELBA AP->phone): drop the Block Ack
     * Action frames so the client never sets up a receive reorder buffer and
     * treats the downlink as non-aggregated -- the only mode the injection
     * path can carry (aggregated downlink decodes as acked=0/64). The AP's
     * mac80211 gets no ADDBA Response and falls back to non-aggregated TX.
     * See block_ampdu. */
    if (block_ampdu && !ba_bypass && is_ba_action_frame(frame, frame_len)) {
        stats_addba_blocked++;
        addba_decline(frame, frame_len, 0);
        if (verbose)
            fprintf(stderr, "bridge: hub->phys: blocked A-MPDU setup "
                    "(ADDBA/DELBA) -> forcing non-aggregated (-a to allow)\n");
        return;
    }

    if (!block_ampdu && is_ba_action_frame(frame, frame_len))
        session_action(frame, frame_len, 1);

    /* Record echo hash before injection (the -U queue records at send) */
    if (!ack_unicast)
        echo_record(frame, frame_len);

    /* Build injection buffer: radiotap header (per injection mode) + frame. */
    /* Addr1 group bit: broadcast/multicast frames are never ACKed. */
    struct air_sta_ent *sta = NULL;
    if (ack_unicast && frame_len >= 10 && !(frame[4] & 0x01))
        sta = air_sta_find(frame + 4, now_ms());
    int acked = sta != NULL;
    rtap_len = build_inject_rtap(inject_buf, hdr->rate_code, !acked);
    if (acked && rate_max_mcs >= 0)          /* -T: per-station MCS */
        inject_buf[12] = (uint8_t)sta_pick_mcs(sta, now_ms());
    memcpy(inject_buf + rtap_len, frame, frame_len);

    /* Redundant injection combats the single-shot NO_ACK downlink (no L2
     * retransmit): association-critical frames (mgmt + unprotected EAPOL) use
     * -r copies. Encrypted user data defaults to single-shot, but -D raises it:
     * on a fast radio (Realtek) there is ample airtime, and duplicating each
     * data frame turns a ~2% air loss into ~0.04%, so TCP stops treating loss
     * as congestion and ramps toward the PHY rate. Copies 2+ carry the retry
     * bit so a compliant STA drops the duplicate; even if it doesn't, TCP
     * discards the duplicate segment (no correctness impact, only airtime). */
    int copies = inject_copies;
    {
        int ftype       = (frame[0] >> 2) & 0x3;   /* 0=mgmt,1=ctrl,2=data */
        int fsub        = (frame[0] >> 4) & 0xf;
        int protected_f = frame[1] & 0x40;         /* FC Protected bit */
        if (ftype == 0 && (fsub == 8 || fsub == 5))   /* beacon / probe-resp */
            copies = 1;
        else if (ftype == 2 && protected_f)           /* encrypted user data */
            copies = data_copies;
        if (acked) {                                  /* hardware retransmits */
            copies = 1;
            stats_inject_acked++;
        }
    }

    if (ack_unicast) {
        /* Queued path: per-receiver queues, written as the radio drains. */
        for (int c = 0; c < copies; c++) {
            if (c == 1)
                inject_buf[rtap_len + 1] |= 0x08;  /* FC retry bit */
            static const uint8_t bcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
            txq_push(frame_len >= 10 ? frame + 4 : bcast, inject_buf, rtap_len,
                     rtap_len + frame_len);
        }
        stats_hub_to_phys++;
        stats_hp_bytes += frame_len;
        txq_flush();
        return;
    }

    int any_ok = 0;
    for (int c = 0; c < copies; c++) {
        /* Mark copies 2+ as retransmissions so the receiver's duplicate
         * filter drops them when an earlier copy already arrived. */
        if (c == 1)
            inject_buf[rtap_len + 1] |= 0x08;  /* FC retry bit */

        stats_inject_writes++;
        n = write(raw_fd, inject_buf, rtap_len + frame_len);
        if (n < 0) {
            /* ENOBUFS/EAGAIN = the driver's monitor TX queue is full: the
             * frame is dropped on the floor with no L2 retransmit. Count it
             * (this is the silent downlink loss that caps throughput on a
             * fast offered load) rather than swallowing it. */
            if (errno == ENOBUFS) {
                stats_drop_enobufs++;
                continue;  /* a later copy may still get a queue slot */
            }
            if (errno == EAGAIN) {
                stats_drop_eagain++;
                continue;
            }
            stats_drop_err++;
            if (errno == EMSGSIZE)
                fprintf(stderr, "bridge: inject write: Message too long "
                        "(frame=%u, need MTU >= %d; raise it or clamp MSS)\n",
                        frame_len, rtap_len + frame_len);
            else
                fprintf(stderr, "bridge: inject write: %s\n", strerror(errno));
            break;  /* EMSGSIZE/hard errors fail every copy identically */
        }
        any_ok = 1;
        stats_hp_air_bytes += frame_len;   /* on-air bytes: counts every copy */
    }

    if (any_ok) {
        stats_hub_to_phys++;
        stats_hp_bytes += frame_len;        /* goodput: unique frame, counted once */
    }
    if (verbose)
        fprintf(stderr, "bridge: hub->phys: injected %u bytes x%d (ch=%u)\n",
                frame_len, copies, msg_chan_freq);
}

/* ================================================================
 *  Step 9: physical-to-hub path (handle_phys_data)
 *
 *  Reads a captured frame from the AF_PACKET socket, parses the
 *  radiotap header, strips FCS if present, checks for echo, extracts
 *  the transmitter MAC, builds the medium header, and sends to the hub.
 * ================================================================ */

/*
 * 802.11 frame type/subtype helpers.
 * Frame Control is the first 2 bytes (LE).  Bits 3:2 = type.
 * Type 1 = Control frames — some lack Address 2.
 */
#define IEEE80211_FC_TYPE_MASK  0x000C
#define IEEE80211_FC_TYPE_CTL   0x0004

/* Control subtypes that have Address 2 (offset 10): RTS, PS-Poll, CF-End, BAR, BA */
static int ctl_frame_has_addr2(uint16_t fc)
{
    uint8_t subtype = (fc >> 4) & 0x0F;
    /* RTS=11, PS-Poll=10, CF-End=14, CF-End+Ack=15, BAR=8, BA=9 */
    switch (subtype) {
    case 8: case 9: case 10: case 11: case 14: case 15:
        return 1;
    default:
        return 0;
    }
}

/* True if `frame` is a BlockAck control frame (type=ctrl, subtype=9). */
static int is_blockack_frame(const uint8_t *frame, size_t frame_len)
{
    if (frame_len < 2)
        return 0;
    return ((frame[0] & 0x0C) == 0x04) &&        /* type = control */
           (((frame[0] >> 4) & 0x0F) == 9);      /* subtype = BlockAck */
}

/*
 * True for a Block Ack Action management frame (ADDBA Request/Response or
 * DELBA) -- the frames that negotiate an 802.11n A-MPDU session. Dropping
 * these on the bridge forces the STA<->AP link to stay NON-aggregated, which
 * is the only mode that works over the lossy single-shot monitor injection:
 * an aggregated downlink is not decoded by the client at all (its BlockAcks
 * report acked=0/64). Category 3 = Block Ack; the category byte sits right
 * after the 24-byte management header. PMF is off in this lab, so the Action
 * frame is unencrypted and the category is directly readable.
 */
static int is_ba_action_frame(const uint8_t *frame, size_t frame_len)
{
    int ftype, fsub;
    if (frame_len < 26)
        return 0;
    ftype = (frame[0] >> 2) & 0x3;
    fsub  = (frame[0] >> 4) & 0xf;
    if (ftype != 0)                      /* management */
        return 0;
    if (fsub != 13 && fsub != 14)        /* Action / Action No Ack */
        return 0;
    return frame[24] == 3;               /* category = Block Ack */
}

/*
 * Decode and log a captured BlockAck so the -K experiment is self-describing:
 * it shows whether the phone actually emits *compressed* BlockAcks and what
 * they say about delivery (TID, window start, how many of the 64 bits are
 * set). Compressed-BA layout, after FC(2) Dur(2) RA(6) TA(6):
 *   [16] BA Control(2): bit1=Multi-TID, bit2=Compressed, bits12-15=TID
 *   [18] Block Ack Starting Sequence Control(2): bits4-15 = SSN
 *   [20] Block Ack Bitmap(8 = 64 bits): bit i => MPDU (SSN+i) received
 */
static void log_blockack(const uint8_t *frame, size_t frame_len)
{
    const uint8_t *ra = frame + 4;    /* A1 = originator being acked */
    const uint8_t *ta = frame + 10;   /* A2 = the acking station     */
    uint16_t bactl, ssc, ssn;
    int tid, compressed, i, acked = 0;

#define BA_MAC "%02x:%02x:%02x:%02x:%02x:%02x"
#define BA_OCT(m) (m)[0], (m)[1], (m)[2], (m)[3], (m)[4], (m)[5]

    if (frame_len < 20) {
        fprintf(stderr, "bridge: BA  RA=" BA_MAC " TA=" BA_MAC
                " (runt, %zu bytes)\n", BA_OCT(ra), BA_OCT(ta), frame_len);
        return;
    }

    bactl = (uint16_t)(frame[16] | (frame[17] << 8));
    ssc   = (uint16_t)(frame[18] | (frame[19] << 8));
    tid        = (bactl >> 12) & 0x0F;
    compressed = (bactl >> 2) & 0x1;
    ssn        = (ssc >> 4) & 0x0FFF;

    if (compressed && frame_len >= 28) {
        for (i = 0; i < 8; i++) {
            uint8_t b = frame[20 + i];
            while (b) { acked += (b & 1); b >>= 1; }
        }
        fprintf(stderr, "bridge: BA  RA=" BA_MAC " TA=" BA_MAC
                " TID=%d SSN=%u compressed acked=%d/64\n",
                BA_OCT(ra), BA_OCT(ta), tid, ssn, acked);
    } else {
        fprintf(stderr, "bridge: BA  RA=" BA_MAC " TA=" BA_MAC
                " TID=%d SSN=%u %s\n",
                BA_OCT(ra), BA_OCT(ta), tid, ssn,
                compressed ? "compressed (short)" : "legacy-128bit");
    }

#undef BA_MAC
#undef BA_OCT
}

/* Set by handle_phys_data when it read a packet: the main loop drains the
 * socket in one wake-up. One packet per poll() could not keep up with a
 * driver that reports a TX status for every injected frame (each status is
 * a copy of the frame on this socket): the receive queue overflowed and
 * statuses and uplink frames alike were dropped. */
static int phys_got;

static void handle_phys_data(void)
{
    uint8_t buf[8 + VWIFI_MAX_FRAME_SIZE + 64];
    ssize_t nread;
    struct radiotap_info rt_info;
    size_t rt_len;
    const uint8_t *frame;
    size_t frame_len;
    uint16_t fc;
    struct vwifi_frame_hdr hdr;
    uint32_t msg_len;
    uint32_t len_be;
    uint8_t sendbuf[4 + sizeof(hdr) + VWIFI_MAX_FRAME_SIZE];

    nread = recv(cap_fd >= 0 ? cap_fd : raw_fd, buf, sizeof(buf), MSG_DONTWAIT);
    if (nread > 0)
        phys_got = 1;
    if (nread <= 0) {
        if (nread < 0 && (errno == EAGAIN || errno == EINTR))
            return;
        /* ENETDOWN and friends: the capture radio flapped (mt76 USB reset).
         * Recover by reopening the socket rather than exiting. */
        fprintf(stderr, "bridge: raw socket read error: %s -- recovering\n",
                strerror(errno));
        raw_needs_reopen = 1;
        return;
    }

    /* Parse radiotap header */
    rt_len = parse_radiotap(buf, (size_t)nread, &rt_info);
    if (rt_len == 0) {
        if (verbose)
            fprintf(stderr, "bridge: phys->hub: bad radiotap header\n");
        return;
    }

    /* 802.11 frame starts after radiotap */
    frame = buf + rt_len;
    frame_len = (size_t)nread - rt_len;

    /* TX-status report for a frame we injected (mac80211 returns these to
     * monitor sockets): its radiotap carries TX_FLAGS (bit 15) and no
     * receive fields (bits 0-14). Account it to the station; never forward. */
    if (ack_unicast && (size_t)nread >= 10 && frame_len >= 16) {
        uint32_t present = (uint32_t)buf[4] | ((uint32_t)buf[5] << 8) |
                           ((uint32_t)buf[6] << 16) | ((uint32_t)buf[7] << 24);
        if ((present & (1u << 15)) && !(present & 0x7fffu)) {
            uint16_t txf = (uint16_t)(buf[8] | (buf[9] << 8));
            if (!(frame[4] & 0x01)) {
                sta_tx_status(frame + 4, txf & 0x0001, now_ms());
                if (drv_sta_path[0])
                    session_tx_status(frame, frame_len, txf & 0x0001);
            }
            return;
        }
    }

    /* Strip FCS if radiotap FLAGS says it's included */
    if (rt_info.has_flags && (rt_info.flags & RT_FLAGS_FCS)) {
        if (frame_len < 4)
            return;
        frame_len -= 4;
    }

    /* Minimum frame: FC (2) + Duration (2) + Addr1 (6) = 10 bytes */
    if (frame_len < 10)
        return;

    /* Oversized frame check */
    if (frame_len > VWIFI_MAX_FRAME_SIZE)
        return;

    /* A-MPDU suppression (uplink ADDBA/DELBA phone->AP): drop the Block Ack
     * Action frames so the STA never negotiates aggregation -- see block_ampdu.
     * The AP then gets no ADDBA Response and falls back to non-aggregated. */
    if (block_ampdu && is_ba_action_frame(frame, frame_len)) {
        stats_addba_blocked++;
        addba_decline(frame, frame_len, 1);
        if (verbose)
            fprintf(stderr, "bridge: phys->hub: blocked A-MPDU setup "
                    "(ADDBA/DELBA) -> forcing non-aggregated (-a to allow)\n");
        return;
    }

    /* Relevance filter: on a busy channel the radio hears tens of thousands
     * of unrelated frames; forwarding them all floods the hub, loads the
     * bridge, and can crash the USB firmware. Keep only frames that belong to
     * our lab BSSID set. Disable with -A to forward everything.
     *
     *  - Control frames (ACK/RTS/CTS/BlockAck): never forwarded. They are
     *    PHY-local and meaningless in the medium. Exception: with -K a
     *    BlockAck (subtype 9) is let through, because its RA is the AP BSSID
     *    (so it passes the unicast RA test below) and it carries the true
     *    downlink delivery bitmap the AP needs. Bare ACKs stay dropped --
     *    they have no TA/seqno and cannot be matched after capture.
     *  - Unicast: Addr1 (RA, offset 4) must be in our BSSID range.
     *  - Group-addressed: forward probe requests (discovery) and any frame
     *    whose BSSID (Addr3, offset 16) is in our range; drop foreign beacons
     *    and neighbours' broadcasts -- the bulk of the ambient flood. A
     *    client's broadcast uplink (DHCP/ARP) is toDS with RA == BSSID, so it
     *    is unicast-at-L2 and already covered by the RA test above. */
    if (!forward_all) {
        int ftype = (frame[0] >> 2) & 0x3;   /* 0=mgmt,1=ctrl,2=data */
        int fsub  = (frame[0] >> 4) & 0xf;

        if (ftype == 1 && !(forward_blockack && fsub == 9))
            return;                          /* control frame: drop unless -K BlockAck */

        const uint8_t *ra = frame + 4;
        const uint8_t *key = have_filter_bssid ? filter_bssid : own_mac;
        int is_group = (ra[0] & 0x01);

        if (!is_group) {
            /* Unicast: addressed to one of our BSSIDs -- or a deauth /
             * disassoc claiming to come from one (Addr3 == BSSID), aimed
             * at a station behind the hub. That is a forged AP->STA
             * deauth from the air (aireplay-ng -0): the VM AP never puts
             * its own frames on the air except through us, and those
             * echoes are hash-suppressed below. Forwarding it lets the
             * simulated client see the kick at once instead of only when
             * it next transmits. */
            int is_kick = (ftype == 0 && (fsub == 10 || fsub == 12) &&
                           frame_len >= 24 &&
                           addr_in_range(frame + 16, key, filter_mask));
            if (!is_kick && !addr_in_range(ra, key, filter_mask))
                return;
        } else {
            int is_probe_req = (ftype == 0 && fsub == 4);
            const uint8_t *bssid = frame + 16;   /* Addr3 (mgmt: == BSSID) */
            int have_bssid = (frame_len >= 24);
            if (!is_probe_req &&
                !(have_bssid && addr_in_range(bssid, key, filter_mask)))
                return;
        }
    }

    /* Echo check — drop frames we injected */
    if (echo_check(frame, frame_len)) {
        stats_echoes++;
        if (verbose)
            fprintf(stderr, "bridge: phys->hub: echo suppressed\n");
        return;
    }

    /* Remember who is really on the air: the transmitter of a unicast
     * frame to one of our BSSIDs that isn't itself one of our BSSIDs. */
    if (frame_len >= 16 && !(frame[4] & 0x01) &&
        ((frame[0] >> 2) & 0x3) != 1) {
        const uint8_t *key = have_filter_bssid ? filter_bssid : own_mac;
        if (addr_in_range(frame + 4, key, filter_mask) &&
            !addr_in_range(frame + 10, key, filter_mask) &&
            !(frame[10] & 0x01)) {
            uint64_t now = now_ms();
            if (hub_sta_known(frame + 10, now))
                stats_forged_ignored++;      /* forged in a virtual's name */
            else
                air_sta_seen(frame + 10, now, rt_info.has_signal,
                             rt_info.signal_dbm);
        }
        if (drv_sta_path[0]) {
            session_assoc_req(frame, frame_len);
            if (!block_ampdu && is_ba_action_frame(frame, frame_len))
                session_action(frame, frame_len, 0);
        }
    }

    /* Extract frame control to determine frame type */
    memcpy(&fc, frame, 2);

    /* Control frames: some lack Address 2 — skip those */
    if ((fc & IEEE80211_FC_TYPE_MASK) == IEEE80211_FC_TYPE_CTL) {
        if (!ctl_frame_has_addr2(fc))
            return;
    }

    /* Need at least 16 bytes to have Address 2 (offset 10, 6 bytes) */
    if (frame_len < 16)
        return;

    /* Build medium header */
    memset(&hdr, 0, sizeof(hdr));
    hdr.magic   = VWIFI_MAGIC;
    hdr.version = VWIFI_VERSION;
    hdr.frame_len = (uint16_t)frame_len;

    /* tx_mac = Address 2 (transmitter) at offset 10 */
    memcpy(hdr.tx_mac, frame + 10, 6);

    /* Rate: legacy from the rate field, HT from the MCS field (1-2 streams) */
    if (rt_info.has_mcs && rt_info.mcs < 16)
        hdr.rate_code = (rt_info.mcs_bw40 ? VWIFI_RC_HT40_NSS1_BASE
                                          : VWIFI_RC_HT20_NSS1_BASE) +
                        rt_info.mcs;
    else
        hdr.rate_code = rt_info.has_rate
                      ? rt_rate_to_code(rt_info.rate)
                      : VWIFI_DEFAULT_RATE;

    /* RSSI */
    hdr.rssi = rt_info.has_signal
             ? rt_info.signal_dbm
             : VWIFI_DEFAULT_RSSI;

    /* TSF */
    if (rt_info.has_tsft) {
        hdr.tsf_lo = (uint32_t)(rt_info.tsft & 0xFFFFFFFF);
        hdr.tsf_hi = (uint32_t)(rt_info.tsft >> 32);
    }

    /* Channel info: prefer radiotap channel, fall back to our config */
    hdr.channel_freq = rt_info.has_channel
                     ? rt_info.chan_freq
                     : chan_cfg.channel_freq;
    hdr.channel_flags     = chan_cfg.channel_flags;
    hdr.channel_bond_freq = chan_cfg.channel_bond_freq;
    hdr.center_freq1      = chan_cfg.center_freq1;
    hdr.center_freq2      = chan_cfg.center_freq2;

    /* flags: TTL = 0. A subframe of an air A-MPDU keeps the marker
     * (abi/vwifi.h), so the virtual AP's radio reports it as one and a
     * capture shows the aggregate. The last subframe is only known when
     * the capture radio says so; mt76 says so (it reports A-MPDU details
     * with the last-known flag), others leave the aggregate to close
     * when the next one starts. */
    hdr.flags = 0;
    if (rt_info.has_ampdu) {
        hdr.flags = VWIFI_FRAME_F_AMPDU |
                    ((rt_info.ampdu_ref & 0xffff) << VWIFI_FRAME_F_AMPDU_REF_SHIFT);
        if ((rt_info.ampdu_flags & RT_AMPDU_LAST_KNOWN) &&
            (rt_info.ampdu_flags & RT_AMPDU_IS_LAST))
            hdr.flags |= VWIFI_FRAME_F_AMPDU_LAST;
        stats_ph_ampdu++;
    }

    /* Send: [uint32_t len (net order)][header][frame] */
    msg_len = (uint32_t)(sizeof(hdr) + frame_len);
    len_be = htonl(msg_len);

    memcpy(sendbuf, &len_be, 4);
    memcpy(sendbuf + 4, &hdr, sizeof(hdr));
    memcpy(sendbuf + 4 + sizeof(hdr), frame, frame_len);

    if (write_all(hub_fd, sendbuf, 4 + msg_len) < 0) {
        if (errno == EPIPE || errno == ECONNRESET) {
            fprintf(stderr, "bridge: phys->hub: hub disconnected\n");
            g_running = 0;
            return;
        }
        /* Backpressure — drop frame, don't exit */
        return;
    }

    stats_phys_to_hub++;
    stats_ph_bytes += frame_len;

    if (is_blockack_frame(frame, frame_len)) {
        stats_ba_forwarded++;
        /* BlockAcks are low-rate, and seeing them IS the point of -K, so log
         * every one unconditionally -- no need to turn on the -v per-frame
         * firehose. Greppable as "bridge: BA". */
        log_blockack(frame, frame_len);
    } else if (verbose) {
        fprintf(stderr,
            "bridge: phys->hub: forwarded %zu bytes "
            "(rate=0x%02x rssi=%d ch=%u)\n",
            frame_len, hdr.rate_code, hdr.rssi, hdr.channel_freq);
    }
}

/* ================================================================
 *  Step 10: hub stream reassembly + main loop
 *
 *  The hub socket is a stream, so we need our own framing: read into
 *  a buffer, extract complete length-prefixed messages, and process
 *  each one.
 * ================================================================ */

static uint8_t hub_rxbuf[4 + VWIFI_HDR_SIZE + VWIFI_MAX_FRAME_SIZE];
static size_t  hub_rxlen;

static void handle_hub_data(void)
{
    ssize_t n;

    n = read(hub_fd, hub_rxbuf + hub_rxlen, sizeof(hub_rxbuf) - hub_rxlen);
    if (n <= 0) {
        if (n < 0 && (errno == EAGAIN || errno == EINTR))
            return;
        fprintf(stderr, "bridge: hub disconnected\n");
        g_running = 0;
        return;
    }
    hub_rxlen += (size_t)n;

    /* Process complete messages */
    while (hub_rxlen >= 4) {
        uint32_t payload_len = ntohl(*(uint32_t *)hub_rxbuf);

        /* Sanity check */
        if (payload_len > VWIFI_HDR_SIZE + VWIFI_MAX_FRAME_SIZE) {
            fprintf(stderr, "bridge: hub stream corrupt (len=%u), resetting\n",
                    payload_len);
            hub_rxlen = 0;
            break;
        }

        /* Need more data? */
        if (hub_rxlen < 4 + payload_len)
            break;

        process_hub_message(hub_rxbuf + 4, payload_len);

        /* Consume this message */
        size_t consumed = 4 + payload_len;
        hub_rxlen -= consumed;
        if (hub_rxlen > 0)
            memmove(hub_rxbuf, hub_rxbuf + consumed, hub_rxlen);
    }
}

/* ================================================================
 *  Usage / help
 * ================================================================ */

static void usage(const char *prog)
{
    fprintf(stderr,
        "Usage: %s <hub-socket-path> <interface> -c <channel> [options]\n"
        "\n"
        "  -c <channel>     Channel number (1-14, 36, 40, ...) or freq in MHz\n"
        "                   Values <= 200 are channel numbers, > 200 are MHz\n"
        "  -w <bandwidth>   Channel width (default: HT20):\n"
        "                   HT20, HT40+, HT40-, VHT80, VHT160, VHT80+80\n"
        "  -s <center2_mhz> Secondary 80MHz center freq (VHT80+80 only)\n"
        "  -n <node_id>     Node ID for hub registration (default: phys-<ifname>)\n"
        "  -b <bssid>       Relevance-filter on this BSSID instead of the\n"
        "                   interface MAC (two-radio setup: dedicated ACK radio\n"
        "                   holds MAC=BSSID, this radio does capture/inject)\n"
        "  -m <mask>        Relevance-filter address mask (1=care, 0=don't-care,\n"
        "                   default ff:ff:ff:ff:ff:ff). Forward a prefix-aligned\n"
        "                   BSSID set, e.g. -b 02:11:22:33:44:00 -m ff:ff:ff:ff:ff:00\n"
        "                   forwards 02:11:22:33:44:00..FF\n"
        "  -r <n>           Inject each critical downlink frame N times (default\n"
        "                   1; try 2-3 on a lossy/congested channel). Only\n"
        "                   management + EAPOL are duplicated; beacons and\n"
        "                   encrypted data are always injected once.\n"
        "  -R <mbps>        Legacy over-air downlink rate: 1,2,5.5,6,9,11,12,18,\n"
        "                   24,36,48,54, or 0=auto (default; echo the VM's rate).\n"
        "                   NOTE: ath9k_htc and stock mt76 IGNORE this and inject\n"
        "                   at ~1 Mbps -- use a Realtek rtl88xxau, or mt7921u with\n"
        "                   qemu-vwifi drivers/mt76-rate-inject.\n"
        "  -M <mcs>         Inject at HT MCS <0..31> (TX_FLAGS+MCS radiotap). On a\n"
        "                   Realtek rtl88xxau or patched mt7921u this gives real\n"
        "                   rates (MCS7=65Mbps);\n"
        "                   pick a moderate MCS (e.g. 4) for robustness. Overrides -R.\n"
        "  -L               Inject rate-less (no rate field; driver picks). On a\n"
        "                   rtl88xxau w/ rtw_monitor_disable_1m=1 => HT-MCS7/VHT-MCS9.\n"
        "  -D <n>           Inject each encrypted DATA frame <n> times (1..4,\n"
        "                   default 1). On a fast radio with airtime to spare,\n"
        "                   2-3 masks the NO_ACK downlink's air loss from TCP and\n"
        "                   lifts goodput toward the PHY rate (copies carry the\n"
        "                   retry bit; TCP dedups regardless).\n"
        "  -S <sec>         Print a periodic throughput report every <sec>s:\n"
        "                   per-direction fps/Mbps and inject drop counters\n"
        "                   (enobufs/eagain = silent downlink loss). SIGUSR1\n"
        "                   dumps on demand. 0 = off (default).\n"
        "  -U               Inject unicast frames expecting an ACK (one copy,\n"
        "                   hardware retries) instead of NO_ACK copies. ONLY\n"
        "                   for a radio that owns the BSSIDs (MT7921 with them\n"
        "                   in its own-address table); elsewhere every frame\n"
        "                   is retried to the limit. -r/-D then apply to\n"
        "                   group-addressed frames only.\n"
        "  -T <max>         With -U and -M on a single card: pick each air\n"
        "                   station's HT MCS (0..max) from its signal\n"
        "                   strength, stepping down after failed frames\n"
        "                   (radio TX-status). -M stays the rate for group\n"
        "                   frames and simulated clients.\n"
        "  -A               Forward ALL captured frames (disable the relevance\n"
        "                   filter; only for sniffing -- floods the hub on a\n"
        "                   busy channel)\n"
        "  -K               Forward BlockAcks (subtype 9) for our BSSID to the\n"
        "                   hub instead of dropping them (experimental: the\n"
        "                   downlink-ACK feedback for honest A-MPDU completion).\n"
        "                   Each BlockAck is decoded to stderr (TID/SSN/acked)\n"
        "                   without needing -v; grep 'bridge: BA'. Count also\n"
        "                   shown in the -S report as ba=<n>. (Implies -a.)\n"
        "  -a               Allow A-MPDU (802.11n Block-Ack) session setup between\n"
        "                   the AP and air stations. Default: answer every ADDBA\n"
        "                   Request with \"declined\" (no aggregation). With -U on\n"
        "                   the patched MT7612U driver (drivers/mt76x2u-inject)\n"
        "                   sessions work both ways: the card sends the downlink\n"
        "                   as A-MPDUs and the bridge sends BlockAckReqs for lost\n"
        "                   frames. On other cards the downlink stays single\n"
        "                   frames inside the session.\n"
        "  -g               With -U: don't use the patched driver's injection\n"
        "                   stations even if it is loaded (no TX status from an\n"
        "                   MT7612U, no downlink A-MPDU).\n"
        "  -C <iface>       Capture from <iface> instead of the inject\n"
        "                   interface (which then only injects). Use a\n"
        "                   monitor vif on the ACK radio: it decodes every\n"
        "                   uplink frame it ACKs. Echoes of our injections\n"
        "                   are suppressed by hash for 500 ms.\n"
        "  -v               Verbose logging\n"
        "  -h               This help\n"
        "\n"
        "Example:\n"
        "  sudo %s /tmp/vwifi.sock wlx90de801c625f -c 6 -v\n",
        prog, prog);
}

/* ================================================================
 *  main
 * ================================================================ */

int main(int argc, char *argv[])
{
    int opt;

    if (argc < 3) {
        usage(argv[0]);
        return 1;
    }

    hub_path = argv[1];
    ifname   = argv[2];

    /* Reset getopt to start scanning from argv[3] */
    optind = 3;

    while ((opt = getopt(argc, argv, "c:w:s:n:b:m:r:R:M:D:S:C:T:LAKUagvh")) != -1) {
        switch (opt) {
        case 'b': {
            unsigned int m[6];
            if (sscanf(optarg, "%x:%x:%x:%x:%x:%x",
                       &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) != 6) {
                fprintf(stderr, "bridge: bad -b BSSID: %s\n", optarg);
                return 1;
            }
            for (int i = 0; i < 6; i++)
                filter_bssid[i] = (uint8_t)m[i];
            have_filter_bssid = 1;
            break;
        }
        case 'm': {
            unsigned int m[6];
            if (sscanf(optarg, "%x:%x:%x:%x:%x:%x",
                       &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) != 6) {
                fprintf(stderr, "bridge: bad -m mask: %s\n", optarg);
                return 1;
            }
            for (int i = 0; i < 6; i++)
                filter_mask[i] = (uint8_t)m[i];
            break;
        }
        case 'c':
            channel_num = atoi(optarg);
            if (channel_num <= 0) {
                fprintf(stderr, "bridge: invalid channel: %s\n", optarg);
                return 1;
            }
            break;
        case 'w':
            bw_str = optarg;
            break;
        case 's':
            center2_mhz = atoi(optarg);
            break;
        case 'n':
            snprintf(node_id, sizeof(node_id), "%s", optarg);
            break;
        case 'r':
            inject_copies = atoi(optarg);
            if (inject_copies < 1 || inject_copies > 8) {
                fprintf(stderr, "bridge: -r must be 1..8: %s\n", optarg);
                return 1;
            }
            break;
        case 'R': {
            /* Legacy rate in Mbps -> radiotap 500 kbps units. 0 = auto. */
            int rt = (int)(atof(optarg) * 2 + 0.5);
            int ok = (rt == 0);
            for (size_t i = 0; i < NUM_RATES && !ok; i++)
                if (rate_map[i].rt_rate == rt)
                    ok = 1;
            if (!ok) {
                fprintf(stderr, "bridge: -R must be a legacy rate in Mbps "
                        "(1,2,5.5,6,9,11,12,18,24,36,48,54) or 0=auto: %s\n",
                        optarg);
                return 1;
            }
            inject_rate_rt = rt;
            break;
        }
        case 'M':
            inject_mcs = atoi(optarg);
            if (inject_mcs < 0 || inject_mcs > 31) {
                fprintf(stderr, "bridge: -M must be an HT MCS 0..31: %s\n",
                        optarg);
                return 1;
            }
            break;
        case 'L':
            inject_rateless = 1;
            break;
        case 'D':
            data_copies = atoi(optarg);
            if (data_copies < 1 || data_copies > 4) {
                fprintf(stderr, "bridge: -D must be 1..4: %s\n", optarg);
                return 1;
            }
            break;
        case 'S':
            stats_interval = atoi(optarg);
            if (stats_interval < 0) {
                fprintf(stderr, "bridge: -S must be >= 0: %s\n", optarg);
                return 1;
            }
            break;
        case 'A':
            forward_all = 1;
            break;
        case 'U':
            ack_unicast = 1;
            break;
        case 'T':
            rate_max_mcs = atoi(optarg);
            if (rate_max_mcs < 0 || rate_max_mcs > 7) {
                fprintf(stderr, "bridge: -T must be 0..7: %s\n", optarg);
                return 1;
            }
            break;
        case 'K':
            forward_blockack = 1;
            block_ampdu = 0;   /* observing BlockAcks requires a live BA session */
            break;
        case 'a':
            block_ampdu = 0;
            break;
        case 'g':
            drv_sta_off = 1;
            break;
        case 'C':
            cap_ifname = optarg;
            break;
        case 'v':
            verbose = 1;
            break;
        case 'h':
            usage(argv[0]);
            return 0;
        default:
            usage(argv[0]);
            return 1;
        }
    }

    if (rate_max_mcs >= 0 && (!ack_unicast || inject_mcs < 0 || cap_ifname)) {
        fprintf(stderr, "bridge: -T needs -U and -M, and no -C (TX status comes "
                "back on the injecting radio); rate control off\n");
        rate_max_mcs = -1;
    }

    if (channel_num == 0) {
        fprintf(stderr, "bridge: -c <channel> is required\n");
        usage(argv[0]);
        return 1;
    }

    /* Default node ID */
    if (node_id[0] == '\0')
        snprintf(node_id, sizeof(node_id), "phys-%s", ifname);

    /* Install signal handlers */
    signal(SIGINT,  sig_handler);
    signal(SIGTERM, sig_handler);
    signal(SIGPIPE, SIG_IGN);
    signal(SIGUSR1, sigusr1_handler);   /* dump stats on demand */

    fprintf(stderr, "bridge: hub=%s iface=%s channel=%d bw=%s node=%s\n",
            hub_path, ifname, channel_num, bw_str, node_id);
    if (inject_mcs >= 0)
        fprintf(stderr, "bridge: inject HT MCS%d copies=%d data-copies=%d\n",
                inject_mcs, inject_copies, data_copies);
    else if (inject_rateless)
        fprintf(stderr, "bridge: inject rate-less (driver default) copies=%d "
                "data-copies=%d\n", inject_copies, data_copies);
    else if (inject_rate_rt)
        fprintf(stderr, "bridge: inject rate=%.1f Mbps (fixed legacy) copies=%d "
                "data-copies=%d\n", inject_rate_rt / 2.0, inject_copies, data_copies);
    else
        fprintf(stderr, "bridge: inject rate=auto (echo VM legacy rate) "
                "copies=%d data-copies=%d\n", inject_copies, data_copies);
    if (ack_unicast)
        fprintf(stderr, "bridge: unicast injected expecting an ACK (hardware "
                "retries, one copy); copies apply to group frames only\n");
    if (rate_max_mcs >= 0)
        fprintf(stderr, "bridge: per-station rate control up to MCS %d "
                "(signal + TX status)\n", rate_max_mcs);

    /* Compute channel/bandwidth configuration */
    if (compute_channel_config() < 0)
        return 1;

    if (verbose) {
        fprintf(stderr,
            "bridge: freq=%u flags=0x%04x bond=%u cf1=%u cf2=%u "
            "range=[%u-%u]\n",
            chan_cfg.channel_freq, chan_cfg.channel_flags,
            chan_cfg.channel_bond_freq, chan_cfg.center_freq1,
            chan_cfg.center_freq2, chan_cfg.freq_lo, chan_cfg.freq_hi);
    }
    /* Connect to the hub */
    hub_fd = connect_hub(hub_path);
    if (hub_fd < 0) {
        fprintf(stderr, "bridge: is vwifi-medium running at %s?\n",
                hub_path);
        return 1;
    }
    if (send_hello(hub_fd, node_id) < 0) {
        close(hub_fd);
        return 1;
    }
    /* Increase socket send buffer to handle burst captures */
    {
        int sndbuf = 1024 * 1024;
        setsockopt(hub_fd, SOL_SOCKET, SO_SNDBUF, &sndbuf, sizeof(sndbuf));
    }
    fprintf(stderr, "bridge: connected to hub %s (fd=%d, node=%s)\n",
            hub_path, hub_fd, node_id);
    /* The patched MT7612U driver's injection stations (see drv_sta_path). */
    if (ack_unicast && !drv_sta_off) {
        char link[256], ppath[300];
        snprintf(ppath, sizeof ppath, "/sys/class/net/%s/phy80211", ifname);
        ssize_t ln = readlink(ppath, link, sizeof link - 1);
        if (ln > 0) {
            link[ln] = '\0';
            const char *phy = strrchr(link, '/');
            phy = phy ? phy + 1 : link;
            snprintf(drv_sta_path, sizeof drv_sta_path,
                     "/sys/kernel/debug/ieee80211/%s/mt76/inject_sta", phy);
            if (access(drv_sta_path, W_OK) != 0)
                drv_sta_path[0] = '\0';
        }
        if (drv_sta_path[0]) {
            drv_sta_cmd("flush\n");
            fprintf(stderr, "bridge: driver injection stations (%s): TX status "
                    "per frame%s\n", drv_sta_path,
                    block_ampdu ? "" : ", A-MPDU in Block Ack sessions");
        }
    }

    /* Validate monitor mode and open raw capture/inject socket */
    if (check_monitor_mode(ifname) < 0)
        goto out;
    raw_fd = open_raw_socket(ifname);
    if (raw_fd < 0)
        goto out;
    fprintf(stderr, "bridge: %s raw socket opened (fd=%d)\n", ifname, raw_fd);
    if (cap_ifname) {
        uint8_t inject_mac[6];
        memcpy(inject_mac, own_mac, 6);
        if (check_monitor_mode(cap_ifname) < 0)
            goto out;
        cap_fd = open_raw_socket(cap_ifname);
        if (cap_fd < 0)
            goto out;
        memcpy(own_mac, inject_mac, 6);   /* filter key stays the inject MAC */
        fprintf(stderr, "bridge: capturing from %s (fd=%d), injecting on %s\n",
                cap_ifname, cap_fd, ifname);
    }
    fprintf(stderr, "bridge: running — bridging %s <-> %s\n", ifname, hub_path);

    /* Main poll loop */
    {
        struct pollfd pfds[3];
        struct timespec last_report;
        pfds[1].fd = hub_fd;   pfds[1].events = POLLIN;
        clock_gettime(CLOCK_MONOTONIC, &last_report);

        while (g_running) {
            /* Periodic (-S) or on-demand (SIGUSR1) throughput report. */
            if (stats_interval || stats_dump_now) {
                struct timespec now;
                clock_gettime(CLOCK_MONOTONIC, &now);
                double ms = (now.tv_sec - last_report.tv_sec) * 1000.0
                          + (now.tv_nsec - last_report.tv_nsec) / 1e6;
                if (stats_dump_now) {
                    stats_report(ms);
                    stats_dump_now = 0;
                    last_report = now;
                } else if (ms >= stats_interval * 1000.0) {
                    stats_report(ms);
                    last_report = now;
                }
            }

            /* A capture-interface flap (mt76 USB reset) is recoverable: reopen
             * the raw socket rather than tearing the whole bridge down. */
            if (raw_needs_reopen) {
                reopen_raw_socket();
                raw_needs_reopen = 0;
                if (!g_running)
                    break;
            }

            pfds[0].fd = cap_fd >= 0 ? cap_fd : raw_fd;
            pfds[0].events = POLLIN;
            pfds[0].revents = 0;
            pfds[1].revents = 0;
            /* -U queue waiting on the radio: wake when the send buffer drains
             * (raw_fd is pfds[0] in single-card mode, else a third entry). */
            int npfd = 2;
            int want_out = ack_unicast && txq_total && raw_fd >= 0;
            if (want_out && pfds[0].fd == raw_fd) {
                pfds[0].events |= POLLOUT;
            } else if (want_out) {
                pfds[2].fd = raw_fd; pfds[2].events = POLLOUT; pfds[2].revents = 0;
                npfd = 3;
            }

            int nready = poll(pfds, npfd, want_out ? 50 : 1000);
            if (nready < 0) {
                if (errno == EINTR)
                    continue;
                perror("bridge: poll");
                break;
            }

            /* Hub -> physical */
            if (pfds[1].revents & POLLIN)
                handle_hub_data();

            /* Physical -> hub */
            if (pfds[0].revents & POLLIN) {
                for (int k = 0; k < 256; k++) {
                    phys_got = 0;
                    handle_phys_data();
                    if (!phys_got || raw_needs_reopen)
                        break;
                }
            }

            drv_sta_tick(now_ms());

            /* Queued downlink: send what the radio has room for (also on the
             * 50 ms timeout, so stale frames age out without new traffic). */
            if (ack_unicast && txq_total)
                txq_flush();

            /* Capture interface error (flap): reopen on the next iteration. */
            if (pfds[0].revents & (POLLERR | POLLHUP | POLLNVAL))
                raw_needs_reopen = 1;

            /* Hub disconnect is fatal */
            if (pfds[1].revents & (POLLERR | POLLHUP)) {
                fprintf(stderr, "bridge: hub connection lost\n");
                break;
            }
        }
    }

    /* Normal shutdown (reached after main loop exits) */
    fprintf(stderr, "bridge: shutting down\n");
    stats_report(0);

out:
    if (drv_sta_path[0])
        drv_sta_cmd("flush\n");
    if (hub_fd >= 0) close(hub_fd);
    if (raw_fd >= 0) close(raw_fd);
    if (cap_fd >= 0) close(cap_fd);
    return 0;
}
