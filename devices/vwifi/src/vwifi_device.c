/*
 * vwifi-virt — portable device logic
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * This file implements the device's behavior in a form that is
 * independent of QEMU or libvfio-user. All interaction with the
 * host environment (DMA, IRQ raise, medium socket, logging) goes
 * through the vwifi_backend_ops vtable. See vwifi_backend.h.
 *
 * A concrete backend (currently vwifi_qemu.c, planned:
 * vwifi_vfio_user.c) constructs a vwifi_dev via vwifi_dev_init()
 * and drives it via the four public entry points:
 *
 *   vwifi_reg_read()          — guest MMIO read at register offset
 *   vwifi_reg_write()         — guest MMIO write at register offset
 *   vwifi_medium_rx_bytes()   — bytes arrived on the hub socket
 *   vwifi_medium_link_event() — hub socket opened/closed
 *
 * Everything else — ring processing, opcode dispatch, event
 * generation — happens synchronously inside those four calls.
 * The device is single-threaded from its own perspective.
 */

#include <string.h>
#include <errno.h>
/*
 * htonl/ntohl for the wire length prefix. POSIX puts these in
 * <arpa/inet.h>, which does not exist on Windows. The portable core is
 * deliberately free of platform network headers (and of <winsock2.h> in
 * particular), so on Windows — where every target is little-endian, just
 * like the hosts the Linux/QEMU build runs on — map them to the MSVC
 * byte-swap intrinsic, which produces byte-for-byte identical output.
 */
#if defined(_WIN32)
#  include <stdlib.h>     /* _byteswap_ulong */
#  define htonl(x) _byteswap_ulong((unsigned long)(x))
#  define ntohl(x) _byteswap_ulong((unsigned long)(x))
#else
#  include <arpa/inet.h>  /* htonl/ntohl — no other network deps */
#endif

#include "vwifi_device.h"
#include "vwifi_abi.h"      /* device <-> guest driver PCI contract */
#include "vwifi_crypto.h"
#include "vwifi.h"          /* medium wire protocol, shared with the hub */

/*
 * Reassembly buffer for the medium socket.
 *
 * The shared header's default (VWIFI_RXBUF_SIZE) holds exactly one
 * length-prefixed message.  Hold two, so a message that straddles a
 * read() boundary can be buffered whole alongside the tail of the
 * previous one without a second pass.
 */
#define VWIFI_VIRT_RXBUF_SIZE   (2 * VWIFI_MSG_SLOT_SIZE)

/* ============================================================
 * Public state layout
 *
 * The struct is defined here (not in the header) because backends
 * embed it by inclusion in their own state — they see it fully.
 * The device logic accesses only these fields.
 * ============================================================ */

/* Ring bookkeeping (device side). */
struct vwifi_ring {
    uint64_t base_gpa;
    uint32_t size;
    uint32_t mask;
    uint32_t next_idx;
    uint32_t desc_size;
    bool     enabled;
    const char *name;
};

/* ============================================================
 * BSS table
 *
 * Populated from beacons and probe responses seen on the medium.
 * Entries age out after VWIFI_BSS_TTL_US without a re-sighting.
 * Raw IEs from the last-seen frame are kept so the driver can hand
 * them to the OS (Windows needs them for the BSS entry TLV).
 * ============================================================ */

#define VWIFI_BSS_MAX        64
/* Large enough for a full beacon: 802.11 hdr (24) + fixed params (12) +
 * a generous IE set. Real beacons with HT/VHT/RSN/vendor IEs run to a
 * few hundred bytes. */
#define VWIFI_BSS_FRAME_MAX  768
#define VWIFI_BSS_TTL_US     (30ULL * 1000 * 1000)   /* 30 seconds */

struct vwifi_bss {
    bool     valid;
    uint64_t last_seen_us;

    uint8_t  bssid[6];
    uint16_t channel_freq;
    int8_t   rssi;
    uint32_t beacon_period_tu;
    uint16_t capability_info;
    uint64_t tsf;

    uint16_t ssid_len;
    uint8_t  ssid[33];

    /* The complete beacon AND probe-response frames as seen on the air,
     * kept apart rather than one overwriting the other.
     *
     * WDI's BSS entry has a separate byte blob for each --
     * WDI_TLV_BEACON_FRAME and WDI_TLV_PROBE_RESPONSE_FRAME -- and the
     * OS parses the IEs itself, so keep whole frames rather than IE
     * tails.
     *
     * One slot used to hold whichever arrived last, and during a scan
     * that is always the probe response: the probe request goes out at
     * the start of the dwell and the reply follows immediately, while
     * the beacon is somewhere in the next beacon interval. So every BSS
     * this device has ever reported was a probe response, and the
     * Windows driver has never once had a beacon to hand up. */
    uint16_t beacon_len;
    uint8_t  beacon[VWIFI_BSS_FRAME_MAX];
    uint16_t probe_len;
    uint8_t  probe[VWIFI_BSS_FRAME_MAX];

    /* Which frame types have already been reported during the current
     * scan, so we emit per BSS per frame type rather than one event per
     * beacon received.
     *
     * A bitmask rather than a bool because the two frames do not arrive
     * together. A scan dwell gets the probe response immediately -- it
     * is a reply to our own probe request -- and the beacon somewhere
     * in the following beacon interval, which for a 100 TU AP is 102.4
     * ms against a 100 ms dwell. With a single "reported" flag the
     * probe response always won the race and the beacon, when one was
     * heard at all, was held back until some later scan. */
    uint8_t  reported_this_scan;
};

#define VWIFI_BSS_RPT_BEACON  0x1
#define VWIFI_BSS_RPT_PROBE   0x2
#define VWIFI_BSS_RPT_ALL     (VWIFI_BSS_RPT_BEACON | VWIFI_BSS_RPT_PROBE)

/* Scan state machine. */
enum vwifi_scan_state {
    VWIFI_SCAN_IDLE = 0,
    VWIFI_SCAN_DWELL,       /* parked on a channel, collecting */
};

#define VWIFI_SCAN_MAX_CHANNELS  16

struct vwifi_scan {
    enum vwifi_scan_state state;
    uint16_t channels[VWIFI_SCAN_MAX_CHANNELS];  /* freqs to visit */
    uint8_t  num_channels;
    uint8_t  cur_channel;                        /* index into channels[] */
    uint16_t dwell_ms;
    bool     active;                             /* send probe requests */

    /* Directed-scan SSID list. */
    uint8_t  num_ssids;
    uint8_t  ssid_len[4];
    uint8_t  ssids[4][33];

    /* Channel to restore when the scan finishes. */
    struct vwifi_channel saved_channel;

    /* We told the AP we were dozing before leaving its channel (a Null
     * frame with the PM bit), and owe it a wake-up when we are back. */
    bool     ps_hold;
};

/* ============================================================
 * Key store
 *
 * WPA2-PSK installs two keys after the 4-way handshake:
 *   PTK (pairwise) — unicast traffic to/from the AP
 *   GTK (group)    — broadcast/multicast from the AP
 * Each direction keeps its own packet number space. TX PN increments
 * per frame; RX PN is a replay high-water mark.
 * ============================================================ */

struct vwifi_key_slot {
    bool     valid;
    uint16_t cipher;                       /* VWIFI_CIPHER_* */
    uint8_t  key_idx;
    union {                                /* expanded key, by cipher */
        struct vwifi_aes128 aes;           /* CCMP-128, BIP-CMAC-128 */
        struct vwifi_gcm256 gcm;           /* GCMP-256, BIP-GMAC-256 */
    };
    uint8_t  tx_pn[VWIFI_PN_LEN];          /* next PN to transmit */
    uint8_t  rx_pn[VWIFI_PN_LEN];          /* highest PN seen */
    bool     rx_pn_valid;
    /* Protected management frames count separately on receive. */
    uint8_t  rx_mgmt_pn[VWIFI_PN_LEN];
    bool     rx_mgmt_pn_valid;
};

struct vwifi_keys {
    struct vwifi_key_slot pairwise;        /* PTK */
    struct vwifi_key_slot group[4];        /* GTK, indexed by key id */
    struct vwifi_key_slot igtk[2];         /* IGTK, key ids 4 and 5 */
};

/* ============================================================
 * Timer scheduling
 *
 * The backend gives us exactly one one-shot timer, but three things
 * want deadlines: the scan dwell, the connect exchange timeout, and
 * (Phase 5) periodic beacon transmission. Rather than widen the
 * backend vtable — which every future backend would have to
 * implement — the device multiplexes them itself: each subsystem
 * publishes an absolute deadline, and we arm the host timer for
 * whichever is earliest.
 *
 * A deadline of 0 means "inactive".
 * ============================================================ */

struct vwifi_timers {
    uint64_t scan_us;      /* next scan channel hop */
    uint64_t conn_us;      /* auth/assoc response timeout */
    uint64_t beacon_us;    /* next beacon transmission */
    uint64_t saq_us;       /* SA Query retry */
};

/* ============================================================
 * SoftAP (Phase 5)
 *
 * Lets a Windows guest host a network rather than only join one,
 * which makes the virtual medium symmetric: either end of a link can
 * be a Windows VM, or a Linux VM, or the host radio.
 *
 * The device owns the AP-side 802.11 state machine for the same
 * reason it owns the STA side — it can be tested without a Windows
 * guest in the loop.
 *
 * What the device does:
 *   - transmits beacons on a timer
 *   - answers probe requests with probe responses
 *   - answers auth requests (Open System) and assoc requests
 *   - tracks associated stations and their keys
 *   - bridges data frames: STA -> AP -> driver, driver -> AP -> STA
 *
 * What it does not do: the 4-way handshake. Exactly as on the STA
 * side, that runs in the OS (hostapd's authenticator equivalent) over
 * EAPOL frames we pass through in the clear; we just install the keys
 * the OS hands down.
 * ============================================================ */

#define VWIFI_AP_MAX_STA     16
#define VWIFI_AP_IE_MAX     512

struct vwifi_ap_sta {
    bool     valid;
    uint8_t  mac[6];
    uint16_t aid;
    bool     authenticated;
    bool     associated;
    uint64_t last_seen_us;

    /* Per-station pairwise key, installed by the OS after its 4-way
     * handshake completes with this peer. */
    struct vwifi_key_slot ptk;
};

struct vwifi_ap {
    bool     running;
    uint16_t ssid_len;
    uint8_t  ssid[33];
    uint16_t channel_freq;
    uint16_t beacon_interval_tu;    /* in 1024us Time Units */
    uint16_t dtim_period;

    /* Extra IEs the driver wants in beacons and probe responses —
     * for WPA2 this carries the RSN element, which is how a joining
     * station learns the network is protected and which ciphers to
     * negotiate. */
    uint16_t ie_len;
    uint8_t  ies[VWIFI_AP_IE_MAX];

    struct vwifi_ap_sta sta[VWIFI_AP_MAX_STA];
    uint16_t next_aid;

    /* Group key for broadcast/multicast downlink. */
    struct vwifi_key_slot gtk;
};

/* ============================================================
 * Connect / association state machine
 *
 * With SAE the first step is instead an exchange with the OS supplicant
 * and the AP (CONN_SAE; see struct vwifi_sae_auth in the ABI header).
 *
 * op_connect -> send Auth Request  -> AUTH_SENT
 *   Auth Response (status 0)       -> send Assoc Request -> ASSOC_SENT
 *   Assoc Response (status 0)      -> ASSOCIATED, emit ASSOC_RESULT
 *   any failure / timeout          -> IDLE, emit ASSOC_RESULT w/ status
 *
 * Once ASSOCIATED the RX path accepts data frames to/from the BSSID
 * and the TX path accepts frames for it. Whether either direction is
 * converted to or from 802.3 is the driver's choice, not a property
 * of this state machine: VWIFI_CTRL_RX_80211 asks for MPDUs on
 * receive, VWIFI_TX_F_80211 declares them on transmit, and the
 * Windows WDI driver sets both because its stack converts above the
 * miniport. Without them the device converts, which is what the Linux
 * driver and the tests use.
 * ============================================================ */

enum vwifi_conn_state {
    VWIFI_CONN_IDLE = 0,
    VWIFI_CONN_AUTH_SENT,
    VWIFI_CONN_SAE,            /* SAE exchange; see struct vwifi_sae_auth */
    VWIFI_CONN_ASSOC_SENT,
    VWIFI_CONN_ASSOCIATED,
};

/* How long to wait for an Auth/Assoc Response before giving up.
 *
 * Armed once for the Auth Response and again for the Assoc Response, so
 * a connect has this long per stage rather than in total.
 *
 * It was 1000, and that is too short for a real AP on the other side of
 * the medium. Measured against OpenWrt/hostapd, with the two clocks
 * lined up:
 *
 *   driver   WDI_TASK_CONNECT                       t
 *   driver   ASSOCIATION_RESULT status=16           t + 1.000 s
 *   hostapd  authenticated                          18:27:41
 *   hostapd  associated (aid 1)                     18:27:43
 *   hostapd  AP-STA-CONNECTED                       18:27:43
 *
 * The AP answered and the association SUCCEEDED. This device gave up at
 * exactly its one-second mark while hostapd was still working through
 * an exchange that took about two seconds end to end. The station then
 * reported a failure for a connection the AP considered up, which is
 * the worst of both: the guest sees "the AP never answered" and the AP
 * sees an associated station.
 *
 * It presented as an intermittent connect failure -- alternating runs,
 * identical driver -- because it is a race against however long the AP
 * happens to take, and hostapd is not always slow.
 *
 * Five seconds is well clear of the two observed and still bounded.
 * A virtual medium carrying frames through a userspace controller to
 * another VM has no business being held to on-air timings; the point of
 * this timer is to fail eventually, not quickly. */
#define VWIFI_CONN_TIMEOUT_MS  5000

/* SAE frames are retransmitted by this device (the OS supplicant only
 * supplies their contents). Three tries a second apart. */
#define VWIFI_SAE_RETRY_MS     1000
#define VWIFI_SAE_TRIES        3
#define VWIFI_SAE_FRAME_MAX    1024

/* SA Query: asked when an unprotected deauth claims the AP forgot us.
 * No answer to any of them means it did. */
#define VWIFI_SAQ_RETRY_MS     200
#define VWIFI_SAQ_TRIES        5

/* Max association-response IEs we keep to hand back to the driver. */
#define VWIFI_ASSOC_IE_MAX  512

struct vwifi_conn {
    enum vwifi_conn_state state;

    uint8_t  bssid[6];
    uint16_t ssid_len;
    uint8_t  ssid[33];
    uint16_t channel_freq;
    uint16_t auth_algo;
    uint16_t cipher_pairwise;
    uint16_t cipher_group;
    uint16_t akm_suite;
    uint8_t  akm_sel;          /* the 00-0F-AC suite chosen for it */
    uint16_t aid;

    /* IEs the driver asked us to include in the Assoc Request. */
    uint16_t req_ie_len;
    uint8_t  req_ies[VWIFI_ASSOC_IE_MAX];
    /* The BODY of the association request this device actually sent:
     * capability info and listen interval, then SSID, rates, the RSN
     * element it builds itself, and any driver-supplied vendor
     * elements. No 802.11 header -- see conn_send_assoc_req for why
     * that matters. Reported back with the association result because
     * a supplicant cannot run a four-way handshake without knowing
     * which RSN element was exchanged. */
    uint8_t  sent_frame[VWIFI_ASSOC_IE_MAX];
    uint16_t sent_frame_len;

    /* Management-frame protection negotiated: asked for, and offered by
     * the AP (always, with SAE). Never on for an AP that lacks it -- we
     * would ignore its deauths, all of which are unprotected. */
    bool     mfp;

    /* SAE: the authentication frame we last sent, for retransmission. */
    uint8_t  sae_frame[VWIFI_SAE_FRAME_MAX];
    uint16_t sae_len;
    uint16_t sae_trans;        /* 0 nothing sent yet, 1 commit, 2 confirm */
    uint8_t  sae_tries;
    bool     sae_wait_host;    /* the next move is the supplicant's */
    bool     sae_h2e;          /* commit used hash-to-element */

    uint16_t saq_tid;
    uint8_t  saq_tries;        /* 0 = no SA Query running */
};

struct vwifi_dev {
    /* Backend vtable + opaque backend state pointer. */
    const struct vwifi_backend_ops *ops;
    void *be;

    /* Node identity for logging; owned by the backend. */
    const char *node_id;
    bool        verbose;

    /* Extra flag byte appended to the hub hello (VWIFI_HELLO_FLAG_*).
     * 0 for the native QEMU/vfio paths. A backend whose uplink is a TCP
     * connection to a remote hub sets VWIFI_HELLO_FLAG_NODE here (via
     * vwifi_set_hello_flags), so the hub treats this single radio as a
     * channel-filtered node rather than an inter-hub bridge trunk. */
    uint8_t     hello_flags;

    /* MMIO register shadow. */
    uint32_t regs[VWIFI_MMIO_SIZE / 4];

    /* Decoded control registers. */
    uint32_t ctrl;
    uint32_t status;
    uint32_t irq_mask;
    uint32_t irq_status;

    /* Four rings. */
    struct vwifi_ring ctrl_req;
    struct vwifi_ring ctrl_rsp;
    struct vwifi_ring tx;
    struct vwifi_ring rx;

    /* Operating state. */
    uint32_t op_mode;
    uint32_t raw_filter;
    struct vwifi_channel channel;
    uint8_t  sta_mac[6];

    /* Scan + BSS table. */
    struct vwifi_scan scan;
    struct vwifi_bss  bss[VWIFI_BSS_MAX];

    /* Connection state. */
    struct vwifi_conn conn;

    /* Installed cipher keys (Phase 4). */
    struct vwifi_keys keys;

    /* SoftAP state (Phase 5). */
    struct vwifi_ap ap;

    /* Multiplexed timer deadlines. */
    struct vwifi_timers timers;

    /* 802.11 transmit sequence counter (12-bit, in seq ctrl field). */
    uint16_t seq_num;

    /* Medium RX reassembly. */
    uint8_t  rxbuf[VWIFI_VIRT_RXBUF_SIZE];
    uint32_t rxbuf_len;

    /* Stats. */
    uint32_t frames_tx;
    uint32_t frames_rx;
    uint32_t drops;
};

static void vwifi_raise_irq(struct vwifi_dev *d, unsigned vec);
static bool post_rsp(struct vwifi_dev *d,
                     const struct vwifi_ctrl_rsp_desc *rsp,
                     const void *payload, uint32_t payload_len);
static bool frame_is_beacon_or_probe_resp(const uint8_t *frame, uint16_t len);
static void bss_observe(struct vwifi_dev *d,
                        const struct vwifi_frame_hdr *hdr,
                        const uint8_t *frame, uint16_t frame_len);
static void medium_send_frame(struct vwifi_dev *d, const uint8_t *frame,
                              uint16_t frame_len, uint8_t rate_code,
                              uint16_t channel_freq, uint64_t tsf_us,
                              bool inject);
static void conn_timeout(struct vwifi_dev *d);
static void saq_tick(struct vwifi_dev *d);
static bool conn_exchanging(const struct vwifi_dev *d);
static void sta_send_null_pm(struct vwifi_dev *d, bool pm);
static bool conn_rx_mgmt(struct vwifi_dev *d,
                         const uint8_t *frame, uint16_t frame_len);
static bool sta_is_our_data_frame(const struct vwifi_dev *d,
                                  const uint8_t *frame, uint16_t frame_len);
static uint16_t sta_rx_80211_to_8023(struct vwifi_dev *d,
                                     const uint8_t *frame, uint16_t frame_len,
                                     uint8_t *out, uint16_t out_cap);
static uint16_t sta_tx_8023_to_80211(struct vwifi_dev *d,
                                     const uint8_t *eth, uint16_t eth_len,
                                     uint8_t *out, uint16_t out_cap);
struct vwifi_key_slot;
static struct vwifi_key_slot *key_slot_for_rx(struct vwifi_dev *d,
                                              const uint8_t *frame,
                                              uint8_t key_id);
static int slot_encrypt(struct vwifi_key_slot *ks, uint8_t *frame,
                        size_t len, size_t cap);
static int slot_decrypt(const struct vwifi_key_slot *ks, uint8_t *frame,
                        size_t len);
static void timers_rearm(struct vwifi_dev *d);
static void timer_set_rel(struct vwifi_dev *d, uint64_t *slot, uint32_t ms);
static void timer_clear(struct vwifi_dev *d, uint64_t *slot);
static void ap_beacon_tick(struct vwifi_dev *d, uint64_t due_us);
static bool ap_rx_mgmt(struct vwifi_dev *d,
                       const uint8_t *frame, uint16_t frame_len);
static unsigned freq_to_chan(uint16_t freq);

/* ============================================================
 * Logging helpers — thin wrappers that route through the vtable.
 * ============================================================ */

/* (3, 4): fmt is argument 3 and the varargs start at 4. Unlike the
 * vtable member, this one takes them inline, so the second number is a
 * real position rather than 0. Annotating it also makes the compiler
 * format-check every VWIFI_ERR/WARN/INFO/TRACE call site below. */
static void VWIFI_PRINTF_FMT(3, 4)
vwifi_logf(struct vwifi_dev *d, enum vwifi_log_level lvl,
           const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    d->ops->log(d->be, d, lvl, fmt, ap);
    va_end(ap);
}

#define VWIFI_ERR(d, ...)   vwifi_logf((d), VWIFI_LOG_ERR,   __VA_ARGS__)
#define VWIFI_WARN(d, ...)  vwifi_logf((d), VWIFI_LOG_WARN,  __VA_ARGS__)
#define VWIFI_INFO(d, ...)  vwifi_logf((d), VWIFI_LOG_INFO,  __VA_ARGS__)
#define VWIFI_TRACE(d, ...) \
    do { if ((d)->verbose) vwifi_logf((d), VWIFI_LOG_TRACE, __VA_ARGS__); } while (0)

/* ============================================================
 * Small helpers
 * ============================================================ */

static inline bool is_pow2(uint32_t v) { return v && !(v & (v - 1)); }

static void ring_reset(struct vwifi_ring *r, const char *name, uint32_t desc_size)
{
    r->base_gpa  = 0;
    r->size      = 0;
    r->mask      = 0;
    r->next_idx  = 0;
    r->desc_size = desc_size;
    r->enabled   = false;
    r->name      = name;
}

static uint64_t ring_desc_gpa(const struct vwifi_ring *r, uint32_t idx)
{
    return r->base_gpa + (uint64_t)(idx & r->mask) * r->desc_size;
}

/* ============================================================
 * IRQ management
 * ============================================================ */

static void vwifi_raise_irq(struct vwifi_dev *d, unsigned vec)
{
    if (vec >= VWIFI_NUM_VECTORS) return;
    if (!(d->ctrl & VWIFI_CTRL_IRQ_ENABLE)) return;
    if (d->irq_mask & (1u << vec)) return;

    d->irq_status |= (1u << vec);
    d->regs[VWIFI_REG_IRQ_STATUS / 4] = d->irq_status;

    d->ops->raise_irq(d->be, vec);
}

/* ============================================================
 * Medium I/O — send-side wrapping in vwifi_frame_hdr v2.
 * The hub hello is triggered externally by vwifi_medium_link_event.
 * ============================================================ */

/*
 * Register with the hub.
 *
 * Wire format per abi/vwifi.h:
 *   [uint32 net len][uint32 VWIFI_HELLO_MAGIC][node_id\0][flags?]
 *
 * Only the length prefix is in network byte order — the magic goes out
 * in host order, because the hub compares the raw uint32 without
 * ntohl().  The trailing optional flags byte is deliberately omitted so
 * the hub reads flags = 0, i.e. NOT VWIFI_HELLO_FLAG_PHYSICAL: this is
 * a simulated station, not a real radio, so it stays subject to the
 * hub's propagation model.  Only the physical bridge sets that flag.
 */
void vwifi_medium_hello(struct vwifi_dev *d)
{
    const char *id = d->node_id ? d->node_id : "vwifi-virt";
    size_t id_len = strlen(id) + 1;
    uint32_t magic = VWIFI_HELLO_MAGIC;
    uint32_t payload_len;
    uint32_t len_be;
    uint8_t  buf[8 + 128];
    uint32_t off = 0;

    if (id_len > sizeof(buf) - 8) id_len = sizeof(buf) - 8;

    /* Optional trailing flags byte (see vwifi_dev.hello_flags). */
    payload_len = 4 + (uint32_t)id_len + (d->hello_flags ? 1u : 0u);
    len_be = htonl(payload_len);

    memcpy(buf + off, &len_be, 4); off += 4;
    memcpy(buf + off, &magic,  4); off += 4;
    memcpy(buf + off, id, id_len); off += id_len;
    if (d->hello_flags)
        buf[off++] = d->hello_flags;

    (void)d->ops->medium_send(d->be, buf, off);

    VWIFI_TRACE(d, "hello sent to hub (node_id=%s)", id);
    d->status |= VWIFI_STATUS_LINK_UP;
    d->regs[VWIFI_REG_STATUS / 4] = d->status;
}

/* Extract the transmitter address (addr2) from an 802.11 frame, if it
 * has one. Management and data frames carry addr2 at offset 10 (after
 * the 2-byte frame control, 2-byte duration, and 6-byte addr1). Some
 * control frames (ACK, CTS) have no addr2 — for those we fall back to
 * the station MAC. Returns true if addr2 was extracted. */
static bool frame_get_addr2(const uint8_t *frame, uint16_t frame_len,
                            uint8_t out_mac[6])
{
    uint8_t type, subtype;

    if (frame_len < 16) return false;   /* need through addr2 */

    type    = (frame[0] >> 2) & 0x3;
    subtype = (frame[0] >> 4) & 0xF;

    /* Control frames (type 1): only some carry addr2. ACK (0xD) and
     * CTS (0xC) do not. Be conservative — skip addr2 for control. */
    if (type == 1) {
        (void)subtype;
        return false;
    }

    memcpy(out_mac, frame + 10, 6);
    return true;
}

/*
 * Tell the hub which channel we are on without putting anything on the
 * air: a header with frame_len 0 (abi/vwifi.h). The hub filters what it
 * delivers by the channel each peer last transmitted on, and in monitor
 * mode we transmit nothing, so without this a retuned monitor captures
 * only whatever channel the last scan happened to end on.
 */
static void medium_announce_channel(struct vwifi_dev *d)
{
    static const uint8_t none[1];

    if (!d->channel.primary_freq) return;
    medium_send_frame(d, none, 0, 0, 0, 0, false);
    VWIFI_TRACE(d, "announced channel %u MHz to the hub",
                d->channel.primary_freq);
}

static void medium_send_frame(struct vwifi_dev *d, const uint8_t *frame,
                              uint16_t frame_len, uint8_t rate_code,
                              uint16_t channel_freq, uint64_t tsf_us,
                              bool inject)
{
    struct vwifi_frame_hdr hdr;
    uint32_t payload_len = sizeof(hdr) + frame_len;
    uint32_t len_be = htonl(payload_len);
    uint8_t  out[4 + sizeof(hdr) + VWIFI_MAX_FRAME_SIZE];
    uint32_t off = 0;
    uint8_t  tx_mac[6];

    if (frame_len > VWIFI_MAX_FRAME_SIZE) return;

    /* For injected frames, honor the frame's own transmitter address
     * so the medium sees the frame as coming from whoever the injector
     * claims to be — that's the whole point of injection. Fall back to
     * the station MAC if the frame has no addr2 (or on failure). For
     * normal STA-mode TX, always stamp the station MAC. */
    if (inject && frame_get_addr2(frame, frame_len, tx_mac)) {
        /* use extracted addr2 */
    } else {
        memcpy(tx_mac, d->sta_mac, 6);
    }

    memset(&hdr, 0, sizeof(hdr));
    hdr.magic     = VWIFI_MAGIC;
    hdr.version   = VWIFI_VERSION;
    hdr.frame_len = frame_len;
    memcpy(hdr.tx_mac, tx_mac, 6);
    hdr.rate_code = rate_code ? rate_code : VWIFI_DEFAULT_RATE;
    hdr.rssi      = VWIFI_DEFAULT_RSSI;
    hdr.tsf_lo    = (uint32_t)(tsf_us & 0xFFFFFFFF);
    hdr.tsf_hi    = (uint32_t)(tsf_us >> 32);
    hdr.flags     = 0;
    hdr.channel_freq      = channel_freq ? channel_freq : d->channel.primary_freq;
    hdr.channel_flags     = d->channel.flags;
    hdr.channel_bond_freq = d->channel.bond_freq;
    hdr.center_freq1      = d->channel.center_freq1;
    hdr.center_freq2      = d->channel.center_freq2;

    memcpy(out + off, &len_be, 4);       off += 4;
    memcpy(out + off, &hdr, sizeof(hdr)); off += sizeof(hdr);
    memcpy(out + off, frame, frame_len);  off += frame_len;

    if (d->ops->medium_send(d->be, out, off) == 0) {
        d->frames_tx++;
        d->regs[VWIFI_REG_DIAG_FRAMES_TX / 4] = d->frames_tx;
    } else {
        d->drops++;
        d->regs[VWIFI_REG_DIAG_DROPS / 4] = d->drops;
    }
}

/* ============================================================
 * Medium RX — parse incoming length-prefixed messages and deliver
 * matching frames into the RX ring.
 * ============================================================ */

static void medium_deliver_rx(struct vwifi_dev *d,
                              const struct vwifi_frame_hdr *hdr,
                              const uint8_t *frame, uint16_t frame_len)
{
    struct vwifi_rx_desc desc;
    uint64_t desc_gpa;
    uint32_t idx;
    bool desc_decrypted = false;
    bool desc_sta_raw   = false;

    if (!d->rx.enabled) {
        d->drops++;
        d->regs[VWIFI_REG_DIAG_DROPS / 4] = d->drops;
        return;
    }

    /* Channel filter. */
    if (hdr->channel_freq && d->channel.primary_freq &&
        hdr->channel_freq != d->channel.primary_freq) {
        return;
    }

    /* Echo suppression. */
    if (memcmp(hdr->tx_mac, d->sta_mac, 6) == 0) {
        return;
    }

    /* Feed beacons and probe responses into the BSS table regardless
     * of operating mode. During a scan this also emits BSS_FOUND
     * events. This happens before any raw filtering because the BSS
     * table is about what's on the air, not what the driver wants
     * delivered. */
    if (frame_is_beacon_or_probe_resp(frame, frame_len)) {
        bss_observe(d, hdr, frame, frame_len);
    }

    /* Management frames addressed to us (Auth/Assoc Response, Deauth)
     * drive the connect state machine. In STA mode they're consumed
     * internally — the driver doesn't need to see them because the
     * device runs the exchange. In monitor mode we fall through so
     * the capture still sees everything. */
    if (d->op_mode == VWIFI_MODE_STA) {
        if (conn_rx_mgmt(d, frame, frame_len)) {
            return;
        }
    }

    /* In SoftAP mode the device answers probes, auth and assoc
     * requests itself — same reasoning as the STA side: the 802.11
     * state machine belongs where it can be tested. */
    if (d->op_mode == VWIFI_MODE_SOFTAP) {
        if (ap_rx_mgmt(d, frame, frame_len)) {
            return;
        }
    }

    /* In STA mode the driver only wants data frames for our BSS,
     * converted to 802.3. Everything else (other BSSes' traffic,
     * beacons, management) stops here. */
    if (d->op_mode == VWIFI_MODE_STA) {
        if (!sta_is_our_data_frame(d, frame, frame_len)) {
            return;
        }
        /* Not our own frame handed back to us.
         *
         * On a FromDS frame addr3 is the original sender, so addr3 ==
         * our MAC means this is something we transmitted, bridged back
         * out the port it arrived on. A medium capture shows the AP
         * doing exactly that: every ToDS broadcast the station sends
         * reappears half a millisecond later as a FromDS copy with the
         * BSSID as transmitter and the station as addr3 -- ARP, MLD,
         * DHCP DISCOVER, all of it.
         *
         * The echo suppression above cannot catch these and should not
         * try: the AP really did transmit them, and its MAC really is
         * the one in the medium header. This is the other half of the
         * same rule, and it belongs in the device rather than in any
         * driver -- no station is ever handed a frame it sent, real
         * stacks drop them silently, and passing them up doubles the
         * receive load with traffic that can only be discarded.
         *
         * Checked here rather than inside sta_is_our_data_frame because
         * that takes a const device and so cannot say what it dropped,
         * and a silent drop is the thing that makes these logs hard to
         * read in the first place. */
        if (memcmp(frame + 16, d->sta_mac, 6) == 0) {
            VWIFI_TRACE(d, "rx dropped: our own %u-byte frame reflected "
                           "back by the AP (addr3 is us)", frame_len);
            d->drops++;
            d->regs[VWIFI_REG_DIAG_DROPS / 4] = d->drops;
            return;
        }
        /* Who actually put this on the medium.
         *
         * The Windows driver's RX trace shows frames arriving whose
         * 802.3 source is the station's own MAC -- its own DHCP
         * DISCOVER and its own IPv6 multicast, coming back. Two things
         * produce that and they need completely different fixes: the
         * AP flooding a broadcast back out the port it arrived on
         * (tx_mac is the AP's, and this is someone else's frame to
         * fix), or this device looping its own transmit into its own
         * receive (tx_mac is ours, and the echo suppression above is
         * not working).
         *
         * The medium header knows. addr2 of the 802.11 frame is logged
         * next to it because a reflected frame carries the AP as the
         * transmitter but the original station as the sender inside. */
        VWIFI_TRACE(d, "rx: data %u bytes from tx_mac "
                       "%02x:%02x:%02x:%02x:%02x:%02x "
                       "addr2 %02x:%02x:%02x:%02x:%02x:%02x "
                       "addr3 %02x:%02x:%02x:%02x:%02x:%02x%s",
                    frame_len,
                    hdr->tx_mac[0], hdr->tx_mac[1], hdr->tx_mac[2],
                    hdr->tx_mac[3], hdr->tx_mac[4], hdr->tx_mac[5],
                    frame[10], frame[11], frame[12],
                    frame[13], frame[14], frame[15],
                    frame[16], frame[17], frame[18],
                    frame[19], frame[20], frame[21],
                    (memcmp(hdr->tx_mac, d->sta_mac, 6) == 0)
                        ? "  <-- OUR OWN tx_mac: the echo suppression "
                          "above did not fire"
                        : "");
    }

    /* In monitor mode, honor the raw filter: only forward frame types
     * the driver has asked for. The 802.11 frame type is bits 2-3 of
     * the first frame-control byte: 0=mgmt, 1=ctrl, 2=data. */
    if (d->op_mode == VWIFI_MODE_MONITOR && frame_len >= 1) {
        uint8_t ftype = (frame[0] >> 2) & 0x3;
        uint32_t want =
            (ftype == 0) ? VWIFI_RAW_F_MGMT :
            (ftype == 1) ? VWIFI_RAW_F_CTRL :
            (ftype == 2) ? VWIFI_RAW_F_DATA : 0;
        /* If the driver set a non-zero filter and this type isn't in
         * it, drop. A zero filter means "everything" (driver hasn't
         * narrowed yet). */
        if (d->raw_filter && want && !(d->raw_filter & want)) {
            return;
        }
    }

    idx = d->rx.next_idx;
    desc_gpa = ring_desc_gpa(&d->rx, idx);

    if (d->ops->dma_read(d->be, desc_gpa, &desc, sizeof(desc)) != 0) {
        d->drops++;
        d->regs[VWIFI_REG_DIAG_DROPS / 4] = d->drops;
        return;
    }
    if (!(desc.flags & VWIFI_DESC_F_OWN)) {
        d->drops++;
        d->regs[VWIFI_REG_DIAG_DROPS / 4] = d->drops;
        return;
    }

    /* In STA mode, hand the driver whichever shape it asked for:
     * VWIFI_CTRL_RX_80211 means the plaintext MPDU goes up as it
     * stands, otherwise the 802.11 header and LLC/SNAP are stripped
     * and it gets 802.3. In monitor mode the raw 802.11 frame goes up
     * untouched either way. */
    {
        uint8_t eth[VWIFI_MAX_FRAME_SIZE];
        uint8_t work[VWIFI_MAX_FRAME_SIZE];
        const uint8_t *out_frame = frame;
        uint16_t out_len = frame_len;
        bool was_decrypted = false;

        if (d->op_mode == VWIFI_MODE_STA) {
            const uint8_t *plain = frame;
            uint16_t plain_len = frame_len;

            /* Decrypt first if the Protected bit is set. */
            if (frame[1] & 0x40) {
                uint8_t pn[VWIFI_PN_LEN], key_id = 0;
                struct vwifi_key_slot *ks;
                int dlen;

                if (frame_len > sizeof(work)) return;
                memcpy(work, frame, frame_len);

                vwifi_ccmp_parse_header(work + vwifi_ccmp_hdr_len(work),
                                        pn, &key_id);
                ks = key_slot_for_rx(d, work, key_id);
                if (!ks) {
                    VWIFI_TRACE(d, "rx dropped: no key for id %u", key_id);
                    d->drops++;
                    d->regs[VWIFI_REG_DIAG_DROPS / 4] = d->drops;
                    return;
                }

                /* Replay check BEFORE spending cycles on decryption:
                 * a replayed frame has a PN we've already accepted. */
                if (ks->rx_pn_valid && vwifi_pn_cmp(pn, ks->rx_pn) <= 0) {
                    VWIFI_TRACE(d, "rx dropped: replay (PN not advancing)");
                    d->drops++;
                    d->regs[VWIFI_REG_DIAG_DROPS / 4] = d->drops;
                    return;
                }

                dlen = slot_decrypt(ks, work, frame_len);
                if (dlen < 0) {
                    VWIFI_TRACE(d, "rx dropped: %s",
                                dlen == -2 ? "MIC failure" : "malformed");
                    d->drops++;
                    d->regs[VWIFI_REG_DIAG_DROPS / 4] = d->drops;
                    return;
                }

                /* Only advance the replay counter once the MIC has
                 * verified — otherwise a forged frame with a high PN
                 * could wedge the counter and block real traffic. */
                memcpy(ks->rx_pn, pn, VWIFI_PN_LEN);
                ks->rx_pn_valid = true;

                plain     = work;
                plain_len = (uint16_t)dlen;
                was_decrypted = true;
            }

            if (d->ctrl & VWIFI_CTRL_RX_80211) {
                /* Straight through, header and all. The driver asked
                 * for MPDUs; converting and having it convert back
                 * would lose the QoS control field and the sequence
                 * number on the way. Decryption has already happened
                 * above, so what goes up is a plaintext MPDU. */
                out_frame = plain;
                out_len   = plain_len;
                desc_sta_raw = true;
            } else {
                out_len = sta_rx_80211_to_8023(d, plain, plain_len,
                                               eth, sizeof(eth));
                if (out_len == 0) {
                    /* Not convertible (non-SNAP, malformed, wrong BSS). */
                    return;
                }
                out_frame = eth;
            }
        }

        if (out_len > desc.buffer_len) {
            out_len = desc.buffer_len;
        }

        if (d->ops->dma_write(d->be, desc.frame_addr, out_frame, out_len) != 0) {
            d->drops++;
            d->regs[VWIFI_REG_DIAG_DROPS / 4] = d->drops;
            return;
        }
        desc.frame_len = out_len;
        desc_decrypted = was_decrypted;
    }

    desc.rssi         = hdr->rssi;
    desc.rate_code    = hdr->rate_code;
    desc.channel_freq = hdr->channel_freq;
    desc.tsf          = ((uint64_t)hdr->tsf_hi << 32) | hdr->tsf_lo;
    desc.flags        = 0;   /* clear OWN — transfer to driver */
    if (d->op_mode == VWIFI_MODE_MONITOR || desc_sta_raw) {
        desc.flags |= VWIFI_RX_F_RAW;
    }
    if (desc_decrypted) {
        desc.flags |= VWIFI_RX_F_DECRYPTED;
    }

    (void)d->ops->dma_write(d->be, desc_gpa, &desc, sizeof(desc));

    d->rx.next_idx = (idx + 1) & d->rx.mask;
    d->regs[VWIFI_REG_RX_RING_TAIL / 4] = d->rx.next_idx;

    d->frames_rx++;
    d->regs[VWIFI_REG_DIAG_FRAMES_RX / 4] = d->frames_rx;

    vwifi_raise_irq(d, VWIFI_VEC_RX);
}

static void medium_process_rxbuf(struct vwifi_dev *d)
{
    while (d->rxbuf_len >= 4) {
        uint32_t msg_len = ntohl(*(uint32_t *)d->rxbuf);
        uint32_t total = 4 + msg_len;

        if (msg_len > VWIFI_MAX_MSG_SIZE) {
            VWIFI_ERR(d, "oversized medium message %u", msg_len);
            d->rxbuf_len = 0;
            return;
        }
        if (d->rxbuf_len < total) {
            return;
        }

        const uint8_t *msg = d->rxbuf + 4;
        if (msg_len >= VWIFI_HDR_SIZE_MIN) {
            const struct vwifi_frame_hdr *hdr =
                (const struct vwifi_frame_hdr *)msg;

            if (hdr->magic == VWIFI_MAGIC) {
                uint32_t hdr_size = (hdr->version >= 2)
                                    ? VWIFI_HDR_SIZE
                                    : VWIFI_HDR_SIZE_V1;
                /* frame_len 0 is a channel announcement meant for the
                 * hub alone; one that reaches us (an older hub) is not
                 * a frame. */
                if (hdr->frame_len &&
                    msg_len >= hdr_size + hdr->frame_len) {
                    medium_deliver_rx(d, hdr, msg + hdr_size, hdr->frame_len);
                }
            }
        }

        memmove(d->rxbuf, d->rxbuf + total, d->rxbuf_len - total);
        d->rxbuf_len -= total;
    }
}

/* Backend calls this whenever bytes have arrived on the hub socket. */
void vwifi_medium_rx_bytes(struct vwifi_dev *d, const void *buf, size_t len)
{
    size_t space = sizeof(d->rxbuf) - d->rxbuf_len;
    if (len > space) len = space;
    memcpy(d->rxbuf + d->rxbuf_len, buf, len);
    d->rxbuf_len += (uint32_t)len;
    medium_process_rxbuf(d);
}

size_t vwifi_medium_rx_space(const struct vwifi_dev *d)
{
    return sizeof(d->rxbuf) - d->rxbuf_len;
}

void vwifi_medium_link_event(struct vwifi_dev *d, bool link_up)
{
    if (link_up) {
        vwifi_medium_hello(d);
    } else {
        VWIFI_TRACE(d, "medium chardev closed");
        d->status &= ~VWIFI_STATUS_LINK_UP;
        d->regs[VWIFI_REG_STATUS / 4] = d->status;
        d->rxbuf_len = 0;
    }
}

/* ============================================================
 * Control-command dispatcher
 * ============================================================ */

/* ============================================================
 * 802.11 beacon / probe-response parsing
 *
 * Management frame layout:
 *   0  frame control (2)
 *   2  duration (2)
 *   4  addr1 (6)   — DA
 *  10  addr2 (6)   — SA (the AP's MAC)
 *  16  addr3 (6)   — BSSID
 *  22  seq ctrl (2)
 *  24  fixed params: timestamp (8), beacon interval (2), capability (2)
 *  36  information elements: [id 1][len 1][data len]...
 * ============================================================ */

#define IEEE80211_MGMT_HDR_LEN     24
#define IEEE80211_BEACON_FIXED_LEN 12
#define IEEE80211_IE_OFFSET        (IEEE80211_MGMT_HDR_LEN + IEEE80211_BEACON_FIXED_LEN)

#define IEEE80211_SUBTYPE_PROBE_REQ   4
#define IEEE80211_SUBTYPE_PROBE_RESP  5
#define IEEE80211_SUBTYPE_BEACON      8

#define IEEE80211_EID_SSID  0

static inline uint16_t get_le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint64_t get_le64(const uint8_t *p)
{
    uint64_t v = 0;
    for (int i = 7; i >= 0; i--) v = (v << 8) | p[i];
    return v;
}

/* Is this frame a beacon or probe response? */
static bool frame_is_beacon_or_probe_resp(const uint8_t *frame, uint16_t len)
{
    uint8_t type, subtype;
    if (len < IEEE80211_IE_OFFSET) return false;
    type    = (frame[0] >> 2) & 0x3;
    subtype = (frame[0] >> 4) & 0xF;
    if (type != 0) return false;   /* not management */
    return subtype == IEEE80211_SUBTYPE_BEACON ||
           subtype == IEEE80211_SUBTYPE_PROBE_RESP;
}

/* Walk the IE list looking for the SSID element. Returns false if the
 * IEs are malformed. An SSID of length 0 (hidden network) is valid and
 * returns true with *ssid_len = 0. */
static bool ies_find_ssid(const uint8_t *ies, uint16_t ie_len,
                          uint8_t *ssid_out, uint16_t *ssid_len)
{
    uint16_t off = 0;
    *ssid_len = 0;

    while (off + 2 <= ie_len) {
        uint8_t id  = ies[off];
        uint8_t len = ies[off + 1];
        if (off + 2 + len > ie_len) return false;   /* truncated IE */

        if (id == IEEE80211_EID_SSID) {
            if (len > 32) return false;
            memcpy(ssid_out, ies + off + 2, len);
            ssid_out[len] = 0;
            *ssid_len = len;
            return true;
        }
        off += 2 + len;
    }
    /* No SSID IE at all — treat as hidden rather than an error. */
    ssid_out[0] = 0;
    return true;
}

/*
 * Append the Supported Rates element, plus Extended Supported Rates
 * when the set does not fit in the eight octets EID 1 allows.
 *
 * Rates are in units of 500 kbit/s; the high bit marks a rate as
 * "basic", i.e. one the sender requires of anyone joining. The sets
 * below are the ordinary 802.11g and 802.11a ones, which is what every
 * peer on this medium can decode -- the medium's rate model is about
 * airtime and error probability, not about what a receiver can demodulate.
 *
 * This is not decoration. hostapd's copy_supp_rates() rejects an
 * Association Request that carries no Supported Rates element with
 * WLAN_STATUS_UNSPECIFIED_FAILURE (1), which arrives here as a bare
 * "Assoc Response REJECTED status=1" and explains nothing. The same
 * element is required in a Probe Request by 802.11 and some APs decline
 * to answer without it.
 */
#define IEEE80211_EID_SUPP_RATES      1
#define IEEE80211_EID_EXT_SUPP_RATES  50

static uint16_t ie_put_supp_rates(uint8_t *buf, uint16_t len, uint16_t freq)
{
    /* 802.11a: 6/9/12/18/24/36/48/54, basic 6/12/24. No CCK on 5 GHz. */
    static const uint8_t rates_5[] = {
        0x8C, 0x12, 0x98, 0x24, 0xB0, 0x48, 0x60, 0x6C,
    };
    /* 802.11g: CCK 1/2/5.5/11 (basic) then OFDM 6/9/12/18, with
     * 24/36/48/54 spilling into the extended element. */
    static const uint8_t rates_24[] = {
        0x82, 0x84, 0x8B, 0x96, 0x0C, 0x12, 0x18, 0x24,
    };
    static const uint8_t rates_24_ext[] = { 0x30, 0x48, 0x60, 0x6C };

    bool is_5ghz = (freq >= 5000);
    const uint8_t *rates = is_5ghz ? rates_5 : rates_24;

    buf[len++] = IEEE80211_EID_SUPP_RATES;
    buf[len++] = 8;
    memcpy(buf + len, rates, 8);
    len += 8;

    if (!is_5ghz) {
        buf[len++] = IEEE80211_EID_EXT_SUPP_RATES;
        buf[len++] = (uint8_t)sizeof(rates_24_ext);
        memcpy(buf + len, rates_24_ext, sizeof(rates_24_ext));
        len += (uint16_t)sizeof(rates_24_ext);
    }
    return len;
}

/* ============================================================
 * BSS table
 * ============================================================ */

static struct vwifi_bss *bss_find(struct vwifi_dev *d, const uint8_t bssid[6])
{
    for (unsigned i = 0; i < VWIFI_BSS_MAX; i++) {
        if (d->bss[i].valid && memcmp(d->bss[i].bssid, bssid, 6) == 0) {
            return &d->bss[i];
        }
    }
    return NULL;
}

/* Find a free slot, or evict the oldest if the table is full. */
static struct vwifi_bss *bss_alloc(struct vwifi_dev *d, uint64_t now_us)
{
    struct vwifi_bss *oldest = NULL;

    for (unsigned i = 0; i < VWIFI_BSS_MAX; i++) {
        if (!d->bss[i].valid) return &d->bss[i];
        /* Age out stale entries opportunistically. */
        if (now_us - d->bss[i].last_seen_us > VWIFI_BSS_TTL_US) {
            d->bss[i].valid = false;
            return &d->bss[i];
        }
        if (!oldest || d->bss[i].last_seen_us < oldest->last_seen_us) {
            oldest = &d->bss[i];
        }
    }
    return oldest;   /* table full — recycle the least-recently-seen */
}

/* Emit a BSS_FOUND event carrying one frame. The payload is a
 * vwifi_bss_entry followed by ie_len bytes of that raw frame.
 *
 * One event per frame type, so a BSS the device has both a beacon and
 * a probe response for produces two. The driver merges them by BSSID;
 * VWIFI_BSS_F_BEACON in capability_info says which is which. */
static bool bss_emit_frame(struct vwifi_dev *d, const struct vwifi_bss *b,
                           const uint8_t *frame, uint16_t frame_len,
                           bool is_beacon)
{
    uint8_t payload[sizeof(struct vwifi_bss_entry) + VWIFI_BSS_FRAME_MAX];
    struct vwifi_bss_entry *e = (struct vwifi_bss_entry *)payload;
    uint32_t total;

    memset(e, 0, sizeof(*e));
    memcpy(e->bssid, b->bssid, 6);
    e->channel_freq     = b->channel_freq;
    e->channel_flags    = d->channel.flags;
    e->rssi             = b->rssi;
    e->beacon_period_tu = b->beacon_period_tu;
    e->capability_info  = b->capability_info;
    e->tsf              = b->tsf;
    e->ssid_len         = b->ssid_len;
    memcpy(e->ssid, b->ssid, sizeof(e->ssid));
    /* ie_len carries the FULL frame length; the driver hands the whole
     * frame to WDI as WDI_TLV_BEACON_FRAME / _PROBE_RESPONSE_FRAME. */
    e->ie_len           = frame_len;
    if (is_beacon) e->capability_info |= VWIFI_BSS_F_BEACON;

    memcpy(payload + sizeof(*e), frame, frame_len);
    total = sizeof(*e) + frame_len;

    VWIFI_TRACE(d, "BSS_FOUND %02x:%02x:%02x:%02x:%02x:%02x "
                   "ssid='%s' freq=%u rssi=%d frame=%u (%s)",
                b->bssid[0], b->bssid[1], b->bssid[2],
                b->bssid[3], b->bssid[4], b->bssid[5],
                b->ssid_len ? (const char *)b->ssid : "<hidden>",
                b->channel_freq, b->rssi, frame_len,
                is_beacon ? "beacon" : "probe-resp");

    return vwifi_post_event(d, VWIFI_EV_BSS_FOUND, payload, total);
}

/* Report everything held for this BSS: the beacon if one has been
 * heard, the probe response if one has, or both.
 *
 * False only if an event could not be posted, so a caller counting
 * against a budget still sees a full ring as a failure. */
static bool bss_emit(struct vwifi_dev *d, const struct vwifi_bss *b)
{
    bool ok = true;

    if (b->beacon_len) {
        ok = bss_emit_frame(d, b, b->beacon, b->beacon_len, true);
    }
    if (ok && b->probe_len) {
        ok = bss_emit_frame(d, b, b->probe, b->probe_len, false);
    }
    return ok;
}

/*
 * Does this BSS match the scan's SSID list?
 *
 * Two things count as "match everything":
 *
 *   - an empty list (num_ssids == 0), and
 *   - a zero-length SSID *entry*.
 *
 * The second is the wildcard SSID of 802.11, and getting it wrong is
 * expensive: cfg80211 puts one zero-length SSID in essentially every
 * scan request it issues, so `iw dev wlan0 scan` and NetworkManager
 * both arrive here with num_ssids = 1, ssid_len[0] = 0. Comparing that
 * literally -- ssid_len[i] == b->ssid_len -- matches only a hidden AP
 * and silently discards every named network on the air. The scan still
 * tunes each channel, still probes, still fills the BSS table; it just
 * reports nothing, which looks exactly like an empty medium.
 */
static bool bss_matches_scan_ssids(const struct vwifi_dev *d,
                                   const struct vwifi_bss *b)
{
    if (d->scan.num_ssids == 0) return true;
    for (unsigned i = 0; i < d->scan.num_ssids; i++) {
        if (d->scan.ssid_len[i] == 0) return true;      /* wildcard */
        if (d->scan.ssid_len[i] == b->ssid_len &&
            memcmp(d->scan.ssids[i], b->ssid, b->ssid_len) == 0) {
            return true;
        }
    }
    return false;
}

/* Called from the RX path for every beacon / probe response. Updates
 * the table and, if a scan is running, emits BSS_FOUND once per BSS
 * per scan. */
static void bss_observe(struct vwifi_dev *d,
                        const struct vwifi_frame_hdr *hdr,
                        const uint8_t *frame, uint16_t frame_len)
{
    const uint8_t *bssid = frame + 16;      /* addr3 */
    const uint8_t *fixed = frame + IEEE80211_MGMT_HDR_LEN;
    const uint8_t *ies   = frame + IEEE80211_IE_OFFSET;
    uint16_t ie_len = frame_len - IEEE80211_IE_OFFSET;
    uint64_t now = d->ops->now_us(d->be);
    struct vwifi_bss *b;
    uint8_t  ssid[33];
    uint16_t ssid_len;
    uint8_t  subtype = (frame[0] >> 4) & 0xF;

    if (!ies_find_ssid(ies, ie_len, ssid, &ssid_len)) {
        VWIFI_TRACE(d, "malformed IEs in beacon, ignoring");
        return;
    }

    b = bss_find(d, bssid);
    if (!b) {
        b = bss_alloc(d, now);
        if (!b) return;
        memset(b, 0, sizeof(*b));
        memcpy(b->bssid, bssid, 6);
        b->valid = true;
    } else if (b->ssid_len != ssid_len ||
               memcmp(b->ssid, ssid, ssid_len) != 0) {
        /* Same BSSID, different network.
         *
         * This table keeps a beacon and a probe response per BSS and
         * bss_emit sends both, so an entry is only coherent while the
         * two describe the same thing. Reconfigure an access point --
         * new SSID, security switched on -- and they stop: the beacon
         * slot still holds the old network and the probe slot holds the
         * new one, and the pair goes up as a single BSS entry that
         * contradicts itself. A station sees two SSIDs where there is
         * one radio, one of them advertising Privacy=0 for a network
         * that now requires WPA2, and a connect to it cannot work.
         *
         * Nothing else clears them. The SSID field is overwritten by
         * whichever frame arrived last, and last_seen_us is refreshed
         * by either, so the stale frame is neither replaced nor aged
         * out and survives for as long as the BSS keeps transmitting.
         *
         * So when the network behind a BSSID changes, everything
         * remembered about the old one is discarded. The frame being
         * processed refills its own slot immediately below. */
        VWIFI_TRACE(d, "bss %02x:%02x:%02x:%02x:%02x:%02x changed ssid "
                       "'%.*s' -> '%.*s': dropping the cached beacon and "
                       "probe response, they describe the old network",
                    bssid[0], bssid[1], bssid[2], bssid[3], bssid[4], bssid[5],
                    (int)b->ssid_len, b->ssid, (int)ssid_len, ssid);
        b->beacon_len = 0;
        b->probe_len  = 0;
        b->reported_this_scan = 0;
    }

    b->last_seen_us     = now;
    b->channel_freq     = hdr->channel_freq;
    b->rssi             = hdr->rssi;
    b->tsf              = get_le64(fixed);
    b->beacon_period_tu = get_le16(fixed + 8);
    b->capability_info  = get_le16(fixed + 10);
    b->ssid_len         = ssid_len;
    memcpy(b->ssid, ssid, sizeof(b->ssid));
    /* Keep the whole frame — WDI wants it verbatim — in the slot for
     * its own type, so a probe response never displaces a beacon. */
    {
        uint16_t keep = frame_len;
        if (keep > VWIFI_BSS_FRAME_MAX) keep = VWIFI_BSS_FRAME_MAX;

        if (subtype == IEEE80211_SUBTYPE_BEACON) {
            b->beacon_len = keep;
            memcpy(b->beacon, frame, keep);
        } else {
            b->probe_len = keep;
            memcpy(b->probe, frame, keep);
        }
    }

    /* Report during an active scan, once per BSS per frame type.
     *
     * bss_emit sends everything held, not just the frame that arrived,
     * so when the beacon lands after the probe response has already
     * been reported the pair goes out back to back. The driver stages
     * one ring drain at a time and merges by BSSID, so consecutive
     * events become a single BSS entry carrying both blobs -- which is
     * what WDI_TLV_BSS_ENTRY is shaped for. Re-sending the probe
     * response costs one event and overwrites itself on arrival. */
    {
        uint8_t bit = (subtype == IEEE80211_SUBTYPE_BEACON)
                          ? VWIFI_BSS_RPT_BEACON : VWIFI_BSS_RPT_PROBE;

        if (d->scan.state == VWIFI_SCAN_DWELL &&
            !(b->reported_this_scan & bit) &&
            bss_matches_scan_ssids(d, b)) {
            b->reported_this_scan |= bit;
            bss_emit(d, b);
        }
    }
}

/* ============================================================
 * Scan state machine
 *
 * SCAN request -> build channel list -> tune ch[0], arm timer
 *   timer fires -> next channel, tune, re-arm
 *   ...
 *   last channel done -> restore channel, emit SCAN_COMPLETE
 *
 * Beacons arriving during a dwell are picked up by bss_observe()
 * from the normal RX path and emitted as BSS_FOUND events.
 * ============================================================ */

/* 2.4 GHz channel number -> centre frequency. */
static uint16_t chan_to_freq_24(unsigned ch)
{
    if (ch >= 1 && ch <= 13) return (uint16_t)(2407 + ch * 5);
    if (ch == 14)            return 2484;
    return 0;
}

/* 5 GHz channel number -> centre frequency (Phase 5).
 * Channels 36..165 follow a uniform 5 MHz grid from 5000 MHz; the
 * usable set is regulatory, but the medium is virtual so we accept the
 * whole span and let whatever is listening decide. */
static uint16_t chan_to_freq_5(unsigned ch)
{
    if (ch >= 36 && ch <= 165) return (uint16_t)(5000 + ch * 5);
    return 0;
}

/* Frequency -> channel number, either band. Used for the DS Parameter
 * Set IE in beacons. Returns 0 if the frequency isn't on a grid point. */
static unsigned freq_to_chan(uint16_t freq)
{
    if (freq == 2484)                    return 14;
    if (freq >= 2412 && freq <= 2472 && ((freq - 2407) % 5) == 0)
        return (freq - 2407) / 5;
    if (freq >= 5180 && freq <= 5825 && ((freq - 5000) % 5) == 0)
        return (freq - 5000) / 5;
    return 0;
}

/* Tune the device (and thus the medium channel filter) to a freq. */
static void scan_tune(struct vwifi_dev *d, uint16_t freq)
{
    d->channel.primary_freq = freq;
    VWIFI_TRACE(d, "scan: tuned to %u MHz", freq);
}

/* Build and inject a probe request for an active scan. */
static void scan_send_probe_req(struct vwifi_dev *d, unsigned ssid_idx)
{
    /* mgmt header + SSID IE + Supported Rates + Extended Supported Rates */
    uint8_t frame[IEEE80211_MGMT_HDR_LEN + (2 + 32) + (2 + 8) + (2 + 4)];
    uint16_t len = 0;
    uint8_t  ssid_len = 0;
    const uint8_t *ssid = NULL;

    if (ssid_idx < d->scan.num_ssids) {
        ssid_len = d->scan.ssid_len[ssid_idx];
        ssid     = d->scan.ssids[ssid_idx];
    }

    memset(frame, 0, sizeof(frame));
    frame[0] = (IEEE80211_SUBTYPE_PROBE_REQ << 4);   /* mgmt, probe-req */
    frame[1] = 0;
    memset(frame + 4,  0xFF, 6);           /* addr1 = broadcast */
    memcpy(frame + 10, d->sta_mac, 6);     /* addr2 = us */
    memset(frame + 16, 0xFF, 6);           /* addr3 = broadcast BSSID */
    len = IEEE80211_MGMT_HDR_LEN;

    /* SSID IE (zero-length for a broadcast probe). */
    frame[len++] = IEEE80211_EID_SSID;
    frame[len++] = ssid_len;
    if (ssid_len) {
        memcpy(frame + len, ssid, ssid_len);
        len += ssid_len;
    }

    len = ie_put_supp_rates(frame, len, d->channel.primary_freq);

    /* Traced because the alternative is guessing. If these appear and no
     * probe response ever comes back, active scanning is not working and
     * the scan is relying on catching a beacon inside its dwell -- which
     * is visible here as results that come and go between scans. */
    VWIFI_TRACE(d, "scan: -> probe req (ssid='%s', %u bytes) on %u MHz",
                ssid_len ? (const char *)ssid : "<wildcard>", len,
                d->channel.primary_freq);

    medium_send_frame(d, frame, len, 0, d->channel.primary_freq,
                      d->ops->now_us(d->be), false);
}

/*
 * Report BSSes the scan visited the channel for but did not hear from
 * during its dwell.
 *
 * Without this, a scan reports only what happened to transmit inside a
 * 100 ms window. That is a lottery: a beacon interval of 100 TU is
 * 102.4 ms, so the beacon and the dwell drift against each other and an
 * AP the device has known about for minutes drops out of one scan and
 * reappears in the next for no reason the user can see. Active probing
 * is meant to cover the gap, but it only helps if the AP answers.
 *
 * Real full-MAC firmware reports its table at scan end and cfg80211
 * expects exactly that -- it keeps its own 30-second expiry, which is
 * also what VWIFI_BSS_TTL_US is set to, so an entry we still consider
 * live is one cfg80211 would still be holding.
 */
static void scan_report_cached(struct vwifi_dev *d)
{
    uint64_t now = d->ops->now_us(d->be);
    unsigned posted = 0, reported = 0, skipped = 0;
    /* Leave half the response ring for SCAN_COMPLETE and for whatever
     * else the device needs to tell the driver while it drains this
     * burst. The driver cannot run concurrently with us, so everything
     * posted here lands before it gets a chance to free a slot.
     *
     * Counted in EVENTS, not BSSes: a BSS the device has heard both a
     * beacon and a probe response from costs two. Counting BSSes here
     * would let a full table post twice the budget and use up the half
     * of the ring this reservation exists to protect. */
    unsigned budget = (d->ctrl_rsp.mask + 1) / 2;

    for (unsigned i = 0; i < VWIFI_BSS_MAX; i++) {
        struct vwifi_bss *b = &d->bss[i];
        bool scanned_here = false;

        if (!b->valid || b->reported_this_scan) continue;
        if (now - b->last_seen_us > VWIFI_BSS_TTL_US) continue;
        if (!bss_matches_scan_ssids(d, b)) continue;

        /* Only report what this scan actually looked for. A BSS on a
         * channel the request excluded is not this scan's result. */
        for (unsigned c = 0; c < d->scan.num_channels; c++) {
            if (d->scan.channels[c] == b->channel_freq) {
                scanned_here = true;
                break;
            }
        }
        if (!scanned_here) continue;

        /* Never silently truncate: anything the budget or a full ring
         * costs us gets counted and logged. A short scan that looks
         * complete is the bug this function exists to fix. */
        {
            unsigned need = (b->beacon_len ? 1u : 0u) +
                            (b->probe_len  ? 1u : 0u);

            if (need == 0) continue;   /* nothing to report it with */

            if (posted + need > budget || !bss_emit(d, b)) {
                skipped++;
                continue;
            }
            posted += need;
        }
        /* bss_emit sent every frame this entry holds, so nothing is
         * left for the dwell path above to add. */
        b->reported_this_scan = VWIFI_BSS_RPT_ALL;
        reported++;
    }

    if (reported || skipped) {
        VWIFI_TRACE(d, "scan: reported %u cached BSS (%u events), "
                       "%u withheld", reported, posted, skipped);
    }
}

static void scan_finish(struct vwifi_dev *d, int32_t status)
{
    int32_t st = status;

    timer_clear(d, &d->timers.scan_us);

    /* Anything still only in the table is this scan's result too. Do
     * this before the state goes IDLE so the SSID filter and channel
     * list still describe the scan being finished. */
    if (status == 0) {
        scan_report_cached(d);
    }

    d->scan.state = VWIFI_SCAN_IDLE;

    /* Restore the pre-scan channel. */
    d->channel = d->scan.saved_channel;

    /* Back on the AP's channel: wake, and it releases what it held. */
    if (d->scan.ps_hold) {
        d->scan.ps_hold = false;
        if (d->conn.state == VWIFI_CONN_ASSOCIATED)
            sta_send_null_pm(d, false);
    }

    VWIFI_TRACE(d, "scan complete (status %d), restored %u MHz",
                st, d->channel.primary_freq);

    vwifi_post_event(d, VWIFI_EV_SCAN_COMPLETE, &st, sizeof(st));
}

/* Move to the next channel in the list, or finish. */
static void scan_step(struct vwifi_dev *d)
{
    if (d->scan.cur_channel >= d->scan.num_channels) {
        scan_finish(d, 0);
        return;
    }

    scan_tune(d, d->scan.channels[d->scan.cur_channel]);

    if (d->scan.active) {
        if (d->scan.num_ssids == 0) {
            scan_send_probe_req(d, 0);        /* broadcast probe */
        } else {
            for (unsigned i = 0; i < d->scan.num_ssids; i++) {
                scan_send_probe_req(d, i);    /* one per directed SSID */
            }
        }
    }

    d->scan.cur_channel++;
    timer_set_rel(d, &d->timers.scan_us, d->scan.dwell_ms);
}

/* ============================================================
 * Timer scheduler
 *
 * Arm the host's single one-shot timer for the earliest pending
 * deadline. Called after any deadline changes.
 * ============================================================ */
static void timers_rearm(struct vwifi_dev *d)
{
    uint64_t now = d->ops->now_us(d->be);
    uint64_t next = 0;
    uint32_t ms;

    const uint64_t cands[] = {
        d->timers.scan_us, d->timers.conn_us, d->timers.beacon_us,
        d->timers.saq_us,
    };
    for (unsigned i = 0; i < sizeof(cands)/sizeof(cands[0]); i++) {
        if (cands[i] == 0) continue;            /* inactive */
        if (next == 0 || cands[i] < next) next = cands[i];
    }

    if (next == 0) {
        d->ops->timer_del(d->be);
        return;
    }

    /* Round up; a 0ms rearm would spin. */
    ms = (next <= now) ? 1 : (uint32_t)((next - now + 999) / 1000);
    if (ms == 0) ms = 1;
    d->ops->timer_mod(d->be, ms);
}

static void timer_set_rel(struct vwifi_dev *d, uint64_t *slot, uint32_t ms)
{
    *slot = d->ops->now_us(d->be) + (uint64_t)ms * 1000;
    timers_rearm(d);
}

static void timer_clear(struct vwifi_dev *d, uint64_t *slot)
{
    *slot = 0;
    timers_rearm(d);
}

void vwifi_timer_expired(struct vwifi_dev *d)
{
    uint64_t now = d->ops->now_us(d->be);

    /* Fire every deadline that has come due. Each handler either
     * re-arms its own slot or clears it. */
    if (d->timers.scan_us && now >= d->timers.scan_us) {
        d->timers.scan_us = 0;
        if (d->scan.state == VWIFI_SCAN_DWELL) scan_step(d);
    }
    if (d->timers.conn_us && now >= d->timers.conn_us) {
        d->timers.conn_us = 0;
        if (conn_exchanging(d)) conn_timeout(d);
    }
    if (d->timers.saq_us && now >= d->timers.saq_us) {
        d->timers.saq_us = 0;
        saq_tick(d);
    }
    if (d->timers.beacon_us && now >= d->timers.beacon_us) {
        uint64_t due = d->timers.beacon_us;
        d->timers.beacon_us = 0;
        if (d->ap.running) ap_beacon_tick(d, due);
    }

    timers_rearm(d);
}

static int32_t op_scan(struct vwifi_dev *d, const void *in_buf, uint32_t in_len)
{
    const struct vwifi_scan_req *req = in_buf;
    const uint8_t *p;
    uint32_t mask;

    if (in_len < sizeof(*req)) return -22;              /* -EINVAL */
    if (d->scan.state != VWIFI_SCAN_IDLE) return -16;   /* -EBUSY */
    if (d->op_mode == VWIFI_MODE_MONITOR) return -1;    /* no scan in NetMon */
    /* Don't hop channels out from under an in-flight auth/assoc
     * exchange — they share the one-shot timer and the radio. */
    if (conn_exchanging(d)) return -16;

    /* Nor out from under a 4-way handshake, which is the same kind of
     * exchange and was not covered by the test above.
     *
     * Measured, not assumed. In a WPA2 connect from the Windows guest,
     * wlansvc issued a scan 0 ms after the connect task; the device
     * accepted it because the association had already finished, and
     * swept 13 channels at 100 ms each. On the medium capture the AP's
     * EAPOL M1 went out 60 ms into that sweep, with the station three
     * channels away, and the hub's channel filter dropped it. The
     * retry a second later happened to land in the one moment the
     * sweep was back on the AP's channel, which is the only reason any
     * M1 was seen at all. The station deauthenticated 1.6 s later,
     * having never completed a handshake it was never on channel for.
     *
     * "Associated on a secure BSS with no pairwise key" is exactly the
     * handshake window: the key arrives at the end of it. On an open
     * network there is no window and this does not apply.
     *
     * -EBUSY rather than a silent refusal because the Windows driver
     * already knows what to do with it -- it holds the scan and
     * answers it when the connect settles, rather than failing the job
     * (see the deferral in wdi_scan.c). */
    if (d->conn.state == VWIFI_CONN_ASSOCIATED &&
        d->conn.akm_suite != VWIFI_AKM_NONE &&
        !d->keys.pairwise.valid) {
        VWIFI_TRACE(d, "scan refused: 4-way handshake in flight "
                       "(associated, akm 0x%04x, no pairwise key yet)",
                    d->conn.akm_suite);
        return -16;
    }

    memset(&d->scan, 0, sizeof(d->scan));

    /* Build the channel list from the 2.4 GHz mask. A zero mask means
     * "all supported channels". 5 GHz is not yet supported by the
     * device, so channel_mask_5 is ignored. */
    /* "0 means all" must consider BOTH masks: a request for 5 GHz only
     * sets channel_mask_5 and leaves channel_mask_24 at zero, and must
     * NOT be silently widened to include all of 2.4 GHz. Only when
     * neither band is specified does the caller mean "everything". */
    if (req->channel_mask_24 == 0 && req->channel_mask_5 == 0) {
        mask = 0x3FFE;          /* 2.4 GHz channels 1..13 */
    } else {
        mask = req->channel_mask_24;
    }
    for (unsigned ch = 1; ch <= 14; ch++) {
        if (!(mask & (1u << ch))) continue;
        uint16_t freq = chan_to_freq_24(ch);
        if (!freq) continue;
        if (d->scan.num_channels >= VWIFI_SCAN_MAX_CHANNELS) break;
        d->scan.channels[d->scan.num_channels++] = freq;
    }

    /* 5 GHz (Phase 5). channel_mask_5 is a bitmask over the UNII
     * channel list below, not over raw channel numbers — 165 won't fit
     * in 64 bits otherwise. */
    if (req->channel_mask_5) {
        static const uint8_t unii[] = {
            36, 40, 44, 48, 52, 56, 60, 64,
            100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144,
            149, 153, 157, 161, 165,
        };
        for (unsigned i = 0; i < sizeof(unii)/sizeof(unii[0]); i++) {
            if (!(req->channel_mask_5 & (1ULL << i))) continue;
            uint16_t freq = chan_to_freq_5(unii[i]);
            if (!freq) continue;
            if (d->scan.num_channels >= VWIFI_SCAN_MAX_CHANNELS) break;
            d->scan.channels[d->scan.num_channels++] = freq;
        }
    }

    if (d->scan.num_channels == 0) return -22;

    d->scan.dwell_ms = req->dwell_ms ? req->dwell_ms : 100;
    d->scan.active   = true;   /* always probe; passive-only is a later knob */

    /* Parse the trailing SSID list: num_ssids × { u8 len; u8 ssid[33] }. */
    d->scan.num_ssids = (req->num_ssids > 4) ? 4 : (uint8_t)req->num_ssids;
    p = (const uint8_t *)in_buf + sizeof(*req);
    for (unsigned i = 0; i < d->scan.num_ssids; i++) {
        uint32_t need = sizeof(*req) + (i + 1) * 34;
        if (in_len < need) { d->scan.num_ssids = (uint8_t)i; break; }
        uint8_t len = p[i * 34];
        if (len > 32) len = 32;
        d->scan.ssid_len[i] = len;
        memcpy(d->scan.ssids[i], p + i * 34 + 1, len);
        d->scan.ssids[i][len] = 0;
    }

    /* Clear per-scan reporting flags so every live BSS is re-reported. */
    for (unsigned i = 0; i < VWIFI_BSS_MAX; i++) {
        d->bss[i].reported_this_scan = 0;
    }

    d->scan.saved_channel = d->channel;
    d->scan.cur_channel   = 0;
    d->scan.state         = VWIFI_SCAN_DWELL;

    /* Associated: doze before leaving the AP's channel (see
     * sta_send_null_pm), so what it sends meanwhile waits for us. */
    if (d->conn.state == VWIFI_CONN_ASSOCIATED) {
        sta_send_null_pm(d, true);
        d->scan.ps_hold = true;
    }

    VWIFI_TRACE(d, "scan start: %u channels, dwell %u ms, %u ssids",
                d->scan.num_channels, d->scan.dwell_ms, d->scan.num_ssids);

    /* Tune the first channel immediately; the timer drives the rest. */
    scan_step(d);
    return 0;
}

static int32_t op_scan_abort(struct vwifi_dev *d)
{
    if (d->scan.state == VWIFI_SCAN_IDLE) return 0;
    VWIFI_TRACE(d, "scan aborted by driver");
    scan_finish(d, -125);   /* -ECANCELED */
    return 0;
}

/* ============================================================
 * Connect / association state machine
 * ============================================================ */

#define IEEE80211_SUBTYPE_ASSOC_REQ    0
#define IEEE80211_SUBTYPE_ASSOC_RESP   1
#define IEEE80211_SUBTYPE_AUTH        11
#define IEEE80211_SUBTYPE_DEAUTH      12
#define IEEE80211_SUBTYPE_DISASSOC    10
#define IEEE80211_SUBTYPE_ACTION      13

#define IEEE80211_CATEGORY_SA_QUERY    8
#define IEEE80211_STATUS_SAE_H2E     126

#define IEEE80211_AUTH_ALG_OPEN        0
#define IEEE80211_AUTH_ALG_SAE         3

#define IEEE80211_STATUS_SUCCESS       0

/* Frame-control byte 1 bits for data frames. */
#define IEEE80211_FCTL_TODS    0x01
#define IEEE80211_FCTL_FROMDS  0x02

static inline void put_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFF);
    p[1] = (uint8_t)(v >> 8);
}

/* An authentication or association exchange is in flight. */
static bool conn_exchanging(const struct vwifi_dev *d)
{
    return d->conn.state == VWIFI_CONN_AUTH_SENT ||
           d->conn.state == VWIFI_CONN_SAE ||
           d->conn.state == VWIFI_CONN_ASSOC_SENT;
}

/* Management-frame protection is in force: negotiated, and the pairwise
 * key it needs is installed. */
static bool conn_mfp_active(const struct vwifi_dev *d)
{
    return d->conn.state == VWIFI_CONN_ASSOCIATED && d->conn.mfp &&
           d->keys.pairwise.valid;
}

/* Build the common 24-byte management header. */
static uint16_t mgmt_hdr(struct vwifi_dev *d, uint8_t *buf, uint8_t subtype,
                         const uint8_t da[6], const uint8_t bssid[6])
{
    memset(buf, 0, IEEE80211_MGMT_HDR_LEN);
    buf[0] = (uint8_t)(subtype << 4);      /* type=0 (mgmt) + subtype */
    buf[1] = 0;
    memcpy(buf + 4,  da, 6);               /* addr1 = DA */
    memcpy(buf + 10, d->sta_mac, 6);       /* addr2 = SA (us) */
    memcpy(buf + 16, bssid, 6);            /* addr3 = BSSID */
    put_le16(buf + 22, (uint16_t)(d->seq_num++ << 4));   /* seq ctrl */
    return IEEE80211_MGMT_HDR_LEN;
}

/*
 * A Null data frame to our AP, ToDS, PM bit as given. With PM set the AP
 * buffers what it has for us instead of sending it into a channel we
 * have left; clearing it makes the AP release the buffer. This is what
 * any real station does around an off-channel scan while associated.
 *
 * Without it every scan was a blackout. NetworkManager's wpa_supplicant
 * background-scans every 30 s when the driver cannot monitor signal
 * strength, the sweep takes ~1.6 s, and a ping running alongside lost
 * 5% of its replies all hour while ath9k in the same guest lost none.
 */
static void sta_send_null_pm(struct vwifi_dev *d, bool pm)
{
    uint8_t f[IEEE80211_MGMT_HDR_LEN];

    memset(f, 0, sizeof(f));
    f[0] = 0x48;                          /* type data, subtype Null */
    f[1] = 0x01 | (pm ? 0x10 : 0);        /* ToDS, PwrMgt */
    memcpy(f + 4,  d->conn.bssid, 6);     /* addr1 = BSSID (RA) */
    memcpy(f + 10, d->sta_mac, 6);        /* addr2 = us (TA) */
    memcpy(f + 16, d->conn.bssid, 6);     /* addr3 = BSSID */
    put_le16(f + 22, (uint16_t)(d->seq_num++ << 4));
    medium_send_frame(d, f, sizeof(f), 0, d->conn.channel_freq,
                      d->ops->now_us(d->be), false);
    VWIFI_TRACE(d, "null frame to the AP, PM=%d", pm);
}

static void conn_send_auth_req(struct vwifi_dev *d)
{
    uint8_t frame[IEEE80211_MGMT_HDR_LEN + 6];
    uint16_t len = mgmt_hdr(d, frame, IEEE80211_SUBTYPE_AUTH,
                            d->conn.bssid, d->conn.bssid);

    /* Auth body: algorithm (2), sequence (2), status (2). */
    put_le16(frame + len, d->conn.auth_algo == VWIFI_AUTH_SAE
                            ? IEEE80211_AUTH_ALG_SAE
                            : IEEE80211_AUTH_ALG_OPEN);
    len += 2;
    put_le16(frame + len, 1);                        /* seq 1 */
    len += 2;
    put_le16(frame + len, IEEE80211_STATUS_SUCCESS); /* reserved in request */
    len += 2;

    VWIFI_TRACE(d, "conn: -> Auth Request (algo %u)", d->conn.auth_algo);
    medium_send_frame(d, frame, len, 0, d->conn.channel_freq,
                      d->ops->now_us(d->be), false);
}

/* The RSN element for an association request.
 *
 * WDI never hands one down. It describes the security the OS wants as
 * an auth algorithm and a pair of cipher lists and leaves the element
 * itself to be constructed further down -- the driver's connect parser
 * says as much, and nothing below it was doing the constructing. So an
 * association request for a WPA2 network went out carrying an SSID and
 * a rate set and nothing else, and hostapd answered it with status 40,
 * WLAN_STATUS_INVALID_IE: an RSN network cannot associate a station
 * that did not say which ciphers it intends to use.
 *
 * Layout is 802.11-2020 9.4.2.24: version, group cipher suite, a
 * counted list of pairwise suites, a counted list of AKM suites, then
 * the capability field. One of each is all this device offers, which
 * makes the body twenty bytes -- the same size the AP advertises in the
 * beacon it answers with.
 */
#define IEEE80211_EID_RSN  48

static const uint8_t rsn_oui[3] = { 0x00, 0x0F, 0xAC };

/* Our cipher enum to the 802.11 suite selector's last byte. Zero means
 * "nothing sensible to send", which the caller treats as "do not build
 * an element at all" rather than sending a malformed one. */
static uint8_t rsn_cipher_selector(uint16_t cipher)
{
    switch (cipher) {
    case VWIFI_CIPHER_WEP40:   return 1;
    case VWIFI_CIPHER_TKIP:    return 2;
    case VWIFI_CIPHER_CCMP128: return 4;
    case VWIFI_CIPHER_WEP104:  return 5;
    case VWIFI_CIPHER_GCMP256: return 9;
    default:                   return 0;
    }
}

static uint8_t rsn_akm_selector(uint16_t akm)
{
    switch (akm) {
    case VWIFI_AKM_8021X: return 1;
    case VWIFI_AKM_PSK:   return 2;
    case VWIFI_AKM_SAE:   return 8;
    case VWIFI_AKM_8021X_192: return 12;
    default:              return 0;
    }
}

static uint16_t ie_put_rsn(uint8_t *buf, uint16_t len,
                           uint8_t akm_sel, uint16_t pairwise,
                           uint16_t group, bool mfp)
{
    uint8_t pairwise_sel = rsn_cipher_selector(pairwise);
    uint8_t group_sel    = rsn_cipher_selector(group);

    if (akm_sel == 0 || pairwise_sel == 0) return len;
    /* An AP that advertises RSN always names a group cipher; if the
     * request did not, the pairwise one is the only honest guess. */
    if (group_sel == 0) group_sel = pairwise_sel;

    buf[len++] = IEEE80211_EID_RSN;
    buf[len++] = akm_sel == 12 ? 26 : 20;

    put_le16(buf + len, 1);                 /* version */
    len += 2;

    memcpy(buf + len, rsn_oui, 3); len += 3;
    buf[len++] = group_sel;

    put_le16(buf + len, 1); len += 2;       /* one pairwise suite */
    memcpy(buf + len, rsn_oui, 3); len += 3;
    buf[len++] = pairwise_sel;

    put_le16(buf + len, 1); len += 2;       /* one AKM suite */
    memcpy(buf + len, rsn_oui, 3); len += 3;
    buf[len++] = akm_sel;

    /* RSN capabilities: MFPC alone. Not MFPR -- a station that requires
     * protection refuses transition-mode networks, and the AP enforces
     * its own requirement. The group management cipher is left out,
     * which means BIP-CMAC-128, except in the 192-bit mode, which has
     * to say BIP-GMAC-256 (after an empty PMKID list). */
    put_le16(buf + len, mfp ? 0x0080 : 0);
    len += 2;
    if (akm_sel == 12) {
        put_le16(buf + len, 0); len += 2;
        memcpy(buf + len, rsn_oui, 3); len += 3;
        buf[len++] = 12;
    }

    return len;
}

/* Did the driver supply this element for the association request? */
static bool req_has_ie(const struct vwifi_dev *d, uint8_t eid)
{
    const uint8_t *p = d->conn.req_ies;
    uint16_t n = d->conn.req_ie_len;

    while (n >= 2) {
        uint16_t l = (uint16_t)(2 + p[1]);

        if (p[0] == eid) return true;
        if (l > n) return false;
        p += l;
        n = (uint16_t)(n - l);
    }
    return false;
}

static void conn_send_assoc_req(struct vwifi_dev *d)
{
    /* mgmt header + fixed body + SSID + rates + whatever the driver adds */
    uint8_t frame[IEEE80211_MGMT_HDR_LEN + 4 + (2 + 33) +
                  (2 + 8) + (2 + 4) + (2 + 26) + (2 + 1) +
                  VWIFI_ASSOC_IE_MAX];
    uint16_t len = mgmt_hdr(d, frame, IEEE80211_SUBTYPE_ASSOC_REQ,
                            d->conn.bssid, d->conn.bssid);
    uint16_t rsn_bytes = 0;

    /* Assoc body: capability info (2), listen interval (2).
     *
     * Privacy tracks the network, rather than being hardcoded: an RSN
     * association whose request claims the link is unprotected is
     * contradicting the RSN element it carries. */
    put_le16(frame + len,
             (uint16_t)(0x0431 |
                        ((d->conn.akm_suite != VWIFI_AKM_NONE) ? 0x0010 : 0)));
    len += 2;
    put_le16(frame + len, 10);       /* listen interval */
    len += 2;

    /* SSID IE — required in an association request. */
    frame[len++] = IEEE80211_EID_SSID;
    frame[len++] = (uint8_t)d->conn.ssid_len;
    memcpy(frame + len, d->conn.ssid, d->conn.ssid_len);
    len += d->conn.ssid_len;

    /* Supported (and Extended Supported) Rates. Required: an AP running
     * hostapd answers an Association Request without them with a bare
     * status 1, and the SSID element alone is not enough to associate. */
    len = ie_put_supp_rates(frame, len, d->conn.channel_freq);

    /* RSN, when the connect asked for a protected network. Built here
     * because WDI does not build it -- see ie_put_rsn. A driver that
     * supplies one (Linux: wpa_supplicant's) knows better, and it is the
     * one the four-way handshake will be checked against. */
    if (!req_has_ie(d, IEEE80211_EID_RSN)) {
        uint16_t before = len;

        len = ie_put_rsn(frame, len, d->conn.akm_sel,
                         d->conn.cipher_pairwise, d->conn.cipher_group,
                         d->conn.mfp);
        rsn_bytes = (uint16_t)(len - before);
    }

    /* RSNXE, when the SAE commit used hash-to-element: an AP rejects an
     * H2E station that does not repeat the capability here. */
    if (d->conn.sae_h2e && !req_has_ie(d, 244)) {
        frame[len++] = 244;
        frame[len++] = 1;
        frame[len++] = 0x20;
    }

    /* Driver-supplied IEs (vendor elements; WDI passes only those). */
    if (d->conn.req_ie_len) {
        memcpy(frame + len, d->conn.req_ies, d->conn.req_ie_len);
        len += d->conn.req_ie_len;
    }

    /* Keep what went out: the management frame BODY -- capability info
     * and listen interval, then the IEs -- and not the 802.11 header.
     *
     * This is the whole WPA2 bug, and it is settled by disassembly
     * rather than by argument. nwifi.sys runs the four-way handshake
     * in the kernel; it arms itself in the ASSOCIATION_COMPLETION
     * handler (nwifi+0x202a0), and the arming step looks for the RSN
     * element in the association request we report back:
     *
     *   1c00203fb  al = params->bReAssocReq
     *              ecx = bReAssocReq ? 10 : 4        <- fixed-field len
     *              ptr = params + uAssocReqOffset + ecx
     *              len = uAssocReqSize - ecx
     *              call find_element(ptr, len, id=48)   ; 48 = RSN
     *   1c002044b  retry with the other fixed-field length
     *   1c00204b4  both failed -> bail, port never armed
     *
     * Four bytes for an association request, ten for a reassociation
     * request -- exactly the fixed-field lengths, and no allowance for
     * a 24-byte MAC header. So the blob has to start at the fixed
     * fields. Handing over the whole frame made nwifi walk elements
     * from addr1[0]: element id 0x02, length 0x11, and off into the
     * weeds. It never found the RSN element, never set the port's
     * armed flag (port+0x1710), and so never routed EAPOL-Key message
     * 1 to the handshake handler at nwifi+0x196d8 -- which is why the
     * frame reached nwifi in every capture and message 2 was never
     * sent.
     *
     * The IE block alone is equally wrong, and was what this sent
     * before: nwifi would then skip the first four IE bytes instead.
     * Neither end of the frame -- the body is the answer. */
    {
        uint16_t keep = (uint16_t)(len - IEEE80211_MGMT_HDR_LEN);

        if (keep > sizeof(d->conn.sent_frame)) {
            keep = (uint16_t)sizeof(d->conn.sent_frame);
        }
        memcpy(d->conn.sent_frame, frame + IEEE80211_MGMT_HDR_LEN, keep);
        d->conn.sent_frame_len = keep;
    }

    VWIFI_TRACE(d, "conn: -> Assoc Request (ssid='%s', %u RSN bytes "
                   "[akm suite %u cipher %u/%u], %u extra IE bytes)",
                d->conn.ssid, rsn_bytes, d->conn.akm_sel,
                d->conn.cipher_pairwise, d->conn.cipher_group,
                d->conn.req_ie_len);
    medium_send_frame(d, frame, len, 0, d->conn.channel_freq,
                      d->ops->now_us(d->be), false);
}

/* Send a robust management frame (deauth, disassoc, action), protected
 * when protection is in force. An AP that negotiated it ignores an
 * unprotected deauth from us and goes on believing we are associated,
 * which then costs the next connect an SA Query timeout. */
static void mgmt_send_robust(struct vwifi_dev *d, uint8_t *frame,
                             uint16_t len, size_t cap)
{
    if (conn_mfp_active(d)) {
        struct vwifi_key_slot *ks = &d->keys.pairwise;
        int elen = slot_encrypt(ks, frame, len, cap);

        if (elen < 0) return;
        len = (uint16_t)elen;
    }
    medium_send_frame(d, frame, len, 0, d->conn.channel_freq,
                      d->ops->now_us(d->be), false);
}

static void conn_send_deauth(struct vwifi_dev *d, uint16_t reason)
{
    uint8_t frame[IEEE80211_MGMT_HDR_LEN + 2 + 24];
    uint16_t len = mgmt_hdr(d, frame, IEEE80211_SUBTYPE_DEAUTH,
                            d->conn.bssid, d->conn.bssid);
    put_le16(frame + len, reason);
    len += 2;

    VWIFI_TRACE(d, "conn: -> Deauth (reason %u)%s", reason,
                conn_mfp_active(d) ? " protected" : "");
    mgmt_send_robust(d, frame, len, sizeof(frame));
}

/* ------------------------------------------------------------
 * SA Query (802.11-2016 11.14)
 * ------------------------------------------------------------ */

static void saq_send(struct vwifi_dev *d, uint8_t action, const uint8_t tid[2])
{
    uint8_t frame[IEEE80211_MGMT_HDR_LEN + 4 + 24];
    uint16_t len = mgmt_hdr(d, frame, IEEE80211_SUBTYPE_ACTION,
                            d->conn.bssid, d->conn.bssid);

    frame[len++] = IEEE80211_CATEGORY_SA_QUERY;
    frame[len++] = action;                      /* 0 request, 1 response */
    frame[len++] = tid[0];
    frame[len++] = tid[1];
    mgmt_send_robust(d, frame, len, sizeof(frame));
}

static void saq_stop(struct vwifi_dev *d)
{
    d->conn.saq_tries = 0;
    timer_clear(d, &d->timers.saq_us);
}

static void saq_try(struct vwifi_dev *d)
{
    uint8_t tid[2];

    d->conn.saq_tries++;
    put_le16(tid, d->conn.saq_tid);
    VWIFI_TRACE(d, "conn: -> SA Query request %u/%u",
                d->conn.saq_tries, VWIFI_SAQ_TRIES);
    saq_send(d, 0, tid);
    timer_set_rel(d, &d->timers.saq_us, VWIFI_SAQ_RETRY_MS);
}

static void saq_start(struct vwifi_dev *d)
{
    if (d->conn.saq_tries) return;              /* already asking */
    d->conn.saq_tid++;
    saq_try(d);
}

static void saq_tick(struct vwifi_dev *d)
{
    struct vwifi_disconnect_ev ev = { 0 };

    if (!d->conn.saq_tries || !conn_mfp_active(d)) return;
    if (d->conn.saq_tries < VWIFI_SAQ_TRIES) {
        saq_try(d);
        return;
    }

    VWIFI_TRACE(d, "conn: SA Query unanswered -- the AP has lost us");
    d->conn.saq_tries = 0;
    d->conn.state = VWIFI_CONN_IDLE;
    memset(&d->keys, 0, sizeof(d->keys));
    ev.reason_code = 6;      /* class 2 frame from nonauthenticated STA */
    vwifi_post_event(d, VWIFI_EV_DISCONNECTED, &ev, sizeof(ev));
}

/* Emit ASSOC_RESULT to the driver. */
static void conn_emit_assoc_result(struct vwifi_dev *d, uint16_t status_code,
                                   const uint8_t *resp_ies, uint16_t ie_len)
{
    uint8_t payload[sizeof(struct vwifi_assoc_result) +
                    2 * VWIFI_ASSOC_IE_MAX];
    struct vwifi_assoc_result *r = (struct vwifi_assoc_result *)payload;
    uint16_t req_len = d->conn.sent_frame_len;

    if (ie_len > VWIFI_ASSOC_IE_MAX) ie_len = VWIFI_ASSOC_IE_MAX;
    if (req_len > VWIFI_ASSOC_IE_MAX) req_len = VWIFI_ASSOC_IE_MAX;

    memset(r, 0, sizeof(*r));
    memcpy(r->bssid, d->conn.bssid, 6);
    r->flags       = d->conn.mfp ? VWIFI_ASSOC_F_MFP : 0;
    r->status_code = status_code;
    r->aid         = d->conn.aid;
    r->ie_len      = ie_len;
    r->req_ie_len  = req_len;
    if (ie_len && resp_ies) {
        memcpy(payload + sizeof(*r), resp_ies, ie_len);
    }
    /* Our own request IEs after the AP's, so a reader that knows only
     * about ie_len reads exactly what it always did. */
    if (req_len) {
        memcpy(payload + sizeof(*r) + ie_len, d->conn.sent_frame, req_len);
    }

    VWIFI_TRACE(d, "conn: ASSOC_RESULT status=%u aid=%u resp ies=%u "
                   "req ies=%u",
                status_code, d->conn.aid, ie_len, req_len);
    vwifi_post_event(d, VWIFI_EV_ASSOC_RESULT, payload,
                     sizeof(*r) + ie_len + req_len);
}

static void conn_fail(struct vwifi_dev *d, uint16_t status_code)
{
    timer_clear(d, &d->timers.conn_us);
    d->conn.state = VWIFI_CONN_IDLE;
    conn_emit_assoc_result(d, status_code, NULL, 0);
}

/* ------------------------------------------------------------
 * SAE
 * ------------------------------------------------------------ */

static void sae_post(struct vwifi_dev *d, uint16_t kind,
                     const uint8_t *frame, uint16_t frame_len)
{
    uint8_t buf[sizeof(struct vwifi_sae_ev) + VWIFI_SAE_FRAME_MAX];
    struct vwifi_sae_ev *ev = (struct vwifi_sae_ev *)buf;

    if (frame_len > VWIFI_SAE_FRAME_MAX) return;
    memset(ev, 0, sizeof(*ev));
    memcpy(ev->bssid, d->conn.bssid, 6);
    ev->kind      = kind;
    ev->frame_len = frame_len;
    if (frame_len) memcpy(buf + sizeof(*ev), frame, frame_len);

    /* Everything but an error leaves the next move with the supplicant. */
    if (kind != VWIFI_SAE_EV_ERROR) {
        d->conn.sae_wait_host = true;
        timer_set_rel(d, &d->timers.conn_us, VWIFI_CONN_TIMEOUT_MS);
    }
    vwifi_post_event(d, VWIFI_EV_SAE_AUTH, buf,
                     (uint32_t)(sizeof(*ev) + frame_len));
}

static void sae_transmit(struct vwifi_dev *d)
{
    /* A fresh sequence number each time: a retransmission from here is a
     * new frame, not a MAC-level retry. */
    put_le16(d->conn.sae_frame + 22, (uint16_t)(d->seq_num++ << 4));
    d->conn.sae_tries++;
    medium_send_frame(d, d->conn.sae_frame, d->conn.sae_len, 0,
                      d->conn.channel_freq, d->ops->now_us(d->be), false);
    timer_set_rel(d, &d->timers.conn_us, VWIFI_SAE_RETRY_MS);
}

static void sae_timeout(struct vwifi_dev *d)
{
    if (!d->conn.sae_wait_host && d->conn.sae_tries < VWIFI_SAE_TRIES) {
        if (d->conn.sae_trans == 1) {
            VWIFI_TRACE(d, "sae: no answer to our commit, sending it again");
            sae_transmit(d);
        } else {
            /* The AP may have taken our confirm and lost its own, and
             * then only a confirm with a higher counter gets a reply. */
            VWIFI_TRACE(d, "sae: no answer to our confirm, asking for "
                           "a new one");
            sae_post(d, VWIFI_SAE_EV_CONFIRM_RESEND, NULL, 0);
        }
        return;
    }
    VWIFI_TRACE(d, "sae: gave up waiting for the %s",
                d->conn.sae_wait_host ? "supplicant" : "AP");
    sae_post(d, VWIFI_SAE_EV_ERROR, NULL, 0);
    conn_fail(d, 16);
}

/* An SAE authentication frame from the AP. The supplicant judges it,
 * status code included: an anti-clogging request (76) or a rejected
 * group (77) is an answer to act on, not a failure. */
static void sae_rx(struct vwifi_dev *d, const uint8_t *frame,
                   uint16_t frame_len)
{
    uint16_t trans  = get_le16(frame + IEEE80211_MGMT_HDR_LEN + 2);
    uint16_t status = get_le16(frame + IEEE80211_MGMT_HDR_LEN + 4);

    if (d->conn.sae_wait_host || trans != d->conn.sae_trans) {
        VWIFI_TRACE(d, "sae: <- transaction %u ignored (expecting %u%s)",
                    trans, d->conn.sae_trans,
                    d->conn.sae_wait_host ? ", supplicant busy" : "");
        return;
    }
    VWIFI_TRACE(d, "sae: <- %s status %u, %u bytes",
                trans == 1 ? "commit" : "confirm", status, frame_len);
    sae_post(d, trans == 1 ? VWIFI_SAE_EV_COMMIT_RX
                           : VWIFI_SAE_EV_CONFIRM_RX, frame, frame_len);
}

static int32_t op_sae_auth(struct vwifi_dev *d,
                           const void *in_buf, uint32_t in_len)
{
    const struct vwifi_sae_auth *a = in_buf;
    uint8_t *f = d->conn.sae_frame;
    uint16_t len;

    if (in_len < sizeof(*a) || in_len < sizeof(*a) + a->body_len) return -22;
    if (d->conn.state != VWIFI_CONN_SAE ||
        memcmp(a->bssid, d->conn.bssid, 6) != 0) return -22;

    if (a->transaction == 0) {
        if (a->status != IEEE80211_STATUS_SUCCESS) {
            VWIFI_TRACE(d, "sae: the supplicant refused the AP (%u)",
                        a->status);
            conn_fail(d, a->status);
            return 0;
        }
        VWIFI_TRACE(d, "sae: authenticated, associating");
        d->conn.state = VWIFI_CONN_ASSOC_SENT;
        conn_send_assoc_req(d);
        timer_set_rel(d, &d->timers.conn_us, VWIFI_CONN_TIMEOUT_MS);
        return 0;
    }

    if (a->transaction > 2) return -22;
    if (IEEE80211_MGMT_HDR_LEN + 6 + a->body_len > VWIFI_SAE_FRAME_MAX) {
        return -22;
    }

    len = mgmt_hdr(d, f, IEEE80211_SUBTYPE_AUTH, d->conn.bssid, d->conn.bssid);
    put_le16(f + len, IEEE80211_AUTH_ALG_SAE); len += 2;
    put_le16(f + len, a->transaction);         len += 2;
    put_le16(f + len, a->status);              len += 2;
    memcpy(f + len, (const uint8_t *)in_buf + sizeof(*a), a->body_len);
    len = (uint16_t)(len + a->body_len);

    /* A repeated confirm is a retry the supplicant was asked for, and
     * counts against the same limit. */
    if (a->transaction != d->conn.sae_trans || a->transaction == 1) {
        d->conn.sae_tries = 0;
    }
    if (a->transaction == 1) {
        d->conn.sae_h2e = (a->status == IEEE80211_STATUS_SAE_H2E);
    }
    d->conn.sae_trans     = a->transaction;
    d->conn.sae_len       = len;
    d->conn.sae_wait_host = false;
    VWIFI_TRACE(d, "sae: -> %s status %u, %u bytes",
                a->transaction == 1 ? "commit" : "confirm", a->status, len);
    sae_transmit(d);
    return 0;
}

/* Handle an Auth Response addressed to us. */
static void conn_rx_auth_resp(struct vwifi_dev *d,
                              const uint8_t *frame, uint16_t frame_len)
{
    const uint8_t *body = frame + IEEE80211_MGMT_HDR_LEN;
    uint16_t seq, status;

    if (d->conn.state == VWIFI_CONN_SAE) {
        if (frame_len >= IEEE80211_MGMT_HDR_LEN + 6 &&
            memcmp(frame + 10, d->conn.bssid, 6) == 0 &&
            get_le16(body) == IEEE80211_AUTH_ALG_SAE) {
            sae_rx(d, frame, frame_len);
        }
        return;
    }
    if (d->conn.state != VWIFI_CONN_AUTH_SENT) return;
    if (frame_len < IEEE80211_MGMT_HDR_LEN + 6) return;
    if (memcmp(frame + 10, d->conn.bssid, 6) != 0) return;   /* not our AP */

    seq    = get_le16(body + 2);
    status = get_le16(body + 4);

    /* Open System: we sent seq 1, the AP replies with seq 2. */
    if (seq != 2) {
        VWIFI_TRACE(d, "conn: <- Auth Response seq %u (ignoring)", seq);
        return;
    }
    if (status != IEEE80211_STATUS_SUCCESS) {
        VWIFI_TRACE(d, "conn: <- Auth Response REJECTED status=%u", status);
        conn_fail(d, status);
        return;
    }

    VWIFI_TRACE(d, "conn: <- Auth Response OK, associating");
    d->conn.state = VWIFI_CONN_ASSOC_SENT;
    conn_send_assoc_req(d);
    timer_set_rel(d, &d->timers.conn_us, VWIFI_CONN_TIMEOUT_MS);
}

/* Handle an Assoc Response addressed to us. */
static void conn_rx_assoc_resp(struct vwifi_dev *d,
                               const uint8_t *frame, uint16_t frame_len)
{
    const uint8_t *body = frame + IEEE80211_MGMT_HDR_LEN;
    uint16_t status, aid;

    if (d->conn.state != VWIFI_CONN_ASSOC_SENT) return;
    if (frame_len < IEEE80211_MGMT_HDR_LEN + 6) return;
    if (memcmp(frame + 10, d->conn.bssid, 6) != 0) return;

    /* Assoc Response body: capability (2), status (2), AID (2), IEs. */
    status = get_le16(body + 2);
    aid    = get_le16(body + 4) & 0x3FFF;   /* top two bits are reserved */


    timer_clear(d, &d->timers.conn_us);

    if (status != IEEE80211_STATUS_SUCCESS) {
        VWIFI_TRACE(d, "conn: <- Assoc Response REJECTED status=%u", status);
        d->conn.state = VWIFI_CONN_IDLE;
        conn_emit_assoc_result(d, status, NULL, 0);
        return;
    }

    d->conn.aid   = aid;
    d->conn.state = VWIFI_CONN_ASSOCIATED;

    VWIFI_TRACE(d, "conn: ASSOCIATED aid=%u", aid);
    /* The response frame BODY, for the same reason as the request, and
     * with the same evidence behind it. nwifi reads this one at
     * nwifi+0x20f34:
     *
     *   r9d = uAssocRespSize ; if (r9d < 6) bail
     *   r8  = params + 6 + uAssocRespOffset
     *   r9d = uAssocRespSize - 6
     *   call parse_ies(r8, r9d)
     *
     * Six bytes: capability, status code, AID. Again no allowance for
     * a MAC header, so again the blob starts at the fixed fields. */
    conn_emit_assoc_result(d, IEEE80211_STATUS_SUCCESS, body,
                           (uint16_t)(frame_len - IEEE80211_MGMT_HDR_LEN));
}

/* Handle a Deauth/Disassoc from the AP. */
static void conn_rx_deauth(struct vwifi_dev *d,
                           const uint8_t *frame, uint16_t frame_len)
{
    struct vwifi_disconnect_ev ev = { 0 };

    if (d->conn.state == VWIFI_CONN_IDLE) return;
    if (memcmp(frame + 10, d->conn.bssid, 6) != 0) return;

    if (frame_len >= IEEE80211_MGMT_HDR_LEN + 2) {
        ev.reason_code = get_le16(frame + IEEE80211_MGMT_HDR_LEN);
    }
    ev.local = 0;

    timer_clear(d, &d->timers.conn_us);
    saq_stop(d);
    d->conn.state = VWIFI_CONN_IDLE;
    memset(&d->keys, 0, sizeof(d->keys));

    VWIFI_TRACE(d, "conn: <- Deauth from AP, reason %u", ev.reason_code);
    vwifi_post_event(d, VWIFI_EV_DISCONNECTED, &ev, sizeof(ev));
}

/* What a BSS's RSN element offers, from whichever frame we have heard. */
struct bss_rsn {
    uint32_t akms;             /* bit n = AKM suite 00-0F-AC:n */
    bool     mfp_capable;
};

static bool bss_get_rsn(struct vwifi_dev *d, const uint8_t bssid[6],
                        struct bss_rsn *out)
{
    const struct vwifi_bss *b = bss_find(d, bssid);
    const uint8_t *f, *r;
    uint16_t len, off, n, count;

    memset(out, 0, sizeof(*out));
    if (!b || !b->valid) return false;
    f   = b->beacon_len ? b->beacon : b->probe;
    len = b->beacon_len ? b->beacon_len : b->probe_len;

    for (off = IEEE80211_IE_OFFSET; off + 2 <= len;
         off = (uint16_t)(off + 2 + f[off + 1])) {
        if (f[off] != IEEE80211_EID_RSN) continue;
        r = f + off + 2;
        len = f[off + 1] < len - off - 2 ? f[off + 1]
                                         : (uint16_t)(len - off - 2);
        /* version, group suite, pairwise list, AKM list, capabilities */
        n = 6;
        for (unsigned list = 0; list < 2; list++) {
            if (n + 2 > len) return list > 0;
            count = get_le16(r + n);
            n = (uint16_t)(n + 2);
            if (count > (len - n) / 4) return false;
            for (; count; count--, n = (uint16_t)(n + 4)) {
                if (list == 1 && memcmp(r + n, rsn_oui, 3) == 0 &&
                    r[n + 3] < 32) {
                    out->akms |= 1u << r[n + 3];
                }
            }
        }
        out->mfp_capable = n + 2 <= len && (r[n] & 0x80) != 0;
        return true;
    }
    return false;
}

/* The AKM suite to ask for. WDI and the ABI name a family -- 802.1X, PSK
 * -- and the network decides the member: a WPA3-Enterprise-only AP offers
 * just the SHA-256 one. The original suite wins where both are offered. */
static uint8_t conn_pick_akm(uint16_t akm, const struct bss_rsn *rsn)
{
    uint8_t base = rsn_akm_selector(akm);
    uint8_t sha256 = base == 1 ? 5 : base == 2 ? 6 : 0;

    if (sha256 && !(rsn->akms & (1u << base)) &&
        (rsn->akms & (1u << sha256))) {
        return sha256;
    }
    return base;
}

static int32_t op_connect(struct vwifi_dev *d, const void *in_buf, uint32_t in_len)
{
    const struct vwifi_connect_req *req = in_buf;
    struct bss_rsn rsn;

    if (in_len < sizeof(*req)) return -22;                  /* -EINVAL */
    if (d->op_mode == VWIFI_MODE_MONITOR) return -1;
    if (d->conn.state != VWIFI_CONN_IDLE) return -16;       /* -EBUSY */
    if (d->scan.state != VWIFI_SCAN_IDLE) return -16;       /* scan in flight */

    memset(&d->conn, 0, sizeof(d->conn));
    memcpy(d->conn.bssid, req->bssid, 6);
    d->conn.ssid_len = (req->ssid_len > 32) ? 32 : req->ssid_len;
    memcpy(d->conn.ssid, req->ssid, d->conn.ssid_len);
    d->conn.channel_freq    = req->channel_freq;
    d->conn.auth_algo       = req->auth_algo;
    d->conn.cipher_pairwise = req->cipher_pairwise;
    d->conn.cipher_group    = req->cipher_group;
    d->conn.akm_suite       = req->akm_suite;
    (void)bss_get_rsn(d, req->bssid, &rsn);
    d->conn.mfp = req->auth_algo == VWIFI_AUTH_SAE ||
                  req->akm_suite == VWIFI_AKM_8021X_192 ||
                  ((req->flags & VWIFI_CONNECT_F_MFP) != 0 &&
                   rsn.mfp_capable);
    d->conn.akm_sel = conn_pick_akm(req->akm_suite, &rsn);
    timer_clear(d, &d->timers.saq_us);

    /* Copy the driver's association IEs (RSN element etc). */
    d->conn.req_ie_len = req->assoc_ie_len;
    if (d->conn.req_ie_len > VWIFI_ASSOC_IE_MAX) {
        d->conn.req_ie_len = VWIFI_ASSOC_IE_MAX;
    }
    if (d->conn.req_ie_len) {
        if (in_len < sizeof(*req) + d->conn.req_ie_len) return -22;
        memcpy(d->conn.req_ies, (const uint8_t *)in_buf + sizeof(*req),
               d->conn.req_ie_len);
    }

    /*
     * Tune to the target's channel for the exchange.
     *
     * A driver that omits the channel is the common case, not an edge
     * one: wpa_supplicant leaves it unset whenever it is willing to let
     * the driver roam, and WDI's connect parameters do not carry one at
     * all. Falling back to "whatever we are tuned to" is wrong there --
     * after a scan that is the restored pre-scan channel, which on a
     * radio that has never been tuned is nothing in particular.
     *
     * The device already knows the answer: it scanned this BSS and kept
     * its channel. Use it, and leave the current channel as the last
     * resort for a BSSID we have genuinely never heard.
     */
    if (!d->conn.channel_freq) {
        struct vwifi_bss *b = bss_find(d, d->conn.bssid);

        if (b && b->valid && b->channel_freq) {
            d->conn.channel_freq = b->channel_freq;
            VWIFI_TRACE(d, "conn: no channel given, using %u MHz from "
                           "the BSS table", b->channel_freq);
        }
    }

    if (d->conn.channel_freq) {
        d->channel.primary_freq = d->conn.channel_freq;
    } else {
        d->conn.channel_freq = d->channel.primary_freq;
    }

    VWIFI_TRACE(d, "conn: connecting to %02x:%02x:%02x:%02x:%02x:%02x "
                   "ssid='%s' freq=%u akm=%u",
                d->conn.bssid[0], d->conn.bssid[1], d->conn.bssid[2],
                d->conn.bssid[3], d->conn.bssid[4], d->conn.bssid[5],
                d->conn.ssid, d->conn.channel_freq, d->conn.akm_suite);

    if (d->conn.auth_algo == VWIFI_AUTH_SAE) {
        /* Nothing goes out until the supplicant has made a commit. */
        d->conn.state = VWIFI_CONN_SAE;
        sae_post(d, VWIFI_SAE_EV_COMMIT_NEEDED, NULL, 0);
        return 0;
    }

    d->conn.state = VWIFI_CONN_AUTH_SENT;
    conn_send_auth_req(d);
    timer_set_rel(d, &d->timers.conn_us, VWIFI_CONN_TIMEOUT_MS);
    return 0;
}

static int32_t op_disconnect(struct vwifi_dev *d,
                             const void *in_buf, uint32_t in_len)
{
    const struct vwifi_disconnect_req *req = in_buf;
    struct vwifi_disconnect_ev ev = { 0 };
    uint16_t reason = 3;   /* STA is leaving */

    if (in_len >= sizeof(*req)) reason = req->reason_code;

    /* Already idle -- and the event still goes out.
     *
     * This used to return success and post nothing, on the reasoning
     * that there was no association to tear down. True, and it cost
     * five seconds every time: the driver completes
     * OID_WDI_TASK_DISCONNECT on the DISCONNECTED event, so with no
     * event it waits out its whole watchdog before answering the OS.
     *
     * Measured on the WPA2 bring-up: the AP disassociated us at
     * t=1020.045, wlansvc sent its own disconnect at t=1021.045 into a
     * device that was already idle, and the completion did not go up
     * until t=1026.061 -- "no DISCONNECTED event from the device --
     * completing the disconnect anyway".
     *
     * The request was "disconnect" and the outcome is "disconnected",
     * so saying so is not a lie about state, it is an answer. The
     * event is idempotent by design: the driver's handler clears
     * association state that is already clear. */
    if (d->conn.state == VWIFI_CONN_IDLE) {
        ev.reason_code = reason;
        ev.local       = 1;
        VWIFI_TRACE(d, "conn: disconnect requested while already idle "
                       "-- confirming anyway (reason %u)", reason);
        vwifi_post_event(d, VWIFI_EV_DISCONNECTED, &ev, sizeof(ev));
        return 0;
    }

    if (d->conn.state == VWIFI_CONN_ASSOCIATED) {
        conn_send_deauth(d, reason);
    }

    timer_clear(d, &d->timers.conn_us);
    saq_stop(d);
    d->conn.state = VWIFI_CONN_IDLE;
    /* Keys are per-association; drop them so a stale PTK can never be
     * used against a new AP. */
    memset(&d->keys, 0, sizeof(d->keys));

    ev.reason_code = reason;
    ev.local       = 1;
    vwifi_post_event(d, VWIFI_EV_DISCONNECTED, &ev, sizeof(ev));
    return 0;
}

/* A group-addressed deauth or disassociation from our AP, believed only
 * with a valid BIP MIC under the IGTK. */
static void conn_rx_group_mgmt(struct vwifi_dev *d,
                               const uint8_t *frame, uint16_t frame_len)
{
    uint8_t subtype = (frame[0] >> 4) & 0xF;
    uint8_t ipn[VWIFI_PN_LEN], kid = 0;
    struct vwifi_key_slot *ks;
    size_t mmie;
    int plen;

    if (!conn_mfp_active(d)) return;
    if (subtype != IEEE80211_SUBTYPE_DEAUTH &&
        subtype != IEEE80211_SUBTYPE_DISASSOC) return;
    if (memcmp(frame + 10, d->conn.bssid, 6) != 0) return;

    mmie = d->conn.akm_sel == 12 ? VWIFI_MMIE_GMAC_LEN : VWIFI_MMIE_LEN;
    if (!vwifi_bip_parse(frame, frame_len, mmie, ipn, &kid) ||
        kid < 4 || kid > 5 || !d->keys.igtk[kid - 4].valid) {
        VWIFI_TRACE(d, "conn: unprotected broadcast deauth ignored (MFP)");
        return;
    }
    ks = &d->keys.igtk[kid - 4];
    if (ks->rx_mgmt_pn_valid && vwifi_pn_cmp(ipn, ks->rx_mgmt_pn) <= 0) {
        VWIFI_TRACE(d, "conn: replayed broadcast deauth ignored");
        return;
    }
    plen = ks->cipher == VWIFI_CIPHER_BIP_GMAC256
               ? vwifi_bip_gmac_verify(&ks->gcm, frame, frame_len)
               : vwifi_bip_verify(&ks->aes, frame, frame_len);
    if (plen < 0) {
        VWIFI_TRACE(d, "conn: forged broadcast deauth ignored (bad MIC)");
        return;
    }
    memcpy(ks->rx_mgmt_pn, ipn, VWIFI_PN_LEN);
    ks->rx_mgmt_pn_valid = true;
    conn_rx_deauth(d, frame, (uint16_t)plen);
}

/* Decrypt a protected unicast management frame into `out`. Returns the
 * plaintext length, or 0 if it should be dropped. */
static uint16_t mgmt_decrypt(struct vwifi_dev *d, const uint8_t *frame,
                             uint16_t frame_len, uint8_t *out, size_t cap)
{
    struct vwifi_key_slot *ks = &d->keys.pairwise;
    uint8_t pn[VWIFI_PN_LEN];
    int len;

    if (!ks->valid || frame_len > cap ||
        frame_len < IEEE80211_MGMT_HDR_LEN + VWIFI_CCMP_HDR_LEN +
                    VWIFI_CCMP_MIC_LEN ||
        memcmp(frame + 10, d->conn.bssid, 6) != 0) {
        return 0;
    }
    memcpy(out, frame, frame_len);
    vwifi_ccmp_parse_header(out + IEEE80211_MGMT_HDR_LEN, pn, NULL);
    if (ks->rx_mgmt_pn_valid && vwifi_pn_cmp(pn, ks->rx_mgmt_pn) <= 0) {
        VWIFI_TRACE(d, "conn: replayed management frame dropped");
        return 0;
    }
    len = slot_decrypt(ks, out, frame_len);
    if (len < 0) {
        VWIFI_TRACE(d, "conn: management frame failed to decrypt (%d)", len);
        return 0;
    }
    memcpy(ks->rx_mgmt_pn, pn, VWIFI_PN_LEN);
    ks->rx_mgmt_pn_valid = true;
    return (uint16_t)len;
}

/* An action frame that decrypted under our pairwise key. */
static void conn_rx_action(struct vwifi_dev *d,
                           const uint8_t *frame, uint16_t frame_len)
{
    const uint8_t *b = frame + IEEE80211_MGMT_HDR_LEN;

    if (frame_len < IEEE80211_MGMT_HDR_LEN + 4 ||
        b[0] != IEEE80211_CATEGORY_SA_QUERY) return;

    if (b[1] == 0) {
        VWIFI_TRACE(d, "conn: <- SA Query request, answering");
        saq_send(d, 1, b + 2);
    } else if (b[1] == 1 && d->conn.saq_tries &&
               get_le16(b + 2) == d->conn.saq_tid) {
        VWIFI_TRACE(d, "conn: <- SA Query response: still associated, the "
                       "deauth was forged");
        saq_stop(d);
    }
}

/* Route a management frame addressed to us into the connect machine.
 * Returns true if the frame was consumed internally. */
static bool conn_rx_mgmt(struct vwifi_dev *d,
                         const uint8_t *frame, uint16_t frame_len)
{
    uint8_t plain[VWIFI_MAX_FRAME_SIZE];
    uint8_t subtype;

    if (frame_len < IEEE80211_MGMT_HDR_LEN) return false;
    if (((frame[0] >> 2) & 0x3) != 0) return false;          /* not mgmt */
    if (frame[4] & 0x01) {
        conn_rx_group_mgmt(d, frame, frame_len);
        return false;
    }
    if (memcmp(frame + 4, d->sta_mac, 6) != 0) return false; /* not for us */

    subtype = (frame[0] >> 4) & 0xF;

    if ((frame[1] & 0x40) && subtype != IEEE80211_SUBTYPE_AUTH) {
        frame_len = mgmt_decrypt(d, frame, frame_len, plain, sizeof(plain));
        if (frame_len == 0) return true;
        frame = plain;
        if (subtype == IEEE80211_SUBTYPE_ACTION) {
            conn_rx_action(d, frame, frame_len);
            return true;
        }
    } else if (conn_mfp_active(d) &&
               (subtype == IEEE80211_SUBTYPE_DEAUTH ||
                subtype == IEEE80211_SUBTYPE_DISASSOC)) {
        /* The deauthentication attack protection exists for. Reason 6 or
         * 7 is also what an AP that rebooted sends, so ask it. */
        uint16_t reason = frame_len >= IEEE80211_MGMT_HDR_LEN + 2
                          ? get_le16(frame + IEEE80211_MGMT_HDR_LEN) : 0;

        VWIFI_TRACE(d, "conn: unprotected deauth ignored (MFP, reason %u)",
                    reason);
        if ((reason == 6 || reason == 7) &&
            memcmp(frame + 10, d->conn.bssid, 6) == 0) {
            saq_start(d);
        }
        return true;
    }

    switch (subtype) {
    case IEEE80211_SUBTYPE_AUTH:
        conn_rx_auth_resp(d, frame, frame_len);
        return true;
    case IEEE80211_SUBTYPE_ASSOC_RESP:
        conn_rx_assoc_resp(d, frame, frame_len);
        return true;
    case IEEE80211_SUBTYPE_DEAUTH:
    case IEEE80211_SUBTYPE_DISASSOC:
        conn_rx_deauth(d, frame, frame_len);
        return true;
    default:
        return false;
    }
}

/* Connect timeout — no Auth/Assoc Response arrived in time. */
static void conn_timeout(struct vwifi_dev *d)
{
    if (d->conn.state == VWIFI_CONN_SAE) {
        sae_timeout(d);
        return;
    }

    /* Which stage ran out, by name. "timeout in state 1" needs the
     * enum to hand at the moment the log is meant to be answering a
     * question, and the two stages fail for different reasons: no Auth
     * Response means the AP never engaged, while no Assoc Response
     * means it did and then went quiet. */
    VWIFI_TRACE(d, "conn: %s Response timed out after %u ms",
                (d->conn.state == VWIFI_CONN_AUTH_SENT) ? "Auth" : "Assoc",
                VWIFI_CONN_TIMEOUT_MS);
    /* 802.11 status 16 = "authentication sequence timeout"; use it for
     * both stages so the driver sees a definite failure code. */
    conn_fail(d, 16);
}


/* ============================================================
 * SoftAP implementation (Phase 5)
 * ============================================================ */

/* One Time Unit is 1024 microseconds, not 1000. Getting this wrong
 * makes beacon timing drift ~2.4% — invisible in casual testing,
 * obvious to anything measuring beacon intervals. */
#define TU_TO_US(tu)  ((uint64_t)(tu) * 1024ULL)

static struct vwifi_ap_sta *ap_sta_find(struct vwifi_dev *d, const uint8_t mac[6])
{
    for (unsigned i = 0; i < VWIFI_AP_MAX_STA; i++) {
        if (d->ap.sta[i].valid && memcmp(d->ap.sta[i].mac, mac, 6) == 0) {
            return &d->ap.sta[i];
        }
    }
    return NULL;
}

static struct vwifi_ap_sta *ap_sta_alloc(struct vwifi_dev *d, const uint8_t mac[6])
{
    for (unsigned i = 0; i < VWIFI_AP_MAX_STA; i++) {
        if (!d->ap.sta[i].valid) {
            struct vwifi_ap_sta *st = &d->ap.sta[i];
            memset(st, 0, sizeof(*st));
            memcpy(st->mac, mac, 6);
            st->valid = true;
            st->aid   = d->ap.next_aid++;
            if (d->ap.next_aid > 2007) d->ap.next_aid = 1;  /* 802.11 AID range */
            return st;
        }
    }
    return NULL;   /* table full */
}

/* Build a beacon or probe response. They share a body layout:
 * timestamp(8) beacon-interval(2) capability(2) then IEs. */
static uint16_t ap_build_beacon_like(struct vwifi_dev *d, uint8_t *buf,
                                     uint8_t subtype, const uint8_t *da)
{
    uint16_t len;
    uint16_t caps = 0x0001;   /* ESS */

    /* Advertise privacy when the driver gave us an RSN element. */
    if (d->ap.ie_len) caps |= 0x0010;

    len = mgmt_hdr(d, buf, subtype, da, d->sta_mac);

    /* Timestamp: our TSF. */
    {
        uint64_t tsf = d->ops->now_us(d->be);
        for (int i = 0; i < 8; i++) buf[len + i] = (uint8_t)(tsf >> (8 * i));
        len += 8;
    }
    put_le16(buf + len, d->ap.beacon_interval_tu); len += 2;
    put_le16(buf + len, caps);                     len += 2;

    /* SSID IE. */
    buf[len++] = IEEE80211_EID_SSID;
    buf[len++] = (uint8_t)d->ap.ssid_len;
    memcpy(buf + len, d->ap.ssid, d->ap.ssid_len);
    len += d->ap.ssid_len;

    /* Supported rates IE — a station that sees no rates may refuse to
     * associate, so this is not optional in practice. Band-aware: the
     * CCK rates this used to advertise unconditionally do not exist on
     * 5 GHz, and a station that reads them there sees a beacon whose
     * basic-rate set it cannot satisfy. */
    len = ie_put_supp_rates(buf, len, d->ap.channel_freq);

    /* DS Parameter Set — tells scanners which channel we're really on,
     * which matters when a beacon is heard on an adjacent channel. */
    buf[len++] = 3;    /* EID_DS_PARAMS */
    buf[len++] = 1;
    buf[len++] = (uint8_t)freq_to_chan(d->ap.channel_freq);

    /* Driver-supplied IEs (RSN for WPA2, vendor elements, ...). */
    if (d->ap.ie_len) {
        memcpy(buf + len, d->ap.ies, d->ap.ie_len);
        len += d->ap.ie_len;
    }
    return len;
}

static void ap_beacon_send(struct vwifi_dev *d)
{
    uint8_t frame[256 + VWIFI_AP_IE_MAX];
    uint16_t len;
    static const uint8_t bcast[6] = { 0xFF,0xFF,0xFF,0xFF,0xFF,0xFF };

    if (!d->ap.running) return;

    len = ap_build_beacon_like(d, frame, IEEE80211_SUBTYPE_BEACON, bcast);
    medium_send_frame(d, frame, len, 0, d->ap.channel_freq,
                      d->ops->now_us(d->be), false);
}

/* Send a beacon and schedule the next one.
 *
 * `due_us` is the deadline this beacon was scheduled for, or 0 for the
 * very first beacon. The next deadline advances from `due_us`, NOT from
 * the current time — the host timer only has millisecond granularity,
 * so re-basing on "now" every interval would accumulate the rounding
 * error into steadily drifting beacons. Anything measuring beacon
 * timing (a sniffer, a station's TSF sync) would see the drift. */
static void ap_beacon_tick(struct vwifi_dev *d, uint64_t due_us)
{
    uint64_t base;

    if (!d->ap.running) return;

    ap_beacon_send(d);

    base = due_us ? due_us : d->ops->now_us(d->be);
    d->timers.beacon_us = base + TU_TO_US(d->ap.beacon_interval_tu);
}

static void ap_send_probe_resp(struct vwifi_dev *d, const uint8_t *da)
{
    uint8_t frame[256 + VWIFI_AP_IE_MAX];
    uint16_t len = ap_build_beacon_like(d, frame,
                                        IEEE80211_SUBTYPE_PROBE_RESP, da);
    VWIFI_TRACE(d, "ap: -> Probe Response to %02x:%02x:%02x:%02x:%02x:%02x",
                da[0], da[1], da[2], da[3], da[4], da[5]);
    medium_send_frame(d, frame, len, 0, d->ap.channel_freq,
                      d->ops->now_us(d->be), false);
}

static void ap_send_auth_resp(struct vwifi_dev *d, const uint8_t *da,
                              uint16_t status)
{
    uint8_t frame[IEEE80211_MGMT_HDR_LEN + 6];
    uint16_t len = mgmt_hdr(d, frame, IEEE80211_SUBTYPE_AUTH, da, d->sta_mac);

    put_le16(frame + len, IEEE80211_AUTH_ALG_OPEN); len += 2;
    put_le16(frame + len, 2);                       len += 2;  /* seq 2 */
    put_le16(frame + len, status);                  len += 2;

    VWIFI_TRACE(d, "ap: -> Auth Response status=%u", status);
    medium_send_frame(d, frame, len, 0, d->ap.channel_freq,
                      d->ops->now_us(d->be), false);
}

static void ap_send_assoc_resp(struct vwifi_dev *d, const uint8_t *da,
                               uint16_t status, uint16_t aid)
{
    uint8_t frame[IEEE80211_MGMT_HDR_LEN + 6 + 16];
    uint16_t len = mgmt_hdr(d, frame, IEEE80211_SUBTYPE_ASSOC_RESP,
                            da, d->sta_mac);

    put_le16(frame + len, 0x0001);           len += 2;   /* capability: ESS */
    put_le16(frame + len, status);           len += 2;
    /* Real APs set the top two bits of the AID field. */
    put_le16(frame + len, (uint16_t)(aid | 0xC000)); len += 2;

    /* Supported rates, echoed back. */
    frame[len++] = 1; frame[len++] = 4;
    frame[len++] = 0x82; frame[len++] = 0x84;
    frame[len++] = 0x8B; frame[len++] = 0x96;

    VWIFI_TRACE(d, "ap: -> Assoc Response status=%u aid=%u", status, aid);
    medium_send_frame(d, frame, len, 0, d->ap.channel_freq,
                      d->ops->now_us(d->be), false);
}

/* Does a probe request target us? A zero-length SSID IE is a wildcard
 * probe, which every AP answers. */
static bool ap_probe_matches(struct vwifi_dev *d,
                             const uint8_t *frame, uint16_t frame_len)
{
    const uint8_t *ies = frame + IEEE80211_MGMT_HDR_LEN;
    uint16_t ie_len;
    uint8_t  ssid[33];
    uint16_t ssid_len;

    if (frame_len < IEEE80211_MGMT_HDR_LEN) return false;
    ie_len = frame_len - IEEE80211_MGMT_HDR_LEN;

    if (!ies_find_ssid(ies, ie_len, ssid, &ssid_len)) return false;
    if (ssid_len == 0) return true;                       /* wildcard */
    if (ssid_len != d->ap.ssid_len) return false;
    return memcmp(ssid, d->ap.ssid, ssid_len) == 0;
}

/* Handle a management frame arriving while we are an AP. Returns true
 * if consumed. */
static bool ap_rx_mgmt(struct vwifi_dev *d,
                       const uint8_t *frame, uint16_t frame_len)
{
    uint8_t subtype;
    const uint8_t *sa;
    struct vwifi_ap_sta *st;
    static const uint8_t bcast[6] = { 0xFF,0xFF,0xFF,0xFF,0xFF,0xFF };

    if (!d->ap.running) return false;
    if (frame_len < IEEE80211_MGMT_HDR_LEN) return false;
    if (((frame[0] >> 2) & 0x3) != 0) return false;      /* not mgmt */

    subtype = (frame[0] >> 4) & 0xF;
    sa = frame + 10;   /* addr2 */

    /* Ignore our own transmissions reflected back. */
    if (memcmp(sa, d->sta_mac, 6) == 0) return false;

    switch (subtype) {
    case IEEE80211_SUBTYPE_PROBE_REQ:
        /* Probe requests are broadcast; answer if we match. */
        if (ap_probe_matches(d, frame, frame_len)) {
            ap_send_probe_resp(d, sa);
        }
        return true;

    case IEEE80211_SUBTYPE_AUTH:
        if (memcmp(frame + 4, d->sta_mac, 6) != 0) return false;  /* not to us */
        {
            uint16_t seq = get_le16(frame + IEEE80211_MGMT_HDR_LEN + 2);
            if (seq != 1) return true;   /* only Open System seq 1 */
        }
        st = ap_sta_find(d, sa);
        if (!st) st = ap_sta_alloc(d, sa);
        if (!st) {
            /* Station table full — 802.11 status 17 is
             * "association denied: AP unable to handle more STAs". */
            ap_send_auth_resp(d, sa, 17);
            return true;
        }
        st->authenticated = true;
        st->last_seen_us  = d->ops->now_us(d->be);
        VWIFI_TRACE(d, "ap: <- Auth Request from "
                       "%02x:%02x:%02x:%02x:%02x:%02x, accepting",
                    sa[0], sa[1], sa[2], sa[3], sa[4], sa[5]);
        ap_send_auth_resp(d, sa, IEEE80211_STATUS_SUCCESS);
        return true;

    case IEEE80211_SUBTYPE_ASSOC_REQ:
        if (memcmp(frame + 4, d->sta_mac, 6) != 0) return false;
        st = ap_sta_find(d, sa);
        if (!st || !st->authenticated) {
            /* 802.11 status 1 = unspecified failure. A real AP would
             * send a Deauth with reason 6/7 here; status 1 is enough to
             * make the station restart from Auth. */
            ap_send_assoc_resp(d, sa, 1, 0);
            return true;
        }
        st->associated   = true;
        st->last_seen_us = d->ops->now_us(d->be);
        VWIFI_TRACE(d, "ap: <- Assoc Request, associating aid=%u", st->aid);
        ap_send_assoc_resp(d, sa, IEEE80211_STATUS_SUCCESS, st->aid);

        /* Tell the driver a station joined so the OS can start its
         * authenticator (the 4-way handshake) for this peer. */
        {
            struct vwifi_assoc_result ev;
            memset(&ev, 0, sizeof(ev));
            memcpy(ev.bssid, sa, 6);      /* the peer, from the AP's view */
            ev.status_code = 0;
            ev.aid         = st->aid;
            vwifi_post_event(d, VWIFI_EV_ASSOC_RESULT, &ev, sizeof(ev));
        }
        return true;

    case IEEE80211_SUBTYPE_DEAUTH:
    case IEEE80211_SUBTYPE_DISASSOC:
        st = ap_sta_find(d, sa);
        if (st) {
            struct vwifi_disconnect_ev ev = { 0 };
            if (frame_len >= IEEE80211_MGMT_HDR_LEN + 2) {
                ev.reason_code = get_le16(frame + IEEE80211_MGMT_HDR_LEN);
            }
            VWIFI_TRACE(d, "ap: <- Deauth from station, reason %u",
                        ev.reason_code);
            memset(st, 0, sizeof(*st));
            vwifi_post_event(d, VWIFI_EV_DISCONNECTED, &ev, sizeof(ev));
        }
        return true;

    default:
        (void)bcast;
        return false;
    }
}

static int32_t op_start_ap(struct vwifi_dev *d, const void *in_buf, uint32_t in_len)
{
    const struct vwifi_ap_config *cfg = in_buf;

    if (in_len < sizeof(*cfg)) return -22;
    if (d->op_mode != VWIFI_MODE_SOFTAP) return -1;
    if (d->ap.running) return -16;   /* -EBUSY */

    memset(&d->ap, 0, sizeof(d->ap));
    d->ap.ssid_len = (cfg->ssid_len > 32) ? 32 : cfg->ssid_len;
    memcpy(d->ap.ssid, cfg->ssid, d->ap.ssid_len);
    d->ap.channel_freq       = cfg->channel_freq ? cfg->channel_freq
                                                 : d->channel.primary_freq;
    d->ap.beacon_interval_tu = cfg->beacon_interval_tu ? cfg->beacon_interval_tu
                                                       : 100;
    d->ap.dtim_period        = cfg->dtim_period ? cfg->dtim_period : 1;
    d->ap.next_aid           = 1;

    d->ap.ie_len = cfg->ie_len;
    if (d->ap.ie_len > VWIFI_AP_IE_MAX) d->ap.ie_len = VWIFI_AP_IE_MAX;
    if (d->ap.ie_len) {
        if (in_len < sizeof(*cfg) + d->ap.ie_len) return -22;
        memcpy(d->ap.ies, (const uint8_t *)in_buf + sizeof(*cfg), d->ap.ie_len);
    }

    /* The AP owns the radio channel while running. */
    d->channel.primary_freq = d->ap.channel_freq;
    d->ap.running = true;

    VWIFI_TRACE(d, "ap: started ssid='%s' freq=%u bi=%u TU ies=%u",
                d->ap.ssid, d->ap.channel_freq,
                d->ap.beacon_interval_tu, d->ap.ie_len);

    /* First beacon immediately, then on the interval. */
    ap_beacon_tick(d, 0);
    timers_rearm(d);
    return 0;
}

static int32_t op_stop_ap(struct vwifi_dev *d)
{
    if (!d->ap.running) return 0;

    /* Deauth every associated station so they don't linger waiting on a
     * BSS that has gone away. */
    for (unsigned i = 0; i < VWIFI_AP_MAX_STA; i++) {
        if (!d->ap.sta[i].valid) continue;
        {
            uint8_t frame[IEEE80211_MGMT_HDR_LEN + 2];
            uint16_t len = mgmt_hdr(d, frame, IEEE80211_SUBTYPE_DEAUTH,
                                    d->ap.sta[i].mac, d->sta_mac);
            put_le16(frame + len, 3);   /* STA is leaving */
            len += 2;
            medium_send_frame(d, frame, len, 0, d->ap.channel_freq,
                              d->ops->now_us(d->be), false);
        }
    }

    VWIFI_TRACE(d, "ap: stopped");
    memset(&d->ap, 0, sizeof(d->ap));
    timer_clear(d, &d->timers.beacon_us);
    return 0;
}

/* ============================================================
 * STA-mode data path: 802.3 <-> 802.11 conversion
 *
 * An 802.3 frame is:
 *   dst(6) src(6) ethertype(2) payload...
 *
 * An 802.11 data frame carrying the same payload is:
 *   hdr(24) LLC/SNAP(8) payload...
 * where LLC/SNAP is AA AA 03 00 00 00 followed by the ethertype.
 *
 * Address mapping for an infrastructure STA:
 *   uplink   (ToDS=1, FromDS=0): addr1=BSSID, addr2=SA(us), addr3=DA
 *   downlink (ToDS=0, FromDS=1): addr1=DA(us), addr2=BSSID, addr3=SA
 *
 * Doing this in the device rather than the Windows driver keeps the
 * kernel-mode code simple and — more usefully — makes the conversion
 * testable without a Windows guest.
 * ============================================================ */

#define IEEE80211_DATA_HDR_LEN  24
#define LLC_SNAP_LEN             8
#define ETH_HDR_LEN             14

static const uint8_t llc_snap_hdr[6] = { 0xAA, 0xAA, 0x03, 0x00, 0x00, 0x00 };


/* Convert an 802.3 frame from the driver into an 802.11 data frame.
 * Returns the 802.11 frame length, or 0 if the input is malformed. */
static uint16_t sta_tx_8023_to_80211(struct vwifi_dev *d,
                                     const uint8_t *eth, uint16_t eth_len,
                                     uint8_t *out, uint16_t out_cap)
{
    uint16_t payload_len;
    uint16_t len = 0;

    if (eth_len < ETH_HDR_LEN) return 0;
    payload_len = eth_len - ETH_HDR_LEN;
    if (IEEE80211_DATA_HDR_LEN + LLC_SNAP_LEN + payload_len > out_cap) return 0;

    memset(out, 0, IEEE80211_DATA_HDR_LEN);
    out[0] = 0x08;                       /* type=2 (data), subtype=0 */
    out[1] = IEEE80211_FCTL_TODS;        /* uplink to the AP */
    memcpy(out + 4,  d->conn.bssid, 6);  /* addr1 = BSSID (RA) */
    memcpy(out + 10, d->sta_mac, 6);     /* addr2 = SA (us) */
    memcpy(out + 16, eth, 6);            /* addr3 = DA (from 802.3 dst) */
    put_le16(out + 22, (uint16_t)(d->seq_num++ << 4));
    len = IEEE80211_DATA_HDR_LEN;

    /* LLC/SNAP + ethertype copied straight from the 802.3 header. */
    memcpy(out + len, llc_snap_hdr, sizeof(llc_snap_hdr));
    len += (uint16_t)sizeof(llc_snap_hdr);
    out[len++] = eth[12];
    out[len++] = eth[13];

    memcpy(out + len, eth + ETH_HDR_LEN, payload_len);
    len += payload_len;
    return len;
}

/* Convert a received 802.11 data frame into an 802.3 frame for the
 * driver. Returns the 802.3 length, or 0 if the frame isn't a
 * well-formed data frame for our BSS. */
static uint16_t sta_rx_80211_to_8023(struct vwifi_dev *d,
                                     const uint8_t *frame, uint16_t frame_len,
                                     uint8_t *out, uint16_t out_cap)
{
    const uint8_t *da, *sa, *body;
    uint16_t payload_len, hdr_len = IEEE80211_DATA_HDR_LEN;
    uint8_t  subtype = (frame[0] >> 4) & 0xF;
    bool     tods    = (frame[1] & IEEE80211_FCTL_TODS)   != 0;
    bool     fromds  = (frame[1] & IEEE80211_FCTL_FROMDS) != 0;

    /* QoS data frames carry an extra 2-byte QoS control field. */
    if (subtype & 0x08) hdr_len += 2;

    if (frame_len < hdr_len + LLC_SNAP_LEN + 2) return 0;

    /* We only handle downlink frames from our AP. */
    if (!fromds || tods) return 0;
    if (memcmp(frame + 10, d->conn.bssid, 6) != 0) return 0;   /* addr2=BSSID */

    da = frame + 4;    /* addr1 */
    sa = frame + 16;   /* addr3 */

    body = frame + hdr_len;
    if (memcmp(body, llc_snap_hdr, sizeof(llc_snap_hdr)) != 0) {
        /* Not LLC/SNAP encapsulated — can't express as 802.3. */
        return 0;
    }

    payload_len = frame_len - hdr_len - LLC_SNAP_LEN;
    if (ETH_HDR_LEN + payload_len > out_cap) return 0;

    memcpy(out,     da, 6);
    memcpy(out + 6, sa, 6);
    out[12] = body[6];    /* ethertype high */
    out[13] = body[7];    /* ethertype low  */
    memcpy(out + ETH_HDR_LEN, body + LLC_SNAP_LEN, payload_len);

    return (uint16_t)(ETH_HDR_LEN + payload_len);
}

/* Is this a data frame belonging to our current BSS? */
static bool sta_is_our_data_frame(const struct vwifi_dev *d,
                                  const uint8_t *frame, uint16_t frame_len)
{
    if (frame_len < IEEE80211_DATA_HDR_LEN) return false;
    if (((frame[0] >> 2) & 0x3) != 2) return false;   /* not data */
    if (d->conn.state != VWIFI_CONN_ASSOCIATED) return false;
    /* Downlink from our AP, addressed to us or to a group address. */
    if (!(frame[1] & IEEE80211_FCTL_FROMDS)) return false;
    if (memcmp(frame + 10, d->conn.bssid, 6) != 0) return false;
    if (memcmp(frame + 4, d->sta_mac, 6) != 0 && !(frame[4] & 0x01)) {
        return false;   /* not unicast to us and not multicast/broadcast */
    }
    return true;
}

/* ============================================================
 * Cipher keys (Phase 4)
 * ============================================================ */

#define ETHERTYPE_EAPOL  0x888E

/* The 4-way handshake runs over EAPOL frames carried as ordinary data
 * frames. Those MUST go out unencrypted — the keys don't exist yet
 * when the handshake starts, and the handshake's own frames stay in
 * the clear throughout. Getting this wrong deadlocks WPA2: we'd
 * encrypt with a key the AP hasn't derived, it drops the frame, and
 * the handshake never completes. */
static bool eth_is_eapol(const uint8_t *eth, uint16_t eth_len)
{
    if (eth_len < ETH_HDR_LEN) return false;
    return (((uint16_t)eth[12] << 8) | eth[13]) == ETHERTYPE_EAPOL;
}

/* The same question asked of a frame that is already 802.11.
 *
 * A driver that hands over MPDUs (see VWIFI_TX_F_80211) still needs its
 * EAPOL frames left in the clear, and the EtherType is no longer at
 * offset 12: it sits after the 802.11 header and the LLC/SNAP header.
 * Reading offset 12 of an MPDU lands in the middle of addr2 and would
 * answer "not EAPOL" for the handshake frames -- which encrypts them
 * with a key the AP has not derived, and deadlocks WPA2 exactly the way
 * the note above warns about. */
static bool frame80211_is_eapol(const uint8_t *frame, uint16_t frame_len)
{
    uint16_t hdr_len = IEEE80211_DATA_HDR_LEN;

    if (frame_len < IEEE80211_DATA_HDR_LEN) return false;
    if (((frame[0] >> 2) & 0x3) != 2) return false;      /* not data */
    if ((frame[0] >> 4) & 0x08) hdr_len += 2;            /* QoS control */

    if (frame_len < hdr_len + LLC_SNAP_LEN) return false;
    if (memcmp(frame + hdr_len, llc_snap_hdr, sizeof(llc_snap_hdr)) != 0) {
        return false;
    }
    return (((uint16_t)frame[hdr_len + 6] << 8) |
             frame[hdr_len + 7]) == ETHERTYPE_EAPOL;
}

static struct vwifi_key_slot *key_slot_for_tx(struct vwifi_dev *d)
{
    /* A STA always transmits under the PTK; only an AP uses the GTK
     * for downlink group traffic. */
    return d->keys.pairwise.valid ? &d->keys.pairwise : NULL;
}

static struct vwifi_key_slot *key_slot_for_rx(struct vwifi_dev *d,
                                              const uint8_t *frame,
                                              uint8_t key_id)
{
    bool group = (frame[4] & 0x01) != 0;   /* addr1 is a group address */

    if (group) {
        if (key_id < 4 && d->keys.group[key_id].valid) {
            return &d->keys.group[key_id];
        }
        return NULL;
    }
    return d->keys.pairwise.valid ? &d->keys.pairwise : NULL;
}

/* Encrypt under a slot's own cipher and next PN, advancing it. */
static int slot_encrypt(struct vwifi_key_slot *ks, uint8_t *frame,
                        size_t len, size_t cap)
{
    int n = ks->cipher == VWIFI_CIPHER_GCMP256
        ? vwifi_gcmp_encrypt(&ks->gcm, frame, len, ks->tx_pn, ks->key_idx, cap)
        : vwifi_ccmp_encrypt(&ks->aes, frame, len, ks->tx_pn, ks->key_idx, cap);

    if (n >= 0) vwifi_pn_increment(ks->tx_pn);
    return n;
}

static int slot_decrypt(const struct vwifi_key_slot *ks, uint8_t *frame,
                        size_t len)
{
    return ks->cipher == VWIFI_CIPHER_GCMP256
        ? vwifi_gcmp_decrypt(&ks->gcm, frame, len, NULL, NULL)
        : vwifi_ccmp_decrypt(&ks->aes, frame, len, NULL, NULL);
}

static int32_t op_set_key(struct vwifi_dev *d, const void *in_buf, uint32_t in_len)
{
    const struct vwifi_key *k = in_buf;
    struct vwifi_key_slot *slot;
    struct vwifi_key_id ev;
    bool wide, bip;

    if (in_len < sizeof(*k)) return -22;
    bip  = k->cipher == VWIFI_CIPHER_BIP_CMAC128 ||
           k->cipher == VWIFI_CIPHER_BIP_GMAC256;
    wide = k->cipher == VWIFI_CIPHER_GCMP256 ||
           k->cipher == VWIFI_CIPHER_BIP_GMAC256;
    if (!bip && !wide && k->cipher != VWIFI_CIPHER_CCMP128) {
        VWIFI_ERR(d, "unsupported cipher %u", k->cipher);
        return -95;   /* -EOPNOTSUPP */
    }
    if (k->key_len != (wide ? VWIFI_GCMP_KEY_LEN : VWIFI_CCMP_KEY_LEN)) {
        VWIFI_ERR(d, "bad key length %u for cipher %u", k->key_len,
                  k->cipher);
        return -22;
    }

    if (bip) {
        if (k->id.pairwise || k->id.key_idx < 4 || k->id.key_idx > 5) {
            return -22;
        }
        slot = &d->keys.igtk[k->id.key_idx - 4];
    } else if (k->id.pairwise) {
        slot = &d->keys.pairwise;
    } else {
        if (k->id.key_idx >= 4) return -22;
        slot = &d->keys.group[k->id.key_idx];
    }

    memset(slot, 0, sizeof(*slot));
    if (wide) {
        vwifi_gcm256_init(k->key, &slot->gcm);
    } else {
        vwifi_aes128_key_expand(k->key, &slot->aes);
    }
    slot->cipher      = k->cipher;
    slot->key_idx     = k->id.key_idx;
    slot->valid       = true;
    slot->rx_pn_valid = false;
    /* TX PN starts at 1; PN 0 is never transmitted. */
    memset(slot->tx_pn, 0, VWIFI_PN_LEN);
    slot->tx_pn[VWIFI_PN_LEN - 1] = 1;

    VWIFI_TRACE(d, "key installed: %s idx=%u cipher=%u",
                k->id.pairwise ? "pairwise" : "group",
                k->id.key_idx, k->cipher);

    ev = k->id;
    vwifi_post_event(d, VWIFI_EV_KEY_INSTALLED, &ev, sizeof(ev));
    return 0;
}

static int32_t op_del_key(struct vwifi_dev *d, const void *in_buf, uint32_t in_len)
{
    const struct vwifi_key_id *id = in_buf;

    if (in_len < sizeof(*id)) return -22;

    if (id->pairwise) {
        memset(&d->keys.pairwise, 0, sizeof(d->keys.pairwise));
    } else if (id->key_idx == 4 || id->key_idx == 5) {
        memset(&d->keys.igtk[id->key_idx - 4], 0, sizeof(d->keys.igtk[0]));
    } else {
        if (id->key_idx >= 4) return -22;
        memset(&d->keys.group[id->key_idx], 0, sizeof(d->keys.group[0]));
    }
    VWIFI_TRACE(d, "key deleted: %s idx=%u",
                id->pairwise ? "pairwise" : "group", id->key_idx);
    return 0;
}

static bool post_rsp(struct vwifi_dev *d,
                     const struct vwifi_ctrl_rsp_desc *rsp,
                     const void *payload, uint32_t payload_len)
{
    struct vwifi_ctrl_rsp_desc out;
    uint64_t desc_gpa;
    uint32_t idx;

    if (!d->ctrl_rsp.enabled) return false;

    idx = d->ctrl_rsp.next_idx;
    desc_gpa = ring_desc_gpa(&d->ctrl_rsp, idx);

    if (d->ops->dma_read(d->be, desc_gpa, &out, sizeof(out)) != 0) return false;
    if (!(out.flags & VWIFI_DESC_F_OWN)) {
        VWIFI_ERR(d, "no free ctrl-rsp slot at idx %u (opcode 0x%04x)",
                  idx, rsp->opcode);
        d->drops++;
        d->regs[VWIFI_REG_DIAG_DROPS / 4] = d->drops;
        return false;
    }

    if (payload && payload_len) {
        if (payload_len > out.payload_len) payload_len = out.payload_len;
        d->ops->dma_write(d->be, out.payload_addr, payload, payload_len);
    }

    out.opcode      = rsp->opcode;
    out.flags       = rsp->flags & ~VWIFI_DESC_F_OWN;
    out.req_id      = rsp->req_id;
    out.status      = rsp->status;
    out.payload_len = payload_len;

    d->ops->dma_write(d->be, desc_gpa, &out, sizeof(out));

    d->ctrl_rsp.next_idx = (idx + 1) & d->ctrl_rsp.mask;
    d->regs[VWIFI_REG_CTRL_RSP_RING_TAIL / 4] = d->ctrl_rsp.next_idx;

    vwifi_raise_irq(d, VWIFI_VEC_CTRL_RSP);
    return true;
}

/* Public helper for the phase-2+ event stream. */
bool vwifi_post_event(struct vwifi_dev *d, uint16_t event_code,
                      const void *payload, uint32_t payload_len)
{
    struct vwifi_ctrl_rsp_desc rsp = {
        .opcode      = event_code,
        .flags       = VWIFI_RSP_F_EVENT,
        .req_id      = 0,
        .status      = 0,
        .payload_len = payload_len,
    };
    return post_rsp(d, &rsp, payload, payload_len);
}

static int32_t op_get_caps(struct vwifi_dev *d, void *out_buf, uint32_t *out_len)
{
    struct vwifi_caps *c = out_buf;
    if (*out_len < sizeof(*c)) return -1;

    memset(c, 0, sizeof(*c));
    c->abi_version = VWIFI_ABI_VERSION;
    c->caps = VWIFI_CAP_MONITOR | VWIFI_CAP_INJECT | VWIFI_CAP_STA |
              VWIFI_CAP_WPA2 | VWIFI_CAP_SOFTAP | VWIFI_CAP_SAE_MFP |
              VWIFI_CAP_WPA3;
    memcpy(c->default_mac, d->sta_mac, 6);
    c->supported_channels_24 = 0x3FFE;       /* channels 1..13 */
    /* 25 UNII channels, indexed as in op_scan's table. */
    c->supported_channels_5  = 0x1FFFFFFULL;
    c->max_scan_ssids        = 4;
    c->max_bss_entries       = 64;

    *out_len = sizeof(*c);
    return 0;
}

static int32_t op_set_op_mode(struct vwifi_dev *d,
                              const void *in_buf, uint32_t in_len)
{
    const struct vwifi_op_mode *m = in_buf;
    if (in_len < sizeof(*m)) return -1;
    if (m->mode > VWIFI_MODE_SOFTAP) return -1;
    VWIFI_TRACE(d, "op_mode %u -> %u", d->op_mode, m->mode);
    d->op_mode = m->mode;
    if (d->op_mode == VWIFI_MODE_MONITOR) medium_announce_channel(d);
    return 0;
}

static int32_t op_set_channel(struct vwifi_dev *d,
                              const void *in_buf, uint32_t in_len)
{
    const struct vwifi_channel *c = in_buf;
    if (in_len < sizeof(*c)) return -1;
    d->channel = *c;
    VWIFI_TRACE(d, "channel -> %u MHz (flags 0x%04x)",
                c->primary_freq, c->flags);
    if (d->op_mode == VWIFI_MODE_MONITOR) medium_announce_channel(d);
    return 0;
}

static int32_t op_set_raw_filter(struct vwifi_dev *d,
                                 const void *in_buf, uint32_t in_len)
{
    const struct vwifi_raw_filter *f = in_buf;
    if (in_len < sizeof(*f)) return -1;
    d->raw_filter = f->mask;
    VWIFI_TRACE(d, "raw_filter -> 0x%08x", f->mask);
    return 0;
}

static int32_t op_set_sta_mac(struct vwifi_dev *d,
                              const void *in_buf, uint32_t in_len)
{
    if (in_len < 6) return -1;
    memcpy(d->sta_mac, in_buf, 6);
    VWIFI_TRACE(d, "sta_mac -> %02x:%02x:%02x:%02x:%02x:%02x",
                d->sta_mac[0], d->sta_mac[1], d->sta_mac[2],
                d->sta_mac[3], d->sta_mac[4], d->sta_mac[5]);
    return 0;
}

static void handle_ctrl_req(struct vwifi_dev *d,
                            const struct vwifi_ctrl_req_desc *req)
{
    uint8_t  in_buf[2048];
    uint8_t  out_buf[2048];
    uint32_t in_len  = req->payload_len;
    uint32_t out_len = sizeof(out_buf);
    struct vwifi_ctrl_rsp_desc rsp = {
        .opcode = req->opcode,
        .req_id = req->req_id,
        .flags  = 0,
        .status = 0,
    };
    int32_t status = 0;
    const void *out_payload = NULL;
    uint32_t    out_payload_len = 0;

    if (in_len > sizeof(in_buf)) { status = -1; goto respond; }
    if (in_len && req->payload_addr) {
        if (d->ops->dma_read(d->be, req->payload_addr, in_buf, in_len) != 0) {
            status = -5;   /* -EIO */
            goto respond;
        }
    }

    switch (req->opcode) {
    case VWIFI_OP_NOP:            status = 0; break;
    case VWIFI_OP_GET_CAPS:
        status = op_get_caps(d, out_buf, &out_len);
        if (status == 0) { out_payload = out_buf; out_payload_len = out_len; }
        break;
    case VWIFI_OP_SET_STA_MAC:    status = op_set_sta_mac(d, in_buf, in_len); break;
    case VWIFI_OP_SET_OP_MODE:    status = op_set_op_mode(d, in_buf, in_len); break;
    case VWIFI_OP_SET_CHANNEL:    status = op_set_channel(d, in_buf, in_len); break;
    case VWIFI_OP_SET_RAW_FILTER: status = op_set_raw_filter(d, in_buf, in_len); break;
    case VWIFI_OP_SCAN:           status = op_scan(d, in_buf, in_len); break;
    case VWIFI_OP_SCAN_ABORT:     status = op_scan_abort(d); break;
    case VWIFI_OP_CONNECT:        status = op_connect(d, in_buf, in_len); break;
    case VWIFI_OP_DISCONNECT:     status = op_disconnect(d, in_buf, in_len); break;
    case VWIFI_OP_SAE_AUTH:       status = op_sae_auth(d, in_buf, in_len); break;
    case VWIFI_OP_SET_KEY:        status = op_set_key(d, in_buf, in_len); break;
    case VWIFI_OP_DEL_KEY:        status = op_del_key(d, in_buf, in_len); break;
    case VWIFI_OP_START_AP:       status = op_start_ap(d, in_buf, in_len); break;
    case VWIFI_OP_STOP_AP:        status = op_stop_ap(d); break;
    default:
        VWIFI_ERR(d, "unknown opcode 0x%04x", req->opcode);
        status = -22;   /* -EINVAL */
        break;
    }

respond:
    rsp.status = status;
    post_rsp(d, &rsp, out_payload, out_payload_len);
}

static void process_ctrl_req_ring(struct vwifi_dev *d)
{
    while (d->ctrl_req.enabled) {
        uint64_t desc_gpa = ring_desc_gpa(&d->ctrl_req, d->ctrl_req.next_idx);
        struct vwifi_ctrl_req_desc req;

        if (d->ops->dma_read(d->be, desc_gpa, &req, sizeof(req)) != 0) break;
        if (!(req.flags & VWIFI_DESC_F_OWN)) break;

        handle_ctrl_req(d, &req);

        req.flags &= ~VWIFI_DESC_F_OWN;
        d->ops->dma_write(d->be, desc_gpa, &req, sizeof(req));

        d->ctrl_req.next_idx = (d->ctrl_req.next_idx + 1) & d->ctrl_req.mask;
    }
}

/* ============================================================
 * TX ring drain — send guest 802.11 frames to the medium.
 * The caller (backend) should supply a virtual-clock timestamp
 * as we can't call qemu_clock_get_us from portable code.
 * ============================================================ */

static void process_tx_ring(struct vwifi_dev *d)
{
    uint8_t frame[VWIFI_MAX_FRAME_SIZE];

    while (d->tx.enabled) {
        uint64_t desc_gpa = ring_desc_gpa(&d->tx, d->tx.next_idx);
        struct vwifi_tx_desc desc;

        if (d->ops->dma_read(d->be, desc_gpa, &desc, sizeof(desc)) != 0) break;
        if (!(desc.flags & VWIFI_DESC_F_OWN)) break;

        if (desc.frame_len > sizeof(frame)) {
            VWIFI_ERR(d, "tx frame too large: %u", desc.frame_len);
            d->drops++;
        } else if (desc.frame_len > 0 && desc.frame_addr) {
            if (d->ops->dma_read(d->be, desc.frame_addr,
                                 frame, desc.frame_len) == 0) {
                if (!(d->status & VWIFI_STATUS_LINK_UP)) {
                    VWIFI_TRACE(d, "tx dropped: medium link down");
                    d->drops++;
                } else {
                    bool inject = (desc.flags & VWIFI_TX_F_INJECT) != 0;

                    if (!inject && d->op_mode == VWIFI_MODE_STA) {
                        /* STA mode. VWIFI_TX_F_80211 says the driver
                         * already built the MPDU; without it the frame
                         * is 802.3 and the header is built here. */
                        uint8_t frame80211[VWIFI_MAX_FRAME_SIZE];
                        uint16_t len;

                        bool pre80211 =
                            (desc.flags & VWIFI_TX_F_80211) != 0;

                        if (d->conn.state != VWIFI_CONN_ASSOCIATED) {
                            VWIFI_TRACE(d, "tx dropped: not associated");
                            d->drops++;
                        } else {
                            if (pre80211) {
                                /* Already an MPDU -- the driver built
                                 * the header. Encapsulating again would
                                 * make a frame whose destination MAC is
                                 * the first six bytes of the original
                                 * 802.11 header, which the AP silently
                                 * drops. */
                                if (desc.frame_len > sizeof(frame80211) ||
                                    desc.frame_len < IEEE80211_DATA_HDR_LEN) {
                                    len = 0;
                                } else {
                                    memcpy(frame80211, frame, desc.frame_len);
                                    len = desc.frame_len;
                                }
                            } else {
                                len = sta_tx_8023_to_80211(d, frame,
                                                           desc.frame_len,
                                                           frame80211,
                                                           sizeof(frame80211));
                            }
                            if (len == 0) {
                                VWIFI_TRACE(d, "tx dropped: bad %s frame",
                                            pre80211 ? "802.11" : "802.3");
                                d->drops++;
                            } else {
                                /* Dozing through a scan: every frame we
                                 * send has to say so. mac80211 takes a
                                 * data frame with PM clear as "awake",
                                 * releases its buffer and sends the
                                 * rest into a channel we have left --
                                 * which is what happened to a ping
                                 * running through the first version of
                                 * sta_send_null_pm. (Outside CCMP's AAD,
                                 * which masks the bit.) */
                                if (d->scan.ps_hold)
                                    frame80211[1] |= 0x10;

                                /* Encrypt unless this is EAPOL (the
                                 * handshake must run in the clear) or
                                 * no key is installed yet. */
                                struct vwifi_key_slot *ks = key_slot_for_tx(d);
                                bool eapol =
                                    pre80211
                                        ? frame80211_is_eapol(frame,
                                                              desc.frame_len)
                                        : eth_is_eapol(frame, desc.frame_len);

                                if (ks && !eapol) {
                                    int elen = slot_encrypt(
                                        ks, frame80211, len,
                                        sizeof(frame80211));
                                    if (elen < 0) {
                                        VWIFI_TRACE(d, "tx dropped: encrypt failed");
                                        d->drops++;
                                        goto tx_done;
                                    }
                                    len = (uint16_t)elen;
                                } else if (eapol) {
                                    VWIFI_TRACE(d, "tx: EAPOL frame, sending unencrypted");
                                }

                                /* On the AP's channel even mid-scan: the
                                 * radio is "away" only for receiving
                                 * (the AP holds that for us, see
                                 * sta_send_null_pm); a real stack would
                                 * defer this frame until it is back, and
                                 * sending it home now is the same thing
                                 * a few ms early -- where stamping the
                                 * scan's channel lost it outright. */
                                medium_send_frame(d, frame80211, len,
                                                  desc.rate_code,
                                                  desc.channel_freq ?
                                                      desc.channel_freq :
                                                      d->conn.channel_freq,
                                                  d->ops->now_us(d->be), false);
                            }
                        }
                    tx_done: ;
                    } else {
                        /* Monitor mode or explicit injection: raw. */
                        medium_send_frame(d, frame, desc.frame_len,
                                          desc.rate_code, desc.channel_freq,
                                          d->ops->now_us(d->be), inject);
                    }
                }
            } else {
                d->drops++;
            }
        }

        desc.flags &= ~VWIFI_DESC_F_OWN;
        d->ops->dma_write(d->be, desc_gpa, &desc, sizeof(desc));

        d->tx.next_idx = (d->tx.next_idx + 1) & d->tx.mask;
    }

    d->regs[VWIFI_REG_DIAG_FRAMES_TX / 4] = d->frames_tx;
    d->regs[VWIFI_REG_DIAG_DROPS / 4] = d->drops;
}

/* ============================================================
 * Ring enable/disable
 * ============================================================ */

static void enable_rings(struct vwifi_dev *d)
{
    struct {
        struct vwifi_ring *r;
        uint32_t base_lo_reg, base_hi_reg, size_reg;
    } rings[] = {
        { &d->ctrl_req, VWIFI_REG_CTRL_REQ_RING_BASE_LO,
                        VWIFI_REG_CTRL_REQ_RING_BASE_HI,
                        VWIFI_REG_CTRL_REQ_RING_SIZE },
        { &d->ctrl_rsp, VWIFI_REG_CTRL_RSP_RING_BASE_LO,
                        VWIFI_REG_CTRL_RSP_RING_BASE_HI,
                        VWIFI_REG_CTRL_RSP_RING_SIZE },
        { &d->tx,       VWIFI_REG_TX_RING_BASE_LO,
                        VWIFI_REG_TX_RING_BASE_HI,
                        VWIFI_REG_TX_RING_SIZE },
        { &d->rx,       VWIFI_REG_RX_RING_BASE_LO,
                        VWIFI_REG_RX_RING_BASE_HI,
                        VWIFI_REG_RX_RING_SIZE },
    };

    for (unsigned i = 0; i < sizeof(rings)/sizeof(rings[0]); i++) {
        struct vwifi_ring *r = rings[i].r;
        uint64_t lo = d->regs[rings[i].base_lo_reg / 4];
        uint64_t hi = d->regs[rings[i].base_hi_reg / 4];
        uint32_t sz = d->regs[rings[i].size_reg  / 4];

        r->base_gpa = (hi << 32) | lo;
        r->size     = sz;
        r->enabled  = false;

        if (!r->base_gpa || !is_pow2(sz)) {
            VWIFI_ERR(d, "ring %s invalid (base=0x%lx size=%u)",
                      r->name, (unsigned long)r->base_gpa, sz);
            continue;
        }
        r->mask = sz - 1;
        r->next_idx = 0;
        r->enabled = true;
        VWIFI_TRACE(d, "ring %s enabled: base=0x%lx size=%u",
                    r->name, (unsigned long)r->base_gpa, sz);
    }

    d->status |= VWIFI_STATUS_READY;
    d->regs[VWIFI_REG_STATUS / 4] = d->status;
}

static void disable_rings(struct vwifi_dev *d)
{
    d->ctrl_req.enabled = false;
    d->ctrl_rsp.enabled = false;
    d->tx.enabled       = false;
    d->rx.enabled       = false;
    d->status &= ~VWIFI_STATUS_READY;
    d->regs[VWIFI_REG_STATUS / 4] = d->status;
}

void vwifi_device_reset(struct vwifi_dev *d, bool link_up)
{
    disable_rings(d);

    /* Cancel any in-flight scan and drop its timer. */
    if (d->ops && d->ops->timer_del) {
        d->ops->timer_del(d->be);
    }
    memset(&d->scan, 0, sizeof(d->scan));
    memset(d->bss, 0, sizeof(d->bss));
    memset(&d->conn, 0, sizeof(d->conn));
    memset(&d->keys, 0, sizeof(d->keys));
    memset(&d->ap, 0, sizeof(d->ap));
    memset(&d->timers, 0, sizeof(d->timers));
    d->seq_num = 0;

    d->ctrl       = 0;
    d->irq_mask   = 0;
    d->irq_status = 0;
    d->op_mode    = VWIFI_MODE_IDLE;
    d->raw_filter = 0;
    d->rxbuf_len  = 0;
    memset(&d->channel, 0, sizeof(d->channel));

    memset(d->regs, 0, sizeof(d->regs));
    d->regs[VWIFI_REG_SIGNATURE / 4]   = VWIFI_SIGNATURE;
    d->regs[VWIFI_REG_ABI_VERSION / 4] = VWIFI_ABI_VERSION;
    d->regs[VWIFI_REG_CAPS / 4]        = VWIFI_CAP_MONITOR | VWIFI_CAP_INJECT |
                                         VWIFI_CAP_STA | VWIFI_CAP_WPA2 |
                                         VWIFI_CAP_SAE_MFP | VWIFI_CAP_WPA3;
    d->regs[VWIFI_REG_NUM_VECTORS / 4] = VWIFI_NUM_VECTORS;
    d->status = link_up ? VWIFI_STATUS_LINK_UP : 0;
    d->regs[VWIFI_REG_STATUS / 4] = d->status;
}

/* ============================================================
 * Public entry points from the backend
 * ============================================================ */

void vwifi_dev_init(struct vwifi_dev *d,
                    const struct vwifi_backend_ops *ops, void *be,
                    const char *node_id, bool verbose,
                    const uint8_t default_mac[6])
{
    memset(d, 0, sizeof(*d));
    d->ops     = ops;
    d->be      = be;
    d->node_id = node_id;
    d->verbose = verbose;
    d->hello_flags = 0;
    memcpy(d->sta_mac, default_mac, 6);

    ring_reset(&d->ctrl_req, "ctrl-req", sizeof(struct vwifi_ctrl_req_desc));
    ring_reset(&d->ctrl_rsp, "ctrl-rsp", sizeof(struct vwifi_ctrl_rsp_desc));
    ring_reset(&d->tx,       "tx",       sizeof(struct vwifi_tx_desc));
    ring_reset(&d->rx,       "rx",       sizeof(struct vwifi_rx_desc));

    vwifi_device_reset(d, false);
}

void vwifi_set_hello_flags(struct vwifi_dev *d, uint8_t flags)
{
    d->hello_flags = flags;
}

size_t vwifi_dev_sizeof(void) { return sizeof(struct vwifi_dev); }

uint64_t vwifi_reg_read(struct vwifi_dev *d, uint32_t addr, unsigned size)
{
    if (addr + size > VWIFI_MMIO_SIZE) return 0;
    uint32_t val = d->regs[addr / 4];
    if (size == 4) return val;
    if (size == 2) return (val >> ((addr & 2) * 8)) & 0xFFFF;
    if (size == 1) return (val >> ((addr & 3) * 8)) & 0xFF;
    return 0;
}

void vwifi_reg_write(struct vwifi_dev *d, uint32_t addr, uint64_t data,
                     unsigned size)
{
    if (addr + size > VWIFI_MMIO_SIZE) return;

    if (size != 4) {
        uint32_t cur   = d->regs[addr / 4];
        uint32_t shift = (addr & 3) * 8;
        uint32_t mask  = (size == 1) ? 0xFFu : (size == 2 ? 0xFFFFu : ~0u);
        cur &= ~(mask << shift);
        cur |= (data & mask) << shift;
        d->regs[addr / 4] = cur;
        return;
    }

    uint32_t val = (uint32_t)data;
    uint32_t reg = addr & ~3u;

    switch (reg) {
    case VWIFI_REG_SIGNATURE:
    case VWIFI_REG_ABI_VERSION:
    case VWIFI_REG_CAPS:
    case VWIFI_REG_NUM_VECTORS:
    case VWIFI_REG_STATUS:
    case VWIFI_REG_IRQ_STATUS:
    case VWIFI_REG_CTRL_RSP_RING_TAIL:
    case VWIFI_REG_RX_RING_TAIL:
    case VWIFI_REG_DIAG_FRAMES_TX:
    case VWIFI_REG_DIAG_FRAMES_RX:
    case VWIFI_REG_DIAG_DROPS:
        VWIFI_TRACE(d, "write to RO reg 0x%03x ignored", reg);
        return;

    case VWIFI_REG_RESET:
        if (val) vwifi_device_reset(d, d->status & VWIFI_STATUS_LINK_UP);
        return;

    case VWIFI_REG_CTRL: {
        uint32_t old = d->ctrl;
        d->ctrl = val;
        d->regs[reg / 4] = val;
        if (val & VWIFI_CTRL_RESET) {
            vwifi_device_reset(d, d->status & VWIFI_STATUS_LINK_UP);
            return;
        }
        if ((val & VWIFI_CTRL_ENABLE) && !(old & VWIFI_CTRL_ENABLE)) {
            enable_rings(d);
        } else if (!(val & VWIFI_CTRL_ENABLE) && (old & VWIFI_CTRL_ENABLE)) {
            disable_rings(d);
        }
        return;
    }

    case VWIFI_REG_IRQ_MASK:
        d->irq_mask = val;
        d->regs[reg / 4] = val;
        return;

    case VWIFI_REG_CTRL_REQ_RING_BASE_LO:
    case VWIFI_REG_CTRL_REQ_RING_BASE_HI:
    case VWIFI_REG_CTRL_REQ_RING_SIZE:
    case VWIFI_REG_CTRL_RSP_RING_BASE_LO:
    case VWIFI_REG_CTRL_RSP_RING_BASE_HI:
    case VWIFI_REG_CTRL_RSP_RING_SIZE:
    case VWIFI_REG_TX_RING_BASE_LO:
    case VWIFI_REG_TX_RING_BASE_HI:
    case VWIFI_REG_TX_RING_SIZE:
    case VWIFI_REG_RX_RING_BASE_LO:
    case VWIFI_REG_RX_RING_BASE_HI:
    case VWIFI_REG_RX_RING_SIZE:
        d->regs[reg / 4] = val;
        return;

    case VWIFI_REG_CTRL_REQ_RING_DOORBELL:
        d->regs[reg / 4] = val;
        process_ctrl_req_ring(d);
        return;

    case VWIFI_REG_TX_RING_DOORBELL:
        d->regs[reg / 4] = val;
        process_tx_ring(d);
        return;

    case VWIFI_REG_CTRL_RSP_RING_HEAD:
        d->regs[reg / 4] = val;
        if (val == d->ctrl_rsp.next_idx) {
            d->irq_status &= ~(1u << VWIFI_VEC_CTRL_RSP);
            d->regs[VWIFI_REG_IRQ_STATUS / 4] = d->irq_status;
        }
        return;

    case VWIFI_REG_RX_RING_HEAD:
        d->regs[reg / 4] = val;
        if (val == d->rx.next_idx) {
            d->irq_status &= ~(1u << VWIFI_VEC_RX);
            d->regs[VWIFI_REG_IRQ_STATUS / 4] = d->irq_status;
        }
        return;

    default:
        VWIFI_ERR(d, "UNHANDLED write reg=0x%03x val=0x%08x", reg, val);
        d->regs[reg / 4] = val;
        return;
    }
}
