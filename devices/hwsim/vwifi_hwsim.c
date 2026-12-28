/*
 * vwifi-hwsim - joins a guest's mac80211_hwsim radio to a vwifi medium
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The guest (an Android Cuttlefish phone on crosvm) runs Linux's stock
 * mac80211_hwsim driver over virtio device 29. Its VMM connects to this
 * program as the vhost-user backend of that device, where Cuttlefish would
 * otherwise run wmediumd. Two queues, each buffer one generic-netlink
 * message: queue 0 guest -> host, queue 1 host -> guest.
 *
 *   guest HWSIM_CMD_FRAME  -> 802.11 frame to the hub, and a
 *                             HWSIM_CMD_TX_INFO_FRAME back (always: the
 *                             guest holds the frame until it comes)
 *   hub frame              -> HWSIM_CMD_FRAME to each of the guest's radios
 *
 * Channels. The guest never says when it retunes, and the hub filters on
 * the channel a peer last sent on, so every frame is followed by a channel
 * announcement of 0 ("hears everything"); the guest drops what it is not
 * tuned to, by HWSIM_ATTR_FREQ. The hub's air reports are per channel and
 * so never reach this peer: it books its own airtime only.
 *
 * Trust. The guest may be hostile (students can be root in it). Everything
 * read from its memory is copied before it is looked at, every address and
 * length is checked, and a bad ring stops the ring, not this process. Run
 * it unprivileged.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <arpa/inet.h>
#include <sys/mman.h>
#include <sys/random.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "vwifi.h"
#include "vwifi_ba.h"
#include "vwifi_link.h"

/* ---- mac80211_hwsim's interface (drivers/net/wireless/virtual/) ---- */
enum { CMD_FRAME = 2, CMD_TX_INFO = 3, CMD_ADD_MAC = 7, CMD_DEL_MAC = 8 };
enum { A_RECEIVER = 1, A_TRANSMITTER = 2, A_FRAME = 3, A_FLAGS = 4,
       A_RX_RATE = 5, A_SIGNAL = 6, A_TX_INFO = 7, A_COOKIE = 8,
       A_FREQ = 19, A_TX_INFO_FLAGS = 21, A_MAX = 32 };
#define CTL_NO_ACK      2u
#define STAT_ACK        4u
#define RC_MCS          0x0008
#define RC_40MHZ        0x0020
#define RC_VHT_MCS      0x0100
#define RC_80MHZ        0x0200
#define RC_160MHZ       0x0400
#define N_RATES         4
#define MAX_80211       2352    /* the driver's IEEE80211_MAX_DATA_LEN is
                                 * 2304; what it sends may exceed that a bit */
#define RX_80211_MAX    2304    /* ... but what it takes may not */

/* ---- vhost-user ---- */
enum { VU_GET_FEATURES = 1, VU_SET_FEATURES, VU_SET_OWNER, VU_RESET_OWNER,
       VU_SET_MEM_TABLE, VU_SET_VRING_NUM = 8, VU_SET_VRING_ADDR,
       VU_SET_VRING_BASE, VU_GET_VRING_BASE, VU_SET_VRING_KICK,
       VU_SET_VRING_CALL, VU_SET_VRING_ERR, VU_GET_PROTO, VU_SET_PROTO,
       VU_GET_QUEUE_NUM, VU_SET_VRING_ENABLE };
#define VU_REPLY        0x4u
#define VU_NEED_REPLY   0x8u
#define VU_MAX_FDS      32
#define F_VERSION_1     (1ull << 32)
#define F_PROTOCOL      (1ull << 30)
#define PF_MQ           (1ull << 0)
#define PF_REPLY_ACK    (1ull << 3)

struct vu_hdr { uint32_t req, flags, size; } __attribute__((packed));
struct vu_region { uint64_t gpa, size, uva, off; } __attribute__((packed));

struct region { uint64_t gpa, size, uva; uint8_t *map, *base; size_t map_len; };

/* ---- virtio split ring ---- */
struct vdesc { uint64_t addr; uint32_t len; uint16_t flags, next; };
#define D_NEXT   1
#define D_WRITE  2
#define D_INDIR  4
#define VQ_MAX   1024

struct vq {
    unsigned num;
    uint64_t desc_uva, avail_uva, used_uva;
    uint16_t last;              /* next avail entry to take */
    int kick, call;
    bool started, enabled;
    /* resolved */
    struct vdesc *desc;
    uint16_t *avail;            /* flags, idx, ring[] */
    uint8_t *used;              /* flags, idx, {id, len}[] */
};

enum { Q_TX = 0, Q_RX = 1 };

/* ---- state ---- */
#define MAX_RADIOS 8
#define MAX_MACS   16
#define OUT_MAX    (64 * 1024)
#define RX_RESERVE 8            /* RX buffers kept for transmit statuses */
#define AIR_AHEAD_US 2000

static struct {
    int listen_fd, vm, hub;
    const char *hub_path, *node;
    struct region mem[VU_MAX_FDS];
    unsigned nmem;
    struct vq q[2];

    uint8_t radio[MAX_RADIOS][6];       /* the guest's radio ids */
    unsigned nradio;
    uint8_t mac[MAX_MACS][6];           /* addresses it sends from */
    unsigned nmac, mac_next;
    uint16_t freq;                      /* last transmit channel */

    uint8_t in[4 * VWIFI_MSG_SLOT_SIZE];
    size_t nin;
    uint8_t out[OUT_MAX];
    size_t nout;
    uint64_t hub_retry;

    struct vwifi_links links;
    struct vwifi_ba_rx ba;
    double air_free;                    /* our air is booked until (us) */
    uint8_t agg_ra[6];
    int agg_n;
    uint64_t rng;

    uint64_t c_tx, c_rx, c_noack, c_big, c_bad, c_hubdrop;
    bool verbose;
} S = { .listen_fd = -1, .vm = -1, .hub = -1,
        .q = { { .kick = -1, .call = -1 }, { .kick = -1, .call = -1 } } };

static volatile sig_atomic_t quit, report;

static void logf_(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    fprintf(stderr, "vwifi-hwsim: ");
    vfprintf(stderr, fmt, ap);
    fputc('\n', stderr);
    va_end(ap);
}

static uint64_t now_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000 + t.tv_nsec / 1000;
}

static double rnd(void)
{
    S.rng ^= S.rng << 13; S.rng ^= S.rng >> 7; S.rng ^= S.rng << 17;
    return (S.rng >> 11) * (1.0 / 9007199254740992.0);
}

static void close_fd(int *fd)
{
    if (*fd >= 0) {
        close(*fd);
    }
    *fd = -1;
}

/* ---------------------------------------------------------------- memory */

static void *from_gpa(uint64_t gpa, uint64_t len)
{
    for (unsigned i = 0; i < S.nmem; i++) {
        struct region *r = &S.mem[i];
        if (gpa >= r->gpa && gpa - r->gpa < r->size &&
            len <= r->size - (gpa - r->gpa)) {
            return r->base + (gpa - r->gpa);
        }
    }
    return NULL;
}

static void *from_uva(uint64_t uva, uint64_t len, unsigned align)
{
    if (uva % align) {
        return NULL;
    }
    for (unsigned i = 0; i < S.nmem; i++) {
        struct region *r = &S.mem[i];
        if (uva >= r->uva && uva - r->uva < r->size &&
            len <= r->size - (uva - r->uva)) {
            return r->base + (uva - r->uva);
        }
    }
    return NULL;
}

static void unresolve(void)
{
    for (int i = 0; i < 2; i++) {
        S.q[i].desc = NULL;
        S.q[i].avail = NULL;
        S.q[i].used = NULL;
    }
}

static void unmap_all(void)
{
    unresolve();
    for (unsigned i = 0; i < S.nmem; i++) {
        munmap(S.mem[i].map, S.mem[i].map_len);
    }
    S.nmem = 0;
}

/* ----------------------------------------------------------------- rings */

static bool vq_ready(struct vq *q)
{
    if (!q->started || !q->enabled || !q->num) {
        return false;
    }
    if (!q->desc) {
        q->desc = from_uva(q->desc_uva, 16ull * q->num, 16);
        q->avail = from_uva(q->avail_uva, 4 + 2ull * q->num, 2);
        q->used = from_uva(q->used_uva, 4 + 8ull * q->num, 4);
        if (!q->desc || !q->avail || !q->used) {
            logf_("ring %d outside guest memory: stopped", (int)(q - S.q));
            q->desc = NULL;
            q->started = false;
            return false;
        }
    }
    return true;
}

/* Buffers the guest has offered. A guest that claims more than the ring
 * holds is broken: the ring stops. */
static unsigned vq_avail(struct vq *q)
{
    uint16_t n;

    if (!vq_ready(q)) {
        return 0;
    }
    n = (uint16_t)(__atomic_load_n(&q->avail[1], __ATOMIC_ACQUIRE) - q->last);
    if (n > q->num) {
        logf_("ring %d: bad index: stopped", (int)(q - S.q));
        S.c_bad++;
        q->started = false;
        return 0;
    }
    return n;
}

static uint16_t vq_head(struct vq *q)
{
    return __atomic_load_n(&q->avail[2 + q->last % q->num], __ATOMIC_RELAXED);
}

/* Copy the chain at `head` out of (write = false) or into guest memory.
 * Returns the bytes copied, or -1 if the chain is bad. With buf NULL,
 * returns the room in the chain (capped at `len`). */
static long vq_copy(struct vq *q, uint16_t head, void *buf, size_t len, bool write)
{
    size_t done = 0;
    unsigned i = head;

    for (unsigned hops = 0; hops < q->num; hops++) {
        struct vdesc d;
        void *p;
        size_t n;

        if (i >= q->num) {
            return -1;
        }
        memcpy(&d, (void *)&q->desc[i], sizeof(d));
        if ((d.flags & D_INDIR) || !!(d.flags & D_WRITE) != write) {
            return -1;
        }
        n = d.len < len - done ? d.len : len - done;
        if (n) {
            p = from_gpa(d.addr, n);
            if (!p) {
                return -1;
            }
            if (buf && write) {
                memcpy(p, (uint8_t *)buf + done, n);
            } else if (buf) {
                memcpy((uint8_t *)buf + done, p, n);
            }
            done += n;
        }
        if (!(d.flags & D_NEXT) || done == len) {
            return (long)done;
        }
        i = d.next;
    }
    return -1;
}

static void vq_push(struct vq *q, uint16_t head, uint32_t len)
{
    uint16_t *idx = (uint16_t *)(q->used + 2);
    uint16_t u = __atomic_load_n(idx, __ATOMIC_RELAXED);
    uint32_t e[2] = { head, len };

    memcpy(q->used + 4 + 8 * (u % q->num), e, 8);
    __atomic_store_n(idx, (uint16_t)(u + 1), __ATOMIC_RELEASE);
    q->last++;
}

static void vq_notify(struct vq *q)
{
    uint64_t one = 1;

    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (q->call >= 0 && q->avail &&
        !(__atomic_load_n(&q->avail[0], __ATOMIC_RELAXED) & 1)) {
        if (write(q->call, &one, 8) < 0) {
            /* the eventfd is already signalled */
        }
    }
}

/* --------------------------------------------------------------- netlink */

struct msg { uint8_t b[VWIFI_MAX_FRAME_SIZE]; size_t n; };

static void m_start(struct msg *m, uint8_t cmd)
{
    memset(m->b, 0, 20);
    m->b[4] = 0x10;                     /* nlmsg_type: not looked at */
    m->b[16] = cmd;
    m->b[17] = 1;
    m->n = 20;
}

static void m_attr(struct msg *m, uint16_t type, const void *v, uint16_t len)
{
    uint16_t h[2] = { (uint16_t)(len + 4), type };
    size_t pad = (4 - (len & 3)) & 3;

    if (m->n + 4 + len + pad > sizeof(m->b)) {
        return;                         /* callers bound their payloads */
    }
    memcpy(m->b + m->n, h, 4);
    memcpy(m->b + m->n + 4, v, len);
    memset(m->b + m->n + 4 + len, 0, pad);
    m->n += 4 + len + pad;
}

static void m_u32(struct msg *m, uint16_t type, uint32_t v)
{
    m_attr(m, type, &v, 4);
}

/* Hand one message to the guest. False: it did not fit or no buffer. */
static bool to_guest(struct msg *m)
{
    struct vq *q = &S.q[Q_RX];
    uint32_t len = (uint32_t)m->n;
    uint16_t head;
    long room;

    if (!vq_avail(q)) {
        return false;
    }
    memcpy(m->b, &len, 4);
    head = vq_head(q);
    room = vq_copy(q, head, NULL, m->n, true);
    if (room < 0) {
        S.c_bad++;
        vq_push(q, head, 0);
        vq_notify(q);
        return false;
    }
    if ((size_t)room < m->n) {
        S.c_big++;                      /* leave the buffer for the next one */
        return false;
    }
    vq_copy(q, head, m->b, m->n, true);
    vq_push(q, head, len);
    vq_notify(q);
    return true;
}

struct attrs { const uint8_t *p[A_MAX]; uint16_t n[A_MAX]; };

static bool parse(const uint8_t *b, size_t len, uint8_t *cmd, struct attrs *a)
{
    uint32_t nl;
    size_t o = 20;

    memset(a, 0, sizeof(*a));
    if (len < 20) {
        return false;
    }
    memcpy(&nl, b, 4);
    if (nl < 20 || nl > len) {
        return false;
    }
    *cmd = b[16];
    while (o + 4 <= nl) {
        uint16_t h[2];
        memcpy(h, b + o, 4);
        if (h[0] < 4 || h[0] > nl - o) {
            return false;
        }
        h[1] &= 0x3fff;
        if (h[1] < A_MAX) {
            a->p[h[1]] = b + o + 4;
            a->n[h[1]] = h[0] - 4;
        }
        o += (h[0] + 3u) & ~3u;
    }
    return true;
}

static uint32_t u32_of(const struct attrs *a, int t)
{
    uint32_t v = 0;
    if (a->n[t] >= 4) {
        memcpy(&v, a->p[t], 4);
    }
    return v;
}

/* ----------------------------------------------------------------- rates */

/* mac80211_hwsim's rate table (2.4 GHz; 5 GHz starts at index 4). */
static const uint8_t legacy_code[12] = {
    0x1B, 0x1A, 0x19, 0x18, 0x0B, 0x0F, 0x0A, 0x0E, 0x09, 0x0D, 0x08, 0x0C };
static const double legacy_mbps[12] = {
    1, 2, 5.5, 11, 6, 9, 12, 18, 24, 36, 48, 54 };

static uint8_t rate_code(int8_t idx, uint16_t flags, uint16_t freq)
{
    unsigned i = idx < 0 ? 0 : (unsigned)idx, nss, mcs;

    if (flags & RC_VHT_MCS) {
        mcs = i & 15;
        nss = (i >> 4) & 7;
        nss = nss > 1 ? 1 : nss;
        mcs = mcs > 9 ? 9 : mcs;
        if (flags & RC_160MHZ) {
            return (uint8_t)((nss ? 0xD0 : 0xC0) + mcs);
        }
        if (flags & RC_80MHZ) {
            return (uint8_t)((nss ? 0xB0 : 0xA0) + mcs);
        }
        mcs = mcs > 7 ? 7 : mcs;        /* no VHT20/40 codes: the HT one */
        return (uint8_t)((flags & RC_40MHZ ? 0x90 : 0x80) + nss * 8 + mcs);
    }
    if (flags & RC_MCS) {
        i = i > 15 ? 8 + (i & 7) : i;
        return (uint8_t)((flags & RC_40MHZ ? 0x90 : 0x80) + i);
    }
    if (freq > 4000) {
        i += 4;
    }
    return legacy_code[i > 11 ? 11 : i];
}

/* The driver takes legacy rates only: the fastest not above the real one. */
static uint32_t rx_rate(uint8_t code, uint16_t freq)
{
    double mbps = vwifi_rate_mbps(code);
    int lo = freq > 4000 ? 4 : 0, best = lo;

    for (int i = lo; i < 12; i++) {
        if (legacy_code[i] == code) {
            return (uint32_t)(i - lo);
        }
        if (legacy_mbps[i] <= mbps && legacy_mbps[i] >= legacy_mbps[best]) {
            best = i;
        }
    }
    return (uint32_t)(best - lo);
}

/* ------------------------------------------------------------------- hub */

static void hub_close(const char *why)
{
    if (S.hub >= 0) {
        logf_("medium %s: %s", S.hub_path, why);
    }
    close_fd(&S.hub);
    S.nin = S.nout = 0;
    S.links.n = 0;
    S.hub_retry = now_us() + 1000000;
}

static void hub_flush(void)
{
    while (S.nout && S.hub >= 0) {
        ssize_t n = send(S.hub, S.out, S.nout, MSG_DONTWAIT | MSG_NOSIGNAL);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            if (errno != EAGAIN && errno != EWOULDBLOCK) {
                hub_close(strerror(errno));
            }
            return;
        }
        S.nout -= (size_t)n;
        memmove(S.out, S.out + n, S.nout);
    }
}

static void put_hdr(uint8_t *p, const uint8_t mac[6], uint8_t code,
                    uint16_t freq, uint32_t flags, uint16_t len)
{
    uint32_t be = htonl((uint32_t)(VWIFI_HDR_SIZE + len));
    uint64_t t = now_us();
    struct vwifi_frame_hdr h = {
        .magic = VWIFI_MAGIC, .version = VWIFI_VERSION, .frame_len = len,
        .rate_code = code, .rssi = VWIFI_DEFAULT_RSSI,
        .tsf_lo = (uint32_t)t, .tsf_hi = (uint32_t)(t >> 32), .flags = flags,
        .channel_freq = freq,
        .channel_flags = !freq ? 0 : VWIFI_CHAN_FLAG_HT20 |
            (freq > 4000 ? VWIFI_CHAN_FLAG_5GHZ : VWIFI_CHAN_FLAG_2GHZ),
    };
    memcpy(h.tx_mac, mac, 6);
    memcpy(p, &be, 4);
    memcpy(p + 4, &h, sizeof(h));
}

static void hub_send(const uint8_t *f, uint16_t len, const uint8_t mac[6],
                     uint8_t code, uint16_t freq, uint32_t flags)
{
    size_t one = 4 + VWIFI_HDR_SIZE;

    if (S.hub < 0 || S.nout + 2 * one + len > sizeof(S.out)) {
        S.c_hubdrop++;
        return;
    }
    put_hdr(S.out + S.nout, mac, code, freq, flags, len);
    memcpy(S.out + S.nout + one, f, len);
    S.nout += one + len;
    /* hear every channel again (see the top of this file) */
    put_hdr(S.out + S.nout, mac, code, 0, 0, 0);
    S.nout += one;
}

static void hub_connect(void)
{
    struct sockaddr_un sa = { .sun_family = AF_UNIX };
    uint8_t b[128];
    uint32_t magic = VWIFI_HELLO_MAGIC, be;
    size_t n = strlen(S.node) + 1;

    S.hub_retry = now_us() + 1000000;
    S.hub = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (S.hub < 0) {
        return;
    }
    strncpy(sa.sun_path, S.hub_path, sizeof(sa.sun_path) - 1);
    if (connect(S.hub, (struct sockaddr *)&sa, sizeof(sa)) < 0) {
        close_fd(&S.hub);
        return;
    }
    be = htonl((uint32_t)(4 + n + 1));
    memcpy(b, &be, 4);
    memcpy(b + 4, &magic, 4);           /* host byte order, see vwifi.h */
    memcpy(b + 8, S.node, n);
    b[8 + n] = VWIFI_HELLO_FLAG_LINKS | VWIFI_HELLO_FLAG_NODE;
    memcpy(S.out, b, 9 + n);
    S.nout = 9 + n;
    logf_("joined medium %s as '%s'", S.hub_path, S.node);
    hub_flush();
}

/* ----------------------------------------------------------- guest -> hub */

static void learn(uint8_t (*tab)[6], unsigned *n, unsigned max, unsigned *next,
                  const uint8_t *mac)
{
    for (unsigned i = 0; i < *n; i++) {
        if (!memcmp(tab[i], mac, 6)) {
            return;
        }
    }
    if (*n < max) {
        memcpy(tab[(*n)++], mac, 6);
    } else if (next) {                  /* randomised addresses pile up */
        memcpy(tab[(*next)++ % max], mac, 6);
    }
}

static bool is_ours(const uint8_t *mac)
{
    for (unsigned i = 0; i < S.nmac; i++) {
        if (!memcmp(S.mac[i], mac, 6)) {
            return true;
        }
    }
    return false;
}

/* Air time of one attempt. Back-to-back QoS data to one receiver at an
 * HT/VHT rate is costed as the aggregate a real radio would make of it. */
static double attempt_us(const uint8_t *f, uint16_t len, uint8_t code,
                         bool unicast, bool backlog)
{
    int type = (f[0] >> 2) & 3;
    bool agg = unicast && type == 2 && (f[0] & 0x80) && code >= 0x80;

    if (agg && backlog && S.agg_n && S.agg_n < 32 && !memcmp(S.agg_ra, f + 4, 6)) {
        S.agg_n++;
        return vwifi_air_cost_us(code, len, type, 1, 1, 0);
    }
    S.agg_n = agg ? 1 : 0;
    memcpy(S.agg_ra, f + 4, 6);
    return vwifi_air_cost_us(code, len, type, unicast, 0, 0);
}

static void guest_frame(const struct attrs *a)
{
    const uint8_t *f = a->p[A_FRAME], *id = a->p[A_TRANSMITTER];
    uint16_t len = a->n[A_FRAME];
    uint32_t flags = u32_of(a, A_FLAGS), freq32 = u32_of(a, A_FREQ);
    uint16_t freq = freq32 > 0 && freq32 < 8000 ? (uint16_t)freq32 : 0;
    int8_t idx[N_RATES];
    uint8_t cnt[N_RATES], info[2 * N_RATES], code = VWIFI_DEFAULT_RATE;
    uint16_t rcf[N_RATES] = { 0 };
    bool unicast, ok = true;
    double t = (double)now_us();
    static struct msg m;

    if (a->n[A_TRANSMITTER] != 6 || a->n[A_COOKIE] != 8 ||
        a->n[A_TX_INFO] != 2 * N_RATES || len < 10 || len > MAX_80211) {
        S.c_bad++;
        return;
    }
    learn(S.radio, &S.nradio, MAX_RADIOS, NULL, id);
    for (int i = 0; i < N_RATES; i++) {
        idx[i] = (int8_t)a->p[A_TX_INFO][2 * i];
        cnt[i] = a->p[A_TX_INFO][2 * i + 1];
        if (a->n[A_TX_INFO_FLAGS] == 3 * N_RATES) {
            memcpy(&rcf[i], a->p[A_TX_INFO_FLAGS] + 3 * i + 1, 2);
        }
        info[2 * i] = (uint8_t)-1;
        info[2 * i + 1] = 0;
    }
    unicast = !(f[4] & 1) && !(flags & CTL_NO_ACK);
    if (idx[0] < 0) {
        idx[0] = 0;
    }

    {
        const struct vwifi_link_entry *l =
            unicast ? vwifi_links_find(&S.links, f + 4) : NULL;
        bool backlog = S.air_free > t;
        double air = 0;

        ok = false;
        for (int i = 0; i < N_RATES && idx[i] >= 0 && !ok; i++) {
            int tries = cnt[i] ? (cnt[i] > 16 ? 16 : cnt[i]) : 1;
            code = rate_code(idx[i], rcf[i], freq);
            info[2 * i] = (uint8_t)idx[i];
            for (int k = 1; k <= tries && !ok; k++) {
                info[2 * i + 1] = (uint8_t)k;
                air += attempt_us(f, len, code, unicast, backlog);
                ok = !unicast || rnd() >= vwifi_link_fail(l, code);
            }
        }
        S.air_free = (backlog ? S.air_free : t) + air;
    }

    if (ok && len >= 16) {
        static uint8_t copy[MAX_80211];
        const uint8_t *ta = f + 10;
        memcpy(copy, f, len);
        if (unicast && (info[1] > 1 || info[3])) {
            copy[1] |= 0x08;            /* Retry */
        }
        if (!(ta[0] & 1)) {
            learn(S.mac, &S.nmac, MAX_MACS, &S.mac_next, ta);
        }
        S.freq = freq;
        hub_send(copy, len, ta, code, freq,
                 unicast ? VWIFI_FRAME_F_DELIVERED : 0);
        S.c_tx++;
    } else if (!ok) {
        S.c_noack++;
    }

    m_start(&m, CMD_TX_INFO);
    m_attr(&m, A_TRANSMITTER, id, 6);
    m_u32(&m, A_FLAGS, flags | (ok && unicast ? STAT_ACK : 0));
    m_u32(&m, A_SIGNAL, (uint32_t)(int32_t)VWIFI_DEFAULT_RSSI);
    m_attr(&m, A_TX_INFO, info, sizeof(info));
    m_attr(&m, A_COOKIE, a->p[A_COOKIE], 8);
    to_guest(&m);
}

/* Take what the guest has sent, up to AIR_AHEAD_US ahead of the air: the
 * rest waits in its queue, so its own queues fill as a real radio's do. */
static bool air_full(uint64_t now)
{
    return S.air_free > (double)now + AIR_AHEAD_US;
}

static void run_tx(void)
{
    static uint8_t b[2 * VWIFI_MAX_FRAME_SIZE];
    struct vq *q = &S.q[Q_TX];
    bool any = false;

    while (!air_full(now_us()) && vq_avail(q) && vq_avail(&S.q[Q_RX])) {
        uint16_t head = vq_head(q);
        long n = vq_copy(q, head, b, sizeof(b), false);
        struct attrs a;
        uint8_t cmd;

        if (n > 0 && parse(b, (size_t)n, &cmd, &a)) {
            if (cmd == CMD_FRAME) {
                guest_frame(&a);
            } else if (cmd == CMD_ADD_MAC && a.n[A_TRANSMITTER] == 6 &&
                       a.n[A_RECEIVER] == 6) {
                learn(S.radio, &S.nradio, MAX_RADIOS, NULL, a.p[A_TRANSMITTER]);
                learn(S.mac, &S.nmac, MAX_MACS, &S.mac_next, a.p[A_RECEIVER]);
            }
        } else {
            S.c_bad++;
        }
        vq_push(q, head, 0);
        any = true;
    }
    if (any) {
        vq_notify(q);
        hub_flush();
    }
}

/* ----------------------------------------------------------- hub -> guest */

static void hub_frame(const uint8_t *p, size_t n)
{
    static struct msg m;
    struct vwifi_frame_hdr h;
    const uint8_t *f;
    uint16_t freq;

    memset(&h, 0, sizeof(h));
    if (n < VWIFI_HDR_SIZE) {
        return;                         /* v1 senders name no channel */
    }
    memcpy(&h, p, sizeof(h));
    f = p + sizeof(h);
    if (h.magic != VWIFI_MAGIC || h.version != VWIFI_VERSION ||
        h.frame_len != n - sizeof(h) || h.frame_len < 10) {
        return;
    }
    freq = h.channel_freq ? h.channel_freq : S.freq;

    if (h.frame_len >= 16 && is_ours(f + 4)) {
        uint8_t ba[2 * VWIFI_BA_LEN];
        int k = vwifi_ba_rx_frame(&S.ba, h.flags, f, h.frame_len, 0xff, ba);
        for (int i = 0; i < k; i++) {
            hub_send(ba + i * VWIFI_BA_LEN, VWIFI_BA_LEN,
                     ba + i * VWIFI_BA_LEN + 10, VWIFI_BA_RATE_CODE, freq, 0);
        }
    }
    /* The driver wants a full 3-address header, and answers for control
     * frames itself. */
    if (h.frame_len < 24 || ((f[0] >> 2) & 3) == 1) {
        return;
    }
    if (h.frame_len > RX_80211_MAX) {
        S.c_big++;
        return;
    }
    for (unsigned i = 0; i < S.nradio; i++) {
        m_start(&m, CMD_FRAME);
        m_attr(&m, A_RECEIVER, S.radio[i], 6);
        m_attr(&m, A_FRAME, f, h.frame_len);
        m_u32(&m, A_RX_RATE, rx_rate(h.rate_code, freq));
        m_u32(&m, A_SIGNAL, (uint32_t)(int32_t)h.rssi);
        m_u32(&m, A_FREQ, freq);
        if (to_guest(&m)) {
            S.c_rx++;
        }
    }
}

/* Read the hub only while the guest has buffers to take the frames (or no
 * guest is running: then they are thrown away, as a radio that is off
 * misses them). The hub drops for a peer that does not read. */
static bool can_rx(void)
{
    return !vq_ready(&S.q[Q_RX]) ||
           vq_avail(&S.q[Q_RX]) >= RX_RESERVE + MAX_RADIOS;
}

static void hub_parse(void)
{
    size_t o = 0;

    while (S.nin - o >= 4 && can_rx()) {
        uint32_t len;
        struct vwifi_links l;

        memcpy(&len, S.in + o, 4);
        len = ntohl(len);
        if (len == 0 || len > VWIFI_MAX_MSG_SIZE) {
            hub_close("bad message length");
            return;
        }
        if (S.nin - o < 4 + len) {
            break;
        }
        if (vwifi_links_parse(&l, S.in + o + 4, len) == 0) {
            S.links = l;
        } else {
            hub_frame(S.in + o + 4, len);
        }
        o += 4 + len;
    }
    S.nin -= o;
    memmove(S.in, S.in + o, S.nin);
}

static void hub_read(void)
{
    ssize_t n = recv(S.hub, S.in + S.nin, sizeof(S.in) - S.nin, MSG_DONTWAIT);

    if (n == 0 || (n < 0 && errno != EAGAIN && errno != EINTR)) {
        hub_close(n ? strerror(errno) : "closed");
        return;
    }
    if (n > 0) {
        S.nin += (size_t)n;
    }
}

/* ------------------------------------------------------------ vhost-user */

static void vm_close(const char *why)
{
    logf_("guest gone: %s", why);
    close_fd(&S.vm);
    for (int i = 0; i < 2; i++) {
        close_fd(&S.q[i].kick);
        close_fd(&S.q[i].call);
        memset(&S.q[i], 0, sizeof(S.q[i]));
        S.q[i].kick = S.q[i].call = -1;
    }
    unmap_all();
    S.nradio = S.nmac = S.mac_next = 0;
    S.air_free = 0;
    memset(&S.ba, 0, sizeof(S.ba));
    hub_close("left");                  /* the hub shows the phone as off */
}

static int set_mem(const uint8_t *b, uint32_t size, int *fds, int nfd)
{
    uint32_t n;

    if (size < 8) {
        return -1;
    }
    memcpy(&n, b, 4);
    if (n > VU_MAX_FDS || (int)n != nfd || size < 8 + n * sizeof(struct vu_region)) {
        return -1;
    }
    unmap_all();
    for (uint32_t i = 0; i < n; i++) {
        struct vu_region r;
        struct region *o = &S.mem[S.nmem];
        struct stat st;

        memcpy(&r, b + 8 + i * sizeof(r), sizeof(r));
        if (!r.size || r.off + r.size < r.off || r.gpa + r.size < r.gpa ||
            r.uva + r.size < r.uva || fstat(fds[i], &st) < 0 ||
            (uint64_t)st.st_size < r.off + r.size) {
            return -1;
        }
        o->map_len = r.off + r.size;
        o->map = mmap(NULL, o->map_len, PROT_READ | PROT_WRITE,
                      MAP_SHARED | MAP_NORESERVE, fds[i], 0);
        if (o->map == MAP_FAILED) {
            return -1;
        }
        o->base = o->map + r.off;
        o->gpa = r.gpa;
        o->uva = r.uva;
        o->size = r.size;
        S.nmem++;
    }
    return 0;
}

static bool vm_reply(uint32_t req, const void *b, uint32_t n)
{
    uint8_t out[64];
    struct vu_hdr h = { req, 1 | VU_REPLY, n };

    memcpy(out, &h, sizeof(h));
    memcpy(out + sizeof(h), b, n);
    return send(S.vm, out, sizeof(h) + n, MSG_NOSIGNAL) == (ssize_t)(sizeof(h) + n);
}

static void vm_msg(void)
{
    union { struct cmsghdr c; char b[CMSG_SPACE(VU_MAX_FDS * sizeof(int))]; } cb;
    uint8_t b[8 + VU_MAX_FDS * sizeof(struct vu_region)];
    struct vu_hdr h;
    struct iovec iov = { &h, sizeof(h) };
    struct msghdr mh = { .msg_iov = &iov, .msg_iovlen = 1,
                         .msg_control = cb.b, .msg_controllen = sizeof(cb.b) };
    int fds[VU_MAX_FDS], nfd = 0, rc = 0;
    uint64_t u64 = 0;
    uint32_t st[2] = { 0, 0 };
    struct vq *q = NULL;
    bool replied = true;
    ssize_t n = recvmsg(S.vm, &mh, MSG_CMSG_CLOEXEC | MSG_WAITALL);

    for (struct cmsghdr *c = n > 0 ? CMSG_FIRSTHDR(&mh) : NULL; c; c = CMSG_NXTHDR(&mh, c)) {
        if (c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_RIGHTS) {
            int k = (int)((c->cmsg_len - CMSG_LEN(0)) / sizeof(int));
            for (int i = 0; i < k; i++) {
                int fd;
                memcpy(&fd, CMSG_DATA(c) + i * sizeof(int), sizeof(int));
                if (nfd < VU_MAX_FDS) {
                    fds[nfd++] = fd;
                } else {
                    close(fd);
                }
            }
        }
    }
    if (n != sizeof(h) || h.size > sizeof(b) ||
        (h.size && recv(S.vm, b, h.size, MSG_WAITALL) != (ssize_t)h.size)) {
        for (int i = 0; i < nfd; i++) {
            close(fds[i]);
        }
        vm_close(n == 0 ? "disconnected" : "bad message");
        return;
    }
    if (h.size >= 8) {
        memcpy(&u64, b, 8);
        memcpy(st, b, 8);
    }

    switch (h.req) {
    case VU_SET_VRING_NUM: case VU_SET_VRING_ADDR: case VU_SET_VRING_BASE:
    case VU_GET_VRING_BASE: case VU_SET_VRING_ENABLE:
        if (h.size < 8 || st[0] > 1) {
            vm_close("bad ring number");
            goto out;
        }
        q = &S.q[st[0]];
        break;
    case VU_SET_VRING_KICK: case VU_SET_VRING_CALL: case VU_SET_VRING_ERR:
        if (h.size < 8 || (u64 & 0xff) > 1) {
            vm_close("bad ring number");
            goto out;
        }
        q = &S.q[u64 & 0xff];
        break;
    }

    switch (h.req) {
    case VU_GET_FEATURES:
        u64 = F_VERSION_1 | F_PROTOCOL;
        replied = vm_reply(h.req, &u64, 8);
        goto done;
    case VU_GET_PROTO:
        u64 = PF_MQ | PF_REPLY_ACK;
        replied = vm_reply(h.req, &u64, 8);
        goto done;
    case VU_GET_QUEUE_NUM:
        u64 = 2;
        replied = vm_reply(h.req, &u64, 8);
        goto done;
    case VU_SET_FEATURES: case VU_SET_PROTO: case VU_SET_OWNER:
    case VU_RESET_OWNER: case VU_SET_VRING_ERR:
        break;
    case VU_SET_MEM_TABLE:
        rc = set_mem(b, h.size, fds, nfd);
        if (rc) {
            vm_close("bad memory table");
            goto out;
        }
        break;
    case VU_SET_VRING_NUM:
        if (!st[1] || st[1] > VQ_MAX || (st[1] & (st[1] - 1))) {
            rc = -1;
            break;
        }
        q->num = st[1];
        q->desc = NULL;
        break;
    case VU_SET_VRING_ADDR:
        if (h.size < 40) {
            rc = -1;
            break;
        }
        memcpy(&q->desc_uva, b + 8, 8);
        memcpy(&q->used_uva, b + 16, 8);
        memcpy(&q->avail_uva, b + 24, 8);
        q->desc = NULL;
        break;
    case VU_SET_VRING_BASE:
        q->last = (uint16_t)st[1];
        break;
    case VU_GET_VRING_BASE:
        q->started = false;
        close_fd(&q->kick);
        st[1] = q->last;
        replied = vm_reply(h.req, st, 8);
        goto done;
    case VU_SET_VRING_KICK:
        close_fd(&q->kick);
        if (!(u64 & 0x100) && nfd) {
            q->kick = fds[--nfd];
            fcntl(q->kick, F_SETFL, O_NONBLOCK);
        }
        q->started = true;
        if (S.verbose) {
            logf_("ring %d started, %u entries", (int)(q - S.q), q->num);
        }
        break;
    case VU_SET_VRING_CALL:
        close_fd(&q->call);
        if (!(u64 & 0x100) && nfd) {
            q->call = fds[--nfd];
            fcntl(q->call, F_SETFL, O_NONBLOCK);
        }
        break;
    case VU_SET_VRING_ENABLE:
        q->enabled = st[1] != 0;
        break;
    default:
        logf_("unhandled vhost-user request %u", h.req);
        rc = -1;
    }
    if (h.flags & VU_NEED_REPLY) {
        u64 = rc ? 1 : 0;
        replied = vm_reply(h.req, &u64, 8);
    }
done:
    if (!replied) {
        vm_close("reply failed");
    }
out:
    while (nfd > 0) {
        close(fds[--nfd]);
    }
}

/* ------------------------------------------------------------------ main */

static void on_sig(int s)
{
    if (s == SIGUSR1) {
        report = 1;
    } else {
        quit = 1;
    }
}

static int listen_on(const char *path)
{
    struct sockaddr_un sa = { .sun_family = AF_UNIX };
    int fd = socket(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0);

    if (fd < 0 || strlen(path) >= sizeof(sa.sun_path)) {
        return -1;
    }
    strcpy(sa.sun_path, path);
    unlink(path);
    if (bind(fd, (struct sockaddr *)&sa, sizeof(sa)) < 0 || listen(fd, 1) < 0) {
        close(fd);
        return -1;
    }
    return fd;
}

int main(int argc, char **argv)
{
    const char *path;
    mode_t mode = 0660;
    int c;

    S.node = "hwsim";
    while ((c = getopt(argc, argv, "n:m:v")) != -1) {
        if (c == 'n') {
            S.node = optarg;
        } else if (c == 'm') {
            mode = (mode_t)strtoul(optarg, NULL, 8);
        } else if (c == 'v') {
            S.verbose = true;
        } else {
            optind = argc;
        }
    }
    if (argc - optind != 2 || strlen(S.node) > 60) {
        fprintf(stderr, "usage: %s [-n NODE_ID] [-m SOCKET_MODE] [-v] "
                "VHOST_USER_SOCKET MEDIUM_SOCKET\n"
                "SIGUSR1 prints counters.\n", argv[0]);
        return 2;
    }
    path = argv[optind];
    S.hub_path = argv[optind + 1];
    if (getrandom(&S.rng, sizeof(S.rng), 0) != sizeof(S.rng) || !S.rng) {
        S.rng = now_us() | 1;
    }
    {
        struct sigaction sa = { .sa_handler = on_sig };     /* no SA_RESTART */
        sigaction(SIGTERM, &sa, NULL);
        sigaction(SIGINT, &sa, NULL);
        sigaction(SIGUSR1, &sa, NULL);
    }
    S.listen_fd = listen_on(path);
    if (S.listen_fd < 0 || chmod(path, mode) < 0) {
        logf_("%s: %s", path, strerror(errno));
        return 1;
    }
    logf_("waiting for a guest on %s", path);

    while (!quit) {
        struct pollfd p[5];
        uint64_t now = now_us(), junk;
        int timeout = -1;
        bool rx = can_rx();

        if (S.vm >= 0 && S.hub < 0) {
            if (now >= S.hub_retry) {
                hub_connect();
            }
            timeout = S.hub < 0 ? 200 : -1;
        }
        p[0] = (struct pollfd){ S.vm < 0 ? S.listen_fd : -1, POLLIN, 0 };
        p[1] = (struct pollfd){ S.vm, POLLIN, 0 };
        p[2] = (struct pollfd){ S.hub, (short)((rx ? POLLIN : 0) | (S.nout ? POLLOUT : 0)), 0 };
        p[3] = (struct pollfd){ S.q[0].kick, POLLIN, 0 };
        p[4] = (struct pollfd){ S.q[1].kick, POLLIN, 0 };
        if (S.vm >= 0 && air_full(now) && vq_avail(&S.q[Q_TX])) {
            timeout = 1;                /* the air clears within ~2 ms */
        }
        if (poll(p, 5, timeout) < 0 && errno != EINTR) {
            break;
        }
        if (report) {
            report = 0;
            logf_("tx %llu (no ack %llu, medium full %llu) rx %llu, too big "
                  "%llu, bad %llu; %u radios, %u links",
                  (unsigned long long)S.c_tx, (unsigned long long)S.c_noack,
                  (unsigned long long)S.c_hubdrop, (unsigned long long)S.c_rx,
                  (unsigned long long)S.c_big, (unsigned long long)S.c_bad,
                  S.nradio, S.links.n);
        }
        if (p[0].fd >= 0 && (p[0].revents & POLLIN)) {
            S.vm = accept4(S.listen_fd, NULL, NULL, SOCK_CLOEXEC);
            if (S.vm >= 0) {
                struct timeval tv = { 5, 0 };   /* a stuck VMM can't hang us */
                setsockopt(S.vm, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
                setsockopt(S.vm, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
                logf_("guest connected");
                S.hub_retry = 0;
            }
            continue;
        }
        for (int i = 0; i < 2; i++) {
            if (p[3 + i].fd >= 0 && p[3 + i].revents) {
                if (read(p[3 + i].fd, &junk, 8) == 0) {
                    close_fd(&S.q[i].kick);
                }
            }
        }
        if (p[1].fd >= 0 && p[1].revents) {
            vm_msg();
            continue;
        }
        if (S.vm < 0) {
            continue;
        }
        if (p[2].fd >= 0 && (p[2].revents & (POLLIN | POLLHUP | POLLERR))) {
            hub_read();
        }
        if (S.hub >= 0) {
            hub_parse();
        }
        run_tx();
        hub_flush();
    }
    unlink(path);
    return 0;
}
