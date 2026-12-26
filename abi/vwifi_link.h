/*
 * vwifi - link quality: the frame-error model and the hub's link reports
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * One copy of the propagation model's per-frame error probability, shared
 * by the hub (vwifi-medium, which draws losses for the frames it fans out)
 * and by the radios that model their own retries (vwifi-ath9k, vwifi-mt76).
 *
 * Retries. A real transmitter sends a unicast frame, waits for the ACK and
 * sends it again (often at a lower rate) when none comes, up to a retry
 * limit; its driver learns how many attempts it took and whether the frame
 * got through, and rate control lives on that. The hub only ever saw one
 * copy, so it could lose a frame but no radio could retry it.
 *
 * Now a radio may ask for link reports (VWIFI_HELLO_FLAG_LINKS in its
 * hello). The hub then sends it, after the hello and every second after,
 * the loss parameters of its links to every other modelled node (message
 * below). For a unicast frame that expects an ACK and goes to a reported
 * address, the radio draws each attempt itself with vwifi_link_fail(),
 * sends the frame once - only if an attempt got through, with the Retry
 * bit set if it wasn't the first - flagged VWIFI_FRAME_F_DELIVERED, and
 * tells its driver the real outcome. The hub then skips its own loss draw
 * for that frame's receiver (other receivers, overhearing it, still get
 * one). With the model off the report is empty and nothing changes.
 *
 * Wire format of a link report (hub -> peer), like a hello:
 *
 *   [uint32 length (network byte order)]   -- bytes following
 *   [uint32 VWIFI_LINKS_MAGIC]             -- host byte order
 *   [uint16 count]                         -- host byte order
 *   [struct vwifi_link_entry] x count
 *
 * Each report replaces the previous one whole.
 */

#ifndef VWIFI_LINK_H
#define VWIFI_LINK_H

#include <stdint.h>
#include <string.h>
#include <math.h>

#include "vwifi.h"

#define VWIFI_LINKS_MAGIC        0x4c495756  /* "VWIL" */
#define VWIFI_LINKS_MAX          64          /* entries per report */

enum {
    VWIFI_LINK_NONE  = 0,   /* not modelled: always delivered */
    VWIFI_LINK_SNR   = 1,   /* value = link SNR in 1/4 dB */
    VWIFI_LINK_FIXED = 2,   /* value = loss probability in 1/10000 */
};

struct vwifi_link_entry {
    uint8_t  mac[6];        /* a receiver address of the other node */
    uint8_t  kind;          /* VWIFI_LINK_* */
    uint8_t  _reserved;     /* zero */
    int16_t  value;         /* host byte order */
} __attribute__((packed));

#define VWIFI_LINKS_HDR_LEN      6           /* magic + count */
#define VWIFI_LINKS_MSG_MAX      \
    (VWIFI_LINKS_HDR_LEN + VWIFI_LINKS_MAX * sizeof(struct vwifi_link_entry))

/* -------------------------------------------------------------------
 *  Rate table: legacy + HT + VHT
 *
 *  Rate code → data rate in Mbps, and minimum SNR (dB) required for
 *  <10% frame error rate at 1500-byte frames.  Legacy thresholds are
 *  derived from the same curves wmediumd uses (IEEE 802.11a BER); HT
 *  and VHT thresholds follow standard 802.11n/ac link-budget tables.
 *
 *  Rate-code namespace (single byte, internal to this medium):
 *    0x00..0x1F  legacy: legacy PLCP codes (OFDM 802.11a/g, CCK 802.11b)
 *    0x80..0x87  HT20  NSS=1  MCS 0..7
 *    0x88..0x8F  HT20  NSS=2  MCS 0..7  (i.e. MCS 8..15)
 *    0x90..0x97  HT40  NSS=1  MCS 0..7
 *    0x98..0x9F  HT40  NSS=2  MCS 0..7  (i.e. MCS 8..15)
 *    0xA0..0xA9  VHT80 NSS=1  MCS 0..9
 *    0xB0..0xB9  VHT80 NSS=2  MCS 0..9
 *
 *  The driver currently only emits legacy codes; HT/VHT entries here
 *  let the physics layer respond correctly once the driver is taught
 *  to encode MCS rates from tx_info->control.rates[0]. Until then,
 *  unknown codes fall through to the 6 Mbps default in
 *  vwifi_fer() and behave exactly as before.
 * ------------------------------------------------------------------- */
struct vwifi_rate_info {
    uint8_t     code;
    double      mbps;
    double      min_snr;    /* dB: below this, loss > 10% */
};

/*
 * SNR thresholds for ~10% FER at 1500-byte frames.
 * Sources: wmediumd per_packet_delivery(), 802.11a/n/ac simulation data,
 * standard MCS link-budget tables.
 */
static const struct vwifi_rate_info vwifi_rate_table[] = {
    /* ---- Legacy OFDM rates (802.11a/g) ---- */
    { 0x0B,   6.0,   4.0 },    /* 6 Mbps   - BPSK 1/2 */
    { 0x0F,   9.0,   5.0 },    /* 9 Mbps   - BPSK 3/4 */
    { 0x0A,  12.0,   7.0 },    /* 12 Mbps  - QPSK 1/2 */
    { 0x0E,  18.0,  10.0 },    /* 18 Mbps  - QPSK 3/4 */
    { 0x09,  24.0,  14.0 },    /* 24 Mbps  - 16-QAM 1/2 */
    { 0x0D,  36.0,  18.0 },    /* 36 Mbps  - 16-QAM 3/4 */
    { 0x08,  48.0,  22.0 },    /* 48 Mbps  - 64-QAM 2/3 */
    { 0x0C,  54.0,  25.0 },    /* 54 Mbps  - 64-QAM 3/4 */
    /* ---- Legacy CCK rates (802.11b) ---- */
    { 0x1B,   1.0,   2.0 },    /* 1 Mbps   - DBPSK */
    { 0x1A,   2.0,   4.0 },    /* 2 Mbps   - DQPSK */
    { 0x19,   5.5,   6.0 },    /* 5.5 Mbps - CCK */
    { 0x18,  11.0,   9.0 },    /* 11 Mbps  - CCK */

    /* ---- 802.11n HT20, single spatial stream (MCS 0..7) ---- */
    { 0x80,   6.5,   5.0 },    /* HT20 NSS=1 MCS0  - BPSK 1/2 */
    { 0x81,  13.0,   7.0 },    /* HT20 NSS=1 MCS1  - QPSK 1/2 */
    { 0x82,  19.5,  10.0 },    /* HT20 NSS=1 MCS2  - QPSK 3/4 */
    { 0x83,  26.0,  13.0 },    /* HT20 NSS=1 MCS3  - 16QAM 1/2 */
    { 0x84,  39.0,  17.0 },    /* HT20 NSS=1 MCS4  - 16QAM 3/4 */
    { 0x85,  52.0,  21.0 },    /* HT20 NSS=1 MCS5  - 64QAM 2/3 */
    { 0x86,  58.5,  23.0 },    /* HT20 NSS=1 MCS6  - 64QAM 3/4 */
    { 0x87,  65.0,  25.0 },    /* HT20 NSS=1 MCS7  - 64QAM 5/6 */

    /* ---- 802.11n HT20, two spatial streams (MCS 8..15) ---- */
    /* SU-MIMO needs ~3 dB more SNR than the equivalent NSS=1 MCS. */
    { 0x88,  13.0,   8.0 },    /* HT20 NSS=2 MCS8  */
    { 0x89,  26.0,  10.0 },    /* HT20 NSS=2 MCS9  */
    { 0x8A,  39.0,  13.0 },    /* HT20 NSS=2 MCS10 */
    { 0x8B,  52.0,  16.0 },    /* HT20 NSS=2 MCS11 */
    { 0x8C,  78.0,  20.0 },    /* HT20 NSS=2 MCS12 */
    { 0x8D, 104.0,  24.0 },    /* HT20 NSS=2 MCS13 */
    { 0x8E, 117.0,  26.0 },    /* HT20 NSS=2 MCS14 */
    { 0x8F, 130.0,  28.0 },    /* HT20 NSS=2 MCS15 */

    /* ---- 802.11n HT40, single spatial stream ---- */
    /* Same modulation as HT20 → same SNR threshold; double the rate. */
    { 0x90,  13.5,   5.0 },    /* HT40 NSS=1 MCS0  */
    { 0x91,  27.0,   7.0 },    /* HT40 NSS=1 MCS1  */
    { 0x92,  40.5,  10.0 },    /* HT40 NSS=1 MCS2  */
    { 0x93,  54.0,  13.0 },    /* HT40 NSS=1 MCS3  */
    { 0x94,  81.0,  17.0 },    /* HT40 NSS=1 MCS4  */
    { 0x95, 108.0,  21.0 },    /* HT40 NSS=1 MCS5  */
    { 0x96, 121.5,  23.0 },    /* HT40 NSS=1 MCS6  */
    { 0x97, 135.0,  25.0 },    /* HT40 NSS=1 MCS7  */

    /* ---- 802.11n HT40, two spatial streams ---- */
    { 0x98,  27.0,   8.0 },
    { 0x99,  54.0,  10.0 },
    { 0x9A,  81.0,  13.0 },
    { 0x9B, 108.0,  16.0 },
    { 0x9C, 162.0,  20.0 },
    { 0x9D, 216.0,  24.0 },
    { 0x9E, 243.0,  26.0 },
    { 0x9F, 270.0,  28.0 },

    /* ---- 802.11ac VHT 80 MHz, single spatial stream (MCS 0..9) ---- */
    /* MCS 8/9 add 256-QAM modulation → much higher SNR floors. */
    { 0xA0,  32.5,   5.0 },    /* VHT80 NSS=1 MCS0  */
    { 0xA1,  65.0,   7.0 },    /* VHT80 NSS=1 MCS1  */
    { 0xA2,  97.5,  10.0 },    /* VHT80 NSS=1 MCS2  */
    { 0xA3, 130.0,  13.0 },    /* VHT80 NSS=1 MCS3  */
    { 0xA4, 195.0,  17.0 },    /* VHT80 NSS=1 MCS4  */
    { 0xA5, 260.0,  21.0 },    /* VHT80 NSS=1 MCS5  */
    { 0xA6, 292.5,  23.0 },    /* VHT80 NSS=1 MCS6  */
    { 0xA7, 325.0,  25.0 },    /* VHT80 NSS=1 MCS7  */
    { 0xA8, 390.0,  28.0 },    /* VHT80 NSS=1 MCS8  - 256QAM 3/4 */
    { 0xA9, 433.3,  30.0 },    /* VHT80 NSS=1 MCS9  - 256QAM 5/6 */

    /* ---- 802.11ac VHT 80 MHz, two spatial streams ---- */
    { 0xB0,  65.0,   8.0 },
    { 0xB1, 130.0,  10.0 },
    { 0xB2, 195.0,  13.0 },
    { 0xB3, 260.0,  16.0 },
    { 0xB4, 390.0,  20.0 },
    { 0xB5, 520.0,  24.0 },
    { 0xB6, 585.0,  26.0 },
    { 0xB7, 650.0,  28.0 },
    { 0xB8, 780.0,  31.0 },
    { 0xB9, 866.7,  33.0 },

    /* ---- 802.11ac VHT 160 MHz, single spatial stream ----
     * Same modulation/coding as VHT80 (same min_snr); double the rate.
     * Wide channels also incur ~3 dB more noise from the larger band,
     * but for our use case (low-error simulated medium) we keep
     * thresholds aligned with VHT80 so rate-control behavior is the
     * dominant effect. */
    { 0xC0,  65.0,   5.0 },    /* VHT160 NSS=1 MCS0  */
    { 0xC1, 130.0,   7.0 },
    { 0xC2, 195.0,  10.0 },
    { 0xC3, 260.0,  13.0 },
    { 0xC4, 390.0,  17.0 },
    { 0xC5, 520.0,  21.0 },
    { 0xC6, 585.0,  23.0 },
    { 0xC7, 650.0,  25.0 },
    { 0xC8, 780.0,  28.0 },
    { 0xC9, 866.7,  30.0 },

    /* ---- 802.11ac VHT 160 MHz, two spatial streams ---- */
    { 0xD0, 130.0,   8.0 },
    { 0xD1, 260.0,  10.0 },
    { 0xD2, 390.0,  13.0 },
    { 0xD3, 520.0,  16.0 },
    { 0xD4, 780.0,  20.0 },
    { 0xD5, 1040.0, 24.0 },
    { 0xD6, 1170.0, 26.0 },
    { 0xD7, 1300.0, 28.0 },
    { 0xD8, 1560.0, 31.0 },
    { 0xD9, 1733.3, 33.0 },

    /* ---- 802.11ax HE-SU 80 MHz, single spatial stream (MCS 0..11) ----
     * MCS 10/11 add 1024-QAM, which needs substantially higher SNR
     * than VHT's 256-QAM ceiling. Thresholds for 0..9 mirror VHT80
     * (HE uses the same modulation/coding for that range); 10/11
     * follow published 1024-QAM tables (~32/35 dB). */
    { 0xE0,  36.0,   5.0 },    /* HE80 NSS=1 MCS0  */
    { 0xE1,  72.1,   7.0 },
    { 0xE2, 108.1,  10.0 },
    { 0xE3, 144.1,  13.0 },
    { 0xE4, 216.2,  17.0 },
    { 0xE5, 288.2,  21.0 },
    { 0xE6, 324.3,  23.0 },
    { 0xE7, 360.3,  25.0 },
    { 0xE8, 432.4,  28.0 },
    { 0xE9, 480.4,  30.0 },
    { 0xEA, 540.4,  32.0 },    /* HE80 NSS=1 MCS10 - 1024QAM 3/4 */
    { 0xEB, 600.5,  35.0 },    /* HE80 NSS=1 MCS11 - 1024QAM 5/6 */

    /* ---- 802.11ax HE-SU 80 MHz, two spatial streams ---- */
    { 0xF0,  72.1,   8.0 },
    { 0xF1, 144.1,  10.0 },
    { 0xF2, 216.2,  13.0 },
    { 0xF3, 288.2,  16.0 },
    { 0xF4, 432.4,  20.0 },
    { 0xF5, 576.5,  24.0 },
    { 0xF6, 648.5,  26.0 },
    { 0xF7, 720.6,  28.0 },
    { 0xF8, 864.7,  31.0 },
    { 0xF9, 960.8,  33.0 },
    { 0xFA, 1080.9, 35.0 },
    { 0xFB, 1201.0, 38.0 },
};
#define VWIFI_NUM_RATES (int)(sizeof(vwifi_rate_table) / sizeof(vwifi_rate_table[0]))

/*
 * Frame error probability as a function of SNR margin (dB above threshold).
 * Approximation: FER ≈ 1.0 when margin < -3dB, drops roughly exponentially
 * toward 0 as margin increases.
 *
 * This is a simplified model.  For a given rate with min_snr threshold T
 * and an actual link SNR of S:
 *   margin = S - T
 *   if margin < -3:  FER = 1.0  (always drop)
 *   if margin > 10:  FER = 0.0  (never drop)
 *   otherwise:       FER = exp(-0.5 * margin)  (smooth transition)
 *
 * This gives roughly:
 *   margin -3 → FER ≈ 1.0
 *   margin  0 → FER ≈ 0.60
 *   margin  2 → FER ≈ 0.37
 *   margin  5 → FER ≈ 0.08
 *   margin  8 → FER ≈ 0.018
 *   margin 10 → FER ≈ 0.007
 */
static inline double vwifi_fer(uint8_t rate_code, double snr_db)
{
    int i;
    double min_snr = 4.0;  /* default: assume 6 Mbps if unknown rate */

    for (i = 0; i < VWIFI_NUM_RATES; i++) {
        if (vwifi_rate_table[i].code == rate_code) {
            min_snr = vwifi_rate_table[i].min_snr;
            break;
        }
    }

    double margin = snr_db - min_snr;

    if (margin > 10.0)
        return 0.0;
    if (margin < -3.0)
        return 1.0;

    return exp(-0.5 * margin);
}


/* The probability that one attempt at rate_code over this link fails. */
static inline double vwifi_link_fail(const struct vwifi_link_entry *e,
                                     uint8_t rate_code)
{
    if (!e) {
        return 0.0;
    }
    switch (e->kind) {
    case VWIFI_LINK_SNR:
        return vwifi_fer(rate_code, e->value / 4.0);
    case VWIFI_LINK_FIXED:
        return e->value <= 0 ? 0.0 : e->value >= 10000 ? 1.0 : e->value / 10000.0;
    default:
        return 0.0;
    }
}

/* A radio's copy of the last report. */
struct vwifi_links {
    unsigned n;
    struct vwifi_link_entry e[VWIFI_LINKS_MAX];
};

/* Take a report's body (after the length prefix: magic, count, entries).
 * Returns 0, or -1 if it is not a well-formed report (then links is kept). */
static inline int vwifi_links_parse(struct vwifi_links *links,
                                    const uint8_t *msg, size_t len)
{
    uint32_t magic;
    uint16_t count;

    if (len < VWIFI_LINKS_HDR_LEN) {
        return -1;
    }
    memcpy(&magic, msg, 4);
    memcpy(&count, msg + 4, 2);
    if (magic != VWIFI_LINKS_MAGIC || count > VWIFI_LINKS_MAX ||
        len < VWIFI_LINKS_HDR_LEN + count * sizeof(struct vwifi_link_entry)) {
        return -1;
    }
    memcpy(links->e, msg + VWIFI_LINKS_HDR_LEN,
           count * sizeof(struct vwifi_link_entry));
    links->n = count;
    return 0;
}

/* The modelled link to receiver address ra, or NULL (always delivered). */
static inline const struct vwifi_link_entry *
vwifi_links_find(const struct vwifi_links *links, const uint8_t *ra)
{
    for (unsigned i = 0; i < links->n; i++) {
        if (links->e[i].kind != VWIFI_LINK_NONE &&
            !memcmp(links->e[i].mac, ra, 6)) {
            return &links->e[i];
        }
    }
    return NULL;
}

/* -------------------------------------------------------------------
 *  Shared airtime (VWIFI_HELLO_FLAG_AIR)
 *
 *  A radio that models its own airtime (vwifi-ath9k, vwifi-mt76:
 *  property airtime) books the air for every frame it sends and holds
 *  its driver back once it is a few ms ahead. That alone ignores the
 *  other radios on the channel: two of them each got the whole channel.
 *  So the hub keeps one clock per primary channel, advanced by every
 *  frame it relays on that channel (vwifi_air_cost_us below), and sends
 *  the radios that ask for it (VWIFI_HELLO_FLAG_AIR in the hello) an air
 *  report at most once per VWIFI_AIR_REPORT_US while the channel is
 *  busy:
 *
 *    [uint32 net-order length][struct vwifi_air_report]
 *
 *  backlog_us is how far ahead of now that channel is booked. A radio
 *  on that channel treats the air as busy at least that long (it never
 *  books earlier than the channel's clock), so radios sharing a channel
 *  wait on the same clock and split it between them, as CSMA makes them;
 *  a radio alone on its channel sees only its own frames there.
 *
 *  The cost is that of the device models: a channel access (AIFS + mean
 *  CWmin backoff), the preamble, the bytes at the rate code and, for a
 *  unicast frame, SIFS + ACK; an A-MPDU pays the access, preamble and
 *  BlockAck once, on its last subframe. Control frames (ACK, BlockAck)
 *  are already counted with the frame they answer. Retries the sender
 *  drew are not visible here and are not counted.
 * ------------------------------------------------------------------- */
#define VWIFI_AIR_MAGIC          0x41495756  /* "VWIA" */
#define VWIFI_AIR_REPORT_US      1000

struct vwifi_air_report {
    uint32_t    magic;              /* VWIFI_AIR_MAGIC, host byte order */
    uint16_t    freq;               /* primary channel, MHz */
    uint16_t    radios;             /* radios that sent on it lately */
    uint32_t    backlog_us;         /* booked ahead of now */
} __attribute__((packed));

#define VWIFI_AIR_ACCESS_US      (34 + 68)

static inline double vwifi_rate_mbps(uint8_t code)
{
    for (int i = 0; i < VWIFI_NUM_RATES; i++) {
        if (vwifi_rate_table[i].code == code) {
            return vwifi_rate_table[i].mbps;
        }
    }
    return 6.0;
}

/* Airtime of one frame as the hub sees it. ampdu/last from the medium
 * header flags; type is the 802.11 frame type (0 mgmt, 1 ctrl, 2 data). */
static inline double vwifi_air_cost_us(uint8_t code, uint32_t bytes,
                                       int type, int unicast,
                                       int ampdu, int last)
{
    double pre = code >= 0x80 ? 40 : (code & 0xf0) == 0x10 ? 192 : 20;
    double body = bytes * 8.0 / vwifi_rate_mbps(code);

    if (type == 1) {
        return 0;
    }
    if (ampdu) {
        return (bytes + 8) * 8.0 / vwifi_rate_mbps(code) +
               (last ? VWIFI_AIR_ACCESS_US + pre + 16 + 32 : 0);
    }
    return VWIFI_AIR_ACCESS_US + pre + body + (unicast ? 16 + 28 : 0);
}

static inline int vwifi_air_parse(struct vwifi_air_report *r,
                                  const uint8_t *msg, uint32_t len)
{
    uint32_t magic;

    if (len < sizeof(*r)) {
        return -1;
    }
    memcpy(&magic, msg, 4);
    if (magic != VWIFI_AIR_MAGIC) {
        return -1;
    }
    memcpy(r, msg, sizeof(*r));
    return 0;
}

#endif /* VWIFI_LINK_H */
