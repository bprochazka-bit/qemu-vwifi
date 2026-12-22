/*
 * vwifi_ba.h -- Block Ack recipient, shared by the emulated Wi-Fi devices
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Real hardware answers an A-MPDU addressed to it with an immediate
 * BlockAck, and a BlockAckReq (BAR) with one too, without the driver's
 * help. Both carry a bitmap from the recipient's scoreboard: which of the
 * 64 sequence numbers from a window start it has received, per
 * transmitter and TID (802.11-2020 10.25.6.4, "partial state").
 *
 * The emulated devices do the same with this helper:
 *   - every QoS data frame addressed to the device marks its scoreboard;
 *   - the end of an aggregate (VWIFI_FRAME_F_AMPDU_LAST, or the next
 *     aggregate from the same sender beginning) and every BAR produce a
 *     compressed BlockAck, which the device puts on the medium.
 *
 * The device decides what "addressed to me" means (its own address
 * filter) and which TIDs have a receive Block Ack session (mt76: the
 * WCID entry's RX BA bits; ath9k answers every TID, as its MAC does).
 * The originating devices do not need the BlockAck: they report their
 * TX status themselves. It is there for what listens to the medium:
 * captures, monitor-mode radios and bridges.
 *
 * Plain C99, no QEMU dependencies, so the arithmetic is unit tested on
 * the host: devices/ath9k/tests/test_ba.c.
 */
#ifndef VWIFI_BA_H
#define VWIFI_BA_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "vwifi.h"

#define VWIFI_BA_WIN        64      /* compressed bitmap: 64 MPDUs */
#define VWIFI_BA_SEQ_MASK   0x0fff
#define VWIFI_BA_LEN        28      /* compressed BlockAck (medium frames carry no FCS) */
#define VWIFI_BA_SB_N       8       /* scoreboards kept (least recently used out) */

/* BlockAck response rate: 24 Mbit/s OFDM, a basic rate in every 11g/n
 * BSS (rate code as in vwifi_frame_hdr.rate_code). */
#define VWIFI_BA_RATE_CODE  0x09

struct vwifi_ba_sb {
    bool     used;
    uint8_t  ta[6];
    uint8_t  tid;
    uint16_t ws;            /* window start: bit 0 of bits */
    uint64_t bits;
    uint32_t stamp;         /* last use, for replacement */
};

struct vwifi_ba_rx {
    struct vwifi_ba_sb sb[VWIFI_BA_SB_N];
    uint32_t clock;
    /* the aggregate being received */
    bool     agg_open;
    uint8_t  agg_ta[6];
    uint8_t  agg_ra[6];     /* our address it came to (the BA's TA) */
    uint8_t  agg_tid;
    uint16_t agg_ref;
    /* counters */
    uint64_t ba_sent;       /* BlockAcks for aggregates */
    uint64_t bar_answered;  /* BlockAcks for BARs */
};

/* QoS data frame (not QoS Null): its TID and sequence number. */
static inline bool vwifi_ba_qos_data(const uint8_t *f, size_t n,
                                     uint8_t *tid, uint16_t *seq)
{
    unsigned qos;

    if (n < 26 || ((f[0] >> 2) & 3) != 2 || !(f[0] & 0x80) || (f[0] & 0x40)) {
        return false;
    }
    qos = ((f[1] & 3) == 3) ? 30 : 24;      /* 4-address: A4 first */
    if (n < qos + 2) {
        return false;
    }
    if (((f[qos] >> 5) & 3) == 1) {        /* ack policy No Ack */
        return false;
    }
    *tid = f[qos] & 0x0f;
    *seq = (uint16_t)((f[22] | (f[23] << 8)) >> 4);
    return true;
}

/* Compressed BlockAckReq: its TID and starting sequence number. */
static inline bool vwifi_ba_bar(const uint8_t *f, size_t n,
                                uint8_t *tid, uint16_t *ssn)
{
    uint16_t ctl;

    if (n < 20 || f[0] != 0x84) {           /* control, subtype 8 */
        return false;
    }
    ctl = (uint16_t)(f[16] | (f[17] << 8));
    if ((ctl & 0x0006) != 0x0004) {         /* compressed, not multi-TID */
        return false;
    }
    *tid = (uint8_t)(ctl >> 12);
    *ssn = (uint16_t)((f[18] | (f[19] << 8)) >> 4);
    return true;
}

/* Compressed BlockAck (immediate) from `ta` to `ra`. Returns its length. */
static inline size_t vwifi_ba_build(uint8_t *out, const uint8_t ra[6],
                                    const uint8_t ta[6], uint8_t tid,
                                    uint16_t ssn, uint64_t bitmap)
{
    uint16_t ctl = (uint16_t)(0x0004 | ((tid & 0x0f) << 12));
    uint16_t ssc = (uint16_t)((ssn & VWIFI_BA_SEQ_MASK) << 4);
    int i;

    out[0] = 0x94;                          /* control, subtype 9 */
    out[1] = 0;
    out[2] = out[3] = 0;                    /* duration */
    memcpy(out + 4, ra, 6);
    memcpy(out + 10, ta, 6);
    out[16] = (uint8_t)ctl;
    out[17] = (uint8_t)(ctl >> 8);
    out[18] = (uint8_t)ssc;
    out[19] = (uint8_t)(ssc >> 8);
    for (i = 0; i < 8; i++) {
        out[20 + i] = (uint8_t)(bitmap >> (8 * i));
    }
    return VWIFI_BA_LEN;
}

static inline struct vwifi_ba_sb *vwifi_ba_sb_get(struct vwifi_ba_rx *rx,
                                                  const uint8_t ta[6],
                                                  uint8_t tid, bool create)
{
    struct vwifi_ba_sb *old = &rx->sb[0];
    int i;

    rx->clock++;
    for (i = 0; i < VWIFI_BA_SB_N; i++) {
        struct vwifi_ba_sb *b = &rx->sb[i];
        if (b->used && b->tid == tid && !memcmp(b->ta, ta, 6)) {
            b->stamp = rx->clock;
            return b;
        }
        if (!b->used || (old->used && b->stamp < old->stamp)) {
            old = b;
        }
    }
    if (!create) {
        return NULL;
    }
    memset(old, 0, sizeof(*old));
    old->used = true;
    memcpy(old->ta, ta, 6);
    old->tid = tid;
    old->stamp = rx->clock;
    return old;
}

/* Move the window start forward to `ws` (sequence-space distance < 2048). */
static inline void vwifi_ba_sb_slide(struct vwifi_ba_sb *b, uint16_t ws)
{
    unsigned d = (unsigned)(ws - b->ws) & VWIFI_BA_SEQ_MASK;

    if (d == 0 || d >= 2048) {
        return;                             /* not ahead of us */
    }
    b->bits = d >= VWIFI_BA_WIN ? 0 : b->bits >> d;
    b->ws = ws & VWIFI_BA_SEQ_MASK;
}

/* A frame with sequence number `seq` was received. */
static inline void vwifi_ba_sb_mark(struct vwifi_ba_sb *b, uint16_t seq)
{
    unsigned d = (unsigned)(seq - b->ws) & VWIFI_BA_SEQ_MASK;

    if (b->bits == 0) {                     /* empty: start here */
        b->ws = seq & VWIFI_BA_SEQ_MASK;
        d = 0;
    } else if (d >= 2048) {
        return;                             /* older than the window */
    } else if (d >= VWIFI_BA_WIN) {         /* ahead: seq ends the window */
        vwifi_ba_sb_slide(b, (uint16_t)(seq - (VWIFI_BA_WIN - 1)));
        d = VWIFI_BA_WIN - 1;
    }
    b->bits |= (uint64_t)1 << d;
}

/* The scoreboard as a 64-bit bitmap starting at `ssn`. */
static inline uint64_t vwifi_ba_sb_report(const struct vwifi_ba_sb *b,
                                          uint16_t ssn)
{
    unsigned ahead = (unsigned)(ssn - b->ws) & VWIFI_BA_SEQ_MASK;
    unsigned behind = (unsigned)(b->ws - ssn) & VWIFI_BA_SEQ_MASK;

    if (ahead < VWIFI_BA_WIN) {
        return b->bits >> ahead;
    }
    if (behind < VWIFI_BA_WIN) {
        return b->bits << behind;
    }
    return 0;
}

/* BlockAck for the aggregate being received, into out. */
static inline size_t vwifi_ba_close(struct vwifi_ba_rx *rx, uint8_t *out)
{
    struct vwifi_ba_sb *b;

    if (!rx->agg_open) {
        return 0;
    }
    rx->agg_open = false;
    b = vwifi_ba_sb_get(rx, rx->agg_ta, rx->agg_tid, false);
    if (!b) {
        return 0;
    }
    rx->ba_sent++;
    return vwifi_ba_build(out, rx->agg_ta, rx->agg_ra, b->tid, b->ws, b->bits);
}

/*
 * A frame `f` arrived with medium header flags `hflags`, addressed to
 * this device (the caller's address filter matched A1). Its transmitter
 * is A2, which is not always the medium header's tx_mac: an AP with
 * several BSSIDs sends from each. `ba_tids` has bit t set for each TID
 * with a receive Block Ack session from that transmitter.
 *
 * Writes up to two BlockAcks into out (2 * VWIFI_BA_LEN bytes): one for
 * an aggregate this frame shows to be over, one this frame elicits.
 * Returns how many; the i-th starts at out + i * VWIFI_BA_LEN.
 */
static inline int vwifi_ba_rx_frame(struct vwifi_ba_rx *rx, uint32_t hflags,
                                    const uint8_t *f, size_t n,
                                    uint8_t ba_tids, uint8_t *out)
{
    struct vwifi_ba_sb *b;
    const uint8_t *ta = f + 10;
    uint8_t tid;
    uint16_t seq, ref;
    int count = 0;
    bool ampdu = (hflags & VWIFI_FRAME_F_AMPDU) != 0;

    ref = (uint16_t)((hflags & VWIFI_FRAME_F_AMPDU_REF_MASK) >>
                     VWIFI_FRAME_F_AMPDU_REF_SHIFT);

    if (vwifi_ba_bar(f, n, &tid, &seq)) {
        if (tid > 7 || !(ba_tids & (1u << tid))) {
            return 0;
        }
        b = vwifi_ba_sb_get(rx, ta, tid, true);
        vwifi_ba_sb_slide(b, seq);
        if (b->bits == 0) {
            b->ws = seq;
        }
        rx->bar_answered++;
        vwifi_ba_build(out, ta, f + 4, tid, seq, vwifi_ba_sb_report(b, seq));
        return 1;
    }
    if (n < 24 || !vwifi_ba_qos_data(f, n, &tid, &seq) || tid > 7 ||
        !(ba_tids & (1u << tid))) {
        return 0;
    }

    /* A subframe of another aggregate from this sender: the one we
     * were receiving lost its end on the way. Answer it now. */
    if (ampdu && rx->agg_open && !memcmp(rx->agg_ta, ta, 6) &&
        rx->agg_ref != ref) {
        if (vwifi_ba_close(rx, out)) {
            count++;
        }
    }

    b = vwifi_ba_sb_get(rx, ta, tid, true);
    vwifi_ba_sb_mark(b, seq);

    if (!ampdu) {
        return count;                       /* answered with a plain ACK */
    }
    if (!rx->agg_open || memcmp(rx->agg_ta, ta, 6)) {
        /* An aggregate from someone else was open: they interleave on
         * the medium, so answer it before taking this one. */
        if (rx->agg_open && vwifi_ba_close(rx, out + count * VWIFI_BA_LEN)) {
            count++;
        }
        rx->agg_open = true;
        memcpy(rx->agg_ta, ta, 6);
        memcpy(rx->agg_ra, f + 4, 6);
        rx->agg_ref = ref;
    }
    rx->agg_tid = tid;
    if (hflags & VWIFI_FRAME_F_AMPDU_LAST) {
        if (vwifi_ba_close(rx, out + count * VWIFI_BA_LEN)) {
            count++;
        }
    }
    return count;
}

#endif /* VWIFI_BA_H */
