/*
 * Unit test for abi/vwifi_ba.h, the Block Ack recipient the emulated
 * devices share: scoreboard arithmetic, BlockAck/BAR encoding, and when
 * an aggregate's BlockAck is due.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 *   make test-ba
 */
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "vwifi_ba.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static const uint8_t AP[6]  = { 0xa0, 0x40, 0xa0, 0x48, 0x56, 0x01 };
static const uint8_t STA[6] = { 0x00, 0x0c, 0x43, 0x76, 0x12, 0x03 };
static const uint8_t STB[6] = { 0x00, 0x0c, 0x43, 0x76, 0x12, 0x04 };

/* QoS data from `ta` to `ra`, TID tid, sequence seq. */
static size_t qos(uint8_t *f, const uint8_t *ra, const uint8_t *ta,
                  uint8_t tid, uint16_t seq)
{
    memset(f, 0, 40);
    f[0] = 0x88; f[1] = 0x01;              /* QoS data, ToDS */
    memcpy(f + 4, ra, 6); memcpy(f + 10, ta, 6); memcpy(f + 16, ra, 6);
    f[22] = (uint8_t)(seq << 4); f[23] = (uint8_t)(seq >> 4);
    f[24] = tid;
    return 40;
}

static uint32_t fl(uint16_t ref, int last)
{
    return VWIFI_FRAME_F_AMPDU | ((uint32_t)ref << VWIFI_FRAME_F_AMPDU_REF_SHIFT) |
           (last ? VWIFI_FRAME_F_AMPDU_LAST : 0);
}

static uint16_t ba_ssn(const uint8_t *b) { return (uint16_t)((b[18] | b[19] << 8) >> 4); }
static uint64_t ba_bmp(const uint8_t *b)
{
    uint64_t v = 0;
    for (int i = 7; i >= 0; i--) v = v << 8 | b[20 + i];
    return v;
}

int main(void)
{
    struct vwifi_ba_rx rx;
    uint8_t f[64], out[2 * VWIFI_BA_LEN];
    int n;

    /* [1] a 4-subframe aggregate: BlockAck only on the last */
    memset(&rx, 0, sizeof(rx));
    for (int i = 0; i < 4; i++) {
        size_t l = qos(f, AP, STA, 0, (uint16_t)(100 + i));
        n = vwifi_ba_rx_frame(&rx, fl(7, i == 3), f, l, 0x01, out);
        CHECK(n == (i == 3));
    }
    CHECK(out[0] == 0x94 && out[1] == 0);
    CHECK(!memcmp(out + 4, STA, 6) && !memcmp(out + 10, AP, 6));
    CHECK((out[16] | out[17] << 8) == 0x0004);          /* compressed, TID 0 */
    CHECK(ba_ssn(out) == 100 && ba_bmp(out) == 0xf);
    CHECK(rx.ba_sent == 1);

    /* [2] no receive session for the TID: nothing */
    size_t l = qos(f, AP, STA, 5, 1);
    CHECK(vwifi_ba_rx_frame(&rx, fl(8, 1), f, l, 0x01, out) == 0);

    /* [3] lost last subframe: the next aggregate closes the old one */
    memset(&rx, 0, sizeof(rx));
    l = qos(f, AP, STA, 0, 10);
    CHECK(vwifi_ba_rx_frame(&rx, fl(1, 0), f, l, 0xff, out) == 0);
    l = qos(f, AP, STA, 0, 12);                          /* 11 lost */
    CHECK(vwifi_ba_rx_frame(&rx, fl(1, 0), f, l, 0xff, out) == 0);
    l = qos(f, AP, STA, 0, 14);
    n = vwifi_ba_rx_frame(&rx, fl(2, 1), f, l, 0xff, out);
    CHECK(n == 2);
    CHECK(ba_ssn(out) == 10 && ba_bmp(out) == 0x5);      /* 10, 12 */
    CHECK(ba_ssn(out + VWIFI_BA_LEN) == 10 && ba_bmp(out + VWIFI_BA_LEN) == 0x15);

    /* [4] window slides: seq 80 ends a window starting at 17 */
    l = qos(f, AP, STA, 0, 80);
    n = vwifi_ba_rx_frame(&rx, fl(3, 1), f, l, 0xff, out);
    CHECK(n == 1 && ba_ssn(out) == 17 && ba_bmp(out) == (1ull << 63));

    /* [5] sequence wrap 4095 -> 0 */
    memset(&rx, 0, sizeof(rx));
    l = qos(f, AP, STA, 0, 4094);
    vwifi_ba_rx_frame(&rx, fl(1, 0), f, l, 0xff, out);
    l = qos(f, AP, STA, 0, 4095);
    vwifi_ba_rx_frame(&rx, fl(1, 0), f, l, 0xff, out);
    l = qos(f, AP, STA, 0, 0);
    n = vwifi_ba_rx_frame(&rx, fl(1, 1), f, l, 0xff, out);
    CHECK(n == 1 && ba_ssn(out) == 4094 && ba_bmp(out) == 0x7);

    /* [6] BAR: answered from the scoreboard at the BAR's SSN */
    uint8_t bar[20] = { 0x84, 0 };
    memcpy(bar + 4, AP, 6); memcpy(bar + 10, STA, 6);
    bar[16] = 0x04; bar[17] = 0x00;                      /* compressed, TID 0 */
    bar[18] = (uint8_t)(4095 << 4); bar[19] = (uint8_t)(4095 >> 4);
    n = vwifi_ba_rx_frame(&rx, 0, bar, sizeof(bar), 0x01, out);
    CHECK(n == 1 && ba_ssn(out) == 4095 && ba_bmp(out) == 0x3);
    CHECK(!memcmp(out + 4, STA, 6) && !memcmp(out + 10, AP, 6));
    CHECK(rx.bar_answered == 1);
    bar[16] = 0x04; bar[17] = 0x30;                      /* TID 3: no session */
    CHECK(vwifi_ba_rx_frame(&rx, 0, bar, sizeof(bar), 0x01, out) == 0);

    /* [7] interleaved aggregates from two senders */
    memset(&rx, 0, sizeof(rx));
    l = qos(f, AP, STA, 0, 1);
    vwifi_ba_rx_frame(&rx, fl(1, 0), f, l, 0xff, out);
    l = qos(f, AP, STB, 0, 50);
    n = vwifi_ba_rx_frame(&rx, fl(9, 1), f, l, 0xff, out);
    CHECK(n == 2 && !memcmp(out + 4, STA, 6) && ba_bmp(out) == 1);
    CHECK(!memcmp(out + VWIFI_BA_LEN + 4, STB, 6) && ba_ssn(out + VWIFI_BA_LEN) == 50);

    /* [8] non-aggregated QoS data marks the scoreboard without a BlockAck;
     * No-Ack policy and QoS Null are ignored */
    memset(&rx, 0, sizeof(rx));
    l = qos(f, AP, STA, 0, 5);
    CHECK(vwifi_ba_rx_frame(&rx, 0, f, l, 0xff, out) == 0);
    l = qos(f, AP, STA, 0, 6); f[24] |= 0x20;            /* No Ack */
    vwifi_ba_rx_frame(&rx, 0, f, l, 0xff, out);
    l = qos(f, AP, STA, 0, 7); f[0] = 0xc8;              /* QoS Null */
    vwifi_ba_rx_frame(&rx, 0, f, l, 0xff, out);
    CHECK(vwifi_ba_sb_get(&rx, STA, 0, false)->bits == 1);

    printf("%s (%d failures)\n", fails ? "FAILED" : "PASSED", fails);
    return fails != 0;
}
