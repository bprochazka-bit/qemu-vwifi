/*
 * vwifi-virt — WPA3-Personal: SAE relay and management-frame protection
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * The device does no SAE mathematics; what is tested is the carrying:
 * which frame goes out when, what comes back up, retransmission, and
 * that the verdict leads to an association request offering MFP. Then
 * what 802.11w is for: forged, replayed and genuine deauths, broadcast
 * and unicast, and SA Query in both directions.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>
#include <arpa/inet.h>

#include "vwifi_abi.h"
#include "vwifi_device.h"
#include "vwifi_crypto.h"
#include "mock_backend.h"
#include "vwifi.h"

#define CTRL_REQ_OFFSET     0x00000
#define CTRL_RSP_OFFSET     0x01000
#define TX_OFFSET           0x02000
#define RX_OFFSET           0x03000
#define REQ_PAYLOAD_OFFSET  0x10000
#define RSP_PAYLOAD_OFFSET  0x12000
#define RSP_PAYLOAD_STRIDE  1024
#define RX_BUFFER_OFFSET    0x40000
#define RING_ENTRIES        16
#define RX_BUFSZ            4096
#define MEDIUM_HDR_LEN      40

static uint64_t g_ram;
static uint8_t *g_ram_va;
static struct vwifi_dev *g_dev;
static struct mock_backend *g_mock;
static uint32_t g_req_slot;

static const uint8_t STA_MAC[6]  = { 0x00,0x03,0x7F,0xCC,0xDD,0x10 };
static const uint8_t AP_MAC[6]   = { 0xAA,0xBB,0xCC,0x00,0x00,0x01 };
static const uint8_t BCAST[6]    = { 0xFF,0xFF,0xFF,0xFF,0xFF,0xFF };

/* The PTK/IGTK a real 4-way handshake would derive. */
static const uint8_t PTK[16] = {
    0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,
    0x99,0xAA,0xBB,0xCC,0xDD,0xEE,0xFF,0x00
};
static const uint8_t IGTK[16] = {
    0xC0,0xC1,0xC2,0xC3,0xC4,0xC5,0xC6,0xC7,
    0xC8,0xC9,0xCA,0xCB,0xCC,0xCD,0xCE,0xCF
};

static void wreg(uint32_t off, uint32_t val) { vwifi_reg_write(g_dev, off, val, 4); }
static void put16(uint8_t *p, uint16_t v) { p[0] = v & 0xFF; p[1] = v >> 8; }

static void arm_all_rsp_slots(void)
{
    for (uint32_t i = 0; i < RING_ENTRIES; i++) {
        struct vwifi_ctrl_rsp_desc *r =
            (struct vwifi_ctrl_rsp_desc *)(g_ram_va + CTRL_RSP_OFFSET + i * sizeof(*r));
        memset(r, 0, sizeof(*r));
        r->payload_addr = g_ram + RSP_PAYLOAD_OFFSET + (uint64_t)i * RSP_PAYLOAD_STRIDE;
        r->payload_len  = RSP_PAYLOAD_STRIDE;
        r->flags        = VWIFI_DESC_F_OWN;
    }
}

static int32_t ctrl_send(uint16_t opcode, const void *payload, uint32_t plen)
{
    uint32_t slot = g_req_slot % RING_ENTRIES;
    if (payload && plen) memcpy(g_ram_va + REQ_PAYLOAD_OFFSET, payload, plen);

    struct vwifi_ctrl_req_desc *req =
        (struct vwifi_ctrl_req_desc *)(g_ram_va + CTRL_REQ_OFFSET + slot * sizeof(*req));
    memset(req, 0, sizeof(*req));
    req->opcode = opcode;
    req->req_id = 0x4000 + g_req_slot;
    req->payload_addr = g_ram + REQ_PAYLOAD_OFFSET;
    req->payload_len = plen;
    req->flags = VWIFI_DESC_F_OWN;

    g_req_slot++;
    wreg(VWIFI_REG_CTRL_REQ_RING_DOORBELL, g_req_slot);

    for (uint32_t i = 0; i < RING_ENTRIES; i++) {
        struct vwifi_ctrl_rsp_desc *r =
            (struct vwifi_ctrl_rsp_desc *)(g_ram_va + CTRL_RSP_OFFSET + i * sizeof(*r));
        if (!(r->flags & VWIFI_DESC_F_OWN) && !(r->flags & VWIFI_RSP_F_EVENT) &&
            r->req_id == 0x4000 + (g_req_slot - 1)) return r->status;
    }
    return -999;
}

static struct vwifi_ctrl_rsp_desc *find_event(uint16_t code)
{
    for (uint32_t i = 0; i < RING_ENTRIES; i++) {
        struct vwifi_ctrl_rsp_desc *r =
            (struct vwifi_ctrl_rsp_desc *)(g_ram_va + CTRL_RSP_OFFSET + i * sizeof(*r));
        if (!(r->flags & VWIFI_DESC_F_OWN) && (r->flags & VWIFI_RSP_F_EVENT) &&
            r->opcode == code) return r;
    }
    return NULL;
}

static void medium_rx(const uint8_t *frame, uint16_t frame_len)
{
    uint8_t msg[4 + MEDIUM_HDR_LEN + 1024];
    struct vwifi_frame_hdr hdr;
    uint32_t plen = sizeof(hdr) + frame_len;
    uint32_t len_be = htonl(plen);
    uint32_t off = 0;

    memset(&hdr, 0, sizeof(hdr));
    hdr.magic = VWIFI_MAGIC;
    hdr.version = VWIFI_VERSION;
    hdr.frame_len = frame_len;
    memcpy(hdr.tx_mac, AP_MAC, 6);
    hdr.rate_code = 0x0B;
    hdr.rssi = -50;
    hdr.channel_freq = 2437;

    memcpy(msg + off, &len_be, 4);        off += 4;
    memcpy(msg + off, &hdr, sizeof(hdr)); off += sizeof(hdr);
    memcpy(msg + off, frame, frame_len);  off += frame_len;
    vwifi_medium_rx_bytes(g_dev, msg, off);
}

static const uint8_t *last_tx_frame(uint16_t *len_out)
{
    const struct mock_event *found = NULL;
    for (size_t i = 0; i < mock_backend_event_count(g_mock); i++) {
        const struct mock_event *e = &mock_backend_events(g_mock)[i];
        if (e->kind == MOCK_EV_MEDIUM_TX && e->medium_len > 4 + MEDIUM_HDR_LEN)
            found = e;
    }
    if (!found) { *len_out = 0; return NULL; }
    *len_out = (uint16_t)(found->medium_len - 4 - MEDIUM_HDR_LEN);
    return found->medium_buf + 4 + MEDIUM_HDR_LEN;
}


static void expire(void)
{
    assert(mock_backend_advance_to_timer(g_mock));
    vwifi_timer_expired(g_dev);
}

static void fresh(void)
{
    arm_all_rsp_slots();
    /* The device's producer index keeps running; only ownership resets. */
    mock_backend_clear_events(g_mock);
}

static uint16_t ap_mgmt(uint8_t *f, uint8_t subtype, const uint8_t *da,
                        const void *body, uint16_t blen)
{
    memset(f, 0, 24);
    f[0] = (uint8_t)(subtype << 4);
    memcpy(f + 4, da, 6);
    memcpy(f + 10, AP_MAC, 6);
    memcpy(f + 16, AP_MAC, 6);
    memcpy(f + 24, body, blen);
    return (uint16_t)(24 + blen);
}

static void ap_auth(uint16_t trans, uint16_t status, uint16_t extra)
{
    uint8_t body[256], f[300];
    memset(body, 0x5A, sizeof(body));
    put16(body, 3); put16(body + 2, trans); put16(body + 4, status);
    medium_rx(f, ap_mgmt(f, 11, STA_MAC, body, (uint16_t)(6 + extra)));
}

static int32_t sae_send(uint16_t trans, uint16_t status, uint16_t blen)
{
    uint8_t buf[sizeof(struct vwifi_sae_auth) + 256];
    struct vwifi_sae_auth *a = (struct vwifi_sae_auth *)buf;
    memset(buf, 0xA7, sizeof(buf));
    memcpy(a->bssid, AP_MAC, 6);
    a->transaction = trans; a->status = status; a->body_len = blen;
    return ctrl_send(VWIFI_OP_SAE_AUTH, buf, (uint32_t)sizeof(*a) + blen);
}

static const struct vwifi_sae_ev *sae_event(uint16_t kind)
{
    for (uint32_t i = 0; i < RING_ENTRIES; i++) {
        struct vwifi_ctrl_rsp_desc *r = (struct vwifi_ctrl_rsp_desc *)
            (g_ram_va + CTRL_RSP_OFFSET + i * sizeof(*r));
        const struct vwifi_sae_ev *ev = (const struct vwifi_sae_ev *)
            (g_ram_va + (r->payload_addr - g_ram));
        if (!(r->flags & VWIFI_DESC_F_OWN) &&
            (r->flags & VWIFI_RSP_F_EVENT) &&
            r->opcode == VWIFI_EV_SAE_AUTH && ev->kind == kind) return ev;
    }
    return NULL;
}

static int32_t sae_connect(void)
{
    struct vwifi_connect_req cr;
    memset(&cr, 0, sizeof(cr));
    memcpy(cr.bssid, AP_MAC, 6);
    cr.ssid_len = 4; memcpy(cr.ssid, "wpa3", 4);
    cr.channel_freq = 2437;
    cr.auth_algo = VWIFI_AUTH_SAE;
    cr.akm_suite = VWIFI_AKM_SAE;
    cr.cipher_pairwise = cr.cipher_group = VWIFI_CIPHER_CCMP128;
    return ctrl_send(VWIFI_OP_CONNECT, &cr, sizeof(cr));
}

static void install_key(const uint8_t *key, bool pairwise, uint8_t idx,
                        uint16_t cipher)
{
    struct vwifi_key k;
    memset(&k, 0, sizeof(k));
    k.id.pairwise = pairwise; k.id.key_idx = idx;
    if (pairwise) memcpy(k.id.mac, AP_MAC, 6);
    k.cipher = cipher; k.key_len = 16; memcpy(k.key, key, 16);
    assert(ctrl_send(VWIFI_OP_SET_KEY, &k, sizeof(k)) == 0);
}

/* Bring up an association with keys, as after a finished handshake. */
static void full_connect(void)
{
    uint8_t b[6], f[64];
    fresh();
    assert(sae_connect() == 0);
    assert(sae_send(1, 0, 98) == 0); ap_auth(1, 0, 98);
    assert(sae_send(2, 0, 34) == 0); ap_auth(2, 0, 34);
    assert(sae_send(0, 0, 0) == 0);
    put16(b, 0x0431); put16(b + 2, 0); put16(b + 4, 0xC001);
    medium_rx(f, ap_mgmt(f, 1, STA_MAC, b, 6));
    fresh();
    install_key(PTK, true, 0, VWIFI_CIPHER_CCMP128);
    install_key(IGTK, false, 4, VWIFI_CIPHER_BIP_CMAC128);
    fresh();
}

static int decrypt_tx(uint8_t *out)
{
    struct vwifi_aes128 aes;
    uint16_t len;
    const uint8_t *f = last_tx_frame(&len);
    assert(f && (f[1] & 0x40));
    memcpy(out, f, len);
    vwifi_aes128_key_expand(PTK, &aes);
    return vwifi_ccmp_decrypt(&aes, out, len, NULL, NULL);
}

static void test_cmac(void)
{
    /* RFC 4493 section 4 */
    static const uint8_t K[16] = { 0x2b,0x7e,0x15,0x16,0x28,0xae,0xd2,0xa6,
                                   0xab,0xf7,0x15,0x88,0x09,0xcf,0x4f,0x3c };
    static const uint8_t M[40] = {
        0x6b,0xc1,0xbe,0xe2,0x2e,0x40,0x9f,0x96,0xe9,0x3d,0x7e,0x11,0x73,0x93,
        0x17,0x2a,0xae,0x2d,0x8a,0x57,0x1e,0x03,0xac,0x9c,0x9e,0xb7,0x6f,0xac,
        0x45,0xaf,0x8e,0x51,0x30,0xc8,0x1c,0x46,0xa3,0x5c,0xe4,0x11 };
    static const uint8_t T0[16]  = { 0xbb,0x1d,0x69,0x29,0xe9,0x59,0x37,0x28,
                                     0x7f,0xa3,0x7d,0x12,0x9b,0x75,0x67,0x46 };
    static const uint8_t T16[16] = { 0x07,0x0a,0x16,0xb4,0x6b,0x4d,0x41,0x44,
                                     0xf7,0x9b,0xdd,0x9d,0xd0,0x4a,0x28,0x7c };
    static const uint8_t T40[16] = { 0xdf,0xa6,0x67,0x47,0xde,0x9a,0xe6,0x30,
                                     0x30,0xca,0x32,0x61,0x14,0x97,0xc8,0x27 };
    struct vwifi_aes128 aes;
    uint8_t mac[16];

    vwifi_aes128_key_expand(K, &aes);
    vwifi_aes128_cmac(&aes, M, 0, mac);  assert(!memcmp(mac, T0, 16));
    vwifi_aes128_cmac(&aes, M, 16, mac); assert(!memcmp(mac, T16, 16));
    vwifi_aes128_cmac(&aes, M, 40, mac); assert(!memcmp(mac, T40, 16));
    printf("  AES-CMAC RFC 4493 vectors: PASS\n");
}

static void test_exchange(void)
{
    uint16_t len;
    const uint8_t *f;
    const struct vwifi_sae_ev *ev;
    uint8_t b[6], a[64];

    fresh();
    assert(sae_connect() == 0);
    assert(sae_event(VWIFI_SAE_EV_COMMIT_NEEDED));
    assert(last_tx_frame(&len) == NULL);        /* silent until told */

    assert(sae_send(1, 0, 98) == 0);
    f = last_tx_frame(&len);
    assert(f && len == 24 + 6 + 98 && f[0] == 0xB0);
    assert(f[24] == 3 && f[26] == 1 && f[28] == 0 && f[30] == 0xA7);

    ap_auth(2, 0, 34);                          /* out of order */
    assert(!sae_event(VWIFI_SAE_EV_CONFIRM_RX));
    ap_auth(1, 76, 34);                         /* token wanted: relayed */
    ev = sae_event(VWIFI_SAE_EV_COMMIT_RX);
    assert(ev && ev->frame_len == 24 + 6 + 34);
    assert(((const uint8_t *)(ev + 1))[28] == 76);

    fresh();
    assert(sae_send(1, 0, 130) == 0); ap_auth(1, 0, 98);
    assert(sae_event(VWIFI_SAE_EV_COMMIT_RX));
    assert(sae_send(2, 0, 34) == 0);  ap_auth(2, 0, 34);
    assert(sae_event(VWIFI_SAE_EV_CONFIRM_RX));
    assert(!find_event(VWIFI_EV_ASSOC_RESULT));

    assert(sae_send(0, 0, 0) == 0);             /* accepted */
    f = last_tx_frame(&len);
    assert(f && f[0] == 0x00);
    {
        bool rsn = false;
        for (uint16_t o = 28; o + 2 <= len; o = (uint16_t)(o + 2 + f[o + 1])) {
            if (f[o] != 48) continue;
            rsn = true;
            assert(f[o + 19] == 8);             /* AKM: SAE */
            assert(f[o + 20] == 0x80);          /* MFPC */
        }
        assert(rsn);
    }
    put16(b, 0x0431); put16(b + 2, 0); put16(b + 4, 0xC001);
    medium_rx(a, ap_mgmt(a, 1, STA_MAC, b, 6));
    assert(find_event(VWIFI_EV_ASSOC_RESULT));
    fresh();
    struct vwifi_disconnect_req dr = { .reason_code = 3 };
    assert(ctrl_send(VWIFI_OP_DISCONNECT, &dr, sizeof(dr)) == 0);
    printf("  commit, token request, confirm, association with MFPC: PASS\n");
}

static void test_retries(void)
{
    uint16_t len;

    fresh();
    assert(sae_connect() == 0 && sae_send(1, 0, 98) == 0);
    mock_backend_clear_events(g_mock);
    expire(); assert(last_tx_frame(&len));      /* commit again */
    mock_backend_clear_events(g_mock);
    expire(); assert(last_tx_frame(&len));
    fresh();
    expire();
    assert(sae_event(VWIFI_SAE_EV_ERROR));
    assert(find_event(VWIFI_EV_ASSOC_RESULT));

    fresh();
    assert(sae_connect() == 0 && sae_send(1, 0, 98) == 0);
    ap_auth(1, 0, 98);
    assert(sae_send(2, 0, 34) == 0);
    for (int i = 0; i < 2; i++) {
        fresh();
        expire();
        assert(sae_event(VWIFI_SAE_EV_CONFIRM_RESEND));
        assert(sae_send(2, 0, 34) == 0);
    }
    fresh();
    expire();
    assert(sae_event(VWIFI_SAE_EV_ERROR));

    fresh();                                    /* supplicant refuses */
    assert(sae_connect() == 0);
    assert(sae_send(0, 15, 0) == 0);
    assert(find_event(VWIFI_EV_ASSOC_RESULT));
    assert(sae_send(1, 0, 98) == -22);          /* exchange is over */
    printf("  retransmission, bounded, and refusal: PASS\n");
}

static void test_mfp(void)
{
    struct vwifi_aes128 ptk, igtk;
    uint8_t f[128], out[4096], why[2];
    uint8_t pn[6] = { 0,0,0,0,0,9 };
    uint16_t len;
    int n;

    vwifi_aes128_key_expand(PTK, &ptk);
    vwifi_aes128_key_expand(IGTK, &igtk);
    put16(why, 3);

    /* Forged deauths, unicast and broadcast */
    full_connect();
    medium_rx(f, ap_mgmt(f, 12, STA_MAC, why, 2));
    medium_rx(f, ap_mgmt(f, 12, BCAST, why, 2));
    n = vwifi_bip_protect(&igtk, f, ap_mgmt(f, 12, BCAST, why, 2), pn, 4,
                          sizeof(f));
    f[n - 1] ^= 1;
    medium_rx(f, (uint16_t)n);
    assert(!find_event(VWIFI_EV_DISCONNECTED));
    printf("  forged deauths ignored: PASS\n");

    /* SA Query from the AP gets a protected answer, once */
    {
        static const uint8_t q[4] = { 8, 0, 0x34, 0x12 };
        n = vwifi_ccmp_encrypt(&ptk, f, ap_mgmt(f, 13, STA_MAC, q, 4), pn, 0,
                               sizeof(f));
        mock_backend_clear_events(g_mock);
        medium_rx(f, (uint16_t)n);
        assert(decrypt_tx(out) == 28);
        assert(out[24] == 8 && out[25] == 1 && out[26] == 0x34);
        mock_backend_clear_events(g_mock);
        medium_rx(f, (uint16_t)n);              /* replay */
        assert(last_tx_frame(&len) == NULL);
    }
    printf("  SA Query answered under protection, replay dropped: PASS\n");

    /* Reason 7 makes us ask; an answer keeps the link */
    put16(why, 7);
    medium_rx(f, ap_mgmt(f, 12, STA_MAC, why, 2));
    assert(decrypt_tx(out) == 28 && out[24] == 8 && out[25] == 0);
    {
        uint8_t a[4] = { 8, 1, out[26], out[27] };
        pn[5]++;
        n = vwifi_ccmp_encrypt(&ptk, f, ap_mgmt(f, 13, STA_MAC, a, 4), pn, 0,
                               sizeof(f));
        medium_rx(f, (uint16_t)n);
    }
    assert(!mock_backend_timer_armed(g_mock));
    /* ...and silence ends it */
    medium_rx(f, ap_mgmt(f, 12, STA_MAC, why, 2));
    for (int i = 0; i < 5; i++) {
        assert(!find_event(VWIFI_EV_DISCONNECTED));
        expire();
    }
    assert(find_event(VWIFI_EV_DISCONNECTED));
    printf("  SA Query of a doubtful AP, answered and unanswered: PASS\n");

    /* Genuine deauths are obeyed */
    full_connect();
    n = vwifi_ccmp_encrypt(&ptk, f, ap_mgmt(f, 12, STA_MAC, why, 2), pn, 0,
                           sizeof(f));
    medium_rx(f, (uint16_t)n);
    assert(find_event(VWIFI_EV_DISCONNECTED));
    full_connect();
    n = vwifi_bip_protect(&igtk, f, ap_mgmt(f, 12, BCAST, why, 2), pn, 4,
                          sizeof(f));
    medium_rx(f, (uint16_t)n);
    assert(find_event(VWIFI_EV_DISCONNECTED));
    printf("  protected unicast and broadcast deauth obeyed: PASS\n");

    /* Our own deauth goes out protected */
    full_connect();
    {
        struct vwifi_disconnect_req dr = { .reason_code = 3 };
        assert(ctrl_send(VWIFI_OP_DISCONNECT, &dr, sizeof(dr)) == 0);
        assert(decrypt_tx(out) == 26 && out[0] == 0xC0 && out[24] == 3);
    }
    printf("  our deauth is protected: PASS\n");
}

/* Connect as 802.1X to an AP whose beacon offers `akms`; returns the AKM
 * suite and RSN capability byte of our association request. */
static uint16_t g_akm = VWIFI_AKM_8021X;
static uint16_t g_cipher = VWIFI_CIPHER_CCMP128;
static bool     g_stay;             /* leave the association standing */

static uint8_t assoc_akm(const uint8_t *akms, uint8_t n, uint8_t cap,
                         uint8_t *cap_out)
{
    uint8_t f[256], b[6], body[128];
    struct vwifi_connect_req cr;
    struct vwifi_disconnect_req dr = { .reason_code = 3 };
    uint16_t len = 12;
    const uint8_t *t;

    memset(body, 0, sizeof(body));
    put16(body + 8, 100); put16(body + 10, 0x0431);
    body[len++] = 0; body[len++] = 3; memcpy(body + len, "ent", 3); len += 3;
    body[len++] = 48; body[len++] = (uint8_t)(16 + 4 * n);
    put16(body + len, 1); len += 2;
    memcpy(body + len, "\x00\x0F\xAC\x04\x01\x00\x00\x0F\xAC\x04", 10); len += 10;
    put16(body + len, n); len += 2;
    for (int i = 0; i < n; i++) {
        memcpy(body + len, "\x00\x0F\xAC", 3); body[len + 3] = akms[i]; len += 4;
    }
    put16(body + len, cap); len += 2;
    medium_rx(f, ap_mgmt(f, 8, BCAST, body, len));

    fresh();
    memset(&cr, 0, sizeof(cr));
    memcpy(cr.bssid, AP_MAC, 6);
    cr.ssid_len = 3; memcpy(cr.ssid, "ent", 3);
    cr.channel_freq = 2437;
    cr.akm_suite = g_akm;
    cr.flags = VWIFI_CONNECT_F_MFP;
    cr.cipher_pairwise = cr.cipher_group = g_cipher;
    assert(ctrl_send(VWIFI_OP_CONNECT, &cr, sizeof(cr)) == 0);
    put16(b, 0); put16(b + 2, 2); put16(b + 4, 0);
    medium_rx(f, ap_mgmt(f, 11, STA_MAC, b, 6));
    t = last_tx_frame(&len);
    assert(t && t[0] == 0x00);
    for (uint16_t o = 28; o + 2 <= len; o = (uint16_t)(o + 2 + t[o + 1])) {
        if (t[o] == 48) {
            uint8_t akm = t[o + 19];
            *cap_out = t[o + 20];
            if (g_stay) {
                assert(t[o + 1] == 26 && t[o + 7] == 9 && t[o + 13] == 9);
                assert(t[o + 27] == 12);        /* BIP-GMAC-256 */
                put16(b, 0x0431); put16(b + 2, 0); put16(b + 4, 0xC001);
                medium_rx(f, ap_mgmt(f, 1, STA_MAC, b, 6));
                return akm;
            }
            assert(ctrl_send(VWIFI_OP_DISCONNECT, &dr, sizeof(dr)) == 0);
            fresh();
            return akm;
        }
    }
    assert(!"no RSN element");
    return 0;
}

static void test_akm_choice(void)
{
    static const uint8_t old[] = { 1 }, both[] = { 1, 5 }, new[] = { 5 };
    uint8_t cap;

    assert(assoc_akm(old, 1, 0, &cap) == 1 && cap == 0);
    assert(assoc_akm(both, 2, 0x80, &cap) == 1 && cap == 0x80);
    assert(assoc_akm(new, 1, 0xC0, &cap) == 5 && cap == 0x80);
    printf("  802.1X suite and MFP follow the AP's offer: PASS\n");
}

/* WPA3-Enterprise 192-bit: suite 12, GCMP-256, BIP-GMAC-256. */
static void test_192(void)
{
    static const uint8_t suite[] = { 12 };
    struct vwifi_gcm256 ptk, igtk;
    struct vwifi_key k;
    uint8_t f[128], out[4096], why[2], cap;
    uint8_t pn[6] = { 0,0,0,0,0,9 };
    uint16_t len;
    const uint8_t *t;
    int n;

    g_akm = VWIFI_AKM_8021X_192;
    g_cipher = VWIFI_CIPHER_GCMP256;
    g_stay = true;
    put16(why, 3);

    for (int round = 0; round < 3; round++) {
        assert(assoc_akm(suite, 1, 0xC0, &cap) == 12 && cap == 0x80);
        fresh();
        memset(&k, 0, sizeof(k));
        k.key_len = 32;
        memset(k.key, 0x31, 32);
        k.id.pairwise = 1; k.cipher = VWIFI_CIPHER_GCMP256;
        assert(ctrl_send(VWIFI_OP_SET_KEY, &k, sizeof(k)) == 0);
        vwifi_gcm256_init(k.key, &ptk);
        memset(k.key, 0x32, 32);
        k.id.pairwise = 0; k.id.key_idx = 4;
        k.cipher = VWIFI_CIPHER_BIP_GMAC256;
        assert(ctrl_send(VWIFI_OP_SET_KEY, &k, sizeof(k)) == 0);
        vwifi_gcm256_init(k.key, &igtk);
        fresh();

        if (round == 0) {                       /* our deauth */
            struct vwifi_disconnect_req dr = { .reason_code = 3 };

            assert(ctrl_send(VWIFI_OP_DISCONNECT, &dr, sizeof(dr)) == 0);
            t = last_tx_frame(&len);
            assert(t && (t[1] & 0x40) && len == 24 + 8 + 2 + 16);
            memcpy(out, t, len);
            assert(vwifi_gcmp_decrypt(&ptk, out, len, NULL, NULL) == 26);
            assert(out[24] == 3);
        } else if (round == 1) {                /* the AP's, unicast */
            n = vwifi_gcmp_encrypt(&ptk, f, ap_mgmt(f, 12, STA_MAC, why, 2),
                                   pn, 0, sizeof(f));
            f[n - 1] ^= 1; medium_rx(f, (uint16_t)n);
            assert(!find_event(VWIFI_EV_DISCONNECTED));
            f[n - 1] ^= 1; medium_rx(f, (uint16_t)n);
            assert(find_event(VWIFI_EV_DISCONNECTED));
        } else {                                /* and broadcast */
            n = vwifi_bip_gmac_protect(&igtk, f,
                                       ap_mgmt(f, 12, BCAST, why, 2), pn, 4,
                                       sizeof(f));
            f[n - 1] ^= 1; medium_rx(f, (uint16_t)n);
            assert(!find_event(VWIFI_EV_DISCONNECTED));
            f[n - 1] ^= 1; medium_rx(f, (uint16_t)n);
            assert(find_event(VWIFI_EV_DISCONNECTED));
        }
        fresh();
    }
    printf("  192-bit mode: RSN element, GCMP-256, BIP-GMAC-256: PASS\n");
}

int main(void)
{
    g_mock = mock_backend_new(4 * 1024 * 1024, 512);
    mock_backend_set_quiet(g_mock, true);
    g_ram = mock_backend_ram_base(g_mock);
    g_ram_va = mock_backend_ram(g_mock);

    g_dev = malloc(vwifi_dev_sizeof());
    vwifi_dev_init(g_dev, mock_backend_ops_get(), g_mock, "sae-test", false, STA_MAC);
    vwifi_medium_link_event(g_dev, true);

    struct { uint32_t lo, hi, sz; uint64_t base; } r[] = {
        { VWIFI_REG_CTRL_REQ_RING_BASE_LO, VWIFI_REG_CTRL_REQ_RING_BASE_HI,
          VWIFI_REG_CTRL_REQ_RING_SIZE, g_ram + CTRL_REQ_OFFSET },
        { VWIFI_REG_CTRL_RSP_RING_BASE_LO, VWIFI_REG_CTRL_RSP_RING_BASE_HI,
          VWIFI_REG_CTRL_RSP_RING_SIZE, g_ram + CTRL_RSP_OFFSET },
        { VWIFI_REG_TX_RING_BASE_LO, VWIFI_REG_TX_RING_BASE_HI,
          VWIFI_REG_TX_RING_SIZE, g_ram + TX_OFFSET },
        { VWIFI_REG_RX_RING_BASE_LO, VWIFI_REG_RX_RING_BASE_HI,
          VWIFI_REG_RX_RING_SIZE, g_ram + RX_OFFSET },
    };
    for (int i = 0; i < 4; i++) {
        wreg(r[i].lo, (uint32_t)(r[i].base & 0xFFFFFFFF));
        wreg(r[i].hi, (uint32_t)(r[i].base >> 32));
        wreg(r[i].sz, RING_ENTRIES);
    }
    for (int i = 0; i < RING_ENTRIES; i++) {
        struct vwifi_rx_desc *d =
            (struct vwifi_rx_desc *)(g_ram_va + RX_OFFSET + i * sizeof(*d));
        memset(d, 0, sizeof(*d));
        d->frame_addr = g_ram + RX_BUFFER_OFFSET + (uint64_t)i * RX_BUFSZ;
        d->buffer_len = RX_BUFSZ;
        d->flags      = VWIFI_DESC_F_OWN;
    }
    arm_all_rsp_slots();
    wreg(VWIFI_REG_CTRL, VWIFI_CTRL_ENABLE | VWIFI_CTRL_IRQ_ENABLE);

    struct vwifi_op_mode om = { .mode = VWIFI_MODE_STA };
    assert(ctrl_send(VWIFI_OP_SET_OP_MODE, &om, sizeof(om)) == 0);
    arm_all_rsp_slots();


    test_cmac();
    test_exchange();
    test_retries();
    test_mfp();
    test_akm_choice();
    test_192();
    printf("sae: PASS\n");
    return 0;
}
