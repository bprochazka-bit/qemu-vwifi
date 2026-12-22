/*
 * vwifi-mt76 — an emulated MediaTek MT7612U USB Wi-Fi adapter on the vwifi
 * medium.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Like vwifi-ath9k (an AR9285 for the stock ath9k driver), this device is
 * meant to be indistinguishable from the real chip to the drivers that
 * already exist for it: Linux's mt76x2u, and MediaTek's Windows driver. It
 * enumerates as 0e8d:7612 with the real card's descriptors, answers the
 * vendor register protocol from a register file seeded with a real card's
 * power-on values (vwifi_mt76_seed.h, generated from a usbmon trace), takes
 * the ROM patch and firmware download without running them, acknowledges
 * MCU commands the way the firmware does, and moves 802.11 frames between
 * the guest and a vwifi-medium hub.
 *
 * USB interface (order matters: mt76u assigns endpoints in descriptor order)
 *   IN  0x84  RX frames            (mt76u in_ep[0], MT_EP_IN_PKT_RX)
 *   IN  0x85  MCU responses        (in_ep[1], MT_EP_IN_CMD_RESP)
 *   OUT 0x08  MCU commands + firmware download (out_ep[0], INBAND_CMD)
 *   OUT 0x04..0x07  TX queues BE, BK, VI, VO
 *   OUT 0x09  TX queue HCCA (management)
 *
 * Control (vendor) requests, register address = wValue << 16 | wIndex:
 *   0x01 DEV_MODE     wValue 1 = MCU reset, 0x12 = start firmware (IVB)
 *   0x02 WRITE / 0x42 WRITE_FCE   16-bit write of wValue at wIndex
 *   0x06 MULTI_WRITE  data = N little-endian words from addr
 *   0x07 MULTI_READ   N words from addr
 *   0x09 READ_EEPROM  from the EEPROM image
 *   0x46/0x47 WRITE_CFG / READ_CFG  the separate USB/CFG register space
 *   class 0x01 with data: ROM patch "enable" / WMT reset
 *
 * Bulk formats (from mt76x02_usb_core.c / usb.c / mt76x02_mac.h):
 *   TX:   [TXINFO u32: len 15:0, QSEL, DPORT, TYPE][TXWI 20 B][frame,
 *         2-byte pad after a header whose length % 4 != 0][pad to 4][4 zero]
 *   MCU:  [TXINFO u32: len, seq 19:16, cmd 26:20, port 29:27, type][payload]
 *   resp: [RXFCE u32][payload][RXFCE u32]
 *   RX:   [DMA hdr u32: len 15:0][RXWI 32 B][frame (no FCS)][pad][FCE u32]
 *
 * Every unicast frame the guest sends is reported as ACKed (as vwifi-ath9k
 * does): the medium's propagation model is where loss lives.
 *
 * Usage:
 *   -chardev socket,id=wm,path=/run/vwifi/foo.sock
 *   -device vwifi-mt76,chardev=wm,node_id=vm-a[,macaddr=xx:..][,trace=on]
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/bswap.h"
#include "qom/object.h"
#include "chardev/char-fe.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/usb/usb.h"
#include "migration/vmstate.h"
#include "crypto/aes.h"
#include "../../usb/desc.h"

#include "vwifi.h"
#include "vwifi_ba.h"
#include "vwifi_link.h"
#include "vwifi_mt76_seed.h"
#ifdef CONFIG_GNUTLS
#define VWIFI_CCM_GNUTLS 1          /* AES-CCM through GnuTLS (AES-NI) */
#endif
#include "vwifi_ath9k_crypto.h"     /* the AES-CCM transform, shared */

#define TYPE_VWIFI_MT76 "vwifi-mt76"
OBJECT_DECLARE_SIMPLE_TYPE(VwifiMt76State, VWIFI_MT76)

/* ------------------------------------------------------------------ */
/*  Registers the model gives meaning to (mt76x02_regs.h & friends)   */
/* ------------------------------------------------------------------ */
#define REG_ASIC_VERSION        0x0000
#define REG_WPDMA_GLO_CFG       0x0208
#define   WPDMA_TX_BUSY         BIT(1)
#define   WPDMA_RX_BUSY         BIT(3)
#define REG_EFUSE_CTRL          0x0024
/* The hardware null frame. The Windows driver writes a TXWI and a
 * null-data frame into the MAC's SRAM at HW_NULL_BASE and sets the kick
 * bit in PBF_CTRL; the chip sends it. That is how it tells the AP it is
 * going to sleep (PM=1) before a scan and awake again (PM=0) after. Linux
 * sends its nullfuncs through the TX path and never touches 0x0410. */
#define REG_PBF_CTRL            0x0410
#define PBF_CTRL_NULL_KICK      BIT(1)
#define HW_NULL_BASE            0xb780
#define HW_NULL_SIZE            0x80         /* TXWI + frame */
#define   EFUSE_KICK            BIT(30)
#define   EFUSE_AOUT            0x3f
#define REG_EFUSE_DATA(n)       (0x0028 + (n) * 4)
#define CFG_MCU_STATE           0x0230     /* CFG view of the MCU: bit 0 = running */
#define CFG_FCE_DMA_LEN         0x0234     /* CFG space: Windows' firmware path */
#define   FCE_DMA_DONE          0xc0000000u
#define REG_FCE_DMA_ADDR        0x0230
#define REG_FCE_DMA_LEN         0x0234
#define REG_MCU_CLOCK_CTL       0x0708
#define REG_MCU_COM_REG0        0x0730
#define REG_MAC_CSR0            0x1000
#define REG_MAC_SYS_CTRL        0x1004
#define   MAC_SYS_ENABLE_TX     BIT(2)
#define   MAC_SYS_ENABLE_RX     BIT(3)
#define REG_MAC_ADDR_DW0        0x1008
#define REG_MAC_ADDR_DW1        0x100c
#define REG_MAC_BSSID_DW0       0x1010
#define REG_MAC_BSSID_DW1       0x1014
#define REG_BCN_OFFSET(n)       (0x041c + (n) * 4)
#define REG_BCN_BYPASS_MASK     0x108c
#define REG_BEACON_TIME_CFG     0x1114
#define   BTC_INTVAL            0xffff     /* 1/16 TU */
#define   BTC_TIMER_EN          BIT(16)
#define   BTC_TBTT_EN           BIT(19)
#define   BTC_BEACON_TX         BIT(20)
#define REG_TSF_TIMER_DW0       0x111c
#define REG_TSF_TIMER_DW1       0x1120
#define REG_TBTT_TIMER          0x1124     /* time to TBTT, 32 us units */
#define REG_BEACON_BASE         0xc000
#define BCN_SLOTS               8
#define TXWI_FLAGS_TS           BIT(3)
#define TXWI_FLAGS_AMPDU        BIT(4)      /* sent within an A-MPDU (BA session) */
#define TXWI_ACK_NSEQ           BIT(1)
#define REG_CH_IDLE             0x1130
#define REG_CH_BUSY             0x1134
#define REG_CH_EXT_BUSY         0x1138
#define REG_ED_CCA_TIMER        0x1140
#define REG_RX_FILTR_CFG        0x1400
#define   RXF_CRC_ERR           BIT(0)
#define   RXF_PROMISC           BIT(2)
#define   RXF_OTHER_BSS         BIT(3)
#define   RXF_MCAST             BIT(5)
#define   RXF_BCAST             BIT(6)
#define   RXF_ACK               BIT(10)
#define   RXF_CTS               BIT(11)
#define   RXF_RTS               BIT(12)
#define   RXF_PSPOLL            BIT(13)
#define   RXF_BA                BIT(14)
#define   RXF_BAR               BIT(15)
#define   RXF_CTRL_RSV          BIT(16)
#define REG_MIB_FIRST           0x1700
#define REG_MIB_LAST            0x177c
#define REG_TX_RTY_CFG          0x134c      /* retry limits: short [7:0], long [15:8] */
#define REG_TX_STAT_FIFO        0x1718
#define REG_TX_STAT_FIFO_EXT    0x1798
#define REG_WCID_ADDR_BASE      0x1800
#define REG_MAC_APC_BSSID_L(n)  (0x1090 + (n) * 8)

/* Key tables (mt76x02_regs.h) */
#define REG_WCID_KEY(n)         (0x8000 + (n) * 32)
#define REG_WCID_IV(n)          (0xa000 + (n) * 8)
#define REG_WCID_ATTR(n)        (0xa800 + (n) * 4)
#define REG_SKEY(b, i)          (((b) & 8) ? 0xb400 + (4 * ((b) & 7) + (i)) * 32 \
                                           : 0xac00 + (4 * (b) + (i)) * 32)
#define REG_SKEY_MODE(b)        (((b) & 8) ? 0xb3f0 + ((((b) & 7) / 2) << 2) \
                                           : 0xb000 + (((b) / 2) << 2))
#define CIPHER_CCMP             4
#define TXINFO_WIV              BIT(24)
#define RXINFO_DECRYPT          BIT(16)
#define RXINFO_PN_LEN(n)        ((uint32_t)(n) << 19)

#define MAC_SPACE               0x10000      /* word-addressed MAC/BBP/SRAM */
#define CFG_SPACE               0x10000

/* MCU message fields */
#define MCU_LEN(x)      ((x) & 0xffff)
#define MCU_SEQ(x)      (((x) >> 16) & 0xf)
#define MCU_CMD(x)      (((x) >> 20) & 0x7f)
#define MCU_PORT(x)     (((x) >> 27) & 0x7)
#define CMD_FUN_SET_OP          1
#define CMD_BURST_WRITE         8
#define CMD_READ_MODIFY_WRITE   9
#define CMD_RANDOM_READ         10
#define CMD_RANDOM_WRITE        12
#define CMD_SWITCH_CHANNEL_OP   30

/* RXWI */
#define RXINFO_BA               BIT(0)      /* under a Block Ack agreement */
#define RXINFO_DATA             BIT(1)
#define RXINFO_NULL             BIT(2)
#define RXINFO_UNICAST          BIT(4)
#define RXINFO_MULTICAST        BIT(5)
#define RXINFO_BROADCAST        BIT(6)
#define RXINFO_MYBSS            BIT(7)
#define RXINFO_RSSI             BIT(13)     /* RSSI valid: last subframe or MPDU */
#define RXINFO_AMPDU            BIT(15)
#define RXINFO_PROBE_RESP       BIT(24)
#define RXINFO_BEACON           BIT(25)

/* PHY types in TXWI/RXWI rate words (bits 15:13) */
#define PHY_CCK                 0
#define PHY_OFDM                1
#define PHY_HT                  2
#define PHY_HT_GF               3
#define PHY_VHT                 4

#define EP_RX       4           /* IN  0x84 */
#define EP_RESP     5           /* IN  0x85 */
#define EP_CMD      8           /* OUT 0x08 */

#define QLEN        256
#define TXS_LEN     256         /* ring; rate-only statuses use 64 of it */
#define TXS_RATE_MAX 64
#define RX_MSG_MAX  (4 + 32 + VWIFI_MAX_FRAME_SIZE + 4 + 4)
/* What the hub sent and the guest has not yet had room for. Messages are
 * taken from it only while the RX queue has more than RXQ_HEADROOM slots
 * free (kept for MCU answers and statuses), so a burst the guest is slow
 * to read waits here instead of being dropped; ~130 ms of a full-rate
 * downlink. Only when it is full does the device stop reading the socket,
 * and the hub then drops for this peer (its tx_drop). The kernel caps the
 * socket buffers at net.core.wmem_max (208 KiB by default), so the hub's
 * own 1 MiB request is not what it gets. */
#define MRX_SIZE    (4 * 1024 * 1024)
#define RXQ_HEADROOM 32

typedef struct Mt76Queue {
    uint8_t  *buf[QLEN];
    uint16_t  len[QLEN];
    uint32_t  head, tail, off;
    uint64_t  dropped;
    int64_t   t_in[QLEN];       /* when queued, us (QEMU_CLOCK_REALTIME) */
    /* How long messages waited for the host to read them: a guest driver that
     * posts its IN transfers late shows here, not in the hub's numbers. */
    uint64_t  wait_us, wait_n, wait_max_us, depth_max;
    uint64_t  wait_hist[5];     /* <1 ms, <10, <50, <200, more */
} Mt76Queue;

struct VwifiMt76State {
    USBDevice parent_obj;

    /* properties */
    CharFrontend chr;
    char     *node_id;
    char     *macaddr;
    bool      trace;

    uint8_t   mac[6];
    uint32_t *regs;                 /* MAC space, MAC_SPACE bytes */
    uint32_t *cfg;                  /* CFG space */
    GHashTable *far_regs;           /* anything above MAC_SPACE */
    uint8_t   eeprom[sizeof(mt76_seed_eeprom)];

    /* MCU */
    bool      fw_running;
    bool      resp_on_rx;               /* answers on EP 0x84 until Q_SELECT */
    bool      fw_chunk_expected;

    /* toward the host */
    USBEndpoint *ep_rx_in, *ep_resp_in;
    Mt76Queue rxq, respq;

    /* TX status FIFO (MT_TX_STAT_FIFO / _EXT) */
    uint32_t  txs[TXS_LEN][2];
    uint32_t  txs_head, txs_tail;
    bool      txs_ext_empty;            /* last FIFO_EXT read found it empty */
    bool      txs_read;                 /* the driver reads the FIFO (Windows: no) */

    /* beacon engine */
    QEMUTimer *bcn_timer;
    uint16_t  seq;                      /* hardware sequence numbers (NSEQ) */
    uint64_t  beacons;

    /* radio */
    uint8_t   chan, bw, ext_chan;
    uint16_t  freq, chan_flags;
    int64_t   ch_last_ns;           /* channel-time counters */

    /* medium */
    bool      medium_connected;
    uint8_t  *mrx;
    uint32_t  mrx_used;         /* bytes in mrx: unprocessed from mrx_head */
    uint32_t  mrx_head;

    /* A-MPDU being gathered: frames the driver marked for aggregation
     * (TXWI AMPDU flag) to one receiver, TID and rate, sent together
     * when the window is full, the next frame does not belong, or the
     * current burst of USB transfers is over (agg_bh). */
    struct {
        uint8_t  ra[6];
        uint8_t  tid;
        uint8_t  rate_code;
        uint16_t rate;              /* TXWI rate word, for the airtime */
        unsigned win;               /* BA window from the TXWI */
        unsigned n;
        size_t   bytes;
        size_t   retry_bytes;       /* subframes sent again, for the airtime */
        uint8_t *frame[VWIFI_BA_WIN];
        uint16_t len[VWIFI_BA_WIN];
        bool     delivered;         /* its receiver's attempts were drawn */
    } agg;
    QEMUBH   *agg_bh;
    QEMUTimer *agg_timer;
    int64_t   air_busy_until;       /* ns: the last aggregate's airtime ends */
    bool      airtime;              /* property "airtime" (default on) */
    int64_t   air_free;             /* ns: what has been booked on air ends */
    QEMUTimer *air_timer;           /* wakes the NAKed data endpoints */
    uint32_t  air_naked;            /* those endpoints */
    uint64_t  air_ns;               /* airtime booked, total */
    uint64_t  air_waits;            /* times the driver was held back */
    uint64_t  air_reports;          /* the hub's channel clock, received */
    uint16_t  agg_ref;              /* reference of the last aggregate sent */
    struct vwifi_ba_rx ba_rx;       /* Block Ack recipient (BlockAck responses) */

    /* stats */
    uint64_t  tx_frames, rx_frames, rx_filtered, cmds;
    uint64_t  tx_encrypted, rx_decrypted, rx_mic_fail;
    uint64_t  tx_packed;        /* frames after the first in a bulk transfer */
    uint64_t  tx_hw_null;       /* frames sent from the hardware null template */
    uint64_t  rx_paused;        /* medium reads stopped: backlog full */
    uint64_t  rx_backlog_max;   /* bytes waiting in mrx, high-water mark */
    QEMUBH   *resume_bh;        /* resumes the medium once the guest read */
    bool      draining;
    bool      rx_paused_now;
    VwifiCcmCache ccm;          /* CCMP keys, schedules expanded once */
    uint64_t  tx_unsent;                /* frames handed to us but not sent */
    uint64_t  tx_ampdu;                 /* frames sent as A-MPDU subframes */
    uint64_t  tx_ampdu_aggs;            /* A-MPDUs sent */
    uint64_t  rx_ampdu;                 /* A-MPDU subframes received */
    uint64_t  txs_lost;                 /* rate-only TX statuses dropped */
    uint64_t  txs_held_lost;            /* held-skb TX statuses dropped (ring full) */

    /* Retries (abi/vwifi_link.h): the hub's last link report and what the
     * attempts drawn against it came to. */
    bool      model_retries;            /* property "retries" (default on) */
    struct vwifi_links links;
    uint64_t  tx_modelled;              /* frames whose attempts were drawn */
    uint64_t  tx_retries;               /* extra attempts among them */
    uint64_t  tx_failed;                /* ... and frames that never got through */
};

#define TRACE(s, fmt, ...) do { \
    if ((s)->trace) qemu_log("%.6f vwifi-mt76: " fmt "\n", \
                             g_get_real_time() / 1e6, ## __VA_ARGS__); \
} while (0)

/* ------------------------------------------------------------------ */
/*  Descriptors — the real card's                                     */
/* ------------------------------------------------------------------ */
enum { STR_MANUFACTURER = 2, STR_PRODUCT, STR_SERIALNUMBER };

static const USBDescStrings desc_strings = {
    [STR_MANUFACTURER] = "MediaTek Inc.",
    [STR_PRODUCT]      = "Wireless",
    [STR_SERIALNUMBER] = "000000000",
};

#define BULK(addr, mps) { .bEndpointAddress = (addr), \
                          .bmAttributes = USB_ENDPOINT_XFER_BULK, \
                          .wMaxPacketSize = (mps) }
#define MT76_IFACE(mps) {                                       \
    .bInterfaceNumber   = 0,                                    \
    .bNumEndpoints      = 8,                                    \
    .bInterfaceClass    = 0xff,                                 \
    .bInterfaceSubClass = 0xff,                                 \
    .bInterfaceProtocol = 0xff,                                 \
    .eps = (USBDescEndpoint[]) {                                \
        BULK(USB_DIR_IN | 4, mps), BULK(USB_DIR_IN | 5, mps),   \
        BULK(USB_DIR_OUT | 8, mps), BULK(USB_DIR_OUT | 4, mps), \
        BULK(USB_DIR_OUT | 5, mps), BULK(USB_DIR_OUT | 6, mps), \
        BULK(USB_DIR_OUT | 7, mps), BULK(USB_DIR_OUT | 9, mps), \
    },                                                          \
}

static const USBDescIface iface_full = MT76_IFACE(64);
static const USBDescIface iface_high = MT76_IFACE(512);

static const USBDescDevice desc_device_full = {
    .bcdUSB = 0x0200, .bMaxPacketSize0 = 64, .bNumConfigurations = 1,
    .confs = (USBDescConfig[]) { {
        .bNumInterfaces = 1, .bConfigurationValue = 1,
        .bmAttributes = USB_CFG_ATT_ONE | USB_CFG_ATT_WAKEUP, .bMaxPower = 250,
        .nif = 1, .ifs = &iface_full,
    } },
};

static const USBDescDevice desc_device_high = {
    .bcdUSB = 0x0200, .bMaxPacketSize0 = 64, .bNumConfigurations = 1,
    .confs = (USBDescConfig[]) { {
        .bNumInterfaces = 1, .bConfigurationValue = 1,
        .bmAttributes = USB_CFG_ATT_ONE | USB_CFG_ATT_WAKEUP, .bMaxPower = 250,
        .nif = 1, .ifs = &iface_high,
    } },
};

static const USBDesc desc_mt76 = {
    .id = {
        .idVendor = 0x0e8d, .idProduct = 0x7612, .bcdDevice = 0x0100,
        .iManufacturer = STR_MANUFACTURER, .iProduct = STR_PRODUCT,
        .iSerialNumber = STR_SERIALNUMBER,
    },
    .full = &desc_device_full,
    .high = &desc_device_high,
    .str  = desc_strings,
};

/* ------------------------------------------------------------------ */
/*  Queues toward the host                                            */
/* ------------------------------------------------------------------ */
static void q_reset(Mt76Queue *q)
{
    while (q->head != q->tail) {
        g_free(q->buf[q->head % QLEN]);
        q->buf[q->head % QLEN] = NULL;
        q->head++;
    }
    q->head = q->tail = q->off = 0;
}

static void q_push(VwifiMt76State *s, Mt76Queue *q, USBEndpoint *ep,
                   uint8_t *msg, size_t len)
{
    if (q->tail - q->head >= QLEN) {
        if (!q->dropped++) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "vwifi-mt76: host is not reading, dropping\n");
        }
        g_free(msg);
        return;
    }
    q->buf[q->tail % QLEN] = msg;
    q->len[q->tail % QLEN] = (uint16_t)len;
    q->t_in[q->tail % QLEN] = qemu_clock_get_us(QEMU_CLOCK_REALTIME);
    q->tail++;
    q->depth_max = MAX(q->depth_max, (uint64_t)(q->tail - q->head));
    if (USB_DEVICE(s)->configuration) {
        usb_wakeup(ep, 0);
    }
}

/* One message per transfer (the driver sizes its URBs for that); a short
 * transfer ends it. */
static void q_pop(Mt76Queue *q, USBPacket *p)
{
    if (q->head == q->tail) {
        p->status = USB_RET_NAK;
        return;
    }
    uint32_t i = q->head % QLEN;
    size_t n = MIN((size_t)q->len[i] - q->off, p->iov.size);
    usb_packet_copy(p, q->buf[i] + q->off, n);
    q->off += n;
    if (q->off >= q->len[i]) {
        uint64_t w = qemu_clock_get_us(QEMU_CLOCK_REALTIME) - q->t_in[i];
        q->wait_us += w;
        q->wait_n++;
        q->wait_max_us = MAX(q->wait_max_us, w);
        q->wait_hist[w < 1000 ? 0 : w < 10000 ? 1 : w < 50000 ? 2 : w < 200000 ? 3 : 4]++;
        g_free(q->buf[i]);
        q->buf[i] = NULL;
        q->head++;
        q->off = 0;
    }
}

/* ------------------------------------------------------------------ */
/*  Register file                                                      */
/* ------------------------------------------------------------------ */
/*
 * The TX status FIFO. mt76x02 gives every frame a packet id: the few the
 * driver waits on (2-127: it holds the skb until their status, e.g.
 * rate-control probes) and, for the rest, a rate-only id (bit 7 set).
 * The driver drains the FIFO over USB far slower than frames go out, so
 * statuses must be dropped; a lost status for a held skb is costly (mt76
 * never gives back its AQL airtime, and the station's queue stalls once
 * ~12 ms has leaked), a lost rate-only one just feeds minstrel less. So:
 * rate-only statuses are dropped once TXS_RATE_MAX are queued, held-skb
 * ones are always kept (there are at most 126 outstanding). The head is
 * never overwritten: the driver reads FIFO_EXT and then FIFO (which
 * pops) in two transfers, and a moved head would pair one frame's packet
 * id with another's status.
 */
static void txs_push(VwifiMt76State *s, uint32_t stat, uint32_t ext)
{
    uint32_t used = s->txs_tail - s->txs_head;
    bool rate_only = (ext >> 8) & 0x80;

    if (used >= TXS_LEN || (rate_only && used >= TXS_RATE_MAX)) {
        if (rate_only || !s->txs_read) {
            s->txs_lost++;              /* nobody waits for it */
        } else {
            s->txs_held_lost++;
        }
        return;
    }
    s->txs[s->txs_tail % TXS_LEN][0] = stat;
    s->txs[s->txs_tail % TXS_LEN][1] = ext;
    s->txs_tail++;
}

static uint64_t tsf_us(void)
{
    return qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);
}

static uint64_t bcn_period_us(VwifiMt76State *s)
{
    return (uint64_t)(s->regs[REG_BEACON_TIME_CFG / 4] & BTC_INTVAL) * 64;
}

static uint32_t mac_rd(VwifiMt76State *s, uint32_t a)
{
    a &= ~3u;
    if (a >= MAC_SPACE) {
        gpointer v = g_hash_table_lookup(s->far_regs, GUINT_TO_POINTER(a));
        return GPOINTER_TO_UINT(v);
    }
    switch (a) {
    case REG_WPDMA_GLO_CFG:
        return s->regs[a / 4] & ~(WPDMA_TX_BUSY | WPDMA_RX_BUSY);
    /* mt76x02 reads FIFO_EXT (packet id) and then FIFO (status; the read
     * pops) as one entry, in two USB transfers. If EXT found the FIFO
     * empty, the following FIFO read must say empty too: a status pushed
     * in between would otherwise be popped with packet id 0, which the
     * driver discards ("no ack"), and a held skb would never be released.
     * The Windows driver does not read the FIFO. */
    case REG_TX_STAT_FIFO_EXT:
        s->txs_read = true;
        if (s->txs_head == s->txs_tail) {
            s->txs_ext_empty = true;
            return 0;
        }
        s->txs_ext_empty = false;
        return s->txs[s->txs_head % TXS_LEN][1];
    case REG_TX_STAT_FIFO:
        if (s->txs_ext_empty || s->txs_head == s->txs_tail) {
            s->txs_ext_empty = false;
            return 0;
        }
        return s->txs[s->txs_head++ % TXS_LEN][0];
    case REG_CH_IDLE: {
        /* Read-to-clear microsecond counters: the channel was idle for
         * the time since the last read. */
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        uint32_t us = (uint32_t)MIN((now - s->ch_last_ns) / 1000, 0x7fffffff);
        s->ch_last_ns = now;
        return us;
    }
    case REG_CH_BUSY:
    case REG_CH_EXT_BUSY:
    case REG_ED_CCA_TIMER:
        return 0;
    case REG_TSF_TIMER_DW0:
        return (uint32_t)tsf_us();
    case REG_TSF_TIMER_DW1:
        return (uint32_t)(tsf_us() >> 32);
    case REG_TBTT_TIMER: {
        uint64_t per = bcn_period_us(s);
        if (!per || !(s->regs[REG_BEACON_TIME_CFG / 4] & BTC_TIMER_EN)) {
            return 0;
        }
        return (uint32_t)((per - tsf_us() % per) / 32) & 0x1ffff;
    }
    case 0x1350:                                /* status bits 22:16 */
        return s->regs[a / 4] | 0x007f0000;
    }
    if (a >= REG_MIB_FIRST && a <= REG_MIB_LAST) {
        return 0;                               /* read-to-clear counters */
    }
    return s->regs[a / 4];
}

/*
 * eFuse read (the Windows driver's way to the EEPROM; Linux asks with
 * READ_EEPROM): a write with KICK loads the 16-byte block at AIN (bits
 * 25:16) into EFUSE_DATA0-3, little-endian, and clears KICK. AOUT (bits
 * 5:0) names the physical block, 0x3f meaning none; the values are the real
 * card's.
 */
static uint32_t efuse_kick(VwifiMt76State *s, uint32_t v)
{
    static const struct { uint16_t ain; uint8_t aout; } blocks[] = {
        { 0x00, 0x14 }, { 0x20, 0x12 }, { 0x30, 0x11 }, { 0x40, 0x10 },
        { 0x50, 0x1b }, { 0x60, 0x0f }, { 0x70, 0x19 }, { 0x80, 0x0e },
        { 0x90, 0x17 }, { 0xa0, 0x0d }, { 0xb0, 0x0c }, { 0xd0, 0x10 },
        { 0xf0, 0x16 },
    };
    uint32_t ain = (v >> 16) & 0x3f0;
    uint8_t blk[16];
    uint8_t aout = 0x3f;
    bool blank = true;

    for (int i = 0; i < 16; i++) {
        blk[i] = ain + i < sizeof(s->eeprom) ? s->eeprom[ain + i] : 0xff;
        blank &= blk[i] == 0xff;
    }
    for (size_t i = 0; i < ARRAY_SIZE(blocks); i++) {
        if (blocks[i].ain == ain) {
            aout = blocks[i].aout;
        }
    }
    if (aout == 0x3f && !blank) {
        aout = 0x10;
    }
    for (int i = 0; i < 4; i++) {
        s->regs[REG_EFUSE_DATA(i) / 4] = ldl_le_p(blk + 4 * i);
    }
    return (v & ~(EFUSE_KICK | EFUSE_AOUT)) | aout;
}

static void bcn_schedule(VwifiMt76State *s);

static void tx_one(VwifiMt76State *s, const uint8_t *d, size_t n);

/* PBF_CTRL's kick: send the TXWI + frame the driver left at HW_NULL_BASE. */
static void hw_null_tx(VwifiMt76State *s)
{
    uint8_t buf[4 + HW_NULL_SIZE];
    unsigned mpdu = (s->regs[(HW_NULL_BASE + 4) / 4] >> 16) & 0xfff;
    size_t len;

    if (mpdu < 10 || 20 + mpdu > HW_NULL_SIZE) {
        TRACE(s, "hw null: no frame in the template (mpdu %u)", mpdu);
        return;
    }
    for (unsigned i = 0; i < HW_NULL_SIZE / 4; i++) {
        stl_le_p(buf + 4 + 4 * i, s->regs[HW_NULL_BASE / 4 + i]);
    }
    len = ROUND_UP(20 + mpdu, 4);
    stl_le_p(buf, (uint32_t)len);               /* TXINFO: length, WLAN port */
    TRACE(s, "hw null: fc %02x%02x", buf[24], buf[25]);
    s->tx_hw_null++;
    tx_one(s, buf, 4 + len);
}

static void mac_wr(VwifiMt76State *s, uint32_t a, uint32_t v)
{
    bool null_kick = false;

    a &= ~3u;
    if (a >= MAC_SPACE) {
        g_hash_table_insert(s->far_regs, GUINT_TO_POINTER(a), GUINT_TO_POINTER(v));
        return;
    }
    switch (a) {
    case 0x2610: v &= ~BIT(25); break;          /* self-clearing triggers */
    case 0x2934: v &= ~BIT(8);  break;
    case REG_PBF_CTRL:                          /* self-clearing kick */
        null_kick = v & PBF_CTRL_NULL_KICK;
        v &= ~PBF_CTRL_NULL_KICK;
        break;
    case REG_EFUSE_CTRL:
        if (v & EFUSE_KICK) {
            v = efuse_kick(s, v);
        }
        break;
    }
    if (s->regs[a / 4] != v) {
        TRACE(s, "reg %04x = %08x (was %08x)", a, v, s->regs[a / 4]);
    }
    s->regs[a / 4] = v;
    if (a == REG_BEACON_TIME_CFG) {
        bcn_schedule(s);
    }
    if (null_kick) {
        hw_null_tx(s);
    }
}

static void mac_wr16(VwifiMt76State *s, uint32_t a, uint16_t v)
{
    uint32_t w = mac_rd(s, a & ~3u);
    int sh = (a & 2) ? 16 : 0;
    w = (w & ~(0xffffu << sh)) | ((uint32_t)v << sh);
    mac_wr(s, a & ~3u, w);
}

static void regs_reset(VwifiMt76State *s)
{
    memset(s->regs, 0, MAC_SPACE);
    memset(s->cfg, 0, CFG_SPACE);
    g_hash_table_remove_all(s->far_regs);
    for (size_t i = 0; i < ARRAY_SIZE(mt76_seed_mac); i++) {
        if (mt76_seed_mac[i].addr < MAC_SPACE) {
            s->regs[mt76_seed_mac[i].addr / 4] = mt76_seed_mac[i].val;
        }
    }
    for (size_t i = 0; i < ARRAY_SIZE(mt76_seed_cfg); i++) {
        if (mt76_seed_cfg[i].addr < CFG_SPACE) {
            s->cfg[mt76_seed_cfg[i].addr / 4] = mt76_seed_cfg[i].val;
        }
    }
    /* Cold chip: no ROM patch, no firmware. */
    s->regs[REG_MCU_CLOCK_CTL / 4] &= ~1u;
    s->regs[REG_MCU_COM_REG0 / 4] = 0;
    s->cfg[CFG_MCU_STATE / 4] &= ~1u;
    s->fw_running = false;
    s->resp_on_rx = true;
    s->txs_head = s->txs_tail = 0;
    s->txs_ext_empty = false;
    s->txs_read = false;
    if (s->bcn_timer) {
        timer_del(s->bcn_timer);
    }
    s->ch_last_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
}

/* ------------------------------------------------------------------ */
/*  Medium                                                             */
/* ------------------------------------------------------------------ */
static void medium_write(VwifiMt76State *s, const struct vwifi_frame_hdr *h,
                         const uint8_t *frame, uint16_t len)
{
    uint8_t buf[4 + VWIFI_HDR_SIZE + VWIFI_MAX_FRAME_SIZE];
    uint32_t msg = VWIFI_HDR_SIZE + len, net = htonl(msg);

    if (!s->medium_connected) {
        return;
    }
    memcpy(buf, &net, 4);
    memcpy(buf + 4, h, VWIFI_HDR_SIZE);
    if (len) {
        memcpy(buf + 4 + VWIFI_HDR_SIZE, frame, len);
    }
    if (qemu_chr_fe_write_all(&s->chr, buf, 4 + msg) != (int)(4 + msg)) {
        TRACE(s, "medium: short write, frame dropped");
    }
}

static void medium_hdr(VwifiMt76State *s, struct vwifi_frame_hdr *h,
                       uint16_t len, uint8_t rate_code)
{
    int64_t tsf = qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);

    memset(h, 0, sizeof(*h));
    h->magic = VWIFI_MAGIC;
    h->version = VWIFI_VERSION;
    h->frame_len = len;
    memcpy(h->tx_mac, s->mac, 6);
    h->rate_code = rate_code;
    h->rssi = VWIFI_DEFAULT_RSSI;
    h->tsf_lo = (uint32_t)tsf;
    h->tsf_hi = (uint32_t)(tsf >> 32);
    h->channel_freq = s->freq;
    h->channel_flags = s->chan_flags;
}

/* A header-only message tells the hub our channel, so a silent radio
 * (scanning, monitor mode) still hears the right channel. */
static void medium_announce(VwifiMt76State *s)
{
    struct vwifi_frame_hdr h;

    if (!s->freq) {
        return;
    }
    medium_hdr(s, &h, 0, VWIFI_DEFAULT_RATE);
    medium_write(s, &h, NULL, 0);
}

/* The flags byte asks for the hub's link reports unless retries=off: the
 * device then draws its own attempts (abi/vwifi_link.h). */
static void medium_hello(VwifiMt76State *s)
{
    uint8_t buf[4 + 4 + 64 + 1];
    uint32_t magic = VWIFI_HELLO_MAGIC;
    const char *id = (s->node_id && *s->node_id) ? s->node_id : "vwifi-mt76";
    size_t idl = MIN(strlen(id) + 1, sizeof(buf) - 9);
    uint32_t net = htonl(4 + (uint32_t)idl + 1);

    memcpy(buf, &net, 4);
    memcpy(buf + 4, &magic, 4);
    memcpy(buf + 8, id, idl);
    buf[8 + idl - 1] = 0;
    buf[8 + idl] = (s->model_retries ? VWIFI_HELLO_FLAG_LINKS : 0) |
                   (s->airtime ? VWIFI_HELLO_FLAG_AIR : 0);
    s->links.n = 0;             /* a new hub sends its own report */
    qemu_chr_fe_write_all(&s->chr, buf, 8 + idl + 1);
}

/* ------------------------------------------------------------------ */
/*  Rates                                                              */
/* ------------------------------------------------------------------ */
static const uint8_t ofdm_code[8] = { 0x0b, 0x0f, 0x0a, 0x0e, 0x09, 0x0d, 0x08, 0x0c };
static const uint8_t cck_code[4]  = { 0x1b, 0x1a, 0x19, 0x18 };

static uint8_t rate_to_code(uint16_t rate)
{
    unsigned phy = (rate >> 13) & 7, idx = rate & 0x3f, bw = (rate >> 7) & 3;

    switch (phy) {
    case PHY_CCK:
        return cck_code[(idx & 7) & 3];
    case PHY_OFDM:
        return ofdm_code[idx & 7];
    case PHY_HT:
    case PHY_HT_GF:
        if (idx > 15) idx = 15;
        return (bw ? VWIFI_RC_HT40_NSS1_BASE : VWIFI_RC_HT20_NSS1_BASE) + idx;
    case PHY_VHT: {
        unsigned mcs = idx & 0xf, nss = (idx >> 4) & 3;
        if (bw >= 2) {
            return (nss ? VWIFI_RC_VHT80_NSS2_BASE : VWIFI_RC_VHT80_NSS1_BASE) + MIN(mcs, 9u);
        }
        return (bw ? VWIFI_RC_HT40_NSS1_BASE : VWIFI_RC_HT20_NSS1_BASE)
               + (nss ? 8 : 0) + MIN(mcs, 7u);
    }
    }
    return VWIFI_DEFAULT_RATE;
}

/* Hub rate code -> RXWI rate word. */
static uint16_t code_to_rate(uint8_t c)
{
    for (int i = 0; i < 8; i++) {
        if (c == ofdm_code[i]) return (PHY_OFDM << 13) | i;
    }
    for (int i = 0; i < 4; i++) {
        if (c == cck_code[i]) return (PHY_CCK << 13) | i;
    }
    if (c >= 0x80 && c <= 0x8f) return (PHY_HT << 13) | (c - 0x80);
    if (c >= 0x90 && c <= 0x9f) return (PHY_HT << 13) | (1 << 7) | (c - 0x90);
    if (c >= 0xa0 && c <= 0xb9) {
        unsigned nss = c >= 0xb0, mcs = c & 0xf;
        return (PHY_VHT << 13) | (2 << 7) | (nss << 4) | MIN(mcs, 9u);
    }
    return (PHY_OFDM << 13);
}

/* ------------------------------------------------------------------ */
/*  Channel                                                            */
/* ------------------------------------------------------------------ */
static uint16_t chan_to_freq(unsigned ch)
{
    if (ch == 14) return 2484;
    if (ch >= 1 && ch <= 13) return 2407 + ch * 5;
    if (ch >= 32 && ch <= 177) return 5000 + ch * 5;
    return 0;
}

static void set_channel(VwifiMt76State *s, uint8_t ch, uint8_t bw, uint8_t ext)
{
    uint16_t f = chan_to_freq(ch);

    if (!f) {
        return;
    }
    s->chan = ch;
    s->bw = bw;
    s->ext_chan = ext;
    s->freq = f;
    s->chan_flags = (f < 3000 ? VWIFI_CHAN_FLAG_2GHZ : VWIFI_CHAN_FLAG_5GHZ)
                    | VWIFI_CHAN_FLAG_HT20;
    TRACE(s, "channel %u (%u MHz) bw %u", ch, f, bw);
    medium_announce(s);
}

/* ------------------------------------------------------------------ */
/*  MCU                                                                */
/* ------------------------------------------------------------------ */
static void mcu_respond(VwifiMt76State *s, uint8_t seq, const uint8_t *pl,
                        size_t pl_len)
{
    size_t len = 4 + pl_len + 4;
    uint8_t *m = g_malloc0(len);
    /* As the real firmware answers (seen in a trace): TYPE 1, D_PORT
     * CPU_RX, QSEL 1, EVT_CMD_DONE, the command's sequence, the length. */
    uint32_t fce = 0x4a000000u | ((uint32_t)(seq & 0xf) << 16) | (uint32_t)pl_len;

    stl_le_p(m, fce);
    if (pl_len) {
        memcpy(m + 4, pl, pl_len);
    }
    stl_le_p(m + 4 + pl_len, fce);
    /* The firmware answers on the RX endpoint (the Windows driver reads
     * them there) until FUN_SET Q_SELECT moves them to EP 0x85 (Linux).
     * The low 16 bits of the leading word are the DMA length, so the
     * answer parses like a received frame. */
    if (s->resp_on_rx) {
        q_push(s, &s->rxq, s->ep_rx_in, m, len);
    } else {
        q_push(s, &s->respq, s->ep_resp_in, m, len);
    }
}

static void mcu_command(VwifiMt76State *s, uint32_t info, const uint8_t *p,
                        size_t n)
{
    unsigned cmd = MCU_CMD(info), seq = MCU_SEQ(info);
    uint8_t ack[8] = { 0 };

    s->cmds++;
    TRACE(s, "mcu cmd %u seq %u len %zu: %08x %08x %08x %08x", cmd, seq, n,
          n >= 4 ? ldl_le_p(p) : 0, n >= 8 ? ldl_le_p(p + 4) : 0,
          n >= 12 ? ldl_le_p(p + 8) : 0, n >= 16 ? ldl_le_p(p + 12) : 0);
    switch (cmd) {
    case CMD_FUN_SET_OP:
        if (n >= 8 && ldl_le_p(p) == 1) {           /* Q_SELECT */
            s->resp_on_rx = ldl_le_p(p + 4) == 0;
        }
        break;
    case CMD_SWITCH_CHANNEL_OP:
        if (n >= 8) {
            set_channel(s, p[0], p[2], p[6]);
        }
        break;
    case CMD_RANDOM_WRITE:
        for (size_t i = 0; i + 8 <= n; i += 8) {
            mac_wr(s, ldl_le_p(p + i) & 0xffffff, ldl_le_p(p + i + 4));
        }
        break;
    case CMD_BURST_WRITE:
        if (n >= 4) {
            uint32_t a = ldl_le_p(p) & 0xffffff;
            for (size_t i = 4; i + 4 <= n; i += 4, a += 4) {
                mac_wr(s, a, ldl_le_p(p + i));
            }
        }
        break;
    case CMD_READ_MODIFY_WRITE:
        /* [addr][mask][value] triples */
        for (size_t i = 0; i + 12 <= n; i += 12) {
            uint32_t a = ldl_le_p(p + i) & 0xffffff;
            uint32_t mask = ldl_le_p(p + i + 4), val = ldl_le_p(p + i + 8);
            mac_wr(s, a, (mac_rd(s, a) & ~mask) | (val & mask));
        }
        break;
    case CMD_RANDOM_READ: {
        uint8_t *r = g_malloc(n);
        for (size_t i = 0; i + 8 <= n; i += 8) {
            uint32_t a = ldl_le_p(p + i);
            stl_le_p(r + i, a);
            stl_le_p(r + i + 4, mac_rd(s, a & 0xffffff));
        }
        if (seq) {
            mcu_respond(s, seq, r, n & ~7u);
        }
        g_free(r);
        return;
    }
    default:
        break;                                  /* calibration, power, ... */
    }
    if (seq) {
        ack[0] = (uint8_t)cmd;
        mcu_respond(s, seq, ack, sizeof(ack));
    }
}

static void handle_tx_out(VwifiMt76State *s, const uint8_t *d, size_t n);

/* EP 0x08 carries MCU traffic (DPORT CPU_TX: commands, firmware) and, from
 * the Windows driver, 802.11 frames too (DPORT WLAN: probe requests, ...). */
static void handle_cmd_out(VwifiMt76State *s, const uint8_t *d, size_t n)
{
    if (n < 4) {
        return;
    }
    uint32_t info = ldl_le_p(d);
    size_t len = MIN((size_t)MCU_LEN(info), n - 4);

    if (MCU_PORT(info) == 0) {
        handle_tx_out(s, d, n);
        return;
    }
    if (MCU_CMD(info) == 0 && MCU_SEQ(info) == 0) {
        /* A ROM patch or firmware chunk: the FCE registers told the
         * chip where it goes. Nothing runs it here, but the FCE reports
         * the DMA done (the Windows driver waits for it in CFG 0x234). */
        s->cfg[CFG_FCE_DMA_LEN / 4] |= FCE_DMA_DONE;
        return;
    }
    mcu_command(s, info, d + 4, len);
}

/* ------------------------------------------------------------------ */
/*  TX: guest -> medium                                                */
/* ------------------------------------------------------------------ */
static unsigned hdrlen(const uint8_t *f, size_t n)
{
    if (n < 2) return 0;
    unsigned type = (f[0] >> 2) & 3, sub = (f[0] >> 4) & 0xf;
    bool order = f[1] & 0x80;

    if (type == 1) {                            /* control */
        switch (sub) {
        case 0xc: case 0xd: return 10;          /* CTS, ACK */
        default: return 16;
        }
    }
    if (type == 0) return 24 + (order ? 4 : 0);
    unsigned h = 24;
    if ((f[1] & 3) == 3) h += 6;                /* 4-address */
    if (sub & 8) h += 2;                        /* QoS */
    if (order && (sub & 8)) h += 4;             /* HT control */
    return h;
}

/* ------------------------------------------------------------------ */
/*  Crypto engine (CCMP)                                               */
/* ------------------------------------------------------------------ */
static void reg_bytes(VwifiMt76State *s, uint32_t a, uint8_t *out, size_t n)
{
    for (size_t i = 0; i < n; i += 4) {
        stl_le_p(out + i, s->regs[(a + i) / 4]);
    }
}

static unsigned wcid_cipher(VwifiMt76State *s, uint8_t wcid)
{
    uint32_t attr = s->regs[REG_WCID_ATTR(wcid) / 4];
    return ((attr >> 1) & 7) | (((attr >> 10) & 1) << 3);
}

/*
 * The frame a hardware-crypto driver hands over carries the Protected bit
 * but neither the CCMP header nor the MIC. The chip takes the PN from the
 * TXWI (when the driver set WIV and an IV: its sw_iv mode, used with
 * management frame protection) or from the WCID's IV slot, which it
 * advances; inserts the header; encrypts with the WCID's key; appends the
 * MIC. A Protected frame without a hardware key, or with WIV and no IV, was
 * encrypted by mac80211 already and is sent untouched.
 */
static int tx_encrypt(VwifiMt76State *s, uint8_t *f, int len, int cap,
                      uint8_t wcid, bool wiv, uint32_t iv, uint32_t eiv)
{
    unsigned hl = hdrlen(f, len);
    uint8_t key[16], ccmp[8];

    if (!(f[1] & 0x40) || wcid == 0xff || wcid_cipher(s, wcid) != CIPHER_CCMP ||
        (wiv && iv == 0) || len + 16 > cap) {
        return len;
    }
    if (wiv) {
        stl_le_p(ccmp, iv);
        stl_le_p(ccmp + 4, eiv);
    } else {
        uint32_t w0 = s->regs[REG_WCID_IV(wcid) / 4];
        uint32_t w1 = s->regs[(REG_WCID_IV(wcid) + 4) / 4];
        uint64_t pn = (((uint64_t)w1 << 16) | (w0 & 0xffff)) + 1;
        w0 = (w0 & 0xffff0000u) | (uint32_t)(pn & 0xffff) | 0x20000000u;
        w1 = (uint32_t)(pn >> 16);
        s->regs[REG_WCID_IV(wcid) / 4] = w0;
        s->regs[(REG_WCID_IV(wcid) + 4) / 4] = w1;
        stl_le_p(ccmp, w0 & 0xff00ffffu);       /* byte 2 reserved */
        stl_le_p(ccmp + 4, w1);
    }
    memmove(f + hl + 8, f + hl, len - hl);
    memcpy(f + hl, ccmp, 8);
    len += 8;
    reg_bytes(s, REG_WCID_KEY(wcid), key, 16);
    if (vwifi_ccmp_encrypt_c(&s->ccm, key, f, &len, cap) < 0) {
        return -1;
    }
    s->tx_encrypted++;
    return len;
}

/*
 * Decrypt a received data frame in place when the key is in the tables:
 * pairwise frames with the transmitter's WCID key, group frames with the
 * shared key of its BSS. On success the frame keeps its CCMP header (the
 * driver reads the PN from it and strips it: PN_LEN) and loses the MIC.
 * Anything else goes up still encrypted, for mac80211 to deal with.
 */
static int rx_decrypt(VwifiMt76State *s, uint8_t *f, int n, uint8_t wcid,
                      uint32_t *rxinfo)
{
    unsigned hl = hdrlen(f, n), keyidx;
    uint8_t key[16];

    if (((f[0] >> 2) & 3) != 2 || !(f[1] & 0x40) ||
        n < (int)hl + 8 + 8 || !(f[hl + 3] & 0x20)) {
        return n;
    }
    keyidx = f[hl + 3] >> 6;
    if (!(f[4] & 1)) {
        if (wcid == 0xff || wcid_cipher(s, wcid) != CIPHER_CCMP) {
            return n;
        }
        reg_bytes(s, REG_WCID_KEY(wcid), key, 16);
    } else {
        uint32_t attr = wcid == 0xff ? 0 : s->regs[REG_WCID_ATTR(wcid) / 4];
        unsigned bss = ((attr >> 4) & 7) | (((attr >> 11) & 1) << 3);
        unsigned sh = 4 * (keyidx + 4 * (bss & 1));
        if (((s->regs[REG_SKEY_MODE(bss) / 4] >> sh) & 0xf) != CIPHER_CCMP) {
            TRACE(s, "rx group frame from wcid %u: bss %u key %u, SKEY_MODE %08x: no key",
                  wcid, bss, keyidx, s->regs[REG_SKEY_MODE(bss) / 4]);
            return n;
        }
        reg_bytes(s, REG_SKEY(bss, keyidx), key, 16);
    }
    if (vwifi_ccmp_decrypt_c(&s->ccm, key, f, n) < 0) {
        s->rx_mic_fail++;
        return n;               /* let mac80211 try, and count the failure */
    }
    s->rx_decrypted++;
    *rxinfo |= RXINFO_DECRYPT | RXINFO_PN_LEN(2);
    return n - 8;
}

/* What the MAC does to a frame on its way out, as the TXWI asks: a
 * sequence number (ACK_CTL NSEQ, for frames mac80211 leaves to the
 * hardware: beacons, buffered group frames) and the TSF in the timestamp
 * field (FLAGS TS: beacons, probe responses). */
static void tx_finalize(VwifiMt76State *s, const uint8_t *txwi, uint8_t *f,
                        int len)
{
    if ((txwi[4] & TXWI_ACK_NSEQ) && len >= 24) {
        uint16_t sc = lduw_le_p(f + 22);
        stw_le_p(f + 22, (sc & 0xf) | (uint16_t)(s->seq++ << 4));
    }
    if ((lduw_le_p(txwi) & TXWI_FLAGS_TS) && len >= 32 &&
        ((f[0] >> 2) & 3) == 0) {
        stq_le_p(f + 24, tsf_us());
    }
}

/*
 * The beacon engine. At every TBTT (BEACON_TIME_CFG: interval, TIMER_EN,
 * TBTT_EN) with BEACON_TX set, the MAC sends each beacon slot not masked
 * in BCN_BYPASS_MASK (slot i is live when bit 7 - i is clear). A slot,
 * at BEACON_BASE + 64 * BCN_OFFSET byte i, holds a TXWI and the frame:
 * the beacon, then the group-addressed frames the driver buffered for
 * this DTIM. The USB driver refills the slots from a timer 8 ms before
 * each TBTT, reading TBTT_TIMER.
 */
static void bcn_send_slots(VwifiMt76State *s)
{
    uint32_t mask = s->regs[REG_BCN_BYPASS_MASK / 4];

    for (int i = 0; i < BCN_SLOTS; i++) {
        uint8_t txwi[20], frame[2048];
        uint32_t off, base;
        uint16_t len;

        if (mask & BIT(7 - i)) {
            continue;
        }
        off = (s->regs[REG_BCN_OFFSET(i / 4) / 4] >> (8 * (i % 4))) & 0xff;
        base = REG_BEACON_BASE + off * 64;
        reg_bytes(s, base, txwi, sizeof(txwi));
        len = lduw_le_p(txwi + 6) & 0xfff;
        if (len < 24 || len > sizeof(frame) - 4 || base + 20 + len > MAC_SPACE) {
            continue;
        }
        reg_bytes(s, base + 20, frame, (len + 3) & ~3u);
        tx_finalize(s, txwi, frame, len);
        if (s->freq && (s->regs[REG_MAC_SYS_CTRL / 4] & MAC_SYS_ENABLE_TX)) {
            struct vwifi_frame_hdr h;
            medium_hdr(s, &h, len, rate_to_code(lduw_le_p(txwi + 2)));
            medium_write(s, &h, frame, len);
            s->beacons++;
        }
    }
}

static void bcn_schedule(VwifiMt76State *s)
{
    uint32_t cfg = s->regs[REG_BEACON_TIME_CFG / 4];
    uint64_t per = bcn_period_us(s), now;

    if (!s->bcn_timer) {
        return;
    }
    if (!per || (cfg & (BTC_TIMER_EN | BTC_TBTT_EN)) != (BTC_TIMER_EN | BTC_TBTT_EN)) {
        timer_del(s->bcn_timer);
        return;
    }
    now = tsf_us();
    timer_mod(s->bcn_timer, (int64_t)((now / per + 1) * per) * 1000);
}

static void bcn_tick(void *opaque)
{
    VwifiMt76State *s = opaque;

    if (s->regs[REG_BEACON_TIME_CFG / 4] & BTC_BEACON_TX) {
        bcn_send_slots(s);
    }
    bcn_schedule(s);
}

static bool tx_enabled(VwifiMt76State *s)
{
    return s->freq && (s->regs[REG_MAC_SYS_CTRL / 4] & MAC_SYS_ENABLE_TX);
}

/* Send the gathered A-MPDU: its subframes back to back, marked as one
 * aggregate (abi/vwifi.h), so the recipient answers with a BlockAck. */
/* PHY rate of a TXWI rate word, in kbit/s (long GI). */
static unsigned rate_kbps(uint16_t rate)
{
    static const unsigned ht20[8] = { 6500, 13000, 19500, 26000, 39000,
                                      52000, 58500, 65000 };
    static const unsigned ofdm[8] = { 6000, 9000, 12000, 18000, 24000,
                                      36000, 48000, 54000 };
    static const unsigned vht20[10] = { 6500, 13000, 19500, 26000, 39000,
                                        52000, 58500, 65000, 78000, 86700 };
    static const unsigned cck[4] = { 1000, 2000, 5500, 11000 };
    unsigned phy = (rate >> 13) & 7, idx = rate & 0x3f, bw = (rate >> 7) & 3;
    unsigned k;

    switch (phy) {
    case PHY_CCK:
        return cck[idx & 3];
    case PHY_OFDM:
        return ofdm[idx & 7];
    case PHY_HT:
    case PHY_HT_GF:
        k = ht20[idx & 7] * ((idx >> 3) + 1) * (bw ? 27 : 13) / 13;
        break;
    default:                            /* VHT: idx = nss << 4 | mcs */
        k = vht20[MIN(idx & 0xf, 9u)] * (((idx >> 4) & 3) + 1) *
            (bw >= 2 ? 58 : bw ? 27 : 13) / 13;
        break;
    }
    return (rate & BIT(9)) ? k * 10 / 9 : k;    /* short guard interval */
}

/*
 * Airtime (property "airtime", default on). Every transmission books the
 * radio: a channel access (AIFS and the mean backoff for best effort),
 * the PPDU at its rate, SIFS and the ACK or BlockAck; a retry books it
 * again. air_free is when what has been booked ends. The driver may run
 * at most AIR_FIFO_NS ahead of it: past that the data endpoints NAK, the
 * way a real card's TX FIFO fills, until air_timer wakes them. So a
 * lower rate or more retries now cost throughput, which before they did
 * not (the medium has no notion of time). Radios on one channel share it:
 * the hub's air reports (abi/vwifi_link.h) move air_free up to the
 * channel's clock, so each waits for the others' frames too.
 */
#define AIR_ACCESS_US   (34 + 68)               /* AIFS(BE) + CWmin 15 / 2 slots */
#define AIR_FIFO_NS     (4 * 1000 * 1000)

static int64_t ppdu_us(uint16_t rate, size_t bytes)
{
    unsigned phy = (rate >> 13) & 7;
    int64_t pre = phy == PHY_CCK ? ((rate & 8) ? 96 : 192) :
                  phy == PHY_OFDM ? 20 : 40;
    return pre + (int64_t)bytes * 8 * 1000 / MAX(rate_kbps(rate), 1000u);
}

/* One attempt of a frame that is not part of an A-MPDU, with its ACK
 * (a 14-byte frame at 24 Mbit/s: 28 us) when one is wanted. */
static int64_t frame_airtime_ns(uint16_t rate, size_t bytes, bool ack)
{
    return (AIR_ACCESS_US + ppdu_us(rate, bytes) + (ack ? 16 + 28 : 0)) * 1000;
}

static void air_book(VwifiMt76State *s, int64_t ns)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!s->airtime) {
        return;
    }
    s->air_free = MAX(s->air_free, now) + ns;
    s->air_ns += ns;
}

/* Whether the driver is too far ahead of the air: then NAK the endpoint
 * and wake it when the backlog is down to half the FIFO. */
static bool air_full(VwifiMt76State *s, unsigned ep)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!s->airtime || s->air_free - now <= AIR_FIFO_NS) {
        return false;
    }
    if (!s->air_naked) {
        s->air_waits++;
    }
    s->air_naked |= 1u << ep;
    if (!timer_pending(s->air_timer)) {
        timer_mod(s->air_timer, s->air_free - AIR_FIFO_NS / 2);
    }
    return true;
}

static void air_timer_cb(void *opaque)
{
    VwifiMt76State *s = opaque;
    uint32_t m = s->air_naked;

    s->air_naked = 0;
    for (unsigned ep = 0; m; ep++, m >>= 1) {
        if (m & 1) {
            usb_wakeup(usb_ep_get(USB_DEVICE(s), USB_TOKEN_OUT, ep), 0);
        }
    }
}

/* Airtime of an A-MPDU and its BlockAck: preamble, payload, SIFS and a
 * 24 Mbit/s BlockAck with its preamble. */
static int64_t ampdu_airtime_ns(uint16_t rate, size_t bytes)
{
    return (40 + (int64_t)bytes * 8 * 1000 / MAX(rate_kbps(rate), 1000u) +
            16 + 20 + VWIFI_BA_LEN * 8 / 24) * 1000;
}

/* A whole A-MPDU: one channel access, the aggregate (a 4-byte delimiter
 * and padding per subframe), the BlockAck, and the subframes it did not
 * acknowledge sent again (agg.retry_bytes) in a second aggregate. */
static int64_t agg_airtime_ns(VwifiMt76State *s)
{
    int64_t ns = AIR_ACCESS_US * 1000 +
                 ampdu_airtime_ns(s->agg.rate, s->agg.bytes + 8 * s->agg.n);
    if (s->agg.retry_bytes) {
        ns += AIR_ACCESS_US * 1000 +
              ampdu_airtime_ns(s->agg.rate, s->agg.retry_bytes);
    }
    return ns;
}

static void agg_flush(VwifiMt76State *s)
{
    unsigned i, n = s->agg.n;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (n == 0) {
        return;
    }
    timer_del(s->agg_timer);
    if (s->airtime) {
        air_book(s, agg_airtime_ns(s));
        s->air_busy_until = s->air_free;
    } else {
        s->air_busy_until = now + ampdu_airtime_ns(s->agg.rate, s->agg.bytes);
    }
    s->agg.n = 0;
    s->agg.bytes = 0;
    s->agg.retry_bytes = 0;
    s->agg_ref++;
    for (i = 0; i < n; i++) {
        struct vwifi_frame_hdr h;
        medium_hdr(s, &h, s->agg.len[i], s->agg.rate_code);
        h.flags = VWIFI_FRAME_F_AMPDU |
                  ((uint32_t)s->agg_ref << VWIFI_FRAME_F_AMPDU_REF_SHIFT) |
                  (i + 1 == n ? VWIFI_FRAME_F_AMPDU_LAST : 0) |
                  (s->agg.delivered ? VWIFI_FRAME_F_DELIVERED : 0);
        if (tx_enabled(s)) {
            medium_write(s, &h, s->agg.frame[i], s->agg.len[i]);
        }
        g_free(s->agg.frame[i]);
        s->agg.frame[i] = NULL;
    }
    s->tx_ampdu += n;
    s->tx_ampdu_aggs++;
}

static void agg_bh(void *opaque)
{
    agg_flush(opaque);
}

#define AGG_MAX_BYTES 65535                 /* HT A-MPDU length limit */

/*
 * A frame for the A-MPDU being gathered. The chip's MAC builds an
 * aggregate from what is queued for the receiver when the medium is
 * free, so aggregates grow with load: here the radio counts as busy for
 * the previous aggregate's airtime, and frames that arrive meanwhile
 * gather into the next one. With the radio idle, the aggregate goes out
 * once the current burst of USB transfers has been handled.
 */
static void agg_add(VwifiMt76State *s, const uint8_t *f, int len,
                    uint16_t rate, uint8_t tid, unsigned win, bool delivered,
                    unsigned retries)
{
    uint8_t rate_code = rate_to_code(rate);

    win = MIN(win, (unsigned)VWIFI_BA_WIN);
    if (s->agg.n && (memcmp(s->agg.ra, f + 4, 6) || s->agg.tid != tid ||
                     s->agg.rate_code != rate_code ||
                     s->agg.delivered != delivered ||
                     s->agg.bytes + len > AGG_MAX_BYTES)) {
        agg_flush(s);
    }
    if (s->agg.n == 0) {
        memcpy(s->agg.ra, f + 4, 6);
        s->agg.tid = tid;
        s->agg.rate_code = rate_code;
        s->agg.rate = rate;
        s->agg.win = win;
        s->agg.delivered = delivered;
    }
    s->agg.frame[s->agg.n] = g_memdup2(f, len);
    s->agg.len[s->agg.n] = len;
    s->agg.n++;
    s->agg.bytes += len;
    s->agg.retry_bytes += (size_t)retries * (len + 8);
    if (s->agg.n >= MIN(s->agg.win, win)) {
        agg_flush(s);
    } else if (qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) < s->air_busy_until) {
        if (!timer_pending(s->agg_timer)) {
            timer_mod(s->agg_timer, s->air_busy_until);
        }
    } else {
        qemu_bh_schedule(s->agg_bh);        /* end of this burst */
    }
}

/* The MAC's next rate after a failed attempt: one step down (MCS 8, the
 * lowest two-stream rate, falls back to MCS 0; VHT MCS 0 to one stream
 * fewer), as mt76x02_tx_rate_fallback() assumes when it rebuilds the
 * rate chain from the status FIFO's final rate and retry count. */
static uint16_t rate_fallback(uint16_t rate)
{
    unsigned phy = (rate >> 13) & 7, idx = rate & 0x3f;

    if (phy == PHY_HT || phy == PHY_HT_GF) {
        idx = idx == 8 ? 0 : idx ? idx - 1 : 0;
    } else if (phy == PHY_CCK || phy == PHY_OFDM) {
        unsigned sp = idx & (phy == PHY_CCK ? 0x8 : 0);   /* CCK short preamble */
        idx = ((idx & ~sp) ? (idx & ~sp) - 1 : 0) | sp;
    } else {                                    /* VHT: nss << 4 | mcs */
        unsigned nss = (idx >> 4) & 3, mcs = idx & 0xf;
        if (mcs) {
            mcs--;
        } else if (nss) {
            nss--;
        }
        idx = nss << 4 | mcs;
    }
    return (rate & ~0x3f) | idx;
}

/*
 * Retries (abi/vwifi_link.h): a unicast frame that wants an ACK, to an
 * address the hub's link report covers, gets its attempts drawn the way
 * the MAC makes them - the TXWI rate, then one fallback step per retry, up
 * to the retry limit the driver set (TX_RTY_CFG). Returns whether one got
 * through; *retries and *final_rate are what the status FIFO reports. An
 * A-MPDU subframe goes the same way: the MAC retries the subframes its
 * BlockAck doesn't acknowledge.
 */
static bool tx_attempts(VwifiMt76State *s, const struct vwifi_link_entry *lk,
                        uint16_t rate, unsigned *retries, uint16_t *final_rate)
{
    unsigned limit = s->regs[REG_TX_RTY_CFG / 4] & 0xff;

    if (!limit) {
        limit = 7;
    }
    for (unsigned a = 0; a <= limit; a++) {
        *final_rate = rate;
        *retries = a;
        if (g_random_double() >= vwifi_link_fail(lk, rate_to_code(rate))) {
            return true;
        }
        rate = rate_fallback(rate);
    }
    return false;
}

/* One frame: TXINFO, TXWI, the 802.11 frame. */
static void tx_one(VwifiMt76State *s, const uint8_t *d, size_t n)
{
    if (n < 4 + 20) {
        return;
    }
    uint32_t info = ldl_le_p(d);
    const uint8_t *txwi = d + 4;
    uint16_t rate = lduw_le_p(txwi + 2);
    uint8_t ack_ctl = txwi[4], wcid = txwi[5];
    uint16_t mpdu = lduw_le_p(txwi + 6) & 0xfff;
    uint8_t pktid = txwi[19];
    const uint8_t *f = txwi + 20;
    size_t avail = MIN((size_t)(info & 0xffff), n - 4);

    if (avail < 20) {
        return;
    }
    avail -= 20;

    /* Undo the driver's 2-byte pad after a header that isn't a multiple
     * of 4 (mt76_insert_hdr_pad). */
    uint8_t frame[VWIFI_MAX_FRAME_SIZE + 16];
    unsigned hl = hdrlen(f, avail);
    size_t pad = (hl & 3) ? 2 : 0;
    int flen;
    if (mpdu == 0 || hl == 0 || mpdu > VWIFI_MAX_FRAME_SIZE - 16 ||
        hl + pad > avail ||
        mpdu + pad > avail) {
        TRACE(s, "tx: malformed (mpdu %u avail %zu)", mpdu, avail);
        s->tx_unsent++;
        return;
    }
    memcpy(frame, f, hl);
    memcpy(frame + hl, f + hl + pad, mpdu - hl);
    TRACE(s, "tx fc %02x%02x len %u wcid %u ch %u", frame[0], frame[1], mpdu,
          wcid, s->chan);
    tx_finalize(s, txwi, frame, mpdu);
    flen = tx_encrypt(s, frame, mpdu, sizeof(frame), wcid,
                      (info & TXINFO_WIV) != 0, ldl_le_p(txwi + 8),
                      ldl_le_p(txwi + 12));
    if (flen < 0) {
        s->tx_unsent++;
        return;
    }

    bool ampdu = (lduw_le_p(txwi) & TXWI_FLAGS_AMPDU) != 0;

    /* Retries (tx_attempts above). Without a link report entry the frame
     * is delivered on the first try, as before. */
    const struct vwifi_link_entry *lk = NULL;
    bool delivered = true;
    unsigned retries = 0;
    uint16_t final_rate = rate;
    if (s->model_retries && (ack_ctl & 1) && flen >= 10 && !(frame[4] & 1)) {
        lk = vwifi_links_find(&s->links, frame + 4);
    }
    if (lk) {
        delivered = tx_attempts(s, lk, rate, &retries, &final_rate);
        s->tx_modelled++;
        s->tx_retries += retries;
        if (!delivered) {
            s->tx_failed++;
        } else if (retries) {
            frame[1] |= 0x08;               /* Retry; outside CCMP's AAD */
        }
    }

    if (tx_enabled(s) && delivered) {
        uint8_t tid;
        uint16_t sn;
        if (ampdu && vwifi_ba_qos_data(frame, flen, &tid, &sn)) {
            unsigned bw = (ack_ctl >> 2) & 0x3f;  /* TXWI BA_WINDOW */
            agg_add(s, frame, flen, rate, tid, bw ? bw + 1 : 1, lk != NULL,
                    retries);
        } else {
            air_book(s, (retries + 1) *
                        frame_airtime_ns(final_rate, flen, (ack_ctl & 1) != 0));
            struct vwifi_frame_hdr h;
            agg_flush(s);                         /* keep frames in order */
            medium_hdr(s, &h, flen, rate_to_code(final_rate));
            if (lk) {
                h.flags |= VWIFI_FRAME_F_DELIVERED;
            }
            medium_write(s, &h, frame, flen);
        }
        s->tx_frames++;
    } else if (!tx_enabled(s)) {
        s->tx_unsent++;
    } else {                                /* every attempt failed */
        air_book(s, (retries + 1) * frame_airtime_ns(final_rate, flen, true));
    }

    /* Status: delivered (or not) after the attempts drawn above, at the
     * final rate - on the first try when nothing is modelled. A frame the
     * driver queued
     * for an A-MPDU (TXWI AMPDU flag, set while a Block Ack session is
     * up) gets the FIFO's aggregate bit, as on the chip: the medium is
     * frame-level, so the subframes go out one by one and the Block Ack
     * the recipient would return is implied (every subframe acked).
     * Without the bit mt76x02 reports these as non-A-MPDU statuses for
     * A-MPDU frames, which minstrel_ht discards, so rate control never
     * sees its probes and stays at low MCS. */
    if (pktid) {
        bool acked = (ack_ctl & 1) != 0;
        bool aggr = ampdu;
        uint32_t stat = 1u /* valid */ | (delivered ? BIT(5) : 0) /* success */ |
                        (aggr ? BIT(6) : 0) |
                        (acked ? BIT(7) : 0) | ((uint32_t)wcid << 8) |
                        ((uint32_t)final_rate << 16);
        txs_push(s, stat, (uint32_t)pktid << 8 | MIN(retries, 255u));
    }
}

/* ------------------------------------------------------------------ */
/*  RX: medium -> guest                                                */
/* ------------------------------------------------------------------ */
static bool addr_is_mine(VwifiMt76State *s, const uint8_t *a)
{
    uint8_t own[6];
    uint32_t dw0 = s->regs[REG_MAC_ADDR_DW0 / 4], dw1 = s->regs[REG_MAC_ADDR_DW1 / 4];
    uint32_t b1 = s->regs[REG_MAC_BSSID_DW1 / 4];

    own[0] = dw0; own[1] = dw0 >> 8; own[2] = dw0 >> 16; own[3] = dw0 >> 24;
    own[4] = dw1; own[5] = dw1 >> 8;
    if (!memcmp(a, own, 6)) {
        return true;
    }
    /* Multi-BSS: with MBSS_MODE set, the chip also answers to the own
     * address with the BSS index in bits 2-4 of byte MBSS_IDX_BYTE (0 by
     * default, local bit set) -- measured on the real card. */
    if ((b1 >> 16) & 3) {
        unsigned ib = (b1 >> 24) & 7;
        uint8_t mask = ib ? 0x07 : 0x1e;
        if (ib > 5) ib = 0;
        for (int i = 0; i < 6; i++) {
            uint8_t m = (i == (int)ib) ? (uint8_t)~mask : 0xff;
            if ((a[i] & m) != (own[i] & m)) {
                goto apc;
            }
        }
        return true;
    }
apc:
    /* Station vifs: the APC BSSID table (enable = bit 16 of the high word). */
    for (int n = 0; n < 8; n++) {
        uint32_t l = s->regs[REG_MAC_APC_BSSID_L(n) / 4];
        uint32_t h = s->regs[(REG_MAC_APC_BSSID_L(n) + 4) / 4];
        if (!(h & BIT(16))) continue;
        uint8_t b[6] = { l, l >> 8, l >> 16, l >> 24, h, h >> 8 };
        if (!memcmp(a, b, 6)) return true;
    }
    return false;
}

static uint8_t wcid_lookup(VwifiMt76State *s, const uint8_t *a)
{
    for (int i = 0; i < 256; i++) {
        uint32_t l = s->regs[(REG_WCID_ADDR_BASE + i * 8) / 4];
        uint32_t h = s->regs[(REG_WCID_ADDR_BASE + i * 8 + 4) / 4];
        uint8_t b[6] = { l, l >> 8, l >> 16, l >> 24, h, h >> 8 };
        if (!memcmp(a, b, 6) && (l | (h & 0xffff))) {
            return (uint8_t)i;
        }
    }
    return 0xff;
}

static bool rx_filter_pass(VwifiMt76State *s, const uint8_t *f, size_t n)
{
    uint32_t flt = s->regs[REG_RX_FILTR_CFG / 4];
    unsigned type = (f[0] >> 2) & 3, sub = (f[0] >> 4) & 0xf;

    /* Every RX_FILTR_CFG bit is a drop bit: PROMISC set means drop
     * unicast frames not addressed to me (mt76 clears it for monitor
     * mode / FIF_OTHER_BSS). */
    if ((flt & RXF_PROMISC) && n >= 10 && !(f[4] & 1) && !addr_is_mine(s, f + 4)) {
        return false;                           /* unicast, not to me */
    }
    if (type == 1) {
        switch (sub) {
        case 0xd: return !(flt & RXF_ACK);
        case 0xc: return !(flt & RXF_CTS);
        case 0xb: return !(flt & RXF_RTS);
        case 0xa: return !(flt & RXF_PSPOLL);
        case 0x9: return !(flt & RXF_BA);
        case 0x8: return !(flt & RXF_BAR);
        default:  return !(flt & RXF_CTRL_RSV);
        }
    }
    if (n >= 10 && (f[4] & 1)) {
        bool bc = !memcmp(f + 4, "\xff\xff\xff\xff\xff\xff", 6);
        if (bc && (flt & RXF_BCAST)) return false;
        if (!bc && (flt & RXF_MCAST)) return false;
    }
    return true;
}

static void rx_deliver(VwifiMt76State *s, const struct vwifi_frame_hdr *h,
                       const uint8_t *frame, uint16_t n)
{
    uint8_t f[VWIFI_MAX_FRAME_SIZE];

    if (!(s->regs[REG_MAC_SYS_CTRL / 4] & MAC_SYS_ENABLE_RX) || n < 10) {
        return;
    }
    if (n > sizeof(f)) {
        return;
    }
    memcpy(f, frame, n);

    /* Block Ack responder: the MAC answers an A-MPDU (and a BAR)
     * addressed to it with a BlockAck when the transmitter's WCID entry
     * has a receive BA session for the TID (bits 16-23 of the entry's
     * second word, which both drivers set), whatever the RX filter
     * passes up. The sender's TX status does not depend on it; the
     * BlockAck is for captures and monitors. */
    uint8_t ba_tids = 0, wcid = 0xff;
    bool to_me = n >= 16 && !(f[4] & 1) && addr_is_mine(s, f + 4);
    if (to_me) {
        wcid = wcid_lookup(s, f + 10);
    }
    if (wcid != 0xff) {
        ba_tids = (s->regs[(REG_WCID_ADDR_BASE + wcid * 8 + 4) / 4] >> 16) & 0xff;
    }
    if (ba_tids && n >= 20) {
        uint8_t out[2 * VWIFI_BA_LEN];
        int k = vwifi_ba_rx_frame(&s->ba_rx, h->flags, f, n, ba_tids, out);
        for (int i = 0; i < k && tx_enabled(s); i++) {
            struct vwifi_frame_hdr bh;
            medium_hdr(s, &bh, VWIFI_BA_LEN, VWIFI_BA_RATE_CODE);
            medium_write(s, &bh, out + i * VWIFI_BA_LEN, VWIFI_BA_LEN);
        }
    }

    if (!rx_filter_pass(s, f, n)) {
        s->rx_filtered++;
        return;
    }
    if (!to_me && n >= 16) {
        wcid = wcid_lookup(s, f + 10);
    }
    uint32_t rxinfo = RXINFO_RSSI;
    n = (uint16_t)rx_decrypt(s, f, n, wcid, &rxinfo);

    size_t body = 32 + n;
    size_t padded = (body + 3) & ~3u;
    size_t len = 4 + padded + 4;
    uint8_t *m = g_malloc0(len);
    uint8_t *rxwi = m + 4;
    unsigned type = (f[0] >> 2) & 3, sub = (f[0] >> 4) & 0xf;
    bool group = f[4] & 1;

    if (!group) rxinfo |= RXINFO_UNICAST;
    else if (!memcmp(f + 4, "\xff\xff\xff\xff\xff\xff", 6)) rxinfo |= RXINFO_BROADCAST;
    else rxinfo |= RXINFO_MULTICAST;
    if (type == 2) {
        rxinfo |= RXINFO_DATA;
        if (sub & 4) rxinfo |= RXINFO_NULL;
    } else if (type == 0 && sub == 8) {
        rxinfo |= RXINFO_BEACON;
    } else if (type == 0 && sub == 5) {
        rxinfo |= RXINFO_PROBE_RESP;
    }
    /* RXWI TID/SN: the sequence number, and the TID of a QoS frame. */
    uint16_t tid_sn = n >= 24 ? lduw_le_p(f + 22) & 0xfff0 : 0;
    uint8_t qtid;
    uint16_t qsn;
    if (vwifi_ba_qos_data(f, n, &qtid, &qsn)) {
        tid_sn |= qtid;
        if ((ba_tids & (1u << (qtid & 7)))) {
            rxinfo |= RXINFO_BA;
        }
    }
    /* A-MPDU subframe: the chip reports RSSI on the last one only,
     * which is what mt76x02 counts aggregates by. */
    if ((h->flags & VWIFI_FRAME_F_AMPDU)) {
        rxinfo |= RXINFO_AMPDU;
        if (!(h->flags & VWIFI_FRAME_F_AMPDU_LAST)) {
            rxinfo &= ~RXINFO_RSSI;
        }
        s->rx_ampdu++;
    }

    stl_le_p(m, (uint32_t)padded);              /* DMA header: length */
    stl_le_p(m + 4 + padded, (uint32_t)padded); /* FCE trailer: WLAN port */
    stl_le_p(rxwi, rxinfo);
    stl_le_p(rxwi + 4, wcid | ((uint32_t)n << 16));
    stw_le_p(rxwi + 8, tid_sn);
    stw_le_p(rxwi + 10, code_to_rate(h->rate_code));
    rxwi[12] = rxwi[13] = (uint8_t)h->rssi;
    rxwi[14] = rxwi[15] = 0;
    memcpy(rxwi + 32, f, n);
    q_push(s, &s->rxq, s->ep_rx_in, m, len);
    s->rx_frames++;
}

static void medium_process(VwifiMt76State *s, const uint8_t *msg, uint32_t len)
{
    struct vwifi_frame_hdr h;
    uint32_t hs;

    if (len >= 4) {                 /* a link report (abi/vwifi_link.h) */
        uint32_t magic;
        memcpy(&magic, msg, 4);
        if (magic == VWIFI_AIR_MAGIC) {     /* shared airtime */
            struct vwifi_air_report r;
            if (vwifi_air_parse(&r, msg, len) == 0 && s->airtime &&
                r.freq == s->freq) {
                int64_t until = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                (int64_t)r.backlog_us * 1000;
                s->air_free = MAX(s->air_free, until);
                s->air_reports++;
            }
            return;
        }
        if (magic == VWIFI_LINKS_MAGIC) {
            if (vwifi_links_parse(&s->links, msg, len) < 0) {
                TRACE(s, "malformed link report (%u bytes)", len);
            }
            return;
        }
    }
    if (len < VWIFI_HDR_SIZE_V1) return;
    memset(&h, 0, sizeof(h));
    memcpy(&h, msg, MIN(len, (uint32_t)VWIFI_HDR_SIZE));
    if (h.magic != VWIFI_MAGIC) return;
    hs = h.version >= 2 && len >= VWIFI_HDR_SIZE ? VWIFI_HDR_SIZE : VWIFI_HDR_SIZE_V1;
    if (h.frame_len == 0 || hs + h.frame_len > len) return;
    if (!memcmp(h.tx_mac, s->mac, 6)) return;
    if (s->freq && h.channel_freq && h.channel_freq != s->freq) return;
    rx_deliver(s, &h, msg + hs, h.frame_len);
}

static bool rxq_full(VwifiMt76State *s)
{
    return s->rxq.tail - s->rxq.head >= QLEN - RXQ_HEADROOM;
}

static int chr_can_read(void *opaque)
{
    VwifiMt76State *s = opaque;
    uint32_t room = MRX_SIZE - s->mrx_used;

    if (room < VWIFI_MAX_MSG_SIZE + 4 && s->mrx_head) {
        memmove(s->mrx, s->mrx + s->mrx_head, s->mrx_used - s->mrx_head);
        s->mrx_used -= s->mrx_head;
        s->mrx_head = 0;
        room = MRX_SIZE - s->mrx_used;
    }
    if (room < VWIFI_MAX_MSG_SIZE + 4) {
        if (!s->rx_paused_now) {
            s->rx_paused++;                     /* backlog full */
            s->rx_paused_now = true;
        }
        return 0;
    }
    s->rx_paused_now = false;
    return (int)room;
}

/* Process the whole messages in mrx while the RX queue has room. */
static void medium_drain(VwifiMt76State *s)
{
    /* q_push's usb_wakeup can complete an IN transfer synchronously, and
     * that can schedule a resume: never re-enter. */
    if (s->draining) {
        return;
    }
    uint32_t off = s->mrx_head;

    s->draining = true;
    while (s->mrx_used - off >= 4 && !rxq_full(s)) {
        uint32_t l = ldl_be_p(s->mrx + off);
        if (l > VWIFI_MAX_MSG_SIZE) {
            off = s->mrx_used;                  /* lost sync: drop it all */
            break;
        }
        if (s->mrx_used - off < 4 + l) break;
        medium_process(s, s->mrx + off + 4, l);
        off += 4 + l;
    }
    if (off == s->mrx_used) {
        s->mrx_head = s->mrx_used = 0;
    } else {
        s->mrx_head = off;
    }
    s->rx_backlog_max = MAX(s->rx_backlog_max,
                            (uint64_t)(s->mrx_used - s->mrx_head));
    s->draining = false;
}

static void medium_resume_bh(void *opaque)
{
    VwifiMt76State *s = opaque;

    if (!s->medium_connected) {
        return;
    }
    medium_drain(s);
    qemu_chr_fe_accept_input(&s->chr);
}

static void chr_read(void *opaque, const uint8_t *buf, int size)
{
    VwifiMt76State *s = opaque;

    size = MIN(size, (int)(MRX_SIZE - s->mrx_used));
    memcpy(s->mrx + s->mrx_used, buf, size);
    s->mrx_used += size;
    medium_drain(s);
    qemu_chr_fe_accept_input(&s->chr);
}

static void chr_event(void *opaque, QEMUChrEvent ev)
{
    VwifiMt76State *s = opaque;

    switch (ev) {
    case CHR_EVENT_OPENED:
        s->medium_connected = true;
        s->mrx_used = s->mrx_head = 0;
        medium_hello(s);
        medium_announce(s);
        qemu_log_mask(LOG_GUEST_ERROR, "vwifi-mt76: medium connected\n");
        break;
    case CHR_EVENT_CLOSED:
        s->medium_connected = false;
        s->mrx_used = s->mrx_head = 0;
        qemu_log_mask(LOG_GUEST_ERROR, "vwifi-mt76: medium disconnected\n");
        break;
    default:
        break;
    }
}

/* ------------------------------------------------------------------ */
/*  USB                                                                */
/* ------------------------------------------------------------------ */
#define VendorOut   ((USB_DIR_OUT | USB_TYPE_VENDOR | USB_RECIP_DEVICE) << 8)
#define VendorIn    ((USB_DIR_IN  | USB_TYPE_VENDOR | USB_RECIP_DEVICE) << 8)
#define ClassOut    ((USB_DIR_OUT | USB_TYPE_CLASS  | USB_RECIP_DEVICE) << 8)

static void agg_drop(VwifiMt76State *s)
{
    for (unsigned i = 0; i < s->agg.n; i++) {
        g_free(s->agg.frame[i]);
        s->agg.frame[i] = NULL;
    }
    s->agg.n = 0;
    s->agg.bytes = 0;
    s->agg.retry_bytes = 0;
}

static void mt76_handle_reset(USBDevice *dev)
{
    VwifiMt76State *s = VWIFI_MT76(dev);

    agg_drop(s);
    timer_del(s->agg_timer);
    s->air_busy_until = 0;
    s->air_free = 0;
    s->air_naked = 0;
    timer_del(s->air_timer);
    memset(&s->ba_rx.sb, 0, sizeof(s->ba_rx.sb));
    s->ba_rx.agg_open = false;

    q_reset(&s->rxq);
    q_reset(&s->respq);
    regs_reset(s);
    /* The EEPROM's MAC is ours. */
    memcpy(s->eeprom, mt76_seed_eeprom, sizeof(s->eeprom));
    memcpy(s->eeprom + 4, s->mac, 6);
}

static void mt76_handle_control(USBDevice *dev, USBPacket *p, int request,
                                int value, int index, int length,
                                uint8_t *data)
{
    VwifiMt76State *s = VWIFI_MT76(dev);
    uint32_t addr = ((uint32_t)value << 16) | (uint32_t)index;

    int ret = usb_desc_handle_control(dev, p, request, value, index, length, data);
    if (ret >= 0) {
        return;
    }

    switch (request) {
    case VendorOut | 0x01:                      /* DEV_MODE */
        if (value == 1) {                       /* MCU reset */
            s->fw_running = false;
            s->regs[REG_MCU_COM_REG0 / 4] = 0;
            s->cfg[CFG_MCU_STATE / 4] &= ~1u;
            s->resp_on_rx = true;
        } else if (value == 0x12) {             /* start firmware */
            s->fw_running = true;
            s->regs[REG_MCU_COM_REG0 / 4] |= 1;
            s->cfg[CFG_MCU_STATE / 4] |= 1;
        }
        TRACE(s, "dev_mode %#x", value);
        return;
    case ClassOut | 0x01:                       /* ROM patch enable / WMT reset */
        s->regs[REG_MCU_CLOCK_CTL / 4] |= 1;    /* patch applied */
        return;
    case VendorOut | 0x02:                      /* WRITE: 16 bits */
    case VendorOut | 0x42:                      /* WRITE_FCE */
        mac_wr16(s, (uint32_t)index, (uint16_t)value);
        return;
    case VendorOut | 0x04:                      /* POWER_ON */
    case VendorOut | 0x91:                      /* FEATURE_SET */
        return;
    case VendorOut | 0x06:                      /* MULTI_WRITE */
    case VendorOut | 0x66:                      /* WRITE_EXT */
        for (int i = 0; i + 4 <= length; i += 4) {
            mac_wr(s, addr + i, ldl_le_p(data + i));
        }
        return;
    case VendorOut | 0x46:                      /* WRITE_CFG */
        for (int i = 0; i + 4 <= length; i += 4) {
            uint32_t a = (addr + i) & (CFG_SPACE - 4);
            s->cfg[a / 4] = ldl_le_p(data + i);
        }
        return;
    case VendorIn | 0x07:                       /* MULTI_READ */
    case VendorIn | 0x63:                       /* READ_EXT */
        for (int i = 0; i + 4 <= length; i += 4) {
            stl_le_p(data + i, mac_rd(s, addr + i));
        }
        p->actual_length = length & ~3;
        return;
    case VendorIn | 0x47:                       /* READ_CFG */
        for (int i = 0; i + 4 <= length; i += 4) {
            uint32_t a = (addr + i) & (CFG_SPACE - 4);
            stl_le_p(data + i, s->cfg[a / 4]);
        }
        p->actual_length = length & ~3;
        return;
    case VendorIn | 0x09:                       /* READ_EEPROM */
        for (int i = 0; i < length; i++) {
            uint32_t a = (uint32_t)index + i;
            data[i] = a < sizeof(s->eeprom) ? s->eeprom[a] : 0xff;
        }
        p->actual_length = length;
        return;
    case InterfaceRequest | USB_REQ_GET_STATUS:
    case EndpointRequest | USB_REQ_GET_STATUS:
        data[0] = data[1] = 0;
        p->actual_length = 2;
        return;
    case EndpointOutRequest | USB_REQ_CLEAR_FEATURE:
    case InterfaceOutRequest | USB_REQ_SET_INTERFACE:
        return;
    }
    TRACE(s, "unhandled control request %#06x value %#x index %#x len %d",
          request, value, index, length);
    p->status = USB_RET_STALL;
}

/*
 * A bulk OUT transfer may carry several frames back to back, each a TXINFO
 * whose length field (TXWI + frame) is rounded up to 4 bytes, and the run
 * ends with a zero TXINFO or the end of the transfer. Linux sends one frame
 * per transfer; the Windows driver packs them (its TCP ACKs, 32 to a
 * transfer under load), and reading only the first lost the rest while
 * their sequence numbers were spent, so the AP's reorder buffer waited out
 * its timeout on every hole.
 */
static void handle_tx_out(VwifiMt76State *s, const uint8_t *d, size_t n)
{
    bool first = true;

    while (n >= 4 + 20) {
        uint32_t len = ldl_le_p(d) & 0xffff;
        size_t unit;

        if (len == 0) {
            break;
        }
        unit = 4 + ROUND_UP((size_t)len, 4);
        tx_one(s, d, MIN(unit, n));
        if (!first) {
            s->tx_packed++;
        }
        first = false;
        if (unit >= n) {
            break;
        }
        d += unit;
        n -= unit;
    }
}

static void mt76_handle_data(USBDevice *dev, USBPacket *p)
{
    VwifiMt76State *s = VWIFI_MT76(dev);

    if (p->pid == USB_TOKEN_IN) {
        switch (p->ep->nr) {
        case EP_RX:
            q_pop(&s->rxq, p);
            if (s->mrx_used - s->mrx_head >= 4 && !rxq_full(s)) {
                qemu_bh_schedule(s->resume_bh); /* take from the backlog */
            }
            return;
        case EP_RESP: q_pop(&s->respq, p); return;
        }
    } else if (p->pid == USB_TOKEN_OUT) {
        size_t n = p->iov.size;
        unsigned nr = p->ep->nr;
        if ((nr >= 4 && nr <= 7) || nr == 9) {
            if (air_full(s, nr)) {
                p->status = USB_RET_NAK;        /* the TX FIFO is full */
                return;
            }
        }
        g_autofree uint8_t *d = g_malloc(MAX(n, 1));
        usb_packet_copy(p, d, n);
        switch (nr) {
        case EP_CMD:
            handle_cmd_out(s, d, n);
            return;
        case 4: case 5: case 6: case 7: case 9:
            handle_tx_out(s, d, n);
            return;
        }
    }
    p->status = USB_RET_STALL;
}

static void parse_mac(VwifiMt76State *s)
{
    unsigned int m[6];

    if (s->macaddr && sscanf(s->macaddr, "%x:%x:%x:%x:%x:%x",
                             &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) == 6) {
        for (int i = 0; i < 6; i++) s->mac[i] = (uint8_t)m[i];
        return;
    }
    /* MediaTek-style default: the real card's OUI, random tail. */
    uint32_t r = g_random_int();
    s->mac[0] = 0x00; s->mac[1] = 0x0c; s->mac[2] = 0x43;
    s->mac[3] = r >> 16; s->mac[4] = r >> 8; s->mac[5] = r;
}

static void mt76_realize(USBDevice *dev, Error **errp)
{
    VwifiMt76State *s = VWIFI_MT76(dev);

    usb_desc_create_serial(dev);
    usb_desc_init(dev);
    s->ep_rx_in = usb_ep_get(dev, USB_TOKEN_IN, EP_RX);
    s->ep_resp_in = usb_ep_get(dev, USB_TOKEN_IN, EP_RESP);

    s->regs = g_malloc0(MAC_SPACE);
    s->cfg = g_malloc0(CFG_SPACE);
    s->far_regs = g_hash_table_new(g_direct_hash, g_direct_equal);
    s->mrx = g_malloc(MRX_SIZE);
    s->resume_bh = qemu_bh_new(medium_resume_bh, s);
    s->air_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, air_timer_cb, s);
    s->bcn_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, bcn_tick, s);
    s->agg_bh = qemu_bh_new(agg_bh, s);
    s->agg_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, agg_bh, s);
    parse_mac(s);
    mt76_handle_reset(dev);

    /* Counters, for qom-get. */
    object_property_add_uint64_ptr(OBJECT(s), "stat-tx-frames", &s->tx_frames, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-rx-frames", &s->rx_frames, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-rx-filtered", &s->rx_filtered, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-mcu-cmds", &s->cmds, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-tx-encrypted", &s->tx_encrypted, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-rx-decrypted", &s->rx_decrypted, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-rx-mic-fail", &s->rx_mic_fail, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-ccmp-accel", &s->ccm.hw_frames, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-ccmp-soft", &s->ccm.sw_frames, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-tx-unsent", &s->tx_unsent, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-tx-ampdu", &s->tx_ampdu, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-tx-ampdu-aggs", &s->tx_ampdu_aggs, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-rx-ampdu", &s->rx_ampdu, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-tx-modelled", &s->tx_modelled, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-tx-retries", &s->tx_retries, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-tx-failed", &s->tx_failed, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-ba-sent", &s->ba_rx.ba_sent, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-bar-answered", &s->ba_rx.bar_answered, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-txs-lost", &s->txs_lost, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-txs-held-lost", &s->txs_held_lost, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-rx-dropped", &s->rxq.dropped, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-tx-packed", &s->tx_packed, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-tx-hw-null", &s->tx_hw_null, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-rx-paused", &s->rx_paused, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-air-ns", &s->air_ns, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-air-waits", &s->air_waits, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-air-reports", &s->air_reports, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-rx-backlog-max", &s->rx_backlog_max, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-rxq-wait-us", &s->rxq.wait_us, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-rxq-waits", &s->rxq.wait_n, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-rxq-wait-max-us", &s->rxq.wait_max_us, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-rxq-depth-max", &s->rxq.depth_max, OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-rxq-wait-lt1ms", &s->rxq.wait_hist[0], OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-rxq-wait-lt10ms", &s->rxq.wait_hist[1], OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-rxq-wait-lt50ms", &s->rxq.wait_hist[2], OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-rxq-wait-lt200ms", &s->rxq.wait_hist[3], OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-rxq-wait-ge200ms", &s->rxq.wait_hist[4], OBJ_PROP_FLAG_READ);
    object_property_add_uint64_ptr(OBJECT(s), "stat-beacons", &s->beacons, OBJ_PROP_FLAG_READ);

    if (qemu_chr_fe_backend_connected(&s->chr)) {
        qemu_chr_fe_set_handlers(&s->chr, chr_can_read, chr_read, chr_event,
                                 NULL, s, NULL, true);
    } else {
        qemu_log_mask(LOG_GUEST_ERROR, "vwifi-mt76: no chardev, radio is deaf\n");
    }
    qemu_log_mask(LOG_GUEST_ERROR,
                  "vwifi-mt76: MT7612U %02x:%02x:%02x:%02x:%02x:%02x node %s\n",
                  s->mac[0], s->mac[1], s->mac[2], s->mac[3], s->mac[4], s->mac[5],
                  s->node_id ? s->node_id : "(default)");
}

static void mt76_unrealize(USBDevice *dev)
{
    VwifiMt76State *s = VWIFI_MT76(dev);

    qemu_chr_fe_deinit(&s->chr, false);
    q_reset(&s->rxq);
    q_reset(&s->respq);
    g_free(s->regs);
    g_free(s->cfg);
    g_hash_table_destroy(s->far_regs);
    g_free(s->mrx);
    qemu_bh_delete(s->resume_bh);
    timer_free(s->air_timer);
    timer_free(s->bcn_timer);
    qemu_bh_delete(s->agg_bh);
    timer_free(s->agg_timer);
    agg_drop(s);
    vwifi_ccm_cache_free(&s->ccm);
}

static const Property mt76_properties[] = {
    DEFINE_PROP_CHR("chardev", VwifiMt76State, chr),
    DEFINE_PROP_STRING("node_id", VwifiMt76State, node_id),
    DEFINE_PROP_STRING("macaddr", VwifiMt76State, macaddr),
    DEFINE_PROP_BOOL("trace", VwifiMt76State, trace, false),
    /* Draw retries against the hub's link reports (abi/vwifi_link.h);
     * off = every frame is ACKed on the first try, as before. */
    DEFINE_PROP_BOOL("retries", VwifiMt76State, model_retries, true),
    DEFINE_PROP_BOOL("airtime", VwifiMt76State, airtime, true),
};

static const VMStateDescription vmstate_mt76 = {
    .name = TYPE_VWIFI_MT76,
    .unmigratable = 1,
};

static void mt76_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    USBDeviceClass *uc = USB_DEVICE_CLASS(klass);
    (void)data;

    uc->realize        = mt76_realize;
    uc->unrealize      = mt76_unrealize;
    uc->product_desc   = "MediaTek MT7612U (vwifi)";
    uc->usb_desc       = &desc_mt76;
    uc->handle_attach  = usb_desc_attach;   /* pick high-speed descriptors */
    uc->handle_reset   = mt76_handle_reset;
    uc->handle_control = mt76_handle_control;
    uc->handle_data    = mt76_handle_data;
    dc->desc           = "Emulated MT7612U USB Wi-Fi adapter on a vwifi medium";
    dc->vmsd           = &vmstate_mt76;
    device_class_set_props(dc, mt76_properties);
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static const TypeInfo mt76_info = {
    .name          = TYPE_VWIFI_MT76,
    .parent        = TYPE_USB_DEVICE,
    .instance_size = sizeof(VwifiMt76State),
    .class_init    = mt76_class_init,
};

static void mt76_register_types(void)
{
    type_register_static(&mt76_info);
}

type_init(mt76_register_types)
