/*
 * QEMU Virtual Atheros AR9285 (ath9k) PCI-E Device
 *
 * Copyright (c) 2025 Virtual WiFi Project Contributors
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Phase 3: Virtual wireless medium – inter-VM frame exchange via
 *          Unix socket, TX frame extraction, RX injection from
 *          medium, auto-ACK for unicast frames.
 *
 * Usage:
 *   -device vwifi-ath9k,medium=/tmp/vwifi.sock
 *
 * Or without a medium (standalone mode, beacon-only):
 *   -device vwifi-ath9k
 */

#include "qemu/osdep.h"
#include "hw/pci/pci_device.h"
#include "migration/vmstate.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qemu/timer.h"
#include "qemu/main-loop.h"
#include "qom/object.h"
#include "crypto/aes.h"
/* Same set the vwifi-virt device uses for its chardev and properties.
 * qdev-properties*.h live under hw/core/ as of QEMU 10.0, and
 * DEFINE_PROP_CHR specifically comes from the -system variant. */
#include "chardev/char-fe.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"

#include "vwifi_ath9k_regs.h"
#include "vwifi_ath9k_eeprom.h"
#include "vwifi_ath9k_dma.h"
#include "vwifi_ath9k_ampdu.h"
#ifdef CONFIG_GNUTLS
#define VWIFI_CCM_GNUTLS 1      /* AES-CCM through GnuTLS (AES-NI) */
#endif
#include "vwifi_ath9k_crypto.h"
#include "vwifi_ath9k_wep.h"
#include "vwifi_ath9k_tkip.h"
#include "vwifi.h"
#include "vwifi_ba.h"
#include "vwifi_link.h"

/* -------------------------------------------------------------------
 *  Compile-time knobs
 * ------------------------------------------------------------------- */
/*
 * Reassembly buffer for the medium socket.
 *
 * The shared header's default (VWIFI_RXBUF_SIZE) holds exactly one
 * length-prefixed message.  This device wants a whole burst: with
 * 802.11n A-MPDU the medium delivers a run of de-aggregated subframes
 * back-to-back, and a one-message buffer forces one read() and one
 * main-loop iteration per subframe.  Holding a full BA window (64
 * subframes) lets a burst drain in a single read() and complete with one
 * coalesced RXOK, which is where the aggregation throughput win is
 * actually realized.  Bounds checks in vwifi_ath9k_drain_rxbuf are all
 * relative to this size, so enlarging it is safe; a single message is
 * still capped at VWIFI_MAX_MSG_SIZE.
 */
#define VWIFI_ATH9K_RXBUF_SIZE  (32 * VWIFI_MSG_SLOT_SIZE)

#define ATH9K_VIRT_DEBUG        1
#define ATH9K_MMIO_SIZE         (64 * KiB)
#define ATH9K_REG_COUNT         (ATH9K_MMIO_SIZE / sizeof(uint32_t))

#ifndef PCI_CLASS_NETWORK_OTHER
#define PCI_CLASS_NETWORK_OTHER 0x0280
#endif

#define ATH9K_PM_UNDEFINED  0
#define ATH9K_PM_AWAKE      1
#define ATH9K_PM_FULL_SLEEP 2

#define ATH9K_BEACON_INTERVAL_MS  100
#define VWIFI_ATH9K_BCN_SLOTS     8        /* ATH_BCBUF: beacon vifs per radio */
#define VWIFI_ATH9K_BCN_MAX       512
#define VWIFI_ATH9K_BCN_EXPIRE_MS 30000

/* AR_PHY(0x37) – Channel select register, written by ar5008_hw_set_channel()
 * on the *older* AR5416/AR9160 chips.  The AR9285 we emulate is an
 * AR9280-family single-chip and does NOT use this path; it programs the
 * synthesizer through AR_PHY_SYNTH_CONTROL instead (see below).  Kept only
 * so a stray write is named in the trace, not used to derive the channel. */
#define AR_PHY_CHANSEL              0x98DC

/*
 * AR_PHY_SYNTH_CONTROL (0x9874) – the synthesizer control register the
 * AR9280/AR9285/AR9287 driver path (ar9002_hw_set_channel) writes to tune
 * the radio.  This is where our emulated AR9285 actually learns its
 * operating channel, so we decode it to stamp channel_freq into every v2
 * medium header (without it the hub sees channel_freq=0 → "chan=-").
 *
 * 2.4 GHz fractional-mode layout (freq < 4800), per ar9002_phy.c:
 *   reg32 = (bMode<<29) | (fracMode<<28) | (aModeRefSel<<26) | channelSel
 *   channelSel = CHANSEL_2G(freq) = (freq * 0x10000) / 15
 * so channelSel is the low 26 bits and:
 *   freq = round(channelSel * 15 / 0x10000)
 * The top two bits (30..31) are preserved by the driver and ignored here.
 */
#define AR_PHY_SYNTH_CONTROL       0x9874
#define AR_PHY_SYNTH_2G_BMODE      (1u << 29)
#define AR_PHY_SYNTH_2G_FRACMODE   (1u << 28)
#define AR_PHY_SYNTH_CHANSEL_MASK  0x03FFFFFFu  /* low 26 bits */
#define AR_PHY_SYNTH_CHANSEL_DIV   15

/* Maximum 802.11 frame we'll extract from TX DMA */
#define ATH9K_MAX_FRAME_SIZE      VWIFI_MAX_FRAME_SIZE

/* -------------------------------------------------------------------
 *  QOM boilerplate
 * ------------------------------------------------------------------- */
#define TYPE_VWIFI_ATH9K "vwifi-ath9k"
OBJECT_DECLARE_SIMPLE_TYPE(VwifiAth9kState, VWIFI_ATH9K)

struct VwifiAth9kTxQueue {
    uint32_t txdp;
    bool     enabled;
};

struct VwifiAth9kState {
    PCIDevice parent_obj;
    MemoryRegion mmio;
    uint32_t regs[ATH9K_REG_COUNT];
    uint16_t eeprom[ATH9K_EEPROM_4K_SIZE_WORDS];

    /* Interrupt state */
    uint32_t isr;
    uint32_t isr_s0;
    uint32_t isr_s1;
    uint32_t ier;
    uint32_t imr;
    uint32_t imr_s0;
    uint32_t imr_s1;

    uint32_t power_mode;

    /* TX queue state */
    struct VwifiAth9kTxQueue tx_queues[ATH9K_VIRT_NUM_TX_QUEUES];

    /* RX DMA state */
    uint32_t rxdp;
    bool     rx_enabled;
    bool     rxdp_ring_empty;  /* ds_link was 0 on last inject; re-read before next */

    /* PHY state */
    bool     phy_active;

    /* Beacon / SWBA timer */
    QEMUTimer *beacon_timer;
    bool beacon_timer_active;
    QEMUTimer *swba_timer;
    bool swba_timer_active;
    bool swba_pending;          /* true from SWBA raise until driver acknowledges */

    /*
     * Beacon buffers, one per BSS (a multi-BSS AP has a beacon per vif),
     * like the hardware's preloaded beacon buffer: the last beacon the
     * driver sent for each BSSID is re-sent every beacon interval until the
     * driver sends a fresher one; a BSSID the driver stops beaconing
     * (vif removed) expires.
     */
    struct {
        uint8_t  frame[VWIFI_ATH9K_BCN_MAX];
        uint16_t len;
        int64_t  driver_ms;      /* last time the driver itself sent it */
        int64_t  sent_ms;        /* last time it went on the medium */
    } bcn[VWIFI_ATH9K_BCN_SLOTS];
    int64_t  last_beacon_tx_ms;  /* virtual clock time of last beacon TX */
    uint32_t tsf_lo;
    uint32_t tsf_hi;
    /* Free-running TSF (AR_TSF_L32/U32) = virtual-clock us + offset; the
     * driver reads it to pick the beacon slot of a multi-BSS AP. */
    int64_t  tsf_offset_us;
    uint32_t tsf_l32_written;

    /* --- Phase 3: Virtual wireless medium --- */
    char       *macaddr;          /* -device vwifi-ath9k,macaddr=00:03:7f:... */
    char       *node_id;          /* -device vwifi-ath9k,node_id=ap1 (stable identity) */
    /* CharBackend up to QEMU 10.1, CharFrontend from 10.2 -- the same
     * type the vwifi-virt device uses, and every qemu_chr_fe_* call
     * here takes one. */
    CharFrontend chr;
    bool        medium_connected; /* true while the chardev is open */

    /* Stream reassembly buffer for length-prefixed messages */
    uint8_t     medium_rxbuf[VWIFI_ATH9K_RXBUF_SIZE];
    uint32_t    medium_rxbuf_used;  /* bytes currently in rxbuf */

    /* Our MAC address (read from EEPROM at realize) */
    uint8_t     our_mac[6];

    /* Channel state (decoded from PHY register writes) */
    uint16_t    current_channel_freq;       /* MHz, e.g. 2412 */
    uint16_t    current_channel_flags;      /* band/width flags */

    /* Debug bookkeeping */
    uint64_t read_count;
    uint64_t write_count;
    uint64_t unhandled_read_count;
    uint64_t unhandled_write_count;
    uint64_t tx_frames_processed;
    uint64_t rx_frames_injected;
    uint64_t tx_frames_to_medium;
    uint64_t chan_announces;            /* header-only channel announcements sent */
    uint64_t rx_frames_from_medium;
    uint64_t rx_overruns;           /* frames lost to a full RX ring */

    /* A-MPDU on the medium (abi/vwifi.h VWIFI_FRAME_F_AMPDU*) */
    uint32_t tx_hdr_flags;          /* flags for the frame being sent */
    uint16_t tx_ampdu_ref;          /* reference of the aggregate being sent */
    VwifiCcmCache ccm;              /* CCMP keys, schedules expanded once */
    struct vwifi_ba_rx ba_rx;       /* Block Ack recipient (BlockAck responses) */

    /* Retries (abi/vwifi_link.h): the hub's last link report, and what
     * the attempts drawn against it came to. */
    bool     model_retries;         /* property "retries" (default on) */
    bool     airtime;               /* property "airtime" (default on) */
    int64_t  air_free;              /* ns: what has been booked on air ends */
    QEMUTimer *air_timer;           /* resumes the paused TX queues */
    uint32_t air_paused;            /* those queues */
    uint64_t air_ns, air_waits, air_reports;
    struct vwifi_links links;
    uint64_t tx_modelled;           /* frames whose attempts were drawn */
    uint64_t tx_retries;            /* extra attempts among them */
    uint64_t tx_failed;             /* ... and frames that never got through */

};

/* -------------------------------------------------------------------
 *  Logging
 * ------------------------------------------------------------------- */
#define vwifi_ath9k_trace(fmt, ...)                                              \
    do {                                                                   \
        if (ATH9K_VIRT_DEBUG) {                                            \
            qemu_log_mask(LOG_GUEST_ERROR,                                 \
                          "vwifi-ath9k: " fmt "\n", ## __VA_ARGS__);        \
        }                                                                  \
    } while (0)

#define vwifi_ath9k_warn(fmt, ...)                                               \
    qemu_log_mask(LOG_UNIMP,                                               \
                  "vwifi-ath9k: WARNING: " fmt "\n", ## __VA_ARGS__)

#define vwifi_ath9k_error(fmt, ...)                                              \
    qemu_log_mask(LOG_GUEST_ERROR,                                         \
                  "vwifi-ath9k: ERROR: " fmt "\n", ## __VA_ARGS__)

/* -------------------------------------------------------------------
 *  Register name lookup
 * ------------------------------------------------------------------- */
static const char *vwifi_ath9k_reg_name(hwaddr addr)
{
    static char buf[32];

    switch ((uint32_t)addr) {
    case AR_CR: return "AR_CR";
    case AR_RXDP: return "AR_RXDP";
    case AR_CFG: return "AR_CFG";
    case AR_RXCFG: return "AR_RXCFG";
    case AR_IER: return "AR_IER";
    case AR_TXCFG: return "AR_TXCFG";
    case AR_MIBC: return "AR_MIBC";
    case AR_ISR: return "AR_ISR";
    case AR_ISR_S0: return "AR_ISR_S0";
    case AR_ISR_S1: return "AR_ISR_S1";
    case AR_IMR: return "AR_IMR";
    case AR_IMR_S0: return "AR_IMR_S0";
    case AR_IMR_S1: return "AR_IMR_S1";
    case AR_SREV: return "AR_SREV";
    case AR_EEPROM: return "AR_EEPROM";
    case AR_EEPROM_STATUS_DATA: return "AR_EEPROM_STATUS_DATA";
    case AR_Q_TXE: return "AR_Q_TXE";
    case AR_Q_TXD: return "AR_Q_TXD";
    case AR_RTC_RC: return "AR_RTC_RC";
    case AR_RTC_RESET: return "AR_RTC_RESET";
    case AR_RTC_STATUS: return "AR_RTC_STATUS";
    case AR_RTC_FORCE_WAKE: return "AR_RTC_FORCE_WAKE";
    case AR_RTC_PLL_CONTROL: return "AR_RTC_PLL_CONTROL";
    case AR_GPIO_IN_OUT: return "AR_GPIO_IN_OUT";
    case AR_INTR_SYNC_CAUSE: return "AR_INTR_SYNC_CAUSE";
    case AR_INTR_ASYNC_CAUSE: return "AR_INTR_ASYNC_CAUSE";
    case AR_WA: return "AR_WA";
    case AR_STA_ID0: return "AR_STA_ID0";
    case AR_STA_ID1: return "AR_STA_ID1";
    case AR_BSS_ID0: return "AR_BSS_ID0";
    case AR_BSS_ID1: return "AR_BSS_ID1";
    case AR_DIAG_SW: return "AR_DIAG_SW";
    case AR_RX_FILTER: return "AR_RX_FILTER";
    case AR_PHY_ACTIVE: return "AR_PHY_ACTIVE";
    case AR_PHY_MODE: return "AR_PHY_MODE";
    case AR_PHY_CHANSEL: return "AR_PHY_CHANSEL";
    case AR_PHY_SYNTH_CONTROL: return "AR_PHY_SYNTH_CONTROL";
    case AR_PHY_AGC_CONTROL: return "AR_PHY_AGC_CONTROL";
    case AR_PHY_RFBUS_REQ: return "AR_PHY_RFBUS_REQ";
    case AR_PHY_RFBUS_GRANT: return "AR_PHY_RFBUS_GRANT";
    case AR_TIMER_MODE: return "AR_TIMER_MODE";
    case AR_BEACON_PERIOD: return "AR_BEACON_PERIOD";
    case AR_PCU_MISC_MODE2: return "AR_PCU_MISC_MODE2";
    default:
        if (addr >= AR_Q0_TXDP && addr < AR_Q0_TXDP + AR_NUM_QCU * 4) {
            snprintf(buf, sizeof(buf), "AR_QTXDP(%d)",
                     (int)(addr - AR_Q0_TXDP) / 4);
            return buf;
        }
        snprintf(buf, sizeof(buf), "REG(0x%04x)", (uint32_t)addr);
        return buf;
    }
}


/* -------------------------------------------------------------------
 *  Safe register helpers
 * ------------------------------------------------------------------- */
static inline uint32_t vwifi_ath9k_reg_read_raw(VwifiAth9kState *s, hwaddr addr)
{
    if (addr < ATH9K_MMIO_SIZE) {
        return s->regs[addr / 4];
    }
    vwifi_ath9k_error("read out of MMIO range: 0x%" HWADDR_PRIx, addr);
    return 0xdeadbeef;
}

static inline void vwifi_ath9k_reg_write_raw(VwifiAth9kState *s, hwaddr addr,
                                       uint32_t val)
{
    if (addr < ATH9K_MMIO_SIZE) {
        s->regs[addr / 4] = val;
        return;
    }
    vwifi_ath9k_error("write out of MMIO range: 0x%" HWADDR_PRIx, addr);
}

/*
 * Decode the operating channel from a write to AR_PHY_SYNTH_CONTROL and, if
 * it names a plausible 2.4 GHz channel, latch it into current_channel_freq /
 * current_channel_flags.  The emulated AR9285 tunes exclusively through this
 * register (the AR9280-family ar9002_hw_set_channel path), so this is the one
 * place the device learns its channel; the value is stamped into the v2
 * medium header on every TX, which is what lets the hub filter by channel and
 * report a real "chan=" in LIST_PEERS instead of "chan=-".
 *
 * We only trust decodes that land in the 2.4 GHz band (2400..2500 MHz): the
 * AR9285 is a single-band 2.4 GHz part, and the driver programs this register
 * in several passes (some intermediate/analog writes are not clean channel
 * values), so clamping to the band rejects garbage rather than latching it.
 */
static void vwifi_ath9k_announce_channel(VwifiAth9kState *s);

static void vwifi_ath9k_synth_set_channel(VwifiAth9kState *s, uint32_t reg32)
{
    uint32_t channel_sel;
    uint32_t freq;

    /* 2.4 GHz uses fractional mode with bMode set; anything else here is not
     * a channel we can decode with the 2G formula, so ignore it. */
    if (!(reg32 & AR_PHY_SYNTH_2G_FRACMODE) ||
        !(reg32 & AR_PHY_SYNTH_2G_BMODE)) {
        return;
    }

    channel_sel = reg32 & AR_PHY_SYNTH_CHANSEL_MASK;
    if (channel_sel == 0) {
        return;
    }

    /* freq = round(channel_sel * 15 / 65536); +32768 gives round-to-nearest
     * so standard channel centers (2412, 2437, 2484, ...) come out exact. */
    freq = (uint32_t)(((uint64_t)channel_sel * AR_PHY_SYNTH_CHANSEL_DIV
                       + 32768) >> 16);

    if (freq < 2400 || freq > 2500) {
        return;  /* not a 2.4 GHz channel center – don't latch garbage */
    }

    if ((uint16_t)freq != s->current_channel_freq) {
        s->current_channel_freq = (uint16_t)freq;
        s->current_channel_flags = VWIFI_CHAN_FLAG_2GHZ;
        vwifi_ath9k_trace("CHANNEL: tuned to %u MHz (synth 0x%08x)",
                          freq, reg32);
        vwifi_ath9k_announce_channel(s);
    }
}

/* -------------------------------------------------------------------
 *  EEPROM emulation (serial EEPROM protocol)
 *
 *  The kernel's ath_pci_eeprom_read() does:
 *    1. REG_READ(ah, AR5416_EEPROM_OFFSET + (word_off << AR5416_EEPROM_S))
 *       On real HW this MMIO read triggers the EEPROM controller.
 *    2. Poll AR_EEPROM_STATUS_DATA until BUSY bit clears.
 *    3. Read the 16-bit word from AR_EEPROM_STATUS_DATA bits [15:0].
 *
 *  We emulate this: any read in the 0x2000..0x2800 range looks up the
 *  EEPROM word and loads it into the status register (not busy).
 *  The read itself returns 0 (the trigger address is not data).
 * ------------------------------------------------------------------- */
#define AR5416_EEPROM_OFFSET  0x2000
#define AR5416_EEPROM_S       2

static void vwifi_ath9k_eeprom_trigger(VwifiAth9kState *s, hwaddr addr)
{
    uint32_t word_off = (addr - AR5416_EEPROM_OFFSET) >> AR5416_EEPROM_S;
    uint16_t val = 0;

    if (word_off < ATH9K_EEPROM_4K_SIZE_WORDS) {
        val = s->eeprom[word_off];
    }

    /* Store in AR_EEPROM_STATUS_DATA: value in low 16 bits, not busy */
    s->regs[AR_EEPROM_STATUS_DATA / 4] = (uint32_t)val;
}

/* -------------------------------------------------------------------
 *  Interrupt delivery
 * ------------------------------------------------------------------- */
static void vwifi_ath9k_update_irq(VwifiAth9kState *s)
{
    bool level = (s->ier & AR_IER_ENABLE) && (s->isr & s->imr);
    pci_set_irq(&s->parent_obj, level ? 1 : 0);
}

/*
 * AR_ISR's TX bits summarise the per-queue secondary registers: set while
 * any queue's bit is, cleared with the last of them (which is why the
 * driver never writes them back to AR_ISR itself).
 */
static void vwifi_ath9k_isr_summary(VwifiAth9kState *s)
{
    static const struct { uint32_t mask, bit; } sum[] = {
        { AR_ISR_S0_QCU_TXOK,   AR_ISR_TXOK },
        { AR_ISR_S0_QCU_TXDESC, AR_ISR_TXDESC },
        { AR_ISR_S1_QCU_TXERR,  AR_ISR_TXERR },
        { AR_ISR_S1_QCU_TXEOL,  AR_ISR_TXEOL },
    };
    for (size_t i = 0; i < ARRAY_SIZE(sum); i++) {
        uint32_t sec = i < 2 ? s->isr_s0 : s->isr_s1;   /* S0: 0-1, S1: 2-3 */
        if (sec & sum[i].mask) {
            s->isr |= sum[i].bit;
        } else {
            s->isr &= ~sum[i].bit;
        }
    }
}

static void vwifi_ath9k_raise_irq(VwifiAth9kState *s, uint32_t isr_bits)
{
    s->isr |= isr_bits;
    if (!(s->ier & AR_IER_ENABLE)) {
        /* IRQ blocked by IER — frame will be invisible to guest */
        if (isr_bits & AR_ISR_RXOK) {
            static uint32_t blocked_count;
            blocked_count++;
            if (blocked_count <= 5 || (blocked_count % 100) == 0) {
                vwifi_ath9k_trace("RXOK blocked by IER=0 (count=%u, isr=0x%08x)",
                            blocked_count, s->isr);
            }
        }
    }
    vwifi_ath9k_update_irq(s);
}

/* -------------------------------------------------------------------
 *  TX DMA engine
 * ------------------------------------------------------------------- */

/* ================================================================
 *  Medium connection
 *
 *  The hub is reached through a QEMU chardev, exactly as the
 *  vwifi-virt device does it:
 *
 *    -chardev socket,id=medium,path=/tmp/vwifi.sock,server=off,reconnect-ms=2000
 *    -device vwifi-ath9k,chardev=medium,node_id=ap1
 *
 *  This device used to open the Unix socket itself, on a blocking fd,
 *  and run its own 2-second reconnect timer. That worked, but it was a
 *  second way of doing something QEMU already does. Going through the
 *  chardev means one command-line form for both devices, reconnect
 *  handled by reconnect-ms, and every other chardev backend for free
 *  (socket,host=...,port=... for a hub on another machine; QMP
 *  chardev-add to attach a medium to a running guest).
 *
 *  What it does NOT fix is TX backpressure. See vwifi_ath9k_send_rate():
 *  a hub that stops draining this peer can still stall the vCPU thread,
 *  because the alternative is corrupting the hub's framing.
 * ================================================================ */

/* VWIFI_HELLO_MAGIC comes from the shared abi/vwifi.h. */
#define HELLO_MAGIC          VWIFI_HELLO_MAGIC

/* Defined further down, next to the frame-processing code it drives. */
static void vwifi_ath9k_drain_rxbuf(VwifiAth9kState *s);

/*
 * Register with the hub. Sent on every CHR_EVENT_OPENED, so a
 * reconnect re-announces this node without any extra bookkeeping.
 *
 * Wire format per the vwifi v2 standard (see vwifi.h):
 *   [uint32 net len][uint32 VWIFI_HELLO_MAGIC][node_id\0][flags?]
 *
 * The flags byte never carries VWIFI_HELLO_FLAG_PHYSICAL: this is a
 * simulated station, not a real radio, so it must stay subject to the
 * hub's propagation model (synthetic FER drops and RSSI rewrite); only
 * the physical bridge sets that flag to be exempted. It carries
 * VWIFI_HELLO_FLAG_LINKS unless retries=off: the device then draws its own
 * attempts against the hub's link reports (abi/vwifi_link.h).
 */
static void vwifi_ath9k_send_hello(VwifiAth9kState *s)
{
    size_t   id_len;
    uint32_t payload_len, net_len, hello_magic = HELLO_MAGIC;
    uint8_t  hello_buf[4 + 4 + 32 + 1];

    if (!s->node_id || s->node_id[0] == '\0')
        return;

    id_len = strlen(s->node_id) + 1;            /* include NUL */
    if (id_len > sizeof(hello_buf) - 8)
        id_len = sizeof(hello_buf) - 8;

    payload_len = 4 + (uint32_t)id_len + 1;
    net_len     = htonl(payload_len);
    memcpy(hello_buf, &net_len, 4);
    memcpy(hello_buf + 4, &hello_magic, 4);
    memcpy(hello_buf + 8, s->node_id, id_len);
    hello_buf[8 + id_len - 1] = '\0';
    hello_buf[8 + id_len] = (s->model_retries ? VWIFI_HELLO_FLAG_LINKS : 0) |
                            (s->airtime ? VWIFI_HELLO_FLAG_AIR : 0);
    s->links.n = 0;             /* a new hub sends its own report */

    qemu_chr_fe_write_all(&s->chr, hello_buf, 4 + payload_len);
}

/* ================================================================
 *  Chardev callbacks
 * ================================================================ */

/*
 * How many bytes the reassembly buffer can take right now. Returning
 * the real figure is what applies backpressure to the hub; answering
 * with the buffer size regardless would let the chardev overrun it and
 * silently lose the tail of a message, which desynchronises the length
 * prefix and corrupts every frame after it.
 */
static int vwifi_ath9k_chr_can_read(void *opaque)
{
    VwifiAth9kState *s = opaque;

    return (int)(VWIFI_ATH9K_RXBUF_SIZE - s->medium_rxbuf_used);
}

static void vwifi_ath9k_chr_read(void *opaque, const uint8_t *buf, int size)
{
    VwifiAth9kState *s = opaque;
    uint32_t avail = VWIFI_ATH9K_RXBUF_SIZE - s->medium_rxbuf_used;

    if (size <= 0)
        return;
    if ((uint32_t)size > avail)
        size = (int)avail;                      /* can_read should prevent this */

    memcpy(s->medium_rxbuf + s->medium_rxbuf_used, buf, (size_t)size);
    s->medium_rxbuf_used += (uint32_t)size;

    vwifi_ath9k_drain_rxbuf(s);

    /* Draining freed space, so tell the chardev to resume polling. A
     * front end that once answered can_read() with 0 is not polled again
     * until it says so, and the resulting stall is permanent and silent.
     * The buffer holds 32 message slots and a drain leaves at most one
     * partial message, so this should never be load-bearing -- which is
     * exactly why it would go unnoticed if it ever became so. */
    qemu_chr_fe_accept_input(&s->chr);
}

static void vwifi_ath9k_chr_event(void *opaque, QEMUChrEvent ev)
{
    VwifiAth9kState *s = opaque;

    switch (ev) {
    case CHR_EVENT_OPENED:
        s->medium_connected  = true;
        s->medium_rxbuf_used = 0;
        vwifi_ath9k_send_hello(s);
        vwifi_ath9k_announce_channel(s);
        qemu_log_mask(LOG_GUEST_ERROR,
                      "vwifi-ath9k: medium connected "
                      "(node_id=%s, MAC %02x:%02x:%02x:%02x:%02x:%02x)\n",
                      (s->node_id && s->node_id[0]) ? s->node_id : "(auto)",
                      s->our_mac[0], s->our_mac[1], s->our_mac[2],
                      s->our_mac[3], s->our_mac[4], s->our_mac[5]);
        break;
    case CHR_EVENT_CLOSED:
        s->medium_connected  = false;
        s->medium_rxbuf_used = 0;
        qemu_log_mask(LOG_GUEST_ERROR,
                      "vwifi-ath9k: medium disconnected\n");
        break;
    default:
        break;
    }
}

/*
 * Send a frame to the virtual medium via the chardev socket.
 * Wire format: [uint32_t length (network BE)] [vwifi_frame_hdr] [payload]
 */
static void vwifi_ath9k_send_rate(VwifiAth9kState *s, const uint8_t *frame,
                                   uint16_t frame_len, uint8_t rate_code);

/*
 * Tell the hub our channel without putting anything on the air: a header
 * with frame_len 0 (abi/vwifi.h). The hub delivers to each peer only what
 * is on the channel that peer last transmitted on, so a guest running the
 * card in monitor mode (which transmits nothing) would otherwise keep
 * hearing whatever channel its last scan ended on after it retunes.
 */
static void vwifi_ath9k_announce_channel(VwifiAth9kState *s)
{
    struct vwifi_frame_hdr hdr;
    uint8_t buf[4 + VWIFI_HDR_SIZE];

    if (!s->medium_connected || !s->current_channel_freq) {
        return;
    }
    memset(&hdr, 0, sizeof(hdr));
    hdr.magic = VWIFI_MAGIC;
    hdr.version = VWIFI_VERSION;
    memcpy(hdr.tx_mac, s->our_mac, 6);
    hdr.rate_code = VWIFI_DEFAULT_RATE;
    hdr.rssi = VWIFI_DEFAULT_RSSI;
    hdr.tsf_lo = s->tsf_lo;
    hdr.tsf_hi = s->tsf_hi;
    hdr.channel_freq = s->current_channel_freq;
    hdr.channel_flags = s->current_channel_flags;
    stl_be_p(buf, VWIFI_HDR_SIZE);
    memcpy(buf + 4, &hdr, VWIFI_HDR_SIZE);
    if (qemu_chr_fe_write_all(&s->chr, buf, sizeof(buf)) == (int)sizeof(buf)) {
        s->chan_announces++;
        vwifi_ath9k_trace("CHANNEL: announced %u MHz to the hub",
                          s->current_channel_freq);
    }
}

static void vwifi_ath9k_send(VwifiAth9kState *s, const uint8_t *frame,
                              uint16_t frame_len)
{
    vwifi_ath9k_send_rate(s, frame, frame_len, VWIFI_DEFAULT_RATE);
}

static void vwifi_ath9k_send_rate(VwifiAth9kState *s, const uint8_t *frame,
                                   uint16_t frame_len, uint8_t rate_code)
{
    struct vwifi_frame_hdr hdr;
    uint32_t msg_len;
    uint32_t net_len;
    uint8_t sendbuf[4 + VWIFI_HDR_SIZE + VWIFI_MAX_FRAME_SIZE];

    if (!s->medium_connected ||
        frame_len == 0 ||
        frame_len > VWIFI_MAX_FRAME_SIZE) {
        return;
    }

    memset(&hdr, 0, sizeof(hdr));
    hdr.magic = VWIFI_MAGIC;
    hdr.version = VWIFI_VERSION;
    hdr.frame_len = frame_len;
    memcpy(hdr.tx_mac, s->our_mac, 6);
    hdr.rate_code = rate_code;
    hdr.rssi = VWIFI_DEFAULT_RSSI;
    hdr.tsf_lo = s->tsf_lo;
    hdr.tsf_hi = s->tsf_hi;
    hdr.flags = s->tx_hdr_flags & VWIFI_FRAME_F_MASK;
    hdr.channel_freq = s->current_channel_freq;
    hdr.channel_flags = s->current_channel_flags;
    hdr.channel_bond_freq = 0;
    hdr.center_freq1 = 0;  /* AR9285 is 11n only, no VHT */
    hdr.center_freq2 = 0;

    msg_len = (uint32_t)(VWIFI_HDR_SIZE + frame_len);
    net_len = htonl(msg_len);

    /* Build the wire message in a single buffer for atomic write */
    memcpy(sendbuf, &net_len, 4);
    memcpy(sendbuf + 4, &hdr, VWIFI_HDR_SIZE);
    memcpy(sendbuf + 4 + VWIFI_HDR_SIZE, frame, frame_len);

    /*
     * write_all, not write: the hub's stream is length-prefixed, so a
     * partial write desynchronises it and corrupts every frame after
     * this one. There is no "drop the rest of the message" that leaves
     * the peer intact.
     *
     * The cost is honest and unfixed: qemu_chr_fe_write_all() retries
     * EAGAIN with a 100us sleep, so a hub that stops draining this peer
     * stalls the caller -- and the caller is the vCPU thread holding the
     * BQL. That is better than the blocking write() this replaced (a
     * bounded spin rather than an indefinite kernel block) but it is the
     * same failure. Fixing it properly means buffering the remainder and
     * flushing from a qemu_chr_fe_add_watch() callback, which is what a
     * chardev front end is supposed to do and what this is not.
     *
     * A short return means the chardev is gone. Drop the frame; a lost
     * frame is something the medium already models.
     */
    if (qemu_chr_fe_write_all(&s->chr, sendbuf, 4 + msg_len)
            != (int)(4 + msg_len)) {
        vwifi_ath9k_warn("MEDIUM TX: short write, frame dropped");
        return;
    }

    s->tx_frames_to_medium++;
    vwifi_ath9k_trace("MEDIUM TX: %u bytes to medium (total %" PRIu64 ")",
                frame_len, s->tx_frames_to_medium);
}

/* -------------------------------------------------------------------
 *  Hardware crypto offload (CCMP / AES-CCM)
 *
 *  Real ath9k programs keys into the on-chip key cache and the MAC does
 *  CCMP on the data path.  We shadow the key cache in regs[] (the driver's
 *  MMIO writes land there like any other register) and perform the same
 *  AES-CCM transform in software here.  See vwifi_ath9k_crypto.h.
 * ------------------------------------------------------------------- */

/*
 * Reconstruct the 16 octets of key material stored in cache entry `slot`.
 * The layout matches ath_hw_set_keycache_entry(): key0..key4 split as
 * 4/2/4/2/4 little-endian octets.  This is cipher-independent; the caller
 * checks the slot's key type and uses as many octets as that cipher needs.
 */
static void vwifi_ath9k_keycache_material(VwifiAth9kState *s, unsigned slot,
                                          uint8_t key[16])
{
    uint32_t k0, k1, k2, k3, k4;

    k0 = vwifi_ath9k_reg_read_raw(s, AR_KEYTABLE_KEY0(slot));
    k1 = vwifi_ath9k_reg_read_raw(s, AR_KEYTABLE_KEY1(slot)) & 0xffff;
    k2 = vwifi_ath9k_reg_read_raw(s, AR_KEYTABLE_KEY2(slot));
    k3 = vwifi_ath9k_reg_read_raw(s, AR_KEYTABLE_KEY3(slot)) & 0xffff;
    k4 = vwifi_ath9k_reg_read_raw(s, AR_KEYTABLE_KEY4(slot));

    key[0]  = k0;       key[1]  = k0 >> 8;  key[2]  = k0 >> 16; key[3]  = k0 >> 24;
    key[4]  = k1;       key[5]  = k1 >> 8;
    key[6]  = k2;       key[7]  = k2 >> 8;  key[8]  = k2 >> 16; key[9]  = k2 >> 24;
    key[10] = k3;       key[11] = k3 >> 8;
    key[12] = k4;       key[13] = k4 >> 8;  key[14] = k4 >> 16; key[15] = k4 >> 24;
}

/*
 * Reconstruct the 128-bit CCMP key stored in cache entry `slot`.
 * Returns false if the slot is not a valid CCM (AES-CCM) entry.
 */
/* Beacon buffers / TSF (defined with the SWBA timer below). */
static void vwifi_ath9k_beacon_store(VwifiAth9kState *s,
                                     const uint8_t *frame, uint16_t len);
static void vwifi_ath9k_beacon_clear(VwifiAth9kState *s);
static uint64_t vwifi_ath9k_tsf_now(VwifiAth9kState *s);
static void vwifi_ath9k_tsf_set(VwifiAth9kState *s, uint64_t tsf);

static bool vwifi_ath9k_keycache_ccm(VwifiAth9kState *s, unsigned slot,
                                     uint8_t key[16])
{
    if (slot >= AR_KEY_CACHE_SIZE) {
        return false;
    }
    if ((vwifi_ath9k_reg_read_raw(s, AR_KEYTABLE_TYPE(slot)) &
         AR_KEYTABLE_TYPE_MASK) != AR_KEYTABLE_TYPE_CCM) {
        return false;
    }
    vwifi_ath9k_keycache_material(s, slot, key);
    return true;
}

/*
 * Reconstruct the WEP key stored in cache entry `slot`.  Returns the key
 * length in octets (5 = WEP-40, 13 = WEP-104, 16 = WEP-128) or 0 if the slot
 * does not hold a WEP key.  Unused slots read as AR_KEYTABLE_TYPE_CLR (the
 * driver resets every entry to CLR during init), so a genuinely empty slot is
 * rejected here even though WEP-40 happens to be key type 0.
 */
static int vwifi_ath9k_keycache_wep(VwifiAth9kState *s, unsigned slot,
                                    uint8_t key[16])
{
    int keylen;

    if (slot >= AR_KEY_CACHE_SIZE) {
        return 0;
    }
    switch (vwifi_ath9k_reg_read_raw(s, AR_KEYTABLE_TYPE(slot)) &
            AR_KEYTABLE_TYPE_MASK) {
    case AR_KEYTABLE_TYPE_40:  keylen = 5;  break;
    case AR_KEYTABLE_TYPE_104: keylen = 13; break;
    case AR_KEYTABLE_TYPE_128: keylen = 16; break;
    default:                   return 0;
    }
    vwifi_ath9k_keycache_material(s, slot, key);
    return keylen;
}

/*
 * Reconstruct the 128-bit TKIP temporal key stored in cache entry `slot`.
 * Returns false if the slot is not a valid TKIP entry.  Only the temporal key
 * (the cipher key) lives in the main slot, laid out with the same key0..key4
 * split as CCM; the Michael MIC keys the driver programs into the companion
 * slot are not read here because Michael is done in software by mac80211.
 */
static bool vwifi_ath9k_keycache_tkip(VwifiAth9kState *s, unsigned slot,
                                      uint8_t key[16])
{
    if (slot >= AR_KEY_CACHE_SIZE) {
        return false;
    }
    if ((vwifi_ath9k_reg_read_raw(s, AR_KEYTABLE_TYPE(slot)) &
         AR_KEYTABLE_TYPE_MASK) != AR_KEYTABLE_TYPE_TKIP) {
        return false;
    }
    vwifi_ath9k_keycache_material(s, slot, key);
    return true;
}

/*
 * Decrypt a received CCMP MPDU.  On real hardware the MAC performs an
 * associative key-cache lookup (by transmitter address / key id); here we
 * try each populated CCM key and accept the one whose MIC verifies.  Because
 * the CCMP MIC is a cryptographic tag, a wrong key is rejected with
 * overwhelming probability, so this is both robust and faithful to the
 * "hardware picked the right key" behaviour the driver expects.
 *
 * `src` is the encrypted frame; on success the decrypted frame is written to
 * `dst` (same length) and the matching key-cache slot is returned via
 * `*out_keyix`.  Returns false if no key decrypts the frame.
 */
/*
 * Does the key cache hold any key of the kind this frame needs (CCMP/TKIP
 * for an Extended-IV frame, WEP otherwise)? If not, real hardware has a key
 * miss: it hands the frame up still encrypted and without an error, and
 * mac80211 decrypts it in software -- which is how a driver loaded with
 * nohwcrypt=1 (it never programs the cache) does all of its crypto.
 */
static bool vwifi_ath9k_keycache_has(VwifiAth9kState *s, bool ext_iv)
{
    uint8_t key[16];

    for (unsigned slot = 0; slot < AR_KEY_CACHE_SIZE; slot++) {
        if (ext_iv ? (vwifi_ath9k_keycache_ccm(s, slot, key) ||
                      vwifi_ath9k_keycache_tkip(s, slot, key))
                   : vwifi_ath9k_keycache_wep(s, slot, key) > 0) {
            return true;
        }
    }
    return false;
}

/*
 * Is there a hardware key for this transmitter? The key search matches the
 * frame's A2 against each entry's MAC. When a frame fails under every key
 * and none is this station's, that is a key miss too, not a decrypt error:
 * the station uses a cipher the hardware lacks (GCMP-256, say) while other
 * networks on the same radio have CCMP keys loaded.
 */
static bool vwifi_ath9k_keycache_has_ta(VwifiAth9kState *s,
                                        const uint8_t *ta)
{
    uint32_t lo = ta[0] | ta[1] << 8 | ta[2] << 16 | (uint32_t)ta[3] << 24;
    uint32_t hi = ta[4] | ta[5] << 8;

    /* As ath_hw_keysetmac() stores it: 48 bits shifted right by one. */
    lo = lo >> 1 | (hi & 1) << 31;
    hi >>= 1;
    for (unsigned slot = 0; slot < AR_KEY_CACHE_SIZE; slot++) {
        uint32_t m1 = vwifi_ath9k_reg_read_raw(s, AR_KEYTABLE_MAC1(slot));

        if ((vwifi_ath9k_reg_read_raw(s, AR_KEYTABLE_TYPE(slot)) &
             AR_KEYTABLE_TYPE_MASK) != AR_KEYTABLE_TYPE_CLR &&
            (m1 & 0x7fff) == hi && (m1 & AR_KEYTABLE_VALID) &&
            vwifi_ath9k_reg_read_raw(s, AR_KEYTABLE_MAC0(slot)) == lo) {
            return true;
        }
    }
    return false;
}

static bool vwifi_ath9k_rx_decrypt(VwifiAth9kState *s, const uint8_t *src,
                                   uint8_t *dst, int len, uint8_t *out_keyix)
{
    unsigned slot;

    for (slot = 0; slot < AR_KEY_CACHE_SIZE; slot++) {
        uint8_t key[16];

        if (!vwifi_ath9k_keycache_ccm(s, slot, key)) {
            continue;
        }
        memcpy(dst, src, len);
        if (vwifi_ccmp_decrypt_c(&s->ccm, key, dst, len) == 0) {
            *out_keyix = (uint8_t)slot;
            return true;
        }
    }
    return false;
}

/*
 * Decrypt a received WEP MPDU.  WEP carries no cryptographic MIC, only a
 * 32-bit ICV, and the KeyID in the IV header only selects one of the (few)
 * default keys — so, as with CCM, we try each populated WEP slot and accept
 * the one whose ICV verifies.  In practice at most four WEP keys are ever
 * programmed, so the 2^-32 per-slot false-accept rate is negligible.
 */
static bool vwifi_ath9k_rx_decrypt_wep(VwifiAth9kState *s, const uint8_t *src,
                                       uint8_t *dst, int len, uint8_t *out_keyix)
{
    unsigned slot;

    for (slot = 0; slot < AR_KEY_CACHE_SIZE; slot++) {
        uint8_t key[16];
        int keylen = vwifi_ath9k_keycache_wep(s, slot, key);

        if (keylen == 0) {
            continue;
        }
        memcpy(dst, src, len);
        if (vwifi_wep_decrypt(key, keylen, dst, len) == 0) {
            *out_keyix = (uint8_t)slot;
            return true;
        }
    }
    return false;
}

/*
 * Decrypt a received TKIP MPDU.  Like WEP, TKIP has only a 32-bit ICV (the
 * Michael MIC is verified later, in software, by mac80211), so we try each
 * populated TKIP slot and accept the temporal key whose ICV verifies.  The
 * per-packet RC4 key is mixed from the TK, the frame's transmitter address
 * (A2) and the TSC in the TKIP header, all read inside vwifi_tkip_decrypt().
 */
static bool vwifi_ath9k_rx_decrypt_tkip(VwifiAth9kState *s, const uint8_t *src,
                                        uint8_t *dst, int len, uint8_t *out_keyix)
{
    unsigned slot;

    for (slot = 0; slot < AR_KEY_CACHE_SIZE; slot++) {
        uint8_t tk[16];

        if (!vwifi_ath9k_keycache_tkip(s, slot, tk)) {
            continue;
        }
        memcpy(dst, src, len);
        if (vwifi_tkip_decrypt(tk, dst, len) == 0) {
            *out_keyix = (uint8_t)slot;
            return true;
        }
    }
    return false;
}

/*
 * Airtime (property "airtime", default on). Every transmission books the
 * radio: a channel access (AIFS + mean CWmin backoff, best effort), the
 * PPDU at its rate, SIFS and the ACK, again for each attempt; an
 * aggregate's subframes book their bytes, and its last one the access,
 * preamble and BlockAck. A data queue (0-3) whose walk would run more than
 * AIR_FIFO_NS ahead of the booked airtime stops at the next frame (never
 * inside an aggregate) with TXE still set, as a busy QCU would, and
 * air_timer resumes it once half of that is left. So a lower rate costs
 * throughput; before, the medium had no notion of time. Radios on one
 * channel share it: the hub's air reports (abi/vwifi_link.h) move air_free
 * up to the channel's clock.
 */
#define AIR_ACCESS_US   (34 + 68)
#define AIR_FIFO_NS     (4 * 1000 * 1000)

static int64_t vwifi_ath9k_ppdu_ns(uint8_t code, size_t bytes, bool preamble)
{
    int64_t pre = code >= 0x80 ? 40 : (code & 0xf0) == 0x10 ? 192 : 20;
    return (preamble ? pre * 1000 : 0) +
           (int64_t)((double)bytes * 8 * 1000 / vwifi_rate_mbps(code));
}

static void vwifi_ath9k_air_book(VwifiAth9kState *s, int64_t ns)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!s->airtime) {
        return;
    }
    s->air_free = MAX(s->air_free, now) + ns;
    s->air_ns += ns;
}

static bool vwifi_ath9k_air_full(VwifiAth9kState *s, int qnum)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!s->airtime || qnum > 3 || s->air_free - now <= AIR_FIFO_NS) {
        return false;
    }
    if (!s->air_paused) {
        s->air_waits++;
    }
    s->air_paused |= 1u << qnum;
    if (!timer_pending(s->air_timer)) {
        timer_mod(s->air_timer, s->air_free - AIR_FIFO_NS / 2);
    }
    return true;
}

static void vwifi_ath9k_process_tx_queue(VwifiAth9kState *s, int qnum);

static void vwifi_ath9k_air_timer(void *opaque)
{
    VwifiAth9kState *s = opaque;
    uint32_t m = s->air_paused;

    s->air_paused = 0;
    for (int q = 0; m; q++, m >>= 1) {
        if ((m & 1) && (s->regs[AR_Q_TXE / 4] & (1u << q))) {
            vwifi_ath9k_process_tx_queue(s, q);
        }
    }
}

static void vwifi_ath9k_process_tx_queue(VwifiAth9kState *s, int qnum)
{
    bool air_stop = false;
    uint32_t desc_addr = s->tx_queues[qnum].txdp;
    uint32_t ds_link, ds_data, ds_ctl0, ds_ctl1;
    uint16_t frame_len, buf_len;
    int count = 0;

    /*
     * A-MPDU (802.11n) aggregation state, accumulated across the
     * contiguous run of AR_IsAggr subframe descriptors that make up one
     * aggregate.  We record each subframe's sequence number as it is sent
     * and, on the last subframe (AR_IsAggr without AR_MoreAggr), synthesize
     * the immediate Block-Ack that the peer would have returned.  agg_n == 0
     * for every legacy (non-aggregated) frame, so this leaves the legacy
     * TX path unchanged.
     */
    uint16_t agg_seqnos[VWIFI_ATH9K_MAX_AGGR];   /* delivered subframes */
    int      agg_n = 0;
    int      agg_seen = 0;                       /* all subframes */
    uint8_t  agg_rate = 0;                       /* its series-0 rate */
    /*
     * The last descriptor this walk touched. Real QCU hardware keeps its
     * pointer on it after the queue drains, and on the next TXE re-reads
     * its link to find frames the driver appended - which is why ath9k
     * holds that last descriptor back ("holding descriptor") instead of
     * freeing it. Driver-side, TXDP is only written when the queue was
     * empty; every other frame is linked onto the tail and kicked with a
     * bare TXE. Walking from the stale TXDP instead (as this model used
     * to) runs through descriptors the driver has since recycled, can end
     * before the new tail, and leaves frames unsent until ath9k's
     * tx-hang watchdog resets the chip and drops the queue (seen as "TX
     * Path Hang" and "tx failed", capping TCP at ~6 Mbit/s).
     */
    uint32_t last_desc = 0;

    if (desc_addr == 0) {
        return;
    }

    vwifi_ath9k_trace("TX queue %d: DMA walk at 0x%08x", qnum, desc_addr);

    while (desc_addr != 0 && count < ATH9K_VIRT_MAX_DESC_WALK) {
        uint32_t ds_txstatus9;
        /* This frame's attempts (see "Retries" below): by default one,
         * and it got through. */
        bool     tx_delivered = true;
        unsigned tx_attempts = 1, tx_final_idx = 0, tx_final_fails = 0;
        bool     tx_modelled = false;
        uint8_t  air_rate = VWIFI_DEFAULT_RATE;  /* the rate it went at */

        if (pci_dma_read(&s->parent_obj, desc_addr + DESC_OFF_LINK,
                         &ds_link, 4) != 0) {
            break;
        }
        if (pci_dma_read(&s->parent_obj, desc_addr + DESC_OFF_DATA,
                         &ds_data, 4) != 0) {
            break;
        }
        if (pci_dma_read(&s->parent_obj, desc_addr + DESC_OFF_CTL0,
                         &ds_ctl0, 4) != 0) {
            break;
        }
        if (pci_dma_read(&s->parent_obj, desc_addr + DESC_OFF_CTL1,
                         &ds_ctl1, 4) != 0) {
            break;
        }

        ds_link = le32_to_cpu(ds_link);
        ds_data = le32_to_cpu(ds_data);
        ds_ctl0 = le32_to_cpu(ds_ctl0);
        ds_ctl1 = le32_to_cpu(ds_ctl1);

        /*
         * Check if this descriptor was already completed (AR_TxDone).
         * The driver clears status words via cleartxdesc/fill_txdesc
         * before submitting, so if AR_TxDone is set, it's stale.
         */
        if (pci_dma_read(&s->parent_obj, desc_addr + DESC_OFF_TX_STATUS9,
                         &ds_txstatus9, 4) != 0) {
            break;
        }
        last_desc = desc_addr;
        if (le32_to_cpu(ds_txstatus9) & AR_TxDone) {
            /*
             * Already processed — skip to the next descriptor.
             * The driver may have appended new frames after this one.
             */
            if (ds_link == 0) {
                /* End of chain — log this as it may explain beacon stalls */
                if (count == 0) {
                    vwifi_ath9k_trace("TX queue %d: chain end at desc 0x%08x "
                                "(stale, link=0, no new frames)", qnum, desc_addr);
                }
            }
            desc_addr = ds_link;
            continue;
        }

        if (agg_seen == 0 && vwifi_ath9k_air_full(s, qnum)) {
            air_stop = true;                    /* the air is booked ahead */
            break;
        }

        frame_len = ds_ctl0 & AR_FrameLen;
        buf_len   = ds_ctl1 & AR_BufLen;

        vwifi_ath9k_trace("TX desc 0x%08x: link=0x%08x data=0x%08x "
                    "ctl0=0x%08x ctl1=0x%08x frame=%u buf=%u",
                    desc_addr, ds_link, ds_data,
                    ds_ctl0, ds_ctl1, frame_len, buf_len);

        /*
         * Phase 3: Extract the actual frame data from guest memory
         * and forward it to the virtual medium.
         *
         * The ath9k driver may split a single frame across multiple
         * descriptors using AR_TxMore.  We must gather all segments
         * to reconstruct the full frame before sending.
         *
         * The DMA buffers contain:  hdr + padding + body
         * where padding = (hdrlen & 3) bytes for 4-byte alignment.
         * frame_len in ctl0 = OTA length (hdr + body + FCS), no padding.
         * buf_len in ctl1   = DMA length (hdr + padding + body), no FCS.
         *
         * We gather using buf_len, then strip the padding before
         * sending to the medium.
         */
        if (ds_data != 0 && frame_len > 0 &&
            frame_len <= ATH9K_MAX_FRAME_SIZE) {
            /* +MIC headroom so CCMP encryption can append the 8-byte MIC */
            uint8_t frame_buf[ATH9K_MAX_FRAME_SIZE + VWIFI_CCMP_MIC_LEN];
            uint16_t gathered = 0;
            uint16_t seg_len;
            uint32_t seg_desc = desc_addr;
            uint32_t seg_data = ds_data;
            uint32_t seg_ctl1 = ds_ctl1;
            uint32_t seg_link = ds_link;
            int seg_count = 0;

            /* Read TX rate from descriptor ctl3 bits[7:0] (Series 0 rate).
             * This is the hardware rate code the driver selected. */
            uint32_t ds_ctl3 = 0;
            uint8_t tx_rate = VWIFI_DEFAULT_RATE;
            if (pci_dma_read(&s->parent_obj,
                             desc_addr + DESC_OFF_TX_CTL3,
                             &ds_ctl3, 4) == 0) {
                tx_rate = le32_to_cpu(ds_ctl3) & 0xFF;
            }
            /* ath9k fills the rate series only in an aggregate's first
             * subframe descriptor; the rest go at the same rate. */
            if (ds_ctl1 & AR_IsAggr) {
                if (tx_rate) {
                    agg_rate = tx_rate;
                } else {
                    tx_rate = agg_rate;
                }
            }
            if (tx_rate == 0) {
                tx_rate = VWIFI_DEFAULT_RATE;
            }

            /* Read TX encryption type from descriptor ctl6 (AR_EncrType).
             * The driver sets this + the key-cache index (AR_DestIdx) when
             * it wants the hardware crypto engine to encrypt the frame. */
            uint32_t ds_ctl6 = 0;
            uint8_t  encr_type = AR_ENCR_TYPE_CLEAR;
            if (pci_dma_read(&s->parent_obj,
                             desc_addr + DESC_OFF_TX_CTL6,
                             &ds_ctl6, 4) == 0) {
                ds_ctl6 = le32_to_cpu(ds_ctl6);
                encr_type = (ds_ctl6 & AR_EncrType) >> AR_EncrType_S;
            }

            /* Gather segments using buf_len (actual DMA data) */
            while (gathered < ATH9K_MAX_FRAME_SIZE && seg_count < 64) {
                seg_len = seg_ctl1 & AR_BufLen;
                if (seg_len == 0) break;
                if (gathered + seg_len > ATH9K_MAX_FRAME_SIZE)
                    seg_len = ATH9K_MAX_FRAME_SIZE - gathered;

                if (seg_data != 0 &&
                    pci_dma_read(&s->parent_obj, seg_data,
                                 frame_buf + gathered, seg_len) == 0) {
                    gathered += seg_len;
                } else {
                    break;
                }

                /* Mark this segment's descriptor as done */
                if (seg_desc != desc_addr) {
                    uint32_t txs1 = cpu_to_le32(AR_FrmXmitOK);
                    uint32_t txs9 = cpu_to_le32(AR_TxDone);
                    pci_dma_write(&s->parent_obj,
                                  seg_desc + DESC_OFF_TX_STATUS1,
                                  &txs1, 4);
                    pci_dma_write(&s->parent_obj,
                                  seg_desc + DESC_OFF_TX_STATUS9,
                                  &txs9, 4);
                    count++;
                }

                /* If AR_TxMore is NOT set, this is the last segment */
                if (!(seg_ctl1 & AR_TxMore)) break;

                /* Follow link to next segment descriptor */
                if (seg_link == 0) break;
                seg_desc = seg_link;
                seg_count++;

                /* Read next segment's fields */
                if (pci_dma_read(&s->parent_obj,
                                 seg_desc + DESC_OFF_LINK,
                                 &seg_link, 4) != 0) break;
                if (pci_dma_read(&s->parent_obj,
                                 seg_desc + DESC_OFF_DATA,
                                 &seg_data, 4) != 0) break;
                if (pci_dma_read(&s->parent_obj,
                                 seg_desc + DESC_OFF_CTL1,
                                 &seg_ctl1, 4) != 0) break;
                seg_link = le32_to_cpu(seg_link);
                seg_data = le32_to_cpu(seg_data);
                seg_ctl1 = le32_to_cpu(seg_ctl1);
            }

            if (gathered > 0) {
                /*
                 * A-MPDU: record this subframe's 802.11 sequence number
                 * for the Block-Ack bitmap we write on the last subframe.
                 * The Sequence Control field is in the (unencrypted,
                 * unpadded-prefix) header, so reading it here — before the
                 * crypto/padding transforms below — is safe.
                 */
                /*
                 * Retries (abi/vwifi_link.h). A unicast frame that wants
                 * an ACK, to an address the hub's link report covers: draw
                 * its attempts the way the hardware makes them - each rate
                 * series in turn, AR_XmitDataTries times - and send it only
                 * if one got through. An aggregate's subframe gets one
                 * attempt at series 0: the BlockAck reports the ones that
                 * failed and ath9k retries those in a later aggregate.
                 */
                const struct vwifi_link_entry *lk = NULL;
                if (s->model_retries && gathered >= 10 &&
                    !(ds_ctl1 & AR_NoAck) && !(frame_buf[4] & 1)) {
                    lk = vwifi_links_find(&s->links, frame_buf + 4);
                }
                if (lk) {
                    uint32_t ds_ctl2 = 0;
                    pci_dma_read(&s->parent_obj, desc_addr + DESC_OFF_TX_CTL2,
                                 &ds_ctl2, 4);
                    ds_ctl2 = le32_to_cpu(ds_ctl2);
                    tx_modelled = true;
                    tx_delivered = false;
                    tx_attempts = 0;
                    tx_final_idx = 0;
                    tx_final_fails = 0;
                    for (int ser = 0; ser < 4 && !tx_delivered; ser++) {
                        unsigned tries = (ds_ctl2 >> (16 + 4 * ser)) & 0xF;
                        uint8_t r = (le32_to_cpu(ds_ctl3) >> (8 * ser)) & 0xFF;
                        if (ds_ctl1 & AR_IsAggr) {
                            tries = ser == 0;
                            r = tx_rate;
                        } else if (ser == 0 && (tries == 0 || r == 0)) {
                            tries = 1;              /* malformed: one try */
                            r = tx_rate;
                        }
                        if (tries == 0 || r == 0) {
                            break;
                        }
                        tx_final_idx = ser;
                        for (unsigned t = 0; t < tries; t++) {
                            tx_attempts++;
                            if (g_random_double() >= vwifi_link_fail(lk, r)) {
                                tx_delivered = true;
                                tx_final_fails = t;
                                tx_rate = r;
                                break;
                            }
                            tx_final_fails = t + 1;
                        }
                    }
                    s->tx_modelled++;
                    if (tx_attempts > 1) {
                        s->tx_retries += tx_attempts - 1;
                    }
                    if (!tx_delivered) {
                        /* An aggregate's subframe isn't lost: ath9k sends
                         * it again (one more attempt). */
                        if (ds_ctl1 & AR_IsAggr) {
                            s->tx_retries++;
                        } else {
                            s->tx_failed++;
                        }
                    }
                }

                air_rate = tx_rate;
                if (ds_ctl1 & AR_IsAggr) {
                    agg_seen++;
                    if (tx_delivered && agg_n < VWIFI_ATH9K_MAX_AGGR) {
                        agg_seqnos[agg_n++] =
                            vwifi_ath9k_frame_seqno(frame_buf, gathered);
                    }
                }

                /*
                 * Strip padding inserted by the driver.
                 * Padding = (hdrlen & 3) bytes after the 802.11 header.
                 * hdrlen is determined from the Frame Control field.
                 */
                uint16_t send_len = gathered;
                if (gathered >= 2) {
                    uint16_t fc = frame_buf[0] | (frame_buf[1] << 8);
                    uint8_t ftype = (fc >> 2) & 3;
                    uint8_t stype = (fc >> 4) & 0xF;
                    uint16_t hdrlen = 24; /* default */
                    /* Data frames with QoS have 26-byte header */
                    if (ftype == 2 && (stype & 0x8))
                        hdrlen = 26;
                    /* 4-addr (WDS) adds 6 bytes */
                    if ((fc & 0x0300) == 0x0300) /* ToDS + FromDS */
                        hdrlen += 6;
                    uint8_t padsize = hdrlen & 3;
                    if (padsize > 0 && gathered > hdrlen + padsize) {
                        /* Remove padding bytes after header */
                        memmove(frame_buf + hdrlen,
                                frame_buf + hdrlen + padsize,
                                gathered - hdrlen - padsize);
                        send_len = gathered - padsize;
                    }
                }

                /*
                 * Hardware crypto offload: if the driver flagged this frame
                 * for encryption (valid key-cache index + an encr type) and it
                 * carries the Protected bit, run the transform the AR9285
                 * crypto engine would — encrypt the payload in place and append
                 * the cipher's trailer.  mac80211 has already inserted the IV
                 * header (CCMP header for AES, 4-byte WEP IV for WEP) because
                 * ath9k advertises IEEE80211_KEY_FLAG_GENERATE_IV; the driver's
                 * frame_len already reserves the trailer (MIC / ICV).
                 */
                if ((ds_ctl0 & AR_DestIdxValid) &&
                    encr_type == AR_ENCR_TYPE_AES &&
                    vwifi_dot11_protected(frame_buf, send_len)) {
                    unsigned keyix = (ds_ctl1 & AR_DestIdx) >> AR_DestIdx_S;
                    uint8_t key[16];

                    if (vwifi_ath9k_keycache_ccm(s, keyix, key)) {
                        int enc_len = send_len;
                        if (vwifi_ccmp_encrypt_c(&s->ccm, key, frame_buf,
                                                 &enc_len,
                                                 (int)sizeof(frame_buf)) == 0) {
                            vwifi_ath9k_trace("TX CCMP encrypt keyix=%u "
                                        "%u -> %d bytes", keyix, send_len,
                                        enc_len);
                            send_len = enc_len;
                        } else {
                            vwifi_ath9k_warn("TX CCMP encrypt failed "
                                        "(keyix=%u len=%u)", keyix, send_len);
                        }
                    } else {
                        vwifi_ath9k_warn("TX: no CCM key at cache slot %u",
                                    keyix);
                    }
                } else if ((ds_ctl0 & AR_DestIdxValid) &&
                           encr_type == AR_ENCR_TYPE_WEP &&
                           vwifi_dot11_protected(frame_buf, send_len)) {
                    unsigned keyix = (ds_ctl1 & AR_DestIdx) >> AR_DestIdx_S;
                    uint8_t key[16];
                    int keylen = vwifi_ath9k_keycache_wep(s, keyix, key);

                    if (keylen > 0) {
                        int enc_len = send_len;
                        if (vwifi_wep_encrypt(key, keylen, frame_buf, &enc_len,
                                              (int)sizeof(frame_buf)) == 0) {
                            vwifi_ath9k_trace("TX WEP encrypt keyix=%u "
                                        "%u -> %d bytes", keyix, send_len,
                                        enc_len);
                            send_len = enc_len;
                        } else {
                            vwifi_ath9k_warn("TX WEP encrypt failed "
                                        "(keyix=%u len=%u)", keyix, send_len);
                        }
                    } else {
                        vwifi_ath9k_warn("TX: no WEP key at cache slot %u",
                                    keyix);
                    }
                } else if ((ds_ctl0 & AR_DestIdxValid) &&
                           encr_type == AR_ENCR_TYPE_TKIP &&
                           vwifi_dot11_protected(frame_buf, send_len)) {
                    unsigned keyix = (ds_ctl1 & AR_DestIdx) >> AR_DestIdx_S;
                    uint8_t tk[16];

                    if (vwifi_ath9k_keycache_tkip(s, keyix, tk)) {
                        int enc_len = send_len;
                        if (vwifi_tkip_encrypt(tk, frame_buf, &enc_len,
                                               (int)sizeof(frame_buf)) == 0) {
                            vwifi_ath9k_trace("TX TKIP encrypt keyix=%u "
                                        "%u -> %d bytes", keyix, send_len,
                                        enc_len);
                            send_len = enc_len;
                        } else {
                            vwifi_ath9k_warn("TX TKIP encrypt failed "
                                        "(keyix=%u len=%u)", keyix, send_len);
                        }
                    } else {
                        vwifi_ath9k_warn("TX: no TKIP key at cache slot %u",
                                    keyix);
                    }
                }

                /*
                 * Use frame_len - FCS_LEN as the authoritative OTA
                 * frame size.  buf_len (used for DMA gathering) may
                 * include extra alignment bytes beyond the real frame.
                 * Sending those extra bytes corrupts trailing IEs and
                 * causes mac80211 to flag the beacon as corrupt.
                 *
                 * For an encrypted frame the driver's frame_len already
                 * accounts for the appended MIC (bf_frmlen includes
                 * IEEE80211_CCMP_MIC_LEN), so ota_len == send_len here and
                 * the cap below leaves the ciphertext + MIC intact.
                 */
                uint16_t ota_len = frame_len > 4 ? frame_len - 4 : 0;
                if (ota_len > 0 && ota_len < send_len) {
                    send_len = ota_len;
                }
                if (send_len > 0 && tx_delivered) {
                    /* A-MPDU subframe: mark it on the medium, so the
                     * recipient sees the aggregate and answers its end
                     * with a BlockAck (abi/vwifi.h). */
                    if (ds_ctl1 & AR_IsAggr) {
                        if (agg_n == 1) {     /* first one sent */
                            s->tx_ampdu_ref++;
                        }
                        s->tx_hdr_flags = VWIFI_FRAME_F_AMPDU |
                            ((uint32_t)s->tx_ampdu_ref <<
                             VWIFI_FRAME_F_AMPDU_REF_SHIFT) |
                            ((ds_ctl1 & AR_MoreAggr) ? 0
                                                     : VWIFI_FRAME_F_AMPDU_LAST);
                    }
                    if (tx_modelled) {
                        /* The attempt that got through (retries above):
                         * the hub doesn't draw it again. The Retry bit is
                         * outside CCMP's AAD, so setting it now is fine. */
                        s->tx_hdr_flags |= VWIFI_FRAME_F_DELIVERED;
                        if (tx_attempts > 1 && send_len >= 2) {
                            frame_buf[1] |= 0x08;
                        }
                    }
                    vwifi_ath9k_send_rate(s, frame_buf, send_len, tx_rate);
                    s->tx_hdr_flags = 0;

                    /*
                     * Cache beacon frames for auto-retransmit.
                     * Beacon = management frame (type 0) subtype 8.
                     * Frame Control: bits[3:2]=type, bits[7:4]=subtype.
                     * Beacon FC byte 0: 0x80 (subtype=8, type=0).
                     */
                    if (send_len >= 24 && send_len <= VWIFI_ATH9K_BCN_MAX &&
                        (frame_buf[0] & 0xFC) == 0x80) {
                        vwifi_ath9k_beacon_store(s, frame_buf, send_len);
                    }
                }
            }

            /* Update desc_addr to skip past any extra segment descs */
            if (seg_count > 0 && seg_desc != desc_addr) {
                desc_addr = seg_desc;
                ds_link = seg_link;
            }
        }

        /* Write TX completion status.
         *
         * The ath9k driver reads these to determine:
         *   - Whether the frame was ACKed (status1: AR_FrmXmitOK)
         *   - Which rate series was used (status1: AR_FinalTxIdx)
         *   - How many retries occurred (status1: AR_DataFailCnt)
         *   - RSSI of the received ACK (status0/5: AR_TxRSSI fields)
         *   - Whether TX is complete (status9: AR_TxDone)
         *
         * We report: success on first attempt at series 0, with a
         * realistic ACK RSSI.  This gives the rate control algorithm
         * (minstrel_ht) accurate feedback so it can ramp up rates.
         */
        {
            /*
             * ACK RSSI: use the medium default RSSI converted to
             * the unsigned 0..127 range the hardware uses.
             */
            uint8_t ack_rssi = (uint8_t)((int)(VWIFI_DEFAULT_RSSI) + 95);

            /* status0: per-chain TX RSSI for the received ACK
             *   AR_TxRSSIAnt00[7:0] = chain 0 RSSI */
            uint32_t s0 = (uint32_t)ack_rssi & 0xFF;

            /* status9: AR_TxDone (driver polls this for completion) */
            uint32_t s9 = AR_TxDone;

            /*
             * A-MPDU Block-Ack completion.  On the aggregate's last
             * subframe (AR_IsAggr set, AR_MoreAggr clear) report the
             * immediate BlockAck the peer would have returned: set
             * AR_TxBaStatus in status0, the per-subframe ACK bitmap in
             * status3/4, and the BA window start in AR_SeqNum (status9).
             * ath_tx_complete_aggr() reads exactly these from this
             * (bf_lastbf) descriptor; the intermediate subframes' status
             * words are never consulted, so they keep the plain
             * AR_TxDone/AR_FrmXmitOK written above/below.
             */
            bool agg_end = (ds_ctl1 & AR_IsAggr) && !(ds_ctl1 & AR_MoreAggr);
            bool agg_lost = agg_end && agg_seen > 0 && agg_n == 0;
            if (agg_end && agg_n > 0) {
                uint16_t seq_st;
                uint32_t ba_low, ba_high;

                vwifi_ath9k_ba_bitmap(agg_seqnos, agg_n,
                                      &seq_st, &ba_low, &ba_high);

                s0 |= AR_TxBaStatus;
                s9 |= ((uint32_t)seq_st << AR_SeqNum_S) & AR_SeqNum;

                uint32_t txs3 = cpu_to_le32(ba_low);
                uint32_t txs4 = cpu_to_le32(ba_high);
                pci_dma_write(&s->parent_obj,
                              desc_addr + DESC_OFF_TX_STATUS3,
                              &txs3, 4);
                pci_dma_write(&s->parent_obj,
                              desc_addr + DESC_OFF_TX_STATUS4,
                              &txs4, 4);

                vwifi_ath9k_trace("TX A-MPDU complete: %d of %d subframes, "
                            "seq_st=%u ba=%08x%08x", agg_n, agg_seen, seq_st,
                            ba_high, ba_low);
            }
            if (agg_end) {
                agg_n = 0;  /* aggregate finished; ready for the next one */
                agg_seen = 0;
            }

            uint32_t txs0 = cpu_to_le32(s0);

            /* status1: frame status
             *   AR_FrmXmitOK (bit 0): ACKed. Without retry modelling,
             *   always, on the first try at series 0.
             *   AR_DataFailCnt[11:8]: failed tries at the final series.
             *   AR_ExcessiveRetries: every try failed.
             * status9: AR_FinalTxIdx[22:21], the series it ended on.
             * An aggregate's outcome is its BlockAck (above); if not one
             * subframe got through there is none, and the aggregate is
             * reported failed - "ok" without a BlockAck makes ath9k
             * reset the station. */
            uint32_t st1;
            if (agg_lost || (!tx_delivered && !(ds_ctl1 & AR_IsAggr))) {
                st1 = AR_ExcessiveRetries;
            } else {
                st1 = AR_FrmXmitOK;
            }
            if (!(ds_ctl1 & AR_IsAggr)) {
                st1 |= ((uint32_t)MIN(tx_final_fails, 15u) << AR_DataFailCnt_S) &
                       AR_DataFailCnt;
                s9 |= ((uint32_t)tx_final_idx << AR_FinalTxIdx_S) & AR_FinalTxIdx;
            }
            uint32_t txs1 = cpu_to_le32(st1);

            /* status5: combined TX RSSI for rate control
             *   AR_TxRSSIAnt10[7:0] = chain 1 RSSI (same for single-chain)
             *   AR_TxRSSICombined[31:24] = combined RSSI */
            uint32_t txs5 = cpu_to_le32(
                ((uint32_t)ack_rssi & 0xFF) |
                ((uint32_t)ack_rssi << AR_TxRSSICombined_S));

            uint32_t txs9 = cpu_to_le32(s9);

            pci_dma_write(&s->parent_obj,
                          desc_addr + DESC_OFF_TX_STATUS0,
                          &txs0, 4);
            pci_dma_write(&s->parent_obj,
                          desc_addr + DESC_OFF_TX_STATUS1,
                          &txs1, 4);
            pci_dma_write(&s->parent_obj,
                          desc_addr + DESC_OFF_TX_STATUS5,
                          &txs5, 4);
            pci_dma_write(&s->parent_obj,
                          desc_addr + DESC_OFF_TX_STATUS9,
                          &txs9, 4);

            if (ds_ctl1 & AR_IsAggr) {
                vwifi_ath9k_air_book(s, vwifi_ath9k_ppdu_ns(air_rate,
                                                            frame_len + 8, false));
                if (agg_end) {
                    vwifi_ath9k_air_book(s, (AIR_ACCESS_US + 40 + 16 + 32) * 1000);
                }
            } else {
                bool ack = !(ds_ctl1 & AR_NoAck);
                vwifi_ath9k_air_book(s, (int64_t)MAX(tx_attempts, 1u) *
                    ((AIR_ACCESS_US + (ack ? 16 + 28 : 0)) * 1000 +
                     vwifi_ath9k_ppdu_ns(air_rate, frame_len, true)));
            }
        }

        s->tx_frames_processed++;
        count++;
        desc_addr = ds_link;
    }

    if (count > 0) {
        s->isr_s0 |= (1 << qnum);
        vwifi_ath9k_raise_irq(s, AR_ISR_TXOK);
    }

    if (air_stop) {             /* parked on the next frame; TXE stays set */
        s->tx_queues[qnum].txdp = desc_addr;
        return;
    }

    /* Park the queue pointer like the hardware does: on the next
     * unprocessed descriptor if the walk stopped early, else on the
     * last one (its link is followed on the next TXE). */
    if (desc_addr != 0) {
        s->tx_queues[qnum].txdp = desc_addr;
    } else if (last_desc != 0) {
        s->tx_queues[qnum].txdp = last_desc;
    }

    s->tx_queues[qnum].enabled = false;
    s->regs[AR_Q_TXE / 4] &= ~(1 << qnum);
}

/* -------------------------------------------------------------------
 *  RX DMA – Beacon injection
 * ------------------------------------------------------------------- */
static const uint8_t vwifi_ath9k_beacon_template[] = {
    /* Frame Control: beacon */
    0x80, 0x00,
    /* Duration */
    0x00, 0x00,
    /* DA: broadcast */
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    /* SA: our MAC */
    0x00, 0x03, 0x7F, 0xAA, 0xBB, 0xCC,
    /* BSSID */
    0x00, 0x03, 0x7F, 0xAA, 0xBB, 0xCC,
    /* Seq Control (patched) */
    0x00, 0x00,
    /* Timestamp (8 bytes, patched) */
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    /* Beacon Interval: 100 TU */
    0x64, 0x00,
    /* Capability: ESS + short preamble + short slot */
    0x21, 0x04,
    /* SSID: tag=0, len=8 */
    0x00, 0x08,
    'a', 't', 'h', '9', 'k', 'v', 'i', 'r',
    /* Supported Rates: tag=1, len=8 */
    0x01, 0x08,
    0x82, 0x84, 0x8B, 0x96, 0x0C, 0x18, 0x30, 0x48,
    /* DS Parameter Set: tag=3, len=1, chan=1 */
    0x03, 0x01, 0x01,
    /* FCS placeholder */
    0x00, 0x00, 0x00, 0x00,
};
#define VWIFI_ATH9K_BEACON_SIZE  sizeof(vwifi_ath9k_beacon_template)

static void vwifi_ath9k_inject_beacon(VwifiAth9kState *s)
{
    uint32_t desc_addr, ds_link, ds_data, ds_ctl1;
    uint8_t  beacon[VWIFI_ATH9K_BEACON_SIZE];
    uint32_t rx_status[9];
    uint16_t seq_num;

    if (!s->rx_enabled || s->rxdp == 0) {
        return;
    }

    desc_addr = s->rxdp;

    if (pci_dma_read(&s->parent_obj, desc_addr + DESC_OFF_LINK,
                     &ds_link, 4) != 0 ||
        pci_dma_read(&s->parent_obj, desc_addr + DESC_OFF_DATA,
                     &ds_data, 4) != 0 ||
        pci_dma_read(&s->parent_obj, desc_addr + DESC_OFF_CTL1,
                     &ds_ctl1, 4) != 0) {
        return;
    }

    ds_link = le32_to_cpu(ds_link);
    ds_data = le32_to_cpu(ds_data);
    if (ds_data == 0) return;

    /* Advance TSF (microseconds) */
    s->tsf_lo += ATH9K_BEACON_INTERVAL_MS * 1000;
    if (s->tsf_lo < ATH9K_BEACON_INTERVAL_MS * 1000) {
        s->tsf_hi++;
    }

    /* Build beacon */
    memcpy(beacon, vwifi_ath9k_beacon_template, VWIFI_ATH9K_BEACON_SIZE);
    beacon[24] = (uint8_t)(s->tsf_lo);
    beacon[25] = (uint8_t)(s->tsf_lo >> 8);
    beacon[26] = (uint8_t)(s->tsf_lo >> 16);
    beacon[27] = (uint8_t)(s->tsf_lo >> 24);
    beacon[28] = (uint8_t)(s->tsf_hi);
    beacon[29] = (uint8_t)(s->tsf_hi >> 8);
    beacon[30] = (uint8_t)(s->tsf_hi >> 16);
    beacon[31] = (uint8_t)(s->tsf_hi >> 24);
    seq_num = (uint16_t)(s->rx_frames_injected & 0xFFF) << 4;
    beacon[22] = (uint8_t)(seq_num);
    beacon[23] = (uint8_t)(seq_num >> 8);

    /* Write beacon to guest buffer */
    pci_dma_write(&s->parent_obj, ds_data, beacon, VWIFI_ATH9K_BEACON_SIZE);

    /* Build RX status words */
    memset(rx_status, 0, sizeof(rx_status));
    rx_status[0] = cpu_to_le32(
        (40 & 0xFF) | ((uint32_t)ATH9K_RATE_6M << 24));
    rx_status[1] = cpu_to_le32(VWIFI_ATH9K_BEACON_SIZE & AR_DataLen);
    rx_status[2] = cpu_to_le32(s->tsf_lo);
    rx_status[4] = cpu_to_le32((40 & 0xFF) | ((uint32_t)40 << 24));
    rx_status[8] = cpu_to_le32(AR_RxDone | AR_RxFrameOK);

    pci_dma_write(&s->parent_obj, desc_addr + DESC_OFF_RX_STATUS0,
                  rx_status, sizeof(rx_status));

    s->rx_frames_injected++;

    /* Advance RX descriptor pointer */
    if (ds_link != 0) {
        s->rxdp = ds_link;
    } else {
        /* Lazy RXEOL — same as inject_rx_frame */
        s->rxdp_ring_empty = true;
    }

    /* Beacons are low-rate; always deliver IRQ immediately */
    vwifi_ath9k_raise_irq(s, AR_ISR_RXOK);
}

/* -------------------------------------------------------------------
 *  Beacon timer
 * ------------------------------------------------------------------- */
static void vwifi_ath9k_beacon_timer_cb(void *opaque)
{
    VwifiAth9kState *s = VWIFI_ATH9K(opaque);
    if (!s->beacon_timer_active || !s->rx_enabled) return;
    vwifi_ath9k_inject_beacon(s);
    timer_mod(s->beacon_timer,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
              ATH9K_BEACON_INTERVAL_MS);
}

static void vwifi_ath9k_beacon_timer_start(VwifiAth9kState *s)
{
    if (s->beacon_timer_active) return;
    s->beacon_timer_active = true;
    timer_mod(s->beacon_timer,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
              ATH9K_BEACON_INTERVAL_MS);
    vwifi_ath9k_trace("Beacon timer started");
}

static void vwifi_ath9k_beacon_timer_stop(VwifiAth9kState *s)
{
    if (!s->beacon_timer_active) return;
    s->beacon_timer_active = false;
    s->swba_pending = false;
    vwifi_ath9k_beacon_clear(s);
    s->last_beacon_tx_ms = 0;
    timer_del(s->beacon_timer);
}

/* -------------------------------------------------------------------
 *  SWBA (Software Beacon Alert) timer
 *
 *  On real hardware the MAC fires AR_ISR_SWBA at each TBTT.
 *  The kernel's beacon tasklet then builds a beacon frame, sets up
 *  the TX descriptor, and writes AR_Q_TXE to transmit it.
 *  We emulate this by firing SWBA periodically so the driver sends
 *  real beacons through our TX DMA path → medium.
 * ------------------------------------------------------------------- */
/* The free-running TSF the driver reads (AR_TSF_L32/U32). */
static uint64_t vwifi_ath9k_tsf_now(VwifiAth9kState *s)
{
    return (uint64_t)(qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) +
                      s->tsf_offset_us);
}

static void vwifi_ath9k_tsf_set(VwifiAth9kState *s, uint64_t tsf)
{
    s->tsf_offset_us = (int64_t)tsf - qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);
}

static void vwifi_ath9k_beacon_clear(VwifiAth9kState *s)
{
    for (unsigned i = 0; i < VWIFI_ATH9K_BCN_SLOTS; i++) {
        s->bcn[i].len = 0;
    }
}

/* Remember the beacon the driver just sent, keyed by its BSSID (Addr3). */
static void vwifi_ath9k_beacon_store(VwifiAth9kState *s,
                                     const uint8_t *frame, uint16_t len)
{
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    int slot = -1;

    for (unsigned i = 0; i < VWIFI_ATH9K_BCN_SLOTS && slot < 0; i++) {
        if (s->bcn[i].len && !memcmp(s->bcn[i].frame + 16, frame + 16, 6)) {
            slot = i;                               /* same BSS: refresh */
        }
    }
    for (unsigned i = 0; i < VWIFI_ATH9K_BCN_SLOTS && slot < 0; i++) {
        if (!s->bcn[i].len) {
            slot = i;                               /* new BSS: free slot */
        }
    }
    if (slot < 0) {                                 /* full: evict oldest */
        slot = 0;
        for (unsigned i = 1; i < VWIFI_ATH9K_BCN_SLOTS; i++) {
            if (s->bcn[i].driver_ms < s->bcn[slot].driver_ms) {
                slot = i;
            }
        }
    }
    memcpy(s->bcn[slot].frame, frame, len);
    s->bcn[slot].len = len;
    s->bcn[slot].driver_ms = now;
    s->bcn[slot].sent_ms = now;
    s->last_beacon_tx_ms = now;
}

/*
 * Each beacon interval, put every BSS's beacon on the medium that the driver
 * hasn't itself sent this interval. A multi-BSS ath9k staggers its vifs over
 * ATH_BCBUF slots and SWBA is paced well below the per-slot rate here, so
 * without this each BSS would beacon only now and then.
 */
static void vwifi_ath9k_beacon_replay(VwifiAth9kState *s)
{
    int64_t now = qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL);
    uint64_t tsf = vwifi_ath9k_tsf_now(s);

    if (!s->medium_connected) {
        return;
    }
    for (unsigned i = 0; i < VWIFI_ATH9K_BCN_SLOTS; i++) {
        if (!s->bcn[i].len) {
            continue;
        }
        if (now - s->bcn[i].driver_ms > VWIFI_ATH9K_BCN_EXPIRE_MS) {
            s->bcn[i].len = 0;          /* vif gone: stop beaconing it */
            continue;
        }
        if (now - s->bcn[i].sent_ms < ATH9K_BEACON_INTERVAL_MS - 10) {
            continue;
        }
        if (s->bcn[i].len >= 32) {
            for (int b = 0; b < 8; b++) {
                s->bcn[i].frame[24 + b] = (uint8_t)(tsf >> (8 * b));
            }
        }
        vwifi_ath9k_send(s, s->bcn[i].frame, s->bcn[i].len);
        s->bcn[i].sent_ms = now;
    }
}

static void vwifi_ath9k_swba_timer_cb(void *opaque)
{
    VwifiAth9kState *s = VWIFI_ATH9K(opaque);
    if (!s->swba_timer_active) return;

    /* Advance TSF (microseconds) */
    s->tsf_lo += ATH9K_BEACON_INTERVAL_MS * 1000;
    if (s->tsf_lo < ATH9K_BEACON_INTERVAL_MS * 1000) {
        s->tsf_hi++;
    }

    /*
     * Self-pacing SWBA delivery.
     *
     * On each timer tick (every 100ms virtual time), we either:
     * (a) Clear swba_pending from the previous tick, OR
     * (b) Raise a new SWBA if the previous one was already cleared.
     *
     * This guarantees at most ONE SWBA per 100ms interval.  Without
     * this, the driver's ISR write-to-clear acknowledges SWBA almost
     * instantly, allowing the next timer tick to fire another SWBA
     * before the driver finishes its ISR handler.  Under load, this
     * creates 30-60 SWBA interrupts between data TX events, starving
     * data and beacon transmission until the link dies.
     *
     * By clearing swba_pending only here (not on ISR write-to-clear),
     * the timer itself paces delivery: raise on tick N, clear on tick
     * N+1, raise on tick N+2, etc.  Worst case: 5 SWBAs/sec (every
     * other tick).  The driver tolerates missed beacons easily.
     */
    if (s->swba_pending) {
        /* Previous SWBA still in flight — just acknowledge it now */
        s->swba_pending = false;
    } else {
        /* Raise new SWBA */
        s->swba_pending = true;
        vwifi_ath9k_raise_irq(s, AR_ISR_SWBA);
    }

    /*
     * Beacon buffers: like real hardware, whose preloaded beacon buffer the
     * MAC transmits at each TBTT regardless of driver involvement, re-send
     * each BSS's latest beacon every interval the driver didn't. This also
     * keeps the link alive during TCP stalls where the driver's beacon
     * tasklet can't produce new beacons because the TX chain is stale.
     */
    vwifi_ath9k_beacon_replay(s);

    timer_mod(s->swba_timer,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
              ATH9K_BEACON_INTERVAL_MS);
}

static void vwifi_ath9k_swba_timer_start(VwifiAth9kState *s)
{
    if (s->swba_timer_active) return;
    s->swba_timer_active = true;
    timer_mod(s->swba_timer,
              qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) +
              ATH9K_BEACON_INTERVAL_MS);
    vwifi_ath9k_trace("SWBA timer started");
}

static void vwifi_ath9k_swba_timer_stop(VwifiAth9kState *s)
{
    if (!s->swba_timer_active) return;
    s->swba_timer_active = false;
    timer_del(s->swba_timer);
    vwifi_ath9k_trace("SWBA timer stopped");
}

static inline bool in_range(hwaddr addr, uint32_t base, uint32_t count)
{
    return addr >= base && addr < base + count * 4;
}

/* -------------------------------------------------------------------
 *  Phase 3: RX injection from virtual medium
 *
 *  When a frame arrives from the medium (another VM), inject it into
 *  the RX DMA path the same way beacons are injected.
 * ------------------------------------------------------------------- */
/*
 * Inject one received frame into the RX descriptor ring.  Returns true if a
 * frame was written into a descriptor (the caller batches these and raises a
 * single RXOK once the whole burst is drained — see
 * vwifi_ath9k_drain_rxbuf).
 * Returns false when nothing was injected (RX disabled, ring empty/RXEOL, or
 * a DMA error); RXEOL is still raised inline as it is an error condition, not
 * a normal completion.
 */
static bool vwifi_ath9k_inject_rx_frame(VwifiAth9kState *s,
                                  const struct vwifi_frame_hdr *hdr,
                                  const uint8_t *frame, uint16_t frame_len)
{
    uint32_t desc_addr, ds_link, ds_data, ds_ctl1;
    uint32_t rx_status[9];
    uint8_t  rssi_u8;
    uint16_t rx_len;  /* length reported in RX status (includes FCS) */

    if (!s->rx_enabled || s->rxdp == 0) {
        return false;
    }

    desc_addr = s->rxdp;

    /*
     * Lazy RXEOL: if the ring was empty on the last inject, re-read
     * ds_link from the current descriptor.  The driver's RXOK tasklet
     * may have processed the previous frame, recycled its descriptor,
     * and relinked it — giving us a new ds_link to follow.
     */
    if (s->rxdp_ring_empty) {
        if (pci_dma_read(&s->parent_obj, desc_addr + DESC_OFF_LINK,
                         &ds_link, 4) != 0) {
            return false;
        }
        ds_link = le32_to_cpu(ds_link);
        if (ds_link != 0) {
            /* Driver relinked — advance past the already-written descriptor */
            vwifi_ath9k_trace("RX ring refilled: 0x%08x -> 0x%08x",
                        desc_addr, ds_link);
            s->rxdp = ds_link;
            s->rxdp_ring_empty = false;
            desc_addr = ds_link;
        } else {
            /*
             * Still empty: the frame is lost (overrun) and RXEOL is
             * raised. The DMA engine stays parked on this descriptor and
             * resumes once the driver links a new one onto it -- the
             * driver's RX tasklet does that and nothing more (it never
             * writes AR_CR_RXE again), so RX must stay enabled here.
             * Turning it off left the radio deaf until the next full
             * reset after any burst that outran the driver: beacon loss
             * and a dead link under load.
             */
            vwifi_ath9k_trace("RX ring still empty at 0x%08x — RXEOL", desc_addr);
            vwifi_ath9k_raise_irq(s, AR_ISR_RXEOL);
            s->rx_overruns++;
            return false;
        }
    }

    /* Read the current RX descriptor */
    if (pci_dma_read(&s->parent_obj, desc_addr + DESC_OFF_LINK,
                     &ds_link, 4) != 0 ||
        pci_dma_read(&s->parent_obj, desc_addr + DESC_OFF_DATA,
                     &ds_data, 4) != 0 ||
        pci_dma_read(&s->parent_obj, desc_addr + DESC_OFF_CTL1,
                     &ds_ctl1, 4) != 0) {
        return false;
    }

    ds_link = le32_to_cpu(ds_link);
    ds_data = le32_to_cpu(ds_data);
    if (ds_data == 0) {
        return false;
    }

    /*
     * Hardware crypto offload (RX): if the frame carries the Protected bit,
     * decrypt it with a matching key from the key cache before DMAing it to
     * the driver, exactly as the AR9285 crypto engine would.  mac80211 relies
     * on this: ath9k_cmn_rx_skb_postprocess() sets RX_FLAG_DECRYPTED only when
     * the RX status reports a valid key index and no decrypt error, after
     * which mac80211 strips the IV header and the trailing MIC/ICV.  If we
     * cannot decrypt (unknown/absent key, or an unsupported cipher such as
     * TKIP), we flag a decrypt error so the frame is dropped rather than
     * delivered as garbage.
     *
     * The cipher is inferred from the IV header and, for the extended-IV
     * ciphers, from which key verifies: CCMP and TKIP both set the ExtIV bit
     * (8-octet header) while WEP does not (4-octet header).  For an ExtIV frame
     * we try CCM first (64-bit MIC) and then TKIP (32-bit ICV); a network only
     * ever programs one pairwise cipher, so at most one set of slots is
     * populated and the MIC/ICV check selects the right key.
     *
     * This path is frame-type agnostic: it keys off the Protected bit, so
     * individually-addressed protected management frames (802.11w / PMF, which
     * WPA3 requires) decrypt through the same CCM engine as data frames.
     * Group-addressed robust management frames use BIP (not the Protected bit)
     * and are verified by mac80211 in software, so they pass through untouched.
     */
    uint8_t rx_decbuf[ATH9K_MAX_FRAME_SIZE];
    uint8_t rx_keyix = 0;
    const char *rx_cipher = "WEP";
    bool    rx_decrypted = false;
    bool    rx_decrypt_err = false;
    if (vwifi_dot11_protected(frame, frame_len)) {
        int rx_hdrlen = vwifi_wep_hdrlen(frame, frame_len);
        bool ext_iv = vwifi_wep_is_extiv(frame, frame_len, rx_hdrlen);
        bool ok = false;

        bool keymiss = !vwifi_ath9k_keycache_has(s, ext_iv);

        if (keymiss) {
            ok = false;
        } else if (frame_len > (int)sizeof(rx_decbuf)) {
            ok = false;
        } else if (ext_iv) {
            if (vwifi_ath9k_rx_decrypt(s, frame, rx_decbuf, frame_len,
                                       &rx_keyix)) {
                ok = true;
                rx_cipher = "CCMP";
            } else if (vwifi_ath9k_rx_decrypt_tkip(s, frame, rx_decbuf,
                                                   frame_len, &rx_keyix)) {
                ok = true;
                rx_cipher = "TKIP";
            }
        } else {
            ok = vwifi_ath9k_rx_decrypt_wep(s, frame, rx_decbuf, frame_len,
                                            &rx_keyix);
        }
        if (!ok && !keymiss && ext_iv && frame_len >= 16 &&
            !(frame[4] & 0x01) && !vwifi_ath9k_keycache_has_ta(s, frame + 10)) {
            keymiss = true;
        }

        if (keymiss) {
            /* Pass up as received; software crypto (or nobody) takes it. */
            vwifi_ath9k_trace("RX protected frame, key miss: passing up "
                        "undecrypted (len=%u)", frame_len);
        } else if (ok) {
            frame = rx_decbuf;
            rx_decrypted = true;
            vwifi_ath9k_trace("RX %s decrypt ok keyix=%u len=%u",
                        rx_cipher, rx_keyix, frame_len);
        } else {
            rx_decrypt_err = true;
            vwifi_ath9k_warn("RX %s decrypt failed (len=%u) — dropping",
                        ext_iv ? "CCMP/TKIP" : "WEP", frame_len);
        }
    }

    /*
     * Re-insert the 802.11 header alignment padding the guest's ath9k
     * driver expects on RX -- the mirror image of the TX padding strip.
     *
     * Real AR9285 hardware DMAs (hdrlen & 3) padding bytes between the
     * 802.11 header and the payload so the payload is 4-byte aligned.
     * The driver removes them (memmove header forward + skb_pull) before
     * handing the frame to mac80211.  If we DON'T insert them, the driver
     * strips real payload bytes instead: for a QoS-Data frame (hdrlen=26,
     * padsize=2) that eats the first two bytes of the LLC/SNAP header
     * (AA AA), so mac80211 fails SNAP demux and silently drops all L3
     * traffic.  hdrlen is derived from Frame Control exactly as on TX.
     */
    uint16_t hdrlen = 24;
    uint8_t  padsize = 0;
    if (frame_len >= 2) {
        uint16_t fc = frame[0] | (frame[1] << 8);
        uint8_t ftype = (fc >> 2) & 3;
        uint8_t stype = (fc >> 4) & 0xF;
        if (ftype == 2 && (stype & 0x8))   /* Data frame with QoS */
            hdrlen = 26;
        if ((fc & 0x0300) == 0x0300)       /* 4-addr (ToDS + FromDS) */
            hdrlen += 6;
        padsize = hdrlen & 3;
    }

    if (padsize > 0 && frame_len > hdrlen) {
        static const uint8_t pad_bytes[4] = {0x00, 0x00, 0x00, 0x00};
        /* header, then padding, then payload */
        pci_dma_write(&s->parent_obj, ds_data, frame, hdrlen);
        pci_dma_write(&s->parent_obj, ds_data + hdrlen, pad_bytes, padsize);
        pci_dma_write(&s->parent_obj, ds_data + hdrlen + padsize,
                      frame + hdrlen, frame_len - hdrlen);
    } else {
        padsize = 0;  /* nothing to align (e.g. management frames) */
        pci_dma_write(&s->parent_obj, ds_data, frame, frame_len);
    }

    /*
     * Append 4 dummy FCS bytes after the (padded) frame.
     * Real hardware includes FCS in the received data and reports
     * DataLen inclusive of FCS.  The driver trims FCS_LEN (4) bytes.
     * Without this, the driver would strip 4 real bytes from the end.
     */
    {
        static const uint8_t dummy_fcs[4] = {0x00, 0x00, 0x00, 0x00};
        pci_dma_write(&s->parent_obj, ds_data + frame_len + padsize,
                      dummy_fcs, 4);
    }
    rx_len = frame_len + padsize + 4;  /* DataLen includes padding + FCS */

    /* Convert signed RSSI to unsigned (ath9k expects 0..127 range) */
    rssi_u8 = (uint8_t)((int)(hdr->rssi) + 95);  /* noise floor -95 */
    if (rssi_u8 > 127) {
        rssi_u8 = 127;
    }

    /* Build RX status words */
    memset(rx_status, 0, sizeof(rx_status));

    /* status0: RSSI ant0 | rate code */
    rx_status[0] = cpu_to_le32(
        ((uint32_t)rssi_u8 & 0xFF) |
        ((uint32_t)hdr->rate_code << AR_RxRate_S));

    /* status1: data length (including FCS) */
    rx_status[1] = cpu_to_le32(rx_len & AR_DataLen);

    /* status2: RX timestamp (TSF low) */
    rx_status[2] = cpu_to_le32(hdr->tsf_lo);

    /* status4: per-chain RSSI (Ant10) + combined RSSI.
     * AR_RxRSSIAnt10 = bits[7:0], AR_RxRSSICombined = bits[31:24].
     * The ath9k driver reads combined RSSI from ds_rxstatus4. */
    rx_status[4] = cpu_to_le32(
        ((uint32_t)rssi_u8 & 0xFF) |
        ((uint32_t)rssi_u8 << AR_RxRSSICombined_S));

    /* status5: EVM data (zero is fine) */

    /*
     * status8: RxDone + RxFrameOK, plus hardware-crypto key status.
     *  - Decrypted OK: report a valid key index so the driver marks the
     *    frame RX_FLAG_DECRYPTED and mac80211 skips software crypto.
     *  - Decrypt failed: report AR_DecryptCRCErr so the driver drops it.
     */
    {
        uint32_t s8 = AR_RxDone | AR_RxFrameOK;
        /* A-MPDU subframe: AR_RxAggr, plus AR_RxMoreAggr on all but the
         * last. The driver then reports A-MPDU details (and takes the
         * signal from the last subframe only, as on the chip). */
        if (hdr->flags & VWIFI_FRAME_F_AMPDU) {
            s8 |= AR_RxAggr;
            if (!(hdr->flags & VWIFI_FRAME_F_AMPDU_LAST)) {
                s8 |= AR_RxMoreAggr;
            }
        }
        if (rx_decrypted) {
            s8 |= AR_RxKeyIdxValid |
                  (((uint32_t)rx_keyix << AR_KeyIdx_S) & AR_KeyIdx);
        } else if (rx_decrypt_err) {
            s8 |= AR_DecryptCRCErr;
        }
        rx_status[8] = cpu_to_le32(s8);
    }

    pci_dma_write(&s->parent_obj, desc_addr + DESC_OFF_RX_STATUS0,
                  rx_status, sizeof(rx_status));

    s->rx_frames_injected++;
    s->rx_frames_from_medium++;

    /* Advance RX descriptor pointer */
    if (ds_link != 0) {
        s->rxdp = ds_link;
    } else {
        /*
         * Bug 13 fix: Lazy RXEOL.
         *
         * ds_link == 0 means we've used the last prepared descriptor.
         * DON'T immediately raise RXEOL!  The driver will soon process
         * this frame (via the RXOK interrupt below), recycle the
         * descriptor, and patch ds_link of a predecessor to re-extend
         * the chain.
         *
         * We flag the ring as empty so the NEXT inject attempt will
         * re-read ds_link.  If the driver has relinked by then, we
         * continue smoothly without any RXEOL at all.  If not, THEN
         * we raise RXEOL.
         *
         * This matches real hardware behavior where the DMA engine
         * pauses at the end of the chain and only signals RXEOL when
         * a new frame arrives and there's truly nowhere to put it.
         */
        s->rxdp_ring_empty = true;
        vwifi_ath9k_trace("RX ring end at 0x%08x — deferring RXEOL", desc_addr);
    }

    return true;
}

/*
 * Block Ack responder. The MAC answers an A-MPDU addressed to it (and a
 * BlockAckReq) with an immediate BlockAck, which goes on the medium for
 * captures and monitors to see; the sender's own TX status does not
 * depend on it. "Addressed to it" is the MAC's own-address match:
 * AR_STA_ID0/1 under the BSSID mask AR_BSSMSKL/U, the same match that
 * decides which frames it ACKs (multi-BSS APs set the mask to cover all
 * their BSSIDs). The AR9285 keeps no per-session state, so every TID
 * counts as having a receive session.
 */
#define AR_BSSMSKL  0x80e0
#define AR_BSSMSKU  0x80e4

static bool vwifi_ath9k_addr_is_mine(VwifiAth9kState *s, const uint8_t *a)
{
    uint32_t id0 = vwifi_ath9k_reg_read_raw(s, AR_STA_ID0);
    uint32_t id1 = vwifi_ath9k_reg_read_raw(s, AR_STA_ID1);
    uint32_t ml = vwifi_ath9k_reg_read_raw(s, AR_BSSMSKL);
    uint32_t mu = vwifi_ath9k_reg_read_raw(s, AR_BSSMSKU) & 0xffff;
    uint8_t own[6], mask[6];
    int i;

    if (id0 == 0 && (id1 & 0xffff) == 0) {
        memcpy(own, s->our_mac, 6);
    } else {
        own[0] = id0; own[1] = id0 >> 8; own[2] = id0 >> 16; own[3] = id0 >> 24;
        own[4] = id1; own[5] = id1 >> 8;
    }
    if (ml == 0 && mu == 0) {
        ml = 0xffffffff;                    /* never programmed: exact match */
        mu = 0xffff;
    }
    mask[0] = ml; mask[1] = ml >> 8; mask[2] = ml >> 16; mask[3] = ml >> 24;
    mask[4] = mu; mask[5] = mu >> 8;
    for (i = 0; i < 6; i++) {
        if ((a[i] ^ own[i]) & mask[i]) {
            return false;
        }
    }
    return true;
}

static void vwifi_ath9k_block_ack(VwifiAth9kState *s,
                                  const struct vwifi_frame_hdr *hdr,
                                  const uint8_t *frame, uint16_t len)
{
    uint8_t out[2 * VWIFI_BA_LEN];
    int i, n;

    if (len < 24 || (frame[4] & 1) ||
        !vwifi_ath9k_addr_is_mine(s, frame + 4)) {
        return;
    }
    n = vwifi_ba_rx_frame(&s->ba_rx, hdr->flags, frame, len, 0xff, out);
    for (i = 0; i < n; i++) {
        vwifi_ath9k_send_rate(s, out + i * VWIFI_BA_LEN, VWIFI_BA_LEN,
                              VWIFI_BA_RATE_CODE);
    }
}

/*
 * Process a complete medium message (after length prefix has been stripped).
 * Validates the header and injects the frame into the RX path.
 */
/* Returns true if the frame was injected into the RX ring (so the caller can
 * coalesce the RXOK interrupt across a whole drained burst). */
static bool vwifi_ath9k_process_msg(VwifiAth9kState *s,
                                     const uint8_t *msg, uint32_t msg_len)
{
    struct vwifi_frame_hdr hdr;
    const uint8_t *frame;
    uint32_t hdr_size;

    /* A link report from the hub (abi/vwifi_link.h): shorter than any
     * frame header, so it is recognised first. */
    if (msg_len >= 4) {
        uint32_t magic;
        memcpy(&magic, msg, 4);
        if (magic == VWIFI_AIR_MAGIC) {     /* shared airtime */
            struct vwifi_air_report r;
            if (vwifi_air_parse(&r, msg, msg_len) == 0 && s->airtime &&
                r.freq == s->current_channel_freq) {
                int64_t until = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                                (int64_t)r.backlog_us * 1000;
                s->air_free = MAX(s->air_free, until);
                s->air_reports++;
            }
            return false;
        }
        if (magic == VWIFI_LINKS_MAGIC) {
            if (vwifi_links_parse(&s->links, msg, msg_len) < 0) {
                vwifi_ath9k_warn("MEDIUM RX: malformed link report (%u bytes)",
                                 msg_len);
            }
            return false;
        }
    }

    /* Accept v1 (28 bytes) or v2 (40 bytes) headers */
    if (msg_len < VWIFI_HDR_SIZE_MIN) {
        vwifi_ath9k_warn("MEDIUM RX: message too short (%u bytes)", msg_len);
        return false;
    }

    /* Peek at version to determine header size */
    memset(&hdr, 0, sizeof(hdr));
    memcpy(&hdr, msg, VWIFI_HDR_SIZE_V1);  /* copy v1 portion */

    if (hdr.magic != VWIFI_MAGIC) {
        vwifi_ath9k_warn("MEDIUM RX: bad magic 0x%08x", hdr.magic);
        return false;
    }
    if (hdr.version == 1) {
        hdr_size = VWIFI_HDR_SIZE_V1;
    } else if (hdr.version == 2) {
        hdr_size = VWIFI_HDR_SIZE;
        if (msg_len >= VWIFI_HDR_SIZE) {
            memcpy(&hdr, msg, VWIFI_HDR_SIZE);  /* copy full v2 header */
        } else {
            hdr_size = VWIFI_HDR_SIZE_V1;  /* truncated v2, treat as v1 */
        }
    } else {
        vwifi_ath9k_warn("MEDIUM RX: unknown version %u", hdr.version);
        return false;
    }
    if (hdr.frame_len == 0) {
        return false;           /* a channel announcement an old hub forwarded */
    }
    if (hdr.frame_len > VWIFI_MAX_FRAME_SIZE) {
        vwifi_ath9k_warn("MEDIUM RX: bad frame_len %u", hdr.frame_len);
        return false;
    }
    if (msg_len < hdr_size + hdr.frame_len) {
        vwifi_ath9k_warn("MEDIUM RX: truncated (msg=%u, need=%u)",
                   msg_len, hdr_size + hdr.frame_len);
        return false;
    }

    /* Don't inject our own frames back (the hub broadcasts to all) */
    if (memcmp(hdr.tx_mac, s->our_mac, 6) == 0) {
        return false;
    }

    frame = msg + hdr_size;

    vwifi_ath9k_trace("MEDIUM RX: %u byte frame from "
                "%02x:%02x:%02x:%02x:%02x:%02x (total %" PRIu64 ")",
                hdr.frame_len,
                hdr.tx_mac[0], hdr.tx_mac[1], hdr.tx_mac[2],
                hdr.tx_mac[3], hdr.tx_mac[4], hdr.tx_mac[5],
                s->rx_frames_from_medium + 1);

    /*
     * If RX DMA is off (rxdp == 0 during a full reset), silently drop.
     *
     * Real AR9285 hardware has no buffering when RX DMA is stopped —
     * frames are simply lost.  The driver expects this and handles it:
     *  - Beacons: arrive every 100ms; missing a few during a brief
     *    reset window is normal and well within beacon-loss tolerance.
     *  - Data frames: TCP handles retransmission.
     *
     * Note: we do NOT check IER here.  IER is disabled during normal
     * ISR processing (not just resets), and the descriptor ring is
     * perfectly valid during that time.
     */
    if (!s->rx_enabled || s->rxdp == 0) {
        return false;
    }

    vwifi_ath9k_block_ack(s, &hdr, frame, hdr.frame_len);
    return vwifi_ath9k_inject_rx_frame(s, &hdr, frame, hdr.frame_len);
}

/* -------------------------------------------------------------------
 *  Drain the reassembly buffer
 *
 *  Called from the chardev read callback once the newly arrived bytes
 *  have been appended. Reassembles length-prefixed messages.
 * ------------------------------------------------------------------- */
static void vwifi_ath9k_drain_rxbuf(VwifiAth9kState *s)
{
    uint32_t msg_len, net_len, consumed;

    /*
     * Drain every complete message this read produced, then raise a single
     * RXOK for the whole burst.  The ath9k RX tasklet drains the descriptor
     * ring until it hits a descriptor without AR_RxDone, so one interrupt
     * per burst is equivalent to one-per-frame for delivery but far cheaper
     * — and it is exactly how an A-MPDU's de-aggregated subframes complete
     * on real hardware (one RXOK for the aggregate, not one per MPDU).
     */
    bool any_rx = false;
    while (s->medium_rxbuf_used >= 4) {
        memcpy(&net_len, s->medium_rxbuf, 4);
        msg_len = ntohl(net_len);

        if (msg_len > VWIFI_MAX_MSG_SIZE) {
            vwifi_ath9k_error("MEDIUM RX: absurd msg_len %u, resetting buffer",
                        msg_len);
            s->medium_rxbuf_used = 0;
            if (any_rx) {
                vwifi_ath9k_raise_irq(s, AR_ISR_RXOK);
            }
            return;
        }

        if (s->medium_rxbuf_used < 4 + msg_len) {
            break;
        }

        if (vwifi_ath9k_process_msg(s, s->medium_rxbuf + 4, msg_len)) {
            any_rx = true;
        }

        consumed = 4 + msg_len;
        if (consumed < s->medium_rxbuf_used) {
            memmove(s->medium_rxbuf, s->medium_rxbuf + consumed,
                    s->medium_rxbuf_used - consumed);
        }
        s->medium_rxbuf_used -= consumed;
    }

    if (any_rx) {
        vwifi_ath9k_raise_irq(s, AR_ISR_RXOK);
    }
}


/* -------------------------------------------------------------------
 *  MMIO read handler
 * ------------------------------------------------------------------- */
static uint64_t vwifi_ath9k_mmio_read(void *opaque, hwaddr addr, unsigned size)
{
    VwifiAth9kState *s = VWIFI_ATH9K(opaque);
    uint32_t val = 0;

    s->read_count++;

    /* EEPROM trigger: reading 0x2000..0x2800 loads word into status reg */
    if (addr >= AR5416_EEPROM_OFFSET &&
        addr < AR5416_EEPROM_OFFSET + (ATH9K_EEPROM_4K_SIZE_WORDS << AR5416_EEPROM_S)) {
        vwifi_ath9k_eeprom_trigger(s, addr);
        return 0;  /* the trigger read itself returns 0 on real HW */
    }

    addr &= ~3ULL;

    switch (addr) {
    case AR_SREV:
        return ATH9K_SREV_AR9285_V12;

    case AR_CR:
    case AR_CFG:
    case AR_RXCFG:
    case AR_TXCFG:
    case AR_MIBC:
        val = vwifi_ath9k_reg_read_raw(s, addr);
        break;

    case AR_RXDP:
        val = s->rxdp;
        break;

    /* Free-running TSF. ath9k reads it to choose which vif's beacon slot an
     * SWBA is for; a constant TSF pins every SWBA to one slot, so a
     * multi-BSS AP only ever beacons one of its BSSes. */
    case AR_TSF_L32:
        return (uint32_t)vwifi_ath9k_tsf_now(s);
    case AR_TSF_U32:
        return (uint32_t)(vwifi_ath9k_tsf_now(s) >> 32);

    /*
     * Interrupt status. On AR5416..AR9287 (no AR_ISR_RAC, which the
     * driver uses only from AR9300 on) reading has no side effect: the
     * driver reads AR_ISR and the secondary registers, writes the bits
     * it saw back to clear them, then reads AR_ISR once more to flush the
     * write (ar9002_hw_get_isr). Clearing on read made that flush read
     * drop any interrupt raised since the first one - a TX completion
     * from the air timer, between two of the driver's accesses, lost its
     * TXOK while the queue bit stayed in AR_ISR_S0, so the driver never
     * reaped those frames: the aggregation window stalled until ath9k's
     * tx-hang watchdog reset the chip, ~2 s later.
     */
    case AR_ISR:
        return s->isr;
    case AR_ISR_S0:
        val = s->isr_s0;
        break;
    case AR_ISR_S1:
        val = s->isr_s1;
        break;
    case AR_ISR_S2:
    case AR_ISR_S3:
    case AR_ISR_S4:
    case AR_ISR_S5:
        val = 0;
        break;

    case AR_IMR:
        val = s->imr;
        break;
    case AR_IMR_S0:
        val = s->imr_s0;
        break;
    case AR_IMR_S1:
        val = s->imr_s1;
        break;
    case AR_IMR_S2:
    case AR_IMR_S3:
    case AR_IMR_S4:
    case AR_IMR_S5:
        val = vwifi_ath9k_reg_read_raw(s, addr);
        break;
    case AR_IER:
        val = s->ier;
        break;

    case AR_INTR_SYNC_CAUSE:
        val = 0;
        break;
    case AR_INTR_SYNC_ENABLE:
    case AR_INTR_ASYNC_ENABLE:
    case AR_INTR_ASYNC_MASK:
        val = vwifi_ath9k_reg_read_raw(s, addr);
        break;
    case AR_INTR_ASYNC_CAUSE:
        val = (s->isr & s->imr) ? AR_INTR_MAC_IRQ : 0;
        break;

    /* TX queues */
    case AR_Q_TXE:
        val = s->regs[AR_Q_TXE / 4];
        break;
    case AR_Q_TXD:
        val = 0;
        break;

    /* RTC / Power */
    case AR_PM_STATE:
        val = 0;
        break;
    case AR_RTC_STATUS:
        val = AR_RTC_STATUS_ON;
        break;
    case AR_RTC_RC:
    case AR_RTC_RESET:
    case AR_RTC_FORCE_WAKE:
    case AR_RTC_PLL_CONTROL:
    case AR_RTC_PLL_CONTROL2:
    case AR_HOST_TIMEOUT:
        val = vwifi_ath9k_reg_read_raw(s, addr);
        break;

    /* EEPROM status */
    case AR_EEPROM:
        val = 0;  /* AR_EEPROM_ABSENT bit clear = EEPROM present */
        break;
    case AR_EEPROM_STATUS_DATA:
        /* vwifi_ath9k_eeprom_trigger() stores the word here; BUSY=0 means ready */
        val = vwifi_ath9k_reg_read_raw(s, addr);
        break;

    /* GPIO */
    case AR_GPIO_IN_OUT:
        val = 0;
        break;
    case AR_GPIO_OE_OUT:
    case AR_GPIO_INPUT_EN_VAL:
        val = vwifi_ath9k_reg_read_raw(s, addr);
        break;

    /* PCIe / WA */
    case AR_PCIE_PM_CTRL:
    case AR_WA:
        val = vwifi_ath9k_reg_read_raw(s, addr);
        break;

    /* Station / BSS */
    case AR_STA_ID0:
    case AR_STA_ID1:
    case AR_BSS_ID0:
    case AR_BSS_ID1:
    case AR_RX_FILTER:
    case AR_DIAG_SW:
    case AR_PCU_MISC_MODE2:
    case AR_PHY_ERR:
    case AR_RXBUF_READ:
        val = vwifi_ath9k_reg_read_raw(s, addr);
        break;

    /* Observation / DMA debug: all idle */
    case AR_OBS:
    case AR_DMADBG_0: case AR_DMADBG_1: case AR_DMADBG_2: case AR_DMADBG_3:
    case AR_DMADBG_4: case AR_DMADBG_5: case AR_DMADBG_6: case AR_DMADBG_7:
        val = 0;
        break;

    /* Beacon / Timer */
    case AR_TIME_OUT:
    case AR_RSSI_THR:
    case AR_USEC:
    case AR_BEACON_PERIOD:
    case AR_DBA_PERIOD:
    case AR_TIMER_MODE:
    case AR_NEXT_TBTT_TIMER:
    case AR_NEXT_DMA_BEACON_ALERT:
    case AR_NEXT_SWBA:
    case AR_NEXT_TIM:
    case AR_NEXT_DTIM:
        val = vwifi_ath9k_reg_read_raw(s, addr);
        break;

    /* PHY */
    case AR_PHY_ACTIVE:
        val = s->phy_active ? AR_PHY_ACTIVE_EN : 0;
        break;
    case AR_PHY_MODE:
    case AR_PHY_CCA:
        val = vwifi_ath9k_reg_read_raw(s, addr);
        break;
    case AR_PHY_AGC_CONTROL:
        /* Cal bits auto-clear: calibration "completes" instantly */
        val = vwifi_ath9k_reg_read_raw(s, addr) &
              ~(AR_PHY_AGC_CONTROL_CAL | AR_PHY_AGC_CONTROL_NF);
        break;
    case AR_PHY_RFBUS_REQ:
        val = vwifi_ath9k_reg_read_raw(s, addr);
        break;
    case AR_PHY_RFBUS_GRANT:
        val = AR_PHY_RFBUS_GRANT_EN; /* always grant */
        break;

    /* Global IFS / DCU */
    case AR_D_GBL_IFS_SIFS:
    case AR_D_GBL_IFS_SLOT:
    case AR_D_GBL_IFS_EIFS:
    case AR_D_GBL_IFS_MISC:
    case AR_D_FPCTL:
        val = vwifi_ath9k_reg_read_raw(s, addr);
        break;

    default:
        /* Per-queue TX descriptor pointers */
        if (in_range(addr, AR_Q0_TXDP, AR_NUM_QCU)) {
            val = s->tx_queues[(addr - AR_Q0_TXDP) / 4].txdp;
            break;
        }
        /* Per-queue/DCU config registers */
        if (in_range(addr, AR_Q0_CBRCFG, AR_NUM_QCU) ||
            in_range(addr, AR_Q0_RDYTIMECFG, AR_NUM_QCU) ||
            in_range(addr, AR_Q0_MISC, AR_NUM_QCU) ||
            in_range(addr, AR_Q0_STS, AR_NUM_QCU) ||
            in_range(addr, AR_D0_QCUMASK, AR_NUM_DCU) ||
            in_range(addr, AR_D0_LCL_IFS, AR_NUM_DCU) ||
            in_range(addr, AR_D0_RETRY_LIMIT, AR_NUM_DCU) ||
            in_range(addr, AR_D0_CHNTIME, AR_NUM_DCU) ||
            in_range(addr, AR_D0_MISC, AR_NUM_DCU) ||
            in_range(addr, AR_D0_SEQNUM, AR_NUM_DCU)) {
            val = vwifi_ath9k_reg_read_raw(s, addr);
            break;
        }
        /* Hardware key cache – shadow storage, read back silently */
        if (addr >= AR_KEYTABLE_0 && addr < AR_KEYTABLE_END) {
            val = vwifi_ath9k_reg_read_raw(s, addr);
            break;
        }
        /* PHY register space */
        if (addr >= AR_PHY_BASE && addr < ATH9K_MMIO_SIZE) {
            val = vwifi_ath9k_reg_read_raw(s, addr);
            break;
        }
        /* Truly unhandled */
        val = vwifi_ath9k_reg_read_raw(s, addr);
        s->unhandled_read_count++;
        if (s->unhandled_read_count <= 200) {
            vwifi_ath9k_warn("UNHANDLED read  %-24s = 0x%08x",
                       vwifi_ath9k_reg_name(addr), val);
        }
        return val;
    }

    return val;
}


/* -------------------------------------------------------------------
 *  MMIO write handler
 * ------------------------------------------------------------------- */
static void vwifi_ath9k_mmio_write(void *opaque, hwaddr addr, uint64_t val64,
                             unsigned size)
{
    VwifiAth9kState *s = VWIFI_ATH9K(opaque);
    uint32_t val = (uint32_t)val64;
    int q;

    s->write_count++;
    addr &= ~3ULL;

    switch (addr) {

    /* --- MAC / DMA core --- */
    case AR_CR:
        vwifi_ath9k_reg_write_raw(s, addr, val);
        if (val & AR_CR_RXE) {
            s->rx_enabled = true;
            s->rxdp_ring_empty = false;  /* driver is providing fresh ring */
            vwifi_ath9k_trace("RX DMA enabled");
            /* Phase 2 standalone mode: self-inject beacons into own RX.
             * When medium is connected, SWBA timer handles beacons
             * via the driver's real TX path instead. */
            if (!s->medium_connected) {
                vwifi_ath9k_beacon_timer_start(s);
            }
        }
        if (val & AR_CR_RXD) {
            /*
             * Do NOT set rx_enabled = false.
             *
             * On real AR9285 hardware, AR_CR_RXD tells the DMA engine to
             * stop writing received frames to host memory.  The radio
             * itself keeps receiving; frames land in a small hardware
             * FIFO and are available when DMA is re-enabled.
             *
             * The ath9k driver writes AR_CR_RXD during every calibration
             * reset (~every 2 seconds) and during ath_stoprecv().  The
             * disable-to-enable window is very brief in wall-clock time
             * but in QEMU's single-threaded TCG model the vCPU cannot
             * run while our I/O handlers run.  If we set rx_enabled =
             * false here, beacon frames delivered by the event loop
             * between the RXD write and the next RXE write are lost.
             * Because the event loop can deliver dozens of beacons in
             * that window, the driver sees beacon loss and disconnects.
             *
             * Instead we rely on the rxdp == 0 guard inside
             * inject_rx_frame and medium_process_msg.  During the reset
             * the driver writes AR_RXDP = 0 (which prevents injection)
             * and then writes a fresh AR_RXDP + AR_CR_RXE.
             *
             * For Phase 2 standalone beacons we still stop the timer
             * to avoid injecting into a half-rebuilt ring.
             */
            vwifi_ath9k_trace("RX DMA disable requested (ignored for medium)");
            if (!s->medium_connected) {
                vwifi_ath9k_beacon_timer_stop(s);
            }
        }
        break;

    case AR_CFG:
    case AR_RXCFG:
    case AR_TXCFG:
    case AR_MIBC:
        vwifi_ath9k_reg_write_raw(s, addr, val);
        break;

    case AR_RXDP:
        s->rxdp = val;
        s->rxdp_ring_empty = false;  /* fresh chain from driver */
        vwifi_ath9k_trace("WRITE AR_RXDP = 0x%08x", val);
        vwifi_ath9k_reg_write_raw(s, addr, val);
        break;

    /* --- Interrupts --- */
    case AR_IER:
        s->ier = val;
        vwifi_ath9k_reg_write_raw(s, addr, val);
        vwifi_ath9k_trace("WRITE AR_IER = 0x%08x (irqs %s)", val,
                    (val & AR_IER_ENABLE) ? "ENABLED" : "DISABLED");
        vwifi_ath9k_update_irq(s);
        break;
    case AR_IMR:
        vwifi_ath9k_reg_write_raw(s, addr, val);   /* raw value for readback */
        /*
         * The ath9k driver routes RXOK via AR_IMR_S5 and TXOK via
         * AR_IMR_S0 (secondary interrupt registers), so neither bit
         * appears in the primary AR_IMR.  On real hardware, the
         * composite PCI interrupt includes secondary contributions.
         *
         * We don't fully implement the secondary register chains,
         * so we augment the internal mask with RXOK and TXOK to
         * ensure update_irq fires when frames are received or
         * transmitted.  The raw register value is preserved for
         * driver readback via reg_read_raw.
         */
        s->imr = val | AR_ISR_RXOK | AR_ISR_TXOK;
        vwifi_ath9k_trace("WRITE AR_IMR = 0x%08x", val);
        vwifi_ath9k_update_irq(s);
        break;
    case AR_IMR_S0:
        s->imr_s0 = val;
        vwifi_ath9k_reg_write_raw(s, addr, val);
        break;
    case AR_IMR_S1:
        s->imr_s1 = val;
        vwifi_ath9k_reg_write_raw(s, addr, val);
        break;
    case AR_IMR_S2:
    case AR_IMR_S3:
    case AR_IMR_S4:
    case AR_IMR_S5:
        vwifi_ath9k_reg_write_raw(s, addr, val);
        break;

    case AR_ISR:
        /* Write-to-clear */
        if (val != 0) {
            vwifi_ath9k_trace("WRITE AR_ISR (clear) = 0x%08x, isr was 0x%08x -> 0x%08x",
                        val, s->isr, s->isr & ~val);
        }
        s->isr &= ~val;
        vwifi_ath9k_isr_summary(s);
        vwifi_ath9k_update_irq(s);
        break;
    case AR_ISR_S0:                     /* write-to-clear, per queue */
        s->isr_s0 &= ~val;
        vwifi_ath9k_isr_summary(s);
        vwifi_ath9k_update_irq(s);
        break;
    case AR_ISR_S1:
        s->isr_s1 &= ~val;
        vwifi_ath9k_isr_summary(s);
        vwifi_ath9k_update_irq(s);
        break;

    case AR_INTR_SYNC_ENABLE:
    case AR_INTR_SYNC_CAUSE:
    case AR_INTR_ASYNC_ENABLE:
    case AR_INTR_ASYNC_MASK:
        vwifi_ath9k_reg_write_raw(s, addr, val);
        break;

    /* --- TX queues --- */
    case AR_Q_TXE:
        vwifi_ath9k_trace("WRITE AR_Q_TXE = 0x%08x", val);
        /* Set bits enable queues; process each newly enabled queue */
        for (q = 0; q < ATH9K_VIRT_NUM_TX_QUEUES; q++) {
            if ((val & (1 << q)) && !s->tx_queues[q].enabled) {
                s->tx_queues[q].enabled = true;
                s->regs[AR_Q_TXE / 4] |= (1 << q);
                vwifi_ath9k_process_tx_queue(s, q);
            }
        }
        break;

    case AR_Q_TXD:
        /* Disable TX queues */
        for (q = 0; q < ATH9K_VIRT_NUM_TX_QUEUES; q++) {
            if (val & (1 << q)) {
                s->tx_queues[q].enabled = false;
                s->regs[AR_Q_TXE / 4] &= ~(1 << q);
            }
        }
        break;

    /* --- RTC / Power --- */
    case AR_RTC_RC:
        vwifi_ath9k_reg_write_raw(s, addr, val);
        s->regs[AR_RTC_STATUS / 4] = AR_RTC_STATUS_ON;
        break;
    case AR_RTC_RESET:
        vwifi_ath9k_reg_write_raw(s, addr, val);
        s->regs[AR_RTC_STATUS / 4] = AR_RTC_STATUS_ON;
        break;
    case AR_RTC_FORCE_WAKE:
        vwifi_ath9k_reg_write_raw(s, addr, val);
        if (val & AR_RTC_FORCE_WAKE_EN) {
            s->power_mode = ATH9K_PM_AWAKE;
            s->regs[AR_RTC_STATUS / 4] = AR_RTC_STATUS_ON;
        }
        break;
    case AR_RTC_PLL_CONTROL:
    case AR_RTC_PLL_CONTROL2:
    case AR_HOST_TIMEOUT:
        vwifi_ath9k_reg_write_raw(s, addr, val);
        break;

    /* --- EEPROM --- */
    case AR_EEPROM:
        vwifi_ath9k_reg_write_raw(s, addr, val);
        break;

    /* --- GPIO --- */
    case AR_GPIO_OE_OUT:
    case AR_GPIO_IN_OUT:
    case AR_GPIO_INPUT_EN_VAL:
        vwifi_ath9k_reg_write_raw(s, addr, val);
        break;

    /* --- PCIe / WA --- */
    case AR_PCIE_PM_CTRL:
    case AR_WA:
        vwifi_ath9k_reg_write_raw(s, addr, val);
        break;

    /* --- Station / BSS --- */
    case AR_STA_ID0:
    case AR_STA_ID1:
    case AR_BSS_ID0:
    case AR_BSS_ID1:
        vwifi_ath9k_reg_write_raw(s, addr, val);
        break;

    /* --- RX filter / Diagnostic --- */
    case AR_RX_FILTER:
    case AR_DIAG_SW:
    case AR_PCU_MISC_MODE2:
    case AR_OBS:
        vwifi_ath9k_reg_write_raw(s, addr, val);
        break;

    /* --- TSF (free-running; see vwifi_ath9k_tsf_now) --- */
    case AR_TSF_L32:
        s->tsf_l32_written = val;            /* takes effect with U32 */
        break;
    case AR_TSF_U32:
        vwifi_ath9k_tsf_set(s, ((uint64_t)val << 32) | s->tsf_l32_written);
        break;

    /* --- Beacon / Timer --- */
    case AR_TIME_OUT:
    case AR_RSSI_THR:
    case AR_USEC:
    case AR_BEACON_PERIOD:
    case AR_DBA_PERIOD:
    case AR_NEXT_TBTT_TIMER:
    case AR_NEXT_DMA_BEACON_ALERT:
    case AR_NEXT_SWBA:
    case AR_NEXT_TIM:
    case AR_NEXT_DTIM:
        vwifi_ath9k_reg_write_raw(s, addr, val);
        /* AR_BEACON doubles as AR_RESET_TSF (ath9k_hw_reset_tsf). */
        if (addr == AR_BEACON_PERIOD && (val & AR_BEACON_RESET_TSF)) {
            vwifi_ath9k_tsf_set(s, 0);
        }
        break;
    case AR_TIMER_MODE:
        vwifi_ath9k_reg_write_raw(s, addr, val);
        /* Start or stop SWBA timer based on AR_SWBA_TIMER_EN bit */
        if (val & AR_SWBA_TIMER_EN) {
            vwifi_ath9k_swba_timer_start(s);
        } else {
            vwifi_ath9k_swba_timer_stop(s);
        }
        break;

    /* --- PHY --- */
    case AR_PHY_ACTIVE:
        s->phy_active = !!(val & AR_PHY_ACTIVE_EN);
        vwifi_ath9k_reg_write_raw(s, addr, val);
        break;
    case AR_PHY_MODE:
    case AR_PHY_AGC_CONTROL:
    case AR_PHY_CCA:
    case AR_PHY_RFBUS_REQ:
        vwifi_ath9k_reg_write_raw(s, addr, val);
        break;

    /*
     * Synthesizer control register – AR_PHY_SYNTH_CONTROL = 0x9874.
     *
     * This is the register the AR9280-family driver path (which our
     * emulated AR9285 uses) writes to tune the radio, so it is where we
     * learn the operating channel and reverse-decode the frequency for the
     * v2 medium header.  Without this the hub only ever sees channel_freq=0
     * and reports "chan=-" in LIST_PEERS.
     */
    case AR_PHY_SYNTH_CONTROL:
        vwifi_ath9k_synth_set_channel(s, (uint32_t)val);
        vwifi_ath9k_reg_write_raw(s, addr, val);
        break;

    /*
     * Channel select register – AR_PHY(0x37) = 0x98DC.  Used only by the
     * older ar5008_hw_set_channel() path (AR5416/AR9160), not by the AR9285
     * we emulate, so we just shadow it; the channel is decoded from
     * AR_PHY_SYNTH_CONTROL above.
     */
    case AR_PHY_CHANSEL:
        vwifi_ath9k_reg_write_raw(s, addr, val);
        break;

    /* --- Global IFS --- */
    case AR_D_GBL_IFS_SIFS:
    case AR_D_GBL_IFS_SLOT:
    case AR_D_GBL_IFS_EIFS:
    case AR_D_GBL_IFS_MISC:
    case AR_D_FPCTL:
        vwifi_ath9k_reg_write_raw(s, addr, val);
        break;

    default:
        /* Per-queue TX descriptor pointers */
        if (in_range(addr, AR_Q0_TXDP, AR_NUM_QCU)) {
            q = (addr - AR_Q0_TXDP) / 4;
            s->tx_queues[q].txdp = val;
            vwifi_ath9k_trace("WRITE AR_QTXDP(%d) = 0x%08x", q, val);
            vwifi_ath9k_reg_write_raw(s, addr, val);
            break;
        }
        /* Per-queue/DCU config registers */
        if (in_range(addr, AR_Q0_CBRCFG, AR_NUM_QCU) ||
            in_range(addr, AR_Q0_RDYTIMECFG, AR_NUM_QCU) ||
            in_range(addr, AR_Q0_MISC, AR_NUM_QCU) ||
            in_range(addr, AR_Q0_STS, AR_NUM_QCU) ||
            in_range(addr, AR_Q0_ONESHOTARM_SC, AR_NUM_QCU) ||
            in_range(addr, AR_Q0_ONESHOTARM_CC, AR_NUM_QCU) ||
            in_range(addr, AR_D0_QCUMASK, AR_NUM_DCU) ||
            in_range(addr, AR_D0_LCL_IFS, AR_NUM_DCU) ||
            in_range(addr, AR_D0_RETRY_LIMIT, AR_NUM_DCU) ||
            in_range(addr, AR_D0_CHNTIME, AR_NUM_DCU) ||
            in_range(addr, AR_D0_MISC, AR_NUM_DCU) ||
            in_range(addr, AR_D0_SEQNUM, AR_NUM_DCU)) {
            vwifi_ath9k_reg_write_raw(s, addr, val);
            break;
        }
        /* Hardware key cache (WEP/TKIP/CCMP offload).
         * The driver programs keys here via ath_hw_set_keycache_entry();
         * we shadow the writes in regs[] and read the key material back at
         * TX/RX to perform CCMP, TKIP or WEP.  Stored silently (no UNHANDLED). */
        if (addr >= AR_KEYTABLE_0 && addr < AR_KEYTABLE_END) {
            vwifi_ath9k_reg_write_raw(s, addr, val);
            break;
        }
        /* PHY register space */
        if (addr >= AR_PHY_BASE && addr < ATH9K_MMIO_SIZE) {
            vwifi_ath9k_reg_write_raw(s, addr, val);
            break;
        }
        /* Truly unhandled */
        vwifi_ath9k_reg_write_raw(s, addr, val);
        s->unhandled_write_count++;
        if (s->unhandled_write_count <= 200) {
            vwifi_ath9k_warn("UNHANDLED write %-24s = 0x%08x",
                       vwifi_ath9k_reg_name(addr), val);
        }
        return;
    }
}


/* -------------------------------------------------------------------
 *  Memory region operations
 * ------------------------------------------------------------------- */
static const MemoryRegionOps vwifi_ath9k_mmio_ops = {
    .read  = vwifi_ath9k_mmio_read,
    .write = vwifi_ath9k_mmio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = {
        .min_access_size = 2,
        .max_access_size = 4,
    },
    .valid = {
        .min_access_size = 2,
        .max_access_size = 4,
    },
};

/* -------------------------------------------------------------------
 *  Device lifecycle
 * ------------------------------------------------------------------- */
static void vwifi_ath9k_init_registers(VwifiAth9kState *s)
{
    int i;

    memset(s->regs, 0, sizeof(s->regs));

    s->regs[AR_RTC_STATUS / 4] = AR_RTC_STATUS_ON;
    s->regs[AR_WA / 4] = AR9285_WA_DEFAULT;
    s->regs[AR_CFG / 4] = 0;

    s->power_mode = ATH9K_PM_AWAKE;
    s->isr = 0;
    s->isr_s0 = 0;
    s->isr_s1 = 0;
    s->ier = 0;
    s->imr = 0;
    s->imr_s0 = 0;
    s->imr_s1 = 0;

    s->rxdp = 0;
    s->rx_enabled = false;
    s->rxdp_ring_empty = false;
    s->phy_active = false;

    for (i = 0; i < ATH9K_VIRT_NUM_TX_QUEUES; i++) {
        s->tx_queues[i].txdp = 0;
        s->tx_queues[i].enabled = false;
    }

    s->tsf_lo = 0;
    s->tsf_hi = 0;
    s->beacon_timer_active = false;
    s->swba_pending = false;
    s->swba_timer_active = false;

    s->read_count = 0;
    vwifi_ath9k_beacon_clear(s);
    s->last_beacon_tx_ms = 0;
    s->tsf_offset_us = -qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);
    s->tsf_l32_written = 0;
    s->write_count = 0;
    s->unhandled_read_count = 0;
    s->unhandled_write_count = 0;
    s->tx_frames_processed = 0;
    s->rx_frames_injected = 0;
    s->tx_frames_to_medium = 0;
    s->air_free = 0;
    s->air_paused = 0;
    s->rx_frames_from_medium = 0;

    /* Medium state. medium_connected is owned by the chardev event
     * callback and deliberately NOT cleared here: a device reset does
     * not close the hub connection, and clearing it would strand the
     * device offline until the chardev happened to reconnect. */
    s->medium_rxbuf_used = 0;
}

static void vwifi_ath9k_realize(PCIDevice *pci_dev, Error **errp)
{
    VwifiAth9kState *s = VWIFI_ATH9K(pci_dev);
    uint8_t *pci_conf = pci_dev->config;

    pci_config_set_interrupt_pin(pci_conf, 1);
    pci_conf[PCI_CLASS_PROG] = 0x00;

    memory_region_init_io(&s->mmio, OBJECT(s), &vwifi_ath9k_mmio_ops, s,
                          "vwifi-ath9k-mmio", ATH9K_MMIO_SIZE);
    pci_register_bar(pci_dev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->mmio);

    vwifi_ath9k_init_registers(s);
    ath9k_eeprom_init_4k(s->eeprom, ATH9K_EEPROM_4K_SIZE_WORDS);

    /* --- MAC address assignment ---
     * Priority: explicit macaddr= property > auto-random.
     * We patch the EEPROM words so the driver reads the right MAC
     * from its normal EEPROM path.  Word layout (little-endian):
     *   eeprom[7] = mac[0] | (mac[1] << 8)   (byte offset 14)
     *   eeprom[8] = mac[2] | (mac[3] << 8)
     *   eeprom[9] = mac[4] | (mac[5] << 8)
     */
    {
        uint8_t mac[6];
        bool need_patch = false;

        if (s->macaddr && s->macaddr[0] != '\0') {
            /* Parse user-supplied MAC: "xx:xx:xx:xx:xx:xx" */
            unsigned m[6];
            if (sscanf(s->macaddr, "%x:%x:%x:%x:%x:%x",
                       &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) == 6) {
                for (int i = 0; i < 6; i++) mac[i] = (uint8_t)m[i];
                need_patch = true;
            } else {
                qemu_log_mask(LOG_GUEST_ERROR,
                              "vwifi-ath9k: bad macaddr '%s' – "
                              "expected xx:xx:xx:xx:xx:xx, using random\n",
                              s->macaddr);
            }
        }

        if (!need_patch) {
            /* Auto-generate: Atheros OUI 00:03:7F + 3 random bytes.
             * Similar to qemu_macaddr_default_if_unset() but we use
             * the Atheros OUI so the driver's OUI checks pass. */
            mac[0] = 0x00;
            mac[1] = 0x03;
            mac[2] = 0x7F;
            uint32_t r = g_random_int();
            mac[3] = (uint8_t)(r >> 16);
            mac[4] = (uint8_t)(r >> 8);
            mac[5] = (uint8_t)(r);
            /* Ensure unicast (bit 0 of first byte clear) and
             * locally-administered bit stays clear (real Atheros OUI). */
            need_patch = true;
        }

        if (need_patch) {
            /* MAC is at byte offset EEP4K_OFF_HDR_MACADDR (140),
             * which is word offset 70 in the uint16_t array. */
            int mac_word = EEP4K_OFF_HDR_MACADDR / 2;
            s->eeprom[mac_word + 0] = (uint16_t)(mac[0] | (mac[1] << 8));
            s->eeprom[mac_word + 1] = (uint16_t)(mac[2] | (mac[3] << 8));
            s->eeprom[mac_word + 2] = (uint16_t)(mac[4] | (mac[5] << 8));

            /* Recompute EEPROM checksum.  The kernel checksums the struct
             * portion (words 64..511), so we XOR only those words,
             * skipping the checksum word itself (word 65 = byte 130). */
            {
                int csum_word = EEP4K_OFF_HDR_CHECKSUM / 2;
                uint16_t xsum = 0;
                for (int i = EEP4K_STRUCT_START / 2;
                     i < ATH9K_EEPROM_4K_SIZE_WORDS; i++) {
                    if (i == csum_word) continue;
                    xsum ^= s->eeprom[i];
                }
                s->eeprom[csum_word] = xsum ^ 0xFFFF;
            }
        }
    }

    /* Extract our MAC address from EEPROM for medium TX headers. */
    {
        int mac_word = EEP4K_OFF_HDR_MACADDR / 2;
        s->our_mac[0] = (uint8_t)(s->eeprom[mac_word + 0]);
        s->our_mac[1] = (uint8_t)(s->eeprom[mac_word + 0] >> 8);
        s->our_mac[2] = (uint8_t)(s->eeprom[mac_word + 1]);
        s->our_mac[3] = (uint8_t)(s->eeprom[mac_word + 1] >> 8);
        s->our_mac[4] = (uint8_t)(s->eeprom[mac_word + 2]);
        s->our_mac[5] = (uint8_t)(s->eeprom[mac_word + 2] >> 8);
    }

    /* Create beacon timer (Phase 2 standalone self-injection) */
    s->air_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, vwifi_ath9k_air_timer, s);

    /* Counters, readable live with qom-get (as vwifi-mt76's stat-*). */
    {
        static const struct { const char *name; size_t off; } stats[] = {
            { "stat-tx-frames",     offsetof(VwifiAth9kState, tx_frames_to_medium) },
            { "stat-rx-medium",     offsetof(VwifiAth9kState, rx_frames_from_medium) },
            { "stat-rx-frames",     offsetof(VwifiAth9kState, rx_frames_injected) },
            { "stat-rx-overruns",   offsetof(VwifiAth9kState, rx_overruns) },
            { "stat-tx-modelled",   offsetof(VwifiAth9kState, tx_modelled) },
            { "stat-tx-retries",    offsetof(VwifiAth9kState, tx_retries) },
            { "stat-tx-failed",     offsetof(VwifiAth9kState, tx_failed) },
            { "stat-air-ns",        offsetof(VwifiAth9kState, air_ns) },
            { "stat-air-waits",     offsetof(VwifiAth9kState, air_waits) },
            { "stat-air-reports",   offsetof(VwifiAth9kState, air_reports) },
        };
        for (size_t i = 0; i < ARRAY_SIZE(stats); i++) {
            object_property_add_uint64_ptr(OBJECT(s), stats[i].name,
                                           (uint64_t *)((char *)s + stats[i].off),
                                           OBJ_PROP_FLAG_READ);
        }
    }
    s->beacon_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL,
                                   vwifi_ath9k_beacon_timer_cb, s);

    /* Create SWBA timer (Phase 3 real beacon TX via driver tasklet) */
    s->swba_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL,
                                 vwifi_ath9k_swba_timer_cb, s);

    /*
     * Attach to the medium chardev, if one was given. No chardev is a
     * supported configuration -- the device then beacons to nobody,
     * which is how the probe tests run it.
     *
     * Reconnection belongs to the chardev now (reconnect-ms), so there
     * is no timer here and no initial connect: CHR_EVENT_OPENED tells
     * us when the hub is there, and sends the hello.
     */
    if (qemu_chr_fe_backend_connected(&s->chr)) {
        qemu_chr_fe_set_handlers(&s->chr,
                                 vwifi_ath9k_chr_can_read,
                                 vwifi_ath9k_chr_read,
                                 vwifi_ath9k_chr_event,
                                 NULL, s, NULL, true);
    } else {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "vwifi-ath9k: no medium chardev – "
                      "standalone beacon-only mode\n");
    }

    qemu_log_mask(LOG_GUEST_ERROR,
                  "vwifi-ath9k: device realized – "
                  "Vendor 0x%04x Device 0x%04x "
                  "(AR9285 virtual, phase-3)\n",
                  ATHEROS_VENDOR_ID, AR9285_DEVID_PCIE);
}

static void vwifi_ath9k_exit(PCIDevice *pci_dev)
{
    VwifiAth9kState *s = VWIFI_ATH9K(pci_dev);

    vwifi_ath9k_beacon_timer_stop(s);
    timer_free(s->beacon_timer);
    timer_free(s->air_timer);
    vwifi_ath9k_swba_timer_stop(s);
    timer_free(s->swba_timer);

    if (qemu_chr_fe_backend_connected(&s->chr)) {
        qemu_chr_fe_deinit(&s->chr, true);
    }
    s->medium_connected = false;

    g_free(s->macaddr);
    s->macaddr = NULL;
    g_free(s->node_id);
    s->node_id = NULL;

    qemu_log_mask(LOG_GUEST_ERROR,
                  "vwifi-ath9k: device destroyed – "
                  "reads: %" PRIu64 " writes: %" PRIu64 " "
                  "TX: %" PRIu64 " RX: %" PRIu64 " "
                  "medium-TX: %" PRIu64 " medium-RX: %" PRIu64 " "
                  "modelled: %" PRIu64 " retries: %" PRIu64 " failed: %" PRIu64 " "
                  "ccmp-accel: %" PRIu64 " ccmp-soft: %" PRIu64 " "
                  "chan-announces: %" PRIu64 " air-ms: %" PRIu64 " air-waits: %" PRIu64
                  " air-reports: %" PRIu64 " rx-overruns: %" PRIu64 "\n",
                  s->read_count, s->write_count,
                  s->tx_frames_processed, s->rx_frames_injected,
                  s->tx_frames_to_medium, s->rx_frames_from_medium,
                  s->tx_modelled, s->tx_retries, s->tx_failed,
                  s->ccm.hw_frames, s->ccm.sw_frames, s->chan_announces,
                  s->air_ns / 1000000, s->air_waits, s->air_reports,
                  s->rx_overruns);
    vwifi_ccm_cache_free(&s->ccm);
}

/* -------------------------------------------------------------------
 *  Migration (VMState)
 * ------------------------------------------------------------------- */
static const VMStateDescription vmstate_vwifi_ath9k = {
    .name = TYPE_VWIFI_ATH9K,
    .version_id = 3,
    .minimum_version_id = 3,
    .fields = (const VMStateField[]) {
        VMSTATE_PCI_DEVICE(parent_obj, VwifiAth9kState),
        VMSTATE_UINT32_ARRAY(regs, VwifiAth9kState, ATH9K_REG_COUNT),
        VMSTATE_UINT16_ARRAY(eeprom, VwifiAth9kState,
                             ATH9K_EEPROM_4K_SIZE_WORDS),
        VMSTATE_UINT32(isr, VwifiAth9kState),
        VMSTATE_UINT32(isr_s0, VwifiAth9kState),
        VMSTATE_UINT32(isr_s1, VwifiAth9kState),
        VMSTATE_UINT32(ier, VwifiAth9kState),
        VMSTATE_UINT32(imr, VwifiAth9kState),
        VMSTATE_UINT32(imr_s0, VwifiAth9kState),
        VMSTATE_UINT32(imr_s1, VwifiAth9kState),
        VMSTATE_UINT32(power_mode, VwifiAth9kState),
        VMSTATE_UINT32(rxdp, VwifiAth9kState),
        VMSTATE_BOOL(rx_enabled, VwifiAth9kState),
        VMSTATE_BOOL(rxdp_ring_empty, VwifiAth9kState),
        VMSTATE_BOOL(phy_active, VwifiAth9kState),
        VMSTATE_UINT32(tsf_lo, VwifiAth9kState),
        VMSTATE_UINT32(tsf_hi, VwifiAth9kState),
        VMSTATE_UINT16(current_channel_freq, VwifiAth9kState),
        VMSTATE_UINT16(current_channel_flags, VwifiAth9kState),
        VMSTATE_END_OF_LIST()
    },
};

/* -------------------------------------------------------------------
 *  Properties
 *
 *  These were hand-rolled with object_property_add_str() to avoid
 *  including hw/qdev-properties.h. DEFINE_PROP_CHR needs that header
 *  anyway, so the whole set moved to the ordinary Property array --
 *  the same shape the vwifi-virt device uses, which is worth more than
 *  the include it saved.
 *
 *  const, and no DEFINE_PROP_END_OF_LIST: QEMU 10.0 removed the
 *  terminator and device_class_set_props() takes the length from
 *  ARRAY_SIZE().
 * ------------------------------------------------------------------- */
static const Property vwifi_ath9k_properties[] = {
    DEFINE_PROP_CHR("chardev", VwifiAth9kState, chr),
    DEFINE_PROP_STRING("macaddr", VwifiAth9kState, macaddr),
    DEFINE_PROP_STRING("node_id", VwifiAth9kState, node_id),
    /* Draw retries against the hub's link reports (abi/vwifi_link.h);
     * off = every frame is ACKed on the first try, as before. */
    DEFINE_PROP_BOOL("retries", VwifiAth9kState, model_retries, true),
    DEFINE_PROP_BOOL("airtime", VwifiAth9kState, airtime, true),
};

static void vwifi_ath9k_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize   = vwifi_ath9k_realize;
    k->exit      = vwifi_ath9k_exit;
    k->vendor_id = ATHEROS_VENDOR_ID;
    k->device_id = AR9285_DEVID_PCIE;
    k->revision  = 0x01;
    k->class_id  = PCI_CLASS_NETWORK_OTHER;

    k->subsystem_vendor_id = ATHEROS_VENDOR_ID;
    k->subsystem_id        = 0x3099;

    dc->desc  = "Virtual Atheros AR9285 802.11n (vwifi-ath9k)";
    dc->vmsd  = &vmstate_vwifi_ath9k;
    device_class_set_props(dc, vwifi_ath9k_properties);

    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static const TypeInfo vwifi_ath9k_info = {
    .name          = TYPE_VWIFI_ATH9K,
    .parent        = TYPE_PCI_DEVICE,
    .instance_size = sizeof(VwifiAth9kState),
    .class_init    = vwifi_ath9k_class_init,
    .interfaces    = (InterfaceInfo[]) {
        { INTERFACE_PCIE_DEVICE },
        { },
    },
};

static void vwifi_ath9k_register_types(void)
{
    type_register_static(&vwifi_ath9k_info);
}

type_init(vwifi_ath9k_register_types)
