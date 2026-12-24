/*
 * vwifi – Virtual Wireless Medium Protocol
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * Wire protocol for exchanging 802.11 frames between QEMU instances
 * via a chardev backend (typically a Unix-domain socket connected to
 * a hub process).
 *
 * Architecture:
 *   QEMU-A  <--chardev socket-->  vwifi-medium  <--socket-->  QEMU-B
 *
 * The hub (vwifi-medium) is a channel-aware fan-out process: frames
 * received from one client are forwarded only to clients on the same
 * channel (or channel 0 = broadcast/unknown which goes everywhere for
 * backward compatibility with V1 senders).
 *
 * Wire protocol (stream socket, length-prefixed):
 *   [uint32_t length (network byte order)]  -- total bytes following
 *   [struct vwifi_frame_hdr]                 -- medium header
 *   [uint8_t payload[...]]                   -- raw 802.11 frame
 *
 * FRAMES CARRY NO FCS.
 *
 * The payload ends at the last byte of the 802.11 frame body; there is
 * no trailing four-byte checksum. Every peer already honours this --
 * vwifi-phys-bridge strips the FCS from real captures on the way in,
 * vwifi-ath9k sends frame_len - FCS_LEN and appends a dummy FCS only on
 * its guest-facing side, and vwifi-virt never adds one.
 *
 * A peer that assumes otherwise does not fail loudly. It quietly loses
 * the last four bytes of every frame: a beacon's trailing IE gets
 * clipped and a CCMP MIC gets truncated, so decryption and the 4-way
 * handshake fail with nothing to point at. This has already cost one
 * debugging session -- vwifi_host.ko set mac80211's RX_INCLUDES_FCS,
 * which makes mac80211 trim four bytes off every frame it is handed.
 *
 * Protocol version history:
 *   v1: Original protocol, no channel info
 *   v2: Added channel_freq, channel_flags, channel_bond_freq fields;
 *       hub performs channel-aware filtering. Also center_freq1/2
 *       for VHT/HE wide-channel disambiguation.
 */

#ifndef VWIFI_H
#define VWIFI_H

#ifdef __KERNEL__
#include <linux/types.h>
/* The kernel's <linux/types.h> provides uint8_t/uint16_t/uint32_t/uint64_t
 * but not the signed fixed-width aliases; vwifi_frame_hdr uses int8_t. */
typedef __s8 int8_t;
#else
#include <stdint.h>
#endif

/* This header is the wire protocol and nothing else: no ioctls, no
 * Linux-only includes.  QEMU device models include it and QEMU builds on
 * Windows and macOS hosts, where <sys/ioctl.h> does not exist.  The
 * host module's /dev/vwifi-ctl ioctl ABI lives in vwifi_host_ioctl.h. */

/* ================================================================
 *  Wire protocol constants
 * ================================================================ */

/* Protocol magic / version for future extensibility.
 *
 * Magic spells "VWIF" on the wire (uint32 little-endian read as bytes
 * 'V','W','I','F' = 0x56,0x57,0x49,0x46). The value changed from the
 * previous "A9KW" magic when the wire protocol was renamed from
 * ath9k_medium to vwifi; old and new builds intentionally cannot
 * interoperate. */
#define VWIFI_MAGIC              0x46495756  /* "VWIF" */
#define VWIFI_VERSION            2

/* Maximum 802.11 frame size we'll transport.
 * Standard max is 2346 + headers, but AMSDU can be up to ~7935.
 * Use 8192 for comfortable headroom. */
#define VWIFI_MAX_FRAME_SIZE     8192

/* Total max message size on the wire: header + max frame */
#define VWIFI_MAX_MSG_SIZE       \
    (sizeof(struct vwifi_frame_hdr) + VWIFI_MAX_FRAME_SIZE)

/* Short aliases retained for callers that prefer the unsuffixed names. */
#define VWIFI_MAX_FRAME          VWIFI_MAX_FRAME_SIZE
#define VWIFI_MAX_MSG            VWIFI_MAX_MSG_SIZE

/* Misc-device name exposed by the kernel module, as in /dev/vwifi.
 * The relay opens this path; the driver uses it as miscdevice .name.
 * With dynamic radios this is only the default name of the optional
 * boot-time radio (module param default_radio=1); each dynamically
 * created radio gets its own /dev/<name> node (see below). */
#define VWIFI_CHRDEV_NAME        "vwifi"

/* Hello/registration message, sent by a peer right after it connects:
 *
 *   [uint32 length (network byte order)]   -- bytes following
 *   [uint32 VWIFI_HELLO_MAGIC]             -- HOST byte order
 *   [node_id\0]
 *   [uint8 flags]                          -- optional
 *
 * Note the asymmetry: only the outer length prefix is in network byte
 * order.  The magic, like every field of vwifi_frame_hdr, goes out in
 * host byte order -- the hub compares the raw uint32 without ntohl().
 * Sending htonl(VWIFI_HELLO_MAGIC) on a little-endian host produces a
 * hello the hub silently ignores.
 *
 * Magic spells "VWIR" on the wire (vwifi registration).
 *
 * The flags byte is optional and trails the node_id's null terminator;
 * hellos that omit it (QEMU guests, older bridges) imply flags = 0.
 *
 * VWIFI_HELLO_FLAG_PHYSICAL marks the peer as a real radio (the physical
 * bridge): the hub exempts every link touching it from the simulated
 * propagation model -- no synthetic frame-error drops and no RSSI
 * rewrite -- because real-world RF is already the channel. Channel
 * filtering still applies (a real radio only hears its own channel). */
#define VWIFI_HELLO_MAGIC          0x52495756  /* "VWIR" */
#define VWIFI_HELLO_FLAG_PHYSICAL  0x01
/* VWIFI_HELLO_FLAG_LINKS: the peer models its own retries and wants the
 * hub's link reports (abi/vwifi_link.h). Only peers that set it get them:
 * a peer that predates them would take one for a bad frame. */
#define VWIFI_HELLO_FLAG_LINKS     0x02
/* VWIFI_HELLO_FLAG_AIR: the peer models its own airtime and wants the hub's
 * air reports for its channel (abi/vwifi_link.h, "Shared airtime"). */
#define VWIFI_HELLO_FLAG_AIR       0x04
/* VWIFI_HELLO_FLAG_NODE: the peer is a single radio (one station/AP), not an
 * inter-hub bridge trunk. It matters only on a TCP connection: a TCP peer is
 * a bridge by default -- that is the transport inter-hub trunks use, and such
 * a trunk is never channel-filtered -- but a remote single card
 * (vwifi-connect) also arrives over TCP, and must instead be treated as an
 * ordinary node: channel-filtered, physics-modelled and MAC-bound, exactly
 * like a local Unix-socket peer. On a Unix peer, which is already a node,
 * the flag is a harmless no-op. */
#define VWIFI_HELLO_FLAG_NODE      0x08

/* ================================================================
 *  Frame header – prepended to every 802.11 frame on the wire
 *
 *  V2 layout (40 bytes):
 *    Offset  Size  Field
 *    0       4     magic
 *    4       2     version
 *    6       2     frame_len
 *    8       6     tx_mac
 *    14      1     rate_code
 *    15      1     rssi (signed)
 *    16      4     tsf_lo
 *    20      4     tsf_hi
 *    24      4     flags            (VWIFI_FRAME_F_*; byte 27 = TTL, used by hub)
 *    28      2     channel_freq     (MHz, e.g. 2412 for ch1)
 *    30      2     channel_flags    (see CHAN_FLAG_* below)
 *    32      2     channel_bond_freq (MHz, secondary channel for HT40, 0=none)
 *    34      2     center_freq1     (VHT/HE center freq of primary segment, 0=N/A)
 *    36      2     center_freq2     (VHT80+80 center freq of secondary segment, 0=N/A)
 *    38      2     _reserved        (must be zero)
 *
 *  Backward compatibility:
 *    - v1 clients send 28-byte headers with no channel info.
 *      The hub treats these as channel_freq=0 (broadcast to all).
 *    - v2 clients send 40-byte headers.
 *    - The hub checks the version field to distinguish.
 * ================================================================ */
struct vwifi_frame_hdr {
    uint32_t    magic;              /* VWIFI_MAGIC */
    uint16_t    version;            /* VWIFI_VERSION */
    uint16_t    frame_len;          /* Length of 802.11 frame following this header.
                                     * 0, with nothing after the header, is a channel
                                     * announcement: the hub records the sender's
                                     * channel fields and delivers it to nobody. A
                                     * silent radio (monitor mode) sends one when it
                                     * retunes, since the hub otherwise learns a peer's
                                     * channel only from what it transmits. */
    uint8_t     tx_mac[6];          /* Transmitting device's MAC address */
    uint8_t     rate_code;          /* TX rate code (OFDM/CCK rate from ath9k_dma.h) */
    int8_t      rssi;               /* Simulated RSSI (dBm, default -30) */
    uint32_t    tsf_lo;             /* TSF timestamp low word at TX time */
    uint32_t    tsf_hi;             /* TSF timestamp high word at TX time */
    uint32_t    flags;              /* VWIFI_FRAME_F_* (bits 0-23); bits 24-31
                                     * = TTL (hub use) */
    /* --- v2 channel fields (12 bytes) --- */
    uint16_t    channel_freq;       /* Center frequency in MHz (0 = unknown/all) */
    uint16_t    channel_flags;      /* Channel flags (see below) */
    uint16_t    channel_bond_freq;  /* HT40 secondary channel freq (0 = none) */
    /* --- v2+ extended channel fields (using formerly reserved bytes) --- */
    uint16_t    center_freq1;       /* VHT/HE: center freq of primary segment (MHz), 0=N/A */
    uint16_t    center_freq2;       /* VHT80+80: center freq of secondary 80MHz segment, 0=N/A */
    uint8_t     _reserved[2];       /* Must be zero */
};

/*
 * Frame flags (the low 24 bits of vwifi_frame_hdr.flags; senders that
 * predate them send 0, and receivers that predate them ignore them).
 *
 * A-MPDU: the medium carries frames, not PPDUs, so an aggregate travels
 * as its subframes, one message each, sent back to back. Every subframe
 * carries VWIFI_FRAME_F_AMPDU and the aggregate's reference number (per
 * sender; it changes with every aggregate), and the last subframe also
 * carries VWIFI_FRAME_F_AMPDU_LAST. Receivers use the marker the way
 * hardware uses the PPDU: to report subframes to the driver (RX A-MPDU
 * status, radiotap A-MPDU field) and to answer the aggregate's end with
 * a BlockAck frame (abi/vwifi_ba.h). A subframe can be lost on the way;
 * a receiver closes an aggregate early when the next one from the same
 * sender starts.
 */
#define VWIFI_FRAME_F_AMPDU         0x00000001u /* A-MPDU subframe */
#define VWIFI_FRAME_F_AMPDU_LAST    0x00000002u /* ... and the aggregate's last */
/* VWIFI_FRAME_F_DELIVERED: the sender already decided this unicast frame
 * reaches its receiver (addr1) - it drew its attempts against the hub's
 * link report and this is the one that got through (abi/vwifi_link.h).
 * The hub skips its loss draw for the node owning addr1. */
#define VWIFI_FRAME_F_DELIVERED     0x00000004u
#define VWIFI_FRAME_F_AMPDU_REF_SHIFT 8
#define VWIFI_FRAME_F_AMPDU_REF_MASK  0x00ffff00u /* aggregate reference (16 bits) */
#define VWIFI_FRAME_F_MASK          0x00ffffffu /* TTL excluded */

/* V1 header size (for backward compatibility detection) */
#define VWIFI_HDR_SIZE_V1    28

/* V2 header size */
#define VWIFI_HDR_SIZE       sizeof(struct vwifi_frame_hdr)

/* Minimum header we'll accept (v1 compat) */
#define VWIFI_HDR_SIZE_MIN   VWIFI_HDR_SIZE_V1

/* ================================================================
 *  Channel flags
 * ================================================================ */
#define VWIFI_CHAN_FLAG_2GHZ         0x0001  /* 2.4 GHz band */
#define VWIFI_CHAN_FLAG_5GHZ         0x0002  /* 5 GHz band */
#define VWIFI_CHAN_FLAG_HT20         0x0004  /* HT20 */
#define VWIFI_CHAN_FLAG_HT40PLUS     0x0008  /* HT40+ (secondary above) */
#define VWIFI_CHAN_FLAG_HT40MINUS    0x0010  /* HT40- (secondary below) */
#define VWIFI_CHAN_FLAG_VHT80        0x0020  /* VHT 80 MHz */
#define VWIFI_CHAN_FLAG_VHT160       0x0040  /* VHT 160 MHz */
#define VWIFI_CHAN_FLAG_VHT80_80     0x0080  /* VHT 80+80 MHz */
#define VWIFI_CHAN_FLAG_HE20         0x0100  /* HE20 */
#define VWIFI_CHAN_FLAG_HE40         0x0200  /* HE40 */
#define VWIFI_CHAN_FLAG_HE80         0x0400  /* HE80 */
#define VWIFI_CHAN_FLAG_HE160        0x0800  /* HE160 */
#define VWIFI_CHAN_FLAG_HE80_80      0x1000  /* HE 80+80 */

/* Convenience masks used by the hub's wide-channel filter logic. */
#define VWIFI_CHAN_FLAG_WIDE80_MASK  \
    (VWIFI_CHAN_FLAG_VHT80 | VWIFI_CHAN_FLAG_HE80)
#define VWIFI_CHAN_FLAG_WIDE160_MASK \
    (VWIFI_CHAN_FLAG_VHT160 | VWIFI_CHAN_FLAG_HE160)
#define VWIFI_CHAN_FLAG_WIDE80_80_MASK \
    (VWIFI_CHAN_FLAG_VHT80_80 | VWIFI_CHAN_FLAG_HE80_80)
#define VWIFI_CHAN_FLAG_NEEDS_CENTER1 \
    (VWIFI_CHAN_FLAG_WIDE80_MASK | VWIFI_CHAN_FLAG_WIDE160_MASK | \
     VWIFI_CHAN_FLAG_WIDE80_80_MASK)
#define VWIFI_CHAN_FLAG_NEEDS_CENTER2 \
    VWIFI_CHAN_FLAG_WIDE80_80_MASK

/* ================================================================
 *  Rate-code namespace (one byte, internal to the medium)
 *
 *    0x00..0x1F   Legacy OFDM (802.11a/g) and CCK (802.11b)
 *    0x80..0x87   HT20  NSS=1  MCS 0..7
 *    0x88..0x8F   HT20  NSS=2  MCS 0..7    (i.e. MCS 8..15)
 *    0x90..0x97   HT40  NSS=1  MCS 0..7
 *    0x98..0x9F   HT40  NSS=2  MCS 0..7    (i.e. MCS 8..15)
 *    0xA0..0xA9   VHT80 NSS=1  MCS 0..9
 *    0xB0..0xB9   VHT80 NSS=2  MCS 0..9
 *    0xC0..0xC9   VHT160 NSS=1 MCS 0..9
 *    0xD0..0xD9   VHT160 NSS=2 MCS 0..9
 *    0xE0..0xEB   HE-SU 80  NSS=1 MCS 0..11
 *    0xF0..0xFB   HE-SU 80  NSS=2 MCS 0..11
 *
 *  The driver translates mac80211's tx_info->control.rates[0] (HT/VHT
 *  MCS hint with NSS in the upper nibble of .idx) into one of these
 *  codes; the hub uses the code to look up min_snr for the FER model.
 *  HE rate codes are reachable via direct medium injection today --
 *  mac80211 doesn't surface a clean per-frame HE MCS hint to drivers
 *  in tx_info, so HE traffic from a real VM lands as VHT codes after
 *  rate-control falls back through its MCS hierarchy.
 * ================================================================ */
#define VWIFI_RC_LEGACY_BASE    0x00
#define VWIFI_RC_HT20_NSS1_BASE 0x80
#define VWIFI_RC_HT20_NSS2_BASE 0x88
#define VWIFI_RC_HT40_NSS1_BASE 0x90
#define VWIFI_RC_HT40_NSS2_BASE 0x98
#define VWIFI_RC_VHT80_NSS1_BASE  0xA0
#define VWIFI_RC_VHT80_NSS2_BASE  0xB0
#define VWIFI_RC_VHT160_NSS1_BASE 0xC0
#define VWIFI_RC_VHT160_NSS2_BASE 0xD0
#define VWIFI_RC_HE80_NSS1_BASE   0xE0
#define VWIFI_RC_HE80_NSS2_BASE   0xF0

/* ================================================================
 *  Channel bonding virtual channel
 *
 *  When a device uses HT40 (channel bonding), the hub creates a
 *  "virtual bonded channel" by OR-ing the primary and secondary
 *  frequencies into a synthetic channel ID. Only other devices
 *  using the exact same bonded pair will receive the frame.
 *
 *  For filtering purposes, the hub uses:
 *    - If channel_bond_freq != 0: match on (channel_freq, channel_bond_freq)
 *    - If channel_bond_freq == 0: match on channel_freq only
 *    - If channel_freq == 0: broadcast to all (v1 compat / unknown)
 * ================================================================ */

/* ================================================================
 *  Default medium parameters
 * ================================================================ */

/* Default RSSI for frames received over the medium.
 * -30 dBm = excellent signal, appropriate for "same machine" VMs. */
#define VWIFI_DEFAULT_RSSI       (-30)

/* Default TX rate code (6 Mbps OFDM) */
#define VWIFI_DEFAULT_RATE       0x0B

/* ================================================================
 *  2.4 GHz channel table (for convenience)
 * ================================================================ */
#define VWIFI_CHAN_FREQ_1            2412
#define VWIFI_CHAN_FREQ_2            2417
#define VWIFI_CHAN_FREQ_3            2422
#define VWIFI_CHAN_FREQ_4            2427
#define VWIFI_CHAN_FREQ_5            2432
#define VWIFI_CHAN_FREQ_6            2437
#define VWIFI_CHAN_FREQ_7            2442
#define VWIFI_CHAN_FREQ_8            2447
#define VWIFI_CHAN_FREQ_9            2452
#define VWIFI_CHAN_FREQ_10           2457
#define VWIFI_CHAN_FREQ_11           2462
#define VWIFI_CHAN_FREQ_12           2467
#define VWIFI_CHAN_FREQ_13           2472
#define VWIFI_CHAN_FREQ_14           2484

/* ================================================================
 *  Receive buffer for reassembling length-prefixed messages
 *  from the stream socket.
 * ================================================================ */

/* One length-prefixed message on the wire: 4 (length prefix) + header +
 * max frame.  A reader that only needs to hold a single message in
 * flight can size its buffer to exactly this. */
#define VWIFI_MSG_SLOT_SIZE      \
    (4 + VWIFI_HDR_SIZE + VWIFI_MAX_FRAME_SIZE)

/* Default reassembly buffer size: one message.
 *
 * Peers that de-aggregate A-MPDU bursts want more than one slot -- the
 * medium delivers a run of subframes back-to-back, and a one-message
 * buffer forces one read() per subframe.  Those peers define their own
 * multiple of VWIFI_MSG_SLOT_SIZE rather than changing this default;
 * see VWIFI_ATH9K_RXBUF_SIZE in devices/ath9k. */
#define VWIFI_RXBUF_SIZE         VWIFI_MSG_SLOT_SIZE

#endif /* VWIFI_H */
