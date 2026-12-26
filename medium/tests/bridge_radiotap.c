/*
 * Radiotap parsing of vwifi-phys-bridge's capture path: the fields it
 * carries into the medium header (rate from the legacy rate or the HT
 * MCS, and the A-MPDU marker). Builds the bridge source with its main()
 * renamed, so the static parser is in reach.
 */
#define main vwifi_phys_bridge_main
#include "../tools/vwifi_phys_bridge.c"
#undef main

#include <assert.h>

/* The shape mac80211 gives a 2-chain monitor: an extended present
 * bitmap (radiotap namespace + per-chain namespace), FLAGS, CHANNEL,
 * signal, MCS and A-MPDU status in the first namespace, then the
 * per-chain signal/antenna. */
static const uint8_t HT_AMPDU[] = {
    0x00, 0x00, 34, 0x00,                       /* version, pad, length */
    0x2a, 0x00, 0x18, 0xa0,                     /* FLAGS CHANNEL SIGNAL MCS AMPDU NS EXT */
    0x20, 0x08, 0x00, 0x00,                     /* chain 0: SIGNAL ANTENNA */
    0x00,                                       /* flags */
    0x00,                                       /* pad to 2 */
    0x6c, 0x09, 0x80, 0x04,                     /* 2412 MHz, 2 GHz + dyn */
    0xd6,                                       /* -42 dBm */
    0x07, 0x00, 0x0f,                           /* MCS known: bw+mcs+gi; HT20; MCS 15 */
    0x00, 0x00,                                 /* pad to 4 */
    0x34, 0x12, 0x00, 0x00,                     /* A-MPDU reference 0x1234 */
    0x0c, 0x00, 0x00, 0x00,                     /* last known + is last */
    0xd5, 0x00,                                 /* chain 0: -43 dBm, antenna 0 */
};

static const uint8_t LEGACY[] = {
    0x00, 0x00, 14, 0x00,
    0x2e, 0x00, 0x00, 0x00,                     /* FLAGS RATE CHANNEL SIGNAL */
    0x00, 0x0c,                                 /* flags, 6 Mbit/s */
    0x6c, 0x09, 0xc0, 0x00,
};

int main(void)
{
    struct radiotap_info ri;

    assert(parse_radiotap(HT_AMPDU, sizeof(HT_AMPDU), &ri) == sizeof(HT_AMPDU));
    assert(ri.has_channel && ri.chan_freq == 2412);
    assert(ri.has_signal && ri.signal_dbm == -42);
    assert(ri.has_mcs && ri.mcs == 15 && !ri.mcs_bw40);
    assert(ri.has_ampdu && ri.ampdu_ref == 0x1234);
    assert(ri.ampdu_flags == (RT_AMPDU_LAST_KNOWN | RT_AMPDU_IS_LAST));
    printf("  HT A-MPDU subframe: MCS 15, reference, last flag: PASS\n");

    assert(parse_radiotap(LEGACY, sizeof(LEGACY), &ri) == sizeof(LEGACY));
    assert(ri.has_rate && ri.rate == 12 && !ri.has_mcs && !ri.has_ampdu);
    assert(ri.has_channel && ri.chan_freq == 2412);
    printf("  legacy frame: rate, no MCS, no A-MPDU: PASS\n");

    printf("All bridge radiotap tests passed.\n");
    return 0;
}
