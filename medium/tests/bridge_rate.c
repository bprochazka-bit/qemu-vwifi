/*
 * Per-station rate control of vwifi-phys-bridge (-T), driven with
 * synthetic TX-status reports and a synthetic clock. Builds the bridge
 * source with its main() renamed, so the static functions are in reach.
 *
 * The failure patterns come from a walk test with a phone (2026-12-20):
 * near the adapter about 1 frame in 4,000 failed, at every MCS; at the
 * far end about 2%.
 */
#define main vwifi_phys_bridge_main
#include "../tools/vwifi_phys_bridge.c"
#undef main

#include <assert.h>

static const uint8_t PHONE[6] = { 0xd2,0xe8,0x0a,0x02,0x2b,0x47 };
static uint64_t t;           /* ms */

static void reset(int sig)
{
    memset(air_sta, 0, sizeof(air_sta));
    t = 1000000;
    air_sta_seen(PHONE, t, 1, sig);
}

/* Run `ms` of traffic at `fps` frames a second; frame i fails when
 * fail(i) says so. Returns the lowest MCS chosen during the run. */
static int hi_seen, at_mcs[8];

static int run(int ms, int fps, int sig, int (*fail)(uint64_t, int))
{
    static uint64_t i;
    int lo = 99;
    hi_seen = -1;
    memset(at_mcs, 0, sizeof(at_mcs));
    uint64_t end = t + ms;
    int per_ms = fps / 1000 ? fps / 1000 : 1;
    int every = fps >= 1000 ? 1 : 1000 / fps;
    for (; t < end; t++) {
        if (t % 50 == 0) air_sta_seen(PHONE, t, 1, sig);   /* uplink frames */
        if (t % every) continue;
        for (int k = 0; k < per_ms; k++, i++) {
            int m = sta_pick_mcs(air_sta_find(PHONE, t), t);
            if (m < lo) lo = m;
            if (m > hi_seen) hi_seen = m;
            at_mcs[m]++;
            sta_tx_status(PHONE, fail(i, m), t);
        }
    }
    return lo;
}

static int never(uint64_t i, int m)       { (void)i; (void)m; return 0; }
static int one_in_4000(uint64_t i, int m) { (void)m; return i % 4000 == 17; }
static int two_pct(uint64_t i, int m)     { (void)m; return i % 50 == 3; }
static int twenty_pct(uint64_t i, int m)  { (void)m; return i % 5 == 1; }
static int always(uint64_t i, int m)      { (void)i; (void)m; return 1; }
static int pair_per_2000(uint64_t i, int m) { (void)m; return i % 2000 < 2; }
/* The second walk's 30 ft spot: MCS 6-7 fail in bursts (fading through
 * a wall), MCS 5 and below get through. */
static int edge_at_6(uint64_t i, int m)
{
    if (m >= 6) return i % 40 < 12;            /* runs of 12 in every 40 */
    return i % 4000 == 17;
}

static int mcs_now(void) { return sta_pick_mcs(air_sta_find(PHONE, t), t); }

int main(void)
{
    rate_max_mcs = 7;
    inject_mcs = 4;

    printf("=== bridge per-station rate control ===\n");

    reset(-40);
    assert(run(20000, 1000, -40, one_in_4000) == 7);
    printf("  -40 dBm, 1 in 4,000 failed (the walk, up close): MCS 7 throughout: PASS\n");

    reset(-40);
    assert(run(20000, 1000, -40, pair_per_2000) == 7);
    printf("  failures in pairs, 1 in 1,000: MCS 7 throughout: PASS\n");

    reset(-40);
    run(2000, 1000, -40, twenty_pct);
    assert(mcs_now() <= 5);
    printf("  20%% failed: down at least 2 steps within 2 s (MCS %d): PASS\n", mcs_now());

    reset(-40);
    run(3000, 50, -40, always);
    assert(mcs_now() == 0);
    printf("  nothing delivered, 50 frames/s: MCS 0 within 3 s: PASS\n");

    /* recovery: from the floor back to the top once the holds expire */
    run(20000, 1000, -40, never);
    assert(mcs_now() == 7);
    printf("  clean again: back to MCS 7 within 20 s: PASS\n");

    /* the edge of a rate: settle just below it, don't swing */
    reset(-58);
    run(3000, 1000, -58, edge_at_6);             /* settle */
    int lo = run(60000, 1000, -58, edge_at_6);
    int above = at_mcs[6] + at_mcs[7], total = 0;
    for (int k = 0; k < 8; k++) total += at_mcs[k];
    printf("  MCS 6-7 fail in bursts: 60 s spent %d%% at MCS 5, %d%% at 6-7, "
           "lowest %d\n", at_mcs[5] * 100 / total, above * 100 / total, lo);
    assert(at_mcs[5] * 100 / total >= 80);
    assert(above * 100 / total <= 5);
    assert(lo >= 3);
    printf("  ... settles at MCS 5 without swinging to the floor: PASS\n");

    reset(-64);
    assert(mcs_now() == 6);
    run(5000, 1000, -64, two_pct);
    printf("  -64 dBm: signal alone picks MCS 6; with 2%% failed it stays at %d: PASS\n",
           mcs_now());
    assert(mcs_now() == 6);

    reset(-78);
    assert(mcs_now() == 2);
    printf("  -78 dBm: MCS 2 from the signal: PASS\n");

    /* low traffic: one failure among a handful of frames is not a rate */
    reset(-40);
    run(10000, 5, -40, one_in_4000);
    assert(mcs_now() == 7);
    printf("  5 frames/s with a stray failure: no penalty: PASS\n");

    printf("All bridge rate tests passed.\n");
    return 0;
}
