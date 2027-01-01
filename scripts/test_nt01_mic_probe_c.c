/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifdef NDEBUG
#error "NT01 microphone host tests require active assertions"
#endif
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "Nt01MicProbe.h"

typedef struct {
    uint32_t status;
    uint32_t status_xor;
    uint32_t lo[12], hi[12];
    unsigned status_reads, change_status_on, change_id, id_reads;
    unsigned reads, fail_read;
    int events[2 * Nt01MicStepCount + 2];
    unsigned event_count, depth, votes[NT01_MIC_RAIL_COUNT];
    Nt01MicProbeStep claim_fail, release_fail;
    Nt01MicClaim fail_mode;
    int require_lease;
} Mock;

static Mock setup(void)
{
    return (Mock) {
        .claim_fail = Nt01MicStepCount, .release_fail = Nt01MicStepCount,
        .votes = {1, 0, 2},  /* Existing consumers of L15B and BOB1. */
    };
}

static void slot(Mock *m, unsigned num, uint32_t status, uint32_t lo, uint32_t hi)
{
    assert(num < 12u);
    m->status = (m->status & ~(3u << (2u * num))) | (status << (2u * num));
    m->lo[num] = lo;
    m->hi[num] = hi;
}

static void tx_slot(Mock *m, unsigned num, uint32_t status)
{
    /* Raw low word + ID2 with nonzero reserved upper bits. */
    slot(m, num, status, 0x01170223u, 0xa55a000eu);
}

static int read32(void *ctx, uint32_t offset, uint32_t *value)
{
    Mock *m = ctx;
    if (m->require_lease) assert(m->depth == Nt01MicStepCount);
    if (++m->reads == m->fail_read) return -1;
    if (offset == 0x1090u) {
        *value = m->status;
        if (++m->status_reads == m->change_status_on) *value ^= m->status_xor;
        return 0;
    }
    assert(offset >= 0x538u && offset <= 0x58cu && (offset & 3u) == 0);
    const unsigned num = (offset - 0x530u) / 8u;
    assert(num > 0u && num <= 11u && ((m->status >> (2u * num)) & 3u));
    if (offset & 4u) {
        *value = m->hi[num];
    } else {
        *value = m->lo[num];
        if (num == m->change_id && ++m->id_reads == 2u) *value ^= 1u;
    }
    return 0;
}

static void event(Mock *m, int v)
{
    assert(m->event_count < sizeof(m->events) / sizeof(m->events[0]));
    m->events[m->event_count++] = v;
}

static Nt01MicClaim claim(void *ctx, Nt01MicProbeStep step, const Nt01MicBoard *board)
{
    Mock *m = ctx;
    assert(board == &nt01_mic_board && (unsigned)step == m->depth);
    event(m, (int)step + 1);
    if (step == m->claim_fail && m->fail_mode == Nt01MicRefused) return Nt01MicRefused;
    ++m->depth;
    if (m->depth <= NT01_MIC_RAIL_COUNT) ++m->votes[step];
    return step == m->claim_fail ? m->fail_mode : Nt01MicClaimed;
}

static int release(void *ctx, Nt01MicProbeStep step)
{
    Mock *m = ctx;
    assert((unsigned)step + 1u == m->depth);
    event(m, -((int)step + 1));
    if (m->release_fail == step) return -1;
    if (m->depth <= NT01_MIC_RAIL_COUNT) --m->votes[step];
    --m->depth;
    return 0;
}

static Nt01MicProbeOps ops_for(Mock *m)
{
    return (Nt01MicProbeOps){ .ctx = m, .claim = claim, .release = release, .read32 = read32 };
}

static void assert_released(const Mock *m, const Nt01MicProbe *p)
{
    assert(!m->depth && !p->held_steps && !p->device_num && !p->ops.ctx);
    assert(m->votes[Nt01MicRailL15B] == 1u);
    assert(m->votes[Nt01MicRailL3C] == 0u);
    assert(m->votes[Nt01MicRailBOB1] == 2u);
}

static void test_stock_profile(void)
{
    const Nt01MicBoard *b = &nt01_mic_board;
    assert(strcmp(b->rails[Nt01MicRailL15B].resource, "ldob15") == 0);
    assert(strcmp(b->rails[Nt01MicRailL3C].resource, "ldoc3") == 0);
    assert(strcmp(b->rails[Nt01MicRailBOB1].resource, "bobb1") == 0);
    assert(b->rails[Nt01MicRailL15B].microvolts == 1800000u);
    assert(b->rails[Nt01MicRailL3C].microvolts == 1200000u);
    assert(b->rails[Nt01MicRailBOB1].microvolts == 3296000u);
    assert(b->reset_gpio == 107u && b->reset_drive_ma == 16u && b->reset_active_low);
    assert(b->lpi_pinctrl_pa == 0x06e80000u && b->va_macro_pa == 0x06d44000u);
    assert(b->tx_macro_pa == 0x06ae0000u && b->tx_adr == UINT64_C(0x000e01170223));
    assert(b->va_swr_pa == 0x06d30000u && b->va_swr_master_id == 3u);
    assert(b->micbias1_mv == 2500u && b->lpi_drive_ma == 4u && b->lpi_slew_rate == 1u);
    const uint8_t pins[] = { 0u, 1u, 2u, 14u };
    assert(memcmp(b->lpi_pins, pins, sizeof(pins)) == 0);
    assert(b->lpi_function == 1u && b->lpi_bus_hold_mask == 0xeu);
}

static void expect_scan(Mock *m, Nt01MicProbeResult result, uint8_t expected)
{
    const Nt01MicProbeOps ops = ops_for(m);
    uint8_t n = 0xff;
    assert(nt01_mic_probe_find_tx(&ops, &n) == result);
    assert(n == expected && !m->event_count);
}

static void test_tx_identification(void)
{
    Mock m = setup();
    tx_slot(&m, 1, 1);
    expect_scan(&m, Nt01MicProbeOk, 1);
    assert(m.reads == 7u);

    m = setup();
    /* The RX sibling is one byte away; only the TX ID is usable. */
    for (unsigned i = 1; i < 11u; ++i) slot(&m, i, 1, 0x01170224u, 0xeu);
    tx_slot(&m, 11, 1);
    m.change_status_on = 2;
    m.status_xor = 0xff000000u;  /* Group/master/broadcast bits aren't device entries. */
    expect_scan(&m, Nt01MicProbeOk, 11);
    assert(m.reads == 27u);

    m = setup();
    tx_slot(&m, 1, 0);  /* Stale ID words for a detached device. */
    slot(&m, 2, 1, 0x01170224u, 0xeu);
    slot(&m, 3, 1, 0x01170223u, 0x1eu);  /* Mismatched high half. */
    slot(&m, 4, 1, 0x17010e00u, 0x2302u);  /* Wire order instead of register order. */
    expect_scan(&m, Nt01MicProbeNotFound, 0);

    m = setup();
    tx_slot(&m, 11, 2);  /* Alert is not an acceptable TX result. */
    expect_scan(&m, Nt01MicProbeUnstable, 0);

    m = setup();
    tx_slot(&m, 3, 1);
    tx_slot(&m, 8, 2);
    expect_scan(&m, Nt01MicProbeAmbiguous, 0);

    m = setup();
    tx_slot(&m, 4, 1);
    slot(&m, 0, 1, 0, 0);
    expect_scan(&m, Nt01MicProbeUnstable, 0);
    assert(m.reads == 1u);

    m = setup();
    tx_slot(&m, 2, 1);
    slot(&m, 6, 3, 0, 0);
    expect_scan(&m, Nt01MicProbeUnstable, 0);

    for (unsigned bad = 0; bad < 2u; ++bad) {
        m = setup();
        tx_slot(&m, 2, 1);
        slot(&m, 6, 1, bad ? UINT32_MAX : 0u, bad ? UINT32_MAX : 0u);
        expect_scan(&m, Nt01MicProbeUnstable, 0);
    }
    for (unsigned at = 2; at <= 3u; ++at) {
        m = setup();
        tx_slot(&m, 4, 1);
        m.change_status_on = at;
        m.status_xor = 1u << 8u;  /* The device detached during the scan. */
        expect_scan(&m, Nt01MicProbeUnstable, 0);
    }

    m = setup();
    tx_slot(&m, 4, 1);
    m.change_id = 4;
    expect_scan(&m, Nt01MicProbeUnstable, 0);
    for (unsigned at = 1; at <= 7u; ++at) {
        m = setup();
        tx_slot(&m, 4, 1);
        m.fail_read = at;
        expect_scan(&m, Nt01MicProbeReadFailed, 0);
    }

    uint8_t n = 7;
    assert(nt01_mic_probe_find_tx(NULL, &n) == Nt01MicProbeInvalid && n == 0);
    const Nt01MicProbeOps ops = {0};
    assert(nt01_mic_probe_find_tx(&ops, NULL) == Nt01MicProbeInvalid);
    assert(nt01_mic_probe_find_tx(&ops, &n) == Nt01MicProbeInvalid);
}

static void test_session(void)
{
    Mock m = setup();
    const Nt01MicProbeOps ops = ops_for(&m);
    Nt01MicProbe p = { 0 };
    tx_slot(&m, 6, 1);
    m.require_lease = 1;

    assert(nt01_mic_probe_close(&p) == Nt01MicProbeOk);
    assert(nt01_mic_probe_open(&p, &ops) == Nt01MicProbeOk);
    assert(p.held_steps == Nt01MicStepCount && p.device_num == 6u);
    assert(m.votes[Nt01MicRailL15B] == 2 && m.votes[Nt01MicRailL3C] == 1);
    assert(m.votes[Nt01MicRailBOB1] == 3);
    Mock other = setup();
    const Nt01MicProbeOps other_ops = ops_for(&other);
    assert(nt01_mic_probe_open(&p, &other_ops) == Nt01MicProbeBusy);
    assert(!other.event_count && !other.reads);
    assert(nt01_mic_probe_close(&p) == Nt01MicProbeOk);
    assert(nt01_mic_probe_close(&p) == Nt01MicProbeOk);
    assert_released(&m, &p);
    assert(m.event_count == 2 * Nt01MicStepCount);
    for (unsigned i = 0; i < Nt01MicStepCount; ++i) {
        assert(m.events[i] == (int)i + 1);
        assert(m.events[m.event_count - i - 1u] == -((int)i + 1));
    }

    m = setup();
    p = (Nt01MicProbe){ 0 };
    m.require_lease = 1;
    assert(nt01_mic_probe_open(&p, &ops) == Nt01MicProbeNotFound);
    assert(p.start_error == Nt01MicProbeNotFound && p.failed_step == Nt01MicStepCount);
    assert_released(&m, &p);
    for (unsigned i = 0; i < Nt01MicStepCount; ++i) {
        for (unsigned partial = 0; partial < 2u; ++partial) {
            m = setup();
            p = (Nt01MicProbe){ 0 };
            m.claim_fail = (Nt01MicProbeStep)i;
            m.fail_mode = partial ? Nt01MicPartial : Nt01MicRefused;
            assert(nt01_mic_probe_open(&p, &ops) == Nt01MicProbeAcquireFailed);
            assert(p.start_error == Nt01MicProbeAcquireFailed && (unsigned)p.failed_step == i);
            assert_released(&m, &p);
            assert(!m.reads && m.event_count == 2u * i + 1u + partial);
            for (unsigned j = 0; j <= i; ++j) assert(m.events[j] == (int)j + 1);
            for (unsigned j = 0; j < i + partial; ++j)
                assert(m.events[m.event_count - j - 1u] == -((int)j + 1));
        }
    }
}

static void test_failed_cleanup(void)
{
    for (unsigned i = 0; i < Nt01MicStepCount; ++i) {
        Mock m = setup();
        const Nt01MicProbeOps ops = ops_for(&m);
        Nt01MicProbe p = { 0 };
        tx_slot(&m, 3, 1);
        m.release_fail = (Nt01MicProbeStep)i;
        assert(nt01_mic_probe_open(&p, &ops) == Nt01MicProbeOk);
        assert(nt01_mic_probe_close(&p) == Nt01MicProbeReleaseFailed);
        assert(!p.device_num && p.held_steps == i + 1u && m.depth == p.held_steps);
        assert(m.events[m.event_count - 1u] == -((int)i + 1));
        assert(nt01_mic_probe_open(&p, &ops) == Nt01MicProbeBusy);
        m.release_fail = Nt01MicStepCount;
        assert(nt01_mic_probe_close(&p) == Nt01MicProbeOk);
        assert_released(&m, &p);
    }
    Mock m = setup();
    const Nt01MicProbeOps ops = ops_for(&m);
    Nt01MicProbe p = { 0 };
    m.claim_fail = Nt01MicVaTxMacros;
    m.fail_mode = Nt01MicPartial;
    m.release_fail = Nt01MicVaTxMacros;
    assert(nt01_mic_probe_open(&p, &ops) == Nt01MicProbeReleaseFailed);
    assert(p.start_error == Nt01MicProbeAcquireFailed && p.failed_step == Nt01MicVaTxMacros);
    assert(!m.reads && !p.device_num && p.held_steps == (unsigned)Nt01MicVaTxMacros + 1u);
    m.release_fail = Nt01MicStepCount;
    assert(nt01_mic_probe_close(&p) == Nt01MicProbeOk);
    assert_released(&m, &p);

    m = setup();
    p = (Nt01MicProbe){ 0 };
    m.fail_read = 1;
    m.release_fail = Nt01MicVaSwrMaster;
    assert(nt01_mic_probe_open(&p, &ops) == Nt01MicProbeReleaseFailed);
    assert(p.start_error == Nt01MicProbeReadFailed && !p.device_num);
    assert(p.held_steps == Nt01MicStepCount && m.depth == p.held_steps);
    m.release_fail = Nt01MicStepCount;
    assert(nt01_mic_probe_close(&p) == Nt01MicProbeOk);
    assert_released(&m, &p);
}

int main(void)
{
    test_stock_profile();
    test_tx_identification();
    test_session();
    test_failed_cleanup();
    puts("test_nt01_mic_probe_c: PASS (stock profile, TX identity, claim/rollback, cleanup retry)");
    return 0;
}
