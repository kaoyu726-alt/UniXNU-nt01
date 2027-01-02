/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifdef NDEBUG
#error "NT01 microphone host tests require active assertions"
#endif
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "Nt01MicProbe.h"
#include "Nt01LpassPrm.h"

#define PRM_TEST_PORT 0x2002u

typedef struct {
    unsigned calls, held;
    unsigned not_sent_on, rejected_on, unknown_on, corrupt_on;
    Nt01PrmRequest command[20];
} PrmMock;

static void word32(uint8_t *out, uint32_t word)
{
    for (unsigned i = 0; i < 4; ++i) out[i] = (uint8_t)(word >> (8u * i));
}

static uint32_t load32(const uint8_t *in)
{
    return (uint32_t)in[0] | ((uint32_t)in[1] << 8u) | ((uint32_t)in[2] << 16u) |
           ((uint32_t)in[3] << 24u);
}

static void prm_response(uint8_t *out, unsigned bytes, const Nt01PrmRequest *q, uint32_t status)
{
    assert(bytes >= 32u && bytes <= 44u);
    memset(out, 0, bytes);
    word32(out, (bytes << 8u) | 0x60u);
    word32(out + 4, 0x0203u);
    word32(out + 8, 2u);
    word32(out + 12, q->port);
    word32(out + 16, q->token);
    word32(out + 20, q->enable ? 0x02001002u : 0x02001003u);
    word32(out + 24, q->vote == Nt01PrmTxMclk ? 0x0800102cu : 0x08001032u);
    word32(out + 28, status);
}

static Nt01PrmXferResult prm_exchange(void *ctx, const Nt01PrmRequest *req, const uint8_t *out,
                                     uint32_t size, uint8_t *reply, uint32_t cap, uint32_t *received)
{
    PrmMock *m = ctx;
    assert(m->calls < sizeof(m->command) / sizeof(m->command[0]));
    assert(cap >= 44u && size >= 60u && size <= 76u && load32(out + 16) == req->token);
    assert(req->port == PRM_TEST_PORT);
    if (m->calls) assert(req->token > m->command[m->calls - 1u].token);
    m->command[m->calls++] = *req;
    assert(req->enable ? (unsigned)req->vote == m->held : (unsigned)req->vote + 1u == m->held);
    if (m->calls == m->not_sent_on) return Nt01PrmXferNotSent;
    const unsigned rejected = m->calls == m->rejected_on;
    if (!rejected) {
        if (req->enable) ++m->held;
        else --m->held;
    }
    if (m->calls == m->unknown_on) return Nt01PrmXferUnknown;
    *received = 32u;
    prm_response(reply, *received, req, rejected ? 7u : 0u);
    if (m->calls == m->corrupt_on) word32(reply + 16, req->token - 1u);
    return Nt01PrmXferReply;
}

static Nt01PrmIo prm_io(PrmMock *m)
{
    return (Nt01PrmIo){ .ctx = m, .port = PRM_TEST_PORT, .exchange = prm_exchange };
}

static void test_prm_wire(void)
{
    uint8_t bytes[80];
    for (unsigned vote = 0; vote != 3u; ++vote) {
        for (unsigned on = 0; on != 2u; ++on) {
            const Nt01PrmRequest req = { PRM_TEST_PORT, 0x12345678u, (Nt01PrmVote)vote, (uint8_t)on };
            const uint32_t n = vote != 2u ? 60u : (on ? 76u : 64u);
            const uint32_t words[] = {
                (n << 8u) | 0x60u, 0x0302u, 0x2002u, 2u, 0x12345678u,
                on ? 0x0100100fu : 0x01001010u,
                0u, 0u, 0u, n - 40u,
                2u, vote < 2u ? 0x08001032u : 0x0800102cu, n - 56u, 0u,
                vote == 1u ? 2u : 1u, 0x30cu, 19200000u, 1u, 0u,
            };
            memset(bytes, 0xaa, sizeof(bytes));
            assert(nt01_prm_build(bytes, n - 1u, &req) == 0u && bytes[0] == 0xaau);
            assert(nt01_prm_build(bytes, n, &req) == n && bytes[n] == 0xaau);
            for (uint32_t i = 0; i != n / 4u; ++i) assert(load32(bytes + 4u * i) == words[i]);
        }
    }

    const Nt01PrmRequest q = { PRM_TEST_PORT, 9u, Nt01PrmTxMclk, 1u };
    Nt01PrmRequest bad = q;
    bad.token = 0u;
    assert(!nt01_prm_build(bytes, sizeof(bytes), &bad));
    bad = q;
    bad.port = 0x2001u;
    assert(!nt01_prm_build(bytes, sizeof(bytes), &bad));
    bad = q;
    bad.vote = Nt01PrmVoteCount;
    assert(!nt01_prm_build(bytes, sizeof(bytes), &bad));
    bad = q;
    bad.enable = 2;
    assert(!nt01_prm_build(bytes, sizeof(bytes), &bad));
    assert(!nt01_prm_build(NULL, sizeof(bytes), &q));
    assert(!nt01_prm_build(bytes, sizeof(bytes), NULL));

    uint32_t status = UINT32_MAX;
    prm_response(bytes, 32, &q, 0u);
    for (uint32_t i = 0; i < 32u; ++i) {
        assert(nt01_prm_reply(bytes, i, &q, &status) == Nt01PrmIgnoreReply && !status);
    }
    assert(nt01_prm_reply(bytes, 32, &q, &status) == Nt01PrmApplied && !status);
    for (unsigned i = 0; i < 7; ++i) {
        prm_response(bytes, 32, &q, 0u);
        bytes[i * 4u] ^= 1u;  /* length/version, domain, src, dst, token, opcode or param */
        assert(nt01_prm_reply(bytes, 32, &q, &status) == Nt01PrmIgnoreReply && !status);
    }
    prm_response(bytes, 32, &q, 0u);
    assert(nt01_prm_reply(bytes, 33, &q, &status) == Nt01PrmIgnoreReply);
    assert(nt01_prm_reply(bytes, 45, &q, &status) == Nt01PrmIgnoreReply);
    bad = q;
    bad.enable = 0u;
    assert(nt01_prm_reply(bytes, 32, &bad, &status) == Nt01PrmIgnoreReply);
    prm_response(bytes, 32, &bad, 5u);
    assert(nt01_prm_reply(bytes, 32, &bad, &status) == Nt01PrmRejected && status == 5u);
    assert(nt01_prm_reply(bytes, 32, &q, &status) == Nt01PrmIgnoreReply);

    prm_response(bytes, 32, &q, 0u);
    word32(bytes + 20, 0x02001005u);
    word32(bytes + 24, 0x0100100fu);
    assert(nt01_prm_reply(bytes, 32, &q, &status) == Nt01PrmIgnoreReply);
    word32(bytes + 28, 9u);
    assert(nt01_prm_reply(bytes, 32, &q, &status) == Nt01PrmRejected && status == 9u);
    word32(bytes + 24, 0x01001010u);
    assert(nt01_prm_reply(bytes, 32, &q, &status) == Nt01PrmIgnoreReply);
    prm_response(bytes, 36, &q, 0u);
    assert(nt01_prm_reply(bytes, 36, &q, NULL) == Nt01PrmApplied);
    word32(bytes + 32, 1u);
    assert(nt01_prm_reply(bytes, 36, &q, NULL) == Nt01PrmIgnoreReply);
    prm_response(bytes, 44, &q, 1u);
    word32(bytes + 32, 1u);
    word32(bytes + 36, 0x30cu);
    word32(bytes + 40, 2u);
    assert(nt01_prm_reply(bytes, 44, &q, &status) == Nt01PrmRejected && status == 1u);
    word32(bytes + 36, 0x307u);
    assert(nt01_prm_reply(bytes, 44, &q, &status) == Nt01PrmIgnoreReply);
}

static void test_prm_steps(void)
{
    PrmMock m = {0};
    Nt01PrmLease lease = {0};
    Nt01PrmIo io = prm_io(&m);
    uint8_t reply[32];
    for (unsigned i = 0; i < 6; ++i) {
        const int enable = i < 3;
        m.unknown_on = i + 1;
        const unsigned prefix = lease.held;
        assert(nt01_prm_step(&lease, &io, enable) == Nt01PrmPending);
        assert(lease.held == prefix && m.calls == i + 1);
        assert(nt01_prm_step(&lease, &io, !enable) == Nt01PrmPending && m.calls == i + 1);
        prm_response(reply, sizeof(reply), &lease.pending, 0);
        word32(reply + 16, lease.pending.token + 1);
        assert(nt01_prm_late_reply(&lease, reply, sizeof(reply)) == Nt01PrmPending);
        word32(reply + 16, lease.pending.token);
        assert(nt01_prm_late_reply(&lease, reply, sizeof(reply)) == Nt01PrmOk);
        assert(!lease.pending.token && lease.held == m.held);
    }
    assert(nt01_prm_step(&lease, &io, 0) == Nt01PrmOk && m.calls == 6);
    assert(!lease.held && !m.held && !lease.io.exchange);

    m = (PrmMock){.rejected_on = 2};
    assert(nt01_prm_step(&lease, &io, 1) == Nt01PrmOk);
    assert(nt01_prm_step(&lease, &io, 1) == Nt01PrmDspRejected && m.calls == 2);
    assert(lease.held == 1 && m.held == 1 && !lease.pending.token);
    assert(nt01_prm_step(&lease, &io, 0) == Nt01PrmOk && m.calls == 3);
    assert(!lease.held && !m.held);
}

static void test_prm_lease(void)
{
    PrmMock m = { 0 };
    const Nt01PrmIo ops = prm_io(&m);
    Nt01PrmLease lease = { 0 };
    assert(nt01_prm_acquire(&lease, &ops) == Nt01PrmOk);
    assert(lease.held == 3u && m.held == 3u && !lease.pending.token);
    assert(nt01_prm_acquire(&lease, &ops) == Nt01PrmBusy);
    assert(nt01_prm_release(&lease) == Nt01PrmOk && m.calls == 6u);
    for (unsigned i = 0; i < 3; ++i) {
        assert(m.command[i].enable && (unsigned)m.command[i].vote == i);
        assert(!m.command[5u - i].enable && m.command[5u - i].vote == m.command[i].vote);
    }
    assert(!lease.held && !m.held && lease.last_token == 6u);
    assert(nt01_prm_acquire(&lease, &ops) == Nt01PrmOk && m.command[6].token == 7u);
    assert(nt01_prm_release(&lease) == Nt01PrmOk && !m.held && m.calls == 12u);
    assert(nt01_prm_release(&lease) == Nt01PrmOk && m.calls == 12u);

    for (unsigned i = 1; i <= 3; ++i) {
        for (unsigned remote = 0; remote < 2; ++remote) {
            m = (PrmMock){ .not_sent_on = remote ? 0u : i, .rejected_on = remote ? i : 0u };
            lease = (Nt01PrmLease){ 0 };
            const Nt01PrmResult r = remote ? Nt01PrmDspRejected : Nt01PrmNotSent;
            assert(nt01_prm_acquire(&lease, &ops) == r);
            assert(lease.start_error == r && lease.cleanup_error == Nt01PrmOk);
            assert(lease.firmware_status == (remote ? 7u : 0u));
            assert(!lease.held && !m.held && m.calls == i + i - 1u);
        }
        m = (PrmMock){ .not_sent_on = 7u - i };
        lease = (Nt01PrmLease){ 0 };
        assert(nt01_prm_acquire(&lease, &ops) == Nt01PrmOk);
        assert(nt01_prm_release(&lease) == Nt01PrmNotSent && lease.held == i && m.held == i);
        assert(nt01_prm_release(&lease) == Nt01PrmOk && !lease.held && !m.held);
    }

    m = (PrmMock){ .rejected_on = 3, .not_sent_on = 4 };
    lease = (Nt01PrmLease){ 0 };
    assert(nt01_prm_acquire(&lease, &ops) == Nt01PrmCleanupFailed);
    assert(lease.start_error == Nt01PrmDspRejected && lease.cleanup_error == Nt01PrmNotSent);
    assert(lease.held == 2u && m.held == 2u);
    assert(nt01_prm_release(&lease) == Nt01PrmOk && !m.held);

    uint8_t late[32];
    for (unsigned applied = 0; applied <= 1; ++applied) {
        m = (PrmMock){ .unknown_on = 2, .rejected_on = applied ? 0u : 2u };
        lease = (Nt01PrmLease){ 0 };
        assert(nt01_prm_acquire(&lease, &ops) == Nt01PrmPending);
        assert(m.held == 1u + applied && lease.held == 1u && lease.pending.token == 2u);
        assert(nt01_prm_release(&lease) == Nt01PrmPending && m.calls == 2u);
        assert(nt01_prm_acquire(&lease, &ops) == Nt01PrmBusy && m.calls == 2u);
        prm_response(late, sizeof(late), &lease.pending, applied ? 0u : 7u);
        word32(late + 16, 1u);
        assert(nt01_prm_late_reply(&lease, late, sizeof(late)) == Nt01PrmPending);
        word32(late + 16, 2u);
        assert(nt01_prm_late_reply(&lease, late, sizeof(late)) ==
               (applied ? Nt01PrmOk : Nt01PrmDspRejected));
        assert(nt01_prm_late_reply(&lease, late, sizeof(late)) == Nt01PrmInvalid);
        assert(lease.held == 1u + applied && m.calls == 2u);
        assert(nt01_prm_release(&lease) == Nt01PrmOk && !lease.held && !m.held);
    }

    m = (PrmMock){ .corrupt_on = 5 };
    lease = (Nt01PrmLease){ 0 };
    assert(nt01_prm_acquire(&lease, &ops) == Nt01PrmOk);
    assert(nt01_prm_release(&lease) == Nt01PrmPending && m.calls == 5u);
    assert(m.held == 1u && lease.held == 2u && lease.pending.token == 5u);
    assert(nt01_prm_release(&lease) == Nt01PrmPending && m.calls == 5u);
    prm_response(late, sizeof(late), &lease.pending, 0u);
    assert(nt01_prm_late_reply(&lease, late, sizeof(late)) == Nt01PrmOk);
    assert(nt01_prm_release(&lease) == Nt01PrmOk && !m.held && m.calls == 6u);
    assert(m.command[5].vote == Nt01PrmLpassCore && m.command[5].token == 6u);

    m = (PrmMock){ 0 };
    lease = (Nt01PrmLease){ .last_token = UINT32_MAX - 5u };
    assert(nt01_prm_acquire(&lease, &ops) == Nt01PrmTokenExhausted && !m.calls);
}


typedef struct {
    uint32_t version, status;
    uint32_t status_xor;
    uint32_t lo[12], hi[12];
    unsigned status_reads, change_status_on, change_id, id_reads;
    unsigned reads, fail_read;
    int events[2 * Nt01MicStepCount + 2];
    unsigned event_count, depth, votes[NT01_MIC_RAIL_COUNT];
    Nt01MicProbeStep claim_fail, release_fail;
    Nt01MicClaim fail_mode;
    int require_lease, use_prm;
    PrmMock prm_model;
    Nt01PrmLease prm;
} Mock;

static Mock setup(void)
{
    return (Mock) {
        .version = 0x02000000u,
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
    if (m->use_prm) assert(m->prm.held == 3u && m->prm_model.held == 3u);
    if (++m->reads == m->fail_read) return -1;
    if (offset == 0u) {
        assert(m->reads == 1u);
        *value = m->version;
        return 0;
    }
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
    if (m->use_prm && step == Nt01MicLpassClocks) {
        const Nt01PrmIo io = prm_io(&m->prm_model);
        if (nt01_prm_acquire(&m->prm, &io) != Nt01PrmOk) {
            if (!m->prm.held && !m->prm.pending.token) return Nt01MicRefused;
            ++m->depth;
            return Nt01MicPartial;
        }
    }
    ++m->depth;
    if (m->depth <= NT01_MIC_RAIL_COUNT) ++m->votes[step];
    return step == m->claim_fail ? m->fail_mode : Nt01MicClaimed;
}

static int release(void *ctx, Nt01MicProbeStep step)
{
    Mock *m = ctx;
    assert((unsigned)step + 1u == m->depth);
    event(m, -((int)step + 1));
    if (m->release_fail == step ||
        (m->use_prm && step == Nt01MicLpassClocks && nt01_prm_release(&m->prm) != Nt01PrmOk))
        return -1;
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
    Nt01MicSwrSnapshot s = { .device_num = 0xff };
    assert(nt01_mic_probe_read_tx(&ops, &s) == result);
    assert(s.device_num == expected && !m->event_count);
    assert(s.confirmed_adr == (expected ? UINT64_C(0x000e01170223) : UINT64_C(0)));
    if (result == Nt01MicProbeOk) {
        assert(s.hw_version == m->version && s.initial_slave_status == m->status);
        assert(s.last_slave_status == m->status);
    }
}

static void test_tx_identification(void)
{
    Mock m = setup();
    tx_slot(&m, 1, 1);
    expect_scan(&m, Nt01MicProbeOk, 1);
    assert(m.reads == 8u);

    m = setup();
    /* The RX sibling is one byte away; only the TX ID is usable. */
    for (unsigned i = 1; i < 11u; ++i) slot(&m, i, 1, 0x01170224u, 0xeu);
    tx_slot(&m, 11, 1);
    m.change_status_on = 2;
    m.status_xor = 0xff000000u;  /* Group/master/broadcast bits aren't device entries. */
    expect_scan(&m, Nt01MicProbeOk, 11);
    assert(m.reads == 28u);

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
    assert(m.reads == 2u);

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
    for (unsigned at = 1; at <= 8u; ++at) {
        m = setup();
        tx_slot(&m, 4, 1);
        m.fail_read = at;
        expect_scan(&m, Nt01MicProbeReadFailed, 0);
    }

    const uint32_t wrong[] = { 0u, UINT32_MAX, 0x01070000u, 0x03010000u };
    for (unsigned i = 0; i < sizeof(wrong) / sizeof(wrong[0]); ++i) {
        m = setup();
        m.version = wrong[i];
        tx_slot(&m, 4, 1);
        expect_scan(&m, Nt01MicProbeWrongMasterVersion, 0);
        assert(m.reads == 1u);
    }

    Nt01MicSwrSnapshot s = { .hw_version = 7u, .device_num = 7 };
    assert(nt01_mic_probe_read_tx(NULL, &s) == Nt01MicProbeInvalid);
    assert(!s.hw_version && !s.device_num);
    const Nt01MicProbeOps ops = {0};
    assert(nt01_mic_probe_read_tx(&ops, NULL) == Nt01MicProbeInvalid);
    assert(nt01_mic_probe_read_tx(&ops, &s) == Nt01MicProbeInvalid);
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

static void test_one_shot_with_prm(void)
{
    Mock m = setup();
    const Nt01MicProbeOps ops = ops_for(&m);
    Nt01MicProbe p = { 0 };
    m.use_prm = 1;
    m.require_lease = 1;
    tx_slot(&m, 6, 1);
    assert(nt01_mic_probe_run_once(&p, &ops) == Nt01MicProbeOk);
    assert_released(&m, &p);
    assert(p.snapshot.hw_version == 0x02000000u && p.snapshot.device_num == 6u);
    assert(m.prm_model.calls == 6u && !m.prm.held && !m.prm_model.held);

    m = setup();
    m.use_prm = 1;
    m.prm_model.rejected_on = 3;
    assert(nt01_mic_probe_run_once(&p, &ops) == Nt01MicProbeAcquireFailed);
    assert_released(&m, &p);
    assert(p.failed_step == Nt01MicLpassClocks && !m.reads && !p.snapshot.device_num);
    assert(m.prm_model.calls == 5u && !m.prm.held && !m.prm_model.held);

    m = setup();
    m.use_prm = 1;
    m.version = 0x01070000u;
    tx_slot(&m, 6, 1);
    assert(nt01_mic_probe_run_once(&p, &ops) == Nt01MicProbeWrongMasterVersion);
    assert_released(&m, &p);
    assert(m.prm_model.calls == 6u && !m.prm.held && !m.prm_model.held && m.reads == 1u);

    m = setup();
    m.use_prm = 1;
    m.prm_model.unknown_on = 4;  /* Lost TX MCLK release response. */
    tx_slot(&m, 6, 1);
    assert(nt01_mic_probe_run_once(&p, &ops) == Nt01MicProbeReleaseFailed);
    assert(p.start_error == Nt01MicProbeOk && p.snapshot.device_num == 6u && !p.device_num);
    assert(p.held_steps == Nt01MicLpassClocks + 1u && m.votes[0] == 2);
    assert(nt01_mic_probe_close(&p) == Nt01MicProbeReleaseFailed && m.prm_model.calls == 4u);
    uint8_t late[32];
    prm_response(late, sizeof(late), &m.prm.pending, 0u);
    assert(nt01_prm_late_reply(&m.prm, late, sizeof(late)) == Nt01PrmOk);
    assert(nt01_mic_probe_close(&p) == Nt01MicProbeOk);
    assert_released(&m, &p);
    assert(m.prm_model.calls == 6u && !m.prm.held && !m.prm_model.held);
}

int main(void)
{
    test_prm_wire();
    test_prm_steps();
    test_prm_lease();
    test_stock_profile();
    test_tx_identification();
    test_session();
    test_failed_cleanup();
    test_one_shot_with_prm();
    puts("test_nt01_mic_probe_c: PASS (LPASS wire/lease, SWR v2 gate, TX identity, one-shot rollback)");
    return 0;
}
