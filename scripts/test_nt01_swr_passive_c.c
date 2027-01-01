/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifdef NDEBUG
#error "NT01 SoundWire tests require assertions"
#endif
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "Nt01SwrPassive.h"

typedef struct {
    uint32_t gpio_cfg, gpio_io, va, tx, version, cfg, owner, link, status;
    unsigned reset_reads, va_reads, version_reads, config_reads, owner_reads, link_reads, status_reads, id_reads;
    unsigned nreads, master_reads, fail_on;
    unsigned change_va_at, change_link_at, last_reset_diff, change_version_at;
    uint32_t id1[12], id2[12];
} Device;

static void slot(Device *d, unsigned num, uint32_t status, uint32_t lo, uint32_t hi)
{
    assert(num > 0 && num <= 11u);
    d->status &= ~(3u << (2u * num));
    d->status |= status << (2u * num);
    d->id1[num] = lo;
    d->id2[num] = hi;
}

static Device ref(void)
{
    Device d = { .gpio_cfg = 0x3c0u, .gpio_io = 2u, .va = 1u, .tx = 0u,
                 .version = 0x02000000u, .cfg = 3u, .owner = 1u, .link = 1u };
    slot(&d, 6, 1, 0x01170223u, 0x000eu);
    return d;
}

static int read32(void *ctx, Nt01SwrWindow w, uint32_t off, uint32_t *v)
{
    Device *d = ctx;
    assert(nt01_swr_passive_allows(w, off));
    if (++d->nreads == d->fail_on) return -1;
    switch (w) {
    case Nt01SwrGpio107:
        if (off == NT01_SWR_GPIO_CFG) {
            *v = d->gpio_cfg;
            if (++d->reset_reads >= 2u && d->last_reset_diff) *v ^= 0x40u;
        } else {
            assert(off == NT01_SWR_GPIO_IO);
            *v = d->gpio_io | (d->reset_reads & 1u); /* Input level is not the latch. */
        }
        return 0;
    case Nt01SwrVaMacro:
        assert(off == 8u);
        *v = ++d->va_reads == d->change_va_at ? 0u : d->va;
        return 0;
    case Nt01SwrTxMacro:
        assert(off == 8u);
        *v = d->tx;
        return 0;
    case Nt01SwrMaster:
        ++d->master_reads;
        switch (off) {
        case 0x00:
            *v = ++d->version_reads == d->change_version_at ? (d->version ^ 1u) : d->version;
            return 0;
        case 0x04: *v = d->cfg; ++d->config_reads; return 0;
        case 0x18: *v = d->owner; ++d->owner_reads; return 0;
        case 0x5064:
            *v = ++d->link_reads == d->change_link_at ? 0u : d->link;
            return 0;
        case 0x1090: *v = d->status; ++d->status_reads; return 0;
        default: {
            const unsigned n = (off - 0x530u) / 8u;
            assert(n >= 1u && n <= 11u);
            ++d->id_reads;
            *v = off & 4u ? d->id2[n] : d->id1[n];
            return 0;
        }
        }
    default:
        assert(0 && "unexpected MMIO window");
        return -1;
    }
}

static Nt01SwrPassiveReport scan(Device *d, Nt01SwrPassiveResult want)
{
    const Nt01SwrPassiveIo io = { d, read32 };
    Nt01SwrPassiveReport result;
    memset(&result, 0xff, sizeof(result));
    assert(nt01_swr_passive_scan(&io, &result) == want);
    return result;
}

static void gate_cases(void)
{
    Device d = ref();
    d.va = 0;
    Nt01SwrPassiveReport r = scan(&d, Nt01SwrPassiveVaGated);
    assert(!d.master_reads && !r.attempted_tx && r.stable && r.before.valid == 0xfu);

    d = ref();
    d.va = 3; /* clock bit is set but macro reset is asserted */
    r = scan(&d, Nt01SwrPassiveVaGated);
    assert(!d.master_reads && r.stable);

    d = ref();
    d.version = 0x01050000u;
    r = scan(&d, Nt01SwrPassiveWrongVersion);
    assert(d.master_reads == 2u && !d.config_reads && !r.attempted_tx && r.stable);

    d = ref();
    d.cfg = 2;
    r = scan(&d, Nt01SwrPassiveMasterDisabled);
    assert(d.version_reads == 2u && d.config_reads == 2u && !d.owner_reads && !r.attempted_tx);

    d = ref();
    d.owner = 2;
    r = scan(&d, Nt01SwrPassiveOtherOwner);
    assert(!d.link_reads && !d.status_reads && !r.attempted_tx);

    d = ref();
    d.link = 0;
    r = scan(&d, Nt01SwrPassiveLinkIdle);
    assert(!d.status_reads && !d.id_reads && d.link_reads == 2u);

    d = ref();
    d.gpio_io = 0;
    r = scan(&d, Nt01SwrPassiveResetNotReleased);
    assert(!d.status_reads && !d.id_reads && !r.attempted_tx && r.stable);
    d = ref();
    d.gpio_cfg |= 4u; /* Not muxed as GPIO. */
    r = scan(&d, Nt01SwrPassiveResetNotReleased);
    assert(!r.attempted_tx && !d.id_reads);
}

static void scan_cases(void)
{
    Device d = ref();
    Nt01SwrPassiveReport r = scan(&d, Nt01SwrPassiveOk);
    assert(r.stable && r.attempted_tx && r.tx.device_num == 6u && r.tx_result == Nt01MicProbeOk);
    assert(r.tx.confirmed_adr == UINT64_C(0x000e01170223));
    assert(r.before.valid == 0xffu && r.after.valid == r.before.valid);
    assert(r.before.value[Nt01SwrFieldResetLatch] == 2u && r.after.value[Nt01SwrFieldResetLatch] == 2u);
    assert(r.io_window == Nt01SwrWindowCount && d.id_reads == 4u);
    const unsigned reads = d.nreads;

    d = ref();
    slot(&d, 6, 1, 0x01170224u, 0x000eu); /* RX ID is not TX. */
    r = scan(&d, Nt01SwrPassiveTxUnconfirmed);
    assert(r.stable && r.attempted_tx && !r.tx.device_num && r.tx_result == Nt01MicProbeNotFound);

    d = ref();
    slot(&d, 9, 1, 0x01170223u, 0x000eu);
    r = scan(&d, Nt01SwrPassiveTxUnconfirmed);
    assert(r.tx_result == Nt01MicProbeAmbiguous && !r.tx.device_num);

    d = ref();
    d.last_reset_diff = 1;
    r = scan(&d, Nt01SwrPassiveStateChanged);
    assert(!r.stable);

    d = ref();
    d.change_version_at = 2; /* Changed between the gate and exact scan; final restored. */
    r = scan(&d, Nt01SwrPassiveStateChanged);
    assert(r.before.value[Nt01SwrFieldVersion] == r.after.value[Nt01SwrFieldVersion]);

    d = ref();
    d.change_va_at = 2; /* Gate just before first master MMIO. */
    r = scan(&d, Nt01SwrPassiveIoFailed);
    assert(!d.master_reads && !r.attempted_tx);

    d = ref();
    d.change_link_at = 3; /* Collapsed during the survey; return before the status read. */
    r = scan(&d, Nt01SwrPassiveIoFailed);
    assert(r.tx_result == Nt01MicProbeReadFailed && !d.status_reads && !r.tx.device_num);

    /* Every otherwise successful read can fail independently; none may pass. */
    for (unsigned i = 1; i <= reads; ++i) {
        d = ref();
        d.fail_on = i;
        r = scan(&d, Nt01SwrPassiveIoFailed);
        assert(r.io_window < Nt01SwrWindowCount);
    }
}

int main(void)
{
    static const uint32_t denied[] = { 0x8u, 0x500u, 0x530u, 0x534u, 0x539u, 0x590u,
                                      0x1000u, 0x4064u, 0x6064u, 0x5060u, 0xffffffffu };
    for (unsigned i = 0; i < sizeof(denied) / sizeof(denied[0]); ++i)
        assert(!nt01_swr_passive_allows(Nt01SwrMaster, denied[i]));
    assert(!nt01_swr_passive_allows(Nt01SwrWindowCount, 0u));
    Nt01SwrPassiveReport r;
    assert(nt01_swr_passive_scan(NULL, &r) == Nt01SwrPassiveInvalid);
    assert(nt01_swr_passive_scan(NULL, NULL) == Nt01SwrPassiveInvalid);
    gate_cases();
    scan_cases();
    puts("NT01 VA SWR passive: PASS (gated MMIO, TX identity, no writes, snapshot consistency, injected read failures)");
    return 0;
}
