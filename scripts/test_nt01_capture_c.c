/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "Nt01Capture.h"

enum { Speaker = 0x1122u, Capture = 0x3344u };
typedef struct {
    Nt01Capture c;
    unsigned steps[32], sync_in, sync_out, commands, reads, fail_send, fail_sync;
    uint32_t token, op, seq, owned[8];
    uint64_t ms;
    Nt01CapClock clock;
    uint32_t regs[Nt01CapClockRegs];
    unsigned writes[24], write_count, fail_write, votes, clock_calls;
    unsigned reg_reads[Nt01CapClockRegs], fault_reg, fault_first, fault_reads;
    unsigned probe_reads, fail_probe;
    uint32_t fault_value;
    int fault_read_io;
    int restoring, refuse_restore;
    Nt01CapPcm pcm;
    int first_pcm;
} Bus;

static const struct { unsigned macro; uint32_t offset, initial, enabled; } clock_regs[] = {
    {Nt01CapVa, 0x000, 0xa0, 0xa1}, {Nt01CapVa, 0x004, 0x40, 0x41},
    {Nt01CapVa, 0x080, 0x20, 0x22}, {Nt01CapTx, 0x000, 0x80, 0x81},
    {Nt01CapTx, 0x004, 0xf0, 0xf1}, {Nt01CapTx, 0x090, 0xa0, 0xa0},
    {Nt01CapTx, 0x100, 0x22, 0x25}, {Nt01CapTx, 0x104, 0x11, 0x11},
    {Nt01CapTx, 0x404, 0x90, 0x10}, {Nt01CapTx, 0x400, 0x83, 0xb4},
};

static unsigned clock_index(unsigned macro, uint32_t offset)
{
    for (unsigned i = 0; i < Nt01CapClockRegs; ++i)
        if (clock_regs[i].macro == macro && clock_regs[i].offset == offset) return i;
    assert(!"unexpected clock register access");
    return 0;
}

static int clock_read(void *ctx, unsigned macro, uint32_t offset, uint32_t *value)
{
    Bus *b = ctx;
    assert(b->votes == 3);
    if (b->c.report.tx_probe && macro == Nt01CapTx) {
        static const uint32_t offsets[] = {0x000, 0x004, 0x080, 0x090, 0x100, 0x400, 0x404};
        const unsigned i = b->probe_reads++;
        const int after = i >= Nt01CapTxWords;
        assert(i < 2 * Nt01CapTxWords && offset == offsets[i % Nt01CapTxWords] && !b->restoring);
        assert(b->write_count == (after ? 4u : 0u));
        for (unsigned j = 0; j < 3; ++j)
            assert(b->regs[j] == (after ? clock_regs[j].enabled : clock_regs[j].initial));
        if (b->probe_reads == b->fail_probe) return -1;
        *value = (after ? 0x2000u : 0x1000u) | offset;
        return 0;
    }
    const unsigned i = clock_index(macro, offset);
    const unsigned n = ++b->reg_reads[i];
    if (b->fault_reg == i + 1u && n >= b->fault_first && n - b->fault_first < b->fault_reads) {
        if (b->fault_read_io) return -1;
        *value = b->fault_value;
    } else *value = b->regs[i];
    return 0;
}

static int clock_write(void *ctx, unsigned macro, uint32_t offset, uint32_t value)
{
    Bus *b = ctx;
    assert(b->votes == 3);
    assert(!b->c.report.tx_probe || macro == Nt01CapVa);
    if (macro == Nt01CapTx && offset == 0x090)
        assert((b->regs[3] & 1u) && (b->regs[4] & 1u)); /* MCLK and FS in both directions */
    const unsigned i = clock_index(macro, offset);
    assert(b->write_count < sizeof(b->writes) / sizeof(b->writes[0]));
    b->writes[b->write_count++] = i;
    if (b->c.report.analog && offset == 0x400) {
        const uint32_t old = b->regs[i];
        if (b->restoring) assert(value == (old & 0x10 ? 0x83u : 0xb4u));
        else assert(value == (old == 0x83u ? 0x93u : old == 0x93u ? 0xb4u : 0xa4u));
    } else if (!b->restoring) {
        assert(!b->commands);
        const int pulse = i == 1 && b->write_count == 2;
        assert(value == (clock_regs[i].enabled | (pulse ? 2u : 0u)));
    } else if (b->refuse_restore) {
        return 0; /* dropped write detected by readback */
    }
    b->regs[i] = value;
    return b->write_count == b->fail_write ? -1 : 0;
}

static int clock_step(void *ctx, uint64_t epoch, int enable, Nt01CapClockReport *r)
{
    Bus *b = ctx;
    assert(epoch == 3 && b->c.report.clocked);
    ++b->clock_calls;
    if (enable) {
        assert(!b->commands && b->c.report.stage == CapClockOn);
        if (b->votes < 3) { r->held = ++b->votes; return 1; }
        const Nt01CapClockIo io = {b, clock_read, clock_write};
        r->rc = b->c.report.tx_probe ? nt01_cap_clock_probe(&b->clock, &io) :
                b->c.report.analog ? nt01_cap_clock_mic_on(&b->clock, &io) : nt01_cap_clock_on(&b->clock, &io);
        if (b->c.report.analog && !r->rc) {
            assert(b->regs[9] == 0xb4u);
            r->rc = nt01_cap_clock_mic_unmute(&b->clock);
        }
        r->failure = b->clock.failure;
        r->tx_pre = b->clock.tx_pre;
        r->tx_post = b->clock.tx_post;
        return r->rc;
    }
    assert(b->c.report.stage == CapClockOff);
    assert(!b->c.report.held && !b->c.report.flight && !b->c.pending);
    if (b->commands) assert(b->steps[b->commands - 1] == CapUnmap);
    if (!b->restoring) {
        b->restoring = 1;
        const int rc = nt01_cap_clock_off(&b->clock);
        r->failure = b->clock.failure;
        if (rc) return r->rc = rc;
        r->restored = b->clock.restored;
    }
    for (unsigned i = 0; i < Nt01CapClockRegs; ++i) assert(b->regs[i] == clock_regs[i].initial);
    if (b->votes) { r->held = --b->votes; return 1; }
    return 0;
}

static uint32_t get(const uint8_t *p)
{
    return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}
static void put(uint8_t *p, uint32_t x)
{
    for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(x >> (8u*i));
}

static int sync_slot(void *ctx, uint32_t slot, uint32_t bytes, int cpu)
{
    Bus *b = ctx;
    assert(slot < 8u && bytes == 960u);
    if (cpu) {
        assert(b->owned[slot] && b->owned[slot] == b->c.slots[slot].token);
        b->owned[slot] = 0u;
        b->sync_in++;
        if (b->c.report.analog) {
            const uint8_t pcm[NT01_AR_CAPTURE_PERIOD_BYTES] = {0, 0, 0, 0x80, 0xff, 0x7f, (uint8_t)(slot + 1u), 0};
            const int first = slot == 0 && !b->first_pcm;
            nt01_cap_pcm_period(&b->pcm, pcm, first);
            b->first_pcm |= first;
        }
    } else {
        assert(!b->owned[slot] && !b->c.slots[slot].token);
        b->sync_out++;
    }
    return b->fail_sync && cpu ? -1 : 0;
}

static int send_msg(void *ctx, const uint8_t *p, uint32_t n, uint64_t epoch, uint32_t limit)
{
    Bus *b = ctx;
    const unsigned step = b->c.report.stage;
    assert(b->c.report.clocked ? b->votes == 3 && !b->restoring : !b->clock_calls);
    assert(epoch == 3u && n <= 480u && get(p) == (n << 8 | 0x60u));
    assert(get(p + 8) == 0x2003u && get(p + 16) > b->seq && (get(p + 16) >> 31));
    b->seq = get(p + 16);
    if (step == b->fail_send) return -1;
    if (step == CapRead) {
        unsigned i = b->reads++ % 8;
        assert(limit == 400 && n == 56 && get(p + 12) == 0x6024 && get(p + 20) == NT01_AR_OP_READ);
        assert(get(p + 24) == 0x90020000u + i * 16384u && get(p + 28) == 1u);
        assert(get(p + 32) == Capture && get(p + 36) == 960u);
        assert(!b->owned[i] && b->sync_out == b->reads);
        b->owned[i] = b->seq;
        return 0;
    }
    assert(limit == 600 && get(p + 12) == 1u && b->commands < 32);
    b->steps[b->commands++] = step;
    b->token = b->seq;
    b->op = get(p + 20);
    if (step == CapMap) {
        assert(b->op == NT01_AR_OP_MEM_MAP && get(p + 32) == 0x90020000u);
        assert(get(p + 36) == 1 && get(p + 40) == 131072u);
    } else if (step == CapUnmap) {
        assert(get(p + 24) == Capture && b->op == NT01_AR_OP_MEM_UNMAP);
    } else if (step >= CapPrepareMic) {
        const unsigned stream = step == CapPrepareStream || step == CapStartStream ||
                                step == CapStopStream || step == CapCloseStream;
        assert(get(p + 60) == (stream ? 0x4003u : 0x4007u));
        assert(b->op == (step <= CapPrepareStream ? 0x01001001u :
                         step <= CapStartStream ? 0x01001002u :
                         step <= CapStopMic ? 0x01001003u : 0x01001004u));
    }
    return 0;
}

static void begin(Bus *b, unsigned intf, int ready)
{
    Nt01CapIo io = {b, send_msg, sync_slot, clock_step};
    nt01_cap_begin(&b->c, &io, b->ms, 3, intf, Speaker, ready);
}

static void tick(Bus *b) { nt01_cap_tick(&b->c, b->ms, 3, 0x400u, 0); }

static void header(uint8_t *p, unsigned n, unsigned src, unsigned token, unsigned op)
{
    memset(p, 0, n);
    put(p, n << 8 | 0x60u); put(p + 4, 0x203u); put(p + 8, src);
    put(p + 12, 0x2003u); put(p + 16, token); put(p + 20, op);
}

static void ack(Bus *b, unsigned status, unsigned handle)
{
    assert(b->c.pending);
    uint8_t p[32];
    const int map = b->op == NT01_AR_OP_MEM_MAP && !status;
    const unsigned n = map ? 28u : 32u;
    header(p, n, 1, b->token, map ? NT01_AR_OP_MEM_MAP_DONE : NT01_GPR_OP_BASIC_RESULT);
    put(p + 24, map ? handle : b->op);
    if (!map) put(p + 28, status);
    assert(nt01_cap_receive(&b->c, p, n, ++b->ms, 3));
}

static void advance(Bus *b, unsigned until)
{
    for (unsigned i = 0; b->c.report.active && i < 24u; ++i) {
        tick(b);
        if (b->c.report.stage == until || !b->c.report.active) return;
        if (!b->c.pending && (b->c.report.stage == CapClockOn || b->c.report.stage == CapClockOff ||
                              b->c.report.stage == CapOpenMic)) continue;
        assert(b->c.pending);
        ack(b, 0, Capture);
    }
    assert(!b->c.report.active);
}

static void setup(Bus *b)
{
    begin(b, 4, 1);
    advance(b, CapRead);
    assert(b->reads == 4 && b->c.report.flight == 4);
}

static unsigned reply(Bus *b, unsigned i, uint8_t *p)
{
    unsigned n = (i & 1u) ? 84u : 80u;
    assert(b->owned[i]);
    header(p, n, 0x6024, b->owned[i], NT01_AR_OP_READ_DONE);
    put(p + 28, 0x90020000u + 16384u*i); put(p + 32, 1);
    put(p + 36, Capture); put(p + 40, 960u);
    return n;
}

static void normal(void)
{
    Bus b = {0};
    setup(&b);
    uint8_t p[84];
    for (unsigned i = 0; i < 100; ++i) {
        /* Reorder two completions; reject duplicates and unrelated ports. */
        const unsigned slot = (i < 2u ? (i ^ 1u) : i) % 8u;
        const unsigned n = reply(&b, slot, p);
        b.ms += 10;
        if (!i) {
            put(p + 12, 0x2001);
            assert(!nt01_cap_receive(&b.c, p, n, b.ms, 3));
            put(p + 12, 0x2003);
            assert(nt01_cap_receive(&b.c, p, n, b.ms, 5) && !b.sync_in);
        }
        assert(nt01_cap_receive(&b.c, p, n, b.ms, 3));
        assert(nt01_cap_receive(&b.c, p, n, b.ms, 3));
        assert(b.c.report.done == i + 1 && b.sync_in == i + 1);
        if (i != 99) tick(&b);
    }
    advance(&b, CapFinish);
    const Nt01CapReport *r = &b.c.report;
    assert(!r->active && !r->rc && !r->blocked && !r->held && !r->flight);
    assert(r->done == 100 && r->sent == 100 && r->high_water == 4 && r->span_ms == 990);
    assert(r->ignored == 100 && r->max_gap_ms == 10 && r->ack_mask == 0x1f7feu);
    assert(b.commands == 15 && b.steps[10] == CapStopStream && b.steps[14] == CapUnmap);
    const unsigned previous = b.seq;
    begin(&b, 3, 1);
    tick(&b);
    assert(b.token > previous && b.c.report.run == 2 && b.c.report.intf == 3);
    assert(nt01_cap_receive(&b.c, p, 84, b.ms, 3) && b.c.pending == b.token);
}

static void failures(void)
{
    for (unsigned step = CapOpenMic; step <= CapStartStream; ++step) {
        Bus b = {0};
        begin(&b,4,1);
        advance(&b,step);
        ack(&b,0x99,0);
        advance(&b,CapFinish);
        assert(b.c.report.failed_stage == step && b.c.report.dsp_status == 0x99);
        assert(b.c.report.rc == CapRejected && !b.c.report.held && !b.reads);
    }
    for (unsigned i = 0; i < 7; ++i) {
        Bus b = {0};
        setup(&b);
        uint8_t p[84];
        unsigned n = reply(&b,1,p);
        const unsigned fields[] = {24,28,32,36,40,44,80};
        put(p + fields[i], 7u);
        assert(nt01_cap_receive(&b.c,p,n,b.ms,3));
        advance(&b,CapFinish);
        assert(!b.sync_in && b.c.report.rc == CapBadRead && b.c.report.cancelled == 4);
        assert(!b.c.report.held && !b.c.report.blocked);
    }
    Bus b = {0};
    begin(&b,4,0); assert(!b.c.report.active && !b.commands);
    begin(&b,5,1); assert(!b.c.report.active && !b.commands);
    begin(&b,4,1); advance(&b,CapMap);
    ack(&b,0,Speaker); advance(&b,CapFinish);
    assert(b.c.report.blocked && b.c.report.rc == CapBadMap && b.steps[b.commands-1] == CapCloseMic);
    b=(Bus){0}; setup(&b); b.ms += 401;
    advance(&b,CapFinish);
    assert(b.c.report.rc == CapTimeout && !b.c.report.held && !b.sync_in);
    b=(Bus){0}; setup(&b); nt01_cap_tick(&b.c,b.ms,5,0,0);
    assert(b.c.report.blocked && !b.c.report.active && b.c.report.rc == CapLinkLost);
    begin(&b,4,1); assert(b.c.report.run == 1);
    b=(Bus){0}; setup(&b); nt01_cap_tick(&b.c,b.ms,3,2,0);
    ack(&b,0,0); advance(&b,CapFinish);
    assert(b.c.report.blocked && b.c.report.rc == CapFault && !b.c.report.held);
    b=(Bus){0}; setup(&b); nt01_cap_tick(&b.c,b.ms,3,0,1);
    assert(b.c.report.stage == CapStopStream);
    ack(&b,0,0); advance(&b,CapCloseStream); ack(&b,12,0); advance(&b,CapFinish);
    assert(b.c.report.rc == CapInterrupted && b.c.report.cleanup_stage == CapCloseStream);
    assert(b.c.report.blocked && b.steps[b.commands-1] == CapCloseMic);
    b=(Bus){0}; begin(&b,4,1); advance(&b,CapMap); b.ms += 601;
    advance(&b,CapFinish);
    assert(b.c.report.rc == CapTimeout && b.c.report.blocked && !b.c.report.held);
    b=(Bus){0}; begin(&b,4,1); b.fail_send=CapOpenMic; tick(&b); tick(&b);
    assert(!b.c.report.active && b.c.report.rc == CapSendFailed);
    b=(Bus){0}; setup(&b); b.fail_sync=1;
    uint8_t p[84]; unsigned n=reply(&b,0,p);
    assert(nt01_cap_receive(&b.c,p,n,b.ms,3));
    advance(&b,CapFinish);
    assert(b.c.report.rc == CapDmaError && !b.c.report.done);
}

static void isolation(void)
{
    Bus b = {0};
    begin(&b, 4, 1);
    tick(&b);
    uint8_t p[84];
    header(p, 32, 1, b.token, NT01_GPR_OP_BASIC_RESULT);
    put(p+24, b.op);
    const unsigned fields[] = {4,8,12,16,24};
    const unsigned bad[] = {0x302,0x6024,0x2001,0,NT01_AR_OP_GRAPH_STOP};
    for (unsigned i=0; i<5; ++i) {
        unsigned old = get(p+fields[i]);
        put(p+fields[i],bad[i]);
        assert(nt01_cap_receive(&b.c,p,32,b.ms,3) == (i!=2));
        assert(b.c.pending == b.token && !b.c.report.held);
        put(p+fields[i],old);
    }
    ack(&b,0,0);
    advance(&b,CapMap);
    header(p,32,1,b.token,NT01_GPR_OP_BASIC_RESULT);
    put(p+24,NT01_AR_OP_MEM_MAP);
    assert(nt01_cap_receive(&b.c,p,32,b.ms,3));
    assert(b.c.pending == b.token && !b.c.report.handle);
    ack(&b,0,Capture);
    advance(&b,CapRead);
    const unsigned n = reply(&b,0,p);
    put(p+16,0x8000deadu);
    assert(nt01_cap_receive(&b.c,p,n,b.ms,3) && !b.sync_in && b.c.report.flight==4);
    nt01_cap_tick(&b.c,b.ms,3,0,1);
    ack(&b,0,0);
    advance(&b,CapFinish);
    assert(b.c.report.rc == CapInterrupted && !b.c.report.blocked && !b.c.report.held);
    assert(b.c.report.cancelled==4 && !b.c.report.flight);

    b=(Bus){0}; setup(&b);
    for (unsigned i=0;i<100;++i) {
        unsigned len=reply(&b,i%8,p);
        assert(nt01_cap_receive(&b.c,p,len,++b.ms,3));
        if (i!=99) tick(&b);
    }
    advance(&b,CapFinish);
    assert(b.c.report.rc==CapCadence && b.c.report.span_ms==99 && !b.c.report.held);
    b=(Bus){0}; setup(&b);
    header(p,32,0x6024,b.owned[0],NT01_GPR_OP_BASIC_RESULT);
    put(p+24,NT01_AR_OP_READ); put(p+28,6);
    assert(nt01_cap_receive(&b.c,p,32,b.ms,3));
    advance(&b,CapFinish);
    assert(b.c.report.rc==CapRejected && b.c.report.dsp_status==6 && !b.sync_in);
}

static void ignored_packet(void)
{
    Bus b = {0};
    uint8_t p[84];
    const Nt01CapReport *r = &b.c.report;
    setup(&b);
    header(p, 32, 0x6123, b.owned[0], NT01_GPR_OP_BASIC_RESULT);
    put(p + 24, NT01_AR_OP_READ);
    put(p + 12, NT01_AR_PORT);
    assert(!nt01_cap_receive(&b.c, p, 32, b.ms, 3));
    put(p + 12, NT01_AR_CAPTURE_PORT);
    assert(nt01_cap_receive(&b.c, p, 32, b.ms, 5));
    assert(!r->ignored && !r->ign_len);
    assert(nt01_cap_receive(&b.c, p, 32, b.ms, 3));
    assert(r->ignored == 1 && r->ign_stage == CapRead && r->ign_len == 32);
    assert(r->ign_src == 0x6123 && r->ign_op == NT01_GPR_OP_BASIC_RESULT);
    assert(r->ign_w0 == NT01_AR_OP_READ && r->flight == 4 && !r->rc);
    unsigned n = reply(&b, 0, p);
    put(p + 16, 0x8000deadu);
    assert(nt01_cap_receive(&b.c, p, n, b.ms, 3));
    assert(r->ignored == 2 && r->ign_src == 0x6123 && r->ign_w0 == NT01_AR_OP_READ);

    b = (Bus){0};
    setup(&b);
    b.ms += 400;
    tick(&b);
    assert(r->stage == CapStopStream && r->rc == CapTimeout);
    for (unsigned i = 0; i < 4; ++i) {
        n = reply(&b, i, p);
        put(p + 24, 0x1a);
        assert(nt01_cap_receive(&b.c, p, n, b.ms, 3));
    }
    ack(&b, 0, 0);
    advance(&b, CapFinish);
    assert(r->ignored == 4 && r->cancelled == 4 && !r->done && !b.sync_in);
    assert(r->ign_stage == CapStopStream && r->ign_len == 80 && r->ign_src == NT01_AR_IID_CAP_SHMEM);
    assert(r->ign_op == NT01_AR_OP_READ_DONE && r->ign_w0 == 0x1a);
    assert(nt01_cap_receive(&b.c, p, n, b.ms, 3) && r->ignored == 4);
    begin(&b, 3, 1);
    assert(r->run == 2 && !r->ignored && !r->ign_stage && !r->ign_len && !r->ign_src &&
           !r->ign_op && !r->ign_w0);

    tick(&b);
    uint8_t truncated[NT01_GPR_HEADER_BYTES];
    header(truncated, sizeof(truncated), 0x5555, b.token, NT01_AR_OP_READ_DONE);
    put(truncated, 0x2070u); /* advertised 32 bytes, 28-byte header; actually only 24 */
    assert(nt01_cap_receive(&b.c, truncated, sizeof(truncated), b.ms, 3));
    assert(r->ignored == 1 && r->ign_stage == CapOpenMic && r->ign_len == sizeof(truncated));
    assert(r->ign_src == 0x5555 && r->ign_op == NT01_AR_OP_READ_DONE && !r->ign_w0);

    b = (Bus){0};
    setup(&b);
    n = reply(&b, 0, p);
    assert(nt01_cap_receive(&b.c, p, n, b.ms + 400, 3));
    assert(r->ignored == 1 && r->ign_stage == CapRead && r->ign_op == NT01_AR_OP_READ_DONE);
    assert(!r->done && !b.sync_in); /* receipt at deadline, before the STOP tick */
}

static void init_clock(Bus *b)
{
    for (unsigned i = 0; i < Nt01CapClockRegs; ++i) b->regs[i] = clock_regs[i].initial;
}

static void clocked_capture(void)
{
    for (unsigned mode = 13; mode <= 14; ++mode) {
        Bus b = {0};
        init_clock(&b);
        begin(&b, mode, 1);
        assert(b.c.report.intf == mode - 10 && b.c.report.stage == CapClockOn);
        advance(&b, CapRead);
        static const unsigned enable[] = {0, 1, 1, 2, 3, 4, 6, 8, 9};
        assert(b.votes == 3 && b.clock_calls == 4 && b.write_count == 9);
        assert(!memcmp(b.writes, enable, sizeof(enable)));
        assert(b.reg_reads[5] == 2 && b.clock.saved[5] == 0xa0); /* No FREQ_MCLK write. */
        for (unsigned i = 0; i < Nt01CapClockRegs; ++i) assert(b.regs[i] == clock_regs[i].enabled);
        if (mode == 14) {
            for (unsigned i = 0; i < NT01_CAP_PERIODS; ++i) {
                uint8_t p[84];
                const unsigned n = reply(&b, i % NT01_CAP_SLOTS, p);
                b.ms += 10;
                assert(nt01_cap_receive(&b.c, p, n, b.ms, 3));
                if (i + 1 < NT01_CAP_PERIODS) tick(&b);
            }
        } else b.ms += 401;
        advance(&b, CapFinish);
        assert(b.c.report.rc == (mode == 14 ? CapOk : CapTimeout));
        assert(b.c.report.clk.restored && !b.c.report.clk.held && !b.c.report.blocked);
        assert(!b.c.report.clk.failure.phase);
        static const unsigned restore[] = {9, 8, 6, 4, 3, 2, 1, 0};
        assert(b.write_count == 17 && !b.votes);
        assert(!memcmp(b.writes + 9, restore, sizeof(restore)));
        assert(b.reg_reads[5] == 3); /* Final verification still reads FREQ_MCLK. */
    }
    for (unsigned fail = 1; fail <= 9; ++fail) {
        Bus b = {0};
        init_clock(&b);
        b.fail_write = fail;
        begin(&b, 14, 1);
        advance(&b, CapFinish);
        assert(!b.commands && !b.votes && b.c.report.clk.restored);
        assert(b.c.report.rc == CapClockError && b.c.report.clk.rc == CapRegIo);
        assert(b.c.report.clk.failure.phase == CapClkWrite);
    }
    Bus b = {0};
    init_clock(&b);
    begin(&b, 14, 1);
    advance(&b, CapRead);
    b.refuse_restore = 1;
    b.ms += 401;
    advance(&b, CapFinish);
    assert(b.c.report.blocked && b.c.report.clk.rc == CapRegRestore);
    assert(b.c.report.clk.held == 3 && !b.c.report.clk.restored);
    assert(b.c.report.clk.failure.phase == CapClkRestoreVerify && b.c.report.clk.failure.idx == 9);
    assert(b.write_count == 10 && b.writes[9] == 9); /* Preserve upstream clocks. */

    b = (Bus){0};
    init_clock(&b);
    begin(&b, 13, 1);
    tick(&b);
    nt01_cap_tick(&b.c, b.ms, 3, 0, 1);
    advance(&b, CapFinish);
    assert(b.c.report.rc == CapInterrupted && !b.commands && !b.write_count && !b.votes);

    b = (Bus){0};
    init_clock(&b);
    b.regs[9] |= 0x20;
    begin(&b, 13, 1);
    for (unsigned i = 0; i < 4; ++i) tick(&b);
    assert(b.c.report.stage == CapClockOff && b.c.report.clk.rc == CapRegBusy && !b.write_count);
    b.regs[9] &= ~0x20u;
    advance(&b, CapFinish);
    assert(!b.votes && !b.c.report.clk.restored);
}

static void amic1_capture(void)
{
    Bus b = {0};
    init_clock(&b);
    begin(&b, 24, 1);
    assert(b.c.report.intf == 4 && b.c.report.analog && b.c.report.clocked && !b.c.report.tx_probe);
    advance(&b, CapRead);
    assert(b.regs[9] == 0xa4u && b.regs[8] == 0x10u); /* CLK_EN set, mute clear; HPF default unchanged */
    assert(!b.reg_reads[0] && !b.reg_reads[1] && !b.reg_reads[2]); /* VA owned by cold link */
    for (unsigned i = 0; i < NT01_CAP_PERIODS; ++i) {
        uint8_t p[84];
        const unsigned n = reply(&b, (i < 2u ? i ^ 1u : i) % NT01_CAP_SLOTS, p);
        b.ms += 10;
        if (!i) {
            assert(nt01_cap_receive(&b.c, p, n, b.ms, 5));
            assert(!b.pcm.samples);
        }
        assert(nt01_cap_receive(&b.c, p, n, b.ms, 3));
        if (i + 1 < NT01_CAP_PERIODS) tick(&b);
    }
    advance(&b, CapFinish);
    const Nt01CapReport *r = &b.c.report;
    assert(r->done == 100 && r->sent == 100 && r->span_ms == 990 && r->max_gap_ms == 10);
    assert(r->rc == CapOk && r->clk.restored && !r->clk.held && !r->held && !r->blocked);
    assert(b.pcm.samples == 48000 && b.pcm.nonzero == 300 && b.pcm.min == -32768 && b.pcm.max == 32767);
    assert(b.pcm.peak == 32768 && b.pcm.sum == 342 && b.pcm.abs_sum == 6553942);
    assert(b.pcm.first4[0] == 0 && b.pcm.first4[1] == -32768 && b.pcm.first4[2] == 32767 && b.pcm.first4[3] == 1);
    puts("PASS AMIC1 DMA: 100/100 periods, 48000 S16LE samples, ordered first4 and verified TX rollback");
}

static void assert_clock_failure(const Bus *b, unsigned phase, unsigned i, uint32_t saved,
                                 uint32_t exp, uint32_t got)
{
    const Nt01CapClockFailure *f = &b->clock.failure;
    assert(f->phase == phase && f->idx == i && f->macro == clock_regs[i].macro);
    assert(f->off == clock_regs[i].offset && f->saved == saved && f->exp == exp && f->got == got);
}

static void clock_register_diagnostics(void)
{
    Bus b = {.votes = 3};
    const Nt01CapClockIo io = {&b, clock_read, clock_write};

    init_clock(&b);
    b.fault_reg = 4; b.fault_first = 1; b.fault_reads = 1; b.fault_read_io = 1;
    assert(nt01_cap_clock_on(&b.clock, &io) == CapRegIo && !b.write_count);
    assert_clock_failure(&b, CapClkSnapshotRead, 3, UINT32_MAX, UINT32_MAX, UINT32_MAX);
    assert(!nt01_cap_clock_off(&b.clock) && !b.clock.restored);

    b = (Bus){.votes = 3};
    init_clock(&b);
    b.regs[9] |= 0x20u;
    assert(nt01_cap_clock_on(&b.clock, &io) == CapRegBusy && !b.write_count);
    assert_clock_failure(&b, CapClkBusy, 9, 0xa3, 0x83, 0xa3);

    b = (Bus){.votes = 3, .fault_reg = 4, .fault_first = 2, .fault_reads = 1, .fault_value = 0x8c};
    init_clock(&b);
    assert(nt01_cap_clock_on(&b.clock, &io) == CapRegIo && b.write_count == 4);
    b.restoring = 1;
    assert(!nt01_cap_clock_off(&b.clock) && b.clock.restored);
    assert_clock_failure(&b, CapClkPreWrite, 3, 0x80, 0x80, 0x8c);

    b = (Bus){.votes = 3, .fail_write = 2};
    init_clock(&b);
    assert(nt01_cap_clock_on(&b.clock, &io) == CapRegIo);
    assert_clock_failure(&b, CapClkWrite, 1, 0x40, 0x43, UINT32_MAX); /* failed clear pulse */

    b = (Bus){.votes = 3, .fault_reg = 2, .fault_first = 3, .fault_reads = 2, .fault_value = 0x43};
    init_clock(&b);
    assert(!nt01_cap_clock_on(&b.clock, &io) && b.reg_reads[1] == 5);
    assert(b.write_count == 9 && !b.clock.failure.phase); /* no repeated writes */
    b.restoring = 1;
    assert(!nt01_cap_clock_off(&b.clock) && b.clock.restored);

    b = (Bus){.votes = 3, .fault_reg = 1, .fault_first = 3, .fault_reads = 3, .fault_value = 0xa0};
    init_clock(&b);
    assert(nt01_cap_clock_on(&b.clock, &io) == CapRegIo && b.write_count == 1 && b.reg_reads[0] == 5);
    assert_clock_failure(&b, CapClkPostWrite, 0, 0xa0, 0xa1, 0xa0);

    b = (Bus){.votes = 3, .fault_reg = 1, .fault_first = 3, .fault_reads = 1, .fault_value = 0x1a1};
    init_clock(&b);
    assert(nt01_cap_clock_on(&b.clock, &io) == CapRegIo && b.reg_reads[0] == 3);
    assert_clock_failure(&b, CapClkPostWrite, 0, 0xa0, 0xa1, 0x1a1); /* unrelated bits not ignored */
    b.restoring = 1;
    b.fail_write = b.write_count + 1;
    assert(nt01_cap_clock_off(&b.clock) == CapRegRestore && !b.clock.restored);
    assert_clock_failure(&b, CapClkPostWrite, 0, 0xa0, 0xa1, 0x1a1); /* first failure wins */

    b = (Bus){.votes = 3, .fault_reg = 10, .fault_first = 4, .fault_reads = 1, .fault_read_io = 1};
    init_clock(&b);
    assert(!nt01_cap_clock_on(&b.clock, &io));
    b.restoring = 1;
    assert(nt01_cap_clock_off(&b.clock) == CapRegRestore && b.write_count == 9);
    assert_clock_failure(&b, CapClkRestoreRead, 9, 0x83, 0x83, UINT32_MAX);

    b = (Bus){.votes = 3, .fail_write = 10};
    init_clock(&b);
    assert(!nt01_cap_clock_on(&b.clock, &io));
    b.restoring = 1;
    assert(nt01_cap_clock_off(&b.clock) == CapRegRestore);
    assert_clock_failure(&b, CapClkRestoreWrite, 9, 0x83, 0x83, UINT32_MAX);

    b = (Bus){.votes = 3};
    init_clock(&b);
    assert(!nt01_cap_clock_on(&b.clock, &io));
    b.regs[5] = 0xa1; /* FREQ_MCLK changed externally after the skipped write. */
    b.restoring = 1;
    assert(nt01_cap_clock_off(&b.clock) == CapRegRestore && b.regs[5] == 0xa1);
    assert_clock_failure(&b, CapClkRestoreVerify, 5, 0xa0, 0xa0, 0xa1);
    assert(b.write_count == 17); /* No rollback write to the unowned register. */

    b = (Bus){.votes = 3};
    init_clock(&b);
    b.regs[5] = 0xa1; /* Non-default bit must be cleared with both TX gates on. */
    assert(!nt01_cap_clock_on(&b.clock, &io) && b.regs[5] == 0xa0);
    assert(b.write_count == 10 && b.writes[6] == 5);
    b.restoring = 1;
    assert(!nt01_cap_clock_off(&b.clock) && b.clock.restored && b.regs[5] == 0xa1);
    assert(b.write_count == 19 && b.writes[13] == 5);
}

static void clock_snapshot_mode(void)
{
    const unsigned failure[] = {0, 4, 11}; /* clean, pre 0x090 fail, post 0x090 fail */
    for (unsigned n = 0; n < sizeof(failure)/sizeof(failure[0]); ++n) {
        Bus b = {.fail_probe = failure[n]};
        init_clock(&b);
        const Nt01CapIo io = {&b, NULL, NULL, clock_step};
        nt01_cap_begin(&b.c, &io, b.ms, 3, 10, 0, 1);
        const Nt01CapReport *r = &b.c.report;
        assert(r->tx_probe && r->clocked && !r->intf && r->stage == CapClockOn);
        advance(&b, CapFinish);
        assert(!r->active && !r->blocked && !r->held && !r->sent && !r->ack_mask && !b.commands);
        assert(r->clk.restored && !r->clk.held && !r->clk.pending && !b.votes);
        if (n == 1) {
            assert(!b.write_count && r->clk.tx_pre.valid == 7 && !r->clk.tx_post.valid);
            assert(r->clk.failure.phase == CapClkTxPreRead);
        } else {
            static const unsigned va_writes[] = {0, 1, 1, 2, 2, 1, 0};
            assert(b.write_count == 7 && !memcmp(b.writes, va_writes, sizeof(va_writes)));
            assert(r->clk.tx_pre.valid == 0x7f && r->clk.tx_post.valid == (n ? 7u : 0x7fu));
            assert(r->clk.tx_pre.words[3] == 0x1090);
            if (n) assert(r->clk.failure.phase == CapClkTxPostRead && r->clk.failure.saved == 0x1090);
            else assert(r->clk.tx_post.words[3] == 0x2090 && r->clk.tx_post.words[6] == 0x2404);
        }
        if (n) {
            assert(r->rc == CapClockError && r->clk.rc == CapRegIo);
            assert(r->clk.failure.idx == 3 && r->clk.failure.macro == Nt01CapTx && r->clk.failure.off == 0x090);
        } else {
            assert(r->rc == CapOk && !r->clk.failure.phase);
            /* The completed snapshot must not fence the next manual capture. */
            const Nt01Capture prev = b.c;
            b = (Bus){.c = prev};
            init_clock(&b);
            begin(&b, 14, 1);
            assert(r->run == 2 && r->active && !r->tx_probe && !r->clk.tx_pre.valid && !r->clk.tx_post.valid);
            advance(&b, CapRead);
            assert(b.reads == 4 && b.commands == 10);
        }
    }
}

int main(void)
{
    normal();
    failures();
    isolation();
    ignored_packet();
    clocked_capture();
    amic1_capture();
    clock_register_diagnostics();
    clock_snapshot_mode();
    puts("PASS capture: read-only TX snapshot, FREQ_MCLK zero/skip and gated rollback, DMA and ignored packets");
    return 0;
}
