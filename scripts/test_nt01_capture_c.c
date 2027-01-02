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
} Bus;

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
    Nt01CapIo io = {b, send_msg, sync_slot};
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

int main(void)
{
    normal();
    failures();
    isolation();
    puts("PASS capture: 100 periods, isolated ports/handles, DMA ownership, deadlines, reverse cleanup");
    return 0;
}
