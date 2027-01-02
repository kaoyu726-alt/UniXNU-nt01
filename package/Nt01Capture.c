/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "Nt01Capture.h"
#include "Nt01Adsp.h"

enum {
    Mic = 1u, Stream = 2u, Mapped = 4u, MicRunning = 8u, StreamRunning = 16u,
    CommandMs = 600u, ReadMs = 400u, RunMs = 4500u, FaultMask = 0xc00001feu,
};

static uint32_t next_token(Nt01Capture *c)
{
    c->serial = (c->serial + 1u) & 0x7fffffffu;
    return 0x80000000u | c->serial;
}

static void fail(Nt01Capture *c, int rc, uint32_t status)
{
    Nt01CapReport *r = &c->report;
    if (!r->rc) {
        r->rc = rc;
        r->dsp_status = status;
        r->failed_stage = r->stage;
    }
    if (r->stage >= CapStopStream && !r->cleanup_stage) {
        r->cleanup_stage = r->stage;
        r->cleanup_status = status;
    }
}

static void finish(Nt01Capture *c, uint64_t now)
{
    Nt01CapReport *r = &c->report;
    if (r->held || c->pending || r->flight) r->blocked = 1u;
    r->elapsed_ms = (uint32_t)(now - c->start_ms);
    r->stage = CapFinish;
    r->active = 0u;
}

void nt01_cap_begin(Nt01Capture *c, const Nt01CapIo *io, uint64_t now, uint64_t epoch,
                    uint32_t intf, uint32_t speaker_handle, int ready)
{
    if (c->report.active || c->report.blocked) return;
    const uint32_t run = c->report.run + 1u, serial = c->serial;
    *c = (Nt01Capture){ .serial = serial, .start_ms = now, .epoch = epoch,
        .speaker_handle = speaker_handle };
    c->report.run = run;
    c->report.intf = intf;
    if (!ready || !io || !io->send || !io->sync || !(epoch & 1u) ||
        !speaker_handle || (intf != 3u && intf != 4u)) {
        c->report.rc = CapUnavailable;
        return;
    }
    c->io = *io;
    c->report.active = 1u;
    c->report.stage = CapOpenMic;
}

/* Only advance the ownership flags following an ACK. If a command times out,
 * close potentially opened graphs but never invent an unmap handle. */
static void command_end(Nt01Capture *c, int rc, uint32_t status, uint32_t handle)
{
    Nt01CapReport *r = &c->report;
    const uint32_t step = r->stage;
    c->pending = 0u;
    if (rc == CapOk && step == CapMap && (!handle || handle == c->speaker_handle)) {
        r->blocked = 1u;
        rc = CapBadMap;
    }
    if (rc != CapOk) {
        fail(c, rc, status);
        if (rc == CapTimeout) {
            if (step == CapOpenMic) r->held |= Mic;
            if (step == CapOpenStream) r->held |= Stream;
            if (step == CapStartMic) r->held |= MicRunning;
            if (step == CapStartStream) r->held |= StreamRunning;
            if (step == CapMap) r->blocked = 1u;
        }
        r->stage = step < CapStopStream ? CapStopStream : step + 1u;
        return;
    }
    r->ack_mask |= 1u << step;
    switch (step) {
    case CapOpenMic: r->held |= Mic; break;
    case CapOpenStream: r->held |= Stream; break;
    case CapMap: r->handle = handle; r->held |= Mapped; break;
    case CapStartMic: r->held |= MicRunning; break;
    case CapStartStream: r->held |= StreamRunning; break;
    case CapStopStream: r->held &= ~StreamRunning; break;
    case CapStopMic: r->held &= ~MicRunning; break;
    case CapCloseStream:
        r->held &= ~(Stream | StreamRunning);
        r->cancelled += r->flight;
        r->flight = 0u;
        for (unsigned i = 0; i < NT01_CAP_SLOTS; ++i) c->slots[i].token = 0u;
        break;
    case CapCloseMic: r->held &= ~(Mic | MicRunning); break;
    case CapUnmap: r->held &= ~Mapped; break;
    default: break;
    }
    r->stage++;
}

static uint32_t build_command(Nt01Capture *c, uint8_t *p, uint32_t n, uint32_t t)
{
    Nt01CapReport *r = &c->report;
    uint32_t sg = NT01_AR_SG_MIC;
    switch (r->stage) {
    case CapOpenMic: return nt01_ar_open_mic_device(p, n, t);
    case CapConfigMic: return nt01_ar_config_mic_device(p, n, t, r->intf, 1u);
    case CapOpenStream: return nt01_ar_open_capture_stream(p, n, t);
    case CapConfigStream: return nt01_ar_config_capture_stream(p, n, t);
    case CapConfigShmem: return nt01_ar_config_capture_shmem(p, n, t);
    case CapMap: return nt01_ar_map(p, n, t, NT01_CAP_BASE, NT01_CAP_BYTES);
    case CapUnmap: return nt01_ar_unmap(p, n, t, r->handle);
    case CapPrepareStream: case CapStartStream: case CapStopStream: case CapCloseStream:
        sg = NT01_AR_SG_CAPTURE; break;
    default: break;
    }
    const uint32_t op = r->stage <= CapPrepareStream ? NT01_AR_OP_GRAPH_PREPARE :
                        r->stage <= CapStartStream ? NT01_AR_OP_GRAPH_START :
                        r->stage <= CapStopMic ? NT01_AR_OP_GRAPH_STOP : NT01_AR_OP_GRAPH_CLOSE;
    return nt01_ar_graph_cmd(p, n, t, op, sg);
}

static uint32_t word(const uint8_t *p)
{
    return p[0] | ((uint32_t)p[1] << 8u) | ((uint32_t)p[2] << 16u) | ((uint32_t)p[3] << 24u);
}

static int send_packet(Nt01Capture *c, uint8_t *p, uint32_t n, uint32_t limit)
{
    if (n < NT01_GPR_HEADER_BYTES || n > NT01_ADSP_MAX_MESSAGE) return -1;
    /* Reuse APM builders without sharing the speaker's GPR return port. */
    p[8] = (uint8_t)NT01_AR_CAPTURE_PORT;
    p[9] = (uint8_t)(NT01_AR_CAPTURE_PORT >> 8u);
    p[10] = p[11] = 0u;
    return c->io.send(c->io.ctx, p, n, c->epoch, limit);
}

static void pump(Nt01Capture *c, uint64_t now, uint8_t *p)
{
    Nt01CapReport *r = &c->report;
    if (r->flight && now >= c->deadline_ms) fail(c, CapTimeout, 0u);
    while (!r->rc && r->sent < NT01_CAP_PERIODS && r->flight < NT01_CAP_WINDOW) {
        const unsigned i = r->sent % NT01_CAP_SLOTS;
        if (c->slots[i].token) break; /* never recycle a missing or out-of-order slot */
        Nt01ArCaptureRead q = { NT01_CAP_BASE + i * NT01_CAP_STRIDE, next_token(c),
                                r->handle, NT01_AR_CAPTURE_PERIOD_BYTES };
        const uint32_t n = nt01_ar_read_capture(p, NT01_ADSP_MAX_MESSAGE, &q);
        if (c->io.sync(c->io.ctx, i, q.bytes, 0)) { fail(c, CapDmaError, 0u); break; }
        if (send_packet(c, p, n, ReadMs)) { fail(c, CapSendFailed, 0u); break; }
        c->slots[i] = q;
        if (!r->flight) c->deadline_ms = now + ReadMs;
        ++r->sent;
        if (++r->flight > r->high_water) r->high_water = r->flight;
    }
    if (r->done == NT01_CAP_PERIODS && (r->span_ms < 800u || r->span_ms > 1300u))
        fail(c, CapCadence, 0u);
    if (r->rc || r->done == NT01_CAP_PERIODS) r->stage = CapStopStream;
}

void nt01_cap_tick(Nt01Capture *c, uint64_t now, uint64_t epoch, uint32_t fsr, int yield_output)
{
    Nt01CapReport *r = &c->report;
    if (!r->active) return;
    r->fsr |= fsr;
    if (epoch != c->epoch) {
        fail(c, CapLinkLost, 0u);
        r->blocked = 1u;
        finish(c, now);
        return;
    }
    if (fsr & FaultMask) {
        fail(c, CapFault, 0u);
        r->blocked = 1u;
    }
    if (r->stage < CapStopStream) {
        if (yield_output) fail(c, CapInterrupted, 0u);
        if (now - c->start_ms >= RunMs) fail(c, CapTimeout, 0u);
    }
    if (c->pending) {
        if (now < c->deadline_ms) return;
        command_end(c, CapTimeout, 0u, 0u);
    }
    if (r->rc && r->stage < CapStopStream) r->stage = CapStopStream;
    uint8_t packet[NT01_ADSP_MAX_MESSAGE];
    if (r->stage == CapRead) {
        pump(c, now, packet);
        if (r->stage == CapRead) return;
    }
    if (r->stage >= CapStopStream) {
        static const uint32_t need[] = {StreamRunning, MicRunning, Stream, Mic, Mapped};
        while (r->stage < CapFinish && !(r->held & need[r->stage - CapStopStream])) ++r->stage;
        /* Never unmap a buffer while an unclosed graph could still own it. */
        if (r->stage == CapFinish || (r->stage == CapUnmap && (r->held & (Mic | Stream)))) {
            finish(c, now);
            return;
        }
    }
    const uint32_t token = next_token(c);
    const uint32_t len = build_command(c, packet, sizeof(packet), token);
    if (send_packet(c, packet, len, CommandMs)) { command_end(c, CapSendFailed, 0u, 0u); return; }
    c->opcode = word(packet + 20u);
    c->pending = token;
    c->deadline_ms = now + CommandMs;
}

static void receive_read(Nt01Capture *c, const uint8_t *p, uint32_t n, uint64_t now)
{
    Nt01CapReport *r = &c->report;
    const uint32_t token = word(p + 16u);
    unsigned i = 0u;
    while (i < NT01_CAP_SLOTS && c->slots[i].token != token) ++i;
    if (!token || i == NT01_CAP_SLOTS) { ++r->ignored; return; }
    Nt01ArCaptureDone d;
    if (!nt01_ar_parse_capture_done(p, n, &d)) {
        Nt01ArAnswer a;
        if (nt01_ar_parse(p, n, &a) == Nt01ArBasicResult &&
            a.result_opcode == NT01_AR_OP_READ && a.status) fail(c, CapRejected, a.status);
        else fail(c, CapBadRead, 0u);
        return;
    }
    r->last_bytes = d.bytes;
    const Nt01ArCaptureRead *q = &c->slots[i];
    if (d.status || d.address != q->address || d.handle != q->handle ||
        d.bytes != q->bytes || d.offset || d.metadata_bytes) {
        fail(c, CapBadRead, d.status);
        return;
    }
    if (c->io.sync(c->io.ctx, i, d.bytes, 1)) { fail(c, CapDmaError, 0u); return; }
    if (!r->done) c->first_ms = now;
    else if (now - c->last_ms > r->max_gap_ms) r->max_gap_ms = (uint32_t)(now - c->last_ms);
    c->last_ms = now;
    r->span_ms = (uint32_t)(now - c->first_ms);
    c->deadline_ms = now + ReadMs;
    c->slots[i].token = 0u;
    --r->flight;
    ++r->done;
}

int nt01_cap_receive(Nt01Capture *c, const uint8_t *p, uint32_t n, uint64_t now, uint64_t epoch)
{
    if (!p || n < NT01_GPR_HEADER_BYTES || word(p + 12u) != NT01_AR_CAPTURE_PORT) return 0;
    Nt01CapReport *r = &c->report;
    if (!r->active || epoch != c->epoch) return 1;
    if (n > NT01_AR_MAX_PACKET || word(p) >> 8u != n || now >= c->deadline_ms) {
        ++r->ignored;
        return 1;
    }
    if (r->stage == CapRead && !r->rc && word(p + 8u) == NT01_AR_IID_CAP_SHMEM) {
        receive_read(c, p, n, now);
        return 1;
    }
    Nt01ArAnswer a;
    const int kind = nt01_ar_parse(p, n, &a);
    if (!c->pending || a.src_port != NT01_AR_APM_IID || a.token != c->pending) {
        ++r->ignored;
        return 1;
    }
    if (kind == Nt01ArMapped && r->stage == CapMap)
        command_end(c, CapOk, 0u, a.handle);
    else if (kind == Nt01ArBasicResult && a.result_opcode == c->opcode &&
             (a.status || r->stage != CapMap))
        command_end(c, a.status ? CapRejected : CapOk, a.status, 0u);
    else ++r->ignored;
    return 1;
}
