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
    if (r->stage >= CapStopStream && r->stage <= CapUnmap && !r->cleanup_stage) {
        r->cleanup_stage = r->stage;
        r->cleanup_status = status;
    }
}

static void finish(Nt01Capture *c, uint64_t now)
{
    Nt01CapReport *r = &c->report;
    if (r->held || c->pending || r->flight) r->blocked = 1u;
    if (r->clocked && r->stage != CapClockOff) {
        r->stage = CapClockOff;
        return;
    }
    r->elapsed_ms = (uint32_t)(now - c->start_ms);
    r->stage = CapFinish;
    r->active = 0u;
}

void nt01_cap_begin(Nt01Capture *c, const Nt01CapIo *io, uint64_t now, uint64_t epoch,
                    uint32_t mode, uint32_t speaker_handle, int ready)
{
    if (c->report.active || c->report.blocked) return;
    const uint32_t run = c->report.run + 1u, serial = c->serial;
    *c = (Nt01Capture){ .serial = serial, .start_ms = now, .epoch = epoch,
        .speaker_handle = speaker_handle };
    c->report.run = run;
    c->report.tx_probe = mode == 10u;
    c->report.analog = mode == 24u;
    c->report.clocked = c->report.tx_probe || mode == 13u || mode == 14u || c->report.analog;
    c->report.intf = c->report.analog ? 4u : c->report.clocked ? mode - 10u : mode;
    if (!ready || !io || !(epoch & 1u) ||
        (!c->report.tx_probe && (!io->send || !io->sync || !speaker_handle ||
                                 (c->report.intf != 3u && c->report.intf != 4u))) ||
        (c->report.clocked && !io->clock)) {
        c->report.rc = CapUnavailable;
        return;
    }
    c->io = *io;
    c->report.active = 1u;
    c->report.stage = c->report.clocked ? CapClockOn : CapOpenMic;
}

void nt01_cap_pcm_period(Nt01CapPcm *s, const uint8_t *p, int first)
{
    for (unsigned i = 0; i < NT01_AR_CAPTURE_PERIOD_BYTES / 2u; ++i, p += 2u) {
        const int32_t u = (int32_t)p[0] | ((int32_t)p[1] << 8);
        const int32_t v = u >= 32768 ? u - 65536 : u;
        const uint32_t abs = (uint32_t)(v < 0 ? -v : v);
        if (!s->samples || v < s->min) s->min = v;
        if (!s->samples || v > s->max) s->max = v;
        if (abs > s->peak) s->peak = abs;
        s->nonzero += v != 0;
        s->sum += v;
        s->abs_sum += abs;
        s->samples++;
        if (first && i < 4u) s->first4[i] = v;
    }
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

/* The caller has checked the real buffer length and private destination port.
 * Use the actual length, not the advertised size, when sampling a bogus packet. */
static void ignore(Nt01CapReport *r, const uint8_t *p, uint32_t n)
{
    ++r->ignored;
    if (!r->ign_len) {
        const uint32_t header = ((word(p) >> 4u) & 0xfu) * 4u;
        r->ign_stage = r->stage;
        r->ign_len = n;
        r->ign_src = word(p + 8u);
        r->ign_op = word(p + 20u);
        if (header >= NT01_GPR_HEADER_BYTES && n >= header + 4u)
            r->ign_w0 = word(p + header);
    }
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
    if (r->stage == CapClockOff) {
        const int rc = c->io.clock(c->io.ctx, c->epoch, 0, &r->clk);
        if (rc > 0) return;
        if (rc < 0) {
            fail(c, CapClockError, 0u);
            r->blocked = 1u;
        }
        finish(c, now);
        return;
    }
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
    if (r->stage == CapClockOn) {
        if (yield_output) fail(c, CapInterrupted, 0u);
        if (now - c->start_ms >= RunMs) fail(c, CapTimeout, 0u);
        if (!r->rc) {
            const int rc = c->io.clock(c->io.ctx, c->epoch, 1, &r->clk);
            if (rc > 0) return;
            if (rc == 0 && !r->tx_probe) { r->stage = CapOpenMic; return; }
            if (rc < 0) fail(c, CapClockError, 0u);
        }
        finish(c, now);
        return;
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
    if (!token || i == NT01_CAP_SLOTS) { ignore(r, p, n); return; }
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
    if (!r->active || r->tx_probe || epoch != c->epoch) return 1;
    if (n > NT01_AR_MAX_PACKET || word(p) >> 8u != n || now >= c->deadline_ms) {
        ignore(r, p, n);
        return 1;
    }
    if (r->stage == CapRead && !r->rc && word(p + 8u) == NT01_AR_IID_CAP_SHMEM) {
        receive_read(c, p, n, now);
        return 1;
    }
    Nt01ArAnswer a;
    const int kind = nt01_ar_parse(p, n, &a);
    if (!c->pending || a.src_port != NT01_AR_APM_IID || a.token != c->pending) {
        ignore(r, p, n);
        return 1;
    }
    if (kind == Nt01ArMapped && r->stage == CapMap)
        command_end(c, CapOk, 0u, a.handle);
    else if (kind == Nt01ArBasicResult && a.result_opcode == c->opcode &&
             (a.status || r->stage != CapMap))
        command_end(c, a.status ? CapRejected : CapOk, a.status, 0u);
    else ignore(r, p, n);
    return 1;
}

/* SM8650's upstream DT uses the SM8550 macro fallback (LPASS v11) and
 * supplies TX fsgen from VA. Follow the VA fsgen and TX MCLK/DEC0 sequences
 * of lpass-{va,tx}-macro.c without enabling SoundWire or an analog input.
 * The AIF1 mixer is a software channel map; CODEC_DMA already selects bit 0.
 * CI 53290015719 read back FREQ_MCLK as 0 even with TX MCLK and FS on.
 * Stock 19.2 MHz tx_core_clk uses FREQ_MCLK = 0x00 (lpass-tx-macro.c:744).
 * No VA FS_CNT_BYPASS request exists for the SM8550 fallback. */
static const struct {
    uint32_t macro, offset, mask, value, busy;
} cap_clock_regs[Nt01CapClockRegs] = {
    {Nt01CapVa, 0x000u, 0x01u, 0x01u, 0x01u}, /* MCLK_CONTROL */
    {Nt01CapVa, 0x004u, 0x03u, 0x01u, 0x03u}, /* FS_CNT_CONTROL, including CLR */
    {Nt01CapVa, 0x080u, 0x02u, 0x02u, 0x02u}, /* TOP_CFG0: FS broadcast */
    /* Keep these gates on if FREQ_MCLK needs a write or rollback.
     * FREQ_MCLK is still snapshotted and verified when no write is needed. */
    {Nt01CapTx, 0x000u, 0x01u, 0x01u, 0x01u}, /* MCLK_CONTROL */
    {Nt01CapTx, 0x004u, 0x01u, 0x01u, 0x01u}, /* FS_CNT_CONTROL */
    {Nt01CapTx, 0x090u, 0x01u, 0x00u, 0x00u}, /* FREQ_MCLK: 0 for 19.2 MHz */
    {Nt01CapTx, 0x100u, 0x0fu, 0x05u, 0x00u}, /* DEC0 SMIC: SWR_MIC4 */
    {Nt01CapTx, 0x104u, 0x03u, 0x01u, 0x00u}, /* DEC0 source: SWR_MIC */
    {Nt01CapTx, 0x404u, 0x80u, 0x00u, 0x00u}, /* DEC0 ADC_DMIC_SEL: SWR */
    {Nt01CapTx, 0x400u, 0x3fu, 0x34u, 0x20u}, /* DEC0: clock, mute, 48 kHz */
};

enum { VaFsIndex = 1u, VaFsClear = 2u, VaClockRegs = 3u, ClockReadbackTries = 3u,
       DecCtl = Nt01CapClockRegs - 1u, DecMute = 0x10u, DecClock = 0x20u };

static int clock_fail(Nt01CapClock *c, uint32_t phase, unsigned i, uint32_t exp, uint32_t got, int rc)
{
    if (!c->failure.phase) {
        const uint32_t saved = phase == CapClkSnapshotRead ? UINT32_MAX : c->saved[i];
        c->failure = (Nt01CapClockFailure){phase, i, cap_clock_regs[i].macro,
            cap_clock_regs[i].offset, saved, exp, got};
    }
    return rc;
}

static int sample_tx(Nt01CapClock *c, const Nt01CapClockIo *io, int after)
{
    static const uint32_t offsets[Nt01CapTxWords] = {0x000u, 0x004u, 0x080u, 0x090u,
                                                   0x100u, 0x400u, 0x404u};
    Nt01CapTxSample *sample = after ? &c->tx_post : &c->tx_pre;
    for (unsigned i = 0u; i < Nt01CapTxWords; ++i) {
        uint32_t word;
        if (io->read(io->ctx, Nt01CapTx, offsets[i], &word)) {
            c->failure = (Nt01CapClockFailure){after ? CapClkTxPostRead : CapClkTxPreRead,
                i, Nt01CapTx, offsets[i], after ? c->tx_pre.words[i] : UINT32_MAX, UINT32_MAX, UINT32_MAX};
            return CapRegIo;
        }
        sample->words[i] = word;
        sample->valid |= 1u << i;
    }
    return 0;
}

static int clock_on(Nt01CapClock *c, const Nt01CapClockIo *io, unsigned first, int probe)
{
    if (!c || !io || !io->read || !io->write || c->attempted) return CapRegInvalid;
    *c = (Nt01CapClock){ .io = *io };
    const unsigned count = probe ? VaClockRegs : Nt01CapClockRegs;
    /* Check all ownership guards before changing any registers. */
    for (unsigned i = first; i < count; ++i) {
        const uint32_t busy = cap_clock_regs[i].busy;
        if (io->read(io->ctx, cap_clock_regs[i].macro, cap_clock_regs[i].offset, &c->saved[i]))
            return clock_fail(c, CapClkSnapshotRead, i, UINT32_MAX, UINT32_MAX, CapRegIo);
        if (c->saved[i] & busy)
            return clock_fail(c, CapClkBusy, i, c->saved[i] & ~busy, c->saved[i], CapRegBusy);
    }
    c->first = first;
    c->saved_count = count;
    if (probe && sample_tx(c, io, 0)) return CapRegIo;
    for (unsigned i = first; i < count; ++i) {
        const unsigned macro = cap_clock_regs[i].macro;
        const uint32_t off = cap_clock_regs[i].offset;
        const uint32_t value = (c->saved[i] & ~cap_clock_regs[i].mask) | cap_clock_regs[i].value;
        uint32_t check = UINT32_MAX;
        if (io->read(io->ctx, macro, off, &check))
            return clock_fail(c, CapClkPreWrite, i, c->saved[i], UINT32_MAX, CapRegIo);
        if (check != c->saved[i])
            return clock_fail(c, CapClkPreWrite, i, c->saved[i], check, CapRegIo);
        const int pulse = i == VaFsIndex;
        if (!pulse && value == check) continue; /* No write, no register ownership. */
        c->attempted |= 1u << i; /* Include an ambiguous failed write in the unwind. */
        if (first && i == DecCtl && !(check & DecMute) && io->write(io->ctx, macro, off, check | DecMute))
            return clock_fail(c, CapClkWrite, i, check | DecMute, UINT32_MAX, CapRegIo);
        if (pulse && io->write(io->ctx, macro, off, value | VaFsClear))
            return clock_fail(c, CapClkWrite, i, value | VaFsClear, UINT32_MAX, CapRegIo);
        if (io->write(io->ctx, macro, off, value))
            return clock_fail(c, CapClkWrite, i, value, UINT32_MAX, CapRegIo);
        /* A clock-domain latch can still expose the prior word (or the VA
         * clear pulse). Allow a bounded re-read, not a retry of any write.
         * Require the complete target word and fail on any other value. */
        for (unsigned n = 0u; n < ClockReadbackTries; ++n) {
            if (io->read(io->ctx, macro, off, &check))
                return clock_fail(c, CapClkPostWrite, i, value, UINT32_MAX, CapRegIo);
            if (check == value) break;
            if (n + 1u == ClockReadbackTries ||
                (check != c->saved[i] && (!pulse || check != (value | VaFsClear)) &&
                 !(first && i == DecCtl && check == (c->saved[i] | DecMute))))
                return clock_fail(c, CapClkPostWrite, i, value, check, CapRegIo);
        }
    }
    return probe ? sample_tx(c, io, 1) : 0;
}

int nt01_cap_clock_on(Nt01CapClock *c, const Nt01CapClockIo *io)
{
    return clock_on(c, io, 0u, 0);
}

int nt01_cap_clock_probe(Nt01CapClock *c, const Nt01CapClockIo *io)
{
    return clock_on(c, io, 0u, 1);
}

int nt01_cap_clock_mic_on(Nt01CapClock *c, const Nt01CapClockIo *io)
{
    /* lpass-tx-macro.c reset defaults: HPF field (CFG0[6:5]) 0, VOL_CTL +0x40c 0 dB.
     * Preserve both fields; the diagnostic does not provide gain/HPF controls. */
    return clock_on(c, io, VaClockRegs, 0);
}

int nt01_cap_clock_mic_unmute(Nt01CapClock *c)
{
    if (!c || c->first != VaClockRegs || !(c->attempted & (1u << DecCtl))) return CapRegInvalid;
    const uint32_t off = cap_clock_regs[DecCtl].offset;
    const uint32_t want = (c->saved[DecCtl] & ~cap_clock_regs[DecCtl].mask) | cap_clock_regs[DecCtl].value;
    uint32_t got = UINT32_MAX;
    if (c->io.read(c->io.ctx, Nt01CapTx, off, &got) || got != want)
        return clock_fail(c, CapClkPreWrite, DecCtl, want, got, CapRegIo);
    if (c->io.write(c->io.ctx, Nt01CapTx, off, want & ~DecMute))
        return clock_fail(c, CapClkWrite, DecCtl, want & ~DecMute, UINT32_MAX, CapRegIo);
    if (c->io.read(c->io.ctx, Nt01CapTx, off, &got) || got != (want & ~DecMute))
        return clock_fail(c, CapClkPostWrite, DecCtl, want & ~DecMute, got, CapRegIo);
    return 0;
}

int nt01_cap_clock_off(Nt01CapClock *c)
{
    if (!c) return CapRegInvalid;
    c->restored = 0u;
    const Nt01CapClockIo *io = &c->io;
    for (unsigned i = Nt01CapClockRegs; i-- > 0u;) {
        const uint32_t bit = 1u << i;
        if (!(c->attempted & bit)) continue;
        const unsigned macro = cap_clock_regs[i].macro;
        const uint32_t off = cap_clock_regs[i].offset, mask = cap_clock_regs[i].mask;
        uint32_t check;
        if (io->read(io->ctx, macro, off, &check))
            return clock_fail(c, CapClkRestoreRead, i, c->saved[i], UINT32_MAX, CapRegRestore);
        if (c->first && i == DecCtl && (check & DecClock) && !(check & DecMute)) {
            const uint32_t muted = check | DecMute;
            if (io->write(io->ctx, macro, off, muted) || io->read(io->ctx, macro, off, &check) || check != muted)
                return clock_fail(c, CapClkRestoreVerify, i, muted, check, CapRegRestore);
        }
        const uint32_t value = (check & ~mask) | (c->saved[i] & mask);
        if (value != check && io->write(io->ctx, macro, off, value))
            return clock_fail(c, CapClkRestoreWrite, i, value, UINT32_MAX, CapRegRestore);
        if (io->read(io->ctx, macro, off, &check))
            return clock_fail(c, CapClkRestoreVerify, i, c->saved[i], UINT32_MAX, CapRegRestore);
        if (check != c->saved[i])
            return clock_fail(c, CapClkRestoreVerify, i, c->saved[i], check, CapRegRestore);
        c->attempted &= ~bit;
    }
    for (unsigned i = c->first; i < c->saved_count; ++i) {
        uint32_t check;
        if (io->read(io->ctx, cap_clock_regs[i].macro, cap_clock_regs[i].offset, &check))
            return clock_fail(c, CapClkRestoreVerify, i, c->saved[i], UINT32_MAX, CapRegRestore);
        if (check != c->saved[i])
            return clock_fail(c, CapClkRestoreVerify, i, c->saved[i], check, CapRegRestore);
    }
    c->restored = c->saved_count != 0u;
    return 0;
}
