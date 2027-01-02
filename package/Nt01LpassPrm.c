/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "Nt01LpassPrm.h"
#include "Nt01AudioReach.h"

enum {
    ApmHeader = 16u,
    ParamHeader = 16u,
    DataAt = NT01_GPR_HEADER_BYTES + ApmHeader + ParamHeader,
};

static int valid_port(uint32_t port)
{
    return port > NT01_PRM_IID && port != NT01_AR_PORT;
}

static int valid_request(const Nt01PrmRequest *req)
{
    return req && valid_port(req->port) && req->token &&
           (unsigned)req->vote < Nt01PrmVoteCount && req->enable <= 1u;
}

static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8u) | ((uint32_t)p[2] << 16u) |
           ((uint32_t)p[3] << 24u);
}

static void put32(uint8_t *p, uint32_t value)
{
    for (unsigned i = 0; i < 4u; ++i) p[i] = (uint8_t)(value >> (8u * i));
}

static uint32_t param_id(const Nt01PrmRequest *req)
{
    return req->vote == Nt01PrmTxMclk ? NT01_PRM_PARAM_AUDIO_CLK : NT01_PRM_PARAM_HW_CORE;
}

static uint32_t request_op(const Nt01PrmRequest *req)
{
    return req->enable ? NT01_PRM_OP_REQUEST : NT01_PRM_OP_RELEASE;
}

uint32_t nt01_prm_build(uint8_t *out, uint32_t cap, const Nt01PrmRequest *req)
{
    if (!out || !valid_request(req)) return 0;
    /* One resource per in-band message, matching AudioReach hw_core_api.h /
     * audio_hw_clk_api.h and q6prm. param_size excludes the module header. */
    const int clock = req->vote == Nt01PrmTxMclk;
    const uint32_t data_bytes = clock ? (req->enable ? 20u : 8u) : 4u;
    const uint32_t size = DataAt + data_bytes;
    if (cap < size) return 0;
    for (uint32_t i = 0; i < size; ++i) out[i] = 0;
    put32(out, (size << 8u) | ((NT01_GPR_HEADER_BYTES / 4u) << 4u));
    put32(out + 4, NT01_GPR_DOMAIN_ADSP | (NT01_GPR_DOMAIN_APPS << 8u));
    put32(out + 8, req->port);
    put32(out + 12, NT01_PRM_IID);
    put32(out + 16, req->token);
    put32(out + 20, request_op(req));
    put32(out + 36, ParamHeader + data_bytes);
    put32(out + 40, NT01_PRM_IID);
    put32(out + 44, param_id(req));
    put32(out + 48, data_bytes);
    put32(out + DataAt, clock ? 1u : (req->vote == Nt01PrmLpassCore ? 1u : 2u));
    if (clock) {
        put32(out + DataAt + 4, NT01_PRM_TX_MCLK_ID);
        if (req->enable) {
            put32(out + DataAt + 8, NT01_PRM_TX_MCLK_HZ);
            put32(out + DataAt + 12, NT01_PRM_TX_MCLK_ATTR);
            /* clock_root = 0 (default). Release lists only clock IDs. */
        }
    }
    return size;
}

Nt01PrmReply nt01_prm_reply(const uint8_t *in, uint32_t size, const Nt01PrmRequest *req,
                           uint32_t *status)
{
    if (status) *status = 0;
    if (!in || !valid_request(req) || size < 32u || size > NT01_PRM_MAX_REPLY)
        return Nt01PrmIgnoreReply;
    if (get32(in) != ((size << 8u) | ((NT01_GPR_HEADER_BYTES / 4u) << 4u)) ||
        (get32(in + 4) & 0xffffu) != (NT01_GPR_DOMAIN_APPS | (NT01_GPR_DOMAIN_ADSP << 8u)) ||
        get32(in + 8) != NT01_PRM_IID || get32(in + 12) != req->port ||
        get32(in + 16) != req->token) return Nt01PrmIgnoreReply;

    const uint32_t op = get32(in + 20), tag = get32(in + 24), result = get32(in + 28);
    if (op == NT01_GPR_OP_BASIC_RESULT) {
        if (size != 32u || tag != request_op(req) || !result) return Nt01PrmIgnoreReply;
    } else {
        const uint32_t done = req->enable ? NT01_PRM_OP_REQUEST_DONE : NT01_PRM_OP_RELEASE_DONE;
        if (op != done || tag != param_id(req)) return Nt01PrmIgnoreReply;
        /* One clock may have one documented failure record after the PRM
         * header. No extra content (or a zero clock failure count) on success. */
        if (size != 32u && (req->vote != Nt01PrmTxMclk ||
            (result ? (size != 44u || get32(in + 32) != 1u ||
                       get32(in + 36) != NT01_PRM_TX_MCLK_ID || !get32(in + 40))
                    : (size != 36u || get32(in + 32))))) return Nt01PrmIgnoreReply;
    }

    if (status) *status = result;
    return result ? Nt01PrmRejected : Nt01PrmApplied;
}

static Nt01PrmResult apply_reply(Nt01PrmLease *lease, const uint8_t *reply, uint32_t size,
                                 const Nt01PrmRequest *req)
{
    uint32_t status;
    const Nt01PrmReply r = nt01_prm_reply(reply, size, req, &status);
    if (r == Nt01PrmIgnoreReply) return Nt01PrmPending;
    lease->firmware_status = status;
    if (r == Nt01PrmRejected) return Nt01PrmDspRejected;
    if (req->enable) ++lease->held;
    else --lease->held;
    return Nt01PrmOk;
}

static Nt01PrmResult transact(Nt01PrmLease *lease, Nt01PrmVote vote, uint8_t enable)
{
    if (lease->last_token == UINT32_MAX) return Nt01PrmTokenExhausted;
    const Nt01PrmRequest req = { lease->io.port, ++lease->last_token, vote, enable };
    uint8_t out[NT01_PRM_MAX_REQUEST], reply[NT01_PRM_MAX_REPLY];
    const uint32_t size = nt01_prm_build(out, sizeof(out), &req);
    if (!size) return Nt01PrmInvalid;
    uint32_t received = 0;
    lease->firmware_status = 0;
    const Nt01PrmXferResult rc = lease->io.exchange(lease->io.ctx, &req, out, size,
                                                   reply, sizeof(reply), &received);
    if (rc == Nt01PrmXferNotSent) return Nt01PrmNotSent;
    if (rc == Nt01PrmXferReply && received <= sizeof(reply)) {
        const Nt01PrmResult result = apply_reply(lease, reply, received, &req);
        if (result != Nt01PrmPending) return result;
    }
    lease->pending = req;
    return Nt01PrmPending;
}

Nt01PrmResult nt01_prm_release(Nt01PrmLease *lease)
{
    if (!lease || lease->held > Nt01PrmVoteCount || (lease->held && !lease->io.exchange))
        return Nt01PrmInvalid;
    if (lease->pending.token) return Nt01PrmPending;
    while (lease->held) {
        lease->cleanup_error = transact(lease, (Nt01PrmVote)(lease->held - 1u), 0u);
        if (lease->cleanup_error != Nt01PrmOk) return lease->cleanup_error;
    }
    lease->io = (Nt01PrmIo){ 0 };
    lease->cleanup_error = Nt01PrmOk;
    return Nt01PrmOk;
}

Nt01PrmResult nt01_prm_acquire(Nt01PrmLease *lease, const Nt01PrmIo *io)
{
    if (!lease || !io || !io->exchange || !valid_port(io->port)) return Nt01PrmInvalid;
    if (lease->held || lease->pending.token) return Nt01PrmBusy;
    if (UINT32_MAX - lease->last_token < 2u * Nt01PrmVoteCount) return Nt01PrmTokenExhausted;
    lease->io = *io;
    lease->firmware_status = 0;
    lease->cleanup_error = Nt01PrmOk;
    while (lease->held < Nt01PrmVoteCount) {
        const Nt01PrmResult r = transact(lease, (Nt01PrmVote)lease->held, 1u);
        lease->start_error = r;
        if (r == Nt01PrmOk) continue;
        if (r == Nt01PrmPending) return r;
        /* release may update firmware_status; keep the acquire status on a
         * clean unwind. On a cleanup failure, expose the cleanup's status. */
        const uint32_t status = lease->firmware_status;
        if (nt01_prm_release(lease) != Nt01PrmOk) return Nt01PrmCleanupFailed;
        lease->firmware_status = status;
        return r;
    }
    return Nt01PrmOk;
}

Nt01PrmResult nt01_prm_step(Nt01PrmLease *lease, const Nt01PrmIo *io, int enable)
{
    if (!lease || !io || !io->exchange || !valid_port(io->port) || lease->held > Nt01PrmVoteCount)
        return Nt01PrmInvalid;
    if (lease->pending.token) return Nt01PrmPending;
    if (lease->held && (lease->io.port != io->port || lease->io.ctx != io->ctx ||
                        lease->io.exchange != io->exchange)) return Nt01PrmBusy;
    if (enable) {
        if (lease->held == Nt01PrmVoteCount) return Nt01PrmOk;
        if (!lease->held && UINT32_MAX - lease->last_token < 2u * Nt01PrmVoteCount)
            return Nt01PrmTokenExhausted;
        lease->io = *io;
        return lease->start_error = transact(lease, (Nt01PrmVote)lease->held, 1u);
    }
    if (!lease->held) {
        lease->io = (Nt01PrmIo){ 0 };
        return Nt01PrmOk;
    }
    return lease->cleanup_error = transact(lease, (Nt01PrmVote)(lease->held - 1u), 0u);
}

Nt01PrmResult nt01_prm_late_reply(Nt01PrmLease *lease, const uint8_t *reply, uint32_t size)
{
    if (!lease || !lease->pending.token) return Nt01PrmInvalid;
    const Nt01PrmRequest *req = &lease->pending;
    if (lease->held > Nt01PrmVoteCount || !valid_request(req) ||
        (req->enable ? (unsigned)req->vote != lease->held
                     : ((unsigned)req->vote + 1u != lease->held))) return Nt01PrmInvalid;
    const Nt01PrmResult r = apply_reply(lease, reply, size, req);
    if (r == Nt01PrmPending) return r;
    if (!req->enable) lease->cleanup_error = r;
    lease->pending = (Nt01PrmRequest){ 0 };
    return r;
}
