/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* LPASS clock vote transaction for WCD939x qualification, with injected GPR I/O. */
#ifndef NT01_LPASS_PRM_H
#define NT01_LPASS_PRM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NT01_PRM_IID                 2u
#define NT01_PRM_OP_REQUEST          0x0100100fu
#define NT01_PRM_OP_RELEASE          0x01001010u
#define NT01_PRM_OP_REQUEST_DONE     0x02001002u
#define NT01_PRM_OP_RELEASE_DONE     0x02001003u
#define NT01_PRM_PARAM_HW_CORE       0x08001032u
#define NT01_PRM_PARAM_AUDIO_CLK     0x0800102cu
#define NT01_PRM_TX_MCLK_ID          0x30cu
#define NT01_PRM_TX_MCLK_HZ          19200000u  /* SM8650 reference; NT01 live rate not qualified. */
#define NT01_PRM_TX_MCLK_ATTR        1u         /* uncoupled */
#define NT01_PRM_MAX_REQUEST         76u
#define NT01_PRM_MAX_REPLY           44u

typedef enum {
    Nt01PrmLpassCore = 0,
    Nt01PrmDcodec,
    Nt01PrmTxMclk,
    Nt01PrmVoteCount,
} Nt01PrmVote;

typedef struct {
    uint32_t port;  /* Exclusive APPS GPR route, different from the speaker client. */
    uint32_t token;
    Nt01PrmVote vote;
    uint8_t enable;
} Nt01PrmRequest;

typedef enum {
    Nt01PrmIgnoreReply = 0,  /* Includes a successful basic ACK, not a PRM completion. */
    Nt01PrmApplied,
    Nt01PrmRejected,
} Nt01PrmReply;

typedef enum {
    Nt01PrmXferUnknown = 0,  /* May have reached the DSP; do not blindly resend or unvote. */
    Nt01PrmXferNotSent,      /* Definitively not enqueued/transmitted. */
    Nt01PrmXferReply,        /* Adapter copies a terminal reply; the lease checks it again. */
} Nt01PrmXferResult;

typedef enum {
    Nt01PrmOk = 0,
    Nt01PrmInvalid = -1,
    Nt01PrmBusy = -2,
    Nt01PrmNotSent = -3,
    Nt01PrmDspRejected = -4,
    Nt01PrmPending = -5,
    Nt01PrmTokenExhausted = -6,
    Nt01PrmCleanupFailed = -7,
} Nt01PrmResult;

typedef struct {
    void *ctx;
    uint32_t port;
    /* Consume only this client's traffic. Wait within a bounded deadline for a
     * terminal reply matching req. A basic ACK is not terminal on success. */
    Nt01PrmXferResult (*exchange)(void *ctx, const Nt01PrmRequest *req, const uint8_t *out,
                                uint32_t size, uint8_t *reply, uint32_t cap, uint32_t *reply_size);
} Nt01PrmIo;

/* Calls and late completions are serialized by the owner of this GPR route.
 * Zero-init once; reuse the same lease across calls so tokens are not reused.
 * In the backend, all host clients sharing a PRM vote must use a single
 * owner/refcount. An ACK says the vote transaction succeeded, not that a
 * physical clock/rate or complete board restoration was measured. */
typedef struct {
    Nt01PrmIo io;
    Nt01PrmRequest pending;
    uint32_t last_token;
    uint32_t firmware_status;
    Nt01PrmResult start_error;
    Nt01PrmResult cleanup_error;
    uint8_t held;  /* Number of positively acknowledged votes in the prefix. */
} Nt01PrmLease;

uint32_t nt01_prm_build(uint8_t *out, uint32_t cap, const Nt01PrmRequest *req);
Nt01PrmReply nt01_prm_reply(const uint8_t *in, uint32_t size, const Nt01PrmRequest *req,
                           uint32_t *status);

/* Core, dcodec, TX MCLK; release in reverse order. A definitively rejected
 * acquire unwinds just the confirmed prefix. An uncertain acquire/release keeps
 * dependencies intact until a late terminal reply resolves it. */
Nt01PrmResult nt01_prm_acquire(Nt01PrmLease *lease, const Nt01PrmIo *io);
Nt01PrmResult nt01_prm_release(Nt01PrmLease *lease);
/* Dispatch at most one vote using the caller's nonblocking exchange adapter.
 * After a matched completion, the owner may advance the prefix or unwind it.
 * No implicit retries or rollback; no traffic if already at the requested end. */
Nt01PrmResult nt01_prm_step(Nt01PrmLease *lease, const Nt01PrmIo *io, int enable);
/* Resolve only the pending token; sends no traffic. For a timed-out synchronous
 * lease, follow a late acquire with release rather than another acquire. */
Nt01PrmResult nt01_prm_late_reply(Nt01PrmLease *lease, const uint8_t *reply, uint32_t size);

#ifdef __cplusplus
}
#endif

#endif
