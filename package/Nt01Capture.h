/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* One-shot ADSP transport and AMIC1 diagnostics. Audio worker ownership. */
#ifndef NT01_CAPTURE_H
#define NT01_CAPTURE_H

#include "Nt01AudioReach.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NT01_CAP_BASE UINT64_C(0x190020000)
#define NT01_CAP_STRIDE 16384u
#define NT01_CAP_SLOTS 8u
#define NT01_CAP_BYTES (NT01_CAP_STRIDE * NT01_CAP_SLOTS)
#define NT01_CAP_WINDOW 4u
#define NT01_CAP_PERIODS 100u

enum {
    CapIdle, CapOpenMic, CapConfigMic, CapOpenStream, CapConfigStream, CapConfigShmem,
    CapMap, CapPrepareMic, CapPrepareStream, CapStartMic, CapStartStream, CapRead,
    CapStopStream, CapStopMic, CapCloseStream, CapCloseMic, CapUnmap, CapFinish,
    CapClockOn, CapClockOff
};

enum {
    CapOk = 0, CapUnavailable = -1, CapInterrupted = -2, CapSendFailed = -3,
    CapTimeout = -4, CapRejected = -5, CapBadMap = -6, CapBadRead = -7,
    CapLinkLost = -8, CapFault = -9, CapDmaError = -10, CapCadence = -11, CapClockError = -12
};

enum {
    CapClkNone, CapClkSnapshotRead, CapClkBusy, CapClkPreWrite, CapClkWrite,
    CapClkPostWrite, CapClkRestoreRead, CapClkRestoreWrite, CapClkRestoreVerify,
    CapClkTxPreRead, CapClkTxPostRead
};

typedef struct {
    /* First register failure in this run, preserved across rollback.
     * idx is zero-based (TX sample index for phases 9/10); macro 0 = VA, 1 = TX.
     * Unavailable words are UINT32_MAX. */
    uint32_t phase, idx, macro, off, saved, exp, got;
} Nt01CapClockFailure;

enum { Nt01CapTxWords = 7 };
typedef struct {
    uint32_t valid, words[Nt01CapTxWords];
} Nt01CapTxSample;

typedef struct {
    uint32_t restored, held, pending;
    int rc;
    Nt01CapClockFailure failure;
    Nt01CapTxSample tx_pre, tx_post;
} Nt01CapClockReport;

typedef struct {
    void *ctx;
    int (*send)(void *ctx, const uint8_t *data, uint32_t bytes, uint64_t epoch, uint32_t timeout_ms);
    /* Sync for device before submit, sync for CPU only after a matched READ_DONE.
     * Return nonzero only on a local DMA error. No PCM is retained or published. */
    int (*sync)(void *ctx, uint32_t slot, uint32_t bytes, int for_cpu);
    /* One nonblocking clock lifecycle step: 0 complete, >0 pending, <0 failed.
     * Disable is called even if enable failed or never ran. */
    int (*clock)(void *ctx, uint64_t epoch, int enable, Nt01CapClockReport *report);
} Nt01CapIo;

typedef struct {
    uint32_t run, active, intf, stage, failed_stage, dsp_status, cleanup_stage, cleanup_status;
    uint32_t handle, sent, done, flight, high_water, last_bytes, ignored, fsr, blocked;
    uint32_t elapsed_ms, span_ms, max_gap_ms, ack_mask, held, cancelled;
    uint32_t ign_stage, ign_len, ign_src, ign_op, ign_w0; /* first ignored; w0 = payload word 0 */
    uint32_t clocked, tx_probe, analog;
    Nt01CapClockReport clk;
    int rc;
} Nt01CapReport;

typedef struct {
    uint32_t samples, nonzero, peak;
    int32_t min, max, first4[4];
    int64_t sum, abs_sum;
} Nt01CapPcm;

void nt01_cap_pcm_period(Nt01CapPcm *stats, const uint8_t *pcm, int first);

typedef struct {
    Nt01CapReport report;
    Nt01CapIo io;
    Nt01ArCaptureRead slots[NT01_CAP_SLOTS];
    uint64_t epoch, start_ms, deadline_ms, first_ms, last_ms;
    uint32_t serial, pending, opcode, speaker_handle;
} Nt01Capture;

void nt01_cap_begin(Nt01Capture *c, const Nt01CapIo *io, uint64_t now, uint64_t epoch,
                    uint32_t mode, uint32_t speaker_handle, int ready);
void nt01_cap_tick(Nt01Capture *c, uint64_t now, uint64_t epoch, uint32_t fsr, int yield_output);
/* Returns one for the private destination port, even for stale or malformed packets. */
int nt01_cap_receive(Nt01Capture *c, const uint8_t *packet, uint32_t bytes,
                     uint64_t now, uint64_t epoch);

enum { Nt01CapVa, Nt01CapTx, Nt01CapMacroCount, Nt01CapClockRegs = 10 };
enum { CapRegInvalid = -1, CapRegBusy = -2, CapRegIo = -3, CapRegRestore = -4 };
typedef struct {
    void *ctx;
    int (*read)(void *ctx, unsigned macro, uint32_t offset, uint32_t *value);
    int (*write)(void *ctx, unsigned macro, uint32_t offset, uint32_t value);
} Nt01CapClockIo;
typedef struct {
    Nt01CapClockIo io;
    uint32_t saved[Nt01CapClockRegs], attempted, first, saved_count, restored;
    Nt01CapClockFailure failure;
    Nt01CapTxSample tx_pre, tx_post;
} Nt01CapClock;

/* The owner must hold all three PRM votes and have exclusive clock access.
 * No reset/SWR/analog operations; leave the PGA digitally muted. Restore before
 * releasing votes, including after a partial start. */
int nt01_cap_clock_on(Nt01CapClock *c, const Nt01CapClockIo *io);
/* Cold SoundWire already owns VA fsgen; start TX muted, then unmute after settling. */
int nt01_cap_clock_mic_on(Nt01CapClock *c, const Nt01CapClockIo *io);
int nt01_cap_clock_mic_unmute(Nt01CapClock *c);
/* Sample TX with VA fsgen off/on; only the three VA words can be written. */
int nt01_cap_clock_probe(Nt01CapClock *c, const Nt01CapClockIo *io);
int nt01_cap_clock_off(Nt01CapClock *c);

#ifdef __cplusplus
}
#endif
#endif
