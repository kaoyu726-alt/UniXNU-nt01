/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* One-shot ADSP transport diagnostic. Owned exclusively by the audio worker. */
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
    CapStopStream, CapStopMic, CapCloseStream, CapCloseMic, CapUnmap, CapFinish
};

enum {
    CapOk = 0, CapUnavailable = -1, CapInterrupted = -2, CapSendFailed = -3,
    CapTimeout = -4, CapRejected = -5, CapBadMap = -6, CapBadRead = -7,
    CapLinkLost = -8, CapFault = -9, CapDmaError = -10, CapCadence = -11
};

typedef struct {
    void *ctx;
    int (*send)(void *ctx, const uint8_t *data, uint32_t bytes, uint64_t epoch, uint32_t timeout_ms);
    /* Sync for device before submit, sync for CPU only after a matched READ_DONE.
     * Return nonzero only on a local DMA error. No PCM is retained or published. */
    int (*sync)(void *ctx, uint32_t slot, uint32_t bytes, int for_cpu);
} Nt01CapIo;

typedef struct {
    uint32_t run, active, intf, stage, failed_stage, dsp_status, cleanup_stage, cleanup_status;
    uint32_t handle, sent, done, flight, high_water, last_bytes, ignored, fsr, blocked;
    uint32_t elapsed_ms, span_ms, max_gap_ms, ack_mask, held, cancelled;
    int rc;
} Nt01CapReport;

typedef struct {
    Nt01CapReport report;
    Nt01CapIo io;
    Nt01ArCaptureRead slots[NT01_CAP_SLOTS];
    uint64_t epoch, start_ms, deadline_ms, first_ms, last_ms;
    uint32_t serial, pending, opcode, speaker_handle;
} Nt01Capture;

void nt01_cap_begin(Nt01Capture *c, const Nt01CapIo *io, uint64_t now, uint64_t epoch,
                    uint32_t intf, uint32_t speaker_handle, int ready);
void nt01_cap_tick(Nt01Capture *c, uint64_t now, uint64_t epoch, uint32_t fsr, int yield_output);
/* Returns one for the private destination port, even for stale or malformed packets. */
int nt01_cap_receive(Nt01Capture *c, const uint8_t *packet, uint32_t bytes,
                     uint64_t now, uint64_t epoch);

#ifdef __cplusplus
}
#endif
#endif
