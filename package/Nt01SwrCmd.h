/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Single outstanding, polled v2 SoundWire command on a caller-owned link. */
#ifndef NT01_SWR_CMD_H
#define NT01_SWR_CMD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    NT01_SWR_CMD_INTR = 0x5000u,
    NT01_SWR_CMD_WRITE = 0x5020u,
    NT01_SWR_CMD_READ = 0x5024u,
    NT01_SWR_CMD_DATA = 0x5040u,
    NT01_SWR_CMD_STATUS = 0x5050u,
};

typedef struct {
    void *ctx;
    int (*read32)(void *ctx, uint32_t offset, uint32_t *value);
    int (*write32)(void *ctx, uint32_t offset, uint32_t value);
    void (*delay_us)(void *ctx, uint32_t us);
} Nt01SwrCmdIo;

typedef struct {
    uint32_t command, status, intr, reply;
} Nt01SwrCmdTrace;

typedef enum {
    Nt01SwrCmdOk = 0,
    Nt01SwrCmdInvalid = -50,
    Nt01SwrCmdIoFailed = -51,
    Nt01SwrCmdBusyTimeout = -52,
    Nt01SwrCmdReadTimeout = -53,
    Nt01SwrCmdUnexpectedData = -54,
    Nt01SwrCmdFault = -55,
    Nt01SwrCmdIdMismatch = -56,
} Nt01SwrCmdResult;

/* No broadcast, paging, flushing or retries. A drained write is not a codec ACK. */
Nt01SwrCmdResult nt01_swr_cmd_byte(const Nt01SwrCmdIo *io, Nt01SwrCmdTrace *trace,
    uint8_t dev, uint8_t id, uint16_t reg, int is_write, uint8_t *data);
/* The caller must exclusively own the link and verify both bank status bits. */
Nt01SwrCmdResult nt01_swr_cmd_bank(const Nt01SwrCmdIo *io, Nt01SwrCmdTrace *trace,
    unsigned bank, uint8_t frame);

#ifdef __cplusplus
}
#endif

#endif
