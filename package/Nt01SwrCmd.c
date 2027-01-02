/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "Nt01SwrCmd.h"
#include "Nt01MicProbe.h"

enum {
    /* Clash, FIFO errors, collision, read-valid mismatch, enumeration errors, ignored command. */
    CmdErrors = 0x00081bf8u,
    PollLimit = 11u,
};

static Nt01SwrCmdResult wait_fifo(const Nt01SwrCmdIo *io, Nt01SwrCmdTrace *t, int expect_data)
{
    for (unsigned i = 0; i < PollLimit; ++i) {
        if (i) io->delay_us(io->ctx, 500u);
        if (io->read32(io->ctx, NT01_SWR_CMD_STATUS, &t->status) ||
            io->read32(io->ctx, NT01_SWR_CMD_INTR, &t->intr)) return Nt01SwrCmdIoFailed;
        if (t->intr & CmdErrors) return Nt01SwrCmdFault;
        const unsigned rx = (t->status >> 16u) & 31u;
        const unsigned tx = (t->status >> 8u) & 31u;
        if (rx > (unsigned)expect_data) return Nt01SwrCmdUnexpectedData;
        if (!tx && rx == (unsigned)expect_data) return Nt01SwrCmdOk;
    }
    return expect_data ? Nt01SwrCmdReadTimeout : Nt01SwrCmdBusyTimeout;
}

Nt01SwrCmdResult nt01_swr_cmd_byte(const Nt01SwrCmdIo *io, Nt01SwrCmdTrace *t,
    uint8_t dev, uint8_t id, uint16_t reg, int is_write, uint8_t *data)
{
    if (!io || !io->read32 || !io->write32 || !io->delay_us || !t || !data ||
        !dev || dev > NT01_MIC_SWR_LAST_DEV_NUM || id >= 15u ||
        (is_write != 0 && is_write != 1)) return Nt01SwrCmdInvalid;

    const uint32_t payload = is_write ? *data : 1u;
    *t = (Nt01SwrCmdTrace){ .command = (payload << 24u) | ((uint32_t)dev << 20u) |
                                       ((uint32_t)id << 16u) | reg };
    Nt01SwrCmdResult rc = wait_fifo(io, t, 0);
    if (rc != Nt01SwrCmdOk) return rc;
    /* Same pre/post read spacing as the Qualcomm v2 master driver. */
    if (!is_write) io->delay_us(io->ctx, 100u);
    if (io->write32(io->ctx, is_write ? NT01_SWR_CMD_WRITE : NT01_SWR_CMD_READ,
                    t->command)) return Nt01SwrCmdIoFailed;
    io->delay_us(io->ctx, 250u);
    rc = wait_fifo(io, t, !is_write);
    if (rc != Nt01SwrCmdOk || is_write) return rc;

    if (io->read32(io->ctx, NT01_SWR_CMD_DATA, &t->reply)) return Nt01SwrCmdIoFailed;
    if (((t->reply >> 8u) & 15u) != id) return Nt01SwrCmdIdMismatch;
    rc = wait_fifo(io, t, 0);
    if (rc == Nt01SwrCmdOk) *data = (uint8_t)t->reply;
    return rc;
}

Nt01SwrCmdResult nt01_swr_cmd_bank(const Nt01SwrCmdIo *io, Nt01SwrCmdTrace *t,
    unsigned bank, uint8_t frame)
{
    if (!io || !io->read32 || !io->write32 || !io->delay_us || !t || bank > 1u)
        return Nt01SwrCmdInvalid;
    /* vendor-swr.c: enable_bank_switch uses both broadcast device and special command ID. */
    *t = (Nt01SwrCmdTrace){ .command = ((uint32_t)frame << 24) | 0x00ff0060u | (bank << 4) };
    Nt01SwrCmdResult rc = wait_fifo(io, t, 0);
    if (rc != Nt01SwrCmdOk) return rc;
    if (io->write32(io->ctx, NT01_SWR_CMD_WRITE, t->command)) return Nt01SwrCmdIoFailed;
    io->delay_us(io->ctx, 250u);
    return wait_fifo(io, t, 0);
}
