/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "Nt01GeniI2c.h"

static uint32_t rd(Nt01GeniI2c *g, uint32_t reg) { return g->io.read(g->io.ctx, reg); }
static void wr(Nt01GeniI2c *g, uint32_t reg, uint32_t val) { g->io.write(g->io.ctx, reg, val); }

int nt01_geni_i2c_prepare(Nt01GeniI2c *g, const Nt01GeniIo *io, uint8_t address, uint32_t *config)
{
    for (unsigned i = 0; i < sizeof(*g); ++i) ((uint8_t *)g)[i] = 0;
    g->io = *io;
    g->address = address;
    const uint32_t proto = (rd(g, NT01_GENI_FW_REVISION) >> 8) & 0xffu;
    const uint32_t clock = rd(g, NT01_GENI_CLK_CFG);
    if (config) *config = (proto << 24) | (clock & 0xffffffu);
    if (proto != NT01_GENI_PROTO_I2C || (rd(g, NT01_GENI_IF_DISABLE) & 1u) ||
        !(clock & 1u) || !rd(g, NT01_GENI_SCL_COUNTERS)) {
        return -1;
    }
    wr(g, NT01_GENI_DMA_MODE, 0);
    wr(g, NT01_GENI_TX_PACK0, 0x7f8feu);
    wr(g, NT01_GENI_TX_PACK1, 0xffefeu);
    wr(g, NT01_GENI_RX_PACK0, 0x7f8feu);
    wr(g, NT01_GENI_RX_PACK1, 0xffefeu);
    wr(g, NT01_GENI_BYTE_GRAN, 0);
    wr(g, NT01_GENI_TX_WATERMARK, 0);
    wr(g, NT01_GENI_M_IRQ_CLEAR, 0xffffffffu);
    wr(g, NT01_GENI_M_IRQ_EN, NT01_GENI_M_IRQ_WANTED);
    wr(g, NT01_GENI_SE_IRQ_EN, rd(g, NT01_GENI_SE_IRQ_EN) | NT01_GENI_SE_M_IRQ_EN);
    return 0;
}

static void start_tx(Nt01GeniI2c *g, const uint8_t *bytes, uint32_t len, int hold)
{
    wr(g, NT01_GENI_M_IRQ_CLEAR, 0xffffffffu);
    g->tx[0] = 0;
    g->tx[1] = 0;
    for (uint32_t i = 0; i < len; ++i) {
        g->tx[i / 4u] |= (uint32_t)bytes[i] << (8u * (i % 4u));
    }
    g->tx_words = (uint8_t)((len + 3u) / 4u);
    wr(g, NT01_GENI_TX_LEN, len);
    wr(g, NT01_GENI_M_CMD0,
       (NT01_GENI_OP_WRITE << 27) | ((uint32_t)g->address << 9) |
       (hold ? NT01_GENI_STOP_STRETCH : 0u));
    wr(g, NT01_GENI_TX_WATERMARK, 1u);
    g->phase = Nt01GeniTxWait;
}

int nt01_geni_i2c_start_write(Nt01GeniI2c *g, uint8_t reg, uint8_t value)
{
    if (g->phase != Nt01GeniIdle) return -1;
    g->reading = 0;
    g->error = Nt01GeniOk;
    const uint8_t bytes[2] = {reg, value};
    start_tx(g, bytes, 2u, 0);
    return 0;
}

int nt01_geni_i2c_start_write16(Nt01GeniI2c *g, uint8_t reg, uint16_t value)
{
    if (g->phase != Nt01GeniIdle) return -1;
    g->reading = 0;
    g->error = Nt01GeniOk;
    const uint8_t bytes[3] = {reg, (uint8_t)(value >> 8u), (uint8_t)(value & 0xffu)};
    start_tx(g, bytes, 3u, 0);
    return 0;
}

void nt01_geni_i2c_reset_state(Nt01GeniI2c *g)
{
    wr(g, NT01_GENI_TX_WATERMARK, 0);
    wr(g, NT01_GENI_M_CMD_CTRL, NT01_GENI_CMD_CTRL_ABORT);
    wr(g, NT01_GENI_M_IRQ_CLEAR, 0xffffffffu);
    g->phase = Nt01GeniIdle;
    g->reading = 0;
    g->tx_words = 0;
}

int nt01_geni_i2c_start_read(Nt01GeniI2c *g, uint8_t reg)
{
    return nt01_geni_i2c_start_read_n(g, reg, 1u);
}

int nt01_geni_i2c_start_read_n(Nt01GeniI2c *g, uint8_t reg, uint8_t count)
{
    if (g->phase != Nt01GeniIdle || count == 0u || count > 4u) return -1;
    g->reading = 1u;
    g->rx_length = count;
    g->error = Nt01GeniOk;
    start_tx(g, &reg, 1u, 1);
    return 0;
}

static int finish(Nt01GeniI2c *g, uint8_t err, uint32_t status)
{
    g->phase = Nt01GeniIdle;
    wr(g, NT01_GENI_TX_WATERMARK, 0);
    if (err == Nt01GeniOk) {
        ++g->done;
        return Nt01GeniDone;
    }
    g->error = err;
    g->error_status = status;
    ++g->failed;
    return Nt01GeniFailed;
}

int nt01_geni_i2c_event(Nt01GeniI2c *g, uint32_t status)
{
    if (!status) return Nt01GeniPending;
    if (g->phase == Nt01GeniIdle) return Nt01GeniPending;
    if (g->phase == Nt01GeniCancelling) {
        return (status & NT01_GENI_M_CMD_CANCEL) ? finish(g, Nt01GeniErrTimeout, g->error_status) : Nt01GeniPending;
    }
    if (g->phase == Nt01GeniAborting) {
        return (status & NT01_GENI_M_CMD_ABORT) ? finish(g, Nt01GeniErrTimeout, g->error_status) : Nt01GeniPending;
    }
    if (status & NT01_GENI_M_ERRORS) {
        return finish(g, Nt01GeniErrBus, status);
    }
    if (g->phase == Nt01GeniTxWait) {
        if (status & NT01_GENI_M_TX_WATERMARK) {
            for (unsigned i = 0; i < g->tx_words; ++i) wr(g, NT01_GENI_TX_FIFO, g->tx[i]);
            wr(g, NT01_GENI_TX_WATERMARK, 0);
            g->phase = Nt01GeniWriteDone;
        }
        if (!(status & NT01_GENI_M_CMD_DONE)) return Nt01GeniPending;
        if (g->phase == Nt01GeniTxWait) return finish(g, Nt01GeniErrState, status);
    }
    if (!(status & NT01_GENI_M_CMD_DONE)) return Nt01GeniPending;
    if (g->phase == Nt01GeniWriteDone) {
        if (!g->reading) return finish(g, Nt01GeniOk, 0);
        wr(g, NT01_GENI_RX_LEN, g->rx_length);
        wr(g, NT01_GENI_M_CMD0, (NT01_GENI_OP_READ << 27) | ((uint32_t)g->address << 9));
        g->phase = Nt01GeniReadDone;
        return Nt01GeniPending;
    }
    if (!(rd(g, NT01_GENI_RX_FIFO_STATUS) & 0x01ffffffu)) {
        return finish(g, Nt01GeniErrNoData, status);
    }
    g->rx = rd(g, NT01_GENI_RX_FIFO);
    g->data = (uint8_t)g->rx;
    return finish(g, Nt01GeniOk, 0);
}

int nt01_geni_i2c_timeout(Nt01GeniI2c *g)
{
    if (g->phase == Nt01GeniIdle) return Nt01GeniPending;
    if (g->phase == Nt01GeniCancelling) {
        wr(g, NT01_GENI_M_CMD_CTRL, NT01_GENI_CMD_CTRL_ABORT);
        g->phase = Nt01GeniAborting;
        return Nt01GeniPending;
    }
    if (g->phase == Nt01GeniAborting) {
        return finish(g, Nt01GeniErrTimeout, g->error_status);
    }
    ++g->timeouts;
    g->error_status = rd(g, NT01_GENI_M_IRQ_STATUS);
    wr(g, NT01_GENI_TX_WATERMARK, 0);
    wr(g, NT01_GENI_M_CMD_CTRL, NT01_GENI_CMD_CTRL_CANCEL);
    g->phase = Nt01GeniCancelling;
    return Nt01GeniPending;
}
