/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Minimal event-driven Qualcomm GENI I2C register engine for NT01. */
#ifndef NT01_GENI_I2C_H
#define NT01_GENI_I2C_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NT01_GENI_STATUS             0x040u
#define NT01_GENI_CLK_CFG            0x048u
#define NT01_GENI_IF_DISABLE         0x064u
#define NT01_GENI_FW_REVISION        0x068u
#define NT01_GENI_BYTE_GRAN          0x254u
#define NT01_GENI_DMA_MODE           0x258u
#define NT01_GENI_TX_PACK0           0x260u
#define NT01_GENI_TX_PACK1           0x264u
#define NT01_GENI_TX_LEN             0x26cu
#define NT01_GENI_RX_LEN             0x270u
#define NT01_GENI_SCL_COUNTERS       0x278u
#define NT01_GENI_RX_PACK0           0x284u
#define NT01_GENI_RX_PACK1           0x288u
#define NT01_GENI_M_CMD0             0x600u
#define NT01_GENI_M_CMD_CTRL         0x604u
#define NT01_GENI_M_IRQ_STATUS       0x610u
#define NT01_GENI_M_IRQ_EN           0x614u
#define NT01_GENI_M_IRQ_CLEAR        0x618u
#define NT01_GENI_TX_FIFO            0x700u
#define NT01_GENI_RX_FIFO            0x780u
#define NT01_GENI_TX_FIFO_STATUS     0x800u
#define NT01_GENI_RX_FIFO_STATUS     0x804u
#define NT01_GENI_TX_WATERMARK       0x80cu
#define NT01_GENI_SE_IRQ_EN          0xe1cu

#define NT01_GENI_M_CMD_ACTIVE       (1u << 0)
#define NT01_GENI_M_CMD_DONE         (1u << 0)
#define NT01_GENI_M_CMD_OVERRUN      (1u << 1)
#define NT01_GENI_M_ILLEGAL_CMD      (1u << 2)
#define NT01_GENI_M_CMD_FAILURE      (1u << 3)
#define NT01_GENI_M_CMD_CANCEL       (1u << 4)
#define NT01_GENI_M_CMD_ABORT        (1u << 5)
#define NT01_GENI_M_GP_IRQ           (0x3fu << 9)
#define NT01_GENI_M_TX_WATERMARK     (1u << 30)
#define NT01_GENI_M_ERRORS           (NT01_GENI_M_CMD_OVERRUN | NT01_GENI_M_ILLEGAL_CMD | \
                                      NT01_GENI_M_CMD_FAILURE | NT01_GENI_M_GP_IRQ)
#define NT01_GENI_M_IRQ_WANTED       (NT01_GENI_M_CMD_DONE | NT01_GENI_M_ERRORS | \
                                      NT01_GENI_M_CMD_CANCEL | NT01_GENI_M_CMD_ABORT | \
                                      NT01_GENI_M_TX_WATERMARK)
#define NT01_GENI_SE_M_IRQ_EN        (1u << 2)
#define NT01_GENI_CMD_CTRL_ABORT     (1u << 1)
#define NT01_GENI_CMD_CTRL_CANCEL    (1u << 2)
#define NT01_GENI_PROTO_I2C          3u
#define NT01_GENI_OP_WRITE           1u
#define NT01_GENI_OP_READ            2u
#define NT01_GENI_STOP_STRETCH       (1u << 2)

typedef struct {
    uint32_t (*read)(void *ctx, uint32_t reg);
    void (*write)(void *ctx, uint32_t reg, uint32_t value);
    void *ctx;
} Nt01GeniIo;

enum {
    Nt01GeniIdle = 0,
    Nt01GeniTxWait = 1,
    Nt01GeniWriteDone = 2,
    Nt01GeniReadDone = 3,
    Nt01GeniCancelling = 4,
    Nt01GeniAborting = 5,
};

enum {
    Nt01GeniPending = 0,
    Nt01GeniDone = 1,
    Nt01GeniFailed = 2,
};

enum {
    Nt01GeniOk = 0,
    Nt01GeniErrBus = 2,
    Nt01GeniErrTimeout = 3,
    Nt01GeniErrNoData = 4,
    Nt01GeniErrState = 5,
};

typedef struct {
    Nt01GeniIo io;
    uint8_t address;
    uint8_t phase;
    uint8_t reading;
    uint8_t tx_words;
    uint8_t rx_length;
    uint8_t error;
    uint8_t data;
    uint8_t pad;
    uint32_t tx[2];
    uint32_t rx;
    uint32_t error_status;
    uint32_t done;
    uint32_t failed;
    uint32_t timeouts;
} Nt01GeniI2c;

int nt01_geni_i2c_prepare(Nt01GeniI2c *g, const Nt01GeniIo *io, uint8_t address, uint32_t *config);
int nt01_geni_i2c_start_write(Nt01GeniI2c *g, uint8_t reg, uint8_t value);
/* 16-bit big-endian register value write: 3-byte I2C frame {reg, hi, lo} (AW882xx). */
int nt01_geni_i2c_start_write16(Nt01GeniI2c *g, uint8_t reg, uint16_t value);
/* Force engine software state back to idle after an unacknowledged cancel/abort. */
void nt01_geni_i2c_reset_state(Nt01GeniI2c *g);
int nt01_geni_i2c_start_read(Nt01GeniI2c *g, uint8_t reg);
int nt01_geni_i2c_start_read_n(Nt01GeniI2c *g, uint8_t reg, uint8_t count);
int nt01_geni_i2c_event(Nt01GeniI2c *g, uint32_t status);
int nt01_geni_i2c_timeout(Nt01GeniI2c *g);
static inline int nt01_geni_i2c_busy(const Nt01GeniI2c *g) { return g->phase != Nt01GeniIdle; }

#ifdef __cplusplus
}
#endif

#endif  /* NT01_GENI_I2C_H */
