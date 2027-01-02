/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Reversible VA SoundWire cold link and opt-in AMIC1 route. No PMIC or DMA access. */
#ifndef NT01_SWR_COLD_H
#define NT01_SWR_COLD_H

#include "Nt01MicProbe.h"
#include "Nt01SwrCmd.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    Nt01SwrColdGpio107 = 0,
    Nt01SwrColdLpi,
    Nt01SwrColdVaMacro,
    Nt01SwrColdMaster,
    Nt01SwrColdWindowCount,
} Nt01SwrColdWindow;

enum {
    NT01_SWR_COLD_GPIO_CFG = 0x00u,
    NT01_SWR_COLD_GPIO_IO = 0x04u,
    NT01_SWR_COLD_GPIO_RESET_CFG = 0x03c0u, /* func=0, 16mA (7<<6), OE (1<<9), no-pull */
    NT01_SWR_COLD_GPIO_OUT_HIGH = 0x02u,

    NT01_SWR_COLD_LPI_CLK_OFF = 0x0000u,
    NT01_SWR_COLD_LPI_DATA0_OFF = 0x1000u,
    NT01_SWR_COLD_LPI_DATA1_OFF = 0x2000u,
    NT01_SWR_COLD_LPI_DATA2_OFF = 0xe000u,
    NT01_SWR_COLD_LPI_CLK_VAL = 0x0844u,   /* slew=1<<11 | 4mA (1<<6) | func1 (1<<2) | no-pull */
    NT01_SWR_COLD_LPI_DATA_VAL = 0x0846u,  /* slew=1<<11 | 4mA (1<<6) | func1 (1<<2) | bus-hold (2) */

    NT01_SWR_COLD_VA_MCLK_CTL = 0x00u,
    NT01_SWR_COLD_VA_FS_CNT_CTL = 0x04u,
    NT01_SWR_COLD_VA_SWR_CTL = 0x08u,
    NT01_SWR_COLD_VA_TOP_CFG0 = 0x80u,

    NT01_SWR_COLD_M_HW_VERSION = 0x0000u,
    NT01_SWR_COLD_M_COMP_CFG = 0x0004u,
    NT01_SWR_COLD_M_COMP_SW_RESET = 0x0008u,
    NT01_SWR_COLD_M_COMP_STATUS = 0x0014u,
    NT01_SWR_COLD_M_LINK_MANAGER_EE = 0x0018u,
    NT01_SWR_COLD_M_COMP_PARAMS = 0x0100u,
    NT01_SWR_COLD_M_CMD_FIFO_CFG = 0x0314u,
    NT01_SWR_COLD_M_ENUMERATOR_CFG = 0x0500u,
    NT01_SWR_COLD_M_MCP_FRAME_CTRL_BANK0 = 0x101cu,
    NT01_SWR_COLD_M_MCP_CFG = 0x1048u,
    NT01_SWR_COLD_M_MCP_STATUS = 0x104cu,
    NT01_SWR_COLD_M_MCP_SLV_STATUS = 0x1090u,
    NT01_SWR_COLD_M_V2_INTR_STATUS = 0x5000u,
    NT01_SWR_COLD_M_V2_INTR_CPU_EN = 0x5004u,
    NT01_SWR_COLD_M_V2_INTR_CLEAR = 0x5008u,
    NT01_SWR_COLD_M_V2_CLK_CTRL = 0x5060u,
    NT01_SWR_COLD_M_V2_LINK_STATUS = 0x5064u,
};

typedef enum {
    Nt01SwrColdOk = 0,
    Nt01SwrColdInvalid = -40,
    Nt01SwrColdRailsUnready = -41,
    Nt01SwrColdAlreadyActive = -42,
    Nt01SwrColdIoFailed = -43,
    Nt01SwrColdWrongVersion = -44,
    Nt01SwrColdLinkTimeout = -45,
    Nt01SwrColdTxUnconfirmed = -46,
    Nt01SwrColdRestoreFailed = -47,
    Nt01SwrColdCommandFailed = -48,
    Nt01SwrColdIdentityMismatch = -49,
} Nt01SwrColdResult;

typedef struct {
    Nt01SwrColdResult result;
    uint32_t stage;
    uint32_t hw_version;
    uint32_t comp_params;
    uint32_t comp_status;
    uint32_t link_status;
    uint32_t intr_status;
    uint32_t saved_gpio[2];
    uint32_t saved_lpi[4];
    uint32_t saved_va[4];
    Nt01MicSwrSnapshot tx;
    Nt01MicProbeResult tx_result;
    uint32_t io_offset;
    Nt01SwrColdWindow io_window;
    uint8_t io_write;
    uint8_t restored;
    uint8_t scp_count;
    uint64_t scp_adr; /* SCP_DEVID_0 in bits 7:0, matching the Qualcomm enumerator. */
    Nt01SwrCmdTrace cmd;
    Nt01SwrCmdResult cmd_result;
    uint32_t saved_master[8]; /* mode 24 only */
    uint8_t touched, exact_master;
} Nt01SwrColdReport;

typedef struct {
    void *ctx;
    int (*read32)(void *ctx, Nt01SwrColdWindow window, uint32_t offset, uint32_t *value);
    int (*write32)(void *ctx, Nt01SwrColdWindow window, uint32_t offset, uint32_t value);
    void (*delay_us)(void *ctx, uint32_t us);
    void (*sleep_ms)(void *ctx, uint32_t ms);
} Nt01SwrColdIo;

int nt01_swr_cold_allows(Nt01SwrColdWindow window, uint32_t offset, int is_write);
Nt01SwrColdResult nt01_swr_cold_read_id(const Nt01SwrColdIo *io, Nt01SwrColdReport *report);
Nt01SwrColdResult nt01_swr_cold_run(const Nt01SwrColdIo *io, Nt01SwrColdReport *report);

enum { Nt01SwrAmicRegs = 26 };
/* sub: 1..4 = cold window + 1, 5 = codec/SCP, 6 = identity guard;
 * OR 0x10 for a failed read, 0x20 for a failed write (got is then the codec command rc or 0). */
typedef struct {
    uint32_t reg, exp, got;
    uint8_t sub;
} Nt01SwrFault;

typedef struct {
    Nt01SwrColdReport cold;
    uint32_t saved[Nt01SwrAmicRegs], attempted;
    uint32_t stage, master_frame;
    Nt01SwrFault fault, undo;
    int rc;
    uint8_t bank, frame[2], bank_attempted, cmd_id, restored;
} Nt01SwrAmic1;

int nt01_swr_amic1_allows(Nt01SwrColdWindow window, uint32_t offset, int is_write);
/* PRM votes must be held through _off, even after a partial start. */
int nt01_swr_amic1_on(const Nt01SwrColdIo *io, Nt01SwrAmic1 *mic);
int nt01_swr_amic1_off(const Nt01SwrColdIo *io, Nt01SwrAmic1 *mic);

#ifdef __cplusplus
}
#endif

#endif
