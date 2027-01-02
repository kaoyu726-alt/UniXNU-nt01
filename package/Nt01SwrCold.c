/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "Nt01SwrCold.h"

enum {
    VaGateMask = 3u,
    VaGateOn = 1u,
    VaResetBit = 2u,
    VaClkBit = 1u,
    McpNoPingsMask = 0x1fu << 17u,
    McpNoPingsVal = 0x1fu << 17u,
    FrameCtrl50x16 = 0x0fu,
    CmdFifoCfgVal = 0x80000007u,
    LinkActiveBit = 1u,
    SlvStatusSlotsMask = 0x00fffffcu,
};

static const uint32_t kLpiOffsets[4] = {
    NT01_SWR_COLD_LPI_CLK_OFF,
    NT01_SWR_COLD_LPI_DATA0_OFF,
    NT01_SWR_COLD_LPI_DATA1_OFF,
    NT01_SWR_COLD_LPI_DATA2_OFF,
};

static const uint32_t kVaOffsets[4] = {
    NT01_SWR_COLD_VA_MCLK_CTL,
    NT01_SWR_COLD_VA_FS_CNT_CTL,
    NT01_SWR_COLD_VA_SWR_CTL,
    NT01_SWR_COLD_VA_TOP_CFG0,
};

int nt01_swr_cold_allows(Nt01SwrColdWindow window, uint32_t offset, int is_write)
{
    switch (window) {
    case Nt01SwrColdGpio107:
        return offset == NT01_SWR_COLD_GPIO_CFG || offset == NT01_SWR_COLD_GPIO_IO;
    case Nt01SwrColdLpi:
        return offset == NT01_SWR_COLD_LPI_CLK_OFF ||
               offset == NT01_SWR_COLD_LPI_DATA0_OFF ||
               offset == NT01_SWR_COLD_LPI_DATA1_OFF ||
               offset == NT01_SWR_COLD_LPI_DATA2_OFF;
    case Nt01SwrColdVaMacro:
        return offset == NT01_SWR_COLD_VA_MCLK_CTL ||
               offset == NT01_SWR_COLD_VA_FS_CNT_CTL ||
               offset == NT01_SWR_COLD_VA_SWR_CTL ||
               offset == NT01_SWR_COLD_VA_TOP_CFG0;
    case Nt01SwrColdMaster:
        if (!is_write) {
            if (offset == NT01_SWR_COLD_M_HW_VERSION ||
                offset == NT01_SWR_COLD_M_COMP_CFG ||
                offset == NT01_SWR_COLD_M_COMP_STATUS ||
                offset == NT01_SWR_COLD_M_LINK_MANAGER_EE ||
                offset == NT01_SWR_COLD_M_COMP_PARAMS ||
                offset == NT01_SWR_COLD_M_CMD_FIFO_CFG ||
                offset == NT01_SWR_COLD_M_ENUMERATOR_CFG ||
                offset == NT01_SWR_COLD_M_MCP_FRAME_CTRL_BANK0 ||
                offset == NT01_SWR_COLD_M_MCP_CFG ||
                offset == NT01_SWR_COLD_M_MCP_STATUS ||
                offset == NT01_SWR_COLD_M_MCP_SLV_STATUS ||
                offset == NT01_SWR_COLD_M_V2_INTR_STATUS ||
                offset == NT01_SWR_COLD_M_V2_INTR_CPU_EN ||
                offset == NT01_SWR_COLD_M_V2_CLK_CTRL ||
                offset == NT01_SWR_CMD_STATUS ||
                offset == NT01_SWR_CMD_DATA ||
                offset == NT01_SWR_COLD_M_V2_LINK_STATUS) {
                return 1;
            }
            if (offset >= NT01_MIC_SWR_ID1_BASE + NT01_MIC_SWR_ID_STRIDE &&
                offset <= NT01_MIC_SWR_ID2_BASE + NT01_MIC_SWR_LAST_DEV_NUM * NT01_MIC_SWR_ID_STRIDE &&
                (offset & 3u) == 0u) {
                return 1;
            }
            return 0;
        }
        return offset == NT01_SWR_COLD_M_COMP_CFG ||
               offset == NT01_SWR_COLD_M_COMP_SW_RESET ||
               offset == NT01_SWR_COLD_M_LINK_MANAGER_EE ||
               offset == NT01_SWR_COLD_M_CMD_FIFO_CFG ||
               offset == NT01_SWR_COLD_M_ENUMERATOR_CFG ||
               offset == NT01_SWR_COLD_M_MCP_FRAME_CTRL_BANK0 ||
               offset == NT01_SWR_COLD_M_MCP_CFG ||
               offset == NT01_SWR_COLD_M_V2_INTR_CPU_EN ||
               offset == NT01_SWR_COLD_M_V2_INTR_CLEAR ||
               offset == NT01_SWR_CMD_READ ||
               offset == NT01_SWR_COLD_M_V2_CLK_CTRL;
    default:
        return 0;
    }
}

typedef struct {
    const Nt01SwrColdIo *io;
    Nt01SwrColdReport *report;
} ColdCtx;

static void record_io_err(ColdCtx *c, Nt01SwrColdWindow w, uint32_t off, int is_write)
{
    if (c->report->io_window == Nt01SwrColdWindowCount) {
        c->report->io_window = w;
        c->report->io_offset = off;
        c->report->io_write = (uint8_t)(is_write ? 1u : 0u);
    }
}

static int rd(ColdCtx *c, Nt01SwrColdWindow w, uint32_t off, uint32_t *val)
{
    if (!nt01_swr_cold_allows(w, off, 0) || c->io->read32(c->io->ctx, w, off, val) != 0) {
        record_io_err(c, w, off, 0);
        return -1;
    }
    return 0;
}

static int wr(ColdCtx *c, Nt01SwrColdWindow w, uint32_t off, uint32_t val)
{
    if (!nt01_swr_cold_allows(w, off, 1) || c->io->write32(c->io->ctx, w, off, val) != 0) {
        record_io_err(c, w, off, 1);
        return -1;
    }
    return 0;
}

static int enum_read32(void *ctx, uint32_t offset, uint32_t *value)
{
    return rd((ColdCtx *)ctx, Nt01SwrColdMaster, offset, value);
}

static int submit_read(void *ctx, uint32_t off, uint32_t value)
{
    if (off != NT01_SWR_CMD_READ) return -1;
    return wr((ColdCtx *)ctx, Nt01SwrColdMaster, off, value);
}

static void cmd_delay(void *ctx, uint32_t us)
{
    const Nt01SwrColdIo *io = ((ColdCtx *)ctx)->io;
    io->delay_us(io->ctx, us);
}

static Nt01SwrColdResult read_scp_id(ColdCtx *c)
{
    Nt01SwrColdReport *r = c->report;
    const Nt01SwrCmdIo io = { c, enum_read32, submit_read, cmd_delay };
    /* Only the measured v2.1 master, one attached TX at slot 1, CPU IRQ masked. */
    if (r->hw_version != 0x02010000u) return Nt01SwrColdWrongVersion;
    if (r->tx.device_num != 1u || (r->tx.last_slave_status & 0xffffffu) != 4u)
        return Nt01SwrColdTxUnconfirmed;
    uint32_t cpu_en;
    if (rd(c, Nt01SwrColdMaster, NT01_SWR_COLD_M_V2_INTR_CPU_EN, &cpu_en) || cpu_en)
        return Nt01SwrColdIoFailed;

    for (unsigned i = 0; i < 6u; ++i) {
        uint8_t byte = 0;
        r->cmd_result = nt01_swr_cmd_byte(&io, &r->cmd, r->tx.device_num,
            (uint8_t)(i + 1u), (uint16_t)(0x50u + i), 0, &byte);
        if (r->cmd_result != Nt01SwrCmdOk) return Nt01SwrColdCommandFailed;
        r->scp_adr |= (uint64_t)byte << (8u * i);
        ++r->scp_count;
    }
    if (rd(c, Nt01SwrColdMaster, NT01_SWR_COLD_M_MCP_SLV_STATUS, &r->tx.last_slave_status) ||
        rd(c, Nt01SwrColdMaster, NT01_SWR_COLD_M_V2_LINK_STATUS, &r->link_status))
        return Nt01SwrColdIoFailed;
    if (!(r->link_status & LinkActiveBit) ||
        (r->tx.last_slave_status & 0xffffffu) != 4u) return Nt01SwrColdTxUnconfirmed;
    return r->scp_adr == r->tx.confirmed_adr ? Nt01SwrColdOk : Nt01SwrColdIdentityMismatch;
}

static Nt01SwrColdResult cold_run(const Nt01SwrColdIo *io, Nt01SwrColdReport *report, int read_id)
{
    if (!report) return Nt01SwrColdInvalid;
    *report = (Nt01SwrColdReport){
        .result = Nt01SwrColdInvalid,
        .tx_result = Nt01MicProbeInvalid,
        .cmd_result = Nt01SwrCmdInvalid,
        .io_window = Nt01SwrColdWindowCount,
    };
    if (!io || !io->read32 || !io->write32 || !io->delay_us || !io->sleep_ms) {
        return Nt01SwrColdInvalid;
    }

    ColdCtx ctx = { io, report };
    Nt01SwrColdResult rc = Nt01SwrColdOk;
    int touched_lpi = 0;
    int touched_va = 0;
    int touched_master = 0;
    int touched_gpio = 0;

    /* A. Save original GPIO107, LPI (0/1/2/14) and VA macro state (read-only). */
    report->stage = 1u;
    if (rd(&ctx, Nt01SwrColdGpio107, NT01_SWR_COLD_GPIO_CFG, &report->saved_gpio[0]) ||
        rd(&ctx, Nt01SwrColdGpio107, NT01_SWR_COLD_GPIO_IO, &report->saved_gpio[1])) {
        return (report->result = Nt01SwrColdIoFailed);
    }
    for (unsigned i = 0; i < 4u; ++i) {
        if (rd(&ctx, Nt01SwrColdLpi, kLpiOffsets[i], &report->saved_lpi[i])) {
            return (report->result = Nt01SwrColdIoFailed);
        }
    }
    for (unsigned i = 0; i < 4u; ++i) {
        if (rd(&ctx, Nt01SwrColdVaMacro, kVaOffsets[i], &report->saved_va[i])) {
            return (report->result = Nt01SwrColdIoFailed);
        }
    }
    if ((report->saved_va[2] & VaGateMask) == VaGateOn) {
        /* Never disturb an already active VA SoundWire link. */
        return (report->result = Nt01SwrColdAlreadyActive);
    }

    /* B. Configure TX SoundWire LPI pads (CLK no-pull, DATA0/1/2 bus-hold). */
    report->stage = 2u;
    touched_lpi = 1;
    for (unsigned i = 0; i < 4u; ++i) {
        const uint32_t val = (i == 0u) ? NT01_SWR_COLD_LPI_CLK_VAL : NT01_SWR_COLD_LPI_DATA_VAL;
        if (wr(&ctx, Nt01SwrColdLpi, kLpiOffsets[i], val)) {
            rc = Nt01SwrColdIoFailed;
            goto unwind;
        }
    }

    /* C. Enable VA macro MCLK, FS_GEN, release SWR reset and enable SWR clock. */
    report->stage = 3u;
    touched_va = 1;
    {
        uint32_t mclk = report->saved_va[0] | 1u;
        uint32_t fs_rst = report->saved_va[1] | 3u;
        uint32_t fs_run = fs_rst & ~2u;
        uint32_t top = report->saved_va[3] | 2u;
        uint32_t swr = report->saved_va[2];
        uint32_t swr_check = 0u;
        if (wr(&ctx, Nt01SwrColdVaMacro, NT01_SWR_COLD_VA_MCLK_CTL, mclk) ||
            wr(&ctx, Nt01SwrColdVaMacro, NT01_SWR_COLD_VA_FS_CNT_CTL, fs_rst) ||
            wr(&ctx, Nt01SwrColdVaMacro, NT01_SWR_COLD_VA_FS_CNT_CTL, fs_run) ||
            wr(&ctx, Nt01SwrColdVaMacro, NT01_SWR_COLD_VA_TOP_CFG0, top) ||
            wr(&ctx, Nt01SwrColdVaMacro, NT01_SWR_COLD_VA_SWR_CTL, swr | VaResetBit) ||
            wr(&ctx, Nt01SwrColdVaMacro, NT01_SWR_COLD_VA_SWR_CTL, swr | VaResetBit | VaClkBit) ||
            wr(&ctx, Nt01SwrColdVaMacro, NT01_SWR_COLD_VA_SWR_CTL, (swr & ~VaResetBit) | VaClkBit) ||
            rd(&ctx, Nt01SwrColdVaMacro, NT01_SWR_COLD_VA_SWR_CTL, &swr_check)) {
            rc = Nt01SwrColdIoFailed;
            goto unwind;
        }
        if ((swr_check & VaGateMask) != VaGateOn) {
            rc = Nt01SwrColdIoFailed;
            goto unwind;
        }
    }

    /* D. Verify SoundWire v2.0 master and initialize in polled (IRQ-masked) mode. */
    report->stage = 4u;
    if (rd(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_HW_VERSION, &report->hw_version)) {
        rc = Nt01SwrColdIoFailed;
        goto unwind;
    }
    if ((report->hw_version >> 24u) != 2u) {
        rc = Nt01SwrColdWrongVersion;
        goto unwind;
    }
    if (rd(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_COMP_PARAMS, &report->comp_params)) {
        rc = Nt01SwrColdIoFailed;
        goto unwind;
    }
    touched_master = 1;
    if (wr(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_COMP_SW_RESET, 1u)) {
        rc = Nt01SwrColdIoFailed;
        goto unwind;
    }
    io->delay_us(io->ctx, 150u);

    {
        uint32_t mcp_cfg = 0u;
        if (wr(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_MCP_FRAME_CTRL_BANK0, FrameCtrl50x16) ||
            wr(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_ENUMERATOR_CFG, 1u) ||
            rd(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_MCP_CFG, &mcp_cfg)) {
            rc = Nt01SwrColdIoFailed;
            goto unwind;
        }
        mcp_cfg = (mcp_cfg & ~McpNoPingsMask) | McpNoPingsVal;
        if (wr(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_MCP_CFG, mcp_cfg) ||
            wr(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_LINK_MANAGER_EE, 1u) ||
            wr(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_CMD_FIFO_CFG, CmdFifoCfgVal) ||
            wr(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_V2_INTR_CPU_EN, 0u) ||
            wr(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_V2_INTR_CLEAR, 0xffffffffu) ||
            wr(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_COMP_CFG, 1u) ||
            wr(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_COMP_CFG, 2u) ||
            wr(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_V2_INTR_CLEAR, 0xffffffffu) ||
            wr(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_COMP_CFG, 3u) ||
            wr(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_V2_CLK_CTRL, 1u)) {
            rc = Nt01SwrColdIoFailed;
            goto unwind;
        }
    }

    report->stage = 5u;
    {
        int link_up = 0;
        for (unsigned i = 0; i < 100u; ++i) {
            if (rd(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_V2_LINK_STATUS, &report->link_status)) {
                rc = Nt01SwrColdIoFailed;
                goto unwind;
            }
            if (report->link_status & LinkActiveBit) {
                link_up = 1;
                break;
            }
            io->sleep_ms(io->ctx, 1u);
        }
        (void)rd(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_COMP_STATUS, &report->comp_status);
        (void)rd(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_V2_INTR_STATUS, &report->intr_status);
        if (!link_up) {
            rc = Nt01SwrColdLinkTimeout;
            goto unwind;
        }
    }

    /* E. Pulse WCD939x active-low reset GPIO107 and wait for TX auto-enumeration. */
    report->stage = 6u;
    touched_gpio = 1;
    if (wr(&ctx, Nt01SwrColdGpio107, NT01_SWR_COLD_GPIO_IO, 0u) ||
        wr(&ctx, Nt01SwrColdGpio107, NT01_SWR_COLD_GPIO_CFG, NT01_SWR_COLD_GPIO_RESET_CFG)) {
        rc = Nt01SwrColdIoFailed;
        goto unwind;
    }
    io->delay_us(io->ctx, 100u);
    if (wr(&ctx, Nt01SwrColdGpio107, NT01_SWR_COLD_GPIO_IO, NT01_SWR_COLD_GPIO_OUT_HIGH)) {
        rc = Nt01SwrColdIoFailed;
        goto unwind;
    }
    io->sleep_ms(io->ctx, 15u);

    report->stage = 7u;
    {
        for (unsigned i = 0; i < 40u; ++i) {
            uint32_t slv = 0u;
            if (rd(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_MCP_SLV_STATUS, &slv)) {
                rc = Nt01SwrColdIoFailed;
                goto unwind;
            }
            report->tx.last_slave_status = slv;
            if ((slv & 3u) == 0u && (slv & SlvStatusSlotsMask) != 0u) {
                io->sleep_ms(io->ctx, 10u);
                break;
            }
            io->sleep_ms(io->ctx, 5u);
        }
        (void)rd(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_V2_INTR_STATUS, &report->intr_status);
        const Nt01MicProbeOps ops = { .ctx = &ctx, .read32 = enum_read32 };
        report->tx_result = nt01_mic_probe_read_tx(&ops, &report->tx);
        rc = (report->tx_result == Nt01MicProbeOk) ? Nt01SwrColdOk : Nt01SwrColdTxUnconfirmed;
    }

    if (read_id && rc == Nt01SwrColdOk) {
        report->stage = 8u;
        rc = read_scp_id(&ctx);
    }

unwind:
    /* F. Unconditional reverse rollback with exact readback verification. */
    {
        int restore_ok = 1;
        if (touched_master) {
            if (wr(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_V2_CLK_CTRL, 0u)) restore_ok = 0;
            if (wr(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_COMP_CFG, 0u)) restore_ok = 0;
            if (wr(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_V2_INTR_CPU_EN, 0u)) restore_ok = 0;
            if (wr(&ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_V2_INTR_CLEAR, 0xffffffffu)) restore_ok = 0;
        }
        if (touched_gpio) {
            if (wr(&ctx, Nt01SwrColdGpio107, NT01_SWR_COLD_GPIO_IO,
                   report->saved_gpio[1] & NT01_SWR_COLD_GPIO_OUT_HIGH)) restore_ok = 0;
            if (wr(&ctx, Nt01SwrColdGpio107, NT01_SWR_COLD_GPIO_CFG, report->saved_gpio[0])) restore_ok = 0;
        }
        if (touched_va) {
            for (int i = 3; i >= 0; --i) {
                if (wr(&ctx, Nt01SwrColdVaMacro, kVaOffsets[i], report->saved_va[i])) restore_ok = 0;
            }
        }
        if (touched_lpi) {
            for (int i = 3; i >= 0; --i) {
                if (wr(&ctx, Nt01SwrColdLpi, kLpiOffsets[i], report->saved_lpi[i])) restore_ok = 0;
            }
        }

        if (touched_gpio) {
            uint32_t gcfg = 0u, gio = 0u;
            if (rd(&ctx, Nt01SwrColdGpio107, NT01_SWR_COLD_GPIO_CFG, &gcfg) ||
                rd(&ctx, Nt01SwrColdGpio107, NT01_SWR_COLD_GPIO_IO, &gio) ||
                gcfg != report->saved_gpio[0] ||
                (gio & NT01_SWR_COLD_GPIO_OUT_HIGH) != (report->saved_gpio[1] & NT01_SWR_COLD_GPIO_OUT_HIGH)) {
                restore_ok = 0;
            }
        }
        if (touched_va) {
            for (unsigned i = 0; i < 4u; ++i) {
                uint32_t v = 0u;
                if (rd(&ctx, Nt01SwrColdVaMacro, kVaOffsets[i], &v) || v != report->saved_va[i]) {
                    restore_ok = 0;
                }
            }
        }
        if (touched_lpi) {
            for (unsigned i = 0; i < 4u; ++i) {
                uint32_t v = 0u;
                if (rd(&ctx, Nt01SwrColdLpi, kLpiOffsets[i], &v) || v != report->saved_lpi[i]) {
                    restore_ok = 0;
                }
            }
        }
        report->restored = (uint8_t)(restore_ok ? 1u : 0u);
        if (!restore_ok && rc == Nt01SwrColdOk) {
            rc = Nt01SwrColdRestoreFailed;
        }
    }
    report->result = rc;
    return rc;
}

Nt01SwrColdResult nt01_swr_cold_run(const Nt01SwrColdIo *io, Nt01SwrColdReport *report)
{
    return cold_run(io, report, 0);
}

Nt01SwrColdResult nt01_swr_cold_read_id(const Nt01SwrColdIo *io, Nt01SwrColdReport *report)
{
    return cold_run(io, report, 1);
}
