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
    Nt01SwrFault *fault;
} ColdCtx;

enum { FaultCodec = 5, FaultIdentity = 6, FaultRead = 0x10, FaultWrite = 0x20 };

static int fault(ColdCtx *c, unsigned sub, uint32_t reg, uint32_t exp, uint32_t got)
{
    if (c->fault && !c->fault->sub)
        *c->fault = (Nt01SwrFault){reg, exp, got, (uint8_t)sub};
    return -1;
}

static int check(ColdCtx *c, unsigned sub, uint32_t reg, uint32_t exp, uint32_t got)
{
    return exp != got ? fault(c, sub, reg, exp, got) : 0;
}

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

static int read_for_check(ColdCtx *c, Nt01SwrColdWindow w, uint32_t off, uint32_t *val, uint32_t exp)
{
    return rd(c, w, off, val) ? fault(c, (w + 1u) | FaultRead, off, exp, 0) : 0;
}

static int restore_write(ColdCtx *c, Nt01SwrColdWindow w, uint32_t off, uint32_t val)
{
    return wr(c, w, off, val) ? fault(c, (w + 1u) | FaultWrite, off, val, 0) : 0;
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

enum { TouchLpi = 1, TouchVa = 2, TouchMaster = 4, TouchGpio = 8 };

static const uint32_t cold_master_regs[] = {
    NT01_SWR_COLD_M_V2_CLK_CTRL, NT01_SWR_COLD_M_COMP_CFG, NT01_SWR_COLD_M_V2_INTR_CPU_EN,
    NT01_SWR_COLD_M_CMD_FIFO_CFG, NT01_SWR_COLD_M_LINK_MANAGER_EE, NT01_SWR_COLD_M_MCP_CFG,
    NT01_SWR_COLD_M_ENUMERATOR_CFG, NT01_SWR_COLD_M_MCP_FRAME_CTRL_BANK0,
};

static Nt01SwrColdResult cold_restore(ColdCtx *ctx)
{
    Nt01SwrColdReport *report = ctx->report;
    /* F. Unconditional reverse rollback with exact readback verification. */
    {
        int restore_ok = 1;
        if ((report->touched & TouchMaster) && !report->exact_master) {
            if (wr(ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_V2_CLK_CTRL, 0u)) restore_ok = 0;
            if (wr(ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_COMP_CFG, 0u)) restore_ok = 0;
            if (wr(ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_V2_INTR_CPU_EN, 0u)) restore_ok = 0;
            if (wr(ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_V2_INTR_CLEAR, 0xffffffffu)) restore_ok = 0;
        }
        if ((report->touched & TouchGpio)) {
            if (restore_write(ctx, Nt01SwrColdGpio107, NT01_SWR_COLD_GPIO_IO,
                   report->saved_gpio[1] & NT01_SWR_COLD_GPIO_OUT_HIGH)) restore_ok = 0;
            if (restore_write(ctx, Nt01SwrColdGpio107, NT01_SWR_COLD_GPIO_CFG, report->saved_gpio[0])) restore_ok = 0;
        }
        if ((report->touched & TouchMaster) && report->exact_master) {
            /* Clear W1C IRQs and restore configuration before disabling the link. */
            if (restore_write(ctx, Nt01SwrColdMaster, NT01_SWR_COLD_M_V2_INTR_CLEAR, UINT32_MAX))
                restore_ok = 0;
            for (unsigned i = sizeof(cold_master_regs) / sizeof(*cold_master_regs); i-- > 0u;) {
                uint32_t got;
                const uint32_t reg = cold_master_regs[i], exp = report->saved_master[i];
                if (restore_write(ctx, Nt01SwrColdMaster, reg, exp) ||
                    read_for_check(ctx, Nt01SwrColdMaster, reg, &got, exp) ||
                    check(ctx, Nt01SwrColdMaster + 1u, reg, exp, got))
                    restore_ok = 0;
            }
        }
        if ((report->touched & TouchVa)) {
            for (int i = 3; i >= 0; --i) {
                if (restore_write(ctx, Nt01SwrColdVaMacro, kVaOffsets[i], report->saved_va[i])) restore_ok = 0;
            }
        }
        if ((report->touched & TouchLpi)) {
            for (int i = 3; i >= 0; --i) {
                if (restore_write(ctx, Nt01SwrColdLpi, kLpiOffsets[i], report->saved_lpi[i])) restore_ok = 0;
            }
        }

        if ((report->touched & TouchGpio)) {
            uint32_t gcfg = 0u, gio = 0u;
            const uint32_t exp_io = report->saved_gpio[1] & NT01_SWR_COLD_GPIO_OUT_HIGH;
            if (read_for_check(ctx, Nt01SwrColdGpio107, NT01_SWR_COLD_GPIO_CFG, &gcfg, report->saved_gpio[0]) ||
                read_for_check(ctx, Nt01SwrColdGpio107, NT01_SWR_COLD_GPIO_IO, &gio, exp_io) ||
                check(ctx, Nt01SwrColdGpio107 + 1u, NT01_SWR_COLD_GPIO_CFG, report->saved_gpio[0], gcfg) ||
                check(ctx, Nt01SwrColdGpio107 + 1u, NT01_SWR_COLD_GPIO_IO, exp_io, gio & NT01_SWR_COLD_GPIO_OUT_HIGH)) {
                restore_ok = 0;
            }
        }
        if ((report->touched & TouchVa)) {
            for (unsigned i = 0; i < 4u; ++i) {
                uint32_t v = 0u;
                if (read_for_check(ctx, Nt01SwrColdVaMacro, kVaOffsets[i], &v, report->saved_va[i]) ||
                    check(ctx, Nt01SwrColdVaMacro + 1u, kVaOffsets[i], report->saved_va[i], v)) {
                    restore_ok = 0;
                }
            }
        }
        if ((report->touched & TouchLpi)) {
            for (unsigned i = 0; i < 4u; ++i) {
                uint32_t v = 0u;
                if (read_for_check(ctx, Nt01SwrColdLpi, kLpiOffsets[i], &v, report->saved_lpi[i]) ||
                    check(ctx, Nt01SwrColdLpi + 1u, kLpiOffsets[i], report->saved_lpi[i], v)) {
                    restore_ok = 0;
                }
            }
        }
        report->restored = (uint8_t)(restore_ok ? 1u : 0u);
        report->touched = 0;
        return restore_ok ? Nt01SwrColdOk : Nt01SwrColdRestoreFailed;
    }
}

static Nt01SwrColdResult cold_run(const Nt01SwrColdIo *io, Nt01SwrColdReport *report, int read_id, int hold)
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

    ColdCtx ctx = { io, report, 0 };
    Nt01SwrColdResult rc = Nt01SwrColdOk;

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
    report->touched |= TouchLpi;
    for (unsigned i = 0; i < 4u; ++i) {
        const uint32_t val = (i == 0u) ? NT01_SWR_COLD_LPI_CLK_VAL : NT01_SWR_COLD_LPI_DATA_VAL;
        if (wr(&ctx, Nt01SwrColdLpi, kLpiOffsets[i], val)) {
            rc = Nt01SwrColdIoFailed;
            goto unwind;
        }
    }

    /* C. Enable VA macro MCLK, FS_GEN, release SWR reset and enable SWR clock. */
    report->stage = 3u;
    report->touched |= TouchVa;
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
    if (hold) {
        for (unsigned i = 0; i < sizeof(cold_master_regs) / sizeof(*cold_master_regs); ++i) {
            if (rd(&ctx, Nt01SwrColdMaster, cold_master_regs[i], &report->saved_master[i])) {
                rc = Nt01SwrColdIoFailed;
                goto unwind;
            }
        }
        if ((report->saved_master[0] & 1u) || (report->saved_master[1] & 3u) || report->saved_master[2]) {
            rc = Nt01SwrColdAlreadyActive;
            goto unwind;
        }
        report->exact_master = 1;
    }
    report->touched |= TouchMaster;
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
    report->touched |= TouchGpio;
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
    if (!hold) {
        const Nt01SwrColdResult restore = cold_restore(&ctx);
        if (rc == Nt01SwrColdOk) rc = restore;
    }
    report->result = rc;
    return rc;
}

Nt01SwrColdResult nt01_swr_cold_run(const Nt01SwrColdIo *io, Nt01SwrColdReport *report)
{
    return cold_run(io, report, 0, 0);
}

Nt01SwrColdResult nt01_swr_cold_read_id(const Nt01SwrColdIo *io, Nt01SwrColdReport *report)
{
    return cold_run(io, report, 1, 0);
}

enum { MicBiasCharge = 0, MicBias = 8, MicHpf = 10, MicRate = 12, MicHostDiv = 14,
       MicSlaveCh = 19, MicMasterCh = 20, MicFrame = Nt01SwrAmicRegs - 1u,
       MicScpStatus = 0x0044, MicScpFrame = 0x0060,
       MicMasterBankMask = 1u, MicScpBankShift = 6u, MicScpBankMask = 1u << MicScpBankShift,
       MicFrameConfig = 0x0002010fu };

/* Stock DTBO[16]: ADC1 uses slave port index 0 (DPN1), master port 2, channel 1.
 * The AMIC1 mixer chooses ADC_LP: UC1 offset 0, lane 1, (2 * 4.8 MHz / 4.8 MHz) - 1 SI.
 * See vendor-wcd939x.c (init_reg, micbias_control, enable_req), vendor-swr.c
 * (swrm_copy_data_port_config, enable_bank_switch), and the WCD939x/SWR register headers. */
static const struct {
    uint16_t reg;
    uint8_t stride;
    uint8_t master;
    uint32_t mask, value;
} amic_regs[] = {
    {0x3001, 0, 0, 0xc0, 0x80}, /* BIAS (precharge pulse) */
    {0x3408, 0, 0, 0x18, 0x18}, /* ANA TX and DIV2 clocks */
    {0x3409, 0, 0, 0xf0, 0xf0}, /* TXD clocks required by MICB_ENABLE */
    {0x3417, 0, 0, 0x03, 0x03}, /* TX0 ADC and TXSC bias clocks */
    {0x306c, 0, 0, 0x07, 0x01}, /* MICB1..4 IBIAS_LDO_DRIVER (no other bias enable) */
    {0x306f, 0, 0, 0x07, 0x01},
    {0x3072, 0, 0, 0x07, 0x01},
    {0x3075, 0, 0, 0x07, 0x01},
    {0x3022, 0, 0, 0xff, 0x5e}, /* MICB1: enable=01, VOUT=(2500-1000)/50 */
    {0x3127, 0, 0, 0x07, 0x01}, /* ADC1 CH1_AMIC1 */
    {0x300f, 0, 0, 0x40, 0x00}, /* ADC1 HPF init pulse spans REQ and TXD0 mode setup */
    {0x3457, 0, 0, 0x03, 0x02}, /* FS_RATE_4P8, notch enabled */
    {0x3405, 0, 0, 0x0f, 0x01}, /* SWR_CLK_RATE per bank nibble (ADC_LP) */
    {0x3410, 0, 0, 0x0f, 0x05}, /* TXD0 analog ADC_LP */
    {0x00e0, 0x10, 0, 0x01, 1}, /* SCP HOST_CLK_DIV2, on dev 1 only */
    {0x0122, 0x10, 0, 0xff, 1}, /* DPN1 sample interval LSB */
    {0x0123, 0x10, 0, 0xff, 0}, /* SI MSB */
    {0x0124, 0x10, 0, 0xff, 0}, /* Offset1 */
    {0x0128, 0x10, 0, 0xff, 1}, /* Lane1 */
    {0x0120, 0x10, 0, 0xff, 1}, /* DPN1 ChannelEn */
    {0x1224, 0x40, 1, UINT32_MAX, 0x01000001}, /* master port2 CH1 | Off2 | Off1 | SI */
    {0x1228, 0x40, 1, 0xff, 1}, /* master lane */
    {0x1234, 0x40, 1, 0xff, 0xf0}, /* vendor HSTOP=15, HSTART=0 */
    {0x123c, 0x40, 1, 0xff, 0}, /* master SI MSB */
    {0x0125, 0x10, 0, 0xff, 0}, /* DPN1 Offset2 */
    {0x101c, 0x40, 1, 0xff07ff, MicFrameConfig}, /* 50x16, 9.6 -> 4.8 MHz, SSP=3-1 */
};
_Static_assert(sizeof(amic_regs) / sizeof(*amic_regs) == Nt01SwrAmicRegs, "AMIC1 rollback slots");

int nt01_swr_amic1_allows(Nt01SwrColdWindow window, uint32_t offset, int is_write)
{
    if (nt01_swr_cold_allows(window, offset, is_write)) return 1;
    if (window != Nt01SwrColdMaster) return 0;
    if (is_write && offset == NT01_SWR_CMD_WRITE) return 1;
    for (unsigned i = 0; i < Nt01SwrAmicRegs; ++i)
        if (amic_regs[i].master && (offset == amic_regs[i].reg ||
            offset == (uint32_t)(amic_regs[i].reg + amic_regs[i].stride))) return 1;
    return 0;
}

static int mic_submit(void *ctx, uint32_t off, uint32_t value)
{
    ColdCtx *c = ctx;
    if (off == NT01_SWR_CMD_READ) return submit_read(ctx, off, value);
    if (off != NT01_SWR_CMD_WRITE) return -1;
    return c->io->write32(c->io->ctx, Nt01SwrColdMaster, off, value);
}

static int mic_link(ColdCtx *c)
{
    uint32_t link, slv;
    return read_for_check(c, Nt01SwrColdMaster, NT01_SWR_COLD_M_V2_LINK_STATUS, &link, LinkActiveBit) ||
           check(c, Nt01SwrColdMaster + 1u, NT01_SWR_COLD_M_V2_LINK_STATUS, LinkActiveBit, link & LinkActiveBit) ||
           read_for_check(c, Nt01SwrColdMaster, NT01_SWR_COLD_M_MCP_SLV_STATUS, &slv, 4u) ||
           check(c, Nt01SwrColdMaster + 1u, NT01_SWR_COLD_M_MCP_SLV_STATUS, 4u, slv & 0xffffffu);
}

static int mic_byte(ColdCtx *c, Nt01SwrAmic1 *m, uint16_t off, int write, uint8_t *v)
{
    if (mic_link(c)) return -1;
    const Nt01SwrCmdIo io = { c, enum_read32, mic_submit, cmd_delay };
    const uint32_t exp = write ? *v : 0u;
    m->cmd_id = (uint8_t)(m->cmd_id % 14u + 1u);
    c->report->cmd_result = nt01_swr_cmd_byte(&io, &c->report->cmd, 1u, m->cmd_id, off, write, v);
    return c->report->cmd_result == Nt01SwrCmdOk ? 0 :
        fault(c, FaultCodec | (write ? FaultWrite : FaultRead), off, exp, (uint32_t)c->report->cmd_result);
}

static uint16_t mic_reg(unsigned i, unsigned bank)
{
    return (uint16_t)(amic_regs[i].reg + bank * amic_regs[i].stride);
}

static int mic_access(ColdCtx *c, Nt01SwrAmic1 *m, unsigned i, unsigned bank, int write, uint32_t *v)
{
    const uint16_t off = mic_reg(i, bank);
    if (amic_regs[i].master) {
        const int rc = write ? c->io->write32(c->io->ctx, Nt01SwrColdMaster, off, *v) :
                               c->io->read32(c->io->ctx, Nt01SwrColdMaster, off, v);
        return rc ? fault(c, (Nt01SwrColdMaster + 1u) | (write ? FaultWrite : FaultRead),
                          off, write ? *v : 0u, 0) : 0;
    }
    uint8_t byte = write ? (uint8_t)*v : 0u;
    const int rc = mic_byte(c, m, off, write, &byte);
    if (!rc && !write) *v = byte;
    return rc;
}

static int mic_write(ColdCtx *c, Nt01SwrAmic1 *m, unsigned i, unsigned bank, uint32_t want)
{
    uint32_t got = want;
    return mic_access(c, m, i, bank, 1, &got) || mic_access(c, m, i, bank, 0, &got) ||
           check(c, amic_regs[i].master ? Nt01SwrColdMaster + 1u : FaultCodec, mic_reg(i, bank), want, got);
}

static int mic_select_bank(ColdCtx *c, Nt01SwrAmic1 *m, unsigned bank, uint8_t frame)
{
    const Nt01SwrCmdIo io = { c, enum_read32, mic_submit, cmd_delay };
    const uint16_t reg = (uint16_t)(MicScpFrame + bank * 0x10u);
    if (mic_link(c)) return -1;
    c->report->cmd_result = nt01_swr_cmd_bank(&io, &c->report->cmd, bank, frame);
    if (c->report->cmd_result != Nt01SwrCmdOk)
        return fault(c, FaultCodec | FaultWrite, reg, frame, (uint32_t)c->report->cmd_result);
    Nt01SwrFault last;
    for (unsigned i = 0; i < 20u; ++i) {
        uint32_t master;
        if (read_for_check(c, Nt01SwrColdMaster, NT01_SWR_COLD_M_MCP_STATUS, &master, bank)) return -1;
        last = (Nt01SwrFault){NT01_SWR_COLD_M_MCP_STATUS, bank, master & MicMasterBankMask, Nt01SwrColdMaster + 1u};
        if (last.got == bank) {
            uint8_t slave, got;
            if (mic_byte(c, m, MicScpStatus, 0, &slave)) return -1;
            last = (Nt01SwrFault){MicScpStatus, bank << MicScpBankShift, slave & MicScpBankMask, FaultCodec};
            if (last.got == last.exp) {
                if (mic_byte(c, m, reg, 0, &got)) return -1;
                if (got == frame) return 0;
                last = (Nt01SwrFault){reg, frame, got, FaultCodec};
            }
        }
        c->io->sleep_ms(c->io->ctx, 1u);
    }
    return fault(c, last.sub, last.reg, last.exp, last.got);
}

int nt01_swr_amic1_on(const Nt01SwrColdIo *io, Nt01SwrAmic1 *m)
{
    if (!m || m->cold.touched) return Nt01SwrColdInvalid;
    *m = (Nt01SwrAmic1){0};
    m->rc = cold_run(io, &m->cold, 1, 1);
    if (m->rc) return m->rc;
    ColdCtx c = {io, &m->cold, &m->fault};
    m->stage = 1u;
    m->rc = Nt01SwrColdTxUnconfirmed;
    if (check(&c, FaultIdentity, 0x46u, 1u, m->cold.tx.device_num) ||
        check(&c, FaultIdentity, 0x50u, 6u, m->cold.scp_count) ||
        check(&c, FaultCodec, 0x50u, (uint32_t)nt01_mic_board.tx_adr, (uint32_t)m->cold.scp_adr) ||
        check(&c, FaultCodec, 0x54u, (uint32_t)(nt01_mic_board.tx_adr >> 32u), (uint32_t)(m->cold.scp_adr >> 32u)))
        return m->rc;
    m->cmd_id = 6u;
    uint32_t status, old_master, old_slave;
    uint8_t slave;
    if (read_for_check(&c, Nt01SwrColdMaster, NT01_SWR_COLD_M_MCP_STATUS, &status, 0u) ||
        mic_byte(&c, m, MicScpStatus, 0, &slave) ||
        check(&c, FaultCodec, MicScpStatus, (status & MicMasterBankMask) << MicScpBankShift, slave & MicScpBankMask))
        return m->rc;
    m->bank = (uint8_t)(status & MicMasterBankMask);
    const unsigned bank = m->bank ^ 1u;
    /* The codec still has reset frame values until the first broadcast. */
    if (mic_byte(&c, m, MicScpFrame, 0, &m->frame[0]) ||
        mic_byte(&c, m, MicScpFrame + 0x10u, 0, &m->frame[1]) ||
        mic_access(&c, m, MicFrame, m->bank, 0, &m->master_frame) ||
        mic_access(&c, m, MicMasterCh, m->bank, 0, &old_master) ||
        check(&c, Nt01SwrColdMaster + 1u, mic_reg(MicMasterCh, m->bank), 0, old_master & 0xff000000u) ||
        mic_access(&c, m, MicSlaveCh, m->bank, 0, &old_slave) ||
        check(&c, FaultCodec, mic_reg(MicSlaveCh, m->bank), 0, old_slave)) return m->rc;

    m->stage = 2u;
    m->rc = Nt01SwrColdCommandFailed;
    for (unsigned i = 0; i < Nt01SwrAmicRegs; ++i)
        if (mic_access(&c, m, i, bank, 0, &m->saved[i])) return m->rc;
    if (check(&c, Nt01SwrColdMaster + 1u, mic_reg(MicMasterCh, bank), 0, m->saved[MicMasterCh] & 0xff000000u) ||
        check(&c, FaultCodec, mic_reg(MicSlaveCh, bank), 0, m->saved[MicSlaveCh]) ||
        check(&c, FaultCodec, mic_reg(MicBias, bank), 0, m->saved[MicBias] & 0xc0u))
        return (m->rc = Nt01SwrColdAlreadyActive);

    m->stage = 3u;
    for (unsigned i = 0; i < Nt01SwrAmicRegs; ++i) {
        if (i == MicHostDiv && mic_write(&c, m, MicHpf, bank, m->saved[MicHpf] & ~0x40u)) return m->rc;
        const unsigned shift = i == MicRate ? bank * 4u : 0u;
        const uint32_t old = m->saved[i];
        const uint32_t want = (old & ~(amic_regs[i].mask << shift)) | (amic_regs[i].value << shift);
        if (i != MicBiasCharge && i != MicHpf && old == want) continue;
        m->attempted |= 1u << i;
        if (i == MicBiasCharge) {
            if (mic_write(&c, m, i, bank, want | 0x40u)) return m->rc;
            io->sleep_ms(io->ctx, 10u);
        }
        if (mic_write(&c, m, i, bank, i == MicHpf ? want | 0x40u : want)) return m->rc;
    }
    m->stage = 4u;
    m->bank_attempted = 1u;
    if (mic_select_bank(&c, m, bank, (uint8_t)MicFrameConfig)) return m->rc;
    m->stage = 5u;
    return (m->rc = Nt01SwrColdOk);
}

int nt01_swr_amic1_off(const Nt01SwrColdIo *io, Nt01SwrAmic1 *m)
{
    if (!io || !m) return Nt01SwrColdInvalid;
    ColdCtx c = {io, &m->cold, &m->undo};
    const unsigned bank = m->bank ^ 1u;
    int ok = 1;
    int adjusted_frame = 0;
    if (m->bank_attempted) {
        const uint32_t frame = (m->master_frame & ~0xffu) | m->frame[m->bank];
        if (frame != m->master_frame) {
            uint32_t status;
            if (read_for_check(&c, Nt01SwrColdMaster, NT01_SWR_COLD_M_MCP_STATUS, &status, bank)) ok = 0;
            else if ((status & MicMasterBankMask) == bank) {
                /* Match the codec's saved geometry before selecting the original bank. */
                adjusted_frame = 1;
                if (mic_write(&c, m, MicFrame, m->bank, frame)) ok = 0;
            }
        }
        if (mic_select_bank(&c, m, m->bank, m->frame[m->bank])) ok = 0;
    }
    for (unsigned i = Nt01SwrAmicRegs; i-- > 0u;)
        if ((m->attempted & (1u << i)) && mic_write(&c, m, i, bank, m->saved[i])) ok = 0;

    if (m->bank_attempted && m->frame[bank] != (uint8_t)MicFrameConfig) {
        /* An SCP frame write selects that bank. Restore the now-disabled bank,
         * then select the original bank again before dropping the cold link. */
        const uint32_t old = m->saved[MicFrame];
        if (mic_write(&c, m, MicFrame, bank, (old & ~0xffu) | m->frame[bank]) ||
            mic_select_bank(&c, m, bank, m->frame[bank])) ok = 0;
        if (mic_select_bank(&c, m, m->bank, m->frame[m->bank]) || mic_write(&c, m, MicFrame, bank, old)) ok = 0;
    }
    /* Bank 0 is covered by the exact cold snapshot below. */
    if (adjusted_frame && m->bank && mic_write(&c, m, MicFrame, m->bank, m->master_frame)) ok = 0;
    if (cold_restore(&c)) ok = 0;
    m->restored = (uint8_t)ok;
    return ok ? Nt01SwrColdOk : Nt01SwrColdRestoreFailed;
}
