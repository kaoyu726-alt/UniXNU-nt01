/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "Nt01SwrCold.h"

typedef struct {
    uint32_t gpio_cfg, gpio_io;
    uint32_t lpi[4];
    uint32_t va[4];
    uint32_t hw_version;
    uint32_t comp_params;
    uint32_t comp_cfg;
    uint32_t link_mgr;
    uint32_t mcp_frame;
    uint32_t mcp_cfg;
    uint32_t enum_cfg;
    uint32_t cmd_fifo_cfg;
    uint32_t intr_cpu_en;
    uint32_t clk_ctrl;
    uint32_t link_status;
    uint32_t slv_status;
    uint64_t dev_id[12];
    int force_link_timeout;
    int force_no_slave;
    int writes;
    int irq_enabled_ever;
    enum { Good, Busy, Stale, Timeout, WrongTag, WrongByte, CmdError, PopError,
           Detached, RestoreError, ExtraReply } fault;
    unsigned commands, pops, polls, pending, delays;
    int analog;
    unsigned bank, codec_writes, switches, fail_write, no_switch, drop_restore;
    unsigned bad_bank, bad_switch, restore_step, drop_master;
    unsigned bad_read, reset_wait, restore_resets, stuck_clock, hctrl_no_echo, drop_bank_write;
    uint8_t frame_write[2];
    uint32_t reply, regs[0x1300 / 4];
    uint8_t codec[0x3500], read_codec[0x3500];
} MockBus;

static int lpi_idx(uint32_t off)
{
    if (off == NT01_SWR_COLD_LPI_CLK_OFF) return 0;
    if (off == NT01_SWR_COLD_LPI_DATA0_OFF) return 1;
    if (off == NT01_SWR_COLD_LPI_DATA1_OFF) return 2;
    if (off == NT01_SWR_COLD_LPI_DATA2_OFF) return 3;
    return -1;
}

static int va_idx(uint32_t off)
{
    if (off == NT01_SWR_COLD_VA_MCLK_CTL) return 0;
    if (off == NT01_SWR_COLD_VA_FS_CNT_CTL) return 1;
    if (off == NT01_SWR_COLD_VA_SWR_CTL) return 2;
    if (off == NT01_SWR_COLD_VA_TOP_CFG0) return 3;
    return -1;
}

static int mock_read(void *ctx, Nt01SwrColdWindow w, uint32_t off, uint32_t *val)
{
    MockBus *m = (MockBus *)ctx;
    if (w == Nt01SwrColdGpio107) {
        if (off == NT01_SWR_COLD_GPIO_CFG) { *val = m->gpio_cfg; return 0; }
        if (off == NT01_SWR_COLD_GPIO_IO) { *val = m->gpio_io; return 0; }
        return -1;
    }
    if (w == Nt01SwrColdLpi) {
        int i = lpi_idx(off);
        if (i < 0) return -1;
        *val = m->lpi[i];
        return 0;
    }
    if (w == Nt01SwrColdVaMacro) {
        int i = va_idx(off);
        if (i < 0) return -1;
        *val = m->va[i];
        return 0;
    }
    if (w == Nt01SwrColdMaster) {
        if ((m->va[2] & 3u) != 1u) return -1;
        switch (off) {
        case NT01_SWR_COLD_M_HW_VERSION: *val = m->hw_version; return 0;
        case NT01_SWR_COLD_M_COMP_CFG: *val = m->comp_cfg; return 0;
        case NT01_SWR_COLD_M_COMP_STATUS: *val = 0x1u; return 0;
        case NT01_SWR_COLD_M_LINK_MANAGER_EE: *val = m->link_mgr; return 0;
        case NT01_SWR_COLD_M_COMP_PARAMS: *val = m->comp_params; return 0;
        case NT01_SWR_COLD_M_CMD_FIFO_CFG: *val = m->cmd_fifo_cfg; return 0;
        case NT01_SWR_COLD_M_ENUMERATOR_CFG: *val = m->enum_cfg; return 0;
        case NT01_SWR_COLD_M_MCP_FRAME_CTRL_BANK0: *val = m->mcp_frame; return 0;
        case NT01_SWR_COLD_M_MCP_CFG: *val = m->mcp_cfg; return 0;
        case NT01_SWR_COLD_M_MCP_STATUS: *val = m->bank; return 0;
        case NT01_SWR_COLD_M_MCP_SLV_STATUS:
            *val = m->force_no_slave ? 0u : m->slv_status;
            return 0;
        case NT01_SWR_COLD_M_V2_INTR_STATUS:
            *val = (m->fault == CmdError && m->commands) || m->bad_read ? 0x86u : 6u;
            return 0;
        case 0x5050u:
            assert(++m->polls <= (m->analog ? 2048u : 64u));
            if (m->fault == Busy) *val = 1u << 8u;
            else if (m->fault == Stale) *val = 1u << 16u;
            else if (m->pending && m->fault == ExtraReply) *val = 2u << 16u;
            else *val = m->pending && m->fault != Timeout ? 1u << 16u : 0u;
            return 0;
        case 0x5040u: {
            static const uint8_t wire[6] = {0x23, 0x02, 0x17, 0x01, 0x0e, 0x00};
            if (m->analog) {
                assert(m->pending);
                *val = m->reply;
                m->pops++;
                m->pending = 0;
                return 0;
            }
            assert(m->pending && m->pops < 6u);
            if (m->fault == PopError) return -1;
            *val = (m->commands << 8u) | wire[m->pops++];
            if (m->fault == WrongTag && m->commands == 3u) *val ^= 0x100u;
            if (m->fault == WrongByte && m->commands == 6u) *val ^= 1u;
            if (m->fault == Detached && m->commands == 6u) m->slv_status = 0u;
            m->pending = 0;
            return 0;
        }
        case NT01_SWR_COLD_M_V2_INTR_CPU_EN: *val = m->intr_cpu_en; return 0;
        case NT01_SWR_COLD_M_V2_CLK_CTRL: *val = m->clk_ctrl; return 0;
        case NT01_SWR_COLD_M_V2_LINK_STATUS:
            *val = m->force_link_timeout ? 0u : ((m->clk_ctrl & 1u) ? 1u : 0u);
            return 0;
        default:
            if (off >= NT01_MIC_SWR_ID1_BASE + NT01_MIC_SWR_ID_STRIDE &&
                off <= NT01_MIC_SWR_ID2_BASE + NT01_MIC_SWR_LAST_DEV_NUM * NT01_MIC_SWR_ID_STRIDE &&
                (off & 3u) == 0u) {
                unsigned rel = off - NT01_MIC_SWR_ID1_BASE;
                unsigned num = rel / NT01_MIC_SWR_ID_STRIDE;
                uint64_t id = m->dev_id[num];
                *val = (rel & 4u) ? (uint32_t)(id >> 32u) : (uint32_t)(id & 0xffffffffu);
                return 0;
            }
            if (m->analog && off < sizeof(m->regs) && nt01_swr_amic1_allows(w, off, 0)) {
                *val = off == 0x1274u && m->hctrl_no_echo ? 0u : m->regs[off / 4u];
                return 0;
            }
            return -1;
        }
    }
    return -1;
}

static int mock_write(void *ctx, Nt01SwrColdWindow w, uint32_t off, uint32_t val)
{
    MockBus *m = (MockBus *)ctx;
    m->writes++;
    if (w == Nt01SwrColdGpio107) {
        if (off == NT01_SWR_COLD_GPIO_CFG) {
            if (m->fault == RestoreError && m->commands && val == 1u) return -1;
            m->gpio_cfg = val;
            return 0;
        }
        if (off == NT01_SWR_COLD_GPIO_IO) { m->gpio_io = val & 2u; return 0; }
        return -1;
    }
    if (w == Nt01SwrColdLpi) {
        int i = lpi_idx(off);
        if (i < 0) return -1;
        m->lpi[i] = val;
        return 0;
    }
    if (w == Nt01SwrColdVaMacro) {
        int i = va_idx(off);
        if (i < 0) return -1;
        m->va[i] = val;
        return 0;
    }
    if (w == Nt01SwrColdMaster) {
        if ((m->va[2] & 3u) != 1u) return -1;
        switch (off) {
        case 0x5024u:
            if (m->analog) {
                const unsigned reg = val & 0xffffu;
                assert(!m->pending && !m->intr_cpu_en && m->clk_ctrl && reg < sizeof(m->codec));
                assert((val >> 20u) == 0x11u);
                ++m->commands;
                if (reg == 0x60u || reg == 0x70u || reg == 0x123u || reg == 0x133u ||
                    reg == 0x125u || reg == 0x135u) {
                    ++m->bad_read; /* FrameCtrl is WO; simple DPN1 need not implement SI MSB or Offset2. */
                    return 0;
                }
                m->read_codec[reg] = 1;
                const unsigned bad_bank = m->bad_bank || (m->bad_switch && m->switches == 1u);
                m->reply = (((val >> 16u) & 0xfu) << 8u) |
                           (reg == 0x44u ? ((m->bank ^ bad_bank) << 6u) | 1u : m->codec[reg]);
                m->pending = 1u;
                return 0;
            }
            assert(!m->pending && m->commands < 6u && !m->intr_cpu_en && m->clk_ctrl);
            assert(val == 0x01110050u + m->commands * 0x10001u);
            ++m->commands;
            m->pending = 1u;
            return 0;
        case 0x5020u: {
            assert(m->analog && m->pops >= 6u && !m->pending && m->clk_ctrl && !m->intr_cpu_en);
            const unsigned reg = val & 0xffffu;
            assert(reg < sizeof(m->codec));
            if (((val >> 16u) & 0xffu) == 0xffu) {
                assert(reg == 0x60u || reg == 0x70u);
                ++m->switches;
                const unsigned bank = (reg >> 4u) & 1u;
                const uint32_t frame = bank ? m->regs[0x105c / 4] : m->mcp_frame;
                m->frame_write[bank] = (uint8_t)(val >> 24u);
                assert(m->frame_write[bank] == (uint8_t)frame);
                if (!m->no_switch) m->bank = bank;
                return 0;
            }
            assert(m->read_codec[reg] && ((val >> 20u) & 0xfu) == 1u && ((val >> 16u) & 0xfu) < 15u);
            ++m->codec_writes;
            if (!(m->drop_restore && reg == 0x3022u && val >> 24u == 0x10u))
                m->codec[reg] = (uint8_t)(val >> 24u);
            if (m->fail_write && reg == m->fail_write) {
                m->fail_write = 0;
                return -1;
            }
            return 0;
        }
        default: break;
        }
        static const uint32_t restore_order[] = {0x101c, 0x0500, 0x1048, 0x0018, 0x0314, 0x5004, 0x0004, 0x5060};
        if (m->restore_step) {
            assert(m->restore_step <= sizeof(restore_order) / sizeof(*restore_order));
            assert(off == restore_order[m->restore_step - 1u]);
            assert(m->restore_resets == 1u && !m->reset_wait);
            ++m->restore_step;
            if (m->drop_master && (off == 0x1048u || off == 0x0314u)) return 0;
        }
        switch (off) {
        case NT01_SWR_COLD_M_COMP_CFG: m->comp_cfg = val; return 0;
        case NT01_SWR_COLD_M_COMP_SW_RESET:
            assert(val == 1u);
            if (m->analog && (m->clk_ctrl & 1u)) {
                assert(!m->restore_step && !m->reset_wait);
                ++m->restore_resets;
                m->reset_wait = 150u;
            }
            return 0;
        case NT01_SWR_COLD_M_LINK_MANAGER_EE: m->link_mgr = val; return 0;
        case NT01_SWR_COLD_M_CMD_FIFO_CFG: m->cmd_fifo_cfg = val; return 0;
        case NT01_SWR_COLD_M_ENUMERATOR_CFG: m->enum_cfg = val; return 0;
        case NT01_SWR_COLD_M_MCP_FRAME_CTRL_BANK0: m->mcp_frame = val; return 0;
        case NT01_SWR_COLD_M_MCP_CFG: m->mcp_cfg = val; return 0;
        case NT01_SWR_COLD_M_V2_INTR_CPU_EN:
            m->intr_cpu_en = val;
            if (val != 0u) m->irq_enabled_ever = 1;
            return 0;
        case NT01_SWR_COLD_M_V2_INTR_CLEAR:
            if (m->analog && m->pops >= 6u) m->restore_step = 1u;
            return 0;
        case NT01_SWR_COLD_M_V2_CLK_CTRL:
            m->clk_ctrl = val | (m->analog ? m->clk_ctrl & 1u : 0u);
            return 0;
        default:
            if (m->analog && off < sizeof(m->regs) && nt01_swr_amic1_allows(w, off, 1)) {
                if (off == m->drop_bank_write) {
                    m->drop_bank_write = 0;
                    return 0;
                }
                m->regs[off / 4u] = val;
                if (off == m->fail_write) {
                    m->fail_write = 0;
                    return -1;
                }
                return 0;
            }
            return -1;
        }
    }
    return -1;
}

static void mock_delay(void *ctx, uint32_t us)
{
    MockBus *m = ctx;
    assert(us <= 500u);
    ++m->delays;
    if (m->reset_wait) {
        assert(us == m->reset_wait);
        m->reset_wait = 0;
        if (!m->stuck_clock) m->clk_ctrl = 0;
        m->mcp_cfg = m->cmd_fifo_cfg = m->mcp_frame = m->comp_cfg = 0u;
        memset(m->regs, 0, sizeof(m->regs));
    }
}
static void mock_sleep(void *ctx, uint32_t ms) { (void)ctx; (void)ms; }

static MockBus base_bus(void)
{
    MockBus m = {0};
    m.gpio_cfg = 0x00000001u;
    m.gpio_io = 0u;
    m.lpi[0] = 0x11u; m.lpi[1] = 0x22u; m.lpi[2] = 0x33u; m.lpi[3] = 0x44u;
    m.va[0] = 0u; m.va[1] = 0u; m.va[2] = 0u; m.va[3] = 0u;
    m.hw_version = 0x02000000u;
    m.comp_params = 0x12345678u;
    m.slv_status = 1u << (2u * 3u); /* dev 3 attached */
    m.dev_id[3] = UINT64_C(0x000e01170223);
    return m;
}

static void assert_restored(const MockBus *m)
{
    assert(m->gpio_cfg == 0x00000001u);
    assert(m->gpio_io == 0u);
    assert(m->lpi[0] == 0x11u && m->lpi[1] == 0x22u && m->lpi[2] == 0x33u && m->lpi[3] == 0x44u);
    assert(m->va[0] == 0u && m->va[1] == 0u && m->va[2] == 0u && m->va[3] == 0u);
    assert(m->comp_cfg == 0u);
    assert(m->clk_ctrl == 0u);
    assert(m->irq_enabled_ever == 0);
}

static MockBus measured_bus(void)
{
    MockBus m = base_bus();
    m.hw_version = 0x02010000u;
    m.slv_status = 4u;
    m.dev_id[1] = m.dev_id[3];
    return m;
}

static MockBus amic_bus(void)
{
    MockBus m = measured_bus();
    m.analog = 1;
    m.comp_params = 0x03b84081u; /* live v2.1 VA/TX: 1 DOUT + 4 DIN */
    m.mcp_frame = 0x08u;  /* pre-cold state, separate from frame0 after startup */
    m.cmd_fifo_cfg = 7u;
    m.mcp_cfg = 0x1234u;
    m.codec[0x3022] = 0x10u;
    m.codec[0x3127] = 0x2cu;
    for (unsigned i = 0; i < 6u; ++i) m.codec[0x50u + i] = (uint8_t)(m.dev_id[1] >> (i * 8u));
    return m;
}

static void test_amic1(void)
{
    assert(!nt01_swr_cold_allows(Nt01SwrColdMaster, NT01_SWR_CMD_WRITE, 1));
    assert(nt01_swr_amic1_allows(Nt01SwrColdMaster, NT01_SWR_CMD_WRITE, 1));
    assert(!nt01_swr_amic1_allows(Nt01SwrColdMaster, 0x1324u, 1));
    assert(!nt01_swr_amic1_allows(Nt01SwrColdLpi, 0x3000u, 1));
    enum { Ok, BadId, PartialWrite, BankTimeout, CodecRestore, BankMismatch, InactiveBusy,
           MasterRestore, StartBank1, SlaveBankTimeout, ClockStuck, LiveHctrl,
           HctrlMismatch, HctrlIoFailure, SampleMsbMismatch, FrameMismatch };
    for (unsigned scenario = Ok; scenario <= FrameMismatch; ++scenario) {
        MockBus m = amic_bus();
        if (scenario == BadId) m.codec[0x55] = 1;
        if (scenario == PartialWrite) m.fail_write = 0x3022; /* possibly-executed bias write */
        if (scenario == BankTimeout) m.no_switch = 1;   /* FIFO drains but bank didn't change */
        if (scenario == CodecRestore) m.drop_restore = 1;
        if (scenario == BankMismatch || scenario == MasterRestore) m.bad_bank = 1;
        if (scenario == InactiveBusy) m.codec[0x130] = 3;
        if (scenario == MasterRestore) m.drop_master = 1;
        if (scenario == StartBank1) { m.bank = 1; m.regs[0x105c / 4] = 0x0103010bu; }
        if (scenario == SlaveBankTimeout) m.bad_switch = 1;
        if (scenario == ClockStuck) m.stuck_clock = 1;
        if (scenario == Ok) m.regs[0x1268 / 4] = 0x100u; /* reset must not lose other bits */
        if (scenario >= LiveHctrl) {
            m.hctrl_no_echo = scenario != HctrlMismatch;
            m.regs[0x127c / 4] = 0x12340001u; /* exercise clearing SI MSB, preserving other bits */
            m.regs[0x105c / 4] = 0x80000000u; /* preserve bits outside frame mask */
        }
        if (scenario == HctrlMismatch) {
            m.regs[0x1274 / 4] = 0x20u;
            m.drop_bank_write = 0x1274u;
        }
        if (scenario == HctrlIoFailure) m.fail_write = 0x1274u;
        if (scenario == SampleMsbMismatch) m.drop_bank_write = 0x127cu;
        if (scenario == FrameMismatch) m.drop_bank_write = 0x105cu;
        const MockBus before = m;
        const Nt01SwrColdIo io = {&m, mock_read, mock_write, mock_delay, mock_sleep};
        Nt01SwrAmic1 mic = {0};
        const int rc = nt01_swr_amic1_on(&io, &mic);
        if (scenario == Ok || scenario == CodecRestore || scenario == StartBank1 ||
            scenario == ClockStuck || scenario == LiveHctrl) {
            assert(!rc && mic.stage == 5 && !mic.restored && m.bank != before.bank && m.switches == 1);
        } else {
            assert(rc < 0);
        }
        if (scenario == Ok || scenario == CodecRestore) {
            assert(m.codec[0x3022] == 0x5e && m.codec[0x3127] == 0x29 && m.codec[0x3410] == 5);
            assert(m.codec[0x3405] == 0x10 && m.codec[0x130] == 1 && m.codec[0x138] == 1);
            assert(m.regs[0x1264 / 4] == 0x01000001 && m.regs[0x1268 / 4] == (before.regs[0x1268 / 4] | 1u));
            assert(m.regs[0x105c / 4] == 0x2010f);
        }
        if (scenario == LiveHctrl) {
            assert(!mic.fault.sub && m.regs[0x1274 / 4] == 0xf0u);
            assert(m.regs[0x127c / 4] == 0x12340000u && m.regs[0x105c / 4] == 0x8002010fu);
        }
        if (scenario >= HctrlMismatch) {
            const uint32_t regs[] = {0x1274, 0x1274, 0x127c, 0x105c};
            const uint32_t exp[] = {0xf0, 0xf0, 0x12340000, 0x8002010f};
            const uint32_t got[] = {0x20, 0, 0x12340001, 0x80000000};
            const unsigned i = scenario - HctrlMismatch;
            assert(mic.stage == 3 && !m.switches && mic.fault.reg == regs[i]);
            assert(mic.fault.sub == (scenario == HctrlIoFailure ? 0x24 : 4) &&
                   mic.fault.exp == exp[i] && mic.fault.got == got[i]);
        }
        if (scenario == BadId || scenario == BankMismatch || scenario == InactiveBusy || scenario == MasterRestore)
            assert(!m.codec_writes && !m.switches);
        if (scenario == PartialWrite)
            assert(mic.stage == 3 && mic.fault.sub == 0x25 && mic.fault.reg == 0x3022 && mic.fault.exp == 0x5e);
        if (scenario == BankTimeout)
            assert(mic.stage == 4 && mic.fault.reg == 0x104c && mic.fault.exp == 1 && mic.fault.got == 0);
        if (scenario == BankMismatch || scenario == MasterRestore)
            assert(mic.stage == 1 && mic.fault.reg == 0x44 && mic.fault.exp == 0 && mic.fault.got == 0x40);
        if (scenario == SlaveBankTimeout)
            assert(mic.stage == 4 && mic.fault.reg == 0x44 && mic.fault.exp == 0x40 && mic.fault.got == 0);
        if (scenario == InactiveBusy)
            assert(mic.stage == 2 && mic.fault.reg == 0x130 && mic.fault.exp == 0 && mic.fault.got == 3);
        const int restore_fails = scenario == CodecRestore || scenario == MasterRestore || scenario == ClockStuck;
        assert(nt01_swr_amic1_off(&io, &mic) == (restore_fails ? Nt01SwrColdRestoreFailed : 0));
        assert(mic.restored == !restore_fails && m.restore_step == 9u && !m.bad_read);
        assert(mic.cold.restored == (scenario != MasterRestore && scenario != ClockStuck));
        if (mic.bank_attempted) {
            assert(m.switches == 2u && m.frame_write[before.bank] == (uint8_t)mic.master_frame);
            assert(m.frame_write[before.bank ^ 1u] == 0xfu);
        }
        if (scenario == ClockStuck) {
            assert(mic.undo.sub == 4 && mic.undo.reg == 0x5060 && mic.undo.exp == 0 && mic.undo.got == 1);
            assert(m.clk_ctrl == 1u);
            m.clk_ctrl = 0; /* Check the rest of rollback separately. */
        }
        if (scenario == CodecRestore)
            assert(mic.undo.sub == 5 && mic.undo.reg == 0x3022 && mic.undo.exp == 0x10 && mic.undo.got == 0x5e);
        if (scenario == MasterRestore) {
            assert(mic.undo.sub == 4 && mic.undo.reg == 0x1048 && mic.undo.exp == before.mcp_cfg);
            assert(mic.undo.got == 0u && mic.fault.reg == 0x44);
        }
        if (!restore_fails) assert(!mic.undo.sub);
        assert(!memcmp(m.regs, before.regs, sizeof(m.regs)));
        if (!restore_fails) assert(!memcmp(m.codec, before.codec, sizeof(m.codec)));
        assert(m.bank == before.bank && m.mcp_frame == before.mcp_frame);
        if (scenario != MasterRestore)
            assert(m.mcp_cfg == before.mcp_cfg && m.cmd_fifo_cfg == before.cmd_fifo_cfg);
        assert_restored(&m);
    }
}

/* Exercise the dormant write branch against an independent bus. No live
 * backend in this probe accepts the WR_CMD offset. */
static int test_wr_read(void *ctx, uint32_t off, uint32_t *value)
{
    MockBus *m = ctx;
    assert(off == 0x5000u || off == 0x5050u);
    *value = 0;
    if (off == 0x5050u && m->pending) {
        *value = 0x100u;
        m->pending = 0u;
    }
    return 0;
}

static int test_wr_submit(void *ctx, uint32_t off, uint32_t value)
{
    MockBus *m = ctx;
    assert(off == 0x5020u && value == 0xa51e1234u);
    m->pending = 1u;
    ++m->commands;
    return 0;
}

static void test_fifo(void)
{
    MockBus m = measured_bus();
    Nt01SwrColdIo io = { &m, mock_read, mock_write, mock_delay, mock_sleep };
    Nt01SwrColdReport r;
    assert(!nt01_swr_cold_allows(Nt01SwrColdMaster, 0x5020u, 1));
    assert(!nt01_swr_cold_allows(Nt01SwrColdMaster, 0x5024u, 0));
    assert(!nt01_swr_cold_allows(Nt01SwrColdMaster, 0x5040u, 1));
    assert(!nt01_swr_cold_allows(Nt01SwrColdMaster, 0x5050u, 1));
    assert(nt01_swr_cold_run(&io, &r) == Nt01SwrColdOk);
    assert(r.stage == 7u && !m.commands && !m.polls);
    assert_restored(&m);

    m = measured_bus();
    assert(nt01_swr_cold_read_id(&io, &r) == Nt01SwrColdOk);
    assert(r.stage == 8u && r.scp_count == 6u && r.scp_adr == UINT64_C(0x000e01170223));
    assert(r.restored && m.commands == 6u && m.pops == 6u && r.cmd_result == Nt01SwrCmdOk);
    assert(r.cmd.command == 0x01160055u && r.cmd.reply == 0x600u);
    assert_restored(&m);

    const struct {
        int fault;
        Nt01SwrCmdResult result;
        unsigned commands, valid;
    } errors[] = {
        {Busy, Nt01SwrCmdBusyTimeout, 0, 0},
        {Stale, Nt01SwrCmdUnexpectedData, 0, 0},
        {Timeout, Nt01SwrCmdReadTimeout, 1, 0},
        {WrongTag, Nt01SwrCmdIdMismatch, 3, 2},
        {CmdError, Nt01SwrCmdFault, 1, 0},
        {PopError, Nt01SwrCmdIoFailed, 1, 0},
        {ExtraReply, Nt01SwrCmdUnexpectedData, 1, 0},
    };
    for (unsigned i = 0; i < sizeof(errors) / sizeof(errors[0]); ++i) {
        m = measured_bus();
        m.fault = errors[i].fault;
        assert(nt01_swr_cold_read_id(&io, &r) == Nt01SwrColdCommandFailed);
        assert(r.cmd_result == errors[i].result && r.scp_count == errors[i].valid);
        assert(r.restored && m.commands == errors[i].commands && m.delays < 24u);
        if (m.fault == PopError) assert(r.io_offset == 0x5040u && !r.io_write);
        assert_restored(&m);
    }
    m = measured_bus();
    m.fault = WrongByte;
    assert(nt01_swr_cold_read_id(&io, &r) == Nt01SwrColdIdentityMismatch);
    assert(r.restored && r.scp_count == 6u && r.scp_adr != r.tx.confirmed_adr);
    assert_restored(&m);
    m = measured_bus();
    m.fault = Detached;
    assert(nt01_swr_cold_read_id(&io, &r) == Nt01SwrColdTxUnconfirmed);
    assert(r.restored && m.commands == 6u);
    assert_restored(&m);
    m = measured_bus();
    m.slv_status |= 1u << 4u;
    m.dev_id[2] = 0x1234u;
    assert(nt01_swr_cold_read_id(&io, &r) == Nt01SwrColdTxUnconfirmed);
    assert(r.restored && !m.commands);
    assert_restored(&m);
    m = measured_bus();
    m.hw_version = 0x02000000u;
    assert(nt01_swr_cold_read_id(&io, &r) == Nt01SwrColdWrongVersion);
    assert(r.restored && !m.commands);
    assert_restored(&m);
    m = measured_bus();
    m.fault = RestoreError;
    assert(nt01_swr_cold_read_id(&io, &r) == Nt01SwrColdRestoreFailed);
    assert(!r.restored && r.io_window == Nt01SwrColdGpio107);

    m = measured_bus();
    const Nt01SwrCmdIo cmd = { &m, test_wr_read, test_wr_submit, mock_delay };
    Nt01SwrCmdTrace trace;
    uint8_t byte = 0xa5;
    assert(nt01_swr_cmd_byte(&cmd, &trace, 1, 15, 0, 1, &byte) == Nt01SwrCmdInvalid);
    assert(nt01_swr_cmd_byte(&cmd, &trace, 15, 1, 0, 1, &byte) == Nt01SwrCmdInvalid);
    assert(!m.commands);
    assert(nt01_swr_cmd_byte(&cmd, &trace, 1, 14, 0x1234, 1, &byte) == Nt01SwrCmdOk);
    assert(m.commands == 1u && !m.pending && m.delays == 2u);
}

int main(void)
{
    /* 1. Allowlist checks */
    assert(!nt01_swr_cold_allows(Nt01SwrColdMaster, NT01_SWR_COLD_M_HW_VERSION, 1));
    assert(nt01_swr_cold_allows(Nt01SwrColdMaster, NT01_SWR_COLD_M_HW_VERSION, 0));
    assert(!nt01_swr_cold_allows(Nt01SwrColdMaster, 0x9999u, 0));
    assert(!nt01_swr_cold_allows(Nt01SwrColdLpi, 0x3000u, 1));

    /* 2. Normal cold bring-up + exact WCD939x TX match + bit-exact rollback */
    {
        MockBus m = base_bus();
        Nt01SwrColdIo io = { &m, mock_read, mock_write, mock_delay, mock_sleep };
        Nt01SwrColdReport r;
        assert(nt01_swr_cold_run(&io, &r) == Nt01SwrColdOk);
        assert(r.restored == 1u);
        assert(r.tx.device_num == 3u);
        assert(r.tx.confirmed_adr == UINT64_C(0x000e01170223));
        assert_restored(&m);
    }

    /* 3. Non-v2 master aborts early and restores */
    {
        MockBus m = base_bus();
        m.hw_version = 0x01070000u;
        Nt01SwrColdIo io = { &m, mock_read, mock_write, mock_delay, mock_sleep };
        Nt01SwrColdReport r;
        assert(nt01_swr_cold_run(&io, &r) == Nt01SwrColdWrongVersion);
        assert(r.restored == 1u);
        assert_restored(&m);
    }

    /* 4. Frame-gen link timeout restores cleanly */
    {
        MockBus m = base_bus();
        m.force_link_timeout = 1;
        Nt01SwrColdIo io = { &m, mock_read, mock_write, mock_delay, mock_sleep };
        Nt01SwrColdReport r;
        assert(nt01_swr_cold_run(&io, &r) == Nt01SwrColdLinkTimeout);
        assert(r.restored == 1u);
        assert_restored(&m);
    }

    /* 5. Already active VA link refused with ZERO writes */
    {
        MockBus m = base_bus();
        m.va[2] = 1u;
        Nt01SwrColdIo io = { &m, mock_read, mock_write, mock_delay, mock_sleep };
        Nt01SwrColdReport r;
        assert(nt01_swr_cold_run(&io, &r) == Nt01SwrColdAlreadyActive);
        assert(m.writes == 0);
    }

    /* 6. No slave attached returns TxUnconfirmed and restores cleanly */
    {
        MockBus m = base_bus();
        m.force_no_slave = 1;
        Nt01SwrColdIo io = { &m, mock_read, mock_write, mock_delay, mock_sleep };
        Nt01SwrColdReport r;
        assert(nt01_swr_cold_run(&io, &r) == Nt01SwrColdTxUnconfirmed);
        assert(r.restored == 1u);
        assert_restored(&m);
    }

    test_fifo();
    test_amic1();
    puts("PASS AMIC1 SoundWire: 16 cases (v2.1 HCTRL zero echo, SI/frame checks, both bank bits and rollback)");
    printf("PASS test_nt01_swr_cold_c (cold enumeration, SCP FIFO, faults and rollback)\n");
    return 0;
}
