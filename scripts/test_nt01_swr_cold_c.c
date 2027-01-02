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
        case NT01_SWR_COLD_M_MCP_STATUS: *val = 0u; return 0;
        case NT01_SWR_COLD_M_MCP_SLV_STATUS:
            *val = m->force_no_slave ? 0u : m->slv_status;
            return 0;
        case NT01_SWR_COLD_M_V2_INTR_STATUS: *val = 0x2u; return 0;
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
        if (off == NT01_SWR_COLD_GPIO_CFG) { m->gpio_cfg = val; return 0; }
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
        case NT01_SWR_COLD_M_COMP_CFG: m->comp_cfg = val; return 0;
        case NT01_SWR_COLD_M_COMP_SW_RESET: return 0;
        case NT01_SWR_COLD_M_LINK_MANAGER_EE: m->link_mgr = val; return 0;
        case NT01_SWR_COLD_M_CMD_FIFO_CFG: m->cmd_fifo_cfg = val; return 0;
        case NT01_SWR_COLD_M_ENUMERATOR_CFG: m->enum_cfg = val; return 0;
        case NT01_SWR_COLD_M_MCP_FRAME_CTRL_BANK0: m->mcp_frame = val; return 0;
        case NT01_SWR_COLD_M_MCP_CFG: m->mcp_cfg = val; return 0;
        case NT01_SWR_COLD_M_V2_INTR_CPU_EN:
            m->intr_cpu_en = val;
            if (val != 0u) m->irq_enabled_ever = 1;
            return 0;
        case NT01_SWR_COLD_M_V2_INTR_CLEAR: return 0;
        case NT01_SWR_COLD_M_V2_CLK_CTRL: m->clk_ctrl = val; return 0;
        default: return -1;
        }
    }
    return -1;
}

static void mock_delay(void *ctx, uint32_t us) { (void)ctx; (void)us; }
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

    printf("PASS test_nt01_swr_cold_c (6 scenarios)\n");
    return 0;
}
