/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "Nt01SwrPassive.h"

enum {
    MacroGateMask = 3u, /* SWR reset (bit 1), interface enable (bit 0). */
    MacroGateOn = 1u,
    GpioModeMask = 0xfu << 2,
    GpioOutput = 1u << 9,
    GpioLatchHigh = 1u << 1,
    MasterEnabled = 1u,
    MasterCpu1 = 1u,
    MasterLinkActive = 1u,
};

typedef struct {
    const Nt01SwrPassiveIo *io;
    Nt01SwrPassiveReport *report;
} Scan;

int nt01_swr_passive_allows(Nt01SwrWindow window, uint32_t offset)
{
    switch (window) {
    case Nt01SwrGpio107:
        return offset == NT01_SWR_GPIO_CFG || offset == NT01_SWR_GPIO_IO;
    case Nt01SwrVaMacro:
    case Nt01SwrTxMacro:
        return offset == NT01_SWR_MACRO_CTL;
    case Nt01SwrMaster:
        if (offset == NT01_MIC_SWR_HW_VERSION || offset == NT01_SWR_COMP_CFG ||
            offset == NT01_SWR_MANAGER_EE || offset == NT01_SWR_CPU1_LINK ||
            offset == NT01_MIC_SWR_STATUS) return 1;
        if (offset < NT01_MIC_SWR_ID1_BASE + NT01_MIC_SWR_ID_STRIDE ||
            offset > NT01_MIC_SWR_ID2_BASE + NT01_MIC_SWR_LAST_DEV_NUM * NT01_MIC_SWR_ID_STRIDE)
            return 0;
        return (offset & 3u) == 0u;
    default:
        return 0;
    }
}

static int rd(Scan *s, Nt01SwrWindow w, uint32_t off, uint32_t *val)
{
    if (!nt01_swr_passive_allows(w, off) || s->io->read32(s->io->ctx, w, off, val)) {
        if (s->report->io_window == Nt01SwrWindowCount) {
            s->report->io_window = w;
            s->report->io_offset = off;
        }
        return -1;
    }
    return 0;
}

static int field(Scan *s, Nt01SwrHostSnapshot *p, Nt01SwrField f, Nt01SwrWindow w, uint32_t off)
{
    if (rd(s, w, off, &p->value[f])) return -1;
    p->valid |= 1u << (unsigned)f;
    return 0;
}

static int read_master_guard(Scan *s, uint32_t offset, uint32_t *val)
{
    uint32_t gate;
    if (rd(s, Nt01SwrVaMacro, NT01_SWR_MACRO_CTL, &gate) ||
        (gate & MacroGateMask) != MacroGateOn) return -1;
    return rd(s, Nt01SwrMaster, offset, val);
}

static int master_field(Scan *s, Nt01SwrHostSnapshot *p, Nt01SwrField f, uint32_t off)
{
    if (read_master_guard(s, off, &p->value[f])) return -1;
    p->valid |= 1u << (unsigned)f;
    return 0;
}

static Nt01SwrPassiveResult observe(Scan *s, Nt01SwrHostSnapshot *p)
{
    if (field(s, p, Nt01SwrFieldResetCfg, Nt01SwrGpio107, NT01_SWR_GPIO_CFG) ||
        field(s, p, Nt01SwrFieldResetLatch, Nt01SwrGpio107, NT01_SWR_GPIO_IO) ||
        field(s, p, Nt01SwrFieldVaControl, Nt01SwrVaMacro, NT01_SWR_MACRO_CTL) ||
        field(s, p, Nt01SwrFieldTxControl, Nt01SwrTxMacro, NT01_SWR_MACRO_CTL))
        return Nt01SwrPassiveIoFailed;
    /* Compare only the GPIO output latch. The input sample is not a stored
     * control bit and this does not claim the physical voltage is measured. */
    p->value[Nt01SwrFieldResetLatch] &= GpioLatchHigh;

    /* Stock points the master at the VA macro. Reading an unclocked SWR
     * window is forbidden, even with successful PRM votes. */
    if ((p->value[Nt01SwrFieldVaControl] & MacroGateMask) != MacroGateOn)
        return Nt01SwrPassiveVaGated;
    if (master_field(s, p, Nt01SwrFieldVersion, NT01_MIC_SWR_HW_VERSION)) return Nt01SwrPassiveIoFailed;
    if ((p->value[Nt01SwrFieldVersion] >> 24u) != 2u) return Nt01SwrPassiveWrongVersion;
    if (master_field(s, p, Nt01SwrFieldConfig, NT01_SWR_COMP_CFG)) return Nt01SwrPassiveIoFailed;
    if (!(p->value[Nt01SwrFieldConfig] & MasterEnabled)) return Nt01SwrPassiveMasterDisabled;
    if (master_field(s, p, Nt01SwrFieldOwner, NT01_SWR_MANAGER_EE)) return Nt01SwrPassiveIoFailed;
    if (p->value[Nt01SwrFieldOwner] != MasterCpu1) return Nt01SwrPassiveOtherOwner;
    if (master_field(s, p, Nt01SwrFieldLink, NT01_SWR_CPU1_LINK)) return Nt01SwrPassiveIoFailed;
    p->value[Nt01SwrFieldLink] &= MasterLinkActive;
    if (!p->value[Nt01SwrFieldLink]) return Nt01SwrPassiveLinkIdle;
    if ((p->value[Nt01SwrFieldResetCfg] & (GpioModeMask | GpioOutput)) != GpioOutput ||
        !p->value[Nt01SwrFieldResetLatch]) return Nt01SwrPassiveResetNotReleased;
    return Nt01SwrPassiveOk;
}

static int read_enum(void *ctx, uint32_t offset, uint32_t *value)
{
    Scan *s = ctx;
    uint32_t link, owner;
    if (read_master_guard(s, NT01_SWR_MANAGER_EE, &owner) || owner != MasterCpu1 ||
        read_master_guard(s, NT01_SWR_CPU1_LINK, &link) || !(link & MasterLinkActive))
        return -1;
    return read_master_guard(s, offset, value);
}

Nt01SwrPassiveResult nt01_swr_passive_scan(const Nt01SwrPassiveIo *io, Nt01SwrPassiveReport *report)
{
    if (!report) return Nt01SwrPassiveInvalid;
    *report = (Nt01SwrPassiveReport){ .tx_result = Nt01MicProbeInvalid,
                                    .io_window = Nt01SwrWindowCount };
    if (!io || !io->read32) return Nt01SwrPassiveInvalid;
    Scan scan = { io, report };
    report->gate = observe(&scan, &report->before);
    if (report->gate == Nt01SwrPassiveIoFailed) return report->gate;
    if (report->gate == Nt01SwrPassiveOk) {
        const Nt01MicProbeOps ops = { .ctx = &scan, .read32 = read_enum };
        report->attempted_tx = 1u;
        report->tx_result = nt01_mic_probe_read_tx(&ops, &report->tx);
    }

    const Nt01SwrPassiveResult final = observe(&scan, &report->after);
    if (final == Nt01SwrPassiveIoFailed) return final;
    if (final != report->gate || report->before.valid != report->after.valid)
        return Nt01SwrPassiveStateChanged;
    for (unsigned i = 0; i < Nt01SwrFieldCount; ++i) {
        if ((report->before.valid & (1u << i)) && report->before.value[i] != report->after.value[i])
            return Nt01SwrPassiveStateChanged;
    }
    report->stable = 1u;
    if (final != Nt01SwrPassiveOk) return final;
    if (report->tx.hw_version && report->tx.hw_version != report->before.value[Nt01SwrFieldVersion])
        return Nt01SwrPassiveStateChanged;
    if (report->tx_result == Nt01MicProbeReadFailed) return Nt01SwrPassiveIoFailed;
    return report->tx_result == Nt01MicProbeOk ? Nt01SwrPassiveOk : Nt01SwrPassiveTxUnconfirmed;
}
