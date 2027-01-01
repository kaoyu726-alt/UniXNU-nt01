/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "Nt01MicProbe.h"

/* Stock NT01 DTBO[16], SoC <577 131072>: WCD939x power/reset in fragments
 * 53/55, SoundWire TX pinctrl in fragment 52. Buck/RX/TX share L15B. */
const Nt01MicBoard nt01_mic_board = {
    .rails = {
        [Nt01MicRailL15B] = { "ldob15", 1800000u },
        [Nt01MicRailL3C] = { "ldoc3", 1200000u },
        [Nt01MicRailBOB1] = { "bobb1", 3296000u },
    },
    .lpi_pinctrl_pa = 0x06e80000u,
    .va_macro_pa = 0x06d44000u,
    .tx_macro_pa = 0x06ae0000u,
    .va_swr_pa = 0x06d30000u,
    .tx_adr = UINT64_C(0x000e01170223),
    .micbias1_mv = 2500u,
    .va_swr_master_id = 3u,
    .reset_gpio = 107u,
    .reset_drive_ma = 16u,
    .reset_active_low = 1u,
    .lpi_pins = { 0u, 1u, 2u, 14u },
    .lpi_function = 1u,
    .lpi_drive_ma = 4u,
    .lpi_slew_rate = 1u,
    .lpi_bus_hold_mask = 0xeu,
};

enum {
    SwrAttached = 1u,
    SwrReserved = 3u,
    SwrStatusMask = (1u << (2u * (NT01_MIC_SWR_LAST_DEV_NUM + 1u))) - 1u,
};

static int read_adr(const Nt01MicProbeOps *ops, unsigned num, uint64_t *adr)
{
    uint32_t low, high;
    const uint32_t stride = num * NT01_MIC_SWR_ID_STRIDE;
    if (ops->read32(ops->ctx, NT01_MIC_SWR_ID1_BASE + stride, &low) ||
        ops->read32(ops->ctx, NT01_MIC_SWR_ID2_BASE + stride, &high)) return -1;
    /* Compare in Qualcomm enumerator order, not MIPI's big-endian wire order.
     * ID1 carries bytes 0..3; only the low half of ID2 carries bytes 4..5.
     * Read layout: Linux drivers/soundwire/qcom.c, Qualcomm enumerator registers. */
    *adr = ((uint64_t)(high & 0xffffu) << 32u) | low;
    return 0;
}

static int read_status(const Nt01MicProbeOps *ops, Nt01MicSwrSnapshot *snapshot)
{
    uint32_t val;
    if (ops->read32(ops->ctx, NT01_MIC_SWR_STATUS, &val)) return -1;
    snapshot->last_slave_status = val;
    return 0;
}

Nt01MicProbeResult nt01_mic_probe_read_tx(const Nt01MicProbeOps *ops, Nt01MicSwrSnapshot *snapshot)
{
    if (!snapshot) return Nt01MicProbeInvalid;
    *snapshot = (Nt01MicSwrSnapshot){ 0 };
    if (!ops || !ops->read32) return Nt01MicProbeInvalid;

    uint32_t version;
    if (ops->read32(ops->ctx, NT01_MIC_SWR_HW_VERSION, &version)) return Nt01MicProbeReadFailed;
    snapshot->hw_version = version;
    /* Linux SM8650 declares v2 at this base; the sibling port uses v2 too.
     * qcom,swr_master_id is a vendor logical instance, not COMP_MASTER_ID. */
    if ((version >> 24u) != 2u) return Nt01MicProbeWrongMasterVersion;
    if (read_status(ops, snapshot)) return Nt01MicProbeReadFailed;
    const uint32_t start = snapshot->initial_slave_status = snapshot->last_slave_status;
    if (start & 3u) return Nt01MicProbeUnstable;  /* address 0 is still enumerating */

    unsigned match = 0, match_status = 0, matches = 0;
    for (unsigned num = 1; num <= NT01_MIC_SWR_LAST_DEV_NUM; ++num) {
        const unsigned status = (start >> (2u * num)) & 3u;
        if (!status) continue;  /* retained ID words for detached slots are not evidence */
        if (status == SwrReserved) return Nt01MicProbeUnstable;

        uint64_t adr;
        if (read_adr(ops, num, &adr)) return Nt01MicProbeReadFailed;
        if (!adr || adr == UINT64_C(0xffffffffffff)) return Nt01MicProbeUnstable;
        if (adr == nt01_mic_board.tx_adr) {
            match = num;
            match_status = status;
            ++matches;
        }
    }
    if (read_status(ops, snapshot)) return Nt01MicProbeReadFailed;
    if ((start ^ snapshot->last_slave_status) & SwrStatusMask) return Nt01MicProbeUnstable;
    if (matches > 1u) return Nt01MicProbeAmbiguous;
    if (!match) return Nt01MicProbeNotFound;
    if (match_status != SwrAttached) return Nt01MicProbeUnstable;

    uint64_t confirm;
    if (read_adr(ops, match, &confirm) || read_status(ops, snapshot))
        return Nt01MicProbeReadFailed;
    if (confirm != nt01_mic_board.tx_adr || ((start ^ snapshot->last_slave_status) & SwrStatusMask))
        return Nt01MicProbeUnstable;

    snapshot->confirmed_adr = confirm;
    snapshot->device_num = (uint8_t)match;
    return Nt01MicProbeOk;
}

Nt01MicProbeResult nt01_mic_probe_close(Nt01MicProbe *probe)
{
    if (!probe || probe->held_steps > Nt01MicStepCount ||
        (probe->held_steps && !probe->ops.release)) return Nt01MicProbeInvalid;
    probe->device_num = 0;
    while (probe->held_steps) {
        const Nt01MicProbeStep step = (Nt01MicProbeStep)(probe->held_steps - 1u);
        /* Keep dependencies alive if this step could not be restored. */
        if (probe->ops.release(probe->ops.ctx, step)) return Nt01MicProbeReleaseFailed;
        --probe->held_steps;
    }
    probe->ops = (Nt01MicProbeOps){ 0 };
    return Nt01MicProbeOk;
}

Nt01MicProbeResult nt01_mic_probe_open(Nt01MicProbe *probe, const Nt01MicProbeOps *ops)
{
    if (!probe || !ops || !ops->claim || !ops->release || !ops->read32)
        return Nt01MicProbeInvalid;
    if (probe->held_steps) return Nt01MicProbeBusy;

    probe->ops = *ops;
    probe->snapshot = (Nt01MicSwrSnapshot){ 0 };
    probe->device_num = 0;
    probe->failed_step = Nt01MicStepCount;
    while (probe->held_steps < Nt01MicStepCount) {
        const Nt01MicProbeStep step = (Nt01MicProbeStep)probe->held_steps;
        const Nt01MicClaim claim = probe->ops.claim(probe->ops.ctx, step, &nt01_mic_board);
        if (claim != Nt01MicRefused) ++probe->held_steps;
        if (claim != Nt01MicClaimed) {
            probe->failed_step = step;
            probe->start_error = Nt01MicProbeAcquireFailed;
            goto unwind;
        }
    }

    probe->start_error = nt01_mic_probe_read_tx(&probe->ops, &probe->snapshot);
    if (probe->start_error == Nt01MicProbeOk) {
        probe->device_num = probe->snapshot.device_num;
        return Nt01MicProbeOk;
    }

unwind:
    if (nt01_mic_probe_close(probe) != Nt01MicProbeOk) return Nt01MicProbeReleaseFailed;
    return probe->start_error;
}

Nt01MicProbeResult nt01_mic_probe_run_once(Nt01MicProbe *probe, const Nt01MicProbeOps *ops)
{
    const Nt01MicProbeResult r = nt01_mic_probe_open(probe, ops);
    return r == Nt01MicProbeOk ? nt01_mic_probe_close(probe) : r;
}
