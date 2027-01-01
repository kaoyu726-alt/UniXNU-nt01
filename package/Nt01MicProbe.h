/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* NT01 WCD939x TX qualification. No built-in power, MMIO or capture backend. */
#ifndef NT01_MIC_PROBE_H
#define NT01_MIC_PROBE_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    NT01_MIC_RAIL_COUNT = 3,
    NT01_MIC_LPI_PIN_COUNT = 4,
    NT01_MIC_SWR_HW_VERSION = 0x0000,
    NT01_MIC_SWR_STATUS = 0x1090,
    NT01_MIC_SWR_ID1_BASE = 0x530,
    NT01_MIC_SWR_ID2_BASE = 0x534,
    NT01_MIC_SWR_ID_STRIDE = 8,
    NT01_MIC_SWR_LAST_DEV_NUM = 11,
};

typedef enum {
    Nt01MicRailL15B = 0,
    Nt01MicRailL3C,
    Nt01MicRailBOB1,
    Nt01MicResetReleased = NT01_MIC_RAIL_COUNT,
    Nt01MicLpassClocks,
    Nt01MicTxPads,
    Nt01MicVaTxMacros,
    Nt01MicVaSwrMaster,
    Nt01MicStepCount,
} Nt01MicProbeStep;

typedef struct {
    const char *resource;  /* Name in the stock regulator node, not a resolved CMD DB key. */
    uint32_t microvolts;
} Nt01MicRail;

typedef struct {
    Nt01MicRail rails[NT01_MIC_RAIL_COUNT];
    uint32_t lpi_pinctrl_pa;
    uint32_t va_macro_pa;
    uint32_t tx_macro_pa;
    uint32_t va_swr_pa;
    uint64_t tx_adr;  /* Two stock DT cells in Qualcomm enumerator word order. */
    uint16_t micbias1_mv;
    uint8_t va_swr_master_id;
    uint8_t reset_gpio;
    uint8_t reset_drive_ma;
    uint8_t reset_active_low;
    uint8_t lpi_pins[NT01_MIC_LPI_PIN_COUNT];  /* CLK, DATA0, DATA1, DATA2 */
    uint8_t lpi_function;
    uint8_t lpi_drive_ma;
    uint8_t lpi_slew_rate;
    uint8_t lpi_bus_hold_mask;  /* Bit by array index; clock has no pull. */
} Nt01MicBoard;

extern const Nt01MicBoard nt01_mic_board;

typedef enum {
    Nt01MicClaimed = 0,
    Nt01MicRefused,  /* No state to undo. */
    Nt01MicPartial,  /* Failed, but this step must still be released. */
} Nt01MicClaim;

typedef enum {
    Nt01MicProbeOk = 0,
    Nt01MicProbeInvalid = -1,
    Nt01MicProbeBusy = -2,
    Nt01MicProbeAcquireFailed = -3,
    Nt01MicProbeReadFailed = -4,
    Nt01MicProbeUnstable = -5,
    Nt01MicProbeNotFound = -6,
    Nt01MicProbeAmbiguous = -7,
    Nt01MicProbeReleaseFailed = -8,
    Nt01MicProbeWrongMasterVersion = -9,
} Nt01MicProbeResult;

typedef struct {
    void *ctx;
    Nt01MicClaim (*claim)(void *ctx, Nt01MicProbeStep step, const Nt01MicBoard *board);
    int (*release)(void *ctx, Nt01MicProbeStep step); /* 0: restored, nonzero: retry needed */
    int (*read32)(void *ctx, uint32_t offset, uint32_t *value); /* 0: read from VA SWR master */
} Nt01MicProbeOps;

/* Snapshot can be kept as evidence after the session closes; its device
 * number cannot be used for further bus I/O without a new qualification. */
typedef struct {
    uint64_t confirmed_adr;  /* Enumerator word order; nonzero only after exact TX match. */
    uint32_t hw_version;
    uint32_t initial_slave_status;
    uint32_t last_slave_status;
    uint8_t device_num;
} Nt01MicSwrSnapshot;

/* Zero-init before first use. Caller serializes open/close and other codec users.
 * The backend must arbitrate shared rails/clocks and save prior state before writes:
 * release drops only this client's claims, never a global shared vote. Any partial
 * claim must be releasable, and a failed release must be retryable. No reset
 * timing, PRM clock IDs, or live MMIO mapping are inferred by this layer. */
typedef struct {
    Nt01MicProbeOps ops;
    Nt01MicProbeResult start_error;
    Nt01MicProbeStep failed_step;  /* StepCount if no failure or enumeration failed. */
    Nt01MicSwrSnapshot snapshot;
    uint8_t held_steps;
    uint8_t device_num;  /* Nonzero only after a successful open until close starts. */
} Nt01MicProbe;

/* Read-only scan of the mapped, powered VA master while all lease dependencies
 * are held. Verify the v2 register map before reading status or enumerator slots.
 * No sleep or implicit retry; snapshot device_num is zero on failure. */
Nt01MicProbeResult nt01_mic_probe_read_tx(const Nt01MicProbeOps *ops, Nt01MicSwrSnapshot *snapshot);

/* Open the qualification session without enabling any mic bias, ADC or DMA.
 * Failure usually unwinds the prefix. ReleaseFailed retains the blocked step and
 * its dependencies, with start_error holding the original failure. Retry close. */
Nt01MicProbeResult nt01_mic_probe_open(Nt01MicProbe *probe, const Nt01MicProbeOps *ops);
Nt01MicProbeResult nt01_mic_probe_close(Nt01MicProbe *probe);
/* Qualify and release without retaining an active device. Success means the
 * snapshot matched and the backend confirmed release of every acquired step. */
Nt01MicProbeResult nt01_mic_probe_run_once(Nt01MicProbe *probe, const Nt01MicProbeOps *ops);

#ifdef __cplusplus
}
#endif

#endif
