/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* NT01 VA SoundWire passive census. Only reads; no operation starts the link. */
#ifndef NT01_SWR_PASSIVE_H
#define NT01_SWR_PASSIVE_H

#include "Nt01MicProbe.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    Nt01SwrGpio107 = 0,
    Nt01SwrVaMacro,
    Nt01SwrTxMacro,
    Nt01SwrMaster,
    Nt01SwrWindowCount,
} Nt01SwrWindow;

enum {
    NT01_SWR_GPIO_CFG = 0x00u,
    NT01_SWR_GPIO_IO = 0x04u,
    NT01_SWR_MACRO_CTL = 0x08u,
    NT01_SWR_COMP_CFG = 0x04u,
    NT01_SWR_MANAGER_EE = 0x18u,
    NT01_SWR_CPU1_LINK = 0x5064u,
};

typedef enum {
    Nt01SwrPassiveOk = 0,
    Nt01SwrPassiveInvalid = -31,
    Nt01SwrPassiveIoFailed = -32,
    Nt01SwrPassiveVaGated = -33,
    Nt01SwrPassiveWrongVersion = -34,
    Nt01SwrPassiveMasterDisabled = -35,
    Nt01SwrPassiveOtherOwner = -36,
    Nt01SwrPassiveLinkIdle = -37,
    Nt01SwrPassiveResetNotReleased = -38,
    Nt01SwrPassiveTxUnconfirmed = -39,
    Nt01SwrPassiveStateChanged = -40,
} Nt01SwrPassiveResult;

typedef enum {
    Nt01SwrFieldResetCfg = 0,
    Nt01SwrFieldResetLatch,
    Nt01SwrFieldVaControl,
    Nt01SwrFieldTxControl,
    Nt01SwrFieldVersion,
    Nt01SwrFieldConfig,
    Nt01SwrFieldOwner,
    Nt01SwrFieldLink,
    Nt01SwrFieldCount,
} Nt01SwrField;

typedef struct {
    uint32_t value[Nt01SwrFieldCount];
    uint32_t valid;  /* Bit for each actually read field. */
} Nt01SwrHostSnapshot;

typedef struct {
    Nt01SwrHostSnapshot before, after;
    Nt01MicSwrSnapshot tx;
    Nt01MicProbeResult tx_result;
    Nt01SwrPassiveResult gate;
    uint32_t io_offset;
    Nt01SwrWindow io_window;  /* WindowCount means no transport/read error. */
    uint8_t attempted_tx;
    uint8_t stable;  /* Only the sampled control fields, while the lease held. */
} Nt01SwrPassiveReport;

typedef struct {
    void *ctx;
    /* A read fails if the already-granted clock lease/connection epoch changes.
     * Backends must map read-only, use these windows only, and not emulate a
     * failed device transaction with zero. Return 0 only for a real read. */
    int (*read32)(void *ctx, Nt01SwrWindow window, uint32_t offset, uint32_t *value);
} Nt01SwrPassiveIo;

/* Non-diagnostic clients cannot use this as an arbitrary register reader. */
int nt01_swr_passive_allows(Nt01SwrWindow window, uint32_t offset);
/* Both before/after samples precede the caller's PRM release; this function
 * cannot verify physical voltages or clock shutdown. No runtime writes. */
Nt01SwrPassiveResult nt01_swr_passive_scan(const Nt01SwrPassiveIo *io, Nt01SwrPassiveReport *report);

#ifdef __cplusplus
}
#endif
#endif
