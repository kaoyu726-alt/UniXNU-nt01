// SPDX-License-Identifier: BSD-2-Clause-Patent
// NT01 M1 speaker audio driver:
//   - Quad AW882xx SmartPA on QUP I2C Hub SE3 (0x0098c000, GPIO70/71, SPI 467)
//     with NT01 factory ACF profiles and PID-aware status masks (never hard-rejects non-0x2113).
//   - Apps SMMU Stage-1 context-bank mapping (same proven scheme as Nt01WifiRuntime) at IOVA
//     0x90000000 for the 128 KiB ADSP period arena; strict SMR/bank conflict checks.
//   - Primary TDM GPIO126/129/127/128 (SCK/WS/DIN/DOUT) at TLMM func 1.
//   - AudioReach over GLINK "adsp_apps" (intent 512x20, open_now=0) on src_port 0x2001.
//   - Single-thread actor state machine: sysctls and IOUserClient only flip flags and wake.
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <string.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/task.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include "Nt01Hardware.h"
#include "Nt01GeniI2c.h"
#include "Nt01Aw882xx.h"
#include "Nt01AudioReach.h"
#include "Nt01Capture.h"
#include "Nt01Adsp.h"
#include "Nt01LpassPrm.h"
#include "Nt01SwrPassive.h"
#include "Nt01SwrCold.h"
#include "Nt01AudioAbi.h"

extern "C" {
void nt01_gcc_vote_lock(void);
void nt01_gcc_vote_unlock(void);
int nt01_audio_service_register(void);
extern volatile uint32_t nt01_wifi_stats[16];
volatile int32_t nt01_audio_stats[8] = {};
volatile int32_t nt01_audio_m1[32] = {};
}

namespace {

constexpr uint32_t kRate = NT01_AUDIO_RATE;
constexpr uint32_t kPeriodFrames = NT01_AUDIO_PERIOD_FRAMES;
constexpr uint32_t kTdmSlots = NT01_AUDIO_TDM_SLOTS;
constexpr uint32_t kTdmPeriodBytes = kPeriodFrames * kTdmSlots * 4u;  // 7680
constexpr uint32_t kSlotStride = 16384u;                              // 16 KiB per DMA slot
constexpr uint32_t kSlots = 8u;                                       // 8 * 16 KiB = 128 KiB
constexpr uint32_t kDmaBytes = kSlots * kSlotStride;                  // 131072
constexpr uint32_t kInFlight = 4u;
constexpr uint32_t kKeepMs = 5000u;
constexpr uint32_t kRingFrames = NT01_AUDIO_RING_FRAMES;
constexpr uint64_t kAudioIova = 0x90000000ULL;  // 2 MiB aligned, private context bank, outside Wi-Fi IOVA
constexpr uint16_t kAudioSids[3] = {0x1001u, 0x1081u, 0x1061u};
constexpr uint32_t kArRingCount = 64u;
constexpr uint32_t kTdmPins[] = {NT01_TDM_SCK_GPIO, NT01_TDM_WS_GPIO,
                                 NT01_TDM_DIN_GPIO, NT01_TDM_DOUT_GPIO};
constexpr unsigned kTdmPinCount = sizeof(kTdmPins) / sizeof(kTdmPins[0]);
constexpr uint32_t kTdmPinMux = (1u << 2u) | (3u << 6u);  // func 1, 8 mA, no pull
constexpr uint32_t tdmPinOffset(uint32_t pin) {
    return pin * 0x1000u - NT01_TDM_TLMM_OFFSET;
}
static_assert(tdmPinOffset(NT01_TDM_SCK_GPIO) <= NT01_TDM_TLMM_SIZE - 8u &&
              tdmPinOffset(NT01_TDM_WS_GPIO) <= NT01_TDM_TLMM_SIZE - 8u &&
              tdmPinOffset(NT01_TDM_DIN_GPIO) <= NT01_TDM_TLMM_SIZE - 8u &&
              tdmPinOffset(NT01_TDM_DOUT_GPIO) <= NT01_TDM_TLMM_SIZE - 8u,
              "Primary TDM GPIO_CFG and GPIO_IN/IO must fit in the TLMM map");
constexpr uint32_t kHubClkCfg = (2u << 4) | 1u;                       // 0x21 (400 kHz Hub)
constexpr uint32_t kHubSclCounters = (7u << 20) | (10u << 10) | 24u;  // 0x00702818

constexpr uint32_t kSmmuFaults = 0xc00001feu;
constexpr uint32_t kCbSctlr = 0x000u;
constexpr uint32_t kCbTcr2 = 0x010u;
constexpr uint32_t kCbTtbr0 = 0x020u;
constexpr uint32_t kCbTtbr1 = 0x028u;
constexpr uint32_t kCbTcr = 0x030u;
constexpr uint32_t kCbMair0 = 0x038u;
constexpr uint32_t kCbMair1 = 0x03cu;
constexpr uint32_t kCbFsr = 0x058u;
constexpr uint32_t kCbTlbiAsid = 0x610u;
constexpr uint32_t kCbTlbSync = 0x7f0u;
constexpr uint32_t kCbTlbStatus = 0x7f4u;

// 64-sample sine cycle (750 Hz at 48 kHz) for low-volume speaker bring-up/calibration tones.
const int16_t kSine[64] = {
    0, 3212, 6393, 9512, 12539, 15446, 18204, 20787, 23170, 25329, 27245, 28898, 30273, 31356, 32137, 32609,
    32767, 32609, 32137, 31356, 30273, 28898, 27245, 25329, 23170, 20787, 18204, 15446, 12539, 9512, 6393, 3212,
    0, -3212, -6393, -9512, -12539, -15446, -18204, -20787, -23170, -25329, -27245, -28898, -30273, -31356, -32137, -32609,
    -32767, -32609, -32137, -31356, -30273, -28898, -27245, -25329, -23170, -20787, -18204, -15446, -12539, -9512, -6393, -3212
};

struct MmioMap {
    IOMemoryMap *map;
    volatile uint32_t *va;
};

struct RxMsg {
    uint32_t length;
    uint64_t host;
    uint8_t data[NT01_AR_MAX_PACKET];
};

struct AudioState {
    MmioMap seMap, gcc17, gcc23, gccVote, tlmmI2c, tlmmTdm, smmu;
    Nt01GeniI2c i2c;
    uint32_t i2cReady;
    IOLock *i2cLock;
    IOLock *stateLock;

    // Shared user-memory buffers (held for driver lifetime).
    IOBufferMemoryDescriptor *ctlDesc, *outDesc, *inDesc;
    Nt01AudioControl *cb;
    int16_t *outRing, *inRing;
    uint64_t timerHz, ticksPerFrameQ32;

    // SMMU + DMA arena.
    IOBufferMemoryDescriptor *tablesDesc, *dmaDesc;
    uint8_t *dmaVa;
    IOBufferMemoryDescriptor *captureDesc;
    uint8_t *captureVa;
    uint32_t smmuOk, smmuBank, smmuPages, smmuMask, smmuSlots[3], smmuStageErr;
    uint64_t dspAddr;

    // Amplifier state.
    uint16_t chipIds[4], sysst[4], sysint[4];
    uint32_t foundMask, cfgMask, activeMask, pllMaskBits, poweredMask, i2cErrors, lastI2cErrStatus, ampInitFailMask;

    // ADSP GLINK / GPR.
    Nt01AdspChannel *chan;
    volatile uint32_t chanUp;
    uint32_t nextToken, handle, spfReady;
    uint32_t graphsOpen, graphsRunning, running, dmaLatched, idleSilence;
    uint64_t nextSeqId, readFrame;
    uint32_t inFlight, sentPeriods, donePeriods, writeStatusErr, lastGprStatus, lastGprOpcode, lastCmdFailStep;
    uint64_t tdmLaneCfgDiag; // upper 32: phase, lower 32: DSP or host status
    uint32_t underruns, resyncs, dmaStalls, unmatchedRx, tonePhase;
    uint32_t slotBusy[kSlots];
    uint32_t slotToken[kSlots];
    uint64_t lastProgressMs, lastStatusMs, idleSinceMs, lastRetryMs, lastOutWriteChangeMs, lastOutWrittenSeen, outputStartMs;
    uint64_t lastDonePeriods;
    uint32_t graphFailCount, pendingAnchorSet, bufsPrepared;
    uint32_t tdmPinCfg[kTdmPinCount], tdmPinOnes[kTdmPinCount], tdmPinSamples;
    uint32_t tdmPinEdges[kTdmPinCount], tdmPinTicks[kTdmPinCount];
    uint32_t tdmIdleOnes[kTdmPinCount], tdmIdleEdges[kTdmPinCount];
    uint32_t tdmApplied;  // lane_mask | (sync_mode << 8) | (data_delay << 16); 0 when closed
    uint64_t pendingAnchor, spfNextRetryMs;

    // Control flags (written only via __atomic from sysctls / UserClient).
    volatile uint32_t wantOutput, wantReprobe, gainPct, slotRightMask, toneSel, forceInit, keepAlive;

    // RX queue (protected by stateLock).
    RxMsg rxRing[kArRingCount];
    uint32_t rxHead, rxCount;
};

AudioState g;
volatile uint32_t gAudioMode = 0u;
volatile uint32_t gSysctlRegistered = 0u;
struct sysctl_oid gDiagOid, gGainOid, gToneOid, gRmaskOid, gForceOid, gReprobeOid, gKeepOid;
struct sysctl_oid gLaneMaskOid, gSyncModeOid, gDataDelayOid;
volatile uint32_t gTdmLaneMask = NT01_AR_TDM_DEFAULT_LANE_MASK;
volatile uint32_t gTdmSyncMode = NT01_AR_TDM_DEFAULT_SYNC_MODE;
volatile uint32_t gTdmDataDelay = NT01_AR_TDM_DEFAULT_DATA_DELAY;

// Separate APPS route and mailbox: PRM replies never enter the speaker RX ring.
constexpr uint32_t kPrmPort = 0x2002u;
constexpr uint32_t kPrmTimeoutMs = 300u;
static_assert(kPrmPort != NT01_AR_PORT && NT01_PRM_MAX_REQUEST <= NT01_ADSP_MAX_MESSAGE,
              "PRM has an independent source port and fits one GLINK message");
struct PrmReport {
    uint64_t epoch;
    uint32_t token, pending, firmware;
    uint32_t held;
    int result, acquire, release;
};
struct PrmDiagnostic {
    Nt01PrmLease lease;       // audio worker only
    uint64_t epoch;           // fixed for the current lease, audio worker only
    volatile uint32_t command; // see diagnostic request states below
    Nt01PrmRequest match;     // mailbox below, protected by audio stateLock
    uint64_t matchEpoch;
    uint32_t replyBytes;
    uint8_t reply[NT01_PRM_MAX_REPLY];
    PrmReport report;
};
PrmDiagnostic gPrm;
struct sysctl_oid gPrmTestOid, gPrmDiagOid, gSwrTestOid, gSwrDiagOid, gSwrColdTestOid, gSwrColdDiagOid;
enum : uint32_t {
    kDiagClocks = 1u, kDiagRelease = 2u, kDiagSwr = 3u, kDiagInProgress = 4u, kDiagSwrCold = 5u, kDiagSwrId = 6u,
    kDiagCapture3 = 7u, kDiagCapture4 = 8u, kDiagCaptureClock3 = 9u, kDiagCaptureClock4 = 10u,
    kDiagCaptureTxProbe = 11u, kDiagCaptureAmic1 = 12u,
};
struct PassiveSwrReport {
    uint32_t run, scanned;
    int prmRc;
    Nt01SwrPassiveResult scanRc;
    Nt01SwrPassiveReport detail;
};
struct ColdSwrReport {
    uint32_t run, scanned;
    int prmRc;
    Nt01SwrColdResult scanRc;
    Nt01SwrColdReport detail;
};
// Private diagnostic snapshots published under stateLock, after MMIO unmaps and PRM release.
PassiveSwrReport gSwrReport;
ColdSwrReport gSwrColdReport;

void setStage(int32_t s) { __atomic_store_n(&nt01_audio_stats[0], s, __ATOMIC_RELEASE); }

uint64_t nowMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

void wakeWorker() {
    if (!g.stateLock) return;
    IOLockLock(g.stateLock);
    IOLockWakeup(g.stateLock, &g.rxCount, false);
    IOLockUnlock(g.stateLock);
}

void sleepSliceMs(uint32_t ms) {
    if (!g.stateLock) { IOSleep(ms); return; }
    uint64_t deadline = 0;
    clock_interval_to_deadline(ms ? ms : 1u, kMillisecondScale, &deadline);
    IOLockLock(g.stateLock);
    (void)IOLockSleepDeadline(g.stateLock, &g.rxCount, deadline, THREAD_UNINT);
    IOLockUnlock(g.stateLock);
}

void cleanDcache(const void *p, uint32_t len) {
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uint32_t line = 4u << ((ctr >> 16) & 15u);
    const uintptr_t base = reinterpret_cast<uintptr_t>(p);
    for (uintptr_t a = base & ~(uintptr_t)(line - 1u); a < base + len; a += line) {
        __asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

bool mapMmio(MmioMap &m, uint64_t phys, uint64_t bytes) {
    if (m.va) return true;
    IODeviceMemory *mem = IODeviceMemory::withRange(phys, bytes);
    m.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    m.va = m.map ? reinterpret_cast<volatile uint32_t *>(m.map->getVirtualAddress()) : nullptr;
    return m.va != nullptr;
}

inline uint32_t rd32(volatile uint32_t *base, uint32_t off) { return base[off / 4u]; }
inline void wr32(volatile uint32_t *base, uint32_t off, uint32_t v) {
    base[off / 4u] = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

uint32_t geniIoRead(void *ctx, uint32_t reg) {
    return rd32(reinterpret_cast<MmioMap *>(ctx)->va, reg);
}
void geniIoWrite(void *ctx, uint32_t reg, uint32_t val) {
    MmioMap *m = static_cast<MmioMap *>(ctx);
    if (reg == NT01_GENI_SE_IRQ_EN) val &= ~NT01_GENI_SE_M_IRQ_EN;  // poll only: never assert SPI 467
    wr32(m->va, reg, val);
}

bool setupI2c0Hub() {
    if (g.i2cReady) return true;
    if (!mapMmio(g.gcc17, NT01_GCC_BASE + 0x17000ULL, 0x1000ULL) ||
        !mapMmio(g.gcc23, NT01_GCC_BASE + 0x23000ULL, 0x1000ULL) ||
        !mapMmio(g.gccVote, NT01_GCC_BASE + 0x52000ULL, 0x1000ULL) ||
        !mapMmio(g.tlmmI2c, NT01_TLMM_BASE + uint64_t(NT01_I2C0_SDA_GPIO) * 0x1000ULL, 0x2000ULL)) {
        return false;
    }

    // Vote S_AHB (bit7), CORE (bit8), S3 (bit13) in GCC 0x52008; keep votes held while driver owns bus.
    const uint32_t voteOff = NT01_GCC_I2CHUB_VOTE0_OFF & 0xfffu;
    nt01_gcc_vote_lock();
    const uint32_t v0 = rd32(g.gccVote.va, voteOff);
    if (v0 == UINT32_MAX) {
        nt01_gcc_vote_unlock();
        return false;
    }
    const uint32_t add = NT01_GCC_I2CHUB_SE3_VOTE_MASK & ~v0;
    if (add) wr32(g.gccVote.va, voteOff, v0 | add);
    nt01_gcc_vote_unlock();

    // RCG 0x1705c -> 19.2 MHz BI_TCXO.
    const uint32_t rcgOff = NT01_GCC_I2CHUB_SE3_RCG & 0xfffu;
    wr32(g.gcc17.va, rcgOff + 4u, 0u);
    wr32(g.gcc17.va, rcgOff, rd32(g.gcc17.va, rcgOff) | 1u);
    for (unsigned i = 0u; i < 1000u && (rd32(g.gcc17.va, rcgOff) & 1u); ++i) IODelay(5);

    bool clocked = false;
    for (unsigned i = 0u; i < 200u; ++i) {
        const uint32_t sahb = rd32(g.gcc23.va, NT01_GCC_I2CHUB_CBCR_SAHB & 0xfffu);
        const uint32_t core = rd32(g.gcc23.va, NT01_GCC_I2CHUB_CBCR_CORE & 0xfffu);
        const uint32_t s3   = rd32(g.gcc17.va, NT01_GCC_I2CHUB_SE3_CBCR & 0xfffu);
        const bool sahbOk = sahb != UINT32_MAX && (!(sahb >> 31) || (sahb & 2u));
        const bool coreOk = core != UINT32_MAX && !(core >> 31);
        const bool s3Ok   = s3 != UINT32_MAX && !(s3 >> 31);
        if (sahbOk && coreOk && s3Ok) { clocked = true; break; }
        IODelay(40);
    }
    if (!clocked) return false;

    // SDA GPIO70 / SCL GPIO71 mux check (func 1 = i2chub0_se3); leave DT-muxed pins untouched.
    const uint32_t sdaCfg = rd32(g.tlmmI2c.va, 0u);
    const uint32_t sclCfg = rd32(g.tlmmI2c.va, 0x1000u);
    if (sdaCfg == UINT32_MAX || sclCfg == UINT32_MAX) return false;
    if (((sdaCfg >> 2u) & 0xfu) == 0u) wr32(g.tlmmI2c.va, 0u, (1u << 2u) | 3u);
    if (((sclCfg >> 2u) & 0xfu) == 0u) wr32(g.tlmmI2c.va, 0x1000u, (1u << 2u) | 3u);

    if (!mapMmio(g.seMap, NT01_I2C0_BASE, 0x4000ULL)) return false;
    volatile uint32_t *se = g.seMap.va;
    const uint32_t fw = rd32(se, NT01_GENI_FW_REVISION);
    if (((fw >> 8u) & 0xffu) != NT01_GENI_PROTO_I2C) return false;
    if (rd32(se, NT01_GENI_IF_DISABLE) & 1u) wr32(se, NT01_GENI_IF_DISABLE, 0u);

    // QUP I2C Hub RTL SE initialization.
    wr32(se, NT01_GENI_SE_IRQ_EN, rd32(se, NT01_GENI_SE_IRQ_EN) & ~NT01_GENI_SE_M_IRQ_EN);
    wr32(se, 0x28u, rd32(se, 0x28u) | 0x7fu);    // GENI_CGC_CTRL
    wr32(se, 0xe30u, rd32(se, 0xe30u) | 0xfu);   // SE_DMA_GENERAL_CFG
    wr32(se, 0x24u, 0x7fu);                      // GENI_OUTPUT_CTRL
    wr32(se, 0x20u, 1u);                         // GENI_FORCE_DEFAULT_REG
    wr32(se, 0xe18u, 0u);                        // SE_GSI_EVENT_EN
    wr32(se, NT01_GENI_CLK_CFG, kHubClkCfg);
    wr32(se, NT01_GENI_SCL_COUNTERS, kHubSclCounters);

    const Nt01GeniIo io = {geniIoRead, geniIoWrite, &g.seMap};
    uint32_t cfg = 0u;
    if (nt01_geni_i2c_prepare(&g.i2c, &io, 0x34u, &cfg) != 0) {
        nt01_audio_stats[1] = static_cast<int32_t>(cfg);
        return false;
    }
    nt01_audio_stats[1] = static_cast<int32_t>(cfg);
    g.i2cReady = 1u;
    return true;
}

int i2cPollFinish() {
    int res = Nt01GeniPending;
    for (unsigned phase = 0u; phase < 3u && res == Nt01GeniPending; ++phase) {
        for (unsigned spin = 0u; spin < 200u && res == Nt01GeniPending; ++spin) {
            const uint32_t st = rd32(g.seMap.va, NT01_GENI_M_IRQ_STATUS);
            if (st) {
                wr32(g.seMap.va, NT01_GENI_M_IRQ_CLEAR, st);
                res = nt01_geni_i2c_event(&g.i2c, st);
            }
            if (res == Nt01GeniPending) IODelay(20);
        }
        if (res == Nt01GeniPending) res = nt01_geni_i2c_timeout(&g.i2c);
    }
    if (res != Nt01GeniDone) {
        if (res != Nt01GeniFailed) {
            g.lastI2cErrStatus = rd32(g.seMap.va, NT01_GENI_M_IRQ_STATUS);
            nt01_geni_i2c_timeout(&g.i2c);
        } else {
            g.lastI2cErrStatus = g.i2c.error_status;
        }
        nt01_geni_i2c_reset_state(&g.i2c);
        g.i2cErrors++;
        return res == Nt01GeniFailed ? -2 : -3;
    }
    return 0;
}

int rawRead16(uint8_t addr, uint8_t reg, uint16_t *out) {
    if (!g.i2cReady || !out || !g.i2cLock) return -1;
    IOLockLock(g.i2cLock);
    if (rd32(g.seMap.va, NT01_GENI_STATUS) & 0x1001u) {
        IOLockUnlock(g.i2cLock);
        return -4;
    }
    g.i2c.address = addr;
    int rc = -1;
    if (nt01_geni_i2c_start_read_n(&g.i2c, reg, 2u) == 0) {
        rc = i2cPollFinish();
        if (rc == 0) {
            const uint8_t hi = static_cast<uint8_t>(g.i2c.rx & 0xffu);
            const uint8_t lo = static_cast<uint8_t>((g.i2c.rx >> 8u) & 0xffu);
            *out = static_cast<uint16_t>((static_cast<uint16_t>(hi) << 8u) | lo);
        }
    }
    IOLockUnlock(g.i2cLock);
    return rc;
}

int rawWrite16(uint8_t addr, uint8_t reg, uint16_t val) {
    if (!g.i2cReady || !g.i2cLock) return -1;
    IOLockLock(g.i2cLock);
    if (rd32(g.seMap.va, NT01_GENI_STATUS) & 0x1001u) {
        IOLockUnlock(g.i2cLock);
        return -4;
    }
    g.i2c.address = addr;
    int rc = -1;
    if (nt01_geni_i2c_start_write16(&g.i2c, reg, val) == 0) rc = i2cPollFinish();
    IOLockUnlock(g.i2cLock);
    return rc;
}

int awReadCb(void *, uint8_t addr, uint8_t reg, uint16_t *out) { return rawRead16(addr, reg, out); }
int awWriteCb(void *, uint8_t addr, uint8_t reg, uint16_t val) { return rawWrite16(addr, reg, val); }
void awSleepCb(void *, uint32_t ms) { IOSleep(ms); }
const Nt01AwIo kAwIo = {nullptr, awReadCb, awWriteCb, awSleepCb};

int probeAndInitAmps(bool allowConfig) {
    uint32_t found = 0u;
    for (unsigned i = 0u; i < NT01_AW882XX_COUNT; ++i) {
        uint16_t id = 0u;
        const int rc = rawRead16(nt01_aw882xx_addrs[i], NT01_AW882XX_REG_ID, &id);
        g.chipIds[i] = id;
        nt01_audio_stats[3u + i] = static_cast<int32_t>(id);
        const uint32_t force = __atomic_load_n(&g.forceInit, __ATOMIC_RELAXED);
        const bool okId = (rc == 0) && (nt01_aw882xx_is_known_id(id) ||
                                        (force && id != 0u && id != 0xffffu));
        if (okId) found |= (1u << i);
    }
    g.foundMask = found;
    nt01_audio_m1[2] = static_cast<int32_t>(found);
    if (!found) {
        // First hardware gate: never write to any amp if all addresses NACK / fail.
        g.activeMask = 0u;
        g.cfgMask = 0u;
        nt01_audio_stats[2] = 0;
        setStage(-20);
        return -1;
    }

    if (!allowConfig) {
        g.activeMask = found;
        g.cfgMask = 0u;
        nt01_audio_stats[2] = static_cast<int32_t>(found);
        setStage(1);  // read-only verified
        return 0;
    }

    uint32_t cfgMask = 0u, failMask = 0u;
    for (unsigned i = 0u; i < NT01_AW882XX_COUNT; ++i) {
        if (!(found & (1u << i))) continue;
        const int rc = nt01_aw882xx_init_amp(&kAwIo, i, g.chipIds[i], NT01_AW_SCENE_MUSIC);
        if (rc == 0) cfgMask |= (1u << i);
        else failMask |= (1u << i);
    }
    g.cfgMask = cfgMask;
    g.ampInitFailMask = failMask;
    g.activeMask = cfgMask;
    nt01_audio_m1[10] = static_cast<int32_t>(failMask);
    nt01_audio_stats[2] = static_cast<int32_t>(cfgMask);
    setStage(cfgMask ? 2 : -21);  // 2 = I2C + ACF configured, -21 = all ACF config failed
    if (cfgMask) __atomic_or_fetch(&g.cb->state, Nt01AudioStateAmpReady, __ATOMIC_RELAXED);
    return cfgMask ? 0 : -2;
}

void setupTdmPins() {
    // Both mapping boundaries are 16 KiB aligned; access only kTdmPins.
    if (!mapMmio(g.tlmmTdm, NT01_TLMM_BASE + NT01_TDM_TLMM_OFFSET, NT01_TDM_TLMM_SIZE)) return;
    for (unsigned i = 0u; i < kTdmPinCount; ++i) {
        const uint32_t off = tdmPinOffset(kTdmPins[i]);
        wr32(g.tlmmTdm.va, off, kTdmPinMux);
        g.tdmPinCfg[i] = rd32(g.tlmmTdm.va, off) & 0xffffu;
    }
}

// Burst-sample GPIO_IN/IO bit 0 on SCK/WS/DIN/DOUT, separately for each pin.
// WS frequency is approximately edges * timebaseHz / (2 * ticks).
// BCLK aliases at this sampling rate: report observed activity, not its frequency.
void sampleTdmPins() {
    if (!g.tlmmTdm.va) return;
    for (unsigned i = 0u; i < kTdmPinCount; ++i) {
        const uint32_t off = tdmPinOffset(kTdmPins[i]) + 4u;
        const uint64_t t0 = mach_absolute_time();
        uint32_t prev = rd32(g.tlmmTdm.va, off) & 1u;
        uint32_t ones = prev, edges = 0u;
        for (unsigned n = 1u; n < 256u; ++n) {
            const uint32_t v = rd32(g.tlmmTdm.va, off) & 1u;
            ones += v;
            if (v != prev) edges += 1u;
            prev = v;
        }
        const uint64_t t1 = mach_absolute_time();
        g.tdmPinOnes[i] = ones;
        g.tdmPinEdges[i] = edges;
        g.tdmPinTicks[i] = static_cast<uint32_t>(t1 - t0);
    }
    g.tdmPinSamples = 256u;
}

unsigned smmuAddrBits(unsigned code) {
    switch (code) {
    case 0u: return 32u;
    case 1u: return 36u;
    case 2u: return 40u;
    case 3u: return 42u;
    case 4u: return 44u;
    case 5u: return 48u;
    default: return 0u;
    }
}

bool smmuTlbFlush(volatile uint32_t *cb) {
    wr32(cb, kCbTlbiAsid, 0u);
    wr32(cb, kCbTlbSync, 0u);
    for (unsigned i = 0u; i < 1000u; ++i) {
        if ((rd32(cb, kCbTlbStatus) & 1u) == 0u) return true;
        IODelay(10);
    }
    return false;
}

bool routeStream(volatile uint32_t *smmu, unsigned slot, unsigned bank, uint16_t sid) {
    // Write S2CR (bank, TYPE=TRANSLATE=0) before SMR.Valid, with readback.
    wr32(smmu, 0xc00u + 4u * slot, bank);
    if (rd32(smmu, 0xc00u + 4u * slot) != bank) return false;
    wr32(smmu, 0x800u + 4u * slot, 0x80000000u | sid);
    return rd32(smmu, 0x800u + 4u * slot) == (0x80000000u | sid) &&
           rd32(smmu, 0xc00u + 4u * slot) == bank;
}

// Reserve a separate, cached descriptor in the unused part of the same L3 table.
// Failure here leaves the original playback PTEs intact and disables only the test.
static_assert(NT01_CAP_BASE == ((kAudioIova | (1ULL << 32u)) + kDmaBytes) &&
              kDmaBytes + NT01_CAP_BYTES <= (1u << 21u) && !(kAudioIova & 0x1fffffu),
              "two disjoint arenas must fit one aligned L3");
static_assert(NT01_AR_CAPTURE_PORT != kPrmPort && NT01_AR_CAPTURE_PORT != NT01_AR_PORT,
              "three independent reply ports");

void syncCaptureLines(uint8_t *base, uint32_t bytes) {
    // Same VA-based PoC clean+invalidate as Nt01AdspProbe: no physical-address
    // cache API on a discontiguous IOBuffer. Slots own their whole cache lines.
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = static_cast<uintptr_t>(4u) << ((ctr >> 16u) & 15u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(base) + bytes;
    __asm__ volatile("dsb sy" ::: "memory");
    for (uintptr_t at = reinterpret_cast<uintptr_t>(base) & ~(line - 1u); at < end; at += line)
        __asm__ volatile("dc civac, %0" :: "r"(at) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}

bool mapCaptureArena(uint64_t *l3, uint64_t limit, IOOptionBits opts) {
    constexpr unsigned kFirst = kDmaBytes / 4096u;
    constexpr unsigned kCount = NT01_CAP_BYTES / 4096u;
    if (!g.captureDesc) {
        auto *d = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, opts, NT01_CAP_BYTES, NT01_CAP_STRIDE);
        if (!d) return false;
        if (d->prepare() != kIOReturnSuccess) { d->release(); return false; }
        g.captureDesc = d;
    }
    auto *base = static_cast<uint8_t *>(g.captureDesc->getBytesNoCopy());
    if (!base) return false;
    uint64_t pages[kCount];
    for (unsigned i = 0; i < kCount; ++i) {
        IOByteCount len = 0;
        const uint64_t pa = g.captureDesc->getPhysicalSegment(i * 4096u, &len, kIOMemoryMapperNone);
        if (!pa || (pa & 4095u) || len < 4096u || pa > limit - 4096u || l3[kFirst + i]) return false;
        for (unsigned j = 0; j < kFirst; ++j)
            if ((l3[j] & 0x0000fffffffff000ULL) == pa) return false;
        for (unsigned j = 0; j < i; ++j) if (pages[j] == pa) return false;
        pages[i] = pa;
    }
    bzero(base, NT01_CAP_BYTES);
    syncCaptureLines(base, NT01_CAP_BYTES);
    for (unsigned i = 0; i < kCount; ++i)
        l3[kFirst + i] = pages[i] | (3ULL << 53u) | (1ULL << 10u) | (1ULL << 6u) | 3ULL;
    g.captureVa = base;
    return true;
}

bool setupSmmu() {
    if (g.smmuOk) return true;
    if (!mapMmio(g.smmu, NT01_APPS_SMMU_BASE, NT01_APPS_SMMU_SIZE)) {
        g.smmuStageErr = 1u; return false;
    }
    volatile uint32_t *s = g.smmu.va;
    const uint32_t scr0 = rd32(s, 0u);
    const uint32_t idr0 = rd32(s, 0x20u);
    const uint32_t idr1 = rd32(s, 0x24u);
    const uint32_t idr2 = rd32(s, 0x28u);
    if ((scr0 & 9u) != 0u || scr0 == UINT32_MAX || !(idr0 & (1u << 30)) || !(idr2 & (1u << 12))) {
        g.smmuStageErr = 2u; return false;
    }
    unsigned groups = idr0 & 0xffu;
    if (groups > 128u) groups = 128u;
    const unsigned banks = idr1 & 0xffu;
    const unsigned pages = 1u << (((idr1 >> 28) & 7u) + 1u);
    const unsigned oas = (idr2 >> 4u) & 7u;
    const unsigned paBits = smmuAddrBits(oas);
    if (!groups || banks < 3u || banks > 128u || pages > 128u || (idr1 >> 31) != 0u ||
        (pages + banks) * 4096u > NT01_APPS_SMMU_SIZE || paBits < 36u) {
        g.smmuStageErr = 3u; return false;
    }
    const uint64_t paLimit = (paBits >= 64u) ? UINT64_MAX : (1ULL << paBits);

    uint64_t usedBanks[2] = {0ull, 0ull};
    unsigned freeSlots[3] = {0xffffffffu, 0xffffffffu, 0xffffffffu};
    unsigned freeCount = 0u;
    for (unsigned i = 0u; i < groups; ++i) {
        const uint32_t smr = rd32(s, 0x800u + 4u * i);
        if (!(smr & 0x80000000u)) {
            if (freeCount < 3u) freeSlots[freeCount++] = i;
            continue;
        }
        const uint32_t s2cr = rd32(s, 0xc00u + 4u * i);
        if (((s2cr >> 16u) & 3u) == 0u) {
            const unsigned b = s2cr & 0x7fu;
            if (b < 128u) usedBanks[b / 64u] |= 1ULL << (b % 64u);
        }
        for (unsigned k = 0u; k < 3u; ++k) {
            if ((smr & 0x7fff7fffu) == kAudioSids[k]) {
                // Pre-existing valid SMR for an audio SID: never steal or overwrite (rule #6).
                g.smmuStageErr = 0x100u | (k << 4u);
                return false;
            }
        }
    }
    if (freeCount < 3u) { g.smmuStageErr = 4u; return false; }

    // Scan downward from banks-2 so we never collide with Wi-Fi (which scans upward from bank 1).
    unsigned chosenBank = 0xffffffffu;
    for (int b = static_cast<int>(banks) - 2; b >= 1; --b) {
        const unsigned ub = static_cast<unsigned>(b);
        if ((usedBanks[ub / 64u] >> (ub % 64u)) & 1ULL) continue;
        const unsigned cbOff = (pages + ub) * 4096u;
        if ((rd32(s, cbOff + kCbSctlr) & 1u) != 0u) continue;
        if (rd32(s, 0x1000u + 4u * ub) != 0u || rd32(s, 0x1800u + 4u * ub) != 0u) continue;
        chosenBank = ub;
        break;
    }
    if (chosenBank == 0xffffffffu) { g.smmuStageErr = 5u; return false; }

    // Page 0 = L1 (TTBR0 root for 32-bit T0SZ), page 1 = L2, page 2 = L3 (one 2 MiB block).
    const IOOptionBits opts = static_cast<IOOptionBits>(kIODirectionInOut) |
                              static_cast<IOOptionBits>(kIOMemoryMapperNone);
    if (!g.tablesDesc) {
        g.tablesDesc = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, opts, 3u * 4096u, 4096u);
    }
    if (!g.dmaDesc) {
        g.dmaDesc = IOBufferMemoryDescriptor::inTaskWithOptions(
            kernel_task, static_cast<IOOptionBits>(opts | kIOMapWriteCombineCache), kDmaBytes, 16384u);
    }
    if (!g.tablesDesc || !g.dmaDesc) { g.smmuStageErr = 6u; return false; }
    if (!g.bufsPrepared) {
        if (g.tablesDesc->prepare() != kIOReturnSuccess ||
            g.dmaDesc->prepare() != kIOReturnSuccess) {
            g.smmuStageErr = 6u; return false;
        }
        g.bufsPrepared = 1u;
    }
    if (!g.tablesDesc->getBytesNoCopy() || !g.dmaDesc->getBytesNoCopy()) {
        g.smmuStageErr = 6u; return false;
    }

    uint64_t *words = static_cast<uint64_t *>(g.tablesDesc->getBytesNoCopy());
    bzero(words, 3u * 4096u);
    uint64_t pagePa[3] = {0ull, 0ull, 0ull};
    for (unsigned p = 0u; p < 3u; ++p) {
        IOByteCount segLen = 0u;
        const uint64_t pa = g.tablesDesc->getPhysicalSegment(static_cast<IOByteCount>(p) * 4096u, &segLen, kIOMemoryMapperNone);
        if (!pa || pa >= paLimit || (pa & 4095u) != 0u || segLen < 4096u) { g.smmuStageErr = 7u; return false; }
        pagePa[p] = pa;
    }
    words[(kAudioIova >> 30u) & 3u] = pagePa[1] | 3ULL;
    uint64_t *l2 = words + 512u;
    l2[(kAudioIova >> 21u) & 0x1ffu] = pagePa[2] | 3ULL;
    uint64_t *l3 = words + 1024u;
    const unsigned l3Base = static_cast<unsigned>((kAudioIova >> 12u) & 0x1ffu);
    for (uint32_t at = 0u; at < kDmaBytes;) {
        IOByteCount segLen = 0u;
        const uint64_t phys = g.dmaDesc->getPhysicalSegment(static_cast<IOByteCount>(at), &segLen, kIOMemoryMapperNone);
        if (!phys || phys >= paLimit || (phys & 4095u) != 0u || !segLen || (segLen & 4095u) != 0u ||
            segLen > (kDmaBytes - at)) {
            g.smmuStageErr = 8u; return false;
        }
        for (uint64_t j = 0u; j < segLen; j += 4096u) {
            const unsigned pageIdx = (at >> 12u) + static_cast<unsigned>(j >> 12u);
            if (l3Base + pageIdx >= 512u) { g.smmuStageErr = 8u; return false; }
            l3[l3Base + pageIdx] = (phys + j) | (3ULL << 53u) | (1ULL << 10u) | (1ULL << 6u) | 3ULL;
        }
        at += static_cast<uint32_t>(segLen);
    }
    g.dmaVa = static_cast<uint8_t *>(g.dmaDesc->getBytesNoCopy());
    memset(g.dmaVa, 0, kDmaBytes);
    g.captureVa = nullptr;
    (void)mapCaptureArena(l3, paLimit, opts);
    cleanDcache(words, 3u * 4096u);
    cleanDcache(g.dmaVa, kDmaBytes);

    const unsigned cbOff = (pages + chosenBank) * 4096u;
    volatile uint32_t *cb = s + cbOff / 4u;
    const uint32_t staleFsr = rd32(cb, kCbFsr);
    if (staleFsr & kSmmuFaults) wr32(cb, kCbFsr, staleFsr);
    wr32(s, 0x1800u + 4u * chosenBank, 1u);
    wr32(s, 0x1000u + 4u * chosenBank, 0x10000u);
    wr32(cb, kCbTcr2, oas | (7u << 15u));
    wr32(cb, kCbTtbr0, static_cast<uint32_t>(pagePa[0]));
    wr32(cb, kCbTtbr0 + 4u, static_cast<uint32_t>(pagePa[0] >> 32u));
    wr32(cb, kCbTtbr1, 0u);
    wr32(cb, kCbTtbr1 + 4u, 0u);
    wr32(cb, kCbTcr, 32u | (1u << 23u));
    wr32(cb, kCbMair0, 0x44u);
    wr32(cb, kCbMair1, 0u);
    __asm__ volatile("dsb sy\n\tisb" ::: "memory");
    if (rd32(cb, kCbTtbr0) != static_cast<uint32_t>(pagePa[0]) ||
        rd32(cb, kCbTcr) != (32u | (1u << 23u)) || !smmuTlbFlush(cb)) {
        g.smmuStageErr = 9u; return false;
    }
    wr32(cb, kCbSctlr, 0x61u);
    __asm__ volatile("dsb sy\n\tisb" ::: "memory");
    const uint32_t fsr = rd32(cb, kCbFsr);
    nt01_audio_m1[11] = static_cast<int32_t>(fsr);
    if ((rd32(cb, kCbSctlr) & 0x61u) != 0x61u || (fsr & kSmmuFaults) != 0u) {
        g.smmuStageErr = 10u; return false;
    }

    uint32_t mapped = 0u;
    for (unsigned k = 0u; k < 3u; ++k) {
        if (!routeStream(s, freeSlots[k], chosenBank, kAudioSids[k])) {
            g.smmuStageErr = 11u | (k << 8u); return false;
        }
        g.smmuSlots[k] = freeSlots[k];
        mapped |= (1u << k);
    }
    g.smmuPages = pages;
    g.smmuBank = chosenBank;
    g.smmuMask = (chosenBank << 8u) | mapped;
    g.dspAddr = kAudioIova | (1ULL << 32u);  // stream index 1 -> SID 0x1001 family
    g.smmuOk = 1u;
    g.smmuStageErr = 0u;
    nt01_audio_m1[12] = static_cast<int32_t>(g.smmuMask);
    nt01_audio_m1[13] = static_cast<int32_t>(kAudioIova);
    IOLog("NT01 Audio: SMMU S1 bank=%u slots=%u/%u/%u iova=0x%llx\n",
          chosenBank, freeSlots[0], freeSlots[1], freeSlots[2], static_cast<unsigned long long>(kAudioIova));
    return true;
}

// ── ADSP GLINK / GPR transport ─────────────────────────────────────────────────────────────
void onGlinkState(void *, int up) {
    __atomic_store_n(&g.chanUp, up ? 1u : 0u, __ATOMIC_RELEASE);
    wakeWorker();
}

bool isPrmRx(const uint8_t *data, uint32_t length) {
    return length >= NT01_GPR_HEADER_BYTES && data[12] == (kPrmPort & 0xffu) &&
           data[13] == (kPrmPort >> 8u) && data[14] == 0u && data[15] == 0u;
}

// Caller holds stateLock. First terminal reply wins; the worker consumes it.
void acceptPrmRx(const uint8_t *data, uint32_t length) {
    if (!gPrm.match.token || length > sizeof(gPrm.reply) || gPrm.replyBytes ||
        gPrm.matchEpoch != nt01_adsp_channel_epoch(g.chan) ||
        nt01_prm_reply(data, length, &gPrm.match, nullptr) == Nt01PrmIgnoreReply) return;
    memcpy(gPrm.reply, data, length);
    gPrm.replyBytes = length;
    IOLockWakeup(g.stateLock, &g.rxCount, false);
}

void onGlinkReceive(void *, const uint8_t *data, uint32_t length) {
    if (!data || !length || length > NT01_AR_MAX_PACKET || !g.stateLock) return;
    IOLockLock(g.stateLock);
    if (isPrmRx(data, length)) {
        acceptPrmRx(data, length);
        IOLockUnlock(g.stateLock);
        return;
    }
    if (g.rxCount < kArRingCount) {
        RxMsg &slot = g.rxRing[(g.rxHead + g.rxCount) % kArRingCount];
        slot.length = length;
        slot.host = mach_absolute_time();
        memcpy(slot.data, data, length);
        g.rxCount += 1u;
        IOLockWakeup(g.stateLock, &g.rxCount, false);
    }
    IOLockUnlock(g.stateLock);
}

// The GLINK callback only enqueues. Both message drains route port 0x2003
// before the speaker's permissive WRITE_DONE/token matching. No waits here.
Nt01Capture gCapture;
Nt01CapReport gCapPublished;
Nt01CapClock gCapClock;
MmioMap gCapMacros[Nt01CapMacroCount];
uint64_t gCapPrmDeadline;
struct MicDiag {
    Nt01CapReport cap;
    Nt01CapPcm pcm;
    uint64_t id;
    uint32_t coldStage, stage;
    Nt01SwrFault fault, undo;
    int rc;
};
Nt01SwrAmic1 gCapMic;
Nt01CapPcm gCapPcm;
bool gCapPcmFirst;
uint64_t gCapMicUnmuteMs;
MicDiag gMicPublished;
struct sysctl_oid gCapTestOid, gCapDiagOid, gMicDiagOid;
int captureClock(void *, uint64_t epoch, int enable, Nt01CapClockReport *report);
int captureMicOn(uint64_t epoch);
int captureMicOff(bool accessible);

uint32_t captureFsr() {
    if (!g.smmuOk || !g.smmu.va) return UINT32_MAX;
    return rd32(g.smmu.va, (g.smmuPages + g.smmuBank) * 4096u + kCbFsr);
}

int captureSend(void *, const uint8_t *p, uint32_t n, uint64_t epoch, uint32_t timeout) {
    uint64_t deadline = 0;
    clock_interval_to_deadline(timeout, kMillisecondScale, &deadline);
    return nt01_adsp_send_until(g.chan, p, n, epoch, deadline);
}

int captureSync(void *, uint32_t slot, uint32_t bytes, int forCpu) {
    if (!g.captureVa || slot >= NT01_CAP_SLOTS || bytes != NT01_AR_CAPTURE_PERIOD_BYTES ||
        nt01_adsp_channel_epoch(g.chan) != gCapture.epoch || (captureFsr() & kSmmuFaults)) return -1;
    auto *base = g.captureVa + slot * NT01_CAP_STRIDE;
    if (!forCpu) bzero(base, bytes);
    syncCaptureLines(base, bytes);
    if (forCpu) {
        // Only an accepted READ_DONE for mode 24 reaches the waveform accumulator.
        if (gCapture.report.analog) {
            const bool first = !gCapPcmFirst && slot == 0u;
            nt01_cap_pcm_period(&gCapPcm, base, first);
            gCapPcmFirst |= first;
        }
        bzero(base, bytes);
        syncCaptureLines(base, bytes);
    }
    return 0;
}

bool captureReply(const RxMsg &m) {
    if (m.length < NT01_GPR_HEADER_BYTES || m.data[12] != (NT01_AR_CAPTURE_PORT & 255u) ||
        m.data[13] != (NT01_AR_CAPTURE_PORT >> 8u)) return false;
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(m.host, &ns);
    return nt01_cap_receive(&gCapture, m.data, m.length, ns / 1000000ULL,
                            nt01_adsp_channel_epoch(g.chan)) != 0;
}

// The diagnostic arbiter grants exclusive host PRM ownership. Both capture
// clock and graph traffic enqueue one stage at a time without waiting for DSP.
void stepCapture(uint32_t request, bool ready, bool idle, uint64_t epoch) {
    if (gCapture.report.blocked && !gCapture.report.active) return;
    if (!gCapture.report.active) {
        const Nt01CapIo io = {nullptr, captureSend, captureSync, captureClock};
        const bool txProbe = request == kDiagCaptureTxProbe;
        const bool usable = ready && idle && g.smmuOk && (txProbe || (g.captureVa && g.graphsOpen)) &&
            !gPrm.lease.pending.token && !gPrm.lease.held && !g.smmuStageErr;
        const uint32_t mode = request == kDiagCaptureAmic1 ? 24u : txProbe ? 10u :
                              request == kDiagCapture3 ? 3u : request == kDiagCapture4 ? 4u :
                              request == kDiagCaptureClock3 ? 13u : 14u;
        nt01_cap_begin(&gCapture, &io, nowMs(), epoch, mode, g.handle, usable);
        if (gCapture.report.analog) {
            gCapMic = {};
            gCapPcm = {};
            gCapPcmFirst = false;
            gCapMicUnmuteMs = 0;
        }
        if (gCapture.report.active && gCapture.report.clocked) {
            gCapClock = {};
            gPrm.epoch = epoch;
        }
    }
    nt01_cap_tick(&gCapture, nowMs(), epoch, captureFsr(), !idle || !ready);
    IOLockLock(g.stateLock);
    gCapPublished = gCapture.report;
    if (gCapture.report.analog)
        gMicPublished = {gCapture.report, gCapPcm, gCapMic.cold.scp_adr, gCapMic.cold.stage,
                         gCapMic.stage, gCapMic.fault, gCapMic.undo, gCapMic.rc};
    IOLockUnlock(g.stateLock);
    // Fence diagnostics after an unresolved clock transaction. Playback is not fenced.
    if (!gCapture.report.active && !gCapture.report.clk.held && !gCapture.report.clk.pending)
        __atomic_store_n(&gPrm.command, 0u, __ATOMIC_RELEASE);
}

void onWriteDone(const Nt01ArAnswer &a, uint64_t host) {
    int foundSlot = -1;
    if (a.address >= g.dspAddr && a.address < g.dspAddr + kDmaBytes) {
        const uint32_t s = static_cast<uint32_t>((a.address - g.dspAddr) / kSlotStride) % kSlots;
        if (g.slotBusy[s]) foundSlot = static_cast<int>(s);
    }
    if (foundSlot < 0) {
        for (unsigned s = 0u; s < kSlots; ++s) {
            if (g.slotBusy[s] && g.slotToken[s] == a.token) { foundSlot = static_cast<int>(s); break; }
        }
    }
    if (foundSlot < 0) {
        for (unsigned s = 0u; s < kSlots; ++s) {
            if (g.slotBusy[s]) { foundSlot = static_cast<int>(s); break; }
        }
    }
    if (foundSlot >= 0) {
        g.slotBusy[foundSlot] = 0u;
        if (g.inFlight) g.inFlight -= 1u;
    }
    g.donePeriods += 1u;
    nt01_audio_m1[5] = static_cast<int32_t>(g.donePeriods);
    if (a.status != 0u) {
        g.writeStatusErr += 1u;
        g.lastGprStatus = static_cast<uint32_t>(a.status);
    }
    if (g.cb) {
        __atomic_store_n(&g.cb->dma_done_frames, static_cast<uint64_t>(g.donePeriods) * kPeriodFrames, __ATOMIC_RELEASE);
        __atomic_store_n(&g.cb->last_write_done_host, host ? host : mach_absolute_time(), __ATOMIC_RELEASE);
    }
    g.lastProgressMs = nowMs();
}

void handleParsedAnswer(int kind, const Nt01ArAnswer &a, uint64_t host, bool inCommand) {
    if (kind == Nt01ArWriteDone) {
        onWriteDone(a, host);
        return;
    }
    if (!inCommand) g.unmatchedRx += 1u;
}

// Drain queued RX messages outside synchronous command wait (non-blocking).
void drainRxNow() {
    for (;;) {
        RxMsg local;
        bool have = false;
        IOLockLock(g.stateLock);
        if (g.rxCount) {
            local = g.rxRing[g.rxHead];
            g.rxHead = (g.rxHead + 1u) % kArRingCount;
            g.rxCount -= 1u;
            have = true;
        }
        IOLockUnlock(g.stateLock);
        if (!have) break;
        if (captureReply(local)) continue;
        Nt01ArAnswer a;
        const int kind = nt01_ar_parse(local.data, local.length, &a);
        if (kind != Nt01ArBad) handleParsedAnswer(kind, a, local.host, false);
    }
}

bool runCommand(uint32_t len, const uint8_t *packet, uint32_t opcode, uint32_t token,
                Nt01ArAnswer *out, uint32_t timeoutMs) {
    if (!g.chan || !len || !packet || len > NT01_ADSP_MAX_MESSAGE || !__atomic_load_n(&g.chanUp, __ATOMIC_ACQUIRE)) {
        g.lastGprStatus = -100u;  // channel not up
        return false;
    }
    int sent = -1;
    for (unsigned tries = 0u; tries < 10u; ++tries) {
        sent = nt01_adsp_send(g.chan, packet, len);
        if (sent == 0) break;
        IOSleep(1);
    }
    if (sent != 0) { g.lastGprStatus = -101u; return false; }  // GLINK queue full

    uint64_t deadlineTicks = 0;
    clock_interval_to_deadline(timeoutMs, kMillisecondScale, &deadlineTicks);
    for (;;) {
        RxMsg local;
        bool have = false;
        IOLockLock(g.stateLock);
        if (g.rxCount) {
            local = g.rxRing[g.rxHead];
            g.rxHead = (g.rxHead + 1u) % kArRingCount;
            g.rxCount -= 1u;
            have = true;
        } else if (mach_absolute_time() < deadlineTicks && __atomic_load_n(&g.chanUp, __ATOMIC_ACQUIRE)) {
            (void)IOLockSleepDeadline(g.stateLock, &g.rxCount, deadlineTicks, THREAD_UNINT);
        }
        IOLockUnlock(g.stateLock);

        if (!__atomic_load_n(&g.chanUp, __ATOMIC_ACQUIRE)) { g.lastGprStatus = -102u; return false; }
        if (!have) {
            if (mach_absolute_time() >= deadlineTicks) { g.lastGprStatus = -60u; return false; }
            continue;
        }

        if (captureReply(local)) continue;
        Nt01ArAnswer a;
        const int kind = nt01_ar_parse(local.data, local.length, &a);
        if (kind == Nt01ArBad) continue;
        if (kind == Nt01ArWriteDone) {
            onWriteDone(a, local.host);
            continue;
        }
        if (kind == Nt01ArUnknown) continue;
        const bool tokenOk = (a.token == token || a.token == 0u);
        if (!tokenOk) { g.unmatchedRx += 1u; continue; }

        g.lastGprOpcode = a.opcode;
        if (kind == Nt01ArBasicResult && a.result_opcode == opcode) {
            g.lastGprStatus = a.status;
            if (out) *out = a;
            return a.status == 0u;
        }
        if (opcode == NT01_AR_OP_MEM_MAP && kind == Nt01ArMapped) {
            g.lastGprStatus = 0u;
            if (out) *out = a;
            return true;
        }
        if (opcode == NT01_GPR_OP_APM_GET_SPF_STATE && kind == Nt01ArFrameworkState) {
            g.lastGprStatus = a.status;
            if (out) *out = a;
            return true;
        }
        g.unmatchedRx += 1u;
    }
}

// Caller holds stateLock; retire the matcher only on a terminal reply.
uint32_t takePrmReply(uint8_t *reply, uint32_t cap) {
    const uint32_t n = gPrm.replyBytes;
    if (!n || n > cap || gPrm.matchEpoch != nt01_adsp_channel_epoch(g.chan)) return 0u;
    memcpy(reply, gPrm.reply, n);
    gPrm.replyBytes = 0u;
    gPrm.match.token = 0u;
    return n;
}

bool queuePrm(const Nt01PrmRequest *req, const uint8_t *out, uint32_t size, uint64_t deadline) {
    IOLockLock(g.stateLock);
    gPrm.match = *req;
    gPrm.matchEpoch = gPrm.epoch;
    gPrm.replyBytes = 0u;
    IOLockUnlock(g.stateLock);
    if (nt01_adsp_send_until(g.chan, out, size, gPrm.epoch, deadline) != 0) {
        IOLockLock(g.stateLock);
        gPrm.match.token = 0u;
        IOLockUnlock(g.stateLock);
        return false;
    }
    return true;
}

Nt01PrmXferResult exchangePrm(void *, const Nt01PrmRequest *req, const uint8_t *out,
                             uint32_t size, uint8_t *reply, uint32_t cap, uint32_t *received) {
    uint64_t deadline = 0;
    clock_interval_to_deadline(kPrmTimeoutMs, kMillisecondScale, &deadline);
    *received = 0u;
    if (!queuePrm(req, out, size, deadline)) return Nt01PrmXferNotSent;

    IOLockLock(g.stateLock);
    for (;;) {
        *received = takePrmReply(reply, cap);
        if (*received || mach_absolute_time() >= deadline ||
            nt01_adsp_channel_epoch(g.chan) != gPrm.epoch) break;
        (void)IOLockSleepDeadline(g.stateLock, &g.rxCount, deadline, THREAD_UNINT);
    }
    IOLockUnlock(g.stateLock);
    // Keep the matcher after timeout. Do not repeat an indeterminate command.
    return *received ? Nt01PrmXferReply : Nt01PrmXferUnknown;
}

enum { kPrmOutputBusy = -20, kPrmNotReady = -21, kPrmLinkChanged = -22 };

Nt01PrmXferResult capturePrmEnqueue(void *, const Nt01PrmRequest *req, const uint8_t *out,
                                    uint32_t size, uint8_t *, uint32_t, uint32_t *received) {
    *received = 0u;
    clock_interval_to_deadline(kPrmTimeoutMs, kMillisecondScale, &gCapPrmDeadline);
    return queuePrm(req, out, size, gCapPrmDeadline) ? Nt01PrmXferUnknown : Nt01PrmXferNotSent;
}

bool captureClockAccess(unsigned macro) {
    return macro < Nt01CapMacroCount && gCapMacros[macro].va &&
        gPrm.epoch == nt01_adsp_channel_epoch(g.chan) &&
        gPrm.lease.held == Nt01PrmVoteCount && !gPrm.lease.pending.token;
}

int captureClockRead(void *, unsigned macro, uint32_t offset, uint32_t *value) {
    if (!captureClockAccess(macro)) return -1;
    *value = rd32(gCapMacros[macro].va, offset);
    return 0;
}

int captureClockWrite(void *, unsigned macro, uint32_t offset, uint32_t value) {
    if (!captureClockAccess(macro) || (gCapture.report.tx_probe && macro != Nt01CapVa)) return -1;
    wr32(gCapMacros[macro].va, offset, value);
    return 0;
}

int captureClock(void *, uint64_t epoch, int enable, Nt01CapClockReport *report) {
    Nt01PrmLease &lease = gPrm.lease;
    const bool analog = gCapture.report.analog;
    const auto result = [&] (int rc) {
        report->held = lease.held;
        report->pending = lease.pending.token;
        report->restored = analog ? gCapMic.restored && (gCapClock.restored || !gCapClock.saved_count) :
                                   gCapClock.restored;
        report->failure = gCapClock.failure;
        report->tx_pre = gCapClock.tx_pre;
        report->tx_post = gCapClock.tx_post;
        if (rc < 0) report->rc = rc;
        return rc;
    };
    if (epoch != nt01_adsp_channel_epoch(g.chan)) {
        // The lease is no longer proof that MMIO is accessible. Quarantine it.
        for (auto &m : gCapMacros) { if (m.map) m.map->release(); m = {}; }
        if (analog) (void)captureMicOff(false);
        return result(lease.held || lease.pending.token ? kPrmLinkChanged : 0);
    }
    if (lease.pending.token) {
        const bool acquiring = lease.pending.enable != 0u;
        uint8_t packet[NT01_PRM_MAX_REPLY];
        IOLockLock(g.stateLock);
        const uint32_t len = takePrmReply(packet, sizeof(packet));
        IOLockUnlock(g.stateLock);
        if (!len) return result(mach_absolute_time() >= gCapPrmDeadline ? int(Nt01PrmPending) : 1);
        const int rc = nt01_prm_late_reply(&lease, packet, len);
        if (rc != Nt01PrmOk && (enable || !acquiring || rc != Nt01PrmDspRejected)) return result(rc);
    }
    if (enable && lease.held == Nt01PrmVoteCount) {
        if (analog) {
            if (gCapMicUnmuteMs) {
                if (nowMs() < gCapMicUnmuteMs) return result(1);
                const int rc = nt01_cap_clock_mic_unmute(&gCapClock);
                return result(rc ? -32 + rc : 0);
            }
            const int rc = captureMicOn(epoch);
            if (rc) return result(rc);
        }
        if ((!analog && !mapMmio(gCapMacros[Nt01CapVa], nt01_mic_board.va_macro_pa, 0x1000u)) ||
            !mapMmio(gCapMacros[Nt01CapTx], nt01_mic_board.tx_macro_pa, 0x1000u)) return result(-33);
        const Nt01CapClockIo io = {nullptr, captureClockRead, captureClockWrite};
        const int rc = gCapture.report.tx_probe ? nt01_cap_clock_probe(&gCapClock, &io) :
                 analog ? nt01_cap_clock_mic_on(&gCapClock, &io) : nt01_cap_clock_on(&gCapClock, &io);
        if (analog && !rc) {
            gCapMicUnmuteMs = nowMs() + 100u;  // lpass-tx-macro.c AMIC unmute delay
            return result(1);
        }
        return result(rc ? -32 + rc : 0);
    }
    int txRc = 0;
    if (!enable && (gCapMacros[Nt01CapVa].map || gCapMacros[Nt01CapTx].map)) {
        txRc = nt01_cap_clock_off(&gCapClock);
        for (auto &m : gCapMacros) { if (m.map) m.map->release(); m = {}; }
    }
    if (!enable && analog) {
        const int rc = captureMicOff(true);
        if (rc) return result(rc);
        if (gCapture.report.held) return result(CapClockError);
    }
    if (txRc) return result(-32 + txRc); // Keep dependencies held if rollback was not verified.
    const Nt01PrmIo io = {nullptr, kPrmPort, capturePrmEnqueue};
    const int rc = nt01_prm_step(&lease, &io, enable);
    if (rc == Nt01PrmPending) return result(1);
    return result(rc == Nt01PrmOk && (enable || lease.held) ? 1 : rc);
}

void updatePrmReport(int rc) {
    const Nt01PrmLease &l = gPrm.lease;
    IOLockLock(g.stateLock);
    gPrm.report = {gPrm.epoch, l.last_token, l.pending.token, l.firmware_status,
                   l.held, rc, l.start_error, l.cleanup_error};
    IOLockUnlock(g.stateLock);
}

struct SwrWindows {
    MmioMap view[Nt01SwrWindowCount];
    uint64_t epoch;
};

int surveyRead32(void *ctx, Nt01SwrWindow window, uint32_t offset, uint32_t *out) {
    if (!out || !nt01_swr_passive_allows(window, offset)) return -1;
    auto &s = *static_cast<SwrWindows *>(ctx);
    const auto valid = [&s]() {
        return nt01_adsp_channel_epoch(g.chan) == s.epoch && (s.epoch & 1u) &&
               gPrm.lease.held == Nt01PrmVoteCount && !gPrm.lease.pending.token;
    };
    if (!valid()) return -1;
    const uint64_t base[] = {
        NT01_TLMM_BASE + uint64_t(nt01_mic_board.reset_gpio) * 0x1000u,
        nt01_mic_board.va_macro_pa, nt01_mic_board.tx_macro_pa, nt01_mic_board.va_swr_pa,
    };
    static_assert(Nt01SwrWindowCount == 4u && Nt01SwrMaster == 3u,
                  "passive census must use only the stock VA bus and its prerequisite blocks");
    const uint32_t bytes = window == Nt01SwrMaster ? 0x10000u : 0x1000u;
    if (offset > bytes - sizeof(uint32_t)) return -1;
    MmioMap &w = s.view[window];
    if (!w.map) {
        auto *mem = IODeviceMemory::withRange(base[window], bytes);
        if (!mem) return -1;
        w.map = mem->map(kIOMapAnywhere | kIOMapInhibitCache | kIOMapReadOnly);
        mem->release();
        if (w.map) w.va = reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress());
    }
    if (!w.va || !valid()) return -1;
    const uint32_t val = rd32(w.va, offset);
    if (!valid()) return -1;
    *out = val;
    return 0;
}

void runSwrSurvey(PassiveSwrReport &p, uint64_t epoch) {
    SwrWindows wins{};
    wins.epoch = epoch;
    const Nt01SwrPassiveIo io = {&wins, surveyRead32};
    p.scanned = 1u;
    p.scanRc = nt01_swr_passive_scan(&io, &p.detail);
    // Drop all read-only views before unvoting. Even on failure there is no
    // board/codec register to restore because the scan never writes one.
    for (auto &w : wins.view) if (w.map) w.map->release();
}

struct ColdSwrWindows {
    MmioMap view[Nt01SwrColdWindowCount];
    uint64_t epoch;
    bool analog;
};

bool coldEpochValid(const ColdSwrWindows &s) {
    return nt01_adsp_channel_epoch(g.chan) == s.epoch && (s.epoch & 1u) &&
           gPrm.lease.held == Nt01PrmVoteCount && !gPrm.lease.pending.token;
}

volatile uint32_t *coldMapWindow(ColdSwrWindows &s, Nt01SwrColdWindow window, uint32_t offset) {
    static_assert(Nt01SwrColdWindowCount == 4u && Nt01SwrColdMaster == 3u,
                  "cold enumeration must use only GPIO107, LPI, VA macro and VA SWR master");
    const uint64_t base[] = {
        NT01_TLMM_BASE + uint64_t(nt01_mic_board.reset_gpio) * 0x1000u,
        nt01_mic_board.lpi_pinctrl_pa,
        nt01_mic_board.va_macro_pa,
        nt01_mic_board.va_swr_pa,
    };
    const uint32_t bytes[] = {0x1000u, 0x10000u, 0x1000u, 0x10000u};
    if (offset > bytes[window] - sizeof(uint32_t)) return nullptr;
    MmioMap &w = s.view[window];
    if (!w.map) {
        auto *mem = IODeviceMemory::withRange(base[window], bytes[window]);
        if (!mem) return nullptr;
        w.map = mem->map(kIOMapAnywhere | kIOMapInhibitCache);
        mem->release();
        if (w.map) w.va = reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress());
    }
    return w.va;
}

int coldRead32(void *ctx, Nt01SwrColdWindow window, uint32_t offset, uint32_t *out) {
    auto &s = *static_cast<ColdSwrWindows *>(ctx);
    if (!out || !(s.analog ? nt01_swr_amic1_allows(window, offset, 0) :
                            nt01_swr_cold_allows(window, offset, 0))) return -1;
    if (!coldEpochValid(s)) return -1;
    volatile uint32_t *va = coldMapWindow(s, window, offset);
    if (!va || !coldEpochValid(s)) return -1;
    const uint32_t val = rd32(va, offset);
    if (!coldEpochValid(s)) return -1;
    *out = val;
    return 0;
}

int coldWrite32(void *ctx, Nt01SwrColdWindow window, uint32_t offset, uint32_t value) {
    auto &s = *static_cast<ColdSwrWindows *>(ctx);
    if (!(s.analog ? nt01_swr_amic1_allows(window, offset, 1) :
                     nt01_swr_cold_allows(window, offset, 1))) return -1;
    if (!coldEpochValid(s)) return -1;
    volatile uint32_t *va = coldMapWindow(s, window, offset);
    if (!va || !coldEpochValid(s)) return -1;
    va[offset / 4u] = value;
    __asm__ volatile("dsb sy" ::: "memory");
    return coldEpochValid(s) ? 0 : -1;
}

void coldDelayUs(void *, uint32_t us) { IODelay(us); }
void coldSleepMs(void *, uint32_t ms) { IOSleep(ms); }

ColdSwrWindows gCapMicWindows;
const Nt01SwrColdIo gCapMicIo = {&gCapMicWindows, coldRead32, coldWrite32, coldDelayUs, coldSleepMs};

int captureMicOn(uint64_t epoch) {
    // No RPMh/PMIC transactions: L15B/L3C must already be up and BOB1 is not touched.
    if (__atomic_load_n(&nt01_wifi_stats[6], __ATOMIC_ACQUIRE) < 7u)
        return (gCapMic.rc = Nt01SwrColdRailsUnready);
    gCapMicWindows.epoch = epoch;
    gCapMicWindows.analog = true;
    return nt01_swr_amic1_on(&gCapMicIo, &gCapMic);
}

int captureMicOff(bool accessible) {
    if (!gCapMicWindows.epoch) return 0;
    const int rc = accessible ? nt01_swr_amic1_off(&gCapMicIo, &gCapMic) : kPrmLinkChanged;
    for (auto &w : gCapMicWindows.view) if (w.map) w.map->release();
    gCapMicWindows = {};
    return rc;
}

void runSwrCold(ColdSwrReport &c, uint64_t epoch, bool readId) {
    // Shared rails L15B/L3C are kept powered by Wi-Fi/USB; never vote them off here.
    if (__atomic_load_n(&nt01_wifi_stats[6], __ATOMIC_ACQUIRE) < 7u) {
        c.scanRc = Nt01SwrColdRailsUnready;
        return;
    }
    ColdSwrWindows wins{};
    wins.epoch = epoch;
    const Nt01SwrColdIo io = {&wins, coldRead32, coldWrite32, coldDelayUs, coldSleepMs};
    c.scanned = 1u;
    c.scanRc = readId ? nt01_swr_cold_read_id(&io, &c.detail)
                      : nt01_swr_cold_run(&io, &c.detail);
    for (auto &w : wins.view) if (w.map) w.map->release();
}

void stepPrmDiagnostic(uint32_t mode) {
    const uint32_t requested = __atomic_load_n(&gPrm.command, __ATOMIC_ACQUIRE);
    if (!requested && !gPrm.lease.pending.token) return;
    const uint64_t epoch = nt01_adsp_channel_epoch(g.chan);
    const bool ready = mode >= 2u && g.spfReady && (epoch & 1u);
    const bool idle = !g.running && !g.graphsRunning && !g.inFlight && !g.poweredMask &&
        !__atomic_load_n(&g.wantOutput, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&g.toneSel, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&g.wantReprobe, __ATOMIC_ACQUIRE);
    if (requested == kDiagCapture3 || requested == kDiagCapture4 ||
        requested == kDiagCaptureTxProbe || requested == kDiagCaptureAmic1 ||
        requested == kDiagCaptureClock3 || requested == kDiagCaptureClock4) {
        drainRxNow();
        stepCapture(requested, ready, idle, epoch);
        return;
    }
    if (requested) {
        __atomic_store_n(&gPrm.command, kDiagInProgress, __ATOMIC_RELEASE);
        const bool survey = requested == kDiagSwr;
        const bool cold = requested == kDiagSwrCold || requested == kDiagSwrId;
        PassiveSwrReport p{};
        p.scanRc = Nt01SwrPassiveInvalid;
        p.detail.io_window = Nt01SwrWindowCount;
        ColdSwrReport c{};
        c.scanRc = Nt01SwrColdInvalid;
        c.detail.io_window = Nt01SwrColdWindowCount;
        int rc;
        if ((gPrm.lease.held || gPrm.lease.pending.token) && epoch != gPrm.epoch) rc = kPrmLinkChanged;
        else if (!ready) rc = kPrmNotReady;
        else if (!idle) rc = kPrmOutputBusy;
        else if (requested == kDiagRelease) rc = gPrm.lease.held || gPrm.lease.pending.token
                                      ? nt01_prm_release(&gPrm.lease) : Nt01PrmInvalid;
        else if (gPrm.lease.held || gPrm.lease.pending.token) rc = Nt01PrmBusy;
        else {
            gPrm.epoch = epoch;
            const Nt01PrmIo io = {nullptr, kPrmPort, exchangePrm};
            rc = nt01_prm_acquire(&gPrm.lease, &io);
            if (rc == Nt01PrmOk) {
                if (survey) runSwrSurvey(p, epoch);
                else if (cold) runSwrCold(c, epoch, requested == kDiagSwrId);
                rc = nt01_prm_release(&gPrm.lease);
                if ((survey || cold) && rc == Nt01PrmOk && nt01_adsp_channel_epoch(g.chan) != epoch)
                    rc = kPrmLinkChanged;
            }
        }
        updatePrmReport(rc);
        if (survey) {
            p.prmRc = rc;
            IOLockLock(g.stateLock);
            p.run = gSwrReport.run + 1u;
            gSwrReport = p;
            IOLockUnlock(g.stateLock);
        } else if (cold) {
            c.prmRc = rc;
            IOLockLock(g.stateLock);
            c.run = gSwrColdReport.run + 1u;
            gSwrColdReport = c;
            IOLockUnlock(g.stateLock);
        }
        __atomic_store_n(&gPrm.command, 0u, __ATOMIC_RELEASE);
        return;
    }

    if (epoch != gPrm.epoch) {
        updatePrmReport(kPrmLinkChanged);
    } else if (ready && idle) {
        uint8_t reply[NT01_PRM_MAX_REPLY];
        IOLockLock(g.stateLock);
        const uint32_t n = takePrmReply(reply, sizeof(reply));
        IOLockUnlock(g.stateLock);
        if (n) {
            const bool wasAcquire = gPrm.lease.pending.enable != 0u;
            const auto r = nt01_prm_late_reply(&gPrm.lease, reply, n);
            // If a late RELEASE was explicitly rejected, do not reissue
            // automatically. Retry is a distinct idle-only operator action.
            const int rc = (r == Nt01PrmOk || (r == Nt01PrmDspRejected && wasAcquire))
                            ? nt01_prm_release(&gPrm.lease) : r;
            updatePrmReport(rc);
        }
    }
}

uint32_t nextTok() {
    g.nextToken += 1u;
    if (!g.nextToken) g.nextToken = 1u;
    return g.nextToken;
}

bool doGraphCmd(uint32_t opcode, uint32_t sg, uint32_t timeoutMs) {
    uint8_t pkt[NT01_AR_MAX_PACKET];
    const uint32_t tok = nextTok();
    const uint32_t len = nt01_ar_graph_cmd(pkt, sizeof(pkt), tok, opcode, sg);
    return len && runCommand(len, pkt, opcode, tok, nullptr, timeoutMs);
}

bool graphLifecycle(uint32_t opcode) {
    const uint32_t first = (opcode == NT01_AR_OP_GRAPH_STOP) ? NT01_AR_SG_PLAY : NT01_AR_SG_SPEAKER;
    const uint32_t second = (first == NT01_AR_SG_PLAY) ? NT01_AR_SG_SPEAKER : NT01_AR_SG_PLAY;
    const bool a = doGraphCmd(opcode, first, 1500u);
    const bool b = doGraphCmd(opcode, second, 1500u);
    return a && b;
}

enum LaneCfgPhase : uint32_t {
    // Zero-initialized state means not attempted.
    kLaneCfgPending = 1u, kLaneCfgAck = 2u, kLaneCfgRejected = 3u, kLaneCfgHostError = 4u,
};

void recordLaneCfg(LaneCfgPhase phase, uint32_t status) {
    const uint64_t value = (static_cast<uint64_t>(phase) << 32u) | status;
    __atomic_store_n(&g.tdmLaneCfgDiag, value, __ATOMIC_RELAXED);
}

uint32_t requestedTdmConfig() {
    return __atomic_load_n(&gTdmLaneMask, __ATOMIC_RELAXED) |
           (__atomic_load_n(&gTdmSyncMode, __ATOMIC_RELAXED) << 8u) |
           (__atomic_load_n(&gTdmDataDelay, __ATOMIC_RELAXED) << 16u);
}

bool openSpeakerGraphs(uint32_t tdmConfig) {
    __atomic_store_n(&g.tdmLaneCfgDiag, 0ull, __ATOMIC_RELAXED);
    enum SetupKind : uint32_t {
        kOpenSpeaker, kCfgSpeakerTail, kOpenPlay, kCfgStream, kCfgShmem, kMap,
        kCfgSpeakerInterface, kCfgSpeakerLane,
    };
    // Keep the old parameter order: interface, lane, clock, media/frame and power.
    const SetupKind steps[] = {kOpenSpeaker, kCfgSpeakerInterface, kCfgSpeakerLane,
                               kCfgSpeakerTail, kOpenPlay, kCfgStream, kCfgShmem, kMap};
    uint8_t pkt[NT01_AR_MAX_PACKET];
    for (SetupKind kind : steps) {
        const uint32_t tok = nextTok();
        uint32_t len = 0u;
        switch (kind) {
        case kOpenSpeaker: len = nt01_ar_open_speaker_device(pkt, sizeof(pkt), tok); break;
        case kCfgSpeakerInterface:
            len = nt01_ar_config_speaker_interface(pkt, sizeof(pkt), tok,
                      static_cast<uint16_t>((tdmConfig >> 8u) & 0xffu),
                      static_cast<uint16_t>(tdmConfig >> 16u));
            break;
        case kCfgSpeakerLane:
            len = nt01_ar_config_speaker_lane(pkt, sizeof(pkt), tok, static_cast<uint16_t>(tdmConfig & 0xffu));
            break;
        case kCfgSpeakerTail: len = nt01_ar_config_speaker_device(pkt, sizeof(pkt), tok); break;
        case kOpenPlay: len = nt01_ar_open_playback_stream(pkt, sizeof(pkt), tok); break;
        case kCfgStream: len = nt01_ar_config_playback_stream(pkt, sizeof(pkt), tok); break;
        case kCfgShmem: len = nt01_ar_config_playback_shmem(pkt, sizeof(pkt), tok); break;
        case kMap: len = nt01_ar_map(pkt, sizeof(pkt), tok, g.dspAddr, kDmaBytes); break;
        }
        if (!len) {
            if (kind == kCfgSpeakerLane) recordLaneCfg(kLaneCfgHostError, -103u); // no packet built
            g.lastCmdFailStep = kind < kCfgSpeakerInterface ? 60u + kind : 68u + (kind - kCfgSpeakerInterface);
            return false;
        }
        Nt01ArAnswer ans = {};
        const uint32_t cmdOp = (kind == kMap) ? NT01_AR_OP_MEM_MAP :
                              (kind == kOpenSpeaker || kind == kOpenPlay) ? NT01_AR_OP_GRAPH_OPEN : NT01_AR_OP_SET_CFG;
        if (kind == kCfgSpeakerLane) recordLaneCfg(kLaneCfgPending, 0u);
        const bool ok = runCommand(len, pkt, cmdOp, tok, &ans, 2000u);
        if (kind == kCfgSpeakerLane) {
            if (ans.result_opcode == NT01_AR_OP_SET_CFG) {
                recordLaneCfg(ok ? kLaneCfgAck : kLaneCfgRejected, ans.status);
            } else {
                recordLaneCfg(kLaneCfgHostError, g.lastGprStatus);
            }
        }
        if (!ok) {
            g.lastCmdFailStep = kind < kCfgSpeakerInterface ? 54u + kind : 66u + (kind - kCfgSpeakerInterface);
            (void)doGraphCmd(NT01_AR_OP_GRAPH_CLOSE, NT01_AR_SG_PLAY, 400u);
            (void)doGraphCmd(NT01_AR_OP_GRAPH_CLOSE, NT01_AR_SG_SPEAKER, 400u);
            return false;
        }
        if (kind == kMap) g.handle = ans.handle;
    }
    __atomic_store_n(&g.tdmApplied, tdmConfig, __ATOMIC_RELAXED);
    g.graphsOpen = 1u;
    g.lastCmdFailStep = 0u;
    __atomic_or_fetch(&g.cb->state, Nt01AudioStateGraphOpen, __ATOMIC_RELAXED);
    nt01_audio_m1[0] = static_cast<int32_t>(g.handle);
    return true;
}

void closeSpeakerGraphs() {
    if (!g.graphsOpen) return;
    (void)graphLifecycle(NT01_AR_OP_GRAPH_STOP);
    (void)doGraphCmd(NT01_AR_OP_GRAPH_CLOSE, NT01_AR_SG_PLAY, 800u);
    (void)doGraphCmd(NT01_AR_OP_GRAPH_CLOSE, NT01_AR_SG_SPEAKER, 800u);
    if (g.handle) {
        uint8_t pkt[NT01_AR_MAX_PACKET];
        const uint32_t tok = nextTok();
        const uint32_t len = nt01_ar_unmap(pkt, sizeof(pkt), tok, g.handle);
        if (len) (void)runCommand(len, pkt, NT01_AR_OP_MEM_UNMAP, tok, nullptr, 800u);
    }
    g.handle = 0u;
    g.graphsOpen = 0u;
    __atomic_store_n(&g.tdmApplied, 0u, __ATOMIC_RELAXED);
    __atomic_and_fetch(&g.cb->state, ~(Nt01AudioStateGraphOpen | Nt01AudioStateGraphRun | Nt01AudioStateOutputRun), __ATOMIC_RELAXED);
}

void powerUpFoundAmps() {
    uint32_t powered = 0u, pllBits = 0u;
    for (unsigned i = 0u; i < NT01_AW882XX_COUNT; ++i) {
        if (!(g.activeMask & (1u << i))) continue;
        uint16_t st = 0u;
        int pllOk = 0;
        const int rc = nt01_aw882xx_power_up_amp(&kAwIo, i, g.chipIds[i], &st, &pllOk);
        g.sysst[i] = st;
        if (rc == 0) powered |= (1u << i);
        if (pllOk) pllBits |= (1u << i);
    }
    g.poweredMask = powered;
    g.pllMaskBits = pllBits;
    nt01_audio_m1[3] = static_cast<int32_t>(powered);
    nt01_audio_m1[4] = static_cast<int32_t>(pllBits);
    __atomic_store_n(&g.cb->amp_powered_mask, powered, __ATOMIC_RELAXED);
}

void powerDownFoundAmps() {
    for (unsigned i = 0u; i < NT01_AW882XX_COUNT; ++i) {
        if (!(g.activeMask & (1u << i))) continue;
        (void)nt01_aw882xx_power_down_amp(&kAwIo, i);
    }
    g.poweredMask = 0u;
    g.pllMaskBits = 0u;
    nt01_audio_m1[3] = 0;
    nt01_audio_m1[4] = 0;
    if (g.cb) __atomic_store_n(&g.cb->amp_powered_mask, 0u, __ATOMIC_RELAXED);
}

uint64_t framesSince(uint64_t anchor, uint64_t now) {
    if (!anchor || now <= anchor || !g.ticksPerFrameQ32) return 0;
    const uint64_t dt = now - anchor;
    if ((g.ticksPerFrameQ32 & 0xffffffffULL) == 0ull && (g.ticksPerFrameQ32 >> 32u) != 0ull) {
        return dt / (g.ticksPerFrameQ32 >> 32u);
    }
    return (dt * static_cast<uint64_t>(kRate)) / (g.timerHz ? g.timerHz : static_cast<uint64_t>(NT01_TIMEBASE_HZ));
}

bool submitPeriod(uint64_t seqId, uint64_t startFrame, bool silence, bool fadeIn) {
    if (!g.dmaVa || !g.handle || g.slotBusy[seqId % kSlots]) return false;
    const uint32_t slotIdx = static_cast<uint32_t>(seqId % kSlots);
    int32_t *dst = reinterpret_cast<int32_t *>(g.dmaVa + slotIdx * kSlotStride);
    const uint32_t tone = __atomic_load_n(&g.toneSel, __ATOMIC_RELAXED);
    const uint32_t gainPct = __atomic_load_n(&g.gainPct, __ATOMIC_RELAXED);
    const uint32_t rmask = __atomic_load_n(&g.slotRightMask, __ATOMIC_RELAXED) & 0xfu;
    uint32_t peak = 0u;

    if (silence) {
        memset(dst, 0, kTdmPeriodBytes);
    } else if (tone >= 1u && tone <= 5u) {
        // Low-volume 750 Hz test tone; tone 2..5 isolate physical TDM slots 0..3.
        for (uint32_t i = 0u; i < kPeriodFrames; ++i) {
            const int16_t s16 = kSine[g.tonePhase & 63u];
            g.tonePhase = (g.tonePhase + 1u) & 63u;
            const int32_t sAmp = static_cast<int32_t>(s16) * static_cast<int32_t>(25u * gainPct) / 10000;
            const int32_t q31 = static_cast<int32_t>(static_cast<uint32_t>(sAmp) << 16u);
            int32_t *f = dst + i * kTdmSlots;
            for (unsigned s = 0u; s < kTdmSlots; ++s) {
                bool on = (tone == 1u) || (tone - 2u == s);
                f[s] = on ? q31 : 0;
            }
            const uint32_t a = (sAmp < 0) ? static_cast<uint32_t>(-sAmp) : static_cast<uint32_t>(sAmp);
            if (a > peak) peak = a;
        }
        if (peak > __atomic_load_n(&g.cb->mix_peak, __ATOMIC_RELAXED)) {
            __atomic_store_n(&g.cb->mix_peak, peak, __ATOMIC_RELAXED);
        }
    } else {
        for (uint32_t i = 0u; i < kPeriodFrames; ++i) {
            const uint32_t idx = static_cast<uint32_t>((startFrame + i) & (kRingFrames - 1u));
            uint32_t pair = 0u;
            uint32_t &ref = *reinterpret_cast<uint32_t *>(&g.outRing[2u * idx]);
            pair = __atomic_exchange_n(&ref, 0u, __ATOMIC_ACQ_REL);
            int32_t l16 = static_cast<int16_t>(pair & 0xffffu);
            int32_t r16 = static_cast<int16_t>(pair >> 16u);
            l16 = (l16 * static_cast<int32_t>(gainPct)) / 100;
            r16 = (r16 * static_cast<int32_t>(gainPct)) / 100;
            if (fadeIn) {
                const int32_t m = static_cast<int32_t>((i * 256u) / kPeriodFrames);
                l16 = (l16 * m) >> 8;
                r16 = (r16 * m) >> 8;
            }
            const uint32_t al = (l16 < 0) ? static_cast<uint32_t>(-l16) : static_cast<uint32_t>(l16);
            const uint32_t ar = (r16 < 0) ? static_cast<uint32_t>(-r16) : static_cast<uint32_t>(r16);
            if (al > peak) peak = al;
            if (ar > peak) peak = ar;
            const int32_t l32 = static_cast<int32_t>(static_cast<uint32_t>(l16) << 16u);
            const int32_t r32 = static_cast<int32_t>(static_cast<uint32_t>(r16) << 16u);
            int32_t *f = dst + i * kTdmSlots;
            for (unsigned s = 0u; s < kTdmSlots; ++s) {
                f[s] = (rmask & (1u << s)) ? r32 : l32;
            }
        }
        if (peak > __atomic_load_n(&g.cb->mix_peak, __ATOMIC_RELAXED)) {
            __atomic_store_n(&g.cb->mix_peak, peak, __ATOMIC_RELAXED);
        }
    }

    cleanDcache(dst, kTdmPeriodBytes);
    uint8_t pkt[NT01_AR_MAX_PACKET];
    const uint32_t seq32 = static_cast<uint32_t>(seqId & 0xffffffffu);
    const uint32_t len = nt01_ar_write(pkt, sizeof(pkt), seq32,
                                       g.dspAddr + static_cast<uint64_t>(slotIdx) * kSlotStride,
                                       g.handle, kTdmPeriodBytes);
    if (!len || len > NT01_ADSP_MAX_MESSAGE) return false;
    if (nt01_adsp_send(g.chan, pkt, len) != 0) return false;
    g.slotBusy[slotIdx] = 1u;
    g.slotToken[slotIdx] = seq32;
    g.inFlight += 1u;
    g.sentPeriods += 1u;
    nt01_audio_m1[6] = static_cast<int32_t>(g.sentPeriods);
    return true;
}

void startPlayback() {
    if (g.running || !g.graphsOpen || !g.smmuOk || !g.chanUp) return;
    if (!graphLifecycle(NT01_AR_OP_GRAPH_PREPARE) || !graphLifecycle(NT01_AR_OP_GRAPH_START)) {
        g.lastCmdFailStep = 70u;
        (void)graphLifecycle(NT01_AR_OP_GRAPH_STOP);
        g.graphsRunning = 0u;
        return;
    }
    g.graphsRunning = 1u;
    IOSleep(5);  // allow LPASS Primary TDM BCLK/WS to stabilize before amp PLL
    powerUpFoundAmps();

    memset(g.outRing, 0, kRingFrames * NT01_AUDIO_OUT_CHANNELS * sizeof(int16_t));
    __atomic_store_n(&g.cb->out_written, 0ULL, __ATOMIC_RELAXED);
    __atomic_store_n(&g.cb->out_read_frame, 0ULL, __ATOMIC_RELAXED);
    __atomic_store_n(&g.cb->out_late, 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&g.cb->underruns, 0u, __ATOMIC_RELAXED);
    uint64_t anchor = g.pendingAnchorSet ? g.pendingAnchor : mach_absolute_time();
    if (!anchor) anchor = mach_absolute_time();
    __atomic_store_n(&g.cb->out_anchor_host, anchor, __ATOMIC_RELEASE);
    g.pendingAnchorSet = 0u;

    g.readFrame = 0ull;
    g.nextSeqId = 0ull;
    g.inFlight = 0u;
    memset(g.slotBusy, 0, sizeof(g.slotBusy));
    g.dmaLatched = 0u;
    g.idleSilence = 0u;
    g.running = 1u;
    const uint64_t t = nowMs();
    g.lastProgressMs = t;
    g.lastOutWriteChangeMs = t;
    g.lastOutWrittenSeen = 0ull;
    g.outputStartMs = t;
    g.idleSinceMs = t;
    g.lastDonePeriods = g.donePeriods;
    __atomic_fetch_add(&g.cb->starts, 1u, __ATOMIC_RELAXED);
    __atomic_or_fetch(&g.cb->state, (Nt01AudioStateGraphRun | Nt01AudioStateOutputRun), __ATOMIC_RELAXED);
    setStage(8);  // graphs running; pwr and pll show per-amp readiness
}

void stopPlayback(bool closeAfter) {
    if (!g.running && !g.graphsRunning) {
        if (closeAfter) closeSpeakerGraphs();
        return;
    }
    g.running = 0u;
    // Power down amplifiers BEFORE stopping TDM clocks (order matters for clean mute).
    powerDownFoundAmps();
    if (g.graphsRunning) {
        (void)graphLifecycle(NT01_AR_OP_GRAPH_STOP);  // PLAY then SPEAKER
        g.graphsRunning = 0u;
    }
    __atomic_and_fetch(&g.cb->state, ~(Nt01AudioStateOutputRun | Nt01AudioStateGraphRun), __ATOMIC_RELAXED);
    __atomic_fetch_add(&g.cb->stops, 1u, __ATOMIC_RELAXED);
    g.inFlight = 0u;
    memset(g.slotBusy, 0, sizeof(g.slotBusy));
    if (closeAfter) closeSpeakerGraphs();
    else setStage(g.graphsOpen ? 6 : 2);
}

void pumpSpeaker() {
    if (!g.running) return;
    for (unsigned guard = 0u; guard < 8u && g.running && g.inFlight < kInFlight; ++guard) {
        const uint32_t tone = __atomic_load_n(&g.toneSel, __ATOMIC_RELAXED);
        if (tone >= 1u && tone <= 5u) {
            if (!submitPeriod(g.nextSeqId, 0ull, false, false)) break;
            g.nextSeqId += 1u;
            g.idleSinceMs = nowMs();
            sampleTdmPins();
            continue;
        }

        const uint64_t now = mach_absolute_time();
        const uint64_t elapsed = framesSince(g.cb->out_anchor_host, now);
        bool fade = false;
        if (!g.dmaLatched) {
            if (elapsed < NT01_AUDIO_READ_LAG_FRAMES) {
                if (!submitPeriod(g.nextSeqId, 0ull, true, false)) break;
                g.nextSeqId += 1u;
                continue;
            }
            g.readFrame = elapsed - NT01_AUDIO_READ_LAG_FRAMES;
            g.dmaLatched = 1u;
            fade = true;
        }
        if (g.idleSilence) {
            g.readFrame = (elapsed > NT01_AUDIO_READ_LAG_FRAMES) ? (elapsed - NT01_AUDIO_READ_LAG_FRAMES) : 0ull;
            g.idleSilence = 0u;
            g.resyncs += 1u;
            fade = true;
        }

        const uint32_t wantUser = __atomic_load_n(&g.wantOutput, __ATOMIC_RELAXED);
        if (!wantUser) {
            if (!submitPeriod(g.nextSeqId, 0ull, true, false)) break;
            g.nextSeqId += 1u;
            g.idleSilence = 1u;
            __atomic_store_n(&g.cb->out_read_frame, g.readFrame, __ATOMIC_RELAXED);
            continue;
        }

        const uint64_t wEnd = __atomic_load_n(&g.cb->out_written, __ATOMIC_RELAXED);
        if (wEnd > g.readFrame && (wEnd - g.readFrame) > (kRingFrames / 2u)) {
            g.readFrame = wEnd - (kRingFrames / 4u);
            g.resyncs += 1u;
            __atomic_store_n(&g.cb->resyncs, g.resyncs, __ATOMIC_RELAXED);
        }
        if (g.readFrame + kPeriodFrames > wEnd) {
            // Underrun: play silence and hold readFrame so written samples are never skipped.
            if (!submitPeriod(g.nextSeqId, 0ull, true, false)) break;
            g.nextSeqId += 1u;
            g.underruns += 1u;
            __atomic_store_n(&g.cb->underruns, g.underruns, __ATOMIC_RELAXED);
            continue;
        }

        if (!submitPeriod(g.nextSeqId, g.readFrame, false, fade)) break;
        g.nextSeqId += 1u;
        g.readFrame += kPeriodFrames;
        __atomic_store_n(&g.cb->out_read_frame, g.readFrame, __ATOMIC_RELAXED);
    }
    if (g.donePeriods != g.lastDonePeriods) {
        g.lastDonePeriods = g.donePeriods;
        g.lastProgressMs = nowMs();
    }
}

void refreshAmpStatus() {
    uint32_t pllBits = 0u;
    for (unsigned i = 0u; i < NT01_AW882XX_COUNT; ++i) {
        if (!(g.activeMask & (1u << i))) continue;
        const uint8_t addr = nt01_aw882xx_addrs[i];
        uint16_t st = 0u, in = 0u;
        if (nt01_aw882xx_read_status(&kAwIo, addr, &st, nullptr) == 0) {
            g.sysst[i] = st;
            if (nt01_aw_pll_locked(g.chipIds[i], st)) pllBits |= (1u << i);
        }
        if (nt01_aw882xx_read_status(&kAwIo, addr, nullptr, &in) == 0) g.sysint[i] = in;
    }
    g.pllMaskBits = pllBits;
    nt01_audio_m1[4] = static_cast<int32_t>(pllBits);
}

void stepAudioStateMachine(uint32_t mode) {
    drainRxNow();
    const uint64_t now = nowMs();

    // Track liveness of PCM writes from HAL to protect against a crashed client.
    const uint64_t wWritten = g.cb ? __atomic_load_n(&g.cb->out_written, __ATOMIC_RELAXED) : 0ull;
    if (wWritten != g.lastOutWrittenSeen) {
        g.lastOutWrittenSeen = wWritten;
        g.lastOutWriteChangeMs = now;
    }

    if (__atomic_exchange_n(&g.wantReprobe, 0u, __ATOMIC_ACQ_REL)) {
        if (g.running || g.graphsRunning) stopPlayback(true);
        if (mode >= 2u) closeSpeakerGraphs();
        g.spfReady = 0u;
        probeAndInitAmps(mode >= 2u);
        g.lastRetryMs = 0ull;
    }

    if (mode < 2u) return;  // audio=1: read-only ID probe only

    if (!g.activeMask) {
        setStage(-20);
        return;
    }
    if (!g.smmuOk) {
        if (now >= g.lastRetryMs) {
            if (!setupSmmu()) {
                g.lastRetryMs = now + 2000ull;
                setStage(-12);
            } else {
                setStage(4);
            }
        }
        return;
    }
    if (!g.chan) {
        setStage(-13);
        return;
    }
    if (!__atomic_load_n(&g.chanUp, __ATOMIC_ACQUIRE)) {
        if (g.running || g.graphsRunning) stopPlayback(false);
        g.spfReady = 0u;
        setStage(3);  // waiting for adsp_apps GLINK channel up
        return;
    }
    if (!g.spfReady) {
        if (now >= g.spfNextRetryMs) {
            uint8_t pkt[NT01_AR_MAX_PACKET];
            const uint32_t tok = nextTok();
            const uint32_t len = nt01_ar_spf_query(pkt, sizeof(pkt), tok);
            Nt01ArAnswer ans;
            const bool ok = runCommand(len, pkt, NT01_GPR_OP_APM_GET_SPF_STATE, tok, &ans, 350u);
            nt01_audio_m1[7] = static_cast<int32_t>(g.lastGprStatus);
            if (ok && ans.status == 1u) {
                g.spfReady = 1u;
                nt01_audio_m1[1] = 1;
                setStage(5);  // SPF ready
            } else {
                g.spfNextRetryMs = now + 500ull;
                setStage(-31);
            }
        }
        return;
    }
    if (!g.tlmmTdm.va) {
        setupTdmPins();
        if (!g.tlmmTdm.va) {
            setStage(-14);
            return;
        }
    }
    const uint32_t tdmConfig = requestedTdmConfig();
    if (g.graphsOpen && tdmConfig != __atomic_load_n(&g.tdmApplied, __ATOMIC_RELAXED)) {
        // Serialize with playback on this worker: mute, stop, close, then reopen.
        stopPlayback(true);
        g.lastRetryMs = 0ull;
    }
    if (!g.graphsOpen) {
        if (now < g.lastRetryMs) return;
        if (openSpeakerGraphs(tdmConfig)) {
            g.graphFailCount = 0u;
            g.lastRetryMs = 0ull;
            setStage(6);  // graphs open, idle
        } else {
            g.graphFailCount += 1u;
            g.lastRetryMs = now + ((g.graphFailCount < 5u) ? 1500ull : 10000ull);
            setStage(-30);
        }
        return;
    }

    const uint32_t wantUserRaw = __atomic_load_n(&g.wantOutput, __ATOMIC_RELAXED);
    const uint32_t tone = __atomic_load_n(&g.toneSel, __ATOMIC_RELAXED);
    // If HAL set wantOutput but stopped delivering PCM for >2.5s (crashed client), treat as stopped.
    const bool pcmFresh = ((now - g.lastOutWriteChangeMs) < 2500ull) || ((now - g.outputStartMs) < 2500ull);
    const bool wantUser = (wantUserRaw != 0u) && (pcmFresh || !g.running);
    const bool keepHold = (__atomic_load_n(&g.keepAlive, __ATOMIC_RELAXED) != 0u);

    if (!g.running) {
        if (tone >= 1u || wantUser) {
            startPlayback();
            if (!g.running) g.lastRetryMs = now + 1000ull;
        } else {
            setStage(6);
        }
        return;
    }

    if (g.inFlight > 0u && (now - g.lastProgressMs) > 1500ull) {
        g.dmaStalls += 1u;
        nt01_audio_m1[14] = static_cast<int32_t>(g.dmaStalls);
        stopPlayback(false);
        return;
    }

    if (tone >= 1u) {
        g.idleSinceMs = now;
    } else if (!wantUserRaw && !wantUser) {
        if (g.idleSinceMs == 0ull) g.idleSinceMs = now;
    } else {
        g.idleSinceMs = now;
    }

    const bool keepWindow = (g.idleSinceMs != 0ull && (now - g.idleSinceMs) < kKeepMs);
    if (tone == 0u && !wantUser && !keepWindow && !keepHold) {
        stopPlayback(false);
        return;
    }

    pumpSpeaker();
    if (now - g.lastStatusMs >= 1000ull) {
        g.lastStatusMs = now;
        refreshAmpStatus();
    }
}

void audioWorker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "nt01-audio");
    IOSleep(500);  // allow core display/IOKit bring-up to settle

    // Publish IOKit service early so HAL can map control & ring pages; state flags show readiness.
    (void)nt01_audio_service_register();

    unsigned mode = 2u;
    PE_parse_boot_argn("audio", &mode, sizeof(mode));
    __atomic_store_n(&gAudioMode, mode, __ATOMIC_RELEASE);

    while (!setupI2c0Hub()) {
        setStage(-10);
        sleepSliceMs(500u);
    }

    probeAndInitAmps(mode >= 2u);
    if (mode >= 2u && g.activeMask) {
        setupTdmPins();
        // Idle baseline snapshot (no graph running yet) to compare against tone-time samples.
        sampleTdmPins();
        for (unsigned i = 0u; i < kTdmPinCount; ++i) {
            g.tdmIdleOnes[i] = g.tdmPinOnes[i];
            g.tdmIdleEdges[i] = g.tdmPinEdges[i];
        }
        (void)setupSmmu();
        if (!g.smmuOk) setStage(-12);
    }

    for (;;) {
        stepPrmDiagnostic(mode);
        stepAudioStateMachine(mode);
        const uint32_t tone = __atomic_load_n(&g.toneSel, __ATOMIC_RELAXED);
        const uint32_t want = __atomic_load_n(&g.wantOutput, __ATOMIC_RELAXED);
        uint32_t sleepMs = 100u;
        if (g.running && g.inFlight < kInFlight) sleepMs = 1u;
        else if (g.running) sleepMs = 4u;
        else if (tone || want || __atomic_load_n(&g.wantReprobe, __ATOMIC_RELAXED)) sleepMs = 10u;
        if (gCapture.report.active) sleepMs = 1u;
        sleepSliceMs(sleepMs);
    }
}

bool allocSharedBuffers() {
    const IOOptionBits shared = static_cast<IOOptionBits>(kIODirectionInOut) |
                                static_cast<IOOptionBits>(kIOMemoryKernelUserShared);
    g.ctlDesc = IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, shared, 4096u, 4096u);
    g.outDesc = IOBufferMemoryDescriptor::inTaskWithOptions(
        kernel_task, shared, kRingFrames * NT01_AUDIO_OUT_CHANNELS * 2u, 4096u);
    g.inDesc = IOBufferMemoryDescriptor::inTaskWithOptions(
        kernel_task, shared, kRingFrames * NT01_AUDIO_IN_CHANNELS * 2u, 4096u);
    if (!g.ctlDesc || !g.outDesc || !g.inDesc) return false;

    g.cb = static_cast<Nt01AudioControl *>(g.ctlDesc->getBytesNoCopy());
    g.outRing = static_cast<int16_t *>(g.outDesc->getBytesNoCopy());
    g.inRing = static_cast<int16_t *>(g.inDesc->getBytesNoCopy());
    if (!g.cb || !g.outRing || !g.inRing) return false;

    memset(g.cb, 0, 4096u);
    memset(g.outRing, 0, kRingFrames * NT01_AUDIO_OUT_CHANNELS * 2u);
    memset(g.inRing, 0, kRingFrames * NT01_AUDIO_IN_CHANNELS * 2u);

    mach_timebase_info_data_t tb = {0, 0};
    clock_timebase_info(&tb);
    g.timerHz = (tb.numer && tb.denom) ? (1000000000ULL * tb.denom) / tb.numer : NT01_TIMEBASE_HZ;
    g.ticksPerFrameQ32 = (g.timerHz << 32u) / kRate;
    if (!g.ticksPerFrameQ32) g.ticksPerFrameQ32 = 500ULL << 32u;

    g.cb->rate = kRate;
    g.cb->out_channels = NT01_AUDIO_OUT_CHANNELS;
    g.cb->in_channels = NT01_AUDIO_IN_CHANNELS;
    g.cb->period_frames = kPeriodFrames;
    g.cb->ring_frames = kRingFrames;
    g.cb->tdm_slots = kTdmSlots;
    g.cb->slot_mask = NT01_AR_TDM_SLOT_MASK;
    g.cb->lead_frames = NT01_AUDIO_READ_LAG_FRAMES;
    g.cb->zts_period_frames = NT01_AUDIO_ZTS_PERIOD_FRAMES;
    g.cb->hal_volume_milli = 1000u;
    g.cb->ticks_per_frame_q32 = g.ticksPerFrameQ32;
    g.cb->version = NT01_AUDIO_VERSION;
    __atomic_store_n(&g.cb->magic, NT01_AUDIO_MAGIC, __ATOMIC_RELEASE);
    return true;
}

int audioSysctlString(struct sysctl_oid *oid, void *, int, struct sysctl_req *req) {
    const uint64_t laneCfg = __atomic_load_n(&g.tdmLaneCfgDiag, __ATOMIC_RELAXED);
    const uint32_t tdmApplied = __atomic_load_n(&g.tdmApplied, __ATOMIC_RELAXED);
    char buf[1024];
    snprintf(buf, sizeof(buf),
             "md=%u st=%d i2c=%u cfg=%08x fnd=%x cm=%x am=%x pll=%x "
             "pwr=%x id0=%04x id1=%04x id2=%04x id3=%04x s0=%04x s1=%04x s2=%04x "
             "s3=%04x i0=%04x i1=%04x i2=%04x i3=%04x chUp=%u adSt=%d spf=%u "
             "go=%u gr=%u h=%x step=%u gSt=%x serr=%x sm=%x snt=%u "
             "dn=%u fl=%u we=%u os=%u rs=%u tls=%u pk=%u ie=%u "
             "ierr=%x urx=%u tn=%u rm=%u gn=%u cbW=%llu cbR=%llu "
             "pcfg=%04x/%04x/%04x/%04x pone=%u/%u/%u/%u pns=%u "
             "pedge=%u/%u/%u/%u ptk=%u/%u/%u/%u iedge=%u/%u/%u/%u ione=%u/%u/%u/%u "
             "lc=%u/%08x pins=%u/%u/%u/%u tdm=%u/%u/%u",
             (unsigned)__atomic_load_n(&gAudioMode, __ATOMIC_RELAXED),
             (int)__atomic_load_n(&nt01_audio_stats[0], __ATOMIC_RELAXED),
             (unsigned)g.i2cReady,
             (unsigned)__atomic_load_n(&nt01_audio_stats[1], __ATOMIC_RELAXED),
             (unsigned)g.foundMask,
             (unsigned)g.cfgMask,
             (unsigned)g.activeMask,
             (unsigned)g.pllMaskBits,
             (unsigned)g.poweredMask,
             (unsigned)g.chipIds[0],
             (unsigned)g.chipIds[1],
             (unsigned)g.chipIds[2],
             (unsigned)g.chipIds[3],
             (unsigned)g.sysst[0],
             (unsigned)g.sysst[1],
             (unsigned)g.sysst[2],
             (unsigned)g.sysst[3],
             (unsigned)g.sysint[0],
             (unsigned)g.sysint[1],
             (unsigned)g.sysint[2],
             (unsigned)g.sysint[3],
             (unsigned)__atomic_load_n(&g.chanUp, __ATOMIC_RELAXED),
             (int)nt01_adsp_stats[0],
             (unsigned)g.spfReady,
             (unsigned)g.graphsOpen,
             (unsigned)g.graphsRunning,
             (unsigned)g.handle,
             (unsigned)g.lastCmdFailStep,
             (unsigned)g.lastGprStatus,
             (unsigned)g.smmuStageErr,
             (unsigned)g.smmuMask,
             (unsigned)g.sentPeriods,
             (unsigned)g.donePeriods,
             (unsigned)g.inFlight,
             (unsigned)g.writeStatusErr,
             (unsigned)g.underruns,
             (unsigned)g.resyncs,
             (unsigned)g.dmaStalls,
             (unsigned)(g.cb ? __atomic_load_n(&g.cb->mix_peak, __ATOMIC_RELAXED) : 0u),
             (unsigned)g.i2cErrors,
             (unsigned)g.lastI2cErrStatus,
             (unsigned)g.unmatchedRx,
             (unsigned)__atomic_load_n(&g.toneSel, __ATOMIC_RELAXED),
             (unsigned)__atomic_load_n(&g.slotRightMask, __ATOMIC_RELAXED),
             (unsigned)__atomic_load_n(&g.gainPct, __ATOMIC_RELAXED),
             (unsigned long long)(g.cb ? __atomic_load_n(&g.cb->out_written, __ATOMIC_RELAXED) : 0ull),
             (unsigned long long)(g.cb ? __atomic_load_n(&g.cb->out_read_frame, __ATOMIC_RELAXED) : 0ull),
             (unsigned)g.tdmPinCfg[0], (unsigned)g.tdmPinCfg[1], (unsigned)g.tdmPinCfg[2], (unsigned)g.tdmPinCfg[3],
             (unsigned)g.tdmPinOnes[0], (unsigned)g.tdmPinOnes[1], (unsigned)g.tdmPinOnes[2], (unsigned)g.tdmPinOnes[3],
             (unsigned)g.tdmPinSamples,
             (unsigned)g.tdmPinEdges[0], (unsigned)g.tdmPinEdges[1], (unsigned)g.tdmPinEdges[2], (unsigned)g.tdmPinEdges[3],
             (unsigned)g.tdmPinTicks[0], (unsigned)g.tdmPinTicks[1], (unsigned)g.tdmPinTicks[2], (unsigned)g.tdmPinTicks[3],
             (unsigned)g.tdmIdleEdges[0], (unsigned)g.tdmIdleEdges[1], (unsigned)g.tdmIdleEdges[2], (unsigned)g.tdmIdleEdges[3],
             (unsigned)g.tdmIdleOnes[0], (unsigned)g.tdmIdleOnes[1], (unsigned)g.tdmIdleOnes[2], (unsigned)g.tdmIdleOnes[3],
             (unsigned)(laneCfg >> 32u), (unsigned)(uint32_t)laneCfg,
             (unsigned)kTdmPins[0], (unsigned)kTdmPins[1], (unsigned)kTdmPins[2], (unsigned)kTdmPins[3],
             (unsigned)(tdmApplied & 0xffu), (unsigned)((tdmApplied >> 8u) & 0xffu),
             (unsigned)(tdmApplied >> 16u));
    (void)oid;
    return SYSCTL_OUT(req, buf, strlen(buf) + 1u);
}

typedef struct { volatile uint32_t *field; uint32_t lo, hi; } AudioIntCtlRange;
AudioIntCtlRange gGainRange, gToneRange, gRmaskRange, gForceRange, gKeepRange;
AudioIntCtlRange gLaneMaskRange, gSyncModeRange, gDataDelayRange;

int audioBoundedIntSysctl(struct sysctl_oid *oid, void *arg1, int, struct sysctl_req *req) {
    AudioIntCtlRange *r = static_cast<AudioIntCtlRange *>(arg1);
    if (!r || !r->field) return EINVAL;
    int val = static_cast<int>(__atomic_load_n(r->field, __ATOMIC_RELAXED));
    const int err = sysctl_handle_int(oid, &val, 0, req);
    if (err || !req->newptr) return err;
    if (val < static_cast<int>(r->lo) || val > static_cast<int>(r->hi)) return EINVAL;
    __atomic_store_n(r->field, static_cast<uint32_t>(val), __ATOMIC_RELAXED);
    if (r->field == &g.gainPct || r->field == &g.toneSel || r->field == &gTdmLaneMask ||
        r->field == &gTdmSyncMode || r->field == &gTdmDataDelay) wakeWorker();
    return 0;
}

int audioReprobeSysctl(struct sysctl_oid *oid, void *, int, struct sysctl_req *req) {
    int val = 0;
    const int err = sysctl_handle_int(oid, &val, 0, req);
    if (err || !req->newptr) return err;
    if (val == 1) {
        __atomic_store_n(&g.wantReprobe, 1u, __ATOMIC_RELEASE);
        wakeWorker();
        return 0;
    }
    return val == 0 ? 0 : EINVAL;
}

int queueDiagnostic(uint32_t command) {
    if (!g.stateLock || __atomic_load_n(&gAudioMode, __ATOMIC_ACQUIRE) < 2u) return ENXIO;
    uint32_t idle = 0u;
    if (!__atomic_compare_exchange_n(&gPrm.command, &idle, command, false,
                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return EBUSY;
    wakeWorker();
    return 0;
}

int capTestSysctl(struct sysctl_oid *oid, void *, int, struct sysctl_req *req) {
    int val = 0;
    const int err = sysctl_handle_int(oid, &val, 0, req);
    if (err || !req->newptr || !val) return err;
    if (val != 3 && val != 4 && val != 10 && val != 13 && val != 14 && val != 24) return EINVAL;
    if (!g.stateLock) return ENXIO;
    IOLockLock(g.stateLock);
    const bool blocked = gCapPublished.blocked != 0u;
    IOLockUnlock(g.stateLock);
    if (blocked) return EIO;
    return queueDiagnostic(val == 3 ? kDiagCapture3 : val == 4 ? kDiagCapture4 :
                           val == 10 ? kDiagCaptureTxProbe :
                           val == 13 ? kDiagCaptureClock3 : val == 14 ? kDiagCaptureClock4 : kDiagCaptureAmic1);
}

int capDiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    Nt01CapReport r{};
    if (g.stateLock) {
        IOLockLock(g.stateLock);
        r = gCapPublished;
        IOLockUnlock(g.stateLock);
    }
    const auto &pre = r.clk.tx_pre;
    const auto &post = r.clk.tx_post;
    char buf[960];
    const int len = snprintf(buf, sizeof(buf),
             "scope=cap-dma run=%u active=%u intf=%u stage=%u rc=%d fail=%u dsp=%08x "
             "cleanup=%u/%08x ack=%08x held=%x blocked=%u handle=%08x "
             "sent=%u done=%u flight=%u max=%u bytes=%u ignored=%u cancelled=%u "
             "fsr=%08x elapsed_ms=%u span_ms=%u max_gap_ms=%u ign=%u/%u/%08x/%08x/%08x "
             "clocked=%u clk_rc=%d clk_restored=%u clk_held=%u clk_pending=%08x "
             "clk_fail=%u/%u/%u/%04x/%08x/%08x/%08x tx_probe=%u tx_valid=%02x/%02x "
             "tx_pre=%08x/%08x/%08x/%08x/%08x/%08x/%08x "
             "tx_post=%08x/%08x/%08x/%08x/%08x/%08x/%08x",
             r.run, r.active, r.intf, r.stage, r.rc, r.failed_stage, r.dsp_status,
             r.cleanup_stage, r.cleanup_status, r.ack_mask, r.held, r.blocked, r.handle,
             r.sent, r.done, r.flight, r.high_water, r.last_bytes, r.ignored, r.cancelled,
             r.fsr, r.elapsed_ms, r.span_ms, r.max_gap_ms,
             r.ign_stage, r.ign_len, r.ign_src, r.ign_op, r.ign_w0,
             r.clocked, r.clk.rc, r.clk.restored, r.clk.held, r.clk.pending,
             r.clk.failure.phase, r.clk.failure.idx, r.clk.failure.macro, r.clk.failure.off,
             r.clk.failure.saved, r.clk.failure.exp, r.clk.failure.got,
             r.tx_probe, pre.valid, post.valid,
             pre.words[0], pre.words[1], pre.words[2], pre.words[3], pre.words[4], pre.words[5], pre.words[6],
             post.words[0], post.words[1], post.words[2], post.words[3], post.words[4], post.words[5], post.words[6]);
    if (len < 0 || static_cast<size_t>(len) >= sizeof(buf)) return ENOSPC;
    return SYSCTL_OUT(req, buf, static_cast<size_t>(len) + 1u);
}

int micDiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    MicDiag r{};
    if (g.stateLock) {
        IOLockLock(g.stateLock);
        r = gMicPublished;
        IOLockUnlock(g.stateLock);
    }
    const auto &p = r.pcm;
    const auto &c = r.cap;
    const int dc = p.samples ? static_cast<int>(1000 * p.sum / p.samples) : 0;
    const unsigned dcAbs = static_cast<unsigned>(dc < 0 ? -dc : dc);
    const unsigned mean = p.samples ? static_cast<unsigned>(1000 * p.abs_sum / p.samples) : 0u;
    const unsigned complete = !c.active && !c.rc && c.done == NT01_CAP_PERIODS && p.samples == NT01_AR_RATE;
    char buf[512];
    const int len = snprintf(buf, sizeof(buf),
        "scope=amic1 bob1=untouched run=%u active=%u intf=%u rc=%d clk_rc=%d cold=%u swr=%u/%d "
        "fault=%04x sub=%02x exp=%08x got=%08x undo=%02x/%04x/%08x/%08x "
        "id=%012llx complete=%u restored=%u held=%x/%u pending=%08x blocked=%u "
        "samples=%u nonzero=%u min=%d max=%d peak=%u dc_mean=%s%u.%03u abs_mean=%u.%03u first4=%d,%d,%d,%d",
        c.run, c.active, c.intf, c.rc, c.clk.rc, r.coldStage, r.stage, r.rc,
        r.fault.reg, unsigned(r.fault.sub), r.fault.exp, r.fault.got,
        unsigned(r.undo.sub), r.undo.reg, r.undo.exp, r.undo.got,
        static_cast<unsigned long long>(r.id), complete, c.clk.restored, c.held, c.clk.held, c.clk.pending, c.blocked,
        p.samples, p.nonzero, p.min, p.max, p.peak, dc < 0 ? "-" : "", dcAbs / 1000u, dcAbs % 1000u,
        mean / 1000u, mean % 1000u, p.first4[0], p.first4[1], p.first4[2], p.first4[3]);
    if (len < 0 || static_cast<size_t>(len) >= sizeof(buf)) return ENOSPC;
    return SYSCTL_OUT(req, buf, static_cast<size_t>(len) + 1u);
}

int lpassTestSysctl(struct sysctl_oid *oid, void *, int, struct sysctl_req *req) {
    int val = 0;
    const int err = sysctl_handle_int(oid, &val, 0, req);
    if (err || !req->newptr || !val) return err;
    if (val != 1 && val != 2) return EINVAL;
    return queueDiagnostic(val == 1 ? kDiagClocks : kDiagRelease);
}

int swrTestSysctl(struct sysctl_oid *oid, void *, int, struct sysctl_req *req) {
    int val = 0;
    const int err = sysctl_handle_int(oid, &val, 0, req);
    if (err || !req->newptr || !val) return err;
    return val == 1 ? queueDiagnostic(kDiagSwr) : EINVAL;
}

int swrColdTestSysctl(struct sysctl_oid *oid, void *, int, struct sysctl_req *req) {
    int val = 0;
    const int err = sysctl_handle_int(oid, &val, 0, req);
    if (err || !req->newptr || !val) return err;
    if (val == 2) return queueDiagnostic(kDiagSwrId);
    return val == 1 ? queueDiagnostic(kDiagSwrCold) : EINVAL;
}

int swrColdDiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    ColdSwrReport c{};
    if (g.stateLock) {
        IOLockLock(g.stateLock);
        c = gSwrColdReport;
        IOLockUnlock(g.stateLock);
    }
    const auto &d = c.detail;
    char buf[640];
    snprintf(buf, sizeof(buf),
             "scope=swr-cold run=%u scanned=%u prm=%d rc=%d stage=%u restored=%u "
             "dev=%u id=%012llx ver=%08x params=%08x comp=%08x link=%08x intr=%08x "
             "status=%08x/%08x tx_rc=%d gpio=%08x/%08x va=%x/%x/%x/%x "
             "lpi=%x/%x/%x/%x io=%u:%x:%u "
             "scp=%012llx n=%u cmd_rc=%d cmd=%08x fifo=%08x irq=%08x reply=%08x",
             c.run, c.scanned, c.prmRc, int(c.scanRc), d.stage, unsigned(d.restored),
             c.scanned && d.tx_result == Nt01MicProbeOk ? unsigned(d.tx.device_num) : 0u,
             c.scanned && d.tx_result == Nt01MicProbeOk
                 ? static_cast<unsigned long long>(d.tx.confirmed_adr) : 0ull,
             d.hw_version, d.comp_params, d.comp_status, d.link_status, d.intr_status,
             d.tx.initial_slave_status, d.tx.last_slave_status, int(d.tx_result),
             d.saved_gpio[0], d.saved_gpio[1],
             d.saved_va[0], d.saved_va[1], d.saved_va[2], d.saved_va[3],
             d.saved_lpi[0], d.saved_lpi[1], d.saved_lpi[2], d.saved_lpi[3],
             unsigned(d.io_window), d.io_offset, unsigned(d.io_write),
             static_cast<unsigned long long>(d.scp_adr), unsigned(d.scp_count),
             d.cmd.command ? int(d.cmd_result) : int(Nt01SwrCmdInvalid),
             d.cmd.command, d.cmd.status, d.cmd.intr, d.cmd.reply);
    return SYSCTL_OUT(req, buf, strlen(buf) + 1u);
}

int swrDiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    PassiveSwrReport p{};
    if (g.stateLock) {
        IOLockLock(g.stateLock);
        p = gSwrReport;
        IOLockUnlock(g.stateLock);
    }
    const auto &d = p.detail;
    const auto &a = d.before.value;
    const auto &b = d.after.value;
    char buf[512];
    snprintf(buf, sizeof(buf), "scope=swr-passive run=%u scanned=%u prm=%d scan=%d gate=%d "
             "stable=%u tried_tx=%u tx_rc=%d dev=%u id=%012llx ver=%08x status=%08x/%08x "
             "valid=%02x/%02x reset=%08x:%u/%08x:%u va=%x/%x tx=%x/%x "
             "comp=%x/%x ee=%x/%x link=%x/%x io=%u:%x",
             p.run, p.scanned, p.prmRc, int(p.scanRc), int(d.gate),
             unsigned(d.stable), unsigned(d.attempted_tx), int(d.tx_result),
             p.scanned && p.scanRc == Nt01SwrPassiveOk ? unsigned(d.tx.device_num) : 0u,
             p.scanned && p.scanRc == Nt01SwrPassiveOk
                 ? static_cast<unsigned long long>(d.tx.confirmed_adr) : 0ull,
             a[Nt01SwrFieldVersion], d.tx.initial_slave_status, d.tx.last_slave_status,
             d.before.valid, d.after.valid, a[Nt01SwrFieldResetCfg], a[Nt01SwrFieldResetLatch],
             b[Nt01SwrFieldResetCfg], b[Nt01SwrFieldResetLatch],
             a[Nt01SwrFieldVaControl], b[Nt01SwrFieldVaControl],
             a[Nt01SwrFieldTxControl], b[Nt01SwrFieldTxControl],
             a[Nt01SwrFieldConfig], b[Nt01SwrFieldConfig], a[Nt01SwrFieldOwner], b[Nt01SwrFieldOwner],
             a[Nt01SwrFieldLink], b[Nt01SwrFieldLink], unsigned(d.io_window), d.io_offset);
    return SYSCTL_OUT(req, buf, strlen(buf) + 1u);
}

int lpassDiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    PrmReport p{};
    if (g.stateLock) {
        IOLockLock(g.stateLock);
        p = gPrm.report;
        IOLockUnlock(g.stateLock);
    }
    char buf[224];
    snprintf(buf, sizeof(buf),
             "scope=prm-only cmd=%u epoch=%llu up=%u seq=%u rc=%d acquire=%d release=%d "
             "held=%u pending=%u fw=%08x",
             (unsigned)__atomic_load_n(&gPrm.command, __ATOMIC_ACQUIRE),
             (unsigned long long)p.epoch, (unsigned)__atomic_load_n(&g.chanUp, __ATOMIC_ACQUIRE),
             p.token, p.result, p.acquire, p.release, p.held, p.pending, p.firmware);
    return SYSCTL_OUT(req, buf, strlen(buf) + 1u);
}

void registerLpassSysctl(struct sysctl_oid &oid, const char *name, const char *desc, int kind,
                        const char *fmt, int (*handler)(struct sysctl_oid *, void *, int, struct sysctl_req *)) {
    oid.oid_parent = &sysctl__kern_children;
    oid.oid_number = OID_AUTO;
    oid.oid_kind = int(kind | CTLFLAG_LOCKED | CTLFLAG_OID2);
    oid.oid_name = name;
    oid.oid_handler = handler;
    oid.oid_fmt = fmt;
    oid.oid_descr = desc;
    oid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&oid);
}

void registerAudioSysctls() {
    if (__atomic_exchange_n(&gSysctlRegistered, 1u, __ATOMIC_ACQ_REL)) return;

    gDiagOid.oid_parent = &sysctl__kern_children;
    gDiagOid.oid_number = OID_AUTO;
    gDiagOid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gDiagOid.oid_name = "nt01_audio_diag";
    gDiagOid.oid_handler = audioSysctlString;
    gDiagOid.oid_fmt = "A";
    gDiagOid.oid_descr = "NT01 SmartPA / AudioReach speaker telemetry";
    gDiagOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gDiagOid);

    struct OidSpec { struct sysctl_oid *oid; const char *name; AudioIntCtlRange *range; volatile uint32_t *field; uint32_t lo, hi; int (*fn)(struct sysctl_oid *, void *, int, struct sysctl_req *); } specs[] = {
        {&gGainOid,   "nt01_audio_gain",  &gGainRange,   &g.gainPct,       0u, 100u, audioBoundedIntSysctl},
        {&gToneOid,   "nt01_audio_tone",  &gToneRange,   &g.toneSel,       0u, 5u,   audioBoundedIntSysctl},
        {&gRmaskOid,  "nt01_audio_rmask", &gRmaskRange,  &g.slotRightMask, 0u, 15u,  audioBoundedIntSysctl},
        {&gForceOid,  "nt01_audio_force", &gForceRange,  &g.forceInit,     0u, 1u,   audioBoundedIntSysctl},
        {&gKeepOid,   "nt01_audio_keepalive", &gKeepRange, &g.keepAlive,   0u, 1u,   audioBoundedIntSysctl},
        {&gLaneMaskOid, "nt01_audio_tdm_lane_mask", &gLaneMaskRange, &gTdmLaneMask, 1u, 2u, audioBoundedIntSysctl},
        {&gSyncModeOid, "nt01_audio_tdm_sync_mode", &gSyncModeRange, &gTdmSyncMode, 0u, 1u, audioBoundedIntSysctl},
        {&gDataDelayOid, "nt01_audio_tdm_data_delay", &gDataDelayRange, &gTdmDataDelay, 0u, 1u, audioBoundedIntSysctl},
    };
    for (const OidSpec &spec : specs) {
        AudioIntCtlRange *r = spec.range;
        r->field = spec.field;
        r->lo = spec.lo;
        r->hi = spec.hi;
        struct sysctl_oid *o = spec.oid;
        o->oid_parent = &sysctl__kern_children;
        o->oid_number = OID_AUTO;
        o->oid_kind = int(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
        o->oid_name = spec.name;
        o->oid_handler = spec.fn;
        o->oid_arg1 = static_cast<void *>(r);
        o->oid_fmt = "I";
        o->oid_descr = "NT01 audio runtime control";
        o->oid_version = SYSCTL_OID_VERSION;
        sysctl_register_oid(o);
    }

    gReprobeOid.oid_parent = &sysctl__kern_children;
    gReprobeOid.oid_number = OID_AUTO;
    gReprobeOid.oid_kind = int(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gReprobeOid.oid_name = "nt01_audio_reprobe";
    gReprobeOid.oid_handler = audioReprobeSysctl;
    gReprobeOid.oid_fmt = "I";
    gReprobeOid.oid_descr = "Write 1 to re-run AW882xx read-only probe / ACF init asynchronously";
    gReprobeOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gReprobeOid);
    registerLpassSysctl(gCapTestOid, "nt01_cap_test", "RXTX DMA: 3/4 unclocked, 13/14 clocked; 10 TX snapshot; 24 AMIC1",
                      CTLTYPE_INT | CTLFLAG_RW, "I", capTestSysctl);
    registerLpassSysctl(gCapDiagOid, "nt01_cap_diag", "Capture transport and clock lifecycle",
                      CTLTYPE_STRING | CTLFLAG_RD, "A", capDiagSysctl);
    registerLpassSysctl(gMicDiagOid, "nt01_mic_diag", "AMIC1 waveform and rollback results",
                      CTLTYPE_STRING | CTLFLAG_RD, "A", micDiagSysctl);
    registerLpassSysctl(gPrmTestOid, "nt01_lpass_probe", "LPASS: 1 vote then release, 2 retry known cleanup",
                      CTLTYPE_INT | CTLFLAG_RW, "I", lpassTestSysctl);
    registerLpassSysctl(gPrmDiagOid, "nt01_lpass_diag", "LPASS PRM diagnostic vote results",
                      CTLTYPE_STRING | CTLFLAG_RD, "A", lpassDiagSysctl);
    registerLpassSysctl(gSwrTestOid, "nt01_swr_probe", "Write 1 for passive WCD939x TX census while audio is idle",
                      CTLTYPE_INT | CTLFLAG_RW, "I", swrTestSysctl);
    registerLpassSysctl(gSwrDiagOid, "nt01_swr_diag", "Read-only VA SoundWire census and gate status",
                      CTLTYPE_STRING | CTLFLAG_RD, "A", swrDiagSysctl);
    registerLpassSysctl(gSwrColdTestOid, "nt01_swr_cold_probe", "Write 1 for cold TX enumeration, 2 to also read the six SCP ID bytes",
                      CTLTYPE_INT | CTLFLAG_RW, "I", swrColdTestSysctl);
    registerLpassSysctl(gSwrColdDiagOid, "nt01_swr_cold_diag", "Reversible VA SoundWire cold enumeration result",
                      CTLTYPE_STRING | CTLFLAG_RD, "A", swrColdDiagSysctl);
}

}  // namespace

extern "C" IOBufferMemoryDescriptor *nt01_audio_shared_mem(uint32_t type) {
    if (type == Nt01AudioMemControl) return g.ctlDesc;
    if (type == Nt01AudioMemOutput) return g.outDesc;
    if (type == Nt01AudioMemInput) return g.inDesc;
    return nullptr;
}

extern "C" int nt01_audio_uc_command(uint32_t selector, uint64_t arg) {
    if (!g.cb) return -1;
    switch (selector) {
    case Nt01AudioSelStartOutput: {
        uint32_t prev = __atomic_load_n(&g.wantOutput, __ATOMIC_ACQUIRE);
        if (prev == 0u) {
            uint64_t anchor = arg ? arg : mach_absolute_time();
            __atomic_store_n(&g.cb->out_anchor_host, anchor, __ATOMIC_RELAXED);
            __atomic_store_n(&g.cb->out_written, 0ULL, __ATOMIC_RELAXED);
            g.pendingAnchor = anchor;
            g.pendingAnchorSet = 1u;
            g.outputStartMs = nowMs();
            g.lastOutWriteChangeMs = nowMs();
        }
        __atomic_store_n(&g.wantOutput, 1u, __ATOMIC_RELEASE);
        wakeWorker();
        return 0;
    }
    case Nt01AudioSelStopOutput:
        __atomic_store_n(&g.wantOutput, 0u, __ATOMIC_RELEASE);
        wakeWorker();
        return 0;
    case Nt01AudioSelSetVolume: {
        const uint32_t milli = static_cast<uint32_t>(arg & 0xffffu);
        const uint32_t mute = static_cast<uint32_t>((arg >> 16u) & 1u);
        __atomic_store_n(&g.cb->hal_volume_milli, milli > 1000u ? 1000u : milli, __ATOMIC_RELAXED);
        __atomic_store_n(&g.cb->hal_mute, mute, __ATOMIC_RELAXED);
        return 0;
    }
    default:
        return -1;
    }
}

extern "C" void nt01_audio_probe(void) {
    registerAudioSysctls();
    unsigned mode = 2u;
    if (!PE_parse_boot_argn("audio", &mode, sizeof(mode))) mode = 2u;
    __atomic_store_n(&gAudioMode, mode, __ATOMIC_RELEASE);
    if (mode == 0u) {
        setStage(0);
        return;
    }

    g.gainPct = 60u;       // conservative kernel ceiling (HAL volume slider scales separately)
    g.slotRightMask = 0x0Au;  // default right = slots 1 & 3 (adjust via kern.nt01_audio_rmask after tone test)
    g.toneSel = 0u;
    g.forceInit = 0u;
    g.keepAlive = 0u;
    g.wantOutput = 0u;
    g.wantReprobe = 0u;
    for (unsigned s = 0u; s < kSlots; ++s) { g.slotBusy[s] = 0u; g.slotToken[s] = 0u; }
    g.smmuSlots[0] = g.smmuSlots[1] = g.smmuSlots[2] = 0xffffffffu;

    g.i2cLock = IOLockAlloc();
    g.stateLock = IOLockAlloc();
    if (!g.i2cLock || !g.stateLock || !allocSharedBuffers()) {
        setStage(-1);
        return;
    }

    if (mode >= 2u) {
        const Nt01AdspClient client = {onGlinkState, onGlinkReceive};
        // open_now=0 (passive: reply to ADSP's OPEN first), matching SM8650 "adsp_apps" convention.
        g.chan = nt01_adsp_channel("adsp_apps", 512u, 20u, 0, &client, nullptr);
    }

    thread_t thread = THREAD_NULL;
    if (kernel_thread_start(audioWorker, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
    else setStage(-3);
}
