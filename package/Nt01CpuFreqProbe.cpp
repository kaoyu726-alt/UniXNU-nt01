// SPDX-License-Identifier: BSD-2-Clause-Patent
// SM8650-AB 4-domain EPSS + L3 + 10-tier RPMh LPDDR5X/LLCC (SH0/MC0/ACV) DVFS driver for NT01.
// Verified NT01 DTB topology:
//   domain 0 (0x17d91000): 2x Cortex-A520 (MPIDR 0x000,0x100) max 2265.6 MHz
//   domain 1 (0x17d92000): 2x Cortex-A720 (MPIDR 0x500,0x600) max 2956.8 MHz
//   domain 2 (0x17d93000): 1x Cortex-X4   (MPIDR 0x700)       max 3302.4 MHz
//   domain 3 (0x17d94000): 3x Cortex-A720 (MPIDR 0x200..0x400) max 3148.8 MHz
//   L3 EPSS  (0x17d90000): shared-offset vote 0x90, LUT 0x100
// Boot argument cpufreq=<mode>:
//   0  disabled
//   1  read-only LUT & state report
//   2  static max non-turbo on domain 0
//   3  static max non-turbo on all 4 domains + L3
//   4  adaptive closed-loop governor + L3 + RPMh DDR/LLCC + pmset powermode + TSENS thermal caps
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSNumber.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <kern/clock.h>
#include <kern/sched_prim.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include "Nt01Hardware.h"
#include "Nt01PowerPolicy.h"
#include "Nt01Rpmh.h"
#include "Nt01Thermal.h"

extern "C" {
uint64_t nt01_cpu_idle_mach(int cpu);
int32_t nt01_thermal_cpu_max_deci_c(void);
int32_t nt01_thermal_domain_deci_c(unsigned domain);
bool nt01_thermal_ddr_hot(void);
IOLock *nt01_rpmh_tcs2_lock(void);
uint32_t nt01_rpmh_irq_update(uintptr_t address, uint32_t mask, uint32_t value);

volatile uint32_t nt01_cpufreq_stage;
volatile uint32_t nt01_cpufreq_state_mhz[NT01_EPSS_DOMAIN_COUNT];
volatile uint32_t nt01_cpufreq_max_mhz[NT01_EPSS_DOMAIN_COUNT];
volatile uint32_t nt01_cpufreq_voted_mhz[NT01_EPSS_DOMAIN_COUNT];
volatile uint32_t nt01_cpufreq_l3_max_mhz;
}

namespace {
constexpr uint32_t kRegEnable = 0x000u;
constexpr uint32_t kRegDomainState = 0x020u;
constexpr uint32_t kRegL3Vote = 0x090u;
constexpr uint32_t kRegDcvsCtrl = 0x0b0u;
constexpr uint32_t kRegFreqLut = 0x100u;
constexpr uint32_t kRegPerfState = 0x320u;
constexpr unsigned kLutEntries = 40u;
constexpr uint32_t kXoKHz = 19200u;
constexpr uint32_t kGpllHalfKHz = 300000u;

constexpr unsigned kDomains = NT01_EPSS_DOMAIN_COUNT;
constexpr unsigned kCpus = NT01_EPSS_TOTAL_CPUS;
constexpr uint64_t kDomainBase[kDomains] = {
    NT01_EPSS_DOMAIN0_BASE,
    NT01_EPSS_DOMAIN1_BASE,
    NT01_EPSS_DOMAIN2_BASE,
    NT01_EPSS_DOMAIN3_BASE,
};
constexpr unsigned kDomainHwSlots[kDomains] = {
    NT01_EPSS_D0_CORES,
    NT01_EPSS_D1_CORES,
    NT01_EPSS_D2_CORES,
    NT01_EPSS_D3_CORES,
};

constexpr unsigned kDdrLevels = 10u;
constexpr uint32_t kCpuDdrKbps[kDdrLevels] = {
    0u, 2136718u, 3000000u, 6074218u, 6671875u,
    8171875u, 10687500u, 12449218u, 14398437u, 16500000u,
};
constexpr uint32_t kSustainedAvgPm = 500u;
constexpr unsigned kTopCeilDdr = kDdrLevels - 5u;

// Runtime-populated from IODeviceTree /cpus/*/reg; default matches NT01 8-core layout.
unsigned gCpuDomain[kCpus] = {0u, 0u, 3u, 3u, 3u, 1u, 1u, 2u};
unsigned gCpuDomainsDetected = 0u;

int gPowerMode = Nt01Power::Balanced;
uint64_t gInteractionStart = 0ULL;
struct sysctl_oid gPowerModeOid;
int gPowerModeRegistered = 0;

IOLock *gTcs2Lock = nullptr;
IOLock *gIrqEnableLock = nullptr;
IOLock *gGovLock = nullptr;

struct Window {
    IOMemoryMap *map;
    uintptr_t va;
    int voted;
    uint32_t votedKHz;
    uint32_t preKHz;
    uint32_t dcvsCtrl;
    unsigned usableRows;
};

struct Levels {
    unsigned count;
    uint8_t index[kLutEntries];
    uint32_t khz[kLutEntries];
};

struct CpuDdrVoter {
    IOMemoryMap *rscMap;
    uintptr_t rscVa;
    QcomRscLayout layout;
    Nt01CmdDbBcm sh0;
    Nt01CmdDbBcm mc0;
    Nt01CmdDbBcm acv;
    uint32_t addrs[3];
    uint32_t words[kDdrLevels][3];
    unsigned count;
    bool ready;
    unsigned curLevel;
    uint32_t votesOk;
    uint32_t votesFail;
};

Window gDomain[kDomains];
Window gL3;
Levels gLevels[kDomains];
Levels gL3Levels;
CpuDdrVoter gDdr = {};
unsigned gDdrEnabled = 1u;
unsigned gMode = 0u;
uint32_t gCapKHz = 0u;
uint32_t gFloorKHz = 0u;
unsigned gStarted = 0u;

inline uint32_t rd32(uintptr_t va, uint32_t off) {
    return *reinterpret_cast<volatile uint32_t *>(va + off);
}

inline void wr32Relaxed(uintptr_t va, uint32_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(va + off) = val;
}

inline void wr32(uintptr_t va, uint32_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(va + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

inline uint32_t lutKHz(uint32_t row) {
    return (row >> 30u) ? (kXoKHz * (row & 0xffu)) : kGpllHalfKHz;
}

inline uint32_t readLe32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8u) |
           (static_cast<uint32_t>(p[2]) << 16u) |
           (static_cast<uint32_t>(p[3]) << 24u);
}

IOLock *sharedLock(IOLock **slot) {
    IOLock *cur = __atomic_load_n(slot, __ATOMIC_ACQUIRE);
    if (cur) return cur;
    IOLock *created = IOLockAlloc();
    if (!created) return nullptr;
    if (__atomic_compare_exchange_n(slot, &cur, created, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return created;
    }
    IOLockFree(created);
    return cur;
}

int powerModeControl(struct sysctl_oid *oid, void *, int, struct sysctl_req *req) {
    int mode = __atomic_load_n(&gPowerMode, __ATOMIC_RELAXED);
    const int err = sysctl_handle_int(oid, &mode, 0, req);
    if (err || !req->newptr) return err;
    if (!Nt01Power::valid(mode)) return EINVAL;
    __atomic_store_n(&gPowerMode, mode, __ATOMIC_RELAXED);
    return 0;
}

void registerPowerModeSysctl() {
    if (gPowerModeRegistered) return;
    gPowerModeRegistered = 1;
    auto &oid = gPowerModeOid;
    oid.oid_parent = &sysctl__kern_children;
    oid.oid_number = OID_AUTO;
    oid.oid_kind = int(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    oid.oid_name = "nt01_power_mode";
    oid.oid_handler = powerModeControl;
    oid.oid_fmt = "I";
    oid.oid_descr = "NT01 SM8650 energy mode: 0 balanced, 1 saver, 2 performance";
    oid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&oid);
}

bool mapWindow(Window &w, uint64_t base) {
    IODeviceMemory *mem = IODeviceMemory::withRange(base, NT01_EPSS_WINDOW_SIZE);
    w.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? static_cast<uintptr_t>(w.map->getVirtualAddress()) : 0;
    w.voted = -1;
    return w.va != 0;
}

void buildLevels(Window &w, Levels &l, bool filterTurbo) {
    l.count = 0u;
    uint32_t prev = 0u;
    for (unsigned i = 0u; i < kLutEntries; ++i) {
        const uint32_t row = rd32(w.va, kRegFreqLut + i * 4u);
        const uint32_t khz = lutKHz(row);
        if (!khz || (i > 0u && khz == prev)) break;
        prev = khz;
        if (filterTurbo && (((row >> 16u) & 7u) == 1u)) continue;
        if (gCapKHz && khz > gCapKHz) continue;
        unsigned at = l.count;
        while (at > 0u && l.khz[at - 1u] > khz) {
            l.khz[at] = l.khz[at - 1u];
            l.index[at] = l.index[at - 1u];
            --at;
        }
        l.khz[at] = khz;
        l.index[at] = static_cast<uint8_t>(i);
        ++l.count;
    }
    if (!l.count && filterTurbo) {
        buildLevels(w, l, false);
        return;
    }
    if (gFloorKHz && l.count > 1u) {
        unsigned first = 0u;
        while (first + 1u < l.count && l.khz[first] < gFloorKHz) ++first;
        for (unsigned i = first; i < l.count; ++i) {
            l.khz[i - first] = l.khz[i];
            l.index[i - first] = l.index[i];
        }
        l.count -= first;
    }
    w.usableRows = l.count;
}

void setDomainLevel(unsigned d, unsigned at) {
    Window &w = gDomain[d];
    const uint32_t level = gLevels[d].index[at];
    wr32Relaxed(w.va, kRegPerfState, level);
    if (w.dcvsCtrl & 1u) {
        for (unsigned c = 1u; c < kDomainHwSlots[d]; ++c) {
            wr32Relaxed(w.va, kRegPerfState + c * 4u, level);
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
    w.voted = static_cast<int>(level);
    w.votedKHz = gLevels[d].khz[at];
    __atomic_store_n(&nt01_cpufreq_voted_mhz[d], w.votedKHz / 1000u, __ATOMIC_RELAXED);
}

void setL3Level(unsigned at) {
    if (!gL3.va || at >= gL3Levels.count) return;
    const uint32_t level = gL3Levels.index[at];
    if (gL3.voted == static_cast<int>(level)) return;
    wr32(gL3.va, kRegL3Vote, level);
    gL3.voted = static_cast<int>(level);
    gL3.votedKHz = gL3Levels.khz[at];
}

void detectCpuDomains() {
    IORegistryEntry *cpus = IORegistryEntry::fromPath("/cpus", gIODTPlane);
    if (!cpus) return;
    unsigned detected = 0u;
    if (OSIterator *it = cpus->getChildIterator(gIODTPlane)) {
        while (IORegistryEntry *node = OSDynamicCast(IORegistryEntry, it->getNextObject())) {
            OSNumber *idNum = OSDynamicCast(OSNumber, node->getProperty("logical-cpu-id"));
            OSData *regData = OSDynamicCast(OSData, node->getProperty("reg"));
            if (!idNum || !regData || regData->getLength() < 4u) continue;
            const unsigned cid = static_cast<unsigned>(idNum->unsigned32BitValue());
            if (cid >= kCpus) continue;
            const uint32_t mpidr = readLe32(static_cast<const uint8_t *>(regData->getBytesNoCopy()));
            const int dom = Nt01Power::sm8650DomainForMpidr(mpidr);
            if (dom >= 0) {
                gCpuDomain[cid] = static_cast<unsigned>(dom);
                ++detected;
            }
        }
        it->release();
    }
    cpus->release();
    gCpuDomainsDetected = detected;
}

bool initCpuDdrVoter() {
    if (gDdr.ready) return true;
    IODeviceMemory *dbMem = IODeviceMemory::withRange(NT01_CMD_DB_BASE, NT01_CMD_DB_SIZE);
    IOMemoryMap *dbMap = dbMem ? dbMem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (dbMem) dbMem->release();
    uint8_t *copy = dbMap ? static_cast<uint8_t *>(IOMallocData(NT01_CMD_DB_SIZE)) : nullptr;
    bool ok = false;
    if (dbMap && copy) {
        const uintptr_t dbVa = static_cast<uintptr_t>(dbMap->getVirtualAddress());
        for (uint32_t off = 0u; off < NT01_CMD_DB_SIZE; off += 4u) {
            const uint32_t word = rd32(dbVa, off);
            memcpy(copy + off, &word, 4u);
        }
        const bool haveSh0 = nt01_cmd_db_find_bcm(copy, NT01_CMD_DB_SIZE, "SH0", 1, &gDdr.sh0) == QcomRpmhOk;
        const bool haveMc0 = nt01_cmd_db_find_bcm(copy, NT01_CMD_DB_SIZE, "MC0", 1, &gDdr.mc0) == QcomRpmhOk;
        const bool haveAcv = nt01_cmd_db_find_bcm(copy, NT01_CMD_DB_SIZE, "ACV", 0, &gDdr.acv) == QcomRpmhOk;
        if (haveSh0 && haveMc0) {
            const Nt01CmdDbBcm list[3] = {gDdr.sh0, gDdr.mc0, gDdr.acv};
            const unsigned busw[3] = {16u, 4u, 0u};
            const bool fixed[3] = {false, false, true};
            gDdr.count = haveAcv ? 3u : 2u;
            for (unsigned j = 0u; j < gDdr.count; ++j) {
                gDdr.addrs[j] = list[j].address;
                const bool commit = (j + 1u == gDdr.count) || (list[j].vcd != list[j + 1u].vcd);
                for (unsigned i = 0u; i < kDdrLevels; ++i) {
                    uint32_t data = commit ? 0x40000000u : 0u;
                    const uint32_t kbps = kCpuDdrKbps[i];
                    if (kbps) {
                        data |= 0x20000000u;
                        if (fixed[j]) {
                            if (kbps >= 10687500u) data |= 4u;
                        } else {
                            uint64_t peak = (static_cast<uint64_t>(kbps) * list[j].width) / busw[j];
                            peak = (peak * 1000ULL) / list[j].unit;
                            const uint32_t vote = peak > 0x3fffULL ? 0x3fffu : (peak ? static_cast<uint32_t>(peak) : 1u);
                            data |= (vote << 14u) | vote;
                        }
                    }
                    gDdr.words[i][j] = data;
                }
            }
            ok = true;
        }
    }
    if (copy) IOFreeData(copy, NT01_CMD_DB_SIZE);
    if (dbMap) dbMap->release();
    if (!ok) return false;

    IODeviceMemory *rscMem = IODeviceMemory::withRange(NT01_RPMH_RSC_DRV2_BASE, NT01_RPMH_RSC_SIZE);
    gDdr.rscMap = rscMem ? rscMem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (rscMem) rscMem->release();
    gDdr.rscVa = gDdr.rscMap ? static_cast<uintptr_t>(gDdr.rscMap->getVirtualAddress()) : 0;
    gDdr.ready = (gDdr.rscVa != 0);
    gDdr.curLevel = 0u;
    if (gDdr.ready) {
        gDdr.layout = qcom_rsc_layout(rd32(gDdr.rscVa, 0u));
        IOLog("NT01 CPUFreq: DDR BCM voter ready (SH0=%#x MC0=%#x ACV=%#x cnt=%u)\n",
              gDdr.sh0.address, gDdr.mc0.address, gDdr.acv.address, gDdr.count);
    }
    return gDdr.ready;
}

bool sendCpuDdrVote(unsigned level) {
    if (!gDdr.ready || !gDdr.rscVa || !gDdr.count || level >= kDdrLevels) return false;
    IOLock *lock = nt01_rpmh_tcs2_lock();
    if (!lock) {
        ++gDdr.votesFail;
        return false;
    }
    IOLockLock(lock);
    const QcomRscLayout &layout = gDdr.layout;
    const uint32_t bit = 1u << NT01_RPMH_SHARED_TCS;
    const uint32_t own = NT01_RPMH_RSC_TCS_OFFSET + NT01_RPMH_SHARED_TCS * layout.tcs_stride;
    QcomRpmhWrite ops[32];
    unsigned n = qcom_rpmh_active_request(&layout, NT01_RPMH_SHARED_TCS, gDdr.addrs, gDdr.words[level], gDdr.count, ops, 32u);
    const uint32_t waitMask = rd32(gDdr.rscVa, own + layout.wait_for_cmpl);
    if (!n || waitMask == UINT32_MAX ||
        (rd32(gDdr.rscVa, NT01_RPMH_RSC_TCS_OFFSET + layout.irq_status) & bit) ||
        rd32(gDdr.rscVa, own + layout.status) != 1u) {
        ++gDdr.votesFail;
        IOLockUnlock(lock);
        return false;
    }
    const uintptr_t irqReg = gDdr.rscVa + NT01_RPMH_RSC_TCS_OFFSET;
    if (nt01_rpmh_irq_update(irqReg, bit, bit) == UINT32_MAX) {
        ++gDdr.votesFail;
        IOLockUnlock(lock);
        return false;
    }
    for (unsigned i = 0u; i + 1u < n; ++i) wr32Relaxed(gDdr.rscVa, NT01_RPMH_RSC_TCS_OFFSET + ops[i].offset, ops[i].value);
    wr32(gDdr.rscVa, NT01_RPMH_RSC_TCS_OFFSET + ops[n - 1u].offset, ops[n - 1u].value);
    bool done = false;
    for (unsigned i = 0u; i < 3020u; ++i) {
        if ((rd32(gDdr.rscVa, NT01_RPMH_RSC_TCS_OFFSET + layout.irq_status) & bit) &&
            rd32(gDdr.rscVa, own + layout.status) == 1u) {
            done = true;
            break;
        }
        IODelay(i < 25u ? 2u : 10u);
    }
    wr32Relaxed(gDdr.rscVa, own + layout.control, 1u << 16u);
    n = qcom_rpmh_finish(&layout, NT01_RPMH_SHARED_TCS, ops, 32u);
    for (unsigned i = 0u; i < n; ++i) wr32Relaxed(gDdr.rscVa, NT01_RPMH_RSC_TCS_OFFSET + ops[i].offset, ops[i].value);
    wr32(gDdr.rscVa, own + layout.wait_for_cmpl, 0u);
    (void)nt01_rpmh_irq_update(irqReg, bit, 0u);
    IOLockUnlock(lock);
    if (done) {
        gDdr.curLevel = level;
        ++gDdr.votesOk;
    } else {
        ++gDdr.votesFail;
    }
    return done;
}

void governorWait(unsigned ms, uint64_t lastSample) {
    if (ms <= 8u) {
        IOSleep(ms);
        return;
    }
    if (assert_wait_timeout(reinterpret_cast<event_t>(&gInteractionStart), THREAD_UNINT, ms, NSEC_PER_MSEC) == THREAD_WAITING) {
        if (__atomic_load_n(&gInteractionStart, __ATOMIC_ACQUIRE) > lastSample) {
            clear_wait(current_thread(), THREAD_AWAKENED);
        } else {
            (void)thread_block(THREAD_CONTINUE_NULL);
        }
    }
}

void initStaticWindows(unsigned mode) {
    for (unsigned d = 0u; d < kDomains; ++d) {
        Window &w = gDomain[d];
        if (!w.va) continue;
        const bool enabled = (rd32(w.va, kRegEnable) & 1u) != 0u;
        if (!enabled) continue;
        w.preKHz = (rd32(w.va, kRegDomainState) & 0xffu) * kXoKHz;
        __atomic_store_n(&nt01_cpufreq_state_mhz[d], w.preKHz / 1000u, __ATOMIC_RELAXED);
        w.dcvsCtrl = rd32(w.va, kRegDcvsCtrl);
        buildLevels(w, gLevels[d], kDomainHwSlots[d] > 1u);
        if (gLevels[d].count) {
            __atomic_store_n(&nt01_cpufreq_max_mhz[d], gLevels[d].khz[gLevels[d].count - 1u] / 1000u, __ATOMIC_RELAXED);
            if ((mode == 2u && d == 0u) || mode >= 3u) {
                setDomainLevel(d, gLevels[d].count - 1u);
            }
        }
        IOLog("NT01 CPUFreq: d%u (%u slots) en=1 cur=%uMHz max=%uMHz vote=%uMHz\n",
              d, kDomainHwSlots[d],
              __atomic_load_n(&nt01_cpufreq_state_mhz[d], __ATOMIC_RELAXED),
              __atomic_load_n(&nt01_cpufreq_max_mhz[d], __ATOMIC_RELAXED),
              __atomic_load_n(&nt01_cpufreq_voted_mhz[d], __ATOMIC_RELAXED));
    }
    if (gL3.va && (rd32(gL3.va, kRegEnable) & 1u)) {
        buildLevels(gL3, gL3Levels, false);
        if (gL3Levels.count) {
            __atomic_store_n(&nt01_cpufreq_l3_max_mhz, gL3Levels.khz[gL3Levels.count - 1u] / 1000u, __ATOMIC_RELAXED);
            if (mode >= 3u) setL3Level(gL3Levels.count - 1u);
        }
    }
}

void governorThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "nt01-cpufreq");
    registerPowerModeSysctl();
    bool advertised = false;
    bool ready[kDomains] = {};
    unsigned cur[kDomains] = {};
    unsigned down[kDomains] = {};
    Nt01Power::CpuDomainActivity activity[kDomains] = {};
    Nt01Power::SustainedLoad load = {};
    bool l3Ready = false;
    unsigned curL3 = 0u;
    unsigned downL3 = 0u;
    unsigned downDdr = 0u;
    bool ddrInitTried = false;
    uint64_t ddrDelayNs = 0ULL;
    bool fastPoll = false;
    uint64_t lastIdle[kCpus] = {};
    uint64_t lastT = mach_absolute_time();
    for (unsigned c = 0u; c < kCpus; ++c) {
        lastIdle[c] = nt01_cpu_idle_mach(static_cast<int>(c));
    }
    uint64_t interactionAbs = 0ULL;
    int lastMode = -1;

    for (;;) {
        if (!advertised) {
            if (IOPMrootDomain *root = IOService::getPMRootDomain()) {
                constexpr unsigned sources = kIOPMSupportedOnAC | kIOPMSupportedOnBatt;
                root->publishFeature("LowPowerMode", sources, nullptr);
                root->publishFeature("HighPowerMode", sources, nullptr);
                advertised = true;
            }
        }
        const int mode = __atomic_load_n(&gPowerMode, __ATOMIC_RELAXED);
        const int validMode = Nt01Power::valid(mode) ? mode : Nt01Power::Balanced;
        const Nt01Power::Policy &policy = Nt01Power::kPolicies[validMode];
        const Nt01Power::ThermalEnvelope &env = Nt01Power::thermalEnvelope(validMode);
        if (lastMode != validMode) {
            lastMode = validMode;
            nanoseconds_to_absolutetime(static_cast<uint64_t>(policy.interactionMs) * 1000000ULL, &interactionAbs);
        }
        governorWait(fastPoll ? 8u : policy.idleCpuMs, lastT);
        const uint64_t t = mach_absolute_time();
        const uint64_t dt = t - lastT;
        lastT = t;
        if (!dt) continue;
        uint64_t ns = 0ULL;
        absolutetime_to_nanoseconds(dt, &ns);

        const uint64_t lastHint = __atomic_load_n(&gInteractionStart, __ATOMIC_ACQUIRE);
        const bool interacting = lastHint != 0ULL && t >= lastHint && (t - lastHint) < interactionAbs;

        uint64_t busy[kDomains] = {};
        for (unsigned c = 0u; c < kCpus; ++c) {
            const uint64_t idle = nt01_cpu_idle_mach(static_cast<int>(c));
            const uint64_t di = idle - lastIdle[c];
            lastIdle[c] = idle;
            const uint64_t b = di >= dt ? 0ULL : ((dt - di) * 1000ULL) / dt;
            const unsigned d = gCpuDomain[c];
            if (b > busy[d]) busy[d] = b;
        }
        const bool hotDomain = load.update(busy);
        const int32_t cpuMaxDc = nt01_thermal_cpu_max_deci_c();
        const bool ddrHot = nt01_thermal_ddr_hot();
        const bool emergency = (cpuMaxDc != NT01_TEMP_NONE_DC && cpuMaxDc >= env.emergencyDc);

        const uint32_t *globalCap = nullptr;
        if (emergency || (cpuMaxDc != NT01_TEMP_NONE_DC && cpuMaxDc >= env.cpuHotDc)) {
            globalCap = Nt01Power::kHotCapKHz;
        } else if (cpuMaxDc != NT01_TEMP_NONE_DC && cpuMaxDc >= env.cpuWarmDc) {
            globalCap = Nt01Power::kWarmCapKHz;
        }

        uint64_t maxPBusy = 0ULL;
        uint64_t sumBusy = 0ULL;
        const unsigned downHold = (mode == Nt01Power::Performance && fastPoll) ? 12u : (fastPoll ? 7u : 3u);

        IOLockLock(gGovLock);
        for (unsigned d = 0u; d < kDomains; ++d) {
            sumBusy += busy[d];
            if (d > 0u && busy[d] > maxPBusy) maxPBusy = busy[d];
            Window &w = gDomain[d];
            if (!w.va || (!ready[d] && !(rd32(w.va, kRegEnable) & 1u))) continue;
            Levels &l = gLevels[d];
            if (!ready[d]) {
                if (!w.usableRows) {
                    w.dcvsCtrl = rd32(w.va, kRegDcvsCtrl);
                    buildLevels(w, l, kDomainHwSlots[d] > 1u);
                }
                if (!l.count) continue;
                cur[d] = l.count - 1u;
                setDomainLevel(d, cur[d]);
                ready[d] = true;
            }
            const int32_t domDc = nt01_thermal_domain_deci_c(d);
            const bool domCooling = globalCap != nullptr || (domDc != NT01_TEMP_NONE_DC && domDc >= env.cpuWarmDc);
            unsigned want = l.count - 1u;
            const uint64_t topBusy = interacting ? 650ULL : Nt01Power::kCpuTopPm;
            if (busy[d] < topBusy) {
                const uint64_t utilMul = interacting ? 145ULL : 135ULL;
                const uint64_t need = (static_cast<uint64_t>(w.votedKHz) * busy[d] * utilMul) / 100000ULL;
                want = 0u;
                while (want + 1u < l.count && l.khz[want] < need) ++want;
            }
            if (interacting) {
                while (want + 1u < l.count && l.khz[want] < policy.cpuFloorKHz[d]) ++want;
            }
            const unsigned peerFloor = activity[d].update(validMode, d, busy[d], hotDomain, domCooling);
            uint32_t cap = globalCap ? globalCap[d] : l.khz[l.count - 1u];
            if (domDc != NT01_TEMP_NONE_DC && domDc >= env.cpuHotDc && cap > Nt01Power::kHotCapKHz[d]) {
                cap = Nt01Power::kHotCapKHz[d];
            }
            if (mode == Nt01Power::Saver && cap > Nt01Power::kSaverCapKHz[d]) {
                cap = Nt01Power::kSaverCapKHz[d];
            }
            if (ddrHot && d > 0u) {
                const uint32_t memCap = (l.khz[l.count - 1u] * 85u) / 100u;
                if (cap > memCap) cap = memCap;
            }
            while (want > 0u && l.khz[want] > cap) --want;
            if (want > cur[d]) {
                cur[d] = want;
                down[d] = 0u;
            } else if (want < cur[d]) {
                const bool overCap = l.khz[cur[d]] > cap;
                if (overCap || ++down[d] >= downHold) {
                    cur[d] = (!overCap && interacting && cur[d] > want + 2u) ? (cur[d] - 2u) : want;
                    down[d] = 0u;
                }
            } else {
                down[d] = 0u;
            }
            unsigned vote = cur[d];
            while (vote + 1u < l.count && l.khz[vote] < peerFloor && l.khz[vote + 1u] <= cap) ++vote;
            if (w.voted != static_cast<int>(l.index[vote])) {
                setDomainLevel(d, vote);
            }
        }
        const bool sustained = (sumBusy / kDomains) >= kSustainedAvgPm || (hotDomain && mode != Nt01Power::Saver);
        fastPoll = interacting || maxPBusy >= 350ULL;

        if (gL3.va && (l3Ready || (rd32(gL3.va, kRegEnable) & 1u))) {
            if (!l3Ready) {
                if (!gL3.usableRows) buildLevels(gL3, gL3Levels, false);
                if (gL3Levels.count) {
                    curL3 = gL3Levels.count - 1u;
                    setL3Level(curL3);
                    l3Ready = true;
                }
            }
            if (l3Ready && gL3Levels.count) {
                unsigned wantL3 = gL3Levels.count - 1u;
                const unsigned ceilL3 = ((gL3Levels.count - 1u) * 60u) / 100u;
                if (maxPBusy < 650ULL) {
                    wantL3 = static_cast<unsigned>((maxPBusy * (gL3Levels.count - 1u)) / 650ULL);
                    if (interacting) {
                        while (wantL3 + 1u < gL3Levels.count && gL3Levels.khz[wantL3] < policy.l3FloorKHz) ++wantL3;
                    }
                    if (!interacting && !sustained && wantL3 > ceilL3) wantL3 = ceilL3;
                } else if (!interacting && !sustained) {
                    wantL3 = ceilL3;
                }
                if (wantL3 > curL3) {
                    curL3 = wantL3;
                    downL3 = 0u;
                    setL3Level(curL3);
                } else if (wantL3 < curL3) {
                    if (++downL3 >= (fastPoll ? 10u : 3u)) {
                        curL3 = wantL3;
                        downL3 = 0u;
                        setL3Level(curL3);
                    }
                } else {
                    downL3 = 0u;
                }
            }
        }
        IOLockUnlock(gGovLock);

        if (gDdrEnabled) {
            if (!ddrInitTried) {
                ddrDelayNs += ns;
                if (ddrDelayNs >= 15000000000ULL) {
                    ddrInitTried = true;
                    (void)initCpuDdrVoter();
                }
            }
            if (gDdr.ready) {
                unsigned wantDdr = 0u;
                if (maxPBusy >= 700ULL || sustained) {
                    wantDdr = (interacting || sustained) ? (kDdrLevels - 1u) : kTopCeilDdr;
                } else if (maxPBusy >= 500ULL) {
                    wantDdr = interacting ? 6u : kTopCeilDdr;
                } else if (maxPBusy >= 200ULL) {
                    wantDdr = 3u + static_cast<unsigned>(((maxPBusy - 200ULL) * (kDdrLevels - 4u)) / 300ULL);
                    if (wantDdr >= kDdrLevels) wantDdr = kDdrLevels - 1u;
                    if (!interacting && !sustained && wantDdr > kTopCeilDdr) wantDdr = kTopCeilDdr;
                } else if (interacting || maxPBusy >= 80ULL || busy[0] >= 500ULL) {
                    wantDdr = 2u;
                }
                if (mode == Nt01Power::Saver && wantDdr > 6u) wantDdr = 6u;
                if (ddrHot && wantDdr > 8u) wantDdr = 8u;
                if (wantDdr > gDdr.curLevel) {
                    downDdr = 0u;
                    (void)sendCpuDdrVote(wantDdr);
                } else if (wantDdr < gDdr.curLevel) {
                    if (++downDdr >= (fastPoll ? 24u : 4u)) {
                        downDdr = 0u;
                        (void)sendCpuDdrVote(wantDdr);
                    }
                } else {
                    downDdr = 0u;
                }
            }
        }
    }
}

void staticWorker(void *arg, wait_result_t) {
    thread_set_thread_name(current_thread(), "nt01-cpufreq-init");
    const unsigned mode = static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg));
    initStaticWindows(mode);
    __atomic_store_n(&nt01_cpufreq_stage, mode, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}
}  // namespace

extern "C" IOLock *nt01_rpmh_tcs2_lock(void) {
    return sharedLock(&gTcs2Lock);
}

extern "C" uint32_t nt01_rpmh_irq_update(uintptr_t address, uint32_t mask, uint32_t value) {
    IOLock *lock = sharedLock(&gIrqEnableLock);
    if (!lock) return UINT32_MAX;
    IOLockLock(lock);
    auto *irq = reinterpret_cast<volatile uint32_t *>(address);
    const uint32_t before = *irq;
    if (before != UINT32_MAX) {
        *irq = (before & ~mask) | (value & mask);
        __asm__ volatile("dsb sy" ::: "memory");
    }
    IOLockUnlock(lock);
    return before;
}

// Keep the CPU probe accessor distinct from the Wi-Fi power-policy state
// variable exported as `nt01_power_mode`.
extern "C" int nt01_cpu_power_mode(void) {
    return __atomic_load_n(&gPowerMode, __ATOMIC_RELAXED);
}

extern "C" void nt01_gpu_interaction_hint(uint64_t now);

extern "C" void nt01_interaction_hint(uint64_t now) {
    uint64_t old = __atomic_load_n(&gInteractionStart, __ATOMIC_RELAXED);
    if (now > old && __atomic_compare_exchange_n(&gInteractionStart, &old, now, false,
                                                  __ATOMIC_RELEASE, __ATOMIC_RELAXED)) {
        thread_wakeup(reinterpret_cast<event_t>(&gInteractionStart));
    }
    nt01_gpu_interaction_hint(now);
}

extern "C" void nt01_cpufreq_probe(void) {
    unsigned mode = 0u;
    if (!PE_parse_boot_argn("cpufreq", &mode, sizeof(mode)) || mode == 0u || mode > 4u) {
        return;
    }
    unsigned expected = 0u;
    if (!__atomic_compare_exchange_n(&gStarted, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return;
    }
    unsigned capMHz = 0u;
    unsigned minMHz = 0u;
    unsigned ddr = 1u;
    PE_parse_boot_argn("cpufreq-cap", &capMHz, sizeof(capMHz));
    PE_parse_boot_argn("cpufreq-min", &minMHz, sizeof(minMHz));
    PE_parse_boot_argn("cpufreq-ddr", &ddr, sizeof(ddr));
    gMode = mode;
    gCapKHz = capMHz * 1000u;
    gFloorKHz = minMHz * 1000u;
    gDdrEnabled = ddr != 0u ? 1u : 0u;

    detectCpuDomains();
    for (unsigned d = 0u; d < kDomains; ++d) mapWindow(gDomain[d], kDomainBase[d]);
    mapWindow(gL3, NT01_EPSS_L3_BASE);

    if (mode >= 4u) {
        gGovLock = IOLockAlloc();
        if (!gGovLock) return;
        IOLockLock(gGovLock);
        initStaticWindows(mode);
        IOLockUnlock(gGovLock);
        __atomic_store_n(&nt01_cpufreq_stage, 3u, __ATOMIC_RELEASE);
        thread_t thread = THREAD_NULL;
        if (kernel_thread_start(governorThread, nullptr, &thread) == KERN_SUCCESS) {
            thread_deallocate(thread);
            __atomic_store_n(&nt01_cpufreq_stage, 4u, __ATOMIC_RELEASE);
            IOLog("NT01 CPUFreq: adaptive governor started (mode=%u det=%u ddr=%u)\n",
                  gMode, gCpuDomainsDetected, gDdrEnabled);
        }
        return;
    }
    thread_t thread = THREAD_NULL;
    if (kernel_thread_start(staticWorker, reinterpret_cast<void *>(static_cast<uintptr_t>(mode)), &thread) == KERN_SUCCESS) {
        thread_deallocate(thread);
    }
}
