// SPDX-License-Identifier: BSD-2-Clause-Patent
// WCN7850 (kiwi_v2, 17cb:1107) Wi-Fi 7 PCIe0 (0x01c00000) driver for NT01.
// Boot arg `wifi`:
//   0  disabled
//   1  read-only TLMM / ownership snapshot
//   2  RPMh 7-rail power + GCC/PHY clocks + 114-word QMP PHY + LTSSM L0 + BAR0 + BHI/MHI probe
//   3  Test 25: configure Apps-SMMU SID 0x1400/0x1401, contiguous DMA, MSI and start Ath12k
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <sys/sysctl.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include "Nt01Hardware.h"
#include "Nt01Rpmh.h"
#include "Nt01WcnPower.h"
#include "Nt01WifiPcieProfile.h"

extern "C" {
IOLock *nt01_rpmh_tcs2_lock(void);
uint32_t nt01_rpmh_irq_update(uintptr_t address, uint32_t mask, uint32_t value);
void nt01_gcc_vote_lock(void);
void nt01_gcc_vote_unlock(void);
int nt01_wifi_runtime_start(void);

// [0] stage/step, [1] wl_rst_ctl, [2] wl_rst_io, [3] owners, [4] ep ven/dev,
// [5] parf_base, [6] rails_ok_cnt, [7] clocks_mask, [8] phy_status, [9] ltssm,
// [10] root_id, [11] bar0, [12] mhi_ver, [13] bhi_off, [14] bhi_ee, [15] attempts
volatile uint32_t nt01_wifi_stats[16];
extern volatile uint32_t nt01_wifi_rt_stats[16];
extern volatile uint32_t nt01_wifi_uc_stats[12];
extern volatile uint32_t nt01_wifi_net_stats[12];
}

namespace {

struct Window {
    IOMemoryMap *map;
    volatile uint32_t *va;
};

bool mapMmio(Window &w, uint64_t pa, uint64_t bytes) {
    IODeviceMemory *mem = IODeviceMemory::withRange(pa, bytes);
    w.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

void unmapMmio(Window &w) {
    if (w.map) w.map->release();
    w = {};
}

inline uint32_t rd32(const Window &w, unsigned off) { return w.va[off / 4u]; }
inline void wr32(const Window &w, unsigned off, uint32_t val) {
    w.va[off / 4u] = val;
    __asm__ volatile("dsb sy" ::: "memory");
}
inline void rmw32(const Window &w, unsigned off, uint32_t mask, uint32_t val) {
    wr32(w, off, (rd32(w, off) & ~mask) | (val & mask));
}

bool waitMask(const Window &w, unsigned off, uint32_t mask, uint32_t exp, unsigned attempts) {
    while (attempts--) {
        const uint32_t v = rd32(w, off);
        if (v != UINT32_MAX && (v & mask) == exp) return true;
        IODelay(10);
    }
    return false;
}

struct sysctl_oid gWifiDiagOid;
int gWifiDiagRegistered;
volatile uint32_t gStarted;
volatile uint32_t gWifiMode;

int wifiDiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    char buf[512];
    snprintf(buf, sizeof(buf),
             "STEP=%u ATT=%u RAILS=%u CLK=%X PHY=%X ROOT=%08X LTSSM=%X EP=%08X BAR=%08X MHI=%08X BHI=%X EE=%X OWN=%X "
             "RT=%u/%d@%u NW=%u/S%u/B%u/SC%u/C%u:%u SMMU=%06X/FSR=%X DMA=%uK/F%u FW=%u/AD%u/EE%X "
             "UC=%u/O%u:%u/LR%X/R%u:%u/NP%u/UT%08X/UR%X/IT%u/IR%X/IF%u "
             "PW=%u/%u/%u/S%u/G%u/REQ%u/RC%u/L%u/V%u/I2%u/W%u/SC%u",
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_stats[0], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_stats[15], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_stats[6], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_stats[7], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_stats[8], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_stats[10], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_stats[9], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_stats[4], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_stats[11], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_stats[12], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_stats[13], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_stats[14], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_stats[3], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[0], __ATOMIC_RELAXED)),
             static_cast<int>(static_cast<int32_t>(__atomic_load_n(&nt01_wifi_rt_stats[1], __ATOMIC_RELAXED))),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[2], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[3], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[4], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[5], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[6], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[7], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[8], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[9], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[10], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[11], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[12], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[13], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[14], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[15], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[0], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[1], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[2], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[3], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[4], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[5], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[6], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[7], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[8], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[9], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[10], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[11], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_net_stats[0], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_net_stats[1], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_net_stats[2], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_net_stats[3], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_net_stats[4], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_net_stats[5], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_net_stats[6], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_net_stats[7], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_net_stats[8], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_net_stats[9], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_net_stats[10], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_net_stats[11], __ATOMIC_RELAXED)));
    return SYSCTL_OUT(req, buf, strlen(buf) + 1u);
}

void registerWifiDiagSysctl() {
    if (gWifiDiagRegistered) return;
    gWifiDiagRegistered = 1;
    gWifiDiagOid.oid_parent = &sysctl__kern_children;
    gWifiDiagOid.oid_number = OID_AUTO;
    gWifiDiagOid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gWifiDiagOid.oid_name = "nt01_wifi_diag";
    gWifiDiagOid.oid_handler = wifiDiagSysctl;
    gWifiDiagOid.oid_fmt = "A";
    gWifiDiagOid.oid_descr = "NT01 WCN7850 PCIe0 link and BHI/MHI telemetry";
    gWifiDiagOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gWifiDiagOid);
}

bool voteWcnRails() {
    uint8_t *copy = static_cast<uint8_t *>(IOMallocData(NT01_CMD_DB_SIZE));
    if (!copy) return false;
    Window db = {}, rsc = {};
    bool ok = mapMmio(db, NT01_CMD_DB_BASE, NT01_CMD_DB_SIZE) &&
              mapMmio(rsc, NT01_RPMH_RSC_DRV2_BASE, NT01_RPMH_RSC_SIZE);
    if (ok) {
        for (unsigned i = 0u; i < NT01_CMD_DB_SIZE; i += 4u) {
            const uint32_t w = rd32(db, i);
            memcpy(copy + i, &w, 4u);
        }
        constexpr unsigned kRailCount = static_cast<unsigned>(sizeof(kNt01WifiRails) / sizeof(kNt01WifiRails[0]));
        uint32_t bases[kRailCount] = {};
        for (unsigned i = 0u; i < kRailCount; ++i) {
            QcomRpmhResource res = {};
            if (qcom_cmd_db_find(copy, NT01_CMD_DB_SIZE, kNt01WifiRails[i].name, &res) != QcomRpmhOk ||
                ((res.address >> 16) & 7u) != 4u) {
                IOLog("NT01 WiFi: cmd-db missing/invalid rail %s\n", kNt01WifiRails[i].name);
                ok = false;
                break;
            }
            bases[i] = res.address;
        }
        const uint32_t drvId = rd32(rsc, 0u);
        if (ok && drvId == UINT32_MAX) ok = false;
        if (ok) {
            const QcomRscLayout layout = qcom_rsc_layout(drvId);
            const uint32_t bit = 1u << NT01_RPMH_SHARED_TCS;
            const uint32_t own = NT01_RPMH_RSC_TCS_OFFSET + NT01_RPMH_SHARED_TCS * layout.tcs_stride;
            const uintptr_t irqReg = reinterpret_cast<uintptr_t>(rsc.va) + NT01_RPMH_RSC_TCS_OFFSET;
            unsigned voted = 0u;
            for (unsigned i = 0u; i < kRailCount && ok; ++i) {
                IOLock *lock = nt01_rpmh_tcs2_lock();
                if (!lock) { ok = false; break; }
                IOLockLock(lock);
                const uint32_t addrs[2] = {bases[i], bases[i] + 4u};
                const uint32_t vals[2] = {kNt01WifiRails[i].millivolts, 1u};
                QcomRpmhWrite writes[16];
                const unsigned n = qcom_rpmh_active_request(&layout, NT01_RPMH_SHARED_TCS, addrs, vals, 2u, writes, 16u);
                const uint32_t waitMaskVal = rd32(rsc, own + layout.wait_for_cmpl);
                if (!n || waitMaskVal == UINT32_MAX ||
                    (rd32(rsc, NT01_RPMH_RSC_TCS_OFFSET + layout.irq_status) & bit) ||
                    rd32(rsc, own + layout.status) != 1u ||
                    nt01_rpmh_irq_update(irqReg, bit, bit) == UINT32_MAX) {
                    IOLockUnlock(lock);
                    ok = false;
                    break;
                }
                for (unsigned j = 0u; j < n; ++j) {
                    wr32(rsc, NT01_RPMH_RSC_TCS_OFFSET + writes[j].offset, writes[j].value);
                }
                const bool done = waitMask(rsc, NT01_RPMH_RSC_TCS_OFFSET + layout.irq_status, bit, bit, 2000u) &&
                                  rd32(rsc, own + layout.status) == 1u;
                wr32(rsc, own + layout.control, 1u << 16u);
                const unsigned m = qcom_rpmh_finish(&layout, NT01_RPMH_SHARED_TCS, writes, 16u);
                for (unsigned j = 0u; j < m; ++j) {
                    wr32(rsc, NT01_RPMH_RSC_TCS_OFFSET + writes[j].offset, writes[j].value);
                }
                wr32(rsc, own + layout.wait_for_cmpl, 0u);
                (void)nt01_rpmh_irq_update(irqReg, bit, 0u);
                IOLockUnlock(lock);
                if (!done) {
                    ok = false;
                    break;
                }
                ++voted;
            }
            __atomic_store_n(&nt01_wifi_stats[6], voted, __ATOMIC_RELEASE);
            ok = (voted == kRailCount);
        }
    }
    unmapMmio(rsc);
    unmapMmio(db);
    IOFreeData(copy, NT01_CMD_DB_SIZE);
    return ok;
}

bool pcieOutbound(const Window &atu, unsigned region, uint32_t base, uint32_t bytes,
                  uint32_t target, uint32_t type) {
    const unsigned r = region * 0x200u;
    wr32(atu, r + 4u, 0u);
    if (!waitMask(atu, r + 4u, 1u << 31, 0u, 100u)) return false;
    wr32(atu, r + 8u, base);
    wr32(atu, r + 0xcu, 0u);
    wr32(atu, r + 0x10u, base + bytes - 1u);
    wr32(atu, r + 0x20u, 0u);
    wr32(atu, r + 0x14u, target);
    wr32(atu, r + 0x18u, 0u);
    wr32(atu, r + 0u, type);
    wr32(atu, r + 4u, 1u << 31);
    return waitMask(atu, r + 4u, 1u << 31, 1u << 31, 100u);
}

void enumerateEndpoint(const Window &dbi) {
    Window atu = {}, cfg = {}, bar = {};
    if (!mapMmio(atu, NT01_PCIE0_IATU_BASE, 0x1000ull) ||
        !mapMmio(cfg, NT01_PCIE0_CFG_BASE, 0x1000ull)) {
        unmapMmio(cfg);
        unmapMmio(atu);
        return;
    }
    wr32(dbi, 0x18u, (rd32(dbi, 0x18u) & 0xff000000u) | 0x00010100u);
    if (!pcieOutbound(atu, 0u, static_cast<uint32_t>(NT01_PCIE0_CFG_BASE), 0x100000u, 0x01000000u, 4u)) {
        unmapMmio(cfg);
        unmapMmio(atu);
        return;
    }
    __atomic_store_n(&nt01_wifi_stats[0], 10u, __ATOMIC_RELEASE);

    uint32_t epId = 0u;
    for (unsigned i = 0u; i < 40u; ++i) {
        epId = rd32(cfg, 0u);
        if (epId == 0x110717cbu) break;
        IOSleep(5);
    }
    __atomic_store_n(&nt01_wifi_stats[4], epId, __ATOMIC_RELEASE);
    if (epId == 0x110717cbu) {
        uint32_t cmd = rd32(cfg, 4u) & 0xffffu;
        if (cmd & 4u) {
            wr32(cfg, 4u, cmd & ~7u);
            cmd = rd32(cfg, 4u) & 0xffffu;
        }
        const uint32_t origBar = rd32(cfg, 0x10u);
        if (!(cmd & 4u) && !(origBar & 1u) && ((origBar >> 1) & 3u) != 1u) {
            wr32(cfg, 4u, cmd & ~3u);
            wr32(cfg, 0x10u, UINT32_MAX);
            const uint32_t mask = rd32(cfg, 0x10u);
            wr32(cfg, 0x10u, origBar);
            const uint32_t barBase = static_cast<uint32_t>(NT01_PCIE0_BAR0_BASE);
            const uint32_t barBytes = static_cast<uint32_t>(NT01_PCIE0_BAR0_SIZE);
            if ((mask & ~15u) == ~(barBytes - 1u) && !(mask & 1u) &&
                pcieOutbound(atu, 1u, barBase, barBytes, barBase, 0u)) {
                __atomic_store_n(&nt01_wifi_stats[0], 11u, __ATOMIC_RELEASE);
                wr32(dbi, 0x20u, ((barBase + barBytes - 1u) & 0xfff00000u) | (barBase >> 16));
                wr32(dbi, 4u, (rd32(dbi, 4u) & 0xffffu) | 6u);
                wr32(cfg, 0x10u, barBase | (mask & 15u));
                if ((mask & 6u) == 4u) wr32(cfg, 0x14u, 0u);
                const uint32_t assigned = rd32(cfg, 0x10u);
                __atomic_store_n(&nt01_wifi_stats[11], assigned, __ATOMIC_RELEASE);
                if ((assigned & ~15u) == barBase) {
                    // Enable MMIO only (keep Bus Master bit 2 clear until SMMU/Ath12k land).
                    wr32(cfg, 4u, (cmd & ~4u) | 2u);
                    if ((rd32(cfg, 4u) & 6u) == 2u && mapMmio(bar, NT01_PCIE0_BAR0_BASE, 0x20000ull)) {
                        __atomic_store_n(&nt01_wifi_stats[0], 12u, __ATOMIC_RELEASE);
                        for (unsigned i = 0u; i < 100u; ++i) {
                            const uint32_t mhiVer = rd32(bar, 8u);
                            const uint32_t bhi = rd32(bar, 0x28u);
                            __atomic_store_n(&nt01_wifi_stats[12], mhiVer, __ATOMIC_RELEASE);
                            __atomic_store_n(&nt01_wifi_stats[13], bhi, __ATOMIC_RELEASE);
                            if (bhi && !(bhi & 3u) && bhi <= 0x20000u - 0x40u) {
                                const uint32_t ee = rd32(bar, bhi + 0x28u);
                                __atomic_store_n(&nt01_wifi_stats[14], ee, __ATOMIC_RELEASE);
                                if (ee < 8u) {
                                    __atomic_store_n(&nt01_wifi_stats[0], 13u, __ATOMIC_RELEASE);
                                    break;
                                }
                            } else {
                                __atomic_store_n(&nt01_wifi_stats[14], UINT32_MAX, __ATOMIC_RELEASE);
                            }
                            IOSleep(5);
                        }
                    }
                    // Runtime (SMMU + DMA + MSI + Ath12k) starts in wifiWorker() after
                    // the 3-attempt link-training loop exits cleanly at step 13.
                }
            } else {
                wr32(cfg, 4u, cmd);
            }
        }
    }
    unmapMmio(bar);
    unmapMmio(cfg);
    unmapMmio(atu);
}

uint32_t trainPcie0(bool isRetry) {
    __atomic_store_n(&nt01_wifi_stats[0], 3u, __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_stats[7], 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_stats[8], 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_stats[9], 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_stats[10], 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_stats[4], 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_stats[11], 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_stats[12], 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_stats[13], 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_stats[14], 0u, __ATOMIC_RELEASE);

    Window wlGpio = {}, pciePins = {}, gcc = {}, ref = {}, parf = {}, phy = {}, dbi = {};
    if (!mapMmio(wlGpio, NT01_TLMM_BASE + NT01_WLAN_RESET_GPIO * 0x1000ull, 0x1000ull) ||
        !mapMmio(pciePins, NT01_TLMM_BASE + NT01_PCIE0_PERST_GPIO * 0x1000ull, 0x3000ull) ||
        !mapMmio(gcc, NT01_GCC_BASE, 0x70000ull) ||
        !mapMmio(ref, NT01_TCSR_CLKREF_BASE, 0x1000ull)) {
        unmapMmio(ref); unmapMmio(gcc); unmapMmio(pciePins); unmapMmio(wlGpio);
        return 3u;
    }

    // Hold PERST# (GPIO94) low, configure CLKREQ# (GPIO95 func 1) & WAKE# (GPIO96), toggle WLAN_EN (GPIO16).
    rmw32(pciePins, 0x0004u, 2u, 0u);
    rmw32(pciePins, 0x0000u, 0x3ffu, 0x201u);
    rmw32(pciePins, 0x1000u, 0x3ffu, 7u);
    rmw32(pciePins, 0x2000u, 0x3ffu, 3u);
    rmw32(wlGpio, 0x0004u, 2u, 0u);
    rmw32(wlGpio, 0x0000u, 0x3ffu, (1u << 9) | (7u << 6) | 3u);
    IOSleep(isRetry ? 100u : 60u);
    rmw32(wlGpio, 0x0004u, 2u, 2u);
    IOSleep(isRetry ? 100u : 80u);
    __atomic_store_n(&nt01_wifi_stats[1], rd32(wlGpio, 0u), __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_stats[2], rd32(wlGpio, 4u), __ATOMIC_RELEASE);

    __atomic_store_n(&nt01_wifi_stats[0], 4u, __ATOMIC_RELEASE);
    nt01_gcc_vote_lock();
    rmw32(gcc, 0x5214cu, 9u, 0u);
    nt01_gcc_vote_unlock();
    rmw32(gcc, 0x6b004u, 1u, 0u);
    rmw32(gcc, 0x6c000u, 1u, 0u);
    const bool coreOn = waitMask(gcc, 0x6b004u, 1u << 31, 1u << 31, 2000u);
    const bool phyOn = waitMask(gcc, 0x6c000u, 1u << 31, 1u << 31, 2000u);
    if (!coreOn || !phyOn) goto done;

    __atomic_store_n(&nt01_wifi_stats[0], 5u, __ATOMIC_RELEASE);
    rmw32(gcc, 0x6b078u, 0x71fu, 0u);
    rmw32(gcc, 0x6b074u, 1u, 1u);
    rmw32(gcc, 0x6b05cu, 0x71fu, 0x605u);
    rmw32(gcc, 0x6b058u, 1u, 1u);
    if (!waitMask(gcc, 0x6b074u, 1u, 0u, 500u) || !waitMask(gcc, 0x6b058u, 1u, 0u, 500u)) goto done;
    rmw32(gcc, 0x6b070u, 3u, 2u);
    nt01_gcc_vote_lock();
    rmw32(gcc, 0x52008u, 0x7fu, 0x7fu);
    rmw32(gcc, 0x52000u, (1u << 12) | (1u << 19) | (1u << 22), (1u << 12) | (1u << 19) | (1u << 22));
    nt01_gcc_vote_unlock();
    rmw32(ref, NT01_PCIE0_TCSR_CLKREF_OFF, 1u, 1u);
    {
        static const unsigned kBranches[4] = {0x6b020u, 0x6b02cu, 0x6b038u, 0x6b03cu};
        uint32_t clkMask = 0u;
        for (unsigned i = 0u; i < 4u; ++i) {
            if (waitMask(gcc, kBranches[i], 1u << 31, 0u, 1000u)) clkMask |= 1u << i;
        }
        __atomic_store_n(&nt01_wifi_stats[7], clkMask, __ATOMIC_RELEASE);
        if (clkMask != 0xfu) goto done;
    }

    __atomic_store_n(&nt01_wifi_stats[0], 6u, __ATOMIC_RELEASE);
    static const unsigned kRstOffs[2] = {0x6b000u, 0x6c01cu};
    for (unsigned i = 0u; i < 2u; ++i) {
        rmw32(gcc, kRstOffs[i], 1u, 1u);
        IOSleep(1);
        rmw32(gcc, kRstOffs[i], 1u, 0u);
        IOSleep(1);
    }
    if (!mapMmio(parf, NT01_PCIE0_PARF_BASE, 0x3000ull) ||
        !mapMmio(phy, NT01_PCIE0_PHY_BASE, NT01_PCIE0_PHY_SIZE) ||
        !mapMmio(dbi, NT01_PCIE0_DBI_BASE, 0x1000ull)) {
        goto done;
    }
    rmw32(parf, 0x1b0u, 1u << 8, 0u);
    wr32(parf, 0x1000u, 4u);
    rmw32(parf, 0x40u, 1u, 0u);
    wr32(parf, 0x350u, 0u);
    wr32(parf, 0x0u, 0x365eu);
    rmw32(parf, 0x174u, 1u << 4, 1u << 4);
    wr32(parf, 0x358u, NT01_PCIE0_SLV_SPACE);
    for (const auto &w : kNt01Pcie0PhySeq) {
        wr32(phy, w.offset, w.value);
        if (w.delay_ms) IOSleep(w.delay_ms);
    }
    {
        const bool phyReady = waitMask(phy, 0x214u, 1u << 6, 0u, 2000u);
        __atomic_store_n(&nt01_wifi_stats[8], rd32(phy, 0x214u), __ATOMIC_RELEASE);
        if (!phyReady) goto done;
    }

    __atomic_store_n(&nt01_wifi_stats[0], 7u, __ATOMIC_RELEASE);
    // Program Qualcomm PARF BDF-to-SID hash table (CRC-8/ATM over requester 01:00.0)
    // so PCIe0 DMA from the WCN7850 maps to Apps SMMU stream ID 0x1401 (root: 0x1400).
    {
        rmw32(parf, 0x2c00u, 1u, 0u);
        for (unsigned i = 0u; i < 256u; ++i) wr32(parf, 0x2000u + 4u * i, 0u);
        uint8_t hash = 0u;
        const uint8_t bdfBytes[2] = {0x01u, 0x00u};
        for (unsigned bi = 0u; bi < 2u; ++bi) {
            hash = static_cast<uint8_t>(hash ^ bdfBytes[bi]);
            for (unsigned bit = 0u; bit < 8u; ++bit) {
                hash = (hash & 0x80u) ? static_cast<uint8_t>((hash << 1u) ^ 0x07u)
                                      : static_cast<uint8_t>(hash << 1u);
            }
        }
        constexpr uint32_t kRadioSidEntry = (0x100u << 16) | (1u << 8);
        wr32(parf, 0x2000u + 4u * hash, kRadioSidEntry);
        const uint32_t rbRoot = rd32(parf, 0x2000u);
        const uint32_t rbRadio = rd32(parf, 0x2000u + 4u * hash);
        const uint32_t rbCfg = rd32(parf, 0x2c00u);
        if (rbRoot != 0u || rbRadio != kRadioSidEntry || (rbCfg & 1u) != 0u) {
            IOLog("NT01 WiFi: PARF BDF-to-SID readback mismatch h=%u root=%08x radio=%08x cfg=%08x\n",
                  static_cast<unsigned>(hash), rbRoot, rbRadio, rbCfg);
        }
    }
    rmw32(gcc, 0x6b070u, 3u, 0u);
    if (!waitMask(gcc, 0x6b048u, 1u << 31, 0u, 1000u)) goto done;
    {
        const uint32_t rootId = rd32(dbi, 0u);
        __atomic_store_n(&nt01_wifi_stats[10], rootId, __ATOMIC_RELEASE);
        if ((rootId & 0xffffu) != NT01_WLAN_VENDOR_ID) goto done;
    }
    rmw32(pciePins, 0x0004u, 2u, 2u);
    IOSleep(20);
    rmw32(parf, 0x1b0u, 1u << 8, 1u << 8);
    __atomic_store_n(&nt01_wifi_stats[0], 8u, __ATOMIC_RELEASE);
    for (unsigned i = 0u; i < 1000u; ++i) {
        const uint32_t ltssm = rd32(dbi, 0x728u) & 63u;
        __atomic_store_n(&nt01_wifi_stats[9], ltssm, __ATOMIC_RELEASE);
        if (ltssm == 0x11u && (rd32(dbi, 0x72cu) & 16u)) {
            __atomic_store_n(&nt01_wifi_stats[0], 9u, __ATOMIC_RELEASE);
            break;
        }
        IOSleep(1);
    }
    if (__atomic_load_n(&nt01_wifi_stats[0], __ATOMIC_ACQUIRE) == 9u) {
        enumerateEndpoint(dbi);
    }

done:
    unmapMmio(dbi);
    unmapMmio(phy);
    unmapMmio(parf);
    unmapMmio(ref);
    unmapMmio(gcc);
    unmapMmio(pciePins);
    unmapMmio(wlGpio);
    return __atomic_load_n(&nt01_wifi_stats[0], __ATOMIC_ACQUIRE);
}

void wifiWorker(void *arg, wait_result_t) {
    thread_set_thread_name(current_thread(), "nt01-wifi");
    const unsigned mode = static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg));
    __atomic_store_n(&gWifiMode, mode, __ATOMIC_RELEASE);
    (void)nt01_wcn_power_get(NT01_WCN_WLAN);
    __atomic_store_n(&nt01_wifi_stats[3], nt01_wcn_power_owners(), __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_stats[5], static_cast<uint32_t>(NT01_PCIE0_PARF_BASE), __ATOMIC_RELEASE);

    if (mode == 1u) {
        Window tlmm = {};
        if (mapMmio(tlmm, NT01_TLMM_BASE + NT01_WLAN_RESET_GPIO * 0x1000ull, 0x1000ull)) {
            __atomic_store_n(&nt01_wifi_stats[1], rd32(tlmm, 0u), __ATOMIC_RELEASE);
            __atomic_store_n(&nt01_wifi_stats[2], rd32(tlmm, 4u), __ATOMIC_RELEASE);
            unmapMmio(tlmm);
        }
        __atomic_store_n(&nt01_wifi_stats[4], (NT01_WLAN_DEVICE_ID << 16u) | NT01_WLAN_VENDOR_ID, __ATOMIC_RELEASE);
        __atomic_store_n(&nt01_wifi_stats[0], 1u, __ATOMIC_RELEASE);
        IOLog("NT01 WiFi: survey WCN7850 PCIe0=0x%llx rst=%08x/%08x owners=0x%x\n",
              static_cast<unsigned long long>(NT01_PCIE0_PARF_BASE),
              nt01_wifi_stats[1], nt01_wifi_stats[2], nt01_wifi_stats[3]);
        thread_terminate(current_thread());
        return;
    }

    // Let GPU/USB/ADSP initial boot RPMh votes settle first.
    IOSleep(4000);
    __atomic_store_n(&nt01_wifi_stats[0], 1u, __ATOMIC_RELEASE);
    bool railsOk = false;
    for (unsigned v = 0u; v < 3u; ++v) {
        if (voteWcnRails()) { railsOk = true; break; }
        IOSleep(10);
    }
    if (railsOk) {
        __atomic_store_n(&nt01_wifi_stats[0], 2u, __ATOMIC_RELEASE);
        for (unsigned att = 1u; att <= 3u; ++att) {
            __atomic_store_n(&nt01_wifi_stats[15], att, __ATOMIC_RELEASE);
            const uint32_t st = trainPcie0(att > 1u);
            if (st == 13u) break;
            IOLog("NT01 WiFi: attempt %u stopped at step=%u clk=%x phy=%x ltssm=%x ep=%08x ee=%x\n",
                  att, st, nt01_wifi_stats[7], nt01_wifi_stats[8],
                  nt01_wifi_stats[9], nt01_wifi_stats[4], nt01_wifi_stats[14]);
        }
        if (mode >= 3u && __atomic_load_n(&nt01_wifi_stats[0], __ATOMIC_ACQUIRE) == 13u) {
            const int runtime = nt01_wifi_runtime_start();
            if (runtime) {
                IOLog("NT01 WiFi: Ath12k runtime start failed %d\n", runtime);
            } else {
                __atomic_store_n(&nt01_wifi_stats[0], 14u, __ATOMIC_RELEASE);
            }
        }
    } else {
        IOLog("NT01 WiFi: RPMh rail vote failed (voted=%u)\n", nt01_wifi_stats[6]);
    }
    IOLog("NT01 WiFi: final step=%u rails=%u clk=%x ltssm=%x ep=%08x bar=%08x mhi=%08x bhi=%x ee=%x\n",
          nt01_wifi_stats[0], nt01_wifi_stats[6], nt01_wifi_stats[7], nt01_wifi_stats[9],
          nt01_wifi_stats[4], nt01_wifi_stats[11], nt01_wifi_stats[12],
          nt01_wifi_stats[13], nt01_wifi_stats[14]);
    thread_terminate(current_thread());
}

}  // namespace

extern "C" void nt01_wifi_probe(void) {
    registerWifiDiagSysctl();
    unsigned mode = 0u;
    if (!PE_parse_boot_argn("wifi", &mode, sizeof(mode)) || mode == 0u) return;
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_ACQ_REL) != 0u) return;
    thread_t thread = THREAD_NULL;
    if (kernel_thread_start(wifiWorker, reinterpret_cast<void *>(static_cast<uintptr_t>(mode)), &thread) == KERN_SUCCESS) {
        thread_deallocate(thread);
    }
}
