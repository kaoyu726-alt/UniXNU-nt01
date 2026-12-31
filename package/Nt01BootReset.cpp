// SPDX-License-Identifier: MIT
// NT01 platform power/reset handler (PSCI SYSTEM_OFF/SYSTEM_RESET), Gunyah hypervisor
// watchdog keeper, and SPMI SDAM reboot-to-bootloader sysctl (kern.nt01_reboot_bootloader).
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include "Nt01BootResetCore.h"

extern "C" {
vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, uint32_t flags);
void ml_io_unmap(vm_offset_t addr, vm_size_t size);
int nt01_boot_reset_bootloader(char *text, unsigned cap);
int nt01_boot_reset_edl(char *text, unsigned cap);
void nt01_scm_lock(void);
void nt01_scm_unlock(void);
}

extern "C" {
volatile uint32_t nt01_wdt_pinging;
volatile int32_t nt01_wdt_stats[4];
}

namespace {
constexpr uint64_t kSpmiCoreSize = 0x3000ULL;
constexpr uint64_t kSpmiCnfgSize = 0x4000ULL;

int gPlatformOffAvailable = 0;
int gPlatformResetAvailable = 0;
unsigned gWdtStarted = 0;
unsigned gWdtStopped = 0;
struct sysctl_oid gRebootBootloaderOid;
struct sysctl_oid gRebootEdlOid;
int gSysctlRegistered = 0;

uint64_t pageRound(uint64_t size) {
    const uint64_t mask = static_cast<uint64_t>(PAGE_SIZE) - 1ULL;
    return (size + mask) & ~mask;
}

uint64_t smc2(uint64_t fid, uint64_t a1, uint64_t a2, uint64_t *r2) {
    register uint64_t x0 __asm__("x0") = fid;
    register uint64_t x1 __asm__("x1") = a1;
    register uint64_t x2 __asm__("x2") = a2;
    register uint64_t x3 __asm__("x3") = 0;
    __asm__ volatile("smc #0"
                     : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
                     :
                     : "memory", "x4", "x5", "x6", "x7", "x8", "x9", "x10", "x11",
                       "x12", "x13", "x14", "x15", "x16", "x17");
    if (r2) *r2 = x2;
    return x0;
}

uint64_t psciCall(uint64_t fid, uint64_t a1) {
    return smc2(fid, a1, 0, nullptr);
}

int powerDispatch(unsigned type, int offAvail, int resetAvail) {
    switch (type) {
    case kPEHaltCPU:
    case kPEUPSDelayHaltCPU:
        if (!offAvail) return -1;
        IOLog("[nt01-power] PSCI SYSTEM_OFF returned %lld\n",
              static_cast<long long>(static_cast<int64_t>(psciCall(NT01_PSCI_SYSTEM_OFF, 0))));
        return -1;
    case kPERestartCPU:
    case kPEPanicRestartCPU:
    case kPEPanicRestartCPUNoCallouts:
        if (!resetAvail) return -1;
        IOLog("[nt01-power] PSCI SYSTEM_RESET returned %lld\n",
              static_cast<long long>(static_cast<int64_t>(psciCall(NT01_PSCI_SYSTEM_RESET, 0))));
        return -1;
    case kPEPanicSync:
    case kPEPagingOff:
    case kPEPanicBegin:
    case kPEPanicEnd:
    case kPEPanicDiagnosticsDone:
    case kPEPanicDiagnosticsInProgress:
        return 0;
    default:
        return -1;
    }
}

int platformHaltRestart(unsigned type) {
    IOLog("[nt01-power] platform request %u off=%d reset=%d\n",
          type, gPlatformOffAvailable, gPlatformResetAvailable);
    return powerDispatch(type, gPlatformOffAvailable, gPlatformResetAvailable);
}

volatile uint32_t *mapIo(uint64_t phys, uint64_t size) {
    return reinterpret_cast<volatile uint32_t *>(
        ml_io_map_unmappable(static_cast<vm_offset_t>(phys), static_cast<vm_size_t>(size), 7u));
}

struct ResetMaps {
    nt01_br_arbiter a;
    nt01_br_found f;
    volatile uint32_t *coreMap;
    volatile uint32_t *cnfgMap;
    volatile uint32_t *obs;
    volatile uint32_t *chn;
    uint64_t coreSize;
    uint64_t cnfgSize;
    uint64_t obsSize;
    uint64_t chnSize;
    int find;
};

void unmapAll(ResetMaps *m) {
    if (m->coreMap) ml_io_unmap(reinterpret_cast<vm_offset_t>(const_cast<uint32_t *>(m->coreMap)), static_cast<vm_size_t>(m->coreSize));
    if (m->cnfgMap) ml_io_unmap(reinterpret_cast<vm_offset_t>(const_cast<uint32_t *>(m->cnfgMap)), static_cast<vm_size_t>(m->cnfgSize));
    if (m->obs) ml_io_unmap(reinterpret_cast<vm_offset_t>(const_cast<uint32_t *>(m->obs)), static_cast<vm_size_t>(m->obsSize));
    if (m->chn) ml_io_unmap(reinterpret_cast<vm_offset_t>(const_cast<uint32_t *>(m->chn)), static_cast<vm_size_t>(m->chnSize));
    memset(m, 0, sizeof(*m));
}

int openMaps(ResetMaps *m, int wantWrite) {
    const uint64_t mask = static_cast<uint64_t>(PAGE_SIZE) - 1ULL;
    const uint64_t cnfgOff = NT01_SPMI_CNFG_BASE & mask;
    const uint64_t cnfgBase = NT01_SPMI_CNFG_BASE & ~mask;
    memset(m, 0, sizeof(*m));
    m->find = -1;
    m->a.ee = 0;
    m->coreSize = pageRound(kSpmiCoreSize);
    m->cnfgSize = pageRound(cnfgOff + kSpmiCnfgSize);
    m->coreMap = mapIo(NT01_SPMI_CORE_BASE, m->coreSize);
    m->cnfgMap = mapIo(cnfgBase, m->cnfgSize);
    if (!m->coreMap || !m->cnfgMap) return 1;
    m->a.core = m->coreMap;
    m->a.cnfg = reinterpret_cast<volatile uint32_t *>(
        reinterpret_cast<volatile uint8_t *>(m->cnfgMap) + cnfgOff);
    m->find = nt01_br_find(&m->a, &m->f);
    if (m->find) return 2;
    m->obsSize = pageRound(static_cast<uint64_t>(NT01_BR_OBS_APID_STRIDE) * (static_cast<uint64_t>(m->f.apid) + 1ULL));
    m->obs = mapIo(NT01_SPMI_OBSRVR_BASE, m->obsSize);
    if (!m->obs) return 3;
    if (wantWrite) {
        m->chnSize = pageRound(static_cast<uint64_t>(NT01_BR_CHNL_APID_STRIDE) * (static_cast<uint64_t>(m->f.apid) + 1ULL));
        m->chn = mapIo(NT01_SPMI_CHNLS_BASE, m->chnSize);
        if (!m->chn) return 4;
    }
    return 0;
}

void watchdogThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "nt01-watchdog");
    __atomic_store_n(&nt01_wdt_pinging, 1u, __ATOMIC_RELEASE);
    while (!__atomic_load_n(&gWdtStopped, __ATOMIC_ACQUIRE)) {
        smc2(NT01_WDT_PING, 0, 0, nullptr);
        __atomic_fetch_add(&nt01_wdt_stats[3], 1, __ATOMIC_RELAXED);
        IOSleep(10000);
    }
    __atomic_store_n(&nt01_wdt_pinging, 0u, __ATOMIC_RELEASE);
    thread_terminate(current_thread());
}

int rebootBootloaderSysctl(struct sysctl_oid *oid, void *, int, struct sysctl_req *req) {
    int value = 0;
    const int err = sysctl_handle_int(oid, &value, 0, req);
    if (err || !req->newptr || value == 0) return err;
    if (value != 1) return EINVAL;
    char msg[128];
    const int rc = nt01_boot_reset_bootloader(msg, sizeof(msg));
    IOLog("[nt01-power] sysctl reboot-bootloader: %s (rc=%d)\n", msg, rc);
    return rc ? EIO : 0;
}

// Qualcomm SCM TZ download-mode SMC helpers (CAF qcom_scm.c ABI, FAST_CALL SMC64 SiP only).
// Handles INTERRUPTED resume, WAITQ_WAKE ack, and V2_EBUSY retry under global nt01_scm_lock.
struct TzSmcRes { int64_t x0; uint64_t x1; };

TzSmcRes tzSmcLocked(uint64_t fn, uint32_t arginfo, uint64_t a0, uint64_t a1) {
    TzSmcRes res = {-1, 0ull};
    for (unsigned busy = 0u; busy < 20u; ++busy) {
        uint64_t nextFn = fn, cookie = 0ull;
        uint32_t curArgs = arginfo;
        uint64_t cur0 = a0, cur1 = a1, cur2 = 0ull, cur3 = 0ull;
        nt01_scm_lock();
        bool retryBusy = false;
        for (unsigned resumes = 0u; resumes < 100000u; ++resumes) {
            register uint64_t x0 __asm__("x0") = nextFn;
            register uint64_t x1 __asm__("x1") = curArgs;
            register uint64_t x2 __asm__("x2") = cur0;
            register uint64_t x3 __asm__("x3") = cur1;
            register uint64_t x4 __asm__("x4") = cur2;
            register uint64_t x5 __asm__("x5") = cur3;
            register uint64_t x6 __asm__("x6") = cookie;
            register uint64_t x7 __asm__("x7") = 0u;
            __asm__ volatile("smc #0"
                             : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                             :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
            const int64_t st = static_cast<int64_t>(x0);
            if (st == 1) {  // QCOM_SCM_INTERRUPTED
                nextFn = 1u;
                cookie = x6;
                continue;
            }
            if (st == 3) {  // QCOM_SCM_WAITQ_WAKE
                nextFn = (1ull << 30) | (2ull << 24) | (0x24ull << 8) | 0x01ull;
                curArgs = 1u;
                cur0 = x2 & 0xffffffffu;
                cur1 = cur2 = cur3 = 0ull;
                cookie = 0ull;
                continue;
            }
            res = {st, x1};
            if (st == -12) retryBusy = true;
            break;
        }
        nt01_scm_unlock();
        if (!retryBusy) break;
        IOSleep(30);
    }
    return res;
}

int tzIoRead(uint64_t addr, uint32_t &outVal) {
    TzSmcRes r = tzSmcLocked(0xc2000501ULL, 1u, addr, 0ull);
    outVal = static_cast<uint32_t>(r.x1 & 0xffffffffull);
    return r.x0 == 0 ? 0 : static_cast<int>(r.x0);
}

int tzIoWrite(uint64_t addr, uint32_t val) {
    TzSmcRes r = tzSmcLocked(0xc2000502ULL, 2u, addr, static_cast<uint64_t>(val));
    return r.x0 == 0 ? 0 : static_cast<int>(r.x0);
}

int rebootEdlSysctl(struct sysctl_oid *oid, void *, int, struct sysctl_req *req) {
    int value = 0;
    const int err = sysctl_handle_int(oid, &value, 0, req);
    if (err || !req->newptr || value == 0) return err;
    if (value != 1) return EINVAL;
    char msg[128];
    const int rc = nt01_boot_reset_edl(msg, sizeof(msg));
    IOLog("[nt01-power] sysctl reboot-edl: %s (rc=%d)\n", msg, rc);
    return rc ? EIO : 0;
}

void registerSysctl() {
    if (gSysctlRegistered) return;
    gSysctlRegistered = 1;
    auto &oid = gRebootBootloaderOid;
    oid.oid_parent = &sysctl__kern_children;
    oid.oid_number = OID_AUTO;
    oid.oid_kind = int(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    oid.oid_name = "nt01_reboot_bootloader";
    oid.oid_handler = rebootBootloaderSysctl;
    oid.oid_fmt = "I";
    oid.oid_descr = "Write 1 to set PMIC SDAM bootloader flag and PSCI reset";
    oid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&oid);

    auto &edl = gRebootEdlOid;
    edl.oid_parent = &sysctl__kern_children;
    edl.oid_number = OID_AUTO;
    edl.oid_kind = int(CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED | CTLFLAG_OID2);
    edl.oid_name = "nt01_reboot_edl";
    edl.oid_handler = rebootEdlSysctl;
    edl.oid_fmt = "I";
    edl.oid_descr = "Write 1 to set PMIC SDAM EDL flag (reason 3) and PSCI reset";
    edl.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&edl);
}
}  // namespace

extern "C" {
void nt01_boot_reset_install_platform(void) {
    gPlatformOffAvailable = static_cast<int32_t>(psciCall(NT01_PSCI_FEATURES, NT01_PSCI_SYSTEM_OFF)) >= 0;
    gPlatformResetAvailable = static_cast<int32_t>(psciCall(NT01_PSCI_FEATURES, NT01_PSCI_SYSTEM_RESET)) >= 0;
    int (*expected)(unsigned) = nullptr;
    const bool installed = __atomic_compare_exchange_n(
        &PE_halt_restart, &expected, platformHaltRestart, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    registerSysctl();
    IOLog("[nt01-power] platform handler %s off=%d reset=%d\n",
          installed ? "installed" : "retained", gPlatformOffAvailable, gPlatformResetAvailable);
}

void nt01_boot_watchdog_start(void) {
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("uefi-watchdog", &enabled, sizeof(enabled)) || enabled != 1u) return;
    unsigned expected = 0;
    if (!__atomic_compare_exchange_n(&gWdtStarted, &expected, 1u, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) return;
    uint64_t since = 0;
    const int64_t status = static_cast<int64_t>(smc2(NT01_WDT_STATUS, 0, 0, &since));
    __atomic_store_n(&nt01_wdt_stats[0], static_cast<int32_t>(status), __ATOMIC_RELAXED);
    if (status != 0) {
        IOLog("[nt01-wdt] Gunyah watchdog status=%lld (not armed)\n", static_cast<long long>(status));
        return;
    }
    const int32_t pingRc = static_cast<int32_t>(smc2(NT01_WDT_PING, 0, 0, nullptr));
    __atomic_store_n(&nt01_wdt_stats[1], pingRc, __ATOMIC_RELAXED);
    if (pingRc != 0) {
        IOLog("[nt01-wdt] initial ping failed rc=%d\n", pingRc);
        return;
    }
    thread_t thread = THREAD_NULL;
    if (kernel_thread_start(watchdogThread, nullptr, &thread) == KERN_SUCCESS) {
        thread_deallocate(thread);
        IOLog("[nt01-wdt] keeper started (last-ping=%llu ms)\n", static_cast<unsigned long long>(since));
    }
}

void nt01_boot_watchdog_stop(void) {
    __atomic_store_n(&gWdtStopped, 1u, __ATOMIC_RELEASE);
}

int nt01_boot_reset_probe(char *text, unsigned cap) {
    const uint64_t ver = psciCall(NT01_PSCI_VERSION, 0);
    const int64_t fReset = static_cast<int64_t>(psciCall(NT01_PSCI_FEATURES, NT01_PSCI_SYSTEM_RESET));
    const int64_t f2_32 = static_cast<int64_t>(psciCall(NT01_PSCI_FEATURES, NT01_PSCI_SYSTEM_RESET2_32));
    const int64_t f2_64 = static_cast<int64_t>(psciCall(NT01_PSCI_FEATURES, NT01_PSCI_SYSTEM_RESET2_64));
    ResetMaps m = {};
    uint8_t cell = 0xffu;
    const int openRc = openMaps(&m, 0);
    int readRc = -1;
    if (!openRc) readRc = nt01_br_read8(m.obs, &m.a, m.f.apid, NT01_PMIC_REBOOT_CELL, &cell);
    const int writable = !openRc && !readRc && m.f.owner == m.a.ee;
    if (text && cap) {
        snprintf(text, cap,
                 "psci v%x reset=%lld r2_32=%lld r2_64=%lld | spmi v%08x open=%d find=%d apid=%d owner=%d cell=%02x ok=%d",
                 static_cast<unsigned>(ver), static_cast<long long>(fReset),
                 static_cast<long long>(f2_32), static_cast<long long>(f2_64),
                 m.a.core ? m.f.version : 0u, openRc, m.find,
                 m.find ? -1 : m.f.apid, m.find ? -1 : m.f.owner, cell, writable);
    }
    unmapAll(&m);
    return writable ? 0 : 1;
}

int nt01_boot_reset_bootloader(char *text, unsigned cap) {
    ResetMaps m = {};
    uint8_t before = 0xffu;
    uint8_t after = 0xffu;
    int rc = openMaps(&m, 1);
    if (rc) {
        if (text && cap) snprintf(text, cap, "reset refused: open=%d find=%d", rc, m.find);
        unmapAll(&m);
        return rc;
    }
    if (m.f.owner != m.a.ee) {
        if (text && cap) snprintf(text, cap, "reset refused: apid %d owned by EE %d", m.f.apid, m.f.owner);
        unmapAll(&m);
        return 5;
    }
    rc = nt01_br_set_bootloader(m.obs, m.chn, &m.a, m.f.apid, &before, &after);
    if (text && cap) snprintf(text, cap, "reset: cell %02x -> %02x rc=%d", before, after, rc);
    unmapAll(&m);
    if (rc) return 10 + rc;
    psciCall(NT01_PSCI_SYSTEM_RESET, 0);
    return 99;
}

int nt01_boot_reset_edl(char *text, unsigned cap) {
    // Verified live on NT01 (kernel 31c44619): SDAM 0x071:0x48 reason=3 performs a normal reboot,
    // NOT 9008 (Valve Deckard mode-edl=3 is board-specific). Stock Android "reboot edl" on NT01
    // uses CAF qcom_scm_set_download_mode(QCOM_DOWNLOAD_EDL=1): DT /firmware/qcom_scm gives
    // qcom,dload-mode = <syscon@1fc0000, 0x19000> -> TCSR dload_mode_addr = 0x01fd9000 written
    // via TZ SCM_IO_WRITE (0xC2000502), followed by warm PSCI SYSTEM_RESET.
    constexpr uint64_t kTcsrDloadAddr = 0x01fd9000ULL;
    constexpr uint32_t kQcomDownloadEdl = 1u;
    uint32_t before = 0u, after = 0u;
    const int rdBeforeRc = tzIoRead(kTcsrDloadAddr, before);
    const int wrRc = tzIoWrite(kTcsrDloadAddr, kQcomDownloadEdl);
    const int rdAfterRc = tzIoRead(kTcsrDloadAddr, after);

    bool armed = (wrRc == 0 && rdAfterRc == 0 && (after & 0x3fu) != 0u);
    int fallbackRc = -1;
    if (!armed) {
        // Fallback: QCOM_SCM_SVC_BOOT (1) / QCOM_SCM_BOOT_SET_DLOAD_MODE (0x10) -> fast SMC 0xC2000110.
        TzSmcRes r = tzSmcLocked(0xc2000110ULL, 2u, static_cast<uint64_t>(kQcomDownloadEdl), 0ull);
        fallbackRc = static_cast<int>(r.x0);
        armed = (r.x0 == 0);
    }

    if (text && cap) {
        snprintf(text, cap, "edl-tz: tcsr=%08x rd=%d wr=%d after=%08x/%d fb=%d armed=%d",
                 before, rdBeforeRc, wrRc, after, rdAfterRc, fallbackRc, armed ? 1 : 0);
    }
    IOLog("[nt01-power] %s\n", (text && cap) ? text : "edl-tz");
    if (!armed) {
        // Refuse to reboot blindly when TrustZone download-mode arming failed.
        return 100;
    }
    psciCall(NT01_PSCI_SYSTEM_RESET, 0);
    return 99;
}
}  // extern "C"
