// SPDX-License-Identifier: BSD-2-Clause-Patent
// NT01 Test 25 WCN7850 Ath12k board glue: Apps SMMU Stage-1 stream mapping at 32-bit IOVA
// 0x98000000..0x9FFFFFFF, 128 MiB discontiguous WC DMA arena with power-of-two allocator,
// PCIe cap/ASPM/MSI setup, firmware cache + wlan_mac.bin synthesis, native kern-control
// transport (with NW_CONTROL_GET_SESSION), and live telemetry for HUD / kern.nt01_wifi_diag.
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <libkern/c++/OSData.h>
#include <kern/clock.h>
#include <kern/cpu_data.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <sys/kern_control.h>
#include <sys/kern_control_private.h>
#include <sys/kpi_mbuf.h>
#include <sys/socket.h>
#include <stdarg.h>
#include <stdint.h>
#include <string.h>
#include "Nt01Hardware.h"
#include "WifiFirmware.h"
#include "nw_abi.h"
#include "nw_control.h"
#include "nw_control_endpoint.h"

extern "C" volatile uint32_t nt01_wifi_stats[16];
extern "C" volatile int native_gpu_addon_stage;
extern "C" int nt01_wifi_firmware_read(const char *name, uint8_t **data, size_t *size);
extern "C" void nt01_wifi_net_start(const uint8_t mac[6]);

// Test 25 runtime telemetry (read by 4-line HUD and kern.nt01_wifi_diag):
// [0] rt_stage (0..7), [1] rt_err (int32_t), [2] rt_fail_step (0..13),
// [3] nw_stage (nw_wifi_stats.stage), [4] nw_sta_state, [5] nw_bss_seen, [6] nw_scans,
// [7] ctl_conns, [8] ctl_active, [9] (smmu_bank << 16) | smmu_slot_radio, [10] smmu_fsr,
// [11] dma_peak_kib, [12] dma_fail, [13] fw_err, [14] addon_stage, [15] bhi_ee_live
extern "C" volatile uint32_t nt01_wifi_rt_stats[16] = {};

extern "C" void native_wifi_logf(int level, const char *fmt, ...) {
    char line[192];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt ? fmt : "", ap);
    va_end(ap);
    IOLog("NT01 WiFi[%d]: %s\n", level, line);
}
// Optional BootUiTrace hooks are not part of the NT01 driver archive. Keep the
// Wi-Fi stall reporter callable without introducing unresolved imports.
extern "C" int boot_kthread_report(const char *, char *out, unsigned size) {
    if (out && size) out[0] = '\0';
    return ENOENT;
}
extern "C" unsigned boot_cpu_kick(char *out, unsigned size) {
    if (out && size) out[0] = '\0';
    return 0;
}
// Optional integrations are not present in the NT01 driver archive. Keep the
// Wi-Fi power-policy and AWDL paths linkable when those integrations are absent.
extern "C" void nt01_wifi_awdl_radio_power(int) {}
extern "C" void nt01_backlight_policy_refresh(void) {}

namespace {

constexpr uint64_t kWifiIova = 0x98000000ULL;
constexpr uint32_t kWifiArenaBytes = 128u << 20;
constexpr uint32_t kArenaBlocks = 32768u;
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

struct Mmio {
    IOMemoryMap *map = nullptr;
    volatile uint32_t *va = nullptr;
};

struct ArenaBlock {
    uint32_t off;
    uint32_t size;
    bool used;
};

struct Arena {
    uint8_t *va = nullptr;
    uint64_t iova = 0;
    size_t bytes = 0;
    ArenaBlock *blocks = nullptr;
    unsigned count = 0;
    size_t used = 0;
    size_t peak = 0;
    unsigned failures = 0;
};

struct FwCache {
    char name[24];
    uint8_t *data;
    size_t size;
    bool tried;
};

Mmio gBar, gCfg, gSmmu;
IOBufferMemoryDescriptor *gTables;
IOBufferMemoryDescriptor *gArenaDesc;
Arena gArena;
FwCache gFw[8];
uint32_t gSmmuBank = 0xffffffffu;
uint32_t gSmmuPages = 0u;
uint32_t gSmmuSlotRoot = 0xffffffffu;
uint32_t gSmmuSlotRadio = 0xffffffffu;
uint32_t gPcieCap = 0u;
uint16_t gMsiCap = 0u;
uint32_t gStarted = 0u;
uint32_t gWakePending = 0u;

void setRtFail(uint32_t step, int32_t err) {
    __atomic_store_n(&nt01_wifi_rt_stats[2], step, __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_rt_stats[1], static_cast<uint32_t>(err), __ATOMIC_RELEASE);
}

void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }
void isbBarrier() { __asm__ volatile("dsb sy\n\tisb" ::: "memory"); }

void cleanRange(const void *ptr, size_t bytes) {
    const uintptr_t start = reinterpret_cast<uintptr_t>(ptr) & ~uintptr_t(63u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(ptr) + bytes;
    for (uintptr_t at = start; at < end; at += 64u) {
        __asm__ volatile("dc cvac, %0" :: "r"(at) : "memory");
    }
    barrier();
}

bool mapMmio(Mmio &m, uint64_t pa, size_t bytes) {
    IODeviceMemory *mem = IODeviceMemory::withRange(pa, bytes);
    m.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    m.va = m.map ? reinterpret_cast<volatile uint32_t *>(m.map->getVirtualAddress()) : nullptr;
    return m.va != nullptr;
}

void unmapMmio(Mmio &m) {
    if (m.map) m.map->release();
    m = {};
}

unsigned smmuAddressBits(unsigned code) {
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
    cb[kCbTlbiAsid / 4u] = 0u;
    cb[kCbTlbSync / 4u] = 0u;
    barrier();
    for (unsigned i = 0u; i < 1000u; ++i) {
        if ((cb[kCbTlbStatus / 4u] & 1u) == 0u) return true;
        IODelay(10);
    }
    return false;
}

bool routeStream(volatile uint32_t *smmu, unsigned slot, unsigned bank, uint16_t sid) {
    smmu[0xc00u / 4u + slot] = bank;
    barrier();
    if (smmu[0xc00u / 4u + slot] != bank) return false;
    smmu[0x800u / 4u + slot] = 0x80000000u | sid;
    barrier();
    return smmu[0x800u / 4u + slot] == (0x80000000u | sid) &&
           smmu[0xc00u / 4u + slot] == bank;
}

// Allocate a 128 MiB discontiguous WC DMA arena and map its 4 KiB pages into an
// unused Apps SMMU Stage-1 context bank at 32-bit IOVA 0x98000000..0x9FFFFFFF.
bool setupSmmuAndArena() {
    if (gArenaDesc && gTables && gSmmu.va && gSmmuBank != 0xffffffffu) return true;
    if (!gSmmu.va && !mapMmio(gSmmu, NT01_APPS_SMMU_BASE, NT01_APPS_SMMU_SIZE)) {
        setRtFail(1u, ENXIO);
        return false;
    }
    volatile uint32_t *s = gSmmu.va;
    const uint32_t scr0 = s[0u];
    const uint32_t idr0 = s[0x20u / 4u];
    const uint32_t idr1 = s[0x24u / 4u];
    const uint32_t idr2 = s[0x28u / 4u];
    if ((scr0 & 9u) != 0u || scr0 == UINT32_MAX || !(idr0 & (1u << 30)) || !(idr2 & (1u << 12))) {
        setRtFail(2u, ENOTSUP);
        return false;
    }
    unsigned groups = idr0 & 0xffu;
    if (groups > 128u) groups = 128u;
    const unsigned banks = idr1 & 0xffu;
    const unsigned pages = 1u << (((idr1 >> 28) & 7u) + 1u);
    const unsigned oas = (idr2 >> 4) & 7u;
    const unsigned paBits = smmuAddressBits(oas);
    if (!groups || banks < 3u || banks > 128u || pages > 128u || (idr1 >> 31) != 0u ||
        (pages + banks) * 4096u > NT01_APPS_SMMU_SIZE || paBits < 36u) {
        setRtFail(3u, ENOTSUP);
        return false;
    }
    const uint64_t paLimit = (paBits >= 64u) ? UINT64_MAX : (1ULL << paBits);

    uint64_t usedBanks[2] = {};
    unsigned slotRoot = 0xffffffffu;
    unsigned slotRadio = 0xffffffffu;
    unsigned free0 = 0xffffffffu;
    unsigned free1 = 0xffffffffu;
    for (unsigned i = 0u; i < groups; ++i) {
        const uint32_t smr = s[0x800u / 4u + i];
        if (!(smr & 0x80000000u)) {
            if (free0 == 0xffffffffu) free0 = i;
            else if (free1 == 0xffffffffu) free1 = i;
            continue;
        }
        const uint32_t s2cr = s[0xc00u / 4u + i];
        if (((s2cr >> 16) & 3u) == 0u) {
            const unsigned b = s2cr & 0x7fu;
            usedBanks[b / 64u] |= 1ULL << (b % 64u);
        }
        if ((smr & 0x7fff7fffu) == NT01_PCIE0_SID_ROOT) slotRoot = i;
        else if ((smr & 0x7fff7fffu) == NT01_PCIE0_SID_RADIO) slotRadio = i;
    }
    if (slotRadio == 0xffffffffu) {
        slotRadio = free0;
        free0 = 0xffffffffu;
    }
    if (slotRoot == 0xffffffffu) {
        slotRoot = (free0 != 0xffffffffu) ? free0 : free1;
    }
    if (slotRadio == 0xffffffffu || slotRoot == 0xffffffffu || slotRadio == slotRoot) {
        setRtFail(4u, ENOSPC);
        return false;
    }

    unsigned chosenBank = 0xffffffffu;
    for (unsigned pass = 0u; pass < 2u && chosenBank == 0xffffffffu; ++pass) {
        for (unsigned b = 1u; b + 1u < banks; ++b) {
            if (banks > 5u && b == 4u) continue;
            if ((usedBanks[b / 64u] >> (b % 64u)) & 1ULL) continue;
            volatile uint32_t *cand = s + (pages + b) * 1024u;
            if ((cand[kCbSctlr / 4u] & 1u) != 0u) continue;
            if (pass == 0u &&
                (s[0x1000u / 4u + b] != 0u || s[0x1800u / 4u + b] != 0u)) {
                continue;
            }
            chosenBank = b;
            break;
        }
    }
    if (chosenBank == 0xffffffffu) {
        setRtFail(5u, ENOSPC);
        return false;
    }

    constexpr unsigned kLeaves = kWifiArenaBytes >> 21;
    constexpr unsigned kTableBytes = (2u + kLeaves) * 4096u;
    const IOOptionBits baseOpts = static_cast<IOOptionBits>(kIODirectionInOut) |
                                  static_cast<IOOptionBits>(kIOMemoryMapperNone);
    IOBufferMemoryDescriptor *tables = IOBufferMemoryDescriptor::inTaskWithOptions(
        kernel_task, baseOpts, kTableBytes, 16384u);
    IOBufferMemoryDescriptor *arena = IOBufferMemoryDescriptor::inTaskWithOptions(
        kernel_task, baseOpts | kIOMapWriteCombineCache, kWifiArenaBytes, 16384u);
    if (!tables || !arena ||
        tables->prepare() != kIOReturnSuccess ||
        arena->prepare() != kIOReturnSuccess ||
        !tables->getBytesNoCopy() || !arena->getBytesNoCopy()) {
        OSSafeReleaseNULL(tables);
        OSSafeReleaseNULL(arena);
        setRtFail(6u, ENOMEM);
        return false;
    }

    auto *words = static_cast<uint64_t *>(tables->getBytesNoCopy());
    bzero(words, kTableBytes);
    uint64_t rootPa = 0u;
    for (unsigned i = 0u; i < 2u + kLeaves; ++i) {
        IOByteCount segLen = 0u;
        const uint64_t phys = tables->getPhysicalSegment(static_cast<IOByteCount>(i) * 4096u, &segLen, kIOMemoryMapperNone);
        if (!phys || phys >= paLimit || (phys & 4095u) != 0u || segLen < 4096u) {
            tables->complete();
            arena->complete();
            OSSafeReleaseNULL(tables);
            OSSafeReleaseNULL(arena);
            setRtFail(7u, EFAULT);
            return false;
        }
        if (i == 0u) rootPa = phys;
        else if (i == 1u) words[kWifiIova >> 30] = phys | 3ULL;
        else words[512u + ((kWifiIova >> 21) & 511u) + (i - 2u)] = phys | 3ULL;
    }
    for (uint32_t at = 0u; at < kWifiArenaBytes;) {
        IOByteCount segLen = 0u;
        const uint64_t phys = arena->getPhysicalSegment(at, &segLen, kIOMemoryMapperNone);
        if (!phys || phys >= paLimit || (phys & 4095u) != 0u || !segLen || (segLen & 4095u) != 0u ||
            segLen > (kWifiArenaBytes - at) || segLen > (paLimit - phys)) {
            tables->complete();
            arena->complete();
            OSSafeReleaseNULL(tables);
            OSSafeReleaseNULL(arena);
            setRtFail(8u, EFAULT);
            return false;
        }
        for (uint64_t j = 0u; j < segLen; j += 4096u) {
            words[1024u + ((at + j) >> 12)] = (phys + j) | (3ULL << 53) | (1ULL << 10) | (1ULL << 6) | 3ULL;
        }
        at += static_cast<uint32_t>(segLen);
    }
    bzero(arena->getBytesNoCopy(), kWifiArenaBytes);
    cleanRange(words, kTableBytes);

    volatile uint32_t *cb = s + (pages + chosenBank) * 1024u;
    const uint32_t staleFsr = cb[kCbFsr / 4u];
    if ((staleFsr & kSmmuFaults) != 0u) {
        cb[kCbFsr / 4u] = staleFsr;
        barrier();
    }
    s[0x1800u / 4u + chosenBank] = 1u;
    s[0x1000u / 4u + chosenBank] = 0x10000u;
    cb[kCbTcr2 / 4u] = oas | (7u << 15);
    cb[kCbTtbr0 / 4u] = static_cast<uint32_t>(rootPa);
    cb[kCbTtbr0 / 4u + 1u] = static_cast<uint32_t>(rootPa >> 32);
    cb[kCbTtbr1 / 4u] = 0u;
    cb[kCbTtbr1 / 4u + 1u] = 0u;
    cb[kCbTcr / 4u] = 32u | (1u << 23);
    cb[kCbMair0 / 4u] = 0x44u;
    cb[kCbMair1 / 4u] = 0u;
    barrier();
    if (cb[kCbTtbr0 / 4u] != static_cast<uint32_t>(rootPa) ||
        cb[kCbTtbr0 / 4u + 1u] != static_cast<uint32_t>(rootPa >> 32) ||
        cb[kCbTcr / 4u] != (32u | (1u << 23)) ||
        !smmuTlbFlush(cb)) {
        tables->complete();
        arena->complete();
        OSSafeReleaseNULL(tables);
        OSSafeReleaseNULL(arena);
        setRtFail(9u, EIO);
        return false;
    }

    // Retain page tables and arena permanently once context bank translation is enabled.
    gTables = tables;
    gArenaDesc = arena;
    cb[kCbSctlr / 4u] = 0x61u;
    isbBarrier();
    const uint32_t fsr = cb[kCbFsr / 4u];
    __atomic_store_n(&nt01_wifi_rt_stats[10], fsr, __ATOMIC_RELEASE);
    if ((cb[kCbSctlr / 4u] & 0x61u) != 0x61u || (fsr & kSmmuFaults) != 0u) {
        setRtFail(10u, EIO);
        return false;
    }
    if (!routeStream(s, slotRoot, chosenBank, static_cast<uint16_t>(NT01_PCIE0_SID_ROOT)) ||
        !routeStream(s, slotRadio, chosenBank, static_cast<uint16_t>(NT01_PCIE0_SID_RADIO))) {
        setRtFail(11u, EIO);
        return false;
    }

    gSmmuBank = chosenBank;
    gSmmuPages = pages;
    gSmmuSlotRoot = slotRoot;
    gSmmuSlotRadio = slotRadio;
    __atomic_store_n(&nt01_wifi_rt_stats[9], (chosenBank << 16) | (slotRadio & 0xffffu), __ATOMIC_RELEASE);
    IOLog("NT01 WiFi: SMMU Stage-1 bank=%u slots=%u/%u iova=0x%llx size=%u MiB oas=%u\n",
          chosenBank, slotRoot, slotRadio, static_cast<unsigned long long>(kWifiIova),
          kWifiArenaBytes >> 20, oas);
    return true;
}

bool arenaInit() {
    if (!gArenaDesc || !gArenaDesc->getBytesNoCopy()) return false;
    if (!gArena.blocks) {
        gArena.blocks = static_cast<ArenaBlock *>(IOMallocData(kArenaBlocks * sizeof(ArenaBlock)));
    }
    if (!gArena.blocks) return false;
    gArena.va = static_cast<uint8_t *>(gArenaDesc->getBytesNoCopy());
    gArena.iova = kWifiIova;
    gArena.bytes = kWifiArenaBytes;
    // Page 0 (0x98000000) is reserved as the MSI sink target.
    gArena.blocks[0] = {4096u, kWifiArenaBytes - 4096u, false};
    gArena.count = 1u;
    gArena.used = 4096u;
    gArena.peak = 4096u;
    gArena.failures = 0u;
    bzero(gArena.va, gArena.bytes);
    barrier();
    return true;
}

struct AllocHeader {
    size_t bytes;
};

void *platAlloc(size_t n) {
    if (n > SIZE_MAX - sizeof(AllocHeader)) return nullptr;
    auto *h = static_cast<AllocHeader *>(IOMallocData(sizeof(AllocHeader) + n));
    if (!h) return nullptr;
    h->bytes = n;
    return h + 1;
}

void platFree(void *p) {
    if (!p) return;
    auto *h = static_cast<AllocHeader *>(p) - 1;
    IOFreeData(h, sizeof(AllocHeader) + h->bytes);
}

// Coalescing free-list allocator with power-of-two alignment for WCN7850 BHI/QMI buffers.
void *dmaAlloc(size_t n, uint64_t *bus) {
    if (!gArena.blocks || !gArena.va) {
        gArena.failures = gArena.failures + 1u;
        return nullptr;
    }
    n = (n + 63u) & ~size_t(63u);
    if (n >= 4096u) n = (n + 4095u) & ~size_t(4095u);
    uint32_t align = 64u;
    if (n >= 4096u) {
        align = 4096u;
        while (align < n && align < (1u << 28)) align <<= 1u;
    }
    for (unsigned i = 0u; i < gArena.count; ++i) {
        ArenaBlock &b = gArena.blocks[i];
        if (b.used) continue;
        const uint32_t start = (b.off + align - 1u) & ~(align - 1u);
        const uint32_t pad = start - b.off;
        if (b.size < pad + n) continue;
        const bool tail = b.size > pad + n;
        const unsigned extra = (pad ? 1u : 0u) + (tail ? 1u : 0u);
        if (gArena.count + extra > kArenaBlocks) continue;
        const ArenaBlock whole = b;
        if (extra) {
            memmove(&gArena.blocks[i + extra], &gArena.blocks[i],
                    (gArena.count - i) * sizeof(ArenaBlock));
            gArena.count += extra;
        }
        unsigned at = i;
        if (pad) {
            gArena.blocks[at] = {whole.off, pad, false};
            ++at;
        }
        gArena.blocks[at] = {start, static_cast<uint32_t>(n), true};
        if (tail) {
            gArena.blocks[at + 1u] = {start + static_cast<uint32_t>(n),
                                      whole.size - pad - static_cast<uint32_t>(n), false};
        }
        uint8_t *p = gArena.va + start;
        gArena.used += n;
        if (gArena.used > gArena.peak) gArena.peak = gArena.used;
        bzero(p, n);
        barrier();
        if (bus) *bus = gArena.iova + start;
        return p;
    }
    gArena.failures = gArena.failures + 1u;
    return nullptr;
}

void dmaFree(size_t, void *p, uint64_t) {
    if (!p || !gArena.blocks || !gArena.va) return;
    const auto *bytes = static_cast<const uint8_t *>(p);
    if (bytes < gArena.va || bytes >= gArena.va + gArena.bytes) return;
    const uint32_t off = static_cast<uint32_t>(bytes - gArena.va);
    for (unsigned i = 0u; i < gArena.count; ++i) {
        if (gArena.blocks[i].off != off || !gArena.blocks[i].used) continue;
        gArena.used -= gArena.blocks[i].size;
        gArena.blocks[i].used = false;
        if (i + 1u < gArena.count && !gArena.blocks[i + 1u].used) {
            gArena.blocks[i].size += gArena.blocks[i + 1u].size;
            memmove(&gArena.blocks[i + 1u], &gArena.blocks[i + 2u],
                    (gArena.count - i - 2u) * sizeof(ArenaBlock));
            --gArena.count;
        }
        if (i > 0u && !gArena.blocks[i - 1u].used) {
            gArena.blocks[i - 1u].size += gArena.blocks[i].size;
            memmove(&gArena.blocks[i], &gArena.blocks[i + 1u],
                    (gArena.count - i - 1u) * sizeof(ArenaBlock));
            --gArena.count;
        }
        return;
    }
}

uint64_t dmaMap(void *p, size_t n, int) {
    if (!p || !gArena.va) return 0u;
    const auto *bytes = static_cast<const uint8_t *>(p);
    if (bytes < gArena.va || bytes + n > gArena.va + gArena.bytes) return 0u;
    return gArena.iova + static_cast<uint64_t>(bytes - gArena.va);
}

void dmaSync(uint64_t, size_t, int) {
    barrier();
}

uint64_t nowNs() {
    uint64_t ns = 0u;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

uint64_t nowBootNs() {
    uint64_t ns = 0u;
    absolutetime_to_nanoseconds(mach_continuous_time(), &ns);
    return ns;
}

uint64_t nowMs() { return nowNs() / 1000000u; }
void sleepMs(unsigned ms) { IOSleep(ms); }
void busyUs(unsigned us) { IODelay(us); }
void platLog(int level, const char *line) { IOLog("NT01 WiFi[%d]: %s\n", level, line ? line : ""); }
void platPoll() { nw_wifi_poll(); }
void platHalt() { IOLog("NT01 WiFi: Ath12k requested halt\n"); }

bool boardMac(uint8_t m[6]) {
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    OSData *id = chosen ? OSDynamicCast(OSData, chosen->getProperty("unique-chip-id")) : nullptr;
    uint64_t seed = 0u;
    if (id && id->getLength() >= sizeof(seed)) memcpy(&seed, id->getBytesNoCopy(), sizeof(seed));
    OSSafeReleaseNULL(chosen);
    if (!seed) return false;
    uint64_t h = 0xcbf29ce484222325ull;
    for (unsigned i = 0u; i < 8u; ++i) h = (h ^ ((seed >> (8u * i)) & 0xffu)) * 0x100000001b3ull;
    for (unsigned i = 0u; i < 6u; ++i) m[i] = static_cast<uint8_t>(h >> (8u * i));
    m[0] = static_cast<uint8_t>((m[0] & 0xfeu) | 0x02u);
    return true;
}

void publishMac() {
    uint8_t m[6] = {};
    if (!boardMac(m)) return;
    if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
        if (!chosen->getProperty("mac-address-wifi0")) chosen->setProperty("mac-address-wifi0", m, sizeof(m));
        chosen->release();
    }
    if (IORegistryEntry *wlan = IORegistryEntry::fromPath("/arm-io/wlan", gIODTPlane)) {
        if (!wlan->getProperty("local-mac-address")) wlan->setProperty("local-mac-address", m, sizeof(m));
        wlan->release();
    }
}

int macFile(const uint8_t **data, size_t *size) {
    static char text[40];
    static size_t len = 0u;
    if (!len) {
        uint8_t m[6] = {};
        if (!boardMac(m)) return ENOENT;
        len = static_cast<size_t>(snprintf(text, sizeof(text), "address=%02x%02x%02x%02x%02x%02x\n",
                                           m[0], m[1], m[2], m[3], m[4], m[5]));
    }
    *data = reinterpret_cast<const uint8_t *>(text);
    *size = len;
    return 0;
}

const char *basenameOf(const char *path) {
    const char *base = path;
    for (const char *c = path; *c; ++c) {
        if (*c == '/') base = c + 1;
    }
    return base;
}

int fwGet(const char *name, const uint8_t **data, size_t *size) {
    if (!name || !data || !size) return EINVAL;
    const char *base = basenameOf(name);
    if (!strcmp(base, "wlan_mac.bin")) return macFile(data, size);
    FwCache *slot = nullptr;
    for (auto &f : gFw) {
        if (f.tried && !strncmp(f.name, base, sizeof(f.name))) {
            slot = &f;
            break;
        }
    }
    if (!slot) {
        for (auto &f : gFw) {
            if (!f.tried) {
                slot = &f;
                strlcpy(f.name, base, sizeof(f.name));
                f.tried = true;
                break;
            }
        }
    }
    if (!slot) return ENOSPC;
    if (!slot->data && slot->size == 0u) {
        uint8_t *owned = nullptr;
        size_t length = 0u;
        const int e = nt01_wifi_firmware_read(base, &owned, &length);
        if (e) {
            __atomic_store_n(&nt01_wifi_rt_stats[13], static_cast<uint32_t>(e), __ATOMIC_RELEASE);
            return e;
        }
        slot->data = owned;
        slot->size = length;
        IOLog("NT01 WiFi: cached firmware %s (%zu B)\n", base, length);
    }
    if (!slot->data) return ENOENT;
    *data = slot->data;
    *size = slot->size;
    return 0;
}

int cfgRead(int off, int size, uint32_t *v) {
    if (!gCfg.va || !v) return EINVAL;
    uint32_t o = static_cast<uint32_t>(off);
    if (o & 0x80000000u) {
        if (!gPcieCap) return EINVAL;
        o = gPcieCap + (o & 0x7fffffffu);
    }
    if (o >= 0x1000u) return EINVAL;
    const uint32_t w = gCfg.va[(o & ~3u) / 4u];
    *v = (size == 4) ? w : (size == 2 ? ((w >> ((o & 2u) * 8u)) & 0xffffu) : ((w >> ((o & 3u) * 8u)) & 0xffu));
    return 0;
}

int cfgWrite(int off, int size, uint32_t v) {
    if (!gCfg.va) return EINVAL;
    uint32_t o = static_cast<uint32_t>(off);
    if (o & 0x80000000u) {
        if (!gPcieCap) return EINVAL;
        o = gPcieCap + (o & 0x7fffffffu);
    }
    if (o >= 0x1000u) return EINVAL;
    if (size == 4) {
        gCfg.va[o / 4u] = v;
    } else {
        const unsigned sh = (size == 2 ? (o & 2u) : (o & 3u)) * 8u;
        const uint32_t mask = (size == 2 ? 0xffffu : 0xffu) << sh;
        volatile uint32_t *p = gCfg.va + (o & ~3u) / 4u;
        *p = (*p & ~mask) | ((v << sh) & mask);
    }
    barrier();
    return 0;
}

int msiTarget(uint32_t *lo, uint32_t *hi, uint32_t *data) {
    if (!lo || !hi || !data || !gArena.iova) return ENXIO;
    *lo = static_cast<uint32_t>(gArena.iova);
    *hi = static_cast<uint32_t>(gArena.iova >> 32);
    *data = 0u;
    return 0;
}

bool findCaps() {
    if (!gCfg.va) return false;
    gPcieCap = 0u;
    gMsiCap = 0u;
    uint8_t cap = static_cast<uint8_t>(gCfg.va[0x34u / 4u] & 0xffu);
    for (unsigned guard = 0u; cap >= 0x40u && guard < 48u; ++guard) {
        const uint32_t w = gCfg.va[cap / 4u];
        const uint8_t id = static_cast<uint8_t>(w);
        if (id == 0x10u) gPcieCap = cap;
        else if (id == 0x05u) gMsiCap = cap;
        cap = static_cast<uint8_t>(w >> 8);
    }
    return gPcieCap != 0u && gMsiCap != 0u;
}

void disableAspm() {
    if (!gCfg.va || !gPcieCap) return;
    const uint32_t lc = gCfg.va[(gPcieCap + 0x10u) / 4u];
    gCfg.va[(gPcieCap + 0x10u) / 4u] = lc & ~3u;
    barrier();
}

uint16_t enableMsi() {
    if (!gCfg.va || !gArena.iova || !gMsiCap) return 0u;
    const uint8_t cap = static_cast<uint8_t>(gMsiCap);
    const uint32_t w = gCfg.va[cap / 4u];
    const bool is64 = ((w >> 16) & 0x80u) != 0u;
    gCfg.va[(cap + 4u) / 4u] = static_cast<uint32_t>(gArena.iova);
    if (is64) {
        gCfg.va[(cap + 8u) / 4u] = static_cast<uint32_t>(gArena.iova >> 32);
        gCfg.va[(cap + 12u) / 4u] = 0u;
    } else {
        gCfg.va[(cap + 8u) / 4u] = 0u;
    }
    gCfg.va[cap / 4u] = (w & 0xffffu) | ((((w >> 16) & ~0x70u) | 0x20u | 1u) << 16);
    barrier();
    const uint32_t verify = gCfg.va[cap / 4u];
    const uint32_t addrLo = gCfg.va[(cap + 4u) / 4u];
    const uint32_t addrHi = is64 ? gCfg.va[(cap + 8u) / 4u] : 0u;
    return ((verify & 0x10000u) != 0u && addrLo == static_cast<uint32_t>(gArena.iova) &&
            (!is64 || addrHi == static_cast<uint32_t>(gArena.iova >> 32))) ? gMsiCap : 0u;
}

unsigned waitForRadio(unsigned maxMs) {
    const unsigned ms = nw_wifi_wait_ms(maxMs);
    if (!ms || __atomic_exchange_n(&gWakePending, 0u, __ATOMIC_ACQ_REL)) return 0u;
    if (assert_wait_timeout(reinterpret_cast<event_t>(&gWakePending), THREAD_UNINT, ms, kMillisecondScale) != THREAD_WAITING) {
        return 0u;
    }
    if (__atomic_exchange_n(&gWakePending, 0u, __ATOMIC_ACQ_REL)) {
        clear_wait(current_thread(), THREAD_AWAKENED);
        return 0u;
    }
    return thread_block(THREAD_CONTINUE_NULL) == THREAD_TIMED_OUT ? ms : 0u;
}

void refreshTelemetry(bool netPublished) {
    __atomic_store_n(&nt01_wifi_rt_stats[3], nw_wifi_stats.stage, __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_rt_stats[5], nw_wifi_stats.bss_seen, __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_rt_stats[6], nw_wifi_stats.scans, __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_rt_stats[11], static_cast<uint32_t>(gArena.peak / 1024u), __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_rt_stats[12], gArena.failures, __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_rt_stats[14], static_cast<uint32_t>(native_gpu_addon_stage), __ATOMIC_RELEASE);
    if (netPublished || nw_wifi_stats.stage >= 4u) {
        nw_wifi_status st{};
        nw_wifi_status_get(&st);
        __atomic_store_n(&nt01_wifi_rt_stats[4], st.state, __ATOMIC_RELEASE);
    }
    nw_control_stats cs{};
    nw_wifi_control_stats_get(&cs);
    __atomic_store_n(&nt01_wifi_rt_stats[7], static_cast<uint32_t>(cs.connections), __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_rt_stats[8], static_cast<uint32_t>(cs.active_session), __ATOMIC_RELEASE);
    if (gSmmu.va && gSmmuBank != 0xffffffffu) {
        volatile uint32_t *cb = gSmmu.va + (gSmmuPages + gSmmuBank) * 1024u;
        __atomic_store_n(&nt01_wifi_rt_stats[10], cb[kCbFsr / 4u], __ATOMIC_RELEASE);
    }
    if (gBar.va) {
        const uint32_t bhi = gBar.va[0x28u / 4u];
        if (bhi && !(bhi & 3u) && bhi <= 0x20000u - 0x40u) {
            __atomic_store_n(&nt01_wifi_rt_stats[15], gBar.va[(bhi + 0x28u) / 4u], __ATOMIC_RELEASE);
        }
    }
}

}  // namespace

extern "C" int nt01_wifi_file(const char *name, const uint8_t **data, size_t *size) {
    return fwGet(name, data, size);
}

extern "C" void nt01_wifi_wake(void) {
    if (!__atomic_exchange_n(&gWakePending, 1u, __ATOMIC_RELEASE)) {
        thread_wakeup(reinterpret_cast<event_t>(&gWakePending));
    }
}

namespace {

// Native kern-control transport used by unixnu-wpa_supplicant -Dsheng.
struct ControlClient {
    uint64_t session;
    uint32_t unit;
};

kern_ctl_ref gCtl;
IOLock *gCtlLock;
ControlClient *gCtlClient;

errno_t controlError(int status) {
    switch (status) {
    case NW_CONTROL_OK: return 0;
    case NW_CONTROL_INVALID: return EINVAL;
    case NW_CONTROL_BUSY: return EWOULDBLOCK;
    case NW_CONTROL_NOT_READY: return ENXIO;
    case NW_CONTROL_AUTH_FAILED: return EACCES;
    case NW_CONTROL_TIMED_OUT: return ETIMEDOUT;
    case NW_CONTROL_UNSUPPORTED: return EOPNOTSUPP;
    case NW_CONTROL_NO_MEMORY: return ENOBUFS;
    case NW_CONTROL_NOT_FOUND: return ENOENT;
    case NW_CONTROL_STALE: return ESTALE;
    default: return EIO;
    }
}

int controlSend(void *, uint64_t session, const void *bytes, size_t len) {
    if (!gCtlLock) return NW_CONTROL_SEND_CLOSED;
    IOLockLock(gCtlLock);
    const bool active = gCtlClient && gCtlClient->session == session;
    const uint32_t unit = active ? gCtlClient->unit : 0u;
    IOLockUnlock(gCtlLock);
    if (!active) return NW_CONTROL_SEND_CLOSED;
    const errno_t e = ctl_enqueuedata(gCtl, unit, const_cast<void *>(bytes), len, CTL_DATA_EOR);
    if (!e) return NW_CONTROL_SEND_OK;
    if (e == ENOBUFS || e == EWOULDBLOCK) return NW_CONTROL_SEND_AGAIN;
    return NW_CONTROL_SEND_CLOSED;
}

void controlWake(void *) { nt01_wifi_wake(); }

errno_t ctlConnect(kern_ctl_ref, sockaddr_ctl *a, void **info) {
    auto *c = static_cast<ControlClient *>(IOMalloc(sizeof(ControlClient)));
    if (!c) return ENOMEM;
    const int e = nw_wifi_control_attach(&c->session);
    if (e) {
        IOFree(c, sizeof(*c));
        return controlError(e);
    }
    c->unit = a->sc_unit;
    IOLockLock(gCtlLock);
    gCtlClient = c;
    IOLockUnlock(gCtlLock);
    *info = c;
    return 0;
}

errno_t ctlDisconnect(kern_ctl_ref, uint32_t, void *info) {
    if (!info) return 0;
    auto *c = static_cast<ControlClient *>(info);
    nw_wifi_control_detach(c->session);
    IOLockLock(gCtlLock);
    if (gCtlClient == c) gCtlClient = nullptr;
    IOLockUnlock(gCtlLock);
    IOFree(c, sizeof(*c));
    return 0;
}

int ctlReader(void *src, void *dst, size_t len) {
    return mbuf_copydata(static_cast<mbuf_t>(src), 0, len, dst);
}

errno_t ctlReceive(kern_ctl_ref, uint32_t, void *info, mbuf_t packet, int) {
    auto *c = static_cast<ControlClient *>(info);
    const int e = c ? nw_wifi_control_receive(c->session, mbuf_pkthdr_len(packet), ctlReader, packet) : ENXIO;
    mbuf_freem(packet);
    return controlError(e);
}

void ctlWritable(kern_ctl_ref, uint32_t, void *info, int) {
    auto *c = static_cast<ControlClient *>(info);
    if (c) nw_wifi_control_writable(c->session);
}

errno_t ctlGetOption(kern_ctl_ref, uint32_t, void *info, int option, void *bytes, size_t *length) {
    if (option != NW_CONTROL_GET_SESSION) return ENOPROTOOPT;
    if (!info || !length) return EINVAL;
    if (!bytes || *length < sizeof(uint64_t)) {
        *length = sizeof(uint64_t);
        return EMSGSIZE;
    }
    const uint64_t session = static_cast<ControlClient *>(info)->session;
    memcpy(bytes, &session, sizeof(session));
    *length = sizeof(session);
    return 0;
}

int startControl() {
    if (gCtl) return 0;
    if (!gCtlLock) gCtlLock = IOLockAlloc();
    if (!gCtlLock) return ENOMEM;
    kern_ctl_reg r{};
    snprintf(r.ctl_name, sizeof(r.ctl_name), "%s", NW_CONTROL_NAME);
    r.ctl_flags = CTL_FLAG_PRIVILEGED | CTL_FLAG_REG_EXTENDED;
    r.ctl_sendsize = 256 * 1024;
    r.ctl_recvsize = 512 * 1024;
    r.ctl_connect = ctlConnect;
    r.ctl_disconnect = ctlDisconnect;
    r.ctl_send = ctlReceive;
    r.ctl_getopt = ctlGetOption;
    r.ctl_rcvd = ctlWritable;
    const errno_t e = ctl_register(&r, &gCtl);
    if (e) return e;
    const nw_control_transport t{nullptr, controlSend, controlWake};
    const int s = nw_wifi_control_transport_set(&t);
    if (s) {
        ctl_deregister(gCtl);
        gCtl = nullptr;
        return controlError(s);
    }
    return 0;
}

void wifiWorker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "nt01-ath12k");
    publishMac();

    // Stage 4: wait up to 90 s for the Data addon mount to expose amss.bin.
    __atomic_store_n(&nt01_wifi_rt_stats[0], 4u, __ATOMIC_RELEASE);
    const uint8_t *img = nullptr;
    size_t imgBytes = 0u;
    for (unsigned attempt = 0u; attempt < 180u; ++attempt) {
        __atomic_store_n(&nt01_wifi_rt_stats[14], static_cast<uint32_t>(native_gpu_addon_stage), __ATOMIC_RELEASE);
        if (gBar.va) {
            const uint32_t bhi = gBar.va[0x28u / 4u];
            if (bhi && !(bhi & 3u) && bhi <= 0x20000u - 0x40u) {
                __atomic_store_n(&nt01_wifi_rt_stats[15], gBar.va[(bhi + 0x28u) / 4u], __ATOMIC_RELEASE);
            }
        }
        if (fwGet("amss.bin", &img, &imgBytes) == 0 && img && imgBytes) break;
        IOSleep(500);
    }
    if (!img || !imgBytes) {
        setRtFail(12u, ENOENT);
        IOLog("NT01 WiFi: amss.bin unavailable (addon_stage=%d fw_err=%u)\n",
              static_cast<int>(native_gpu_addon_stage),
              static_cast<unsigned>(nt01_wifi_rt_stats[13]));
        thread_terminate(current_thread());
        return;
    }

    // Stage 5: bind platform callbacks, kern-control transport and start Ath12k.
    __atomic_store_n(&nt01_wifi_rt_stats[0], 5u, __ATOMIC_RELEASE);
    static const lx_platform p = {
        nowMs, sleepMs, platPoll, platLog, platHalt,
        platAlloc, platFree, dmaAlloc, dmaFree, dmaMap, dmaSync,
        fwGet, nowNs, nowBootNs, busyUs, _disable_preemption, _enable_preemption
    };
    static nw_board b{};
    b.bar = const_cast<uint32_t *>(gBar.va);
    b.bar_len = NT01_PCIE0_BAR0_SIZE;
    b.device_id = NT01_WLAN_DEVICE_ID;
    b.msi_cap = gMsiCap;
    b.irq_base = 1000;
    b.cfg_read = cfgRead;
    b.cfg_write = cfgWrite;
    b.msi_target = msiTarget;
    b.map_phys = nullptr;
    b.diagnostics = 0u;
    b.pci_mrrs = 512u;

    nw_wifi_set_platform(&p);
    const int control = startControl();
    if (control) {
        setRtFail(13u, control);
        IOLog("NT01 WiFi: control transport registration failed (%d)\n", control);
        thread_terminate(current_thread());
        return;
    }
    const int e = nw_wifi_start(&p, &b);
    if (e) {
        setRtFail(13u, e);
        IOLog("NT01 WiFi: nw_wifi_start failed %d\n", e);
        refreshTelemetry(false);
        thread_terminate(current_thread());
        return;
    }

    // Stage 6: poll Ath12k until mission mode reaches stage >= 4, then attach en0.
    __atomic_store_n(&nt01_wifi_rt_stats[0], 6u, __ATOMIC_RELEASE);
    nw_wifi_irq_mode(0);
    bool netPublished = false;
    uint64_t nextSnapMs = 0u;
    for (;;) {
        const int moved = nw_wifi_step();
        if (!netPublished && nw_wifi_stats.stage >= 4) {
            netPublished = true;
            __atomic_store_n(&nt01_wifi_rt_stats[0], 7u, __ATOMIC_RELEASE);
            nw_wifi_status st{};
            nw_wifi_status_get(&st);
            nt01_wifi_net_start(st.mac);
            (void)nw_wifi_scan(nullptr, 0);
            IOLog("NT01 WiFi: Ath12k mission mode ready, Apple80211/en0 attached mac=%02x:%02x:%02x:%02x:%02x:%02x\n",
                  st.mac[0], st.mac[1], st.mac[2], st.mac[3], st.mac[4], st.mac[5]);
            refreshTelemetry(true);
        }
        const uint64_t now = nowMs();
        if (now >= nextSnapMs) {
            nextSnapMs = now + 500u;
            refreshTelemetry(netPublished);
        }
        if (moved) {
            thread_yield_to_preemption();
        } else {
            (void)waitForRadio(netPublished ? 16u : 4u);
        }
    }
}

}  // namespace

extern "C" int nt01_wifi_runtime_start(void) {
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_ACQ_REL)) return 0;
    __atomic_store_n(&nt01_wifi_rt_stats[0], 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_rt_stats[1], 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&nt01_wifi_rt_stats[2], 0u, __ATOMIC_RELEASE);
    if (!setupSmmuAndArena() || !arenaInit()) {
        gStarted = 0u;
        IOLog("NT01 WiFi: SMMU/DMA setup failed at step=%u err=%d; Bus Master remains clear\n",
              static_cast<unsigned>(nt01_wifi_rt_stats[2]),
              static_cast<int>(static_cast<int32_t>(nt01_wifi_rt_stats[1])));
        return ENXIO;
    }
    __atomic_store_n(&nt01_wifi_rt_stats[0], 2u, __ATOMIC_RELEASE);
    if (!mapMmio(gBar, NT01_PCIE0_BAR0_BASE, NT01_PCIE0_BAR0_SIZE) ||
        !mapMmio(gCfg, NT01_PCIE0_CFG_BASE, 0x1000u)) {
        unmapMmio(gCfg);
        unmapMmio(gBar);
        setRtFail(12u, ENXIO);
        gStarted = 0u;
        return ENXIO;
    }
    if (!findCaps()) {
        unmapMmio(gCfg);
        unmapMmio(gBar);
        setRtFail(12u, ENODEV);
        gStarted = 0u;
        IOLog("NT01 WiFi: missing PCIe/MSI capabilities; Bus Master remains clear\n");
        return ENODEV;
    }
    disableAspm();
    if (!enableMsi()) {
        unmapMmio(gCfg);
        unmapMmio(gBar);
        setRtFail(12u, ENODEV);
        gStarted = 0u;
        IOLog("NT01 WiFi: failed to enable MSI capability; Bus Master remains clear\n");
        return ENODEV;
    }
    uint32_t command = 0; cfgRead(4, 2, &command); cfgWrite(4, 2, command | 6u);
    __atomic_store_n(&nt01_wifi_rt_stats[0], 3u, __ATOMIC_RELEASE);
    thread_t t = THREAD_NULL;
    if (kernel_thread_start(wifiWorker, nullptr, &t) != KERN_SUCCESS) {
        setRtFail(13u, EAGAIN);
        gStarted = 0u;
        return EAGAIN;
    }
    thread_deallocate(t);
    return 0;
}
