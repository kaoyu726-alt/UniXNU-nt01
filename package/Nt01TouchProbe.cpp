// SPDX-License-Identifier: BSD-2-Clause-Patent
// Full native macOS 27.3 (26C5035r, arm64e) Novatek NT36532 Cascade Touch + Active Stylus +
// Absolute Pointer (opt-in) + Consumer Control (Power/Volume) HID driver for NT01 (SM8650).
//
// Boot argument `touch`:
//   0      disabled (Consumer Control HID still starts if buttons=1)
//   1      clock-gated read-only GENI SPI0 (0x00a90000) & TLMM GPIO 162 snapshot
//   2      SPI bring-up + optional firmware download + point-report telemetry (no HID)
//   3, 4   full native macOS 27.3 Direct Touch + stylus + buttons HID devices attached to
//          IOHIDResource with displayUUID / kUSBContainerID matching NativeLegacyDisplay::IOMFBUUID.
//          Absolute mouse emulation is opt-in via `nt01-touch-pointer=1` (off by default).
//
// Coordinates automatically follow `fb-rotate` (0=portrait, 1=90 CCW USB-C right, 3=90 CW USB-C left).
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <sys/sysctl.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSIterator.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <ptrauth.h>
#include <string.h>
#include "Nt01Hardware.h"
#include "Nt01TouchBoard.h"
#include "Nt01HidSlots.h"
#include "Nt01DiagOverlay.h"
#include "Nt01Thermal.h"

extern "C" {
#include "Nt01GeniSpi.h"
#include "Nt01Hid.h"
#include "Nt01Novatek.h"

extern const uint8_t nt01_novatek_fw[];
extern const size_t nt01_novatek_fw_size;
extern void native_buttons_set_sink(void (*sink)(void *, uint32_t), void *ctx);
extern volatile int32_t nt01_backlight_stats[12];
extern volatile int32_t native_buttons_stats[10];
extern volatile uint32_t nt01_display_sleep_state;
extern bool nt01_display_is_asleep(void);
extern void nt01_gcc_vote_lock(void);
extern void nt01_gcc_vote_unlock(void);
extern void nt01_interaction_hint(uint64_t now);
extern volatile uint32_t nt01_cpufreq_voted_mhz[NT01_EPSS_DOMAIN_COUNT];
extern volatile uint32_t nt01_gpu_cur_mhz;
extern volatile uint64_t native_legacy_copy_last;
extern volatile uint64_t nt01_flush_last_ticks;
extern volatile uint32_t nt01_gop_par_attr;
extern volatile uint32_t nt01_copy_kb_last;
extern volatile uint32_t nt01_usb_stats[6];
extern volatile uint32_t nt01_wifi_stats[16];
extern volatile int nt01_ethernet_state;
extern volatile uint32_t nt01_wifi_rt_stats[16];
extern volatile uint32_t nt01_wifi_uc_stats[12];
extern volatile uint32_t nt01_wifi_net_stats[12];
extern volatile int32_t nt01_adsp_stats[16];
extern volatile int32_t nt01_battery_stats[16];
extern int32_t nt01_thermal_cpu_max_deci_c(void);

volatile uint32_t native_touch_stage_req;
volatile uint32_t native_touch_stage_done;
volatile uint32_t native_touch_step;
volatile uint32_t native_touch_frames;
volatile uint32_t native_touch_valid;
volatile uint32_t native_touch_contacts;
volatile uint32_t native_touch_hid_reports;
volatile uint32_t native_touch_loop_count;
volatile uint32_t native_touch_read_err;
volatile uint32_t native_touch_irq_skip;
volatile uint32_t native_touch_bad_sum;
volatile int native_touch_error;
volatile int native_touch_last_x = -1;
volatile int native_touch_last_y = -1;
volatile uint32_t native_touch_seq;
volatile uint32_t native_touch_count;
volatile int native_touch_xs[NT01_TB_MAX_SLOTS];
volatile int native_touch_ys[NT01_TB_MAX_SLOTS];
volatile int native_touch_ids[NT01_TB_MAX_SLOTS];
volatile uint32_t nt01_touch_regs[4];
volatile uint32_t nt01_touch_fw_ver;
volatile uint32_t nt01_touch_spi_mode;
}

extern kmod_info_t g_kernel_kmod_info;

namespace {

constexpr uint16_t kMetaClassBaseDiv = 0xcda1u;
constexpr uint32_t kTlmmGpioStride = 0x1000u;
constexpr uint32_t kTlmmMuxShift = 2u;
constexpr uint16_t kHidVendorId = 0x19D2u;  // ZTE / nubia
constexpr size_t kTouchEventReadBytes = NT01_NVT_PEN_OFFSET + NT01_NVT_PEN_LEN;
static_assert(kTouchEventReadBytes <= NT01_NVT_POINT_REPORT_BYTES, "touch read size");

enum HidKind {
    kHidTouch = 0,
    kHidPen = 1,
    kHidPointer = 2,
    kHidConsumer = 3,
    kHidWake = 4,
};

struct Region {
    IOMemoryMap *keep;
    uintptr_t va;
};

struct HidDeviceSlot {
    IOService *dev;
    IOWorkLoop *loop;
    uint64_t *vtable;
    IOBufferMemoryDescriptor *reportBuf;
    uint8_t *reportPtr;
    unsigned reportCap;
    const char *transport;
    const char *product;
    uint32_t pid;
    bool ready;
};

unsigned reportBytesForKind(HidKind kind) {
    switch (kind) {
        case kHidTouch: return NT01_HID_TOUCH_BYTES;
        case kHidPen: return NT01_HID_PEN_BYTES;
        case kHidPointer: return NT01_HID_POINTER_BYTES;
        case kHidConsumer: return NT01_HID_CONSUMER_BYTES;
        case kHidWake: return NT01_HID_WAKE_BYTES;
    }
    return 0u;
}

bool mapRegion(uint64_t pa, uint64_t size, Region &out, bool writable = true) {
    IODeviceMemory *mem = IODeviceMemory::withRange(pa, size);
    out.keep = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache | (writable ? 0 : kIOMapReadOnly)) : nullptr;
    if (mem) mem->release();
    out.va = out.keep ? static_cast<uintptr_t>(out.keep->getVirtualAddress()) : 0u;
    return out.va != 0u;
}

void unmapRegion(Region &r) {
    if (r.keep) {
        r.keep->release();
        r.keep = nullptr;
    }
    r.va = 0u;
}

inline uint32_t mmioRd32(const Region &r, uint32_t off) {
    return *reinterpret_cast<volatile const uint32_t *>(r.va + off);
}

inline void mmioWr32(const Region &r, uint32_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(r.va + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

bool isKernelPtr(const void *p) {
    const uintptr_t v = reinterpret_cast<uintptr_t>(p);
    return v >= 0xfffff00000000000ULL && v != ~0ULL;
}

unsigned readFbRotate(void) {
    unsigned rot = 0u;
    PE_parse_boot_argn("fb-rotate", &rot, sizeof(rot));
    return (rot == 1u || rot == 3u) ? rot : 0u;
}

struct TouchBuffers {
    uint8_t scratch[NT01_NVT_READ_MAX];
    uint8_t rx[NT01_NVT_READ_MAX];
    uint64_t touchVtable[NT01_HID_VTABLE_SLOTS];
    uint64_t penVtable[NT01_HID_VTABLE_SLOTS];
    uint64_t pointerVtable[NT01_HID_VTABLE_SLOTS];
    uint64_t consumerVtable[NT01_HID_VTABLE_SLOTS];
    uint64_t wakeVtable[NT01_HID_VTABLE_SLOTS];
};

Region gSe;
Region gWrap;
Region gGccVote;
Region gGccWrapCbcr;
Region gGccSeCbcr;
Region gSpiPins;
Region gIrqPin;
TouchBuffers *gBuf;
bool gUseGpioSpi;
bool gFastSpiEvents;
bool gIrqEdgeCapture;
unsigned gFbRotate;
unsigned gFwAbsX = NT01_TOUCH_ABS_X_MAX;
unsigned gFwAbsY = NT01_TOUCH_ABS_Y_MAX;
uint8_t gFwProto = 0xF1u;
struct nt01_geni_spi gGeni;
struct nt01_nvt_bus gNvtBus;
struct nt01_nvt_chip gChip;
struct nt01_nvt_dl_diag gLastDlDiag;
uint8_t gLastRawPkt[16];
volatile uint32_t gTouchHidChildren;
volatile uint32_t gTouchIrqLatchedCount;
volatile uint32_t gTouchRecoveries;
volatile uint32_t gTouchHidErrors;
volatile int32_t gTouchLastHidRc;
int gGeniFuseDisabled = -1;
IORegistryEntry *gPublishedTouchDriver;

IOService *gHidResource;
HidDeviceSlot gTouchSlot;
HidDeviceSlot gPenSlot;
HidDeviceSlot gPointerSlot;
HidDeviceSlot gConsumerSlot;
HidDeviceSlot gWakeSlot;
bool gHidMetaAttempted;
const OSMetaClass *gHidMetaClass;
volatile uint64_t gLastWakeMs;
struct sysctl_oid gTouchDiagOid;
int gTouchDiagSysctlRegistered;

struct Nt01HidObj {
    uint8_t familyStorage[NT01_HID_INSTANCE_BYTES];
};
static_assert(sizeof(Nt01HidObj) == NT01_HID_INSTANCE_BYTES, "IOHIDDevice extent mismatch");

class Nt01HidMetaClass final : public OSMetaClass {
public:
    static void *operator new(size_t, void *p) noexcept { return p; }
    Nt01HidMetaClass(const char *name, const OSMetaClass *superClass, unsigned int size)
        : OSMetaClass(name, superClass, size) {}
    OSObject *alloc() const override { return nullptr; }
};

alignas(Nt01HidMetaClass) unsigned char gHidMetaStorage[sizeof(Nt01HidMetaClass)];

HidDeviceSlot *slotForDevice(const void *self) {
    if (!self) return nullptr;
    if (self == gTouchSlot.dev) return &gTouchSlot;
    if (self == gPenSlot.dev) return &gPenSlot;
    if (self == gPointerSlot.dev) return &gPointerSlot;
    if (self == gConsumerSlot.dev) return &gConsumerSlot;
    if (self == gWakeSlot.dev) return &gWakeSlot;
    return nullptr;
}

void tickleUserActivity(IOService *source) {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    const uint64_t nowMs = ns / 1000000ULL;
    const uint64_t stamped = nowMs ? nowMs : 1ULL;
    uint64_t prev = __atomic_load_n(&gLastWakeMs, __ATOMIC_ACQUIRE);
    if (prev && stamped >= prev && stamped - prev < 3000ULL) return;
    if (!__atomic_compare_exchange_n(&gLastWakeMs, &prev, stamped, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
        return;
    }
    if (IOPMrootDomain *root = IOService::getPMRootDomain()) {
        root->requestUserActive(source ? source : static_cast<IOService *>(root), "nt01-touch");
    }
}

// ---- GPIO & GENI SPI helpers ----

inline void gpioSpiPin(unsigned idx, bool high) {
    mmioWr32(gSpiPins, idx * kTlmmGpioStride + 4u, high ? 2u : 0u);
}

inline void gpioSpiHalfPeriod(void) {
    uint64_t start = 0, now = 0;
    __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(start));
    do {
        __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(now));
    } while ((now - start) < 5ull);
}

// Vote SM8650 QUP1 SE4 clocks (GCC + 0x52008) and verify all 5 CBCR branches unhalt BEFORE touching 0x00a90000.
bool voteQup1Clocks(void) {
    if (!gGccVote.va || !gGccWrapCbcr.va || !gGccSeCbcr.va) return false;
    nt01_gcc_vote_lock();
    const uint32_t before = mmioRd32(gGccVote, NT01_GCC_QUP1_VOTE_OFFSET & 0xfffu);
    if (before == UINT32_MAX) {
        nt01_gcc_vote_unlock();
        return false;
    }
    if ((before & NT01_GCC_QUP1_SE4_VOTE_MASK) != NT01_GCC_QUP1_SE4_VOTE_MASK) {
        mmioWr32(gGccVote, NT01_GCC_QUP1_VOTE_OFFSET & 0xfffu, before | NT01_GCC_QUP1_SE4_VOTE_MASK);
    }
    const uint32_t held = mmioRd32(gGccVote, NT01_GCC_QUP1_VOTE_OFFSET & 0xfffu);
    nt01_gcc_vote_unlock();
    static constexpr uint32_t kWrapOffsets[4] = {
        NT01_GCC_QUP1_CBCR_CORE2X & 0xfffu,
        NT01_GCC_QUP1_CBCR_CORE & 0xfffu,
        NT01_GCC_QUP1_CBCR_MAHB & 0xfffu,
        NT01_GCC_QUP1_CBCR_SAHB & 0xfffu,
    };
    bool running = false;
    for (unsigned retry = 0u; retry < 25u; ++retry) {
        running = (held & NT01_GCC_QUP1_SE4_VOTE_MASK) == NT01_GCC_QUP1_SE4_VOTE_MASK;
        for (unsigned i = 0u; i < 4u && running; ++i) {
            const uint32_t cb = mmioRd32(gGccWrapCbcr, kWrapOffsets[i]);
            const bool hwcg = (i >= 2u) && ((cb & 2u) != 0u);
            running = (cb != UINT32_MAX) && (((cb & (1u << 31)) == 0u) || hwcg);
        }
        if (running) {
            const uint32_t seCb = mmioRd32(gGccSeCbcr, NT01_GCC_QUP1_CBCR_SE4 & 0xfffu);
            running = (seCb != UINT32_MAX) && ((seCb & (1u << 31)) == 0u);
        }
        if (running) break;
        IOSleep(1);
    }
    IOLog("NT01 Touch: GCC QUP1 vote 0x%x -> 0x%x running=%u\n", before, held, running ? 1u : 0u);
    return running;
}

void setupPinsGeni(void) {
    if (!gSpiPins.va) return;
    const uint32_t cfg = (NT01_TOUCH_SPI_FUNC << kTlmmMuxShift) | (2u << 6);
    for (unsigned i = 0; i < 4u; ++i) {
        mmioWr32(gSpiPins, i * kTlmmGpioStride, cfg);
    }
    gUseGpioSpi = false;
}

void setupPinsGpio(void) {
    if (!gSpiPins.va) return;
    // MISO(48)=input 6mA, MOSI(49)/CLK(50)/CS(51)=output 6mA, CS idle high.
    mmioWr32(gSpiPins, 0u * kTlmmGpioStride, (2u << 6));
    gpioSpiPin(3u, true);
    gpioSpiPin(2u, false);
    gpioSpiPin(1u, false);
    const uint32_t outCfg = (2u << 6) | (1u << 9);
    mmioWr32(gSpiPins, 3u * kTlmmGpioStride, outCfg);
    mmioWr32(gSpiPins, 2u * kTlmmGpioStride, outCfg);
    mmioWr32(gSpiPins, 1u * kTlmmGpioStride, outCfg);
    gUseGpioSpi = true;
    IOLog("NT01 Touch: switched pins 48..51 -> GPIO SPI mode 0\n");
}

void setupIrqPin(void) {
    if (!gIrqPin.va) return;
    const uint32_t ctl = mmioRd32(gIrqPin, 0u);
    if (ctl == UINT32_MAX) return;
    // Input, no-bias, 8 mA (pull-down can pin active-low IRQ low; pull-up fights open-drain pulse).
    const uint32_t inCfg = (ctl & ~(3u | (0xfu << 2) | (7u << 6) | (1u << 9))) | (3u << 6);
    mmioWr32(gIrqPin, 0u, inCfg);

    // Enable TLMM falling-edge RAW_STATUS latch (bit 4=1, bits 3:2=2, bit 1=1) with GIC forwarding OFF (bit 0=0)
    // so short active-low pulses are never missed between polls and cannot cause an IRQ storm.
    const uint32_t intr = mmioRd32(gIrqPin, 8u);
    const uint32_t latch = (intr & ~0x0eu) | 0x1au;
    mmioWr32(gIrqPin, 8u, latch);
    gIrqEdgeCapture = ((mmioRd32(gIrqPin, 8u) & 0x1fu) == 0x1au);
    if (gIrqEdgeCapture) {
        mmioWr32(gIrqPin, 12u, 0u);
    } else {
        mmioWr32(gIrqPin, 8u, intr);
    }
    IOLog("NT01 Touch: irq gpio%u cfg 0x%x->0x%x edge_latch=%u\n",
          NT01_TB_GPIO_IRQ, ctl, inCfg, gIrqEdgeCapture ? 1u : 0u);
}

int gpioSpiXfer(const uint8_t *tx, uint8_t *rx, size_t len) {
    if (!gSpiPins.va || !tx || len == 0u) return -1;
    // Non-bulk identity/command/info transfers use 1 us half-period (~500 kHz) for reliability.
    const bool bulk = gFastSpiEvents || (!rx && len > 255u);
    gpioSpiPin(3u, false);
    IODelay(1);
    for (size_t n = 0; n < len; ++n) {
        uint8_t inByte = 0u;
        const uint8_t outByte = tx[n];
        for (unsigned bit = 0; bit < 8u; ++bit) {
            gpioSpiPin(1u, (outByte & (0x80u >> bit)) != 0u);
            if (bulk) gpioSpiHalfPeriod();
            else IODelay(1);
            gpioSpiPin(2u, true);
            if (bulk) gpioSpiHalfPeriod();
            else IODelay(1);
            if (rx) inByte = static_cast<uint8_t>((static_cast<unsigned>(inByte) << 1u) | (mmioRd32(gSpiPins, 4u) & 1u));
            gpioSpiPin(2u, false);
        }
        if (rx) rx[n] = inByte;
    }
    IODelay(1);
    gpioSpiPin(3u, true);
    IODelay(1);
    return 0;
}

uint32_t geniRead(void *, uint32_t off) { return mmioRd32(gSe, off); }
void geniWrite(void *, uint32_t off, uint32_t val) { mmioWr32(gSe, off, val); }
uint32_t geniReadWrap(void *, uint32_t off) { return mmioRd32(gWrap, off); }
void geniDelayUs(void *, unsigned us) { IODelay(us); }

int nvtBusXfer(void *, const uint8_t *tx, uint8_t *rx, size_t len) {
    if (gUseGpioSpi) return gpioSpiXfer(tx, rx, len);
    return nt01_geni_transfer(&gGeni, tx, rx, len, 0) == NT01_GENI_OK ? 0 : -1;
}

void nvtBusDelayMs(void *, unsigned ms) {
    IOSleep(ms);
}

// ---- Display container UUID (prefers live NativeLegacyDisplay IOMFBUUID) ----

void computeDisplayContainerUuid(char out[37]) {
    if (OSDictionary *matching = IOService::serviceMatching("NativeLegacyDisplay")) {
        if (IOService *display = IOService::waitForMatchingService(matching, 100000000ULL)) {
            if (OSObject *prop = display->copyProperty("IOMFBUUID")) {
                if (OSString *str = OSDynamicCast(OSString, prop)) {
                    if (str->getLength() == 36) {
                        memcpy(out, str->getCStringNoCopy(), 37);
                        prop->release();
                        display->release();
                        matching->release();
                        return;
                    }
                }
                prop->release();
            }
            display->release();
        }
        matching->release();
    }
    uint64_t seed = 0;
    if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
        OSData *id = OSDynamicCast(OSData, chosen->getProperty("unique-chip-id"));
        if (id && id->getLength() >= sizeof(seed)) memcpy(&seed, id->getBytesNoCopy(), sizeof(seed));
        chosen->release();
    }
    static const char label[] = "builtin-display-container";
    uint64_t h = 0xcbf29ce484222325ull;
    uint8_t u[16];
    for (unsigned i = 0; i < 8u; ++i) h = (h ^ ((seed >> (8u * i)) & 0xffu)) * 0x100000001b3ull;
    for (unsigned half = 0; half < 2u; ++half) {
        for (const char *c = label; *c; ++c) h = (h ^ static_cast<uint8_t>(*c)) * 0x100000001b3ull;
        h = (h ^ half) * 0x100000001b3ull;
        for (unsigned i = 0; i < 8u; ++i) u[half * 8u + i] = static_cast<uint8_t>(h >> (8u * i));
    }
    u[6] = static_cast<uint8_t>((u[6] & 0x0fu) | 0x50u);
    u[8] = static_cast<uint8_t>((u[8] & 0x3fu) | 0x80u);
    snprintf(out, 37,
             "%02X%02X%02X%02X-%02X%02X-%02X%02X-%02X%02X-%02X%02X%02X%02X%02X%02X",
             u[0], u[1], u[2], u[3], u[4], u[5], u[6], u[7],
             u[8], u[9], u[10], u[11], u[12], u[13], u[14], u[15]);
}

// ---- Runtime IOHIDDevice PAC vtable adoption ----

const OSMetaClass *findMetaClass(const char *name) {
    const OSSymbol *sym = OSSymbol::withCString(name);
    if (!sym) return nullptr;
    const OSMetaClass *meta = OSMetaClass::getMetaClassWithName(sym);
    sym->release();
    return meta;
}

bool ensureHidFamily(void) {
    if (findMetaClass("IOHIDDevice")) return true;
    const OSReturn rc = OSKextLoadKextWithIdentifier("com.apple.iokit.IOHIDFamily");
    if (rc != kOSReturnSuccess) {
        IOLog("NT01 Touch: IOHIDFamily load failed 0x%x\n", rc);
        return false;
    }
    return findMetaClass("IOHIDDevice") != nullptr;
}

IOService *acquireHidProvider(void) {
    if (gHidResource) return gHidResource;
    if (OSDictionary *match = IOService::serviceMatching("IOHIDResource")) {
        gHidResource = IOService::waitForMatchingService(match, 5000000000ULL);
        match->release();
    }
    if (!gHidResource) {
        for (unsigned w = 0u; w < 200u && !gHidResource; ++w) {
            gHidResource = IOService::getResourceService();
            if (!gHidResource) IOSleep(10);
        }
    }
    return gHidResource;
}

uintptr_t kernelSlide(void) {
    const uintptr_t metaAddr = reinterpret_cast<uintptr_t>(findMetaClass("IOHIDDevice"));
    return metaAddr ? (metaAddr - NT01_HID_METACLASS_VA) : 0u;
}

const OSMetaClass *hidGetMetaClass(const void *) { return gHidMetaClass; }

IOWorkLoop *hidGetWorkLoop(const void *self) {
    const HidDeviceSlot *slot = slotForDevice(self);
    return slot ? slot->loop : nullptr;
}

OSString *hidNewTransportString(const void *self) {
    const HidDeviceSlot *slot = slotForDevice(self);
    return OSString::withCString((slot && slot->transport) ? slot->transport : "SPI");
}

OSString *hidNewProductString(const void *self) {
    const HidDeviceSlot *slot = slotForDevice(self);
    return OSString::withCString((slot && slot->product) ? slot->product : "NT01 HID");
}

OSNumber *hidNewVendorId(const void *) {
    return OSNumber::withNumber(kHidVendorId, 32);
}

OSNumber *hidNewProductId(const void *self) {
    const HidDeviceSlot *slot = slotForDevice(self);
    return OSNumber::withNumber(slot ? slot->pid : 0x0001u, 32);
}

IOReturn hidNewReportDescriptor(const void *self, IOMemoryDescriptor **out) {
    if (!out) return kIOReturnBadArgument;
    const uint8_t *desc = nullptr;
    unsigned len = 0u;
    const bool landscape = (gFbRotate == 1u || gFbRotate == 3u);
    if (self == gTouchSlot.dev) {
        if (landscape) {
            desc = nt01_hid_touch_landscape_descriptor;
            len = nt01_hid_touch_landscape_descriptor_bytes;
        } else {
            desc = nt01_hid_touch_descriptor;
            len = nt01_hid_touch_descriptor_bytes;
        }
    } else if (self == gPenSlot.dev) {
        if (landscape) {
            desc = nt01_hid_pen_landscape_descriptor;
            len = nt01_hid_pen_landscape_descriptor_bytes;
        } else {
            desc = nt01_hid_pen_descriptor;
            len = nt01_hid_pen_descriptor_bytes;
        }
    } else if (self == gPointerSlot.dev) {
        desc = nt01_hid_pointer_descriptor;
        len = nt01_hid_pointer_descriptor_bytes;
    } else if (self == gConsumerSlot.dev) {
        desc = nt01_hid_consumer_descriptor;
        len = nt01_hid_consumer_descriptor_bytes;
    } else if (self == gWakeSlot.dev) {
        desc = nt01_hid_wake_descriptor;
        len = nt01_hid_wake_descriptor_bytes;
    } else {
        return kIOReturnNotAttached;
    }
    *out = IOBufferMemoryDescriptor::withBytes(desc, len, kIODirectionNone);
    return *out ? kIOReturnSuccess : kIOReturnNoMemory;
}

void installOverride(uint64_t *table, unsigned slot, void *fn) {
    void *raw = ptrauth_strip(fn, ptrauth_key_function_pointer);
    table[slot] = reinterpret_cast<uint64_t>(ptrauth_sign_unauthenticated(
        raw, ptrauth_key_function_pointer,
        ptrauth_blend_discriminator(&table[slot], nt01_hid_slot_diversity[slot])));
}

bool adoptVtable(IOService *device, uint64_t *table, HidDeviceSlot &slot) {
    void *live = ptrauth_auth_data(
        *reinterpret_cast<void **>(device), ptrauth_key_cxx_vtable_pointer,
        ptrauth_blend_discriminator(device, kMetaClassBaseDiv));
    if (!live || !isKernelPtr(live)) {
        IOLog("NT01 HID: adoptVtable invalid live vtable\n");
        return false;
    }
    for (unsigned i = 0u; i < NT01_HID_VTABLE_SLOTS; ++i) {
        void *entry = static_cast<void *const *>(live)[i];
        if (!entry || !isKernelPtr(ptrauth_strip(entry, ptrauth_key_function_pointer))) {
            IOLog("NT01 HID: adoptVtable invalid slot %u\n", i);
            return false;
        }
        const uint16_t div = nt01_hid_slot_diversity[i];
        table[i] = reinterpret_cast<uint64_t>(ptrauth_auth_and_resign(
            entry, ptrauth_key_function_pointer,
            ptrauth_blend_discriminator(&static_cast<void *const *>(live)[i], div),
            ptrauth_key_function_pointer,
            ptrauth_blend_discriminator(&table[i], div)));
    }
    installOverride(table, NT01_HID_SLOT_GET_META_CLASS, reinterpret_cast<void *>(&hidGetMetaClass));
    installOverride(table, NT01_HID_SLOT_GET_WORK_LOOP, reinterpret_cast<void *>(&hidGetWorkLoop));
    installOverride(table, NT01_HID_SLOT_NEW_TRANSPORT, reinterpret_cast<void *>(&hidNewTransportString));
    installOverride(table, NT01_HID_SLOT_NEW_PRODUCT, reinterpret_cast<void *>(&hidNewProductString));
    installOverride(table, NT01_HID_SLOT_NEW_VENDOR_ID, reinterpret_cast<void *>(&hidNewVendorId));
    installOverride(table, NT01_HID_SLOT_NEW_PRODUCT_ID, reinterpret_cast<void *>(&hidNewProductId));
    installOverride(table, NT01_HID_SLOT_NEW_REPORT_DESC, reinterpret_cast<void *>(&hidNewReportDescriptor));
    *reinterpret_cast<void **>(device) = ptrauth_sign_unauthenticated(
        table, ptrauth_key_cxx_vtable_pointer,
        ptrauth_blend_discriminator(device, kMetaClassBaseDiv));
    slot.vtable = table;
    slot.ready = true;
    return true;
}

typedef IOReturn (*HidHandleReportFn)(IOService *, IOMemoryDescriptor *, uint32_t, uint32_t);

struct SubmitReportCtx {
    HidDeviceSlot *slot;
    const uint8_t *bytes;
    unsigned len;
    IOBufferMemoryDescriptor *tempBuf;
};

IOReturn submitReportAction(OSObject *, void *arg0, void *, void *, void *) {
    SubmitReportCtx *ctx = static_cast<SubmitReportCtx *>(arg0);
    if (!ctx || !ctx->slot || !ctx->slot->dev || !ctx->slot->vtable) return kIOReturnBadArgument;
    IOBufferMemoryDescriptor *buf = ctx->tempBuf;
    if (!buf) {
        if (!ctx->slot->reportBuf || !ctx->slot->reportPtr || !ctx->bytes || ctx->len != ctx->slot->reportCap) {
            return kIOReturnBadArgument;
        }
        memcpy(ctx->slot->reportPtr, ctx->bytes, ctx->len);
        buf = ctx->slot->reportBuf;
    }
    const unsigned vslot = NT01_HID_SLOT_HANDLE_REPORT;
    void *fn = ptrauth_auth_and_resign(
        reinterpret_cast<void *>(ctx->slot->vtable[vslot]), ptrauth_key_function_pointer,
        ptrauth_blend_discriminator(&ctx->slot->vtable[vslot], nt01_hid_slot_diversity[vslot]),
        ptrauth_key_function_pointer, 0);
    if (!fn) return kIOReturnNotPermitted;
    return reinterpret_cast<HidHandleReportFn>(fn)(ctx->slot->dev, buf, 0u, 0u);
}

IOReturn submitReport(HidDeviceSlot &slot, const uint8_t *bytes, unsigned len) {
    if (!slot.dev || !slot.loop || !slot.vtable || !slot.ready || !bytes || len == 0u) return kIOReturnBadArgument;
    if (slot.reportBuf && slot.reportPtr && len == slot.reportCap) {
        SubmitReportCtx ctx = {&slot, bytes, len, nullptr};
        return slot.loop->runAction(&submitReportAction, slot.dev, &ctx);
    }
    IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::withBytes(bytes, len, kIODirectionNone);
    if (!buf) return kIOReturnNoMemory;
    SubmitReportCtx ctx = {&slot, bytes, len, buf};
    const IOReturn rc = slot.loop->runAction(&submitReportAction, slot.dev, &ctx);
    buf->release();
    return rc;
}

const OSMetaClass *ensureHidMetaClass(void) {
    if (gHidMetaClass) return gHidMetaClass;
    if (gHidMetaAttempted) return nullptr;
    gHidMetaAttempted = true;
    const OSMetaClass *super = findMetaClass("IOHIDDevice");
    if (!super || super->getClassSize() != NT01_HID_INSTANCE_BYTES) return nullptr;
    if ((kernelSlide() & 0x3fffull) != 0u) {
        IOLog("NT01 Touch: unaligned kernel slide for IOHIDDevice\n");
        return nullptr;
    }
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) return nullptr;
    auto *meta = new (gHidMetaStorage) Nt01HidMetaClass(
        "Nt01HidDevice", super, static_cast<unsigned int>(sizeof(Nt01HidObj)));
    if (OSMetaClass::postModLoad(handle) != kOSReturnSuccess) return nullptr;
    gHidMetaClass = meta;
    return meta;
}

bool createAndStartHidDevice(HidDeviceSlot &slot, const char *product, const char *transport,
                             unsigned page, unsigned usage, unsigned pid,
                             uint64_t *table, HidKind kind) {
    const OSMetaClass *meta = ensureHidMetaClass();
    if (!meta || !gHidResource) return false;
    IOWorkLoop *loop = IOWorkLoop::workLoop();
    if (!loop) return false;
    auto *obj = static_cast<Nt01HidObj *>(OSObject::operator new(sizeof(Nt01HidObj)));
    if (!obj) {
        loop->release();
        return false;
    }
    memset(obj, 0, sizeof(Nt01HidObj));
    const uintptr_t c2Addr = NT01_HID_C2_VA + kernelSlide();
    using C2Fn = void (*)(void *, const OSMetaClass *);
    auto c2 = reinterpret_cast<C2Fn>(ptrauth_sign_unauthenticated(
        reinterpret_cast<void *>(c2Addr), ptrauth_key_function_pointer, 0));
    c2(obj, meta);
    const_cast<OSMetaClass *>(meta)->instanceConstructed();
    auto *dev = reinterpret_cast<IOService *>(obj);

    slot.dev = dev;
    slot.loop = loop;
    slot.vtable = nullptr;
    slot.reportBuf = nullptr;
    slot.reportPtr = nullptr;
    slot.reportCap = 0u;
    slot.transport = transport;
    slot.product = product;
    slot.pid = pid;
    slot.ready = false;

    if (!adoptVtable(dev, table, slot) || !dev->init()) {
        slot.dev = nullptr;
        slot.loop = nullptr;
        slot.vtable = nullptr;
        slot.ready = false;
        loop->release();
        dev->release();
        return false;
    }
    dev->setProperty("Product", product);
    dev->setProperty("VendorID", kHidVendorId, 32);
    dev->setProperty("ProductID", pid, 32);
    dev->setProperty("VersionNumber", 0x0100u, 32);
    dev->setProperty("Transport", transport);
    dev->setProperty("PrimaryUsagePage", page, 32);
    dev->setProperty("PrimaryUsage", usage, 32);
    dev->setProperty("Built-In", kOSBooleanTrue);
    dev->setProperty("HIDDefaultBehavior", kOSBooleanTrue);
    if (kind == kHidTouch || kind == kHidPen) {
        char uuid[37];
        computeDisplayContainerUuid(uuid);
        dev->setProperty("kUSBContainerID", uuid);
        dev->setProperty("displayUUID", uuid);
        dev->setProperty("DisplayIntegrated", kOSBooleanTrue);
        if (kind == kHidTouch) {
            dev->setProperty("DigitizerCollectionDispatch", kOSBooleanTrue);
        } else {
            dev->setProperty("DigitizerCollectionDispatch", kOSBooleanFalse);
            dev->setProperty("DigitizerTipThreshold", static_cast<unsigned long long>(0u), 32);
        }
    } else if (kind == kHidConsumer || kind == kHidWake) {
        dev->setProperty("IOProbeScore", static_cast<unsigned long long>(50000u), 32);
    }
    if (!dev->attach(gHidResource)) {
        slot.dev = nullptr;
        slot.loop = nullptr;
        slot.vtable = nullptr;
        slot.ready = false;
        loop->release();
        dev->release();
        return false;
    }
    if (!dev->start(gHidResource)) {
        IOLog("NT01 HID: %s start failed\n", product);
        dev->detach(gHidResource);
        slot.dev = nullptr;
        slot.loop = nullptr;
        slot.vtable = nullptr;
        slot.ready = false;
        loop->release();
        dev->release();
        return false;
    }
    const unsigned cap = reportBytesForKind(kind);
    if (cap > 0u) {
        if (IOBufferMemoryDescriptor *rb = IOBufferMemoryDescriptor::withCapacity(cap, kIODirectionNone)) {
            rb->setLength(cap);
            slot.reportBuf = rb;
            slot.reportPtr = static_cast<uint8_t *>(rb->getBytesNoCopy());
            slot.reportCap = cap;
        }
    }
    dev->registerService();
    IOLog("NT01 HID: %s registered on %s\n", product, gHidResource->getName());
    return true;
}

void buttonsHidSink(void *, uint32_t mask) {
    if (!gConsumerSlot.ready || !gBuf) return;
    uint8_t pkt[NT01_HID_CONSUMER_BYTES] = {};
    if (nt01_hid_consumer_report(mask, pkt, sizeof(pkt)) != sizeof(pkt)) return;
    (void)submitReport(gConsumerSlot, pkt, sizeof(pkt));
}

void startConsumerHidIfNeeded(void) {
    unsigned btns = 0u;
    if (!PE_parse_boot_argn("buttons", &btns, sizeof(btns)) || btns != 1u) return;
    if (!gBuf) {
        gBuf = static_cast<TouchBuffers *>(IOMallocZero(sizeof(TouchBuffers)));
        if (!gBuf) return;
    }
    if (!ensureHidFamily() || !acquireHidProvider()) return;
    if (!gConsumerSlot.dev &&
        nt01_hid_report_bits(nt01_hid_consumer_descriptor, nt01_hid_consumer_descriptor_bytes,
                             NT01_HID_CONSUMER_REPORT_ID) == NT01_HID_CONSUMER_PAYLOAD_BYTES * 8u) {
        if (createAndStartHidDevice(gConsumerSlot, "NT01 Buttons", "SPMI",
                                    0x0Cu, 0x01u, 0x0004u, gBuf->consumerVtable, kHidConsumer)) {
            native_buttons_set_sink(&buttonsHidSink, nullptr);
            IOLog("NT01 HID: buttons Consumer Control sink attached\n");
        }
    }
    if (!gWakeSlot.dev &&
        nt01_hid_report_bits(nt01_hid_wake_descriptor, nt01_hid_wake_descriptor_bytes,
                             NT01_HID_WAKE_REPORT_ID) == NT01_HID_WAKE_PAYLOAD_BYTES * 8u) {
        (void)createAndStartHidDevice(gWakeSlot, "NT01 System Wake", "SPMI",
                                      0x01u, 0x80u, 0x0005u, gBuf->wakeVtable, kHidWake);
    }
}

void buttonsOnlyHidWorker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "nt01-btn-hid");
    IOSleep(2500);
    startConsumerHidIfNeeded();
    thread_terminate(current_thread());
}

// ---- Contact tracking & scaling ----

uint16_t normCoord(unsigned v, unsigned maxPx) {
    if (maxPx <= 1u) return 0u;
    if (v >= maxPx) v = maxPx - 1u;
    return static_cast<uint16_t>((static_cast<uint64_t>(v) * NT01_HID_TOUCH_NORM_MAX) / (maxPx - 1u));
}

void scaleToBoardAbs(unsigned rawX, unsigned rawY, unsigned *outX, unsigned *outY) {
    const unsigned sx = (gFwAbsX && gFwAbsX != NT01_TOUCH_ABS_X_MAX)
                            ? static_cast<unsigned>((static_cast<uint64_t>(rawX) * NT01_TOUCH_ABS_X_MAX) / gFwAbsX)
                            : rawX;
    const unsigned sy = (gFwAbsY && gFwAbsY != NT01_TOUCH_ABS_Y_MAX)
                            ? static_cast<unsigned>((static_cast<uint64_t>(rawY) * NT01_TOUCH_ABS_Y_MAX) / gFwAbsY)
                            : rawY;
    if (outX) *outX = sx >= NT01_TOUCH_ABS_X_MAX ? NT01_TOUCH_ABS_X_MAX - 1u : sx;
    if (outY) *outY = sy >= NT01_TOUCH_ABS_Y_MAX ? NT01_TOUCH_ABS_Y_MAX - 1u : sy;
}

uint8_t contactWidthFromArea(uint8_t area) {
    unsigned d = area ? static_cast<unsigned>(area) * 10u : 80u;
    if (d < 40u) d = 40u;
    if (d > 250u) d = 250u;
    return static_cast<uint8_t>(d);
}

void publishTouchFrame(const struct nt01_nvt_point *pts, int count,
                       struct nt01_hid_contact prev[NT01_HID_TOUCH_MAX_CONTACTS],
                       unsigned &prevCount, uint8_t lastReport[NT01_HID_TOUCH_BYTES],
                       bool &sentAny) {
    const uint32_t seq = native_touch_seq;
    native_touch_seq = seq | 1u;
    __asm__ volatile("dmb ish" ::: "memory");
    const unsigned n = (count < 0) ? 0u : (count > static_cast<int>(NT01_TB_MAX_SLOTS) ? NT01_TB_MAX_SLOTS : static_cast<unsigned>(count));
    native_touch_count = n;
    for (unsigned i = 0; i < n; ++i) {
        unsigned sx = 0u, sy = 0u, lx = 0u, ly = 0u, lw = NT01_TOUCH_ABS_X_MAX, lh = NT01_TOUCH_ABS_Y_MAX;
        scaleToBoardAbs(pts[i].x, pts[i].y, &sx, &sy);
        nt01_rotate_point(gFbRotate, sx, sy, NT01_TOUCH_ABS_X_MAX, NT01_TOUCH_ABS_Y_MAX, &lx, &ly, &lw, &lh);
        native_touch_ids[i] = pts[i].id;
        native_touch_xs[i] = static_cast<int>(lx);
        native_touch_ys[i] = static_cast<int>(ly);
    }
    if (n > 0u) {
        native_touch_last_x = native_touch_xs[0];
        native_touch_last_y = native_touch_ys[0];
    }
    __asm__ volatile("dmb ish" ::: "memory");
    native_touch_seq = (seq | 1u) + 1u;

    if (!gTouchSlot.ready) return;

    struct nt01_hid_contact out[NT01_HID_TOUCH_MAX_CONTACTS];
    unsigned outCount = 0u;
    struct nt01_hid_contact cur[NT01_HID_TOUCH_MAX_CONTACTS];
    unsigned curCount = 0u;

    // 1. Emit explicit tip-up (Confidence=1, TipSwitch=0, InRange=0) for vanished IDs.
    for (unsigned j = 0; j < prevCount && outCount < NT01_HID_TOUCH_MAX_CONTACTS; ++j) {
        bool kept = false;
        for (unsigned i = 0; i < n && !kept; ++i) kept = (pts[i].id == prev[j].id);
        if (!kept) {
            out[outCount] = prev[j];
            out[outCount].active = 0u;
            outCount++;
        }
    }
    // 2. Emit active contacts (TipSwitch=1, Confidence=1, InRange=1).
    for (unsigned i = 0; i < n && curCount < NT01_HID_TOUCH_MAX_CONTACTS; ++i) {
        unsigned sx = 0u, sy = 0u, lx = 0u, ly = 0u, lw = NT01_TOUCH_ABS_X_MAX, lh = NT01_TOUCH_ABS_Y_MAX;
        scaleToBoardAbs(pts[i].x, pts[i].y, &sx, &sy);
        nt01_rotate_point(gFbRotate, sx, sy, NT01_TOUCH_ABS_X_MAX, NT01_TOUCH_ABS_Y_MAX, &lx, &ly, &lw, &lh);
        cur[curCount].id = pts[i].id;
        cur[curCount].active = 1u;
        cur[curCount].width = contactWidthFromArea(pts[i].area);
        cur[curCount].x = static_cast<uint16_t>(lx);
        cur[curCount].y = static_cast<uint16_t>(ly);
        if (outCount < NT01_HID_TOUCH_MAX_CONTACTS) out[outCount++] = cur[curCount];
        curCount++;
    }

    if (outCount == 0u) {
        prevCount = curCount;
        if (curCount) memcpy(prev, cur, curCount * sizeof(cur[0]));
        return;
    }

    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    const uint16_t scanTime = static_cast<uint16_t>((ns / 100000ULL) & 0xffffu);

    uint8_t report[NT01_HID_TOUCH_BYTES];
    if (nt01_hid_touch_report(out, outCount, scanTime, report, sizeof(report)) != sizeof(report)) return;
    // Compare contact payload only (bytes 1..81) so unchanged empty states don't spam WindowServer.
    if (sentAny && memcmp(report + 1u, lastReport + 1u, NT01_HID_TOUCH_MAX_CONTACTS * 8u + 1u) == 0) {
        prevCount = curCount;
        memcpy(prev, cur, curCount * sizeof(cur[0]));
        return;
    }
    const IOReturn rc = submitReport(gTouchSlot, report, sizeof(report));
    if (rc == kIOReturnSuccess) {
        memcpy(lastReport, report, sizeof(report));
        sentAny = true;
        prevCount = curCount;
        memcpy(prev, cur, curCount * sizeof(cur[0]));
        native_touch_hid_reports = native_touch_hid_reports + 1u;
    } else {
        gTouchHidErrors = gTouchHidErrors + 1u;
        gTouchLastHidRc = rc;
    }
}

uint32_t scanTouchChildren(IORegistryEntry *parent, unsigned depth, IORegistryEntry **outDriver) {
    if (!parent || !depth) return 0u;
    OSIterator *it = parent->getChildIterator(gIOServicePlane);
    if (!it) return 0u;
    uint32_t mask = 0u;
    while (OSObject *obj = it->getNextObject()) {
        if (obj->metaCast("IOHIDInterface")) mask |= 1u;
        if (obj->metaCast("IOHIDEventDriver")) {
            mask |= 2u;
            if (outDriver && !*outDriver) *outDriver = OSDynamicCast(IORegistryEntry, obj);
        }
        if (obj->metaCast("IOHIDEventService")) mask |= 4u;
        if (IORegistryEntry *child = OSDynamicCast(IORegistryEntry, obj)) {
            mask |= scanTouchChildren(child, depth - 1u, outDriver);
        }
    }
    it->release();
    return mask;
}

void inspectAndPublishTouchDriver(IOService *device) {
    if (!device) return;
    IORegistryEntry *driver = nullptr;
    const uint32_t mask = scanTouchChildren(device, 4u, &driver);
    __atomic_store_n(&gTouchHidChildren, mask, __ATOMIC_RELEASE);
    if (driver && driver != gPublishedTouchDriver) {
        gPublishedTouchDriver = driver;
        driver->setProperty("Built-In", kOSBooleanTrue);
        driver->setProperty("DisplayIntegrated", kOSBooleanTrue);
        driver->setProperty("PrimaryUsagePage", static_cast<unsigned long long>(0x0du), 32);
        driver->setProperty("PrimaryUsage", static_cast<unsigned long long>(4u), 32);
        if (IORegistryEntry *iface = driver->getParentEntry(gIOServicePlane)) {
            iface->setProperty("Built-In", kOSBooleanTrue);
            iface->setProperty("DisplayIntegrated", kOSBooleanTrue);
            iface->setProperty("PrimaryUsagePage", static_cast<unsigned long long>(0x0du), 32);
            iface->setProperty("PrimaryUsage", static_cast<unsigned long long>(4u), 32);
        }
        IOLog("NT01 HID: published Digitizer/Touch Screen props on event driver (cl=0x%x)\n", mask);
    }
}

void formatTouchDiag(char *buf, size_t cap, const char *tag) {
    if (!buf || cap == 0u) return;
    const uint32_t irq = gIrqPin.va ? (mmioRd32(gIrqPin, 4u) & 1u) : 0xffffffffu;
    const uint32_t cl = __atomic_load_n(&gTouchHidChildren, __ATOMIC_ACQUIRE);
    snprintf(buf, cap,
             "NT01 TOUCH DIAG %s: step=%u req=%u done=%u err=%d id=%02x%02x%02x%02x%02x%02x buf=0x%x dl=%d/s%u/c%02x cl=%x frames=%u valid=%u contacts=%u hid=%u badsum=%u loop=%u readerr=%u irqskip=%u irq=0x%x edge=%u cnt=%u seq=%u last=%d,%d dev=%d%d%d vt=%d%d%d fw=0x%x proto=0x%x abs=%ux%u spi=%u regs=%x,%x",
             tag,
             static_cast<unsigned>(native_touch_step), static_cast<unsigned>(native_touch_stage_req),
             static_cast<unsigned>(native_touch_stage_done), static_cast<int>(native_touch_error),
             gChip.id[0], gChip.id[1], gChip.id[2], gChip.id[3], gChip.id[4], gChip.id[5],
             static_cast<unsigned>(gChip.event_buf),
             gLastDlDiag.rc, gLastDlDiag.stage, gLastDlDiag.crc_flags, cl,
             static_cast<unsigned>(native_touch_frames), static_cast<unsigned>(native_touch_valid),
             static_cast<unsigned>(native_touch_contacts), static_cast<unsigned>(native_touch_hid_reports),
             static_cast<unsigned>(native_touch_bad_sum),
             static_cast<unsigned>(native_touch_loop_count), static_cast<unsigned>(native_touch_read_err),
             static_cast<unsigned>(native_touch_irq_skip), irq, gIrqEdgeCapture ? 1u : 0u,
             static_cast<unsigned>(native_touch_count), static_cast<unsigned>(native_touch_seq),
             static_cast<int>(native_touch_last_x), static_cast<int>(native_touch_last_y),
             gTouchSlot.dev ? 1 : 0, gPenSlot.dev ? 1 : 0, gPointerSlot.dev ? 1 : 0,
             gTouchSlot.ready ? 1 : 0, gPenSlot.ready ? 1 : 0, gPointerSlot.ready ? 1 : 0,
             static_cast<unsigned>(nt01_touch_fw_ver), static_cast<unsigned>(gFwProto),
             gFwAbsX, gFwAbsY, static_cast<unsigned>(nt01_touch_spi_mode),
             static_cast<unsigned>(nt01_touch_regs[0]), static_cast<unsigned>(nt01_touch_regs[1]));
}

void nt01TouchDiagLog(const char *tag) {
    char buf[384];
    formatTouchDiag(buf, sizeof(buf), tag);
    IOLog("%s\n", buf);
}

int touchDiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    char buf[384];
    formatTouchDiag(buf, sizeof(buf), "sysctl");
    return SYSCTL_OUT(req, buf, strlen(buf) + 1u);
}

void registerTouchDiagSysctl(void) {
    if (gTouchDiagSysctlRegistered) return;
    gTouchDiagSysctlRegistered = 1;
    gTouchDiagOid.oid_parent = &sysctl__kern_children;
    gTouchDiagOid.oid_number = OID_AUTO;
    gTouchDiagOid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gTouchDiagOid.oid_name = "nt01_touch_diag";
    gTouchDiagOid.oid_handler = touchDiagSysctl;
    gTouchDiagOid.oid_fmt = "A";
    gTouchDiagOid.oid_descr = "NT01 Novatek NT36532 touch diagnostic snapshot";
    gTouchDiagOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gTouchDiagOid);
}

bool touchFirmwareHealthy(void);

bool consumeIrqEdge(void) {
    if ((mmioRd32(gIrqPin, 12u) & 1u) == 0u) return false;
    mmioWr32(gIrqPin, 12u, 0u);
    gTouchIrqLatchedCount = gTouchIrqLatchedCount + 1u;
    return true;
}

bool ensureRunningFirmware(bool allowDownload, bool forceReload) {
    struct nt01_nvt_fw_info info = {};
    const uint32_t altBuf = (gChip.event_buf == NT01_NVT_EVENT_BUF_CASCADE)
                                ? NT01_NVT_EVENT_BUF : NT01_NVT_EVENT_BUF_CASCADE;
    bool running = false;
    if (!forceReload) {
        running = (nt01_nvt_read_fw_info(&gChip, gChip.event_buf, &info) == NT01_NVT_OK);
        if (!running && nt01_nvt_read_fw_info(&gChip, altBuf, &info) == NT01_NVT_OK) {
            gChip.event_buf = altBuf;
            running = true;
        }
        if (running && !touchFirmwareHealthy()) {
            (void)nt01_nvt_write_byte(&gChip, NT01_NVT_SWRST_SIF, 0xAAu);
            IOSleep(15);
            running = false;
        }
    }
    if (!running && allowDownload && nt01_novatek_fw_size >= NT01_TOUCH_FW_SIZE) {
        gFastSpiEvents = false;
        struct nt01_nvt_dl_diag diag = {};
        const int rc = nt01_nvt_download_firmware(&gChip, nt01_novatek_fw, nt01_novatek_fw_size, &diag);
        gLastDlDiag = diag;
        IOLog("NT01 Touch: fw download rc=%d attempt=%u stage=%u parts=%u casc2=%d buf=0x%06x rst=%02x %02x crc=%02x\n",
              rc, diag.attempt, diag.stage, diag.partitions, diag.cascade_2nd_header,
              diag.event_buf, diag.reset_state[0], diag.reset_state[1], diag.crc_flags);
        if (rc == NT01_NVT_OK) {
            running = (nt01_nvt_read_fw_info(&gChip, gChip.event_buf, &info) == NT01_NVT_OK);
        }
    }
    if (running) {
        nt01_touch_fw_ver = info.fw_ver;
        if (info.abs_x_max > 0u && info.abs_y_max > 0u) {
            gFwAbsX = info.abs_x_max;
            gFwAbsY = info.abs_y_max;
        }
        if (info.proto != 0u) gFwProto = info.proto;
        (void)nt01_nvt_set_pen_support(&gChip, 1);
        uint8_t state = 0u;
        for (unsigned i = 0u; i < 16u; ++i) {
            if (nt01_nvt_read_reset_state(&gChip, &state) != NT01_NVT_OK) break;
            if (state >= NT01_NVT_RESET_STATE_INIT && state <= NT01_NVT_RESET_STATE_MAX) break;
            IOSleep(20);
        }
        gFastSpiEvents = true;
        IOLog("NT01 Touch: fw active buf=0x%06x ver=0x%02x proto=0x%02x state=0x%02x grid=%ux%u abs=%ux%u pid=0x%04x\n",
              gChip.event_buf, info.fw_ver, gFwProto, state, info.x_num, info.y_num,
              gFwAbsX, gFwAbsY, info.pid);
    } else {
        gChip.event_buf = NT01_NVT_EVENT_BUF;
        nt01_touch_fw_ver = 0u;
        gFastSpiEvents = false;
        if (nt01_novatek_fw_size == 0u) {
            IOLog("NT01 Touch: no running fw and novatek_ts_fw.bin not embedded yet\n");
        }
    }
    return running;
}

bool touchFirmwareHealthy(void) {
    struct nt01_nvt_fw_info info = {};
    if (nt01_nvt_read_fw_info(&gChip, gChip.event_buf, &info) != NT01_NVT_OK || info.fw_ver == 0u) {
        return false;
    }
    uint8_t state = 0u;
    if (nt01_nvt_read_reset_state(&gChip, &state) != NT01_NVT_OK) {
        return false;
    }
    if (state < NT01_NVT_RESET_STATE_INIT || state > NT01_NVT_RESET_STATE_MAX) {
        return false;
    }
    uint8_t head[6] = {};
    if (nt01_nvt_read(&gChip, gChip.event_buf, head, sizeof(head)) != NT01_NVT_OK) {
        return false;
    }
    unsigned wdt = 0u;
    for (unsigned i = 0u; i < 6u; ++i) {
        if (head[i] == 0xFDu || head[i] == 0xFEu) ++wdt;
    }
    return wdt < 6u;
}

bool recoverTouchController(const char *reason) {
    gTouchRecoveries = gTouchRecoveries + 1u;
    IOLog("NT01 Touch: recovering controller (%s, count=%u)\n",
          reason ? reason : "?", static_cast<unsigned>(gTouchRecoveries));
    if (!gUseGpioSpi) {
        (void)voteQup1Clocks();
        (void)nt01_geni_recover(&gGeni);
    }
    (void)nt01_nvt_write_byte(&gChip, NT01_NVT_SWRST_SIF, 0xAAu);
    IOSleep(15);
    const bool active = ensureRunningFirmware(true, true);
    setupIrqPin();
    return active;
}

bool identifyController(void) {
    if (nt01_nvt_identify(&gChip, 0) == NT01_NVT_OK) return true;
    if (!gUseGpioSpi) {
        (void)nt01_geni_setup(&gGeni, 3u, 0u);
        if (nt01_nvt_identify(&gChip, 0) == NT01_NVT_OK) return true;
        setupPinsGpio();
        if (nt01_nvt_identify(&gChip, 0) == NT01_NVT_OK) return true;
    }
    if (nt01_nvt_identify(&gChip, 1) == NT01_NVT_OK) return true;
    return false;
}

void touchWorker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "nt01-touch");
    const uint32_t req = native_touch_stage_req;
    gFbRotate = readFbRotate();

    // Let NativeLegacyDisplay and IOSurface finish early registration before loading IOHIDFamily.
    IOSleep(2500);

    // Ensure buttons Consumer Control HID attaches early even if touch SPI fails later.
    startConsumerHidIfNeeded();

    if (!mapRegion(NT01_GCC_BASE + 0x52000ULL, 0x1000ULL, gGccVote, true) ||
        !mapRegion(NT01_GCC_BASE + 0x23000ULL, 0x1000ULL, gGccWrapCbcr, false) ||
        !mapRegion(NT01_GCC_BASE + 0x18000ULL, 0x1000ULL, gGccSeCbcr, false) ||
        !mapRegion(NT01_TB_TLMM_BASE + NT01_TOUCH_SPI_PIN_MISO * kTlmmGpioStride,
                   4u * kTlmmGpioStride, gSpiPins, true) ||
        !mapRegion(NT01_TB_TLMM_BASE + NT01_TB_GPIO_IRQ * kTlmmGpioStride,
                   kTlmmGpioStride, gIrqPin, true)) {
        unmapRegion(gIrqPin);
        unmapRegion(gSpiPins);
        unmapRegion(gGccSeCbcr);
        unmapRegion(gGccWrapCbcr);
        unmapRegion(gGccVote);
        native_touch_error = -12;
        IOLog("NT01 Touch: clock/GPIO MMIO map failed\n");
        thread_terminate(current_thread());
        return;
    }

    // CRITICAL: vote & verify all 5 SM8650 QUP1 SE4 clocks BEFORE touching 0x00a90000 / 0x00ac0000!
    if (!voteQup1Clocks()) {
        unmapRegion(gIrqPin);
        unmapRegion(gSpiPins);
        unmapRegion(gGccSeCbcr);
        unmapRegion(gGccWrapCbcr);
        unmapRegion(gGccVote);
        native_touch_error = -110;
        IOLog("NT01 Touch: QUP1 SE4 clocks failed to unhalt; aborting safely\n");
        thread_terminate(current_thread());
        return;
    }

    if (!mapRegion(NT01_TB_SE_BASE, NT01_TB_SE_SIZE, gSe, true) ||
        !mapRegion(NT01_TB_QUP_WRAPPER_BASE, 0x4000ULL, gWrap, false)) {
        unmapRegion(gWrap);
        unmapRegion(gSe);
        unmapRegion(gIrqPin);
        unmapRegion(gSpiPins);
        unmapRegion(gGccSeCbcr);
        unmapRegion(gGccWrapCbcr);
        unmapRegion(gGccVote);
        native_touch_error = -12;
        IOLog("NT01 Touch: QUP SE MMIO map failed\n");
        thread_terminate(current_thread());
        return;
    }

    nt01_touch_regs[0] = mmioRd32(gSe, NT01_GENI_FW_REVISION_RO);
    nt01_touch_regs[1] = mmioRd32(gSe, NT01_GENI_SER_M_CLK_CFG);
    nt01_touch_regs[2] = mmioRd32(gIrqPin, 0u);
    nt01_touch_regs[3] = mmioRd32(gIrqPin, 4u);
    native_touch_stage_done = 1u;
    IOLog("NT01 Touch: stage1 fw=0x%x clk=0x%x irq%u=0x%x/0x%x rot=%u max=%uHz fw_blob=%zu\n",
          nt01_touch_regs[0], nt01_touch_regs[1],
          NT01_TB_GPIO_IRQ, nt01_touch_regs[2], nt01_touch_regs[3],
          gFbRotate, NT01_TB_SPI_MAX_HZ, nt01_novatek_fw_size);
    if (req == 1u) {
        unmapRegion(gWrap);
        unmapRegion(gSe);
        unmapRegion(gIrqPin);
        unmapRegion(gSpiPins);
        unmapRegion(gGccSeCbcr);
        unmapRegion(gGccWrapCbcr);
        unmapRegion(gGccVote);
        thread_terminate(current_thread());
        return;
    }

    if (!gBuf) {
        gBuf = static_cast<TouchBuffers *>(IOMallocZero(sizeof(TouchBuffers)));
        if (!gBuf) {
            native_touch_error = -12;
            thread_terminate(current_thread());
            return;
        }
    }

    setupIrqPin();

    memset(&gGeni, 0, sizeof(gGeni));
    gGeni.io = {geniRead, geniWrite, geniReadWrap, geniDelayUs, nullptr};
    gGeni.poll_only = 1;
    gGeni.poll_limit = 200000u;

    // Probe GENI FIFO fuse BEFORE remuxing pins away from GPIO mode.
    int geniRc = nt01_geni_read_info(&gGeni, 1);
    gGeniFuseDisabled = gGeni.info.fifo_disabled;
    if (geniRc == NT01_GENI_OK && !gGeni.info.fifo_disabled) {
        geniRc = nt01_geni_init(&gGeni);
        if (geniRc == NT01_GENI_OK) {
            setupPinsGeni();
            (void)nt01_geni_setup(&gGeni, 0u, 0u);
            geniRc = nt01_geni_set_clock(&gGeni, NT01_TB_SPI_MAX_HZ, 19200000u, 0u);
        }
    }
    if (geniRc != NT01_GENI_OK || gGeni.info.fifo_disabled) {
        IOLog("NT01 Touch: GENI FIFO unavailable (rc=%d fuse=%d), using GPIO SPI mode 0\n",
              geniRc, gGeni.info.fifo_disabled);
        setupPinsGpio();
    }

    gNvtBus = {nvtBusXfer, nvtBusDelayMs, nullptr};
    nt01_nvt_chip_init(&gChip, &gNvtBus, gBuf->scratch, sizeof(gBuf->scratch), gBuf->rx, sizeof(gBuf->rx));

    if (!identifyController()) {
        native_touch_error = -19;
        IOLog("NT01 Touch: NT36532 not responding (id=%02x %02x %02x %02x %02x %02x)\n",
              gChip.id[0], gChip.id[1], gChip.id[2], gChip.id[3], gChip.id[4], gChip.id[5]);
        nt01TouchDiagLog("no-chip");
        thread_terminate(current_thread());
        return;
    }
    nt01_touch_spi_mode = gUseGpioSpi ? 10u : 0u;
    native_touch_step = 2u;
    native_touch_stage_done = 2u;
    IOLog("NT01 Touch: NT36532 identified via %s id=%02x %02x %02x %02x %02x %02x casc=%d buf=0x%06x\n",
          gUseGpioSpi ? "gpio" : "geni", gChip.id[0], gChip.id[1], gChip.id[2],
          gChip.id[3], gChip.id[4], gChip.id[5], gChip.cascade, gChip.event_buf);

    bool fwActive = ensureRunningFirmware(true, false);
    native_touch_step = 3u;
    native_touch_stage_done = 3u;

    if (req >= 3u) {
        const bool landscape = (gFbRotate == 1u || gFbRotate == 3u);
        const uint8_t *touchDesc = landscape ? nt01_hid_touch_landscape_descriptor : nt01_hid_touch_descriptor;
        const unsigned touchDescLen = landscape ? nt01_hid_touch_landscape_descriptor_bytes : nt01_hid_touch_descriptor_bytes;
        const uint8_t *penDesc = landscape ? nt01_hid_pen_landscape_descriptor : nt01_hid_pen_descriptor;
        const unsigned penDescLen = landscape ? nt01_hid_pen_landscape_descriptor_bytes : nt01_hid_pen_descriptor_bytes;
        const unsigned touchBits = nt01_hid_report_bits(touchDesc, touchDescLen, NT01_HID_TOUCH_REPORT_ID);
        const unsigned penBits = nt01_hid_report_bits(penDesc, penDescLen, NT01_HID_PEN_REPORT_ID);
        const unsigned ptrBits = nt01_hid_report_bits(
            nt01_hid_pointer_descriptor, nt01_hid_pointer_descriptor_bytes, NT01_HID_POINTER_REPORT_ID);
        if (touchBits != NT01_HID_TOUCH_PAYLOAD_BYTES * 8u ||
            penBits != NT01_HID_PEN_PAYLOAD_BYTES * 8u ||
            ptrBits != NT01_HID_POINTER_PAYLOAD_BYTES * 8u) {
            IOLog("NT01 Touch: HID descriptor bit mismatch touch=%u pen=%u ptr=%u\n",
                  touchBits, penBits, ptrBits);
            native_touch_error = -22;
            thread_terminate(current_thread());
            return;
        }
        if (ensureHidFamily() && acquireHidProvider()) {
            (void)createAndStartHidDevice(gTouchSlot, "NT01 Touchscreen", "SPI",
                                          0x0Du, 0x04u, 0x0001u, gBuf->touchVtable, kHidTouch);
            inspectAndPublishTouchDriver(gTouchSlot.dev);
            (void)createAndStartHidDevice(gPenSlot, "NT01 Stylus", "SPI",
                                          0x0Du, 0x02u, 0x0002u, gBuf->penVtable, kHidPen);
            // Native Direct Touch handles contacts directly; mouse emulation stays opt-in.
            unsigned enablePtr = 0u;
            if (PE_parse_boot_argn("nt01-touch-pointer", &enablePtr, sizeof(enablePtr)) && enablePtr == 1u) {
                (void)createAndStartHidDevice(gPointerSlot, "NT01 Pointer", "SPI",
                                              0x01u, 0x02u, 0x0003u, gBuf->pointerVtable, kHidPointer);
            }
        }
        native_touch_step = 4u;
        native_touch_stage_done = 4u;
    }

    if (nt01_novatek_fw_size >= NT01_TOUCH_FW_SIZE) {
        for (unsigned retry = 0u; !fwActive && retry < 2u; ++retry) {
            IOSleep(250);
            fwActive = recoverTouchController("cold-boot");
        }
    }
    if (!fwActive) {
        if (gTouchSlot.dev) {
            IOSleep(1000);
            inspectAndPublishTouchDriver(gTouchSlot.dev);
        }
        native_touch_error = NT01_NVT_ERR_FW;
        IOLog("NT01 Touch: controller firmware inactive after boot recovery\n");
        nt01TouchDiagLog("no-fw");
        if (nt01_novatek_fw_size < NT01_TOUCH_FW_SIZE) {
            thread_terminate(current_thread());
            return;
        }
        // After the boot retries, only touch the bus again on display wake.
        bool wasAsleep = nt01_display_is_asleep();
        while (!fwActive) {
            IOSleep(250);
            const bool asleep = nt01_display_is_asleep();
            if (wasAsleep && !asleep) fwActive = recoverTouchController("display-wake");
            wasAsleep = asleep;
        }
        native_touch_error = 0;
    }

    struct nt01_hid_contact prevContacts[NT01_HID_TOUCH_MAX_CONTACTS] = {};
    unsigned prevCount = 0u;
    uint8_t lastTouchReport[NT01_HID_TOUCH_BYTES] = {};
    bool touchSentAny = false;
    bool penActive = false;
    bool ptrDown = false;
    uint16_t lastPx = 0u, lastPy = 0u;
    unsigned watchdogStreak = 0u;
    unsigned consecReadErr = 0u;
    unsigned idleSkips = 0u;
    unsigned activeWaitMs = 0u;
    bool displayAsleep = nt01_display_is_asleep();
    bool wasIrqHigh = gIrqPin.va ? ((mmioRd32(gIrqPin, 4u) & 1u) != 0u) : true;
    uint8_t reportBuf[kTouchEventReadBytes] = {};
    struct nt01_nvt_point rawPoints[NT01_NVT_MAX_CONTACTS];

    native_touch_step = 5u;
    nt01TouchDiagLog("init");
    IOLog("NT01 Touch: poll loop entered\n");
    for (;;) {
        const bool asleep = nt01_display_is_asleep();
        if (asleep != displayAsleep) {
            displayAsleep = asleep;
            if (prevCount > 0u) {
                publishTouchFrame(rawPoints, 0, prevContacts, prevCount, lastTouchReport, touchSentAny);
            }
            if (penActive && gPenSlot.ready) {
                uint8_t penPkt[NT01_HID_PEN_BYTES] = {};
                if (nt01_hid_pen_report(0, 0, 0, 0, 0u, 0u, 0u, 0, 0,
                                        penPkt, sizeof(penPkt)) == sizeof(penPkt)) {
                    (void)submitReport(gPenSlot, penPkt, sizeof(penPkt));
                }
                penActive = false;
            }
            if (ptrDown && gPointerSlot.ready) {
                uint8_t ptrPkt[NT01_HID_POINTER_BYTES] = {};
                (void)nt01_hid_pointer_report(0, lastPx, lastPy, ptrPkt, sizeof(ptrPkt));
                (void)submitReport(gPointerSlot, ptrPkt, sizeof(ptrPkt));
                ptrDown = false;
            }
            touchSentAny = false;
            prevCount = 0u;
            watchdogStreak = 0u;
            consecReadErr = 0u;
            idleSkips = 0u;
            activeWaitMs = 0u;
            if (!asleep) {
                IOSleep(50);
                setupIrqPin();
                if (!touchFirmwareHealthy()) {
                    recoverTouchController("display-wake");
                }
                wasIrqHigh = gIrqPin.va ? ((mmioRd32(gIrqPin, 4u) & 1u) != 0u) : true;
            }
        }
        if (asleep) {
            IOSleep(50);
            continue;
        }

        native_touch_loop_count = native_touch_loop_count + 1u;
        if (gTouchSlot.dev && (!gPublishedTouchDriver || (native_touch_loop_count & 63u) == 0u)) {
            inspectAndPublishTouchDriver(gTouchSlot.dev);
        }
        if ((native_touch_loop_count & 255u) == 0u) nt01TouchDiagLog("loop");

        // GPIO162 reads low at idle on NT01; when TLMM edge latch is active (E1), ONLY trigger on
        // a real falling-edge RAW_STATUS event so idle polling does not spam SPI or trip WDT 0xFD.
        bool trigger = false;
        if (gIrqEdgeCapture) {
            trigger = consumeIrqEdge();
            if (!trigger && prevCount == 0u && !penActive) {
                IOSleep(2);
                trigger = consumeIrqEdge();
                if (!trigger) {
                    native_touch_irq_skip = native_touch_irq_skip + 1u;
                    if (++idleSkips >= 1000u) {
                        idleSkips = 0u;
                        if (!touchFirmwareHealthy()) {
                            recoverTouchController("idle-health");
                        }
                    }
                    continue;
                }
            } else if (!trigger) {
                IOSleep(1);
                trigger = consumeIrqEdge();
                if (!trigger) {
                    if (++activeWaitMs < 20u) continue;
                    activeWaitMs = 0u;
                }
            }
            if (trigger) activeWaitMs = 0u;
        } else {
            const bool curHigh = (mmioRd32(gIrqPin, 4u) & 1u) != 0u;
            trigger = (wasIrqHigh && !curHigh);
            wasIrqHigh = curHigh;
            if (!trigger && prevCount == 0u && !penActive) {
                IOSleep(2);
                const bool nextHigh = (mmioRd32(gIrqPin, 4u) & 1u) != 0u;
                trigger = (wasIrqHigh && !nextHigh);
                wasIrqHigh = nextHigh;
                if (!trigger) {
                    native_touch_irq_skip = native_touch_irq_skip + 1u;
                    if (++idleSkips >= 1000u) {
                        idleSkips = 0u;
                        if (!touchFirmwareHealthy()) {
                            recoverTouchController("idle-health");
                        }
                    }
                    continue;
                }
            }
        }
        idleSkips = 0u;
        if (nt01_nvt_read(&gChip, gChip.event_buf, reportBuf, sizeof(reportBuf)) != NT01_NVT_OK) {
            native_touch_read_err = native_touch_read_err + 1u;
            if (!gUseGpioSpi) (void)nt01_geni_recover(&gGeni);
            if (++consecReadErr >= 5u && nt01_novatek_fw_size >= NT01_TOUCH_FW_SIZE) {
                consecReadErr = 0u;
                publishTouchFrame(rawPoints, 0, prevContacts, prevCount, lastTouchReport, touchSentAny);
                recoverTouchController("read-err");
            }
            IOSleep(16);
            continue;
        }
        consecReadErr = 0u;
        memcpy(gLastRawPkt, reportBuf, sizeof(gLastRawPkt));
        native_touch_frames = native_touch_frames + 1u;

        const int count = nt01_nvt_decode_points_ex(
            reportBuf, sizeof(reportBuf), gFwAbsX, gFwAbsY, gFwProto,
            rawPoints, NT01_NVT_MAX_CONTACTS);
        if (count == NT01_NVT_ERR_IDLE) {
            IOSleep(8);
            continue;
        }
        if (count == NT01_NVT_ERR_FRAME) {
            if (++watchdogStreak >= 3u && nt01_novatek_fw_size >= NT01_TOUCH_FW_SIZE) {
                watchdogStreak = 0u;
                publishTouchFrame(rawPoints, 0, prevContacts, prevCount, lastTouchReport, touchSentAny);
                recoverTouchController("wdt-frame");
            }
            IOSleep(16);
            continue;
        }
        if (count < 0) continue;
        uint8_t sum = 0u;
        for (unsigned i = 0u; i < 65u; ++i) sum = static_cast<uint8_t>(sum + reportBuf[i]);
        if (sum != 0u) native_touch_bad_sum = native_touch_bad_sum + 1u;
        watchdogStreak = 0u;
        native_touch_valid = native_touch_valid + 1u;
        if (count > 0 || prevCount > 0u || penActive) {
            nt01_interaction_hint(mach_absolute_time());
        }
        if (count > 0) {
            native_touch_contacts = native_touch_contacts + static_cast<uint32_t>(count);
            tickleUserActivity(gTouchSlot.dev);
        }

        publishTouchFrame(rawPoints, count, prevContacts, prevCount, lastTouchReport, touchSentAny);

        // Active Stylus handling (rotated to match fb-rotate)
        if (gPenSlot.ready) {
            struct nt01_nvt_pen pen = {};
            uint8_t penPkt[NT01_HID_PEN_BYTES] = {};
            if (nt01_nvt_decode_pen(reportBuf, sizeof(reportBuf), &pen) == 1) {
                unsigned sx = 0u, sy = 0u, px = 0u, py = 0u;
                int8_t tx = 0, ty = 0;
                scaleToBoardAbs(pen.x, pen.y, &sx, &sy);
                nt01_rotate_point(gFbRotate, sx, sy,
                                  NT01_TOUCH_ABS_X_MAX, NT01_TOUCH_ABS_Y_MAX,
                                  &px, &py, nullptr, nullptr);
                nt01_rotate_tilt(gFbRotate, pen.tilt_x, pen.tilt_y, &tx, &ty);
                if (nt01_hid_pen_report(1, pen.pressure > 0u, pen.btn1, pen.btn2,
                                        static_cast<uint16_t>(px), static_cast<uint16_t>(py),
                                        pen.pressure, tx, ty,
                                        penPkt, sizeof(penPkt)) == sizeof(penPkt)) {
                    (void)submitReport(gPenSlot, penPkt, sizeof(penPkt));
                    penActive = true;
                    nt01_interaction_hint(mach_absolute_time());
                    tickleUserActivity(gPenSlot.dev);
                }
            } else if (penActive) {
                if (nt01_hid_pen_report(0, 0, 0, 0, 0u, 0u, 0u, 0, 0,
                                        penPkt, sizeof(penPkt)) == sizeof(penPkt)) {
                    (void)submitReport(gPenSlot, penPkt, sizeof(penPkt));
                }
                penActive = false;
            }
        }

        // Opt-in absolute pointer (rotated to match fb-rotate)
        if (gPointerSlot.ready) {
            uint8_t ptrPkt[NT01_HID_POINTER_BYTES] = {};
            if (count > 0) {
                unsigned sx = 0u, sy = 0u, lx = 0u, ly = 0u, lw = NT01_TOUCH_ABS_X_MAX, lh = NT01_TOUCH_ABS_Y_MAX;
                scaleToBoardAbs(rawPoints[0].x, rawPoints[0].y, &sx, &sy);
                nt01_rotate_point(gFbRotate, sx, sy,
                                  NT01_TOUCH_ABS_X_MAX, NT01_TOUCH_ABS_Y_MAX, &lx, &ly, &lw, &lh);
                lastPx = normCoord(lx, lw);
                lastPy = normCoord(ly, lh);
                if (!ptrDown) {
                    (void)nt01_hid_pointer_report(0, lastPx, lastPy, ptrPkt, sizeof(ptrPkt));
                    (void)submitReport(gPointerSlot, ptrPkt, sizeof(ptrPkt));
                    IOSleep(1);
                }
                (void)nt01_hid_pointer_report(1, lastPx, lastPy, ptrPkt, sizeof(ptrPkt));
                (void)submitReport(gPointerSlot, ptrPkt, sizeof(ptrPkt));
                ptrDown = true;
            } else if (ptrDown) {
                (void)nt01_hid_pointer_report(0, lastPx, lastPy, ptrPkt, sizeof(ptrPkt));
                (void)submitReport(gPointerSlot, ptrPkt, sizeof(ptrPkt));
                ptrDown = false;
            }
        }

        if (!gIrqEdgeCapture) IOSleep((count > 0 || penActive) ? 2 : 4);
    }
}

}  // namespace

extern "C" void nt01_hid_pulse_wake(void) {
    if (!gWakeSlot.ready) return;
    uint8_t pkt[NT01_HID_WAKE_BYTES] = {};
    if (nt01_hid_wake_report(1, pkt, sizeof(pkt)) == sizeof(pkt)) {
        (void)submitReport(gWakeSlot, pkt, sizeof(pkt));
    }
    IOSleep(20);
    if (nt01_hid_wake_report(0, pkt, sizeof(pkt)) == sizeof(pkt)) {
        (void)submitReport(gWakeSlot, pkt, sizeof(pkt));
    }
}

extern "C" void nt01_diag_fill_lines(char l1[128], char l2[128], char l3[128], char l4[128]) {
    if (!l1 || !l2 || !l3 || !l4) return;
    const unsigned irq = gIrqPin.va ? (mmioRd32(gIrqPin, 4u) & 1u) : 9u;
    const uint32_t cl = __atomic_load_n(&gTouchHidChildren, __ATOMIC_ACQUIRE);
    const uint32_t lat = __atomic_load_n(&gTouchIrqLatchedCount, __ATOMIC_ACQUIRE);
    const int32_t cpuDc = nt01_thermal_cpu_max_deci_c();
    const int cpuC = (cpuDc == NT01_TEMP_NONE_DC) ? -1 : static_cast<int>(cpuDc / 10);
    snprintf(l1, 128,
             "T24 TCH ST=%u E=%d SPI=%u F=%d ID=%02X%02X%02X%02X%02X%02X FW=%02X B=%X DL=%d/A%u/S%u/C%02X/R%02X%02X",
             static_cast<unsigned>(native_touch_step), static_cast<int>(native_touch_error),
             static_cast<unsigned>(nt01_touch_spi_mode), gGeniFuseDisabled,
             gChip.id[0], gChip.id[1], gChip.id[2], gChip.id[3], gChip.id[4], gChip.id[5],
             static_cast<unsigned>(nt01_touch_fw_ver), static_cast<unsigned>(gChip.event_buf),
             gLastDlDiag.rc, gLastDlDiag.attempt, gLastDlDiag.stage,
             gLastDlDiag.crc_flags, gLastDlDiag.reset_state[0], gLastDlDiag.reset_state[1]);
    snprintf(l2, 128,
             "FR=%u OK=%u CT=%u HID=%u BS=%u RE=%u IS=%u IRQ=%u/E%u/L%u D=%d%d%d V=%d%d%d CL=%X XY=%d,%d",
             static_cast<unsigned>(native_touch_frames), static_cast<unsigned>(native_touch_valid),
             static_cast<unsigned>(native_touch_contacts), static_cast<unsigned>(native_touch_hid_reports),
             static_cast<unsigned>(native_touch_bad_sum), static_cast<unsigned>(native_touch_read_err),
             static_cast<unsigned>(native_touch_irq_skip), irq, gIrqEdgeCapture ? 1u : 0u, lat,
             gTouchSlot.dev ? 1 : 0, gPenSlot.dev ? 1 : 0, gPointerSlot.dev ? 1 : 0,
             gTouchSlot.ready ? 1 : 0, gPenSlot.ready ? 1 : 0, gPointerSlot.ready ? 1 : 0,
             cl, static_cast<int>(native_touch_last_x), static_cast<int>(native_touch_last_y));
    snprintf(l3, 128,
             "AD=%d BT=%d%%/%dmA/U%d WF=%u/%04X/E%X USB=%u BL=%d/%d PWR=%d C=%u G=%u T=%d",
             static_cast<int>(__atomic_load_n(&nt01_adsp_stats[0], __ATOMIC_RELAXED)),
             static_cast<int>(__atomic_load_n(&nt01_battery_stats[0], __ATOMIC_RELAXED)),
             static_cast<int>(__atomic_load_n(&nt01_battery_stats[2], __ATOMIC_RELAXED)),
             static_cast<int>(__atomic_load_n(&nt01_battery_stats[4], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_stats[0], __ATOMIC_RELAXED)),
             static_cast<unsigned>((__atomic_load_n(&nt01_wifi_stats[4], __ATOMIC_RELAXED) >> 16) & 0xffffu),
             static_cast<unsigned>(__atomic_load_n(&nt01_wifi_stats[14], __ATOMIC_RELAXED) & 0xffu),
             static_cast<unsigned>(__atomic_load_n(&nt01_usb_stats[0], __ATOMIC_RELAXED)),
             static_cast<int>(nt01_backlight_stats[0]), static_cast<int>(nt01_backlight_stats[11]),
             static_cast<int>(native_buttons_stats[6]),
             static_cast<unsigned>(__atomic_load_n(&nt01_cpufreq_voted_mhz[2], __ATOMIC_RELAXED)),
             static_cast<unsigned>(__atomic_load_n(&nt01_gpu_cur_mhz, __ATOMIC_RELAXED)),
             cpuC);
    const unsigned rtStage = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[0], __ATOMIC_RELAXED));
    const int rtErr = static_cast<int>(static_cast<int32_t>(__atomic_load_n(&nt01_wifi_rt_stats[1], __ATOMIC_RELAXED)));
    const unsigned rtFail = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[2], __ATOMIC_RELAXED));
    const unsigned nwStage = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[3], __ATOMIC_RELAXED));
    const unsigned nwSta = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[4], __ATOMIC_RELAXED));
    const unsigned nwBss = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[5], __ATOMIC_RELAXED));
    const unsigned ctlConns = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[7], __ATOMIC_RELAXED));
    const unsigned smmuFsr = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_rt_stats[10], __ATOMIC_RELAXED));
    const int ethState = static_cast<int>(__atomic_load_n(&nt01_ethernet_state, __ATOMIC_RELAXED));
    const unsigned ucAtt = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[0], __ATOMIC_RELAXED));
    const unsigned ucOpenOk = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[1], __ATOMIC_RELAXED));
    const unsigned ucOpenFail = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[2], __ATOMIC_RELAXED));
    const unsigned ucCalls = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[4], __ATOMIC_RELAXED));
    const unsigned ioctlCalls = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[5], __ATOMIC_RELAXED));
    const unsigned ucNotPriv = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[6], __ATOMIC_RELAXED));
    const unsigned ucLastRc = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_uc_stats[8], __ATOMIC_RELAXED));
    const unsigned gPower = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_net_stats[2], __ATOMIC_RELAXED));
    const unsigned pwrSetCnt = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_net_stats[3], __ATOMIC_RELAXED));
    const unsigned pwrGetCnt = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_net_stats[4], __ATOMIC_RELAXED));
    const unsigned lastPwrReq = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_net_stats[5], __ATOMIC_RELAXED));
    const unsigned lastPwrRc = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_net_stats[6], __ATOMIC_RELAXED));
    const unsigned pwrSettled = static_cast<unsigned>(__atomic_load_n(&nt01_wifi_net_stats[10], __ATOMIC_RELAXED));
    snprintf(l4, 128,
             "W25 RT=%u/%d@%u NW=%u/S%u/B%u/C%u UC=%d/%u/O%u:%u/R%u:%u/NP%u/E%X PW=%u/%u:%u/Q%u:%u/W%u F=%X",
             rtStage, rtErr, rtFail,
             nwStage, nwSta, nwBss, ctlConns,
             ethState, ucAtt, ucOpenOk, ucOpenFail, ucCalls, ioctlCalls, ucNotPriv, ucLastRc & 0xffffu,
             gPower, pwrSetCnt, pwrGetCnt, lastPwrReq, lastPwrRc & 0xffu, pwrSettled,
             smmuFsr);
}

extern "C" void nt01_touch_diag_dump(void) {
    nt01TouchDiagLog("dump");
}

extern "C" void nt01_touch_probe(void) {
    registerTouchDiagSysctl();
    unsigned req = 0u;
    const bool hasTouch = PE_parse_boot_argn("touch", &req, sizeof(req)) && req > 0u && req <= 4u;
    if (!hasTouch) {
        unsigned btns = 0u;
        if (PE_parse_boot_argn("buttons", &btns, sizeof(btns)) && btns == 1u) {
            thread_t thread = nullptr;
            if (kernel_thread_start(buttonsOnlyHidWorker, nullptr, &thread) == KERN_SUCCESS) {
                thread_deallocate(thread);
            }
        }
        return;
    }
    if (native_touch_stage_req) return;
    native_touch_stage_req = req;
    thread_t thread = nullptr;
    if (kernel_thread_start(touchWorker, nullptr, &thread) == KERN_SUCCESS) {
        thread_deallocate(thread);
    } else {
        native_touch_error = -12;
    }
}
