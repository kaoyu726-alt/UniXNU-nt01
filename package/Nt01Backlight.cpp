// SPDX-License-Identifier: BSD-2-Clause-Patent
// TI LP8556 (0x2c) panel backlight driver over QUPv3 I2C HUB SE8 (0x009a0000, GPIO 206/207)
// for NT01 (SM8650). Uses SM8650 GCC clock voting + CBCR unhalt polling + register-preserving
// polled GENI I2C (zero IRQ storm, zero unclocked MMIO hazard) and impersonates
// AppleARMBacklight safely under arm64e PAC for macOS 27.3 CoreBrightness / WindowServer.
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOPlatformExpert.h>
#include <sys/sysctl.h>
#include <string.h>
#include <kern/thread.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include "Nt01Hardware.h"
#include "Nt01GeniI2c.h"
#include "Nt01Lp8556.h"

extern kmod_info_t g_kernel_kmod_info;
extern "C" void nt01_backlight_static_init(void) __asm__("__GLOBAL__sub_I_Nt01Backlight.cpp");

// [0] stage (1=mapped, 2=hw_ok, 3=published, 4=AppleARMBacklight, <0=err)
// [1] setProperties requests
// [2] last written logical level (0..4095)
// [3] initial readback logical level
// [4] initial LP8556 reg 0x00 | (reg 0x01 << 8)
// [5] i2c errors
// [6] last i2c error_status
// [7] standby off transitions
// [8] i2c successes
// [9] standby wake transitions
// [10] saved awake level
// [11] last hw op rc
extern "C" {
volatile int32_t nt01_backlight_stats[12];
extern volatile uint32_t native_legacy_panel_off;
extern volatile uint32_t nt01_display_sleep_state;
void nt01_gcc_vote_lock(void);
void nt01_gcc_vote_unlock(void);
}

namespace {
constexpr uint32_t kMaxNits = 500u;
constexpr uint32_t kMinNits = 1u;
constexpr uint32_t kMidNits = 140u;

struct Window {
    IOMemoryMap *map;
    volatile uint32_t *va;
};

IOLock *gHwLock;
uint8_t gSavedDevCtrl = 0x85u;
bool gDevCtrlKnown = false;
Nt01Lp8556ShadowRegs gBootShadow = NT01_LP8556_BOOT_SHADOW;
uint32_t gWakeRestoreCount = 0u;
uint32_t gAwakeLevel = NT01_LP8556_MAX_12BIT;
bool gPanelBlanked = false;
volatile uint32_t gBacklightPhysOff = 0u;
volatile uint32_t gWakeFramesRemaining = 0u;
volatile uint64_t gRequest;

bool mapWindow(Window &w, uint64_t base, uint64_t size, bool writable) {
    IODeviceMemory *mem = IODeviceMemory::withRange(base, size);
    w.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache | (writable ? 0 : kIOMapReadOnly)) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

void unmapWindow(Window &w) {
    if (w.map) {
        w.map->release();
        w.map = nullptr;
    }
    w.va = nullptr;
}

inline uint32_t rd32(volatile uint32_t *base, uint32_t reg) { return base[reg / 4u]; }
inline void wr32(volatile uint32_t *base, uint32_t reg, uint32_t val) {
    base[reg / 4u] = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

constexpr uint32_t kSavedGeniRegs[] = {
    NT01_GENI_DMA_MODE, NT01_GENI_TX_PACK0, NT01_GENI_TX_PACK1, NT01_GENI_RX_PACK0,
    NT01_GENI_RX_PACK1, NT01_GENI_BYTE_GRAN, NT01_GENI_TX_WATERMARK, NT01_GENI_TX_LEN,
    NT01_GENI_RX_LEN, NT01_GENI_M_IRQ_EN, NT01_GENI_SE_IRQ_EN,
};

struct PolledBus {
    Nt01GeniI2c i2c;
    volatile uint32_t *base;
    uint32_t saved[sizeof(kSavedGeniRegs) / sizeof(kSavedGeniRegs[0])];
    bool configured;
};

uint32_t busRead(void *ctx, uint32_t reg) {
    return rd32(static_cast<PolledBus *>(ctx)->base, reg);
}

void busWriteMasked(void *ctx, uint32_t reg, uint32_t val) {
    PolledBus *b = static_cast<PolledBus *>(ctx);
    const uint32_t eff = (reg == NT01_GENI_SE_IRQ_EN) ? (val & ~NT01_GENI_SE_M_IRQ_EN) : val;
    wr32(b->base, reg, eff);
}

bool busPrepare(PolledBus &bus, volatile uint32_t *seVa) {
    bus.base = seVa;
    for (unsigned i = 0u; i < sizeof(kSavedGeniRegs) / sizeof(kSavedGeniRegs[0]); ++i) {
        bus.saved[i] = rd32(seVa, kSavedGeniRegs[i]);
    }
    wr32(seVa, NT01_GENI_SE_IRQ_EN, rd32(seVa, NT01_GENI_SE_IRQ_EN) & ~NT01_GENI_SE_M_IRQ_EN);
    bus.configured = true;
    const Nt01GeniIo io = {busRead, busWriteMasked, &bus};
    return nt01_geni_i2c_prepare(&bus.i2c, &io, NT01_LP8556_ADDR, nullptr) == 0;
}

void busRelease(PolledBus &bus) {
    if (!bus.configured) return;
    for (unsigned i = 0u; i < sizeof(kSavedGeniRegs) / sizeof(kSavedGeniRegs[0]); ++i) {
        wr32(bus.base, kSavedGeniRegs[i], bus.saved[i]);
    }
    bus.configured = false;
}

bool busTransfer(PolledBus &bus, uint8_t regAddr, uint8_t &val, bool isWrite) {
    if (rd32(bus.base, NT01_GENI_STATUS) & 0x1001u) return false;
    const int rc = isWrite ? nt01_geni_i2c_start_write(&bus.i2c, regAddr, val)
                           : nt01_geni_i2c_start_read(&bus.i2c, regAddr);
    if (rc != 0) return false;
    int res = Nt01GeniPending;
    for (unsigned phase = 0u; phase < 3u && res == Nt01GeniPending; ++phase) {
        for (unsigned spin = 0u; spin < 100u && res == Nt01GeniPending; ++spin) {
            const uint32_t st = rd32(bus.base, NT01_GENI_M_IRQ_STATUS);
            if (st) {
                wr32(bus.base, NT01_GENI_M_IRQ_CLEAR, st);
                res = nt01_geni_i2c_event(&bus.i2c, st);
            }
            if (res == Nt01GeniPending) IODelay(20);
        }
        if (res == Nt01GeniPending) res = nt01_geni_i2c_timeout(&bus.i2c);
    }
    if (res != Nt01GeniDone) {
        nt01_backlight_stats[5] = nt01_backlight_stats[5] + 1;
        nt01_backlight_stats[6] = static_cast<int32_t>(bus.i2c.error_status);
        return false;
    }
    nt01_backlight_stats[8] = nt01_backlight_stats[8] + 1;
    if (!isWrite) val = bus.i2c.data;
    return true;
}

// DisplayDxe configuration order; CFG3 preserves the live boot value.
// LED_EN is deliberately separate: restore it after DEV_CTRL enables the chip.
constexpr struct {
    uint8_t addr;
    uint8_t Nt01Lp8556ShadowRegs::*value;
} kWakeCfg[] = {
    {NT01_LP8556_REG_EPROM_CFG9E, &Nt01Lp8556ShadowRegs::cfg9e},
    {NT01_LP8556_REG_EPROM_CFG9, &Nt01Lp8556ShadowRegs::cfg9},
    {NT01_LP8556_REG_EPROM_CFG0, &Nt01Lp8556ShadowRegs::cfg0},
    {NT01_LP8556_REG_EPROM_CFG1, &Nt01Lp8556ShadowRegs::cfg1},
    {NT01_LP8556_REG_EPROM_CFG2, &Nt01Lp8556ShadowRegs::cfg2},
    {NT01_LP8556_REG_EPROM_CFG3, &Nt01Lp8556ShadowRegs::cfg3},
    {NT01_LP8556_REG_EPROM_CFG5, &Nt01Lp8556ShadowRegs::cfg5},
};

struct Lp8556DiagSnap {
    uint8_t brt;
    uint8_t ctrl;
    uint8_t fault;
    uint8_t id;
    uint8_t cfg0;
    uint8_t cfg1;
    uint8_t cfg3;
    uint8_t savedCtrl;
    uint8_t ctrlKnown;
    uint8_t led, cfg9e, cfg2, cfg5, cfg9;
    Nt01Lp8556ShadowRegs boot;
    uint32_t restoreCount;
};

// Vote SE8 clocks and run one polled session under gHwLock, then release only
// newly added clock votes.
int lp8556LockedOp(bool isWrite, uint32_t level, uint8_t *outBrt, uint8_t *outCtrl,
                   Lp8556DiagSnap *outSnap = nullptr, bool forceRestore = false) {
    Window votes = {}, cbcrCommon = {}, cbcrSe = {}, pins = {}, se = {};
    if (!mapWindow(votes, NT01_GCC_BASE + 0x52000ULL, 0x1000ULL, true) ||
        !mapWindow(cbcrCommon, NT01_GCC_BASE + 0x23000ULL, 0x1000ULL, false) ||
        !mapWindow(cbcrSe, NT01_GCC_BASE + 0x17000ULL, 0x1000ULL, true) ||
        !mapWindow(pins, NT01_TLMM_BASE + NT01_I2C3_SDA_GPIO * 0x1000ULL, 0x2000ULL, false)) {
        unmapWindow(pins);
        unmapWindow(cbcrSe);
        unmapWindow(cbcrCommon);
        unmapWindow(votes);
        return -12;
    }

    // Configure SM8650 QUPv3 I2C HUB SE8 CMD_RCGR (+4) / CFG_RCGR (+8) to 19.2 MHz BI_TCXO.
    const uint32_t rcgOff = (NT01_GCC_I2CHUB_CBCR_SE8 & 0xfffu) + 4u;
    wr32(cbcrSe.va, rcgOff + 4u, 0u);
    wr32(cbcrSe.va, rcgOff, rd32(cbcrSe.va, rcgOff) | 1u);
    for (unsigned i = 0u; i < 1000u && (rd32(cbcrSe.va, rcgOff) & 1u); ++i) IODelay(5);

    nt01_gcc_vote_lock();
    const uint32_t v0Before = rd32(votes.va, NT01_GCC_I2CHUB_VOTE0_OFF & 0xfffu);
    const uint32_t v1Before = rd32(votes.va, NT01_GCC_I2CHUB_VOTE1_OFF & 0xfffu);
    if (v0Before == UINT32_MAX || v1Before == UINT32_MAX) {
        nt01_gcc_vote_unlock();
        unmapWindow(pins);
        unmapWindow(cbcrSe);
        unmapWindow(cbcrCommon);
        unmapWindow(votes);
        return -19;
    }
    const uint32_t add0 = NT01_GCC_I2CHUB_VOTE0_MASK & ~v0Before;
    const uint32_t add1 = NT01_GCC_I2CHUB_VOTE1_MASK & ~v1Before;
    if (add0) wr32(votes.va, NT01_GCC_I2CHUB_VOTE0_OFF & 0xfffu, v0Before | add0);
    if (add1) wr32(votes.va, NT01_GCC_I2CHUB_VOTE1_OFF & 0xfffu, v1Before | add1);
    nt01_gcc_vote_unlock();

    bool clocked = false;
    for (unsigned i = 0u; i < 25u; ++i) {
        const uint32_t sahb = rd32(cbcrCommon.va, NT01_GCC_I2CHUB_CBCR_SAHB & 0xfffu);
        const uint32_t core = rd32(cbcrCommon.va, NT01_GCC_I2CHUB_CBCR_CORE & 0xfffu);
        const uint32_t se8  = rd32(cbcrSe.va, NT01_GCC_I2CHUB_CBCR_SE8 & 0xfffu);
        const bool sahbOk = sahb != UINT32_MAX && (!(sahb >> 31) || (sahb & 2u));
        const bool coreOk = core != UINT32_MAX && !(core >> 31);
        const bool se8Ok  = se8  != UINT32_MAX && !(se8  >> 31);
        if (sahbOk && coreOk && se8Ok) {
            clocked = true;
            break;
        }
        IODelay(40);
    }

    int rc = -110;
    const uint32_t sdaCfg = rd32(pins.va, 0x0000u);
    const uint32_t sclCfg = rd32(pins.va, 0x1000u);
    uint32_t fw = 0u, ifDis = 0u, clk = 0u, scl = 0u;
    if (clocked) {
        if (sdaCfg == UINT32_MAX || sclCfg == UINT32_MAX ||
            ((sdaCfg >> 2) & 0xfu) == 0u || ((sclCfg >> 2) & 0xfu) == 0u) {
            rc = -16;
        } else if (!mapWindow(se, NT01_I2C3_BASE, 0x4000ULL, true)) {
            rc = -12;
        } else {
            fw = rd32(se.va, NT01_GENI_FW_REVISION);
            ifDis = rd32(se.va, NT01_GENI_IF_DISABLE);
            clk = rd32(se.va, NT01_GENI_CLK_CFG);
            scl = rd32(se.va, NT01_GENI_SCL_COUNTERS);
            if (((fw >> 8) & 0xffu) != NT01_GENI_PROTO_I2C) {
                nt01_backlight_stats[6] = static_cast<int32_t>(fw);
                rc = -95;
            } else {
                if ((ifDis & 1u) || !(clk & 1u) || !scl) {
                    // Cold-init SM8650 QUPv3 I2C HUB SE8 at 400 kHz when UEFI left it unconfigured.
                    if (ifDis & 1u) wr32(se.va, NT01_GENI_IF_DISABLE, 0u);
                    wr32(se.va, 0x28u, rd32(se.va, 0x28u) | 0x7fu);   // GENI_CGC_CTRL
                    wr32(se.va, 0xe30u, rd32(se.va, 0xe30u) | 0xfu);  // SE_DMA_GENERAL_CFG
                    wr32(se.va, 0x24u, 0x7fu);                        // GENI_OUTPUT_CTRL
                    wr32(se.va, 0x20u, 1u);                           // GENI_FORCE_DEFAULT_REG
                    wr32(se.va, 0xe18u, 0u);                          // SE_GSI_EVENT_EN
                    wr32(se.va, NT01_GENI_SE_IRQ_EN,
                         rd32(se.va, NT01_GENI_SE_IRQ_EN) & ~NT01_GENI_SE_M_IRQ_EN);
                    wr32(se.va, NT01_GENI_CLK_CFG, (2u << 4) | 1u);   // 0x21 (400 kHz hub)
                    wr32(se.va, NT01_GENI_SCL_COUNTERS, (7u << 20) | (10u << 10) | 24u); // 0x00702818
                    ifDis = rd32(se.va, NT01_GENI_IF_DISABLE);
                    clk = rd32(se.va, NT01_GENI_CLK_CFG);
                    scl = rd32(se.va, NT01_GENI_SCL_COUNTERS);
                }
                if ((ifDis & 1u) || !(clk & 1u) || !scl) {
                    nt01_backlight_stats[6] = static_cast<int32_t>(fw);
                    rc = -95;
                } else {
                    PolledBus bus = {};
                    if (!busPrepare(bus, se.va)) {
                        rc = -19;
                    } else if (!isWrite && outSnap != nullptr) {
                        if (busTransfer(bus, NT01_LP8556_REG_BRIGHTNESS, outSnap->brt, false) &&
                            busTransfer(bus, NT01_LP8556_REG_DEV_CTRL, outSnap->ctrl, false) &&
                            busTransfer(bus, NT01_LP8556_REG_FAULT, outSnap->fault, false) &&
                            busTransfer(bus, NT01_LP8556_REG_ID, outSnap->id, false) &&
                            busTransfer(bus, NT01_LP8556_REG_EPROM_CFG0, outSnap->cfg0, false) &&
                            busTransfer(bus, NT01_LP8556_REG_EPROM_CFG1, outSnap->cfg1, false) &&
                            busTransfer(bus, NT01_LP8556_REG_EPROM_CFG3, outSnap->cfg3, false) &&
                            busTransfer(bus, NT01_LP8556_REG_LED_EN, outSnap->led, false) &&
                            busTransfer(bus, NT01_LP8556_REG_EPROM_CFG9E, outSnap->cfg9e, false) &&
                            busTransfer(bus, NT01_LP8556_REG_EPROM_CFG2, outSnap->cfg2, false) &&
                            busTransfer(bus, NT01_LP8556_REG_EPROM_CFG5, outSnap->cfg5, false) &&
                            busTransfer(bus, NT01_LP8556_REG_EPROM_CFG9, outSnap->cfg9, false)) {
                            rc = 0;
                        } else {
                            rc = -6;
                        }
                    } else if (!isWrite) {
                        uint8_t brt = 0u, ctrl = 0u;
                        if (busTransfer(bus, NT01_LP8556_REG_BRIGHTNESS, brt, false) &&
                            busTransfer(bus, NT01_LP8556_REG_DEV_CTRL, ctrl, false)) {
                            gSavedDevCtrl = ctrl;
                            gDevCtrlKnown = true;
                            // busTransfer only updates the byte after a successful read.
                            gBootShadow = NT01_LP8556_BOOT_SHADOW;
                            for (const auto &reg : kWakeCfg)
                                (void)busTransfer(bus, reg.addr, gBootShadow.*reg.value, false);
                            (void)busTransfer(bus, NT01_LP8556_REG_LED_EN, gBootShadow.led_en, false);
                            if (outBrt) *outBrt = brt;
                            if (outCtrl) *outCtrl = ctrl;
                            rc = 0;
                        } else {
                            rc = -6;
                        }
                    } else {
                        if (!gDevCtrlKnown) {
                            uint8_t ctrl = 0u;
                            if (busTransfer(bus, NT01_LP8556_REG_DEV_CTRL, ctrl, false)) {
                                gSavedDevCtrl = ctrl;
                                gDevCtrlKnown = true;
                            }
                        }
                        const uint8_t prevCtrl = gSavedDevCtrl;
                        const bool needWakeRestore = level > 0u &&
                            (forceRestore || nt01_lp8556_needs_wake_restore(prevCtrl, level));
                        uint8_t brt8 = nt01_lp8556_level_to_8bit(level);
                        uint8_t ctrl = nt01_lp8556_dev_ctrl_for_level(prevCtrl, level);
                        bool ok = false;
                        if (level == 0u) {
                            ok = busTransfer(bus, NT01_LP8556_REG_BRIGHTNESS, brt8, true) &&
                                 busTransfer(bus, NT01_LP8556_REG_DEV_CTRL, ctrl, true);
                        } else if (needWakeRestore) {
                            ok = true;
                            for (const auto &reg : kWakeCfg) {
                                uint8_t value = gBootShadow.*reg.value;
                                if (!busTransfer(bus, reg.addr, value, true)) { ok = false; break; }
                            }
                            uint8_t led = gBootShadow.led_en;
                            ok = ok && busTransfer(bus, NT01_LP8556_REG_BRIGHTNESS, brt8, true) &&
                                 busTransfer(bus, NT01_LP8556_REG_DEV_CTRL, ctrl, true) &&
                                 busTransfer(bus, NT01_LP8556_REG_LED_EN, led, true);
                            if (ok) ++gWakeRestoreCount;
                        } else {
                            ok = busTransfer(bus, NT01_LP8556_REG_DEV_CTRL, ctrl, true) &&
                                 busTransfer(bus, NT01_LP8556_REG_BRIGHTNESS, brt8, true);
                        }
                        if (ok) {
                            gSavedDevCtrl = ctrl;
                            gDevCtrlKnown = true;
                            nt01_backlight_stats[2] = static_cast<int32_t>(nt01_lp8556_clamp(level));
                            rc = 0;
                        } else {
                            rc = -121;
                        }
                    }
                    busRelease(bus);
                }
            }
            unmapWindow(se);
        }
    }

    if (add0 || add1) {
        nt01_gcc_vote_lock();
        if (add1) wr32(votes.va, NT01_GCC_I2CHUB_VOTE1_OFF & 0xfffu,
                       rd32(votes.va, NT01_GCC_I2CHUB_VOTE1_OFF & 0xfffu) & ~add1);
        if (add0) wr32(votes.va, NT01_GCC_I2CHUB_VOTE0_OFF & 0xfffu,
                       rd32(votes.va, NT01_GCC_I2CHUB_VOTE0_OFF & 0xfffu) & ~add0);
        nt01_gcc_vote_unlock();
    }

    unmapWindow(pins);
    unmapWindow(cbcrSe);
    unmapWindow(cbcrCommon);
    unmapWindow(votes);
    if (!outSnap) nt01_backlight_stats[11] = rc;
    if (rc != 0) {
        IOLog("NT01 Backlight: op wr=%u rc=%d clk=%u sda=0x%x scl=0x%x fw=0x%x dis=0x%x cc=0x%x sc=0x%x\n",
              isWrite ? 1u : 0u, rc, clocked ? 1u : 0u, sdaCfg, sclCfg, fw, ifDis, clk, scl);
    }
    return rc;
}

int lp8556ReadDiag(Lp8556DiagSnap *outSnap) {
    if (!outSnap) return -22;
    memset(outSnap, 0, sizeof(*outSnap));
    if (!gHwLock) return -12;
    IOLockLock(gHwLock);
    outSnap->savedCtrl = gSavedDevCtrl;
    outSnap->ctrlKnown = gDevCtrlKnown ? 1u : 0u;
    outSnap->boot = gBootShadow;
    outSnap->restoreCount = gWakeRestoreCount;
    if (nt01_backlight_stats[0] < 2) {
        IOLockUnlock(gHwLock);
        return -19;
    }
    const int rc = lp8556LockedOp(false, 0u, nullptr, nullptr, outSnap);
    IOLockUnlock(gHwLock);
    return rc;
}

struct sysctl_oid gBacklightDiagOid;
int gBacklightDiagSysctlRegistered;

int backlightDiagSysctl(struct sysctl_oid *, void *, int, struct sysctl_req *req) {
    Lp8556DiagSnap snap = {};
    const int rdrc = lp8556ReadDiag(&snap);
    char buf[384];
    snprintf(buf, sizeof(buf),
             "st=%d rc=%d rdrc=%d reg=%02x/%02x/%02x/%02x cfg=%02x/%02x/%02x "
             "init=%04x saved=%02x/%u lvl=%d/%u blk=%u/%u/%u slp=%u/%u "
             "req=%d off=%d wake=%d ok=%d err=%d lerr=%x "
             "led=%02x ext=%02x/%02x/%02x/%02x boot=%02x/%02x/%02x/%02x/%02x rst=%u",
             static_cast<int>(nt01_backlight_stats[0]),
             static_cast<int>(nt01_backlight_stats[11]),
             rdrc,
             static_cast<unsigned>(snap.brt),
             static_cast<unsigned>(snap.ctrl),
             static_cast<unsigned>(snap.fault),
             static_cast<unsigned>(snap.id),
             static_cast<unsigned>(snap.cfg0),
             static_cast<unsigned>(snap.cfg1),
             static_cast<unsigned>(snap.cfg3),
             static_cast<unsigned>(nt01_backlight_stats[4]) & 0xffffu,
             static_cast<unsigned>(snap.savedCtrl),
             static_cast<unsigned>(snap.ctrlKnown),
             static_cast<int>(nt01_backlight_stats[2]),
             static_cast<unsigned>(__atomic_load_n(&gAwakeLevel, __ATOMIC_RELAXED)),
             __atomic_load_n(&gPanelBlanked, __ATOMIC_RELAXED) ? 1u : 0u,
             __atomic_load_n(&gBacklightPhysOff, __ATOMIC_RELAXED) ? 1u : 0u,
             static_cast<unsigned>(__atomic_load_n(&gWakeFramesRemaining, __ATOMIC_RELAXED)),
             __atomic_load_n(&native_legacy_panel_off, __ATOMIC_RELAXED) ? 1u : 0u,
             static_cast<unsigned>(__atomic_load_n(&nt01_display_sleep_state, __ATOMIC_RELAXED)),
             static_cast<int>(nt01_backlight_stats[1]),
             static_cast<int>(nt01_backlight_stats[7]),
             static_cast<int>(nt01_backlight_stats[9]),
             static_cast<int>(nt01_backlight_stats[8]),
             static_cast<int>(nt01_backlight_stats[5]),
             static_cast<unsigned>(nt01_backlight_stats[6]),
             static_cast<unsigned>(snap.led),
             static_cast<unsigned>(snap.cfg9e), static_cast<unsigned>(snap.cfg2),
             static_cast<unsigned>(snap.cfg5), static_cast<unsigned>(snap.cfg9),
             static_cast<unsigned>(snap.boot.cfg9e), static_cast<unsigned>(snap.boot.cfg2),
             static_cast<unsigned>(snap.boot.cfg5), static_cast<unsigned>(snap.boot.cfg9),
             static_cast<unsigned>(snap.boot.led_en), static_cast<unsigned>(snap.restoreCount));
    return SYSCTL_OUT(req, buf, strlen(buf) + 1u);
}

void registerBacklightDiagSysctl(void) {
    if (gBacklightDiagSysctlRegistered) return;
    gBacklightDiagSysctlRegistered = 1;
    gBacklightDiagOid.oid_parent = &sysctl__kern_children;
    gBacklightDiagOid.oid_number = OID_AUTO;
    gBacklightDiagOid.oid_kind = int(CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED | CTLFLAG_OID2);
    gBacklightDiagOid.oid_name = "nt01_backlight_diag";
    gBacklightDiagOid.oid_handler = backlightDiagSysctl;
    gBacklightDiagOid.oid_fmt = "A";
    gBacklightDiagOid.oid_descr = "NT01 LP8556 read-only backlight register snapshot";
    gBacklightDiagOid.oid_version = SYSCTL_OID_VERSION;
    sysctl_register_oid(&gBacklightDiagOid);
}

int lp8556ReadInitial(uint8_t *outBrt, uint8_t *outCtrl) {
    if (!gHwLock) return -12;
    IOLockLock(gHwLock);
    const int rc = lp8556LockedOp(false, 0u, outBrt, outCtrl);
    IOLockUnlock(gHwLock);
    return rc;
}

int lp8556SetHardware(uint32_t level, bool forceRestore = false) {
    if (!gHwLock) return -12;
    IOLockLock(gHwLock);
    const int rc = lp8556LockedOp(true, level, nullptr, nullptr, nullptr, forceRestore);
    IOLockUnlock(gHwLock);
    return rc;
}
}  // namespace

class Nt01Backlight;
static Nt01Backlight *volatile gInstance;

class Nt01Backlight : public IOService {
    OSDeclareDefaultStructors(Nt01Backlight)
    static inline const OSMetaClass *gAppleClass = nullptr;
    static inline bool gImpersonating = false;

    uint32_t level = NT01_LP8556_MAX_12BIT / 2u;
    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *request = nullptr;
    IOTimerEventSource *wakeTimer = nullptr;

    static void requestFired(OSObject *owner, IOTimerEventSource *) {
        Nt01Backlight *self = static_cast<Nt01Backlight *>(owner);
        if (!self) return;
        const uint64_t req = __atomic_exchange_n(&gRequest, 0ull, __ATOMIC_ACQUIRE);
        if (req >> 63) {
            const uint32_t goal = nt01_lp8556_clamp(static_cast<uint32_t>(req & 0xfffu));
            self->level = goal;
            if (goal > 0u) {
                __atomic_store_n(&gAwakeLevel, goal, __ATOMIC_RELEASE);
                nt01_backlight_stats[10] = static_cast<int32_t>(goal);
            }
            const bool blanked = __atomic_load_n(&gPanelBlanked, __ATOMIC_ACQUIRE);
            const bool physOff = __atomic_load_n(&gBacklightPhysOff, __ATOMIC_ACQUIRE) != 0u;
            if ((!blanked && !physOff) || goal == 0u) {
                (void)lp8556SetHardware(goal);
            }
        }
    }

    static void wakeTimerFired(OSObject *owner, IOTimerEventSource *) {
        Nt01Backlight *self = static_cast<Nt01Backlight *>(owner);
        if (!self) return;
        if (__atomic_load_n(&gPanelBlanked, __ATOMIC_ACQUIRE)) return;
        __atomic_store_n(&gWakeFramesRemaining, 0u, __ATOMIC_RELEASE);
        if (__atomic_exchange_n(&gBacklightPhysOff, 0u, __ATOMIC_ACQ_REL) != 0u) {
            const uint32_t awake = __atomic_load_n(&gAwakeLevel, __ATOMIC_ACQUIRE);
            (void)lp8556SetHardware(awake ? awake : NT01_LP8556_MAX_12BIT, true);
        }
    }

    bool impersonate() {
        const OSSymbol *name = OSSymbol::withCString("AppleARMBacklight");
        gAppleClass = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
        OSSafeReleaseNULL(name);
        if (!gAppleClass) return false;
#if __has_feature(ptrauth_calls)
        __atomic_store_n(&gImpersonating, true, __ATOMIC_RELEASE);
        return true;
#else
        return false;
#endif
    }

    void publishParams(uint32_t value) {
        OSDictionary *brightness = OSDictionary::withCapacity(3);
        OSDictionary *milliNits = OSDictionary::withCapacity(3);
        OSDictionary *params = OSDictionary::withCapacity(2);
        OSNumber *min = OSNumber::withNumber(0ULL, 32);
        OSNumber *max = OSNumber::withNumber(NT01_LP8556_MAX_12BIT, 32);
        OSNumber *cur = OSNumber::withNumber(value, 32);
        OSNumber *minMn = OSNumber::withNumber(kMinNits * 1000ULL, 32);
        OSNumber *maxMn = OSNumber::withNumber(kMaxNits * 1000ULL, 32);
        const uint64_t curMnVal = ((uint64_t)value * kMaxNits * 1000ULL) / NT01_LP8556_MAX_12BIT;
        OSNumber *curMn = OSNumber::withNumber(curMnVal, 32);
        if (brightness && milliNits && params && min && max && cur && minMn && maxMn && curMn) {
            brightness->setObject("min", min);
            brightness->setObject("max", max);
            brightness->setObject("value", cur);
            milliNits->setObject("min", minMn);
            milliNits->setObject("max", maxMn);
            milliNits->setObject("value", curMn);
            params->setObject("brightness", brightness);
            params->setObject("BrightnessMilliNits", milliNits);
            setProperty("IODisplayParameters", params);
        }
        OSSafeReleaseNULL(min);
        OSSafeReleaseNULL(max);
        OSSafeReleaseNULL(cur);
        OSSafeReleaseNULL(minMn);
        OSSafeReleaseNULL(maxMn);
        OSSafeReleaseNULL(curMn);
        OSSafeReleaseNULL(brightness);
        OSSafeReleaseNULL(milliNits);
        OSSafeReleaseNULL(params);
    }

public:
    bool startBacklight() {
        loop = IOWorkLoop::workLoop();
        request = IOTimerEventSource::timerEventSource(this, &Nt01Backlight::requestFired);
        wakeTimer = IOTimerEventSource::timerEventSource(this, &Nt01Backlight::wakeTimerFired);
        if (!loop || !request || !wakeTimer ||
            loop->addEventSource(request) || loop->addEventSource(wakeTimer)) return false;

        uint8_t initBrt = 0u, initCtrl = 0u;
        const int rc = lp8556ReadInitial(&initBrt, &initCtrl);
        if (rc != 0) {
            nt01_backlight_stats[0] = -2;
            IOLog("NT01 Backlight: LP8556 I2C HUB SE8 probe skipped/failed rc=%d\n", rc);
            return false;
        }
        nt01_backlight_stats[4] = static_cast<int32_t>(static_cast<uint32_t>(initBrt) | (static_cast<uint32_t>(initCtrl) << 8));
        // In PWM-only firmware boot, register 0x00 may read 0x00 or 0xFF while panel is lit via DCS PWM.
        const uint32_t initial = (initBrt > 0u) ? nt01_lp8556_8bit_to_level(initBrt) : NT01_LP8556_MAX_12BIT;
        level = initial;
        __atomic_store_n(&gAwakeLevel, initial, __ATOMIC_RELEASE);
        nt01_backlight_stats[3] = static_cast<int32_t>(initial);
        nt01_backlight_stats[10] = static_cast<int32_t>(initial);

        __atomic_store_n(&gInstance, this, __ATOMIC_RELEASE);
        nt01_backlight_stats[0] = 2;

        if (impersonate()) {
            setProperty("NativeSandboxGrantProcess", "WindowServer,corebrightnessd");
            setProperty("backlight-control", true);
            const uint8_t force = 1u;
            if (OSData *data = OSData::withBytes(&force, sizeof(force))) {
                setProperty("force-brightness-control", data);
                data->release();
            }
        }
        const int32_t table[3] = {static_cast<int32_t>(kMinNits << 16), static_cast<int32_t>(kMidNits << 16), static_cast<int32_t>(kMaxNits << 16)};
        if (OSData *marketing = OSData::withBytes(table, sizeof(table))) {
            setProperty("backlight-marketing-table", marketing);
            marketing->release();
        }
        if (OSData *lmax = OSData::withBytes(&table[2], sizeof(table[2]))) {
            setProperty("LmaxProduct", lmax);
            lmax->release();
        }
        if (OSNumber *lmin = OSNumber::withNumber(kMinNits, 32)) { setProperty("LminProduct", lmin); lmin->release(); }
        if (OSNumber *lmid = OSNumber::withNumber(kMidNits, 32)) { setProperty("LmidProduct", lmid); lmid->release(); }
        publishParams(level);
        registerService();
        nt01_backlight_stats[0] = gAppleClass ? 4 : 3;
        IOLog("NT01 Backlight: LP8556 @0x%02x ready (reg0=0x%02x reg1=0x%02x init=%u/4095)\n",
              NT01_LP8556_ADDR, initBrt, initCtrl, level);
        return true;
    }

    void scheduleWakeTimer(uint32_t delayUs) {
        if (wakeTimer) wakeTimer->setTimeoutUS(delayUs ? delayUs : 1u);
    }

    void cancelWakeTimer() {
        if (wakeTimer) wakeTimer->cancelTimeout();
    }

    void queueLevel(uint32_t goal) {
        const uint32_t clamped = nt01_lp8556_clamp(goal);
        nt01_backlight_stats[1] = nt01_backlight_stats[1] + 1;
        __atomic_store_n(&gRequest, (1ull << 63) | clamped, __ATOMIC_RELEASE);
        if (request) request->setTimeoutUS(1);
        publishParams(clamped);
    }

    IOReturn setProperties(OSObject *properties) override {
        OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
        if (!dict) return kIOReturnBadArgument;
        uint32_t goal = 0u;
        if (OSNumber *nits = OSDynamicCast(OSNumber, dict->getObject("brightness-nits"))) {
            goal = nt01_lp8556_from_nits(static_cast<int32_t>(nits->unsigned32BitValue()), kMaxNits);
        } else if (OSNumber *brt = OSDynamicCast(OSNumber, dict->getObject("brightness"))) {
            const int32_t req = static_cast<int32_t>(brt->unsigned32BitValue());
            goal = req <= 0 ? 0u : nt01_lp8556_clamp(static_cast<uint32_t>(req));
        } else {
            return kIOReturnSuccess;
        }
        queueLevel(goal);
        return kIOReturnSuccess;
    }
};

#if __has_feature(ptrauth_calls)
Nt01Backlight::MetaClass Nt01Backlight::gMetaClass;
const OSMetaClass * const Nt01Backlight::metaClass = &Nt01Backlight::gMetaClass;
const OSMetaClass * const Nt01Backlight::superClass = &IOService::gMetaClass;
Nt01Backlight::Nt01Backlight(const OSMetaClass *meta) : IOService(meta) {}
Nt01Backlight::~Nt01Backlight() {}
const OSMetaClass *Nt01Backlight::getMetaClass() const {
    return (__atomic_load_n(&gImpersonating, __ATOMIC_ACQUIRE) && gAppleClass) ? gAppleClass : &gMetaClass;
}
OSMetaClassConstructorInit(Nt01Backlight, IOService, )
OSDefineDefaultStructors(Nt01Backlight, IOService)
#else
OSDefineMetaClassAndStructors(Nt01Backlight, IOService)
#endif

extern "C" IOReturn qcom_dsi_backlight_set_level(int32_t level) {
    Nt01Backlight *self = __atomic_load_n(&gInstance, __ATOMIC_ACQUIRE);
    if (!self) return kIOReturnUnsupported;
    self->queueLevel(level <= 0 ? 0u : static_cast<uint32_t>(level));
    return kIOReturnSuccess;
}

extern "C" IOReturn sheng_backlight_set_level(int32_t level) {
    return qcom_dsi_backlight_set_level(level);
}

extern "C" IOReturn qcom_dsi_backlight_set_nits(int32_t nits_16_16) {
    Nt01Backlight *self = __atomic_load_n(&gInstance, __ATOMIC_ACQUIRE);
    if (!self) return kIOReturnUnsupported;
    self->queueLevel(nt01_lp8556_from_nits(nits_16_16, kMaxNits));
    return kIOReturnSuccess;
}

extern "C" void sheng_display_standby_notify(bool off) {
    Nt01Backlight *self = __atomic_load_n(&gInstance, __ATOMIC_ACQUIRE);
    if (!self) return;
    if (off) {
        __atomic_store_n(&gPanelBlanked, true, __ATOMIC_RELEASE);
        __atomic_store_n(&gWakeFramesRemaining, 0u, __ATOMIC_RELEASE);
        self->cancelWakeTimer();
        if (__atomic_exchange_n(&gBacklightPhysOff, 1u, __ATOMIC_ACQ_REL) == 0u) {
            nt01_backlight_stats[7] = nt01_backlight_stats[7] + 1;
            (void)lp8556SetHardware(0u);
        }
    } else {
        __atomic_store_n(&gPanelBlanked, false, __ATOMIC_RELEASE);
        if (__atomic_load_n(&gBacklightPhysOff, __ATOMIC_ACQUIRE) != 0u) {
            uint32_t expected = 0u;
            if (__atomic_compare_exchange_n(&gWakeFramesRemaining, &expected, 2u,
                                            false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
                nt01_backlight_stats[9] = nt01_backlight_stats[9] + 1;
                // Wait for 2 rotated frames to land in GOP DRAM, with a 500 ms fallback deadline.
                self->scheduleWakeTimer(500000u);
            }
        }
    }
}

extern "C" void nt01_backlight_on_frame_presented(void) {
    uint32_t rem = __atomic_load_n(&gWakeFramesRemaining, __ATOMIC_ACQUIRE);
    if (__builtin_expect(rem == 0u, 1)) return;
    if (__atomic_load_n(&gPanelBlanked, __ATOMIC_ACQUIRE)) return;
    while (rem > 0u) {
        if (__atomic_compare_exchange_n(&gWakeFramesRemaining, &rem, rem - 1u,
                                        false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
            if (rem == 1u) {
                if (Nt01Backlight *self = __atomic_load_n(&gInstance, __ATOMIC_ACQUIRE)) {
                    self->scheduleWakeTimer(1u);
                }
            }
            return;
        }
    }
}

extern "C" bool sheng_display_standby_mmio_ready(void) {
    return !__atomic_load_n(&gPanelBlanked, __ATOMIC_ACQUIRE);
}

extern "C" bool sheng_display_standby_wait_awake(void) {
    // Do NOT unblank early here; wake is completed after rotated frames land (or 350 ms fallback).
    return !__atomic_load_n(&gPanelBlanked, __ATOMIC_ACQUIRE);
}

extern "C" bool nt01_backlight_is_blanked(void) {
    return __atomic_load_n(&gPanelBlanked, __ATOMIC_ACQUIRE);
}

static void backlightWorker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "nt01-backlight");
    // Let NativeLegacyDisplay, IOSurface, and launchd start unblocked first.
    IOSleep(3500);
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        nt01_backlight_stats[0] = -5;
        thread_terminate(current_thread());
        return;
    }
    nt01_backlight_static_init();
    if (OSMetaClass::postModLoad(handle)) {
        nt01_backlight_stats[0] = -5;
        thread_terminate(current_thread());
        return;
    }
    nt01_backlight_stats[0] = 1;
    Nt01Backlight *bl = OSTypeAlloc(Nt01Backlight);
    if (!bl || !bl->init() || !bl->attach(IOService::getPlatform()) || !bl->startBacklight()) {
        OSSafeReleaseNULL(bl);
        if (nt01_backlight_stats[0] > 0) nt01_backlight_stats[0] = -3;
        thread_terminate(current_thread());
        return;
    }
    bl->release();
    thread_terminate(current_thread());
}

extern "C" void nt01_backlight_probe(void) {
    unsigned enabled = 0u;
    if (!PE_parse_boot_argn("backlight", &enabled, sizeof(enabled)) || enabled != 1u || nt01_backlight_stats[0]) {
        return;
    }
    if (!gHwLock) {
        gHwLock = IOLockAlloc();
        if (!gHwLock) {
            nt01_backlight_stats[0] = -1;
            return;
        }
    }
    registerBacklightDiagSysctl();
    nt01_backlight_stats[0] = 1;
    thread_t thread = nullptr;
    if (kernel_thread_start(backlightWorker, nullptr, &thread) == KERN_SUCCESS) {
        thread_deallocate(thread);
    } else {
        nt01_backlight_stats[0] = -4;
    }
}
