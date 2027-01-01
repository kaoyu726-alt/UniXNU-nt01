/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Host-compiled functional tests for NT01 M1 pure-C audio/PMIC logic:
 * AW882xx ACF tables & init/power-up/power-down sequencing (mock I2C), AudioReach GPR
 * packet builders & parser (byte-level layout and <=480B GLINK send cap), GENI I2C
 * 16-bit write state machine, and SDAM EDL reason bit math. Runs in CI static-check.
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "Nt01GeniI2c.h"
#include "Nt01Aw882xx.h"
#include "Nt01AudioReach.h"
#include "Nt01BootResetCore.h"

#define NT01_SEND_LIMIT 480u  /* NT01_ADSP_MAX_MESSAGE in Nt01Adsp.h */

static uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8u) | ((uint32_t)p[2] << 16u) | ((uint32_t)p[3] << 24u);
}
static void put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8u); p[2] = (uint8_t)(v >> 16u); p[3] = (uint8_t)(v >> 24u);
}

typedef struct {
    uint8_t is_write, addr, reg;
    uint16_t val;
} Call;

enum ClockFault { kClockOk, kNoClock, kLoseClockAfterAmpEnable, kFailReadAfterAmpEnable };
static struct {
    enum ClockFault clockFault;
    uint16_t id[4];
    uint16_t regs[4][256];
    uint16_t sysstSim[4];
    int present[4];
    Call log[4096];
    int nlog;
    int maxWriteHook;
} bus;

static int ampIndex(uint8_t addr) {
    for (int i = 0; i < 4; ++i) if (nt01_aw882xx_addrs[i] == addr) return i;
    return -1;
}

static int mockRead16(void *ctx, uint8_t addr, uint8_t reg, uint16_t *out) {
    (void)ctx;
    int i = ampIndex(addr);
    if (i < 0 || !bus.present[i]) return -2;
    assert(bus.nlog < (int)(sizeof(bus.log) / sizeof(bus.log[0])));
    bus.log[bus.nlog++] = (Call){0, addr, reg, 0};
    if (reg == NT01_AW882XX_REG_ID) {
        *out = bus.id[i];
        return 0;
    }
    if (reg == NT01_AW882XX_REG_SYSST) {
        const int ampEnabled = !(bus.regs[i][NT01_AW882XX_REG_SYSCTRL] & NT01_AW882XX_SYSCTRL_AMPPD);
        if (bus.clockFault == kFailReadAfterAmpEnable && ampEnabled) return -3;
        if (bus.clockFault == kNoClock || (bus.clockFault == kLoseClockAfterAmpEnable && ampEnabled)) {
            *out = 0x0020u;  /* 0x2113 NOCLKS */
            return 0;
        }
        *out = bus.sysstSim[i];
        return 0;
    }
    *out = bus.regs[i][reg];
    return 0;
}

static int mockWrite16(void *ctx, uint8_t addr, uint8_t reg, uint16_t val) {
    (void)ctx;
    int i = ampIndex(addr);
    if (i < 0 || !bus.present[i]) return -2;
    assert(bus.nlog < (int)(sizeof(bus.log) / sizeof(bus.log[0])));
    bus.log[bus.nlog++] = (Call){1, addr, reg, val};
    bus.regs[i][reg] = val;
    if (reg == NT01_AW882XX_REG_SYSCTRL && !(val & NT01_AW882XX_SYSCTRL_PWDN)) {
        /* Once PWDN clears (TDM BCLK assumed running), simulate PLL/steady-state lock. */
        bus.sysstSim[i] = (uint16_t)(nt01_aw_pll_mask(bus.id[i]) | nt01_aw_st_mask(bus.id[i]) | 0x0200u);
    } else if (reg == NT01_AW882XX_REG_SYSCTRL && (val & NT01_AW882XX_SYSCTRL_PWDN)) {
        bus.sysstSim[i] = 0u;
    }
    return 0;
}

static void mockSleep(void *ctx, uint32_t ms) { (void)ctx; (void)ms; }

static const Nt01AwIo kMockIo = {NULL, mockRead16, mockWrite16, mockSleep};

static void testAwTablesAndSequences(void) {
    Nt01Aw882xxDev devs[4];
    assert(nt01_aw882xx_init_table(devs) == 0);
    assert(devs[0].addr == 0x34 && devs[3].addr == 0x37);
    assert(nt01_aw882xx_is_known_id(0x1852));
    assert(nt01_aw882xx_is_known_id(0x2113));
    assert(nt01_aw882xx_is_known_id(0x2055));
    assert(nt01_aw882xx_is_known_id(0x2071));
    assert(!nt01_aw882xx_is_known_id(0x0000) && !nt01_aw882xx_is_known_id(0xffff));
    assert(nt01_aw882xx_re_valid(4000) && !nt01_aw882xx_re_valid(3000));

    const uint16_t expectR7[4] = {0x3000u, 0x3333u, 0x3222u, 0x3111u};
    const uint8_t expectSlot[4] = {0u, 3u, 2u, 1u};
    for (unsigned i = 0u; i < 4u; ++i) {
        const Nt01AwAmpProfile *p0 = nt01_aw_amp_profile(i, 0u);
        const Nt01AwAmpProfile *p10 = nt01_aw_amp_profile(i, 10u);
        assert(p0 && p10);
        assert(p0->reg07 == expectR7[i] && p0->tdm_slot == expectSlot[i]);
        assert(p0->reg05 == 0x0011u && p10->reg05 == 0x008cu);
        assert(p0->reg61 == 0x396cu && p10->reg61 == 0x396cu);
        assert(p10->reg07 == p0->reg07 && p10->tdm_slot == p0->tdm_slot);
        assert(p10->reg06 == (uint16_t)(i < 2u ? 0x34e8u : 0x38e8u));
    }
    assert(nt01_aw_amp_profile(4u, 0u) == NULL);

    memset(&bus, 0, sizeof(bus));
    for (int i = 0; i < 4; ++i) { bus.present[i] = 1; bus.id[i] = (i == 3) ? 0x2113u : 0x1852u; }
    const Nt01AwIo *io = &kMockIo;

    for (unsigned i = 0u; i < 4u; ++i) {
        bus.nlog = 0;
        assert(nt01_aw882xx_init_amp(io, i, bus.id[i], 0u) == 0);
        uint8_t seen[256] = {0};
        int distinct = 0;
        int lastSysctrlIdle = 0;
        for (int c = 0; c < bus.nlog; ++c) {
            const Call *cl = &bus.log[c];
            if (!cl->is_write) continue;
            if (cl->reg == NT01_AW882XX_REG_SYSCTRL) {
                /* Must stay powered down & muted during entire ACF config. */
                assert((cl->val & NT01_AW882XX_SYSCTRL_PWDN) != 0u);
                assert((cl->val & NT01_AW882XX_SYSCTRL_AMPPD) != 0u);
                assert((cl->val & NT01_AW882XX_SYSCTRL_HMUTE) != 0u);
                lastSysctrlIdle = 1;
            } else if (cl->reg == NT01_AW882XX_REG_I2SCTRL3) {
                assert((cl->val & NT01_AW_I2S3_STREAM_EN) == 0u);
            }
            if (cl->reg != NT01_AW882XX_REG_ID && cl->reg != 0x73u && !seen[cl->reg]) {
                seen[cl->reg] = 1u;
                distinct++;
            }
        }
        assert(lastSysctrlIdle == 1);
        assert(distinct == 57);  /* exact 57 ACF register pairs written, none omitted */
        assert(bus.regs[i][NT01_AW882XX_REG_SYSINTM] == 0xffffu);
        assert(bus.regs[i][0x73u] == (i == 3u ? 0x1d40u : 0x0000u));
        assert(bus.regs[i][NT01_AW882XX_REG_SYSCTRL2] == 0x0011u);
        assert(bus.regs[i][NT01_AW882XX_REG_I2SCTRL2] == expectR7[i]);
        assert(bus.regs[i][0x61u] == 0x396cu);

        /* Mode 10 deltas apply cleanly */
        assert(nt01_aw882xx_init_amp(io, i, bus.id[i], 10u) == 0);
        assert(bus.regs[i][NT01_AW882XX_REG_SYSCTRL2] == 0x008cu);
        assert(bus.regs[i][0x09u] == 0x7380u);
        assert(bus.regs[i][0x0fu] == 0x5064u);
        assert(bus.regs[i][0x57u] == 0x8489u);
        assert(bus.regs[i][0x60u] == 0x0f0du);
        assert(bus.regs[i][NT01_AW882XX_REG_I2SCTRL2] == expectR7[i]);

        /* Power-up and power-down ordering */
        bus.nlog = 0;
        uint16_t st = 0u;
        int pllOk = 0;
        assert(nt01_aw882xx_power_up_amp(io, i, bus.id[i], &st, &pllOk) == 0);
        assert(pllOk == 1 && (st & nt01_aw_pll_mask(bus.id[i])) == nt01_aw_pll_mask(bus.id[i]));
        int sawStreamEn = 0, sawAmppdCleared = 0;
        for (int c = 0; c < bus.nlog; ++c) {
            const Call *cl = &bus.log[c];
            if (!cl->is_write) continue;
            if (cl->reg == NT01_AW882XX_REG_I2SCTRL3 && (cl->val & NT01_AW_I2S3_STREAM_EN)) sawStreamEn = 1;
            if (sawStreamEn && cl->reg == NT01_AW882XX_REG_SYSCTRL && !(cl->val & NT01_AW882XX_SYSCTRL_AMPPD)) {
                sawAmppdCleared = 1;
            }
        }
        assert(sawStreamEn && sawAmppdCleared);
        assert(bus.regs[i][NT01_AW882XX_REG_SYSCTRL] == 0x3250u);

        bus.nlog = 0;
        assert(nt01_aw882xx_power_down_amp(io, i) == 0);
        /* First SYSCTRL write in power-down must assert HMUTE; final SYSCTRL is full IDLE. */
        int firstCtrlSeen = 0;
        for (int c = 0; c < bus.nlog; ++c) {
            const Call *cl = &bus.log[c];
            if (cl->is_write && cl->reg == NT01_AW882XX_REG_SYSCTRL && !firstCtrlSeen) {
                firstCtrlSeen = 1;
                assert((cl->val & NT01_AW882XX_SYSCTRL_HMUTE) != 0u);
            }
        }
        assert(firstCtrlSeen);
        assert(bus.regs[i][NT01_AW882XX_REG_SYSCTRL] == NT01_AW882XX_SYSCTRL_IDLE);
        assert((bus.regs[i][NT01_AW882XX_REG_I2SCTRL3] & NT01_AW_I2S3_STREAM_EN) == 0u);
    }
    assert(nt01_aw882xx_init_amp(NULL, 0u, 0x1852u, 0u) == -1);
    assert(nt01_aw882xx_init_amp(io, 4u, 0x1852u, 0u) == -1);
}

static void testAwMuteWithoutPll(void) {
    const uint16_t mutes = NT01_AW882XX_SYSCTRL_HMUTE | NT01_AW882XX_SYSCTRL_ULS_HMUTE;
    assert(nt01_aw_pll_locked(NT01_AW88394_ID, 0x0311u));
    assert(!nt01_aw_pll_locked(NT01_AW88394_ID, 0x0020u));
    assert(!nt01_aw_pll_locked(NT01_AW88394_ID, 0x0331u)); /* NOCLKS overrides PLLS|CLKS */
    for (int fault = kNoClock; fault <= kFailReadAfterAmpEnable; ++fault) {
        memset(&bus, 0, sizeof(bus));
        bus.present[0] = 1;
        bus.id[0] = NT01_AW88394_ID;
        assert(nt01_aw882xx_init_amp(&kMockIo, 0u, bus.id[0], 0u) == 0);
        bus.clockFault = (enum ClockFault)fault;
        bus.nlog = 0;
        uint16_t st = 0u;
        int pllOk = 1;
        assert(nt01_aw882xx_power_up_amp(&kMockIo, 0u, bus.id[0], &st, &pllOk) == NT01_AW_ERR_PLL_UNLOCKED);
        assert(pllOk == 0);
        if (fault != kFailReadAfterAmpEnable) assert(st == 0x0020u);
        for (int n = 0; n < bus.nlog; ++n) {
            const Call *c = &bus.log[n];
            if (!c->is_write || c->reg != NT01_AW882XX_REG_SYSCTRL) continue;
            assert((c->val & mutes) == mutes);
            if (fault == kNoClock) assert((c->val & NT01_AW882XX_SYSCTRL_AMPPD) != 0u);
        }
        assert((bus.regs[0][NT01_AW882XX_REG_SYSCTRL] & (mutes | NT01_AW882XX_SYSCTRL_AMPPD)) ==
               (mutes | NT01_AW882XX_SYSCTRL_AMPPD));
    }
}

static void assertGprHeader(const uint8_t *b, uint32_t len, uint32_t dstPort, uint32_t opcode) {
    assert(len >= 24u && len <= NT01_SEND_LIMIT);
    const uint32_t w0 = le32(b);
    assert((w0 & 0xffu) == 0x60u);  /* version=0, header_words=6 */
    assert((w0 >> 8u) == len);
    assert(b[4] == 2u && b[5] == 3u);  /* dst=ADSP(2), src=APPS(3) */
    assert(le32(b + 8u) == NT01_AR_PORT);
    assert(le32(b + 12u) == dstPort);
    assert(le32(b + 20u) == opcode);
}

static uint32_t testPacket(uint8_t *buf, uint32_t len, uint32_t dstPort, uint32_t opcode) {
    assert(len != 0u);
    assertGprHeader(buf, len, dstPort, opcode);
    return len;
}

static void testAudioReachPackets(void) {
    uint8_t b[600];
    assert(testPacket(b, nt01_ar_spf_query(b, sizeof(b), 11u), 1u, NT01_GPR_OP_APM_GET_SPF_STATE) == 24u);

    assert(testPacket(b, nt01_ar_open_speaker_device(b, sizeof(b), 12u), 1u, NT01_AR_OP_GRAPH_OPEN) > 24u);
    /* Interface SET_CFG has only TDM_INTF (28-byte body rounded to 32). */
    assert(testPacket(b, nt01_ar_config_speaker_interface(
               b, sizeof(b), 13u, NT01_AR_TDM_DEFAULT_SYNC_MODE, NT01_AR_TDM_DEFAULT_DATA_DELAY), 1u, NT01_AR_OP_SET_CFG) == 88u);
    assert(le32(b + 16u) == 13u && le32(b + 36u) == 48u);
    assert(le32(b + 40u) == NT01_AR_IID_SPEAKER_TDM && le32(b + 44u) == 0x0800101Bu);
    assert(le32(b + 48u) == 32u && le32(b + 52u) == 0u);
    const uint8_t *p = b + 56u;
    assert(le32(p) == 0u && le32(p + 4u) == 0u);   /* main LPAIF, Primary TDM */
    assert(le32(p + 8u) == 0x00010001u);           /* internal sync, ctrl_data_out_enable */
    assert(le32(p + 12u) == 0x0fu);                /* slot mask */
    assert(le32(p + 16u) == 0x00200004u);          /* 4 slots x 32 bits */
    assert(le32(p + 20u) == 0u);                   /* short sync, no inversion */
    assert(le32(p + 24u) == 0u && le32(p + 28u) == 0u); /* no delay, reserved/pad zero */
    for (uint16_t sync = 0; sync <= 1u; ++sync) {
        for (uint16_t delay = 0; delay <= 1u; ++delay) {
            assert(testPacket(b, nt01_ar_config_speaker_interface(b, sizeof(b), 113u, sync, delay),
                              1u, NT01_AR_OP_SET_CFG) == 88u);
            assert(le32(p + 4u) == 0u && le32(p + 20u) == sync && le32(p + 24u) == delay);
        }
    }
    assert(nt01_ar_config_speaker_interface(b, sizeof(b), 113u, 2u, 0u) == 0u);
    assert(nt01_ar_config_speaker_interface(b, sizeof(b), 113u, 0u, 2u) == 0u);

    /* A separate token and exactly one parameter make this ACK lane-specific. */
    assert(testPacket(b, nt01_ar_config_speaker_lane(b, sizeof(b), 113u, NT01_AR_TDM_DEFAULT_LANE_MASK), 1u, NT01_AR_OP_SET_CFG) == 64u);
    assert(le32(b + 16u) == 113u && le32(b + 36u) == 24u);
    assert(le32(b + 40u) == NT01_AR_IID_SPEAKER_TDM && le32(b + 44u) == 0x0800106Au);
    assert(le32(b + 48u) == 8u && le32(b + 52u) == 0u);
    assert(le32(b + 56u) == 2u && le32(b + 60u) == 0u); /* mask, reserved and pad */
    assert(nt01_ar_config_speaker_lane(b, sizeof(b), 113u, 1u) == 64u);
    assert(le32(b + 56u) == 1u && le32(b + 60u) == 0u);
    assert(nt01_ar_config_speaker_lane(b, sizeof(b), 113u, 0u) == 0u);
    assert(nt01_ar_config_speaker_lane(b, sizeof(b), 113u, 3u) == 0u);
    assert(nt01_ar_config_speaker_lane(b, 63u, 113u, 2u) == 0u);

    /* The tail keeps clock, media, frame and power, in order and without lane. */
    const uint32_t tailLen = testPacket(b, nt01_ar_config_speaker_device(b, sizeof(b), 114u), 1u, NT01_AR_OP_SET_CFG);
    assert(tailLen == 152u && le32(b + 16u) == 114u && le32(b + 36u) == tailLen - 40u);
    const uint32_t tailOffsets[] = {40u, 72u, 104u, 128u};
    const uint32_t tailIds[] = {0x0800113Cu, 0x08001017u, 0x08001018u, 0x08001176u};
    const uint32_t tailSizes[] = {16u, 16u, 8u, 8u};
    for (unsigned n = 0; n < 4u; ++n) {
        const uint8_t *header = b + tailOffsets[n];
        assert(le32(header) == NT01_AR_IID_SPEAKER_TDM && le32(header + 4u) == tailIds[n]);
        assert(le32(header + 8u) == tailSizes[n] && le32(header + 12u) == 0u);
    }
    assert(le32(b + 56u) == 0u && le32(b + 60u) == 6144000u && le32(b + 64u) == 0u && le32(b + 68u) == 0u);
    assert(le32(b + 88u) == 48000u && le32(b + 92u) == 0x00040020u && le32(b + 96u) == 1u);
    assert(le32(b + 120u) == 1u && le32(b + 144u) == 0u);

    assert(testPacket(b, nt01_ar_open_playback_stream(b, sizeof(b), 14u), 1u, NT01_AR_OP_GRAPH_OPEN) > 100u);
    assert(testPacket(b, nt01_ar_config_playback_stream(b, sizeof(b), 15u), 1u, NT01_AR_OP_SET_CFG) > 100u);
    assert(testPacket(b, nt01_ar_config_playback_shmem(b, sizeof(b), 16u), 0x6001u, NT01_AR_OP_SET_CFG) > 40u);
    assert(testPacket(b, nt01_ar_graph_cmd(b, sizeof(b), 17u, NT01_AR_OP_GRAPH_START, NT01_AR_SG_PLAY),
                     1u, NT01_AR_OP_GRAPH_START) > 40u);
    assert(testPacket(b, nt01_ar_map(b, sizeof(b), 18u, 0x190000000ULL, 131072u), 1u, NT01_AR_OP_MEM_MAP) == 60u);
    assert(testPacket(b, nt01_ar_unmap(b, sizeof(b), 19u, 0x55u), 1u, NT01_AR_OP_MEM_UNMAP) == 44u);
    uint32_t wlen = testPacket(b, nt01_ar_write(b, sizeof(b), 480u, 0x190000000ULL, 0x77u, 7680u),
                               0x6001u, NT01_AR_OP_WRITE);
    assert(wlen == 68u);
    assert(le32(b + 24u) == 0x90000000u && le32(b + 28u) == 1u);  /* dspAddr lo/hi */
    assert(le32(b + 32u) == 0x77u && le32(b + 36u) == 7680u);

    /* Capacity protection: tiny buffer must return 0 and not overflow */
    uint8_t tiny[32];
    memset(tiny, 0xa5, sizeof(tiny));
    assert(nt01_ar_open_playback_stream(tiny, 20u, 99u) == 0);
    for (unsigned i = 20u; i < sizeof(tiny); ++i) assert(tiny[i] == 0xa5u);

    /* Parser round-trip on synthetic replies */
    Nt01ArAnswer a;
    uint8_t r[128];
    /* SPF state */
    put32(r, (0u | (6u << 4u) | ((24u + 4u) << 8u)));
    put32(r + 4u, 3u | (2u << 8u));
    put32(r + 8u, 1u); put32(r + 12u, NT01_AR_PORT); put32(r + 16u, 42u);
    put32(r + 20u, NT01_GPR_OP_APM_SPF_STATE); put32(r + 24u, 1u);
    assert(nt01_ar_parse(r, 28u, &a) == Nt01ArFrameworkState && a.status == 1u && a.token == 42u);

    /* MEM_MAP_DONE */
    put32(r, (0u | (6u << 4u) | ((24u + 4u) << 8u)));
    put32(r + 20u, NT01_AR_OP_MEM_MAP_DONE); put32(r + 24u, 0x1234u);
    assert(nt01_ar_parse(r, 28u, &a) == Nt01ArMapped && a.handle == 0x1234u);

    /* WRITE_DONE */
    put32(r, (0u | (6u << 4u) | ((24u + 16u) << 8u)));
    put32(r + 20u, NT01_AR_OP_WRITE_DONE);
    put32(r + 24u, 0x90001000u); put32(r + 28u, 1u); put32(r + 32u, 0x77u); put32(r + 36u, 0u);
    assert(nt01_ar_parse(r, 40u, &a) == Nt01ArWriteDone);
    assert(a.address == 0x190001000ULL && a.handle == 0x77u && a.status == 0u);

    /* BASIC_RESULT with status error */
    put32(r, (0u | (6u << 4u) | ((24u + 8u) << 8u)));
    put32(r + 20u, NT01_GPR_OP_BASIC_RESULT);
    put32(r + 24u, NT01_AR_OP_GRAPH_OPEN); put32(r + 28u, 0xdeadbeefu);
    assert(nt01_ar_parse(r, 32u, &a) == Nt01ArBasicResult);
    assert(a.result_opcode == NT01_AR_OP_GRAPH_OPEN && a.status == 0xdeadbeefu);

    /* Malformed inputs rejected safely */
    assert(nt01_ar_parse(r, 10u, &a) == Nt01ArBad);
    put32(r + 20u, NT01_GPR_OP_BASIC_RESULT);
    put32(r, 0x11u | (32u << 8u));  /* version=1 invalid */
    assert(nt01_ar_parse(r, 32u, &a) == Nt01ArBad);
    put32(r, (0u | (6u << 4u) | (64u << 8u)));  /* size > length */
    assert(nt01_ar_parse(r, 32u, &a) == Nt01ArBad);
}

static uint32_t geniMockRegs[0x1000u / 4u];
static uint32_t mockRd(void *ctx, uint32_t reg) { (void)ctx; return geniMockRegs[reg / 4u]; }
static void mockWr(void *ctx, uint32_t reg, uint32_t val) {
    (void)ctx;
    geniMockRegs[reg / 4u] = val;
    if (reg == NT01_GENI_M_IRQ_CLEAR) geniMockRegs[NT01_GENI_M_IRQ_STATUS / 4u] &= ~val;
}

static void testGeniI2c16(void) {
    memset(geniMockRegs, 0, sizeof(geniMockRegs));
    geniMockRegs[NT01_GENI_FW_REVISION / 4u] = (3u << 8u);
    geniMockRegs[NT01_GENI_CLK_CFG / 4u] = 1u;
    geniMockRegs[NT01_GENI_SCL_COUNTERS / 4u] = 0x00702818u;
    geniMockRegs[NT01_GENI_IF_DISABLE / 4u] = 0u;

    Nt01GeniI2c g;
    Nt01GeniIo io = {mockRd, mockWr, NULL};
    assert(nt01_geni_i2c_prepare(&g, &io, 0x34u, NULL) == 0);
    assert(geniMockRegs[NT01_GENI_SE_IRQ_EN / 4u] & NT01_GENI_SE_M_IRQ_EN);

    /* 16-bit big-endian write of 0x1234 to register 0x05 -> FIFO word 0x00341205 */
    assert(nt01_geni_i2c_start_write16(&g, 0x05u, 0x1234u) == 0);
    assert(g.phase == Nt01GeniTxWait && geniMockRegs[NT01_GENI_TX_LEN / 4u] == 3u);
    assert(nt01_geni_i2c_event(&g, NT01_GENI_M_TX_WATERMARK) == Nt01GeniPending);
    assert(geniMockRegs[NT01_GENI_TX_FIFO / 4u] == 0x00341205u);
    assert(nt01_geni_i2c_event(&g, NT01_GENI_M_CMD_DONE) == Nt01GeniDone);
    assert(g.phase == Nt01GeniIdle);

    /* Read 2 bytes (0x18, 0x52 -> chip id 0x1852) */
    assert(nt01_geni_i2c_start_read_n(&g, 0x00u, 2u) == 0);
    (void)nt01_geni_i2c_event(&g, NT01_GENI_M_TX_WATERMARK);
    (void)nt01_geni_i2c_event(&g, NT01_GENI_M_CMD_DONE);
    assert(g.phase == Nt01GeniReadDone);
    geniMockRegs[NT01_GENI_RX_FIFO_STATUS / 4u] = 1u;
    geniMockRegs[NT01_GENI_RX_FIFO / 4u] = 0x18u | (0x52u << 8u);
    assert(nt01_geni_i2c_event(&g, NT01_GENI_M_CMD_DONE) == Nt01GeniDone);
    const uint16_t assembled = (uint16_t)(((uint16_t)(g.rx & 0xffu) << 8u) | ((g.rx >> 8u) & 0xffu));
    assert(assembled == 0x1852u);

    /* Reset recovers stuck state to idle */
    g.phase = Nt01GeniAborting;
    assert(nt01_geni_i2c_busy(&g));
    nt01_geni_i2c_reset_state(&g);
    assert(!nt01_geni_i2c_busy(&g));
}

static void testEdlReasonMath(void) {
    /* PMK8550 SDAM 0x071 byte 0x48 bits 7:1, EDL reason = 3 -> (before & 1) | 0x06 */
    for (unsigned before = 0u; before < 256u; ++before) {
        const uint8_t viaCore = (uint8_t)((before & ~NT01_BR_REBOOT_MASK) |
                                          ((uint8_t)NT01_PMIC_REBOOT_EDL << NT01_BR_REBOOT_SHIFT));
        assert(viaCore == (uint8_t)((before & 1u) | 0x06u));
        assert((viaCore & 0x01u) == (before & 0x01u));
        assert(NT01_PMIC_REBOOT_EDL != NT01_PMIC_REBOOT_BOOTLOADER);
    }
}

int main(void) {
    testAwTablesAndSequences();
    testAwMuteWithoutPll();
    testAudioReachPackets();
    testGeniI2c16();
    testEdlReasonMath();
    printf("test_nt01_audio_c: ALL PASS (ACF/mute, Primary TDM packets, GENI write16, EDL math)\n");
    return 0;
}
