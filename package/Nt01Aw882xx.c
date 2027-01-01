/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#include "Nt01Aw882xx.h"

const uint8_t nt01_aw882xx_addrs[NT01_AW882XX_COUNT] = {
    NT01_AW882XX_ADDR0,
    NT01_AW882XX_ADDR1,
    NT01_AW882XX_ADDR2,
    NT01_AW882XX_ADDR3,
};

/* NT01 factory /vendor/firmware/aw882xx_acf.bin (AXON/ZTE magic 0x0a15f908, model "aw88261"):
 * 50 shared mode-0 (music) registers; the remaining 7 pairs are 0x03 (SYSINTM=0xffff),
 * 0x04 (SYSCTRL active bits from profile), and 5 per-amp profile values below (57 total). */
const Nt01AwRegPair nt01_aw_acf_common[NT01_AW_ACF_COMMON_COUNT] = {
    {0x09u, 0x626du},
    {0x0au, 0x0964u},
    {0x0bu, 0x2590u},
    {0x0cu, 0x1c64u},
    {0x0du, 0x005bu},
    {0x0eu, 0x4a9bu},
    {0x0fu, 0x5264u},
    {0x10u, 0x5008u},
    {0x11u, 0x1f20u},
    {0x12u, 0x002bu},
    {0x13u, 0x2102u},
    {0x14u, 0xc003u},
    {0x15u, 0x0643u},
    {0x16u, 0x000au},
    {0x30u, 0x460cu},
    {0x31u, 0xc989u},
    {0x32u, 0x3541u},
    {0x33u, 0x4db8u},
    {0x34u, 0xd6f9u},
    {0x35u, 0x7aceu},
    {0x36u, 0xec7cu},
    {0x37u, 0xf18cu},
    {0x38u, 0x0800u},
    {0x3au, 0x8884u},
    {0x3bu, 0x0666u},
    {0x3cu, 0x0ed2u},
    {0x3du, 0x0663u},
    {0x3eu, 0x01aeu},
    {0x3fu, 0x0505u},
    {0x40u, 0xffa0u},
    {0x51u, 0x00f3u},
    {0x52u, 0x3ee8u},
    {0x53u, 0x8005u},
    {0x54u, 0x1708u},
    {0x55u, 0x0202u},
    {0x56u, 0x3800u},
    {0x57u, 0x84c9u},
    {0x58u, 0x41d6u},
    {0x59u, 0x0000u},
    {0x5au, 0x0000u},
    {0x5bu, 0x01c0u},
    {0x5cu, 0x0049u},
    {0x60u, 0x0fcdu},
    {0x62u, 0x4a40u},
    {0x63u, 0x6077u},
    {0x64u, 0x0053u},
    {0x65u, 0x5ca1u},
    {0x66u, 0x40f9u},
    {0x67u, 0x508eu},
    {0x68u, 0x0048u}
};

static const Nt01AwRegPair kMode10CommonDelta[] = {
    {0x09u, 0x7380u},
    {0x0fu, 0x5064u},
    {0x57u, 0x8489u},
    {0x60u, 0x0f0du},
};
#define NT01_AW_MODE10_DELTA_COUNT 4u

static const Nt01AwAmpProfile kProfileMode0[NT01_AW882XX_COUNT] = {
    {0x3250u, 0x0011u, 0x35e8u, 0x3000u, 0x00f6u, 0x396cu, 0u},
    {0x3250u, 0x0011u, 0x35e8u, 0x3333u, 0x00f6u, 0x396cu, 3u},
    {0x3250u, 0x0011u, 0x39e8u, 0x3222u, 0x00f7u, 0x396cu, 2u},
    {0x3250u, 0x0011u, 0x39e8u, 0x3111u, 0x00f7u, 0x396cu, 1u}
};

static const Nt01AwAmpProfile kProfileMode10[NT01_AW882XX_COUNT] = {
    {0x32c0u, 0x008cu, 0x34e8u, 0x3000u, 0x00f6u, 0x396cu, 0u},
    {0x32c0u, 0x008cu, 0x34e8u, 0x3333u, 0x00f6u, 0x396cu, 3u},
    {0x32c0u, 0x008cu, 0x38e8u, 0x3222u, 0x00f7u, 0x396cu, 2u},
    {0x32c0u, 0x008cu, 0x38e8u, 0x3111u, 0x00f7u, 0x396cu, 1u}
};

static uint16_t commonValue(uint8_t reg, uint16_t base, unsigned scene)
{
    if (scene != NT01_AW_SCENE_ALT) return base;
    for (unsigned i = 0; i < NT01_AW_MODE10_DELTA_COUNT; ++i) {
        if (kMode10CommonDelta[i].reg == reg) return kMode10CommonDelta[i].val;
    }
    return base;
}

int nt01_aw882xx_init_table(Nt01Aw882xxDev devs[NT01_AW882XX_COUNT])
{
    if (!devs) return -1;
    for (unsigned i = 0; i < NT01_AW882XX_COUNT; ++i) {
        devs[i].addr = nt01_aw882xx_addrs[i];
        devs[i].channel = (uint8_t)i;
        devs[i].chip_id = 0u;
        devs[i].rx_port_id = NT01_AW_RX_PORT_ID;
        devs[i].rx_topo_id = NT01_AW_RX_TOPO_ID;
        devs[i].tx_port_id = NT01_AW_TX_PORT_ID;
        devs[i].tx_topo_id = NT01_AW_TX_TOPO_ID;
        devs[i].re_min = NT01_AW_RE_MIN;
        devs[i].re_max = NT01_AW_RE_MAX;
    }
    return 0;
}

int nt01_aw882xx_is_known_id(uint16_t id)
{
    switch (id) {
    case NT01_AW88261_ID:
    case NT01_AW88265_ID:
    case NT01_AW88266_ID:
    case NT01_AW2055_ID:
    case NT01_AW2071_ID:
    case NT01_AW88298_ID:
    case NT01_AW88394_ID:
        return 1;
    default:
        return 0;
    }
}

int nt01_aw882xx_re_valid(uint32_t re_mohm)
{
    return (re_mohm >= NT01_AW_RE_MIN && re_mohm <= NT01_AW_RE_MAX) ? 1 : 0;
}

uint16_t nt01_aw_pll_mask(uint16_t chip_id)
{
    if (chip_id == NT01_AW88394_ID) return 0x0011u; /* PLLS (bit0) | CLKS (bit4) on 0x2113 */
    return (uint16_t)(NT01_AW882XX_SYSST_PLLS | NT01_AW882XX_SYSST_CLKS); /* 0x0003 candidate on 0x1852 */
}

uint16_t nt01_aw_st_mask(uint16_t chip_id)
{
    if (chip_id == NT01_AW88394_ID) return 0x0311u; /* PLLS | CLKS | SWS | BSTS */
    return (uint16_t)(NT01_AW882XX_SYSST_PLLS | NT01_AW882XX_SYSST_CLKS | NT01_AW882XX_SYSST_SWS);
}

int nt01_aw_pll_locked(uint16_t chip_id, uint16_t sysst)
{
    const uint16_t mask = nt01_aw_pll_mask(chip_id);
    /* 0x2113: SYSST bit 5 (NOCLKS) overrides the positive lock bits. */
    return (sysst & mask) == mask && !(chip_id == NT01_AW88394_ID && (sysst & 0x0020u));
}

const Nt01AwAmpProfile *nt01_aw_amp_profile(unsigned amp_idx, unsigned scene)
{
    if (amp_idx >= NT01_AW882XX_COUNT) return 0;
    return (scene == NT01_AW_SCENE_ALT) ? &kProfileMode10[amp_idx] : &kProfileMode0[amp_idx];
}

int nt01_aw882xx_init_amp(const Nt01AwIo *io, unsigned amp_idx, uint16_t chip_id, unsigned scene)
{
    if (!io || !io->read16 || !io->write16 || !io->sleep_ms || amp_idx >= NT01_AW882XX_COUNT) return -1;
    const Nt01AwAmpProfile *p = nt01_aw_amp_profile(amp_idx, scene);
    const uint8_t addr = nt01_aw882xx_addrs[amp_idx];
    uint16_t id = 0;
    if (io->read16(io->ctx, addr, NT01_AW882XX_REG_ID, &id) != 0) return -2;

    /* Soft reset via ID register command 0x55aa. 0x73=0x1d40 is specific to PID 0x2113. */
    if (io->write16(io->ctx, addr, NT01_AW882XX_REG_ID, 0x55aau) != 0) return -4;
    io->sleep_ms(io->ctx, 2);
    if (chip_id == NT01_AW88394_ID) {
        if (io->write16(io->ctx, addr, 0x73u, 0x1d40u) != 0) return -5;
        io->sleep_ms(io->ctx, 3);
    }

    /* Keep PWDN + AMPPD + HMUTE + ULS_HMUTE asserted throughout profile configuration. */
    const uint16_t idle = (uint16_t)(p->reg04 | NT01_AW882XX_SYSCTRL_PWDN | NT01_AW882XX_SYSCTRL_AMPPD |
                                     NT01_AW882XX_SYSCTRL_HMUTE | NT01_AW882XX_SYSCTRL_ULS_HMUTE);
    if (io->write16(io->ctx, addr, NT01_AW882XX_REG_SYSCTRL, idle) != 0) return -6;

    if (io->write16(io->ctx, addr, NT01_AW882XX_REG_SYSINTM, 0xffffu) != 0) return -7;
    if (io->write16(io->ctx, addr, NT01_AW882XX_REG_SYSCTRL2, p->reg05) != 0) return -7;
    if (io->write16(io->ctx, addr, NT01_AW882XX_REG_I2SCTRL1, p->reg06) != 0) return -7;
    if (io->write16(io->ctx, addr, NT01_AW882XX_REG_I2SCTRL2, p->reg07) != 0) return -7;
    if (io->write16(io->ctx, addr, NT01_AW882XX_REG_I2SCTRL3,
                    (uint16_t)(p->reg08 & ~NT01_AW_I2S3_STREAM_EN)) != 0) return -7;
    if (io->write16(io->ctx, addr, 0x61u, p->reg61) != 0) return -7;

    for (unsigned i = 0; i < NT01_AW_ACF_COMMON_COUNT; ++i) {
        const uint8_t reg = nt01_aw_acf_common[i].reg;
        const uint16_t val = commonValue(reg, nt01_aw_acf_common[i].val, scene);
        if (io->write16(io->ctx, addr, reg, val) != 0) return -8;
    }
    return 0;
}

int nt01_aw882xx_power_up_amp(const Nt01AwIo *io, unsigned amp_idx, uint16_t chip_id,
                              uint16_t *sysst_out, int *pll_ok_out)
{
    if (!io || !io->read16 || !io->write16 || !io->sleep_ms || amp_idx >= NT01_AW882XX_COUNT) return -1;
    const Nt01AwAmpProfile *p = nt01_aw_amp_profile(amp_idx, NT01_AW_SCENE_MUSIC);
    const uint8_t addr = nt01_aw882xx_addrs[amp_idx];
    const uint16_t base = (uint16_t)(p->reg04 & ~(NT01_AW882XX_SYSCTRL_PWDN | NT01_AW882XX_SYSCTRL_AMPPD |
                                                  NT01_AW882XX_SYSCTRL_HMUTE | NT01_AW882XX_SYSCTRL_ULS_HMUTE));
    uint16_t st = 0;
    uint16_t tmp = 0;

    if (io->write16(io->ctx, addr, NT01_AW882XX_REG_I2SCTRL3,
                    (uint16_t)(p->reg08 | NT01_AW_I2S3_STREAM_EN)) != 0) return -2;

    uint16_t ctrl = (uint16_t)(base | NT01_AW882XX_SYSCTRL_AMPPD | NT01_AW882XX_SYSCTRL_HMUTE |
                               NT01_AW882XX_SYSCTRL_ULS_HMUTE);
    if (io->write16(io->ctx, addr, NT01_AW882XX_REG_SYSCTRL, ctrl) != 0) return -3;
    io->sleep_ms(io->ctx, 2);

    int pllOk = 0;
    for (unsigned i = 0; i < 15u; ++i) {
        if (io->read16(io->ctx, addr, NT01_AW882XX_REG_SYSST, &tmp) == 0) {
            st = tmp;
            if (nt01_aw_pll_locked(chip_id, st)) { pllOk = 1; break; }
        }
        io->sleep_ms(io->ctx, 2);
    }

    if (sysst_out) *sysst_out = st;
    if (pll_ok_out) *pll_ok_out = 0;
    if (!pllOk) return NT01_AW_ERR_PLL_UNLOCKED; /* AMPPD + both mutes still set */

    ctrl = (uint16_t)(ctrl & ~NT01_AW882XX_SYSCTRL_AMPPD);
    if (io->write16(io->ctx, addr, NT01_AW882XX_REG_SYSCTRL, ctrl) != 0) return -4;
    io->sleep_ms(io->ctx, 2);

    const uint16_t stMask = nt01_aw_st_mask(chip_id);
    for (unsigned i = 0; i < 10u; ++i) {
        const int rc = io->read16(io->ctx, addr, NT01_AW882XX_REG_SYSST, &tmp);
        pllOk = rc == 0 && nt01_aw_pll_locked(chip_id, tmp);
        if (rc == 0) st = tmp;
        if (pllOk && (st & stMask) == stMask) break;
        io->sleep_ms(io->ctx, 2);
    }

    if (sysst_out) *sysst_out = st;
    if (pll_ok_out) *pll_ok_out = pllOk;
    if (!pllOk) {
        /* Clocks were lost (or became unreadable) during power-up. Never unmute. */
        (void)io->write16(io->ctx, addr, NT01_AW882XX_REG_SYSCTRL,
                          (uint16_t)(ctrl | NT01_AW882XX_SYSCTRL_AMPPD));
        return NT01_AW_ERR_PLL_UNLOCKED;
    }
    if (io->write16(io->ctx, addr, NT01_AW882XX_REG_SYSCTRL, base) != 0) return -5;
    return 0;
}

int nt01_aw882xx_power_down_amp(const Nt01AwIo *io, unsigned amp_idx)
{
    if (!io || !io->write16 || !io->sleep_ms || amp_idx >= NT01_AW882XX_COUNT) return -1;
    const Nt01AwAmpProfile *p = nt01_aw_amp_profile(amp_idx, NT01_AW_SCENE_MUSIC);
    const uint8_t addr = nt01_aw882xx_addrs[amp_idx];
    const uint16_t base = (uint16_t)(p->reg04 & ~(NT01_AW882XX_SYSCTRL_PWDN | NT01_AW882XX_SYSCTRL_AMPPD |
                                                  NT01_AW882XX_SYSCTRL_HMUTE | NT01_AW882XX_SYSCTRL_ULS_HMUTE));
    uint16_t ctrl = (uint16_t)(base | NT01_AW882XX_SYSCTRL_HMUTE | NT01_AW882XX_SYSCTRL_ULS_HMUTE);
    if (io->write16(io->ctx, addr, NT01_AW882XX_REG_SYSCTRL, ctrl) != 0) return -2;
    io->sleep_ms(io->ctx, 5);

    ctrl = (uint16_t)(ctrl | NT01_AW882XX_SYSCTRL_AMPPD);
    if (io->write16(io->ctx, addr, NT01_AW882XX_REG_SYSCTRL, ctrl) != 0) return -3;
    io->sleep_ms(io->ctx, 2);

    if (io->write16(io->ctx, addr, NT01_AW882XX_REG_I2SCTRL3,
                    (uint16_t)(p->reg08 & ~NT01_AW_I2S3_STREAM_EN)) != 0) return -4;
    io->sleep_ms(io->ctx, 1);

    const uint16_t idle = (uint16_t)(base | NT01_AW882XX_SYSCTRL_PWDN | NT01_AW882XX_SYSCTRL_AMPPD |
                                     NT01_AW882XX_SYSCTRL_HMUTE | NT01_AW882XX_SYSCTRL_ULS_HMUTE);
    if (io->write16(io->ctx, addr, NT01_AW882XX_REG_SYSCTRL, idle) != 0) return -5;
    io->sleep_ms(io->ctx, 1);
    return 0;
}

int nt01_aw882xx_read_status(const Nt01AwIo *io, uint8_t addr, uint16_t *sysst, uint16_t *sysint)
{
    if (!io || !io->read16) return -1;
    if (sysst && io->read16(io->ctx, addr, NT01_AW882XX_REG_SYSST, sysst) != 0) return -2;
    if (sysint && io->read16(io->ctx, addr, NT01_AW882XX_REG_SYSINT, sysint) != 0) return -3;
    return 0;
}
