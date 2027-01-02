/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* TI LP8556 LED backlight register definitions and pure helpers for NT01.
 * Measured on live NT01 QUPv3 I2C HUB SE8 (0x009a0000, GPIO 206/207):
 *   ti,lp8556 @ 0x2c, panel bl-max-level = 0xfff (4095), bl_ctrl_dcs PWM -> LP8556.
 * TI LP8556 register map:
 *   0x00 BRIGHTNESS CTRL: 8-bit I2C brightness value (0x00..0xFF)
 *   0x01 DEVICE CTRL:     bit 0 = BL_CTL (1=ON, 0=OFF),
 *                         bits 2:1 = BRT_MODE (00=PWM, 01=PWM+shaper, 10=I2C, 11=PWM*I2C),
 *                         bit 7 = FAST (skip EPROM load when leaving standby)
 * Never write brightness MSB into 0x01: doing so corrupts BL_CTL and BRT_MODE.
 */
#ifndef NT01_LP8556_H
#define NT01_LP8556_H

#include <stdint.h>
#include "Nt01Hardware.h"

#define NT01_LP8556_REG_BRIGHTNESS   0x00u  /* 8-bit brightness register (0x00..0xff) */
#define NT01_LP8556_REG_DEV_CTRL     0x01u  /* DEVICE CTRL: bit 0 BL_CTL, bits 2:1 BRT_MODE */
#define NT01_LP8556_REG_FAULT        0x02u  /* FAULT status register (read-only) */
#define NT01_LP8556_REG_ID           0x03u  /* IDENT register (read-only) */
#define NT01_LP8556_REG_LED_EN       0x16u
#define NT01_LP8556_REG_EPROM_CFG9E  0x9eu
#define NT01_LP8556_REG_EPROM_CFG0   0xa0u
#define NT01_LP8556_REG_EPROM_CFG1   0xa1u
#define NT01_LP8556_REG_EPROM_CFG2   0xa2u
#define NT01_LP8556_REG_EPROM_CFG3   0xa3u
#define NT01_LP8556_REG_EPROM_CFG5   0xa5u
#define NT01_LP8556_REG_EPROM_CFG9   0xa9u
#define NT01_LP8556_MAX_12BIT        NT01_BACKLIGHT_MAX_LEVEL
#define NT01_LP8556_DEV_BL_CTL       0x01u
#define NT01_LP8556_DEV_BRT_MASK     0x06u
#define NT01_LP8556_DEV_BRT_PWM      0x00u
#define NT01_LP8556_DEV_BRT_REG      0x04u
#define NT01_LP8556_DEV_BRT_COMBINED 0x06u
#define NT01_LP8556_DEV_FAST         0x80u

typedef struct {
    uint8_t cfg9e, cfg9, cfg0, cfg1, cfg2, cfg3, cfg5, led_en;
} Nt01Lp8556ShadowRegs;

/* NT01 DisplayDxe defaults plus the live boot CFG3. */
#define NT01_LP8556_BOOT_SHADOW {0x22u, 0x80u, 0xffu, 0x4fu, 0x28u, 0x02u, 0x04u, 0x1fu}

static inline uint16_t nt01_lp8556_clamp(uint32_t level) {
    return level > NT01_LP8556_MAX_12BIT ? (uint16_t)NT01_LP8556_MAX_12BIT : (uint16_t)level;
}

static inline uint8_t nt01_lp8556_level_to_8bit(uint32_t level) {
    const uint16_t clamped = nt01_lp8556_clamp(level);
    if (clamped == 0u) return 0u;
    const uint32_t v = ((uint32_t)clamped * 255u + (NT01_LP8556_MAX_12BIT / 2u)) / NT01_LP8556_MAX_12BIT;
    return v == 0u ? 1u : (uint8_t)(v > 255u ? 255u : v);
}

static inline uint16_t nt01_lp8556_8bit_to_level(uint8_t brt8) {
    if (brt8 == 0u) return 0u;
    const uint32_t v = ((uint32_t)brt8 * NT01_LP8556_MAX_12BIT + 127u) / 255u;
    return nt01_lp8556_clamp(v);
}

static inline int nt01_lp8556_needs_wake_restore(uint8_t prev_ctrl, uint32_t level) {
    return level > 0u && (prev_ctrl & NT01_LP8556_DEV_BL_CTL) == 0u;
}

/* Keep FAST set to prevent EPROM reload and preserve config bits [6:3].
 * If firmware left BRT_MODE in PWM-only (00) or PWM+shaper (01), upgrade to
 * combined PWM*I2C (11) when level > 0 so the panel's existing DCS PWM stays active
 * while register 0x00 scales brightness cleanly from 1..255. */
static inline uint8_t nt01_lp8556_dev_ctrl_for_level(uint8_t saved_ctrl, uint32_t level) {
    const uint8_t fast_ctrl = (uint8_t)(saved_ctrl | NT01_LP8556_DEV_FAST);
    if (level == 0u) {
        return (uint8_t)(fast_ctrl & (uint8_t)~NT01_LP8556_DEV_BL_CTL);
    }
    if ((saved_ctrl & NT01_LP8556_DEV_BRT_REG) == 0u) {
        return (uint8_t)((fast_ctrl & (uint8_t)~0x07u) | NT01_LP8556_DEV_BRT_COMBINED | NT01_LP8556_DEV_BL_CTL);
    }
    return (uint8_t)(fast_ctrl | NT01_LP8556_DEV_BL_CTL);
}

/* Convert signed 16.16 nits (0..500 nits) to logical 12-bit code (0..4095). */
static inline uint16_t nt01_lp8556_from_nits(int32_t fixed_nits, uint32_t max_nits) {
    if (fixed_nits <= 0 || max_nits == 0u) return 0u;
    const uint64_t scale = (uint64_t)max_nits << 16u;
    if ((uint64_t)(uint32_t)fixed_nits >= scale) return (uint16_t)NT01_LP8556_MAX_12BIT;
    const uint64_t code = ((uint64_t)(uint32_t)fixed_nits * NT01_LP8556_MAX_12BIT + scale / 2u) / scale;
    return code == 0u ? 1u : nt01_lp8556_clamp((uint32_t)code);
}

#endif  /* NT01_LP8556_H */
