/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Awinic AW882xx quad SmartPA descriptor, NT01 factory ACF profile tables, and
 * AudioReach routing constants for NT01.
 * Measured on NT01 I2C0 (0x0098c000, QUP I2C Hub SE3, SPI 467): 0x34, 0x35, 0x36, 0x37.
 */
#ifndef NT01_AW882XX_H
#define NT01_AW882XX_H

#include <stdint.h>
#include "Nt01Hardware.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NT01_AW882XX_REG_ID          0x00u
#define NT01_AW882XX_REG_SYSST       0x01u
#define NT01_AW882XX_REG_SYSINT      0x02u
#define NT01_AW882XX_REG_SYSINTM     0x03u
#define NT01_AW882XX_REG_SYSCTRL     0x04u
#define NT01_AW882XX_REG_SYSCTRL2    0x05u
#define NT01_AW882XX_REG_I2SCTRL1    0x06u
#define NT01_AW882XX_REG_I2SCTRL2    0x07u
#define NT01_AW882XX_REG_I2SCTRL3    0x08u

/* SYSST status bits (0x1852 family layout; 0x2113 uses shifted CLKS/BSTS bits). */
#define NT01_AW882XX_SYSST_PLLS      (1u << 0)
#define NT01_AW882XX_SYSST_CLKS      (1u << 1)
#define NT01_AW882XX_SYSST_SWS       (1u << 8)

/* SYSCTRL (0x04) control bits. */
#define NT01_AW882XX_SYSCTRL_PWDN    0x0001u
#define NT01_AW882XX_SYSCTRL_AMPPD   0x0002u
#define NT01_AW882XX_SYSCTRL_HMUTE   0x0100u
#define NT01_AW882XX_SYSCTRL_ULS_HMUTE 0x4000u
#define NT01_AW882XX_SYSCTRL_ACTIVE  0x3250u
#define NT01_AW882XX_SYSCTRL_IDLE    (NT01_AW882XX_SYSCTRL_ACTIVE | NT01_AW882XX_SYSCTRL_PWDN | \
                                      NT01_AW882XX_SYSCTRL_AMPPD | NT01_AW882XX_SYSCTRL_HMUTE | \
                                      NT01_AW882XX_SYSCTRL_ULS_HMUTE)
#define NT01_AW_I2S3_STREAM_EN       0x0040u

/* Known AW882xx chip IDs reported in register 0x00 (includes stock dlkm monitor PIDs). */
#define NT01_AW88261_ID              0x1852u
#define NT01_AW88265_ID              0x2032u
#define NT01_AW88266_ID              0x2052u
#define NT01_AW2055_ID               0x2055u
#define NT01_AW2071_ID               0x2071u
#define NT01_AW88298_ID              0x2072u
#define NT01_AW88394_ID              0x2113u

#define NT01_AW_ACF_COMMON_COUNT     50u
#define NT01_AW_ACF_PAIRS            57u
#define NT01_AW_SCENE_MUSIC          0u
#define NT01_AW_SCENE_ALT            10u

typedef struct {
    uint8_t addr;
    uint8_t channel;
    uint16_t chip_id;
    uint32_t rx_port_id;
    uint32_t rx_topo_id;
    uint32_t tx_port_id;
    uint32_t tx_topo_id;
    uint32_t re_min;
    uint32_t re_max;
} Nt01Aw882xxDev;

typedef struct {
    uint8_t reg;
    uint16_t val;
} Nt01AwRegPair;

/* Per-amp ACF fields (the 6 address-specific registers plus decoded TDM slot). */
typedef struct {
    uint16_t reg04;
    uint16_t reg05;
    uint16_t reg06;
    uint16_t reg07;
    uint16_t reg08;
    uint16_t reg61;
    uint8_t tdm_slot;
} Nt01AwAmpProfile;

/* Callback-driven I2C/sleep transport so state sequences are host-testable with a mock bus. */
typedef struct {
    void *ctx;
    int (*read16)(void *ctx, uint8_t addr, uint8_t reg, uint16_t *out);
    int (*write16)(void *ctx, uint8_t addr, uint8_t reg, uint16_t val);
    void (*sleep_ms)(void *ctx, uint32_t ms);
} Nt01AwIo;

extern const uint8_t nt01_aw882xx_addrs[NT01_AW882XX_COUNT];
extern const Nt01AwRegPair nt01_aw_acf_common[NT01_AW_ACF_COMMON_COUNT];

int nt01_aw882xx_init_table(Nt01Aw882xxDev devs[NT01_AW882XX_COUNT]);
int nt01_aw882xx_is_known_id(uint16_t id);
int nt01_aw882xx_re_valid(uint32_t re_mohm);
uint16_t nt01_aw_pll_mask(uint16_t chip_id);
uint16_t nt01_aw_st_mask(uint16_t chip_id);
int nt01_aw_pll_locked(uint16_t chip_id, uint16_t sysst);
const Nt01AwAmpProfile *nt01_aw_amp_profile(unsigned amp_idx, unsigned scene);

/* Writes soft-reset + 57-pair NT01 factory ACF profile in muted/powered-down state. */
int nt01_aw882xx_init_amp(const Nt01AwIo *io, unsigned amp_idx, uint16_t chip_id, unsigned scene);
/* Requires running TDM BCLK/WS. On unconfirmed PLL lock, keep both mutes set. */
#define NT01_AW_ERR_PLL_UNLOCKED    (-6)
int nt01_aw882xx_power_up_amp(const Nt01AwIo *io, unsigned amp_idx, uint16_t chip_id,
                              uint16_t *sysst_out, int *pll_ok_out);
int nt01_aw882xx_power_down_amp(const Nt01AwIo *io, unsigned amp_idx);
int nt01_aw882xx_read_status(const Nt01AwIo *io, uint8_t addr, uint16_t *sysst, uint16_t *sysint);

#ifdef __cplusplus
}
#endif

#endif  /* NT01_AW882XX_H */
