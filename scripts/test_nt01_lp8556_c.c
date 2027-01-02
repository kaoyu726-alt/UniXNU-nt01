/* SPDX-License-Identifier: BSD-2-Clause-Patent */
#ifdef NDEBUG
#error "NT01 LP8556 host tests require active assertions"
#endif
#include <assert.h>
#include <stdio.h>
#include "Nt01Lp8556.h"

_Static_assert(NT01_LP8556_REG_BRIGHTNESS == 0x00u && NT01_LP8556_REG_DEV_CTRL == 0x01u &&
               NT01_LP8556_REG_FAULT == 0x02u && NT01_LP8556_REG_ID == 0x03u, "LP8556 control");
_Static_assert(NT01_LP8556_REG_LED_EN == 0x16u && NT01_LP8556_REG_EPROM_CFG9E == 0x9eu &&
               NT01_LP8556_REG_EPROM_CFG0 == 0xa0u && NT01_LP8556_REG_EPROM_CFG1 == 0xa1u &&
               NT01_LP8556_REG_EPROM_CFG2 == 0xa2u && NT01_LP8556_REG_EPROM_CFG3 == 0xa3u &&
               NT01_LP8556_REG_EPROM_CFG5 == 0xa5u && NT01_LP8556_REG_EPROM_CFG9 == 0xa9u,
               "NT01 LP8556 shadow register offsets");
_Static_assert(NT01_LP8556_DEV_FAST == 0x80u && NT01_LP8556_DEV_BL_CTL == 0x01u &&
               NT01_LP8556_DEV_BRT_MASK == 0x06u && NT01_LP8556_DEV_BRT_PWM == 0x00u &&
               NT01_LP8556_DEV_BRT_REG == 0x04u && NT01_LP8556_DEV_BRT_COMBINED == 0x06u &&
               NT01_LP8556_MAX_12BIT == 4095u, "LP8556 bit fields and range");
_Static_assert(sizeof(Nt01Lp8556ShadowRegs) == 8u, "one byte per shadowed register");

int main(void)
{
    const Nt01Lp8556ShadowRegs boot = NT01_LP8556_BOOT_SHADOW;
    assert(boot.cfg9e == 0x22u && boot.cfg9 == 0x80u && boot.cfg0 == 0xffu && boot.cfg1 == 0x4fu);
    assert(boot.cfg2 == 0x28u && boot.cfg3 == 0x02u && boot.cfg5 == 0x04u && boot.led_en == 0x1fu);
    assert(nt01_lp8556_dev_ctrl_for_level(0x01u, 0u) == 0x80u);
    assert(nt01_lp8556_dev_ctrl_for_level(0x01u, 2048u) == 0x87u);
    assert(nt01_lp8556_dev_ctrl_for_level(0x07u, 0u) == 0x86u);
    assert(nt01_lp8556_dev_ctrl_for_level(0x86u, 1638u) == 0x87u);
    assert(nt01_lp8556_dev_ctrl_for_level(0x81u, 0u) == 0x80u);
    assert(nt01_lp8556_dev_ctrl_for_level(0x81u, 2048u) == 0x87u);
    assert(nt01_lp8556_dev_ctrl_for_level(0x85u, 2048u) == 0x85u);
    assert(nt01_lp8556_dev_ctrl_for_level(0x87u, 0u) == 0x86u);
    assert(nt01_lp8556_dev_ctrl_for_level(0x07u, 1638u) == 0x87u);
    for (unsigned ctrl = 0u; ctrl < 256u; ++ctrl) {
        const uint8_t prev = (uint8_t)ctrl;
        const uint8_t off = nt01_lp8556_dev_ctrl_for_level(prev, 0u);
        const uint8_t on = nt01_lp8556_dev_ctrl_for_level(prev, 1u);
        assert(off == ((ctrl | 0x80u) & ~1u));
        assert((on & 0xf9u) == ((ctrl & 0x78u) | 0x81u));
        assert((on & 0x06u) == ((ctrl & 0x04u) ? (ctrl & 0x06u) : 0x06u));
        assert(!nt01_lp8556_needs_wake_restore(prev, 0u));
        assert(nt01_lp8556_needs_wake_restore(prev, 1u) == ((ctrl & 1u) == 0u));
    }
    puts("PASS LP8556: all 256 control bytes, wake detection, and firmware shadow defaults");
    return 0;
}
