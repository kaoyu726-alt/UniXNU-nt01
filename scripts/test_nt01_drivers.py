#!/usr/bin/env python3
"""Offline unit tests for NT01 hardware constants, driver logic, and 26C5035r ABI fixtures."""
from __future__ import annotations

import importlib.util
import json
import re
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
PKG = REPO / 'package'
SCRIPTS = REPO / 'scripts'
EXPECTED_KC_SHA256 = 'd1003b5143ffd88439b4d45b6017f587171cfe6855660bed05370a2ea5db9fe9'


def parse_defines(path: Path) -> dict[str, int]:
    out: dict[str, int] = {}
    pat = re.compile(r'^#define\s+(NT01_[A-Z0-9_]+)\s+(0x[0-9a-fA-F]+|\d+)[uUlL]*\b')
    for line in path.read_text(encoding='utf-8').splitlines():
        m = pat.match(line.strip())
        if m:
            out[m.group(1)] = int(m.group(2), 0)
    return out


class TestNt01Drivers(unittest.TestCase):
    def test_hardware_constants_match_live_measurements(self) -> None:
        defs = parse_defines(PKG / 'Nt01Hardware.h')
        self.assertEqual(defs['NT01_SOC_ID'], 577)
        self.assertEqual(defs['NT01_TLMM_BASE'], 0x0f100000)
        self.assertEqual(defs['NT01_TLMM_SIZE'], 0x00300000)
        self.assertEqual(defs['NT01_GMU_BASE'], 0x03d69000)
        self.assertEqual(defs['NT01_EPSS_DOMAIN_COUNT'], 4)
        self.assertEqual(defs['NT01_EPSS_DOMAIN0_BASE'], 0x17d91000)
        self.assertEqual(defs['NT01_EPSS_DOMAIN1_BASE'], 0x17d92000)
        self.assertEqual(defs['NT01_EPSS_DOMAIN2_BASE'], 0x17d93000)
        self.assertEqual(defs['NT01_EPSS_DOMAIN3_BASE'], 0x17d94000)
        self.assertEqual(defs['NT01_EPSS_D0_CORES'], 2)
        self.assertEqual(defs['NT01_EPSS_D1_CORES'], 2)
        self.assertEqual(defs['NT01_EPSS_D2_CORES'], 1)
        self.assertEqual(defs['NT01_EPSS_D3_CORES'], 3)
        self.assertEqual(defs['NT01_TSENS0_TM_BASE'], 0x0c228000)
        self.assertEqual(defs['NT01_TSENS1_TM_BASE'], 0x0c229000)
        self.assertEqual(defs['NT01_TSENS2_TM_BASE'], 0x0c22a000)
        self.assertEqual(defs['NT01_RPMH_RSC_DRV2_BASE'], 0x17a20000)
        self.assertEqual(defs['NT01_DRAM_HIGH_C_BASE'], 0x8c0000000)
        self.assertEqual(defs['NT01_DRAM_HIGH_C_SIZE'], 0x140000000)
        self.assertEqual(defs['NT01_PMIC_SDAM_PPID'], 0x071)
        self.assertEqual(defs['NT01_PMIC_REBOOT_CELL'], 0x48)
        self.assertEqual(defs['NT01_PANEL_WIDTH'], 1800)
        self.assertEqual(defs['NT01_PANEL_HEIGHT'], 2880)
        self.assertEqual(defs['NT01_LP8556_ADDR'], 0x2c)
        self.assertEqual(defs['NT01_AW882XX_ADDR0'], 0x34)
        self.assertEqual(defs['NT01_AW882XX_ADDR3'], 0x37)
        self.assertNotIn('NT01_TOUCH_RESET_GPIO', defs)
        self.assertEqual(defs['NT01_TOUCH_IRQ_GPIO'], 162)
        self.assertEqual(defs['NT01_TOUCH_SPI_MAX_HZ'], 9600000)
        self.assertEqual(defs['NT01_TOUCH_ABS_X_MAX'], 18000)
        self.assertEqual(defs['NT01_TOUCH_ABS_Y_MAX'], 28800)
        self.assertEqual(defs['NT01_TOUCH_FW_SIZE'], 245760)
        self.assertEqual(defs['NT01_DWC3_SPI'], 133)
        self.assertEqual(defs['NT01_DWC3_SMMU_SID'], 0x40)
        self.assertEqual(defs['NT01_PM8550B_EUSB2_PPID'], 0x7fd)
        self.assertEqual(defs['NT01_WLAN_VENDOR_ID'], 0x17cb)
        self.assertEqual(defs['NT01_WLAN_DEVICE_ID'], 0x1107)
        self.assertEqual(defs['NT01_BATTERY_CAPACITY_MAH'], 10100)

    def test_sm8650_thermal_policy_and_boot_reset_headers(self) -> None:
        policy = (PKG / 'Nt01PowerPolicy.h').read_text(encoding='utf-8')
        self.assertIn('if (core <= 1u) return 0;', policy)
        self.assertIn('if (core <= 4u) return 3;', policy)
        self.assertIn('if (core <= 6u) return 1;', policy)
        self.assertIn('if (core == 7u) return 2;', policy)
        thermal = (PKG / 'Nt01Thermal.h').read_text(encoding='utf-8')
        self.assertIn('NT01_TG_CPU_D3', thermal)
        self.assertIn('NT01_TG_GPU', thermal)
        self.assertIn('NT01_TG_DDR', thermal)
        reset_hdr = (PKG / 'Nt01BootResetCore.h').read_text(encoding='utf-8')
        self.assertIn('NT01_PMIC_SDAM_PPID', reset_hdr)
        self.assertIn('NT01_PSCI_SYSTEM_OFF', reset_hdr)
        self.assertIn('NT01_PSCI_SYSTEM_RESET', reset_hdr)
        boot_pol = (PKG / 'Nt01BootPolicy.c').read_text(encoding='utf-8')
        self.assertIn('PE_builtin_boot_args[]', boot_pol)
        self.assertIn('timebase-user=1', boot_pol)
        self.assertIn('validation_disables=0x11040', boot_pol)

    def test_board_toml_performance_and_dual_boot_settings(self) -> None:
        import tomllib
        board = tomllib.loads((REPO / 'board.toml').read_text(encoding='utf-8'))
        adt = board['payload']['adt']
        self.assertEqual(adt['owned_memory_size'], '0x180000000')
        self.assertEqual(adt['owned_memory_excluded_ranges'], 64)
        self.assertEqual(adt['owned_memory_outside_ranges'], 64)
        self.assertTrue(adt['loader_inputs'])
        self.assertEqual(board['adt']['product']['string']['artwork-display-gamut'], 'sRGB')
        self.assertEqual(board['adt']['product']['u32']['partially-occluded-display'], 0)
        self.assertEqual(board['adt']['defaults']['u32']['kern.maxvnodes'], 65536)
        self.assertEqual(len(bytes.fromhex(board['adt']['chosen']['bytes']['syscfg-v2-data'])), 24)
        kargs = ' '.join(board['payload']['kernel_args'])
        self.assertLess(len(kargs), 1000)
        self.assertIn('uefi-watchdog=1', board['payload']['kernel_args'])
        self.assertIn('offline-mobile-graphics-load=1', board['payload']['kernel_args'])
        self.assertIn('offline-legacy-register=1', board['payload']['kernel_args'])
        self.assertNotIn('offline-mobile-graphics-client=1', board['payload']['kernel_args'])
        self.assertIn('ethernet=1', board['payload']['kernel_args'])
        self.assertIn('gpu-power=9', board['payload']['kernel_args'])
        self.assertIn('gpu-metal=1', board['payload']['kernel_args'])
        self.assertIn('gpu-addon=1', board['payload']['kernel_args'])
        self.assertIn('fb-gpu=1', board['payload']['kernel_args'])
        self.assertIn('fb-bgra=1', board['payload']['kernel_args'])
        self.assertIn('gpu-preempt=0', board['payload']['kernel_args'])
        self.assertIn('fb-rotate=1', board['payload']['kernel_args'])
        self.assertIn('touch=4', board['payload']['kernel_args'])
        self.assertNotIn('nt01-touch-pointer=1', board['payload']['kernel_args'])
        self.assertIn('backlight=1', board['payload']['kernel_args'])
        self.assertIn('buttons=1', board['payload']['kernel_args'])
        self.assertIn('usb=2', board['payload']['kernel_args'])
        self.assertIn('adsp=2', board['payload']['kernel_args'])
        self.assertIn('wifi=3', board['payload']['kernel_args'])
        self.assertIn('cpufreq=4', board['payload']['kernel_args'])
        self.assertIn('thermal=1', board['payload']['kernel_args'])
        self.assertIn('aks-screen-lock=0', board['payload']['kernel_args'])
        self.assertIn('vc-text=1', board['payload']['kernel_args'])
        self.assertNotIn('exec-log=1', board['payload']['kernel_args'])
        self.assertTrue(board['payload']['runtime']['gpu_addon'])
        self.assertEqual(board['payload']['runtime']['wifi_target'], 'macos27')
        self.assertEqual(board['payload']['runtime']['wifi_tool'], 'scripts/build-nt01-wifi-userspace.py')
        self.assertIn('-v', board['payload']['kernel_args'])
        self.assertIn('native-source-storage=1', board['payload']['kernel_args'])
        self.assertIn('native-ufs-root=1', board['payload']['kernel_args'])
        self.assertIn('root-partition=unixnu', board['payload']['kernel_args'])
        self.assertIn('data-persist=2', board['payload']['kernel_args'])
        self.assertNotIn('data-reset=1', board['payload']['kernel_args'])
        self.assertNotIn('nt01-diag-hold=15', board['payload']['kernel_args'])
        install_args = ' '.join(board['payload']['install']['confirm_args'])
        self.assertIn('data-reset=1', install_args)
        self.assertEqual(board['bootimg']['image']['header_version'], 4)
        self.assertTrue(board['bootimg']['image']['embed_ramdisk_in_kernel'])
        for comp in ('ShengUfs', 'VerifiedRoot', 'RamBlock', 'Adreno740', 'NativeMetal'):
            self.assertIn(comp, board['components']['include'])
        boot_pol = (PKG / 'Nt01BootPolicy.c').read_text(encoding='utf-8')
        self.assertIn('gpu-owned-coherent=1', boot_pol)
        self.assertIn('gpu-bundle-system=1', boot_pol)
        self.assertIn('gpu-pool=0', boot_pol)
        self.assertIn('gop-timed-present=1', boot_pol)
        self.assertIn('exec-env=iconservicesagent:CI_ENABLE_MPS=0', boot_pol)
        self.assertIn('disable-jobs=com.apple.ReportMemoryException', boot_pol)

    def test_adreno750_constants_and_optional_stubs(self) -> None:
        gpb = (PKG / 'Nt01GpuPowerBoard.h').read_text(encoding='utf-8')
        self.assertIn('#define GPB_GPUCC_SIZE 0x9800ULL', gpb)
        self.assertIn('#define GPB_CC_CX_GDS_HW_CTRL 0x9168', gpb)
        self.assertIn('#define GPB_SM8650_PLL0_L 0x20u', gpb)
        self.assertIn('#define GPB_SM8650_PLL0_ALPHA 0x4aaau', gpb)
        self.assertIn('#define GPB_SM8650_PLL1_L 0x1bu', gpb)
        self.assertIn('#define GPB_SM8650_PLL1_ALPHA 0x1555u', gpb)
        gpu_probe = (PKG / 'Nt01GpuProbe.cpp').read_text(encoding='utf-8')
        self.assertIn('native_adreno_io_coherent', gpu_probe)
        self.assertIn('NativeAdrenoDeviceCachedCoherent', gpu_probe)
        self.assertIn('0x32bu', gpu_probe)
        self.assertIn('0x42002801ULL', gpu_probe)
        self.assertIn('nt01_gpu_dump_diag', gpu_probe)
        stubs = (PKG / 'Nt01OptionalStubs.cpp').read_text(encoding='utf-8')
        self.assertIn('void sheng_sched_note_gpu_client_thread(void) {}', stubs)
        for dup in (
            'bool native_adreno_surface_fence(',
            'bool native_adreno_both_rings_fences(',
            'bool native_adreno_fences(',
            'bool native_adreno_fences_detail(',
            'bool native_adreno_ring_done_lockfree(',
            'void native_adreno_scanout_released(',
        ):
            self.assertNotIn(dup, stubs, f'Duplicate symbol with NativeAdrenoPublish.cpp: {dup}')
        builder = (SCRIPTS / 'build-nt01-adreno750.py').read_text(encoding='utf-8')
        self.assertIn('input_bits_>39u', builder)
        self.assertIn('9685f62c42543befcaee68d25355e16bf55cdb0d573bddcc9f6633f59eec3f72', builder)
        self.assertIn('f756bafe5f69a87161c7c53385386374a791861a574c244e845baba677993842', builder)
        self.assertIn('7f97ba5a3dcec447a301f79596c115c14f11e53b0d946e83d6cca4c2d9a3d633', builder)
        for cfg in ('nt01_macos_defconfig', 'nt01_macos_4k_defconfig'):
            cfg_text = (REPO / 'configs' / cfg).read_text(encoding='utf-8')
            self.assertIn('CONFIG_XNU_NATIVE_ADRENO=y', cfg_text, f'{cfg} must enable CONFIG_XNU_NATIVE_ADRENO=y')

    def test_lp8556_encoding_and_nits_curve(self) -> None:
        # Mirror Nt01Lp8556.h 8-bit 0x00 + DEVICE_CTRL 0x01 helpers.
        text = (PKG / 'Nt01Lp8556.h').read_text(encoding='utf-8')
        self.assertIn('NT01_LP8556_REG_BRIGHTNESS   0x00u', text)
        self.assertIn('NT01_LP8556_REG_DEV_CTRL     0x01u', text)
        self.assertRegex(text, r'#define NT01_LP8556_DEV_FAST\s+0x80u')
        self.assertRegex(text, r'#define NT01_LP8556_DEV_BRT_REG\s+0x04u')
        self.assertIn('nt01_lp8556_level_to_8bit', text)
        ctrl = text.split('nt01_lp8556_dev_ctrl_for_level', 1)[1].split('/* Convert signed', 1)[0]
        self.assertIn('~NT01_LP8556_DEV_BRT_MASK', ctrl)
        self.assertIn('NT01_LP8556_DEV_BRT_REG | NT01_LP8556_DEV_BL_CTL', ctrl)
        self.assertNotIn('NT01_LP8556_DEV_BRT_COMBINED', ctrl)
        self.assertNotIn('NT01_LP8556_REG_BRT_HIGH', text)

        def level_to_8bit(level: int) -> int:
            clamped = min(max(level, 0), 4095)
            if clamped == 0:
                return 0
            v = (clamped * 255 + 2047) // 4095
            return 1 if v == 0 else min(v, 255)

        def dev_ctrl(saved: int, level: int) -> int:
            if level == 0:
                return (saved | 0x80) & ~0x01
            return (saved & 0x78) | 0x85

        self.assertEqual(level_to_8bit(0), 0)
        self.assertEqual(level_to_8bit(1), 1)
        self.assertEqual(level_to_8bit(4095), 255)
        self.assertEqual(level_to_8bit(9999), 255)
        self.assertEqual(dev_ctrl(0x01, 0), 0x80)
        self.assertEqual(dev_ctrl(0x01, 2048), 0x85)
        self.assertEqual(dev_ctrl(0x07, 0), 0x86)
        self.assertEqual(dev_ctrl(0x86, 1638), 0x85)
        self.assertEqual(dev_ctrl(0x87, 1638), 0x85)
        self.assertEqual(dev_ctrl(0x81, 0), 0x80)
        self.assertEqual(dev_ctrl(0x81, 2048), 0x85)
        self.assertEqual(dev_ctrl(0x85, 2048), 0x85)

    def test_lp8556_wake_restore_and_gop_blank_invalidation(self) -> None:
        source = (PKG / 'Nt01Backlight.cpp').read_text(encoding='utf-8')
        hdr = (PKG / 'Nt01Lp8556.h').read_text(encoding='utf-8')
        names = ('EPROM_CFG9E', 'EPROM_CFG9', 'EPROM_CFG0', 'EPROM_CFG1',
                 'EPROM_CFG2', 'EPROM_CFG3', 'EPROM_CFG5', 'LED_EN')
        for name, addr in zip(names, (0x9e, 0xa9, 0xa0, 0xa1, 0xa2, 0xa3, 0xa5, 0x16)):
            self.assertRegex(hdr, rf'#define NT01_LP8556_REG_{name}\s+0x{addr:02x}u')
        cfg = source.split('kWakeCfg[] = {', 1)[1].split('};', 1)[0]
        self.assertEqual(re.findall(r'NT01_LP8556_REG_(\w+)', cfg), list(names[:-1]))
        restore = source.split('} else if (needWakeRestore) {', 1)[1].split('} else {', 1)[0]
        self.assertLess(restore.index('for (const auto &reg : kWakeCfg)'), restore.index('REG_BRIGHTNESS'))
        self.assertEqual(re.findall(r'NT01_LP8556_REG_(\w+)', restore), ['BRIGHTNESS', 'DEV_CTRL', 'LED_EN'])
        self.assertGreater(restore.index('if (ok) ++gWakeRestoreCount;'), restore.index('REG_LED_EN'))
        self.assertIn('lp8556SetHardware(awake ? awake : NT01_LP8556_MAX_12BIT, true)', source)
        self.assertIn('busTransfer(bus, reg.addr, gBootShadow.*reg.value, false)', source)
        for field in ('led=', 'ext=', 'boot=', 'rst='):
            self.assertIn(field, source)

        builder = (SCRIPTS / 'build-nt01-drivers-27.py').read_text(encoding='utf-8')
        end = builder.index("'kickOnce blank swap'")
        blank = builder[builder.rindex('    replace_once(', 0, end):end]
        note = blank.rindex('noteScanTaken(request,&scanBlank);')
        self.assertLess(note, blank.index('shadowValid=false;', note))
        self.assertLess(blank.index('shadowValid=false;', note), blank.index('native_legacy_fill_pixels', note))

    def test_test16_landscape_and_peripherals_wiring(self) -> None:
        w, h = 1800, 2880
        # rot=1 (90 CCW, USB-C right): display (lx,ly)->(w-1-ly, lx), touch (tx,ty)->(ty, w-1-tx)
        for lx, ly in ((0, 0), (2879, 0), (0, 1799), (2879, 1799), (1234, 567)):
            px, py = (w - 1) - ly, lx
            self.assertEqual((py, (w - 1) - px), (lx, ly))
            # rot=3 (90 CW, USB-C left): display (lx,ly)->(ly, h-1-lx), touch (tx,ty)->(h-1-ty, tx)
            px3, py3 = ly, (h - 1) - lx
            self.assertEqual(((h - 1) - py3, px3), (lx, ly))

        touch = (PKG / 'Nt01TouchProbe.cpp').read_text(encoding='utf-8')
        self.assertIn('voteQup1Clocks()', touch)
        self.assertLess(touch.index('voteQup1Clocks()'), touch.index('mapRegion(NT01_TB_SE_BASE'))
        self.assertIn('IOHIDResource', touch)
        self.assertIn('nt01_hid_pen_landscape_descriptor', touch)
        self.assertIn('instanceConstructed()', touch)
        self.assertIn('slot.dev = dev;', touch)
        self.assertLess(touch.index('slot.dev = dev;'), touch.index('dev->start(gHidResource)'))
        self.assertNotIn('pulseResetPin', touch)
        self.assertIn('hidGetWorkLoop', touch)
        self.assertIn('hidNewTransportString', touch)
        self.assertIn('hidNewProductString', touch)
        self.assertIn('nt01_hid_touch_landscape_descriptor', touch)
        self.assertIn('nt01_nvt_decode_points_ex', touch)
        self.assertIn('slot.loop->runAction(&submitReportAction, slot.dev, &ctx)', touch)
        self.assertIn('nt01_touch_diag_dump', touch)
        self.assertIn('NT01 TOUCH DIAG', touch)
        self.assertIn('native_touch_loop_count', touch)
        self.assertIn('native_touch_bad_sum', touch)
        self.assertIn('nt01_touch_diag', touch)
        self.assertLess(touch.index('#include <sys/sysctl.h>'), touch.index('#include <kern/thread.h>'))

        nvt = (PKG / 'Nt01Novatek.c').read_text(encoding='utf-8')
        self.assertIn('uint8_t zeros[7] = {0};', nvt)
        self.assertIn('zeros, sizeof(zeros)', nvt)
        self.assertIn('chip->event_buf = NT01_NVT_EVENT_BUF;', nvt)
        self.assertIn('const uint32_t target_buf = (attempt == 1u) ? alt_buf : primary_buf;', nvt)
        self.assertNotIn('alt_buf + NT01_NVT_EVENT_RESET_COMP', nvt)

        # Test 17: open-source UEFI SPMI button driver wired outside NT01_VENDOR_HW.
        key_inf = REPO / 'firmware/Platforms/ZTE/nt01Pkg/Drivers/Nt01KeyInputDxe/Nt01KeyInputDxe.inf'
        key_c = REPO / 'firmware/Platforms/ZTE/nt01Pkg/Drivers/Nt01KeyInputDxe/Nt01KeyInputDxe.c'
        self.assertTrue(key_inf.is_file())
        self.assertTrue(key_c.is_file())
        key_src = key_c.read_text(encoding='utf-8')
        for tok in (
            '0x0C400000ULL', '0x0C440000ULL', '0x013U', '0x18DU',
            'gEfiSimpleTextInProtocolGuid', 'gEfiConsoleInDeviceGuid',
            'gEfiEventExitBootServicesGuid', 'SCAN_UP', 'SCAN_DOWN', 'CHAR_CARRIAGE_RETURN',
        ):
            self.assertIn(tok, key_src)
        for fw_file in (
            'firmware/Platforms/ZTE/nt01Pkg/nt01.dsc',
            'firmware/Platforms/ZTE/nt01Pkg/Include/DXE.inc',
            'firmware/Platforms/ZTE/nt01Pkg/Include/APRIORI.inc',
        ):
            self.assertIn('nt01Pkg/Drivers/Nt01KeyInputDxe/Nt01KeyInputDxe.inf',
                          (REPO / fw_file).read_text(encoding='utf-8'), fw_file)

        # Test 17: persistent macOS Data seed cache in CI workflow.
        wf = (REPO / '.github/workflows/build-macos.yml').read_text(encoding='utf-8')
        self.assertIn('nt01-data-seed-v1-macos-27.3-26C5035r-108g', wf)
        self.assertIn('Restore persistent macOS Data seed cache', wf)
        self.assertIn('Save persistent macOS Data seed cache', wf)
        self.assertIn('elif [ "$INIT_DATA" = "true" ]; then', wf)

        btns = (PKG / 'Nt01Buttons.cpp').read_text(encoding='utf-8')
        self.assertNotIn('armcpu_spi_attach', btns)
        self.assertIn('polling observer', btns)
        self.assertIn('nt01_display_sleep_request', btns)
        self.assertIn('nt01_diag_overlay_toggle', btns)
        self.assertIn('nt01_diag_overlay_refresh_static', btns)
        self.assertIn('nt01_interaction_hint', btns)
        self.assertIn('pwrReleaseStreak', btns)
        self.assertIn('pwrPressStreak', btns)
        self.assertIn('native_legacy_transfer_calls', btns)
        self.assertNotIn('native_legacy_frame_count', btns)
        self.assertNotIn('requestUserActive', btns)

        spmi = (PKG / 'Nt01Spmi.h').read_text(encoding='utf-8')
        self.assertIn('dsb sy', spmi)

        disp_probe = (PKG / 'Nt01DisplayProbe.cpp').read_text(encoding='utf-8')
        self.assertIn('nt01_display_sleep_request', disp_probe)
        self.assertIn('nt01_display_is_asleep', disp_probe)
        self.assertIn('nt01_legacy_display_set_sleep', disp_probe)
        self.assertIn('nt01_gcc_vote_lock', disp_probe)
        self.assertIn('nt01_diag_overlay_swap_gen', disp_probe)
        self.assertIn('nt01_diag_overlay_refresh_static', disp_probe)
        self.assertIn('bootWakeWorker', disp_probe)
        self.assertIn('bootWakeTryOnce', disp_probe)
        self.assertIn('gBootWakeStarted', disp_probe)
        self.assertIn('gUserSleepRequested', disp_probe)
        self.assertIn('nt01-boot-wake', disp_probe)
        self.assertIn('nt01-boot-wake-3', disp_probe)
        self.assertNotIn('extern volatile uint32_t nt01_display_sleep_state;', disp_probe)
        self.assertNotIn('extern volatile uint32_t nt01_display_sleep_reqs;', disp_probe)

        bl = (PKG / 'Nt01Backlight.cpp').read_text(encoding='utf-8')
        self.assertIn('NT01_GCC_I2CHUB_VOTE0_MASK', bl)
        self.assertIn('NT01_GENI_SCL_COUNTERS', bl)
        self.assertIn('0x00702818', bl)
        self.assertIn('nt01_gcc_vote_lock', bl)
        self.assertIn('gWakeFramesRemaining', bl)
        self.assertIn('nt01_backlight_on_frame_presented', bl)
        self.assertIn('void sheng_display_standby_notify(bool off)', bl)
        self.assertIn('bool sheng_display_standby_mmio_ready(void)', bl)
        self.assertIn('bool sheng_display_standby_wait_awake(void)', bl)
        self.assertIn('bool nt01_backlight_is_blanked(void)', bl)
        self.assertIn('kernel_thread_start(backlightWorker', bl)
        self.assertIn('nt01_backlight_diag', bl)
        self.assertIn('lp8556ReadDiag', bl)
        self.assertIn('CTLFLAG_RD', bl)
        self.assertIn('registerBacklightDiagSysctl', bl)
        self.assertLess(bl.index('#include <sys/sysctl.h>'), bl.index('#include <kern/thread.h>'))
        lp_hdr = (PKG / 'Nt01Lp8556.h').read_text(encoding='utf-8')
        for reg_name in ('NT01_LP8556_REG_FAULT', 'NT01_LP8556_REG_ID',
                         'NT01_LP8556_REG_EPROM_CFG1', 'NT01_LP8556_REG_EPROM_CFG3'):
            self.assertIn(reg_name, lp_hdr)

        overlay_h = (PKG / 'Nt01DiagOverlay.h').read_text(encoding='utf-8')
        overlay_c = (PKG / 'Nt01DiagOverlay.c').read_text(encoding='utf-8')
        self.assertIn('NT01_DIAG_HUD_X0', overlay_h)
        self.assertIn('NT01_DIAG_HUD_H  110u', overlay_h)
        self.assertIn('nt01_diag_overlay_swap_gen', overlay_h)
        self.assertIn('nt01_diag_overlay_render', overlay_h)
        self.assertIn('nt01_diag_overlay_enabled = 0u;', overlay_c)
        self.assertIn('line_pixel_hit', overlay_c)
        self.assertIn('g_hud_busy', overlay_c)
        self.assertIn('nt01_diag_overlay_toggle', overlay_c)
        self.assertIn('nt01_diag_overlay_render', overlay_c)
        self.assertIn('0xFF90FFB0u', overlay_c)

        touch = (PKG / 'Nt01TouchProbe.cpp').read_text(encoding='utf-8')
        self.assertIn('inspectAndPublishTouchDriver', touch)
        self.assertIn('gLastDlDiag', touch)
        self.assertIn('0x1au', touch)
        self.assertIn('forceReload', touch)
        self.assertIn('touchFirmwareHealthy', touch)
        self.assertIn('recoverTouchController', touch)
        self.assertIn('nt01_display_is_asleep()', touch)
        self.assertIn('nt01_gcc_vote_lock', touch)
        self.assertIn('nt01_diag_fill_lines', touch)
        self.assertIn('IOProbeScore', touch)
        self.assertIn('gTouchRecoveries', touch)
        self.assertIn('gTouchHidErrors', touch)
        self.assertIn('nt01_interaction_hint', touch)
        self.assertIn('kTouchEventReadBytes', touch)
        self.assertIn('reportBuf', touch)
        self.assertIn('consumeIrqEdge', touch)
        self.assertIn('T24 TCH', touch)
        self.assertNotIn('if (!rawLatched && !irqLow', touch)

        stubs = (PKG / 'Nt01OptionalStubs.cpp').read_text(encoding='utf-8')
        self.assertNotIn('sheng_display_standby_notify(', stubs)
        self.assertNotIn('sheng_display_standby_wait_awake(', stubs)

        usb = (PKG / 'Nt01UsbProbe.cpp').read_text(encoding='utf-8')
        self.assertIn('usbPowerRails()', usb)
        self.assertIn('usbClocksAndResets()', usb)
        self.assertLess(usb.index('usbClocksAndResets()'), usb.index('mapMmio(dwc, kDwc3Base'))
        self.assertIn('idr2 = smmu.va[0x28u / 4u]', usb)

        hid = (PKG / 'Nt01Hid.c').read_text(encoding='utf-8')
        self.assertIn('nt01_hid_consumer_descriptor', hid)
        self.assertIn('nt01_hid_pen_landscape_descriptor', hid)

        builder = (SCRIPTS / 'build-nt01-drivers-27.py').read_text(encoding='utf-8')
        self.assertIn("'Nt01DiagOverlay.c'", builder)
        self.assertIn('nt01_diag_overlay_render', builder)
        self.assertIn('nt01HudRect', builder)
        self.assertIn('uint32_t bh = 110u;', builder)
        self.assertIn('nt01_backlight_on_frame_presented', builder)
        self.assertIn('gNt01UserSleep', builder)
        self.assertIn('nt01_legacy_display_set_sleep', builder)
        self.assertIn('applyStateRequest', builder)
        self.assertIn('fb-rot-diff', builder)
        self.assertIn('gNt01LastHudOn', builder)
        self.assertIn('out64', builder)
        self.assertIn('self->shadowValid=false;', builder)
        self.assertIn('def stage_legacy_display_source(', builder)
        self.assertIn("'staged-legacy-display' / 'NativeLegacyDisplay.cpp'", builder)
        self.assertIn('startDirect rotated fenceTimer', builder)
        self.assertIn('nt01RotFenceReady()', builder)
        self.assertIn('(rotSwapped && !gpuBypass && nt01RotFenceReady())', builder)
        self.assertNotIn('validateSwap diag hold', builder)
        self.assertNotIn('nt01_touch_diag_dump declaration', builder)

    def test_aw882xx_addresses_and_impedance_bounds(self) -> None:
        c_text = (PKG / 'Nt01Aw882xx.c').read_text(encoding='utf-8')
        for sym in ('NT01_AW882XX_ADDR0', 'NT01_AW882XX_ADDR1', 'NT01_AW882XX_ADDR2', 'NT01_AW882XX_ADDR3'):
            self.assertIn(sym, c_text)
        defs = parse_defines(PKG / 'Nt01Hardware.h')
        self.assertLess(defs['NT01_AW_RE_MIN'], defs['NT01_AW_RE_MAX'])
        self.assertEqual(defs['NT01_AW_RX_PORT_ID'], 0x1006)
        self.assertEqual(defs['NT01_AW_TX_PORT_ID'], 0x1007)

    def test_nt01_primary_tdm_pins_worker_and_controls(self) -> None:
        hw = parse_defines(PKG / 'Nt01Hardware.h')
        roles = ('SCK', 'WS', 'DIN', 'DOUT')
        gpios = [hw[f'NT01_TDM_{role}_GPIO'] for role in roles]
        self.assertEqual(gpios, [126, 129, 127, 128])
        base, size = hw['NT01_TDM_TLMM_OFFSET'], hw['NT01_TDM_TLMM_SIZE']
        self.assertEqual((base % 0x4000, size % 0x4000), (0, 0))
        self.assertEqual([pin * 0x1000 - base for pin in gpios], [0x2000, 0x5000, 0x3000, 0x4000])
        self.assertTrue(all(base <= pin * 0x1000 and pin * 0x1000 + 8 <= base + size for pin in gpios))

        probe = (PKG / 'Nt01AudioProbe.cpp').read_text(encoding='utf-8')
        members = probe.split('kTdmPins[] = {', 1)[1].split('}', 1)[0]
        self.assertEqual([pin.strip() for pin in members.split(',')], [f'NT01_TDM_{role}_GPIO' for role in roles])
        for body in ('void setupTdmPins()', 'void sampleTdmPins()'):
            fn = probe.split(body, 1)[1].split('\n}', 1)[0]
            self.assertIn('i < kTdmPinCount', fn)
            self.assertIn('tdmPinOffset(kTdmPins[i])', fn)
        for ctl in ('lane_mask', 'sync_mode', 'data_delay'):
            self.assertIn(f'"nt01_audio_tdm_{ctl}"', probe)
        state = probe.split('void stepAudioStateMachine', 1)[1].split('void audioWorker', 1)[0]
        reconfigure = state.split('const uint32_t tdmConfig = requestedTdmConfig();', 1)[1]
        self.assertLess(reconfigure.index('stopPlayback(true)'), reconfigure.index('openSpeakerGraphs(tdmConfig)'))
        self.assertIn('lc=%u/%08x pins=%u/%u/%u/%u tdm=%u/%u/%u', probe)
        refresh = probe.split('void refreshAmpStatus()', 1)[1].split('\n}', 1)[0]
        self.assertIn('nt01_aw_pll_locked(g.chipIds[i], st)', refresh)
        self.assertIn('g.pllMaskBits = pllBits;', refresh)

    def test_nt01_m1_audio_and_edl_sources_and_abi(self) -> None:
        import ctypes
        hw = parse_defines(PKG / 'Nt01Hardware.h')
        self.assertEqual(hw['NT01_PMIC_REBOOT_EDL'], 3)
        self.assertEqual(hw['NT01_PMIC_REBOOT_BOOTLOADER'], 2)
        self.assertEqual(hw['NT01_I2C0_SDA_GPIO'], 70)
        self.assertEqual(hw['NT01_I2C0_SCL_GPIO'], 71)
        self.assertEqual(hw['NT01_GCC_I2CHUB_SE3_CBCR'], 0x17058)
        self.assertEqual(hw['NT01_GCC_I2CHUB_SE3_RCG'], 0x1705c)

        br_core = (PKG / 'Nt01BootResetCore.h').read_text(encoding='utf-8')
        self.assertIn('nt01_br_set_reason', br_core)
        br = (PKG / 'Nt01BootReset.cpp').read_text(encoding='utf-8')
        self.assertIn('"nt01_reboot_edl"', br)
        self.assertIn('nt01_boot_reset_edl', br)
        self.assertIn('0x01fd9000ULL', br)
        self.assertIn('tzIoWrite', br)
        self.assertIn('0xc2000502ULL', br)

        i2c_c = (PKG / 'Nt01GeniI2c.c').read_text(encoding='utf-8')
        self.assertIn('nt01_geni_i2c_start_write16', i2c_c)
        self.assertIn('nt01_geni_i2c_reset_state', i2c_c)

        aw_h = (PKG / 'Nt01Aw882xx.h').read_text(encoding='utf-8')
        aw_c = (PKG / 'Nt01Aw882xx.c').read_text(encoding='utf-8')
        self.assertIn('NT01_AW882XX_ADDR0', (PKG / 'Nt01Aw882xx.c').read_text(encoding='utf-8'))
        self.assertIn('NT01_AW2055_ID', aw_c)
        self.assertIn('NT01_AW2071_ID', aw_c)
        self.assertIn('0x2055u', aw_h)
        self.assertIn('0x2071u', aw_h)
        self.assertIn('NT01_AW_SCENE_ALT', aw_h)
        # Never hard-reject non-0x2113 inside init_amp
        init_body = aw_c.split('int nt01_aw882xx_init_amp(', 1)[1].split('\nint ', 1)[0]
        self.assertNotIn('return -3;', init_body)

        reach_c = (PKG / 'Nt01AudioReach.c').read_text(encoding='utf-8')
        self.assertIn('NT01_AR_TDM_SLOT_MASK', reach_c)
        self.assertIn('0x0700100E', (PKG / 'Nt01AudioReach.h').read_text(encoding='utf-8'))

        probe = (PKG / 'Nt01AudioProbe.cpp').read_text(encoding='utf-8')
        self.assertIn('"adsp_apps"', probe)
        self.assertIn('"nt01_audio_diag"', probe)
        self.assertIn('"nt01_audio_tone"', probe)
        self.assertNotIn('long double', probe)

        svc = (PKG / 'Nt01AudioService.cpp').read_text(encoding='utf-8')
        self.assertIn('preModLoad(g_kernel_kmod_info.name)', svc)
        self.assertIn('clientMemoryForType', svc)
        self.assertIn('externalMethod', svc)
        self.assertIn('NativeSandboxGrantProcess', svc)

        builder = (SCRIPTS / 'build-nt01-drivers-27.py').read_text(encoding='utf-8')
        c_part = builder.split('NT01_C_SOURCES = [', 1)[1].split(']', 1)[0]
        late_part = builder.split('NT01_LATE_CPP_SOURCES = [', 1)[1].split(']', 1)[0]
        cpp_part = builder.split('NT01_CPP_SOURCES = [', 1)[1].split(']', 1)[0]
        self.assertIn("'Nt01AudioReach.c'", c_part)
        self.assertIn("'Nt01AudioService.cpp'", late_part)
        self.assertIn("'Nt01AudioProbe.cpp'", cpp_part)

        import tomllib
        board = tomllib.loads((REPO / 'board.toml').read_text(encoding='utf-8'))
        kargs = board['payload']['kernel_args']
        self.assertIn('audio=2', kargs)
        self.assertLess(len(' '.join(kargs)), 1000)

        wf = (REPO / '.github/workflows/build-macos.yml').read_text(encoding='utf-8')
        self.assertIn('test_nt01_audio_c', wf)

        class Nt01AudioControl(ctypes.Structure):
            _fields_ = [
                ('magic', ctypes.c_uint32), ('version', ctypes.c_uint32), ('state', ctypes.c_uint32), ('rate', ctypes.c_uint32),
                ('out_channels', ctypes.c_uint32), ('in_channels', ctypes.c_uint32), ('period_frames', ctypes.c_uint32), ('ring_frames', ctypes.c_uint32),
                ('tdm_slots', ctypes.c_uint32), ('slot_mask', ctypes.c_uint32), ('lead_frames', ctypes.c_uint32), ('zts_period_frames', ctypes.c_uint32),
                ('hal_volume_milli', ctypes.c_uint32), ('hal_mute', ctypes.c_uint32), ('starts', ctypes.c_uint32), ('stops', ctypes.c_uint32),
                ('ticks_per_frame_q32', ctypes.c_uint64), ('out_anchor_host', ctypes.c_uint64), ('out_written', ctypes.c_uint64),
                ('out_written_host', ctypes.c_uint64), ('out_read_frame', ctypes.c_uint64), ('dma_done_frames', ctypes.c_uint64),
                ('last_write_done_host', ctypes.c_uint64),
                ('out_late', ctypes.c_uint32), ('resyncs', ctypes.c_uint32), ('underruns', ctypes.c_uint32),
                ('mix_peak', ctypes.c_uint32), ('amp_powered_mask', ctypes.c_uint32),
                ('reserved', ctypes.c_uint8 * (2048 - 140)),
            ]
        self.assertEqual(ctypes.sizeof(Nt01AudioControl), 2048)
        self.assertEqual(Nt01AudioControl.amp_powered_mask.offset, 136)
        abi_path = REPO / 'package/Nt01AudioAbi.h'
        self.assertIn('2048 - 140', abi_path.read_text(encoding='utf-8'))
        hal_mirror = REPO.parent / 'tools/nt01-audio-hal/src/Nt01AudioAbi.h'
        if hal_mirror.is_file():
            self.assertEqual(hal_mirror.read_bytes(), abi_path.read_bytes())

    def test_26c5035r_abi_fixtures_present_and_consistent(self) -> None:
        expected = [
            'legacy-display-26C5035r.json',
            'hid-device-26C5035r.json',
            'software-aes-26C5035r.json',
            'usb-xdci-26C5035r.json',
            'usb-xhci-26C5035r.json',
            'net-ether-26C5035r.json',
        ]
        for name in expected:
            data = json.loads((SCRIPTS / name).read_text(encoding='utf-8'))
            self.assertEqual(data.get('kernelcache_sha256'), EXPECTED_KC_SHA256, name)
            self.assertTrue(data.get('slots'), f'{name} missing slots')

    def test_builder_covers_every_package_source(self) -> None:
        spec = importlib.util.spec_from_file_location('build_nt01_drivers_27', SCRIPTS / 'build-nt01-drivers-27.py')
        assert spec and spec.loader
        text = (SCRIPTS / 'build-nt01-drivers-27.py').read_text(encoding='utf-8')
        text += (SCRIPTS / 'build-nt01-source-storage.py').read_text(encoding='utf-8')
        for src in sorted(PKG.glob('*.c')) + sorted(PKG.glob('*.cpp')):
            self.assertIn(src.name, text, f'{src.name} not wired into driver/storage builders')

    def test_no_bare_weak_definitions_in_package(self) -> None:
        for src in sorted(PKG.glob('*.c')) + sorted(PKG.glob('*.cpp')):
            for lineno, line in enumerate(src.read_text(encoding='utf-8').splitlines(), 1):
                code = line.split('//', 1)[0]
                self.assertNotIn('__attribute__((weak))', code, f'{src.name}:{lineno} emits N_WEAK_DEF import on arm64e')
                self.assertNotIn('__attribute__((weak,', code, f'{src.name}:{lineno} emits N_WEAK_DEF import on arm64e')

    def test_hid_and_xhci_slot_headers_match_json(self) -> None:
        hid_json = json.loads((SCRIPTS / 'hid-device-26C5035r.json').read_text(encoding='utf-8'))
        hid_hdr = (PKG / 'Nt01HidSlots.h').read_text(encoding='utf-8')
        hid_vals = [int(m, 16) for m in re.findall(r'0x[0-9a-fA-F]{4}', hid_hdr.split('nt01_hid_slot_diversity', 1)[1])]
        self.assertEqual(len(hid_vals), 334)
        self.assertEqual(hid_vals, [int(d, 16) for _, d in hid_json['slots']])
        self.assertIn('#define NT01_HID_INSTANCE_BYTES    0xd0u', hid_hdr)
        self.assertIn('#define NT01_HID_SLOT_GET_WORK_LOOP    215u', hid_hdr)
        self.assertIn('#define NT01_HID_SLOT_NEW_TRANSPORT    275u', hid_hdr)
        self.assertIn('#define NT01_HID_SLOT_NEW_PRODUCT      277u', hid_hdr)
        self.assertIn('#define NT01_HID_METACLASS_VA      0xfffffff00cc24958ULL', hid_hdr)
        self.assertIn('#define NT01_HID_C2_VA             0xfffffff00ab353f0ULL', hid_hdr)

        xhci_json = json.loads((SCRIPTS / 'usb-xhci-26C5035r.json').read_text(encoding='utf-8'))
        xhci_hdr = (PKG / 'Nt01UsbOtgAbi.h').read_text(encoding='utf-8')
        xhci_vals = [int(m, 16) for m in re.findall(r'0x[0-9a-fA-F]{4}', xhci_hdr.split('nt01_xhci_slot_diversity', 1)[1])]
        self.assertEqual(len(xhci_vals), 427)
        self.assertEqual(xhci_vals, [int(d, 16) for _, d in xhci_json['slots']])
        self.assertIn('#define NT01_XHCI_INSTANCE_BYTES     0xf88u', xhci_hdr)
        self.assertIn('#define NT01_XHCI_METACLASS_VA       0xfffffff00cc7c3f8ULL', xhci_hdr)
        self.assertIn('#define NT01_XHCI_C2_VA              0xfffffff00b454978ULL', xhci_hdr)

    def test_signed_root_policies_valid(self) -> None:
        import hashlib
        pol_dir = SCRIPTS / 'policies/macos-27.3-26C5035r'
        keys = set()
        for name in ('OS', 'SystemOS', 'App'):
            sub = pol_dir / name
            hdr = (sub / 'manifest.header.bin').read_bytes()
            key = (sub / 'trusted-key.bin').read_bytes()
            ver = json.loads((sub / 'verification.json').read_text(encoding='utf-8'))
            self.assertEqual(len(hdr), 544)
            self.assertEqual(len(key), 395)
            self.assertTrue(ver['real_c_signature_and_block_verification'])
            self.assertEqual(hdr[56:88].hex(), ver['image_sha256'])
            self.assertEqual(hashlib.sha256(key).hexdigest(), ver['trusted_key_sha256'])
            keys.add(key)
        self.assertEqual(len(keys), 1)

    def test_ufs_patch_has_valid_unified_hunks_and_lf(self) -> None:
        patch = REPO / 'patches/ufs/0001-nt01-sm8650-ufs4-dualboot.patch'
        raw = patch.read_bytes()
        self.assertNotIn(b'\r', raw)
        lines = raw.decode('utf-8').splitlines()
        hunk_re = re.compile(r'^@@ -(\d+),(\d+) \+(\d+),(\d+) @@')
        hunks = 0
        i = 0
        while i < len(lines):
            m = hunk_re.match(lines[i])
            if not m:
                i += 1
                continue
            hunks += 1
            old_exp, new_exp = int(m.group(2)), int(m.group(4))
            old_act = new_act = 0
            j = i + 1
            while j < len(lines) and not lines[j].startswith(('@@ ', 'diff --git ', '--- ', '+++ ')):
                ch = lines[j][:1]
                if ch == '-': old_act += 1
                elif ch == '+': new_act += 1
                elif ch == ' ' or lines[j] == '': old_act += 1; new_act += 1
                j += 1
            self.assertEqual(old_act, old_exp, f'{patch.name}:{i + 1} old count mismatch')
            self.assertEqual(new_act, new_exp, f'{patch.name}:{i + 1} new count mismatch')
            i = j
        self.assertGreater(hunks, 0)

    def test_hid_touch_and_pen_descriptor_bit_lengths(self) -> None:
        src = (PKG / 'Nt01Hid.c').read_text(encoding='utf-8')
        # Report ID 3 Direct Touch: 10 fingers * 64 bits + 8b count + 16b scan time = 664 bits (83 B payload, 84 B total).
        self.assertIn('NT01_FINGER_PORTRAIT, NT01_FINGER_PORTRAIT', src)
        self.assertEqual(src.count('NT01_FINGER_PORTRAIT,'), 10)
        self.assertEqual(src.count('NT01_FINGER_LANDSCAPE,'), 10)
        self.assertIn('0x09u, 0x32u', src)  # InRange usage
        self.assertIn('0x09u, 0x47u', src)  # Confidence usage
        self.assertIn('0x09u, 0x48u', src)  # Width usage
        self.assertIn('0x09u, 0x54u', src)  # Contact Count usage
        self.assertIn('0x09u, 0x56u', src)  # Relative Scan Time usage
        self.assertIn('flags = c->active ? 0x07u : 0x02u;', src)
        self.assertIn('0x85u, NT01_HID_POINTER_REPORT_ID', src)
        self.assertIn('0x26u, 0x50u, 0x46u', src)  # 18000 logical X max for stylus
        self.assertIn('0x26u, 0x80u, 0x70u', src)  # 28800 logical Y max for stylus
        self.assertIn('NT01_HID_WAKE_REPORT_ID', src)
        self.assertIn('0x09u, 0x83u', src)
        self.assertIn('nt01_hid_wake_report', src)
        hid_hdr = (PKG / 'Nt01Hid.h').read_text(encoding='utf-8')
        self.assertIn('#define NT01_HID_WAKE_REPORT_ID         5u', hid_hdr)
        self.assertIn('#define NT01_HID_WAKE_BYTES             2u', hid_hdr)

    def test_test22_wc_dcvs_wake_and_session_defaults(self) -> None:
        patch_text = (REPO / 'patches/xnu/0007-nt01-macos27-darwin26-compat.patch').read_text(encoding='utf-8')
        self.assertIn('pa >= 0xe3940000ULL && pa < 0xe6440000ULL', patch_text)

        builder = (SCRIPTS / 'build-nt01-drivers-27.py').read_text(encoding='utf-8')
        self.assertIn('fb-wc', builder)
        self.assertIn('kIOMapWriteCombineCache', builder)
        self.assertIn('fb-map-cache', builder)
        self.assertIn('nt01MapSourceCopyback', builder)
        self.assertIn('nt01MapCacheClear', builder)

        gpu = (PKG / 'Nt01GpuProbe.cpp').read_text(encoding='utf-8')
        self.assertIn('gpuDcvsWorker', gpu)
        self.assertIn('nt01_gpu_cur_mhz', gpu)
        self.assertIn('nt01_gpu_interaction_hint', gpu)
        self.assertIn('uint64_t gGpuInteractionTime = 0ull;', gpu)
        self.assertNotIn('volatile uint64_t gGpuInteractionTime', gpu)
        self.assertIn('gpu-dcvs', gpu)
        self.assertIn('hotDc >= 850', gpu)

        cpufreq = (PKG / 'Nt01CpuFreqProbe.cpp').read_text(encoding='utf-8')
        self.assertIn('nt01_gpu_interaction_hint(now);', cpufreq)

        touch = (PKG / 'Nt01TouchProbe.cpp').read_text(encoding='utf-8')
        self.assertIn('nt01_hid_pulse_wake', touch)
        self.assertIn('T24 TCH', touch)
        self.assertIn('AD=%d BT=%d%%/%dmA/U%d WF=%u/%04X/E%X USB=%u', touch)
        self.assertIn('kHidWake', touch)

        disp = (PKG / 'Nt01DisplayProbe.cpp').read_text(encoding='utf-8')
        self.assertGreaterEqual(disp.count('nt01_hid_pulse_wake();'), 2)

        bl = (PKG / 'Nt01Backlight.cpp').read_text(encoding='utf-8')
        self.assertIn('scheduleWakeTimer(500000u)', bl)

        import tomllib
        board = tomllib.loads((REPO / 'board.toml').read_text(encoding='utf-8'))
        self.assertEqual(board['payload']['runtime']['tool'], 'device:scripts/build-nt01-boot-runtime.py')

        spec = importlib.util.spec_from_file_location('nt01_runtime', SCRIPTS / 'build-nt01-boot-runtime.py')
        assert spec and spec.loader
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        job = mod.session_defaults_job()
        self.assertEqual(job['Label'], 'org.unixnu.nt01-session-defaults')
        self.assertTrue(job['RunAtLoad'])
        script_text = job['ProgramArguments'][2]
        self.assertIn('autoLoginUserScreenLocked -bool false', script_text)
        self.assertIn('pmset -a displaysleep 0 sleep 0', script_text)
        self.assertIn('killall -TERM loginwindow', script_text)
        self.assertIn('com.openssh.sshd', script_text)
        diag_job = mod.diag_log_job()
        self.assertEqual(diag_job['Label'], 'org.unixnu.nt01-diag-log')
        self.assertEqual(diag_job['StartInterval'], 15)
        self.assertIn('kern.nt01_perf_diag', diag_job['ProgramArguments'][2])

    def test_test23_power_parallel_scanout_and_xdci(self) -> None:
        xdci_json = json.loads((SCRIPTS / 'usb-xdci-26C5035r.json').read_text(encoding='utf-8'))
        xdci_hdr = (PKG / 'Nt01UsbXdciAbi.h').read_text(encoding='utf-8')
        xdci_vals = [int(m, 16) for m in re.findall(r'0x[0-9a-fA-F]{4}', xdci_hdr.split('nt01_xdci_slot_diversity', 1)[1])]
        self.assertEqual(len(xdci_vals), 384)
        self.assertEqual(xdci_vals, [int(d, 16) for _, d in xdci_json['slots']])
        self.assertIn('#define NT01_XDCI_INSTANCE_BYTES     0x2650u', xdci_hdr)
        self.assertIn('#define NT01_XDCI_SLOT_START                190u', xdci_hdr)
        self.assertIn('#define NT01_XDCI_SLOT_CONTROLLER_RESET     379u', xdci_hdr)

        builder = (SCRIPTS / 'build-nt01-drivers-27.py').read_text(encoding='utf-8')
        for tok in (
            'nt01ProbeParAttr', 'nt01CopyRotatedBgraBand', 'fb-rot-mt',
            'fb-skip-flush', 'nt01_flush_last_ticks', 'nt01_gop_par_attr', 'nt01_copy_kb_last',
        ):
            self.assertIn(tok, builder)

        disp = (PKG / 'Nt01DisplayProbe.cpp').read_text(encoding='utf-8')
        self.assertIn('nt01_perf_diag', disp)
        self.assertLess(disp.index('#include <sys/sysctl.h>'), disp.index('#include <kern/thread.h>'))
        self.assertIn('native_legacy_transfer_calls', disp)

        gpu = (PKG / 'Nt01GpuProbe.cpp').read_text(encoding='utf-8')
        self.assertIn('nt01_gpu_dcvs_changes', gpu)
        self.assertIn('native_legacy_transfer_calls', gpu)
        self.assertNotIn('native_legacy_frame_count', gpu)

        usb = (PKG / 'Nt01UsbProbe.cpp').read_text(encoding='utf-8')
        self.assertIn('com.apple.driver.AppleUSBXDCI', usb)
        self.assertIn('buildXdciVtable', usb)
        self.assertIn('Nt01UsbDeviceNub', usb)
        self.assertIn('gUsbMode == 3u', usb)

    def test_test24_adsp_charging_usb_and_wifi_pcie(self) -> None:
        hw = (PKG / 'Nt01Hardware.h').read_text(encoding='utf-8')
        for tok in (
            'NT01_IPCC_BASE               0x00406000ULL',
            'NT01_ADSP_DTB_BASE           0x9de80000ULL',
            'NT01_ADSP_SLPI_BASE          0x9df00000ULL',
            'NT01_PCIE0_PHY_BASE          0x01c06000ULL',
            'NT01_PCIE0_BAR0_BASE         0x60400000ULL',
        ):
            self.assertIn(tok, hw)

        scm = (PKG / 'QcomScm.h').read_text(encoding='utf-8')
        self.assertIn('QCOM_SCM_WAITQ_WAKE', scm)

        adsp = (PKG / 'Nt01AdspProbe.cpp').read_text(encoding='utf-8')
        self.assertLess(adsp.index('#include <sys/sysctl.h>'), adsp.index('#include <kern/thread.h>'))
        for tok in ('nt01_rpmh_tcs2_lock', 'nt01_rpmh_irq_update', 'nt01_scm_lock', 'QCOM_SCM_WAITQ_WAKE', 'nt01_adsp_diag'):
            self.assertIn(tok, adsp)

        gpu = (PKG / 'Nt01GpuProbe.cpp').read_text(encoding='utf-8')
        self.assertIn('nt01_scm_lock(void)', gpu)
        self.assertIn('nt01_scm_unlock(void)', gpu)

        usb = (PKG / 'Nt01UsbProbe.cpp').read_text(encoding='utf-8')
        self.assertIn('nt01_rpmh_tcs2_lock()', usb)
        self.assertIn('nt01_rpmh_irq_update(', usb)

        batt = (PKG / 'Nt01BatteryProbe.cpp').read_text(encoding='utf-8')
        self.assertLess(batt.index('#include <sys/sysctl.h>'), batt.index('#include <kern/thread.h>'))
        for tok in ('PMIC_RTR_ADSP_APPS', 'nt01_adsp_channel', 'nt01_battery_diag'):
            self.assertIn(tok, batt)

        prof = (PKG / 'Nt01WifiPcieProfile.h').read_text(encoding='utf-8')
        for rail in ('"ldob15"', '"ldoc3"', '"smpi4"', '"smpc2"', '"smpc3"', '"smpc6"', '"smpc1"'):
            self.assertIn(rail, prof)
        phy_entries = re.findall(r'\{0x[0-9a-f]+u, 0x[0-9a-f]+u, \d+u\},', prof)
        self.assertEqual(len(phy_entries), 114)

        wifi = (PKG / 'Nt01WifiProbe.cpp').read_text(encoding='utf-8')
        self.assertLess(wifi.index('#include <sys/sysctl.h>'), wifi.index('#include <kern/thread.h>'))
        for tok in ('nt01_rpmh_tcs2_lock', 'nt01_gcc_vote_lock', 'kNt01Pcie0PhySeq', 'nt01_wifi_diag'):
            self.assertIn(tok, wifi)

        disp = (PKG / 'Nt01DisplayProbe.cpp').read_text(encoding='utf-8')
        self.assertLess(disp.index('nt01_adsp_prepare();'), disp.index('nt01_battery_probe();'))
        self.assertLess(disp.index('nt01_battery_probe();'), disp.index('nt01_adsp_probe();'))

        rt = (SCRIPTS / 'build-nt01-boot-runtime.py').read_text(encoding='utf-8')
        for tok in ('kern.nt01_adsp_diag', 'kern.nt01_battery_diag', 'kern.nt01_wifi_diag'):
            self.assertIn(tok, rt)

    def test_swr_census_is_opt_in_and_read_only(self):
        audio = (PKG / 'Nt01AudioProbe.cpp').read_text(encoding='utf-8')
        read = audio[audio.index('int surveyRead32('):audio.index('void runSwrSurvey(')]
        self.assertIn('kIOMapReadOnly', read)
        self.assertIn('nt01_swr_passive_allows(window, offset)', read)
        self.assertIn('gPrm.lease.held == Nt01PrmVoteCount', read)
        self.assertIn('nt01_adsp_channel_epoch(g.chan) == s.epoch', read)
        self.assertNotIn('wr32(', read)
        step = audio[audio.index('void stepPrmDiagnostic('):audio.index('uint32_t nextTok()')]
        self.assertIn('requested == kDiagSwr', step)
        self.assertLess(step.index('nt01_prm_acquire('), step.index('runSwrSurvey('))
        self.assertLess(step.index('runSwrSurvey('), step.index('rc = nt01_prm_release', step.index('runSwrSurvey(')))
        self.assertIn('for (auto &w : wins.view) if (w.map) w.map->release();', audio)
        self.assertIn('return val == 1 ? queueDiagnostic(kDiagSwr) : EINVAL;', audio)
        self.assertIn('"nt01_swr_diag", "Read-only VA SoundWire census and gate status"', audio)

    def test_capture_is_opt_in_separate_and_nonblocking(self):
        src = (PKG / 'Nt01AudioProbe.cpp').read_text(encoding='utf-8')
        for name in ('nt01_cap_test', 'nt01_cap_diag'):
            self.assertIn('"' + name + '"', src)
        self.assertIn('if (val != 3 && val != 4 && val != 10 && val != 13 && val != 14 && val != 24) return EINVAL;', src)
        self.assertNotIn('CTLFLAG_ANYBODY', src)
        self.assertIn('NT01_CAP_BASE == ((kAudioIova | (1ULL << 32u)) + kDmaBytes)', src)
        self.assertIn('g.captureDesc->getPhysicalSegment', src)
        self.assertEqual(src.count('if (captureReply(local)) continue;'), 2)
        actor = src[src.index('int captureSend('):src.index('void onWriteDone(')]
        self.assertIn('nt01_adsp_send_until(', actor)
        self.assertIn('syncCaptureLines(base, bytes)', actor)
        self.assertIn('!gPrm.lease.pending.token && !gPrm.lease.held', actor)
        self.assertIn('g.smmuOk && (txProbe || (g.captureVa && g.graphsOpen))', actor)
        for forbidden in ('runCommand(', 'IOSleep(', 'g.inRing', 'g.dmaVa', 'rpmh', 'nt01_swr_'):
            self.assertNotIn(forbidden, actor)
        clocks = src[src.index('Nt01PrmXferResult capturePrmEnqueue('):src.index('void updatePrmReport(')]
        self.assertIn('nt01_prm_step(', clocks)
        self.assertIn('clk_restored=%u', src)
        self.assertIn('clk_fail=%u/%u/%u/%04x/%08x/%08x/%08x', src)
        for field in ('tx_pre=', 'tx_post=', 'tx_valid='):
            self.assertIn(field, src)
        self.assertIn('val == 10 ? kDiagCaptureTxProbe', src)
        self.assertIn('nt01_cap_clock_probe(&gCapClock, &io)', clocks)
        cap = (PKG / 'Nt01Capture.c').read_text(encoding='utf-8')
        self.assertIn('{Nt01CapTx, 0x090u, 0x01u, 0x00u, 0x00u}', cap)
        self.assertLess(clocks.index('nt01_cap_clock_off('), clocks.index('nt01_prm_step('))
        for forbidden in ('IOLockSleep', 'runCommand(', 'IOSleep(', 'rpmh', 'va_swr_pa', 'lpi_pinctrl_pa'):
            self.assertNotIn(forbidden, clocks)
        self.assertIn('dc civac, %0', src)
        self.assertIn('if (gCapture.report.active) sleepMs = 1u;', src)

    def test_amic1_mode_gates_waveform_and_releases_prm_last(self):
        audio = (PKG / 'Nt01AudioProbe.cpp').read_text(encoding='utf-8')
        sync = audio[audio.index('int captureSync('):audio.index('bool captureReply(')]
        self.assertLess(sync.index('if (gCapture.report.analog)'), sync.index('nt01_cap_pcm_period('))
        self.assertLess(sync.index('nt01_cap_pcm_period('), sync.rindex('bzero(base, bytes)'))
        clock = audio[audio.index('int captureClock(void *, uint64_t epoch, int enable, Nt01CapClockReport *report) {'):
                      audio.index('void updatePrmReport(')]
        self.assertLess(clock.index('captureMicOn(epoch)'), clock.index('nt01_cap_clock_mic_on('))
        self.assertLess(clock.index('nt01_cap_clock_off('), clock.index('captureMicOff(true)'))
        self.assertLess(clock.index('captureMicOff(true)'), clock.index('nt01_prm_step('))
        self.assertIn('"AMIC1 waveform and rollback results",\n                      CTLTYPE_STRING | CTLFLAG_RD', audio)

    def test_swr_cold_probe_is_opt_in_and_reversible(self):
        audio = (PKG / 'Nt01AudioProbe.cpp').read_text(encoding='utf-8')
        cold_fn = audio[audio.index('void runSwrCold('):audio.index('void stepPrmDiagnostic(')]
        self.assertIn('nt01_wifi_stats[6]', cold_fn)
        self.assertIn('Nt01SwrColdRailsUnready', cold_fn)
        self.assertIn('nt01_swr_cold_run(', cold_fn)
        self.assertIn('nt01_swr_cold_read_id(', cold_fn)
        self.assertIn('if (val == 2) return queueDiagnostic(kDiagSwrId);', audio)
        self.assertIn('runSwrCold(c, epoch, requested == kDiagSwrId)', audio)
        self.assertIn('for (auto &w : wins.view) if (w.map) w.map->release();', cold_fn)
        self.assertNotIn('rpmh', cold_fn.lower())
        self.assertIn('"nt01_swr_cold_probe"', audio)
        self.assertIn('"nt01_swr_cold_diag"', audio)
        self.assertNotIn('CTLFLAG_ANYBODY', audio)
        cold_c = (PKG / 'Nt01SwrCold.c').read_text(encoding='utf-8')
        self.assertIn('Nt01SwrColdAlreadyActive', cold_c)
        self.assertIn('Nt01SwrColdRestoreFailed', cold_c)
        self.assertIn('nt01_mic_probe_read_tx(', cold_c)
        self.assertIn('NT01_SWR_COLD_M_V2_INTR_CPU_EN, 0u', cold_c)

    def test_lpass_diagnostic_keeps_speaker_traffic_untimed(self):
        audio = (PKG / 'Nt01AudioProbe.cpp').read_text(encoding='utf-8')
        rx = audio[audio.index('void onGlinkReceive('):audio.index('void onWriteDone(')]
        self.assertLess(rx.index('acceptPrmRx(data, length)'), rx.index('g.rxRing['))
        step = audio[audio.index('void stepPrmDiagnostic('):audio.index('uint32_t nextTok()')]
        self.assertIn('if (!requested && !gPrm.lease.pending.token) return;', step)
        self.assertIn('else if (!idle) rc = kPrmOutputBusy;', step)
        self.assertIn('epoch != gPrm.epoch', step)
        self.assertNotIn('mapMmio(', step)
        self.assertNotIn('nt01_mic_probe_', step)
        diag_oids = audio[audio.index('    registerLpassSysctl(gPrmTestOid'):audio.index('}  // namespace')]
        self.assertIn('"nt01_lpass_probe"', diag_oids)
        self.assertIn('"nt01_lpass_diag"', diag_oids)
        self.assertNotIn('CTLFLAG_ANYBODY', audio)
        adsp = (PKG / 'Nt01AdspProbe.cpp').read_text(encoding='utf-8')
        self.assertIn('return enqueueAdsp(c, data, length, 0ull, 0ull);', adsp)
        pump = adsp[adsp.index('void pumpSends()'):adsp.index('bool attachIrqs()')]
        self.assertLess(pump.index('mach_absolute_time() >= m->deadline'), pump.index('qcom_glink_send'))

    def test_test25_ath12k_smmu_msi_and_apple80211_chain(self) -> None:
        modules = (REPO / '.gitmodules').read_text(encoding='utf-8')
        self.assertIn('path = drivers/Ath12kWifi', modules)
        self.assertTrue((REPO / 'drivers/Ath12kWifi').is_dir())

        runtime = (PKG / 'Nt01WifiRuntime.cpp').read_text(encoding='utf-8')
        for tok in (
            'NT01_PCIE0_SID_ROOT', 'NT01_PCIE0_SID_RADIO', 'IOBufferMemoryDescriptor',
            'nw_wifi_start', 'nw_wifi_control_transport_set', 'ctl_register',
            'enableMsi', 'cfgWrite(4, 2, command | 6u)',
            '0x98000000', '128u << 20', 'kIOMapWriteCombineCache',
            'ctlGetOption', 'NW_CONTROL_GET_SESSION', '0x80000000u',
            'irq_base = 1000', '_disable_preemption', 'publishMac',
            'wlan_mac.bin', 'nw_wifi_stats.stage >= 4', 'nt01_wifi_rt_stats',
        ):
            self.assertIn(tok, runtime)
        self.assertNotIn('inTaskWithPhysicalMask', runtime)

        wifi_probe = (PKG / 'Nt01WifiProbe.cpp').read_text(encoding='utf-8')
        self.assertIn('0x2c00u', wifi_probe)
        self.assertIn('0x2000u', wifi_probe)
        self.assertLess(wifi_probe.index('if (st == 13u) break;'),
                        wifi_probe.index('nt01_wifi_runtime_start()'))

        ethernet = (PKG / 'Nt01Ethernet.cpp').read_text(encoding='utf-8')
        for tok in (
            'IOClassNameOverride', 'NT01_SIOCSA80211', 'nt01_ethernet_wifi_attach',
            'notifyWifiAttached', 'nt01_wifi_uc_stats', 'IOPrimaryInterface',
        ):
            self.assertIn(tok, ethernet)
        self.assertNotIn('weak_import', ethernet)

        wifi_net = (PKG / 'WifiNet.cpp').read_text(encoding='utf-8')
        for tok in ('KEV_DL_IF_ATTACHED', 'nt01_wifi_net_stats', 'in[2] != 0u'):
            self.assertIn(tok, wifi_net)
        self.assertNotIn('nt01_wifi_awdl_radio_power(int on) __attribute__((weak_import))', wifi_net)

        touch = (PKG / 'Nt01TouchProbe.cpp').read_text(encoding='utf-8')
        self.assertIn('W25 RT=', touch)

        firmware = json.loads((REPO / 'firmware/wcn7850/manifest.json').read_text(encoding='utf-8'))
        self.assertEqual(firmware['revision'], 'a4ce85e98a33fa1021c31d1887fc2dffed27e8dd')
        self.assertEqual(firmware['files']['amss.bin']['bytes'], 6090816)
        self.assertEqual(firmware['files']['board-2.bin']['bytes'], 2431960)

        wifi_builder = (SCRIPTS / 'build-nt01-wifi-userspace.py').read_text(encoding='utf-8')
        for tok in ('NT01_WIFI_FIRMWARE_PREFIX', 'nt01_wifi_bdf', 'build-supplicant.py', '-Dsheng', '-ien0'):
            self.assertIn(tok, wifi_builder)
        driver_builder = (SCRIPTS / 'build-nt01-drivers-27.py').read_text(encoding='utf-8')
        for tok in ('DEVICE / \'scripts/build-nt01-ath12k-wifi.py\'', 'DEVICE / \'drivers/Ath12kWifi\'',
                    "DEVICE / 'drivers/Ath12kWifi/include'", 'Ath12k object missing', 'WifiNet.cpp'):
            self.assertIn(tok, driver_builder)
        ath_builder = (SCRIPTS / 'build-nt01-ath12k-wifi.py').read_text(encoding='utf-8')
        self.assertIn("Path.cwd() / 'scripts'", ath_builder)

    def test_xnu_patches_have_valid_unified_hunks(self) -> None:
        patch_dir = REPO / 'patches/xnu'
        series_lines = [
            line.strip()
            for line in (patch_dir / 'series').read_text(encoding='utf-8').splitlines()
            if line.strip() and not line.strip().startswith('#')
        ]
        patches = sorted(patch_dir.glob('*.patch'))
        self.assertEqual([p.name for p in patches], series_lines)
        hunk_re = re.compile(r'^@@ -(\d+),(\d+) \+(\d+),(\d+) @@')
        for patch in patches:
            raw = patch.read_bytes()
            self.assertNotIn(b'\r', raw, f'{patch.name} contains CRLF')
            lines = raw.decode('utf-8').splitlines()
            hunks = 0
            i = 0
            while i < len(lines):
                m = hunk_re.match(lines[i])
                if not m:
                    i += 1
                    continue
                hunks += 1
                old_exp, new_exp = int(m.group(2)), int(m.group(4))
                old_act = new_act = 0
                j = i + 1
                while j < len(lines) and not lines[j].startswith(('@@ ', 'diff --git ', '--- ', '+++ ')):
                    ch = lines[j][:1]
                    if ch == '-':
                        old_act += 1
                    elif ch == '+':
                        new_act += 1
                    elif ch == ' ' or lines[j] == '':
                        old_act += 1
                        new_act += 1
                    j += 1
                self.assertEqual(old_act, old_exp, f'{patch.name}:{i + 1} old count mismatch')
                self.assertEqual(new_act, new_exp, f'{patch.name}:{i + 1} new count mismatch')
                i = j
            self.assertGreater(hunks, 0, f'{patch.name} has no hunks')


if __name__ == '__main__':
    unittest.main()
