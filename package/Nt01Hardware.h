// SPDX-License-Identifier: BSD-2-Clause-Patent
// Single source of truth for measured nubia Pad Pro (NT01 / PQ83P02 / qvanise,
// Qualcomm SM8650-AB "pineapplep", soc_id=577, revision=2.0) hardware facts.
// Every constant below was read directly (read-only) from live NT01 hardware
// (live NT01 unit) after penetrating PA2573 model spoofing.
#ifndef NT01_HARDWARE_H
#define NT01_HARDWARE_H

#include <stdint.h>

// SoC identity
#define NT01_SOC_ID                  577u
#define NT01_SOC_TYPE_AB             2u
#define NT01_TIMEBASE_HZ             24000000u

// Core MMIO bases (SM8650 pineapplep deltas vs SM8550 explicitly marked)
#define NT01_GCC_BASE                0x00100000ULL
#define NT01_GCC_SIZE                0x00080000ULL
#define NT01_TLMM_BASE               0x0f100000ULL  // SM8650 GPIO tile (0x0f000000 + 0x100000; TLMMDxe/sm8650.dtsi)
#define NT01_TLMM_SIZE               0x00300000ULL
#define NT01_APPS_SMMU_BASE          0x15000000ULL
#define NT01_APPS_SMMU_SIZE          0x00100000ULL
#define NT01_GICD_BASE               0x17100000ULL
#define NT01_GICR_BASE               0x17180000ULL
#define NT01_PDC_BASE                0x0b220000ULL
#define NT01_PDC_SIZE                0x00002000ULL

// DRAM & reservations (8 GiB SKU; verified against vendor_boot_a.img tree [4] & live /proc/iomem)
#define NT01_DRAM_LOW_BASE           0x80000000ULL
#define NT01_DRAM_LOW_SIZE           0x80000000ULL
#define NT01_DRAM_HIGH_A_BASE        0x880000000ULL // 763 MiB
#define NT01_DRAM_HIGH_A_SIZE        0x2FB00000ULL
#define NT01_DRAM_HIGH_B_BASE        0x8B0000000ULL // 183 MiB
#define NT01_DRAM_HIGH_B_SIZE        0x0B700000ULL
#define NT01_DRAM_HIGH_C_BASE        0x8C0000000ULL // 5120 MiB (5 GiB contiguous)
#define NT01_DRAM_HIGH_C_SIZE        0x140000000ULL
#define NT01_SPLASH_BASE             0xe3940000ULL
#define NT01_SPLASH_SIZE             0x02b00000ULL
#define NT01_CMD_DB_BASE             0x81c60000ULL
#define NT01_CMD_DB_SIZE             0x00020000ULL

// RPMh APPS RSC DRV2 (verified from NT01 DTB /soc/rsc@17a00000 reg-names drv-2)
#define NT01_RPMH_RSC_DRV2_BASE      0x17a20000ULL
#define NT01_RPMH_RSC_SIZE           0x00010000ULL
#define NT01_RPMH_RSC_TCS_OFFSET     0x0d00u
#define NT01_RPMH_SHARED_TCS         2u

// TSENS v2 thermal controllers (SM8650 delta vs SM8550 0x0c271000..0x0c273000)
#define NT01_TSENS_COUNT             3u
#define NT01_TSENS_SENSORS           16u
#define NT01_TSENS_WINDOW_SIZE       0x00001000ULL
#define NT01_TSENS0_TM_BASE          0x0c228000ULL
#define NT01_TSENS0_SROT_BASE        0x0c222000ULL
#define NT01_TSENS1_TM_BASE          0x0c229000ULL
#define NT01_TSENS1_SROT_BASE        0x0c223000ULL
#define NT01_TSENS2_TM_BASE          0x0c22a000ULL
#define NT01_TSENS2_SROT_BASE        0x0c224000ULL

// CPU EPSS 4-domain topology (verified from NT01 DTB /cpus/cpu@* qcom,freq-domain):
//   d0 (0x17d91000): cpu0-1 (2x Cortex-A520, max 2265600 kHz, LMh SPI 30)
//   d1 (0x17d92000): cpu5-6 (2x Cortex-A720-low, max 2956800 kHz, LMh SPI 31)
//   d2 (0x17d93000): cpu7   (1x Cortex-X4 Prime, max 3302400 kHz, LMh SPI 19)
//   d3 (0x17d94000): cpu2-4 (3x Cortex-A720-high, max 3148800 kHz, LMh SPI 738)
#define NT01_EPSS_DOMAIN_COUNT       4u
#define NT01_EPSS_TOTAL_CPUS         8u
#define NT01_EPSS_D0_CORES           2u
#define NT01_EPSS_D1_CORES           2u
#define NT01_EPSS_D2_CORES           1u
#define NT01_EPSS_D3_CORES           3u
#define NT01_EPSS_D0_SPI             30u
#define NT01_EPSS_D1_SPI             31u
#define NT01_EPSS_D2_SPI             19u
#define NT01_EPSS_D3_SPI             738u
#define NT01_EPSS_L3_BASE            0x17d90000ULL
#define NT01_EPSS_DOMAIN0_BASE       0x17d91000ULL  // cpu0-1: Cortex-A520 (0xd80), max 2265600 kHz
#define NT01_EPSS_DOMAIN1_BASE       0x17d92000ULL  // cpu5-6: Cortex-A720 (0xd81), max 2956800 kHz
#define NT01_EPSS_DOMAIN2_BASE       0x17d93000ULL  // cpu7:   Cortex-X4   (0xd82), max 3302400 kHz
#define NT01_EPSS_DOMAIN3_BASE       0x17d94000ULL  // cpu2-4: Cortex-A720 (0xd81), max 3148800 kHz
#define NT01_EPSS_WINDOW_SIZE        0x00001000ULL
#define NT01_CPU0_MAX_KHZ            2265600u
#define NT01_CPU2_MAX_KHZ            3148800u
#define NT01_CPU5_MAX_KHZ            2956800u
#define NT01_CPU7_MAX_KHZ            3302400u

// Display (native portrait 1800x2880, 10.9-inch ~312 DPI, HX8394D 144Hz video mode)
#define NT01_PANEL_WIDTH             1800u
#define NT01_PANEL_HEIGHT            2880u
#define NT01_PANEL_DPI               312u
#define NT01_PANEL_REFRESH_HZ        144u
#define NT01_MDSS_MDP_BASE           0x0ae00000ULL
#define NT01_MDSS_MDP_SPI            83u            // 0x53
#define NT01_DSI0_BASE               0x0ae94000ULL
#define NT01_DSI0_PHY_BASE           0x0ae36000ULL

// Backlight & LCD bias on QUPv3 I2C HUB SE8 (wrapper 0x009c0000, SE 0x009a0000, GPIO 206/207)
#define NT01_QUP_I2C_WRAP_BASE       0x009c0000ULL
#define NT01_I2C3_BASE               0x009a0000ULL
#define NT01_I2C3_SPI                472u           // 0x1d8
#define NT01_I2C3_SDA_GPIO           206u
#define NT01_I2C3_SCL_GPIO           207u
#define NT01_GCC_I2CHUB_VOTE0_OFF    0x52008u       // gcc_qupv3_i2c_s_ahb_clk (bit 7) + i2c_core (bit 8)
#define NT01_GCC_I2CHUB_VOTE0_MASK   ((1u << 7) | (1u << 8))
#define NT01_GCC_I2CHUB_VOTE1_OFF    0x52010u       // gcc_qupv3_i2c_s8_clk (bit 14)
#define NT01_GCC_I2CHUB_VOTE1_MASK   (1u << 14)
#define NT01_GCC_I2CHUB_CBCR_SAHB    0x23000u       // hwcg bit 1
#define NT01_GCC_I2CHUB_CBCR_CORE    0x23004u
#define NT01_GCC_I2CHUB_CBCR_SE8     0x170e4u
#define NT01_LP8556_ADDR             0x2cu
#define NT01_AW37504_ADDR            0x3eu
#define NT01_BACKLIGHT_MAX_LEVEL     4095u          // 12-bit logical range (DT bl-max-level = 0xfff)
#define NT01_BACKLIGHT_SYSFS_MAX     2047u

// Touch & Pen (Novatek NT36532 Cascade SPI0 under QUPv3_1 wrapper 0x00ac0000)
#define NT01_QUP1_WRAP_BASE          0x00ac0000ULL
#define NT01_GCC_QUP1_VOTE_OFFSET    0x52008u
#define NT01_GCC_QUP1_SE4_VOTE_MASK  ((0xFu << 18) | (1u << 26))
#define NT01_GCC_QUP1_CBCR_CORE2X    0x23154u
#define NT01_GCC_QUP1_CBCR_CORE      0x23144u
#define NT01_GCC_QUP1_CBCR_MAHB      0x2313cu       // hwcg bit 1
#define NT01_GCC_QUP1_CBCR_SAHB      0x23140u       // hwcg bit 1
#define NT01_GCC_QUP1_CBCR_SE4       0x183bcu
#define NT01_TOUCH_SPI_BASE          0x00a90000ULL
#define NT01_TOUCH_SPI_SIZE          0x00004000ULL
#define NT01_TOUCH_SPI_NUM           357u           // 0x165
#define NT01_TOUCH_SMMU_SID          0xa3u
#define NT01_TOUCH_SPI_PIN_MISO      48u
#define NT01_TOUCH_SPI_PIN_MOSI      49u
#define NT01_TOUCH_SPI_PIN_CLK       50u
#define NT01_TOUCH_SPI_PIN_CS        51u
#define NT01_TOUCH_SPI_FUNC          1u
// DTBO[15] /fragment@67/__overlay__/novatek@0 declares only irq-gpio=162 with no
// separate touch reset GPIO; panel reset GPIO 133 belongs to live hx8394d display
// and must not be pulsed by the touch driver.
#define NT01_TOUCH_IRQ_GPIO          162u           // 0xa2 on TLMM GPIO tile 0x0f100000
#define NT01_TOUCH_SPI_MAX_HZ        9600000u       // 0x00927c00
#define NT01_TOUCH_ABS_X_MAX         18000u         // live getevent /dev/input/event7 & event8
#define NT01_TOUCH_ABS_Y_MAX         28800u
#define NT01_TOUCH_FW_SIZE           245760u        // /vendor/firmware/novatek_ts_fw.bin
#define NT01_TOUCH_X_NUM             38u
#define NT01_TOUCH_Y_NUM             60u

// SPMI PMIC Arbiter v7 & physical buttons
#define NT01_SPMI_CORE_BASE          0x0c400000ULL
#define NT01_SPMI_CNFG_BASE          0x0c42d000ULL
#define NT01_SPMI_OBSRVR_BASE        0x0c440000ULL
#define NT01_SPMI_INTR_BASE          0x0c4c0000ULL
#define NT01_SPMI_CHNLS_BASE         0x0c500000ULL
#define NT01_SPMI_PDC_PIN            1u
#define NT01_SPMI_PDC_SPI            481u
#define NT01_PMIC_PON_PPID           0x013u         // PMK8550 PON: bit 7 pwrkey, bit 6 resin
#define NT01_PMIC_VOLUP_PPID         0x18du         // PM8550 GPIO6, active low
#define NT01_PMIC_SDAM_PPID          0x071u         // PMK8550 SDAM reboot reason peripheral
#define NT01_PMIC_REBOOT_CELL        0x48u          // byte 0x48 bits 7:1
#define NT01_PMIC_REBOOT_BOOTLOADER  2u             // reboot into fastboot/bootloader
#define NT01_PMIC_REBOOT_EDL         3u             // reboot into EDL 9008 (pmk8550 mode-edl = 0x03, bits 7:1)
#define NT01_GPIO_SLIDE              182u           // 0xb6, code 0x0f
#define NT01_GPIO_DOCK               0u             // code 0x05

// Audio: 4x AW882xx SmartPA on I2C0 (0x0098c000) + WCD939x on I2C5 (0x00a8c000)
#define NT01_I2C0_BASE               0x0098c000ULL
#define NT01_I2C0_SPI                467u           // 0x1d3
#define NT01_I2C0_SDA_GPIO           70u            // i2chub0_se3_l0
#define NT01_I2C0_SCL_GPIO           71u            // i2chub0_se3_l1
// SM8650 gcc-sm8650.c: i2c_hub_3 (0x98c000) uses GCC_QUPV3_I2C_S3_CLK (BIT(13) @0x52008, CBCR 0x17058, CMD_RCGR 0x1705c)
#define NT01_GCC_I2CHUB_SE3_VOTE_MASK ((1u << 7) | (1u << 8) | (1u << 13)) // s_ahb + core + s3
#define NT01_GCC_I2CHUB_SE3_CBCR     0x17058u
#define NT01_GCC_I2CHUB_SE3_RCG      0x1705cu       // CMD_RCGR; CFG_RCGR at +4 (19.2 MHz BI_TCXO)
// Speaker Secondary TDM (LPAIF_MAIN=0, TDM_SECONDARY=1): 4 slots x 32-bit @ 48 kHz
#define NT01_TDM_SCK_GPIO            126u           // i2s0_sck (TLMM func 1)
#define NT01_TDM_WS_GPIO             129u           // i2s0_ws (TLMM func 1)
#define NT01_TDM_DIN_GPIO            127u           // i2s0_data0 (TLMM func 1)
#define NT01_TDM_DOUT_GPIO           128u           // i2s0_data1 (TLMM func 1)
#define NT01_TDM_TLMM_OFFSET        0x7c000u       // 16 KiB aligned (GPIO124)
#define NT01_TDM_TLMM_SIZE          0x8000u        // through GPIO131; only access the four pins above
#define NT01_AW882XX_COUNT           4u
#define NT01_AW882XX_ADDR0           0x34u
#define NT01_AW882XX_ADDR1           0x35u
#define NT01_AW882XX_ADDR2           0x36u
#define NT01_AW882XX_ADDR3           0x37u
#define NT01_AW_RX_PORT_ID           0x1006u
#define NT01_AW_RX_TOPO_ID           0x1000ff01u
#define NT01_AW_TX_PORT_ID           0x1007u
#define NT01_AW_TX_TOPO_ID           0x1000ff00u
#define NT01_AW_RE_MIN               0x0fa0u
#define NT01_AW_RE_MAX               0x7530u
#define NT01_I2C5_BASE               0x00a8c000ULL
#define NT01_WCD939X_ADDR            0x0eu

// Wi-Fi 7 & Bluetooth (WCN7850 kiwi_v2, PCIe 17cb:1107)
#define NT01_PCIE0_PARF_BASE         0x01c00000ULL
#define NT01_PCIE0_SIZE              0x00004000ULL
#define NT01_PCIE0_PHY_BASE          0x01c06000ULL
#define NT01_PCIE0_PHY_SIZE          0x00002000ULL
#define NT01_PCIE0_DBI_BASE          0x60000000ULL
#define NT01_PCIE0_IATU_BASE         0x60001000ULL
#define NT01_PCIE0_CFG_BASE          0x60100000ULL
#define NT01_PCIE0_BAR0_BASE         0x60400000ULL
#define NT01_PCIE0_BAR0_SIZE         0x00200000ULL
#define NT01_PCIE0_SLV_SPACE         0x04000000u
#define NT01_PCIE0_TCSR_CLKREF_OFF   0x100u
#define NT01_PCIE0_PERST_GPIO        94u
#define NT01_PCIE0_CLKREQ_GPIO       95u
#define NT01_PCIE0_WAKE_GPIO         96u
#define NT01_PCIE0_SID_ROOT          0x1400u
#define NT01_PCIE0_SID_RADIO         0x1401u
#define NT01_WLAN_VENDOR_ID          0x17cbu
#define NT01_WLAN_DEVICE_ID          0x1107u
#define NT01_WLAN_RESET_GPIO         16u            // 0x10
#define NT01_BT_RESET_GPIO           17u            // 0x11
#define NT01_BT_SW_CTRL_GPIO         18u            // 0x12
#define NT01_WLAN_SW_CTRL_GPIO       19u            // 0x13
#define NT01_BT_UART_BASE            0x00898000ULL
#define NT01_BT_QUP2_WRAP_BASE       0x008c0000ULL
#define NT01_BT_UART_SPI             461u           // 0x1cd
#define NT01_BT_WAKE_GPIO            27u            // 0x1b
#define NT01_BT_UART_BAUD            3200000u

// ADSP / SMEM / IPCC / AOSS QMP (SM8650 deltas vs SM8550: IPCC 0x00406000, carveouts 0x9de80000/0x9df00000)
#define NT01_SMEM_BASE               0x81d00000ULL
#define NT01_SMEM_SIZE               0x00200000ULL
#define NT01_TCSR_MUTEX3_BASE        0x01f43000ULL
#define NT01_IPCC_BASE               0x00406000ULL
#define NT01_IPCC_SPI                229u
#define NT01_AOSS_QMP_BASE           0x0c300000ULL
#define NT01_AOSS_QMP_SIZE           0x00000400ULL
#define NT01_ADSP_DTB_BASE           0x9de80000ULL
#define NT01_ADSP_DTB_SIZE           0x00080000ULL
#define NT01_ADSP_SLPI_BASE          0x9df00000ULL
#define NT01_ADSP_SLPI_SIZE          0x04080000ULL
#define NT01_ADSP_PAS_ID             1u
#define NT01_ADSP_DTB_PAS_ID         36u

// USB DWC3 OTG / Host (verified from live NT01 DT & SPMI 0-07 eusb2-repeater@fd00)
#define NT01_DWC3_BASE               0x0a600000ULL
#define NT01_DWC3_SIZE               0x00010000ULL
#define NT01_DWC3_SPI                133u           // 0x85 -> GIC INTID 165
#define NT01_DWC3_SMMU_SID           0x40u
#define NT01_EUSB2_PHY_BASE          0x088e3000ULL
#define NT01_QMP_USB3_PHY_BASE       0x088e8000ULL
#define NT01_TCSR_CLKREF_BASE        0x01ff1000ULL
#define NT01_TCSR_USB3_CLKREF_OFF    0x108u
#define NT01_TCSR_USB2_CLKREF_OFF    0x118u
#define NT01_PM8550B_EUSB2_PPID      0x7fdu
#define NT01_USB_TYPEC_ORIENT_GPIO   29u

// GPU (Adreno 750v2 / gen7-9-1; GMU base delta vs SM8550)
#define NT01_GPU_BASE                0x03d00000ULL
#define NT01_GPU_SIZE                0x00040000ULL
#define NT01_GMU_BASE                0x03d69000ULL  // SM8650 delta (SM8550 is 0x03d6a000)
#define NT01_GMU_SIZE                0x00035000ULL
#define NT01_GPU_SMMU_BASE           0x03da0000ULL
#define NT01_GPU_SMMU_SIZE           0x00040000ULL

// Battery
#define NT01_BATTERY_CAPACITY_MAH    10100u

#endif  // NT01_HARDWARE_H
