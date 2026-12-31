# NT01 双系统架构、芯片性能榨干与最新特性移植说明

本文说明努比亚平板 Pro（`NT01` / `SM8650-AB`，16 GiB RAM，512 GB UFS）在 **Android 15 ↔ macOS 27.3 (`26C5035r`)** 之间的双系统自由切换方案、性能最大化改动，以及与社区最新 SM8650（`limingerf/UniXNU-tb710fu`）和 SM8550（`UniXNU/UniXNU-sheng`）方案的功能对齐进度。

> [!WARNING]
> 当前阶段**严格保持真机只读**，未对平板写入任何分区或属性。本文涉及的任何分区调整或刷写命令，均须在云编译全部通过且离线备份完成后再由你手动执行。

## 1. 是否为双系统方案？如何自由切换？

**是的，整体设计为保留原厂 Android 15 数据的无损双系统方案**，分两个成熟度阶段：

| 阶段 | 启动方式 | Android 数据影响 | 切换回 Android | 当前状态 |
| --- | --- | --- | --- | --- |
| **Stage 1/2（零写入首测，默认）** | `fastboot boot boot.img` 从 RAM 临时引导 | **完全不修改任何分区** | 直接重启即回到原系统 | 已配置完成，待云编译验证后实战 |
| **Stage 2.5（持久化双系统）** | `boot_a` 保留原厂 Android 15，`boot_b` 刷入 UniXNU UEFI `boot.img`；从 `sda12 userdata`（222.1 GiB）尾部无损切出独立 `unixnu` 分区 | Android `userdata` / `metadata` / `super` 完整保留 | UEFI 菜单选 `Restart (Android / Bootloader)`、macOS 内执行 `sudo sysctl kern.nt01_reboot_bootloader=1` 进 Fastboot 后 `--set-active=a`，或依赖 ABL 槽位失败 7 次自动回退槽 A | 分区工具与 `Nt01BootReset` 已就绪；`ShengUfs` + `SourceRootBinding` + 签名根策略待 Stage 3 接入 |

### 无损分区前置条件（已在 NT01 实机只读核实）

- 目标磁盘：`/dev/block/sda`（4096 B 逻辑扇区，共 `61521920` 扇区 / `234.7 GiB`）
- `userdata`（`sda12`）：`first_lba = 3302440`，`last_lba = 61521914`（`222.1 GiB`）
- GPT 槽位：上限 `32` 个，已用 `12` 个，剩余 **`20` 个空闲槽位**，可直接追加独立 `unixnu` 分区
- 切换逻辑：未来接入 `root-partition=unixnu` 后，macOS 只会挂载 `unixnu` 分区，**绝不碰触 Android 的 `userdata`**。
- 详细操作流程使用 UniXNU 官方 `scripts/dual_sys/partition.py`（在 TWRP 下先在线缩小 F2FS `userdata`，再创建尾部 `unixnu` 分区并校验主备 GPT 与 Android 启动）。

## 2. 本轮已落地的芯片性能榨干与系统级优化

对照 `limingerf/UniXNU-tb710fu`（SM8650，macOS 27.3）与 `UniXNU/UniXNU-sheng`（SM8550，macOS 27.3）最新方案，已在本仓库直接移植并适配 NT01 实机 DTB 的功能：

1. **解锁 16 GiB SKU 的高位内存**（此前误用 8 GiB 地图，`window-auto` 的 6 GiB 窗口最终在 0x8AF700000 触发 `dc civac` 外部中止）
   - 在 `MemoryMapLib.c` 补齐实机 `/proc/meminfo`（15,707,852 kB）与 Android early-memory 日志验证的 16 GiB 高位内存四段（`RAM High A` 759 MiB + `RAM High B` 143 MiB + `RAM High` 9216 MiB + `RAM High Tail` 4096 MiB）。
   - `board.toml` 保留 `owned_memory_size = "0x180000000"` 作为回退；`window-auto` 会按 14 GiB 高位跨度自动扩大窗口。`owned_memory_excluded_ranges = 64`、`owned_memory_outside_ranges = 64`、`owned_memory_outside_reserved = ["0xd0000000:0x70000"]`、`loader_inputs = true` 保持不变，并保留 `memory@80000000` 以配合 `ml_adopt_outside_memory()` 吸收低位 `DXE Heap`。
2. **修正 SM8650-AB EPSS 4 域真实映射 + 闭环 `cpufreq=4` 调频与 RPMh DDR 调压**
   - 依据 `nt01.dtb` 修正旧映射错误：`d0` (`0x17d91000`, `cpu0-1` A520)、`d1` (`0x17d92000`, `cpu5-6` A720-low)、`d2` (`0x17d93000`, `cpu7` X4 Prime)、`d3` (`0x17d94000`, `cpu2-4` A720-high)。
   - 新增 `Nt01PowerPolicy.h`、`Nt01Rpmh.{h,c}` 与升级版 `Nt01CpuFreqProbe.cpp`：动态读取 `/cpus/*/reg` MPIDR 映射域，支持 macOS `LowPowerMode`/`HighPowerMode`（`kern.nt01_power_mode` = `0/1/2`）、L3 EPSS 动态频率缩放、以及 10 档 RPMh `SH0`/`MC0`/`ACV` LPDDR5X/LLCC 带宽投票（`cpufreq-ddr=0` 可关闭）。
3. **只读 SM8650 TSENS v2 温控保护 (`Nt01ThermalProbe.cpp`)**
   - 使用实机 DTB 的 SM8650 专属偏移（`TM`: `0x0c228000/9000/a000`，`SROT`: `0x0c222000/3000/4000`），按 `Balanced`/`Saver`/`Performance` 温控包络（93.5°C 紧急钳位）及 DDR 90/85°C 滞回保护联动 `Nt01CpuFreqProbe`，导出 `kern.nt01_temp_{cpu,gpu,ddr}_dc`。
4. **4 个 NT01 内核级性能补丁 (`patches/xnu/`)**
   - `0001`: 内置启动参数回退 (`PE_builtin_boot_args`) + **16-bit 硬件 ASID** (`HAS_16BIT_ASID`, 大幅减少 250+ 进程 TLB 刷新) + `__ARM_AMP__`。
   - `0002`: `nt01_cpu_idle_mach()` 精准空闲统计接口。
   - `0003`: 合法单调非递减 **AMP Edge 调度矩阵**（前台/UI/固定优先级跑大核 A720/X4，后台/UT 跑小核 A520，空闲大核可窃取过载小核队列）。
   - `0004`: PSCI CPU 空闲掉电钩子（配合 `ArmCpu` `armcpu-psci-idle=1`）。
5. **macOS 27.3 体验与低延迟关键修复**
   - `Nt01BootPolicy.c` 内置 `PE_builtin_boot_args[]`：关闭开发核调试开销 (`sched_preemption_disable_debug_mode=0`, `interrupt-masked-debug-mode=0`, `validation_disables=0x11040`)、启用 `timebase-user=1`、`cs-lazy=1`、`boot-payload-release=1`、`acm_fastsim=1`、`disable-watchdogd=1` 与 `vmm-hide=...`（让 App Store / FairPlay / AirPlay / Weather 走物理 Mac 路径）。
   - `board.toml` 添加 24 B 空 `syscfg-v2-data`（消除每次打开 AppKit 应用的 5 秒阻塞）、`sRGB` 色域覆盖（防止 WindowServer 选择 64-bit `'&w4a'`）、`partially-occluded-display = 0`（移除刘海裁剪）、`kern.maxvnodes = 65536`、`vm_compression_limit = 163840`、`vsync=120`、`ca-triple-buffer=1` 与 4 条已验证 `26C5035r` `text_fixups`。
6. **原生关机/重启/Fastboot 切换与看门狗保活 (`Nt01BootReset.cpp`)**
   - 注册 `PE_halt_restart`（PSCI `SYSTEM_OFF` / `SYSTEM_RESET`）、`uefi-watchdog=1` Gunyah 30 秒看门狗保活线程，以及 `kern.nt01_reboot_bootloader`（写 `1` 置位 PMK8550 SDAM `0x071:0x48=2` 并重启进 Fastboot）。

## 3. 尚未移植的 Stage 3 大型子系统（功能路线图）

以下功能在 `TB710FU`（SM8650）/ `sheng`（SM8550）中已跑通，但依赖**专属私有固件提取、额外第三方/大型仓库集成或实机调试闭环**，故保持在 Stage 3 分步接入：

| 子系统 | 社区最新状态 (`TB710FU` / `sheng`) | NT01 当前状态 | Stage 3 所需条件 |
| --- | --- | --- | --- |
| UFS 持久化根卷 + `unixnu` 双系统挂载 | `ShengUfs` + `SourceRootBinding` + `RamBlock` | 已完成 GPT 核实与 `DUAL-BOOT.md` 设计 | 签名根策略（`scripts/policies/macos-27.3-26C5035r/`）+ 实机 TWRP 切分区 + 验证 NT01 `UFSDxe` |
| Adreno 750v2 GPU 硬件加速 | `NativeMetal` V2 (`24d1597`) + 4 管 DPU 零拷贝直出 | `Nt01GpuProbe` 只读探测 (`0x03d69000`) | `gen70900_*` 固件提取 + A750 GMU/SMMU/PM4 后端与 `NativeMetal` bundle |
| DPU 60/120/144 Hz 零拷贝直出 | `VIG0..3` `copy=0` 直出 + 硬件 VBlank IRQ | `NativeLegacyDisplay` GOP + `vsync=120` | 实机确认 NT01 `HX8394D` 竖屏 `1800x2880` 时序与 DSI/INTF 映射 |
| Novatek 触控与手写笔事件上报 | `Tb710fuInput` / `ShengHidInput` 全链路 HID | `Nt01TouchProbe` 只读检测 + `hid-device` ABI | 只读提取 `novatek_ts_fw.bin` 并接入 `ShengHidInput` |
| 4× AW882xx + WCD939x 音频 | ADSP AudioReach 48 kHz + CoreAudio HAL | `Nt01Aw882xx` I2C0 探测 + `Nt01AudioProbe` | 提取 `adsp.mbn`/`adsp_dtb.mbn`/`aw882xx_acf.bin` + ADSP GLINK + HAL 插件 |
| WCN7850 Wi-Fi 7 / 蓝牙 | `Ath12kWifi` + `QcaBluetooth` | `Nt01WcnPower` + PCIe/UART 探测 + `net-ether` ABI | 提取 `kiwi_v2` / BT 固件 + 接入 `Ath12kWifi` 与用户态 `wpa_supplicant` |
| Iris33 视频硬解/硬编 | `vpu33_4v.mbn` + `AppleAVD` / `VtParavirt` | 未接入 | 提取 `vpu33_4v.mbn` + 移植 `Tb710fuIris` |
| ADSP GLINK 电量与充电 / USB3 OTG | `qcom_battmgr` + `AppleSMC` + QMP USB3 5 Gbps | `Nt01BatteryProbe` (10100 mAh) + `Nt01UsbProbe` | 启动 ADSP GLINK 后替换静态电量桩并绑定 `QcomDwc3` (`usb-xdci`/`usb-xhci` ABI) |
