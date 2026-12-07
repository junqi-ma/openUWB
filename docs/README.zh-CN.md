# OpenUWB, 802.15.4a/z 兼容的 UWB 软基带

[English](../README.md) | 简体中文

> [!NOTE]
> **施工告示（Work in Progress）**：本项目目前仍处于积极开发阶段，模块接口、命令行参数与功能仍在持续调整中，暂不承诺 API 稳定性，也不在此处列出性能指标。

## 为什么做 OpenUWB

现有的 UWB 研究大多基于 DW1000、DW3000 等商用专用芯片。这类芯片虽然集成度高，但底层基带固化在硬件与闭源固件中，无法提供足够的修改自由度，限制了研究者对物理层波形、同步与信道估计算法、干扰消除以及协议时序的深入探索。

我们的目标是利用现代大带宽软件无线电（例如 USRP X410、X420）来实现开放的 UWB 软基带（UWB Radio），并在物理层与协议层保持对 IEEE 802.15.4a/z 标准的兼容，使其能够直接与商用标准 UWB 模组（如 NXP、Qorvo、Apple 等）进行互操作。

我们相信，将「大带宽 SDR 的完全可编程性」与「商用标准生态的互操作性」结合起来，能够为 UWB 通信、无线感知（Sensing）、测距（TWR）以及物理层信号处理带来大量新的研究机会。

## 快速上手（无需硬件）

OpenUWB 支持在没有 USRP / UHD 的机器上完成编译、离线 TX→RX 环回与单元测试。

### 1. 安装依赖（Ubuntu 22.04 / Debian）

```sh
sudo apt-get update && sudo apt-get install -y \
  build-essential cmake ninja-build pkg-config \
  libvolk2-dev libboost-test-dev python3
```

*（如需连接 USRP X410/X420 真机，可额外安装 `libuhd-dev` / UHD。）*

### 2. 编译与运行核心测试（`no-uhd` 预设）

```sh
env -u LD_LIBRARY_PATH cmake --preset no-uhd
env -u LD_LIBRARY_PATH cmake --build --preset no-uhd -j
env -u LD_LIBRARY_PATH ctest --preset no-uhd -L "core|rx_sic" -LE "heavy" --output-on-failure -j
```

### 3. 运行离线 TX → RX 环回示例

使用 `openuwb_tx` 生成 737.28 MS/s SC16 波形文件，再用 `openuwb_rx` 离线解调：

```sh
./build/no-uhd/apps/openuwb_tx \
  --sink-file /tmp/openuwb_demo.sc16 \
  --rate 737280000 --code 10 --sync-reps 256 --sfd 4z2 \
  --psdu-hex 418801CAFEBABE112233445566 --pri-ms 5 --pulses 10 --arm-delay-s 0.002

./build/no-uhd/apps/openuwb_rx \
  --replay /tmp/openuwb_demo.sc16 \
  --tone off --sync locked --cir full --fused on --taps eq16 --sic off \
  --print packets --summary 1
```

也可以直接使用 [docker/Dockerfile](../docker/Dockerfile) 在容器中一键构建与测试（`docker build -f docker/Dockerfile -t openuwb .`）。

## 架构与预设概览

OpenUWB 采用严格单向依赖的 C++17 域库分层（`include/openuwb/<domain>/`、`lib/<domain>/`）。Layer-1A（`dsp`、`phy/hrp/{common,tx,rx}`、`sic`、`sensing`）保持绝对纯净（禁止文件、环境变量及线程/互斥锁 I/O），`openuwb_radio` 提供对称 HAL 接口（`IRxStreamSource` / `ITxBurstSink` / `ITrxEchoBackend`），并由 `python3 tools/check_layer_boundaries.py` 强制校验完整 DAG 与命名空间边界。完整模块 DAG、公开/内部头文件边界及 Radio HAL 扩展说明见 [ARCHITECTURE.md](ARCHITECTURE.md)。

```text
Layer 0   support
Layer 1A  support -> dsp -> phy_hrp -> { sic, sensing }
          support -> twr_core -> twr_phy (+ phy_hrp, dsp)
Layer 1B  support -> radio (仅 openuwb_radio 私有链接 UHD)
Layer 2   { support, radio } -> runtime_core
Layer 3   runtime_tx      <- { runtime_core, phy_hrp, dsp }
          runtime_rx      <- { runtime_core, phy_hrp, sic, sensing }
          runtime_sensing <- { runtime_rx, sensing }
```

| 预设 | 用途 |
| --- | --- |
| `no-uhd` | 无硬件 Release 构建（离线回放、环回与全量非硬件 QA） |
| `native-avx2` | 完整 Release 构建（AVX2/FMA 内核，自动探测 UHD） |
| `native-avx512` | 在 AVX2/FMA 基线上启用 AVX-512 宽内核 |
| `dev-avx2` | 日常开发预设（关闭实验目标，快速 `rx_sic` 闭环） |
| `dev-rx` / `dev-tx` / `dev-twr` / `dev-radar` | 单功能域共享库开发预设 |
| `scalar-debug` | Debug 构建并关闭手写 SIMD 内核 |
| `asan-ubsan` | Debug 构建并启用 AddressSanitizer + UndefinedBehaviorSanitizer |

## 核心进展时间线

- **2026-08 — 实时解调、商用设备互操作与按窗重采样架构**
  - 确立原生采样率（737.28 MS/s）按窗截包 + PDU 级 `65/48` 多相重采样（998.4 MS/s 工作采样率）的主架构，打通未知起点盲捕获、周期锁定以及真实 QM35825 / DW1000 信号解调。
  - 完成 HRP BPRF 解调（前导码、SFD 搜索、CFO 补偿等）与 MATLAB 参考实现对齐。
- **2026-09 — X410 定时回波 CIR 感知、双 TX 干扰与 DPDK**
  - 在 USRP X410（CG400 / CG600）上打通定时回波与逐 repetition CIR 实时输出、运行时扫频/跳频及 UHD DPDK 高速传输支持。
  - 实现 C++ 双通道定时发射（感知信号 + 同步干扰信号）与连续 Buffer 调度架构。
- **2026-09 ~ 2026-10 — SS-TWR / DS-TWR 协议核心与离线原生 PHY 闭环**
  - 交付独立于硬件的 TWR 配置契约、ToF 数学库（已与 MATLAB oracle 对齐）、SS/DS-TWR 离线协议状态机（FSM）与原生 PHY 闭环仿真（硬件测距尚未实现）。
- **2026-11（中旬）— 低 SNR 解调、SIMD 稀疏相关与 SIC 管线统一**
  - 完成低 SNR 捕获与解调优化（折叠同步、SFD 离散符号网格救援、BPM 软判决等），并新增 AVX2 / AVX-512 稀疏三元相关加速内核。
  - 将单包连续干扰消除（SIC：解码 → CIR 估计 → 波形重构 → 相减）与标准解调管线统一（待进一步接入实时调度运行时）。
- **2026-11-20 — 去 GNU Radio 化与 OpenUWB 架构重构（Phase 0–4）**
  - 剥离 GNU Radio 运行时依赖（历史适配器归档至 `archive/gnuradio-adapter`），将原生 C++17 / UHD 工程提升至仓库根目录。
  - 项目正式更名为 **OpenUWB**，确立 `openuwb` 命名空间与单向依赖的模块化域库（`support → dsp → phy_hrp → {sic, sensing, twr_core}`，由 `openuwb_radio` 隔离 UHD、`openuwb_runtime` 统一组装），并切换为 `openuwb_*` 应用入口。
- **2026-11-21 — `openuwb_rx` 接入 SIC 与构建体系加速**
  - 将前导/Ipatov SIC 接入 `openuwb_rx`（`--sic`，默认关闭零分配、开启 fail-open），补齐经验稳态 L1 向量化与截断 SFD 救援（离线回放验证）。
  - 全预设切换为 Ninja，引入 PCH、`ccache`/`mold` 自动探测、重型头文件声明/实现解耦及按域裁剪开发预设（`dev-rx` / `dev-tx` / `dev-twr` / `dev-radar`）。
- **2026-11-24 — RX 前端与解调管线全面重构与加速（离线回放）**
  - 重构 HRP 解调核心阶段：Stage-1 Timing（局部 `K=4` 折叠快路径与稀疏锚点拟合）、Stage-2 CFO（解耦 SIMD 符号采样与复数域 ML 估计器）、Stage-3 SFD（软极性、低门限搜索与增量补旋）。
  - 新增 250 MHz 信道化 `65/48` 重采样滤波器（`--taps ch250_eq16/24/32/48`）、折叠前导码互相关捕获前端（`--acq-mode xcorr`）以及整段 AVX2 + 锁后静默期按需固定单音消除（`skip_samples` + `--tone-when-locked window`，配合 `--autocorr-when-locked suspend`）；以上均为离线 DW3000 实采回放验证（尚未上板）。
- **2026-11-25 — 解调链路无用回退清理与 Stage-1 Timing 统一 CIR 累加架构（离线回放）**
  - 清理 SFD、Payload 与 Timing 中的死代码及冗余回退分支，并在引入 SFD 物理一致性门控（`sync_before_sfd_ok`）与 `TargetLockCore::Verify` 异常脱困重捕后正式退役影子稠密 CFO 网格。
  - 将 Stage-1 Timing（`uwb_demod_timing.cc`）收敛为单一 4 阶段零分配 CIR 累加流水线（Overlap-Core `K_g=2` 相干折叠、逐组归一化非相干 CIR 累加、SFO-safe 渐进早退、Hard-Sign O(M) 矩形变点定位与鲁棒锚点拟合），完成多场景离线 ABBA 回放验证（尚未上板及逐样点 MATLAB 交叉验证）。
- **2026-12-05 ~ 2026-12-06 — 原生 TX / Radar 流水线、统一稀疏波形合成框架与主干加固（软件回环）**
  - 基于统一复数 CIR（`SyncCirCore` / `CirRecord`）与 UCR4/UCR5/JSONL 输出落地原生 C++17 `openuwb_tx`（含 `openuwb_tx_runtime`）与 `openuwb_radar`（单站回波与双站接收）应用，并收口 `support`、`dsp`、`phy_hrp`、`sic`、`sensing`、`radio`、`tx_runtime`、`runtime` 单向分层依赖。
  - 实现独立发射机每帧实时生成（`mod::generate_pulse_events()`、`dsp::TxSparseSynth` 65 相位 L1D 分块 AVX2 核、融合 SC16 量化、前缀快照、数字 CFO NCO、多模式动态帧源及预分配 `TxSlotPool` 多 worker 调度），将 TX 与离散 CIR SIC 统一至共享 `dsp::sparse_pulse_kernels`，并完成一轮核心缺陷修复与回归单测补齐（均为软件/回环验证，尚未上板）。
- **2026-12-07 — Baseband/Runtime 统一重构、Layer-1A 纯化与架构门禁加固（软件/回放验证）**
  - 将连续流接收主循环收拢至 `runtime::rx::ContinuousRxEngine`（供薄壳 `openuwb_rx` 与 `BistaticRadarEngine` 复用），拆分 `ScheduledRxEngine`（`Sc16WindowRingPool`）与 TX 帧源（`frame_source_{static,stream,factory}.cc`），并在 `openuwb_sic` 中统一参考模板构建。
  - 彻底纯化 Layer-1A 基带层（`dsp`/`phy`/`sic`/`sensing`）：移除 `RationalResamplerLmCore` 与 `PeriodicLockTracker` 内部线程池与互斥锁（`LockFeedbackQueue` 上移至 `runtime::rx`），清零基带文件/`getenv` I/O，结构化拆解 `HrpDemodConfig`（`frame`/`timing`/`cfo`/`cir`/`decode` 及正交枚举 `CmfPathMode`/`CfoRefitMode`），并将 20 个旧 RX 头合并至 `phy/hrp/rx/detail/stage_*.h` + `lib/phy/hrp/rx/stage_*.cc`。
  - 全仓命名空间归一为 `support`、`dsp`、`hrp::{tx,rx,codec}`、`sic`、`sensing`、`radio`、`runtime::{tx,rx,sensing}`，对称正名 `openuwb_radio` 接口（`IRxStreamSource`/`ITxBurstSink`/`ITrxEchoBackend`），统一 `#pragma once` 守卫并清零 PCH 警告，同时升级 `tools/check_layer_boundaries.py` 强制校验完整 DAG、Layer-1A 纯度与 `detail/` 隔离（DSP 数学核逐位等价；软件/回放验证通过，尚未上板及逐样点 MATLAB 验证）。

## 当前仓库导航

如果你希望了解当前的构建方式或完整开发细节，可以参考以下文档：

- 运行时资源（随包安装的重采样滤波器系数与前导模板）：`data/`（安装至 `share/openuwb/`）
- 单元/集成测试夹具：`testdata/`（可选大文件索引见 `testdata/MANIFEST.json`，可通过 `python3 tools/fetch_datasets.py --list` 查看或恢复）
- 贡献指南：[.github/CONTRIBUTING.md](../.github/CONTRIBUTING.md)
- 变更日志：[CHANGELOG.md](CHANGELOG.md)
- 容器化构建：[docker/Dockerfile](../docker/Dockerfile)
- 构建与运行说明：[原生 UHD/C++ 构建使用说明](原生UHD与C++构建使用说明.md)
- 完整开发状态：[开发状态](开发状态.md)
- 更多文档索引：[docs/README.md](README.md)
