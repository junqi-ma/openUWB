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

OpenUWB 采用严格单向依赖的 C++17 域库分层（`include/openuwb/<domain>/`、`lib/<domain>/`）。Layer-1A（`dsp`、`phy/hrp/{common,tx,rx}`、`sic`、`sensing`）保持绝对纯净（禁止文件、环境变量及线程/互斥锁 I/O），`openuwb_radio` 提供对称 HAL 接口（`IRxStreamSource` / `ITxBurstSink` / `ITrxEchoBackend`）与多 USRP `RadioDeviceCapabilities` 能力上报（支持任意有限正采样率 + 严格硬件回读），并由 `python3 tools/check_layer_boundaries.py` 强制校验完整 DAG 与命名空间边界。完整模块 DAG、公开/内部头文件边界及 Radio HAL 扩展说明见 [ARCHITECTURE.md](ARCHITECTURE.md)。

```text
Layer 0   support
Layer 1A  support -> dsp -> phy_hrp -> { sic, sensing }
          （twr 层位保留；原型已归档至 archive/twr-prototype）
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
| `dev-rx` / `dev-tx` / `dev-radar` | 单功能域共享库开发预设 |
| `scalar-debug` | Debug 构建并关闭手写 SIMD 内核 |
| `asan-ubsan` | Debug 构建并启用 AddressSanitizer + UndefinedBehaviorSanitizer |

## 核心进展时间线

- **2026-08 — 实时解调与商用设备互操作**：确立 `737.28 MS/s` 按窗截包 + `65/48` 多相重采样（`998.4 MS/s`）主架构，打通未知起点盲捕获、周期锁定与 QM35825/DW1000 解调（与 MATLAB 参考对齐）。
- **2026-09 ~ 2026-10 — X410 CIR 感知、双 TX 干扰与离线 TWR 核心**：在 USRP X410 上打通定时回波 CIR 感知、DPDK 与双 TX 同步干扰；交付硬件无关的 SS/DS-TWR 协议状态机、ToF 数学库（MATLAB oracle 对齐）与离线 PHY 闭环（硬件测距待实现）。
- **2026-11 — 原生 C++17 重构（OpenUWB）、SIC 接入与 RX 加速**：剥离 GNU Radio（归档至 `archive/gnuradio-adapter`），建立单向 `openuwb::*` 域库与 Ninja+PCH 构建体系；`openuwb_rx` 接入 fail-open 前导/Ipatov SIC，统一 Stage-1 Timing CIR 累加流水线，并新增折叠互相关捕获与按需固定单音消除（离线回放验证）。
- **2026-12-05 ~ 2026-12-06 — 原生 TX/Radar 流水线与实时稀疏波形合成**：交付原生 `openuwb_tx` 与 `openuwb_radar`（单站/双站，统一 `CirRecord`/UCR5 输出），实现每帧实时稀疏发射合成（65 相位 L1D 分块 AVX2 核、融合 SC16 量化、前缀快照与 `TxSlotPool` 多 worker 调度，软件回环验证）。
- **2026-12-07 — Pure Layer-1A 基带与统一 Runtime 架构**：彻底纯化 Layer-1A（`dsp`/`phy`/`sic`/`sensing` 零 I/O 与零内部线程），完成 `phy/hrp/tx`（三阶段 API）与 `phy/hrp/rx`（`DemodConfig`、`detail/` 瘦身）重构，统一 `runtime/{core,rx,sensing,tx}`（`ContinuousRxEngine`、`ScheduledRxEngine`、`MonostaticRadarEngine`、`BistaticRadarEngine`、`TxEngine`、`BoundedSlotPool`）及静态门禁（软件/回放验证；尚未上板及逐样点 MATLAB 验证）。
- **2026-12-08 — 多 USRP Radio 层重构**：新增 `RadioDeviceCapabilities` / `RadioDeviceModel` / `RadioTransportTuning`，解耦 `openuwb_radio` 的 X410 采样率硬编码（放开任意正采样率 + 严格硬件回读），抽取私有 `UhdDeviceSession` 与 `UhdTxAsyncMonitor`，分离 Fake 测试后端实现，并增补 `[UHDNS]` 静态门禁（纯软件/无 UHD 验证；UHD 启用路径与上板待核验）。
- **2026-12-09 — TWR 原型归档**：将 SS/DS-TWR 原型（116 个文件）完整移至分支 `archive/twr-prototype`（标签 `archive/twr-prototype-2026-12`）；`main` 仅在 `docs/twr/`、`include/openuwb/twr/`、`lib/twr/` 保留目录占位，`twr` DAG 层位保留供后续重新实现。

## 当前仓库导航

如果你希望了解当前的构建方式或完整开发细节，可以参考以下文档：

- 运行时资源（随包安装的重采样滤波器系数与前导模板）：`data/`（安装至 `share/openuwb/`）
- 单元/集成测试夹具：`testdata/`（可选大文件索引见 `testdata/MANIFEST.json`，可通过 `python3 tools/fetch_datasets.py --list` 查看或恢复）
- 贡献指南：[.github/CONTRIBUTING.md](../.github/CONTRIBUTING.md)
- 变更日志：[CHANGELOG.md](CHANGELOG.md)
- 容器化构建：[docker/Dockerfile](../docker/Dockerfile)
- Runtime 架构设计原理与开发规范：[Runtime 架构设计原理与开发规范](design/Runtime架构设计原理与开发规范.md)
- 构建与运行说明：[原生 UHD/C++ 构建使用说明](guides/原生UHD与C++构建使用说明.md)
- 完整开发状态：[开发状态](开发状态.md)
- 更多文档索引：[docs/README.md](README.md)
