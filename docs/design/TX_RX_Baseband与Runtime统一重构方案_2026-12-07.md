# OpenUWB 全栈破坏性重构蓝图：高内聚 Baseband 与对称 Runtime 统一架构

- **日期**：2026-12-07
- **文档性质**：架构重构唯一执行蓝图（供后续编码 Agent 按阶段直接落地）
- **核心导向**：**高内聚、低耦合、符合标准 SDR 收发机信号链直觉、彻底清除历史迭代包袱**
- **重构策略**：**内部 C++ 架构/模块边界/类名/命名空间做彻底的破坏性重构（不留过渡兼容别名）**；**底层 DSP/解调数学核逐位等价、实时热路径零分配契约与已交付 CLI 外部行为 100% 保持不变**。

---

## 0. 实施状态（2026-12-07 补齐收口记录）

本蓝图已按阶段全部落地于当前工作区（基于 `main`），逐项修改与验证结果如下：

| 阶段 | 状态 | 主要结果 |
| :--- | :--- | :--- |
| Phase 1 死代码清创 + `support` / `runtime_core` | 已完成 | 删除僵尸调度代码，`grid_math.h`、`BurstScheduleGrid`、`ResourceLocator`、`BoundedSlotPool`、`WorkerAffinity` 就位 |
| Phase 2 `dsp` 纯化 + `phy/hrp` 收发解耦 | 已完成 | `WaveformSynthesizer` 纯内存合成；`HrpDemodConfig` 结构拆解（`HrpFrameParams` / `TimingConfig` / `CfoConfig` / `CirConfig` / `DecodeConfig` + `CmfPathMode` / `CfoRefitMode`）、移除 `Options::normalized()`；20 个旧头合并至 `detail/`（7 个内部头）且 `uwb_demod_*.cc` 迁移拆分为 `lib/phy/hrp/rx/stage_*.cc` |
| Phase 3 Runtime 引擎收拢与大文件拆分 | 已完成 | `ContinuousRxEngine`、`RxBurstProcessor` 就位；`uwb_tx_frame_source.cc` 拆分为 `frame_source_{static,stream,factory}.cc`；`build_sic_reference_templates` 下沉 `openuwb_sic`；`bistatic_radar_engine.cc` 改用 `runtime::load_binary_vector`；`ScheduledRxEngine` 保留独立 `65/32` 与 sensing CIR 路径（见 §8 说明） |
| Phase 4 命名空间/类名/头文件护栏 | 已完成 | 全仓消除 `rxopt`、`hrp::rx::core`、`experiment`、`openuwb::core` 残留；`openuwb_radio` 文件与接口对称正名（`IRxStreamSource`/`ITxBurstSink`/`ITrxEchoBackend`）；`tone_cancel_source.{h,cc}` 正名；全仓 `include/openuwb/` 统一 `#pragma once` |
| Phase 5 门禁升级与全预设交付 | 已完成 | `check_layer_boundaries.py` 补齐全部 5 项漏检及 `#pragma once` 护栏；`openuwb_twr_core` 移出 SIMD PCH 复用后 `dev-twr`/`native-avx512` 均 0 `-Winvalid-pch` 警告；`native-avx2`、`no-uhd`、`install_consumer`、`scalar-debug` 全绿 |

**跨预设交付验证记录与范围边界**：

- `python3 tools/check_layer_boundaries.py`：`OK`。
- `native-avx2`：`295/295` 全量编译通过；`ctest -E "uwb_qa_uwb_uhd_backend_device.cc|uwb_qa_native_install_consumer" -LE "heavy"` **91/91 通过**；临时前缀安装 + `run_native_install_consumer.sh` 输出 `ALL OK`。
- `no-uhd`：`264/264` 全量编译通过；`ctest -LE "heavy"` **91/91 非跳过测试全通过**（`uwb_qa_native_install_consumer` 按空前缀约定跳过）。
- `native-avx512`：`287/287` 全量编译 0 错误、0 `-Winvalid-pch` 警告（无 AVX-512 硬件仅编译核验）。
- `dev-twr`：`83/83` 编译 0 错误、0 `-Winvalid-pch` 警告。
- `scalar-debug`：优化 `sync_kernels.h` 标量 `real_template_dot_*` 与 `qa_uwb_radar_timing_core.cc` 循环分配后，`uwb_qa_uwb_radar_timing_core.cc` 从 >180s 降至 **15.19s**，`ctest -L "core|rx_sic|twr|sensing" -LE "heavy"` **59/59 全通过**。
- 本轮未上板、未做 MATLAB 逐样点验证、未做新一轮 ABBA 性能回归；`ScheduledRxEngine` 因承载 `65/32` 重采样与 `radar_cir_one` / `cir_sink` 专用提取，与连续流 `RxBurstProcessor` 保持明确分工边界；`cir_sink.{h,cc}` 保持紧凑实现（152L/550L），未作过度拆分。

---

## 1. 现状深层病灶诊断（为什么必须做破坏性重构）

尽管仓库已完成库级单向无环图（DAG）初步切分，但受多轮快速性能优化与功能叠加影响，现有代码在模块内聚度、接口耦合度与概念清晰度上仍存在 **7 大结构性病灶**，仅靠移动文件无法根治：

1. **近 2,000 行历史僵尸代码混迹核心目录，接收前端“四世同堂”**：
   - `include/openuwb/runtime/rx/qm35_acquisition_tracker.h`（524 行）中的 `Qm35AcquisitionTracker` 在全仓生产代码与测试中**已是 0 处实例化的死代码**；外部文件包含它仅仅是为了调用文件头顺手写的 20 行采样率换算函数 `map_obs_sample_to_native()`。
   - `include/openuwb/runtime/rx/scheduled_extractor_core.h`（550 行）与 `lib/runtime/rx/uwb_scheduled_extractor_core.cc`（885 行）中的 `ScheduledWindowCore`（GNU Radio 遗留块核）和初代 `ScheduleLockTracker` 同样**全仓 0 处调用**；`target_lock_core.h` 包含它仅为了调用 8 行纯算术公式 `predicted_start_sample()`。
   - 盲捕获前端散落在 4 处：`dsp/detector_core.h`（滑动能量门限状态机）、`runtime/rx/live_acquisition.h`（延迟自相关）、`runtime/rx/preamble_xcorr_acquisition.h`（折叠前导互相关）、以及误置于 `dsp/` 却处于 `openuwb::live` 命名空间且硬编码解析 CLI 字符串 `--autocorr-when-locked` 的 `dsp/autocorr_gate.h`。
2. **Runtime RX 存在“三套平行多线程流水线”，真正的主连续接收引擎竟散落在 `apps/` 并被雷达复制粘贴**：
   - 主力接收程序 `openuwb_rx` 的核心流式引擎（RingBuffer + 盲捕获 + `TargetLockCore` + 槽位池 + 多线程解调）全部塞在 `apps/live_rx_session.cc`（1,435 行）中；
   - `lib/runtime/sensing/uwb_bistatic_rx_pipeline.cc`（980 行）因无法复用 `apps/` 代码，将整套 RingBuffer + 捕获 + 锁相 + 槽位池循环**原样复制粘贴了一遍**；
   - `lib/runtime/rx/scheduled_pipeline.cc`（`UhdSc16Pipeline`，2,530 行）又独立维护了一套缓冲池与“重采样 + SIC + 解调 + CIR” Worker 循环。
   - 单窗口信号处理核同样分裂为 `live::PacketProcessor`、`UhdSc16Pipeline::dsp_consumer_loop` 与 `experiment::FastRxPipeline` 三份。
3. **`TxWaveformBuilder` 伪纯基带：混杂磁盘路径搜索、环境变量与文件直读 I/O**：
   - `lib/runtime/tx/uwb_tx_waveform_builder.cc` 内部直接调用 `std::getenv`、遍历十余个相对路径查找系数文件、用 `std::ifstream` 读盘，甚至支持 `cfg_.input_file` 直接读取 `.sc16`/`.cf32` 波形文件绕过调制器；
   - 导致 `openuwb_radar` 与单站回波测试仅仅为了合成发射波形，被迫链接整个 `openuwb_runtime_tx`，且全仓在 4 个不同 `.cc` 里重复手写了 4 套系数文件寻址逻辑。
4. **单包解调器被“历史主流程 + `rx_*_opt` 补丁”切碎，且被 544 行上帝配置类 `Qm35825Profile` 锁死**：
   - `include/openuwb/phy/hrp/rx/` 平铺 23 个头文件，同一物理阶段裂成 `demod_*` 与 `rx_*_opt` 两套头文件（如 `demod_cfo.h` + `rx_cfo_opt.h` + `rx_phase_sfo.h`）；
   - `include/openuwb/phy/hrp/common/profile.h` 中的 `Qm35825Profile` 绑定特定商用芯片型号名，把**收发共享的空中接口标准参数**与 **40+ 个纯接收机内部门限/实验布尔开关**揉成一个大泥球，甚至需要 `FastRxPipeline::Options::normalized()` 专门修补布尔开关之间的隐式级联矛盾。
5. **`live_packet_processor.h` 职责混绑与 `phy_hrp` ↔ `sic` 依赖陷阱**：
   - 同一个头文件混放了纯运行时多线程池 `PacketSlotPool` 与包含 `SicUnified` 的单包处理类 `PacketProcessor`；由于 `openuwb_sic` 依赖 `openuwb_phy_hrp`，若盲目下沉会制造循环依赖。
6. **`radio/`、`runtime/core/` 与 `dsp/` 职责越界**：
   - 通用通信发射管线 `TxPipelineConfig` 的定时调度配置居然引用 `radio/echo_scheduler_core.h` 中的 `echo::EchoSchedulerConfig`（把纯有理数节拍网格数学放进了硬件驱动层并冠以雷达回波 `echo` 之名）；
   - `runtime/core/config.h` 是 16 行空壳转发头，而真正的公共运行时基建（资源定位器、通用有界槽位池、线程绑核与就绪屏障）却散落在各业务管线重复造轮子；
   - `dsp/` 中混入了感知 HRP 帧前缀（`SYNC+SFD+STS`）的 `tx_sparse_synth.h`、`tx_pulse_event.h` 与感知 `1016` 符号周期的 `preamble_verifier_sc16.h`。
7. **命名空间“八国联军”与芯片/硬件名污染**：
   - 同一调用链横跨 `openuwb::core`（大杂烩）、`dsp`、`mod`、`tx`、`demod`、`demod::core`、`rxopt`、`live`、`pipeline`、`experiment`、`uhd`、`echo`、`radar`、`radar_meta` 共 14 个命名空间；
   - 通用算法类/文件名残留 `Qm35*`、`dw3000`、以及把离线回放同样使用的定窗引擎命名为 `UhdSc16Pipeline`。

---

## 2. 新总体架构方案与阶段规划

### 2.1 标准 SDR 收发机端到端信号链蓝图

重构后的代码结构必须让任何无线通信/雷达工程师一眼看懂信号流向，TX 与 RX 严格对称：

```mermaid
flowchart LR
    subgraph TX_CHAIN["TX 发射信号链"]
        direction LR
        T_CLI["apps/openuwb_tx (薄壳 CLI)"] --> T_SRC["runtime::tx::ITxFrameSource (Static/File/Stdin/UDP/JSONL)"]
        T_SRC --> T_ENG["runtime::tx::TxEngine (BoundedSlotPool + BurstScheduleGrid)"]
        T_ENG --> T_SYN["hrp::tx::WaveformSynthesizer (FrameParams → Mod/Sparse → 48:65/32:65 → SC16)"]
        T_SYN --> T_SINK["radio::ITxBurstSink (UHD / File / Fake)"]
    end

    subgraph RX_CHAIN["RX 接收信号链（通信与双站感知统一底座）"]
        direction LR
        R_SRC["radio::IRxStreamSource (UHD / Replay)"] --> R_TONE["runtime::rx::ToneCancelSource (可选流式单音消除)"]
        R_TONE --> R_ENG["runtime::rx::ContinuousRxEngine (盲捕获+锁相) 或 ScheduledRxEngine (定窗)"]
        R_ENG --> R_FE["hrp::rx 前端状态机: DelayAutocorr / FoldedPreamble + ScanGate + PeriodicLockTracker"]
        R_ENG --> R_PROC["runtime::rx::RxBurstProcessor: 65:48 Resample → 可选 SIC (fail-open) → BurstDemodulator"]
        R_PROC --> R_OUT["有序输出汇: ConsoleReporter / ICirSink / BistaticRadarEngine"]
    end
```

### 2.2 五层严格单向 DAG 与 `目录 == Target == Namespace` 同构总表

重构后全仓严格执行 **目录路径、CMake 库目标、C++ 命名空间 1:1 映射**，彻底废除历史杂乱命名空间：

```mermaid
flowchart TB
    L0["Layer 0 · openuwb_support (openuwb::support) — SIMD / 计时 / 日志 / 采样率 / BurstScheduleGrid"]

    subgraph L1A["Layer 1A · 纯算法与物理层协议（零线程 / 零文件与环境变量 I/O / 零硬件）"]
        DSP["openuwb_dsp (openuwb::dsp) — 有理重采样 / 通用 FIR / CFO 旋相 / 单音核 / SC16 量化 / 稀疏核"]
        subgraph PHY["openuwb_phy_hrp (openuwb::hrp)"]
            PHY_C["hrp (common/) — HrpFrameParams, 编解码, 网格算术, CIR 结构与提取"]
            PHY_T["hrp::tx (tx/) — HrpModulator, 脉冲事件, 稀疏合成, WaveformSynthesizer"]
            PHY_R["hrp::rx (rx/) — 捕获器(acq/) + PeriodicLockTracker + 6 阶段 BurstDemodulator + detail/"]
            PHY_C --> PHY_T
            PHY_C --> PHY_R
        end
        SIC["openuwb_sic (openuwb::sic) — 前导/整包串行干扰消除"]
        SENS["openuwb_sensing (openuwb::sensing) — Header-only 雷达 CIR / SFD / 定时评估核"]
        TWR_C["openuwb_twr_core (openuwb::twr) — 纯协议帧与 ToF 数学（零 PHY/DSP 依赖）"]
        TWR_P["openuwb_twr_phy (openuwb::twr) — 原生采样率 TWR 闭环仿真"]
    end

    L1B["Layer 1B · openuwb_radio (openuwb::radio) — 唯一 PRIVATE 链接 UHD：IRxStreamSource / ITxBurstSink / ITrxEchoBackend"]

    L2["Layer 2 · openuwb_runtime_core (openuwb::runtime) — ResourceLocator / BoundedSlotPool / WorkerAffinity / TimedRxPlan / DumpIO"]

    subgraph L3["Layer 3 · 对称多线程运行时编排层"]
        RT_TX["openuwb_runtime_tx (openuwb::runtime::tx) — ITxFrameSource + TxEngine"]
        RT_RX["openuwb_runtime_rx (openuwb::runtime::rx) — RxBurstProcessor + ContinuousRxEngine + ScheduledRxEngine + ToneCancelSource + ICirSink"]
        RT_SENS["openuwb_runtime_sensing (openuwb::runtime::sensing) — MonostaticRadarEngine + BistaticRadarEngine + RadarControl"]
    end

    L4["Layer 4 · apps/ — openuwb_tx / openuwb_rx / openuwb_radar / openuwb_pipeline_runner / openuwb_capture"]

    L0 --> DSP --> PHY
    PHY --> SIC
    PHY --> SENS
    L0 --> TWR_C --> TWR_P
    PHY --> TWR_P
    DSP --> TWR_P
    L0 --> L1B
    L0 --> L2
    L1B --> L2
    L2 --> RT_TX
    PHY_T --> RT_TX
    DSP --> RT_TX
    L2 --> RT_RX
    PHY_R --> RT_RX
    SIC --> RT_RX
    SENS --> RT_RX
    RT_RX --> RT_SENS
    PHY_T --> RT_SENS
    SENS --> RT_SENS
    RT_TX --> L4
    RT_RX --> L4
    RT_SENS --> L4
    TWR_P --> L4
```

| 层级 | 头文件目录 | 源码目录 | CMake 目标（导出名） | 唯一 C++ 命名空间 | 核心职责边界 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **L0** | `include/openuwb/support/` | `lib/support/` | `openuwb_support` (`openuwb::support`) | `openuwb::support` | 基础类型、SIMD 能力、计时、日志、采样率契约、整数有理周期网格 `BurstScheduleGrid` |
| **L1A** | `include/openuwb/dsp/` | `lib/dsp/` | `openuwb_dsp` (`openuwb::dsp`) | `openuwb::dsp` | **纯数学/信号算子**（不知晓 802.15.4z/Ipatov/BPM）：重采样、FIR、CFO 旋相、单音消除核、量化、稀疏核 |
| **L1A** | `include/openuwb/phy/hrp/` | `lib/phy/hrp/{common,tx,rx}/` | `openuwb_phy_hrp` (`openuwb::phy_hrp`) | `openuwb::hrp`<br>`openuwb::hrp::tx`<br>`openuwb::hrp::rx` | **纯内存 HRP 物理层基带**：帧参数、调制与纯内存波形合成、盲捕获、周期锁相环、6 阶段解调器 |
| **L1A** | `include/openuwb/sic/` | `lib/sic/` | `openuwb_sic` (`openuwb::sic`) | `openuwb::sic` | 纯内存串行干扰消除（依赖 `phy_hrp` 原语，严禁反向被 `phy_hrp` 依赖） |
| **L1A** | `include/openuwb/sensing/` | *(header-only)* | `openuwb_sensing` (`openuwb::sensing`) | `openuwb::sensing` | 纯内存雷达 CIR 估计、杂波抑制与脉冲定时核 |
| **L1A** | `include/openuwb/twr/` | `lib/twr/` | `openuwb_twr_core` / `openuwb_twr_phy` | `openuwb::twr` | 双向测距协议状态机、帧编解码与原生 PHY 闭环测试 |
| **L1B** | `include/openuwb/radio/` | `lib/radio/` | `openuwb_radio` (`openuwb::radio`) | `openuwb::radio` | 流式接收源 `IRxStreamSource`、突发发射汇 `ITxBurstSink`、同拍收发 `ITrxEchoBackend` 及 UHD/File/Fake 后端 |
| **L2** | `include/openuwb/runtime/core/` | `lib/runtime/core/` | `openuwb_runtime_core` (`openuwb::runtime_core`) | `openuwb::runtime` | `ResourceLocator`、`BoundedSlotPool`、`WorkerAffinity`、`TimedRxPlan`、`ScheduledDumpIo` |
| **L3** | `include/openuwb/runtime/tx/` | `lib/runtime/tx/` | `openuwb_runtime_tx` (`openuwb::runtime_tx`) | `openuwb::runtime::tx` | 外部帧源（文件/UDP/Stdin/队列）+ 多线程 `TxEngine` |
| **L3** | `include/openuwb/runtime/rx/` | `lib/runtime/rx/` | `openuwb_runtime_rx` (`openuwb::runtime_rx`) | `openuwb::runtime::rx` | `RxBurstProcessor` + `ContinuousRxEngine` + `ScheduledRxEngine` + `ToneCancelSource` + `ICirSink` |
| **L3** | `include/openuwb/runtime/sensing/` | `lib/runtime/sensing/` | `openuwb_runtime_sensing` (`openuwb::runtime_sensing`) | `openuwb::runtime::sensing` | `MonostaticRadarEngine`（直调 `hrp::tx`，零 `runtime_tx` 依赖）+ `BistaticRadarEngine`（复用 `ContinuousRxEngine`）+ `RadarControl` |
| **L4** | `apps/` | `apps/openuwb_{tx,rx,radar}/` 等 | 各可执行文件 | *(匿名或 `openuwb::app`)* | 纯薄壳：CLI 解析、信号处理、格式化输出（严禁驻留核心信号链或线程池逻辑） |

### 2.3 五阶段原子执行规划（推荐落地顺序）

为避免数万行一次性改动引发难以定位的回归，编码 Agent **必须严格按以下 5 个原子阶段顺序推进**，每个阶段结束时必须编译通过且对应域 CTest 全绿：

- **Phase 1（死代码清创 + L0 `support` / L2 `runtime_core` 基础设施就位）**：
  删除 ~2,000 行僵尸代码（`Qm35AcquisitionTracker`、`ScheduledWindowCore`、`ScheduleLockTracker` 及空壳头），提炼 `grid_math.h`；下沉采样率常量与 `BurstScheduleGrid` 至 `support`；在 `runtime/core` 落地统一的 `ResourceLocator`、`BoundedSlotPool` 与 `WorkerAffinity`。
- **Phase 2（`dsp` 纯化 + `phy/hrp` 收发基带解耦、去上帝类与 6 阶段重组）**：
  将 `dsp` 中感知协议的模块迁回 `phy/hrp` 并拆分 3,056 行的重采样 `.cc`；拆解 `Qm35825Profile` 为 `HrpFrameParams` + `HrpDemodConfig`；剥离 `TxWaveformBuilder` 的文件/环境变量 I/O 下沉为 `hrp::tx::WaveformSynthesizer`（同时解除 `openuwb_radar` 对 `openuwb_runtime_tx` 的链接依赖）；下沉 RX 盲捕获与周期锁相器至 `phy/hrp/rx/`，并将 19 个解调内部头按 6 大物理阶段合并进 `phy/hrp/rx/detail/`。
- **Phase 3（Runtime RX/TX 引擎收拢与消除 `apps/` / `sensing/` 平行流水线）**：
  提炼无线程的 `RxBurstProcessor`；将 `apps/live_rx_session.cc` 核心循环下沉为 `runtime::rx::ContinuousRxEngine`，创建对称的 `apps/openuwb_rx/` 薄壳目录；重构 `BistaticRadarEngine` 直接复用 `ContinuousRxEngine`（消灭近千行复制粘贴代码）；重构 `ScheduledRxEngine`（原 `UhdSc16Pipeline`）内部 Worker 复用 `RxBurstProcessor` 并拆分超长 `.cc`。
- **Phase 4（全仓命名空间、核心类名与头文件护栏大一统）**：
  按 §2.2 同构表一次性拉平全仓 C++ 命名空间与去芯片化类名，不留过渡 `using` 兼容别名；同步更新 `tests/`、`install_consumer/` 与 `tools/` 脚本引用路径。
- **Phase 5（`check_layer_boundaries.py` 静态门禁升级与全预设交付验收）**：
  将新架构约束写入静态检查脚本（含禁止旧命名空间、禁止 `dsp`/`phy` 出现文件与环境变量 I/O、禁止跨层包含 `detail/`），跑通 `native-avx2`、`no-uhd`、`native-avx512`、`scalar-debug`、`dev-{rx,tx,twr,radar}` 及 `run_native_install_consumer.sh`。

---

## 3. 全局修改原则与防踩坑硬性契约（执行前必读）

### 3.1 四大架构设计原则

1. **Baseband 纯函数/纯状态机铁律**：
   `openuwb_dsp`、`openuwb_phy_hrp`、`openuwb_sic`、`openuwb_sensing`、`openuwb_twr_core` 统称纯算法/协议层，**严禁包含 `<fstream>`、`<filesystem>`、`fopen`、`std::getenv`、`<thread>`、`<mutex>`、`<condition_variable>`、socket/UDP 或任何 `openuwb/radio/*`、`openuwb/runtime/*` 头文件**。所有外部系数、模板与配置必须由上层加载为内存缓冲区后传入。
2. **`dsp` 零协议感知铁律**：
   `openuwb_dsp` 中的任何结构体、函数名与注释不得耦合 IEEE 802.15.4a/z 帧概念（不得出现 Ipatov code 9..12、`1016` 符号长度硬编码、SYNC/SFD/PHR/STS 前缀快照）。凡涉及 HRP 帧结构的专用加速核一律归入 `openuwb_phy_hrp` 或 `openuwb_sic`。
3. **Runtime 零信号数学铁律**：
   `openuwb_runtime_*` 只做内存池管理、多线程生命周期与绑核、环形缓冲读写推进、文件/UDP/stdin I/O、资源定位以及串联 Baseband 组件与 Radio 后端；严禁在 Runtime `.cc` 中手写相关器、滤波器或 CRC/FEC 算法（如原 `live_packet_processor.h` 中手写的 `verify_packet_crc` 必须改调 `hrp/common/hrp_codec.h` 中的 `crc16_802154`）。
4. **破坏性彻底清理原则（零遗产别名）**：
   除仓库明确冻结的外部 CLI 参数与进程级输出协议外，**C++ 内部不保留过渡期 `using OldName = NewName;` 或转发空壳头文件**，避免新旧两套符号并存造成阅读割裂。

### 3.2 不可触碰的算法与外部行为红线（源自 `AGENTS.md`）

1. **逐位数学一致性与容差冻结**：所有 DSP 算子（重采样、CFO 旋相、单音消除、SC16 量化）、前导捕获、最小二乘锁相拟合、6 阶段解调器与 SIC 内核的**数值计算顺序、SIMD 累加树与判定门限不得做任何等价性以外的改动**；**严禁放宽任何既有单元测试（QA）的数值容差**。
2. **实时热路径零分配与 Fail-Open/Fail-Closed 契约**：
   - 所有 `process()` / `scan()` / `demodulate_burst()` / `synthesize_sc16()` 热路径保持零堆内存分配（Scratch 缓冲区均在 `prepare()` / `reserve()` 阶段一次性分配）；
   - `openuwb_rx` 在 `--sic off` 时保持零 SIC 内存分配与零额外分支开销；开启 SIC 后 L0 或失败路径严格保持原位样本逐字节不变（fail-open）；
   - `timed` 接收模式在无硬件且未提供 `replay` 文件时必须保持 fail-closed 报错退出。
3. **外部进程级接口 100% 兼容**：
   - 已安装二进制目标名保持不变：`openuwb_tx`、`openuwb_rx`、`openuwb_radar`、`openuwb_pipeline_runner`、`openuwb_capture`、`uwb_offline_postprocess_dump`；
   - `openuwb_rx` 的全部 CLI 选项（如 `--fused`、`--cir`、`--taps`、`--sic`、`--acq-mode`、`--autocorr-when-locked` 等）及 `ConsoleReporter` 的 stdout 文本协议必须逐字段兼容 `tools/rx/qa_live_dw3000_console.py`；
   - UCR4 文件头、UCR5 UDP 报文二进制布局、Scheduled Dump JSONL 字段名保持逐字节兼容。
4. **编译期 ISA 与构建环境纪律**：
   - 严禁在任何 CMake 或源码中引入 `-march=native`，统一通过 `uwb_simd_apply()`（`UwbSimd.cmake`）控制 ISA；
   - 执行任何 `cmake`、`ctest` 或二进制测试命令时，**必须前缀 `env -u LD_LIBRARY_PATH`**，防止链接到宿主机旧全局安装库。

### 3.3 仓库既有隐藏测试/构建扫描契约（防踩坑清单）

编码 Agent 在重构时必须显式遵守并同步维护以下 **7 处源码/构建耦合点**：

1. **`qa_uwb_twr_frame.cc` 唯一 FCS 生产点源码树扫描契约（极重要！）**：
   [tests/unit/twr/qa_uwb_twr_frame.cc](file:///home/junqima/workspace/openUWB/tests/unit/twr/qa_uwb_twr_frame.cc#L1784-L1865) 中的测试用例 `uwb_twr_frame_only_one_source_file_appends_the_fcs` 会递归扫描全仓 `include/openuwb/*.h` 和 `lib/*.cc` 中所有包含字符串 `append_ieee_fcs` 的非注释代码行，并硬编码断言：
   - 函数定义 `inline void append_ieee_fcs(...)` 及随机测试辅助调用只能出现在路径包含 `"/tx/hrp_mod_core.h"` 的头文件中；
   - 生产 `.cc` 调用只能出现在 `"uwb_twr_phy.cc"` 的 `m2a_psdu_with_fcs` 辅助函数内（注意：TX 调制器内部自身拼装 FCS 走的是 `crc16_802154` 而非调用 `append_ieee_fcs`，切勿在 `WaveformSynthesizer` 中新增名为 `append_ieee_fcs` 的调用点！）。
   - **执行约定**：保持 `include/openuwb/phy/hrp/tx/hrp_mod_core.h` 文件路径与内联 `append_ieee_fcs` 函数名不变；Phase 4 将命名空间从 `openuwb::mod` 改为 `openuwb::hrp::tx` 时，同步将 `qa_uwb_twr_frame.cc` 第 1846 行的匹配字符串 `"mod::append_ieee_fcs("` 更新为 `"hrp::tx::append_ieee_fcs("`。
2. **`tests/CMakeLists.txt` 预编译头（PCH）与 `.cc` 目标名契约**：
   - [tests/CMakeLists.txt](file:///home/junqima/workspace/openUWB/tests/CMakeLists.txt#L58-L63) 的 `UWB_QA_PCH_PUBLIC_HEADERS` 显式预编译了 `<openuwb/phy/hrp/common/profile.h>`。Phase 2 删除 `profile.h` 后，必须同步将其替换为 `<openuwb/phy/hrp/common/frame_params.h>` 和 `<openuwb/phy/hrp/rx/demod_config.h>`。
   - `uwb_register_qa()` 注册的可执行文件与 CTest 名称均保留 `.cc` 后缀（形如 `uwb_qa_xxx.cc`），切勿删改该命名规则；任何调用 `uwb_simd_apply()` 的新增或改名 QA 目标，**必须同步加入 `UWB_QA_PCH_SIMD_TARGETS` 列表**，否则会触发 GCC `-Winvalid-pch` 退化或编译失败。
3. **`include/openuwb/CMakeLists.txt` 安装排除路径同步**：
   [include/openuwb/CMakeLists.txt](file:///home/junqima/workspace/openUWB/include/openuwb/CMakeLists.txt#L10-L19) 当前排除了 `twr/twr_test_output.h`、`twr/twr_fake_link.h`、`radio/fake_burst_backend.h`、`radio/fake_tx_backend.h`、`phy/hrp/rx/softchip_fir_diag.h`。当上述头文件路径或文件名在重构中变更（例如移入 `detail/` 或重命名为 `fake_tx_burst_sink.h`）时，必须同步更新 `EXCLUDE` 模式，确保测试专用头与内部诊断头不被安装导出。
4. **外部安装消费者验证套件（`install_consumer`）同步更新**：
   `tests/integration/install_consumer/` 下的 `openuwb_package_consumer.cc`、`uwb_native_consumer.cc`、`install_consumer.cc`、`twr_core_consumer.cc`，以及脚本 `run_native_install_consumer.sh`（注意：该 shell 脚本第 61–110 行硬编码检查了安装后必选头文件路径、禁止安装的测试/内部头路径，并内嵌了 `tx_runtime_consumer.cc` heredoc 源码！）均直接引用公共头与命名空间符号。Phase 4 完成后必须一并同步更新，并以临时安装前缀实跑验证。
5. **`tools/` 下 Python 实验/诊断脚本的硬编码路径更新**：
   以下 Python 脚本内部硬编码了 C++ 头/源文件路径用于存在性检查或缓存哈希计算，重构迁移文件时须同步更新脚本中的路径常量：
   - `tools/sic/run_discrete_cir_compare.py`
   - `tools/sic/run_fullpacket_compare.py`
   - `tools/sic/run_fullpacket_segment_diag.py`
   - `tools/sic/run_fused_cmf_compare.py`
   - `tools/sic/run_fused_phr_compare.py`
   - `tools/sic/run_rx_opt_compare.py`
   - `tools/rx/run_failure_window_diagnostics.py`
6. **头文件宏保护统一改为 `#pragma once`**：
   全仓新增或重写头文件统一使用 `#pragma once`（生成模板 `.h.in` 除外），彻底清理残留的 `#ifndef GR_UWB_...` 或 `INCLUDED_OPENUWB_...` 宏。
7. **消除 Baseband 中的隐式 `std::getenv` 诊断后门**：
   当前 `lib/dsp/uwb_tx_sparse_synth.cc:723` 读取 `UWB_TX_SPARSE_PROFILE`，`lib/phy/hrp/uwb_demod_softchips_payload.cc:1644` 读取 `UWB_BPM_REFINE_PROD` / `UWB_BPM_REFINE_PHASE_PROD`。重构时必须将它们改为显式配置结构体字段（`enable_stage_profile`、`bpm_refine_prod` 等），由 `apps/` 层读取环境变量后填入配置结构体，确保 `dsp/` 与 `phy/` 达到真正的 0 `getenv` 纯函数契约。

---

## 4. 各层详细修改约定与模块改造规格

### Part A：`openuwb_support`（Layer 0 基础底座层）

- **目标命名空间**：`openuwb::support`（合并吸收原 `openuwb::defaults`、`openuwb::core::simd`、`openuwb::timing`、`openuwb::log`、`openuwb::radar_meta` 中的通用底座部分）。
- **具体改造项**：
  1. **原生采样率常量与严格校验下沉（新建 `include/openuwb/support/sample_rate.h` 或并入 `defaults.h`）**：
     - 从 `include/openuwb/radio/uhd_backend_config.h` 下沉：
       - `kWorkRate998p4MHz = 998400000.0`（62.4 MHz × 16）
       - `kNativeRate737p28MHz = 737280000.0`（X410 主力采样率，`998.4e6 * 48 / 65`）
       - `kNativeRate491p52MHz = 491520000.0`（X410 CG400 采样率，`998.4e6 * 32 / 65`）
       - `kDefaultRateRelTol = 1e-6`
       - `enum class NativeRateProfile : uint8_t { Rate737p28M, Rate491p52M, Work998p4M }`
       - 纯函数 `rate_matches_strict(double expected, double actual, double rel_tol)`、`classify_native_rate(double hz)`、`is_supported_uhd_native_rate(double hz)`。
     - 同步清理 `defaults.h` 中的商用芯片前缀常量（如 `kQm35PacketIntervalS` → `kDefaultPeriodicIntervalS`）。
  2. **下沉通用整数有理周期定时网格（`radio/echo_scheduler_core.h` → `support/burst_schedule_grid.h`）**：
     - 原 `openuwb::echo::EchoSchedulerCore` 仅依赖 `support/checked_math.h`，实现的是无累积误差的整数有理数节拍推进 $t_{\text{tx}}(k) = t_0 + k \cdot (\text{pri\_num}/\text{pri\_den})$ 与分片切片计算，完全不含硬件操作，且同时被通用通信 `TxPipeline` 与单站雷达使用。
     - 迁入 `include/openuwb/support/burst_schedule_grid.h`，命名空间 `openuwb::support`，重命名核心类型：
       - `EchoSchedulerConfig` → `BurstScheduleConfig`
       - `EchoSchedulerPrepared` → `BurstSchedulePrepared`
       - `EchoSlot` → `ScheduledBurstSlot`
       - `EchoFragmentSpan` → `BurstFragmentSpan`
       - `EchoScheduleStatus` → `BurstScheduleStatus`
       - `EchoSchedulerCore` → `BurstScheduleGrid`
       - `prepare_echo_scheduler()` → `prepare_burst_schedule()`
  3. **拆分清理 `support/radar_meta_core.h`**：
     - 其中 `code_index_supported(9..12)` 等 IEEE 802.15.4a/z HRP 编码号合法性判断移入 `phy/hrp/common/frame_params.h`；
     - 雷达脉冲记录元数据结构移入 `include/openuwb/sensing/radar_meta.h`（因为 `support` 层不应感知雷达业务元数据，同时检查 `qa_uwb_defaults.cc` 与 `qa_uwb_twr_frame.cc` 的不必要 `#include` 并清理）。
  4. **统一 `support` 内子命名空间**：
     - `simd.h` / `kernel_backend.h`：`openuwb::core::simd` → `openuwb::support::simd`；
     - `domain_config.h`：原借用 `openuwb::runtime::{TxConfig, RxConfig, RadarConfig}` 改为 `openuwb::support::{RadioLinkParams, ClockSyncParams}` 或保留清晰的设备公共参数值对象，消除 `support/` 反向定义 `runtime` 命名空间符号的怪象。

---

### Part B：`openuwb_dsp`（Layer 1A 纯通用信号处理算子层）

- **目标命名空间**：`openuwb::dsp`（彻底废除 `dsp/` 头文件中使用 `openuwb::core` 与 `openuwb::live` 的历史遗留）。
- **准入边界**：只保留与具体无线协议无关的通用 DSP 算子。
- **具体改造项**：
  1. **迁出 4 组协议耦合文件**：
     - `tx_pulse_event.h`、`tx_sparse_synth.h`、`lib/dsp/uwb_tx_sparse_synth.cc` → 迁入 `include/openuwb/phy/hrp/tx/` 与 `lib/phy/hrp/tx/`（因其直接维护 HRP `SYNC+SFD+STS` 前缀缓存 `TxPrefixSnapshot`）；
     - `autocorr_gate.h` → 迁入 `include/openuwb/phy/hrp/rx/acq/scan_gate.h`（同时将 `parse_autocorr_when_locked(std::string)` 等 CLI 解析函数移至 `apps/openuwb_rx/rx_cli.cc`）；
     - `preamble_verifier_sc16.h` 及 `detector_core.h` / `uwb_detector_core.cc` 中的 HRP 前导捕获状态机（硬编码 `1016` 符号长度与 `64` SYNC 重复次数）→ 拆出纯通用滑动能量/归一化相关算子留于 `include/openuwb/dsp/sliding_energy.h`（`lib/dsp/sliding_energy.cc`），将 `UwbDetectorStateMachineT` 与 `UwbPreambleVerifierSc16` 合并整理为 `include/openuwb/phy/hrp/rx/acq/energy_preamble_detector.h`（`lib/phy/hrp/rx/energy_preamble_detector.cc`）；
     - `demod_sic_avx512.h` / `uwb_demod_sic_avx512.cc` → 经核查其内部全部为通用复数点积、稀疏三值点积、加减能量统计与周期符号加权折叠算子，保留在 `dsp/`，但重命名为无业务耦合的 `include/openuwb/dsp/simd_kernels_avx512.h` 与 `lib/dsp/simd_kernels_avx512.cc`（命名空间 `openuwb::dsp::avx512`，函数 `fold_sfd_window` 正名为通用的 `fold_periodic_weighted_window`）。
  2. **保留并统一到 `openuwb::dsp` 的算子清单**：
     - `rational_resampler.h`（原 `rational_resampler_core.h`，类 `RationalResampler65_48`、`RationalResampler65_32`、`RationalResampler48_65`、`RationalResampler32_65`）+ `rational_resampler_avx512.h` + `resampler_transposed.h` + `resample_window.h`
     - `matched_filter.h`、`cir_fir_simd.h`、`sparse_pulse_kernels.h`、`window_crop.h`（原 `window_crop_core.h`）
     - `cfo_rotator.h`、`fixed_tone_canceller.h`（原 `fixed_tone_cancel_core.h`）、`tone_canceller.h`、`sc16_quantize.h`、`sliding_energy.h`
  3. **拆分 3,056 行编译热点 `lib/dsp/uwb_rational_resampler_core.cc`**：
     - 保持公共头中 `extern template` 声明不变，将单一巨型 `.cc` 拆分为 4 个高内聚编译单元（大幅缩短 Ninja 多核全量构建的长尾时间）：
       - `lib/dsp/resampler_polyphase_common.cc`（公共多相滤波器组构建与辅助函数）
       - `lib/dsp/resampler_rx_65_48.cc`（`65/48` CF32 与 SC16 核显式实例化）
       - `lib/dsp/resampler_rx_65_32.cc`（`65/32` 核显式实例化）
       - `lib/dsp/resampler_tx_down.cc`（`48/65` 与 `32/65` TX 降采样核显式实例化）

---

### Part C：`openuwb_phy_hrp`（Layer 1A 纯物理层基带：Common / TX / RX）

- **目标命名空间**：
  - `common/`：`openuwb::hrp`
  - `tx/`：`openuwb::hrp::tx`
  - `rx/`：`openuwb::hrp::rx`（内部实现细节 `openuwb::hrp::rx::detail`）
- **目录对称要求**：`include/openuwb/phy/hrp/{common,tx,rx}/` 与 `lib/phy/hrp/{common,tx,rx}/` 子目录严格一一对齐；`tx/` 与 `rx/` 严禁互相 `#include`。
- **CMake 裁剪要求**：`lib/phy/hrp/CMakeLists.txt` 中，`common/` 始终编译；`tx/` 源码受 `if(UWB_ENABLE_TX OR UWB_ENABLE_RADAR OR UWB_ENABLE_TWR OR UWB_ENABLE_RX)`（注：RX/SIC 需要 `hrp_mod_core` 生成参考前导模板，仅 `tx_waveform_synthesizer.cc` 与 `tx_sparse_synth.cc` 可在纯 `rx` 域按需裁剪或轻量全编）控制；`rx/` 源码受 `if(UWB_ENABLE_RX)` 控制。

#### C.1 死代码物理删除清单（零保留）

直接从仓库 `git rm` 删除以下文件（约 1,960 行）：
- `include/openuwb/runtime/rx/qm35_acquisition_tracker.h`（524 行）
- `include/openuwb/runtime/rx/scheduled_extractor_core.h`（550 行）
- `lib/runtime/rx/uwb_scheduled_extractor_core.cc`（885 行）
- `include/openuwb/runtime/rx/fullpacket_rx_pipeline.h`（123 行，`experiment::FastRxPipeline` 的功能直接由 `hrp::rx::BurstDemodulator` 标准类取代）

#### C.2 `phy/hrp/common/`：拆解 `Qm35825Profile`，建立标准空中接口底座

1. **新建 `include/openuwb/phy/hrp/common/grid_math.h`（Header-only，~70 行）**：
   承接原被死代码裹挟的 3 个纯数学函数，命名空间 `openuwb::hrp`：
   - `predicted_slot_sample(double t0_exact, double period_samples_exact, uint64_t slot_index)`（独立 `llround(t0 + k * T)`，杜绝整数周期累加漂移）；
   - `SlotWindowBounds compute_slot_window_bounds(...)`；
   - `map_work_sample_to_native(int64_t work_sample, double work_rate_hz, double native_rate_hz, double resampler_group_delay)`（精确处理 `998.4e6 <-> 737.28e6` 的 `48/65` 群时延逆映射）。
2. **新建 `include/openuwb/phy/hrp/common/frame_params.h`（替代 `profile.h` 的公共协议部分）**：
   - 彻底去除 `Qm35` / `Qm35825` 商用芯片前缀！定义 IEEE 802.15.4a/z HRP BPRF 标准常量：
     `kHrpWorkSampleRateHz = 998400000.0`、`kHrpMeanPrfMHz = 62.4`、`kHrpSamplesPerSymbol = 1016`、`kHrpSamplesPerChip = 2`、`kHrpChipsPerSymbol = 508`、`kHrpSpreadingFactor = 4`、`kHrpIpatovLength = 127`。
   - 定义收发共用的纯协议帧参数结构体 `HrpFrameParams`：
     ```cpp
     enum class SfdMode : uint8_t { Standard8, NonStandard8, Hrp4z_8, Hrp4z_4, Hrp4z_16 }; // 提供与 "standard"/"4z2" 等字符串的双向转换辅助函数
     struct HrpFrameParams {
         size_t code_index = 9;              // 9..12
         size_t sync_repetitions = 64;       // 16..4096
         std::string sfd_mode = "4z2";       // 兼容既有配置表达
         double data_rate_mbps = 6.81;
         size_t max_psdu_bytes = 127;
         bool insert_sts = false;
         StandardRev standard_rev = StandardRev::Ieee802154z;
     };
     ```
   - 收拢 `GetHrpCode9..12()`、`GetHrpCodeByIndex(size_t)`、`GetSfdSequence(...)`、`is_valid_hrp_code_index(size_t)` 等协议序列查表函数。
3. **保留并归整其余 `common/` 组件**：
   - `standard_rev.h`、`hrp_codec.h`（原 `openuwb::codec` 统一进 `openuwb::hrp::codec`，含 CRC-16、RS(63,55)、SECDED、卷积编解码）、`cir_record.h`、`sync_cir_core.h` + `lib/phy/hrp/common/sync_cir_core.cc`。

#### C.3 `phy/hrp/tx/`：纯内存发射基带与 `WaveformSynthesizer`

1. **保留 `include/openuwb/phy/hrp/tx/hrp_mod_core.h` + `lib/phy/hrp/tx/hrp_mod_core.cc`**：
   - **严格遵守 §3.3 第 1 条契约**：保留文件路径后缀 `/tx/hrp_mod_core.h` 与内联函数 `inline void append_ieee_fcs(std::vector<uint8_t>& psdu)`！
   - `HrpModConfig` 组合或兼容 `HrpFrameParams` + 脉冲成形参数（`PulseShapeSpec`、`peak_amplitude`）。
2. **迁入脉冲事件与稀疏合成核**：
   - `include/openuwb/phy/hrp/tx/tx_pulse_event.h`
   - `include/openuwb/phy/hrp/tx/tx_sparse_synth.h` + `lib/phy/hrp/tx/tx_sparse_synth.cc`（将原 `getenv("UWB_TX_SPARSE_PROFILE")` 改为 `TxSparseSynthConfig::enable_stage_profile` 显式字段）。
3. **新建纯内存帧规格 `include/openuwb/phy/hrp/tx/tx_frame_spec.h`**：
   - 仅包含合成一帧所需的纯数据描述 `TxFrameSpec`（`HrpModConfig`、`psdu`、`append_fcs`、`amplitude_scale`、`sc16_scale`、`nominal_peak`、`TxGainMode`、`digital_cfo_hz`、`pri_ticks_override`、`center_freq_hz`）。
   - 流控制枚举 `TxFrameStatus`（`Ok` / `Empty` / `Eof`）与 `TxUnderrunPolicy` 属于流调度概念，保留在 `runtime/tx/tx_frame_source.h`。
4. **纯化重构 `WaveformSynthesizer`（`include/openuwb/phy/hrp/tx/waveform_synthesizer.h` + `lib/phy/hrp/tx/waveform_synthesizer.cc`，替代原 `TxWaveformBuilder`）**：
   - **彻底移除所有文件与环境变量 I/O**：删除 `resolve_tx_taps_path()`、`load_float_taps()`、`file_exists()` 以及 `cfg_.input_file` 逻辑！
   - 新的纯内存配置与接口设计：
     ```cpp
     namespace openuwb::hrp::tx {
     struct WaveformSynthConfig {
         HrpModConfig default_mod;
         double native_rate_hz = support::kNativeRate737p28MHz; // 737.28e6 或 491.52e6
         std::vector<float> resampler_taps; // 必填：由调用方通过 runtime::ResourceLocator 加载传入
         float sc16_scale = 0.0f;           // <=0 自动按 32767 * 0.99 / peak 缩放
         bool append_fcs = true;
         bool enable_sparse_synth = true;
         bool enable_sparse_profile = false;
         size_t max_native_samples_hint = 0;
     };

     class UWB_API WaveformSynthesizer {
     public:
         explicit WaveformSynthesizer(WaveformSynthConfig cfg);
         ~WaveformSynthesizer();
         bool prepare(std::string& error);
         bool synthesize_psdu(const uint8_t* psdu, size_t psdu_len,
                              std::vector<std::complex<int16_t>>& out_sc16,
                              dsp::Sc16QuantizeStats* stats = nullptr,
                              std::string* error = nullptr);
         bool synthesize_frame(const TxFrameSpec& spec,
                               std::vector<std::complex<int16_t>>& out_sc16,
                               TxFrameBuildStats* stats = nullptr,
                               std::string* error = nullptr);
         bool synthesize_frame_split(const TxFrameSpec& spec,
                                     TxSplitWaveform& out_split,
                                     TxFrameBuildStats* stats = nullptr,
                                     std::string* error = nullptr);
     };
     } // namespace openuwb::hrp::tx
     ```

#### C.4 `phy/hrp/rx/`：标准接收机三段式架构（捕获前端 + 周期锁相 + 6 阶段解调器）

将接收机基带清晰划分为 **前端盲捕获（`acq/`）**、**周期锁相跟踪（`periodic_lock_tracker.h`）** 和 **突发解调器（顶层入口 + `detail/` 6 大物理阶段）**：

1. **盲捕获前端子目录 `include/openuwb/phy/hrp/rx/acq/` + `lib/phy/hrp/rx/`**：
   - `acq/delay_autocorr_acquirer.h`（原 `runtime/rx/live_acquisition.h`）：类名 `DelayAutocorrAcquirer`（原 `live::Acquisition`），保持整数 AVX2 `vpmaddwd` 核逐指令不变；
   - `acq/folded_preamble_acquirer.h` + `lib/phy/hrp/rx/folded_preamble_acquirer.cc`（原 `preamble_xcorr_acquisition.{h,cc}`）：类名 `FoldedPreambleAcquirer`（原 `live::PreambleXcorrAcquisition`），内部改调 `hrp/common/frame_params.h` 获取 Ipatov 码；
   - `acq/scan_gate.h`（原 `dsp/autocorr_gate.h`）：类名 `ScanGate`（原 `live::AutocorrGate`）与枚举 `ScanWhenLockedMode { AlwaysScan, SuspendWhenTracked, Auto }`（纯状态机，零字符串解析）；
   - `acq/energy_preamble_detector.h` + `lib/phy/hrp/rx/energy_preamble_detector.cc`（收编原 `detector_core` 状态机与 `preamble_verifier_sc16.h`，供抓包诊断工具使用）。
2. **周期锁相跟踪器 `include/openuwb/phy/hrp/rx/periodic_lock_tracker.h` + `lib/phy/hrp/rx/periodic_lock_tracker.cc`（原 `target_lock_core.{h,cc}`）**：
   - 重命名去除模糊前缀：`TargetLockCore` → `PeriodicLockTracker`、`TargetLockState` → `LockState`、`TargetLockConfig` → `PeriodicLockConfig`、`TargetObservation` → `LockObservation`、`TargetWindowGeometry` → `LockWindowGeometry`。
   - **解耦锁相数学状态机与跨线程互斥锁**：将纯单线程状态推进（`apply_observation()`、`plan_until()`、`classify_candidate()`、`on_rx_gap()`）作为无锁纯状态机主体；原有的跨线程反馈队列拆分为独立轻量组件或移交 `runtime::BoundedQueue`，使 `PeriodicLockTracker` 100% 满足 Baseband 零 `<mutex>` 铁律！
   - 将原散落在 `live_packet_processor.h` 中的纯数据转换函数 `make_target_observation(...)` 正名为 `make_lock_observation(...)` 并归入本头文件（其中的 CRC 校验改调 `hrp::codec::verify_ieee_fcs()`，消灭手写重复 CRC 循环）。
3. **突发解调器公开配置与入口（`include/openuwb/phy/hrp/rx/` 顶层仅留 4 个文件）**：
   - `demod_config.h`：定义干净的 `HrpDemodConfig`（替代臃肿的 `Qm35825Profile`）：
     - 聚合 `HrpFrameParams frame;`
     - 结构化分组：`TimingConfig timing;`（含 `SyncStrategy::{BlindAcquire, LockedRoi}`、搜索半径、稀疏锚点网格拟合开关）、`CfoConfig cfo;`（含跳过前导数、`CfoRefitMode::{Always, Auto, Skip}`、SFO 联动开关、载波频率）、`CirConfig cir;`（`CirSoftChipMode`、RAKE Top-K、前后径样点数）、`DecodeConfig decode;`（用正交枚举 `CmfPathMode::{LegacyDense, OnDemandPrefix, FusedPayload, FusedPhrAndPayload}` 取代易冲突的多个 `bool`，消除 `normalized()` 补丁；包含 `stop_after_sfd` / `stop_after_cir` 早停控制与显式 `bpm_refine_prod` 参数）。
     - 提供静态工厂方法 `HrpDemodConfig::RealtimeFastDefault(HrpFrameParams)` 与 `HrpDemodConfig::ReferenceMatlabDefault(HrpFrameParams)`，把散落在 `live_packet_processor.h` 里的 `apply_realtime_demod_fast_defaults` 收归配置类自身！
   - `demod_result.h`：单包解调输出结构 `DemodResult` 及各阶段子结果（保持字段语义与重基逻辑不变）。
   - `demod_scratch.h`：单 Worker 预分配工作区 `DemodScratch`（零热路径分配）。
   - `demodulator.h`：
     - 无状态自由函数主入口：`DemodResult demodulate_burst(const std::complex<float>* rx, size_t n, const HrpDemodConfig& cfg, uint64_t packet_id, int64_t predicted_start, int64_t window_start, const std::vector<std::complex<float>>& sync_template, DemodScratch& scratch);`
     - 有状态便捷封装类 `BurstDemodulator`（内部持有 `HrpDemodConfig` 与预分配 `DemodScratch`，直接替代原 `experiment::FastRxPipeline`，供单包测试与上层 Worker 直接组合）。
4. **解调内部 6 大物理阶段归并至 `include/openuwb/phy/hrp/rx/detail/`（彻底终结 19 个碎片双轨头）**：
   将原有的 `demod_*.h` 与 `rx_*_opt.h` 按实际信号处理阶段合并为以下 7 个内部头文件，并将 `lib/phy/hrp/rx/` 下的 `.cc` 对齐重命名：

   | 新内部头文件路径（`phy/hrp/rx/detail/`） | 合并吸收的原头文件 | 对应 `lib/phy/hrp/rx/` 源码文件 |
   | :--- | :--- | :--- |
   | `detail/stage_timing.h` | `demod_sync.h`、`demod_timing.h`、`rx_sync_opt.h`、`demod_grid.h` | `stage_timing.cc`、`stage_timing_fold.cc` |
   | `detail/stage_cfo.h` | `demod_cfo.h`、`rx_cfo_opt.h`、`rx_phase_sfo.h` | `stage_cfo_sfd.cc`、`stage_cfo_sampler.cc`、`stage_cfo_ml.cc` |
   | `detail/stage_sfd.h` | `demod_sfd.h` | `stage_sfd.cc` |
   | `detail/stage_cir_cmf.h` | `demod_softchips.h`、`rx_softchip_opt.h`、`rx_fused_cmf.h`、`rx_matched_filter.h`、`softchip_fir_diag.h` | `stage_cmf_softchips.cc`（由原 3,337 行大文件上半部分拆出） + `demod_simd_utils.cc` |
   | `detail/stage_decode.h` | `demod_phr.h`、`demod_payload.h`、`demod_fec.h`、`rx_bpm.h` | `stage_phr_payload_decode.cc`（由原 3,337 行大文件下半部分拆出） + `stage_fec.cc` |
   | `detail/execution_plan.h` | `demod_execution.h`、`demod_finalize.h` | `demodulator.cc`（原 `uwb_demod_pipeline.cc`） |
   | `detail/stage_aggregate.h` | `demod_core.h` | *(纯聚合转发头，仅允许 `tests/unit/phy/` 白名单单阶段测试包含)* |

   *(注：在 `include/openuwb/CMakeLists.txt` 中排除 `phy/hrp/rx/detail/stage_aggregate.h` 或内部诊断结构，确保外部安装消费者只使用 `demodulator.h`)。*

---

### Part D：`openuwb_sic`、`openuwb_sensing`、`openuwb_twr`（Layer 1A 垂直算法域对齐）

1. **`openuwb_sic`（`openuwb::sic`）**：
   - 将 `SicUnifiedConfig::RealtimeFastDefault()` 收归 `sic_unified.h`（消除原 `live_packet_processor.h` 中的 `apply_realtime_sic_fast_defaults` 游离函数）；
   - 新增纯内存模板构建辅助函数 `build_sic_reference_templates(size_t code_index, size_t sync_reps, const std::string& sfd_mode)`（消除原 `apps/live_rx_session.cc`、`scheduled_pipeline.cc`、`uwb_bistatic_rx_pipeline.cc` 三处各自调用 `hrp_mod_core` 手工拼接 SIC 模板的重复代码！）；
   - 更新内部对 `openuwb::hrp` 与 `openuwb::dsp` 新命名空间和头文件的引用。
2. **`openuwb_sensing`（`openuwb::sensing`，原混用 `openuwb::radar`）**：
   - 统一命名空间为 `openuwb::sensing`（消除 `uhd_sc16_pipeline.h` 中 `namespace core { using openuwb::radar::RadarCirConfig; }` 这种跨命名空间打补丁写法）；
   - 收编原 `support/radar_meta_core.h` 中的雷达专属元数据至 `include/openuwb/sensing/radar_meta.h`。
3. **`openuwb_twr_core` & `openuwb_twr_phy`（`openuwb::twr`）**：
   - `openuwb_twr_core` 严守零 `dsp`/`phy` 依赖；
   - `openuwb_twr_phy` 同步更新 `hrp::tx` / `hrp::rx` / `dsp` 头文件与命名空间引用（同步更新 `qa_uwb_twr_frame.cc` 中对 `hrp::tx::append_ieee_fcs` 的匹配字符串）。

---

### Part E：`openuwb_radio`（Layer 1B 纯硬件与流传输抽象层）

- **目标命名空间**：`openuwb::radio`（彻底终结 `radio/` 目录下混用 `openuwb::pipeline`、`openuwb::uhd`、`openuwb::tx`、`openuwb::echo` 四个命名空间的乱象）。
- **具体改造项**：
  1. **迁出非硬件算术**：如 Part A 所述，`echo_scheduler_core.h` 迁至 `support/burst_schedule_grid.h`，采样率常量迁至 `support/sample_rate.h`。
  2. **统一三类标准硬件/流抽象接口与后端命名**：
     - **连续流接收源（`include/openuwb/radio/rx_stream_source.h`，原 `sc16_stream_source.h`）**：
       - `StreamReadMeta`、`IRxStreamSource`（原 `pipeline::ISc16StreamSource`）
       - `ReplayRxStreamSource`（原 `pipeline::ReplaySc16Source`，纯二进制文件流源）
       - `UhdRxStreamSource`（`uhd_rx_stream_source.{h,cc}`，原 `uhd_device_source.{h,cc}` 中的 `UhdDeviceSc16Source`）
     - **定时突发发射汇（`include/openuwb/radio/tx_burst_sink.h`，原 `tx_burst_backend.h`）**：
       - `ITxBurstSink`（原 `tx::ITxBurstBackend`）
       - `UhdTxBurstSink`（`uhd_tx_burst_sink.{h,cc}`，原 `uhd_tx_backend`）
       - `FileTxBurstSink`（`file_tx_burst_sink.{h,cc}`，原 `file_tx_sink_backend`）
       - `FakeTxBurstSink`（`fake_tx_burst_sink.h`，不安装，仅测试用）
     - **单站同拍收发回波后端（`include/openuwb/radio/trx_echo_backend.h`，原 `echo_burst_backend.h`）**：
       - `ITrxEchoBackend`（原 `echo::IEchoBurstBackend`）、`echo_multitx.h`
       - `UhdTrxEchoBackend`（`uhd_trx_echo_backend.{h,cc}`，原 `uhd_burst_backend`）
       - `FakeTrxEchoBackend`（`fake_trx_echo_backend.h`，不安装，仅测试用）
     - `uhd_config.h`（原 `uhd_backend_config.h`）：仅保留 UHD 设备连接参数（`device_args`、`subdev`、`clock_source`、`time_source`、`gain`、`antenna`、`max_recv_samples` 等）及 `uwb_uhd_dry_run.cc`。
  3. **硬性边界**：仅 `lib/radio/*.cc` 允许 `#include <uhd/...>`，`UHD::UHD` 保持 `PRIVATE` 链接。

---

### Part F：`openuwb_runtime_core`（Layer 2 真正充实的公共运行时底座）

- **目标命名空间**：`openuwb::runtime`。
- **具体改造项**：
  1. **删除空壳文件**：删除 `include/openuwb/runtime/core/config.h`（调用方直接包含 `<openuwb/support/domain_config.h>`）。
  2. **新增统一资源定位器 `include/openuwb/runtime/core/resource_locator.h` + `lib/runtime/core/resource_locator.cc`**：
     - 集中收编全仓原本重复写 4 遍的滤波器系数与参考模板寻址加载逻辑：
       - `resolve_resource_file(rel_candidates, explicit_dir)`（严格遵循优先级：显式路径 > `--res-dir` > `$UWB_RESOURCE_DIR` > `$UWB_TESTDATA_DIR` > 编译期 `UWB_INSTALL_RESOURCE_DIR` > `UWB_SOURCE_DATA_DIR` > `UWB_TESTDATA_DIR`）；
       - `resolve_tx_resampler_taps(double native_rate_hz, const std::string& explicit_dir = "")`；
       - `resolve_rx_resampler_taps(double native_rate_hz, const std::string& profile = "eq16", const std::string& explicit_dir = "")`；
       - `load_binary_vector<T>(const std::string& path, std::vector<T>& out, std::string& error)`。
  3. **新增通用有界槽位池与线程屏障 `include/openuwb/runtime/core/bounded_slot_pool.h` + `worker_affinity.h`**：
     - 将原 `live_packet_processor.h` 中的 `PacketSlotPool` 泛化为模板 `BoundedSlotPool<SlotT>`：预分配固定容量槽位、锁外数据填充、有界提交（满池立即返回 `false` 供上游统计 `dropped_admission`）、优雅停机排空与 Worker 异常捕获传播；
     - 提炼原 `scheduled_pipeline.cc` 中的 Linux `pthread_setaffinity_np` 绑核与 Worker `Pending / Ready / Failed` 状态屏障至 `worker_affinity.h`（`lib/runtime/core/worker_affinity.cc`）。
  4. **保留并统一命名空间**：`timed_rx_plan.{h,cc}`、`scheduled_dump_io.h`。

---

### Part G：`openuwb_runtime_{tx,rx,sensing}`（Layer 3 对称任务编排引擎层）

#### G.1 `openuwb_runtime_tx`（`openuwb::runtime::tx`）

1. **`tx_frame_source.h` + 拆分超长源码（原 2,234 行 `uwb_tx_frame_source.cc` 一拆三）**：
   - 头文件引用 `<openuwb/phy/hrp/tx/tx_frame_spec.h>`；新增支持预制 `.sc16`/`.cf32` 静态波形源（承接从 `TxWaveformBuilder` 剥离的 `input_file` 职责）；
   - 源码拆分为：
     - `lib/runtime/tx/frame_source_static.cc`（固定 PSDU、循环序列与预制波形文件源）
     - `lib/runtime/tx/frame_source_stream.cc`（Stdin / UDP / JSONL 实时流解析源与有界队列）
     - `lib/runtime/tx/frame_source_factory.cc`（URI/配置解析工厂）
2. **`tx_engine.h` + `lib/runtime/tx/tx_engine.cc`（原 `tx_pipeline.{h,cc}`）**：
   - 类名 `TxPipeline` → `TxEngine`（与 RX 侧 `ContinuousRxEngine` / `ScheduledRxEngine` 严格对称）；
   - 内部通过 `runtime::resolve_tx_resampler_taps()` 加载系数后注入 `hrp::tx::WaveformSynthesizer`，调度器使用 `support::BurstScheduleGrid`，后端输出至 `radio::ITxBurstSink`。

#### G.2 `openuwb_runtime_rx`（`openuwb::runtime::rx`：终结三套平行流水线）

重构后的 `openuwb_runtime_rx` 结构极其清晰，仅由 **1 个单包处理核 + 2 个流调度引擎 + 2 个 I/O 适配器** 组成：

1. **单窗口信号链处理核：`rx_burst_processor.h` + `lib/runtime/rx/rx_burst_processor.cc`**：
   - 从原 `live_packet_processor.{h,cc}` 中剥离出**零线程、零队列**的每 Worker 独占处理器类 `RxBurstProcessor`：
     - 内部组合：`dsp::RationalResampler65_48`（或 `65_32`）+ 可选 `sic::SicUnified`（`--sic off` 时零缓冲分配）+ `hrp::rx::BurstDemodulator` + 可选复数 CIR 提取器（`hrp::estimate_sync_cir` / `sensing::RadarCirEstimator`）；
     - 完整保留 `should_retry_full_cir`（`auto_cir` 失败回退全 CIR 重试契约）与原位 `fail-open` 行为；
     - 输出统一的结果对象 `RxBurstResult`（含 `DemodResult`、SIC 遥测、可选复数 CIR 记录及各子阶段精确时间戳）。
2. **引擎 1（盲捕获 + 周期锁相连续流接收）：`continuous_rx_engine.h` + `lib/runtime/rx/continuous_rx_engine.cc`**：
   - **核心动作**：将原写在 `apps/live_rx_session.cc`（1,435 行）中的通用 SDR 连续接收主循环完整提炼进库！
   - **标准流水线职责**：
     - 输入：`radio::IRxStreamSource`（UHD 实时流、普通文件 Replay 或 `TimedReplaySource` 移入 `runtime/rx/`）→ 可选包装 `ToneCancelSource`；
     - 前端线程（Scheduler Thread）：维护 2 的幂次容量原生 SC16 环形缓冲区（RingBuffer），按配置驱动盲捕获器（`DelayAutocorrAcquirer` 或 `FoldedPreambleAcquirer`）+ `ScanGate` + `PeriodicLockTracker`（消费 Worker 回传的有界 `LockObservation` 队列，规划目标锁定窗口与非目标干扰窗口）；
     - Worker 池：`runtime::BoundedSlotPool`，每个 Worker 持有一个独立 `RxBurstProcessor` 实例并行处理窗口；
     - 输出回调与汇：支持注册零虚开销/轻量 `PacketEventCallback`（供 `openuwb_rx` 的 `ConsoleReporter` 和 `BistaticRadarEngine` 统计消费）及可选 `ICirSink` 输出。
3. **引擎 2（已知精确 $t_0, T$ 定窗接收）：`scheduled_rx_engine.h` + `lib/runtime/rx/{window_ring_pool.cc, scheduled_rx_engine.cc}`**：
   - 将原 `uhd_sc16_pipeline.h`（749 行）与 `scheduled_pipeline.cc`（2,530 行）正名为 `ScheduledRxEngine`（因其同样支持纯软件 Replay，不应冠名 `Uhd`）；
   - 将 2,530 行 `.cc` 拆分为 `window_ring_pool.cc`（`Sc16WindowRingPool` 零拷贝槽位环与保序提交缓冲器）与 `scheduled_rx_engine.cc`（生产者读取切片循环 + Worker 调度，Worker 内部改调统一的 `RxBurstProcessor` 或共享阶段辅助函数，消除重复手写的重采样/SIC/解调胶水代码），同时 100% 保持 `PipelineLedger` 守恒不变量契约。
4. **流装饰器与输出汇**：
   - `tone_cancel_source.{h,cc}`（原 `fixed_tone_cancel_source.{h,cc}`，实现 `radio::IRxStreamSource` 装饰器）；
   - `cir_sink.{h,cc}`（`ICirSink`、`Ucr4FileCirSink`、`JsonlCirSink`、`Ucr5UdpCirSink`）。

#### G.3 `openuwb_runtime_sensing`（`openuwb::runtime::sensing`）

1. **`monostatic_radar_engine.{h,cc}`（原 `monostatic_echo_pipeline.{h,cc}`）**：
   - **彻底断开对 `openuwb_runtime_tx` 的依赖**！改用 `runtime::resolve_tx_resampler_taps()` + `hrp::tx::WaveformSynthesizer` 在内存合成发射脉冲，配合 `support::BurstScheduleGrid` 驱动 `radio::ITrxEchoBackend`。
   - 更新 `lib/runtime/CMakeLists.txt`：`if(UWB_ENABLE_TX)` 才构建 `openuwb_runtime_tx`（原为 `if(UWB_ENABLE_TX OR UWB_ENABLE_RADAR)`，重构后 `radar` 单域构建不再编译 `runtime_tx`！）。
2. **`bistatic_radar_engine.{h,cc}`（原 `bistatic_rx_pipeline.{h,cc}`）**：
   - **删除原 `uwb_bistatic_rx_pipeline.cc` 中近 750 行与 `live_rx_session.cc` 重复的 RingBuffer / Xcorr / Lock / SlotPool 循环**！
   - 改为 `ContinuousRxEngine` 的薄配置装配器：将 `BistaticRadarConfig` 映射为 `ContinuousRxConfig`（开启 CIR 提取与保序 `ICirSink` 输出），通过回调汇总 `BistaticRadarStats`，代码量缩减 70% 以上且行为与主力接收机严格同源。
3. **`radar_control.{h,cc}`**：同步更新对 `MonostaticRadarEngine` 与 `BistaticRadarEngine` 的调用。

---

### Part H：`apps/` 应用薄壳化与目录对称整理（Layer 4）

将三大主力应用统一整理为对称的子目录结构，每个应用仅保留 CLI 解析、环境变量读取与终端格式化输出：

1. **新建 `apps/openuwb_rx/` 子目录（替代平铺在 `apps/` 根目录的散乱文件）**：
   - `apps/openuwb_rx/main.cc`（原 `apps/uwb_dw3000_live.cc`，入口 `main` 与信号捕获）
   - `apps/openuwb_rx/rx_cli.{h,cc}`（原 `apps/live_rx_config.{h,cc}`，负责全部命令行解析，包括 `--autocorr-when-locked` 与 `UWB_BPM_LEVEL` 环境变量读取，组装 `runtime::rx::ContinuousRxConfig`）
   - `apps/openuwb_rx/console_reporter.{h,cc}`（原 `apps/console_reporter.{h,cc}`，订阅 `ContinuousRxEngine` 事件并打印与原格式逐字符兼容的实时报表与退出汇总）
   - 原 `apps/timed_replay_source.h` 下沉至 `include/openuwb/runtime/rx/timed_replay_source.h`（供引擎与测试共享）；原 `apps/live_rx_session.{h,cc}` 在核心逻辑下沉至 `ContinuousRxEngine` 后直接删除或浓缩为 `main.cc` 中 50 行的会话启动函数。
2. **更新 `apps/openuwb_radar/` 与 `apps/CMakeLists.txt`**：
   - `apps/CMakeLists.txt` 中 `target_link_libraries(openuwb_radar ...)` **移除 `openuwb_runtime_tx`**，仅链接 `openuwb_runtime_sensing Threads::Threads`；
   - `tests/CMakeLists.txt` 中 `qa_uwb_monostatic_echo_pipeline.cc` 与 `qa_uwb_radar_control.cc` 的 `UWB_QA_LINK_OVERRIDES` **移除 `+openuwb_runtime_tx`**。
3. **其余工具与演示程序同步适配**：
   - `apps/openuwb_tx/`、`apps/uwb_uhd_sc16_pipeline_runner.cc`、`apps/uwb_uhd_sc16_capture.cc`、`apps/uwb_offline_postprocess_dump.cc`、`apps/fixed_tone_cancel_replay.cc`、`apps/twr_fake_demo.cc`、`apps/twr_native_phy_demo.cc`、`tools/rx/decode_dw3000_packets.cc`、`tools/sic/*.cc` 同步切换至新头文件与新命名空间。

---

## 5. 核心文件处置与路径映射总表

> 未在下表单独列出的文件（如 `sic/*`、`twr/*`、`support/{api,checked_math,linear_fit,log,sc16_scale,simd,timing}.h`）保留原路径，仅在 Phase 4 统一命名空间与 `#include` 引用。

| 动作 | 原路径 | 新路径 | 目标库 | 关键说明 |
| :--- | :--- | :--- | :--- | :--- |
| **DELETE** | `include/openuwb/runtime/rx/qm35_acquisition_tracker.h` | *(删除，算术入 `grid_math.h`)* | — | 清除 0 调用死代码 `Qm35AcquisitionTracker` |
| **DELETE** | `include/openuwb/runtime/rx/scheduled_extractor_core.h`<br>`lib/runtime/rx/uwb_scheduled_extractor_core.cc` | *(删除，算术入 `grid_math.h`)* | — | 清除 0 调用死代码 `ScheduledWindowCore` / `ScheduleLockTracker` |
| **DELETE** | `include/openuwb/runtime/rx/fullpacket_rx_pipeline.h` | *(删除，由 `BurstDemodulator` 替代)* | — | 消除 `openuwb::experiment::FastRxPipeline` 包装 |
| **DELETE** | `include/openuwb/runtime/core/config.h` | *(删除，直引 `support/domain_config.h`)* | — | 清除 16 行空壳转发头 |
| **DELETE** | `apps/live_rx_session.h`<br>`apps/live_rx_session.cc` | *(核心下沉至 `continuous_rx_engine`)* | `openuwb_runtime_rx` | 终结主接收引擎驻留 `apps/` 的历史问题 |
| **NEW** | *(取自 `uhd_backend_config.h`)* | `include/openuwb/support/sample_rate.h` | `openuwb_support` | 原生采样率常量与严格速率匹配函数 |
| **MOVE** | `include/openuwb/radio/echo_scheduler_core.h` | `include/openuwb/support/burst_schedule_grid.h` | `openuwb_support` | 去 `echo` 名，通用整数有理周期定时网格 |
| **MOVE** | `include/openuwb/support/radar_meta_core.h` | `include/openuwb/sensing/radar_meta.h` | `openuwb_sensing` | 编码号校验入 `frame_params.h`，雷达元数据入 `sensing` |
| **SPLIT** | `lib/dsp/uwb_rational_resampler_core.cc` (3,056L) | `lib/dsp/resampler_polyphase_common.cc`<br>`lib/dsp/resampler_rx_65_48.cc`<br>`lib/dsp/resampler_rx_65_32.cc`<br>`lib/dsp/resampler_tx_down.cc` | `openuwb_dsp` | 解除单核编译热点，保持 `extern template` |
| **RENAME** | `include/openuwb/dsp/demod_sic_avx512.h`<br>`lib/dsp/uwb_demod_sic_avx512.cc` | `include/openuwb/dsp/simd_kernels_avx512.h`<br>`lib/dsp/simd_kernels_avx512.cc` | `openuwb_dsp` | 去除误导性协议名，纯向量算子核 |
| **SPLIT** | `include/openuwb/dsp/detector_core.h`<br>`lib/dsp/uwb_detector_core.cc`<br>`include/openuwb/dsp/preamble_verifier_sc16.h` | `include/openuwb/dsp/sliding_energy.h` + `.cc`<br>`include/openuwb/phy/hrp/rx/acq/energy_preamble_detector.h` + `.cc` | `openuwb_dsp`<br>`openuwb_phy_hrp` | 通用滑动能量留 `dsp`，HRP 前导检测状态机归 `phy_hrp` |
| **MOVE** | `include/openuwb/dsp/tx_pulse_event.h`<br>`include/openuwb/dsp/tx_sparse_synth.h`<br>`lib/dsp/uwb_tx_sparse_synth.cc` | `include/openuwb/phy/hrp/tx/tx_pulse_event.h`<br>`include/openuwb/phy/hrp/tx/tx_sparse_synth.h`<br>`lib/phy/hrp/tx/tx_sparse_synth.cc` | `openuwb_phy_hrp` | 感知 HRP 前缀快照的合成器归位 TX 基带 |
| **NEW** | *(取自原 `qm35_tracker` / `scheduled_extractor`)* | `include/openuwb/phy/hrp/common/grid_math.h` | `openuwb_phy_hrp` | 独立槽位预测与 `48/65` 坐标换算纯函数 |
| **SPLIT** | `include/openuwb/phy/hrp/common/profile.h` (544L) | `include/openuwb/phy/hrp/common/frame_params.h`<br>`include/openuwb/phy/hrp/rx/demod_config.h` | `openuwb_phy_hrp` | 拆解 `Qm35825Profile` 上帝类，去芯片名 |
| **MOVE** | `lib/phy/hrp/uwb_sync_cir_core.cc` | `lib/phy/hrp/common/sync_cir_core.cc` | `openuwb_phy_hrp` | `lib/phy/hrp/` 子目录对齐 |
| **MOVE** | `lib/phy/hrp/uwb_hrp_mod_core.cc` | `lib/phy/hrp/tx/hrp_mod_core.cc` | `openuwb_phy_hrp` | 头保持 `phy/hrp/tx/hrp_mod_core.h`（FCS 契约） |
| **NEW** | *(抽离自 `runtime/tx/tx_frame_source.h`)* | `include/openuwb/phy/hrp/tx/tx_frame_spec.h` | `openuwb_phy_hrp` | 纯内存单帧调制规格 `TxFrameSpec` |
| **MOVE+PURE** | `include/openuwb/runtime/tx/tx_waveform_builder.h`<br>`lib/runtime/tx/uwb_tx_waveform_builder.cc` | `include/openuwb/phy/hrp/tx/waveform_synthesizer.h`<br>`lib/phy/hrp/tx/waveform_synthesizer.cc` | `openuwb_phy_hrp` | 剥离全部文件/环境变量 I/O，纯内存合成 |
| **MOVE** | `include/openuwb/runtime/rx/live_acquisition.h` | `include/openuwb/phy/hrp/rx/acq/delay_autocorr_acquirer.h` | `openuwb_phy_hrp` | `DelayAutocorrAcquirer` |
| **MOVE** | `include/openuwb/runtime/rx/preamble_xcorr_acquisition.h`<br>`lib/runtime/rx/uwb_preamble_xcorr_acquisition.cc` | `include/openuwb/phy/hrp/rx/acq/folded_preamble_acquirer.h`<br>`lib/phy/hrp/rx/folded_preamble_acquirer.cc` | `openuwb_phy_hrp` | `FoldedPreambleAcquirer` |
| **MOVE** | `include/openuwb/dsp/autocorr_gate.h` | `include/openuwb/phy/hrp/rx/acq/scan_gate.h` | `openuwb_phy_hrp` | `ScanGate`（CLI 解析迁至 `apps/openuwb_rx`） |
| **MOVE** | `include/openuwb/runtime/rx/target_lock_core.h`<br>`lib/runtime/rx/uwb_target_lock_core.cc` | `include/openuwb/phy/hrp/rx/periodic_lock_tracker.h`<br>`lib/phy/hrp/rx/periodic_lock_tracker.cc` | `openuwb_phy_hrp` | `PeriodicLockTracker`（剥离互斥锁为纯状态机） |
| **MERGE** | `include/openuwb/phy/hrp/rx/{demod_*,rx_*,softchip_fir_diag}.h` (19 个内部头) | `include/openuwb/phy/hrp/rx/detail/{stage_timing,stage_cfo,stage_sfd,stage_cir_cmf,stage_decode,execution_plan,stage_aggregate}.h` | `openuwb_phy_hrp` | 按接收机 6 大物理阶段归并，收敛顶层公开面 |
| **RENAME** | `include/openuwb/phy/hrp/rx/demod_pipeline.h`<br>`lib/phy/hrp/uwb_demod_*.cc` (10 个，含拆分 3,337L 文件) | `include/openuwb/phy/hrp/rx/demodulator.h`<br>`lib/phy/hrp/rx/{demodulator,stage_*}.cc` (11 个) | `openuwb_phy_hrp` | 提供 `demodulate_burst()` 与 `BurstDemodulator` |
| **RENAME** | `include/openuwb/radio/*` & `lib/radio/*` | `rx_stream_source.h`, `uhd_rx_stream_source.{h,cc}`, `tx_burst_sink.h`, `uhd_tx_burst_sink.{h,cc}`, `file_tx_burst_sink.{h,cc}`, `trx_echo_backend.h`, `uhd_trx_echo_backend.{h,cc}`, `uhd_config.h` | `openuwb_radio` | 统一至 `openuwb::radio` 命名空间与对称接口名 |
| **NEW** | *(收编全仓 4 处系数寻址与槽位池)* | `include/openuwb/runtime/core/{resource_locator,bounded_slot_pool,worker_affinity}.h` + `.cc` | `openuwb_runtime_core` | 充实公共运行时底座 |
| **SPLIT** | `lib/runtime/tx/uwb_tx_frame_source.cc` (2,234L)<br>`include/openuwb/runtime/tx/tx_pipeline.h` + `.cc` | `lib/runtime/tx/frame_source_{static,stream,factory}.cc`<br>`include/openuwb/runtime/tx/tx_engine.h` + `.cc` | `openuwb_runtime_tx` | 拆分巨型源，正名 `TxEngine` |
| **SPLIT** | `include/openuwb/runtime/rx/live_packet_processor.h` + `.cc` | `include/openuwb/runtime/rx/rx_burst_processor.h` + `.cc`（池入 `runtime/core`） | `openuwb_runtime_rx` | 解耦无线程单包处理核与多线程槽位池 |
| **NEW** | *(提炼自 `apps/live_rx_session.cc` + `timed_replay_source.h`)* | `include/openuwb/runtime/rx/continuous_rx_engine.h` + `.cc`<br>`include/openuwb/runtime/rx/timed_replay_source.h` | `openuwb_runtime_rx` | 唯一标准盲捕获+锁相连续流接收引擎 |
| **SPLIT** | `include/openuwb/runtime/rx/uhd_sc16_pipeline.h`<br>`lib/runtime/rx/scheduled_pipeline.cc` (2,530L) | `include/openuwb/runtime/rx/scheduled_rx_engine.h`<br>`lib/runtime/rx/{window_ring_pool,scheduled_rx_engine}.cc` | `openuwb_runtime_rx` | 去 `Uhd` 前缀，复用 `RxBurstProcessor` |
| **REFACTOR** | `include/openuwb/runtime/sensing/{monostatic_echo_pipeline,bistatic_rx_pipeline}.h` + `.cc` | `include/openuwb/runtime/sensing/{monostatic_radar_engine,bistatic_radar_engine}.h` + `.cc` | `openuwb_runtime_sensing` | 单站脱离 `runtime_tx`；双站复用 `ContinuousRxEngine` |
| **MOVE** | `apps/{uwb_dw3000_live,live_rx_config,console_reporter}.{h,cc}` | `apps/openuwb_rx/{main.cc,rx_cli.h,rx_cli.cc,console_reporter.h,console_reporter.cc}` | `openuwb_rx` | 与 `apps/openuwb_tx/`、`apps/openuwb_radar/` 对称薄壳化 |

---

## 6. 静态架构门禁升级规格（`tools/check_layer_boundaries.py`）

Phase 5 必须扩展 `tools/check_layer_boundaries.py`，将本次破坏性重构成果固化为自动化门禁（违反任一条直接返回非零退出码）：

1. **细粒度子域单向 DAG 校验**：
   - 将 `phy` 细化为 `phy/hrp/common`、`phy/hrp/tx`、`phy/hrp/rx` 三个独立节点：`phy/hrp/tx` 与 `phy/hrp/rx` 均只能依赖 `support`、`dsp`、`phy/hrp/common`，**严禁 `tx` 与 `rx` 互相 `#include`**。
2. **`detail/` 内部头封装校验**：
   - 严禁 `include/openuwb/runtime/`、`lib/runtime/`、`include/openuwb/{sic,sensing,twr}/`、`lib/{sic,sensing,twr}/`、`apps/` 包含 `openuwb/phy/hrp/rx/detail/*`（仅允许 `include/openuwb/phy/hrp/rx/`、`lib/phy/hrp/rx/` 及显式登记的 `tests/unit/phy/` 单阶段测试文件包含）。
3. **纯算法层零 I/O 与零线程污染校验**：
   - 扫描 `include/openuwb/{dsp,phy,sic,sensing}` 与 `lib/{dsp,phy,sic}`：严禁出现 `#include <fstream>`、`#include <filesystem>`、`std::getenv`、`fopen`、`#include <thread>`、`#include <mutex>`、`#include <condition_variable>`。
4. **历史废弃命名空间清零校验**：
   - 扫描 `include/openuwb/`、`lib/`、`apps/`：严禁再次定义或使用已废除的历史命名空间 `namespace (core|mod|demod|rxopt|live|pipeline|experiment|uhd|echo|radar|radar_meta)`。
5. **CMake 链接隔离校验**：
   - 保持既有 `openuwb_radio` 私有链接 `UHD::UHD` 与 `openuwb_twr_core` 零 `phy_hrp` 链接校验；
   - 新增断言：`lib/runtime/CMakeLists.txt` 中 `openuwb_runtime_sensing` 与 `apps/CMakeLists.txt` 中 `openuwb_radar` **严禁链接 `openuwb_runtime_tx`**。

---

## 7. 验收标准与全预设门禁清单

所有命令必须在仓库根目录下带 `env -u LD_LIBRARY_PATH` 执行，全部通过方可判定重构完成：

1. **静态架构与边界门禁**：
   ```sh
   python3 tools/check_layer_boundaries.py
   ```
   *标准*：`OK`，0 违规。

2. **四类单功能域快速开发预设（验证裁剪正交性，重点验证 `dev-radar` 零 `runtime_tx` 编译）**：
   ```sh
   for preset in dev-rx dev-tx dev-twr dev-radar; do
     env -u LD_LIBRARY_PATH cmake --preset "$preset"
     env -u LD_LIBRARY_PATH cmake --build --preset "$preset" -j
   done
   ```
   *标准*：4 个单域预设配置与全目标编译 0 错误、0 `-Winvalid-pch` 警告。

3. **主力 AVX2 全量构建、CTest 与外部安装消费者闭环**：
   ```sh
   PREFIX=$(mktemp -d /tmp/openuwb_install_verify.XXXXXX)
   env -u LD_LIBRARY_PATH cmake --preset native-avx2
   env -u LD_LIBRARY_PATH cmake --build --preset native-avx2 -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/native-avx2 -E "uwb_qa_uwb_uhd_backend_device.cc" -LE "heavy" --output-on-failure -j
   env -u LD_LIBRARY_PATH cmake --install build/native-avx2 --prefix "$PREFIX"
   env -u LD_LIBRARY_PATH sh tests/integration/install_consumer/run_native_install_consumer.sh --prefix "$PREFIX"
   rm -rf "$PREFIX"
   ```
   *标准*：包括 `uwb_qa_twr_frame.cc`（唯一 FCS 扫描）、`uwb_qa_dw3000_live_console`（`openuwb_rx` CLI 与控制台契约）、`uwb_qa_refactor_contracts.cc` 在内的全部测试 100% 通过，且安装消费者输出 `ALL OK`。

4. **跨指令集与无硬件门禁**：
   - **无 UHD 构建与测试**：`native` 对应 `no-uhd` 预设全量编译 + `ctest -LE "heavy"` 全绿（验证 `timed` 无 replay 严格 fail-closed）；
   - **AVX-512 宽指令编译门禁**：`native-avx512` 预设全量编译 0 错误（无 AVX-512 硬件主机仅编译并核验符号，不运行二进制）；
   - **标量调试门禁**：`scalar-debug` 预设全量编译 + `ctest -L "core|rx_sic|twr|sensing" -LE "heavy"` 全绿。

---

## 8. 验收未完成任务清单（2026-12-07 复核补齐项 — 已全部完成）

以下 9 项任务（`P0-1..4`、`P1-1..4`、`P2-1`）已全部落地并完成跨预设门禁验收：

### P0（高优先级：门禁、编译警告与纯度红线）

1. **[已完成] `P0-1` 补齐静态架构门禁漏检（对应 `§6`）**
   - `tools/check_layer_boundaries.py` 已补齐 `phy/hrp/{common,tx,rx}` DAG 细化、`<thread>`/`<mutex>`/`<condition_variable>` 纯度拦截（覆盖 `dsp/phy/sic/sensing`）、`rxopt`/`experiment`/`hrp::rx::core`/`namespace core` 拦截、`openuwb_runtime_sensing` / `openuwb_radar` 禁链 `openuwb_runtime_tx` 校验，以及全 `include/openuwb/` `#pragma once` 护栏。
2. **[已完成] `P0-2` 清零 `openuwb_twr_core` 的 `-Winvalid-pch` 警告（对应 `§7.2`）**
   - `lib/CMakeLists.txt` 已将 `openuwb_twr_core` 移出 `uwb_lib_pch_simd` 复用列表，`dev-twr` 与 `native-avx512` 构建均 0 `-Winvalid-pch` 警告。
3. **[已完成] `P0-3` 清理 Layer 1A 纯算法层线程、互斥锁与 `std::getenv` 残留（对应 `§3.1.1`、`§3.3.7`、`Part C.4`）**
   - 已移除 `dsp/rational_resampler.h`、`dsp/sliding_energy.h`、`phy/hrp/rx/acq/energy_preamble_detector.h` 线程/互斥锁；`PeriodicLockTracker` 拆为纯单线程状态机，跨线程 `LockFeedbackQueue` 移至 `include/openuwb/runtime/rx/lock_feedback_queue.h`；`lib/sic/` 两处 `std::getenv` 改为显式配置字段。
4. **[已完成] `P0-4` 清零残留废弃命名空间 `rxopt`、`hrp::rx::core` 与 `experiment`（对应 `§2.2`、`§3.1.4`）**
   - 已全部归一为 `openuwb::hrp::rx` / `openuwb::hrp::rx::detail` 与 `openuwb::bench`。

### P1（中优先级：目录合并、配置拆解、接口正名与大文件拆分）

5. **[已完成] `P1-1` 完成 `phy/hrp/rx/` 碎片头真合并与 `lib/phy/hrp/rx/` 源码归位拆分（对应 `Part C.4`）**
   - 20 个旧顶层头实装合入 `include/openuwb/phy/hrp/rx/detail/`（7 个头）并删除顶层旧文件；`sync_kernels.h` 下沉 `phy/hrp/common/`；`lib/phy/hrp/uwb_demod_*.cc` 迁入 `lib/phy/hrp/rx/stage_*.cc`，3,333 行 `uwb_demod_softchips_payload.cc` 拆为 `stage_cmf_softchips.cc` + `stage_phr_payload_decode.cc`。
6. **[已完成] `P1-2` 结构化拆解 `HrpDemodConfig` 并移除 `Options::normalized()` 补丁（对应 `Part C.4`）**
   - `HrpDemodConfig` 已聚合 `HrpFrameParams frame;`、`TimingConfig timing;`、`CfoConfig cfo;`、`CirConfig cir;`、`DecodeConfig decode;` 与正交枚举 `CmfPathMode` / `CfoRefitMode`，删除 `Options::normalized()` 与 `apply_realtime_demod_fast_defaults()`。
7. **[已完成] `P1-3` 完成 `openuwb_radio` 文件与接口对称正名（对应 `Part E`）**
   - 已重命名为 `rx_stream_source.h`（`IRxStreamSource` / `ReplayRxStreamSource`）、`uhd_rx_stream_source.{h,cc}`（`UhdRxStreamSource`）、`tx_burst_sink.h`（`ITxBurstSink`）、`uhd_tx_burst_sink.{h,cc}`、`file_tx_burst_sink.{h,cc}`、`fake_tx_burst_sink.h`、`trx_echo_backend.h`（`ITrxEchoBackend`）、`uhd_trx_echo_backend.{h,cc}`、`fake_trx_echo_backend.h`、`uhd_config.h`。
8. **[已完成] `P1-4` 拆分超长源码与消除剩余重复胶水（对应 `Part D.1`、`G.1–G.3`、`H`）**
   - `uwb_tx_frame_source.cc` 拆为 `frame_source_{static,stream,factory}.cc` + `frame_source_internal.h`；`make_sic_template_bundle()` 迁入 `openuwb_sic` 为 `build_sic_reference_templates()`；`bistatic_radar_engine.cc` 改用 `runtime::load_binary_vector<float>`。
   - **架构边界说明**：`lib/runtime/rx/scheduled_rx_engine.cc` 需同时支持 `65/32`（491.52 MS/s）重采样、`radar_cir_one` 专用路径及 `cir_sink` 抽取，与连续流 `65/48` `RxBurstProcessor` 保持独立职责边界。

### P2（低优先级：杂项规范与命名收尾）

9. **[已完成] `P2-1` 杂项规范、命名与调试耗时收尾（对应 `§3.3.6`、`Part G.2`、`§7.4`）**
   - 全仓 `include/openuwb/` 已统一为 `#pragma once` 并纳入 `check_layer_boundaries.py` 门禁；`fixed_tone_cancel_source.{h,cc}` 已正名为 `tone_cancel_source.{h,cc}`；`cir_sink.{h,cc}` 保持紧凑（152L/550L）无需过度拆分；`scalar-debug` 下 `uwb_qa_uwb_radar_timing_core.cc` 降至 15.19s，全量 `core|rx_sic|twr|sensing` 59/59 通过。
