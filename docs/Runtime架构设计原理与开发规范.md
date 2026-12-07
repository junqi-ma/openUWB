# OpenUWB Runtime 架构设计原理与开发规范（v1.0）

- **适用范围**：Layer 2 `openuwb::runtime::{core, tx, rx, sensing}`（`include/openuwb/runtime/**`、`lib/runtime/**`）及其上层薄壳应用 `apps/`。
- **基线版本**：`main`（`004e7f6`，已完成 `phy/hrp/tx` 与 `phy/hrp/rx` Phase R1 重构）。
- **核心定位**：参考 GNU Radio 的“流图（Flowgraph）”拓扑清晰度与节点职责正交性，同时**刻意省略其重型动态运行时**，保持原生 C++17 静态编译期装配、确定性内存池与硬实时零分配热路径。

---

## 1. 设计原理：轻量级静态流图模型（Flowgraph-without-the-Weight）

OpenUWB 的 `runtime` 层把“发包 / 收包 / 感知”抽象为**编译期静态装配的有向数据流图**。

### 1.1 我们借鉴 GNU Radio 的部分 vs. 刻意舍弃的部分

| 维度 | 借鉴 GNU Radio 的设计思想 | OpenUWB刻意舍弃的复杂度 |
|---|---|---|
| **拓扑可见性** | 数据流向明确：`Source -> Buffer/Pool -> Scheduler/Gate -> Processor -> Sink` | 不引入运行时动态 `connect()` / `disconnect()` 拓扑求解器 |
| **节点职责正交** | 硬件 I/O、并发缓冲、时序门控、DSP 处理、结果输出严格拆分成独立组件 | 不引入通用 `gr::block` 基类、动态块注册表或反射工厂 |
| **速率域与背压** | 显式区分采样率域（native vs work），有界队列实现背压与丢包计数 | 不引入通用 `pmt::pmt_t` 无类型异步消息总线或运行时端口协商 |
| **装配与跨语言** | `apps/` 作为顶层组装脚本/薄壳，将配置注入流图 | 不引入 Python/SWIG 绑定层或跨语言流图解释器 |

### 1.2 六种标准流图角色与映射

每条 `runtime` 流水线均由以下 **5 类数据流节点 + 1 个静态流图引擎** 组成：

| 节点角色 | 职责定位 | 线程与分配约束 | 现有典型组件 |
|---|---|---|---|
| **1. Source（输入源）** | 提供连续样点流或待发射帧序列 | 可持流接口（`openuwb::radio`），只负责读/生成原始数据，不做解调 | `IRxStreamSource`（`UhdRxStreamSource` / `ReplayRxStreamSource`）、`FixedToneCancelSc16Source`、`ITxFrameSource` |
| **2. Ring / Pool（有界缓冲）** | 隔离生产者与消费者线程；预分配槽位 | **容量有界**，满时非阻塞返回 `false` 并计 `drop/underrun`，停机时排空 | `BoundedSlotPool<SlotT>`、`PacketSlotPool`、`Sc16WindowRingPool` |
| **3. Scheduler / Gate（门控与计划）** | 根据周期预测、时隙表或锁状态决定何时采集/跳过/提交 | 纯状态机或纯时序规划，不做阻塞 I/O | `BurstScheduleGrid`、`TimedRxPlanCore`、`ScanGate`、`PeriodicLockTracker`（PHY） |
| **4. Processor（无状态/每Worker处理器）** | 每工作线程独占一份实例：重采样、可选 SIC、TX 合成或 RX 解调 | 借用只读模板，预分配 scratch，**热路径零堆分配**，无锁、不访问 Sink | `RxBurstProcessor`、`WaveformSynthesizer`（PHY）、`demodulate_burst()`（PHY） |
| **5. Sink（输出汇）** | 接收解调结果、CIR 记录或异步遥测；驱动硬件发射 | 可在独立输出路径或回调中格式化/写盘/发 UDP，严禁阻塞采集线程 | `ITxBurstSink`（`UhdTxBurstSink` / `FileTxBurstSink`）、`ICirSink`（`Ucr5UdpCirSink` / `FileCirSink` / `MultiCirSink`）、`ContinuousRxEventSink` |
| **6. Engine（静态流图装配器）** | 拥有流图节点、管理线程启动/停机/join、汇总统计 | 通过构造函数注入依赖，析构 RAII 安全停机，不解析 CLI 字符串 | `ContinuousRxEngine`、`ScheduledRxEngine`、`TxEngine`、`BistaticRadarEngine`、`MonostaticRadarEngine` |

---

## 2. 层次边界与单向依赖 DAG

`runtime` 位于硬件抽象层 `openuwb_radio` 与基带/算法层（`phy_hrp` / `sic` / `sensing`）之上，是整个工程的**编排枢纽**。

```mermaid
flowchart LR
    support["openuwb_support"] --> dsp["openuwb_dsp"]
    dsp --> phy_hrp["openuwb_phy_hrp"]
    phy_hrp --> sic["openuwb_sic"]
    phy_hrp --> sensing["openuwb_sensing"]
    support --> radio["openuwb_radio (PRIVATE UHD)"]
    radio --> rt_core["openuwb_runtime_core"]
    support --> rt_core
    rt_core --> rt_tx["openuwb_runtime_tx"]
    phy_hrp --> rt_tx
    dsp --> rt_tx
    rt_core --> rt_rx["openuwb_runtime_rx"]
    phy_hrp --> rt_rx
    sic --> rt_rx
    sensing --> rt_rx
    rt_rx --> rt_sensing["openuwb_runtime_sensing"]
    sensing --> rt_sensing
    rt_tx --> apps["apps/ (Thin CLI Shell)"]
    rt_rx --> apps
    rt_sensing --> apps
```

### 2.1 五条依赖红线（静态门禁 `tools/check_layer_boundaries.py` 覆盖范围）

1. **UHD 绝对隔离**：`runtime` 严禁 `#include <uhd/...>`，只能通过 `openuwb::radio` 的抽象接口（`IRxStreamSource`、`ITxBurstSink`、`ITrxEchoBackend`）与硬件交互，保证 `no-uhd` 预设全量可编。
2. **禁止穿透 PHY `detail/`**：`runtime` 严禁 `#include <openuwb/phy/hrp/tx/detail/...>` 或 `<openuwb/phy/hrp/rx/detail/...>`，只能调用 `phy/hrp` 公共契约头。
3. **禁止 CLI 文案耦合**：`runtime` 严禁出现 `--xxx` 命令行参数字符串。配置错误只抛出纯域语义异常或返回错误字符串，由 `apps/` 负责映射或附加 CLI 参数提示（参见 `ScanGate` / `rx_cli.cc`）。
4. **`runtime/core` 严格单向**：`runtime/core` 只提供通用设施（`BoundedSlotPool`、`WorkerReadyInfo`、`TimedRxPlanCore`、`ResourceLocator`、`ScheduledDumpIo`），严禁反向依赖 `runtime/{tx, rx, sensing}`。
5. **子域单向复用**：`runtime/sensing` 可复用 `runtime/rx`（如 `ContinuousRxEngine`、`ICirSink`），但 `runtime/rx` 与 `runtime/tx` 不得反向依赖 `runtime/sensing`。

---

## 3. 四条标准流图参考拓扑

新增或改造 `runtime` 流水线时，必须先画出与以下四条现网参考流图同构的拓扑图，明确**速率域**与**线程边界**。

### 3.1 连续接收流图：`ContinuousRxEngine`（`openuwb::runtime::rx`）

```mermaid
flowchart LR
    Src["IRxStreamSource (737.28 MS/s SC16)"] --> Tone["Optional FixedToneCancelSc16Source"]
    Tone --> Ring["Power-of-Two SC16 Ring"]
    Ring --> Acq["Acquirer + ScanGate + PeriodicLockTracker"]
    Acq --> Pool["BoundedSlotPool of PacketJob"]
    Pool --> W["N x RxBurstProcessor (65/48 to 998.4 MS/s + Optional SIC + demodulate_burst)"]
    W --> Sink["ContinuousRxEventSink / ICirSink"]
    W -->|"LockFeedbackQueue"| Acq
```

- **采集/门控线程**：写入 SC16 环形缓冲，执行前端扫描（受 `ScanGate` 控制），消费来自 worker 的 `LockFeedbackQueue` 反馈并提交 `PacketJob`。
- **Worker 线程池**：每个 worker 独占一个 `RxBurstProcessor`，完成 `65/48` 重采样、可选 L1/L2 SIC 与 `demodulate_burst()`，并通过 `ContinuousRxEventSink` 上报。

### 3.2 定时窗口接收流图：`ScheduledRxEngine`（`openuwb::runtime::rx`）

```mermaid
flowchart LR
    Src["IRxStreamSource or ReplayRxStreamSource"] --> Plan["TimedRxPlanCore (Native Ticks)"]
    Plan --> Pool["Sc16WindowRingPool"]
    Pool --> W["N x RxBurstProcessor (998.4 MS/s)"]
    W --> Out["PipelineLedger / ScheduledDumpIo"]
```

- **Fail-Closed 契约**：`timed_mode == true` 且无回放/定时源时必须 fail-closed 拒绝启动。

### 3.3 实时发射流图：`TxEngine`（`openuwb::runtime::tx`）

```mermaid
flowchart LR
    FS["ITxFrameSource"] --> Grid["BurstScheduleGrid (Native Ticks)"]
    Grid -->|"Static Path"| StaticBuf["Single-Buffer Zero-Copy Loop"]
    Grid -->|"Real-Time Path"| Pool["TxSlotPool"]
    Pool --> Synth["1..N x WaveformSynthesizer"]
    Synth --> Send["Send Thread (Device-Time Tracking)"]
    StaticBuf --> Sink["ITxBurstSink"]
    Send --> Sink
```

- **双路径边界**：`frame_source == nullptr` 或 `frame_source->is_static()` 时保持零拷贝单缓冲路径，不启合成线程；动态源启用 `TxSlotPool` + `1..N` 合成 worker + 发送线程。

### 3.4 双站与单站雷达流图：`BistaticRadarEngine` & `MonostaticRadarEngine`（`openuwb::runtime::sensing`）

```mermaid
flowchart LR
    subgraph Bistatic["BistaticRadarEngine"]
        direction LR
        CRE["ContinuousRxEngine (Reuse)"] --> BSink["Ordered ICirSink (UDP / File)"]
    end
    subgraph Monostatic["MonostaticRadarEngine"]
        direction LR
        Echo["ITrxEchoBackend + BurstScheduleGrid"] --> RPool["Bounded RadarBurstPool"]
        RPool --> RW["N x DSP Workers (65/48 or 65/32 + radar_cir)"]
        RW --> MSink["ICirSink"]
    end
```

- **复用示范**：`BistaticRadarEngine` 直接组合复用 `ContinuousRxEngine` 并实现其 `ContinuousRxEventSink` / `ICirSink` 输出，避免再造一套环形缓冲与锁相循环。

---

## 4. 统一代码规范（目录、命名与 Engine 四件套）

### 4.1 目录、文件与命名约定

- **文件路径**：
  - 公共头文件：`include/openuwb/runtime/<subdomain>/<snake_case>.h`
  - 实现文件：`lib/runtime/<subdomain>/<snake_case>.cc`
  - `<subdomain>` 仅限：`core`、`tx`、`rx`、`sensing`。
- **禁止 `uwb_` 旧文件前缀**：新文件不得命名为 `uwb_*.cc` / `uwb_*.h`（存量遗留文件在重构时逐步收敛）。
- **一类职责一文件**：`Engine`、`SlotPool` / `RingPool`、`Source`、`Sink` 各自独立头文件。严禁在一个 `*_engine.h` 内混装 `RingPool`、`ReplaySource` 或与 `runtime::core` 重复的基础 struct。
- **公共基础唯一归属**：`WorkerReadyInfo`、`BoundedSlotPool`、`apply_worker_affinity`、`ResourceLocator`、`TimedRxPlanCore` 等公共原语唯一归属 `openuwb::runtime`（`runtime::core`），子域禁止重新定义同名 struct。
- **ABI 导出与实现下沉**：公共头只保留轻量 POD `Config`/`Stats`、接口声明与必要的短小内联访问器；重型逻辑与线程循环下沉至 `.cc`，对外导出的类与自由函数统一标注 `UWB_API`。

### 4.2 Engine 标准“四件套”契约

每个新 Engine（如 `<Name>Engine`）必须遵循以下统一接口骨架：

```cpp
// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <openuwb/support/api.h>
#include <atomic>
#include <cstdint>
#include <string>

namespace openuwb::runtime::<subdomain> {

/// 1. 纯值类型配置：提供 Default()，不持有文件/线程句柄，不包含 CLI 参数名。
struct <Name>Config {
    double native_rate_hz = 737.28e6;
    size_t pool_capacity = 16;
    size_t workers = 1;
    uint64_t max_bursts = 0; // 0 = unlimited until duration_s or request_stop()
    double duration_s = 0.0; // <= 0 = unlimited

    static <Name>Config Default() { return <Name>Config{}; }
};

/// 2. 统计快照：纯 POD / 值类型，显式暴露吞吐、背压丢包、超时与异常计数。
struct <Name>Stats {
    uint64_t submitted = 0;
    uint64_t completed = 0;
    uint64_t dropped_pool_full = 0;
    uint64_t radio_overruns = 0;
    double elapsed_s = 0.0;
};

/// 3. 可选事件汇：将引擎编排与 stdout / 文件 / 网络输出完全解耦。
class UWB_API I<Name>EventSink {
public:
    virtual ~I<Name>EventSink() = default;
    virtual void on_info(const std::string& line) = 0;
    // 按需补充强类型事件回调
};

/// 4. 静态流图引擎：构造函数注入硬件抽象与 Sink；RAII 保证析构安全停机。
class UWB_API <Name>Engine {
public:
    <Name>Engine(const <Name>Config& cfg,
                 openuwb::radio::I...& backend,
                 I<Name>EventSink* sink = nullptr);
    ~<Name>Engine();

    <Name>Engine(const <Name>Engine&) = delete;
    <Name>Engine& operator=(const <Name>Engine&) = delete;

    /// 阻塞式运行直到达到停止条件或 request_stop()；配置非法或硬件失败返回 false。
    bool run(<Name>Stats& stats_out, std::string& error);
    void request_stop();

private:
    <Name>Config cfg_;
    std::atomic<bool> stop_requested_{ false };
};

} // namespace openuwb::runtime::<subdomain>
```

> **生命周期约束**：若某引擎因外部驱动模型需要非阻塞模式，允许拆分为 `start(std::string& error)` / `request_stop()` / `stop(<Name>Stats& stats_out)`，但**析构函数必须自动触发 `request_stop()` 并 `join()` 所有后台线程**，绝不允许孤儿线程泄露。

### 4.3 Processor 标准契约

对标 `RxBurstProcessor`：
- **每 Worker 独占实例**：Processor 拥有自己的重采样器与 scratch 缓存，**无锁、不共享可变状态**。
- **借用不可变资源**：滤波系数与参考前导模板（`sync_template`）在构造时传入并由调用方保证生命周期。
- **零外部依赖**：严禁持有 `Reporter`、`EventSink`、全局队列或 `PeriodicLockTracker` 引用；只做纯粹的数据变换并返回强类型 `Result`。

---

## 5. SDR 实时线程、缓冲与 Fail-Closed 契约

### 5.1 四类线程的权限矩阵

| 线程类别 | 职责 | 允许操作 | 严禁操作 |
|---|---|---|---|
| **Radio I/O 线程** | 驱动 `IRxStreamSource` / `ITxBurstSink` / `ITrxEchoBackend` | 读写预分配定长缓冲区、读写原子/环形计数 | 动态 `malloc/new`、写文件、打印 `stdout`、重型 DSP |
| **Acq / Scheduler 线程** | 扫描环形缓冲、运行 `ScanGate` / `PeriodicLockTracker` / `BurstScheduleGrid` | 非阻塞向 `BoundedSlotPool` 提交槽位（满则丢弃并计数） | 在持有池锁时拷贝大样点块、阻塞等待 worker |
| **DSP Worker 线程** | 执行重采样、SIC、TX 合成、RX 解调 / CIR 估计 | 使用线程独占的 `RxBurstProcessor` / `DemodScratch` | 动态扩容热路径缓冲、直接访问硬件流或 `std::cout` |
| **Sink / Control 线程** | 消费已完成结果、写 `.ucr4`/`.jsonl`/UDP 或打印控制台 | 格式化日志、文件/网络 I/O、周期打印统计快照 | 反向阻塞 Radio I/O 或污染实时线程内存 |

### 5.2 有界队列与背压契约

- 所有跨线程数据传递必须通过有界容器（优先复用 `<openuwb/runtime/core/bounded_slot_pool.h>` 的 `BoundedSlotPool<SlotT>`）：
  - `submit()` 在锁外填充槽位，池满或停机时**立即返回 `false`**，由生产者累加 `dropped_*` 计数；
  - `stop()` 必须排空已入队槽位并等待所有 worker 退出；
  - Worker 线程内抛出的异常必须被捕获并经由 `start()` / `run()` / `failure()` 向上层传播（fail-closed，不得静默吞掉）。

### 5.3 采样率域、坐标与 Fail-Closed 规则

1. **命名区分速率域与坐标系**：
   - 原生硬件域（如 `737.28 MS/s` 或 `491.52 MS/s`）统一使用 `*_native` / `native_rate_hz` / `*_ticks`。
   - 基带工作域（`998.4 MS/s`）统一使用 `*_work` / `work_rate_hz`。
   - 窗口内相对位置使用 `*_rel_work`，绝对位置与全局时隙索引禁止混用。
2. **Timed 模式 Fail-Closed**：`timed_mode == true` 时缺少有效 `Replay` 或定时源，必须返回错误，严禁悄悄回退成自由运行（untimed）模式。
3. **SIC 默认与回退契约**：`--sic off` 时保持零额外分配；开启 SIC 后 L0 旁路或失败路径必须 **fail-open**，保证输入工作缓冲逐字节不变地送入 `demodulate_burst()`。
4. **资源文件不进热路径**：`resampler_taps`、`sync_template` 必须在引擎启动前通过 `ResourceLocator`（`<openuwb/runtime/core/resource_locator.h>`）加载成内存 `std::vector`，以纯内存参数注入 Engine，Engine 热路径严禁调用 `std::getenv` 或 `fopen`。

### 5.4 性能不妥协红线（CPU 访存、零拷贝与调用粒度）

借鉴流图是为了**代码边界清晰**，绝不允许以牺牲 CPU L1/L2 局部性与内存带宽为代价：

1. **逻辑节点不等于物理拷贝或新增线程**：`Resample -> SIC -> Demod` 等同线程阶段必须保持融合与原地复用（如 `RxBurstProcessor` 直接复用预分配的 `work_` 缓冲区），严禁为了“流图外观”在阶段之间拆分额外线程或增加 DRAM 往返拷贝。
2. **虚函数 / 回调仅限块级或包级边界**：`IRxStreamSource`、`ITxBurstSink`、`I<Name>EventSink`、`ICirSink` 只允许在整块（如 65536 samples）或每包边界调用；**严禁**将 `virtual` 或 `std::function` 下沉到逐样点、逐 chip 或逐符号内循环。流装饰器（如 `FixedToneCancelSc16Source`）必须以整块就地（block-level in-place）方式工作。
3. **按频率选型缓冲结构（禁止锁池滥用）**：包级 / 窗口级调度默认复用 `BoundedSlotPool<SlotT>`（且 `submit(FillFn&&)` 保持模板参数编译期内联，不得退化为 `std::function`）；高频连续样点流（如 `737.28 MS/s` SC16）保留零拷贝 Power-of-Two Ring 或 SPSC 无锁缓冲，统一遵守“容量有界 + 显式丢包计数”契约即可。
4. **跨 TU 边界与基准回归门禁**：SIMD 紧密内循环保留在单编译单元或 `phy/hrp/.../detail/` 内联核中，`UWB_API` 仅标注在包级 / 引擎级入口；任何涉及数据面调度或缓冲的重构，完成后须按 `AGENTS.md` 执行串行同环境基准 sanity check（必要时采用 ABBA 配对），确认吞吐与访存无退化。

---

## 6. `apps/` 薄壳对称规范

`apps/` 下的主程序目录统一采用对称薄壳结构：

```text
apps/openuwb_<role>/
├── main.cc                # 信号处理 (SIGINT/SIGTERM) + 调用 cli 与 session
├── <role>_cli.h/.cc       # CLI 参数结构体、解析与参数合法性校验（CLI 报错文本唯一归属处）
├── <role>_session.h/.cc   # 加载资源 (ResourceLocator)、构造 radio + runtime Engine 并运行
└── console_reporter.h/.cc # （可选）实现 EventSink，负责 stdout 协议输出
```

- **职责红线**：`apps/` 只做“CLI 解析 -> 资源加载 -> 组装 `radio` 与 `runtime` -> 输出报告”，**严禁在 `apps/` 中实现协议状态机、DSP 数学核或直接管理底层线程/环形缓冲**。

---

## 7. 新增一个 Runtime 流图的标准参考流程（7 步 Checklist）

每当需要新增一条流水线（或重做既有 Engine）时，按以下步骤推进：

1. **画流图与定速率域**：写出 `Source -> Pool -> Gate/Grid -> Processor -> Sink` 拓扑，标明每段数据的采样率域（`native` vs `work`）、坐标原点与背压点。
2. **盘点复用组件**：优先复用 `runtime::core`（`BoundedSlotPool`、`TimedRxPlanCore`、`WorkerReadyInfo`、`ResourceLocator`）、`runtime::rx`（`RxBurstProcessor`、`ICirSink`、`ContinuousRxEngine`）及 `support::BurstScheduleGrid`，禁止复制粘贴现有 Engine。
3. **定义头文件系统契约**：在 `include/openuwb/runtime/<subdomain>/<name>_engine.h` 定义“四件套”（`Config` / `Stats` / `EventSink` / `Engine`），检查不包含 UHD、不包含 `phy/.../detail/`、不含 `--` CLI 字符串，并加上 `UWB_API`。
4. **实现 `.cc` 与零分配热路径**：在 `lib/runtime/<subdomain>/<name>_engine.cc` 实现线程装配、预分配槽位池、异常传播与 RAII `~Engine()`；在 `lib/runtime/CMakeLists.txt` 注册源文件到对应目标（`openuwb_runtime_{core,tx,rx,sensing}`）。
5. **接入 `apps/` 薄壳**：按 `<role>_cli` / `<role>_session` 模式组装资源、硬件抽象与引擎，将 CLI 错误上下文包装放在 `apps/`。
6. **编写无硬件确定性测试**：在 `tests/unit/runtime/` 下使用 `Fake*` / `File*` backend 覆盖：
   - 正常数据流闭环（端到端计数一致）；
   - 非法配置 / timed 无 replay 的 fail-closed 行为；
   - 池满背压（`dropped_*` 递增且不死锁）；
   - `request_stop()` 快速停机与 worker 异常传播。
7. **跑通静态与构建门禁**：
   ```sh
   python3 tools/check_layer_boundaries.py
   env -u LD_LIBRARY_PATH cmake --preset dev-avx2
   env -u LD_LIBRARY_PATH cmake --build --preset dev-avx2 -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/dev-avx2 -L "rx_sic|sensing|tx" --output-on-failure -j
   ```
   （改动公共头或安装规则时，合入前补跑 `tests/integration/install_consumer/run_native_install_consumer.sh` 与跨预设门禁；涉及数据面调度或缓冲改动时，补跑串行同环境性能 sanity check。）

---

## 8. 当前存量 `runtime` 收口状态与残余差距清单

对照本规范，`main`（`9cc7abe`，含 `refactor/phy-hrp-tx`、`refactor/phy-hrp-rx`、`refactor/runtime-rx`）与 `refactor/runtime-sensing-tx` 已完成下列清理。残余项仅在确有需求时继续拆分，不再作为合入门槛。

### 8.1 已完成项

1. **`runtime/rx` 职责拆分**：`ScheduledRxEngine` 的窗口环形池实现已移至 `lib/runtime/rx/window_ring_pool.cc`，worker 就绪状态与亲和性辅助收敛到 `runtime/core`；`scheduled_rx_engine.h` 由 748 行降至 632 行，公开面收敛为 `ScheduledRxConfig` / `ScheduledRxLedger` / 诊断结构 / `ScheduledRxEngine`。
2. **`WorkerReadyInfo` 重复定义消除**：现仅由 `include/openuwb/runtime/core/worker_affinity.h` 定义，`scheduled_rx_engine.h` 通过 `using` 复用。
3. **旧命名与旧文件前缀清零**：
   - `PipelineConfig` / `PipelineLedger` 已统一为 `ScheduledRxConfig` / `ScheduledRxLedger`；
   - `lib/runtime/` 下已无 `uwb_` 前缀源文件（`rx/cir_sink.cc`、`core/timed_rx_plan.cc`、`sensing/radar_control.cc`）；
   - `rx_burst_processor.h` 顶部注释已指向实际实现路径 `lib/runtime/rx/rx_burst_processor.cc`；
   - TX 侧帧源命名统一为 `*FrameSource`（含 `PushQueueFrameSource`），`TxEngine` / `MonostaticRadarEngine` 均补齐 `stop_requested()`，与 `BistaticRadarEngine` / `ScheduledRxEngine` 对齐。
4. **`docs/ARCHITECTURE.md` 已同步**：接口名统一为 `IRxStreamSource` / `ITxBurstSink` / `ITrxEchoBackend`；后续公共接口变更须同步更新该表。
5. **门禁扩展已落地**：`tools/check_layer_boundaries.py` 已覆盖 runtime CLI `--` 字符串（`[RTCLI]`）、Layer-1A 纯函数约束、私有 detail 头文件隔离、radio 头文件守卫，以及基于 `ALLOWED_DAG` 的反向依赖检测（含 `runtime/core`）。
6. **`runtime/sensing` 收口**：`MonostaticRadarConfig/Stats`、`BistaticRadarConfig/Stats` 命名统一（成员名冻结）；`RadarBurstProcessor` / `RadarBurstPool` 下沉至 `lib/runtime/sensing/monostatic_radar_engine.cc` 匿名命名空间，公共头由 276 行降至 203 行并移除传递包含；taps 定位与加载复用 `runtime::resolve_resource_file()` / `runtime::load_binary_vector<float>()`，`taps_realtime_minorder.txt` 语义保持不变。

### 8.2 残余项（非阻塞）

- `include/openuwb/runtime/rx/scheduled_rx_engine.h` 仍有 632 行，诊断、账本、配置与引擎同文件；若后续继续增长，可按“一类职责一文件”再拆。
- `monostatic_radar_engine.h` 因字段名冻结规则停在 203 行，未达到方案估计的 ~155 行；剩余体积主要来自公共配置/统计结构与 `RadarBurstOutput`，除格式外无可压缩空间。
- `PushQueueTxSource` -> `PushQueueFrameSource` 为源码级 ABI 命名变更，仓外消费者需同步改名（仓内引用已全部迁移）。
