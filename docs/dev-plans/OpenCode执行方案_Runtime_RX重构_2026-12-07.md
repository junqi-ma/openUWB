# OpenCode 多 Subagent 执行方案：Runtime RX 重构与全仓同步迁移（2026-12-07）

## 1. 文档信息与重构目标

- **目标域**：Layer 2 `openuwb::runtime::rx`（`include/openuwb/runtime/rx/`、`lib/runtime/rx/`）及关联共享原语 `openuwb::runtime::core`（`include/openuwb/runtime/core/`、`lib/runtime/core/`），同步迁移 `runtime/sensing`、`apps/`、`tests/`、门禁脚本与架构文档。
- **前置基线**：`main`（`004e7f6`，已合入 `refactor/phy-hrp-tx` 与 `refactor/phy-hrp-rx`），独立分支 `refactor/runtime-rx`。
- **依据规范**：[Runtime架构设计原理与开发规范.md](docs/Runtime架构设计原理与开发规范.md)。

### 1.1 已拍板的三项核心架构决策

1. **拆分 `scheduled_rx_engine.h`（748 行五合一）并统一配置/账本命名**
   - 将 `ReplayRxStreamSource` 拆至 `include/openuwb/runtime/rx/replay_rx_stream_source.h` + `lib/runtime/rx/replay_rx_stream_source.cc`。
   - 将 `SlotState` / `Sc16WindowSlot` / `Sc16WindowRingPool` 与 `sc16_to_cf32_{scalar,avx2}` 拆至 `include/openuwb/runtime/rx/window_ring_pool.h`（对应 `lib/runtime/rx/window_ring_pool.cc`），并将手写的 `#if defined(__AVX2__) && defined(__FMA__)` 统一为 `<openuwb/support/simd_config.h>` 的 `UWB_SIMD_HAVE_AVX2`。
   - 将 `PipelineConfig` 重命名为 `ScheduledRxConfig`，`PipelineLedger` 重命名为 `ScheduledRxLedger`（**冻结内部所有字段名**，保证 JSON 输出与回归脚本 100% 兼容）。
2. **`WorkerReadyInfo` 唯一归属 `runtime::core`**
   - 删除 `scheduled_rx_engine.h` 中重复定义的 `WorkerReadyState` / `WorkerReadyInfo`（原 `affinity_core` 字段）；统一复用 `openuwb::runtime::WorkerReadyState` / `openuwb::runtime::WorkerReadyInfo`（`<openuwb/runtime/core/worker_affinity.h>`，字段名 `cpu_core`）。
3. **清理冗余 `PacketSlotPool` 与遗留文件前缀**
   - 删除 `rx_burst_processor.{h,cc}` 中 0 生产调用的 `PacketSlotPool`（唯一单测消费者 `tests/unit/phy/qa_uwb_refactor_contracts.cc` 迁移至 `openuwb::runtime::BoundedSlotPool<PacketJob>`）。
   - 移除 `lib/runtime/` 下的 `uwb_` 旧文件前缀：`lib/runtime/rx/uwb_cir_sink.cc` -> `lib/runtime/rx/cir_sink.cc`，`lib/runtime/core/uwb_timed_rx_plan.cc` -> `lib/runtime/core/timed_rx_plan.cc`，同步清理过时注释。
   - 在 `tools/check_layer_boundaries.py` 增补 `runtime/` 禁止 CLI `--xxx` 字符串字面量门禁，并同步更新 `docs/ARCHITECTURE.md` §3 的过时 radio 接口名称。

### 1.2 硬性约束与性能红线

- **性能零退化（依据《Runtime 架构设计原理与开发规范》§5.4）**：
  - `Sc16WindowRingPool`（无锁 SPSC）、`BoundedSlotPool<PacketJob>`、`RxBurstProcessor`（`work_` 原地复用）、`sc16_to_cf32_avx2` 数学与内存布局保持 **0 改动、0 新增拷贝、0 新增虚调用**。
  - `ContinuousRxEngine` 与 `BistaticRadarEngine` 不再被迫 include `scheduled_rx_engine.h`（改为按需 include `replay_rx_stream_source.h` 等轻量头）。
- **Fail-Closed 契约**：`timed_mode == true` 无有效 Replay / 定时源仍须 fail-closed；`ScheduledRxLedger::verify_invariants()` 与 `worker_ready_info()` 语义保持一致。
- **编译与 ISA 约定**：禁止 `-march=native`；所有 `cmake` / `ctest` 命令统一使用 `env -u LD_LIBRARY_PATH`；`UWB_DEV_SCOPE=tx` 编译不受影响。

---

## 2. 目标分层与文件/符号映射

### 2.1 目标目录结构

```text
include/openuwb/runtime/
├── core/
│   ├── bounded_slot_pool.h            # 唯一通用有界槽位池
│   ├── resource_locator.h
│   ├── scheduled_dump_io.h
│   ├── timed_rx_plan.h                # 修正顶部注释路径 -> lib/runtime/core/timed_rx_plan.cc
│   └── worker_affinity.h              # 唯一 WorkerReadyState / WorkerReadyInfo（cpu_core）
└── rx/
    ├── [Sources]
    │   ├── replay_rx_stream_source.h  # 新增：从 scheduled_rx_engine.h 拆出 ReplayRxStreamSource
    │   ├── timed_replay_source.h      # TimedReplaySc16Source
    │   └── tone_cancel_source.h       # FixedToneCancelSc16Source
    ├── [Pools / Gate / Feedback]
    │   ├── window_ring_pool.h         # 新增：SlotState / Sc16WindowSlot / Sc16WindowRingPool + sc16_to_cf32 (UWB_SIMD_HAVE_AVX2)
    │   ├── scan_gate.h
    │   └── lock_feedback_queue.h
    ├── [Processor]
    │   └── rx_burst_processor.h       # 移除冗余 PacketSlotPool，修正顶部路径注释
    ├── [Sinks]
    │   └── cir_sink.h
    └── [Engines]
        ├── continuous_rx_engine.h
        └── scheduled_rx_engine.h      # 瘦身版：ScheduledRxConfig / ScheduledRxLedger / WindowResult / ScheduledRxEngine

lib/runtime/
├── core/
│   ├── resource_locator.cc
│   ├── timed_rx_plan.cc               # git mv 自 uwb_timed_rx_plan.cc
│   └── worker_affinity.cc
└── rx/
    ├── cir_sink.cc                    # git mv 自 uwb_cir_sink.cc
    ├── continuous_rx_engine.cc        # 改 include replay_rx_stream_source.h（不再 include scheduled_rx_engine.h）
    ├── replay_rx_stream_source.cc     # 新增：从 scheduled_rx_engine.cc 拆出
    ├── rx_burst_processor.cc          # 删除 PacketSlotPool::stop/submit
    ├── scheduled_rx_engine.cc         # 复用 core::WorkerReadyInfo::cpu_core
    ├── tone_cancel_source.cc
    └── window_ring_pool.cc            # 改 include window_ring_pool.h
```

### 2.2 新旧头文件 / 文件 / 符号映射表

| 旧头文件 / 文件 / 符号（删除或迁移） | 新头文件 / 文件 / 符号 | 备注 |
|---|---|---|
| `openuwb::runtime::rx::PipelineConfig` | `openuwb::runtime::rx::ScheduledRxConfig` | `scheduled_rx_engine.h`（内部成员名全部冻结） |
| `openuwb::runtime::rx::PipelineLedger` | `openuwb::runtime::rx::ScheduledRxLedger` | `scheduled_rx_engine.h`（内部成员名全部冻结） |
| `openuwb::runtime::rx::WorkerReadyState` / `WorkerReadyInfo`（`affinity_core`） | `openuwb::runtime::WorkerReadyState` / `WorkerReadyInfo`（`cpu_core`） | `<openuwb/runtime/core/worker_affinity.h>` 唯一定义 |
| `ReplayRxStreamSource`（原在 `scheduled_rx_engine.h/.cc`） | `include/openuwb/runtime/rx/replay_rx_stream_source.h` + `lib/runtime/rx/replay_rx_stream_source.cc` | `UWB_API` 导出，纳入 `install_consumer` |
| `SlotState` / `Sc16WindowSlot` / `Sc16WindowRingPool` / `sc16_to_cf32*`（原在 `scheduled_rx_engine.h`） | `include/openuwb/runtime/rx/window_ring_pool.h` | 统一使用 `UWB_SIMD_HAVE_AVX2`；纳入 `install_consumer` |
| `openuwb::runtime::rx::PacketSlotPool`（`rx_burst_processor.h/.cc`） | `openuwb::runtime::BoundedSlotPool<PacketJob>` | 生产 0 调用；`qa_uwb_refactor_contracts.cc` 迁移 |
| `lib/runtime/rx/uwb_cir_sink.cc` | `lib/runtime/rx/cir_sink.cc` | 消除 `uwb_` 前缀 |
| `lib/runtime/core/uwb_timed_rx_plan.cc` | `lib/runtime/core/timed_rx_plan.cc` | 消除 `uwb_` 前缀 |

---

## 3. 精确公共 API 契约与门禁规则

> [!IMPORTANT]
> **字段名冻结规则**：除 `WorkerReadyInfo::affinity_core -> cpu_core` 外，**禁止修改 `ScheduledRxConfig`、`ScheduledRxLedger`、`WindowResult`、`RxDiagnostics`、`CommitDiagnostics` 内部成员名**，确保既有 `pipeline_result_json.h`、`benchmark_sc16_pipeline_steady.cc` 及 Python 分析脚本零破坏。

### 3.1 `include/openuwb/runtime/rx/replay_rx_stream_source.h`

- 包含 `<openuwb/support/api.h>` 与 `<openuwb/radio/rx_stream_source.h>`。
- 声明 `class UWB_API ReplayRxStreamSource : public radio::IRxStreamSource`（保持现有构造、生命周期、paced replay 锚点语义与所有 `override` 签名不变）。

### 3.2 `include/openuwb/runtime/rx/window_ring_pool.h`

- 包含 `<openuwb/support/api.h>` 与 `<openuwb/support/simd_config.h>`。
- 声明 `SlotState`、`Sc16WindowSlot`、`sc16_to_cf32_scalar`、`sc16_to_cf32_avx2`、`sc16_to_cf32`（条件编译统一为 `#if UWB_SIMD_HAVE_AVX2`）与 `class UWB_API Sc16WindowRingPool`。

### 3.3 `include/openuwb/runtime/rx/scheduled_rx_engine.h`

- 包含 `<openuwb/runtime/core/worker_affinity.h>`、`<openuwb/runtime/rx/replay_rx_stream_source.h>`、`<openuwb/runtime/rx/window_ring_pool.h>`（保持对直接包含 `scheduled_rx_engine.h` 的下游兼容，但自身不再定义上述拆分类型）。
- 使用 `using openuwb::runtime::WorkerReadyInfo;` 与 `using openuwb::runtime::WorkerReadyState;`（或直接返回 `openuwb::runtime::WorkerReadyInfo`）。
- 仅保留 `StreamSourceType`、`ConsumerMode`、`WindowTerminalState`、`Sc16ScaleMode`、`RxDiagnostics`、`CommitDiagnostics`、`WindowTimingStats`、`WindowResult`、`ScheduledRxLedger`、`ScheduledRxConfig`、`ScheduledRxEngine`。

### 3.4 `include/openuwb/runtime/rx/rx_burst_processor.h`

- 移除 `PacketSlotPool` 类声明与 `lib/runtime/rx/rx_burst_processor.cc` 中的 `PacketSlotPool::stop()` / `PacketSlotPool::submit()`。
- 保留 `apply_realtime_sic_fast_defaults`、`PacketRequest`、`verify_packet_crc`、`should_retry_full_cir`、`PacketProcessingResult`、`PacketSicOptions`、`RxBurstProcessor`、`make_lock_observation`、`PacketJob`（`BoundedSlotPool<PacketJob>` 仍依赖 `PacketJob`）。
- 修正顶部过时注释路径：`lib/runtime/uwb_live_packet_processor.cc` -> `lib/runtime/rx/rx_burst_processor.cc`。

### 3.5 `tools/check_layer_boundaries.py` 与 `docs/ARCHITECTURE.md`

- 在 `tools/check_layer_boundaries.py` 中新增检查：扫描 `include/openuwb/runtime/` 与 `lib/runtime/` 的**字符串字面量**（跳过注释行），禁止出现 CLI 参数文本（如 `"--[a-z][a-z0-9-]*"`），防止 CLI 耦合回流到 Layer 2。
- 同步更新 `docs/ARCHITECTURE.md` 第 3 节表格中的 radio HAL 接口名与文件名：
  - `ISc16StreamSource` -> `openuwb::radio::IRxStreamSource`（`rx_stream_source.h`）
  - `ITxBurstBackend` -> `openuwb::radio::ITxBurstSink`（`tx_burst_sink.h`）
  - `IRadioBurstBackend` -> `openuwb::radio::ITrxEchoBackend`（`trx_echo_backend.h`）

---

## 4. 多 Subagent 编排方案（Wave 0 → Wave 3）

### 4.1 执行拓扑

```mermaid
flowchart TD
    W0["Wave 0: Coordinator 基线检查与分支隔离"] --> W1A["Wave 1A: rt-rx-split-scheduled"]
    W0 --> W1B["Wave 1B: rt-rx-processor-and-renames"]
    W1A --> W2A["Wave 2A: apps-and-sensing-migrate"]
    W1B --> W2A
    W1A --> W2B["Wave 2B: tests-bench-install-migrate"]
    W1B --> W2B
    W1A --> W2C["Wave 2C: gates-and-docs"]
    W2A --> W3["Wave 3: Coordinator 全仓集成、门禁与验收"]
    W2B --> W3
    W2C --> W3
```

### 4.2 严格文件所有权矩阵（同 Wave 零冲突）

| Wave / Subagent | 独占可写文件/目录 | 禁止触碰 |
|---|---|---|
| **Wave 0 (Coordinator)** | 无修改，仅只读检查基线并切分支 `refactor/runtime-rx` | — |
| **Wave 1A (`rt-rx-split-scheduled`)** | `include/openuwb/runtime/rx/{replay_rx_stream_source.h,window_ring_pool.h,scheduled_rx_engine.h}`、`lib/runtime/rx/{replay_rx_stream_source.cc,window_ring_pool.cc,scheduled_rx_engine.cc,continuous_rx_engine.cc}` | `lib/runtime/CMakeLists.txt`、`rx_burst_processor.*`、`apps/`、`tests/` |
| **Wave 1B (`rt-rx-processor-and-renames`)** | `include/openuwb/runtime/rx/rx_burst_processor.h`、`lib/runtime/rx/rx_burst_processor.cc`、`lib/runtime/rx/uwb_cir_sink.cc` -> `cir_sink.cc`、`lib/runtime/core/uwb_timed_rx_plan.cc` -> `timed_rx_plan.cc`、`include/openuwb/runtime/core/timed_rx_plan.h`（仅注释）、`lib/runtime/CMakeLists.txt`（Wave 1 唯一修改者） | `scheduled_rx_engine.*`、`window_ring_pool.*`、`apps/`、`tests/` |
| **Wave 2A (`apps-and-sensing-migrate`)** | `include/openuwb/runtime/sensing/bistatic_radar_engine.h`、`apps/{fixed_tone_cancel_replay.cc,pipeline_bench_setup.h,pipeline_result_json.h,uwb_uhd_sc16_capture.cc,uwb_uhd_sc16_pipeline_runner.cc}` | `tests/`、`tools/`、`docs/`、`lib/runtime/` |
| **Wave 2B (`tests-bench-install-migrate`)** | `tests/unit/phy/qa_uwb_refactor_contracts.cc`、`tests/unit/runtime/{qa_uwb_uhd_sc16_pipeline.cc,qa_uwb_monostatic_echo_pipeline.cc}`、`tests/unit/radio/qa_uwb_fixed_tone_cancel_source.cc`、`tests/benchmarks/benchmark_sc16_pipeline_steady.cc`、`tests/integration/install_consumer/{openuwb_package_consumer.cc,uwb_native_consumer.cc,run_native_install_consumer.sh}` | `apps/`、`tools/`、`docs/`、`include/` |
| **Wave 2C (`gates-and-docs`)** | `tools/check_layer_boundaries.py`、`docs/ARCHITECTURE.md` | `include/`、`lib/`、`apps/`、`tests/` |
| **Wave 3 (Coordinator)** | 全仓扫描、构建、测试、性能 sanity check 与跨预设门禁 | — |

---

### 4.3 各 Wave 具体 Task Brief

#### Wave 0：Coordinator 基线确认与分支隔离
```sh
git checkout -b refactor/runtime-rx
git status -sb
python3 tools/check_layer_boundaries.py
env -u LD_LIBRARY_PATH cmake --preset dev-avx2
env -u LD_LIBRARY_PATH cmake --build --preset dev-avx2 -j
```

#### Wave 1A：`rt-rx-split-scheduled`
- **任务**：
  1. 新建 `include/openuwb/runtime/rx/replay_rx_stream_source.h` 与 `lib/runtime/rx/replay_rx_stream_source.cc`，迁入 `ReplayRxStreamSource`。
  2. 新建 `include/openuwb/runtime/rx/window_ring_pool.h`，迁入 `SlotState`、`Sc16WindowSlot`、`Sc16WindowRingPool` 及 `sc16_to_cf32_{scalar,avx2}` / `sc16_to_cf32`（统一使用 `<openuwb/support/simd_config.h>` 的 `UWB_SIMD_HAVE_AVX2`）；更新 `lib/runtime/rx/window_ring_pool.cc` 改为 `#include <openuwb/runtime/rx/window_ring_pool.h>`。
  3. 瘦身 `include/openuwb/runtime/rx/scheduled_rx_engine.h`：
     - 删除重复的 `WorkerReadyState` / `WorkerReadyInfo`，改用 `<openuwb/runtime/core/worker_affinity.h>`；
     - `PipelineConfig` -> `ScheduledRxConfig`，`PipelineLedger` -> `ScheduledRxLedger`（成员名冻结）；
     - 修正顶部和内文过时注释（`uwb_fixed_tone_cancel_source.h` -> `tone_cancel_source.h`，`uwb_sc16_stream_source.h` -> `rx_stream_source.h`）。
  4. 更新 `lib/runtime/rx/scheduled_rx_engine.cc`：迁出 `ReplayRxStreamSource`，同步 `ScheduledRxConfig` / `ScheduledRxLedger`，并将 `info.affinity_core` 更新为 `info.cpu_core`。
  5. 更新 `lib/runtime/rx/continuous_rx_engine.cc`：将 `#include <openuwb/runtime/rx/scheduled_rx_engine.h>` 替换为 `#include <openuwb/runtime/rx/replay_rx_stream_source.h>`。

#### Wave 1B：`rt-rx-processor-and-renames`
- **任务**：
  1. 瘦身 `include/openuwb/runtime/rx/rx_burst_processor.h` 与 `lib/runtime/rx/rx_burst_processor.cc`：删除 `PacketSlotPool` 类及其 `stop()` / `submit()` 实现；修正顶部注释路径为 `lib/runtime/rx/rx_burst_processor.cc`。
  2. `git mv lib/runtime/rx/uwb_cir_sink.cc lib/runtime/rx/cir_sink.cc`；`git mv lib/runtime/core/uwb_timed_rx_plan.cc lib/runtime/core/timed_rx_plan.cc`；修正 `include/openuwb/runtime/core/timed_rx_plan.h` 注释中的路径。
  3. 更新 `lib/runtime/CMakeLists.txt`：将 `core/uwb_timed_rx_plan.cc` 改为 `core/timed_rx_plan.cc`，将 `rx/uwb_cir_sink.cc` 改为 `rx/cir_sink.cc`，并在 `openuwb_runtime_rx` 中加入 `rx/replay_rx_stream_source.cc`。

#### Wave 2A：`apps-and-sensing-migrate`
- **任务**：
  1. 更新 `include/openuwb/runtime/sensing/bistatic_radar_engine.h`：移除不再需要的 `#include <openuwb/runtime/rx/scheduled_rx_engine.h>`（或按需改为轻量头），修正顶部注释 `PacketSlotPool` -> `BoundedSlotPool`。
  2. 更新 `apps/fixed_tone_cancel_replay.cc`、`apps/pipeline_bench_setup.h`、`apps/pipeline_result_json.h`、`apps/uwb_uhd_sc16_capture.cc`、`apps/uwb_uhd_sc16_pipeline_runner.cc`：`PipelineConfig` -> `ScheduledRxConfig`、`PipelineLedger` -> `ScheduledRxLedger`，`fixed_tone_cancel_replay.cc` 改为 `#include <openuwb/runtime/rx/replay_rx_stream_source.h>`。

#### Wave 2B：`tests-bench-install-migrate`
- **任务**：
  1. 迁移 `tests/unit/phy/qa_uwb_refactor_contracts.cc`：将 `PacketSlotPool` 用例迁至 `openuwb::runtime::BoundedSlotPool<PacketJob>`（`<openuwb/runtime/core/bounded_slot_pool.h>`），保持完全相同的 ring 拷贝、非阻塞满池背压（返回 `false`）与 `stop()` 排空语义。
  2. 迁移 `tests/unit/runtime/qa_uwb_uhd_sc16_pipeline.cc`、`tests/unit/runtime/qa_uwb_monostatic_echo_pipeline.cc`、`tests/unit/radio/qa_uwb_fixed_tone_cancel_source.cc`、`tests/benchmarks/benchmark_sc16_pipeline_steady.cc`：`PipelineConfig` -> `ScheduledRxConfig`、`PipelineLedger` -> `ScheduledRxLedger`、`info.affinity_core` -> `info.cpu_core`（以及按需直接包含 `window_ring_pool.h` / `replay_rx_stream_source.h`）。
  3. 迁移 `tests/integration/install_consumer/openuwb_package_consumer.cc`、`uwb_native_consumer.cc`、`run_native_install_consumer.sh`：同步 `ScheduledRxConfig`、`ReplayRxStreamSource` 头文件（`<openuwb/runtime/rx/replay_rx_stream_source.h>`），并在 `run_native_install_consumer.sh` 的头文件检查列表中添加 `openuwb/runtime/rx/replay_rx_stream_source.h` 与 `openuwb/runtime/rx/window_ring_pool.h`。

#### Wave 2C：`gates-and-docs`
- **任务**：
  1. 更新 `tools/check_layer_boundaries.py`：增加对 `include/openuwb/runtime/` 和 `lib/runtime/` 中**字符串字面量**包含 CLI 参数文本（`--[a-z][a-z0-9-]*`）的检查（确保忽略 `//` 与 `/* */` 注释，避免注释里引用 `--tone-when-locked` 等误报）。
  2. 更新 `docs/ARCHITECTURE.md` 第 3 节表格中的 radio HAL 接口名与文件名。

---

### 4.4 Wave 3：Coordinator 集成、静态门禁与跨预设验收

1. **旧符号与旧文件名零残留扫描**：
   ```sh
   git grep -nE "\b(PipelineConfig|PipelineLedger|PacketSlotPool|affinity_core)\b|uwb_cir_sink\.cc|uwb_timed_rx_plan\.cc" include/ lib/ apps/ tests/ tools/ CMakeLists.txt
   ```
   （期望：0 命中。）
2. **静态架构门禁**：
   ```sh
   python3 tools/check_layer_boundaries.py
   ```
3. **局部作用域隔离验证（`dev-tx` + `dev-rx`）**：
   ```sh
   env -u LD_LIBRARY_PATH cmake --preset dev-tx
   env -u LD_LIBRARY_PATH cmake --build --preset dev-tx -j
   env -u LD_LIBRARY_PATH cmake --preset dev-rx
   env -u LD_LIBRARY_PATH cmake --build --preset dev-rx -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/dev-rx -L rx_sic --output-on-failure -j
   ```
4. **快闭环验证（`dev-avx2`）**：
   ```sh
   env -u LD_LIBRARY_PATH cmake --preset dev-avx2
   env -u LD_LIBRARY_PATH cmake --build --preset dev-avx2 -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/dev-avx2 -L "rx_sic|sensing|dsp_extra" --output-on-failure -j
   ```
5. **性能 Sanity Check**：
   - 串行运行 `benchmark_sc16_pipeline_steady` / `benchmark_fullpacket_compare`，确认吞吐与窗口耗时与重构前同量级无退化。
6. **交付级跨预设门禁（涉及公共头与安装导出，合入前必跑）**：
   - `native-avx2` 全量编译与 `ctest`（无硬件/沙箱可排除 `uwb_qa_uwb_uhd_backend_device.cc`）；
   - `no-uhd` 全量编译与 `ctest`；
   - `native-avx512` 全量编译并核验强符号；
   - `scalar-debug` 全量编译与 `ctest`；
   - 临时前缀运行 `tests/integration/install_consumer/run_native_install_consumer.sh`。

---

## 5. 关键避坑清单（Pitfalls & Invariants）

1. **`UWB_SIMD_HAVE_AVX2` 一致性**：`window_ring_pool.h` 与 `window_ring_pool.cc` 必须同时依赖 `<openuwb/support/simd_config.h>` 的 `UWB_SIMD_HAVE_AVX2`（不可混用 `__AVX2__ && __FMA__`），保证 `scalar-debug`、`native-avx2`、`native-avx512` 强符号与调用一致。
2. **`WorkerReadyInfo` 字段对齐**：`runtime::WorkerReadyInfo` 的核心字段是 `cpu_core`（而非原 `scheduled_rx_engine.h` 的 `affinity_core`）；修改 `scheduled_rx_engine.cc` 与单测时注意不要漏改。
3. **`check_layer_boundaries.py` 误报防护**：检查 `runtime/` 的 CLI `--xxx` 文案时必须只匹配字符串字面量（排除 `//` / `*` 注释行），以免 `continuous_rx_engine.h` 中注释 `--tone-when-locked window` 或 `rx_burst_processor.h` 注释 `--sic off` 触发误报。
4. **`UWB_DEV_SHARED_LIBS=ON` 符号导出**：`ReplayRxStreamSource` 与 `Sc16WindowRingPool`、`sc16_to_cf32_scalar`/`avx2`、`ScheduledRxLedger`、`ScheduledRxEngine` 必须保持 `UWB_API` 标注，且在 `lib/runtime/CMakeLists.txt` 注册新 `.cc`。
5. **`qa_uwb_refactor_contracts.cc` 迁移契约**：迁移 `PacketSlotPool` 用例到 `BoundedSlotPool<PacketJob>` 时，须保持“预分配槽位 + 锁外拷贝环形窗口 + 满池立即返回 `false` + `stop()` 排空”的原测试意图。
