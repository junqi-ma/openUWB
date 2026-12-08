# OpenCode 多 Subagent 执行方案：Runtime Sensing 与 TX 重构（2026-12-07）

## 1. 文档信息与重构目标

- **目标域**：Layer 2 `openuwb::runtime::sensing`（`include/openuwb/runtime/sensing/`、`lib/runtime/sensing/`）与 `openuwb::runtime::tx`（`include/openuwb/runtime/tx/`、`lib/runtime/tx/`），同步迁移 `apps/openuwb_radar/`、`tests/`、`tests/integration/install_consumer/` 与 [Runtime架构设计原理与开发规范.md](docs/Runtime架构设计原理与开发规范.md) §8 差距清单。
- **前置基线**：`main`（`9cc7abe`，已合入 `refactor/phy-hrp-tx`、`refactor/phy-hrp-rx` 与 `refactor/runtime-rx`），独立分支 `refactor/runtime-sensing-tx`。
- **依据规范**：[Runtime架构设计原理与开发规范.md](docs/Runtime架构设计原理与开发规范.md)。

### 1.1 已拍板的三项核心决策（`A / A / A`）

1. **Sensing 命名统一与核心原语复用**
   - `MonostaticEchoConfig` / `MonostaticEchoStats` 重命名为 `MonostaticRadarConfig` / `MonostaticRadarStats`（`include/openuwb/runtime/sensing/monostatic_radar_engine.h`，内部成员名全部冻结）。
   - `BistaticRxConfig` / `BistaticRxStats` 重命名为 `BistaticRadarConfig` / `BistaticRadarStats`（`include/openuwb/runtime/sensing/bistatic_radar_engine.h`，内部成员名全部冻结）。
   - `lib/runtime/sensing/uwb_radar_control.cc` 重命名为 `lib/runtime/sensing/radar_control.cc`，同步更新 `lib/runtime/CMakeLists.txt`（消除 `lib/runtime/` 下最后一个 `uwb_` 文件前缀）。
   - `lib/runtime/sensing/monostatic_radar_engine.cc` 删除重复手写的 `file_exists()`、`load_txt_taps()` 与 8 级路径扫描（~75 行），改为复用 `<openuwb/runtime/core/resource_locator.h>` 的 `runtime::resolve_resource_file()` 与 `runtime::load_binary_vector<float>()`（与 `bistatic_radar_engine.cc` 保持一致）。
   - `MonostaticRadarEngine` 补齐 `bool stop_requested() const noexcept`。
2. **`RadarBurstProcessor` 与 `RadarBurstPool` 下沉至 `.cc`，瘦身公共头文件**
   - 全仓核查确认 `RadarBurstProcessor` 与 `RadarBurstPool` 仅在 `monostatic_radar_engine.cc` 内部使用（0 外部消费者）。
   - 将二者从 `include/openuwb/runtime/sensing/monostatic_radar_engine.h` 下沉至 `lib/runtime/sensing/monostatic_radar_engine.cc` 的匿名命名空间；公共头从 276 行瘦身至 ~155 行，并移除传递泄露的重型包含：`rational_resampler.h`、`demod_config.h`、`demod_scratch.h`、`sync_cir_core.h`、`frame_params.h`、`<mutex>`、`<condition_variable>`、`<deque>`。
3. **TX 轻量收口**
   - `PushQueueTxSource` 重命名为 `PushQueueFrameSource`（与同头文件中 `StaticFrameSource`、`DynamicSeqFrameSource`、`StreamDataFrameSource`、`ScheduleFrameSource`、`CompositeFrameSource` 命名统一）。
   - `TxEngine` 补齐 `bool stop_requested() const noexcept`。
   - 清理 `include/openuwb/runtime/tx/tx_frame_source.h` 与 `tests/unit/tx/qa_uwb_tx_frame_source.cc` 顶部过时注释 `openuwb_tx_runtime` -> `openuwb_runtime_tx`；合并 `lib/runtime/tx/tx_engine.cc` 第 28–118 行相邻的两个匿名 `namespace {}` 块。

### 1.2 硬性约束与性能红线（依据规范 §5.4）

- **性能零退化**：
  - `RadarBurstPool`（预分配槽位）、`RadarBurstProcessor`（`process()` 零分配热路径）保持算法与内存布局 **0 改动、0 新增拷贝、0 新增虚调用**。
  - `TxEngine` 的 `static` 单缓冲零拷贝路径与定制有序 `TxSlotPool` 保持 **0 改动**，仅补 `stop_requested()` 与合并相邻匿名 `namespace`。
- **Fail-Closed 契约**：`MonostaticRadarEngine` 与 `BistaticRadarEngine` 对采样率、扩频码、同步重复次数、taps 文件与 `no-uhd` 无 replay 源的 fail-closed 校验保持不变。
- **编译与边界约定**：禁止 `-march=native`；所有 `cmake` / `ctest` 命令统一使用 `env -u LD_LIBRARY_PATH`；`runtime/` 严禁出现 CLI `--xxx` 字符串字面量（受 `tools/check_layer_boundaries.py` `[RTCLI]` 门禁约束）。

---

## 2. 目标分层与文件/符号映射

### 2.1 目标目录结构

```text
include/openuwb/runtime/
├── sensing/
│   ├── bistatic_radar_engine.h    # BistaticRadarConfig / BistaticRadarStats / BistaticRadarEngine
│   ├── monostatic_radar_engine.h  # 瘦身至 ~155 行：MonostaticRadarConfig / MonostaticRadarStats / MonostaticRadarEngine (含 stop_requested())
│   └── radar_control.h            # FreqPlanController / JamPlanController / PeakAlignController
└── tx/
    ├── tx_engine.h                # TxEngineConfig / TxEngineStats / TxEngine (含 stop_requested())
    └── tx_frame_source.h          # ITxFrameSource / *FrameSource (含 PushQueueFrameSource)，修正注释 openuwb_runtime_tx

lib/runtime/
├── sensing/
│   ├── bistatic_radar_engine.cc   # 同步 BistaticRadarConfig / BistaticRadarStats
│   ├── monostatic_radar_engine.cc # 匿名命名空间收容 RadarBurstProcessor/RadarBurstPool；复用 resource_locator.h
│   └── radar_control.cc           # git mv 自 uwb_radar_control.cc
└── tx/
    ├── frame_source_factory.cc
    ├── frame_source_internal.h
    ├── frame_source_static.cc     # 同步注释 PushQueueFrameSource
    ├── frame_source_stream.cc     # PushQueueTxSource -> PushQueueFrameSource
    └── tx_engine.cc               # 合并相邻匿名 namespace，补 stop_requested()
```

### 2.2 新旧文件 / 符号映射表

| 旧文件 / 符号 | 新文件 / 符号 | 备注 |
|---|---|---|
| `openuwb::runtime::sensing::MonostaticEchoConfig` | `openuwb::runtime::sensing::MonostaticRadarConfig` | `monostatic_radar_engine.h`（内部成员名全部冻结） |
| `openuwb::runtime::sensing::MonostaticEchoStats` | `openuwb::runtime::sensing::MonostaticRadarStats` | `monostatic_radar_engine.h`（内部成员名全部冻结） |
| `openuwb::runtime::sensing::BistaticRxConfig` | `openuwb::runtime::sensing::BistaticRadarConfig` | `bistatic_radar_engine.h`（内部成员名全部冻结） |
| `openuwb::runtime::sensing::BistaticRxStats` | `openuwb::runtime::sensing::BistaticRadarStats` | `bistatic_radar_engine.h`（内部成员名全部冻结） |
| `RadarBurstProcessor` / `RadarBurstPool`（原公开于 `monostatic_radar_engine.h`） | `lib/runtime/sensing/monostatic_radar_engine.cc` 匿名命名空间内部类型 | 0 外部调用；去掉公共头 `UWB_API` 导出 |
| `lib/runtime/sensing/uwb_radar_control.cc` | `lib/runtime/sensing/radar_control.cc` | 消除 `lib/runtime/` 下最后 1 处 `uwb_` 前缀 |
| `openuwb::runtime::tx::PushQueueTxSource` | `openuwb::runtime::tx::PushQueueFrameSource` | `tx_frame_source.h` / `frame_source_stream.cc` / QA |
| `MonostaticRadarEngine::stop_requested()` / `TxEngine::stop_requested()` | 新增 `bool stop_requested() const noexcept` | 对齐 `BistaticRadarEngine` / `ScheduledRxEngine` |

---

## 3. 精确公共 API 契约

> [!IMPORTANT]
> **字段名冻结规则**：禁止修改 `MonostaticRadarConfig`、`MonostaticRadarStats`、`BistaticRadarConfig`、`BistaticRadarStats`、`TxEngineConfig`、`TxEngineStats` 的任何内部成员变量名，确保 `apps/openuwb_radar/`、`apps/openuwb_tx/` 与所有 QA 测试零破坏。

### 3.1 `include/openuwb/runtime/sensing/monostatic_radar_engine.h`

- **保留公开符号**：
  - `kUhdRxSamplesPerCycle`、`align_rx_window_samples`
  - `RadarBurstMeta`、`MonostaticCirOrigin`
  - `MonostaticRadarConfig`、`MonostaticRadarStats`
  - `RadarBurstOutput`、`BurstOutputCallback`、`BurstBoundaryHook`
  - `class UWB_API MonostaticRadarEngine`（新增 `bool stop_requested() const noexcept { return stop_requested_.load(std::memory_order_acquire); }`）
  - `UWB_API std::string resolve_rx_taps_path(double native_rate_hz, const std::string& explicit_res_dir = {});`
- **移除重型包含**：`dsp/rational_resampler.h`、`phy/hrp/common/frame_params.h`、`phy/hrp/rx/demod_config.h`、`phy/hrp/common/sync_cir_core.h`、`phy/hrp/rx/demod_scratch.h`、`<condition_variable>`、`<deque>`、`<mutex>`。
- **保留必要包含**：`support/api.h`、`phy/hrp/common/cir_record.h`、`phy/hrp/rx/demod_result.h`（`RadarBurstOutput::demod_status` 需要）、`radio/trx_echo_backend.h`、`radio/uhd_config.h`、`runtime/rx/cir_sink.h`、`support/burst_schedule_grid.h`、`sensing/radar_cir_core.h`、`sic/sic_unified.h`。

### 3.2 `lib/runtime/sensing/monostatic_radar_engine.cc`

- 在匿名命名空间内定义 `RadarBurstProcessor` 与 `RadarBurstPool`（原有热路径实现、异常消息与无分配行为不变），并补齐从公共头移除的直接 `#include`（包括 `<openuwb/runtime/core/resource_locator.h>`、`<openuwb/dsp/rational_resampler.h>`、`<openuwb/phy/hrp/rx/demod_config.h>`、`<openuwb/phy/hrp/rx/demod_scratch.h>`、`<openuwb/phy/hrp/common/sync_cir_core.h>`、`<mutex>`、`<condition_variable>` 等）。
- `resolve_rx_taps_path()` 委托给 `runtime::resolve_resource_file({dir_name + "/taps_realtime_minorder.txt"}, explicit_res_dir)`；taps 加载改用 `runtime::load_binary_vector<float>(taps_path, rx_taps, error)`。

### 3.3 `include/openuwb/runtime/sensing/bistatic_radar_engine.h`

- `BistaticRxConfig` -> `BistaticRadarConfig`，`BistaticRxStats` -> `BistaticRadarStats`；更新 `BistaticRadarEngine` 构造函数与 `run()` 签名。

### 3.4 `include/openuwb/runtime/tx/tx_engine.h` 与 `tx_frame_source.h`

- `TxEngine` 新增内联方法：`bool stop_requested() const noexcept { return stop_requested_.load(std::memory_order_acquire); }`。
- `tx_frame_source.h`：第 7 行注释 `openuwb_tx_runtime` -> `openuwb_runtime_tx`；`PushQueueTxSource` -> `PushQueueFrameSource`（保留 `UWB_API` 与全部方法签名不变）。

---

## 4. 多 Subagent 编排方案（Wave 0 → Wave 3）

### 4.1 执行拓扑

```mermaid
flowchart TD
    W0["Wave 0: Coordinator 基线检查与分支隔离"] --> W1A["Wave 1A: rt-sensing-refactor"]
    W0 --> W1B["Wave 1B: rt-tx-polish"]
    W1A --> W2A["Wave 2A: radar-apps-tests-install"]
    W1B --> W2B["Wave 2B: tx-tests-and-docs"]
    W2A --> W3["Wave 3: Coordinator 全仓扫描、门禁与验收"]
    W2B --> W3
```

### 4.2 严格文件所有权矩阵（同 Wave 零冲突）

| Wave / Subagent | 独占可写文件 / 目录 | 禁止触碰 |
|---|---|---|
| **Wave 0 (Coordinator)** | 无修改，切分支 `refactor/runtime-sensing-tx` 并验证基线 | — |
| **Wave 1A (`rt-sensing-refactor`)** | `include/openuwb/runtime/sensing/{monostatic_radar_engine.h,bistatic_radar_engine.h}`、`lib/runtime/sensing/{monostatic_radar_engine.cc,bistatic_radar_engine.cc,uwb_radar_control.cc -> radar_control.cc}`、`lib/runtime/CMakeLists.txt` | `tx/`、`apps/`、`tests/`、`docs/` |
| **Wave 1B (`rt-tx-polish`)** | `include/openuwb/runtime/tx/{tx_engine.h,tx_frame_source.h}`、`lib/runtime/tx/{tx_engine.cc,frame_source_static.cc,frame_source_stream.cc}` | `sensing/`、`lib/runtime/CMakeLists.txt`、`apps/`、`tests/`、`docs/` |
| **Wave 2A (`radar-apps-tests-install`)** | `apps/openuwb_radar/{radar_cli.h,radar_session.cc}`、`tests/unit/runtime/qa_uwb_monostatic_echo_pipeline.cc`、`tests/integration/install_consumer/run_native_install_consumer.sh`（若需补充头文件检查） | `include/`、`lib/`、`tests/unit/tx/`、`docs/` |
| **Wave 2B (`tx-tests-and-docs`)** | `tests/unit/tx/qa_uwb_tx_frame_source.cc`、`docs/Runtime架构设计原理与开发规范.md`（仅更新 §8 差距清单） | `include/`、`lib/`、`apps/`、`tests/unit/runtime/` |
| **Wave 3 (Coordinator)** | 全仓零残留扫描、静态门禁、快闭环与跨预设门禁 | — |

---

### 4.3 各 Wave 具体 Task Brief

#### Wave 0：Coordinator 基线确认与分支隔离
```sh
git checkout -b refactor/runtime-sensing-tx
git status -sb
python3 tools/check_layer_boundaries.py
```

#### Wave 1A：`rt-sensing-refactor`
- **任务**：
  1. 修改 `include/openuwb/runtime/sensing/monostatic_radar_engine.h`：重命名 `MonostaticEchoConfig`/`MonostaticEchoStats` -> `MonostaticRadarConfig`/`MonostaticRadarStats`；删除 `RadarBurstProcessor` 与 `RadarBurstPool` 类声明并清理冗余 `#include`；为 `MonostaticRadarEngine` 补齐 `stop_requested() const noexcept`。
  2. 修改 `lib/runtime/sensing/monostatic_radar_engine.cc`：补齐直接 `#include` 与 `<openuwb/runtime/core/resource_locator.h>`；将 `RadarBurstProcessor` 与 `RadarBurstPool` 移入匿名命名空间；删除手写 `file_exists()`/`load_txt_taps()`，将 `resolve_rx_taps_path()` 委托给 `runtime::resolve_resource_file()`、将 taps 加载改用 `runtime::load_binary_vector<float>()`；同步 `MonostaticRadarConfig` / `MonostaticRadarStats`。
  3. 修改 `include/openuwb/runtime/sensing/bistatic_radar_engine.h` 与 `lib/runtime/sensing/bistatic_radar_engine.cc`：`BistaticRxConfig`/`BistaticRxStats` -> `BistaticRadarConfig`/`BistaticRadarStats`。
  4. `git mv lib/runtime/sensing/uwb_radar_control.cc lib/runtime/sensing/radar_control.cc`，并更新 `lib/runtime/CMakeLists.txt` 第 56 行为 `sensing/radar_control.cc`。

#### Wave 1B：`rt-tx-polish`
- **任务**：
  1. 修改 `include/openuwb/runtime/tx/tx_engine.h`：为 `TxEngine` 补齐 `bool stop_requested() const noexcept`。
  2. 修改 `lib/runtime/tx/tx_engine.cc`：合并第 28–118 行相邻的两个匿名 `namespace {}` 块（不修改 `static` 路径或 `TxSlotPool` 逻辑）。
  3. 修改 `include/openuwb/runtime/tx/tx_frame_source.h`、`lib/runtime/tx/frame_source_static.cc`、`lib/runtime/tx/frame_source_stream.cc`：`PushQueueTxSource` -> `PushQueueFrameSource`，修正注释 `openuwb_tx_runtime` -> `openuwb_runtime_tx`。

#### Wave 2A：`radar-apps-tests-install`
- **任务**：
  1. 修改 `apps/openuwb_radar/radar_cli.h` 与 `apps/openuwb_radar/radar_session.cc`：`MonostaticEchoConfig`/`Stats` -> `MonostaticRadarConfig`/`Stats`，`BistaticRxConfig`/`Stats` -> `BistaticRadarConfig`/`Stats`。
  2. 修改 `tests/unit/runtime/qa_uwb_monostatic_echo_pipeline.cc`：同步 `MonostaticRadarConfig`/`Stats`、`BistaticRadarConfig`/`Stats`（如因头文件瘦身导致缺隐式标准库或 PHY 头，按需补齐直接 `#include`）。
  3. 检查并按需更新 `tests/integration/install_consumer/run_native_install_consumer.sh`（确认 `bistatic_radar_engine.h`、`radar_control.h`、`tx_frame_source.h` 覆盖情况）。

#### Wave 2B：`tx-tests-and-docs`
- **任务**：
  1. 修改 `tests/unit/tx/qa_uwb_tx_frame_source.cc`：将 `PushQueueTxSource` 迁移为 `PushQueueFrameSource`，同步顶部注释 `openuwb_tx_runtime` -> `openuwb_runtime_tx`。
  2. 更新 `docs/Runtime架构设计原理与开发规范.md` §8 差距清单：将已完成项标注同步至当前基线（`runtime/rx`、`runtime/sensing`、`runtime/tx` 已收口）。

---

### 4.4 Wave 3：Coordinator 集成、静态门禁与跨预设验收

1. **旧符号与旧文件名零残留扫描**：
   ```sh
   git grep -nE "\b(MonostaticEchoConfig|MonostaticEchoStats|BistaticRxConfig|BistaticRxStats|PushQueueTxSource)\b|uwb_radar_control\.cc|openuwb_tx_runtime" include/ lib/ apps/ tests/ tools/ CMakeLists.txt
   git grep -nE "\b(RadarBurstProcessor|RadarBurstPool)\b" include/ apps/ tests/
   ```
   （期望：两条命令均为 0 命中。）
2. **静态架构门禁**：
   ```sh
   python3 tools/check_layer_boundaries.py
   ```
3. **局部作用域快闭环**：
   ```sh
   env -u LD_LIBRARY_PATH cmake --preset dev-radar
   env -u LD_LIBRARY_PATH cmake --build --preset dev-radar -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/dev-radar -L sensing --output-on-failure -j

   env -u LD_LIBRARY_PATH cmake --preset dev-tx
   env -u LD_LIBRARY_PATH cmake --build --preset dev-tx -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/dev-tx --output-on-failure -j

   env -u LD_LIBRARY_PATH cmake --preset dev-avx2
   env -u LD_LIBRARY_PATH cmake --build --preset dev-avx2 -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/dev-avx2 -L "rx_sic|sensing|dsp_extra" --output-on-failure -j
   ```
4. **交付级跨预设门禁（涉及公共头修改，合入前必跑）**：
   - `native-avx2` 全量编译与 `ctest`（无硬件/沙箱可排除 `uwb_qa_uwb_uhd_backend_device.cc`）；
   - `no-uhd` 全量编译与 `ctest`；
   - `native-avx512` 全量编译并核验强符号；
   - `scalar-debug` 全量编译与 `ctest`；
   - 临时前缀运行 `tests/integration/install_consumer/run_native_install_consumer.sh`。

---

## 5. 关键避坑清单（Pitfalls & Invariants）

1. **`resolve_rx_taps_path()` 行为一致性**：雷达默认定位 `taps_realtime_minorder.txt`（而非 `resolve_rx_resampler_taps()` 默认的 `eq16`），委托 `runtime::resolve_resource_file` 时须保持精确文件名 `{dir_name + "/taps_realtime_minorder.txt"}` 不变，否则会导致系数偏移或 CIR 群时延漂移。
2. **传递 `#include` 断链检查**：`monostatic_radar_engine.h` 移除 `rational_resampler.h`、`demod_config.h`、`demod_scratch.h`、`sync_cir_core.h`、`frame_params.h` 与 `<mutex>`/`<condition_variable>`/`<deque>` 后，`monostatic_radar_engine.cc` 必须补齐直接包含；同时需验证 `apps/openuwb_radar/` 与 `qa_uwb_monostatic_echo_pipeline.cc` 在剥离后可独立编译通过。
3. **`demod_result.h` 不可从 `monostatic_radar_engine.h` 删除**：`RadarBurstOutput` 成员 `demod_status` 直接使用 `openuwb::hrp::rx::DemodStatus`，必须保留 `<openuwb/phy/hrp/rx/demod_result.h>`。
4. **`UWB_DEV_SHARED_LIBS=ON` 符号导出**：`MonostaticRadarEngine`、`BistaticRadarEngine`、`resolve_rx_taps_path`、`TxEngine`、`PushQueueFrameSource` 须保持 `UWB_API`；`RadarBurstProcessor` 与 `RadarBurstPool` 下沉至匿名命名空间后应去掉 `UWB_API`。
5. **`TxEngine` 性能红线**：不修改 `static` 单缓冲零拷贝路径与定制有序 `TxSlotPool` 实现；`stop_requested()` 仅用于外部查询原子状态，不影响热路径执行。
