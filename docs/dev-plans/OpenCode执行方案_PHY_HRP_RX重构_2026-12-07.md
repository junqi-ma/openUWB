# OpenCode 多 Subagent 执行方案：PHY HRP RX 层重构与全仓同步迁移（Phase R1，2026-12-07）

## 1. 文档信息与重构目标

- **目标域**：Layer 1A `phy/hrp/rx`（`include/openuwb/phy/hrp/rx/`、`include/openuwb/phy/hrp/rx/acq/`、`include/openuwb/phy/hrp/rx/detail/`、`lib/phy/hrp/rx/`）及全仓直接消费者同步迁移；同时将带调度/CLI 语义的 `ScanGate` 迁至 Layer 2 `runtime/rx`。
- **前置基线**：建议在 `refactor/phy-hrp-tx` 合入 `main` 后（或从最新 `main`）拉出独立分支 `refactor/phy-hrp-rx`，确保 `tools/check_layer_boundaries.py` 静态门禁全绿。
- **执行定位（Phase R1）**：纯结构、命名、分层、头文件瘦身与 I/O 契约重构；**所有底层 DSP / Timing / CFO / SFD / CIR / Fused CMF / Viterbi / RS / CRC 数学核保持 100% bit-exact**。

### 1.1 已拍板的三项核心架构决策

1. **主入口与配置命名统一（对称 `phy/hrp/tx`）**
   - 将 `HrpDemodConfig` 统一重命名为 `DemodConfig`（与 TX `ModConfig` 对称）；删除历史芯片档案 `Dw1000Profile` 及其 `as_qm35825()`。
   - 单包解调主入口统一保留 `demodulate_burst(...)`（自由函数 + 外部 `DemodScratch`），删除重复入口 `demodulate_one(...)`。
   - 精简 `BurstDemodulator`：直接以 `DemodConfig` 构造，删除过时的 `BurstDemodulator::Options` 及 `"mature_rx_*"` 命名。
2. **Phase R1 稳妥拆解（不打断既有诊断脚本）**
   - `demod_scratch.h` 瘦身：移除 `<cstdio>`、`<chrono>` 等多余头文件；将 `DemodScratch::reserve()` 实现体下沉至 `lib/phy/hrp/rx/demodulator.cc`；严禁在公共头中引入任何 `detail/` 头文件依赖，确保 `install_consumer` 与私有头门禁通过。
   - 清理 `DemodResult` 中 3 个已退役零字段（`stage_tail_retrack_fallbacks`、`stage_sfd_tail_retrack_fallback_us`、`stage_sfd_tail_retrack_us`），冻结其余 `DemodResult` 诊断与计时字段名以保持既有 Python 分析脚本兼容（将计时/诊断字段整体拆入 `DemodDiagnostics` 留待 Phase R2）。
   - 清理 `lib/phy/hrp/rx/*.cc` 与 `detail/*.h` 的重复 `#include`，并将 `detail/stage_*.h` 中重型非模板函数体下沉至对应 `.cc` 实现文件。
3. **归属与 `acq/` 前端规范化**
   - `PeriodicLockTracker` 作为纯无 I/O 算法状态机保留在 `phy/hrp/rx/periodic_lock_tracker.h`，修正过时注释路径（`lib/runtime/uwb_target_lock_core.cc` → `lib/phy/hrp/rx/periodic_lock_tracker.cc`）。
   - `ScanGate` / `ScanWhenLockedMode` / `resolve_scan_suspend` 从 `phy/hrp/rx/acq/scan_gate.h` 迁出至 `include/openuwb/runtime/rx/scan_gate.h`（命名空间 `openuwb::runtime::rx`），并剥离 Layer-1A 中的 CLI 参数文案（`--autocorr-when-locked` / `--interference off`），CLI 层友好报错留在 `apps/openuwb_rx/`。
   - `delay_autocorr_acquirer.h` 与 `folded_preamble_acquirer.h` 统一使用 `<openuwb/support/simd_config.h>` 的 `UWB_SIMD_HAVE_AVX2`，移除各自手写的 `UWB_LIVE_ACQ_HAVE_AVX2` / `UWB_PREAMBLE_XCORR_HAVE_AVX2` 宏。
   - 将 `energy_preamble_detector.h` 中 `UwbPreambleVerifierSc16` 的非模板重型实现体下沉至 `lib/phy/hrp/rx/energy_preamble_detector.cc`。

### 1.2 硬性约束与门禁

- **Bit-exact 约束**：不放宽任何既有 QA 容差，不改变 Timing / CFO / SFD / CIR / Fused CMF / Viterbi / RS / CRC 数值结果与回退行为。
- **Layer-1A 纯净性**：`phy/hrp/rx`（含 `acq/` 与 `detail/`）下严禁引入 `<fstream>` / `<thread>` / `<mutex>` / `<condition_variable>`、`std::getenv`、`std::filesystem`、`fopen` 或 CLI 参数字符串耦合。
- **单向 DAG**：`support → dsp → phy/hrp/common → phy/hrp/rx`；`phy/hrp/rx` 不得反向依赖 `sic`、`sensing`、`twr`、`radio`、`runtime`。
- **编译与 ISA 约定**：禁止 `-march=native`；保持 `UwbSimd.cmake` 编译期 ISA 一致性；所有 `cmake` / `ctest` 命令统一使用 `env -u LD_LIBRARY_PATH`；`UWB_DEV_SCOPE=tx`（`UWB_ENABLE_RX=OFF`）局部编译不受 RX 改动影响。

---

## 2. 目标分层与文件/符号映射

### 2.1 三个正交子层

```text
Sub-layer 1: Front-End Acquisition (Native Rate 737.28 MS/s, phy/hrp/rx/acq/)
  流式 SC16 / FC32 输入
    ──> DelayAutocorrAcquirer / FoldedPreambleAcquirer / UwbPreambleVerifierSc16
    ──> 候选包起始位置 (native sample index)
  * 统一走 <openuwb/support/simd_config.h> (UWB_SIMD_HAVE_AVX2)
  * ScanGate 迁至 Layer 2 runtime/rx/scan_gate.h

Sub-layer 2: Single-Burst Demodulator (Work Grid 998.4 MS/s, phy/hrp/rx/)
  单包 CF32 窗口 + SyncTemplate + DemodConfig + DemodScratch
    ──> Stage 1: Timing (Acquire / Locked)
    ──> Stage 2: Initial CFO + Bootstrap SFD
    ──> Stage 3: ExecutionPlan (Integer Grid Admission) + SFD Anchor & CFO Refit
    ──> Stage 4: Standalone CIR Estimation
    ──> Stage 5: Soft-Chip CMF (Legacy / OnDemand / Fused) + PHR + Payload FEC/FCS
    ──> DemodResult (仅在出口 finalize_demod_result() 统一 rebase 一次绝对坐标)

Sub-layer 3: Multi-Packet Periodic Lock Tracker (Native Rate 737.28 MS/s)
  ACQUIRE -> VERIFY -> LOCKED -> HOLDOVER -> REACQUIRE 周期预测与窗口几何
  * 保留在 phy/hrp/rx/periodic_lock_tracker.h + lib/phy/hrp/rx/periodic_lock_tracker.cc
```

### 2.2 目标目录结构

```text
include/openuwb/phy/hrp/rx/
├── demod_config.h           # DemodConfig (原 HrpDemodConfig) + Timing/Cfo/Cir/DecodeConfig (移除 Dw1000Profile)
├── demod_result.h           # DemodStatus + 各阶段 Result + DemodResult (移除 3 个 retired 字段) + make_rx_cir_record
├── demod_scratch.h          # 瘦身后的 DemodScratch（无 <cstdio>/<chrono>，reserve() 移至 .cc，不 include detail/）
├── demodulator.h            # 统一入口 demodulate_burst() + 精简版 BurstDemodulator(DemodConfig)
├── periodic_lock_tracker.h  # 纯算法多包锁相器（修正过时注释路径）
├── acq/
│   ├── delay_autocorr_acquirer.h   # 统一 UWB_SIMD_HAVE_AVX2
│   ├── energy_preamble_detector.h  # UwbPreambleVerifierSc16 非模板重型实现体下沉 .cc
│   └── folded_preamble_acquirer.h  # 统一 UWB_SIMD_HAVE_AVX2
└── detail/                  # 严格内部实现头（禁止被外部生产代码与 install_consumer 包含）
    ├── execution_plan.h
    ├── stage_aggregate.h
    ├── stage_cfo.h
    ├── stage_cir_cmf.h
    ├── stage_decode.h
    ├── stage_sfd.h
    └── stage_timing.h

include/openuwb/runtime/rx/
└── scan_gate.h              # 从 phy/hrp/rx/acq/scan_gate.h 迁入（openuwb::runtime::rx，无 CLI 文案）

lib/phy/hrp/rx/
├── demodulator.cc           # DemodScratch::reserve() + demodulate_burst() + 清理重复 include
├── energy_preamble_detector.cc  # 承载 UwbPreambleVerifierSc16 非模板重型实现体
├── folded_preamble_acquirer.cc
├── periodic_lock_tracker.cc
└── stage_*.cc               # 清理重复 include，承接 detail/stage_*.h 下沉的非模板重型函数体
```

### 2.3 新旧头文件 / 符号映射表

| 旧头文件 / 旧符号（删除或迁移） | 新头文件 / 新符号 | 所属层次 / 备注 |
|---|---|---|
| `openuwb::hrp::rx::HrpDemodConfig` | `openuwb::hrp::rx::DemodConfig` | `phy/hrp/rx/demod_config.h` |
| `openuwb::hrp::rx::Dw1000Profile` / `as_qm35825()` | *（删除）* | `qa_uwb_demod_core_kernel_grid.cc` 改用 `DemodConfig` |
| `openuwb::hrp::rx::demodulate_one(...)` | `openuwb::hrp::rx::demodulate_burst(...)` | `phy/hrp/rx/demodulator.h`（统一唯一自由函数主入口） |
| `BurstDemodulator::Options` / 旧 2-arg 构造 / `pipeline_name()` `"mature_rx_*"` | `BurstDemodulator(DemodConfig cfg, size_t max_samples)`（或轻量辅助工厂） | `phy/hrp/rx/demodulator.h` |
| `DemodResult::stage_tail_retrack_fallbacks` / `stage_sfd_tail_retrack_fallback_us` / `stage_sfd_tail_retrack_us` | *（删除已退役零字段）* | `phy/hrp/rx/demod_result.h` 与相关统计输出同步移除 |
| `include/openuwb/phy/hrp/rx/acq/scan_gate.h` (`hrp::rx::{ScanGate, ScanWhenLockedMode, resolve_scan_suspend}`) | `include/openuwb/runtime/rx/scan_gate.h` (`runtime::rx::{ScanGate, ScanWhenLockedMode, resolve_scan_suspend}`) | 迁入 Layer 2 `runtime/rx`；移除 CLI 参数名报错文本 |
| `UWB_LIVE_ACQ_HAVE_AVX2` / `UWB_PREAMBLE_XCORR_HAVE_AVX2` | `UWB_SIMD_HAVE_AVX2`（来自 `<openuwb/support/simd_config.h>`） | `phy/hrp/rx/acq/{delay_autocorr_acquirer.h, folded_preamble_acquirer.h}` |

---

## 3. 精确公共 API 契约与 SDR 约束

> [!IMPORTANT]
> **字段名冻结规则**：除第 2.3 节显式列出的类型/函数重命名与 3 个 retired 零字段删除外，**禁止任何 Subagent 顺手重命名结构体内部成员**（如 `DemodConfig`、`TimingConfig`、`CfoConfig`、`CirConfig`、`DecodeConfig`、`DemodResult` 其余字段、`DemodScratch` 包括 `fused_phr` / `fused` / `phr_refine` 等成员名必须保持 100% 一致），否则会破坏并行 Wave 编译与既有诊断脚本契约。

### 3.1 `include/openuwb/phy/hrp/rx/demod_config.h`

- `HrpDemodConfig` → `DemodConfig`，内部成员（`sample_rate`, `mean_prf_mhz`, `frame`, `timing`, `cfo`, `cir`, `decode`）与工厂方法（`Default()`, `ReferenceMatlabDefault()`, `RealtimeFastDefault()`）保持不变。
- 移除 `Dw1000Profile` 及其 `as_qm35825()`。

### 3.2 `include/openuwb/phy/hrp/rx/demod_result.h`

- 移除 3 个已退役零字段：`stage_tail_retrack_fallbacks`、`stage_sfd_tail_retrack_fallback_us`、`stage_sfd_tail_retrack_us`。
- 其余 `DemodStatus`、`TimingResult`、`CfoResult`、`SfdResult`、`CirResult`、`PhrResult`、`PayloadResult`、`DemodResult` 字段名与 `make_rx_cir_record(...)` 签名保持不变（为 Phase R2 保留兼容边界）。

### 3.3 `include/openuwb/phy/hrp/rx/demod_scratch.h`

- 仅包含必要标准库与公共域头文件（移除 `<cstdio>`、`<chrono>` 等无关头）；**严禁 `#include <openuwb/phy/hrp/rx/detail/...>`**。
- `DemodScratch::reserve(size_t n)` 仅保留声明，实现体移至 `lib/phy/hrp/rx/demodulator.cc`。
- 保留现有公开成员字段名（含 `fused_phr`、`fused`、`phr_refine`、`begin_packet()` 等），确保 `qa_uwb_refactor_contracts.cc`、`qa_uwb_rx_fused_cmf.cc`、`qa_uwb_rx_fused_phr.cc`、`tools/rx/bpm_gate0_check.cc` 无缝迁移。

### 3.4 `include/openuwb/phy/hrp/rx/demodulator.h`

```cpp
namespace openuwb::hrp::rx {

DemodResult demodulate_burst(const std::complex<float>* rx,
                             size_t n,
                             const DemodConfig& cfg,
                             uint64_t packet_id,
                             int64_t predicted_start,
                             int64_t window_start,
                             const std::vector<std::complex<float>>& sync_template,
                             DemodScratch& scratch);

class BurstDemodulator {
public:
    explicit BurstDemodulator(DemodConfig cfg, size_t max_samples);

    const DemodConfig& config() const { return config_; }
    DemodConfig& config() { return config_; }
    DemodScratch& scratch() { return scratch_; }

    DemodResult run(const std::complex<float>* iq,
                    size_t n,
                    uint64_t packet_id,
                    int64_t seed,
                    const std::vector<std::complex<float>>& sync_template);

    static constexpr bool avx2_enabled() { return UWB_SIMD_HAVE_AVX2 != 0; }
    static constexpr const char* pipeline_name()
    {
        return avx2_enabled() ? "hrp_rx_avx2_fma" : "hrp_rx_portable";
    }
private:
    size_t capacity_;
    DemodConfig config_;
    DemodScratch scratch_;
};

} // namespace openuwb::hrp::rx
```

### 3.5 `include/openuwb/runtime/rx/scan_gate.h`

- 命名空间：`openuwb::runtime::rx`。
- 保留 `ScanWhenLockedMode`、`resolve_scan_suspend(ScanWhenLockedMode mode, bool interference)`、`ScanGate`。
- `resolve_scan_suspend(ScanWhenLockedMode::SuspendWhenTracked, true)` 保持 fail-closed 抛出 `std::invalid_argument`，错误消息改为纯域语义（如 `"SuspendWhenTracked cannot be enabled while interference monitoring is active"`），不含 `--autocorr-when-locked` / `--interference` 等 CLI 参数文本；CLI 参数提示由 `apps/openuwb_rx/rx_cli.cc` 负责捕获并附加上下文。

### 3.6 SDR 采样率域、坐标与 Fail-Closed 契约

- **采样率域严格区分**：
  - `phy/hrp/rx/acq/` 与 `PeriodicLockTracker` 运行在 **native-rate（737.28 MS/s）** 样点域。
  - `demodulate_burst()` 及 Stage 1–5 运行在 **work-grid（998.4 MS/s）** 样点域。
- **坐标 rebase 唯一性契约**：
  - `demodulate_burst()` 内部各阶段统一使用 **0-based window-relative** 坐标；仅在函数出口处通过 `finalize_demod_result(res, payload_sub, window_start)` 统一 rebase 一次为绝对坐标，严禁在中间阶段重复加减 `window_start`。
- **Fail-Closed 契约**：
  - `SyncStrategy::Locked` 下 `TimingResult::bounded_legacy_scans` 必须恒为 `0`，ROI 未命中视为 tracking failure，严禁回退宽窗扫描。
  - `demodulate_burst()` 与 `BurstDemodulator::run()` 对非法输入（空指针、长度为 0、越界 `seed`、非 1016 样点模板等）必须返回 `DemodStatus::InvalidInput`。
  - `resolve_scan_suspend(SuspendWhenTracked, true)` 必须 fail-closed 抛出 `std::invalid_argument`。
- **热路径零分配**：
  - `DemodScratch::reserve()` 之后，单包解调热路径（Timing → CFO → SFD → CIR → CMF/Decode）不得触发额外堆扩容。

---

## 4. 多 Subagent 编排方案（Wave 0 → Wave 3）

### 4.1 执行拓扑

```mermaid
flowchart TD
    W0["Wave 0: Coordinator 基线检查与分支隔离"] --> W1A["Wave 1A: rx-core-api-detail<br/>(rx 核心头 + detail 下沉 + .cc 清理)"]
    W0 --> W1B["Wave 1B: rx-acq-and-scangate<br/>(acq 规范化 + ScanGate 迁入 runtime/rx)"]
    W1A --> W2A["Wave 2A: runtime-and-apps-migrate<br/>(runtime + apps 迁移)"]
    W1B --> W2A
    W1A --> W2B["Wave 2B: sic-twr-sensing-migrate<br/>(SIC + TWR + Sensing 迁移)"]
    W1A --> W2C["Wave 2C: qa-bench-tools-migrate<br/>(tests + tools 迁移)"]
    W1B --> W2C
    W2A --> W3["Wave 3: Coordinator 全仓集成、门禁与验收"]
    W2B --> W3
    W2C --> W3
```

### 4.2 严格文件所有权矩阵（同 Wave 零冲突）

| Wave / Subagent | 独占可写文件/目录 | 禁止触碰 |
|---|---|---|
| **Wave 0 (Coordinator)** | 无修改，仅只读检查基线并切分支 | — |
| **Wave 1A (`rx-core-api-detail`)** | `include/openuwb/phy/hrp/rx/{demod_config.h,demod_result.h,demod_scratch.h,demodulator.h,periodic_lock_tracker.h,detail/**}`、`lib/phy/hrp/rx/{demodulator.cc,periodic_lock_tracker.cc,stage_*.cc}`、`include/openuwb/phy/hrp/common/sync_kernels.h`（仅注释） | `acq/`、`runtime/`、`sic/`、`tests/` |
| **Wave 1B (`rx-acq-and-scangate`)** | `include/openuwb/phy/hrp/rx/acq/**`（删除旧 `scan_gate.h`）、`lib/phy/hrp/rx/{energy_preamble_detector.cc,folded_preamble_acquirer.cc}`、`include/openuwb/runtime/rx/scan_gate.h` | `demod_*.h`、`detail/`、`tests/` |
| **Wave 2A (`runtime-and-apps-migrate`)** | `include/openuwb/runtime/**`（不含 `scan_gate.h`）、`lib/runtime/**`、`apps/**` | `phy/hrp/rx/`、`sic/`、`twr/`、`tests/` |
| **Wave 2B (`sic-twr-sensing-migrate`)** | `include/openuwb/sic/**`、`lib/sic/**`、`include/openuwb/twr/**`、`lib/twr/**`、`include/openuwb/sensing/**`、`lib/sensing/**` | `runtime/`、`apps/`、`tests/` |
| **Wave 2C (`qa-bench-tools-migrate`)** | `tests/**`、`tools/**` | `include/`、`lib/`、`apps/` |
| **Wave 3 (Coordinator)** | 构建、运行 `ctest` 与门禁，必要时做小修集成 | — |

---

### 4.3 各 Wave 具体 Task Brief

#### Wave 0：Coordinator 基线确认与分支隔离
- **原子集成约束**：删除 `demodulate_one` / `HrpDemodConfig` / `acq/scan_gate.h` 后，从 Wave 1 完成到 Wave 2 全部完成之间存在正常的**全仓不可编译窗口**。必须在独立分支 `refactor/phy-hrp-rx` 上执行全部 Wave，**严禁将 Wave 1 单独提交或合入 `main`**；仅当 Wave 1 + Wave 2 全部合并且 Wave 3 验证通过后才允许提交。
```sh
git checkout -b refactor/phy-hrp-rx
git status -sb
python3 tools/check_layer_boundaries.py
env -u LD_LIBRARY_PATH cmake --preset dev-avx2
env -u LD_LIBRARY_PATH cmake --build --preset dev-avx2 -j
```

#### Wave 1A：`rx-core-api-detail`
- **任务**：
  1. `demod_config.h`：`HrpDemodConfig` → `DemodConfig`，删除 `Dw1000Profile` 与 `as_qm35825()`；同步更新 `include/openuwb/phy/hrp/common/sync_kernels.h` 中注释的 `HrpDemodConfig` 引用。
  2. `demod_result.h`：移除 `stage_tail_retrack_fallbacks`、`stage_sfd_tail_retrack_fallback_us`、`stage_sfd_tail_retrack_us`（含同步更新 `demodulator.cc` 第 694 行附近累加逻辑）。
  3. `demod_scratch.h`：清理 `<cstdio>`/`<chrono>` 等无关头，将 `DemodScratch::reserve()` 实现体下沉至 `lib/phy/hrp/rx/demodulator.cc`；确保不 include 任何 `detail/` 头。
  4. `demodulator.h` & `demodulator.cc`：主入口统一为 `demodulate_burst(...)`（移除 `demodulate_one(...)`）；精简 `BurstDemodulator` 直接接收 `(DemodConfig cfg, size_t max_samples)`，移除 `BurstDemodulator::Options` 并更新 `pipeline_name()`。
  5. `periodic_lock_tracker.h`：修正顶部过时路径注释 `lib/runtime/uwb_target_lock_core.cc` → `lib/phy/hrp/rx/periodic_lock_tracker.cc`。
  6. `detail/stage_*.h` 与 `lib/phy/hrp/rx/*.cc`：清理所有重复 `#include`（如 `demodulator.cc` 连续两次 include `execution_plan.h`、`stage_cmf_softchips.cc` 连续四次 include `stage_cir_cmf.h` 等）；将 `detail/stage_*.h` 中重型非模板函数体下沉到对应 `lib/phy/hrp/rx/stage_*.cc`，并在 `detail/` 保留声明以供单元测试链接。

#### Wave 1B：`rx-acq-and-scangate`
- **任务**：
  1. 创建 `include/openuwb/runtime/rx/scan_gate.h`（`openuwb::runtime::rx`），迁入 `ScanWhenLockedMode`、`resolve_scan_suspend`、`ScanGate`，移除 Layer-1A 中的 CLI 参数字符串报错，删除旧 `include/openuwb/phy/hrp/rx/acq/scan_gate.h`。
  2. 更新 `include/openuwb/phy/hrp/rx/acq/delay_autocorr_acquirer.h` 与 `folded_preamble_acquirer.h`：改为包含 `<openuwb/support/simd_config.h>` 并统一使用 `UWB_SIMD_HAVE_AVX2`，删除 `UWB_LIVE_ACQ_HAVE_AVX2` 与 `UWB_PREAMBLE_XCORR_HAVE_AVX2`。
  3. 将 `include/openuwb/phy/hrp/rx/acq/energy_preamble_detector.h` 中 `UwbPreambleVerifierSc16` 的非模板重型实现体下沉至 `lib/phy/hrp/rx/energy_preamble_detector.cc`。

#### Wave 2A：`runtime-and-apps-migrate`
- **任务**：
  1. 更新 `include/openuwb/runtime/rx/{continuous_rx_engine.h,lock_feedback_queue.h,rx_burst_processor.h,scheduled_rx_engine.h}`、`include/openuwb/runtime/sensing/monostatic_radar_engine.h` 及 `lib/runtime/{rx,sensing}/*.cc`：`HrpDemodConfig` → `DemodConfig`、`demodulate_one` → `demodulate_burst`、`hrp::rx::ScanGate` → `runtime::rx::ScanGate`（包含 `<openuwb/runtime/rx/scan_gate.h>`）。
  2. 更新 `apps/bpm_ablation_env.h`、`apps/openuwb_radar/radar_cli.cc`、`apps/uwb_uhd_sc16_capture.cc`、`apps/openuwb_rx/{rx_cli.h,rx_cli.cc,live_rx_session.cc,console_reporter.h}`：同步 `DemodConfig`、`runtime::rx::ScanGate`/`ScanWhenLockedMode`/`resolve_scan_suspend`（在 `rx_cli.cc` 中捕获异常并附上 `--autocorr-when-locked suspend requires --interference off` 友好提示）、并从 `console_reporter.h` 移除已删除的 `stage_sfd_tail_retrack_us` / `stage_tail_retrack_fallbacks` 打印项。

#### Wave 2B：`sic-twr-sensing-migrate`
- **任务**：
  1. 更新 `include/openuwb/sic/sic_unified.h`、`lib/sic/uwb_sic_unified.cc`、`lib/sic/uwb_fullpacket_sic_core.cc`：`HrpDemodConfig` → `DemodConfig`、`demodulate_one` → `demodulate_burst`。
  2. 更新 `include/openuwb/twr/twr_phy.h`、`lib/twr/uwb_twr_phy.cc`、`include/openuwb/sensing/{radar_cir_core.h,radar_cir_estimator.h}`：`HrpDemodConfig` → `DemodConfig`、`demodulate_one` → `demodulate_burst`。

#### Wave 2C：`qa-bench-tools-migrate`
- **任务**：
  1. 迁移 `tests/unit/dsp/qa_uwb_autocorr_gate.cc`：改用 `<openuwb/runtime/rx/scan_gate.h>` 与 `openuwb::runtime::rx::{ScanGate, ScanWhenLockedMode, resolve_scan_suspend}`，同步更新异常文本断言（不再断言 CLI flag 字符串，或按 `rx_cli` 与 `ScanGate` 分层）。
  2. 迁移 `tests/unit/phy/`、`tests/unit/runtime/`、`tests/unit/sensing/`、`tests/unit/tx/`、`tests/integration/install_consumer/uwb_native_consumer.cc`、`tests/benchmarks/`：
     - 所有 `HrpDemodConfig` → `DemodConfig`，`demodulate_one` → `demodulate_burst`。
     - `qa_uwb_demod_core_kernel_grid.cc` 移除 `Dw1000Profile::Default().as_qm35825()`，改用 `DemodConfig` 直接配置等价参数。
     - `qa_uwb_rx_fused_cmf.cc`、`qa_uwb_rx_fused_phr.cc`、`qa_uwb_fullpacket_fast_rx.cc`、`benchmark_fullpacket_compare.cc` 将 `BurstDemodulator(n, code, Options(...))` 迁移为显式构造 `DemodConfig` 后调用 `BurstDemodulator(cfg, n)`。
     - `qa_uwb_demod_core_timing_cfo_sfd.cc`、`benchmark_fullpacket_compare.cc`、`tools/sic/benchmark_chain_workers.cc` 移除对 `stage_sfd_tail_retrack_*` / `stage_tail_retrack_fallbacks` 的引用。
  3. 迁移 `tools/rx/`、`tools/sic/`（含 `tools/sic/run_*.py` 中的硬编码依赖列表，如 `run_fused_phr_compare.py` 中旧残留 `uwb_rx_fused_phr.h` 等按需核对）。

---

### 4.4 Wave 3：Coordinator 集成、静态门禁与跨预设验收

1. **旧头与旧符号零残留扫描**：
   ```sh
   git grep -nE "phy/hrp/rx/acq/scan_gate\.h|\b(HrpDemodConfig|Dw1000Profile|as_qm35825|demodulate_one|UWB_LIVE_ACQ_HAVE_AVX2|UWB_PREAMBLE_XCORR_HAVE_AVX2|stage_tail_retrack_fallbacks|stage_sfd_tail_retrack_fallback_us|stage_sfd_tail_retrack_us)\b" include/ lib/ apps/ tests/ tools/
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
4. **日常全量快闭环验证（`dev-avx2`）**：
   ```sh
   env -u LD_LIBRARY_PATH cmake --preset dev-avx2
   env -u LD_LIBRARY_PATH cmake --build --preset dev-avx2 -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/dev-avx2 -L "rx_sic|twr|sensing|dsp_extra" --output-on-failure -j
   ```
5. **热路径性能 Sanity Check**：
   - 运行 `bench_demod_sic_kernels` / `benchmark_fullpacket_compare` 确认重构前后吞吐与耗时同量级、无额外堆分配或回退；如与上轮有明显差异，按串行 ABBA 复核。
6. **交付级跨预设门禁（涉及公共头与导出目标，合并前必跑）**：
   - `native-avx2` 全量编译与 `ctest`（无硬件/沙箱可排除 `uwb_qa_uwb_uhd_backend_device.cc`）；
   - `no-uhd` 全量编译与 `ctest`；
   - `native-avx512` 全量编译并核验强符号；
   - `scalar-debug` 全量编译与 `ctest`；
   - 临时前缀运行 `tests/integration/install_consumer/run_native_install_consumer.sh`，确认 `demod_scratch.h` 未泄露 `detail/` 头且全部安装消费者用例通过。

> [!NOTE]
> **验证边界声明**：本方案验收覆盖纯软件逐位一致性、跨 ISA 编译/强符号检查、静态架构门禁、安装消费者检查与热路径基准 sanity check；**不包含**实机 USRP 实时接收灵敏度、包错误率或 MATLAB 逐样点重新采集比对，如需硬件或 MATLAB 口径更新须单独安排验证。

---

## 5. 关键避坑清单（Pitfalls & Invariants）

1. **`demod_scratch.h` 的 `detail/` 隔离与成员可见性**
   - `demod_scratch.h` 是公开安装头，**严禁 `#include <openuwb/phy/hrp/rx/detail/...>`**；同时需保留 `scratch.fused_phr.{decisions_valid,g0,g1,llr0,llr1,metrics2}` 等成员名，确保 `qa_uwb_refactor_contracts.cc`、`qa_uwb_rx_fused_cmf.cc`、`qa_uwb_rx_fused_phr.cc` 与 `bpm_gate0_check.cc` 不被破坏。
2. **`detail/stage_*.h` 下沉 `.cc` 时的共享库链接可见性**
   - `tests/unit/phy/qa_uwb_*`（如 `qa_uwb_cfo_ml.cc`、`qa_uwb_rx_fused_cmf.cc`、`qa_uwb_rx_fused_phr.cc`、`qa_uwb_rx_phase_sfo.cc`、`qa_uwb_sfd_refactor.cc`、`qa_uwb_timing_refactor.cc`）与 `qa_uwb_demod_sic_avx512.cc` 直接调用 `detail/` 声明的内部函数；将函数体从头文件移至 `lib/phy/hrp/rx/stage_*.cc` 后，必须在 `detail/*.h` 保留对应函数声明（非 `static`、在 `openuwb::hrp::rx` 命名空间内且从 `openuwb_phy_hrp` 编译导出），防止 `UWB_DEV_SHARED_LIBS=ON` 时链接失败。
3. **`ScanGate` 迁移后的异常与测试契约**
   - `ScanGate` 从 Layer 1A 迁入 Layer 2 `openuwb::runtime::rx` 后，`qa_uwb_autocorr_gate.cc` 的 include 路径与命名空间必须同步更新；同时 `apps/openuwb_rx/rx_cli.cc` 需捕获/包装 CLI 报错，保证面向终端用户的 `--autocorr-when-locked` 错误提示清晰。
4. **`UWB_DEV_SCOPE=tx` 编译隔离**
   - 当 `UWB_ENABLE_RX=OFF` 时，`lib/phy/hrp/CMakeLists.txt` 跳过 `rx/*.cc`，因此任何 `tx/` 或 `common/` 头文件（例如 `common/sync_kernels.h`）不得新增对 `phy/hrp/rx/` 的反向编译依赖。
5. **热路径零分配与 `begin_packet()` 契约**
   - `DemodScratch::reserve()` 下沉到 `demodulator.cc` 后，原有预分配容量必须 100% 保留；`demodulate_burst()` 入口仍须第一时间为 `scratch.begin_packet()` 清空包级决策缓存。
