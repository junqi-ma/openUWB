# OpenCode 多 Subagent 执行方案：Runtime 调用契约统一与 APP 层重构（2026-12-08）

## 1. 文档信息与重构目标

- **目标域**：`runtime` 调用契约层（`include/openuwb/runtime/core/`、`runtime/tx`、`runtime/rx`、`runtime/sensing`）、三大主力应用外壳（`apps/common/`、`apps/openuwb_rx/`、`apps/openuwb_tx/`、`apps/openuwb_radar/`、`apps/CMakeLists.txt`）及根目录诊断工具卫生清理（`apps/uwb_uhd_sc16_capture.cc`）；同步更新 `tests/unit/dsp/qa_uwb_autocorr_gate.cc`、新增 `tests/unit/runtime/qa_uwb_runtime_contract.cc`、更新 `tests/CMakeLists.txt`、`tests/integration/install_consumer/run_native_install_consumer.sh` 与 `tools/check_layer_boundaries.py`。
- **前置基线**：`main`（`db1c5f0`），建议独立分支 `refactor/app-runtime-contract`。
- **核心设计原则**：`openuwb_rx`、`openuwb_tx`、`openuwb_radar` 的业务形态各不相同（连续流接收、周期定时发射、单/双基地雷达），**不强行抽象大而全的多态 `IEngine` 抹平业务差异，也不额外引入多余的 `*Spec` 包装层**，而是**统一 App 调用 Runtime 的契约与层间边界**，将后端选择平铺进各自 `EngineConfig`（与 `ContinuousRxConfig` 对齐），让所有 App 退化为极薄的声明式外壳：

```
CLI / Config  ──▶  validate()  ──▶  runtime::Engine (StopToken + 平铺后端配置)  ──▶  Reporter / ExitCode
   (apps/)          (apps/)              (runtime/ 内部持有 radio/)                  (apps/)
```

### 1.1 已拍板核心约束（不可突破）

1. **外部可见契约与测试兼容性**：
   - 保持 `openuwb_rx` 的 `stdout` 控制台协议（`START ...` / `PACKET ...` / `SUMMARY ...` / `FINAL ...`）与顶层 `ERROR ` 前缀 / 退出码 `2`（`tools/rx/qa_live_dw3000_console.py` 契约）。
   - 保持 `openuwb_tx --dry-run` 输出的 JSON 字段与 `openuwb_tx` 不链接 `openuwb_sic` / `openuwb_runtime_rx`（`tests/integration/tx_rx_loopback/qa_tx_rx_loopback.py`）。
   - 保持 `openuwb_radar` 不链接 `openuwb_runtime_tx`（`tools/check_layer_boundaries.py` `[CMAKE]` 门禁）。
   - 保留现有全部单测构造函数重载兼容（`TxEngine(const TxEngineConfig&, ITxBurstSink&)`、`MonostaticRadarEngine(const MonostaticRadarConfig&, ITrxEchoBackend&, ICirSink*)`、`ContinuousRxEngine::run(sink, custom_source)`、`BistaticRadarEngine::run(stats, err, custom_source)`），内部通过可空指针成员保存后端引用，新增的无后端构造重载仅作为并行能力接入，不破坏既有 QA。
2. **依赖与层间边界红线**：
   - **目标状态**：三大主力应用（`apps/openuwb_rx/`、`apps/openuwb_tx/`、`apps/openuwb_radar/`）**零 `#include <openuwb/radio/*>`、零 `#ifdef UWB_HAVE_UHD`、零裸 `std::signal(...)`**。所有 `radio::*` 后端实例化与 `no-uhd` fail-closed 逻辑全部收归 `runtime` 内部。
   - 不移动根目录 TWR Demo（`apps/twr_fake_demo.cc`、`apps/twr_native_phy_demo.cc`）及外部 Python 脚本直接引用的二进制名称（`openuwb_rx`、`openuwb_tx`、`openuwb_radar`、`uwb_dw3000_decode`、`openuwb_pipeline_runner`、`openuwb_capture`）。
   - `openuwb_support` 与 Layer 1A 纯净性保持不变；`StopToken` / `SignalStopGuard` 归入 `runtime/core/`（涉及 `std::atomic` 与 POSIX `std::signal`）。
3. **数值、性能与构建红线**：
   - 不修改任何信号处理数学核、重采样/解调/SIC 热路径与逐位一致性逻辑；不放宽 QA 容差。
   - 禁止 `-march=native`；所有 `cmake` / `ctest` 命令统一使用 `env -u LD_LIBRARY_PATH`。

---

## 2. 目标目录结构与新旧文件映射

| 类别 | 原文件 / 现状 | 目标文件 / 改动要点 |
|---|---|---|
| **统一停止契约** | `live_rx_session.cc` 传 `sig_atomic_t*`；`tx_session.cc` 自建 20ms 轮询线程；`radar_session.cc` 在 signal handler 里解引用 `std::atomic<Engine*>`（非 async-signal-safe） | 新增 `include/openuwb/runtime/core/stop_token.h` + `lib/runtime/core/stop_token.cc`（`StopToken` + RAII `SignalStopGuard`，async-signal-safe）；各 Engine 统一支持 `StopToken` |
| **修复并统一资源定位** | `lib/runtime/core/resource_locator.cc` 的 `resolve_rx_resampler_taps()` 拼 `"taps_" + prof + ".txt"` 导致 `"eq16"` 漏命中 `"taps_realtime_eq16.txt"` 并静默回退到 `quality_minorder`；`rx_cli.cc` 另起炉灶写 `resolve_res_dir()` | 修复 `resource_locator.{h,cc}` 的 `resolve_rx_resampler_taps()` 完整映射表并增加 `bool allow_fallback = true`（`openuwb_rx` 传 `false` fail-closed）；删去 `rx_cli.cc` 私有 `resolve_res_dir()` 及 `apps/CMakeLists.txt` 中 `openuwb_{rx,tx,radar}` 冗余的资源目录编译宏 |
| **后端选择平铺进 Config** | `tx_session.cc` 与 `radar_session.cc` 各自 `#include <openuwb/radio/*>` 并手写 `#ifdef UWB_HAVE_UHD`；`radar_cli.h` 包含 `uhd_config.h` | 不新建 `backend_spec.h`：将后端选择平铺进 `TxEngineConfig`（`backend_kind` / `sink_file` / `fake_auto_advance_ticks`）与 `MonostaticRadarConfig`（`backend_kind` / `uhd_cfg` / `fake_auto_advance_ticks`）；由 `TxEngine` / `MonostaticRadarEngine` 内部按配置构造后端并执行 fail-closed |
| **RX 几何校验下沉** | `live_rx_session.cc` 硬编码计算 `48.0 / 65.0` 窗口几何与 group delay | 直接在 `include/openuwb/runtime/rx/continuous_rx_engine.h` + `lib/runtime/rx/continuous_rx_engine.cc` 增加 `validate_live_rx_geometry(...)`（不单建 `live_rx_helpers.{h,cc}`） |
| **Radar 装配逻辑下沉** | `radar_session.cc` 自写 ~130 行 TX/Jammer 波形合成、`min_rx_window` 推导、`FreqPlan/JamPlan/PeakAlign` 联合边界 hook | 新增 `include/openuwb/runtime/sensing/monostatic_radar_session.h` + `lib/runtime/sensing/monostatic_radar_session.cc`，收编上述装配与控制逻辑 |
| **App 公共外壳层** | `openuwb::app` 与 `openuwb::apps` 分裂；退出码与 `std::cerr` 各自为政；CLI 各自重复写 `parse_double`/`parse_u64`/list 解析；`--dry-run` 手拼 JSON 未转义 | 新增 `apps/common/app_exit.h`（统一退出码枚举与 `run_app_main` 异常/日志兜底）与 `apps/common/cli_parse.h`（基于 `support/parse.h` 的严格 CLI 解析器）；统一使用 `"../common/*.h"` 相对包含与 `openuwb::apps` 命名空间 |
| **三大主力 App 瘦身** | `apps/openuwb_rx/`（含 `GR_UWB_LIVE_RX_CONFIG_H` 残留）、`apps/openuwb_tx/`、`apps/openuwb_radar/`（`radar_cli.h` 含 `uhd_config.h`） | 全部迁移至 `openuwb::apps` + `"../common/*.h"` + `SignalStopGuard` + 平铺后端配置 + `support::json_escape`；删除 `radio/` 头文件依赖、`UWB_HAVE_UHD` 宏与不安全信号处理；同步更新 `tests/unit/dsp/qa_uwb_autocorr_gate.cc` |
| **根目录工具清理** | `apps/uwb_uhd_sc16_capture.cc` 重复 `#include`、为开 `UhdRxStreamSource` 强引 632 行 `scheduled_rx_engine.h`、硬编码 `"testdata/..."` | 清理重复 `#include`，直接构造 `UhdDeviceSourceConfig`（若只调 `UhdRxStreamSource`），并用 `runtime::resolve_resource_file` 替代硬编码 `"testdata/..."` |
| **门禁与单测** | 缺少针对 `StopToken`、后端工厂与 `resolve_rx_resampler_taps("eq16")` 的专门单测；`check_layer_boundaries.py` 未检查 `apps/` 对 `radio/` 和 `std::signal` 的边界 | 新增 `tests/unit/runtime/qa_uwb_runtime_contract.cc`；更新 `tests/CMakeLists.txt`、`run_native_install_consumer.sh`、`tools/check_layer_boundaries.py` |

---

## 3. 精确 API 契约与实现要点

### 3.1 `include/openuwb/runtime/core/stop_token.h` + `lib/runtime/core/stop_token.cc`

```cpp
#pragma once

#include <openuwb/support/api.h>

#include <atomic>
#include <csignal>

namespace openuwb {
namespace runtime {

/// 轻量级、线程安全的停止观察令牌（支持外部 async-signal-safe 标志 + 内部原子标志）。
class UWB_API StopToken {
public:
    StopToken() noexcept = default;
    explicit StopToken(const volatile std::sig_atomic_t* sig_flag) noexcept
        : sig_flag_(sig_flag) {}
    explicit StopToken(const std::atomic<bool>* atomic_flag) noexcept
        : atomic_flag_(atomic_flag) {}
    StopToken(const volatile std::sig_atomic_t* sig_flag,
              const std::atomic<bool>* atomic_flag) noexcept
        : sig_flag_(sig_flag), atomic_flag_(atomic_flag) {}

    bool stop_requested() const noexcept
    {
        if (sig_flag_ != nullptr && *sig_flag_ != 0)
            return true;
        if (atomic_flag_ != nullptr &&
            atomic_flag_->load(std::memory_order_acquire))
            return true;
        return false;
    }

private:
    const volatile std::sig_atomic_t* sig_flag_ = nullptr;
    const std::atomic<bool>* atomic_flag_ = nullptr;
};

/// 进程级 SIGINT/SIGTERM RAII 守卫：handler 内仅写单个 volatile std::sig_atomic_t，
/// 严格满足 async-signal-safe，析构时恢复原信号处理器。
class UWB_API SignalStopGuard {
public:
    SignalStopGuard() noexcept;
    ~SignalStopGuard() noexcept;

    SignalStopGuard(const SignalStopGuard&) = delete;
    SignalStopGuard& operator=(const SignalStopGuard&) = delete;

    StopToken token() const noexcept;
    bool triggered() const noexcept;
    void reset() noexcept;

private:
    static void handle_signal(int sig) noexcept;
    using SignalHandler = void (*)(int);
    SignalHandler prev_sigint_ = nullptr;
    SignalHandler prev_sigterm_ = nullptr;
};

} // namespace runtime
} // namespace openuwb
```

> **实现要点**：`lib/runtime/core/stop_token.cc` 中使用文件作用域 `volatile std::sig_atomic_t g_signal_stop = 0;`；`SignalStopGuard` 构造时清零并注册 `SIGINT` / `SIGTERM`，析构时恢复旧 handler；允许单测中连续构造多个 guard。

### 3.2 修复 `ResourceLocator::resolve_rx_resampler_taps`

修改 `include/openuwb/runtime/core/resource_locator.h` 与 `lib/runtime/core/resource_locator.cc`：

```cpp
UWB_API std::string resolve_rx_resampler_taps(
    double native_rate_hz,
    const std::string& profile = "eq16",
    const std::string& explicit_dir = std::string(),
    bool allow_fallback = true);
```

- 在 `lib/runtime/core/resource_locator.cc` 中建立完整 profile → 文件名映射：
  - `"quality"` → `"taps_quality_minorder.txt"`
  - `"eq32"` → `"taps_quality_eq32.txt"`
  - `"realtime"` → `"taps_realtime_minorder.txt"`
  - `"eq16"` → `"taps_realtime_eq16.txt"`
  - `"ch250_eq16"` / `"ch250_eq24"` / `"ch250_eq32"` / `"ch250_eq48"` → `"taps_<profile>.txt"`
  - 其他自定义字符串：若 `allow_fallback == false` 直接返回空串（fail-closed）；若 `allow_fallback == true` 尝试 `"taps_" + profile + ".txt"` 后再回退到 `taps_quality_minorder.txt` / `taps_quality.txt`。
- 修复后，`openuwb_rx` 传入 `allow_fallback = false` 即可 100% 复用 `resolve_rx_resampler_taps()`，同时修复原 `resolve_rx_resampler_taps("eq16")` 静默误落到 `taps_quality_minorder.txt` 的潜在 bug。

### 3.3 平铺后端选择与 `StopToken` 到各 EngineConfig（无多余 `*Spec`）

- **`TxEngine` 扩展**（`include/openuwb/runtime/tx/tx_engine.h`、`lib/runtime/tx/tx_engine.cc`）：
  - 在 `runtime::tx`（或 `TxEngineConfig` 内）增加枚举与平铺字段：
    ```cpp
    enum class TxBackendKind : uint8_t { Uhd = 0, FileSink = 1, Fake = 2 };
    ```
    `TxEngineConfig` 新增：
    - `runtime::StopToken stop_token{};`
    - `TxBackendKind backend_kind = TxBackendKind::Uhd;`
    - `std::string sink_file;`
    - `int64_t fake_auto_advance_ticks = 0;`（`<= 0` 时使用 `scheduler.pri_num`）
  - **关键实现约束**：将 `TxEngine::backend_` 成员从 `ITxBurstSink&` 改为可空指针 `ITxBurstSink* backend_ = nullptr;`。
    - 保留原构造函数 `TxEngine(const TxEngineConfig& cfg, ITxBurstSink& backend)`（初始化 `backend_(&backend)`），所有现有 QA 无需修改。
    - 新增构造函数 `explicit TxEngine(const TxEngineConfig& cfg);`（`backend_ = nullptr`）：在 `run()` 内按 `backend_kind` 构造 `FileTxBurstSink` / `FakeTxBurstSink` / `UhdTxBurstSink`；若 `kind == Uhd` 且未定义 `UWB_HAVE_UHD`，fail-closed 返回 `false` 并填写清晰 `error`；若为 `FileSink`，发送结束后自动调用 `finalize()`。
  - `stop_requested()` 同时判断 `stop_requested_.load(...) || cfg_.stop_token.stop_requested()`。
- **`ContinuousRxEngine` 扩展**（`include/openuwb/runtime/rx/continuous_rx_engine.h`、`lib/runtime/rx/continuous_rx_engine.cc`）：
  - 在 `ContinuousRxConfig` 中增加 `runtime::StopToken stop_token{};`（保留 `const volatile std::sig_atomic_t* interrupted = nullptr;` 兼容字段）；`stop_requested()` 同时检查 `stop_requested_`、`cfg_.interrupted` 与 `cfg_.stop_token.stop_requested()`。
  - 在同文件新增 `validate_live_rx_geometry(...)` 声明与实现，收编原 `live_rx_session.cc` 中的 `48.0 / 65.0` 窗口几何校验与 group delay 校验。
- **`BistaticRadarEngine` 扩展**（`include/openuwb/runtime/sensing/bistatic_radar_engine.h`、`lib/runtime/sensing/bistatic_radar_engine.cc`）：
  - 在 `BistaticRadarConfig` 中增加 `runtime::StopToken stop_token{};`；`run()` 将其透传给内部 `ContinuousRxConfig::stop_token`。
- **`MonostaticRadarEngine` 扩展**（`include/openuwb/runtime/sensing/monostatic_radar_engine.h`、`lib/runtime/sensing/monostatic_radar_engine.cc`）：
  - 新增枚举 `enum class RadarBackendKind : uint8_t { Uhd = 0, Fake = 1 };`；
  - 在 `MonostaticRadarConfig` 中平铺新增：
    - `runtime::StopToken stop_token{};`
    - `RadarBackendKind backend_kind = RadarBackendKind::Uhd;`
    - `radio::UhdBurstBackendConfig uhd_cfg{};`
    - `int64_t fake_auto_advance_ticks = 0;`（`<= 0` 时使用 `scheduler.pri_num`）
  - 将 `MonostaticRadarEngine::backend_` 从 `ITrxEchoBackend&` 改为可空指针 `ITrxEchoBackend* backend_ = nullptr;`：保留原构造函数 `(cfg, backend&, sink)`，新增 `(cfg, sink)` 构造函数，在 `run()` 内部构造后端并执行 `no-uhd` fail-closed。

### 3.4 `include/openuwb/runtime/sensing/monostatic_radar_session.h` + `lib/runtime/sensing/monostatic_radar_session.cc`

收编 `apps/openuwb_radar/radar_session.cc`（L178-336）的 `runtime/sensing` 装配逻辑：

```cpp
struct MonostaticRadarSessionConfig {
    MonostaticRadarConfig echo_cfg;
    hrp::tx::SynthConfig tx_waveform;
    FreqPlanConfig freq_plan;
    JamPlanConfig jam_plan;
    size_t jam_code = 10;
    float jam_scale = 0.3f;
    PeakAlignConfig peak_align;
};

UWB_API bool run_monostatic_radar_session(
    const MonostaticRadarSessionConfig& cfg,
    ICirSink* sink,
    MonostaticRadarStats& stats_out,
    std::string& error,
    radio::ITrxEchoBackend* custom_backend = nullptr,
    FreqPlanController* external_freq_ctrl = nullptr);
```

- 内部完成：TX resampler taps 解析加载、`tx_wave` 合成、`jam_wave` 合成与比例缩放、`min_rx_window` 自动扩充、`PeakAlignController` + `FreqPlanController` + `JamPlanController` 联合 `boundary_hook` 装配，以及 `MonostaticRadarEngine::run()` 调用。
- `apps/openuwb_radar/radar_cli.h` 删除 `#include <openuwb/radio/uhd_config.h>` 与冗余 `uhd_cfg` 字段，UHD 参数直接写入 `opts.echo_cfg.uhd_cfg`（经由 `monostatic_radar_engine.h` 间接持有即可，App 自身零 `#include <openuwb/radio/*>`）。
- `apps/openuwb_radar/radar_session.cc` 只负责构建 `ICirSink`（UDP/File）、若为 `manual` 频点模式则驱动 stdin 线程向 `FreqPlanController` 推命令，并调用 `run_monostatic_radar_session(...)`。

### 3.5 `apps/common/app_exit.h` 与 `apps/common/cli_parse.h`

- **包含方式约定**：`apps/openuwb_{rx,tx,radar}/` 统一通过 `"../common/app_exit.h"` 与 `"../common/cli_parse.h"` 引入（与现有 `"../bpm_ablation_env.h"` 一致），无需改动 `uwb_tx_cli` 的 `target_include_directories`。
- **`apps/common/app_exit.h`**：
  - 定义统一退出码枚举：
    ```cpp
    namespace openuwb { namespace apps {
    enum class AppExitCode : int {
        Ok = 0,
        CliError = 1,
        ConfigOrInitError = 2,
        RuntimeError = 3,
        PartialFailure = 4,
    };
    }}
    ```
  - 提供轻量 `run_app_main(const char* log_tag, Fn&& fn)` 模板：捕获 `std::exception` 打 `UWB_LOG_ERR(log_tag, "ERROR " << e.what())` 并返回 `static_cast<int>(AppExitCode::ConfigOrInitError)`（保持 `openuwb_rx` 的 `"ERROR "` 前缀与退出码 `2` 契约）。
- **`apps/common/cli_parse.h`**：
  - 基于 `openuwb::support::parse_double` / `parse_u64` / `parse_i64` / `split_csv` 提供带 null 守卫和范围校验的通用 CLI 解析 helper（`cli_parse_double`、`cli_parse_u64`、`cli_parse_size`、`cli_parse_size_list`、`cli_parse_double_list` 等），供 `rx_cli.cc`、`tx_cli.cc`、`radar_cli.cc` 复用，消除各自重复的静态辅助函数与裸 `std::stod` / `std::stoul`。

---

## 4. 多 Subagent 并行分工与阶段编排

```
Wave 0 (串行基线): runtime/core (stop_token + resource_locator修复) + apps/common/ + CMake 注册
         │
         ├──▶ Wave 1A (runtime/tx)      ──┐
         ├──▶ Wave 1B (runtime/rx)      ──┼──▶ Wave 2 (并行改造 3 个 App + 根目录清理) ──▶ Wave 3 (单测/门禁/验收)
         └──▶ Wave 1C (runtime/sensing) ──┘
```

### Wave 0（前置基线，主 Agent 完成）
1. 新增 `include/openuwb/runtime/core/stop_token.h`、`lib/runtime/core/stop_token.cc`，修复 `include/openuwb/runtime/core/resource_locator.h` 与 `lib/runtime/core/resource_locator.cc` 中的 `resolve_rx_resampler_taps()`。
2. 预先创建空占位或骨架文件 `lib/runtime/sensing/monostatic_radar_session.cc`，并在 `lib/runtime/CMakeLists.txt` 中一次性注册 `core/stop_token.cc` 与 `sensing/monostatic_radar_session.cc`（避免 Wave 1 并发改同一 `CMakeLists.txt` 冲突）。
3. 新增 `apps/common/app_exit.h` 与 `apps/common/cli_parse.h`。
4. 确认 `openuwb_runtime_core` 基线编译通过后，并行派发 Wave 1。

### Wave 1（3 个 `runtime` 子域并行改造，文件完全不重叠）
- **Subagent A（`runtime/tx`）**：
  - 修改 `include/openuwb/runtime/tx/tx_engine.h`、`lib/runtime/tx/tx_engine.cc`。
  - 增加 `StopToken` 与平铺后端配置（`TxBackendKind` / `sink_file` / `fake_auto_advance_ticks`），将 `backend_` 改为可空指针并新增 `TxEngine(const TxEngineConfig&)` 构造函数，内部完成 `FileTxBurstSink`/`FakeTxBurstSink`/`UhdTxBurstSink` 创建与 `no-uhd` fail-closed；保留原注入构造函数不变。
- **Subagent B（`runtime/rx`）**：
  - 修改 `include/openuwb/runtime/rx/continuous_rx_engine.h`、`lib/runtime/rx/continuous_rx_engine.cc`：增加 `StopToken` 支持，并新增 `validate_live_rx_geometry(...)`。
- **Subagent C（`runtime/sensing`）**：
  - 修改 `include/openuwb/runtime/sensing/monostatic_radar_engine.h`、`lib/runtime/sensing/monostatic_radar_engine.cc`、`include/openuwb/runtime/sensing/bistatic_radar_engine.h`、`lib/runtime/sensing/bistatic_radar_engine.cc`（支持 `StopToken` 与平铺后端配置，`backend_` 改为可空指针）。
  - 完善 `include/openuwb/runtime/sensing/monostatic_radar_session.h`、`lib/runtime/sensing/monostatic_radar_session.cc`。

### Wave 2（3 个主力 App + 根目录清理并行改造，文件完全不重叠）
- **Subagent D（`apps/openuwb_tx/`）**：
  - 修改 `apps/openuwb_tx/{main.cc,tx_cli.cc,tx_session.cc}`。
  - 删除 `#include <openuwb/radio/*>`、`#ifdef UWB_HAVE_UHD` 与 20ms `signal_watcher` 轮询线程；改用 `SignalStopGuard`、平铺后端配置、`TxEngine(opts.pipeline)`、`"../common/cli_parse.h"`；`print_dry_run_json()` 中字符串字段统一使用 `openuwb::support::json_escape()`。
- **Subagent E（`apps/openuwb_rx/` + `apps/uwb_uhd_sc16_capture.cc`）**：
  - 修改 `apps/openuwb_rx/{main.cc,rx_cli.h,rx_cli.cc,live_rx_session.h,live_rx_session.cc,console_reporter.h,console_reporter.cc}` 及 `tests/unit/dsp/qa_uwb_autocorr_gate.cc`。
  - 将 `openuwb::app` 统一更名为 `openuwb::apps`；清除 `rx_cli.h` 的 `GR_UWB_LIVE_RX_CONFIG_H` 宏守卫（改 `#pragma once`）；用 `SignalStopGuard` 替代裸 `std::signal`；用 `validate_live_rx_geometry` 与 `runtime::resolve_rx_resampler_taps(..., false)` / `runtime::resolve_resource_file(...)` 替代 `live_rx_session.cc` 几何硬编码及 `rx_cli.cc` 私有 `resolve_res_dir()`；用 `"../common/cli_parse.h"` 替换裸 `std::stod`/`std::stoul`。
  - 清理 `apps/uwb_uhd_sc16_capture.cc` 重复的 `#include <openuwb/phy/hrp/rx/acq/energy_preamble_detector.h>`，删除 `ScheduledRxConfig` 假配置（直接构造 `UhdDeviceSourceConfig`），并用 `runtime::resolve_resource_file` 替代硬编码 `"testdata/..."`。
- **Subagent F（`apps/openuwb_radar/`）**：
  - 修改 `apps/openuwb_radar/{main.cc,radar_cli.h,radar_cli.cc,radar_session.cc}`。
  - 删除 `radar_cli.h` 中的 `<openuwb/radio/uhd_config.h>` 与冗余 `uhd_cfg`；删除 `radar_session.cc` 中的 `#include <openuwb/radio/*>`、`#ifdef UWB_HAVE_UHD` 与不安全 `g_active_*_pipe` 信号指针回调；改用 `SignalStopGuard`、平铺后端配置、`run_monostatic_radar_session(...)`、`"../common/cli_parse.h"`；`print_radar_dry_run()` 中字符串字段统一使用 `openuwb::support::json_escape()`。

### Wave 3（CMake 清理、单测、安装消费者与静态门禁收口）
1. 清理 `apps/CMakeLists.txt` 中 `openuwb_rx`、`openuwb_tx`、`openuwb_radar` 三个目标上已冗余的 `UWB_SOURCE_DATA_DIR` / `UWB_TESTDATA_DIR` / `UWB_INSTALL_RESOURCE_DIR` 编译宏（资源目录查找已全部收归 `openuwb_runtime_core`）。
2. 新增 `tests/unit/runtime/qa_uwb_runtime_contract.cc`，覆盖：
   - `StopToken` 默认/原子标志/信号标志组合语义与 `SignalStopGuard` RAII 生命周期；
   - `resolve_rx_resampler_taps()` 映射回归测试（验证 `"eq16"` 命中 `taps_realtime_eq16.txt`、未知 profile 在 `allow_fallback=false` 下返回空串）；
   - `TxEngine` 使用 `TxBackendKind::Fake` 与 `TxBackendKind::FileSink` 运行验证，以及 `no-uhd` 下 `TxBackendKind::Uhd` 的 fail-closed；
   - `MonostaticRadarEngine` 使用 `RadarBackendKind::Fake` 与 `run_monostatic_radar_session()` 运行验证；
   - `validate_live_rx_geometry()` 窗口几何边界校验（正常通过 + 越界报错）。
3. 在 `tests/CMakeLists.txt` 注册 `qa_uwb_runtime_contract.cc`（纳入 `core` 标签）。
4. 在 `tests/integration/install_consumer/run_native_install_consumer.sh` 中增加 `<openuwb/runtime/core/stop_token.h>` 的编译/链接烟测。
5. 升级 `tools/check_layer_boundaries.py`：
   - 新增 `[APP-BOUNDARY]` 门禁：禁止 `apps/openuwb_rx/`、`apps/openuwb_tx/`、`apps/openuwb_radar/` 出现 `#include <openuwb/radio/` 或 `#ifdef UWB_HAVE_UHD` / `#ifndef UWB_HAVE_UHD`；
   - 新增 `[APP-SIGNAL]` 门禁：禁止 `apps/openuwb_{rx,tx,radar}/` 直接调用 `std::signal(`（统一使用 `runtime::SignalStopGuard`）；
   - 扩展 `STALE_GUARD_RE`：新增拦截 `#ifndef GR_UWB_`。

---

## 5. 验收门禁与验证边界

完成全部改造后，必须依次执行以下门禁（全部使用 `env -u LD_LIBRARY_PATH`）：

1. **静态层边界门禁**：
   ```sh
   python3 tools/check_layer_boundaries.py
   grep -rn "openuwb::app\b\|GR_UWB_" apps/openuwb_* tests/
   ```
   期望：`check_layer_boundaries.py` 返回 `OK`，`grep` 零命中。
2. **日常 AVX2 快闭环与关键集成测试**：
   ```sh
   env -u LD_LIBRARY_PATH cmake --preset dev-avx2
   env -u LD_LIBRARY_PATH cmake --build --preset dev-avx2 -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/dev-avx2 -L "core|rx_sic|tx|sensing" --output-on-failure -j
   ```
   重点核验 `uwb_qa_dw3000_live_console`、`uwb_qa_tx_rx_loopback`、`uwb_qa_uwb_tx_cli`、`uwb_qa_uwb_monostatic_echo_pipeline`、`uwb_qa_uwb_runtime_contract`。
3. **跨预设交付门禁（`no-uhd` + `install_consumer` + `scalar-debug`）**：
   ```sh
   env -u LD_LIBRARY_PATH cmake --preset no-uhd
   env -u LD_LIBRARY_PATH cmake --build --preset no-uhd -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/no-uhd -E "uwb_qa_uwb_uhd_backend_device" --output-on-failure -j
   env -u LD_LIBRARY_PATH cmake --install build/no-uhd --prefix /tmp/openuwb-app-contract-install
   tests/integration/install_consumer/run_native_install_consumer.sh --prefix /tmp/openuwb-app-contract-install

   env -u LD_LIBRARY_PATH cmake --preset scalar-debug
   env -u LD_LIBRARY_PATH cmake --build --preset scalar-debug -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/scalar-debug -E "uwb_qa_uwb_uhd_backend_device" --output-on-failure -j
   ```
4. **验证边界声明**：本方案覆盖纯软件构建、离线回放、CLI/控制台契约、Fake/File 后端闭环、`no-uhd` fail-closed 与安装消费者验证；不包括 USRP X410 真机上板与 UHD 实时射频收发测试。

---

## 6. 可直接交给 OpenCode 主 Agent 的执行提示词

```text
请基于仓库文档 `docs/dev-plans/OpenCode执行方案_Runtime调用契约统一与APP层重构_2026-12-08.md` 执行本轮重构。

执行要求：
1. 新建独立分支 `refactor/app-runtime-contract`（基于当前 `main`），先完成 Wave 0（`runtime/core/stop_token.{h,cc}`、`resource_locator.{h,cc}` 中 `resolve_rx_resampler_taps` 映射修复、`apps/common/{app_exit,cli_parse}.h` 及 `lib/runtime/CMakeLists.txt` 统一注册），并确认可编译后再并行派发。
2. 按 Wave 1（Subagent A `runtime/tx`、B `runtime/rx`、C `runtime/sensing`）与 Wave 2（Subagent D `apps/openuwb_tx`、E `apps/openuwb_rx` + `uwb_uhd_sc16_capture.cc`、F `apps/openuwb_radar`）并行推进，严格保证文件不重叠、不破坏现有 QA 注入构造函数。
3. 目标状态：不引入多余的 `*Spec` 包装文件（后端选择直接平铺进各自 `EngineConfig`）；三大主力应用（`apps/openuwb_{rx,tx,radar}/`）零 `#include <openuwb/radio/*>`、零 `#ifdef UWB_HAVE_UHD`、零裸 `std::signal(...)`，统一使用 `"../common/*.h"` 与命名空间 `openuwb::apps`。
4. 完成后执行 Wave 3：清理 `apps/CMakeLists.txt` 冗余资源宏，新增 `tests/unit/runtime/qa_uwb_runtime_contract.cc`，更新 `tests/CMakeLists.txt`、`tests/integration/install_consumer/run_native_install_consumer.sh` 与 `tools/check_layer_boundaries.py`。
5. 严格按第 5 节跑通 `check_layer_boundaries.py`、`dev-avx2`、`no-uhd` + `run_native_install_consumer.sh`、`scalar-debug`，所有 `cmake`/`ctest` 均使用 `env -u LD_LIBRARY_PATH`，禁止 `-march=native`。汇报时明确列出修改文件、测试命令与实测结果。
```
