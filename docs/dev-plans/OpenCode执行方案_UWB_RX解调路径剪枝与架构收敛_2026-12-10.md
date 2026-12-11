# OpenCode 执行方案：UWB RX 解调路径剪枝与架构收敛（2026-12-10）

> **适用基线**：`main@22c385a`（`phy/hrp/rx` 当前共 ~19,490 LOC、`DemodConfig` 含 40+ 策略开关）。
> **目标受众**：供 OpenCode 按 Phase 1–6 顺序执行的工程实施蓝图。
> **与前序方案的关系**：本方案聚焦**结构性剪枝与路径收敛**，与 [OpenCode执行方案_UWB_RX稳定性延迟治理与波形红利释放_2026-12-09.md](OpenCode执行方案_UWB_RX稳定性延迟治理与波形红利释放_2026-12-09.md) 正交；建议先完成或并行合入前序方案中的稳定性 Bug 修复（如 `PeriodicLockTracker` 异常值直通、低 SNR 堆分配清理），再按本方案收敛代码规模。

---

## 1. 背景、目标与不可破坏红线

### 1.1 当前主要冗余来源

1. **4 轨并存的 CMF/软芯片路径（~4,300 LOC）**：`CmfPathMode::{LegacyDense, OnDemandPrefix, FusedPayload, FusedPhrAndPayload}` 是历史演进留下的四个中间版本，导致 `demodulator_plan.cc`、`stage_cmf_prepare.cc`、`stage_cmf_softchips.cc`、`stage_cir_cmf.h` 维护了大量区间规划、`DerotatedSpan` 增量扩展与重复 SIMD 核。
2. **M0–M4 消融开关与膨胀的 SECDED Rescue（~2,100 LOC）**：`bpm_known_hop`、`bpm_joint_ml`、`bpm_terminated_viterbi`、`fused_sfo_track`、`bpm_ddpll`、`phr_phase_refine` 构成组合分支；标准 19-bit SECDED 编解码核心仅需数十行，而 `stage_fec_secded.cc` 膨胀至 913 行。
3. **零测试引用的历史实验开关（~1,200 LOC）**：PAR-only 5 开关（`sync_par_only`、`sfd_par_only`、`par_confirm`、`sync_par_three_samples`、`sfd_par_three_samples`）、`CfoRefitMode::Skip`、`CirSoftChipMode::Auto`、`tap_denoise`、`bpm_ddpll`、`phr_phase_refine`、`ReferenceMatlabDefault()` 在 `tests/` 中均为 **0 引用**。
4. **前端捕获器与内部头文件泄漏**：`DelayAutocorrAcquirer` 零单测覆盖；`EnergyPreambleDetector` 仅抓包工具使用却驻留 `phy/hrp/rx/acq/`；`include/openuwb/phy/hrp/rx/detail/` 下暴露了 ~4,000 行内部实现头。

### 1.2 量化收敛目标

| 维度 | 当前状态 | 收敛目标 |
| :--- | :--- | :--- |
| `phy/hrp/rx` 总代码量 | ~19,490 LOC | **~7,000 – 9,000 LOC**（削减 50%+） |
| `DemodConfig` 策略字段数 | 40+ 个 | **~10 – 12 个**正交参数 |
| CMF 执行路径 | 4 条（`LegacyDense`/`OnDemandPrefix`/`FusedPayload`/`FusedPhrAndPayload`） | **1 条**（`FusedPhrAndPayload + fused_sfo_track`） |
| CIR 软芯片模式 | 4 种（`Auto`/`Full`/`Rake`/`Bypass`） | **2 种**（`Full` / `Bypass`） |
| 公开 `detail/` 头文件 | 8 个（~4,000 LOC） | **0 个**（全部迁入 `lib/phy/hrp/rx/internal/`） |

### 1.3 不可破坏红线（Hard Constraints）

- **雷达与 SIC 契约必须保留**：
  - `cfo.locked_zero`（`lib/runtime/sensing/monostatic_radar_engine.cc` 单站雷达共用本振相参锁定）。
  - `decode.stop_after_sfd` 与 `decode.stop_after_cir`（单/双站雷达引擎与 `lib/sic/unified/pipeline.cc` 前导探测）。
  - `SyncStrategy::Acquire` 与 `SyncStrategy::Locked`（`ContinuousRxEngine` + `PeriodicLockTracker` 状态机）。
- **层边界单向依赖**：严格遵守 `support → dsp → phy_hrp → {sic, sensing}`、`runtime → phy_hrp + sic + sensing + radio`，每阶段必须通过 `python3 tools/check_layer_boundaries.py`。
- **Test Architecture v2 约束**：
  - 所有单测统一在 `tests/CMakeLists.txt` 注册于域测试二进制（`openuwb_test_<domain>`），不新增孤立 QA 可执行文件。
  - **禁止放宽既有 `BOOST_CHECK_CLOSE` / 误码率 / 定时误差容差**。
  - 始终使用 `env -u LD_LIBRARY_PATH` 执行 CMake 与 CTest。
- **性能与内存契约**：默认实时解码热路径保持零动态堆分配与既有 `openuwb_rx` stdout 协议。

---

## 2. 目标架构与收敛后的核心数据结构

### 2.1 收敛后的 6 层单一主流水线

```mermaid
flowchart LR
    A["1. Acq & Lock<br/>FoldedPreambleAcquirer<br/>PeriodicLockTracker"] --> B["2. Timing<br/>Acquire / Locked<br/>Sparse Ipatov Core"]
    B --> C["3. CFO & SFO<br/>ML Periodogram + Auto Refit<br/>sfo_from_cfo / locked_zero"]
    C --> D["4. SFD Verify<br/>Single Fast SFD<br/>(stop_after_sfd hook)"]
    D --> E["5. CIR Estimate<br/>Raw-RX Sync Avg<br/>(stop_after_cir hook)"]
    E --> F["6. Fused CMF + M4 Decode<br/>Fused PHR/Payload + SFO Track<br/>Full/Bypass + SECDED/Viterbi/RS"]
```

### 2.2 收敛后的 `DemodConfig` 目标接口（`include/openuwb/phy/hrp/rx/demod_config.h`）

```cpp
namespace openuwb::hrp::rx {

enum class CirSoftChipMode : uint8_t {
    Full = 0,   // 全 CIR 匹配滤波（默认）
    Bypass = 1, // 最强径直接抽样，无信道均衡（调试/基线）
};

enum class SyncStrategy : int {
    Acquire = 0, // 盲捕（全周期 CIR 累积 + Boxcar 前沿检测）
    Locked = 1,  // 有界 ROI 跟踪；ROI miss 即失锁，不退化回扫
};

struct TimingConfig {
    SyncStrategy sync_strategy = SyncStrategy::Acquire;
    double period_tolerance_pct = 2.0;
    size_t min_valid_peaks = 8;
    size_t search_margin = 40960;
    size_t coarse_stride = 14;
    size_t max_backtrack_symbols = 40;
    size_t track_radius = 8;
    size_t post_guard_samples = 4096;
    size_t seed_refine_radius = 0;

    // Locked ROI 参数（grid timing 与 tail probe 固定启用）
    size_t locked_roi_samples = 256;
    size_t locked_inner_symbols = 4;
    size_t locked_grid_anchor_count = 16;
    size_t locked_grid_min_anchors = 4;
    size_t locked_tail_probe_step = 8;
    size_t locked_tail_probe_confirm = 2;
};

struct CfoConfig {
    size_t skip_initial_repetitions = 24;
    size_t min_fit_repetitions = 32;
    double refit_skip_rad = 0.10;      // 0.0 表示强制重拟合，>0 表示 Auto 复用单遍旋转
    size_t refit_min_peaks = 64;
    double carrier_freq_hz = 6489.6e6; // CH5 默认，始终启用 sfo_from_cfo
    bool locked_zero = false;          // 单站雷达共用本振慢时间相参锁定
};

struct CirConfig {
    size_t pre_samples = 8;
    size_t post_samples = 30;
    size_t skip_initial_repetitions = 10;
    size_t repetitions = 54;
    CirSoftChipMode soft_chip_mode = CirSoftChipMode::Full;
    float detection_threshold = 0.3f;
    float sfd_detection_threshold = 0.3f;
    float radar_verification_threshold = 0.25f;
};

struct DecodeConfig {
    // Fused PHR+Payload + fused_sfo_track + M4 (known_hop/joint_ml/terminated_viterbi) 固化为唯一主路径
    bool stop_after_sfd = false;
    bool stop_after_cir = false;
};

struct DemodConfig {
    double sample_rate = openuwb::hrp::kHrpWorkSampleRateHz;
    double mean_prf_mhz = openuwb::hrp::kHrpMeanPrfMHz;
    openuwb::hrp::HrpFrameParams frame{};

    TimingConfig timing{};
    CfoConfig cfo{};
    CirConfig cir{};
    DecodeConfig decode{};

    static DemodConfig Default() { return DemodConfig{}; }
    // RealtimeFastDefault 保留为 Default() 的兼容薄别名，过渡期不破坏外部调用
    static DemodConfig RealtimeFastDefault(openuwb::hrp::HrpFrameParams fp = {}) {
        DemodConfig cfg;
        cfg.frame = std::move(fp);
        return cfg;
    }
};

} // namespace openuwb::hrp::rx
```

---

## 3. 分阶段 OpenCode 执行计划（Phase 1 – Phase 6）

> **执行纪律**：每个 Phase 单独提交一个原子 commit；每个 Phase 结束必须跑完本阶段验收命令并全绿后再进入下一阶段。

---

### Phase 1：前端捕获器清理与迁出（Acq Layer 减负）

**目标**：`phy/hrp/rx/acq/` 仅保留唯一生产捕获器 `FoldedPreambleAcquirer`。

**具体修改**：
1. **删除 `DelayAutocorrAcquirer`**：
   - 删除 `include/openuwb/phy/hrp/rx/acq/delay_autocorr_acquirer.h` 与 `lib/phy/hrp/rx/delay_autocorr_acquirer.cc`。
   - 从 `include/openuwb/CMakeLists.txt` 与 `lib/phy/hrp/CMakeLists.txt` 移除对应条目。
   - 在 `lib/runtime/rx/continuous_rx_engine.cc`（及相关配置头/CLI）中移除 `DelayAutocorrAcquirer` 的 `#include` 与构造/分支逻辑，统一使用 `FoldedPreambleAcquirer`。
2. **迁出 `EnergyPreambleDetector`**：
   - 检查 `apps/tools/uwb_uhd_sc16_capture.cc` 与 `tests/benchmarks/benchmark_energy_gate_formats.cc` 的依赖（底层滑动能量核留在 `lib/dsp/sliding_energy.cc` + `include/openuwb/dsp/sliding_energy.h` 不动）。
   - 将 `energy_preamble_detector.h/.cc` 从 `include/openuwb/phy/hrp/rx/acq/` 与 `lib/phy/hrp/rx/` 迁至 `apps/tools/` 内部（如 `apps/tools/energy_preamble_detector.h/.cc`），从 `include/openuwb/CMakeLists.txt` 和 `lib/phy/hrp/CMakeLists.txt` 移除。
   - 同步更新 `apps/tools/uwb_uhd_sc16_capture.cc`、`apps/tools/CMakeLists.txt`、`lib/dsp/sliding_energy.cc` 头部注释及 `tests/benchmarks/benchmark_energy_gate_formats.cc`。

**Phase 1 验收**：
```sh
python3 tools/check_layer_boundaries.py
env -u LD_LIBRARY_PATH cmake --preset dev
env -u LD_LIBRARY_PATH cmake --build --preset dev -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev -L "tier:unit" -L "domain:phy|domain:runtime" --output-on-failure -j
```

---

### Phase 2：Timing & SFD 历史实验开关剪枝

**目标**：砍掉 5 个 PAR 消融开关、`shaped_sparse`、`wide_interval_probe`、`locked_allow_backtrack`，并将稀疏 Ipatov、Locked Grid/Tail Probe 与 Fast SFD 固化为唯一默认实现。

**具体修改**：
1. **`include/openuwb/phy/hrp/rx/demod_config.h`**：
   - 从 `TimingConfig` 删除：`sparse`、`shaped_sparse`、`seed_refine_tail`、`sync_par_only`、`sfd_par_only`、`par_confirm`、`sync_par_three_samples`、`sfd_par_three_samples`、`wide_interval_probe`、`wide_probe_step_symbols`、`wide_probe_fold_symbols`、`wide_probe_fallback`、`locked_allow_backtrack`、`locked_grid_timing`、`locked_tail_probe`。
   - 从 `DecodeConfig` 删除：`fast_sfd`。
2. **实现清理**：
   - `lib/phy/hrp/rx/stage_timing.cc` & `stage_timing_fold.cc` & `include/openuwb/phy/hrp/rx/detail/stage_timing.h`：
     - 移除 `shaped_sparse` 路径与稠密 127 点慢路径，固定稀疏 64-tap ±1 相关核与 `seed_refine_tail`。
     - 移除 PAR-only / three-sample / confirm 分支、移除 `wide_interval_probe` / `wide_probe_fallback` 逻辑、移除 `locked_allow_backtrack` 分支。
     - `SyncStrategy::Locked` 固定走 `locked_grid_timing` + `locked_tail_probe`。
   - `lib/phy/hrp/rx/stage_simd_utils.cc` & `stage_cfo_sampler.cc`：移除 `ShapedSparseTemplate`、`build_shaped_sparse_template`、`ensure_shaped_sparse_template(_cached)`。
   - `lib/phy/hrp/rx/stage_sfd.cc` & `stage_cfo_sfd.cc`：移除 `sfd_par_only`、`sfd_par_three_samples`、`par_confirm` 分支，合并 `fast_sfd` 为唯一实现。
3. **上层调用与 CLI 清理**：
   - `apps/openuwb_rx/rx_cli.h` / `rx_cli.cc` / `live_rx_session.cc`：移除 `--par-only` 与 `shaped_sparse` 相关选项/映射。
   - `include/openuwb/sic/sic_unified.h` & `lib/sic/unified/pipeline.cc`：移除 `rx_timing_shaped_sparse` 与 `rx_wide_interval_probe` 透传字段。
4. **单测更新**：
   - `tests/unit/phy/test_timing_fastpath.cc`：移除 `test_timing_wide_interval_probe_keeps_k64_fallback`（或其不再存在的开关测试），保留 `Acquire`/`Locked` 核心时延与精度测试。
   - `tests/unit/dsp/qa_uwb_demod_sic_avx512.cc`：移除 `shaped_sparse_factorization_matches_dense` 用例，保留核心 SIMD 核等价性测试。
   - 清理其余测试中对已删 `TimingConfig` 布尔字段的赋值。

**Phase 2 验收**：
```sh
env -u LD_LIBRARY_PATH cmake --build --preset dev -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev -L "tier:unit" -L "domain:phy|domain:dsp|domain:sic" --output-on-failure -j
```

---

### Phase 3：CFO / SFO 策略收敛

**目标**：统一 CFO 旋转与重拟合策略，保留单站雷达 `locked_zero` 红线。

**具体修改**：
1. **`include/openuwb/phy/hrp/rx/demod_config.h`**：
   - 删除 `enum class CfoRefitMode`、`CfoConfig::refit_mode`、`CfoConfig::fast_cfo_rotation`、`CfoConfig::sfo_from_cfo`。
   - 保留 `CfoConfig::refit_skip_rad`（默认 `0.10`；约定 `refit_skip_rad <= 0.0` 等价原 `Always`，`> 0.0` 等价原 `Auto`）、`carrier_freq_hz`、`locked_zero`。
2. **实现清理**：
   - `lib/phy/hrp/rx/demodulator_plan.cc` & `demodulator.cc`：
     - 移除 `CfoRefitMode::Skip` 分支；`refit_skip_rad <= 0.0` 时强制二次旋转，否则按 `refit_drift_rad <= refit_skip_rad` 自动复用单遍旋转。
     - 始终由 CFO 推导 `measured_period = 1016.0 / (1.0 + cfo_hz / carrier_freq_hz)`（`locked_zero == true` 时 CFO=0，周期保持标称 1016.0）。
   - `lib/phy/hrp/rx/stage_cfo_sfd.cc` / `stage_cfo_sampler.cc` / `stage_cfo_ml.cc`：
     - 固化 `fast_cfo_rotation` 递推旋转实现，删除慢速逐点 `std::cos/sin` 分支。
     - 检查 `fit_cfo()` 线性拟合 fallback：若所有单测均已被 `estimate_cfo_ml()` 覆盖，合并或精简为极薄兜底（若 `qa_uwb_cfo_ml.cc` 直接测试 `fit_cfo`，保留该函数签名但简化调用链）。
3. **上层调用与 CLI 清理**：
   - `apps/openuwb_rx/rx_cli.h` / `rx_cli.cc` / `live_rx_session.cc`：`--cfo-refit` 仅保留 `auto`/`always`（映射到 `refit_skip_rad = 0.10` / `0.0`）或直接废弃 `skip`。
   - `include/openuwb/sic/sic_unified.h` & `lib/sic/unified/pipeline.cc`：同步将 `cfo_refit_mode` 改为透传 `refit_skip_rad` 或固定 `Auto`。
4. **单测更新**：
   - 更新 `tests/unit/phy/qa_uwb_cfo_derotate.cc`、`qa_uwb_cfo_ml.cc`、`qa_uwb_rx_phase_sfo.cc`、`qa_uwb_demod_core_timing_cfo_sfd.cc` 中的配置赋值。

**Phase 3 验收**：
```sh
env -u LD_LIBRARY_PATH cmake --build --preset dev -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev -L "tier:unit" -L "domain:phy|domain:sensing|domain:sic" --output-on-failure -j
```

---

### Phase 4：CMF 四轨归一与 CIR 模式精简（最大头减重：~2,500+ LOC）

**目标**：将 `CmfPathMode` 4 轨归一为 **`FusedPhrAndPayload + fused_sfo_track`** 单一路径；`CirSoftChipMode` 精简为 `Full` / `Bypass`。

**关键前置验证**：
- 在删除 `LegacyDense` 前，确认 `fused_sfo_track = true` 在高 SFO（超过 `kIntegerGridCeilingPpm = 6.468 ppm`，如 ±20 ppm、±40 ppm）下的 `FusedPhrAndPayload` 解调精度与原 `LegacyDense` 持平或更优（用现有 `qa_uwb_rx_phase_sfo.cc` 与 `qa_uwb_rx_fused_phr.cc` 验证）。

**具体修改**：
1. **`include/openuwb/phy/hrp/rx/demod_config.h`**：
   - 删除 `enum class CmfPathMode` 及 `cmf_uses_on_demand` / `cmf_uses_fused_payload` / `cmf_uses_fused_phr` 辅助函数。
   - 从 `DecodeConfig` 删除：`cmf_path`、`fused_sfo_track`、`fused_gate_ppm`。
   - `CirSoftChipMode` 精简为 `{Full, Bypass}`，删除 `Auto`、`Rake`；从 `CirConfig` 删除 `rake_top_k` 与 `tap_denoise`。
2. **核心实现瘦身**：
   - `lib/phy/hrp/rx/demodulator.cc` & `demodulator_plan.cc` & `include/openuwb/phy/hrp/rx/detail/execution_plan.h`：
     - 移除 `plan_packet_execution()` 中的 `integer_grid_ok` 降级切 `LegacyDense` 逻辑。
     - 移除 `run_primary_full_stream_decode()`、`try_ondemand_extension_and_payload_decode()`、`compute_ondemand_extension_rotation_range()` 以及不再使用的 `DerotatedSpan` 尾段扩展逻辑。
     - 解调主流程直接收敛为：`stage_timing` → `CFO + SFD` → `estimate_cir(raw rx)` → `stage_phr_fused_cmf` → `stage_payload_fused_cmf`（在 `Full` / `Bypass` 下统一复用，且 `Bypass` 仅为 1-tap 最强径特化）。
   - `lib/phy/hrp/rx/stage_cmf_prepare.cc`、`stage_cmf_softchips.cc`、`include/openuwb/phy/hrp/rx/detail/stage_cir_cmf.h`：
     - 删除全流 dense soft-chip 生成、on-demand prefix/tail soft-chip 扩展、Top-K RAKE 选径与稀疏软芯片 SIMD 变体、`tap_denoise` 处理。
     - 保留并精简 Fused PHR/Payload CMF 模板构建 + 内联 CFO 去旋 + 分数样点 SFO 跟踪内核。
   - `include/openuwb/phy/hrp/rx/demod_scratch.h`：移除已不再分配/使用的全流大 `soft_chips` / 冗余中间缓冲，进一步降低单 worker 内存占用与 L2/L3 抖动。
3. **上层调用与 CLI 清理**：
   - `apps/openuwb_rx/rx_cli.cc` & `live_rx_session.cc`：
     - `--cir` 仅接受 `full` / `bypass`（若保留 `--cir auto` 给 Python wrapper 兼容，直接映射为 `CirSoftChipMode::Full`）。
     - `--fused`：按 `AGENTS.md` 约定 `--fused off` 已废弃；保留 `--fused on` 兼容解析，传入 `--fused off` 时返回明确错误提示。
   - `include/openuwb/sic/sic_unified.h` & `lib/sic/unified/pipeline.cc`：移除 `rx_fused_phr_cmf` / `rx_fused_payload_cmf` / `rx_softchip_on_demand` 分支，直接走统一主路径。
   - `tests/benchmarks/benchmark_fullpacket_compare.cc`：同步移除已删枚举映射。
4. **单测迁移（严格遵守 Test Architecture v2，不放宽容差）**：
   - `tests/unit/phy/qa_uwb_rx_fused_phr.cc` & `qa_uwb_rx_fused_cmf.cc`：将原“Fused vs LegacyDense / OnDemandPrefix / FusedPayload 互比”用例重构为“单一 Fused+SFO 路径对确定性编码帧/调制回环/黄金向量的端到端与软芯片精度验证”，移除 `Rake` 循环。
   - `tests/unit/phy/qa_uwb_demod_core_timing_cfo_sfd.cc` & `qa_uwb_demod_core_fec_joint_ml.cc` & `test_demod_contracts.cc`：移除对 `cmf_path` / `integer_grid_ok` 降级的过时断言，改为验证统一主路径在整数网格与大 SFO 网格下均通过。

**Phase 4 验收**：
```sh
env -u LD_LIBRARY_PATH cmake --build --preset dev -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev -L "tier:unit" -L "domain:phy|domain:dsp|domain:sic|domain:runtime" --output-on-failure -j
```

---

### Phase 5：BPM M4 默认化与 FEC Rescue 瘦身（~1,200+ LOC）

**目标**：将严格占优的 M4 波形红利固化为唯一默认路径，清理零测试实验开关，并将 `stage_fec_secded.cc`（913 行）瘦身为确定性低抖动实现。

**具体修改**：
1. **`include/openuwb/phy/hrp/rx/demod_config.h`**：
   - 从 `DecodeConfig` 删除：`bpm_known_hop`、`bpm_joint_ml`、`bpm_terminated_viterbi`、`bpm_ddpll`、`phr_phase_refine`、`bpm_refine_prod_gate`、`bpm_refine_phase_gate`。
   - 删除零引用的 `DemodConfig::ReferenceMatlabDefault()`。
2. **BPM 解映射收敛（`lib/phy/hrp/rx/stage_phr_payload_decode.cc`）**：
   - 固化 `known_hop = true`、`joint_ml = true`、`terminated_viterbi = true`，删除 M0/M1/M2/M3 分支代码。
   - 删除 `bpm_ddpll` 环路与 `phr_phase_refine` 分支（及 `DemodScratch` 中对应的 `phr_refine` 状态）。
3. **SECDED Rescue 瘦身（`lib/phy/hrp/rx/stage_fec_secded.cc`）**：
   - 梳理 913 行代码，保留：
     - 标准 IEEE 802.15.4a/z SECDED(19,13) 校验与单比特纠错核心。
     - 零堆分配的固定栈上软判决重试（若有确定性且实测有效的 1–2 次软判决翻转，限制为无堆分配、有界延迟）。
   - 删除低收益、会触发动态 `std::vector` 分配或高耗时遍历的多重启发式 rescue 变体，确保 PHR 解码尾延迟严格有界。
4. **清理消融环境变量**：
   - `apps/common/bpm_ablation_env.h`（及引用它的 `apps/openuwb_rx/live_rx_session.cc` 等）：移除 `UWB_BPM_LEVEL` / `UWB_BPM_KNOWN_HOP` / `UWB_BPM_JOINT_ML` / `UWB_BPM_TERMINATED` / `UWB_BPM_DDPLL` / `UWB_BPM_PHR_REFINE` 注入逻辑；若文件已空，直接删除该头。
5. **单测更新**：
   - `tests/unit/phy/qa_uwb_rx_fused_phr.cc` & `qa_uwb_demod_core_fec_joint_ml.cc`：移除“关闭 `bpm_joint_ml` 验证失败”的旧开关对照用例，保留 M4 主路径的 PHR/Payload 低 SNR 恢复与边界用例。

**Phase 5 验收**：
```sh
env -u LD_LIBRARY_PATH cmake --build --preset dev -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev -L "tier:unit" --output-on-failure -j
```

---

### Phase 6：内部头文件封装与全量交付门禁

**目标**：消除 `include/openuwb/phy/hrp/rx/detail/` 下的 ~4,000 行公开树内部头，完成全预设交付验收。

**具体修改**：
1. **迁移 `detail/` → `lib/phy/hrp/rx/internal/`**：
   - 将 `include/openuwb/phy/hrp/rx/detail/*.h` 全部移动至 `lib/phy/hrp/rx/internal/`（按需合并过碎头文件，如将 `stage_aggregate.h`、`execution_plan.h` 合并入 `demodulator_internal.h`）。
   - `lib/phy/hrp/rx/*.cc` 改用相对路径 `#include "internal/..."`。
   - 白盒单测与基准（`tests/unit/phy/`、`tests/unit/dsp/qa_uwb_demod_sic_avx512.cc`、`tests/benchmarks/bench_demod_sic_kernels.cc`）在 `tests/CMakeLists.txt` 中通过 `PRIVATE` include 目录 `${PROJECT_SOURCE_DIR}/lib/phy/hrp/rx` 引入内部头（仅限测试目标，绝不暴露给外部消费方）。
   - 检查 `tools/rx/` 与 `tools/sic/` 中的开发诊断脚本/工具，同步更新 include 路径（仅内部开发工具，不安装）。
   - 更新 `tools/check_layer_boundaries.py` 与 `tests/integration/install_consumer/run_native_install_consumer.sh` 中对 `phy/hrp/rx/detail/` 的检查规则（确保 `include/openuwb/phy/hrp/rx/detail` 目录已彻底不存在且不被安装）。
2. **全量交付验收（按 `AGENTS.md` 规范）**：
   ```sh
   # 1. 层边界检查
   python3 tools/check_layer_boundaries.py

   # 2. PR 门禁（unit + integration）
   env -u LD_LIBRARY_PATH ctest --preset pr --output-on-failure -j

   # 3. 跨预设全量构建与测试（无真机/沙箱跳过 tier:device）
   env -u LD_LIBRARY_PATH cmake --preset release-full && env -u LD_LIBRARY_PATH cmake --build --preset release-full -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/release-full -LE "tier:device" --output-on-failure -j

   env -u LD_LIBRARY_PATH cmake --preset ci-no-uhd && env -u LD_LIBRARY_PATH cmake --build --preset ci-no-uhd -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/ci-no-uhd -LE "tier:device" --output-on-failure -j

   env -u LD_LIBRARY_PATH cmake --preset debug-scalar && env -u LD_LIBRARY_PATH cmake --build --preset debug-scalar -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/debug-scalar -L "tier:unit" --output-on-failure -j

   # 4. AVX-512 编译校验
   env -u LD_LIBRARY_PATH cmake --preset release-avx512 && env -u LD_LIBRARY_PATH cmake --build --preset release-avx512 -j

   # 5. 原生安装消费方门禁（公共头有改动必跑）
   env -u LD_LIBRARY_PATH bash tests/integration/install_consumer/run_native_install_consumer.sh
   ```

---

## 4. 逐文件删改速查矩阵

| 操作 | 文件路径 | 所属 Phase |
| :--- | :--- | :---: |
| **删除** | `include/openuwb/phy/hrp/rx/acq/delay_autocorr_acquirer.h`<br>`lib/phy/hrp/rx/delay_autocorr_acquirer.cc` | Phase 1 |
| **迁出** | `include/openuwb/phy/hrp/rx/acq/energy_preamble_detector.h` → `apps/tools/`<br>`lib/phy/hrp/rx/energy_preamble_detector.cc` → `apps/tools/` | Phase 1 |
| **重度精简** | `include/openuwb/phy/hrp/rx/demod_config.h`（40+ → ~12 字段） | Phase 2–5 |
| **重度精简** | `lib/phy/hrp/rx/stage_timing.cc`（1,289 行 → ~600 行）<br>`lib/phy/hrp/rx/stage_sfd.cc`（792 行 → ~400 行）<br>`lib/phy/hrp/rx/stage_simd_utils.cc`（移除 `ShapedSparseTemplate`） | Phase 2 |
| **中度精简** | `lib/phy/hrp/rx/stage_cfo_sfd.cc`、`stage_cfo_sampler.cc`、`stage_cfo_ml.cc` | Phase 3 |
| **重度精简** | `lib/phy/hrp/rx/demodulator.cc`、`demodulator_plan.cc`<br>`lib/phy/hrp/rx/stage_cmf_prepare.cc`、`stage_cmf_softchips.cc`（合计砍 2,500+ 行）<br>`include/openuwb/phy/hrp/rx/demod_scratch.h` | Phase 4 |
| **重度精简** | `lib/phy/hrp/rx/stage_phr_payload_decode.cc`（移除 M0–M3 / ddpll / phr_refine）<br>`lib/phy/hrp/rx/stage_fec_secded.cc`（913 行 → ~250 行）<br>`apps/common/bpm_ablation_env.h`（清空或删除） | Phase 5 |
| **迁入内部** | `include/openuwb/phy/hrp/rx/detail/*.h` → `lib/phy/hrp/rx/internal/*.h` | Phase 6 |
| **联动更新** | `apps/openuwb_rx/{rx_cli.h,rx_cli.cc,live_rx_session.cc}`<br>`include/openuwb/sic/sic_unified.h`、`lib/sic/unified/pipeline.cc`<br>`lib/runtime/rx/continuous_rx_engine.cc`<br>`include/openuwb/CMakeLists.txt`、`lib/phy/hrp/CMakeLists.txt` | Phase 1–6 |

---

## 5. 风险与回滚策略

1. **大 SFO 场景下的 `LegacyDense` 移除风险（Phase 4）**：
   - *缓解*：Phase 4 删除 `LegacyDense` 前，必须先用 `qa_uwb_rx_phase_sfo.cc` 验证 `FusedPhrAndPayload + fused_sfo_track` 在 ±20 ppm / ±40 ppm 下的帧成功率与原 `LegacyDense` 一致；如发现高 SFO 边界偏差，先修复 `fused_sfo_track` 相位/样点步进再删 `LegacyDense`。
2. **SECDED Rescue 瘦身导致的极低 SNR 退化风险（Phase 5）**：
   - *缓解*：在 Phase 5 裁剪 `stage_fec_secded.cc` 前后，显式运行 `env -u LD_LIBRARY_PATH ctest --preset mc --output-on-failure`（或 `-L "tier:mc"`）对比低 SNR 蒙特卡洛帧成功率，确保仅砍掉无收益/高抖动分支，不回退低 SNR 基线。
3. **Python 兼容入口与工具脚本断裂（Phase 2/4/6）**：
   - *缓解*：`openuwb_rx` 保留 `--cir auto`（映射 `Full`）与 `--fused on` 兼容解析；Phase 6 同步检查 `tools/sic/*.py` 与 `tools/rx/*.cc`。
4. **按 Phase 独立提交**：每完成一个 Phase 单独 `git commit`，任何阶段若在 `release-full` 或 `mc` 回归中发现异常，可直接 `git revert` 该 Phase 而不影响已完成阶段。
