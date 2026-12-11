# Codex 执行方案：UWB RX 解调链路第二步按需重采样与前缀收敛（2026-12-11）

> - **基线**：第一步微内核优化后工作区（基于 `main @ e9a3d1e`）。
> - **目标**：在不改变物理层算法语义、不放宽任何既有 QA 容差、严格遵守单向层依赖（`support → dsp → phy_hrp → {sic,sensing}`、`runtime → phy_hrp + sic + sensing + radio`）与零堆分配契约的前提下，完成第二步（按需分段重采样 + 消除前缀软码片/去旋转冗余 + `--cir auto` 重试复用）开发。
> - **参考约定**：[`AGENTS.md`](../../AGENTS.md)。

---

## 0. 本步范围与目标

当前整条 RX 链路（不含 SIC）单包耗时 ~1.65 ms，其中 **65/48 整窗重采样独占 ~1.05 ms（63%）** 并向 `work_` 写入 **4.98 MB**（超过 i7-12700 单核 1.25 MB L2 达 4 倍）；解调内部在已全面切换 Fused PHR/Payload 后，仍残留大段无用的 PHR 软码片 FIR 与 `derotated` 旋转；`--cir auto` 重试则从头重跑 Stage 1–3 + CIR。

| 子模块 | 所属域与核心文件 | 核心动作 | 预期收益 |
|---|---|---|---|
| **1. 无状态区间重采样核** | `dsp`：[`resampler_transposed.h`](../../include/openuwb/dsp/resampler_transposed.h)、[`uwb_resampler_transposed.cc`](../../lib/dsp/uwb_resampler_transposed.cc)、[`uwb_resampler_transposed_avx512.cc`](../../lib/dsp/uwb_resampler_transposed_avx512.cc)、[`rational_resampler.h`](../../include/openuwb/dsp/rational_resampler.h) | 新增 `process_range_sc16(out_begin, out_end)`，任意输出区间与整窗输出**逐位一致** | 支撑零浪费分段物化，不损失 AVX2/AVX-512 吞吐 |
| **2. On-Demand 重采样流水线 + `--cir auto` 续跑** | `phy_hrp` + `runtime`：[`demodulator.h`](../../include/openuwb/phy/hrp/rx/demodulator.h)、[`burst_demodulator.cc`](../../lib/phy/hrp/rx/burst_demodulator.cc)、[`demodulator_plan.cc`](../../lib/phy/hrp/rx/demodulator_plan.cc)、[`rx_burst_processor.h`](../../include/openuwb/runtime/rx/rx_burst_processor.h)、[`rx_burst_processor.cc`](../../lib/runtime/rx/rx_burst_processor.cc) | 通过零分配回调 `WorkSampleProvider` 按阶段物化 `work_`（空窗/短包/前导模式提前截断，Payload 刚算完热驻 L2）；新增 `demodulate_burst_from_cir()` 消除 `--cir auto` 重试前缀重算 | 空窗/短包/前导模式重采样削减 **50%–85%**；127 B 满包削减 **25%–30%** 且 Payload L2 命中；重试省 **~450 µs** |
| **3. 砍掉无用 PHR 前缀软码片与冗余去旋转** | `phy_hrp`：[`cir_estimator.cc`](../../lib/phy/hrp/rx/channel/cir_estimator.cc)、[`cir_estimator.h`](../../lib/phy/hrp/rx/channel/cir_estimator.h)、[`softchip_filter.cc`](../../lib/phy/hrp/rx/channel/softchip_filter.cc)、[`frame_decoder.cc`](../../lib/phy/hrp/rx/fec/frame_decoder.cc) | 将前缀软码片与后 SFD 去旋转预算从 `SFD + PHR`（~14,816 chips）收缩为 **SFD-only**（~4,080 chips） | 前缀 CMF FIR 削减 **~72%**（省 ~35–45 µs），后 SFD 去旋转削减 **~70%** |

---

## 1. 模块一：`TransposedResampler` 无状态按区间重采样（`dsp` 域）

### 1.1 问题描述
[`RxBurstProcessor::process()`](../../lib/runtime/rx/rx_burst_processor.cc#L75-L76) 每次无条件调用 `resample_sc16_window()` 将整窗 `460k` SC16 一次性重采样为 `623k` CF32（`4.98 MB`）：
1. 写完 `work_` 时窗口头部早已被逐出 1.25 MB L2 Cache，后续 Timing/CFO/SFD/CIR/Payload 全部从 L3/DRAM 冷读；
2. 空窗/干扰窗（Timing 失败）、`--stop-after-sfd`/`--stop-after-cir` 模式、短包（16 B 载荷）以及整窗末尾的 post-guard 冗余区间均白付了整窗重采样算力。

### 1.2 数学原理（无状态宏块独立性与逐位等价性）
在 [`uwb_resampler_transposed.cc`](../../lib/dsp/uwb_resampler_transposed.cc#L209-L231) 中，多相重采样（插值 $L=65$、抽取 $M=48$、每相抽头数 $H=\lceil T/L \rceil$）对任意输出下标 $o \in [0, L_{\text{out}})$ 的定义是**纯无状态闭式卷积**：
$$
\text{mb} = \lfloor o / L \rfloor, \quad j = o \bmod L, \quad \text{arm}_j = (j M) \bmod L, \quad w_j = \lfloor j M / L \rfloor
$$
$$
y[o] = \sum_{k=0}^{H-1} h_{\text{rev}}[\text{arm}_j, k] \cdot x_{\text{pad}}\!\big(\text{mb}\cdot M - (H - 1) + w_j + k\big)
$$
其中 $x_{\text{pad}}(i)$ 在 $i \notin [0, N_{\text{in}})$ 时为 $0$。

**核心推论**：
- 第 $\text{mb}$ 个宏块（输出区间 $[\text{mb}\cdot L,\; (\text{mb}+1)\cdot L)$）仅依赖输入区间 $[\text{mb}\cdot M - (H-1),\; (\text{mb}+1)\cdot M - 1]$，与前置宏块**零状态耦合**；
- 因此，对任意请求输出区间 $[o_{\text{lo}}, o_{\text{hi}}) \subseteq [0, L_{\text{out}})$，按 SIMD 组宽 $G$（AVX2 $G=4$、AVX-512 $G=8$）向宏块边界对齐后，直接调用现有 `avx2_group(in, ninput, mb, out)` / `avx512` 核 / `scalar_macroblock` / `scalar_output` 写入 `out[o]`，其产出结果在每个下标 $o \in [o_{\text{lo}}, o_{\text{hi}})$ 上与 `process_window_sc16()` **100% 逐位一致**（含窗口首尾零填充边界）。

### 1.3 修改设计
1. **`TransposedResampler<Interp, Decim>` 新增 `process_range_sc16`**：
   - 签名：
     ```cpp
     size_t process_range_sc16(const sc16* in, size_t ninput, float scale,
                               std::complex<float>* out, size_t max_out,
                               size_t out_begin, size_t out_end);
     ```
   - 逻辑：
     - 令 `lout = std::min(expected_output_length(ninput, T_), max_out)`，将 `[out_begin, out_end)` 夹紧到 `[0, lout]`；若 `out_begin >= out_end` 返回 `0`。
     - 完整宏块范围：`mb_lo = (out_begin + Interp - 1) / Interp`、`mb_hi = out_end / Interp`（当 `out_begin / Interp == (out_end - 1) / Interp` 时直接逐点 `scalar_output`）。
     - 头部残块 `[out_begin, std::min(out_end, mb_lo * Interp))`：调用 `scalar_output(in, ninput, o, out)`。
     - 中间完整宏块 `[mb_lo, mb_hi)`：
       - `Kernel::Avx512`：在 [`uwb_resampler_transposed_avx512.cc`](../../lib/dsp/uwb_resampler_transposed_avx512.cc) 为 `transposed_process_window` 增加 `size_t mb_start` 参数（或新增 `transposed_process_range(..., size_t mb_start, size_t mb_count, ...)`），按 8 宏块成组处理；
       - `Kernel::Avx2`：直接循环 `avx2_group(in, ninput, mb, out)`（步长 4 宏块）；
       - 余下不足 $G$ 个完整宏块调用 `scalar_macroblock(in, ninput, mb, out)`。
     - 尾部残块 `[mb_hi * Interp, out_end)`：调用 `scalar_output(in, ninput, o, out)`。
   - `process_window_sc16(...)` 直接复用 `process_range_sc16(in, ninput, scale, out, max_out, 0, lout)`，避免代码重复。
2. **`RationalResamplerCore<Interp, Decim>` 透传接口**：
   - 在 [`rational_resampler.h`](../../include/openuwb/dsp/rational_resampler.h) 中增加 `process_range_sc16(...)` 成员方法，当处于 `transposed_` 模式时直接转发至 `transposed_->process_range_sc16(...)`（若非 transposed 核则退回整窗或报错，确保接口契约清晰）。

### 1.4 预期改动文件
- [`include/openuwb/dsp/resampler_transposed.h`](../../include/openuwb/dsp/resampler_transposed.h)
- [`lib/dsp/uwb_resampler_transposed.cc`](../../lib/dsp/uwb_resampler_transposed.cc)
- [`lib/dsp/uwb_resampler_transposed_avx512.cc`](../../lib/dsp/uwb_resampler_transposed_avx512.cc)
- [`include/openuwb/dsp/rational_resampler.h`](../../include/openuwb/dsp/rational_resampler.h)

---

## 2. 模块二：On-Demand 分段重采样流水线与 `--cir auto` 续跑（`phy_hrp` + `runtime` 域）

### 2.1 问题描述
1. `RxBurstProcessor::process()` 在调用 `demodulate_burst()` 之前一次性重采样全部 `count` 个原生样点，无法根据 Timing ROI、早退标志（`stop_after_sfd`/`stop_after_cir`）或解码出的 `phr.psdu_length` 跳过无效区间。
2. 当 `--cir auto` 触发 [`should_retry_full_cir()`](../../include/openuwb/runtime/rx/rx_burst_processor.h#L54-L61) 时，[`rx_burst_processor.cc:142-147`](../../lib/runtime/rx/rx_burst_processor.cc#L142-L147) 从头再次调用 `demodulate_burst()`，白白重跑一模一样的 Timing、两轮 ML CFO、两轮 SFD 与 CIR 估计。

### 2.2 架构与数学边界设计

#### (1) 严格遵守层依赖的零分配回调（`phy_hrp` 绝不依赖 `dsp` / `runtime`）
在 [`include/openuwb/phy/hrp/rx/demodulator.h`](../../include/openuwb/phy/hrp/rx/demodulator.h) 中定义轻量 POD 结构（无 `std::function`、零堆分配）：
```cpp
struct WorkSampleProvider {
    void (*ensure_range)(void* ctx, size_t lo, size_t hi) = nullptr;
    void* ctx = nullptr;
    void ensure(size_t lo, size_t hi) const noexcept {
        if (ensure_range && hi > lo)
            ensure_range(ctx, lo, hi);
    }
};
```
`demodulate_burst(...)` 末尾增加默认参数 `const WorkSampleProvider* provider = nullptr`（既有调用方 100% 源码兼容、零开销）。

#### (2) 各阶段精确物化区间（按需拉取，保证不越界且与整窗重采样逐位一致）
设窗口总长度为 `n`，在 `demodulate_burst()` / `demodulator_plan.cc` 中于读取 `rx` 前精确调用 `provider->ensure(lo, hi)`：
1. **Stage 1 Timing 前**：调用 `resolve_timing_roi(n, profile, rel_seed)`（或按同一 ROI 边界公式）计算 `[roi_lo, roi_hi + preamble_span + L + margin]`。
   - 若 `TimingFailed`，直接返回——**整段 SFD/PHR/Payload/post-guard 永不重采样**。
2. **Stage 2/3 CFO & SFD 前**：
   - 采样 SYNC 前确保 `[preamble_lo, preamble_hi + L + 8]`；
   - 在 [`ensure_derotated_range()`](../../lib/phy/hrp/rx/demodulator_plan.cc#L68-L122) 内部去旋转 `[req_lo, req_hi)` 之前调用 `provider->ensure(req_lo, req_hi)`（自动覆盖常规 SFD、宽窗 SFD 救援及 1024 对齐边界）。
   - 若 `SfdFailed` 或 `stop_after_sfd`，直接返回。
3. **Stage 4 CIR + SFD 前缀 + PHR 前**：
   - CIR 窗口：`[preamble_start - pre - 8, preamble_start + full_reps * ceil(period) + L + tap_count + 8]`；
   - PHR 窗口：已知 `sfd_end_chip`，PHR 仅占 $21 \times 512 \times 2 \approx 21,504$ 样点，确保 `[phr_lo, phr_hi + tap_count + 64]`。
   - 若 `stop_after_cir` 或 `PhrFailed`，直接返回——**Payload 永不重采样**。
4. **Stage 5 Payload 前**：
   - 此时已解出精确 `res.phr.psdu_length`，按实际符号数计算 `[payload_lo, payload_hi]`（16 B 约 20k 样点，127 B 约 160k 样点），调用 `provider->ensure(payload_lo, payload_hi)`。
   - **Cache 局部性红利**：刚物化完的 Payload 约 `1.26 MB` 恰好热驻留于单核 L2 Cache，紧接着立刻被 `correlate_bpm_field()` 消费，彻底避免整窗写完被逐出 L2。

#### (3) `RxBurstProcessor` 区间覆盖表（零分配、防重复重采样、SIC 保持整窗）
在 [`RxBurstProcessor`](../../lib/runtime/rx/rx_burst_processor.cc) 中：
- **`sic_prepared_ == true`**：保持现有整窗 `resample_sc16_window()`（SIC 需整窗/全 ROI 干扰搜索，不受影响）。
- **`sic_prepared_ == false`**：
  - 维护小型固定容量不重叠已物化区间表（例如 `std::array<SampleRange, 8> covered_` + `size_t covered_count_ = 0`，零堆分配）。
  - 每次 `ensure_range(lo, hi)`：
    1. 将 `[lo, hi)` 夹紧至 `[0, expected)`，并向外对齐到宏块组边界（`align = 4 * 65 = 260`，AVX-512 时 `8 * 65 = 520`），避免反复碎步调用标量尾；
    2. 减去 `covered_` 中已覆盖的子区间，**只对真正未覆盖的差集区间**调用 `rs_.process_range_sc16(iq, count, 1.f/32768, work_.data(), expected, gap_lo, gap_hi)`；
    3. 合并相邻/重叠区间写回 `covered_`；若请求覆盖超过 8 段则保守合并最邻近两段，确保永不溢出。
  - **计时口径**：在 `WorkSampleProvider` 上下文中累计实际重采样耗时 `resample_ns`，令 `out.resample_end = t_start + resample_ns`、`out.sic_end = out.resample_end`，保持既有控制台/基准的 `resample_us` 与 `demod_us` 口径清晰不混淆。

#### (4) `--cir auto` 重试零前缀重算（`demodulate_burst_from_cir`）
在 [`demodulator.h`](../../include/openuwb/phy/hrp/rx/demodulator.h) 与 [`burst_demodulator.cc`](../../lib/phy/hrp/rx/burst_demodulator.cc) 中新增入口：
```cpp
DemodResult demodulate_burst_from_cir(
    const std::complex<float>* rx,
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    int64_t window_start,
    const DemodResult& prior,
    DemodWorkspace& workspace,
    DemodDiagnostics* diag = nullptr,
    const WorkSampleProvider* provider = nullptr);
```
- **前提检查**：若 `!prior.timing.ok || !prior.cfo.ok || !prior.sfd.ok || !prior.cir.ok` 则 fail-closed 返回失败。
- **执行逻辑**：直接复用 `prior` 中已算好的 `timing` / `cfo` / `sfd` / `cir`（将坐标还原为窗口相对坐标，或由 `RxBurstProcessor` 传 `window_start = 0`），重置 `workspace.bpm_phr` / `workspace.softchip` 并直接执行 Stage 4（`run_prefix_cir_ns_sfd_and_phr`）与 Stage 5（`try_decode_payload_field`）。
- **注意事项**：确认 `workspace.derotated` 中 SFD 前缀区间在首次 `Bypass` 运行时已去旋转且未被覆盖（同 `cfo_hz`），若 `prior` 未覆盖则按需补旋一次；`RxBurstProcessor::process()` 在 `out.retried` 时直接调 `demodulate_burst_from_cir()`（此时 `work_` 已有物化记录，也不再重采样）。

### 2.3 预期改动文件
- [`include/openuwb/phy/hrp/rx/demodulator.h`](../../include/openuwb/phy/hrp/rx/demodulator.h)
- [`lib/phy/hrp/rx/burst_demodulator.cc`](../../lib/phy/hrp/rx/burst_demodulator.cc)
- [`lib/phy/hrp/rx/demodulator_internal.h`](../../lib/phy/hrp/rx/demodulator_internal.h) & [`lib/phy/hrp/rx/demodulator_plan.cc`](../../lib/phy/hrp/rx/demodulator_plan.cc)
- [`lib/runtime/rx/rx_burst_processor.cc`](../../lib/runtime/rx/rx_burst_processor.cc)

---

## 3. 模块三：收缩无用 PHR 前缀软码片与冗余去旋转（`phy_hrp` 域）

### 3.1 问题描述
经代码审计：
1. [`decode_phr_field()`](../../lib/phy/hrp/rx/fec/frame_decoder.cc#L43-L171) 与 [`decode_payload_field()`](../../lib/phy/hrp/rx/fec/frame_decoder.cc#L198) **已完全改为直接读原始 `rx` 做融合 CFO+SFO 相关**，均不读取 `workspace.soft_chips`（[`secded.cc:522`](../../lib/phy/hrp/rx/fec/secded.cc#L522) 直接 `(void)soft_chips;`）。
2. 当前唯一消费 `workspace.soft_chips` 的生产阶段是 [`locate_nonstandard_sfd()`](../../lib/phy/hrp/rx/sync/sfd_locator.cc#L804-L949)，它仅读取 `k ∈ [expected - 8, expected + 8 + sfd_len)`（对 `4z2` 即 **`4,080` chips**）。
3. 然而 `phr_prefix_chip_budget(profile)` 仍把整段 PHR（$21 \times 512 = 10,752$ chips）算进预算，导致：
   - [`filter_softchips_from_cir()`](../../lib/phy/hrp/rx/channel/softchip_filter.cc#L76) 白跑了 `10,752` 个码片的 38-tap CMF FIR（~82 万次复数 MAC，占整个前缀 FIR 的 **72%**）；
   - [`compute_post_sfd_prefix_bounds()`](../../lib/phy/hrp/rx/channel/cir_estimator.cc#L89-L128) 白白把 `10,752 × 2 = 21,504` 个 PHR 样点去旋转写入 `workspace.derotated`（占后 SFD 去旋转的 **~70%**）。

### 3.2 数学原理（100% 逐位等价）
- `locate_nonstandard_sfd()` 的合法搜索区间为：
  $$k \in [\text{expected} - 8,\; \text{expected} + 8], \quad \text{expected} = N_{\text{sync}} \cdot 508$$
  所访问的最大码片下标严格为 $\text{expected} + 8 + L_{\text{sfd}} - 1$（其中 $L_{\text{sfd}} = |\text{sfd\_seq}| \cdot 508$）。
- 因此，令前缀软码片预算为：
  $$B_{\text{sfd}} = N_{\text{sync}} \cdot 508 + L_{\text{sfd}} + 16$$
  1. `locate_nonstandard_sfd()` 读到的全部 `[expected - 8, expected + 8 + L_sfd)` 软码片仅差一个全局归一化常数 `1 / max|real|`，而 `locate_nonstandard_sfd()` 使用**归一化相关** $\frac{|\text{corr}|}{\|\text{spread}\| \cdot \|\text{seg}\|}$，对全局常数严格不变，故 `sfd_start_chip`、`sfd_end_chip`、`polarity`、`metric` **100% 逐位一致**；
  2. `phr_start = ns_sfd.sfd_end_chip + 1 <= expected + 8 + L_sfd < B_sfd`，既有边界检查 `phr_start <= prefix_soft_chips.size()` 自然满足（同时 `decode_phr_field` / `decode_payload_field` 对 `rx` 长度的越界检查已在 `correlate_bpm_field` 内部严格执行）；
  3. 完整保留 `locate_sfd()`、`locate_nonstandard_sfd()` 与 `stage_cfo_rotation_passes`（`Always=2 / Auto=1`）语义，**不破坏任何已有单测契约**。

### 3.3 修改设计
1. 在 [`cir_estimator.h`](../../lib/phy/hrp/rx/channel/cir_estimator.h) / [`cir_estimator.cc`](../../lib/phy/hrp/rx/channel/cir_estimator.cc) 中：
   - 新增/收敛 `sfd_prefix_chip_budget(const DemodConfig& profile)`：`sync_repetitions * kHrpChipsPerSymbol + sfd_symbols * kHrpChipsPerSymbol + 16`（根据 `profile.frame.sfd_mode` 确定 `sfd_symbols`：standard/4z2=8, 4z4=16, 4z8=64 等，复用现有 SFD 长度辅助函数）。
   - `compute_post_sfd_prefix_bounds()` 与 `run_prefix_cir_ns_sfd_and_phr()` 使用 `sfd_prefix_chip_budget(profile)` 替代原含 PHR 的 `phr_prefix_chip_budget(profile)`。
2. 保留 `filter_softchips_from_cir()` 的 `sfo_active`（大 SFO 分数网格 32-SYNC 相位对齐）分支不动，确保大 SFO 单测零风险。

### 3.4 预期改动文件
- [`lib/phy/hrp/rx/channel/cir_estimator.h`](../../lib/phy/hrp/rx/channel/cir_estimator.h) & [`lib/phy/hrp/rx/channel/cir_estimator.cc`](../../lib/phy/hrp/rx/channel/cir_estimator.cc)
- [`lib/phy/hrp/rx/burst_demodulator.cc`](../../lib/phy/hrp/rx/burst_demodulator.cc)

---

## 4. 给 Codex 的硬性约束与验收清单

### 硬性约束（必须遵守）
1. **单向层边界**：`phy_hrp` 绝不 `#include` 任何 `dsp` 重采样头或 `runtime` 头，仅通过 `WorkSampleProvider` POD 回调解耦；`python3 tools/check_layer_boundaries.py` 必须通过。
2. **SIMD 与跨预设一致性**：`TransposedResampler::process_range_sc16` 必须覆盖 `AVX2`、`AVX512`（`release-avx512` 编译通过）和 `SCALAR`（`debug-scalar` 测试通过）三条路径；禁止 `-march=native`。
3. **热路径零堆分配**：`RxBurstProcessor` 的区间表与 `WorkSampleProvider` 全栈/定长数组实现，不引入 `std::function` 或每包 `std::vector` 分配。
4. **测试增量（Test Architecture v2，合入现有域测试二进制，不放宽任何既有容差）**：
   - **DSP 域**（[`tests/unit/dsp/qa_uwb_resampler_transposed.cc`](../../tests/unit/dsp/qa_uwb_resampler_transposed.cc)）：新增单测验证 `process_range_sc16` 对任意未对齐/跨宏块/首尾边界/多段拼接区间与 `process_window_sc16` **逐位一致（`memcmp == 0`）**。
   - **Runtime/PHY 域**（[`tests/unit/runtime/qa_uwb_fullpacket_fast_rx.cc`](../../tests/unit/runtime/qa_uwb_fullpacket_fast_rx.cc) 或 [`tests/unit/phy/qa_uwb_demod_core_cir_pipeline.cc`](../../tests/unit/phy/qa_uwb_demod_core_cir_pipeline.cc)）：
     1. 验证 On-Demand `RxBurstProcessor` 与整窗重采样在完整包（16 B / 127 B）、`stop_after_sfd`、`stop_after_cir` 及空窗上解码结果（`status`/`timing`/`cfo`/`sfd`/`cir`/`phr`/`payload.bytes`）**完全一致**，且空窗与 `stop_after_sfd` 实际物化样点数严格小于整窗长度；
     2. 验证 `--cir auto` 触发 `demodulate_burst_from_cir()` 重试时 `stage_timing_us == 0` / 不重复执行同步与 CIR，且最终解码结果与完整重试一致。

### 验收命令（均须加 `env -u LD_LIBRARY_PATH`）
```sh
# 1. 层边界门禁
python3 tools/check_layer_boundaries.py

# 2. 日常 AVX2 快闭环（全量 tier:unit）
env -u LD_LIBRARY_PATH cmake --preset dev
env -u LD_LIBRARY_PATH cmake --build --preset dev -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev -L "tier:unit" --output-on-failure -j

# 3. 标量一致性回归（DSP + PHY + Runtime）
env -u LD_LIBRARY_PATH cmake --preset debug-scalar
env -u LD_LIBRARY_PATH cmake --build --preset debug-scalar --target openuwb_test_dsp openuwb_test_phy openuwb_test_runtime -j
env -u LD_LIBRARY_PATH ctest --test-dir build/debug-scalar -L "domain:dsp|domain:phy|domain:runtime" -LE "tier:mc" --output-on-failure -j

# 4. AVX-512 编译门禁（因改动了 uwb_resampler_transposed_avx512.cc）
env -u LD_LIBRARY_PATH cmake --preset release-avx512
env -u LD_LIBRARY_PATH cmake --build --preset release-avx512 --target openuwb_dsp -j
```
