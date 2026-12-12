# OpenCode 执行方案：`RX_PLANNED_GAP` 默认关闭与 `SUMMARY` 信号 SNR 统计

- **日期**：2026-12-12
- **基线提交**：`ea4c990`（`main`）
- **适用范围**：`openuwb_phy_hrp`、`openuwb_runtime_rx`、`openuwb_rx` CLI/Console、单元与集成测试
- **约束红线**（严格遵守仓库根目录 `AGENTS.md`）：
  1. 严格保持单向依赖：`support → dsp → phy_hrp → {sic,sensing}`，`runtime → phy_hrp + sic + sensing + radio`，只有 `openuwb_radio` 链接 UHD。
  2. 不改变任何解调算法决策、不改变既有逐位一致性、不放宽既有 QA 容差。
  3. 保持 `stdout` 控制台协议向后兼容：不改名、不删除、不重排既有字段，所有新增字段按 `key=value` 追加；`--sic off` 默认零堆分配语义不被破坏。
  4. 按 Test Architecture v2 将新单测合入既有域测试二进制（`openuwb_test_phy`），不新建孤立单文件测试目标；`tier:unit` 单 suite Release `< 1s`。

---

## 一、任务目标总览

1. **任务 1（关闭 `RX_PLANNED_GAP` 控制台日志）**：
   - 清理 [continuous_rx_engine.cc](../../lib/runtime/rx/continuous_rx_engine.cc) 中临时注释掉的 `RX_PLANNED_GAP` 日志代码，正式关闭 planned gap 的逐条 `stdout` 输出（**不新增配置项或 CLI 开关**）。
   - 关闭日志输出后，`TIMED_PLAN` 中的 `planned_gaps` 计数与非预期 `RX_GAP` 输出均保持不变。
2. **任务 2（每包信号 SNR 计算与 `SUMMARY` 统计）**：
   - 在 PHY 解调结果 `DemodResult` 中新增包级工作域信号 SNR 字段（`snr_db`、`snr_valid`），在 `demodulate_burst()` 中只读计算，零额外堆分配，单包开销 `< 2 µs`。
   - 在 `ConsoleReporter` 中聚合每批次与全局 SNR 统计，在 `SUMMARY` / `SUMMARY_PARTIAL` 输出 `snr_mean`、`snr_min`、`snr_max`（单位 dB），并在 `PACKET` 行追加 `snr_db`、`FINAL` 行追加全局 `snr_mean`。

---

## 二、任务 1 详细设计：正式关闭 `RX_PLANNED_GAP` 日志

### 2.1 Runtime 层
- **[lib/runtime/rx/continuous_rx_engine.cc](../../lib/runtime/rx/continuous_rx_engine.cc)**（第 729–739 行）：
  - 删除临时注释掉的 `RX_PLANNED_GAP` 代码块，保留简洁实现：
    ```cpp
    if (!planned) {
        ++stats_.gaps;
        sink.info("RX_GAP sample=" + std::to_string(meta.start_sample_abs) +
                  " error_code=" + std::to_string(meta.error_code) +
                  " gap_samples=" + std::to_string(meta.gap_samples));
    }
    ```
  - 不新增 `ContinuousRxConfig` 字段，也不新增 CLI 参数；`TIMED_PLAN` 中的 `planned_gaps` 统计逻辑保持不变。

### 2.2 测试与注释清理
- **[tools/rx/qa_live_dw3000_console.py](../../tools/rx/qa_live_dw3000_console.py)**（第 134–136 行）：
  - 保留现有断言：`planned_gaps >= 1`、`RX_PLANNED_GAP` 不出现、`RX_GAP` 不出现。
  - 将注释从 `RX_PLANNED_GAP logging is temporarily disabled` 更新为 `RX_PLANNED_GAP logging is disabled by default (planned gaps are accounted in TIMED_PLAN)`。

---

## 三、任务 2 详细设计：包级信号 SNR 与 `SUMMARY` 统计

### 3.1 SNR 数学定义与边界规则

#### 1. 字段定义（[include/openuwb/phy/hrp/rx/demod_result.h](../../include/openuwb/phy/hrp/rx/demod_result.h)）
在 `DemodResult` 中新增：
```cpp
// Per-packet estimated work-domain (post-resampler passband) signal SNR in dB.
// Pure diagnostic output; never feeds back into demodulation decisions.
float snr_db = std::numeric_limits<float>::quiet_NaN();
bool snr_valid = false;
```
（需包含 `<limits>`。）

#### 2. 主估计路径：时域前导功率 vs 前导前静默区噪声功率
- **适用时机**：在 [lib/phy/hrp/rx/burst_demodulator.cc](../../lib/phy/hrp/rx/burst_demodulator.cc) 中，Stage 1 Timing 成功（`res.timing.ok == true`）并得到窗口内相对前导起点 `p0 = res.timing.preamble_start_sample` 之后（建议在 `anchor_and_verify_final_sfd` 完成后或 `finalize_demod_result` 之前，此时 `res.timing.preamble_start_sample` 为最终精化后的相对起点，且若执行了 CIR 估计则 `res.cir` 也已就绪）。
- **必须兼容按需重采样（`WorkSampleProvider`）**：
  - 访问 `rx[lo..hi)` 前必须先调用 `if (provider) provider->ensure(lo, hi);`，严禁越界或读取未 materialize 区域。
- **窗口选取（单位：work-domain 998.4 MS/s 样点）**：
  - 保护间隔：`kNoiseGuard = 64` 样点（避开前导前沿滤波器瞬态与定时抖动）。
  - 噪声窗：`noise_hi = (p0 > kNoiseGuard) ? (p0 - kNoiseGuard) : 0`，`noise_len = std::min<size_t>(noise_hi, 2048)`，`noise_lo = noise_hi - noise_len`。
    - 要求 `noise_len >= 256`（在 `locked` 模式 `locked_pre_guard = 8192` native ≈ `11093` work samples、`acquire` 模式 `pre_guard = 36864` native 下均完全满足；仅取 `2048` 样点可避免在按需重采样下多拉取过多 tile）。
  - 信号+噪声窗：从 `sig_lo = p0` 开始，取前导 SYNC 段 `sig_len = std::min<size_t>(n - sig_lo, 16 * 992)`（最多 16 个 SYNC 符号 = `15872` 样点；若 `res.timing.measured_period > 0`，也可用 `std::min<size_t>(n - sig_lo, 16 * size_t(std::llround(res.timing.measured_period)))`，并要求 `sig_len >= 992`）。
- **功率计算（复用现有 SIMD 内核）**：
  - 使用 `openuwb::dsp::sample_power_sum(rx + lo, len)` 计算：
    $$P_n = \frac{1}{N_{\text{noise}}} \sum_{i=\text{noise\_lo}}^{\text{noise\_hi}-1} |x[i]|^2, \qquad P_{\text{tot}} = \frac{1}{N_{\text{sig}}} \sum_{i=\text{sig\_lo}}^{\text{sig\_hi}-1} |x[i]|^2$$
  - 若 `std::isfinite(P_n) && std::isfinite(P_tot) && P_n > 0.0f && P_tot > P_n`：
    $$\text{snr\_db} = 10 \log_{10}\!\left(\frac{P_{\text{tot}} - P_n}{P_n}\right), \quad \text{snr\_valid} = \text{true}$$
- **性能预算**：`sample_power_sum` 在 AVX2 下处理 `2048 + 15872 = 17920` 个 `cf32` 约 **1 µs**，零堆分配。

#### 3. 低 SNR 回退路径（CIR 推导 SNR）
- **触发条件**：仅当主路径因低 SNR 导致 `P_tot <= P_n`（或前导前静默区不足 `256` 样点），且 `res.cir.ok && !res.cir.cir_raw_taps.empty() && res.cir.valid_repetitions > 0` 时启用。
- **计算公式**：
  - 对 `cir_raw_taps[0..K)` 求各 tap 功率 `p[q] = std::norm(tap[q])`。
  - 取安静区噪声基底 $\sigma^2_{\text{cir}}$：与 [cir_estimator.cc](../../lib/phy/hrp/rx/channel/cir_estimator.cc#L533) 一致（若 `pre_end = min({peak_tap, pre_samples, K}) >= 6`，取前 `pre_end - 2` 个 taps 均值；否则取最弱 `max(4, K/4)` 个 taps 均值）。
  - 计算有效多径总能量 $E_h = \sum_{q=0}^{K-1} \max(p[q] - \sigma^2_{\text{cir}}, 0)$（或仅累加 `p[q] >= 4 * sigma^2_cir` 的有效 taps 以防噪声偏置；若全低于阈值则至少包含 `peak_tap`）。
  - 取单 SYNC 符号长度 $L_{\text{sym}} = (\text{measured\_period} > 0) ? \text{measured\_period} : 992.0$，相干平均符号数 $M = \text{res.cir.valid\_repetitions}$。
  - 若 $\sigma^2_{\text{cir}} > 0$ 且 $E_h > 0$：
    $$\text{SNR}_{\text{work}} = \frac{E_h}{M \cdot L_{\text{sym}} \cdot \sigma^2_{\text{cir}}}, \qquad \text{snr\_db} = 10 \log_{10}(\text{SNR}_{\text{work}}), \quad \text{snr\_valid} = \text{true}$$
- **兜底**：若主路径与回退路径均无法得出有限值，则保持 `snr_valid = false`、`snr_db = NaN`，不抛异常、不影响解调状态。
- **注意**：`demodulate_burst_from_cir()`（`--cir auto` 重试路径）中，若 `prior.snr_valid` 尚未有效，也可以在 CIR 完成后补算一次。

### 3.2 `ConsoleReporter` 统计与输出协议（[apps/openuwb_rx/console_reporter.h](../../apps/openuwb_rx/console_reporter.h)）

#### 1. 数据成员
在 `ConsoleReporter` 中新增：
```cpp
std::vector<float> batch_snr;
double total_snr_sum = 0.0;
uint64_t total_snr_count = 0;
```

#### 2. 统计口径（仅纳入有效通过包 `good`）
- 在 `ConsoleReporter::result()` 中：
  - **采样入桶条件**：`if (good && r && r->snr_valid && std::isfinite(r->snr_db))`：
    ```cpp
    batch_snr.push_back(r->snr_db);
    total_snr_sum += static_cast<double>(r->snr_db);
    ++total_snr_count;
    ```
  - **理由**：仅统计 `good`（FCS + CRC 通过的真实目标包）可避免将虚警、噪声触发或非目标干扰包的假 SNR 混入 `SUMMARY` 均值；同时单包 `PACKET` 行仍照实输出该包的 `snr_db`（无效时输出 `nan`），便于定位失败包是否由低 SNR 导致。

#### 3. 输出字段与位置（严格追加，保持既有字段顺序不变）
1. **`SUMMARY` 与 `SUMMARY_PARTIAL`（`batch_locked()`）**：
   - 在 `demod_p95=...`（以及 `if (sic_enabled)` 的 `sic_p95=...`）之后、`batch_fail` 循环之前追加：
     - 当 `!batch_snr.empty()` 时，计算均值 `snr_mean`、最小值 `snr_min`、最大值 `snr_max`（1 位小数，单位 dB）：
       ```cpp
       s << std::fixed << std::setprecision(1)
         << " snr_mean=" << snr_mean
         << " snr_min=" << snr_min
         << " snr_max=" << snr_max;
       ```
     - 当 `batch_snr.empty()` 时（例如整批全失败或全丢包）：
       ```cpp
       s << " snr_mean=nan snr_min=nan snr_max=nan";
       ```
   - 在 `batch_locked()` 末尾清空 `batch_snr.clear();`。
2. **`PACKET` 行（`result()`）**：
   - 在 `if (r)` 块内的 `cirmetric=...` 之后（或 `psdu=` 之前）追加：
     ```cpp
     if (r->snr_valid && std::isfinite(r->snr_db))
         s << std::fixed << std::setprecision(1) << " snr_db=" << r->snr_db;
     else
         s << " snr_db=nan";
     ```
     （注意：`setprecision` 变更后确保不影响后续 `psdu=`/`cost` 的格式；`s << std::fixed << std::setprecision(4)` 等现有格式设置不要被破坏。）
3. **`FINAL` 行（`finish()`）**：
   - 在 `fcs_ok=...` 之后追加：
     ```cpp
     if (total_snr_count > 0)
         s << std::fixed << std::setprecision(1)
           << " snr_mean=" << (total_snr_sum / static_cast<double>(total_snr_count));
     else
         s << " snr_mean=nan";
     ```

### 3.3 文档与下游脚本兼容性核对
- 检查 [tools/rx/autocorr_suspend_ab.py](../../tools/rx/autocorr_suspend_ab.py) 与 [tools/rx/low_snr_eval/ab.py](../../tools/rx/low_snr_eval/ab.py)：
  - 确认解析 `SUMMARY` 时遇到 `snr_mean=nan` 或浮点 `snr_mean=14.2` 不会抛异常（如按 `key=value` 忽略未知键或安全解析 float）。如有需要同步做防御性兼容，但不要破坏现有输出 schema。
- 更新 [tools/rx/README.md](../../tools/rx/README.md) 中的 `SUMMARY` 示例与字段说明。

---

## 四、实施步骤清单

1. **Step 1（任务 1：正式关闭 `RX_PLANNED_GAP` 日志）**
   - 清理 `lib/runtime/rx/continuous_rx_engine.cc` 中的临时注释代码块，并更新 `tools/rx/qa_live_dw3000_console.py` 对应注释。
2. **Step 2（任务 2：PHY 包级 SNR 估算）**
   - 修改 `demod_result.h`，在 `lib/phy/hrp/rx/` 新增独立的纯函数 helper（如 `estimate_packet_snr_db(...)`，放 `.cc` 实现不写重逻辑进公共头文件），在 `burst_demodulator.cc` 中调用（处理 `WorkSampleProvider::ensure` 与 CIR 低 SNR 回退）。
3. **Step 3（任务 2：`ConsoleReporter` 聚合与输出）**
   - 修改 `console_reporter.h`，补齐 `PACKET`、`SUMMARY`/`SUMMARY_PARTIAL`、`FINAL` 中的 SNR 字段。
4. **Step 4（单元测试与集成测试）**
   - **PHY 单元测**（合入 `tests/unit/phy/` 既有 suite，属于 `openuwb_test_phy` / `tier:unit`）：
     1. 合成 AWGN 测试帧（如 `snr_db = 0.0, 10.0, 20.0`），验证 `DemodResult::snr_valid == true` 且 `res.snr_db` 落在预期容差内（注意区分测试帧的带内 SNR 与 work-domain 998.4 MHz 宽带 SNR 约 3 dB 换算关系，校验单调性与定量精度在 ±1.5 dB 内）。
     2. 验证极低 SNR（触发 CIR 回退）及无前导前静默区边界（`p0 < 320`）不会越界、不产生崩溃或错误解码。
     3. 验证使用 `WorkSampleProvider` 按需重采样路径时同样能正确估算 SNR。
   - **集成/控制台测试**：
     1. 更新 [tools/rx/qa_live_dw3000_console.py](../../tools/rx/qa_live_dw3000_console.py)：保留 timed 模式无 `RX_PLANNED_GAP` 且 `planned_gaps >= 1` 的断言（更新注释），并验证 `SUMMARY`/`SUMMARY_PARTIAL`/`FINAL` 包含合法 `snr_mean`/`snr_min`/`snr_max` 字段（全失败批次输出 `nan`，成功批次输出有限数值）。
     2. 在 [tests/integration/qa_rx_1250_replay.py](../../tests/integration/qa_rx_1250_replay.py) 增加对 `SUMMARY`/`FINAL` 中 `snr_mean` 存在的断言（不硬编码苛刻数值，校验有限且在合理范围如 `[-20, 60]` dB）。

---

## 五、构建与验证门禁

执行完改动后，必须运行以下命令确认全部通过：

```sh
# 1. 构建 dev 预设
env -u LD_LIBRARY_PATH cmake --preset dev
env -u LD_LIBRARY_PATH cmake --build --preset dev -j

# 2. 受影响域单元测试（tier:unit，确定性且单 suite < 1s）
env -u LD_LIBRARY_PATH ctest --test-dir build/dev -L "tier:unit" -L "domain:phy|domain:runtime" --output-on-failure -j

# 3. 控制台协议与 1250 MS/s 回放集成测试
env -u LD_LIBRARY_PATH ctest --test-dir build/dev -R "qa_live_dw3000_console|rx_1250_replay" --output-on-failure

# 4. PR 门禁（unit + integration，排除需要硬件的 tier:device）
env -u LD_LIBRARY_PATH ctest --preset pr --output-on-failure
```

### 验收标准
- [ ] timed 模式下不输出 `RX_PLANNED_GAP`（清理临时注释，不引入新配置开关），`TIMED_PLAN` 中 `planned_gaps` 计数与非预期 `RX_GAP` 正常。
- [ ] `SUMMARY` / `SUMMARY_PARTIAL` 输出 `snr_mean`、`snr_min`、`snr_max`，`PACKET` 输出 `snr_db`，`FINAL` 输出全局 `snr_mean`；无有效样本时输出 `nan` 而非 `0.0`。
- [ ] PHY 合成 AWGN 单测通过，SNR 估计值与理论值吻合且单调；`WorkSampleProvider` 路径无越界/未初始化读。
- [ ] 既有 `qa_live_dw3000_console`、`rx_1250_replay` 及 `ctest --preset pr` 全部通过，无回归。
