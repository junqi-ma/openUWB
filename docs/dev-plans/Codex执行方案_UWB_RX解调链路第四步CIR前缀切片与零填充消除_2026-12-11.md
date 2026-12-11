# Codex 执行方案：UWB RX 解调链路第四步 CIR 前缀切片与零填充消除（2026-12-11）

> - **基线**：`main` 当前工作区（Step 1–3 + 收敛重构已完成，且 `CirConfig::adaptive_taps` 已默认开启）。
> - **目标**：严格遵守 [`AGENTS.md`](../../AGENTS.md) 单向层依赖、逐位一致性、零堆分配与不放宽 QA 容差契约，消除 `stage_cir_us` 中 **1.58 MB 无用零填充** 与带 CFO 路径的 **246 次标量 `cos/sin`**，**不改动任何算法数学定义**。

---

## 0. 背景与问题定位（实测数据支撑）

根据本机实测性能报告 [`build/rx-step12-profile/summary.md`](../../build/rx-step12-profile/summary.md)（Intel Core i7-12700 固定 CPU 2，GCC 11.4.0，Release AVX2/FMA，256-SYNC + 127 B `4z2`，`eq16`，`Locked`）：

`stage_cir_us` 实测 **103.2 µs**（0 CFO）/ **128.9 µs**（+40 kHz CFO），占纯 PHY 解调（~285–340 µs）近 **40%**。逐行拆解后发现，其中约 **55–60 µs** 并非有效计算，而是每包反复清零无人读取的内存：

| 子阶段 | 实测耗时 (0 CFO / +40 kHz) | 代码位置 | 实际开销分解 |
|---|---:|---|---|
| **1. `estimate_cir`** | **40 / 61 µs** | [`cir_estimator.cc:306-368`](../../lib/phy/hrp/rx/channel/cir_estimator.cc#L306-L368) | 读 **246 个 SYNC × 1,053 样点 = 2.07 MB**（击穿 1.25 MB L2，属 L3 带宽受限）；`cfo_hz != 0` 时循环内额外调用 **246 次 `std::cos/sin`** 与每样点复乘（多 ~21 µs）。 |
| **2. `filter_softchips_from_cir` FIR (`soft_fir_us`)** | **43 / 45 µs** | [`softchip_filter.cc:158-388`](../../lib/phy/hrp/rx/channel/softchip_filter.cc#L158-L388) | 真正算 SFD FIR 只算了 **4,082 个 chip**（~4–6 µs）；但刚结束的 `estimate_cir` 在 [`cir_estimator.cc:245`](../../lib/phy/hrp/rx/channel/cir_estimator.cc#L245) 把 `workspace.corr` 缩成了 `1,061`，而 [`softchip_filter.cc:159`](../../lib/phy/hrp/rx/channel/softchip_filter.cc#L159) 调用 `fir_out.resize(134,122)`，每包零填充 **133,061 个 `complex<float>`（1.06 MB，≈ 35–38 µs）**！ |
| **3. `postprocess_us` (+ `ensure_prefix_rotation`)** | **20 / 23 µs** | [`softchip_filter.cc:452-465`](../../lib/phy/hrp/rx/channel/softchip_filter.cc#L452-L465) | 为了维持绝对 chip 下标，[`softchip_filter.cc:457`](../../lib/phy/hrp/rx/channel/softchip_filter.cc#L457-L458) 对 `soft_chips[0..130,040)` 执行 `std::fill(..., 0.0f)`，每包再清零 **520 KB（≈ 18–20 µs）**！ |

- **交叉佐证**：在 [`rx-step12-profile`](../../build/rx-step12-profile/summary.md) 中，64-SYNC `retry` 场景算的 SFD FIR 长度同样是 4,082 chip，但 `CIR FIR` 从 **43 µs 降到 18 µs**——原因正是清零规模随 `sync_repetitions` 缩小 4 倍。
- **全仓消费者审计**：`frame_decoder.cc` / `secded.cc` 早已走融合路径，**从不读取 `soft_chips` 里的元素值**（只检查长度）；生产路径唯一读取 `soft_chips` 元素的消费者只有 [`locate_nonstandard_sfd`](../../lib/phy/hrp/rx/sync/sfd_locator.cc#L804-L904)，它只读 `[expected - 8, expected + 8 + sfd_len)` 这一段 **4,080 个 float（16 KB）**。

---

## 1. 本步范围与预期收益

| 任务 | 所属域与核心文件 | 核心改动 | 预期收益 |
|---|---|---|---|
| **任务 1：局部窗口切片 + `chip_offset`** | `phy_hrp`：[`demod_scratch.h`](../../include/openuwb/phy/hrp/rx/demod_scratch.h)、[`softchip_filter.cc`](../../lib/phy/hrp/rx/channel/softchip_filter.cc)、[`sfd_locator.h`](../../lib/phy/hrp/rx/sync/sfd_locator.h)、[`sfd_locator.cc`](../../lib/phy/hrp/rx/sync/sfd_locator.cc)、[`burst_demodulator.cc`](../../lib/phy/hrp/rx/burst_demodulator.cc)、[`frame_decoder.cc`](../../lib/phy/hrp/rx/fec/frame_decoder.cc) | 按需前缀模式下 `workspace.corr`（`fir_out`）与 `workspace.soft_chips` 仅分配局部窗口 `[chip_offset, num_chips)`，`locate_nonstandard_sfd` 与长度校验按 `chip_offset` 平移寻址，彻底消除 1.58 MB 零填充 | **-55 ~ -60 µs**（工作集从 1.58 MB 降至 48 KB 进 L1；`NsSfdResult` 100% 逐位一致） |
| **任务 2：`estimate_cir` 复数相移递推** | `phy_hrp`：[`cir_estimator.cc`](../../lib/phy/hrp/rx/channel/cir_estimator.cc) | 带 CFO 叠加循环预计算步进单位相量（1015/1016/1017），复乘递推并每 32 个 SYNC 重锚 `cos/sin`，消除 246 次标量三角函数 | **-5 ~ -10 µs**（仅带 CFO 场景；误差 `< 1e-13` rad） |

---

## 2. 任务 1：消除 `softchip_filter` 1.58 MB 零填充（局部窗口切片 + `chip_offset`）

### 2.1 设计原理与坐标不变量

1. **状态字段与不变量**（[`demod_scratch.h`](../../include/openuwb/phy/hrp/rx/demod_scratch.h#L401-L410)）：
   - 在 `DemodWorkspace::SoftChipState` 中新增 `size_t chip_offset = 0;`（在 `reset()` 中清零）。
   - **坐标不变量**：`workspace.soft_chips[j]` 对应全局绝对 chip 下标 `chip_offset + j`；逻辑流总长度为 `chip_offset + workspace.soft_chips.size()`。
2. **全流路径向后兼容（`on_demand == false`）**：
   - 单测直接调用 `estimate_cir_and_softchips(..., max_chips = 0)` 时，`chip_offset = 0`、`soft_chips.size() == num_chips`，所有索引与返回值 100% 不变。
3. **按需前缀路径（`on_demand && !extending`）**：
   - 当 `skip_sync_fir == true` 时令 `chip_offset = fir_first`（否则 `chip_offset = 0`），存入 `workspace.softchip.chip_offset = chip_offset`。
   - 局部长度为 `local_count = num_chips - chip_offset`：
     - 整数网格 256-SYNC 下：`fir_first = 130,040`，`local_count = 4,082`。`fir_out.resize(4,082)`（**32 KB**）与 `workspace.soft_chips.resize(4,082)`（**16 KB**）合计仅 **48 KB**，完全驻留 L1/L2 Cache，且**完全删除 `std::fill(..., 0.0f)`**。
     - 高 SFO 分数网格（`sfo_active == true`）：`fir_first = min(sync_end - 8, phase_sync_chips)`（约 20,338 chip，162 KB + 81 KB），同样省去 >85% 零填充。
   - **切片索引规则**：
     - `fir_out` 与 `workspace.soft_chips` 内所有写操作 `i ∈ [fir_first, num_chips)` 均写入下标 `i - chip_offset`。
     - 相位对齐读取 `fir_out[phase_first + i]`（仅在 `!(skip_sync_fir && !sfo_active)` 时走到）改为读取 `fir_out[(phase_first + i) - chip_offset]`（此时 `chip_offset <= fir_first <= phase_first`，绝不越界）。
   - **两阶段扩展（`extending == true`）**：
     - 保留前缀冻结的 `const size_t chip_offset = workspace.softchip.chip_offset;`；
     - 校验 `begin_chip >= chip_offset`，`fir_out` 与 `workspace.soft_chips` 均 `resize(num_chips - chip_offset)`；
     - 新扩展区间 `[begin_chip, num_chips)` 写入下标 `[begin_chip - chip_offset, num_chips - chip_offset)`，然后调用 `rescale_prefix(workspace.soft_chips, begin_chip - chip_offset, prefix_max, final_max)`；
     - 更新 `workspace.softchip.generated = num_chips`（保持全局逻辑长度语义，同时在 `!extending` 返回早期分支中也同步维护 `out.soft_chip_count = num_chips`）。

### 2.2 涉及文件与精确改动

1. **[`include/openuwb/phy/hrp/rx/demod_scratch.h`](../../include/openuwb/phy/hrp/rx/demod_scratch.h#L401-L410)**
   - 在 `SoftChipState` 中新增 `size_t chip_offset = 0;`。
2. **[`lib/phy/hrp/rx/channel/softchip_filter.cc`](../../lib/phy/hrp/rx/channel/softchip_filter.cc)**
   - 确定 `chip_offset`：
     - `!extending`：`chip_offset = skip_sync_fir ? fir_first : 0`；
     - `extending`：`chip_offset = workspace.softchip.chip_offset`，若 `begin_chip < chip_offset` 返回 `false`。
   - 将 `fir_out.resize(num_chips)` 改为 `fir_out.resize(num_chips - chip_offset)`，并将 FIR 主循环/边缘循环/分数网格循环的写入改为 `fir_out[i - chip_offset]`。
   - 相位对齐分支（[`softchip_filter.cc:435-443`](../../lib/phy/hrp/rx/channel/softchip_filter.cc#L435-L443)）读取 `fir_out[phase_first + i - chip_offset]`（并校验 `phase_first >= chip_offset`）。
   - 后处理阶段（[`softchip_filter.cc:452-493`](../../lib/phy/hrp/rx/channel/softchip_filter.cc#L452-L493)）：
     - `workspace.soft_chips.resize(num_chips - chip_offset)`；
     - `!extending` 分支：起始位置 `post_first = skip_sync_fir ? fir_first : 0`，仅当 `post_first > chip_offset` 时才填零 `[0, post_first - chip_offset)`（`skip_sync_fir` 场景下 `post_first == chip_offset`，零次 `std::fill`），对 `fir_out.data() + (post_first - chip_offset)` 投影到 `workspace.soft_chips.data() + (post_first - chip_offset)` 并归一化；记录 `workspace.softchip.chip_offset = chip_offset;`。
     - `extending` 分支：以 `local_begin = begin_chip - chip_offset` 索引 `fir_out` 与 `soft_chips`，并对前 `local_begin` 个局部元素执行 `rescale_prefix`。
   - `out.soft_chip_count = num_chips;` 保持逻辑长度语义不变。
3. **[`lib/phy/hrp/rx/sync/sfd_locator.h`](../../lib/phy/hrp/rx/sync/sfd_locator.h#L174-L179) & [`lib/phy/hrp/rx/sync/sfd_locator.cc`](../../lib/phy/hrp/rx/sync/sfd_locator.cc#L804-L935)**
   - 为 `locate_nonstandard_sfd(...)` 增加带默认值的尾参 `size_t chip_offset = 0`（不破坏原有 6 参单测调用）。
   - 计算合法绝对 chip 范围：
     - `const int64_t avail_lo = static_cast<int64_t>(chip_offset);`
     - `const int64_t avail_hi = static_cast<int64_t>(chip_offset + soft_chips.size()) - static_cast<int64_t>(sfd_len);`
     - `lo = std::max<int64_t>(avail_lo, expected - half);`
     - `hi = std::min<int64_t>(avail_hi, expected + half);`
   - 稀疏快速路径与 fallback 路径读取 `soft_chips` 时统一减去 `chip_offset`（`soft_chips[static_cast<size_t>(idx) - chip_offset]`）。
   - 输出 `out.sfd_start_chip = best_k;` 与 `out.sfd_end_chip = best_k + sfd_len - 1;` 保持绝对 chip 坐标，与全流模式 **100% 逐位一致**。
4. **[`lib/phy/hrp/rx/burst_demodulator.cc`](../../lib/phy/hrp/rx/burst_demodulator.cc#L126-L127)**
   - 调用 `locate_nonstandard_sfd(workspace.soft_chips, profile, nsfd_seq, openuwb::hrp::kHrpChipsPerSymbol, res.ns_sfd, workspace, workspace.softchip.chip_offset)`。
5. **[`lib/phy/hrp/rx/fec/frame_decoder.cc`](../../lib/phy/hrp/rx/fec/frame_decoder.cc#L125-L275)**
   - 在 `decode_phr_field`（line 125）与 `decode_payload_field`（line 275）中，将 `prefix_soft_chips.size()` 边界检查改为：
     ```cpp
     const size_t logical_soft_chips =
         workspace.softchip.chip_offset + prefix_soft_chips.size();
     ```
   - **坑点提醒**：禁止改用 `workspace.softchip.generated`，因为单元测试 [`qa_uwb_demod_core_cir_pipeline.cc:345`](../../tests/unit/phy/qa_uwb_demod_core_cir_pipeline.cc#L345) 会手工设置 `scratch.softchip.prepared = true` 且保留 `generated == 0`、`chip_offset == 0`，使用 `chip_offset + prefix_soft_chips.size()` 可同时兼容单元测试与局部切片路径。

---

## 3. 任务 2：`estimate_cir` 带 CFO 路径复数相移递推（消除 246 次 `cos/sin`）

### 3.1 问题与数学原理

在 [`cir_estimator.cc:306-353`](../../lib/phy/hrp/rx/channel/cir_estimator.cc#L306-L353) 中，当 `cfo_hz != 0.0` 时，每个 SYNC 都要执行：
```cpp
const double phase = -w * static_cast<double>(lo);
const std::complex<float> alpha(static_cast<float>(std::cos(phase)),
                                static_cast<float>(std::sin(phase)));
```
256-SYNC 需调用 246 次 `std::cos/sin`（外加 fallback 尾部 32 次）。由于相邻 SYNC 的 `lo` 步长绝大多数情况恒为 `kHrpSamplesPerSymbol = 1016`（受 SFO 影响偶现 `1015` 或 `1017`），可在循环外预计算 3 个 `double` 精度单位旋转因子：
- `step_nom = {cos(-w * 1016), sin(-w * 1016)}`
- `step_m1  = {cos(-w * 1015), sin(-w * 1015)}`
- `step_p1  = {cos(-w * 1017), sin(-w * 1017)}`

循环内用 `double` 复乘推进 `alpha_d`；每 32 个 SYNC 或遇到非常规步长（`delta < 1015 || delta > 1017`）时用精确 `std::cos/sin` 重锚一次，将累计相位漂移控制在 `< 1e-13` rad。[`cir_estimator.cc:381-403`](../../lib/phy/hrp/rx/channel/cir_estimator.cc#L381-L403) 的 fallback 尾部累加循环采用相同递推（固定步长 `tail_stride = 1016`）。

---

## 4. 不纳入本轮的边界说明

1. **保持 `cir.repetitions = 246` 不变**：不削减 SYNC 叠加数，保留低 SNR 与密集多径下的信道估计精度。
2. **不改写高 SFO（`> 6.47 ppm`）前缀相位对齐路径**：其 `phase_sync_chips` 切片已自然受益于 `chip_offset`，但独立尾累加改造不纳入本步。
3. **保持 `CirConfig::adaptive_taps = true` 默认值与现有算法不变**。

---

## 5. 验收标准与测试/基准矩阵

### 5.1 新增单测（在 `tests/unit/phy/qa_uwb_demod_core_cir_pipeline.cc` 或 `qa_uwb_demod_core_timing_cfo_sfd.cc`）
1. **局部切片不变量与逐位一致**：
   - 验证整数网格按需前缀调用 `estimate_cir_and_softchips(..., ns_sfd_prefix_chip_budget(prof), 0)` 后，`scratch.softchip.chip_offset == fir_first` 且 `scratch.soft_chips.size() < 5000`（确认不再分配/清零 130k 前缀）；
   - 验证 `locate_nonstandard_sfd(..., scratch.softchip.chip_offset)` 与全流（`chip_offset == 0`）产出的 `NsSfdResult`（`sfd_start_chip`、`sfd_end_chip`、`metric`、`polarity`）**逐位一致**。
2. **带 CFO CIR 精度验证**：
   - 在 `+40 kHz` 与 `+175 kHz` CFO/SFO 下，验证 `estimate_cir` 输出 `cir_raw_taps` / `cir_filter_taps` 与 `cos/sin` 参考误差 `< 1e-6`，整帧解码 PSDU 与 FCS 逐位一致。

### 5.2 必跑回归门禁（始终使用 `env -u LD_LIBRARY_PATH`）
- `python3 tools/check_layer_boundaries.py`（预期 PASS）
- `env -u LD_LIBRARY_PATH cmake --build --preset dev -j`
- `env -u LD_LIBRARY_PATH ctest --test-dir build/dev -L "tier:unit|tier:integration" --output-on-failure -j`
- `debug-scalar` 预设编译与 `domain:phy|domain:runtime|domain:dsp` 单测

### 5.3 串行 ABBA 性能验收（同 `build/rx-step12-profile` 口径）
- **测试环境**：单线程绑核 i7-12700 逻辑 CPU 2，GCC 11.4 Release AVX2/FMA，256-SYNC + 127 B `4z2` / 16 B / +40 kHz CFO / 64-SYNC `retry`。
- **对比与补测指标**：
  1. 对照基线 vs Step 4 的 `stage_cir_us`、`soft_fir_us`、`postprocess_us` 与端到端 `RxBurstProcessor::process` p50/p95；
  2. 顺带补测 `adaptive_taps` OFF vs ON（及 `Bypass` `T'=1`）下的 Payload 与整包耗时/FER 对照，闭合 Step 3 + 默认开启后的实测闭环。
- **达标预期**：256-SYNC 下 `soft_fir_us` 从 **43–45 µs** 降至 **< 10 µs**，`stage_cir_us` 从 **103 / 129 µs** 降至 **~45–50 / ~62–72 µs**，纯 PHY 总耗时进一步压低 **~55–65 µs**。
