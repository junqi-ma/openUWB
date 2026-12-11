# Codex 执行方案：UWB RX 解调链路第三步自适应 CIR 抽头与零拷贝提交（2026-12-11）

> - **基线**：第二步 On-Demand 重采样与前缀收敛完成后的工作区（基于 `main @ e9a3d1e`）。
> - **目标**：严格遵守 [`AGENTS.md`](../../AGENTS.md) 单向层依赖、逐位/近逐位一致性、零堆分配与线程安全（TSan 洁净）契约，完成第三步（自适应分档 CIR 抽头 + 主线程零拷贝提交）开发，**不改动任何上游同步/CFO/全量 CIR 估计行为**。

---

## 0. 本步范围与目标

| 子模块 | 所属域与核心文件 | 核心动作 | 预期收益 |
|---|---|---|---|
| **1. 自适应分档 CIR 抽头 + 无偏噪声门限** | `phy_hrp`：[`demod_config.h`](../../include/openuwb/phy/hrp/rx/demod_config.h)、[`cir_estimator.h`](../../lib/phy/hrp/rx/channel/cir_estimator.h)、[`cir_estimator.cc`](../../lib/phy/hrp/rx/channel/cir_estimator.cc)、[`bpm_correlator.h`](../../lib/phy/hrp/rx/bpm/bpm_correlator.h)、[`bpm_correlator.cc`](../../lib/phy/hrp/rx/bpm/bpm_correlator.cc)、[`bpm_simd_kernels.h`](../../lib/phy/hrp/rx/bpm/bpm_simd_kernels.h)、[`frame_decoder.cc`](../../lib/phy/hrp/rx/fec/frame_decoder.cc) | ① 有效连续抽头窗切片 `[q0, q0+T')` + 分档 SIMD 核（`T' ∈ {1, 8, 16, 24, 38}`）；② `Bypass` 零代价切至 `T'=1`（15-tap）；③ `Full` 下新增可选 `adaptive_taps`（基于首径前无偏噪声底自动收窄抽头数） | `Bypass` Payload 点积 **~3.2×**；`Full` LOS/轻多径 Payload 点积与分数延迟 LUT **1.7×–2.5×** 且低 SNR 消除纯噪抽头损耗 |
| **2. 主线程零拷贝提交（镜像尾 Ring + 追尾保护）** | `runtime`：[`continuous_rx_engine.cc`](../../lib/runtime/rx/continuous_rx_engine.cc)、[`rx_worker_pool.h`](../../include/openuwb/runtime/rx/rx_worker_pool.h)、[`rx_worker_pool.cc`](../../lib/runtime/rx/rx_worker_pool.cc) | 引入 `MirroredSc16Ring`（`history_size + window` 镜像尾保证任意窗口物理连续）+ `PacketJob` 在途窗下界原子追踪与防追尾保护，Worker 直接从只读 Ring 按需重采样 | 主线程彻底消除每窗 ~1.8 MB 同步 `memcpy`，`737.28 MS/s` 实机显著降低 `RX_GAP` 风险，数学 **100% 逐位一致** |

---

## 1. 模块一：自适应分档 CIR 抽头与无偏噪声门限（`phy_hrp` 域）

### 1.1 问题描述
1. **固定 38 抽头硬绑定**（[`frame_decoder.cc:267-274`](../../lib/phy/hrp/rx/fec/frame_decoder.cc#L267-L274)、[`bpm_simd_kernels.h:19-49`](../../lib/phy/hrp/rx/bpm/bpm_simd_kernels.h#L19-L49)）：
   - 即便在 `Bypass`（1-tap 最强径）模式下，当前仍填充 38 抽头零数组并执行 52-tap 复点积（13 组 AVX2）+ 44-tap 半模板 LUT；
   - 在 `Full` 模式的 LOS 或轻多径信道下，99%+ 有效能量集中在 6–12 个抽头内，其余 ~26–32 个纯噪抽头不仅白白消耗 60%–75% 的 Payload 复乘和 `frac_cir_bank` / `kh_lut` 构造算力，还在低 SNR 下把噪声权值乘进每个符号造成合并损耗。
2. **既有 `denoise_cir_taps` 的有偏噪声底估计**（[`cir_estimator.cc:528-532`](../../lib/phy/hrp/rx/channel/cir_estimator.cc#L528-L532)）：
   - 取排序后最弱一半（`tap_count / 2 = 19`）抽头均值作为噪声方差，在密集多径有效径超过 19 个时会被信号能量抬高门限，误删弱多径。

### 1.2 数学原理

#### (1) 连续子窗切片 `[q0, q0 + T')` 的精确坐标平移等价性
对原始 $T$ 抽头匹配滤波器 $h[0..T-1]$，第 $i$ 个码片的 CMF 输出为：
$$
y[i] = \sum_{q=0}^{T-1} h[q] \cdot x\big[\text{chip\_start} + 2 i - (T - 1) + q\big]
$$
若仅保留有效连续子窗 $q \in [q_0,\; q_0 + T')$（其余抽头视为 $0$），令 $r = q - q_0 \in [0, T')$：
$$
y'[i] = \sum_{r=0}^{T'-1} h[q_0 + r] \cdot x\Big[\underbrace{\big(\text{chip\_start} + q_0 - (T - T')\big)}_{\text{chip\_start}'} + 2 i - (T' - 1) + r\Big]
$$
验证：`base0' = chip_start' + field_start * 2 - (T' - 1) = chip_start + field_start * 2 - (T - 1) + q_0 = base0 + q_0`。
- **特例 `Bypass`（$q_0 = \text{peak\_tap}, T' = 1, h' = \{1+0j\}$）**：与原 38-tap 填零 `bypass_taps` **100% 数学恒等**，但 Payload 融合模板长度从 `38 + 14 = 52` 骤降至 **`1 + 14 = 15`**（AVX2 组数从 13 降至 4，**提速 ~3.2×**）。
- **SFO 分数延迟滤波组边界精确性**：当 `sfo_track == true` 时，先在完整 38 抽头上计算 `build_fractional_cir_bank()`（保证 4-tap Catmull-Rom 边界无截断误差），再对每个 bin 切出 `[q0, q0 + T')` 喂给 `correlate_bpm_field()`。

#### (2) 无偏噪声底估计与分档有效窗选择
给定完整复抽头 $h[0..T-1]$、主径位置 `peak_tap` 与前导静默区 `pre = profile.cir.pre_samples`（默认 8）：
1. **无偏噪声功率 $\hat{\sigma}_n^2$**：
   - 若首径前存在足够静默区（例如 `pre_end = std::min(peak_tap, pre)`，且 `pre_end >= 6`，排除紧邻主瓣的 2 个样点 `[0, pre_end - 2)` 不少于 4 点），直接取该首径前纯噪区功率均值；
   - 否则退回排序后**最弱 25%** 抽头（`max(4, T / 4)`，比原 50% 在密集多径下抗污染能力翻倍）的平均功率。
2. **有效跨度与分档量化**：
   - 设门限 $\tau = \alpha \cdot \hat{\sigma}_n^2$（默认 $\alpha = 4.0$，约 $6\text{ dB}$ 抽头 SNR；对非保留抽头在 `denoise` 时置零）；
   - 找到覆盖所有满足 $|h[q]|^2 \ge \tau$ 的抽头及 `peak_tap` 的最小连续区间 $[q_{\text{lo}}, q_{\text{hi}}]$（同时保证至少保留能量占比 $\ge 99\%$ 的超噪能量，并至少覆盖 `[peak_tap - 1, peak_tap + 1]`）；
   - 将跨度 $W = q_{\text{hi}} - q_{\text{lo}} + 1$ 向上归档到固定分档集合 $T' \in \{8, 16, 24, 38\}$（向 `peak_tap` 居中/夹紧至 $[0, T - T']$，若 $W > 24$ 直接取 $q_0 = 0, T' = T$ 全量退回 38 抽头）。
   - **安全兜底**：全噪或异常输入直接退回 `q0 = 0, T' = T`；高密集多径自动落入 `24` 或 `38` 档，**绝不强行截断有效多径**。

### 1.3 修改设计
1. **配置开关（[`demod_config.h`](../../include/openuwb/phy/hrp/rx/demod_config.h)）**：
   - 在 `CirConfig` 中增加 `bool adaptive_taps = false;`（默认 `false` 保持全部既有 golden 逐位测试 100% 不动；`Bypass` 模式的 `T'=1` 切片因数学恒等无条件启用）。
   - 同步改进 [`denoise_cir_taps()`](../../lib/phy/hrp/rx/channel/cir_estimator.cc#L490) 支持传入可选 `pre_samples` / `peak_tap` 以使用首径前无偏噪声底（保留原签名默认参数向后兼容）。
2. **抽头切片选择辅助（[`cir_estimator.h`](../../lib/phy/hrp/rx/channel/cir_estimator.h) / [`cir_estimator.cc`](../../lib/phy/hrp/rx/channel/cir_estimator.cc)）**：
   - 新增小结构 `ActiveTapWindow { size_t offset = 0; size_t count = 0; };` 与纯函数 `select_active_tap_window(const std::complex<float>* taps, size_t tap_count, size_t pre_samples, size_t peak_tap, float sigma_mult)`。
3. **分档 SIMD 核与半模板 LUT 泛化（[`bpm_simd_kernels.h`](../../lib/phy/hrp/rx/bpm/bpm_simd_kernels.h) / [`bpm_correlator.cc`](../../lib/phy/hrp/rx/bpm/bpm_correlator.cc)）**：
   - 将 `dot_fixed52` 与半模板快速路径泛化为模板函数 `dot_fixed<Len>`（特化 `Len ∈ {15, 22, 30, 38, 52}`，分别对应 `T' ∈ {1, 8, 16, 24, 38}` 的 Payload 融合长度 `T' + 14`）；
   - 将 `build_bpm_half_lut` / `correlate_bpm_field` 的 `fast` 条件从写死 `tap_count == 38` 扩展为支持 `tap_count ∈ {1, 8, 16, 24, 38}`（半模板长度 `half_span = tap_count + 6`，1/8/16 抽头时半模板表体积缩减 **2×–6×**，L1d 命中率显著提升）；
   - 在 [`frame_decoder.cc`](../../lib/phy/hrp/rx/fec/frame_decoder.cc) 的 `decode_phr_field` 与 `decode_payload_field` 中应用 `ActiveTapWindow`（`Bypass` 无条件切 `T'=1`；`Full && profile.cir.adaptive_taps` 切至 `T' ∈ {8, 16, 24, 38}`，并按上述公式平移 `chip_start'`）。

---

## 2. 模块二：主线程零拷贝提交（镜像尾 Ring + 追尾保护，`runtime` 域）

### 2.1 问题描述
在 [`rx_worker_pool.cc:322-338`](../../lib/runtime/rx/rx_worker_pool.cc#L322-L338) 中，主 RX 线程每次向 Worker 提交候选窗口时，都在 `pool_.submit()` 回调内同步执行：
```cpp
std::copy_n(ring.data() + offset, first, job.iq.data());
if (job.count > first)
    std::copy_n(ring.data(), job.count - first, job.iq.data() + first);
```
1. 每窗在主 I/O 线程上同步拷贝 ~`460k × 4 B = 1.84 MB`；
2. 结合第二步 On-Demand 重采样，Worker 可能只读该窗 25%–50% 的样点，主线程却提前拷贝了 100%；
3. 在 X410 实机 `737.28 MS/s`（`2.95 GB/s`）下，主线程的微秒级 `memcpy` 抖动容易诱发网卡/UHD DMA 溢出（`RX_GAP`）。

### 2.2 并发安全与镜像尾 Ring 数学设计

#### (1) 镜像尾环形缓冲（`MirroredSc16Ring`）消除跨回环拷贝
设 Ring 主容量为 $R = \text{history\_size}$（2 的幂，如 16M–64M 样点），单窗上限为 $W = \text{window\_capacity}$（如 ~500k 样点，$W \ll R$）：
- 实际分配 `std::vector<sc16> buf(R + W)`（仅多占 ~2 MB）。
- 主线程在绝对位置 $p$ 写入长度 $B$ 的新块到主区 `[p & (R-1), ...)` 时，仅当写入落入头部镜像区 `[0, W)` 内，将重叠子段镜像复制到 `buf[R + offset]`（整圈 $R$ 样点仅多拷 1 次 $W$，摊销成本 $< W/R \approx 3\%$）。
- **几何不变式**：对任意绝对起点 $s$ 与长度 $c \le W$，指针
  $$\text{ptr} = \text{buf.data()} + (s \ \& \ (R - 1))$$
  在区间 `[ptr, ptr + c)` 上**100% 物理连续**，Worker 可直接将 `ptr` 喂给 `RxBurstProcessor::process()` → `TransposedResampler::process_range_sc16()`，**主线程零拷贝、Worker 零拼块拷贝**。

#### (2) 严格无竞争（TSan-Clean）的生命周期与防追尾协议
定义全局单调递增写游标 `written`（主线程独占写），并保证在途 Worker 读区间 $[s_i, s_i + c_i)$ 绝不被主线程覆盖：
1. **在途下界追踪**：
   - 在 `PacketJob`（位于 `BoundedSlotPool` 槽位内）增加 `std::atomic<int64_t> active_ring_start{INT64_MAX}`（及 `const sc16* ring_view = nullptr`）。
   - **提交准入（主线程）**：若 `ring != nullptr && ring.ring_size() >= 4 * window && (written - req.window_start) <= ring.ring_size() / 2`，走零拷贝路径：设 `job.ring_view = ring.contiguous_view(req.window_start, job.count)`，并以 `memory_order_release` 写入 `active_ring_start = req.window_start`；否则透明退回旧拷贝路径（`job.ring_view = nullptr`，拷入 `job.iq`，`active_ring_start = INT64_MAX`）。
   - **Worker 释放**：Worker 在 `processor.process(...)` 完成后，立刻执行 `job.active_ring_start.store(INT64_MAX, std::memory_order_release)`，再归还槽位并唤醒可能等待的主线程。
2. **主线程写前防追尾护栏（消除 Data Race）**：
   - 每次主线程准备向 `ring` 写入新块 `[written, written + nread)` 前，扫描 `PacketWorkerPool::min_active_ring_start()`（仅遍历 `queue_depth <= 32` 个槽位的 `memory_order_acquire` 原子读，耗时 `< 20 ns`）。
   - 保护条件：若 `(written + nread) - min_active_start > R - safety_margin`（其中 `safety_margin = W`，保护镜像尾区域不与任何在途窗口的尾部重叠）：
     - 主线程调用 `pool.wait_ring_headroom(...)` 等待在途最老槽位释放（正常情况下 $R \ge 16\text{M}$ 样点 $\approx 22\text{ ms}$，Worker 仅需 `< 1\text{ ms}$，该等待分支在稳态下**0 触发**，同时在极端慢 Worker / TSan 测试下提供 **100% 形式化 happens-before 内存安全**）；
     - 记录统计计数 `stats_.ring_headroom_waits` 便于诊断。

### 2.3 修改设计
1. **新增内部辅助头（或在 [`rx_worker_pool.h`](../../include/openuwb/runtime/rx/rx_worker_pool.h) 中声明）`MirroredSc16Ring`**：
   - 封装 `ring_size()`（2 的幂）、`mirror_size()`、`write_block(int64_t abs_pos, const sc16* src, size_t n)`、`contiguous_view(int64_t abs_start, size_t count)`，杜绝直接对 `ring.size() - 1` 取掩码的隐患。
2. **[`rx_worker_pool.h`](../../include/openuwb/runtime/rx/rx_worker_pool.h) & [`rx_worker_pool.cc`](../../lib/runtime/rx/rx_worker_pool.cc)**：
   - 为 `PacketWorkerPool` 新增零拷贝提交重载 `submit_zero_copy(const PacketRequest& req, size_t count, const MirroredSc16Ring& ring, int64_t written_samples)`（保留原 `submit(..., std::vector<sc16>&)` 兼容单测与旧调用方）；
   - Worker 线程在 `process()` 中统一取 `const sc16* iq = job.ring_view ? job.ring_view : job.iq.data();`，处理结束后立即释放 `active_ring_start`；
   - 新增 `min_active_ring_start()` 与 `wait_ring_headroom(int64_t required_floor)` 方法。
3. **[`continuous_rx_engine.cc`](../../lib/runtime/rx/continuous_rx_engine.cc)**：
   - 将局部 `std::vector<sc16> ring(history_size)` 替换为 `MirroredSc16Ring ring(history_size, window)`；
   - 写入新块前执行 `wait_ring_headroom` 护栏，提交窗口时调用 `pool.submit_zero_copy(...)`（`acq` / `DelayAutocorrAcquirer` 依然按 `ring.data()` + `ring.ring_size()` 扫描，语义零变化）。

---

## 3. 给 Codex 的硬性约束与验收清单

### 硬性约束（必须遵守）
1. **默认行为与 QA 零放宽**：`CirConfig::adaptive_taps` 默认 `false`，所有既有单测与 golden 容差不做任何修改；`Bypass` 模式的 `T'=1` 切片必须与原 38-tap `bypass_taps` 输出逐位/高精度一致。
2. **SIMD 与层边界**：新增 SIMD 分档核继续使用 `UWB_CIR_FIR_HAVE_AVX2` / `UWB_SIMD_HAVE_AVX2` 守卫（兼容 `debug-scalar`）；`MirroredSc16Ring` 留在 `runtime` 域，`check_layer_boundaries.py` 必须通过。
3. **并发洁净（TSan 必过）**：零拷贝 Ring 路径必须通过 `tsan` 预设下的多线程测试，**0 data race**。
4. **测试增量（Test Architecture v2）**：
   - **PHY 域**（[`tests/unit/phy/qa_uwb_rx_fused_cmf.cc`](../../tests/unit/phy/qa_uwb_rx_fused_cmf.cc)）：
     1. 验证 `Bypass` `T'=1` 切片与 38-tap 填零 `bypass_taps` 在有无 SFO 下 `m0/m1` 数值一致（`< 1e-6`）且解码结果完全一致；
     2. 验证 `select_active_tap_window` 与 `adaptive_taps=true` 在 LOS（收敛至 8 抽头）、轻多径（16 抽头）、密集多径（回落 24/38 抽头，不误截有效径）以及低 SNR AWGN 下均正确解码（且 LOS 低 SNR 不劣于 38-tap）。
   - **Runtime 域**（[`tests/unit/runtime/qa_uwb_live_packet_processor_sic.cc`](../../tests/unit/runtime/qa_uwb_live_packet_processor_sic.cc) 或 `qa_uwb_fullpacket_fast_rx.cc`）：
     1. 验证 `MirroredSc16Ring` 跨回环边界写入与 `contiguous_view` 读取和普通拷贝逐字节一致（`memcmp == 0`）；
     2. 验证 `PacketWorkerPool::submit_zero_copy` 在小 Ring + 慢 Worker 高并发场景下触发防追尾保护而不发生数据竞争或解码错包。

### 验收命令（均须加 `env -u LD_LIBRARY_PATH`）
```sh
# 1. 层边界门禁
python3 tools/check_layer_boundaries.py

# 2. 日常 AVX2 快闭环（全量 tier:unit）
env -u LD_LIBRARY_PATH cmake --preset dev
env -u LD_LIBRARY_PATH cmake --build --preset dev -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev -L "tier:unit" --output-on-failure -j

# 3. 标量一致性回归（PHY + Runtime）
env -u LD_LIBRARY_PATH cmake --preset debug-scalar
env -u LD_LIBRARY_PATH cmake --build --preset debug-scalar --target openuwb_test_phy openuwb_test_runtime -j
env -u LD_LIBRARY_PATH ctest --test-dir build/debug-scalar -L "domain:phy|domain:runtime" -LE "tier:mc" --output-on-failure -j

# 4. ThreadSanitizer 并发无竞争门禁（针对零拷贝 Ring）
env -u LD_LIBRARY_PATH cmake --preset tsan
env -u LD_LIBRARY_PATH cmake --build --preset tsan --target openuwb_test_runtime -j
env -u LD_LIBRARY_PATH ctest --test-dir build/tsan -L "domain:runtime" -LE "tier:mc|tier:device" --output-on-failure -j
```
