# OpenCode 执行方案：UWB RX 稳定性、尾延迟治理与波形红利释放

> **基线**：`main@22c385a`
> **参考评审**：[`docs/design/UWB_RX基带信号处理与软基带性能深度评审_2026-12-09.md`](../design/UWB_RX基带信号处理与软基带性能深度评审_2026-12-09.md)
> **推荐分支策略**：按阶段建立独立分支（如 `fix/rx-phase-r1-lock-parity`、`perf/rx-phase-r2-zero-alloc`、`perf/rx-phase-r3-tiled-resamp-decouple`、`feat/rx-phase-r4-waveform-gain`、`perf/rx-phase-r5-simd-kernels`），逐阶段验收后合入 `main`。
> **核心目标**：消除“丢包率时好时坏”和“延迟起起伏伏”的软基带根因，并深度释放 IEEE 802.15.4a/z HRP UWB 波形的物理层红利。

---

## 0. 问题映射、默认配置现状与硬性约束

### 0.1 现场症状与代码根因的直接映射

| 现场症状 | 直接代码根因 | 对应阶段 |
|---|---|---|
| **丢包率时好时坏**（一阵正常、一阵突然连丢） | `PeriodicLockTracker` 在 `Locked/Holdover` 遇残差超限野值时漏写 `return false;`，将野值送入 `learn_` 并重算 `t0_exact_` / `period_samples_`，导致后续帧定时窗连续偏移直至彻底失锁重搜（`lib/phy/hrp/rx/periodic_lock_tracker.cc:351-366`） | **Phase R1** |
| **温漂/微弱频偏下盲搜灵敏度骤降** | 原生速率盲搜 `fold_group()` 以 `k_coh=4` 不带 CFO 旋转相干叠加，在 `±246 kHz` 附近形成 `sinc` 盲区，恰好落在 IEEE 802.15.4a/z `±40 ppm` 频偏容限内（`lib/phy/hrp/rx/folded_preamble_acquirer.cc:123-138`） | **Phase R4** |
| **NLOS/密集多径丢包起伏** | 盲搜 `power_stats()` 使用单滞后峰值 PAR（`folded_preamble_acquirer.cc:436-452`）；CIR 固定 `38 taps` 且 `tap_denoise` 默认关闭，低 SNR 下噪声抽头合并损伤信噪比；CMF 无半码片（奇偶 1-sample）相位择优 | **Phase R4** |
| **偶发单帧延迟翻倍、P99 尖峰毛刺** | 低 SNR/挽救路径（`vitdec_cl3_*_trace`、`rescue_payload_*`、`local_cl3_trellis_flip*`）动态堆分配；`--cir auto` 失败时退化为整包重跑 `demodulate_burst()`（`lib/runtime/rx/rx_burst_processor.cc:140-147`）；每包 `std::ostringstream` 与 20–30+ 次 `steady_clock::now()` | **Phase R2** |
| **高并发/失锁重搜时全局延迟抖动与 USRP 溢出** | `RxBurstProcessor` 对每窗先全量重采样 ~4.9 MB（打穿每核 L2）；`ContinuousRxEngine::run()` 单线程串行承载 2.95 GB/s 收流、单音消除、Ring 写入、盲搜与 `ring -> job.iq` 拷贝（`lib/runtime/rx/continuous_rx_engine.cc:415-558`） | **Phase R3** |

### 0.2 `DemodConfig::RealtimeFastDefault()` 与 `openuwb_rx` 默认消融档位差异说明

在动手改动前，必须厘清库默认配置与 `openuwb_rx` 实跑行为的现状差异，避免重复开启或误判：

1. **库默认 `DemodConfig::RealtimeFastDefault()`（`include/openuwb/phy/hrp/rx/demod_config.h:185-198`）**：
   - 仅开启了 `fast_sfd=true`、`cmf_path=FusedPhrAndPayload`、`sparse=true`、`seed_refine_tail=true`、`fast_cfo_rotation=true`、`sfo_from_cfo=true`、`refit_mode=Auto`；
   - **`bpm_known_hop`、`bpm_joint_ml`、`bpm_terminated_viterbi`、`fused_sfo_track`、`tap_denoise`、`phr_phase_refine`、`bpm_ddpll` 全部为 `false`**，直接调用库 API 的消费者实际运行在 **M0** 基线。
2. **`openuwb_rx` 应用入口（`apps/openuwb_rx/live_rx_session.cc:120` → `apps/common/bpm_ablation_env.h:30,57-83`）**：
   - 通过 `apply_bpm_ablation(acq, true)` 以 `kDefaultBpmAblationLevel = 4` 运行 **M4**（默认开启 `bpm_known_hop=true`、`bpm_joint_ml=true`、`bpm_terminated_viterbi=true`、`fused_sfo_track=true`）；
   - 但 `tap_denoise`（`UWB_BPM_CIR_DENOISE`）、`phr_phase_refine`（默认被注释为“省 ~40 µs/包且未测出 FER 增益”而关闭）及 `bpm_ddpll` 在默认实跑中仍处于关闭状态。

### 0.3 不可违反的工程红线（`AGENTS.md`）

1. **严格单向分层依赖**：`support → dsp → phy_hrp → {sic, sensing}`，`runtime → phy_hrp + sic + sensing + radio`，仅 `openuwb_radio` 可链接 UHD。每阶段改动后必须执行 `python3 tools/check_layer_boundaries.py`。
2. **禁止放宽既有 QA 容差与逐位一致性**：所有已有 `BOOST_CHECK_CLOSE`、`BOOST_CHECK_SMALL` 等断言不得放宽；保持 AVX2 与 SCALAR 实现的数值一致性。
3. **测试架构基线（Test Architecture v2）**：
   - 所有 C++/Python 测试统一在 `tests/CMakeLists.txt` 注册，严禁在 `apps/`、`lib/` 下新增 `add_test()`，严禁新建“1 文件 = 1 二进制”的孤立 QA；
   - 新单测须以 `BOOST_AUTO_TEST_SUITE(...)` 包裹并合入对应域聚合目标（`openuwb_test_phy` / `openuwb_test_dsp` / `openuwb_test_runtime`），打上正交标签 `tier:unit|integration|mc|device|legacy` × `domain:*`；
   - `tier:unit` 须确定性且单 suite 在 Release `<1s`（Debug `-Og` `<3s`），禁止把大样本蒙特卡洛或低 SNR 网格扫描塞入 `tier:unit`。
4. **编译期 SIMD 门禁与头文件分层**：
   - 仅使用 `UwbSimd.cmake` 提供的编译期宏（如 `UWB_SIMD_HAVE_AVX2`），禁止 `-march=native` 与运行期 CPUID 分发；
   - 重型非模板实现必须放入 `lib/<domain>/*.cc` 编译进静态库，禁止将大段实现体写回公共头文件。
5. **命令行与环境规范**：所有 CMake/编译/CTest 命令必须加 `env -u LD_LIBRARY_PATH` 前缀；严禁把仿真/回放结果写成上板硬件证据，任何未执行的 MATLAB 逐样点交叉验证须在阶段报告中明确列出。
6. **Console 协议兼容性**：修改或精简 `STREAM_STARTED`、`PKT` 等控制台 `stdout` 日志前，必须核查并同步通过 `qa_live_dw3000_console.py`（`tier:integration;domain:runtime`）。

---

## 1. 多阶段总体路线图

```mermaid
flowchart LR
    R1["Phase R1<br/>P0 Bug 与锁稳定性止血<br/>(1-2 天 / 低风险)"] --> R2["Phase R2<br/>零分配热路径与 P99 治理<br/>(2-3 天 / 中低风险)"]
    R2 --> R3["Phase R3<br/>分块重采样与收流解耦<br/>(3-5 天 / 中风险)"]
    R3 --> R4["Phase R4<br/>UWB 物理层波形红利释放<br/>(5-7 天 / 中高风险)"]
    R4 -. "可选增强" .-> R5["Phase R5<br/>SIMD 微内核与跨预设门禁<br/>(2-3 天 / 低风险)"]
```

| 阶段 | 核心目标 | 改动域 | 对“丢包波动”的预期 | 对“延迟抖动”的预期 | 灵敏度/波形收益 | 验收门禁 |
|---|---|---|---|---|---|---|
| **Phase R1** | 修 `PeriodicLockTracker` 野值污染、AVX2/Scalar 饱和一致、Fused PHR 校验与配置对齐 | `phy_hrp`, `apps` | **显著消除连环丢帧** | 消除失锁退避引起的突发卡顿 | 库默认对齐 M4 基线（可选/可控） | `tier:unit` (`domain:phy`) + 锁野值注入新单测 |
| **Phase R2** | 消除低 SNR/挽救路径堆分配、`--cir auto` 重用 CIR、`ostringstream` 与高密计时清理 | `phy_hrp`, `runtime` | 降低低 SNR 边界超时风险 | **大幅压低 P99/Max 尾延迟尖峰** | 无损逐位一致 | `tier:unit` (`domain:phy|domain:runtime`) + `asan-ubsan` + 零分配审计 |
| **Phase R3** | 两阶段/分块 65/48 重采样、`ContinuousRxEngine` 收流/盲搜线程解耦、`ScheduledRxEngine` 统一 | `runtime`, `dsp` | **大幅减少失锁重搜期 USRP overflow** | **压低多核 L2 争抢与队列积压毛刺** | — | `tier:unit` + `tier:integration` + `tsan` 并发验证 |
| **Phase R4** | 原生盲搜消 CFO 盲区与 NLOS 能量聚合、空闲槽位估噪+自适应 CIR 降噪、半码片择优与可变抽头、PHR 导频精修、Viterbi→RS 擦除联合译码 | `phy_hrp`, `dsp` | **改善温漂/NLOS/室内多径边界稳定性** | SFD/CIR 路径更精简 | **+2~5 dB 综合波形灵敏度与突发纠错能力** | `tier:unit` + `tier:mc` 低 SNR/CM3/CM4 曲线 + MATLAB 差异对照说明 |
| **Phase R5** | CFO ML FFT 查表、分支无分支 `__m128` Viterbi、FMA 去旋转、取模消除、向量化单音累加 | `phy_hrp`, `dsp` | — | 降低单包均值延迟与 CPU 占用 | — | 全预设编译 + `release-full` / `ci-no-uhd` / `debug-scalar` + 串行 ABBA 基准 |

---

## 2. Phase R1 — P0 正确性与定时锁稳定性止血

### 2.1 R1.1 修复 `PeriodicLockTracker` 野值污染

- **原理说明**：在 `Locked` / `Holdover` 状态中，当单帧到达残差 `std::abs(resid) > cfg_.residual_limit_samples` 且尚未累计到 `cfg_.residual_outlier_count` 次连续野值时，该帧属于偶发误检或短时强多径跳变，**应当被拒绝（仅计数并保持原有预测轨道）**，而不是喂给线性回归拟合器 `learn_`。
- **问题定位**：`lib/phy/hrp/rx/periodic_lock_tracker.cc:351-366`。`Verify` 分支在第 348 行有 `return false;`，而 `Locked`/`Holdover` 分支只累加了 `consecutive_residual_outliers_` 并置 `unlocked = true`，随后直接穿透到第 366 行，执行了 `consecutive_misses_ = 0`、`learn_.push_back(...)` 与 `fit_period_ok()`，直接污染 `t0_exact_` 和 `period_samples_`。
- **实现设计**：
  1. 在 `periodic_lock_tracker.cc:351-366` 的未达阈值分支末尾显式补充 `return false;`（注意保持 `unlocked` 状态跃迁与 `consecutive_residual_outliers_` 计数逻辑不变）。
  2. 核对连续野值达到 `cfg_.residual_outlier_count` 触发重置（unlock）分支时，`learn_`、周期与 `consecutive_misses_` 的清理逻辑是否闭环，防止残留野值带入下一轮 `Verify`。
- **测试验证**：
  - 在 `tests/unit/runtime/qa_uwb_target_lock_core.cc`（属于 `openuwb_test_runtime`）对应 `BOOST_AUTO_TEST_SUITE` 中新增确定性单元测试：在稳定 `Locked` 后注入 1~2 个超过 `residual_limit_samples` 的异常观测，断言：
    1. 返回 `false`；
    2. `t0_exact_` 与 `period_samples_` 逐比特/严格保持不被污染；
    3. 下一帧正常观测到来后立即恢复追踪而不触发失锁。

### 2.2 R1.2 修复 `DelayAutocorrAcquirer` AVX2 与 Scalar 饱和算术不一致

- **原理说明**：UWB 盲搜滑窗能量与延迟自相关在强近场脉冲下可能逼近 `int16_t` 满量程（`±32767`）。由于滑窗采用增量更新 `sum += v - old`，一旦首部入窗（AVX2 饱和路径）与尾部出窗/环回（Scalar 非饱和路径）采用不同舍入/饱和法则，滑窗累加和会产生永久性零点漂移（DC drift），破坏位精确一致性并可能在长时间运行后引发门限异常。
- **问题定位**：`lib/phy/hrp/rx/delay_autocorr_acquirer.cc:58-61`（AVX2 `_mm256_adds_epi16(x, 4) >> 3`，`+32767 -> 4095`）vs `102-105, 131-134`（Scalar `(int(x) + 4) >> 3`，`+32767 -> 4096`）。
- **实现设计**：
  1. 统一 AVX2 与 Scalar（尾部标量与环形缓冲环回路径）的定点缩放定义：
     - **方案 A（推荐，保 AVX2 吞吐）**：将 Scalar 路径统一为 16-bit 饱和加后再右移，即 `std::clamp<int>(int(x) + 4, -32768, 32767) >> 3`（或内联辅助 `sat_add4_shr3(int16_t)`）；
     - 同时确保环形缓冲旧值扣减与新值写入均调用同一压缩函数，彻底消除边界漂移。
- **测试验证**：
  - 在 `tests/unit/phy/` 对应测试套件中新增极限样本测试（含 `+32767, +32766, -32768, -32767` 及跨越环形缓冲边界的长序列），同时在 `dev`（AVX2）与 `debug-scalar`（SCALAR）下验证逐样点完全相等。

### 2.3 R1.3 Fused PHR SECDED 保护对齐、配置契约清理与几何参数去硬编码

- **原理与问题定位**：
  1. **Fused PHR SECDED 过度拒收与尾能量防误纠缺失**：`lib/phy/hrp/rx/demodulator.cc:298-303` 在 `phr.secded_corrected == true` 时直接无条件中止 Fused PHR（即使单比特纠正成功也强行退回/失败）；同时 `decode_phr_biorth_soft()`（`include/openuwb/phy/hrp/rx/detail/stage_decode.h:553-557`）缺失 `phr_secded_parse()`（`stage_phr_payload_decode.cc:226-257`）中的“尾能量防 SECDED 误纠膨胀 `psdu_length`”保护。
  2. **库与 APP 默认配置对齐**：审查 `DemodConfig::RealtimeFastDefault()` 与 `apps/common/bpm_ablation_env.h` 的差异；若在 `RealtimeFastDefault()` 中明确保持 M0 或升级默认档位，需同步文档与测试用例，不破坏既有单测契约。
  3. **死字段与硬编码清理**：清理 `TimingConfig`（`demod_config.h:85-116`）与 `live_rx_session.cc:133-150` 中未消费的死字段（或先标注废弃并从热路径配置映射剥离）；将 `continuous_rx_engine.cc:89-99` 中写死的 `256` SYNC / `8` SFD / `48/65` 改为从 `DemodConfig::frame` 与采样率比例动态计算。
- **实现设计**：
  1. 将 `phr_secded_parse` 的尾能量防误纠逻辑抽为公共辅助函数（放在 `lib/phy/hrp/rx/` `.cc` 中，不写进头文件），供标准路径与 `decode_phr_biorth_soft` 共用；
  2. 放开 `demodulator.cc:298-303` 对合法单比特 SECDED 纠正成功（`secded_uncorrectable == false` 且通过尾能量检验）的 Fused PHR 通行权限；
  3. `try_validate_live_rx_geometry`（`continuous_rx_engine.cc:89-99`）参数化 `sync_repetitions`、`sfd_symbols` 与 `work_rate / native_rate`。
- **Phase R1 验收命令**：
  ```sh
  python3 tools/check_layer_boundaries.py
  env -u LD_LIBRARY_PATH cmake --preset dev
  env -u LD_LIBRARY_PATH cmake --build --preset dev -j
  env -u LD_LIBRARY_PATH ctest --test-dir build/dev -L "tier:unit" -L "domain:phy|domain:runtime" --output-on-failure -j
  ```

---

## 3. Phase R2 — 零分配热路径与 P99 尾延迟消除

### 3.1 R2.1 消除低 SNR 挽救路径与公共热路径的隐藏堆分配

- **原理说明**：实时软基带在工作点附近经常跨过低 SNR 阈值，一旦进入 Viterbi traceback、SECDED 挽救或非 fused 回退，就会瞬间触发数十次 `std::vector` `new/delete`（以及 `std::function` 类型擦除开销）。不仅拖慢单帧 2~4 倍，在多线程 worker 池下还会引发 glibc `ptmalloc` 锁/arena 争抢，直接制造 P99 延迟尖峰。
- **问题定位**：
  - `lib/phy/hrp/rx/stage_fec_viterbi.cc:104-106, 169, 260-261, 323`：`Cl3TrellisTrace`、`vitdec_cl3_{soft,biorth}_trace`、`local_cl3_trellis_flip*` 内部局部创建 `std::vector`；
  - `lib/phy/hrp/rx/stage_fec_secded.cc:206-212, 496-501`：`rescue_payload_{soft,biorth}` 内部局部分配；
  - `lib/phy/hrp/rx/stage_phr_payload_decode.cc:315, 332-333` 等非 fused 路径忽略传入的 `DemodScratch&`；
  - `lib/phy/hrp/rx/stage_sfd.cc` 使用 `std::function`；
  - `DemodResult` 内含 7 个 `std::vector` 成员。
- **实现设计**：
  1. 在 `DemodScratch`（`include/openuwb/phy/hrp/rx/demod_result.h` 或对应内部 scratch 结构体）中新增/复用固定上限工作区：
     - `ViterbiWorkspace`（覆盖 `nsym <= 21` PHR 与最大 payload 1208 symbols 的 `path_metrics`、`survivors`、`candidates` 复用缓冲）；
     - `SecdedRescueWorkspace`（复用 `rs_sym`、翻转候选索引及 LLRs 缓冲）。
  2. 为 `vitdec_cl3_*_trace`、`local_cl3_trellis_flip*`、`rescue_payload_*`、`stage_phr`、`stage_payload_fcs`、`bprf_demod_impl` 传入 `DemodScratch&`（或独立 `Workspace&`），禁止在函数体内构造临时扩容 `std::vector`；
  3. 将 `stage_sfd.cc` 中的 `std::function` 回调改为模板参数或轻量函数指针 + `void*` 上下文；
  4. 为 `RxWorkerPool` 复用的 `DemodResult` 提供 `clear_keep_capacity()`（仅 `.clear()` 不释放底层容量），避免每包重新向操作系统申请结果 vector 内存。

### 3.2 R2.2 修复 `--cir auto` 暴力全链路重跑

- **原理说明**：`openuwb_rx` Python wrapper 默认 `--cir auto`。当 `full` 模式解码失败时，Stage 1（Timing）、Stage 2（CFO 估计与旋转）及 Stage 3（CIR 估计）的结果完全相同，唯一需要重跑的只有 Stage 4（绕过 CIR 滤波器的 `Bypass` 软码片抽取 + PHR/Payload 译码）。
- **问题定位**：`lib/runtime/rx/rx_burst_processor.cc:140-147` 在首次失败后重新调用完整的 `demodulate_burst()`，白白浪费前 3 个阶段的全部算力并造成延迟瞬间翻倍。
- **实现设计**：
  1. 在 `openuwb::hrp::rx` 新增接口 `demodulate_from_cir()`（声明于 `include/openuwb/phy/hrp/rx/demodulator.h`，实现于 `lib/phy/hrp/rx/demodulator.cc`）：接收已有的 `rx`、`TimingResult`、`CfoResult`、`CirResult` 与 `DemodScratch&`，仅重设 `CirConfig::soft_chip_mode = Bypass` 后执行 Stage 4（SFD/PHR/Payload）。
  2. 修改 `RxBurstProcessor`（`lib/runtime/rx/rx_burst_processor.cc:140-147`），`--cir auto` 回退时调用 `demodulate_from_cir()`，将回退开销压缩至 < 30%。

### 3.3 R2.3 消除每包 `std::ostringstream` 与高频 `steady_clock::now()` 调用

- **实现设计**：
  1. **日志格式化零分配**：将 `lib/runtime/rx/rx_worker_pool.cc:381-390` 的每包 `std::ostringstream` 改为 worker 线程内复用的 `std::string` + `std::snprintf` / `std::to_chars`，保持 `stdout` 输出逐字符完全一致；
  2. **诊断计时门控**：将 `stage_cmf_softchips.cc`、`stage_phr_payload_decode.cc` 等热路径内 20–30+ 次细粒度 `std::chrono::steady_clock::now()` 封装为轻量条件计时宏/辅助函数（仅在启用阶段级诊断统计时采集），平时避免高频 vDSO 系统时钟读取开销。
- **Phase R2 验收**：
  - 运行 `asan-ubsan` 预设验证无内存错误；
  - 新增/扩展 `qa_uwb_rx_fused_cmf.cc`（在 `openuwb_test_runtime`）中的“热路径零新分配”测试（重载/hook 局部计数或验证 `DemodScratch` 二次调用后各 buffer `capacity()` 不增长）以及 `--cir auto` 复用一致性测试（验证 `demodulate_from_cir()` 结果与全量重跑逐比特相等）。

---

## 4. Phase R3 — 内存层级优化与收流主线程解耦

### 4.1 R3.1 `RxBurstProcessor` 两阶段 / 分块 65/48 重采样

- **原理说明**：当前每次处理突发窗口时，`RxBurstProcessor`（`lib/runtime/rx/rx_burst_processor.cc:75-77`）先把整窗 ~460k `sc16` 无条件重采样为 ~620k `cf32`（约 4.9 MB `work_`，再叠加 `scratch.derotated` 约 4.9 MB），总工作集近 10 MB，远远超出单核 L2（通常 256 KB–1 MB）并频繁驱逐 L3。同时对于空窗口、短帧（如 16–32 B）或 `stop_after_sfd` / `stop_after_cir` 场景，40%–70% 的重采样算力被彻底浪费。
- **实现设计**：
  1. **两阶段按需重采样（Two-Stage Resampling）**：
     - **Stage A（头段窗口）**：仅对 `SYNC + SFD + PHR` 所需跨度（及前导 `pulse_halo` / FIR 历史延迟 `tap_count`）执行 65/48 重采样；估算总重采样样点数约 60k–90k `cf32`（~500–700 KB，稳稳留在单核 L2/L3 内）；
     - 执行 Timing → CFO → CIR → SFD → PHR；若失败或配置 `stop_after_sfd`/`stop_after_cir`，**直接返回**，跳过后续全部重采样与去旋转；
     - **Stage B（Payload 续接窗口）**：根据 PHR 译出的精确 `psdu_length` 和 `data_rate_mbps`，计算精确需要的末端样点位置 `needed_end_work`，利用保存的 `Resampler65To48` 滤波器历史状态（确保跨块相位与多相分支连续、逐样点零误差），仅重采样 Payload 所需区间；
  2. **逐样点等价性保证**：封装 `Resampler65To48::resample_chunk(...)` 状态推进测试，确保分段重采样输出与一次性整窗重采样逐比特相等（`0` 误差）。

### 4.2 R3.2 解耦 `ContinuousRxEngine::run()` 单线程过载

- **原理说明**：在 `737.28 MS/s`（`2.95 GB/s`）流率下，[continuous_rx_engine.cc](file:///home/junqima/workspace/openUWB/lib/runtime/rx/continuous_rx_engine.cc#L415-L558) 在单一循环里串联执行：UHD `recv` → `FixedToneCancel` → Ring 写入 → `FoldedPreambleAcquirer` 盲搜 → `PeriodicLockTracker` 调度 → `ring -> job.iq` `std::copy_n`（`rx_worker_pool.cc:334-338`）。盲搜或大块拷贝一旦抖动，USRP 内部 FIFO 就会溢出（`O` overflow），造成无法恢复的整段丢包。
- **实现设计**：
  1. **Ingest 线程轻量化（硬实时收流面）**：仅保留 `rx_stream::recv` → 可选 `FixedToneCancel`（纯流式 AVX2，固定延迟）→ 写入双缓冲/无锁 Ring Buffer 并更新原子写指针 `write_sample_idx`；严禁在该线程做盲搜、OLS 拟合或大块 `std::copy_n`；
  2. **Acq/Dispatch 线程独立化**：独立扫描线程以原子游标读取 Ring 窗口执行 `FoldedPreambleAcquirer` 盲搜与 `PeriodicLockTracker` 调度，将锁定窗口元数据 `{start_idx, len, track_id}` 投递至 Worker 池；
  3. **零拷贝或 Worker 侧读取**：Worker 直接在读取窗口前拷贝自身所需 `sc16` 切片（配合足够安全的 Ring 安全余量 `ring_guard_samples` 与序号/epoch 校验防覆盖），将 `std::copy_n` 分摊到多核 Worker 并行执行，彻底释放 Ingest 线程时间预算。

### 4.3 R3.3 统一 `ScheduledRxEngine` 至 `RxBurstProcessor`

- **问题定位**：`lib/runtime/rx/scheduled_rx_dsp_worker.cc:58-160` 仍绕过 `RxBurstProcessor`，且存在 `../testdata/` 相对路径探测。
- **实现设计**：复用 `RxBurstProcessor` 处理定时突发窗口，移除硬编码的 `../testdata/` 相对路径回退，使连续流与定时接收共享同一套零分配、两阶段重采样管道。
- **Phase R3 验收**：
  - `tsan` 预设下并发收流/盲搜/Worker 池无 Data Race；
  - `dev` 预设下 `tier:unit;domain:runtime|domain:dsp` 全绿，且分段重采样 vs 整窗重采样逐样点一致。

---

## 5. Phase R4 — UWB 物理层波形红利深度释放

> **核心原则**：IEEE 802.15.4a/z HRP UWB 的物理本钱在于 **500 MHz 超宽带稀疏多径解析能力**、**Ipatov 三元前导码零旁瓣正交性**、**BPM-BPSK 空闲半符号/保护间隔时间结构** 以及 **高扩频增益导频段（SFD/PHR）**。本阶段逐一补齐当前未充分利用的物理层红利。

### 5.1 R4.1 原生速率（`737.28 MS/s`）Ipatov 盲搜升级

- **原理与现存缺陷**：
  1. **CFO `±246 kHz` 相干叠加盲区**：`folded_preamble_acquirer.cc:123-138` 将 `k_coh = 4` 个周期约 `4 µs`（$T_{\text{coh}} \approx 4 \times 1.0176\text{ µs} \approx 4.07\text{ µs}$）无旋转直接累加，频率响应 $\left|\frac{\sin(\pi f_{\text{cfo}} T_{\text{coh}})}{4 \sin(\pi f_{\text{cfo}} T_{\text{coh}}/4)}\right|$ 第一零点位于 $\pm \frac{1}{4.07\text{ µs}} \approx \pm 246\text{ kHz}$。CH5（6.49 GHz）/ CH9（7.99 GHz）在 `±40 ppm` 晶振预算下频偏可达 `±260~±320 kHz`，刚好落入盲区；
  2. **NLOS 单滞后峰值 PAR 损失 4–7 dB**：`power_stats()`（`:436-452`）仅取单点峰值与背景比，忽略了 CM3/CM4 密集多径将能量分散在 10–30 ns 窗口内的物理事实；
  3. **非整数周期截断与码片量化**：`750.2769` 截断为 `750`（`delay_autocorr_acquirer.h:41`）及 `llround(8 * c * 48 / 65)`（`:585-588`）引入 `±0.68 ns` 相位误差，破坏 Ipatov 零旁瓣。
- **修改设计与实现**：
  1. **消盲区（Multi-CFO 假设 / 差分非相干合并）**：对折叠相关结果增加 **3 路/5 路频偏假定旋转枝**（例如覆盖 $f_{\text{cfo}} \in \{0, \pm 180, \pm 360\}\text{ kHz}$ 的复旋转后相干叠加，或对相邻 symbol 相关结果做共轭延迟自相关 $\sum_m r_m r_{m-1}^*$ 消除载波相位旋转）；由于计算在折叠后的 `750` 点长度上进行，多假定枝的额外开销极小（< 5 µs）；
  2. **NLOS 多径能量窗 PAR**：在相关功率谱上用宽度约 `W_mp`（覆盖 16–24 ns，即 12–18 个 `737.28 MHz` 样点）的滑窗求和能量 $E_{\text{win}}(n) = \sum_{k=0}^{W_{\text{mp}}-1} |R(n+k)|^2$ 替代单点峰值计算 PAR，与既有 `power_stats()` 保持配置开关对照；
  3. **分数周期滑窗相位插值**：对于 `N_fold = 750.2769`，每跨 `~3.6` 个符号（累计漂移满 1 sample）在折叠缓冲地址做 +1 样点滑移校正（或两抽头线性分数插值），保住多符号相干累积时的 Ipatov 零旁瓣主峰。

### 5.2 R4.2 利用 BPM-BPSK 空闲时隙估计带内噪声方差 $\hat{\sigma}_n^2$ 与自适应 CIR 降噪

- **原理与现存缺陷**：
  1. **空闲时隙天然零信号**：BPM-BPSK 每个符号有 1 个脉冲突发（1/8 符号）和 1 个保护间隔 + 未选中的另一半符号。扣除多径拖尾保护窗后，超过 60% 的样点只含**纯带内热噪声与实时窄带/脉冲干扰**；
  2. **现有 `denoise_cir_taps` 存在严重有偏估计**：`stage_cmf_softchips.cc:1457-1468` 取 CIR 最弱一半抽头（`tap_count / 2 = 19`）估算底噪，在多径较长时把真实微弱多径当成噪声，且默认 `tap_denoise = false`。
- **修改设计与实现**：
  1. **带内实时噪声方差与干扰检测**：在 PHR / Payload（或 SYNC 帧间保护间隔/SFD 空闲期）抽取已知未发射脉冲的半符号/保护带样点计算 $\hat{\sigma}_n^2$（采用中位数 MAD 或截断均值抵抗突发脉冲干扰）；
  2. **自适应软阈值 CIR 降噪（升级 `tap_denoise`）**：利用实时 $\hat{\sigma}_n^2$ 对 `cir_filter_taps` 实施自适应缩减/硬软门限（如 $|h_i|^2 < \tau \cdot \hat{\sigma}_{\text{cir}}^2$ 置零或 Wiener 收缩），既消除高 SNR 下误删有效弱径的风险，又在低 SNR 下大幅抑制噪声抽头合并损失；
  3. **精确 LLR 缩放与符号级突发干扰降权**：将估计的 $\hat{\sigma}_n^2$（及逐符号空闲时隙瞬时能量异常比）接入 `bprf_demod` / 联合 ML 度量缩放，对受突发同频脉冲污染的符号自适应降权送入 Viterbi。

### 5.3 R4.3 半码片相位择优、解除 `38 taps` 硬耦合与复数 CIR 保留

- **问题定位**：
  - `stage_cmf_softchips.cc:67-68` 固定从 `chip_start = start + post - 1` 按 `spc = 2` 抽取，从未检验 `chip_start ± 1`（半码片/1 ns 偏移）的能量占比；
  - `38 taps`（`pre=8, post=30`）硬编码耦合在 `demod_config.h:137-138`、`cir_fir_simd.h:52` 与 `stage_cmf_softchips.cc:712`（超出 30 ns 的室内 NLOS 多径被截断成符号间干扰 ISI，改动抽头数还会掉回慢速标量路径）；
  - `stage_cmf_prepare.cc:627` 在 `out.cir_values[i] = values[i].real()` 丢弃了虚部。
- **修改设计与实现**：
  1. **半码片相位择优**：在 Stage 3 CIR 估计或 Stage 4 抽取前，利用精细 CIR 主峰质心偏移（判断最大能量落于偶样点还是奇样点），动态选择最佳 1-sample 起始相位（`chip_start` 偏移 `0` 或 `+1`），无需对全部码片翻倍卷积；
  2. **泛化 SIMD CIR 卷积内核**：在 `include/openuwb/phy/hrp/rx/detail/cir_fir_simd.h` 将硬编码 `38` 抽头特化推广为按 8-tap 块展开的通用 AVX2 累加内核（支持如 `16..64` 抽头配置不掉回慢路径），同时在 `CirResult` 中保留完整复数 CIR `std::vector<std::complex<float>>`（向后兼容现有实部字段）；
  3. **基于 CIR 能量分布的动态窗长建议（可选配置）**：支持在长多径环境配置 `post_samples = 48~56`（~48–56 ns）而不触发性能回退。

### 5.4 R4.4 低开销 SFD+PHR 导频精修与软加权载荷相位跟踪

- **原理与现存缺陷**：PHR 扩频增益（64 chips）比 6.81 Mbps Payload（8 chips）高出 **9 dB**；SFD + PHR 共计超过 `30 µs` 的已知高信噪比参考信号，完全可用于精修进入 Payload 前的残余 CFO（斜率）与静态载波相偏（截距）。原 `phr_phase_refine` 之所以耗时 ~40 µs 且收益受限，是因为重跑冗余相关性且未与二阶软跟踪结合；而原 `bpm_ddpll` 使用硬判决符号跟踪，低 SNR 下易发生 `π` 周跳（cycle slip）。
- **修改设计与实现**：
  1. **零重算 PHR 导频精修**：直接复用 `stage_phr_fused_cmf` 已经产出的逐符号复相关值 `z0[s], z1[s]`（`stage_phr_payload_decode.cc:448` 已有现成产出）与 SECDED 校验通过后的已知比特重构参考符号 $d_s \in \{\pm 1\}$，做一维复加权线性回归估算残余载波角频率 $\Delta \hat{\omega}$ 与初相 $\hat{\theta}_0$（耗时 < 2 µs，彻底取代 ~40 µs 重算）；
  2. **软判决加权二阶相位跟踪环（Soft-Decision PLL）**：替换 `stage_cmf_softchips.cc:1246-1287` 的硬判决相位误差提取，改用软权重 $\tanh(\cdot)$ 或 SNR 自适应置信门限加权相位误差，并对二阶环路增益施加阻尼上限，从机理上消除低 SNR 下 `π` 周跳风险。

### 5.5 R4.5 Viterbi → RS(63,55) 擦除联合译码与多速率分发补全

- **原理与现存缺陷**：
  1. 当前卷积码（CL=3）Viterbi 吐出硬比特，直接切掉所有可靠性信息送给 RS(63,55)。纯纠错 RS(63,55) 最多纠 $t=4$ 个错码元（6-bit 符号）；而若引入**擦除（Erasure）标记**，RS 纠错边界扩展为 $2t + e \le 8$，突发衰落/瞬时干扰下最多可同时修复 **8 个擦除码元**；
  2. `stage_phr_payload_decode.cc:260` 解出了 `phr.data_rate_mbps`，但后续 Payload 解调却硬编码按 6.81 Mbps（`cpb=8, cps=64`）分发。
- **修改设计与实现**：
  1. **Viterbi 软可靠性输出与擦除标记生成**：在 `stage_fec_viterbi.cc` 计算每 6-bit RS 符号内最薄弱比特的 ACS 路径度量差（SOVA 近似或窗口最小分支度量差 $\Delta M_{\min}$），选出置信度最低的 $e \le 4$（或动态门限超限、至多 6 个）低可靠 RS 符号作为候选擦除位置 `erasure_pos[]`；
  2. **RS(63,55) 擦除+纠错联合译码（Forney/BM 扩展）**：在 `stage_fec_rs.cc` 中实现标准擦除定位多项式 $\Gamma(x) = \prod_{k \in E}(1 - x \alpha^{j_k})$ 与修正伴随式 $\tilde{S}(x) = S(x)\Gamma(x) \bmod x^8$，执行 Berlekamp-Massey 求解残余错误并由 Forney 统一算出错误与擦除值；保留“先尝试纯硬判决 RS（若已成功直接返回以保持零误纠正风险），失败时再启动 Viterbi 擦除联合挽救”的两级策略；
  3. **多速率分发支持**：在 `stage_phr_payload_decode.cc` 根据 `phr.data_rate_mbps` 正确映射 `0.85 Mbps` / `6.81 Mbps`（至少确保非 6.81 Mbps 帧按标准 `cpb`/`cps` 正确解调或给出明确错误码而非静默错解）。
- **Phase R4 验收**：
  - `tier:unit` (`domain:phy`) 覆盖：盲搜 ±260 kHz 频偏捕获、NLOS 多径 PAR、自适应降噪（高/低 SNR 与长多径无退化）、SFD/PHR 导频精修、RS(63,55) `t=2, e=4` 与 `e=8` 擦除纠错；
  - `tier:mc`（`ctest --preset mc` 或 `-L "tier:mc"`）对比 CM1/CM3/CM4 与 AWGN 下的 FER/PER 曲线，记录收益数据；
  - 明确列出本阶段未执行的 MATLAB 逐样点交叉验证项（如原生自适应降噪、擦除联合译码与参考 MATLAB 链路的差异边界）。

---

## 6. Phase R5 — SIMD 微内核与跨预设最终验收（可选增强）

### 6.1 热点 SIMD 与算子清理（纯等价提速）

1. **`stage_cfo_ml.cc`**：将每次动态 `sin/cos` 与双精度乘推演的 `fft_radix2_inplace`（`:48-80, 251-321`）替换为预计算单精度旋转因子 LUT，配合最多 3~4 步精化替代 15 步标量牛顿迭代；
2. **`stage_cfo_sfd.cc`**：`derotate_block_anchored`（`:338-361`）使用单精度 FMA 复数旋转内核与相位周期重锚定；
3. **`stage_fec_viterbi.cc`**：CL=3（仅 4 个状态）用 `__m128` 实现无分支 4 状态并行 ACS + 4-bit packed 回溯表（`:59-95`）；
4. **`stage_timing.cc`**：`align_and_merge_blocks`（`:317-330`）用条件减法/滑移索引消除循环内 ~17,000 次 64-bit 取模除法 `(j % m + m) % m`；
5. **`uwb_fixed_tone_cancel_core.cc`**：向量化 `add_training_samples`（`:495-500`）标量复累加循环。

### 6.2 全仓交付与跨预设最终验收门禁

仅在全部开发阶段收口或准备合入时执行完整跨预设门禁：

```sh
# 1. 分层依赖边界静态检查
python3 tools/check_layer_boundaries.py

# 2. release-full 与 ci-no-uhd 全量构建与全量 CTest（无硬件环境排除 device）
env -u LD_LIBRARY_PATH cmake --preset release-full
env -u LD_LIBRARY_PATH cmake --build --preset release-full -j
env -u LD_LIBRARY_PATH ctest --test-dir build/release-full -LE "tier:device|tier:legacy" --output-on-failure -j

env -u LD_LIBRARY_PATH cmake --preset ci-no-uhd
env -u LD_LIBRARY_PATH cmake --build --preset ci-no-uhd -j
env -u LD_LIBRARY_PATH ctest --test-dir build/ci-no-uhd -LE "tier:device|tier:legacy" --output-on-failure -j

# 3. AVX512 与 Debug-Scalar 一致性验证
env -u LD_LIBRARY_PATH cmake --preset release-avx512
env -u LD_LIBRARY_PATH cmake --build --preset release-avx512 -j

env -u LD_LIBRARY_PATH cmake --preset debug-scalar
env -u LD_LIBRARY_PATH cmake --build --preset debug-scalar -j
env -u LD_LIBRARY_PATH ctest --test-dir build/debug-scalar -L "tier:unit" --output-on-failure -j

# 4. 若改动了公共头文件、CMake 导出或安装规则：
env -u LD_LIBRARY_PATH bash tests/integration/install_consumer/run_native_install_consumer.sh
```

**ABBA 串行性能对照协议**（有性能/延迟对比需求时执行）：
- 固定单核/物理核绑核与 CPU governor，对优化前基线（A）与优化后分支（B）按 `A → B → B → A` 串行回放同一份真实采集 `.cfile` / `sc16` 录包；
- 分别记录 Git Commit、CPU 型号、ISA、构建预设、Worker 数、样本总量、P50/P95/P99 处理延迟、Overflow 计数、完整帧 FCS 成功率（严禁把 SFD-only 进锁或前导种子数混淆为 FCS 成功率）。

---

## 7. OpenCode 执行纪律与交接 Prompt 模板

### 7.1 执行纪律

1. **逐阶段推进，禁止跨阶段混改**：每完成一个 Phase（如 R1）即运行该阶段验收测试并做一次干净 Git 提交，确认通过后再进入下一 Phase；
2. **先基线后修改**：进入 Phase R2 / R3 / R4 前先在当前环境运行一次快速单元测试与基准录包统计，保存基线数值；
3. **遇到以下情况立即停止并反馈**：
   - 修改引发既有 `tier:unit` / `tier:integration` 任何 Boost.Test 容差断言失败且非已知 Bug 修复；
   - `tools/check_layer_boundaries.py` 报错（出现逆向跨层依赖）；
   - `qa_live_dw3000_console.py` 因输出格式变动失败。

### 7.2 可直接交给 OpenCode 的启动 Prompt

```text
请严格阅读并执行以下两个文档中的方案与约束：
1. 仓内规范：AGENTS.md
2. 评审依据：docs/design/UWB_RX基带信号处理与软基带性能深度评审_2026-12-09.md
3. 本次执行方案：docs/dev-plans/OpenCode执行方案_UWB_RX稳定性延迟治理与波形红利释放_2026-12-09.md

执行要求：
- 先从 Phase R1 开始执行，完成 R1 的全部修改、新增单元测试与验收命令（所有 cmake/ctest 必须带 `env -u LD_LIBRARY_PATH` 前缀）后，提交独立 commit 并向我汇报 R1 结果与测试输出；
- 严禁放宽任何既有 Boost.Test 容差，严禁在公共头文件写入大段非模板实现，严禁破坏层间单向依赖（每次提交前运行 `python3 tools/check_layer_boundaries.py`）；
- 新单测必须遵循 Test Architecture v2，合入 `tests/CMakeLists.txt` 对应域聚合目标（`openuwb_test_phy` / `openuwb_test_runtime` / `openuwb_test_dsp`）并使用 `BOOST_AUTO_TEST_SUITE(...)`；
- 在我确认 Phase R1 结果后，再按同样节奏依次推进 Phase R2 → R3 → R4。现在请先开始 Phase R1。
```
