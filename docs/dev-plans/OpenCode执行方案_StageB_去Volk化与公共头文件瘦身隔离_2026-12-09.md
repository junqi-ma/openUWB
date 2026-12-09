# OpenCode 执行方案：Stage B 去 Volk 化与公共头文件瘦身隔离（2026-12-09）

## 1. 文档信息与重构目标

- **前置基线**：`main` 分支 `7d57ea9`（已完成 Stage A 构建规范化、CI 门禁与开源门面治理）。建议基于最新 `main` 切出独立工作分支 `refactor/stage-b-volk-and-public-headers`（或按子阶段分 PR 合入）；**未经用户明确指令，不自动执行 `git push`**。
- **阶段定位**：本方案对应 [开源工程化审视与后续重构路线图（2026-12-09）](../design/开源工程化审视与后续重构路线图_2026-12-09.md) 的 **Stage B**——在不改变 DSP/PHY/SIC/Sensing 算法核数值行为与 `openuwb_rx` 既有契约的前提下，彻底剥离 `libvolk` 依赖、消除公共头文件中的 `<immintrin.h>` 与重型非模板实现、收口安装面，并将 `DemodResult`/`TimingResult` 的生产输出与实验诊断遥测拆离。
- **四个子阶段（严格按 B1 → B2 → B3 → B4 顺序推进，每阶段独立 commit、独立验收）**：
  1. **Phase B1 — 彻底去 Volk 化**：在 `openuwb_dsp` 中提供受 `UWB_SIMD` 控制的自有向量原语替换全部 6 类 Volk 运行时调用及 1 处对齐查询，移除 `Volk::volk` / `find_package(Volk)` 依赖，修复 `UWB_SIMD=SCALAR` 纯净度，并在 `tools/check_layer_boundaries.py` 新增 `[VOLK]` 静态门禁。
  2. **Phase B2 — 公共头去 `<immintrin.h>` 与安装面显式化收口**：将 7 个已安装公共头中的 `<immintrin.h>` 与 SIMD 实现体下沉至 `lib/` 或 `detail/`，将 `include/openuwb/CMakeLists.txt` 改为显式公共头文件清单，并加固 `[PUBLIC_INTRIN]` 与 `install_consumer` 无 AVX2 旗标编译断言。
  3. **Phase B3 — 重型非模板公共头实现下沉 `.cc`**：将 `echo_multitx.h`、`uhd_config.h`、`preamble_sic_core.h`、`sic_unified.h`（合计约 2777 行）的非模板方法体与辅助函数下沉至 `lib/radio/` 与 `lib/sic/` 编译单元。
  4. **Phase B4 — `DemodResult` / `TimingResult` 生产结果与实验遥测拆分**：将 `TimingResult` 收敛为紧凑 POD 生产结构（无 `std::vector` 成员与 30+ 实验探针），实验计数器与峰数组诊断迁入独立的 `DemodDiagnostics`，热路径传 `nullptr` 时零额外开销，同时保持 `openuwb_rx` stdout 协议逐字节一致。

### 1.1 不可突破红线

1. **零数值退化**：不放宽任何既有 QA 容差；Phase B1 与 Phase B4 必须补跑 `-L heavy` 低 SNR 网格回归，确认指标不退化。
2. **严格单向依赖 DAG**：保持 `support → dsp → phy_hrp → {sic,sensing}`、`runtime → phy_hrp + sic + sensing + radio`，只有 `openuwb_radio` 可链接 UHD。
3. **SIMD 与构建约定**：
   - 保持 `cmake/Modules/UwbSimd.cmake` 编译期 ISA 一致性，禁止 `-march=native`；
   - 所有 `cmake` / `ctest` 命令统一前缀 `env -u LD_LIBRARY_PATH`；
   - AVX-512 指令严格隔离在 3 个白名单 TU 内（通过 `tools/check_avx512_isolation.py` 校验，不新增第 4 个 AVX-512 TU）。
4. **下游与 CLI 契约稳定**：保持 `openuwb_rx` 默认 `--sic off` 零分配与既有 `stdout` 协议逐字节一致（受 `tools/rx/qa_live_dw3000_console.py` 锁定）。
5. **证据边界诚实**：本方案验收均为纯软件/编译/静态检查/Sanitizer/离线回放验证，不声称硬件上板结论；仅在明确执行串行 ABBA 时才报告性能数据。

---

## 2. Phase B1 — 彻底剥离 `libvolk`（零外部数学库依赖）

### 2.1 全仓 Volk 调用清单与替换映射

基于 `main@7d57ea9` 实测，全仓仅使用以下 6 类 Volk 算子与 1 处对齐查询：

| Volk 符号 | 现有调用点 | 替换方案（`openuwb::dsp`） |
| :--- | :--- | :--- |
| `volk_32fc_x2_conjugate_dot_prod_32fc` / `_u` | `include/openuwb/dsp/cir_fir_simd.h`<br>`include/openuwb/dsp/matched_filter.h`<br>`include/openuwb/phy/hrp/common/sync_kernels.h`<br>`lib/sic/parametric/polyphase_delay.cc`<br>`lib/sic/parametric/preamble_estimate.cc`<br>`tests/unit/sic/qa_uwb_discrete_cir_estimator.cc` | `openuwb::dsp::conjugate_dot_cf32(a, b, n)` |
| `volk_32fc_x2_multiply_32fc` | `include/openuwb/phy/hrp/rx/detail/stage_cfo.h`<br>`lib/sic/parametric/preamble_apply.cc`<br>`tests/benchmarks/fullpacket_segment_diagnostics.cc`<br>`tests/unit/phy/qa_uwb_cfo_derotate.cc` | `openuwb::dsp::mul_cf32(out, a, b, n)` |
| `volk_32fc_s32fc_multiply_32fc` | `include/openuwb/phy/hrp/rx/detail/stage_cfo.h`<br>`lib/sic/parametric/preamble_apply.cc`<br>`tests/benchmarks/fullpacket_segment_diagnostics.cc`<br>`tests/unit/phy/qa_uwb_cfo_derotate.cc` | `openuwb::dsp::scale_cf32(out, in, scalar, n)` |
| `volk_64f_convert_32f` | `lib/sic/parametric/preamble_apply.cc`<br>`tests/benchmarks/fullpacket_segment_diagnostics.cc` | `openuwb::dsp::convert_f64_to_f32(out, in, n)` |
| `volk_32f_x2_interleave_32fc` | `lib/phy/hrp/tx/modulator.cc`（连带评估清除 `include/openuwb/phy/hrp/tx/modulator.h:111` 的全零缓冲 `iq_im`） | `openuwb::dsp::interleave_f32_to_cf32(out, re, im, n)`（纯实部写入时直接 `re → (re, 0)`） |
| `volk_32f_s32f_multiply_32f` | `include/openuwb/dsp/rational_resampler.h` / `lib/dsp/resampler_core_impl.h` | `openuwb::dsp::scale_f32(out, in, scalar, n)`（或直接收敛到自有 AVX2/SCALAR FIR 核） |
| `volk_get_alignment` | `apps/tools/uwb_uhd_sc16_capture.cc` | 替换为固定 32/64 字节对齐常量或标准 `alignof` |

### 2.2 自有向量原语设计与数值精度要求

1. **新增模块**：
   - 新增公共声明头 `include/openuwb/dsp/vec_ops.h`：仅放纯 C++17 类型与 `UWB_API` 函数声明，**严禁** `#include <immintrin.h>`。
   - 新增实现文件 `lib/dsp/vec_ops.cc`：加入 `lib/dsp/CMakeLists.txt` 的 `openuwb_dsp`（经 `uwb_simd_apply(openuwb_dsp)` 受控编译）。
   - **AVX-512 约束**：若提供 AVX-512 路径，统一合入已有白名单 TU `lib/dsp/simd_kernels_avx512.cc`，**不新增**第 4 个 AVX-512 编译单元，保持 `SIMD_AVX512_WHITELIST` 与 `tools/check_avx512_isolation.py` 白名单不变。
2. **严格服从 `UWB_SIMD` 门禁**：
   - `UWB_SIMD=SCALAR` 时，所有 6 个原语严格走纯标量 C++ 循环，彻底解决 `cmake/Modules/UwbSimd.cmake:18-19` 中“VOLK 运行时派发不受 `UWB_SIMD=SCALAR` 控制”的历史缺口，同步更新该注释。
   - `UWB_SIMD=AVX2` / `AVX512` 时走受控 SIMD 路径。
3. **浮点归约精度**：
   - `conjugate_dot_cf32` 在长向量累加下与 VOLK 可能有 1–2 ULP 差异；采用多累加器/成对归约设计，确保通过全部既有 QA 容差，**禁止放宽任何既有测试容差**。

### 2.3 旧枚举、命名与构建依赖清理

1. **清除 VOLK 核选项与旧命名**：
   - `include/openuwb/dsp/rational_resampler.h` & `lib/dsp/resampler_core_impl.h`：移除 `FirKind::Volk`、`enable_volk_kernel()`、`fir_volk()` 与 `volk_macroblock` / `volk_legacy` 默认名，默认核按构建后端落到 `avx2`/`avx512`/`scalar` macroblock；同步更新 `tests/unit/dsp/qa_uwb_rational_resampler_core.cc`、`tests/unit/dsp/qa_uwb_rational_resampler_m2a.cc`。
   - `include/openuwb/dsp/cir_fir_simd.h`：移除 `Kernel::Volk` 与 `dot_volk()`；`include/openuwb/phy/hrp/rx/detail/stage_timing.h` 移除 `volk_complex_` 命名；同步更新 `tests/unit/phy/qa_uwb_demod_core_kernel_grid.cc` 与 `tests/unit/phy/qa_uwb_demod_core_cir_pipeline.cc`。
   - `include/openuwb/support/kernel_backend.h` & `lib/support/kernel_backend.cc`：更新关于 D3 CFO 旋转由 VOLK 托管的过时注释。
2. **CMake 与导出配置文件清理**：
   - `CMakeLists.txt`：删除 `find_package(Volk REQUIRED)`。
   - `lib/support/CMakeLists.txt`：将 `target_link_libraries(openuwb_support PUBLIC Volk::volk Threads::Threads)` 改为 `Threads::Threads`。
   - `tests/CMakeLists.txt:514`：删除 `Volk::volk`。
   - `cmake/Modules/OpenUWBConfig.cmake.in`：删除 `find_dependency(Volk)` 及注释中的 `VOLK`。
   - `tests/integration/install_consumer/run_native_install_consumer.sh`：移除 `VOLK_INC` 探测与参数传递。
   - `.github/workflows/ci.yml`：移除 apt 安装 `libvolk2-dev`（证明非 UHD 构建仅依赖 C++17 标准库与 `Threads`）。
3. **新增 `[VOLK]` 静态门禁**：
   - 在 `tools/check_layer_boundaries.py` 新增 `[VOLK]` 检查：扫描 `CMakeLists.txt`、`cmake/`、`include/`、`lib/`、`apps/`（剥离注释或按符号/头文件匹配），禁止出现 `volk/volk.h`、`Volk::volk`、`find_package(Volk`、`volk_32f`、`volk_64f`、`volk_get_alignment`。

### 2.4 Phase B1 验收

- `python3 tools/check_layer_boundaries.py` 通过（含 `[VOLK]` 负例校验）。
- `git grep -n -i "volk" -- CMakeLists.txt cmake/ include/ lib/ apps/` 为空。
- `dev-avx2`（含 `-L rx_sic`、`-L sensing`、`-L heavy`）、`no-uhd`、`scalar-debug` 全量单测通过；`native-avx512` 编译 + `tools/check_avx512_isolation.py` 通过；`install_consumer`（无 Volk 依赖）通过。

---

## 3. Phase B2 — 公共头去 `<immintrin.h>` 与安装面显式化收口

### 3.1 7 个目标公共头逐一处置方案

基于 `main@7d57ea9` 扫描结果，`include/` 中共有 7 个非 `detail/` 公共头包含 `<immintrin.h>`（另有 `phy/hrp/rx/detail/stage_cfo.h` 已排除在安装目录之外）：

| 公共头文件 | 现状行数 | 处置策略 | 迁移去向 / 下游影响 |
| :--- | ---: | :--- | :--- |
| `include/openuwb/dsp/rational_resampler.h` | 822 | 保留公共声明与 `extern template`，剥离 `<immintrin.h>` 与 `__m256` 内联核 | SIMD 内联实现迁入 `lib/dsp/resampler_core_impl.h` |
| `include/openuwb/dsp/resampler_transposed.h` | 250 | 保留 ISA 无关类声明与 `extern template`，剥离 `<immintrin.h>` | SIMD 实现迁入 `lib/dsp/uwb_resampler_transposed.cc`（及 `uwb_resampler_transposed_avx512.cc`） |
| `include/openuwb/dsp/cir_fir_simd.h` | 398 | 纯内部 SIMD 核，移出公共安装面 | 迁入 `include/openuwb/dsp/detail/cir_fir_simd.h`（不安装）或 `lib/dsp/internal/`；仅 `detail/stage_cir_cmf.h`、基准与单测引用 |
| `include/openuwb/dsp/matched_filter.h` | 60 | Phase B1 去 Volk 后本身无 intrinsics，改为转发 `vec_ops.h` | 保留为轻量 ISA 无关公共头 |
| `include/openuwb/dsp/sliding_energy.h` | 531 | 公共头只留纯 C++17 `UWB_API` 声明（被 `energy_preamble_detector.h`、`radar_cir_estimator.h` 等跨层头引用） | 全部内联 AVX2 实现下沉 `lib/dsp/sliding_energy.cc` |
| `include/openuwb/phy/hrp/common/sync_kernels.h` | 1161 | **重点依赖**：`demod_scratch.h:5` 与 `discrete_cir_sic.h:45` 均包含它。公共头仅留跨层所需的类型/常量/`UWB_API` 声明（零 `<immintrin.h>`） | 内联 AVX2 核下沉 `lib/phy/hrp/common/sync_cir_core.cc`（或新增 `sync_kernels.cc`）；纯内部细粒度核迁入 `phy/hrp/rx/detail/` 或 `lib/phy/hrp/internal/` |
| `include/openuwb/phy/hrp/rx/acq/delay_autocorr_acquirer.h` | 243 | 剥离 `<immintrin.h>` 与 AVX2 实现体，公共头仅留类声明与 `UWB_API` 方法签名 | 实现下沉至 `lib/phy/hrp/rx/delay_autocorr_acquirer.cc`（加入 `openuwb_phy_hrp`） |

### 3.2 安装清单显式化与自动化断言

1. **改造 `include/openuwb/CMakeLists.txt`**：
   - 将当前 `install(DIRECTORY ... FILES_MATCHING PATTERN "*.h" ... EXCLUDE)` 替换为**显式公共头文件清单**（按 `support/`、`dsp/`、`phy/hrp/`、`sic/`、`sensing/`、`radio/`、`runtime/` 分组列出 `install(FILES ...)`），彻底避免新加内部头或 `*_simd.h` 意外进入安装目录。
   - 保留 `simd_config.h` 与 `timing_config.h` 两个构建期生成头的安装规则。
2. **静态与安装消费端硬门禁**：
   - 在 `tools/check_layer_boundaries.py` 新增 `[PUBLIC_INTRIN]` 检查：扫描 `include/openuwb/`（排除 `*/detail/*`），禁止 `#include <immintrin.h>`、`#include <x86intrin.h>`、`#include <*mmintrin.h>`。
   - 升级 `tests/integration/install_consumer/run_native_install_consumer.sh`：
     1. 递归检查已安装头树 `$INCDIR` 不得包含任何 `immintrin.h`、`x86intrin.h`、`volk/volk.h`；
     2. 在预处理检查（`-E -H`）中增加断言：消费者拉取的头文件列表中不得出现任何 `*intrin.h` 或 `/volk/`；
     3. 在不传递 `-mavx2 -mfma` 的纯 `-std=c++17` 模式下编译、链接并运行消费者二进制；
     4. 增补覆盖 `openuwb::dsp`、`openuwb::sic`、`openuwb::sensing` 公共头的最小消费者编译验证，确保显式安装清单无头文件遗漏。

### 3.3 Phase B2 验收

- `python3 tools/check_layer_boundaries.py` 通过（含 `[PUBLIC_INTRIN]`）。
- `run_native_install_consumer.sh`（无 `-mavx2 -mfma`、已安装头无 intrinsics/Volk）通过。
- `dev-avx2`、`no-uhd`、`scalar-debug` 全量单测通过；`native-avx512` 编译 + `check_avx512_isolation.py` 通过。

---

## 4. Phase B3 — 重型非模板公共头实现下沉 `.cc`

### 4.1 4 个目标头文件与下沉方案

| 公共头文件 | 现状行数 | 目标实现 `.cc` | 所属目标 | 关键约束与注意事项 |
| :--- | ---: | :--- | :--- | :--- |
| `include/openuwb/radio/echo_multitx.h` | 748 | `lib/radio/echo_multitx.cc` | `openuwb_radio` | 无条件加入 `lib/radio/CMakeLists.txt` 的 `sources`（不依赖 UHD，`UWB_HAVE_UHD=OFF` 时必须正常编入） |
| `include/openuwb/radio/uhd_config.h` | 634 | `lib/radio/uhd_config.cc` | `openuwb_radio` | 无条件加入 `sources`，保留既有 `#ifdef UWB_HAVE_UHD` 条件块边界 |
| `include/openuwb/sic/preamble_sic_core.h` | 726 | `lib/sic/parametric/preamble_sic_core.cc` | `openuwb_sic` | 将非模板成员/自由函数实现下沉 `.cc`；公共头清理不再需要的 `<sstream>`/`<algorithm>` 等重型包含 |
| `include/openuwb/sic/sic_unified.h` | 669 | `lib/sic/unified/sic_unified.cc` | `openuwb_sic` | 同上；公共头仅保留契约结构、枚举与 `UWB_API` 声明 |

### 4.2 符号导出与共享库验证

- 所有迁入 `.cc` 并供库外（`runtime`、`apps`、`tests`、`install_consumer`）调用的类方法或自由函数必须正确标注 `UWB_API`。
- 验收时必须包含 `-DUWB_DEV_SHARED_LIBS=ON`（共享库模式）构建并运行受影响域单测，防止出现未导出的 `undefined reference`。
- `dev-avx2`、`no-uhd`、`install_consumer` 全部通过；4 个头文件各自显著瘦身且无大段非模板实现体残留。

---

## 5. Phase B4 — `DemodResult` / `TimingResult` 生产结果与实验遥测拆分

### 5.1 现状与约束边界

- **现状**：`include/openuwb/phy/hrp/rx/demod_result.h`（509 行）中的 `TimingResult` 耦合了 3 个 `std::vector` 成员（`peak_samples`、`peak_metrics`、`peak_corr`）以及 25+ 个实验策略/探针/耗时计数器（`coarse_search_us`、`fine_track_us`、`seed_search_us`、`seed_refine_narrow_*`、`bounded_*`、`grid_*`、`tail_probe_*`、`inner_probe_raw_max`、`initial_*_us`），被 `console_reporter.h`、6 个 PHY/detail 文件与 9 个单测/基准文件直接访问。
- **关键约束 1（Stage 间数据流）**：CFO 拟合需要 Timing 产出的峰数组（`peak_samples`、`peak_corr`）。这些是解调流水线内部中间态，应放入 `DemodScratch`（复用工作区缓冲，避免每帧新建 `TimingResult` 时触发多次 `std::vector` 堆分配），仅当请求诊断时再导出到诊断结构。
- **关键约束 2（`openuwb_rx` stdout 契约）**：`apps/openuwb_rx/console_reporter.h:150-249` 打印 `PACKET` 行时会读取 `TimingResult` 的上述实验计数器，且格式与字段顺序受 `tools/rx/qa_live_dw3000_console.py` 锁定。**绝不允许破坏 `openuwb_rx` 既有 stdout 协议**。

### 5.2 拆分设计与联动改造

1. **精简 `TimingResult`（生产核心结果，零堆分配 POD）**：
   - 保留生产必需字段：`ok`、`preamble_start_sample`、`preamble_start_uncropped`、`measured_period`、`metric`、`detected_peaks`、`sync_peaks_folded`、`cir_grid_repetitions`、`fold_phase_per_symbol`、`expected_peaks`。
   - 移除 3 个 `std::vector` 成员及全部实验策略/探针/计时计数器；在头文件中补充 `static_assert(std::is_trivially_copyable_v<TimingResult>);` 锁死紧凑布局。
2. **新增独立诊断头文件 `include/openuwb/phy/hrp/rx/demod_diagnostics.h`**：
   - 定义 `struct TimingDiagnostics`（承接原 `TimingResult` 中的实验探针/策略/耗时计数器及可选 `peak_samples`/`peak_metrics`/`peak_corr`）。
   - 定义 `struct DemodDiagnostics`（包含 `TimingDiagnostics timing;` 及可复用诊断缓冲，并可在后续按需承接其他纯实验耗时字段）。
3. **解调入口与零开销路径**：
   - `Demodulator::demodulate(..., DemodResult& out, DemodDiagnostics* diag = nullptr)`（保持对旧两/三参调用的向后兼容，默认传 `nullptr`）。
   - 当 `diag == nullptr` 时：热路径跳过全部实验计数器维护与峰数组拷贝，保持零额外分配。
   - `apps/openuwb_rx/`（`ContinuousRxEngine` 回调 / `ConsoleReporter`）：当需要包级详情输出时传入线程本地复用的 `DemodDiagnostics`，保证 `PACKET` 行字段与 `tools/rx/qa_live_dw3000_console.py` 逐字节一致。
4. **联动更新消费端**：
   - 内部阶段：`lib/phy/hrp/rx/demodulator.cc`、`stage_timing.cc`、`stage_timing_fold.cc`、`stage_cfo_sfd.cc`、`stage_sfd.cc`、`include/openuwb/phy/hrp/rx/detail/stage_aggregate.h`、`stage_timing.h`（Stage 间峰数组改经由 `DemodScratch` 传递）。
   - 测试与基准：`tests/benchmarks/benchmark_fullpacket_compare.cc` 及 8 个单测（`qa_uwb_demod_core_fec_joint_ml`、`qa_uwb_demod_core_heavy_grid`、`qa_uwb_demod_core_timing_cfo_sfd`、`qa_uwb_refactor_contracts`、`qa_uwb_sfd_refactor`、`qa_uwb_timing_refactor`、`qa_uwb_target_lock_core`、`qa_uwb_radar_timing_core`）按需传入 `DemodDiagnostics`。

### 5.3 Phase B4 验收

- `static_assert(std::is_trivially_copyable_v<TimingResult>)` 通过。
- `dev-avx2` 全量单测（含 `-L rx_sic`、`-L sensing`、`-L heavy`）、`asan-ubsan` 与 `tools/rx/qa_live_dw3000_console.py` 全部通过。

---

## 6. 全阶段验证矩阵与交付规范

### 6.1 建议 Commit 切分

每个 Phase 完成并自检通过后单独提交，便于 bisect 与审查：
1. `refactor(stage-b1): replace volk with UWB_SIMD-controlled dsp vec_ops and add [VOLK] gate`
2. `refactor(stage-b2): strip intrinsics from public headers and enforce explicit install manifest`
3. `refactor(stage-b3): move heavy radio and sic non-template implementations to .cc`
4. `refactor(stage-b4): split TimingResult production contract from DemodDiagnostics`

### 6.2 最终验收命令矩阵（B1–B4 全部完成后执行）

所有命令必须带 `env -u LD_LIBRARY_PATH`：

1. **静态与隔离门禁**：
   - `python3 tools/check_layer_boundaries.py`（验证 `[VOLK]`、`[PUBLIC_INTRIN]`、`[COMPLEX]`、`[SIMD]` 与分层 DAG 全部通过）
   - `env -u LD_LIBRARY_PATH cmake --preset native-avx512 && env -u LD_LIBRARY_PATH cmake --build --preset native-avx512 -j`
   - `python3 tools/check_avx512_isolation.py --build-dir build/native-avx512`
2. **多预设全量构建与 CTest**：
   - `dev-avx2`（开启 `-DUWB_WARNINGS_AS_ERRORS=ON`）：全量构建 + `ctest -LE "legacy_diag"`（**必须包含 `-L heavy`**）
   - `no-uhd`（`-DUWB_WARNINGS_AS_ERRORS=ON`）：全量构建 + 全量 `ctest`
   - `scalar-debug`（`-DUWB_WARNINGS_AS_ERRORS=ON`）：全量构建 + 全量 `ctest`（重点验证无 Volk 后纯标量参考路径全通）
   - 共享库导出核验：`dev-avx2` 追加 `-DUWB_DEV_SHARED_LIBS=ON` 构建并跑 `-L "core|rx_sic|sensing"`
3. **Sanitizer 与控制台契约**：
   - `asan-ubsan`：构建 + `ctest -L "core|rx_sic|sensing"`
   - `tsan`：在 `setarch "$(uname -m)" -R` 下验证 Stage A 锁定的 3 个 TSan 干净多线程 QA
   - `python3 tools/rx/qa_live_dw3000_console.py`（核验 `openuwb_rx` stdout 契约）
4. **安装消费者端到端验证**：
   - 以临时前缀运行 `tests/integration/install_consumer/run_native_install_consumer.sh`（验证无 `Volk` 依赖、无 `-mavx2` 编译通过、已安装头树零 intrinsics）。
5. **交付文档（不自动 `git push`）**：
   - 在 `docs/performance/StageB去Volk化与公共头隔离验收报告_2026-12-09.md` 记录完整验证结果、未验证项（如本地无 Clang/无真机）及偏差说明；
   - 同步更新 `docs/开发状态.md` 中的 Stage B 完成状态。
