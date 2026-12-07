# SIC 与 Sensing 架构重构设计方案（2026-12-08）

## 1. 背景与重构目标

在完成 `phy/hrp/{tx,rx}`、`runtime/{core,rx,sensing,tx}` 与 `radio` 三轮结构重构之后，Layer 1A（纯软件信号处理基带域）仅余最后两个遗留域尚未收敛：

- **`openuwb_sensing`**（`include/openuwb/sensing/` + `lib/sensing/`）：当前仍为 `INTERFACE` 纯头文件库（0 个 `.cc` 编译单元），全部算法实现以 `inline` 形式暴露在公共头中。
- **`openuwb_sic`**（`include/openuwb/sic/` + `lib/sic/`）：虽已编译为静态/共享库，但存在 4 个 1,378–2,645 行的单文件巨石（均保留遗留 `uwb_` 前缀）、多处重复的工具函数与线性代数实现，以及 **绕过 `UwbSimd.cmake` 编译期 ISA 契约的运行期 AVX2 派发漏洞**。

### 1.1 核心目标

1. **声明/实现分离与增量构建提速**：将 `openuwb_sensing` 从 `INTERFACE` 库升级为常规编译库（`${UWB_LIBRARY_TYPE}`），把重型实现体下沉至 `lib/sensing/*.cc`；将 `openuwb_sic` 4 个巨石 `.cc` 拆分为职责单一、单文件控制在 300–650 行的子模块，并清除 `uwb_*` 遗留文件前缀。
2. **修复 SIMD 编译期 ISA 一致性漏洞**：把分散在 `lib/sic/*.cc` 中的 `__attribute__((target("avx2")))`、`__builtin_cpu_supports("avx2")`、自定义 `has_avx2_fma()` 以及裸 `#if defined(__AVX2__)` 统一收口至 `lib/sic/common/simd_kernels.cc`，严格遵守 `UWB_SIMD_HAVE_AVX2` 编译期开关，消除 `scalar-debug` 构建仍在运行期执行 AVX2 的隐患。
3. **去重底层数学原语与基础设施**：消除 `sensing/` 与 `phy/hrp/common/sync_cir_core` 之间的码构建重复、消除 SFD/Timing 两份重复滑窗相关核、消除 `sic/` 内部重复的 FNV-1a 哈希/计时/`floordiv`/有限性扫描/33-tap 多相插值/线性代数代码。
4. **门禁防回退**：在 `tools/check_layer_boundaries.py` 补全 `lib/sensing` 的 `[PURE]` 检查，并新增 `[SIMD]` 与 `[INTERNAL]` 门禁，防止后续代码再次引入运行期 CPUID 分支或泄露内部实现头。

### 1.2 硬性约束与不变量

- **单向依赖 DAG 严格不变**：
  `openuwb_support -> openuwb_dsp -> openuwb_phy_hrp -> {openuwb_sic, openuwb_sensing}`；Layer 1A 严禁文件/环境变量/线程/互斥锁与 UHD 依赖。
- **零分配热路径（Zero-Allocation Hot Path）**：
  `radar_cir_one`、`estimate_radar_cir*`、`search_sfd`、`refine_sync_origin`、`sic_one`、`estimate_model`、`apply_model`、`estimate_discrete_cir`、`apply_discrete_cir*`、`sic_process_unified` 在热路径上不得新增堆分配或 `std::vector` 扩容。
- **数学逐位一致**：
  所有重构仅做文件拆分、可见性收口与等价复用，**不改变**浮点累加顺序（含 `double` 中间累加、`float32` 舍入点、Householder QR / Jacobi SVD / Cholesky 数值路径）与既有 QA 容差。
- **公共头文件与脚本 100% 兼容**：
  保留 `include/openuwb/sensing/`（5 个头文件）与 `include/openuwb/sic/`（5 个头文件）既有文件名、命名空间 `openuwb::sensing` / `openuwb::sic` 与全部公共 API 签名，不破坏 `tools/sic/*.py` 及既有全部 QA/Benchmark。

---

## 2. 现状量化审计

### 2.1 `openuwb_sensing` 现状（5 个公共头 / 1,317 行，0 个 `.cc`）

| 文件 | 行数 | 当前职责与结构问题 |
|---|---:|---|
| [radar_cir_core.h](file:///home/junqima/workspace/openUWB/include/openuwb/sensing/radar_cir_core.h) | 439 | 顶层流水线 `prepare_radar_cir_core` / `radar_cir_one` / `make_cir_record` 全内联；被 `scheduled_rx_engine.h`、`monostatic_radar_engine.h`、`bistatic_radar_engine.h` 包含，传递拉入 `demod_config.h`、`sliding_energy.h`、`sync_cir_core.h`。 |
| [radar_cir_estimator.h](file:///home/junqima/workspace/openUWB/include/openuwb/sensing/radar_cir_estimator.h) | 379 | `prepare_radar_cir_code()` 重复 [sync_cir_core.h](file:///home/junqima/workspace/openUWB/include/openuwb/phy/hrp/common/sync_cir_core.h) 中的码构建与能量计算；`estimate_radar_cir()` 与 `estimate_radar_cir_repetition()` 几乎是同一段 `SyncCirRequest`/`SyncCirBuffers` 组装胶水复制两遍。 |
| [radar_sfd_core.h](file:///home/junqima/workspace/openUWB/include/openuwb/sensing/radar_sfd_core.h) | 189 | `prepare_sfd_template()` 与 `search_sfd()` 全内联；滑动能量更新 + `conjugate_dot_scalar` 峰值搜索直接写死在头文件中。 |
| [radar_timing_core.h](file:///home/junqima/workspace/openUWB/include/openuwb/sensing/radar_timing_core.h) | 178 | 与 `radar_sfd_core.h` 复制了完全同构的滑窗能量 + `conjugate_dot_scalar` 峰值搜索循环（仅模板指针/长度不同）；依赖 `openuwb/support/checked_math.h` 提供 `radar_i64_*`。 |
| [radar_meta.h](file:///home/junqima/workspace/openUWB/include/openUWB/sensing/radar_meta.h) | 132 | 包含 `kMaxRadarBurstSamples`、`native_decim`/`native_span` 与 JSONL 元数据键名数组；顶部仍带有历史 GNU Radio/PMT 注释与未区分用途的常量混放。 |

此外，[tools/check_layer_boundaries.py](file:///home/junqima/workspace/openUWB/tools/check_layer_boundaries.py#L326-L337) 的 4c `[PURE]` 扫描列表包含 `include/openuwb/sensing`，但尚未包含 `lib/sensing`。

### 2.2 `openuwb_sic` 现状（5 个公共头 1,915 行 + 6 个 `.cc` 8,546 行，合计 10,461 行）

| 文件 | 行数 | 当前职责与结构问题 |
|---|---:|---|
| [sic_unified.h](file:///home/junqima/workspace/openUWB/include/openuwb/sic/sic_unified.h) | 669 | 公共入口包含全部 3 个后端头与 `demodulator.h`/`modulator.h`。本轮保持头文件名与 API 不变，后续可在独立轮次进一步拆出轻型 `sic_types.h`。 |
| [preamble_sic_core.h](file:///home/junqima/workspace/openUWB/include/openuwb/sic/preamble_sic_core.h) | 726 | S0/S1 参数化多径后端契约；末尾含 QA 直调的 `openuwb::sic::detail::*`（L530–600）。 |
| [discrete_cir_sic.h](file:///home/junqima/workspace/openUWB/include/openuwb/sic/discrete_cir_sic.h) | 414 | 同时承载 Ridge-LS 离散 CIR 与 Ipatov 相关估计 + 稠密/稀疏重构契约。 |
| [fullpacket_sic_core.h](file:///home/junqima/workspace/openUWB/include/openuwb/sic/fullpacket_sic_core.h) | 47 | 紧凑声明（依赖 `preamble_sic_core.h` 与 `modulator.h`）。 |
| [sparse_complex_kernels.h](file:///home/junqima/workspace/openUWB/include/openuwb/sic/sparse_complex_kernels.h) | 59 | 紧凑声明（`accumulate_complex_zero_cfo` / `accumulate_complex_cfo`）。 |
| [uwb_preamble_sic_core.cc](file:///home/junqima/workspace/openUWB/lib/sic/uwb_preamble_sic_core.cc) | 2,645 | **巨石 #1**：多相插值表、Householder QR + Jacobi SVD、CFO 旋转、检测/路径选择/分数精修、`estimate_model`、`apply_model`、`sic_one` 全部混在一个文件。 |
| [uwb_sic_unified.cc](file:///home/junqima/workspace/openUWB/lib/sic/uwb_sic_unified.cc) | 1,998 | **巨石 #2**：Config/Model 转换、哈希、模板构建、ROI 能量 AVX2 核、经验相位跟踪 L1 引擎（含 5 个裸 AVX2/FMA 核）、主策略流水线 `sic_process_unified` 混在一起。 |
| [uwb_discrete_cir_estimator.cc](file:///home/junqima/workspace/openUWB/lib/sic/uwb_discrete_cir_estimator.cc) | 1,849 | **巨石 #3**：AVX2 有限性扫描（含 `__builtin_cpu_supports`）、FNV-1a 哈希、Hermitian 特征值、Cholesky 分解、Ipatov 相关估计与 Ridge-LS 估计全在一个文件。 |
| [uwb_discrete_cir_reconstruct.cc](file:///home/junqima/workspace/openUWB/lib/sic/uwb_discrete_cir_reconstruct.cc) | 1,378 | **巨石 #4**：自定义 `has_avx2_fma()`、全波形 FIR 重构、稀疏脉冲重构、`fullpacket_cancel_discrete_ex` 混在一起。 |
| [uwb_sparse_complex_kernels.cc](file:///home/junqima/workspace/openUWB/lib/sic/uwb_sparse_complex_kernels.cc) | 384 | 稀疏脉冲复数累加核（已正确使用 `UWB_SIMD_HAVE_AVX2`），仅文件名前缀需去除 `uwb_`。 |
| [uwb_fullpacket_sic_core.cc](file:///home/junqima/workspace/openUWB/lib/sic/uwb_fullpacket_sic_core.cc) | 292 | 参数化全包重构（复制了 `uwb_preamble_sic_core.cc` 的 33-tap Hamming 多相滤波器生成逻辑，且保留 `uwb_` 前缀）。 |

**SIC 域 4 类共性结构债务汇总**：
1. **SIMD 编译期 ISA 违反**：
   - `uwb_discrete_cir_estimator.cc`（L91–134）：`__attribute__((target("avx2")))` + `__builtin_cpu_supports("avx2")`，破坏了 `scalar-debug` 预设“纯标量执行”契约。
   - `uwb_discrete_cir_reconstruct.cc`（L196–238）：自建 `has_avx2_fma()`，未复用 `<openuwb/support/simd.h>` 的 `UWB_SIMD_HAVE_AVX2`。
   - `uwb_sic_unified.cc`（L862, 956, 990, 1011, 1054, 1108, 1170）：7 处裸 `#if defined(__AVX2__)` / `#if defined(__AVX2__) && defined(__FMA__)`。
2. **基础设施重复**：FNV-1a 哈希（3 份）、`us_since`/`us`（4 份）、`floordiv`/`floor_div`（3 份）、`finite_cf`/`scan_finite`/`scan_prefix_finite`（4 份）。
3. **数学原语重复与耦合**：33-tap Hamming 多相表在 `uwb_preamble_sic_core.cc` 与 `uwb_fullpacket_sic_core.cc` 各写一份；QR/SVD 与 Cholesky/Eigen 与估计状态机纠缠。
4. **命名遗留**：`lib/sic/` 全部 `.cc` 仍保留 `uwb_*` 前缀，与已重构的 `phy/hrp/`、`runtime/`、`radio/` 不一致。

---

## 3. 目标项目结构与分层设计

### 3.1 `openuwb_sensing` 目标结构

```text
include/openuwb/sensing/
├── radar_meta.h            # 仅保留雷达常量、native_decim/native_span 与元数据键名（清理过时注释）
├── radar_sfd_core.h        # 类型声明 + UWB_API prepare_sfd_template / search_sfd
├── radar_timing_core.h     # 类型声明 + UWB_API nominal_preamble_start / refine_sync_origin（保留 checked_math.h 兼容）
├── radar_cir_estimator.h   # 类型声明 + UWB_API prepare_radar_cir_code / estimate_radar_cir* / make_cir_record
└── radar_cir_core.h        # 类型声明 + UWB_API prepare_radar_cir_core / radar_cir_one / make_cir_record

lib/sensing/
├── CMakeLists.txt          # add_library(openuwb_sensing ${UWB_LIBRARY_TYPE} ...) + uwb_simd_apply
├── internal/
│   └── sliding_corr.h      # 私有共享：滑动窗口能量更新 + conjugate_dot_scalar 峰值搜索内核
├── radar_sfd_core.cc       # SFD 模板构建与 search_sfd 实现
├── radar_timing_core.cc    # nominal_preamble_start 与 refine_sync_origin 实现
├── radar_cir_estimator.cc  # 委托 openuwb::cir::prepare_sync_cir_code / estimate_sync_cir_buffers，合并重复胶水
└── radar_cir_core.cc       # prepare_radar_cir_core / radar_cir_one / make_cir_record 实现
```

### 3.2 `openuwb_sic` 目标结构

```text
include/openuwb/sic/        # 保持 5 个公共头文件名与全量 API 签名不变
├── sic_unified.h
├── discrete_cir_sic.h
├── preamble_sic_core.h
├── fullpacket_sic_core.h
└── sparse_complex_kernels.h

lib/sic/
├── CMakeLists.txt          # 移除 uwb_*，按子目录注册源文件
├── internal/               # 私有内部头（严禁 install，由 [INTERNAL] 门禁保护）
│   ├── common_math.h       # FNV-1a 哈希、elapsed_us 计时、floor_div、finite_cf/finite_cd
│   ├── simd_kernels.h      # 统一 SIMD 入口声明（scan_finite_cf / scale_copy_checked_cf / compute_roi_energies / 经验 L1 核）
│   ├── linear_algebra.h    # qr_factor_rhs / qr_solve / jacobi_cond2 / qr_cond_solve / hermitian_eigenvalues / cholesky_lower
│   ├── polyphase_delay.h   # 33-tap Hamming 多相滤波表、select_phase、phase_row(_range)、build_shifted_f
│   └── empirical_l1.h      # 经验相位跟踪 L1 重构内部入口
├── common/
│   ├── simd_kernels.cc     # 全部 SIMD 核集中实现（严格受 UWB_SIMD_HAVE_AVX2 门控，零 __builtin_cpu_supports）
│   ├── linear_algebra.cc   # QR/SVD 与 Cholesky/Eigen 实现
│   └── sparse_complex_kernels.cc # 原 uwb_sparse_complex_kernels.cc
├── discrete/
│   ├── estimator_shared.h  # discrete 内部共享（Ipatov/Ridge 共用 ROI 能量prefix、粗/精检测、CFO 估计）
│   ├── estimator_ipatov.cc # prepare_discrete_cir + Ipatov 稀疏相关估计路径 + estimate_discrete_cir 分发
│   ├── estimator_ridge.cc  # Ridge-LS Gram/因子缓存/Cholesky 求解估计路径
│   ├── reconstruct_fir.cc  # apply_discrete_cir（全波形 FIR 卷积 + CFO 旋转）
│   └── reconstruct_sparse.cc # set_b3_simd_disabled + apply_discrete_cir_pulses(_ex) + fullpacket_cancel_discrete(_ex)
├── parametric/
│   ├── polyphase_delay.cc  # 33-tap Hamming 多相插值、移位列构建、self-energy 缓存
│   ├── preamble_estimate.cc# prepare_sic_core + S0/S1 检测/CFO/多径选择/分数精修/estimate_model
│   ├── preamble_apply.cc   # 绝对块对齐重构、apply_model、sic_one
│   └── fullpacket_apply.cc # 原 uwb_fullpacket_sic_core.cc（复用 polyphase_delay）
└── unified/
    ├── config_and_templates.cc # Config/Channel/Template 转换、哈希、Scratch::reserve/cache_matches、build_sic_reference_templates
    ├── empirical_l1.cc     # 经验相位跟踪 L1 重构引擎（调用 internal/simd_kernels.h）
    └── pipeline.cc         # prepare_sic_unified / estimate_channel_unified / reconstruct_and_subtract_unified / sic_process_unified
```

---

## 4. 核心工程设计细节

### 4.1 `openuwb_sensing` 编译库化与 CMake 调整

1. **`lib/sensing/CMakeLists.txt`**：
   - 从 `INTERFACE` 改为 `add_library(openuwb_sensing ${UWB_LIBRARY_TYPE} ...)`，链接 `PUBLIC openuwb_phy_hrp`，开启 `POSITION_INDEPENDENT_CODE ON`，应用 `uwb_simd_apply(openuwb_sensing)`。
   - 对 `target_include_directories` 无需额外改动（继承根 `CMakeLists.txt` 的 `include/` 配置），私有头 `#include "internal/sliding_corr.h"` 由 `.cc` 相对路径引入。
2. **`lib/CMakeLists.txt`**：
   - 将 `openuwb_sensing` 加入第 57–61 行 `uwb_apply_stl_pch(...)` 循环。
   - 将 `openuwb_sensing` 并入 `_uwb_install_libs`（第 104–116 行 `install(TARGETS ... ARCHIVE DESTINATION ... LIBRARY DESTINATION ...)`），移除第 117–120 行专门针对 `INTERFACE` 的特殊分支。
3. **`UWB_API` 导出符号**：
   - 由于 `dev-radar` / `dev-rx` 开启 `UWB_DEV_SHARED_LIBS=ON`，`radar_sfd_core.h`、`radar_timing_core.h`、`radar_cir_estimator.h`、`radar_cir_core.h` 中所有非内联自由函数与成员声明必须标注 `UWB_API`（含 `<openuwb/support/api.h>`）。
   - `radar_cir_estimator.cc` 的 `prepare_radar_cir_code` 直接调用 `openuwb::cir::prepare_sync_cir_code` 并拷贝结果到 `RadarCirScratch`，`estimate_radar_cir` 与 `estimate_radar_cir_repetition` 共用一个文件内静态辅助 `run_sync_cir_request(...)`，消除重复。
   - `radar_timing_core.h` 保持 `#include <openuwb/support/checked_math.h>`，确保现有调用 `openuwb::sensing::radar_i64_*` 的单测（如 `qa_uwb_radar_timing_core.cc`）零改动通过。

### 4.2 `lib/sic/` SIMD 统一契约（`internal/simd_kernels.h` + `common/simd_kernels.cc`）

| 原位置 | 原实现方式（问题） | 重构后统一接口（`lib/sic/internal/simd_kernels.h`） |
|---|---|---|
| `uwb_discrete_cir_estimator.cc` L91–134 | `__attribute__((target("avx2")))` + `__builtin_cpu_supports("avx2")` | `bool scan_finite_cf(const std::complex<float>* y, size_t count) noexcept`（内部严格 `#if UWB_SIMD_HAVE_AVX2` 分支，无运行期 CPUID） |
| `uwb_discrete_cir_reconstruct.cc` L196–238 | 自建 `has_avx2_fma()` + `__AVX2__` | `bool scale_copy_checked_cf(const std::complex<float>* src, std::complex<float>* dst, size_t count, float scale) noexcept`（严格 `#if UWB_SIMD_HAVE_AVX2`） |
| `uwb_sic_unified.cc` L847–946 | 裸 `#if defined(__AVX2__)` | `void compute_roi_energies_impl(const std::complex<float>* y, const std::complex<float>* out, int64_t start, int64_t end, double& e_y, double& e_out) noexcept`（公共 `compute_roi_energies` 转发至此） |
| `uwb_sic_unified.cc` L948–1230 | 6 处裸 `__AVX2__` / `__FMA__` | 统一迁入 `simd_kernels.cc`（由 `UWB_SIMD_HAVE_AVX2` 门控，若需 FMA 指令则使用 `#if UWB_SIMD_HAVE_AVX2 && defined(__FMA__)` 或 `_mm256_fmadd_ps` 配对标量回退）并暴露给 `empirical_l1.cc` |

### 4.3 `tools/check_layer_boundaries.py` 新增门禁

1. **`[PURE]` 扩展**：将 `"lib/sensing"` 加入 4c `iter_cpp_files` 列表，确保编译库化后的 `lib/sensing/*.cc` 同样严禁文件/环境变量/线程/互斥锁。
2. **`[SIMD]` 门禁**：扫描 `include/openuwb/{dsp,phy,sic,sensing}` 与 `lib/{dsp,phy,sic,sensing}` 的非注释代码行，禁止：
   - `__builtin_cpu_supports`
   - `__attribute__((target(`
   - 裸 `#if defined(__AVX2__)` / `#ifdef __AVX2__`（统一要求使用 `UWB_SIMD_HAVE_AVX2`）
3. **`[INTERNAL]` 门禁**：禁止 `include/`、`apps/`、`tests/` 包含 `lib/sic/internal/` 或 `lib/sensing/internal/` 私有头。

---

## 5. 分阶段路线与验收边界

### 5.1 阶段划分

- **Phase S-1（Sensing 编译库化与去重）**：完成 `include/openuwb/sensing/*`、`lib/sensing/*` 与 `lib/CMakeLists.txt` 迁移，使 `openuwb_sensing` 成为常规库并独立编译通过。
- **Phase S-2（SIC 基础设施与 SIMD 收敛）**：建立 `lib/sic/internal/{common_math,simd_kernels,linear_algebra,polyphase_delay,empirical_l1}.h` 与 `lib/sic/common/{simd_kernels,linear_algebra,sparse_complex_kernels}.cc`。
- **Phase S-3（SIC 巨石按子域拆分 + 门禁收口）**：完成 `discrete/`、`parametric/`、`unified/` 拆分，移除 6 个旧 `uwb_*.cc`，更新 `lib/sic/CMakeLists.txt`、`tools/check_layer_boundaries.py` 与 `docs/ARCHITECTURE.md`。

### 5.2 验收标准与验证边界

- **静态边界**：`python3 tools/check_layer_boundaries.py` 全项通过（含 `[PURE]`、`[SIMD]`、`[INTERNAL]`）。
- **日常与跨预设编译/测试**：
  - `dev-avx2`、`dev-rx`、`dev-radar`（含共享库符号导出核验）、`scalar-debug`（验证纯标量下零 AVX2 指令且测试全过）。
  - 覆盖范围：`ctest -L "rx_sic|sensing"`、`qa_uwb_hrp_mod_core`、`qa_uwb_sync_cir_core`、`qa_uwb_sparse_pulse_kernels`。
  - 交付时可选补跑：`native-avx2`、`no-uhd`、`native-avx512`（仅编译核验）、`tests/integration/install_consumer/run_native_install_consumer.sh`。
- **验证边界声明**：本方案属于纯软件结构收敛与 SIMD 门禁修复，验证范围为软件构建、边界门禁、单元/回放测试与安装消费测试；不包含 USRP 上板测试、MATLAB 逐样点交叉验证或串行 ABBA 性能对比（如需性能对比，应在重构合入后在固定硬件环境下对 `benchmark_fullpacket_compare` 与 `bench_unified_timing` 单跑 ABBA）。
