# OpenCode 多 Subagent 执行方案：SIC 与 Sensing 重构（2026-12-08）

## 1. 文档信息与重构目标

- **目标域**：Layer 1A `openuwb::sensing`（`include/openuwb/sensing/`、`lib/sensing/`）与 `openuwb::sic`（`lib/sic/`），同步更新 `lib/CMakeLists.txt`、`tools/check_layer_boundaries.py` 与 `docs/ARCHITECTURE.md`。
- **前置基线**：`main`（`4a40cd3`），独立分支 `refactor/sic-sensing`。
- **依据设计**：[SIC与Sensing架构重构设计方案_2026-12-08.md](docs/SIC与Sensing架构重构设计方案_2026-12-08.md)。

### 1.1 已拍板核心约束

1. **实施范围（Phase S-1 + S-2 + S-3 一次性完成）**：
   - `openuwb_sensing` 从 `INTERFACE` 升级为 `${UWB_LIBRARY_TYPE}` 编译库（含 `UWB_API` 导出与 STL PCH），去重滑窗相关核与 `sync_cir_core` 胶水。
   - `openuwb_sic` 提取 `internal/` 与 `common/`，修复 `scalar-debug` 下偷跑 AVX2 的编译期 ISA 漏洞，将 4 个巨石 `.cc` 拆分为 `discrete/`、`parametric/`、`unified/`，彻底清除 `uwb_*` 文件前缀。
   - `include/openuwb/sic/` 5 个公共头文件名与全部 API 签名保持 100% 兼容（本轮不拆新公共头，确保 `tools/sic/*.py` 与全仓消费者零改动）。
2. **硬性红线**：
   - 严禁改变任何浮点累加顺序、`double` 精度中间结果或既有 QA 容差。
   - 严禁在热路径引入任何堆分配、`std::vector` 扩容、文件/环境变量/线程/锁或 UHD 依赖。
   - 禁止 `-march=native`；所有 `cmake` / `ctest` 命令统一使用 `env -u LD_LIBRARY_PATH`。
   - 新文件内部禁止再出现 `__builtin_cpu_supports`、`__attribute__((target(...)))` 或裸 `#if defined(__AVX2__)`，统一通过 `<openuwb/support/simd.h>` 的 `UWB_SIMD_HAVE_AVX2` 门控。

---

## 2. 目标目录结构与新旧文件映射

### 2.1 `openuwb_sensing` 映射表

| 旧文件 / 现状 | 目标文件 | 改动要点 |
|---|---|---|
| `include/openuwb/sensing/radar_meta.h` | 同路径 | 清理过时 GNU Radio/PMT 注释，保留全部常量/键名与 `native_decim`/`native_span` |
| `include/openuwb/sensing/radar_sfd_core.h`（189 行内联） | 头文件仅留声明（`UWB_API`）+ `lib/sensing/radar_sfd_core.cc` | 滑窗循环委托 `lib/sensing/internal/sliding_corr.h` |
| `include/openuwb/sensing/radar_timing_core.h`（178 行内联） | 头文件仅留声明（`UWB_API`，保留 `#include <openuwb/support/checked_math.h>`）+ `lib/sensing/radar_timing_core.cc` | 滑窗循环委托 `lib/sensing/internal/sliding_corr.h` |
| `include/openuwb/sensing/radar_cir_estimator.h`（379 行内联） | 头文件仅留声明（`UWB_API`）+ `lib/sensing/radar_cir_estimator.cc` | `prepare_radar_cir_code` 复用 `openuwb::cir::prepare_sync_cir_code`；合并两套重复胶水 |
| `include/openuwb/sensing/radar_cir_core.h`（439 行内联） | 头文件仅留声明（`UWB_API`）+ `lib/sensing/radar_cir_core.cc` | 下沉 `prepare_radar_cir_core` / `radar_cir_one` / `make_cir_record` |
| `lib/sensing/CMakeLists.txt`（`INTERFACE`） | 同路径（`${UWB_LIBRARY_TYPE}` + `uwb_simd_apply`） | 同步更新 `lib/CMakeLists.txt`（PCH 与 install 列表） |

### 2.2 `openuwb_sic` 映射表

| 旧文件 | 目标文件 | 拆分内容与归属 |
|---|---|---|
| `lib/sic/uwb_sparse_complex_kernels.cc` | `lib/sic/common/sparse_complex_kernels.cc` | 直接迁移（保留 `UWB_SIMD_HAVE_AVX2` 实现） |
| 4 处重复哈希/计时/`floordiv`/`finite` | `lib/sic/internal/common_math.h` | 统一内联私有工具 |
| Estimator/Reconstruct/Unified 散落 SIMD | `lib/sic/internal/simd_kernels.h` + `lib/sic/common/simd_kernels.cc` | `scan_finite_cf`、`scale_copy_checked_cf`、`compute_roi_energies_impl`、经验 L1 核 |
| Preamble QR/SVD + Discrete Eigen/Cholesky | `lib/sic/internal/linear_algebra.h` + `lib/sic/common/linear_algebra.cc` | `qr_factor_rhs`/`qr_solve`/`jacobi_cond2`/`qr_cond_solve`、`hermitian_eigenvalues`/`cholesky_lower` |
| `lib/sic/uwb_discrete_cir_estimator.cc` | `lib/sic/discrete/estimator_shared.h` + `estimator_ipatov.cc` + `estimator_ridge.cc` | Ipatov 相关路径 vs Ridge-LS Gram/因子缓存路径（共用前缀/检测/CFO 辅助） |
| `lib/sic/uwb_discrete_cir_reconstruct.cc` | `lib/sic/discrete/reconstruct_fir.cc` + `reconstruct_sparse.cc` | 全波形 FIR 重构 vs 稀疏脉冲重构 + `set_b3_simd_disabled` + `fullpacket_cancel_discrete*` |
| `lib/sic/uwb_preamble_sic_core.cc` | `lib/sic/internal/polyphase_delay.h` + `lib/sic/parametric/{polyphase_delay,preamble_estimate,preamble_apply}.cc` | 多相插值 + self-energy 缓存；检测/CFO/多径/估计；块对齐应用/`sic_one` |
| `lib/sic/uwb_fullpacket_sic_core.cc` | `lib/sic/parametric/fullpacket_apply.cc` | 复用 `internal/polyphase_delay.h` 的 33-tap 相位行，去掉重复实现 |
| `lib/sic/uwb_sic_unified.cc` | `lib/sic/unified/{config_and_templates,empirical_l1,pipeline}.cc` + `internal/empirical_l1.h` | 配置转换/模板构建；经验 L1 引擎；主策略流编排 |

---

## 3. 精确契约、CMake 改动清单与门禁规则

### 3.1 `openuwb_sensing` 公共头导出清单（须标注 `UWB_API`）

所有下述公共头文件须 `#include <openuwb/support/api.h>`：
- `radar_sfd_core.h`：`UWB_API bool prepare_sfd_template(...)`、`UWB_API bool search_sfd(...)`（`RadarSfdScratch::reserve` 保留内联或标注 `UWB_API`）。
- `radar_timing_core.h`：`UWB_API int64_t nominal_preamble_start(...)`、`UWB_API bool refine_sync_origin(...)`（保留 `#include <openuwb/support/checked_math.h>`）。
- `radar_cir_estimator.h`：`UWB_API bool prepare_radar_cir_code(...)`、`UWB_API bool estimate_radar_cir(...)`、`UWB_API bool estimate_radar_cir_repetition(...)`、`UWB_API openuwb::cir::CirRecord make_cir_record(...) noexcept`。
- `radar_cir_core.h`：`UWB_API bool prepare_radar_cir_core(...)`、`UWB_API bool radar_cir_one(...)`、`UWB_API openuwb::cir::CirRecord make_cir_record(...) noexcept`（以及 `RadarCirCoreScratch` 若有任何非内联方法）。

### 3.2 `lib/CMakeLists.txt` 精确改动点

- 第 11 行注释更新为 `openuwb_sensing -> phy_hrp`。
- 第 57–61 行 `uwb_apply_stl_pch` 列表中加入 `openuwb_sensing`。
- 第 104–120 行 `_uwb_install_libs` 加入 `openuwb_sensing`，并删除原 `if(TARGET openuwb_sensing) install(TARGETS openuwb_sensing EXPORT uwb-export) endif()` 的 `INTERFACE` 特判。

### 3.3 `tools/check_layer_boundaries.py` 门禁增量

1. **4c `[PURE]`**：在目录元组中追加 `"lib/sensing"`。
2. **新增 `[SIMD]` 门禁**（作用于 `include/openuwb/{dsp,phy,sic,sensing}` 与 `lib/{dsp,phy,sic,sensing}` 的非注释代码行）：
   - 禁止 `__builtin_cpu_supports`
   - 禁止 `__attribute__((target(`
   - 禁止裸 `defined(__AVX2__)` / `#ifdef __AVX2__`（统一使用 `UWB_SIMD_HAVE_AVX2`；若需保护 `include/openuwb/support/simd.h` 本身，则只扫描上述 4 个域，不扫描 `support/`）。
3. **新增 `[INTERNAL]` 门禁**（作用于 `include/`、`apps/`、`tests/`）：
   - 禁止 `#include` 任何 `internal/` 私有实现头（例如 `lib/sic/internal/` 或 `lib/sensing/internal/` 或相对路径 `internal/sliding_corr.h` 等从域外引入）。

---

## 4. 多 Subagent 编排方案（Wave 0 → Wave 3）

### 4.1 执行拓扑与并行度

```text
Wave 0 (Coordinator)
  └── 切分支 refactor/sic-sensing，跑基线 check_layer_boundaries.py & dev-avx2 确认绿灯
        │
        ▼
Wave 1 (2 个 Subagent 严格并行，零文件冲突)
  ├── Subagent A: Sensing 编译库化与去重 (include/openuwb/sensing/*, lib/sensing/*)
  └── Subagent B: SIC 底层 internal/ 与 common/ 收敛 (lib/sic/internal/*, lib/sic/common/*)
        │
        ▼
Wave 2 (3 个 Subagent 严格并行，零文件冲突，依赖 Wave 1)
  ├── Subagent C: SIC Discrete 后端拆分 (lib/sic/discrete/*)
  ├── Subagent D: SIC Parametric 后端拆分 (lib/sic/parametric/*)
  └── Subagent E: SIC Unified 入口拆分 (lib/sic/unified/*)
        │
        ▼
Wave 3 (Coordinator 集成、CMake/门禁收口与全量验证)
  └── 更新 lib/sic/CMakeLists.txt + lib/CMakeLists.txt + 删除旧 6 个 uwb_*.cc
      + 更新 tools/check_layer_boundaries.py + 同步 docs/ARCHITECTURE.md + 跑全套验证
```

### 4.2 文件所有权矩阵（严禁越界编辑）

| 执行者 | 独占修改/新建范围 | 禁止触碰范围 |
|---|---|---|
| **Subagent A** | `include/openuwb/sensing/*.h`、`lib/sensing/*` | `lib/CMakeLists.txt`、`lib/sic/*`、`tests/*`、`tools/*` |
| **Subagent B** | `lib/sic/internal/*`、`lib/sic/common/*` | `include/*`、`lib/sensing/*`、`lib/sic/{discrete,parametric,unified}/*`、`lib/sic/CMakeLists.txt` |
| **Subagent C** | `lib/sic/discrete/*` | `include/*`、`lib/sic/{internal,common,parametric,unified,CMakeLists.txt}`、旧 `lib/sic/uwb_*.cc` |
| **Subagent D** | `lib/sic/parametric/*` | `include/*`、`lib/sic/{internal,common,discrete,unified,CMakeLists.txt}`、旧 `lib/sic/uwb_*.cc` |
| **Subagent E** | `lib/sic/unified/*` | `include/*`、`lib/sic/{internal,common,discrete,parametric,CMakeLists.txt}`、旧 `lib/sic/uwb_*.cc` |
| **Coordinator** | `lib/CMakeLists.txt`、`lib/sic/CMakeLists.txt`、删除旧 `lib/sic/uwb_*.cc`、`tools/check_layer_boundaries.py`、`docs/ARCHITECTURE.md` | 不擅自改写算法语义 |

---

## 5. 各 Subagent 详细指令清单

### 5.1 Subagent A（Sensing 编译库化与去重）
1. 将 `include/openuwb/sensing/{radar_sfd_core,radar_timing_core,radar_cir_estimator,radar_cir_core}.h` 瘦身为纯声明 + `UWB_API` 导出；清理 `radar_meta.h` 过时注释但保留全部常量、函数与键名。
2. 新建 `lib/sensing/internal/sliding_corr.h`，统一滑动窗口功率更新 + `openuwb::dsp::conjugate_dot_scalar` 峰值搜索（供 `radar_sfd_core.cc` 与 `radar_timing_core.cc` 复用，逐位保持原有浮点计算与边界溢出校验）。
3. 实现 `lib/sensing/radar_sfd_core.cc`、`radar_timing_core.cc`、`radar_cir_estimator.cc`（`prepare_radar_cir_code` 复用 `openuwb::cir::prepare_sync_cir_code`；`estimate_radar_cir` 与 `estimate_radar_cir_repetition` 共用静态 `run_sync_cir_request`）、`radar_cir_core.cc`。
4. 更新 `lib/sensing/CMakeLists.txt` 为 `${UWB_LIBRARY_TYPE}`、`PUBLIC openuwb_phy_hrp`、`POSITION_INDEPENDENT_CODE ON`、`uwb_simd_apply(openuwb_sensing)`。

### 5.2 Subagent B（SIC 底层 `internal/` 与 `common/` 收敛）
1. 从现有 6 个 `lib/sic/uwb_*.cc` 中只读提取底层代码，创建：
   - `lib/sic/internal/common_math.h`：FNV-1a 64-bit 哈希辅助、`elapsed_us`、`floor_div`、`finite_cf`/`finite_cd`。
   - `lib/sic/internal/simd_kernels.h` + `lib/sic/common/simd_kernels.cc`：迁入 `scan_finite_cf`（替代 `__builtin_cpu_supports("avx2")`）、`scale_copy_checked_cf`（替代 `has_avx2_fma()`）、`compute_roi_energies_impl`、以及经验 L1 核（`accum_rotated_symbol`、`complex_dot_conj`、`measure_symbol_energy_and_dot`、`subtract_scaled_symbol_impl`）；全部使用 `<openuwb/support/simd.h>` 的 `UWB_SIMD_HAVE_AVX2` 门控。
   - `lib/sic/internal/linear_algebra.h` + `lib/sic/common/linear_algebra.cc`：迁入 `jacobi_cond2`、`qr_factor_rhs`、`qr_solve`、`qr_cond_solve`（保留 `openuwb::sic::detail::qr_cond_solve` 签名）、`hermitian_eigenvalues`、`cholesky_lower`。
   - `lib/sic/internal/polyphase_delay.h`（声明）与 `lib/sic/internal/empirical_l1.h`（声明）。
   - `lib/sic/common/sparse_complex_kernels.cc`：从 `lib/sic/uwb_sparse_complex_kernels.cc` 完整迁入。

### 5.3 Subagent C（SIC Discrete 后端拆分）
1. 将 `uwb_discrete_cir_estimator.cc` 拆为：
   - `lib/sic/discrete/estimator_shared.h`：Ipatov 与 Ridge 共用的前置窗口校验、ROI 能量前缀和、同步检测、重复确认与 CFO 估计内部辅助。
   - `lib/sic/discrete/estimator_ipatov.cc`：`DiscreteCirScratch::reserve`、`prepare_discrete_cir`、Ipatov 稀疏相关估计路径、`estimate_discrete_cir` 入口分发。
   - `lib/sic/discrete/estimator_ridge.cc`：Ridge-LS Gram 构造、因子缓存与 Cholesky 求解估计路径。
2. 将 `uwb_discrete_cir_reconstruct.cc` 拆为：
   - `lib/sic/discrete/reconstruct_fir.cc`：`apply_discrete_cir` 及其 FIR 卷积与 CFO 旋转实现。
   - `lib/sic/discrete/reconstruct_sparse.cc`：`set_b3_simd_disabled`、`is_b3_simd_disabled`、`apply_discrete_cir_pulses(_ex)`、`fullpacket_cancel_discrete(_ex)`。
3. 所有文件复用 `internal/common_math.h`、`internal/simd_kernels.h`、`internal/linear_algebra.h`，严禁保留本地重复实现或裸 AVX2 宏。

### 5.4 Subagent D（SIC Parametric 后端拆分）
1. 将 `uwb_preamble_sic_core.cc` 拆为：
   - `lib/sic/parametric/polyphase_delay.cc`（实现 `internal/polyphase_delay.h`）：33-tap Hamming 多相插值表（含 `phase_row` / `phase_row_range` 供 `fullpacket_apply.cc` 复用）、`select_phase`、`build_column`、`build_shifted_f`、`self-energy` 缓存与 `openuwb::sic::detail::{phase_geom,self_energy_geometry_matches,fill_self_energy_for_test,self_energy_denominator_probe}`。
   - `lib/sic/parametric/preamble_estimate.cc`：`prepare_sic_core`、检测/CFO/多径选择/分数精修/模型哈希与 `estimate_model`（调用 `internal/linear_algebra.h` 的 QR/SVD）。
   - `lib/sic/parametric/preamble_apply.cc`：绝对块对齐重构、`apply_model`、`sic_one`。
2. 将 `uwb_fullpacket_sic_core.cc` 迁入 `lib/sic/parametric/fullpacket_apply.cc`，改用 `internal/polyphase_delay.h` 与 `internal/common_math.h`。

### 5.5 Subagent E（SIC Unified 入口拆分）
1. 将 `uwb_sic_unified.cc` 拆为：
   - `lib/sic/unified/config_and_templates.cc`：`SicUnifiedChannel` / `SicUnifiedConfig` / `SicUnifiedTemplates` 转换方法、`compute_unified_*_hash`、`SicUnifiedScratch` 方法、`build_sic_reference_templates`。
   - `lib/sic/unified/empirical_l1.cc`（实现 `internal/empirical_l1.h`）：`reconstruct_and_subtract_empirical_l1`（调用 `internal/simd_kernels.h`）。
   - `lib/sic/unified/pipeline.cc`：`compute_roi_energies`（转发至 `internal/simd_kernels.h`）、`prepare_sic_unified`、`estimate_channel_unified`、`reconstruct_and_subtract_unified`、`sic_process_unified`。

---

## 6. 验证与验收命令

Wave 3 集成收口后，按顺序执行（全部携带 `env -u LD_LIBRARY_PATH`）：

```sh
# 1. 静态层边界与 SIMD/Internal 门禁
python3 tools/check_layer_boundaries.py

# 2. 日常快闭环（静态库 AVX2 + 共享库符号导出核验）
env -u LD_LIBRARY_PATH cmake --preset dev-avx2
env -u LD_LIBRARY_PATH cmake --build --preset dev-avx2 -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev-avx2 -L "rx_sic|sensing" --output-on-failure -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev-avx2 -R "qa_uwb_hrp_mod_core|qa_uwb_sync_cir_core|qa_uwb_sparse_pulse_kernels" --output-on-failure -j

env -u LD_LIBRARY_PATH cmake --preset dev-rx
env -u LD_LIBRARY_PATH cmake --build --preset dev-rx -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev-rx -R "qa_uwb_sic_unified|qa_uwb_live_packet_processor_sic" --output-on-failure -j

env -u LD_LIBRARY_PATH cmake --preset dev-radar
env -u LD_LIBRARY_PATH cmake --build --preset dev-radar -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev-radar -L sensing --output-on-failure -j

# 3. 跨 ISA 关键验证：Pure Scalar 构建与测试（核验清除 __builtin_cpu_supports 后零 AVX2 指令）
env -u LD_LIBRARY_PATH cmake --preset scalar-debug
env -u LD_LIBRARY_PATH cmake --build --preset scalar-debug -j
env -u LD_LIBRARY_PATH ctest --test-dir build/scalar-debug -L "rx_sic|sensing" --output-on-failure -j
```

**最终合入前可选全量门禁**（按 `AGENTS.md` 要求在交付合入时执行）：
- `native-avx2`、`no-uhd` 全量构建与全量 `ctest`；
- `native-avx512` 全量编译；
- `bash tests/integration/install_consumer/run_native_install_consumer.sh`（重点核验 `openuwb::sensing` 从 `INTERFACE` 转为编译库后的安装导出消费）。

---

## 7. 常见踩坑与回退准则

1. **`openuwb::sensing::radar_i64_*` 丢失**：`radar_timing_core.h` 必须保留 `#include <openuwb/support/checked_math.h>`，否则 `qa_uwb_radar_timing_core.cc` 会找不到符号。
2. **`dev-rx` / `dev-radar` 共享库链接缺符号**：`UWB_DEV_SHARED_LIBS=ON` 下未标注 `UWB_API` 的公共函数会被隐藏，Wave 1/3 必须用 `dev-rx` 与 `dev-radar` 实测链接。
3. **`openuwb::sic::detail::*` QA 钩子**：`preamble_sic_core.h` 中声明的 `detail::qr_cond_solve`、`detail::phase_geom`、`detail::self_energy_*` 均须保留 `UWB_API` 并导出定义。
4. **浮点累加顺序与 `double -> float` 舍入点**：切勿擅自把 `double` 累加改成 `float` 或重排循环顺序；尤其是 `fullpacket_apply.cc` 与 `polyphase_delay.cc` 之间的 `phase_row` 舍入契约必须保持一致。
5. **回退准则**：若任何拆分导致 `scalar-debug` 或 `dev-avx2` 中任一 QA 数值偏差超出原容差，立即暂停合入并对照 `main`（`4a40cd3`）定位具体函数差异，不得放宽 QA 断言。
