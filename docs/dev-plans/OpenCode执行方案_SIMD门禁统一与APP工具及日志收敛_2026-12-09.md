# OpenCode 执行方案：SIMD 门禁统一与 APP 工具及日志收敛（2026-12-09）

> 执行记录（2026-12-09）：按用户指令在 `main` 上直接完成——先将 TWR 归档分支
> `refactor/archive-twr`（`3879e0c`）快进合入 `main`，再在 `main` 实施 Phase 1–3；
> 未按 §1 切出 `refactor/simd-apps-log-polish` 独立分支，未 push。

## 1. 文档信息与重构目标

- **前置基线**：等待 TWR 归档分支（`refactor/archive-twr`）合入 `main` 后，基于最新 `main` 切出独立工作分支 `refactor/simd-apps-log-polish`。
- **三大解耦目标（可按 Phase 1/2/3 顺序或由并行 Subagent 推进，最后统一更新 `tools/check_layer_boundaries.py` 并运行全量验证）**：
  1. **Phase 1 — DSP / PHY 的 SIMD 门禁统一**：消除 `dsp/` 与 `phy/` 中 7 处绕过 `UWB_SIMD_HAVE_AVX2` 的裸 `__AVX2__`、运行期 `__builtin_cpu_supports` 与 `__attribute__((target("avx2...")))`，将 `tools/check_layer_boundaries.py` 的 `[SIMD]` 静态门禁扩展到全部 4 个数学域（`dsp`、`phy`、`sic`、`sensing`），并对 3 个 AVX-512 隔离 TU 保留显式白名单。
  2. **Phase 2 — `apps/` 根目录工具归类与 `install()` 清单收敛**：将 `bin/` 安装清单收敛为 4 个用户态主力二进制（`openuwb_rx`、`openuwb_tx`、`openuwb_radar`、`openuwb_capture`），将 `openuwb_pipeline_runner` 与 `uwb_offline_postprocess_dump` 移出 `install()`（保留非安装构建目标）；将 `apps/` 根目录 4 个辅助 C++ 工具与 `pipeline_*.h` 归入 `apps/tools/`，`bpm_ablation_env.h` 归入 `apps/common/`，9 个根目录 `.py` 脚本归入 `tools/radar/` 与 `tools/env/`。
  3. **Phase 3 — 日志出口统一（`support/log.h` 收敛）**：将 `lib/`（1 文件 2 处）与三大主力应用 `apps/openuwb_{rx,tx,radar}/`（5 文件 8 处）剩余的 10 处裸 `std::cerr` 全部收敛为 `<openuwb/support/log.h>` 的 `UWB_LOG_ERR` / `UWB_LOG_WARN`，并在 `tools/check_layer_boundaries.py` 新增 `[LOG]` 静态门禁；`apps/tools/` 下 4 个历史/离线辅助工具的 ~114 处交互式 `std::cerr` 保持不动。

### 1.1 不可突破红线

1. **数值与逐位一致性**：不修改任何 DSP / PHY / SIC / Sensing 数学核、浮点累加顺序与既有 QA 容差。
2. **外部可见协议与测试兼容**：
   - 保持 `openuwb_rx` 的 `stdout` 控制台协议与 `openuwb_tx --dry-run` JSON 输出不变；`qa_live_dw3000_console.py`、`qa_tx_rx_loopback.py`、`uwb_qa_sc16_pipeline_runner_exit` 必须继续通过。
   - `openuwb_pipeline_runner` 与 `uwb_offline_postprocess_dump` 的目标名与 build 目录输出路径保持不变，确保既有性能基准脚本零破坏。
3. **构建与环境规范**：
   - 禁止 `-march=native`；所有 `cmake` / `ctest` 命令统一前缀 `env -u LD_LIBRARY_PATH`。
   - 未经用户明确指令，不自动执行 `git push`。

---

## 2. Phase 1 — DSP / PHY 的 SIMD 门禁统一

### 2.1 待改造文件与精确修改清单（共 7 个文件）

| 序号 | 文件路径 | 现状问题 | 目标改动 |
|---|---|---|---|
| 1 | `include/openuwb/dsp/cir_fir_simd.h` | L45 使用裸 `#if defined(__AVX2__) && defined(__FMA__)` | `#include <openuwb/support/simd_config.h>`，改为 `#if UWB_SIMD_HAVE_AVX2` |
| 2 | `include/openuwb/dsp/sliding_energy.h` 与 `lib/dsp/sliding_energy.cc` | 分别在 L49、L345 使用裸 `#if defined(__AVX2__)` | 均 `#include <openuwb/support/simd_config.h>`，改为 `#if UWB_SIMD_HAVE_AVX2` |
| 3 | `lib/dsp/uwb_fixed_tone_cancel_core.cc` | L20 自定义 `UWB_FIXED_TONE_X86`；L49/L85 使用 `__attribute__((target("avx2")))`；L205 使用 `__builtin_cpu_supports("avx2")` | 删除 `UWB_FIXED_TONE_X86`、`target("avx2")` 与 `__builtin_cpu_supports("avx2")`；`#include <openuwb/support/simd_config.h>`，用 `#if UWB_SIMD_HAVE_AVX2` 做编译期直派（`SCALAR` 构建直接编入/调用标量路径，零 AVX2 指令） |
| 4 | `include/openuwb/phy/hrp/common/sync_kernels.h` | L47-49 自定义 `UWB_RXOPT_HAVE_AVX2`；L120 使用 `__builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma")`；L124–893 含 12 处 `__attribute__((target("avx2[,fma]")))` | 删除 `UWB_RXOPT_HAVE_AVX2` 与全部 12 处 `target("avx2[,fma]")`；`#include <openuwb/support/simd_config.h>`，统一门控为 `#if UWB_SIMD_HAVE_AVX2`；`has_avx2_fma()` 改为 `constexpr bool has_avx2_fma() noexcept { return UWB_SIMD_HAVE_AVX2 != 0; }`（或直接替换为编译期分支，避免破坏既有调用点） |
| 5 | `include/openuwb/phy/hrp/rx/detail/stage_cfo.h` | L70 使用裸 `#if defined(__AVX2__) && defined(__FMA__)` | `#include <openuwb/support/simd_config.h>`，改为 `#if UWB_SIMD_HAVE_AVX2` |
| 6 | `include/openuwb/phy/hrp/rx/detail/stage_timing.h` | L61/L428/L471 使用 `UWB_RXOPT_HAVE_AVX2`；L429 使用 `__attribute__((target("avx2")))` | `#include <openuwb/support/simd_config.h>`，将 `UWB_RXOPT_HAVE_AVX2` 改为 `UWB_SIMD_HAVE_AVX2`，删除 L429 `__attribute__((target("avx2")))` |
| 7 | `lib/phy/hrp/rx/stage_simd_utils.cc` | L102–594 使用 `UWB_RXOPT_HAVE_AVX2`；L106/139/165/230/268 含 5 处 `__attribute__((target("avx2")))` | `#include <openuwb/support/simd_config.h>`，将 `UWB_RXOPT_HAVE_AVX2` 改为 `UWB_SIMD_HAVE_AVX2`，删除 5 处 `__attribute__((target("avx2")))` |

### 2.2 AVX-512 隔离文件显式白名单（保留不变）

以下 3 个文件遵循 `cmake/Modules/UwbSimd.cmake` 的编译期设计（整库保持 AVX2/FMA 基线，仅将 AVX-512 核隔离在 `target("avx512f,avx512bw,avx512dq,avx512vl")` 函数内以防启动前 SIGILL）：

- `lib/dsp/simd_kernels_avx512.cc`
- `lib/dsp/uwb_rational_resampler_avx512.cc`
- `lib/dsp/uwb_resampler_transposed_avx512.cc`

### 2.3 `tools/check_layer_boundaries.py` `[SIMD]` 门禁升级

1. 将 `[SIMD]` 扫描前缀从仅 `sic`/`sensing` 扩展到全部 4 个数学域：
   - `include/openuwb/dsp`、`lib/dsp`
   - `include/openuwb/phy`、`lib/phy`
   - `include/openuwb/sic`、`lib/sic`
   - `include/openuwb/sensing`、`lib/sensing`
2. 规则保持统一：禁止 `__builtin_cpu_supports`、禁止裸 `#if defined(__AVX2__)` / `#ifdef __AVX2__`、禁止 `__attribute__((target(...)))`——仅对第 2.2 节的 3 个 `*_avx512.cc` 文件豁免 `target("avx512...")`（仍禁止该 3 文件中出现 `__builtin_cpu_supports` 或裸 `__AVX2__`）。

---

## 3. Phase 2 — `apps/` 根目录工具归类与 `install()` 清单收敛

### 3.1 `install()` 清单收敛（`apps/CMakeLists.txt`）

- **保留安装到 `${CMAKE_INSTALL_BINDIR}` 的 4 个用户态二进制**：
  - `openuwb_rx`
  - `openuwb_tx`
  - `openuwb_radar`
  - `openuwb_capture`
- **移出 `install()`（但保留目标名称与 `add_executable(...)` 构建）**：
  - 删除第 22 行 `install(TARGETS uwb_offline_postprocess_dump DESTINATION ${CMAKE_INSTALL_BINDIR})`。
  - 从 `_uwb_install_apps` 追加列表（L147-149）删除 `openuwb_pipeline_runner`。

### 3.2 `apps/` 根目录文件迁移矩阵（统一使用 `git mv`）

| 原路径 | 目标路径 | 联动更新点 |
|---|---|---|
| `apps/bpm_ablation_env.h` | `apps/common/bpm_ablation_env.h` | `apps/openuwb_rx/live_rx_session.cc` 改为 `#include "../common/bpm_ablation_env.h"`；`tools/rx/decode_dw3000_packets.cc` 改为 `#include "../../apps/common/bpm_ablation_env.h"` |
| `apps/uwb_uhd_sc16_capture.cc` | `apps/tools/uwb_uhd_sc16_capture.cc` | 更新 `apps/CMakeLists.txt` 中 `openuwb_capture` 源路径 |
| `apps/uwb_uhd_sc16_pipeline_runner.cc` | `apps/tools/uwb_uhd_sc16_pipeline_runner.cc` | 更新 `apps/CMakeLists.txt` 中 `openuwb_pipeline_runner` 源路径 |
| `apps/uwb_offline_postprocess_dump.cc` | `apps/tools/uwb_offline_postprocess_dump.cc` | 更新 `apps/CMakeLists.txt` 中 `uwb_offline_postprocess_dump` 源路径 |
| `apps/fixed_tone_cancel_replay.cc` | `apps/tools/fixed_tone_cancel_replay.cc` | 更新 `apps/CMakeLists.txt` 中 `fixed_tone_cancel_replay` 源路径 |
| `apps/pipeline_bench_setup.h` | `apps/tools/pipeline_bench_setup.h` | `tests/CMakeLists.txt` 中 `benchmark_sc16_pipeline_steady` 的 `target_include_directories` 由 `${CMAKE_SOURCE_DIR}/apps` 改为 `${CMAKE_SOURCE_DIR}/apps/tools` |
| `apps/pipeline_result_json.h` | `apps/tools/pipeline_result_json.h` | 更新 `tools/performance/compare_pipeline_windows.py` 注释引用（如有） |
| `apps/cir_udp_recv.py` | `tools/radar/cir_udp_recv.py` | 检查同目录/相邻脚本相对 import 或路径提示 |
| `apps/test_cir_udp_format.py` | `tools/radar/test_cir_udp_format.py` | 迁移后实跑验证 |
| `apps/echo_cir_freq_plan.py` | `tools/radar/echo_cir_freq_plan.py` | 同步更新脚本内注释提示 |
| `apps/test_freq_plan.py` | `tools/radar/test_freq_plan.py` | 迁移后实跑验证 |
| `apps/echo_cir_jam_plan.py` | `tools/radar/echo_cir_jam_plan.py` | 同步更新脚本内注释提示 |
| `apps/test_echo_cir_jam_plan.py` | `tools/radar/test_echo_cir_jam_plan.py` | 迁移后实跑验证 |
| `apps/x410_uwb_radar_validate.py` | `tools/radar/x410_uwb_radar_validate.py` | 同步更新 `tools/radar/openuwb_radar_validate_adapter.py` docstring |
| `apps/x410_uwb_radar_validate_selftest.py` | `tools/radar/x410_uwb_radar_validate_selftest.py` | 迁移后实跑验证 |
| `apps/prepare_uhd_eal_noret.py` | `tools/env/prepare_uhd_eal_noret.py` | 同步更新 `docs/guides/本机UHD_DPDK_AVX512问题与绕过.md` 说明 |

完成后，`apps/` 根目录仅保留：`CMakeLists.txt`、`common/`、`openuwb_rx/`、`openuwb_tx/`、`openuwb_radar/`、`tools/`。

---

## 4. Phase 3 — 日志出口统一（`support/log.h` 收敛）与 `[LOG]` 门禁

### 4.1 全部 10 处裸 `std::cerr` 收敛明细

| 文件 | 行号 | 目标改动 |
|---|---|---|
| `lib/runtime/rx/tone_cancel_source.cc` | L165, L184 | `#include <openuwb/support/log.h>`，改为 `UWB_LOG_ERR("tone_cancel", ...)`（若无其他 `std::cout`/`std::cerr` 用法则移除 `<iostream>`） |
| `apps/openuwb_rx/rx_cli.cc` | L247 | `#include <openuwb/support/log.h>`，将 `--fused off` 废弃警告改为 `UWB_LOG_WARN("openuwb_rx", ...)` |
| `apps/openuwb_tx/main.cc` | L21 | `#include <openuwb/support/log.h>`，改为 `UWB_LOG_ERR("openuwb_tx", ...)` |
| `apps/openuwb_tx/tx_session.cc` | L93 | `#include <openuwb/support/log.h>`，改为 `UWB_LOG_ERR("openuwb_tx", ...)` |
| `apps/openuwb_radar/main.cc` | L21 | `#include <openuwb/support/log.h>`，改为 `UWB_LOG_ERR("openuwb_radar", ...)` |
| `apps/openuwb_radar/radar_session.cc` | L77, L85, L136, L253 | `#include <openuwb/support/log.h>`，全部 4 处改为 `UWB_LOG_ERR("openuwb_radar", ...)` |

### 4.2 明确不改动范围

- `apps/tools/` 下 4 个离线/基准辅助工具（`uwb_uhd_sc16_pipeline_runner.cc`、`uwb_offline_postprocess_dump.cc`、`uwb_uhd_sc16_capture.cc`、`fixed_tone_cancel_replay.cc`）的 ~114 处交互式 `std::cerr` 暂不改。
- `apps/openuwb_rx/console_reporter.*`、`--help`、`--dry-run` 等标准输出协议保持不变。

### 4.3 `tools/check_layer_boundaries.py` 新增 `[LOG]` 静态门禁

- 扫描目录：`lib/radio/`、`lib/runtime/`、`apps/openuwb_rx/`、`apps/openuwb_tx/`、`apps/openuwb_radar/`（全部 `.h`/`.cc`）。
- 规则：剔除注释后禁止出现 `std::cerr` 与 `fprintf\s*\(\s*stderr`，统一要求通过 `<openuwb/support/log.h>` 的 `UWB_LOG_*` 输出诊断日志。

---

## 5. 文档更新与验收标准

### 5.1 需同步更新的文档

1. **`docs/README.md`**：在“2026-12 原生架构统一重构执行方案”下索引本执行方案：`OpenCode执行方案_SIMD门禁统一与APP工具及日志收敛_2026-12-09.md`。
2. **`docs/guides/原生UHD与C++构建使用说明.md`**：将安装二进制清单更新为 `openuwb_rx`、`openuwb_tx`、`openuwb_radar`、`openuwb_capture`（注明 `openuwb_pipeline_runner` 与 `uwb_offline_postprocess_dump` 仅在 build 目录提供，不再安装到 `bin/`）。
3. **`docs/开发状态.md`**：追加 2026-12-09 收尾重构记录与验证范围（纯软件/编译验证，未上板）。

### 5.2 验收命令清单

```sh
# 1. 静态门禁（含扩展后的全数学域 [SIMD] 与新增 [LOG]）
python3 tools/check_layer_boundaries.py

# 2. dev-avx2 全量构建与非硬件/非 heavy 回归
env -u LD_LIBRARY_PATH cmake --preset dev-avx2
env -u LD_LIBRARY_PATH cmake --build --preset dev-avx2 -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev-avx2 \
  -LE heavy -E uwb_qa_uwb_uhd_backend_device --output-on-failure -j

# 3. scalar-debug 全量构建、回归与零 AVX2 指令净度核验
env -u LD_LIBRARY_PATH cmake --preset scalar-debug
env -u LD_LIBRARY_PATH cmake --build --preset scalar-debug -j
env -u LD_LIBRARY_PATH ctest --test-dir build/scalar-debug \
  -LE heavy -E uwb_qa_uwb_uhd_backend_device --output-on-failure -j
test "$(objdump -d build/scalar-debug/lib/libopenuwb_dsp.a \
  build/scalar-debug/lib/libopenuwb_phy_hrp.a \
  build/scalar-debug/lib/libopenuwb_sic.a \
  build/scalar-debug/lib/libopenuwb_sensing.a | grep -Ec '%ymm|vfmadd|vfmsub')" -eq 0

# 4. no-uhd 全量构建、CTest 与临时前缀安装验证
env -u LD_LIBRARY_PATH cmake --preset no-uhd
env -u LD_LIBRARY_PATH cmake --build --preset no-uhd -j
env -u LD_LIBRARY_PATH ctest --test-dir build/no-uhd -LE heavy --output-on-failure -j
rm -rf /tmp/openuwb-polish-check
env -u LD_LIBRARY_PATH cmake --install build/no-uhd --prefix /tmp/openuwb-polish-check
ls -1 /tmp/openuwb-polish-check/bin | sort   # 应仅含 openuwb_capture, openuwb_radar, openuwb_rx, openuwb_tx
env -u LD_LIBRARY_PATH tests/integration/install_consumer/run_native_install_consumer.sh \
  --prefix /tmp/openuwb-polish-check

# 5. native-avx512 编译验证（确认 3 个 *_avx512.cc 白名单无回归）
env -u LD_LIBRARY_PATH cmake --preset native-avx512
env -u LD_LIBRARY_PATH cmake --build --preset native-avx512 -j

# 6. 迁移后的雷达 Python 自测脚本验证
PYTHONDONTWRITEBYTECODE=1 python3 tools/radar/test_cir_udp_format.py
PYTHONDONTWRITEBYTECODE=1 python3 tools/radar/test_freq_plan.py
PYTHONDONTWRITEBYTECODE=1 python3 tools/radar/test_echo_cir_jam_plan.py
PYTHONDONTWRITEBYTECODE=1 python3 tools/radar/x410_uwb_radar_validate_selftest.py
```
