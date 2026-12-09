# OpenCode 执行方案：Stage A 构建规范化与 CI 门禁及开源门面治理（2026-12-09）

> 执行记录（2026-12-09）：按方案在 `refactor/stage-a-build-ci-hygiene` 分支完成
> A1→A3→A2，未 push。两点与方案字面有出入：(1) §2.3 验收 grep 的
> `uwb_qa_.*\.cc` 会命中保留的 PCH 原型源文件路径 `openuwb_qa_pch_proto.cc`
>（方案同时要求保留该行），其余目标名已清零；(2) 本地 TSan 触发既有
> `ScheduledRxEngine`/`BoundedSlotPool` 数据竞争报告且
> `tx_pipeline_realtime` 在 TSan 下不可行地慢，`tsan-runtime` Job 已加
> `--timeout 900` 并如实待修（详见开发状态 Stage A 记录）。本地无 clang++，
> Clang Job 未经本地验证。

## 1. 文档信息与重构目标

- **前置基线**：`main` 分支 `221040f`（已完成单向分层 DAG、Layer-1A 纯化、多 USRP Radio 解耦、Runtime 调用契约统一、TWR 原型归档、DSP/PHY SIMD 门禁统一、`apps/` 根目录收敛与 `support/log.h` 收敛）。建议基于最新 `main` 切出独立工作分支 `refactor/stage-a-build-ci-hygiene`；**未经用户明确指令，不自动执行 `git push`**。
- **阶段定位**：本方案对应 [开源工程化审视与后续重构路线图（2026-12-09）](../design/开源工程化审视与后续重构路线图_2026-12-09.md) 的 **Stage A**——不触碰 DSP/PHY/SIC/Sensing 数值内核，优先补齐自动化质量防线、规范化 CMake 构建与安装契约，并清理开源门面历史遗留。
- **三大改造阶段（建议按 Phase A1 → Phase A3 → Phase A2 顺序推进）**：
  1. **Phase A1 — CMake 构建规范化与编译告警门禁**：
     - 使用 `include(CTest)`（`BUILD_TESTING`）解耦 `Boost::unit_test_framework`；
     - 补齐仓内 10 个库目标的 `openuwb::*` `ALIAS`，移除根 `CMakeLists.txt` 全局 `include_directories()`；
     - 去除测试可执行文件与 CTest 用例名的 `.cc` 后缀历史包袱；
     - 默认开启 `UWB_ENABLE_WARNINGS=ON`，新增 `UWB_WARNINGS_AS_ERRORS`（默认 `OFF`，CI 开启 `ON`），并清零 GCC/Clang 现有告警。
  2. **Phase A2 — CI 自动化门禁补盲与 AVX-512 隔离校验**：
     - 新增 `tools/check_avx512_isolation.py` 校验 `zmm` 指令仅存在于 3 个 AVX-512 白名单 TU；
     - 在 `CMakePresets.json` 新增 `tsan` preset；
     - 升级 `.github/workflows/ci.yml`，接入 `check_layer_boundaries.py`、增量 `clang-format`、Clang 编译矩阵、`asan-ubsan`、`tsan-runtime`、`-DBUILD_TESTING=OFF` 纯库构建验证及 `native-avx512` 编译与隔离检查。
  3. **Phase A3 — 开源门面卫生、版权合规与 `tools/perf*` 收敛**：
     - 清理 6 个文件残留的 `Free Software Foundation, Inc.` 版权头（严禁修改 `LICENSE`）及无主体 `Copyright 2026` 头，统一为 `Copyright (c) 2026 OpenUWB Contributors` + `SPDX-License-Identifier: GPL-3.0-or-later`；
     - 清除公共头与库中残留的 `gr_complex` 别名（统一改为 `std::complex<float>`），并在 `tools/check_layer_boundaries.py` 增加静态禁止门禁；
     - 将 `tools/perf/` 合并至 `tools/performance/` 并补充索引说明。

### 1.1 不可突破红线

1. **零数值改动**：不修改任何 DSP / PHY / SIC / Sensing 算法核、浮点累加顺序与既有 QA 容差。
2. **构建与环境约定**：禁止 `-march=native`；所有 `cmake` / `ctest` 命令统一前缀 `env -u LD_LIBRARY_PATH`。
3. **下游友好与增量格式约束**：
   - `UWB_WARNINGS_AS_ERRORS` 在 `CMakeLists.txt` 中默认必须为 `OFF`（仅 CI 显式传 `-DUWB_WARNINGS_AS_ERRORS=ON`），避免未来新版编译器因新增告警阻塞外部下游用户构建。
   - CI 的 `clang-format --dry-run --Werror` 仅检查 PR 增量改动的 C/C++ 文件，**禁止**在 Stage A 对全仓执行无差别格式化（避免制造大量无关 diff）。
4. **证据边界诚实**：本方案所有交付物均为纯软件/编译/静态检查/Sanitizer 验证，不声称硬件上板或 ABBA 性能结论。

---

## 2. Phase A1 — CMake 构建规范化与编译告警门禁

### 2.1 `BUILD_TESTING` 解耦 `Boost::unit_test_framework`

| 文件路径 | 现状位置 | 目标改动 |
| :--- | :--- | :--- |
| `CMakeLists.txt` | L8 `enable_testing()` | 替换为 `include(CTest)`（自动提供默认 `ON` 的 `BUILD_TESTING` 缓存选项） |
| `CMakeLists.txt` | L29 `find_package(Boost REQUIRED COMPONENTS unit_test_framework)` | 放入 `if(BUILD_TESTING)` 分支内；`-DBUILD_TESTING=OFF` 时不查找 Boost |
| `CMakeLists.txt` | L341 `add_subdirectory(tests)` | 放入 `if(BUILD_TESTING)` 分支内 |
| `lib/CMakeLists.txt` | L116-139 `uwb_uhd_burst_dry_run` 与两个 `add_test(...)` | 用 `if(BUILD_TESTING AND UWB_ENABLE_RADAR)` 包裹测试可执行文件及 `add_test()`（确保 `ctest` 关闭时不注册测试目标） |
| `apps/CMakeLists.txt` | L45、L49、L136 三处 `add_test(...)` | 各自放入 `if(BUILD_TESTING)` 分支内 |

- **验收目标**：`cmake -S . -B /tmp/openuwb-no-boost -G Ninja -DBUILD_TESTING=OFF -DENABLE_UHD_BACKEND=OFF` 配置阶段不触发 `find_package(Boost)`，可正常编译全部库及 `openuwb_rx`、`openuwb_tx`、`openuwb_radar`、`openuwb_capture`。

### 2.2 补齐仓内 `openuwb::*` `ALIAS` Target 并移除全局 `include_directories()`

1. **注册全部 10 个 `openuwb::*` `ALIAS` Target**：
   - 在 `lib/CMakeLists.txt` 紧邻 `EXPORT_NAME`（L68-91）之后，为已创建的全部库目标补齐 `ALIAS`：
     - `openuwb::support` → `openuwb_support`
     - `openuwb::dsp` → `openuwb_dsp`
     - `openuwb::phy_hrp` → `openuwb_phy_hrp`
     - `openuwb::sic` → `openuwb_sic`（加 `if(TARGET ...)` 守卫）
     - `openuwb::sensing` → `openuwb_sensing`（加 `if(TARGET ...)` 守卫）
     - `openuwb::radio` → `openuwb_radio`（加 `if(TARGET ...)` 守卫）
     - `openuwb::runtime_core` → `openuwb_runtime_core`（加 `if(TARGET ...)` 守卫）
     - `openuwb::runtime_tx` → `openuwb_runtime_tx`（加 `if(TARGET ...)` 守卫）
     - `openuwb::runtime_rx` → `openuwb_runtime_rx`（加 `if(TARGET ...)` 守卫）
     - `openuwb::runtime_sensing` → `openuwb_runtime_sensing`（加 `if(TARGET ...)` 守卫）
   - 说明：若将来某个子目录在 `target_link_libraries` 中直接引用 `openuwb::*` 别名，需确保该 `ALIAS` 已在引用前定义（或放在各自子域 `lib/<domain>/CMakeLists.txt` 中紧随 `add_library(...)` 之后定义，推荐后者以保证同级/下游即时可用）。
2. **移除全局 `include_directories()`**：
   - 删除根 `CMakeLists.txt:253` 的 `include_directories(${CMAKE_CURRENT_BINARY_DIR}/include)`。
   - 在 `lib/support/CMakeLists.txt:6-8` 的 `target_include_directories(openuwb_support PUBLIC ...)` 中追加：
     ```cmake
     $<BUILD_INTERFACE:${CMAKE_BINARY_DIR}/include>
     ```
   - **关键坑点处理**：`tests/CMakeLists.txt:72,87` 的两个 PCH 原型目标 `uwb_qa_pch_plain` 和 `uwb_qa_pch_simd` 只在 `PRIVATE` 包含了 `../include`，**未链接** `openuwb_support`。移除全局 `include_directories` 后，必须在这两处同步追加 `${CMAKE_BINARY_DIR}/include`，否则编译 PCH 时会找不到生成的 `openuwb/support/simd_config.h` 与 `openuwb/support/timing_config.h`。
   - **核验**：全局搜索 `include_directories(`（`CMakeLists.txt`、`lib/`、`apps/`、`tests/`、`include/`），确认全仓不再有目录级全局 `include_directories()`。

### 2.3 去除测试可执行文件与 CTest 用例名的 `.cc` 后缀

1. **修改注册逻辑**：
   - `tests/CMakeLists.txt:384`：将 `get_filename_component(qa_name "${qa_source}" NAME)` 改为 `get_filename_component(qa_name "${qa_source}" NAME_WE)`。
2. **全量更新联动引用点**：
   - `tests/CMakeLists.txt`：
     - 更新顶部过时注释（L16-19 关于保留 `.cc` 后缀的说明）；
     - 更新 `UWB_SHARDED_QA_BINARIES`（L376-380）：去掉 `.cc` 后缀；
     - 更新 `uwb_register_qa(qa_uwb_uhd_backend_device ...)` 及 `set_tests_properties(uwb_qa_uwb_uhd_backend_device ...)`（L399-403）；
     - 更新 `uwb_qa_set_testdata_dir`、SIMD 目标列表、`UWB_QA_PCH_SIMD_TARGETS`、分片测试（`add_test` / `set_tests_properties`）及测试标签列表（L418-458、L622-821）中全部 `uwb_qa_*.cc`（**保留** L70 `openuwb_qa_pch_proto.cc` 源码文件路径）。
   - `.github/workflows/ci.yml:106-114`：同步更新 `out-of-tree-check` 中的 `--target` 与 `ctest -R` 正则（去掉 `\.cc`）。
   - `AGENTS.md:59,69`：同步将示例中的 `uwb_qa_uwb_uhd_backend_device.cc` 更新为 `uwb_qa_uwb_uhd_backend_device`。
3. **验收断言**：
   ```sh
   git grep -n "uwb_qa_.*\.cc" -- CMakeLists.txt tests/ tools/ apps/ lib/ .github/ AGENTS.md
   ```
   必须返回空结果（exit code 1）。

### 2.4 默认开启编译告警并新增 `UWB_WARNINGS_AS_ERRORS`

1. **`CMakeLists.txt:41-45` 改造**：
   - 将 `UWB_ENABLE_WARNINGS` 默认值由 `OFF` 改为 `ON`。
   - 新增 `option(UWB_WARNINGS_AS_ERRORS "Treat compiler warnings as errors (-Werror)" OFF)`。
   - 在 `UWB_ENABLE_WARNINGS AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang"` 时启用：
     `-Wall -Wextra -Wshadow -Wnon-virtual-dtor`（并实测 `-Wpedantic`；若第三方 Boost/UHD 头无误报则一并纳入，若存在不可控第三方宏/扩展误报则在配置注释中说明取舍）。
   - 当 `UWB_WARNINGS_AS_ERRORS` 为 `ON` 时追加 `-Werror`。
2. **告警清零**：
   - 分别用 GCC 与 Clang（`-DUWB_ENABLE_WARNINGS=ON -DUWB_WARNINGS_AS_ERRORS=ON`）全量编译 `no-uhd` 与 `scalar-debug`，逐处修复真实告警根因（如变量遮蔽、未使用参数/变量、隐式窄化、缺失虚析构等），禁止滥用 `#pragma GCC diagnostic ignored` 掩盖自身代码问题。

---

## 3. Phase A2 — CI 自动化门禁补盲与 AVX-512 隔离校验

### 3.1 新增 `tools/check_avx512_isolation.py`

- **定位**：验证 `native-avx512` 构建在开启 AVX-512 编译时，**仅** 3 个白名单 TU 使用 `zmm` 寄存器指令，其余所有 TU（特别是 `openuwb_support` 与公共基线路径）保持零 AVX-512 指令泄漏，防止在无 AVX-512 的机器上启动即触发 `SIGILL`。
- **白名单对齐**：与 `tools/check_layer_boundaries.py` 中的 `SIMD_AVX512_WHITELIST` 保持一致：
  - `simd_kernels_avx512.cc`
  - `uwb_rational_resampler_avx512.cc`
  - `uwb_resampler_transposed_avx512.cc`
- **实现要求**：
  - CLI 参数：`--build-dir <path>`（默认 `build/native-avx512`）。
  - 递归扫描 `--build-dir` 下全部 `*.o`（排除 `CMakeFiles/CompilerId*`、`CMakeTmp` 等 CMake 探针目录）。
  - 调用 `objdump -d <obj>` 检查反汇编中是否出现 `zmm[0-9]+`：
    - 非白名单 `.o`：一旦检测到 `zmm` 指令立刻报错并打印文件名与匹配指令，最终返回非零退出码；
    - 3 个白名单 `.o`：断言至少包含一条 `zmm` 指令（防止条件编译意外退化为空实现）。

### 3.2 `CMakePresets.json` 新增 `tsan` Preset

- 参照 `asan-ubsan`（L125-140、L176-178、L238-243），新增 `tsan` configure / build / test preset：
  - `generator`: `"Ninja"`
  - `binaryDir`: `"${sourceDir}/build/${presetName}"`
  - `cacheVariables`:
    - `CMAKE_BUILD_TYPE`: `"Debug"`
    - `UWB_SIMD`: `"SCALAR"`
    - `ENABLE_UHD_BACKEND`: `"OFF"`
    - `UWB_BUILD_EXPERIMENTS`: `"OFF"`
    - `UWB_DEV_SCOPE`: `"all"`
    - `CMAKE_CXX_FLAGS`: `"-fsanitize=thread -fno-omit-frame-pointer"`
    - `CMAKE_EXE_LINKER_FLAGS`: `"-fsanitize=thread"`
    - `CMAKE_SHARED_LINKER_FLAGS`: `"-fsanitize=thread"`

### 3.3 升级 `.github/workflows/ci.yml`

在保留既有检查的基础上，完成以下 7 项补盲：

| Job / 改动点 | 运行内容与门禁要求 |
| :--- | :--- |
| **`lint-and-boundaries`（新增）** | 1. 执行 `python3 tools/check_layer_boundaries.py`（秒级静态门禁）；<br>2. 仅在 `pull_request` 事件下，收集 `git diff --name-only --diff-filter=ACM origin/${{ github.base_ref }}...HEAD -- '*.h' '*.hpp' '*.cc' '*.cpp'`，若非空则执行 `clang-format --dry-run --Werror` 校验增量代码格式 |
| **`build-no-uhd`（加强）** | 开启 `-DUWB_WARNINGS_AS_ERRORS=ON` |
| **`build-scalar-debug`（加强）** | 开启 `-DUWB_WARNINGS_AS_ERRORS=ON` |
| **`out-of-tree-check`（加强）** | 在原有基础上增加一组 `-DBUILD_TESTING=OFF -DENABLE_UHD_BACKEND=OFF` 配置与编译（**不安装 Boost** 或验证脱离 Boost 配置编译 `openuwb_rx openuwb_tx openuwb_radar openuwb_capture` 通过），同时更新无 `.cc` 后缀的测试目标名 |
| **`build-clang`（新增）** | Ubuntu 22.04 安装 `clang lld`（及其它依赖），设置 `CXX=clang++`，使用 `no-uhd` preset + `-DUWB_WARNINGS_AS_ERRORS=ON -DUWB_BUILD_EXPERIMENTS=OFF`，运行 `-LE "heavy|legacy_diag"` 测试 |
| **`asan-ubsan`（新增）** | 配置并构建 `asan-ubsan` preset，运行 `ctest --test-dir build/asan-ubsan -L "core|rx_sic|sensing" -LE "heavy" --output-on-failure -j"$(nproc)"` |
| **`tsan-runtime`（新增）** | 配置并构建 `tsan` preset，运行多线程 Runtime QA：`uwb_qa_uwb_uhd_sc16_pipeline`、`uwb_qa_uwb_live_packet_processor_sic`、`uwb_qa_uwb_monostatic_echo_pipeline`、`uwb_qa_uwb_tx_pipeline_realtime`、`uwb_qa_uwb_runtime_contract`、`uwb_qa_uwb_radar_control` |
| **`avx512-compile-and-isolation`（新增）** | 配置并全量编译 `native-avx512`（传 `-DENABLE_UHD_BACKEND=OFF -DUWB_BUILD_EXPERIMENTS=OFF -DUWB_WARNINGS_AS_ERRORS=ON`），运行 `python3 tools/check_avx512_isolation.py --build-dir build/native-avx512` |

---

## 4. Phase A3 — 开源门面卫生、版权合规与 `tools/perf*` 收敛

### 4.1 版权头与 SPDX 合规清理

1. **替换残留 `Free Software Foundation, Inc.` 的 6 个文件**（**严禁修改根目录 `LICENSE` 文件**）：
   - `CMakeLists.txt`
   - `lib/CMakeLists.txt`
   - `apps/CMakeLists.txt`
   - `tests/CMakeLists.txt`
   - `include/openuwb/support/api.h`（同步移除过时的 `gr_modtool` / `gr-uwb` 模板注释）
   - `.github/CONTRIBUTING.md`（若其中引用 FSF 版权模板说明，更新为 OpenUWB Contributors 模板）
   - 统一 CMake/Python 文件头：
     ```cmake
     # Copyright (c) 2026 OpenUWB Contributors
     # SPDX-License-Identifier: GPL-3.0-or-later
     ```
   - 统一 C/C++ 文件头：
     ```cpp
     // Copyright (c) 2026 OpenUWB Contributors
     // SPDX-License-Identifier: GPL-3.0-or-later
     ```
2. **补齐无主体 `Copyright 2026` 头**：
   - 全仓扫描 `git grep -n "Copyright 2026" -- include/ lib/ apps/ tests/ tools/ CMakeLists.txt cmake/`，将缺少版权主体（仅写 `Copyright 2026` 而无 `OpenUWB Contributors`）的注释统一补全为 `Copyright (c) 2026 OpenUWB Contributors`。

### 4.2 清除公共头与库中的 `gr_complex` 遗留

1. **替换范围**：
   - `include/openuwb/dsp/`（4 个文件）：`rational_resampler.h`（移除 `using gr_complex = std::complex<float>;` 并将所有 `gr_complex` 改为 `std::complex<float>`）、`rational_resampler_avx512.h`、`resampler_transposed.h`、`simd_kernels_avx512.h`；
   - `lib/dsp/`（5 个文件）：`resampler_core_impl.h`、`simd_kernels_avx512.cc`、`uwb_rational_resampler_avx512.cc`、`uwb_resampler_transposed.cc`、`uwb_resampler_transposed_avx512.cc`；
   - `tests/`（24 个引用 `gr_complex` 的测试文件）：全部改为 `std::complex<float>`（确保公共头不再提供 `gr_complex` 后所有 QA 编译通过）。
2. **静态门禁加固**：
   - 在 `tools/check_layer_boundaries.py` 新增检查规则：禁止 `include/` 与 `lib/` 目录下任意代码出现 `gr_complex`（允许在说明文档 `docs/` 中作为历史术语提及）。

### 4.3 合并 `tools/perf/` 至 `tools/performance/`

1. 使用 `git mv` 将 `tools/perf/` 下全部 3 个脚本迁入 `tools/performance/` 并移除空目录 `tools/perf/`：
   - `tools/perf/abba_refactor_acceptance.py` → `tools/performance/abba_refactor_acceptance.py`
   - `tools/perf/run_avx512_abba.py` → `tools/performance/run_avx512_abba.py`
   - `tools/perf/run_demod_sic_abba.py` → `tools/performance/run_demod_sic_abba.py`
2. 更新上述 3 个脚本内部的 usage 注释示例路径（`tools/perf/` → `tools/performance/`）。
3. 新增 `tools/performance/README.md`，简明列出 `tools/performance/` 下各脚本的职责（ABBA 验收、AVX-512 基准、SC16/Equiripple 矩阵评估等）。
4. 说明：历史实验报告 `docs/performance/*.md` 保留历史事实记录（如当时路径引用），无需强改历史文档正文；若 `docs/README.md` 或活跃指引中有链接指向 `tools/perf/` 则同步更新。

---

## 5. 推荐执行顺序与全量验收清单

### 5.1 推荐执行顺序

1. **Step 1（Phase A1）**：完成 CMake 构建规范化、移除 `.cc` 测试后缀、开启默认告警并修净 GCC 编译告警。
2. **Step 2（Phase A3）**：完成版权头清理、`gr_complex` 清除与 `tools/perf/` 合并。
3. **Step 3（Phase A2）**：新增 `tools/check_avx512_isolation.py`、新增 `tsan` preset，并在本地逐一验证与 `.github/workflows/ci.yml` 对应的全部检查项；若本地安装有 `clang++`，同步完成 Clang 告警清零验证。

### 5.2 本地验收命令清单（全部通过后方可汇报完成）

```sh
# 1. 架构边界与静态门禁
python3 tools/check_layer_boundaries.py
git grep -n "uwb_qa_.*\.cc" -- CMakeLists.txt tests/ tools/ apps/ lib/ .github/ AGENTS.md && exit 1 || true
git grep -n "gr_complex" -- include/ lib/ tests/ && exit 1 || true

# 2. 日常 dev-avx2 闭环 + Python 单元测试
env -u LD_LIBRARY_PATH cmake --preset dev-avx2 -DUWB_WARNINGS_AS_ERRORS=ON
env -u LD_LIBRARY_PATH cmake --build --preset dev-avx2 -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev-avx2 -LE "heavy|legacy_diag" --output-on-failure -j
python3 -m unittest \
  tools/radar/test_cir_udp_format.py \
  tools/radar/test_freq_plan.py \
  tools/radar/test_echo_cir_jam_plan.py

# 3. 无 Boost 构建验证（BUILD_TESTING=OFF）
env -u LD_LIBRARY_PATH cmake -S . -B /tmp/openuwb-no-boost -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DENABLE_UHD_BACKEND=OFF -DUWB_WARNINGS_AS_ERRORS=ON
env -u LD_LIBRARY_PATH cmake --build /tmp/openuwb-no-boost -j

# 4. no-uhd 全量 + install_consumer 导出校验
env -u LD_LIBRARY_PATH cmake --preset no-uhd -DUWB_WARNINGS_AS_ERRORS=ON
env -u LD_LIBRARY_PATH cmake --build --preset no-uhd -j
env -u LD_LIBRARY_PATH ctest --test-dir build/no-uhd -LE "heavy|legacy_diag" --output-on-failure -j
env -u LD_LIBRARY_PATH cmake --install build/no-uhd --prefix /tmp/openuwb-stagea-install
tests/integration/install_consumer/run_native_install_consumer.sh --prefix /tmp/openuwb-stagea-install

# 5. scalar-debug 验证
env -u LD_LIBRARY_PATH cmake --preset scalar-debug -DUWB_WARNINGS_AS_ERRORS=ON
env -u LD_LIBRARY_PATH cmake --build --preset scalar-debug -j
env -u LD_LIBRARY_PATH ctest --test-dir build/scalar-debug -L "core|rx_sic|sensing" -LE "heavy" --output-on-failure -j

# 6. native-avx512 编译 + ZMM 隔离校验
env -u LD_LIBRARY_PATH cmake --preset native-avx512 -DENABLE_UHD_BACKEND=OFF -DUWB_WARNINGS_AS_ERRORS=ON
env -u LD_LIBRARY_PATH cmake --build --preset native-avx512 -j
python3 tools/check_avx512_isolation.py --build-dir build/native-avx512

# 7. ASan+UBSan 与 TSan 验证
env -u LD_LIBRARY_PATH cmake --preset asan-ubsan -DUWB_WARNINGS_AS_ERRORS=ON
env -u LD_LIBRARY_PATH cmake --build --preset asan-ubsan -j
env -u LD_LIBRARY_PATH ctest --test-dir build/asan-ubsan -L "core|rx_sic|sensing" -LE "heavy" --output-on-failure -j

env -u LD_LIBRARY_PATH cmake --preset tsan -DUWB_WARNINGS_AS_ERRORS=ON
env -u LD_LIBRARY_PATH cmake --build --preset tsan -j
env -u LD_LIBRARY_PATH ctest --test-dir build/tsan \
  -R "^(uwb_qa_uwb_uhd_sc16_pipeline|uwb_qa_uwb_live_packet_processor_sic|uwb_qa_uwb_monostatic_echo_pipeline|uwb_qa_uwb_tx_pipeline_realtime|uwb_qa_uwb_runtime_contract|uwb_qa_uwb_radar_control)$" \
  --output-on-failure -j
```

> **提示**：若本地环境未安装 `clang++`，请在最终报告中明确标注“Clang 矩阵将由 GitHub Actions `build-clang` Job 覆盖，本地未执行 Clang 编译”。
