# OpenCode 执行方案：测试框架破坏性重构（Test Architecture v2）

> **基线**：`main@63356d6`（Stage B 合入后）
> **推荐分支 / Worktree**：`refactor/test-architecture-v2`（`.worktrees/test-architecture-v2`）
> **核心原则**：**0% 覆盖率损失、0% 容差放宽、单一测试真相源、10x–30x Debug/Sanitizer 提速、~90% 链接数削减**

---

## 0. 重构背景与硬性约束

当前 `tests/` 存在 73 个单测 `.cc`（48,463 行、740 个 `BOOST_*_TEST_CASE`、0 个重名用例），对应 70+ 个独立可执行文件，且存在以下工程问题：

1. `tests/CMakeLists.txt` 中 `UWB_SHARDED_QA_BINARIES` 列表带 `.cc` 后缀，而 `qa_name` 已去掉 `.cc`，导致 `NO_DEFAULT_TEST` 从未生效，4 个最重测试全部跑两遍。
2. `CMakePresets.json` 中 `scalar-debug`、`asan-ubsan`、`tsan` 全部以 `-O0` + `UWB_SIMD=SCALAR` 运行密集 DSP，单测（如 `qa_uwb_sfd_refactor` 200 次纯噪声循环）在 Sanitizer 下独占单核 85–115s。
3. 单元确定性测试与蒙特卡洛统计扫描混跑；`testPresets` 缺少默认并发度与过滤。
4. `add_test()` 散落在 `tests/CMakeLists.txt`、`apps/CMakeLists.txt`、`lib/CMakeLists.txt` 与 `.github/workflows/ci.yml` 四处；`tests/integration/__pycache__/` 存在历史残留 `.pyc`。

**不可违反的红线**：

- **保留 Boost.Test 断言语法**：`BOOST_CHECK_CLOSE` 为百分比容差语义，**禁止**迁移至 GTest/Catch2，避免静默容差偏移。
- **零覆盖丢失**：重构后全部测试二进制 `--list_content` 汇总用例数 **>= 740**（原始 740 个 case 全部保留，不得删除任何算法检查）。
- **严格单向依赖与作用域**：不得破坏 `UWB_DEV_SCOPE=all|rx|tx|radar`、`BUILD_TESTING=OFF` 零 Boost 查找、`UWB_WARNINGS_AS_ERRORS=ON`、以及 `UWB_SIMD=SCALAR|AVX2|AVX512`。
- **所有命令前缀**：`env -u LD_LIBRARY_PATH`，不修改任何算法数值逻辑与 QA 容差。

---

## 1. 基线快照（改动前必做）

在动手修改任何文件前，先在干净工作区记录基线数据（用于 Phase T4 验收对比）：

```sh
# 1. 记录 CTest 注册数与 Boost 用例总数
env -u LD_LIBRARY_PATH cmake --preset dev-avx2
env -u LD_LIBRARY_PATH cmake --build --preset dev-avx2 -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev-avx2 -N | tail -n 5

# 2. 记录重构前墙钟耗时（至少采样 dev-avx2、scalar-debug、asan-ubsan）
env -u LD_LIBRARY_PATH ctest --test-dir build/dev-avx2 -LE legacy_diag --output-on-failure -j"$(nproc)"
```

---

## 2. Phase T1 — Preset 止血、测试收口与共享基础设施

### 2.1 修复 `CMakePresets.json`

1. **`scalar-debug`**：补充 `"CMAKE_CXX_FLAGS_DEBUG": "-Og -g"`（与 CI 对齐，告别 `-O0`）。
2. **`asan-ubsan`**：
   - 将 `UWB_SIMD` 从 `"SCALAR"` 改为 `"AUTO"`（Sanitizer 检测内存/UB 无需强绑标量）；
   - 将编译/链接标志显式设置为 `-O1 -g -fno-omit-frame-pointer -fsanitize=address,undefined`（或设为 `RelWithDebInfo` 并覆盖优化级为 `-O1`），禁止 `-O0` 跑 DSP。
3. **`tsan`**：
   - 将 `UWB_SIMD` 从 `"SCALAR"` 改为 `"AUTO"`；
   - 显式使用 `-O1 -g -fno-omit-frame-pointer -fsanitize=thread`。
4. **`testPresets`**：
   - 为所有已有 `testPresets` 补充 `"execution": {"jobs": 0}`（CTest 3.20+ 默认按处理器核心并发，或显式 `"jobs": 8` / 由调用方覆盖）及 `"filter": {"exclude": {"label": "^(tier:mc|tier:legacy|tier:device)$"}}`，防止误触单线程全量跑蒙特卡洛；
   - 新增 3 个语义化 `testPresets`（基于 `dev-avx2`）：
     - `fast`：仅跑 `tier:unit`（日常秒级闭环）；
     - `pr`：跑 `tier:unit|tier:integration`，排除 `tier:mc|tier:legacy|tier:device`；
     - `mc`：仅跑 `tier:mc`（统计扫描）。

### 2.2 单一测试真相源（收口至 `tests/CMakeLists.txt`）

1. **从 `apps/CMakeLists.txt` 迁出**：
   - `uwb_qa_dw3000_live_console`（当 `TARGET openuwb_rx` 且 `Python3_Interpreter_FOUND` 时在 `tests/CMakeLists.txt` 注册，标签 `tier:integration;domain:runtime`）；
   - `uwb_qa_fullpacket_compare_py`、`uwb_qa_discrete_cir_compare_py`（当 `UWB_BUILD_EXPERIMENTS` 且 `Python3_Interpreter_FOUND` 时在 `tests/CMakeLists.txt` 注册，标签 `tier:legacy;domain:sic`）。
2. **从 `lib/CMakeLists.txt` 迁出**：
   - `uwb_uhd_burst_dry_run` 可执行目标及其两个 `add_test()`（`uwb_uhd_burst_dry_run`、`uwb_uhd_burst_dry_run_rejects_invalid_config`）移入 `tests/CMakeLists.txt`（受 `UWB_ENABLE_RADAR` 门控，标签 `tier:integration;domain:radio`）。
3. **收编 Python Radar 单测**：
   - 将 `ci.yml` 中手工执行的 3 个脚本纳入 `tests/CMakeLists.txt`（受 `Python3_Interpreter_FOUND` 门控，标签 `tier:unit;domain:sensing`）：
     - `tools/radar/test_cir_udp_format.py`
     - `tools/radar/test_freq_plan.py`
     - `tools/radar/test_echo_cir_jam_plan.py`
4. **清理历史垃圾**：删除 `tests/integration/__pycache__/`（及任何残余 `.pyc`）。

### 2.3 新建 `tests/common/` 共享测试基础设施

1. **`tests/common/test_main.cc`**：
   - 唯一包含 `#define BOOST_TEST_DYN_LINK` 与 `#include <boost/test/unit_test.hpp>` 的入口 TU；
   - `BOOST_TEST_MODULE` 通过每个聚合测试目标的 `target_compile_definitions(... PRIVATE BOOST_TEST_MODULE=<target>)` 传入；
   - **禁止**对 `test_main.cc` 复用 PCH（防止宏冲突）。
2. **`tests/common/test_fixtures.h` / `tests/common/test_fixtures.cc`**（编为轻量静态库 `openuwb_test_common`）：
   - 提供进程内只读缓存（`const std::vector<std::complex<float>>&`）加载常用夹具：`reference_preamble.bin`、`golden/window.cfile`、`reference_preamble_code10_998p4.cf32`；
   - 提供确定性种子 AWGN 噪声序列生成器/复用缓冲助手，消除跨用例重复磁盘读取与重复 `std::mt19937` + `std::normal_distribution` 开销。

---

## 3. Phase T2 — 7 域聚合测试二进制与正交标签体系

### 3.1 聚合目标划分（70+ 二进制 → 7 域 + 2 条件目标）

彻底删除 `uwb_register_qa`、`UWB_QA_LINK_OVERRIDES` 和 `UWB_SHARDED_QA_BINARIES`，改用以下聚合可执行目标：

| 目标名 | 链接最小库 | 作用域条件 | 收编的测试源文件 |
|---|---|---|---|
| `openuwb_test_support` | `openuwb_support` | 始终（`all` / `rx` / `tx` / `radar` 按需） | `support/qa_uwb_log.cc`、`support/qa_uwb_support_utils.cc`、`support/qa_uwb_timing.cc` |
| `openuwb_test_dsp` | `openuwb_dsp` | `all`/`rx`/`tx`/`radar`（按现有子集过滤） | `dsp/` 下纯 DSP 11 个文件（剔除下面的跨层文件） |
| `openuwb_test_phy` | `openuwb_phy_hrp`（及按需 `openuwb_sensing`/`openuwb_sic`） | `all`/`rx`/`tx` | `phy/` 下 17 个纯 PHY 文件 + `support/qa_uwb_defaults.cc` + `dsp/qa_uwb_sparse_pulse_kernels.cc` + `dsp/qa_uwb_tx_sparse_synth.cc` |
| `openuwb_test_sic` | `openuwb_sic` | `UWB_ENABLE_SIC`（`all`/`rx`/`radar`） | `sic/` 下 7 个核心文件（不含 3 个 `fullpacket_*` 历史诊断） |
| `openuwb_test_sensing` | `openuwb_sensing` | `UWB_ENABLE_RADAR`（`all`/`radar`） | `sensing/` 下 4 个文件 |
| `openuwb_test_radio` | `openuwb_radio` | `UWB_ENABLE_RADIO`（`all`/`rx`/`radar`） | `radio/qa_uwb_radio_capabilities.cc` |
| `openuwb_test_runtime` | `openuwb_runtime_*` + `uwb_tx_cli`（按 `UWB_DEV_SCOPE` 条件链接） | `UWB_ENABLE_RUNTIME` | `runtime/`（除 `fullpacket_fast_rx`）+ `tx/` 4 个 + `radio/qa_uwb_fixed_tone_cancel_source.cc` + `radio/qa_uwb_tx_pipeline.cc` + `phy/qa_uwb_rx_fused_cmf.cc` + `phy/qa_uwb_rx_fused_phr.cc` + `phy/qa_uwb_refactor_contracts.cc` |
| `openuwb_test_uhd_device` | `openuwb_radio` | `UWB_HAVE_UHD AND UWB_ENABLE_RADIO` | `radio/qa_uwb_uhd_backend_device.cc`（标签 `tier:device;domain:radio`） |
| `openuwb_test_legacy` | `openuwb_runtime_rx` + `openuwb_phy_hrp` + `openuwb_sic` | **`UWB_BUILD_EXPERIMENTS=ON`** | `dsp/qa_uwb_demod_sic_avx512.cc`、`runtime/qa_uwb_fullpacket_fast_rx.cc`、`sic/qa_uwb_fullpacket_cfo_diag.cc`、`sic/qa_uwb_fullpacket_payload_cache.cc`（标签 `tier:legacy`） |

> **关键检查**：当 `UWB_DEV_SCOPE=rx|tx|radar` 时，`openuwb_test_runtime` 和 `openuwb_test_phy` 必须只把当前作用域可见的 `.cc` 加入源文件列表，只链接当前作用域存在的库（例如 `tx` 作用域不编 `qa_uwb_tx_rx_loopback.cc` 且不链接 `openuwb_runtime_rx`），确保 `dev-rx` / `dev-tx` / `dev-radar` 三个 preset 零报错。

### 3.2 Boost.Test 多 TU 聚合必查清单（严防链接/PCH 踩坑）

1. **清除所有子文件里的 `BOOST_TEST_MODULE`**：
   必须从以下 10 个文件中删除 `#define BOOST_TEST_MODULE ...`（由 `test_main.cc` 统一提供）：
   - `qa_uwb_autocorr_gate.cc`、`qa_uwb_resampler_avx512.cc`、`qa_uwb_resampler_burst_opt.cc`、`qa_uwb_resampler_transposed.cc`
   - `qa_uwb_cfo_derotate.cc`
   - `qa_uwb_preamble_xcorr_acquisition.cc`、`qa_uwb_runtime_contract.cc`、`qa_uwb_target_lock_core.cc`、`qa_uwb_timed_rx_plan.cc`、`qa_uwb_uhd_sc16_pipeline.cc`
2. **清除 PCH 与测试 TU 上的 `BOOST_TEST_MAIN`**：
   `uwb_qa_pch_plain`、`uwb_qa_pch_simd` 及所有测试目标仅保留 `BOOST_TEST_DYN_LINK`，移除 `BOOST_TEST_MAIN`。
3. **Suite 包裹与命名规范**：
   每个 `.cc` 统一用 `BOOST_AUTO_TEST_SUITE(<suite_name>)` ... `BOOST_AUTO_TEST_SUITE_END()` 包裹（已有 suite 的 6 个文件同步规整命名），确保 `--run_test=<suite_name>` 能精确跑单文件全部 case。
4. **Helper 头文件 ODR 审计**：
   检查 `tests/unit/phy/demod_core_test_helpers.h`、`tests/unit/phy/hrp_mod_test_helpers.h`、`tests/unit/sic/preamble_sic_test_helpers.h`，确保所有非模板自由函数均标为 `inline` 或放入匿名 `namespace`，避免多 TU 链接入同一二进制时报 `multiple definition`。
5. **SIMD 与 PCH 兼容**：
   每个聚合目标统一调用 `uwb_simd_apply(<target>)` 并按需复用 `uwb_qa_pch_simd` / `uwb_qa_pch_plain`（不向包含 `test_main.cc` 的源文件强塞不一致的宏）。

### 3.3 正交标签与 `openuwb_register_suite` 宏

彻底废弃 `core` / `rx_sic` / `dsp_extra` / `infra` / `heavy` / `legacy_diag` / `radio_tx` / `radio_rx` / `arch`，统一改为 **Tier × Domain**：

- **Tier**：`tier:unit` | `tier:integration` | `tier:mc` | `tier:device` | `tier:legacy`
- **Domain**：`domain:support` | `domain:dsp` | `domain:phy` | `domain:sic` | `domain:sensing` | `domain:radio` | `domain:runtime` | `domain:infra`

提供统一注册函数：

```cmake
# openuwb_register_suite(<target> <suite>
#     TIER <unit|mc|integration|device|legacy>
#     DOMAIN <support|dsp|phy|sic|sensing|radio|runtime|infra>
#     [COST <number>] [TIMEOUT <sec>] [RUN_SERIAL])
```

- 注册 CTest 名为 `<domain>.<suite>`（如 `phy.demod_core_timing_cfo_sfd`），命令为 `$<TARGET_FILE:<target>> --run_test=<suite>`，工作目录 `${UWB_QA_WORKING_DIRECTORY}`。
- 为已知较慢的 suite（Release > 0.5s）设置较高 `COST`（如 `50`~`100`），使 CTest 并行调度时优先启动慢测试，消灭长尾。

---

## 4. Phase T3 — Unit / Monte Carlo 剥离、语义化命名与 CI 更新

### 4.1 剥离长尾蒙特卡洛循环（零覆盖损失）

1. **`qa_uwb_sfd_refactor.cc` → 建议 `git mv` 为 `tests/unit/phy/test_sfd_soft_polarity.cc`**：
   - 主 suite `sfd_soft_polarity`（`tier:unit`）：保留全部功能/边界/增量去旋转/零分配/假峰拒绝断言，原 200 窗纯噪声循环缩为 **8 窗确定性烟测**（单 `DemodScratch` 复用在循环外）；
   - 独立 suite `sfd_soft_polarity_mc`（`tier:mc`）：完整运行 **200 窗纯噪声虚警扫描**（循环外复用 `DemodScratch` + 共享噪声生成），统计门限与原测试完全一致（`false_alarms == 0`）。
2. **`qa_uwb_preamble_xcorr_acquisition.cc`**：
   - 将耗时最长的多组噪声虚警率/大样本 CFO 扫描拆入独立 suite `preamble_xcorr_acquisition_mc`（`tier:mc`）；
   - 保留确定性门限、错码拒绝、wrap/holdoff/reset、AVX2/Scalar 一致性与小样本烟测在 `preamble_xcorr_acquisition`（`tier:unit`）。
3. **`qa_uwb_demod_core_heavy_grid.cc` 与 `qa_uwb_preamble_sic_core_heavy.cc`**：
   - 全部 case 仅注册为 `tier:mc`（`phy.demod_core_heavy_grid_*` 与 `sic.preamble_sic_core_heavy`），彻底消除重复执行。
4. **历史重构命名规整（`git mv` 保留历史）**：
   - `qa_uwb_timing_refactor.cc` → `test_timing_fastpath.cc`
   - `qa_uwb_sfd_refactor.cc` → `test_sfd_soft_polarity.cc`
   - `qa_uwb_refactor_contracts.cc` → `test_demod_contracts.cc`

### 4.2 更新 CI 与开发文档

1. **`.github/workflows/ci.yml`**：
   - `build-no-uhd`、`build-clang`：运行 `ctest --preset no-uhd -L "tier:unit|tier:integration" --output-on-failure -j"$(nproc)"`；
   - `build-scalar-debug`：运行 `ctest --test-dir build/scalar-debug -L "tier:unit|tier:integration" --output-on-failure -j"$(nproc)"`；
   - `asan-ubsan`：不再绑 `SCALAR` 与 `-O0`，运行 `ctest --test-dir build/asan-ubsan -L "tier:unit" --output-on-failure -j"$(nproc)"`（可加跑快速 `tier:integration`）；
   - `tsan-runtime`：用 `-O1` 构建，在 `setarch -R` 下按新 CTest 名精确跑 3 个既有多线程干净 suite；
   - `out-of-tree-check`：更新目标名为新聚合目标（`openuwb_test_phy`、`openuwb_test_dsp`、`openuwb_test_runtime`），并用 `-R` 过滤对应 suite；
   - `python-tests`：改为直接通过 `ctest -R "sensing\.test_(cir_udp_format|freq_plan|echo_cir_jam_plan)"` 或保留轻量脚本但确保 CTest 已收口。
2. **更新 `AGENTS.md` 与 `docs/开发状态.md`**：刷新日常快闭环命令为 `ctest --test-dir build/dev-avx2 -L "tier:unit" --output-on-failure -j`。

---

## 5. Phase T4 — 验收矩阵与量化对比报告

完成全部改动后，**逐项执行并记录结果**（全部命令加 `env -u LD_LIBRARY_PATH`）：

1. **覆盖完整性核对**：
   - 统计所有 7 个聚合二进制（+ `openuwb_test_legacy`）`--list_content` 的测试用例总数，**必须 >= 740**，且与基线清单逐一比对零丢失；
   - `ctest --test-dir build/no-uhd -N` 确认无重复套跑、无遗漏集成/Python/dry-run/layer_boundaries 测试。
2. **核心构建与测试矩阵**：
   - `dev-avx2`：全量编译 + `tier:unit` + `tier:integration` + 显式 `-L "tier:mc"` 全通过；
   - `no-uhd`（`-DUWB_WARNINGS_AS_ERRORS=ON`）：全量编译 + `tier:unit|tier:integration` + `install_consumer`（`ALL OK`）；
   - `scalar-debug`（`-Og -g -DUWB_WARNINGS_AS_ERRORS=ON`）：全量编译 + `tier:unit|tier:integration` 全通过；
   - `asan-ubsan`（`-O1` + `AUTO` SIMD + `Werror`）：全量编译 + `tier:unit` 全通过；
   - `tsan`（`-O1` + `AUTO` SIMD + `Werror`）：`setarch -R` 下 3 个干净多线程 runtime suite 全通过；
   - `native-avx512`（`UHD OFF`, `EXPERIMENTS OFF`, `Werror`）：全量编译 + `tools/check_avx512_isolation.py` 通过；
   - `dev-rx` / `dev-tx` / `dev-radar`：三个单域共享库 preset 全量编译 + `tier:unit` 全通过；
   - `UWB_BUILD_EXPERIMENTS=ON`：在 `dev-avx2` 下验证 `openuwb_test_legacy`（`tier:legacy`）可编译运行。
3. **输出验收报告**：
   新建 `docs/performance/测试框架重构验收报告_TestArchitectureV2_2026-12-09.md`，必须包含：
   - 重构前后**链接目标数**对比（70+ vs 7+2）；
   - 重构前后 **`dev-avx2`、`scalar-debug`、`asan-ubsan`、`tsan` 墙钟耗时与 CPU 累计耗时对比表**；
   - `--list_content` 用例总数核对结果（确认 740/740 零丢失）及全部矩阵实跑日志摘要。
