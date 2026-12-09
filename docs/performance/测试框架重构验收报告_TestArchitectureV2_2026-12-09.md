# 测试框架重构验收报告（Test Architecture v2，2026-12-09）

执行方案：[OpenCode 执行方案：测试框架破坏性重构（Test Architecture v2）](../dev-plans/OpenCode执行方案_测试框架破坏性重构_TestArchitectureV2_2026-12-09.md)。
基线 `main@63356d6`；实施分支 `refactor/test-architecture-v2`
（worktree `.worktrees/test-architecture-v2`）。纯软件/编译验证，**未上板**；
未修改任何生产算法代码、数值逻辑与 QA 断言容差（`BOOST_CHECK_CLOSE` 百分比语义原样保留在
Boost.Test 下，框架未迁移）。本机环境：Intel i7-12700（20 线程，AVX2，无 AVX-512 执行、
无 UHD 设备库），GCC 11.4，CMake 3.22，所有命令带 `env -u LD_LIBRARY_PATH`。

## 1. 结构变化（重构前后）

| 维度 | 重构前 | 重构后 |
|---|---|---|
| QA 可执行目标 | 69 个源文件 → 68 个独立二进制（本机无 UHD 时 device 不建） | 9 个聚合二进制上限：`openuwb_test_{support,dsp,phy,sic,sensing,radio,runtime}` + `openuwb_test_uhd_device`（UHD）+ `openuwb_test_legacy`（实验） |
| QA 链接步骤（dev-avx2） | 68 | 7（+每个二进制 1 个仅含 `test_main.cc` 的 OBJECT 目标与 1 个 `openuwb_test_common` 静态库） |
| `add_test` 注册点 | `tests/`、`apps/`、`lib/`、CI 四处 | `tests/CMakeLists.txt` 一处（`openuwb_register_suite`） |
| CTest 标签 | `core`/`rx_sic`/`dsp_extra`/`infra`/`heavy`/`legacy_diag`/`radio_tx`/`radio_rx`/`arch`/`sensing` | `tier:{unit,integration,mc,device,legacy}` × `domain:{support,dsp,phy,sic,sensing,radio,runtime,infra}` |
| CTest 项数（dev-avx2） | 87（含 4 个最重测试各跑两遍的重复注册） | 81（unit+integration 73 + mc 8；legacy/device 按配置另计） |
| PCH 设备宏 | `BOOST_TEST_MAIN` 写在 PCH 原型与每个 QA 目标 | 仅 `BOOST_TEST_DYN_LINK`；`BOOST_TEST_MODULE` 只由每个二进制的 `tests/common/test_main.cc` OBJECT 生成（实测：模块宏若加在目标级会使每个 TU 生成 `main`/`init_unit_test()` 而重复定义，故按 TU 隔离，而非目标级定义） |
| 历史垃圾 | `tests/integration/__pycache__/*.pyc` | 已删除 |

套件规范：每个 `.cc` 的全部用例统一包裹于
`BOOST_AUTO_TEST_SUITE(<suite>)`（6 个原有套件已按规范改名，如
`qa_uwb_sic_unified` → `sic_unified`；`support_log`/`support_timing` 加前缀是因裸名与
`openuwb::log`/`openuwb::timing` 命名空间冲突，实测编译失败后改名）。
历史命名经 `git mv` 规整：`qa_uwb_timing_refactor.cc` → `test_timing_fastpath.cc`、
`qa_uwb_sfd_refactor.cc` → `test_sfd_soft_polarity.cc`、
`qa_uwb_refactor_contracts.cc` → `test_demod_contracts.cc`。
Helper 头 ODR 审计结论：`demod_core_test_helpers.h`、
`preamble_sic_test_helpers.h` 已在匿名命名空间内，`hrp_mod_test_helpers.h` 已全为
`inline`，无需改动；聚合后全矩阵构建无 multiple-definition 冲突。

## 2. 覆盖完整性核对（零丢失）

- 源级文本核对：`git diff` 显示被删除的 `BOOST_AUTO_TEST_CASE` 行恰为前导码两例
  （整段移入 mc 套件后重新加入），其余用例行一字未动；新增用例恰为 SFD mc 1 例 +
  前导码烟测 2 例。
- 二进制叶用例（`--list_content` 缩进叶行计数，no-uhd/实验开）：

  | 二进制 | 用例 |
  |---|---|
  | openuwb_test_dsp | 95 |
  | openuwb_test_phy | 206 |
  | openuwb_test_runtime | 216 |
  | openuwb_test_sic | 91 |
  | openuwb_test_sensing | 60 |
  | openuwb_test_legacy | 35 |
  | openuwb_test_support | 29 |
  | openuwb_test_radio | 8 |
  | **本机合计（无 UHD device）** | **740** |
  | openuwb_test_uhd_device（UHD 构建另加） | 3 |

  基线源文件用例总数 740（grep `BOOST_(AUTO|FIXTURE|DATA)_TEST_CASE`）；本机无 UHD
  故 device 3 例未编译，740 = 740 − 3(device) + 3(新增 smoke/mc)，UHD 构建为
  **743 ≥ 740**，零丢失且净增 3 例的等价强度检查（8 窗烟测与 200 窗全扫同种子、
  同虚警门限分别位于 unit/mc；前导码小样本烟测与全量统计扫描同理）。
- mc 剥离细节：`sfd_soft_polarity`（unit，8 窗，`DemodScratch` 与噪声缓冲在循环外复用）
  与新增 `sfd_soft_polarity_mc`（200 窗全扫，种子 `90000+w`、抽样顺序、
  `false_alarms == 0` 门限与原测试完全一致，实测通过）；
  `preamble_xcorr_acquisition`（unit：方向命中/错码拒绝/wrap/AVX2 一致性 + 2 例烟测）
  与 `preamble_xcorr_acquisition_mc`（unit 原两例在 mc 套件逐字保留）；
  `demod_core_heavy_grid` 仅注册 5 个 `tier:mc` 分片，删除与默认整跑的重复执行；
  `preamble_sic_core_heavy` 仅 `tier:mc`。
- 共享基础设施 `tests/common/`：`test_fixtures` 进程内只读缓存
  （`reference_preamble.bin`、`golden/window.cfile`、
  `reference_preamble_code10_998p4.cf32`）与确定性 AWGN 填充助手；
  `test_sfd_soft_polarity.cc` 已改用缓存 SYNC（字节与原逐用例读盘相同）；
  缓存未返回引用副本以外的可变状态，无跨用例污染。

## 3. 墙钟与 CPU 耗时对比（重构前基线取自 `main` 既有构建同机实测）

| 场景 | 重构前 | 重构后 | 说明 |
|---|---|---|---|
| dev-avx2 `qa_uwb_sfd_refactor`（整二进制，含 200 窗） | 2.04s wall / 2.01s user | `phy.sfd_soft_polarity`（unit）0.16s；`sfd_soft_polarity_mc` 1.92s（ctest 标称） | 200 窗全扫仍在 mc，scratch 复用后更快 |
| dev-avx2 `qa_uwb_preamble_xcorr_acquisition` | 5.65s | `runtime.preamble_xcorr_acquisition`（unit）0.23s；mc 全扫 5.72s | 全扫强度不变，移至 mc |
| dev-avx2 heavy_grid | 默认整二进制 + 5 分片共 6 次重复执行，串行 12.21s wall | 仅 5 分片（tier:mc），各分片 0.82–3.01s（并行，ctest -j20 mc 全套 5.73s） | 消除双跑 |
| dev-avx2 日常闭环 | 旧标签全量（`-LE legacy_diag`，含重型重复）9.58s wall（主工作区陈旧构建，含 1 个陈旧 benchmark 失败，不作严格对比） | `ctest --preset pr`（unit+integration，73 项）**4.71s wall**；`--preset fast` 4.66s | 分离 mc 后日常回路单 suite 均 <1s（Release） |
| scalar-debug SFD 整二进制 | **89.96s** wall（`-O0` + SCALAR + 每窗新建 scratch） | unit 套件 **0.38s**；mc 全扫 **3.79s**（`-Og -g`，共 4.2s 为原 1/21） | 提速来自 `-Og` 与循环外复用缓冲 |
| scalar-debug unit+integration | —（旧 `core\|rx_sic\|sensing` 子集未测全量） | 66+7 项全绿，6.07s wall（-j20） | `-Og` 后单 suite 远低于 3s 预算 |
| asan-ubsan SFD 整二进制 | **109.29s** wall（`-O0` + SCALAR） | unit 套件 **1.03s**；mc 全扫 **8.80s**（`-O1` + AUTO SIMD） | 约 11×（全扫口径）/ 100×（日常口径） |
| asan-ubsan tier:unit 全量 | — | 66 项全绿，16.06s wall / 145.44s proc（-j20） | mc 不入 Sanitizer 门禁 |
| tsan 3 个干净多线程套件 | 140.89s wall / 142.81s proc（SETARCH -R，`-O0`+SCALAR） | **41.08s wall / 42.14s proc**（`-O1`+AUTO，3.4×） | 同 3 套件（live_packet_processor_sic 全程主导） |

构建侧：QA 链接从 68 个可执行文件降到 7（dev）/8（no-uhd 含 legacy），
增量改一个域库只需重链对应聚合二进制与（共享库预设下）`.so`，不再触发
全树 QA 重链；PCH 原型去 `BOOST_TEST_MAIN` 后各聚合二进制复用 plain/simd 原型，
`test_main` OBJECT 不复用 PCH（宏集合隔离）。

## 4. 验收矩阵实跑结果（全部 `env -u LD_LIBRARY_PATH`）

| 预设/配置 | 构建 | 测试 |
|---|---|---|
| dev-avx2 | 全量编译通过 | `tier:unit\|tier:integration` 73/73（3.38s, -j20）；`tier:mc` 8/8 |
| no-uhd `-DUWB_WARNINGS_AS_ERRORS=ON` | 全量通过（修复 test_main 宏重定义后清零） | unit+integration 全绿；`tier:legacy` 7/7（含 legacy 二进制编译运行）；临时前缀 install + `infra.native_install_consumer` **ALL OK** |
| scalar-debug `-Werror`（实验关） | 全量通过 | unit+integration 全绿（6.07s） |
| asan-ubsan `-O1`+AUTO+`-Werror` | 全量通过 | `tier:unit` 66/66（16.06s） |
| tsan `-O1`+AUTO+`-Werror` | 全量通过 | `setarch -R` 下 3 套件全绿（41.08s） |
| native-avx512（UHD/实验关，`-Werror`） | 全量编译通过 | `check_avx512_isolation.py` OK（176 对象，zmm 仅 3 白名单 TU；本机无 AVX-512 仅编译核验） |
| dev-rx / dev-tx / dev-radar（共享库） | 三预设全量通过 | `tier:unit` 分别 54/54、17/17、30/30；聚合二进制按作用域正确裁剪（tx 无 sic/sensing/radio 二进制等） |
| 树外构建（CI `out-of-tree-check` 同款） | `openuwb_test_{phy,dsp,runtime}` 定向构建通过 | 对应 4 项 CTest 全绿；`BUILD_TESTING=OFF` 缓存无 `^Boost_` 且四应用构建通过 |
| testPresets | — | `fast` 66/66、`pr` 73/73、`mc` 8/8；默认 `dev-avx2` preset 过滤为 73（排除 mc/legacy/device） |

## 5. 与方案文本的偏差及理由（均为实测修正）

1. **testPresets `jobs`**：方案建议 `jobs: 0`，CMake 3.22 实测为串行（fast 套件
   25.81s）；改为方案允许的显式 `"jobs": 8`（fast 4.66s）。
2. **`BOOST_TEST_MODULE` 传参粒度**：方案写目标级 `target_compile_definitions`，
   实测目标级会使每个 TU 都生成 `main`/`init_unit_test()`（重复定义）；
   改为每个二进制单独编译 `tests/common/test_main.cc` OBJECT 库、宏仅加于该 TU，
   语义与方案“唯一入口 TU”一致。
3. **支持域套件名**：`log`/`timing` 与生产命名空间冲突（编译器实证），
   改名 `support_log`/`support_timing`，CTest 名为 `domain:support` 不受影响。
4. **聚合文件计数**：方案表格的“纯 DSP 11 / 纯 PHY 17”等为约数；
   实际按链接需求归属：DSP 二进制 10 文件，PHY 二进制 18 文件
   （含 defaults/sparse 两文件），SIC 核心 8 文件（`fullpacket_sic_core` 留核心、
   3 个历史诊断入 legacy），全部 69 文件各归属恰好一个二进制（device/legacy 按条件）。
5. **前导码 smoke 断言边界**：新增烟测只复用原全量扫描已有的门限
   （种子数、stage2 提升、code_rejected、code_par_ratio ≥ 2.0），
   不新增全量扫描从未断言过的种子位置上界，避免发明门限。
6. **CI `python-tests` Job**：保留无构建的轻量 unittest fallback 并加注释说明
   CTest 已收口（该 Job 无 Boost/构建环境，跑 CTest 需另加配置步骤）；
   构建内以 `sensing.test_*` 三项 `tier:unit` CTest 为准（本矩阵已随 unit 全绿）。
7. **clang-format**：本机 clang-format 23 与仓库格式基线（CI apt 版）输出不一致，
   对既有文件亦大面积报错，故未以本机版本全文件重排；新增代码按相邻文件既有风格书写，
   CI 增量格式检查以 CI 版本为准。未做的格式化验证在此明确列出。
8. **UHD 本机缺失**：`openuwb_test_uhd_device` 与 `tier:device` 未在本机实跑
   （与重构前一致，`radio.uhd_backend_device` 在有 UHD 的 CI/硬件环境验证）；
   AVX-512 仅编译 + 隔离检查，本机 CPU 无 AVX-512 未执行。
