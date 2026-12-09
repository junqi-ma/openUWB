# OpenCode 执行方案：TWR 归档至独立分支与 Main 轻占位清理（2026-12-09）

## 1. 文档信息与归档目标

- **目标域**：TWR 原型域全量资产归档与 `main` 主线清理（涉及 `include/openuwb/twr/`、`lib/twr/`、`apps/twr_*`、`tests/unit/twr/`、`tests/benchmarks/twr_m2a_bench.cc`、`tests/integration/` 相关用例、`python/openuwb/`、`tools/twr/`、`testdata/twr/`、`docs/twr/`、CMake 构建/预设/安装导出及静态门禁/顶层文档）。
- **前置基线**：`main`（`1ae8277`）。
- **归档与工作分支策略**：
  - 在 `main`（`1ae8277`）直接创建归档分支 `archive/twr-prototype` 与 annotated tag `archive/twr-prototype-2026-12`，**完整保留全部 116 个 TWR 原型文件与历史提交**（与历史 GNU Radio 归档分支 `archive/gnuradio-adapter` 保持一致做法）。
  - 从 `main` 切出工作分支 `refactor/archive-twr`，在主线上移除暂不开发的 TWR 原型代码、构建目标、测试用例、夹具数据与过程文档，并在 `docs/twr/README.md`、`include/openuwb/twr/README.md`、`lib/twr/README.md` 保留**目录级轻占位**。
- **核心设计原则**：
  - **只留轻占位，不留空壳代码**：不保留空 `.h`、空 `.cc`、空静态库 target 或 `UWB_ENABLE_TWR=OFF` 死开关，避免污染 `OpenUWBTargets.cmake` 安装导出、CMake 作用域与 `install_consumer`。
  - **架构层位保留**：文档与静态门禁字典中保留 `support → dsp → phy_hrp → twr` 架构层位说明，注明后续若重启测距（如对接 FiRa / 802.15.4z）将按新规范重新实现，原型参考 `archive/twr-prototype`。

### 1.1 不可突破约束

1. **零反向耦合保护**：不得修改任何非 TWR 域（`support`、`dsp`、`phy_hrp`、`sic`、`sensing`、`radio`、`runtime`、`apps/openuwb_{rx,tx,radar}`）的算法、数学核、热路径与外部协议。
2. **构建、门禁与安装验收红线**：
   - `python3 tools/check_layer_boundaries.py` 必须输出 `OK`。
   - `dev-avx2`、`no-uhd`、`scalar-debug` 全量构建与非 `heavy` / 非硬件 `ctest` 必须全绿；临时前缀 `cmake --install` + `tests/integration/install_consumer/run_native_install_consumer.sh` 必须通过。
   - 禁止 `-march=native`；所有 `cmake` / `ctest` 命令统一前缀 `env -u LD_LIBRARY_PATH`。
3. **Git 与范围约束**：
   - 严禁删除或强推 `archive/twr-prototype` 分支与 `archive/twr-prototype-2026-12` tag。
   - 未经用户明确指令，不自动执行 `git push`。

---

## 2. 完整文件清单与处置矩阵

### 2.1 归档并从 `main` 移除的 TWR 资产（共 116 个文件，全部完整保留在 `archive/twr-prototype`）

| 资产分组 | 文件数 | 路径 / 范围 | 说明 |
|---|---:|---|---|
| 公共头文件 | 20 | `include/openuwb/twr/*.h` | `twr_capability_evidence.h`、`twr_config*.h`、`twr_core.h`、`twr_fake_link.h`、`twr_frame.h`、`twr_math.h`、`twr_phy.h`、`twr_protocol_time.h`、`twr_test_output.h`、`twr_timestamp.h`、`twr_tof_input.h`、`twr_types.h` |
| 库源码与构建 | 7 | `lib/twr/` | `CMakeLists.txt`、`uwb_twr_config_frame.cc`、`uwb_twr_core.cc`、`uwb_twr_fake_link.cc`、`uwb_twr_math_time.cc`、`uwb_twr_phy.cc`、`uwb_twr_phy_impairment.cc` |
| 演示程序 | 2 | `apps/twr_fake_demo.cc`、`apps/twr_native_phy_demo.cc` | 两个离线 TWR Demo（`openuwb_twr_fake_demo` / `openuwb_twr_native_phy_demo`） |
| 单元测试 | 13 | `tests/unit/twr/` | 12 个 `qa_uwb_twr_*.cc` + `twr_m1b_test_support.h` |
| 基准工具 | 1 | `tests/benchmarks/twr_m2a_bench.cc` | M2-A 分配/延迟观测工具 |
| Python 集成用例 | 3 | `tests/integration/{test_twr_config.py,test_twr_fake_demo.py,twr_fake_demo.py}` | TWR 配置与 Fake Demo 集成驱动 |
| 安装消费 TWR 用例 | 2 | `tests/integration/install_consumer/{install_consumer.cc,twr_core_consumer.cc}` | 仅测 TWR 契约的安装消费者（非 TWR 主包消费者 `openuwb_package_consumer.cc` 与 `uwb_native_consumer.cc` 保留并适配） |
| Python 配置模块 | 3 | `python/openuwb/{.gitignore,__init__.py,twr_config.py}` | 全仓仅 `tests/integration/test_twr_config.py` 与 `twr_fake_demo.py` 引用；移除后一并清理空 `python/` 目录 |
| 独立验证脚本 | 3 | `tools/twr/{verify_m1_a_tof.py,verify_m1_b_protocol.py,verify_m2_a_native_phy.py}` | M1-A / M1-B / M2-A 独立校验脚本 |
| 测试夹具 | 34 | `testdata/twr/` | 配置一致性语料、PHY 矩阵 CSV、参考 IQ 夹具等 |
| 专题过程文档 | 31 | `docs/twr/*.md` | M0 / M0.1 / M1-A / M1-B / M2-A 需求、评审、报告与 OpenCode 历史指示 |

> 注：以上 `git ls-files '*twr*'` 覆盖 116 个文件，另加 `tests/integration/install_consumer/{install_consumer.cc,twr_core_consumer.cc}` 与 `python/openuwb/{.gitignore,__init__.py}`，均仅服务于 TWR 原型。

### 2.2 `main` 上保留的目录级轻占位文件（共 3 个）

在清理完成后，于以下 3 个目录各写入约 10 行轻占位 `README.md`（**不放任何 `.h` / `.cc` / `CMakeLists.txt`**）：

1. **`docs/twr/README.md`**
   ```markdown
   # TWR（Two-Way Ranging）模块状态说明

   TWR 原型代码与历史评审/阶段文档暂未纳入主线维护，已完整归档至独立分支与标签：
   - 分支：`archive/twr-prototype`
   - 标签：`archive/twr-prototype-2026-12`

   `main` 分支架构上保留 `support → dsp → phy_hrp → twr` 层位。后续若重启测距功能（例如基于 FiRa / IEEE 802.15.4z 重新设计），将在此层位重新实现；如需查阅旧版 SS/DS-TWR 原型与 ToF 数学推导，请切换或检出 `archive/twr-prototype`。
   ```

2. **`include/openuwb/twr/README.md`**
   ```markdown
   # include/openuwb/twr（占位目录）

   本目录在架构层位上对应 `openuwb::twr` 公共头域（位于 `phy_hrp` 之上）。
   当前 TWR 原型暂缓开发，原有头文件已归档至分支 `archive/twr-prototype`（标签 `archive/twr-prototype-2026-12`）。
   请勿在此目录放置未启用的空 `.h` 占位文件（`include/openuwb/CMakeLists.txt` 会安装匹配 `*.h` 的文件）。
   ```

3. **`lib/twr/README.md`**
   ```markdown
   # lib/twr（占位目录）

   本目录在架构层位上对应 `openuwb::twr` 实现域。
   当前 TWR 原型暂缓开发，原有源码与 `CMakeLists.txt` 已归档至分支 `archive/twr-prototype`（标签 `archive/twr-prototype-2026-12`）。
   ```

---

## 3. 分阶段精确修改清单

### Phase 0：Git 归档与分支准备

1. 检查当前仓库在 `main`（`1ae8277`）且工作区干净（`git status --short` 为空）。
2. 在当前 `main` 上创建永久归档分支与标签：
   ```sh
   git branch archive/twr-prototype main
   git tag -a archive/twr-prototype-2026-12 -m "Archive TWR prototype before removing from main" main
   ```
3. 切出工作分支执行清理：
   ```sh
   git checkout -b refactor/archive-twr main
   ```

### Phase 1：移除 TWR 资产并写入轻占位

1. 使用 `git rm` 移除第 2.1 节所列全部 TWR 资产：
   ```sh
   git rm -r \
     include/openuwb/twr \
     lib/twr \
     apps/twr_fake_demo.cc \
     apps/twr_native_phy_demo.cc \
     tests/unit/twr \
     tests/benchmarks/twr_m2a_bench.cc \
     tests/integration/test_twr_config.py \
     tests/integration/test_twr_fake_demo.py \
     tests/integration/twr_fake_demo.py \
     tests/integration/install_consumer/install_consumer.cc \
     tests/integration/install_consumer/twr_core_consumer.cc \
     python \
     tools/twr \
     testdata/twr \
     docs/twr
   ```
2. 新建第 2.2 节的 3 个轻占位文件：
   - `docs/twr/README.md`
   - `include/openuwb/twr/README.md`
   - `lib/twr/README.md`

### Phase 2：构建系统、预设与安装导出清理

1. **`CMakeLists.txt`**：
   - `UWB_DEV_SCOPE` 可选值由 `all|rx|tx|twr|radar` 改为 `all|rx|tx|radar`（同步更新 `CACHE STRING` 描述、`STRINGS` 属性、`FATAL_ERROR` 提示）。
   - 删除 `option(UWB_ENABLE_TWR "Configure the two-way-ranging domain" ON)`。
   - 删除 `rx` / `tx` / `radar` 分支中的 `set(UWB_ENABLE_TWR OFF)`，以及整个 `elseif(UWB_DEV_SCOPE STREQUAL "twr")` 分支。
   - 清理周围注释中关于 TWR scope 的说明（如 `the TWR scope builds PHY receive cores...`），保持 `UWB_ENABLE_RUNTIME` / `UWB_ENABLE_RADIO` 逻辑不变。
   - 删除状态打印 `message(STATUS ...)` 中的 `"TWR=${UWB_ENABLE_TWR} "` 及第 351 行注释中的 `twr_fake_demo, twr_native_phy_demo`。
2. **`CMakePresets.json`**：
   - 删除 `configurePresets` 中的 `dev-twr`。
   - 删除 `buildPresets` 中的 `dev-twr`。
   - 删除 `testPresets` 中的 `dev-twr`。
3. **`include/openuwb/CMakeLists.txt`**：
   - 删除 `PATTERN "twr/twr_test_output.h" EXCLUDE` 与 `PATTERN "twr/twr_fake_link.h" EXCLUDE`。
   - 更新顶部注释，去掉 `openuwb_twr_fake_link is not installed`。
4. **`lib/CMakeLists.txt`**：
   - 更新顶部 DAG 注释：删除 `openuwb_twr_core`、`openuwb_twr_fake_link`、`openuwb_twr_phy` 三行；更新导出名注释，去掉 `openuwb::twr_core, openuwb::twr_phy`。
   - 删除 `if(UWB_ENABLE_TWR) ... add_subdirectory(twr) ... endif()`。
   - 从 PCH 循环列表（`foreach(_lib IN ITEMS ...)`）删除 `openuwb_twr_phy`。
   - 删除 `if(TARGET openuwb_twr_core)` 与 `if(TARGET openuwb_twr_phy)` 导出名块。
   - 从 `_optional_lib` 安装列表删除 `openuwb_twr_core` 与 `openuwb_twr_phy`。
5. **`apps/CMakeLists.txt`**：
   - 删除顶部注释中的 `the two TWR demos`。
   - 删除整个 `if(UWB_ENABLE_TWR) ... endif()` 块（含 `openuwb_twr_fake_demo` 与 `openuwb_twr_native_phy_demo`）。
   - 从末尾 PCH `foreach(_app IN ITEMS ...)` 删除 `openuwb_twr_fake_demo` 与 `openuwb_twr_native_phy_demo`。
6. **`tests/CMakeLists.txt`**：
   - 清理第 104–105 行历史注释对 `uwb_twr_phy` 的引用；删除第 138–140 行 `twr/` 链接映射；删除 `elseif(_dir STREQUAL "twr")` 与 `elseif(_dir STREQUAL "twr" AND NOT UWB_ENABLE_TWR)`；删除 `elseif(UWB_DEV_SCOPE STREQUAL "twr")` 作用域过滤分支。
   - 删除 `qa_uwb_twr_timestamp.cc` 注释与 7 个 `${UWB_UNIT_DIR}/twr/qa_uwb_twr_*.cc` 列表项。
   - 删除 `uwb_add_pure_twr_test` 函数定义及其 `if(UWB_ENABLE_TWR)` 下的 4 个测试注册（`protocol_time` / `fake_link` / `core` / `m1b_e2e`）。
   - 从 `uwb_qa_set_testdata_dir` 列表删除 `uwb_qa_uwb_twr_native_phy.cc`、`uwb_qa_uwb_twr_config_parity.cc`、`uwb_qa_uwb_twr_frame.cc`、`uwb_qa_uwb_twr_math.cc`。
   - 删除 `if(Python3_Interpreter_FOUND AND UWB_ENABLE_TWR)` 块（4 个 Python CTest：`uwb_qa_twr_config_py`、`uwb_qa_twr_fake_demo_py`、`uwb_qa_twr_m1b_verify_py`、`uwb_qa_twr_m2a_native_phy_verify_py`）。
   - 删除 `if(UWB_ENABLE_TWR)` 下的 `twr_m2a_bench` 可执行目标。
   - 删除测试标签汇总区注释中的 `twr` 说明以及整个 `LABELS "twr"` 列表与循环。

### Phase 3：安装消费测试与静态门禁适配

1. **`tests/integration/install_consumer/openuwb_package_consumer.cc`**：
   - 删除 `#include <openuwb/twr/twr_config.h>`。
   - 删除 `openuwb::twr::capabilities()` 与 `openuwb::twr::TwrConfig` 相关打印与校验。
   - 保留并验证非 TWR 核心层引用：`openuwb::support::simd::backend_name()`、`openuwb::runtime::rx::ScheduledRxConfig`、`&openuwb::hrp::rx::demodulate_burst`，使 `ok = std::strlen(openuwb::support::simd::backend_name()) > 0`。
2. **`tests/integration/install_consumer/run_native_install_consumer.sh`**：
   - 第 55 行检查列表：删除 `libopenuwb_twr_core.a`。
   - 第 61 行公共头文件检查列表：删除 `openuwb/twr/twr_config.h`。
   - 第 79 行内部头文件排除检查列表：删除 `openuwb/twr/twr_test_output.h` 与 `openuwb/twr/twr_fake_link.h`。
   - 第 126–127 行：`openuwb_package_consumer` 链接库删除 `openuwb::twr_core`（保留 `openuwb::runtime_rx openuwb::phy_hrp`）。
   - 第 131–134 行与第 149–150 行：删除 `uwb_twr_config_consumer`（`install_consumer.cc`）和 `uwb_twr_core_consumer`（`twr_core_consumer.cc`）的构建与执行。
3. **`tools/check_layer_boundaries.py`**：
   - `ALLOWED_DEPS["twr"]` 可保留作为未来架构层位声明（加一行注释说明当前仅占位于 `archive/twr-prototype`），或精简 `TWR_CORE_*` 死规则；若保留 `TWR_CORE_*`，因 `include/openuwb/twr` 与 `lib/twr` 下无 `.h/.cc` 文件，`iter_cpp_files` 会自然返回空集且不报错，但建议同步清理无效旧规则并更新脚本 docstring/成功输出提示。

### Phase 4：顶层文档与项目约定同步

1. **`AGENTS.md`**：
   - 工作范围：将 `openuwb_twr_core/phy` 与 `twr_core` 说明更新为“TWR 原型已归档至 `archive/twr-prototype`，`main` 仅保留目录占位”；移除过时的 `pulse.h` 内联扫描契约（`qa_uwb_twr_frame.cc`）、`-L twr` 与 `dev-twr` 预设列举。
2. **`README.md` & `docs/README.zh-CN.md`**：
   - 更新架构层级示意、Preset 列表（`dev-rx` / `dev-tx` / `dev-radar`），注明 TWR 原型归档于 `archive/twr-prototype`。
3. **`docs/ARCHITECTURE.md`**：
   - 更新 Mermaid 依赖图与安装排除头说明，将 `twr` 标注为保留层位（原型见 `archive/twr-prototype`）。
4. **`docs/README.md`**：
   - 更新目录表与第 4 节“TWR 专题（`twr/`）”链接：删除已移除的 4 篇旧文件死链，改为指向 `[TWR 模块状态说明（占位）](twr/README.md)`。
5. **`docs/开发状态.md` & `docs/guides/原生UHD与C++构建使用说明.md`**：
   - 更新 `UWB_DEV_SCOPE`（`all|rx|tx|radar`）、预设表（移除 `dev-twr`）、库依赖图、二进制表与 CTest 标签说明，补充一条 2026-12-09 TWR 归档记录。

---

## 4. 推荐执行顺序与风险注意点

1. **先归档后删除**：务必先在 `main` 创建 `archive/twr-prototype` 与 `archive/twr-prototype-2026-12`，再执行 `git rm`，并通过 `git ls-tree` 确认归档完整。
2. **严禁在 `include/openuwb/twr/` 放空 `.h`**：`include/openuwb/CMakeLists.txt` 使用 `FILES_MATCHING PATTERN "*.h"` 安装公共头，只有 `README.md` 才不会被安装到 `include/openuwb/twr/`。
3. **清理 `docs/README.md` 断链**：移除 `docs/twr/*.md` 后，`docs/README.md` 第 87 行的 4 条相对链接会失效，必须在同一变更中替换为 `twr/README.md`。
4. **注意 `tests/integration/install_consumer/openuwb_package_consumer.cc`**：不要误删整个文件，它是 primary `openuwb::` CMake package 的安装消费证明，只需去掉其中的 `#include <openuwb/twr/twr_config.h>` 和 `openuwb::twr` 调用。

---

## 5. 验收标准与验证命令

### 5.1 归档与残留检查

```sh
# 1. 验证归档分支与 tag 存在且包含完整 TWR 头/库文件（应为 27）
git rev-parse --verify archive/twr-prototype
git tag -l archive/twr-prototype-2026-12
git ls-tree -r --name-only archive/twr-prototype -- include/openuwb/twr lib/twr | wc -l

# 2. 验证 main/refactor 分支无残留 TWR 构建目标/预设/旧引用（应返回退出码 1 / 无命中）
git grep -n -E "openuwb_twr|UWB_ENABLE_TWR|dev-twr|twr_config\.h" -- \
  CMakeLists.txt CMakePresets.json include/ lib/ apps/ tests/

# 3. 静态层边界门禁
python3 tools/check_layer_boundaries.py
```

### 5.2 构建、安装与测试验证（均带 `env -u LD_LIBRARY_PATH`）

```sh
# 1. dev-avx2 全量编译 + 非硬件/非 heavy 回归
env -u LD_LIBRARY_PATH cmake --preset dev-avx2
env -u LD_LIBRARY_PATH cmake --build --preset dev-avx2 -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev-avx2 \
  -LE heavy -E uwb_qa_uwb_uhd_backend_device --output-on-failure -j

# 2. no-uhd 全量编译 + 全量 CTest + 安装消费验证
env -u LD_LIBRARY_PATH cmake --preset no-uhd
env -u LD_LIBRARY_PATH cmake --build --preset no-uhd -j
env -u LD_LIBRARY_PATH ctest --test-dir build/no-uhd -LE heavy --output-on-failure -j
env -u LD_LIBRARY_PATH cmake --install build/no-uhd --prefix /tmp/openuwb-archive-twr-check
env -u LD_LIBRARY_PATH tests/integration/install_consumer/run_native_install_consumer.sh \
  --prefix /tmp/openuwb-archive-twr-check

# 3. scalar-debug 全量编译 + 非硬件/非 heavy 回归
env -u LD_LIBRARY_PATH cmake --preset scalar-debug
env -u LD_LIBRARY_PATH cmake --build --preset scalar-debug -j
env -u LD_LIBRARY_PATH ctest --test-dir build/scalar-debug \
  -LE heavy -E uwb_qa_uwb_uhd_backend_device --output-on-failure -j

# 4. 单功能域 preset 配置验证 & 确认 twr scope 已被明确拒绝
env -u LD_LIBRARY_PATH cmake --preset dev-rx
env -u LD_LIBRARY_PATH cmake --preset dev-tx
env -u LD_LIBRARY_PATH cmake --preset dev-radar
# 以下应配置失败并给出 FATAL_ERROR:
! env -u LD_LIBRARY_PATH cmake -S . -B /tmp/build-twr-reject -DUWB_DEV_SCOPE=twr
```

### 5.3 文档链接检查

确认 `docs/README.md` 中所有相对 Markdown 链接均指向仓库内真实存在的文件，且已同步索引本执行方案。
