# 项目开发约定

`main` 已合入 Phase 0–4 原生架构重构（[重构验收报告](docs/performance/openUWB架构重构验收报告_2026-11-20.md)），并完成
《TX/RX Baseband 与 Runtime 统一重构方案（2026-12-07）》Phase 1–5：提取 `runtime::rx::ContinuousRxEngine`、
全仓命名空间归一为 `support/dsp/hrp/sensing/radio/runtime`、静态层边界门禁升级（提交
`3f4671f`/`1b8d60f`/`3f45651`/`7a45d86`，未 push；纯软件/编译验证，未上板）。
SIC 接入 `openuwb_rx`（纯软件/回放，未上板）及 Ninja + PCH + 重型头文件声明/实现分离重构
（[构建加速验收报告](docs/performance/Ninja与头文件解耦重构验收报告_2026-11-21.md)）已完成。
当前能力、入口和验证边界见[开发状态](docs/开发状态.md)；构建预设与参数见
[原生 UHD/C++ 使用说明](docs/guides/原生UHD与C++构建使用说明.md)。历史低 SNR 优化在
`feature/sic-research`；相关结果为软件/文件回放，未上板。TWR 原型已归档至
`archive/twr-prototype`（标签 `archive/twr-prototype-2026-12`），`main` 仅保留目录占位。

## 工作范围与边界

- 按用户本次任务确定范围，不自动推进硬件、TWR 或 SIC 里程碑。
- 后续开发统一使用原生 UHD/C++，从仓库根目录构建。
- 目标与目录：`openuwb_support`、`openuwb_dsp`、`openuwb_phy_hrp`、
  `openuwb_sic`、`openuwb_sensing`、`openuwb_radio`、
  `openuwb_runtime`；头文件 `include/openuwb/<domain>/`，源码 `lib/<domain>/`。
  依赖严格单向：`support → dsp → phy_hrp → {sic,sensing}`，
  `runtime → phy_hrp + sic + sensing + radio`，只有 `openuwb_radio` 可链接 UHD。
  TWR 原型已归档至 `archive/twr-prototype`（标签 `archive/twr-prototype-2026-12`），
  `main` 仅在 `docs/twr/`、`include/openuwb/twr/`、`lib/twr/` 保留目录级占位，
  架构层位 `phy_hrp → twr` 保留供后续重启测距时重新实现。
- 历史 GNU Radio 实现在 `archive/gnuradio-adapter`（`d5dfd30`）。过渡兼容层
  `include/gnuradio/uwb/`、`gr::uwb` 别名、`uwb::` 包与 `uwb_*` 应用软链全部
  标注 `TODO(openuwb-compat-removal)`，清除顺序见重构验收报告 §4.5。
- timed 无 replay 必须 fail-closed。
- `openuwb_rx` 默认 `--fused on --cir full --taps eq16 --sic off`（`--fused off` 已废弃）。
  `--sic off` 保持零分配与既有 `stdout` 协议，开启后 L0/失败路径保持 fail-open。
  Python wrapper 为兼容入口，默认 `--cir auto`；其他 C++ 参数使用 `--` 透传。
- 不把 SFD-only 进锁、前端种子数写成完整帧 FCS 成功率；区分仿真、回放和上板证据。

## 开发与验证

- 完整包消费者使用 `include/openuwb/phy/hrp/rx/demod_pipeline.h` 并链接
  `openuwb::phy_hrp`（或 `openuwb::runtime`）；单阶段 QA 可用 `demod_core.h`
  聚合入口。TX/RX 共用编码原语放 `include/openuwb/phy/hrp/common/codec.h`。
- 头文件与编译分层：重型非模板实现放在 `lib/<domain>/*.cc` 编译进静态库，不把
  大段实现体写回公共头文件。重采样内核使用 `extern template` + `.cc` 显式实例化
  （`65_48`、`65_32`、`48_65`、`32_65`），消费者须链接对应库目标。保持
  `UwbSimd.cmake` 编译期 ISA 一致性，禁止 `-march=native`；聚合 QA 目标经
  `openuwb_create_test_binary()` 统一调用 `uwb_simd_apply()` 并绑定 PCH 原型。
- 修改前检查相关实现、测试和报告。保持逐位一致性约定，不放宽既有 QA 容差。
- 测试架构基线约束（Test Architecture v2，见[测试框架重构方案](docs/dev-plans/OpenCode执行方案_测试框架破坏性重构_TestArchitectureV2_2026-12-09.md)）：
  - **单一入口与按域聚合**：所有 C++/Python 测试统一在 `tests/CMakeLists.txt` 注册，不再向 `apps/`、`lib/` 散落 `add_test()`，也不再新建“1 文件 = 1 独立二进制”的孤立 QA；新单测以 `BOOST_AUTO_TEST_SUITE(...)` 包裹并合入对应域测试二进制（`openuwb_test_<domain>`），保留 Boost.Test 断言语义（不放宽 `BOOST_CHECK_CLOSE` 等既有容差）。
  - **正交标签与单测预算**：统一使用 `tier:unit|integration|mc|device|legacy` × `domain:*` 标签；`tier:unit` 须确定性且单 suite Release `<1s`（Debug `-Og` `<3s`），凡大样本蒙特卡洛、低 SNR 网格或高耗时虚警扫描一律拆入 `tier:mc`，不得塞入日常回归与 Sanitizer 门禁；测试循环内复用 `DemodScratch` 与 `tests/common/` 共享夹具，避免重复磁盘 I/O 与大块分配。
  - **Debug/Sanitizer 性能约定**：`scalar-debug` 使用 `-Og -g`，`asan-ubsan`/`tsan` 使用 `-O1 -g -fno-omit-frame-pointer` 且不强绑 `UWB_SIMD=SCALAR`，禁止以 `-O0` 运行密集 DSP 测试。
- UWB 检测/解调算法参考 `UWB_demodulation/` MATLAB 实现；检测位置最终须逐样点/
  逐包交叉验证。未做的 MATLAB 验证明确列出。
- 修改代码后构建并运行测试（全预设已切 **Ninja**，QA/lib/apps 默认启用 PCH，ccache 自动探测且
  PCH+ccache 时自动追加 `-fpch-preprocess`；
  始终使用 `env -u LD_LIBRARY_PATH` 防止命中旧安装库，不把全局 install 作为普通测试前置）：
  - 日常迭代快闭环（关闭实验目标；`tier:unit` 已剥离全部蒙特卡洛扫描，
    或等价 `ctest --preset fast`）：
    ```sh
    env -u LD_LIBRARY_PATH cmake --preset dev-avx2
    env -u LD_LIBRARY_PATH cmake --build --preset dev-avx2 -j
    env -u LD_LIBRARY_PATH ctest --test-dir build/dev-avx2 -L "tier:unit" --output-on-failure -j
    ```
    （仅跑受影响域：改 RX/SIC 只跑 `-L "domain:phy|domain:sic"`，
    Sensing/DSP 修改按需换用 `-L "domain:sensing"` / `-L "domain:dsp"`；
    日常不连带跑 `tier:legacy`、`tier:mc` 或无关域，无真机/沙箱环境跳过
    `radio.uhd_backend_device`（`tier:device`）。
    重型低 SNR 网格扫描仅在改相关算法时用 `ctest --preset mc` 或 `-L "tier:mc"` 显式运行；
    提交前 PR 门禁可用 `ctest --preset pr`（unit+integration）。）
  - 单功能域开发可用 `UWB_DEV_SCOPE=rx|tx|radar` 对应预设
    `dev-rx` / `dev-tx` / `dev-radar`（独立 `build/dev-*` 目录，
    均默认开启 `UWB_DEV_SHARED_LIBS=ON`，改库实现只重链 `.so` 而不重链全部 QA 可执行文件）；
    非 `all` 作用域不生成安装规则，也不注册 install_consumer。
    `dev-avx2` 如需共享库可追加 `-DUWB_DEV_SHARED_LIBS=ON`。
    `UWB_LINKER=AUTO|lld|mold|gold|ld` 选择链接器（先探活再启用）。
  - 交付验收与跨预设门禁（**仅在最终合入/交付或用户要求时运行，日常修改不重复跑**）：
    运行 `native-avx2`、`no-uhd` 全量构建与全量 `ctest`（无硬件/沙箱可排除
    `radio.uhd_backend_device`），`native-avx512` 全量编译（无 AVX-512 机器仅编译并核验强符号），
    以及 `scalar-debug`；改动公共头、安装规则或 CMake 包导出时，须以临时前缀
    （`-DUWB_NATIVE_INSTALL_PREFIX=...` 或 `tests/integration/install_consumer/run_native_install_consumer.sh`）
    实跑 `infra.native_install_consumer`。
- 仅在有明确性能对比需求或用户要求时再做串行 ABBA 回归（避免每次小改都跑全场景大矩阵）。
  性能测试串行、同环境对照；有调度反馈的 locked 回放采用 ABBA 配对。
  记录提交、CPU、ISA、构建参数、worker/queue、夹具种子/哈希和统计口径。
- 运行时滤波器系数与前导模板在 `data/`（安装至 `share/openuwb`），单元/集成测试夹具在 `testdata/`（可选大捕获索引见 `testdata/MANIFEST.json`）；实验报告在 `docs/performance/*.md`。
  新复现工具放入 `tools/`，生成数据放 build 或临时目录并记录来源。
- TWR 原型已归档至 `archive/twr-prototype`；若重启测距，须重新实现并遵守历史快照中
  “验证环境”和“TWR 开发必须遵守”两节的约束；未获得 ToA/硬件证据不得声明测距有效。

## 历史记录

原有阶段报告、完整历史规则与 TWR 契约保存在 `feature/sic-research` 分支的
`docs/archive/AGENTS_2026-11-17历史快照.md`。2026-10-06 及更早阶段开发状态归档在
[开发状态历史记录](docs/archive/开发状态_历史记录_截至2026-10-06.md)。
其中分支目标、默认参数、测试数量与“本轮”仅属于对应阶段，不作为当前任务目标。
