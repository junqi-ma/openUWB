# Stage B 去 Volk 化与公共头文件瘦身隔离验收报告（2026-12-09）

执行方案：[OpenCode 执行方案：Stage B 去 Volk 化与公共头文件瘦身隔离](../dev-plans/OpenCode执行方案_StageB_去Volk化与公共头文件瘦身隔离_2026-12-09.md)。
基线 `main@7d57ea9`，分支 `refactor/stage-b-volk-and-public-headers`，worktree
`.worktrees/stage-b-volk-headers`。按 B1→B4 四个独立提交实施（另有 2 个小修复提交），
**尚未 push**。全部验收为纯软件/编译/静态检查/Sanitizer/离线回放，**未上板**，
未执行串行 ABBA 性能回归（无明确性能对比需求）。

## 提交清单

| 提交 | 内容 |
| --- | --- |
| `ce37ade` | B1：`openuwb::dsp` vec_ops 替换全部外部向量调用，`[VOLK]` 门禁 |
| `acd76cb` | B2：公共头去 `<immintrin.h>`、显式安装清单、`[PUBLIC_INTRIN]` 门禁 |
| `4bbd968` | B3：radio 重型头实现下沉 `.cc`（SIC 两头经核验已是声明/实现分离） |
| `ca08335` | B4：`TimingResult` 生产 POD 与 `DemodDiagnostics` 拆分 |
| `4fe6999` | 测试修复：`qa_tx_rx_loopback.py` ldd 断言适配共享构建 |
| （本提交） | 文档：本报告 + 开发状态更新 + B1 注释措辞收尾（使验收 grep 为空） |

## B1 — 彻底去外部向量库依赖

- 新增 `include/openuwb/dsp/vec_ops.h` + `lib/dsp/vec_ops.cc`（并入 `openuwb_dsp`，
  经 `uwb_simd_apply` 受控编译）：`conjugate_dot_cf32`（双累加器 AVX2)、`mul_cf32`、
  `scale_cf32`、`scale_f32`、`convert_f64_to_f32`、`interleave_f32_to_cf32`。
  `UWB_SIMD=SCALAR` 时全部走纯标量循环_dot 归约与标量参考逐次序一致；
  AVX2 路径经独立随机对照测试（n=0..1000，含非对齐尾部）与标量参考核验，
  元素乘/缩放/转换/交织逐位一致，点积在既有 QA 容差内。
  `UwbSimd.cmake` 注释同步更新（无运行时派发）。
- 方案表外实测调用点一并替换：`lib/sic/discrete/{estimator_ipatov,reconstruct_fir}.cc`、
  `lib/sic/parametric/{fullpacket_apply,polyphase_delay,preamble_estimate}.cc`、
  `lib/sic/internal/polyphase_delay.h`、`lib/runtime/rx/scheduled_rx_engine.cc`
  （删除对齐查询）、`lib/phy/hrp/tx/modulator.cc`（缩放改 `scale_f32`，交织改
  直接写 `(re, 0)`，连带删除全零缓冲成员 `iq_im`）。
- `FirKind::Volk`/`enable_volk_kernel()`/`fir_volk()` 删除：`fir_volk` 此前已只是
  `fir_scalar` 别名，pad/rev 臂表前 H 项等值，故默认核改为按后端落
  `avx2`/`avx512`/`scalar` macroblock，数值逐位保持；`set_kernel` 的旧核名拼写删除，
  `qa_uwb_rational_resampler_core` 同步更新。
- `Kernel::Volk`/`dot_volk()` 删除（枚举保留 `MultiAcc8=0`、`Avx2Fixed=2` 编号，
  `-DUWB_CIR_FIR_KERNEL=1` 现落入 switch 默认的 MultiAcc8）；`stage_cmf_softchips`
  的 Volk 分支删除；`qa_uwb_demod_core_kernel_grid` 改为 vec_ops 点积对照并去掉
  b_VOLK 计时项。`stage_timing.h` 的 `volk_complex` 参数/成员改名 `complex_dot`。
- 构建清理：根 `CMakeLists.txt` 删除包查找；`lib/support`、`tests`（benchmark_hrp_mod）
  删除链接项；`OpenUWBConfig.cmake.in` 删除 `find_dependency`；
  CI apt 与 CONTRIBUTING 删除 `libvolk2-dev`；`tools/` 两处脚本删除 `-lvolk`。
- `tools/check_layer_boundaries.py` 新增 `[VOLK]` 门禁（扫描根 CMake、`cmake/`、
  `include/`、`lib/`、`apps/`，剥离注释后匹配）。负例校验：临时写入
  `#include <volk/volk.h>` 的文件被正确检出（2 处），删除后恢复通过。
- 验收 grep：`git grep -i volk -- CMakeLists.txt cmake include lib apps` 为空。

## B2 — 公共头去 intrinsics 与安装面显式化

- `dsp/sliding_energy.h`：头内无任何 `__m256`（实测 0 处），仅删除遗留的
  `<immintrin.h>` 块；`lib/dsp/sliding_energy.cc` 改为自含。
- `dsp/rational_resampler.h`：唯一命名 `__m256` 的 `load_sc16_x4_as_ps` 改为
  `lib/dsp/resampler_core_impl.h` 的 `detail` 自由函数，头删 intrinsics 块。
- `dsp/resampler_transposed.h`：3 个 `__m256` 助手（`phase_accum_4x/8x_avx2`、
  `transpose_4x4_store_avx2`）迁入新建私有头 `lib/dsp/resampler_transposed_impl.h`
  的 `detail` 命名空间（`UWB_SIMD_LEVEL` 守卫），仅转置核 TU 包含。
- `dsp/cir_fir_simd.h`：整文件迁至 `phy/hrp/rx/detail/cir_fir_simd.h`（不安装），
  更新 `stage_cir_cmf.h`、QA 与 bench 的包含路径。
- `dsp/matched_filter.h`：B1 已改为转发 `vec_ops.h`，本身无 intrinsics。
- `phy/hrp/common/sync_kernels.h`：21 个 AVX2 核与分发包装下沉新
  `lib/phy/hrp/common/sync_kernels.cc`（并入 `openuwb_phy_hrp` 基础源），
  公共头只留类型、标量助手、`shaped_visit_lags` 模板与 `UWB_API` 声明；
  1161 → 627 行。`stage_timing.h`（detail 头）补自含 intrinsics 包含。
- `phy/hrp/rx/acq/delay_autocorr_acquirer.h`：方法体下沉新
  `lib/phy/hrp/rx/delay_autocorr_acquirer.cc`（RX 源），头只留声明（`UWB_API`）。
- `include/openuwb/CMakeLists.txt`：目录模式改为 13 个目录分组的显式文件清单
  （88 头 + 2 生成头），目的地按相对目录逐项生成。
- `check_layer_boundaries.py` 新增 `[PUBLIC_INTRIN]` 门禁（扫非 detail 公共头）；
  负例校验通过。
- `run_native_install_consumer.sh` 升级：安装头树 intrinsics/旧库包含递归断言、
  预处理头列表断言（`*intrin.h`、`/volk/`）、无 `-mavx2/-mfma` 的
  `-std=c++17` 编译型消费者 TU（含 dsp/sic/sensing 公共头），并登记新头必备检查。

## B3 — 重型非模板实现下沉

- `radio/echo_multitx.h`（748→278 行）：`JamDelayRng` 方法与 13 个自由函数
  下沉 `lib/radio/echo_multitx.cc`，统一 `UWB_API`，无条件编入 `openuwb_radio`。
- `radio/uhd_config.h`（634→282 行）：11 个自由函数下沉 `lib/radio/uhd_config.cc`；
  `<sstream>/<iomanip>` 移至 `.cc`。干跑工具 `uwb_uhd_burst_dry_run`
  改链 `openuwb_radio`（仍不链 UHD、不开设备）。
- SIC 两头经实测**已是声明/实现分离**，无需新建 `.cc`：`preamble_sic_core.h`
  的 `inline` 出现 0 次（9 个 `UWB_API` 纯声明，定义已在
  `lib/sic/common|parametric/*.cc`)；`sic_unified.h` 仅剩 5 个
  `inline constexpr` 位运算符（必须留头），其余 20 处均为声明。
  计划预期的 `lib/sic/unified/sic_unified.cc` 因此未创建（偏差见下）。
- 无 UHD 构建核验：`no-uhd` 预设下两 `.cc` 正常编入。

## B4 — TimingResult 生产结果与诊断拆分

- 新增 `include/openuwb/phy/hrp/rx/demod_diagnostics.h`（已登记安装清单）：
  `TimingDiagnostics`（3 个峰向量 + 26 个实验计数器，含 `reset()` 保留容量）
  与 `DemodDiagnostics{ timing }`。
- `TimingResult` 收敛为 10 字段紧凑 POD（`ok`、`preamble_start_*`、
  `measured_period`、`metric`、`detected_peaks`、`sync_peaks_folded`、
  `cir_grid_repetitions`、`fold_phase_per_symbol`、`expected_peaks`），
  头内 `static_assert(std::is_trivially_copyable_v<TimingResult>)` 锁死布局。
- 峰数组内部流转改走 `DemodScratch`：复用已有 `peaks`/`peak_values` 并新增
  `peak_corr`（`reserve(256)`），`stage_timing` 写 scratch、
  `fit_cfo` 读 `scratch.peaks/peak_corr`、`stage_sfd` 门禁改判据为
  「scratch 峰空且 `detected_peaks==0`」（合成 TimingResult 与
  `decode_dw3000_packets` 工具据此补 `detected_peaks=1` 并删 push_back）。
- 实验计数器常驻 `DemodScratch::timing_diag`，由 `stage_timing` 入口
  `reset()` 后无条件维护（`bounded_roi_samples` 的 locked 漂移门禁内部读
  不受 diag 是否传入影响）；SFD-anchored 重建不再逐项拷贝计数器，改在重建点
  快照 `initial_*`。`res.stage_timing_coarse/fine` 改由常驻计数器回填。
- `demodulate_burst(..., DemodDiagnostics* diag = nullptr)` 与
  `BurstDemodulator::run(..., diag = nullptr)` 新增可选参数；
  `finalize_demod_result` 新增可选 `scratch/diag` 参数并在每个出口统一导出
  （含 TIMING_FAILED 路径）与峰数组 `window_start` rebase，
  `diag == nullptr` 时热路径零额外分配、零拷贝。
- 实时链路：`RxBurstProcessor` 按 worker 复用成员 `diag_` 并传给两次
  `demodulate_burst`、`PacketProcessingResult::diagnostics` 存放指针；
  `ContinuousRxEventSink::result` 末尾加 `diag` 默认参数（ConsoleReporter 与
  bistatic 的 NullRxSink 同步签名）；`ConsoleReporter` 改读
  `diag ? diag->timing : 全零`，PACKET 行键名/顺序/精度逐字保持。
- 测试/工具迁移：直接调 `stage_timing` 者（timing_cfo_sfd、timing_refactor、
  radar_timing、target_lock）改读 `scratch.timing_diag` 与 scratch 峰缓冲；
  合成 CFO 用例改把峰写入 scratch；走 `demodulate_burst` 者
  （fec_joint_ml、timing_cfo_sfd whole-chain、refactor_contracts finalize、
  benchmark_fullpacket_compare）传 `DemodDiagnostics` 并读导出副本；
  heavy_grid/sfd_refactor 合成 helper 删除三行 push_back（`detected_peaks` 已设）。

## 验收矩阵结果（全部经 `env -u LD_LIBRARY_PATH` 实跑）

| 项 | 配置 | 结果 |
| --- | --- | --- |
| 静态门禁 | `python3 tools/check_layer_boundaries.py` | 通过（含 `[VOLK]`/`[PUBLIC_INTRIN]` 及负例校验） |
| 验收 grep | `git grep -i volk -- CMakeLists.txt cmake include lib apps` | 空 |
| AVX-512 | `native-avx512`（CI 配置：UHD OFF、experiments OFF、Werror）全量编译 + `check_avx512_isolation.py` | 通过（172 对象，zmm 仅 3 白名单 TU） |
| dev-avx2 | `-DUWB_WARNINGS_AS_ERRORS=ON` 全量构建 + `ctest -LE legacy_diag` | 83/83 通过（含 `-L heavy` 6 项） |
| no-uhd | Werror 全量构建 + 全量 ctest | 90/90 通过（安装消费者在预设内 Skipped，见下行单独实跑） |
| scalar-debug | Werror 全量构建 + `ctest -LE legacy_diag` | 83/83 通过 |
| 共享库 | 独立构建 `-DUWB_DEV_SHARED_LIBS=ON` + `ctest -L "core\|rx_sic\|sensing" -LE heavy` | 45/45 通过（修复见偏差 4） |
| ASan/UBSan | `asan-ubsan` 预设（Werror）+ `ctest -L "core\|rx_sic\|sensing" -LE heavy` | 45/45 通过 |
| TSan | `tsan` 预设（Werror)+ `setarch -R` 下 3 个既有干净 QA | 3/3 通过 |
| 安装消费者 | `native-avx2` 构建安装至临时前缀后实跑脚本 | ALL OK（91 头含生成头、无 AVX2 TU 编译通过） |
| 控制台契约 | `OPENUWB_BUILD_DIR=build/native-avx2 python3 tools/rx/qa_live_dw3000_console.py` | PASS |
| 独立原语核验 | vec_ops 随机对照（AVX2 与 SCALAR 各一遍，/tmp 测试程序） | 与标量参考一致（元素运算逐位） |

## 偏差与未验证项

1. **B3 SIC 文件未新建 `.cc`**：两头实测已是声明/实现分离（见 B3 节），
   移动不存在的内联体无意义；以符号与共享库构建核验代替文件搬迁。
2. **B4 未给 `stage_timing` 加 diag 参数**：常驻 `scratch.timing_diag` 即
   `TimingDiagnostics` 本人，直接调 stage 的测试读 scratch，
   走完整入口者经 `DemodDiagnostics` 导出，语义与方案等价且少一处签名面。
3. **AVX-512 隔离门禁须用 CI 配置**（experiments OFF）：experiments ON 时
   `bench_demod_sic_kernels.cc` 本身含 `target("avx512...")` 函数段，
   其目标文件必然含名单外 zmm（172→182 对象多出 1 个该 TU），
   与本次改动无关（B2 仅改其包含头路径，内容逐字未变），
   故按 CI 的 experiments OFF 配置验收并如实记录。
4. **`qa_tx_rx_loopback.py` 断言修复**：共享构建下 TX 二进制合法链接
   `libopenuwb_runtime_tx.so`，原断言以子串 `openuwb_runtime` 判隔离会假阳性；
   改为精确匹配 RX/Sensing/SIC 库名，隔离意图不变，静态/共享均通过。
5. **`fit_cfo` 未用参数**：B4 后 `timing` 参数无读取点，定义处改未命名参数
   （签名不变），Werror 构建清零。
6. **未验证**：真实 UHD 设备与上板（本环境 UHD 未找到，后端禁用）；
   Clang 构建（本机无 clang++）；MATLAB 逐样点交叉验证（本次为结构拆分，
   数值路径未改算法，heavy 低 SNR 网格以既有容差全过）；
   TSan 其余多线程 QA 的既有竞争（Stage A 已记录，非本次范围）；
   串行 ABBA 性能对比（方案要求仅在有明确需求时执行，本次未跑）。
