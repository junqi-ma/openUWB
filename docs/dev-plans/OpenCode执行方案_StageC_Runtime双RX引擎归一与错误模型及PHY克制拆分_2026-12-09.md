# OpenCode 执行方案：Stage C Runtime 双 RX 引擎归一、控制面错误模型与 PHY 克制拆分（2026-12-09）

## 1. 文档信息与重构目标

- **前置基线**：`main` 分支提交 `a166c22`（已完成 Stage A 构建规范化与 CI 门禁、Stage B 去 Volk 化与公共头文件瘦身隔离、Test Architecture v2 测试框架重构及角色化 CMake 预设重命名）。
- **分支与提交策略**：建议基于最新 `main` 切出独立工作分支 `refactor/stage-c-runtime-error-phy`（或按 C1 → C2 → C3a → C3b 分 4 个独立提交/PR 依次合入 `main`）；**未经用户明确指令，禁止自动执行 `git push`**。
- **阶段定位**：本方案对应 [开源工程化审视与后续重构路线图（2026-12-09）](../design/开源工程化审视与后续重构路线图_2026-12-09.md) 的 **Stage C**，并结合“对 SDR 热路径克制拆分、先修 TSan 底座再归一双 RX 引擎共享基础设施”的架构共识，严格按以下 4 个子阶段顺序推进：
  1. **Phase C1 — PHY 巨型 `.cc` 克制拆分**：仅按清晰的算法与冷热路径边界拆分 5 个最大 PHY 编译单元，**严禁拆散逐样点/逐 chip 热循环**，不新增逻辑 stage，不修改公共头文件。
  2. **Phase C2 — 控制面 `support::Result<T, Error>` 收敛 + ARM64/macOS `SCALAR` 基础可移植性**：在 `openuwb::support` 引入轻量零异常 `Result<T, Error>` 并收敛控制面初始化/配置/资源定位接口；清理 Linux/x86 硬编码，确保 macOS/ARM64 下 `UWB_SIMD=SCALAR` 开箱编译并接入 CI。
  3. **Phase C3a — Runtime 并发底座加固（TSan 全绿）**：排查并修复 `ScheduledRxEngine`、`BoundedSlotPool`、`MonostaticRadarEngine`、`TxEngine` 中的数据竞争与停机/超时问题，使 `.github/workflows/ci.yml` 中 `tsan-runtime` 全量覆盖全部 6 个多线程 runtime 套件。
  4. **Phase C3b — 双 RX 引擎共享底座归一与瘦身**：提炼 `ContinuousRxEngine`（1536 行）与 `ScheduledRxEngine`（2280 行）约 60% 重复的流源装配、Worker 线程池、窗口/单窗 DSP 处理基础设施，同时保留两套上层调度策略（盲搜+锁相闭环 vs 固定时隙网格+保序提交）的清晰语义边界。

### 1.1 不可突破红线

1. **零数值退化**：不改变任何 DSP/PHY/SIC/Sensing 算法核的数学行为，不放宽任何既有 QA 容差（遵守 Test Architecture v2 基线）。
2. **严格单向依赖 DAG**：保持 `support → dsp → phy_hrp → {sic,sensing}`、`runtime → phy_hrp + sic + sensing + radio`，只有 `openuwb_radio` 可链接 UHD；全过程持续通过 `python3 tools/check_layer_boundaries.py`。
3. **公共头文件安装面显式化纪律**：任何新增公共头文件必须同步登记在 `include/openuwb/CMakeLists.txt` 的显式安装清单中，严禁引入 `<immintrin.h>`，且必须通过 `infra.native_install_consumer`（`tests/integration/install_consumer/run_native_install_consumer.sh`）。
4. **SIMD 与构建约定**：
   - 保持 `cmake/Modules/UwbSimd.cmake` 编译期 ISA 一致性，禁止 `-march=native`；
   - 所有 `cmake` / `ctest` 命令统一前缀 `env -u LD_LIBRARY_PATH`；
   - AVX-512 指令严格隔离在已有白名单 TU 内（通过 `tools/check_avx512_isolation.py` 校验，不新增第 4 个 AVX-512 编译单元）。
5. **热路径与 CLI 契约**：
   - `dsp` / `phy_hrp` / `sic` / `sensing` 的逐样点、逐 chip、逐帧热路径**严禁**引入 `support::Result`、`std::string` 构造或隐式堆分配，继续保持 `noexcept` + 紧凑枚举状态码；
   - `openuwb_rx` 默认 `--fused on --cir full --taps eq16 --sic off`、`--sic off` 零分配与既有 `stdout` 协议保持逐字节一致（受 `tools/rx/qa_live_dw3000_console.py` 锁定）。
6. **测试架构基线（Test Architecture v2）**：
   - 所有 C++/Python 测试统一在 `tests/CMakeLists.txt` 注册，新单测以 `BOOST_AUTO_TEST_SUITE(...)` 包裹并合入对应域聚合二进制（`openuwb_test_<domain>`），不新建“1 文件 = 1 二进制”的孤立 QA；
   - 统一使用正交标签 `tier:{unit,integration,mc,device,legacy}` × `domain:{support,dsp,phy,sic,sensing,radio,runtime,infra}`；`tier:unit` 须确定性且单 suite Release `<1s`（Debug `-Og` `<3s`）。
7. **证据边界诚实**：明确区分纯软件编译、单元测试、Sanitizer（`asan`/`tsan`）、离线文件回放与串行 ABBA 性能回归；不得声称未执行的硬件上板或真机 AVX-512 运行结论。

---

## 2. Phase C1 — PHY 核心巨型 `.cc` 克制拆分（零语义变更）

### 2.1 克制拆分原则

站在 SDR / 通信基带工程实践视角，本阶段**不追求“所有文件不超过固定行数”的机械指标**，而是严格遵循以下边界：
1. **不拆热循环**：`stage_cmf_softchips.cc` 与 `sparse_synth.cc` 中紧密耦合的逐样点/逐 chip 内层循环保持在同一编译单元内，避免跨 TU 破坏编译器内联与寄存器分配；800～1100 行高度内聚的纯 DSP 内核文件完全可接受。
2. **只按清晰算法/冷热边界切分**：重点拆分彼此独立的帧级编码模块（SECDED / Viterbi / RS）以及冷路径（执行计划推导、参数校验、可选诊断回填）。
3. **不变的契约**：不增加新的逻辑 stage，不修改任何 `include/openuwb/phy/hrp/` 公共头及 `detail/stage_*.h` 对外签名；仅可在 `lib/phy/hrp/` 内部按需提取不安装的私有头（如 `*_internal.h`）。
4. **预留算法专题文件**：`lib/phy/hrp/rx/stage_timing.cc`（1289 行）与 `lib/phy/hrp/rx/stage_phr_payload_decode.cc`（1225 行）本轮**保持不动**，留给后续算法专题优化。

### 2.2 目标文件拆分清单（基于 `main@a166c22` 实测行数）

| 现存文件 | 现行数 | 拆分后文件组织 | 拆分边界说明 |
| :--- | ---: | :--- | :--- |
| `lib/phy/hrp/rx/stage_fec.cc` | 1584 | `rx/stage_fec_secded.cc`<br>`rx/stage_fec_viterbi.cc`<br>`rx/stage_fec_rs.cc` | 按 3 种独立信道译码算法（帧级调用）切分，零热路径内联损失 |
| `lib/phy/hrp/tx/modulator.cc` | 1514 | `tx/modulator.cc`<br>`tx/modulator_encode.cc`<br>`tx/modulator_symbols.cc` | 主编排入口 vs PHR/PSDU 比特编码 vs SYNC/SFD/数据符号与脉冲事件映射 |
| `lib/phy/hrp/rx/demodulator.cc` | 1365 | `rx/demodulator.cc`<br>`rx/demodulator_plan.cc`<br>`rx/demodulator_diag.cc` | 主流水线状态机编排 vs 执行计划/参数准备 vs 可选 `DemodDiagnostics` 回填 |
| `lib/phy/hrp/rx/stage_cmf_softchips.cc` | 2295 | **克制粗拆（最多 2 个 TU）**：<br>`rx/stage_cmf_prepare.cc`（或 `stage_cir_setup.cc`）<br>`rx/stage_cmf_softchips.cc` | 将 CIR 通道准备、配置/冷路径辅助函数迁出，CMF 合并均衡与软芯片提取热核保留在同一 TU 内不打断 |
| `lib/phy/hrp/tx/sparse_synth.cc` | 1446 | **克制粗拆（最多 2 个 TU）**：<br>`tx/sparse_synth_plan.cc`<br>`tx/sparse_synth.cc` | 将脉冲事件规划/查表与稀疏参数预处理迁出，时域脉冲合成内层循环保留在同一 TU 内 |

### 2.3 构建清单同步

- 更新 `lib/phy/hrp/CMakeLists.txt`：
  - TX 新增文件加入 `_uwb_phy_hrp_sources`；
  - RX 新增文件加入 `if(UWB_ENABLE_RX)` 分支，确保 `UWB_DEV_SCOPE=tx`（`dev-tx` 预设）继续保持纯 TX 编译隔离。

### 2.4 Phase C1 验收命令

```sh
env -u LD_LIBRARY_PATH cmake --preset dev
env -u LD_LIBRARY_PATH cmake --build --preset dev -j
env -u LD_LIBRARY_PATH ctest --test-dir build/dev -L "domain:phy" --output-on-failure -j
env -u LD_LIBRARY_PATH ctest --preset mc -L "domain:phy" --output-on-failure -j
env -u LD_LIBRARY_PATH cmake --preset release-avx512
env -u LD_LIBRARY_PATH cmake --build --preset release-avx512 -j
python3 tools/check_avx512_isolation.py --build-dir build/release-avx512
python3 tools/check_layer_boundaries.py
```

---

## 3. Phase C2 — 控制面 `support::Result<T, Error>` 与 ARM64/macOS `SCALAR` 可移植性

### 3.1 `openuwb::support::Result<T, Error>` 设计

1. **新增公共头文件**：`include/openuwb/support/result.h`（并在 `include/openuwb/CMakeLists.txt` 显式登记）。
2. **核心语义（纯 C++17，零异常开销，对齐 `std::expected` 使用习惯）**：
   - `enum class ErrorCode`：覆盖控制面常见失败类别（如 `InvalidArgument`、`InvalidConfig`、`ResourceNotFound`、`IoError`、`DeviceError`、`Timeout`、`Unsupported`、`InternalError`）。
   - `struct Error`：包含 `ErrorCode code` 与 `std::string message`，提供 `with_context(std::string_view prefix)` 便于逐层补充上下文。
   - `template <typename T, typename E = Error> class Result` 与 `template <typename E> class Result<void, E>` 特化：
     - 构造：`Ok(value)` / `Ok()`、`Err(error)` / `Err(code, msg)`；
     - 查询：`has_value()`、`explicit operator bool()`、`value()`、`error()`、`value_or(default_val)`；
     - **零异常约束**：内部不 `throw`，使用带 tag 的显式析构/移动存储（避免依赖 C++23 或第三方库）。
3. **单元测试**：新增 `tests/unit/support/test_result.cc`，以 `BOOST_AUTO_TEST_SUITE(result_suite)` 接入 `tests/CMakeLists.txt` 中的 `openuwb_test_support`（`tier:unit`，`domain:support`）。

### 3.2 控制面收敛范围与热路径禁区

1. **纳入 `Result<T, Error>` 收敛的控制面模块**：
   - `include/openuwb/runtime/core/resource_locator.h` & `lib/runtime/core/resource_locator.cc`：资源路径解析（替代部分裸 `bool + std::string& err` / 空路径约定，旧签名可保留薄转发或同步迁移内部调用方）。
   - `include/openuwb/runtime/core/timed_rx_plan.h` & `lib/runtime/core/timed_rx_plan.cc`：timed RX 计划校验。
   - `include/openuwb/runtime/rx/continuous_rx_engine.h`（如 `validate_live_rx_geometry` 的异常收敛，或在保留兼容重载的同时提供 `try_validate_live_rx_geometry` 返回 `Result`）及流源/引擎初始化错误传递。
   - `apps/openuwb_rx/`、`apps/openuwb_tx/`、`apps/openuwb_radar/`：启动配置解析与初始化控制面接入 `Result` 统一错误出口（通过 `support/log.h` 输出）。
2. **明确禁区**：
   - `lib/dsp/`、`lib/phy/hrp/`、`lib/sic/`、`lib/sensing/` 的逐样点/逐帧信号处理路径**禁止**返回或包含 `Result<T, Error>`。

### 3.3 ARM64 / macOS `SCALAR` 基础可移植性

1. **平台强绑定排查与收敛**：
   - `cmake/Modules/UwbSimd.cmake`：确保在非 Linux 或 `CMAKE_SYSTEM_PROCESSOR` 为 `arm64`/`aarch64` 时，`UWB_SIMD=AUTO` 稳定回落为 `SCALAR`，不传递任何 `-mavx2`/`-mfma` 旗标。
   - `lib/support/simd_runtime.cc`：确认非 x86 架构分支无 GCC/Clang x86 builtin 依赖且编译零告警。
   - `lib/runtime/core/worker_affinity.cc`：已使用 `#if defined(__linux__)` 隔离 `pthread_setaffinity_np`；核查调用方（含即将统一的线程池），在非 Linux 平台返回“不支持亲和性”时**优雅降级并记 info/warn 日志**，不得视为致命启动失败。
   - 核查 `include/openuwb/support/timing.h`、`apps/` 及 `lib/radio/` 是否存在 Linux 专有头文件（如 `<sys/prctl.h>`、`<endian.h>`、`CLOCK_MONOTONIC_RAW` 等），按需补充 `#if defined(__linux__)` / POSIX 标准回退。
2. **CI 增设 `macos-scalar` 门禁**：
   - 在 `.github/workflows/ci.yml` 增加 `macos-scalar` Job（`runs-on: macos-latest`）：安装 `cmake`、`ninja`、`boost`，以 `-DUWB_SIMD=SCALAR -DUWB_ENABLE_UHD=OFF -DUWB_WARNINGS_AS_ERRORS=ON` 配置并编译全目标，运行 `ctest -L "tier:unit" --output-on-failure -j`。
3. **明确边界**：本阶段**不编写 ARM NEON SIMD 内核**，仅保证 ARM64 / macOS 在 `SCALAR` 模式下编译零告警、单测全过。

### 3.4 Phase C2 验收命令

```sh
env -u LD_LIBRARY_PATH cmake --preset dev
env -u LD_LIBRARY_PATH cmake --build --preset dev -j
env -u LD_LIBRARY_PATH ctest --preset pr --output-on-failure
env -u LD_LIBRARY_PATH cmake --preset debug-scalar
env -u LD_LIBRARY_PATH cmake --build --preset debug-scalar -j
env -u LD_LIBRARY_PATH ctest --test-dir build/debug-scalar -L "tier:unit" --output-on-failure -j
env -u LD_LIBRARY_PATH cmake --preset ci-no-uhd
env -u LD_LIBRARY_PATH cmake --build --preset ci-no-uhd -j
env -u LD_LIBRARY_PATH ctest --test-dir build/ci-no-uhd -L "tier:unit|tier:integration" --output-on-failure -j
bash tests/integration/install_consumer/run_native_install_consumer.sh
python3 tools/check_layer_boundaries.py
```

---

## 4. Phase C3a — Runtime 并发底座加固（TSan 全绿）

### 4.1 问题范围（对应 `.github/workflows/ci.yml` 当前延后项）

当前 `.github/workflows/ci.yml` 中 `tsan-runtime` Job 仅放开了 3 个套件（`runtime.live_packet_processor_sic`、`runtime.runtime_contract`、`runtime.radar_control`），以下 3 个多线程套件因预存数据竞争或 TSan 下超时仍被排除：
1. `runtime.uhd_sc16_pipeline`（覆盖 `ScheduledRxEngine`、`Sc16WindowRingPool`、`BoundedSlotPool`）
2. `runtime.monostatic_echo_pipeline`（覆盖 `MonostaticRadarEngine`）
3. `runtime.tx_pipeline_realtime`（覆盖 `TxEngine`）

### 4.2 排查与修复清单

1. **槽位池与环缓冲内存序**：检查 `include/openuwb/runtime/core/bounded_slot_pool.h` 与 `window_ring_pool.{h,cc}` 的状态位读写、`push_time`/metadata 与载荷拷贝之间的 happens-before 关系（`acquire`/`release` 或互斥锁边界），消除读写交错 data race。
2. **就绪/错误状态与停机析构同步**：检查 `ScheduledRxEngine`、`MonostaticRadarEngine`、`TxEngine` 的 `initialize()` / `start()` / `stop()` / `wait()` / 析构路径，确保：
   - 错误字符串、诊断结构体、统计计数器在读写线程之间有明确锁保护或 join 后读取屏障；
   - `stop()` 触发后唤醒所有等待条件变量的生产者/消费者线程，避免析构前悬空引用或死锁。
3. **TSan `-O1` 下伪超时消除**：检查测试或引擎内部是否存在高密度自旋等待（busy-spin）或过大样本量导致 TSan 插桩超时；将无锁自旋改为条件变量/适度退避，在**不降低并发覆盖度与断言语义**的前提下消除超时。
4. **放开 CI TSan 全量门禁**：更新 `.github/workflows/ci.yml` 中 `tsan-runtime` 的 `ctest` 正则，纳入全部 6 个多线程 runtime 套件（仍在 `setarch "$(uname -m)" -R` 下运行）。

### 4.3 Phase C3a 验收命令

```sh
env -u LD_LIBRARY_PATH cmake --preset tsan -DUWB_WARNINGS_AS_ERRORS=ON
env -u LD_LIBRARY_PATH cmake --build --preset tsan -j
setarch "$(uname -m)" -R env -u LD_LIBRARY_PATH ctest --test-dir build/tsan \
  -R "^(runtime\.live_packet_processor_sic|runtime\.runtime_contract|runtime\.radar_control|runtime\.uhd_sc16_pipeline|runtime\.monostatic_echo_pipeline|runtime\.tx_pipeline_realtime)$" \
  --repeat until-fail:3 --timeout 300 --output-on-failure -j
env -u LD_LIBRARY_PATH cmake --preset asan
env -u LD_LIBRARY_PATH cmake --build --preset asan -j
env -u LD_LIBRARY_PATH ctest --test-dir build/asan -L "tier:unit" --output-on-failure -j
```

---

## 5. Phase C3b — 双 RX 引擎共享底座归一与瘦身

### 5.1 核心架构原则：共享底座 + 保留独立调度策略

`ContinuousRxEngine`（服务 `openuwb_rx` 与 `BistaticRadarEngine`，面对异步发射源，需要盲搜 + `PeriodicLockTracker` 锁相闭环 + 异步事件输出）与 `ScheduledRxEngine`（服务压测 runner 与同步定时/单基地感知，面对已知时隙网格，无需盲搜但需要多 `ConsumerMode` 与按 `window_id` 严格保序提交）**上层调度策略不应强行揉进一个 `if/else` 大类**，而是将两者约 **60% 重复的底层基础设施**下沉共享：

1. **统一流源装配与装饰（`lib/runtime/rx/rx_stream_assembly.{h,cc}`，内部或按需暴露）**：
   - 收敛 UHD 设备流、paced/unpaced 回放流、timed replay 流及可选 `FixedToneCancelSc16Source` 装饰逻辑；
   - 控制面错误统一经 `support::Result<std::unique_ptr<radio::IRxStreamSource>, support::Error>` 返回。
2. **统一 Worker 线程池生命周期（`lib/runtime/rx/rx_worker_pool.{h,cc}`）**：
   - 收敛线程创建、`apply_worker_affinity`（含非 Linux 优雅降级）、`WorkerReadyState` 启动/失败屏障与安全 `stop()/join()`，直接复用 C3a 加固后的 TSan-clean 同步原语。
3. **统一单窗 DSP 桥接**：
   - 统一封装每 Worker 持有的重采样/SIC/解调实例生命周期，复用 `include/openuwb/runtime/rx/rx_burst_processor.h`；
   - **严格保留 `--sic off` 零分配路径与热路径无锁/无字符串分配约定**。
4. **拆分 `ScheduledRxEngine` 辅助组件**：
   - 将按 `window_id` 保序的 `ReorderCommitBuffer`（重排队列、背压与溢出统计）与离线 IQ/CIR dump 逻辑从 `scheduled_rx_engine.cc` 抽离为独立内聚文件（如 `reorder_commit_buffer.{h,cc}`）。
5. **收敛后目标形态**：
   - `ContinuousRxEngine`（公共接口保持兼容，`continuous_rx_engine.cc` 由 1536 行压降至 **~450–650 行**）专注于盲搜前端、`ScanGate`、`PeriodicLockTracker` 闭环反馈与 `ContinuousRxEventSink`；
   - `ScheduledRxEngine`（公共接口保持兼容，`scheduled_rx_engine.cc` 由 2280 行压降至 **~500–700 行**）专注于固定网格切窗、`ConsumerMode` 分发与有序提交；
   - 同步更新 `lib/runtime/CMakeLists.txt`（及如有新增公共头时的 `include/openuwb/CMakeLists.txt`）。

### 5.2 Phase C3b 验收命令与强制性能门禁

1. **功能、内存与并发全绿**：
   ```sh
   env -u LD_LIBRARY_PATH cmake --preset dev
   env -u LD_LIBRARY_PATH cmake --build --preset dev -j
   env -u LD_LIBRARY_PATH ctest --preset pr --output-on-failure
   env -u LD_LIBRARY_PATH cmake --preset asan
   env -u LD_LIBRARY_PATH cmake --build --preset asan -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/asan -L "tier:unit" --output-on-failure -j
   env -u LD_LIBRARY_PATH cmake --preset tsan
   env -u LD_LIBRARY_PATH cmake --build --preset tsan -j
   setarch "$(uname -m)" -R env -u LD_LIBRARY_PATH ctest --test-dir build/tsan \
     -R "^(runtime\.live_packet_processor_sic|runtime\.runtime_contract|runtime\.radar_control|runtime\.uhd_sc16_pipeline|runtime\.monostatic_echo_pipeline|runtime\.tx_pipeline_realtime)$" \
     --timeout 300 --output-on-failure -j
   ```
2. **CLI 协议锁死回归**：
   ```sh
   python3 tools/rx/qa_live_dw3000_console.py
   ```
3. **强制串行 ABBA 性能回归（C3b 合入前必跑）**：
   - 使用 `release-full`（或 `dev` 同配置对照）在**串行、同环境、无并发重负载**条件下，对 C3b 前（基线 commit）与 C3b 后（候选 commit）执行 **ABBA 配对回放**（涵盖 `openuwb_rx` 盲搜 acquire 与 locked 锁相反馈场景，`--sic off` 与 `--sic on`）。
   - 在验收报告中完整记录：**基线/候选提交哈希、CPU 型号、ISA（`UWB_SIMD`）、构建预设、worker/queue 配置、测试夹具路径与哈希、解码包数/CRC 通过率、吞吐量与 P99 延迟对比**，确认无吞吐/延迟劣化且 `--sic off` 零分配不变。

---

## 6. 交付验收总清单与验收报告要求

在 Stage C 全部 4 个子阶段完成后，执行完整交付门禁（除硬件直连 `radio.uhd_backend_device` 在无真机/沙箱环境排除外，全部命令统一使用 `env -u LD_LIBRARY_PATH`）：

1. **静态门禁与安装消费校验**：
   - `python3 tools/check_layer_boundaries.py`
   - `bash tests/integration/install_consumer/run_native_install_consumer.sh`
2. **跨预设全量构建与测试**：
   - `release-full`：全量编译 + `ctest --test-dir build/release-full -LE "tier:device|tier:legacy" --output-on-failure -j`
   - `ci-no-uhd`：全量编译 + `ctest --test-dir build/ci-no-uhd -LE "tier:device|tier:legacy" --output-on-failure -j`
   - `release-avx512`：全量编译 + `python3 tools/check_avx512_isolation.py --build-dir build/release-avx512`
   - `debug-scalar`：全量编译 + `ctest --test-dir build/debug-scalar -L "tier:unit" --output-on-failure -j`
   - `asan`：全量编译 + `ctest --test-dir build/asan -L "tier:unit" --output-on-failure -j`
   - `tsan`：全量编译 + 全量 6 个多线程 runtime 套件通过
   - `macos-scalar`：CI workflow 配置检查（若本地无 macOS 环境，须在报告中明确标注“交由 GitHub Actions `macos-scalar` 验证”）
3. **验收报告输出**：
   - 产出 `docs/performance/StageC重构验收报告_2026-12-09.md`，分 C1 / C2 / C3a / C3b 逐项列出变更文件清单、编译与测试实测输出、ABBA 性能对比表及未覆盖硬件边界声明。
4. **明确不在本方案范围内的事项**：
   - 不编写 ARM NEON 手写向量算子；
   - 不重启 TWR 测距原型，不新增 IEEE 802.15.4z STS 协议实现；
   - 不做 `tools/` 下近百个历史实验脚本的大规模归档清理；
   - 不放宽任何既有测试容差，不声称未执行的硬件上板结论。
