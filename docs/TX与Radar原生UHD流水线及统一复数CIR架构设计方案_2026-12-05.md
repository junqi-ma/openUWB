# OpenUWB TX 与 Radar 原生 UHD 流水线及统一复数 CIR 架构设计方案（定稿）

- **日期**：2026-12-05
- **代码基线**：`main`（`f8eaa1c`，已合入 Phase 0–4 原生架构重构、SIC 接入、Ninja/PCH 头文件解耦、Stage-1 Timing 统一 CIR 累加重构）
- **历史参考**：`archive/gnuradio-adapter`（`d5dfd30`）中的 GNU Radio Radar 实现（`x410_cg400_hrp_echo_cir*.py`、`uwb_realtime_echo_timer.cc`、`uwb_echo_timer_stream.cc`、`uwb_radar_cir_estimator_block.cc`、`uwb_cir_writer.cc`）
- **状态**：架构设计定稿（尚未修改生产代码）

---

## 1. 设计目标与工程红线

1. **全面原生化（无 GNU Radio / PMT / GIL）**：将现有基于 GNU Radio 的单站雷达链路完整迁移为原生 UHD/C++ 流水线（`openuwb_radar`），同时补齐独立原生发射流水线（`openuwb_tx`），与当前 `openuwb_rx` 形成统一的原生通感（ISAC）架构。
2. **统一复数 CIR 契约**：RX 与 Radar 共用同一套**复数 CIR** 数据结构、共享无分配计算内核及外部输出接口（UCR5 UDP / 文件落盘），保留完整幅度与相位信息，同时显式分离物理原点语义。
3. **严格单向依赖与域裁剪**：
   - 依赖层次保持严格单向：`support → dsp → phy_hrp → {sic, sensing, twr_core} → runtime`，**仅 `openuwb_radio` 链接 `UHD::UHD`**。
   - `openuwb_tx` **不链接** `openuwb_sic` 与 RX runtime；单域预设 `dev-tx`、`dev-radar`、`dev-rx` 保持独立快速迭代。
4. **热路径零分配与严格速率契约**：
   - 所有缓冲、模板、`Scratch` 与槽池在 `prepare()` / `start_stream()` 前完成分配与预热，热路径禁止堆分配。
   - 严格采样率回读（737.28 MS/s CG600/UC200 或 491.52 MS/s CG400），拒绝 UHD 静默降频；timed 无 replay 必须 fail-closed。
5. **现有 RX 零退化**：不破坏 `openuwb_rx` 默认配置、`stdout` 协议、既有 QA 容差与热路径性能。

---

## 2. 当前 RX Pipeline 架构基线与可复用范式

当前 `main` 已落地两条互补的原生 RX 流水线：

### 2.1 主通信实时接收流水线（`openuwb_rx`）
- **入口**：`apps/uwb_dw3000_live.cc`、`apps/live_rx_session.{h,cc}`、`apps/live_rx_config.{h,cc}`、`apps/console_reporter.{h,cc}`
- **数据流**：
  ```
  ISc16StreamSource (UhdDeviceSc16Source / ReplaySc16Source / TimedReplaySc16Source)
    └─ [可选] FixedToneCancelSc16Source (20 ms 周期单音消除，支持锁后 skip_samples 零拷贝跳过)
         │ 直读入 2 的幂次 SC16 ring（零二次拷贝）
         ▼
  主线程 (Reader + Frontend + Scheduler)
    ├─ 盲捕：Acquisition (稀疏自相关) / PreambleXcorrAcquisition (折叠前导互相关) + AutocorrGate
    ├─ 周期锁：TargetLockCore (Acquire → Verify → Locked → Holdover → Reacquire)
    └─ 切窗：WindowSubmissionTracker → 有界槽池 PacketSlotPool (满则 DROPPED_QUEUE，不反压 recv)
         │
         ▼ N 个独立 Worker 线程（每线程独占 PacketProcessor，热路径零分配）
    ├─ RationalResampler65_48Core (737.28 → 998.4 MS/s)
    ├─ [可选] SicUnified (fail-open 原地减除)
    ├─ demodulate_one (Timing 统一 CIR 累加 → CFO → SFD → PHR/Payload/FEC)
    └─ 回推 TargetObservation → TargetLockCore，输出至 ConsoleReporter
  ```

### 2.2 调度窗口多核流水线（`UhdSc16Pipeline`）
- **入口**：`include/openuwb/runtime/uhd_sc16_pipeline.h`、`lib/runtime/scheduled_pipeline.cc`
- **架构**：1 RX 线程 + `ScheduledExtractorCore` 切窗 + N 个 Run-to-Completion DSP Worker（私有 SPSC ring pool + 私有 resampler + `SicOnly` / `SensingCir` / `Both`）+ 保序提交器（`CommitDiagnostics`）+ 账本不变式（`PipelineLedger`）。

### 2.3 复用到 TX / Radar 的核心范式
1. **启动就绪屏障**：所有 worker / scratch / ring 在启动射频流前就绪。
2. **后端依赖注入**：硬件 UHD 与离线 `Replay` / `FakeBurstBackend` / `FileSink` 实现同一抽象接口，支持无硬件全链路 CI。
3. **控制面与数据面分离**：定时与状态机由单线程独占，DSP 与 I/O（UDP/磁盘）运行在独立线程，通过有界槽池解耦。

---

## 3. 统一复数 CIR 契约（RX & Radar 共享）

### 3.1 硬性约定：统一复数输出
无论是 `openuwb_rx` 还是 `openuwb_radar`，标准 CIR 输出**一律采用复数 `std::complex<float>`**，同时保留幅度与相位信息：
- **`raw_taps`**：原始复数 CIR（按公开 `code_energy` 标度，不做逐包峰值归一化，完整保留路径增益与复数相位）。
- **`norm_taps`**：L2 归一化复数 CIR（`raw_taps / (||raw_taps||_2 + 1e-12)`，可供 RX CMF 取共轭或归一化可视化）。
- **外部传输/落盘**：UCR5 协议采用块浮点复数 SC16（`int16_t I, Q` + `float cir_scale`），接收端精确还原 `complex64 = (I + jQ) * cir_scale`，无相位损失。

### 3.2 统一数据结构：`openuwb::cir::CirRecord`
新增公共头文件 `include/openuwb/phy/hrp/common/cir_record.h`（轻量、无 UHD/SIC 依赖，位于 `openuwb_phy_hrp` 公共层，供 RX 与 Sensing 共同引用）：

```cpp
namespace openuwb::cir {

enum class CirStatus : uint8_t {
    Ok = 0,
    SfdFailed = 1,
    TimingFailed = 2,
    CirFailed = 3,
    InvalidInput = 4,
};

enum class CirSourceMode : uint8_t {
    CommRx = 0,          // 通信接收机 (openuwb_rx)
    MonostaticRadar = 1, // 单站自发自收 (openuwb_radar monostatic)
    BistaticSensing = 2, // 双站/连续流感知 (openuwb_radar bistatic)
};

// 只读零拷贝视图；底层缓冲由 worker 私有 Scratch 或输出槽位持有。
struct CirRecord {
    // 1. 复数 CIR 数据（标准输出）
    const std::complex<float>* raw_taps  = nullptr; // 原始复数 CIR（保幅保相）
    const std::complex<float>* norm_taps = nullptr; // L2 归一化复数 CIR
    size_t tap_count    = 0;                        // pre_samples + post_samples
    size_t pre_samples  = 0;
    size_t post_samples = 0;

    // 2. 质量与统计
    CirStatus status         = CirStatus::InvalidInput;
    size_t peak_tap          = 0;                   // argmax(|raw_taps|)
    float  peak_abs          = 0.0f;
    float  raw_l2_norm       = 0.0f;
    size_t valid_repetitions = 0;
    size_t first_repetition  = 0;                   // 单重复模式时为绝对重复索引；平均模式为 skip_initial
    uint16_t repetition_index = 0xFFFF;             // 0xFFFF 表示多重复平均
    uint16_t repetition_count = 0;

    // 3. 显式分离的三个物理原点（严禁混用）
    int64_t detected_sync_origin = -1; // 接收前端检测到的 SYNC 起点（monostatic 预测模式为 -1）
    int64_t cir_axis_origin      = -1; // CIR 零延迟轴原点（Radar=发送预测原点，RX=检测原点）
    int64_t phase_ref_sample     = -1; // CFO 去旋转相位参考样点（未补偿时为 -1）
    double  cfo_hz               = 0.0;// 已补偿频偏（单站同源 Radar 为 0）
    double  samples_per_symbol   = 1016.0;

    // 4. 帧/脉冲与射频元信息
    CirSourceMode source_mode = CirSourceMode::MonostaticRadar;
    uint64_t seq_id           = 0;     // pulse_id (Radar) 或 packet_id (RX)
    double   center_freq_hz   = 0.0;
    double   freq_offset_hz   = 0.0;
    int64_t  rx_time_ticks    = -1;
    float    sfd_metric       = 0.0f;
    uint32_t estimator_us     = 0;

    // 5. 可选双 TX 干扰/碰撞诊断（无干扰时保持默认 0）
    int32_t  jam_delay_native    = 0;
    uint16_t jam_overlap_reps    = 0;
    uint16_t sense_preamble_reps = 0;
    uint16_t jam_preamble_reps   = 0;
    uint8_t  overlap_side        = 0;  // 0=none, 1=lead, 2=lag, 3=aligned
};

} // namespace openuwb::cir
```

### 3.3 共享无分配计算内核：`estimate_sync_cir()`
新增 `include/openuwb/phy/hrp/common/sync_cir_core.h`（实现下沉 `lib/phy/hrp/uwb_sync_cir_core.cc`）：
- **数学契约**：对所有合法重复索引 $k \in [\text{skip}, \text{skip} + \text{count})$，取
  $$\text{lo}_k = \text{cir\_axis\_origin} + \text{llround}(k \cdot P) - \text{pre}$$
  窗口长度 $W = L_{\text{code}} + \text{pre} + \text{post} - 1$。越界重复丢弃，以实际 `valid_repetitions` 为分母做向量相干平均，再用稀疏非零 Ipatov 三元码（`active_code_indices`）做相关，除以 `code_energy` 输出 `raw_taps`，再计算 L2 范数生成 `norm_taps`。
- **性能收益**：Radar 平均 CIR 共享 RX 已向量化的累加与稀疏码相关核，消除原 `estimate_radar_cir()` 中的 1016 点标量稠密循环。
- **RX 兼容策略**：
  - `openuwb::demod::CirResult`（`demod_result.h`）保留既有 `cir_values`（模值）与 `cir_filter_taps`（`conj(norm_taps)`）以确保既有 QA 与 `stdout` 协议零改动；同时新增 `cir_raw_taps`（或零拷贝暴露 `CirRecord` 视图）。
  - `openuwb_rx` 默认不开启外部 CIR 导出时，维持 38 taps 且零额外分配；当开启宽窗感知 CIR 导出（如 `--cir-export-pre 16 --cir-export-post 100`）时，保证 Stage-2 CFO 去旋转覆盖完整请求窗口的并集，防止读取未补偿区间。

### 3.4 统一外部输出接口：`ICirSink`
在 `include/openuwb/runtime/cir_sink.h` 定义统一消费接口，**同时服务 `openuwb_radar` 与 `openuwb_rx`**：
- `Ucr5UdpCirSink`：将 `CirRecord` 编码为 64 字节 UCR5 头部 + 块浮点复数 SC16 `raw_taps`，通过非阻塞 UDP socket 发送，**100% 兼容现有 `apps/cir_udp_recv.py`**。
- `FileCirSink`：异步 IO 线程写入 `.ucr4`（byte-exact UCR5 帧拼接，可直接由 MATLAB/Python 解析为 `complex64`）与 `.jsonl` 索引及 `summary.json`。

---

## 4. TX Pipeline 架构设计（`openuwb_tx`）

### 4.1 依赖与构建解耦
遵循 `apps/openuwb_tx/README.md` 的硬性约定：
- **不链接 `openuwb_sic` 和 RX runtime**。
- **CMake 解耦**：当前 `CMakeLists.txt` 中 `UWB_ENABLE_RADIO` 绑定在 `UWB_ENABLE_RUNTIME`（后者要求 `RX && SIC`），导致 `dev-tx` 无法构建 `openuwb_radio`。调整为：
  - `UWB_ENABLE_RADIO = UWB_ENABLE_RUNTIME OR UWB_ENABLE_TX OR UWB_ENABLE_RADAR`
  - TX 调度与波形构建放入轻量目标 `openuwb_tx_runtime`（仅依赖 `openuwb_phy_hrp` + `openuwb_dsp` + `openuwb_radio`），不引入 `openuwb_sic` 和 RX 解调 TU。
- **资源安装**：将 `testdata/twr/m2a/taps/tx_48_65.f32` 与 `tx_32_65.f32`（2707 taps Remez，-72.25 dB 阻带）纳入统一安装资源目录 `share/openuwb/resampler_tx/`，供 `openuwb_tx` 与 `openuwb_radar` 共用。

### 4.2 核心模块分层

```
apps/openuwb_tx/ (可执行文件: openuwb_tx)
  ├─ main.cc / tx_cli.{h,cc}        CLI 解析 → openuwb::runtime::TxConfig (复用 runtime/config.h)
  └─ tx_session.{h,cc}              会话生命周期、信号处理、周期统计与 dry-run 报告
        │
        ▼
openuwb_tx_runtime (lib/runtime/tx/ 或轻目标)
  ├─ TxWaveformBuilder              998.4 MS/s 调制 → 48/65 或 32/65 重采样 → CF32→SC16 量化
  │    ├─ StaticMode  : 固定 PSDU / 外部 .sc16/.cf32 文件，启动预生成一次，热路径零计算
  │    └─ DynamicMode : 递增 seq / 随机 PSDU，双缓冲调制（复用 HrpPrefixCache，64-SYNC ≤1 ms）
  └─ TxBurstScheduler               复用 EchoGrid (pri_num/pri_den 有理数 tick 网格，无漂移)
        │
        ▼
openuwb_dsp (新增原语)
  └─ cf32_to_sc16_quantize(...)     峰值控制、NaN/Inf 检查、饱和点计数、SIMD 加速交织输出
        │
        ▼
openuwb_radio (仅 UWB_HAVE_UHD 时链接 UHD)
  ├─ ITxBurstBackend                纯 TX 抽象接口（不强制 RX-before-TX）
  ├─ UhdTxBackend                   支持单/多通道 (1..4 ch)、timed / untimed(stream_now)、
  │                                 零长度 EOB 终结、独立 async_event_loop 统计 TxAsyncCounts
  ├─ FileTxSinkBackend              离线落盘 .sc16 + JSON 元数据（可直接喂给 openuwb_rx --replay）
  └─ FakeTxBackend                  无硬件 CI 定时/分片/故障注入后端
```

### 4.3 解决 `UhdBurstBackend` 与纯 TX 的耦合
当前 `UhdBurstBackend::issue_tx()` 强校验 `rx_armed && armed_index == cmd.schedule_index`，且 TX async 事件在 `collect_result()`（等待 RX `recv()`）后归因。
- **方案**：保持 `UhdBurstBackend` 的 monostatic RX-before-TX 契约不变（不破坏既有 Radar/TWR QA）；抽取共享的 UHD 设备/通道初始化与 `tx_streamer` 分片发送/异步事件轮询 helper，供 `UhdBurstBackend` 与新的 `UhdTxBackend` 共用。`UhdTxBackend` 额外提供 `wait_burst_ack()` / `drain_tx_async()` 与 `untimed`（`has_time_spec = false`）能力。

### 4.4 `openuwb_tx` 工作模式
1. **Timed Periodic Burst（默认）**：按 `pri_s` + `arm_delay_s` 定时周期发送，过期跳槽，零长度 EOB 终结。
2. **One-shot / Counted Burst**：指定 `--pulses N` 发送固定包数后优雅退出。
3. **Dual-TX Multi-Channel**：复用 `echo_multitx.h`，支持多通道样本级对齐发射（如主信号 + 干扰信号）。
4. **Offline File Export & Dry-Run**：`--sink-file out.sc16` 直接导出可供 `openuwb_rx --replay` 解调的基带文件；`--dry-run` 不接触硬件打印 JSON 发射计划。

---

## 5. UHD 原生 Radar Pipeline 架构设计（`openuwb_radar`）

### 5.1 GNU Radio → 原生 UHD 组件迁移映射

| 原 GNU Radio 组件 (`archive/gnuradio-adapter`) | 原生已有底座 | 本次新建原生替代组件 |
|---|---|---|
| `UwbHrpPacketSource` + `scipy.resample_poly` | `hrp_mod_core` + `RationalResampler{48_65,32_65}Core` | 复用 **`TxWaveformBuilder`**（消除 Python/scipy 依赖，与 TX 逐位一致） |
| `TimedUhdEcho` / `UwbRealtimeEchoTimer` / `UwbEchoTimerStream` | `EchoGrid` + `UhdBurstBackend` + `FakeBurstBackend` | **`MonostaticEchoPipeline`**（C++ 线程驱动 `EchoGrid → issue_rx → issue_tx → collect_result`，直写入有界槽池） |
| `uwb.pdu_rational_resampler_{65_48,65_32}` / stream resampler | `RationalResampler{65_48,65_32}Core`（AVX2/AVX-512） | 合并进每 worker 私有 **`RadarBurstProcessor`**（零 PMT/PDU 桥接与中间拷贝） |
| `UwbRadarCirEstimator` (GR block) | `radar_cir_core.h` / `radar_sfd_core.h` / `radar_timing_core.h` | 合并进 **`RadarBurstProcessor`**，底层切换至共享复数 **`estimate_sync_cir()`** |
| `UwbCirWriter` + `CirUdpSink` (Python) | `apps/cir_udp_recv.py`（接收端保留） | **`CirOutputDispatcher`**（异步线程驱动 `Ucr5UdpCirSink` + `FileCirSink`） |
| `echo_cir_freq_plan.py` / `echo_cir_jam_plan.py` / `PeakAlignSink` | 纯算法参考在 `apps/echo_cir_*.py` | **`RadarControlLoop`**（在 burst 边界安全执行 `tune()` / `tune_tx_channel()` / 更新 `cal_delay_native`） |

### 5.2 双模式统一架构图

```
模式 A：Monostatic Timed Echo（单站自发自收，替代 x410_cg400_hrp_echo_cir*.py）
┌──────────────────────────────────────────────────────────────────────────────┐
│ Radio/Echo 线程 (独占 IRadioBurstBackend: UhdBurstBackend / FakeBurstBackend) │
│   1. 检查 burst 边界控制指令 (FreqPlan retune / JamPlan retune / cal_delay)   │
│   2. EchoGrid::next_schedule(now) → (t_tx, t_rx = t_tx - pre_guard)          │
│   3. backend->issue_rx() → backend->issue_tx() → backend->collect_result()   │
│   4. RX SC16 窗 + RadarBurstMeta 零拷贝提交至有界 RadarBurstPool              │
└───────────────────────────────────────┬──────────────────────────────────────┘
                                        │ （满则记 dropped_admission，绝不阻塞射频）
模式 B：Bistatic / Continuous RX Sensing（双站/被动感知，复用 UhdSc16Pipeline）
  ISc16StreamSource → ScheduledExtractorCore / TargetLockCore ─────────────────┘
                                        │
                                        ▼
┌──────────────────────────────────────────────────────────────────────────────┐
│ N 个 DSP Worker 线程 (Run-to-Completion，热路径零分配，复用 openuwb_rx 范式)  │
│   每 worker 私有 RadarBurstProcessor:                                        │
│     SC16→CF32 + RationalResampler{65_48|65_32}Core (native → 998.4 MS/s)     │
│     → [可选] SicUnified (强干扰场景感知前对消，fail-open)                      │
│     → radar_cir_one() → 共享复数 estimate_sync_cir()                         │
│       · Monostatic 默认 use_predicted_timing=true (锁定发送原点，抗碰撞)     │
│       · 可选 --require-sfd 启用 SFD+Timing 门控                              │
│       · 支持平均 CIR 或逐重复 CIR (repetition_index)                         │
│     → 产出统一复数 CirRecord 提交至保序输出队列                               │
└───────────────────────────────────────┬──────────────────────────────────────┘
                                        │
                                        ▼
┌──────────────────────────────────────────────────────────────────────────────┐
│ 异步 Output & Control 线程 (绝不阻塞 Radio/DSP 线程)                          │
│   ├─ Ucr5UdpCirSink  (非阻塞 UDP，100% 兼容 apps/cir_udp_recv.py 实时画图)    │
│   ├─ FileCirSink     (可选落盘 .ucr4 + .jsonl + summary.json)                │
│   ├─ PeakAlign       (可选闭环反馈 cal_delay_native 至 Radio 线程)           │
│   └─ Telemetry       (严格区分 echo_ok_hz / cir_ok_hz / udp_hz / tx_async)   │
└──────────────────────────────────────────────────────────────────────────────┘
```

### 5.3 与现有工具链的无缝兼容
1. **实时可视化**：`openuwb_radar --udp-host 127.0.0.1 --udp-port 9999` 直接对接现有 `apps/cir_udp_recv.py`，无需修改接收端。
2. **硬件 7 阶梯验证**：`openuwb_radar` 可通过 `--adapter-json` 或独立薄封装对接 `apps/x410_uwb_radar_validate.py --adapter external`，延续 `smoke → single → low-rate → soak → calibration → cable → ota` 阶梯验证契约。
3. **单一二进制覆盖原 4 套脚本**：通过 CLI/配置组合 `fixed`、`--freq-mode scan|manual`、`--jam-enable`、`--peak-target-tap`，不再维护多份 Python 胶水脚本。

---

## 6. 目录与 CMake 目标规划

```
include/openuwb/
  ├─ dsp/
  │    └─ sc16_quantize.h                 [新增] CF32 → SC16 量化/峰值控制/饱和计数
  ├─ phy/hrp/common/
  │    ├─ cir_record.h                    [新增] RX/Radar 统一复数 CirRecord 契约
  │    └─ sync_cir_core.h                 [新增] 共享无分配向量平均+稀疏相关复数 CIR 核
  ├─ radio/
  │    ├─ tx_burst_backend.h              [新增] ITxBurstBackend 纯 TX 抽象接口
  │    ├─ uhd_tx_backend.h                [新增] UhdTxBackend (仅 UWB_HAVE_UHD)
  │    ├─ fake_tx_backend.h               [新增] FakeTxBackend (无硬件 CI)
  │    └─ file_tx_sink_backend.h          [新增] FileTxSinkBackend (离线 .sc16 导出)
  └─ runtime/
       ├─ config.h                        [扩展] 补全 TxConfig / RadarConfig 校验契约
       ├─ tx_waveform_builder.h           [新增] 998.4 调制 + 48/65|32/65 重采样 + SC16
       ├─ tx_pipeline.h                   [新增] TxBurstScheduler / TxPipeline
       ├─ cir_sink.h                      [新增] ICirSink / Ucr5UdpCirSink / FileCirSink
       └─ monostatic_echo_pipeline.h      [新增] MonostaticEchoPipeline + RadarBurstProcessor + RadarControlLoop

apps/
  ├─ openuwb_tx/                          [新增] main.cc, tx_cli.{h,cc}, tx_session.{h,cc}, CMakeLists.txt
  └─ openuwb_radar/                       [新增] main.cc, radar_cli.{h,cc}, radar_session.{h,cc}, CMakeLists.txt
```

- **单域预设映射**：
  - `dev-tx`：构建 `openuwb_phy_hrp`（TX 子集）+ `openuwb_dsp` + `openuwb_radio` + `openuwb_tx_runtime` + `openuwb_tx`；运行 `qa_uwb_hrp_mod_core`、`qa_uwb_rational_resampler_m2a`、`qa_uwb_sc16_quantize`、`qa_uwb_tx_pipeline`。
  - `dev-radar`：构建 `openuwb_sensing` + `openuwb_radio` + `openuwb_runtime` + `openuwb_radar`；运行全部 `radar` / `echo` / `cir_sink` / `monostatic_echo_pipeline` QA。
  - `dev-rx`：保持现有快速闭环不变，验证 RX 复数 CIR 与既有解调逐位一致性。

---

## 7. 分阶段实施路线与验收门禁

### Phase 1：统一复数 CIR 契约 + TX 公共底座（纯软件/无硬件）
- **交付物**：
  1. `cir_record.h` + `sync_cir_core.h` / `uwb_sync_cir_core.cc`；在 `radar_cir_estimator.h` 与 `demod_softchips_payload.cc` 接入共享复数 CIR 核，保持既有 RX QA 零退化。
  2. `sc16_quantize.h` + `TxWaveformBuilder` + TX taps 安装规则（`tx_48_65.f32` / `tx_32_65.f32`）。
  3. `ITxBurstBackend` + `UhdTxBackend` + `FakeTxBackend` + `FileTxSinkBackend` + CMake `UWB_ENABLE_RADIO` 解耦。
- **验收门禁**：
  - 共享复数 CIR 单测：同参数下 RX 与 Radar 复数 `raw_taps` / `norm_taps` 逐位一致；热路径零堆分配。
  - `TxWaveformBuilder` 与现有 TWR M2-A 重采样/量化基线逐样点对齐。
  - `dev-avx2` `-L rx_sic` 与 `dev-tx` 全绿。

### Phase 2：`openuwb_tx` 应用落地与 TX→RX 软件闭环（`dev-tx`）
- **交付物**：`apps/openuwb_tx/`（CLI、timed/untimed/multi-TX/dry-run/file-export）。
- **验收门禁**：
  - `openuwb_tx` 不链接 `openuwb_sic` 与 RX runtime（`ldd` / CMake 目标图核验）。
  - **纯软件 TX→RX 端到端闭环**：`openuwb_tx --sink-file` 生成 737.28 MS/s SC16 周期波形 → `openuwb_rx --replay` 解调，FCS 100% 通过。
  - `FakeTxBackend` 覆盖 timed PRI 无漂移、分片 SOB/EOB 契约、过期跳槽与 `TxAsyncCounts` 统计。

### Phase 3：`MonostaticEchoPipeline` 与 `openuwb_radar` 基础版（`dev-radar`）
- **交付物**：
  1. `MonostaticEchoPipeline` + `RadarBurstPool` + `RadarBurstProcessor`（支持 737.28 MS/s 65/48 与 491.52 MS/s 65/32）。
  2. `ICirSink`（`Ucr5UdpCirSink` + `FileCirSink`）与 `apps/openuwb_radar/`（支持 `--mode monostatic|bistatic`、`--fake-backend`、`--replay`）。
- **验收门禁**：
  - `FakeBurstBackend` 环回多径延迟注入端到端 QA：验证复数 CIR 峰值位置、幅度、相位精确还原，且 `PipelineLedger` 账本不变式成立。
  - `Ucr5UdpCirSink` 发出报文经 `apps/cir_udp_recv.py`（`parse_datagram`）校验 100% 兼容，复数 `I/Q * cir_scale` 无损还原。
  - 同步为 `openuwb_rx` 预留（或可选接入）同一 `ICirSink` 复数 CIR 导出接口，验证 RX 与 Radar 可连向同一个 `cir_udp_recv.py`。

### Phase 4：高级 Radar 控制能力与跨预设门禁
- **交付物**：
  1. `RadarControlLoop`：`FreqPlan`（`fixed / scan / manual`）、双 TX 干扰 `JamPlan`（`tune_tx_channel` + `JamDelayRng` + preamble 重叠元数据）、`PeakAlign` 闭环 `cal_delay_native`。
  2. 对接 `apps/x410_uwb_radar_validate.py --adapter external`（脚本自测通过；真实上板验证留待硬件阶段执行）。
- **最终交付门禁**（按 `AGENTS.md`）：
  - `native-avx2`、`no-uhd`、`scalar-debug` 全量构建与全量 `ctest` 通过；
  - `native-avx512` 全量编译 0 错、0 重复强符号；
  - 临时前缀 `uwb_qa_native_install_consumer` 输出 `ALL OK`。
  - 明确区分软件/回放验收与硬件上板边界（未上板前不声明真实 RF 实测指标）。

---

## 8. 实施进展、标准解调收敛与下一轮续作清单（2026-12-05）

### 8.1 已完成并验收的里程碑（纯软件 / 回放 / Fake 后端，`UWB_HAVE_UHD=0`）

1. **Phase 1–4 基础架构落地与全预设验收**：
   - 完成统一复数 CIR 契约（`CirRecord` + `sync_cir_core`）、原生 TX 流水线（`openuwb_tx_runtime` + `openuwb_tx`）、单基地雷达流水线（`MonostaticEchoPipeline` + `openuwb_radar`）、统一 `ICirSink`（UCR5 复数 UDP / `.ucr4` / `.jsonl`）、`FreqPlan` / `JamPlan` / `PeakAlign` 控制器，以及 `openuwb_rx --cir-udp`。
   - 验证通过：`dev-tx` 6/6、`dev-radar` 20/20、`dev-rx` 60/60、`dev-avx2` 45/45、`no-uhd` / `scalar-debug` / `native-avx2` 89/89、`native-avx512` 271/271 编译、`uwb_qa_native_install_consumer` 输出 `ALL OK`。

2. **标准解调主链统一重构（已完成并验收）**：
   - `include/openuwb/phy/hrp/common/profile.h` & `lib/phy/hrp/uwb_demod_pipeline.cc`：新增 `Qm35825Profile::rx_cfo_locked_zero`（默认 `false`），开启后 `demodulate_one()` 跳过 Stage-2/3 CFO 估计并将 `cfo_hz` 锁为 `0.0`，保护单基地脉冲间相位相干性。
   - `lib/phy/hrp/uwb_demod_softchips_payload.cc`：修复 `estimate_cir()` 在非零 CFO（`fused_rotation`）下 `cir_raw_taps` 与 `raw_l2_norm` 缺少 `1/valid` 归一化的问题，保持 `cir_values` / `cir_filter_taps` / `cir_norm_taps` 逐位不变。
   - `include/openuwb/phy/hrp/common/sync_cir_core.h` & `lib/phy/hrp/uwb_sync_cir_core.cc`：补充 `UWB_API` 导出、可选 `cfo_hz` 折叠与非拥有缓冲区接口 `estimate_sync_cir_buffers()`；`include/openuwb/sensing/radar_cir_estimator.h` 中的 `estimate_radar_cir()` 与 `estimate_radar_cir_repetition()` 改为直接委托 `estimate_sync_cir_buffers()`。
   - `include/openuwb/runtime/uhd_sc16_pipeline.h` & `lib/runtime/scheduled_pipeline.cc`：新增 `ConsumerMode::CommDemod` / `SicAndDemod`、`demod_profile`、`cir_sink`、`cir_source_mode`（`BistaticSensing`），在 `emit_batch_unlocked()` 中严格按 `window_id` 顺序推送复数 `CirRecord`。
   - `include/openuwb/runtime/monostatic_echo_pipeline.h` & `lib/runtime/uwb_monostatic_echo_pipeline.cc`：`RadarBurstProcessor` 统一走 `65/48` 或 `65/32` 重采样 → 可选就地 fail-open `SicUnified` → `demodulate_one()`（`rx_cfo_locked_zero = true`、`SyncStrategy::Locked`、可选 `rx_stop_after_cir`）→ 基于已知 TX 零点 `tx_origin_work` 的 `cir::estimate_sync_cir()`（默认 fail-open、`require_sfd` 门控）；多 worker 通过连续 `commit_seq` 重排后按序提交。
   - `apps/openuwb_radar/radar_cli.cc` & `radar_session.cc`：新增 `--decode-payload on|off`、`--sic on|off`、`--sic-code/reps/sfd`，RX 窗长扩展覆盖完整帧（含 PHR + PSDU + FCS）。
   - **本轮验收**：`dev-radar` 20/20、`dev-rx` 60/60、`dev-tx` 6/6、`dev-avx2` `-L "rx_sic|sensing|radio_tx"` 45/45、CLI 单/双基地 `.ucr4`（`UCR5`、`tap_count=116`、`complex64`）校验全部通过。

---

### 8.2 第 3 轮：Bug 修复与双基地迁移至 `openuwb_rx` 机制（已完成并验收，纯软件 / 回放 / Fake 后端，`UWB_HAVE_UHD=0`）

1. **明确代码 Bug 修复（Bug 1–4）**：
   - **Bug 1（双 TX 干扰器零点与 RX 窗长）**：`JamPlanController` 新增 `sense_begin_native()` / `phys_tx_len_native()`，并在 `on_burst_boundary()` 中回填 `meta.sense_tx_offset_native = geom_.sense_begin`；`MonostaticEchoPipeline` 修正 `tx_rel_native = (meta.tx_ticks - meta.rx_ticks) + meta.sense_tx_offset_native`；`radar_session.cc` 先执行 `jam_ctrl->prepare()` 并按 `phys_tx_len_native()` 扩展 `rx_window_samples`。
   - **Bug 2（扫频冗余 `tune` 与 `manual` 交互）**：`radar_session.cc` 在 hook 外维护 `tuned_center_freq_hz`，仅当目标频点变化（`> 0.5 Hz`）时调用 `bkend.tune()`；`--freq-mode manual` 下新增 `poll(STDIN_FILENO, 100ms)` 读取线程喂给 `freq_ctrl.push_manual_command()` 并优雅 `join()`。
   - **Bug 3（SIC 配置完整传递）**：`MonostaticEchoPipeline`、`UhdSc16Pipeline`（`ConsumerMode::SicAndDemod`）与 `BistaticRxPipeline` 统一透传 `comm_code` / `sync_reps` / `sfd_mode` / `fit_skip_reps` / `fit_reps` / `ROI` / `sub-ROI` 并按需合成干扰模板，热路径按 `work_n` 钳位。
   - **Bug 4（双基地信号停机与平坦内存）**：`openuwb_radar --mode bistatic` 挂接 `SIGINT`/`SIGTERM` 到 `BistaticRxPipeline::request_stop()`，移除逐窗结果累积容器，改为有序发射 `ICirSink`。

2. **双基地雷达切换为 `openuwb_rx` 流式捕获与周期锁定机制**：
   - 新增 `include/openuwb/runtime/bistatic_rx_pipeline.h` 与 `lib/runtime/uwb_bistatic_rx_pipeline.cc`（纳入 `lib/runtime/CMakeLists.txt` 的 `if(UWB_ENABLE_RADAR)` 隔离分支，`UWB_ENABLE_RADAR=OFF` 不受影响）。
   - 复用 `ReplaySc16Source` / `UhdDeviceSc16Source`（可选 `FixedToneCancelSc16Source`）、2 的幂次 SC16 环形缓冲、`PreambleXcorrAcquisition`（按 `sync_repetitions` 自适应折叠参数，`holdoff_len = min(589824, pri_native/2)`，非 737.28 MS/s fail-closed）、`TargetLockCore`（`ACQUIRE -> VERIFY -> LOCKED -> HOLDOVER -> REACQUIRE`）+ `AutocorrGate`、`PacketSlotPool`、per-worker `65/48 → 可选就地 SIC → demodulate_one()`（`Acquire` / `Locked` 双 profile，其中 `locked_roi_samples` 默认 `256` 并夹紧至 `[64, 480]` 以保证进入 `stage_timing` 单符号窄窗口路径，`predicted_rel_work` 对齐 `65/48` 群延时）+ 带 `cfo_hz` 折叠的 `cir::estimate_sync_cir()` + 连续 `commit_seq = job.id - 1` 有序 `ICirSink` 发射。
   - `apps/openuwb_radar/radar_session.cc` 将 `--mode bistatic` 切换至 `BistaticRxPipeline` 并输出 `RADAR_BISTATIC_DONE`。

3. **新增单测与跨预设验证**：
   - `tests/unit/runtime/qa_uwb_radar_control.cc`：新增 `jam_plan_nonzero_delay_exposes_sense_offset`。
   - `tests/unit/runtime/qa_uwb_monostatic_echo_pipeline.cc`：新增 `monostatic_jam_nonzero_delay_keeps_cir_zero_point`、`monostatic_sic_code11_config_runs_cleanly`、`bistatic_rx_pipeline_blind_acquire_lock_cfo_and_cir_sink`（盲起点 `t0=123456`、6 burst、2 ms PRI、`+4000 Hz` CFO，验证 `Acquire -> Verify -> Locked`、6/6 FCS、`DEADBEEF`、有序 116-tap 复数 CIR）。
   - 验证通过：`dev-radar` 20/20、`dev-rx` 60/60（其中 `uwb_qa_uwb_fixed_tone_cancel_source.cc` 并发 `-j` 偶发竞争后单独复跑 1/1 通过）、`dev-tx` 6/6、`dev-avx2` `-L "rx_sic|sensing|radio_tx"` 45/45。
   - CLI 冒烟通过：单基地 `--fake-backend --pulses 3`（`cir_ok=3`）、双基地盲起点回放 `t0=100000` / `--pri-ms 2 --pulses 4`（`seeds=1 completed=4 cir_ok=4 fcs_ok=4 lock_state=locked`），两份 `.ucr4` 经 `apps/cir_udp_recv.py::parse_datagram()` 校验为 `version=5, tap_count=116, complex64`。
   - 注：上述验证均为纯软件 / 离线回放 / `FakeBurstBackend` 环境（`UWB_HAVE_UHD=0`），尚未开展 X410 上板实测；后续可选扩展：`.jsonl` 补写逐帧 `demod_status` / `fcs_pass` / `psdu_hex` / `cfo_hz` 与硬件联调。
