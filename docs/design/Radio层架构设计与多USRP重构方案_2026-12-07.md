# Radio 层架构设计与多 USRP 重构方案（2026-12-07）

## 1. 背景、现状诊断与设计目标

`openuwb_radio` 是全仓唯一允许链接 UHD 的硬件抽象层（Layer 1B），向上为 `openuwb_runtime` 提供连续流（`IRxStreamSource`）、突发发射（`ITxBurstSink`）与同步雷达回波（`ITrxEchoBackend`）三类 UHD-free 接口。

对当前 `include/openuwb/radio/` 与 `lib/radio/` 的全面巡检暴露出以下问题：

1. **P0 真机编译 Bug（51 处命名空间误替换）**：
   - `lib/radio/uhd_rx_stream_source.cc`（9 处）、`lib/radio/uhd_tx_burst_sink.cc`（12 处）、`lib/radio/uhd_trx_echo_backend.cc`（30 处）中，原生 `::uhd::` 类型（`usrp::multi_usrp`、`rx_streamer`、`tx_metadata_t`、`rx_metadata_t`、`async_metadata_t`、`stream_cmd_t`、`tune_request_t`、`time_spec_t`）被此前重构误改写为 `::radio::` / `radio::`。
   - 当前开发机在 `no-uhd` 模式下跳过编译，**一旦在带 UHD 的真机上启用 `ENABLE_UHD_BACKEND` 将直接编译失败**。
2. **设备所有权碎片化，无法共享同一 USRP**：
   - `UhdRxStreamSource`、`UhdTxBurstSink`、`UhdTrxEchoBackend` 各自持有独立 `multi_usrp::make()` 与独立配置/回读/调频代码，无法共享同一台物理 USRP 的时钟、PPS 与收发句柄（制约后续单机 TWR 与全双工感知）。
3. **采样率与硬件约束被 X410 硬编码锁死**：
   - `radio` 层多处直接调用 `support::is_supported_uhd_native_rate()`（仅允许 `737.28 MS/s` 与 `491.52 MS/s`），`monostatic_radar_engine.h` 硬编码 `kUhdRxSamplesPerCycle = 8`。
   - 实际测试中需要支持 **X410 / X440 / X310 / N310 / N320 / B210** 等多型号 USRP、不同频段（UWB Ch1/2/5/9 及 Sub-6GHz 实验频段）与不同采样率（除 `998.4 / 737.28 / 491.52 MS/s` 外，还需支持如 `245.76`、`122.88`、`200`、`100`、`61.44`、`30.72 MS/s` 等中低速采集与回放验证）。
4. **RX Overflow 时间轴漂移与异步监控重复**：
   - `UhdRxStreamSource::read_samples()` 在 `ERROR_CODE_OVERFLOW` 时写死 `gap_samples = 0` 且继续 `current_sample_abs += num_rx`，一次丢包即导致整条样本时间轴永久偏移；同时 `open()` 缺少严格采样率回读校验。
   - `UhdTxBurstSink` 与 `UhdTrxEchoBackend` 各复制了一套 100ms 轮询 `recv_async_msg` 线程与队列。
5. **公共头文件膨胀与遗留债**：
   - `fake_trx_echo_backend.h`（813 行）、`fake_tx_burst_sink.h`（281 行）、`echo_multitx.h`（748 行）、`uhd_config.h`（616 行）在公共头堆积过多实现；`uhd_trx_echo_backend.h` 残留已过期的 M1/M2 过渡 SFINAE（`multitx_detail::has_tx_channels`）；`uhd_rx_stream_source.cc` 混入未使用的 `<volk/volk.h>`、`<immintrin.h>`、`<filesystem>`；`lib/radio/uwb_uhd_dry_run.cc` 为可执行工具源码而非库源码。

**设计目标**：融合 **srsRAN Project（`lib/radio/uhd/`）** 的 Session/Gateway 解耦与硬件能力抽象，以及 **OAI（`targets/ARCH/USRP/`）** 的整数样本时间基、Overflow 真实样本跳变恢复与型号延时标定思路，构建轻量、零额外拷贝、UHD 完全隔离的 UWB 多机多频多采样率 `radio` 架构。

---

## 2. 架构总览：融合 srsRAN 与 OAI 的三层模型

```mermaid
flowchart TD
    Cfg["RadioDeviceConfig + RadioTransportTuning"] --> Session["UhdDeviceSession (唯一 multi_usrp::sptr)"]
    Session --> Caps["RadioDeviceCapabilities (型号 / MCR / 真实采样率 / SPC / 延时)"]
    Session --> Async["UhdTxAsyncMonitor (单线程 async_metadata_t 分发)"]
    Session --> RxGw["UhdRxStreamSource (IRxStreamSource)"]
    Session --> TxGw["UhdTxBurstSink (ITxBurstSink)"]
    Session --> EchoGw["UhdTrxEchoBackend (ITrxEchoBackend)"]
    Async --> TxGw
    Async --> EchoGw
```

### 分层职责边界（`radio` vs `dsp`/`phy_hrp`/`runtime`）

- **`openuwb_radio`（硬件传输层）**：
  - 接受任意合法正采样率 `sample_rate_hz > 0` 与任意合法中心频点 `center_freq_hz >= 0`；
  - 负责与物理 USRP 协商 `master_clock_rate`、配置采样率/频点/增益/天线/时钟源，并执行**严格回读校验**；
  - 通过 `RadioDeviceCapabilities` 向上暴露设备的真实能力（型号、实测采样率、MCR、RX `samples_per_cycle`、`max_packet_samples`、硬件延时偏移）。
- **`openuwb_dsp` / `openuwb_phy_hrp` / `openuwb_runtime`（基带与调度层）**：
  - 根据 `RadioDeviceCapabilities::actual_sample_rate_hz` 与目标工作采样率（默认 `998.4 MS/s`），显式选择重采样内核（如 `1/1` 直通、`65/48`、`65/32`、未来扩展的 `65/16` 或通用有理/任意比路径），或在不支持该采样率时明确 fail-closed；
  - 根据 `RadioDeviceCapabilities::rx_samples_per_cycle` 对齐突发接收窗（不再假定所有设备都是 X410 的 8 样点周期）。

---

## 3. 多 USRP 型号、多频段与多采样率能力抽象

### 3.1 多型号 USRP 能力参考矩阵

| 型号 (`RadioDeviceModel`) | 典型 `master_clock_rate` | 典型可用采样率 (`MS/s`) | RX `samples_per_cycle` | 频率范围参考 | 硬件收发固定延时标定（参考 OAI） |
|---|---|---|---|---|---|
| `X410` | `245.76` / `250` / `491.52` / `3072`（取决于 FPGA 镜像） | `737.28`、`491.52`、`245.76`、`122.88` | **8** | `1 MHz – 7.2 GHz`（含 UWB Ch1–Ch9） | 按采样率查表或实测标定 |
| `X440` | `125`–`4000 MHz`（宽带直采） | `998.4`、`499.2`、`245.76`、`122.88` 等 | 视端口/镜像而定（读取或按型号配置） | `30 MHz – 4 GHz`（外接/混频可扩展） | 按采样率查表 |
| `X310` | `200` / `184.32` / `120 MHz` | `200`、`100`、`50`、`184.32`、`92.16` | **1**（标准对齐） | `10 MHz – 6 GHz`（UBX/CBX） | 参考 OAI X300/X310 经验表 |
| `N310` / `N320` | `122.88` / `125` / `153.6` / `245.76 MHz` | `122.88`、`153.6`、`245.76`、`61.44` | **1** | `10 MHz – 6 GHz` / `3 MHz – 6 GHz` | 按 MCR/采样率查表 |
| `B210` | 动态可配（最高 `61.44 MHz`） | `61.44`、`30.72`、`15.36` | **1** | `70 MHz – 6 GHz` | 参考 OAI B210 `usrp_time_offset` 表 |
| `Generic` | 设备默认 / 用户显式指定 | 任意正采样率 | 默认 **1** | 依赖子板 | `0`（除非显式标定） |

### 3.2 `RadioDeviceCapabilities` 与传输调优结构

在 `include/openuwb/radio/radio_device_config.h`（UHD-free）中定义统一能力与传输配置：

```cpp
enum class RadioDeviceModel : uint8_t {
    AutoDetect = 0, // 由设备 mboard/product 字符串自动识别
    X410,
    X440,
    X310,
    N310,
    N320,
    B210,
    Generic,
};

struct RadioTransportTuning {
    size_t spp = 0;                 // 0 = 使用 UHD 默认；>0 传入 stream_args.args["spp"]
    size_t recv_frame_size = 0;     // 0 = 默认；如 8000 / 8192 用于高吞吐 DPDK/UDP
    size_t num_recv_frames = 0;     // 0 = 默认
    size_t send_frame_size = 0;     // 0 = 默认
    size_t num_send_frames = 0;     // 0 = 默认
};

struct RadioDeviceCapabilities {
    RadioDeviceModel model = RadioDeviceModel::Generic;
    std::string product_name;       // e.g. "x410", "x310", "b210"
    double master_clock_rate_hz = 0.0;
    double actual_rx_rate_hz = 0.0;
    double actual_tx_rate_hz = 0.0;
    size_t rx_samples_per_cycle = 1; // X410=8, 其他通常=1；由设备模型或配置解析
    size_t rx_max_num_samps = 0;     // rx_stream->get_max_num_samps()
    size_t tx_max_num_samps = 0;     // tx_stream->get_max_num_samps()
    int64_t tx_rx_delay_ticks = 0;   // 硬件固有 TX->RX 环回延时偏置（ticks）
};
```

### 3.3 严格回读与 Fail-Closed 策略

- **采样率回读**：默认 `allow_rate_coercion = false`。`UhdDeviceSession` 设置 `master_clock_rate`（若显式指定）、`rx_rate` / `tx_rate` 后立即回读；当 `rate_matches_strict(req, actual, rate_tol_rel)` 失败时，直接 fail-closed 报错并列出实际回读值，杜绝 UHD 静默降频导致时间栅格与重采样比错位。
- **频点回读**：各通道 `set_rx_freq` / `set_tx_freq` 后校验 `std::abs(actual - req) <= freq_tol_hz`（如 NCO/LO 步进容差）。
- **外部同步锁定**：当 `clock_source` 或 `time_source` 为 `"external"` / `"gpsdo"` 时，在 `prepare()` / `open()` 中轮询等待 `ref_locked`（有界超时），超时 fail-closed。

---

## 4. 融合 srsRAN 与 OAI 的 4 项核心机制

### 4.1 共享 `UhdDeviceSession`（借鉴 srsRAN `radio_session`）

- 将 `multi_usrp::sptr` 封装到私有 `lib/radio/uhd/uhd_device_session.{h,cc}`，对外通过 `std::shared_ptr<UhdDeviceSession>`（或工厂构造）在 `UhdRxStreamSource`、`UhdTxBurstSink`、`UhdTrxEchoBackend` 之间共享。
- **单机 RX+TX 同享**：当同一块 USRP 需要同时运行 TX 与 RX（如 TWR 节点或带外监听）时，仅构造一次 `multi_usrp`，共享同一 `time_spec` 时间基与时钟/PPS，消除双倍打开开销与端口抢占冲突。

### 4.2 整数 Tick 时间基与 RX Overflow 真实 Gap 恢复（借鉴 OAI `trx_read`）

- 现状：`UhdRxStreamSource` 在遇到 `ERROR_CODE_OVERFLOW` 时令 `gap_samples = 0`，且 `current_sample_abs += num_rx`，导致后续所有锁相环与 ScheduledRx 窗口错位。
- 改进（热路径 0 分配）：
  - 基于 `actual_rx_rate_hz` 追踪 `expected_next_ticks`；
  - 每次 `recv()` 返回带 `md.has_time_spec` 的数据包时，换算硬件整数 tick `pkt_ticks = ticks_from_time_parts(full, frac, actual_rate)`；
  - 若 `md.error_code == ERROR_CODE_OVERFLOW` 或 `pkt_ticks > expected_next_ticks`：计算 `gap = pkt_ticks - expected_next_ticks`，回填 `meta.is_gap = true`、`meta.gap_samples = gap`，并将 `current_sample_abs` 与 `expected_next_ticks` 推进 `gap + num_rx`；
  - 注意：`UhdRxStreamSource::open()` 中仅在首包前同步锚点，兼容连续流与定时突发两种模式。

### 4.3 共享 `UhdTxAsyncMonitor`（借鉴 srsRAN `radio_notification_handler`）

- 将 `UhdTxBurstSink` 与 `UhdTrxEchoBackend` 中重复的 `recv_async_msg` 轮询线程抽入 `lib/radio/uhd/uhd_tx_async_monitor.{h,cc}`：
  - 单条后台线程阻塞拉取 `tx_stream->recv_async_msg(md, 0.1)`；
  - 无锁更新 `TxAsyncCounts` 原子计数器（`ack`/`underflow`/`seq_error`/`time_error`/`unmatched`/`dropped`）；
  - 仅在有界环形缓冲内记录非 ack 异常事件供 `collect_result()` / `wait_burst_ack()` 按 `tx_ticks` 匹配归因。

### 4.4 统一多通道零拷贝片段视图与 `spp` / EOB 优化（借鉴 srsRAN + OAI）

- **统一片段视图**：消除 `TxCommand` / `TxSendRequest` 中 `fragments`（单通道）与 `multi_fragments`（多通道）双字段并存导致的循环双分支，统一使用轻量非拥有视图（`channel_count == 1` 与 `N` 共用同一无分支内循环，保持指针数组栈上分配、零堆分配）。
- **`spp` 与包长对齐**：暴露 `rx_max_num_samps` / `tx_max_num_samps`，并在流参数中透传 `spp`、`recv_frame_size`、`num_recv_frames`、`send_frame_size`。
- **可选末包直带 EOB（Phase R-C 真机验证项）**：提供开关控制“末分片完整发送时是否直接置 `md.end_of_burst = true`（省去额外一次零长度 EOB `send()` 系统调用）”，保留现行“零长度 EOB 包”作为默认/回退路径，待 X410 真机 ABBA 验证后切换默认。

### 4.5 明确不照搬的设计

- **不照搬 OAI 的 C 函数指针表 + `dlopen`**：OpenUWB 现有的 C++ 纯虚接口 + PIMPL + `UWB_HAVE_UHD` 编译隔离更安全且零间接分支意外风险。
- **不照搬 srsRAN 的 `task_executor` 与重型控制面分层**：保持 `radio` 层纯传输与线程无关性，调度策略继续留在 `openuwb_runtime`。

---

## 5. 目标目录结构与公共头文件清理

```text
include/openuwb/radio/
├── radio_device_config.h       # 新增(UHD-free)：RadioDeviceModel / RadioTransportTuning / RadioDeviceCapabilities
├── rx_stream_source.h          # IRxStreamSource + StreamReadMeta
├── tx_burst_sink.h             # ITxBurstSink + TxBurstConfig + 统一 TxSendRequest
├── trx_echo_backend.h          # ITrxEchoBackend + TxCommand / RxCommand / BurstResult
├── echo_multitx.h              # 精简多通道辅助，移除冗余实现体
├── uhd_config.h                # 精简：UHD ABI 常量、状态映射与校验（去重）
├── uhd_rx_stream_source.h      # UhdRxStreamSource (PIMPL，支持共享 UhdDeviceSession)
├── uhd_tx_burst_sink.h         # UhdTxBurstSink (PIMPL，支持共享 UhdDeviceSession)
├── uhd_trx_echo_backend.h      # UhdTrxEchoBackend (删除过期 M1/M2 SFINAE)
├── file_tx_burst_sink.h
├── fake_tx_burst_sink.h        # 仅保留声明（实现拆入 lib/radio/fake_tx_burst_sink.cc）
└── fake_trx_echo_backend.h     # 仅保留声明（实现拆入 lib/radio/fake_trx_echo_backend.cc）

lib/radio/
├── CMakeLists.txt
├── file_tx_burst_sink.cc
├── fake_tx_burst_sink.cc       # 新增：从头文件拆出实现
├── fake_trx_echo_backend.cc    # 新增：从头文件拆出实现
├── uhd_rx_stream_source.cc     # 修复 ::uhd::，去无用头，补严格回读与真实 gap 计算
├── uhd_tx_burst_sink.cc        # 修复 ::uhd::，复用 UhdDeviceSession 与 UhdTxAsyncMonitor
├── uhd_trx_echo_backend.cc     # 修复 ::uhd::，复用 UhdDeviceSession 与 UhdTxAsyncMonitor
└── uhd/                        # 私有内部目录（对外 0 暴露）
    ├── uhd_device_session.h/.cc
    └── uhd_tx_async_monitor.h/.cc

tools/
└── uwb_uhd_dry_run.cc          # git mv 自 lib/radio/uwb_uhd_dry_run.cc（消除非库源码与 uwb_ 前缀）
```

---

## 6. 分阶段实施路线与验证边界

| 阶段 | 范围与内容 | 验证方式与环境边界 |
|---|---|---|
| **Phase R-A（P0 — 修 Bug 与清债）** | 修复 51 处 `::radio:: -> ::uhd::`；`check_layer_boundaries.py` 新增 UHD 误替换守卫；删 `uhd_rx_stream_source.cc` 无用 `<volk/volk.h>`/`<immintrin.h>`；删 `uhd_trx_echo_backend.h` 过期 SFINAE；`uwb_uhd_dry_run.cc` 迁至 `tools/`；Fake 后端实现拆出 `.cc`。 | **纯软件/编译全闭环**：`no-uhd`、`native-avx2`、`scalar-debug`、`install_consumer`；如开发机无 UHD，可额外做轻量头文件/语法自检。 |
| **Phase R-B（P1 — 多机/多率/Session 抽象）** | 引入 `RadioDeviceCapabilities`、`RadioDeviceModel` 与 `RadioTransportTuning`；解耦 `radio` 层对 `737.28/491.52 MS/s` 与 `SPC=8` 的硬编码（下放采样率白名单校验到具体重采样器消费者）；抽取私有 `UhdDeviceSession` 与 `UhdTxAsyncMonitor`；统一单/多通道片段视图。 | **纯软件 + Mock 全闭环**：覆盖多采样率/多型号能力 Mock 单测（`FakeTrxEchoBackend` / `FakeTxBurstSink`）、`check_layer_boundaries.py` 与全预设门禁。 |
| **Phase R-C（P2 — 热路径调优与实机标定）** | `UhdRxStreamSource` 真实 Overflow `gap_samples` 推进；`spp`/frame_size 参数调优；可选末包直带 EOB 开关；X410 / X440 / X310 / B210 等真机 `tx_rx_delay_ticks` 标定。 | **须上板验证**：在真实 USRP 环境下串行 ABBA 对比吞吐、Overflow 恢复与 ToA/CIR 稳定性。 |

---

## 7. 待拍板决策（默认推荐 `A / A / A`）

1. **实施节奏**：
   - **A（推荐）**：分两步先落地 **Phase R-A + Phase R-B**（纯软件 + Mock 可完整闭环验证并合入 `main`），**Phase R-C** 的 Overflow 时间基恢复、EOB 优化与硬件延时标定留待真机上板窗口逐项实测。
   - **B**：仅先做 **Phase R-A**（修 51 处 Bug 与头实现分离），`UhdDeviceSession` 与多采样率能力留待后续。
2. **`radio` 层采样率约束解耦方式**：
   - **A（推荐）**：`radio` 层放开为“任意合法正采样率 + 严格回读校验”，把“当前支持的重采样率集合（`737.28`/`491.52` 及未来扩展）”明确留在 `dsp` / `phy_hrp` / `runtime` 消费端检查。
   - **B**：仍由 `radio` 层维护采样率白名单（每次新增采样率都要改 `radio` 校验）。
3. **Fake 测试后端文件拆分**：
   - **A（推荐）**：将 `fake_trx_echo_backend.h`（813 行）与 `fake_tx_burst_sink.h`（281 行）拆成声明头文件 + `lib/radio/fake_*.cc` 编译进 `openuwb_radio`，大幅降低全仓 QA 编译耗时。
   - **B**：保持 header-only 不动。
