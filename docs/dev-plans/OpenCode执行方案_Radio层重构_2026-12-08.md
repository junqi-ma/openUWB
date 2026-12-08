# OpenCode 多 Subagent 执行方案：Radio 层重构与多 USRP 能力统一（Phase R-A + R-B，2026-12-08）

## 1. 文档信息与重构目标

- **目标域**：Layer 1B `openuwb::radio`（`include/openuwb/radio/`、`lib/radio/`），同步更新 `lib/CMakeLists.txt`、`tools/check_layer_boundaries.py`、`tests/unit/radio/` 与 `tests/integration/install_consumer/`。
- **前置基线**：`main`（`f275b0c`），独立分支 `refactor/radio-multi-usrp`。
- **依据设计**：[Radio层架构设计与多USRP重构方案_2026-12-07.md](docs/Radio层架构设计与多USRP重构方案_2026-12-07.md)。

### 1.1 已拍板的三项核心决策（`A / A / A`）

1. **实施范围（Phase R-A + Phase R-B）**
   - **Phase R-A（P0 真机编译 Bug 与清债）**：修复 `lib/radio/{uhd_rx_stream_source,uhd_tx_burst_sink,uhd_trx_echo_backend}.cc` 中 51 处 `::radio::` 误替换为 `::uhd::`；在 `tools/check_layer_boundaries.py` 增补 `[UHDNS]` 门禁；移除 `uhd_rx_stream_source.cc` 无用 `<volk/volk.h>`/`<immintrin.h>`/`<filesystem>`；清理 `uhd_trx_echo_backend.h` 与 `uwb_uhd_dry_run.cc` 中过期的 M1/M2 过渡 SFINAE（`multitx_detail`、`configured_tx_channel_count`、`assign_tx_channels`）；将 `lib/radio/uwb_uhd_dry_run.cc` 迁移至 `tools/uwb_uhd_dry_run.cc`。
   - **Phase R-B（多 USRP 能力抽象与 Session/Async 收口）**：引入 `RadioDeviceModel` / `RadioTransportTuning` / `RadioDeviceCapabilities`，在私有目录 `lib/radio/uhd/` 抽取 `UhdDeviceSession` 与 `UhdTxAsyncMonitor`，并统一通道分片发送视图。
   - **Phase R-C 延后**：RX Overflow 真实 `gap_samples` 推进、可选末包直带 EOB、多 USRP 型号延时表实测标定留待真机上板窗口验证。
2. **采样率约束解耦**
   - `openuwb::radio` 层（`validate_tx_burst_config`、`validate_uhd_burst_backend_config`、`FileTxBurstSink`）放开为任意合法有限正采样率（`std::isfinite(rate) && rate > 0.0`）+ 硬件严格回读校验。
   - **保持 `support::is_supported_uhd_native_rate()` 及其在 `dsp` / `phy_hrp` / `runtime` / `twr` 中的既有校验与 QA 断言完全不变**。
3. **Fake 测试后端声明/实现分离**
   - 将 `include/openuwb/radio/fake_trx_echo_backend.h`（813 行）与 `fake_tx_burst_sink.h`（281 行）的实现体拆出至 `lib/radio/fake_trx_echo_backend.cc` 与 `lib/radio/fake_tx_burst_sink.cc`，编译进 `openuwb_radio`（类与方法标注 `UWB_API`，且保持 `include/openuwb/CMakeLists.txt` 的安装排除规则不变）。

### 1.2 硬性约束与边界红线

- **UHD 隔离边界**：只有 `openuwb_radio` 可链接 `UHD::UHD`；除带 `#ifndef UWB_HAVE_UHD` 守卫的 `uhd_trx_echo_backend.h` / `uhd_tx_burst_sink.h` 外，其余所有公共头 100% UHD-free；`lib/radio/uhd/*` 仅为私有实现，严禁导出到 `include/`。
- **构建与环境约定**：禁止 `-march=native`；所有 `cmake` / `ctest` 命令统一使用 `env -u LD_LIBRARY_PATH`。
- **真机未验证边界**：若执行环境无 UHD，Phase R-B 的 UHD 相关代码须经过静态审查与 `[UHDNS]` 门禁扫描，并在提交信息中明确注明“UHD 启用路径未在无 UHD 机器实编，待带 UHD 真机核验”。

---

## 2. 目标目录结构与文件/符号映射

### 2.1 目标目录结构

```text
include/openuwb/radio/
├── radio_device_config.h       # 新增(UHD-free)：RadioDeviceModel / RadioTransportTuning / RadioDeviceCapabilities
├── rx_stream_source.h          # IRxStreamSource 新增 default capabilities()
├── tx_burst_sink.h             # ITxBurstSink 新增 default capabilities()；validate_tx_burst_config 放开正采样率
├── trx_echo_backend.h          # ITrxEchoBackend 新增 default capabilities()
├── echo_multitx.h
├── uhd_config.h                # validate_uhd_backend_config 放开正采样率 + 校验 RadioTransportTuning/master_clock_rate_hz
├── uhd_rx_stream_source.h
├── uhd_tx_burst_sink.h
├── uhd_trx_echo_backend.h      # 移除 multitx_detail / configured_tx_channel_count / assign_tx_channels
├── file_tx_burst_sink.h
├── fake_tx_burst_sink.h        # 仅保留声明（UWB_API）
└── fake_trx_echo_backend.h     # 仅保留声明（UWB_API）

lib/radio/
├── CMakeLists.txt              # 注册 fake_tx_burst_sink.cc、fake_trx_echo_backend.cc；UHD 下追加 uhd/*.cc
├── file_tx_burst_sink.cc       # 放开正采样率校验
├── fake_tx_burst_sink.cc       # 新增：从 fake_tx_burst_sink.h 拆出实现
├── fake_trx_echo_backend.cc    # 新增：从 fake_trx_echo_backend.h 拆出实现
├── uhd_rx_stream_source.cc     # 修 ::uhd::；去无用 volk/immintrin/filesystem；用 UhdDeviceSession；补严格回读
├── uhd_tx_burst_sink.cc        # 修 ::uhd::；复用 UhdDeviceSession 与 UhdTxAsyncMonitor
├── uhd_trx_echo_backend.cc     # 修 ::uhd::；复用 UhdDeviceSession 与 UhdTxAsyncMonitor；去 multitx_detail
└── uhd/                        # 新增私有实现目录
    ├── uhd_device_session.h/.cc
    └── uhd_tx_async_monitor.h/.cc

tools/
└── uwb_uhd_dry_run.cc          # git mv 自 lib/radio/uwb_uhd_dry_run.cc（清理 multitx_detail 过渡注释/镜像）

tests/unit/radio/
└── qa_uwb_radio_capabilities.cc # 新增：多型号识别 / SPC / 传输调优 / 任意正采样率校验 QA
```

### 2.2 新旧文件 / 符号映射表

| 旧文件 / 符号 | 新文件 / 符号 | 备注 |
|---|---|---|
| `radio::usrp::...` / `::radio::tx_metadata_t` 等 51 处误替换 | `::uhd::usrp::...` / `::uhd::tx_metadata_t` 等 | P0 真机编译 Bug 修复 |
| `support::is_supported_uhd_native_rate` 在 `radio/` 校验 | `std::isfinite(rate) && rate > 0.0` + 严格硬件回读 | `dsp`/`phy_hrp`/`runtime`/`twr` 校验保持不变 |
| `multitx_detail::has_tx_channels` / `configured_tx_channel_count` / `assign_tx_channels` | 删除（`UhdBurstBackendConfig::tx_channels` 已稳定） | 同步清理 `uhd_trx_echo_backend.{h,cc}` 与 `uwb_uhd_dry_run.cc` |
| `lib/radio/uwb_uhd_dry_run.cc` | `tools/uwb_uhd_dry_run.cc` | 同步 `lib/CMakeLists.txt` |
| `fake_trx_echo_backend.h` / `fake_tx_burst_sink.h` 内联实现 | `lib/radio/fake_*.cc` | 标注 `UWB_API`，维持 install EXCLUDE 契约 |
| 各 backend 独立 `multi_usrp` + async 轮询 | `lib/radio/uhd/uhd_device_session.*` + `uhd_tx_async_monitor.*` | 私有实现，支持共享 `UhdDeviceSession` |

---

## 3. 精确公共 API 契约与门禁规则

### 3.1 `include/openuwb/radio/radio_device_config.h`（UHD-free）

- 包含 `<openuwb/support/api.h>`。
- 定义：
  - `enum class RadioDeviceModel : uint8_t { AutoDetect = 0, X410, X440, X310, N310, N320, B210, Generic };`
  - `struct RadioTransportTuning { size_t spp = 0; size_t recv_frame_size = 0; size_t num_recv_frames = 0; size_t send_frame_size = 0; size_t num_send_frames = 0; };`
  - `struct RadioDeviceCapabilities { RadioDeviceModel model = RadioDeviceModel::Generic; std::string product_name; double master_clock_rate_hz = 0.0; double actual_rx_rate_hz = 0.0; double actual_tx_rate_hz = 0.0; size_t rx_samples_per_cycle = 1; size_t rx_max_num_samps = 0; size_t tx_max_num_samps = 0; int64_t tx_rx_delay_ticks = 0; };`
  - 辅助函数：`detect_radio_device_model(const std::string& product)`、`default_rx_samples_per_cycle(RadioDeviceModel)`、`validate_radio_transport_tuning(const RadioTransportTuning&, std::string* error = nullptr)`。

### 3.2 三个 Gateway 抽象接口与配置扩展

- `IRxStreamSource`、`ITxBurstSink`、`ITrxEchoBackend` 各自新增带默认实现的虚方法：
  ```cpp
  virtual RadioDeviceCapabilities capabilities() const { return RadioDeviceCapabilities{}; }
  ```
- `TxBurstConfig`、`UhdBurstBackendConfig`、`UhdDeviceSourceConfig`（若适用）补充可选配置字段（均设安全默认值，不破坏现有聚合/默认构造）：
  - `RadioDeviceModel device_model = RadioDeviceModel::AutoDetect;`
  - `double master_clock_rate_hz = 0.0;`（`0.0` 表示交由设备默认）
  - `bool allow_rate_coercion = false;`（默认严格回读 fail-closed）
  - `RadioTransportTuning transport;`
- `validate_tx_burst_config()` / `validate_uhd_backend_config()` / `FileTxBurstSink`：将采样率检查放开为 `std::isfinite(rate) && rate > 0.0`，并校验 `master_clock_rate_hz >= 0.0` 与 `transport`。

### 3.3 `tools/check_layer_boundaries.py` 新增 `[UHDNS]` 门禁

- 扫描 `include/openuwb/` 与 `lib/` 的非注释代码行，禁止出现误替换的 UHD 命名空间引用：
  ```python
  UHD_MISPLACED_NS_RE = re.compile(
      r"\bradio::(?:usrp|rx_streamer|tx_streamer|rx_metadata_t|tx_metadata_t|"
      r"async_metadata_t|stream_args_t|stream_cmd_t|tune_request_t|time_spec_t)\b"
  )
  ```
- 跳过 `//`、`/* */` 注释与字符串字面量，防止注释或报错信息误触发。

---

## 4. 多 Subagent 编排方案（Wave 0 → Wave 3）

### 4.1 执行拓扑

```mermaid
flowchart TD
    W0["Wave 0: Coordinator 基线检查与分支隔离"] --> W1A["Wave 1A: radio-capabilities-and-config"]
    W0 --> W1B["Wave 1B: radio-fake-split-and-dryrun"]
    W1A --> W2A["Wave 2A: radio-uhd-session-and-p0-fix"]
    W1B --> W2A
    W1A --> W2B["Wave 2B: gates-tests-install"]
    W1B --> W2B
    W2A --> W3["Wave 3: Coordinator 全仓扫描、门禁与验收"]
    W2B --> W3
```

### 4.2 严格文件所有权矩阵（同 Wave 零冲突）

| Wave / Subagent | 独占可写文件 / 目录 | 禁止触碰 |
|---|---|---|
| **Wave 0 (Coordinator)** | 无修改，切分支 `refactor/radio-multi-usrp` 并验证基线 | — |
| **Wave 1A (`radio-capabilities-and-config`)** | `include/openuwb/radio/{radio_device_config.h,rx_stream_source.h,tx_burst_sink.h,trx_echo_backend.h,uhd_config.h}`、`lib/radio/file_tx_burst_sink.cc` | `fake_*`、`uhd_*`、`tools/`、`tests/`、`CMakeLists.txt` |
| **Wave 1B (`radio-fake-split-and-dryrun`)** | `include/openuwb/radio/{fake_trx_echo_backend.h,fake_tx_burst_sink.h}`、`lib/radio/{fake_trx_echo_backend.cc,fake_tx_burst_sink.cc,CMakeLists.txt}`、`lib/radio/uwb_uhd_dry_run.cc -> tools/uwb_uhd_dry_run.cc`、`lib/CMakeLists.txt` | `uhd_*`、`radio_device_config.h`、`tests/`、`tools/check_layer_boundaries.py` |
| **Wave 2A (`radio-uhd-session-and-p0-fix`)** | `include/openuwb/radio/{uhd_rx_stream_source.h,uhd_tx_burst_sink.h,uhd_trx_echo_backend.h}`、`lib/radio/{uhd_rx_stream_source.cc,uhd_tx_burst_sink.cc,uhd_trx_echo_backend.cc}`、`lib/radio/uhd/*` | `fake_*`、`tools/`、`tests/`、`lib/radio/CMakeLists.txt`（由 1B 预留或 Coordinator 收口） |
| **Wave 2B (`gates-tests-install`)** | `tools/check_layer_boundaries.py`、`tests/unit/radio/qa_uwb_radio_capabilities.cc`、`tests/CMakeLists.txt`、`tests/integration/install_consumer/run_native_install_consumer.sh` | `include/`、`lib/`、`apps/` |
| **Wave 3 (Coordinator)** | 全仓扫描、门禁、快闭环与跨预设验收（如 `lib/radio/CMakeLists.txt` 需补 `uhd/*.cc` 可由 Wave 1B 预先按 `UWB_HAVE_UHD` 条件加入） | — |

---

### 4.3 各 Wave 具体 Task Brief

#### Wave 0：Coordinator 基线确认与分支隔离
```sh
git checkout -b refactor/radio-multi-usrp
git status -sb
python3 tools/check_layer_boundaries.py
```

#### Wave 1A：`radio-capabilities-and-config`
- **任务**：
  1. 新建 `include/openuwb/radio/radio_device_config.h`，实现 `RadioDeviceModel`、`RadioTransportTuning`、`RadioDeviceCapabilities`、`detect_radio_device_model`、`default_rx_samples_per_cycle`、`validate_radio_transport_tuning`。
  2. 更新 `rx_stream_source.h`、`tx_burst_sink.h`、`trx_echo_backend.h`：为三个纯虚基类增加默认 `capabilities() const`。
  3. 更新 `tx_burst_sink.h`（`validate_tx_burst_config`）、`uhd_config.h`（`validate_uhd_backend_config`）与 `lib/radio/file_tx_burst_sink.cc`：将采样率校验改为任意有限正采样率，并扩展 `TxBurstConfig` / `UhdBurstBackendConfig` 可选设备模型、MCR、强制回读开关与传输调优字段。

#### Wave 1B：`radio-fake-split-and-dryrun`
- **任务**：
  1. 将 `fake_trx_echo_backend.h` 与 `fake_tx_burst_sink.h` 的方法体拆入 `lib/radio/fake_trx_echo_backend.cc` 与 `lib/radio/fake_tx_burst_sink.cc`（类标 `UWB_API` 保证共享库符号导出）；重写 `capabilities()` 返回基于配置的 `RadioDeviceCapabilities`。
  2. `git mv lib/radio/uwb_uhd_dry_run.cc tools/uwb_uhd_dry_run.cc`，删除其中关于 `multitx_detail::has_tx_channels` / `assign_tx_channels` 的过渡注释；更新 `lib/CMakeLists.txt` 指向 `../tools/uwb_uhd_dry_run.cc`。
  3. 更新 `lib/radio/CMakeLists.txt`：加入 `fake_trx_echo_backend.cc`、`fake_tx_burst_sink.cc`，并在 `if(UWB_HAVE_UHD)` 中加入 `uhd/uhd_device_session.cc`、`uhd/uhd_tx_async_monitor.cc`（在 Wave 2A 创建完成后统一编译）。

#### Wave 2A：`radio-uhd-session-and-p0-fix`
- **任务**：
  1. 新建私有 `lib/radio/uhd/uhd_device_session.{h,cc}` 与 `lib/radio/uhd/uhd_tx_async_monitor.{h,cc}`：封装唯一 `::uhd::usrp::multi_usrp::sptr`、MCR/采样率/频点严格回读、外时钟锁定检测、`RadioDeviceCapabilities` 探测、`RadioTransportTuning` stream_args 拼装，以及统一单线程 `recv_async_msg` 异步事件监控。
  2. 修复 `uhd_rx_stream_source.cc`、`uhd_tx_burst_sink.cc`、`uhd_trx_echo_backend.cc` 中全部 **51 处 `::radio:: -> ::uhd::`** 误替换。
  3. 清理 `uhd_rx_stream_source.cc` 中无用的 `<volk/volk.h>`、`<immintrin.h>`、`<filesystem>`，接入 `UhdDeviceSession`（支持严格采样率回读与共享 session 构造）。
  4. 清理 `uhd_trx_echo_backend.h` 与 `uhd_trx_echo_backend.cc` 中 `multitx_detail`、`configured_tx_channel_count`、`assign_tx_channels` 过渡代码；`UhdTxBurstSink` 与 `UhdTrxEchoBackend` 接入 `UhdDeviceSession` 与 `UhdTxAsyncMonitor`，并统一单/多通道片段发送辅助。

#### Wave 2B：`gates-tests-install`
- **任务**：
  1. 在 `tools/check_layer_boundaries.py` 增补 `[UHDNS]` 检查（禁止非注释代码中出现 `radio::usrp` / `radio::rx_streamer` / `radio::tx_metadata_t` 等 UHD 误替换）。
  2. 新增 `tests/unit/radio/qa_uwb_radio_capabilities.cc` 并注册到 `tests/CMakeLists.txt`（覆盖多 USRP 型号识别、`rx_samples_per_cycle`、传输调优校验、非 737.28/491.52 任意正采样率（如 245.76/122.88/200 MS/s）配置与 `FileTxBurstSink` 接受性、以及 `FakeTrxEchoBackend`/`FakeTxBurstSink` 的 `capabilities()`）。
  3. 更新 `tests/integration/install_consumer/run_native_install_consumer.sh`：将 `openuwb/radio/radio_device_config.h` 加入已安装头文件检查列表（保留 `fake_*` 排除检查不变）。

---

### 4.4 Wave 3：Coordinator 集成、静态门禁与跨预设验收

1. **旧符号与 Bug 零残留扫描**：
   ```sh
   git grep -nE 'radio::(usrp|rx_streamer|tx_streamer|rx_metadata_t|tx_metadata_t|async_metadata_t|stream_args_t|stream_cmd_t|tune_request_t|time_spec_t)' include/ lib/
   git grep -nE 'multitx_detail|configured_tx_channel_count|assign_tx_channels|lib/radio/uwb_uhd_dry_run\.cc' include/ lib/ apps/ tests/ tools/ CMakeLists.txt
   ```
   （期望：两条命令均为 0 命中。）
2. **静态架构门禁**：
   ```sh
   python3 tools/check_layer_boundaries.py
   ```
3. **局部作用域快闭环**：
   ```sh
   env -u LD_LIBRARY_PATH cmake --preset dev-tx
   env -u LD_LIBRARY_PATH cmake --build --preset dev-tx -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/dev-tx --output-on-failure -j

   env -u LD_LIBRARY_PATH cmake --preset dev-radar
   env -u LD_LIBRARY_PATH cmake --build --preset dev-radar -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/dev-radar -L "sensing|radio_tx" --output-on-failure -j

   env -u LD_LIBRARY_PATH cmake --preset dev-avx2
   env -u LD_LIBRARY_PATH cmake --build --preset dev-avx2 -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/dev-avx2 -R "qa_uwb_radio_capabilities|qa_uwb_tx_pipeline|uwb_uhd_burst_dry_run" --output-on-failure -j
   ```
4. **交付级跨预设门禁（涉及公共头修改，合入前必跑）**：
   - `native-avx2` 全量编译与 `ctest`（无硬件/沙箱可排除 `uwb_qa_uwb_uhd_backend_device.cc`）；
   - `no-uhd` 全量编译与 `ctest`；
   - `native-avx512` 全量编译并核验强符号；
   - `scalar-debug` 全量编译与 `ctest`；
   - 临时前缀运行 `tests/integration/install_consumer/run_native_install_consumer.sh`。

---

## 5. 关键避坑清单（Pitfalls & Invariants）

1. **严禁修改 `support::is_supported_uhd_native_rate()`**：`tests/unit/twr/qa_uwb_twr_config.cc` 显式断言其仅接受 `737.28`/`491.52 MS/s`，且 `waveform_synthesizer.cc`、`monostatic_radar_engine.cc`、`frame_source_factory.cc` 依赖它校验当前重采样内核支持范围。本方案仅放开 `radio/` 层校验。
2. **Fake 头文件安装排除契约与 `UWB_API`**：`include/openuwb/CMakeLists.txt` 排除安装 `fake_trx_echo_backend.h` 与 `fake_tx_burst_sink.h`（`run_native_install_consumer.sh` 明确断言它们不在安装目录）；但将其实现拆入 `lib/radio/fake_*.cc` 编译进 `openuwb_radio` 共享库（`UWB_DEV_SHARED_LIBS=ON`）时，类与成员必须标注 `UWB_API` 以便 `apps/` 与 `tests/` 链接。
3. **`no-uhd` 环境的 UHD 静态检查**：当前机器若未安装 UHD，Wave 2A 新增的 `lib/radio/uhd/*.cc` 及 `uhd_tx_burst_sink.cc` / `uhd_trx_echo_backend.cc` 不会触发编译，须由 Wave 3 执行逐行静态审查与 `[UHDNS]` 门禁，并在提交说明诚实标注未在带 UHD 环境实编。
4. **`uwb_uhd_burst_dry_run` CTest 路径同步**：`git mv lib/radio/uwb_uhd_dry_run.cc tools/uwb_uhd_dry_run.cc` 后同步更新 `lib/CMakeLists.txt` 中的路径，确保 `uwb_uhd_burst_dry_run` 与 `uwb_uhd_burst_dry_run_rejects_invalid_config` 正常通过。
5. **保持单/多通道行为等价**：统一 `TxSendRequest` / `TxCommand` 内部发送循环后，须保证 `tx_samples_requested`/`tx_samples_sent` 仍按单通道计、`tx_wire_samples_*` 按 `channels * per_channel` 计，与既有测试断言完全一致。
