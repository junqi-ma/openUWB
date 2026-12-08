# OpenCode 多 Subagent 执行方案：PHY HRP TX 层重构与全仓同步迁移（2026-12-07）

## 1. 文档信息与重构目标

- **目标域**：Layer 1A `phy/hrp/tx`（`include/openuwb/phy/hrp/tx/`、`lib/phy/hrp/tx/`）及全仓直接消费者同步迁移
- **前置基线**：`main` 已完成 Baseband 与 Runtime 统一重构（提交 `f9237c9`），`tools/check_layer_boundaries.py` 静态门禁全绿
- **执行定位**：纯结构、命名、分层与 I/O 契约重构；**所有底层 DSP/编码/稀疏多相/量化数学核保持 100% bit-exact**

### 1.1 已拍板的三项核心架构决策

1. **一步到位替换全仓调用点（不做兼容薄壳头）**
   - 直接删除 `hrp_mod_core.h`、`tx_pulse_event.h`、`tx_frame_spec.h`、`tx_sparse_synth.h`、`sparse_pulse_kernels.h` 等旧头，同步更新全仓 `include/`、`lib/`、`apps/`、`tests/`、`tools/check_layer_boundaries.py`。
2. **SIC 复数稀疏累加核迁入 `openuwb::sic`**
   - 将仅被 SIC 使用的 `accumulate_complex_zero_cfo` 与 `accumulate_complex_cfo` 从 `phy/hrp/tx` 迁出至 `include/openuwb/sic/sparse_complex_kernels.h` 与 `lib/sic/uwb_sparse_complex_kernels.cc`。
3. **Stage A/B 保持无状态自由函数 + 外部 `ModScratch`**
   - 与 `openuwb::hrp::rx::demodulate_one(..., DemodScratch&)` 保持对称，方便 SIC、TWR、WaveformSynthesizer 复用同一个 `ModScratch` 零分配热路径缓存。

### 1.2 硬性约束与门禁

- **Bit-exact 约束**：不放宽任何既有 QA 容差，不改变脉冲成形系数、RS(63,55)、Convolutional(1/2)、BPM-BPSK、复合多相核或 SC16 round-to-nearest-even 行为。
- **Layer-1A 纯净性**：`phy/hrp/tx` 下严禁引入 `<fstream>` / `<thread>` / `<mutex>` / `<condition_variable>`、`std::getenv`、`std::filesystem`、`fopen`。
- **单向 DAG**：`support → dsp → phy/hrp/common → phy/hrp/tx`；`phy/hrp/tx` 不得反向依赖 `sic`、`sensing`、`twr`、`radio`、`runtime`。
- **编译与 ISA 约定**：禁止 `-march=native`；保持 `UwbSimd.cmake` 编译期 ISA 一致性；所有 `cmake` / `ctest` 命令统一使用 `env -u LD_LIBRARY_PATH`；`UWB_DEV_SCOPE=tx` 局部构建不得依赖 RX 源码。

---

## 2. 目标分层与文件/符号映射

### 2.1 三个正交算法阶段

```text
Stage A (编码 -> 稀疏冲激, 998.4 MS/s work grid):
  PSDU (+可选FCS) + ModConfig
    ──> PHR(19b) / RS(63,55) / Conv(1/2) / PN扩频 / BPM-BPSK
    ──> PulseEvent 序列（支持 Shaped 成形脉冲事件 / UnitImpulse 2-tap 单位冲激，支持完整或 Prefix+Dynamic 拆分）

Stage B (Work-Grid 稠密展开, 998.4 MS/s CF32) — 供 TWR / SIC / Radar 模板 / 黄金参考:
  稀疏冲激 + 成形脉冲 taps ──> complex<float> 998.4 MS/s 基带波形（完整包或仅前缀）

Stage C (Native-Rate SC16 波形合成, 737.28 / 491.52 MS/s) — 供 UHD TX / Radar TX:
  快路径 (P <= 512): 稀疏冲激 ──> 复合多相核累加(含前缀SC16快照) ──> GainMode + NCO ──> SC16 (整包或前后缀拆分)
  回退路径 (P > 512): Stage B 稠密波形 ──> RationalResampler(48/65或32/65) ──> GainMode + CFO ──> SC16
```

### 2.2 目标目录结构

```text
include/openuwb/phy/hrp/tx/
├── pulse.h                  # 脉冲规格、帧几何、FCS 与测试 PSDU 工具
├── pulse_event.h            # 稀疏冲激事件与视图（PulseEvent, PulseEventList, SplitPulseEvents）
├── modulator.h              # Stage A + Stage B 自由函数与 ModConfig / ModScratch / ImpulseMode
├── waveform_synthesizer.h   # Stage C（GainMode, SynthConfig, FrameSynthSpec, SplitWaveform, SynthDiagnostics, WaveformSynthesizer）
└── detail/
    ├── sparse_synth.h       # 内部：SparseSynth（复合多相核 + 前缀 SC16 快照）
    └── sparse_kernels.h     # 内部：TX 实数多相累加 + SC16/NCO 量化核

include/openuwb/sic/
└── sparse_complex_kernels.h # 从原 sparse_pulse_kernels 迁出的 SIC 复数 CFO 累加核

lib/phy/hrp/tx/
├── pulse.cc                 # 脉冲表(kPulse48)、make_pulse_taps、packet_samples_998p4 等（或保留在 modulator.cc，推荐独立）
├── modulator.cc             # 原 hrp_mod_core.cc（编码、前缀 LRU、Stage A/B 入口）
├── waveform_synthesizer.cc  # 消除 4 处重复 FCS/SFD/几何校验，统一收口为 synthesize / synthesize_split
├── sparse_synth.cc          # 原 tx_sparse_synth.cc
└── sparse_kernels.cc        # 原 sparse_pulse_kernels.cc 去掉复数 CFO 核后的纯 TX 实数核

lib/sic/
└── uwb_sparse_complex_kernels.cc # 原 sparse_pulse_kernels.cc 中的 accumulate_complex_* 实现（AVX2/AVX-512/Scalar）
```

### 2.3 新旧头文件映射表

| 旧头文件（全部删除） | 新头文件 |
|---|---|
| `include/openuwb/phy/hrp/tx/tx_pulse_event.h` | `include/openuwb/phy/hrp/tx/pulse_event.h` |
| `include/openuwb/phy/hrp/tx/hrp_mod_core.h` | 拆分为 `pulse.h` + `pulse_event.h` + `modulator.h` |
| `include/openuwb/phy/hrp/tx/tx_frame_spec.h` | Layer-1A 部分并入 `waveform_synthesizer.h`（`FrameSynthSpec`）；调度/RF 字段迁入 `include/openuwb/runtime/tx/tx_frame_source.h`（`TxFrameScheduleSpec`） |
| `include/openuwb/phy/hrp/tx/tx_sparse_synth.h` | `include/openuwb/phy/hrp/tx/detail/sparse_synth.h`（`GainMode` 与 `PrefixSnapshot` 提升至 `waveform_synthesizer.h`） |
| `include/openuwb/phy/hrp/tx/sparse_pulse_kernels.h` | TX 实数核迁入 `include/openuwb/phy/hrp/tx/detail/sparse_kernels.h`；SIC 复数核迁入 `include/openuwb/sic/sparse_complex_kernels.h` |
| `include/openuwb/phy/hrp/tx/waveform_synthesizer.h` | 保留并重构 `include/openuwb/phy/hrp/tx/waveform_synthesizer.h` |

### 2.4 新旧类型名映射表

| 旧类型名 | 新类型名 | 所属头文件 |
|---|---|---|
| `hrp::tx::TxPulseEvent` / `hrp::tx::PulseEvent` | `hrp::tx::PulseEvent` | `phy/hrp/tx/pulse_event.h` |
| `hrp::tx::PulseList` | `hrp::tx::PulseEventList` | `phy/hrp/tx/pulse_event.h` |
| `hrp::tx::SplitPulseList` | `hrp::tx::SplitPulseEvents` | `phy/hrp/tx/pulse_event.h` |
| `hrp::tx::HrpModConfig` | `hrp::tx::ModConfig` | `phy/hrp/tx/modulator.h` |
| `hrp::tx::HrpModScratch` | `hrp::tx::ModScratch` | `phy/hrp/tx/modulator.h` |
| `hrp::tx::HrpPrefixCache` | `hrp::tx::PrefixCache` | `phy/hrp/tx/modulator.h` |
| `hrp::tx::detail::HrpCodedGeometry` | `hrp::tx::detail::CodedGeometry` | `phy/hrp/tx/modulator.h` |
| *（新增）* | `hrp::tx::ImpulseMode` (`Shaped`, `UnitImpulse`) | `phy/hrp/tx/modulator.h` |
| `hrp::tx::TxGainMode` | `hrp::tx::GainMode` | `phy/hrp/tx/waveform_synthesizer.h` |
| `hrp::tx::WaveformSynthConfig` | `hrp::tx::SynthConfig` | `phy/hrp/tx/waveform_synthesizer.h` |
| `hrp::tx::TxFrameSpec` | `hrp::tx::FrameSynthSpec`（纯 PHY）；调度字段迁至 `runtime::tx::TxFrameScheduleSpec` | `waveform_synthesizer.h` / `tx_frame_source.h` |
| `hrp::tx::TxSplitWaveform` | `hrp::tx::SplitWaveform` | `phy/hrp/tx/waveform_synthesizer.h` |
| `hrp::tx::TxPrefixSnapshot` | `hrp::tx::PrefixSnapshot` | `phy/hrp/tx/waveform_synthesizer.h` |
| `hrp::tx::TxFrameBuildStats` | `hrp::tx::SynthDiagnostics` | `phy/hrp/tx/waveform_synthesizer.h` |
| `hrp::tx::TxSparseSynthStats` | `hrp::tx::SparseSynthStats` | `phy/hrp/tx/waveform_synthesizer.h` |
| `hrp::tx::TxSparseSynthProfile` | `hrp::tx::SparseSynthProfile` | `phy/hrp/tx/waveform_synthesizer.h` |
| `hrp::tx::TxSparseSynth` | `hrp::tx::detail::SparseSynth` | `phy/hrp/tx/detail/sparse_synth.h` |
| `hrp::tx::TxSparseSynthConfig` | `hrp::tx::detail::SparseSynthConfig` | `phy/hrp/tx/detail/sparse_synth.h` |
| `hrp::tx::TxSparseSynthFrameParams` | `hrp::tx::detail::SparseSynthFrameParams` | `phy/hrp/tx/detail/sparse_synth.h` |
| `hrp::tx::TxSparseSynthSplitOutput` | `hrp::tx::detail::SparseSynthSplitOutput` | `phy/hrp/tx/detail/sparse_synth.h` |

### 2.5 新旧函数入口映射表

| 旧函数（7 个调制入口 + 4 个 build） | 新函数 | 说明 |
|---|---|---|
| `generate_pulse_events(...)` | `encode_pulse_events(..., ImpulseMode::Shaped, ...)` | 整帧成形脉冲稀疏事件（TX 默认） |
| `modulate_pulse_list(...)` | `encode_pulse_events(..., ImpulseMode::UnitImpulse, ...)` | 整帧 2-tap 单位冲激稀疏事件（SIC 默认） |
| `generate_split_pulse_events(..., unit_impulse_only)` | `encode_split_pulse_events(..., ImpulseMode, ...)` | 用枚举替代布尔参数 |
| `modulate_prefix_pulse_list(...)` | `encode_prefix_events(..., ImpulseMode, ...)` | 仅前缀（SYNC+SFD+STS）稀疏事件 |
| `modulate_one(...)` | `modulate_waveform(...)` | Stage B：完整帧 998.4 MS/s CF32 波形 |
| `modulate_unit_impulses(...)` | `modulate_waveform(..., ImpulseMode::UnitImpulse, ...)`（或保留内部 helper） | 若仅 SIC 使用，通过 `ImpulseMode` 统一或传参复用 |
| `modulate_prefix_waveform(...)` | `modulate_prefix_waveform(...)` | Stage B：仅前缀 998.4 MS/s CF32 波形 |
| `WaveformSynthesizer::build_once / build_default / build_frame` | `WaveformSynthesizer::synthesize(...)` | 统一为接收 `FrameSynthSpec`（可提供轻量 `synthesize_default` 仅当 `cfg_.psdu` 非空时内部构造 spec 转发） |
| `WaveformSynthesizer::build_frame_split` | `WaveformSynthesizer::synthesize_split(...)` | 零拷贝前缀快照 + 动态尾合成 |
| `hrp::tx::accumulate_complex_zero_cfo` / `accumulate_complex_cfo` | `sic::accumulate_complex_zero_cfo` / `sic::accumulate_complex_cfo` | 迁入 `openuwb::sic` |
| `hrp::tx::set_tx_sparse_simd_disabled` / `is_tx_sparse_simd_disabled` | `hrp::tx::detail::set_sparse_simd_disabled` / `is_sparse_simd_disabled` | 内部 QA 开关迁入 `detail` |

---

## 3. 精确公共 API 契约（多 Subagent 对齐基准）

> [!IMPORTANT]
> **字段名冻结规则**：除第 2 节与第 3 节显式列出的类型重命名、字段剥离（如 `TxFrameSpec` 中的 `seq`/`pri_ticks_override`/`center_freq_hz_override` 迁至 `TxFrameScheduleSpec`）外，**禁止任何 Subagent 顺手重命名结构体成员**（如 `ModConfig`、`ModScratch`、`PulseSpec`、`SynthConfig` 等内部字段名必须保持与原结构体 100% 一致），否则会导致并行 Wave 编译断裂。

### 3.1 `include/openuwb/phy/hrp/tx/pulse.h`

- **常量**：`kPulseTaps = 48`、`kPhrSymbols = 21`、`kPhrChipsPerBurst = 64`、`kPhrChipsPerSymbol = 512`、`kPayloadChipsPerBurst = 8`、`kPayloadChipsPerSymbol = 64`、`kPayloadScramblerOffset = 1344`、`kDefaultPeakAmplitude = 0.8f`、`kMaxHrpTxSamples = 4194304`、`kStsGapChips`、`kStsActiveChipsBprf`、`kStsChipsBprf`、`kStsSamplesBprf`、`kStsSpreadingBprf`、`kStsDrbgBits`、`kStsDrbgBlocksBprf`、`kPnCacheSlots = 4`、`kPrefixCacheSlots = 8`、`kGaussianPulseTaps = 49`、`kGaussianPulseCenter = 12`、`kBlackmanPulseTaps = 129`、`kBlackmanPulseCenter = 64`、`kMaxExternalPulseTaps = 4096`。
- **类型与函数**：
  - `enum class PulseShape : int { Legacy = 0, Gaussian = 1, Blackman = 2, External = 3 };`
  - `struct PulseSpec { PulseShape shape = PulseShape::Legacy; float gaussian_sigma_ns = 2.5f; float blackman_bw_mhz = 200.0f; size_t external_n_taps = 0; size_t external_center = 0; };`
  - `std::vector<float> make_pulse_taps(const PulseSpec& spec);`
  - `size_t packet_samples_998p4(size_t sync_repetitions, size_t n_sfd, size_t psdu_bytes, bool insert_sts = false, const PulseSpec* pulse = nullptr);`
  - **关键契约（TWR QA 扫描）**：`inline void append_ieee_fcs(std::vector<uint8_t>& bytes)` 必须继续作为内联定义保留在本头文件中，`make_random_psdu(size_t n_data, uint32_t seed, bool append_fcs)` 亦保留在此头文件内（且这是本头文件内唯一调用 `append_ieee_fcs` 的辅助函数，确保 `qa_uwb_twr_frame.cc` 的 `defs == 1` 与 `core_helper == 1` 契约）。

### 3.2 `include/openuwb/phy/hrp/tx/pulse_event.h`

```cpp
namespace openuwb::hrp::tx {

struct PulseEvent {
    uint32_t sample_offset = 0;
    int8_t sign = 1;
};

struct PulseEventList {
    const PulseEvent* events = nullptr;
    size_t count = 0;
    size_t packet_samples = 0;
};

struct SplitPulseEvents {
    const PulseEvent* prefix_events = nullptr;
    size_t prefix_count = 0;
    const PulseEvent* dynamic_events = nullptr;
    size_t dynamic_count = 0;
    size_t packet_samples = 0;
    uint64_t prefix_generation = 0;
};

} // namespace openuwb::hrp::tx
```

### 3.3 `include/openuwb/phy/hrp/tx/modulator.h`

```cpp
namespace openuwb::hrp::tx {

enum class ImpulseMode : uint8_t {
    Shaped = 0,      // 允许任意有效成形脉冲（TX 路径）
    UnitImpulse = 1  // 仅限 External 2-tap 单位冲激契约（SIC 路径）
};

struct ModConfig { /* 原 HrpModConfig 字段完全一致 */ };
struct PrefixCache { /* 原 HrpPrefixCache 字段，events 使用 PulseEvent */ };
struct PnCacheEntry { /* 原字段一致 */ };
struct ModScratch { /* 原 HrpModScratch 字段与方法一致 */ };

bool ensure_pulse(const ModConfig& cfg, ModScratch& scratch);

namespace detail {
struct CodedGeometry { /* 原 HrpCodedGeometry */ };
using hrp::codec::fill_bprf_spread;
bool sfd_lookup(const char* mode, const int8_t*& data, size_t& n);
void encode_phr19(size_t psdu_bytes, size_t sync_repetitions, bool ranging, std::vector<int8_t>& phr19);
void bytes_to_lsb_bits(const uint8_t* bytes, size_t n, std::vector<int8_t>& bits);
bool rs_encode_stream(const int8_t* data_bits, size_t data_bits_n, std::vector<int8_t>& coded);
bool encode_hrp_packet(const uint8_t* psdu, size_t psdu_len, const ModConfig& cfg,
                       ModScratch& scratch, const int8_t* sfd, size_t n_sfd, CodedGeometry& g);
} // namespace detail

// Stage A: 编码 -> 稀疏冲激事件（内存归 scratch / prefix cache 所有，直到下次调用）
bool encode_pulse_events(const uint8_t* psdu, size_t psdu_len,
                         const ModConfig& cfg, ModScratch& scratch,
                         size_t sample_cap, PulseEventList& out,
                         ImpulseMode mode = ImpulseMode::Shaped,
                         size_t* prefix_event_count_out = nullptr);

bool encode_split_pulse_events(const uint8_t* psdu, size_t psdu_len,
                               const ModConfig& cfg, ModScratch& scratch,
                               size_t sample_cap, SplitPulseEvents& out,
                               ImpulseMode mode = ImpulseMode::Shaped);

bool encode_prefix_events(const ModConfig& cfg, ModScratch& scratch,
                          size_t sample_cap, PulseEventList& out,
                          ImpulseMode mode = ImpulseMode::UnitImpulse);

// Stage B: 998.4 MS/s Work-Grid 稠密 CF32 波形展开
bool modulate_waveform(const uint8_t* psdu, size_t psdu_len,
                       const ModConfig& cfg, ModScratch& scratch,
                       std::complex<float>* out, size_t out_cap, size_t& out_n,
                       ImpulseMode mode = ImpulseMode::Shaped);

bool modulate_prefix_waveform(const ModConfig& cfg, ModScratch& scratch,
                              std::complex<float>* out, size_t out_cap, size_t& out_n);

} // namespace openuwb::hrp::tx
```

### 3.4 `include/openuwb/phy/hrp/tx/waveform_synthesizer.h`

- 包含 `GainMode`（`AutoPeak` / `FixedNominal` / `ExplicitScale`）、`SparseSynthProfile`、`SparseSynthStats`、`PrefixSnapshot`、`SynthConfig`、`FrameSynthSpec`（仅保留 `mod_cfg`, `psdu`, `append_fcs`, `gain_mode`, `amplitude_scale`, `sc16_scale`, `nominal_peak`, `digital_cfo_hz` — **不含 `seq` / `pri_ticks_override` / `center_freq_hz_override`**）、`SplitWaveform`、`SynthDiagnostics`。
- `WaveformSynthesizer` 公共接口：
  - `explicit WaveformSynthesizer(const SynthConfig& cfg);`
  - `bool prepare(std::string& error);`
  - `bool synthesize(const FrameSynthSpec& spec, std::vector<std::complex<int16_t>>& out_sc16, SynthDiagnostics* diag = nullptr, dsp::Sc16QuantizeStats* quant_stats = nullptr, std::string* error = nullptr);`
  - `bool synthesize_split(const FrameSynthSpec& spec, SplitWaveform& out, SynthDiagnostics* diag = nullptr, std::string* error = nullptr);`
  - `const SynthConfig& config() const;`
  - `size_t max_native_samples_hint() const;`
  - `bool sparse_synth_enabled() const;`
- **实现收口要求**：`lib/phy/hrp/tx/waveform_synthesizer.cc` 中抽取文件内静态 helper（如 `prepare_wire_psdu` 计算 CRC 而不调用 `append_ieee_fcs`、以及 `try_prepare_sparse_geometry`），彻底消除原 `build_once` / `build_legacy` / `build_frame` / `build_frame_split` 中 4 份重复的 PSDU+FCS 组装与几何校验代码。

### 3.5 `include/openuwb/runtime/tx/tx_frame_source.h`（Layer 2 调度扩展）

```cpp
namespace openuwb::runtime::tx {

struct TxFrameScheduleSpec {
    openuwb::hrp::tx::FrameSynthSpec synth;
    uint64_t seq = 0;
    int64_t pri_ticks_override = 0;       // <= 0 keeps the global PRI
    double center_freq_hz_override = 0.0; // <= 0 keeps the current frequency
};

} // namespace openuwb::runtime::tx
```

`ITxFrameSource::next_frame(uint64_t seq, TxFrameScheduleSpec& out, std::string& error)` 改用 `TxFrameScheduleSpec`，`TxEngine` 合成时将 `slot.spec.synth` 传入 `WaveformSynthesizer::synthesize_split(...)`，调度线程读取 `slot.spec.pri_ticks_override` 与 `slot.spec.center_freq_hz_override`。

### 3.6 `include/openuwb/sic/sparse_complex_kernels.h`

```cpp
namespace openuwb::sic {

UWB_API void accumulate_complex_zero_cfo(std::complex<float>* dst,
                                         int64_t delta,
                                         const openuwb::hrp::tx::PulseEvent* events,
                                         size_t count,
                                         const std::complex<float>* taps,
                                         size_t tap_count,
                                         bool disable_simd) noexcept;

UWB_API void accumulate_complex_cfo(std::complex<float>* dst,
                                    int64_t delta,
                                    const openuwb::hrp::tx::PulseEvent* events,
                                    size_t count,
                                    const std::complex<float>* taps,
                                    size_t tap_count,
                                    const std::complex<float>* rot_1024,
                                    double omega,
                                    double block_step_r,
                                    double block_step_i,
                                    bool disable_simd) noexcept;

} // namespace openuwb::sic
```

### 3.7 SDR 域、单位、相位符号与 Fail-Closed 契约

- **采样率域与单位约定**：
  - `PulseEvent::sample_offset`、`PulseEventList::packet_samples`、`SplitPulseEvents::packet_samples` 以及 `packet_samples_998p4()` 的单位严格为 **998.4 MS/s work-grid 样点**。
  - `WaveformSynthesizer::max_native_samples_hint()`、`SplitWaveform::total_samples`、`PrefixSnapshot::prefix_samples` 以及 `digital_cfo_hz` 步进的单位严格为 **native-rate（737.28 MS/s 或 491.52 MS/s）样点**。
- **数字 CFO 相位符号与定标基准**：
  - `digital_cfo_hz` 在稀疏 NCO 路径与稠密回退路径上，相位旋转符号统一固定为 $\exp(+j 2\pi f_{\text{cfo}} n / f_{\text{native}})$（`n` 为帧内 0-based native 样点索引）。
  - `GainMode::AutoPeak` 与 `GainMode::FixedNominal` 满量程定标基准固定为 `32767.0f * 0.99f * amplitude_scale / peak`。
- **Fail-Closed 与回退可观测性**：
  - 参数非法（空指针、超长 PSDU > 127 B、不支持的 SFD 模式、`ExplicitScale` 下 `sc16_scale <= 0`、非有限 `digital_cfo_hz` 等）必须直接返回 `false` 并填充 `error`（fail-closed），**严禁回退到旧路径兜底**。
  - `WaveformSynthesizer` 仅在 `enable_sparse_synth == false` 或脉冲长度超过 `max_pulse_taps`（512）时才走稠密 `RationalResampler` 路径，且触发时必须置位 `SynthDiagnostics::fallback_legacy = true`，不得静默吞掉慢路径事件。

---

## 4. 多 Subagent 编排方案（Wave 0 → Wave 3）

### 4.1 执行拓扑

```mermaid
flowchart TD
    W0["Wave 0: Coordinator 基线检查"] --> W1A["Wave 1A: tx-core-refactor<br/>(phy/hrp/tx 核心头与实现)"]
    W0 --> W1B["Wave 1B: sic-kernel-extract<br/>(SIC 复数稀疏核迁出)"]
    W1A --> W2A["Wave 2A: runtime-tx-migrate<br/>(runtime/tx + openuwb_tx)"]
    W1A --> W2B["Wave 2B: sic-consumer-migrate<br/>(SIC 消费者迁移)"]
    W1B --> W2B
    W1A --> W2C["Wave 2C: twr-sensing-rx-migrate<br/>(TWR + Sensing + RX + Apps)"]
    W1A --> W2D["Wave 2D: qa-bench-gate-migrate<br/>(tests + check_layer_boundaries.py)"]
    W1B --> W2D
    W2A --> W3["Wave 3: Coordinator 全仓集成编译与验收"]
    W2B --> W3
    W2C --> W3
    W2D --> W3
```

### 4.2 严格文件所有权矩阵（同 Wave 零冲突）

| Wave / Subagent | 独占可写文件/目录 | 禁止触碰 |
|---|---|---|
| **Wave 0 (Coordinator)** | 无修改，仅只读检查基线 | — |
| **Wave 1A (`tx-core-refactor`)** | `include/openuwb/phy/hrp/tx/**`、`lib/phy/hrp/tx/**`、`lib/phy/hrp/CMakeLists.txt` | `sic/`、`runtime/`、`twr/`、`tests/` |
| **Wave 1B (`sic-kernel-extract`)** | `include/openuwb/sic/sparse_complex_kernels.h`、`lib/sic/uwb_sparse_complex_kernels.cc`、`lib/sic/CMakeLists.txt` | `phy/hrp/tx/`、`tests/` |
| **Wave 2A (`runtime-tx-migrate`)** | `include/openuwb/runtime/tx/**`、`lib/runtime/tx/**`、`apps/openuwb_tx/**` | `phy/hrp/tx/`、`sic/`、`tests/` |
| **Wave 2B (`sic-consumer-migrate`)** | `include/openuwb/sic/{sic_unified.h,fullpacket_sic_core.h,discrete_cir_sic.h}`、`lib/sic/{uwb_discrete_cir_reconstruct.cc,uwb_discrete_cir_estimator.cc,uwb_fullpacket_sic_core.cc,uwb_sic_unified.cc}` | `sparse_complex_kernels.*`、`tests/` |
| **Wave 2C (`twr-sensing-rx-migrate`)** | `include/openuwb/phy/hrp/rx/periodic_lock_tracker.h`（仅注释）、`include/openuwb/twr/{twr_phy.h,twr_capability_evidence.h,twr_config_util.h,twr_frame.h}`、`lib/twr/{uwb_twr_phy.cc,uwb_twr_config_frame.cc}`、`lib/runtime/sensing/**`、`lib/runtime/rx/{continuous_rx_engine.cc,scheduled_rx_engine.cc}`、`apps/openuwb_radar/**`、`apps/openuwb_rx/live_rx_session.cc`、`apps/twr_native_phy_demo.cc` | `runtime/tx/`、`sic/`、`tests/` |
| **Wave 2D (`qa-bench-gate-migrate`)** | `tests/**`、`tools/check_layer_boundaries.py` | `include/`、`lib/`、`apps/` |
| **Wave 3 (Coordinator)** | 构建、运行 `ctest` 与门禁，必要时做小修集成 | — |

---

### 4.3 各 Wave 具体 Task Brief

#### Wave 0：Coordinator 基线确认与分支隔离
- **原子集成约束**：一步到位删除旧头后，从 Wave 1 完成到 Wave 2 全部完成之间存在正常的**全仓不可编译窗口**。必须在独立分支（如 `refactor/phy-hrp-tx`）上执行全部 Wave，**严禁将 Wave 1 单独提交或合入 `main`**；仅当 Wave 1 + Wave 2 全部合并且 Wave 3 验证通过后才允许提交。
```sh
git checkout -b refactor/phy-hrp-tx
git status -sb
python3 tools/check_layer_boundaries.py
env -u LD_LIBRARY_PATH cmake --preset dev-avx2
env -u LD_LIBRARY_PATH cmake --build --preset dev-avx2 -j
```

#### Wave 1A：`tx-core-refactor`
- **输入**：第 2、3 节目标文件结构与 API 契约。
- **任务**：
  1. 在 `include/openuwb/phy/hrp/tx/` 创建 `pulse.h`、`pulse_event.h`、`modulator.h`、`detail/sparse_synth.h`、`detail/sparse_kernels.h`，并重构 `waveform_synthesizer.h`。
  2. 更新 `lib/phy/hrp/tx/` 实现文件（重命名为 `modulator.cc`、`waveform_synthesizer.cc`、`sparse_synth.cc`、`sparse_kernels.cc`，可选拆出 `pulse.cc`）并更新 `lib/phy/hrp/CMakeLists.txt`。
  3. 从 `sparse_kernels.h` / `sparse_kernels.cc` 移除 `accumulate_complex_zero_cfo` 与 `accumulate_complex_cfo`。
  4. `waveform_synthesizer.cc` 提取内部 helper，消除重复的 FCS/SFD/几何校验代码（注意不要调用 `append_ieee_fcs`，保留内联 CRC 计算以遵守 TWR QA 扫描契约）。
  5. 删除旧头 `hrp_mod_core.h`、`tx_pulse_event.h`、`tx_frame_spec.h`、`tx_sparse_synth.h`、`sparse_pulse_kernels.h` 及旧 `.cc` 命名。
- **验收**：本域头文件与 `.cc` 无编译期明显语法错误；`git grep` 确认旧头文件已删除且本域未引入任何 I/O 头文件。

#### Wave 1B：`sic-kernel-extract`
- **任务**：
  1. 创建 `include/openuwb/sic/sparse_complex_kernels.h`，声明 `openuwb::sic::accumulate_complex_zero_cfo` 和 `openuwb::sic::accumulate_complex_cfo`，仅包含 `<openuwb/support/api.h>` 与 `<openuwb/phy/hrp/tx/pulse_event.h>`。
  2. 创建 `lib/sic/uwb_sparse_complex_kernels.cc`，将原 `lib/phy/hrp/tx/sparse_pulse_kernels.cc` 中复数稀疏累加的 Scalar / AVX2 / AVX-512 实现（以及辅助 `event_qr` 引用）原样迁入，保持 bit-exact。
  3. 将 `uwb_sparse_complex_kernels.cc` 加入 `lib/sic/CMakeLists.txt`（`openuwb_sic` 已自带 `uwb_simd_apply(openuwb_sic)` 与 `PUBLIC openuwb_phy_hrp`）。

#### Wave 2A：`runtime-tx-migrate`
- **任务**：
  1. 在 `include/openuwb/runtime/tx/tx_frame_source.h` 定义 `TxFrameScheduleSpec`，把 `ITxFrameSource` 及全部派生类（`StaticFrameSource`、`DynamicSeqFrameSource`、`StreamDataFrameSource`、`PushQueueTxSource`、`ScheduleFrameSource`、`CompositeFrameSource`）的 `next_frame` 迁移为 `TxFrameScheduleSpec`。
  2. 同步更新 `include/openuwb/runtime/tx/tx_engine.h`、`lib/runtime/tx/{frame_source_internal.h,frame_source_factory.cc,frame_source_static.cc,frame_source_stream.cc,tx_engine.cc}`（注意 `TxSlot::sfd_storage` 仍须保证 `slot.spec.synth.mod_cfg.sfd_mode` 指向稳定字符串内存）。
  3. 同步更新 `apps/openuwb_tx/tx_cli.cc` 与 `apps/openuwb_tx/README.md` 中的旧头/旧符号引用。

#### Wave 2B：`sic-consumer-migrate`
- **任务**：
  1. 更新 `include/openuwb/sic/{sic_unified.h,fullpacket_sic_core.h,discrete_cir_sic.h}` 与 `lib/sic/{uwb_discrete_cir_reconstruct.cc,uwb_discrete_cir_estimator.cc,uwb_fullpacket_sic_core.cc,uwb_sic_unified.cc}`。
  2. 将 `modulate_pulse_list` → `encode_pulse_events(..., ImpulseMode::UnitImpulse)`，`modulate_prefix_pulse_list` → `encode_prefix_events(..., ImpulseMode::UnitImpulse)`，`modulate_unit_impulses` → `modulate_waveform(..., ImpulseMode::UnitImpulse)`，`modulate_one` → `modulate_waveform`，`hrp::tx::accumulate_complex_*` → `sic::accumulate_complex_*`。

#### Wave 2C：`twr-sensing-rx-migrate`
- **任务**：
  1. 更新 TWR 模块：`include/openuwb/twr/{twr_phy.h,twr_capability_evidence.h,twr_config_util.h,twr_frame.h}`、`lib/twr/{uwb_twr_phy.cc,uwb_twr_config_frame.cc}`、`apps/twr_native_phy_demo.cc`（特别注意保留 `m2a_psdu_with_fcs` 唯一 `openuwb::hrp::tx::append_ieee_fcs(` 调用点）。
  2. 更新 Sensing 与 RX Runtime：`lib/runtime/sensing/{monostatic_radar_engine.cc,bistatic_radar_engine.cc}`、`lib/runtime/rx/{continuous_rx_engine.cc,scheduled_rx_engine.cc}`、`include/openuwb/phy/hrp/rx/periodic_lock_tracker.h`（注释更新）。
  3. 更新 Apps：`apps/openuwb_radar/{radar_cli.h,radar_cli.cc,radar_session.cc}`（迁移到 `SynthConfig` / `FrameSynthSpec` / `WaveformSynthesizer::synthesize`）、`apps/openuwb_rx/live_rx_session.cc`。

#### Wave 2D：`qa-bench-gate-migrate`
- **任务**：
  1. 更新 `tools/check_layer_boundaries.py`：新增 `TX_DETAIL_INC_RE` 检查，禁止除 `phy/hrp/tx` 内部及 `tests/` 单模块 QA 外的任何生产代码/外部消费者包含 `openuwb/phy/hrp/tx/detail/`。
  2. 更新 `tests/CMakeLists.txt`：将 `qa_uwb_sparse_pulse_kernels.cc` 的依赖从 `openuwb_dsp+openuwb_phy_hrp` 改为 `openuwb_dsp+openuwb_phy_hrp+openuwb_sic`（因其同时测试 TX 实数核与 SIC 复数核）。
  3. 更新 `tests/unit/twr/qa_uwb_twr_frame.cc`：源码扫描路径从 `"/tx/hrp_mod_core.h"` 更新为 `"/tx/pulse.h"`，其余断言（`defs == 1`、`core_helper == 1`、`production_m2a == 1`）不变。
  4. 迁移全部受影响的单元测试与 benchmark（共 32 个文件）：
     - `tests/unit/tx/`: `qa_uwb_tx_frame_source.cc`, `qa_uwb_tx_pipeline_realtime.cc`, `qa_uwb_tx_rx_loopback.cc`
     - `tests/unit/dsp/`: `qa_uwb_sparse_pulse_kernels.cc`, `qa_uwb_tx_sparse_synth.cc`
     - `tests/unit/phy/`: `qa_uwb_hrp_mod_core.cc`, `qa_uwb_tx_pulse_events.cc`, `qa_uwb_hrp_mod_rx_loopback.cc`, `qa_uwb_refactor_contracts.cc`, `qa_uwb_sync_cir_core.cc`, `qa_uwb_cfo_ml.cc`, `qa_uwb_rx_fused_phr.cc`, `qa_uwb_rx_fused_cmf.cc`
     - `tests/unit/sic/`: `qa_uwb_sic_unified.cc`, `qa_uwb_discrete_cir_estimator.cc`, `qa_uwb_discrete_cir_reconstruct.cc`, `qa_uwb_fullpacket_payload_cache.cc`, `qa_uwb_fullpacket_sic_core.cc`
     - `tests/unit/twr/`: `qa_uwb_twr_native_phy.cc`（以及上面的 `qa_uwb_twr_frame.cc`）
     - `tests/unit/runtime/` 与 `tests/unit/radio/`: `qa_uwb_radar_control.cc`, `qa_uwb_monostatic_echo_pipeline.cc`, `qa_uwb_fullpacket_fast_rx.cc`, `qa_uwb_live_packet_processor_sic.cc`, `qa_uwb_tx_pipeline.cc`
     - `tests/benchmarks/`: `benchmark_hrp_mod.cc`, `benchmark_discrete_cir_taps.cc`, `benchmark_fullpacket_cfo_diag.cc`, `benchmark_fullpacket_compare.cc`, `benchmark_fullpacket_segment_diag.cc`, `bench_unified_timing.cc`, `fullpacket_segment_diagnostics.h`, `fullpacket_segment_diagnostics.cc`

---

### 4.4 Wave 3：Coordinator 集成、静态门禁与跨预设验收

1. **旧头与旧符号零残留扫描**：
   ```sh
   rg -n "hrp_mod_core\.h|tx_pulse_event\.h|tx_frame_spec\.h|tx_sparse_synth\.h|sparse_pulse_kernels\.h|HrpModConfig|HrpModScratch|TxPulseEvent|TxFrameSpec|TxGainMode|modulate_one\(|modulate_pulse_list\(|generate_pulse_events\(" include/ lib/ apps/ tests/
   ```
   （期望：0 命中。）
2. **静态架构门禁**：
   ```sh
   python3 tools/check_layer_boundaries.py
   ```
3. **局部作用域隔离验证（`dev-tx`）**：
   ```sh
   env -u LD_LIBRARY_PATH cmake --preset dev-tx
   env -u LD_LIBRARY_PATH cmake --build --preset dev-tx -j
   ```
4. **日常全量快闭环验证（`dev-avx2`）**：
   ```sh
   env -u LD_LIBRARY_PATH cmake --preset dev-avx2
   env -u LD_LIBRARY_PATH cmake --build --preset dev-avx2 -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/dev-avx2 -L "rx_sic|twr|sensing|dsp_extra" --output-on-failure -j
   env -u LD_LIBRARY_PATH ctest --test-dir build/dev-avx2 -R "tx_" --output-on-failure -j
   ```
5. **热路径性能 Sanity Check（避免隐性拷贝或回退退化）**：
   - 运行 `benchmark_hrp_mod`（`./build/dev-avx2/tests/benchmarks/benchmark_hrp_mod` 或对应可执行名），确认 `modulate_waveform` / `encode_pulse_events` 与重构前同量级、无额外堆分配或明显性能回退；如与上轮有明显差异，需按串行 ABBA 复核。
6. **交付级跨预设门禁（本次改动涉及公共头与导出目标，合并前必跑）**：
   - `native-avx2` 全量编译与 `ctest`（无硬件/沙箱可排除 `uwb_qa_uwb_uhd_backend_device.cc`）；
   - `no-uhd` 全量编译与 `ctest`；
   - `native-avx512` 全量编译并核验强符号；
   - `scalar-debug` 全量编译与 `ctest`；
   - 临时前缀运行 `tests/integration/install_consumer/run_native_install_consumer.sh`，确认 `detail/` 私有头门禁与安装包导出全部通过。

> [!NOTE]
> **验证边界声明**：本方案验收覆盖纯软件逐位一致性、跨 ISA 编译/强符号检查、静态架构门禁以及热路径零分配/基准耗时 sanity check；**不包含**实机 USRP 发射频谱、EVM 或硬件 Underflow/Late 实测，如需硬件口径结论须单独安排上板验证。

---

## 5. 关键避坑清单（Pitfalls & Invariants）

1. **`qa_uwb_twr_frame.cc` 的 FCS 扫描契约**
   - 该测试扫描全仓源码中的 `append_ieee_fcs` 字符串，强断言：`void append_ieee_fcs` 定义在 `/tx/pulse.h`（原 `/tx/hrp_mod_core.h`）恰好 1 次，该头文件中 `make_random_psdu` 调用恰好 1 次，`uwb_twr_phy.cc` 中调用恰好 1 次，其余任何生产文件（包括 `waveform_synthesizer.cc`）不得出现 `append_ieee_fcs`。
2. **`UWB_DEV_SCOPE=tx` 局部编译不能断**
   - `openuwb_phy_hrp` 在 `UWB_ENABLE_RX=OFF` 时仅编译 `common/` 与 `tx/`；`openuwb_sic` 与 `openuwb_phy_hrp` RX 文件均不参与该预设，切勿在 `tx/` 中反向包含任何 `sic/` 或 `rx/` 头。
3. **SIC 复数核移植的 SIMD 宏与强符号对齐**
   - `lib/sic/uwb_sparse_complex_kernels.cc` 必须保留原 `sparse_pulse_kernels.cc` 的 `#if UWB_SIMD_HAVE_AVX2` / `#if UWB_SIMD_HAVE_AVX512` 分支与函数签名，确保 `native-avx512` 与 `scalar-debug` 均可正常编译且与标量参考逐位一致。
4. **`sfd_mode` 指针生命周期**
   - `ModConfig::sfd_mode` 仍为 `const char*`，`TxEngine` 与 `FrameSource` 复制 `TxFrameScheduleSpec` 时必须继续通过 `sfd_storage` 维持字符串存储稳定，不可指向临时 `std::string`。
5. **热路径零分配**
   - `ModScratch::reserve()`、`SparseSynth`、`WaveformSynthesizer` 在 `prepare()` 之后不得在每帧合成路径上触发额外堆扩容。
