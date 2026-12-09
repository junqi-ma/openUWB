/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Native TX waveform synthesizer (Stage C):
 *   998.4 MS/s HRP encoding (openuwb::hrp::tx::encode_pulse_events +
 *   detail::SparseSynth) OR the dense openuwb::hrp::tx::modulate_waveform
 *   -> 48/65 (737.28 MS/s) or 32/65 (491.52 MS/s) rational resampling
 *   -> gain mode + optional digital CFO -> SC16 quantization with peak
 *   scaling and saturation accounting.
 *
 * synthesize() is the real-time per-frame entry point.  It falls back
 * transparently to the dense legacy path for unsupported pulse shapes
 * (P > 512 taps) or when the sparse synthesizer is disabled, and reports the
 * fallback through SynthDiagnostics::fallback_legacy.
 *
 * Every sample count exposed by this header (max_native_samples_hint(),
 * SplitWaveform::total_samples, PrefixSnapshot::prefix_samples and the
 * digital_cfo_hz step) is in native-rate samples (737.28 or 491.52 MS/s).
 */

#pragma once

#include <openuwb/support/api.h>
#include <openuwb/dsp/rational_resampler.h>
#include <openuwb/dsp/sc16_quantize.h>
#include <openuwb/phy/hrp/tx/modulator.h>
#include <openuwb/phy/hrp/tx/pulse.h>
#include <openuwb/phy/hrp/tx/pulse_event.h>
#include <openuwb/support/sample_rate.h>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace openuwb {
namespace hrp {
namespace tx {

enum class GainMode : uint8_t {
    /// Scan the current frame's real peak and scale to
    /// 32767 * 0.99 * amplitude_scale / peak (legacy per-frame full-scale
    /// behaviour).
    AutoPeak = 0,
    /// Freeze a nominal reference peak (measured once when nominal_peak <= 0)
    /// and scale every frame with the same gain.  Keeps transmit power
    /// constant across changing code/sync/length frames.
    FixedNominal = 1,
    /// Use the caller-provided sc16_scale * amplitude_scale verbatim.
    ExplicitScale = 2,
};

/// Opt-in per-stage timing breakdown.  The caller (runtime TX engine) enables
/// it explicitly; the baseband layer performs no environment access.  When
/// disabled every field stays zero and the hot path is unchanged.  All values
/// are microseconds.
struct SparseSynthProfile {
    double setup_us = 0.0;          // validation, length math, out resize
    double kernel_us = 0.0;         // composite kernel rebuild (0 on cache hit)
    double accumulate_us = 0.0;     // sparse accumulation + tile clear
    double quantize_us = 0.0;       // NCO rotation + SC16 quantization
    double scan_peak_us = 0.0;      // AutoPeak / nominal peak scan
    double prefix_copy_us = 0.0;    // cached prefix SC16 memcpy
    double prefix_refresh_us = 0.0; // snapshot save + overlap recompute
    double event_gen_us = 0.0;      // filled in by openuwb::hrp::tx::WaveformSynthesizer
};

struct SparseSynthStats {
    size_t events = 0;
    size_t native_samples = 0;
    size_t prefix_samples = 0;
    size_t saturated = 0;
    float peak_abs = 0.0f;
    float scale_used = 0.0f;
    bool prefix_hit = false;
    bool non_finite = false;
    double synth_us = 0.0;
    bool profiled = false;
    SparseSynthProfile profile;
};

/// Immutable cached SYNC+SFD+STS native SC16 waveform.  Handed to the burst
/// sender through a shared_ptr, so an LRU eviction on the worker can never
/// invalidate a prefix that is still in flight.
struct UWB_API PrefixSnapshot {
    std::vector<std::complex<int16_t>> sc16;
    size_t prefix_samples = 0;
    size_t saturated = 0;
    float peak_abs = 0.0f;
    bool non_finite = false;
    uint64_t key_hash = 0;
};

struct SynthConfig {
    ModConfig mod_cfg;
    double native_rate_hz = support::kNativeRate737p28MHz; // 737.28e6 or 491.52e6
    std::vector<float> resampler_taps; // required: loaded by the caller
    float sc16_scale = 0.0f;    // <=0 = auto-scale to 32767 * 0.99 / peak
    std::vector<uint8_t> psdu;
    bool append_fcs = true;

    /// Enable the sparse per-frame synthesizer for synthesize().  When
    /// false, or when the pulse is longer than detail::SparseSynth::supports_pulse,
    /// synthesize() uses the dense modulate_waveform + resampler path.
    bool enable_sparse_synth = true;
    /// Opt-in sparse-synth per-stage profiling (no environment access).
    bool enable_sparse_profile = false;
    /// Lower bound used to size the sparse synth output buffer at prepare().
    /// 0 lets the builder derive it from kMaxHrpTxSamples.
    size_t max_native_samples_hint = 0;
};

/// Pure PHY description of one frame to synthesize.  Scheduling/RF fields
/// (seq, PRI and frequency overrides) live in
/// openuwb::runtime::tx::TxFrameScheduleSpec.  No file paths, environment
/// variables or runtime scheduling state live here.
struct FrameSynthSpec {
    ModConfig mod_cfg;
    std::vector<uint8_t> psdu; // 0..125 bytes (FCS appended by the synthesizer)
    bool append_fcs = true;

    GainMode gain_mode = GainMode::FixedNominal;
    float amplitude_scale = 1.0f;
    float sc16_scale = 0.0f;
    float nominal_peak = 0.0f;

    double digital_cfo_hz = 0.0; // 0 = off
};

/// Split waveform for the zero-copy scatter-gather sender.  `prefix_ref` is
/// null when the frame took the legacy dense path (or the sparse synthesizer
/// was unavailable); in that case `tail_sc16` holds the whole waveform.
struct SplitWaveform {
    std::shared_ptr<const PrefixSnapshot> prefix_ref;
    std::vector<std::complex<int16_t>> tail_sc16;
    size_t total_samples = 0;
};

struct SynthDiagnostics {
    bool used_sparse = false;
    bool fallback_legacy = false;
    /// Wall time of the whole synthesize() call, microseconds.
    double build_us = 0.0;
    /// PSDU/FCS encoding, pulse shaping and sparse event generation, us.
    double event_gen_us = 0.0;
    SparseSynthStats synth;
};

namespace detail {
class SparseSynth;
} // namespace detail

class UWB_API WaveformSynthesizer {
public:
    explicit WaveformSynthesizer(const SynthConfig& cfg);
    ~WaveformSynthesizer();

    WaveformSynthesizer(const WaveformSynthesizer&) = delete;
    WaveformSynthesizer& operator=(const WaveformSynthesizer&) = delete;

    bool prepare(std::string& error);

    /// Build the native SC16 waveform for `spec`.  When spec.append_fcs is
    /// true the IEEE FCS is appended internally without mutating `spec`.
    /// Uses the sparse synthesizer when the frame's pulse is supported,
    /// otherwise the dense modulate_waveform + rational resampler fallback.
    bool synthesize(const FrameSynthSpec& spec,
                    std::vector<std::complex<int16_t>>& out_sc16,
                    SynthDiagnostics* diag = nullptr,
                    dsp::Sc16QuantizeStats* quant_stats = nullptr,
                    std::string* error = nullptr);

    /// Real-time split build.  On the sparse path the SYNC+SFD+STS prefix is
    /// returned as an immutable snapshot shared_ptr and only the PHR+payload
    /// tail is written into out.tail_sc16.  On the legacy fallback
    /// out.prefix_ref is cleared and out.tail_sc16 holds the full waveform, so
    /// the sender's scatter-gather code has a single code path.
    bool synthesize_split(const FrameSynthSpec& spec,
                          SplitWaveform& out,
                          SynthDiagnostics* diag = nullptr,
                          std::string* error = nullptr);

    /// Build using the configured cfg_.psdu (may be empty).
    bool synthesize_default(std::vector<std::complex<int16_t>>& out_sc16,
                            dsp::Sc16QuantizeStats* stats = nullptr,
                            std::string* error = nullptr);

    const SynthConfig& config() const { return cfg_; }
    /// Spare capacity the pipeline should reserve for out_sc16.
    size_t max_native_samples_hint() const { return max_native_samples_hint_; }

    /// True when the sparse synthesizer was successfully prepared.
    bool sparse_synth_enabled() const { return sparse_synth_ != nullptr; }

private:
    /// Dense Stage B + resampler shared by synthesize_default() and the
    /// legacy fallback.  Fills native_cf32_ with the native-rate CF32 frame.
    bool build_native_cf32(const ModConfig& mod_cfg,
                           const uint8_t* psdu,
                           size_t psdu_len,
                           bool append_fcs,
                           std::string* error);

    bool build_legacy(const ModConfig& mod_cfg,
                      const uint8_t* psdu,
                      size_t psdu_len,
                      bool append_fcs,
                      float sc16_scale,
                      GainMode gain_mode,
                      float amplitude_scale,
                      double digital_cfo_hz,
                      float nominal_peak,
                      std::vector<std::complex<int16_t>>& out_sc16,
                      dsp::Sc16QuantizeStats* quant_stats,
                      std::string* error);

    SynthConfig cfg_;
    bool prepared_ = false;
    ModScratch mod_scratch_;
    std::unique_ptr<openuwb::dsp::RationalResampler48_65Core> rs_48_65_;
    std::unique_ptr<openuwb::dsp::RationalResampler32_65Core> rs_32_65_;
    std::unique_ptr<detail::SparseSynth> sparse_synth_;
    std::vector<std::complex<float>> work_cf32_;
    std::vector<std::complex<float>> native_cf32_;
    std::vector<uint8_t> psdu_buf_;
    std::vector<uint8_t> frame_psdu_buf_;
    size_t max_native_samples_hint_ = 0;
};

} // namespace tx
} // namespace hrp
} // namespace openuwb
