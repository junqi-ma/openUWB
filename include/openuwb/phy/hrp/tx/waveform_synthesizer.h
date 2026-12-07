/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Native TX waveform builder:
 *   998.4 MS/s HRP modulation (openuwb::hrp::tx::generate_pulse_events +
 *   hrp::tx::TxSparseSynth) OR the legacy openuwb::hrp::tx::modulate_one
 *   -> 48/65 (737.28 MS/s) or 32/65 (491.52 MS/s) rational resampling
 *   -> CF32 -> SC16 quantization with peak scaling and saturation accounting.
 *
 * build_frame() is the real-time per-frame entry point.  Falls back
 * transparently to the legacy dense path for unsupported pulse shapes
 * (P > 512 taps) so callers never need to special-case it.
 */
#pragma once

#include <openuwb/support/api.h>
#include <openuwb/dsp/rational_resampler.h>
#include <openuwb/dsp/sc16_quantize.h>
#include <openuwb/phy/hrp/tx/tx_sparse_synth.h>
#include <openuwb/phy/hrp/tx/hrp_mod_core.h>
#include <openuwb/support/sample_rate.h>
#include <openuwb/phy/hrp/tx/tx_frame_spec.h>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace openuwb {
namespace hrp {
namespace tx {

struct WaveformSynthConfig {
    openuwb::hrp::tx::HrpModConfig mod_cfg;
    double native_rate_hz = support::kNativeRate737p28MHz; // 737.28e6 or 491.52e6
    std::vector<float> resampler_taps; // required: loaded by the caller
    float sc16_scale = 0.0f;    // <=0 = auto-scale to 32767 * 0.99 / peak
    std::vector<uint8_t> psdu;
    bool append_fcs = true;

    /// Enable the sparse per-frame synthesizer for build_frame().  When
    /// false, or when the pulse is longer than TxSparseSynth::supports_pulse,
    /// build_frame() uses the legacy modulate_one + resampler path.
    bool enable_sparse_synth = true;
    /// Opt-in sparse-synth per-stage profiling (no environment access).
    bool enable_sparse_profile = false;
    /// Lower bound used to size the sparse synth output buffer at prepare().
    /// 0 lets the builder derive it from kMaxHrpTxSamples.
    size_t max_native_samples_hint = 0;
};

struct TxFrameBuildStats {
    bool used_sparse = false;
    bool fallback_legacy = false;
    /// Wall time of the whole build_frame() call, microseconds.
    double build_us = 0.0;
    /// PSDU/FCS encoding, pulse shaping and sparse event generation, us.
    double event_gen_us = 0.0;
    hrp::tx::TxSparseSynthStats synth;
};

/// Split waveform for the zero-copy scatter-gather sender.  `prefix_ref` is
/// null when the frame took the legacy dense path (or the sparse synthesizer
/// was unavailable); in that case `tail_sc16` holds the whole waveform.
struct TxSplitWaveform {
    std::shared_ptr<const hrp::tx::TxPrefixSnapshot> prefix_ref;
    std::vector<std::complex<int16_t>> tail_sc16;
    size_t total_samples = 0;
};

class UWB_API WaveformSynthesizer {
public:
    explicit WaveformSynthesizer(const WaveformSynthConfig& cfg);
    ~WaveformSynthesizer();

    WaveformSynthesizer(const WaveformSynthesizer&) = delete;
    WaveformSynthesizer& operator=(const WaveformSynthesizer&) = delete;

    bool prepare(std::string& error);

    /// Build native SC16 waveform for the given PSDU bytes (if append_fcs is
    /// true in cfg, IEEE FCS is appended internally without mutating `psdu`).
    bool build_once(const uint8_t* psdu,
                    size_t psdu_len,
                    std::vector<std::complex<int16_t>>& out_sc16,
                    dsp::Sc16QuantizeStats* stats = nullptr,
                    std::string* error = nullptr);

    /// Build using cfg_.psdu.
    bool build_default(std::vector<std::complex<int16_t>>& out_sc16,
                       dsp::Sc16QuantizeStats* stats = nullptr,
                       std::string* error = nullptr);

    /// Real-time per-frame build driven by a TxFrameSpec.  Uses the sparse
    /// synthesizer when the frame's pulse is supported, otherwise the legacy
    /// modulate_one + rational resampler fallback.  Never mutates `spec`.
    bool build_frame(const TxFrameSpec& spec,
                     std::vector<std::complex<int16_t>>& out_sc16,
                     TxFrameBuildStats* stats = nullptr,
                     std::string* error = nullptr);

    /// Real-time split build.  On the sparse path the SYNC+SFD+STS prefix is
    /// returned as an immutable snapshot shared_ptr and only the PHR+payload
    /// tail is written into out.tail_sc16.  On the legacy fallback
    /// out.prefix_ref is cleared and out.tail_sc16 holds the full waveform, so
    /// the sender's scatter-gather code has a single code path.
    bool build_frame_split(const TxFrameSpec& spec,
                           TxSplitWaveform& out,
                           TxFrameBuildStats* stats = nullptr,
                           std::string* error = nullptr);

    const WaveformSynthConfig& config() const { return cfg_; }
    /// Spare capacity the pipeline should reserve for out_sc16.
    size_t max_native_samples_hint() const { return max_native_samples_hint_; }

    /// True when the sparse synthesizer was successfully prepared.
    bool sparse_synth_enabled() const { return sparse_synth_ != nullptr; }

private:
    bool build_legacy(const openuwb::hrp::tx::HrpModConfig& mod_cfg,
                      const uint8_t* psdu,
                      size_t psdu_len,
                      bool append_fcs,
                      float sc16_scale,
                      hrp::tx::TxGainMode gain_mode,
                      float amplitude_scale,
                      double digital_cfo_hz,
                      float nominal_peak,
                      std::vector<std::complex<int16_t>>& out_sc16,
                      dsp::Sc16QuantizeStats* quant_stats,
                      std::string* error);

    WaveformSynthConfig cfg_;
    bool prepared_ = false;
    openuwb::hrp::tx::HrpModScratch mod_scratch_;
    std::unique_ptr<openuwb::dsp::RationalResampler48_65Core> rs_48_65_;
    std::unique_ptr<openuwb::dsp::RationalResampler32_65Core> rs_32_65_;
    std::unique_ptr<hrp::tx::TxSparseSynth> sparse_synth_;
    std::vector<std::complex<float>> work_cf32_;
    std::vector<std::complex<float>> native_cf32_;
    std::vector<uint8_t> psdu_buf_;
    std::vector<uint8_t> frame_psdu_buf_;
    size_t max_native_samples_hint_ = 0;
};

} // namespace tx
} // namespace hrp
} // namespace openuwb
