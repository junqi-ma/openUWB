/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Native TX waveform builder:
 *   998.4 MS/s HRP modulation (mod::generate_pulse_events +
 *   dsp::TxSparseSynth) OR the legacy mod::modulate_one
 *   -> 48/65 (737.28 MS/s) or 32/65 (491.52 MS/s) rational resampling
 *   -> CF32 -> SC16 quantization with peak scaling and saturation accounting.
 *
 * build_frame() is the real-time per-frame entry point.  Falls back
 * transparently to the legacy dense path for unsupported pulse shapes
 * (P > 512 taps) so callers never need to special-case it.
 */
#pragma once

#include <openuwb/support/api.h>
#include <openuwb/dsp/rational_resampler_core.h>
#include <openuwb/dsp/sc16_quantize.h>
#include <openuwb/dsp/tx_sparse_synth.h>
#include <openuwb/phy/hrp/tx/hrp_mod_core.h>
#include <openuwb/radio/uhd_backend_config.h>
#include <openuwb/runtime/tx/tx_frame_source.h>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace openuwb {
namespace tx {

struct TxWaveformConfig {
    mod::HrpModConfig mod_cfg;
    double native_rate_hz = support::kNativeRate737p28MHz; // 737.28e6 or 491.52e6
    std::string resource_dir;
    std::string tx_taps_path;   // explicit override; empty = auto-resolve
    float sc16_scale = 0.0f;    // <=0 = auto-scale to 32767 * 0.99 / peak
    std::vector<uint8_t> psdu;
    bool append_fcs = true;
    std::string input_file;     // optional pre-built .sc16 or .cf32 waveform

    /// Enable the sparse per-frame synthesizer for build_frame().  When
    /// false, or when the pulse is longer than TxSparseSynth::supports_pulse,
    /// build_frame() uses the legacy modulate_one + resampler path.
    bool enable_sparse_synth = true;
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
    dsp::TxSparseSynthStats synth;
};

/// Split waveform for the zero-copy scatter-gather sender.  `prefix_ref` is
/// null when the frame took the legacy dense path (or the sparse synthesizer
/// was unavailable); in that case `tail_sc16` holds the whole waveform.
struct TxSplitWaveform {
    std::shared_ptr<const dsp::TxPrefixSnapshot> prefix_ref;
    std::vector<std::complex<int16_t>> tail_sc16;
    size_t total_samples = 0;
};

class UWB_API TxWaveformBuilder {
public:
    explicit TxWaveformBuilder(const TxWaveformConfig& cfg);
    ~TxWaveformBuilder();

    TxWaveformBuilder(const TxWaveformBuilder&) = delete;
    TxWaveformBuilder& operator=(const TxWaveformBuilder&) = delete;

    bool prepare(std::string& error);

    /// Build native SC16 waveform for the given PSDU bytes (if append_fcs is
    /// true in cfg, IEEE FCS is appended internally without mutating `psdu`).
    bool build_once(const uint8_t* psdu,
                    size_t psdu_len,
                    std::vector<std::complex<int16_t>>& out_sc16,
                    dsp::Sc16QuantizeStats* stats = nullptr,
                    std::string* error = nullptr);

    /// Build using cfg_.psdu (or load cfg_.input_file when specified).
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

    const TxWaveformConfig& config() const { return cfg_; }
    const std::string& resolved_taps_path() const { return resolved_taps_path_; }

    /// Spare capacity the pipeline should reserve for out_sc16.
    size_t max_native_samples_hint() const { return max_native_samples_hint_; }

    /// True when the sparse synthesizer was successfully prepared.
    bool sparse_synth_enabled() const { return sparse_synth_ != nullptr; }

private:
    bool build_legacy(const mod::HrpModConfig& mod_cfg,
                      const uint8_t* psdu,
                      size_t psdu_len,
                      bool append_fcs,
                      float sc16_scale,
                      dsp::TxGainMode gain_mode,
                      float amplitude_scale,
                      double digital_cfo_hz,
                      float nominal_peak,
                      std::vector<std::complex<int16_t>>& out_sc16,
                      dsp::Sc16QuantizeStats* quant_stats,
                      std::string* error);

    TxWaveformConfig cfg_;
    bool prepared_ = false;
    std::string resolved_taps_path_;
    mod::HrpModScratch mod_scratch_;
    std::unique_ptr<core::RationalResampler48_65Core> rs_48_65_;
    std::unique_ptr<core::RationalResampler32_65Core> rs_32_65_;
    std::unique_ptr<dsp::TxSparseSynth> sparse_synth_;
    std::vector<std::complex<float>> work_cf32_;
    std::vector<std::complex<float>> native_cf32_;
    std::vector<uint8_t> psdu_buf_;
    std::vector<uint8_t> frame_psdu_buf_;
    size_t max_native_samples_hint_ = 0;
};

/// Resolve the default TX resampler tap file path for `native_rate_hz`.
UWB_API std::string resolve_tx_taps_path(double native_rate_hz,
                                         const std::string& explicit_res_dir = {});

} // namespace tx
} // namespace openuwb
