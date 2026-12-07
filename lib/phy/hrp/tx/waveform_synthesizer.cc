/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Stage C: native-rate SC16 waveform synthesis.
 *
 * The sparse path (detail::SparseSynth) turns the 998.4 MS/s pulse events into
 * 737.28 / 491.52 MS/s SC16 samples with a composite polyphase kernel.  When
 * the pulse is unsupported or the sparse synthesizer is disabled, the dense
 * fallback expands the work-grid waveform and runs the rational resampler.
 *
 * PSDU/FCS assembly, SFD resolution and work-grid geometry live in the small
 * file-local helpers below so synthesize() and synthesize_split() cannot
 * drift apart.
 */

#include <openuwb/phy/hrp/tx/waveform_synthesizer.h>

#include <openuwb/phy/hrp/tx/detail/sparse_synth.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

namespace openuwb {
namespace hrp {
namespace tx {

namespace {

template <typename Resampler>
bool run_resampler(Resampler& rs,
                   const std::complex<float>* in,
                   size_t n_in,
                   std::vector<std::complex<float>>& out)
{
    rs.reset();
    const size_t expected = rs.expected_output_length(n_in);
    out.resize(expected);
    size_t produced = rs.process(in, n_in, out.data(), out.size()).produced;
    while (produced < out.size() && !rs.flush_complete()) {
        const size_t n = rs.flush(out.data() + produced, out.size() - produced);
        if (n == 0)
            break;
        produced += n;
    }
    out.resize(produced);
    return produced > 0;
}

/// Stable FNV-1a token for the SYNC+SFD+STS prefix configuration.  Shared by
/// synthesize() and synthesize_split() so a prefix synthesised by one path is
/// a cache hit for the other.
uint64_t prefix_generation_hash(const ModConfig& mod_cfg,
                                size_t n_sfd,
                                uint64_t pulse_generation)
{
    uint64_t gen = 1469598103934665603ull;
    auto mix = [&gen](uint64_t v) {
        gen ^= v;
        gen *= 1099511628211ull;
    };
    mix(mod_cfg.code_index);
    mix(mod_cfg.sync_repetitions);
    mix(static_cast<uint64_t>(n_sfd));
    mix(mod_cfg.insert_sts ? 1u : 0u);
    mix(pulse_generation);
    for (const char* p = mod_cfg.sfd_mode; p && *p; ++p)
        mix(static_cast<uint64_t>(static_cast<unsigned char>(*p)));
    return gen;
}

/// Wire PSDU = caller bytes + optional IEEE FCS.  The CRC is computed inline:
/// waveform_synthesizer.cc must not call append_ieee_fcs (qa_uwb_twr_frame.cc
/// asserts pulse.h is the single production FCS owner).
bool assemble_wire_psdu(const uint8_t* psdu,
                        size_t psdu_len,
                        bool append_fcs,
                        std::vector<uint8_t>& out,
                        std::string& error)
{
    out.clear();
    if (psdu_len > 0 && !psdu) {
        error = "null PSDU";
        return false;
    }
    if (psdu_len + (append_fcs ? 2 : 0) > hrp::kMaxPsduBytes) {
        error = "PSDU (+ optional FCS) exceeds 127 bytes";
        return false;
    }
    if (psdu_len == 0)
        return true;
    out.assign(psdu, psdu + psdu_len);
    if (append_fcs) {
        const uint16_t crc =
            hrp::codec::crc16_802154(out.data(), out.size());
        out.push_back(static_cast<uint8_t>(crc & 0xFFu));
        out.push_back(static_cast<uint8_t>((crc >> 8) & 0xFFu));
    }
    return true;
}

/// Resolve the SFD, pulse taps and work-grid geometry shared by both sparse
/// entry points.  Returns false when the frame must take the legacy path.
bool sparse_geometry(const ModConfig& mod_cfg,
                     size_t wire_psdu,
                     ModScratch& scratch,
                     size_t& pulse_len,
                     size_t& n_sfd,
                     size_t& packet_samples)
{
    pulse_len = 0;
    n_sfd = 8;
    const int8_t* sfd_ptr = nullptr;
    if (!detail::sfd_lookup(mod_cfg.sfd_mode, sfd_ptr, n_sfd))
        return false;
    if (!ensure_pulse(mod_cfg, scratch))
        return false;
    pulse_len = scratch.pulse_len();
    if (pulse_len == 0)
        return false;
    packet_samples = packet_samples_998p4(
        mod_cfg.sync_repetitions, n_sfd, wire_psdu, mod_cfg.insert_sts,
        &mod_cfg.pulse);
    return packet_samples > 0;
}

/// Fill the shared sparse synthesizer params from a frame spec.  Both paths
/// must agree bit-for-bit, so keep the mapping in one place.
void fill_sparse_frame_params(const FrameSynthSpec& spec,
                              const ModScratch& scratch,
                              size_t pulse_len,
                              size_t n_sfd,
                              size_t prefix_event_count,
                              detail::SparseSynthFrameParams& params)
{
    params.pulse_taps = scratch.pulse_data();
    params.pulse_len = pulse_len;
    params.peak_amplitude = spec.mod_cfg.peak_amplitude;
    params.amplitude_scale = spec.amplitude_scale;
    params.sc16_scale = spec.sc16_scale;
    params.nominal_peak = spec.nominal_peak;
    params.gain_mode = spec.gain_mode;
    params.digital_cfo_hz = spec.digital_cfo_hz;
    params.prefix_event_count = prefix_event_count;
    params.enable_prefix_snapshot = true;
    params.prefix_generation =
        prefix_generation_hash(spec.mod_cfg, n_sfd, scratch.pulse_generation);
}

} // namespace

WaveformSynthesizer::WaveformSynthesizer(const SynthConfig& cfg)
    : cfg_(cfg)
{
}

WaveformSynthesizer::~WaveformSynthesizer() = default;

bool WaveformSynthesizer::prepare(std::string& error)
{
    error.clear();
    if (!support::is_supported_uhd_native_rate(cfg_.native_rate_hz)) {
        error = "native_rate_hz must be 737.28 MS/s or 491.52 MS/s";
        return false;
    }

    if (cfg_.resampler_taps.empty()) {
        error = "WaveformSynthesizer requires resampler_taps (load them via runtime::ResourceLocator)";
        return false;
    }
    const std::vector<float>& taps = cfg_.resampler_taps;

    const bool cg400 = support::rate_matches_strict(
        support::kNativeRate491p52MHz, cfg_.native_rate_hz, support::kUhdReadbackRateRelTol);
    rs_48_65_.reset();
    rs_32_65_.reset();
    if (cg400) {
        rs_32_65_ = std::make_unique<openuwb::dsp::RationalResampler32_65Core>(taps);
    } else {
        rs_48_65_ = std::make_unique<openuwb::dsp::RationalResampler48_65Core>(taps);
    }

    const size_t max_work = kMaxHrpTxSamples;
    const size_t L_geom = cg400 ? 32 : 48;
    size_t max_native = cfg_.max_native_samples_hint;
    if (max_native == 0) {
        // Size from the configured frame geometry, with the historical
        // 512k-work floor, instead of always reserving the 4M-sample maximum.
        size_t work = 0;
        size_t n_sfd = 8;
        const int8_t* sfd = nullptr;
        if (detail::sfd_lookup(cfg_.mod_cfg.sfd_mode, sfd, n_sfd)) {
            const size_t wire =
                cfg_.psdu.size() + (cfg_.append_fcs ? 2 : 0);
            work = packet_samples_998p4(
                cfg_.mod_cfg.sync_repetitions, n_sfd, wire,
                cfg_.mod_cfg.insert_sts, &cfg_.mod_cfg.pulse);
        }
        work = std::max<size_t>(work, 512 * 1024);
        max_native = static_cast<size_t>(
            ((static_cast<uint64_t>(work) - 1) * L_geom + taps.size() + 64) /
            65);
    }
    max_native_samples_hint_ = max_native;

    const size_t reserve_work = std::min<size_t>(
        max_work,
        std::max<size_t>(512 * 1024,
                         (max_native * 65) / (cg400 ? 32 : 48) + 4096));
    mod_scratch_.reserve(kMaxHrpTxSamples > 0 ? 129 : 129, reserve_work);
    work_cf32_.reserve(reserve_work);
    native_cf32_.reserve(reserve_work);
    psdu_buf_.reserve(130);
    frame_psdu_buf_.reserve(130);

    if (cfg_.enable_sparse_synth) {
        detail::SparseSynthConfig sparse_cfg;
        sparse_cfg.interp = cg400 ? 32u : 48u;
        sparse_cfg.decim = 65;
        sparse_cfg.native_rate_hz = cfg_.native_rate_hz;
        sparse_cfg.resampler_taps = taps;
        sparse_cfg.max_pulse_taps = 512;
        sparse_cfg.enable_stage_profile = cfg_.enable_sparse_profile;
        sparse_synth_ = std::make_unique<detail::SparseSynth>();
        std::string sparse_error;
        if (!sparse_synth_->prepare(sparse_cfg, max_native_samples_hint_,
                                    sparse_error)) {
            // Non-fatal: synthesize() falls back to the legacy dense path.
            sparse_synth_.reset();
        }
    }

    prepared_ = true;
    error.clear();
    return true;
}

bool WaveformSynthesizer::build_native_cf32(const ModConfig& mod_cfg,
                                            const uint8_t* psdu,
                                            size_t psdu_len,
                                            bool append_fcs,
                                            std::string* error)
{
    auto fail = [&](const std::string& msg) {
        if (error)
            *error = msg;
        return false;
    };
    std::string wire_error;
    if (!assemble_wire_psdu(psdu, psdu_len, append_fcs, psdu_buf_,
                            wire_error))
        return fail(wire_error);

    size_t n_sfd = 8;
    const int8_t* sfd_ptr = nullptr;
    if (!detail::sfd_lookup(mod_cfg.sfd_mode, sfd_ptr, n_sfd))
        return fail("unsupported SFD mode");

    const size_t needed_work = packet_samples_998p4(
        mod_cfg.sync_repetitions, n_sfd, psdu_buf_.size(),
        mod_cfg.insert_sts, &mod_cfg.pulse);
    if (needed_work == 0)
        return fail("invalid HRP packet geometry");

    work_cf32_.resize(needed_work);
    size_t work_n = 0;
    if (!modulate_waveform(
            psdu_buf_.empty() ? nullptr : psdu_buf_.data(),
            psdu_buf_.size(),
            mod_cfg, mod_scratch_,
            work_cf32_.data(), work_cf32_.size(), work_n)) {
        return fail("openuwb::hrp::tx::modulate_waveform failed");
    }

    const bool rs_ok = rs_32_65_
        ? run_resampler(*rs_32_65_, work_cf32_.data(), work_n, native_cf32_)
        : run_resampler(*rs_48_65_, work_cf32_.data(), work_n, native_cf32_);
    if (!rs_ok)
        return fail("TX resampling produced zero samples");
    return true;
}

bool WaveformSynthesizer::synthesize_default(
    std::vector<std::complex<int16_t>>& out_sc16,
    dsp::Sc16QuantizeStats* stats,
    std::string* error)
{
    auto fail = [&](const std::string& msg) {
        if (error)
            *error = msg;
        return false;
    };
    if (!prepared_)
        return fail("WaveformSynthesizer not prepared");

    if (!build_native_cf32(cfg_.mod_cfg,
                           cfg_.psdu.empty() ? nullptr : cfg_.psdu.data(),
                           cfg_.psdu.size(), cfg_.append_fcs, error))
        return false;

    out_sc16.resize(native_cf32_.size());
    if (!dsp::quantize_cf32_to_sc16(
            native_cf32_.data(), native_cf32_.size(),
            cfg_.sc16_scale, out_sc16.data(), stats)) {
        return fail("SC16 quantization failed (non-finite samples)");
    }
    return true;
}

bool WaveformSynthesizer::build_legacy(const ModConfig& mod_cfg,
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
                                       std::string* error)
{
    auto fail = [&](const std::string& msg) {
        if (error)
            *error = msg;
        return false;
    };
    if (!prepared_)
        return fail("WaveformSynthesizer not prepared");
    if (!build_native_cf32(mod_cfg, psdu, psdu_len, append_fcs, error))
        return false;

    float scale = sc16_scale;
    if (gain_mode == GainMode::AutoPeak) {
        float peak = 0.0f;
        for (const auto& z : native_cf32_)
            peak = std::max(peak, std::abs(z));
        if (!(peak > 0.0f))
            return fail("TX waveform peak is zero");
        scale = 32767.0f * 0.99f * amplitude_scale / peak;
    } else if (gain_mode == GainMode::FixedNominal) {
        const float denom = (nominal_peak > 0.0f)
            ? nominal_peak
            : mod_cfg.peak_amplitude;
        if (!(denom > 0.0f))
            return fail("invalid nominal/peak amplitude");
        scale = 32767.0f * 0.99f * amplitude_scale / denom;
    } else {
        if (!(sc16_scale > 0.0f))
            return fail("ExplicitScale requires sc16_scale > 0");
        scale = sc16_scale * amplitude_scale;
    }

    if (digital_cfo_hz != 0.0) {
        if (!(cfg_.native_rate_hz > 0.0))
            return fail("digital CFO requires native_rate_hz > 0");
        constexpr double kTwoPi = 6.283185307179586476925286766559;
        const double omega = kTwoPi * digital_cfo_hz / cfg_.native_rate_hz;
        if (!std::isfinite(omega))
            return fail("non-finite digital CFO");
        for (size_t k = 0; k < native_cf32_.size(); ++k) {
            const double ph = omega * static_cast<double>(k);
            const std::complex<float> rot(
                static_cast<float>(std::cos(ph)),
                static_cast<float>(std::sin(ph)));
            native_cf32_[k] *= rot;
        }
    }

    out_sc16.resize(native_cf32_.size());
    if (!dsp::quantize_cf32_to_sc16(
            native_cf32_.data(), native_cf32_.size(),
            scale, out_sc16.data(), quant_stats)) {
        return fail("SC16 quantization failed (non-finite samples)");
    }
    return true;
}

bool WaveformSynthesizer::synthesize(const FrameSynthSpec& spec,
                                     std::vector<std::complex<int16_t>>& out_sc16,
                                     SynthDiagnostics* diag,
                                     dsp::Sc16QuantizeStats* quant_stats,
                                     std::string* error)
{
    using BuildClock = std::chrono::steady_clock;
    const auto t_build = BuildClock::now();
    auto stamp_build = [&]() {
        if (diag) {
            diag->build_us =
                std::chrono::duration<double, std::micro>(BuildClock::now() -
                                                          t_build)
                    .count();
        }
    };
    auto fail = [&](const std::string& msg) {
        if (error)
            *error = msg;
        stamp_build();
        return false;
    };
    if (diag)
        *diag = SynthDiagnostics{};
    if (!prepared_)
        return fail("WaveformSynthesizer not prepared");

    if (spec.psdu.size() + (spec.append_fcs ? 2 : 0) > hrp::kMaxPsduBytes)
        return fail("PSDU (+ optional FCS) exceeds 127 bytes");
    if (spec.gain_mode == GainMode::ExplicitScale &&
        !(spec.sc16_scale > 0.0f))
        return fail("ExplicitScale requires sc16_scale > 0");
    if (!std::isfinite(spec.digital_cfo_hz))
        return fail("non-finite digital CFO");

    if (sparse_synth_) {
        const auto t_ev = BuildClock::now();
        std::string wire_error;
        size_t pulse_len = 0;
        size_t n_sfd = 8;
        size_t packet_samples = 0;
        const bool wire_ok = assemble_wire_psdu(
            spec.psdu.empty() ? nullptr : spec.psdu.data(), spec.psdu.size(),
            spec.append_fcs, frame_psdu_buf_, wire_error);
        if (wire_ok &&
            sparse_geometry(spec.mod_cfg, frame_psdu_buf_.size(),
                            mod_scratch_, pulse_len, n_sfd,
                            packet_samples) &&
            sparse_synth_->supports_pulse(pulse_len)) {
            PulseEventList pl;
            size_t prefix_events = 0;
            if (encode_pulse_events(
                    frame_psdu_buf_.empty() ? nullptr
                                            : frame_psdu_buf_.data(),
                    frame_psdu_buf_.size(), spec.mod_cfg,
                    mod_scratch_, packet_samples, pl,
                    ImpulseMode::Shaped, &prefix_events)) {
                if (diag) {
                    diag->event_gen_us =
                        std::chrono::duration<double, std::micro>(
                            BuildClock::now() - t_ev)
                            .count();
                }
                detail::SparseSynthFrameParams params;
                fill_sparse_frame_params(spec, mod_scratch_, pulse_len,
                                         n_sfd, prefix_events, params);

                SparseSynthStats synth_stats;
                std::string synth_error;
                if (sparse_synth_->synthesize_sc16(
                        pl.events, pl.count, pl.packet_samples,
                        params, out_sc16, &synth_stats,
                        &synth_error)) {
                    if (diag) {
                        diag->used_sparse = true;
                        diag->synth = synth_stats;
                    }
                    if (error)
                        error->clear();
                    stamp_build();
                    return true;
                }
            }
        }
    }

    const bool legacy_ok =
        build_legacy(spec.mod_cfg,
                     spec.psdu.empty() ? nullptr : spec.psdu.data(),
                     spec.psdu.size(), spec.append_fcs,
                     spec.sc16_scale, spec.gain_mode,
                     spec.amplitude_scale, spec.digital_cfo_hz,
                     spec.nominal_peak, out_sc16, quant_stats, error);
    if (legacy_ok) {
        // Only a successful dense build counts as a fallback; a fail-closed
        // error (e.g. an invalid sfd_mode) must not be reported as one.
        if (diag)
            diag->fallback_legacy = true;
        stamp_build();
    }
    return legacy_ok;
}

bool WaveformSynthesizer::synthesize_split(const FrameSynthSpec& spec,
                                           SplitWaveform& out,
                                           SynthDiagnostics* diag,
                                           std::string* error)
{
    using BuildClock = std::chrono::steady_clock;
    // Only pay for two clock reads when a caller actually consumes the stats.
    BuildClock::time_point t_build;
    if (diag)
        t_build = BuildClock::now();
    auto stamp_build = [&]() {
        if (diag) {
            diag->build_us =
                std::chrono::duration<double, std::micro>(BuildClock::now() -
                                                          t_build)
                    .count();
        }
    };
    auto fail = [&](const std::string& msg) {
        if (error)
            *error = msg;
        stamp_build();
        return false;
    };
    if (diag)
        *diag = SynthDiagnostics{};
    // Every exit leaves `out` fully defined for the scatter-gather sender.
    out.prefix_ref.reset();
    out.total_samples = 0;
    if (!prepared_)
        return fail("WaveformSynthesizer not prepared");

    if (spec.psdu.size() + (spec.append_fcs ? 2 : 0) > hrp::kMaxPsduBytes)
        return fail("PSDU (+ optional FCS) exceeds 127 bytes");
    if (spec.gain_mode == GainMode::ExplicitScale &&
        !(spec.sc16_scale > 0.0f))
        return fail("ExplicitScale requires sc16_scale > 0");
    if (!std::isfinite(spec.digital_cfo_hz))
        return fail("non-finite digital CFO");

    if (sparse_synth_) {
        BuildClock::time_point t_ev;
        if (diag)
            t_ev = BuildClock::now();
        std::string wire_error;
        size_t pulse_len = 0;
        size_t n_sfd = 8;
        size_t packet_samples = 0;
        const bool wire_ok = assemble_wire_psdu(
            spec.psdu.empty() ? nullptr : spec.psdu.data(), spec.psdu.size(),
            spec.append_fcs, frame_psdu_buf_, wire_error);
        if (wire_ok &&
            sparse_geometry(spec.mod_cfg, frame_psdu_buf_.size(),
                            mod_scratch_, pulse_len, n_sfd,
                            packet_samples) &&
            sparse_synth_->supports_pulse(pulse_len)) {
            SplitPulseEvents split;
            if (encode_split_pulse_events(
                    frame_psdu_buf_.empty() ? nullptr
                                            : frame_psdu_buf_.data(),
                    frame_psdu_buf_.size(), spec.mod_cfg,
                    mod_scratch_, packet_samples, split,
                    ImpulseMode::Shaped)) {
                if (diag) {
                    diag->event_gen_us =
                        std::chrono::duration<double, std::micro>(
                            BuildClock::now() - t_ev)
                            .count();
                }
                detail::SparseSynthFrameParams params;
                fill_sparse_frame_params(spec, mod_scratch_, pulse_len,
                                         n_sfd, split.prefix_count, params);
                params.events_trusted = true;

                detail::SparseSynthSplitOutput synth_out;
                synth_out.tail_sc16 = &out.tail_sc16;
                SparseSynthStats synth_stats;
                std::string synth_error;
                if (sparse_synth_->synthesize_split_sc16(
                        split.prefix_events, split.prefix_count,
                        split.dynamic_events, split.dynamic_count,
                        split.packet_samples, params, synth_out,
                        diag ? &synth_stats : nullptr,
                        &synth_error)) {
                    out.prefix_ref = std::move(synth_out.prefix_ref);
                    out.total_samples = synth_out.total_native_samples;
                    if (diag) {
                        diag->used_sparse = true;
                        diag->synth = synth_stats;
                    }
                    if (error)
                        error->clear();
                    stamp_build();
                    return true;
                }
            }
        }
    }

    out.prefix_ref.reset();
    const bool legacy_ok =
        build_legacy(spec.mod_cfg,
                     spec.psdu.empty() ? nullptr : spec.psdu.data(),
                     spec.psdu.size(), spec.append_fcs,
                     spec.sc16_scale, spec.gain_mode,
                     spec.amplitude_scale, spec.digital_cfo_hz,
                     spec.nominal_peak, out.tail_sc16, nullptr, error);
    out.total_samples = out.tail_sc16.size();
    if (legacy_ok) {
        // Only a successful dense build counts as a fallback; a fail-closed
        // error (e.g. an invalid sfd_mode) must not be reported as one.
        if (diag)
            diag->fallback_legacy = true;
        stamp_build();
    }
    return legacy_ok;
}

} // namespace tx
} // namespace hrp
} // namespace openuwb
