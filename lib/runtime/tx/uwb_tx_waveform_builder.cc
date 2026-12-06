/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <openuwb/runtime/tx/tx_waveform_builder.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>

namespace openuwb {
namespace tx {

namespace {

bool file_exists(const std::string& p)
{
    std::ifstream f(p, std::ios::binary);
    return static_cast<bool>(f);
}

bool load_float_taps(const std::string& path,
                     std::vector<float>& out,
                     std::string& error)
{
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) {
        error = "cannot open TX resampler taps file: " + path;
        return false;
    }
    const auto bytes = f.tellg();
    if (bytes <= 0 || static_cast<size_t>(bytes) % sizeof(float) != 0) {
        error = "invalid float32 taps file size: " + path;
        return false;
    }
    out.resize(static_cast<size_t>(bytes) / sizeof(float));
    f.seekg(0);
    if (!f.read(reinterpret_cast<char*>(out.data()), bytes)) {
        error = "failed reading TX resampler taps file: " + path;
        return false;
    }
    return true;
}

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

bool ends_with(const std::string& s, const char* suffix)
{
    const size_t slen = s.size();
    const size_t tlen = std::char_traits<char>::length(suffix);
    return slen >= tlen && s.compare(slen - tlen, tlen, suffix) == 0;
}

/// Stable FNV-1a token for the SYNC+SFD+STS prefix configuration.  Shared by
/// build_frame() and build_frame_split() so a prefix synthesised by one path
/// is a cache hit for the other.
uint64_t prefix_generation_hash(const mod::HrpModConfig& mod_cfg,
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

/// Fill the shared sparse synthesizer params from a frame spec.  Both build
/// paths must agree bit-for-bit, so keep the mapping in one place.
void fill_sparse_frame_params(const TxFrameSpec& spec,
                              const mod::HrpModScratch& scratch,
                              size_t pulse_len,
                              size_t n_sfd,
                              size_t prefix_event_count,
                              dsp::TxSparseSynthFrameParams& params)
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

std::string resolve_tx_taps_path(double native_rate_hz,
                                 const std::string& explicit_res_dir)
{
    const bool cg400 = support::rate_matches_strict(
        support::kNativeRate491p52MHz, native_rate_hz, support::kUhdReadbackRateRelTol);
    const std::string fname = cg400 ? "tx_32_65.f32" : "tx_48_65.f32";

    std::vector<std::string> roots;
    if (!explicit_res_dir.empty())
        roots.push_back(explicit_res_dir);
    if (const char* env_res = std::getenv("UWB_RESOURCE_DIR")) {
        if (*env_res)
            roots.push_back(env_res);
    }
    if (const char* env_td = std::getenv("UWB_TESTDATA_DIR")) {
        if (*env_td)
            roots.push_back(env_td);
    }
#ifdef UWB_INSTALL_RESOURCE_DIR
    roots.push_back(UWB_INSTALL_RESOURCE_DIR);
#endif
#ifdef UWB_SOURCE_DATA_DIR
    roots.push_back(UWB_SOURCE_DATA_DIR);
#endif
#ifdef UWB_TESTDATA_DIR
    roots.push_back(UWB_TESTDATA_DIR);
#endif
    roots.push_back("data");
    roots.push_back("../data");
    roots.push_back("../../data");
    roots.push_back("../../../data");
    roots.push_back("testdata");
    roots.push_back("../testdata");
    roots.push_back("../../testdata");
    roots.push_back("../../../testdata");

    for (const auto& r : roots) {
        const std::string cand1 = r + "/resampler_tx/" + fname;
        if (file_exists(cand1))
            return cand1;
        const std::string cand2 = r + "/twr/m2a/taps/" + fname;
        if (file_exists(cand2))
            return cand2;
        const std::string cand3 = r + "/" + fname;
        if (file_exists(cand3))
            return cand3;
    }
    return {};
}

TxWaveformBuilder::TxWaveformBuilder(const TxWaveformConfig& cfg)
    : cfg_(cfg)
{
}

TxWaveformBuilder::~TxWaveformBuilder() = default;

bool TxWaveformBuilder::prepare(std::string& error)
{
    error.clear();
    if (!support::is_supported_uhd_native_rate(cfg_.native_rate_hz)) {
        error = "native_rate_hz must be 737.28 MS/s or 491.52 MS/s";
        return false;
    }

    if (!cfg_.input_file.empty()) {
        prepared_ = true;
        return true;
    }

    resolved_taps_path_ = cfg_.tx_taps_path.empty()
        ? resolve_tx_taps_path(cfg_.native_rate_hz, cfg_.resource_dir)
        : cfg_.tx_taps_path;
    if (resolved_taps_path_.empty()) {
        error = "cannot locate TX resampler taps file (tx_48_65.f32 / tx_32_65.f32)";
        return false;
    }

    std::vector<float> taps;
    if (!load_float_taps(resolved_taps_path_, taps, error))
        return false;

    const bool cg400 = support::rate_matches_strict(
        support::kNativeRate491p52MHz, cfg_.native_rate_hz, support::kUhdReadbackRateRelTol);
    rs_48_65_.reset();
    rs_32_65_.reset();
    if (cg400) {
        rs_32_65_ = std::make_unique<core::RationalResampler32_65Core>(taps);
    } else {
        rs_48_65_ = std::make_unique<core::RationalResampler48_65Core>(taps);
    }

    const size_t max_work = mod::kMaxHrpTxSamples;
    const size_t L_geom = cg400 ? 32 : 48;
    size_t max_native = cfg_.max_native_samples_hint;
    if (max_native == 0) {
        // Size from the configured frame geometry, with the historical
        // 512k-work floor, instead of always reserving the 4M-sample maximum.
        size_t work = 0;
        size_t n_sfd = 8;
        const int8_t* sfd = nullptr;
        if (cfg_.input_file.empty() &&
            mod::detail::sfd_lookup(cfg_.mod_cfg.sfd_mode, sfd, n_sfd)) {
            const size_t wire =
                cfg_.psdu.size() + (cfg_.append_fcs ? 2 : 0);
            work = mod::packet_samples_998p4(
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
    mod_scratch_.reserve(mod::kMaxHrpTxSamples > 0 ? 129 : 129, reserve_work);
    work_cf32_.reserve(reserve_work);
    native_cf32_.reserve(reserve_work);
    psdu_buf_.reserve(130);
    frame_psdu_buf_.reserve(130);

    if (cfg_.enable_sparse_synth) {
        dsp::TxSparseSynthConfig sparse_cfg;
        sparse_cfg.interp = cg400 ? 32u : 48u;
        sparse_cfg.decim = 65;
        sparse_cfg.native_rate_hz = cfg_.native_rate_hz;
        sparse_cfg.resampler_taps = taps;
        sparse_cfg.max_pulse_taps = 512;
        sparse_synth_ = std::make_unique<dsp::TxSparseSynth>();
        std::string sparse_error;
        if (!sparse_synth_->prepare(sparse_cfg, max_native_samples_hint_,
                                    sparse_error)) {
            // Non-fatal: build_frame() falls back to the legacy dense path.
            sparse_synth_.reset();
        }
    }

    prepared_ = true;
    error.clear();
    return true;
}

bool TxWaveformBuilder::build_once(const uint8_t* psdu,
                                   size_t psdu_len,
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
        return fail("TxWaveformBuilder not prepared");

    psdu_buf_.clear();
    if (psdu && psdu_len > 0) {
        psdu_buf_.assign(psdu, psdu + psdu_len);
        if (cfg_.append_fcs) {
            const uint16_t crc =
                codec::crc16_802154(psdu_buf_.data(), psdu_buf_.size());
            psdu_buf_.push_back(static_cast<uint8_t>(crc & 0xFFu));
            psdu_buf_.push_back(static_cast<uint8_t>((crc >> 8) & 0xFFu));
        }
    }

    size_t n_sfd = 8;
    const int8_t* sfd_ptr = nullptr;
    if (!mod::detail::sfd_lookup(cfg_.mod_cfg.sfd_mode, sfd_ptr, n_sfd))
        return fail("unsupported SFD mode");

    const size_t needed_work = mod::packet_samples_998p4(
        cfg_.mod_cfg.sync_repetitions, n_sfd, psdu_buf_.size(),
        cfg_.mod_cfg.insert_sts, &cfg_.mod_cfg.pulse);
    if (needed_work == 0)
        return fail("invalid HRP packet geometry");

    work_cf32_.resize(needed_work);
    size_t work_n = 0;
    if (!mod::modulate_one(
            psdu_buf_.empty() ? nullptr : psdu_buf_.data(),
            psdu_buf_.size(),
            cfg_.mod_cfg, mod_scratch_,
            work_cf32_.data(), work_cf32_.size(), work_n)) {
        return fail("mod::modulate_one failed");
    }

    const bool rs_ok = rs_32_65_
        ? run_resampler(*rs_32_65_, work_cf32_.data(), work_n, native_cf32_)
        : run_resampler(*rs_48_65_, work_cf32_.data(), work_n, native_cf32_);
    if (!rs_ok)
        return fail("TX resampling produced zero samples");

    out_sc16.resize(native_cf32_.size());
    if (!dsp::quantize_cf32_to_sc16(
            native_cf32_.data(), native_cf32_.size(),
            cfg_.sc16_scale, out_sc16.data(), stats)) {
        return fail("SC16 quantization failed (non-finite samples)");
    }
    return true;
}

bool TxWaveformBuilder::build_default(std::vector<std::complex<int16_t>>& out_sc16,
                                      dsp::Sc16QuantizeStats* stats,
                                      std::string* error)
{
    auto fail = [&](const std::string& msg) {
        if (error)
            *error = msg;
        return false;
    };
    if (!prepared_)
        return fail("TxWaveformBuilder not prepared");

    if (!cfg_.input_file.empty()) {
        std::ifstream f(cfg_.input_file, std::ios::binary | std::ios::ate);
        if (!f)
            return fail("cannot open TX input_file: " + cfg_.input_file);
        const auto bytes = f.tellg();
        if (bytes <= 0)
            return fail("empty TX input_file: " + cfg_.input_file);
        f.seekg(0);

        if (ends_with(cfg_.input_file, ".cf32")) {
            if (static_cast<size_t>(bytes) % sizeof(std::complex<float>) != 0)
                return fail("invalid .cf32 file size");
            const size_t n = static_cast<size_t>(bytes) / sizeof(std::complex<float>);
            native_cf32_.resize(n);
            if (!f.read(reinterpret_cast<char*>(native_cf32_.data()), bytes))
                return fail("failed reading .cf32 file");
            out_sc16.resize(n);
            if (!dsp::quantize_cf32_to_sc16(
                    native_cf32_.data(), n, cfg_.sc16_scale, out_sc16.data(), stats)) {
                return fail("SC16 quantization failed on .cf32 file");
            }
            return true;
        }

        if (static_cast<size_t>(bytes) % sizeof(std::complex<int16_t>) != 0)
            return fail("invalid .sc16 file size");
        const size_t n = static_cast<size_t>(bytes) / sizeof(std::complex<int16_t>);
        out_sc16.resize(n);
        if (!f.read(reinterpret_cast<char*>(out_sc16.data()), bytes))
            return fail("failed reading .sc16 file");
        return true;
    }

    return build_once(
        cfg_.psdu.empty() ? nullptr : cfg_.psdu.data(),
        cfg_.psdu.size(),
        out_sc16, stats, error);
}

bool TxWaveformBuilder::build_legacy(const mod::HrpModConfig& mod_cfg,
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
                                     std::string* error)
{
    auto fail = [&](const std::string& msg) {
        if (error)
            *error = msg;
        return false;
    };
    if (!prepared_)
        return fail("TxWaveformBuilder not prepared");
    if (psdu_len > 0 && !psdu)
        return fail("null PSDU");
    if (psdu_len + (append_fcs ? 2 : 0) > hrp::kMaxPsduBytes)
        return fail("PSDU (+ optional FCS) exceeds 127 bytes");

    psdu_buf_.clear();
    if (psdu_len > 0) {
        psdu_buf_.assign(psdu, psdu + psdu_len);
        if (append_fcs) {
            const uint16_t crc =
                codec::crc16_802154(psdu_buf_.data(), psdu_buf_.size());
            psdu_buf_.push_back(static_cast<uint8_t>(crc & 0xFFu));
            psdu_buf_.push_back(static_cast<uint8_t>((crc >> 8) & 0xFFu));
        }
    }

    size_t n_sfd = 8;
    const int8_t* sfd_ptr = nullptr;
    if (!mod::detail::sfd_lookup(mod_cfg.sfd_mode, sfd_ptr, n_sfd))
        return fail("unsupported SFD mode");

    const size_t needed_work = mod::packet_samples_998p4(
        mod_cfg.sync_repetitions, n_sfd, psdu_buf_.size(),
        mod_cfg.insert_sts, &mod_cfg.pulse);
    if (needed_work == 0)
        return fail("invalid HRP packet geometry");

    work_cf32_.resize(needed_work);
    size_t work_n = 0;
    if (!mod::modulate_one(
            psdu_buf_.empty() ? nullptr : psdu_buf_.data(),
            psdu_buf_.size(),
            mod_cfg, mod_scratch_,
            work_cf32_.data(), work_cf32_.size(), work_n)) {
        return fail("mod::modulate_one failed");
    }

    const bool rs_ok = rs_32_65_
        ? run_resampler(*rs_32_65_, work_cf32_.data(), work_n, native_cf32_)
        : run_resampler(*rs_48_65_, work_cf32_.data(), work_n, native_cf32_);
    if (!rs_ok)
        return fail("TX resampling produced zero samples");

    float scale = sc16_scale;
    if (gain_mode == dsp::TxGainMode::AutoPeak) {
        float peak = 0.0f;
        for (const auto& z : native_cf32_)
            peak = std::max(peak, std::abs(z));
        if (!(peak > 0.0f))
            return fail("TX waveform peak is zero");
        scale = 32767.0f * 0.99f * amplitude_scale / peak;
    } else if (gain_mode == dsp::TxGainMode::FixedNominal) {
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

bool TxWaveformBuilder::build_frame(const TxFrameSpec& spec,
                                    std::vector<std::complex<int16_t>>& out_sc16,
                                    TxFrameBuildStats* stats,
                                    std::string* error)
{
    using BuildClock = std::chrono::steady_clock;
    const auto t_build = BuildClock::now();
    auto stamp_build = [&]() {
        if (stats) {
            stats->build_us =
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
    if (stats)
        *stats = TxFrameBuildStats{};
    if (!prepared_)
        return fail("TxWaveformBuilder not prepared");

    if (!cfg_.input_file.empty()) {
        if (stats)
            stats->fallback_legacy = true;
        const bool ok = build_default(out_sc16, nullptr, error);
        if (ok)
            stamp_build();
        return ok;
    }

    if (spec.psdu.size() + (spec.append_fcs ? 2 : 0) > hrp::kMaxPsduBytes)
        return fail("PSDU (+ optional FCS) exceeds 127 bytes");

    if (sparse_synth_) {
        const auto t_ev = BuildClock::now();
        const size_t pulse_len = [&]() {
            if (!mod::ensure_pulse(spec.mod_cfg, mod_scratch_))
                return size_t(0);
            return mod_scratch_.pulse_len();
        }();
        if (pulse_len > 0 && sparse_synth_->supports_pulse(pulse_len)) {
            frame_psdu_buf_.clear();
            if (!spec.psdu.empty()) {
                frame_psdu_buf_.assign(spec.psdu.begin(), spec.psdu.end());
                if (spec.append_fcs) {
                    const uint16_t crc = codec::crc16_802154(
                        frame_psdu_buf_.data(), frame_psdu_buf_.size());
                    frame_psdu_buf_.push_back(
                        static_cast<uint8_t>(crc & 0xFFu));
                    frame_psdu_buf_.push_back(
                        static_cast<uint8_t>((crc >> 8) & 0xFFu));
                }
            }

            size_t n_sfd = 8;
            const int8_t* sfd_ptr = nullptr;
            if (mod::detail::sfd_lookup(spec.mod_cfg.sfd_mode, sfd_ptr, n_sfd)) {
                const size_t packet_samples = mod::packet_samples_998p4(
                    spec.mod_cfg.sync_repetitions, n_sfd,
                    frame_psdu_buf_.size(), spec.mod_cfg.insert_sts,
                    &spec.mod_cfg.pulse);
                if (packet_samples > 0) {
                    mod::PulseList pl;
                    size_t prefix_events = 0;
                    if (mod::generate_pulse_events(
                            frame_psdu_buf_.empty()
                                ? nullptr
                                : frame_psdu_buf_.data(),
                            frame_psdu_buf_.size(), spec.mod_cfg,
                            mod_scratch_, packet_samples, pl,
                            &prefix_events)) {
                        if (stats) {
                            stats->event_gen_us =
                                std::chrono::duration<double, std::micro>(
                                    BuildClock::now() - t_ev)
                                    .count();
                        }
                        dsp::TxSparseSynthFrameParams params;
                        fill_sparse_frame_params(spec, mod_scratch_, pulse_len,
                                                 n_sfd, prefix_events, params);

                        dsp::TxSparseSynthStats synth_stats;
                        std::string synth_error;
                        if (sparse_synth_->synthesize_sc16(
                                pl.events, pl.count, pl.packet_samples,
                                params, out_sc16, &synth_stats,
                                &synth_error)) {
                            if (stats) {
                                stats->used_sparse = true;
                                stats->synth = synth_stats;
                            }
                            if (error)
                                error->clear();
                            stamp_build();
                            return true;
                        }
                    }
                }
            }
        }
    }

    if (stats)
        stats->fallback_legacy = true;
    const bool legacy_ok =
        build_legacy(spec.mod_cfg,
                     spec.psdu.empty() ? nullptr : spec.psdu.data(),
                     spec.psdu.size(), spec.append_fcs,
                     spec.sc16_scale, spec.gain_mode,
                     spec.amplitude_scale, spec.digital_cfo_hz,
                     spec.nominal_peak, out_sc16, nullptr, error);
    if (legacy_ok)
        stamp_build();
    return legacy_ok;
}

bool TxWaveformBuilder::build_frame_split(const TxFrameSpec& spec,
                                          TxSplitWaveform& out,
                                          TxFrameBuildStats* stats,
                                          std::string* error)
{
    using BuildClock = std::chrono::steady_clock;
    // Only pay for two clock reads when a caller actually consumes the stats.
    BuildClock::time_point t_build;
    if (stats)
        t_build = BuildClock::now();
    auto stamp_build = [&]() {
        if (stats) {
            stats->build_us =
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
    if (stats)
        *stats = TxFrameBuildStats{};
    // Every exit leaves `out` fully defined for the scatter-gather sender.
    out.prefix_ref.reset();
    out.total_samples = 0;
    if (!prepared_)
        return fail("TxWaveformBuilder not prepared");

    if (!cfg_.input_file.empty()) {
        if (stats)
            stats->fallback_legacy = true;
        const bool ok = build_default(out.tail_sc16, nullptr, error);
        out.prefix_ref.reset();
        out.total_samples = out.tail_sc16.size();
        if (ok)
            stamp_build();
        return ok;
    }

    if (spec.psdu.size() + (spec.append_fcs ? 2 : 0) > hrp::kMaxPsduBytes)
        return fail("PSDU (+ optional FCS) exceeds 127 bytes");

    if (sparse_synth_) {
        BuildClock::time_point t_ev;
        if (stats)
            t_ev = BuildClock::now();
        const size_t pulse_len = [&]() {
            if (!mod::ensure_pulse(spec.mod_cfg, mod_scratch_))
                return size_t(0);
            return mod_scratch_.pulse_len();
        }();
        if (pulse_len > 0 && sparse_synth_->supports_pulse(pulse_len)) {
            frame_psdu_buf_.clear();
            if (!spec.psdu.empty()) {
                frame_psdu_buf_.assign(spec.psdu.begin(), spec.psdu.end());
                if (spec.append_fcs) {
                    const uint16_t crc = codec::crc16_802154(
                        frame_psdu_buf_.data(), frame_psdu_buf_.size());
                    frame_psdu_buf_.push_back(
                        static_cast<uint8_t>(crc & 0xFFu));
                    frame_psdu_buf_.push_back(
                        static_cast<uint8_t>((crc >> 8) & 0xFFu));
                }
            }

            size_t n_sfd = 8;
            const int8_t* sfd_ptr = nullptr;
            if (mod::detail::sfd_lookup(spec.mod_cfg.sfd_mode, sfd_ptr, n_sfd)) {
                const size_t packet_samples = mod::packet_samples_998p4(
                    spec.mod_cfg.sync_repetitions, n_sfd,
                    frame_psdu_buf_.size(), spec.mod_cfg.insert_sts,
                    &spec.mod_cfg.pulse);
                if (packet_samples > 0) {
                    mod::SplitPulseList split;
                    if (mod::generate_split_pulse_events(
                            frame_psdu_buf_.empty()
                                ? nullptr
                                : frame_psdu_buf_.data(),
                            frame_psdu_buf_.size(), spec.mod_cfg,
                            mod_scratch_, packet_samples, split,
                            /*unit_impulse_only=*/false)) {
                        if (stats) {
                            stats->event_gen_us =
                                std::chrono::duration<double, std::micro>(
                                    BuildClock::now() - t_ev)
                                    .count();
                        }
                        dsp::TxSparseSynthFrameParams params;
                        fill_sparse_frame_params(spec, mod_scratch_, pulse_len,
                                                 n_sfd, split.prefix_count,
                                                 params);
                        params.events_trusted = true;

                        dsp::TxSparseSynthSplitOutput synth_out;
                        synth_out.tail_sc16 = &out.tail_sc16;
                        dsp::TxSparseSynthStats synth_stats;
                        std::string synth_error;
                        if (sparse_synth_->synthesize_split_sc16(
                                split.prefix_events, split.prefix_count,
                                split.dynamic_events, split.dynamic_count,
                                split.packet_samples, params, synth_out,
                                stats ? &synth_stats : nullptr,
                                &synth_error)) {
                            out.prefix_ref = std::move(synth_out.prefix_ref);
                            out.total_samples =
                                synth_out.total_native_samples;
                            if (stats) {
                                stats->used_sparse = true;
                                stats->synth = synth_stats;
                            }
                            if (error)
                                error->clear();
                            stamp_build();
                            return true;
                        }
                    }
                }
            }
        }
    }

    if (stats)
        stats->fallback_legacy = true;
    out.prefix_ref.reset();
    const bool legacy_ok =
        build_legacy(spec.mod_cfg,
                     spec.psdu.empty() ? nullptr : spec.psdu.data(),
                     spec.psdu.size(), spec.append_fcs,
                     spec.sc16_scale, spec.gain_mode,
                     spec.amplitude_scale, spec.digital_cfo_hz,
                     spec.nominal_peak, out.tail_sc16, nullptr, error);
    out.total_samples = out.tail_sc16.size();
    if (legacy_ok)
        stamp_build();
    return legacy_ok;
}

} // namespace tx
} // namespace openuwb
