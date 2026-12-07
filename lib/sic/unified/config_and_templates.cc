/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Unified SIC: Config/Channel/Template conversions, identity hashes, the
 * scratch reservation/cache helpers and build_sic_reference_templates().
 * Bodies moved verbatim from uwb_sic_unified.cc.
 */

#include <openuwb/sic/sic_unified.h>
#include <openuwb/support/timing.h>

#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>

#include "internal/common_math.h"

namespace openuwb {
namespace sic {

using detail::hash_bytes;
using detail::hash_u64;
using detail::kFnvOffset;
using detail::kFnvPrime;

namespace {

inline void hash_words64(uint64_t& h, const void* data, size_t n)
{
    const auto* p8 = static_cast<const uint8_t*>(data);
    const size_t n64 = n / 8;
    for (size_t i = 0; i < n64; ++i) {
        uint64_t word = 0;
        std::memcpy(&word, p8 + i * 8, sizeof(word));
        h = (h ^ word) * kFnvPrime;
    }
    const auto* tail = p8 + n64 * 8;
    for (size_t i = 0; i < (n & 7); ++i) {
        h = (h ^ static_cast<uint64_t>(tail[i])) * kFnvPrime;
    }
}

} // namespace

// ---------------------------------------------------------------------------
// SicUnifiedChannel Conversions
// ---------------------------------------------------------------------------

void SicUnifiedChannel::from_discrete_cir(const DiscreteCirModel& m)
{
    valid = m.valid;
    backend = m.impulse_template ? SicEstimatorBackend::Ipatov : SicEstimatorBackend::DiscreteCir;
    status = m.status;
    reason = m.reason;
    model_id = m.model_id;
    q = m.q;
    cfo_hz = m.cfo_hz;
    phase_reference_sample = m.phase_reference_sample;
    observed_end_sample = m.observed_end_sample;
    training_lo = m.training_lo;
    training_hi = m.training_hi;
    fit_residual = m.fit_residual;
    gain_condition = m.gain_condition;
    repeats_confirmed = m.repeats_confirmed;
    lag_lo = m.lag_lo;
    tap_count = m.tap_count;
    active_count = m.active_count;
    active_lags = m.active_lags;
    taps = m.taps;
    impulse_template = m.impulse_template;
    cir_repetitions = m.cir_repetitions;
    n_paths = 0;
}

void SicUnifiedChannel::from_parametric(const SicModel& m)
{
    valid = m.valid;
    backend = SicEstimatorBackend::PathFractional;
    status = m.status;
    reason = m.reason;
    model_id = m.model_id;
    q = m.origin;
    cfo_hz = m.cfo_hz;
    phase_reference_sample = m.phase_reference_sample;
    observed_end_sample = m.observed_end_sample;
    training_lo = m.training_lo;
    training_hi = m.training_hi;
    fit_residual = m.fit_residual;
    gain_condition = m.gain_condition;
    repeats_confirmed = m.training_reps_confirmed;
    lag_lo = 0;
    tap_count = 0;
    active_count = 0;
    impulse_template = false;
    cir_repetitions = 0;
    n_paths = m.n_paths;
    for (size_t k = 0; k < kSicMaxPaths; ++k) {
        tau_abs[k] = m.tau_abs[k];
        gain[k] = m.gain[k];
    }
}

void SicUnifiedChannel::to_discrete_cir(DiscreteCirModel& m) const
{
    m.valid = valid;
    m.status = status;
    m.reason = reason;
    m.model_id = model_id;
    m.q = q;
    m.cfo_hz = cfo_hz;
    m.phase_reference_sample = phase_reference_sample;
    m.observed_end_sample = observed_end_sample;
    m.training_lo = training_lo;
    m.training_hi = training_hi;
    m.fit_residual = fit_residual;
    m.gain_condition = gain_condition;
    m.repeats_confirmed = repeats_confirmed;
    m.lag_lo = lag_lo;
    m.tap_count = tap_count;
    m.active_count = active_count;
    m.active_lags = active_lags;
    m.taps = taps;
    m.impulse_template = impulse_template;
    m.cir_repetitions = cir_repetitions;
}

void SicUnifiedChannel::to_parametric(SicModel& m) const
{
    m.valid = valid;
    m.state = valid ? SicState::Committed : SicState::Failed;
    m.status = status;
    m.reason = reason;
    m.model_id = model_id;
    m.origin = q;
    m.cfo_hz = cfo_hz;
    m.phase_reference_sample = phase_reference_sample;
    m.observed_end_sample = observed_end_sample;
    m.training_lo = training_lo;
    m.training_hi = training_hi;
    m.fit_residual = fit_residual;
    m.gain_condition = gain_condition;
    m.training_reps_confirmed = repeats_confirmed;
    m.n_paths = n_paths;
    for (size_t k = 0; k < kSicMaxPaths; ++k) {
        m.tau_abs[k] = tau_abs[k];
        m.gain[k] = gain[k];
    }
}

// ---------------------------------------------------------------------------
// SicUnifiedConfig Conversions
// ---------------------------------------------------------------------------

SicConfig SicUnifiedConfig::to_sic_config() const
{
    SicConfig c;
    c.mode = SicMode::Estimate;
    c.comm_code = comm_code;
    c.sync_reps = sync_reps;
    c.samples_per_symbol = samples_per_symbol;
    c.sample_rate = sample_rate;
    c.k_paths = k_paths;
    c.fit_reps = fit_reps;
    c.roi_lo = roi_lo;
    c.roi_hi = roi_hi;
    c.sub_roi_lo = sub_roi_lo;
    c.sub_roi_hi = sub_roi_hi;
    c.sub_min_overlap = sub_min_overlap;
    c.coarse_stride = coarse_stride;
    c.post_tail = post_tail;
    c.enable_fractional = enable_fractional;
    c.enable_cfo = enable_cfo;
    c.detect_threshold = detect_threshold;
    // Forward the S1 holdout gate.  Without it the PathFractional backend
    // rejects every window with "uncalibrated_validate_threshold".
    c.validate_threshold = validate_threshold;
    c.observed_end_sample = observed_end_sample;
    c.fit_residual_max = fit_residual_max;
    return c;
}

DiscreteCirConfig SicUnifiedConfig::to_discrete_cir_config() const
{
    DiscreteCirConfig c;
    c.ipatov_correlation = (backend == SicEstimatorBackend::Ipatov);
    c.allow_configured_profile = true;
    c.sparse_pulse_reconstruct = (backend == SicEstimatorBackend::Ipatov && sparse_pulse_reconstruct);
    c.comm_code = comm_code;
    c.sync_reps = sync_reps;
    c.samples_per_symbol = samples_per_symbol;
    c.sfd_mode = sfd_mode;
    c.sample_rate = sample_rate;
    c.fit_reps = fit_reps;
    c.fit_skip_reps = fit_skip_reps;
    c.roi_lo = roi_lo;
    c.roi_hi = roi_hi;
    c.lag_lo = lag_lo;
    c.tap_count = tap_count;
    c.peak_floor = peak_floor;
    c.peak_min_spacing = peak_min_spacing;
    c.active_radius = active_radius;
    c.lambda = lambda;
    c.coarse_stride = coarse_stride;
    c.detect_threshold = detect_threshold;
    c.fit_residual_max = fit_residual_max;
    c.gain_condition_max = gain_condition_max;
    c.max_window_samples = max_window_samples;
    c.max_packet_samples = max_packet_samples;
    return c;
}

openuwb::hrp::tx::ModConfig SicUnifiedConfig::to_hrp_mod_config() const
{
    openuwb::hrp::tx::ModConfig c;
    c.code_index = comm_code;
    c.sync_repetitions = sync_reps;
    c.sfd_mode = sfd_mode;
    c.peak_amplitude = 0.8f;
    return c;
}

// ---------------------------------------------------------------------------
// SicUnifiedTemplates Conversions
// ---------------------------------------------------------------------------

SicTemplates SicUnifiedTemplates::to_sic_templates() const
{
    SicTemplates t;
    t.sync = sync;
    t.sync_len = sync_len;
    t.preamble = preamble;
    t.preamble_len = preamble_len;
    return t;
}

DiscreteCirTemplates SicUnifiedTemplates::to_discrete_cir_templates() const
{
    DiscreteCirTemplates t;
    t.sync = sync;
    t.sync_len = sync_len;
    t.train = preamble;
    t.train_len = preamble_len;
    return t;
}

// ---------------------------------------------------------------------------
// Hash Identity Computations
// ---------------------------------------------------------------------------

uint64_t compute_unified_config_hash(const SicUnifiedConfig& cfg)
{
    uint64_t h = kFnvOffset;
    hash_u64(h, 0x534943554e494631ull); // "SICUNIF1"
    hash_u64(h, static_cast<uint64_t>(cfg.comm_code));
    hash_u64(h, static_cast<uint64_t>(cfg.sync_reps));
    hash_u64(h, static_cast<uint64_t>(cfg.samples_per_symbol));
    uint64_t fs_bits = 0;
    std::memcpy(&fs_bits, &cfg.sample_rate, sizeof(double));
    hash_u64(h, fs_bits);
    if (cfg.sfd_mode) {
        hash_bytes(h, cfg.sfd_mode, std::strlen(cfg.sfd_mode));
    }
    hash_u64(h, static_cast<uint64_t>(cfg.backend));
    hash_u64(h, cfg.sparse_pulse_reconstruct ? 1ull : 0ull);
    hash_u64(h, static_cast<uint64_t>(cfg.fit_reps));
    hash_u64(h, static_cast<uint64_t>(cfg.fit_skip_reps));
    hash_u64(h, cfg.allow_partial_window_clip ? 1ull : 0ull);
    hash_u64(h, cfg.enable_empirical_phase_tracking ? 1ull : 0ull);
    hash_u64(h, static_cast<uint64_t>(cfg.lag_lo));
    hash_u64(h, static_cast<uint64_t>(cfg.tap_count));
    hash_u64(h, static_cast<uint64_t>(cfg.k_paths));
    hash_u64(h, static_cast<uint64_t>(cfg.post_tail));
    return h;
}

uint64_t compute_unified_template_hash(const SicUnifiedTemplates& tmpl)
{
    uint64_t h = kFnvOffset;
    hash_u64(h, 0x54454d504c415431ull); // "TEMPLAT1"
    hash_u64(h, static_cast<uint64_t>(tmpl.sync_len));
    if (tmpl.sync && tmpl.sync_len > 0) {
        hash_words64(h, tmpl.sync, tmpl.sync_len * sizeof(std::complex<float>));
    }
    hash_u64(h, static_cast<uint64_t>(tmpl.preamble_len));
    if (tmpl.preamble && tmpl.preamble_len > 0) {
        hash_words64(h, tmpl.preamble, tmpl.preamble_len * sizeof(std::complex<float>));
    }
    hash_u64(h, static_cast<uint64_t>(tmpl.impulse_sync_len));
    if (tmpl.impulse_sync && tmpl.impulse_sync_len > 0) {
        hash_words64(h, tmpl.impulse_sync, tmpl.impulse_sync_len * sizeof(std::complex<float>));
    }
    return h;
}

// ---------------------------------------------------------------------------
// SicUnifiedScratch Reservation & Cache Management
// ---------------------------------------------------------------------------

void SicUnifiedScratch::reserve(size_t max_window_samples, size_t max_packet_samples)
{
    if (max_packet_samples == 0) {
        max_packet_samples = max_window_samples;
    }
    if (max_window_samples > capacity_window_samples) {
        capacity_window_samples = max_window_samples;
    }
    if (max_packet_samples > capacity_packet_samples) {
        capacity_packet_samples = max_packet_samples;
    }

    discrete.reserve(capacity_window_samples);
    fullpacket.reserve(capacity_window_samples);
    modulator.reserve(127, capacity_packet_samples);
    demod.reserve(capacity_window_samples);

    if (work_waveform.capacity() < capacity_packet_samples) {
        work_waveform.reserve(capacity_packet_samples);
    }
    work_waveform.resize(capacity_packet_samples);

    if (work_accum.capacity() < capacity_window_samples) {
        work_accum.reserve(capacity_window_samples);
    }
    work_accum.resize(capacity_window_samples);

    if (work_rot.capacity() < capacity_window_samples) {
        work_rot.reserve(capacity_window_samples);
    }
    work_rot.resize(capacity_window_samples);

    if (work_phr_bits.capacity() < 19) {
        work_phr_bits.reserve(19);
    }
    work_phr_bits.resize(19);

    if (work_wire_psdu.capacity() < hrp::kMaxPsduBytes) {
        work_wire_psdu.reserve(hrp::kMaxPsduBytes);
    }
    work_wire_psdu.resize(hrp::kMaxPsduBytes);
}

bool SicUnifiedScratch::cache_matches(const SicUnifiedConfig& cfg, const SicUnifiedTemplates& tmpl) const
{
    if (!prepared || !preamble_cache_valid) {
        return false;
    }
    const uint64_t ch = compute_unified_config_hash(cfg);
    const uint64_t th = compute_unified_template_hash(tmpl);
    return (config_hash == ch && template_hash == th &&
            preamble_cache_config_hash == ch &&
            preamble_cache_template_hash == th);
}

void SicUnifiedScratch::invalidate_cache()
{
    preamble_cache_valid = false;
    preamble_cache_config_hash = 0;
    preamble_cache_template_hash = 0;
    cached_preamble_samples = 0;
    cached_sync_vec.clear();
    cached_preamble_waveform.clear();
    cached_preamble_events.clear();
    cached_preamble_unit_waveform.clear();
    cached_sfd_signs.fill(0);
    cached_sfd_len = 0;
    config_hash = 0;
    template_hash = 0;
    prepared = false;
}

bool build_sic_reference_templates(size_t code_index,
                                   size_t sync_reps,
                                   const std::string& sfd_mode,
                                   SicReferenceTemplates& out,
                                   std::string* error)
{
    out.sync.clear();
    out.preamble.clear();
    out.templates = SicUnifiedTemplates{};

    openuwb::hrp::tx::ModConfig mod_cfg;
    mod_cfg.code_index = code_index;
    mod_cfg.sync_repetitions = 1;
    mod_cfg.sfd_mode = sfd_mode.empty() ? "4z2" : sfd_mode.c_str();
    mod_cfg.peak_amplitude = 0.8f;

    openuwb::hrp::tx::ModScratch mod_scratch;
    constexpr size_t kSymbolSamples = 1016;
    const size_t prefix_cap = 64 * kSymbolSamples;
    mod_scratch.reserve(1, prefix_cap);
    std::vector<std::complex<float>> prefix(prefix_cap);
    size_t prefix_n = 0;
    if (!openuwb::hrp::tx::modulate_prefix_waveform(
            mod_cfg, mod_scratch, prefix.data(), prefix.size(), prefix_n) ||
        prefix_n < kSymbolSamples) {
        if (error) {
            *error = "cannot build SIC interferer SYNC template";
        }
        return false;
    }

    out.sync.assign(prefix.begin(), prefix.begin() + kSymbolSamples);
    out.preamble.reserve(sync_reps * out.sync.size());
    for (size_t rep = 0; rep < sync_reps; ++rep) {
        out.preamble.insert(out.preamble.end(), out.sync.begin(), out.sync.end());
    }

    out.templates.sync = out.sync.data();
    out.templates.sync_len = out.sync.size();
    out.templates.preamble = out.preamble.data();
    out.templates.preamble_len = out.preamble.size();
    return true;
}

} // namespace sic
} // namespace openuwb
