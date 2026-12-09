/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Private helpers shared by the parametric preamble estimate and apply TUs:
 * the config/model FNV identities, the terminal-state setter, and the SicResult
 * reset used by sic_one.  Arithmetic and hash order are copied verbatim from
 * the former uwb_preamble_sic_core.cc.  NOT installed.
 */

#pragma once

#include <openuwb/sic/preamble_sic_core.h>

#include "internal/common_math.h"

#include <algorithm>
#include <cstdint>
#include <cstring>

namespace openuwb {
namespace sic {

using preamble_cplx = std::complex<float>;

// Truncated microseconds since t0 (SicTimings uint64_t contract).
inline uint64_t us_since(std::chrono::steady_clock::time_point t0)
{
    return detail::elapsed_us_u64(t0);
}

// Visibility limit resolution: 0 => the whole window is visible (legacy
// callers), a positive value is clamped to n, a negative value is invalid.
inline int64_t resolve_visible_end(size_t n, int64_t observed_end)
{
    if (observed_end == 0)
        return static_cast<int64_t>(n);
    if (observed_end < 0)
        return -1;
    return std::min<int64_t>(observed_end, static_cast<int64_t>(n));
}

// Hash of every estimation-relevant config field.
inline uint64_t sic_config_hash(const SicConfig& cfg)
{
    uint64_t h = 1469598103934665603ull;
    h = detail::hash_mix_u64(h, 0x5331434f4e464947ull); // "S1CONFIG"
    h = detail::hash_mix_u64(h, static_cast<uint64_t>(cfg.support_mode));
    h = detail::hash_mix_u64(h, cfg.comm_code);
    h = detail::hash_mix_u64(h, cfg.sync_reps);
    h = detail::hash_mix_u64(h, cfg.samples_per_symbol);
    h = detail::hash_mix_double(h, cfg.sample_rate);
    h = detail::hash_mix_u64(h, cfg.k_paths);
    h = detail::hash_mix_u64(h, cfg.fit_reps);
    h = detail::hash_mix_u64(h, cfg.validation_reps);
    h = detail::hash_mix_u64(h, cfg.online_validation_reps);
    h = detail::hash_mix_i64(h, cfg.roi_lo);
    h = detail::hash_mix_i64(h, cfg.roi_hi);
    h = detail::hash_mix_i64(h, cfg.observed_end_sample);
    h = detail::hash_mix_u64(h, cfg.coarse_stride);
    h = detail::hash_mix_u64(h, cfg.path_min_spacing);
    h = detail::hash_mix_u64(h, cfg.post_tail);
    h = detail::hash_mix_u64(h, cfg.enable_fractional ? 1u : 0u);
    h = detail::hash_mix_u64(h, cfg.enable_cfo ? 1u : 0u);
    h = detail::hash_mix_double(h, cfg.detect_threshold);
    h = detail::hash_mix_double(h, cfg.fit_residual_max);
    return h;
}

// Hash of the FROZEN model fields.
inline uint64_t sic_model_hash(const SicModel& m)
{
    uint64_t h = 1469598103934665603ull;
    h = detail::hash_mix_u64(h, 0x53314d4f44454c31ull); // "S1MODEL1"
    h = detail::hash_mix_u64(h, m.template_hash);
    h = detail::hash_mix_u64(h, m.config_hash);
    h = detail::hash_mix_i64(h, m.origin);
    h = detail::hash_mix_double(h, m.cfo_hz);
    h = detail::hash_mix_u64(h, m.n_paths);
    for (size_t k = 0; k < kSicMaxPaths; ++k) {
        h = detail::hash_mix_double(h, m.tau_abs[k]);
        h = detail::hash_mix_cplx(h, m.gain[k]);
    }
    h = detail::hash_mix_double(h, m.gain_condition);
    h = detail::hash_mix_double(h, m.fit_residual);
    h = detail::hash_mix_i64(h, m.training_lo);
    h = detail::hash_mix_i64(h, m.training_hi);
    h = detail::hash_mix_i64(h, m.observed_end_sample);
    h = detail::hash_mix_i64(h, m.estimation_ready_sample);
    h = detail::hash_mix_i64(h, m.predicted_support_lo);
    h = detail::hash_mix_i64(h, m.predicted_support_hi);
    h = detail::fnv1a_bytes(h, m.support_source, std::strlen(m.support_source) + 1);
    h = detail::hash_mix_i64(h, m.sub_lo);
    h = detail::hash_mix_i64(h, m.sub_hi);
    h = detail::hash_mix_u64(h, m.training_reps_confirmed);
    h = detail::hash_mix_u64(h, m.nominal_sync_reps);
    h = detail::hash_mix_u64(h, m.samples_per_symbol);
    h = detail::hash_mix_double(h, m.sample_rate);
    h = detail::hash_mix_i64(h, m.phase_reference_sample);
    return h;
}

inline void model_set_terminal(SicModel& m, SicState st, const char* status,
                               const char* reason)
{
    m.state = st;
    m.status = status;
    m.reason = reason;
    m.valid = (st == SicState::Committed);
    m.model_id = sic_model_hash(m);
}

inline void reset_result(SicResult& r, preamble_cplx* outbuf,
                         preamble_cplx* ihatbuf)
{
    r = SicResult{};
    r.state = SicState::Bypassed;
    r.detected = false;
    r.committed = false;
    r.partial = false;
    r.ambiguous = false;
    r.bypass_reason = nullptr;
    r.uses_truth = false;
    r.detected_start = -1;
    r.support_lo = -1;
    r.support_hi = -1;
    r.cfo_hz = 0.0;
    r.n_paths = 0;
    r.n_path_candidates = 0;
    r.n_taus = 0;
    for (size_t k = 0; k < kSicMaxPaths; ++k)
        r.taus[k] = 0.0;
    r.gain_condition = 0.0;
    r.residual_corr = 0.0;
    r.sub_overlap = -1;
    r.coarse_candidates = 0;
    r.fine_candidates = 0;
    r.correlations = 0;
    r.roi_samples = 0;
    r.reject_reason = nullptr;
    r.support_source = nullptr;
    r.fit_residual = 0.0;
    r.training_reps_confirmed = 0;
    r.observed_end_sample = 0;
    r.model_id = 0;
    r.timings = SicTimings{};
    r.out = outbuf;
    r.i_hat = ihatbuf;
}

} // namespace sic
} // namespace openuwb

namespace openuwb {
namespace sic {
namespace detail {

// Defined in preamble_estimate.cc; sic_one() (preamble_apply.cc) reuses it.
void estimate_impl(const std::complex<float>* y,
                   size_t n,
                   int64_t visible_end,
                   const SicConfig& cfg,
                   SicScratch& scratch,
                   SicModel& model,
                   SicResult& r);

} // namespace detail
} // namespace sic
} // namespace openuwb
