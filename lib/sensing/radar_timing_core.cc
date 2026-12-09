/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Monostatic-radar SYNC origin backtrack (implementation).
 */

#include <openuwb/sensing/radar_timing_core.h>

#include <openuwb/dsp/sliding_energy.h>
#include <openuwb/support/checked_math.h>

#include "internal/sliding_corr.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <limits>

namespace openuwb {
namespace sensing {

int64_t nominal_preamble_start(int64_t sfd_start,
                               size_t sync_repetitions,
                               size_t samples_per_symbol)
{
    if (sfd_start < 0 || sync_repetitions == 0 || samples_per_symbol == 0)
        return -1;
    int64_t reps = 0;
    int64_t sps = 0;
    int64_t span = 0;
    int64_t origin = 0;
    if (!support::checked_i64_from_size(sync_repetitions, reps) ||
        !support::checked_i64_from_size(samples_per_symbol, sps) ||
        !support::checked_i64_mul(reps, sps, span) ||
        !support::checked_i64_sub(sfd_start, span, origin))
        return -1;
    return origin;
}

bool refine_sync_origin(const std::complex<float>* rx,
                        size_t n,
                        int64_t sfd_start,
                        size_t sync_repetitions,
                        size_t samples_per_symbol,
                        int64_t margin_samples,
                        float threshold,
                        const std::complex<float>* sync_template,
                        size_t sync_len,
                        RadarTimingResult& out)
{
    out = RadarTimingResult{};
    out.sfd_start_sample = sfd_start;

    bool tmpl_ok = sync_template != nullptr && sync_len != 0 &&
                   samples_per_symbol != 0 && sync_len == samples_per_symbol;
    if (tmpl_ok) {
        for (size_t k = 0; k < sync_len; ++k) {
            if (!std::isfinite(sync_template[k].real()) ||
                !std::isfinite(sync_template[k].imag())) {
                tmpl_ok = false;
                break;
            }
        }
    }

    int64_t n64 = 0;
    int64_t L = 0;
    int64_t reps = 0;
    int64_t sps = 0;
    int64_t span = 0;
    int64_t nominal = 0;
    int64_t max_start = 0;
    int64_t lo_unclip = 0;
    int64_t hi_unclip = 0;
    const bool coords_ok =
        support::checked_i64_from_size(n, n64) &&
        support::checked_i64_from_size(samples_per_symbol, L) &&
        support::checked_i64_from_size(sync_repetitions, reps) &&
        support::checked_i64_from_size(samples_per_symbol, sps) &&
        support::checked_i64_mul(reps, sps, span) &&
        sfd_start >= 0 &&
        support::checked_i64_sub(sfd_start, span, nominal) &&
        support::checked_i64_sub(n64, L, max_start) &&
        margin_samples >= 0 &&
        support::checked_i64_sub(nominal, margin_samples, lo_unclip) &&
        support::checked_i64_add(nominal, margin_samples, hi_unclip);

    if (!rx || n == 0 || sfd_start < 0 || sync_repetitions == 0 ||
        samples_per_symbol == 0 || margin_samples < 0 || !tmpl_ok ||
        !std::isfinite(threshold) || !(threshold > 0.0f) || !coords_ok) {
        out.status = TimingStatus::InvalidInput;
        out.nominal_preamble_start =
            coords_ok ? nominal
                      : nominal_preamble_start(sfd_start, sync_repetitions,
                                               samples_per_symbol);
        return false;
    }
    out.nominal_preamble_start = nominal;
    const int64_t lo = std::max<int64_t>(0, lo_unclip);
    const int64_t hi = std::min(max_start, hi_unclip);
    out.refine_lo = lo;
    out.refine_hi = hi;

    // Empty after clip (SYNC template does not fit at any legal j) is a
    // refine miss, not a caller-contract error. Never write the prediction.
    if (max_start < 0 || hi < lo) {
        out.status = TimingStatus::TimingFailed;
        out.preamble_start_sample = -1;
        return false;
    }

    float best = -1.0f;
    int64_t best_j = lo;
    detail::sliding_peak_scan(rx, lo, hi, sync_template, sync_len, best, best_j,
                              out.refine_correlations);

    out.metric = best;
    if (best < threshold) {
        out.status = TimingStatus::TimingFailed;
        out.preamble_start_sample = -1;
        return false;
    }

    out.status = TimingStatus::Ok;
    out.preamble_start_sample = best_j;
    return true;
}

} // namespace sensing
} // namespace openuwb
