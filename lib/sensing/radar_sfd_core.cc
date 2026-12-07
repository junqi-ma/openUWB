/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Monostatic-radar SFD template build + search (implementation).
 */

#include <openuwb/sensing/radar_sfd_core.h>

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

bool prepare_sfd_template(const int8_t* sfd_sequence,
                          size_t n_sfd_symbols,
                          const std::complex<float>* sync_template,
                          size_t sync_len,
                          RadarSfdScratch& scratch)
{
    if (!sfd_sequence || n_sfd_symbols == 0 || !sync_template ||
        sync_len == 0) {
        scratch.sfd_template.clear();
        return false;
    }
    if (n_sfd_symbols > std::numeric_limits<size_t>::max() / sync_len) {
        scratch.sfd_template.clear();
        return false;
    }
    const size_t sfd_len = n_sfd_symbols * sync_len;
    scratch.reserve(sfd_len);
    scratch.sfd_template.resize(sfd_len);
    double energy = 0.0;
    for (size_t i = 0; i < n_sfd_symbols; ++i) {
        const float s = static_cast<float>(sfd_sequence[i]);
        for (size_t k = 0; k < sync_len; ++k) {
            const float re = s * sync_template[k].real();
            const float im = s * sync_template[k].imag();
            if (!std::isfinite(re) || !std::isfinite(im)) {
                scratch.sfd_template.clear();
                return false;
            }
            scratch.sfd_template[i * sync_len + k] =
                std::complex<float>(re, im);
            energy += static_cast<double>(re) * static_cast<double>(re) +
                      static_cast<double>(im) * static_cast<double>(im);
        }
    }
    if (!(energy > 0.0) || !std::isfinite(energy)) {
        scratch.sfd_template.clear();
        return false;
    }
    openuwb::dsp::uwb_l2_normalize(scratch.sfd_template);
    return true;
}

bool search_sfd(const std::complex<float>* rx,
                size_t n,
                int64_t predicted_start,
                int64_t margin_samples,
                float threshold,
                RadarSfdResult& out,
                const RadarSfdScratch& scratch)
{
    out = RadarSfdResult{};
    out.predicted_start_sample = predicted_start;

    if (!rx || n == 0 || predicted_start < 0 || margin_samples < 0 ||
        scratch.sfd_template.empty() || !std::isfinite(threshold) ||
        !(threshold > 0.0f)) {
        out.status = SfdStatus::InvalidInput;
        return false;
    }

    const size_t sfd_len = scratch.sfd_template.size();
    int64_t n64 = 0;
    int64_t sfd_len64 = 0;
    int64_t max_start = 0;
    int64_t lo_unclip = 0;
    int64_t hi_unclip = 0;
    const bool coords_ok = radar_i64_from_size(n, n64) &&
                           radar_i64_from_size(sfd_len, sfd_len64) &&
                           radar_i64_sub(n64, sfd_len64, max_start) &&
                           radar_i64_sub(predicted_start, margin_samples,
                                         lo_unclip) &&
                           radar_i64_add(predicted_start, margin_samples,
                                         hi_unclip);
    if (!coords_ok) {
        out.status = SfdStatus::InvalidInput;
        return false;
    }
    const int64_t lo = std::max<int64_t>(0, lo_unclip);
    const int64_t hi = std::min(max_start, hi_unclip);
    out.search_lo = lo;
    out.search_hi = hi;

    // Empty after clip (SFD does not fit at any legal j) is a search miss,
    // not a caller-contract error.
    if (max_start < 0 || hi < lo) {
        out.status = SfdStatus::SfdFailed;
        return false;
    }

    // First version scores every integer start in the clipped window.
    // A stride-8 coarse peak can sit on a near-zero sidelobe (metric at
    // lag 2 is ~0) and the subsequent ±7 refine never reaches the true
    // start; Codex R1 forbids that blind spot.
    float best = -1.0f;
    int64_t best_j = lo;
    detail::sliding_peak_scan(rx, lo, hi, scratch.sfd_template.data(), sfd_len,
                              best, best_j, out.fine_correlations);

    out.metric = best;
    if (best < threshold) {
        out.status = SfdStatus::SfdFailed;
        out.sfd_start_sample = -1;
        return false;
    }

    out.status = SfdStatus::Ok;
    out.sfd_start_sample = best_j;
    return true;
}

} // namespace sensing
} // namespace openuwb
