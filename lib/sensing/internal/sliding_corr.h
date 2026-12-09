/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Private shared kernel for the monostatic-radar SFD search and SYNC-origin
 * refine.  Both cores scan an integer window with the SAME arithmetic:
 *
 *   pwr(j) = sum_{k<len} |rx[j+k]|^2     (sliding add/subtract update)
 *   m(j)   = |<tmpl, rx+j>|^2 / (pwr(j) + eps)
 *
 * Only the template (and the counter it feeds) differs between the two
 * callers, so the loop lives here once.  This file is NOT installed and must
 * not be included from public headers, apps or tests.
 */

#pragma once

#include <openuwb/dsp/matched_filter.h>
#include <openuwb/dsp/sliding_energy.h>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace openuwb {
namespace sensing {
namespace detail {

// Scans every integer start in [lo, hi] and keeps the best normalized metric.
// Caller guarantees tmpl != nullptr, tmpl_len > 0, 0 <= lo <= hi and a fully
// in-bounds window for every j in [lo, hi].  The float accumulation order is
// the original per-core loop verbatim: the first window is summed left to
// right, then each step adds the entering sample and subtracts the leaving one
// in that order.  correlation_count is incremented once per scored start.
inline void sliding_peak_scan(const std::complex<float>* rx,
                              int64_t lo,
                              int64_t hi,
                              const std::complex<float>* tmpl,
                              size_t tmpl_len,
                              float& best_metric,
                              int64_t& best_start,
                              uint32_t& correlation_count) noexcept
{
    best_metric = -1.0f;
    best_start = lo;
    float pwr = 0.0f;
    {
        const size_t js = static_cast<size_t>(lo);
        for (size_t k = 0; k < tmpl_len; ++k)
            pwr += std::norm(rx[js + k]);
    }
    for (int64_t j = lo;; ++j) {
        if (j > lo) {
            const size_t js = static_cast<size_t>(j);
            pwr += std::norm(rx[js + tmpl_len - 1]) - std::norm(rx[js - 1]);
        }
        const auto acc =
            openuwb::dsp::conjugate_dot_scalar(rx + j, tmpl, tmpl_len);
        if (correlation_count < std::numeric_limits<uint32_t>::max())
            ++correlation_count;
        const float m =
            std::norm(acc) / (pwr + openuwb::dsp::kUwbEpsilon);
        if (m > best_metric) {
            best_metric = m;
            best_start = j;
        }
        // Do not increment INT64_MAX after scoring the final legal start.
        if (j == hi)
            break;
    }
}

} // namespace detail
} // namespace sensing
} // namespace openuwb
