/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Private shared surface for the discrete-CIR reconstruction split:
 * reconstruct_fir.cc (full-waveform FIR) and reconstruct_sparse.cc
 * (sparse-pulse + transactional full-packet wrapper).  NOT installed.
 */

#pragma once

#include <openuwb/support/sample_rate.h>
#include <openuwb/sic/discrete_cir_sic.h>

#include <algorithm>
#include <complex>
#include <cstddef>
#include <cstdint>

#include "internal/common_math.h"

namespace openuwb {
namespace sic {
namespace detail {

using rcf = std::complex<float>;

// Full-packet coordinates are frozen on the 998.4 MS/s work grid.
constexpr double kWorkRateHz = openuwb::support::kWorkRate998p4MHz;
constexpr double kScaleImagMaxRel = 1e-6;
constexpr double kTemplateErrorMaxRel = 1e-10;

// Add one boundary-crossing pulse only where its taps land inside
// [win_lo, win_hi).  `dst[0]` corresponds to absolute sample `dst_origin`.
// Shared by the FIR impulse-template branch and the sparse-pulse path.
inline void add_pulse_fragment(rcf* __restrict dst, int64_t dst_origin,
                              int64_t pos, const rcf* __restrict taps,
                              size_t tap_count, rcf c, int64_t win_lo,
                              int64_t win_hi)
{
    const int64_t d0 = std::max<int64_t>(0, win_lo - pos);
    const int64_t d1 =
        std::min<int64_t>(int64_t(tap_count), win_hi - pos);
    const float cr = c.real();
    const float ci = c.imag();
    for (int64_t d = d0; d < d1; ++d) {
        const rcf h = taps[static_cast<size_t>(d)];
        dst[pos + d - dst_origin] +=
            rcf(cr * h.real() - ci * h.imag(),
                cr * h.imag() + ci * h.real());
    }
}

// Fail-closed model gate shared by apply and the transactional wrapper.
const char* model_failure(const DiscreteCirModel& m, size_t sps, size_t n);

// Full-waveform FIR apply (reconstruct_fir.cc); declared so the sparse TU's
// transactional wrapper can reuse it.
bool apply_discrete_cir_impl(const std::complex<float>* y,
                             size_t n,
                             const std::complex<float>* waveform,
                             size_t waveform_n,
                             const std::complex<float>* reference_sync,
                             size_t sync_n,
                             const DiscreteCirModel& model,
                             int64_t roi_lo,
                             int64_t roi_hi,
                             const DiscreteCirApplyOptions& opts,
                             DiscreteCirScratch& scratch,
                             std::complex<float>* out,
                             std::complex<float>* ihat,
                             DiscreteCirResult* result,
                             const float* real_impulses);

} // namespace detail
} // namespace sic
} // namespace openuwb
