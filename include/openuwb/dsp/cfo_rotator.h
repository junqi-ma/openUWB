/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Block-anchored digital NCO primitives shared by the TX sparse synthesizer
 * and the SIC discrete-CIR reconstruction.
 *
 * A per-sample std::complex multiply or std::polar/std::exp on the hot path
 * lowers to the out-of-line __muldc3/__mulsc3/cexp runtime with NaN/Inf
 * handling and is disallowed here.  Instead the phase is anchored once per
 * 1024-sample block (leaving frequencies assume a 998.4 MS/s / 737.28 MS/s
 * grid, both of which are far below the block rate), advanced with a 4-way
 * double recurrence and re-anchored every 16 blocks so no drift can build up.
 *
 * This header must stay free of openuwb/phy headers: the dependency chain is
 * support -> dsp -> phy_hrp.
 */
#pragma once

#include <openuwb/support/api.h>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace openuwb {
namespace dsp {

inline constexpr size_t kCfoBlock = 1024;

/// Block phase state for one ascending walk over sample offsets.
///
/// `kNone` cannot collide with a real block index: some callers start with a
/// negative first sample, so a plain -1 sentinel would silently skip that
/// anchor and drop a whole exp(j*w*1024) block.
struct UWB_API CfoBlockState {
    static constexpr int64_t kNone = std::numeric_limits<int64_t>::min();

    int64_t block = kNone;
    int since_anchor = 0;
    double base_r = 1.0;
    double base_i = 0.0;
    double step_r = 1.0;
    double step_i = 0.0;

    /// Anchor at block `b`: base = exp(j * omega * b * kCfoBlock).
    void anchor(int64_t b, double omega) noexcept;

    /// Advance to block `b`.  Consecutive blocks multiply by the stored step
    /// (up to 16 in a row); skips and every 16th block re-anchor with one
    /// sin/cos pair so no drift can accumulate.
    void next_block(int64_t b, double omega) noexcept;
};

/// In-place complex multiply written as four scalar operations so GCC does
/// not emit the NaN-preserving __muldc3/__mulsc3 runtime calls.
inline void rotor_mul(double& r, double& i, double sr, double si) noexcept
{
    const double nr = r * sr - i * si;
    const double ni = r * si + i * sr;
    r = nr;
    i = ni;
}

/// rotation[k] = exp(j * omega * k) for k in [0, kCfoBlock).  Four independent
/// double recurrences advance by step^4, so the 1024-entry table has no long
/// serial dependency chain and never calls std::complex/cexp.
UWB_API void build_rotation_table_cf32(double omega,
                                       std::complex<float>* out_1024) noexcept;

/// Split real/imag rotation table for `[start_index, start_index + n)`:
/// out_cos[k] = cos(omega * (start_index + k)), out_sin likewise.  Each
/// 1024-sample block is anchored independently (identical to the historical
/// TX rotation table), so callers can tile without drift.
UWB_API void build_rotation_table_split(int64_t start_index,
                                        size_t n,
                                        double omega,
                                        float* out_cos,
                                        float* out_sin) noexcept;

} // namespace dsp
} // namespace openuwb
