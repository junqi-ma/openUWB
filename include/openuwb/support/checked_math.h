/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Checked integer coordinate operations and pure numeric predicates shared by
 * the header-only radar cores, the burst scheduler and the radio timing
 * helpers.  A failed conversion or operation is an InvalidInput condition at
 * the caller boundary; never rely on signed wraparound for sample indices.
 *
 * Header-only, stateless, allocation-free, no I/O, no exceptions.
 */

#pragma once

#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace openuwb {
namespace support {

inline bool checked_i64_from_size(size_t v, int64_t& out) noexcept
{
    if (v > static_cast<uint64_t>(std::numeric_limits<int64_t>::max()))
        return false;
    out = static_cast<int64_t>(v);
    return true;
}

inline bool checked_i64_from_u64(uint64_t v, int64_t& out) noexcept
{
    if (v > static_cast<uint64_t>(std::numeric_limits<int64_t>::max()))
        return false;
    out = static_cast<int64_t>(v);
    return true;
}

inline bool checked_i64_mul(int64_t a, int64_t b, int64_t& out) noexcept
{
    if (a == 0 || b == 0) {
        out = 0;
        return true;
    }
    if (a > 0 && b > 0) {
        if (a > std::numeric_limits<int64_t>::max() / b)
            return false;
    } else if (a > 0 && b < 0) {
        if (b < std::numeric_limits<int64_t>::min() / a)
            return false;
    } else if (a < 0 && b > 0) {
        if (a < std::numeric_limits<int64_t>::min() / b)
            return false;
    } else {
        if (a < 0 && b < 0 &&
            a < std::numeric_limits<int64_t>::max() / b)
            return false;
    }
    out = a * b;
    return true;
}

inline bool checked_i64_add(int64_t a, int64_t b, int64_t& out) noexcept
{
    if (b > 0 && a > std::numeric_limits<int64_t>::max() - b)
        return false;
    if (b < 0 && a < std::numeric_limits<int64_t>::min() - b)
        return false;
    out = a + b;
    return true;
}

inline bool checked_i64_sub(int64_t a, int64_t b, int64_t& out) noexcept
{
    if (b > 0 && a < std::numeric_limits<int64_t>::min() + b)
        return false;
    if (b < 0 && a > std::numeric_limits<int64_t>::max() + b)
        return false;
    out = a - b;
    return true;
}

/// Floor division (works for a negative dividend and any non-zero divisor).
/// The quotient rounds towards negative infinity, not towards zero; this is
/// what indexes the absolute CFO / block grids, so the arithmetic must not be
/// replaced by `/` alone.
inline int64_t floor_div(int64_t a, int64_t b) noexcept
{
    int64_t q = a / b;
    const int64_t rr = a % b;
    if (rr != 0 && ((rr < 0) != (b < 0)))
        --q;
    return q;
}

/// True only when both components are finite (rejects NaN and +/-Inf).
inline bool is_finite_complex(const std::complex<float>& v) noexcept
{
    return std::isfinite(v.real()) && std::isfinite(v.imag());
}

inline bool is_finite_complex(const std::complex<double>& v) noexcept
{
    return std::isfinite(v.real()) && std::isfinite(v.imag());
}

} // namespace support
} // namespace openuwb
