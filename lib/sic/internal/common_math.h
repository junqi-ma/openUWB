/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Private, shared low-level helpers for the openuwb_sic implementation.
 * This header is NOT installed and must not be included from public headers,
 * apps or tests (enforced by the [INTERNAL] layer gate).
 *
 * It is now a thin compatibility forwarder: the arithmetic itself lives in
 * <openuwb/support/hash.h>, <openuwb/support/checked_math.h> and
 * <openuwb/support/timing.h>.  The historical `detail::` spellings are kept so
 * the remaining lib/sic translation units need no edits, and the byte order of
 * every hash helper is exactly the one the SIC identity keys have always used
 * (raw host-endian words for u64/double, real-then-imag floats for complex).
 */

#pragma once

#include <openuwb/support/checked_math.h>
#include <openuwb/support/hash.h>
#include <openuwb/support/timing.h>

#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace openuwb {
namespace sic {
namespace detail {

using cf = std::complex<float>;
using cd = std::complex<double>;

inline constexpr uint64_t kFnvOffset = openuwb::support::kFnv1a64Offset;
inline constexpr uint64_t kFnvPrime = openuwb::support::kFnv1a64Prime;

inline bool finite_cf(const cf& v)
{
    return openuwb::support::is_finite_complex(v);
}

inline bool finite_cd(const cd& v)
{
    return openuwb::support::is_finite_complex(v);
}

// Floor division (works for negative a and any non-zero b).  Must match the
// historical per-TU copies bit for bit, since it indexes the absolute CFO grid.
using openuwb::support::floor_div;

// Truncated microseconds since t0 (the SicTimings uint64_t contract).
inline uint64_t elapsed_us_u64(std::chrono::steady_clock::time_point t0)
{
    return openuwb::timing::elapsed_us_since(t0);
}

// Fractional microseconds since t0 (the DiscreteCirTimings /
// SicUnifiedTimings double contract).
inline double elapsed_us_f(std::chrono::steady_clock::time_point t0)
{
    return openuwb::timing::elapsed_us_f_since(t0);
}

// FNV-1a-64 over raw bytes, returning the mixed state (value style).
inline uint64_t fnv1a_bytes(uint64_t h, const void* data, size_t bytes)
{
    return openuwb::support::fnv1a64_bytes(h, data, bytes);
}

inline uint64_t hash_mix_u64(uint64_t h, uint64_t v)
{
    return openuwb::support::fnv1a64_u64(h, v);
}

inline uint64_t hash_mix_i64(uint64_t h, int64_t v)
{
    return openuwb::support::fnv1a64_i64(h, v);
}

inline uint64_t hash_mix_double(uint64_t h, double v)
{
    return openuwb::support::fnv1a64_f64(h, v);
}

inline uint64_t hash_mix_cplx(uint64_t h, cf v)
{
    return openuwb::support::fnv1a64_cf32(h, v);
}

// By-reference FNV variants used by the discrete estimator and the unified
// identity hashes.  Identical byte order to the historical local copies.
inline void hash_bytes(uint64_t& h, const void* data, size_t bytes)
{
    h = openuwb::support::fnv1a64_bytes(h, data, bytes);
}

inline void hash_u64(uint64_t& h, uint64_t v)
{
    h = openuwb::support::fnv1a64_u64(h, v);
}

inline void hash_i64(uint64_t& h, int64_t v)
{
    h = openuwb::support::fnv1a64_i64(h, v);
}

inline void hash_double(uint64_t& h, double v)
{
    h = openuwb::support::fnv1a64_f64(h, v);
}

inline void hash_float(uint64_t& h, float v)
{
    uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    hash_u64(h, static_cast<uint64_t>(bits));
}

} // namespace detail
} // namespace sic
} // namespace openuwb
