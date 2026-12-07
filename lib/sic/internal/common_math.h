/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Private, shared low-level helpers for the openuwb_sic implementation.
 * This header is NOT installed and must not be included from public headers,
 * apps or tests (enforced by the [INTERNAL] layer gate).
 *
 * Only arithmetic-identical copies of the historical per-TU helpers live here:
 * FNV-1a hashing, wall-clock helpers, floor division and finite checks.  The
 * discrete estimator's own "identities" (template/config/factor keys) stay in
 * discrete/estimator_shared.h because they hash its private geometry.
 */

#pragma once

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

constexpr uint64_t kFnvOffset = 14695981039346656037ull;
constexpr uint64_t kFnvPrime = 1099511628211ull;

inline bool finite_cf(const cf& v)
{
    return std::isfinite(v.real()) && std::isfinite(v.imag());
}

inline bool finite_cd(const cd& v)
{
    return std::isfinite(v.real()) && std::isfinite(v.imag());
}

// Floor division (works for negative a and any non-zero b).  Must match the
// historical per-TU copies bit for bit, since it indexes the absolute CFO grid.
inline int64_t floor_div(int64_t a, int64_t b)
{
    int64_t q = a / b;
    const int64_t rr = a % b;
    if (rr != 0 && ((rr < 0) != (b < 0)))
        --q;
    return q;
}

// Truncated microseconds since t0 (the SicTimings uint64_t contract).
inline uint64_t elapsed_us_u64(std::chrono::steady_clock::time_point t0)
{
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - t0)
            .count());
}

// Fractional microseconds since t0 (the DiscreteCirTimings /
// SicUnifiedTimings double contract).
inline double elapsed_us_f(std::chrono::steady_clock::time_point t0)
{
    return std::chrono::duration<double, std::micro>(
               std::chrono::steady_clock::now() - t0)
        .count();
}

// FNV-1a-64 over raw bytes, returning the mixed state (value style).
inline uint64_t fnv1a_bytes(uint64_t h, const void* data, size_t bytes)
{
    const uint8_t* p = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < bytes; ++i) {
        h ^= static_cast<uint64_t>(p[i]);
        h *= kFnvPrime;
    }
    return h;
}

inline uint64_t hash_mix_u64(uint64_t h, uint64_t v)
{
    return fnv1a_bytes(h, &v, sizeof(v));
}

inline uint64_t hash_mix_i64(uint64_t h, int64_t v)
{
    return hash_mix_u64(h, static_cast<uint64_t>(v));
}

inline uint64_t hash_mix_double(uint64_t h, double v)
{
    uint64_t b = 0;
    std::memcpy(&b, &v, sizeof(b));
    return hash_mix_u64(h, b);
}

inline uint64_t hash_mix_cplx(uint64_t h, cf v)
{
    const float re = v.real();
    const float im = v.imag();
    h = fnv1a_bytes(h, &re, sizeof(re));
    return fnv1a_bytes(h, &im, sizeof(im));
}

// By-reference FNV variants used by the discrete estimator and the unified
// identity hashes.  Identical byte order to the historical local copies.
inline void hash_bytes(uint64_t& h, const void* data, size_t bytes)
{
    h = fnv1a_bytes(h, data, bytes);
}

inline void hash_u64(uint64_t& h, uint64_t v)
{
    h = hash_mix_u64(h, v);
}

inline void hash_i64(uint64_t& h, int64_t v)
{
    h = hash_mix_i64(h, v);
}

inline void hash_double(uint64_t& h, double v)
{
    h = hash_mix_double(h, v);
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
