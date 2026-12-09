/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * SIC complex sparse-pulse accumulation kernels.  See
 * include/openuwb/sic/sparse_complex_kernels.h for the contract.
 *
 * Moved verbatim from lib/phy/hrp/tx/sparse_pulse_kernels.cc so the TX layer
 * no longer carries SIC-only code.  Numeric contract: every SIMD kernel
 * performs exactly the same element-wise IEEE operations as the scalar
 * reference, in the same ascending-event order, so `disable_simd` and the
 * AVX2 path are bit-identical.
 */

#include <openuwb/sic/sparse_complex_kernels.h>

#include <openuwb/dsp/cfo_rotator.h>
#include <openuwb/support/simd_config.h>

#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>

#if UWB_SIMD_HAVE_AVX2
#include <immintrin.h>
#endif

namespace openuwb {
namespace sic {

namespace {

using cf = std::complex<float>;
using openuwb::hrp::tx::PulseEvent;

#if UWB_SIMD_HAVE_AVX2

inline __m256 broadcast_sign_pm1(int8_t s) noexcept
{
    const uint32_t bits =
        (static_cast<uint32_t>(static_cast<int32_t>(s)) & 0x80000000u) |
        0x3F800000u;
    return _mm256_castsi256_ps(_mm256_set1_epi32(static_cast<int>(bits)));
}

inline __m256 broadcast_sign_mask(int8_t s) noexcept
{
    const uint32_t bits =
        static_cast<uint32_t>(static_cast<int32_t>(s)) & 0x80000000u;
    return _mm256_castsi256_ps(_mm256_set1_epi32(static_cast<int>(bits)));
}

// ---------------------------------------------------------------------------
// SIC 20-tap complex accumulation (zero CFO and CFO).  20 complex taps fit in
// 5 YMM registers (or 10 YMMs with pre-permuted taps for CFO), so keeping the
// taps register-resident avoids preamble window-flush overhead and stack tap
// spills while preserving bit-exact element-wise order and branchless sign.
// ---------------------------------------------------------------------------
void accumulate_zero_cfo_20_avx2(cf* dst,
                                 int64_t delta,
                                 const PulseEvent* events,
                                 size_t count,
                                 const cf* taps) noexcept
{
    const float* t_flt = reinterpret_cast<const float*>(taps);
    const __m256 t0 = _mm256_loadu_ps(t_flt);
    const __m256 t1 = _mm256_loadu_ps(t_flt + 8);
    const __m256 t2 = _mm256_loadu_ps(t_flt + 16);
    const __m256 t3 = _mm256_loadu_ps(t_flt + 24);
    const __m256 t4 = _mm256_loadu_ps(t_flt + 32);

    for (size_t e = 0; e < count; ++e) {
        float* d = reinterpret_cast<float*>(
            dst + delta + int64_t(events[e].sample_offset));
        const __m256 vsign = broadcast_sign_pm1(events[e].sign);
        _mm256_storeu_ps(d, _mm256_fmadd_ps(t0, vsign, _mm256_loadu_ps(d)));
        _mm256_storeu_ps(d + 8,
                         _mm256_fmadd_ps(t1, vsign, _mm256_loadu_ps(d + 8)));
        _mm256_storeu_ps(d + 16,
                         _mm256_fmadd_ps(t2, vsign, _mm256_loadu_ps(d + 16)));
        _mm256_storeu_ps(d + 24,
                         _mm256_fmadd_ps(t3, vsign, _mm256_loadu_ps(d + 24)));
        _mm256_storeu_ps(d + 32,
                         _mm256_fmadd_ps(t4, vsign, _mm256_loadu_ps(d + 32)));
    }
}

void accumulate_cfo_20_avx2(cf* dst,
                            int64_t delta,
                            const PulseEvent* events,
                            size_t count,
                            const cf* taps,
                            const cf* rot_1024,
                            double omega,
                            double block_step_r,
                            double block_step_i) noexcept
{
    const float* t_flt = reinterpret_cast<const float*>(taps);
    const __m256 h0 = _mm256_loadu_ps(t_flt);
    const __m256 h1 = _mm256_loadu_ps(t_flt + 8);
    const __m256 h2 = _mm256_loadu_ps(t_flt + 16);
    const __m256 h3 = _mm256_loadu_ps(t_flt + 24);
    const __m256 h4 = _mm256_loadu_ps(t_flt + 32);

    const __m256 sign_mask =
        _mm256_setr_ps(-1.f, 1.f, -1.f, 1.f, -1.f, 1.f, -1.f, 1.f);
    const __m256 hs0 = _mm256_mul_ps(_mm256_permute_ps(h0, 0xB1), sign_mask);
    const __m256 hs1 = _mm256_mul_ps(_mm256_permute_ps(h1, 0xB1), sign_mask);
    const __m256 hs2 = _mm256_mul_ps(_mm256_permute_ps(h2, 0xB1), sign_mask);
    const __m256 hs3 = _mm256_mul_ps(_mm256_permute_ps(h3, 0xB1), sign_mask);
    const __m256 hs4 = _mm256_mul_ps(_mm256_permute_ps(h4, 0xB1), sign_mask);

    openuwb::dsp::CfoBlockState phase;
    phase.step_r = block_step_r;
    phase.step_i = block_step_i;

    for (size_t e = 0; e < count; ++e) {
        const PulseEvent& ev = events[e];
        const uint32_t off = ev.sample_offset;
        const int64_t b = int64_t(off >> 10);
        if (b != phase.block)
            phase.next_block(b, omega);
        const cf rot = rot_1024[off & 1023u];
        const float br = static_cast<float>(phase.base_r);
        const float bi = static_cast<float>(phase.base_i);
        const float pr = br * rot.real() - bi * rot.imag();
        const float pi = br * rot.imag() + bi * rot.real();
        const __m256 sm = broadcast_sign_mask(ev.sign);
        const __m256 vcr = _mm256_xor_ps(_mm256_set1_ps(pr), sm);
        const __m256 vci = _mm256_xor_ps(_mm256_set1_ps(pi), sm);
        float* d = reinterpret_cast<float*>(dst + delta + int64_t(off));

        __m256 d0 = _mm256_loadu_ps(d);
        d0 = _mm256_fmadd_ps(vcr, h0, d0);
        d0 = _mm256_fmadd_ps(vci, hs0, d0);
        _mm256_storeu_ps(d, d0);

        __m256 d1 = _mm256_loadu_ps(d + 8);
        d1 = _mm256_fmadd_ps(vcr, h1, d1);
        d1 = _mm256_fmadd_ps(vci, hs1, d1);
        _mm256_storeu_ps(d + 8, d1);

        __m256 d2 = _mm256_loadu_ps(d + 16);
        d2 = _mm256_fmadd_ps(vcr, h2, d2);
        d2 = _mm256_fmadd_ps(vci, hs2, d2);
        _mm256_storeu_ps(d + 16, d2);

        __m256 d3 = _mm256_loadu_ps(d + 24);
        d3 = _mm256_fmadd_ps(vcr, h3, d3);
        d3 = _mm256_fmadd_ps(vci, hs3, d3);
        _mm256_storeu_ps(d + 24, d3);

        __m256 d4 = _mm256_loadu_ps(d + 32);
        d4 = _mm256_fmadd_ps(vcr, h4, d4);
        d4 = _mm256_fmadd_ps(vci, hs4, d4);
        _mm256_storeu_ps(d + 32, d4);
    }
}

void accumulate_zero_cfo_generic_avx2(cf* dst,
                                      int64_t delta,
                                      const PulseEvent* events,
                                      size_t count,
                                      const cf* taps,
                                      size_t tap_count) noexcept
{
    const float* t_flt = reinterpret_cast<const float*>(taps);
    for (size_t e = 0; e < count; ++e) {
        float* d = reinterpret_cast<float*>(
            dst + delta + int64_t(events[e].sample_offset));
        const __m256 vsign = broadcast_sign_pm1(events[e].sign);
        size_t t = 0;
        for (; t + 4 <= tap_count; t += 4) {
            _mm256_storeu_ps(
                d + 2 * t,
                _mm256_fmadd_ps(_mm256_loadu_ps(t_flt + 2 * t), vsign,
                                _mm256_loadu_ps(d + 2 * t)));
        }
        const bool neg = events[e].sign < 0;
        for (; t < tap_count; ++t) {
            d[2 * t] += neg ? -t_flt[2 * t] : t_flt[2 * t];
            d[2 * t + 1] += neg ? -t_flt[2 * t + 1] : t_flt[2 * t + 1];
        }
    }
}

void accumulate_cfo_generic_avx2(cf* dst,
                                 int64_t delta,
                                 const PulseEvent* events,
                                 size_t count,
                                 const cf* taps,
                                 size_t tap_count,
                                 const cf* rot_1024,
                                 double omega,
                                 double block_step_r,
                                 double block_step_i) noexcept
{
    const float* t_flt = reinterpret_cast<const float*>(taps);
    const __m256 sign_mask =
        _mm256_setr_ps(-1.f, 1.f, -1.f, 1.f, -1.f, 1.f, -1.f, 1.f);
    openuwb::dsp::CfoBlockState phase;
    phase.step_r = block_step_r;
    phase.step_i = block_step_i;

    for (size_t e = 0; e < count; ++e) {
        const PulseEvent& ev = events[e];
        const uint32_t off = ev.sample_offset;
        const int64_t b = int64_t(off >> 10);
        if (b != phase.block)
            phase.next_block(b, omega);
        const cf rot = rot_1024[off & 1023u];
        const float br = static_cast<float>(phase.base_r);
        const float bi = static_cast<float>(phase.base_i);
        const float pr_raw = br * rot.real() - bi * rot.imag();
        const float pi_raw = br * rot.imag() + bi * rot.real();
        const __m256 sm = broadcast_sign_mask(ev.sign);
        const __m256 vcr = _mm256_xor_ps(_mm256_set1_ps(pr_raw), sm);
        const __m256 vci = _mm256_xor_ps(_mm256_set1_ps(pi_raw), sm);
        float* d = reinterpret_cast<float*>(dst + delta + int64_t(off));

        size_t t = 0;
        for (; t + 4 <= tap_count; t += 4) {
            const __m256 h = _mm256_loadu_ps(t_flt + 2 * t);
            const __m256 hs =
                _mm256_mul_ps(_mm256_permute_ps(h, 0xB1), sign_mask);
            __m256 dd = _mm256_loadu_ps(d + 2 * t);
            dd = _mm256_fmadd_ps(vcr, h, dd);
            dd = _mm256_fmadd_ps(vci, hs, dd);
            _mm256_storeu_ps(d + 2 * t, dd);
        }
        const float s = ev.sign < 0 ? -1.0f : 1.0f;
        const float pr = pr_raw * s;
        const float pi = pi_raw * s;
        for (; t < tap_count; ++t) {
            const float hr = t_flt[2 * t];
            const float hi = t_flt[2 * t + 1];
            float* dp = d + 2 * t;
            const float dr = dp[0];
            const float di = dp[1];
            dp[0] = dr + (pr * hr - pi * hi);
            dp[1] = di + (pr * hi + pi * hr);
        }
    }
}

#endif // UWB_SIMD_HAVE_AVX2

void accumulate_zero_cfo_scalar(cf* dst,
                                int64_t delta,
                                const PulseEvent* events,
                                size_t count,
                                const cf* taps,
                                size_t tap_count) noexcept
{
    for (size_t e = 0; e < count; ++e) {
        float* d = reinterpret_cast<float*>(
            dst + delta + int64_t(events[e].sample_offset));
        const float* s = reinterpret_cast<const float*>(taps);
        if (events[e].sign > 0) {
            for (size_t t = 0; t < tap_count; ++t) {
                d[2 * t] += s[2 * t];
                d[2 * t + 1] += s[2 * t + 1];
            }
        } else {
            for (size_t t = 0; t < tap_count; ++t) {
                d[2 * t] -= s[2 * t];
                d[2 * t + 1] -= s[2 * t + 1];
            }
        }
    }
}

void accumulate_cfo_scalar(cf* dst,
                           int64_t delta,
                           const PulseEvent* events,
                           size_t count,
                           const cf* taps,
                           size_t tap_count,
                           const cf* rot_1024,
                           double omega,
                           double block_step_r,
                           double block_step_i) noexcept
{
    openuwb::dsp::CfoBlockState phase;
    phase.step_r = block_step_r;
    phase.step_i = block_step_i;
    for (size_t e = 0; e < count; ++e) {
        const PulseEvent& ev = events[e];
        const uint32_t off = ev.sample_offset;
        const int64_t b = int64_t(off >> 10);
        if (b != phase.block)
            phase.next_block(b, omega);
        const cf rot = rot_1024[off & 1023u];
        const float br = static_cast<float>(phase.base_r);
        const float bi = static_cast<float>(phase.base_i);
        float pr = br * rot.real() - bi * rot.imag();
        float pi = br * rot.imag() + bi * rot.real();
        if (ev.sign < 0) {
            pr = -pr;
            pi = -pi;
        }
        float* d = reinterpret_cast<float*>(dst + delta + int64_t(off));
        for (size_t t = 0; t < tap_count; ++t) {
            const float hr = taps[t].real();
            const float hi = taps[t].imag();
            float* dp = d + 2 * t;
            const float dr = dp[0];
            const float di = dp[1];
            dp[0] = dr + (pr * hr - pi * hi);
            dp[1] = di + (pr * hi + pi * hr);
        }
    }
}

} // namespace

// ===========================================================================
// Public kernels
// ===========================================================================

void accumulate_complex_zero_cfo(std::complex<float>* dst,
                                 int64_t delta,
                                 const PulseEvent* events,
                                 size_t count,
                                 const std::complex<float>* taps,
                                 size_t tap_count,
                                 bool disable_simd) noexcept
{
    if (!dst || !taps || !events || count == 0 || tap_count == 0)
        return;
#if UWB_SIMD_HAVE_AVX2
    if (!disable_simd && int64_t(events[0].sample_offset) + delta >= 0) {
        if (tap_count == 20) {
            accumulate_zero_cfo_20_avx2(dst, delta, events, count, taps);
            return;
        }
        accumulate_zero_cfo_generic_avx2(dst, delta, events, count, taps,
                                         tap_count);
        return;
    }
#else
    (void)disable_simd;
#endif
    accumulate_zero_cfo_scalar(dst, delta, events, count, taps, tap_count);
}

void accumulate_complex_cfo(std::complex<float>* dst,
                            int64_t delta,
                            const PulseEvent* events,
                            size_t count,
                            const std::complex<float>* taps,
                            size_t tap_count,
                            const std::complex<float>* rot_1024,
                            double omega,
                            double block_step_r,
                            double block_step_i,
                            bool disable_simd) noexcept
{
    if (!dst || !taps || !events || !rot_1024 || count == 0 || tap_count == 0)
        return;
#if UWB_SIMD_HAVE_AVX2
    if (!disable_simd && int64_t(events[0].sample_offset) + delta >= 0) {
        if (tap_count == 20) {
            accumulate_cfo_20_avx2(dst, delta, events, count, taps, rot_1024,
                                   omega, block_step_r, block_step_i);
            return;
        }
        accumulate_cfo_generic_avx2(dst, delta, events, count, taps, tap_count,
                                   rot_1024, omega, block_step_r,
                                   block_step_i);
        return;
    }
#else
    (void)disable_simd;
#endif
    accumulate_cfo_scalar(dst, delta, events, count, taps, tap_count, rot_1024,
                          omega, block_step_r, block_step_i);
}

} // namespace sic
} // namespace openuwb
