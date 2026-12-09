/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Private AVX2 helpers for TransposedResampler (Stage B2: moved out of the
 * installed public header, whose declarations named __m256 types).  Only
 * lib/dsp/uwb_resampler_transposed.cc may include this file.
 */
#pragma once

#include <openuwb/dsp/resampler_transposed.h>

#if UWB_SIMD_LEVEL >= 1
#include <immintrin.h>
#endif

namespace openuwb {
namespace dsp {
namespace simd {
namespace transposed {
namespace detail {

#if UWB_SIMD_LEVEL >= 1

template <size_t H_VAL>
inline void phase_accum_4x_avx2(
    const float* tp0, const float* tp1, const float* tp2, const float* tp3,
    const float* x0, const float* x1, const float* x2, const float* x3,
    size_t h_rt,
    __m256& c0, __m256& c1, __m256& c2, __m256& c3) noexcept
{
    const size_t H = (H_VAL != 0) ? H_VAL : h_rt;
    __m256 a0 = _mm256_setzero_ps();
    __m256 a1 = _mm256_setzero_ps();
    __m256 a2 = _mm256_setzero_ps();
    __m256 a3 = _mm256_setzero_ps();
    for (size_t k = 0; k < H; ++k) {
        const size_t off = k * 8;
        a0 = _mm256_fmadd_ps(_mm256_set1_ps(tp0[k]), _mm256_load_ps(x0 + off), a0);
        a1 = _mm256_fmadd_ps(_mm256_set1_ps(tp1[k]), _mm256_load_ps(x1 + off), a1);
        a2 = _mm256_fmadd_ps(_mm256_set1_ps(tp2[k]), _mm256_load_ps(x2 + off), a2);
        a3 = _mm256_fmadd_ps(_mm256_set1_ps(tp3[k]), _mm256_load_ps(x3 + off), a3);
    }
    c0 = a0;
    c1 = a1;
    c2 = a2;
    c3 = a3;
}

template <size_t H_VAL>
inline void phase_accum_8x_avx2(
    const float* const* tp8, const float* const* x8, size_t h_rt,
    __m256* out8) noexcept
{
    const size_t H = (H_VAL != 0) ? H_VAL : h_rt;
    __m256 a0 = _mm256_setzero_ps(), a1 = _mm256_setzero_ps();
    __m256 a2 = _mm256_setzero_ps(), a3 = _mm256_setzero_ps();
    __m256 a4 = _mm256_setzero_ps(), a5 = _mm256_setzero_ps();
    __m256 a6 = _mm256_setzero_ps(), a7 = _mm256_setzero_ps();
    const float* const tp0 = tp8[0]; const float* const tp1 = tp8[1];
    const float* const tp2 = tp8[2]; const float* const tp3 = tp8[3];
    const float* const tp4 = tp8[4]; const float* const tp5 = tp8[5];
    const float* const tp6 = tp8[6]; const float* const tp7 = tp8[7];
    const float* const x0 = x8[0]; const float* const x1 = x8[1];
    const float* const x2 = x8[2]; const float* const x3 = x8[3];
    const float* const x4 = x8[4]; const float* const x5 = x8[5];
    const float* const x6 = x8[6]; const float* const x7 = x8[7];
    for (size_t k = 0; k < H; ++k) {
        const size_t off = k * 8;
        a0 = _mm256_fmadd_ps(_mm256_set1_ps(tp0[k]), _mm256_load_ps(x0 + off), a0);
        a1 = _mm256_fmadd_ps(_mm256_set1_ps(tp1[k]), _mm256_load_ps(x1 + off), a1);
        a2 = _mm256_fmadd_ps(_mm256_set1_ps(tp2[k]), _mm256_load_ps(x2 + off), a2);
        a3 = _mm256_fmadd_ps(_mm256_set1_ps(tp3[k]), _mm256_load_ps(x3 + off), a3);
        a4 = _mm256_fmadd_ps(_mm256_set1_ps(tp4[k]), _mm256_load_ps(x4 + off), a4);
        a5 = _mm256_fmadd_ps(_mm256_set1_ps(tp5[k]), _mm256_load_ps(x5 + off), a5);
        a6 = _mm256_fmadd_ps(_mm256_set1_ps(tp6[k]), _mm256_load_ps(x6 + off), a6);
        a7 = _mm256_fmadd_ps(_mm256_set1_ps(tp7[k]), _mm256_load_ps(x7 + off), a7);
    }
    out8[0] = a0; out8[1] = a1; out8[2] = a2; out8[3] = a3;
    out8[4] = a4; out8[5] = a5; out8[6] = a6; out8[7] = a7;
}

template <uint32_t Interp>
inline void transpose_4x4_store_avx2(
    __m256 c0, __m256 c1, __m256 c2, __m256 c3,
    std::complex<float>* out, size_t mb0, size_t j) noexcept
{
    const __m256 t0 = _mm256_castpd_ps(
        _mm256_unpacklo_pd(_mm256_castps_pd(c0), _mm256_castps_pd(c1)));
    const __m256 t1 = _mm256_castpd_ps(
        _mm256_unpackhi_pd(_mm256_castps_pd(c0), _mm256_castps_pd(c1)));
    const __m256 t2 = _mm256_castpd_ps(
        _mm256_unpacklo_pd(_mm256_castps_pd(c2), _mm256_castps_pd(c3)));
    const __m256 t3 = _mm256_castpd_ps(
        _mm256_unpackhi_pd(_mm256_castps_pd(c2), _mm256_castps_pd(c3)));

    const __m256 o0 = _mm256_permute2f128_ps(t0, t2, 0x20);
    const __m256 o1 = _mm256_permute2f128_ps(t1, t3, 0x20);
    const __m256 o2 = _mm256_permute2f128_ps(t0, t2, 0x31);
    const __m256 o3 = _mm256_permute2f128_ps(t1, t3, 0x31);

    _mm256_storeu_ps(reinterpret_cast<float*>(out + (mb0 + 0) * Interp + j), o0);
    _mm256_storeu_ps(reinterpret_cast<float*>(out + (mb0 + 1) * Interp + j), o1);
    _mm256_storeu_ps(reinterpret_cast<float*>(out + (mb0 + 2) * Interp + j), o2);
    _mm256_storeu_ps(reinterpret_cast<float*>(out + (mb0 + 3) * Interp + j), o3);
}

#endif // UWB_SIMD_LEVEL >= 1

} // namespace detail
} // namespace transposed
} // namespace simd
} // namespace dsp
} // namespace openuwb
