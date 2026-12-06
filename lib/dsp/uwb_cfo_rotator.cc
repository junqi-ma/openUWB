/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Block-anchored digital NCO primitives (openuwb_dsp).  See
 * include/openuwb/dsp/cfo_rotator.h for the contract and the no-__muldc3 /
 * no-cexp rationale.
 */

#include <openuwb/dsp/cfo_rotator.h>
#include <openuwb/support/simd_config.h>

#include <algorithm>
#include <cmath>
#include <complex>

#if UWB_SIMD_HAVE_AVX2
#include <immintrin.h>
#endif

namespace openuwb {
namespace dsp {

void CfoBlockState::anchor(int64_t b, double omega) noexcept
{
    const double ph = omega * static_cast<double>(b * int64_t(kCfoBlock));
    base_r = std::cos(ph);
    base_i = std::sin(ph);
    since_anchor = 0;
    block = b;
}

void CfoBlockState::next_block(int64_t b, double omega) noexcept
{
    if (block != kNone && b == block + 1 && ++since_anchor < 16) {
        const double r = base_r * step_r - base_i * step_i;
        const double i = base_r * step_i + base_i * step_r;
        base_r = r;
        base_i = i;
    } else {
        anchor(b, omega);
    }
    block = b;
}

#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Waggressive-loop-optimizations"
#endif
void build_rotation_table_cf32(double omega,
                               std::complex<float>* out_1024) noexcept
{
    static_assert(kCfoBlock % 4 == 0, "rotation table is 4-way");
    const double c1 = std::cos(omega);
    const double s1 = std::sin(omega);
    const double c2 = c1 * c1 - s1 * s1;
    const double s2 = 2.0 * c1 * s1;
    const double c3 = c2 * c1 - s2 * s1;
    const double s3 = c2 * s1 + s2 * c1;
    const double c4 = c2 * c2 - s2 * s2;
    const double s4 = 2.0 * c2 * s2;

    double r0 = 1.0, i0 = 0.0;
    double r1 = c1, i1 = s1;
    double r2 = c2, i2 = s2;
    double r3 = c3, i3 = s3;

    size_t k = 0;
    for (; k <= kCfoBlock - 4; k += 4) {
        out_1024[k + 0] =
            std::complex<float>(static_cast<float>(r0), static_cast<float>(i0));
        out_1024[k + 1] =
            std::complex<float>(static_cast<float>(r1), static_cast<float>(i1));
        out_1024[k + 2] =
            std::complex<float>(static_cast<float>(r2), static_cast<float>(i2));
        out_1024[k + 3] =
            std::complex<float>(static_cast<float>(r3), static_cast<float>(i3));
        rotor_mul(r0, i0, c4, s4);
        rotor_mul(r1, i1, c4, s4);
        rotor_mul(r2, i2, c4, s4);
        rotor_mul(r3, i3, c4, s4);
    }
    for (; k < kCfoBlock; ++k) {
        out_1024[k] =
            std::complex<float>(static_cast<float>(r0), static_cast<float>(i0));
        rotor_mul(r0, i0, c1, s1);
    }
}
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic pop
#endif

void build_rotation_table_split(int64_t start_index,
                                size_t n,
                                double omega,
                                float* out_cos,
                                float* out_sin) noexcept
{
    const double c1 = std::cos(omega);
    const double s1 = std::sin(omega);
    const double c2 = c1 * c1 - s1 * s1;
    const double s2 = 2.0 * c1 * s1;
    const double c3 = c2 * c1 - s2 * s1;
    const double s3 = c2 * s1 + s2 * c1;
    const double c4 = c2 * c2 - s2 * s2;
    const double s4 = 2.0 * c2 * s2;

    size_t k = 0;
    while (k < n) {
        const size_t blk = std::min(kCfoBlock, n - k);
        const double ph = omega * static_cast<double>(start_index +
                                                      static_cast<int64_t>(k));
        double r0 = std::cos(ph);
        double i0 = std::sin(ph);
        double r1 = c1 * r0 - s1 * i0;
        double i1 = c1 * i0 + s1 * r0;
        double r2 = c1 * r1 - s1 * i1;
        double i2 = c1 * i1 + s1 * r1;
        double r3 = c1 * r2 - s1 * i2;
        double i3 = c1 * i2 + s1 * r2;

        size_t j = 0;
#if UWB_SIMD_HAVE_AVX2
        if (blk >= 4) {
            __m256d vr = _mm256_setr_pd(r0, r1, r2, r3);
            __m256d vi = _mm256_setr_pd(i0, i1, i2, i3);
            const __m256d vc4 = _mm256_set1_pd(c4);
            const __m256d vs4 = _mm256_set1_pd(s4);
            for (; j + 4 <= blk; j += 4) {
                _mm_storeu_ps(out_cos + k + j, _mm256_cvtpd_ps(vr));
                _mm_storeu_ps(out_sin + k + j, _mm256_cvtpd_ps(vi));
                const __m256d nr = _mm256_sub_pd(_mm256_mul_pd(vr, vc4),
                                                 _mm256_mul_pd(vi, vs4));
                const __m256d ni = _mm256_add_pd(_mm256_mul_pd(vr, vs4),
                                                 _mm256_mul_pd(vi, vc4));
                vr = nr;
                vi = ni;
            }
            alignas(32) double tmp_r[4];
            alignas(32) double tmp_i[4];
            _mm256_store_pd(tmp_r, vr);
            _mm256_store_pd(tmp_i, vi);
            r0 = tmp_r[0];
            i0 = tmp_i[0];
        }
#else
        for (; j + 4 <= blk; j += 4) {
            out_cos[k + j + 0] = static_cast<float>(r0);
            out_sin[k + j + 0] = static_cast<float>(i0);
            out_cos[k + j + 1] = static_cast<float>(r1);
            out_sin[k + j + 1] = static_cast<float>(i1);
            out_cos[k + j + 2] = static_cast<float>(r2);
            out_sin[k + j + 2] = static_cast<float>(i2);
            out_cos[k + j + 3] = static_cast<float>(r3);
            out_sin[k + j + 3] = static_cast<float>(i3);
            const double nr0 = r0 * c4 - i0 * s4;
            const double ni0 = r0 * s4 + i0 * c4;
            const double nr1 = r1 * c4 - i1 * s4;
            const double ni1 = r1 * s4 + i1 * c4;
            const double nr2 = r2 * c4 - i2 * s4;
            const double ni2 = r2 * s4 + i2 * c4;
            const double nr3 = r3 * c4 - i3 * s4;
            const double ni3 = r3 * s4 + i3 * c4;
            r0 = nr0; i0 = ni0;
            r1 = nr1; i1 = ni1;
            r2 = nr2; i2 = ni2;
            r3 = nr3; i3 = ni3;
        }
#endif
        for (; j < blk; ++j) {
            out_cos[k + j] = static_cast<float>(r0);
            out_sin[k + j] = static_cast<float>(i0);
            const double nr = r0 * c1 - i0 * s1;
            const double ni = r0 * s1 + i0 * c1;
            r0 = nr;
            i0 = ni;
        }
        k += blk;
    }
}

} // namespace dsp
} // namespace openuwb
