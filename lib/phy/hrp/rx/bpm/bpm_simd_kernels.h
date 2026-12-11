// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "../channel/cir_fir_kernels.h"

namespace openuwb::hrp::rx {

// Length in complex samples of one fused template:
//   tap_count + samples_per_chip * (chips_per_burst - 1).
inline size_t template_length(size_t tap_count,
                              size_t samples_per_chip,
                              size_t chips_per_burst)
{
    return tap_count + samples_per_chip * (chips_per_burst - 1);
}

// Fixed-length complex dot with bounded loads on unaligned samples.
template <size_t Len>
inline std::complex<float> dot_fixed(const std::complex<float>* rx_win,
                                     const std::complex<float>* taps)
{
#if UWB_CIR_FIR_HAVE_AVX2
    const float* xp = reinterpret_cast<const float*>(rx_win);
    const float* hp = reinterpret_cast<const float*>(taps);
    __m256 even = cir_fir::cir_fir_avx2_group4(xp, hp, 0);
    __m256 odd = cir_fir::cir_fir_avx2_group4(xp, hp, 8);
    for (size_t group = 2; group < Len / 4; group += 2) {
        even = _mm256_add_ps(even, cir_fir::cir_fir_avx2_group4(xp, hp, 8 * group));
        if (group + 1 < Len / 4) {
            odd = _mm256_add_ps(odd,
                cir_fir::cir_fir_avx2_group4(xp, hp, 8 * (group + 1)));
        }
    }
    const __m256 acc = _mm256_add_ps(even, odd);
    const __m128 lo = _mm256_castps256_ps128(acc);
    const __m128 hi = _mm256_extractf128_ps(acc, 1);
    const __m128 s = _mm_add_ps(lo, hi);
    const __m128 s2 = _mm_add_ps(s, _mm_movehl_ps(s, s));
    std::complex<float> result(_mm_cvtss_f32(s2),
                              _mm_cvtss_f32(_mm_shuffle_ps(s2, s2, 1)));
    for (size_t i = Len / 4 * 4; i < Len; ++i)
        result += rx_win[i] * taps[i];
    return result;
#else
    return cir_fir::dot_multi_acc8(rx_win, taps, Len);
#endif
}

} // namespace openuwb::hrp::rx
