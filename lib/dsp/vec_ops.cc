// SPDX-License-Identifier: GPL-3.0-or-later
// Self-written vector primitives replacing the former external kernels.
// Backend follows UWB_SIMD: SCALAR -> pure C++ loops, AVX2 -> AVX2/FMA.

#include "openuwb/dsp/vec_ops.h"
#include "openuwb/support/simd_config.h"

#if UWB_SIMD_LEVEL >= 1
#include <immintrin.h>
#endif

namespace openuwb { namespace dsp {
namespace {

#if UWB_SIMD_LEVEL >= 1
// Horizontal sum of a 4-complex accumulator (re,im interleaved).
inline std::complex<float> hsum_cf32(__m256 v)
{
    const __m128 lo = _mm256_castps256_ps128(v);
    const __m128 hi = _mm256_extractf128_ps(v, 1);
    const __m128 s = _mm_add_ps(lo, hi); // [r0+r2, i0+i2, r1+r3, i1+i3]
    float buf[4];
    _mm_storeu_ps(buf, s);
    return {buf[0] + buf[2], buf[1] + buf[3]};
}

// Complex multiply of two interleaved 4-complex vectors.
// a*bswap and aswap*b sum to im replicated on both lanes; a*b - aswap*bswap
// holds re on even lanes.  Blend picks re (even) / im (odd).
inline __m256 cmul4_ps(__m256 av, __m256 bv)
{
    const __m256 aswap = _mm256_shuffle_ps(av, av, _MM_SHUFFLE(2, 3, 0, 1));
    const __m256 bswap = _mm256_shuffle_ps(bv, bv, _MM_SHUFFLE(2, 3, 0, 1));
    const __m256 re = _mm256_sub_ps(_mm256_mul_ps(av, bv), _mm256_mul_ps(aswap, bswap));
    const __m256 im = _mm256_add_ps(_mm256_mul_ps(av, bswap), _mm256_mul_ps(aswap, bv));
    return _mm256_blend_ps(re, im, 0xAA);
}

// One 4-complex block of a * conj(b), interleaved result.
inline __m256 conj_mul4_ps(const std::complex<float>* a,
                           const std::complex<float>* b)
{
    const __m256 av = _mm256_loadu_ps(reinterpret_cast<const float*>(a));
    __m256 bv = _mm256_loadu_ps(reinterpret_cast<const float*>(b));
    const __m256 sign = _mm256_castsi256_ps(_mm256_set_epi32(
        static_cast<int>(0x80000000u), 0, static_cast<int>(0x80000000u), 0,
        static_cast<int>(0x80000000u), 0, static_cast<int>(0x80000000u), 0));
    bv = _mm256_xor_ps(bv, sign);
    return cmul4_ps(av, bv);
}
#endif // UWB_SIMD_LEVEL >= 1

} // namespace

std::complex<float> conjugate_dot_cf32(const std::complex<float>* a,
                                       const std::complex<float>* b,
                                       std::size_t n)
{
#if UWB_SIMD_LEVEL >= 1
    __m256 acc0 = _mm256_setzero_ps();
    __m256 acc1 = _mm256_setzero_ps();
    std::size_t k = 0;
    for (; k + 8 <= n; k += 8) {
        acc0 = _mm256_add_ps(acc0, conj_mul4_ps(a + k, b + k));
        acc1 = _mm256_add_ps(acc1, conj_mul4_ps(a + k + 4, b + k + 4));
    }
    for (; k + 4 <= n; k += 4)
        acc0 = _mm256_add_ps(acc0, conj_mul4_ps(a + k, b + k));
    std::complex<float> acc = hsum_cf32(_mm256_add_ps(acc0, acc1));
    for (; k < n; ++k)
        acc += a[k] * std::conj(b[k]);
    return acc;
#else
    std::complex<float> acc{};
    for (std::size_t k = 0; k < n; ++k)
        acc += a[k] * std::conj(b[k]);
    return acc;
#endif
}

void mul_cf32(std::complex<float>* out, const std::complex<float>* a,
              const std::complex<float>* b, std::size_t n)
{
#if UWB_SIMD_LEVEL >= 1
    auto* op = reinterpret_cast<float*>(out);
    const auto* ap = reinterpret_cast<const float*>(a);
    const auto* bp = reinterpret_cast<const float*>(b);
    const std::size_t total = 2 * n;
    std::size_t k = 0;
    for (; k + 8 <= total; k += 8) {
        const __m256 av = _mm256_loadu_ps(ap + k);
        const __m256 bv = _mm256_loadu_ps(bp + k);
        _mm256_storeu_ps(op + k, cmul4_ps(av, bv));
    }
    for (std::size_t j = k / 2; j < n; ++j)
        out[j] = a[j] * b[j];
#else
    for (std::size_t k = 0; k < n; ++k)
        out[k] = a[k] * b[k];
#endif
}

void scale_cf32(std::complex<float>* out, const std::complex<float>* in,
                std::complex<float> scalar, std::size_t n)
{
#if UWB_SIMD_LEVEL >= 1
    const auto* ip = reinterpret_cast<const float*>(in);
    auto* op = reinterpret_cast<float*>(out);
    const std::size_t total = 2 * n;
    std::size_t k = 0;
    // s_pair = [sr, si, sr, si, ...]; s_swap = [si, sr, ...].
    // re_full even lanes: xr*sr - xi*si (odd lanes garbage);
    // im_full every lane: xr*si + xi*sr.  Blend picks re on even, im on odd.
    const __m256 s_pair = _mm256_set_ps(scalar.imag(), scalar.real(),
                                        scalar.imag(), scalar.real(),
                                        scalar.imag(), scalar.real(),
                                        scalar.imag(), scalar.real());
    const __m256 s_swap = _mm256_shuffle_ps(s_pair, s_pair, _MM_SHUFFLE(2, 3, 0, 1));
    for (; k + 8 <= total; k += 8) {
        const __m256 v = _mm256_loadu_ps(ip + k);
        const __m256 vs = _mm256_shuffle_ps(v, v, _MM_SHUFFLE(2, 3, 0, 1));
        const __m256 re = _mm256_fnmadd_ps(vs, s_swap, _mm256_mul_ps(v, s_pair));
        const __m256 im = _mm256_fmadd_ps(v, s_swap, _mm256_mul_ps(vs, s_pair));
        _mm256_storeu_ps(op + k, _mm256_blend_ps(re, im, 0xAA));
    }
    for (std::size_t j = k / 2; j < n; ++j)
        out[j] = in[j] * scalar;
#else
    for (std::size_t k = 0; k < n; ++k)
        out[k] = in[k] * scalar;
#endif
}

void scale_f32(float* out, const float* in, float scalar, std::size_t n)
{
#if UWB_SIMD_LEVEL >= 1
    const __m256 sv = _mm256_set1_ps(scalar);
    std::size_t k = 0;
    for (; k + 8 <= n; k += 8)
        _mm256_storeu_ps(out + k, _mm256_mul_ps(_mm256_loadu_ps(in + k), sv));
    for (; k < n; ++k)
        out[k] = in[k] * scalar;
#else
    for (std::size_t k = 0; k < n; ++k)
        out[k] = in[k] * scalar;
#endif
}

void convert_f64_to_f32(float* out, const double* in, std::size_t n)
{
#if UWB_SIMD_LEVEL >= 1
    std::size_t k = 0;
    for (; k + 4 <= n; k += 4) {
        const __m256d v = _mm256_loadu_pd(in + k);
        _mm_storeu_ps(out + k, _mm256_cvtpd_ps(v));
    }
    for (; k < n; ++k)
        out[k] = static_cast<float>(in[k]);
#else
    for (std::size_t k = 0; k < n; ++k)
        out[k] = static_cast<float>(in[k]);
#endif
}

void interleave_f32_to_cf32(std::complex<float>* out, const float* re,
                            const float* im, std::size_t n)
{
#if UWB_SIMD_LEVEL >= 1
    auto* op = reinterpret_cast<float*>(out);
    std::size_t k = 0;
    for (; k + 4 <= n; k += 4) {
        const __m128 rv = _mm_loadu_ps(re + k);
        const __m128 iv = _mm_loadu_ps(im + k);
        _mm_storeu_ps(op + 2 * k, _mm_unpacklo_ps(rv, iv));
        _mm_storeu_ps(op + 2 * k + 4, _mm_unpackhi_ps(rv, iv));
    }
    for (; k < n; ++k)
        out[k] = {re[k], im[k]};
#else
    for (std::size_t k = 0; k < n; ++k)
        out[k] = {re[k], im[k]};
#endif
}

} } // namespace openuwb::dsp
