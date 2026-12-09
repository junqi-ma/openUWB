/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * TX real sparse-pulse kernels.  See
 * include/openuwb/phy/hrp/tx/detail/sparse_kernels.h for the contract.
 *
 * Numeric contract: every SIMD kernel performs exactly the same element-wise
 * IEEE operations as the scalar reference, in the same ascending-event order,
 * so `use_simd == 0` and `use_simd == 1` are bit-identical (the QA compares
 * raw SC16 bytes, not a tolerance).  The digital NCO uses the shared double
 * block recurrence from openuwb/dsp/cfo_rotator.h; no std::complex multiply
 * and no cexp ever reach the symbol table, so __muldc3/__mulsc3/cexp stay
 * undefined-reference free.
 */

#include <openuwb/phy/hrp/tx/detail/sparse_kernels.h>

#include <openuwb/dsp/cfo_rotator.h>
#include <openuwb/support/simd_config.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>

#if UWB_SIMD_HAVE_AVX2
#include <immintrin.h>
#endif

namespace openuwb {
namespace hrp { namespace tx {
namespace detail {

namespace {

// ---------------------------------------------------------------------------
// Scalar reference quantizers (shared by the SCALAR build and the per-tile
// fallback).  quantize_one is the frozen reference of the TX sparse synth.
// ---------------------------------------------------------------------------
inline float quantize_one(float v, Sc16QuantAccum& qa) noexcept
{
    if (!std::isfinite(v)) {
        qa.non_finite = true;
        return 0.0f;
    }
    const float r = std::nearbyint(v);
    if (r > 32767.0f) {
        ++qa.saturated;
        return 32767.0f;
    }
    if (r < -32768.0f) {
        ++qa.saturated;
        return -32768.0f;
    }
    return r;
}

void quantize_real_scalar(const float* src,
                          size_t n,
                          float scale,
                          int16_t* out_iq,
                          Sc16QuantAccum& qa) noexcept
{
    for (size_t i = 0; i < n; ++i) {
        const float x = src[i];
        const float ax = std::fabs(x);
        if (ax > qa.peak_abs)
            qa.peak_abs = ax;
        const float o = quantize_one(x * scale, qa);
        out_iq[2 * i] = static_cast<int16_t>(o);
        out_iq[2 * i + 1] = 0;
    }
}

void quantize_cfo_scalar(const float* src,
                         size_t n,
                         const float* cr,
                         const float* ci,
                         float scale,
                         int16_t* out_iq,
                         Sc16QuantAccum& qa) noexcept
{
    for (size_t i = 0; i < n; ++i) {
        const float x = src[i];
        const float re = x * cr[i];
        const float im = x * ci[i];
        const float are = std::fabs(re);
        const float aim = std::fabs(im);
        if (are > qa.peak_abs)
            qa.peak_abs = are;
        if (aim > qa.peak_abs)
            qa.peak_abs = aim;
        const float oi = quantize_one(re * scale, qa);
        const float oq = quantize_one(im * scale, qa);
        out_iq[2 * i] = static_cast<int16_t>(oi);
        out_iq[2 * i + 1] = static_cast<int16_t>(oq);
    }
}

inline void quantize_cfo_sample(float x,
                                double cr,
                                double ci,
                                float scale,
                                int16_t* out_iq,
                                Sc16QuantAccum& qa) noexcept
{
    const float re = x * static_cast<float>(cr);
    const float im = x * static_cast<float>(ci);
    const float are = std::fabs(re);
    const float aim = std::fabs(im);
    if (are > qa.peak_abs)
        qa.peak_abs = are;
    if (aim > qa.peak_abs)
        qa.peak_abs = aim;
    const float oi = quantize_one(re * scale, qa);
    const float oq = quantize_one(im * scale, qa);
    out_iq[0] = static_cast<int16_t>(oi);
    out_iq[1] = static_cast<int16_t>(oq);
}

void quantize_cfo_nco_scalar(const float* src,
                             size_t n,
                             int64_t start_index,
                             double omega,
                             float scale,
                             int16_t* out_iq,
                             Sc16QuantAccum& qa) noexcept
{
    const double c1 = std::cos(omega);
    const double s1 = std::sin(omega);
    const double c2 = c1 * c1 - s1 * s1;
    const double s2 = 2.0 * c1 * s1;
    const double c4 = c2 * c2 - s2 * s2;
    const double s4 = 2.0 * c2 * s2;
    const double c8 = c4 * c4 - s4 * s4;
    const double s8 = 2.0 * c4 * s4;

    size_t k = 0;
    while (k < n) {
        const size_t blk = std::min(openuwb::dsp::kCfoBlock, n - k);
        const double ph =
            omega * static_cast<double>(start_index + static_cast<int64_t>(k));
        double r[8], im[8];
        r[0] = std::cos(ph);
        im[0] = std::sin(ph);
        for (int lane = 1; lane < 8; ++lane) {
            r[lane] = r[lane - 1] * c1 - im[lane - 1] * s1;
            im[lane] = r[lane - 1] * s1 + im[lane - 1] * c1;
        }

        size_t j = 0;
        for (; j + 8 <= blk; j += 8) {
            for (int lane = 0; lane < 8; ++lane) {
                quantize_cfo_sample(src[k + j + lane], r[lane], im[lane], scale,
                                    out_iq + 2 * (k + j + lane), qa);
                const double nr = r[lane] * c8 - im[lane] * s8;
                const double ni = r[lane] * s8 + im[lane] * c8;
                r[lane] = nr;
                im[lane] = ni;
            }
        }
        double r0 = r[0], i0 = im[0];
        for (; j < blk; ++j) {
            quantize_cfo_sample(src[k + j], r0, i0, scale,
                                out_iq + 2 * (k + j), qa);
            const double nr = r0 * c1 - i0 * s1;
            const double ni = r0 * s1 + i0 * c1;
            r0 = nr;
            i0 = ni;
        }
        k += blk;
    }
}

#if UWB_SIMD_HAVE_AVX2

inline float hmax_ps(__m256 v) noexcept
{
    __m128 lo = _mm256_castps256_ps128(v);
    __m128 hi = _mm256_extractf128_ps(v, 1);
    __m128 m = _mm_max_ps(lo, hi);
    m = _mm_max_ps(m, _mm_movehl_ps(m, m));
    m = _mm_max_ss(m, _mm_shuffle_ps(m, m, 0x55));
    return _mm_cvtss_f32(m);
}

inline int64_t sum_epi32(__m256i v) noexcept
{
    __m128i s = _mm_add_epi32(_mm256_castsi256_si128(v),
                              _mm256_extracti128_si256(v, 1));
    s = _mm_hadd_epi32(s, s);
    s = _mm_hadd_epi32(s, s);
    return static_cast<int64_t>(_mm_cvtsi128_si32(s));
}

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

struct QuantTables {
    __m256 scale;
    __m256 signmask;
    __m256 vmaxf;
    __m256 vminf;
    __m256 vinf_f;
};

inline QuantTables quant_tables(float scale) noexcept
{
    QuantTables t;
    t.scale = _mm256_set1_ps(scale);
    t.signmask = _mm256_set1_ps(-0.0f);
    t.vmaxf = _mm256_set1_ps(32767.0f);
    t.vminf = _mm256_set1_ps(-32768.0f);
    t.vinf_f = _mm256_set1_ps(std::numeric_limits<float>::infinity());
    return t;
}

// Zero-CFO 16-sample block: 2x8 floats in, 16 interleaved (I,0) samples out.
// Fixes the two historical defects:
//   Bug 1: saturation is counted per lane (`sub_epi32` with the -1/0 mask),
//          so I and Q (or two different samples) saturating together both
//          count, instead of being collapsed by a bitwise OR + popcount.
//   Bug 2: finiteness uses |v| < +Inf (Inf and NaN both fail in 1 compare) and
//          the clamp happens in the float domain after round-to-nearest-even,
//          so a finite |v| >= 2^31 can no longer wrap through cvtps_epi32.
inline void quantize_zero_16(const __m256 x0,
                             const __m256 x1,
                             const QuantTables& t,
                             __m256& vpeak,
                             __m256i& vsat,
                             __m256i& vall_finite,
                             __m256i& out0,
                             __m256i& out1) noexcept
{
    const __m256 v0 = _mm256_mul_ps(x0, t.scale);
    const __m256 v1 = _mm256_mul_ps(x1, t.scale);

    vpeak = _mm256_max_ps(
        vpeak, _mm256_max_ps(_mm256_andnot_ps(t.signmask, x0),
                             _mm256_andnot_ps(t.signmask, x1)));

    const __m256 f0 =
        _mm256_cmp_ps(_mm256_andnot_ps(t.signmask, v0), t.vinf_f, _CMP_LT_OQ);
    const __m256 f1 =
        _mm256_cmp_ps(_mm256_andnot_ps(t.signmask, v1), t.vinf_f, _CMP_LT_OQ);
    vall_finite = _mm256_and_si256(
        vall_finite, _mm256_castps_si256(_mm256_and_ps(f0, f1)));

    const __m256 r0 =
        _mm256_round_ps(v0, _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
    const __m256 r1 =
        _mm256_round_ps(v1, _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);

    const __m256 c0 =
        _mm256_min_ps(_mm256_max_ps(r0, t.vminf), t.vmaxf);
    const __m256 c1 =
        _mm256_min_ps(_mm256_max_ps(r1, t.vminf), t.vmaxf);

    // Float-domain saturation masks: one count per saturated sample.
    const __m256 s0 = _mm256_cmp_ps(c0, r0, _CMP_NEQ_OQ);
    const __m256 s1 = _mm256_cmp_ps(c1, r1, _CMP_NEQ_OQ);
    vsat = _mm256_sub_epi32(vsat, _mm256_castps_si256(s0));
    vsat = _mm256_sub_epi32(vsat, _mm256_castps_si256(s1));

    const __m256i iv0 = _mm256_cvtps_epi32(c0);
    const __m256i iv1 = _mm256_cvtps_epi32(c1);

    __m256i p = _mm256_packs_epi32(iv0, iv1);
    p = _mm256_permute4x64_epi64(p, 0xD8); // linear 0..15
    // Zero-extend (not sign-extend) so the upper 16 bits stay 0 for negative
    // sample values and the interleaved (I, 0) layout remains exact.
    out0 = _mm256_cvtepu16_epi32(_mm256_castsi256_si128(p));
    out1 = _mm256_cvtepu16_epi32(_mm256_extracti128_si256(p, 1));
}

void quantize_real_avx2(const float* src,
                        size_t n,
                        float scale,
                        int16_t* out_iq,
                        Sc16QuantAccum& qa) noexcept
{
    const QuantTables t = quant_tables(scale);
    __m256 vpeak = _mm256_setzero_ps();
    __m256i vsat = _mm256_setzero_si256();
    __m256i vall_finite = _mm256_set1_epi32(-1);

    size_t i = 0;
    for (; i + 16 <= n; i += 16) {
        const __m256 x0 = _mm256_loadu_ps(src + i);
        const __m256 x1 = _mm256_loadu_ps(src + i + 8);
        __m256i o0, o1;
        quantize_zero_16(x0, x1, t, vpeak, vsat, vall_finite, o0, o1);
        _mm256_storeu_si256(reinterpret_cast<__m256i*>(out_iq + 2 * i), o0);
        _mm256_storeu_si256(reinterpret_cast<__m256i*>(out_iq + 2 * i + 16),
                            o1);
    }

    if (_mm256_movemask_epi8(vall_finite) != -1) {
        // Any NaN/Inf in the tile: redo the tile with the scalar reference so
        // non_finite is reported exactly and no partial SIMD result escapes.
        quantize_real_scalar(src, n, scale, out_iq, qa);
        return;
    }

    qa.peak_abs = std::max(qa.peak_abs, hmax_ps(vpeak));
    qa.saturated += static_cast<size_t>(sum_epi32(vsat));

    if (i < n)
        quantize_real_scalar(src + i, n - i, scale, out_iq + 2 * i, qa);
}

inline void quantize_cfo_16(const __m256 x0,
                            const __m256 x1,
                            const __m256 cre0,
                            const __m256 cre1,
                            const __m256 cim0,
                            const __m256 cim1,
                            const QuantTables& t,
                            __m256& vpeak,
                            __m256i& vsat,
                            __m256i& vall_finite,
                            __m256i& o0,
                            __m256i& o1) noexcept
{
    const __m256 re0 = _mm256_mul_ps(x0, cre0);
    const __m256 re1 = _mm256_mul_ps(x1, cre1);
    const __m256 im0 = _mm256_mul_ps(x0, cim0);
    const __m256 im1 = _mm256_mul_ps(x1, cim1);

    vpeak = _mm256_max_ps(
        vpeak, _mm256_max_ps(
                   _mm256_max_ps(_mm256_andnot_ps(t.signmask, re0),
                                 _mm256_andnot_ps(t.signmask, re1)),
                   _mm256_max_ps(_mm256_andnot_ps(t.signmask, im0),
                                 _mm256_andnot_ps(t.signmask, im1))));

    const __m256 vi0 = _mm256_mul_ps(re0, t.scale);
    const __m256 vi1 = _mm256_mul_ps(re1, t.scale);
    const __m256 vq0 = _mm256_mul_ps(im0, t.scale);
    const __m256 vq1 = _mm256_mul_ps(im1, t.scale);

    const __m256 f0 =
        _mm256_cmp_ps(_mm256_andnot_ps(t.signmask, vi0), t.vinf_f, _CMP_LT_OQ);
    const __m256 f1 =
        _mm256_cmp_ps(_mm256_andnot_ps(t.signmask, vi1), t.vinf_f, _CMP_LT_OQ);
    const __m256 f2 =
        _mm256_cmp_ps(_mm256_andnot_ps(t.signmask, vq0), t.vinf_f, _CMP_LT_OQ);
    const __m256 f3 =
        _mm256_cmp_ps(_mm256_andnot_ps(t.signmask, vq1), t.vinf_f, _CMP_LT_OQ);
    vall_finite = _mm256_and_si256(
        vall_finite, _mm256_castps_si256(_mm256_and_ps(
                         _mm256_and_ps(f0, f1), _mm256_and_ps(f2, f3))));

    const __m256 ri0 =
        _mm256_round_ps(vi0, _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
    const __m256 ri1 =
        _mm256_round_ps(vi1, _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
    const __m256 rq0 =
        _mm256_round_ps(vq0, _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);
    const __m256 rq1 =
        _mm256_round_ps(vq1, _MM_FROUND_TO_NEAREST_INT | _MM_FROUND_NO_EXC);

    const __m256 ci0 = _mm256_min_ps(_mm256_max_ps(ri0, t.vminf), t.vmaxf);
    const __m256 ci1 = _mm256_min_ps(_mm256_max_ps(ri1, t.vminf), t.vmaxf);
    const __m256 cq0 = _mm256_min_ps(_mm256_max_ps(rq0, t.vminf), t.vmaxf);
    const __m256 cq1 = _mm256_min_ps(_mm256_max_ps(rq1, t.vminf), t.vmaxf);

    const __m256 si0 = _mm256_cmp_ps(ci0, ri0, _CMP_NEQ_OQ);
    const __m256 si1 = _mm256_cmp_ps(ci1, ri1, _CMP_NEQ_OQ);
    const __m256 sq0 = _mm256_cmp_ps(cq0, rq0, _CMP_NEQ_OQ);
    const __m256 sq1 = _mm256_cmp_ps(cq1, rq1, _CMP_NEQ_OQ);
    vsat = _mm256_sub_epi32(vsat, _mm256_castps_si256(si0));
    vsat = _mm256_sub_epi32(vsat, _mm256_castps_si256(si1));
    vsat = _mm256_sub_epi32(vsat, _mm256_castps_si256(sq0));
    vsat = _mm256_sub_epi32(vsat, _mm256_castps_si256(sq1));

    const __m256i ivi0 = _mm256_cvtps_epi32(ci0);
    const __m256i ivi1 = _mm256_cvtps_epi32(ci1);
    const __m256i ivq0 = _mm256_cvtps_epi32(cq0);
    const __m256i ivq1 = _mm256_cvtps_epi32(cq1);

    __m256i pi =
        _mm256_permute4x64_epi64(_mm256_packs_epi32(ivi0, ivi1), 0xD8);
    __m256i pq =
        _mm256_permute4x64_epi64(_mm256_packs_epi32(ivq0, ivq1), 0xD8);

    const __m256i lo = _mm256_unpacklo_epi16(pi, pq);
    const __m256i hi = _mm256_unpackhi_epi16(pi, pq);
    o0 = _mm256_permute2x128_si256(lo, hi, 0x20);
    o1 = _mm256_permute2x128_si256(lo, hi, 0x31);
}

void quantize_cfo_avx2(const float* src,
                       size_t n,
                       const float* rot_c,
                       const float* rot_i,
                       float scale,
                       int16_t* out_iq,
                       Sc16QuantAccum& qa) noexcept
{
    const QuantTables t = quant_tables(scale);
    __m256 vpeak = _mm256_setzero_ps();
    __m256i vsat = _mm256_setzero_si256();
    __m256i vall_finite = _mm256_set1_epi32(-1);

    size_t i = 0;
    for (; i + 16 <= n; i += 16) {
        const __m256 x0 = _mm256_loadu_ps(src + i);
        const __m256 x1 = _mm256_loadu_ps(src + i + 8);
        const __m256 cre0 = _mm256_loadu_ps(rot_c + i);
        const __m256 cre1 = _mm256_loadu_ps(rot_c + i + 8);
        const __m256 cim0 = _mm256_loadu_ps(rot_i + i);
        const __m256 cim1 = _mm256_loadu_ps(rot_i + i + 8);

        __m256i o0, o1;
        quantize_cfo_16(x0, x1, cre0, cre1, cim0, cim1, t, vpeak, vsat,
                        vall_finite, o0, o1);
        _mm256_storeu_si256(reinterpret_cast<__m256i*>(out_iq + 2 * i), o0);
        _mm256_storeu_si256(reinterpret_cast<__m256i*>(out_iq + 2 * i + 16),
                            o1);
    }

    if (_mm256_movemask_epi8(vall_finite) != -1) {
        quantize_cfo_scalar(src, n, rot_c, rot_i, scale, out_iq, qa);
        return;
    }

    qa.peak_abs = std::max(qa.peak_abs, hmax_ps(vpeak));
    qa.saturated += static_cast<size_t>(sum_epi32(vsat));

    if (i < n)
        quantize_cfo_scalar(src + i, n - i, rot_c + i, rot_i + i, scale,
                            out_iq + 2 * i, qa);
}

void quantize_cfo_nco_avx2(const float* src,
                           size_t n,
                           int64_t start_index,
                           double omega,
                           float scale,
                           int16_t* out_iq,
                           Sc16QuantAccum& qa) noexcept
{
    const QuantTables t = quant_tables(scale);
    __m256 vpeak = _mm256_setzero_ps();
    __m256i vsat = _mm256_setzero_si256();
    __m256i vall_finite = _mm256_set1_epi32(-1);

    const double c1 = std::cos(omega);
    const double s1 = std::sin(omega);
    const double c2 = c1 * c1 - s1 * s1;
    const double s2 = 2.0 * c1 * s1;
    const double c4 = c2 * c2 - s2 * s2;
    const double s4 = 2.0 * c2 * s2;
    const double c8 = c4 * c4 - s4 * s4;
    const double s8 = 2.0 * c4 * s4;
    const __m256d vc8 = _mm256_set1_pd(c8);
    const __m256d vs8 = _mm256_set1_pd(s8);

    size_t k = 0;
    while (k + 16 <= n) {
        const size_t blk = std::min(openuwb::dsp::kCfoBlock, n - k);
        if (blk < 16)
            break;
        const double ph =
            omega * static_cast<double>(start_index + static_cast<int64_t>(k));
        double r[8], im[8];
        r[0] = std::cos(ph);
        im[0] = std::sin(ph);
        for (int lane = 1; lane < 8; ++lane) {
            r[lane] = r[lane - 1] * c1 - im[lane - 1] * s1;
            im[lane] = r[lane - 1] * s1 + im[lane - 1] * c1;
        }
        __m256d vr0 = _mm256_loadu_pd(r);
        __m256d vi0 = _mm256_loadu_pd(im);
        __m256d vr1 = _mm256_loadu_pd(r + 4);
        __m256d vi1 = _mm256_loadu_pd(im + 4);

        size_t j = 0;
        for (; j + 16 <= blk; j += 16) {
            const __m256 x0 = _mm256_loadu_ps(src + k + j);
            const __m256 x1 = _mm256_loadu_ps(src + k + j + 8);

            const __m256 cre0 = _mm256_insertf128_ps(
                _mm256_castps128_ps256(_mm256_cvtpd_ps(vr0)),
                _mm256_cvtpd_ps(vr1), 1);
            const __m256 cim0 = _mm256_insertf128_ps(
                _mm256_castps128_ps256(_mm256_cvtpd_ps(vi0)),
                _mm256_cvtpd_ps(vi1), 1);
            {
                const __m256d nr0 =
                    _mm256_sub_pd(_mm256_mul_pd(vr0, vc8), _mm256_mul_pd(vi0, vs8));
                const __m256d ni0 =
                    _mm256_add_pd(_mm256_mul_pd(vr0, vs8), _mm256_mul_pd(vi0, vc8));
                const __m256d nr1 =
                    _mm256_sub_pd(_mm256_mul_pd(vr1, vc8), _mm256_mul_pd(vi1, vs8));
                const __m256d ni1 =
                    _mm256_add_pd(_mm256_mul_pd(vr1, vs8), _mm256_mul_pd(vi1, vc8));
                vr0 = nr0;
                vi0 = ni0;
                vr1 = nr1;
                vi1 = ni1;
            }

            const __m256 cre1 = _mm256_insertf128_ps(
                _mm256_castps128_ps256(_mm256_cvtpd_ps(vr0)),
                _mm256_cvtpd_ps(vr1), 1);
            const __m256 cim1 = _mm256_insertf128_ps(
                _mm256_castps128_ps256(_mm256_cvtpd_ps(vi0)),
                _mm256_cvtpd_ps(vi1), 1);
            {
                const __m256d nr0 =
                    _mm256_sub_pd(_mm256_mul_pd(vr0, vc8), _mm256_mul_pd(vi0, vs8));
                const __m256d ni0 =
                    _mm256_add_pd(_mm256_mul_pd(vr0, vs8), _mm256_mul_pd(vi0, vc8));
                const __m256d nr1 =
                    _mm256_sub_pd(_mm256_mul_pd(vr1, vc8), _mm256_mul_pd(vi1, vs8));
                const __m256d ni1 =
                    _mm256_add_pd(_mm256_mul_pd(vr1, vs8), _mm256_mul_pd(vi1, vc8));
                vr0 = nr0;
                vi0 = ni0;
                vr1 = nr1;
                vi1 = ni1;
            }

            __m256i o0, o1;
            quantize_cfo_16(x0, x1, cre0, cre1, cim0, cim1, t, vpeak, vsat,
                            vall_finite, o0, o1);
            _mm256_storeu_si256(
                reinterpret_cast<__m256i*>(out_iq + 2 * (k + j)), o0);
            _mm256_storeu_si256(
                reinterpret_cast<__m256i*>(out_iq + 2 * (k + j) + 16), o1);
        }
        k += j;
    }

    if (_mm256_movemask_epi8(vall_finite) != -1) {
        quantize_cfo_nco_scalar(src, n, start_index, omega, scale, out_iq, qa);
        return;
    }

    qa.peak_abs = std::max(qa.peak_abs, hmax_ps(vpeak));
    qa.saturated += static_cast<size_t>(sum_epi32(vsat));

    if (k < n)
        quantize_cfo_nco_scalar(src + k, n - k,
                                start_index + static_cast<int64_t>(k), omega,
                                scale, out_iq + 2 * k, qa);
}

// ---------------------------------------------------------------------------
// Real sparse-tile accumulation: 11 resident YMM registers hold an 88-float
// window; the window advances in 8-float steps and the sign is folded without
// a data-dependent branch, so there is no store-to-load overlap, no
// data-dependent branch and no per-impulse call/vzeroupper.
// ---------------------------------------------------------------------------
template <bool MIs65>
size_t accumulate_real_window80(float* tile,
                                size_t tile_len,
                                int64_t tile_q,
                                const SparseRealKernel& k,
                                const PulseEvent* events,
                                size_t count) noexcept
{
    const float* const table = k.table;
    const size_t padded = k.padded_stride;
    const uint32_t L = k.interp;
    const uint32_t M = k.decim;

    int64_t win_q = 0;
    __m256 acc[11];
    for (int j = 0; j < 11; ++j)
        acc[j] = _mm256_loadu_ps(tile + win_q + 8 * j);

    size_t e = 0;
    for (; e < count; ++e) {
        const uint64_t x =
            static_cast<uint64_t>(events[e].sample_offset) *
            static_cast<uint64_t>(L);
        const uint64_t q_u =
            (MIs65 && x < (1ull << 30)) ? ((x * 66076420ull) >> 32) : (x / M);
        const uint32_t r = static_cast<uint32_t>(
            x - q_u * (MIs65 ? 65ull : static_cast<uint64_t>(M)));
        const int64_t rel = static_cast<int64_t>(q_u) - tile_q;
        if (rel < 0)
            continue;
        if (rel >= static_cast<int64_t>(tile_len))
            break;

        if (rel >= win_q + 8) {
            if (rel - win_q >= 32) {
                for (int j = 0; j < 11; ++j)
                    _mm256_storeu_ps(tile + win_q + 8 * j, acc[j]);
                win_q = rel & ~static_cast<int64_t>(7);
                for (int j = 0; j < 11; ++j)
                    acc[j] = _mm256_loadu_ps(tile + win_q + 8 * j);
            } else {
                while (rel >= win_q + 8) {
                    _mm256_storeu_ps(tile + win_q, acc[0]);
                    for (int j = 0; j < 10; ++j)
                        acc[j] = acc[j + 1];
                    acc[10] = _mm256_loadu_ps(tile + win_q + 88);
                    win_q += 8;
                }
            }
        }

        const int64_t d = rel - win_q; // 0..7
        const float* row =
            table + static_cast<size_t>(r) * padded + static_cast<size_t>(8 - d);
        const __m256 vsign = broadcast_sign_pm1(events[e].sign);
        for (int j = 0; j < 11; ++j)
            acc[j] = _mm256_fmadd_ps(_mm256_loadu_ps(row + 8 * j), vsign,
                                     acc[j]);
    }

    for (int j = 0; j < 11; ++j)
        _mm256_storeu_ps(tile + win_q + 8 * j, acc[j]);
    return e;
}


#endif // UWB_SIMD_HAVE_AVX2

size_t accumulate_real_generic(float* tile,
                               size_t tile_len,
                               int64_t tile_q,
                               const SparseRealKernel& k,
                               const PulseEvent* events,
                               size_t count,
                               bool use_simd) noexcept
{
    const size_t padded = k.padded_stride;
    const size_t stride = k.stride;
    (void)use_simd;

    size_t e = 0;
    for (; e < count; ++e) {
        int64_t q = 0;
        uint32_t r = 0;
        event_qr(events[e].sample_offset, k.interp, k.decim, q, r);
        const int64_t rel = q - tile_q;
        if (rel < 0)
            continue;
        if (rel >= static_cast<int64_t>(tile_len))
            break;

        const float* row = k.table + static_cast<size_t>(r) * padded + 8;
        float* dst = tile + rel;
        size_t i = 0;
#if UWB_SIMD_HAVE_AVX2
        if (use_simd) {
            const __m256 vsign = broadcast_sign_pm1(events[e].sign);
            for (; i + 8 <= stride; i += 8) {
                _mm256_storeu_ps(
                    dst + i,
                    _mm256_fmadd_ps(_mm256_loadu_ps(row + i), vsign,
                                    _mm256_loadu_ps(dst + i)));
            }
        }
#endif
        const bool neg = events[e].sign < 0;
        for (; i < stride; ++i)
            dst[i] += neg ? -row[i] : row[i];
    }
    return e;
}


} // namespace

// ===========================================================================
// Public kernels
// ===========================================================================

size_t accumulate_real_polyphase_tile(float* tile,
                                      size_t tile_len,
                                      int64_t tile_q,
                                      const SparseRealKernel& kernel,
                                      const PulseEvent* events,
                                      size_t count,
                                      bool use_simd) noexcept
{
    if (!tile || count == 0 || tile_len == 0 || !kernel.table)
        return 0;
#if UWB_SIMD_HAVE_AVX2
    if (use_simd && kernel.stride == 80) {
        if (kernel.decim == 65)
            return accumulate_real_window80<true>(tile, tile_len, tile_q, kernel,
                                                  events, count);
        return accumulate_real_window80<false>(tile, tile_len, tile_q, kernel,
                                               events, count);
    }
#else
    (void)use_simd;
#endif
    return accumulate_real_generic(tile, tile_len, tile_q, kernel, events,
                                   count, use_simd);
}

void quantize_real_sc16(const float* src,
                        size_t n,
                        float scale,
                        int16_t* out_iq,
                        Sc16QuantAccum& qa,
                        bool use_simd) noexcept
{
    if (!src || !out_iq || n == 0)
        return;
#if UWB_SIMD_HAVE_AVX2
    if (use_simd) {
        quantize_real_avx2(src, n, scale, out_iq, qa);
        return;
    }
#else
    (void)use_simd;
#endif
    quantize_real_scalar(src, n, scale, out_iq, qa);
}

void quantize_cfo_sc16(const float* src,
                       size_t n,
                       const float* rot_c,
                       const float* rot_i,
                       float scale,
                       int16_t* out_iq,
                       Sc16QuantAccum& qa,
                       bool use_simd) noexcept
{
    if (!src || !out_iq || !rot_c || !rot_i || n == 0)
        return;
#if UWB_SIMD_HAVE_AVX2
    if (use_simd) {
        quantize_cfo_avx2(src, n, rot_c, rot_i, scale, out_iq, qa);
        return;
    }
#else
    (void)use_simd;
#endif
    quantize_cfo_scalar(src, n, rot_c, rot_i, scale, out_iq, qa);
}

void quantize_cfo_nco_sc16(const float* src,
                           size_t n,
                           int64_t start_index,
                           double omega,
                           float scale,
                           int16_t* out_iq,
                           Sc16QuantAccum& qa,
                           bool use_simd) noexcept
{
    if (!src || !out_iq || n == 0)
        return;
#if UWB_SIMD_HAVE_AVX2
    if (use_simd) {
        quantize_cfo_nco_avx2(src, n, start_index, omega, scale, out_iq, qa);
        return;
    }
#else
    (void)use_simd;
#endif
    quantize_cfo_nco_scalar(src, n, start_index, omega, scale, out_iq, qa);
}

} // namespace detail
} } // namespace hrp::tx
} // namespace openuwb
