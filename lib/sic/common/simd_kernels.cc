/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Central SIMD kernel implementation for the SIC domain.
 *
 * Every vector body is gated by the compile-time UWB_SIMD_HAVE_AVX2 switch and
 * carries an exact scalar reference.  There is no runtime CPUID and no target
 * attribute, so a SCALAR build executes only the scalar reference.  Bodies are
 * moved verbatim from uwb_sic_unified.cc / uwb_discrete_cir_estimator.cc /
 * uwb_discrete_cir_reconstruct.cc.
 */

#include "internal/simd_kernels.h"

#include <openuwb/support/simd_config.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>

#if UWB_SIMD_HAVE_AVX2
#include <immintrin.h>
#endif

namespace openuwb {
namespace sic {
namespace detail {

namespace {
using cf = std::complex<float>;
} // namespace

// ---------------------------------------------------------------------------
// Discrete estimator input gate.
// ---------------------------------------------------------------------------
bool scan_finite_cf(const std::complex<float>* y, size_t count) noexcept
{
    if (!y || count == 0)
        return true;
    const float* data = reinterpret_cast<const float*>(y);
    const size_t total = 2 * count;
    size_t i = 0;
#if UWB_SIMD_HAVE_AVX2
    const __m256i exp_mask = _mm256_set1_epi32(0x7F800000);
    __m256i or_acc = _mm256_setzero_si256();
    const size_t limit32 = (total >= 32) ? (total - 31) : 0;
    for (; i < limit32; i += 32) {
        const __m256i v0 =
            _mm256_loadu_si256(reinterpret_cast<const __m256i*>(data + i));
        const __m256i v1 =
            _mm256_loadu_si256(reinterpret_cast<const __m256i*>(data + i + 8));
        const __m256i v2 =
            _mm256_loadu_si256(reinterpret_cast<const __m256i*>(data + i + 16));
        const __m256i v3 =
            _mm256_loadu_si256(reinterpret_cast<const __m256i*>(data + i + 24));
        const __m256i m0 = _mm256_cmpeq_epi32(_mm256_and_si256(v0, exp_mask), exp_mask);
        const __m256i m1 = _mm256_cmpeq_epi32(_mm256_and_si256(v1, exp_mask), exp_mask);
        const __m256i m2 = _mm256_cmpeq_epi32(_mm256_and_si256(v2, exp_mask), exp_mask);
        const __m256i m3 = _mm256_cmpeq_epi32(_mm256_and_si256(v3, exp_mask), exp_mask);
        or_acc = _mm256_or_si256(
            or_acc, _mm256_or_si256(_mm256_or_si256(m0, m1), _mm256_or_si256(m2, m3)));
    }
    const size_t limit8 = (total >= 8) ? (total - 7) : 0;
    for (; i < limit8; i += 8) {
        const __m256i v =
            _mm256_loadu_si256(reinterpret_cast<const __m256i*>(data + i));
        or_acc = _mm256_or_si256(
            or_acc, _mm256_cmpeq_epi32(_mm256_and_si256(v, exp_mask), exp_mask));
    }
    if (!_mm256_testz_si256(or_acc, or_acc))
        return false;
#endif
    for (; i < total; ++i) {
        if (!std::isfinite(data[i]))
            return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Scale + finite check (one pass).  Bit-identical to dst[i] = src[i] * scale.
// ---------------------------------------------------------------------------
bool scale_copy_checked_cf(const std::complex<float>* src,
                           std::complex<float>* dst,
                           size_t count,
                           float scale) noexcept
{
    const float* s = reinterpret_cast<const float*>(src);
    float* d = reinterpret_cast<float*>(dst);
    const size_t floats = 2 * count;
    size_t i = 0;
#if UWB_SIMD_HAVE_AVX2
    const __m256 vs = _mm256_set1_ps(scale);
    const __m256 sign = _mm256_set1_ps(-0.0f);
    const __m256 inf = _mm256_set1_ps(std::numeric_limits<float>::infinity());
    for (; i + 8 <= floats; i += 8) {
        const __m256 v = _mm256_loadu_ps(s + i);
        const __m256 mag = _mm256_andnot_ps(sign, v);
        const __m256 fin = _mm256_cmp_ps(mag, inf, _CMP_LT_OQ);
        if (_mm256_movemask_ps(fin) != 0xFF)
            return false;
        _mm256_storeu_ps(d + i, _mm256_mul_ps(v, vs));
    }
#endif
    for (; i < floats; ++i) {
        const float v = s[i];
        if (!std::isfinite(v))
            return false;
        d[i] = v * scale;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Fused ROI energy (double accumulation).
// ---------------------------------------------------------------------------
void compute_roi_energies_impl(const std::complex<float>* y,
                               const std::complex<float>* out,
                               int64_t start,
                               int64_t end,
                               double& e_y,
                               double& e_out) noexcept
{
    e_y = 0.0;
    e_out = 0.0;
    if (!y || !out || end <= start || start < 0)
        return;
    const size_t count = static_cast<size_t>(end - start);

#if UWB_SIMD_HAVE_AVX2
    const float* py = reinterpret_cast<const float*>(y + start);
    const float* pout = reinterpret_cast<const float*>(out + start);

    __m256d y_acc0 = _mm256_setzero_pd();
    __m256d y_acc1 = _mm256_setzero_pd();
    __m256d y_acc2 = _mm256_setzero_pd();
    __m256d y_acc3 = _mm256_setzero_pd();

    __m256d out_acc0 = _mm256_setzero_pd();
    __m256d out_acc1 = _mm256_setzero_pd();
    __m256d out_acc2 = _mm256_setzero_pd();
    __m256d out_acc3 = _mm256_setzero_pd();

    size_t i = 0;
    const size_t unroll8 = count & ~size_t(7);
    for (; i < unroll8; i += 8) {
        __m256 vy0 = _mm256_loadu_ps(py + 2 * i);
        __m256 vy1 = _mm256_loadu_ps(py + 2 * i + 8);
        __m256 vout0 = _mm256_loadu_ps(pout + 2 * i);
        __m256 vout1 = _mm256_loadu_ps(pout + 2 * i + 8);

        __m256 vy0_sq = _mm256_mul_ps(vy0, vy0);
        __m256 vy1_sq = _mm256_mul_ps(vy1, vy1);
        __m256 vout0_sq = _mm256_mul_ps(vout0, vout0);
        __m256 vout1_sq = _mm256_mul_ps(vout1, vout1);

        y_acc0 = _mm256_add_pd(y_acc0, _mm256_cvtps_pd(_mm256_castps256_ps128(vy0_sq)));
        y_acc1 = _mm256_add_pd(y_acc1, _mm256_cvtps_pd(_mm256_extractf128_ps(vy0_sq, 1)));
        y_acc2 = _mm256_add_pd(y_acc2, _mm256_cvtps_pd(_mm256_castps256_ps128(vy1_sq)));
        y_acc3 = _mm256_add_pd(y_acc3, _mm256_cvtps_pd(_mm256_extractf128_ps(vy1_sq, 1)));

        out_acc0 = _mm256_add_pd(out_acc0, _mm256_cvtps_pd(_mm256_castps256_ps128(vout0_sq)));
        out_acc1 = _mm256_add_pd(out_acc1, _mm256_cvtps_pd(_mm256_extractf128_ps(vout0_sq, 1)));
        out_acc2 = _mm256_add_pd(out_acc2, _mm256_cvtps_pd(_mm256_castps256_ps128(vout1_sq)));
        out_acc3 = _mm256_add_pd(out_acc3, _mm256_cvtps_pd(_mm256_extractf128_ps(vout1_sq, 1)));
    }

    if (i + 4 <= count) {
        __m256 vy0 = _mm256_loadu_ps(py + 2 * i);
        __m256 vout0 = _mm256_loadu_ps(pout + 2 * i);

        __m256 vy0_sq = _mm256_mul_ps(vy0, vy0);
        __m256 vout0_sq = _mm256_mul_ps(vout0, vout0);

        y_acc0 = _mm256_add_pd(y_acc0, _mm256_cvtps_pd(_mm256_castps256_ps128(vy0_sq)));
        y_acc1 = _mm256_add_pd(y_acc1, _mm256_cvtps_pd(_mm256_extractf128_ps(vy0_sq, 1)));

        out_acc0 = _mm256_add_pd(out_acc0, _mm256_cvtps_pd(_mm256_castps256_ps128(vout0_sq)));
        out_acc1 = _mm256_add_pd(out_acc1, _mm256_cvtps_pd(_mm256_extractf128_ps(vout0_sq, 1)));
        i += 4;
    }

    __m256d y_sum = _mm256_add_pd(_mm256_add_pd(y_acc0, y_acc1),
                                  _mm256_add_pd(y_acc2, y_acc3));
    alignas(32) double y_buf[4];
    _mm256_storeu_pd(y_buf, y_sum);
    double sum_y = y_buf[0] + y_buf[1] + y_buf[2] + y_buf[3];

    __m256d out_sum = _mm256_add_pd(_mm256_add_pd(out_acc0, out_acc1),
                                    _mm256_add_pd(out_acc2, out_acc3));
    alignas(32) double out_buf[4];
    _mm256_storeu_pd(out_buf, out_sum);
    double sum_out = out_buf[0] + out_buf[1] + out_buf[2] + out_buf[3];

    for (; i < count; ++i) {
        sum_y += std::norm(y[start + i]);
        sum_out += std::norm(out[start + i]);
    }
    e_y = sum_y;
    e_out = sum_out;
#else
    double sum_y = 0.0;
    double sum_out = 0.0;
    for (size_t i = 0; i < count; ++i) {
        sum_y += std::norm(y[start + i]);
        sum_out += std::norm(out[start + i]);
    }
    e_y = sum_y;
    e_out = sum_out;
#endif
}

// ---------------------------------------------------------------------------
// Empirical L1 prefix finite scan.
// ---------------------------------------------------------------------------
bool scan_prefix_finite(const std::complex<float>* y, size_t n_cplx) noexcept
{
    if (!y || n_cplx == 0)
        return true;
    const float* data = reinterpret_cast<const float*>(y);
    const size_t count = 2 * n_cplx;
    size_t i = 0;
#if UWB_SIMD_HAVE_AVX2
    const __m256i exp_mask = _mm256_set1_epi32(0x7F800000);
    __m256i or_acc = _mm256_setzero_si256();
    const size_t limit32 = (count >= 32) ? (count - 31) : 0;
    for (; i < limit32; i += 32) {
        const __m256i v0 = _mm256_castps_si256(_mm256_loadu_ps(data + i));
        const __m256i v1 = _mm256_castps_si256(_mm256_loadu_ps(data + i + 8));
        const __m256i v2 = _mm256_castps_si256(_mm256_loadu_ps(data + i + 16));
        const __m256i v3 = _mm256_castps_si256(_mm256_loadu_ps(data + i + 24));
        const __m256i m0 = _mm256_cmpeq_epi32(_mm256_and_si256(v0, exp_mask), exp_mask);
        const __m256i m1 = _mm256_cmpeq_epi32(_mm256_and_si256(v1, exp_mask), exp_mask);
        const __m256i m2 = _mm256_cmpeq_epi32(_mm256_and_si256(v2, exp_mask), exp_mask);
        const __m256i m3 = _mm256_cmpeq_epi32(_mm256_and_si256(v3, exp_mask), exp_mask);
        or_acc = _mm256_or_si256(
            or_acc, _mm256_or_si256(_mm256_or_si256(m0, m1), _mm256_or_si256(m2, m3)));
    }
    const size_t limit8 = (count >= 8) ? (count - 7) : 0;
    for (; i < limit8; i += 8) {
        const __m256i v = _mm256_castps_si256(_mm256_loadu_ps(data + i));
        or_acc = _mm256_or_si256(
            or_acc, _mm256_cmpeq_epi32(_mm256_and_si256(v, exp_mask), exp_mask));
    }
    if (!_mm256_testz_si256(or_acc, or_acc))
        return false;
#endif
    for (; i < count; ++i) {
        if (!std::isfinite(data[i]))
            return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// Empirical L1 per-symbol kernels.
// ---------------------------------------------------------------------------
#if UWB_SIMD_HAVE_AVX2
inline double hsum256_ps(__m256 v)
{
    const __m128 lo = _mm256_castps256_ps128(v);
    const __m128 hi = _mm256_extractf128_ps(v, 1);
    const __m128 s4 = _mm_add_ps(lo, hi);
    const __m128 s2 = _mm_add_ps(s4, _mm_movehl_ps(s4, s4));
    const __m128 s1 = _mm_add_ss(s2, _mm_shuffle_ps(s2, s2, 0x55));
    return static_cast<double>(_mm_cvtss_f32(s1));
}
#endif

void accum_rotated_symbol(const float* pk, float ar, float ai, float* dst,
                          size_t n_cplx) noexcept
{
    size_t i = 0;
#if UWB_SIMD_HAVE_AVX2
    const __m256 var = _mm256_set1_ps(ar);
    const __m256 vai = _mm256_setr_ps(-ai, ai, -ai, ai, -ai, ai, -ai, ai);
    for (; i + 8 <= n_cplx; i += 8) {
        const __m256 x0 = _mm256_loadu_ps(pk + 2 * i);
        const __m256 x1 = _mm256_loadu_ps(pk + 2 * i + 8);
        const __m256 d0 = _mm256_loadu_ps(dst + 2 * i);
        const __m256 d1 = _mm256_loadu_ps(dst + 2 * i + 8);
        const __m256 x0s = _mm256_permute_ps(x0, 0xB1);
        const __m256 x1s = _mm256_permute_ps(x1, 0xB1);
        const __m256 r0 = _mm256_fmadd_ps(x0s, vai, _mm256_mul_ps(x0, var));
        const __m256 r1 = _mm256_fmadd_ps(x1s, vai, _mm256_mul_ps(x1, var));
        _mm256_storeu_ps(dst + 2 * i, _mm256_add_ps(d0, r0));
        _mm256_storeu_ps(dst + 2 * i + 8, _mm256_add_ps(d1, r1));
    }
    if (i + 4 <= n_cplx) {
        const __m256 x0 = _mm256_loadu_ps(pk + 2 * i);
        const __m256 d0 = _mm256_loadu_ps(dst + 2 * i);
        const __m256 x0s = _mm256_permute_ps(x0, 0xB1);
        const __m256 r0 = _mm256_fmadd_ps(x0s, vai, _mm256_mul_ps(x0, var));
        _mm256_storeu_ps(dst + 2 * i, _mm256_add_ps(d0, r0));
        i += 4;
    }
#endif
    for (; i < n_cplx; ++i) {
        const float xr = pk[2 * i];
        const float xi = pk[2 * i + 1];
        dst[2 * i] += xr * ar - xi * ai;
        dst[2 * i + 1] += xi * ar + xr * ai;
    }
}

void complex_dot_conj(const float* a, const float* b, size_t n_cplx,
                      double& dre_out, double& dim_out) noexcept
{
    size_t i = 0;
    double dre = 0.0;
    double dim = 0.0;
#if UWB_SIMD_HAVE_AVX2
    const __m256 sign_even = _mm256_setr_ps(-0.0f, 0.0f, -0.0f, 0.0f, -0.0f, 0.0f, -0.0f, 0.0f);
    __m256 re0 = _mm256_setzero_ps();
    __m256 re1 = _mm256_setzero_ps();
    __m256 im0 = _mm256_setzero_ps();
    __m256 im1 = _mm256_setzero_ps();
    for (; i + 8 <= n_cplx; i += 8) {
        const __m256 va0 = _mm256_loadu_ps(a + 2 * i);
        const __m256 vb0 = _mm256_loadu_ps(b + 2 * i);
        const __m256 va1 = _mm256_loadu_ps(a + 2 * i + 8);
        const __m256 vb1 = _mm256_loadu_ps(b + 2 * i + 8);
        const __m256 vb0r = _mm256_xor_ps(_mm256_permute_ps(vb0, 0xB1), sign_even);
        const __m256 vb1r = _mm256_xor_ps(_mm256_permute_ps(vb1, 0xB1), sign_even);
        re0 = _mm256_fmadd_ps(va0, vb0, re0);
        re1 = _mm256_fmadd_ps(va1, vb1, re1);
        im0 = _mm256_fmadd_ps(va0, vb0r, im0);
        im1 = _mm256_fmadd_ps(va1, vb1r, im1);
    }
    if (i + 4 <= n_cplx) {
        const __m256 va0 = _mm256_loadu_ps(a + 2 * i);
        const __m256 vb0 = _mm256_loadu_ps(b + 2 * i);
        const __m256 vb0r = _mm256_xor_ps(_mm256_permute_ps(vb0, 0xB1), sign_even);
        re0 = _mm256_fmadd_ps(va0, vb0, re0);
        im0 = _mm256_fmadd_ps(va0, vb0r, im0);
        i += 4;
    }
    dre = hsum256_ps(_mm256_add_ps(re0, re1));
    dim = hsum256_ps(_mm256_add_ps(im0, im1));
#endif
    for (; i < n_cplx; ++i) {
        const double ar = static_cast<double>(a[2 * i]);
        const double ai = static_cast<double>(a[2 * i + 1]);
        const double br = static_cast<double>(b[2 * i]);
        const double bi = static_cast<double>(b[2 * i + 1]);
        dre += ar * br + ai * bi;
        dim += ai * br - ar * bi;
    }
    dre_out = dre;
    dim_out = dim;
}

void measure_symbol_energy_and_dot(const float* pyf, const float* psf,
                                   size_t len, double& ey_out,
                                   double& dot_re_out,
                                   double& dot_im_out) noexcept
{
    size_t j = 0;
    double ey = 0.0;
    double dre = 0.0;
    double dim = 0.0;
#if UWB_SIMD_HAVE_AVX2
    const __m256 sign_even = _mm256_setr_ps(-0.0f, 0.0f, -0.0f, 0.0f, -0.0f, 0.0f, -0.0f, 0.0f);
    __m256 ey0 = _mm256_setzero_ps();
    __m256 ey1 = _mm256_setzero_ps();
    __m256 re0 = _mm256_setzero_ps();
    __m256 re1 = _mm256_setzero_ps();
    __m256 im0 = _mm256_setzero_ps();
    __m256 im1 = _mm256_setzero_ps();
    for (; j + 8 <= len; j += 8) {
        const __m256 vy0 = _mm256_loadu_ps(pyf + 2 * j);
        const __m256 vs0 = _mm256_loadu_ps(psf + 2 * j);
        const __m256 vy1 = _mm256_loadu_ps(pyf + 2 * j + 8);
        const __m256 vs1 = _mm256_loadu_ps(psf + 2 * j + 8);
        const __m256 vs0r = _mm256_xor_ps(_mm256_permute_ps(vs0, 0xB1), sign_even);
        const __m256 vs1r = _mm256_xor_ps(_mm256_permute_ps(vs1, 0xB1), sign_even);
        ey0 = _mm256_fmadd_ps(vy0, vy0, ey0);
        ey1 = _mm256_fmadd_ps(vy1, vy1, ey1);
        re0 = _mm256_fmadd_ps(vy0, vs0, re0);
        re1 = _mm256_fmadd_ps(vy1, vs1, re1);
        im0 = _mm256_fmadd_ps(vy0, vs0r, im0);
        im1 = _mm256_fmadd_ps(vy1, vs1r, im1);
    }
    if (j + 4 <= len) {
        const __m256 vy0 = _mm256_loadu_ps(pyf + 2 * j);
        const __m256 vs0 = _mm256_loadu_ps(psf + 2 * j);
        const __m256 vs0r = _mm256_xor_ps(_mm256_permute_ps(vs0, 0xB1), sign_even);
        ey0 = _mm256_fmadd_ps(vy0, vy0, ey0);
        re0 = _mm256_fmadd_ps(vy0, vs0, re0);
        im0 = _mm256_fmadd_ps(vy0, vs0r, im0);
        j += 4;
    }
    ey = hsum256_ps(_mm256_add_ps(ey0, ey1));
    dre = hsum256_ps(_mm256_add_ps(re0, re1));
    dim = hsum256_ps(_mm256_add_ps(im0, im1));
#endif
    for (; j < len; ++j) {
        const double yr = static_cast<double>(pyf[2 * j]);
        const double yi = static_cast<double>(pyf[2 * j + 1]);
        const double sr = static_cast<double>(psf[2 * j]);
        const double si = static_cast<double>(psf[2 * j + 1]);
        ey += yr * yr + yi * yi;
        dre += yr * sr + yi * si;
        dim += yi * sr - yr * si;
    }
    ey_out = ey;
    dot_re_out = dre;
    dot_im_out = dim;
}

namespace {

template <bool WriteIHat>
double subtract_scaled_symbol_impl(const float* pyf, const float* psf,
                                   float kr, float ki, size_t len,
                                   float* poutf, float* pihatf)
{
    size_t j = 0;
    double eout = 0.0;
#if UWB_SIMD_HAVE_AVX2
    const __m256 vkr = _mm256_set1_ps(kr);
    const __m256 vki = _mm256_setr_ps(-ki, ki, -ki, ki, -ki, ki, -ki, ki);
    __m256 eo0 = _mm256_setzero_ps();
    __m256 eo1 = _mm256_setzero_ps();
    for (; j + 8 <= len; j += 8) {
        const __m256 vs0 = _mm256_loadu_ps(psf + 2 * j);
        const __m256 vs1 = _mm256_loadu_ps(psf + 2 * j + 8);
        const __m256 vy0 = _mm256_loadu_ps(pyf + 2 * j);
        const __m256 vy1 = _mm256_loadu_ps(pyf + 2 * j + 8);
        const __m256 vs0s = _mm256_permute_ps(vs0, 0xB1);
        const __m256 vs1s = _mm256_permute_ps(vs1, 0xB1);
        const __m256 vi0 = _mm256_fmadd_ps(vs0s, vki, _mm256_mul_ps(vs0, vkr));
        const __m256 vi1 = _mm256_fmadd_ps(vs1s, vki, _mm256_mul_ps(vs1, vkr));
        const __m256 vo0 = _mm256_sub_ps(vy0, vi0);
        const __m256 vo1 = _mm256_sub_ps(vy1, vi1);
        eo0 = _mm256_fmadd_ps(vo0, vo0, eo0);
        eo1 = _mm256_fmadd_ps(vo1, vo1, eo1);
        if constexpr (WriteIHat) {
            _mm256_storeu_ps(pihatf + 2 * j, vi0);
            _mm256_storeu_ps(pihatf + 2 * j + 8, vi1);
        }
        _mm256_storeu_ps(poutf + 2 * j, vo0);
        _mm256_storeu_ps(poutf + 2 * j + 8, vo1);
    }
    if (j + 4 <= len) {
        const __m256 vs0 = _mm256_loadu_ps(psf + 2 * j);
        const __m256 vy0 = _mm256_loadu_ps(pyf + 2 * j);
        const __m256 vs0s = _mm256_permute_ps(vs0, 0xB1);
        const __m256 vi0 = _mm256_fmadd_ps(vs0s, vki, _mm256_mul_ps(vs0, vkr));
        const __m256 vo0 = _mm256_sub_ps(vy0, vi0);
        eo0 = _mm256_fmadd_ps(vo0, vo0, eo0);
        if constexpr (WriteIHat) {
            _mm256_storeu_ps(pihatf + 2 * j, vi0);
        }
        _mm256_storeu_ps(poutf + 2 * j, vo0);
        j += 4;
    }
    eout = hsum256_ps(_mm256_add_ps(eo0, eo1));
#endif
    for (; j < len; ++j) {
        const float sr = psf[2 * j];
        const float si = psf[2 * j + 1];
        const float ir = kr * sr - ki * si;
        const float ii = kr * si + ki * sr;
        const float or_ = pyf[2 * j] - ir;
        const float oi_ = pyf[2 * j + 1] - ii;
        if constexpr (WriteIHat) {
            pihatf[2 * j] = ir;
            pihatf[2 * j + 1] = ii;
        }
        poutf[2 * j] = or_;
        poutf[2 * j + 1] = oi_;
        eout += static_cast<double>(or_) * static_cast<double>(or_) +
                static_cast<double>(oi_) * static_cast<double>(oi_);
    }
    return eout;
}

} // namespace

double subtract_scaled_symbol_measure(const float* pyf, const float* psf,
                                      float kr, float ki, size_t len,
                                      float* poutf, float* pihatf) noexcept
{
    return subtract_scaled_symbol_impl<true>(pyf, psf, kr, ki, len, poutf,
                                             pihatf);
}

double subtract_scaled_symbol_measure_no_ihat(const float* pyf,
                                              const float* psf, float kr,
                                              float ki, size_t len,
                                              float* poutf) noexcept
{
    return subtract_scaled_symbol_impl<false>(pyf, psf, kr, ki, len, poutf,
                                              nullptr);
}

} // namespace detail
} // namespace sic
} // namespace openuwb
