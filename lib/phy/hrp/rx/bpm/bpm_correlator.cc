// SPDX-License-Identifier: GPL-3.0-or-later
#include <openuwb/phy/hrp/rx/demodulator.h>
#include "bpm_correlator.h"
#include "bpm_simd_kernels.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace openuwb::hrp::rx {

BpmDecision decide_bpm_symbol(const float* metrics, bool chip_stream)
{
    float magnitude[2] = { std::abs(metrics[0]), std::abs(metrics[1]) };
    float best[2] = { metrics[0], metrics[1] };
    for (int half = 0; half < 2; ++half) {
        if (chip_stream && !(magnitude[half] > -1e30f)) {
            magnitude[half] = -1e30f;
            best[half] = 0.0f;
        }
        const float second = std::abs(metrics[half + 2]);
        if (second > magnitude[half]) {
            magnitude[half] = second;
            best[half] = metrics[half + 2];
        }
    }
    const int8_t position = magnitude[0] >= magnitude[1] ? 0 : 1;
    return { position, static_cast<int8_t>(best[position] < 0.0f),
             magnitude[0] - magnitude[1] };
}

float bpm_polarity_llr(const float* metrics)
{
    const float positive = std::max(std::max(metrics[0], metrics[1]),
                                    std::max(metrics[2], metrics[3]));
    const float negative = std::max(std::max(-metrics[0], -metrics[1]),
                                    std::max(-metrics[2], -metrics[3]));
    return positive - negative;
}

namespace {

// Template construction for one symbol:
//   t[q + samples_per_chip * c] += pn[c] * h[q].
// `pn` points at chips_per_burst spreading chips.  h is the pre-conjugated
// CMF vector (the same `h_conj` used by estimate_cir_and_softchips).
inline void build_template_geometry(std::complex<float>* out,
                                    const std::complex<float>* h,
                                    size_t tap_count,
                                    const int8_t* pn,
                                    size_t chips_per_burst,
                                    size_t samples_per_chip)
{
    const size_t len =
        template_length(tap_count, samples_per_chip, chips_per_burst);
    std::fill(out, out + len, std::complex<float>(0.0f, 0.0f));
#if UWB_CIR_FIR_HAVE_AVX2
    const float* hp = reinterpret_cast<const float*>(h);
    const size_t floats = 2 * tap_count;
    for (size_t c = 0; c < chips_per_burst; ++c) {
        const float sign = (pn[c] < 0) ? -1.0f : 1.0f;
        float* dp = reinterpret_cast<float*>(out + samples_per_chip * c);
        const __m256 vsign = _mm256_set1_ps(sign);
        size_t k = 0;
        for (; k + 8 <= floats; k += 8) {
            const __m256 hv = _mm256_loadu_ps(hp + k);
            const __m256 dv = _mm256_loadu_ps(dp + k);
            _mm256_storeu_ps(dp + k, _mm256_fmadd_ps(vsign, hv, dv));
        }
        for (; k < floats; ++k)
            dp[k] += sign * hp[k];
    }
#else
    for (size_t c = 0; c < chips_per_burst; ++c) {
        const float sign = (pn[c] < 0) ? -1.0f : 1.0f;
        std::complex<float>* dst = out + samples_per_chip * c;
        for (size_t q = 0; q < tap_count; ++q)
            dst[q] += sign * h[q];
    }
#endif
}

// Payload wrapper: eight spreading chips per burst, spc = 2.
inline void build_template(std::complex<float>* out,
                           const std::complex<float>* h,
                           size_t tap_count,
                           const int8_t* pn)
{
    build_template_geometry(out, h, tap_count, pn, kChipsPerBurst,
                            kSamplesPerChip);
}

// Generic complex dot for a template of `len` complex values.  Full groups of
// four complex samples use the AVX2/FMA kernel with two accumulators; the
// remaining 0..3 complex samples use a scalar tail.  Only indices below `len`
// are ever loaded, so a template tail never overreads the IQ window.
inline std::complex<float>
dot_generic(const std::complex<float>* rx_win,
            const std::complex<float>* taps,
            size_t len)
{
#if UWB_CIR_FIR_HAVE_AVX2
    const float* xp = reinterpret_cast<const float*>(rx_win);
    const float* hp = reinterpret_cast<const float*>(taps);
    const size_t groups = len / 4;
    __m256 acc0 = _mm256_setzero_ps();
    __m256 acc1 = _mm256_setzero_ps();
    size_t g = 0;
    // Two groups (8 complex) per iteration; both offsets stay below `groups`.
    for (; g + 2 <= groups; g += 2) {
        acc0 = _mm256_add_ps(
            acc0, cir_fir::cir_fir_avx2_group4(
                      xp, hp, static_cast<int>(8 * g)));
        acc1 = _mm256_add_ps(
            acc1, cir_fir::cir_fir_avx2_group4(
                      xp, hp, static_cast<int>(8 * (g + 1))));
    }
    for (; g < groups; ++g)
        acc0 = _mm256_add_ps(
            acc0, cir_fir::cir_fir_avx2_group4(
                      xp, hp, static_cast<int>(8 * g)));

    const __m256 acc = _mm256_add_ps(acc0, acc1);
    const __m128 lo = _mm256_castps256_ps128(acc);
    const __m128 hi = _mm256_extractf128_ps(acc, 1);
    const __m128 s = _mm_add_ps(lo, hi);
    const __m128 s2 = _mm_add_ps(s, _mm_movehl_ps(s, s));
    float re = _mm_cvtss_f32(s2);
    float im = _mm_cvtss_f32(_mm_shuffle_ps(s2, s2, 1));
    // Scalar tail: no speculative load past len.
    for (size_t i = 4 * groups; i < len; ++i) {
        re += rx_win[i].real() * taps[i].real() -
              rx_win[i].imag() * taps[i].imag();
        im += rx_win[i].real() * taps[i].imag() +
              rx_win[i].imag() * taps[i].real();
    }
    return std::complex<float>(re, im);
#else
    return cir_fir::dot_multi_acc8(rx_win, taps, len);
#endif
}

inline std::complex<float>
dot_template(const std::complex<float>* rx_win,
             const std::complex<float>* taps,
             size_t len)
{
    if (len == 52)
        return dot_fixed52(rx_win, taps);
    return dot_generic(rx_win, taps, len);
}

// ---------------------------------------------------------------------------
// Exact-CFO fused payload helpers.
// ---------------------------------------------------------------------------

// Reject any spreading chip outside {+1,-1}.  A zero must never be silently
// treated as +1, so this check is kept even though production callers derive
// the stream from prepare_payload_pn_sequence().  Vectorised over 32 chips; the
// scan is O(symbols*8) bytes and negligible next to the correlation.
inline bool pn_stream_is_pm1(const int8_t* pn, size_t count)
{
#if UWB_CIR_FIR_HAVE_AVX2
    const __m256i one = _mm256_set1_epi8(1);
    const __m256i minus_one = _mm256_set1_epi8(-1);
    size_t i = 0;
    for (; i + 32 <= count; i += 32) {
        const __m256i v =
            _mm256_loadu_si256(reinterpret_cast<const __m256i*>(pn + i));
        const __m256i ok = _mm256_or_si256(_mm256_cmpeq_epi8(v, one),
                                           _mm256_cmpeq_epi8(v, minus_one));
        if (_mm256_movemask_epi8(ok) != -1)
            return false;
    }
    for (; i < count; ++i) {
        if (pn[i] != 1 && pn[i] != -1)
            return false;
    }
    return true;
#else
    for (size_t i = 0; i < count; ++i) {
        if (pn[i] != 1 && pn[i] != -1)
            return false;
    }
    return true;
#endif
}

// dst[q] += (wr + j*wi) * src[q] for q < count.
inline void accumulate_scaled_complex(std::complex<float>* dst,
                                      const std::complex<float>* src,
                                      size_t count,
                                      float wr,
                                      float wi)
{
#if UWB_CIR_FIR_HAVE_AVX2
    const float* sp = reinterpret_cast<const float*>(src);
    float* dp = reinterpret_cast<float*>(dst);
    const __m256 wre = _mm256_set1_ps(wr);
    const __m256 wim = _mm256_set1_ps(wi);
    size_t q = 0;
    for (; q + 4 <= count; q += 4) {
        const __m256 h = _mm256_loadu_ps(sp + 2 * q);
        // [wr*hr - wi*hi, wr*hi + wi*hr, ...]
        const __m256 prod =
            _mm256_fmaddsub_ps(wre, h,
                               _mm256_mul_ps(wim, _mm256_permute_ps(h, 0xB1)));
        _mm256_storeu_ps(dp + 2 * q,
                         _mm256_add_ps(_mm256_loadu_ps(dp + 2 * q), prod));
    }
    for (; q < count; ++q) {
        const float sr = src[q].real();
        const float si = src[q].imag();
        dst[q] += std::complex<float>(wr * sr - wi * si, wr * si + wi * sr);
    }
#else
    for (size_t q = 0; q < count; ++q) {
        const float sr = src[q].real();
        const float si = src[q].imag();
        dst[q] += std::complex<float>(wr * sr - wi * si, wr * si + wi * sr);
    }
#endif
}

// dst[q] = (wr + j*wi) * src[q] for q < count.  dst may not alias src.
inline void scale_complex_copy(std::complex<float>* dst,
                               const std::complex<float>* src,
                               size_t count,
                               float wr,
                               float wi)
{
#if UWB_CIR_FIR_HAVE_AVX2
    const float* sp = reinterpret_cast<const float*>(src);
    float* dp = reinterpret_cast<float*>(dst);
    const __m256 wre = _mm256_set1_ps(wr);
    const __m256 wim = _mm256_set1_ps(wi);
    size_t q = 0;
    for (; q + 4 <= count; q += 4) {
        const __m256 h = _mm256_loadu_ps(sp + 2 * q);
        _mm256_storeu_ps(dp + 2 * q,
                         _mm256_fmaddsub_ps(
                             wre, h,
                             _mm256_mul_ps(wim, _mm256_permute_ps(h, 0xB1))));
    }
    for (; q < count; ++q) {
        const float sr = src[q].real();
        const float si = src[q].imag();
        dst[q] = std::complex<float>(wr * sr - wi * si, wr * si + wi * sr);
    }
#else
    for (size_t q = 0; q < count; ++q) {
        const float sr = src[q].real();
        const float si = src[q].imag();
        dst[q] = std::complex<float>(wr * sr - wi * si, wr * si + wi * sr);
    }
#endif
}

// h_w[q] = h[q] * exp(-j*w*q) and chip_phase[c] = exp(-j*w*2c), c = 0..chips_per_burst-1.
// Both ramps are accumulated in double and rounded once to float.
inline void build_cfo_tap_ramp(std::complex<float>* h_w,
                                 const std::complex<float>* h,
                                 size_t tap_count,
                                 double w,
                                 std::complex<float>* chip_phase,
                                 size_t chips_per_burst = 8)
{
    if (w == 0.0) {
        for (size_t q = 0; q < tap_count; ++q)
            h_w[q] = h[q];
        for (size_t c = 0; c < chips_per_burst; ++c)
            chip_phase[c] = std::complex<float>(1.0f, 0.0f);
        return;
    }
    const std::complex<double> h_step(std::cos(w), -std::sin(w));
    std::complex<double> hp(1.0, 0.0);
    for (size_t q = 0; q < tap_count; ++q) {
        const double re = static_cast<double>(h[q].real());
        const double im = static_cast<double>(h[q].imag());
        h_w[q] = std::complex<float>(
            static_cast<float>(re * hp.real() - im * hp.imag()),
            static_cast<float>(re * hp.imag() + im * hp.real()));
        hp *= h_step;
    }
    const std::complex<double> c_step(std::cos(2.0 * w), -std::sin(2.0 * w));
    std::complex<double> cp(1.0, 0.0);
    for (size_t c = 0; c < chips_per_burst; ++c) {
        chip_phase[c] = std::complex<float>(static_cast<float>(cp.real()),
                                            static_cast<float>(cp.imag()));
        cp *= c_step;
    }
}

// Build the 8 lo / 8 hi half templates.  Requires tap_count == kFusedFastTaps
// and h_w/chip_phase from build_cfo_tap_ramp().
inline void build_bpm_half_lut(std::complex<float>* lut_lo,
                                 std::complex<float>* lut_hi,
                                 const std::complex<float>* h_w,
                                 const std::complex<float>* chip_phase)
{
    constexpr size_t kHalfChips = kChipsPerBurst / 2; // 4
    for (size_t k = 0; k < kFusedHalfTemplates; ++k) {
        std::complex<float>* bl = lut_lo + k * kFusedHalfSpan;
        std::fill(bl, bl + kFusedHalfSpan, std::complex<float>(0.0f, 0.0f));
        for (size_t c = 0; c < kHalfChips; ++c) {
            // Pattern k: chip 0 is +1, bit (c-1) flips chip c.
            const bool flip = (c != 0) && (((k >> (c - 1)) & 1u) != 0);
            const float s = flip ? -1.0f : 1.0f;
            accumulate_scaled_complex(bl + 2 * c, h_w, kFusedFastTaps,
                                      s * chip_phase[c].real(),
                                      s * chip_phase[c].imag());
        }
    }
    // Upper half: same patterns, advanced 8 samples, phase exp(-j*w*8).
    const std::complex<float> hi_phase = chip_phase[kHalfChips];
    for (size_t k = 0; k < kFusedHalfTemplates; ++k) {
        scale_complex_copy(lut_hi + k * kFusedHalfSpan,
                           lut_lo + k * kFusedHalfSpan, kFusedHalfSpan,
                           hi_phase.real(), hi_phase.imag());
    }
}

// tpl[0..51] for one payload symbol from the two half-template indices.
// Signs are exactly +/-1, so they are applied as a sign-bit XOR.
inline void build_bpm_burst_template(std::complex<float>* tpl,
                                        const std::complex<float>* lut_lo,
                                        const std::complex<float>* lut_hi,
                                        size_t idx_lo,
                                        float sign_lo,
                                        size_t idx_hi,
                                        float sign_hi)
{
    const std::complex<float>* lo = lut_lo + idx_lo * kFusedHalfSpan;
    const std::complex<float>* hi = lut_hi + idx_hi * kFusedHalfSpan;
#if UWB_CIR_FIR_HAVE_AVX2
    const __m256 mlo = (sign_lo < 0.0f) ? _mm256_set1_ps(-0.0f)
                                        : _mm256_setzero_ps();
    const __m256 mhi = (sign_hi < 0.0f) ? _mm256_set1_ps(-0.0f)
                                        : _mm256_setzero_ps();
    const float* lop = reinterpret_cast<const float*>(lo);
    const float* hip = reinterpret_cast<const float*>(hi);
    float* tp = reinterpret_cast<float*>(tpl);
    // 0..7 from lo (2 vectors of 4 complex).
    for (size_t v = 0; v < 2; ++v)
        _mm256_storeu_ps(tp + 8 * v,
                         _mm256_xor_ps(_mm256_loadu_ps(lop + 8 * v), mlo));
    // 8..43: lo[8..43] + hi[0..35] (9 vectors).
    for (size_t v = 0; v < 9; ++v)
        _mm256_storeu_ps(
            tp + 16 + 8 * v,
            _mm256_add_ps(_mm256_xor_ps(_mm256_loadu_ps(lop + 16 + 8 * v), mlo),
                          _mm256_xor_ps(_mm256_loadu_ps(hip + 8 * v), mhi)));
    // 44..51 from hi[36..43] (2 vectors).
    for (size_t v = 0; v < 2; ++v)
        _mm256_storeu_ps(tp + 88 + 8 * v,
                         _mm256_xor_ps(_mm256_loadu_ps(hip + 72 + 8 * v), mhi));
#else
    for (size_t u = 0; u < 8; ++u)
        tpl[u] = lo[u] * sign_lo;
    for (size_t u = 8; u < kFusedHalfSpan; ++u)
        tpl[u] = lo[u] * sign_lo + hi[u - 8] * sign_hi;
    for (size_t u = kFusedHalfSpan; u < kFusedFastLen; ++u)
        tpl[u] = hi[u - 8] * sign_hi;
#endif
}

#if UWB_CIR_FIR_HAVE_AVX2
// One complex MAC of four samples against a shared template group.
inline void bpm_mac_group(const float* xp,
                            int off,
                            __m256 ht,
                            __m256 hsw,
                            __m256& acc)
{
    const __m256 x = _mm256_loadu_ps(xp + off);
    const __m256 t = _mm256_mul_ps(_mm256_movehdup_ps(x), hsw);
    acc = _mm256_add_ps(acc, _mm256_fmaddsub_ps(_mm256_moveldup_ps(x), ht, t));
}

inline std::complex<float> bpm_hsum4(__m256 acc)
{
    const __m128 lo = _mm256_castps256_ps128(acc);
    const __m128 hi = _mm256_extractf128_ps(acc, 1);
    const __m128 s = _mm_add_ps(lo, hi);
    const __m128 s2 = _mm_add_ps(s, _mm_movehl_ps(s, s));
    return std::complex<float>(_mm_cvtss_f32(s2),
                               _mm_cvtss_f32(_mm_shuffle_ps(s2, s2, 1)));
}
#endif

// Four candidates sharing one 52-point template.  52 complex = 13 groups of
// four with no scalar tail; the template group is loaded once per iteration
// and reused by all four windows (two accumulators each to hide FMA latency).
inline void dot4_shared_fixed52(const std::complex<float>* x0,
                                const std::complex<float>* x1,
                                const std::complex<float>* x2,
                                const std::complex<float>* x3,
                                const std::complex<float>* tpl,
                                std::complex<float>* m)
{
#if UWB_CIR_FIR_HAVE_AVX2
    const float* hp = reinterpret_cast<const float*>(tpl);
    const float* xp0 = reinterpret_cast<const float*>(x0);
    const float* xp1 = reinterpret_cast<const float*>(x1);
    const float* xp2 = reinterpret_cast<const float*>(x2);
    const float* xp3 = reinterpret_cast<const float*>(x3);
    const __m256 zero = _mm256_setzero_ps();
    __m256 a0 = zero, a1 = zero, a2 = zero, a3 = zero;
    __m256 b0 = zero, b1 = zero, b2 = zero, b3 = zero;
    for (int g = 0; g < 12; g += 2) {
        const int o0 = 8 * g;
        const int o1 = o0 + 8;
        const __m256 ht0 = _mm256_loadu_ps(hp + o0);
        const __m256 hs0 = _mm256_permute_ps(ht0, 0xB1);
        bpm_mac_group(xp0, o0, ht0, hs0, a0);
        bpm_mac_group(xp1, o0, ht0, hs0, a1);
        bpm_mac_group(xp2, o0, ht0, hs0, a2);
        bpm_mac_group(xp3, o0, ht0, hs0, a3);
        const __m256 ht1 = _mm256_loadu_ps(hp + o1);
        const __m256 hs1 = _mm256_permute_ps(ht1, 0xB1);
        bpm_mac_group(xp0, o1, ht1, hs1, b0);
        bpm_mac_group(xp1, o1, ht1, hs1, b1);
        bpm_mac_group(xp2, o1, ht1, hs1, b2);
        bpm_mac_group(xp3, o1, ht1, hs1, b3);
    }
    {
        const int o = 96; // group 12 of 13
        const __m256 ht = _mm256_loadu_ps(hp + o);
        const __m256 hs = _mm256_permute_ps(ht, 0xB1);
        bpm_mac_group(xp0, o, ht, hs, a0);
        bpm_mac_group(xp1, o, ht, hs, a1);
        bpm_mac_group(xp2, o, ht, hs, a2);
        bpm_mac_group(xp3, o, ht, hs, a3);
    }
    m[0] = bpm_hsum4(_mm256_add_ps(a0, b0));
    m[1] = bpm_hsum4(_mm256_add_ps(a1, b1));
    m[2] = bpm_hsum4(_mm256_add_ps(a2, b2));
    m[3] = bpm_hsum4(_mm256_add_ps(a3, b3));
#else
    m[0] = cir_fir::dot_multi_acc8(x0, tpl, kFusedFastLen);
    m[1] = cir_fir::dot_multi_acc8(x1, tpl, kFusedFastLen);
    m[2] = cir_fir::dot_multi_acc8(x2, tpl, kFusedFastLen);
    m[3] = cir_fir::dot_multi_acc8(x3, tpl, kFusedFastLen);
#endif
}

// Two candidates sharing one 52-point template (known-hop payload kernel).
// Same 13 groups of four complex and the same even/odd two-chain reduction as
// dot4_shared_fixed52(), so each output follows the arithmetic path of the
// corresponding column in the 4-candidate kernel and only the two windows
// actually needed are read.  The template group is loaded once per iteration
// and feeds both candidates.  Non-AVX2 platforms fall back to the scalar
// multi-accumulator dot.
inline void dot2_shared_fixed52(const std::complex<float>* x0,
                                const std::complex<float>* x1,
                                const std::complex<float>* tpl,
                                std::complex<float> out[2])
{
#if UWB_CIR_FIR_HAVE_AVX2
    const float* hp = reinterpret_cast<const float*>(tpl);
    const float* xp0 = reinterpret_cast<const float*>(x0);
    const float* xp1 = reinterpret_cast<const float*>(x1);
    const __m256 zero = _mm256_setzero_ps();
    __m256 a0 = zero, a1 = zero;
    __m256 b0 = zero, b1 = zero;
    for (int g = 0; g < 12; g += 2) {
        const int o0 = 8 * g;
        const int o1 = o0 + 8;
        const __m256 ht0 = _mm256_loadu_ps(hp + o0);
        const __m256 hs0 = _mm256_permute_ps(ht0, 0xB1);
        bpm_mac_group(xp0, o0, ht0, hs0, a0);
        bpm_mac_group(xp1, o0, ht0, hs0, a1);
        const __m256 ht1 = _mm256_loadu_ps(hp + o1);
        const __m256 hs1 = _mm256_permute_ps(ht1, 0xB1);
        bpm_mac_group(xp0, o1, ht1, hs1, b0);
        bpm_mac_group(xp1, o1, ht1, hs1, b1);
    }
    {
        const int o = 96; // group 12 of 13
        const __m256 ht = _mm256_loadu_ps(hp + o);
        const __m256 hs = _mm256_permute_ps(ht, 0xB1);
        bpm_mac_group(xp0, o, ht, hs, a0);
        bpm_mac_group(xp1, o, ht, hs, a1);
    }
    out[0] = bpm_hsum4(_mm256_add_ps(a0, b0));
    out[1] = bpm_hsum4(_mm256_add_ps(a1, b1));
#else
    out[0] = cir_fir::dot_multi_acc8(x0, tpl, kFusedFastLen);
    out[1] = cir_fir::dot_multi_acc8(x1, tpl, kFusedFastLen);
#endif
}

// Generic-length shared-template 2-window complex dot (used by fused PHR where
// `len` varies with CIR tap count).  Loads each 4-complex template group once
// and feeds both candidate windows.
inline void dot2_shared_generic(const std::complex<float>* x0,
                                const std::complex<float>* x1,
                                const std::complex<float>* tpl,
                                size_t len,
                                std::complex<float> out[2])
{
    if (len == kFusedFastLen) {
        dot2_shared_fixed52(x0, x1, tpl, out);
        return;
    }
#if UWB_CIR_FIR_HAVE_AVX2
    const float* hp = reinterpret_cast<const float*>(tpl);
    const float* xp0 = reinterpret_cast<const float*>(x0);
    const float* xp1 = reinterpret_cast<const float*>(x1);
    const size_t groups = len / 4;
    const __m256 zero = _mm256_setzero_ps();
    __m256 a0 = zero, a1 = zero;
    __m256 b0 = zero, b1 = zero;
    size_t g = 0;
    for (; g + 2 <= groups; g += 2) {
        const int o0 = static_cast<int>(8 * g);
        const int o1 = o0 + 8;
        const __m256 ht0 = _mm256_loadu_ps(hp + o0);
        const __m256 hs0 = _mm256_permute_ps(ht0, 0xB1);
        bpm_mac_group(xp0, o0, ht0, hs0, a0);
        bpm_mac_group(xp1, o0, ht0, hs0, a1);
        const __m256 ht1 = _mm256_loadu_ps(hp + o1);
        const __m256 hs1 = _mm256_permute_ps(ht1, 0xB1);
        bpm_mac_group(xp0, o1, ht1, hs1, b0);
        bpm_mac_group(xp1, o1, ht1, hs1, b1);
    }
    for (; g < groups; ++g) {
        const int o = static_cast<int>(8 * g);
        const __m256 ht = _mm256_loadu_ps(hp + o);
        const __m256 hs = _mm256_permute_ps(ht, 0xB1);
        bpm_mac_group(xp0, o, ht, hs, a0);
        bpm_mac_group(xp1, o, ht, hs, a1);
    }
    std::complex<float> r0 = bpm_hsum4(_mm256_add_ps(a0, b0));
    std::complex<float> r1 = bpm_hsum4(_mm256_add_ps(a1, b1));
    for (size_t i = 4 * groups; i < len; ++i) {
        const float hr = tpl[i].real();
        const float hi = tpl[i].imag();
        r0 += std::complex<float>(x0[i].real() * hr - x0[i].imag() * hi,
                                  x0[i].real() * hi + x0[i].imag() * hr);
        r1 += std::complex<float>(x1[i].real() * hr - x1[i].imag() * hi,
                                  x1[i].real() * hi + x1[i].imag() * hr);
    }
    out[0] = r0;
    out[1] = r1;
#else
    out[0] = cir_fir::dot_multi_acc8(x0, tpl, len);
    out[1] = cir_fir::dot_multi_acc8(x1, tpl, len);
#endif
}

// Nearest fractional-phase-bin decomposition with correct floor semantics for
// positions on either side of zero:
//   int_pos + bin/phase_bins  ==  round(pos_samples * phase_bins) / phase_bins
// and the residual is always within +/-0.5/phase_bins of pos_samples.
inline bool decompose_frac_position(double pos_samples,
                                    size_t phase_bins,
                                    int64_t& int_pos,
                                    size_t& bin)
{
    if (phase_bins == 0 || !std::isfinite(pos_samples))
        return false;
    const double bins = static_cast<double>(phase_bins);
    const double scaled = pos_samples * bins;
    if (!std::isfinite(scaled) || std::fabs(scaled) > 9.0e15)
        return false;
    const double rounded = std::floor(scaled + 0.5);
    const int64_t n = static_cast<int64_t>(rounded);
    const int64_t ibins = static_cast<int64_t>(phase_bins);
    int64_t q = n / ibins;
    int64_t r = n % ibins;
    if (r < 0) {
        r += ibins;
        --q;
    }
    int_pos = q;
    bin = static_cast<size_t>(r);
    return true;
}

// exp(-j*theta) for one DD-PLL correction step.  With the default gains
// |theta| <= alpha*1 + max_freq_step ~ 0.13 rad, where the truncated series is
// accurate to better than 1e-8; angles that large never happen on the
// production path but still fall back to libm instead of degrading.
inline std::complex<float> ddpll_rot_neg(float theta)
{
    if (std::fabs(theta) <= 0.25f) {
        const float t2 = theta * theta;
        const float c = 1.0f - t2 * (0.5f - t2 * (1.0f / 24.0f));
        const float s =
            theta * (1.0f - t2 * (1.0f / 6.0f - t2 * (1.0f / 120.0f)));
        return std::complex<float>(c, -s);
    }
    return std::complex<float>(std::cos(theta), -std::sin(theta));
}

// Chip budgets for the PHR and 6.81 Mb/s payload.
// 802.15.4z NS-SFD is 8 symbols in every profile the RX supports today
// (estimate_cir_and_softchips() hardcodes sfd_symbols = 8).
inline constexpr size_t kSfdSymbols = 8;
// Conservatively large PHR head used by the production budget formula
// (40 symbols x 508 chips; the actual PHR is 21 x 512 chips).
inline constexpr size_t kLegacyPhrHeadSymbols = 40;
// Matches n_guard in estimate_cir_and_softchips().
inline constexpr size_t kLegacyGuardSymbols = 8;
// Matches n_extra in estimate_cir_and_softchips(): 1000 chips per byte of PSDU
// budget above the 12-byte PHR/header allowance.
inline constexpr double kLegacyExtraChipsPerByte = 1000.0;
// Legacy budget safety factor (1.05).
inline constexpr double kLegacyBudgetFactor = 1.05;
// Tail guard added after the PHR-derived payload range.  It absorbs the
// PSDU-length neighbourhood tried by the payload decoder (the caller already
// budgets psdu_length+2; this is an extra cushion for the final symbol's
// pulse/matched-filter tail).
inline constexpr size_t kFinalGuardChips = 64;

} // namespace

size_t payload_chips_needed(uint32_t psdu_len)
{
    const size_t psdu_bits = static_cast<size_t>(psdu_len) * 8;
    const size_t num_blocks = (psdu_bits + 329) / 330;
    const size_t nsym = psdu_bits + 48 * num_blocks;
    return kPhrSymbols * kPhrChipsPerSymbol + nsym * kChipsPerSymbol;
}

size_t full_frame_chip_budget(const openuwb::hrp::rx::DemodConfig& profile)
{
    const size_t n_shr =
        (profile.frame.sync_repetitions + std::max<size_t>(
            kSfdSymbols, openuwb::hrp::GetSfdSequenceView(
                profile.frame.sfd_mode.c_str()).size)) * openuwb::hrp::kHrpChipsPerSymbol;
    const size_t n_phr_head = kLegacyPhrHeadSymbols * openuwb::hrp::kHrpChipsPerSymbol;
    const size_t extra_bytes =
        (profile.frame.max_psdu_bytes > 12) ? (profile.frame.max_psdu_bytes - 12) : 0;
    const size_t n_extra = static_cast<size_t>(
        std::ceil(static_cast<double>(extra_bytes) *
                  kLegacyExtraChipsPerByte));
    const size_t n_guard = kLegacyGuardSymbols * openuwb::hrp::kHrpChipsPerSymbol;
    size_t n_chips = n_shr + n_phr_head + n_extra + n_guard;
    n_chips = static_cast<size_t>(
        std::ceil(static_cast<double>(n_chips) * kLegacyBudgetFactor));
    return n_chips;
}

size_t sfd_prefix_chip_budget(const openuwb::hrp::rx::DemodConfig& profile)
{
    const size_t n_preamble =
        (profile.frame.sync_repetitions + std::max<size_t>(
            kSfdSymbols, openuwb::hrp::GetSfdSequenceView(
                profile.frame.sfd_mode.c_str()).size)) * openuwb::hrp::kHrpChipsPerSymbol;
    const size_t n_phr_head = kLegacyPhrHeadSymbols * openuwb::hrp::kHrpChipsPerSymbol;
    size_t budget = static_cast<size_t>(
        std::ceil(static_cast<double>(n_preamble + n_phr_head) *
                  kLegacyBudgetFactor));
    const size_t cap = full_frame_chip_budget(profile);
    return std::min(budget, cap);
}

size_t ns_sfd_prefix_chip_budget(const openuwb::hrp::rx::DemodConfig& profile)
{
    const size_t expected =
        profile.frame.sync_repetitions * openuwb::hrp::kHrpChipsPerSymbol;
    const size_t ns_sfd_positive_shift = 8;
    const size_t sfd_len = openuwb::hrp::GetSfdSequenceView(
        profile.frame.sfd_mode.c_str()).size * openuwb::hrp::kHrpChipsPerSymbol;
    return expected + ns_sfd_positive_shift + sfd_len + 2;
}

size_t frame_chip_budget(const openuwb::hrp::rx::DemodConfig& profile,
                         int64_t sfd_end_chip,
                         uint32_t psdu_length)
{
    if (sfd_end_chip < 0)
        return 0;
    const uint64_t neighbourhood =
        static_cast<uint64_t>(psdu_length) + 2u;
    const uint64_t capped_len =
        std::min<uint64_t>(neighbourhood,
                           static_cast<uint64_t>(profile.frame.max_psdu_bytes));
    uint64_t wanted = static_cast<uint64_t>(sfd_end_chip) + 1u;
    wanted += static_cast<uint64_t>(
        payload_chips_needed(static_cast<uint32_t>(capped_len)));
    wanted += static_cast<uint64_t>(kFinalGuardChips);
    const size_t cap = full_frame_chip_budget(profile);
    return static_cast<size_t>(std::min<uint64_t>(
        wanted, static_cast<uint64_t>(cap)));
}

bool correlate_bpm_field(
    const std::complex<float>* rx_raw,
    size_t n,
    const std::complex<float>* fir_taps,
    size_t tap_count,
    int64_t chip_start,
    double samples_per_chip_actual,
    const BpmFieldSpec& spec,
    const int8_t* pn,
    int8_t polarity,
    std::complex<float> rot,
    double cfo_w_rad,
    const DdPllConfig& pll_cfg,
    Metrics2& out,
    BpmCorrelatorWorkspace& workspace,
    Timings* timings,
    bool write_complex,
    const std::complex<float>* frac_cir_bank,
    size_t frac_phase_bins,
    const WorkSampleProvider* provider)
{
    if (!rx_raw || !fir_taps || !pn)
        return false;
    if (polarity != 1 && polarity != -1)
        return false;
    if (!std::isfinite(cfo_w_rad) || !std::isfinite(rot.real()) ||
        !std::isfinite(rot.imag()))
        return false;
    if (tap_count == 0 || tap_count > kMaxTapCount)
        return false;
    if (spec.symbols == 0 || spec.symbols > (static_cast<size_t>(1) << 20))
        return false;
    if (spec.chips_per_burst == 0 || spec.chips_per_symbol == 0 ||
        (spec.chips_per_symbol % 2) != 0)
        return false;
    if (chip_start < 0 || spec.field_start_chip < 0)
        return false;
    if (!std::isfinite(samples_per_chip_actual) ||
        !(samples_per_chip_actual > 0.0))
        return false;
    if (pll_cfg.enable) {
        if (!std::isfinite(pll_cfg.alpha) || !std::isfinite(pll_cfg.beta) ||
            !std::isfinite(pll_cfg.max_freq_step) ||
            !std::isfinite(pll_cfg.min_mag_ratio) || pll_cfg.beta < 0.0f ||
            pll_cfg.max_freq_step < 0.0f || pll_cfg.min_mag_ratio < 0.0f)
            return false;
    }

    const size_t symbols = spec.symbols;
    const size_t cpb = spec.chips_per_burst;
    const size_t cps = spec.chips_per_symbol;
    const size_t half_cps = cps / 2;
    const int64_t field_start = spec.field_start_chip;

    const bool sfo = (frac_cir_bank != nullptr);
    if (sfo) {
        if (frac_phase_bins == 0 || frac_phase_bins > kKhMaxPhaseBins)
            return false;
    } else if (samples_per_chip_actual !=
               static_cast<double>(kSamplesPerChip)) {
        // Non-integer spacing without a phase bank is unsupported.
        return false;
    }

    // The hop is taken from the same chip as the first half template sign, so
    // the +/-1 scan also protects the hop rule from a zero chip.
    if (!pn_stream_is_pm1(pn, symbols * cpb))
        return false;

    const size_t len = template_length(tap_count, kSamplesPerChip, cpb);
    const double w = cfo_w_rad;
    const bool has_cfo = (w != 0.0);
    const bool fast = (cpb == kChipsPerBurst && tap_count == kFusedFastTaps);
    const bool sfo_path = sfo;
    const double spc_d =
        sfo_path ? samples_per_chip_actual
                 : static_cast<double>(kSamplesPerChip);
    const size_t bins = sfo_path ? frac_phase_bins : 0;

    int64_t base0 = 0;
    double base_d = 0.0;
    const int64_t spc_i = static_cast<int64_t>(kSamplesPerChip);
    const int64_t hop_i = static_cast<int64_t>(cpb) * spc_i;
    const int64_t half_i = static_cast<int64_t>(half_cps) * spc_i;
    const int64_t stride_i = static_cast<int64_t>(cps) * spc_i;
    const double stride_d = static_cast<double>(cps) * spc_d;

    if (!sfo_path) {
        if (field_start >
            (std::numeric_limits<int64_t>::max() - chip_start) / spc_i)
            return false;
        const int64_t window0 = chip_start + field_start * spc_i;
        base0 = window0 - static_cast<int64_t>(tap_count) + 1;
        if (base0 < 0)
            return false;
        // Furthest window: known hop 1, BPM half 1.
        const int64_t max_off = hop_i + half_i;
        const uint64_t add =
            static_cast<uint64_t>(symbols - 1) *
                static_cast<uint64_t>(stride_i) +
            static_cast<uint64_t>(max_off) + static_cast<uint64_t>(len) - 1;
        const uint64_t last = static_cast<uint64_t>(base0) + add;
        if (last < static_cast<uint64_t>(base0) ||
            last >= static_cast<uint64_t>(n))
            return false;
        if (provider)
            provider->ensure(static_cast<size_t>(base0), static_cast<size_t>(last) + 1);
        base_d = static_cast<double>(base0);
    } else {
        base_d = static_cast<double>(chip_start) +
                 static_cast<double>(field_start) * spc_d -
                 static_cast<double>(tap_count) + 1.0;
        if (base_d < 0.0 || !std::isfinite(base_d))
            return false;
        const double last_d =
            base_d + static_cast<double>(symbols - 1) * stride_d +
            static_cast<double>(cpb + half_cps) * spc_d;
        if (!std::isfinite(last_d) || last_d > 9.0e15)
            return false;
        int64_t last_int = 0;
        size_t last_bin = 0;
        if (!decompose_frac_position(last_d, bins, last_int, last_bin))
            return false;
        if (last_int < 0)
            return false;
        const uint64_t last =
            static_cast<uint64_t>(last_int) + static_cast<uint64_t>(len) - 1;
        if (last >= static_cast<uint64_t>(n))
            return false;
        if (provider) {
            // The loop adds the hop and half offsets separately. Leave one
            // sample for a possible rounding difference at a phase-bin edge.
            provider->ensure(static_cast<size_t>(base_d),
                             std::min(n, static_cast<size_t>(last) + 2));
        }
    }

    workspace.ensure_known_hop(tap_count, cpb);
    if (sfo_path)
        workspace.ensure_known_hop_sfo(tap_count, bins, cpb);

    using clock = std::chrono::steady_clock;
    clock::time_point t_begin{};
    clock::time_point t_templ{};
    if (timings)
        t_begin = clock::now();

    std::complex<float>* chip_phase = workspace.kh_chip_phase.data();
    std::complex<float>* tpl = workspace.burst_tpl.data();
    if (!sfo_path) {
        build_cfo_tap_ramp(workspace.cir_cfo.data(), fir_taps, tap_count, w,
                             chip_phase, cpb);
        if (fast) {
            build_bpm_half_lut(workspace.lut_lo.data(),
                                 workspace.lut_hi.data(),
                                 workspace.cir_cfo.data(), chip_phase);
        }
    } else {
        for (size_t b = 0; b < bins; ++b) {
            build_cfo_tap_ramp(workspace.kh_h_w.data() + b * tap_count,
                                 frac_cir_bank + b * tap_count, tap_count, w,
                                 chip_phase, cpb);
        }
        if (fast) {
            for (size_t b = 0; b < bins; ++b) {
                std::complex<float>* lo =
                    workspace.kh_lut.data() + b * kKhLutPerBin;
                std::complex<float>* hi =
                    lo + kFusedHalfTemplates * kFusedHalfSpan;
                build_bpm_half_lut(lo, hi,
                                     workspace.kh_h_w.data() + b * tap_count,
                                     chip_phase);
            }
        }
    }
    if (timings)
        t_templ = clock::now();

    // Per-packet constants.
    std::complex<float> hop_phase[2] = {
        std::complex<float>(1.0f, 0.0f), std::complex<float>(1.0f, 0.0f)
    };
    std::complex<float> half_phase(1.0f, 0.0f);
    if (!sfo_path && has_cfo) {
        hop_phase[1] = std::complex<float>(
            static_cast<float>(std::cos(-w * static_cast<double>(hop_i))),
            static_cast<float>(std::sin(-w * static_cast<double>(hop_i))));
        half_phase = std::complex<float>(
            static_cast<float>(std::cos(-w * static_cast<double>(half_i))),
            static_cast<float>(std::sin(-w * static_cast<double>(half_i))));
    }
    const double dphi = -w * static_cast<double>(stride_i);
    const std::complex<double> ramp_step(std::cos(dphi), std::sin(dphi));
    std::complex<double> ramp(1.0, 0.0);
    // Step/half-phase LUTs for `sfo_path` recurrence (re-anchored every
    // kFusedPhaseAnchor symbols so trig runs ~16x less often).
    std::complex<double> sfo_step_lut[3] = {};
    std::complex<double> sfo_half_lut[3] = {};
    if (sfo_path && has_cfo) {
        for (int idx = 0; idx < 3; ++idx) {
            const double ds =
                -w * static_cast<double>(stride_i + idx - 1);
            sfo_step_lut[idx] = std::complex<double>(std::cos(ds), std::sin(ds));
            const double dh =
                -w * static_cast<double>(half_i + idx - 1);
            sfo_half_lut[idx] = std::complex<double>(std::cos(dh), std::sin(dh));
        }
    }
    int64_t prev_sfo_int0 = 0;

    out.reset(symbols, write_complex);

    const bool pll_on = pll_cfg.enable;
    // rot_cur is the per-symbol tracking rotation.  Polarity is applied only
    // to the final real metric, never folded into z0/z1 or the phase detector.
    std::complex<float> rot_cur = rot;
    float pll_freq = 0.0f;
    float pll_theta = 0.0f;
    float mag_ema = 0.0f;
    bool mag_init = false;
    size_t pll_updates = 0;

    for (size_t s = 0; s < symbols; ++s) {
        const int8_t* ps = pn + s * cpb;
        const int hop = (ps[0] < 0) ? 1 : 0;

        int64_t win0 = 0;
        int64_t win1 = 0;
        size_t bin = 0;
        std::complex<float> phase0(1.0f, 0.0f);
        std::complex<float> phase1(1.0f, 0.0f);

        if (!sfo_path) {
            if (has_cfo) {
                if ((s % kFusedPhaseAnchor) == 0) {
                    const double ang =
                        -w * static_cast<double>(
                                 base0 + static_cast<int64_t>(s) * stride_i);
                    ramp = std::complex<double>(std::cos(ang), std::sin(ang));
                }
                // Anchor at win0 + hop*hop_i, i.e. the true half-0 window.
                phase0 = std::complex<float>(static_cast<float>(ramp.real()),
                                             static_cast<float>(ramp.imag())) *
                         hop_phase[hop];
                phase1 = phase0 * half_phase;
                ramp *= ramp_step;
            }
            win0 = base0 + static_cast<int64_t>(s) * stride_i +
                   static_cast<int64_t>(hop) * hop_i;
            win1 = win0 + half_i;
        } else {
            // Half 0 starts at the known-hop offset (hop*cpb chips); half 1 is
            // half_cps chips later.
            const double pos0 =
                base_d + static_cast<double>(s) * stride_d +
                static_cast<double>(hop * cpb) * spc_d;
            int64_t int0 = 0;
            int64_t int1 = 0;
            size_t bin0 = 0;
            size_t bin1 = 0;
            if (!decompose_frac_position(pos0, bins, int0, bin0))
                return false;
            if (!decompose_frac_position(
                    pos0 + static_cast<double>(half_cps) * spc_d,
                    bins, int1, bin1))
                return false;
            win0 = int0;
            win1 = int1;
            bin = bin0;
            (void)bin1;
            if (has_cfo) {
                if ((s % kFusedPhaseAnchor) == 0) {
                    const double ang0 = -w * static_cast<double>(int0);
                    ramp = std::complex<double>(std::cos(ang0), std::sin(ang0));
                } else {
                    const int64_t d0 = int0 - prev_sfo_int0;
                    if (d0 >= stride_i - 1 && d0 <= stride_i + 1) {
                        ramp *= sfo_step_lut[d0 - (stride_i - 1)];
                    } else {
                        const double ang0 = -w * static_cast<double>(int0);
                        ramp = std::complex<double>(std::cos(ang0),
                                                    std::sin(ang0));
                    }
                }
                prev_sfo_int0 = int0;
                phase0 = std::complex<float>(static_cast<float>(ramp.real()),
                                             static_cast<float>(ramp.imag()));
                const int64_t d1 = int1 - int0;
                if (d1 >= half_i - 1 && d1 <= half_i + 1) {
                    const std::complex<double> p1 =
                        ramp * sfo_half_lut[d1 - (half_i - 1)];
                    phase1 = std::complex<float>(static_cast<float>(p1.real()),
                                                 static_cast<float>(p1.imag()));
                } else {
                    const double ang1 = -w * static_cast<double>(int1);
                    phase1 = std::complex<float>(
                        static_cast<float>(std::cos(ang1)),
                        static_cast<float>(std::sin(ang1)));
                }
            }
        }

        if (fast) {
            const float sign_lo = (ps[0] < 0) ? -1.0f : 1.0f;
            const float sign_hi = (ps[4] < 0) ? -1.0f : 1.0f;
            size_t idx_lo = 0;
            size_t idx_hi = 0;
            for (size_t c = 1; c < 4; ++c) {
                if (ps[c] != ps[0])
                    idx_lo |= (static_cast<size_t>(1) << (c - 1));
                if (ps[c + 4] != ps[4])
                    idx_hi |= (static_cast<size_t>(1) << (c - 1));
            }
            const std::complex<float>* lut_lo;
            const std::complex<float>* lut_hi;
            if (sfo_path) {
                lut_lo = workspace.kh_lut.data() + bin * kKhLutPerBin;
                lut_hi = lut_lo + kFusedHalfTemplates * kFusedHalfSpan;
            } else {
                lut_lo = workspace.lut_lo.data();
                lut_hi = workspace.lut_hi.data();
            }
            build_bpm_burst_template(tpl, lut_lo, lut_hi, idx_lo, sign_lo,
                                        idx_hi, sign_hi);
        } else {
            const std::complex<float>* hw =
                sfo_path ? workspace.kh_h_w.data() + bin * tap_count
                         : workspace.cir_cfo.data();
            std::fill(tpl, tpl + len, std::complex<float>(0.0f, 0.0f));
            for (size_t c = 0; c < cpb; ++c) {
                const float sgn = (ps[c] < 0) ? -1.0f : 1.0f;
                accumulate_scaled_complex(
                    tpl + kSamplesPerChip * c, hw, tap_count,
                    sgn * chip_phase[c].real(), sgn * chip_phase[c].imag());
            }
        }

        std::complex<float> m[2];
        if (fast) {
            dot2_shared_fixed52(rx_raw + win0, rx_raw + win1, tpl, m);
        } else {
            dot2_shared_generic(rx_raw + win0, rx_raw + win1, tpl, len, m);
        }
        // Raw complex correlation on the same phase basis as
        // Metrics::complex_value: CFO fusion applied, rot/polarity/PLL not.
        const std::complex<float> v0 = has_cfo ? phase0 * m[0] : m[0];
        const std::complex<float> v1 = has_cfo ? phase1 * m[1] : m[1];
        if (write_complex) {
            out.z0[s] = v0;
            out.z1[s] = v1;
        }

        if (pll_on) {
            // rot_cur is the per-symbol tracked rotation (starts at rot).
            const std::complex<float> r0 = rot_cur * v0;
            const std::complex<float> r1 = rot_cur * v1;
            const float re0 = r0.real();
            const float re1 = r1.real();
            out.m0[s] = (polarity < 0) ? -re0 : re0;
            out.m1[s] = (polarity < 0) ? -re1 : re1;

            const float norm0 = std::norm(r0);
            const float norm1 = std::norm(r1);
            const std::complex<float> z_win =
                (norm0 >= norm1) ? r0 : r1;
            const float mag = std::sqrt(std::norm(z_win));
            if (!std::isfinite(mag)) {
                // Never propagate a non-finite phase error into the loop.
                continue;
            }
            if (!mag_init) {
                mag_ema = mag;
                mag_init = true;
            } else {
                mag_ema += 0.05f * (mag - mag_ema);
            }
            if (!(mag_ema > 0.0f) ||
                mag < pll_cfg.min_mag_ratio * mag_ema)
                continue;
            const float sgn = (z_win.real() >= 0.0f) ? 1.0f : -1.0f;
            const float err = (sgn * z_win.imag()) / (mag + 1e-12f);
            pll_freq += pll_cfg.beta * err;
            pll_freq = std::max(-pll_cfg.max_freq_step,
                                std::min(pll_cfg.max_freq_step, pll_freq));
            const float dtheta = pll_cfg.alpha * err + pll_freq;
            pll_theta -= dtheta;
            rot_cur *= ddpll_rot_neg(dtheta);
            ++pll_updates;
            if ((pll_updates % 64) == 0) {
                const float rmag = std::sqrt(std::norm(rot_cur));
                if (rmag > 0.0f && std::isfinite(rmag))
                    rot_cur /= rmag;
            }
        } else {
            // PLL disabled: rot_cur == rot, and the arithmetic matches the
            // 4-candidate signed_value expression exactly.
            const float re0 = rot.real() * v0.real() -
                              rot.imag() * v0.imag();
            const float re1 = rot.real() * v1.real() -
                              rot.imag() * v1.imag();
            out.m0[s] = (polarity < 0) ? -re0 : re0;
            out.m1[s] = (polarity < 0) ? -re1 : re1;
        }
    }

    out.pll_freq_rad = pll_freq;
    out.pll_theta = pll_theta;
    out.pll_updates = pll_updates;

    if (timings) {
        const clock::time_point t_end = clock::now();
        timings->template_update_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(t_templ -
                                                                 t_begin)
                .count());
        timings->correlate_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(t_end -
                                                                 t_templ)
                .count());
    }
    return true;
}

bool payload_window_bounds(size_t n,
                           size_t tap_count,
                           int64_t chip_start,
                           size_t samples_per_chip,
                           int64_t payload_start,
                           size_t symbols,
                           int64_t& base0,
                           size_t& len)
{
    if (tap_count == 0 || tap_count > kMaxTapCount)
        return false;
    if (samples_per_chip != kSamplesPerChip)
        return false;
    if (chip_start < 0 || payload_start < 0 || symbols == 0)
        return false;
    if (symbols > (static_cast<size_t>(1) << 20))
        return false;
    const int64_t spc = static_cast<int64_t>(samples_per_chip);
    if (payload_start >
        (std::numeric_limits<int64_t>::max() - chip_start) / spc)
        return false;
    const int64_t window0 = chip_start + payload_start * spc;
    base0 = window0 - static_cast<int64_t>(tap_count) + 1;
    if (base0 < 0)
        return false;
    len = template_length(tap_count, samples_per_chip, kChipsPerBurst);
    int64_t max_candidate_offset = 0;
    for (size_t p = 0; p < kCandidateCount; ++p) {
        if (static_cast<int64_t>(kCandidateChipOffset[p]) > max_candidate_offset)
            max_candidate_offset =
                static_cast<int64_t>(kCandidateChipOffset[p]);
    }
    const int64_t last_start_chip =
        static_cast<int64_t>(symbols - 1) *
            static_cast<int64_t>(kChipsPerSymbol) +
        max_candidate_offset;
    const uint64_t add = static_cast<uint64_t>(last_start_chip) *
                             static_cast<uint64_t>(spc) +
                         static_cast<uint64_t>(len) - 1;
    const uint64_t last = static_cast<uint64_t>(base0) + add;
    if (last < static_cast<uint64_t>(base0) || last >= static_cast<uint64_t>(n))
        return false;
    return true;
}

} // namespace openuwb::hrp::rx
