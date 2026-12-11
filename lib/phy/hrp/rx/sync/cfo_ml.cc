// SPDX-License-Identifier: GPL-3.0-or-later
//
// Complex-domain ML CFO estimator + large-SFO orchestration.
//
// This translation unit implements the two entry points declared in
// lib/phy/hrp/rx/sync/cfo_estimator.h:
//   * estimate_cfo_from_symbols_ml() - zero-unwrap periodogram frequency
//     estimator over an evenly spaced complex symbol sequence.
//   * estimate_cfo_ml()              - two-step SFO bootstrap / drift-gated
//     sampling / coherence-guard orchestration around the estimator.
//
// Design notes (see docs/OpenCode执行方案_CFO估计架构重构_2026-11-24.md §2.2/§2.3):
//   * No phase unwrapping: the ML periodogram is immune to ±π jumps.
//   * Zero heap allocation on the normal path: fixed-size FFT and Newton
//     buffers live on the stack. The sampling, magnitude and long-window
//     fallback buffers are reused from DemodWorkspace.
//   * No I/O, logging or timing here; the pipeline owns instrumentation.

#include "cfo_estimator.h"
#include <openuwb/phy/hrp/rx/demod_scratch.h>
#include <openuwb/support/simd_config.h>

#if UWB_SIMD_HAVE_AVX2
#include <immintrin.h>
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace openuwb::hrp::rx {
namespace {

constexpr double kPi = 3.14159265358979323846264338327950288;
constexpr double kTwoPi = 2.0 * kPi;

// Smallest power of two >= v (v == 0 -> 1).  Local to avoid pulling in the dsp
// header's helper (and its exception-throwing fft).
size_t next_pow2_size(size_t v)
{
    size_t p = 1;
    while (p < v)
        p <<= 1;
    return p;
}

// In-place, allocation-free radix-2 forward FFT (e^{-j2πkn/N} convention).
// Mirrors openuwb::dsp::fft_radix2 but reports failure instead of throwing and
// never allocates.  Returns false when `a` is null or `n` is not a power of two.
bool fft_radix2_inplace(std::complex<double>* a, size_t n)
{
    if (a == nullptr || n == 0 || (n & (n - 1)) != 0)
        return false;

    // Decimation-in-time bit-reversal permutation.
    for (size_t i = 1, j = 0; i < n; ++i) {
        size_t bit = n >> 1;
        for (; j & bit; bit >>= 1)
            j ^= bit;
        j ^= bit;
        if (i < j)
            std::swap(a[i], a[j]);
    }

    // Iterative butterflies.  Angles use double-precision cos/sin.
    for (size_t len = 2; len <= n; len <<= 1) {
        const double ang = -kTwoPi / static_cast<double>(len);
        const std::complex<double> wlen(std::cos(ang), std::sin(ang));
        const size_t half = len >> 1;
        for (size_t i = 0; i < n; i += len) {
            std::complex<double> w(1.0, 0.0);
            for (size_t j = 0; j < half; ++j) {
                const std::complex<double> u = a[i + j];
                const std::complex<double> v = a[i + j + half] * w;
                a[i + j] = u + v;
                a[i + j + half] = u - v;
                w *= wlen;
            }
        }
    }
    return true;
}

constexpr size_t kMaxCoarseFft = 2048;
constexpr size_t kMaxSymbols = kMaxCoarseFft / 4;

struct CoarseFftTables {
    std::array<uint16_t, kMaxCoarseFft> bitrev{};
    // Each stage of half-width h occupies [h - 1, 2*h - 1).
    std::array<float, kMaxCoarseFft - 1> re{};
    std::array<float, kMaxCoarseFft - 1> im{};

    CoarseFftTables()
    {
        for (size_t i = 1; i < bitrev.size(); ++i) {
            bitrev[i] = static_cast<uint16_t>(
                (bitrev[i / 2] / 2) | ((i & 1) * (kMaxCoarseFft / 2)));
        }
        for (size_t half = 4; half < kMaxCoarseFft; half *= 2) {
            for (size_t j = 0; j < half; ++j) {
                const double angle = -kPi * static_cast<double>(j) /
                                     static_cast<double>(half);
                re[half - 1 + j] = static_cast<float>(std::cos(angle));
                im[half - 1 + j] = static_cast<float>(std::sin(angle));
            }
        }
    }
};

void fft_coarse(float* re, float* im, size_t n, const CoarseFftTables& tables)
{
    // The first two radix-2 stages use only the factors 1 and -j.
    for (size_t i = 0; i < n; i += 4) {
        const float ar = re[i] + re[i + 1], ai = im[i] + im[i + 1];
        const float br = re[i] - re[i + 1], bi = im[i] - im[i + 1];
        const float cr = re[i + 2] + re[i + 3], ci = im[i + 2] + im[i + 3];
        const float dr = re[i + 2] - re[i + 3], di = im[i + 2] - im[i + 3];
        re[i] = ar + cr;
        im[i] = ai + ci;
        re[i + 1] = br + di;
        im[i + 1] = bi - dr;
        re[i + 2] = ar - cr;
        im[i + 2] = ai - ci;
        re[i + 3] = br - di;
        im[i + 3] = bi + dr;
    }

#if UWB_SIMD_HAVE_AVX2
    const __m128 wr4 = _mm_loadu_ps(tables.re.data() + 3);
    const __m128 wi4 = _mm_loadu_ps(tables.im.data() + 3);
    for (size_t i = 0; i < n; i += 8) {
        const __m128 ur = _mm_load_ps(re + i);
        const __m128 ui = _mm_load_ps(im + i);
        const __m128 xr = _mm_load_ps(re + i + 4);
        const __m128 xi = _mm_load_ps(im + i + 4);
        const __m128 vr = _mm_fmsub_ps(xr, wr4, _mm_mul_ps(xi, wi4));
        const __m128 vi = _mm_fmadd_ps(xr, wi4, _mm_mul_ps(xi, wr4));
        _mm_store_ps(re + i, _mm_add_ps(ur, vr));
        _mm_store_ps(im + i, _mm_add_ps(ui, vi));
        _mm_store_ps(re + i + 4, _mm_sub_ps(ur, vr));
        _mm_store_ps(im + i + 4, _mm_sub_ps(ui, vi));
    }
    constexpr size_t first_half = 8;
#else
    constexpr size_t first_half = 4;
#endif
    for (size_t half = first_half; half < n; half *= 2) {
        const float* wr = tables.re.data() + half - 1;
        const float* wi = tables.im.data() + half - 1;
        for (size_t i = 0; i < n; i += 2 * half) {
#if UWB_SIMD_HAVE_AVX2
            for (size_t j = i, k = 0; k < half; j += 8, k += 8) {
                const __m256 ur = _mm256_load_ps(re + j);
                const __m256 ui = _mm256_load_ps(im + j);
                const __m256 xr = _mm256_load_ps(re + j + half);
                const __m256 xi = _mm256_load_ps(im + j + half);
                const __m256 wre = _mm256_loadu_ps(wr + k);
                const __m256 wim = _mm256_loadu_ps(wi + k);
                const __m256 vr = _mm256_fmsub_ps(xr, wre, _mm256_mul_ps(xi, wim));
                const __m256 vi = _mm256_fmadd_ps(xr, wim, _mm256_mul_ps(xi, wre));
                _mm256_store_ps(re + j, _mm256_add_ps(ur, vr));
                _mm256_store_ps(im + j, _mm256_add_ps(ui, vi));
                _mm256_store_ps(re + j + half, _mm256_sub_ps(ur, vr));
                _mm256_store_ps(im + j + half, _mm256_sub_ps(ui, vi));
            }
#else
            for (size_t j = i, k = 0; k < half; ++j, ++k) {
                const float xr = re[j + half];
                const float xi = im[j + half];
                const float vr = xr * wr[k] - xi * wi[k];
                const float vi = xr * wi[k] + xi * wr[k];
                re[j + half] = re[j] - vr;
                im[j + half] = im[j] - vi;
                re[j] += vr;
                im[j] += vi;
            }
#endif
        }
    }
}

#if UWB_SIMD_HAVE_AVX2
double sum_lanes(__m256d v)
{
    const __m128d pair = _mm_add_pd(_mm256_castpd256_pd128(v),
                                    _mm256_extractf128_pd(v, 1));
    return _mm_cvtsd_f64(_mm_add_sd(pair, _mm_unpackhi_pd(pair, pair)));
}

size_t eval_spectrum_simd(const double* zr, const double* zi, size_t count,
                          double omega, double u0,
                          std::complex<double>& s0, std::complex<double>& s1,
                          std::complex<double>& s2)
{
    const double angle = -omega;
    const std::complex<double> step(std::cos(angle), std::sin(angle));
    const auto step2 = step * step;
    const auto step3 = step2 * step;
    const __m256d lane_re = _mm256_set_pd(step3.real(), step2.real(), step.real(), 1.0);
    const __m256d lane_im = _mm256_set_pd(step3.imag(), step2.imag(), step.imag(), 0.0);
    const __m256d d4r = _mm256_set1_pd(std::cos(4.0 * angle));
    const __m256d d4i = _mm256_set1_pd(std::sin(4.0 * angle));
    const __m256d incr = _mm256_set1_pd(4.0);
    __m256d u = _mm256_add_pd(_mm256_set1_pd(u0), _mm256_set_pd(3, 2, 1, 0));
    __m256d s0r = _mm256_setzero_pd(), s0i = _mm256_setzero_pd();
    __m256d s1r = _mm256_setzero_pd(), s1i = _mm256_setzero_pd();
    __m256d s2r = _mm256_setzero_pd(), s2i = _mm256_setzero_pd();

    const size_t grouped = count & ~size_t{3};
    for (size_t k = 0; k < grouped;) {
        const double phase = angle * (u0 + static_cast<double>(k));
        const __m256d ar = _mm256_set1_pd(std::cos(phase));
        const __m256d ai = _mm256_set1_pd(std::sin(phase));
        __m256d pr = _mm256_fmsub_pd(ar, lane_re, _mm256_mul_pd(ai, lane_im));
        __m256d pi = _mm256_fmadd_pd(ar, lane_im, _mm256_mul_pd(ai, lane_re));
        const size_t end = std::min(grouped, k + 64);
        for (; k < end; k += 4) {
            const __m256d xr = _mm256_load_pd(zr + k);
            const __m256d xi = _mm256_load_pd(zi + k);
            const __m256d r = _mm256_fmsub_pd(xr, pr, _mm256_mul_pd(xi, pi));
            const __m256d i = _mm256_fmadd_pd(xr, pi, _mm256_mul_pd(xi, pr));
            const __m256d u2 = _mm256_mul_pd(u, u);
            s0r = _mm256_add_pd(s0r, r);
            s0i = _mm256_add_pd(s0i, i);
            s1r = _mm256_fmadd_pd(u, r, s1r);
            s1i = _mm256_fmadd_pd(u, i, s1i);
            s2r = _mm256_fmadd_pd(u2, r, s2r);
            s2i = _mm256_fmadd_pd(u2, i, s2i);
            const __m256d next_re = _mm256_fmsub_pd(pr, d4r, _mm256_mul_pd(pi, d4i));
            pi = _mm256_fmadd_pd(pr, d4i, _mm256_mul_pd(pi, d4r));
            pr = next_re;
            u = _mm256_add_pd(u, incr);
        }
    }
    s0 = {sum_lanes(s0r), sum_lanes(s0i)};
    s1 = {sum_lanes(s1r), sum_lanes(s1i)};
    s2 = {sum_lanes(s2r), sum_lanes(s2i)};
    return grouped;
}
#endif

// Map an FFT bin index onto the angular frequency in [-π, π) (rad/symbol).
double bin_angular_freq(size_t k, size_t nfft)
{
    const double f = kTwoPi * static_cast<double>(k) / static_cast<double>(nfft);
    return (k >= nfft / 2) ? (f - kTwoPi) : f;
}

// Wrap an angle to [-π, π).
double wrap_angle(double w)
{
    while (w >= kPi)
        w -= kTwoPi;
    while (w < -kPi)
        w += kTwoPi;
    return w;
}

} // namespace

// ---------------------------------------------------------------------------
// estimate_cfo_from_symbols_ml
// ---------------------------------------------------------------------------
// `z[k]` are complex SYNC correlations sampled at a uniform symbol period.
// Returns the maximum-likelihood single-tone frequency via:
//   1. Huber/median soft clipping (burst-interference robustness, no angle ops)
//   2. zero-padded radix-2 FFT global coarse search (no ±2π ambiguity)
//   3. Newton-Raphson refinement of the periodogram objective with backtracking
// ---------------------------------------------------------------------------
bool estimate_cfo_from_symbols_ml(const std::complex<float>* z,
                                  size_t count,
                                  double symbol_period_samples,
                                  double sample_rate_hz,
                                  double max_abs_cfo_hz,
                                  double huber_median_scale,
                                  DemodWorkspace& workspace,
                                  CfoMlResult& out)
{
    out = CfoMlResult{};

    // ---- defensive validation -------------------------------------------
    if (z == nullptr || count < 8)
        return false;
    if (!(symbol_period_samples > 0.0) || !std::isfinite(symbol_period_samples))
        return false;
    if (!(sample_rate_hz > 0.0) || !std::isfinite(sample_rate_hz))
        return false;
    for (size_t k = 0; k < count; ++k) {
        if (!std::isfinite(z[k].real()) || !std::isfinite(z[k].imag()))
            return false;
    }

    // ---- Step 1: Huber / median soft clipping ---------------------------
    // Squared magnitudes go into the workspace buffer purely to compute the
    // median (saving `count` sqrt calls); the per-element clip scale is
    // re-derived from |z[k]|^2 below so only clipped outliers take sqrt().
    auto& mags = workspace.cfo_mag_buf;
    mags.resize(count); // reserved to 512; grows only for >512 symbols
    for (size_t k = 0; k < count; ++k)
        mags[k] = std::norm(z[k]);

    const size_t mid = count / 2;
    std::nth_element(mags.begin(), mags.begin() + mid, mags.end());
    double med = std::sqrt(static_cast<double>(mags[mid]));
    if (!(med > 1e-12)) {
        // Degenerate median (mostly-zero sequence): fall back to the mean.
        double sum = 0.0;
        for (size_t k = 0; k < count; ++k)
            sum += std::sqrt(static_cast<double>(mags[k]));
        med = sum / static_cast<double>(count);
        if (!(med > 0.0))
            return false; // all-zero / all-non-positive magnitude input
    }

    const bool do_clip = (huber_median_scale > 0.0) && std::isfinite(huber_median_scale);
    const double clip = do_clip ? huber_median_scale * med : 0.0;
    const double clip_sq = clip * clip;

    // `nth_element` permuted the magnitude buffer, so the per-element clip
    // scale is rebuilt once here and reused to form the clipped sequence.
    double sum_mag = 0.0;
    for (size_t k = 0; k < count; ++k) {
        const double n2 = static_cast<double>(std::norm(z[k]));
        double scale = 1.0;
        if (do_clip && n2 > clip_sq) {
            const double m = std::sqrt(n2);
            if (m > 0.0) {
                scale = clip / m;
                sum_mag += clip;
            }
        } else if (n2 > 0.0) {
            sum_mag += std::sqrt(n2);
        }
        mags[k] = static_cast<float>(scale);
    }
    if (!(sum_mag > 0.0))
        return false;

    // Soft-clipped complex symbol using the cached scale.
    auto make_zt = [&](size_t k) -> std::complex<double> {
        const double scale = static_cast<double>(mags[k]);
        return std::complex<double>(static_cast<double>(z[k].real()) * scale,
                                    static_cast<double>(z[k].imag()) * scale);
    };

    // ---- Step 2: zero-padded radix-2 FFT coarse search ------------------
    // 4x zero padding keeps every true peak inside the bin grid while scaling
    // the FFT with the window: 256 points for a 64-SYMBOL coarse window
    // (~4x cheaper), 1024 for the 192-232 SYMBOL full preamble.
    const size_t nfft = next_pow2_size(std::max<size_t>(256, 4 * count));
    auto& buf = workspace.cfo_fft_buf;
    alignas(32) double zt_re[kMaxSymbols], zt_im[kMaxSymbols];
    alignas(32) float fft_re[kMaxCoarseFft], fft_im[kMaxCoarseFft];
    const bool short_window = nfft <= kMaxCoarseFft;
    // Bound every butterfly intermediate by the sum of input magnitudes.
    bool use_float_fft = short_window &&
                         sum_mag < static_cast<double>(std::numeric_limits<float>::max()) / 2;
    if (short_window) {
        for (size_t k = 0; k < count; ++k) {
            const auto zt = make_zt(k);
            zt_re[k] = zt.real();
            zt_im[k] = zt.imag();
        }
    }

    // Legitimate search band in rad/symbol.
    double max_w = kPi;
    if (max_abs_cfo_hz > 0.0) {
        const double mw = kTwoPi * max_abs_cfo_hz * symbol_period_samples /
                          sample_rate_hz;
        if (std::isfinite(mw) && mw < kPi)
            max_w = std::max(0.0, mw);
    }

    size_t k_best = 0;
    double best_pow = -1.0;
    const auto find_best = [&](auto power) {
        k_best = 0;
        best_pow = -1.0;
        double runner_up = -1.0;
        for (size_t k = 0; k < nfft; ++k) {
            if (std::abs(bin_angular_freq(k, nfft)) > max_w)
                continue;
            const double p = power(k);
            if (p > best_pow) {
                runner_up = best_pow;
                best_pow = p;
                k_best = k;
            } else {
                runner_up = std::max(runner_up, p);
            }
        }
        return runner_up;
    };

    if (use_float_fft) {
        static const CoarseFftTables tables;
        const size_t stride = kMaxCoarseFft / nfft;
        for (size_t i = 0; i < nfft; ++i) {
            const size_t k = tables.bitrev[i * stride];
            fft_re[i] = k < count ? static_cast<float>(zt_re[k]) : 0.0f;
            fft_im[i] = k < count ? static_cast<float>(zt_im[k]) : 0.0f;
        }
        fft_coarse(fft_re, fft_im, nfft, tables);
        const double runner_up = find_best([&](size_t k) {
            const double r = fft_re[k];
            const double i = fft_im[k];
            return r * r + i * i;
        });
        // Resolve nearly tied bins with the original double-precision search.
        use_float_fft = best_pow - runner_up >
                        32 * std::numeric_limits<float>::epsilon() * best_pow;
    }
    if (!use_float_fft) {
        buf.resize(nfft);
        for (size_t k = 0; k < count; ++k)
            buf[k] = short_window ? std::complex<double>(zt_re[k], zt_im[k]) : make_zt(k);
        std::fill(buf.begin() + count, buf.end(), std::complex<double>{});
        if (!fft_radix2_inplace(buf.data(), nfft))
            return false;
        find_best([&](size_t k) { return std::norm(buf[k]); });
    }
    // Bin 0 is always in the search band.

    // Three-point parabolic interpolation on log-magnitudes (cyclic neighbours).
    const size_t mask = nfft - 1; // nfft is a power of two
    const size_t km1 = (k_best + nfft - 1) & mask;
    const size_t kp1 = (k_best + 1) & mask;
    const auto log_mag = [&](size_t k) {
        const auto bin = use_float_fft
            ? std::complex<double>(fft_re[k], fft_im[k]) : buf[k];
        return std::log(std::abs(bin) + 1e-300);
    };
    const double a = log_mag(km1);
    const double b = log_mag(k_best);
    const double c = log_mag(kp1);
    const double denom = a - 2.0 * b + c;
    double delta = 0.0;
    if (std::abs(denom) > 1e-300)
        delta = 0.5 * (a - c) / denom;
    if (!(delta > -0.5)) // also rejects NaN
        delta = -0.5;
    if (delta > 0.5)
        delta = 0.5;

    double w = wrap_angle(bin_angular_freq(k_best, nfft) +
                          delta * kTwoPi / static_cast<double>(nfft));

    if (!short_window) {
        for (size_t k = 0; k < count; ++k)
            buf[k] = make_zt(k);
    }

    // ---- Step 3: Newton-Raphson periodogram refinement ------------------
    // Zero-centred index for conditioning; phase origin is the window centre.
    const double u0 = -0.5 * static_cast<double>(count - 1);
    auto eval_spectrum = [&](double omega, std::complex<double>& s0,
                             std::complex<double>& s1,
                             std::complex<double>& s2) {
        size_t k = 0;
        s0 = s1 = s2 = {};
#if UWB_SIMD_HAVE_AVX2
        if (short_window)
            k = eval_spectrum_simd(zt_re, zt_im, count, omega, u0, s0, s1, s2);
#endif
        if (k == count)
            return;

        const std::complex<double> step(std::cos(-omega), std::sin(-omega));
        const double ph_arg = -omega * (u0 + static_cast<double>(k));
        std::complex<double> ph(std::cos(ph_arg), std::sin(ph_arg));
        for (const size_t begin = k; k < count; ++k) {
            if (k != begin && (k & 31u) == 0) {
                const double phase = -omega * (u0 + static_cast<double>(k));
                ph = std::complex<double>(std::cos(phase), std::sin(phase));
            }
            const double uk = u0 + static_cast<double>(k);
            const auto zt = short_window ? std::complex<double>(zt_re[k], zt_im[k]) : buf[k];
            const std::complex<double> v = zt * ph;
            s0 += v;
            s1 += uk * v;
            s2 += (uk * uk) * v;
            ph *= step;
        }
    };

    // Newton-Raphson with backtracking.  The spectrum triple is evaluated once
    // before the loop and then carried forward from each accepted trial, so a
    // converged estimate never pays for an extra full-sequence evaluation.
    std::complex<double> s0, s1, s2;
    eval_spectrum(w, s0, s1, s2);
    double J = std::norm(s0);
    const double max_step = kPi / static_cast<double>(count);
    for (int iter = 0; iter < 5; ++iter) {
        const double J1 = 2.0 * std::imag(std::conj(s0) * s1);
        const double J2 = 2.0 * (std::norm(s1) - std::real(std::conj(s0) * s2));
        if (!(J2 < -1e-18))
            break; // not concave / flat: keep the current estimate

        double step = -J1 / J2;
        if (!std::isfinite(step))
            break;
        if (step > max_step)
            step = max_step;
        if (step < -max_step)
            step = -max_step;

        // Backtracking line search: accept only a step that does not lower J.
        std::complex<double> t0, t1, t2;
        double accepted = 0.0;
        bool have_step = false;
        for (int bt = 0; bt < 3; ++bt) {
            if (!(std::abs(step) > 1e-14))
                break;
            eval_spectrum(w + step, t0, t1, t2);
            if (std::norm(t0) >= J) {
                accepted = step;
                have_step = true;
                break;
            }
            step *= 0.5;
        }
        if (!have_step)
            break;
        w += accepted;
        s0 = t0;
        s1 = t1;
        s2 = t2;
        J = std::norm(s0);
        if (std::abs(accepted) < 1e-8)
            break; // converged
    }

    // `s0..s2` already describe the final `w` (initial eval or last accepted
    // trial), so the metrics below need no extra evaluation.
    const double s0_abs = std::abs(s0);
    const double cfo_hz = w * sample_rate_hz / (kTwoPi * symbol_period_samples);

    if (!std::isfinite(cfo_hz) || !std::isfinite(s0_abs))
        return false;

    out.ok = true;
    out.cfo_hz = cfo_hz;
    out.effective_period = symbol_period_samples;
    out.coherence = s0_abs / (sum_mag + 1e-12); // [0, 1] by construction
    out.center_phase_rad = std::arg(s0);
    out.symbols_used = count;
    out.used_fractional_grid = false;
    out.used_coherence_fallback = false;
    return true;
}

// ---------------------------------------------------------------------------
// estimate_cfo_ml
// ---------------------------------------------------------------------------
// Two-step large-SFO orchestration (§2.3 flowchart):
//   * pick the effective symbol period P_eff from an optional Stage-2 CFO hint
//     (coupled SFO), or bootstrap it from a centred coarse window,
//   * sample the whole preamble on a drift-gated integer/fractional grid,
//   * in decoupled SFO mode, fall back to the coarse result when the full
//     window's coherence collapses (misleading period_hint).
// ---------------------------------------------------------------------------
bool estimate_cfo_ml(const std::complex<float>* rx,
                     size_t n,
                     const openuwb::hrp::rx::DemodConfig& profile,
                     const std::vector<std::complex<float>>& template_wf,
                     const CfoMlConfig& cfg,
                     DemodWorkspace& workspace,
                     CfoMlResult& out,
                     const WorkSampleProvider* provider)
{
    out = CfoMlResult{};

    if (rx == nullptr || cfg.symbol_end <= cfg.symbol_begin)
        return false;
    const size_t total = cfg.symbol_end - cfg.symbol_begin;
    if (total < 8)
        return false;
    if (!(cfg.nominal_period > 0.0) || !std::isfinite(cfg.nominal_period))
        return false;
    if (!(cfg.sample_rate_hz > 0.0) || !std::isfinite(cfg.sample_rate_hz))
        return false;

    const double nominal = cfg.nominal_period;
    double p_eff = nominal;
    CfoMlResult coarse_res; // ok=false unless Step 1 actually ran and succeeded

    const bool hint_path = cfg.has_cfo_hint && cfg.sfo_from_cfo &&
                           cfg.carrier_freq_hz > 0.0;

    if (hint_path) {
        // Coupled SFO: the Stage-2 CFO already pins the true sample period.
        const double denom = 1.0 + cfg.cfo_hint_hz / cfg.carrier_freq_hz;
        if (std::isfinite(denom) && denom > 1e-9)
            p_eff = nominal / denom;
    } else {
        // ---- Step 1: centred coarse window ------------------------------
        size_t W = std::min(cfg.coarse_window_symbols, total);
        if (W < 8)
            W = total; // total >= 8 guaranteed above

        // Decoupled extreme SFO: shrink the window so it still stays inside the
        // pulse main lobe over its whole span.
        if (!cfg.sfo_from_cfo && cfg.period_hint > 0.0) {
            const double diff = std::abs(cfg.period_hint - nominal);
            if (diff > 1e-6) {
                const double raw = std::floor(1.5 / diff);
                size_t wd = (raw >= static_cast<double>(W))
                                ? W
                                : static_cast<size_t>(raw);
                if (wd < 16)
                    wd = std::min<size_t>(16, W);
                W = wd;
            }
        }

        const size_t c_begin = cfg.symbol_begin + (total - W) / 2;
        const size_t c_end = c_begin + W;

        workspace.cfo_coarse_z.resize(W); // reserved 128; coarse W <= 64 normally
        size_t first_coarse = 0;
        size_t used_c = sample_sync_symbols_simd(
            rx, n, profile, template_wf, cfg.origin_sample, c_begin, c_end,
            nominal, /*use_fractional_interp=*/false, workspace,
            workspace.cfo_coarse_z.data(), &first_coarse, provider);
        if (used_c > W)
            used_c = W; // defensive clamp (sampler must never over-report)

        if (used_c >= 8) {
            estimate_cfo_from_symbols_ml(
                workspace.cfo_coarse_z.data(), used_c, nominal,
                cfg.sample_rate_hz, cfg.max_abs_cfo_hz, cfg.huber_median_scale,
                workspace, coarse_res);
        }

        if (cfg.sfo_from_cfo && cfg.carrier_freq_hz > 0.0 && coarse_res.ok) {
            const double denom = 1.0 + coarse_res.cfo_hz / cfg.carrier_freq_hz;
            if (std::isfinite(denom) && denom > 1e-9)
                p_eff = nominal / denom;
        } else if (cfg.period_hint > 0.0 &&
                   std::abs(cfg.period_hint - nominal) <= 500e-6 * nominal) {
            p_eff = cfg.period_hint;
        } else {
            p_eff = nominal;
        }
    }

    if (!std::isfinite(p_eff) || !(p_eff > 0.0))
        p_eff = nominal;

    // ---- drift gate: integer fast path vs fractional (4-lag Catmull-Rom) --
    const double delta_max =
        0.5 * static_cast<double>(total - 1) * std::abs(p_eff - nominal);
    const bool use_frac = delta_max >= cfg.frac_drift_threshold_samples;

    // ---- Step 2: full-window sampling + ML estimate ---------------------
    // When the coarse window already covers the whole requested range and the
    // integer grid is valid there is nothing to gain from resampling: the
    // coarse ML estimate *is* the full-window estimate.  This is the normal
    // Stage-2 path (single 64-SYMBOL centred window).
    if (coarse_res.ok && total <= cfg.coarse_window_symbols && !use_frac) {
        out = coarse_res;
        out.effective_period = nominal;
        out.used_fractional_grid = false;
        out.used_coherence_fallback = false;
        return out.ok;
    }

    workspace.cfo_sym_z.resize(total); // reserved 512
    size_t first_full = 0;
    size_t used = sample_sync_symbols_simd(
        rx, n, profile, template_wf, cfg.origin_sample, cfg.symbol_begin,
        cfg.symbol_end, p_eff, use_frac, workspace, workspace.cfo_sym_z.data(),
        &first_full, provider);
    if (used > total)
        used = total; // never read past the reserved window

    CfoMlResult full_res;
    if (used >= 8) {
        estimate_cfo_from_symbols_ml(
            workspace.cfo_sym_z.data(), used, p_eff, cfg.sample_rate_hz,
            cfg.max_abs_cfo_hz, cfg.huber_median_scale, workspace, full_res);
    }

    // ---- Coherence guard (decoupled mode only) --------------------------
    // If the full-length estimate is unavailable or its coherence collapses
    // relative to the centred coarse window, the period_hint was misleading:
    // return the nominal-period coarse result instead.
    if (!cfg.sfo_from_cfo && coarse_res.ok &&
        (!full_res.ok || full_res.coherence < 0.70 * coarse_res.coherence)) {
        out = coarse_res;
        out.used_coherence_fallback = true;
        // The fallback was sampled on the nominal integer grid, so report the
        // period that was actually used rather than p_eff.
        out.effective_period = nominal;
        out.used_fractional_grid = false;
        return out.ok;
    }

    if (!full_res.ok)
        return false;

    out = full_res;
    out.used_fractional_grid = use_frac;
    out.effective_period = p_eff;
    return out.ok;
}

} // namespace openuwb::hrp::rx
