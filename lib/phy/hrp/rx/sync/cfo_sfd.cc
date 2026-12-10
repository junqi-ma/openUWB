// SPDX-License-Identifier: GPL-3.0-or-later
//
// Out-of-line definitions for the HRP CFO/SFD stages.  The declarations stay in
// the public headers (demod_cfo.h / demod_sfd.h / rx_cfo_opt.h /
// rx_phase_sfo.h); this translation unit hosts the CFO fit, the derotation
// kernels' batch entry points, the SFD refinement stage and the phase/SFO
// helpers.
#include "cfo_estimator.h"
#include "sfd_locator.h"
#include <openuwb/support/simd_config.h>

#if UWB_SIMD_HAVE_AVX2
#include <immintrin.h>
#endif
#include "sfd_locator.h"

#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <numeric>

namespace openuwb::hrp::rx {

bool fit_cfo(const std::complex<float>* rx,
             size_t /*n*/,
             const openuwb::hrp::rx::DemodConfig& profile,
             const TimingResult& /*timing*/, // peaks now via workspace (Stage B4)
             CfoResult& out,
             DemodWorkspace& workspace)
{
    out = CfoResult{};
    const std::vector<int64_t>& ps = workspace.peaks;
    const std::vector<std::complex<float>>& pc = workspace.peak_corr;
    const size_t np = ps.size();
    if (np < 4)
        return false;

    // Match MATLAB compensateCarrierOffset: discard up to the first 24 SYNC
    // correlation phases, but retain at least 32 for the least-squares fit.
    // For shorter preambles, keep all available peaks rather than failing.
    const size_t min_fit = std::max<size_t>(2, profile.cfo.min_fit_repetitions);
    const size_t available_to_skip = np > min_fit ? np - min_fit : 0;
    const size_t skip =
        std::min(profile.cfo.skip_initial_repetitions, available_to_skip);
    const size_t nfit = np - skip;
    if (nfit < 2)
        return false;
    out.skipped_peaks = skip;
    out.fit_first_peak_sample = ps[skip];
    out.fit_last_peak_sample = ps[np - 1];

    // Gather per-peak carrier phases from the SYNC matched-filter values (the
    // noise-averaged correlation phase, NOT the raw rx[peak] sample).  Falls
    // back to the raw sample if the timing stage did not populate peak_corr.
    const auto cfo_fit_begin = std::chrono::steady_clock::now();
    const bool have_corr = pc.size() >= np;
    workspace.metric.resize(nfit);
    for (size_t k = 0; k < nfit; ++k) {
        const size_t idx = skip + k;
        workspace.metric[k] =
            have_corr ? std::arg(pc[idx])
                      : std::arg(rx[ps[idx]]);
    }
    // Unwrap: adjacent SYNC phases must stay within ±π.  When Locked
    // bridges a multi-symbol interference gap, estimate the per-sample phase
    // slope from adjacent 1-symbol pairs so multi-symbol gaps unwrap cleanly.
    double unwrap_slope_rad_per_sample = 0.0;
    {
        auto collect_adj = [&](double max_dt, double& mean_dt) -> std::complex<double> {
            std::complex<double> s(0.0, 0.0);
            double dt_sum = 0.0;
            size_t cnt = 0;
            for (size_t k = 1; k < nfit; ++k) {
                const size_t idx0 = skip + k - 1;
                const size_t idx1 = skip + k;
                const double dt = static_cast<double>(
                    ps[idx1] - ps[idx0]);
                if (dt > 0.0 && dt <= max_dt) {
                    if (have_corr) {
                        const std::complex<double> c0(pc[idx0]);
                        const std::complex<double> c1(pc[idx1]);
                        s += c1 * std::conj(c0);
                    } else {
                        const double dphi = static_cast<double>(workspace.metric[k] - workspace.metric[k - 1]);
                        s += std::complex<double>(std::cos(dphi), std::sin(dphi));
                    }
                    dt_sum += dt;
                    ++cnt;
                }
            }
            mean_dt = (cnt > 0) ? (dt_sum / static_cast<double>(cnt)) : 0.0;
            return s;
        };
        double mean_dt = 0.0;
        std::complex<double> adj_sum = collect_adj(
            1.5 * static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol), mean_dt);
        if (std::norm(adj_sum) > 1e-24) {
            unwrap_slope_rad_per_sample =
                std::arg(adj_sum) / static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol);
        } else {
            // A dense 4-SYMBOL-group train (the fold path's shadow CFO grid,
            // or the legacy 64-anchor train) has adjacent 4P pairs: the 20P
            // average is alias-free to +/-122.8 kHz and needs no search.
            double min_gap = std::numeric_limits<double>::infinity();
            for (size_t k = 1; k < nfit; ++k)
                min_gap = std::min(
                    min_gap, static_cast<double>(ps[skip + k] -
                                                 ps[skip + k - 1]));
            if (min_gap <= 4.5 * static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol)) {
                adj_sum = collect_adj(
                    20.0 * static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol),
                    mean_dt);
                if (std::norm(adj_sum) > 1e-24 && mean_dt > 0.0)
                    unwrap_slope_rad_per_sample =
                        std::arg(adj_sum) / mean_dt;
            } else {
            // Sparse train (the fold path reports up to 16 super-anchors over
            // the full preamble).  There is no 1-symbol pair to unwrap from.
            // Every anchor sits on a 4-SYMBOL group boundary, so the phase
            // train has a hard alias at +/-fs/(4*P) ~= +/-122.8 kHz; the mixed
            // 16/20-symbol gaps shape the peak but do not remove that alias.
            // A timing-side CFO hint is not reliable under the real capture's
            // phase noise, so run a small periodogram over the unambiguous
            // +/-120 kHz range (the Stage-2 spec is +/-40 kHz): the true slope
            // aligns all 16 anchor phasors, an alias does not.  The final OLS
            // below then refines the chosen branch.
            constexpr double kCoarseStepHz = 1000.0;
            constexpr double kFineStepHz = 50.0;
            std::array<double, 512> raw_phase{};
            std::array<std::complex<double>, 512> anchor{};
            std::array<int, 512> group_pos{};
            if (nfit <= raw_phase.size()) {
                const double group_samples =
                    4.0 * static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol);
                for (size_t k = 0; k < nfit; ++k) {
                    const double ph =
                        static_cast<double>(workspace.metric[k]);
                    raw_phase[k] = ph;
                    anchor[k] = std::polar(1.0, ph);
                    const double dt = static_cast<double>(
                        ps[skip + k] -
                        ps[skip]);
                    group_pos[k] = static_cast<int>(
                        std::llround(dt / group_samples));
                }
                // The unambiguous range is set by the GCD of the anchor gaps:
                // a uniform 16-symbol train (4-group gaps) repeats every
                // fs/(4*4P) ~= 61 kHz, while the fold path's mixed 4/5-group
                // (16/20-symbol) gaps push the first alias to fs/(4P) ~=
                // 245.7 kHz.  Search only +/- half that spacing.
                int gap_gcd = 0;
                for (size_t k = 1; k < nfit; ++k)
                    gap_gcd = std::gcd(gap_gcd,
                                       group_pos[k] - group_pos[k - 1]);
                if (gap_gcd <= 0)
                    gap_gcd = 1;
                const double max_cfo_hz = std::min(
                    120000.0,
                    profile.sample_rate /
                        (2.0 * static_cast<double>(gap_gcd) * group_samples));
                // |sum_k e^{j(phi_k - u*g_k)}| maximised over the CFO grid.
                // g_k counts 4-SYMBOL groups, so one complex multiply per
                // group step evaluates the whole train; no per-(k,f)
                // transcendental is needed.
                auto coherence = [&](double f_hz) -> double {
                    const double u = 2.0 * M_PI * f_hz * group_samples /
                                     profile.sample_rate;
                    const std::complex<double> w = std::polar(1.0, -u);
                    std::complex<double> rot(1.0, 0.0);
                    std::complex<double> acc(0.0, 0.0);
                    int cur = 0;
                    for (size_t k = 0; k < nfit; ++k) {
                        while (cur < group_pos[k]) {
                            rot *= w;
                            ++cur;
                        }
                        acc += anchor[k] * rot;
                    }
                    return std::abs(acc);
                };
                double best_f = 0.0;
                double best_coh = -1.0;
                for (double f = -max_cfo_hz; f <= max_cfo_hz;
                     f += kCoarseStepHz) {
                    const double c = coherence(f);
                    if (c > best_coh) {
                        best_coh = c;
                        best_f = f;
                    }
                }
                const double f_lo = std::max(-max_cfo_hz,
                                             best_f - kCoarseStepHz);
                const double f_hi = std::min(max_cfo_hz,
                                             best_f + kCoarseStepHz);
                for (double f = f_lo; f <= f_hi; f += kFineStepHz) {
                    const double c = coherence(f);
                    if (c > best_coh) {
                        best_coh = c;
                        best_f = f;
                    }
                }
                unwrap_slope_rad_per_sample =
                    2.0 * M_PI * best_f / profile.sample_rate;
            }
            }
        }
    }
    for (size_t k = 1; k < nfit; ++k) {
        const size_t idx0 = skip + k - 1;
        const size_t idx1 = skip + k;
        const double dt = static_cast<double>(
            ps[idx1] - ps[idx0]);
        const float pred = workspace.metric[k - 1] +
                           static_cast<float>(unwrap_slope_rad_per_sample * dt);
        while (workspace.metric[k] - pred > (float)M_PI)
            workspace.metric[k] -= 2.0f * (float)M_PI;
        while (workspace.metric[k] - pred < -(float)M_PI)
            workspace.metric[k] += 2.0f * (float)M_PI;
    }

    // Linear fit of phase vs RELATIVE time (the slope is offset-invariant, so
    // subtracting t0 only improves conditioning).
    const double t0 = (double)ps[skip] / profile.sample_rate;
    detail::LinearFit fit;
    for (size_t k = 0; k < nfit; ++k) {
        const size_t idx = skip + k;
        const double t =
            (double)ps[idx] / profile.sample_rate - t0;
        const double ph = (double)workspace.metric[k];
        fit.add(t, ph);
    }
    const double denom = fit.determinant();
    if (std::abs(denom) < 1e-30)
        return false;
    const double slope = fit.slope(denom);
    out.cfo_hz = slope / (2.0 * M_PI);
    out.peaks_used = nfit;
    out.ok = true;
    out.fit_us = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - cfo_fit_begin).count());
    return true;
}

void derotate_cfo_range(const std::complex<float>* rx,
                        size_t n,
                        const openuwb::hrp::rx::DemodConfig& profile,
                        double cfo_hz,
                        size_t lo,
                        size_t hi,
                        DemodWorkspace& workspace,
                        uint64_t& rotate_us,
                        uint32_t& rotation_kernel)
{
    const auto cfo_rotate_begin = std::chrono::steady_clock::now();
    if (workspace.derotated.size() < n)
        workspace.derotated.resize(n);
    hi = std::min(hi, n);
    const double w = 2.0 * M_PI * cfo_hz / profile.sample_rate;
    if (lo < hi) {
        if (cfo_hz == 0.0) {
            std::memcpy(workspace.derotated.data() + lo,
                        rx + lo,
                        (hi - lo) * sizeof(std::complex<float>));
        } else {
            derotate_range_block(workspace.derotated.data(), rx, n, lo, hi, w);
        }
    }
    rotation_kernel = 1;
    rotate_us = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - cfo_rotate_begin).count());
}

bool estimate_and_derotate_cfo(const std::complex<float>* rx,
               size_t n,
               const openuwb::hrp::rx::DemodConfig& profile,
               const TimingResult& timing,
               CfoResult& out,
               DemodWorkspace& workspace)
{
    if (!fit_cfo(rx, n, profile, timing, out, workspace))
        return false;
    uint32_t rk = 0;
    derotate_cfo_range(rx, n, profile, out.cfo_hz, 0, n, workspace, out.rotate_us, rk);
    out.rotation_kernel = rk;
    return true;
}

} // namespace openuwb::hrp::rx

namespace openuwb::hrp::rx {

namespace detail {

void build_cfo_table(std::array<std::complex<float>, kCfoDerotateBlock>& table,
                     double w)
{
    const float step4_r = static_cast<float>(std::cos(-4.0 * w));
    const float step4_i = static_cast<float>(std::sin(-4.0 * w));
    for (std::size_t c = 0; c < kCfoChainCount; ++c) {
        std::size_t k = c;
        while (k < kCfoDerotateBlock) {
            const double phase = -w * static_cast<double>(k);
            float cr = static_cast<float>(std::cos(phase));
            float ci = static_cast<float>(std::sin(phase));
            const std::size_t kend =
                std::min(kCfoDerotateBlock,
                         k + kCfoChainCount * kCfoTableReanchorHops);
            for (; k < kend; k += kCfoChainCount) {
                table[k] = std::complex<float>(cr, ci);
                const float nr = cr * step4_r - ci * step4_i;
                const float ni = cr * step4_i + ci * step4_r;
                cr = nr;
                ci = ni;
            }
        }
    }
}

void derotate_block_anchored(std::complex<float>* dst,
                             const std::complex<float>* src,
                             const std::complex<float>* table,
                             std::size_t len,
                             float ar,
                             float ai)
{
    std::size_t k = 0;
#if UWB_SIMD_HAVE_AVX2
    // Complex multiply, interleaved [re, im, re, im, ...] lanes:
    //   permute(x, 0xB1) swaps re/im, addsub(a, b) = (a_even - b_even,
    //   a_odd + b_odd), which yields re = xr*yr - xi*yi, im = xi*yr + xr*yi.
    //   Unrolled 2x (8 complex/iter); uses addsub+mul (not FMA) to stay
    //   bit-identical with the -ffp-contract=off scalar tail.
    const __m256 are = _mm256_set1_ps(ar);
    const __m256 aim = _mm256_set1_ps(ai);
    for (; k + 8 <= len; k += 8) {
        const __m256 t0 =
            _mm256_loadu_ps(reinterpret_cast<const float*>(table + k));
        const __m256 t1 =
            _mm256_loadu_ps(reinterpret_cast<const float*>(table + k + 4));
        const __m256 a0 = _mm256_addsub_ps(
            _mm256_mul_ps(t0, are),
            _mm256_mul_ps(_mm256_permute_ps(t0, 0xB1), aim));
        const __m256 a1 = _mm256_addsub_ps(
            _mm256_mul_ps(t1, are),
            _mm256_mul_ps(_mm256_permute_ps(t1, 0xB1), aim));
        const __m256 s0 =
            _mm256_loadu_ps(reinterpret_cast<const float*>(src + k));
        const __m256 s1 =
            _mm256_loadu_ps(reinterpret_cast<const float*>(src + k + 4));
        const __m256 r0 = _mm256_addsub_ps(
            _mm256_mul_ps(s0, _mm256_moveldup_ps(a0)),
            _mm256_mul_ps(_mm256_permute_ps(s0, 0xB1),
                          _mm256_movehdup_ps(a0)));
        const __m256 r1 = _mm256_addsub_ps(
            _mm256_mul_ps(s1, _mm256_moveldup_ps(a1)),
            _mm256_mul_ps(_mm256_permute_ps(s1, 0xB1),
                          _mm256_movehdup_ps(a1)));
        _mm256_storeu_ps(reinterpret_cast<float*>(dst + k), r0);
        _mm256_storeu_ps(reinterpret_cast<float*>(dst + k + 4), r1);
    }
    for (; k + 4 <= len; k += 4) {
        const __m256 t =
            _mm256_loadu_ps(reinterpret_cast<const float*>(table + k));
        const __m256 a = _mm256_addsub_ps(
            _mm256_mul_ps(t, are),
            _mm256_mul_ps(_mm256_permute_ps(t, 0xB1), aim));
        const __m256 s =
            _mm256_loadu_ps(reinterpret_cast<const float*>(src + k));
        const __m256 r = _mm256_addsub_ps(
            _mm256_mul_ps(s, _mm256_moveldup_ps(a)),
            _mm256_mul_ps(_mm256_permute_ps(s, 0xB1), _mm256_movehdup_ps(a)));
        _mm256_storeu_ps(reinterpret_cast<float*>(dst + k), r);
    }
#endif
    for (; k < len; ++k) {
        const std::complex<float> t = table[k];
        const float tr = t.real();
        const float ti = t.imag();
        const float yr = tr * ar - ti * ai;
        const float yi = ti * ar + tr * ai;
        const float sr = src[k].real();
        const float si = src[k].imag();
        dst[k] = std::complex<float>(sr * yr - si * yi, si * yr + sr * yi);
    }
}

} // namespace detail

void derotate_range_block(std::complex<float>* dst,
                          const std::complex<float>* src,
                          std::size_t n,
                          std::size_t lo,
                          std::size_t hi,
                          double w)
{
    if (n == 0 || src == nullptr || dst == nullptr)
        return;
    hi = std::min(hi, n);
    if (lo >= hi)
        return;

    std::array<std::complex<float>, kCfoDerotateBlock> table;
    detail::build_cfo_table(table, w);

    const std::size_t b_start = (lo / kCfoDerotateBlock) * kCfoDerotateBlock;
    for (std::size_t b0 = b_start; b0 < hi; b0 += kCfoDerotateBlock) {
        const std::size_t k_start = (b0 < lo) ? (lo - b0) : 0;
        const std::size_t k_end =
            std::min(hi - b0, std::min(kCfoDerotateBlock, n - b0));
        if (k_start >= k_end)
            continue;
        const std::size_t len = k_end - k_start;

        // Exact double block anchor; b0 == 0 gives (1, 0) and the fold below is
        // then bit-exactly the identity, matching the legacy "no second pass
        // for the first block" behaviour.
        const double phase = -w * static_cast<double>(b0);
        const float ar = static_cast<float>(std::cos(phase));
        const float ai = static_cast<float>(std::sin(phase));

        detail::derotate_block_anchored(dst + b0 + k_start,
                                        src + b0 + k_start,
                                        table.data() + k_start,
                                        len,
                                        ar,
                                        ai);
    }
}

void derotate_block(std::vector<std::complex<float>>& dst,
                    const std::complex<float>* src,
                    std::size_t n,
                    double w)
{
    dst.resize(n);
    derotate_range_block(dst.data(), src, n, 0, n, w);
}


} // namespace openuwb::hrp::rx
