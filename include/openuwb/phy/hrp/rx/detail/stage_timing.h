// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <openuwb/phy/hrp/common/sync_kernels.h>
#include <openuwb/phy/hrp/rx/demod_config.h>
#include <openuwb/phy/hrp/rx/demod_result.h>
#include <openuwb/phy/hrp/rx/demod_scratch.h>
#include <openuwb/support/simd_config.h>
#if UWB_SIMD_HAVE_AVX2
#include <immintrin.h>
#endif
namespace openuwb::hrp::rx {
class SyncMatchedFilter {
public:
    SyncMatchedFilter(const std::complex<float>* dense,
                      size_t length,
                      const float* real_taps_dup,
                      const SparseCirTemplate* sparse,
                      bool complex_dot = true,
                      const ShapedSparseTemplate* shaped = nullptr)
        : dense_(dense),
          length_(length),
          real_(real_taps_dup),
          sparse_(sparse && sparse->code_energy > 0.0f ? sparse : nullptr),
          complex_dot_(complex_dot),
          shaped_(shaped && shaped->valid ? shaped : nullptr)
    {
    }

    std::complex<float> dot(const std::complex<float>* rx) const
    {
        if (shaped_)
            return shaped_ternary_dot_single(rx, *shaped_);
        if (sparse_)
            return sparse_ternary_dot_single(rx, *sparse_);
        if (real_)
            return real_template_dot_single(rx, real_, length_);
        if (complex_dot_)
            return conjugate_dot(rx, dense_, length_);
        return openuwb::dsp::conjugate_dot_scalar(rx, dense_, length_);
    }

    // Visit consecutive lags in increasing order. The caller guarantees
    // length + lag_count - 1 valid samples. The visitor receives a relative
    // lag, its complex correlation and whether it came from a batched path.
    template <typename Visit>
    void for_each_lag(const std::complex<float>* rx, size_t lag_count, Visit visit) const
    {
        if (shaped_) {
            shaped_visit_lags(rx, lag_count, *shaped_, visit);
            return;
        }
        if (sparse_) {
            size_t lag = 0;
#if UWB_SIMD_HAVE_AVX512
            if (use_avx512(openuwb::support::simd::KernelGroup::Sync))
                lag = visit_batches<32>(
                    rx, lag_count, lag, visit,
                    [&](const auto* in, auto* out) {
                        openuwb::dsp::avx512::sparse_ternary_dot_32lag(
                            in, sparse_->pos_off, sparse_->pos_count,
                            sparse_->neg_off, sparse_->neg_count, out);
                    });
#endif
#if UWB_SIMD_HAVE_AVX2
            lag = visit_batches<16>(
                rx, lag_count, lag, visit,
                [&](const auto* in, auto* out) {
                    sparse_ternary_dot_16lag(in, *sparse_, out);
                });
            lag = visit_batches<8>(
                rx, lag_count, lag, visit,
                [&](const auto* in, auto* out) {
                    sparse_ternary_dot_8lag(in, *sparse_, out);
                });
            lag = visit_batches<4>(
                rx, lag_count, lag, visit,
                [&](const auto* in, auto* out) {
                    sparse_ternary_dot_4lag(in, *sparse_, out);
                });
#endif
            for (; lag < lag_count; ++lag)
                visit(lag, sparse_ternary_dot_single(rx + lag, *sparse_), false);
        } else if (real_) {
            size_t lag = visit_batches<8>(
                rx, lag_count, 0, visit,
                [&](const auto* in, auto* out) {
                    real_template_dot_8lag(in, real_, length_, out);
                });
            lag = visit_batches<4>(
                rx, lag_count, lag, visit,
                [&](const auto* in, auto* out) {
                    real_template_dot_4lag(in, real_, length_, out);
                });
            for (; lag < lag_count; ++lag)
                visit(lag, real_template_dot_single(rx + lag, real_, length_),
                      false);
        } else {
            for (size_t lag = 0; lag < lag_count; ++lag)
                visit(lag, dot(rx + lag), false);
        }
    }

    size_t length() const { return length_; }

private:
    template <size_t BatchWidth, typename Visit, typename Batch>
    static size_t visit_batches(const std::complex<float>* rx, size_t lag_count,
                                size_t lag, Visit& visit, Batch batch)
    {
        if (lag > lag_count)
            return lag;
        for (; lag + BatchWidth <= lag_count; lag += BatchWidth) {
            std::complex<float> acc[BatchWidth];
            batch(rx + lag, acc);
            for (size_t m = 0; m < BatchWidth; ++m)
                visit(lag + m, acc[m], true);
        }
        return lag;
    }

    const std::complex<float>* dense_;
    size_t length_;
    const float* real_;
    const SparseCirTemplate* sparse_;
    bool complex_dot_;
    const ShapedSparseTemplate* shaped_;
};

struct MatchedFilterPeak {
    size_t lag = 0;
    float metric = -1.0f;
    std::complex<float> corr{};
};

// Initial power comes from the caller so each search keeps its reduction.
// Optional metrics use relative lag indices, like the returned peak.
//
// A division-free cross-multiply variant was measured on this host and was
// ~18% SLOWER than the simple per-lag division: divss has ~4-cycle throughput
// and the extra near-tie branches cost more than they save.  Keep the original
// float division; it is also the bit-exact reference for timing_metric.
MatchedFilterPeak scan_normalized_sync(const SyncMatchedFilter& filter,
                                       const std::complex<float>* rx,
                                       size_t lag_count,
                                       float power,
                                       float template_energy,
                                       float* metrics = nullptr);

MatchedFilterPeak scan_raw_sync(const SyncMatchedFilter& filter,
                                const std::complex<float>* rx,
                                size_t lag_count,
                                float* powers);

// Compare peak/background power without division. An empty or all-zero window
// cannot produce a valid peak.
inline bool raw_par_passes(double peak, double background_sum,
                           size_t background_count, double threshold)
{
    return background_count != 0 && peak > 0.0f && std::isfinite(peak) &&
           peak * static_cast<double>(background_count) >=
               threshold * background_sum;
}

inline bool raw_lag_par_passes(const float* powers,
                               size_t count,
                               const MatchedFilterPeak& peak,
                               size_t guard,
                               size_t min_background,
                               double threshold,
                               bool three_samples = false)
{
    const size_t radius = three_samples ? 1 : 0;
    if (count <= 2 * radius || peak.lag < radius || peak.lag >= count - radius)
        return false;
    const auto cluster_power = [&](size_t lag) {
        double power = powers[lag];
        if (three_samples)
            power += static_cast<double>(powers[lag - 1]) + powers[lag + 1];
        return power;
    };
    double sum = 0.0;
    size_t samples = 0;
    for (size_t lag = radius; lag < count - radius; ++lag) {
        // No part of a background window may overlap the peak guard.
        if (lag + guard + radius < peak.lag || lag > peak.lag + guard + radius) {
            sum += cluster_power(lag);
            ++samples;
        }
    }
    return samples >= min_background &&
           raw_par_passes(three_samples ? cluster_power(peak.lag) : peak.metric,
                          sum, samples, threshold);
}

} // namespace openuwb::hrp::rx

// SPDX-License-Identifier: GPL-3.0-or-later
#include <openuwb/support/linear_fit.h>
#include <openuwb/dsp/sliding_energy.h>

#include <cstring>

namespace openuwb::hrp::rx {
// ---------------------------------------------------------------------------
// R1 implementations: Stage 1 (timing), Stage 2 (CFO), Stage 3 (SFD refine).
// Coordinates are 0-based positions within the input window. The complete
// packet entry point converts external absolute seeds and rebases results.  The template `template_wf` is the 1016-sample L2-normalized
// SYNC waveform.
// ---------------------------------------------------------------------------

// Windowed |x|^2 with eight independent accumulators.  A single-accumulator
// float reduction cannot be vectorised without -ffast-math, and the power
// turned out to be HALF the cost of the single-point stage (measured 2x faster
// with eight accumulators).  The summation order differs from a plain scalar
// loop, but this value only normalises a correlation metric.
inline float window_power_8acc(const std::complex<float>* x, size_t count)
{
    const float* f = reinterpret_cast<const float*>(x);
    const size_t m = 2 * count;
    float a0 = 0.f, a1 = 0.f, a2 = 0.f, a3 = 0.f;
    float a4 = 0.f, a5 = 0.f, a6 = 0.f, a7 = 0.f;
    size_t i = 0;
    const size_t bulk = m & ~size_t{7};
    for (; i < bulk; i += 8) {
        a0 += f[i + 0] * f[i + 0];
        a1 += f[i + 1] * f[i + 1];
        a2 += f[i + 2] * f[i + 2];
        a3 += f[i + 3] * f[i + 3];
        a4 += f[i + 4] * f[i + 4];
        a5 += f[i + 5] * f[i + 5];
        a6 += f[i + 6] * f[i + 6];
        a7 += f[i + 7] * f[i + 7];
    }
    float s = ((a0 + a1) + (a2 + a3)) + ((a4 + a5) + (a6 + a7));
    for (; i < m; ++i)
        s += f[i] * f[i];
    return s;
}

namespace detail {

using openuwb::support::LinearFit;
using openuwb::dsp::normalized_correlation_power;
using openuwb::dsp::sample_power_sum;
using openuwb::dsp::conjugate_dot_scalar;

inline std::complex<float> timing_conjugate_dot(const std::complex<float>* input,
                                                const std::complex<float>* taps,
                                                size_t count)
{
    return openuwb::dsp::conjugate_dot(input, taps, count);
}

inline const SparseCirTemplate* prepare_sparse_sync_template(
    const openuwb::hrp::rx::DemodConfig& profile, size_t length, DemodScratch& scratch)
{
    if (!profile.timing.sparse || length != 2 * openuwb::hrp::kHrpChipsPerSymbol)
        return nullptr;
    if (scratch.cached_seq.code_index != profile.frame.code_index ||
        scratch.cached_seq.pcode.empty())
        scratch.cached_seq.update(profile.frame.code_index, profile.frame.sfd_mode.c_str());
    const auto& code = scratch.cached_seq.pcode;
    ensure_sparse_cir_template(code.data(), code.size(), scratch.cir_template);
    return scratch.cir_template.code_energy > 0.0f ? &scratch.cir_template : nullptr;
}

    // Cheap content probe for the shaped-template cache: eight evenly spaced
    // samples instead of an FNV over all 1016.  The cache key also includes the
    // buffer pointer and length, so a real waveform change is caught by any of
    // the three; this only exists to skip the full rehash when Stage 1/2/3
    // sample the same template buffer.
    inline uint64_t
    template_sample_probe(const std::vector<std::complex<float>>& wf)
    {
        const size_t n = wf.size();
        if (n == 0)
            return 0;
        const size_t idx[8] = { 0, n / 8, n / 4, (3 * n) / 8,
                                n / 2, (5 * n) / 8, (3 * n) / 4, n - 1 };
        uint64_t h = 1469598103934665603ULL;
        for (size_t i = 0; i < 8; ++i) {
            const float parts[2] = { wf[idx[i]].real(), wf[idx[i]].imag() };
            uint32_t bits[2];
            std::memcpy(bits, parts, sizeof(bits));
            h = (h ^ static_cast<uint64_t>(bits[0])) * 1099511628211ULL;
            h = (h ^ static_cast<uint64_t>(bits[1])) * 1099511628211ULL;
        }
        return h;
    }

    // Shared shaped-template cache for Stage 1 (timing) and the CFO sampler.
    // `ensure_shaped_sparse_template()` re-hashes the whole 1016-sample
    // SYNC waveform on every call; the (8-point probe, pointer, length, code
    // key) identity is enough to detect a content change and lets both stages
    // reuse the SAME cached ShapedSparseTemplate within one packet.
    inline const ShapedSparseTemplate*
    ensure_shaped_sparse_template_cached(
        const std::vector<std::complex<float>>& template_wf,
        size_t len,
        const SparseCirTemplate& code,
        DemodScratch& scratch)
    {
        const uint64_t probe = template_sample_probe(template_wf);
        const bool cache_hit =
            scratch.shaped_sync_template.valid &&
            scratch.cfo_template_ptr ==
                static_cast<const void*>(template_wf.data()) &&
            scratch.cfo_template_len == template_wf.size() &&
            scratch.cfo_template_probe == probe &&
            scratch.cfo_template_code_key == code.key;
        if (cache_hit)
            return &scratch.shaped_sync_template;
        const auto* shaped = ensure_shaped_sparse_template(
            template_wf.data(), len, code, scratch.shaped_sync_template);
        if (shaped) {
            scratch.cfo_template_ptr = template_wf.data();
            scratch.cfo_template_len = template_wf.size();
            scratch.cfo_template_probe = probe;
            scratch.cfo_template_code_key = code.key;
        }
        return shaped;
    }

// Full-rate normalized matched filter over [roi_start, roi_end).  Fills
// metric[j] for j in [roi_start, roi_end-L), with
//   metric[j] = |<rx, tmpl>|^2 / (winpow[j] * Et + eps)
// Returns the argmax position and its metric.
size_t
normalized_mf(const std::complex<float>* rx,
              size_t n,
              size_t roi_start,
              size_t roi_end,
              const std::complex<float>* tmpl,
              size_t L,
              float tmpl_energy,
              std::vector<float>& metric, // caller-owned, >= n
              float* best_metric = nullptr);

// ---------------------------------------------------------------------------
// K-symbol periodic-fold acquisition (low-SNR fallback).
//
// Why this exists
// ---------------
// The HRP preamble is N verbatim copies of ONE 1016-sample SYNC symbol, so the
// single-symbol normalized correlation at -4..-8 dB in-band SNR has a per-SYNC
// expectation of only ~0.1-0.2.  `radar_verification_threshold` (0.25) then
// rejects almost every SYNC and acquisition fails even though the preamble is
// plainly present (measured on the 256-SYNC fixture: all 256 peaks are > 0.08
// with PAR 232..253, but only 11-24 of 256 clear 0.25).
//
// Coherently folding K symbol periods before correlating buys 10*log10(K) of
// SNR (+18 dB at K=64).  Measured at -14 dB in-band: the folded metric is
// 0.532 (min) / 0.560 (median), while the maximum over 200 pure-noise fold
// positions is 0.0107 -- roughly 50x of margin, hence the 0.05 gate.
//
// The fold is PERIODIC, and so is the preamble: 256 verbatim copies of one
// SYNC symbol carry no information that distinguishes SYNC #0 from SYNC #7, so
// the folded metric is exactly P-periodic in the lag.  Folding over the SEARCH
// WINDOW (fold_len = (w1-w0) + L, not one period) still matters -- it keeps the
// fold and the correlation on the same absolute grid and lets the window be
// searched at all -- but it does NOT by itself recover an absolute position:
// every symbol start in the window scores the same.  The only absolute
// reference available before the SFD is the seed, so the reported position is
// the strongest lag within +/-P/2 of it.  The reference prototype measured the
// same limit (docs/performance/data_low_snr_lock_20261117/fold_timing.json,
// "coarse offset sweep": the total error stays inside +/-508 samples = half a
// SYMBOL period and slips by whole periods beyond that).
// ---------------------------------------------------------------------------
inline constexpr size_t kFoldMaxSymbols = 64;
inline constexpr size_t kFoldMinSymbols = 16;
inline constexpr float kFoldThreshold = 0.05f;
inline constexpr size_t kFoldAnchorGroupSymbols = 4;
inline constexpr int64_t kFoldAnchorRefine = 8;
// fold_anchor_fit() keeps `groups` as the TOTAL number of 4-SYMBOL groups
// available in the preamble, but only measures at most this many of them.  The
// sampled groups are spread uniformly over [0, groups-1] INCLUDING both
// endpoints -- never just the first 16 groups -- so for the 256-SYMBOL
// preamble (64 groups) the 16 anchors still span the full 252-symbol baseline.
// measured_period / the intercept therefore keep the same time baseline (and
// the same integer-grid snap) as the old 64-group fit, while both refold/
// correlation passes drop to a quarter of the work.
//
// Consequence for Stage-2 fit_cfo(): 16 anchors over 64 groups are 16/20 SYMBOLS
// apart, so the sparse-anchor phase train is only unambiguous for
// |CFO| < fs / (2 * 16.8 * openuwb::hrp::kHrpSamplesPerSymbol) ~= 29.3 kHz (the 20-symbol
// fallback bounds the interval, not the phase wrap).  Fold packets that leave
// `fold_phase_per_symbol` at zero therefore need a correct CFO hint -- fit_cfo()
// already prefers that hint as the unwrap slope -- for larger offsets.  For
// <= 16 groups (the 64-repetition default) every group is still measured.
inline constexpr size_t kFoldAnchorMaxGroups = 16;

struct FoldAcquireResult {
    bool ok = false;
    int64_t start = -1;          // absolute SYMBOL START of the packet
    float metric = 0.0f;         // folded normalized correlation at `start`
    std::complex<float> corr{ 0.0f, 0.0f };
    size_t symbols_folded = 0;
    size_t window_lags = 0;
};

struct FoldPhaseProbe {
    const std::complex<float>* samples = nullptr;
    size_t count = 0;
    std::complex<float> corr{};
    float ea = 0.0f; // energy of [0, count)
    float eb = 0.0f; // energy of [sym, sym + count)

    double phase() const { return std::arg(corr); }

    bool coherent() const
    {
        if (count == 0)
            return false;
        // Complex white noise has mean normalized squared correlation 1/count.
        return std::norm(corr) > (12.0f / static_cast<float>(count)) * ea * eb;
    }
};

// A one-symbol lag has a wider unambiguous CFO range than the sparse anchors.
// Integrate in the body of the preamble to avoid the uncertain leading edge.
//
// The two energies overlap by count - sym samples, so only the non-overlapping
// head/tail need to be summed: eb = ea - head + tail.  That removes a second
// full-window scan (~130k samples) without changing the gate.  The 128-symbol
// cap is kept: 64 symbols measurably hurt the -14 dB fold acquisition.
FoldPhaseProbe probe_fold_phase(const std::complex<float>* rx,
                                size_t n,
                                int64_t centre,
                                size_t repetitions);

#if UWB_SIMD_HAVE_AVX2
inline void fold_accumulate_rotated_avx2(std::complex<float>* dst,
                                         const std::complex<float>* src,
                                         size_t count, float c, float s)
{
    // (re,im) * (c,s):  real = re*c - im*s, imag = im*c + re*s.
    // addsub(a,b) subtracts on even lanes and adds on odd lanes, which is
    // exactly the complex multiply; dst += product keeps the scalar order.
    const __m256 vc = _mm256_set1_ps(c);
    const __m256 vs = _mm256_set1_ps(s);
    size_t j = 0;
    const size_t limit = count & ~size_t(3);
    for (; j < limit; j += 4) {
        const __m256 v =
            _mm256_loadu_ps(reinterpret_cast<const float*>(src + j));
        const __m256 sw = _mm256_permute_ps(v, 0xB1);
        const __m256 rot = _mm256_addsub_ps(_mm256_mul_ps(v, vc),
                                            _mm256_mul_ps(sw, vs));
        const __m256 d =
            _mm256_loadu_ps(reinterpret_cast<const float*>(dst + j));
        _mm256_storeu_ps(reinterpret_cast<float*>(dst + j),
                         _mm256_add_ps(d, rot));
    }
    for (; j < count; ++j) {
        const auto v = src[j];
        dst[j] += std::complex<float>(c * v.real() - s * v.imag(),
                                      s * v.real() + c * v.imag());
    }
}
#endif

inline void fold_accumulate(std::complex<float>* dst,
                            const std::complex<float>* src,
                            size_t count,
                            double phase)
{
    if (phase == 0.0) {
        vector_accumulate_complex(dst, src, count);
        return;
    }
    const float c = static_cast<float>(std::cos(phase));
    const float s = static_cast<float>(std::sin(phase));
#if UWB_SIMD_HAVE_AVX2
    if (count >= 4 && has_avx2_fma()) {
        fold_accumulate_rotated_avx2(dst, src, count, c, s);
        return;
    }
#endif
    for (size_t j = 0; j < count; ++j) {
        const auto v = src[j];
        dst[j] += std::complex<float>(c * v.real() - s * v.imag(),
                                      s * v.real() + c * v.imag());
    }
}

// Fold `[w0, w1]` (a window of legal SYMBOL START positions) by up to
// `max_symbols` periods and return the strongest normalized correlation lag
// within +/-P/2 of `centre`.  Degrades K when the buffer cannot hold
// `max_symbols` periods from `w0`, and refuses below kFoldMinSymbols (the gate
// is not safe without the fold gain).
FoldAcquireResult fold_acquire(const std::complex<float>* rx,
                               size_t n,
                               int64_t centre,
                               int64_t w0_in,
                               int64_t w1_in,
                               const std::complex<float>* tmpl,
                               size_t L,
                               float Et,
                               const RealSyncTemplate& real_tmpl,
                               size_t max_symbols,
                               size_t preamble_repetitions,
                               float threshold,
                               double phase_per_symbol = 0.0,
                               const SparseCirTemplate* sparse_tmpl = nullptr,
                               std::vector<std::complex<float>>* fold_buf = nullptr,
                               const ShapedSparseTemplate* shaped_tmpl = nullptr,
                               std::vector<float>* lag_metrics_buf = nullptr);

// Absolute-symbol disambiguation for the fold path.
//
// The preamble is 256 VERBATIM copies of one SYNC symbol, so the fold metric is
// exactly P-periodic: `fold.start` is only the grid phase nearest the seed.  The
// one non-periodic feature available before the SFD is the preamble's leading
// edge: immediately before the true start there is noise (every acquisition
// window carries a pre-guard), while every other candidate has a SYNC before it.
// Scan the candidate grid from EARLY to LATE and take the first slot whose
// single-SYMBOL metric clears a noise/signal threshold.
//
// `cand_metric` is caller-owned scratch (DemodScratch::timing_fold_cand_metrics)
// so a warm packet allocates nothing; the candidate count is 2*radius/P + 5.
struct FoldLeadingEdge {
    int64_t start = -1;   // leading-edge SYMBOL START (fold.start on no crossing)
    float max_here = 0.0f; // strongest single-SYMBOL metric on the candidate grid
    bool crossed = false;  // a candidate cleared the leading-edge threshold
};

FoldLeadingEdge disambiguate_fold_leading_edge(
    const std::complex<float>* rx,
    size_t n,
    const SyncMatchedFilter& filter,
    size_t L,
    float Et,
    const FoldAcquireResult& fold,
    int64_t radius,
    std::vector<float>& cand_metric);

// Interval local probe: coherently fold `fold_symbols` SYNC periods starting at
// `probe`, then correlate over ONE symbol period and report the best absolute
// SYMBOL start (`probe + peak.lag`).
//
// Unlike fold_acquire(), which collapses the WHOLE search window into one
// period and is therefore limited to +/-P/2 of the seed, this keeps the fold
// local.  A probe can sit anywhere inside a long preamble: the P-spaced comb
// still lands on P-spaced SYNC copies, so the folded vector carries K aligned
// symbols regardless of the probe's phase modulo P.  With K=4 that is +6 dB
// of coherent gain (K=2 still gives +3 dB with more CFO margin), and one probe
// costs one P-lag correlation instead of a stride-14 scan of the entire blind
// margin.
//
// Normalization is the same |corr|^2 / (power * Et) as the single-symbol path.
// The folded signal and its window power are measured on the SAME buffer, so no
// extra K factor is applied: dividing by K would wrongly cap a perfect K-fold
// at 1/K instead of 1.  (fold_acquire uses the identical convention.)
FoldAcquireResult fold_probe_acquire(
    const std::complex<float>* rx,
    size_t n,
    int64_t probe,
    const std::complex<float>* tmpl,
    size_t L,
    float Et,
    const RealSyncTemplate& real_tmpl,
    size_t fold_symbols,
    float threshold,
    const SparseCirTemplate* sparse_tmpl = nullptr,
    std::vector<std::complex<float>>* fold_buf = nullptr,
    const ShapedSparseTemplate* shaped_tmpl = nullptr);

// 16-SYMBOL super-anchor period/origin fit for the fold path.
//
// The folded metric resolves the packet origin to ~1 sample, but its period
// would be the nominal grid by construction: the fold has no resolution along
// the symbol index.  `measured_period` feeds integer_chip_grid()/spc_ppm and
// the fused-CMF admission, so it must stay a genuine measurement.  Partition
// the SYNCs into `groups` blocks of kFoldAnchorGroupSymbols (`groups` is the
// TOTAL available count), sample at most kFoldAnchorMaxGroups of them uniformly
// over [0, groups-1] with BOTH endpoints included (so the fit baseline is the
// full preamble, not its first 16 groups), coherently sum each selected block
// into one super-symbol (+12 dB), refine its position with a
// +/-kFoldAnchorRefine normalized search, then least-squares fit
//     peak(g) = start + (g*kFoldAnchorGroupSymbols)*period + (L-1)
// exactly like the legacy 256-peak fit (symbol-END convention; the intercept is
// converted back to a SYMBOL START by subtracting L-1).
bool fold_anchor_fit(const std::complex<float>* rx,
                     size_t n,
                     int64_t start,
                     const std::complex<float>* tmpl,
                     size_t L,
                     float Et,
                     const RealSyncTemplate& real_tmpl,
                     size_t groups,
                     double* period_out,
                     int64_t* preamble_start_out,
                     std::vector<int64_t>& peak_samples,
                     std::vector<float>& peak_metrics,
                     std::vector<std::complex<float>>& peak_corr,
                     double phase_per_symbol = 0.0,
                     const SparseCirTemplate* sparse_tmpl = nullptr,
                     std::vector<std::complex<float>>* sup_buf = nullptr,
                     const ShapedSparseTemplate* shaped_tmpl = nullptr);

} // namespace detail

} // namespace openuwb::hrp::rx

// SPDX-License-Identifier: GPL-3.0-or-later

namespace openuwb::hrp::rx {
// ---------------------------------------------------------------------------
// Stage 1 — seeded timing (R1).
// Uses the detector-supplied absolute seed_start (or, if -1, scans the whole
// buffer) to run a full-rate matched filter over a narrow ROI, then tracks
// the repeated SYNC peaks spaced ~samples_per_symbol apart, and fits a linear
// model to get measured_period.  Peak positions are symbol-END convention
// (first peak = start + (L-1)), matching the detector / MATLAB.
// ---------------------------------------------------------------------------
bool stage_timing(const std::complex<float>* rx,
                  size_t n,
                  const openuwb::hrp::rx::DemodConfig& profile,
                  const std::vector<std::complex<float>>& template_wf,
                  int64_t seed_start, // absolute predicted start, or -1
                  TimingResult& out,
                  DemodScratch& scratch);

} // namespace openuwb::hrp::rx
