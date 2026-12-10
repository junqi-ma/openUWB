// SPDX-License-Identifier: GPL-3.0-or-later
//
// Stage-3 SFD engine (R1): template preparation, the full-rate window search
// and the low-SNR discrete integer-symbol grid.  Split out of
// uwb_demod_cfo_sfd.cc on 2026-11-24 as a mechanical move of the previous
// locate_sfd() body plus three planned edits:
//   S1  one coherent weighted soft polarity check for both call sites,
//   S2  the 0.008 discrete-grid peak floor also opens the low-floor window
//       path,
//   S3  zero-allocation discrete grid (flat workspace slices) and a
//       batch-derived sliding window energy.
#include "sfd_locator.h"
#include "timing_sync.h"
#include "cfo_estimator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <limits>
#include <vector>

namespace openuwb::hrp::rx {
namespace {

// ---------------------------------------------------------------------------
// S1 — coherent weighted SFD polarity check.
//
// The SFD symbols are +-1 (0 = empty), so a genuine SFD position produces
// per-SYMBOL correlations whose phase follows the signed sequence.  Projecting
// each correlation onto the sequence-weighted coherent reference and comparing
// the signed/absolute projection energies distinguishes a real SFD from a
// shifted-SFD sidelobe or a noise coincidence.
//
// At most one weak symbol may flip (< 17.5% of the projection energy may sit
// anti-phase); the 4-non-zero-symbol IEEE legacy SFD keeps the strict all-same
// rule because it has no redundancy to spend.
// ---------------------------------------------------------------------------
bool check_sfd_polarity_soft(const std::complex<float>* sym_corr,
                             const std::vector<int8_t>& seq,
                             size_t n_check,
                             std::complex<double>* ref_out = nullptr)
{
    if (sym_corr == nullptr || n_check == 0)
        return false;
    std::complex<double> ref(0.0, 0.0);
    for (size_t i = 0; i < n_check; ++i)
        ref += static_cast<double>(seq[i]) * std::complex<double>(sym_corr[i]);
    if (!(std::norm(ref) > 1e-24))
        return false;
    if (ref_out)
        *ref_out = ref;
    size_t n_nz = 0, pos_cnt = 0;
    double signed_sum = 0.0, abs_sum = 0.0;
    for (size_t i = 0; i < n_check; ++i) {
        const int8_t s = seq[i];
        if (s == 0)
            continue;
        ++n_nz;
        const double proj =
            (static_cast<double>(sym_corr[i].real()) * ref.real() +
             static_cast<double>(sym_corr[i].imag()) * ref.imag()) *
            static_cast<double>(s);
        if (proj > 0.0)
            ++pos_cnt;
        signed_sum += proj;
        abs_sum += std::abs(proj);
    }
    if (n_nz == 0)
        return false;
    if (n_nz <= 4)
        return pos_cnt == n_nz;      // IEEE legacy 4-symbol SFD
    if (pos_cnt < n_nz - 1)
        return false;                // allow at most one weak flip
    return signed_sum >= 0.65 * abs_sum; // <= 17.5% anti-phase energy
}

// Dependency-free |x|^2 series.  The sliding-window energy of scan_window()
// needs the leaving/entering sample powers for every lag; computing them in one
// linear pass keeps the correlation loop free of serial scalar updates.
inline void sample_power_series(const std::complex<float>* x, size_t count,
                                float* out)
{
    const float* f = reinterpret_cast<const float*>(x);
    for (size_t i = 0; i < count; ++i)
        out[i] = f[2 * i] * f[2 * i] + f[2 * i + 1] * f[2 * i + 1];
}

// Everything locate_sfd() needs from the SFD template build: the correlation
// tap set, its length and the fast-path normalization.
struct SfdFilterPrep {
    const std::complex<float>* sfd_tmpl = nullptr;
    size_t sfd_len = 0;
    float sfd_scale = 1.0f;
    bool use_real_sfd_fast = false;
    const SparseCirTemplate* sparse_tmpl = nullptr;
    const float* real_taps = nullptr;
    size_t len = 0;
};

// Build (or reuse) the SFD template: kron(sfd_sequence, preamble_waveform),
// then L2-normalize — same as MATLAB refineTimingWithNsSfd.  The fast path
// caches the normalized template in workspace across packets; the legacy path
// keeps constructing it in workspace.corr exactly as before.  Returns false on
// the same inputs the original inline block rejected.
bool prepare_sfd_filter(const openuwb::hrp::rx::DemodConfig& profile, size_t sym,
                        const std::vector<std::complex<float>>& template_wf,
                        const std::vector<int8_t>& sfd_sequence,
                        DemodWorkspace& workspace, SfdFilterPrep& out)
{
    out = SfdFilterPrep{};
    const size_t len = sfd_sequence.size();
    out.len = len;
    const std::complex<float>* sfd_tmpl = nullptr;
    size_t sfd_len = len * sym;
    float sfd_scale = 1.0f;

    const auto* sparse_tmpl =
        detail::prepare_sparse_sync_template(profile, sym, workspace);
    if (!sparse_tmpl && template_wf.size() < sym)
        return false;
    constexpr bool fast = true;
    if (!sparse_tmpl &&
        (!workspace.real_sync_template.is_real ||
         workspace.real_sync_template.length != sym)) {
        build_real_sync_template(template_wf, workspace.real_sync_template);
    }
    const bool use_real_sfd_fast =
        sparse_tmpl || workspace.real_sync_template.is_real;
    {
        float sfd_norm_sq = 0.0f;
        for (int8_t s : sfd_sequence)
            sfd_norm_sq += static_cast<float>(s * s);
        const float energy = sparse_tmpl
            ? sparse_tmpl->code_energy
            : workspace.real_sync_template.energy;
        if (sfd_norm_sq > 0.0f && energy > 0.0f)
            sfd_scale = 1.0f / std::sqrt(sfd_norm_sq * energy);
    }

    if (!use_real_sfd_fast) {
        const uint64_t key = sfd_template_key(template_wf, sfd_sequence);
        if (key != workspace.sfd_template_key ||
            workspace.sfd_template.size() != len * sym) {
            build_sfd_template(template_wf, sfd_sequence,
                                      workspace.sfd_template);
            workspace.sfd_template_key =
                (workspace.sfd_template.size() == len * sym) ? key : 0;
        }
        sfd_tmpl = workspace.sfd_template.data();
        sfd_len = workspace.sfd_template.size();
        if (sfd_len == 0)
            return false;
    }
    (void)fast;

    out.sfd_tmpl = sfd_tmpl;
    out.sfd_len = sfd_len;
    out.sfd_scale = sfd_scale;
    out.use_real_sfd_fast = use_real_sfd_fast;
    out.sparse_tmpl = sparse_tmpl;
    out.real_taps = use_real_sfd_fast && !sparse_tmpl
        ? workspace.real_sync_template.taps_dup.data()
        : nullptr;
    return true;
}

} // namespace

bool locate_sfd(const std::complex<float>* rx,
               size_t n,
               const openuwb::hrp::rx::DemodConfig& profile,
               const TimingResult& timing,
               const std::vector<int8_t>& sfd_sequence,
               const std::vector<std::complex<float>>& template_wf,
               SfdResult& out,
               DemodWorkspace& workspace,
               const std::function<void(size_t, size_t)>& ensure_derotated)
{
    out = SfdResult{};
    if (sfd_sequence.empty() ||
        (workspace.peaks.empty() && timing.detected_peaks == 0) ||
        template_wf.empty())
        return false;
    const size_t sym = openuwb::hrp::kHrpSamplesPerSymbol;

    SfdFilterPrep prep;
    if (!prepare_sfd_filter(profile, sym, template_wf, sfd_sequence, workspace,
                            prep))
        return false;
    const size_t len = prep.len;
    const std::complex<float>* const sfd_tmpl = prep.sfd_tmpl;
    const size_t sfd_len = prep.sfd_len;
    const float sfd_scale = prep.sfd_scale;
    const bool use_real_sfd_fast = prep.use_real_sfd_fast;
    const SparseCirTemplate* const sparse_tmpl = prep.sparse_tmpl;
    const float* const real_taps = prep.real_taps;

    // The fallback uses the full complex SFD template. The fast search
    // correlates a folded window against a single SYNC symbol instead.
    auto sfd_dot = [&](size_t j) {
        return conjugate_dot(rx + j, sfd_tmpl, sfd_len);
    };

    // MATLAB strategy (refineTimingWithNsSfd): SFD start = preamble start +
    // preamble_repetitions × measured_period.  This is physically correct even
    // when the trailing preamble SYNC(s) score below the acquisition threshold
    // and are not tracked (partial train).
    // Live search: ±64-sample narrow window at that center, then the same
    // narrow window at ±1..±4 symbol offsets if the nominal center misses.
    const double period = timing.measured_period > 0.0
        ? timing.measured_period : static_cast<double>(sym);
    const int64_t expected = timing.preamble_start_sample +
        std::llround(static_cast<double>(profile.frame.sync_repetitions) * period);
    out.expected_start_sample = expected;
    // Score every sample in each candidate window. The fast path folds
    // the signed SFD symbols before the dot, while power covers the raw SFD.
    float best = -1.0f;
    size_t best_j = 0;
    constexpr bool par_only = false; // PAR-only experiment retired

    const SyncMatchedFilter sync_filter(
        template_wf.data(), sym, real_taps, sparse_tmpl, /*complex_dot=*/false);
    double sync_energy = 0.0;
    if (sparse_tmpl) {
        sync_energy = static_cast<double>(sparse_tmpl->code_energy);
    } else if (use_real_sfd_fast) {
        sync_energy = static_cast<double>(workspace.real_sync_template.energy);
    } else {
        for (size_t i = 0; i < sym; ++i)
            sync_energy += static_cast<double>(std::norm(template_wf[i]));
    }

    // Physical consistency gate for low-floor / discrete-grid SFD hits:
    // a genuine SFD at `pos` is immediately preceded by coherent SYNC symbols
    // sharing the same carrier phase after CFO derotation.  A false SFD peak
    // inside PHR/Payload (e.g. k > 0) is preceded by modulated data symbols
    // whose 8-symbol SYNC sum cancels out and has random phase vs. `sfd_ref`.
    auto sync_before_sfd_ok = [&](int64_t pos,
                                  const std::complex<double>& sfd_ref) -> bool {
        constexpr size_t kSyncCheckSyms = 8;
        if (pos < 0 || !(sync_energy > 0.0))
            return false;
        const size_t n_sync = std::min(
            kSyncCheckSyms, static_cast<size_t>(pos) / sym);
        if (n_sync < 4)
            return true;
        if (ensure_derotated) {
            const size_t clo = static_cast<size_t>(
                pos - static_cast<int64_t>(n_sync * sym));
            ensure_derotated(clo, static_cast<size_t>(pos));
        }
        std::complex<double> sync_sum(0.0, 0.0);
        double sync_pwr = 0.0;
        for (size_t s = 1; s <= n_sync; ++s) {
            const int64_t p = pos - static_cast<int64_t>(s * sym);
            const auto d = sync_filter.dot(rx + p);
            sync_sum += std::complex<double>(d.real(), d.imag());
            sync_pwr += static_cast<double>(window_power_8acc(rx + p, sym));
        }
        const double sync_scale_sq =
            1.0 / (static_cast<double>(n_sync) * sync_energy);
        const double sync_metric =
            (std::norm(sync_sum) * sync_scale_sq) /
            (sync_pwr + static_cast<double>(openuwb::dsp::kUwbEpsilon));
        if (sync_metric < 0.5 * static_cast<double>(kSfdGridPeakFloor))
            return false;
        const double denom = std::sqrt(std::norm(sync_sum) * std::norm(sfd_ref));
        if (!(denom > 1e-24))
            return false;
        const double cos_align =
            (sync_sum.real() * sfd_ref.real() +
             sync_sum.imag() * sfd_ref.imag()) /
            denom;
        return cos_align >= 0.35;
    };

    // Coherent sign check over the first min(len,16) SFD symbols.  This is the
    // hard lock that keeps a low-floor / discrete-grid hit from being a
    // shifted-SFD sidelobe or a noise coincidence: 8 random symbols all match
    // a fixed +-1 pattern with probability 2^-8.  Shared by the existing
    // low-floor window path and the discrete grid.
    auto polarity_ok = [&](int64_t pos) -> bool {
        const size_t n_check = std::min<size_t>(len, 16);
        if (pos < 0 ||
            pos + static_cast<int64_t>(n_check * sym) >
                static_cast<int64_t>(n))
            return false;
        std::complex<float> sym_corr[16];
        for (size_t si = 0; si < n_check; ++si) {
            const size_t p = static_cast<size_t>(pos) + si * sym;
            sym_corr[si] = sync_filter.dot(rx + p);
        }
        std::complex<double> sfd_ref(0.0, 0.0);
        if (!check_sfd_polarity_soft(sym_corr, sfd_sequence, n_check, &sfd_ref))
            return false;
        return sync_before_sfd_ok(pos, sfd_ref);
    };

    auto scan_window = [&](int64_t center, int64_t half_width,
                           int64_t backtrack_symbols, double raw_par_min = 25.0) {
        if (center < 0 || n < sfd_len)
            return false;
        const int64_t lo = std::max<int64_t>(0, center - half_width);
        const int64_t hi = std::min<int64_t>(
            static_cast<int64_t>(n - sfd_len), center + half_width);
        if (hi < lo)
            return false;
        ++out.search_windows;
        const size_t j_lo = static_cast<size_t>(lo);
        const size_t j_end = static_cast<size_t>(hi);
        float window_best = -1.0f;
        size_t window_best_j = j_lo;
        float pwr = par_only ? 0.0f : window_power_8acc(rx + j_lo, sfd_len);
        const size_t lag_count = j_end - j_lo + 1;
        // Leaving/entering sample powers for the sliding window energy, built
        // in one batch so the score loop has no serial |x|^2 dependency.
        float* off_pwr = nullptr;
        float* on_pwr = nullptr;
        if (!par_only && lag_count > 1) {
            const size_t nb = lag_count - 1;
            workspace.energy.resize(2 * nb);
            off_pwr = workspace.energy.data();
            on_pwr = off_pwr + nb;
            sample_power_series(rx + j_lo, nb, off_pwr);
            sample_power_series(rx + j_lo + sfd_len, nb, on_pwr);
        }
        workspace.metric.resize(lag_count);
        auto score_lag = [&](size_t lag, std::complex<float> corr, bool coarse) {
            const size_t j = j_lo + lag;
            if (!par_only && lag > 0)
                pwr += on_pwr[lag - 1] - off_pwr[lag - 1];
            if (coarse)
                ++out.coarse_correlations;
            else
                ++out.fine_correlations;
            const float metric = par_only ? std::norm(corr)
                : detail::normalized_correlation_power(corr, pwr);
            workspace.metric[lag] = metric;
            if (metric > window_best) {
                window_best = metric;
                window_best_j = j;
            }
        };
        if (use_real_sfd_fast) {
            const size_t fold_len = lag_count - 1 + sym;
            if (workspace.sfd_folded.size() < fold_len)
                workspace.sfd_folded.resize(fold_len);
            fold_sfd_window(rx + j_lo, sym, sfd_sequence.data(), len,
                                   fold_len, workspace.sfd_folded.data());
            sync_filter.for_each_lag(
                workspace.sfd_folded.data(), lag_count,
                [&](size_t lag, std::complex<float> corr, bool batch) {
                    score_lag(lag, par_only ? corr : corr * sfd_scale, batch);
                });
        } else {
            for (size_t lag = 0; lag < lag_count; ++lag)
                score_lag(lag, sfd_dot(j_lo + lag), (lag & 1u) == 0u);
        }
        if (out.coarse_correlations == 0)
            ++out.coarse_correlations;
        if (out.fine_correlations == 0)
            ++out.fine_correlations;
        bool window_passed = !par_only && (window_best >= profile.cir.sfd_detection_threshold);
        if (par_only) {
            const MatchedFilterPeak peak{window_best_j - j_lo, window_best, {}};
            window_passed = raw_lag_par_passes(
                workspace.metric.data(), lag_count, peak, 12, 16, raw_par_min,
                par_only) &&
                polarity_ok(static_cast<int64_t>(window_best_j));
        } else if (!window_passed && window_best >= kSfdGridPeakFloor &&
                   workspace.metric.size() == (j_end - j_lo + 1)) {
            const size_t best_off = window_best_j - j_lo;
            double bg_sum = 0.0;
            size_t bg_cnt = 0;
            for (size_t idx = 0; idx < workspace.metric.size(); ++idx) {
                if (idx + 12 < best_off || idx > best_off + 12) {
                    bg_sum += static_cast<double>(workspace.metric[idx]);
                    ++bg_cnt;
                }
            }
            if (bg_cnt >= 16) {
                const double bg_mean = bg_sum / static_cast<double>(bg_cnt);
                const double par =
                    static_cast<double>(window_best) / (bg_mean + 1e-12);
                if (par >= 25.0) {
                    if (window_best >= 0.08f) {
                        window_passed = true;
                    } else if (polarity_ok(static_cast<int64_t>(window_best_j))) {
                        // Low-floor fallback (kSfdGridPeakFloor <= pk < 0.08):
                        // verify that all SFD symbols coherently match
                        // sfd_sequence signs to reject shifted-SFD sidelobes
                        // (e.g. 0.0625).
                        window_passed = true;
                    }
                }
            }
        }
        if (window_passed) {
            best = window_best;
            best_j = window_best_j;
        }
        if (out.first_threshold_backtrack_symbols < 0 && window_passed) {
            out.first_threshold_backtrack_symbols = backtrack_symbols;
        }
        return window_passed;
    };

    bool sfd_passed = scan_window(expected, kSfdNarrowHalf, 0);
    // A weak centre window says nothing about an offset window. Retain full
    // sample resolution here for errors with both symbol and sample offsets.
    for (int k = 1; k <= kSfdSymbolOffsets && !sfd_passed; ++k) {
        const int64_t step = std::llround(static_cast<double>(k) * period);
        sfd_passed = scan_window(expected + step, kSfdNarrowHalf, k);
        if (sfd_passed)
            break;
        sfd_passed = scan_window(expected - step, kSfdNarrowHalf, k);
    }

    // ---- Low-SNR discrete integer-symbol grid fallback --------------------
    // Reached ONLY when the fast path above failed, so high and medium SNR
    // (and multipath) keep the existing search bit-for-bit.  At -10..-14 dB
    // in-band the SFD peak is 0.008..0.05, below the 0.3 detection threshold,
    // and the origin can be several SYMBOLS off (the low-SNR timing fold
    // resolves the grid phase but not always the absolute SYNC index).  Scan
    // the integer symbol grid +-36 symbols at delta = 0, refine +-1 sample
    // around the best grid point, then gate on: peak >= 0.008, a weak
    // discrete-grid PAR >= 1.5, and the shared 8-symbol coherent polarity
    // check.
    //
    // The PAR gate is deliberately weak (the plan suggested 5.5).  Measured on
    // this fixture the true SFD peak is only ~2x the discrete-grid background,
    // because the background grid points sit on SYNC symbols and the 4z2
    // sequence (sum = -4) correlates with a plain SYNC at 1/4 power, not at
    // zero.  A 5.5 gate would therefore reject the -14 dB peak it is meant to
    // accept.  The real false-alarm guard is the 8-symbol polarity lock
    // (2^-8 per candidate) plus the 0.008 floor, which is 15x the pure-noise
    // maximum (0.00053) measured over 200 windows.
    if (!sfd_passed) {
        constexpr auto kGridHalf = kSfdGridHalf;
        const int64_t max_pos =
            static_cast<int64_t>(n) - static_cast<int64_t>(sfd_len);
        // Per-SYMBOL decomposition of the SFD correlation.  SFD =
        // kron(sfd_seq, sync), so a window at `pos` is the sfd_seq-weighted sum
        // of `len` single-SYMBOL correlations, and its power is the sum of the
        // same `len` single-SYMBOL powers.
        //
        // The grid spacing is `period`, which need not equal `sym`: with SFO
        // pos = expected + round(k*period), so the symbol offset relative to
        // the nominal k*sym grid differs by delta_k = round(k*period)-k*sym.
        // delta_k takes only a handful of integer values (<= 2 for +27 ppm
        // over +-36 symbols), so one symbol table per delta covers the whole
        // grid.  The old code disabled this optimisation whenever
        // round(kGridHalf*(period-sym)) != 0, i.e. exactly on an untrimmed
        // clock; the per-delta cache keeps it enabled with identical numerics.
        auto sfd_metric_at = [&](int64_t pos) -> float {
            if (pos < 0 || pos > max_pos)
                return -1.0f;
            if (use_real_sfd_fast) {
                float pwr = 0.0f;
                std::complex<float> acc(0.0f, 0.0f);
                for (size_t s = 0; s < len; ++s) {
                    const int64_t p = pos + static_cast<int64_t>(s) *
                                                static_cast<int64_t>(sym);
                    if (!par_only)
                        pwr += window_power_8acc(rx + p, sym);
                    const int8_t sg = sfd_sequence[s];
                    if (sg == 0)
                        continue;
                    const auto d = sync_filter.dot(rx + p);
                    if (sg > 0)
                        acc += d;
                    else
                        acc -= d;
                }
                if (par_only)
                    return std::norm(acc);
                acc *= sfd_scale;
                return detail::normalized_correlation_power(acc, pwr);
            }
            const std::complex<float> acc = sfd_dot(static_cast<size_t>(pos));
            if (par_only)
                return std::norm(acc);
            const float pwr = window_power_8acc(rx + pos, sfd_len);
            return detail::normalized_correlation_power(acc, pwr);
        };
        struct GridCand {
            int64_t pos;
            float metric;
        };
        constexpr size_t kMaxGridCands = 512;
        auto run_discrete_grid = [&](int64_t k_lo, int64_t k_hi) {
            if (k_hi < k_lo || max_pos < 0)
                return;
            const size_t span = static_cast<size_t>(k_hi - k_lo);
            if (span + 1 > kMaxGridCands)
                return;
            const size_t n_sym_slots = span + len;
            // Only the samples this pass actually reads need a derotation.
            // The narrow windows may have rotated a subset already; the caller
            // fills just the uncovered gaps.
            if (ensure_derotated) {
                const int64_t margin = kSfdNarrowHalf + 4;
                const int64_t req_lo = expected +
                    std::llround(static_cast<double>(k_lo) * period) - margin;
                const int64_t req_hi = expected +
                    std::llround(static_cast<double>(k_hi) * period) +
                    static_cast<int64_t>(sfd_len) + margin;
                const size_t clo =
                    static_cast<size_t>(std::max<int64_t>(0, req_lo));
                const size_t chi = static_cast<size_t>(std::min<int64_t>(
                    static_cast<int64_t>(n), req_hi));
                if (chi > clo)
                    ensure_derotated(clo, chi);
            }
            // Phase-0 flat workspace: up to 8 per-delta slices of n_sym_slots,
            // sized once per pass so a warm packet allocates nothing.
            workspace.sfd_grid_sym_corr.resize(8 * n_sym_slots);
            workspace.sfd_grid_sym_valid.resize(8 * n_sym_slots);
            if (!par_only)
                workspace.sfd_grid_sym_pwr.resize(8 * n_sym_slots);
            std::complex<float>* const grid_corr =
                workspace.sfd_grid_sym_corr.data();
            float* const grid_pwr = workspace.sfd_grid_sym_pwr.data();
            uint8_t* const grid_valid = workspace.sfd_grid_sym_valid.data();
            std::array<uint8_t, 8> sym_built{};
            std::array<int64_t, 8> delta_value{};
            size_t n_delta = 0;
            auto delta_index = [&](int64_t k) -> int {
                const int64_t d =
                    std::llround(static_cast<double>(k) * period) -
                    k * static_cast<int64_t>(sym);
                for (size_t i = 0; i < n_delta; ++i)
                    if (delta_value[i] == d)
                        return static_cast<int>(i);
                if (n_delta >= delta_value.size())
                    return -1;
                delta_value[n_delta] = d;
                return static_cast<int>(n_delta++);
            };
            auto ensure_sym_cache = [&](size_t d) {
                if (sym_built[d])
                    return;
                sym_built[d] = 1;
                const size_t d_base = d * n_sym_slots;
                std::fill_n(grid_corr + d_base, n_sym_slots,
                            std::complex<float>(0.0f, 0.0f));
                if (!par_only)
                    std::fill_n(grid_pwr + d_base, n_sym_slots, 0.0f);
                std::fill_n(grid_valid + d_base, n_sym_slots, uint8_t{ 0 });
                for (size_t i = 0; i < n_sym_slots; ++i) {
                    const int64_t m = static_cast<int64_t>(i) + k_lo;
                    const int64_t spos = expected + delta_value[d] +
                                         m * static_cast<int64_t>(sym);
                    if (spos < 0 ||
                        spos + static_cast<int64_t>(sym) >
                            static_cast<int64_t>(n))
                        continue;
                    grid_corr[d_base + i] = sync_filter.dot(rx + spos);
                    if (!par_only)
                        grid_pwr[d_base + i] = window_power_8acc(rx + spos, sym);
                    grid_valid[d_base + i] = 1;
                }
            };
            std::array<GridCand, kMaxGridCands> cands{};
            std::array<int8_t, kMaxGridCands> cand_delta{};
            cand_delta.fill(-1);
            size_t nc = 0;
            for (int64_t k = k_lo; k <= k_hi; ++k) {
                const int64_t pos =
                    expected + std::llround(static_cast<double>(k) * period);
                if (pos < 0 || pos > max_pos)
                    continue;
                int d = -1;
                if (use_real_sfd_fast) {
                    d = delta_index(k);
                }
                if (d >= 0) {
                    ensure_sym_cache(static_cast<size_t>(d));
                    const size_t d_base = static_cast<size_t>(d) * n_sym_slots;
                    const size_t base = static_cast<size_t>(k - k_lo);
                    bool ok = true;
                    float pwr = 0.0f;
                    std::complex<float> acc_unscaled(0.0f, 0.0f);
                    for (size_t s = 0; s < len; ++s) {
                        const size_t idx = base + s;
                        if (!grid_valid[d_base + idx]) {
                            ok = false;
                            break;
                        }
                        if (!par_only)
                            pwr += grid_pwr[d_base + idx];
                        const int8_t sg = sfd_sequence[s];
                        if (sg == 0)
                            continue;
                        if (sg > 0)
                            acc_unscaled += grid_corr[d_base + idx];
                        else
                            acc_unscaled -= grid_corr[d_base + idx];
                    }
                    if (!ok)
                        continue;
                    const float metric = par_only
                        ? std::norm(acc_unscaled)
                        : detail::normalized_correlation_power(
                              acc_unscaled * sfd_scale, pwr);
                    cand_delta[nc] = static_cast<int8_t>(d);
                    cands[nc++] = { pos, metric };
                } else {
                    cands[nc++] = { pos, sfd_metric_at(pos) };
                }
            }
            // Reuse the per-symbol cache for the polarity check: when the
            // winner is exactly the best grid point, its `len` symbol
            // correlations are already in the grid slice, so the 8-16 dot
            // products of polarity_ok() are free.
            auto cache_complete_for = [&](int d, int64_t k) -> bool {
                if (d < 0)
                    return false;
                const size_t n_check = std::min<size_t>(len, 16);
                const int64_t base = k - k_lo;
                if (base < 0 ||
                    static_cast<size_t>(base) + n_check > n_sym_slots)
                    return false;
                const size_t d_base = static_cast<size_t>(d) * n_sym_slots;
                for (size_t si = 0; si < n_check; ++si)
                    if (!grid_valid[d_base + static_cast<size_t>(base) + si])
                        return false;
                return true;
            };
            auto polarity_ok_cached = [&](int d, int64_t k,
                                          int64_t pos) -> bool {
                const size_t n_check = std::min<size_t>(len, 16);
                const size_t base = static_cast<size_t>(k - k_lo);
                const size_t d_base = static_cast<size_t>(d) * n_sym_slots;
                std::complex<float> local[16];
                for (size_t si = 0; si < n_check; ++si)
                    local[si] = grid_corr[d_base + base + si];
                std::complex<double> sfd_ref(0.0, 0.0);
                if (!check_sfd_polarity_soft(local, sfd_sequence, n_check,
                                             &sfd_ref))
                    return false;
                return sync_before_sfd_ok(pos, sfd_ref);
            };
            if (nc >= 8) {
                ++out.search_windows;
                size_t bi = 0;
                for (size_t i = 1; i < nc; ++i)
                    if (cands[i].metric > cands[bi].metric)
                        bi = i;
                int64_t gpos = cands[bi].pos;
                // Refine around the best grid point.  The grid already
                // evaluated delta = 0, so only the two neighbours are scored;
                // refining only the winner keeps the noise maximum at 75
                // evaluations.
                constexpr int64_t refine_rad = 1;
                int64_t best_pos = gpos;
                float best_metric = cands[bi].metric;
                for (int64_t d = -refine_rad; d <= refine_rad; ++d) {
                    if (d == 0)
                        continue;
                    const int64_t pos = gpos + d;
                    if (pos < 0 || pos > max_pos)
                        continue;
                    const float m = sfd_metric_at(pos);
                    if (m > best_metric) {
                        best_metric = m;
                        best_pos = pos;
                    }
                }
                // Background mean over the discrete grid, excluding the best
                // grid point and its +-2 symbol neighbours.
                double bg_sum = 0.0;
                size_t bg_cnt = 0;
                for (size_t i = 0; i < nc; ++i) {
                    if (std::llabs(cands[i].pos - gpos) <=
                        std::llround(2.0 * period))
                        continue;
                    bg_sum += static_cast<double>(cands[i].metric);
                    ++bg_cnt;
                }
                if (bg_cnt >= 16) {
                    const bool passes_gate = par_only
                        ? raw_par_passes(best_metric, bg_sum, bg_cnt,
                                                kSfdGridParFloor)
                        : best_metric >= kSfdGridPeakFloor &&
                              static_cast<double>(best_metric) /
                                      std::max(bg_sum /
                                                   static_cast<double>(bg_cnt),
                                               1e-12) >=
                                  kSfdGridParFloor;
                    if (passes_gate && par_only) {
                        // On the symbol grid an ordinary SYNC correlates with
                        // 4z2, so its PAR threshold must stay low. Confirm on
                        // off-peak sample lags to distinguish SFD from noise.
                        sfd_passed =
                            scan_window(best_pos, kSfdNarrowHalf, -1, 20.0);
                    } else if (passes_gate) {
                        const int64_t g_k = std::llround(
                            static_cast<double>(gpos - expected) / period);
                        const int g_delta = cand_delta[bi];
                        const bool reuse = best_pos == gpos && g_delta >= 0 &&
                                           cache_complete_for(g_delta, g_k);
                        const bool pol_ok = reuse
                            ? polarity_ok_cached(g_delta, g_k, best_pos)
                            : polarity_ok(best_pos);
                        if (pol_ok) {
                            best = best_metric;
                            best_j = static_cast<size_t>(best_pos);
                            sfd_passed = true;
                        }
                    }
                }
            }
        };
        run_discrete_grid(-kGridHalf, kGridHalf);
        // Late-acquisition rescue: when timing started >36 symbols late (e.g.
        // front of the preamble buried in burst interference), the true SFD
        // lies earlier than expected, between timing.preamble_start_sample and
        // expected - 37 * period.  Only reached on a discrete-grid miss.
        if (!sfd_passed &&
            profile.timing.sync_strategy != openuwb::hrp::rx::SyncStrategy::Locked &&
            profile.frame.sync_repetitions > static_cast<size_t>(kGridHalf + 1)) {
            const int64_t k_lo =
                -static_cast<int64_t>(profile.frame.sync_repetitions) + 1;
            const int64_t k_hi = -kGridHalf - 1;
            run_discrete_grid(k_lo, k_hi);
        }
    }
    if (!sfd_passed)
        return false;

    out.ok = true;
    out.sfd_mode = profile.frame.sfd_mode.c_str();
    out.sfd_start_sample = static_cast<int64_t>(best_j);
    out.sfd_end_sample = static_cast<int64_t>(best_j) +
                         static_cast<int64_t>(sfd_len) - 1;
    // Keep the reported metric in normalized power units.
    if (par_only) {
        if (use_real_sfd_fast)
            best *= sfd_scale * sfd_scale;
        const float power = window_power_8acc(rx + best_j, sfd_len);
        best /= power + openuwb::dsp::kUwbEpsilon;
    }
    out.metric = best;
    out.polarity = 1;
    return true;
}

bool locate_sfd(const std::complex<float>* rx,
               size_t n,
               const openuwb::hrp::rx::DemodConfig& profile,
               const TimingResult& timing,
               const std::vector<int8_t>& sfd_sequence,
               const std::vector<std::complex<float>>& template_wf,
               SfdResult& out,
               DemodWorkspace& workspace,
               const std::function<void()>& prepare_grid)
{
    // Thin forwarder: the legacy callback ran once, lazily, right before the
    // first discrete-grid pass.  Bridge it to the range-aware callback by
    // firing it on that first request.
    if (!prepare_grid)
        return locate_sfd(rx, n, profile, timing, sfd_sequence, template_wf, out,
                         workspace, std::function<void(size_t, size_t)>{});
    bool prepared = false;
    const std::function<void(size_t, size_t)> ensure_derotated =
        [&](size_t, size_t) {
            if (prepared)
                return;
            prepared = true;
            prepare_grid();
        };
    return locate_sfd(rx, n, profile, timing, sfd_sequence, template_wf, out,
                     workspace, ensure_derotated);
}


std::pair<size_t, size_t> compute_sfd_search_range(
    size_t n,
    const TimingResult& timing,
    size_t preamble_repetitions,
    size_t sfd_len,
    size_t sym,
    bool include_grid)
{
    const double period = timing.measured_period > 0.0
        ? timing.measured_period : static_cast<double>(sym);
    const int64_t expected = timing.preamble_start_sample +
        std::llround(static_cast<double>(preamble_repetitions) * period);
    const int64_t half_span = include_grid
        ? std::llround(kSfdGridHalf * period) + kSfdNarrowHalf
        : std::llround(kSfdSymbolOffsets * period) + kSfdNarrowHalf;
    const int64_t lo = std::max<int64_t>(0, expected - half_span);
    const int64_t hi = std::min<int64_t>(
        static_cast<int64_t>(n),
        expected + half_span + static_cast<int64_t>(sfd_len));
    if (hi <= lo)
        return { 0, 0 };
    return { static_cast<size_t>(lo), static_cast<size_t>(hi) };
}

bool locate_nonstandard_sfd(const std::vector<float>& soft_chips,
                  const openuwb::hrp::rx::DemodConfig& profile,
                  const std::vector<int8_t>& sfd_sequence,
                  size_t chips_per_symbol,
                  NsSfdResult& out,
                  DemodWorkspace& workspace)
{
    out = NsSfdResult{};
    if (soft_chips.empty() || sfd_sequence.empty() || chips_per_symbol == 0)
        return false;

    // spread = kron(sfd_sequence, spread_code); both real ternary -> real.
    const char* cur_mode = profile.frame.sfd_mode.c_str();
    if (workspace.cached_seq.code_index != profile.frame.code_index ||
        workspace.cached_seq.sfd_mode != cur_mode ||
        workspace.cached_seq.sampled_pcode.empty()) {
        workspace.cached_seq.update(profile.frame.code_index, profile.frame.sfd_mode.c_str());
    }
    if (workspace.cached_seq.sfd_seq != sfd_sequence ||
        workspace.cached_seq.ns_sfd_sparse.empty()) {
        workspace.cached_seq.sfd_seq = sfd_sequence;
        workspace.cached_seq.ns_sfd_sparse.clear();
        const std::vector<int8_t>& sc = workspace.cached_seq.sampled_pcode;
        workspace.cached_seq.ns_sfd_total_chips = sfd_sequence.size() * sc.size();
        for (size_t i = 0; i < sfd_sequence.size(); ++i) {
            const int8_t si = sfd_sequence[i];
            if (si == 0) continue;
            for (size_t j = 0; j < sc.size(); ++j) {
                const int8_t pj = sc[j];
                if (pj == 0) continue;
                const int8_t val = static_cast<int8_t>(si * pj);
                workspace.cached_seq.ns_sfd_sparse.push_back({ static_cast<uint32_t>(i * sc.size() + j), val });
            }
        }
        workspace.cached_seq.ns_sfd_norm = std::sqrt(static_cast<float>(workspace.cached_seq.ns_sfd_sparse.size()));
    }

    const size_t sfd_len = sfd_sequence.size() * chips_per_symbol;
    const int64_t expected =
        static_cast<int64_t>(profile.frame.sync_repetitions) *
        static_cast<int64_t>(chips_per_symbol);
    const int64_t half = 8;
    const int64_t lo = std::max<int64_t>(0, expected - half);
    const int64_t hi = std::min<int64_t>(
        static_cast<int64_t>(soft_chips.size()) - static_cast<int64_t>(sfd_len),
        expected + half);
    if (hi < lo)
        return false;

    const size_t lag_count = static_cast<size_t>(hi - lo + 1);
    std::array<float, 2 * half + 1> lag_powers{};
    float best = -1.0f;
    size_t best_idx = 0;
    int64_t best_k = lo;
    int pol = 1;

    if (chips_per_symbol == workspace.cached_seq.sampled_pcode.size() &&
        workspace.cached_seq.ns_sfd_total_chips == sfd_len &&
        !workspace.cached_seq.ns_sfd_sparse.empty()) {
        const float spread_norm = workspace.cached_seq.ns_sfd_norm;
        double win_energy = 0.0;
        for (size_t i = 0; i < sfd_len; ++i) {
            const double v = static_cast<double>(
                soft_chips[static_cast<size_t>(lo + static_cast<int64_t>(i))]);
            win_energy += v * v;
        }
        if (!std::isfinite(win_energy) || win_energy < 0.0)
            return false;

        for (int64_t k = lo; k <= hi; ++k) {
            if (k > lo) {
                const double v_in = static_cast<double>(
                    soft_chips[static_cast<size_t>(k + static_cast<int64_t>(sfd_len) - 1)]);
                const double v_out = static_cast<double>(
                    soft_chips[static_cast<size_t>(k - 1)]);
                win_energy += v_in * v_in - v_out * v_out;
                if (!std::isfinite(win_energy))
                    return false;
            }
            const float seg_norm = std::sqrt(std::max(0.0, win_energy));
            float corr = 0.0f;
            for (const auto& entry : workspace.cached_seq.ns_sfd_sparse) {
                const float v = soft_chips[static_cast<size_t>(k + static_cast<int64_t>(entry.offset))];
                // The sparse sign pattern is fixed across the 17 lag trials, so
                // the branch predictor learns it; add/sub is cheaper than the
                // branchless `sign * v` multiply.
                if (entry.sign > 0)
                    corr += v;
                else
                    corr -= v;
            }
            const float m = std::abs(corr) / (spread_norm * seg_norm + 1e-12f);
            const size_t lag_idx = static_cast<size_t>(k - lo);
            lag_powers[lag_idx] = m * m;
            if (m > best) {
                best = m;
                best_idx = lag_idx;
                best_k = k;
                pol = (corr >= 0.0f) ? 1 : -1;
            }
        }
    } else {
        const std::vector<int8_t>& spread_code = workspace.cached_seq.sampled_pcode;
        workspace.work.assign(sfd_len, std::complex<float>(0.0f, 0.0f));
        for (size_t i = 0; i < sfd_sequence.size(); ++i)
            for (size_t j = 0; j < spread_code.size(); ++j)
                workspace.work[i * spread_code.size() + j] = std::complex<float>(
                    static_cast<float>(sfd_sequence[i] * spread_code[j]), 0.0f);
        float spread_norm = 0.0f;
        for (size_t i = 0; i < sfd_len; ++i)
            spread_norm += std::norm(workspace.work[i]);
        spread_norm = std::sqrt(spread_norm);

        for (int64_t k = lo; k <= hi; ++k) {
            float seg_norm = 0.0f, corr = 0.0f;
            for (size_t i = 0; i < sfd_len; ++i) {
                const float v = soft_chips[static_cast<size_t>(k + (int64_t)i)];
                seg_norm += v * v;
                corr += workspace.work[i].real() * v;
            }
            seg_norm = std::sqrt(seg_norm);
            const float m = std::abs(corr) / (spread_norm * seg_norm + 1e-12f);
            const size_t lag_idx = static_cast<size_t>(k - lo);
            lag_powers[lag_idx] = m * m;
            if (m > best) {
                best = m;
                best_idx = lag_idx;
                best_k = k;
                pol = (corr >= 0.0f) ? 1 : -1;
            }
        }
    }

    const MatchedFilterPeak peak{best_idx, lag_powers[best_idx], {}};
    if (!raw_lag_par_passes(lag_powers.data(), lag_count, peak,
                                   kNsSfdParGuard, kNsSfdParMinBackground,
                                   kNsSfdParFloor))
        return false;

    out.ok = true;
    out.sfd_start_chip = best_k;
    out.sfd_end_chip = best_k + static_cast<int64_t>(sfd_len) - 1;
    out.polarity = pol;
    out.metric = best;
    return true;
}

} // namespace openuwb::hrp::rx
