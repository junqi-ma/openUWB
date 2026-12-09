/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Discrete equivalent CIR estimator: Ridge-LS active-set backend.  Folds the
 * de-CFO training prefix into a coarse matched-filter CIR, selects spaced peak
 * groups, factors the active Gram (Hermitian eigenvalues + Cholesky) into the
 * fixed-size factor cache, projects the training target onto the active
 * columns and triangular-solves the ridge fit.
 *
 * Body moved verbatim from the former uwb_discrete_cir_estimator.cc tail.
 */

#include <openuwb/sic/discrete_cir_sic.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdlib>
#include <limits>

#include "internal/common_math.h"
#include "internal/linear_algebra.h"
#include "estimator_shared.h"

namespace openuwb {
namespace sic {
namespace detail {

using Clock = openuwb::timing::Clock;

EstimateStep estimate_ridge_path(EstimateContext& ctx)
{
    const auto& cfg = *ctx.cfg;
    auto& scratch = *ctx.scratch;
    auto& model = *ctx.model;
    auto* timings = ctx.timings;
    const std::complex<float>* y = ctx.y;
    const size_t sps = ctx.sps;
    const size_t fit_reps = ctx.fit_reps;
    const double fs = ctx.fs;
    const int64_t visible_end = ctx.visible_end;
    const int64_t q = ctx.q;
    const double cfo = ctx.cfo;
    const cf* const syncn = scratch.sync_norm.data();

    // ---- 5. de-CFO training prefix, folded coarse CIR, peak groups -------
    const size_t M = scratch.training_rows;
    const int16_t* active_lags = nullptr;
    size_t active_count = 0;
    size_t hull_width = 0;
    int64_t hull_start = 0;
    {
        const auto t0 = Clock::now();
        if (q < 0 || M == 0 || q + static_cast<int64_t>(M) > visible_end) {
            if (timings)
                timings->support_us = elapsed_us_f(t0);
            return {false, "failed", "short_training_prefix"};
        }
        // Folding all fit_reps periods needs the full visible training span.
        // With a negative lag_lo, M is slightly shorter than fit_reps*sps;
        // never read beyond visible_end to complete a period.
        if (q + static_cast<int64_t>(fit_reps * sps) > visible_end) {
            if (timings)
                timings->support_us = elapsed_us_f(t0);
            return {false, "failed", "short_training_prefix"};
        }
        if (scratch.train_len < fit_reps * sps)
            return {false, "failed", "short_training_prefix"};

        const size_t fold_len = fit_reps * sps;
        build_cfo_rotation(cfo, fs, fold_len, scratch.cfo_rot);

        // folded[t] = sum_k z[k*sps + t]; z is stored only for the LS rows.
        cd folded[kMaxSps];
        for (size_t t = 0; t < sps; ++t)
            folded[t] = cd(0.0, 0.0);
        cd* const zdata = scratch.z.data();
        const cd* const rot = scratch.cfo_rot.data();
        for (size_t m = 0; m < fold_len; ++m) {
            const cd val =
                cd(y[static_cast<size_t>(q + static_cast<int64_t>(m))]) *
                rot[m];
            folded[m % sps] += val;
            if (m < M)
                zdata[m] = val;
        }

        double cir_mag[kMaxTaps];
        double global_peak = 0.0;
        size_t global_idx = 0;
        for (size_t i = 0; i < scratch.max_taps; ++i) {
            const int64_t l = scratch.lag_lo + static_cast<int64_t>(i);
            cd acc(0.0, 0.0);
            for (size_t t = 0; t < sps; ++t) {
                int64_t idx = (static_cast<int64_t>(t) - l) %
                              static_cast<int64_t>(sps);
                if (idx < 0)
                    idx += static_cast<int64_t>(sps);
                acc += folded[t] *
                       std::conj(cd(syncn[static_cast<size_t>(idx)]));
            }
            cir_mag[i] = std::abs(acc);
            if (cir_mag[i] > global_peak) {
                global_peak = cir_mag[i];
                global_idx = i;
            }
        }
        if (!(global_peak > 0.0))
            return {false, "failed", "support_unavailable"};

        // Local maxima above the relative floor, magnitude-descending.
        std::array<size_t, kMaxTaps> peaks{};
        size_t npeaks = 0;
        const double floor =
            cfg.peak_floor * global_peak;
        for (size_t i = 0; i < scratch.max_taps; ++i) {
            const bool left = (i == 0) || (cir_mag[i] >= cir_mag[i - 1]);
            const bool right = (i + 1 == scratch.max_taps) ||
                               (cir_mag[i] >= cir_mag[i + 1]);
            if (left && right && cir_mag[i] >= floor)
                peaks[npeaks++] = i;
        }
        std::sort(peaks.begin(), peaks.begin() + static_cast<long>(npeaks),
                  [&](size_t a, size_t b) {
                      if (cir_mag[a] != cir_mag[b])
                          return cir_mag[a] > cir_mag[b];
                      return a < b;
                  });

        // Greedy minimum-spacing selection, deterministic in magnitude order.
        std::array<size_t, kMaxTaps> kept{};
        size_t nkept = 0;
        for (size_t p = 0; p < npeaks; ++p) {
            const size_t idx = peaks[p];
            bool ok = true;
            for (size_t k = 0; k < nkept; ++k) {
                const int64_t d = std::llabs(
                    static_cast<int64_t>(idx) -
                    static_cast<int64_t>(kept[k]));
                if (d < static_cast<int64_t>(cfg.peak_min_spacing)) {
                    ok = false;
                    break;
                }
            }
            if (ok)
                kept[nkept++] = idx;
        }
        if (nkept == 0)
            kept[nkept++] = global_idx;

        // Union of +/-active_radius groups, clipped to [lag_lo,lag_hi).
        std::array<bool, kMaxTaps> active_mask{};
        size_t first_idx = scratch.max_taps;
        size_t last_idx = 0;
        for (size_t k = 0; k < nkept; ++k) {
            const int64_t c = static_cast<int64_t>(kept[k]);
            const int64_t rad = static_cast<int64_t>(cfg.active_radius);
            const int64_t lo = std::max<int64_t>(c - rad, 0);
            const int64_t hi = std::min<int64_t>(
                c + rad, static_cast<int64_t>(scratch.max_taps) - 1);
            for (int64_t i = lo; i <= hi; ++i) {
                active_mask[static_cast<size_t>(i)] = true;
                const size_t ui = static_cast<size_t>(i);
                first_idx = std::min(first_idx, ui);
                last_idx = std::max(last_idx, ui);
            }
        }
        if (first_idx == scratch.max_taps)
            return {false, "failed", "support_unavailable"};

        active_count = 0;
        for (size_t i = first_idx; i <= last_idx; ++i) {
            if (active_mask[i]) {
                if (active_count >= kMaxActive)
                    return {false, "failed", "active_set_too_large"};
                ++active_count;
            }
        }
        if (active_count == 0)
            return {false, "failed", "support_unavailable"};
        hull_start = scratch.lag_lo + static_cast<int64_t>(first_idx);
        hull_width = last_idx - first_idx + 1;
        if (hull_width > cfg.tap_count ||
            hull_width >= cfg.samples_per_symbol)
            return {false, "failed", "support_too_wide"};

        // Keep the sorted absolute active lags in the cached model entry.
        static thread_local std::array<int16_t, kMaxActive> active_cache{};
        size_t ai = 0;
        for (size_t i = first_idx; i <= last_idx && ai < active_count; ++i) {
            if (active_mask[i]) {
                active_cache[ai++] = static_cast<int16_t>(
                    scratch.lag_lo + static_cast<int64_t>(i));
            }
        }
        active_lags = active_cache.data();
        if (timings)
            timings->support_us = elapsed_us_f(t0);
    }

    // ---- 6. projection X^H z over the ACTIVE columns ----------------------
    cd* const b = scratch.b.data();
    {
        const auto t0 = Clock::now();
        const cd* const zdata = scratch.z.data();
        const cf* const train = scratch.train.data();
        const int64_t train_len_i = static_cast<int64_t>(scratch.train_len);
        for (size_t i = 0; i < active_count; ++i) {
            const int64_t l = active_lags[i];
            const int64_t m0 = std::max<int64_t>(0, l);
            cd acc(0.0, 0.0);
            for (int64_t m = m0; m < static_cast<int64_t>(M); ++m) {
                const int64_t xi = m - l;
                if (xi < 0 || xi >= train_len_i)
                    continue;
                acc += std::conj(cd(train[static_cast<size_t>(xi)])) *
                       zdata[static_cast<size_t>(m)];
            }
            b[i] = acc;
        }
        if (timings)
            timings->projection_us = elapsed_us_f(t0);
    }

    // ---- 7. active-set factor cache and triangular solves ----------------
    const DiscreteCirActiveFactor* factor = nullptr;
    cd h[kMaxActive];
    {
        const auto t0 = Clock::now();
        const size_t K = active_count;
        const uint64_t key = active_factor_key(
            scratch.template_hash, scratch.config_hash, active_lags, K,
            scratch.training_rows, scratch.lambda_rel);

        for (const auto& slot : scratch.factor_cache) {
            if (slot.count != K || slot.key != key)
                continue;
            bool same = true;
            for (size_t i = 0; i < K; ++i) {
                if (slot.lags[i] != active_lags[i]) {
                    same = false;
                    break;
                }
            }
            if (same && slot.chol.size() >= K * K) {
                factor = &slot;
                break;
            }
        }

        if (!factor) {
            const size_t slot_idx =
                scratch.factor_cache_next++ % scratch.factor_cache.size();
            DiscreteCirActiveFactor& slot = scratch.factor_cache[slot_idx];
            slot.count = 0;
            slot.key = 0;
            if (slot.chol.size() < K * K ||
                scratch.work.size() < K * K)
                return {false, "failed", "scratch_capacity"};

            // A = X_active^H X_active + lambda I from the public Gram.
            cd* const a = scratch.work.data();
            for (size_t i = 0; i < K; ++i) {
                const size_t gi = static_cast<size_t>(
                    static_cast<int64_t>(active_lags[i]) -
                    scratch.lag_lo);
                for (size_t j = 0; j < K; ++j) {
                    const size_t gj = static_cast<size_t>(
                        static_cast<int64_t>(active_lags[j]) -
                        scratch.lag_lo);
                    a[i * K + j] =
                        scratch.gram[gi * scratch.max_taps + gj];
                    if (i == j)
                        a[i * K + j] =
                            cd(a[i * K + j].real() +
                                   scratch.factor_cache[0].lambda_abs,
                               0.0);
                }
            }
            // lambda_abs is recomputed below from the fixed Gram; the slot
            // value above is only a placeholder until then.
            double trace = 0.0;
            for (size_t i = 0; i < scratch.max_taps; ++i)
                trace += scratch.gram[i * scratch.max_taps + i].real();
            const double lambda_abs =
                scratch.lambda_rel * (trace /
                                     static_cast<double>(scratch.max_taps));
            if (!(lambda_abs > 0.0) || !std::isfinite(lambda_abs))
                return {false, "failed", "invalid_lambda_abs"};
            for (size_t i = 0; i < K; ++i)
                a[i * K + i] = cd(a[i * K + i].real() + lambda_abs -
                                      scratch.factor_cache[0].lambda_abs,
                                 0.0);

            // Eigenvalues for cond2(X) and effective rank; the copy in the
            // cache slot is immediately overwritten by the Cholesky factor.
            std::copy(a, a + K * K, slot.chol.begin());
            double ev[kMaxActive];
            if (!hermitian_eigenvalues(slot.chol.data(), K, ev))
                return {false, "failed", "nonfinite_active_gram"};
            double max_ev = 0.0;
            double min_ev = std::numeric_limits<double>::infinity();
            for (size_t i = 0; i < K; ++i) {
                if (!std::isfinite(ev[i]))
                    return {false, "failed", "nonfinite_active_eigenvalue"};
                max_ev = std::max(max_ev, ev[i]);
                min_ev = std::min(min_ev, ev[i]);
            }
            if (!(max_ev > 0.0))
                return {false, "failed", "non_positive_definite_factor"};
            if (!(min_ev > 0.0)) {
                if (min_ev < -1e-10 * max_ev)
                    return {false, "failed", "non_positive_definite_factor"};
                min_ev = max_ev * 1e-300;
            }
            const double cond = std::sqrt(max_ev / min_ev);
            if (!std::isfinite(cond) || cond < 1.0)
                return {false, "failed", "non_positive_definite_factor"};
            size_t rank = 0;
            const double rank_floor = max_ev * 1e-20; // (1e-10)^2
            for (size_t i = 0; i < K; ++i)
                if (ev[i] > rank_floor)
                    ++rank;
            if (rank == 0)
                return {false, "failed", "non_positive_definite_factor"};

            if (!cholesky_lower(a, K, slot.chol.data()))
                return {false, "failed", "non_positive_definite_factor"};
            slot.key = key;
            slot.count = K;
            slot.lags.fill(0);
            for (size_t i = 0; i < K; ++i)
                slot.lags[i] = active_lags[i];
            slot.condition = std::max(1.0, cond);
            slot.effective_rank = rank;
            slot.lambda_abs = lambda_abs;
            factor = &slot;
        }

        if (!factor || factor->count != K ||
            factor->chol.size() < K * K)
            return {false, "failed", "factor_cache_invalid"};

        const cd* const L = factor->chol.data();
        cd* const ytmp = scratch.work.data();
        for (size_t r = 0; r < K; ++r) {
            cd acc = b[r];
            for (size_t c = 0; c < r; ++c)
                acc -= L[r * K + c] * ytmp[c];
            const cd piv = L[r * K + r];
            if (!(std::abs(piv) > 0.0) || !finite_cd(piv))
                return {false, "failed", "nonfinite_solve"};
            ytmp[r] = acc / piv;
            if (!finite_cd(ytmp[r]))
                return {false, "failed", "nonfinite_solve"};
        }
        for (size_t rr = K; rr-- > 0;) {
            cd acc = ytmp[rr];
            for (size_t c = rr + 1; c < K; ++c)
                acc -= std::conj(L[c * K + rr]) * h[c];
            const cd piv = std::conj(L[rr * K + rr]);
            if (!(std::abs(piv) > 0.0) || !finite_cd(piv))
                return {false, "failed", "nonfinite_solve"};
            h[rr] = acc / piv;
            if (!finite_cd(h[rr]))
                return {false, "failed", "nonfinite_solve"};
        }
        if (timings)
            timings->solve_us = elapsed_us_f(t0);
    }

    // ---- 8. dense hull taps (inactive exactly zero) ----------------------
    cf fitted[kMaxTaps];
    for (size_t i = 0; i < hull_width; ++i)
        fitted[i] = cf(0.f, 0.f);
    for (size_t i = 0; i < active_count; ++i) {
        const int64_t l = active_lags[i];
        const int64_t dense = l - hull_start;
        if (dense < 0 || dense >= static_cast<int64_t>(hull_width))
            return {false, "failed", "support_unavailable"};
        fitted[static_cast<size_t>(dense)] =
            cf(static_cast<float>(h[i].real()),
               static_cast<float>(h[i].imag()));
        if (!finite_cf(fitted[static_cast<size_t>(dense)]))
            return {false, "failed", "nonfinite_solve"};
    }

    // ---- 9. frozen-float fit residual over the dense hull ----------------
    double fit_residual = 0.0;
    {
        const auto t0 = Clock::now();
        const cf* const train = scratch.train.data();
        const int64_t train_len_i = static_cast<int64_t>(scratch.train_len);
        const cd* const rot = scratch.cfo_rot.data();
        double num0 = 0.0, num1 = 0.0, num2 = 0.0, num3 = 0.0;
        double den0 = 0.0, den1 = 0.0, den2 = 0.0, den3 = 0.0;
        int64_t m = 0;
        const int64_t limit = (static_cast<int64_t>(M) >= 4) ? (static_cast<int64_t>(M) - 3) : 0;
        for (; m < limit; m += 4) {
            cd yhat0(0.0, 0.0), yhat1(0.0, 0.0), yhat2(0.0, 0.0), yhat3(0.0, 0.0);
            for (size_t d = 0; d < hull_width; ++d) {
                const int64_t lag = hull_start + static_cast<int64_t>(d);
                const cd fd = cd(fitted[d]);
                const int64_t xi0 = m - lag;
                const int64_t xi1 = m + 1 - lag;
                const int64_t xi2 = m + 2 - lag;
                const int64_t xi3 = m + 3 - lag;
                if (xi0 >= 0 && xi0 < train_len_i) yhat0 += fd * cd(train[static_cast<size_t>(xi0)]);
                if (xi1 >= 0 && xi1 < train_len_i) yhat1 += fd * cd(train[static_cast<size_t>(xi1)]);
                if (xi2 >= 0 && xi2 < train_len_i) yhat2 += fd * cd(train[static_cast<size_t>(xi2)]);
                if (xi3 >= 0 && xi3 < train_len_i) yhat3 += fd * cd(train[static_cast<size_t>(xi3)]);
            }
            yhat0 *= std::conj(rot[static_cast<size_t>(m)]);
            yhat1 *= std::conj(rot[static_cast<size_t>(m + 1)]);
            yhat2 *= std::conj(rot[static_cast<size_t>(m + 2)]);
            yhat3 *= std::conj(rot[static_cast<size_t>(m + 3)]);
            const cd obs0 = cd(y[static_cast<size_t>(q + m)]);
            const cd obs1 = cd(y[static_cast<size_t>(q + m + 1)]);
            const cd obs2 = cd(y[static_cast<size_t>(q + m + 2)]);
            const cd obs3 = cd(y[static_cast<size_t>(q + m + 3)]);
            num0 += std::norm(obs0 - yhat0);
            num1 += std::norm(obs1 - yhat1);
            num2 += std::norm(obs2 - yhat2);
            num3 += std::norm(obs3 - yhat3);
            den0 += std::norm(obs0);
            den1 += std::norm(obs1);
            den2 += std::norm(obs2);
            den3 += std::norm(obs3);
        }
        double num = (num0 + num1) + (num2 + num3);
        double den = (den0 + den1) + (den2 + den3);
        for (; m < static_cast<int64_t>(M); ++m) {
            cd yhat(0.0, 0.0);
            for (size_t d = 0; d < hull_width; ++d) {
                const int64_t xi =
                    m - (hull_start + static_cast<int64_t>(d));
                if (xi < 0 || xi >= train_len_i)
                    continue;
                yhat += cd(fitted[d]) *
                        cd(train[static_cast<size_t>(xi)]);
            }
            yhat *= std::conj(rot[static_cast<size_t>(m)]);
            const cd obs = cd(y[static_cast<size_t>(q + m)]);
            num += std::norm(obs - yhat);
            den += std::norm(obs);
        }
        if (!(den > 0.0) || !std::isfinite(num) || !std::isfinite(den)) {
            if (timings)
                timings->fit_check_us = elapsed_us_f(t0);
            return {false, "failed", "nonfinite_fit_residual"};
        }
        fit_residual = num / den;
        if (!std::isfinite(fit_residual)) {
            if (timings)
                timings->fit_check_us = elapsed_us_f(t0);
            return {false, "failed", "nonfinite_fit_residual"};
        }
        if (fit_residual > cfg.fit_residual_max) {
            if (timings)
                timings->fit_check_us = elapsed_us_f(t0);
            return {false, "rejected", "fit_residual_exceeded"};
        }
        if (!(factor->condition < cfg.gain_condition_max)) {
            if (timings)
                timings->fit_check_us = elapsed_us_f(t0);
            return {false, "rejected", "condition_exceeded"};
        }
        if (timings)
            timings->fit_check_us = elapsed_us_f(t0);
    }

    // ---- 10. freeze the model and its fingerprint ------------------------
    model.fit_residual = fit_residual;
    model.lag_lo = hull_start;
    model.tap_count = hull_width;
    model.active_count = active_count;
    for (size_t i = 0; i < active_count; ++i)
        model.active_lags[i] = active_lags[i];
    for (size_t d = 0; d < hull_width; ++d)
        model.taps[d] = fitted[d];
    model.lambda = factor->lambda_abs;
    model.gain_condition = factor->condition;
    model.effective_rank = factor->effective_rank;
    model.training_lo = q;
    model.training_hi = q + static_cast<int64_t>(M);
    model.support_source = "coarse_cir_peak_groups";

    uint64_t id = kFnvOffset;
    hash_u64(id, kHashDomain ^ 0x4d4f4431ull); // "MOD1"
    hash_u64(id, model.impulse_template);
    hash_u64(id, model.cir_repetitions);
    hash_i64(id, model.q);
    hash_double(id, model.cfo_hz);
    hash_i64(id, model.observed_end_sample);
    hash_i64(id, model.lag_lo);
    hash_u64(id, static_cast<uint64_t>(model.tap_count));
    hash_double(id, model.lambda);
    for (size_t i = 0; i < model.tap_count; ++i) {
        hash_float(id, model.taps[i].real());
        hash_float(id, model.taps[i].imag());
    }
    hash_double(id, model.fit_residual);
    hash_double(id, model.gain_condition);
    hash_u64(id, static_cast<uint64_t>(model.active_count));
    for (size_t i = 0; i < model.active_count; ++i)
        hash_i64(id, static_cast<int64_t>(model.active_lags[i]));
    hash_u64(id, model.template_hash);
    hash_u64(id, model.config_hash);
    model.model_id = id;

    return {true, "model_ready", nullptr};
}

} // namespace detail
} // namespace sic
} // namespace openuwb
