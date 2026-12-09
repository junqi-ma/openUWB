/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * S0/S1 preamble-only SIC estimation stage (implementation).
 *
 *   - prepare_sic_core(): template identity, normalized SYNC, the polyphase
 *     table, capacities and the self-energy table.
 *   - estimate_impl()/estimate_model(): strict-prefix detection, CFO, CIR,
 *     path selection, fractional refine, Householder-QR gain fit and the
 *     frozen-model commit gate.
 *
 * Bodies are moved verbatim from uwb_preamble_sic_core.cc; the shared
 * polyphase/linear-algebra/hash primitives now live in the private headers.
 */

#include <openuwb/sic/preamble_sic_core.h>

#include "openuwb/dsp/vec_ops.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>

#include "internal/common_math.h"
#include "internal/linear_algebra.h"
#include "internal/polyphase_delay.h"
#include "preamble_shared.h"

namespace openuwb {
namespace sic {

using detail::qr_factor_rhs;
using detail::qr_solve;

namespace {
constexpr double kMaxGainCond = 1e6;   // commit ceiling on cond2(A), not a pivot ratio
constexpr double kPathPeakFloor = 0.15; // candidate floor vs strongest peak
constexpr size_t kMaxReps = 512;       // confirmed-rep scratch ceiling
constexpr int64_t kCirPre = 4;         // CIR delay range: [-4, post_tail+4)
} // namespace

// ---------------------------------------------------------------------------
// prepare
// ---------------------------------------------------------------------------
bool prepare_sic_core(const SicConfig& cfg,
                      const cplx* sync,
                      size_t sync_len,
                      const cplx* preamble,
                      size_t preamble_len,
                      SicScratch& scratch,
                      std::string* err)
{
    scratch = SicScratch{};
    auto fail = [&](const char* msg) {
        if (err)
            *err = msg;
        scratch = SicScratch{};
        return false;
    };

    if (err)
        err->clear();

    const uint8_t mv = static_cast<uint8_t>(cfg.mode);
    if (mv > 2)
        return fail("invalid mode (not Off/Estimate/Oracle)");
    if (!sync || sync_len == 0 || !preamble || preamble_len == 0)
        return fail("null/empty template");
    if (cfg.samples_per_symbol == 0)
        return fail("samples_per_symbol == 0");
    if (sync_len != cfg.samples_per_symbol)
        return fail("sync_len != samples_per_symbol");
    if (preamble_len < cfg.samples_per_symbol)
        return fail("preamble_len < samples_per_symbol");
    if (cfg.sync_reps == 0)
        return fail("sync_reps == 0");
    if (cfg.coarse_stride == 0)
        return fail("coarse_stride == 0");
    if (cfg.k_paths == 0 || cfg.k_paths > kSicMaxPaths)
        return fail("k_paths out of [1, kSicMaxPaths]");
    if (cfg.fit_reps == 0 || cfg.fit_reps > cfg.sync_reps)
        return fail("fit_reps out of range");
    if (cfg.validation_reps == 0)
        return fail("validation_reps == 0");
    if (cfg.fit_reps > std::numeric_limits<size_t>::max() - cfg.validation_reps)
        return fail("fit_reps + validation_reps overflow");
    if (cfg.fit_reps + cfg.validation_reps > kMaxReps)
        return fail("fit_reps + validation_reps exceeds scratch ceiling");
    if (!std::isfinite(cfg.detect_threshold) || cfg.detect_threshold < 0.0 ||
        cfg.detect_threshold > 1.0)
        return fail("detect_threshold out of [0,1]");
    if (!std::isfinite(cfg.validate_threshold) || cfg.validate_threshold < 0.0 ||
        cfg.validate_threshold > 1.0)
        return fail("validate_threshold out of [0,1]");
    if (!(cfg.sample_rate > 0.0) || !std::isfinite(cfg.sample_rate))
        return fail("sample_rate must be finite and > 0");
    // S1 policy domain: an out-of-domain enum value must fail closed BEFORE any
    // decision depends on it (a switch over it has no default on purpose).
    if (static_cast<uint8_t>(cfg.support_mode) > 1)
        return fail("support_mode out of domain (ConfiguredNominal|ConfirmedLegacy)");
    if (!std::isfinite(cfg.fit_residual_max) || !(cfg.fit_residual_max > 0.0) ||
        !(cfg.fit_residual_max <= 1.0))
        return fail("fit_residual_max out of (0,1]");

    scratch.sync_norm.assign(sync, sync + sync_len);
    double e = 0.0;
    for (size_t i = 0; i < sync_len; ++i) {
        if (!finite_cplx(scratch.sync_norm[i]))
            return fail("sync contains non-finite samples");
        e += std::norm(scratch.sync_norm[i]);
    }
    if (!(e > 0.0) || !std::isfinite(e))
        return fail("sync energy == 0");
    const float inv = static_cast<float>(1.0 / std::sqrt(e));
    for (size_t i = 0; i < sync_len; ++i)
        scratch.sync_norm[i] *= inv;

    scratch.preamble.assign(preamble, preamble + preamble_len);
    for (size_t i = 0; i < preamble_len; ++i) {
        if (!finite_cplx(scratch.preamble[i]))
            return fail("preamble contains non-finite samples");
    }

    // Template identity: FNV-1a-64 over lengths + raw float bytes.  Deterministic
    // across processes (no pointers), so a frozen model's model_id can bind the
    // exact template that produced it.
    {
        uint64_t h = 1469598103934665603ull;
        auto mix = [&h](const void* data, size_t bytes) {
            const uint8_t* p = static_cast<const uint8_t*>(data);
            for (size_t i = 0; i < bytes; ++i) {
                h ^= static_cast<uint64_t>(p[i]);
                h *= 1099511628211ull;
            }
        };
        const uint64_t tag = 0x533154504c415445ull; // "S1TPLATE"
        mix(&tag, sizeof(tag));
        mix(&sync_len, sizeof(sync_len));
        if (sync_len)
            mix(sync, sync_len * sizeof(cplx));
        mix(&preamble_len, sizeof(preamble_len));
        if (preamble_len)
            mix(preamble, preamble_len * sizeof(cplx));
        scratch.template_hash = h;
    }

    // ----- polyphase-upsampled preamble (the one fractional-delay operator) --
    // kPreUpPhases rows of `preamble_len`: row g = template advanced by
    // g/kPreUpPhases of a sample.  Row 0 is the exact integer copy; every other
    // row is the windowed-sinc kernel of that sub-sample phase.  Built once
    // here, never touched in sic_one().
    scratch.pre_up.assign(kPreUpPhases * preamble_len, cplx(0.f, 0.f));
    std::copy(preamble, preamble + preamble_len, scratch.pre_up.begin());
    if (kPreUpPhases > 1) {
        double taps[kInterpTaps];
        std::vector<double> tmp(2 * preamble_len, 0.0);
        for (size_t g = 1; g < kPreUpPhases; ++g) {
            build_phase_taps(taps, g);
            std::fill(tmp.begin(), tmp.end(), 0.0);
            for (size_t p = 0; p < kInterpTaps; ++p) {
                const double tap = taps[p];
                if (tap == 0.0)
                    continue;
                const int64_t shift = static_cast<int64_t>(p) - kInterpHalf;
                // tmp[n] += tap * preamble[n - shift]
                axpy_row(reinterpret_cast<dcp*>(tmp.data()), preamble_len,
                         preamble, preamble_len, -shift, dcp(tap, 0.0));
            }
            cplx* row = scratch.pre_up.data() + g * preamble_len;
            for (size_t i = 0; i < preamble_len; ++i) {
                if (!std::isfinite(tmp[2 * i]) || !std::isfinite(tmp[2 * i + 1]))
                    return fail("polyphase preamble contains non-finite samples");
                row[i] = cplx(static_cast<float>(tmp[2 * i]),
                              static_cast<float>(tmp[2 * i + 1]));
            }
        }
    }

    // Template autocorrelation mainlobe width (first lag where |r| < 0.5 peak).
    scratch.autocorr_half = 1;
    {
        const size_t L = sync_len;
        const size_t mmax = std::min<size_t>(L - 1, 4096);
        for (size_t m = 1; m <= mmax; ++m) {
            dcp acc(0.0, 0.0);
            for (size_t k = 0; k + m < L; ++k)
                acc += dcp(scratch.sync_norm[k + m]) * dcp(scratch.sync_norm[k]);
            const double r = std::abs(acc);
            if (std::isfinite(r) && r < 0.5) {
                scratch.autocorr_half = std::max<size_t>(1, m);
                break;
            }
        }
    }
    scratch.min_spacing = (cfg.path_min_spacing > 0)
        ? cfg.path_min_spacing
        : std::max<size_t>(1, scratch.autocorr_half);

    scratch.sync_len = sync_len;
    scratch.preamble_len = preamble_len;
    scratch.sps = cfg.samples_per_symbol;
    scratch.k_paths = cfg.k_paths;
    scratch.fit_reps = cfg.fit_reps;
    scratch.validation_reps = cfg.validation_reps;
    scratch.post_tail = cfg.post_tail;
    scratch.fit_len = cfg.fit_reps * cfg.samples_per_symbol;
    scratch.work_len = std::max(cfg.fit_reps, cfg.validation_reps) *
                       cfg.samples_per_symbol;
    scratch.cap_region = preamble_len + 2 * cfg.post_tail + 32;

    const size_t M = scratch.work_len;
    const size_t K = cfg.k_paths;
    scratch.A.assign(M * K, dcp(0.0, 0.0));
    scratch.hh_v.assign(M, dcp(0.0, 0.0));
    scratch.hh_b.assign(M, dcp(0.0, 0.0));
    scratch.col.assign(M, dcp(0.0, 0.0));
    scratch.col_f.assign(M, cplx(0.f, 0.f));
    scratch.q_f.assign(M, cplx(0.f, 0.f));
    scratch.col_cache.assign(M * K, dcp(0.0, 0.0));
    scratch.sync_conj_d.resize(sync_len);
    for (size_t i = 0; i < sync_len; ++i)
        scratch.sync_conj_d[i] = dcp(std::conj(scratch.sync_norm[i]));
    scratch.refine_diag = cfg.perf.refine_diag;
    scratch.opt_column_cache = cfg.perf.opt_column_cache;
    scratch.opt_rot_base_cache = cfg.perf.opt_rot_base_cache;
    scratch.opt_recon_cache = cfg.perf.opt_recon_cache;
    scratch.opt_self_energy = cfg.perf.opt_self_energy;
    scratch.opt_incr_resid = cfg.perf.opt_incr_resid;
    scratch.opt_fused_score = cfg.perf.opt_fused_score;
    // CIR delays live in [-kCirPre, post_tail + kCirPre).  One extra bin on
    // the low side covers a -0.5 grid step that floors below the integer tap.
    scratch.self_energy_rel_min = -kCirPre - 1;
    scratch.self_energy_rel_span =
        cfg.post_tail + static_cast<size_t>(2 * kCirPre + 2);
    scratch.self_energy_m = scratch.fit_len;
    if (scratch.opt_self_energy) {
        scratch.self_energy.assign(scratch.self_energy_rel_span * 21u,
                                   std::numeric_limits<double>::quiet_NaN());
    }
    scratch.resid.assign(M, dcp(0.0, 0.0));
    scratch.rot.assign(std::max(M, scratch.cap_region), dcp(0.0, 0.0));
    scratch.rot_f.assign(scratch.cap_region, cplx(0.f, 0.f));
    scratch.rot_base.assign(kRotBlock, cplx(0.f, 0.f));
    scratch.acc.assign(scratch.cap_region, dcp(0.0, 0.0));
    scratch.ihat.assign(scratch.cap_region, cplx(0.f, 0.f));
    const size_t cap_delay = cfg.post_tail + 16;
    scratch.cir.assign(cap_delay, cplx(0.f, 0.f));
    scratch.cir_mag.assign(cap_delay, 0.f);
    scratch.cand_delay.assign(cap_delay, 0);
    scratch.cand_mag.assign(cap_delay, 0.0);

    // Sliding self-energy prefix capacity: cover every lag the detection search
    // can query for THIS (prepare-time) ROI and repetition geometry, i.e. the
    // coarse/fine search over [roi_lo, roi_hi) plus the `rtot` repetition peaks
    // that extend (rtot-1) symbols past the detected origin.  A runtime ROI that
    // exceeds it simply falls back to the per-lag vec_ops self-dot, so the fast
    // path is always safe.  roi_hi <= roi_lo (0 => full window, unknown here)
    // disables the prefix and the core keeps the exact legacy kernel.
    {
        const int64_t rtot =
            static_cast<int64_t>(cfg.fit_reps + cfg.validation_reps);
        const int64_t roi_hi_cfg = (cfg.roi_hi > cfg.roi_lo) ? cfg.roi_hi : 0;
        if (roi_hi_cfg > 0 && rtot > 0) {
            int64_t lag_max = std::max<int64_t>(roi_hi_cfg - 1, cfg.roi_lo);
            lag_max +=
                (rtot - 1) * static_cast<int64_t>(cfg.samples_per_symbol);
            const int64_t need = lag_max + static_cast<int64_t>(sync_len) + 1;
            if (need > 0)
                scratch.energy_prefix.assign(static_cast<size_t>(need), 0.0);
        }
    }

    scratch.orig_sync = sync;
    scratch.orig_preamble = preamble;
    scratch.peak_bytes =
        scratch.sync_norm.size() * sizeof(cplx) +
        scratch.preamble.size() * sizeof(cplx) +
        scratch.pre_up.size() * sizeof(cplx) + scratch.cir.size() * sizeof(cplx) +
        scratch.cir_mag.size() * sizeof(float) + scratch.A.size() * sizeof(dcp) +
        scratch.hh_v.size() * sizeof(dcp) + scratch.hh_b.size() * sizeof(dcp) +
        scratch.col.size() * sizeof(dcp) + scratch.resid.size() * sizeof(dcp) +
        scratch.col_f.size() * sizeof(cplx) + scratch.q_f.size() * sizeof(cplx) +
        scratch.rot.size() * sizeof(dcp) + scratch.acc.size() * sizeof(dcp) +
        scratch.ihat.size() * sizeof(cplx) +
        scratch.rot_f.size() * sizeof(cplx) +
        scratch.rot_base.size() * sizeof(cplx) +
        scratch.cand_delay.size() * sizeof(int64_t) +
        scratch.cand_mag.size() * sizeof(double) +
        scratch.energy_prefix.size() * sizeof(double) +
        scratch.col_cache.size() * sizeof(dcp) +
        scratch.sync_conj_d.size() * sizeof(dcp) +
        scratch.self_energy.size() * sizeof(double);
    scratch.prepared = true;
    return true;
}

namespace detail {

// ---------------------------------------------------------------------------
// estimate_impl: the S1 estimation stage.
//
// STRICT PREFIX: every read of `y` is bounded by `visible_end`:
//   * detect_coarse / detect_fine / walk-back / repetition confirmation use
//     norm_at(), which returns 0 for any d with d+Ls > visible_end;
//   * the |y|^2 prefix is filled only up to visible_end;
//   * CFO uses training repetition pairs only;
//   * the CIR taps require pos+Ls <= min(training_hi, visible_end);
//   * the LS / fractional-refine rows are the first
//     min(fit_reps*sps, visible_end-origin) samples of the training span.
// Nothing here receives the injected comm start.
// ---------------------------------------------------------------------------
void estimate_impl(const cplx* y,
                   size_t n,
                   int64_t visible_end,
                   const SicConfig& cfg,
                   SicScratch& scratch,
                   SicModel& model,
                   SicResult& r)
{
    const size_t Ls = scratch.sync_len;
    const size_t sps = scratch.sps;
    const size_t plen = scratch.preamble_len;
    const cplx* const syncn = scratch.sync_norm.data();
    const cplx* const up = scratch.pre_up.data();
    const size_t K = cfg.k_paths;
    const double fs = cfg.sample_rate;
    const double detect_thr = cfg.detect_threshold;
    const int64_t n_i64 = static_cast<int64_t>(n);

    // A reused scratch must not apply the previous window's training columns.
    scratch.train_rot_ready = false;
    scratch.train_columns_ready = false;

    model.observed_end_sample = visible_end;
    model.nominal_sync_reps = cfg.sync_reps;
    model.samples_per_symbol = sps;
    model.sample_rate = fs;
    model.template_hash = scratch.template_hash;
    model.config_hash = sic_config_hash(cfg);
    r.observed_end_sample = visible_end;

    auto finish = [&](SicState st, const char* status, const char* bypass_reason,
                      const char* reject_reason) {
        model_set_terminal(model, st, status, reject_reason);
        r.state = st;
        r.committed = (st == SicState::Committed);
        r.ambiguous = (st == SicState::Ambiguous);
        r.detected_start = model.origin;
        r.support_lo = model.predicted_support_lo;
        r.support_hi = model.predicted_support_hi;
        r.support_source = model.support_source;
        r.model_id = model.model_id;
        r.fit_residual = model.fit_residual;
        r.training_reps_confirmed = model.training_reps_confirmed;
        r.bypass_reason = bypass_reason;
        r.reject_reason = reject_reason;
    };

    // ---- 0. policy domain checks (fail-closed, before the value is used) ----
    const uint8_t smv = static_cast<uint8_t>(cfg.support_mode);
    if (smv > 1) {
        finish(SicState::Failed, "failed", "invalid_support_mode",
               "invalid_support_mode");
        return;
    }
    if (cfg.observed_end_sample < 0) {
        finish(SicState::Failed, "failed", "invalid_observed_end",
               "invalid_observed_end");
        return;
    }
    if (!std::isfinite(cfg.fit_residual_max) ||
        !(cfg.fit_residual_max > 0.0) || !(cfg.fit_residual_max <= 1.0)) {
        finish(SicState::Failed, "failed", "invalid_fit_residual_max",
               "invalid_fit_residual_max");
        return;
    }
    if (cfg.online_validation_reps > scratch.validation_reps) {
        finish(SicState::Failed, "failed",
               "online_validation_reps_exceeds_prepared",
               "online_validation_reps_exceeds_prepared");
        return;
    }
    // Repetitions whose correlation rows may be counted: the training span, plus
    // (legacy support only) the optional online-validation span.  The estimate
    // itself never uses more than `fit_reps` for CFO/CIR/gain.
    const size_t confirm_reps = (cfg.support_mode == SicSupportMode::ConfirmedLegacy)
        ? cfg.fit_reps + cfg.online_validation_reps
        : cfg.fit_reps;
    if (confirm_reps > kMaxReps) {
        finish(SicState::Failed, "failed", "rep_scratch_exceeds_ceiling",
               "rep_scratch_exceeds_ceiling");
        return;
    }

    // ---- 1. ROI (clipped to the VISIBLE prefix) ----------------------------
    int64_t roi_lo = cfg.roi_lo;
    int64_t roi_hi = cfg.roi_hi;
    if (roi_hi <= roi_lo) {
        roi_lo = 0;
        roi_hi = visible_end;
    }
    roi_hi = std::min<int64_t>(roi_hi, visible_end - static_cast<int64_t>(Ls) + 1);
    roi_lo = std::max<int64_t>(roi_lo, 0);
    r.roi_samples = (roi_hi > roi_lo) ? static_cast<size_t>(roi_hi - roi_lo) : 0;
    const int64_t stride = std::max<int64_t>(1, static_cast<int64_t>(cfg.coarse_stride));

    // |<sync, seg>| / (||seg|| * ||sync||)  (sync_norm has unit energy)
    double* const energy =
        scratch.energy_prefix.empty() ? nullptr : scratch.energy_prefix.data();
    size_t energy_fill = 0;
    auto norm_at = [&](int64_t d, cplx* corr_out) -> double {
        // STRICT PREFIX: the whole correlation row must be visible.
        if (d < 0 || d + static_cast<int64_t>(Ls) > visible_end) {
            if (corr_out)
                *corr_out = cplx(0.f, 0.f);
            return 0.0;
        }
        const cplx* const seg = y + d;
        const unsigned np = static_cast<unsigned>(Ls);
        cplx dot(0.f, 0.f);
        dot = openuwb::dsp::conjugate_dot_cf32(
            seg, syncn, static_cast<std::size_t>(np));
        const size_t ehi = static_cast<size_t>(d) + Ls;
        double e = 0.0;
        if (energy && ehi <= energy_fill) {
            e = std::sqrt(energy[ehi] - energy[static_cast<size_t>(d)]);
        } else {
            cplx self(0.f, 0.f);
            self = openuwb::dsp::conjugate_dot_cf32(
                seg, seg, static_cast<std::size_t>(np));
            e = std::sqrt(static_cast<double>(self.real()));
        }
        if (corr_out)
            *corr_out = dot;
        return (e > 0.0) ? static_cast<double>(std::abs(dot)) / e : 0.0;
    };

    // ---- 2. detect_coarse (public coarse ROI only; no injected-start seed) --
    int64_t coarse_pos = -1;
    double coarse_nrm = 0.0;
    {
        const auto t0 = std::chrono::steady_clock::now();
        if (energy) {
            // STRICT PREFIX: the self-energy prefix may only cover visible IQ.
            energy_fill = std::min<size_t>(scratch.energy_prefix.size() - 1,
                                           static_cast<size_t>(visible_end));
            double acc = 0.0;
            energy[0] = 0.0;
            for (size_t i = 0; i < energy_fill; ++i) {
                const cplx v = y[i];
                acc += static_cast<double>(v.real()) * static_cast<double>(v.real()) +
                       static_cast<double>(v.imag()) * static_cast<double>(v.imag());
                energy[i + 1] = acc;
            }
        }
        for (int64_t d = roi_lo; d < roi_hi; d += stride) {
            const double nrm = norm_at(d, nullptr);
            ++r.coarse_candidates;
            ++r.correlations;
            if (nrm > coarse_nrm) {
                coarse_nrm = nrm;
                coarse_pos = d;
            }
        }
        r.timings.detect_coarse_us = us_since(t0);
    }

    // ---- 2b. detect_fine ---------------------------------------------------
    int64_t detected_start = coarse_pos;
    double peak_norm = coarse_nrm;
    {
        const auto t0 = std::chrono::steady_clock::now();
        if (coarse_pos >= 0) {
            const int64_t lo = std::max(roi_lo, coarse_pos - stride);
            const int64_t hi = std::min(roi_hi, coarse_pos + stride + 1);
            for (int64_t d = lo; d < hi; ++d) {
                const double nrm = norm_at(d, nullptr);
                ++r.fine_candidates;
                ++r.correlations;
                if (nrm > peak_norm) {
                    peak_norm = nrm;
                    detected_start = d;
                }
            }
        }
        r.timings.detect_fine_us = us_since(t0);
    }

    // ---- 2c. period-ambiguity walk-back + snap -----------------------------
    {
        const auto t0 = std::chrono::steady_clock::now();
        if (detected_start >= 0) {
            int64_t origin = detected_start;
            const int64_t floor_lo = std::max<int64_t>(roi_lo, 0);
            while (origin - static_cast<int64_t>(sps) >= floor_lo) {
                const int64_t d = origin - static_cast<int64_t>(sps);
                const double nrm = norm_at(d, nullptr);
                ++r.correlations;
                if (nrm >= detect_thr)
                    origin = d;
                else
                    break;
            }
            const int64_t lo = std::max(roi_lo, origin - stride);
            const int64_t hi = std::min(roi_hi, origin + stride + 1);
            for (int64_t d = lo; d < hi; ++d) {
                const double nrm = norm_at(d, nullptr);
                ++r.fine_candidates;
                ++r.correlations;
                if (nrm > peak_norm) {
                    origin = d;
                    peak_norm = nrm;
                }
            }
            detected_start = origin;
        }
        r.timings.detect_fine_us += us_since(t0);
    }
    if (detected_start < 0 || peak_norm < detect_thr) {
        finish(SicState::Bypassed, "bypassed", "below_detect_threshold",
               "below_detect_threshold");
        return;
    }
    r.detected = true;
    r.detected_start = detected_start;
    model.origin = detected_start;
    model.phase_reference_sample = detected_start;

    // ---- 3. repetition confirmation INSIDE the training span --------------
    // Only repetitions whose correlation row is FULLY inside the visible prefix
    // are counted; a row that would cross the prefix is dropped, never read.
    cplx rep_corr[kMaxReps];
    double rep_norms[kMaxReps];
    size_t confirmed = 0;
    size_t training_confirmed = 0;
    for (size_t k = 0; k < confirm_reps; ++k) {
        const int64_t d = detected_start + static_cast<int64_t>(k * sps);
        cplx c(0.f, 0.f);
        const double nrm = (d + static_cast<int64_t>(Ls) <= visible_end)
            ? norm_at(d, &c)
            : 0.0;
        rep_corr[k] = c;
        rep_norms[k] = nrm;
        ++r.correlations;
        if (nrm >= detect_thr) {
            ++confirmed;
            if (k < cfg.fit_reps)
                ++training_confirmed;
        }
    }
    model.training_reps_confirmed = training_confirmed;
    r.training_reps_confirmed = training_confirmed;
    if (confirmed < 2) {
        finish(SicState::Ambiguous, "ambiguous", "repetition_not_confirmed",
               "repetition_not_confirmed");
        return;
    }
    if (training_confirmed < cfg.fit_reps)
        r.partial = true;

    // ---- 4. cfo (training-span repeated-peak phases only) ------------------
    double cfo = 0.0;
    {
        const auto t0 = std::chrono::steady_clock::now();
        if (cfg.enable_cfo) {
            dcp z(0.0, 0.0);
            size_t cnt = 0;
            const size_t ntrain = cfg.fit_reps;
            const size_t k_lo = (ntrain >= 3) ? 1 : 0;
            for (size_t k = k_lo; k + 1 < ntrain; ++k) {
                if (rep_norms[k] >= detect_thr && rep_norms[k + 1] >= detect_thr) {
                    dcp t = dcp(rep_corr[k + 1]) * std::conj(dcp(rep_corr[k]));
                    const double a = std::abs(t);
                    if (a > 0.0) {
                        z += t / a;
                        ++cnt;
                    }
                }
            }
            if (cnt > 0) {
                const double dphi = std::arg(z);
                cfo = dphi / (2.0 * kPi * static_cast<double>(sps) / fs);
            }
        }
        r.timings.cfo_us = us_since(t0);
    }
    r.cfo_hz = cfo;
    model.cfo_hz = cfo;
    const double w = 2.0 * kPi * cfo / fs;

    // ---- 5. training span (prefix-clipped) --------------------------------
    const int64_t fit_lo = detected_start;
    const int64_t fit_end_ideal = detected_start + static_cast<int64_t>(scratch.fit_len);
    const int64_t fit_end_avail = std::min<int64_t>(fit_end_ideal, visible_end);
    const size_t Mfit = (fit_end_avail > fit_lo)
        ? static_cast<size_t>(fit_end_avail - fit_lo)
        : 0;
    model.training_lo = fit_lo;
    model.training_hi = fit_end_avail;
    model.estimation_ready_sample = fit_end_avail;

    // ---- 5b. cir (taps whose whole row is inside the training span) --------
    const int64_t dmin = -kCirPre;
    const int64_t dmax = static_cast<int64_t>(cfg.post_tail) + kCirPre;
    const size_t nd = static_cast<size_t>(dmax - dmin);
    if (nd > scratch.cir.size()) {
        finish(SicState::Failed, "failed", "capacity_overflow",
               "capacity_overflow");
        return;
    }
    {
        const auto t0 = std::chrono::steady_clock::now();
        for (size_t idx = 0; idx < nd; ++idx) {
            const int64_t pos = detected_start + dmin + static_cast<int64_t>(idx);
            cplx c(0.f, 0.f);
            // STRICT: a CIR tap may not read past the training span or prefix.
            if (pos >= 0 && pos + static_cast<int64_t>(Ls) <= fit_end_avail) {
                dcp acc(0.0, 0.0);
                const dcp* sc = scratch.sync_conj_d.data();
                const cplx* yy = y + pos;
                for (size_t k = 0; k < Ls; ++k)
                    acc += sc[k] * dcp(yy[k]);
                c = cplx(static_cast<float>(acc.real()), static_cast<float>(acc.imag()));
            }
            scratch.cir[idx] = c;
            scratch.cir_mag[idx] = static_cast<float>(std::abs(c));
        }
        r.timings.cir_us = us_since(t0);
    }

    // ---- 6. path_select ----------------------------------------------------
    double tau_abs[kSicMaxPaths];
    size_t nsel = 0;
    {
        const auto t0 = std::chrono::steady_clock::now();
        size_t nc = 0;
        for (size_t i = 1; i + 1 < nd; ++i) {
            const double m = scratch.cir_mag[i];
            if (m > scratch.cir_mag[i - 1] && m >= scratch.cir_mag[i + 1]) {
                scratch.cand_delay[nc] = static_cast<int64_t>(i);
                scratch.cand_mag[nc] = m;
                ++nc;
            }
        }
        for (size_t a = 0; a < nc; ++a) {
            size_t bi = a;
            for (size_t b = a + 1; b < nc; ++b)
                if (scratch.cand_mag[b] > scratch.cand_mag[bi])
                    bi = b;
            if (bi != a) {
                std::swap(scratch.cand_mag[a], scratch.cand_mag[bi]);
                std::swap(scratch.cand_delay[a], scratch.cand_delay[bi]);
            }
        }
        r.n_path_candidates = nc;
        double mmax = 0.0;
        for (size_t i = 0; i < nd; ++i)
            mmax = std::max(mmax, static_cast<double>(scratch.cir_mag[i]));
        const double floor = kPathPeakFloor * mmax;
        const size_t spacing = scratch.min_spacing;
        int64_t sel_idx[kSicMaxPaths];
        for (size_t c = 0; c < nc && nsel < K; ++c) {
            if (scratch.cand_mag[c] < floor)
                continue;
            bool ok = true;
            for (size_t s = 0; s < nsel; ++s) {
                const int64_t diff = scratch.cand_delay[c] - sel_idx[s];
                const int64_t ad = diff < 0 ? -diff : diff;
                if (ad < static_cast<int64_t>(spacing)) {
                    ok = false;
                    break;
                }
            }
            if (!ok)
                continue;
            sel_idx[nsel] = scratch.cand_delay[c];
            tau_abs[nsel] =
                static_cast<double>(detected_start + dmin + scratch.cand_delay[c]);
            ++nsel;
        }
        r.timings.path_select_us = us_since(t0);
    }
    if (nsel == 0) {
        finish(SicState::Failed, "failed", "no_paths", "no_paths");
        return;
    }
    r.n_paths = nsel;
    r.n_taus = nsel;
    for (size_t k = 0; k < nsel; ++k)
        r.taus[k] = tau_abs[k];

    // ---- 7. support: PREDICTED (nominal) vs CONFIRMED (legacy) -------------
    // The nominal prediction uses only the PUBLIC profile (configured sync_reps,
    // sps, post_tail) and the detected origin.  It is deliberately NOT clamped
    // to the confirmed repetition count, and it is NOT a measured 64-SYNC
    // boundary (support_source says so).
    if (cfg.support_mode == SicSupportMode::ConfiguredNominal) {
        model.predicted_support_lo = std::max<int64_t>(0, detected_start);
        const int64_t nominal_hi = detected_start +
            static_cast<int64_t>(cfg.sync_reps) * static_cast<int64_t>(sps) +
            static_cast<int64_t>(cfg.post_tail);
        model.predicted_support_hi = std::min<int64_t>(n_i64, nominal_hi);
        model.support_source = "configured_nominal_prediction";
    } else {
        model.predicted_support_lo = std::max<int64_t>(0, detected_start);
        const int64_t legacy_hi = detected_start +
            static_cast<int64_t>(confirmed) * static_cast<int64_t>(sps) +
            static_cast<int64_t>(cfg.post_tail);
        model.predicted_support_hi = std::min<int64_t>(n_i64, legacy_hi);
        model.support_source = "confirmed_repetition_legacy";
        if (confirmed < confirm_reps)
            r.partial = true;
    }
    r.support_lo = model.predicted_support_lo;
    r.support_hi = model.predicted_support_hi;

    // ---- 7b. permitted cancellation region + sub_roi overlap gate ----------
    int64_t sub_lo = 0;
    int64_t sub_hi = 0;
    if (cfg.sub_roi_hi > cfg.sub_roi_lo) {
        const int64_t lo = std::max<int64_t>(model.predicted_support_lo, cfg.sub_roi_lo);
        const int64_t hi = std::min<int64_t>(model.predicted_support_hi, cfg.sub_roi_hi);
        const int64_t overlap = (hi > lo) ? (hi - lo) : 0;
        r.sub_overlap = overlap;
        const int64_t need = std::max<int64_t>(
            1, static_cast<int64_t>(cfg.sub_min_overlap));
        if (overlap < need) {
            finish(SicState::Bypassed, "bypassed", "outside_sensing_roi",
                   "outside_sensing_roi");
            return;
        }
        sub_lo = lo;
        sub_hi = hi;
    } else {
        r.sub_overlap = -1;
        // The legacy mask is the predicted support ∩ the search ROI clipped to
        // the window.
        //   * ConfiguredNominal uses the CONFIGURED public ROI (the sensing
        //     processing region), NOT the prefix-clipped detection ROI: the
        //     cancellation region must not inherit the visibility clip, or the
        //     un-observed part of the preamble could never be cleaned.
        //   * ConfirmedLegacy reproduces S0 byte-for-byte, including its
        //     n-Ls+1 correlation-row clip of a configured search ROI.
        const bool roi_set = (cfg.roi_hi > cfg.roi_lo);
        int64_t mask_hi = n_i64;
        if (cfg.support_mode == SicSupportMode::ConfirmedLegacy && roi_set)
            mask_hi = roi_hi; // S0 clipped search ROI
        else if (roi_set)
            mask_hi = std::min<int64_t>(cfg.roi_hi, n_i64);
        sub_lo = std::max<int64_t>(
            0, std::max<int64_t>(model.predicted_support_lo,
                                 std::max<int64_t>(cfg.roi_lo, 0)));
        sub_hi = std::min<int64_t>(mask_hi, model.predicted_support_hi);
    }
    model.sub_lo = sub_lo;
    model.sub_hi = std::max<int64_t>(sub_lo, sub_hi);

    // ---- 8. fractional_refine (training rows only) -------------------------
    dcp h[kSicMaxPaths];
    for (size_t k = 0; k < nsel; ++k)
        h[k] = dcp(0.0, 0.0);
    double cond = 0.0;
    if (Mfit < nsel) {
        finish(SicState::Failed, "failed", "training_window_unavailable",
               "training_window_unavailable");
        return;
    }
    // The self-energy table is a function of the template and fit_len only.
    // Fill it outside the refine timer so the one-time cost is not reported
    // as a per-window search cost.  Warmup windows absorb it.
    if (cfg.enable_fractional && Mfit >= nsel && scratch.opt_self_energy &&
        !scratch.self_energy_ready && Mfit == scratch.self_energy_m)
        fill_self_energy_table(scratch, up, plen);
    if (cfg.enable_fractional && Mfit >= nsel) {
        const bool diag = scratch.refine_diag;
        const auto t0 = std::chrono::steady_clock::now();
        auto add_us = [&](uint64_t& slot,
                          const std::chrono::steady_clock::time_point& ts) {
            if (diag)
                slot += us_since(ts);
        };
        // Phase frame: p = abs - phase_reference (= origin), so the fitted gains
        // are already in the frozen model's frame.
        const int64_t rot_idx0 = fit_lo - model.phase_reference_sample;
        {
            const auto ts = std::chrono::steady_clock::now();
            fill_rot(scratch.rot.data(), Mfit, rot_idx0, w);
            add_us(r.timings.refine_init_rot_us, ts);
        }
        scratch.train_rot_ready = true;
        scratch.train_rot_idx0 = rot_idx0;
        scratch.train_rot_count = Mfit;
        scratch.train_rot_w = w;
        const size_t work_stride = scratch.work_len;
        const bool use_cache = scratch.opt_column_cache &&
                               scratch.col_cache.size() >= nsel * work_stride;
        dcp* const cache = scratch.col_cache.data();
        {
            const auto ts = std::chrono::steady_clock::now();
            for (size_t k = 0; k < nsel; ++k) {
                if (use_cache) {
                    // Build into col, then copy.  A is overwritten by QR;
                    // the cache is not.  The bytes written to A match a direct
                    // build_column into A.
                    build_column(scratch.col.data(), Mfit, up, plen, fit_lo,
                                 tau_abs[k], scratch.rot.data());
                    std::memcpy(cache + k * work_stride, scratch.col.data(),
                                Mfit * sizeof(dcp));
                    std::memcpy(scratch.A.data() + k * Mfit, scratch.col.data(),
                                Mfit * sizeof(dcp));
                } else {
                    build_column(scratch.A.data() + k * Mfit, Mfit, up, plen,
                                 fit_lo, tau_abs[k], scratch.rot.data());
                }
            }
            add_us(r.timings.refine_init_columns_us, ts);
        }
        if (use_cache) {
            scratch.train_columns_ready = true;
            scratch.train_col_m = Mfit;
            scratch.train_col_k = nsel;
        }
        for (size_t m = 0; m < Mfit; ++m)
            scratch.hh_b[m] = dcp(y[fit_lo + static_cast<int64_t>(m)]);
        bool qr_ok = false;
        {
            const auto ts = std::chrono::steady_clock::now();
            qr_ok = qr_factor_rhs(scratch.A.data(), Mfit, nsel,
                                  scratch.hh_b.data(), scratch.hh_v.data()) &&
                    qr_solve(scratch.A.data(), Mfit, nsel, scratch.hh_b.data(), h);
            add_us(r.timings.refine_init_qr_us, ts);
        }
        if (qr_ok) {
            cplx* const colf = scratch.col_f.data();
            cplx* const qf = scratch.q_f.data();
            const unsigned np = static_cast<unsigned>(Mfit);
            const bool fused = scratch.opt_fused_score;
            r.timings.refine_k = static_cast<uint32_t>(nsel);
            r.timings.refine_m = static_cast<uint32_t>(Mfit);
            r.timings.refine_candidates =
                static_cast<uint32_t>(nsel * 21u);
            // Leave-one-out residual, derotation, 21-point score, then (when
            // the cache is on) rebuild only the column whose delay just changed.
            // Path order is the original order.  Rtot != nullptr selects the
            // E1 incremental update; the default passes nullptr and subtracts
            // cached columns in the original j order.
            auto search_one = [&](size_t k, dcp* Rtot) {
                {
                    const auto ts = diag ? std::chrono::steady_clock::now()
                                         : t0;
                    for (size_t m = 0; m < Mfit; ++m) {
                        const dcp ro = scratch.rot[m];
                        const dcp rv = scratch.resid[m];
                        qf[m] = cplx(
                            static_cast<float>(ro.real() * rv.real() +
                                               ro.imag() * rv.imag()),
                            static_cast<float>(ro.real() * rv.imag() -
                                               ro.imag() * rv.real()));
                    }
                    add_us(r.timings.refine_derot_us, ts);
                }
                double best_tau = tau_abs[k];
                double best_score = -1.0;
                const double rel_int =
                    tau_abs[k] - static_cast<double>(fit_lo);
                const bool rel_is_int =
                    std::isfinite(rel_int) && (rel_int == std::floor(rel_int));
                int64_t rel_index = -1;
                // Template stamp plus training length.  The per-delta geometry
                // check is inside the loop: an integer relative delay is not
                // enough, because fit_lo+delta can round the phase coefficients.
                const bool table_ok =
                    rel_is_int && scratch.self_energy_ready &&
                    Mfit == scratch.self_energy_m && !fused &&
                    up == scratch.self_energy_up &&
                    plen == scratch.self_energy_plen &&
                    scratch.template_hash == scratch.self_energy_template_hash;
                if (table_ok) {
                    rel_index = static_cast<int64_t>(rel_int) -
                                scratch.self_energy_rel_min;
                    if (rel_index < 0 ||
                        static_cast<size_t>(rel_index) >=
                            scratch.self_energy_rel_span)
                        rel_index = -1;
                }
                const double rel0 =
                    (rel_index >= 0)
                        ? static_cast<double>(scratch.self_energy_rel_min +
                                              rel_index)
                        : 0.0;
                for (int oi = 0; oi <= 20; ++oi) {
                    const double delta = -0.5 + 0.05 * static_cast<double>(oi);
                    const auto tc = diag ? std::chrono::steady_clock::now()
                                         : t0;
                    build_shifted_f(colf, Mfit, up, plen, fit_lo,
                                    tau_abs[k] + delta);
                    add_us(r.timings.refine_candidate_us, tc);
                    cplx num(0.f, 0.f);
                    double den = 0.0;
                    if (fused) {
                        const auto tp = diag ? std::chrono::steady_clock::now()
                                             : t0;
                        float nr = 0.f, ni = 0.f, en = 0.f;
                        for (size_t m = 0; m < Mfit; ++m) {
                            const float ur = colf[m].real();
                            const float ui = colf[m].imag();
                            const float qr = qf[m].real();
                            const float qi = qf[m].imag();
                            nr += ur * qr + ui * qi;
                            ni += ur * qi - ui * qr;
                            en += ur * ur + ui * ui;
                        }
                        num = cplx(nr, ni);
                        den = static_cast<double>(en);
                        add_us(r.timings.refine_project_us, tp);
                        ++r.timings.refine_self_energy_misses;
                    } else {
                        const auto tp = diag ? std::chrono::steady_clock::now()
                                             : t0;
                        num = openuwb::dsp::conjugate_dot_cf32(
                            colf, qf, static_cast<std::size_t>(np));
                        add_us(r.timings.refine_project_us, tp);
                        if (rel_index >= 0 &&
                            self_energy_column_matches(fit_lo, rel0, tau_abs[k],
                                                       delta, Mfit, plen)) {
                            const double e = scratch.self_energy[
                                static_cast<size_t>(rel_index) * 21u +
                                static_cast<size_t>(oi)];
                            // Only a positive finite entry matches the live
                            // `den > 0` gate.  A non-positive or non-finite
                            // entry is a miss and falls through to vec_ops.
                            // Geometry mismatch also falls through, even when
                            // the old integer-rel rule would have hit.
                            if (std::isfinite(e) && e > 0.0) {
                                den = e;
                                ++r.timings.refine_self_energy_hits;
                            }
                        }
                        if (!(den > 0.0)) {
                            const auto te = diag ? std::chrono::steady_clock::now()
                                                 : t0;
                            cplx self(0.f, 0.f);
                            self = openuwb::dsp::conjugate_dot_cf32(
                                colf, colf, static_cast<std::size_t>(np));
                            den = static_cast<double>(self.real());
                            add_us(r.timings.refine_self_energy_us, te);
                            ++r.timings.refine_self_energy_misses;
                        }
                    }
                    const double score =
                        (den > 0.0) ? std::norm(dcp(num)) / den : 0.0;
                    if (score > best_score) {
                        best_score = score;
                        best_tau = tau_abs[k] + delta;
                    }
                }
                tau_abs[k] = best_tau;
                if (!use_cache)
                    return;
                if (Rtot) {
                    const dcp* oldc = cache + k * work_stride;
                    for (size_t m = 0; m < Mfit; ++m)
                        Rtot[m] += h[k] * oldc[m];
                }
                build_column(scratch.col.data(), Mfit, up, plen, fit_lo,
                             tau_abs[k], scratch.rot.data());
                std::memcpy(cache + k * work_stride, scratch.col.data(),
                            Mfit * sizeof(dcp));
                ++r.timings.refine_rebuilds;
                if (Rtot) {
                    for (size_t m = 0; m < Mfit; ++m)
                        Rtot[m] -= h[k] * scratch.col[m];
                }
            };
            const bool incr = scratch.opt_incr_resid && use_cache;
            if (incr) {
                // E1: one total residual, then add the held-out column back.
                // Summation order differs from the leave-one-out subtract.
                dcp* Rtot = scratch.A.data();
                {
                    const auto ts = diag ? std::chrono::steady_clock::now()
                                         : t0;
                    for (size_t m = 0; m < Mfit; ++m)
                        Rtot[m] = dcp(y[fit_lo + static_cast<int64_t>(m)]);
                    for (size_t j = 0; j < nsel; ++j) {
                        const dcp* col = cache + j * work_stride;
                        for (size_t m = 0; m < Mfit; ++m)
                            Rtot[m] -= h[j] * col[m];
                    }
                    add_us(r.timings.refine_resid_us, ts);
                }
                for (size_t k = 0; k < nsel; ++k) {
                    const auto ts = diag ? std::chrono::steady_clock::now()
                                         : t0;
                    const dcp* colk = cache + k * work_stride;
                    for (size_t m = 0; m < Mfit; ++m)
                        scratch.resid[m] = Rtot[m] + h[k] * colk[m];
                    if (nsel > 0)
                        r.timings.refine_cache_hits +=
                            static_cast<uint32_t>(nsel - 1);
                    add_us(r.timings.refine_resid_us, ts);
                    search_one(k, Rtot);
                }
            } else {
                for (size_t k = 0; k < nsel; ++k) {
                    const auto ts = diag ? std::chrono::steady_clock::now()
                                         : t0;
                    for (size_t m = 0; m < Mfit; ++m)
                        scratch.resid[m] =
                            dcp(y[fit_lo + static_cast<int64_t>(m)]);
                    for (size_t j = 0; j < nsel; ++j) {
                        if (j == k)
                            continue;
                        if (use_cache) {
                            const dcp* col = cache + j * work_stride;
                            for (size_t m = 0; m < Mfit; ++m)
                                scratch.resid[m] -= h[j] * col[m];
                            ++r.timings.refine_cache_hits;
                        } else {
                            build_column(scratch.col.data(), Mfit, up, plen,
                                         fit_lo, tau_abs[j], scratch.rot.data());
                            for (size_t m = 0; m < Mfit; ++m)
                                scratch.resid[m] -= h[j] * scratch.col[m];
                            ++r.timings.refine_cache_misses;
                            ++r.timings.refine_rebuilds;
                        }
                    }
                    add_us(r.timings.refine_resid_us, ts);
                    search_one(k, nullptr);
                }
            }
        }
        r.timings.fractional_refine_us = us_since(t0);
    }

    // ---- 9a. matrix_build --------------------------------------------------
    {
        const auto t0 = std::chrono::steady_clock::now();
        const int64_t rot_idx0 = fit_lo - model.phase_reference_sample;
        const bool reuse = scratch.opt_column_cache &&
                           scratch.train_columns_ready &&
                           scratch.train_rot_ready &&
                           scratch.train_col_m == Mfit &&
                           scratch.train_col_k == nsel &&
                           scratch.train_rot_count == Mfit &&
                           scratch.train_rot_idx0 == rot_idx0 &&
                           scratch.train_rot_w == w;
        if (!reuse)
            fill_rot(scratch.rot.data(), Mfit, rot_idx0, w);
        const size_t work_stride = scratch.work_len;
        for (size_t k = 0; k < nsel; ++k) {
            if (reuse) {
                std::memcpy(scratch.A.data() + k * Mfit,
                            scratch.col_cache.data() + k * work_stride,
                            Mfit * sizeof(dcp));
                ++r.timings.refine_cache_hits;
            } else {
                build_column(scratch.A.data() + k * Mfit, Mfit, up, plen,
                             fit_lo, tau_abs[k], scratch.rot.data());
            }
        }
        for (size_t m = 0; m < Mfit; ++m)
            scratch.hh_b[m] = dcp(y[fit_lo + static_cast<int64_t>(m)]);
        r.timings.matrix_build_us = us_since(t0);
    }

    // ---- 9b. gain_fit (Householder QR; cond2(A) from the SVD of R) ---------
    bool basis_finite = true;
    {
        const auto t0 = std::chrono::steady_clock::now();
        for (size_t k = 0; k < nsel * Mfit; ++k) {
            if (!std::isfinite(scratch.A[k].real()) ||
                !std::isfinite(scratch.A[k].imag())) {
                basis_finite = false;
                break;
            }
        }
        const bool solve_ok = detail::qr_cond_solve(
            scratch.A.data(), Mfit, nsel, scratch.hh_b.data(), h,
            scratch.hh_v.data(), &cond);
        r.gain_condition = solve_ok ? cond : 0.0;
        r.timings.gain_fit_us = us_since(t0);
        if (!solve_ok || !basis_finite) {
            finish(SicState::Failed, "failed", "gain_fit_failed", "gain_fit_failed");
            return;
        }
    }

    // ---- 10. FREEZE the model (all fields below are immutable afterwards) --
    model.n_paths = nsel;
    model.gain_condition = cond;
    for (size_t k = 0; k < nsel; ++k) {
        model.tau_abs[k] = tau_abs[k];
        model.gain[k] = cplx(static_cast<float>(h[k].real()),
                             static_cast<float>(h[k].imag()));
    }
    model.origin = detected_start;
    model.phase_reference_sample = detected_start;
    r.n_taus = nsel;
    for (size_t k = 0; k < nsel; ++k)
        r.taus[k] = tau_abs[k];

    // fit_residual = normalized TRAINING-region residual of the FROZEN (float)
    // model, i.e. exactly what apply will subtract over the training span.
    {
        const auto t0 = std::chrono::steady_clock::now();
        double e_num = 0.0;
        double e_den = 0.0;
        if (Mfit > 0 &&
            !reconstruct_region(fit_lo, Mfit, model, up, plen, scratch,
                                scratch.ihat.data())) {
            finish(SicState::Failed, "failed", "capacity_overflow",
                   "capacity_overflow");
            return;
        }
        for (size_t m = 0; m < Mfit; ++m) {
            const int64_t abs_idx = fit_lo + static_cast<int64_t>(m);
            const dcp d = dcp(y[abs_idx]) - dcp(scratch.ihat[m]);
            e_num += std::norm(d);
            e_den += std::norm(dcp(y[abs_idx]));
        }
        model.fit_residual = (e_den > 0.0) ? (e_num / e_den) : 0.0;
        r.fit_residual = model.fit_residual;
        r.timings.model_prepare_us = us_since(t0);
    }

    // ---- 11. commit gate ---------------------------------------------------
    bool commit = true;
    const char* reject = nullptr;
    {
        const auto t0 = std::chrono::steady_clock::now();
        // finite parameters
        bool finite_ok = std::isfinite(cond) && std::isfinite(model.cfo_hz) &&
                         std::isfinite(model.fit_residual);
        for (size_t k = 0; k < nsel && finite_ok; ++k)
            finite_ok = std::isfinite(model.tau_abs[k]) && finite_cplx(model.gain[k]);
        if (!finite_ok) {
            commit = false;
            reject = "non_finite_model";
        } else if (!(cond < kMaxGainCond)) {
            commit = false;
            reject = "gain_condition_too_high";
        } else if (cfg.support_mode == SicSupportMode::ConfiguredNominal &&
                   !(model.fit_residual <= cfg.fit_residual_max)) {
            // Default S1 gate: no holdout wait, only the training fit quality.
            commit = false;
            reject = "fit_residual_high";
        }
        if (commit && cfg.online_validation_reps > 0) {
            // EXPLICIT conservative mode: the S0 disjoint-holdout residual gate
            // over [origin+fit_reps*sps, +online_validation_reps*sps).  It must
            // also be inside the VISIBLE prefix (online, not retrospective).
            const int64_t hstart = detected_start + static_cast<int64_t>(scratch.fit_len);
            const int64_t hend = hstart +
                static_cast<int64_t>(cfg.online_validation_reps * sps);
            if (hend > visible_end) {
                r.residual_corr = std::numeric_limits<double>::quiet_NaN();
                commit = false;
                reject = "validation_window_unavailable";
            } else {
                const size_t Mv = static_cast<size_t>(hend - hstart);
                bool ok = reconstruct_region(hstart, Mv, model, up, plen, scratch,
                                             scratch.ihat.data());
                if (!ok) {
                    commit = false;
                    reject = "validation_reconstruction_overflow";
                } else {
                    double e_in = 0.0;
                    for (size_t m = 0; m < Mv; ++m) {
                        const int64_t abs_idx = hstart + static_cast<int64_t>(m);
                        scratch.resid[m] = dcp(y[abs_idx]) - dcp(scratch.ihat[m]);
                        e_in += std::norm(scratch.resid[m]);
                    }
                    fill_rot(scratch.rot.data(), Mv,
                             hstart - model.phase_reference_sample, w);
                    build_column(scratch.col.data(), Mv, up, plen, hstart,
                                 static_cast<double>(detected_start),
                                 scratch.rot.data());
                    dcp num(0.0, 0.0);
                    double ec = 0.0;
                    for (size_t m = 0; m < Mv; ++m) {
                        num += std::conj(scratch.col[m]) * scratch.resid[m];
                        ec += std::norm(scratch.col[m]);
                    }
                    const double den = std::sqrt(e_in) * std::sqrt(ec);
                    const double rc = (den > 0.0) ? std::abs(num) / den : 1.0;
                    r.residual_corr = rc;
                    if (!(rc < cfg.validate_threshold)) {
                        commit = false;
                        reject = "holdout_residual_high";
                    }
                }
            }
        } else if (cfg.online_validation_reps == 0) {
            // Not evaluated by design in the default path.
            r.residual_corr = std::numeric_limits<double>::quiet_NaN();
        }
        r.timings.validate_commit_us = us_since(t0);
    }

    if (!commit) {
        finish(SicState::Bypassed, "bypassed", "not_committed",
               reject ? reject : "not_committed");
        return;
    }
    finish(SicState::Committed, "model_ready", nullptr, nullptr);
}

} // namespace detail

using detail::estimate_impl;

bool estimate_model(const cplx* y,
                    size_t n,
                    int64_t observed_end,
                    const SicTemplates& templates,
                    const SicConfig& cfg,
                    SicScratch& scratch,
                    SicModel& model,
                    SicTimings* timings,
                    SicResult* diag)
{
    model = SicModel{};
    model.status = "not_estimated";
    model.state = SicState::Failed;
    if (timings)
        *timings = SicTimings{};
    if (!y || n == 0) {
        model.reason = "invalid_input";
        model.model_id = sic_model_hash(model);
        return false;
    }
    if (!scratch.prepared) {
        model.reason = "not_prepared";
        model.model_id = sic_model_hash(model);
        return false;
    }
    if (templates.sync != scratch.orig_sync ||
        templates.preamble != scratch.orig_preamble ||
        templates.sync_len != scratch.sync_len ||
        templates.preamble_len != scratch.preamble_len ||
        cfg.samples_per_symbol != scratch.sps || cfg.k_paths != scratch.k_paths ||
        cfg.fit_reps != scratch.fit_reps ||
        cfg.validation_reps != scratch.validation_reps ||
        cfg.post_tail != scratch.post_tail) {
        model.reason = "template_or_geometry_mismatch";
        model.model_id = sic_model_hash(model);
        return false;
    }
    const uint8_t mv = static_cast<uint8_t>(cfg.mode);
    if (mv > 2) {
        model.reason = "invalid_mode";
        model.model_id = sic_model_hash(model);
        return false;
    }
    if (cfg.mode == SicMode::Off) {
        model.state = SicState::Bypassed;
        model.status = "bypassed";
        model.reason = "mode_off";
        model.model_id = sic_model_hash(model);
        return true;
    }
    if (cfg.mode == SicMode::Oracle) {
        model.state = SicState::Failed;
        model.status = "failed";
        model.reason = "oracle_bypasses_estimation";
        model.model_id = sic_model_hash(model);
        return true;
    }
    if (!(cfg.detect_threshold > 0.0) || !(cfg.validate_threshold > 0.0)) {
        model.state = SicState::Failed;
        model.status = "failed";
        model.reason = !(cfg.detect_threshold > 0.0)
            ? "uncalibrated_detect_threshold"
            : "uncalibrated_validate_threshold";
        model.model_id = sic_model_hash(model);
        return true;
    }
    const int64_t visible_end = resolve_visible_end(n, observed_end);
    if (visible_end < 0) {
        model.state = SicState::Failed;
        model.status = "failed";
        model.reason = "invalid_observed_end";
        model.model_id = sic_model_hash(model);
        return true;
    }

    SicResult local;
    reset_result(local, nullptr, nullptr);
    local.observed_end_sample = visible_end;
    estimate_impl(y, n, visible_end, cfg, scratch, model, local);
    if (timings)
        *timings = local.timings;
    if (diag) {
        cplx* o = diag->out;
        cplx* ih = diag->i_hat;
        *diag = local;
        diag->out = o;
        diag->i_hat = ih;
    }
    return true;
}

} // namespace sic
} // namespace openuwb
