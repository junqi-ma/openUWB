// SPDX-License-Identifier: GPL-3.0-or-later
#include "sync/cfo_estimator.h"
#include "demodulator_internal.h"
#include "sync/sfd_locator.h"
#include "bpm/bpm_correlator.h"
#include "sync/timing_sync.h"
#include "internal/execution_plan.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace openuwb::hrp::rx {

using StageClock = demodulator_detail::StageClock;
using RotationStepResult = demodulator_detail::RotationStepResult;
using SyncBootstrapState = demodulator_detail::SyncBootstrapState;
using SfdAnchorConfig = demodulator_detail::SfdAnchorConfig;

namespace {

// The derotation kernels (the vector block form and the legacy recurrence)
// restart their phase from the FIRST sample of the requested range, so two
// overlapping rotations started at different origins differ by up to ~2e-5.
// Rounding every rotation outward to the kernel's 1024-sample absolute block
// grid makes each output sample a pure function of its index, which is what
// lets the SFD stage extend its coverage incrementally without perturbing the
// bits it has already rotated.
constexpr size_t kRotationAlign = 1024;

SampleRange align_rotation_range(const SampleRange& range, size_t n)
{
    if (range.empty())
        return range;
    SampleRange aligned = range;
    aligned.lo = (aligned.lo / kRotationAlign) * kRotationAlign;
    const size_t hi_up =
        ((aligned.hi + kRotationAlign - 1) / kRotationAlign) * kRotationAlign;
    aligned.hi = std::min(n, hi_up);
    return aligned;
}

RotationStepResult rotate_window_range(
    const std::complex<float>* rx,
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    double cfo_hz,
    const SampleRange& range,
    uint32_t kernel_flag,
    const WorkSampleProvider* provider,
    DemodWorkspace& workspace,
    DemodResult& res)
{
    RotationStepResult step;
    const SampleRange aligned = align_rotation_range(range, n);
    if (provider)
        provider->ensure(aligned.lo, aligned.hi);
    derotate_cfo_range(rx, n, profile, cfo_hz, aligned.lo, aligned.hi,
                       workspace, step.rotate_us, step.kernel);
    res.stage_cfo_rotate_us += step.rotate_us;
    res.stage_cfo_rotation_kernels |= (step.kernel ? kernel_flag : 0u);
    res.stage_cfo_rotated_samples += aligned.size();
    ++res.stage_cfo_rotation_passes;
    return step;
}

uint64_t ensure_derotated_range(
    const std::complex<float>* rx,
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    double cfo_hz,
    int64_t req_lo,
    int64_t req_hi,
    SyncBootstrapState& sync_state,
    DemodWorkspace& workspace,
    DemodResult& res)
{
    // `span.range` is the contract "every sample in this interval is already
    // derotated with `cfo_hz`/origin".  It must therefore stay a single,
    // CONTIGUOUS interval: growing it across an unrotated gap would let a
    // later caller read stale samples.  The incremental merge below is only
    // valid when `req` overlaps or adjoins the span; a disjoint request is
    // handled as a fresh span instead of a union.
    const SampleRange req =
        align_rotation_range(clamp_sample_range(req_lo, req_hi, n), n);
    if (req.empty())
        return 0;
    DerotatedSpan& span = sync_state.derotated_span;
    const bool compatible =
        span.valid && span.cfo_hz == cfo_hz && span.phase_origin_sample == 0;
    const bool disjoint =
        !compatible || req.hi < span.range.lo || req.lo > span.range.hi;
    uint64_t total_us = 0;
    if (disjoint) {
        // Rotate the request on its own and replace the span.  Re-anchoring
        // (rather than bridging the gap) keeps the invariant exact and avoids
        // rotating samples no stage is going to read.
        const RotationStepResult step = rotate_window_range(
            rx, n, profile, cfo_hz, req, 2u, sync_state.provider, workspace, res);
        total_us += step.rotate_us;
        span = DerotatedSpan{req, cfo_hz, 0, true};
        return total_us;
    }
    if (span.range.covers(req))
        return 0;
    if (req.lo < span.range.lo) {
        const SampleRange gap{req.lo, std::min(req.hi, span.range.lo)};
        if (!gap.empty())
            total_us += rotate_window_range(
                rx, n, profile, cfo_hz, gap, 2u, sync_state.provider, workspace, res).rotate_us;
    }
    if (req.hi > span.range.hi) {
        const SampleRange gap{std::max(req.lo, span.range.hi), req.hi};
        if (!gap.empty())
            total_us += rotate_window_range(
                rx, n, profile, cfo_hz, gap, 2u, sync_state.provider, workspace, res).rotate_us;
    }
    span.range.lo = std::min(span.range.lo, req.lo);
    span.range.hi = std::max(span.range.hi, req.hi);
    return total_us;
}

bool search_sfd_with_wide_rescue(
    const std::complex<float>* rx,
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const std::vector<int8_t>& sfd_seq,
    const std::vector<std::complex<float>>& template_wf,
    size_t sfd_len,
    SyncBootstrapState& sync_state,
    DemodWorkspace& workspace,
    DemodResult& res)
{
    (void)sfd_len;
    return locate_sfd(
        workspace.derotated.data(), n, profile, res.timing, sfd_seq, template_wf,
        res.sfd, workspace,
        [&](size_t lo, size_t hi) {
            (void)ensure_derotated_range(
                rx, n, profile, res.cfo.cfo_hz,
                static_cast<int64_t>(lo), static_cast<int64_t>(hi),
                sync_state, workspace, res);
        });
}

// ---------------------------------------------------------------------------
// ML CFO helper (see docs/OpenCode执行方案_CFO估计架构重构_2026-11-24.md §2).
//
// Runs the complex-domain periodogram estimator on an SFD/timing-anchored
// preamble window and publishes it through the public CfoResult so the rest of
// the pipeline (rotation, refit contract, telemetry) is unchanged.
// `peak_ref` only supplies the diagnostic first/last sample coordinates.
// ---------------------------------------------------------------------------
bool estimate_bootstrap_cfo_ml(
    const std::complex<float>* rx,
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const std::vector<std::complex<float>>& template_wf,
    int64_t origin_sample,
    size_t symbol_begin,
    size_t symbol_end,
    bool has_cfo_hint,
    double cfo_hint_hz,
    const TimingResult& peak_ref,
    DemodWorkspace& workspace,
    CfoResult& out,
    const WorkSampleProvider* provider)
{
    if (rx == nullptr || origin_sample < 0 || symbol_end <= symbol_begin)
        return false;
    if (symbol_end - symbol_begin < 8)
        return false;

    CfoMlConfig cfg;
    cfg.symbol_begin = symbol_begin;
    cfg.symbol_end = symbol_end;
    cfg.origin_sample = origin_sample;
    cfg.nominal_period = static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol);
    cfg.period_hint = peak_ref.measured_period;
    cfg.cfo_hint_hz = cfo_hint_hz;
    cfg.has_cfo_hint = has_cfo_hint;
    cfg.sfo_from_cfo = true;
    cfg.carrier_freq_hz = profile.cfo.carrier_freq_hz;
    cfg.sample_rate_hz = profile.sample_rate;
    cfg.max_abs_cfo_hz = 0.0;

    const auto t0 = std::chrono::steady_clock::now();
    CfoMlResult ml;
    if (!estimate_cfo_ml(rx, n, profile, template_wf, cfg, workspace, ml, provider) || !ml.ok)
        return false;
    const uint64_t fit_us = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - t0).count());

    out = CfoResult{};
    out.ok = true;
    out.cfo_hz = ml.cfo_hz;
    out.peaks_used = ml.symbols_used;
    out.skipped_peaks = symbol_begin;
    (void)peak_ref;
    if (workspace.peaks.size() > symbol_begin)
        out.fit_first_peak_sample = workspace.peaks[symbol_begin];
    if (!workspace.peaks.empty())
        out.fit_last_peak_sample = workspace.peaks.back();
    out.fit_us = fit_us;
    return true;
}

void build_sfd_anchored_timing(
    const SfdAnchorConfig& cfg,
    const TimingResult& prev_timing,
    const TimingResult& initial_timing,
    TimingResult& cfo_timing,
    DemodWorkspace& workspace)
{
    // The SFD anchor gives the exact end of the last SYNC, so the complete
    // preamble grid is reconstructed from it.  No tail re-tracking runs any
    // more: the ML CFO estimator samples this grid directly (full preamble).
    const double measured_period = cfg.period_hint;
    const int64_t full_start = cfg.bootstrap_sfd_start -
        static_cast<int64_t>(std::llround(
            static_cast<double>(cfg.full_repetitions) * measured_period));
    // Stage B4: the first-seeded-search diagnostics describe counters that
    // now live in the resident workspace.timing_diag, which the anchored
    // rebuild must not (and no longer needs to) overwrite.  Snapshot the
    // initial-search buckets before the grid replaces the peak train.
    workspace.timing_diag.initial_coarse_search_us =
        workspace.timing_diag.coarse_search_us;
    workspace.timing_diag.initial_fine_track_us =
        workspace.timing_diag.fine_track_us;
    cfo_timing.ok = true;
    cfo_timing.preamble_start_sample = full_start;
    cfo_timing.preamble_start_uncropped = full_start;
    cfo_timing.measured_period = measured_period;
    cfo_timing.metric = prev_timing.metric;
    cfo_timing.detected_peaks = initial_timing.detected_peaks;
    cfo_timing.sync_peaks_folded = initial_timing.sync_peaks_folded;
    cfo_timing.cir_grid_repetitions = cfg.full_repetitions;
    cfo_timing.expected_peaks = cfg.full_repetitions;
    (void)prev_timing;
    workspace.peaks.resize(cfg.full_repetitions);
    workspace.peak_values.assign(cfg.full_repetitions, 0.0f);
    workspace.peak_corr.assign(
        cfg.full_repetitions, std::complex<float>(0.0f, 0.0f));
    for (size_t k = 0; k < cfg.full_repetitions; ++k) {
        workspace.peaks[k] = full_start +
            static_cast<int64_t>(std::llround(
                static_cast<double>(k) * measured_period)) +
            static_cast<int64_t>(cfg.template_len - 1);
    }
}

bool refit_tail_cfo_and_rotate_anchored_prefix(
    const std::complex<float>* rx,
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const std::vector<std::complex<float>>& template_wf,
    const SfdAnchorConfig& cfg,
    DemodWorkspace& workspace,
    DemodResult& res,
    SyncBootstrapState& sync_state,
    TimingResult& cfo_timing)
{
    const auto sfd_cfo_t0 = std::chrono::steady_clock::now();
    if (profile.cfo.locked_zero) {
        res.cfo.ok = true;
        res.cfo.cfo_hz = 0.0;
        res.cfo.residual_phase = 0.0;
        res.cfo_refit_hz = 0.0;
        res.cfo_refit_peaks = 0;
        res.stage_sfd_cfo_refit_us += static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - sfd_cfo_t0).count());

        const SampleRange final_sfd_range = compute_sfd_window_range(
            n, cfo_timing, cfg.full_repetitions, sync_state.sfd_len);
        const SampleRange sec_range = compute_anchored_prefix_range(
            n, profile, cfo_timing, final_sfd_range);
        if (sync_state.predicted_span.covers_with_cfo(sec_range, 0.0, 0)) {
            res.cfo_refit_action = 2;
            sync_state.derotated_span = sync_state.predicted_span;
            sync_state.derotated_span.range = align_rotation_range(
                sync_state.derotated_span.range, n);
            return true;
        }
        const RotationStepResult rot2 = rotate_window_range(
            rx, n, profile, 0.0, sec_range, 2u, sync_state.provider, workspace, res);
        res.cfo.rotate_us = rot2.rotate_us;
        res.cfo.rotation_kernel = rot2.kernel;
        res.cfo_refit_rotate_us = rot2.rotate_us;
        res.stage_sfd_cfo_refit_us += rot2.rotate_us;
        sync_state.derotated_span = DerotatedSpan{
            align_rotation_range(sec_range, n), 0.0, 0, !sec_range.empty()};
        return true;
    }
    // SFD-anchored full-preamble ML refit.  The SFD pins the end of the last
    // SYNC, so the whole preamble grid (minus the startup exclusion) is a
    // measured interval: no 40-SYMBOL tail retrack, no zero placeholders, and
    // a coherent baseline ~sqrt(232/40) longer than the old tail fit.
    // TODO(cfo-perf): If Stage-3 latency (~50 us, ~40 us in 232-symbol SIMD
    // sampling) becomes a bottleneck, consider stride-2 subsampling across the
    // same 232-symbol span (116 symbols + 512-pt FFT, saving ~20-24 us while
    // keeping +/-250 kHz unambiguous range; verify low-SNR CRLB / Std impact).
    const size_t n_rep = profile.frame.sync_repetitions;
    const size_t k_min = std::max<size_t>(8, profile.cfo.min_fit_repetitions);
    const size_t avail_skip = (n_rep > k_min) ? (n_rep - k_min) : 0;
    const size_t k_skip = std::min(profile.cfo.skip_initial_repetitions,
                                   avail_skip);
    const double p_ref = (cfg.period_hint > 0.0)
        ? cfg.period_hint
        : static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol);
    const int64_t origin = cfg.bootstrap_sfd_start -
        static_cast<int64_t>(std::llround(
            static_cast<double>(n_rep) * p_ref));
    if (k_skip < n_rep && n_rep - k_skip >= 8) {
        CfoResult ml_cfo;
        if (estimate_bootstrap_cfo_ml(
                rx, n, profile, template_wf, origin, k_skip, n_rep,
                /*has_cfo_hint=*/sync_state.stage2_cfo.ok,
                sync_state.stage2_cfo.cfo_hz, cfo_timing, workspace, ml_cfo,
                sync_state.provider)) {
            res.cfo = ml_cfo;
            res.cfo_refit_hz = ml_cfo.cfo_hz;
            res.cfo_refit_peaks = static_cast<uint32_t>(ml_cfo.peaks_used);
            res.cfo_refit_fit_us = ml_cfo.fit_us;
            res.stage_cfo_fit_us += ml_cfo.fit_us;
            // Publish the measured correlations on the anchored grid for
            // downstream diagnostics (the grid is no longer a placeholder
            // beyond the skipped startup symbols).
            const size_t used = std::min<size_t>(
                ml_cfo.peaks_used, workspace.cfo_sym_z.size());
            for (size_t i = 0; i < used; ++i) {
                const size_t dst = k_skip + i;
                if (dst < workspace.peak_corr.size())
                    workspace.peak_corr[dst] = workspace.cfo_sym_z[i];
            }
        }
    }
    res.stage_sfd_cfo_refit_us += static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - sfd_cfo_t0).count());
    if (!res.cfo.ok)
        return false;
    if (res.cfo_refit_hz == 0.0 && res.cfo_refit_peaks == 0) {
        // ML refit unavailable (extreme window): keep the Stage-2 estimate and
        // let the refit-mode state machine below decide about the rotation.
        res.cfo_refit_hz = res.cfo.cfo_hz;
        res.cfo_refit_peaks = static_cast<uint32_t>(res.cfo.peaks_used);
        res.cfo_refit_fit_us = res.cfo.fit_us;
    }

    // Second rotation covers the final SFD search and NS-SFD soft chips,
    // including tail SYNC phase alignment on the fractional grid.
    const SampleRange final_sfd_range = compute_sfd_window_range(
        n, cfo_timing, cfg.full_repetitions, sync_state.sfd_len);
    const SampleRange sec_range = compute_anchored_prefix_range(
        n, profile, cfo_timing, final_sfd_range);

    // ---- Single-pass rotation decision ---------------------------------
    // The second rotation exists only because the SFD-anchored refit moves
    // the estimate.  When the Stage-2 estimate is good enough, the pass-1
    // rotation (already widened to the predicted union range) is the only
    // derotation the packet needs.  Every condition below is a hard
    // requirement; any miss keeps the legacy refit + second rotation.
    const uint64_t refit_span = static_cast<uint64_t>(sec_range.size());
    const double refit_delta_hz = res.cfo.cfo_hz - sync_state.stage2_cfo.cfo_hz;
    const double refit_drift_rad = std::abs(
        2.0 * M_PI * refit_delta_hz *
        static_cast<double>(refit_span) / profile.sample_rate);
    res.cfo_refit_span_samples = refit_span;
    res.cfo_refit_phase_drift_rad = refit_drift_rad;
    const bool force_refit = profile.cfo.refit_skip_rad <= 0.0;
    const bool want_skip =
        !force_refit &&
        sync_state.stage2_cfo.peaks_used >= profile.cfo.refit_min_peaks &&
        refit_drift_rad <= profile.cfo.refit_skip_rad;
    if (want_skip &&
        sync_state.predicted_span.covers_with_cfo(
            sec_range, sync_state.stage2_cfo.cfo_hz, 0)) {
        // Keep the Stage-2 estimate: pass 1 already applied it to the whole
        // predicted span, which provably contains [sec_range.lo, sec_range.hi).
        res.cfo = sync_state.stage2_cfo;
        res.cfo_refit_action = 1;
        sync_state.derotated_span = sync_state.predicted_span;
        sync_state.derotated_span.range = align_rotation_range(
            sync_state.derotated_span.range, n);
        return true;
    }
    if (!force_refit)
        res.cfo_refit_action = 3; // requested skip, fell back (fail-closed)
    const RotationStepResult rot2 = rotate_window_range(
        rx, n, profile, res.cfo.cfo_hz, sec_range, 2u, sync_state.provider, workspace, res);
    res.cfo.rotate_us = rot2.rotate_us;
    res.cfo.rotation_kernel = rot2.kernel;
    res.cfo_refit_rotate_us = rot2.rotate_us;
    res.stage_sfd_cfo_refit_us += rot2.rotate_us;
    sync_state.derotated_span = DerotatedSpan{
        align_rotation_range(sec_range, n), res.cfo.cfo_hz, 0, !sec_range.empty()};
    return true;
}

} // namespace

namespace demodulator_detail {

void ensure_prefix_rotation(const std::complex<float>* rx, size_t n,
    const DemodConfig& profile, SyncBootstrapState& sync_state,
    DemodWorkspace& workspace, DemodResult& res)
{
    const double spc = res.timing.measured_period /
                       static_cast<double>(openuwb::hrp::kHrpChipsPerSymbol);
    const bool nominal_grid = std::abs(profile.sample_rate / 499.2e6 - 2.0) < 1e-6;
    const size_t sync = profile.frame.sync_repetitions;
    const size_t end_chip = sync * openuwb::hrp::kHrpChipsPerSymbol;
    size_t first_chip = end_chip > 8 ? end_chip - 8 : 0;
    if (!nominal_grid || workspace.diagnose_fir_segments) {
        first_chip = 0;
    } else if (!workspace.cir_avg_tail_valid ||
               !integer_chip_grid(spc, kIntegerGridCeilingPpm * 1e-6)) {
        first_chip = (sync - std::min<size_t>(32, sync)) *
                     openuwb::hrp::kHrpChipsPerSymbol;
    }
    const int64_t start = res.timing.preamble_start_sample;
    const int64_t lo = start - static_cast<int64_t>(res.cir.pre_samples) +
        static_cast<int64_t>(std::floor(first_chip * std::min(2.0, spc)));
    const auto bounds = compute_post_sfd_prefix_bounds(
        profile, start, res.timing.measured_period, SampleRange{});
    (void)ensure_derotated_range(rx, n, profile, res.cfo.cfo_hz,
                                lo, bounds.second, sync_state, workspace, res);
}

bool run_initial_cfo_and_bootstrap_sfd(
    const std::complex<float>* rx,
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const std::vector<std::complex<float>>& template_wf,
    StageClock& clock,
    DemodWorkspace& workspace,
    DemodResult& res,
    SyncBootstrapState& sync_state)
{
    // Stage 2: ML CFO fit + bootstrap SFD search window rotation (Task A1).
    // The safe interior window keeps the startup transient and any leading
    // acquisition error away from the estimator; a short/abnormal frame falls
    // back to the legacy fit so every edge case stays covered.
    //
    // In the default legacy refit mode Stage 3 always runs the SFD-anchored
    // 232-SYMBOL full-preamble estimate, so Stage 2 only has to bootstrap the
    // SFO and the first rotation: a single 64-SYMBOL centred ML pass (48 on a
    // 64-SYNC fixture) buys <50 Hz accuracy for ~1/3 of the work.  Modes 1/2
    // can skip Stage 3, so they keep the full interior window to satisfy
    // cfo_refit_min_peaks and the auto/legacy rotation contract.
    if (profile.cfo.locked_zero) {
        res.cfo = CfoResult{};
        res.cfo.ok = true;
        res.cfo.cfo_hz = 0.0;
        res.cfo.residual_phase = 0.0;
        res.cfo.peaks_used = res.timing.detected_peaks;
        res.timing.measured_period = static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol);
    } else {
        const size_t n_rep = profile.frame.sync_repetitions;
        const size_t margin = (n_rep >= 16) ? std::min<size_t>(32, n_rep / 8) : 0;
        size_t ml_begin = margin;
        size_t ml_end = n_rep - margin;
        if (profile.cfo.refit_skip_rad <= 0.0 && n_rep >= 64 && ml_end > ml_begin) {
            const size_t interior = ml_end - ml_begin;
            const size_t window = std::min<size_t>(64, interior);
            ml_begin += (interior - window) / 2;
            ml_end = ml_begin + window;
        }
        bool cfo_ok = false;
        if (res.timing.preamble_start_sample >= 0 && ml_end > ml_begin) {
            cfo_ok = estimate_bootstrap_cfo_ml(
                rx, n, profile, template_wf, res.timing.preamble_start_sample,
                ml_begin, ml_end, /*has_cfo_hint=*/false, 0.0, res.timing,
                workspace, res.cfo, sync_state.provider);
        }
        if (!cfo_ok && !fit_cfo(rx, n, profile, res.timing, res.cfo, workspace)) {
            clock.lap(res.stage_cfo_us, res.stage_total_us);
            res.stage_cfo_fit_us += res.cfo.fit_us;
            res.status = DemodStatus::CfoFailed;
            return false;
        }
        if (profile.cfo.carrier_freq_hz > 0.0 &&
            std::isfinite(profile.cfo.carrier_freq_hz) &&
            std::isfinite(res.cfo.cfo_hz)) {
            const double nominal_period = static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol);
            const double denom = 1.0 + res.cfo.cfo_hz / profile.cfo.carrier_freq_hz;
            if (denom > 0.0 && std::isfinite(denom)) {
                res.timing.measured_period = nominal_period / denom;
            }
        }
    }
    workspace.cached_seq.update(profile.frame.code_index, profile.frame.sfd_mode.c_str());
    const std::vector<int8_t>& sfd_seq = workspace.cached_seq.sfd_seq;
    sync_state.sfd_len = sfd_seq.size() * openuwb::hrp::kHrpSamplesPerSymbol;
    const SampleRange sfd1_range = compute_sfd_window_range(
        n, res.timing, profile.frame.sync_repetitions, sync_state.sfd_len);
    // Stage-2 CFO, kept so the single-pass rotation mode can restore it after
    // the SFD-anchored refit has been evaluated.
    sync_state.stage2_cfo = res.cfo;
    res.cfo_initial_hz = sync_state.stage2_cfo.cfo_hz;
    res.cfo_initial_peaks =
        static_cast<uint32_t>(sync_state.stage2_cfo.peaks_used);
    // Predicted single-pass rotation range.  `workspace.derotated` is the only
    // CFO-compensated buffer that the downstream stages read, so one rotation
    // with the Stage-2 estimate can replace the SFD-anchored second pass only
    // if it already covers everything those stages will read.  The SFD anchor
    // is not known yet, so the range is predicted from the Stage-1 timing with
    // an explicit symbol/backtrack slack and re-validated against the actual
    // [sec_range.lo, sec_range.hi) after the bootstrap SFD (a miss falls back
    // to the legacy second rotation).
    const SampleRange predicted_range = compute_predicted_single_pass_range(
        n, profile, res.timing, sfd1_range);
    sync_state.predicted_span = DerotatedSpan{
        predicted_range, sync_state.stage2_cfo.cfo_hz, 0,
        !predicted_range.empty()};
    const SampleRange rot1_range = sync_state.predicted_span.valid
        ? sync_state.predicted_span.range
        : sfd1_range;
    const RotationStepResult rot1 = rotate_window_range(
        rx, n, profile, res.cfo.cfo_hz, rot1_range, 1u, sync_state.provider, workspace, res);
    sync_state.derotated_span = DerotatedSpan{
        align_rotation_range(rot1_range, n), res.cfo.cfo_hz, 0, !rot1_range.empty()};
    res.cfo.rotate_us = rot1.rotate_us;
    res.cfo.rotation_kernel = rot1.kernel;
    clock.lap(res.stage_cfo_us, res.stage_total_us);
    res.stage_cfo_fit_us += res.cfo.fit_us;

    // Stage 3: bootstrap SFD timing.  Timing acquisition can start several
    // SYNCs late when a weak leading repetition falls below its tracking
    // threshold.  Its 64-point phase train would then spill into the SFD and
    // corrupt a CFO fit, even though the SFD search can recover the true frame
    // origin by testing earlier hypotheses.  Use this first SFD only to anchor
    // the preamble; the final reported CFO is re-fitted below from that anchor.
    workspace.initial_timing = res.timing;
    const auto sfd_bootstrap_t0 = std::chrono::steady_clock::now();
    const bool bootstrap_sfd_ok = search_sfd_with_wide_rescue(
        rx, n, profile, sfd_seq, template_wf, sync_state.sfd_len, sync_state,
        workspace, res);
    res.stage_sfd_bootstrap_us = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - sfd_bootstrap_t0).count());
    res.sfd_bootstrap_windows = res.sfd.search_windows;
    res.sfd_bootstrap_coarse_correlations = res.sfd.coarse_correlations;
    res.sfd_bootstrap_fine_correlations = res.sfd.fine_correlations;
    res.sfd_initial_predicted_sample = res.sfd.expected_start_sample;
    res.sfd_bootstrap_detected_sample = res.sfd.sfd_start_sample;
    res.sfd_bootstrap_first_threshold_backtrack_symbols =
        res.sfd.first_threshold_backtrack_symbols;
    if (!bootstrap_sfd_ok) {
        clock.lap(res.stage_sfd_us, res.stage_total_us);
        res.status = DemodStatus::SfdFailed;
        return false;
    }
    return true;
}

bool anchor_and_verify_final_sfd(
    const std::complex<float>* rx,
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const std::vector<std::complex<float>>& template_wf,
    SyncBootstrapState& sync_state,
    StageClock& clock,
    DemodWorkspace& workspace,
    DemodResult& res)
{
    // Use the SFD as the frame anchor.  The first SYNCs can be weak or can be
    // missed by acquisition, so reconstruct the complete SYNC grid from the
    // SFD coordinate instead of re-tracking the preamble from its first
    // repetition.  The ML CFO estimator samples that full-preamble grid.
    const size_t full_repetitions = profile.frame.sync_repetitions;
    if (full_repetitions < 2 || res.timing.measured_period <= 0.0) {
        clock.lap(res.stage_sfd_us, res.stage_total_us);
        res.status = DemodStatus::CfoFailed;
        return false;
    }

    SfdAnchorConfig cfg;
    cfg.full_repetitions = full_repetitions;
    cfg.bootstrap_sfd_start = res.sfd.sfd_start_sample;
    cfg.period_hint = res.timing.measured_period;
    cfg.template_len = template_wf.size();

    const std::vector<int8_t>& sfd_seq = workspace.cached_seq.sfd_seq;
    auto run_final_sfd = [&]() -> bool {
        const auto sfd_final_t0 = std::chrono::steady_clock::now();
        const bool ok = search_sfd_with_wide_rescue(
            rx, n, profile, sfd_seq, template_wf, sync_state.sfd_len,
            sync_state, workspace, res);
        res.stage_sfd_final_us += static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - sfd_final_t0).count());
        return ok;
    };

    TimingResult cfo_timing;
    build_sfd_anchored_timing(cfg, res.timing, workspace.initial_timing,
                              cfo_timing, workspace);
    if (!refit_tail_cfo_and_rotate_anchored_prefix(
            rx, n, profile, template_wf, cfg, workspace, res,
            sync_state, cfo_timing)) {
        clock.lap(res.stage_sfd_us, res.stage_total_us);
        res.status = DemodStatus::CfoFailed;
        return false;
    }
    res.timing = std::move(cfo_timing);

    // Re-run SFD on the final MATLAB-aligned CFO compensation.  This removes
    // any bootstrap-CFO bias from the SFD/CIR path while retaining the same
    // full-rate refinement contract as MATLAB refineTimingWithNsSfd.
    //
    // When the refit reused the Stage-2 rotation (actions 1/2), or the refit
    // CFO moved the 8-symbol SFD phase by less than 0.05 rad, the bootstrap SFD
    // result is already the final one: the derotated bits did not change (or
    // changed too little to move the peak by a sample).  Skipping the complete
    // +/-64 + offset-window + grid search is a pure win on those packets.
    bool final_sfd_ok = false;
    const bool rotation_reused =
        res.cfo_refit_action == 1 || res.cfo_refit_action == 2;
    bool tiny_refit_delta = false;
    if (!rotation_reused && res.cfo.ok) {
        const double drift_rad = std::abs(
            2.0 * M_PI * (res.cfo.cfo_hz - sync_state.stage2_cfo.cfo_hz) *
            (8.0 * static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol)) /
            profile.sample_rate);
        tiny_refit_delta = drift_rad < 0.05;
    }
    if (rotation_reused || tiny_refit_delta) {
        final_sfd_ok = res.sfd.ok;
    } else {
        final_sfd_ok = run_final_sfd();
    }
    // No legacy-radius retry on a failed final SFD.  The old retry re-ran the
    // identical CFO refit on the same raw frame and then the identical final
    // SFD on identically derotated data, so it could never change
    // `final_sfd_ok`.  The retry path (and its `seed_radius` plumbing) is gone.
    res.sfd_final_windows = res.sfd.search_windows;
    res.sfd_final_coarse_correlations = res.sfd.coarse_correlations;
    res.sfd_final_fine_correlations = res.sfd.fine_correlations;
    if (!final_sfd_ok) {
        clock.lap(res.stage_sfd_us, res.stage_total_us);
        res.status = DemodStatus::SfdFailed;
        return false;
    }
    // Refresh the SYNC period from the final full-preamble CFO.  With a
    // coupled crystal SFO = -CFO/fc, so this period is exact to the CFO
    // accuracy and is far better conditioned than the Stage-1 OLS period
    // (which the old 40-symbol tail fit could not improve).
    if (profile.cfo.carrier_freq_hz > 0.0 &&
        std::isfinite(profile.cfo.carrier_freq_hz) && res.cfo.ok &&
        std::isfinite(res.cfo.cfo_hz)) {
        const double denom = 1.0 + res.cfo.cfo_hz / profile.cfo.carrier_freq_hz;
        if (denom > 0.0 && std::isfinite(denom)) {
            res.timing.measured_period =
                static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol) / denom;
        }
    }
    res.timing.preamble_start_sample =
        res.sfd.sfd_start_sample - static_cast<int64_t>(std::llround(
            static_cast<double>(profile.frame.sync_repetitions) *
            res.timing.measured_period));
    clock.lap(res.stage_sfd_us, res.stage_total_us);
    // Diagnostic remainder of the SFD parent stage.  The three child sub-timers
    // above are strictly children of `stage_sfd_us` — the parent already
    // includes them, so this value is diagnostics only and is never added to
    // `stage_sfd_us` or `stage_total_us`.  Clamp at 0 so an independent-clock
    // overshoot can never produce a negative (wrapped) value.
    {
        const uint64_t sfd_children_us =
            res.stage_sfd_bootstrap_us +
            res.stage_sfd_cfo_refit_us + res.stage_sfd_final_us;
        res.stage_sfd_anchor_other_us =
            (res.stage_sfd_us >= sfd_children_us)
                ? res.stage_sfd_us - sfd_children_us
                : 0;
    }
    return true;
}

} // namespace demodulator_detail

} // namespace openuwb::hrp::rx
