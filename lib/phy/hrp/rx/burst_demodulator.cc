// SPDX-License-Identifier: GPL-3.0-or-later
#include "internal/rx_pipeline.h"
#include "demodulator_internal.h"
#include "bpm/bpm_correlator.h"
#include "channel/cir_estimator.h"
#include "fec/frame_decoder.h"
#include "sync/cfo_estimator.h"
#include "sync/sfd_locator.h"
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

void DemodWorkspace::reserve(size_t n)
{
    work.reserve(n);
    derotated.reserve(n);
    energy.reserve(n);
    metric.reserve(n);
    corr.reserve(n);
    soft_chips.reserve(n);
    cir_taps.reserve(64);
    peaks.reserve(256);
    peak_values.reserve(256);
    peak_corr.reserve(256);
    fold_buf.reserve(16384);
    fold_sup_buf.reserve(2048);
    timing_fold_cand_metrics.reserve(1024);
    timing_fold_lag_metrics.reserve(2048);
    timing_peak_indices.reserve(512);
    timing_cir_acc.reserve(1024);
    timing_cir_acc_alt.reserve(1024);
    cfo_sym_z.reserve(512);
    cfo_coarse_z.reserve(128);
    cfo_fft_buf.reserve(2048);
    cfo_mag_buf.reserve(512);
    cir_avg_tail.reserve(2048);
    cir_phase_rot.reserve(2048);
    sfd_template.reserve(8 * openuwb::hrp::kHrpSamplesPerSymbol);
    sfd_folded.reserve(4 * openuwb::hrp::kHrpSamplesPerSymbol);
    sfd_grid_sym_corr.reserve(8 * 544);
    sfd_grid_sym_pwr.reserve(8 * 544);
    sfd_grid_sym_valid.reserve(8 * 544);
    cached_seq.pcode.reserve(openuwb::hrp::kHrpIpatovLength);
    cached_seq.sfd_seq.reserve(64);
    cached_seq.sampled_pcode.reserve(2 * openuwb::hrp::kHrpChipsPerSymbol);
    bpm_payload.pn.reserve(8 * 2048);
    bpm_payload.kernel.templates.reserve(
        kBlockSymbols * (kMaxTapCount +
                                   kSamplesPerChip *
                                       (kChipsPerBurst - 1)));
    bpm_payload.g0.reserve(2048);
    bpm_payload.g1.reserve(2048);
    bpm_payload.decode.rx_bits.reserve(2 * (21 + 2048));
    bpm_payload.decode.decoded.reserve(21 + 2048);
    bpm_payload.decode.rs_cw.reserve(2048);
    bpm_payload.decode.psdu_bits.reserve(8 * 256);
    bpm_payload.decode.llr0_joint.reserve(21 + 2048);
    bpm_payload.decode.llr1_joint.reserve(21 + 2048);
    auto& trace = bpm_payload.decode.trace;
    trace.bits.reserve(21 + 2048);
    trace.states.reserve(21 + 2048 + 1);
    trace.margins.reserve(21 + 2048);
    trace.lose_u.reserve(21 + 2048);
    bpm_phr.pn.reserve(kPhrSymbols *
                         kPhrChipsPerBurst);
    bpm_phr.g0.reserve(kPhrSymbols);
    bpm_phr.g1.reserve(kPhrSymbols);
    bpm_phr.kernel.templates.reserve(
        kBlockSymbols *
        (kMaxTapCount +
         kSamplesPerChip *
             (kPhrChipsPerBurst - 1)));
    frac_cir_bank.reserve(kSfoPhaseBins * kMaxTapCount);
    bpm_payload.kernel.ensure_known_hop_sfo(kMaxTapCount, kSfoPhaseBins);
    bpm_phr.kernel.ensure_known_hop_sfo(kMaxTapCount, kSfoPhaseBins,
                                        kPhrChipsPerBurst);
    bpm_payload.metrics2.m0.reserve(2048);
    bpm_payload.metrics2.m1.reserve(2048);
    bpm_payload.biorth_m0.reserve(2048);
    bpm_payload.biorth_m1.reserve(2048);
    bpm_phr.metrics2.m0.reserve(kPhrSymbols);
    bpm_phr.metrics2.m1.reserve(kPhrSymbols);
    bpm_phr.metrics2.z0.reserve(kPhrSymbols);
    bpm_phr.metrics2.z1.reserve(kPhrSymbols);
}

using StageClock = demodulator_detail::StageClock;
using SyncBootstrapState = demodulator_detail::SyncBootstrapState;

namespace {

// Full-stream legacy decode retired: both Full and Bypass (1-tap CMF) use the
// unified fused PHR + payload path below.

struct PrefixPhrAttempt {
    bool phr_bpm_used = false;
};

bool run_prefix_cir_ns_sfd_and_phr(
    const std::complex<float>* rx,
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    StageClock& clock,
    DemodWorkspace& workspace,
    DemodResult& res,
    PrefixPhrAttempt& out,
    const WorkSampleProvider* provider)
{
    const std::vector<int8_t>& nsfd_seq = workspace.cached_seq.sfd_seq;
    const size_t prefix_budget = ns_sfd_prefix_chip_budget(profile);
    bool ok = filter_softchips_from_cir(workspace.derotated.data(), n, profile,
                                       res.timing, res.cir, workspace,
                                       prefix_budget, 0);
    clock.add_elapsed(res.stage_cir_us, res.stage_total_us);
    if (ok) {
        ok = locate_nonstandard_sfd(workspace.soft_chips, profile, nsfd_seq,
                          openuwb::hrp::kHrpChipsPerSymbol, res.ns_sfd, workspace);
        clock.lap(res.stage_ns_sfd_us, res.stage_total_us);
    }
    out.phr_bpm_used = false;
    if (ok) {
        const bool supported =
            !res.cir.cir_filter_taps.empty() && workspace.softchip.prepared;
        if (supported) {
            ++workspace.telemetry.phr_bpm_attempts;
            uint64_t phr_template_us = 0;
            uint64_t phr_correlate_us = 0;
            uint64_t phr_decode_us = 0;
            uint64_t phr_decode_ns = 0;
            size_t phr_symbols = 0;
            const double cfo_w_rad =
                2.0 * M_PI * res.cfo.cfo_hz / profile.sample_rate;
            const bool bpm_ok = decode_phr_field(
                rx, n, profile, res.timing,
                res.cir, workspace.soft_chips, res.ns_sfd, res.phr,
                workspace, phr_template_us, phr_correlate_us,
                phr_decode_us, phr_decode_ns, phr_symbols, cfo_w_rad, provider);
            workspace.telemetry.phr_bpm_template_us += phr_template_us;
            workspace.telemetry.phr_bpm_correlate_us += phr_correlate_us;
            workspace.telemetry.phr_bpm_decode_us += phr_decode_us;
            workspace.telemetry.phr_bpm_decode_ns += phr_decode_ns;
            workspace.telemetry.phr_bpm_symbols =
                static_cast<uint32_t>(phr_symbols);
            clock.lap(res.stage_phr_us, res.stage_total_us);
            if (bpm_ok && res.phr.ok) {
                out.phr_bpm_used = true;
            } else {
                ++workspace.telemetry.phr_bpm_fallbacks;
                ok = false;
            }
        } else {
            ok = false;
        }
    }
    return ok;
}

enum class PayloadDecodeOutcome {
    NotRun,
    Succeeded,
    FailedToFallback,
};

PayloadDecodeOutcome try_decode_payload_field(
    const std::complex<float>* rx,
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    bool phr_bpm_used,
    StageClock& clock,
    PayloadSubTimers& payload_sub,
    DemodWorkspace& workspace,
    DemodResult& res,
    const WorkSampleProvider* provider)
{
    const bool payload_bpm_supported =
        !res.cir.cir_filter_taps.empty() &&
        workspace.softchip.prepared;
    if (!payload_bpm_supported)
        return PayloadDecodeOutcome::NotRun;

    ++workspace.telemetry.payload_bpm_attempts;
    uint64_t template_us = 0;
    uint64_t correlate_us = 0;
    uint64_t decode_us = 0;
    uint64_t decode_ns = 0;
    size_t symbols = 0;
    const std::vector<int8_t>* cached_g0 =
        (phr_bpm_used && workspace.bpm_phr.decisions_valid)
            ? &workspace.bpm_phr.g0
            : nullptr;
    const std::vector<int8_t>* cached_g1 =
        (phr_bpm_used && workspace.bpm_phr.decisions_valid)
            ? &workspace.bpm_phr.g1
            : nullptr;
    const double cfo_w_rad =
        2.0 * M_PI * res.cfo.cfo_hz / profile.sample_rate;
    const bool bpm_ok = decode_payload_field(
        rx, n, profile, res.timing, res.cir,
        workspace.soft_chips, res.ns_sfd, res.phr, res.payload,
        workspace, template_us, correlate_us,
        decode_us, decode_ns, symbols,
        cached_g0, cached_g1, &payload_sub, nullptr,
        nullptr, cfo_w_rad, provider);
    workspace.telemetry.payload_bpm_template_us += template_us;
    workspace.telemetry.payload_bpm_correlate_us += correlate_us;
    workspace.telemetry.payload_bpm_decode_us += decode_us;
    workspace.telemetry.payload_bpm_decode_ns += decode_ns;
    workspace.telemetry.payload_bpm_symbols = static_cast<uint32_t>(symbols);
    clock.lap(res.stage_payload_us, res.stage_total_us);
    if (bpm_ok && res.payload.fcs_pass) {
        res.status = DemodStatus::Success;
        demodulator_detail::maybe_diagnose_fir(profile, n, workspace, res);
        return PayloadDecodeOutcome::Succeeded;
    }
    ++workspace.telemetry.payload_bpm_fallbacks;
    return PayloadDecodeOutcome::FailedToFallback;
}

void run_decode_from_cir(const std::complex<float>* rx, size_t n,
    const DemodConfig& profile, StageClock& clock, PayloadSubTimers& payload_sub,
    SyncBootstrapState& sync_state, DemodWorkspace& workspace, DemodResult& res,
    const WorkSampleProvider* provider)
{
    demodulator_detail::ensure_prefix_rotation(rx, n, profile, sync_state, workspace, res);
    PrefixPhrAttempt prefix_phr;
    if (run_prefix_cir_ns_sfd_and_phr(rx, n, profile, clock, workspace, res,
                                      prefix_phr, provider) &&
        try_decode_payload_field(rx, n, profile, prefix_phr.phr_bpm_used, clock,
                                 payload_sub, workspace, res, provider) ==
            PayloadDecodeOutcome::Succeeded)
        return;

    if (!res.cir.ok)
        res.status = DemodStatus::CirFailed;
    else if (!res.ns_sfd.ok)
        res.status = DemodStatus::SfdFailed;
    else if (!res.phr.ok)
        res.status = DemodStatus::PhrFailed;
    else if (!res.payload.ok)
        res.status = DemodStatus::PayloadFailed;
    else
        res.status = DemodStatus::FcsFailed;
}

} // namespace

DemodResult demodulate_burst(const std::complex<float>* rx,
                                  size_t n,
                                  const openuwb::hrp::rx::DemodConfig& profile,
                                  uint64_t packet_id,
                                  int64_t predicted_start,
                                  int64_t window_start,
                                  const std::vector<std::complex<float>>& template_wf,
                                  DemodWorkspace& workspace,
                                  DemodDiagnostics* diag,
                                  const WorkSampleProvider* provider)
{
    DemodResult res;
    res.packet_id = packet_id;
    res.predicted_start_sample = predicted_start;
    res.window_start_sample = window_start;
    res.sync_strategy = profile.timing.sync_strategy;
    // The fused PHR decisions are packet-scoped; never let the joint payload
    // Viterbi consume a previous packet's cache.
    workspace.begin_packet();

    // predicted_start is ABSOLUTE.  The core stages index rx as a 0-based
    // window buffer, so seed with the window-relative position.  All stage
    // outputs are window-relative; `rebase` re-bases the absolute sample
    // fields (timing / SFD sample positions / CIR first path) by window_start
    // before each return, so result coordinates match the schema (absolute).
    const int64_t rel_seed =
        (predicted_start >= 0) ? predicted_start - window_start : -1;
    // Diagnostic payload sub-stage timers.  They are children of
    // `stage_payload_us` (never added to `stage_total_us`) and are published
    // from `rebase()` so every exit path reports them without touching any
    // parent lap interval.
    PayloadSubTimers payload_sub;
    auto rebase = [&]() {
        finalize_demod_result(res, payload_sub, window_start, &workspace, diag);
    };

    // Per-stage wall-clock timing.  `tick` advances a lap clock; each lap
    // records the elapsed µs into the stage field AND accumulates the running
    // total, so early-failure paths still attribute the failed stage's time.
    StageClock clock;

    // Stage 1: timing (seed = rel_seed if inside this window, else -1)
    const bool t_ok = sync_timing(rx, n, profile, template_wf, rel_seed,
                                   res.timing, workspace, provider);
    clock.lap(res.stage_timing_us, res.stage_total_us);
    res.stage_timing_coarse_us = workspace.timing_diag.coarse_search_us;
    res.stage_timing_fine_track_us = workspace.timing_diag.fine_track_us;
    if (!t_ok) {
        res.status = DemodStatus::TimingFailed;
        rebase();
        return res;
    }
    SyncBootstrapState sync_state;
    sync_state.provider = provider;
    if (!demodulator_detail::run_initial_cfo_and_bootstrap_sfd(
            rx, n, profile, template_wf, clock, workspace, res, sync_state)) {
        rebase();
        return res;
    }

    if (!demodulator_detail::anchor_and_verify_final_sfd(
            rx, n, profile, template_wf,
            sync_state, clock, workspace, res)) {
        rebase();
        return res;
    }

    // Early termination if caller only requested preamble (SYNC + SFD) detection.
    if (profile.decode.stop_after_sfd) {
        res.status = DemodStatus::Success;
        rebase();
        res.stage_total_us = res.stage_timing_us + res.stage_cfo_us + res.stage_sfd_us;
        return res;
    }

    // Standalone CIR estimation after SFD (independent of CMF / despreading).
    // The estimator folds the CFO rotation into the SYNC average, so it reads
    // the raw frame and the rotation ranges above no longer need to cover the
    // preamble for it.
    if (!estimate_cir(rx, n, profile, res.timing,
                      workspace.cached_seq.pcode, res.cir, workspace,
                      res.cfo.cfo_hz, provider)) {
        clock.lap(res.stage_cir_us, res.stage_total_us);
        res.status = DemodStatus::CirFailed;
        rebase();
        return res;
    }
    clock.lap(res.stage_cir_us, res.stage_total_us);

    if (profile.decode.stop_after_cir) {
        res.status = DemodStatus::Success;
        rebase();
        return res;
    }

    run_decode_from_cir(rx, n, profile, clock, payload_sub, sync_state,
                        workspace, res, provider);
    const auto range = sync_state.derotated_span.range;
    workspace.cir_continuation = {rx, n, packet_id, window_start, range.lo, range.hi};
    rebase();
    return res;
}

DemodResult demodulate_burst_from_cir(const std::complex<float>* rx, size_t n,
    const DemodConfig& profile, int64_t window_start, DemodResult prior,
    DemodWorkspace& workspace, DemodDiagnostics* diag,
    const WorkSampleProvider* provider)
{
    const auto cached = workspace.cir_continuation;
    if (!prior.timing.ok || !prior.cfo.ok || !prior.sfd.ok || !prior.cir.ok ||
        !rx || cached.rx != rx || cached.n != n || cached.packet_id != prior.packet_id ||
        cached.window_start != window_start || prior.window_start_sample != window_start) {
        DemodResult invalid;
        invalid.status = DemodStatus::InvalidInput;
        invalid.packet_id = prior.packet_id;
        invalid.window_start_sample = window_start;
        return invalid;
    }

    DemodResult res = std::move(prior);
    res.timing.preamble_start_sample -= window_start;
    res.timing.preamble_start_uncropped -= window_start;
    res.cfo.fit_first_peak_sample -= window_start;
    res.cfo.fit_last_peak_sample -= window_start;
    res.sfd.sfd_start_sample -= window_start;
    res.sfd.sfd_end_sample -= window_start;
    res.cir.first_path_sample -= window_start;

    // Bootstrap diagnostic coordinates are already absolute. Leave them
    // intact even if the window's absolute origin is negative.
    const int64_t initial_sfd = res.sfd_initial_predicted_sample;
    const int64_t bootstrap_sfd = res.sfd_bootstrap_detected_sample;
    res.sfd_initial_predicted_sample = -1;
    res.sfd_bootstrap_detected_sample = -1;
    res.ns_sfd = {};
    res.phr = {};
    res.payload = {};
    res.stage_total_us = 0;
    res.stage_timing_us = res.stage_timing_coarse_us = res.stage_timing_fine_track_us = 0;
    res.stage_cfo_us = res.stage_cfo_fit_us = res.stage_cfo_rotate_us = 0;
    res.stage_cfo_rotation_passes = res.stage_cfo_rotation_kernels = 0;
    res.stage_cfo_rotated_samples = 0;
    res.stage_sfd_us = res.stage_sfd_bootstrap_us = res.stage_sfd_cfo_refit_us = 0;
    res.stage_sfd_final_us = res.stage_sfd_anchor_other_us = 0;
    res.cfo.fit_us = res.cfo.rotate_us = 0;
    res.cfo_refit_fit_us = res.cfo_refit_rotate_us = 0;
    res.stage_cir_us = res.cir.cir_estimate_us = 0;
    res.cir.soft_fir_us = res.cir.postprocess_us = res.cir.sync_phase_us = 0;
    res.stage_ns_sfd_us = res.stage_phr_us = res.stage_payload_us = 0;
    res.diag_fir_valid = 0;
    workspace.begin_packet();
    workspace.softchip.reset();

    SyncBootstrapState sync_state;
    sync_state.provider = provider;
    sync_state.derotated_span = {{cached.rotated_lo, cached.rotated_hi},
                                res.cfo.cfo_hz, 0, cached.rotated_hi > cached.rotated_lo};
    StageClock clock;
    PayloadSubTimers payload_sub;
    run_decode_from_cir(rx, n, profile, clock, payload_sub, sync_state,
                        workspace, res, provider);
    finalize_demod_result(res, payload_sub, window_start, &workspace, diag);
    res.sfd_initial_predicted_sample = initial_sfd;
    res.sfd_bootstrap_detected_sample = bootstrap_sfd;
    return res;
}

} // namespace openuwb::hrp::rx
