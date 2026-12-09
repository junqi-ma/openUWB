// SPDX-License-Identifier: GPL-3.0-or-later
#include <openuwb/phy/hrp/rx/detail/stage_aggregate.h>
#include <openuwb/phy/hrp/rx/detail/stage_cir_cmf.h>
#include <openuwb/phy/hrp/rx/detail/execution_plan.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>
#include "demodulator_internal.h"
// Stage C1 split of demodulator.cc (zero semantic change): see demodulator_internal.h.

namespace openuwb::hrp::rx {

void DemodScratch::reserve(size_t n)
{
    work.reserve(n);
    derotated.reserve(n);
    energy.reserve(n);
    metric.reserve(n);
    corr.reserve(n);
    softchip_corr.reserve(n);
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
    fused.pn.reserve(8 * 2048);
    fused.metrics.complex_value.reserve(
        rxfusion::kCandidateCount * 2048);
    fused.metrics.signed_value.reserve(
        rxfusion::kCandidateCount * 2048);
    fused.kernel.templates.reserve(
        rxfusion::kBlockSymbols * (rxfusion::kMaxTapCount +
                                   rxfusion::kSamplesPerChip *
                                       (rxfusion::kChipsPerBurst - 1)));
    fused.g0.reserve(2048);
    fused.g1.reserve(2048);
    fused.soft_g0.reserve(2048);
    fused.soft_g1.reserve(2048);
    fused.llr0.reserve(2048);
    fused.llr1.reserve(2048);
    fused.decode.rx_bits.reserve(2 * (21 + 2048));
    fused.decode.decoded.reserve(21 + 2048);
    fused.decode.rs_cw.reserve(2048);
    fused.decode.psdu_bits.reserve(8 * 256);
    fused.decode.llr0_joint.reserve(21 + 2048);
    fused.decode.llr1_joint.reserve(21 + 2048);
    fused_phr.pn.reserve(rxfusion::kPhrSymbols *
                         rxfusion::kPhrChipsPerBurst);
    fused_phr.g0.reserve(rxfusion::kPhrSymbols);
    fused_phr.g1.reserve(rxfusion::kPhrSymbols);
    fused_phr.metrics.complex_value.reserve(
        rxfusion::kCandidateCount * rxfusion::kPhrSymbols);
    fused_phr.metrics.signed_value.reserve(
        rxfusion::kCandidateCount * rxfusion::kPhrSymbols);
    fused_phr.kernel.templates.reserve(
        rxfusion::kBlockSymbols *
        (rxfusion::kMaxTapCount +
         rxfusion::kSamplesPerChip *
             (rxfusion::kPhrChipsPerBurst - 1)));
    frac_cir_bank.reserve(kSfoPhaseBins * rxfusion::kMaxTapCount);
    fused.metrics2.m0.reserve(2048);
    fused.metrics2.m1.reserve(2048);
    fused.biorth_m0.reserve(2048);
    fused.biorth_m1.reserve(2048);
    fused_phr.metrics2.m0.reserve(rxfusion::kPhrSymbols);
    fused_phr.metrics2.m1.reserve(rxfusion::kPhrSymbols);
    fused_phr.metrics2.z0.reserve(rxfusion::kPhrSymbols);
    fused_phr.metrics2.z1.reserve(rxfusion::kPhrSymbols);
}

using StageClock = demodulator_detail::StageClock;
using SyncBootstrapState = demodulator_detail::SyncBootstrapState;

namespace {

struct FullSoftchipDecodeOutputs {
    CirResult& cir;
    NsSfdResult& ns_sfd;
    PhrResult& phr;
    PayloadResult& payload;
};

bool run_full_softchip_decode_stages(
    size_t n,
    const openuwb::hrp::rx::DemodConfig& cir_profile,
    const openuwb::hrp::rx::DemodConfig& decode_profile,
    const TimingResult& timing,
    const std::vector<int8_t>& pcode,
    const std::vector<int8_t>& nsfd_seq,
    StageClock* clock,
    PayloadSubTimers* payload_sub,
    DemodScratch& scratch,
    FullSoftchipDecodeOutputs out,
    DemodResult& res,
    DemodStatus& status_out)
{
    const auto lap_if = [&](uint64_t& dst) {
        if (clock != nullptr)
            clock->lap(dst, res.stage_total_us);
    };

    if (out.cir.ok) {
        if (!stage_softchips_from_cir(scratch.derotated.data(), n, cir_profile,
                                      timing, out.cir, scratch)) {
            if (clock != nullptr)
                clock->add_elapsed(res.stage_cir_us, res.stage_total_us);
            status_out = DemodStatus::CirFailed;
            return false;
        }
        if (clock != nullptr)
            clock->add_elapsed(res.stage_cir_us, res.stage_total_us);
    } else if (!stage_cir_softchips(scratch.derotated.data(), n, cir_profile,
                                    timing, pcode, out.cir, scratch)) {
        lap_if(res.stage_cir_us);
        status_out = DemodStatus::CirFailed;
        return false;
    } else {
        lap_if(res.stage_cir_us);
    }

    if (!stage_ns_sfd(scratch.soft_chips, decode_profile, nsfd_seq,
                      openuwb::hrp::kHrpChipsPerSymbol, out.ns_sfd, scratch)) {
        lap_if(res.stage_ns_sfd_us);
        status_out = DemodStatus::SfdFailed;
        return false;
    }
    lap_if(res.stage_ns_sfd_us);

    if (!stage_phr(scratch.soft_chips, decode_profile, out.ns_sfd,
                   openuwb::hrp::kHrpChipsPerSymbol, out.phr, scratch)) {
        lap_if(res.stage_phr_us);
        status_out = DemodStatus::PhrFailed;
        return false;
    }
    lap_if(res.stage_phr_us);

    if (!stage_payload_fcs(scratch.soft_chips, decode_profile, out.phr,
                           out.ns_sfd, openuwb::hrp::kHrpChipsPerSymbol, out.payload,
                           scratch, payload_sub)) {
        lap_if(res.stage_payload_us);
        status_out = DemodStatus::PayloadFailed;
        return false;
    }
    lap_if(res.stage_payload_us);

    status_out = (out.payload.ok && out.payload.fcs_pass)
                     ? DemodStatus::Success
                     : DemodStatus::FcsFailed;
    return true;
}

void run_primary_full_stream_decode(
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const openuwb::hrp::rx::DemodConfig& eff,
    StageClock& clock,
    PayloadSubTimers& payload_sub,
    DemodScratch& scratch,
    DemodResult& res)
{
    FullSoftchipDecodeOutputs out{res.cir, res.ns_sfd, res.phr, res.payload};
    if (run_full_softchip_decode_stages(
            n, eff, profile, res.timing,
            scratch.cached_seq.pcode, scratch.cached_seq.sfd_seq,
            &clock, &payload_sub, scratch, out, res, res.status)) {
        demodulator_detail::maybe_diagnose_fir(profile, n, scratch, res);
    }
}

// `run_full_stream_fallback` retired: fused / on-demand decode fails directly
// without re-rotating the entire stream or re-running full-stream softchips.

uint64_t rotate_uncovered_tail_range(
    const std::complex<float>* rx,
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const SampleRange& pay_range,
    DerotatedSpan& derotated_span,
    DemodScratch& scratch,
    DemodResult& res)
{
    uint64_t rot_pay_us = 0;
    uint32_t rk_pay = 0;
    derotate_cfo_range(rx, n, profile, res.cfo.cfo_hz,
                       pay_range.lo, pay_range.hi, scratch,
                       rot_pay_us, rk_pay);
    res.stage_cfo_rotate_us += rot_pay_us;
    res.stage_cfo_rotated_samples += pay_range.size();
    ++res.stage_cfo_rotation_passes;
    if (!derotated_span.valid ||
        derotated_span.cfo_hz != res.cfo.cfo_hz) {
        derotated_span = DerotatedSpan{
            pay_range, res.cfo.cfo_hz, 0, true};
    } else {
        derotated_span.range.lo = std::min(
            derotated_span.range.lo, pay_range.lo);
        derotated_span.range.hi = std::max(
            derotated_span.range.hi, pay_range.hi);
    }
    return rot_pay_us;
}

struct PrefixPhrAttempt {
    size_t prefix_chips = 0;
    bool phr_fused_used = false;
};

bool run_prefix_cir_ns_sfd_and_phr(
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const openuwb::hrp::rx::DemodConfig& eff,
    bool integer_grid_ok,
    StageClock& clock,
    DemodScratch& scratch,
    DemodResult& res,
    PrefixPhrAttempt& out)
{
    const std::vector<int8_t>& nsfd_seq = scratch.cached_seq.sfd_seq;
    const bool phr_fusion_requested = cmf_uses_fused_phr(profile.decode.cmf_path);
    const bool phr_fusion_cfg_supported =
        cmf_uses_fused_payload(profile.decode.cmf_path) &&
        profile.cir.rake_top_k == 0 &&
        profile.cir.soft_chip_mode != openuwb::hrp::rx::CirSoftChipMode::Rake &&
        profile.cir.soft_chip_mode != openuwb::hrp::rx::CirSoftChipMode::Bypass;
    const size_t prefix_budget =
        phr_fusion_requested ? fused_phr_prefix_budget(profile)
                             : initial_chip_budget(profile);
    bool ok = stage_softchips_from_cir(scratch.derotated.data(), n, eff,
                                       res.timing, res.cir, scratch,
                                       prefix_budget, 0);
    clock.add_elapsed(res.stage_cir_us, res.stage_total_us);
    out.prefix_chips = res.cir.soft_chip_count;
    if (ok) {
        ok = stage_ns_sfd(scratch.soft_chips, profile, nsfd_seq,
                          openuwb::hrp::kHrpChipsPerSymbol, res.ns_sfd, scratch);
        clock.lap(res.stage_ns_sfd_us, res.stage_total_us);
    }
    out.phr_fused_used = false;
    if (ok) {
        if (phr_fusion_requested && integer_grid_ok) {
            const bool supported =
                phr_fusion_cfg_supported &&
                !res.cir.cir_filter_taps.empty() &&
                (profile.decode.fused_sfo_track ||
                 integer_chip_grid_at(res.cir.samples_per_chip,
                                      rxfusion::kSamplesPerChip,
                                      profile.decode.fused_gate_ppm * 1e-6)) &&
                scratch.softchip.prepared;
            if (supported) {
                ++res.stage_phr_fused_attempts;
                uint64_t phr_template_us = 0;
                uint64_t phr_correlate_us = 0;
                uint64_t phr_decode_us = 0;
                uint64_t phr_decode_ns = 0;
                size_t phr_symbols = 0;
                const bool fused_ok = stage_phr_fused_cmf(
                    scratch.derotated.data(), n, profile, res.timing,
                    res.cir, scratch.soft_chips, res.ns_sfd, res.phr,
                    scratch, phr_template_us, phr_correlate_us,
                    phr_decode_us, phr_decode_ns, phr_symbols);
                res.stage_phr_fused_template_us += phr_template_us;
                res.stage_phr_fused_correlate_us += phr_correlate_us;
                res.stage_phr_fused_decode_us += phr_decode_us;
                res.stage_phr_fused_decode_ns += phr_decode_ns;
                res.stage_phr_fused_symbols =
                    static_cast<uint32_t>(phr_symbols);
                clock.lap(res.stage_phr_us, res.stage_total_us);
                // A SECDED correction needs the full-stream tail-energy
                // guard.  The reduced prefix cannot reproduce it, so keep
                // the existing conservative full-stream retry.
                if (fused_ok && res.phr.ok && !res.phr.secded_corrected) {
                    out.phr_fused_used = true;
                } else {
                    ++res.stage_phr_fused_fallbacks;
                    ok = false;
                }
            } else {
                // The explicit option only supports the full integer-grid
                // CMF.  Do not mix a fused PHR request with the legacy PHR
                // kernel; let the single full-stream retry below decide.
                ok = false;
            }
        } else {
            ok = stage_phr(scratch.soft_chips, profile, res.ns_sfd,
                           openuwb::hrp::kHrpChipsPerSymbol, res.phr, scratch);
            clock.lap(res.stage_phr_us, res.stage_total_us);
        }
    }
    if (ok && !out.phr_fused_used && res.phr.secded_corrected) {
        // The legacy PHR path can inspect the full-range tail energy when
        // SECDED corrected a longer length.  The prefix cannot, so retry
        // the complete stream rather than silently changing that decision.
        ok = false;
    }
    return ok;
}

enum class FusedPayloadOutcome {
    NotRun,
    Succeeded,
    FailedToFallback,
};

FusedPayloadOutcome try_fused_payload_decode(
    const std::complex<float>* rx,
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    bool integer_grid_ok,
    bool phr_fused_used,
    DerotatedSpan& derotated_span,
    StageClock& clock,
    PayloadSubTimers& payload_sub,
    DemodScratch& scratch,
    DemodResult& res)
{
    if (!cmf_uses_fused_payload(profile.decode.cmf_path) || !integer_grid_ok)
        return FusedPayloadOutcome::NotRun;

    const bool fused_supported =
        !res.cir.cir_filter_taps.empty() &&
        (profile.decode.fused_sfo_track ||
         integer_chip_grid_at(res.cir.samples_per_chip,
                              rxfusion::kSamplesPerChip,
                              profile.decode.fused_gate_ppm * 1e-6)) &&
        profile.cir.rake_top_k == 0 &&
        profile.cir.soft_chip_mode != openuwb::hrp::rx::CirSoftChipMode::Rake &&
        profile.cir.soft_chip_mode != openuwb::hrp::rx::CirSoftChipMode::Bypass &&
        scratch.softchip.prepared;
    if (!fused_supported)
        return FusedPayloadOutcome::NotRun;

    // Payload-region derotation is fused exactly into the CMF template and
    // per-symbol phase below, so this path deliberately does not rotate the
    // payload interval into `scratch.derotated`.  `pay_derot` therefore stays
    // at 0 and the cost is visible where it is actually spent (`pay_soft`).
    // Fail-safe: the full-stream fallback and the non-fused on-demand path
    // still rotate their own ranges before reading `scratch.derotated`.
    (void)derotated_span;

    ++res.stage_fused_attempts;
    uint64_t fused_template_us = 0;
    uint64_t fused_correlate_us = 0;
    uint64_t fused_decode_us = 0;
    uint64_t fused_decode_ns = 0;
    size_t fused_symbols = 0;
    const std::vector<int8_t>* cached_g0 =
        (phr_fused_used && scratch.fused_phr.decisions_valid)
            ? &scratch.fused_phr.g0
            : nullptr;
    const std::vector<int8_t>* cached_g1 =
        (phr_fused_used && scratch.fused_phr.decisions_valid)
            ? &scratch.fused_phr.g1
            : nullptr;
    // Same cache, soft form: the fused PHR LLRs feed the payload
    // soft retry without re-demodulating the PHR field.
    const std::vector<float>* cached_llr0 =
        (phr_fused_used && scratch.fused_phr.decisions_valid)
            ? &scratch.fused_phr.llr0
            : nullptr;
    const std::vector<float>* cached_llr1 =
        (phr_fused_used && scratch.fused_phr.decisions_valid)
            ? &scratch.fused_phr.llr1
            : nullptr;
    const double cfo_w_rad =
        2.0 * M_PI * res.cfo.cfo_hz / profile.sample_rate;
    const bool fused_ok = stage_payload_fused_cmf(
        rx, n, profile, res.timing, res.cir,
        scratch.soft_chips, res.ns_sfd, res.phr, res.payload,
        scratch, fused_template_us, fused_correlate_us,
        fused_decode_us, fused_decode_ns, fused_symbols,
        cached_g0, cached_g1, &payload_sub, cached_llr0,
        cached_llr1, cfo_w_rad);
    res.stage_fused_template_us += fused_template_us;
    res.stage_fused_correlate_us += fused_correlate_us;
    res.stage_fused_decode_us += fused_decode_us;
    res.stage_fused_decode_ns += fused_decode_ns;
    res.stage_fused_symbols = static_cast<uint32_t>(fused_symbols);
    clock.lap(res.stage_payload_us, res.stage_total_us);
    if (fused_ok && res.payload.fcs_pass) {
        res.status = DemodStatus::Success;
        demodulator_detail::maybe_diagnose_fir(profile, n, scratch, res);
        return FusedPayloadOutcome::Succeeded;
    }
    ++res.stage_fused_fallbacks;
    return FusedPayloadOutcome::FailedToFallback;
}

bool try_ondemand_extension_and_payload_decode(
    const std::complex<float>* rx,
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const openuwb::hrp::rx::DemodConfig& eff,
    size_t prefix_chips,
    DerotatedSpan& derotated_span,
    StageClock& clock,
    PayloadSubTimers& payload_sub,
    DemodScratch& scratch,
    DemodResult& res)
{
    const size_t final_budget = final_chip_budget(
        profile, res.ns_sfd.sfd_end_chip, res.phr.psdu_length);
    if (final_budget > prefix_chips) {
        // Compensate extension interval with refit CFO (Task A1)
        const size_t covered_hi =
            derotated_span.covers_with_cfo(
                derotated_span.range, res.cfo.cfo_hz, 0)
                ? derotated_span.range.hi
                : 0;
        const SampleRange pay_range =
            compute_ondemand_extension_rotation_range(
                n, profile, res.timing, res.cir.cir_filter_taps.size(),
                final_budget, covered_hi);
        if (!pay_range.empty()) {
            (void)rotate_uncovered_tail_range(
                rx, n, profile, pay_range, derotated_span, scratch, res);
        }

        CirResult ext = res.cir;
        const bool ext_ok = stage_softchips_from_cir(
            scratch.derotated.data(), n, eff, res.timing,
            ext, scratch, final_budget, prefix_chips);
        clock.add_elapsed(res.stage_cir_us, res.stage_total_us);
        if (!ext_ok)
            return false;

        res.cir.soft_extend_us =
            ext.soft_fir_us + ext.postprocess_us;
        res.cir.soft_fir_us += ext.soft_fir_us;
        res.cir.postprocess_us += ext.postprocess_us;
        res.cir.soft_chip_count = ext.soft_chip_count;
        res.cir.extended_chip_count = ext.extended_chip_count;
        res.cir.on_demand_extended = ext.on_demand_extended;
        res.cir.samples_per_chip = ext.samples_per_chip;
    }

    const bool ok = stage_payload_fcs(
        scratch.soft_chips, profile, res.phr, res.ns_sfd,
        openuwb::hrp::kHrpChipsPerSymbol, res.payload, scratch, &payload_sub);
    clock.lap(res.stage_payload_us, res.stage_total_us);
    if (!ok || !res.payload.fcs_pass)
        return false;

    res.status = DemodStatus::Success;
    demodulator_detail::maybe_diagnose_fir(profile, n, scratch, res);
    return true;
}

void run_on_demand_with_full_stream_fallback(
    const std::complex<float>* rx,
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const openuwb::hrp::rx::DemodConfig& eff,
    bool integer_grid_ok,
    DerotatedSpan& derotated_span,
    StageClock& clock,
    PayloadSubTimers& payload_sub,
    DemodScratch& scratch,
    DemodResult& res)
{
    PrefixPhrAttempt prefix_phr;
    bool ok = run_prefix_cir_ns_sfd_and_phr(
        n, profile, eff, integer_grid_ok, clock, scratch, res, prefix_phr);
    if (ok) {
        const FusedPayloadOutcome fused_outcome = try_fused_payload_decode(
            rx, n, profile, integer_grid_ok, prefix_phr.phr_fused_used,
            derotated_span, clock, payload_sub, scratch, res);
        if (fused_outcome == FusedPayloadOutcome::Succeeded)
            return;
        if (fused_outcome == FusedPayloadOutcome::FailedToFallback) {
            ok = false;
        } else {
            ok = try_ondemand_extension_and_payload_decode(
                rx, n, profile, eff, prefix_phr.prefix_chips,
                derotated_span, clock, payload_sub, scratch, res);
        }
    }
    if (!ok) {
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
}

} // namespace

DemodResult demodulate_burst(const std::complex<float>* rx,
                                  size_t n,
                                  const openuwb::hrp::rx::DemodConfig& profile,
                                  uint64_t packet_id,
                                  int64_t predicted_start,
                                  int64_t window_start,
                                  const std::vector<std::complex<float>>& template_wf,
                                  DemodScratch& scratch,
                                  DemodDiagnostics* diag)
{
    DemodResult res;
    res.packet_id = packet_id;
    res.predicted_start_sample = predicted_start;
    res.window_start_sample = window_start;
    res.sync_strategy = profile.timing.sync_strategy;
    // The fused PHR decisions are packet-scoped; never let the joint payload
    // Viterbi consume a previous packet's cache.
    scratch.begin_packet();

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
        finalize_demod_result(res, payload_sub, window_start, &scratch, diag);
    };

    // Per-stage wall-clock timing.  `tick` advances a lap clock; each lap
    // records the elapsed µs into the stage field AND accumulates the running
    // total, so early-failure paths still attribute the failed stage's time.
    StageClock clock;

    // Stage 1: timing (seed = rel_seed if inside this window, else -1)
    const bool t_ok = stage_timing(rx, n, profile, template_wf, rel_seed,
                                   res.timing, scratch);
    clock.lap(res.stage_timing_us, res.stage_total_us);
    res.stage_timing_coarse_us = scratch.timing_diag.coarse_search_us;
    res.stage_timing_fine_track_us = scratch.timing_diag.fine_track_us;
    if (!t_ok) {
        res.status = DemodStatus::TimingFailed;
        rebase();
        return res;
    }
    SyncBootstrapState sync_state;
    if (!demodulator_detail::run_initial_cfo_and_bootstrap_sfd(
            rx, n, profile, template_wf, clock, scratch, res, sync_state)) {
        rebase();
        return res;
    }

    // Integer chip-grid admission: use the period estimate (derived from Stage-2
    // CFO when rx_sfo_from_cfo is enabled, or Stage-1 timing OLS otherwise).
    // The decision must be made here and not later, because it controls three
    // coupled things:
    //   * the second CFO rotation range (a narrowed range is only valid when
    //     the on-demand prefix is actually used),
    //   * whether the on-demand prefix is generated at all,
    //   * whether the fused PHR/payload CMF may run.
    // Mixing them -- e.g. narrowing the rotation and shortening the prefix but
    // then refusing the fused CMF -- leaves the payload decoder without PHR
    // soft chips, which fails the FCS and triggers a full-stream retry
    // (~16 ms/packet instead of ~2.6 ms).  Measured on the X410 capture with a
    // 1.5 ppm gate: 16% of packets hit exactly that path.
    const auto execution = plan_packet_execution(profile, res.timing);
    const bool integer_grid_ok = execution.integer_grid_ok;
    const auto& eff = execution.effective_profile;
    if (!integer_grid_ok)
        ++res.stage_grid_rejects;

    if (!demodulator_detail::anchor_and_verify_final_sfd(
            rx, n, eff, template_wf, integer_grid_ok,
            sync_state, clock, scratch, res)) {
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
    if (!estimate_cir(rx, n, eff, res.timing,
                      scratch.cached_seq.pcode, res.cir, scratch,
                      res.cfo.cfo_hz)) {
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

    // Stage 4: soft-chip CMF + PHR + payload/FCS on the CFO-compensated frame.
    const bool on_demand_path = integer_grid_ok &&
                                cmf_uses_on_demand(eff.decode.cmf_path);
    if (on_demand_path) {
        run_on_demand_with_full_stream_fallback(
            rx, n, profile, eff, integer_grid_ok,
            sync_state.derotated_span, clock, payload_sub, scratch, res);
    } else {
        run_primary_full_stream_decode(
            n, profile, eff, clock, payload_sub, scratch, res);
    }
    rebase();
    return res;
}

} // namespace openuwb::hrp::rx
