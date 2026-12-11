// SPDX-License-Identifier: GPL-3.0-or-later
#include "internal/rx_pipeline.h"
#include "demodulator_internal.h"
#include "channel/cir_estimator.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace openuwb::hrp::rx::demodulator_detail {

// Diagnostic-only segmented FIR replay.  It is intentionally outside the
// lap/add_elapsed parents and only runs when the explicit diagnostic
// profile flag is set; formal timing runs leave it off.
void maybe_diagnose_fir(
    const openuwb::hrp::rx::DemodConfig& profile,
    size_t n,
    DemodWorkspace& workspace,
    DemodResult& res)
{
    if (!workspace.diagnose_fir_segments)
        return;
    if (!(res.cir.ok && res.ns_sfd.ok && res.phr.ok && res.payload.ok))
        return;
    const size_t tap_count = res.cir.cir_filter_taps.size();
    if (tap_count == 0 || tap_count > 64 || res.cir.soft_chip_count == 0)
        return;
    const int64_t chip_start =
        res.timing.preamble_start_sample + static_cast<int64_t>(tap_count) -
        static_cast<int64_t>(profile.cir.pre_samples) - 1;
    if (chip_start < 0)
        return;
    size_t payload_symbols = 0;
    if (res.phr.psdu_length > 0) {
        const size_t psdu_bits =
            static_cast<size_t>(res.phr.psdu_length) * 8;
        const size_t num_blocks = (psdu_bits + 329) / 330;
        payload_symbols = psdu_bits + 48 * num_blocks;
    }
    detail::SoftFirSegments segments;
    if (!detail::diagnose_softchip_fir_segments(
            workspace.derotated.data(), n, res.cir.cir_filter_taps.data(),
            tap_count, chip_start, res.cir.soft_chip_count,
            res.cir.samples_per_chip, res.ns_sfd, res.phr,
            payload_symbols, workspace.corr, segments))
        return;
    res.diag_fir_valid = 1;
    res.diag_fir_preamble_us = segments.preamble_us;
    res.diag_fir_sfd_us = segments.sfd_us;
    res.diag_fir_phr_us = segments.phr_us;
    res.diag_fir_payload_us = segments.payload_us;
    res.diag_fir_extra_us = segments.extra_us;
    res.diag_fir_preamble_chips = static_cast<uint32_t>(
        segments.preamble_chips);
    res.diag_fir_sfd_chips = static_cast<uint32_t>(segments.sfd_chips);
    res.diag_fir_phr_chips = static_cast<uint32_t>(segments.phr_chips);
    res.diag_fir_payload_chips = static_cast<uint32_t>(
        segments.payload_chips);
    res.diag_fir_extra_chips = static_cast<uint32_t>(segments.extra_chips);
}

} // namespace openuwb::hrp::rx::demodulator_detail

namespace openuwb::hrp::rx {

namespace {
void set_payload_stage_timers(DemodResult& res, const PayloadSubTimers& payload_sub)
{
    res.stage_payload_soft_us = payload_sub.soft_us;
    res.stage_payload_viterbi_us = payload_sub.viterbi_us;
    res.stage_payload_rs_us = payload_sub.rs_us;
    res.stage_payload_crc_us = payload_sub.crc_us;
    res.stage_payload_other_us = payload_sub.other_us;
    res.stage_payload_derotate_us = payload_sub.other_derotate_us;
    res.stage_payload_fused_calls = payload_sub.fused_calls;
    res.stage_payload_legacy_calls = payload_sub.legacy_calls;
}
} // namespace

void shift_demod_result_coordinates(DemodResult& res, int64_t delta,
                                   bool include_bootstrap_sfd)
{
    if (delta == 0)
        return;
    if (res.timing.ok) {
        res.timing.preamble_start_sample += delta;
        res.timing.preamble_start_uncropped += delta;
    }
    if (res.cfo.ok) {
        res.cfo.fit_first_peak_sample += delta;
        res.cfo.fit_last_peak_sample += delta;
    }
    if (res.sfd.ok) {
        res.sfd.sfd_start_sample += delta;
        res.sfd.sfd_end_sample += delta;
    }
    if (include_bootstrap_sfd) {
        if (res.sfd_initial_predicted_sample >= 0)
            res.sfd_initial_predicted_sample += delta;
        if (res.sfd_bootstrap_detected_sample >= 0)
            res.sfd_bootstrap_detected_sample += delta;
    }
    if (res.cir.ok)
        res.cir.first_path_sample += delta;
}

void reset_demod_stage_timers(DemodResult& res)
{
    res.stage_total_us = 0;
    res.stage_timing_us = res.stage_timing_coarse_us = res.stage_timing_fine_track_us = 0;
    res.stage_cfo_us = res.stage_cfo_fit_us = res.stage_cfo_rotate_us = 0;
    res.stage_cfo_rotation_passes = res.stage_cfo_rotation_kernels = 0;
    res.stage_cfo_rotated_samples = 0;
    res.stage_sfd_us = res.stage_sfd_bootstrap_us = res.stage_sfd_cfo_refit_us = 0;
    res.stage_sfd_final_us = res.stage_sfd_anchor_other_us = 0;
    res.cfo.fit_us = res.cfo.rotate_us = 0;
    res.cfo_refit_fit_us = res.cfo_refit_rotate_us = 0;
    res.cfo_refit_hz = res.cfo_refit_phase_drift_rad = 0.0;
    res.cfo_refit_peaks = res.cfo_refit_action = 0;
    res.cfo_refit_span_samples = 0;
    res.stage_cir_us = res.cir.cir_estimate_us = 0;
    res.cir.soft_fir_us = res.cir.postprocess_us = res.cir.sync_phase_us = 0;
    res.stage_ns_sfd_us = res.stage_phr_us = res.stage_payload_us = 0;
    res.diag_fir_valid = 0;
    set_payload_stage_timers(res, {});
}

void finalize_demod_result(DemodResult& res, const PayloadSubTimers& payload_sub,
                           int64_t window_start, const DemodWorkspace* workspace,
                           DemodDiagnostics* diag, bool rebase_bootstrap_sfd)
{
    set_payload_stage_timers(res, payload_sub);
    // Stage B4 diagnostics export (single point covering every exit path):
    // counters come from the resident workspace copy; peak trains are copied
    // from the resident workspace buffers and rebased exactly as the former
    // TimingResult::peak_samples were.
    if (diag && workspace) {
        diag->timing = workspace->timing_diag;
        diag->telemetry = workspace->telemetry;
        diag->timing.peak_samples = workspace->peaks;
        diag->timing.peak_metrics = workspace->peak_values;
        diag->timing.peak_corr = workspace->peak_corr;
        if (window_start != 0 && res.timing.ok) {
            for (auto& p : diag->timing.peak_samples)
                p += window_start;
        }
    }
    shift_demod_result_coordinates(res, window_start, rebase_bootstrap_sfd);
}

} // namespace openuwb::hrp::rx
