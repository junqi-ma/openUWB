// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace openuwb {
namespace hrp { namespace rx {

// ---------------------------------------------------------------------------
// Stage 1 — timing experimental diagnostics (Stage B4 split).
//
// TimingResult is the compact production POD; everything that was formerly
// coupled into it for experiments (peak trains and strategy/probe counters)
// lives here instead.  Demodulate entry points fill this only when the
// caller supplies a DemodDiagnostics; with diag == nullptr the hot path
// maintains just the resident scratch counters (no vector copies).
// Peak vectors are export copies of the resident DemodScratch peak buffers,
// rebased by window_start exactly as TimingResult::peak_samples was before
// the split.
// ---------------------------------------------------------------------------
struct TimingDiagnostics {
    std::vector<int64_t> peak_samples;    // absolute position of each SYNC peak
    std::vector<float> peak_metrics;      // per-peak correlation metric
    // Per-peak SYNC matched-filter complex value (phase = CFO-bearing carrier
    // phase at that peak).  Same length as peak_samples.
    std::vector<std::complex<float>> peak_corr;
    // Initial seeded acquisition profile: stride-S coarse scan vs all other
    // timing work (setup, local refine, grid probes and SYNC tracking).
    uint64_t coarse_search_us = 0;
    uint64_t fine_track_us = 0;
    // Experimental narrow seed search (timing_seed_refine_radius != 0).
    // seed_search_us is the first seeded refine (child of fine_track_us, not
    // included in coarse_search_us).  Attempts/success/fallbacks count one
    // seeded call each, not SYNC symbols.
    uint64_t seed_search_us = 0;
    uint32_t seed_refine_narrow_attempts = 0;
    uint32_t seed_refine_narrow_success = 0;
    uint32_t seed_refine_fallbacks = 0;
    // Locked strategy diagnostics.  `bounded_legacy_scans` counts any
    // escalation to the stride coarse scan / whole-SYNC grid probe / long
    // backtrack; it MUST stay 0 under openuwb::hrp::rx::SyncStrategy::Locked, and a
    // nonzero value is a contract violation, not a tuning result.
    uint32_t bounded_attempts = 0;
    uint32_t bounded_success = 0;
    uint32_t bounded_failures = 0;
    uint32_t bounded_legacy_scans = 0;
    uint32_t bounded_inner_used = 0; // recovered from an inner SYNC, not SYNC #0
    size_t bounded_roi_samples = 0;
    uint32_t backtrack_symbols = 0;
    // Locked grid tracking (sparse anchors + single-point correlation).
    uint32_t grid_anchor_attempts = 0;
    uint32_t grid_anchor_hits = 0;
    uint32_t grid_single_points = 0;
    uint32_t grid_single_valid = 0;
    uint32_t grid_fallbacks = 0;
    // LockedBounded tail re-probe (failure path only).
    uint32_t tail_probe_attempts = 0;
    uint32_t tail_probe_hits = 0;
    int64_t tail_probe_k = -1;
    float tail_probe_best_metric = 0.0f;
    // Raw window maxima seen by the two low-SNR probe stages, BEFORE the
    // acceptance gate.
    float inner_probe_raw_max = 0.0f; // m = 0 inner-SYNC probe (+/-roi)
    float tail_probe_raw_max = 0.0f;  // narrow tail sweep (+/-32)
    // Timing buckets of the FIRST seeded search (the SFD-anchored timing
    // rebuild replaces TimingResult; these survive in diagnostics).  Diagnostic only.
    uint64_t initial_coarse_search_us = 0;
    uint64_t initial_fine_track_us = 0;

    // Clear counters and peak exports; vector capacities are retained so a
    // reused diagnostics object does not reallocate per packet.
    void reset()
    {
        peak_samples.clear();
        peak_metrics.clear();
        peak_corr.clear();
        coarse_search_us = 0;
        fine_track_us = 0;
        seed_search_us = 0;
        seed_refine_narrow_attempts = 0;
        seed_refine_narrow_success = 0;
        seed_refine_fallbacks = 0;
        bounded_attempts = 0;
        bounded_success = 0;
        bounded_failures = 0;
        bounded_legacy_scans = 0;
        bounded_inner_used = 0;
        bounded_roi_samples = 0;
        backtrack_symbols = 0;
        grid_anchor_attempts = 0;
        grid_anchor_hits = 0;
        grid_single_points = 0;
        grid_single_valid = 0;
        grid_fallbacks = 0;
        tail_probe_attempts = 0;
        tail_probe_hits = 0;
        tail_probe_k = -1;
        tail_probe_best_metric = 0.0f;
        inner_probe_raw_max = 0.0f;
        tail_probe_raw_max = 0.0f;
        initial_coarse_search_us = 0;
        initial_fine_track_us = 0;
    }
};

// Fine-grained fused PHR / payload stage telemetry counters (optional).
struct DemodTelemetry {
    uint32_t stage_softchip_fallbacks = 0;
    uint64_t stage_softchip_fallback_us = 0;
    uint32_t stage_grid_rejects = 0;
    uint32_t stage_fused_attempts = 0;
    uint32_t stage_fused_fallbacks = 0;
    uint32_t stage_fused_symbols = 0;
    uint64_t stage_fused_template_us = 0;
    uint64_t stage_fused_correlate_us = 0;
    uint64_t stage_fused_decode_us = 0;
    uint64_t stage_fused_decode_ns = 0;
    uint32_t stage_phr_fused_attempts = 0;
    uint32_t stage_phr_fused_fallbacks = 0;
    uint32_t stage_phr_fused_symbols = 0;
    uint64_t stage_phr_fused_template_us = 0;
    uint64_t stage_phr_fused_correlate_us = 0;
    uint64_t stage_phr_fused_decode_us = 0;
    uint64_t stage_phr_fused_decode_ns = 0;

    void reset() { *this = DemodTelemetry{}; }
};

// Per-packet diagnostics bundle handed to demodulate entry points.
struct DemodDiagnostics {
    TimingDiagnostics timing;
    DemodTelemetry telemetry;

    void reset()
    {
        timing.reset();
        telemetry.reset();
    }
};

} } // namespace hrp::rx
} // namespace openuwb
