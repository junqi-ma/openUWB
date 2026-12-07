/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Receiver-side configuration for the HRP burst demodulator.
 *
 * The air-interface parameters (codes, SFD sequences, symbol geometry) live
 * in <openuwb/phy/hrp/common/frame_params.h>.  This header owns only the
 * receiver policy: timing search, CFO/SFO, CIR/RAKE and decode options.
 */

#pragma once

#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/support/defaults.h>

#include <cstddef>
#include <cstdint>
#include <utility>

namespace openuwb {
namespace hrp {
namespace rx {

inline constexpr double kMaxFramePayloadSamples = 154624.0; // 127 B BPRF
inline constexpr double kIntegerGridCeilingPpm =
    1.0 / kMaxFramePayloadSamples * 1e6;

enum class CirSoftChipMode : uint8_t {
    Auto = 0,   // full for K=0, sparse RAKE for K>0 (legacy behavior)
    Full = 1,   // complete CIR matched filter
    Rake = 2,   // sparse Top-K coherent combining
    Bypass = 3, // strongest-path chip sampling, no channel matched filter
};

enum class SyncStrategy : int {
    Acquire = 0, // wide/blind acquisition (full-period CIR accumulation + Boxcar leading-edge)
    Locked = 1   // bounded ROI around the predicted origin only; an ROI
                 // miss is a tracking failure, never a wide scan
};

inline const char* sync_strategy_name(SyncStrategy s)
{
    switch (s) {
    case SyncStrategy::Acquire:
        return "acquire";
    case SyncStrategy::Locked:
        return "locked";
    }
    return "unknown";
}

/// Orthogonal CMF/soft-chip execution path selector (replaces overlapping bools).
enum class CmfPathMode : uint8_t {
    LegacyDense = 0,       // full-stream soft-chip CMF
    OnDemandPrefix = 1,    // prefix soft-chips + PHR-length extend
    FusedPayload = 2,      // on-demand PHR + fused payload CMF
    FusedPhrAndPayload = 3 // fused PHR + fused payload CMF
};

inline bool cmf_uses_on_demand(CmfPathMode m)
{
    return m != CmfPathMode::LegacyDense;
}

inline bool cmf_uses_fused_payload(CmfPathMode m)
{
    return m == CmfPathMode::FusedPayload || m == CmfPathMode::FusedPhrAndPayload;
}

inline bool cmf_uses_fused_phr(CmfPathMode m)
{
    return m == CmfPathMode::FusedPhrAndPayload;
}

/// SFD-anchored CFO refit policy.
enum class CfoRefitMode : int {
    Always = 0, // Legacy: always refit and run the second derotation
    Auto = 1,   // Skip second derotation when Stage-2 fit agrees within refit_skip_rad
    Skip = 2    // Skip second derotation (range containment check still enforced)
};

struct TimingConfig {
    SyncStrategy sync_strategy = SyncStrategy::Acquire;
    double period_tolerance_pct = 2.0; // SYNC period deviation tolerance
    size_t min_valid_peaks = 8;        // min SYNC peaks to accept timing
    size_t search_margin = 40960;      // ~41 us @ 998.4e6
    size_t coarse_stride = 14;         // coarse preamble acquisition stride
    size_t max_backtrack_symbols = 40; // timing backtrack limit (SYNC grid)
    size_t track_radius = 8;           // +/-sample half-width of per-SYNC local refine
    size_t post_guard_samples = 4096;
    size_t seed_refine_radius = 0;     // 0 => legacy max(256, coarse_stride)

    // LockedBounded parameters
    size_t locked_roi_samples = 256;
    size_t locked_inner_symbols = 4;
    bool locked_allow_backtrack = false;
    bool locked_grid_timing = true;
    size_t locked_grid_anchor_count = 16;
    size_t locked_grid_min_anchors = 4;
    bool locked_tail_probe = true;
    size_t locked_tail_probe_step = 8;
    size_t locked_tail_probe_confirm = 2;

    // Matched-filter & PAR gates
    bool sparse = false;
    bool shaped_sparse = false;
    bool seed_refine_tail = false;
    bool sync_par_only = false;
    bool sfd_par_only = false;
    bool par_confirm = false;
    bool sync_par_three_samples = false;
    bool sfd_par_three_samples = false;

    // Wide-window interval probe (blind acquisition only)
    bool wide_interval_probe = false;
    size_t wide_probe_step_symbols = 42;
    size_t wide_probe_fold_symbols = 4;
    bool wide_probe_fallback = false;
};

struct CfoConfig {
    size_t skip_initial_repetitions = 24;
    size_t min_fit_repetitions = 32;
    bool fast_cfo_rotation = false;
    CfoRefitMode refit_mode = CfoRefitMode::Always;
    double refit_skip_rad = 0.10;
    size_t refit_min_peaks = 64;
    bool sfo_from_cfo = true;
    double carrier_freq_hz = 6489.6e6; // IEEE 802.15.4a/z CH5 default (Hz)
    bool locked_zero = false;          // monostatic slow-time phase lock
};

struct CirConfig {
    size_t pre_samples = 8;
    size_t post_samples = 30;
    size_t skip_initial_repetitions = 10;
    size_t repetitions = 54;
    size_t rake_top_k = 0;
    CirSoftChipMode soft_chip_mode = CirSoftChipMode::Auto;
    float detection_threshold = 0.3f;
    float sfd_detection_threshold = 0.3f;
    float radar_verification_threshold = 0.25f;
    bool tap_denoise = false;
};

struct DecodeConfig {
    CmfPathMode cmf_path = CmfPathMode::LegacyDense;
    bool fast_sfd = false;
    bool bpm_known_hop = false;
    bool bpm_joint_ml = false;
    bool bpm_terminated_viterbi = false;
    bool bpm_ddpll = false;
    bool phr_phase_refine = false;
    double bpm_refine_prod_gate = 0.997;
    double bpm_refine_phase_gate = 0.90;
    bool fused_sfo_track = false;
    double fused_gate_ppm = 6.468;
    bool stop_after_sfd = false;
    bool stop_after_cir = false;
};

struct HrpDemodConfig {
    double sample_rate = openuwb::hrp::kHrpWorkSampleRateHz;
    double mean_prf_mhz = openuwb::hrp::kHrpMeanPrfMHz;
    openuwb::hrp::HrpFrameParams frame{};

    TimingConfig timing{};
    CfoConfig cfo{};
    CirConfig cir{};
    DecodeConfig decode{};

    static HrpDemodConfig Default() { return HrpDemodConfig{}; }

    static HrpDemodConfig ReferenceMatlabDefault(
        openuwb::hrp::HrpFrameParams frame_params = {})
    {
        HrpDemodConfig cfg;
        cfg.frame = std::move(frame_params);
        return cfg;
    }

    static HrpDemodConfig RealtimeFastDefault(
        openuwb::hrp::HrpFrameParams frame_params = {})
    {
        HrpDemodConfig cfg;
        cfg.frame = std::move(frame_params);
        cfg.decode.fast_sfd = true;
        cfg.decode.cmf_path = CmfPathMode::FusedPhrAndPayload;
        cfg.timing.sparse = true;
        cfg.timing.seed_refine_tail = true;
        cfg.cfo.fast_cfo_rotation = true;
        cfg.cfo.sfo_from_cfo = true;
        cfg.cfo.refit_mode = CfoRefitMode::Auto;
        return cfg;
    }
};

struct Dw1000Profile {
    double sample_rate = openuwb::hrp::kHrpWorkSampleRateHz;
    double mean_prf_mhz = openuwb::hrp::kHrpMeanPrfMHz;
    size_t code_index = 10;
    size_t preamble_repetitions = 64;
    const char* sfd_mode = "4z2";
    double data_rate_mbps = 6.81;
    size_t max_psdu_bytes = 127;

    size_t cir_pre_samples = 8;
    size_t cir_post_samples = 30;
    size_t cir_skip_initial_repetitions = 10;
    size_t cir_repetitions = 54;
    size_t cfo_skip_initial_repetitions = 24;
    size_t cfo_min_fit_repetitions = 32;
    size_t cir_rake_top_k = 0;
    CirSoftChipMode cir_soft_chip_mode = CirSoftChipMode::Auto;

    double period_tolerance_pct = 2.0;
    size_t min_valid_peaks = 8;
    float cir_detection_threshold = 0.3f;
    float sfd_detection_threshold = 0.3f;
    float radar_verification_threshold = 0.25f;

    size_t timing_search_margin = 40960;
    size_t timing_coarse_stride = 16;
    size_t timing_max_backtrack_symbols = 40;
    size_t timing_track_radius = 8;
    size_t post_guard_samples = 4096;

    static Dw1000Profile Default() { return Dw1000Profile{}; }

    HrpDemodConfig as_qm35825() const
    {
        HrpDemodConfig p;
        p.sample_rate = sample_rate;
        p.mean_prf_mhz = mean_prf_mhz;
        p.frame.code_index = code_index;
        p.frame.sync_repetitions = preamble_repetitions;
        p.frame.sfd_mode = sfd_mode ? sfd_mode : "4z2";
        p.frame.data_rate_mbps = data_rate_mbps;
        p.frame.max_psdu_bytes = max_psdu_bytes;
        p.cir.pre_samples = cir_pre_samples;
        p.cir.post_samples = cir_post_samples;
        p.cir.skip_initial_repetitions = cir_skip_initial_repetitions;
        p.cir.repetitions = cir_repetitions;
        p.cfo.skip_initial_repetitions = cfo_skip_initial_repetitions;
        p.cfo.min_fit_repetitions = cfo_min_fit_repetitions;
        p.timing.period_tolerance_pct = period_tolerance_pct;
        p.timing.min_valid_peaks = min_valid_peaks;
        p.cir.detection_threshold = cir_detection_threshold;
        p.cir.sfd_detection_threshold = sfd_detection_threshold;
        p.cir.radar_verification_threshold = radar_verification_threshold;
        p.timing.search_margin = timing_search_margin;
        p.timing.coarse_stride = timing_coarse_stride;
        p.timing.max_backtrack_symbols = timing_max_backtrack_symbols;
        p.timing.track_radius = timing_track_radius;
        p.timing.post_guard_samples = post_guard_samples;
        return p;
    }
};

} // namespace rx
} // namespace hrp
} // namespace openuwb
