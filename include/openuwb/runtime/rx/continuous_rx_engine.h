/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Continuous blind-acquire / periodic-lock receive engine.
 *
 * This is the streaming SDR receiver that used to live inside
 * apps/openuwb_rx/live_rx_session.cc:
 *
 *   radio::IRxStreamSource (UHD / paced or unpaced replay / timed replay)
 *     -> optional fixed-tone cancel decorator
 *     -> power-of-two native SC16 ring
 *     -> FoldedPreambleAcquirer + ScanGate
 *     -> PeriodicLockTracker (target + interference windows)
 *     -> BoundedSlotPool<PacketJob>
 *     -> RxBurstProcessor per worker (resample -> optional SIC -> demod)
 *     -> ContinuousRxEventSink (console reporter / radar stats)
 *
 * The engine owns no file or environment access: callers resolve taps and the
 * SYNC template and pass them in, exactly like the pure baseband layer.  The
 * only I/O is the stream source itself, which lives in openuwb_radio.
 */

#pragma once

#include <openuwb/support/api.h>
#include <openuwb/phy/hrp/common/grid_math.h>
#include <openuwb/support/result.h>
#include <openuwb/phy/hrp/rx/acq/folded_preamble_acquirer.h>
#include <openuwb/phy/hrp/rx/demod_config.h>
#include <openuwb/phy/hrp/rx/demod_diagnostics.h>
#include <openuwb/phy/hrp/rx/demod_result.h>
#include <openuwb/phy/hrp/rx/periodic_lock_tracker.h>
#include <openuwb/radio/rx_stream_source.h>
#include <openuwb/radio/uhd_rx_stream_source.h>
#include <openuwb/runtime/core/stop_token.h>
#include <openuwb/runtime/core/timed_rx_plan.h>
#include <openuwb/runtime/rx/cir_sink.h>
#include <openuwb/runtime/rx/scan_gate.h>
#include <openuwb/runtime/rx/tone_cancel_source.h>
#include <openuwb/runtime/rx/rx_burst_processor.h>
#include <openuwb/sic/sic_unified.h>

#include <atomic>
#include <complex>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace openuwb {
namespace runtime { namespace rx {

using openuwb::radio::UhdDeviceSourceConfig;

/// Per-packet cost telemetry (console protocol).
struct PacketCost {
    double queue_us = 0, resample_us = 0, sic_us = 0, demod_us = 0,
           retry_us = 0, compute_us = 0, cpu_us = 0;
    bool sic_executed = false;
    int sic_level = 0; // 0=L0, 1=L1, 2=L2
    size_t worker = 0;
};

/// Aggregate admission counters carried into the FINAL console line.
struct RxSubmissionSummary {
    uint64_t acq_seeds = 0;
    uint64_t submit_attempts = 0;
    uint64_t admitted = 0;
    uint64_t dropped_queue = 0;
};

/// Human-readable demod status (PACKET status= field).
UWB_API const char* rx_status_name(openuwb::hrp::rx::DemodStatus s);

/// Packet provenance tag (path=... guard=...).
UWB_API std::string format_request_tag(const openuwb::runtime::rx::PacketRequest& req,
                                       bool include_residual = false,
                                       int64_t residual = 0);

/// Native-grid window geometry derived from the 998.4 -> 737.28 MS/s ratio
/// (48/65).  The live receiver uses it to validate the acquire / locked job
/// buffers against the PHY packet span and the resampler group delay.
struct LiveRxGeometry {
    size_t native_span = 0;             // packet window in native samples (includes 1024 margin)
    size_t locked_roi_native = 0;
    size_t resampler_delay_native = 0;
    size_t locked_pre_guard_min = 0;
};

/// Validate the acquire / locked target window geometry against the job
/// buffer.  Throws std::runtime_error when either window exceeds the buffer
/// or the locked pre-guard cannot cover the locked ROI plus the resampler
/// group delay and the 1024-sample margin.
UWB_API LiveRxGeometry validate_live_rx_geometry(
    size_t pre_guard,
    size_t locked_pre_guard,
    size_t post_guard,
    size_t window_capacity,
    size_t locked_roi,
    size_t resampler_taps,
    size_t sync_repetitions = 256,
    size_t sfd_symbols = 8,
    size_t max_psdu_bytes = 127,
    double native_sample_rate_hz = 737.28e6, size_t stage2_taps = 0);

/// Result-returning form of `validate_live_rx_geometry` (Stage C2):
/// InvalidArgument carries the same message the throwing form raises.
UWB_API support::Result<LiveRxGeometry> try_validate_live_rx_geometry(
    size_t pre_guard,
    size_t locked_pre_guard,
    size_t post_guard,
    size_t window_capacity,
    size_t locked_roi,
    size_t resampler_taps,
    size_t sync_repetitions = 256,
    size_t sfd_symbols = 8,
    size_t max_psdu_bytes = 127,
    double native_sample_rate_hz = 737.28e6, size_t stage2_taps = 0);

/// Receiver event sink.  The engine never writes to stdout itself; the app
/// (ConsoleReporter) and the radar engines implement this interface.
class UWB_API ContinuousRxEventSink {
public:
    virtual ~ContinuousRxEventSink() = default;

    virtual void info(std::string line) = 0;

    virtual void result(uint64_t id, int64_t seed, const std::string& state,
                        const openuwb::hrp::rx::DemodResult* r, double latency_ms,
                        bool full_retry, const PacketCost* cost,
                        const std::string& tag,
                        const openuwb::hrp::rx::DemodDiagnostics* diag = nullptr) = 0;

    virtual void snapshot(const runtime::rx::FixedToneCancelStats& st,
                          uint64_t gap_count, size_t backlog) = 0;

    virtual void finish(const RxSubmissionSummary& summary) = 0;
};

/// Blind acquisition frontend tuning.  The production frontend is always the
/// folded-preamble cross-correlation acquirer; the delayed-autocorrelation
/// scan was removed in the 2026-12-10 pruning pass.
struct ContinuousRxAcquisitionConfig {
    hrp::rx::PreambleXcorrConfig xcorr_config{};
    bool scan_suspend_when_locked = false;
    int64_t resume_lookback = -1;
    bool interference_enabled = true;
};

/// Complete engine configuration.  The app maps CLI flags onto this; the
/// radar engines map their own configs onto the same structure.
enum class RingLeasePolicy { Hold, EarlyCopy };

struct ContinuousRxConfig {
    double native_rate_hz = 737.28e6;
    double work_rate_hz = 998.4e6;

    // Resolved PHY resources (no file access in the engine).
    std::vector<float> resampler_taps;
    std::vector<float> resampler_stage2_taps;
    std::vector<std::complex<float>> sync_template;

    // Stream source.
    std::string replay_file;
    bool paced_replay = true;
    bool timed_live_uhd = false;
    double timed_acquire_burst_ms = 15;
    bool timed_mode = false;
    openuwb::runtime::TimedRxPlanConfig timed_plan{};
    double timed_t0_s = 0.0;
    openuwb::radio::UhdDeviceSourceConfig uhd{};

    // Fixed-tone cancellation (continuous mode only).
    bool tone_enable = false;
    double tone_frequency_hz = -232.96e6;
    double tone_period_s = 20.0e-3;
    double tone_training_s = 0.5e-3;
    size_t tone_raw_blocks = 128;
    bool tone_window_policy = false; // --tone-when-locked window

    // Ring / worker geometry.
    size_t pre_guard = 36864;
    size_t locked_pre_guard = 8192;
    size_t post_guard = 8192;
    size_t window_capacity = 450000;
    /// Native sample count submitted for a blind acquisition window.  The
    /// live receiver submits the whole job buffer; the bistatic radar submits
    /// its exact acquire window.
    size_t acquire_window_samples = 450000;
    std::string rx_trace_path;
    size_t rx_trace_capacity = 1u << 20;
    RingLeasePolicy ring_lease_policy = RingLeasePolicy::Hold;
    uint32_t ring_protect_timeout_us = 0;
    bool async_acquire_snapshot = false;
    double acquire_snapshot_ms = 15;
    bool locked_idle_discard = false;
    bool worker_side_dc_removal = false;
    size_t block_samples = 65536;
    size_t history_size = 1u << 21;
    size_t pool_capacity = 24;
    size_t worker_count = 2;

    // Lock tracking.  The caller builds the geometry and capacity.
    hrp::rx::PeriodicLockConfig lock_config{};
    bool lock_fcs_identity = true;
    bool use_locked_profile = false;
    // Identity fields stamped onto every LockObservation.  The live receiver
    // uses code 10 / 256 SYNC and independent CRC verification; the radar
    // engine uses its own code/repetitions and the demodulator's FCS bit.
    int lock_observation_code_index = 10;
    size_t lock_observation_preamble_repetitions = 256;
    std::string lock_observation_sfd_mode = "4z2";
    bool lock_observation_verify_crc = true;
    bool lock_observation_require_payload_ok = false;

    // Demodulation profiles and optional CIR retry policy.
    hrp::rx::DemodConfig acquire_profile{};
    hrp::rx::DemodConfig locked_profile{};
    bool auto_cir = false;

    ContinuousRxAcquisitionConfig acquisition{};

    // Optional SIC stage (one template view shared by every worker).
    openuwb::runtime::rx::PacketSicOptions sic_options{};

    // Optional per-packet CIR export (openuwb_rx --cir-udp).
    runtime::rx::ICirSink* rx_cir_sink = nullptr;
    double cir_center_freq_hz = 6489.6e6;

    // Worker / producer loop behaviour.
    double duration_s = 0.0;
    uint64_t max_windows = 0;
    const volatile std::sig_atomic_t* interrupted = nullptr;
    /// Unified stop contract.  Either the legacy raw flag above or this token
    /// may request a stop.
    runtime::StopToken stop_token{};
    // Optional override in interpolated samples. Derive from the FIR by default.
    double predicted_work_group_delay = -1.0;
    int64_t predict_work_sample(int64_t native) const
    {
        if (!resampler_stage2_taps.empty())
            return std::llround(dsp::Resampler1250To998p4::work_from_native(
                double(native), resampler_taps.size(), resampler_stage2_taps.size()));
        const double delay = predicted_work_group_delay >= 0.0
            ? predicted_work_group_delay : hrp::rx_delay_65x(resampler_taps.size());
        return std::llround(hrp::rx_work_from_native_65_48(double(native), delay));
    }
    bool assign_job_id_on_admit = false;
    bool explicit_slot_cursor = false;
    bool sync_lock_on_unpaced_replay = false;
    bool catch_worker_exceptions = true;
    bool report_interference_events = false;
    bool clamp_seed_window_to_valid_begin = false;
    bool break_on_target_drop = false;
    bool eof_flush_partial = false;
    int64_t min_preamble_native = 0;
    bool process_acquire_windows_in_timed_mode = false;

    /// Per-burst hook, called on the worker thread after demodulation.  The
    /// radar engine uses it for ordered CIR emission and payload statistics.
    std::function<void(const openuwb::runtime::rx::PacketRequest&,
                       const openuwb::runtime::rx::PacketProcessingResult&,
                       const std::complex<float>*, size_t)>
        packet_callback;
};

/// Result snapshot exposed after run() (also used to build the final lines).
struct ContinuousRxStats {
    uint64_t acq_seeds = 0;
    uint64_t submit_attempts = 0;
    uint64_t admitted = 0;
    uint64_t dropped_queue = 0;

    uint64_t cand_submit_attempts = 0, cand_admitted = 0, cand_dropped_queue = 0;
    uint64_t cand_incomplete = 0, cand_overrun = 0, cand_overlapping = 0;
    uint64_t cand_invalid_gap = 0, autocorr_ignored = 0;
    uint64_t target_slots = 0, target_dropped = 0, target_expired = 0;
    uint64_t dedup = 0, dedup_confirmed = 0, dedup_ambiguous = 0, unknown = 0;
    uint64_t interference_events = 0, target_dedup = 0;

    uint64_t windows_submitted = 0;
    uint64_t windows_completed = 0;
    uint64_t gaps = 0;
    uint64_t rx_seq_errors{}, rx_lost_samples{}, rx_timeouts{}, rx_other_errors{};
    uint64_t rx_overflows = 0;
    uint64_t ring_lease_stalls = 0;
    uint64_t idle_discarded_samples = 0;
    uint64_t ring_headroom_waits = 0;

    uint64_t frontend_samples = 0;
    double frontend_us = 0.0, frontend_copy_us = 0.0, frontend_scan_us = 0.0;

    hrp::rx::LockState final_lock_state = hrp::rx::LockState::Acquire;
    uint64_t lock_entries = 0, holdover_entries = 0, reacquire_entries = 0;
    double learned_period_samples = 0.0, learned_period_ppm = 0.0;

    uint64_t expected_slots = 0, lock_submitted = 0, lock_dropped_queue = 0;
    uint64_t expired = 0, not_detected = 0, decode_failed = 0;
    uint64_t sfd_ok = 0, lock_accepted = 0;
    uint64_t fcs_ok = 0, fcs_failed = 0, observations = 0, stale = 0;
    uint64_t duplicate = 0, identity_rejects = 0, out_of_grid = 0;
    uint64_t queue_full = 0, residual_outliers = 0, lock_slots = 0;
    uint64_t period_updates = 0, pre_guard_updates = 0;
    uint64_t discontinuity_events = 0;
    uint64_t candidates = 0, candidates_target = 0;
    uint64_t candidates_interference = 0, candidates_unknown = 0;

    uint64_t autocorr_suspend_events = 0, autocorr_resume_events = 0;
    uint64_t autocorr_suspended_samples = 0, autocorr_resume_backlog_samples = 0;
    uint64_t xcorr_windows = 0, xcorr_stage2 = 0, xcorr_seeds = 0;

    // Final lock model (LOCK_STATS).
    uint64_t lock_generation = 0, lock_epoch = 0;
    double period_samples = 0.0, t0_exact = 0.0, last_valid_origin = 0.0;
    uint64_t lock_holdover_length = 0;

    // Source / plan diagnostics.
    runtime::rx::FixedToneCancelStats source_stats{};
    openuwb::runtime::TimedRxPlanStats timed_stats{};
    bool timed_valid = false;

    double elapsed_s = 0.0;
};

class UWB_API ContinuousRxEngine {
public:
    explicit ContinuousRxEngine(ContinuousRxConfig cfg);

    ContinuousRxEngine(const ContinuousRxEngine&) = delete;
    ContinuousRxEngine& operator=(const ContinuousRxEngine&) = delete;

    /// Run until EOF / duration / max_windows / stop.  Returns true when the
    /// stream completed without a source or worker failure.
    bool run(ContinuousRxEventSink& sink,
             std::unique_ptr<radio::IRxStreamSource> custom_source = nullptr);

    void request_stop();
    bool stop_requested() const;

    const ContinuousRxConfig& config() const { return cfg_; }
    const ContinuousRxStats& stats() const { return stats_; }
    const std::string& error() const { return error_; }
    bool failed() const { return failed_; }

private:
    ContinuousRxConfig cfg_;
    ContinuousRxStats stats_{};
    std::string error_;
    bool failed_ = false;
    std::atomic<bool> stop_requested_{false};
};

} } // namespace runtime::rx
} // namespace openuwb
