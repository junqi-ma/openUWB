/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Native TX burst pipeline driving openuwb::radio::ITxBurstSink over BurstScheduleGrid.
 *
 * Two execution paths:
 *   - static: frame_source == null or is_static() == true.  The legacy
 *     single-buffer zero-copy loop is kept byte-for-byte; no synthesis
 *     thread and no slot pool are started.
 *   - real-time: a preallocated TxSlotPool is filled by 1..N synthesis
 *     workers and drained in sequence order by the send thread, which keeps a
 *     low-jitter device-time estimate and supports per-frame PRI / tuning.
 */
#pragma once

#include <openuwb/support/api.h>
#include <openuwb/radio/tx_burst_sink.h>
#include <openuwb/runtime/core/stop_token.h>
#include <openuwb/support/domain_config.h>
#include <openuwb/support/burst_schedule_grid.h>
#include <openuwb/runtime/tx/tx_frame_source.h>
#include <openuwb/phy/hrp/tx/waveform_synthesizer.h>

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace openuwb {
namespace runtime { namespace tx {

/// Backend selected by TxEngine when it owns the sink (no injected backend).
enum class TxBackendKind : uint8_t {
    Uhd = 0,
    FileSink = 1,
    Fake = 2,
};

struct TxEngineConfig {
    support::TxConfig domain_cfg;
    openuwb::hrp::tx::SynthConfig waveform;
    openuwb::radio::TxBurstConfig burst;
    support::BurstScheduleConfig scheduler;
    uint64_t max_pulses = 0;    // 0 = unlimited until duration_s or stop
    double duration_s = 0.0;    // <= 0 = unlimited until max_pulses or stop
    double arm_delay_s = 0.05;
    bool dynamic_seq = false;   // overwrite first 4 bytes of PSDU with seq counter
    bool dry_run = false;

    /// Real-time frame source.  Null keeps the legacy single-frame loop
    /// (synthesize_default()).  A static source also stays on the legacy path.
    /// Resource root passed to runtime::resolve_tx_resampler_taps().
    std::string resource_dir;
    /// Optional pre-built .sc16/.cf32 waveform file (legacy static path).
    std::string waveform_file;
    /// Preloaded TX resampler taps; empty = load via ResourceLocator.
    std::vector<float> resampler_taps;

    std::shared_ptr<ITxFrameSource> frame_source;
    /// Preallocated slot ring depth (2..32).  0 selects the default 6.
    size_t slot_depth = 6;
    /// Synthesis workers for the real-time path (1..8).
    size_t synth_workers = 1;
    /// Use the sparse synthesizer when the frame pulse is supported.
    bool enable_sparse_synth = true;
    /// Re-anchor the device-time grid from the backend every N seconds.
    double resync_period_s = 1.0;
    /// Minimum lead time above the current device estimate, in samples.
    int64_t lead_ticks = 256;
    /// Use steady_clock extrapolation between device_time_ticks() RPCs.
    /// Disable for backends (Fake/File) whose device time only advances on
    /// send_burst, where wall-clock extrapolation would diverge.
    bool estimate_device_time = false;

    /// Unified stop contract: checked alongside TxEngine::request_stop().
    runtime::StopToken stop_token{};
    /// Backend constructed by TxEngine when no sink is injected.
    TxBackendKind backend_kind = TxBackendKind::Uhd;
    /// Output .sc16 path for TxBackendKind::FileSink (must be non-empty).
    std::string sink_file;
    /// Fake backend device-time auto advance in ticks; <= 0 selects
    /// scheduler.pri_num.
    int64_t fake_auto_advance_ticks = 0;
};

struct TxEngineStats {
    uint64_t pulses_attempted = 0;
    uint64_t pulses_sent = 0;
    uint64_t pulses_failed = 0;
    uint64_t skipped_slots = 0;
    uint64_t late_commands = 0;
    uint64_t total_samples_sent = 0;
    uint64_t burst_samples = 0;
    double elapsed_s = 0.0;
    radio::TxAsyncCounts tx_async;

    // Real-time path counters.
    uint64_t frames_generated = 0;
    uint64_t frames_skipped = 0;
    uint64_t frames_underrun = 0;
    uint64_t frames_fallback_legacy = 0;
    uint64_t prefix_snapshot_hits = 0;
    uint64_t tunes = 0;
    uint64_t slot_pool_max_depth = 0;
    uint64_t synth_us_total = 0;
    uint64_t synth_us_max = 0;
    uint64_t synth_us_min = 0;
    /// Opt-in per-stage sums, filled when UWB_TX_SPARSE_PROFILE=1.
    hrp::tx::SparseSynthProfile profile_total;
    double build_us_total = 0.0;
    double event_gen_us_total = 0.0;
    uint64_t events_total = 0;
    uint64_t prefix_samples_total = 0;
};

class UWB_API TxEngine {
public:
    TxEngine(const TxEngineConfig& cfg, openuwb::radio::ITxBurstSink& backend);
    /// Own the backend: run() constructs it from cfg_.backend_kind and
    /// fail-closes when the requested backend is unavailable in this build.
    explicit TxEngine(const TxEngineConfig& cfg);

    bool run(TxEngineStats& stats_out, std::string& error);
    void request_stop();
    bool stop_requested() const noexcept
    {
        return stop_requested_.load(std::memory_order_acquire) ||
               cfg_.stop_token.stop_requested();
    }

private:
    TxEngineConfig cfg_;
    openuwb::radio::ITxBurstSink* backend_ = nullptr;
    std::atomic<bool> stop_requested_{ false };
};

} } // namespace runtime::tx
} // namespace openuwb
