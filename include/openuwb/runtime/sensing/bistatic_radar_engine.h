/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Continuous bistatic radar RX pipeline modeled on openuwb_rx:
 *   IRxStreamSource (Replay / UHD / optional FixedToneCancel)
 *     -> power-of-two SC16 ring
 *     -> FoldedPreambleAcquirer + openuwb::hrp::rx::PeriodicLockTracker + AutocorrGate
 *     -> BoundedSlotPool<PacketJob> (N DSP workers: 65/48 resample -> optional
 *        SIC -> demodulate_burst -> complex CIR with CFO folding)
 *     -> ordered ICirSink (UCR5 UDP / .ucr4 / .jsonl)
 */
#pragma once

#include <openuwb/support/api.h>
#include <openuwb/phy/hrp/common/cir_record.h>
#include <openuwb/radio/uhd_config.h>
#include <openuwb/runtime/core/stop_token.h>
#include <openuwb/runtime/rx/cir_sink.h>
#include <openuwb/runtime/sensing/monostatic_radar_engine.h>
#include <openuwb/phy/hrp/rx/periodic_lock_tracker.h>
#include <openuwb/radio/rx_stream_source.h>
#include <openuwb/sensing/radar_cir_core.h>
#include <openuwb/sic/sic_unified.h>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

namespace openuwb {
namespace runtime { namespace rx { class ContinuousRxEngine; } }
namespace runtime { namespace sensing {

using openuwb::runtime::rx::ContinuousRxEngine;
using openuwb::runtime::rx::ICirSink;

struct BistaticRadarConfig {
    // Stream source
    std::string replay_file;
    bool paced_replay = false;
    double native_rate_hz = support::kNativeRate737p28MHz; // 737.28 MS/s required
    double center_freq_hz = 6489.6e6;
    std::string rx_taps_path;
    std::string resource_dir;

    // UHD RX configuration (when replay_file is empty and no custom_source)
    std::string uhd_args = "addr=192.168.10.2";
    std::string uhd_channel = "0";
    std::string uhd_antenna = "RX1";
    std::string uhd_subdev;
    double uhd_gain = 50.0;
    std::string uhd_clock_source = "internal";
    std::string uhd_time_source = "internal";

    // Optional fixed-frequency tone cancellation
    bool fixed_tone_cancel_enable = false;
    double fixed_tone_cancel_frequency_hz = -232.96e6;
    double fixed_tone_cancel_period_s = 0.02;
    double fixed_tone_cancel_training_s = 0.0005;

    // PHY / Radar / Lock parameters
    openuwb::sensing::RadarCirConfig radar_cfg;
    double nominal_period_s = 0.005;
    bool decode_payload = true;
    bool lock_require_fcs = true;
    size_t lock_verify_observations = 3;
    size_t locked_roi_samples = 256;
    size_t max_psdu_bytes = 127;

    // Optional SIC stage
    bool sic_enable = false;
    sic::SicUnifiedConfig sic_cfg;
    size_t sic_code_index = 10;
    size_t sic_sync_reps = 64;
    std::string sic_sfd_mode = "4z2";

    // Runtime sizing & stop limits
    size_t pool_capacity = 16;
    int dsp_workers = 1;
    size_t rx_block_samples = 65536;
    uint64_t max_pulses = 0;   // 0 = unlimited
    double duration_s = 0.0;   // <= 0 = unlimited

    // Unified stop contract (SIGINT/SIGTERM guard or caller-owned atomic).
    runtime::StopToken stop_token{};
};

struct BistaticRadarStats {
    uint64_t acq_seeds = 0;
    uint64_t windows_submitted = 0;
    uint64_t windows_completed = 0;
    uint64_t target_slots_submitted = 0;
    uint64_t dropped_admission = 0;
    uint64_t expired_slots = 0;
    uint64_t rx_gaps = 0;
    uint64_t cir_ok = 0;
    uint64_t cir_fail = 0;
    uint64_t demod_ok = 0;
    uint64_t demod_fcs_ok = 0;
    uint64_t demod_fail = 0;
    uint64_t sic_committed = 0;
    openuwb::hrp::rx::LockState final_lock_state = openuwb::hrp::rx::LockState::Acquire;
    uint64_t lock_entries = 0;
    uint64_t holdover_entries = 0;
    uint64_t reacquire_entries = 0;
    double learned_period_samples = 0.0;
    double learned_period_ppm = 0.0;
    double elapsed_s = 0.0;
};

class UWB_API BistaticRadarEngine {
public:
    BistaticRadarEngine(const BistaticRadarConfig& cfg, ICirSink* sink);

    void set_output_callback(BurstOutputCallback cb)
    {
        output_cb_ = std::move(cb);
    }

    bool run(BistaticRadarStats& stats_out,
             std::string& error,
             std::unique_ptr<radio::IRxStreamSource> custom_source = nullptr);

    void request_stop();
    bool stop_requested() const;

private:
    BistaticRadarConfig cfg_;
    ICirSink* sink_ = nullptr;
    BurstOutputCallback output_cb_;
    std::atomic<bool> stop_requested_{ false };
    std::atomic<ContinuousRxEngine*> active_engine_{ nullptr };
};

} } // namespace runtime::sensing
} // namespace openuwb
