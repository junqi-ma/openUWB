/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Radar burst-boundary controllers:
 *   - FreqPlanController : fixed / scan / manual center frequency control
 *   - JamPlanController  : dual-TX jammer delay, multi-TX layout & dwell sweep
 *   - PeakAlignController: closed-loop cal_delay_native tracking from CirRecord
 */
#pragma once

#include <openuwb/support/api.h>
#include <openuwb/radio/echo_multitx.h>
#include <openuwb/runtime/rx/cir_sink.h>
#include <openuwb/runtime/sensing/monostatic_radar_engine.h>

#include <array>
#include <atomic>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

namespace openuwb {
namespace runtime { namespace sensing {

using openuwb::runtime::rx::ICirSink;

struct FreqPlanConfig {
    std::string mode = "fixed"; // fixed | scan | manual
    double nominal_hz = 6489.6e6;
    double start_hz = 6489.6e6;
    double stop_hz = 6489.6e6;
    double step_hz = 0.0;
    size_t dwell_pulses = 1;
    bool once = true;
};

class UWB_API FreqPlanController {
public:
    explicit FreqPlanController(const FreqPlanConfig& cfg);

    /// Resolve target frequency for `pulse_index`. Returns false if `once`
    /// scan has finished or a manual "stop" command was received.
    bool target_for_pulse(uint64_t pulse_index, double& out_freq_hz);

    /// Apply manual command ("+50e3", "f 6489.6e6", "q", etc.)
    bool push_manual_command(const std::string& line, std::string& error);

    double current_freq_hz() const { return current_hz_.load(std::memory_order_acquire); }

private:
    FreqPlanConfig cfg_;
    std::vector<double> scan_grid_;
    std::atomic<double> current_hz_{ 0.0 };
    bool stop_requested_ = false;
    mutable std::mutex mutex_;
    std::deque<std::string> manual_queue_;
};

struct JamPlanConfig {
    bool enable = false;
    double native_rate_hz = support::kNativeRate737p28MHz;
    size_t jam_channel = 1;
    radio::JamDelayMode delay_mode = radio::JamDelayMode::Fixed;
    double delay_us = 0.0;
    double delay_random_us = 0.0;
    uint64_t delay_seed = 20261205ULL;
    std::vector<double> freq_offsets_hz;
    size_t dwell_pulses = 50;
    uint16_t sense_preamble_reps = 64;
    uint16_t jam_preamble_reps = 64;
    size_t max_fragment_size = 65536;
};

class UWB_API JamPlanController {
public:
    JamPlanController(const JamPlanConfig& cfg,
                      const std::vector<std::complex<int16_t>>& sense_wave,
                      const std::vector<std::complex<int16_t>>& jam_wave);

    bool prepare(std::string& error);

    /// Build multi-TX fragments and retune jammer channel on dwell boundaries.
    bool on_burst_boundary(uint64_t schedule_index,
                           radio::ITrxEchoBackend& backend,
                           RadarBurstMeta& meta_inout,
                           radio::TxCommand& tx_cmd_inout,
                           std::string& error);

    uint64_t sense_begin_native() const { return geom_.sense_begin; }
    uint64_t phys_tx_len_native() const { return geom_.phys_len_L; }

private:
    JamPlanConfig cfg_;
    std::vector<std::complex<int16_t>> sense_wave_;
    std::vector<std::complex<int16_t>> jam_wave_;
    std::vector<int16_t> zero_scratch_;
    radio::MultiTxGeometry geom_;
    radio::JamDelayRng rng_;
    std::array<radio::TxBurstFragment, support::kBurstMaxFragmentsPerBurst> multi_frags_{};
    size_t last_dwell_idx_ = static_cast<size_t>(-1);
    double current_offset_hz_ = 0.0;
    int64_t half_span_D_ = 0;
};

struct PeakAlignConfig {
    bool enable = false;
    double target_tap = 0.0;
    double gain = 0.25;          // damping factor per pulse
    double max_step_native = 4.0;
    double native_rate_hz = support::kNativeRate737p28MHz;
};

class UWB_API PeakAlignController : public ICirSink {
public:
    explicit PeakAlignController(const PeakAlignConfig& cfg,
                                 double initial_cal_delay_native = 0.0);

    bool emit(const cir::CirRecord& rec) override;

    double cal_delay_native() const
    {
        return cal_delay_native_.load(std::memory_order_relaxed);
    }

private:
    PeakAlignConfig cfg_;
    std::atomic<double> cal_delay_native_{ 0.0 };
};

} } // namespace runtime::sensing
} // namespace openuwb
