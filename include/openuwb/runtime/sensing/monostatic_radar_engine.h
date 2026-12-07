/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Monostatic timed echo radar pipeline:
 *   Radio/Echo thread (BurstScheduleGrid + IRadioBurstBackend)
 *     -> bounded RadarBurstPool (zero-alloc hot path)
 *     -> N DSP workers (65/48 or 65/32 resample -> radar_cir_one -> CirRecord)
 *     -> ICirSink (UCR5 UDP / FileCirSink)
 */
#pragma once

#include <openuwb/support/api.h>
#include <openuwb/dsp/rational_resampler.h>
#include <openuwb/phy/hrp/common/cir_record.h>
#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/phy/hrp/rx/demod_config.h>
#include <openuwb/phy/hrp/common/sync_cir_core.h>
#include <openuwb/phy/hrp/rx/demod_result.h>
#include <openuwb/phy/hrp/rx/demod_scratch.h>
#include <openuwb/radio/echo_burst_backend.h>
#include <openuwb/radio/uhd_backend_config.h>
#include <openuwb/runtime/rx/cir_sink.h>
#include <openuwb/support/burst_schedule_grid.h>
#include <openuwb/sensing/radar_cir_core.h>
#include <openuwb/sic/sic_unified.h>

#include <atomic>
#include <complex>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace openuwb {
namespace runtime { namespace sensing {

using openuwb::runtime::rx::ICirSink;

/// UHD streams the X410 radios in fixed "samples per cycle" groups (8 at
/// 737.28 and 491.52 MS/s).  A NUM_SAMPS_AND_DONE request whose length is not
/// a multiple of the group is silently rounded UP by UHD; the server keeps
/// the unconsumed tail queued, so the next burst reads it as its head.  With
/// a predicted CIR origin that shifts the peak by (aligned - requested)
/// samples every pulse.  Align the window once, before it is used to size the
/// slot buffers and the RX command, so every burst consumes exactly what the
/// device produced.
inline constexpr size_t kUhdRxSamplesPerCycle = 8;

inline constexpr size_t
align_rx_window_samples(size_t samples,
                        size_t samples_per_cycle = kUhdRxSamplesPerCycle)
{
    return samples_per_cycle == 0
               ? samples
               : ((samples + samples_per_cycle - 1) / samples_per_cycle) *
                     samples_per_cycle;
}

struct RadarBurstMeta {
    uint64_t schedule_index = 0;
    int64_t tx_ticks = -1;
    int64_t rx_ticks = -1;
    int64_t rx_time_ticks = -1;
    int64_t sense_tx_offset_native = 0;
    double center_freq_hz = 0.0;
    double freq_offset_hz = 0.0;
    double cal_delay_native = 0.0;
    int32_t jam_delay_native = 0;
    uint16_t jam_overlap_reps = 0;
    uint16_t sense_preamble_reps = 0;
    uint16_t jam_preamble_reps = 0;
    uint8_t overlap_side = 0;
};

enum class MonostaticCirOrigin : uint8_t {
    TxClock = 0,
    FirstPath = 1,
};

struct MonostaticEchoConfig {
    double native_rate_hz = support::kNativeRate737p28MHz; // 737.28e6 or 491.52e6
    double center_freq_hz = 6489.6e6;
    std::string rx_taps_path;
    std::string resource_dir;
    support::BurstScheduleConfig scheduler;
    openuwb::sensing::RadarCirConfig radar_cfg;
    size_t rx_window_samples = 65536;
    double cal_delay_native = 0.0;
    double sc16_scale = 1.0 / 32768.0;
    size_t pool_capacity = 16;
    int dsp_workers = 1;
    uint64_t max_pulses = 0;   // 0 = unlimited
    double duration_s = 0.0;   // <= 0 = unlimited
    double arm_delay_s = 0.05;
    uint64_t collect_wait_ms = 200;

    // Standard demodulation + optional SIC options
    MonostaticCirOrigin cir_origin = MonostaticCirOrigin::TxClock;
    bool decode_payload = true;
    bool require_sfd = false;
    bool sic_enable = false;
    sic::SicUnifiedConfig sic_cfg;
    size_t sic_code_index = 10;
    size_t sic_sync_reps = 64;
    std::string sic_sfd_mode = "4z2";
};

struct MonostaticEchoStats {
    uint64_t bursts_attempted = 0;
    uint64_t echo_ok = 0;
    uint64_t echo_fail = 0;
    uint64_t late_commands = 0;
    uint64_t skipped_slots = 0;
    uint64_t dropped_admission = 0;
    uint64_t cir_ok = 0;
    uint64_t cir_fail = 0;
    uint64_t demod_ok = 0;
    uint64_t demod_fcs_ok = 0;
    uint64_t demod_fail = 0;
    uint64_t sic_committed = 0;
    double elapsed_s = 0.0;
    radio::TxAsyncCounts tx_async;
};

struct RadarBurstOutput {
    uint64_t schedule_index = 0;
    cir::CirRecord cir_rec;
    std::vector<std::complex<float>> raw_taps;
    std::vector<std::complex<float>> norm_taps;
    openuwb::hrp::rx::DemodStatus demod_status = openuwb::hrp::rx::DemodStatus::InvalidInput;
    bool demod_sfd_ok = false;
    bool demod_fcs_pass = false;
    std::vector<uint8_t> demod_psdu;
    bool sic_executed = false;
    bool sic_committed = false;
    float sic_suppression_db = 0.0f;

    void rebind_cir_ptrs() noexcept
    {
        if (cir_rec.status == cir::CirStatus::Ok &&
            !raw_taps.empty() &&
            raw_taps.size() == norm_taps.size()) {
            cir_rec.raw_taps = raw_taps.data();
            cir_rec.norm_taps = norm_taps.data();
            cir_rec.tap_count = raw_taps.size();
        } else {
            cir_rec.raw_taps = nullptr;
            cir_rec.norm_taps = nullptr;
            cir_rec.tap_count = 0;
        }
    }
};

using BurstOutputCallback = std::function<void(const RadarBurstOutput&)>;

/// Per-worker private DSP processor (allocation-free on process()).
class UWB_API RadarBurstProcessor {
public:
    RadarBurstProcessor(const MonostaticEchoConfig& cfg,
                        const std::vector<float>& rx_taps);
    ~RadarBurstProcessor();

    bool process(const RadarBurstMeta& meta,
                 const std::complex<int16_t>* rx_sc16,
                 size_t n_native,
                 double resampler_group_delay_work,
                 RadarBurstOutput& out);

private:
    double native_rate_hz_ = 0.0;
    openuwb::sensing::RadarCirConfig radar_cfg_;
    double sc16_scale_ = 1.0 / 32768.0;
    MonostaticCirOrigin cir_origin_ = MonostaticCirOrigin::TxClock;
    bool reuse_demod_cir_ = false;
    bool require_sfd_ = false;
    bool sic_prepared_ = false;
    std::string sic_sfd_storage_;
    sic::SicUnifiedConfig sic_cfg_;
    sic::SicUnifiedTemplates sic_templates_;
    std::vector<std::complex<float>> sic_sync_tmpl_;
    std::vector<std::complex<float>> sic_preamble_tmpl_;
    sic::SicUnifiedScratch sic_scratch_;

    std::unique_ptr<openuwb::dsp::RationalResampler65_48Core> rs_65_48_;
    std::unique_ptr<openuwb::dsp::RationalResampler65_32Core> rs_65_32_;
    std::vector<std::complex<float>> work_;

    openuwb::hrp::rx::HrpDemodConfig demod_profile_;
    std::vector<std::complex<float>> demod_tmpl_;
    openuwb::hrp::rx::core::DemodScratch demod_scratch_;
    cir::PreparedSyncCode sync_code_;
    cir::SyncCirScratch sync_cir_scratch_;
};

/// Bounded pre-allocated slot pool for RX burst handoff.
class UWB_API RadarBurstPool {
public:
    struct Slot {
        RadarBurstMeta meta;
        uint64_t commit_seq = 0;
        std::vector<std::complex<int16_t>> rx_sc16;
        size_t count = 0;
        explicit Slot(size_t cap) : rx_sc16(cap) {}
    };

    RadarBurstPool(size_t capacity, size_t max_samples);

    bool try_acquire_free(size_t& slot_idx);
    void publish_ready(size_t slot_idx, size_t count);
    bool pop_ready(size_t& slot_idx);
    void release_free(size_t slot_idx);
    void request_stop();
    Slot& slot(size_t idx) { return slots_[idx]; }

private:
    std::mutex mutex_;
    std::condition_variable cv_;
    std::vector<Slot> slots_;
    std::deque<size_t> free_;
    std::deque<size_t> ready_;
    bool stopping_ = false;
};

/// Optional burst-boundary control hook (used by Phase 4 FreqPlan / JamPlan).
using BurstBoundaryHook = std::function<bool(
    uint64_t schedule_index,
    radio::IRadioBurstBackend& backend,
    RadarBurstMeta& meta_inout,
    radio::TxCommand& tx_cmd_inout,
    std::string& error)>;

class UWB_API MonostaticRadarEngine {
public:
    MonostaticRadarEngine(const MonostaticEchoConfig& cfg,
                           radio::IRadioBurstBackend& backend,
                           ICirSink* sink);

    void set_boundary_hook(BurstBoundaryHook hook)
    {
        boundary_hook_ = std::move(hook);
    }

    void set_output_callback(BurstOutputCallback cb)
    {
        output_cb_ = std::move(cb);
    }

    bool run(const std::vector<std::complex<int16_t>>& tx_waveform,
             MonostaticEchoStats& stats_out,
             std::string& error);

    void request_stop();

private:
    MonostaticEchoConfig cfg_;
    radio::IRadioBurstBackend& backend_;
    ICirSink* sink_ = nullptr;
    BurstBoundaryHook boundary_hook_;
    BurstOutputCallback output_cb_;
    std::atomic<bool> stop_requested_{ false };
};

/// Resolve default RX resampler taps for 737.28 (65_48) or 491.52 (65_32).
UWB_API std::string resolve_rx_taps_path(double native_rate_hz,
                                         const std::string& explicit_res_dir = {});

} } // namespace runtime::sensing
} // namespace openuwb
