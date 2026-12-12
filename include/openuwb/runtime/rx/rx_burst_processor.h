// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <openuwb/support/api.h>
#include <openuwb/phy/hrp/rx/demodulator.h>
#include <openuwb/phy/hrp/common/grid_math.h>
#include <openuwb/dsp/rational_resampler.h>
#include <openuwb/dsp/resample_window.h>
#include <openuwb/dsp/resampler_1250_998p4.h>
#include <openuwb/phy/hrp/rx/periodic_lock_tracker.h>
#include <openuwb/sic/sic_unified.h>
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

namespace openuwb::runtime::rx {

inline void apply_realtime_sic_fast_defaults(sic::SicUnifiedConfig& sc)
{
}

// Identity and coordinates carried from planning through completion. Native
// absolute coordinates belong to the scheduler; predicted_rel_work belongs to
// the resampled window. Slot/generation are provenance, not a completion order.
struct PacketRequest {
    uint64_t id = 0;
    int64_t seed = 0;
    int64_t window_start = 0;
    int64_t predicted_rel_work = 0;
    size_t guard = 0;
    uint64_t slot_index = std::numeric_limits<uint64_t>::max();
    uint64_t generation = 0;
    bool target_slot = false;
    bool remove_window_dc = false;
    bool feeds_lock = false;
};

// Independent CRC verification intentionally remains separate from codec FCS.
inline bool verify_packet_crc(const std::vector<uint8_t>& b) {
    if (b.size() < 2) return false;
    uint16_t crc = 0;
    for (size_t i = 0; i + 2 < b.size(); ++i) {
        crc ^= b[i];
        for (int k = 0; k < 8; ++k)
            crc = (crc >> 1) ^ ((crc & 1) ? 0x8408 : 0);
    }
    return crc == uint16_t(b[b.size()-2] | uint16_t(b.back()) << 8);
}

inline bool should_retry_full_cir(const openuwb::hrp::rx::DemodResult& decoded,
    const openuwb::hrp::rx::DemodConfig& profile, bool auto_cir) {
    return !profile.decode.stop_after_sfd && !profile.decode.stop_after_cir &&
        auto_cir &&
        decoded.timing.ok && decoded.sfd.ok &&
        (decoded.status != openuwb::hrp::rx::DemodStatus::Success ||
         !decoded.payload.fcs_pass || !verify_packet_crc(decoded.payload.bytes));
}

struct PacketProcessingResult {
    openuwb::hrp::rx::DemodResult decoded;
    // Points at the owning RxBurstProcessor's reused DemodDiagnostics
    // (valid until that processor handles its next packet).  Null when the
    // producing path did not run the demodulator.
    const openuwb::hrp::rx::DemodDiagnostics* diagnostics = nullptr;
    bool retried = false;
    size_t resampled_samples = 0; // unique work samples materialized
    // SIC stage telemetry.  `sic_end == resample_end` and `sic_executed ==
    // false` when `--sic off`, so callers can keep the pre-SIC cost split.
    bool sic_executed = false;
    bool sic_ok = true;
    bool sic_committed = false;
    sic::SicCancellationLevel sic_level = sic::SicCancellationLevel::L0_Bypass;
    const char* sic_reason = "off";
    double sic_suppression_db = 0.0;
    std::chrono::steady_clock::time_point resample_end, sic_end, demod_end,
        compute_end;
};

// Optional SIC stage.  It is only constructed/allocated when enabled; the
// default-constructed value keeps RxBurstProcessor's historical path with no
// scratch, no residual buffers and no extra branch beyond one bool.
struct PacketSicOptions {
    bool enabled = false;
    sic::SicUnifiedConfig config;
    sic::SicUnifiedTemplates templates;
};

// One instance per worker. Owns all mutable DSP state; borrows the immutable
// template for its lifetime. No Reporter, queue or openuwb::hrp::rx::PeriodicLockTracker reference.
// The constructor and process() are defined in
// lib/runtime/rx/rx_burst_processor.cc (target openuwb_runtime_rx).
class UWB_API RxBurstProcessor {
public:
    RxBurstProcessor(const std::vector<float>& taps,
                    const std::vector<std::complex<float>>& tmpl,
                    size_t max_native_samples,
                    PacketSicOptions sic = PacketSicOptions());

    // Offline SC16 windows from the 1250 MS/s frontend.
    RxBurstProcessor(const std::vector<float>& stage1_taps,
                    const std::vector<float>& stage2_taps,
                    const std::vector<std::complex<float>>& tmpl,
                    size_t max_native_samples);

    double work_from_native(double native_sample) const noexcept;
    double native_from_work(double work_sample) const noexcept;

    PacketProcessingResult process(
        const PacketRequest& request, const std::complex<int16_t>* iq,
        size_t count, const openuwb::hrp::rx::DemodConfig& profile, bool auto_cir,
        bool materialize_full_window = false);

    // The length identifies the valid contiguous prefix. Callers that
    // export the complete IQ window request materialize_full_window.

    const std::complex<float>* last_work_data() const noexcept { return work_.data(); }
    size_t last_work_len() const noexcept { return last_work_len_; }

private:
    using Resampler = std::variant<dsp::RationalResampler65_48Core,
                                   dsp::Resampler1250To998p4>;
    Resampler rs_;
    double legacy_delay_ = 0;
    size_t max_native_samples_1250_ = 0;
    const std::vector<std::complex<float>>& template_;
    // Resampled work window.  It is ALSO the SIC in-place output buffer when
    // SIC is enabled: on an L0/failure transaction it stays byte-identical, so
    // it is always the buffer handed to demodulate_burst (fail-open contract).
    std::vector<std::complex<float>> work_;
    size_t last_work_len_ = 0;
    size_t resample_group_size_ = 0;
    openuwb::hrp::rx::DemodScratch scratch_;
    // Reused per-worker diagnostics export (Stage B4); passed to every
    // demodulate_burst call so the console sink can print timing telemetry.
    openuwb::hrp::rx::DemodDiagnostics diag_;
    PacketSicOptions sic_;
    sic::SicUnifiedScratch sic_scratch_;
    bool sic_prepared_ = false;
};

// Pure conversion of a completed packet to a lock observation. Publishing it
// remains the worker's responsibility; application remains the RX owner's.
inline openuwb::hrp::rx::LockObservation make_lock_observation(
    const PacketRequest& request, const openuwb::hrp::rx::DemodResult& decoded,
    double work_rate, double native_rate, double group_delay)
{
    openuwb::hrp::rx::LockObservation obs;
    obs.packet_id = request.id;
    obs.schedule_generation = request.generation;
    obs.slot_index = request.slot_index;
    obs.window_origin = request.window_start;
    obs.predicted_origin = request.seed;
    obs.timing_ok = decoded.timing.ok;
    obs.sfd_ok = decoded.sfd.ok;
    obs.phr_ok = decoded.phr.ok;
    obs.fcs_pass = decoded.payload.fcs_pass && verify_packet_crc(decoded.payload.bytes);
    obs.code_index = 10;
    obs.preamble_repetitions = 256;
    obs.sfd_mode = "4z2";
    obs.quality = decoded.timing.metric;
    obs.from_target_window = request.target_slot;
    if (decoded.timing.ok) {
        obs.observed_origin = request.window_start + openuwb::hrp::map_work_sample_to_native(
            decoded.timing.preamble_start_sample, work_rate, native_rate, group_delay);
        obs.residual = obs.observed_origin - request.seed;
    }
    return obs;
}

struct PacketJob : PacketRequest {
    std::vector<std::complex<int16_t>> iq;
    size_t count = 0;
    std::chrono::steady_clock::time_point ready{};
    explicit PacketJob(size_t max_window = 0) : iq(max_window) {}
};

// Worker submission uses openuwb::runtime::BoundedSlotPool<PacketJob>
// (<openuwb/runtime/core/bounded_slot_pool.h>); this header only owns the
// packet vocabulary and the per-worker processor.
} // namespace openuwb::runtime::rx
