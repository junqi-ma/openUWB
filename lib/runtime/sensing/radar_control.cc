/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <openuwb/runtime/sensing/radar_control.h>
#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/sensing/radar_meta.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace openuwb {
namespace runtime { namespace sensing {

FreqPlanController::FreqPlanController(const FreqPlanConfig& cfg)
    : cfg_(cfg), current_hz_(cfg.nominal_hz)
{
    if (cfg_.dwell_pulses == 0)
        cfg_.dwell_pulses = 1;
    if (cfg_.mode == "scan") {
        if (cfg_.step_hz == 0.0 || cfg_.start_hz == cfg_.stop_hz) {
            scan_grid_.push_back(cfg_.start_hz);
        } else {
            constexpr size_t kMaxScanGridPoints = 100000;
            const double dir = (cfg_.stop_hz > cfg_.start_hz) ? 1.0 : -1.0;
            const double step = std::abs(cfg_.step_hz);
            const double span = std::abs(cfg_.stop_hz - cfg_.start_hz);
            const double raw_steps = span / step;
            if (!std::isfinite(raw_steps) || raw_steps < 0.0) {
                scan_grid_.push_back(cfg_.start_hz);
            } else {
                const size_t n = std::min<size_t>(
                    kMaxScanGridPoints,
                    static_cast<size_t>(std::floor(raw_steps + 1e-9)) + 1);
                scan_grid_.reserve(n);
                for (size_t i = 0; i < n; ++i) {
                    scan_grid_.push_back(cfg_.start_hz + dir * static_cast<double>(i) * step);
                }
                if (scan_grid_.size() < kMaxScanGridPoints &&
                    std::abs(scan_grid_.back() - cfg_.stop_hz) > 0.5) {
                    scan_grid_.push_back(cfg_.stop_hz);
                }
            }
        }
    }
}

bool FreqPlanController::push_manual_command(const std::string& line,
                                             std::string& error)
{
    error.clear();
    std::lock_guard<std::mutex> lk(mutex_);
    manual_queue_.push_back(line);
    return true;
}

bool FreqPlanController::target_for_pulse(uint64_t pulse_index, double& out_freq_hz)
{
    if (stop_requested_)
        return false;

    if (cfg_.mode == "fixed") {
        current_hz_.store(cfg_.nominal_hz, std::memory_order_release);
        out_freq_hz = cfg_.nominal_hz;
        return true;
    }

    if (cfg_.mode == "scan") {
        if (scan_grid_.empty()) {
            out_freq_hz = cfg_.nominal_hz;
            return true;
        }
        const size_t step_idx = static_cast<size_t>(pulse_index / cfg_.dwell_pulses);
        double next_hz = cfg_.nominal_hz;
        if (step_idx >= scan_grid_.size()) {
            if (cfg_.once)
                return false;
            next_hz = scan_grid_[step_idx % scan_grid_.size()];
        } else {
            next_hz = scan_grid_[step_idx];
        }
        current_hz_.store(next_hz, std::memory_order_release);
        out_freq_hz = next_hz;
        return true;
    }

    // manual
    std::lock_guard<std::mutex> lk(mutex_);
    double next_hz = current_hz_.load(std::memory_order_acquire);
    while (!manual_queue_.empty()) {
        std::string cmd = manual_queue_.front();
        manual_queue_.pop_front();
        const size_t first = cmd.find_first_not_of(" \t\r\n");
        if (first == std::string::npos)
            continue;
        cmd.erase(0, first);
        if (cmd == "q" || cmd == "quit" || cmd == "exit") {
            stop_requested_ = true;
            return false;
        }
        const char* num_str = cmd.c_str();
        if ((cmd[0] == 'f' || cmd[0] == 'F') &&
            cmd.size() > 1 && (cmd[1] == ' ' || cmd[1] == '\t')) {
            size_t pos = 1;
            while (pos < cmd.size() && (cmd[pos] == ' ' || cmd[pos] == '\t'))
                ++pos;
            num_str = cmd.c_str() + pos;
        }
        char* end = nullptr;
        const double val = std::strtod(num_str, &end);
        if (end != num_str && std::isfinite(val)) {
            if (*num_str == '+' || *num_str == '-') {
                next_hz = cfg_.nominal_hz + val;
            } else {
                next_hz = val;
            }
        }
    }
    current_hz_.store(next_hz, std::memory_order_release);
    out_freq_hz = next_hz;
    return true;
}

JamPlanController::JamPlanController(
    const JamPlanConfig& cfg,
    const std::vector<std::complex<int16_t>>& sense_wave,
    const std::vector<std::complex<int16_t>>& jam_wave)
    : cfg_(cfg), sense_wave_(sense_wave), jam_wave_(jam_wave)
{
}

bool JamPlanController::prepare(std::string& error)
{
    error.clear();
    if (!cfg_.enable)
        return true;
    if (sense_wave_.empty() || jam_wave_.empty()) {
        error = "sense and jam waveforms must be non-empty";
        return false;
    }

    const int64_t fixed_delay = std::llround(cfg_.delay_us * 1e-6 * cfg_.native_rate_hz);
    const int64_t rand_span = std::llround(
        std::abs(cfg_.delay_random_us) * 1e-6 * cfg_.native_rate_hz);
    half_span_D_ = std::max<int64_t>(0, std::abs(fixed_delay) + rand_span);

    if (!radio::prepare_multitx_geometry(
            sense_wave_.size(), jam_wave_.size(),
            static_cast<uint64_t>(half_span_D_), geom_, &error)) {
        return false;
    }

    zero_scratch_.assign(geom_.phys_len_L * 2, 0);
    rng_.seed_rng(cfg_.delay_seed);
    last_dwell_idx_ = static_cast<size_t>(-1);
    current_offset_hz_ = cfg_.freq_offsets_hz.empty() ? 0.0 : cfg_.freq_offsets_hz[0];
    return true;
}

bool JamPlanController::on_burst_boundary(uint64_t schedule_index,
                                          radio::ITrxEchoBackend& backend,
                                          RadarBurstMeta& meta_inout,
                                          radio::TxCommand& tx_cmd_inout,
                                          std::string& error)
{
    if (!cfg_.enable)
        return true;

    // 1. Retune jammer channel at dwell boundaries
    if (!cfg_.freq_offsets_hz.empty()) {
        const size_t dwell = std::max<size_t>(1, cfg_.dwell_pulses);
        const size_t idx = static_cast<size_t>((schedule_index / dwell) %
                                               cfg_.freq_offsets_hz.size());
        if (idx != last_dwell_idx_) {
            last_dwell_idx_ = idx;
            current_offset_hz_ = cfg_.freq_offsets_hz[idx];
            double actual_hz = 0.0;
            const auto st = backend.tune_tx_channel(
                1, meta_inout.center_freq_hz + current_offset_hz_, actual_hz, error);
            if (st != radio::BurstStatus::Ok) {
                return false;
            }
        }
    }

    // 2. Compute per-pulse jammer delay
    int64_t delay_native = std::llround(cfg_.delay_us * 1e-6 * cfg_.native_rate_hz);
    if (cfg_.delay_mode == radio::JamDelayMode::Uniform && cfg_.delay_random_us > 0.0) {
        const int64_t rand_span = std::llround(
            cfg_.delay_random_us * 1e-6 * cfg_.native_rate_hz);
        delay_native += rng_.next_range_inclusive(-rand_span, rand_span);
    }
    delay_native = std::clamp(delay_native, -half_span_D_, half_span_D_);

    const uint64_t sense_begin = geom_.sense_begin;
    const uint64_t sense_end = sense_begin + geom_.sense_len;
    const uint64_t jam_begin = static_cast<uint64_t>(
        static_cast<int64_t>(geom_.sense_begin) + delay_native);
    const uint64_t jam_end = jam_begin + geom_.jam_len;
    const uint64_t L = geom_.phys_len_L;

    // Sorted unique boundary points in [0, L]
    std::array<uint64_t, 6> pts = {0, sense_begin, sense_end, jam_begin, jam_end, L};
    std::sort(pts.begin(), pts.end());
    const size_t n_pts = static_cast<size_t>(
        std::unique(pts.begin(), pts.end()) - pts.begin());

    const int16_t* sense_raw = reinterpret_cast<const int16_t*>(sense_wave_.data());
    const int16_t* jam_raw = reinterpret_cast<const int16_t*>(jam_wave_.data());

    size_t frag_idx = 0;
    const uint64_t max_frag = std::max<uint64_t>(1, cfg_.max_fragment_size);
    for (size_t p = 0; p + 1 < n_pts; ++p) {
        const uint64_t seg_lo = pts[p];
        const uint64_t seg_hi = pts[p + 1];
        if (seg_hi <= seg_lo)
            continue;
        uint64_t cur = seg_lo;
        while (cur < seg_hi) {
            if (frag_idx >= support::kBurstMaxFragmentsPerBurst) {
                error = "multi-TX fragment count exceeded support::kBurstMaxFragmentsPerBurst";
                return false;
            }
            const uint64_t cnt = std::min<uint64_t>(max_frag, seg_hi - cur);
            auto& mf = multi_frags_[frag_idx];
            mf = radio::TxBurstFragment{};
            mf.offset = cur;
            mf.count = cnt;
            mf.tx_data[0] = (cur >= sense_begin && cur < sense_end)
                ? (sense_raw + 2 * (cur - sense_begin))
                : zero_scratch_.data();
            mf.tx_data[1] = (cur >= jam_begin && cur < jam_end)
                ? (jam_raw + 2 * (cur - jam_begin))
                : zero_scratch_.data();
            ++frag_idx;
            cur += cnt;
        }
    }

    for (size_t i = 0; i < frag_idx; ++i) {
        unsigned flags = 0;
        if (i == 0) {
            flags |= radio::kFlagTimeSpec | radio::kFlagStartOfBurst;
            multi_frags_[i].device_ticks = tx_cmd_inout.tx_ticks;
        }
        if (i + 1 == frag_idx)
            flags |= radio::kFlagEndOfBurst;
        multi_frags_[i].flags = flags;
    }

    tx_cmd_inout.tx_channel_count = 2;
    tx_cmd_inout.total_samples = L;
    tx_cmd_inout.fragments = nullptr;
    tx_cmd_inout.tx_multi_fragments = multi_frags_.data();
    tx_cmd_inout.fragment_count = frag_idx;

    meta_inout.freq_offset_hz = current_offset_hz_;
    meta_inout.sense_tx_offset_native = static_cast<int64_t>(geom_.sense_begin);
    meta_inout.jam_delay_native = static_cast<int32_t>(delay_native);
    meta_inout.sense_preamble_reps = cfg_.sense_preamble_reps;
    meta_inout.jam_preamble_reps = cfg_.jam_preamble_reps;
    meta_inout.overlap_side = (delay_native < 0) ? 1 : (delay_native > 0 ? 2 : 3);
    // Approximate overlapped SYNC repetitions
    const double sym_native = 1016.0 * (cfg_.native_rate_hz / support::kWorkRate998p4MHz);
    const int64_t shift_syms = static_cast<int64_t>(
        std::llround(std::abs(static_cast<double>(delay_native)) / sym_native));
    const int64_t min_reps = static_cast<int64_t>(
        std::min(cfg_.sense_preamble_reps, cfg_.jam_preamble_reps));
    meta_inout.jam_overlap_reps = static_cast<uint16_t>(
        std::max<int64_t>(0, min_reps - shift_syms));
    return true;
}

PeakAlignController::PeakAlignController(const PeakAlignConfig& cfg,
                                         double initial_cal_delay_native)
    : cfg_(cfg), cal_delay_native_(initial_cal_delay_native)
{
}

bool PeakAlignController::emit(const cir::CirRecord& rec)
{
    if (!cfg_.enable || rec.status != cir::CirStatus::Ok)
        return true;
    const double err_work = static_cast<double>(rec.peak_tap) - cfg_.target_tap;
    const double err_native = err_work * (cfg_.native_rate_hz / support::kWorkRate998p4MHz);
    double step = cfg_.gain * err_native;
    step = std::clamp(step, -cfg_.max_step_native, cfg_.max_step_native);
    const double cur = cal_delay_native_.load(std::memory_order_relaxed);
    cal_delay_native_.store(cur + step, std::memory_order_relaxed);
    return true;
}

} } // namespace runtime::sensing
} // namespace openuwb
