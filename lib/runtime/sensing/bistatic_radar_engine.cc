/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Bistatic radar RX engine.  All stream/acquisition/lock/worker scheduling is
 * provided by runtime::rx::ContinuousRxEngine; this file only defines the radar
 * profiles, the complex-CIR estimator callback and the ordered output commit.
 */

#include <openuwb/runtime/sensing/bistatic_radar_engine.h>

#include <openuwb/dsp/rational_resampler.h>
#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/phy/hrp/common/grid_math.h>
#include <openuwb/phy/hrp/common/sync_cir_core.h>
#include <openuwb/phy/hrp/rx/acq/folded_preamble_acquirer.h>
#include <openuwb/phy/hrp/rx/demodulator.h>
#include <openuwb/phy/hrp/rx/periodic_lock_tracker.h>
#include <openuwb/phy/hrp/tx/hrp_mod_core.h>
#include <openuwb/runtime/rx/continuous_rx_engine.h>
#include <openuwb/runtime/rx/fixed_tone_cancel_source.h>
#include <openuwb/runtime/rx/rx_burst_processor.h>
#include <openuwb/sensing/radar_meta.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace openuwb {
namespace runtime { namespace sensing {

using openuwb::runtime::rx::ContinuousRxConfig;
using openuwb::runtime::rx::ContinuousRxEventSink;
using openuwb::runtime::rx::ICirSink;
using openuwb::runtime::rx::PacketCost;
using openuwb::runtime::rx::RxSubmissionSummary;

namespace {

bool load_txt_taps(const std::string& path,
                   std::vector<float>& out,
                   std::string& error)
{
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) {
        error = "cannot open RX resampler taps file: " + path;
        return false;
    }
    const auto bytes = f.tellg();
    if (bytes <= 0 || static_cast<size_t>(bytes) % sizeof(float) != 0) {
        error = "invalid RX resampler taps file size: " + path;
        return false;
    }
    out.resize(static_cast<size_t>(bytes) / sizeof(float));
    f.seekg(0);
    if (!f.read(reinterpret_cast<char*>(out.data()), bytes)) {
        error = "failed reading RX resampler taps file: " + path;
        return false;
    }
    return true;
}

} // namespace

BistaticRadarEngine::BistaticRadarEngine(const BistaticRxConfig& cfg,
                                         ICirSink* sink)
    : cfg_(cfg), sink_(sink)
{
}

void BistaticRadarEngine::request_stop()
{
    stop_requested_.store(true, std::memory_order_release);
    if (auto* engine = active_engine_.load(std::memory_order_acquire))
        engine->request_stop();
}

bool BistaticRadarEngine::stop_requested() const
{
    return stop_requested_.load(std::memory_order_acquire);
}

bool BistaticRadarEngine::run(
    BistaticRxStats& stats_out, std::string& error,
    std::unique_ptr<radio::ISc16StreamSource> custom_source)
{
    stats_out = BistaticRxStats{};
    error.clear();

    // 1. Fail-closed validation
    if (!support::rate_matches_strict(support::kNativeRate737p28MHz,
                                      cfg_.native_rate_hz,
                                      support::kUhdReadbackRateRelTol)) {
        error = "BistaticRadarEngine requires 737.28 MS/s native sample rate";
        return false;
    }
    if (!hrp::is_valid_hrp_code_index(cfg_.radar_cfg.code_index)) {
        error = "unsupported radar code_index (expected 9..12)";
        return false;
    }
    if (cfg_.radar_cfg.sync_repetitions < 8) {
        error = "sync_repetitions must be >= 8 for BistaticRadarEngine";
        return false;
    }
    if (!(cfg_.nominal_period_s > 0.0) || !std::isfinite(cfg_.nominal_period_s)) {
        error = "nominal_period_s must be finite and > 0";
        return false;
    }
    if (!custom_source && cfg_.replay_file.empty() &&
        !radio::UhdDeviceSc16Source::is_supported()) {
        error = "UHD disabled and replay_file is empty (fail-closed)";
        return false;
    }

    const std::string taps_path = cfg_.rx_taps_path.empty()
        ? resolve_rx_taps_path(cfg_.native_rate_hz, cfg_.resource_dir)
        : cfg_.rx_taps_path;
    if (taps_path.empty()) {
        error = "cannot locate RX 65/48 resampler taps file";
        return false;
    }
    std::vector<float> rx_taps;
    if (!load_txt_taps(taps_path, rx_taps, error))
        return false;
    const double filter_delay_65x =
        rx_taps.empty() ? 0.0 : 0.5 * static_cast<double>(rx_taps.size() - 1);

    // 2. Window geometry & ring sizing
    const std::string sfd_str =
        (cfg_.radar_cfg.sfd_mode && *cfg_.radar_cfg.sfd_mode)
            ? cfg_.radar_cfg.sfd_mode
            : "4z2";
    const size_t sfd_syms = openuwb::hrp::GetSfdSequence(sfd_str.c_str()).size();
    const size_t n_sfd = sfd_syms > 0 ? sfd_syms : 8;
    const size_t want_pre =
        (cfg_.radar_cfg.cir_pre + cfg_.radar_cfg.cir_post > 0)
            ? cfg_.radar_cfg.cir_pre
            : 8;
    const size_t want_post =
        (cfg_.radar_cfg.cir_pre + cfg_.radar_cfg.cir_post > 0)
            ? cfg_.radar_cfg.cir_post
            : 30;
    const size_t work_span = cfg_.decode_payload
        ? openuwb::hrp::tx::packet_samples_998p4(
              cfg_.radar_cfg.sync_repetitions, n_sfd,
              std::max<size_t>(16, cfg_.max_psdu_bytes))
        : ((cfg_.radar_cfg.sync_repetitions + n_sfd + 2) *
               openuwb::hrp::kHrpSamplesPerSymbol +
           want_post + 2048);
    const size_t resampler_delay_native =
        static_cast<size_t>(std::ceil(filter_delay_65x / 65.0));
    const size_t capture_native =
        static_cast<size_t>(std::ceil(static_cast<double>(work_span) * 48.0 / 65.0)) +
        resampler_delay_native + 2048;

    const size_t acquire_pre_guard = 24576;
    const size_t post_guard = 16384;
    const size_t locked_roi_work =
        std::clamp<size_t>(cfg_.locked_roi_samples, 64, 480);
    const size_t locked_roi_native = static_cast<size_t>(
        std::ceil(static_cast<double>(locked_roi_work) * 48.0 / 65.0));
    const size_t locked_pre_guard =
        std::max<size_t>(4096, locked_roi_native + resampler_delay_native + 1024);
    const size_t holdover_guard_cap = 8192;
    const size_t acquire_window = acquire_pre_guard + capture_native + post_guard;
    const size_t max_window = acquire_window + 2 * holdover_guard_cap;

    const size_t block_samples = std::max<size_t>(4096, cfg_.rx_block_samples);
    const int64_t pri_native = std::max<int64_t>(
        1, std::llround(cfg_.nominal_period_s * cfg_.native_rate_hz));

    size_t history_size = (1u << 22);
    const size_t min_history = std::max<size_t>({
        4 * max_window,
        static_cast<size_t>(2 * pri_native),
        4 * block_samples
    });
    while (history_size < min_history && history_size < (1u << 24))
        history_size <<= 1;

    // 3. Frontend acquisition + PeriodicLockTracker + ScanGate
    hrp::rx::PreambleXcorrConfig xcfg;
    xcfg.code_index = cfg_.radar_cfg.code_index;
    xcfg.preamble_reps = cfg_.radar_cfg.sync_repetitions;
    if (xcfg.preamble_reps >= 256) {
        xcfg.k_coh = 4;
        xcfg.g_fast = 6;
        xcfg.g_full = 16;
        xcfg.hop_symbols = 64;
    } else if (xcfg.preamble_reps >= 64) {
        xcfg.k_coh = 4;
        xcfg.g_fast = 4;
        xcfg.g_full = 8;
        xcfg.hop_symbols = 16;
    } else {
        xcfg.k_coh = 2;
        xcfg.g_full = std::max<size_t>(2, xcfg.preamble_reps / 4);
        xcfg.g_fast = std::min<size_t>(2, xcfg.g_full);
        xcfg.hop_symbols = std::max<size_t>(2, xcfg.preamble_reps / 4);
    }
    xcfg.holdoff_len = std::min<int64_t>(
        589824, std::max<int64_t>(1, pri_native / 2));

    openuwb::hrp::rx::PeriodicLockConfig lock_cfg;
    lock_cfg.sample_rate = cfg_.native_rate_hz;
    lock_cfg.nominal_period_s = cfg_.nominal_period_s;
    lock_cfg.verify_observations = std::max<size_t>(2, cfg_.lock_verify_observations);
    lock_cfg.holdover_guard_growth = 2048;
    lock_cfg.holdover_guard_cap = holdover_guard_cap;
    lock_cfg.window_capacity = max_window;
    lock_cfg.residual_limit_samples =
        std::max<double>(512.0, static_cast<double>(locked_roi_native));
    lock_cfg.code_index = static_cast<int>(cfg_.radar_cfg.code_index);
    lock_cfg.preamble_repetitions = cfg_.radar_cfg.sync_repetitions;
    lock_cfg.sfd_mode = sfd_str;
    lock_cfg.require_fcs = cfg_.decode_payload && cfg_.lock_require_fcs;
    lock_cfg.geometry.pre_guard = acquire_pre_guard;
    lock_cfg.geometry.capture = capture_native;
    lock_cfg.geometry.post_guard = post_guard;

    // 4. Shared read-only templates & profiles
    std::vector<std::complex<float>> demod_tmpl;
    {
        openuwb::hrp::tx::HrpModConfig mod_cfg;
        mod_cfg.code_index = cfg_.radar_cfg.code_index;
        mod_cfg.sync_repetitions = 1;
        mod_cfg.sfd_mode = sfd_str.c_str();
        openuwb::hrp::tx::HrpModScratch mod_scratch;
        mod_scratch.reserve(1, 32 * 1016);
        std::vector<std::complex<float>> prefix(32 * 1016);
        size_t prefix_n = 0;
        if (!openuwb::hrp::tx::modulate_prefix_waveform(
                mod_cfg, mod_scratch, prefix.data(), prefix.size(), prefix_n) ||
            prefix_n < openuwb::hrp::kHrpSamplesPerSymbol) {
            error = "failed to synthesize SYNC template for BistaticRadarEngine";
            return false;
        }
        demod_tmpl.assign(
            prefix.begin(),
            prefix.begin() +
                static_cast<std::ptrdiff_t>(openuwb::hrp::kHrpSamplesPerSymbol));
        openuwb::dsp::uwb_l2_normalize(demod_tmpl);
    }

    const bool need_external_cir =
        cfg_.decode_payload && (want_pre != 8 || want_post != 30);
    cir::PreparedSyncCode sync_code;
    if (need_external_cir) {
        const int8_t* hrp_code =
            openuwb::hrp::GetPreambleCode(cfg_.radar_cfg.code_index);
        if (!hrp_code || !cir::prepare_sync_cir_code(
                             hrp_code, openuwb::hrp::kHrpIpatovLength,
                             sync_code)) {
            error = "prepare_sync_cir_code failed in BistaticRadarEngine";
            return false;
        }
    }

    std::vector<std::complex<float>> sic_sync_tmpl;
    std::vector<std::complex<float>> sic_preamble_tmpl;
    sic::SicUnifiedTemplates sic_templates{};
    sic::SicUnifiedConfig base_sic_cfg = cfg_.sic_cfg;
    std::string sic_sfd_storage =
        cfg_.sic_sfd_mode.empty() ? "4z2" : cfg_.sic_sfd_mode;
    const size_t max_work =
        openuwb::dsp::RationalResampler65_48Core::expected_output_length(
            max_window, rx_taps.size()) + 256;

    openuwb::runtime::rx::PacketSicOptions sic_options;
    if (cfg_.sic_enable) {
        openuwb::hrp::tx::HrpModConfig sic_mod;
        sic_mod.code_index = cfg_.sic_code_index;
        sic_mod.sync_repetitions = 1;
        sic_mod.sfd_mode = sic_sfd_storage.c_str();
        sic_mod.peak_amplitude = 0.8f;
        openuwb::hrp::tx::HrpModScratch mod_scratch;
        mod_scratch.reserve(1, 32 * 1016);
        std::vector<std::complex<float>> sic_prefix(32 * 1016);
        size_t sic_prefix_n = 0;
        if (!openuwb::hrp::tx::modulate_prefix_waveform(sic_mod, mod_scratch,
                                           sic_prefix.data(), sic_prefix.size(),
                                           sic_prefix_n) ||
            sic_prefix_n < openuwb::hrp::kHrpSamplesPerSymbol) {
            error = "failed to synthesize SIC template for BistaticRadarEngine";
            return false;
        }
        sic_sync_tmpl.assign(
            sic_prefix.begin(),
            sic_prefix.begin() +
                static_cast<std::ptrdiff_t>(openuwb::hrp::kHrpSamplesPerSymbol));
        const size_t sic_reps = std::max<size_t>(1, cfg_.sic_sync_reps);
        sic_preamble_tmpl.reserve(sic_reps * sic_sync_tmpl.size());
        for (size_t r = 0; r < sic_reps; ++r)
            sic_preamble_tmpl.insert(sic_preamble_tmpl.end(),
                                     sic_sync_tmpl.begin(), sic_sync_tmpl.end());
        sic_templates.sync = sic_sync_tmpl.data();
        sic_templates.sync_len = sic_sync_tmpl.size();
        sic_templates.preamble = sic_preamble_tmpl.data();
        sic_templates.preamble_len = sic_preamble_tmpl.size();

        openuwb::runtime::rx::apply_realtime_sic_fast_defaults(base_sic_cfg);
        base_sic_cfg.comm_code = cfg_.sic_code_index;
        base_sic_cfg.sync_reps = sic_reps;
        base_sic_cfg.sfd_mode = sic_sfd_storage.c_str();
        base_sic_cfg.sample_rate = openuwb::hrp::kHrpWorkSampleRateHz;
        base_sic_cfg.samples_per_symbol = openuwb::hrp::kHrpSamplesPerSymbol;
        base_sic_cfg.fit_skip_reps = (sic_reps >= 64) ? 16 : 1;
        base_sic_cfg.fit_reps =
            std::min<size_t>(sic_reps, base_sic_cfg.fit_skip_reps + 64);
        base_sic_cfg.allow_partial_window_clip = true;
        base_sic_cfg.enable_empirical_phase_tracking =
            (base_sic_cfg.backend == sic::SicEstimatorBackend::Ipatov);
        if (base_sic_cfg.max_window_samples == 0)
            base_sic_cfg.max_window_samples = max_work;
        if (base_sic_cfg.max_packet_samples == 0)
            base_sic_cfg.max_packet_samples = max_work;
        if (base_sic_cfg.roi_hi <= base_sic_cfg.roi_lo) {
            base_sic_cfg.roi_lo = 0;
            base_sic_cfg.roi_hi =
                static_cast<int64_t>(base_sic_cfg.max_window_samples);
        }
        if (base_sic_cfg.sub_roi_hi <= base_sic_cfg.sub_roi_lo) {
            base_sic_cfg.sub_roi_lo = 0;
            base_sic_cfg.sub_roi_hi =
                static_cast<int64_t>(base_sic_cfg.max_window_samples);
        }
        sic_options.enabled = true;
        sic_options.config = base_sic_cfg;
        sic_options.templates = sic_templates;
    }

    openuwb::hrp::rx::HrpDemodConfig acq_prof =
        openuwb::hrp::rx::HrpDemodConfig::Default();
    openuwb::runtime::rx::apply_realtime_demod_fast_defaults(acq_prof);
    acq_prof.code_index = cfg_.radar_cfg.code_index;
    acq_prof.preamble_repetitions = cfg_.radar_cfg.sync_repetitions;
    acq_prof.sfd_mode = sfd_str.c_str();
    acq_prof.carrier_freq_hz = cfg_.center_freq_hz;
    acq_prof.cir_pre_samples = cfg_.decode_payload ? 8 : want_pre;
    acq_prof.cir_post_samples = cfg_.decode_payload ? 30 : want_post;
    acq_prof.cir_skip_initial_repetitions = cfg_.radar_cfg.cir_skip_initial;
    acq_prof.cir_repetitions = cfg_.radar_cfg.cir_repetitions;
    acq_prof.rx_cfo_locked_zero = false;
    acq_prof.sync_strategy = openuwb::hrp::rx::SyncStrategy::Acquire;
    acq_prof.rx_stop_after_sfd = false;
    acq_prof.rx_stop_after_cir = !cfg_.decode_payload;
    acq_prof.timing_search_margin = 131072;
    acq_prof.timing_max_backtrack_symbols =
        std::max<size_t>(128, cfg_.radar_cfg.sync_repetitions);

    openuwb::hrp::rx::HrpDemodConfig locked_prof = acq_prof;
    locked_prof.sync_strategy = openuwb::hrp::rx::SyncStrategy::Locked;
    locked_prof.locked_roi_samples = locked_roi_work;
    locked_prof.locked_allow_backtrack = false;
    locked_prof.timing_search_margin = 0;
    locked_prof.timing_max_backtrack_symbols = 0;

    // 5. Ordered commit & worker-pool statistics
    std::atomic<uint64_t> cir_ok_count{0};
    std::atomic<uint64_t> cir_fail_count{0};
    std::atomic<uint64_t> demod_ok_count{0};
    std::atomic<uint64_t> demod_fcs_ok_count{0};
    std::atomic<uint64_t> demod_fail_count{0};
    std::atomic<uint64_t> sic_committed_count{0};

    std::mutex commit_mutex;
    uint64_t next_commit_seq = 0;
    bool publish_in_progress = false;
    std::deque<std::unique_ptr<RadarBurstOutput>> pending_outputs;

    auto commit_ordered = [&](uint64_t commit_seq,
                              std::unique_ptr<RadarBurstOutput> out) {
        {
            std::lock_guard<std::mutex> lk(commit_mutex);
            if (commit_seq < next_commit_seq)
                return;
            const size_t rel = static_cast<size_t>(commit_seq - next_commit_seq);
            if (pending_outputs.size() <= rel)
                pending_outputs.resize(rel + 1);
            pending_outputs[rel] = std::move(out);
            if (publish_in_progress)
                return;
            publish_in_progress = true;
        }

        std::vector<std::unique_ptr<RadarBurstOutput>> batch;
        while (true) {
            batch.clear();
            {
                std::lock_guard<std::mutex> lk(commit_mutex);
                while (!pending_outputs.empty() && pending_outputs.front()) {
                    batch.push_back(std::move(pending_outputs.front()));
                    pending_outputs.pop_front();
                    ++next_commit_seq;
                }
                if (batch.empty()) {
                    publish_in_progress = false;
                    break;
                }
            }
            for (auto& item : batch) {
                if (!item)
                    continue;
                item->rebind_cir_ptrs();
                if (sink_)
                    sink_->emit(item->cir_rec);
                if (output_cb_)
                    output_cb_(*item);
            }
        }
    };

    const int64_t min_preamble_native =
        static_cast<int64_t>(std::ceil(
            static_cast<double>(cfg_.radar_cfg.sync_repetitions *
                                openuwb::hrp::kHrpSamplesPerSymbol) *
            48.0 / 65.0)) +
        static_cast<int64_t>(resampler_delay_native) + 512;

    ContinuousRxConfig ecfg;
    ecfg.native_rate_hz = cfg_.native_rate_hz;
    ecfg.work_rate_hz = openuwb::hrp::kHrpWorkSampleRateHz;
    ecfg.resampler_taps = rx_taps;
    ecfg.sync_template = demod_tmpl;
    ecfg.replay_file = cfg_.replay_file;
    ecfg.paced_replay = cfg_.paced_replay;
    ecfg.uhd.native_rate = cfg_.native_rate_hz;
    ecfg.uhd.uhd_args = cfg_.uhd_args;
    ecfg.uhd.uhd_channel = cfg_.uhd_channel;
    ecfg.uhd.uhd_antenna = cfg_.uhd_antenna;
    ecfg.uhd.uhd_subdev = cfg_.uhd_subdev;
    ecfg.uhd.uhd_center_freq = cfg_.center_freq_hz;
    ecfg.uhd.uhd_gain = cfg_.uhd_gain;
    ecfg.uhd.uhd_clock_source = cfg_.uhd_clock_source;
    ecfg.uhd.uhd_time_source = cfg_.uhd_time_source;
    ecfg.tone_enable = cfg_.fixed_tone_cancel_enable;
    ecfg.tone_frequency_hz = cfg_.fixed_tone_cancel_frequency_hz;
    ecfg.tone_period_s = cfg_.fixed_tone_cancel_period_s;
    ecfg.tone_training_s = cfg_.fixed_tone_cancel_training_s;
    ecfg.tone_raw_blocks = 16;
    ecfg.pre_guard = acquire_pre_guard;
    ecfg.locked_pre_guard = locked_pre_guard;
    ecfg.post_guard = post_guard;
    ecfg.window_capacity = max_window;
    ecfg.acquire_window_samples = acquire_window;
    ecfg.block_samples = block_samples;
    ecfg.history_size = history_size;
    ecfg.pool_capacity = std::max<size_t>(4, cfg_.pool_capacity);
    ecfg.worker_count = static_cast<size_t>(std::max(1, cfg_.dsp_workers));
    ecfg.lock_config = lock_cfg;
    ecfg.lock_fcs_identity = true;
    ecfg.use_locked_profile = true;
    ecfg.lock_observation_code_index = static_cast<int>(cfg_.radar_cfg.code_index);
    ecfg.lock_observation_preamble_repetitions =
        cfg_.radar_cfg.sync_repetitions;
    ecfg.lock_observation_sfd_mode = sfd_str;
    ecfg.lock_observation_verify_crc = false;
    ecfg.lock_observation_require_payload_ok = true;
    ecfg.acquire_profile = acq_prof;
    ecfg.locked_profile = locked_prof;
    ecfg.auto_cir = false;
    ecfg.acquisition.xcorr = true;
    ecfg.acquisition.xcorr_config = xcfg;
    ecfg.acquisition.scan_suspend_when_locked = true;
    {
        hrp::rx::FoldedPreambleAcquirer xacq;
        xacq.configure(xcfg);
        ecfg.acquisition.resume_lookback =
            xacq.required_window_samples() +
            static_cast<int64_t>(acquire_window);
    }
    ecfg.acquisition.interference_enabled = false;
    ecfg.sic_options = sic_options;
    ecfg.duration_s = cfg_.duration_s;
    ecfg.max_windows = cfg_.max_pulses;
    ecfg.predicted_work_group_delay = filter_delay_65x;
    ecfg.assign_job_id_on_admit = true;
    ecfg.explicit_slot_cursor = true;
    ecfg.sync_lock_on_unpaced_replay =
        !cfg_.replay_file.empty() && !cfg_.paced_replay;
    ecfg.catch_worker_exceptions = false;
    ecfg.break_on_target_drop = true;
    ecfg.clamp_seed_window_to_valid_begin = true;
    ecfg.eof_flush_partial = true;
    ecfg.min_preamble_native = min_preamble_native;

    ecfg.packet_callback =
        [&](const openuwb::runtime::rx::PacketRequest& job,
            const openuwb::runtime::rx::PacketProcessingResult& processed,
            const std::complex<float>* work, size_t work_len) {
            const bool target = job.target_slot;
            const auto& prof = target ? locked_prof : acq_prof;
            const auto& d_res = processed.decoded;

            int64_t observed_origin = -1;
            if (d_res.timing.ok && d_res.timing.preamble_start_sample >= 0) {
                observed_origin = job.window_start +
                    openuwb::hrp::map_work_sample_to_native(
                        d_res.timing.preamble_start_sample,
                        openuwb::hrp::kHrpWorkSampleRateHz,
                        cfg_.native_rate_hz, filter_delay_65x);
            }

            const uint64_t commit_seq = job.id - 1;
            auto out = std::make_unique<RadarBurstOutput>();
            out->schedule_index = commit_seq;
            out->demod_status = d_res.status;
            out->demod_sfd_ok = d_res.sfd.ok;
            out->demod_fcs_pass =
                (d_res.payload.ok && d_res.payload.fcs_pass);
            if (out->demod_fcs_pass)
                out->demod_psdu = d_res.payload.bytes;
            out->sic_executed = processed.sic_executed;
            out->sic_committed = processed.sic_committed;
            out->sic_suppression_db =
                static_cast<float>(processed.sic_suppression_db);

            cir::CirRecord rec;
            rec.source_mode = cir::CirSourceMode::BistaticSensing;
            rec.seq_id = commit_seq;
            rec.pre_samples = want_pre;
            rec.post_samples = want_post;
            rec.detected_sync_origin = d_res.timing.preamble_start_sample;
            rec.cfo_hz = d_res.cfo.ok ? d_res.cfo.cfo_hz : 0.0;
            rec.samples_per_symbol = (d_res.timing.measured_period > 0.0)
                ? d_res.timing.measured_period
                : static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol);
            rec.center_freq_hz = cfg_.center_freq_hz;
            rec.rx_time_ticks =
                (observed_origin >= 0) ? observed_origin : job.window_start;
            rec.sfd_metric = d_res.sfd.metric;
            rec.estimator_us =
                static_cast<uint32_t>(d_res.cir.cir_estimate_us);

            bool cir_ok = false;
            if (d_res.cir.ok && want_pre == prof.cir_pre_samples &&
                want_post == prof.cir_post_samples &&
                !d_res.cir.cir_raw_taps.empty() &&
                d_res.cir.cir_raw_taps.size() ==
                    d_res.cir.cir_norm_taps.size()) {
                cir_ok = true;
                rec.status = cir::CirStatus::Ok;
                rec.cir_axis_origin = d_res.cir.cir_axis_origin;
                rec.peak_tap = d_res.cir.peak_tap;
                rec.peak_abs = (d_res.cir.peak_tap <
                                d_res.cir.cir_raw_taps.size())
                    ? std::abs(d_res.cir.cir_raw_taps[d_res.cir.peak_tap])
                    : d_res.cir.cir_peak_metric;
                rec.raw_l2_norm = d_res.cir.raw_l2_norm;
                rec.valid_repetitions = d_res.cir.valid_repetitions;
                rec.first_repetition = prof.cir_skip_initial_repetitions;
                rec.repetition_index = 0xFFFF;
                rec.repetition_count =
                    static_cast<uint16_t>(d_res.cir.valid_repetitions);
                out->raw_taps = d_res.cir.cir_raw_taps;
                out->norm_taps = d_res.cir.cir_norm_taps;
            } else if (need_external_cir && d_res.sfd.ok && d_res.timing.ok &&
                       d_res.timing.preamble_start_sample >= 0) {
                struct ScratchHolder {
                    cir::SyncCirScratch scratch;
                    bool reserved = false;
                };
                static thread_local ScratchHolder holder;
                if (!holder.reserved) {
                    holder.scratch.reserve(
                        openuwb::hrp::kHrpSamplesPerSymbol,
                        std::max<size_t>(1, want_pre + want_post));
                    holder.reserved = true;
                }
                cir::SyncCirRequest req;
                req.cir_axis_origin = d_res.timing.preamble_start_sample;
                req.samples_per_symbol = rec.samples_per_symbol;
                req.total_repetitions = cfg_.radar_cfg.sync_repetitions;
                req.skip_initial = cfg_.radar_cfg.cir_skip_initial;
                req.max_repetitions = cfg_.radar_cfg.cir_repetitions;
                req.pre = want_pre;
                req.post = want_post;
                req.cfo_hz = rec.cfo_hz;
                req.sample_rate_hz = openuwb::hrp::kHrpWorkSampleRateHz;

                const auto t_cir0 = std::chrono::steady_clock::now();
                cir::SyncCirOutput sc_out;
                if (cir::estimate_sync_cir(work, work_len, req, sync_code,
                                           holder.scratch, sc_out) &&
                    sc_out.status == cir::CirStatus::Ok &&
                    sc_out.tap_count > 0) {
                    cir_ok = true;
                    rec.estimator_us = static_cast<uint32_t>(
                        std::chrono::duration_cast<std::chrono::microseconds>(
                            std::chrono::steady_clock::now() - t_cir0)
                            .count());
                    rec.status = cir::CirStatus::Ok;
                    rec.cir_axis_origin = req.cir_axis_origin;
                    rec.peak_tap = sc_out.peak_tap;
                    rec.peak_abs = sc_out.peak_abs;
                    rec.raw_l2_norm = sc_out.raw_l2_norm;
                    rec.valid_repetitions = sc_out.valid_repetitions;
                    rec.first_repetition = sc_out.first_repetition;
                    rec.repetition_index = 0xFFFF;
                    rec.repetition_count =
                        static_cast<uint16_t>(sc_out.valid_repetitions);
                    out->raw_taps.assign(
                        holder.scratch.raw_taps.begin(),
                        holder.scratch.raw_taps.begin() +
                            static_cast<std::ptrdiff_t>(sc_out.tap_count));
                    out->norm_taps.assign(
                        holder.scratch.norm_taps.begin(),
                        holder.scratch.norm_taps.begin() +
                            static_cast<std::ptrdiff_t>(sc_out.tap_count));
                } else {
                    rec.status = cir::CirStatus::CirFailed;
                }
            } else if (d_res.status == openuwb::hrp::rx::DemodStatus::SfdFailed) {
                rec.status = cir::CirStatus::SfdFailed;
            } else if (d_res.status == openuwb::hrp::rx::DemodStatus::TimingFailed) {
                rec.status = cir::CirStatus::TimingFailed;
            } else {
                rec.status = cir::CirStatus::CirFailed;
            }

            out->cir_rec = rec;
            out->rebind_cir_ptrs();

            if (cir_ok)
                cir_ok_count.fetch_add(1, std::memory_order_relaxed);
            else
                cir_fail_count.fetch_add(1, std::memory_order_relaxed);
            if (out->demod_status == openuwb::hrp::rx::DemodStatus::Success) {
                demod_ok_count.fetch_add(1, std::memory_order_relaxed);
                if (out->demod_fcs_pass)
                    demod_fcs_ok_count.fetch_add(1, std::memory_order_relaxed);
            } else {
                demod_fail_count.fetch_add(1, std::memory_order_relaxed);
            }
            if (out->sic_committed)
                sic_committed_count.fetch_add(1, std::memory_order_relaxed);

            commit_ordered(commit_seq, std::move(out));
        };

    // 6. Run the shared continuous engine.
    struct NullRxSink : ContinuousRxEventSink {
        void info(std::string) override {}
        void result(uint64_t, int64_t, const std::string&,
                    const openuwb::hrp::rx::DemodResult*, double, bool,
                    const PacketCost*, const std::string&) override {}
        void snapshot(const runtime::rx::FixedToneCancelStats&, uint64_t,
                      size_t) override {}
        void finish(const RxSubmissionSummary&) override {}
    } null_sink;

    ContinuousRxEngine engine(std::move(ecfg));
    active_engine_.store(&engine, std::memory_order_release);
    const bool ok = engine.run(null_sink, std::move(custom_source));
    active_engine_.store(nullptr, std::memory_order_release);

    if (sink_)
        sink_->flush();

    const auto& es = engine.stats();
    stats_out.acq_seeds = es.acq_seeds;
    stats_out.windows_submitted = es.windows_submitted;
    stats_out.windows_completed = es.windows_completed;
    stats_out.target_slots_submitted = es.target_slots;
    stats_out.dropped_admission = es.dropped_queue;
    stats_out.expired_slots = es.target_expired;
    stats_out.rx_gaps = es.gaps;
    stats_out.cir_ok = cir_ok_count.load(std::memory_order_acquire);
    stats_out.cir_fail = cir_fail_count.load(std::memory_order_acquire);
    stats_out.demod_ok = demod_ok_count.load(std::memory_order_acquire);
    stats_out.demod_fcs_ok = demod_fcs_ok_count.load(std::memory_order_acquire);
    stats_out.demod_fail = demod_fail_count.load(std::memory_order_acquire);
    stats_out.sic_committed = sic_committed_count.load(std::memory_order_acquire);
    stats_out.final_lock_state = es.final_lock_state;
    stats_out.lock_entries = es.lock_entries;
    stats_out.holdover_entries = es.holdover_entries;
    stats_out.reacquire_entries = es.reacquire_entries;
    stats_out.learned_period_samples = es.learned_period_samples;
    stats_out.learned_period_ppm = es.learned_period_ppm;
    stats_out.elapsed_s = es.elapsed_s;

    if (!ok)
        error = engine.error();
    return ok;
}

} } // namespace runtime::sensing
} // namespace openuwb
