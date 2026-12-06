/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <openuwb/runtime/sensing/bistatic_radar_engine.h>

#include <openuwb/phy/hrp/rx/acq/scan_gate.h>
#include <openuwb/dsp/sliding_energy.h>
#include <openuwb/dsp/rational_resampler.h>
#include <openuwb/dsp/resample_window.h>
#include <openuwb/phy/hrp/common/sync_cir_core.h>
#include <openuwb/phy/hrp/rx/detail/stage_timing.h>
#include <openuwb/phy/hrp/rx/demodulator.h>
#include <openuwb/phy/hrp/tx/hrp_mod_core.h>
#include <openuwb/runtime/rx/fixed_tone_cancel_source.h>
#include <openuwb/runtime/rx/rx_burst_processor.h>
#include <openuwb/phy/hrp/rx/acq/folded_preamble_acquirer.h>
#include <openuwb/phy/hrp/common/grid_math.h>
#include <openuwb/phy/hrp/rx/periodic_lock_tracker.h>
#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/sensing/radar_meta.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <fstream>
#include <limits>
#include <mutex>
#include <thread>
#include <vector>

namespace openuwb {
namespace runtime {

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

BistaticRadarEngine::BistaticRadarEngine(const BistaticRxConfig& cfg, ICirSink* sink)
    : cfg_(cfg), sink_(sink)
{
}

void BistaticRadarEngine::request_stop()
{
    stop_requested_.store(true, std::memory_order_release);
}

bool BistaticRadarEngine::stop_requested() const
{
    return stop_requested_.load(std::memory_order_acquire);
}

bool BistaticRadarEngine::run(BistaticRxStats& stats_out,
                             std::string& error,
                             std::unique_ptr<pipeline::ISc16StreamSource> custom_source)
{
    stats_out = BistaticRxStats{};
    error.clear();

    // 1. Fail-closed validation
    if (!support::rate_matches_strict(
            support::kNativeRate737p28MHz, cfg_.native_rate_hz, support::kUhdReadbackRateRelTol)) {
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
        !pipeline::UhdDeviceSc16Source::is_supported()) {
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
    if (!load_txt_taps(taps_path, rx_taps, error)) {
        return false;
    }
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
        ? mod::packet_samples_998p4(
              cfg_.radar_cfg.sync_repetitions, n_sfd,
              std::max<size_t>(16, cfg_.max_psdu_bytes))
        : ((cfg_.radar_cfg.sync_repetitions + n_sfd + 2) * openuwb::hrp::kHrpSamplesPerSymbol +
           want_post + 2048);
    const size_t resampler_delay_native =
        static_cast<size_t>(std::ceil(filter_delay_65x / 65.0));
    const size_t capture_native =
        static_cast<size_t>(std::ceil(static_cast<double>(work_span) * 48.0 / 65.0)) +
        resampler_delay_native + 2048;

    const size_t acquire_pre_guard = 24576;
    const size_t post_guard = 16384;
    const size_t locked_roi_work = std::clamp<size_t>(cfg_.locked_roi_samples, 64, 480);
    const size_t locked_roi_native =
        static_cast<size_t>(std::ceil(static_cast<double>(locked_roi_work) * 48.0 / 65.0));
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
    while (history_size < min_history && history_size < (1u << 24)) {
        history_size <<= 1;
    }

    // 3. Frontend acquisition + openuwb::hrp::rx::PeriodicLockTracker + AutocorrGate
    hrp::rx::FoldedPreambleAcquirer xcorr;
    {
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
        xcorr.configure(xcfg);
    }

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
    openuwb::hrp::rx::PeriodicLockTracker lock(lock_cfg);

    hrp::rx::ScanGate autocorr_gate;
    autocorr_gate.enabled = true;
    const int64_t autocorr_lookback =
        xcorr.required_window_samples() + static_cast<int64_t>(acquire_window);

    // 4. Shared read-only templates & profiles
    std::vector<std::complex<float>> demod_tmpl;
    {
        mod::HrpModConfig mod_cfg;
        mod_cfg.code_index = cfg_.radar_cfg.code_index;
        mod_cfg.sync_repetitions = 1;
        mod_cfg.sfd_mode = sfd_str.c_str();
        mod::HrpModScratch mod_scratch;
        mod_scratch.reserve(1, 32 * 1016);
        std::vector<std::complex<float>> prefix(32 * 1016);
        size_t prefix_n = 0;
        if (!mod::modulate_prefix_waveform(
                mod_cfg, mod_scratch, prefix.data(), prefix.size(), prefix_n) ||
            prefix_n < openuwb::hrp::kHrpSamplesPerSymbol) {
            error = "failed to synthesize SYNC template for BistaticRadarEngine";
            return false;
        }
        demod_tmpl.assign(
            prefix.begin(),
            prefix.begin() + static_cast<std::ptrdiff_t>(openuwb::hrp::kHrpSamplesPerSymbol));
        openuwb::core::uwb_l2_normalize(demod_tmpl);
    }

    const bool need_external_cir =
        cfg_.decode_payload && (want_pre != 8 || want_post != 30);
    cir::PreparedSyncCode sync_code;
    if (need_external_cir) {
        const int8_t* hrp_code = openuwb::hrp::GetPreambleCode(cfg_.radar_cfg.code_index);
        if (!hrp_code || !cir::prepare_sync_cir_code(
                             hrp_code, openuwb::hrp::kHrpIpatovLength, sync_code)) {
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
        core::RationalResampler65_48Core::expected_output_length(max_window, rx_taps.size()) + 256;

    if (cfg_.sic_enable) {
        mod::HrpModConfig sic_mod;
        sic_mod.code_index = cfg_.sic_code_index;
        sic_mod.sync_repetitions = 1;
        sic_mod.sfd_mode = sic_sfd_storage.c_str();
        sic_mod.peak_amplitude = 0.8f;
        mod::HrpModScratch mod_scratch;
        mod_scratch.reserve(1, 32 * 1016);
        std::vector<std::complex<float>> sic_prefix(32 * 1016);
        size_t sic_prefix_n = 0;
        if (!mod::modulate_prefix_waveform(
                sic_mod, mod_scratch, sic_prefix.data(), sic_prefix.size(), sic_prefix_n) ||
            sic_prefix_n < openuwb::hrp::kHrpSamplesPerSymbol) {
            error = "failed to synthesize SIC template for BistaticRadarEngine";
            return false;
        }
        sic_sync_tmpl.assign(
            sic_prefix.begin(),
            sic_prefix.begin() + static_cast<std::ptrdiff_t>(openuwb::hrp::kHrpSamplesPerSymbol));
        const size_t sic_reps = std::max<size_t>(1, cfg_.sic_sync_reps);
        sic_preamble_tmpl.reserve(sic_reps * sic_sync_tmpl.size());
        for (size_t r = 0; r < sic_reps; ++r) {
            sic_preamble_tmpl.insert(
                sic_preamble_tmpl.end(), sic_sync_tmpl.begin(), sic_sync_tmpl.end());
        }
        sic_templates.sync = sic_sync_tmpl.data();
        sic_templates.sync_len = sic_sync_tmpl.size();
        sic_templates.preamble = sic_preamble_tmpl.data();
        sic_templates.preamble_len = sic_preamble_tmpl.size();

        live::apply_realtime_sic_fast_defaults(base_sic_cfg);
        base_sic_cfg.comm_code = cfg_.sic_code_index;
        base_sic_cfg.sync_reps = sic_reps;
        base_sic_cfg.sfd_mode = sic_sfd_storage.c_str();
        base_sic_cfg.sample_rate = openuwb::hrp::kHrpWorkSampleRateHz;
        base_sic_cfg.samples_per_symbol = openuwb::hrp::kHrpSamplesPerSymbol;
        base_sic_cfg.fit_skip_reps = (sic_reps >= 64) ? 16 : 1;
        base_sic_cfg.fit_reps = std::min<size_t>(sic_reps, base_sic_cfg.fit_skip_reps + 64);
        base_sic_cfg.allow_partial_window_clip = true;
        base_sic_cfg.enable_empirical_phase_tracking =
            (base_sic_cfg.backend == sic::SicEstimatorBackend::Ipatov);
        if (base_sic_cfg.max_window_samples == 0)
            base_sic_cfg.max_window_samples = max_work;
        if (base_sic_cfg.max_packet_samples == 0)
            base_sic_cfg.max_packet_samples = max_work;
        if (base_sic_cfg.roi_hi <= base_sic_cfg.roi_lo) {
            base_sic_cfg.roi_lo = 0;
            base_sic_cfg.roi_hi = static_cast<int64_t>(base_sic_cfg.max_window_samples);
        }
        if (base_sic_cfg.sub_roi_hi <= base_sic_cfg.sub_roi_lo) {
            base_sic_cfg.sub_roi_lo = 0;
            base_sic_cfg.sub_roi_hi = static_cast<int64_t>(base_sic_cfg.max_window_samples);
        }
    }

    openuwb::hrp::rx::HrpDemodConfig acq_prof = openuwb::hrp::rx::HrpDemodConfig::Default();
    live::apply_realtime_demod_fast_defaults(acq_prof);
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

    // 5. Open stream source
    std::unique_ptr<pipeline::ISc16StreamSource> source_owner;
    if (custom_source) {
        source_owner = std::move(custom_source);
    } else if (!cfg_.replay_file.empty()) {
        source_owner = std::make_unique<pipeline::ReplaySc16Source>(
            cfg_.replay_file, cfg_.native_rate_hz, cfg_.paced_replay);
    } else {
        pipeline::PipelineConfig pcfg;
        pcfg.source_type = pipeline::StreamSourceType::UhdDevice;
        pcfg.native_rate = cfg_.native_rate_hz;
        pcfg.uhd_args = cfg_.uhd_args;
        pcfg.uhd_channel = cfg_.uhd_channel;
        pcfg.uhd_antenna = cfg_.uhd_antenna;
        pcfg.uhd_subdev = cfg_.uhd_subdev;
        pcfg.uhd_center_freq = cfg_.center_freq_hz;
        pcfg.uhd_gain = cfg_.uhd_gain;
        pcfg.uhd_clock_source = cfg_.uhd_clock_source;
        pcfg.uhd_time_source = cfg_.uhd_time_source;
        source_owner = std::make_unique<pipeline::UhdDeviceSc16Source>(pcfg);
    }

    if (cfg_.fixed_tone_cancel_enable) {
        core::FixedToneCancelConfig tone_cfg;
        tone_cfg.enable = true;
        tone_cfg.sample_rate = cfg_.native_rate_hz;
        tone_cfg.tone_frequency_hz = cfg_.fixed_tone_cancel_frequency_hz;
        tone_cfg.period_s = cfg_.fixed_tone_cancel_period_s;
        tone_cfg.training_s = cfg_.fixed_tone_cancel_training_s;
        source_owner = std::make_unique<pipeline::FixedToneCancelSc16Source>(
            std::move(source_owner), tone_cfg, block_samples, 16);
    }

    if (!source_owner->open()) {
        error = "failed to open bistatic RX stream source";
        return false;
    }

    // 6. Ordered commit & worker pool
    std::atomic<uint64_t> cir_ok_count{ 0 };
    std::atomic<uint64_t> cir_fail_count{ 0 };
    std::atomic<uint64_t> demod_ok_count{ 0 };
    std::atomic<uint64_t> demod_fcs_ok_count{ 0 };
    std::atomic<uint64_t> demod_fail_count{ 0 };
    std::atomic<uint64_t> sic_committed_count{ 0 };
    std::atomic<uint64_t> windows_completed_count{ 0 };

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

    const size_t pool_cap = std::max<size_t>(4, cfg_.pool_capacity);
    const size_t n_workers = static_cast<size_t>(std::max(1, cfg_.dsp_workers));
    live::PacketSlotPool pool(pool_cap, max_window);

    try {
        pool.start(n_workers, [&](size_t /*worker_idx*/, live::PacketSlotPool::WorkerLoop& loop) {
            live::PacketSicOptions sic_opts;
            if (cfg_.sic_enable) {
                sic_opts.enabled = true;
                sic_opts.config = base_sic_cfg;
                sic_opts.templates = sic_templates;
            }
            live::RxBurstProcessor processor(
                rx_taps, demod_tmpl, max_window, std::move(sic_opts));
            cir::SyncCirScratch sync_cir_scratch;
            if (need_external_cir) {
                sync_cir_scratch.reserve(
                    openuwb::hrp::kHrpSamplesPerSymbol, std::max<size_t>(1, want_pre + want_post));
            }

            loop.run([&](const live::PacketJob& job) {
                const auto processed = processor.process(
                    job, job.iq.data(), job.count,
                    job.target_slot ? locked_prof : acq_prof,
                    /*auto_cir=*/false);
                const openuwb::hrp::rx::HrpDemodConfig& prof =
                    job.target_slot ? locked_prof : acq_prof;
                const demod::DemodResult& d_res = processed.decoded;
                const bool sic_exec = processed.sic_executed;
                const bool sic_comm = processed.sic_committed;
                const float sic_db = static_cast<float>(processed.sic_suppression_db);

                int64_t observed_origin = -1;
                if (d_res.timing.ok && d_res.timing.preamble_start_sample >= 0) {
                    observed_origin = job.window_start +
                        openuwb::hrp::map_work_sample_to_native(
                            d_res.timing.preamble_start_sample,
                            openuwb::hrp::kHrpWorkSampleRateHz,
                            cfg_.native_rate_hz,
                            filter_delay_65x);
                }

                if (job.feeds_lock) {
                    openuwb::hrp::rx::LockObservation obs;
                    obs.packet_id = job.id;
                    obs.schedule_generation = job.generation;
                    obs.slot_index = job.slot_index;
                    obs.window_origin = job.window_start;
                    obs.predicted_origin = job.seed;
                    obs.timing_ok = d_res.timing.ok;
                    obs.sfd_ok = d_res.sfd.ok;
                    obs.phr_ok = d_res.phr.ok;
                    obs.fcs_pass = (d_res.payload.ok && d_res.payload.fcs_pass);
                    obs.code_index = static_cast<int>(cfg_.radar_cfg.code_index);
                    obs.preamble_repetitions = cfg_.radar_cfg.sync_repetitions;
                    obs.sfd_mode = sfd_str;
                    obs.quality = d_res.timing.metric;
                    obs.from_target_window = job.target_slot;
                    if (observed_origin >= 0) {
                        obs.observed_origin = observed_origin;
                        obs.residual = obs.observed_origin - job.seed;
                    }
                    lock.push_observation(obs);
                }

                const uint64_t commit_seq = job.id - 1;
                auto out = std::make_unique<RadarBurstOutput>();
                out->schedule_index = commit_seq;
                out->demod_status = d_res.status;
                out->demod_sfd_ok = d_res.sfd.ok;
                out->demod_fcs_pass = (d_res.payload.ok && d_res.payload.fcs_pass);
                if (out->demod_fcs_pass) {
                    out->demod_psdu = d_res.payload.bytes;
                }
                out->sic_executed = sic_exec;
                out->sic_committed = sic_comm;
                out->sic_suppression_db = sic_db;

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
                rec.rx_time_ticks = (observed_origin >= 0) ? observed_origin : job.window_start;
                rec.sfd_metric = d_res.sfd.metric;
                rec.estimator_us = static_cast<uint32_t>(d_res.cir.cir_estimate_us);

                bool cir_ok = false;
                if (d_res.cir.ok &&
                    want_pre == prof.cir_pre_samples &&
                    want_post == prof.cir_post_samples &&
                    !d_res.cir.cir_raw_taps.empty() &&
                    d_res.cir.cir_raw_taps.size() == d_res.cir.cir_norm_taps.size()) {
                    cir_ok = true;
                    rec.status = cir::CirStatus::Ok;
                    rec.cir_axis_origin = d_res.cir.cir_axis_origin;
                    rec.peak_tap = d_res.cir.peak_tap;
                    rec.peak_abs = (d_res.cir.peak_tap < d_res.cir.cir_raw_taps.size())
                        ? std::abs(d_res.cir.cir_raw_taps[d_res.cir.peak_tap])
                        : d_res.cir.cir_peak_metric;
                    rec.raw_l2_norm = d_res.cir.raw_l2_norm;
                    rec.valid_repetitions = d_res.cir.valid_repetitions;
                    rec.first_repetition = prof.cir_skip_initial_repetitions;
                    rec.repetition_index = 0xFFFF;
                    rec.repetition_count = static_cast<uint16_t>(d_res.cir.valid_repetitions);
                    out->raw_taps = d_res.cir.cir_raw_taps;
                    out->norm_taps = d_res.cir.cir_norm_taps;
                } else if (need_external_cir &&
                           d_res.sfd.ok &&
                           d_res.timing.ok &&
                           d_res.timing.preamble_start_sample >= 0) {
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
                    if (cir::estimate_sync_cir(
                            processor.last_work_data(), processor.last_work_len(),
                            req, sync_code, sync_cir_scratch, sc_out) &&
                        sc_out.status == cir::CirStatus::Ok &&
                        sc_out.tap_count > 0) {
                        cir_ok = true;
                        rec.estimator_us = static_cast<uint32_t>(
                            std::chrono::duration_cast<std::chrono::microseconds>(
                                std::chrono::steady_clock::now() - t_cir0).count());
                        rec.status = cir::CirStatus::Ok;
                        rec.cir_axis_origin = req.cir_axis_origin;
                        rec.peak_tap = sc_out.peak_tap;
                        rec.peak_abs = sc_out.peak_abs;
                        rec.raw_l2_norm = sc_out.raw_l2_norm;
                        rec.valid_repetitions = sc_out.valid_repetitions;
                        rec.first_repetition = sc_out.first_repetition;
                        rec.repetition_index = 0xFFFF;
                        rec.repetition_count = static_cast<uint16_t>(sc_out.valid_repetitions);
                        out->raw_taps.assign(
                            sync_cir_scratch.raw_taps.begin(),
                            sync_cir_scratch.raw_taps.begin() +
                                static_cast<std::ptrdiff_t>(sc_out.tap_count));
                        out->norm_taps.assign(
                            sync_cir_scratch.norm_taps.begin(),
                            sync_cir_scratch.norm_taps.begin() +
                                static_cast<std::ptrdiff_t>(sc_out.tap_count));
                    } else {
                        rec.status = cir::CirStatus::CirFailed;
                    }
                } else if (d_res.status == demod::DemodStatus::SfdFailed) {
                    rec.status = cir::CirStatus::SfdFailed;
                } else if (d_res.status == demod::DemodStatus::TimingFailed) {
                    rec.status = cir::CirStatus::TimingFailed;
                } else {
                    rec.status = cir::CirStatus::CirFailed;
                }

                out->cir_rec = rec;
                out->rebind_cir_ptrs();

                windows_completed_count.fetch_add(1, std::memory_order_relaxed);
                if (cir_ok) {
                    cir_ok_count.fetch_add(1, std::memory_order_relaxed);
                } else {
                    cir_fail_count.fetch_add(1, std::memory_order_relaxed);
                }
                if (out->demod_status == demod::DemodStatus::Success) {
                    demod_ok_count.fetch_add(1, std::memory_order_relaxed);
                    if (out->demod_fcs_pass) {
                        demod_fcs_ok_count.fetch_add(1, std::memory_order_relaxed);
                    }
                } else {
                    demod_fail_count.fetch_add(1, std::memory_order_relaxed);
                }
                if (sic_comm) {
                    sic_committed_count.fetch_add(1, std::memory_order_relaxed);
                }

                commit_ordered(commit_seq, std::move(out));
            });
        });
    } catch (const std::exception& e) {
        source_owner->close();
        pool.stop();
        error = e.what();
        return false;
    }

    if (!source_owner->start_stream()) {
        source_owner->close();
        pool.stop();
        error = "failed to start bistatic RX stream";
        return false;
    }

    // 7. Streaming producer loop
    std::vector<std::complex<int16_t>> ring(history_size);
    std::vector<std::complex<int16_t>> incoming(block_samples);

    const bool is_unpaced_replay = !cfg_.replay_file.empty() && !cfg_.paced_replay;
    const auto t_start = std::chrono::steady_clock::now();

    int64_t end = 0;
    int64_t valid_begin = 0;
    uint64_t submitted_id = 0;
    size_t cur_pre_guard = lock.pre_guard();

    bool pending_acq_valid = false;
    int64_t pending_acq_seed = 0;
    int64_t pending_acq_ws = 0;
    size_t pending_acq_guard = cur_pre_guard;

    uint64_t tracked_gen = lock.generation();
    uint64_t min_next_slot = 0;

    auto sync_pre_guard = [&]() {
        const size_t want = (lock.state() == openuwb::hrp::rx::LockState::Locked)
            ? locked_pre_guard
            : acquire_pre_guard;
        if (want != cur_pre_guard && lock.set_pre_guard(want)) {
            cur_pre_guard = want;
        }
    };

    auto submit_job = [&](live::PacketRequest& req, size_t count) -> bool {
        if (cfg_.max_pulses > 0 && stats_out.windows_submitted >= cfg_.max_pulses) {
            return false;
        }
        req.id = submitted_id + 1;
        if (is_unpaced_replay) {
            while (!stop_requested_.load(std::memory_order_acquire)) {
                if (pool.submit(req, count, ring)) {
                    ++submitted_id;
                    ++stats_out.windows_submitted;
                    return true;
                }
                pool.wait_for_free_slot(std::chrono::milliseconds(5));
            }
            return false;
        }
        if (pool.submit(req, count, ring)) {
            ++submitted_id;
            ++stats_out.windows_submitted;
            return true;
        }
        ++stats_out.dropped_admission;
        return false;
    };

    auto wait_drain_for_lock_step = [&]() {
        if (!is_unpaced_replay) {
            return;
        }
        while (pool.backlog() > 0 && !stop_requested_.load(std::memory_order_acquire)) {
            pool.wait_drained_or_timeout(std::chrono::milliseconds(5));
        }
        lock.drain_observations();
        if (lock.generation() != tracked_gen) {
            tracked_gen = lock.generation();
            min_next_slot = (lock.state() == openuwb::hrp::rx::LockState::Verify) ? 1 : 0;
        } else if (lock.state() == openuwb::hrp::rx::LockState::Verify && min_next_slot == 0) {
            min_next_slot = 1;
        }
        sync_pre_guard();
    };

    while (!stop_requested_.load(std::memory_order_acquire)) {
        if (cfg_.max_pulses > 0 && stats_out.windows_submitted >= cfg_.max_pulses)
            break;
        if (cfg_.duration_s > 0.0) {
            const double dt = std::chrono::duration<double>(
                std::chrono::steady_clock::now() - t_start).count();
            if (dt >= cfg_.duration_s)
                break;
        }

        const size_t at0 = static_cast<size_t>(end) & (history_size - 1);
        const bool direct = (at0 + block_samples <= history_size);
        std::complex<int16_t>* dst = direct ? (ring.data() + at0) : incoming.data();

        pipeline::StreamReadMeta meta;
        const size_t n = source_owner->read_samples(dst, block_samples, meta);

        if (meta.is_gap || (n > 0 && meta.start_sample_abs != end)) {
            ++stats_out.rx_gaps;
            pending_acq_valid = false;
            end = meta.start_sample_abs;
            valid_begin = end;
            xcorr.reset(end);
            if (n > 0 && direct) {
                const size_t at = static_cast<size_t>(end) & (history_size - 1);
                if (at + n <= history_size) {
                    std::memmove(ring.data() + at, ring.data() + at0,
                                 n * sizeof(std::complex<int16_t>));
                    dst = ring.data() + at;
                } else {
                    std::copy_n(ring.data() + at0, n, incoming.data());
                    dst = incoming.data();
                }
            }
            lock.note_time_discontinuity();
            tracked_gen = lock.generation();
            min_next_slot = 0;
            sync_pre_guard();
        }

        if (n > 0) {
            const size_t at = static_cast<size_t>(end) & (history_size - 1);
            if (dst != ring.data() + at) {
                const size_t first = std::min(n, history_size - at);
                std::copy_n(incoming.data(), first, ring.data() + at);
                if (n > first) {
                    std::copy_n(incoming.data() + first, n - first, ring.data());
                }
            }
            end += static_cast<int64_t>(n);
            valid_begin = std::max<int64_t>(
                valid_begin, end - static_cast<int64_t>(history_size));

            const auto gate_action = autocorr_gate.update(
                lock.scheduled(), end, valid_begin, autocorr_lookback, n);
            if (gate_action.reset) {
                xcorr.reset(gate_action.reset_at);
            }

            if (gate_action.scan) {
                while (xcorr.probe() + xcorr.required_window_samples() <= end) {
                    double metric = 0.0;
                    const int64_t seed = xcorr.scan(ring, valid_begin, &metric);
                    if (seed < 0)
                        continue;
                    ++stats_out.acq_seeds;
                    if (lock.scheduled())
                        continue;
                    if (!pending_acq_valid) {
                        const int64_t ws = std::max<int64_t>(
                            valid_begin, seed - static_cast<int64_t>(cur_pre_guard));
                        pending_acq_valid = true;
                        pending_acq_seed = seed;
                        pending_acq_ws = ws;
                        pending_acq_guard = static_cast<size_t>(seed - ws);
                    }
                }
            }

            if (pending_acq_valid &&
                end >= pending_acq_ws + static_cast<int64_t>(acquire_window)) {
                if (pending_acq_ws >= valid_begin) {
                    live::PacketRequest req;
                    req.seed = pending_acq_seed;
                    req.window_start = pending_acq_ws;
                    req.predicted_rel_work = static_cast<int64_t>(
                        std::llround(static_cast<double>(pending_acq_guard) * 65.0 / 48.0));
                    req.guard = pending_acq_guard;
                    req.slot_index = std::numeric_limits<uint64_t>::max();
                    req.generation = lock.generation();
                    req.target_slot = false;
                    req.feeds_lock = true;
                    submit_job(req, acquire_window);
                    pending_acq_valid = false;
                    if (!lock.locked()) {
                        wait_drain_for_lock_step();
                    }
                } else {
                    pending_acq_valid = false;
                }
            }
        }

        // Drain worker observations & sync pre-guard before cutting target slots
        lock.drain_observations();
        if (lock.generation() != tracked_gen) {
            tracked_gen = lock.generation();
            min_next_slot = (lock.state() == openuwb::hrp::rx::LockState::Verify) ? 1 : 0;
        } else if (lock.state() == openuwb::hrp::rx::LockState::Verify && min_next_slot == 0) {
            min_next_slot = 1;
        }
        sync_pre_guard();

        // Target path: cut scheduled windows from learned (t0, period) grid
        while (lock.scheduled() &&
               (cfg_.max_pulses == 0 || stats_out.windows_submitted < cfg_.max_pulses)) {
            hrp::rx::TargetSlotPlan plan = lock.plan_for_slot(min_next_slot);
            if (plan.window_end > end)
                break;

            if (plan.window_start < valid_begin) {
                lock.abandon_slot(plan.slot_index);
                ++stats_out.expired_slots;
                min_next_slot = plan.slot_index + 1;
                continue;
            }

            const size_t count = static_cast<size_t>(plan.window_end - plan.window_start);
            live::PacketRequest req;
            req.seed = plan.predicted_origin;
            req.window_start = plan.window_start;
            req.predicted_rel_work = static_cast<int64_t>(std::llround(
                (static_cast<double>(plan.predicted_origin - plan.window_start) * 65.0 +
                 filter_delay_65x) / 48.0));
            req.guard = plan.pre_guard;
            req.slot_index = plan.slot_index;
            req.generation = plan.generation;
            req.target_slot = true;
            req.feeds_lock = true;

            if (submit_job(req, count)) {
                lock.commit_plan(plan);
                ++stats_out.target_slots_submitted;
                min_next_slot = plan.slot_index + 1;
                if (!lock.locked()) {
                    wait_drain_for_lock_step();
                }
            } else {
                lock.note_slot_outcome(plan.slot_index, hrp::rx::TargetSlotOutcome::DroppedQueue);
                min_next_slot = plan.slot_index + 1;
                break;
            }
        }

        std::string src_err;
        if (source_owner->fatal_error(&src_err)) {
            error = "bistatic RX source error: " + src_err;
            break;
        }
        const std::string werr = pool.failure();
        if (!werr.empty()) {
            error = "bistatic RX worker error: " + werr;
            break;
        }
        if (meta.is_eof || (n == 0 && source_owner->is_eof()))
            break;
    }

    // 8. EOF flush for any trailing partial window that still covers the preamble
    if (!stop_requested_.load(std::memory_order_acquire) &&
        error.empty() &&
        (cfg_.max_pulses == 0 || stats_out.windows_submitted < cfg_.max_pulses)) {
        const int64_t min_preamble_native =
            static_cast<int64_t>(std::ceil(
                static_cast<double>(cfg_.radar_cfg.sync_repetitions * openuwb::hrp::kHrpSamplesPerSymbol) *
                48.0 / 65.0)) +
            static_cast<int64_t>(resampler_delay_native) + 512;

        if (pending_acq_valid &&
            pending_acq_ws >= valid_begin &&
            end - pending_acq_ws >= static_cast<int64_t>(pending_acq_guard) + min_preamble_native) {
            const size_t avail = static_cast<size_t>(
                std::min<int64_t>(acquire_window, end - pending_acq_ws));
            live::PacketRequest req;
            req.seed = pending_acq_seed;
            req.window_start = pending_acq_ws;
            req.predicted_rel_work = static_cast<int64_t>(
                std::llround(static_cast<double>(pending_acq_guard) * 65.0 / 48.0));
            req.guard = pending_acq_guard;
            req.slot_index = std::numeric_limits<uint64_t>::max();
            req.generation = lock.generation();
            req.target_slot = false;
            req.feeds_lock = true;
            submit_job(req, avail);
            pending_acq_valid = false;
            wait_drain_for_lock_step();
        }

        if (lock.scheduled() &&
            (cfg_.max_pulses == 0 || stats_out.windows_submitted < cfg_.max_pulses)) {
            hrp::rx::TargetSlotPlan plan = lock.plan_for_slot(min_next_slot);
            if (plan.window_start >= valid_begin &&
                end - plan.window_start >= static_cast<int64_t>(plan.pre_guard) + min_preamble_native) {
                const size_t avail = static_cast<size_t>(
                    std::min<int64_t>(plan.window_end - plan.window_start, end - plan.window_start));
                live::PacketRequest req;
                req.seed = plan.predicted_origin;
                req.window_start = plan.window_start;
                req.predicted_rel_work = static_cast<int64_t>(std::llround(
                    (static_cast<double>(plan.predicted_origin - plan.window_start) * 65.0 +
                     filter_delay_65x) / 48.0));
                req.guard = plan.pre_guard;
                req.slot_index = plan.slot_index;
                req.generation = plan.generation;
                req.target_slot = true;
                req.feeds_lock = true;
                if (submit_job(req, avail)) {
                    lock.commit_plan(plan);
                    ++stats_out.target_slots_submitted;
                    ++min_next_slot;
                }
            }
        }
    }

    source_owner->close();
    pool.stop();
    if (sink_)
        sink_->flush();
    lock.drain_observations();

    const std::string werr = pool.failure();
    if (error.empty() && !werr.empty()) {
        error = "bistatic RX worker error: " + werr;
    }

    const auto lock_stats = lock.stats();
    stats_out.windows_completed = windows_completed_count.load(std::memory_order_acquire);
    stats_out.cir_ok = cir_ok_count.load(std::memory_order_acquire);
    stats_out.cir_fail = cir_fail_count.load(std::memory_order_acquire);
    stats_out.demod_ok = demod_ok_count.load(std::memory_order_acquire);
    stats_out.demod_fcs_ok = demod_fcs_ok_count.load(std::memory_order_acquire);
    stats_out.demod_fail = demod_fail_count.load(std::memory_order_acquire);
    stats_out.sic_committed = sic_committed_count.load(std::memory_order_acquire);
    stats_out.final_lock_state = lock.state();
    stats_out.lock_entries = lock_stats.lock_entries;
    stats_out.holdover_entries = lock_stats.holdover_entries;
    stats_out.reacquire_entries = lock_stats.reacquire_entries;
    stats_out.learned_period_samples = lock_stats.period_samples;
    stats_out.learned_period_ppm = lock_stats.period_ppm;
    stats_out.elapsed_s = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - t_start).count();

    return error.empty();
}

} // namespace runtime
} // namespace openuwb
