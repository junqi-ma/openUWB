/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Live receive session shell: CLI config -> ContinuousRxEngine -> console.
 *
 * All signal-chain and threading work now lives in
 * openuwb::runtime::ContinuousRxEngine (lib/runtime/rx).  This file only
 * resolves the PHY resources, maps LiveRxConfig onto ContinuousRxConfig and
 * prints the byte-compatible console protocol through ConsoleReporter.
 */
#include "live_rx_session.h"

#include "console_reporter.h"
#include "../bpm_ablation_env.h"

#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/phy/hrp/rx/acq/folded_preamble_acquirer.h>
#include <openuwb/phy/hrp/rx/demod_config.h>
#include <openuwb/phy/hrp/tx/hrp_mod_core.h>
#include <openuwb/runtime/core/resource_locator.h>
#include <openuwb/runtime/core/timed_rx_plan.h>
#include <openuwb/runtime/rx/continuous_rx_engine.h>
#include <openuwb/runtime/rx/fixed_tone_cancel_source.h>
#include <openuwb/sic/sic_unified.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace openuwb;

namespace openuwb {
namespace app {

static volatile std::sig_atomic_t interrupted = 0;
static void on_signal(int) { interrupted = 1; }

namespace {

sic::SicPolicy sic_policy_from_cli(const std::string& s)
{
    if (s == "preamble") return sic::SicPolicy::PreambleOnly;
    if (s == "full") return sic::SicPolicy::FullPacket;
    return sic::SicPolicy::AutoFallback; // "auto"
}

sic::SicEstimatorBackend sic_backend_from_cli(const std::string& s)
{
    if (s == "discrete") return sic::SicEstimatorBackend::DiscreteCir;
    if (s == "path") return sic::SicEstimatorBackend::PathFractional;
    return sic::SicEstimatorBackend::Ipatov; // "ipatov"
}

// Immutable SIC waveform templates shared by every worker.  Each worker copies
// the raw pointer view (SicUnifiedTemplates) but the shared_ptr keeps the
// backing vectors alive for the whole worker lifetime.
struct SicTemplateBundle {
    std::vector<std::complex<float>> sync;
    std::vector<std::complex<float>> preamble;
    sic::SicUnifiedTemplates templates;
};

// Build one shaped SYNC symbol for the configured interferer code and tile it
// into a full preamble template.  This mirrors the TX modulator, so the SIC
// waveform-scale check and the Ipatov unit-impulse cache stay consistent.
std::shared_ptr<SicTemplateBundle> make_sic_template_bundle(const LiveRxConfig& o)
{
    auto bundle = std::make_shared<SicTemplateBundle>();

    openuwb::hrp::tx::HrpModConfig mod_cfg;
    mod_cfg.code_index = o.sic_code;
    mod_cfg.sync_repetitions = 1;
    mod_cfg.sfd_mode = o.sic_sfd.c_str();
    mod_cfg.peak_amplitude = 0.8f;

    openuwb::hrp::tx::HrpModScratch mod_scratch;
    const size_t prefix_cap = 64 * 1016;
    mod_scratch.reserve(1, prefix_cap);
    std::vector<std::complex<float>> prefix(prefix_cap);
    size_t prefix_n = 0;
    if (!openuwb::hrp::tx::modulate_prefix_waveform(mod_cfg, mod_scratch, prefix.data(),
                                       prefix.size(), prefix_n) ||
        prefix_n < 1016)
        throw std::runtime_error("cannot build SIC interferer SYNC template");

    bundle->sync.assign(prefix.begin(), prefix.begin() + 1016);
    bundle->preamble.reserve(o.sic_reps * bundle->sync.size());
    for (size_t rep = 0; rep < o.sic_reps; ++rep)
        bundle->preamble.insert(bundle->preamble.end(), bundle->sync.begin(),
                                bundle->sync.end());

    bundle->templates.sync = bundle->sync.data();
    bundle->templates.sync_len = bundle->sync.size();
    bundle->templates.preamble = bundle->preamble.data();
    bundle->templates.preamble_len = bundle->preamble.size();
    return bundle;
}

std::string taps_file_for(const std::string& taps)
{
    if (taps == "quality")    return "taps_quality_minorder.txt";
    if (taps == "eq32")       return "taps_quality_eq32.txt";
    if (taps == "realtime")   return "taps_realtime_minorder.txt";
    if (taps == "eq16")       return "taps_realtime_eq16.txt";
    if (taps == "ch250_eq16") return "taps_ch250_eq16.txt";
    if (taps == "ch250_eq24") return "taps_ch250_eq24.txt";
    if (taps == "ch250_eq32") return "taps_ch250_eq32.txt";
    if (taps == "ch250_eq48") return "taps_ch250_eq48.txt";
    throw std::runtime_error("--taps " + taps + " is not a known tap set");
}

template <class T>
std::vector<T> load(const std::string& path)
{
    std::vector<T> out;
    std::string err;
    if (!runtime::load_binary_vector(path, out, err))
        throw std::runtime_error(err);
    return out;
}

} // namespace

int run_live_rx(const LiveRxConfig& o)
{
    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    const std::string res_root = resolve_res_dir(o);
    const auto taps = load<float>(
        res_root + "/resampler_65_48/" + taps_file_for(o.taps));
    const auto tmpl = load<std::complex<float>>(
        res_root + "/reference_preamble_code10_998p4.cf32");

    // ---- PHY-derived target window geometry ------------------------------
    openuwb::hrp::rx::HrpDemodConfig geom;
    geom.code_index = 10;
    geom.preamble_repetitions = 256;
    geom.sfd_mode = "4z2";
    geom.max_psdu_bytes = 127;
    const size_t work_span = openuwb::hrp::tx::packet_samples_998p4(
        geom.preamble_repetitions, 8, geom.max_psdu_bytes);
    const size_t native_span =
        size_t(std::llround(double(work_span) * 48.0 / 65.0)) + 1024;
    const size_t pre_guard = pre;
    const size_t post_guard = o.post_guard;
    if (pre_guard + native_span + post_guard > window)
        throw std::runtime_error("target window geometry exceeds the job buffer");
    const size_t locked_roi_native =
        size_t(std::llround(double(o.locked_roi) * 48.0 / 65.0));
    const size_t resampler_delay_native = size_t(
        std::llround(0.5 * double(taps.size() - 1) * 48.0 / 65.0));
    const size_t locked_pre_guard_min =
        locked_roi_native + resampler_delay_native + 1024;
    if (o.locked_pre_guard < locked_pre_guard_min)
        throw std::runtime_error(
            "--locked-pre-guard must be >= " +
            std::to_string(locked_pre_guard_min) +
            " (locked ROI " + std::to_string(locked_roi_native) +
            " + resampler group delay " + std::to_string(resampler_delay_native) +
            " + 1024 margin native samples)");
    if (o.locked_pre_guard + native_span + post_guard > window)
        throw std::runtime_error(
            "locked target window geometry exceeds the job buffer");

    // ---- demodulation profiles ------------------------------------------
    openuwb::hrp::rx::HrpDemodConfig acq;
    openuwb::runtime::rx::apply_realtime_demod_fast_defaults(acq);
    acq.code_index = 10;
    acq.preamble_repetitions = 256;
    acq.cir_repetitions = 246;
    acq.sfd_mode = "4z2";
    acq.cir_soft_chip_mode = o.cir == "full"
        ? openuwb::hrp::rx::CirSoftChipMode::Full
        : openuwb::hrp::rx::CirSoftChipMode::Bypass;
    acq.rx_softchip_on_demand = o.ondemand_resolved;
    acq.rx_fused_payload_cmf = o.fused;
    acq.rx_fused_phr_cmf = o.fused;
    acq.rx_sfo_from_cfo = o.sfo_from_cfo;
    acq.carrier_freq_hz = o.freq;
    apps::apply_bpm_ablation(acq, true);
    acq.fused_gate_ppm = o.fused_gate_ppm;
    acq.cfo_refit_mode = (o.cfo_refit == "auto") ? 1
                       : (o.cfo_refit == "skip") ? 2 : 0;
    acq.cfo_refit_skip_rad = o.cfo_refit_skip_rad;
    acq.cfo_refit_min_peaks = o.cfo_refit_min_peaks;
    acq.rx_stop_after_sfd = (o.stop_after_sfd == "on");
    acq.rx_stop_after_cir = (o.stop_after_cir == "on");
    acq.rx_timing_sparse = (o.timing_sparse == "on");
    acq.rx_timing_shaped_sparse =
        (o.timing_shaped == "on") ||
        (o.timing_shaped == "auto" && o.timing_sparse == "off");
    acq.rx_sync_par_three_samples = o.par_only == "window3";
    acq.rx_sfd_par_three_samples = acq.rx_sync_par_three_samples ||
                                   o.par_only == "window3-sfd";
    acq.rx_par_confirm = o.par_only == "guarded" || acq.rx_sfd_par_three_samples;
    acq.rx_sync_par_only = o.par_only == "sync" || o.par_only == "both" ||
                           acq.rx_par_confirm;
    acq.rx_sfd_par_only = o.par_only == "sfd" || o.par_only == "both" ||
                          acq.rx_par_confirm;
    acq.timing_search_margin = 131072;
    acq.timing_max_backtrack_symbols = 128;

    openuwb::hrp::rx::HrpDemodConfig locked = acq;
    locked.sync_strategy = openuwb::hrp::rx::SyncStrategy::Locked;
    locked.locked_roi_samples = o.locked_roi;
    locked.locked_allow_backtrack = false;
    locked.locked_grid_timing = (o.locked_timing == "grid");
    locked.timing_search_margin = 0;
    locked.timing_max_backtrack_symbols = 0;

    // ---- lock configuration ---------------------------------------------
    openuwb::hrp::rx::PeriodicLockConfig lock_cfg;
    lock_cfg.sample_rate = fs;
    lock_cfg.nominal_period_s = o.period_ms * 1e-3;
    lock_cfg.verify_observations = o.lock_observations;
    lock_cfg.holdover_miss_count = o.holdover;
    lock_cfg.reacquire_miss_count = o.reacquire;
    lock_cfg.residual_limit_samples =
        o.lock_residual_limit > 0.0
            ? o.lock_residual_limit
            : std::max(lock_cfg.residual_limit_samples,
                       double(locked_roi_native));
    lock_cfg.code_index = 10;
    lock_cfg.preamble_repetitions = 256;
    lock_cfg.sfd_mode = "4z2";
    lock_cfg.require_fcs = (o.lock_fcs == "on");
    lock_cfg.geometry = hrp::rx::target_window_geometry(
        /*sync_span=*/size_t(std::llround(256.0 * 1016.0 * 48.0 / 65.0)),
        /*sfd_span=*/size_t(std::llround(8.0 * 1016.0 * 48.0 / 65.0)),
        /*phr_span=*/size_t(std::llround(21.0 * 512.0 * 2.0 * 48.0 / 65.0)),
        /*payload_span=*/size_t(std::llround(1208.0 * 64.0 * 2.0 * 48.0 / 65.0)),
        /*pulse_halo=*/1024, pre_guard, post_guard);
    lock_cfg.window_capacity = window;

    // ---- engine configuration -------------------------------------------
    runtime::rx::ContinuousRxConfig cfg;
    cfg.native_rate_hz = fs;
    cfg.work_rate_hz = work_fs;
    cfg.resampler_taps = taps;
    cfg.sync_template = tmpl;
    cfg.replay_file = o.replay;
    cfg.paced_replay = true;
    cfg.timed_mode = (o.mode == "timed");
    cfg.timed_plan.sample_rate = fs;
    cfg.timed_plan.alignment = o.timed_alignment;
    cfg.timed_plan.max_lookahead = o.timed_lookahead;
    cfg.timed_plan.command_lead_s = o.timed_lead_us * 1e-6;
    cfg.timed_t0_s = o.timed_t0_ms * 1e-3;
    cfg.uhd.native_rate = fs;
    cfg.uhd.uhd_args = o.args;
    cfg.uhd.uhd_channel = o.channel;
    cfg.uhd.uhd_antenna = o.antenna;
    cfg.uhd.uhd_subdev = o.subdev;
    cfg.uhd.uhd_center_freq = o.freq;
    cfg.uhd.uhd_gain = o.gain;
    cfg.tone_enable = o.tone && (o.mode != "timed");
    cfg.tone_period_s = o.tone_period_ms * 1e-3;
    cfg.tone_training_s = o.tone_training_ms * 1e-3;
    cfg.tone_raw_blocks = o.raw_blocks;
    cfg.tone_window_policy = (o.tone_when_locked == "window");
    cfg.pre_guard = pre_guard;
    cfg.locked_pre_guard = o.locked_pre_guard;
    cfg.post_guard = post_guard;
    cfg.window_capacity = window;
    cfg.acquire_window_samples = window;
    cfg.block_samples = block;
    cfg.history_size = history_size;
    cfg.pool_capacity = o.capacity;
    cfg.worker_count = o.workers;
    cfg.lock_config = lock_cfg;
    cfg.lock_fcs_identity = (o.lock_fcs == "on");
    cfg.use_locked_profile = (o.sync == "locked");
    cfg.acquire_profile = acq;
    cfg.locked_profile = locked;
    cfg.auto_cir = (o.cir == "auto");
    cfg.cir_center_freq_hz = o.freq;
    cfg.acquisition.xcorr = (o.acq_mode == "xcorr");
    cfg.acquisition.span = int64_t(o.acq_span);
    cfg.acquisition.step = int64_t(o.acq_step);
    cfg.acquisition.persist = int64_t(o.acq_persist);
    cfg.acquisition.low = o.acq_low;
    cfg.acquisition.peak = o.acq_peak;
    cfg.acquisition.scan_suspend_when_locked = o.autocorr_suspend;
    cfg.acquisition.resume_lookback = o.autocorr_resume_lookback;
    cfg.acquisition.interference_enabled = o.interference;
    if (cfg.acquisition.xcorr) {
        cfg.acquisition.xcorr_config.code_index = size_t(lock_cfg.code_index);
        cfg.acquisition.xcorr_config.preamble_reps =
            lock_cfg.preamble_repetitions;
        cfg.acquisition.xcorr_config.k_coh = o.acq_xcorr_k_coh;
        cfg.acquisition.xcorr_config.g_fast = o.acq_xcorr_g_fast;
        cfg.acquisition.xcorr_config.g_full = o.acq_xcorr_g_full;
        cfg.acquisition.xcorr_config.hop_symbols = o.acq_xcorr_hop;
        cfg.acquisition.xcorr_config.par_fast_thr = o.acq_xcorr_par_fast;
        cfg.acquisition.xcorr_config.par_thr = o.acq_xcorr_par;
    }
    cfg.duration_s = o.seconds;
    cfg.interrupted = &interrupted;
    cfg.report_interference_events = true;
    cfg.catch_worker_exceptions = true;

    // ---- optional SIC stage ---------------------------------------------
    std::shared_ptr<SicTemplateBundle> sic_templates;
    if (o.sic != "off") {
        sic_templates = make_sic_template_bundle(o);
        auto& sc = cfg.sic_options.config;
        cfg.sic_options.enabled = true;
        cfg.sic_options.templates = sic_templates->templates;
        sc.policy = sic_policy_from_cli(o.sic);
        sc.backend = sic_backend_from_cli(o.sic_backend);
        sc.comm_code = o.sic_code;
        sc.sync_reps = o.sic_reps;
        sc.samples_per_symbol = 1016;
        sc.sample_rate = work_fs;
        sc.sfd_mode = o.sic_sfd.c_str();
        sc.fit_skip_reps = (o.sic_reps >= 64) ? 16 : 1;
        sc.fit_reps = std::min<size_t>(o.sic_reps, sc.fit_skip_reps + 64);
        sc.allow_partial_window_clip = (o.sic == "preamble" || o.sic == "auto");
        sc.enable_empirical_phase_tracking = (o.sic_backend == "ipatov");
        sc.roi_lo = 0;
        sc.roi_hi = 0;
        sc.sub_roi_lo = 0;
        sc.sub_roi_hi = 0;
        sc.observed_end_sample = 0;
        openuwb::runtime::rx::apply_realtime_sic_fast_defaults(sc);
        sc.rx_timing_sparse = (o.timing_sparse == "on");
        sc.rx_timing_shaped_sparse =
            (o.timing_shaped == "on") ||
            (o.timing_shaped == "auto" && o.timing_sparse == "off");
        sc.cfo_refit_mode = (o.cfo_refit == "auto") ? 1
                          : (o.cfo_refit == "skip") ? 2 : 0;
    }

    // ---- optional CIR UDP export ----------------------------------------
    std::unique_ptr<runtime::rx::Ucr5UdpCirSink> cir_udp_sink;
    if (!o.cir_udp.empty()) {
        const auto colon = o.cir_udp.rfind(':');
        if (colon == std::string::npos || colon == 0 ||
            colon + 1 >= o.cir_udp.size())
            throw std::runtime_error("--cir-udp must be host:port");
        const std::string host = o.cir_udp.substr(0, colon);
        const unsigned long port = std::stoul(o.cir_udp.substr(colon + 1));
        if (port == 0 || port > 65535)
            throw std::runtime_error("--cir-udp port out of range");
        cir_udp_sink = std::make_unique<runtime::rx::Ucr5UdpCirSink>(
            host, static_cast<uint16_t>(port));
        std::string sink_err;
        if (!cir_udp_sink->open(sink_err))
            throw std::runtime_error("cannot open --cir-udp: " + sink_err);
        cfg.rx_cir_sink = cir_udp_sink.get();
    }

    // ---- console ---------------------------------------------------------
    std::string acq_info = " acq_mode=" + o.acq_mode;
    if (cfg.acquisition.xcorr) {
        std::ostringstream s;
        s << " acq_xcorr_k_coh=" << o.acq_xcorr_k_coh
          << " acq_xcorr_g_fast=" << o.acq_xcorr_g_fast
          << " acq_xcorr_g_full=" << o.acq_xcorr_g_full
          << " acq_xcorr_hop=" << o.acq_xcorr_hop
          << " acq_xcorr_par_fast=" << o.acq_xcorr_par_fast
          << " acq_xcorr_par=" << o.acq_xcorr_par;
        acq_info += s.str();
    }
    ConsoleReporter report(o.summary, o.print == "packets", o.sic != "off");
    std::string sic_info;
    if (o.sic != "off") {
        std::ostringstream s;
        s << " sic=" << o.sic << " sic_backend=" << o.sic_backend
          << " sic_code=" << o.sic_code << " sic_reps=" << o.sic_reps
          << " sic_sfd=" << o.sic_sfd;
        sic_info = s.str();
    }
    report.info("START mode=" + o.mode + " sync=" + o.sync +
        " par_only=" + o.par_only +
        " channel=" + o.channel + " antenna=" + o.antenna + " cir=" + o.cir +
        " workers=" + std::to_string(o.workers) +
        " summary=" + std::to_string(o.summary) +
        " period_ms=" + std::to_string(o.period_ms) +
        " taps=" + o.taps + " taps_n=" + std::to_string(taps.size()) +
        " print=" + o.print +
        " pre_guard=" + std::to_string(pre_guard) +
        " locked_pre_guard=" + std::to_string(o.locked_pre_guard) +
        " capture=" + std::to_string(lock_cfg.geometry.capture) +
        " post_guard=" + std::to_string(post_guard) +
        " window_capacity=" + std::to_string(lock_cfg.geometry.capacity()) +
        " locked_window_capacity=" +
            std::to_string(o.locked_pre_guard + lock_cfg.geometry.capture +
                           post_guard) +
        " interference=" + std::string(o.interference ? "on" : "off") +
        " fused=" + std::string(o.fused ? "on" : "off") +
        " ondemand=" + std::string(o.ondemand_resolved ? "on" : "off") +
        " acq_span=" + std::to_string(o.acq_span) +
        " acq_step=" + std::to_string(o.acq_step) +
        " acq_persist=" + std::to_string(o.acq_persist) +
        " acq_low=" + std::to_string(o.acq_low) +
        " acq_peak=" + std::to_string(o.acq_peak) +
        acq_info +
        " lock_fcs=" + o.lock_fcs +
        " stop_after_sfd=" + o.stop_after_sfd +
        " autocorr_when_locked=" +
            std::string(o.autocorr_suspend ? "suspend" : "scan") +
        (o.tone_when_locked == "window" ? " tone_when_locked=window" : "") +
        sic_info);

    runtime::rx::ContinuousRxEngine engine(std::move(cfg));
    engine.run(report);

    if (cir_udp_sink)
        cir_udp_sink->close();

    return engine.failed() ? 2 : 0;
}

} // namespace app
} // namespace openuwb
