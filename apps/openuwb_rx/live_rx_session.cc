/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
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
#include "../common/app_exit.h"
#include "../common/cli_parse.h"

#include <openuwb/phy/hrp/rx/acq/folded_preamble_acquirer.h>
#include <openuwb/phy/hrp/rx/demod_config.h>
#include <openuwb/runtime/core/resource_locator.h>
#include <openuwb/runtime/core/stop_token.h>
#include <openuwb/runtime/core/timed_rx_plan.h>
#include <openuwb/runtime/rx/continuous_rx_engine.h>
#include <openuwb/runtime/rx/tone_cancel_source.h>
#include <openuwb/sic/sic_unified.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using namespace openuwb;

namespace openuwb {
namespace apps {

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
    runtime::SignalStopGuard signal_guard;

    const double fs = o.native_rate_hz;
    const bool x420_rate = fs == 1250e6;
    const auto scale_native = [fs](size_t count) {
        return size_t(std::llround(double(count) * (fs / default_native_rate_hz)));
    };
    const size_t window = scale_native(450000);
    size_t history_size = 1 << 21;
    while (history_size < scale_native(1 << 21))
        history_size *= 2;

    std::vector<float> taps;
    std::vector<float> stage2_taps;
    if (x420_rate) {
        const auto paths = unwrap_or_throw(runtime::try_resolve_rx_resampler_1250_taps(
            o.taps, o.res_dir));
        taps = load<float>(paths.stage1);
        stage2_taps = load<float>(paths.stage2);
    } else {
        const auto path = runtime::resolve_rx_resampler_taps(
            fs, o.taps, o.res_dir, /*allow_fallback=*/false);
        if (path.empty())
            throw std::runtime_error("RX taps " + o.taps + " not found under " + o.res_dir);
        taps = load<float>(path);
    }
    const std::string tmpl_path = runtime::resolve_resource_file(
        {"reference_preamble_code10_998p4.cf32"}, o.res_dir);
    if (tmpl_path.empty())
        throw std::runtime_error(
            "reference_preamble_code10_998p4.cf32 not found under --res-dir '" +
            o.res_dir + "' (set UWB_RESOURCE_DIR or pass --res-dir)");
    const auto tmpl = load<std::complex<float>>(tmpl_path);

    // ---- PHY-derived target window geometry ------------------------------
    const size_t pre_guard = scale_native(36864);
    const size_t post_guard = o.post_guard;
    const runtime::rx::LiveRxGeometry geo = unwrap_or_throw(
        runtime::rx::try_validate_live_rx_geometry(
            pre_guard, o.locked_pre_guard, post_guard, window,
            o.locked_roi, taps.size(), 256, 8, 127, fs, stage2_taps.size()));
    const size_t locked_roi_native = geo.locked_roi_native;

    // ---- demodulation profiles ------------------------------------------
    openuwb::hrp::rx::DemodConfig acq =
        openuwb::hrp::rx::DemodConfig::Default();
    acq.frame.code_index = 10;
    acq.frame.sync_repetitions = 256;
    acq.cir.repetitions = 246;
    acq.frame.sfd_mode = "4z2";
    acq.cir.soft_chip_mode = o.cir == "full"
        ? openuwb::hrp::rx::CirSoftChipMode::Full
        : openuwb::hrp::rx::CirSoftChipMode::Bypass;
    acq.cir.adaptive_taps = o.adaptive_cir_taps;
    acq.cfo.carrier_freq_hz = o.freq;
    acq.cfo.refit_skip_rad = (o.cfo_refit == "always" || o.cfo_refit == "legacy")
        ? 0.0
        : o.cfo_refit_skip_rad;
    acq.cfo.refit_min_peaks = o.cfo_refit_min_peaks;
    acq.decode.stop_after_sfd = (o.stop_after_sfd == "on");
    acq.decode.stop_after_cir = (o.stop_after_cir == "on");
    acq.timing.search_margin = 131072;
    acq.timing.max_backtrack_symbols = 128;

    openuwb::hrp::rx::DemodConfig locked = acq;
    locked.timing.sync_strategy = openuwb::hrp::rx::SyncStrategy::Locked;
    locked.timing.locked_roi_samples = o.locked_roi;
    locked.timing.search_margin = 0;
    locked.timing.max_backtrack_symbols = 0;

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
    const double native_per_work = x420_rate ? fs / work_fs : 48.0 / 65.0;
    lock_cfg.geometry = hrp::rx::target_window_geometry(
        /*sync_span=*/size_t(std::llround(256.0 * 1016.0 * native_per_work)),
        /*sfd_span=*/size_t(std::llround(8.0 * 1016.0 * native_per_work)),
        /*phr_span=*/size_t(std::llround(21.0 * 512.0 * 2.0 * native_per_work)),
        /*payload_span=*/size_t(std::llround(1208.0 * 64.0 * 2.0 * native_per_work)),
        /*pulse_halo=*/1024, pre_guard, post_guard);
    lock_cfg.window_capacity = window;

    // ---- engine configuration -------------------------------------------
    runtime::rx::ContinuousRxConfig cfg;
    cfg.native_rate_hz = fs;
    cfg.work_rate_hz = work_fs;
    cfg.resampler_taps = std::move(taps);
    cfg.resampler_stage2_taps = std::move(stage2_taps);
    cfg.sync_template = tmpl;
    cfg.replay_file = o.replay;
    cfg.timed_live_uhd = o.timed_live_uhd;
    cfg.timed_acquire_burst_ms = o.timed_acquire_burst_ms;
    cfg.timed_mode = (o.mode == "timed");
    if (o.sync_replay && o.replay.empty())
        throw std::runtime_error("--sync-replay requires --replay");
    cfg.paced_replay = !o.sync_replay;
    cfg.sync_lock_on_unpaced_replay = o.sync_replay;
    cfg.timed_plan.sample_rate = fs;
    cfg.timed_plan.alignment = o.timed_alignment;
    cfg.timed_plan.max_lookahead = o.timed_lookahead;
    cfg.timed_plan.command_lead_s = o.timed_lead_us * 1e-6;
    cfg.timed_t0_s = o.timed_t0_ms * 1e-3;
    cfg.uhd.native_rate = fs;
    cfg.uhd.master_clock_rate_hz = o.master_clock_rate_hz;
    cfg.uhd.transport.recv_frame_size = o.recv_frame_size;
    cfg.uhd.transport.num_recv_frames = o.num_recv_frames;
    std::string transport_error;
    if (!radio::validate_radio_transport_tuning(cfg.uhd.transport, &transport_error))
        throw std::runtime_error(transport_error);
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
    cfg.rx_trace_path = o.rx_trace;
    if (o.ring_lease != "auto" && o.ring_lease != "hold" && o.ring_lease != "early-copy")
        throw std::runtime_error("--ring-lease expects auto, hold or early-copy");
    if (o.ring_lease == "early-copy" || (o.ring_lease == "auto" && x420_rate))
        cfg.ring_lease_policy = runtime::rx::RingLeasePolicy::EarlyCopy;
    if (o.ring_protect_timeout_us > UINT32_MAX)
        throw std::runtime_error("invalid ring protection timeout");
    cfg.ring_protect_timeout_us = o.ring_protect_timeout_us;
    cfg.locked_idle_discard = o.mode == "continuous" && x420_rate && o.autocorr_suspend && !o.tone;
    cfg.async_acquire_snapshot = cfg.locked_idle_discard && !o.sync_replay &&
        (o.acq_snapshot_ms > 0 || (o.replay.empty() && o.acq_snapshot_ms < 0));
    if (o.acq_snapshot_ms > 0) cfg.acquire_snapshot_ms = o.acq_snapshot_ms;
    cfg.worker_side_dc_removal = cfg.locked_idle_discard &&
        cfg.ring_lease_policy == runtime::rx::RingLeasePolicy::EarlyCopy;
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
    cfg.acquisition.xcorr_config.code_index = size_t(lock_cfg.code_index);
    cfg.acquisition.xcorr_config.preamble_reps =
        lock_cfg.preamble_repetitions;
    cfg.acquisition.xcorr_config.k_coh = o.acq_xcorr_k_coh;
    cfg.acquisition.xcorr_config.g_fast = o.acq_xcorr_g_fast;
    cfg.acquisition.xcorr_config.g_full = o.acq_xcorr_g_full;
    cfg.acquisition.xcorr_config.hop_symbols = o.acq_xcorr_hop;
    cfg.acquisition.xcorr_config.par_fast_thr = o.acq_xcorr_par_fast;
    cfg.acquisition.xcorr_config.par_thr = o.acq_xcorr_par;
    cfg.acquisition.scan_suspend_when_locked = o.autocorr_suspend;
    cfg.acquisition.resume_lookback = o.autocorr_resume_lookback;
    cfg.acquisition.interference_enabled = o.interference;
    cfg.duration_s = o.seconds;
    cfg.stop_token = signal_guard.token();
    cfg.report_interference_events = true;
    cfg.catch_worker_exceptions = true;

    // ---- optional SIC stage ---------------------------------------------
    std::shared_ptr<sic::SicReferenceTemplates> sic_templates;
    if (o.sic != "off") {
        sic_templates = std::make_shared<sic::SicReferenceTemplates>();
        std::string tmpl_err;
        if (!sic::build_sic_reference_templates(o.sic_code, o.sic_reps, o.sic_sfd,
                                                *sic_templates, &tmpl_err)) {
            throw std::runtime_error(
                tmpl_err.empty() ? "cannot build SIC interferer SYNC template" : tmpl_err);
        }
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
    }

    // ---- optional CIR UDP export ----------------------------------------
    std::unique_ptr<runtime::rx::Ucr5UdpCirSink> cir_udp_sink;
    if (!o.cir_udp.empty()) {
        const auto colon = o.cir_udp.rfind(':');
        if (colon == std::string::npos || colon == 0 ||
            colon + 1 >= o.cir_udp.size())
            throw std::runtime_error("--cir-udp must be host:port");
        const std::string host = o.cir_udp.substr(0, colon);
        const std::string port_text = o.cir_udp.substr(colon + 1);
        const size_t port = cli_require_size("--cir-udp port", port_text.c_str());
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
    std::ostringstream acq_info;
    acq_info << " acq_mode=folded"
             << " acq_xcorr_k_coh=" << o.acq_xcorr_k_coh
             << " acq_xcorr_g_fast=" << o.acq_xcorr_g_fast
             << " acq_xcorr_g_full=" << o.acq_xcorr_g_full
             << " acq_xcorr_hop=" << o.acq_xcorr_hop
             << " acq_xcorr_par_fast=" << o.acq_xcorr_par_fast
             << " acq_xcorr_par=" << o.acq_xcorr_par;
    ConsoleReporter report(o.summary, o.print == "packets", o.sic != "off", fs);
    std::string sic_info;
    if (o.sic != "off") {
        std::ostringstream s;
        s << " sic=" << o.sic << " sic_backend=" << o.sic_backend
          << " sic_code=" << o.sic_code << " sic_reps=" << o.sic_reps
          << " sic_sfd=" << o.sic_sfd;
        sic_info = s.str();
    }
    report.info("START mode=" + o.mode + " sync=" + o.sync +
        " par_only=off" +
        " channel=" + o.channel + " antenna=" + o.antenna + " cir=" + o.cir +
        " workers=" + std::to_string(o.workers) +
        " summary=" + std::to_string(o.summary) +
        " period_ms=" + std::to_string(o.period_ms) +
        " taps=" + o.taps + " taps_n=" + std::to_string(cfg.resampler_taps.size()) +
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
        acq_info.str() +
        " lock_fcs=" + o.lock_fcs +
        " stop_after_sfd=" + o.stop_after_sfd +
        " autocorr_when_locked=" +
            std::string(o.autocorr_suspend ? "suspend" : "scan") +
        (o.tone_when_locked == "window" ? " tone_when_locked=window" : "") +
        sic_info);

    runtime::rx::ContinuousRxEngine engine(std::move(cfg));
    engine.run(report);
    if (o.rx_diagnostics) {
        const auto& stats = engine.stats();
        std::cerr << "RX_DIAGNOSTICS sfd_ok=" << stats.sfd_ok
                  << " lock_accepted=" << stats.lock_accepted
                  << " fcs_snr_valid=" << report.total_snr_count
                  << " sfd_td_valid=" << report.td_valid
                  << " sfd_cir_fallback=" << report.cir_valid
                  << " sfd_td_windows=" << report.td_windows
                  << " sfd_td_pooled_db=";
        if (report.td_excess > 0.0 && report.td_noise > 0.0)
            std::cerr << 10.0 * std::log10(report.td_excess / report.td_noise);
        else
            std::cerr << "nan";
        std::cerr << '\n';
    }

    if (cir_udp_sink)
        cir_udp_sink->close();

    return engine.failed()
        ? static_cast<int>(AppExitCode::ConfigOrInitError)
        : static_cast<int>(AppExitCode::Ok);
}

} // namespace apps
} // namespace openuwb
