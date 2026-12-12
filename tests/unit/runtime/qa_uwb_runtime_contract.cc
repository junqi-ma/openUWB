/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Runtime call-contract QA (2026-12-08 app/runtime refactor):
 *   - StopToken / SignalStopGuard semantics and async-signal-safe RAII life;
 *   - resolve_rx_resampler_taps() profile mapping and fail-closed fallback;
 *   - TxEngine owned backends (Fake/FileSink) and no-UHD fail-closed;
 *   - MonostaticRadarEngine Fake backend and the session assembly;
 *   - validate_live_rx_geometry() acquire/locked window bounds.
 */

#include "../../../lib/runtime/rx/acq_snapshot_worker.h"
#include <openuwb/runtime/rx/rx_trace.h>
#include <filesystem>
#include <fstream>
#include <boost/test/unit_test.hpp>

#include <openuwb/phy/hrp/tx/waveform_synthesizer.h>
#include <openuwb/runtime/core/resource_locator.h>
#include <openuwb/runtime/core/stop_token.h>
#include <openuwb/runtime/rx/continuous_rx_engine.h>
#include <openuwb/runtime/sensing/monostatic_radar_engine.h>
#include <openuwb/runtime/sensing/monostatic_radar_session.h>
#include <openuwb/runtime/tx/tx_engine.h>
#include <openuwb/support/sample_rate.h>

#include <unistd.h>

#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

namespace {

using openuwb::runtime::SignalStopGuard;
using openuwb::runtime::StopToken;
using openuwb::runtime::tx::TxBackendKind;
using openuwb::runtime::tx::TxEngine;
using openuwb::runtime::tx::TxEngineConfig;
using openuwb::runtime::tx::TxEngineStats;

openuwb::hrp::tx::SynthConfig make_waveform_config()
{
    openuwb::hrp::tx::SynthConfig wf;
    wf.native_rate_hz = openuwb::support::kNativeRate737p28MHz;
    wf.mod_cfg.code_index = 10;
    wf.mod_cfg.sync_repetitions = 64;
    wf.mod_cfg.sfd_mode = "4z2";
    return wf;
}

std::vector<std::complex<int16_t>>
synthesize_default_wave(openuwb::hrp::tx::SynthConfig& wf)
{
    if (wf.resampler_taps.empty()) {
        const std::string path = openuwb::runtime::resolve_tx_resampler_taps(
            wf.native_rate_hz);
        BOOST_REQUIRE_MESSAGE(!path.empty(), "missing TX resampler taps");
        std::string err;
        BOOST_REQUIRE_MESSAGE(
            openuwb::runtime::load_binary_vector(path, wf.resampler_taps, err),
            err);
    }
    openuwb::hrp::tx::WaveformSynthesizer builder(wf);
    std::string err;
    BOOST_REQUIRE_MESSAGE(builder.prepare(err), err);
    std::vector<std::complex<int16_t>> out;
    BOOST_REQUIRE_MESSAGE(builder.synthesize_default(out, nullptr, &err), err);
    BOOST_REQUIRE(!out.empty());
    return out;
}

TxEngineConfig make_tx_config(TxBackendKind kind, const std::string& sink_file)
{
    TxEngineConfig cfg;
    cfg.backend_kind = kind;
    cfg.sink_file = sink_file;
    cfg.max_pulses = 1;
    cfg.burst.rate_hz = openuwb::support::kNativeRate737p28MHz;
    cfg.burst.timed_mode = true;
    openuwb::radio::UhdTxChannelConfig ch;
    ch.channel = 0;
    ch.center_freq_hz = 6489.6e6;
    ch.gain_db = 0.0;
    cfg.burst.channels.push_back(ch);
    cfg.waveform = make_waveform_config();
    return cfg;
}

openuwb::runtime::sensing::MonostaticRadarConfig make_radar_config()
{
    openuwb::runtime::sensing::MonostaticRadarConfig cfg;
    cfg.native_rate_hz = openuwb::support::kNativeRate737p28MHz;
    cfg.center_freq_hz = 6489.6e6;
    cfg.rx_window_samples = 131072;
    cfg.radar_cfg.code_index = 10;
    cfg.radar_cfg.sync_repetitions = 64;
    cfg.radar_cfg.sfd_mode = "4z2";
    cfg.backend_kind = openuwb::runtime::sensing::RadarBackendKind::Fake;
    cfg.max_pulses = 1;
    cfg.decode_payload = false;
    cfg.dsp_workers = 1;
    cfg.pool_capacity = 4;
    return cfg;
}

} // namespace

// ---------------------------------------------------------------------------
// StopToken / SignalStopGuard
// ---------------------------------------------------------------------------

BOOST_AUTO_TEST_SUITE(runtime_contract)

BOOST_AUTO_TEST_CASE(stop_token_semantics)
{
    StopToken none;
    BOOST_CHECK(!none.stop_requested());

    std::atomic<bool> atomic_flag{ false };
    StopToken from_atomic(&atomic_flag);
    BOOST_CHECK(!from_atomic.stop_requested());
    atomic_flag.store(true, std::memory_order_release);
    BOOST_CHECK(from_atomic.stop_requested());

    volatile std::sig_atomic_t sig_flag = 0;
    StopToken from_sig(&sig_flag);
    BOOST_CHECK(!from_sig.stop_requested());
    sig_flag = 1;
    BOOST_CHECK(from_sig.stop_requested());

    sig_flag = 0;
    std::atomic<bool> combined_flag{ true };
    StopToken combined(&sig_flag, &combined_flag);
    BOOST_CHECK(combined.stop_requested());
    combined_flag.store(false, std::memory_order_release);
    BOOST_CHECK(!combined.stop_requested());
    sig_flag = 1;
    BOOST_CHECK(combined.stop_requested());
}

BOOST_AUTO_TEST_CASE(signal_stop_guard_raii)
{
    {
        SignalStopGuard guard;
        BOOST_CHECK(!guard.triggered());
        BOOST_CHECK(!guard.token().stop_requested());
        BOOST_CHECK_EQUAL(std::raise(SIGINT), 0);
        BOOST_CHECK(guard.triggered());
        BOOST_CHECK(guard.token().stop_requested());
        guard.reset();
        BOOST_CHECK(!guard.triggered());
        BOOST_CHECK(!guard.token().stop_requested());
    }
    // Consecutive guards are explicitly supported: the constructor clears the
    // process flag and the destructor restores the previous handlers.
    {
        SignalStopGuard guard;
        BOOST_CHECK(!guard.triggered());
    }
}

// ---------------------------------------------------------------------------
// resolve_rx_resampler_taps()
// ---------------------------------------------------------------------------

BOOST_AUTO_TEST_CASE(rx_taps_profile_mapping)
{
    const double native = openuwb::support::kNativeRate737p28MHz;

    const std::string eq16 =
        openuwb::runtime::resolve_rx_resampler_taps(
            native, "eq16", std::string(), /*allow_fallback=*/false);
    BOOST_REQUIRE_MESSAGE(!eq16.empty(), "eq16 taps not found");
    BOOST_CHECK(eq16.find("resampler_65_48/taps_realtime_eq16.txt") !=
                std::string::npos);

    const std::string quality =
        openuwb::runtime::resolve_rx_resampler_taps(
            native, "quality", std::string(), false);
    BOOST_REQUIRE_MESSAGE(!quality.empty(), "quality taps not found");
    BOOST_CHECK(quality.find("taps_quality_minorder.txt") != std::string::npos);

    const std::string cg400 =
        openuwb::runtime::resolve_rx_resampler_taps(
            openuwb::support::kNativeRate491p52MHz, "realtime",
            std::string(), false);
    BOOST_REQUIRE_MESSAGE(!cg400.empty(), "65/32 taps not found");
    BOOST_CHECK(cg400.find("resampler_65_32/taps_realtime_minorder.txt") !=
                std::string::npos);

    // Unknown profile: fail-closed returns nothing, legacy fallback still maps
    // onto the historical quality taps instead of building taps_<name>.txt.
    const std::string unknown_closed =
        openuwb::runtime::resolve_rx_resampler_taps(
            native, "not_a_profile", std::string(), false);
    BOOST_CHECK(unknown_closed.empty());

    const std::string unknown_fallback =
        openuwb::runtime::resolve_rx_resampler_taps(
            native, "not_a_profile", std::string(), true);
    BOOST_REQUIRE_MESSAGE(!unknown_fallback.empty(), "fallback taps not found");
    BOOST_CHECK(unknown_fallback.find("taps_quality_minorder.txt") !=
                std::string::npos);

    // Unsupported native sample rates must fail closed instead of silently
    // mapping onto the 737.28 MS/s (65/48) tap directory.
    for (const double bad_rate : { 200.0e6, 998.4e6, 0.0, -1.0 }) {
        const auto tx_res = openuwb::runtime::try_resolve_tx_resampler_taps(
            bad_rate, std::string());
        BOOST_CHECK(!tx_res.has_value());
        BOOST_CHECK(tx_res.error().code ==
                    openuwb::support::ErrorCode::InvalidConfig);
        BOOST_CHECK(openuwb::runtime::resolve_tx_resampler_taps(
                        bad_rate, std::string())
                        .empty());

        const auto rx_res = openuwb::runtime::try_resolve_rx_resampler_taps(
            bad_rate, "eq16", std::string(), /*allow_fallback=*/true);
        BOOST_CHECK(!rx_res.has_value());
        BOOST_CHECK(rx_res.error().code ==
                    openuwb::support::ErrorCode::InvalidConfig);
        BOOST_CHECK(openuwb::runtime::resolve_rx_resampler_taps(
                        bad_rate, "eq16", std::string(), true)
                        .empty());
    }
}

// ---------------------------------------------------------------------------
// TxEngine owned backends
// ---------------------------------------------------------------------------

BOOST_AUTO_TEST_CASE(tx_engine_fake_backend)
{
    TxEngine engine(make_tx_config(TxBackendKind::Fake, std::string()));
    TxEngineStats stats;
    std::string error;
    BOOST_REQUIRE_MESSAGE(engine.run(stats, error), error);
    BOOST_CHECK_GE(stats.pulses_sent, uint64_t{ 1 });
    BOOST_CHECK_GT(stats.total_samples_sent, uint64_t{ 0 });
    BOOST_CHECK_GT(stats.burst_samples, uint64_t{ 0 });
}

BOOST_AUTO_TEST_CASE(tx_engine_file_sink_backend)
{
    const std::string path =
        "qa_runtime_contract_tx_" + std::to_string(::getpid()) + ".sc16";
    std::remove(path.c_str());
    std::remove((path + ".json").c_str());

    TxEngine engine(make_tx_config(TxBackendKind::FileSink, path));
    TxEngineStats stats;
    std::string error;
    BOOST_REQUIRE_MESSAGE(engine.run(stats, error), error);
    BOOST_CHECK_GE(stats.pulses_sent, uint64_t{ 1 });

    std::ifstream f(path, std::ios::binary | std::ios::ate);
    BOOST_REQUIRE_MESSAGE(f.good(), "file sink did not create " + path);
    BOOST_CHECK_GT(static_cast<long long>(f.tellg()), 0LL);
    f.close();
    BOOST_CHECK_EQUAL(std::remove(path.c_str()), 0);
    std::remove((path + ".json").c_str());
}

#ifndef UWB_HAVE_UHD
BOOST_AUTO_TEST_CASE(tx_engine_uhd_backend_fail_closed)
{
    TxEngine engine(make_tx_config(TxBackendKind::Uhd, std::string()));
    TxEngineStats stats;
    std::string error;
    BOOST_CHECK(!engine.run(stats, error));
    BOOST_CHECK(!error.empty());
    BOOST_CHECK(error.find("UHD") != std::string::npos);
}
#endif

// ---------------------------------------------------------------------------
// Monostatic radar Fake backend + session assembly
// ---------------------------------------------------------------------------

BOOST_AUTO_TEST_CASE(monostatic_engine_fake_backend)
{
    openuwb::hrp::tx::SynthConfig wf = make_waveform_config();
    const auto tx_wave = synthesize_default_wave(wf);

    auto cfg = make_radar_config();
    openuwb::runtime::sensing::MonostaticRadarEngine engine(cfg, nullptr);

    openuwb::runtime::sensing::MonostaticRadarStats stats;
    std::string error;
    BOOST_REQUIRE_MESSAGE(engine.run(tx_wave, stats, error), error);
    BOOST_CHECK_EQUAL(stats.bursts_attempted, uint64_t{ 1 });
    BOOST_CHECK_GE(stats.echo_ok, uint64_t{ 1 });
}

BOOST_AUTO_TEST_CASE(monostatic_session_fake_backend)
{
    openuwb::runtime::sensing::MonostaticRadarSessionConfig session;
    session.echo_cfg = make_radar_config();
    session.tx_waveform = make_waveform_config();

    openuwb::runtime::sensing::MonostaticRadarStats stats;
    std::string error;
    BOOST_REQUIRE_MESSAGE(
        openuwb::runtime::sensing::run_monostatic_radar_session(
            session, nullptr, stats, error),
        error);
    BOOST_CHECK_EQUAL(stats.bursts_attempted, uint64_t{ 1 });
    BOOST_CHECK_GE(stats.echo_ok, uint64_t{ 1 });
}

#ifndef UWB_HAVE_UHD
BOOST_AUTO_TEST_CASE(monostatic_session_uhd_fail_closed)
{
    openuwb::runtime::sensing::MonostaticRadarSessionConfig session;
    session.echo_cfg = make_radar_config();
    session.echo_cfg.backend_kind =
        openuwb::runtime::sensing::RadarBackendKind::Uhd;
    session.tx_waveform = make_waveform_config();

    openuwb::runtime::sensing::MonostaticRadarStats stats;
    std::string error;
    BOOST_CHECK(!openuwb::runtime::sensing::run_monostatic_radar_session(
        session, nullptr, stats, error));
    BOOST_CHECK(!error.empty());
    BOOST_CHECK(error.find("UHD") != std::string::npos);
}
#endif

// ---------------------------------------------------------------------------
// validate_live_rx_geometry()
// ---------------------------------------------------------------------------

BOOST_AUTO_TEST_CASE(live_rx_geometry_bounds)
{
    const auto geom = openuwb::runtime::rx::validate_live_rx_geometry(
        /*pre_guard=*/36864, /*locked_pre_guard=*/8192,
        /*post_guard=*/8192, /*window_capacity=*/450000,
        /*locked_roi=*/256, /*resampler_taps=*/1039);
    BOOST_CHECK_GT(geom.native_span, size_t{ 0 });
    BOOST_CHECK_GT(geom.locked_roi_native, size_t{ 0 });
    BOOST_CHECK_EQUAL(geom.resampler_delay_native, 8u);
    BOOST_CHECK_EQUAL(geom.locked_pre_guard_min, 1221u);
    openuwb::runtime::rx::ContinuousRxConfig cfg;
    cfg.resampler_taps.resize(1039);
    BOOST_CHECK_EQUAL(cfg.predict_work_sample(48), 76);
    cfg.resampler_taps.resize(71);
    cfg.resampler_stage2_taps.resize(5615);
    BOOST_CHECK_EQUAL(cfg.predict_work_sample(62500),
                      std::llround((50000.0 + 35.0 / 5) * 624 / 625 + 2807.0 / 625));
    BOOST_CHECK_LT(geom.locked_pre_guard_min, size_t{ 8192 });

    BOOST_CHECK_THROW(
        openuwb::runtime::rx::validate_live_rx_geometry(
            36864, /*locked_pre_guard=*/256, 8192, 450000, 256, 1039),
        std::runtime_error);
    BOOST_CHECK_THROW(
        openuwb::runtime::rx::validate_live_rx_geometry(
            /*pre_guard=*/400000, 8192, 8192, 450000, 256, 1039),
        std::runtime_error);
    BOOST_CHECK_THROW(
        openuwb::runtime::rx::validate_live_rx_geometry(
            36864, 8192, /*post_guard=*/400000, 450000, 256, 1039),
        std::runtime_error);

    // Parameterized frame/rate geometry: 1024-SYNC + 64-SFD requires a larger
    // native span than 256-SYNC + 8-SFD and must fail a 450k window buffer.
    const auto geom_long = openuwb::runtime::rx::try_validate_live_rx_geometry(
        36864, 8192, 8192, /*window_capacity=*/1200000, 256, 1039,
        /*sync_repetitions=*/1024, /*sfd_symbols=*/64,
        /*max_psdu_bytes=*/127, /*native_sample_rate_hz=*/737.28e6);
    BOOST_REQUIRE(static_cast<bool>(geom_long));
    BOOST_CHECK_GT(geom_long.value().native_span, geom.native_span);

    const auto too_small_for_long =
        openuwb::runtime::rx::try_validate_live_rx_geometry(
            36864, 8192, 8192, /*window_capacity=*/450000, 256, 1039,
            1024, 64, 127, 737.28e6);
    BOOST_CHECK(!too_small_for_long);
    BOOST_CHECK_EQUAL(static_cast<int>(too_small_for_long.error().code),
                      static_cast<int>(openuwb::support::ErrorCode::InvalidArgument));

    const auto bad_rate = openuwb::runtime::rx::try_validate_live_rx_geometry(
        36864, 8192, 8192, 450000, 256, 1039, 256, 8, 127, 0.0);
    BOOST_CHECK(!bad_rate);
    BOOST_CHECK_EQUAL(static_cast<int>(bad_rate.error().code),
                      static_cast<int>(openuwb::support::ErrorCode::InvalidArgument));

    const auto bad_sync = openuwb::runtime::rx::try_validate_live_rx_geometry(
        36864, 8192, 8192, 450000, 256, 1039, 0, 8, 127, 737.28e6);
    BOOST_CHECK(!bad_sync);
    BOOST_CHECK_EQUAL(static_cast<int>(bad_sync.error().code),
                      static_cast<int>(openuwb::support::ErrorCode::InvalidArgument));
}

BOOST_AUTO_TEST_CASE(trace_wrap)
{
    using openuwb::runtime::rx::RxTrace;
    RxTrace disabled(0);
    disabled.push({});
    disabled.dump("");
    RxTrace trace(2);
    for (int i=0; i<3; ++i) trace.push({});
    trace.dump("trace_wrap.csv");
    std::ifstream in("trace_wrap.csv");
    std::string line;
    std::getline(in,line);
    BOOST_CHECK_EQUAL(line,"seq,t_recv_enter_ns,t_recv_exit_ns,t_protect_ns,t_copy_done_ns,t_scan_done_ns,start_sample_abs,gap_samples,ring_margin,post_wait_ns,samples,error_code,backlog,flags,lock_state");
    for (int i=1; i<=2; ++i) {
        std::getline(in,line);
        BOOST_CHECK_EQUAL(std::stoi(line),i);
    }
    BOOST_CHECK(!std::getline(in,line));
    std::filesystem::remove("trace_wrap.csv");
}
BOOST_AUTO_TEST_CASE(snapshot_shutdown)
{
    using openuwb::runtime::rx::AcqSnapshotWorker;
    bool done = false;
    AcqSnapshotWorker normal(64, [&] { done = true; });
    normal.publish();
    normal.stop();
    BOOST_CHECK(done && !normal.busy());
    AcqSnapshotWorker broken(64, [] { throw std::runtime_error("scanner failed"); });
    broken.publish();
    broken.stop();
    BOOST_CHECK_THROW(broken.busy(), std::runtime_error);
}
BOOST_AUTO_TEST_SUITE_END()
