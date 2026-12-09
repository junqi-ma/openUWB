/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <boost/test/unit_test.hpp>

#include <openuwb/radio/fake_trx_echo_backend.h>
#include <openuwb/runtime/core/resource_locator.h>
#include <openuwb/runtime/sensing/monostatic_radar_engine.h>
#include <openuwb/runtime/sensing/radar_control.h>
#include <openuwb/phy/hrp/tx/waveform_synthesizer.h>

#include <cmath>
#include <complex>
#include <vector>

using namespace openuwb;

static void attach_tx_taps(openuwb::hrp::tx::SynthConfig& cfg)
{
    std::string err;
    const std::string path = openuwb::runtime::resolve_tx_resampler_taps(
        cfg.native_rate_hz);
    BOOST_REQUIRE_MESSAGE(!path.empty(), "missing TX resampler taps");
    BOOST_REQUIRE_MESSAGE(
        openuwb::runtime::load_binary_vector(path, cfg.resampler_taps, err),
        err);
}

BOOST_AUTO_TEST_SUITE(radar_control)

BOOST_AUTO_TEST_CASE(freq_plan_controller_scan_and_manual)
{
    runtime::sensing::FreqPlanConfig fcfg;
    fcfg.mode = "scan";
    fcfg.nominal_hz = 6489.6e6;
    fcfg.start_hz = 6489.0e6;
    fcfg.stop_hz = 6490.0e6;
    fcfg.step_hz = 0.5e6;
    fcfg.dwell_pulses = 2;
    fcfg.once = true;

    runtime::sensing::FreqPlanController ctrl(fcfg);
    double f = 0.0;
    BOOST_REQUIRE(ctrl.target_for_pulse(0, f));
    BOOST_CHECK_CLOSE(f, 6489.0e6, 1e-6);
    BOOST_REQUIRE(ctrl.target_for_pulse(1, f));
    BOOST_CHECK_CLOSE(f, 6489.0e6, 1e-6);
    BOOST_REQUIRE(ctrl.target_for_pulse(2, f));
    BOOST_CHECK_CLOSE(f, 6489.5e6, 1e-6);
    BOOST_REQUIRE(ctrl.target_for_pulse(4, f));
    BOOST_CHECK_CLOSE(f, 6490.0e6, 1e-6);
    BOOST_CHECK(!ctrl.target_for_pulse(6, f));

    // Manual mode
    runtime::sensing::FreqPlanConfig mcfg;
    mcfg.mode = "manual";
    mcfg.nominal_hz = 6489.6e6;
    runtime::sensing::FreqPlanController mctrl(mcfg);
    std::string err;
    BOOST_REQUIRE(mctrl.push_manual_command("+250000", err));
    BOOST_REQUIRE(mctrl.target_for_pulse(0, f));
    BOOST_CHECK_CLOSE(f, 6489.6e6 + 250000.0, 1e-6);
    BOOST_REQUIRE(mctrl.push_manual_command("q", err));
    BOOST_CHECK(!mctrl.target_for_pulse(1, f));
}

BOOST_AUTO_TEST_CASE(jam_plan_controller_dual_tx_and_peak_align)
{
    openuwb::hrp::tx::SynthConfig wcfg;
    wcfg.native_rate_hz = support::kNativeRate737p28MHz;
    wcfg.mod_cfg.code_index = 9;
    wcfg.mod_cfg.sync_repetitions = 64;
    wcfg.mod_cfg.sfd_mode = "4z2";
    attach_tx_taps(wcfg);
    openuwb::hrp::tx::WaveformSynthesizer builder(wcfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(builder.prepare(err), err);
    std::vector<std::complex<int16_t>> sense_wave, jam_wave;
    BOOST_REQUIRE(builder.synthesize_default(sense_wave, nullptr, &err));
    jam_wave = sense_wave;

    runtime::sensing::JamPlanConfig jcfg;
    jcfg.enable = true;
    jcfg.native_rate_hz = support::kNativeRate737p28MHz;
    jcfg.delay_mode = radio::JamDelayMode::Uniform;
    jcfg.delay_us = 0.0;
    jcfg.delay_random_us = 0.5;
    jcfg.freq_offsets_hz = {0.0, 245.67e3};
    jcfg.dwell_pulses = 1;

    runtime::sensing::JamPlanController jam(jcfg, sense_wave, jam_wave);
    BOOST_REQUIRE_MESSAGE(jam.prepare(err), err);

    radio::FakeTrxEchoBackend::Config bcfg;
    bcfg.device_time_start = 0;
    bcfg.device_time_auto_advance = 3686400;
    radio::FakeTrxEchoBackend backend(bcfg);
    BOOST_REQUIRE(backend.prepare(err));

    std::vector<std::complex<int16_t>> rx_buf(sense_wave.size() + 4096);
    radio::BurstFragment rx_frag{nullptr, reinterpret_cast<int16_t*>(rx_buf.data()), 0,
                                rx_buf.size(), radio::kFlagTimeSpec | radio::kFlagStartOfBurst | radio::kFlagEndOfBurst, 1000};

    for (uint64_t idx = 0; idx < 2; ++idx) {
        runtime::sensing::RadarBurstMeta meta;
        meta.schedule_index = idx;
        meta.center_freq_hz = 6489.6e6;
        radio::TxCommand tx_cmd;
        tx_cmd.schedule_index = idx;
        tx_cmd.tx_ticks = 2000 + static_cast<int64_t>(idx) * 3686400;
        BOOST_REQUIRE_MESSAGE(
            jam.on_burst_boundary(idx, backend, meta, tx_cmd, err), err);
        BOOST_CHECK_EQUAL(tx_cmd.tx_channel_count, 2u);
        BOOST_CHECK_CLOSE(meta.freq_offset_hz, jcfg.freq_offsets_hz[idx], 1e-6);

        radio::RxCommand rx_cmd{idx, tx_cmd.tx_ticks - 1000, rx_buf.size(), &rx_frag, 1};
        BOOST_CHECK(backend.issue_rx(rx_cmd, err) == radio::BurstStatus::Ok);
        BOOST_CHECK(backend.issue_tx(tx_cmd, err) == radio::BurstStatus::Ok);
        radio::BurstResult bres;
        BOOST_REQUIRE(backend.collect_result(idx, 100, bres));
        BOOST_CHECK_EQUAL(bres.tx_channel_count, 2u);
    }

    // PeakAlign convergence check
    runtime::sensing::PeakAlignConfig pcfg;
    pcfg.enable = true;
    pcfg.target_tap = 16.0;
    pcfg.gain = 0.5;
    pcfg.max_step_native = 10.0;
    runtime::sensing::PeakAlignController align(pcfg, 0.0);
    cir::CirRecord rec;
    rec.status = cir::CirStatus::Ok;
    rec.peak_tap = 20;
    BOOST_REQUIRE(align.emit(rec));
    BOOST_CHECK_GT(align.cal_delay_native(), 0.0);
}

BOOST_AUTO_TEST_CASE(jam_plan_nonzero_delay_exposes_sense_offset)
{
    openuwb::hrp::tx::SynthConfig wcfg;
    wcfg.native_rate_hz = support::kNativeRate737p28MHz;
    wcfg.mod_cfg.code_index = 9;
    wcfg.mod_cfg.sync_repetitions = 64;
    wcfg.mod_cfg.sfd_mode = "4z2";
    attach_tx_taps(wcfg);
    openuwb::hrp::tx::WaveformSynthesizer builder(wcfg);
    std::string err;
    BOOST_REQUIRE_MESSAGE(builder.prepare(err), err);
    std::vector<std::complex<int16_t>> sense_wave, jam_wave;
    BOOST_REQUIRE(builder.synthesize_default(sense_wave, nullptr, &err));
    jam_wave = sense_wave;

    runtime::sensing::JamPlanConfig jcfg;
    jcfg.enable = true;
    jcfg.native_rate_hz = support::kNativeRate737p28MHz;
    jcfg.delay_mode = radio::JamDelayMode::Fixed;
    jcfg.delay_us = -2.0;
    jcfg.delay_random_us = 0.0;

    runtime::sensing::JamPlanController jam(jcfg, sense_wave, jam_wave);
    BOOST_REQUIRE_MESSAGE(jam.prepare(err), err);
    BOOST_CHECK_GT(jam.sense_begin_native(), 0u);
    BOOST_CHECK_GT(jam.phys_tx_len_native(), sense_wave.size());

    radio::FakeTrxEchoBackend::Config bcfg;
    bcfg.device_time_start = 0;
    bcfg.device_time_auto_advance = 3686400;
    radio::FakeTrxEchoBackend backend(bcfg);
    BOOST_REQUIRE(backend.prepare(err));

    runtime::sensing::RadarBurstMeta meta;
    meta.schedule_index = 0;
    meta.center_freq_hz = 6489.6e6;
    radio::TxCommand tx_cmd;
    tx_cmd.schedule_index = 0;
    tx_cmd.tx_ticks = 2000;
    BOOST_REQUIRE_MESSAGE(
        jam.on_burst_boundary(0, backend, meta, tx_cmd, err), err);
    BOOST_CHECK_EQUAL(
        meta.sense_tx_offset_native,
        static_cast<int64_t>(jam.sense_begin_native()));
}

BOOST_AUTO_TEST_CASE(freq_plan_manual_f_prefix_and_scan_grid_cap)
{
    runtime::sensing::FreqPlanConfig mcfg;
    mcfg.mode = "manual";
    mcfg.nominal_hz = 6489.6e6;
    runtime::sensing::FreqPlanController manual(mcfg);
    std::string err;
    BOOST_REQUIRE(manual.push_manual_command("f 6500000000", err));
    double f = 0.0;
    BOOST_REQUIRE(manual.target_for_pulse(0, f));
    BOOST_CHECK_CLOSE(f, 6500000000.0, 1e-6);
    BOOST_CHECK_CLOSE(manual.current_freq_hz(), 6500000000.0, 1e-6);

    runtime::sensing::FreqPlanConfig scfg;
    scfg.mode = "scan";
    scfg.start_hz = 6000.0e6;
    scfg.stop_hz = 7000.0e6;
    scfg.step_hz = 1.0; // naive grid would be 1e9 entries
    scfg.dwell_pulses = 1;
    scfg.once = true;
    runtime::sensing::FreqPlanController scan(scfg);
    BOOST_REQUIRE(scan.target_for_pulse(0, f));
    BOOST_CHECK_CLOSE(f, 6000.0e6, 1e-6);
    BOOST_CHECK(!scan.target_for_pulse(100001, f));
}

BOOST_AUTO_TEST_SUITE_END()
