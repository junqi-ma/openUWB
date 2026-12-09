/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <boost/test/unit_test.hpp>

#include <openuwb/radio/fake_tx_burst_sink.h>
#include <openuwb/radio/file_tx_burst_sink.h>
#include <openuwb/runtime/tx/tx_engine.h>
#include <openuwb/phy/hrp/tx/waveform_synthesizer.h>

#include <openuwb/runtime/core/resource_locator.h>

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

using namespace openuwb;

BOOST_AUTO_TEST_SUITE(tx_pipeline)

BOOST_AUTO_TEST_CASE(tx_waveform_builder_737_and_491)
{
    for (double rate : {support::kNativeRate737p28MHz, support::kNativeRate491p52MHz}) {
        openuwb::hrp::tx::SynthConfig wcfg;
        wcfg.native_rate_hz = rate;
        wcfg.mod_cfg.code_index = 10;
        wcfg.mod_cfg.sync_repetitions = 64;
        wcfg.mod_cfg.sfd_mode = "4z2";
        wcfg.psdu = {0x41, 0x88, 0x01, 0xAA, 0xBB};
        wcfg.append_fcs = true;
        std::string err;
        const std::string taps = runtime::resolve_tx_resampler_taps(rate);
        BOOST_REQUIRE_MESSAGE(!taps.empty(), "missing TX resampler taps");
        BOOST_REQUIRE_MESSAGE(runtime::load_binary_vector(
                                  taps, wcfg.resampler_taps, err), err);

        openuwb::hrp::tx::WaveformSynthesizer builder(wcfg);
        BOOST_REQUIRE_MESSAGE(builder.prepare(err), err);

        std::vector<std::complex<int16_t>> sc16;
        dsp::Sc16QuantizeStats st;
        BOOST_REQUIRE_MESSAGE(builder.synthesize_default(sc16, &st, &err), err);
        BOOST_CHECK(!sc16.empty());
        BOOST_CHECK_EQUAL(st.saturated, 0u);
        BOOST_CHECK(!st.has_non_finite);
    }
}

BOOST_AUTO_TEST_CASE(tx_pipeline_fake_backend_timed_and_partial)
{
    openuwb::runtime::tx::TxEngineConfig cfg;
    cfg.waveform.native_rate_hz = support::kNativeRate737p28MHz;
    cfg.waveform.mod_cfg.code_index = 10;
    cfg.waveform.mod_cfg.sync_repetitions = 64;
    cfg.waveform.mod_cfg.sfd_mode = "4z2";
    cfg.waveform.psdu = {0x01, 0x02, 0x03, 0x04};
    cfg.burst.rate_hz = support::kNativeRate737p28MHz;
    cfg.burst.timed_mode = true;
    cfg.burst.max_fragment_size = 32768;
    cfg.burst.channels.push_back(radio::UhdTxChannelConfig{0, "TX/RX0", 40.0, 6489.6e6});
    cfg.scheduler.pri_num = 3686400; // 5 ms @ 737.28 MS/s
    cfg.scheduler.pri_den = 1;
    cfg.scheduler.pre_guard_ticks = 0;
    cfg.max_pulses = 4;
    cfg.arm_delay_s = 0.01;
    cfg.dynamic_seq = true;

    openuwb::radio::FakeTxBurstSink::Config bcfg;
    bcfg.max_io_chunk = 16384; // force partial sends
    bcfg.device_time_start = 1000;
    bcfg.device_time_auto_advance = 3686400;
    openuwb::radio::FakeTxBurstSink backend(bcfg);

    openuwb::runtime::tx::TxEngine pipe(cfg, backend);
    openuwb::runtime::tx::TxEngineStats stats;
    std::string err;
    BOOST_REQUIRE_MESSAGE(pipe.run(stats, err), err);
    BOOST_CHECK_EQUAL(stats.pulses_attempted, 4u);
    BOOST_CHECK_EQUAL(stats.pulses_sent, 4u);
    BOOST_CHECK_EQUAL(stats.pulses_failed, 0u);
    BOOST_CHECK_EQUAL(stats.tx_async.ack, 4u);

    const auto recs = backend.records();
    BOOST_REQUIRE_EQUAL(recs.size(), 4u);
    for (size_t i = 0; i < recs.size(); ++i) {
        BOOST_CHECK_EQUAL(recs[i].schedule_index, i);
        BOOST_CHECK(recs[i].status == radio::BurstStatus::PartialHandled);
        BOOST_CHECK_GT(recs[i].reissues, 0u);
        if (i > 0) {
            BOOST_CHECK_EQUAL(recs[i].tx_ticks - recs[i - 1].tx_ticks, 3686400);
        }
    }
}

BOOST_AUTO_TEST_CASE(file_tx_sink_writes_continuous_sc16)
{
    const std::string path = "qa_tx_sink_test.sc16";
    std::remove(path.c_str());
    std::remove((path + ".json").c_str());

    openuwb::runtime::tx::TxEngineConfig cfg;
    cfg.waveform.native_rate_hz = support::kNativeRate737p28MHz;
    cfg.waveform.mod_cfg.code_index = 10;
    cfg.waveform.mod_cfg.sync_repetitions = 64;
    cfg.waveform.mod_cfg.sfd_mode = "4z2";
    cfg.waveform.psdu = {0xDE, 0xAD, 0xBE, 0xEF};
    cfg.burst.rate_hz = support::kNativeRate737p28MHz;
    cfg.burst.timed_mode = true;
    cfg.burst.channels.push_back(radio::UhdTxChannelConfig{0, "TX/RX0", 40.0, 6489.6e6});
    cfg.scheduler.pri_num = 368640; // 0.5 ms
    cfg.scheduler.pri_den = 1;
    cfg.scheduler.pre_guard_ticks = 0;
    cfg.max_pulses = 2;
    cfg.arm_delay_s = 0.0002;

    openuwb::radio::FileTxBurstSink::Config fcfg;
    fcfg.output_sc16_path = path;
    fcfg.rate_hz = support::kNativeRate737p28MHz;
    fcfg.trailing_zeros_samples = 128;
    openuwb::radio::FileTxBurstSink sink(fcfg);

    openuwb::runtime::tx::TxEngine pipe(cfg, sink);
    openuwb::runtime::tx::TxEngineStats stats;
    std::string err;
    BOOST_REQUIRE_MESSAGE(pipe.run(stats, err), err);
    sink.finalize();
    BOOST_CHECK_EQUAL(stats.pulses_sent, 2u);
    BOOST_CHECK_GT(sink.total_samples_written(), stats.burst_samples * 2);

    std::ifstream ifs(path, std::ios::binary | std::ios::ate);
    BOOST_REQUIRE(static_cast<bool>(ifs));
    BOOST_CHECK_EQUAL(static_cast<uint64_t>(ifs.tellg()),
                      sink.total_samples_written() * 4);

    std::remove(path.c_str());
    std::remove((path + ".json").c_str());
}

BOOST_AUTO_TEST_SUITE_END()
