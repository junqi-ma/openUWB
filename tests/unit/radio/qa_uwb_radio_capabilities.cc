/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Radio capability / multi-rate contract QA (Phase R-B).
 *
 * Covers the UHD-free device capability vocabulary, the arbitrary-positive
 * sample-rate acceptance of the radio layer, and the capability reporting of
 * the fake backends.  No hardware and no UHD is touched.
 */

#include <openuwb/radio/uhd_rx_stream_source.h>
#include <boost/test/unit_test.hpp>
#include "../../../lib/radio/x420_rx_clock.h"

#include <openuwb/radio/file_tx_burst_sink.h>
#include <openuwb/radio/fake_trx_echo_backend.h>
#include <openuwb/radio/fake_tx_burst_sink.h>
#include <openuwb/radio/radio_device_config.h>
#include <openuwb/radio/tx_burst_sink.h>
#include <openuwb/radio/uhd_config.h>

#include <cstdio>
#include <limits>
#include <string>

using namespace openuwb;

BOOST_AUTO_TEST_SUITE(radio_capabilities)

BOOST_AUTO_TEST_CASE(x420_burst_timestamps)
{
    radio::detail::X420RxClock c;
    BOOST_CHECK_EQUAL(c.observe(1000, 0, 65536, true, false), 1000);
    BOOST_CHECK_EQUAL(c.observe(1064, 64, 65536, true, false), 66536);
    BOOST_CHECK_EQUAL(c.observe(1128, 128, 32, true, true), 132072);
    BOOST_CHECK_EQUAL(c.observe(200000, 0, 1984, true, false), 200000);
    BOOST_CHECK_EQUAL(c.observe(200000, 0, 1984, true, false), 201984);
    c.observe(0, 0, 0, false, false);
    BOOST_CHECK_EQUAL(c.observe(200000, 0, 1984, true, true), 200000);
}

BOOST_AUTO_TEST_CASE(x420_preserves_clock_discontinuities)
{
    radio::detail::X420RxClock c;
    c.observe(1000, 0, 1984, true, false);
    BOOST_CHECK_EQUAL(c.observe(999, 0, 1984, true, false), 999);
    c.observe(1000, 0, 1984, true, false);
    BOOST_CHECK_EQUAL(c.observe(5000, 0, 1984, true, false), 5000);
    c.observe(1000, 0, 1984, true, false);
    BOOST_CHECK_EQUAL(c.observe(2984, 0, 1984, true, false), 2984);
    BOOST_CHECK_EQUAL(c.observe(1000, 0, 1984, true, false), 1000);
}

BOOST_AUTO_TEST_CASE(radio_device_model_detection)
{
    BOOST_CHECK(radio::detect_radio_device_model("X410") ==
                radio::RadioDeviceModel::X410);
    BOOST_CHECK(radio::detect_radio_device_model("X420") ==
                radio::RadioDeviceModel::X420);
    BOOST_CHECK_EQUAL(radio::radio_device_model_name(radio::RadioDeviceModel::X420), "x420");
    BOOST_CHECK(radio::detect_radio_device_model("x440") ==
                radio::RadioDeviceModel::X440);
    BOOST_CHECK(radio::detect_radio_device_model("X300") ==
                radio::RadioDeviceModel::X310);
    BOOST_CHECK(radio::detect_radio_device_model("n310") ==
                radio::RadioDeviceModel::N310);
    BOOST_CHECK(radio::detect_radio_device_model("N320") ==
                radio::RadioDeviceModel::N320);
    BOOST_CHECK(radio::detect_radio_device_model("B210") ==
                radio::RadioDeviceModel::B210);
    BOOST_CHECK(radio::detect_radio_device_model("unknown-board") ==
                radio::RadioDeviceModel::Generic);
    BOOST_CHECK(radio::detect_radio_device_model("") ==
                radio::RadioDeviceModel::Generic);
}

BOOST_AUTO_TEST_CASE(radio_samples_per_cycle)
{
    BOOST_CHECK_EQUAL(
        radio::default_rx_samples_per_cycle(radio::RadioDeviceModel::X410),
        8u);
    BOOST_CHECK_EQUAL(radio::default_rx_samples_per_cycle(radio::RadioDeviceModel::X420), 4u);
    for (auto m : {radio::RadioDeviceModel::X440,
                   radio::RadioDeviceModel::X310,
                   radio::RadioDeviceModel::N310,
                   radio::RadioDeviceModel::N320,
                   radio::RadioDeviceModel::B210,
                   radio::RadioDeviceModel::Generic}) {
        BOOST_CHECK_EQUAL(radio::default_rx_samples_per_cycle(m), 1u);
    }
}

BOOST_AUTO_TEST_CASE(radio_transport_tuning_validation)
{
    radio::RadioTransportTuning ok;
    std::string err;
    BOOST_CHECK(radio::validate_radio_transport_tuning(ok, &err));
    BOOST_CHECK(err.empty());

    ok.spp = 1024;
    ok.recv_frame_size = 8000;
    ok.send_frame_size = 8192;
    ok.num_recv_frames = 32;
    ok.num_send_frames = 32;
    BOOST_CHECK(radio::validate_radio_transport_tuning(ok, &err));

    radio::RadioTransportTuning bad;
    bad.spp = radio::kRadioMaxSpp + 1;
    BOOST_CHECK(!radio::validate_radio_transport_tuning(bad, &err));
    BOOST_CHECK(!err.empty());

    bad = radio::RadioTransportTuning{};
    bad.recv_frame_size = radio::kRadioMaxFrameSize + 1;
    BOOST_CHECK(!radio::validate_radio_transport_tuning(bad, &err));
}

BOOST_AUTO_TEST_CASE(tx_burst_config_accepts_arbitrary_positive_rate)
{
    for (double rate : {245.76e6, 122.88e6, 200.0e6, 100.0e6, 61.44e6,
                        30.72e6}) {
        radio::TxBurstConfig cfg;
        cfg.rate_hz = rate;
        cfg.channels.push_back(radio::UhdTxChannelConfig{0, "", -1.0, 0.0});
        std::string err;
        BOOST_CHECK_MESSAGE(radio::validate_tx_burst_config(cfg, &err),
                            "rate " << rate << " rejected: " << err);
    }

    radio::TxBurstConfig bad;
    bad.channels.push_back(radio::UhdTxChannelConfig{0, "", -1.0, 0.0});
    bad.rate_hz = 0.0;
    std::string err;
    BOOST_CHECK(!radio::validate_tx_burst_config(bad, &err));
    bad.rate_hz = -1.0;
    BOOST_CHECK(!radio::validate_tx_burst_config(bad, &err));
    bad.rate_hz = std::numeric_limits<double>::infinity();
    BOOST_CHECK(!radio::validate_tx_burst_config(bad, &err));
}

BOOST_AUTO_TEST_CASE(tx_burst_config_device_options)
{
    radio::TxBurstConfig cfg;
    cfg.channels.push_back(radio::UhdTxChannelConfig{0, "", -1.0, 0.0});
    cfg.master_clock_rate_hz = 245.76e6;
    cfg.device_model = radio::RadioDeviceModel::X410;
    cfg.transport.spp = 2048;
    std::string err;
    BOOST_CHECK(radio::validate_tx_burst_config(cfg, &err));

    cfg.master_clock_rate_hz = -1.0;
    BOOST_CHECK(!radio::validate_tx_burst_config(cfg, &err));

    cfg.master_clock_rate_hz = 0.0;
    cfg.transport.spp = radio::kRadioMaxSpp + 1;
    BOOST_CHECK(!radio::validate_tx_burst_config(cfg, &err));
}

BOOST_AUTO_TEST_CASE(uhd_backend_config_accepts_arbitrary_positive_rate)
{
    for (double rate : {245.76e6, 122.88e6, 200.0e6, 998.4e6}) {
        radio::UhdBurstBackendConfig cfg;
        cfg.sample_rate_hz = rate;
        std::string err;
        BOOST_CHECK_MESSAGE(radio::validate_uhd_burst_backend_config(cfg, &err),
                            "rate " << rate << " rejected: " << err);
    }

    radio::UhdBurstBackendConfig bad;
    bad.sample_rate_hz = 0.0;
    std::string err;
    BOOST_CHECK(!radio::validate_uhd_burst_backend_config(bad, &err));
    bad.sample_rate_hz = std::numeric_limits<double>::infinity();
    BOOST_CHECK(!radio::validate_uhd_burst_backend_config(bad, &err));

    radio::UhdBurstBackendConfig mcr;
    mcr.master_clock_rate_hz = -1.0;
    BOOST_CHECK(!radio::validate_uhd_burst_backend_config(mcr, &err));
    mcr.master_clock_rate_hz = 0.0;
    mcr.transport.num_send_frames = radio::kRadioMaxFrames + 1;
    BOOST_CHECK(!radio::validate_uhd_burst_backend_config(mcr, &err));
}

BOOST_AUTO_TEST_CASE(file_tx_burst_sink_accepts_non_native_rate)
{
    radio::FileTxBurstSink::Config cfg;
    cfg.output_sc16_path = "qa_uwb_radio_capabilities_tmp.sc16";
    cfg.rate_hz = 200.0e6; // not 737.28 / 491.52
    cfg.trailing_zeros_samples = 0;
    cfg.write_metadata_json = false;

    radio::FileTxBurstSink sink(cfg);
    std::string err;
    BOOST_CHECK_MESSAGE(sink.prepare(err), err);
    sink.finalize();
    std::remove(cfg.output_sc16_path.c_str());

    radio::FileTxBurstSink::Config bad = cfg;
    bad.rate_hz = 0.0;
    radio::FileTxBurstSink sink2(bad);
    BOOST_CHECK(!sink2.prepare(err));
}

BOOST_AUTO_TEST_CASE(fake_backends_report_capabilities)
{
    radio::FakeTrxEchoBackend::Config fcfg;
    fcfg.device_model = radio::RadioDeviceModel::X410;
    fcfg.sample_rate_hz = 245.76e6;
    fcfg.master_clock_rate_hz = 245.76e6;
    radio::FakeTrxEchoBackend echo(fcfg);
    auto ecaps = echo.capabilities();
    BOOST_CHECK(ecaps.model == radio::RadioDeviceModel::X410);
    BOOST_CHECK_EQUAL(ecaps.rx_samples_per_cycle, 8u);
    BOOST_CHECK_EQUAL(ecaps.actual_rx_rate_hz, 245.76e6);
    BOOST_CHECK_EQUAL(ecaps.actual_tx_rate_hz, 245.76e6);
    BOOST_CHECK_EQUAL(ecaps.master_clock_rate_hz, 245.76e6);

    radio::FakeTxBurstSink::Config tcfg;
    tcfg.device_model = radio::RadioDeviceModel::X310;
    tcfg.sample_rate_hz = 200.0e6;
    tcfg.master_clock_rate_hz = 200.0e6;
    radio::FakeTxBurstSink sink(tcfg);
    auto tcaps = sink.capabilities();
    BOOST_CHECK(tcaps.model == radio::RadioDeviceModel::X310);
    BOOST_CHECK_EQUAL(tcaps.rx_samples_per_cycle, 1u);
    BOOST_CHECK_EQUAL(tcaps.actual_tx_rate_hz, 200.0e6);
    BOOST_CHECK_EQUAL(tcaps.master_clock_rate_hz, 200.0e6);
}

BOOST_AUTO_TEST_CASE(hardware_clock)
{
    radio::UhdSampleClockTracker clock;
    radio::StreamReadMeta m;
    std::string err;
    BOOST_REQUIRE(clock.update(4,true,100,false,false,false,m,&err));
    BOOST_REQUIRE(clock.update(4,true,104,false,false,false,m,&err));
    BOOST_CHECK(!m.is_gap);
    BOOST_REQUIRE(clock.update(0,false,0,true,true,false,m,&err));
    BOOST_CHECK(m.out_of_sequence && !m.overflow);
    BOOST_REQUIRE(clock.update(4,true,112,true,false,false,m,&err));
    BOOST_CHECK(m.overflow && m.is_gap && m.gap_samples == 4 && m.start_sample_abs == 12);
    BOOST_REQUIRE(clock.update(4,false,0,false,false,false,m,&err));
    BOOST_CHECK_EQUAL(m.start_sample_abs,16);
    BOOST_CHECK(!clock.update(4,true,119,false,false,false,m,&err));
    BOOST_CHECK(!err.empty());
}
BOOST_AUTO_TEST_SUITE_END()
