/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <boost/test/unit_test.hpp>

#include <openuwb/phy/hrp/common/cir_record.h>
#include <openuwb/phy/hrp/common/sync_cir_core.h>
#include <openuwb/phy/hrp/rx/demodulator.h>
#include <openuwb/phy/hrp/tx/modulator.h>
#include <openuwb/sensing/radar_cir_estimator.h>

#include <cmath>
#include <complex>
#include <vector>

using namespace openuwb;

BOOST_AUTO_TEST_SUITE(sync_cir_core)

BOOST_AUTO_TEST_CASE(shared_sync_cir_matches_radar_cir_and_preserves_phase)
{
    const size_t code_idx = 9;
    const int8_t* hrp_code = openuwb::hrp::GetPreambleCode(code_idx);
    const size_t hrp_code_len = openuwb::hrp::kHrpIpatovLength;

    openuwb::hrp::tx::ModConfig mod_cfg;
    mod_cfg.code_index = code_idx;
    mod_cfg.sync_repetitions = 64;
    mod_cfg.sfd_mode = "4z2";
    openuwb::hrp::tx::ModScratch mod_scratch;
    mod_scratch.reserve(16, 128 * 1024);

    std::vector<std::complex<float>> tx(128 * 1024);
    size_t tx_n = 0;
    const uint8_t psdu[] = {0x11, 0x22, 0x33, 0x44};
    BOOST_REQUIRE(openuwb::hrp::tx::modulate_waveform(
        psdu, sizeof(psdu), mod_cfg, mod_scratch, tx.data(), tx.size(), tx_n));

    const size_t delay = 40;
    const float phase_rad = 0.65f;
    const std::complex<float> rot(std::cos(phase_rad), std::sin(phase_rad));
    std::vector<std::complex<float>> rx(delay + tx_n + 256, {0.0f, 0.0f});
    for (size_t i = 0; i < tx_n; ++i)
        rx[delay + i] = tx[i] * rot;

    const size_t pre = 16;
    const size_t post = 100;
    const size_t tap_count = pre + post;

    // 1. Shared kernel
    cir::PreparedSyncCode code;
    BOOST_REQUIRE(cir::prepare_sync_cir_code(hrp_code, hrp_code_len, code));
    cir::SyncCirScratch sync_scratch;
    sync_scratch.reserve(code.sampled_code.size(), tap_count);
    cir::SyncCirRequest req;
    req.cir_axis_origin = 0; // axis at 0 -> peak should appear at pre + delay
    req.total_repetitions = 64;
    req.skip_initial = 10;
    req.max_repetitions = 54;
    req.pre = pre;
    req.post = post;
    cir::SyncCirOutput sync_out;
    BOOST_REQUIRE(cir::estimate_sync_cir(
        rx.data(), rx.size(), req, code, sync_scratch, sync_out));
    BOOST_CHECK(sync_out.status == cir::CirStatus::Ok);
    BOOST_CHECK_EQUAL(sync_out.tap_count, tap_count);

    // 2. Radar estimator
    sensing::RadarCirScratch radar_scratch;
    BOOST_REQUIRE(sensing::prepare_radar_cir_code(
        hrp_code, hrp_code_len, pre, post, radar_scratch));
    sensing::RadarCirEstimate radar_est;
    BOOST_REQUIRE(sensing::estimate_radar_cir(
        rx.data(), rx.size(), 0, openuwb::hrp::kHrpSamplesPerSymbol,
        pre, post, 10, 54, 64, radar_est, radar_scratch));
    BOOST_CHECK(radar_est.status == sensing::CirStatus::Ok);
    BOOST_CHECK_EQUAL(sync_out.peak_tap, radar_est.peak_tap);
    BOOST_CHECK_EQUAL(sync_out.valid_repetitions, radar_est.valid_repetitions);

    for (size_t i = 0; i < tap_count; ++i) {
        BOOST_CHECK_CLOSE(sync_scratch.raw_taps[i].real(),
                          radar_scratch.raw_taps[i].real(), 1e-5);
        BOOST_CHECK_CLOSE(sync_scratch.raw_taps[i].imag(),
                          radar_scratch.raw_taps[i].imag(), 1e-5);
        BOOST_CHECK_CLOSE(sync_scratch.norm_taps[i].real(),
                          radar_scratch.norm_taps[i].real(), 1e-5);
        BOOST_CHECK_CLOSE(sync_scratch.norm_taps[i].imag(),
                          radar_scratch.norm_taps[i].imag(), 1e-5);
    }

    // Complex phase preservation check at peak tap
    const auto rec = sync_out.to_cir_record(sync_scratch, cir::CirSourceMode::MonostaticRadar, 7);
    BOOST_REQUIRE(rec.raw_taps != nullptr);
    BOOST_REQUIRE(rec.norm_taps != nullptr);
    const std::complex<float> pk = rec.raw_taps[rec.peak_tap];
    BOOST_CHECK_SMALL(std::arg(pk) - phase_rad, 0.05f);

    // Zero-allocation check on warm call
    const auto cap_avg = sync_scratch.avg.capacity();
    const auto cap_raw = sync_scratch.raw_taps.capacity();
    const auto cap_norm = sync_scratch.norm_taps.capacity();
    BOOST_REQUIRE(cir::estimate_sync_cir(
        rx.data(), rx.size(), req, code, sync_scratch, sync_out));
    BOOST_CHECK_EQUAL(sync_scratch.avg.capacity(), cap_avg);
    BOOST_CHECK_EQUAL(sync_scratch.raw_taps.capacity(), cap_raw);
    BOOST_CHECK_EQUAL(sync_scratch.norm_taps.capacity(), cap_norm);
}

#ifdef UWB_TEST_WITH_RX_DEMOD
BOOST_AUTO_TEST_CASE(rx_demod_exposes_complex_cir_record)
{
    openuwb::hrp::tx::ModConfig mod_cfg;
    mod_cfg.code_index = 10;
    mod_cfg.sync_repetitions = 64;
    mod_cfg.sfd_mode = "4z2";
    openuwb::hrp::tx::ModScratch mod_scratch;
    mod_scratch.reserve(32, 256 * 1024);

    std::vector<uint8_t> psdu = {0x41, 0x88, 0x01, 0xCA, 0xFE, 0xBA, 0xBE};
    openuwb::hrp::tx::append_ieee_fcs(psdu);

    std::vector<std::complex<float>> tx(256 * 1024);
    size_t tx_n = 0;
    BOOST_REQUIRE(openuwb::hrp::tx::modulate_waveform(
        psdu.data(), psdu.size(), mod_cfg, mod_scratch, tx.data(), tx.size(), tx_n));

    const size_t lead = 2048;
    std::vector<std::complex<float>> rx(lead + tx_n + 2048, {0.0f, 0.0f});
    for (size_t i = 0; i < tx_n; ++i)
        rx[lead + i] = tx[i];

    openuwb::hrp::rx::DemodConfig prof;
    prof.frame.code_index = 10;
    prof.frame.sync_repetitions = 64;
    prof.cir.repetitions = 54;
    prof.frame.sfd_mode = "4z2";
    prof.cir.soft_chip_mode = openuwb::hrp::rx::CirSoftChipMode::Full;

    openuwb::hrp::rx::DemodScratch demod_scratch;
    demod_scratch.reserve(rx.size());
    std::vector<std::complex<float>> tmpl(
        tx.begin(), tx.begin() + openuwb::hrp::kHrpSamplesPerSymbol);
    const auto res = openuwb::hrp::rx::demodulate_burst(
        rx.data(), rx.size(), prof, 42, static_cast<int64_t>(lead), 0,
        tmpl, demod_scratch);
    BOOST_REQUIRE(res.cir.ok);
    BOOST_CHECK_EQUAL(res.cir.cir_raw_taps.size(),
                      prof.cir.pre_samples + prof.cir.post_samples);
    BOOST_CHECK_EQUAL(res.cir.cir_norm_taps.size(), res.cir.cir_raw_taps.size());
    BOOST_CHECK_GT(res.cir.raw_l2_norm, 0.0f);

    const auto rx_rec = openuwb::hrp::rx::make_rx_cir_record(res, 42, 6489.6e6, 12345);
    BOOST_CHECK(rx_rec.status == cir::CirStatus::Ok);
    BOOST_CHECK(rx_rec.source_mode == cir::CirSourceMode::CommRx);
    BOOST_CHECK_EQUAL(rx_rec.seq_id, 42u);
    BOOST_CHECK_EQUAL(rx_rec.tap_count, res.cir.cir_raw_taps.size());
    BOOST_CHECK(rx_rec.raw_taps == res.cir.cir_raw_taps.data());
    BOOST_CHECK(rx_rec.norm_taps == res.cir.cir_norm_taps.data());
}

BOOST_AUTO_TEST_CASE(rx_demod_cfo_locked_zero_and_cfo_folded_sync_cir)
{
    openuwb::hrp::tx::ModConfig mod_cfg;
    mod_cfg.code_index = 9;
    mod_cfg.sync_repetitions = 64;
    mod_cfg.sfd_mode = "4z2";
    openuwb::hrp::tx::ModScratch mod_scratch;
    mod_scratch.reserve(32, 256 * 1024);

    std::vector<uint8_t> psdu = {0x11, 0x22, 0x33, 0x44};
    openuwb::hrp::tx::append_ieee_fcs(psdu);

    std::vector<std::complex<float>> tx(256 * 1024);
    size_t tx_n = 0;
    BOOST_REQUIRE(openuwb::hrp::tx::modulate_waveform(
        psdu.data(), psdu.size(), mod_cfg, mod_scratch, tx.data(), tx.size(), tx_n));

    const size_t lead = 2048;
    const float phase_rad = 0.55f;
    const std::complex<float> rot(std::cos(phase_rad), std::sin(phase_rad));
    std::vector<std::complex<float>> rx(lead + tx_n + 2048, {0.0f, 0.0f});
    for (size_t i = 0; i < tx_n; ++i)
        rx[lead + i] = tx[i] * rot;

    openuwb::hrp::rx::DemodConfig prof = openuwb::hrp::rx::DemodConfig::Default();
    prof.frame.code_index = 9;
    prof.frame.sync_repetitions = 64;
    prof.cir.repetitions = 54;
    prof.frame.sfd_mode = "4z2";
    prof.cfo.locked_zero = true;
    prof.timing.sync_strategy = openuwb::hrp::rx::SyncStrategy::Locked;
    prof.timing.sparse = true;
    prof.decode.cmf_path = openuwb::hrp::rx::CmfPathMode::OnDemandPrefix;
    prof.decode.cmf_path = openuwb::hrp::rx::CmfPathMode::FusedPhrAndPayload;

    openuwb::hrp::rx::DemodScratch demod_scratch;
    demod_scratch.reserve(rx.size());
    std::vector<std::complex<float>> tmpl(
        tx.begin(), tx.begin() + openuwb::hrp::kHrpSamplesPerSymbol);
    const auto res = openuwb::hrp::rx::demodulate_burst(
        rx.data(), rx.size(), prof, 99, static_cast<int64_t>(lead), 0,
        tmpl, demod_scratch);

    BOOST_REQUIRE(res.status == openuwb::hrp::rx::DemodStatus::Success);
    BOOST_CHECK(res.payload.fcs_pass);
    BOOST_CHECK_EQUAL(res.cfo.cfo_hz, 0.0);
    BOOST_REQUIRE(res.cir.ok);
    BOOST_REQUIRE(!res.cir.cir_raw_taps.empty());
    const float pk_phase = std::arg(res.cir.cir_raw_taps[res.cir.peak_tap]);
    BOOST_CHECK_SMALL(pk_phase - phase_rad, 0.08f);

    // Non-zero CFO folding in estimate_sync_cir() + raw amplitude consistency
    const double cfo_hz = 5000.0;
    const double fs = openuwb::hrp::kHrpWorkSampleRateHz;
    constexpr double kTwoPi = 6.283185307179586476925286766559;
    std::vector<std::complex<float>> rx_cfo(rx.size(), {0.0f, 0.0f});
    for (size_t i = 0; i < rx.size(); ++i) {
        const double ph = kTwoPi * cfo_hz * static_cast<double>(i) / fs;
        rx_cfo[i] = rx[i] * std::complex<float>(
            static_cast<float>(std::cos(ph)), static_cast<float>(std::sin(ph)));
    }

    const int8_t* hrp_code = openuwb::hrp::GetPreambleCode(9);
    cir::PreparedSyncCode code;
    BOOST_REQUIRE(cir::prepare_sync_cir_code(hrp_code, openuwb::hrp::kHrpIpatovLength, code));
    cir::SyncCirScratch sc_scratch;
    sc_scratch.reserve(code.sampled_code.size(), 116);

    cir::SyncCirRequest req;
    req.cir_axis_origin = static_cast<int64_t>(lead);
    req.total_repetitions = 64;
    req.skip_initial = 10;
    req.max_repetitions = 54;
    req.pre = 16;
    req.post = 100;
    req.cfo_hz = cfo_hz;
    req.sample_rate_hz = fs;

    cir::SyncCirOutput sc_cfo;
    BOOST_REQUIRE(cir::estimate_sync_cir(
        rx_cfo.data(), rx_cfo.size(), req, code, sc_scratch, sc_cfo));
    BOOST_CHECK(sc_cfo.status == cir::CirStatus::Ok);
    BOOST_CHECK_SMALL(
        std::arg(sc_scratch.raw_taps[sc_cfo.peak_tap]) - phase_rad, 0.05f);

    req.cfo_hz = 0.0;
    cir::SyncCirOutput sc_zero;
    BOOST_REQUIRE(cir::estimate_sync_cir(
        rx.data(), rx.size(), req, code, sc_scratch, sc_zero));
    BOOST_CHECK_EQUAL(sc_cfo.peak_tap, sc_zero.peak_tap);
    BOOST_CHECK_CLOSE(sc_cfo.raw_l2_norm, sc_zero.raw_l2_norm, 1e-2);
}
#endif

BOOST_AUTO_TEST_SUITE_END()
