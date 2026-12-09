/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Pure TX QA for the HRP BPRF modulator against testdata/realtime_demod_golden.
 * End-to-end TX->RX demodulate_burst() loopback cases live in
 * qa_uwb_hrp_mod_rx_loopback.cc so UWB_DEV_SCOPE=tx skips RX demod builds.
 */

#include "hrp_mod_test_helpers.h"

#include <boost/test/unit_test.hpp>

#include <openuwb/phy/hrp/tx/modulator.h>
#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/phy/hrp/rx/demod_config.h>
#include <openuwb/sensing/radar_sfd_core.h>

#include <cmath>
#include <complex>
#include <cstdint>
#include <string>
#include <vector>

// Local spelling for the native complex sample type.

namespace {

using openuwb::hrp_mod_test::golden_dir;
using openuwb::hrp_mod_test::kTestdata;
using openuwb::hrp_mod_test::l2_rel;
using openuwb::hrp_mod_test::load_cf32;
using openuwb::hrp_mod_test::load_i8;
using openuwb::hrp_mod_test::load_template;
using openuwb::hrp_mod_test::load_u8;
using openuwb::hrp::tx::ModConfig;
using openuwb::hrp::tx::ModScratch;
using openuwb::hrp::tx::modulate_waveform;
using openuwb::hrp::tx::packet_samples_998p4;
using openuwb::hrp::tx::PulseShape;
using openuwb::hrp::tx::PulseSpec;

} // namespace

BOOST_AUTO_TEST_SUITE(hrp_mod_core)

BOOST_AUTO_TEST_CASE(test_hrp_mod_packet_length_p1)
{
    BOOST_CHECK_EQUAL(packet_samples_998p4(64, 8, 127), size_t(249280));
}

BOOST_AUTO_TEST_CASE(test_hrp_mod_pulse_shape_spectrum)
{
    auto db_at = [](const PulseSpec& spec, double f_hz) {
        const std::vector<float> taps = openuwb::hrp::tx::make_pulse_taps(spec);
        BOOST_REQUIRE(!taps.empty());
        const double dt = 1.0 / 998.4e6;
        double re = 0.0, im = 0.0, dc = 0.0;
        for (size_t i = 0; i < taps.size(); ++i) {
            const double ph = 2.0 * M_PI * f_hz * static_cast<double>(i) * dt;
            re += taps[i] * std::cos(ph);
            im += taps[i] * std::sin(ph);
            dc += static_cast<double>(taps[i]);
        }
        return 20.0 * std::log10(std::sqrt(re * re + im * im) /
                                 (std::fabs(dc) + 1e-30));
    };

    PulseSpec legacy;
    PulseSpec gauss;
    gauss.shape = PulseShape::Gaussian;
    gauss.gaussian_sigma_ns = 2.5f;
    PulseSpec black;
    black.shape = PulseShape::Blackman;
    black.blackman_bw_mhz = 200.f;

    const double f_nyq_native = 245.76e6;
    const double legacy_db = db_at(legacy, f_nyq_native);
    const double gauss_db = db_at(gauss, f_nyq_native);
    const double black_db = db_at(black, f_nyq_native);
    BOOST_TEST_MESSAGE("spectrum at 245.76 MHz: legacy=" << legacy_db
                       << " dB gaussian=" << gauss_db << " dB blackman="
                       << black_db << " dB");
    BOOST_CHECK_GT(legacy_db, -6.0);
    BOOST_CHECK_LT(gauss_db, legacy_db - 40.0);
    BOOST_CHECK_LT(black_db, legacy_db - 20.0);
}

BOOST_AUTO_TEST_CASE(test_hrp_mod_pulse_shape_packet_lengths)
{
    auto bytes = openuwb::hrp::tx::make_random_psdu(8, 5150u, true);
    ModConfig cfg;
    cfg.sfd_mode = "4z2";
    const size_t base = packet_samples_998p4(64, 8, bytes.size());

    cfg.pulse.shape = PulseShape::Gaussian;
    const size_t want_g = packet_samples_998p4(64, 8, bytes.size(), false,
                                               &cfg.pulse);
    BOOST_CHECK_EQUAL(want_g, base + 47);
    ModScratch scratch;
    scratch.reserve(bytes.size(), want_g);
    std::vector<std::complex<float>> tx(want_g);
    size_t n = 0;
    BOOST_REQUIRE(modulate_waveform(bytes.data(), bytes.size(), cfg, scratch,
                               tx.data(), tx.size(), n));
    BOOST_CHECK_EQUAL(n, want_g);
    float peak = 0.f;
    for (const auto& z : tx)
        peak = std::max(peak, std::fabs(z.real()));
    BOOST_CHECK_GT(peak, 0.79f);

    cfg.pulse.shape = PulseShape::Blackman;
    const size_t want_b = packet_samples_998p4(64, 8, bytes.size(), false,
                                               &cfg.pulse);
    BOOST_CHECK_EQUAL(want_b, base + 127);
    scratch.reserve(bytes.size(), want_b);
    std::vector<std::complex<float>> txb(want_b);
    size_t nb = 0;
    BOOST_REQUIRE(modulate_waveform(bytes.data(), bytes.size(), cfg, scratch,
                               txb.data(), txb.size(), nb));
    BOOST_CHECK_EQUAL(nb, want_b);
}

BOOST_AUTO_TEST_CASE(test_hrp_mod_pulse_spec_rejects_invalid)
{
    PulseSpec bad;
    bad.shape = PulseShape::Gaussian;
    bad.gaussian_sigma_ns = 0.f;
    BOOST_CHECK(openuwb::hrp::tx::make_pulse_taps(bad).empty());
    bad.gaussian_sigma_ns = 2.5f;
    bad.shape = PulseShape::Blackman;
    bad.blackman_bw_mhz = 600.f;
    BOOST_CHECK(openuwb::hrp::tx::make_pulse_taps(bad).empty());

    ModConfig cfg;
    cfg.sfd_mode = "4z2";
    cfg.pulse = bad;
    ModScratch scratch;
    scratch.reserve(2, 4096);
    std::vector<std::complex<float>> tx(4096);
    const uint8_t b[2] = { 1, 2 };
    size_t n = 0;
    BOOST_CHECK(!modulate_waveform(b, 2, cfg, scratch, tx.data(), tx.size(), n));
}

BOOST_AUTO_TEST_CASE(test_hrp_mod_rs_matches_golden)
{
    std::vector<uint8_t> bytes;
    BOOST_REQUIRE(load_u8(golden_dir() + "/stage_payload_bytes.bin", bytes));
    BOOST_REQUIRE_EQUAL(bytes.size(), size_t(127));

    ModScratch scratch;
    scratch.reserve(127, 249280);
    openuwb::hrp::tx::detail::bytes_to_lsb_bits(bytes.data(), bytes.size(),
                                            scratch.psdu_bits);
    BOOST_REQUIRE(openuwb::hrp::tx::detail::rs_encode_stream(
        scratch.psdu_bits.data(), scratch.psdu_bits.size(), scratch.rs_cw));
    std::vector<int8_t> golden;
    BOOST_REQUIRE(load_i8(golden_dir() + "/stage_rs_coded.bin", golden));
    BOOST_REQUIRE_EQUAL(scratch.rs_cw.size(), golden.size());
    BOOST_CHECK_EQUAL_COLLECTIONS(scratch.rs_cw.begin(), scratch.rs_cw.end(),
                                  golden.begin(), golden.end());
}

BOOST_AUTO_TEST_CASE(test_hrp_mod_iq_matches_matlab_window)
{
    std::vector<uint8_t> bytes;
    BOOST_REQUIRE(load_u8(golden_dir() + "/stage_payload_bytes.bin", bytes));
    std::vector<std::complex<float>> window;
    BOOST_REQUIRE(load_cf32(golden_dir() + "/window.cfile", window));
    BOOST_REQUIRE_GE(window.size(), size_t(9984 + 249280));

    ModConfig cfg;
    ModScratch scratch;
    scratch.reserve(127, 249280);
    std::vector<std::complex<float>> tx(249280);
    size_t n = 0;
    BOOST_REQUIRE(modulate_waveform(bytes.data(), bytes.size(), cfg, scratch,
                               tx.data(), tx.size(), n));
    BOOST_REQUIRE_EQUAL(n, size_t(249280));
    const double rel = l2_rel(tx, window.data() + 9984, n);
    BOOST_CHECK_LT(rel, 1e-6);
}

BOOST_AUTO_TEST_CASE(test_hrp_mod_rejects_sts_and_bad_len)
{
    ModConfig cfg;
    cfg.insert_sts = true; // default sfd ieee — not 4z
    ModScratch scratch;
    scratch.reserve(4, 4096);
    std::vector<std::complex<float>> tx(4096);
    size_t n = 0;
    uint8_t b[2] = { 1, 2 };
    BOOST_CHECK(!modulate_waveform(b, 2, cfg, scratch, tx.data(), tx.size(), n));
    cfg.insert_sts = false;
    BOOST_CHECK(!modulate_waveform(b, 128, cfg, scratch, tx.data(), tx.size(), n));
    cfg.sync_repetitions = 16;
    BOOST_CHECK(!modulate_waveform(b, 2, cfg, scratch, tx.data(), tx.size(), n));
}

BOOST_AUTO_TEST_CASE(test_hrp_mod_psdu0_length_and_phr)
{
    ModConfig cfg;
    ModScratch scratch;
    const size_t want = packet_samples_998p4(64, 8, 0);
    scratch.reserve(0, want);
    std::vector<std::complex<float>> tx(want);
    size_t n = 0;
    BOOST_REQUIRE(modulate_waveform(nullptr, 0, cfg, scratch, tx.data(), tx.size(),
                               n));
    BOOST_REQUIRE_EQUAL(n, want);
    // 0-byte packets end on PHR; do not require payload FCS.  SFD must lock.
    auto tmpl = load_template();
    const auto seq = openuwb::hrp::GetSfdSequence("ieee");
    openuwb::sensing::RadarSfdScratch ss;
    BOOST_REQUIRE(openuwb::sensing::prepare_sfd_template(
        seq.data(), seq.size(), tmpl.data(), tmpl.size(), ss));
    openuwb::sensing::RadarSfdResult sr;
    BOOST_REQUIRE(openuwb::sensing::search_sfd(
        tx.data(), tx.size(),
        static_cast<int64_t>(64 * 1016), 64, 0.3f, sr, ss));
    BOOST_CHECK(sr.status == openuwb::sensing::SfdStatus::Ok);
}

BOOST_AUTO_TEST_CASE(test_hrp_mod_4z2_sts_matches_radar_length_and_sfd)
{
    const uint8_t psdu22[] = {
        0x47, 0x26, 0x1D, 0xF6, 0x6F, 0x4C, 0x1B, 0xEF, 0x45, 0xC8, 0xF7,
        0x7C, 0xE7, 0x7B, 0xD7, 0xD8, 0xC4, 0xD1, 0x80, 0xFB, 0x12, 0x21
    };
    ModConfig cfg;
    cfg.sfd_mode = "4z2";
    cfg.insert_sts = true;
    ModScratch scratch;
    scratch.reserve(22, 190912);
    std::vector<std::complex<float>> tx(190912);
    size_t n = 0;
    BOOST_REQUIRE(modulate_waveform(psdu22, 22, cfg, scratch, tx.data(), tx.size(),
                               n));
    BOOST_REQUIRE_EQUAL(n, size_t(190912));

    std::vector<std::complex<float>> golden;
    BOOST_REQUIRE(load_cf32(std::string(kTestdata) + "/uwb_radar/tx_998p4.cf32",
                            golden));
    BOOST_REQUIRE_EQUAL(golden.size(), n);
    const double rel = l2_rel(tx, golden.data(), n);
    BOOST_CHECK_LT(rel, 5e-3);
    double num = 0.0, da = 0.0, db = 0.0;
    for (size_t i = 0; i < n; ++i) {
        num += static_cast<double>(tx[i].real()) * golden[i].real();
        da += static_cast<double>(tx[i].real()) * tx[i].real();
        db += static_cast<double>(golden[i].real()) * golden[i].real();
    }
    BOOST_CHECK_GT(num / (std::sqrt(da * db) + 1e-18), 0.999);

    auto tmpl = load_template();
    const auto seq = openuwb::hrp::GetSfdSequence("4z2");
    openuwb::sensing::RadarSfdScratch ss;
    BOOST_REQUIRE(openuwb::sensing::prepare_sfd_template(
        seq.data(), seq.size(), tmpl.data(), tmpl.size(), ss));
    openuwb::sensing::RadarSfdResult sr;
    BOOST_REQUIRE(openuwb::sensing::search_sfd(
        tx.data(), tx.size(), /*predicted=*/65024, /*margin=*/64,
        0.3f, sr, ss));
    BOOST_CHECK(sr.status == openuwb::sensing::SfdStatus::Ok);
    BOOST_CHECK_EQUAL(sr.sfd_start_sample, int64_t(65024));
}

BOOST_AUTO_TEST_CASE(test_hrp_mod_sync_lengths_ieee_psdu0)
{
    ModConfig cfg;
    ModScratch scratch;
    scratch.reserve(0, openuwb::hrp::tx::kMaxHrpTxSamples);
    std::vector<std::complex<float>> tx(openuwb::hrp::tx::kMaxHrpTxSamples);
    const size_t lens[] = { 32, 128, 256, 512, 1024, 2048 };
    for (size_t reps : lens) {
        cfg.sync_repetitions = reps;
        const size_t want = packet_samples_998p4(reps, 8, 0);
        size_t n = 0;
        BOOST_REQUIRE_MESSAGE(
            modulate_waveform(nullptr, 0, cfg, scratch, tx.data(), tx.size(), n),
            "modulate failed for SYNC " + std::to_string(reps));
        BOOST_CHECK_EQUAL(n, want);
    }
}

BOOST_AUTO_TEST_CASE(test_hrp_mod_prefix_cache_preserves_p1)
{
    std::vector<uint8_t> bytes;
    BOOST_REQUIRE(load_u8(golden_dir() + "/stage_payload_bytes.bin", bytes));
    std::vector<std::complex<float>> window;
    BOOST_REQUIRE(load_cf32(golden_dir() + "/window.cfile", window));
    BOOST_REQUIRE_GE(window.size(), size_t(9984 + 249280));

    ModConfig cfg;
    ModScratch scratch;
    scratch.reserve(127, 249280);
    std::vector<std::complex<float>> tx(249280);
    size_t n = 0;
    BOOST_REQUIRE(modulate_waveform(bytes.data(), bytes.size(), cfg, scratch,
                               tx.data(), tx.size(), n));
    BOOST_REQUIRE_EQUAL(n, size_t(249280));
    BOOST_CHECK_LT(l2_rel(tx, window.data() + 9984, n), 1e-6);

    auto other = openuwb::hrp::tx::make_random_psdu(8, 99u, true);
    const size_t n_other = packet_samples_998p4(64, 8, other.size());
    std::vector<std::complex<float>> tx2(n_other);
    size_t n2 = 0;
    BOOST_REQUIRE(modulate_waveform(other.data(), other.size(), cfg, scratch,
                               tx2.data(), tx2.size(), n2));
    BOOST_REQUIRE_EQUAL(n2, n_other);

    size_t n3 = 0;
    BOOST_REQUIRE(modulate_waveform(bytes.data(), bytes.size(), cfg, scratch,
                               tx.data(), tx.size(), n3));
    BOOST_REQUIRE_EQUAL(n3, size_t(249280));
    BOOST_CHECK_LT(l2_rel(tx, window.data() + 9984, n3), 1e-6);
}

BOOST_AUTO_TEST_CASE(unit_real_impulses_match_complex_modulation)
{
    using namespace openuwb;
    for (const size_t length : {size_t(2), size_t(32), size_t(127)}) {
        openuwb::hrp::tx::ModConfig cfg;
        cfg.code_index=10; cfg.sync_repetitions=64; cfg.sfd_mode="4z2";
        cfg.peak_amplitude=1.f; cfg.pulse.shape=openuwb::hrp::tx::PulseShape::External;
        cfg.pulse.external_n_taps=2; cfg.external_taps={1.f,0.f};
        const auto wire=openuwb::hrp::tx::make_random_psdu(length-2,42,true);
        const size_t cap=300000;
        openuwb::hrp::tx::ModScratch complex_s,real_s;
        complex_s.reserve(127,cap); real_s.reserve(127,cap);
        std::vector<std::complex<float>> expected(cap);
        size_t n=0,n_real=0;
        BOOST_REQUIRE(openuwb::hrp::tx::modulate_waveform(wire.data(),wire.size(),cfg,complex_s,
                                       expected.data(),cap,n));
        const auto* const original_storage=real_s.iq_re.data();
        const size_t original_capacity=real_s.iq_re.capacity();
        BOOST_REQUIRE(openuwb::hrp::tx::modulate_waveform(wire.data(),wire.size(),cfg,
                                                  real_s,
                                                nullptr,cap,n_real,
                                                openuwb::hrp::tx::ImpulseMode::UnitImpulse));
        BOOST_REQUIRE_EQUAL(n_real,n);
        BOOST_CHECK_EQUAL(real_s.iq_re.capacity(),original_capacity);
        // reserve() may have size 0, but pointer/capacity must not change.
        BOOST_CHECK(real_s.iq_re.data()==original_storage);
        for(size_t i=0;i<n;++i) {
            BOOST_REQUIRE_EQUAL(real_s.iq_re[i],expected[i].real());
            BOOST_REQUIRE_EQUAL(expected[i].imag(),0.f);
            BOOST_REQUIRE(real_s.iq_re[i]==0.f || real_s.iq_re[i]==1.f ||
                          real_s.iq_re[i]==-1.f);
        }
        auto invalid=cfg;invalid.peak_amplitude=0.8f;
        n_real=123;
        BOOST_CHECK(!openuwb::hrp::tx::modulate_waveform(wire.data(),wire.size(),invalid,
                                                real_s,
                                                nullptr,cap,n_real,
                                                openuwb::hrp::tx::ImpulseMode::UnitImpulse));
        BOOST_CHECK_EQUAL(n_real,0u);
        invalid=cfg;invalid.external_taps[1]=0.1f;
        BOOST_CHECK(!openuwb::hrp::tx::modulate_waveform(wire.data(),wire.size(),invalid,
                                                real_s,
                                                nullptr,cap,n_real,
                                                openuwb::hrp::tx::ImpulseMode::UnitImpulse));
        BOOST_CHECK(!openuwb::hrp::tx::modulate_waveform(wire.data(),wire.size(),cfg,
                                                real_s,
                                                nullptr,n-1,n_real,
                                                openuwb::hrp::tx::ImpulseMode::UnitImpulse));
    }
}

BOOST_AUTO_TEST_CASE(pulse_list_matches_unit_real_impulses)
{
    using namespace openuwb;
    for (const size_t length : {size_t(2), size_t(32), size_t(127)}) {
        openuwb::hrp::tx::ModConfig cfg;
        cfg.code_index=10; cfg.sync_repetitions=64; cfg.sfd_mode="4z2";
        cfg.peak_amplitude=1.f; cfg.pulse.shape=openuwb::hrp::tx::PulseShape::External;
        cfg.pulse.external_n_taps=2; cfg.external_taps={1.f,0.f};
        const auto wire=openuwb::hrp::tx::make_random_psdu(length-2,123,true);
        const size_t cap=300000;
        openuwb::hrp::tx::ModScratch real_s,list_s;
        real_s.reserve(127,cap); list_s.reserve(127,cap);
        size_t n_real=0;
        BOOST_REQUIRE(openuwb::hrp::tx::modulate_waveform(wire.data(),wire.size(),cfg,
                                                  real_s,
                                                nullptr,cap,n_real,
                                                openuwb::hrp::tx::ImpulseMode::UnitImpulse));
        const auto* const event_storage=list_s.pulse_events.data();
        const size_t event_capacity=list_s.pulse_events.capacity();
        const size_t prefix_event_capacity=list_s.prefix.events.capacity();
        openuwb::hrp::tx::PulseEventList list;
        BOOST_REQUIRE_MESSAGE(openuwb::hrp::tx::encode_pulse_events(wire.data(),wire.size(),
                                                       cfg,list_s,cap,list, openuwb::hrp::tx::ImpulseMode::UnitImpulse),
                              "pulse list modulation failed");
        BOOST_CHECK_EQUAL(list.packet_samples,n_real);
        BOOST_CHECK_EQUAL(list_s.pulse_events.capacity(),event_capacity);
        BOOST_CHECK_EQUAL(list_s.prefix.events.capacity(),prefix_event_capacity);
        BOOST_CHECK(list_s.pulse_events.data()==event_storage);
        // The sparse entry must not materialize either waveform.
        BOOST_CHECK(list_s.iq_re.empty());
        BOOST_CHECK(list_s.prefix.samples.empty());
        BOOST_CHECK_GT(list.count,0u);

        std::vector<float> expanded(list.packet_samples,0.f);
        uint32_t last=0;
        size_t nonzero=0;
        for(size_t i=0;i<list.count;++i) {
            const auto &e=list.events[i];
            BOOST_REQUIRE_LT(size_t(e.sample_offset),expanded.size());
            BOOST_CHECK(e.sign==1||e.sign==-1);
            if(i) BOOST_CHECK_GT(e.sample_offset,last);
            last=e.sample_offset;
            BOOST_REQUIRE_EQUAL(expanded[e.sample_offset],0.f);
            expanded[e.sample_offset]=float(e.sign);
            ++nonzero;
        }
        for(size_t i=0;i<n_real;++i) {
            BOOST_REQUIRE_EQUAL(expanded[i],real_s.iq_re[i]);
        }
        size_t real_nonzero=0;
        for(size_t i=0;i<n_real;++i)
            if(real_s.iq_re[i]!=0.f) ++real_nonzero;
        BOOST_CHECK_EQUAL(nonzero,real_nonzero);
        // Complete packet length is independent of the last event: the tail
        // region after the last impulse remains inside packet_samples.
        BOOST_CHECK_LT(size_t(list.events[list.count-1].sample_offset),
                       list.packet_samples);

        openuwb::hrp::tx::PulseEventList rejected;
        BOOST_CHECK(!openuwb::hrp::tx::encode_pulse_events(wire.data(),wire.size(),cfg,
                                              list_s,n_real-1,rejected, openuwb::hrp::tx::ImpulseMode::UnitImpulse));
        BOOST_CHECK_EQUAL(rejected.count,0u);
        BOOST_CHECK(rejected.events==nullptr);

        openuwb::hrp::tx::ModScratch small;
        small.reserve(127,cap);
        small.pulse_events.clear();
        small.pulse_events.shrink_to_fit();
        small.prefix.events.clear();
        small.prefix.events.shrink_to_fit();
        BOOST_CHECK(!openuwb::hrp::tx::encode_pulse_events(wire.data(),wire.size(),cfg,
                                              small,cap,rejected, openuwb::hrp::tx::ImpulseMode::UnitImpulse));
        BOOST_CHECK_EQUAL(rejected.count,0u);
    }
}

BOOST_AUTO_TEST_CASE(prefix_pulse_list_span_is_sync_plus_sfd)
{
    using namespace openuwb;
    openuwb::hrp::tx::ModConfig cfg;
    cfg.code_index = 9;
    cfg.sync_repetitions = 64;
    cfg.sfd_mode = "4z2";
    cfg.peak_amplitude = 1.f;
    cfg.pulse.shape = openuwb::hrp::tx::PulseShape::External;
    cfg.pulse.external_n_taps = 2;
    cfg.external_taps = { 1.f, 0.f };

    const size_t cap = 300000;
    openuwb::hrp::tx::ModScratch s;
    s.reserve(127, cap);

    // SYNC + SFD span only: the PHR/payload is NOT part of a prefix-only
    // cancellation, and claiming it would make the declared support longer
    // than the window the caller is cancelling in.
    const size_t expected_span =
        64 * openuwb::hrp::kHrpSamplesPerSymbol + 8 * openuwb::hrp::kHrpSamplesPerSymbol;

    openuwb::hrp::tx::PulseEventList prefix;
    BOOST_REQUIRE_MESSAGE(
        openuwb::hrp::tx::encode_prefix_events(cfg, s, cap, prefix),
        "prefix pulse list modulation failed");
    BOOST_CHECK_EQUAL(prefix.packet_samples, expected_span);
    BOOST_CHECK_GT(prefix.count, 0u);
    BOOST_CHECK_LT(size_t(prefix.events[prefix.count - 1].sample_offset),
                   prefix.packet_samples);

    // The prefix events must be exactly the prefix part of the complete
    // packet's unit-impulse event list for the same profile.
    const auto wire = openuwb::hrp::tx::make_random_psdu(32, 77, true);
    openuwb::hrp::tx::ModScratch full_s;
    full_s.reserve(127, cap);
    openuwb::hrp::tx::PulseEventList full;
    BOOST_REQUIRE(openuwb::hrp::tx::encode_pulse_events(wire.data(), wire.size(), cfg,
                                           full_s, cap, full, openuwb::hrp::tx::ImpulseMode::UnitImpulse));
    size_t prefix_events = 0;
    for (size_t i = 0; i < full.count; ++i)
        if (full.events[i].sample_offset < prefix.packet_samples)
            ++prefix_events;
    BOOST_REQUIRE_EQUAL(prefix.count, prefix_events);
    for (size_t i = 0; i < prefix.count; ++i) {
        BOOST_CHECK_EQUAL(prefix.events[i].sample_offset,
                          full.events[i].sample_offset);
        BOOST_CHECK_EQUAL(prefix.events[i].sign, full.events[i].sign);
    }

    // The events must reproduce the materialized prefix waveform exactly.
    openuwb::hrp::tx::ModScratch wave_s;
    wave_s.reserve(127, cap);
    std::vector<std::complex<float>> wave(cap);
    size_t wave_n = 0;
    BOOST_REQUIRE(openuwb::hrp::tx::modulate_prefix_waveform(cfg, wave_s, wave.data(), cap,
                                                wave_n));
    BOOST_REQUIRE_GE(wave_n, prefix.packet_samples);
    std::vector<float> expanded(prefix.packet_samples, 0.f);
    for (size_t i = 0; i < prefix.count; ++i)
        expanded[prefix.events[i].sample_offset] =
            static_cast<float>(prefix.events[i].sign);
    for (size_t i = 0; i < prefix.packet_samples; ++i) {
        BOOST_REQUIRE_EQUAL(wave[i].imag(), 0.f);
        BOOST_REQUIRE_EQUAL(wave[i].real(), expanded[i]);
    }

    // The declared span is a hard capacity contract: one sample short fails,
    // exactly the span succeeds.
    openuwb::hrp::tx::PulseEventList rejected;
    openuwb::hrp::tx::ModScratch short_s;
    short_s.reserve(127, cap);
    BOOST_CHECK(!openuwb::hrp::tx::encode_prefix_events(cfg, short_s,
                                                 expected_span - 1, rejected));
    BOOST_CHECK_EQUAL(rejected.count, 0u);
    BOOST_CHECK(rejected.events == nullptr);
    openuwb::hrp::tx::ModScratch exact_s;
    exact_s.reserve(127, cap);
    BOOST_CHECK(openuwb::hrp::tx::encode_prefix_events(cfg, exact_s, expected_span,
                                                rejected));
    BOOST_CHECK_EQUAL(rejected.packet_samples, expected_span);
}

BOOST_AUTO_TEST_CASE(test_hrp_mod_pn_cache_lifecycle)
{
    const size_t cap = 300000;
    openuwb::hrp::tx::ModScratch scratch;
    scratch.reserve(127, cap);
    BOOST_CHECK(!scratch.pn_valid);
    BOOST_CHECK_EQUAL(scratch.pn_code_index, 0u);
    const size_t initial_spread_cap = scratch.spread.capacity();
    BOOST_CHECK_GE(initial_spread_cap, size_t(11008));

    // Modulate code 10 packet
    openuwb::hrp::tx::ModConfig cfg10;
    cfg10.code_index = 10;
    cfg10.sync_repetitions = 64;
    cfg10.sfd_mode = "4z2";
    cfg10.peak_amplitude = 1.f;
    cfg10.pulse.shape = openuwb::hrp::tx::PulseShape::External;
    cfg10.pulse.external_n_taps = 2;
    cfg10.external_taps = {1.f, 0.f};
    const auto wire1 = openuwb::hrp::tx::make_random_psdu(32, 42, true);
    openuwb::hrp::tx::PulseEventList list1;
    BOOST_REQUIRE(openuwb::hrp::tx::encode_pulse_events(wire1.data(), wire1.size(), cfg10, scratch, cap, list1, openuwb::hrp::tx::ImpulseMode::UnitImpulse));
    BOOST_CHECK(scratch.pn_valid);
    BOOST_CHECK_EQUAL(scratch.pn_code_index, 10u);
    BOOST_CHECK_EQUAL(scratch.spread.capacity(), initial_spread_cap);

    // Verify PHR and payload spreading slices against independent direct fill_bprf_spread
    std::vector<int8_t> ref_phr(1344);
    BOOST_REQUIRE(openuwb::hrp::tx::detail::fill_bprf_spread(ref_phr.data(), 1344, 10, 0));
    BOOST_CHECK_EQUAL(std::memcmp(scratch.spread.data(), ref_phr.data(), 1344), 0);

    const size_t n_pay = 8 * 300;
    std::vector<int8_t> ref_pay(n_pay);
    BOOST_REQUIRE(openuwb::hrp::tx::detail::fill_bprf_spread(ref_pay.data(), n_pay, 10, 1344));
    BOOST_CHECK_EQUAL(std::memcmp(scratch.spread.data() + 1344, ref_pay.data(), n_pay), 0);

    // Modulate second packet with same code 10: must hit cache without re-allocating
    const auto* spread_ptr = scratch.spread.data();
    const auto wire2 = openuwb::hrp::tx::make_random_psdu(64, 43, true);
    openuwb::hrp::tx::PulseEventList list2;
    BOOST_REQUIRE(openuwb::hrp::tx::encode_pulse_events(wire2.data(), wire2.size(), cfg10, scratch, cap, list2, openuwb::hrp::tx::ImpulseMode::UnitImpulse));
    BOOST_CHECK(scratch.pn_valid);
    BOOST_CHECK_EQUAL(scratch.pn_code_index, 10u);
    BOOST_CHECK_EQUAL(scratch.spread.data(), spread_ptr);

    // Change to code 9: must invalidate and re-generate
    openuwb::hrp::tx::ModConfig cfg9 = cfg10;
    cfg9.code_index = 9;
    openuwb::hrp::tx::PulseEventList list3;
    BOOST_REQUIRE(openuwb::hrp::tx::encode_pulse_events(wire1.data(), wire1.size(), cfg9, scratch, cap, list3, openuwb::hrp::tx::ImpulseMode::UnitImpulse));
    BOOST_CHECK(scratch.pn_valid);
    BOOST_CHECK_EQUAL(scratch.pn_code_index, 9u);

    std::vector<int8_t> ref_code9(1344);
    BOOST_REQUIRE(openuwb::hrp::tx::detail::fill_bprf_spread(ref_code9.data(), 1344, 9, 0));
    BOOST_CHECK_EQUAL(std::memcmp(scratch.spread.data(), ref_code9.data(), 1344), 0);

    // Explicit invalidate
    scratch.invalidate_pn();
    BOOST_CHECK(!scratch.pn_valid);
}

BOOST_AUTO_TEST_SUITE_END()
