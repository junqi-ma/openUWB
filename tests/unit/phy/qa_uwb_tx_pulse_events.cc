/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * QA for openuwb::hrp::tx::encode_pulse_events(): the full-TX sparse pulse-event path.
 *
 * encode_pulse_events() returns the BPRF chip sequence as +/-1 unit
 * impulses on the 998.4 MS/s work grid.  The synthesizer convolves them with
 * the active pulse taps, so the event list itself must be independent of the
 * pulse shape and of peak_amplitude.  These tests reconstruct that shaped
 * waveform and compare it against openuwb::hrp::tx::modulate_waveform() (which applies the
 * pulse shape and normalizes to cfg.peak_amplitude).
 */

#include <openuwb/phy/hrp/tx/modulator.h>

#include <boost/test/unit_test.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace {


struct PulseChoice {
    const char* name = "legacy";
    openuwb::hrp::tx::PulseSpec spec;
    std::vector<float> external_taps;
};

std::vector<PulseChoice> pulse_choices()
{
    std::vector<PulseChoice> out;
    {
        PulseChoice p;
        p.name = "legacy";
        out.push_back(p);
    }
    {
        PulseChoice p;
        p.name = "gaussian";
        p.spec.shape = openuwb::hrp::tx::PulseShape::Gaussian;
        p.spec.gaussian_sigma_ns = 2.5f;
        out.push_back(p);
    }
    {
        PulseChoice p;
        p.name = "blackman";
        p.spec.shape = openuwb::hrp::tx::PulseShape::Blackman;
        p.spec.blackman_bw_mhz = 200.f;
        out.push_back(p);
    }
    {
        PulseChoice p;
        p.name = "external3";
        p.spec.shape = openuwb::hrp::tx::PulseShape::External;
        p.spec.external_n_taps = 3;
        p.spec.external_center = 1;
        p.external_taps = { 0.25f, 1.f, 0.25f };
        out.push_back(p);
    }
    return out;
}

std::string case_context(size_t code, size_t sync, const char* sfd, bool sts,
                         size_t psdu_len, const char* pulse)
{
    return "code=" + std::to_string(code) + " sync=" + std::to_string(sync) +
           " sfd=" + sfd + " sts=" + (sts ? "on" : "off") +
           " psdu=" + std::to_string(psdu_len) + " pulse=" + pulse;
}

// Rebuild the real work-grid waveform by convolving the sparse +/-1 events
// with the active pulse taps.  Events that would run past packet_samples are
// clipped exactly like openuwb::hrp::tx::detail::add_shaped_chip().
std::vector<float> reconstruct(const openuwb::hrp::tx::PulseEventList& list,
                               const float* taps,
                               size_t n_taps)
{
    std::vector<float> y(list.packet_samples, 0.f);
    for (size_t i = 0; i < list.count; ++i) {
        const size_t off = list.events[i].sample_offset;
        const float sign = static_cast<float>(list.events[i].sign);
        if (off >= y.size())
            continue;
        const size_t n = std::min(n_taps, y.size() - off);
        for (size_t k = 0; k < n; ++k)
            y[off + k] += sign * taps[k];
    }
    return y;
}

struct ShapeError {
    double max_rel = 0.0;
    double snr_db = -1e9;
};

// Compare a reconstructed (unscaled) waveform with modulate_waveform()'s output
// (normalized to cfg.peak_amplitude, imaginary part zero).
ShapeError compare_shape(const std::vector<float>& recon,
                         const std::complex<float>* tx,
                         size_t n)
{
    ShapeError err;
    BOOST_REQUIRE_EQUAL(recon.size(), n);
    if (recon.empty())
        return err;

    double recon_peak = 0.0;
    double tx_peak = 0.0;
    for (size_t i = 0; i < recon.size(); ++i) {
        recon_peak = std::max(recon_peak, std::fabs(static_cast<double>(recon[i])));
        tx_peak = std::max(tx_peak, std::fabs(static_cast<double>(tx[i].real())));
    }
    if (!(recon_peak > 0.0) || !(tx_peak > 0.0)) {
        err.max_rel = 1e9;
        return err;
    }
    const double scale = tx_peak / recon_peak;
    double max_diff = 0.0;
    double sig = 0.0;
    double noise = 0.0;
    for (size_t i = 0; i < recon.size(); ++i) {
        const double ref = tx[i].real();
        const double d = recon[i] * scale - ref;
        max_diff = std::max(max_diff, std::fabs(d));
        sig += ref * ref;
        noise += d * d;
    }
    err.max_rel = max_diff / tx_peak;
    err.snr_db = 10.0 * std::log10(sig / (noise + 1e-300));
    return err;
}

// The split view must be event-for-event identical to the combined view, and
// its prefix segment must end strictly before the dynamic PHR/payload segment.
void check_split_equals_combined(const openuwb::hrp::tx::SplitPulseEvents& split,
                                 const openuwb::hrp::tx::PulseEventList& combined,
                                 const std::string& ctx)
{
    BOOST_REQUIRE_MESSAGE(split.prefix_events != nullptr,
                          "null prefix view: " << ctx);
    BOOST_REQUIRE_MESSAGE(split.dynamic_events != nullptr,
                          "null dynamic view: " << ctx);
    BOOST_REQUIRE_MESSAGE(split.prefix_count > 0,
                          "empty prefix: " << ctx);
    BOOST_REQUIRE_MESSAGE(split.dynamic_count > 0,
                          "empty dynamic tail: " << ctx);
    BOOST_REQUIRE_EQUAL(split.packet_samples, combined.packet_samples);
    BOOST_REQUIRE_EQUAL(split.prefix_count + split.dynamic_count,
                        combined.count);
    for (size_t i = 0; i < split.prefix_count; ++i) {
        BOOST_REQUIRE_EQUAL(split.prefix_events[i].sample_offset,
                            combined.events[i].sample_offset);
        BOOST_REQUIRE_EQUAL(split.prefix_events[i].sign,
                            combined.events[i].sign);
    }
    for (size_t i = 0; i < split.dynamic_count; ++i) {
        BOOST_REQUIRE_EQUAL(
            split.dynamic_events[i].sample_offset,
            combined.events[split.prefix_count + i].sample_offset);
        BOOST_REQUIRE_EQUAL(split.dynamic_events[i].sign,
                            combined.events[split.prefix_count + i].sign);
    }
    BOOST_CHECK_MESSAGE(
        split.prefix_events[split.prefix_count - 1].sample_offset <
            split.dynamic_events[0].sample_offset,
        "prefix does not precede dynamic tail: " << ctx);
}

} // namespace

BOOST_AUTO_TEST_SUITE(tx_pulse_events)

BOOST_AUTO_TEST_CASE(test_tx_pulse_events_matrix)
{
    const size_t codes[] = { 9, 10, 11, 12 };
    const size_t syncs[] = { 16, 64 };
    const char* sfds[] = { "ieee", "4z2" };
    const size_t psdu_lens[] = { 0, 16, 125 };
    const bool sts_flags[] = { false, true };
    const std::vector<PulseChoice> pulses = pulse_choices();

    // One shared reserve sized for the largest case: 64-SYNC + STS + 127 B +
    // the longest pulse tail.
    size_t max_samples = 0;
    for (const PulseChoice& p : pulses) {
        max_samples = std::max(
            max_samples,
            openuwb::hrp::tx::packet_samples_998p4(64, 8, 127, true, &p.spec));
    }
    max_samples += 64; // slack for test-only reconstruction

    openuwb::hrp::tx::ModScratch event_scratch;
    openuwb::hrp::tx::ModScratch wave_scratch;
    event_scratch.reserve(127, max_samples);
    wave_scratch.reserve(127, max_samples);
    std::vector<std::complex<float>> tx(max_samples);

    uint32_t seed = 4242;
    size_t cases = 0;
    for (size_t code : codes) {
        for (size_t sync : syncs) {
            for (const char* sfd : sfds) {
                for (bool sts : sts_flags) {
                    for (size_t psdu_len : psdu_lens) {
                        std::vector<uint8_t> bytes =
                            openuwb::hrp::tx::make_random_psdu(psdu_len, seed++, false);
                        const uint8_t* psdu =
                            bytes.empty() ? nullptr : bytes.data();
                        for (const PulseChoice& pulse : pulses) {
                            const std::string ctx = case_context(
                                code, sync, sfd, sts, psdu_len, pulse.name);

                            openuwb::hrp::tx::ModConfig cfg;
                            cfg.code_index = code;
                            cfg.sync_repetitions = sync;
                            cfg.sfd_mode = sfd;
                            cfg.insert_sts = sts;
                            cfg.peak_amplitude = 0.8f;
                            cfg.pulse = pulse.spec;
                            cfg.external_taps = pulse.external_taps;

                            // STS is only defined with a 4z SFD.
                            const bool valid_combo =
                                !(sts && std::strcmp(sfd, "4z2") != 0);
                            const size_t expected = openuwb::hrp::tx::packet_samples_998p4(
                                sync, 8, psdu_len, sts, &cfg.pulse);

                            openuwb::hrp::tx::PulseEventList list;
                            size_t prefix_count = 12345;
                            const bool ok = openuwb::hrp::tx::encode_pulse_events(
                                psdu, bytes.size(), cfg, event_scratch,
                                expected, list, openuwb::hrp::tx::ImpulseMode::Shaped, &prefix_count);
                            if (ok != valid_combo) {
                                BOOST_CHECK_MESSAGE(
                                    false, "encode_pulse_events " << (
                                        valid_combo ? "rejected valid" :
                                                       "accepted invalid") <<
                                        " case: " << ctx);
                                continue;
                            }
                            if (!valid_combo) {
                                BOOST_CHECK_MESSAGE(
                                    list.events == nullptr && list.count == 0 &&
                                        list.packet_samples == 0,
                                    "failed call must reset PulseEventList: " << ctx);
                                BOOST_CHECK_MESSAGE(
                                    prefix_count == 0,
                                    "failed call must report 0 prefix: " << ctx);
                                continue;
                            }
                            ++cases;

                            BOOST_REQUIRE_MESSAGE(
                                list.events == event_scratch.pulse_events.data(),
                                "events must be owned by scratch: " << ctx);
                            BOOST_CHECK_MESSAGE(
                                list.packet_samples == expected,
                                "packet_samples=" << list.packet_samples <<
                                    " expected=" << expected << " " << ctx);
                            BOOST_REQUIRE_MESSAGE(list.count > 0,
                                                  "empty event list: " << ctx);
                            BOOST_CHECK_MESSAGE(
                                prefix_count >= 1 && prefix_count <= list.count,
                                "prefix_event_count out of range: " << ctx);

                            const size_t sts_samples =
                                sts ? openuwb::hrp::tx::kStsChipsBprf *
                                          openuwb::hrp::kHrpSamplesPerChip
                                    : 0;
                            const size_t phr_offset =
                                (sync + 8) * openuwb::hrp::kHrpSamplesPerSymbol +
                                sts_samples;
                            size_t counted_prefix = 0;

                            uint32_t last = 0;
                            for (size_t i = 0; i < list.count; ++i) {
                                const openuwb::hrp::tx::PulseEvent& e = list.events[i];
                                BOOST_REQUIRE_MESSAGE(
                                    e.sample_offset < list.packet_samples,
                                    "event past packet_samples: " << ctx);
                                BOOST_REQUIRE_MESSAGE(
                                    e.sign == 1 || e.sign == -1,
                                    "sign is not +/-1: " << ctx);
                                if (i > 0) {
                                    BOOST_REQUIRE_MESSAGE(
                                        e.sample_offset > last,
                                        "offsets not strictly increasing: "
                                            << ctx);
                                }
                                last = e.sample_offset;
                                if (e.sample_offset < phr_offset)
                                    ++counted_prefix;
                            }
                            BOOST_CHECK_MESSAGE(
                                counted_prefix == prefix_count,
                                "prefix_event_count=" << prefix_count <<
                                    " but " << counted_prefix <<
                                    " events precede PHR " << ctx);

                            // Golden waveform: the dense modulate_waveform path.
                            size_t n_wave = 0;
                            BOOST_REQUIRE_MESSAGE(
                                openuwb::hrp::tx::modulate_waveform(psdu, bytes.size(), cfg,
                                                  wave_scratch, tx.data(),
                                                  tx.size(), n_wave),
                                "modulate_waveform failed: " << ctx);
                            BOOST_REQUIRE_MESSAGE(
                                n_wave == expected,
                                "modulate_waveform length " << n_wave <<
                                    " != " << expected << " " << ctx);

                            const float* taps = event_scratch.pulse_data();
                            const size_t n_taps = event_scratch.pulse_len();
                            std::vector<float> recon =
                                reconstruct(list, taps, n_taps);
                            // encode_hrp_packet keeps n_out >= the shaped
                            // support; only a zero-length packet could be
                            // degenerate, and this profile never produces one.
                            BOOST_REQUIRE_MESSAGE(
                                recon.size() == expected,
                                "reconstruction span mismatch: " << ctx);

                            const ShapeError err =
                                compare_shape(recon, tx.data(), n_wave);
                            BOOST_CHECK_MESSAGE(
                                err.snr_db > 120.0 || err.max_rel < 1e-6,
                                "waveform mismatch: snr=" << err.snr_db <<
                                    " dB max_rel=" << err.max_rel << " " << ctx);
                        }
                    }
                }
            }
        }
    }
    BOOST_TEST_MESSAGE("encode_pulse_events matrix cases: " << cases);
    // 4 codes * 2 syncs * 2 sfds * 2 sts * 3 psdu lens * 4 pulses, minus the
    // 4 codes * 2 syncs * 1 ieee sfd * 1 sts * 3 psdu lens * 4 pulses whose
    // sts+ieee combination is invalid.
    BOOST_CHECK_EQUAL(cases, size_t(288));
}

BOOST_AUTO_TEST_CASE(test_tx_pulse_events_peak_amplitude_independent)
{
    openuwb::hrp::tx::ModConfig cfg;
    cfg.code_index = 10;
    cfg.sync_repetitions = 64;
    cfg.sfd_mode = "4z2";
    cfg.pulse.shape = openuwb::hrp::tx::PulseShape::Gaussian;
    cfg.pulse.gaussian_sigma_ns = 2.5f;

    const std::vector<uint8_t> bytes = openuwb::hrp::tx::make_random_psdu(32, 909, true);
    const size_t cap = openuwb::hrp::tx::packet_samples_998p4(64, 8, bytes.size(), false,
                                                 &cfg.pulse);

    openuwb::hrp::tx::ModScratch scratch;
    scratch.reserve(127, cap + 64);

    openuwb::hrp::tx::PulseEventList low;
    size_t low_prefix = 0;
    cfg.peak_amplitude = 0.125f;
    BOOST_REQUIRE(openuwb::hrp::tx::encode_pulse_events(bytes.data(), bytes.size(), cfg,
                                             scratch, cap, low, openuwb::hrp::tx::ImpulseMode::Shaped, &low_prefix));

    openuwb::hrp::tx::PulseEventList high;
    size_t high_prefix = 0;
    cfg.peak_amplitude = 7.5f;
    BOOST_REQUIRE(openuwb::hrp::tx::encode_pulse_events(bytes.data(), bytes.size(), cfg,
                                             scratch, cap, high, openuwb::hrp::tx::ImpulseMode::Shaped, &high_prefix));

    BOOST_REQUIRE_EQUAL(low.count, high.count);
    BOOST_CHECK_EQUAL(low.packet_samples, high.packet_samples);
    BOOST_CHECK_EQUAL(low_prefix, high_prefix);
    for (size_t i = 0; i < low.count; ++i) {
        BOOST_REQUIRE_EQUAL(low.events[i].sample_offset,
                            high.events[i].sample_offset);
        BOOST_REQUIRE_EQUAL(low.events[i].sign, high.events[i].sign);
    }
}

BOOST_AUTO_TEST_CASE(test_unit_impulse_mode_still_rejects_shaped_pulses)
{
    const std::vector<uint8_t> bytes = openuwb::hrp::tx::make_random_psdu(16, 77, true);
    const size_t cap = 300000;

    const std::vector<PulseChoice> pulses = pulse_choices();
    for (const PulseChoice& p : pulses) {
        openuwb::hrp::tx::ModConfig cfg;
        cfg.code_index = 9;
        cfg.sync_repetitions = 64;
        cfg.sfd_mode = "4z2";
        cfg.peak_amplitude = 1.f;
        cfg.pulse = p.spec;
        cfg.external_taps = p.external_taps;

        openuwb::hrp::tx::ModScratch scratch;
        scratch.reserve(127, cap);
        openuwb::hrp::tx::PulseEventList list;
        BOOST_CHECK_MESSAGE(
            !openuwb::hrp::tx::encode_pulse_events(bytes.data(), bytes.size(), cfg, scratch,
                                      cap, list, openuwb::hrp::tx::ImpulseMode::UnitImpulse),
            "UnitImpulse mode must still reject pulse " << p.name);
        BOOST_CHECK_EQUAL(list.count, 0u);

        // The new full-TX path accepts the same shape.
        openuwb::hrp::tx::ModScratch tx_scratch;
        tx_scratch.reserve(127, cap);
        const size_t expected = openuwb::hrp::tx::packet_samples_998p4(
            64, 8, bytes.size(), false, &cfg.pulse);
        BOOST_CHECK_MESSAGE(
            openuwb::hrp::tx::encode_pulse_events(bytes.data(), bytes.size(), cfg,
                                       tx_scratch, expected, list),
            "encode_pulse_events must accept pulse " << p.name);
    }

    // The old unit-impulse contract still accepts the 2-tap identity pulse,
    // and still rejects a non-unit peak amplitude.
    openuwb::hrp::tx::ModConfig identity;
    identity.code_index = 9;
    identity.sync_repetitions = 64;
    identity.sfd_mode = "4z2";
    identity.peak_amplitude = 1.f;
    identity.pulse.shape = openuwb::hrp::tx::PulseShape::External;
    identity.pulse.external_n_taps = 2;
    identity.external_taps = { 1.f, 0.f };

    {
        openuwb::hrp::tx::ModScratch scratch;
        scratch.reserve(127, cap);
        openuwb::hrp::tx::PulseEventList list;
        BOOST_CHECK(openuwb::hrp::tx::encode_pulse_events(bytes.data(), bytes.size(),
                                             identity, scratch, cap, list, openuwb::hrp::tx::ImpulseMode::UnitImpulse));
        BOOST_CHECK_GT(list.count, 0u);
    }
    {
        identity.peak_amplitude = 0.8f;
        openuwb::hrp::tx::ModScratch scratch;
        scratch.reserve(127, cap);
        openuwb::hrp::tx::PulseEventList list;
        BOOST_CHECK(!openuwb::hrp::tx::encode_pulse_events(bytes.data(), bytes.size(),
                                              identity, scratch, cap, list, openuwb::hrp::tx::ImpulseMode::UnitImpulse));
    }
}

BOOST_AUTO_TEST_CASE(test_tx_pulse_events_validation_and_capacity)
{
    const std::vector<uint8_t> bytes = openuwb::hrp::tx::make_random_psdu(16, 31, true);

    openuwb::hrp::tx::ModConfig cfg;
    cfg.code_index = 9;
    cfg.sync_repetitions = 16;
    cfg.sfd_mode = "ieee";
    cfg.peak_amplitude = 0.8f;

    const size_t expected = openuwb::hrp::tx::packet_samples_998p4(
        cfg.sync_repetitions, 8, bytes.size(), false, &cfg.pulse);

    openuwb::hrp::tx::ModScratch scratch;
    scratch.reserve(127, expected + 64);

    // One sample short of the declared span fails closed.
    {
        openuwb::hrp::tx::PulseEventList list;
        size_t prefix = 99;
        BOOST_CHECK(!openuwb::hrp::tx::encode_pulse_events(bytes.data(), bytes.size(),
                                                cfg, scratch, expected - 1,
                                                list, openuwb::hrp::tx::ImpulseMode::Shaped, &prefix));
        BOOST_CHECK_EQUAL(list.count, 0u);
        BOOST_CHECK_EQUAL(prefix, 0u);
    }
    // Exactly the declared span succeeds.
    {
        openuwb::hrp::tx::PulseEventList list;
        size_t prefix = 0;
        BOOST_REQUIRE(openuwb::hrp::tx::encode_pulse_events(bytes.data(), bytes.size(),
                                                 cfg, scratch, expected, list, openuwb::hrp::tx::ImpulseMode::Shaped,
                                                 &prefix));
        BOOST_CHECK_EQUAL(list.packet_samples, expected);
        BOOST_CHECK_GE(prefix, 1u);
        BOOST_CHECK_LE(prefix, list.count);
        // An omitted prefix pointer is also valid.
        BOOST_CHECK(openuwb::hrp::tx::encode_pulse_events(bytes.data(), bytes.size(), cfg,
                                               scratch, expected, list));
    }

    auto expect_fail = [&](const openuwb::hrp::tx::ModConfig& bad, const uint8_t* psdu,
                           size_t n) {
        openuwb::hrp::tx::PulseEventList list;
        size_t prefix = 77;
        BOOST_CHECK_MESSAGE(
            !openuwb::hrp::tx::encode_pulse_events(psdu, n, bad, scratch, expected, list, openuwb::hrp::tx::ImpulseMode::Shaped,
                                        &prefix),
            "expected fail-closed");
        BOOST_CHECK_EQUAL(list.count, 0u);
        BOOST_CHECK_EQUAL(prefix, 0u);
    };

    {
        openuwb::hrp::tx::ModConfig bad = cfg;
        bad.sync_repetitions = 3;
        expect_fail(bad, bytes.data(), bytes.size());
    }
    {
        openuwb::hrp::tx::ModConfig bad = cfg;
        bad.code_index = 8;
        expect_fail(bad, bytes.data(), bytes.size());
    }
    {
        openuwb::hrp::tx::ModConfig bad = cfg;
        bad.insert_sts = true; // "ieee" is not a 4z SFD
        expect_fail(bad, bytes.data(), bytes.size());
    }
    {
        openuwb::hrp::tx::ModConfig bad = cfg;
        bad.sfd_mode = "bogus";
        expect_fail(bad, bytes.data(), bytes.size());
    }
    {
        openuwb::hrp::tx::ModConfig bad = cfg;
        bad.peak_amplitude = 0.f;
        expect_fail(bad, bytes.data(), bytes.size());
    }
    {
        openuwb::hrp::tx::ModConfig bad = cfg;
        bad.peak_amplitude = std::numeric_limits<float>::quiet_NaN();
        expect_fail(bad, bytes.data(), bytes.size());
    }
    {
        // PSDU length is capped at 127 bytes.
        const std::vector<uint8_t> long_bytes =
            openuwb::hrp::tx::make_random_psdu(128, 5, false);
        expect_fail(cfg, long_bytes.data(), long_bytes.size());
    }
    {
        // Null psdu pointer with a non-zero length.
        expect_fail(cfg, nullptr, bytes.size());
    }
    {
        // External tap count must agree with the pulse spec.
        openuwb::hrp::tx::ModConfig bad = cfg;
        bad.pulse.shape = openuwb::hrp::tx::PulseShape::External;
        bad.pulse.external_n_taps = 4;
        bad.external_taps = { 1.f, 0.f, 0.f };
        expect_fail(bad, bytes.data(), bytes.size());
    }
    {
        // Invalid Gaussian sigma.
        openuwb::hrp::tx::ModConfig bad = cfg;
        bad.pulse.shape = openuwb::hrp::tx::PulseShape::Gaussian;
        bad.pulse.gaussian_sigma_ns = 0.f;
        expect_fail(bad, bytes.data(), bytes.size());
    }
}

BOOST_AUTO_TEST_CASE(test_tx_split_pulse_events_matches_combined)
{
    const size_t codes[] = { 9, 10, 11, 12 };
    const size_t syncs[] = { 16, 64 };
    const char* sfds[] = { "ieee", "4z2" };
    const size_t psdu_lens[] = { 0, 16 };
    const bool sts_flags[] = { false, true };

    const size_t max_samples = openuwb::hrp::tx::packet_samples_998p4(64, 8, 127, true) +
                               64;
    openuwb::hrp::tx::ModScratch combined_scratch;
    openuwb::hrp::tx::ModScratch split_scratch;
    combined_scratch.reserve(127, max_samples);
    split_scratch.reserve(127, max_samples);

    uint32_t seed = 7001;
    size_t cases = 0;
    for (size_t code : codes) {
        for (size_t sync : syncs) {
            for (const char* sfd : sfds) {
                for (bool sts : sts_flags) {
                    if (sts && std::strcmp(sfd, "4z2") != 0)
                        continue;
                    for (size_t psdu_len : psdu_lens) {
                        const std::vector<uint8_t> bytes =
                            openuwb::hrp::tx::make_random_psdu(psdu_len, seed++, false);
                        const uint8_t* psdu =
                            bytes.empty() ? nullptr : bytes.data();
                        for (int mode = 0; mode < 2; ++mode) {
                            openuwb::hrp::tx::ModConfig cfg;
                            cfg.code_index = code;
                            cfg.sync_repetitions = sync;
                            cfg.sfd_mode = sfd;
                            cfg.insert_sts = sts;
                            cfg.peak_amplitude = 0.8f;
                            if (mode == 1) {
                                cfg.pulse.shape = openuwb::hrp::tx::PulseShape::External;
                                cfg.pulse.external_n_taps = 2;
                                cfg.pulse.external_center = 0;
                                cfg.external_taps = { 1.f, 0.f };
                            }
                            const std::string ctx = case_context(
                                code, sync, sfd, sts, psdu_len,
                                mode == 0 ? "legacy" : "external2");
                            const size_t expected = openuwb::hrp::tx::packet_samples_998p4(
                                sync, 8, psdu_len, sts, &cfg.pulse);

                            openuwb::hrp::tx::PulseEventList combined;
                            size_t combined_prefix = 0;
                            BOOST_REQUIRE_MESSAGE(
                                openuwb::hrp::tx::encode_pulse_events(
                                    psdu, bytes.size(), cfg, combined_scratch,
                                    expected, combined, openuwb::hrp::tx::ImpulseMode::Shaped, &combined_prefix),
                                "combined TX failed: " << ctx);

                            openuwb::hrp::tx::SplitPulseEvents split;
                            BOOST_REQUIRE_MESSAGE(
                                openuwb::hrp::tx::encode_split_pulse_events(
                                    psdu, bytes.size(), cfg, split_scratch,
                                    expected, split, openuwb::hrp::tx::ImpulseMode::Shaped),
                                "split TX failed: " << ctx);
                            check_split_equals_combined(split, combined, ctx);
                            BOOST_CHECK_EQUAL(split.prefix_count,
                                              combined_prefix);
                            BOOST_CHECK_MESSAGE(
                                split.prefix_generation != 0,
                                "zero prefix generation: " << ctx);
                            ++cases;

                            // SIC unit-impulse contract: External 2-tap
                            // identity pulse, unit peak amplitude.
                            if (mode == 1) {
                                cfg.peak_amplitude = 1.f;
                                openuwb::hrp::tx::PulseEventList unit_combined;
                                BOOST_REQUIRE_MESSAGE(
                                    openuwb::hrp::tx::encode_pulse_events(
                                        psdu, bytes.size(), cfg,
                                        combined_scratch, expected,
                                        unit_combined, openuwb::hrp::tx::ImpulseMode::UnitImpulse),
                                    "combined unit failed: " << ctx);
                                openuwb::hrp::tx::SplitPulseEvents unit_split;
                                BOOST_REQUIRE_MESSAGE(
                                    openuwb::hrp::tx::encode_split_pulse_events(
                                        psdu, bytes.size(), cfg,
                                        split_scratch, expected, unit_split,
                                        openuwb::hrp::tx::ImpulseMode::UnitImpulse),
                                    "split unit failed: " << ctx);
                                check_split_equals_combined(unit_split,
                                                            unit_combined,
                                                            ctx + " unit");
                                ++cases;
                            }
                        }
                    }
                }
            }
        }
    }
    BOOST_TEST_MESSAGE("split/combined event cases: " << cases);
    BOOST_CHECK_GT(cases, size_t(0));
}

BOOST_AUTO_TEST_CASE(test_pn_and_prefix_cache_code_cycle)
{
    const size_t codes[] = { 9, 10, 11, 12 };
    const size_t cap = 300000;

    openuwb::hrp::tx::ModScratch scratch;
    scratch.reserve(127, cap);
    const size_t spread_cap_after_reserve = scratch.spread.capacity();
    const size_t dynamic_cap = scratch.dynamic_events.capacity();

    openuwb::hrp::tx::ModConfig cfg;
    cfg.sync_repetitions = 64;
    cfg.sfd_mode = "4z2";
    cfg.peak_amplitude = 1.f;
    cfg.pulse.shape = openuwb::hrp::tx::PulseShape::External;
    cfg.pulse.external_n_taps = 2;
    cfg.external_taps = { 1.f, 0.f };

    const std::vector<uint8_t> bytes = openuwb::hrp::tx::make_random_psdu(32, 4321, true);
    const size_t expected = openuwb::hrp::tx::packet_samples_998p4(
        64, 8, bytes.size(), false, &cfg.pulse);

    std::array<uint64_t, 4> generation{};
    std::array<const openuwb::hrp::tx::PulseEvent*, 4> prefix_ptr{};
    std::array<const int8_t*, 4> spread_ptr{};
    std::array<std::vector<openuwb::hrp::tx::PulseEvent>, 4> prefix_copy;

    auto run_code = [&](size_t code, size_t slot, bool first_pass) {
        cfg.code_index = code;
        openuwb::hrp::tx::SplitPulseEvents split;
        BOOST_REQUIRE_MESSAGE(
            openuwb::hrp::tx::encode_split_pulse_events(bytes.data(), bytes.size(), cfg,
                                             scratch, expected, split,
                                             openuwb::hrp::tx::ImpulseMode::UnitImpulse),
            "split modulation failed for code " << code);
        BOOST_CHECK(scratch.pn_valid);
        BOOST_CHECK_EQUAL(scratch.pn_code_index, code);

        // The active sequence must match an independent codec fill.
        std::vector<int8_t> ref(scratch.spread.size());
        BOOST_REQUIRE(openuwb::hrp::tx::detail::fill_bprf_spread(
            ref.data(), ref.size(), code, 0));
        BOOST_CHECK_EQUAL(
            std::memcmp(scratch.spread.data(), ref.data(), ref.size()), 0);

        BOOST_REQUIRE_GT(split.prefix_count, 0u);
        BOOST_REQUIRE_GT(split.dynamic_count, 0u);
        BOOST_REQUIRE(split.prefix_events != nullptr);
        BOOST_REQUIRE(split.dynamic_events != nullptr);
        BOOST_REQUIRE_NE(split.prefix_generation, uint64_t(0));
        BOOST_REQUIRE(split.prefix_events == scratch.prefix.events.data());
        BOOST_REQUIRE(split.dynamic_events == scratch.dynamic_events.data());
        BOOST_REQUIRE_EQUAL(split.prefix_generation,
                            scratch.prefix.generation_token);
        BOOST_CHECK_LT(split.prefix_events[split.prefix_count - 1]
                           .sample_offset,
                       split.dynamic_events[0].sample_offset);

        if (first_pass) {
            generation[slot] = split.prefix_generation;
            prefix_ptr[slot] = split.prefix_events;
            spread_ptr[slot] = scratch.spread.data();
            prefix_copy[slot].assign(split.prefix_events,
                                     split.prefix_events +
                                         split.prefix_count);
        } else {
            // Cache hit: stable token, stable event storage and stable PN
            // buffer; no regeneration or eviction.
            BOOST_CHECK_EQUAL(split.prefix_generation, generation[slot]);
            BOOST_CHECK_MESSAGE(split.prefix_events == prefix_ptr[slot],
                                "prefix storage moved for code " << code);
            BOOST_CHECK_MESSAGE(scratch.spread.data() == spread_ptr[slot],
                                "PN storage moved for code " << code);
            BOOST_REQUIRE_EQUAL(split.prefix_count, prefix_copy[slot].size());
            BOOST_CHECK_EQUAL(
                std::memcmp(split.prefix_events, prefix_copy[slot].data(),
                            split.prefix_count * sizeof(openuwb::hrp::tx::PulseEvent)),
                0);
        }
    };

    // First pass warms the caches.
    for (size_t i = 0; i < 4; ++i)
        run_code(codes[i], i, true);

    // Every code owns a distinct, non-zero token.
    for (size_t i = 0; i < 4; ++i)
        for (size_t j = i + 1; j < 4; ++j)
            BOOST_CHECK_NE(generation[i], generation[j]);

    const uint64_t gen_seq_after_pass1 = scratch.prefix_generation_seq;
    BOOST_CHECK_GT(gen_seq_after_pass1, uint64_t(0));
    std::array<size_t, 4> slot_caps{};
    for (size_t i = 0; i < 4; ++i)
        slot_caps[i] = scratch.pn_slots[i].spread.capacity();
    const size_t active_cap = scratch.spread.capacity();

    // Reverse order: every code is a cache hit through the slot swaps.
    for (size_t i = 0; i < 4; ++i)
        run_code(codes[3 - i], 3 - i, false);
    BOOST_CHECK_EQUAL(scratch.prefix_generation_seq, gen_seq_after_pass1);
    BOOST_CHECK_EQUAL(scratch.spread.capacity(), spread_cap_after_reserve);
    BOOST_CHECK_EQUAL(scratch.spread.capacity(), active_cap);
    BOOST_CHECK_EQUAL(scratch.dynamic_events.capacity(), dynamic_cap);
    for (size_t i = 0; i < 4; ++i)
        BOOST_CHECK_EQUAL(scratch.pn_slots[i].spread.capacity(),
                          slot_caps[i]);

    // Forward order again: still zero regeneration and zero growth.
    for (size_t i = 0; i < 4; ++i)
        run_code(codes[i], i, false);
    BOOST_CHECK_EQUAL(scratch.prefix_generation_seq, gen_seq_after_pass1);
    BOOST_CHECK_EQUAL(scratch.spread.capacity(), spread_cap_after_reserve);
    BOOST_CHECK_EQUAL(scratch.dynamic_events.capacity(), dynamic_cap);
    for (size_t i = 0; i < 4; ++i)
        BOOST_CHECK_EQUAL(scratch.pn_slots[i].spread.capacity(),
                          slot_caps[i]);
}

BOOST_AUTO_TEST_SUITE_END()
