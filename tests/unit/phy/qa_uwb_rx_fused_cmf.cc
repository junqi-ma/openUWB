#include "fec/frame_decoder.h"
/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <boost/test/unit_test.hpp>

#include <openuwb/phy/hrp/rx/demodulator.h>
#include <openuwb/phy/hrp/tx/modulator.h>
#include "bpm/bpm_correlator.h"
#include "channel/cir_estimator.h"
#include "sync/sfd_locator.h"
#include "sync/cfo_estimator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <limits>
#include <numeric>
#include <random>
#include <utility>
#include <vector>

namespace {

using namespace openuwb;
using namespace openuwb::hrp::rx;
using cf = std::complex<float>;
using cd = std::complex<double>;

constexpr size_t kTap = 38;

// Canonical test config: code-indexed, tight search window, optional fast
// paths and fused-CMF selector.  Replaces the retired BurstDemodulator
// constructor that took an Options struct.
openuwb::hrp::rx::DemodConfig rx_config(
    size_t code, bool /*fast_sfd*/ = false, bool /*fast_cfo*/ = false,
    bool /*seed_tail*/ = false,
    int /*path*/ = 0)
{
    auto cfg = openuwb::hrp::rx::DemodConfig::Default();
    cfg.frame.code_index = code;
    cfg.timing.search_margin = 256;
    cfg.timing.coarse_stride = 1;
    return cfg;
}

struct RandomInput {
    std::vector<cf> rx;
    std::vector<cf> taps;
    std::vector<int8_t> pn;
    std::vector<std::complex<float>> rot;
    size_t symbols = 9;
    int64_t chip_start = 17;
    int64_t payload_start = 100;

    explicit RandomInput(uint32_t seed = 12345)
    {
        std::mt19937 rng(seed);
        std::uniform_real_distribution<float> dist(-1.0f, 1.0f);
        rx.resize(8192);
        for (auto& x : rx)
            x = cf(dist(rng), dist(rng));
        taps.resize(kTap);
        for (auto& h : taps)
            h = cf(dist(rng), dist(rng));
        pn.resize(symbols * kChipsPerBurst);
        for (auto& a : pn)
            a = (dist(rng) < 0.0f) ? int8_t(-1) : int8_t(1);
        const float ang = dist(rng) * 3.0f;
        rot.push_back(std::complex<float>(std::cos(ang), std::sin(ang)));
    }
};

cd reference_metric(const RandomInput& in, size_t s, size_t p, int8_t pol)
{
    (void)pol;
    const int64_t offset = static_cast<int64_t>(
        kCandidateChipOffset[p]);
    cd m(0.0, 0.0);
    for (size_t c = 0; c < kChipsPerBurst; ++c) {
        const int8_t a = in.pn[s * kChipsPerBurst + c];
        for (size_t q = 0; q < in.taps.size(); ++q) {
            const int64_t chip =
                in.payload_start +
                static_cast<int64_t>(s) * kChipsPerSymbol +
                offset + static_cast<int64_t>(c);
            const int64_t idx = in.chip_start +
                                chip * kSamplesPerChip -
                                static_cast<int64_t>(in.taps.size()) + 1 +
                                static_cast<int64_t>(q);
            m += static_cast<double>(a) * cd(in.taps[q]) * cd(in.rx[idx]);
        }
    }
    return m;
}

} // namespace

BOOST_AUTO_TEST_SUITE(rx_fused_cmf)

BOOST_AUTO_TEST_CASE(fused_cmf_matches_double_double_sum)
{
    RandomInput in;
    Metrics2 out;
    BpmCorrelatorWorkspace scratch;
    const DdPllConfig pll{};
    for (int8_t pol : { int8_t(1), int8_t(-1) }) {
        BOOST_REQUIRE(correlate_bpm_field(
            in.rx.data(), in.rx.size(), in.taps.data(), in.taps.size(),
            in.chip_start, static_cast<double>(kSamplesPerChip),
            BpmFieldSpec::Payload(in.payload_start, in.symbols),
            in.pn.data(), pol, in.rot[0], 0.0, pll, out, scratch, nullptr,
            true, nullptr, 0));
        double max_abs = 0.0, max_rel = 0.0, max_ref = 0.0;
        const cd r(in.rot[0].real(), in.rot[0].imag());
        for (size_t s = 0; s < in.symbols; ++s) {
            const size_t hop = (in.pn[s * kChipsPerBurst] < 0) ? 1 : 0;
            const cf got_z[2] = { out.z0[s], out.z1[s] };
            const float got_m[2] = { out.m0[s], out.m1[s] };
            for (size_t h = 0; h < 2; ++h) {
                const size_t p = 2 * hop + h;
                const cd ref = reference_metric(in, s, p, pol);
                const cd got(got_z[h].real(), got_z[h].imag());
                const double abs_err = std::abs(got - ref);
                const double signed_ref =
                    static_cast<double>(pol) * (r * ref).real();
                const double signed_err = std::abs(
                    got_m[h] - static_cast<float>(signed_ref));
                max_abs = std::max(max_abs, std::max(abs_err, signed_err));
                max_ref = std::max(max_ref, std::abs(ref));
            }
        }
        max_rel = max_abs / std::max(max_ref, 1e-12);
        BOOST_CHECK_LT(max_rel, 2e-5);
    }
}

BOOST_AUTO_TEST_CASE(fused_cmf_rejects_unsupported_and_out_of_range)
{
    RandomInput in;
    Metrics2 out;
    BpmCorrelatorWorkspace scratch;
    const DdPllConfig pll{};
    const cf* rx = in.rx.data();
    const size_t n = in.rx.size();
    const cf* h = in.taps.data();
    const int8_t* pn = in.pn.data();
    const auto spec = BpmFieldSpec::Payload(in.payload_start, in.symbols);

    BOOST_CHECK(!correlate_bpm_field(
        nullptr, n, h, kTap, in.chip_start, 2.0, spec, pn, 1, in.rot[0], 0.0,
        pll, out, scratch, nullptr, true, nullptr, 0));
    BOOST_CHECK(!correlate_bpm_field(
        rx, n, nullptr, kTap, in.chip_start, 2.0, spec, pn, 1, in.rot[0], 0.0,
        pll, out, scratch, nullptr, true, nullptr, 0));
    BOOST_CHECK(!correlate_bpm_field(
        rx, n, h, kTap, in.chip_start, 2.0, spec, nullptr, 1, in.rot[0], 0.0,
        pll, out, scratch, nullptr, true, nullptr, 0));
    BOOST_CHECK(!correlate_bpm_field(
        rx, n, h, 0, in.chip_start, 2.0, spec, pn, 1, in.rot[0], 0.0, pll, out,
        scratch, nullptr, true, nullptr, 0));
    BOOST_CHECK(!correlate_bpm_field(
        rx, n, h, kMaxTapCount + 1, in.chip_start, 2.0, spec, pn, 1,
        in.rot[0], 0.0, pll, out, scratch, nullptr, true, nullptr, 0));
    BOOST_CHECK(!correlate_bpm_field(
        rx, n, h, kTap, in.chip_start, 1.0, spec, pn, 1, in.rot[0], 0.0, pll,
        out, scratch, nullptr, true, nullptr, 0));
    BOOST_CHECK(!correlate_bpm_field(
        rx, n, h, kTap, -1, 2.0, spec, pn, 1, in.rot[0], 0.0, pll, out, scratch,
        nullptr, true, nullptr, 0));
    BOOST_CHECK(!correlate_bpm_field(
        rx, n, h, kTap, in.chip_start, 2.0,
        BpmFieldSpec::Payload(-1, in.symbols), pn, 1, in.rot[0], 0.0,
        pll, out, scratch, nullptr, true, nullptr, 0));
    BOOST_CHECK(!correlate_bpm_field(
        rx, n, h, kTap, in.chip_start, 2.0,
        BpmFieldSpec::Payload(in.payload_start, 0), pn, 1, in.rot[0],
        0.0, pll, out, scratch, nullptr, true, nullptr, 0));
    BOOST_CHECK(!correlate_bpm_field(
        rx, n, h, kTap, in.chip_start, 2.0, spec, pn, 0, in.rot[0], 0.0, pll,
        out, scratch, nullptr, true, nullptr, 0));

    const int64_t base0 = in.chip_start + in.payload_start * 2 - kTap + 1;
    const int64_t last_chip =
        static_cast<int64_t>(in.symbols - 1) * 64 +
        static_cast<int64_t>(
            kCandidateChipOffset[kCandidateCount - 1]);
    const size_t len = kTap + 2 * 7;
    const int64_t needed = base0 + last_chip * 2 + len;
    BOOST_REQUIRE_GT(needed, 0);
    BOOST_REQUIRE_LE(needed, static_cast<int64_t>(in.rx.size()));
    BOOST_CHECK(correlate_bpm_field(
        rx, static_cast<size_t>(needed), h, kTap, in.chip_start, 2.0, spec, pn,
        1, in.rot[0], 0.0, pll, out, scratch, nullptr, true, nullptr, 0));
    BOOST_CHECK(!correlate_bpm_field(
        rx, static_cast<size_t>(needed - 1), h, kTap, in.chip_start, 2.0, spec,
        pn, 1, in.rot[0], 0.0, pll, out, scratch, nullptr, true, nullptr, 0));
}

BOOST_AUTO_TEST_CASE(fused_cmf_unaligned_address_matches)
{
    RandomInput in;
    Metrics2 aligned, shifted;
    BpmCorrelatorWorkspace scratch;
    const DdPllConfig pll{};
    const auto spec = BpmFieldSpec::Payload(in.payload_start, in.symbols);
    BOOST_REQUIRE(correlate_bpm_field(
        in.rx.data(), in.rx.size(), in.taps.data(), kTap, in.chip_start, 2.0,
        spec, in.pn.data(), 1, in.rot[0], 0.0, pll, aligned, scratch, nullptr,
        true, nullptr, 0));
    std::vector<cf> copy(in.rx.size() + 1);
    copy[0] = cf(0.0f, 0.0f);
    std::copy(in.rx.begin(), in.rx.end(), copy.begin() + 1);
    BOOST_REQUIRE(correlate_bpm_field(
        copy.data() + 1, in.rx.size(), in.taps.data(), kTap, in.chip_start, 2.0,
        spec, in.pn.data(), 1, in.rot[0], 0.0, pll, shifted, scratch, nullptr,
        true, nullptr, 0));
    BOOST_CHECK(aligned.m0 == shifted.m0);
    BOOST_CHECK(aligned.m1 == shifted.m1);
    BOOST_CHECK(aligned.z0 == shifted.z0);
    BOOST_CHECK(aligned.z1 == shifted.z1);
}

namespace {
struct Packet {
    std::vector<uint8_t> wire;
    std::vector<cf> iq, sync;
    openuwb::hrp::tx::ModConfig cfg;
    static constexpr size_t seed = 2048;

    Packet(size_t bytes, size_t code)
    {
        wire.resize(bytes - 2);
        for (size_t j = 0; j < wire.size(); ++j)
            wire[j] = uint8_t(19 * j + code);
        openuwb::hrp::tx::append_ieee_fcs(wire);
        cfg.code_index = code;
        cfg.sync_repetitions = 64;
        cfg.sfd_mode = "4z2";
        cfg.peak_amplitude = .8f;
        const size_t count = openuwb::hrp::tx::packet_samples_998p4(
            64, 8, wire.size(), false, &cfg.pulse);
        openuwb::hrp::tx::ModScratch scratch;
        scratch.reserve(127, count);
        std::vector<cf> wave(count);
        size_t written = 0;
        BOOST_REQUIRE(openuwb::hrp::tx::modulate_waveform(wire.data(), wire.size(), cfg,
                                       scratch, wave.data(), wave.size(), written));
        BOOST_REQUIRE_EQUAL(written, count);
        sync.assign(wave.begin(), wave.begin() + 1016);
        iq.assign(seed + count + 2048, cf(0));
        std::copy(wave.begin(), wave.end(), iq.begin() + seed);
    }
};
} // namespace

BOOST_AUTO_TEST_CASE(fused_cmf_skips_bypass)
{
    Packet packet(32, 10);
    for (auto mode : { openuwb::hrp::rx::CirSoftChipMode::Bypass }) {
        auto profile = openuwb::hrp::rx::DemodConfig::Default();
        profile.frame.code_index = 10;
        profile.timing.search_margin = 256;
        profile.timing.coarse_stride = 1;
        profile.cir.soft_chip_mode = mode;

        openuwb::hrp::rx::DemodScratch scratch;
        scratch.reserve(packet.iq.size());
        openuwb::hrp::rx::DemodDiagnostics r_diag;
        const auto r = openuwb::hrp::rx::demodulate_burst(
            packet.iq.data(), packet.iq.size(), profile, 61, Packet::seed, 0,
            packet.sync, scratch, &r_diag);
        BOOST_REQUIRE_EQUAL(int(r.status), int(openuwb::hrp::rx::DemodStatus::Success));
        BOOST_CHECK(r.payload.fcs_pass);
        // Bypass is a 1-tap strongest-path CMF specialization on the unified
        // fused pipeline.
        BOOST_CHECK_EQUAL(r_diag.telemetry.payload_bpm_attempts, 1u);
        BOOST_CHECK_EQUAL(r_diag.telemetry.softchip_fallbacks, 0u);
        BOOST_CHECK_EQUAL(r_diag.telemetry.payload_bpm_fallbacks, 0u);
    }
}

BOOST_AUTO_TEST_CASE(bypass_slice_matches_zero_padded_metrics)
{
    RandomInput in;
    for (auto& sample : in.rx)
        sample *= 0.25f;
    BpmCorrelatorWorkspace workspace;

    for (size_t peak : {0u, 7u, 19u, 37u}) {
        std::array<cf, kTap> full{};
        full[peak] = {1.0f, 0.0f};
        for (double spc : {2.0, 2.00037}) {
            const bool sfo = spc != 2.0;
            const size_t offset = sfo && peak ? peak - 1 : peak;
            const size_t count = sfo ? std::min(kTap, peak + 3) - offset : 1;
            const size_t bins = sfo ? kSfoPhaseBins : 0;
            std::array<cf, kTap * kSfoPhaseBins> full_bank{};
            std::array<cf, 4 * kSfoPhaseBins> sliced_bank{};
            if (sfo) {
                BOOST_REQUIRE(build_fractional_cir_bank(full.data(), kTap, bins,
                                                        full_bank.data()));
                BOOST_REQUIRE(build_fractional_cir_bank(full.data() + offset,
                                                        count, bins,
                                                        sliced_bank.data()));
                for (size_t bin = 0; bin < bins; ++bin) {
                    BOOST_CHECK(std::equal(sliced_bank.data() + bin * count,
                                           sliced_bank.data() + (bin + 1) * count,
                                           full_bank.data() + bin * kTap + offset));
                }
            }
            for (double cfo : {0.0, 0.0012}) {
                const auto spec = BpmFieldSpec::Payload(in.payload_start, in.symbols);
                Metrics2 reference, sliced;
                BOOST_REQUIRE(correlate_bpm_field(
                    in.rx.data(), in.rx.size(), full.data(), kTap, in.chip_start,
                    spc, spec, in.pn.data(), 1, in.rot[0], cfo, {}, reference,
                    workspace, nullptr, true, sfo ? full_bank.data() : nullptr, bins));
                BOOST_REQUIRE(correlate_bpm_field(
                    in.rx.data(), in.rx.size(), full.data() + offset, count,
                    in.chip_start, spc, spec, in.pn.data(), 1, in.rot[0], cfo, {},
                    sliced, workspace, nullptr, true,
                    sfo ? sliced_bank.data() : nullptr, bins, nullptr, kTap, offset));
                for (size_t sym = 0; sym < in.symbols; ++sym) {
                    BOOST_CHECK_SMALL(sliced.m0[sym] - reference.m0[sym], 1e-6f);
                    BOOST_CHECK_SMALL(sliced.m1[sym] - reference.m1[sym], 1e-6f);
                    BOOST_CHECK_EQUAL(std::abs(sliced.m0[sym]) >= std::abs(sliced.m1[sym]),
                                      std::abs(reference.m0[sym]) >=
                                          std::abs(reference.m1[sym]));
                    BOOST_CHECK_EQUAL(sliced.m0[sym] < 0.0f, reference.m0[sym] < 0.0f);
                    BOOST_CHECK_EQUAL(sliced.m1[sym] < 0.0f, reference.m1[sym] < 0.0f);
                }
            }
        }
    }
}

BOOST_AUTO_TEST_CASE(active_cir_tap_tiers_keep_significant_paths)
{
    std::array<cf, kTap> taps;
    taps.fill({0.01f, -0.01f});
    constexpr size_t peak = 8;
    taps[peak] = {1.0f, 0.0f};
    for (const auto& test : {std::pair<size_t, size_t>{10, 8}, {18, 16},
                             {26, 24}, {34, 38}}) {
        const auto [last, count] = test;
        taps[last] = {0.12f, 0.04f};
        const auto window = select_active_tap_window(taps.data(), taps.size(), 8, peak);
        BOOST_CHECK_EQUAL(window.count, count);
        BOOST_CHECK_LE(window.offset, peak - 1);
        BOOST_CHECK_GT(window.offset + window.count, last);
    }

    // The pre-path estimate is unaffected by a majority of occupied taps.
    std::fill(taps.begin() + 10, taps.end(), cf{0.7f, 0.0f});
    taps[31] = {0.05f, 0.0f};
    std::array<cf, kTap> filtered;
    denoise_cir_taps(taps.data(), taps.size(), filtered.data(), 4.0f, 1, 8, peak);
    BOOST_CHECK(filtered[31] == taps[31]);
    BOOST_CHECK(filtered[0] == cf{});

    auto count_for = [&] {
        return select_active_tap_window(taps.data(), taps.size(), 8, peak).count;
    };
    taps.fill({0.01f, 0.01f});
    BOOST_CHECK_EQUAL(count_for(), kTap);
    taps.fill({});
    BOOST_CHECK_EQUAL(count_for(), kTap);
    taps[peak] = {std::numeric_limits<float>::quiet_NaN(), 0.0f};
    BOOST_CHECK_EQUAL(count_for(), kTap);
}

BOOST_AUTO_TEST_CASE(adaptive_cir_decodes_los_multipath_and_low_snr)
{
    const Packet packet(16, 9);
    auto full = rx_config(9);
    auto adaptive = full;
    adaptive.cir.adaptive_taps = true;
    DemodScratch full_scratch, adaptive_scratch;
    full_scratch.reserve(packet.iq.size());
    adaptive_scratch.reserve(packet.iq.size());

    for (size_t extent : {0u, 10u, 24u, 29u}) {
        std::vector<cf> rx = packet.iq;
        for (size_t delay = 2; delay <= extent; delay += 2) {
            const cf gain = (delay == 10) ? cf{0.22f, 0.12f} : cf{0.015f, -0.01f};
            for (size_t i = delay; i < rx.size(); ++i)
                rx[i] += gain * packet.iq[i - delay];
        }
        const auto a = demodulate_burst(rx.data(), rx.size(), full, 1, Packet::seed,
                                        0, packet.sync, full_scratch);
        const auto b = demodulate_burst(rx.data(), rx.size(), adaptive, 2, Packet::seed,
                                        0, packet.sync, adaptive_scratch);
        BOOST_TEST_CONTEXT("echo extent=" << extent) {
            BOOST_REQUIRE(a.payload.fcs_pass);
            BOOST_REQUIRE(b.payload.fcs_pass);
            BOOST_CHECK(b.payload.bytes == packet.wire);
            BOOST_CHECK(a.cir.cir_filter_taps == b.cir.cir_filter_taps);
            BOOST_CHECK_EQUAL(a.timing.preamble_start_sample, b.timing.preamble_start_sample);
            BOOST_CHECK_EQUAL(a.cfo.cfo_hz, b.cfo.cfo_hz);
            BOOST_CHECK_EQUAL(a.sfd.sfd_start_sample, b.sfd.sfd_start_sample);
        }
    }

    // Paired deterministic low-SNR LOS packets, sharing each noise realization.
    const double power = std::accumulate(packet.iq.begin(), packet.iq.end(), 0.0,
        [](double sum, cf x) { return sum + std::norm(x); }) / packet.iq.size();
    const float sigma = static_cast<float>(std::sqrt(power * std::pow(10., 0.8) / 2));
    std::mt19937 rng(264903);
    std::normal_distribution<float> noise(0.0f, sigma);
    size_t adaptive_ok = 0, full_ok = 0;
    for (size_t trial = 0; trial < 4; ++trial) {
        auto rx = packet.iq;
        for (auto& x : rx) {
            const float re = noise(rng);
            const float im = noise(rng);
            x += cf{re, im};
        }
        const auto a = demodulate_burst(rx.data(), rx.size(), full, 3, Packet::seed,
                                        0, packet.sync, full_scratch);
        const auto b = demodulate_burst(rx.data(), rx.size(), adaptive, 4, Packet::seed,
                                        0, packet.sync, adaptive_scratch);
        full_ok += a.payload.fcs_pass && a.payload.bytes == packet.wire;
        adaptive_ok += b.payload.fcs_pass && b.payload.bytes == packet.wire;
    }
    BOOST_CHECK_GT(adaptive_ok, 0u);
    BOOST_CHECK_GE(adaptive_ok, full_ok);
}

BOOST_AUTO_TEST_CASE(fused_cmf_pipeline_decodes_same_psdu)
{
    for (const auto& spec : { std::pair<size_t, size_t>{ 32, 10 },
                             std::pair<size_t, size_t>{ 127, 9 } }) {
        Packet packet(spec.first, spec.second);
        openuwb::hrp::rx::BurstDemodulator legacy(
            rx_config(spec.second), packet.iq.size());
        openuwb::hrp::rx::BurstDemodulator fast(
            rx_config(spec.second, true, true, true,
                      0),
            packet.iq.size());
        const auto a = legacy.run(packet.iq.data(), packet.iq.size(), 31,
                                  Packet::seed, packet.sync);
        openuwb::hrp::rx::DemodDiagnostics b_diag;
        const auto b = fast.run(packet.iq.data(), packet.iq.size(), 32,
                                Packet::seed, packet.sync, &b_diag);
        BOOST_REQUIRE_EQUAL(int(a.status), int(openuwb::hrp::rx::DemodStatus::Success));
        BOOST_REQUIRE_EQUAL(int(b.status), int(openuwb::hrp::rx::DemodStatus::Success));
        BOOST_CHECK(a.payload.fcs_pass);
        BOOST_CHECK(b.payload.fcs_pass);
        BOOST_CHECK(a.payload.bytes == b.payload.bytes);
        BOOST_CHECK_EQUAL(a.phr.psdu_length, b.phr.psdu_length);
        BOOST_CHECK_EQUAL(b_diag.telemetry.payload_bpm_attempts, 1u);
        BOOST_CHECK_EQUAL(b_diag.telemetry.payload_bpm_fallbacks, 0u);
        BOOST_CHECK_GT(b_diag.telemetry.payload_bpm_template_us +
                           b_diag.telemetry.payload_bpm_correlate_us,
                       0u);
        BOOST_CHECK_EQUAL(b.cir.extended_chip_count, 0u);
    }
}

BOOST_AUTO_TEST_CASE(fused_cmf_corrupt_payload_falls_back_without_commit)
{
    Packet packet(127, 9);
    // Zero an uncorrectable 8192-sample (~64 symbols / >10 RS 6-bit symbols,
    // beyond RS(63,55)'s 8-erasure bound) payload slice while leaving SFD/PHR
    // intact, so the fused attempt runs and falls back to legacy once.
    const size_t payload_start = Packet::seed +
                                 (64 + 8) * 1016 +
                                 21 * 1024;
    const size_t corrupt_lo = std::min(packet.iq.size(), payload_start + 100);
    const size_t corrupt_hi = std::min(packet.iq.size(), corrupt_lo + 8192);
    for (size_t i = corrupt_lo; i < corrupt_hi; ++i)
        packet.iq[i] = cf(0.0f, 0.0f);

    openuwb::hrp::rx::BurstDemodulator legacy(
        rx_config(9), packet.iq.size());
    openuwb::hrp::rx::BurstDemodulator fast(
        rx_config(9, true, true, true,
                  0),
        packet.iq.size());
    const auto a = legacy.run(packet.iq.data(), packet.iq.size(), 41,
                              Packet::seed, packet.sync);
    openuwb::hrp::rx::DemodDiagnostics b_diag;
    const auto b = fast.run(packet.iq.data(), packet.iq.size(), 42,
                            Packet::seed, packet.sync, &b_diag);
    BOOST_TEST_MESSAGE("corrupt payload: phr_ok=" << b.phr.ok
                       << " fused_attempts=" << b_diag.telemetry.payload_bpm_attempts
                       << " fused_fallbacks=" << b_diag.telemetry.payload_bpm_fallbacks
                       << " softchip_fallbacks=" << b_diag.telemetry.softchip_fallbacks
                       << " status=" << int(b.status));
    BOOST_CHECK_EQUAL(int(a.status), int(b.status));
    BOOST_REQUIRE_EQUAL(a.phr.ok, b.phr.ok);
    BOOST_REQUIRE(b.phr.ok); // the corruption starts after the PHR field
    BOOST_CHECK_EQUAL(b_diag.telemetry.payload_bpm_attempts, 1u);
    BOOST_CHECK_EQUAL(b_diag.telemetry.payload_bpm_fallbacks, 1u);
    BOOST_CHECK_EQUAL(b_diag.telemetry.softchip_fallbacks, 0u);
    // A corrupted packet must never be reported as a successful commit.
    BOOST_CHECK(!b.payload.fcs_pass);
    BOOST_CHECK(b.status != openuwb::hrp::rx::DemodStatus::Success);
    BOOST_CHECK_EQUAL(b.ns_sfd.sfd_start_chip, a.ns_sfd.sfd_start_chip);
}

BOOST_AUTO_TEST_CASE(fused_cmf_option_implies_prefix_path)
{
    Packet packet(32, 10);
    // The fused option alone selects the SYNC/SFD/PHR prefix and must not run
    // the legacy full soft-chip stream first.
    openuwb::hrp::rx::BurstDemodulator fast(
        rx_config(10, false, false, false,
                  0),
        packet.iq.size());
    openuwb::hrp::rx::DemodDiagnostics r_diag;
    const auto r = fast.run(packet.iq.data(), packet.iq.size(), 51,
                            Packet::seed, packet.sync, &r_diag);
    BOOST_REQUIRE_EQUAL(int(r.status), int(openuwb::hrp::rx::DemodStatus::Success));
    BOOST_CHECK(r.payload.fcs_pass);
    BOOST_CHECK(r.payload.bytes == packet.wire);
    BOOST_CHECK_EQUAL(r_diag.telemetry.payload_bpm_attempts, 1u);
    BOOST_CHECK_EQUAL(r.cir.extended_chip_count, 0u);
}

BOOST_AUTO_TEST_CASE(r1_non_last_candidate_max_offset_bounds_check)
{
    std::vector<cf> rx(1024, cf(1.0f, 0.0f));
    std::vector<cf> taps(38, cf(1.0f, 0.0f));
    std::vector<int8_t> pn(64, 1);
    Metrics2 out;
    BpmCorrelatorWorkspace scratch;
    const DdPllConfig pll{};
    const BpmFieldSpec spec{1, 64, 512, 0};

    // With n = 164, half 1 requires 804 samples. Must return false.
    BOOST_CHECK(!correlate_bpm_field(
        rx.data(), 164, taps.data(), 38, 37, 2.0, spec, pn.data(), 1,
        cf(1.0f, 0.0f), 0.0, pll, out, scratch, nullptr, false, nullptr, 0));

    // With n = 804, all halves fit. Must return true.
    BOOST_CHECK(correlate_bpm_field(
        rx.data(), 804, taps.data(), 38, 37, 2.0, spec, pn.data(), 1,
        cf(1.0f, 0.0f), 0.0, pll, out, scratch, nullptr, false, nullptr, 0));
}

BOOST_AUTO_TEST_CASE(r1_burst_crossing_symbol_boundary)
{
    std::vector<cf> rx(2048, cf(1.0f, 0.0f));
    std::vector<cf> taps(38, cf(1.0f, 0.0f));
    std::vector<int8_t> pn(64, 1);
    Metrics2 out;
    BpmCorrelatorWorkspace scratch;
    const DdPllConfig pll{};

    // Odd chips_per_symbol is rejected cleanly.
    BOOST_CHECK(!correlate_bpm_field(
        rx.data(), rx.size(), taps.data(), 38, 37, 2.0,
        BpmFieldSpec{1, 64, 513, 0}, pn.data(), 1, cf(1.0f, 0.0f),
        0.0, pll, out, scratch, nullptr, false, nullptr, 0));
}

BOOST_AUTO_TEST_CASE(r2_fir_diag_iq_boundary_and_short_by_one)
{
    // R2: test diagnose_softchip_fir_segments right boundary and out-of-bounds isolation.
    std::vector<cf> rx(64, cf(1.0f, 0.0f));
    std::vector<cf> taps(38, cf(1.0f, 0.0f));
    openuwb::hrp::rx::NsSfdResult ns_sfd;
    ns_sfd.ok = true;
    ns_sfd.sfd_start_chip = 0;
    ns_sfd.sfd_end_chip = 0;
    openuwb::hrp::rx::PhrResult phr;
    phr.ok = true;
    std::vector<cf> work;
    openuwb::hrp::rx::detail::SoftFirSegments seg;

    // Case 1: total_chips=1, tap_count=38, chip_start=37, spc=2.
    // For chip 0: p = 37, fwd = 37, win = 0.
    // win + tap_count = 38.
    // When n = 38 (exact boundary):
    BOOST_REQUIRE(openuwb::hrp::rx::detail::diagnose_softchip_fir_segments(
        rx.data(), 38, taps.data(), 38, 37, 1, 2.0, ns_sfd, phr, 0, work, seg));
    BOOST_CHECK_EQUAL(work[0], cf(38.0f, 0.0f));

    // Changing rx[38] (which is outside n=38) must not change the result with n=38.
    rx[38] = cf(999.0f, 999.0f);
    BOOST_REQUIRE(openuwb::hrp::rx::detail::diagnose_softchip_fir_segments(
        rx.data(), 38, taps.data(), 38, 37, 1, 2.0, ns_sfd, phr, 0, work, seg));
    BOOST_CHECK_EQUAL(work[0], cf(38.0f, 0.0f));

    // When n = 37 (short by 1 sample):
    // win + tap_count = 38 > 37, falls back safely to scalar_dot which only sums 37 taps (0..36).
    BOOST_REQUIRE(openuwb::hrp::rx::detail::diagnose_softchip_fir_segments(
        rx.data(), 37, taps.data(), 38, 37, 1, 2.0, ns_sfd, phr, 0, work, seg));
    BOOST_CHECK_EQUAL(work[0], cf(37.0f, 0.0f));

    // Changing rx[37] (outside n=37) must not change the result with n=37.
    rx[37] = cf(777.0f, 777.0f);
    BOOST_REQUIRE(openuwb::hrp::rx::detail::diagnose_softchip_fir_segments(
        rx.data(), 37, taps.data(), 38, 37, 1, 2.0, ns_sfd, phr, 0, work, seg));
    BOOST_CHECK_EQUAL(work[0], cf(37.0f, 0.0f));

    // Case 2: Counterexample from review doc:
    // 38 taps, chip_start=37, spc=2, total_chips=10, n=40. Physical allocation 56.
    std::vector<cf> rx_buf(56, cf(1.0f, 0.0f));
    std::vector<cf> work1, work2;
    openuwb::hrp::rx::detail::SoftFirSegments seg1, seg2;
    BOOST_REQUIRE(openuwb::hrp::rx::detail::diagnose_softchip_fir_segments(
        rx_buf.data(), 40, taps.data(), 38, 37, 10, 2.0, ns_sfd, phr, 0, work1, seg1));

    // Modify samples beyond n=40:
    for (size_t i = 40; i < 56; ++i)
        rx_buf[i] = cf(100.0f, -50.0f);
    BOOST_REQUIRE(openuwb::hrp::rx::detail::diagnose_softchip_fir_segments(
        rx_buf.data(), 40, taps.data(), 38, 37, 10, 2.0, ns_sfd, phr, 0, work2, seg2));

    BOOST_REQUIRE_EQUAL(work1.size(), work2.size());
    for (size_t i = 0; i < work1.size(); ++i) {
        BOOST_CHECK_EQUAL(work1[i], work2[i]);
    }
}

// ---------------------------------------------------------------------------
// Task 1 — decide_bpm_soft() equivalence.
//
// The soft twin must reproduce decide_bpm()'s hard decisions bit-for-bit and
// bprf_demod_soft()'s LLRs *exactly* (no tolerance): with +/-1 spreading and
// +/-1 polarity every product is exact, so the two accumulation orders agree
// bitwise.  The metrics are built from a random soft-chip stream with the same
// four candidate offsets the kernel uses, over every supported code/polarity.
// ---------------------------------------------------------------------------
// Task 4.2 — high-SNR regression: the fused path must produce the exact wire
// bytes, and the unchanged hard attempt alone must already decode them.  That
// second assertion is what proves the in-place soft retry is never entered on
// a clean packet (so the high-SNR cost and output are unchanged).
// ---------------------------------------------------------------------------
BOOST_AUTO_TEST_CASE(fused_cmf_high_snr_psdu_matches_hard_baseline)
{
    for (const auto& spec : { std::pair<size_t, size_t>{ 32, 10 },
                             std::pair<size_t, size_t>{ 127, 9 } }) {
        Packet packet(spec.first, spec.second);
        auto profile = openuwb::hrp::rx::DemodConfig::Default();
        profile.frame.code_index = spec.second;
        profile.timing.search_margin = 256;
        profile.timing.coarse_stride = 1;
        openuwb::hrp::rx::DemodScratch scratch;
        scratch.reserve(packet.iq.size());
        openuwb::hrp::rx::DemodDiagnostics r_diag;
        const auto r = openuwb::hrp::rx::demodulate_burst(
            packet.iq.data(), packet.iq.size(), profile, 71, Packet::seed, 0,
            packet.sync, scratch, &r_diag);
        BOOST_REQUIRE_EQUAL(int(r.status), int(openuwb::hrp::rx::DemodStatus::Success));
        BOOST_REQUIRE(r.payload.fcs_pass);
        BOOST_CHECK(r.payload.bytes == packet.wire);
        BOOST_CHECK_EQUAL(r_diag.telemetry.payload_bpm_attempts, 1u);
        BOOST_CHECK_EQUAL(r_diag.telemetry.payload_bpm_fallbacks, 0u);
        BOOST_CHECK_EQUAL(r_diag.telemetry.softchip_fallbacks, 0u);
        BOOST_CHECK_EQUAL(r_diag.telemetry.phr_bpm_fallbacks, 0u);

        // Hard-only baseline from the SAME four signed metrics the fused kernel
        // produced.  If this passes, the soft retry was not needed and the
        // early return in decode_payload_field() was taken.
        BOOST_REQUIRE(scratch.bpm_phr.decisions_valid);
        BOOST_REQUIRE_EQUAL(scratch.bpm_phr.g0.size(), size_t(21));
        BOOST_REQUIRE(scratch.bpm_phr.metrics2_valid);
        BOOST_REQUIRE(scratch.bpm_payload.metrics2_valid);
        const auto& m0 = scratch.bpm_payload.metrics2.m0;
        const auto& m1 = scratch.bpm_payload.metrics2.m1;
        const size_t nsym = m0.size();
        std::vector<int8_t> g0(nsym), g1(nsym);
        for (size_t s = 0; s < nsym; ++s) {
            g0[s] = (std::abs(m0[s]) >= std::abs(m1[s])) ? 0 : 1;
            const float best = (g0[s] == 0) ? m0[s] : m1[s];
            g1[s] = (best < 0.0f) ? 1 : 0;
        }
        openuwb::hrp::rx::PayloadResult hard;
        const size_t psdu_bits = static_cast<size_t>(r.phr.psdu_length) * 8;
        BOOST_REQUIRE(openuwb::hrp::rx::detail::decode_payload_hard(
            scratch.bpm_phr.g0, scratch.bpm_phr.g1, g0, g1, psdu_bits,
            hard));
        BOOST_CHECK(hard.fcs_pass);
        BOOST_CHECK(hard.bytes == packet.wire);
        BOOST_CHECK(hard.bytes == r.payload.bytes);
        BOOST_CHECK(hard.bits == r.payload.bits);
        BOOST_CHECK_EQUAL(hard.received_fcs, r.payload.received_fcs);
        BOOST_CHECK_EQUAL(hard.calculated_fcs, r.payload.calculated_fcs);

        // The M4 bi-orthogonal soft path on the same metrics must agree
        // byte-for-byte as well.
        openuwb::hrp::rx::PayloadResult soft;
        BOOST_REQUIRE(openuwb::hrp::rx::detail::decode_payload_biorth_soft(
            scratch.bpm_phr.metrics2.m0.data(),
            scratch.bpm_phr.metrics2.m1.data(),
            m0.data(), m1.data(), nsym, psdu_bits, soft, nullptr, nullptr,
            /*terminated=*/true, /*enable_clip=*/true));
        BOOST_CHECK(soft.fcs_pass);
        BOOST_CHECK(soft.bytes == packet.wire);
    }
}

// ---------------------------------------------------------------------------
// Task 4.3a — controlled hard-vs-soft measurement on the exact transmitted
// codeword.  The modulator's own encoder supplies the frame's coded bits, so
// the LLRs are synthesised around ground truth with a known noise level; no
// detector is involved and the comparison is deterministic given the seed.
// ---------------------------------------------------------------------------
BOOST_AUTO_TEST_CASE(fused_cmf_soft_llr_rescues_hard_viterbi_failure)
{
    Packet packet(127, 9);
    const int8_t* sfd = nullptr;
    size_t n_sfd = 0;
    BOOST_REQUIRE(openuwb::hrp::tx::detail::sfd_lookup(packet.cfg.sfd_mode, sfd, n_sfd));
    openuwb::hrp::tx::ModScratch mod_scratch;
    openuwb::hrp::tx::detail::CodedGeometry geom;
    BOOST_REQUIRE(openuwb::hrp::tx::detail::encode_hrp_packet(
        packet.wire.data(), packet.wire.size(), packet.cfg, mod_scratch, sfd,
        n_sfd, geom));

    const size_t psdu_bits = packet.wire.size() * 8;
    BOOST_REQUIRE_EQUAL(geom.nsym, psdu_bits + 48 * ((psdu_bits + 329) / 330));
    BOOST_REQUIRE_EQUAL(geom.n_enc_sym, size_t(21) + geom.nsym);
    BOOST_REQUIRE_EQUAL(mod_scratch.g0.size(), geom.n_enc_sym);
    BOOST_REQUIRE_EQUAL(mod_scratch.g1.size(), geom.n_enc_sym);

    std::mt19937 rng(4242);
    std::normal_distribution<float> nd(0.0f, 1.0f);
    size_t total_hard = 0, total_soft = 0, total_rescued = 0;
    const size_t kTrials = 200;

    for (float sigma : { 0.35f, 0.40f, 0.45f, 0.50f, 0.55f, 0.60f }) {
        size_t hard_ok = 0, soft_ok = 0, rescued = 0;
        for (size_t trial = 0; trial < kTrials; ++trial) {
            std::vector<float> m0(geom.n_enc_sym), m1(geom.n_enc_sym);
            for (size_t s = 0; s < geom.n_enc_sym; ++s) {
                const float pol = mod_scratch.g1[s] ? -1.0f : 1.0f;
                m0[s] = (mod_scratch.g0[s] == 0 ? pol : 0.0f) + sigma * nd(rng);
                m1[s] = (mod_scratch.g0[s] == 1 ? pol : 0.0f) + sigma * nd(rng);
            }
            std::vector<int8_t> h0(geom.n_enc_sym), h1(geom.n_enc_sym);
            for (size_t s = 0; s < geom.n_enc_sym; ++s) {
                h0[s] = (std::abs(m0[s]) >= std::abs(m1[s])) ? 0 : 1;
                const float best = (h0[s] == 0) ? m0[s] : m1[s];
                h1[s] = (best < 0.0f) ? 1 : 0;
            }
            const std::vector<int8_t> h0p(h0.begin(), h0.begin() + 21);
            const std::vector<int8_t> h1p(h1.begin(), h1.begin() + 21);
            const std::vector<int8_t> h0d(h0.begin() + 21, h0.end());
            const std::vector<int8_t> h1d(h1.begin() + 21, h1.end());

            openuwb::hrp::rx::PayloadResult hard, soft;
            const bool hd = openuwb::hrp::rx::detail::decode_payload_hard(
                h0p, h1p, h0d, h1d, psdu_bits, hard);
            const bool sd = openuwb::hrp::rx::detail::decode_payload_biorth_soft(
                m0.data(), m1.data(), m0.data() + 21, m1.data() + 21,
                geom.nsym, psdu_bits, soft, nullptr, nullptr,
                /*terminated=*/true, /*enable_clip=*/false);
            const bool hpass = hd && hard.fcs_pass;
            const bool spass = sd && soft.fcs_pass;
            hard_ok += hpass ? 1 : 0;
            soft_ok += spass ? 1 : 0;
            if (!hpass && spass) {
                ++rescued;
                BOOST_CHECK(soft.bytes == packet.wire);
            }
        }
        BOOST_TEST_MESSAGE("LLR sweep sigma=" << sigma << " hard=" << hard_ok
                           << "/" << kTrials << " soft=" << soft_ok << "/"
                           << kTrials << " rescued=" << rescued);
        BOOST_CHECK_GE(soft_ok, hard_ok);
        total_hard += hard_ok;
        total_soft += soft_ok;
        total_rescued += rescued;
    }
    BOOST_TEST_MESSAGE("LLR sweep totals: hard=" << total_hard << "/"
                       << 6 * kTrials << " soft=" << total_soft << "/"
                       << 6 * kTrials << " rescued=" << total_rescued);
    BOOST_CHECK_GT(total_rescued, size_t(0));
}

// ---------------------------------------------------------------------------
// Task 4.3b — end-to-end: a noisy frame the hard attempt cannot decode must
// still be committed by the in-place soft retry, without entering the ~15 ms
// full-stream softchip_fallbacks path.
//
// The hard-only counterfactual is taken from the SAME four signed metrics the
// fused kernel produced for that packet (decide_bpm + decode_payload_hard), so
// the comparison is on identical inputs rather than on a second noisy run.
// ---------------------------------------------------------------------------
BOOST_AUTO_TEST_CASE(fused_cmf_soft_retry_decodes_without_stream_fallback)
{
    Packet packet(127, 9);
    const size_t psdu_bits = packet.wire.size() * 8;
    std::mt19937 rng(20261117);
    std::normal_distribution<float> nd(0.0f, 1.0f);

    size_t committed = 0, hard_only_ok = 0, rescued = 0;
    for (float sigma : { 0.165f, 0.170f, 0.175f, 0.180f, 0.185f, 0.190f, 0.195f }) {
        size_t s_committed = 0, s_hard = 0, s_rescued = 0, s_phrfail = 0, s_other = 0;
        for (int trial = 0; trial < 20; ++trial) {
            std::vector<cf> noisy = packet.iq;
            for (auto& v : noisy)
                v += cf(sigma * nd(rng), sigma * nd(rng));

            auto profile = openuwb::hrp::rx::DemodConfig::Default();
            profile.frame.code_index = 9;
            profile.timing.search_margin = 256;
            profile.timing.coarse_stride = 1;
            openuwb::hrp::rx::DemodScratch scratch;
            scratch.reserve(noisy.size());
            openuwb::hrp::rx::DemodDiagnostics r_diag;
            const auto r = openuwb::hrp::rx::demodulate_burst(
                noisy.data(), noisy.size(), profile, 81, Packet::seed, 0,
                packet.sync, scratch, &r_diag);
            BOOST_TEST_MESSAGE("probe sigma=" << sigma << " trial=" << trial
                << " status=" << int(r.status) << " phr_ok=" << r.phr.ok
                << " len=" << r.phr.psdu_length
                << " secded=" << r.phr.secded_corrected
                << " uncorr=" << r.phr.secded_uncorrectable
                << " fcs=" << r.payload.fcs_pass
                << " fused_fb=" << r_diag.telemetry.payload_bpm_fallbacks
                << " soft_fb=" << r_diag.telemetry.softchip_fallbacks);
            if (!r.payload.fcs_pass) {
                if (!r.phr.ok) ++s_phrfail; else ++s_other;
                continue;
            }
            ++committed;
            ++s_committed;
            BOOST_CHECK(r.payload.bytes == packet.wire);
            BOOST_CHECK_EQUAL(r_diag.telemetry.softchip_fallbacks, 0u);
            BOOST_CHECK_EQUAL(r_diag.telemetry.payload_bpm_fallbacks, 0u);
            if (!scratch.bpm_phr.decisions_valid ||
                scratch.bpm_phr.g0.size() != 21)
                continue;

            const auto& ma = scratch.bpm_payload.metrics2.m0;
            const auto& mb = scratch.bpm_payload.metrics2.m1;
            std::vector<int8_t> g0(ma.size()), g1(ma.size());
            for (size_t s = 0; s < ma.size(); ++s) {
                g0[s] = (std::abs(ma[s]) >= std::abs(mb[s])) ? 0 : 1;
                const float best = (g0[s] == 0) ? ma[s] : mb[s];
                g1[s] = (best < 0.0f) ? 1 : 0;
            }
            openuwb::hrp::rx::PayloadResult hard;
            const bool hd = openuwb::hrp::rx::detail::decode_payload_hard(
                scratch.bpm_phr.g0, scratch.bpm_phr.g1, g0, g1,
                psdu_bits, hard);
            if (hd && hard.fcs_pass) {
                ++hard_only_ok;
                ++s_hard;
            } else {
                ++rescued;
                ++s_rescued;
                BOOST_TEST_MESSAGE("soft rescue at sigma=" << sigma
                                   << " trial=" << trial);
            }
        }
        BOOST_TEST_MESSAGE("end-to-end AWGN sigma=" << sigma
                           << " committed=" << s_committed << "/20 hard_only="
                           << s_hard << " rescued=" << s_rescued
                           << " phr_fail=" << s_phrfail << " other=" << s_other);
    }
    BOOST_TEST_MESSAGE("end-to-end AWGN: committed=" << committed
                       << " hard_only_ok=" << hard_only_ok
                       << " soft_rescued=" << rescued);
    BOOST_CHECK_GT(committed, size_t(0));
    // The soft retry must not have made anything worse: every committed packet
    // is either a hard success or a genuine soft rescue.
    BOOST_CHECK_EQUAL(committed, hard_only_ok + rescued);
}

// ---------------------------------------------------------------------------
// Step 2 — failure-only CL-3 Trellis-Merge Chase + RS(63,55) erasure rescue.
// Injects 6 isolated coded-symbol perturbations into one RS block so that
// single-pass vitdec_cl3_soft() leaves >4 symbol errors (uncorrectable by
// standard RS), verifies decode_payload_soft() rescues the exact wire bytes
// with CRC pass, and verifies 100 random noise LLR streams produce 0 false CRCs.
// ---------------------------------------------------------------------------
BOOST_AUTO_TEST_CASE(fused_cmf_trellis_chase_and_rs_erasure_rescue)
{
    Packet packet(127, 9);
    const int8_t* sfd = nullptr;
    size_t n_sfd = 0;
    BOOST_REQUIRE(openuwb::hrp::tx::detail::sfd_lookup(packet.cfg.sfd_mode, sfd, n_sfd));
    openuwb::hrp::tx::ModScratch mod_scratch;
    openuwb::hrp::tx::detail::CodedGeometry geom;
    BOOST_REQUIRE(openuwb::hrp::tx::detail::encode_hrp_packet(
        packet.wire.data(), packet.wire.size(), packet.cfg, mod_scratch, sfd,
        n_sfd, geom));

    const size_t total = geom.n_enc_sym;
    const size_t nsym = geom.nsym;
    const size_t psdu_bits = packet.wire.size() * 8;
    std::vector<float> m0p(21), m1p(21), m0(nsym), m1(nsym);
    for (size_t s = 0; s < 21; ++s) {
        const float pol = mod_scratch.g1[s] ? -1.0f : 1.0f;
        m0p[s] = (mod_scratch.g0[s] == 0) ? pol : 0.0f;
        m1p[s] = (mod_scratch.g0[s] == 1) ? pol : 0.0f;
    }
    for (size_t s = 0; s < nsym; ++s) {
        const float pol = mod_scratch.g1[21 + s] ? -1.0f : 1.0f;
        m0[s] = (mod_scratch.g0[21 + s] == 0) ? pol : 0.0f;
        m1[s] = (mod_scratch.g0[21 + s] == 1) ? pol : 0.0f;
    }

    // Perturb 6 isolated 3-symbol spans inside RS block 0 with low-confidence
    // inverted bi-orthogonal metrics: enough to force >4 decoded RS symbol
    // errors in single-pass vitdec_cl3_biorth() while keeping rescue_payload_biorth()
    // within reach.
    std::vector<float> mod0 = m0, mod1 = m1;
    for (int k = 0; k < 6; ++k) {
        const size_t base = 30 + size_t(k) * 48;
        for (size_t d = 0; d < 3 && base + d < mod0.size(); ++d) {
            mod0[base + d] = -mod0[base + d] * 0.55f;
            mod1[base + d] = -mod1[base + d] * 0.55f;
        }
    }

    // Baseline single-pass biorth Viterbi + hard RS must not pass FCS on this block.
    std::vector<float> j0(total), j1(total);
    std::copy(m0p.begin(), m0p.end(), j0.begin());
    std::copy(m1p.begin(), m1p.end(), j1.begin());
    std::copy(mod0.begin(), mod0.end(), j0.begin() + 21);
    std::copy(mod1.begin(), mod1.end(), j1.begin() + 21);
    std::vector<int8_t> sp_dec;
    openuwb::hrp::rx::detail::vitdec_cl3_biorth(j0.data(), j1.data(), total, sp_dec, true);
    std::vector<int8_t> sp_cw(sp_dec.begin() + 19,
                              sp_dec.begin() + (total - 2));
    openuwb::hrp::rx::PayloadResult sp_pay;
    const bool sp_rs_ok =
        openuwb::hrp::rx::detail::finish_rs_crc_payload(sp_cw, psdu_bits, sp_pay);
    BOOST_CHECK(!(sp_rs_ok && sp_pay.fcs_pass));

    // decode_payload_biorth_soft() must rescue the exact wire bytes via rescue_payload_biorth().
    openuwb::hrp::rx::PayloadResult rescued;
    BOOST_REQUIRE(openuwb::hrp::rx::detail::decode_payload_biorth_soft(
        m0p.data(), m1p.data(), mod0.data(), mod1.data(), nsym, psdu_bits,
        rescued, nullptr, nullptr, /*terminated=*/true, /*enable_clip=*/false));
    BOOST_CHECK(rescued.fcs_pass);
    BOOST_CHECK(rescued.bytes == packet.wire);

    // Pure-noise metrics must produce zero false CRC passes.
    std::mt19937 rng(20261117);
    std::normal_distribution<float> nd(0.0f, 1.0f);
    std::vector<float> nm0p(21), nm1p(21), nm0(nsym), nm1(nsym);
    size_t false_crc = 0;
    for (int trial = 0; trial < 100; ++trial) {
        for (float& x : nm0p) x = nd(rng);
        for (float& x : nm1p) x = nd(rng);
        for (float& x : nm0) x = nd(rng);
        for (float& x : nm1) x = nd(rng);
        openuwb::hrp::rx::PayloadResult nres;
        if (openuwb::hrp::rx::detail::decode_payload_biorth_soft(
                nm0p.data(), nm1p.data(), nm0.data(), nm1.data(), nsym,
                psdu_bits, nres, nullptr, nullptr, /*terminated=*/true,
                /*enable_clip=*/true) &&
            nres.fcs_pass) {
            ++false_crc;
        }
    }
    BOOST_CHECK_EQUAL(false_crc, size_t(0));
}

// ---------------------------------------------------------------------------
// Exact-CFO fused payload kernel: correlate_payload_fused_cfo().
//
// Reference: derotate the raw buffer sample by sample with the production
// scalar derotator (phase origin = rx[0]) and then run the untouched legacy
// correlate_payload().  This is the exact contract of the new entry, so both
// the raw complex metric and the signed metric are compared element-wise, and
// the hard BPM decisions must agree 100%.
// ---------------------------------------------------------------------------
namespace {

constexpr double kQaSampleRate = 998.4e6;
constexpr double kQaTwoPi = 6.283185307179586476925286766559;
constexpr int64_t kQaChipStart = 37;
constexpr int64_t kQaPayloadStart = 100;

struct FusedCfoInput {
    std::vector<cf> rx;
    std::vector<cf> taps;
    std::vector<int8_t> pn;
    cf rot{ 1.0f, 0.0f };
    size_t symbols = 0;
};

// Sized so that the furthest candidate window (chip offset 40 = sample 80) plus
// the 52-point template of the last symbol is readable, with slack.
FusedCfoInput make_fused_cfo_input(size_t symbols,
                                   size_t tap_count,
                                   uint32_t seed,
                                   int64_t chip_start = kQaChipStart,
                                   int64_t payload_start = kQaPayloadStart)
{
    FusedCfoInput in;
    in.symbols = symbols;
    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> dist(-1.0f, 1.0f);
    const size_t base0 =
        static_cast<size_t>(chip_start + payload_start * 2 -
                            static_cast<int64_t>(tap_count) + 1);
    const size_t needed = base0 + (symbols - 1) * 128 + 80 +
                          (tap_count + 14) + 64;
    in.rx.resize(needed);
    for (auto& x : in.rx)
        x = cf(dist(rng), dist(rng));
    in.taps.resize(tap_count);
    for (auto& h : in.taps)
        h = cf(dist(rng), dist(rng));
    in.pn.resize(symbols * kChipsPerBurst);
    for (auto& a : in.pn)
        a = (dist(rng) < 0.0f) ? int8_t(-1) : int8_t(1);
    const float ang = dist(rng) * 3.0f;
    in.rot = cf(std::cos(ang), std::sin(ang));
    return in;
}

struct CfoDiff {
    double max_abs_signed = 0.0;
    double max_abs_complex = 0.0;
    double max_ref = 0.0;
    size_t decision_mismatch = 0;
    size_t decisions = 0;
};

// Compare the fused-CFO entry against derotate + legacy correlate_payload for
// one (tap_count, cfo, polarity, alignment) combination.
bool compare_fused_cfo(const FusedCfoInput& in,
                       size_t tap_count,
                       double cfo_hz,
                       int8_t pol,
                       bool unaligned,
                       CfoDiff& diff)
{
    const double w = kQaTwoPi * cfo_hz / kQaSampleRate;

    std::vector<cf> shifted;
    const cf* rx_ptr = in.rx.data();
    if (unaligned) {
        shifted.resize(in.rx.size() + 1);
        shifted[0] = cf(0.0f, 0.0f);
        std::copy(in.rx.begin(), in.rx.end(), shifted.begin() + 1);
        rx_ptr = shifted.data() + 1;
    }

    std::vector<cf> derotated(in.rx.size());
    for (size_t i = 0; i < in.rx.size(); ++i) {
        const double ph = -w * static_cast<double>(i);
        const float c = static_cast<float>(std::cos(ph));
        const float s = static_cast<float>(std::sin(ph));
        derotated[i] = cf(rx_ptr[i].real() * c - rx_ptr[i].imag() * s,
                          rx_ptr[i].real() * s + rx_ptr[i].imag() * c);
    }

    Metrics2 reference;
    Metrics2 fused;
    BpmCorrelatorWorkspace scratch_ref;
    BpmCorrelatorWorkspace scratch_fused;
    const DdPllConfig pll{};
    const auto spec = BpmFieldSpec::Payload(kQaPayloadStart, in.symbols);
    if (!correlate_bpm_field(
            derotated.data(), derotated.size(), in.taps.data(), tap_count,
            kQaChipStart, 2.0, spec, in.pn.data(), pol, in.rot, 0.0, pll,
            reference, scratch_ref, nullptr, true, nullptr, 0))
        return false;
    if (!correlate_bpm_field(
            rx_ptr, in.rx.size(), in.taps.data(), tap_count, kQaChipStart, 2.0,
            spec, in.pn.data(), pol, in.rot, w, pll, fused, scratch_fused,
            nullptr, true, nullptr, 0))
        return false;

    diff = CfoDiff{};
    if (reference.m0.size() != in.symbols || fused.m0.size() != in.symbols ||
        fused.z0.size() != in.symbols)
        return false;
    diff.decisions = in.symbols;
    for (size_t s = 0; s < in.symbols; ++s) {
        diff.max_abs_signed = std::max(
            diff.max_abs_signed,
            std::max(static_cast<double>(std::abs(fused.m0[s] - reference.m0[s])),
                     static_cast<double>(std::abs(fused.m1[s] - reference.m1[s]))));
        diff.max_abs_complex = std::max(
            diff.max_abs_complex,
            std::max(static_cast<double>(std::abs(fused.z0[s] - reference.z0[s])),
                     static_cast<double>(std::abs(fused.z1[s] - reference.z1[s]))));
        diff.max_ref = std::max(
            diff.max_ref,
            std::max(std::max(static_cast<double>(std::abs(reference.m0[s])),
                              static_cast<double>(std::abs(reference.m1[s]))),
                     std::max(static_cast<double>(std::abs(reference.z0[s])),
                              static_cast<double>(std::abs(reference.z1[s])))));
        const int g0_r = (std::abs(reference.m0[s]) >= std::abs(reference.m1[s])) ? 0 : 1;
        const int g0_f = (std::abs(fused.m0[s]) >= std::abs(fused.m1[s])) ? 0 : 1;
        const float b_r = (g0_r == 0) ? reference.m0[s] : reference.m1[s];
        const float b_f = (g0_f == 0) ? fused.m0[s] : fused.m1[s];
        const int g1_r = (b_r < 0.0f) ? 1 : 0;
        const int g1_f = (b_f < 0.0f) ? 1 : 0;
        if (g0_r != g0_f || g1_r != g1_f)
            ++diff.decision_mismatch;
    }
    return true;
}

} // namespace

BOOST_AUTO_TEST_CASE(fused_cfo_matches_derotate_then_correlate)
{
    double max_abs_signed = 0.0;
    double max_abs_complex = 0.0;
    double max_ref = 0.0;
    size_t decisions = 0;
    size_t mismatched = 0;
    size_t combinations = 0;

    struct Spec {
        size_t symbols;
        int64_t chip_start;
        int64_t payload_start;
    };
    const Spec specs[] = { { 1, kQaChipStart, kQaPayloadStart },
                           { 64, kQaChipStart, kQaPayloadStart },
                           { 65, 13, 900 },
                           { 1300, kQaChipStart, kQaPayloadStart } };

    for (const auto& spec : specs) {
        const FusedCfoInput in =
            make_fused_cfo_input(spec.symbols, kTap, 7717 + spec.symbols,
                                 spec.chip_start, spec.payload_start);
        for (double cfo_hz : { 0.0, 1000.0, 10000.0, 40000.0 }) {
            for (int8_t pol : { int8_t(1), int8_t(-1) }) {
                for (bool unaligned : { false, true }) {
                    CfoDiff d;
                    BOOST_REQUIRE(compare_fused_cfo(in, kTap, cfo_hz, pol,
                                                    unaligned, d));
                    BOOST_TEST_MESSAGE(
                        "fused_cfo symbols=" << spec.symbols << " cfo="
                        << cfo_hz << " pol=" << int(pol) << " unaligned="
                        << unaligned << " abs_signed=" << d.max_abs_signed
                        << " abs_complex=" << d.max_abs_complex
                        << " ref=" << d.max_ref
                        << " mismatched=" << d.decision_mismatch << "/"
                        << d.decisions);
                    BOOST_CHECK_EQUAL(d.decision_mismatch, size_t(0));
                    max_abs_signed = std::max(max_abs_signed, d.max_abs_signed);
                    max_abs_complex =
                        std::max(max_abs_complex, d.max_abs_complex);
                    max_ref = std::max(max_ref, d.max_ref);
                    decisions += d.decisions;
                    mismatched += d.decision_mismatch;
                    ++combinations;
                }
            }
        }
    }

    BOOST_TEST_MESSAGE("fused_cfo overall: combinations="
                       << combinations << " max_abs_signed=" << max_abs_signed
                       << " max_abs_complex=" << max_abs_complex
                       << " max_ref=" << max_ref
                       << " max_rel=" << (max_abs_signed / std::max(max_ref, 1e-12))
                       << " decision_mismatch=" << mismatched << "/"
                       << decisions);
    // Exact CFO fusion (no approximation): only float accumulation order
    // differs.  Absolute and relative error must both stay below 1e-5.
    BOOST_CHECK_LT(max_abs_signed, 1e-5);
    BOOST_CHECK_LT(max_abs_complex, 1e-5);
    BOOST_CHECK_LT(max_abs_signed / std::max(max_ref, 1e-12), 1e-5);
    BOOST_CHECK_LT(max_abs_complex / std::max(max_ref, 1e-12), 1e-5);
    BOOST_CHECK_EQUAL(mismatched, size_t(0));
}

BOOST_AUTO_TEST_CASE(fused_cfo_large_window_offset_phase_anchoring)
{
    // A large chip_start pushes the window phase argument into the hundreds of
    // radians and spans several kFusedPhaseAnchor re-anchor blocks, so the
    // double symbol ramp (not a float recurrence) is what keeps this exact.
    const FusedCfoInput in =
        make_fused_cfo_input(96, kTap, 606060, 1000003, 100);
    CfoDiff d;
    BOOST_REQUIRE(compare_fused_cfo(in, kTap, 40000.0, 1, false, d));
    BOOST_TEST_MESSAGE("fused_cfo large offset: abs_signed="
                       << d.max_abs_signed
                       << " abs_complex=" << d.max_abs_complex
                       << " ref=" << d.max_ref << " mismatch="
                       << d.decision_mismatch << "/" << d.decisions);
    BOOST_CHECK_LT(d.max_abs_signed, 1e-5);
    BOOST_CHECK_LT(d.max_abs_complex, 1e-5);
    BOOST_CHECK_EQUAL(d.decision_mismatch, size_t(0));
}

BOOST_AUTO_TEST_CASE(fused_cfo_generic_tap_counts)
{
    // 24 and 48 taps take the exact generic per-symbol template path, not the
    // 38-tap half-template LUT.
    double max_abs = 0.0;
    double max_ref = 0.0;
    size_t decisions = 0;
    size_t mismatched = 0;
    for (size_t tap_count : { size_t(24), size_t(48) }) {
        BOOST_REQUIRE_NE(tap_count, kTap);
        for (size_t symbols : { size_t(1), size_t(65) }) {
            const FusedCfoInput in = make_fused_cfo_input(
                symbols, tap_count, 4100 + 97 * tap_count + symbols);
            for (double cfo_hz : { 0.0, 10000.0, 40000.0 }) {
                for (int8_t pol : { int8_t(1), int8_t(-1) }) {
                    CfoDiff d;
                    BOOST_REQUIRE(compare_fused_cfo(in, tap_count, cfo_hz, pol,
                                                    true, d));
                    BOOST_TEST_MESSAGE("fused_cfo generic taps="
                                       << tap_count << " symbols=" << symbols
                                       << " cfo=" << cfo_hz
                                       << " pol=" << int(pol)
                                       << " abs_signed=" << d.max_abs_signed
                                       << " abs_complex=" << d.max_abs_complex
                                       << " ref=" << d.max_ref);
                    BOOST_CHECK_EQUAL(d.decision_mismatch, size_t(0));
                    max_abs = std::max(max_abs, std::max(d.max_abs_signed,
                                                         d.max_abs_complex));
                    max_ref = std::max(max_ref, d.max_ref);
                    decisions += d.decisions;
                    mismatched += d.decision_mismatch;
                }
            }
        }
    }
    BOOST_TEST_MESSAGE("fused_cfo generic overall: max_abs="
                       << max_abs << " max_ref=" << max_ref
                       << " max_rel=" << (max_abs / std::max(max_ref, 1e-12))
                       << " decision_mismatch=" << mismatched << "/"
                       << decisions);
    BOOST_CHECK_LT(max_abs, 1e-5);
    BOOST_CHECK_LT(max_abs / std::max(max_ref, 1e-12), 1e-5);
    BOOST_CHECK_EQUAL(mismatched, size_t(0));
}

BOOST_AUTO_TEST_CASE(fused_cfo_write_complex_flag)
{
    const FusedCfoInput in = make_fused_cfo_input(65, kTap, 90210);
    const double w = kQaTwoPi * 40000.0 / kQaSampleRate;
    Metrics2 with_complex;
    Metrics2 without_complex;
    BpmCorrelatorWorkspace scratch_a;
    BpmCorrelatorWorkspace scratch_b;
    const DdPllConfig pll{};
    const auto spec = BpmFieldSpec::Payload(kQaPayloadStart, in.symbols);
    BOOST_REQUIRE(correlate_bpm_field(
        in.rx.data(), in.rx.size(), in.taps.data(), kTap, kQaChipStart, 2.0,
        spec, in.pn.data(), 1, in.rot, w, pll, with_complex, scratch_a,
        nullptr, true, nullptr, 0));
    BOOST_REQUIRE(correlate_bpm_field(
        in.rx.data(), in.rx.size(), in.taps.data(), kTap, kQaChipStart, 2.0,
        spec, in.pn.data(), 1, in.rot, w, pll, without_complex, scratch_b,
        nullptr, false, nullptr, 0));

    BOOST_REQUIRE_EQUAL(with_complex.z0.size(), in.symbols);
    BOOST_REQUIRE_EQUAL(with_complex.z1.size(), in.symbols);
    BOOST_CHECK(without_complex.z0.empty());
    BOOST_CHECK(without_complex.z1.empty());
    BOOST_CHECK_EQUAL(without_complex.z0.capacity(), size_t(0));
    BOOST_REQUIRE_EQUAL(without_complex.m0.size(), in.symbols);
    BOOST_CHECK(with_complex.m0 == without_complex.m0);
    BOOST_CHECK(with_complex.m1 == without_complex.m1);

    Metrics2 fresh;
    BpmCorrelatorWorkspace scratch_c;
    BOOST_REQUIRE(correlate_bpm_field(
        in.rx.data(), in.rx.size(), in.taps.data(), kTap, kQaChipStart, 2.0,
        spec, in.pn.data(), 1, in.rot, w, pll, fresh, scratch_c, nullptr, false,
        nullptr, 0));
    BOOST_CHECK(fresh.m0 == with_complex.m0);
    BOOST_CHECK(fresh.m1 == with_complex.m1);
    BOOST_CHECK(fresh.z0.empty());
}

BOOST_AUTO_TEST_CASE(fused_cfo_timings_do_not_change_results)
{
    const FusedCfoInput in = make_fused_cfo_input(65, kTap, 555);
    const double w = kQaTwoPi * 10000.0 / kQaSampleRate;
    Metrics2 a, b;
    BpmCorrelatorWorkspace scratch_a, scratch_b;
    Timings timings;
    const DdPllConfig pll{};
    const auto spec = BpmFieldSpec::Payload(kQaPayloadStart, in.symbols);
    BOOST_REQUIRE(correlate_bpm_field(
        in.rx.data(), in.rx.size(), in.taps.data(), kTap, kQaChipStart, 2.0,
        spec, in.pn.data(), 1, in.rot, w, pll, a, scratch_a, nullptr, false,
        nullptr, 0));
    BOOST_REQUIRE(correlate_bpm_field(
        in.rx.data(), in.rx.size(), in.taps.data(), kTap, kQaChipStart, 2.0,
        spec, in.pn.data(), 1, in.rot, w, pll, b, scratch_b, &timings, false,
        nullptr, 0));
    BOOST_CHECK(a.m0 == b.m0);
    BOOST_CHECK(a.m1 == b.m1);
}

BOOST_AUTO_TEST_CASE(fused_cfo_rejects_unsupported_and_out_of_range)
{
    const FusedCfoInput in = make_fused_cfo_input(4, kTap, 31337);
    Metrics2 out;
    BpmCorrelatorWorkspace scratch;
    const DdPllConfig pll{};
    const cf* rx = in.rx.data();
    const size_t n = in.rx.size();
    const cf* h = in.taps.data();
    const int8_t* pn = in.pn.data();
    const double w = kQaTwoPi * 10000.0 / kQaSampleRate;

    auto call = [&](const cf* rx_p, size_t n_p, const cf* h_p, size_t taps,
                    int64_t chip_start, double spc, int64_t payload_start,
                    const int8_t* pn_p, size_t symbols, int8_t pol, double cfo) {
        return correlate_bpm_field(
            rx_p, n_p, h_p, taps, chip_start, spc,
            BpmFieldSpec::Payload(payload_start, symbols), pn_p, pol,
            in.rot, cfo, pll, out, scratch, nullptr, false, nullptr, 0);
    };

    BOOST_CHECK(!call(nullptr, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, pn, in.symbols, 1, w));
    BOOST_CHECK(!call(rx, n, nullptr, kTap, kQaChipStart, 2.0, kQaPayloadStart, pn, in.symbols, 1, w));
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, nullptr, in.symbols, 1, w));
    BOOST_CHECK(!call(rx, n, h, 0, kQaChipStart, 2.0, kQaPayloadStart, pn, in.symbols, 1, w));
    BOOST_CHECK(!call(rx, n, h, kMaxTapCount + 1, kQaChipStart, 2.0, kQaPayloadStart, pn, in.symbols, 1, w));
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 1.0, kQaPayloadStart, pn, in.symbols, 1, w));
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 4.0, kQaPayloadStart, pn, in.symbols, 1, w));
    BOOST_CHECK(!call(rx, n, h, kTap, -1, 2.0, kQaPayloadStart, pn, in.symbols, 1, w));
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 2.0, -1, pn, in.symbols, 1, w));
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, pn, 0, 1, w));
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, pn, in.symbols, 0, w));
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, pn, in.symbols, 1, std::nan("")));
    BOOST_CHECK(!call(rx, n, h, kTap, 0, 2.0, 0, pn, in.symbols, 1, w));

    const size_t len = kTap + 14;
    const int64_t base0 = kQaChipStart + kQaPayloadStart * 2 - kTap + 1;
    const size_t needed = static_cast<size_t>(
        base0 + static_cast<int64_t>(in.symbols - 1) * 128 + 80 +
        static_cast<int64_t>(len));
    BOOST_REQUIRE_LE(needed, in.rx.size());
    BOOST_CHECK(call(rx, needed, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, pn, in.symbols, 1, w));
    BOOST_CHECK(!call(rx, needed - 1, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, pn, in.symbols, 1, w));
    std::array<cf, 48> wide_taps{};
    std::copy(in.taps.begin(), in.taps.end(), wide_taps.begin());
    BOOST_CHECK(call(rx, needed, wide_taps.data(), wide_taps.size(), kQaChipStart,
                     2.0, kQaPayloadStart, pn, in.symbols, 1, w));
    BOOST_CHECK(!call(rx, needed - 1, wide_taps.data(), wide_taps.size(), kQaChipStart,
                      2.0, kQaPayloadStart, pn, in.symbols, 1, w));

    std::vector<int8_t> bad_zero = in.pn;
    bad_zero[3] = 0;
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, bad_zero.data(), in.symbols, 1, w));
    std::vector<int8_t> bad_two = in.pn;
    bad_two[bad_two.size() - 1] = 2;
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, bad_two.data(), in.symbols, 1, w));
    std::vector<int8_t> bad_neg_two = in.pn;
    bad_neg_two[5] = -2;
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, bad_neg_two.data(), in.symbols, 1, w));
}

// ---------------------------------------------------------------------------
// Known-hop 2-candidate kernel + symbol-level DD-PLL.
// ---------------------------------------------------------------------------
namespace {

// Synthetic BPM-BPSK payload with an exactly known answer.
//
// The CIR is a single unit tap at h[37], so the fused template has support only
// at m = 2*c + 37 with coefficient pn[c].  Placing pn[c] at rx[win + 2*c + 37]
// therefore makes the half correlation exactly 8 (times the complex gain) when
// `win` is the true window, and ~0 on the other half/hop.  The whole buffer is
// then multiplied by exp(j*2*pi*f_res*n/fs) so the entry can be called with
// cfo_w_rad == 0 while the packet still carries a residual CFO.
struct SynthBpmPayload {
    std::vector<cf> rx;
    std::vector<cf> taps;
    std::vector<int8_t> pn;
    std::vector<int8_t> expect_half;
    size_t symbols = 0;
    int64_t chip_start = 11;
    int64_t payload_start = 40;
};

SynthBpmPayload make_synth_payload(size_t symbols,
                                   double residual_cfo_hz,
                                   float noise_sigma,
                                   uint32_t seed,
                                   bool alternate_half = true,
                                   double static_phase_rad = 0.0)
{
    SynthBpmPayload in;
    in.symbols = symbols;
    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> dist(-1.0f, 1.0f);
    in.taps.assign(kTap, cf(0.0f, 0.0f));
    in.taps[kTap - 1] = cf(1.0f, 0.0f);
    in.pn.resize(symbols * kChipsPerBurst);
    for (auto& a : in.pn)
        a = (dist(rng) < 0.0f) ? int8_t(-1) : int8_t(1);
    in.expect_half.resize(symbols);
    for (size_t s = 0; s < symbols; ++s)
        in.expect_half[s] = alternate_half ? int8_t(s & 1) : int8_t(0);

    const int64_t base0 =
        in.chip_start + in.payload_start * 2 - int64_t(kTap) + 1;
    const size_t needed = static_cast<size_t>(
        base0 + static_cast<int64_t>(symbols - 1) * 128 + 80 + 52 + 16);
    in.rx.assign(needed, cf(0.0f, 0.0f));
    for (size_t s = 0; s < symbols; ++s) {
        const int hop = (in.pn[s * kChipsPerBurst] < 0) ? 1 : 0;
        const int half = in.expect_half[s];
        const int64_t win = base0 + static_cast<int64_t>(s) * 128 + hop * 16 +
                            half * 64;
        for (size_t c = 0; c < kChipsPerBurst; ++c) {
            in.rx[static_cast<size_t>(win + 2 * int64_t(c) + int64_t(kTap) - 1)] +=
                cf(static_cast<float>(in.pn[s * kChipsPerBurst + c]),
                   0.0f);
        }
    }

    const double w = kQaTwoPi * residual_cfo_hz / kQaSampleRate;
    if (w != 0.0 || static_phase_rad != 0.0) {
        std::complex<double> ramp(std::cos(static_phase_rad),
                                  std::sin(static_phase_rad));
        const std::complex<double> step(std::cos(w), std::sin(w));
        for (auto& x : in.rx) {
            x *= cf(static_cast<float>(ramp.real()),
                    static_cast<float>(ramp.imag()));
            ramp *= step;
        }
    }
    if (noise_sigma > 0.0f) {
        std::normal_distribution<float> nd(0.0f, noise_sigma);
        for (auto& x : in.rx)
            x += cf(nd(rng), nd(rng));
    }
    return in;
}

size_t count_reference_half_errors(const SynthBpmPayload& in,
                                   const Metrics2& out,
                                   size_t first_symbol)
{
    size_t errors = 0;
    for (size_t s = first_symbol; s < in.symbols; ++s) {
        const float v = in.expect_half[s] == 0 ? out.m0[s] : out.m1[s];
        if (v < 0.0f)
            ++errors;
    }
    return errors;
}

bool all_finite(const Metrics2& out)
{
    for (size_t s = 0; s < out.symbols; ++s) {
        if (!std::isfinite(out.m0[s]) || !std::isfinite(out.m1[s]))
            return false;
        if (!out.z0.empty() &&
            (!std::isfinite(out.z0[s].real()) ||
             !std::isfinite(out.z0[s].imag()) ||
             !std::isfinite(out.z1[s].real()) ||
             !std::isfinite(out.z1[s].imag())))
            return false;
    }
    return true;
}

struct KnownHopDiff {
    double max_abs_m = 0.0;
    double max_abs_z = 0.0;
    double max_ref = 0.0;
    size_t decision_mismatch = 0;
    size_t decisions = 0;
    size_t full_decision_checked = 0;
    size_t full_decision_mismatch = 0;
};

// Run the 4-candidate exact-CFO entry and the known-hop entry on the same
// buffer and compare the two known-hop columns element-wise.
bool compare_known_hop(const FusedCfoInput& in,
                       double cfo_hz,
                       int8_t pol,
                       bool unaligned,
                       KnownHopDiff& diff)
{
    const double w = kQaTwoPi * cfo_hz / kQaSampleRate;
    std::vector<cf> shifted;
    const cf* rx_ptr = in.rx.data();
    size_t n = in.rx.size();
    if (unaligned) {
        shifted.resize(in.rx.size() + 1);
        shifted[0] = cf(0.0f, 0.0f);
        std::copy(in.rx.begin(), in.rx.end(), shifted.begin() + 1);
        rx_ptr = shifted.data() + 1;
        n = in.rx.size();
    }

    std::vector<cf> derot(n);
    for (size_t i = 0; i < n; ++i) {
        const double ph = -w * static_cast<double>(i);
        const float c = static_cast<float>(std::cos(ph));
        const float s = static_cast<float>(std::sin(ph));
        derot[i] = cf(rx_ptr[i].real() * c - rx_ptr[i].imag() * s,
                      rx_ptr[i].real() * s + rx_ptr[i].imag() * c);
    }
    DdPllConfig pll; // enable == false
    Metrics2 ref;
    BpmCorrelatorWorkspace scratch_ref;
    if (!correlate_bpm_field(
            derot.data(), n, in.taps.data(), kTap, kQaChipStart,
            static_cast<double>(kSamplesPerChip),
            BpmFieldSpec::Payload(kQaPayloadStart, in.symbols),
            in.pn.data(), pol, in.rot, 0.0, pll, ref, scratch_ref, nullptr,
            true, nullptr, 0))
        return false;

    Metrics2 got;
    BpmCorrelatorWorkspace scratch_got;
    if (!correlate_bpm_field(
            rx_ptr, n, in.taps.data(), kTap, kQaChipStart,
            static_cast<double>(kSamplesPerChip),
            BpmFieldSpec::Payload(kQaPayloadStart, in.symbols),
            in.pn.data(), pol, in.rot, w, pll, got, scratch_got, nullptr, true,
            nullptr, 0))
        return false;

    diff = KnownHopDiff{};
    for (size_t s = 0; s < in.symbols; ++s) {
        const float r0 = ref.m0[s];
        const float r1 = ref.m1[s];
        diff.max_abs_m = std::max(
            diff.max_abs_m,
            std::max(static_cast<double>(std::abs(got.m0[s] - r0)),
                     static_cast<double>(std::abs(got.m1[s] - r1))));
        diff.max_abs_z = std::max(
            diff.max_abs_z,
            std::max(static_cast<double>(std::abs(got.z0[s] - ref.z0[s])),
                     static_cast<double>(std::abs(got.z1[s] - ref.z1[s]))));
        diff.max_ref = std::max(
            diff.max_ref,
            std::max(std::max(static_cast<double>(std::abs(r0)),
                              static_cast<double>(std::abs(r1))),
                     std::max(static_cast<double>(std::abs(ref.z0[s])),
                              static_cast<double>(std::abs(ref.z1[s])))));
        const int g0_r = (std::abs(r0) >= std::abs(r1)) ? 0 : 1;
        const int g1_r = (((g0_r == 0) ? r0 : r1) < 0.0f) ? 1 : 0;
        const int g0 = (std::abs(got.m0[s]) >= std::abs(got.m1[s])) ? 0 : 1;
        const int g1 = (((g0 == 0) ? got.m0[s] : got.m1[s]) < 0.0f) ? 1 : 0;
        if (g0 != g0_r || g1 != g1_r)
            ++diff.decision_mismatch;
        ++diff.decisions;
        ++diff.full_decision_checked;
        if (g0 != g0_r || g1 != g1_r)
            ++diff.full_decision_mismatch;
    }
    return true;
}

} // namespace

BOOST_AUTO_TEST_CASE(known_hop_matches_four_candidate)
{
    double max_abs_m = 0.0;
    double max_abs_z = 0.0;
    double max_ref = 0.0;
    size_t decisions = 0;
    size_t mismatch = 0;
    size_t full_checked = 0;
    size_t full_mismatch = 0;
    size_t combinations = 0;

    struct Spec {
        size_t symbols;
        int64_t chip_start;
        int64_t payload_start;
    };
    const Spec specs[] = { { 1, kQaChipStart, kQaPayloadStart },
                           { 64, kQaChipStart, kQaPayloadStart },
                           { 65, 13, 900 },
                           { 1208, kQaChipStart, kQaPayloadStart } };

    for (const auto& spec : specs) {
        const FusedCfoInput in =
            make_fused_cfo_input(spec.symbols, kTap, 5100 + spec.symbols,
                                 spec.chip_start, spec.payload_start);
        for (double cfo_hz : { 0.0, 40000.0 }) {
            for (int8_t pol : { int8_t(1), int8_t(-1) }) {
                for (bool unaligned : { false, true }) {
                    KnownHopDiff d;
                    BOOST_REQUIRE(compare_known_hop(in, cfo_hz, pol, unaligned,
                                                    d));
                    BOOST_TEST_MESSAGE(
                        "known_hop symbols=" << spec.symbols << " cfo="
                        << cfo_hz << " pol=" << int(pol) << " unaligned="
                        << unaligned << " m_err=" << d.max_abs_m
                        << " z_err=" << d.max_abs_z << " ref=" << d.max_ref
                        << " decision_mismatch=" << d.decision_mismatch << "/"
                        << d.decisions << " global_checked="
                        << d.full_decision_checked << " global_mismatch="
                        << d.full_decision_mismatch);
                    BOOST_CHECK_EQUAL(d.decision_mismatch, size_t(0));
                    BOOST_CHECK_EQUAL(d.full_decision_mismatch, size_t(0));
                    max_abs_m = std::max(max_abs_m, d.max_abs_m);
                    max_abs_z = std::max(max_abs_z, d.max_abs_z);
                    max_ref = std::max(max_ref, d.max_ref);
                    decisions += d.decisions;
                    mismatch += d.decision_mismatch;
                    full_checked += d.full_decision_checked;
                    full_mismatch += d.full_decision_mismatch;
                    ++combinations;
                }
            }
        }
    }

    BOOST_TEST_MESSAGE("known_hop overall: combinations="
                       << combinations << " max_abs_m=" << max_abs_m
                       << " max_abs_z=" << max_abs_z << " max_ref=" << max_ref
                       << " max_rel=" << (max_abs_m / std::max(max_ref, 1e-12))
                       << " decision_mismatch=" << mismatch << "/" << decisions
                       << " global_mismatch=" << full_mismatch << "/"
                       << full_checked);
    // The two kernels share the template and the per-candidate arithmetic
    // path; only the symbol-ramp anchor differs, so the tolerance is the same
    // 1e-5 absolute bound as the 4-candidate exact-CFO QA.
    BOOST_CHECK_LT(max_abs_m, 1e-5);
    BOOST_CHECK_LT(max_abs_z, 1e-5);
    BOOST_CHECK_LT(max_abs_m / std::max(max_ref, 1e-12), 1e-5);
    BOOST_CHECK_EQUAL(mismatch, size_t(0));
    BOOST_CHECK_EQUAL(full_mismatch, size_t(0));
}

BOOST_AUTO_TEST_CASE(known_hop_ddpll_tracks_residual_cfo)
{
    for (double cfo_hz : { 2000.0, -3500.0 }) {
        const SynthBpmPayload in =
            make_synth_payload(1208, cfo_hz, 0.05f, 4242u);

        DdPllConfig off_cfg; // enable == false
        Metrics2 off_out;
        BpmCorrelatorWorkspace scratch_off;
        BOOST_REQUIRE([&](const cf* rx_p, size_t n_p, const cf* h_p, size_t taps_p, int64_t cs_p, double spc_p, int64_t ps_p, const int8_t* pn_p, size_t sym_p, int8_t pol_p, cf rot_p, double w_p, const DdPllConfig& pll_p, Metrics2& out_p, BpmCorrelatorWorkspace& sc_p, Timings* tm_p, bool wc_p, const cf* bank_p, size_t bins_p) { return correlate_bpm_field(rx_p, n_p, h_p, taps_p, cs_p, spc_p, BpmFieldSpec::Payload(ps_p, sym_p), pn_p, pol_p, rot_p, w_p, pll_p, out_p, sc_p, tm_p, wc_p, bank_p, bins_p); }(
            in.rx.data(), in.rx.size(), in.taps.data(), kTap, in.chip_start,
            2.0, in.payload_start, in.pn.data(), in.symbols, 1, cf(1.0f, 0.0f),
            0.0, off_cfg, off_out, scratch_off, nullptr, true, nullptr, 0));
        const size_t off_tail_errors =
            count_reference_half_errors(in, off_out, in.symbols - 200);
        const size_t off_errors = count_reference_half_errors(in, off_out, 0);

        DdPllConfig on_cfg;
        on_cfg.enable = true;
        Metrics2 on_out;
        BpmCorrelatorWorkspace scratch_on;
        BOOST_REQUIRE([&](const cf* rx_p, size_t n_p, const cf* h_p, size_t taps_p, int64_t cs_p, double spc_p, int64_t ps_p, const int8_t* pn_p, size_t sym_p, int8_t pol_p, cf rot_p, double w_p, const DdPllConfig& pll_p, Metrics2& out_p, BpmCorrelatorWorkspace& sc_p, Timings* tm_p, bool wc_p, const cf* bank_p, size_t bins_p) { return correlate_bpm_field(rx_p, n_p, h_p, taps_p, cs_p, spc_p, BpmFieldSpec::Payload(ps_p, sym_p), pn_p, pol_p, rot_p, w_p, pll_p, out_p, sc_p, tm_p, wc_p, bank_p, bins_p); }(
            in.rx.data(), in.rx.size(), in.taps.data(), kTap, in.chip_start,
            2.0, in.payload_start, in.pn.data(), in.symbols, 1, cf(1.0f, 0.0f),
            0.0, on_cfg, on_out, scratch_on, nullptr, true, nullptr, 0));
        const size_t on_errors = count_reference_half_errors(in, on_out, 32);
        const double theory =
            kQaTwoPi * cfo_hz / kQaSampleRate * 128.0;

        BOOST_TEST_MESSAGE("ddpll cfo="
                           << cfo_hz << "Hz off_tail_errors="
                           << off_tail_errors << "/200 off_errors="
                           << off_errors << "/" << in.symbols
                           << " on_errors_after32=" << on_errors << "/"
                           << (in.symbols - 32) << " freq="
                           << on_out.pll_freq_rad << " theory=" << theory
                           << " theta=" << on_out.pll_theta << " updates="
                           << on_out.pll_updates);

        // Without tracking the residual CFO rotates the packet well past 90
        // degrees, so the tail polarity must break massively.
        BOOST_CHECK_GT(off_tail_errors, size_t(100));
        // With tracking, no polarity error at all after the ~32-symbol
        // acquisition transient.
        BOOST_CHECK_EQUAL(on_errors, size_t(0));
        BOOST_CHECK(all_finite(on_out));
        // The integrator state must converge to the true per-symbol rotation
        // (within 15%; the loop still moves a little at the end).
        BOOST_CHECK_LT(std::fabs(on_out.pll_freq_rad - theory),
                       std::fabs(0.15 * theory));
        BOOST_CHECK_GT(on_out.pll_updates, size_t(1000));
    }
}

BOOST_AUTO_TEST_CASE(known_hop_ddpll_zero_cfo_low_snr_no_cycle_slip)
{
    // Zero residual CFO, AWGN only.  Two scenarios, both with cfo_w_rad == 0:
    //
    //  A) no phase offset, symbol SNR ~8 dB: the DD-PLL is not expected to
    //     improve anything (the optimum at zero phase error is "do nothing"),
    //     so the check is "never worse" over a fixed seed ensemble.  A cycle
    //     slip would flip a long run of symbols and blow past the bound.
    //  B) a constant 0.6 rad phase offset (still zero CFO): the loop must
    //     acquire it and then stay locked, so the polarity error count has to
    //     drop by a wide, robust margin.  This also exercises the
    //     sign(Re)*Im/mag discriminator beyond the small-angle regime.
    size_t off_a = 0, on_a = 0;
    const size_t trials_a = 8;
    for (uint32_t trial = 0; trial < trials_a; ++trial) {
        const SynthBpmPayload in =
            make_synth_payload(1208, 0.0, 0.8f, 777u + 131u * trial);

        DdPllConfig off_cfg;
        Metrics2 off_out;
        BpmCorrelatorWorkspace scratch_off;
        BOOST_REQUIRE([&](const cf* rx_p, size_t n_p, const cf* h_p, size_t taps_p, int64_t cs_p, double spc_p, int64_t ps_p, const int8_t* pn_p, size_t sym_p, int8_t pol_p, cf rot_p, double w_p, const DdPllConfig& pll_p, Metrics2& out_p, BpmCorrelatorWorkspace& sc_p, Timings* tm_p, bool wc_p, const cf* bank_p, size_t bins_p) { return correlate_bpm_field(rx_p, n_p, h_p, taps_p, cs_p, spc_p, BpmFieldSpec::Payload(ps_p, sym_p), pn_p, pol_p, rot_p, w_p, pll_p, out_p, sc_p, tm_p, wc_p, bank_p, bins_p); }(
            in.rx.data(), in.rx.size(), in.taps.data(), kTap, in.chip_start,
            2.0, in.payload_start, in.pn.data(), in.symbols, 1, cf(1.0f, 0.0f),
            0.0, off_cfg, off_out, scratch_off, nullptr, false, nullptr, 0));

        DdPllConfig on_cfg;
        on_cfg.enable = true;
        Metrics2 on_out;
        BpmCorrelatorWorkspace scratch_on;
        BOOST_REQUIRE([&](const cf* rx_p, size_t n_p, const cf* h_p, size_t taps_p, int64_t cs_p, double spc_p, int64_t ps_p, const int8_t* pn_p, size_t sym_p, int8_t pol_p, cf rot_p, double w_p, const DdPllConfig& pll_p, Metrics2& out_p, BpmCorrelatorWorkspace& sc_p, Timings* tm_p, bool wc_p, const cf* bank_p, size_t bins_p) { return correlate_bpm_field(rx_p, n_p, h_p, taps_p, cs_p, spc_p, BpmFieldSpec::Payload(ps_p, sym_p), pn_p, pol_p, rot_p, w_p, pll_p, out_p, sc_p, tm_p, wc_p, bank_p, bins_p); }(
            in.rx.data(), in.rx.size(), in.taps.data(), kTap, in.chip_start,
            2.0, in.payload_start, in.pn.data(), in.symbols, 1, cf(1.0f, 0.0f),
            0.0, on_cfg, on_out, scratch_on, nullptr, false, nullptr, 0));

        const size_t off_errors = count_reference_half_errors(in, off_out, 0);
        const size_t on_errors = count_reference_half_errors(in, on_out, 0);
        BOOST_TEST_MESSAGE("ddpll low-snr(A) trial="
                           << trial << " off=" << off_errors << " on="
                           << on_errors << " freq=" << on_out.pll_freq_rad
                           << " theta=" << on_out.pll_theta);
        BOOST_CHECK(all_finite(on_out));
        // No cycle slip: bounded accumulated correction and near-zero
        // frequency estimate.  A 180-degree slip is ~3.14 rad and a false
        // frequency lock is far outside this window.
        BOOST_CHECK_LT(std::fabs(on_out.pll_theta), 1.0f);
        BOOST_CHECK_LT(std::fabs(on_out.pll_freq_rad), 0.02f);
        off_a += off_errors;
        on_a += on_errors;
    }
    BOOST_TEST_MESSAGE("ddpll zero-CFO AWGN aggregate: off="
                       << off_a << " on=" << on_a << " over "
                       << trials_a * 1208 << " symbols");
    BOOST_CHECK_GT(off_a, size_t(0));
    BOOST_CHECK_LE(on_a, off_a);

    size_t off_b = 0, on_b = 0;
    const size_t trials_b = 6;
    for (uint32_t trial = 0; trial < trials_b; ++trial) {
        const SynthBpmPayload in = make_synth_payload(
            1208, 0.0, 1.0f, 4242u + 977u * trial, true, 0.6);

        DdPllConfig off_cfg;
        Metrics2 off_out;
        BpmCorrelatorWorkspace scratch_off;
        BOOST_REQUIRE([&](const cf* rx_p, size_t n_p, const cf* h_p, size_t taps_p, int64_t cs_p, double spc_p, int64_t ps_p, const int8_t* pn_p, size_t sym_p, int8_t pol_p, cf rot_p, double w_p, const DdPllConfig& pll_p, Metrics2& out_p, BpmCorrelatorWorkspace& sc_p, Timings* tm_p, bool wc_p, const cf* bank_p, size_t bins_p) { return correlate_bpm_field(rx_p, n_p, h_p, taps_p, cs_p, spc_p, BpmFieldSpec::Payload(ps_p, sym_p), pn_p, pol_p, rot_p, w_p, pll_p, out_p, sc_p, tm_p, wc_p, bank_p, bins_p); }(
            in.rx.data(), in.rx.size(), in.taps.data(), kTap, in.chip_start,
            2.0, in.payload_start, in.pn.data(), in.symbols, 1, cf(1.0f, 0.0f),
            0.0, off_cfg, off_out, scratch_off, nullptr, false, nullptr, 0));

        DdPllConfig on_cfg;
        on_cfg.enable = true;
        Metrics2 on_out;
        BpmCorrelatorWorkspace scratch_on;
        BOOST_REQUIRE([&](const cf* rx_p, size_t n_p, const cf* h_p, size_t taps_p, int64_t cs_p, double spc_p, int64_t ps_p, const int8_t* pn_p, size_t sym_p, int8_t pol_p, cf rot_p, double w_p, const DdPllConfig& pll_p, Metrics2& out_p, BpmCorrelatorWorkspace& sc_p, Timings* tm_p, bool wc_p, const cf* bank_p, size_t bins_p) { return correlate_bpm_field(rx_p, n_p, h_p, taps_p, cs_p, spc_p, BpmFieldSpec::Payload(ps_p, sym_p), pn_p, pol_p, rot_p, w_p, pll_p, out_p, sc_p, tm_p, wc_p, bank_p, bins_p); }(
            in.rx.data(), in.rx.size(), in.taps.data(), kTap, in.chip_start,
            2.0, in.payload_start, in.pn.data(), in.symbols, 1, cf(1.0f, 0.0f),
            0.0, on_cfg, on_out, scratch_on, nullptr, false, nullptr, 0));

        // Skip the first 32 symbols of acquisition before counting.
        const size_t off_errors =
            count_reference_half_errors(in, off_out, 32);
        const size_t on_errors = count_reference_half_errors(in, on_out, 32);
        BOOST_TEST_MESSAGE("ddpll low-snr(B) trial="
                           << trial << " off=" << off_errors << " on="
                           << on_errors << " freq=" << on_out.pll_freq_rad
                           << " theta=" << on_out.pll_theta);
        BOOST_CHECK(all_finite(on_out));
        BOOST_CHECK_LT(std::fabs(on_out.pll_theta), 1.0f);
        BOOST_CHECK_LT(std::fabs(on_out.pll_freq_rad), 0.02f);
        off_b += off_errors;
        on_b += on_errors;
    }
    BOOST_TEST_MESSAGE("ddpll zero-CFO constant-phase aggregate: off="
                       << off_b << " on=" << on_b << " over "
                       << trials_b * 1208 << " symbols");
    BOOST_CHECK_GT(off_b, size_t(30));
    BOOST_CHECK_LE(on_b, off_b);
    BOOST_CHECK_LT(on_b * 2, off_b); // wide margin: the loop really re-locks
}

BOOST_AUTO_TEST_CASE(known_hop_rejects_invalid_and_out_of_range)
{
    const size_t symbols = 4;
    const FusedCfoInput in =
        make_fused_cfo_input(symbols, kTap, 31337);
    Metrics2 out;
    BpmCorrelatorWorkspace scratch;
    const cf* rx = in.rx.data();
    const size_t n = in.rx.size();
    const cf* h = in.taps.data();
    const int8_t* pn = in.pn.data();
    const DdPllConfig pll_off;

    auto call = [&](const cf* rx_p, size_t n_p, const cf* h_p, size_t taps,
                    int64_t chip_start, double spc, int64_t payload_start,
                    const int8_t* pn_p, size_t nsym, int8_t pol, double cfo,
                    const cf* bank, size_t bins) {
        return [&](const cf* rx_p, size_t n_p, const cf* h_p, size_t taps_p, int64_t cs_p, double spc_p, int64_t ps_p, const int8_t* pn_p, size_t sym_p, int8_t pol_p, cf rot_p, double w_p, const DdPllConfig& pll_p, Metrics2& out_p, BpmCorrelatorWorkspace& sc_p, Timings* tm_p, bool wc_p, const cf* bank_p, size_t bins_p) { return correlate_bpm_field(rx_p, n_p, h_p, taps_p, cs_p, spc_p, BpmFieldSpec::Payload(ps_p, sym_p), pn_p, pol_p, rot_p, w_p, pll_p, out_p, sc_p, tm_p, wc_p, bank_p, bins_p); }(
            rx_p, n_p, h_p, taps, chip_start, spc, payload_start, pn_p, nsym,
            pol, in.rot, cfo, pll_off, out, scratch, nullptr, false, bank,
            bins);
    };

    // Null pointers.
    BOOST_CHECK(!call(nullptr, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart,
                      pn, symbols, 1, 0.0, nullptr, 0));
    BOOST_CHECK(!call(rx, n, nullptr, kTap, kQaChipStart, 2.0, kQaPayloadStart,
                      pn, symbols, 1, 0.0, nullptr, 0));
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart,
                      nullptr, symbols, 1, 0.0, nullptr, 0));
    // Argument domain.
    BOOST_CHECK(!call(rx, n, h, 0, kQaChipStart, 2.0, kQaPayloadStart, pn,
                      symbols, 1, 0.0, nullptr, 0));
    BOOST_CHECK(!call(rx, n, h, kMaxTapCount + 1, kQaChipStart, 2.0,
                      kQaPayloadStart, pn, symbols, 1, 0.0, nullptr, 0));
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, pn, 0,
                      1, 0.0, nullptr, 0));
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, pn,
                      symbols, 0, 0.0, nullptr, 0));
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, pn,
                      symbols, 1, std::nan(""), nullptr, 0));
    BOOST_CHECK(!call(rx, n, h, kTap, -1, 2.0, kQaPayloadStart, pn, symbols, 1,
                      0.0, nullptr, 0));
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 2.0, -1, pn, symbols, 1,
                      0.0, nullptr, 0));
    BOOST_CHECK(!call(rx, n, h, kTap, 0, 2.0, 0, pn, symbols, 1, 0.0, nullptr,
                      0));
    // Sample spacing: only 2.0 is supported without a fractional bank.
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 0.0, kQaPayloadStart, pn,
                      symbols, 1, 0.0, nullptr, 0));
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, -1.0, kQaPayloadStart, pn,
                      symbols, 1, 0.0, nullptr, 0));
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, std::nan(""),
                      kQaPayloadStart, pn, symbols, 1, 0.0, nullptr, 0));
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart,
                      std::numeric_limits<double>::infinity(), kQaPayloadStart,
                      pn, symbols, 1, 0.0, nullptr, 0));
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 1.0, kQaPayloadStart, pn,
                      symbols, 1, 0.0, nullptr, 0));
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 4.0, kQaPayloadStart, pn,
                      symbols, 1, 0.0, nullptr, 0));

    // Fractional bank: bin 0 is the undistorted CIR.
    std::vector<cf> bank(8 * kTap);
    for (size_t b = 0; b < 8; ++b)
        std::copy(in.taps.begin(), in.taps.end(), bank.begin() + b * kTap);
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, pn,
                      symbols, 1, 0.0, bank.data(), 0));
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, pn,
                      symbols, 1, 0.0, bank.data(),
                      kKhMaxPhaseBins + 1));
    BOOST_CHECK(call(rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, pn,
                     symbols, 1, 0.0, bank.data(), 8));
    // The bank path with spc == 2.0 must reproduce the integer path.
    {
        Metrics2 a, b;
        BpmCorrelatorWorkspace sa, sb;
        BOOST_REQUIRE([&](const cf* rx_p, size_t n_p, const cf* h_p, size_t taps_p, int64_t cs_p, double spc_p, int64_t ps_p, const int8_t* pn_p, size_t sym_p, int8_t pol_p, cf rot_p, double w_p, const DdPllConfig& pll_p, Metrics2& out_p, BpmCorrelatorWorkspace& sc_p, Timings* tm_p, bool wc_p, const cf* bank_p, size_t bins_p) { return correlate_bpm_field(rx_p, n_p, h_p, taps_p, cs_p, spc_p, BpmFieldSpec::Payload(ps_p, sym_p), pn_p, pol_p, rot_p, w_p, pll_p, out_p, sc_p, tm_p, wc_p, bank_p, bins_p); }(
            rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, pn, symbols, 1,
            in.rot, 0.0, pll_off, a, sa, nullptr, true, nullptr, 0));
        BOOST_REQUIRE([&](const cf* rx_p, size_t n_p, const cf* h_p, size_t taps_p, int64_t cs_p, double spc_p, int64_t ps_p, const int8_t* pn_p, size_t sym_p, int8_t pol_p, cf rot_p, double w_p, const DdPllConfig& pll_p, Metrics2& out_p, BpmCorrelatorWorkspace& sc_p, Timings* tm_p, bool wc_p, const cf* bank_p, size_t bins_p) { return correlate_bpm_field(rx_p, n_p, h_p, taps_p, cs_p, spc_p, BpmFieldSpec::Payload(ps_p, sym_p), pn_p, pol_p, rot_p, w_p, pll_p, out_p, sc_p, tm_p, wc_p, bank_p, bins_p); }(
            rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, pn, symbols, 1,
            in.rot, 0.0, pll_off, b, sb, nullptr, true, bank.data(), 8));
        for (size_t s = 0; s < symbols; ++s) {
            BOOST_CHECK_SMALL(b.m0[s] - a.m0[s], 1e-5f);
            BOOST_CHECK_SMALL(b.m1[s] - a.m1[s], 1e-5f);
        }
    }

    // Illegal spreading chips (including the hop chip) are rejected.
    std::vector<int8_t> bad_zero = in.pn;
    bad_zero[3] = 0;
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart,
                      bad_zero.data(), symbols, 1, 0.0, nullptr, 0));
    std::vector<int8_t> bad_two = in.pn;
    bad_two[bad_two.size() - 1] = 2;
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart,
                      bad_two.data(), symbols, 1, 0.0, nullptr, 0));
    std::vector<int8_t> bad_neg = in.pn;
    bad_neg[5] = -2;
    BOOST_CHECK(!call(rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart,
                      bad_neg.data(), symbols, 1, 0.0, nullptr, 0));

    // Invalid DD-PLL configuration is rejected when the loop is enabled.
    {
        DdPllConfig bad;
        bad.enable = true;
        bad.alpha = std::nan("");
        BOOST_CHECK(![&](const cf* rx_p, size_t n_p, const cf* h_p, size_t taps_p, int64_t cs_p, double spc_p, int64_t ps_p, const int8_t* pn_p, size_t sym_p, int8_t pol_p, cf rot_p, double w_p, const DdPllConfig& pll_p, Metrics2& out_p, BpmCorrelatorWorkspace& sc_p, Timings* tm_p, bool wc_p, const cf* bank_p, size_t bins_p) { return correlate_bpm_field(rx_p, n_p, h_p, taps_p, cs_p, spc_p, BpmFieldSpec::Payload(ps_p, sym_p), pn_p, pol_p, rot_p, w_p, pll_p, out_p, sc_p, tm_p, wc_p, bank_p, bins_p); }(
            rx, n, h, kTap, kQaChipStart, 2.0, kQaPayloadStart, pn, symbols, 1,
            in.rot, 0.0, bad, out, scratch, nullptr, false, nullptr, 0));
    }

    // Exact last readable integer window succeeds; one sample shorter fails.
    const size_t len = kTap + 14;
    const int64_t base0 = kQaChipStart + kQaPayloadStart * 2 - kTap + 1;
    const size_t needed = static_cast<size_t>(
        base0 + static_cast<int64_t>(symbols - 1) * 128 + 80 +
        static_cast<int64_t>(len));
    BOOST_REQUIRE_LE(needed, in.rx.size());
    BOOST_CHECK(call(rx, needed, h, kTap, kQaChipStart, 2.0, kQaPayloadStart,
                     pn, symbols, 1, 0.0, nullptr, 0));
    BOOST_CHECK(!call(rx, needed - 1, h, kTap, kQaChipStart, 2.0,
                      kQaPayloadStart, pn, symbols, 1, 0.0, nullptr, 0));

    // Same boundary on the fractional path (and with a non-2.0 spacing).
    BOOST_CHECK(call(rx, needed, h, kTap, kQaChipStart, 2.0, kQaPayloadStart,
                     pn, symbols, 1, 0.0, bank.data(), 8));
    BOOST_CHECK(!call(rx, needed - 1, h, kTap, kQaChipStart, 2.0,
                      kQaPayloadStart, pn, symbols, 1, 0.0, bank.data(), 8));
    BOOST_CHECK(call(rx, n, h, kTap, kQaChipStart, 2.0001, kQaPayloadStart, pn,
                     symbols, 1, 0.0, bank.data(), 8));
    BOOST_CHECK(!call(rx, needed - 1, h, kTap, kQaChipStart, 2.0001,
                      kQaPayloadStart, pn, symbols, 1, 0.0, bank.data(), 8));

    // No write past the caller's `n` (canary bytes in a slack region).
    {
        std::vector<cf> guarded(needed + 8);
        std::copy(in.rx.begin(), in.rx.begin() + needed, guarded.begin());
        const cf sentinel(12345.5f, -54321.25f);
        for (size_t i = needed; i < guarded.size(); ++i)
            guarded[i] = sentinel;
        BOOST_CHECK([&](const cf* rx_p, size_t n_p, const cf* h_p, size_t taps_p, int64_t cs_p, double spc_p, int64_t ps_p, const int8_t* pn_p, size_t sym_p, int8_t pol_p, cf rot_p, double w_p, const DdPllConfig& pll_p, Metrics2& out_p, BpmCorrelatorWorkspace& sc_p, Timings* tm_p, bool wc_p, const cf* bank_p, size_t bins_p) { return correlate_bpm_field(rx_p, n_p, h_p, taps_p, cs_p, spc_p, BpmFieldSpec::Payload(ps_p, sym_p), pn_p, pol_p, rot_p, w_p, pll_p, out_p, sc_p, tm_p, wc_p, bank_p, bins_p); }(
            guarded.data(), needed, h, kTap, kQaChipStart, 2.0,
            kQaPayloadStart, pn, symbols, 1, in.rot, 0.0, pll_off, out,
            scratch, nullptr, false, bank.data(), 8));
        BOOST_CHECK([&](const cf* rx_p, size_t n_p, const cf* h_p, size_t taps_p, int64_t cs_p, double spc_p, int64_t ps_p, const int8_t* pn_p, size_t sym_p, int8_t pol_p, cf rot_p, double w_p, const DdPllConfig& pll_p, Metrics2& out_p, BpmCorrelatorWorkspace& sc_p, Timings* tm_p, bool wc_p, const cf* bank_p, size_t bins_p) { return correlate_bpm_field(rx_p, n_p, h_p, taps_p, cs_p, spc_p, BpmFieldSpec::Payload(ps_p, sym_p), pn_p, pol_p, rot_p, w_p, pll_p, out_p, sc_p, tm_p, wc_p, bank_p, bins_p); }(
            guarded.data(), needed - 1, h, kTap, kQaChipStart, 2.0,
            kQaPayloadStart, pn, symbols, 1, in.rot, 0.0, pll_off, out,
            scratch, nullptr, false, bank.data(), 8) == false);
        for (size_t i = needed; i < guarded.size(); ++i)
            BOOST_CHECK(guarded[i] == sentinel);
    }
}

BOOST_AUTO_TEST_CASE(known_hop_phr_matches_four_candidate)
{
    const int64_t chip_start = kQaChipStart;
    const int64_t phr_start = 100;
    const size_t len = kTap + 2 * (kPhrChipsPerBurst - 1);
    std::mt19937 rng(20261120);
    std::uniform_real_distribution<float> dist(-1.0f, 1.0f);
    const size_t base0 = static_cast<size_t>(
        chip_start + phr_start * 2 - int64_t(kTap) + 1);
    const size_t needed = base0 +
                          (kPhrSymbols - 1) *
                              kPhrChipsPerSymbol * 2 +
                          320 * 2 + len;
    std::vector<cf> rx(needed);
    for (auto& x : rx)
        x = cf(dist(rng), dist(rng));
    std::vector<cf> taps(kTap);
    for (auto& h : taps)
        h = cf(dist(rng), dist(rng));
    std::vector<int8_t> pn(kPhrSymbols *
                           kPhrChipsPerBurst);
    for (auto& a : pn)
        a = (dist(rng) < 0.0f) ? int8_t(-1) : int8_t(1);
    const float ang = dist(rng) * 3.0f;
    const cf rot(std::cos(ang), std::sin(ang));
    const DdPllConfig pll{};

    Metrics2 got;
    BpmCorrelatorWorkspace scratch_got;
    for (int8_t pol : { int8_t(1), int8_t(-1) }) {
        BOOST_REQUIRE(correlate_bpm_field(
            rx.data(), rx.size(), taps.data(), kTap, chip_start, 2.0,
            BpmFieldSpec::Phr(phr_start), pn.data(), pol, rot, 0.0,
            pll, got, scratch_got, nullptr, true, nullptr, 0));
        BOOST_REQUIRE_EQUAL(got.symbols, kPhrSymbols);
        BOOST_REQUIRE_EQUAL(got.z0.size(), kPhrSymbols);
        double max_m = 0.0, max_z = 0.0;
        const cd rot_d(rot.real(), rot.imag());
        for (size_t s = 0; s < kPhrSymbols; ++s) {
            const int hop = (pn[s * kPhrChipsPerBurst] < 0) ? 1 : 0;
            const size_t win0 = base0 + s * kPhrChipsPerSymbol * 2 +
                                static_cast<size_t>(hop * kPhrChipsPerBurst * 2);
            const size_t win1 = win0 + (kPhrChipsPerSymbol / 2) * 2;
            cd z0_ref(0.0, 0.0), z1_ref(0.0, 0.0);
            for (size_t c = 0; c < kPhrChipsPerBurst; ++c) {
                const double ps = static_cast<double>(pn[s * kPhrChipsPerBurst + c]);
                for (size_t q = 0; q < kTap; ++q) {
                    const cd hq(taps[q].real(), taps[q].imag());
                    const size_t idx0 = win0 + 2 * c + q;
                    const size_t idx1 = win1 + 2 * c + q;
                    z0_ref += ps * hq * cd(rx[idx0].real(), rx[idx0].imag());
                    z1_ref += ps * hq * cd(rx[idx1].real(), rx[idx1].imag());
                }
            }
            const double m0_ref = static_cast<double>(pol) * (rot_d * z0_ref).real();
            const double m1_ref = static_cast<double>(pol) * (rot_d * z1_ref).real();
            max_m = std::max(max_m, std::max(std::abs(got.m0[s] - m0_ref), std::abs(got.m1[s] - m1_ref)));
            max_z = std::max(max_z, std::max(std::abs(cd(got.z0[s].real(), got.z0[s].imag()) - z0_ref),
                                             std::abs(cd(got.z1[s].real(), got.z1[s].imag()) - z1_ref)));
        }
        BOOST_CHECK_LT(max_m, 1e-4);
        BOOST_CHECK_LT(max_z, 1e-4);
    }

    BOOST_CHECK(!correlate_bpm_field(
        rx.data(), needed - 1, taps.data(), kTap, chip_start, 2.0,
        BpmFieldSpec::Phr(phr_start), pn.data(), 1, rot, 0.0, pll,
        got, scratch_got, nullptr, true, nullptr, 0));
    std::vector<int8_t> bad = pn;
    bad[0] = 0;
    BOOST_CHECK(!correlate_bpm_field(
        rx.data(), rx.size(), taps.data(), kTap, chip_start, 2.0,
        BpmFieldSpec::Phr(phr_start), bad.data(), 1, rot, 0.0, pll,
        got, scratch_got, nullptr, true, nullptr, 0));
}

// ---------------------------------------------------------------------------
// WP2: adaptive CIR-tap denoise.
// ---------------------------------------------------------------------------
BOOST_AUTO_TEST_CASE(cir_denoise_keeps_multipath_and_zeroes_noise)
{
    std::mt19937 rng(87654321);
    std::normal_distribution<float> nd(0.0f, 0.02f);
    std::vector<cf> taps(kTap);
    for (auto& h : taps)
        h = cf(nd(rng), nd(rng));
    taps[18] = cf(1.0f, 0.0f);
    taps[19] = cf(0.5f, 0.0f);
    taps[21] = cf(0.3f, 0.0f);
    const std::vector<cf> original = taps;

    std::vector<cf> out(kTap, cf(0.0f, 0.0f));
    denoise_cir_taps(taps.data(), taps.size(), out.data());

    // The three true multipath taps survive verbatim.
    BOOST_CHECK(out[18] == original[18]);
    BOOST_CHECK(out[19] == original[19]);
    BOOST_CHECK(out[21] == original[21]);
    BOOST_CHECK_CLOSE(std::abs(out[18]), 1.0f, 1e-4);
    BOOST_CHECK_CLOSE(std::abs(out[19]), 0.5f, 1e-4);
    BOOST_CHECK_CLOSE(std::abs(out[21]), 0.3f, 1e-4);

    // With a 6x weakest-half floor on complex Gaussian noise, ~90% of the 35
    // noise-only taps fall below the threshold (mean ~31); assert a safe floor.
    size_t zeroed_noise = 0;
    size_t non_zero = 0;
    for (size_t q = 0; q < taps.size(); ++q) {
        if (out[q] != cf(0.0f, 0.0f))
            ++non_zero;
        if (q == 18 || q == 19 || q == 21)
            continue;
        if (out[q] == cf(0.0f, 0.0f))
            ++zeroed_noise;
    }
    BOOST_TEST_MESSAGE("cir denoise zeroed " << zeroed_noise
                                             << "/35 noise taps, kept "
                                             << non_zero);
    BOOST_CHECK_GE(zeroed_noise, 26u);
    // At least min_keep (4) taps are always retained.
    BOOST_CHECK_GE(non_zero, 4u);

    // The source CIR is never modified.
    BOOST_CHECK(taps == original);
}

BOOST_AUTO_TEST_CASE(cir_denoise_improves_fused_correlation_snr)
{
    // A synthetic BPM payload with one unit CIR tap plus RX noise; the fused
    // kernel then sees a noisy 38-tap template.
    const SynthBpmPayload in = make_synth_payload(64, 0.0, 1.0f, 424242);
    std::mt19937 rng(13579);
    std::normal_distribution<float> nd(0.0f, 0.10f);
    std::vector<cf> noisy_taps = in.taps; // zeros except h[37] == 1
    for (auto& h : noisy_taps)
        h += cf(nd(rng), nd(rng));

    std::vector<cf> denoised(kTap, cf(0.0f, 0.0f));
    denoise_cir_taps(noisy_taps.data(), noisy_taps.size(),
                               denoised.data());

    auto snr_for = [&](const std::vector<cf>& taps) {
        Metrics2 metrics;
        BpmCorrelatorWorkspace scratch;
        const DdPllConfig pll{};
        if (!correlate_bpm_field(
                in.rx.data(), in.rx.size(), taps.data(), kTap, in.chip_start,
                2.0, BpmFieldSpec::Payload(in.payload_start, in.symbols),
                in.pn.data(), 1, cf(1.0f, 0.0f), 0.0, pll, metrics, scratch,
                nullptr, false, nullptr, 0))
            return 0.0;
        double sum = 0.0;
        std::vector<double> values(in.symbols);
        for (size_t s = 0; s < in.symbols; ++s) {
            values[s] = static_cast<double>(
                (in.expect_half[s] == 0) ? metrics.m0[s] : metrics.m1[s]);
            sum += values[s];
        }
        const double mean = sum / static_cast<double>(in.symbols);
        double var = 0.0;
        for (double v : values)
            var += (v - mean) * (v - mean);
        var /= static_cast<double>(in.symbols);
        return (var > 0.0) ? std::abs(mean) / std::sqrt(var) : 0.0;
    };

    const double snr_before = snr_for(noisy_taps);
    const double snr_after = snr_for(denoised);
    BOOST_TEST_MESSAGE("fused correlation SNR raw=" << snr_before
                                                    << " denoised="
                                                    << snr_after);
    BOOST_CHECK_GT(snr_before, 0.0);
    BOOST_CHECK_GE(snr_after, snr_before);
}

BOOST_AUTO_TEST_CASE(cir_denoise_fail_open_boundaries)
{
    auto same_tap = [](const cf& a, const cf& b) {
        const bool re = (a.real() == b.real()) ||
                        (std::isnan(a.real()) && std::isnan(b.real()));
        const bool im = (a.imag() == b.imag()) ||
                        (std::isnan(a.imag()) && std::isnan(b.imag()));
        return re && im;
    };

    // All-zero taps: copied verbatim.
    {
        const std::vector<cf> zeros(kTap, cf(0.0f, 0.0f));
        std::vector<cf> out(kTap, cf(9.0f, 9.0f));
        denoise_cir_taps(zeros.data(), zeros.size(), out.data());
        BOOST_CHECK(out == zeros);
    }

    // A single non-finite tap fails the whole call open (NaN and Inf).
    {
        std::vector<cf> base(kTap);
        std::mt19937 rng(2026);
        std::uniform_real_distribution<float> dist(-1.0f, 1.0f);
        for (auto& h : base)
            h = cf(dist(rng), dist(rng));
        for (float bad_value :
             { std::numeric_limits<float>::quiet_NaN(),
               std::numeric_limits<float>::infinity() }) {
            std::vector<cf> bad = base;
            bad[7] = cf(bad_value, 0.5f);
            std::vector<cf> out(kTap, cf(0.0f, 0.0f));
            denoise_cir_taps(bad.data(), bad.size(), out.data());
            for (size_t q = 0; q < bad.size(); ++q)
                BOOST_CHECK(same_tap(out[q], bad[q]));
        }
    }

    // tap_count == 1 (and 0) are copied/no-ops.
    {
        const std::vector<cf> one{ cf(1.5f, -2.25f) };
        std::vector<cf> out(1, cf(0.0f, 0.0f));
        denoise_cir_taps(one.data(), 1, out.data());
        BOOST_CHECK(out[0] == one[0]);
        denoise_cir_taps(nullptr, 0, out.data()); // must not crash
        BOOST_CHECK(out[0] == one[0]);
    }

    // Above the fused tap ceiling the input is copied verbatim.
    {
        std::vector<cf> big(kMaxTapCount + 1, cf(0.0f, 0.0f));
        big[0] = cf(1.0f, 0.0f);
        big.back() = cf(0.5f, 0.25f);
        std::vector<cf> out(big.size(), cf(0.0f, 0.0f));
        denoise_cir_taps(big.data(), big.size(), out.data());
        BOOST_CHECK(out == big);
    }
}

BOOST_AUTO_TEST_SUITE_END()
