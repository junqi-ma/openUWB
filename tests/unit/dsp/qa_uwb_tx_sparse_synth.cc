/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * QA for openuwb::hrp::tx::TxSparseSynth (sparse TX multi-phase synthesizer).
 *
 * The reference is built independently: the same real 998.4 MS/s work-grid
 * waveform is assembled by convolving the pulse events with the shaping taps,
 * then fed through the frozen RationalResampler48_65Core / 32_65Core with the
 * shipped TX taps from testdata/twr/m2a/taps/.
 *
 * The synthesizer output is SC16, so the comparison divides by the reported
 * scale_used.  The required SNR (>90 dB) is achievable only for a low-crest
 * waveform; the reference cases therefore use a dense all-positive event
 * stream (sliding-window sum of the shaping taps), which keeps the crest
 * factor close to 1.  The parity/prefix/tile cases use the more realistic
 * alternating sparse stream and compare exact SC16 samples.
 *
 * Covered:
 *   - reference SNR / max relative error: L=48 Legacy48/Gaussian49/Blackman129,
 *     L=32 Legacy; packet 1000/5000/20123/20000/100000 (non-4096 multiples).
 *   - SIMD vs scalar bit-identity for AutoPeak / FixedNominal (full + tiled) /
 *     ExplicitScale.
 *   - tile path vs full-buffer path (FixedNominal measure-then-reuse).
 *   - prefix snapshot hit vs miss (identical output, stats->prefix_hit).
 *   - digital CFO: finite output, zero-CFO Q == 0.
 *   - kernel length (K_max padded to 16 floats) matches the derivation.
 */

#include <boost/test/unit_test.hpp>

#include <openuwb/dsp/rational_resampler.h>
#include <openuwb/phy/hrp/tx/tx_pulse_event.h>
#include <openuwb/phy/hrp/tx/tx_sparse_synth.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

using openuwb::hrp::tx::TxGainMode;
using openuwb::hrp::tx::TxPulseEvent;
using openuwb::hrp::tx::TxSparseSynth;
using openuwb::hrp::tx::TxSparseSynthConfig;
using openuwb::hrp::tx::TxSparseSynthFrameParams;
using openuwb::hrp::tx::TxSparseSynthSplitOutput;
using openuwb::hrp::tx::TxSparseSynthStats;

namespace {

constexpr double kPi = 3.14159265358979323846;

// ---------------------------------------------------------------------------
// Testdata / taps
// ---------------------------------------------------------------------------

std::string find_path(const std::string& rel_to_testdata)
{
    std::vector<std::string> cands;
#ifdef UWB_SOURCE_DATA_DIR
    cands.push_back(std::string(UWB_SOURCE_DATA_DIR) + "/" + rel_to_testdata);
#endif
#ifdef UWB_TESTDATA_DIR
    cands.push_back(std::string(UWB_TESTDATA_DIR) + "/" + rel_to_testdata);
#endif
    const char* prefixes[] = { "", "../", "../../", "../../../", "../../../../" };
    for (const char* p : prefixes) {
        cands.push_back(std::string(p) + "data/" + rel_to_testdata);
        cands.push_back(std::string(p) + "testdata/" + rel_to_testdata);
    }
    for (const auto& c : cands) {
        std::ifstream f(c, std::ios::binary);
        if (f)
            return c;
    }
    return cands.empty() ? rel_to_testdata : cands.front();
}

std::vector<float> load_f32(const std::string& path)
{
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    BOOST_REQUIRE_MESSAGE(f, "cannot open " + path);
    const auto bytes = static_cast<size_t>(f.tellg());
    BOOST_REQUIRE_EQUAL(bytes % sizeof(float), 0u);
    f.seekg(0);
    std::vector<float> v(bytes / sizeof(float));
    f.read(reinterpret_cast<char*>(v.data()),
           static_cast<std::streamsize>(bytes));
    BOOST_REQUIRE(f);
    return v;
}

const std::vector<float>& tx_48_65_taps()
{
    static std::vector<float> taps =
        load_f32(find_path("resampler_tx/tx_48_65.f32"));
    return taps;
}

const std::vector<float>& tx_32_65_taps()
{
    static std::vector<float> taps =
        load_f32(find_path("resampler_tx/tx_32_65.f32"));
    return taps;
}

// ---------------------------------------------------------------------------
// Deterministic shaping taps (no phy dependency in the dsp layer).
// ---------------------------------------------------------------------------

std::vector<float> gaussian_taps(size_t P)
{
    std::vector<float> p(P);
    const double mid = 0.5 * static_cast<double>(P - 1);
    const double sigma = 0.18 * static_cast<double>(P);
    for (size_t j = 0; j < P; ++j) {
        const double d = (static_cast<double>(j) - mid) / sigma;
        p[j] = static_cast<float>(std::exp(-0.5 * d * d));
    }
    return p;
}

std::vector<float> blackman_taps(size_t P)
{
    std::vector<float> p(P);
    const double denom = static_cast<double>(P - 1);
    for (size_t j = 0; j < P; ++j) {
        const double x = 2.0 * kPi * static_cast<double>(j) / denom;
        p[j] = static_cast<float>(0.42 - 0.5 * std::cos(x) +
                                  0.08 * std::cos(2.0 * x));
    }
    return p;
}

// Raised-cosine "Legacy"-style 48-tap shape (positive, smooth).
std::vector<float> legacy_taps(size_t P)
{
    std::vector<float> p(P);
    for (size_t j = 0; j < P; ++j) {
        p[j] = static_cast<float>(0.5 -
                                  0.5 * std::cos(2.0 * kPi *
                                                 (static_cast<double>(j) + 0.5) /
                                                 static_cast<double>(P)));
    }
    return p;
}

// ---------------------------------------------------------------------------
// Events and reference waveform
// ---------------------------------------------------------------------------

std::vector<TxPulseEvent> make_events(size_t packet_samples,
                                      size_t pulse_len,
                                      size_t step,
                                      bool alternate_signs,
                                      unsigned seed)
{
    std::vector<TxPulseEvent> ev;
    if (packet_samples <= pulse_len || step == 0)
        return ev;
    unsigned rng = seed ? seed : 1u;
    ev.reserve((packet_samples - pulse_len) / step + 1);
    size_t k = 0;
    for (size_t off = 0; off + pulse_len <= packet_samples; off += step, ++k) {
        // Deterministic LCG so signs look irregular but reproducible.
        rng = rng * 1664525u + 1013904223u;
        int8_t sgn = 1;
        if (alternate_signs && (rng >> 16) & 1u)
            sgn = -1;
        TxPulseEvent e;
        e.sample_offset = static_cast<uint32_t>(off);
        e.sign = sgn;
        ev.push_back(e);
    }
    return ev;
}

// x[n] = sum_k s_k * p[n - n_k] on the 998.4 MS/s work grid.
std::vector<std::complex<float>> make_work_waveform(
    const std::vector<TxPulseEvent>& events,
    const std::vector<float>& p,
    size_t packet_samples)
{
    std::vector<double> acc(packet_samples, 0.0);
    for (const auto& e : events) {
        const size_t n = e.sample_offset;
        for (size_t j = 0; j < p.size(); ++j) {
            const size_t idx = n + j;
            if (idx >= packet_samples)
                break;
            acc[idx] += static_cast<double>(e.sign) *
                        static_cast<double>(p[j]);
        }
    }
    std::vector<std::complex<float>> x(packet_samples);
    for (size_t i = 0; i < packet_samples; ++i)
        x[i] = std::complex<float>(static_cast<float>(acc[i]), 0.0f);
    return x;
}

// ---------------------------------------------------------------------------
// Reference resampler
// ---------------------------------------------------------------------------

template <typename Core>
std::vector<std::complex<float>> run_resampler(
    const std::vector<float>& taps,
    const std::vector<std::complex<float>>& x)
{
    Core core(taps);
    const size_t lout = Core::expected_output_length(x.size(), taps.size());
    std::vector<std::complex<float>> y(lout + 256, { 0.0f, 0.0f });
    size_t produced = 0;
    if (!x.empty()) {
        const auto r = core.process(x.data(), x.size(), y.data(), y.size());
        produced = r.produced;
        BOOST_REQUIRE_EQUAL(r.consumed, x.size());
    }
    while (true) {
        if (produced >= y.size())
            y.resize(produced + 256);
        const size_t n = core.flush(y.data() + produced, y.size() - produced);
        if (n == 0)
            break;
        produced += n;
    }
    y.resize(produced);
    return y;
}

std::vector<std::complex<float>> reference_resample(
    uint32_t interp,
    const std::vector<float>& taps,
    const std::vector<std::complex<float>>& x)
{
    if (interp == 48)
        return run_resampler<openuwb::dsp::RationalResampler48_65Core>(taps,
                                                                        x);
    return run_resampler<openuwb::dsp::RationalResampler32_65Core>(taps, x);
}

size_t expected_native_len(uint32_t L,
                           uint32_t M,
                           size_t T,
                           size_t packet_samples)
{
    const int64_t num = (static_cast<int64_t>(packet_samples) - 1) *
                            static_cast<int64_t>(L) +
                        static_cast<int64_t>(T);
    if (num <= 0)
        return 0;
    return static_cast<size_t>((num + static_cast<int64_t>(M) - 1) /
                               static_cast<int64_t>(M));
}

// ---------------------------------------------------------------------------
// Synthesizer driver
// ---------------------------------------------------------------------------

struct SimdGuard {
    int previous;
    explicit SimdGuard(bool disable)
        : previous(openuwb::hrp::tx::is_tx_sparse_simd_disabled() ? 1 : 0)
    {
        openuwb::hrp::tx::set_tx_sparse_simd_disabled(disable ? 1 : 0);
    }
    ~SimdGuard() { openuwb::hrp::tx::set_tx_sparse_simd_disabled(previous); }
};

struct SynthResult {
    std::vector<std::complex<int16_t>> out;
    TxSparseSynthStats stats;
};

SynthResult synth_run(uint32_t interp,
                      const std::vector<float>& res_taps,
                      const std::vector<float>& pulse_taps,
                      const std::vector<TxPulseEvent>& events,
                      size_t packet_samples,
                      TxGainMode mode,
                      float nominal_peak,
                      float sc16_scale,
                      double cfo_hz,
                      size_t prefix_event_count,
                      bool enable_prefix,
                      bool force_scalar)
{
    const uint32_t M = 65;
    const size_t native_len =
        expected_native_len(interp, M, res_taps.size(), packet_samples);

    TxSparseSynthConfig cfg;
    cfg.interp = interp;
    cfg.decim = M;
    cfg.native_rate_hz = (interp == 48) ? 737280000.0 : 491520000.0;
    cfg.resampler_taps = res_taps;
    cfg.max_pulse_taps = 512;

    TxSparseSynth synth;
    std::string err;
    BOOST_REQUIRE_MESSAGE(synth.prepare(cfg, native_len + 128, err),
                          "prepare failed: " << err);
    BOOST_REQUIRE(synth.supports_pulse(pulse_taps.size()));

    TxSparseSynthFrameParams params;
    params.pulse_taps = pulse_taps.data();
    params.pulse_len = pulse_taps.size();
    params.gain_mode = mode;
    params.nominal_peak = nominal_peak;
    params.sc16_scale = sc16_scale;
    params.digital_cfo_hz = cfo_hz;
    params.prefix_event_count = prefix_event_count;
    params.enable_prefix_snapshot = enable_prefix;

    SynthResult r;
    r.out.reserve(native_len + 128);

    SimdGuard guard(force_scalar);
    const bool ok = synth.synthesize_sc16(events.data(), events.size(),
                                          packet_samples, params, r.out,
                                          &r.stats, &err);
    BOOST_REQUIRE_MESSAGE(ok, "synthesize failed: " << err);
    BOOST_CHECK_EQUAL(r.out.size(), native_len);
    return r;
}

void check_reference(const char* name,
                     const std::vector<std::complex<int16_t>>& out,
                     const std::vector<std::complex<float>>& ref,
                     float scale)
{
    BOOST_REQUIRE_GT(out.size(), 0u);
    BOOST_REQUIRE_EQUAL(out.size(), ref.size());
    BOOST_REQUIRE_GT(scale, 0.0f);

    double peak = 0.0;
    for (const auto& s : ref)
        peak = std::max(peak, std::fabs(static_cast<double>(s.real())));

    double signal = 0.0;
    double noise = 0.0;
    double max_abs_err = 0.0;
    for (size_t i = 0; i < out.size(); ++i) {
        const double a =
            static_cast<double>(out[i].real()) / static_cast<double>(scale);
        const double b = static_cast<double>(ref[i].real());
        const double d = a - b;
        signal += b * b;
        noise += d * d;
        max_abs_err = std::max(max_abs_err, std::fabs(d));
    }
    const double snr =
        (noise > 0.0) ? 10.0 * std::log10(signal / noise) : 999.0;
    const double max_rel = (peak > 0.0) ? max_abs_err / peak : max_abs_err;

    BOOST_TEST_MESSAGE(name << ": SNR=" << snr << " dB  max_rel=" << max_rel
                            << "  peak=" << peak);
    BOOST_CHECK_MESSAGE(snr > 90.0, name << " SNR " << snr << " dB <= 90 dB");
    BOOST_CHECK_MESSAGE(max_rel < 1e-4,
                        name << " max relative error " << max_rel);
}

void reference_case(const char* name,
                    uint32_t interp,
                    const std::vector<float>& pulse_taps,
                    size_t packet_samples)
{
    const std::vector<float>& res_taps =
        (interp == 48) ? tx_48_65_taps() : tx_32_65_taps();

    // Dense all-positive events: low crest factor keeps the int16
    // quantization noise floor below the -90 dB gate.
    const auto events = make_events(packet_samples, pulse_taps.size(), 1,
                                    false, 7u);
    BOOST_REQUIRE_GT(events.size(), 0u);
    const auto x = make_work_waveform(events, pulse_taps, packet_samples);
    const auto ref = reference_resample(interp, res_taps, x);

    const auto r = synth_run(interp, res_taps, pulse_taps, events,
                             packet_samples, TxGainMode::AutoPeak, 0.0f, 0.0f,
                             0.0, 0, false, false);
    BOOST_CHECK_EQUAL(r.stats.saturated, 0u);
    BOOST_CHECK(!r.stats.non_finite);
    check_reference(name, r.out, ref, r.stats.scale_used);
}

void parity_case(const char* name,
                 uint32_t interp,
                 const std::vector<float>& pulse_taps,
                 size_t packet_samples,
                 TxGainMode mode,
                 float nominal_peak,
                 float sc16_scale)
{
    const std::vector<float>& res_taps =
        (interp == 48) ? tx_48_65_taps() : tx_32_65_taps();
    const auto events = make_events(packet_samples, pulse_taps.size(), 4, true,
                                    11u);
    BOOST_REQUIRE_GT(events.size(), 0u);

    const auto simd = synth_run(interp, res_taps, pulse_taps, events,
                                packet_samples, mode, nominal_peak, sc16_scale,
                                0.0, 0, false, false);
    const auto scalar = synth_run(interp, res_taps, pulse_taps, events,
                                  packet_samples, mode, nominal_peak,
                                  sc16_scale, 0.0, 0, false, true);

    BOOST_REQUIRE_EQUAL(simd.out.size(), scalar.out.size());
    size_t diff = 0;
    for (size_t i = 0; i < simd.out.size(); ++i) {
        if (simd.out[i] != scalar.out[i])
            ++diff;
    }
    BOOST_TEST_MESSAGE(name << ": mismatching samples=" << diff);
    BOOST_CHECK_EQUAL(diff, 0u);
    BOOST_CHECK_EQUAL(simd.stats.scale_used, scalar.stats.scale_used);
}

} // namespace

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

BOOST_AUTO_TEST_CASE(tx_sparse_reference_l48_pulses)
{
    reference_case("L48/Legacy48/5000", 48, legacy_taps(48), 5000);
    reference_case("L48/Gaussian49/5000", 48, gaussian_taps(49), 5000);
    reference_case("L48/Blackman129/5000", 48, blackman_taps(129), 5000);
}

BOOST_AUTO_TEST_CASE(tx_sparse_reference_l32_legacy)
{
    reference_case("L32/Legacy48/5000", 32, legacy_taps(48), 5000);
}

BOOST_AUTO_TEST_CASE(tx_sparse_reference_lengths)
{
    const auto leg = legacy_taps(48);
    // Short, long, and packet lengths that are not multiples of the 4096 tile
    // (1000/20123 exercise the partial first/last tile).
    reference_case("L48/Legacy/1000", 48, leg, 1000);
    reference_case("L48/Legacy/20123", 48, leg, 20123);
    reference_case("L48/Legacy/20000", 48, leg, 20000);
    reference_case("L48/Legacy/100000", 48, leg, 100000);
    reference_case("L32/Legacy/1000", 32, leg, 1000);
    reference_case("L32/Legacy/20000", 32, leg, 20000);
}

BOOST_AUTO_TEST_CASE(tx_sparse_kernel_length)
{
    const auto leg = legacy_taps(48);
    const auto g49 = gaussian_taps(49);
    const auto b129 = blackman_taps(129);
    const auto ev48 = make_events(4096, 48, 4, true, 3u);

    auto run = [&](uint32_t interp, const std::vector<float>& p) {
        const auto& rt = (interp == 48) ? tx_48_65_taps() : tx_32_65_taps();
        TxSparseSynthConfig cfg;
        cfg.interp = interp;
        cfg.decim = 65;
        cfg.resampler_taps = rt;
        cfg.max_pulse_taps = 512;
        TxSparseSynth synth;
        std::string err;
        BOOST_REQUIRE(synth.prepare(cfg, 8192, err));
        TxSparseSynthFrameParams fp;
        fp.pulse_taps = p.data();
        fp.pulse_len = p.size();
        fp.gain_mode = TxGainMode::ExplicitScale;
        fp.sc16_scale = 100.0f;
        std::vector<std::complex<int16_t>> out;
        out.reserve(8192);
        BOOST_REQUIRE(synth.synthesize_sc16(ev48.data(), ev48.size(), 4096, fp,
                                            out, nullptr, &err));
        return synth.kernel_length();
    };

    // K_max from §3.3.1, padded to a multiple of 16 floats.
    BOOST_CHECK_EQUAL(run(48, leg), 80u);   // floor(5026/65)+1 = 78 -> 80
    BOOST_CHECK_EQUAL(run(48, g49), 80u);   // floor(5074/65)+1 = 79 -> 80
    BOOST_CHECK_EQUAL(run(48, b129), 144u); // floor(8914/65)+1 = 138 -> 144
    BOOST_CHECK_EQUAL(run(32, leg), 80u);   // floor(4274/65)+1 = 66 -> 80
}

BOOST_AUTO_TEST_CASE(tx_sparse_simd_scalar_bit_identical)
{
    const auto leg = legacy_taps(48);
    const auto g49 = gaussian_taps(49);

    parity_case("AutoPeak L48", 48, leg, 5000, TxGainMode::AutoPeak, 0.0f,
                0.0f);
    parity_case("AutoPeak L32", 32, leg, 5000, TxGainMode::AutoPeak, 0.0f,
                0.0f);
    // nominal_peak > 0 forces the tiled FixedNominal path in both runs.
    parity_case("FixedNominal tile L48", 48, leg, 5000,
                TxGainMode::FixedNominal, 20.0f, 0.0f);
    // nominal_peak == 0 takes the one-time full-buffer measure path.
    parity_case("FixedNominal measure L48", 48, g49, 5000,
                TxGainMode::FixedNominal, 0.0f, 0.0f);
    parity_case("ExplicitScale L48", 48, leg, 5000,
                TxGainMode::ExplicitScale, 0.0f, 8000.0f);
}

BOOST_AUTO_TEST_CASE(tx_sparse_tile_matches_full_buffer)
{
    const auto p = gaussian_taps(49);
    const auto events = make_events(9000, p.size(), 4, true, 5u);
    const size_t packet = 9000;

    const auto& rt = tx_48_65_taps();
    const size_t native_len =
        expected_native_len(48, 65, rt.size(), packet);

    TxSparseSynthConfig cfg;
    cfg.interp = 48;
    cfg.decim = 65;
    cfg.resampler_taps = rt;
    cfg.max_pulse_taps = 512;

    TxSparseSynth synth;
    std::string err;
    BOOST_REQUIRE(synth.prepare(cfg, native_len + 128, err));

    TxSparseSynthFrameParams fp;
    fp.pulse_taps = p.data();
    fp.pulse_len = p.size();
    fp.gain_mode = TxGainMode::FixedNominal;
    fp.nominal_peak = 0.0f; // first call measures -> full-buffer path
    fp.enable_prefix_snapshot = false;

    std::vector<std::complex<int16_t>> full;
    std::vector<std::complex<int16_t>> tiled;
    full.reserve(native_len + 128);
    tiled.reserve(native_len + 128);
    TxSparseSynthStats st_full;
    TxSparseSynthStats st_tile;

    BOOST_REQUIRE(synth.synthesize_sc16(events.data(), events.size(), packet,
                                        fp, full, &st_full, &err));
    // Second identical frame reuses the cached nominal peak -> tiled path.
    BOOST_REQUIRE(synth.synthesize_sc16(events.data(), events.size(), packet,
                                        fp, tiled, &st_tile, &err));

    BOOST_REQUIRE_EQUAL(full.size(), tiled.size());
    BOOST_CHECK_EQUAL(st_full.scale_used, st_tile.scale_used);

    size_t over_1 = 0;
    int max_diff = 0;
    for (size_t i = 0; i < full.size(); ++i) {
        const int di = std::abs(static_cast<int>(full[i].real()) -
                                static_cast<int>(tiled[i].real()));
        const int dq = std::abs(static_cast<int>(full[i].imag()) -
                                static_cast<int>(tiled[i].imag()));
        max_diff = std::max(max_diff, std::max(di, dq));
        if (di > 1 || dq > 1)
            ++over_1;
    }
    BOOST_TEST_MESSAGE("tile-vs-full max LSB diff=" << max_diff
                                                    << " over_1=" << over_1);
    // Same event order and same arithmetic: exact, at most a tie at the
    // rounding boundary (documented allowance <= 1 LSB).
    BOOST_CHECK_EQUAL(max_diff, 0);
    BOOST_CHECK_EQUAL(over_1, 0u);
}

BOOST_AUTO_TEST_CASE(tx_sparse_prefix_snapshot_hit)
{
    const auto p = legacy_taps(48);
    const auto& rt = tx_48_65_taps();
    const size_t packet = 6000;
    auto events = make_events(packet, p.size(), 4, true, 21u);
    BOOST_REQUIRE_GT(events.size(), 8u);
    const size_t prefix_count = events.size() / 4;

    // Determine a non-saturating nominal peak with an AutoPeak run.
    const auto ap = synth_run(48, rt, p, events, packet, TxGainMode::AutoPeak,
                              0.0f, 0.0f, 0.0, 0, false, false);
    const float nominal = ap.stats.peak_abs;
    BOOST_REQUIRE_GT(nominal, 0.0f);

    // Build one instance and call twice so the second call can hit the cache.
    TxSparseSynthConfig cfg;
    cfg.interp = 48;
    cfg.decim = 65;
    cfg.resampler_taps = rt;
    cfg.max_pulse_taps = 512;
    const size_t native_len =
        expected_native_len(48, 65, rt.size(), packet);
    TxSparseSynth synth;
    std::string err;
    BOOST_REQUIRE(synth.prepare(cfg, native_len + 128, err));

    TxSparseSynthFrameParams fp;
    fp.pulse_taps = p.data();
    fp.pulse_len = p.size();
    fp.gain_mode = TxGainMode::FixedNominal;
    fp.nominal_peak = nominal;
    fp.prefix_event_count = prefix_count;
    fp.enable_prefix_snapshot = true;
    fp.prefix_generation = 0x1234u; // token path

    std::vector<std::complex<int16_t>> first;
    std::vector<std::complex<int16_t>> second;
    first.reserve(native_len + 128);
    second.reserve(native_len + 128);
    TxSparseSynthStats s1;
    TxSparseSynthStats s2;

    BOOST_REQUIRE(synth.synthesize_sc16(events.data(), events.size(), packet,
                                        fp, first, &s1, &err));
    BOOST_CHECK(!s1.prefix_hit);
    BOOST_REQUIRE(synth.synthesize_sc16(events.data(), events.size(), packet,
                                        fp, second, &s2, &err));
    BOOST_CHECK(s2.prefix_hit);

    BOOST_REQUIRE_EQUAL(first.size(), second.size());
    size_t diff = 0;
    for (size_t i = 0; i < first.size(); ++i)
        if (first[i] != second[i])
            ++diff;
    BOOST_TEST_MESSAGE("prefix hit/miss mismatching samples=" << diff);
    BOOST_CHECK_EQUAL(diff, 0u);

    // Invalidation forces a miss but must not change the output.
    synth.invalidate_prefix_snapshot();
    std::vector<std::complex<int16_t>> third;
    third.reserve(native_len + 128);
    TxSparseSynthStats s3;
    BOOST_REQUIRE(synth.synthesize_sc16(events.data(), events.size(), packet,
                                        fp, third, &s3, &err));
    BOOST_CHECK(!s3.prefix_hit);
    BOOST_CHECK_EQUAL(third.size(), first.size());
    diff = 0;
    for (size_t i = 0; i < first.size(); ++i)
        if (first[i] != third[i])
            ++diff;
    BOOST_CHECK_EQUAL(diff, 0u);

    // The token-free (generation == 0) path compares the prefix events.
    fp.prefix_generation = 0;
    std::vector<std::complex<int16_t>> a, b;
    a.reserve(native_len + 128);
    b.reserve(native_len + 128);
    TxSparseSynthStats sa, sb;
    // re-seed cache with generation 0
    BOOST_REQUIRE(synth.synthesize_sc16(events.data(), events.size(), packet,
                                        fp, a, &sa, &err));
    BOOST_CHECK(!sa.prefix_hit);
    BOOST_REQUIRE(synth.synthesize_sc16(events.data(), events.size(), packet,
                                        fp, b, &sb, &err));
    BOOST_CHECK(sb.prefix_hit);
    BOOST_CHECK_EQUAL(a.size(), b.size());
    diff = 0;
    for (size_t i = 0; i < a.size(); ++i)
        if (a[i] != b[i])
            ++diff;
    BOOST_CHECK_EQUAL(diff, 0u);
}

BOOST_AUTO_TEST_CASE(tx_sparse_digital_cfo)
{
    const auto p = gaussian_taps(49);
    const auto& rt = tx_48_65_taps();
    const size_t packet = 5000;
    const auto events = make_events(packet, p.size(), 4, true, 33u);

    const auto zero = synth_run(48, rt, p, events, packet, TxGainMode::AutoPeak,
                                0.0f, 0.0f, 0.0, 0, false, false);
    for (const auto& s : zero.out)
        BOOST_CHECK_EQUAL(s.imag(), 0);

    const auto cfo = synth_run(48, rt, p, events, packet, TxGainMode::AutoPeak,
                               0.0f, 0.0f, 1.0e6, 0, false, false);
    BOOST_CHECK(!cfo.stats.non_finite);
    size_t nonzero_q = 0;
    for (const auto& s : cfo.out)
        if (s.imag() != 0)
            ++nonzero_q;
    BOOST_CHECK_GT(nonzero_q, 0u);
    BOOST_CHECK_EQUAL(cfo.out.size(), zero.out.size());

    // CFO SIMD/scalar parity (same rotation table, same float multiplies).
    const auto cfo_scalar =
        synth_run(48, rt, p, events, packet, TxGainMode::AutoPeak, 0.0f, 0.0f,
                  1.0e6, 0, false, true);
    BOOST_REQUIRE_EQUAL(cfo.out.size(), cfo_scalar.out.size());
    size_t diff = 0;
    for (size_t i = 0; i < cfo.out.size(); ++i)
        if (cfo.out[i] != cfo_scalar.out[i])
            ++diff;
    BOOST_CHECK_EQUAL(diff, 0u);
}

BOOST_AUTO_TEST_CASE(tx_sparse_rejects_bad_inputs)
{    const auto p = legacy_taps(48);
    const auto& rt = tx_48_65_taps();
    const auto events = make_events(2000, p.size(), 4, true, 9u);

    TxSparseSynthConfig cfg;
    cfg.interp = 48;
    cfg.decim = 65;
    cfg.resampler_taps = rt;
    cfg.max_pulse_taps = 64; // rejects the 129-tap Blackman below

    TxSparseSynth synth;
    std::string err;
    BOOST_REQUIRE(synth.prepare(cfg, 4096, err));
    BOOST_CHECK(synth.supports_pulse(48));
    BOOST_CHECK(!synth.supports_pulse(129));
    BOOST_CHECK(!synth.supports_pulse(1));

    TxSparseSynthFrameParams fp;
    fp.pulse_taps = p.data();
    fp.pulse_len = p.size();
    fp.gain_mode = TxGainMode::ExplicitScale;
    fp.sc16_scale = 0.0f; // <= 0 must be rejected
    std::vector<std::complex<int16_t>> out;
    out.reserve(4096);
    BOOST_CHECK(!synth.synthesize_sc16(events.data(), events.size(), 2000, fp,
                                       out, nullptr, &err));

    // Frame larger than the prepared capacity must fail rather than allocate.
    fp.sc16_scale = 100.0f;
    BOOST_CHECK(!synth.synthesize_sc16(events.data(), events.size(), 200000,
                                       fp, out, nullptr, &err));
}

namespace {

struct SplitHarness {
    TxSparseSynth synth;
    std::vector<float> pulse;
    std::string err;

    bool prepare(const std::vector<float>& res_taps,
                 const std::vector<float>& pulse_taps,
                 size_t packet_samples)
    {
        pulse = pulse_taps;
        const size_t native =
            expected_native_len(48, 65, res_taps.size(), packet_samples);
        TxSparseSynthConfig cfg;
        cfg.interp = 48;
        cfg.decim = 65;
        cfg.native_rate_hz = 737280000.0;
        cfg.resampler_taps = res_taps;
        cfg.max_pulse_taps = 512;
        return synth.prepare(cfg, native + 256, err);
    }
};

bool same_sc16(const std::vector<std::complex<int16_t>>& a,
               const std::vector<std::complex<int16_t>>& b)
{
    return a.size() == b.size() &&
           std::memcmp(a.data(), b.data(),
                       a.size() * sizeof(std::complex<int16_t>)) == 0;
}

} // namespace

BOOST_AUTO_TEST_CASE(tx_sparse_split_matches_full)
{
    const auto p = legacy_taps(48);
    const auto& rt = tx_48_65_taps();
    const size_t packet = 20000;
    const auto events = make_events(packet, p.size(), 4, true, 77u);
    const size_t prefix_count = events.size() / 3;

    SplitHarness h;
    BOOST_REQUIRE(h.prepare(rt, p, packet));

    for (double cfo : { 0.0, 250000.0 }) {
        TxSparseSynthFrameParams fp;
        fp.pulse_taps = h.pulse.data();
        fp.pulse_len = h.pulse.size();
        fp.gain_mode = TxGainMode::ExplicitScale;
        fp.sc16_scale = 1800.0f;
        fp.digital_cfo_hz = cfo;
        fp.prefix_event_count = prefix_count;
        fp.enable_prefix_snapshot = true;

        std::vector<std::complex<int16_t>> full;
        full.reserve(h.synth.max_native_samples());
        TxSparseSynthStats fs;
        BOOST_REQUIRE_MESSAGE(
            h.synth.synthesize_sc16(events.data(), events.size(), packet, fp,
                                    full, &fs, &h.err),
            h.err);

        for (int round = 0; round < 3; ++round) {
            if (round == 0)
                h.synth.invalidate_prefix_snapshot();
            TxSparseSynthSplitOutput split;
            std::vector<std::complex<int16_t>> tail;
            split.tail_sc16 = &tail;
            TxSparseSynthStats ss;
            BOOST_REQUIRE_MESSAGE(
                h.synth.synthesize_split_sc16(
                    events.data(), prefix_count,
                    events.data() + prefix_count, events.size() - prefix_count,
                    packet, fp, split, &ss, &h.err),
                h.err);
            BOOST_REQUIRE(split.prefix_ref);
            BOOST_CHECK_EQUAL(split.prefix_samples, ss.prefix_samples);
            BOOST_CHECK_EQUAL(split.total_native_samples, full.size());
            BOOST_CHECK_EQUAL(split.prefix_ref->prefix_samples,
                              split.prefix_samples);
            BOOST_CHECK_EQUAL(split.prefix_samples + tail.size(), full.size());
            // round 0 builds, rounds 1-2 hit the immutable snapshot.
            BOOST_CHECK_EQUAL(ss.prefix_hit, round != 0);

            std::vector<std::complex<int16_t>> joined;
            joined.reserve(full.size());
            joined.insert(joined.end(), split.prefix_ref->sc16.begin(),
                          split.prefix_ref->sc16.begin() +
                              static_cast<std::ptrdiff_t>(
                                  split.prefix_samples));
            joined.insert(joined.end(), tail.begin(), tail.end());
            BOOST_CHECK_MESSAGE(same_sc16(joined, full),
                                "split/full mismatch cfo=" << cfo);
        }
    }
}

BOOST_AUTO_TEST_CASE(tx_sparse_split_lru_survives_code_hopping)
{
    const auto p = legacy_taps(48);
    const auto& rt = tx_48_65_taps();
    const size_t packet = 8000;
    auto events = make_events(packet, p.size(), 6, true, 91u);
    const size_t prefix_count = events.size() / 2;

    SplitHarness h;
    BOOST_REQUIRE(h.prepare(rt, p, packet));

    TxSparseSynthFrameParams fp;
    fp.pulse_taps = h.pulse.data();
    fp.pulse_len = h.pulse.size();
    fp.gain_mode = TxGainMode::ExplicitScale;
    fp.sc16_scale = 900.0f;
    fp.enable_prefix_snapshot = true;

    // Four distinct prefixes (a code-hopping burst) cycled twice.  The 8-slot
    // LRU must keep all four, so the second cycle is a pure hit.
    std::vector<std::vector<std::complex<int16_t>>> reference(4);
    for (int cycle = 0; cycle < 2; ++cycle) {
        for (int code = 0; code < 4; ++code) {
            for (size_t i = 0; i < prefix_count; ++i)
                events[i].sign = ((i + size_t(code)) & 1u) ? 1 : -1;
            fp.prefix_generation = 0x100u + static_cast<uint64_t>(code);
            std::vector<std::complex<int16_t>> tail;
            TxSparseSynthSplitOutput split;
            split.tail_sc16 = &tail;
            TxSparseSynthStats ss;
            BOOST_REQUIRE_MESSAGE(
                h.synth.synthesize_split_sc16(
                    events.data(), prefix_count,
                    events.data() + prefix_count, events.size() - prefix_count,
                    packet, fp, split, &ss, &h.err),
                h.err);
            BOOST_CHECK_EQUAL(ss.prefix_hit, cycle != 0);
            std::vector<std::complex<int16_t>> joined = split.prefix_ref->sc16;
            joined.insert(joined.end(), tail.begin(), tail.end());
            if (cycle == 0) {
                reference[static_cast<size_t>(code)] = joined;
            } else {
                BOOST_CHECK(same_sc16(joined,
                                      reference[static_cast<size_t>(code)]));
            }
        }
    }
}

BOOST_AUTO_TEST_CASE(tx_sparse_split_trusted_and_saturation)
{
    const auto p = legacy_taps(48);
    const auto& rt = tx_48_65_taps();
    const size_t packet = 6000;
    const auto events = make_events(packet, p.size(), 4, true, 55u);
    const size_t prefix_count = events.size() / 2;

    SplitHarness h;
    BOOST_REQUIRE(h.prepare(rt, p, packet));

    TxSparseSynthFrameParams fp;
    fp.pulse_taps = h.pulse.data();
    fp.pulse_len = h.pulse.size();
    fp.gain_mode = TxGainMode::ExplicitScale;
    fp.sc16_scale = 1.0e8f; // saturates nearly every sample
    fp.enable_prefix_snapshot = false;

    std::vector<std::complex<int16_t>> tail_a, tail_b;
    TxSparseSynthSplitOutput sa, sb;
    sa.tail_sc16 = &tail_a;
    sb.tail_sc16 = &tail_b;
    TxSparseSynthStats sta, stb;

    fp.events_trusted = true;
    BOOST_REQUIRE(h.synth.synthesize_split_sc16(
        events.data(), prefix_count, events.data() + prefix_count,
        events.size() - prefix_count, packet, fp, sa, &sta, &h.err));
    fp.events_trusted = false;
    BOOST_REQUIRE(h.synth.synthesize_split_sc16(
        events.data(), prefix_count, events.data() + prefix_count,
        events.size() - prefix_count, packet, fp, sb, &stb, &h.err));

    // No prefix snapshot requested: the tail holds the whole frame.
    BOOST_CHECK(!sa.prefix_ref);
    BOOST_CHECK_EQUAL(sa.prefix_samples, 0u);
    BOOST_CHECK_EQUAL(sa.total_native_samples, tail_a.size());
    BOOST_CHECK_EQUAL_COLLECTIONS(tail_a.begin(), tail_a.end(),
                                  tail_b.begin(), tail_b.end());
    BOOST_CHECK_EQUAL(sta.saturated, stb.saturated);
    BOOST_CHECK_GT(sta.saturated, 0u);

    // Scalar reference must count the same saturations.
    {
        SimdGuard guard(true);
        fp.events_trusted = false;
        std::vector<std::complex<int16_t>> tail_c;
        TxSparseSynthSplitOutput sc;
        sc.tail_sc16 = &tail_c;
        TxSparseSynthStats stc;
        BOOST_REQUIRE(h.synth.synthesize_split_sc16(
            events.data(), prefix_count, events.data() + prefix_count,
            events.size() - prefix_count, packet, fp, sc, &stc, &h.err));
        BOOST_CHECK_EQUAL_COLLECTIONS(tail_a.begin(), tail_a.end(),
                                      tail_c.begin(), tail_c.end());
        BOOST_CHECK_EQUAL(sta.saturated, stc.saturated);
    }
}

BOOST_AUTO_TEST_CASE(tx_sparse_prefix_snapshot_outlives_synth)
{
    const auto p = legacy_taps(48);
    const auto& rt = tx_48_65_taps();
    const size_t packet = 4000;
    const auto events = make_events(packet, p.size(), 4, true, 77u);
    const size_t prefix_count = events.size() / 2;

    std::shared_ptr<const openuwb::hrp::tx::TxPrefixSnapshot> held_ref;
    std::vector<std::complex<int16_t>> expected_prefix;
    {
        auto h = std::make_unique<SplitHarness>();
        BOOST_REQUIRE(h->prepare(rt, p, packet));

        TxSparseSynthFrameParams fp;
        fp.pulse_taps = h->pulse.data();
        fp.pulse_len = h->pulse.size();
        fp.gain_mode = TxGainMode::ExplicitScale;
        fp.sc16_scale = 800.0f;
        fp.enable_prefix_snapshot = true;
        fp.prefix_generation = 0xDEADu;

        std::vector<std::complex<int16_t>> tail;
        TxSparseSynthSplitOutput split;
        split.tail_sc16 = &tail;
        TxSparseSynthStats st;
        BOOST_REQUIRE(h->synth.synthesize_split_sc16(
            events.data(), prefix_count, events.data() + prefix_count,
            events.size() - prefix_count, packet, fp, split, &st, &h->err));
        BOOST_REQUIRE(split.prefix_ref);
        expected_prefix = split.prefix_ref->sc16;
        held_ref = std::move(split.prefix_ref);
        // Destroy SplitHarness & TxSparseSynth while held_ref is still alive.
    }

    BOOST_REQUIRE(held_ref);
    BOOST_CHECK_EQUAL_COLLECTIONS(held_ref->sc16.begin(), held_ref->sc16.end(),
                                  expected_prefix.begin(),
                                  expected_prefix.end());
    held_ref.reset();
}

BOOST_AUTO_TEST_CASE(tx_sparse_prefix_saturation_and_nonfinite)
{
    const auto p = legacy_taps(48);
    const auto& rt = tx_48_65_taps();
    const size_t packet = 4000;
    const auto events = make_events(packet, p.size(), 4, true, 88u);
    const size_t prefix_count = events.size() / 2;

    SplitHarness h;
    BOOST_REQUIRE(h.prepare(rt, p, packet));

    TxSparseSynthFrameParams fp;
    fp.pulse_taps = h.pulse.data();
    fp.pulse_len = h.pulse.size();
    fp.gain_mode = TxGainMode::ExplicitScale;
    fp.sc16_scale = 1.0e8f; // saturates both prefix and tail
    fp.enable_prefix_snapshot = true;
    fp.prefix_generation = 0x555u;

    std::vector<std::complex<int16_t>> full_out;
    TxSparseSynthStats st_full;
    fp.prefix_event_count = 0;
    fp.enable_prefix_snapshot = false;
    BOOST_REQUIRE(h.synth.synthesize_sc16(events.data(), events.size(), packet,
                                          fp, full_out, &st_full, &h.err));
    BOOST_CHECK_GT(st_full.saturated, 0u);

    fp.enable_prefix_snapshot = true;
    for (int iter = 0; iter < 2; ++iter) {
        std::vector<std::complex<int16_t>> tail;
        TxSparseSynthSplitOutput split;
        split.tail_sc16 = &tail;
        TxSparseSynthStats st_split;
        BOOST_REQUIRE(h.synth.synthesize_split_sc16(
            events.data(), prefix_count, events.data() + prefix_count,
            events.size() - prefix_count, packet, fp, split, &st_split,
            &h.err));
        BOOST_CHECK_EQUAL(st_split.prefix_hit, iter == 1);
        BOOST_CHECK_EQUAL(st_split.saturated, st_full.saturated);
        BOOST_CHECK_CLOSE(st_split.peak_abs, st_full.peak_abs, 1e-4f);
    }

    // Non-finite pulse tap must fail closed and must not poison subsequent
    // valid frames.
    std::vector<float> bad_pulse = h.pulse;
    bad_pulse[0] = std::numeric_limits<float>::quiet_NaN();
    fp.pulse_taps = bad_pulse.data();
    fp.prefix_generation = 0x666u;
    {
        std::vector<std::complex<int16_t>> tail;
        TxSparseSynthSplitOutput split;
        split.tail_sc16 = &tail;
        TxSparseSynthStats st_bad;
        BOOST_CHECK(!h.synth.synthesize_split_sc16(
            events.data(), prefix_count, events.data() + prefix_count,
            events.size() - prefix_count, packet, fp, split, &st_bad,
            &h.err));
        BOOST_CHECK(st_bad.non_finite);
    }

    // Subsequent valid call with the original pulse must succeed.
    fp.pulse_taps = h.pulse.data();
    {
        std::vector<std::complex<int16_t>> tail;
        TxSparseSynthSplitOutput split;
        split.tail_sc16 = &tail;
        TxSparseSynthStats st_ok;
        BOOST_REQUIRE(h.synth.synthesize_split_sc16(
            events.data(), prefix_count, events.data() + prefix_count,
            events.size() - prefix_count, packet, fp, split, &st_ok, &h.err));
        BOOST_CHECK(!st_ok.non_finite);
        BOOST_CHECK_EQUAL(st_ok.saturated, st_full.saturated);
    }
}

BOOST_AUTO_TEST_CASE(tx_sparse_prefix_boundary_same_q_no_double_count)
{
    // Regression for #6: with L=48, M=65, consecutive offsets 100 and 101
    // both map to q = floor(100*48/65) = floor(101*48/65) = 73.
    // synthesize_sc16 with prefix_event_count=1 must not double-count event 0.
    const auto p = legacy_taps(48);
    const auto& rt = tx_48_65_taps();
    const size_t packet = 512;

    SplitHarness h;
    BOOST_REQUIRE(h.prepare(rt, p, packet));

    std::vector<TxPulseEvent> evs = {
        { 100u, 1 },
        { 101u, 1 },
        { 250u, -1 },
    };

    TxSparseSynthFrameParams fp;
    fp.pulse_taps = h.pulse.data();
    fp.pulse_len = h.pulse.size();
    fp.gain_mode = TxGainMode::ExplicitScale;
    fp.sc16_scale = 2000.0f;
    fp.digital_cfo_hz = 0.0;

    std::vector<std::complex<int16_t>> ref_out, pref_out;
    TxSparseSynthStats st_ref, st_pref;

    fp.enable_prefix_snapshot = false;
    fp.prefix_event_count = 0;
    BOOST_REQUIRE_MESSAGE(
        h.synth.synthesize_sc16(evs.data(), evs.size(), packet, fp,
                                ref_out, &st_ref, &h.err),
        h.err);

    fp.enable_prefix_snapshot = true;
    fp.prefix_event_count = 1;
    fp.prefix_generation = 0x777u;
    BOOST_REQUIRE_MESSAGE(
        h.synth.synthesize_sc16(evs.data(), evs.size(), packet, fp,
                                pref_out, &st_pref, &h.err),
        h.err);
    BOOST_CHECK(same_sc16(pref_out, ref_out));
}


