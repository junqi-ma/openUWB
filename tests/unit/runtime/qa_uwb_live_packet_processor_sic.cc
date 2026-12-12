/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * QA for the optional SIC stage inside openuwb::runtime::rx::RxBurstProcessor.
 *
 * Coverage:
 *   1. --sic off is bit-for-bit the pre-SIC packet path (no SIC state, no
 *      timing split change);
 *   2. fail-open: a missing / too-weak interferer degrades to L0_Bypass and
 *      the unmodified work window still decodes the target packet;
 *   3. a synthetic target (QM35825 code 9, 64 SYNC, 4z2) + strong DW1000
 *      interferer (code 11, 128 SYNC, DW-8) collision window: SIC off fails,
 *      preamble/full/auto recover the target FCS, and repeated windows leave no
 *      state behind.
 */

#include <boost/test/unit_test.hpp>

#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/phy/hrp/rx/demod_config.h>
#include <openuwb/phy/hrp/tx/modulator.h>
#include <openuwb/runtime/rx/continuous_rx_engine.h>
#include <openuwb/runtime/rx/lock_feedback_queue.h>
#include <openuwb/runtime/rx/rx_burst_processor.h>
#include <openuwb/runtime/rx/rx_worker_pool.h>
#include <openuwb/sic/sic_unified.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <future>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#ifndef UWB_TESTDATA_DIR
#define UWB_TESTDATA_DIR "testdata"
#endif

namespace {

using namespace openuwb;
using cf = std::complex<float>;
using sc16 = std::complex<int16_t>;

constexpr size_t kSps = 1016;

std::string testdata_path(const std::string& rel)
{
#ifdef UWB_SOURCE_DATA_DIR
    {
        const std::string cand = std::string(UWB_SOURCE_DATA_DIR) + "/" + rel;
        std::ifstream f(cand, std::ios::binary);
        if (f)
            return cand;
    }
#endif
    return std::string(UWB_TESTDATA_DIR) + "/" + rel;
}

std::vector<float> load_f32(const std::string& rel)
{
    std::ifstream f(testdata_path(rel), std::ios::binary | std::ios::ate);
    BOOST_REQUIRE_MESSAGE(f, "cannot open " + rel);
    const auto bytes = static_cast<size_t>(f.tellg());
    BOOST_REQUIRE_EQUAL(bytes % sizeof(float), 0u);
    f.seekg(0);
    std::vector<float> v(bytes / sizeof(float));
    f.read(reinterpret_cast<char*>(v.data()), static_cast<std::streamsize>(bytes));
    BOOST_REQUIRE(f);
    return v;
}

const std::vector<float>& rx_taps()
{
    static const auto taps =
        load_f32("resampler_65_48/taps_realtime_eq16.txt");
    return taps;
}

const std::vector<float>& tx_taps()
{
    static const auto taps = load_f32("resampler_tx/tx_48_65.f32");
    return taps;
}

std::vector<cf> load_cf32(const std::string& rel)
{
    std::ifstream f(testdata_path(rel), std::ios::binary | std::ios::ate);
    BOOST_REQUIRE_MESSAGE(f, "cannot open " + rel);
    const auto bytes = static_cast<size_t>(f.tellg());
    BOOST_REQUIRE_EQUAL(bytes % sizeof(cf), 0u);
    f.seekg(0);
    std::vector<cf> v(bytes / sizeof(cf));
    f.read(reinterpret_cast<char*>(v.data()), static_cast<std::streamsize>(bytes));
    BOOST_REQUIRE(f);
    return v;
}

const std::vector<cf>& reference_sync()
{
    static const auto sync = load_cf32("reference_preamble.bin");
    BOOST_REQUIRE_EQUAL(sync.size(), kSps);
    return sync;
}

struct PacketSpec {
    size_t code;
    size_t reps;
    const char* sfd;
    size_t psdu_bytes;
    uint32_t seed;
};

struct WavePacket {
    std::vector<uint8_t> wire;
    std::vector<cf> wave;
};

size_t sfd_symbols(const char* sfd)
{
    const auto seq = openuwb::hrp::GetSfdSequence(sfd);
    BOOST_REQUIRE(!seq.empty());
    return seq.size();
}

WavePacket make_packet(const PacketSpec& spec)
{
    WavePacket p;
    p.wire = openuwb::hrp::tx::make_random_psdu(spec.psdu_bytes - 2, spec.seed, true);

    openuwb::hrp::tx::ModConfig cfg;
    cfg.code_index = spec.code;
    cfg.sync_repetitions = spec.reps;
    cfg.sfd_mode = spec.sfd;
    cfg.peak_amplitude = 0.8f;

    const size_t count = openuwb::hrp::tx::packet_samples_998p4(
        spec.reps, sfd_symbols(spec.sfd), p.wire.size(), false, &cfg.pulse);
    openuwb::hrp::tx::ModScratch scratch;
    scratch.reserve(127, count);
    p.wave.resize(count);
    size_t written = 0;
    BOOST_REQUIRE(openuwb::hrp::tx::modulate_waveform(p.wire.data(), p.wire.size(), cfg, scratch,
                                    p.wave.data(), p.wave.size(), written));
    BOOST_REQUIRE_EQUAL(written, count);
    return p;
}

// Work-grid CF32 -> 737.28 MS/s native SC16 using the frozen TX taps.  This is
// the inverse of the RX 65/48 resampler the RxBurstProcessor runs, so the test
// exercises the real live path instead of injecting work-rate samples.
std::vector<sc16> to_native_sc16(const std::vector<cf>& work)
{
    openuwb::dsp::RationalResampler48_65Core tx(tx_taps());
    tx.reset();
    std::vector<cf> out(tx.expected_output_length(work.size()));
    auto r = tx.process(work.data(), work.size(), out.data(), out.size());
    size_t made = r.produced;
    while (made < out.size()) {
        const size_t n = tx.flush(out.data() + made, out.size() - made);
        if (!n)
            break;
        made += n;
    }
    out.resize(made);

    std::vector<sc16> native(out.size());
    for (size_t i = 0; i < out.size(); ++i) {
        const float re = std::max(-32768.f, std::min(32767.f,
            std::round(out[i].real() * 32767.f)));
        const float im = std::max(-32768.f, std::min(32767.f,
            std::round(out[i].imag() * 32767.f)));
        native[i] = sc16(static_cast<int16_t>(re), static_cast<int16_t>(im));
    }
    return native;
}

openuwb::hrp::rx::DemodConfig target_profile()
{
    openuwb::hrp::rx::DemodConfig p;
    p.frame.code_index = 9;
    p.frame.sync_repetitions = 64;
    p.frame.sfd_mode = "4z2";
    p.cir.repetitions = 54;
    return p;
}

openuwb::runtime::rx::PacketSicOptions make_sic_options(sic::SicPolicy policy)
{
    openuwb::runtime::rx::PacketSicOptions options;
    options.enabled = true;
    auto& cfg = options.config;
    cfg.policy = policy;
    cfg.backend = sic::SicEstimatorBackend::Ipatov;
    cfg.comm_code = 11;       // DW1000 interferer
    cfg.sync_reps = 128;
    cfg.samples_per_symbol = kSps;
    cfg.sample_rate = 998.4e6;
    cfg.sfd_mode = "decawave"; // operator name dw-8
    cfg.fit_reps = 8;
    cfg.roi_lo = 0;
    cfg.roi_hi = 0;
    cfg.sub_roi_lo = 0;
    cfg.sub_roi_hi = 0;
    cfg.observed_end_sample = 0;
    return options;
}

// One SYNC symbol of the interferer, tiled into a preamble template.  Kept
// local to the test so the PacketSicOptions contract does not depend on the
// application's resource-root resolver.
void attach_sic_templates(openuwb::runtime::rx::PacketSicOptions& options)
{
    static std::vector<cf> sync;
    static std::vector<cf> preamble;
    static bool ready = false;
    if (!ready) {
        openuwb::hrp::tx::ModConfig cfg;
        cfg.code_index = options.config.comm_code;
        cfg.sync_repetitions = 1;
        cfg.sfd_mode = options.config.sfd_mode;
        cfg.peak_amplitude = 0.8f;
        openuwb::hrp::tx::ModScratch scratch;
        const size_t cap = 64 * kSps;
        scratch.reserve(1, cap);
        std::vector<cf> prefix(cap);
        size_t n = 0;
        BOOST_REQUIRE(openuwb::hrp::tx::modulate_prefix_waveform(cfg, scratch, prefix.data(),
                                                    prefix.size(), n));
        BOOST_REQUIRE_GE(n, kSps);
        sync.assign(prefix.begin(), prefix.begin() + kSps);
        preamble.reserve(options.config.sync_reps * sync.size());
        for (size_t rep = 0; rep < options.config.sync_reps; ++rep)
            preamble.insert(preamble.end(), sync.begin(), sync.end());
        ready = true;
    }
    options.templates.sync = sync.data();
    options.templates.sync_len = sync.size();
    options.templates.preamble = preamble.data();
    options.templates.preamble_len = preamble.size();
}

openuwb::runtime::rx::PacketRequest request_at(size_t target_work_sample, uint64_t id)
{
    openuwb::runtime::rx::PacketRequest req;
    req.id = id;
    req.seed = static_cast<int64_t>(target_work_sample);
    req.window_start = 0;
    req.predicted_rel_work = static_cast<int64_t>(target_work_sample);
    req.guard = 0;
    return req;
}

struct MixedWindow {
    std::vector<sc16> native;
    size_t target_work = 0;
    std::vector<uint8_t> target_wire;
};

// The target starts 512 samples after a strong DW1000 preamble and is short
// enough (16 B PSDU) that the COMPLETE target packet sits inside the
// interferer's 128-SYNC + DW-8 prefix.  L1 therefore subtracts every sample
// that corrupts the target, while L2 additionally removes the interferer
// payload.  The interferer is ~6x the target amplitude and the mixture is
// normalized before SC16 quantization.
//
// `jammer_offset` places the interferer at a different absolute work sample
// (early, mid or late in the search window) and `cfo_hz` applies an
// independent carrier offset to the interferer, so the K-symbol coherent
// probe is exercised with both a phase ramp and different probe-grid phases.
MixedWindow make_mixed_window_at(uint32_t target_seed, float interferer_gain,
                                 size_t jammer_offset, double cfo_hz)
{
    const auto target = make_packet({9, 64, "4z2", 16, target_seed});
    const auto jammer = make_packet({11, 128, "decawave", 32, 0x44u});

    const size_t q_i = jammer_offset;
    // Put the whole target packet inside the interferer's SYNC+SFD span.  L1
    // then subtracts exactly the samples that corrupt the target preamble AND
    // payload, while an L2 transaction additionally removes the interferer
    // payload.  Both policies are therefore able to recover the target.
    const size_t q_t = q_i + 512;
    const size_t n = std::max(q_t + target.wave.size(),
                              q_i + jammer.wave.size()) + 4096;

    std::vector<cf> work(n, cf(0.f, 0.f));
    for (size_t i = 0; i < target.wave.size(); ++i)
        work[q_t + i] += target.wave[i];
    const double cfo_rad_per_sample =
        2.0 * M_PI * cfo_hz / 998.4e6;
    for (size_t i = 0; i < jammer.wave.size(); ++i) {
        const double phase = cfo_rad_per_sample * static_cast<double>(i);
        const cf rot(static_cast<float>(std::cos(phase)),
                     static_cast<float>(std::sin(phase)));
        work[q_i + i] += jammer.wave[i] * interferer_gain * rot;
    }

    // Keep the SC16 quantization unclipped.
    float peak = 0.f;
    for (const auto& v : work)
        peak = std::max(peak, std::max(std::abs(v.real()), std::abs(v.imag())));
    if (peak > 0.95f) {
        const float s = 0.95f / peak;
        for (auto& v : work)
            v *= s;
    }

    MixedWindow out;
    out.native = to_native_sc16(work);
    out.target_work = q_t;
    out.target_wire = target.wire;
    return out;
}

MixedWindow make_mixed_window(uint32_t target_seed, float interferer_gain)
{
    return make_mixed_window_at(target_seed, interferer_gain, 4096, 0.0);
}

std::vector<sc16> make_target_only_native(uint32_t seed)
{
    const auto target = make_packet({9, 64, "4z2", 32, seed});
    const size_t q_t = 4096;
    std::vector<cf> work(q_t + target.wave.size() + 4096, cf(0.f, 0.f));
    for (size_t i = 0; i < target.wave.size(); ++i)
        work[q_t + i] = 0.32f * target.wave[i];
    return to_native_sc16(work);
}

bool decoded_ok(const openuwb::hrp::rx::DemodResult& r)
{
    return r.status == openuwb::hrp::rx::DemodStatus::Success && r.payload.fcs_pass &&
           openuwb::runtime::rx::verify_packet_crc(r.payload.bytes);
}

// Everything a deterministic run must reproduce.  Stage timings are excluded.
void require_same_decode(const openuwb::hrp::rx::DemodResult& a,
                         const openuwb::hrp::rx::DemodResult& b)
{
    BOOST_REQUIRE_EQUAL(int(a.status), int(b.status));
    BOOST_REQUIRE_EQUAL(a.payload.fcs_pass, b.payload.fcs_pass);
    BOOST_REQUIRE(a.payload.bytes == b.payload.bytes);
    BOOST_REQUIRE_EQUAL(a.phr.ok, b.phr.ok);
    BOOST_REQUIRE_EQUAL(a.phr.psdu_length, b.phr.psdu_length);
    BOOST_REQUIRE(a.phr.phr_bits == b.phr.phr_bits);
    BOOST_REQUIRE_EQUAL(a.timing.ok, b.timing.ok);
    BOOST_REQUIRE_EQUAL(a.timing.preamble_start_sample, b.timing.preamble_start_sample);
    BOOST_REQUIRE_EQUAL(a.timing.detected_peaks, b.timing.detected_peaks);
    BOOST_REQUIRE_EQUAL(a.sfd.ok, b.sfd.ok);
    BOOST_REQUIRE_EQUAL(a.sfd.sfd_start_sample, b.sfd.sfd_start_sample);
    BOOST_REQUIRE_EQUAL(a.cir.first_path_sample, b.cir.first_path_sample);
    BOOST_REQUIRE_EQUAL(a.cir.soft_chip_count, b.cir.soft_chip_count);
    BOOST_REQUIRE_CLOSE(a.cfo.cfo_hz, b.cfo.cfo_hz, 1e-6);
}

} // namespace


BOOST_AUTO_TEST_SUITE(live_packet_processor_sic)

BOOST_AUTO_TEST_CASE(disabled_sic_is_packet_equivalent)
{
    const auto native = make_target_only_native(0x1234u);
    const auto profile = target_profile();

    openuwb::runtime::rx::RxBurstProcessor baseline(rx_taps(), reference_sync(), 450000);
    openuwb::runtime::rx::RxBurstProcessor off(rx_taps(), reference_sync(), 450000,
                              openuwb::runtime::rx::PacketSicOptions{});

    for (uint64_t id = 1; id <= 3; ++id) {
        const auto req = request_at(4096, id);
        const auto a = baseline.process(req, native.data(), native.size(),
                                        profile, false);
        const auto b = off.process(req, native.data(), native.size(),
                                   profile, false);
        require_same_decode(a.decoded, b.decoded);
        BOOST_CHECK(!b.sic_executed);
        BOOST_CHECK(b.sic_end == b.resample_end);
        BOOST_CHECK_EQUAL(std::string(b.sic_reason), "off");
    }
}

BOOST_AUTO_TEST_CASE(fail_open_without_interferer_keeps_target)
{
    const auto native = make_target_only_native(0x2345u);
    const auto profile = target_profile();
    auto options = make_sic_options(sic::SicPolicy::AutoFallback);
    attach_sic_templates(options);

    openuwb::runtime::rx::RxBurstProcessor baseline(rx_taps(), reference_sync(), 450000);
    openuwb::runtime::rx::RxBurstProcessor sic(rx_taps(), reference_sync(), 450000,
                              std::move(options));

    const auto req = request_at(4096, 11);
    const auto a = baseline.process(req, native.data(), native.size(), profile,
                                    false);
    const auto b = sic.process(req, native.data(), native.size(), profile, false);

    BOOST_REQUIRE(decoded_ok(a.decoded));
    require_same_decode(a.decoded, b.decoded);
    BOOST_CHECK(b.sic_executed);
    BOOST_CHECK(b.sic_ok);
    // No code-11 packet exists: SIC must not claim a cancellation level and
    // the unmodified work window must be the demodulated one.
    BOOST_CHECK_EQUAL(int(b.sic_level),
                      int(sic::SicCancellationLevel::L0_Bypass));
    BOOST_CHECK(!b.sic_committed);
}

BOOST_AUTO_TEST_CASE(collision_requires_sic_and_recovers_target)
{
    const auto mixed = make_mixed_window(0x3456u, 6.0f);
    const auto profile = target_profile();

    openuwb::runtime::rx::RxBurstProcessor baseline(rx_taps(), reference_sync(), 450000);
    const auto req = request_at(mixed.target_work, 21);
    const auto off = baseline.process(req, mixed.native.data(),
                                      mixed.native.size(), profile, false);
    BOOST_TEST_MESSAGE("sic off: status=" << int(off.decoded.status)
                       << " fcs=" << off.decoded.payload.fcs_pass);
    BOOST_CHECK(!decoded_ok(off.decoded));

    for (const auto policy : {sic::SicPolicy::PreambleOnly,
                              sic::SicPolicy::FullPacket,
                              sic::SicPolicy::AutoFallback}) {
        auto options = make_sic_options(policy);
        attach_sic_templates(options);
        openuwb::runtime::rx::RxBurstProcessor processor(rx_taps(), reference_sync(),
                                        450000, std::move(options));
        const auto r = processor.process(req, mixed.native.data(),
                                         mixed.native.size(), profile, false);
        BOOST_TEST_MESSAGE("sic policy=" << int(policy)
                           << " level=" << int(r.sic_level)
                           << " ok=" << r.sic_ok
                           << " reason=" << r.sic_reason
                           << " fcs=" << r.decoded.payload.fcs_pass
                           << " status=" << int(r.decoded.status));
        BOOST_REQUIRE(r.sic_executed);
        BOOST_REQUIRE(r.sic_ok);
        BOOST_REQUIRE(r.sic_committed);
        BOOST_REQUIRE_GE(int(r.sic_level),
                         int(sic::SicCancellationLevel::L1_Preamble));
        BOOST_REQUIRE(decoded_ok(r.decoded));
        BOOST_CHECK(r.decoded.payload.bytes == mixed.target_wire);
    }
}

BOOST_AUTO_TEST_CASE(wide_probe_collision_offsets_and_cfo_recover)
{
    const auto profile = target_profile();
    // Different absolute offsets exercise different probe-grid phases and
    // backtrack distances; 50/100 kHz CFO exercise the K=4 coherent fold with
    // a real inter-symbol phase ramp.  Each geometry is reused by every policy
    // so packet synthesis is not repeated per configuration.
    const size_t offsets[3] = {4096, 98304, 196608};
    const double cfos[2] = {50e3, 100e3};
    unsigned cases = 0;
    for (size_t oi = 0; oi < 3; ++oi) {
        for (size_t ci = 0; ci < 2; ++ci) {
            const uint32_t seed = 0x7000u + static_cast<uint32_t>(oi * 10 + ci);
            const auto mixed = make_mixed_window_at(seed, 6.0f, offsets[oi],
                                                    cfos[ci]);
            for (const auto policy : {sic::SicPolicy::PreambleOnly,
                                      sic::SicPolicy::AutoFallback}) {
                auto options = make_sic_options(policy);
                attach_sic_templates(options);
                openuwb::runtime::rx::RxBurstProcessor processor(
                    rx_taps(), reference_sync(), 450000,
                    std::move(options));
                const auto req = request_at(
                    mixed.target_work, 300 + cases);
                const auto r = processor.process(
                    req, mixed.native.data(), mixed.native.size(),
                    profile, false);
                BOOST_TEST_MESSAGE("offset=" << offsets[oi]
                                   << " cfo=" << cfos[ci]
                                   << " policy=" << int(policy)
                                   << " level=" << int(r.sic_level)
                                   << " committed=" << r.sic_committed
                                   << " reason=" << r.sic_reason
                                   << " fcs=" << r.decoded.payload.fcs_pass);
                BOOST_REQUIRE_MESSAGE(r.sic_executed,
                                      "case " << cases << " SIC did not run");
                BOOST_REQUIRE_MESSAGE(r.sic_ok,
                                      "case " << cases << " SIC failed: "
                                      << r.sic_reason);
                BOOST_REQUIRE_MESSAGE(r.sic_committed,
                                      "case " << cases << " SIC did not commit");
                BOOST_REQUIRE_MESSAGE(
                    int(r.sic_level) >= int(sic::SicCancellationLevel::L1_Preamble),
                    "case " << cases << " level below L1");
                BOOST_REQUIRE_MESSAGE(decoded_ok(r.decoded),
                                      "case " << cases << " target FCS failed");
                BOOST_CHECK(r.decoded.payload.bytes == mixed.target_wire);
                ++cases;
            }
        }
    }
    BOOST_CHECK_EQUAL(cases, 12u);
}


BOOST_AUTO_TEST_CASE(on_demand_matches_full_native_window)
{
    using namespace openuwb::hrp::rx;
    using namespace openuwb::runtime::rx;
    constexpr size_t seed = 4096;
    RxBurstProcessor lazy(rx_taps(), reference_sync(), 320000);
    RxBurstProcessor eager(rx_taps(), reference_sync(), 320000);
    for (size_t bytes : {16u, 127u}) {
        const auto packet = make_packet({9, 64, "4z2", bytes, 0x539bu});
        std::vector<cf> work(seed + packet.wave.size() + 96000);
        std::copy(packet.wave.begin(), packet.wave.end(), work.begin() + seed);
        auto native = to_native_sc16(work);
        auto profile = target_profile();
        profile.timing.sync_strategy = SyncStrategy::Locked;
        auto req = request_at(seed, bytes);
        size_t complete_samples = 0;
        size_t sfd_samples = 0;
        for (size_t mode = 0; mode < 4; ++mode) {
            BOOST_TEST_CONTEXT("bytes=" << bytes << " mode=" << mode) {
                profile.decode.stop_after_sfd = mode == 1;
                profile.decode.stop_after_cir = mode == 2;
                if (mode == 3)
                    std::fill(native.begin(), native.end(), sc16{});
                const auto a = eager.process(req, native.data(), native.size(),
                                             profile, false, true);
                const auto b = lazy.process(req, native.data(), native.size(),
                                            profile, false);
                require_same_decode(a.decoded, b.decoded);
                const auto& x = a.decoded;
                const auto& y = b.decoded;
                BOOST_CHECK_EQUAL(x.timing.metric, y.timing.metric);
                BOOST_CHECK_EQUAL(x.timing.measured_period, y.timing.measured_period);
                BOOST_CHECK_EQUAL(x.cfo.cfo_hz, y.cfo.cfo_hz);
                BOOST_CHECK_EQUAL(x.sfd.sfd_end_sample, y.sfd.sfd_end_sample);
                BOOST_CHECK_EQUAL(x.sfd.metric, y.sfd.metric);
                BOOST_CHECK_EQUAL(x.cir.ok, y.cir.ok);
                BOOST_CHECK(x.cir.cir_raw_taps == y.cir.cir_raw_taps);
                BOOST_CHECK(x.cir.cir_filter_taps == y.cir.cir_filter_taps);
                BOOST_CHECK_EQUAL(x.ns_sfd.sfd_start_chip, y.ns_sfd.sfd_start_chip);
                BOOST_CHECK_EQUAL(x.ns_sfd.metric, y.ns_sfd.metric);
                BOOST_CHECK_LT(b.resampled_samples, a.resampled_samples);
                if (mode == 0) {
                    BOOST_REQUIRE(decoded_ok(y));
                    BOOST_CHECK(y.payload.bytes == packet.wire);
                    complete_samples = b.resampled_samples;
                } else if (mode < 3) {
                    BOOST_CHECK_EQUAL(int(y.status), int(DemodStatus::Success));
                    BOOST_CHECK_LT(b.resampled_samples, complete_samples);
                    if (mode == 1)
                        sfd_samples = b.resampled_samples;
                } else {
                    BOOST_CHECK_EQUAL(int(y.status), int(DemodStatus::TimingFailed));
                    BOOST_CHECK_LT(b.resampled_samples, sfd_samples);
                }
                BOOST_TEST_MESSAGE("materialized " << b.resampled_samples << " / "
                                   << a.resampled_samples << " work samples");
            }
        }
    }
}

BOOST_AUTO_TEST_CASE(auto_cir_resumes_without_sync_or_cir_estimation)
{
    using namespace openuwb::hrp::rx;
    using namespace openuwb::runtime::rx;
    constexpr size_t seed = 4096;
    const auto packet = make_packet({9, 64, "4z2", 16, 0x6445u});
    std::vector<cf> work(seed + packet.wave.size() + 32000);
    std::copy(packet.wave.begin(), packet.wave.end(), work.begin() + seed);
    // Preserve preamble and PHR while forcing the initial payload decode to fail.
    std::fill(work.begin() + seed + (64 + 8) * kSps + 21 * 1024 + 80 * 128,
              work.end(), cf{});
    const auto native = to_native_sc16(work);
    const auto req = request_at(seed, 64);
    const auto full = target_profile();
    auto bypass = full;
    bypass.cir.soft_chip_mode = CirSoftChipMode::Bypass;
    RxBurstProcessor lazy(rx_taps(), reference_sync(), native.size());
    RxBurstProcessor eager(rx_taps(), reference_sync(), native.size());
    const auto first = lazy.process(req, native.data(), native.size(), bypass, false);
    BOOST_REQUIRE(should_retry_full_cir(first.decoded, bypass, true));
    const auto resumed = lazy.process(req, native.data(), native.size(), bypass, true);
    const auto reference = eager.process(req, native.data(), native.size(), full, false, true);
    BOOST_REQUIRE(resumed.retried);
    require_same_decode(reference.decoded, resumed.decoded);
    BOOST_CHECK(reference.decoded.cir.cir_raw_taps == resumed.decoded.cir.cir_raw_taps);
    BOOST_CHECK_EQUAL(resumed.decoded.stage_timing_us, 0u);
    BOOST_CHECK_EQUAL(resumed.decoded.stage_cfo_us, 0u);
    BOOST_CHECK_EQUAL(resumed.decoded.stage_sfd_us, 0u);
    BOOST_CHECK_EQUAL(resumed.decoded.cir.cir_estimate_us, 0u);
    BOOST_CHECK_EQUAL(resumed.decoded.stage_cfo_rotation_passes, 0u);
    BOOST_CHECK_EQUAL(resumed.resampled_samples, first.resampled_samples);
}

BOOST_AUTO_TEST_CASE(long_sfd_prefix_and_rebased_cir_continuation)
{
    using namespace openuwb::hrp::rx;
    constexpr size_t seed = 4096;
    constexpr int64_t origin = 123456;
    auto full = target_profile();
    full.frame.sfd_mode = "4z4";
    const auto packet = make_packet({9, 64, "4z4", 16, 0x1d4cu});
    std::vector<cf> work(seed + packet.wave.size() + 8192);
    std::copy(packet.wave.begin(), packet.wave.end(), work.begin() + seed);
    DemodWorkspace workspace;
    workspace.reserve(work.size());
    auto bypass = full;
    bypass.cir.soft_chip_mode = CirSoftChipMode::Bypass;
    auto first = demodulate_burst(work.data(), work.size(), bypass, 9, origin + seed,
                                  origin, reference_sync(), workspace);
    BOOST_REQUIRE(first.cir.ok);
    const auto continued = demodulate_burst_from_cir(work.data(), work.size(),
        full, origin, std::move(first), workspace);
    const auto direct = demodulate_burst(work.data(), work.size(), full, 9, origin + seed,
                                         origin, reference_sync(), workspace);
    BOOST_REQUIRE(decoded_ok(direct));
    require_same_decode(direct, continued);
    BOOST_CHECK(continued.payload.bytes == packet.wire);
    BOOST_CHECK_EQUAL(continued.sfd_initial_predicted_sample,
                      direct.sfd_initial_predicted_sample);
    BOOST_CHECK_EQUAL(continued.sfd_bootstrap_detected_sample,
                      direct.sfd_bootstrap_detected_sample);
    BOOST_CHECK_EQUAL(continued.cfo.fit_first_peak_sample,
                      direct.cfo.fit_first_peak_sample);
    BOOST_CHECK_EQUAL(continued.ns_sfd.metric, direct.ns_sfd.metric);
    BOOST_CHECK_EQUAL(continued.cir.soft_fir_computed_chips, 32 * 508 + 17);
    BOOST_CHECK_EQUAL(continued.stage_cfo_rotation_passes, 0u);
    BOOST_CHECK_EQUAL(continued.cfo_refit_action, 0u);
    BOOST_CHECK_EQUAL(continued.cfo_refit_peaks, 0u);
    BOOST_CHECK_EQUAL(continued.cfo_refit_span_samples, 0u);

    const auto invalid = demodulate_burst_from_cir(work.data(), work.size(),
        full, origin, DemodResult{}, workspace);
    BOOST_CHECK_EQUAL(int(invalid.status), int(DemodStatus::InvalidInput));
}

BOOST_AUTO_TEST_CASE(mirrored_sc16_history_matches_wrapped_copy)
{
    using openuwb::runtime::rx::MirroredSc16Ring;
    constexpr size_t capacity = 32;
    constexpr size_t mirror = 8;
    MirroredSc16Ring ring(capacity, mirror);
    std::vector<sc16> data(2 * capacity + 8);
    for (size_t i = 0; i < data.size(); ++i)
        data[i] = sc16(static_cast<int16_t>(i + 1), -static_cast<int16_t>(2 * i));

    ring.write_block(0, data.data(), capacity - 3);
    ring.write_block(capacity - 3, data.data() + capacity - 3, 12);
    auto* dst = ring.direct_write_view(capacity + 9, capacity - 9);
    BOOST_REQUIRE(dst);
    std::copy_n(data.data() + capacity + 9, capacity - 9, dst);
    ring.publish_direct_write(capacity + 9, capacity - 9);
    dst = ring.direct_write_view(2 * capacity, mirror);
    BOOST_REQUIRE(dst);
    std::copy_n(data.data() + 2 * capacity, mirror, dst);
    ring.publish_direct_write(2 * capacity, mirror);

    for (size_t start = capacity + mirror; start <= 2 * capacity; ++start) {
        const auto* view = ring.contiguous_view(start, mirror);
        BOOST_REQUIRE(view);
        sc16 copy[mirror]{};
        ring.copy_window(start, copy, mirror);
        BOOST_CHECK_EQUAL(std::memcmp(view, copy, sizeof(copy)), 0);
        BOOST_CHECK_EQUAL(std::memcmp(view, data.data() + start, sizeof(copy)), 0);
    }
}

BOOST_AUTO_TEST_CASE(ring_headroom_waits_for_queued_reader_before_overwrite)
{
    using namespace openuwb::runtime::rx;
    using namespace std::chrono_literals;

    struct SlowSink final : ContinuousRxEventSink {
        std::mutex mutex;
        openuwb::support::ConditionVariable cv;
        size_t blocked = 0;
        bool proceed = false;
        std::array<openuwb::hrp::rx::DemodResult, 4> results;

        void info(std::string) override {}
        void snapshot(const FixedToneCancelStats&, uint64_t, size_t) override {}
        void finish(const RxSubmissionSummary&) override {}
        void result(uint64_t id, int64_t, const std::string&,
                    const openuwb::hrp::rx::DemodResult* value, double, bool,
                    const PacketCost*, const std::string&,
                    const openuwb::hrp::rx::DemodDiagnostics*) override
        {
            std::unique_lock<std::mutex> lock(mutex);
            if (value)
                results.at(id - 1) = *value;
            if (id <= 2) {
                ++blocked;
                cv.notify_all();
                cv.wait_for(lock, 5s, [&] { return proceed; });
            }
        }
    } sink;

    constexpr size_t seed = 4096;
    const auto packet = make_packet({9, 64, "4z2", 16, 0x31b2u});
    std::vector<cf> work(seed + packet.wave.size() + 12000);
    std::copy(packet.wave.begin(), packet.wave.end(), work.begin() + seed);
    const auto samples = to_native_sc16(work);
    ContinuousRxConfig cfg;
    cfg.worker_count = 2;
    cfg.pool_capacity = 3;
    cfg.window_capacity = samples.size();
    cfg.acquire_profile = target_profile();
    cfg.resampler_taps = rx_taps();
    constexpr size_t capacity = 1u << 19;
    MirroredSc16Ring ring(capacity, cfg.window_capacity);
    LockFeedbackQueue feedback(8);
    PacketWorkerPool workers(cfg, sink, reference_sync(), feedback);
    workers.start();

    auto req = request_at(seed, 1);
    req.window_start = capacity - 32; // crosses the physical end of the ring
    const int64_t written = req.window_start + static_cast<int64_t>(samples.size());
    ring.write_block(req.window_start, samples.data(), samples.size());
    BOOST_REQUIRE(workers.submit_zero_copy(req, samples.size(), ring, written));
    req.id = 2;
    BOOST_REQUIRE(workers.submit_zero_copy(req, samples.size(), ring, written));
    {
        std::unique_lock<std::mutex> lock(sink.mutex);
        BOOST_REQUIRE(sink.cv.wait_for(lock, 5s, [&] { return sink.blocked == 2; }));
    }
    BOOST_CHECK_EQUAL(workers.min_active_ring_start(),
                      std::numeric_limits<int64_t>::max());
    req.id = 3;
    BOOST_REQUIRE(workers.submit_zero_copy(req, samples.size(), ring, written));
    BOOST_CHECK_EQUAL(workers.min_active_ring_start(), req.window_start);

    // A short forward gap can publish after the queued reader. A full
    // wrap must time out without touching that reader's samples.
    const auto floor = written + 17 + 4096 - int64_t(capacity - ring.mirror_size());
    BOOST_CHECK(workers.wait_ring_headroom(floor, 25us));
    BOOST_CHECK(!workers.wait_ring_headroom(req.window_start + 1, 25us));
    std::array<sc16,4096> zeros{};
    ring.write_block(written + 17, zeros.data(), zeros.size());

    // Reserve an incoming block whose physical range contains the old packet.
    // The producer must block while the third job is queued behind both workers.
    const int64_t overwrite = req.window_start + capacity;
    std::vector<sc16> next(samples.size());
    std::promise<void> checking;
    auto started = checking.get_future();
    auto writer = std::async(std::launch::async, [&] {
        checking.set_value();
        if (!workers.wait_ring_headroom(overwrite + static_cast<int64_t>(next.size()) -
                                       static_cast<int64_t>(ring.ring_size() -
                                                            ring.mirror_size())))
            return false;
        ring.write_block(overwrite, next.data(), next.size());
        return true;
    });
    started.wait();
    const auto blocked = writer.wait_for(10ms);
    {
        std::lock_guard<std::mutex> lock(sink.mutex);
        sink.proceed = true;
        sink.cv.notify_all();
    }
    BOOST_CHECK(blocked == std::future_status::timeout);
    BOOST_REQUIRE(writer.get());
    BOOST_REQUIRE(workers.wait_drained_or_timeout(5s));

    // The smaller history only permits a copying submit, including across wrap.
    MirroredSc16Ring small_ring(capacity / 2, cfg.window_capacity);
    req.id = 4;
    small_ring.write_block(req.window_start, samples.data(), samples.size());
    BOOST_REQUIRE(workers.submit_zero_copy(req, samples.size(), small_ring, written));
    BOOST_CHECK_EQUAL(workers.min_active_ring_start(),
                      std::numeric_limits<int64_t>::max());
    small_ring.write_block(req.window_start, next.data(), next.size());
    workers.stop();
    BOOST_CHECK(workers.failure().empty());

    for (const auto& result : sink.results) {
        BOOST_REQUIRE(decoded_ok(result));
        BOOST_CHECK(result.payload.bytes == packet.wire);
        require_same_decode(result, sink.results.front());
        BOOST_CHECK(result.cir.cir_filter_taps == sink.results.front().cir.cir_filter_taps);
    }
    cfg.ring_lease_policy = RingLeasePolicy::EarlyCopy;
    SlowSink copied;
    PacketWorkerPool early(cfg, copied, reference_sync(), feedback);
    early.start();
    req.id = 1;
    ring.write_block(req.window_start, samples.data(), samples.size());
    BOOST_REQUIRE(early.submit_zero_copy(req, samples.size(), ring, written));
    BOOST_REQUIRE(early.wait_ring_headroom(req.window_start + 1, 500ms));
    ring.write_block(overwrite, next.data(), next.size());
    {
        std::lock_guard<std::mutex> guard(copied.mutex);
        copied.proceed = true;
        copied.cv.notify_all();
    }
    BOOST_REQUIRE(early.wait_drained_or_timeout(5s));
    early.stop();
    require_same_decode(copied.results.front(), sink.results.front());
    BOOST_CHECK(copied.results.front().payload.bytes == packet.wire);
    BOOST_CHECK(copied.results.front().cir.cir_filter_taps ==
                sink.results.front().cir.cir_filter_taps);

}

BOOST_AUTO_TEST_CASE(engine_tracks_transport_discontinuity)
{
    using namespace openuwb::runtime::rx;
    struct Source final : openuwb::radio::IRxStreamSource {
        int calls = 0;
        bool open() override { return true; }
        void close() override {}
        bool is_eof() const override { return calls >= 3; }
        double actual_rx_rate() const override { return 737.28e6; }
        size_t read_samples(sc16* dst,size_t,openuwb::radio::StreamReadMeta& m) override {
            if (++calls == 2) {
                m.start_sample_abs = 1024;
                m.out_of_sequence = m.is_gap = true;
                return 0;
            }
            if (calls == 3) {
                m.start_sample_abs = 1041;
                m.gap_samples = 17;
                m.is_gap = m.is_eof = true;
            }
            std::fill_n(dst,1024,sc16{});
            return 1024;
        }
    };
    struct Sink final : ContinuousRxEventSink {
        bool seen = false;
        void info(std::string s) override {
            if (s.find("RX_GAP sample=1041 error_code=0 gap_samples=17") == 0) seen = true;
        }
        void snapshot(const FixedToneCancelStats&, uint64_t, size_t) override {}
        void finish(const RxSubmissionSummary&) override {}
        void result(uint64_t, int64_t, const std::string&,
                    const openuwb::hrp::rx::DemodResult*, double, bool,
                    const PacketCost*, const std::string&,
                    const openuwb::hrp::rx::DemodDiagnostics*) override { BOOST_FAIL("cross-gap packet"); }
    } sink;
    ContinuousRxConfig cfg;
    cfg.pool_capacity = 1;
    cfg.lock_config.geometry.pre_guard = cfg.pre_guard;
    cfg.worker_count = 1;
    cfg.resampler_taps = rx_taps();
    cfg.sync_template = reference_sync();
    ContinuousRxEngine engine(cfg);
    BOOST_REQUIRE(engine.run(sink,std::make_unique<Source>()));
    BOOST_CHECK(sink.seen);
    BOOST_CHECK_EQUAL(engine.stats().rx_seq_errors,1);
    BOOST_CHECK_EQUAL(engine.stats().rx_lost_samples,17);
    BOOST_CHECK_EQUAL(engine.stats().rx_overflows,0);
}
BOOST_AUTO_TEST_CASE(worker_dc_matches_block_median)
{
    // Include a partial last block and saturation in both directions.
    using openuwb::runtime::rx::remove_rx_dc;
    std::vector<sc16> iq(65536+129, sc16(-24,16346));
    iq[1] = {32767,-32768};
    iq.back() = {100,16345};
    remove_rx_dc(iq.data(),65536);
    remove_rx_dc(iq.data()+65536,129);
    BOOST_CHECK(iq[1] == sc16(32767,-32768));
    BOOST_CHECK(iq.back() == sc16(124,-1));
    iq[1] = iq.back() = {};
    BOOST_CHECK(std::all_of(iq.begin(),iq.end(),[](sc16 v){return v == sc16{};}));
}
BOOST_AUTO_TEST_SUITE_END()
