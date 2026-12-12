// SPDX-License-Identifier: GPL-3.0-or-later
// Deliberately uses the packet API, not the stage aggregate.
#include <boost/test/unit_test.hpp>
#include <openuwb/phy/hrp/common/hrp_codec.h>
#include <openuwb/phy/hrp/tx/modulator.h>
#include "internal/execution_plan.h"
#include "bpm/bpm_correlator.h"
#include "channel/cir_estimator.h"
#include "fec/frame_decoder.h"
#include "internal/execution_plan.h"
#include "internal/rx_pipeline.h"
#include "packet_snr.h"
#include "sync/cfo_estimator.h"
#include <openuwb/phy/hrp/rx/demodulator.h>
#include <openuwb/dsp/resample_window.h>
#include <openuwb/runtime/core/bounded_slot_pool.h>
#include <openuwb/runtime/rx/rx_burst_processor.h>
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <map>
#include <mutex>
#include <random>
#include <string>
#include <utility>

using namespace openuwb;

namespace {

struct EnsureRecorder {
    std::vector<std::pair<size_t, size_t>> ranges;
    bool covers(size_t lo, size_t hi) const
    {
        for (const auto& r : ranges)
            if (r.first <= lo && r.second >= hi)
                return true;
        return false;
    }
};

void record_ensure(void* ctx, size_t lo, size_t hi) noexcept
{
    static_cast<EnsureRecorder*>(ctx)->ranges.emplace_back(lo, hi);
}

// Modulate one short frame, bury it in seeded AWGN at the requested
// work-domain (per-sample) SNR, and demodulate.  The noise power is set
// from the clean preamble mean power over the estimator's own 16-symbol
// window, so the expected estimate equals snr_db directly.
openuwb::hrp::rx::DemodResult demod_awgn_frame(
    double snr_db, uint32_t seed,
    const openuwb::hrp::rx::WorkSampleProvider* provider = nullptr)
{
    std::vector<uint8_t> wire(30);
    for (size_t j = 0; j < wire.size(); ++j)
        wire[j] = static_cast<uint8_t>(19 * j + 10);
    openuwb::hrp::tx::append_ieee_fcs(wire);

    openuwb::hrp::tx::ModConfig cfg;
    cfg.code_index = 10;
    cfg.sync_repetitions = 64;
    cfg.sfd_mode = "4z2";
    cfg.peak_amplitude = 0.8f;
    const size_t count = openuwb::hrp::tx::packet_samples_998p4(
        64, 8, wire.size(), false, &cfg.pulse);
    openuwb::hrp::tx::ModScratch mod_scratch;
    mod_scratch.reserve(127, count);
    std::vector<std::complex<float>> wave(count);
    size_t written = 0;
    BOOST_CHECK(openuwb::hrp::tx::modulate_waveform(
        wire.data(), wire.size(), cfg, mod_scratch,
        wave.data(), wave.size(), written));
    BOOST_CHECK_EQUAL(written, count);

    constexpr size_t kSigWindow = 16 * 1016;
    double psig = 0.0;
    for (size_t k = 0; k < std::min(kSigWindow, wave.size()); ++k)
        psig += std::norm(wave[k]);
    psig /= static_cast<double>(std::min(kSigWindow, wave.size()));
    const double pnoise = psig * std::pow(10.0, -snr_db / 10.0);
    const float sigma = static_cast<float>(std::sqrt(pnoise / 2.0));

    constexpr size_t kSeedPos = 9984;
    std::vector<std::complex<float>> iq(kSeedPos + count + 8192);
    std::mt19937 rng(seed);
    std::normal_distribution<float> gauss(0.0f, sigma);
    for (auto& z : iq)
        z = {gauss(rng), gauss(rng)};
    for (size_t k = 0; k < wave.size(); ++k)
        iq[kSeedPos + k] += wave[k];

    std::vector<std::complex<float>> sync(wave.begin(), wave.begin() + 1016);
    auto prof = openuwb::hrp::rx::DemodConfig::Default();
    prof.frame.code_index = 10;
    prof.frame.sfd_mode = "4z2";
    prof.timing.search_margin = 256;
    prof.timing.coarse_stride = 1;
    openuwb::hrp::rx::DemodScratch scratch;
    scratch.reserve(iq.size());
    return openuwb::hrp::rx::demodulate_burst(
        iq.data(), iq.size(), prof, 1, static_cast<int64_t>(kSeedPos), 0,
        sync, scratch, nullptr, provider);
}

} // namespace

BOOST_AUTO_TEST_SUITE(demod_contracts)

BOOST_AUTO_TEST_CASE(shared_codec_known_crc_and_field_inverse)
{
    const uint8_t bytes[] = {'1','2','3','4','5','6','7','8','9'};
    BOOST_CHECK_EQUAL(hrp::codec::crc16_802154(bytes, 9), 0x2189);
    for (int i = 1; i < 64; ++i)
        BOOST_CHECK_EQUAL(hrp::codec::rs_gf_mul(i, hrp::codec::rs_gf_inv(i)), 1);
}

BOOST_AUTO_TEST_CASE(packet_initialization_keeps_templates_and_workspace)
{
    openuwb::hrp::rx::DemodScratch scratch;
    scratch.reserve(100);
    scratch.bpm_phr.g0 = {1, 0};
    scratch.bpm_phr.decisions_valid = true;
    scratch.bpm_phr.pn = {1, -1};
    scratch.sfd_template_key = 42;
    const auto capacity = scratch.work.capacity();
    scratch.begin_packet();
    BOOST_CHECK(!scratch.bpm_phr.decisions_valid);
    BOOST_CHECK(scratch.bpm_phr.g0.empty());
    BOOST_CHECK_EQUAL(scratch.bpm_phr.pn.size(), 2u);
    BOOST_CHECK_EQUAL(scratch.sfd_template_key, 42u);
    BOOST_CHECK_EQUAL(scratch.work.capacity(), capacity);
}

BOOST_AUTO_TEST_CASE(one_grid_admission_controls_effective_path)
{
    // Both integer and fractional chip grids are admitted uniformly by the
    // unified fused SFO tracker without downgrading soft_chip_mode.
    openuwb::hrp::rx::DemodConfig profile;
    profile.cir.soft_chip_mode = openuwb::hrp::rx::CirSoftChipMode::Full;
    BOOST_CHECK(openuwb::hrp::rx::integer_chip_grid(2.0, 1e-6));
    BOOST_CHECK(!openuwb::hrp::rx::integer_chip_grid(2.0 * (1.0 - 27e-6), 1e-6));
    BOOST_CHECK(profile.cir.soft_chip_mode == openuwb::hrp::rx::CirSoftChipMode::Full);
}

template<class Resampler> void independent_windows()
{
    const std::vector<float> taps(1039, 0.01f);
    Resampler shared(taps), reference(taps);
    std::vector<std::complex<float>> work, expected;
    for (size_t count : {193u, 91u}) {
        std::vector<std::complex<int16_t>> input(count);
        for (size_t i = 0; i < count; ++i)
            input[i] = {int16_t(i * 11 - 250), int16_t(700 - i * 7)};
        const auto made = openuwb::dsp::resample_sc16_window(shared, input.data(), count,
                                                    1.f/32768, work);
        // Legacy one-window path, independent reset including full FIR tail.
        reference.reset();
        expected.resize(reference.expected_output_length(count));
        size_t produced = reference.process_sc16(input.data(), count, 1.f/32768,
                                                  expected.data(), expected.size()).produced;
        while (produced < expected.size()) {
            const auto n = reference.flush(expected.data() + produced, expected.size() - produced);
            BOOST_REQUIRE(n > 0);
            produced += n;
        }
        BOOST_REQUIRE_EQUAL(made, produced);
        BOOST_CHECK_EQUAL_COLLECTIONS(work.begin(), work.begin()+made,
                                      expected.begin(), expected.end());
    }
}
BOOST_AUTO_TEST_CASE(shared_resampling_preserves_reset_scaling_and_tail)
{
    independent_windows<openuwb::dsp::RationalResampler65_48Core>();
    independent_windows<openuwb::dsp::RationalResampler65_32Core>();
}

BOOST_AUTO_TEST_CASE(live_retry_policy_and_observation_provenance)
{
    openuwb::hrp::rx::DemodConfig profile;
    openuwb::hrp::rx::DemodResult decoded;
    decoded.timing.ok = decoded.sfd.ok = true;
    decoded.status = openuwb::hrp::rx::DemodStatus::PayloadFailed;
    BOOST_CHECK(openuwb::runtime::rx::should_retry_full_cir(decoded, profile, true));
    BOOST_CHECK(!openuwb::runtime::rx::should_retry_full_cir(decoded, profile, false));
    profile.decode.stop_after_sfd = true;
    BOOST_CHECK(!openuwb::runtime::rx::should_retry_full_cir(decoded, profile, true));
    openuwb::runtime::rx::PacketRequest request;
    request.id = 7; request.slot_index = 19; request.generation = 3;
    request.window_start = 10000; request.seed = 10048; request.target_slot = true;
    decoded.timing.preamble_start_sample = 65;
    const auto obs = openuwb::runtime::rx::make_lock_observation(request, decoded, 998.4e6, 737.28e6, 0);
    BOOST_CHECK_EQUAL(obs.observed_origin, 10048);
    BOOST_CHECK_EQUAL(obs.residual, 0);
    BOOST_CHECK_EQUAL(obs.schedule_generation, 3u);
    BOOST_CHECK_EQUAL(obs.slot_index, 19u);
    BOOST_CHECK_EQUAL(obs.packet_id, 7u);
    BOOST_CHECK(obs.from_target_window);
    BOOST_CHECK(!obs.fcs_pass);
    decoded.timing.ok = false;
    const auto failed = openuwb::runtime::rx::make_lock_observation(request, decoded, 998.4e6, 737.28e6, 0);
    BOOST_CHECK(!failed.timing_ok);
    BOOST_CHECK_EQUAL(failed.observed_origin, -1);
}

BOOST_AUTO_TEST_CASE(finalization_rebases_only_valid_sample_outputs)
{
    openuwb::hrp::rx::DemodResult result;
    result.timing.ok = true;
    result.timing.preamble_start_sample = 10;
    result.timing.preamble_start_uncropped = 10;
    openuwb::hrp::rx::DemodScratch scratch;
    scratch.peaks = {100, 1116};
    openuwb::hrp::rx::DemodDiagnostics diag;
    result.sfd.ok = true;
    result.sfd.sfd_start_sample = 2000;
    result.sfd.sfd_end_sample = 10127;
    result.sfd.sfd_start_chip = 123;
    const auto initial_cir_sample = result.cir.first_path_sample;
    openuwb::hrp::rx::finalize_demod_result(result, {}, 50000, &scratch, &diag);
    BOOST_CHECK_EQUAL(result.timing.preamble_start_sample, 50010);
    BOOST_CHECK_EQUAL(diag.timing.peak_samples[1], 51116);
    BOOST_CHECK_EQUAL(result.sfd.sfd_start_sample, 52000);
    BOOST_CHECK_EQUAL(result.sfd.sfd_start_chip, 123);
    BOOST_CHECK_EQUAL(result.cir.first_path_sample, initial_cir_sample);
    BOOST_CHECK_EQUAL(result.cfo.fit_first_peak_sample, -1);
}

BOOST_AUTO_TEST_CASE(live_submission_accounting_single_slot_deterministic)
{
    std::vector<std::complex<int16_t>> ring(16);
    for (size_t i = 0; i < ring.size(); ++i)
        ring[i] = {static_cast<int16_t>(100 + i), static_cast<int16_t>(-100 - i)};

    std::mutex state_mutex;
    std::condition_variable state_cv;
    bool job1_entered = false;
    bool release_worker = false;
    std::map<uint64_t, std::string> terminals;
    uint64_t submit_attempts = 0;
    uint64_t admitted = 0;
    uint64_t dropped_queue = 0;
    uint64_t demod_completed = 0;
    std::vector<std::complex<int16_t>> copied_iq;

    using PacketPool =
        openuwb::runtime::BoundedSlotPool<openuwb::runtime::rx::PacketJob>;
    PacketPool pool(/*capacity=*/1, [] { return openuwb::runtime::rx::PacketJob(8); });
    pool.start(/*num_workers=*/1, [&](size_t, PacketPool::WorkerLoop& loop) {
        loop.run([&](openuwb::runtime::rx::PacketJob& job) {
            {
                std::unique_lock<std::mutex> lock(state_mutex);
                copied_iq.assign(job.iq.begin(), job.iq.begin() + static_cast<long>(job.count));
                job1_entered = true;
                state_cv.notify_all();
                state_cv.wait(lock, [&] { return release_worker; });
            }
            std::lock_guard<std::mutex> lock(state_mutex);
            ++demod_completed;
            terminals[job.id] = "COMPLETED";
        });
    });

    auto submit_one = [&](uint64_t id, int64_t window_start, int64_t seed) -> bool {
        openuwb::runtime::rx::PacketRequest req;
        req.id = id;
        req.seed = seed;
        req.window_start = window_start;
        req.predicted_rel_work = 16;
        req.guard = 4;
        req.generation = 1;
        req.feeds_lock = true;
        ++submit_attempts;
        const bool ok = pool.submit([&](openuwb::runtime::rx::PacketJob& job) {
            static_cast<openuwb::runtime::rx::PacketRequest&>(job) = req;
            job.count = std::min<size_t>(8, job.iq.size());
            job.ready = std::chrono::steady_clock::now();
            if (job.count > 0 && !ring.empty()) {
                const size_t mask = ring.size() - 1;
                const size_t offset = static_cast<size_t>(req.window_start) & mask;
                const size_t first = std::min(job.count, ring.size() - offset);
                std::copy_n(ring.data() + offset, first, job.iq.data());
                if (job.count > first)
                    std::copy_n(ring.data(), job.count - first,
                                job.iq.data() + first);
            }
        });
        if (ok) {
            ++admitted;
        } else {
            std::lock_guard<std::mutex> lock(state_mutex);
            ++dropped_queue;
            terminals[req.id] = "DROPPED_QUEUE";
        }
        return ok;
    };

    BOOST_REQUIRE(submit_one(1, 12, 16));
    {
        std::unique_lock<std::mutex> lock(state_mutex);
        state_cv.wait(lock, [&] { return job1_entered; });
    }
    BOOST_CHECK(!submit_one(2, 2, 6));

    {
        std::lock_guard<std::mutex> lock(state_mutex);
        release_worker = true;
    }
    state_cv.notify_all();
    pool.stop();

    BOOST_CHECK_EQUAL(submit_attempts, 2u);
    BOOST_CHECK_EQUAL(admitted, 1u);
    BOOST_CHECK_EQUAL(dropped_queue, 1u);
    BOOST_CHECK_EQUAL(demod_completed, 1u);
    BOOST_CHECK_EQUAL(pool.backlog(), 0u);
    BOOST_REQUIRE_EQUAL(terminals.size(), 2u);
    BOOST_CHECK_EQUAL(terminals.at(1), "COMPLETED");
    BOOST_CHECK_EQUAL(terminals.at(2), "DROPPED_QUEUE");
    BOOST_REQUIRE_EQUAL(copied_iq.size(), 8u);
    for (size_t i = 0; i < 8; ++i)
        BOOST_CHECK(copied_iq[i] == ring[(12 + i) & 15]);
}

BOOST_AUTO_TEST_CASE(demod_window_range_geometry_and_derotated_span)
{
    using namespace openuwb::hrp::rx;

    // Clamping at both window boundaries and empty intervals.
    BOOST_CHECK(clamp_sample_range(-50, 0, 1000).empty());
    BOOST_CHECK(clamp_sample_range(1200, 1400, 1000).empty());
    BOOST_CHECK(clamp_sample_range(0, 100, 0).empty());
    BOOST_CHECK((clamp_sample_range(-20, 1500, 1000) == SampleRange{0, 1000}));

    // Same hi is never sufficient if lo does not cover the required start, and
    // CFO / phase origin must also match.
    const DerotatedSpan span{SampleRange{500, 2000}, 1250.0, 0, true};
    BOOST_CHECK(span.covers_with_cfo(SampleRange{500, 2000}, 1250.0, 0));
    BOOST_CHECK(span.covers_with_cfo(SampleRange{600, 1800}, 1250.0, 0));
    BOOST_CHECK(!span.covers_with_cfo(SampleRange{499, 2000}, 1250.0, 0));
    BOOST_CHECK(!span.covers_with_cfo(SampleRange{500, 2000}, 1250.5, 0));
    BOOST_CHECK(!span.covers_with_cfo(SampleRange{500, 2000}, 1250.0, 10));
    BOOST_CHECK(!span.covers_with_cfo(SampleRange{}, 1250.0, 0));

    // SFD window range: narrow vs wide rescue, boundary clamping and out-of-window.
    openuwb::hrp::rx::TimingResult timing;
    timing.measured_period = openuwb::hrp::kHrpSamplesPerSymbol;
    timing.preamble_start_sample = 40000;
    const size_t n = 608000;
    const size_t sfd_len = 8 * openuwb::hrp::kHrpSamplesPerSymbol;
    const SampleRange narrow_sfd = compute_sfd_window_range(
        n, timing, 256, sfd_len, /*include_wide_grid=*/false);
    const SampleRange wide_sfd = compute_sfd_window_range(
        n, timing, 256, sfd_len, /*include_wide_grid=*/true);
    BOOST_CHECK(!narrow_sfd.empty());
    BOOST_CHECK(wide_sfd.covers(narrow_sfd));
    BOOST_CHECK(wide_sfd.size() > narrow_sfd.size());
    BOOST_CHECK(compute_sfd_window_range(0, timing, 256, sfd_len, false).empty());
    BOOST_CHECK(compute_sfd_window_range(100000, timing, 256, sfd_len, false).empty());

    // Predicted single-pass range vs anchored prefix range under SFD origin shift.
    openuwb::hrp::rx::DemodConfig profile;
    profile.frame.code_index = 10;
    profile.frame.sync_repetitions = 256;
    profile.cir.repetitions = 246;
    profile.frame.sfd_mode = "4z2";
    profile.cfo.refit_skip_rad = 0.0;
    BOOST_CHECK(compute_predicted_single_pass_range(
                    n, profile, timing, narrow_sfd).empty());

    profile.cfo.refit_skip_rad = 0.1;
    const SampleRange predicted = compute_predicted_single_pass_range(
        n, profile, timing, narrow_sfd);
    BOOST_CHECK(!predicted.empty());

    openuwb::hrp::rx::TimingResult anchored_timing = timing;
    anchored_timing.preamble_start_sample +=
        static_cast<int64_t>(openuwb::hrp::kHrpSamplesPerSymbol) + 17;
    const SampleRange final_sfd = compute_sfd_window_range(
        n, anchored_timing, 256, sfd_len, false);
    const SampleRange anchored_int = compute_anchored_prefix_range(
        n, profile, anchored_timing, final_sfd);
    BOOST_CHECK(predicted.covers(anchored_int));
    BOOST_CHECK(anchored_int.hi < n);

    // Non-2x sample rate widens the anchored range to the full window.
    openuwb::hrp::rx::DemodConfig non_int_profile = profile;
    non_int_profile.sample_rate = 499.2e6 * 3.0;
    const SampleRange anchored_frac = compute_anchored_prefix_range(
        n, non_int_profile, anchored_timing, final_sfd);
    BOOST_CHECK((anchored_frac == SampleRange{0, n}));
    BOOST_CHECK(!predicted.covers(anchored_frac));

    // SFD-only mode bounds the anchored range strictly to final_sfd.
    profile.decode.stop_after_sfd = true;
    const SampleRange anchored_sfd_only = compute_anchored_prefix_range(
        n, profile, anchored_timing, final_sfd);
    BOOST_CHECK(anchored_sfd_only == final_sfd);
}

BOOST_AUTO_TEST_CASE(demod_frame_decode_paths_and_fallback_publication)
{
    std::vector<uint8_t> wire(30);
    for (size_t j = 0; j < wire.size(); ++j)
        wire[j] = static_cast<uint8_t>(19 * j + 10);
    openuwb::hrp::tx::append_ieee_fcs(wire);

    openuwb::hrp::tx::ModConfig cfg;
    cfg.code_index = 10;
    cfg.sync_repetitions = 64;
    cfg.sfd_mode = "4z2";
    cfg.peak_amplitude = 0.8f;
    const size_t count = openuwb::hrp::tx::packet_samples_998p4(
        64, 8, wire.size(), false, &cfg.pulse);
    openuwb::hrp::tx::ModScratch mod_scratch;
    mod_scratch.reserve(127, count);
    std::vector<std::complex<float>> wave(count);
    size_t written = 0;
    BOOST_REQUIRE(openuwb::hrp::tx::modulate_waveform(wire.data(), wire.size(), cfg,
                                    mod_scratch, wave.data(), wave.size(), written));
    BOOST_REQUIRE_EQUAL(written, count);

    constexpr size_t kSeed = 2048;
    std::vector<std::complex<float>> sync(wave.begin(), wave.begin() + 1016);
    std::vector<std::complex<float>> iq(kSeed + count + 2048, std::complex<float>(0.0f, 0.0f));
    std::copy(wave.begin(), wave.end(), iq.begin() + kSeed);

    auto base_profile = openuwb::hrp::rx::DemodConfig::Default();
    base_profile.frame.code_index = 10;
    base_profile.timing.search_margin = 256;
    base_profile.timing.coarse_stride = 1;

    openuwb::hrp::rx::DemodScratch scratch;
    scratch.reserve(iq.size());

    // The fused PHR + payload CMF is the only execution path.
    auto fused_profile = base_profile;
    openuwb::hrp::rx::DemodDiagnostics fused_diag;
    const auto fused_res = openuwb::hrp::rx::demodulate_burst(
        iq.data(), iq.size(), fused_profile, 101, kSeed, 0, sync, scratch,
        &fused_diag);
    BOOST_REQUIRE_EQUAL(static_cast<int>(fused_res.status),
                        static_cast<int>(openuwb::hrp::rx::DemodStatus::Success));
    BOOST_CHECK(fused_res.payload.fcs_pass);
    BOOST_CHECK(fused_res.payload.bytes == wire);
    BOOST_CHECK_EQUAL(fused_diag.telemetry.payload_bpm_attempts, 1u);
    BOOST_CHECK_EQUAL(fused_diag.telemetry.phr_bpm_attempts, 1u);
    BOOST_CHECK_EQUAL(fused_diag.telemetry.softchip_fallbacks, 0u);

    // 5. SFD-only early exit.
    auto sfd_only_profile = fused_profile;
    sfd_only_profile.decode.stop_after_sfd = true;
    const auto sfd_res = openuwb::hrp::rx::demodulate_burst(
        iq.data(), iq.size(), sfd_only_profile, 106, kSeed, 1000, sync, scratch);
    BOOST_REQUIRE_EQUAL(static_cast<int>(sfd_res.status),
                        static_cast<int>(openuwb::hrp::rx::DemodStatus::Success));
    BOOST_CHECK(sfd_res.sfd.ok);
    BOOST_CHECK(!sfd_res.cir.ok);
    BOOST_CHECK_EQUAL(sfd_res.stage_cir_us, 0u);
    BOOST_CHECK_EQUAL(sfd_res.stage_total_us,
                      sfd_res.stage_timing_us + sfd_res.stage_cfo_us +
                          sfd_res.stage_sfd_us);

    // 6. CIR-only early exit with large tap window (> 64) skips tail average.
    auto cir_only_profile = fused_profile;
    cir_only_profile.decode.stop_after_cir = true;
    cir_only_profile.cir.pre_samples = 16;
    cir_only_profile.cir.post_samples = 256;
    const auto cir_res = openuwb::hrp::rx::demodulate_burst(
        iq.data(), iq.size(), cir_only_profile, 107, kSeed, 1000, sync, scratch);
    BOOST_REQUIRE_EQUAL(static_cast<int>(cir_res.status),
                        static_cast<int>(openuwb::hrp::rx::DemodStatus::Success));
    BOOST_CHECK(cir_res.cir.ok);
    BOOST_CHECK_EQUAL(cir_res.cir.cir_raw_taps.size(), 272u);
    BOOST_CHECK(!scratch.cir_avg_tail_valid);
}

BOOST_AUTO_TEST_CASE(packet_snr_awgn_tracks_work_domain_snr)
{
    // Work-domain per-sample SNR 0/10/20 dB: estimate must be valid,
    // monotonic, and within +/-1.5 dB of the set point.
    float prev = -std::numeric_limits<float>::infinity();
    for (double snr_db : {0.0, 10.0, 20.0}) {
        const auto res = demod_awgn_frame(snr_db, 20261212u);
        BOOST_REQUIRE_EQUAL(static_cast<int>(res.status),
                            static_cast<int>(openuwb::hrp::rx::DemodStatus::Success));
        BOOST_CHECK(res.payload.fcs_pass);
        BOOST_REQUIRE(res.snr_valid);
        BOOST_CHECK(std::isfinite(res.snr_db));
        BOOST_CHECK_SMALL(std::abs(double(res.snr_db) - snr_db), 1.5);
        BOOST_CHECK_GT(res.snr_db, prev);
        prev = res.snr_db;
    }
}

BOOST_AUTO_TEST_CASE(packet_snr_provider_path_materializes_windows)
{
    EnsureRecorder recorder;
    openuwb::hrp::rx::WorkSampleProvider provider{&record_ensure, &recorder};
    const auto res = demod_awgn_frame(10.0, 4242u, &provider);
    BOOST_REQUIRE_EQUAL(static_cast<int>(res.status),
                        static_cast<int>(openuwb::hrp::rx::DemodStatus::Success));
    BOOST_REQUIRE(res.snr_valid);
    BOOST_CHECK_SMALL(std::abs(double(res.snr_db) - 10.0), 1.5);

    // window_start == 0 here, so the published origin is window-relative:
    // both estimator windows must have been materialized via the provider.
    const size_t p0 = static_cast<size_t>(res.timing.preamble_start_sample);
    BOOST_REQUIRE_GT(p0, 64 + 256);
    const size_t noise_hi = p0 - 64;
    const size_t noise_lo = noise_hi - std::min<size_t>(noise_hi, 2048);
    BOOST_CHECK(recorder.covers(noise_lo, noise_hi));
    const size_t period = static_cast<size_t>(
        std::llround(res.timing.measured_period > 0.0
                         ? res.timing.measured_period
                         : double(openuwb::hrp::kHrpSamplesPerSymbol)));
    BOOST_CHECK(recorder.covers(p0, p0 + 16 * period));
}

BOOST_AUTO_TEST_CASE(packet_snr_time_domain_boundaries)
{
    using namespace openuwb::hrp::rx;
    constexpr size_t kN = 40000;
    std::mt19937 rng(7u);
    std::normal_distribution<float> gauss(0.0f, std::sqrt(0.5f)); // Pn == 1
    std::vector<std::complex<float>> iq(kN);
    for (auto& z : iq)
        z = {gauss(rng), gauss(rng)};
    // Signal power 9 per sample from sample 5000 on: SNR = 10*log10(9).
    for (size_t k = 5000; k < 5000 + 16 * 1016; ++k)
        iq[k] += std::complex<float>(3.0f, 0.0f);

    EnsureRecorder recorder;
    const WorkSampleProvider provider{&record_ensure, &recorder};
    const auto est = estimate_snr_time_domain(iq.data(), iq.size(), 5000,
                                              1016.0, &provider);
    BOOST_REQUIRE(est.valid);
    BOOST_CHECK_SMALL(std::abs(double(est.snr_db) - 10.0 * std::log10(9.0)), 1.5);
    BOOST_CHECK(recorder.covers(5000 - 64 - 2048, 5000 - 64));
    BOOST_CHECK(recorder.covers(5000, 5000 + 16 * 1016));

    // Guard-space boundary: noise_hi < 256 is invalid, == 256 is valid.
    BOOST_CHECK(!estimate_snr_time_domain(iq.data(), iq.size(), 319, 1016.0).valid);
    BOOST_CHECK(estimate_snr_time_domain(iq.data(), iq.size(), 320, 1016.0).valid);
    // Out-of-range / degenerate inputs stay invalid without crashing.
    BOOST_CHECK(!estimate_snr_time_domain(iq.data(), iq.size(), -1, 1016.0).valid);
    BOOST_CHECK(!estimate_snr_time_domain(iq.data(), iq.size(),
                                          static_cast<int64_t>(iq.size()),
                                          1016.0).valid);
    BOOST_CHECK(!estimate_snr_time_domain(nullptr, iq.size(), 5000, 1016.0).valid);
    BOOST_CHECK(!estimate_snr_time_domain(iq.data(), iq.size(),
                                          static_cast<int64_t>(iq.size()) - 100,
                                          1016.0).valid);
    // Noise-only and all-zero buffers: Ptot <= Pn / Pn == 0 -> invalid.
    BOOST_CHECK(!estimate_snr_time_domain(iq.data(), iq.size(), 30000, 1016.0).valid);
    const std::vector<std::complex<float>> zeros(kN, {0.0f, 0.0f});
    BOOST_CHECK(!estimate_snr_time_domain(zeros.data(), zeros.size(), 5000, 1016.0).valid);
}

BOOST_AUTO_TEST_CASE(packet_snr_cir_fallback_formula_and_guards)
{
    using namespace openuwb::hrp::rx;
    // sigma^2_cir = 0.01 on every tap; only the peak rises above 4*sigma^2.
    // ratio = Eh / (M * L * sigma^2) = 10  ->  Eh = 10 * 246 * 1016 * 0.01.
    CirResult cir;
    cir.ok = true;
    cir.cir_raw_taps.assign(64, {0.1f, 0.0f});
    cir.pre_samples = 16;
    cir.peak_tap = 20;
    cir.valid_repetitions = 246;
    const double eh = 10.0 * 246.0 * 1016.0 * 0.01;
    cir.cir_raw_taps[cir.peak_tap] =
        {static_cast<float>(std::sqrt(eh + 0.01)), 0.0f};

    const auto est = estimate_snr_from_cir(cir, 1016.0);
    BOOST_REQUIRE(est.valid);
    BOOST_CHECK_SMALL(std::abs(double(est.snr_db) - 10.0), 0.5);

    // Weakest-quarter floor branch (pre_end < 6) gives the same result.
    cir.pre_samples = 2;
    cir.peak_tap = 2;
    cir.cir_raw_taps[20] = {0.1f, 0.0f};
    cir.cir_raw_taps[2] = {static_cast<float>(std::sqrt(eh + 0.01)), 0.0f};
    const auto weak = estimate_snr_from_cir(cir, 1016.0);
    BOOST_REQUIRE(weak.valid);
    BOOST_CHECK_SMALL(std::abs(double(weak.snr_db) - 10.0), 0.5);

    // Guards: failed CIR, no repetitions, empty / all-zero taps.
    CirResult bad = cir;
    bad.ok = false;
    BOOST_CHECK(!estimate_snr_from_cir(bad, 1016.0).valid);
    bad = cir;
    bad.valid_repetitions = 0;
    BOOST_CHECK(!estimate_snr_from_cir(bad, 1016.0).valid);
    bad = cir;
    bad.cir_raw_taps.clear();
    BOOST_CHECK(!estimate_snr_from_cir(bad, 1016.0).valid);
    bad = cir;
    bad.cir_raw_taps.assign(64, {0.0f, 0.0f});
    BOOST_CHECK(!estimate_snr_from_cir(bad, 1016.0).valid);
}

BOOST_AUTO_TEST_CASE(packet_snr_combined_fallback_and_preset)
{
    using namespace openuwb::hrp::rx;
    DemodResult res;
    res.timing.ok = true;
    res.timing.preamble_start_sample = 100; // too little guard: TD invalid
    res.timing.measured_period = 1016.0;
    res.cir.ok = true;
    res.cir.cir_raw_taps.assign(64, {0.1f, 0.0f});
    res.cir.pre_samples = 16;
    res.cir.peak_tap = 20;
    res.cir.valid_repetitions = 246;
    const double eh = 10.0 * 246.0 * 1016.0 * 0.01;
    res.cir.cir_raw_taps[20] = {static_cast<float>(std::sqrt(eh + 0.01)), 0.0f};
    estimate_packet_snr(res, nullptr, 0);
    BOOST_REQUIRE(res.snr_valid);
    BOOST_CHECK_SMALL(std::abs(double(res.snr_db) - 10.0), 0.5);

    BOOST_CHECK(res.snr_from_cir);

    // A negative noise-subtracted estimate must survive CIR fallback so
    // pooling SFD detections does not select only positive fluctuations.
    DemodResult low;
    low.timing = res.timing;
    low.timing.preamble_start_sample = 512;
    low.cir = res.cir;
    std::vector<std::complex<float>> iq(20000, {1.0f, 0.0f});
    std::fill_n(iq.begin(), 512, std::complex<float>{2.0f, 0.0f});
    estimate_packet_snr(low, iq.data(), iq.size());
    BOOST_CHECK(low.snr_from_cir);
    BOOST_CHECK_EQUAL(low.snr_td_noise, 4.0);
    BOOST_CHECK_EQUAL(low.snr_td_excess, -3.0);

    // A preset valid estimate is never overwritten.
    res.snr_db = 42.0f;
    estimate_packet_snr(res, nullptr, 0);
    BOOST_CHECK_EQUAL(res.snr_db, 42.0f);
    BOOST_CHECK(res.snr_valid);
}

BOOST_AUTO_TEST_SUITE_END()
