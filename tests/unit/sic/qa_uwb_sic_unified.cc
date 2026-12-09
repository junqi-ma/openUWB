/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * QA for Unified UWB SIC Interface (uwb_sic_unified.h).
 */

#include <boost/test/unit_test.hpp>

#include <openuwb/sic/sic_unified.h>
#include <openuwb/phy/hrp/tx/modulator.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace {

using namespace openuwb;
using namespace openuwb::sic;
using cf = std::complex<float>;

constexpr double kFs = 998.4e6;
constexpr size_t kSps = 1016;
constexpr size_t kReps = 8;
constexpr size_t kTrainLen = kReps * kSps;

struct TestPacket {
    openuwb::hrp::tx::ModConfig profile;
    openuwb::hrp::tx::ModScratch mod_scratch;
    std::vector<cf> wave;
    std::vector<cf> train;
    std::vector<cf> sync;
    std::vector<uint8_t> psdu;

    explicit TestPacket(size_t code = 10, size_t psdu_len = 32, size_t sync_reps = 64)
    {
        profile.code_index = code;
        profile.sync_repetitions = sync_reps;
        profile.sfd_mode = "4z2";
        profile.peak_amplitude = 0.8f;

        psdu = openuwb::hrp::tx::make_random_psdu(psdu_len - 2, static_cast<uint32_t>(1000 + code), true);
        const size_t cap = openuwb::hrp::tx::packet_samples_998p4(sync_reps, 8, psdu.size(), false, &profile.pulse) + 512;
        mod_scratch.reserve(127, cap);
        wave.resize(cap);
        size_t plen = 0;
        BOOST_REQUIRE(openuwb::hrp::tx::modulate_waveform(psdu.data(), psdu.size(), profile,
                                        mod_scratch, wave.data(), cap, plen));
        wave.resize(plen);
        train.assign(wave.begin(), wave.begin() + kTrainLen);
        sync.assign(wave.begin(), wave.begin() + kSps);
    }
};

SicUnifiedTemplates make_templates(const TestPacket& p)
{
    SicUnifiedTemplates t;
    t.sync = p.sync.data();
    t.sync_len = p.sync.size();
    t.preamble = p.wave.data();
    t.preamble_len = p.wave.size();
    return t;
}

// Deterministic low-level noise window (no packet).  Used to drive the real
// L0 bypass path without relying on a data fixture.
std::vector<cf> make_noise_window(size_t n, uint32_t seed)
{
    std::vector<cf> y(n);
    uint32_t s = seed;
    auto next = [&s]() {
        s = s * 1664525u + 1013904223u;
        return (static_cast<float>((s >> 8) & 0xffffu) / 65536.f - 0.5f) * 0.4f;
    };
    for (size_t i = 0; i < n; ++i) {
        y[i] = cf(next(), next());
    }
    return y;
}

} // namespace

BOOST_AUTO_TEST_SUITE(qa_uwb_sic_unified)

BOOST_AUTO_TEST_CASE(test_unified_enums_and_bitmasks)
{
    // Test SicPolicy
    BOOST_CHECK(SicPolicy::PreambleOnly != SicPolicy::FullPacket);
    BOOST_CHECK(SicPolicy::AutoFallback != SicPolicy::FullPacket);

    // Test SicEstimatorBackend
    BOOST_CHECK(SicEstimatorBackend::DiscreteCir != SicEstimatorBackend::PathFractional);
    BOOST_CHECK(SicEstimatorBackend::DiscreteCir != SicEstimatorBackend::Ipatov);

    // Test SicCancellationLevel
    BOOST_CHECK_EQUAL(static_cast<uint8_t>(SicCancellationLevel::L0_Bypass), 0);
    BOOST_CHECK_EQUAL(static_cast<uint8_t>(SicCancellationLevel::L1_Preamble), 1);
    BOOST_CHECK_EQUAL(static_cast<uint8_t>(SicCancellationLevel::L2_FullPacket), 2);

    // Test SicKnownFields bitwise operations
    SicKnownFields fields = SicKnownFields::Sync | SicKnownFields::Sfd;
    BOOST_CHECK(has_field(fields, SicKnownFields::Sync));
    BOOST_CHECK(has_field(fields, SicKnownFields::Sfd));
    BOOST_CHECK(!has_field(fields, SicKnownFields::Payload));

    // Verify: Preamble is a special case of FullPacket
    BOOST_CHECK(has_field(SicKnownFields::FullPacket, SicKnownFields::Preamble));
    BOOST_CHECK(has_field(SicKnownFields::FullPacket, SicKnownFields::Payload));
    BOOST_CHECK(has_field(SicKnownFields::FullPacket, SicKnownFields::Fcs));
}

BOOST_AUTO_TEST_CASE(test_unified_channel_conversion)
{
    DiscreteCirModel dm;
    dm.valid = true;
    dm.status = "model_ready";
    dm.model_id = 0x12345678ULL;
    dm.q = 500;
    dm.cfo_hz = 12000.0;
    dm.lag_lo = -4;
    dm.tap_count = 16;
    dm.active_count = 2;
    dm.active_lags[0] = 0;
    dm.active_lags[1] = 5;
    dm.taps[0] = cf(0.8f, 0.2f);
    dm.taps[5] = cf(0.1f, -0.3f);

    SicUnifiedChannel ch;
    ch.from_discrete_cir(dm);
    BOOST_CHECK(ch.valid);
    BOOST_CHECK(ch.backend == SicEstimatorBackend::DiscreteCir);
    BOOST_CHECK_EQUAL(ch.model_id, 0x12345678ULL);
    BOOST_CHECK_EQUAL(ch.q, 500);
    BOOST_CHECK_CLOSE(ch.cfo_hz, 12000.0, 1e-4);
    BOOST_CHECK_EQUAL(ch.tap_count, 16);
    BOOST_CHECK_EQUAL(ch.active_count, 2);

    DiscreteCirModel dm_back;
    ch.to_discrete_cir(dm_back);
    BOOST_CHECK_EQUAL(dm_back.model_id, dm.model_id);
    BOOST_CHECK_EQUAL(dm_back.q, dm.q);
    BOOST_CHECK_EQUAL(dm_back.tap_count, dm.tap_count);
    BOOST_CHECK_EQUAL(dm_back.taps[0], dm.taps[0]);

    // Test PathFractional conversion
    SicModel sm;
    sm.valid = true;
    sm.status = "model_ready";
    sm.model_id = 0x87654321ULL;
    sm.origin = 600;
    sm.cfo_hz = -5000.0;
    sm.n_paths = 2;
    sm.tau_abs[0] = 600.25;
    sm.tau_abs[1] = 605.50;
    sm.gain[0] = cf(0.7f, 0.1f);
    sm.gain[1] = cf(0.2f, -0.1f);

    ch.from_parametric(sm);
    BOOST_CHECK(ch.valid);
    BOOST_CHECK(ch.backend == SicEstimatorBackend::PathFractional);
    BOOST_CHECK_EQUAL(ch.model_id, 0x87654321ULL);
    BOOST_CHECK_EQUAL(ch.q, 600);
    BOOST_CHECK_EQUAL(ch.n_paths, 2);

    SicModel sm_back;
    ch.to_parametric(sm_back);
    BOOST_CHECK_EQUAL(sm_back.model_id, sm.model_id);
    BOOST_CHECK_EQUAL(sm_back.origin, sm.origin);
    BOOST_CHECK_EQUAL(sm_back.n_paths, sm.n_paths);
    BOOST_CHECK_EQUAL(sm_back.tau_abs[0], sm.tau_abs[0]);
}

BOOST_AUTO_TEST_CASE(test_unified_prepare_and_zero_alloc_scratch)
{
    TestPacket p(10, 32);
    SicUnifiedTemplates t = make_templates(p);

    SicUnifiedConfig cfg;
    cfg.comm_code = 10;
    cfg.samples_per_symbol = kSps;
    cfg.sample_rate = kFs;
    cfg.max_window_samples = p.wave.size() + 2048;
    cfg.max_packet_samples = p.wave.size() + 2048;

    SicUnifiedScratch scratch;
    std::string err;
    BOOST_REQUIRE(prepare_sic_unified(cfg, t, scratch, &err));
    BOOST_CHECK(scratch.prepared);
    BOOST_CHECK_GE(scratch.capacity_window_samples, p.wave.size());
}

BOOST_AUTO_TEST_CASE(test_unified_estimate_strict_prefix)
{
    TestPacket p(10, 32);
    SicUnifiedTemplates t = make_templates(p);

    const size_t q = 500;
    const size_t n = p.wave.size() + 1000;
    std::vector<cf> y(n, cf(0.f, 0.f));
    std::copy(p.wave.begin(), p.wave.end(), y.begin() + q);

    SicUnifiedConfig cfg;
    cfg.comm_code = 10;
    cfg.samples_per_symbol = kSps;
    cfg.sample_rate = kFs;
    cfg.roi_lo = q - 32;
    cfg.roi_hi = q + 32;
    cfg.max_window_samples = n;
    cfg.max_packet_samples = n;
    // Strict prefix: only the first 8 SYNC symbols are visible
    const int64_t obs_end = q + 8 * kSps;
    cfg.observed_end_sample = obs_end;

    SicUnifiedScratch scratch;
    BOOST_REQUIRE(prepare_sic_unified(cfg, t, scratch));

    SicUnifiedChannel ch;
    SicUnifiedTimings timings;
    BOOST_REQUIRE(estimate_channel_unified(y.data(), n, obs_end, t, cfg, scratch, ch, &timings));

    BOOST_CHECK(ch.valid);
    BOOST_CHECK_EQUAL(ch.q, static_cast<int64_t>(q));
    BOOST_CHECK_EQUAL(ch.observed_end_sample, obs_end);
    BOOST_CHECK_GT(timings.estimate_us, 0.0);
}

BOOST_AUTO_TEST_CASE(test_unified_process_preamble_only)
{
    TestPacket p(10, 32);
    SicUnifiedTemplates t = make_templates(p);

    const size_t q = 300;
    const size_t n = p.wave.size() + 1000;
    std::vector<cf> y(n, cf(0.f, 0.f));
    std::copy(p.wave.begin(), p.wave.end(), y.begin() + q);

    SicUnifiedConfig cfg;
    cfg.policy = SicPolicy::PreambleOnly;
    cfg.backend = SicEstimatorBackend::DiscreteCir;
    cfg.comm_code = 10;
    cfg.samples_per_symbol = kSps;
    cfg.sample_rate = kFs;
    cfg.roi_lo = q - 32;
    cfg.roi_hi = q + 32;
    cfg.sub_roi_lo = q;
    cfg.sub_roi_hi = q + 64 * kSps;
    cfg.max_window_samples = n;
    cfg.max_packet_samples = n;

    SicUnifiedScratch scratch;
    BOOST_REQUIRE(prepare_sic_unified(cfg, t, scratch));

    std::vector<cf> out(n);
    std::vector<cf> i_hat(n);

    SicUnifiedResult res;
    res.out = out.data();
    res.i_hat = i_hat.data();

    BOOST_REQUIRE(sic_process_unified(y.data(), n, t, cfg, scratch, res));

    BOOST_CHECK(res.committed);
    BOOST_CHECK_EQUAL(static_cast<uint8_t>(res.level), static_cast<uint8_t>(SicCancellationLevel::L1_Preamble));
    BOOST_CHECK(has_field(res.cancelled_fields, SicKnownFields::Preamble));
    BOOST_CHECK(has_field(res.cancelled_fields, SicKnownFields::Sfd)); // Now covers SFD!
    BOOST_CHECK(!has_field(res.cancelled_fields, SicKnownFields::Payload));
    BOOST_CHECK_GT(res.suppression_db, 20.0); // Clean synthetic packet has high suppression
}

BOOST_AUTO_TEST_CASE(test_unified_auto_fallback_on_corrupted_payload)
{
    TestPacket p(10, 32);
    SicUnifiedTemplates t = make_templates(p);

    const size_t q = 400;
    const size_t n = p.wave.size() + 1000;
    std::vector<cf> y(n, cf(0.f, 0.f));
    std::copy(p.wave.begin(), p.wave.end(), y.begin() + q);

    // Corrupt payload region (after SYNC + SFD) so demodulation / FCS fails!
    const size_t payload_start = q + 64 * kSps + 8 * kSps;
    for (size_t i = payload_start; i < q + p.wave.size(); ++i) {
        y[i] += cf(10.0f, -10.0f); // severe corruption to destroy FCS/PHR
    }

    SicUnifiedConfig cfg;
    cfg.policy = SicPolicy::AutoFallback; // Adaptive policy!
    cfg.backend = SicEstimatorBackend::DiscreteCir;
    cfg.comm_code = 10;
    cfg.samples_per_symbol = kSps;
    cfg.sample_rate = kFs;
    cfg.roi_lo = q - 32;
    cfg.roi_hi = q + 32;
    cfg.sub_roi_lo = q;
    cfg.sub_roi_hi = q + 64 * kSps;
    cfg.max_window_samples = n;
    cfg.max_packet_samples = n;

    SicUnifiedScratch scratch;
    BOOST_REQUIRE(prepare_sic_unified(cfg, t, scratch));

    std::vector<cf> out(n);
    std::vector<cf> i_hat(n);

    SicUnifiedResult res;
    res.out = out.data();
    res.i_hat = i_hat.data();

    BOOST_REQUIRE(sic_process_unified(y.data(), n, t, cfg, scratch, res));

    // KEY REQUIREMENT: In AutoFallback, it must NOT bypass to L0;
    // it must gracefully degrade to L1_Preamble!
    BOOST_CHECK(res.committed);
    BOOST_CHECK_EQUAL(static_cast<uint8_t>(res.level), static_cast<uint8_t>(SicCancellationLevel::L1_Preamble));
    BOOST_CHECK(has_field(res.cancelled_fields, SicKnownFields::Preamble));
    BOOST_CHECK(has_field(res.cancelled_fields, SicKnownFields::Sfd)); // Now covers SFD!
    BOOST_CHECK(!has_field(res.cancelled_fields, SicKnownFields::Payload));
    BOOST_CHECK(res.fallback_reason != nullptr); // Fallback reason is explicitly recorded
    BOOST_CHECK_GT(res.suppression_db, 15.0); // Preamble is still successfully eliminated!

    // Now test with strict SicPolicy::FullPacket on the SAME corrupted signal:
    // Strict full-packet policy must abort to L0_Bypass!
    cfg.policy = SicPolicy::FullPacket;
    SicUnifiedResult res_strict;
    res_strict.out = out.data();
    res_strict.i_hat = i_hat.data();

    BOOST_REQUIRE(sic_process_unified(y.data(), n, t, cfg, scratch, res_strict));

    BOOST_CHECK(!res_strict.committed);
    BOOST_CHECK_EQUAL(static_cast<uint8_t>(res_strict.level), static_cast<uint8_t>(SicCancellationLevel::L0_Bypass));
    BOOST_CHECK_EQUAL(res_strict.suppression_db, 0.0);
    // Bit-identical fail-closed guarantee: out == y
    for (size_t i = 0; i < n; ++i) {
        BOOST_CHECK_EQUAL(out[i], y[i]);
    }
}

BOOST_AUTO_TEST_CASE(test_unified_fail_closed_on_invalid_input)
{
    SicUnifiedConfig cfg;
    SicUnifiedTemplates t;
    SicUnifiedScratch scratch;

    std::vector<cf> y(100, cf(1.f, 1.f));
    std::vector<cf> out(100, cf(0.f, 0.f));

    SicUnifiedResult res;
    res.out = out.data();

    // Calling sic_process_unified with unprepared scratch -> fail closed, out == y
    BOOST_CHECK(!sic_process_unified(y.data(), y.size(), t, cfg, scratch, res));
    for (size_t i = 0; i < y.size(); ++i) {
        BOOST_CHECK_EQUAL(out[i], y[i]);
    }
}

BOOST_AUTO_TEST_CASE(test_scratch_reuse_no_realloc)
{
    TestPacket p(10, 32);
    SicUnifiedTemplates t = make_templates(p);

    const size_t q = 300;
    const size_t n = p.wave.size() + 1000;
    std::vector<cf> y(n, cf(0.f, 0.f));
    std::copy(p.wave.begin(), p.wave.end(), y.begin() + q);

    SicUnifiedConfig cfg;
    cfg.policy = SicPolicy::PreambleOnly;
    cfg.backend = SicEstimatorBackend::Ipatov;
    cfg.sparse_pulse_reconstruct = true;
    cfg.comm_code = 10;
    cfg.samples_per_symbol = kSps;
    cfg.sample_rate = kFs;
    cfg.roi_lo = q - 32;
    cfg.roi_hi = q + 32;
    cfg.sub_roi_lo = q;
    cfg.sub_roi_hi = q + 64 * kSps;
    cfg.max_window_samples = n;
    cfg.max_packet_samples = n;

    SicUnifiedScratch scratch;
    BOOST_REQUIRE(prepare_sic_unified(cfg, t, scratch));
    BOOST_CHECK(scratch.preamble_cache_valid);

    const void* const p_events = scratch.cached_preamble_events.data();
    const void* const p_sync = scratch.cached_sync_vec.data();
    const void* const p_wf = scratch.cached_preamble_waveform.data();
    const size_t cap_events = scratch.cached_preamble_events.capacity();
    const size_t cap_sync = scratch.cached_sync_vec.capacity();
    const size_t cap_wf = scratch.cached_preamble_waveform.capacity();

    std::vector<cf> out(n);
    std::vector<cf> i_hat(n);

    // Repeated calls with same config reuse scratch without re-allocation
    for (int iter = 0; iter < 5; ++iter) {
        SicUnifiedResult res;
        res.out = out.data();
        res.i_hat = i_hat.data();
        BOOST_REQUIRE(sic_process_unified(y.data(), n, t, cfg, scratch, res));
        BOOST_CHECK(res.committed);

        BOOST_CHECK_EQUAL(scratch.cached_preamble_events.data(), p_events);
        BOOST_CHECK_EQUAL(scratch.cached_sync_vec.data(), p_sync);
        BOOST_CHECK_EQUAL(scratch.cached_preamble_waveform.data(), p_wf);
        BOOST_CHECK_EQUAL(scratch.cached_preamble_events.capacity(), cap_events);
        BOOST_CHECK_EQUAL(scratch.cached_sync_vec.capacity(), cap_sync);
        BOOST_CHECK_EQUAL(scratch.cached_preamble_waveform.capacity(), cap_wf);
    }
}

BOOST_AUTO_TEST_CASE(test_unified_ipatov_preamble_uses_unit_impulse_prefix)
{
    TestPacket p(10, 32);
    SicUnifiedTemplates t = make_templates(p);

    const size_t q = 300;
    const size_t n = p.wave.size() + 1000;
    std::vector<cf> y(n, cf(0.f, 0.f));
    std::copy(p.wave.begin(), p.wave.end(), y.begin() + q);

    SicUnifiedConfig cfg;
    cfg.policy = SicPolicy::PreambleOnly;
    cfg.backend = SicEstimatorBackend::Ipatov;
    cfg.sparse_pulse_reconstruct = false; // exercise the non-sparse apply path
    cfg.comm_code = 10;
    cfg.samples_per_symbol = kSps;
    cfg.sample_rate = kFs;
    cfg.roi_lo = q - 32;
    cfg.roi_hi = q + 32;
    cfg.sub_roi_lo = q;
    cfg.sub_roi_hi = q + 64 * kSps;
    cfg.max_window_samples = n;
    cfg.max_packet_samples = n;

    SicUnifiedScratch scratch;
    BOOST_REQUIRE(prepare_sic_unified(cfg, t, scratch));

    // The cached Ipatov prefix must be the UNIT impulse SYNC + SFD span, not
    // the shaped waveform and not the PHR-extended span.
    const size_t prefix_span = 64 * kSps + 8 * kSps;
    BOOST_REQUIRE_EQUAL(scratch.cached_preamble_samples, prefix_span);
    BOOST_REQUIRE_EQUAL(scratch.cached_preamble_unit_waveform.size(),
                        prefix_span);
    const int8_t* code = openuwb::hrp::GetPreambleCode(10);
    BOOST_REQUIRE(code != nullptr);
    for (size_t i = 0; i < kSps; ++i) {
        const float want = (i % 8 == 0 && i / 8 < openuwb::hrp::kHrpIpatovLength)
                               ? static_cast<float>(code[i / 8])
                               : 0.f;
        BOOST_REQUIRE_EQUAL(scratch.cached_preamble_unit_waveform[i].imag(), 0.f);
        BOOST_REQUIRE_EQUAL(scratch.cached_preamble_unit_waveform[i].real(), want);
    }

    std::vector<cf> out(n);
    std::vector<cf> i_hat(n);
    SicUnifiedResult res;
    res.out = out.data();
    res.i_hat = i_hat.data();

    BOOST_REQUIRE(sic_process_unified(y.data(), n, t, cfg, scratch, res));

    BOOST_CHECK(res.committed);
    BOOST_CHECK_EQUAL(std::string(res.reason), "committed_preamble_ipatov");
    BOOST_CHECK_EQUAL(static_cast<uint8_t>(res.level),
                      static_cast<uint8_t>(SicCancellationLevel::L1_Preamble));
    BOOST_CHECK(has_field(res.cancelled_fields, SicKnownFields::Preamble));
    BOOST_CHECK(has_field(res.cancelled_fields, SicKnownFields::Sfd));
    BOOST_CHECK(!has_field(res.cancelled_fields, SicKnownFields::Payload));
    // The unit impulse prefix is matched exactly against the unit reference,
    // so the single waveform scale must be exactly 1.
    BOOST_CHECK_CLOSE(res.waveform_scale, 1.0, 1e-6);
    BOOST_CHECK_GT(res.suppression_db, 20.0);

    // Committed transaction: out == y - i_hat inside the subtraction ROI and
    // untouched outside it.
    BOOST_REQUIRE(res.sub_hi > res.sub_lo);
    for (int64_t j = 0; j < static_cast<int64_t>(n); ++j) {
        const size_t s = static_cast<size_t>(j);
        if (j < res.sub_lo || j >= res.sub_hi) {
            BOOST_CHECK_EQUAL(out[s], y[s]);
        } else {
            BOOST_CHECK_LT(std::abs(out[s] - (y[s] - i_hat[s])), 1e-6f);
        }
    }

    // The same configuration with the sparse representation must also commit;
    // the two paths are distinct reasons, never a silent substitution.
    cfg.sparse_pulse_reconstruct = true;
    BOOST_REQUIRE(prepare_sic_unified(cfg, t, scratch));
    SicUnifiedResult res_sparse;
    res_sparse.out = out.data();
    res_sparse.i_hat = i_hat.data();
    BOOST_REQUIRE(sic_process_unified(y.data(), n, t, cfg, scratch, res_sparse));
    BOOST_CHECK(res_sparse.committed);
    BOOST_CHECK_EQUAL(std::string(res_sparse.reason),
                      "committed_preamble_sparse_pulse");
    BOOST_CHECK_GT(res_sparse.suppression_db, 20.0);
}

BOOST_AUTO_TEST_CASE(test_ipatov_256_sync_cancels_tail_without_extending_training)
{
    TestPacket packet(10,127,256);
    auto templates=make_templates(packet);
    const size_t q=300,n=packet.wave.size()+1024;
    std::vector<cf> y(n),out(n),ihat(n);
    std::copy(packet.wave.begin(),packet.wave.end(),y.begin()+q);
    SicUnifiedConfig cfg;
    cfg.policy=SicPolicy::PreambleOnly;cfg.backend=SicEstimatorBackend::Ipatov;
    cfg.comm_code=10;cfg.sync_reps=256;cfg.fit_reps=8;
    cfg.roi_lo=q-32;cfg.roi_hi=q+32;cfg.sub_roi_lo=q;cfg.sub_roi_hi=q+256*kSps;
    cfg.max_window_samples=n;cfg.max_packet_samples=n;
    SicUnifiedScratch scratch;std::string error;
    BOOST_REQUIRE_MESSAGE(prepare_sic_unified(cfg,templates,scratch,&error),error);
    BOOST_CHECK_EQUAL(scratch.cached_preamble_samples,(256+8)*kSps);
    SicUnifiedResult result;result.out=out.data();result.i_hat=ihat.data();
    BOOST_REQUIRE(sic_process_unified(y.data(),n,templates,cfg,scratch,result));
    BOOST_REQUIRE(result.committed);
    BOOST_CHECK_EQUAL(std::string(result.reason),"committed_preamble_sparse_pulse");
    BOOST_CHECK_GT(result.suppression_db,20.0);
    BOOST_CHECK_LE(result.channel.training_hi,static_cast<int64_t>(q+8*kSps));
    double original_tail=0,residual_tail=0;
    for(size_t j=q+252*kSps;j<q+256*kSps;++j) {
        original_tail+=std::norm(y[j]);residual_tail+=std::norm(out[j]);
    }
    BOOST_CHECK_LT(residual_tail,original_tail*.01);
    for(size_t j=q+256*kSps;j<n;++j) BOOST_REQUIRE_EQUAL(out[j],y[j]);
    cfg.sync_reps=32;
    BOOST_CHECK(!prepare_sic_unified(cfg,templates,scratch,&error));
    BOOST_CHECK_EQUAL(error,"unsupported Ipatov geometry");
}

BOOST_AUTO_TEST_CASE(test_config_change_invalidates_and_regenerates)
{
    TestPacket p10(10, 32);
    SicUnifiedTemplates t10 = make_templates(p10);

    const size_t q = 300;
    const size_t n = p10.wave.size() + 1000;
    std::vector<cf> y(n, cf(0.f, 0.f));
    std::copy(p10.wave.begin(), p10.wave.end(), y.begin() + q);

    SicUnifiedConfig cfg;
    cfg.policy = SicPolicy::PreambleOnly;
    cfg.backend = SicEstimatorBackend::Ipatov;
    cfg.sparse_pulse_reconstruct = true;
    cfg.comm_code = 10;
    cfg.samples_per_symbol = kSps;
    cfg.sample_rate = kFs;
    cfg.roi_lo = q - 32;
    cfg.roi_hi = q + 32;
    cfg.sub_roi_lo = q;
    cfg.sub_roi_hi = q + 64 * kSps;
    cfg.max_window_samples = n;
    cfg.max_packet_samples = n;

    SicUnifiedScratch scratch;
    BOOST_REQUIRE(prepare_sic_unified(cfg, t10, scratch));
    BOOST_CHECK(scratch.preamble_cache_valid);

    const uint64_t hash10 = scratch.config_hash;
    std::vector<openuwb::hrp::tx::PulseEvent> events10 = scratch.cached_preamble_events;
    BOOST_CHECK(!events10.empty());

    // Changing comm_code without re-preparing must cause cache_matches to return false
    cfg.comm_code = 9;
    BOOST_CHECK(!scratch.cache_matches(cfg, t10));

    std::vector<cf> out(n);
    SicUnifiedResult res;
    res.out = out.data();

    // Hot path rejects config mismatch fail-closed
    BOOST_CHECK(!sic_process_unified(y.data(), n, t10, cfg, scratch, res));
    BOOST_CHECK_EQUAL(std::string(res.reason), "config_or_template_mismatch");

    // Cleanly re-prepare with code 9
    TestPacket p9(9, 32);
    SicUnifiedTemplates t9 = make_templates(p9);
    BOOST_REQUIRE(prepare_sic_unified(cfg, t9, scratch));
    BOOST_CHECK(scratch.preamble_cache_valid);
    BOOST_CHECK(scratch.cache_matches(cfg, t9));
    BOOST_CHECK_NE(scratch.config_hash, hash10);

    // Code 9 cached pulse events must differ from code 10
    const auto& events9 = scratch.cached_preamble_events;
    BOOST_CHECK(!events9.empty());
    bool different = (events9.size() != events10.size());
    if (!different) {
        for (size_t i = 0; i < events9.size(); ++i) {
            if (events9[i].sample_offset != events10[i].sample_offset ||
                events9[i].sign != events10[i].sign) {
                different = true;
                break;
            }
        }
    }
    BOOST_CHECK(different);
}

BOOST_AUTO_TEST_CASE(test_fullpacket_modulation_does_not_corrupt_cached_events)
{
    TestPacket p(10, 32);
    SicUnifiedTemplates t = make_templates(p);

    const size_t q = 300;
    const size_t n = p.wave.size() + 1000;
    std::vector<cf> y(n, cf(0.f, 0.f));
    std::copy(p.wave.begin(), p.wave.end(), y.begin() + q);

    SicUnifiedConfig cfg;
    cfg.policy = SicPolicy::FullPacket;
    cfg.backend = SicEstimatorBackend::Ipatov;
    cfg.sparse_pulse_reconstruct = true;
    cfg.comm_code = 10;
    cfg.samples_per_symbol = kSps;
    cfg.sample_rate = kFs;
    cfg.roi_lo = q - 32;
    cfg.roi_hi = q + 32;
    cfg.sub_roi_lo = q;
    cfg.sub_roi_hi = q + p.wave.size();
    cfg.max_window_samples = n;
    cfg.max_packet_samples = n;

    SicUnifiedScratch scratch;
    BOOST_REQUIRE(prepare_sic_unified(cfg, t, scratch));
    BOOST_CHECK(scratch.preamble_cache_valid);

    const std::vector<openuwb::hrp::tx::PulseEvent> golden_events = scratch.cached_preamble_events;
    const size_t golden_samples = scratch.cached_preamble_samples;
    BOOST_REQUIRE(!golden_events.empty());

    std::vector<cf> out(n);
    std::vector<cf> i_hat(n);
    SicUnifiedResult res;
    res.out = out.data();
    res.i_hat = i_hat.data();

    // Process full-packet cancellation (triggers full PSDU modulation and pulse generation)
    BOOST_REQUIRE(sic_process_unified(y.data(), n, t, cfg, scratch, res));
    BOOST_CHECK(res.committed);
    BOOST_CHECK_EQUAL(static_cast<uint8_t>(res.level), static_cast<uint8_t>(SicCancellationLevel::L2_FullPacket));

    // Verify cached preamble events were NOT corrupted by full packet modulation
    BOOST_CHECK_EQUAL(scratch.cached_preamble_events.size(), golden_events.size());
    BOOST_CHECK_EQUAL(scratch.cached_preamble_samples, golden_samples);
    for (size_t i = 0; i < golden_events.size(); ++i) {
        BOOST_CHECK_EQUAL(scratch.cached_preamble_events[i].sample_offset, golden_events[i].sample_offset);
        BOOST_CHECK_EQUAL(scratch.cached_preamble_events[i].sign, golden_events[i].sign);
    }

    // Now switch to PreambleOnly policy to confirm it still works seamlessly using untainted cache
    cfg.policy = SicPolicy::PreambleOnly;
    SicUnifiedResult res_pre;
    res_pre.out = out.data();
    res_pre.i_hat = i_hat.data();
    BOOST_REQUIRE(sic_process_unified(y.data(), n, t, cfg, scratch, res_pre));
    BOOST_CHECK(res_pre.committed);
    BOOST_CHECK_EQUAL(static_cast<uint8_t>(res_pre.level), static_cast<uint8_t>(SicCancellationLevel::L1_Preamble));
}

BOOST_AUTO_TEST_CASE(test_simd_roi_energy_reduction)
{
    constexpr size_t kTotal = 8192;
    std::vector<cf> y(kTotal);
    std::vector<cf> out(kTotal);

    for (size_t i = 0; i < kTotal; ++i) {
        float f1 = static_cast<float>(std::sin(0.017 * static_cast<double>(i)));
        float f2 = static_cast<float>(std::cos(0.023 * static_cast<double>(i)));
        float f3 = 0.1f * static_cast<float>(std::sin(0.031 * static_cast<double>(i)));
        float f4 = 0.1f * static_cast<float>(std::cos(0.047 * static_cast<double>(i)));
        y[i] = cf(f1, f2);
        out[i] = cf(f3, f4);
    }

    // Test different slice ranges (aligned, unaligned, odd, large)
    const std::vector<std::pair<int64_t, int64_t>> ranges = {
        {0, 0},         // Empty
        {10, 10},       // Empty offset
        {0, 1},         // Single sample
        {0, 3},         // 3 samples (sub-vector tail)
        {0, 4},         // 4 samples
        {0, 7},         // 7 samples
        {0, 8},         // 8 samples (1 unroll group)
        {0, 15},        // 15 samples
        {0, 16},        // 16 samples
        {3, 19},        // Unaligned start and end (16 samples)
        {7, 101},       // Unaligned start and end (94 samples)
        {0, 1016},      // Standard symbol length
        {128, 5000},    // Large slice
        {0, static_cast<int64_t>(kTotal)} // Full vector
    };

    for (const auto& r : ranges) {
        int64_t start = r.first;
        int64_t end = r.second;

        double e_y_simd = 0.0;
        double e_out_simd = 0.0;
        compute_roi_energies(y.data(), out.data(), start, end, e_y_simd, e_out_simd);

        // Scalar double reference loop
        double e_y_ref = 0.0;
        double e_out_ref = 0.0;
        for (int64_t i = start; i < end; ++i) {
            e_y_ref += std::norm(y[i]);
            e_out_ref += std::norm(out[i]);
        }

        if (e_y_ref > 0.0) {
            const double rel_err_y = std::abs(e_y_simd - e_y_ref) / e_y_ref;
            BOOST_CHECK_LE(rel_err_y, 1e-6);
        } else {
            BOOST_CHECK_EQUAL(e_y_simd, 0.0);
        }

        if (e_out_ref > 0.0) {
            const double rel_err_out = std::abs(e_out_simd - e_out_ref) / e_out_ref;
            BOOST_CHECK_LE(rel_err_out, 1e-6);
        } else {
            BOOST_CHECK_EQUAL(e_out_simd, 0.0);
        }
    }

    // Test non-finite input handling
    y[50] = cf(std::numeric_limits<float>::quiet_NaN(), 0.f);
    double e_y_nan = 0.0;
    double e_out_nan = 0.0;
    compute_roi_energies(y.data(), out.data(), 0, 100, e_y_nan, e_out_nan);
    BOOST_CHECK(!std::isfinite(e_y_nan));
}

BOOST_AUTO_TEST_CASE(test_l2_inplace_fused_energy_and_subtimings)
{
    TestPacket p(10, 32);
    SicUnifiedTemplates t = make_templates(p);

    const size_t q = 300;
    const size_t n = p.wave.size() + 1000;
    std::vector<cf> y(n, cf(0.f, 0.f));
    std::copy(p.wave.begin(), p.wave.end(), y.begin() + q);

    SicUnifiedConfig cfg;
    cfg.policy = SicPolicy::FullPacket;
    cfg.backend = SicEstimatorBackend::Ipatov;
    cfg.sparse_pulse_reconstruct = true;
    cfg.comm_code = 10;
    cfg.samples_per_symbol = kSps;
    cfg.sample_rate = kFs;
    cfg.roi_lo = q - 32;
    cfg.roi_hi = q + 32;
    cfg.sub_roi_lo = q;
    cfg.sub_roi_hi = q + p.wave.size();
    cfg.max_window_samples = n;
    cfg.max_packet_samples = n;

    SicUnifiedScratch scratch;
    BOOST_REQUIRE(prepare_sic_unified(cfg, t, scratch));

    // Reference: out-of-place, no i_hat (same backend path as the live path).
    std::vector<cf> out(n);
    SicUnifiedResult ref;
    ref.out = out.data();
    ref.i_hat = nullptr;
    BOOST_REQUIRE(sic_process_unified(y.data(), n, t, cfg, scratch, ref));
    BOOST_REQUIRE(ref.committed);
    BOOST_CHECK_EQUAL(static_cast<uint8_t>(ref.level),
                      static_cast<uint8_t>(SicCancellationLevel::L2_FullPacket));
    // L2 convolution time must be attributed, no longer a hard 0.0.
    BOOST_CHECK_GT(ref.timings.recon_conv_us, 0.0);
    BOOST_CHECK_GT(ref.timings.recon_scale_us, 0.0);
    BOOST_CHECK_GT(ref.suppression_db, 20.0);
    // The fused subtraction pass measured the ROI energies: y must NOT be
    // re-read afterwards.
    BOOST_CHECK(ref.suppression_energy_valid);

    // In-place: out == y.  The fused energies were accumulated before the
    // write-back, so the metric must equal the out-of-place one and the output
    // window must match sample for sample inside the subtraction ROI.
    std::vector<cf> y_copy = y;
    SicUnifiedResult inplace;
    inplace.out = y_copy.data();
    inplace.i_hat = nullptr;
    inplace.copy_out_on_bypass = false;
    BOOST_REQUIRE(sic_process_unified(y.data(), n, t, cfg, scratch, inplace));
    BOOST_REQUIRE(inplace.committed);
    BOOST_CHECK_EQUAL(static_cast<uint8_t>(inplace.level),
                      static_cast<uint8_t>(SicCancellationLevel::L2_FullPacket));
    BOOST_CHECK(inplace.suppression_energy_valid);
    BOOST_CHECK_GT(inplace.suppression_db, 20.0);
    BOOST_CHECK_LT(std::abs(inplace.suppression_db - ref.suppression_db), 1e-4);
    BOOST_REQUIRE(inplace.sub_hi > inplace.sub_lo);
    for (int64_t j = inplace.sub_lo; j < inplace.sub_hi; ++j) {
        BOOST_CHECK_LT(std::abs(y_copy[static_cast<size_t>(j)] -
                                out[static_cast<size_t>(j)]),
                       1e-6f);
    }
    // Outside the ROI the in-place window is the untouched input.
    for (int64_t j = 0; j < inplace.sub_lo; ++j) {
        BOOST_CHECK_EQUAL(y_copy[static_cast<size_t>(j)], y[static_cast<size_t>(j)]);
    }
}

BOOST_AUTO_TEST_CASE(test_inplace_l0_bypass_leaves_input_byte_identical)
{
    TestPacket p(10, 32);
    SicUnifiedTemplates t = make_templates(p);

    const size_t n = 65536;
    const std::vector<cf> y = make_noise_window(n, 0x5eed1234u);

    SicUnifiedConfig cfg;
    cfg.policy = SicPolicy::AutoFallback;
    cfg.backend = SicEstimatorBackend::Ipatov;
    cfg.sparse_pulse_reconstruct = true;
    cfg.comm_code = 10;
    cfg.samples_per_symbol = kSps;
    cfg.sample_rate = kFs;
    // Pure noise must not be acquired as a packet.
    cfg.detect_threshold = 0.90;
    cfg.roi_lo = 0;
    cfg.roi_hi = static_cast<int64_t>(n);
    cfg.sub_roi_lo = 0;
    cfg.sub_roi_hi = static_cast<int64_t>(n);
    cfg.max_window_samples = n;
    cfg.max_packet_samples = n;

    SicUnifiedScratch scratch;
    BOOST_REQUIRE(prepare_sic_unified(cfg, t, scratch));

    std::vector<cf> y_copy = y;
    SicUnifiedResult res;
    res.out = y_copy.data();
    res.i_hat = nullptr;
    res.copy_out_on_bypass = false;

    BOOST_REQUIRE(sic_process_unified(y.data(), n, t, cfg, scratch, res));

    BOOST_CHECK(!res.committed);
    BOOST_CHECK_EQUAL(static_cast<uint8_t>(res.level),
                      static_cast<uint8_t>(SicCancellationLevel::L0_Bypass));
    BOOST_CHECK_EQUAL(res.suppression_db, 0.0);
    BOOST_CHECK(!res.suppression_energy_valid);
    // In-place L0 must never touch the caller's window.
    BOOST_CHECK_EQUAL(std::memcmp(y_copy.data(), y.data(), n * sizeof(cf)), 0);
}

BOOST_AUTO_TEST_CASE(test_auto_fallback_l2_truncated_retries_l1)
{
    TestPacket p(10, 32);
    SicUnifiedTemplates t = make_templates(p);

    const size_t q = 300;
    // A wide CIR hull (128 taps) places the full-packet support at
    // support_hi = q + lag_lo + tap_count + packet_samples, past the window,
    // while the received packet itself is complete (the comm demod needs some
    // trailing samples) and the much shorter SYNC + SFD preamble still fits.
    // AutoFallback must therefore retry at L1 instead of bypassing.
    const size_t pad = 64;
    const size_t n = q + p.wave.size() + pad;
    std::vector<cf> y(n, cf(0.f, 0.f));
    std::copy(p.wave.begin(), p.wave.end(), y.begin() + q);

    SicUnifiedConfig cfg;
    cfg.policy = SicPolicy::AutoFallback;
    cfg.backend = SicEstimatorBackend::Ipatov;
    cfg.sparse_pulse_reconstruct = true;
    cfg.comm_code = 10;
    cfg.samples_per_symbol = kSps;
    cfg.sample_rate = kFs;
    cfg.tap_count = 128;
    cfg.roi_lo = q - 32;
    cfg.roi_hi = q + 32;
    cfg.sub_roi_lo = q;
    cfg.sub_roi_hi = static_cast<int64_t>(n);
    cfg.max_window_samples = n;
    cfg.max_packet_samples = n;

    SicUnifiedScratch scratch;
    BOOST_REQUIRE(prepare_sic_unified(cfg, t, scratch));

    std::vector<cf> out(n);
    SicUnifiedResult res;
    res.out = out.data();
    res.i_hat = nullptr;
    BOOST_REQUIRE(sic_process_unified(y.data(), n, t, cfg, scratch, res));

    BOOST_REQUIRE_MESSAGE(res.committed,
                          "reason=" << (res.reason ? res.reason : "null"));
    BOOST_CHECK_EQUAL(static_cast<uint8_t>(res.level),
                      static_cast<uint8_t>(SicCancellationLevel::L1_Preamble));
    BOOST_REQUIRE(res.fallback_reason != nullptr);
    BOOST_CHECK_EQUAL(std::string(res.fallback_reason), "l2_context_truncated");
    BOOST_CHECK_EQUAL(std::string(res.reason), "committed_preamble_sparse_pulse");
    BOOST_CHECK_GT(res.suppression_db, 15.0);
    BOOST_CHECK(res.sub_hi <= static_cast<int64_t>(n));

    // Opt-in clipping keeps the same window eligible for a direct L2
    // transaction instead of the L1 downgrade.
    cfg.policy = SicPolicy::FullPacket;
    cfg.allow_partial_window_clip = true;
    BOOST_REQUIRE(prepare_sic_unified(cfg, t, scratch));
    SicUnifiedResult clipped;
    clipped.out = out.data();
    clipped.i_hat = nullptr;
    BOOST_REQUIRE(sic_process_unified(y.data(), n, t, cfg, scratch, clipped));
    BOOST_REQUIRE_MESSAGE(clipped.committed,
                          "reason=" << (clipped.reason ? clipped.reason : "null"));
    BOOST_CHECK_EQUAL(static_cast<uint8_t>(clipped.level),
                      static_cast<uint8_t>(SicCancellationLevel::L2_FullPacket));
    BOOST_CHECK(clipped.sub_hi <= static_cast<int64_t>(n));
    BOOST_CHECK_GT(clipped.suppression_db, 20.0);
}

BOOST_AUTO_TEST_CASE(test_path_fractional_validate_threshold_forwarded)
{
    TestPacket p(10, 32);
    SicUnifiedTemplates t = make_templates(p);

    const size_t q = 300;
    const size_t n = p.wave.size() + 1000;
    std::vector<cf> y(n, cf(0.f, 0.f));
    std::copy(p.wave.begin(), p.wave.end(), y.begin() + q);

    SicUnifiedConfig cfg;
    cfg.policy = SicPolicy::PreambleOnly;
    cfg.backend = SicEstimatorBackend::PathFractional;
    cfg.comm_code = 10;
    cfg.samples_per_symbol = kSps;
    cfg.sample_rate = kFs;
    cfg.roi_lo = q - 32;
    cfg.roi_hi = q + 32;
    cfg.sub_roi_lo = q;
    cfg.sub_roi_hi = q + 64 * kSps;
    cfg.max_window_samples = n;
    cfg.max_packet_samples = n;

    SicUnifiedScratch scratch;
    BOOST_REQUIRE(prepare_sic_unified(cfg, t, scratch));

    std::vector<cf> out(n);
    std::vector<cf> i_hat(n);

    // Default SicUnifiedConfig::validate_threshold must reach SicConfig.
    SicUnifiedResult res;
    res.out = out.data();
    res.i_hat = i_hat.data();
    BOOST_REQUIRE(sic_process_unified(y.data(), n, t, cfg, scratch, res));
    BOOST_CHECK_MESSAGE(
        !(res.reason && std::strcmp(res.reason, "uncalibrated_validate_threshold") == 0),
        "reason=" << (res.reason ? res.reason : "null"));
    BOOST_CHECK_MESSAGE(
        !(res.channel.reason &&
          std::strcmp(res.channel.reason, "uncalibrated_validate_threshold") == 0),
        "channel.reason=" << (res.channel.reason ? res.channel.reason : "null"));
    BOOST_REQUIRE_MESSAGE(res.committed,
                          "reason=" << (res.reason ? res.reason : "null"));
    BOOST_CHECK_EQUAL(std::string(res.reason), "committed_preamble_fractional");

    // Disabling the gate explicitly must still be rejected: proves the fix is
    // the forwarded default, not a removed calibration check.
    cfg.validate_threshold = 0.0;
    SicUnifiedResult uncal;
    uncal.out = out.data();
    uncal.i_hat = i_hat.data();
    BOOST_REQUIRE(sic_process_unified(y.data(), n, t, cfg, scratch, uncal));
    BOOST_CHECK(!uncal.committed);
    BOOST_REQUIRE(uncal.reason != nullptr);
    BOOST_CHECK_EQUAL(std::string(uncal.reason), "uncalibrated_validate_threshold");
}

BOOST_AUTO_TEST_CASE(test_ipatov_fit_skip_reps_recovers_steady_state_under_transient)
{
    TestPacket p(9, 32, 128);
    auto t = make_templates(p);
    const size_t q = 300;
    const size_t n = p.wave.size() + 1000;
    std::vector<cf> y(n, cf(0.f, 0.f));
    const auto transient_rot = std::polar(1.0f, float(45.0 * M_PI / 180.0));
    for (size_t i = 0; i < p.wave.size(); ++i) {
        y[q + i] = (i < 16 * kSps) ? (p.wave[i] * transient_rot) : p.wave[i];
    }

    SicUnifiedConfig cfg;
    cfg.policy = SicPolicy::PreambleOnly;
    cfg.backend = SicEstimatorBackend::Ipatov;
    cfg.comm_code = 9;
    cfg.sync_reps = 128;
    cfg.samples_per_symbol = kSps;
    cfg.sample_rate = kFs;
    cfg.fit_skip_reps = 16;
    cfg.fit_reps = 80;
    cfg.roi_lo = q - 32;
    cfg.roi_hi = q + 32;
    cfg.sub_roi_lo = q + 16 * kSps;
    cfg.sub_roi_hi = q + 128 * kSps;
    cfg.max_window_samples = n;
    cfg.max_packet_samples = n;

    SicUnifiedScratch scratch;
    std::string err;
    BOOST_REQUIRE_MESSAGE(prepare_sic_unified(cfg, t, scratch, &err), err);
    BOOST_CHECK(scratch.cache_matches(cfg, t));

    // Changing fit_skip_reps must invalidate the cache.
    auto other = cfg;
    other.fit_skip_reps = 8;
    BOOST_CHECK(!scratch.cache_matches(other, t));

    std::vector<cf> out(n), i_hat(n);
    SicUnifiedResult res;
    res.out = out.data();
    res.i_hat = i_hat.data();
    BOOST_REQUIRE(sic_process_unified(y.data(), n, t, cfg, scratch, res));
    BOOST_REQUIRE(res.committed);
    BOOST_CHECK_GE(res.channel.cir_repetitions, size_t(62));
    BOOST_CHECK_GT(res.suppression_db, 20.0);
}

BOOST_AUTO_TEST_CASE(test_ipatov_empirical_phase_tracking_handles_transient_and_jitter)
{
    TestPacket p(9, 32, 128);
    auto t = make_templates(p);
    const size_t q = 300;
    const size_t n = p.wave.size() + 1000;
    std::vector<cf> y(n, cf(0.f, 0.f));

    // Synthesize: +45 deg startup transient + 0.58x k=0 ramp + ±6 deg per-symbol
    // phase jitter + 2200 Hz CFO across 128 SYNC + 8 SFD symbols.
    const double cfo_hz = 2200.0;
    const double omega = 2.0 * M_PI * cfo_hz / kFs;
    const size_t total_prefix = (128 + 8) * kSps;
    uint32_t rng = 0x12345678u;
    for (size_t k = 0; k < 128 + 8; ++k) {
        rng = rng * 1664525u + 1013904223u;
        const double jitter_deg = ((static_cast<double>((rng >> 16) & 0xffffu) / 65535.0) - 0.5) * 12.0;
        const double extra_deg = (k < 16) ? (45.0 * (16.0 - k) / 16.0) : jitter_deg;
        const double amp = (k == 0) ? 0.58 : 1.0;
        const auto sym_rot = static_cast<float>(amp) * std::polar(1.0f, float(extra_deg * M_PI / 180.0));
        for (size_t i = 0; i < kSps; ++i) {
            const size_t idx = k * kSps + i;
            if (idx >= total_prefix || idx >= p.wave.size()) break;
            const auto cfo_rot = std::polar(1.0f, float(omega * double(idx)));
            y[q + idx] = p.wave[idx] * sym_rot * cfo_rot;
        }
    }

    SicUnifiedConfig cfg;
    cfg.policy = SicPolicy::PreambleOnly;
    cfg.backend = SicEstimatorBackend::Ipatov;
    cfg.comm_code = 9;
    cfg.sync_reps = 128;
    cfg.samples_per_symbol = kSps;
    cfg.sample_rate = kFs;
    cfg.fit_skip_reps = 16;
    cfg.fit_reps = 80;
    cfg.enable_empirical_phase_tracking = true;
    cfg.roi_lo = q - 32;
    cfg.roi_hi = q + 32;
    cfg.sub_roi_lo = q;
    cfg.sub_roi_hi = q + total_prefix;
    cfg.max_window_samples = n;
    cfg.max_packet_samples = n;

    SicUnifiedScratch scratch;
    std::string err;
    BOOST_REQUIRE_MESSAGE(prepare_sic_unified(cfg, t, scratch, &err), err);

    std::vector<cf> out(n), i_hat(n);
    SicUnifiedResult res;
    res.out = out.data();
    res.i_hat = i_hat.data();
    BOOST_REQUIRE(sic_process_unified(y.data(), n, t, cfg, scratch, res));
    BOOST_REQUIRE(res.committed);
    BOOST_CHECK_EQUAL(std::string(res.reason), "committed_preamble_empirical_phase");
    BOOST_CHECK_GT(res.suppression_db, 22.0);
    BOOST_CHECK_LT(std::abs(res.channel.cfo_hz - cfo_hz), 100.0);
}

BOOST_AUTO_TEST_CASE(test_ipatov_clipped_sfd_rescues_visible_syncs)
{
    TestPacket p(9, 32, 128);
    auto t = make_templates(p);
    // Truncate the window inside the last 4 symbols of SYNC (SFD falls past n).
    const size_t q = 300;
    const size_t n = q + 124 * kSps;
    std::vector<cf> y(n, cf(0.f, 0.f));
    std::copy(p.wave.begin(), p.wave.begin() + (n - q), y.begin() + q);

    SicUnifiedConfig cfg;
    cfg.policy = SicPolicy::PreambleOnly;
    cfg.backend = SicEstimatorBackend::Ipatov;
    cfg.comm_code = 9;
    cfg.sync_reps = 128;
    cfg.samples_per_symbol = kSps;
    cfg.sample_rate = kFs;
    cfg.fit_skip_reps = 16;
    cfg.fit_reps = 80;
    cfg.allow_partial_window_clip = true;
    cfg.enable_empirical_phase_tracking = true;
    cfg.roi_lo = q - 32;
    cfg.roi_hi = q + 32;
    cfg.sub_roi_lo = 0;
    cfg.sub_roi_hi = static_cast<int64_t>(n);
    cfg.max_window_samples = n;
    cfg.max_packet_samples = p.wave.size() + 256;

    SicUnifiedScratch scratch;
    std::string err;
    BOOST_REQUIRE_MESSAGE(prepare_sic_unified(cfg, t, scratch, &err), err);

    std::vector<cf> out(n), i_hat(n);
    SicUnifiedResult res;
    res.out = out.data();
    res.i_hat = i_hat.data();
    BOOST_REQUIRE(sic_process_unified(y.data(), n, t, cfg, scratch, res));
    BOOST_REQUIRE(res.committed);
    BOOST_CHECK_GT(res.suppression_db, 20.0);
}

BOOST_AUTO_TEST_CASE(test_ipatov_empirical_nonfinite_input_fails_closed_inplace)
{
    TestPacket p(9, 32, 128);
    auto t = make_templates(p);
    const size_t q = 300;
    const size_t n = p.wave.size() + 1000;
    std::vector<cf> y(n, cf(0.f, 0.f));
    std::copy(p.wave.begin(), p.wave.end(), y.begin() + q);
    // Place NaN past the SFD inside the visible window so demodulation reaches
    // the empirical L1 fast path and exercises fail-closed nonfinite rejection.
    y[n - 10] = cf(std::numeric_limits<float>::quiet_NaN(), 0.f);

    SicUnifiedConfig cfg;
    cfg.policy = SicPolicy::PreambleOnly;
    cfg.backend = SicEstimatorBackend::Ipatov;
    cfg.comm_code = 9;
    cfg.sync_reps = 128;
    cfg.samples_per_symbol = kSps;
    cfg.sample_rate = kFs;
    cfg.fit_skip_reps = 16;
    cfg.fit_reps = 80;
    cfg.allow_partial_window_clip = true;
    cfg.enable_empirical_phase_tracking = true;
    cfg.roi_lo = q - 32;
    cfg.roi_hi = q + 32;
    cfg.sub_roi_lo = 0;
    cfg.sub_roi_hi = static_cast<int64_t>(n);
    cfg.max_window_samples = n;
    cfg.max_packet_samples = n;

    SicUnifiedScratch scratch;
    BOOST_REQUIRE(prepare_sic_unified(cfg, t, scratch));

    std::vector<cf> y_copy = y;
    SicUnifiedResult res;
    res.out = y_copy.data();
    res.i_hat = nullptr;
    res.copy_out_on_bypass = false;

    BOOST_REQUIRE(sic_process_unified(y_copy.data(), n, t, cfg, scratch, res));
    BOOST_CHECK(!res.committed);
    BOOST_CHECK_EQUAL(static_cast<uint8_t>(res.level),
                      static_cast<uint8_t>(SicCancellationLevel::L0_Bypass));
    BOOST_REQUIRE(res.reason != nullptr);
    BOOST_CHECK_EQUAL(std::string(res.reason), "nonfinite_input");
    BOOST_CHECK_EQUAL(std::memcmp(y_copy.data(), y.data(), n * sizeof(cf)), 0);
}

BOOST_AUTO_TEST_SUITE_END()
