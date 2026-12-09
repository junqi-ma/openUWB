// SPDX-License-Identifier: GPL-3.0-or-later
//
// Stage-3 SFD refactor QA (2026-11-24):
//   * S1 coherent-weighted soft polarity rescues a single flipped SFD symbol;
//   * S1 rejects shifted-SFD sidelobes and pure-noise false alarms;
//   * S2 the 0.008 low floor hits the centre window without the offset scan;
//   * S4 incremental derotation reproduces the full-range rotation to 1e-6;
//   * late-acquisition (>36 symbol) backward rescue still works through the
//     new range-aware entry point;
//   * S3 the discrete grid is zero-allocation once warm.
//
// Fixtures are the 1016-sample reference SYNC tiled on the 998.4 MS/s WORK
// grid plus white AWGN scaled to an in-band SNR over the 500 MHz UWB channel
// inside the 998.4 MHz work band, the same convention as
// qa_uwb_demod_core_heavy_grid.cc.
#include "common/test_fixtures.h"
#include "demod_core_test_helpers.h"

#include <openuwb/phy/hrp/rx/detail/stage_cfo.h>
#include <openuwb/phy/hrp/rx/detail/stage_sfd.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

namespace {

using namespace openuwb::hrp::rx;

constexpr size_t kSym = openuwb::hrp::kHrpSamplesPerSymbol;
constexpr double kWorkBandHz = 998.4e6;
constexpr double kInBandHz = 500.0e6;

struct SfdFixture {
    std::vector<std::complex<float>> sync;
    std::vector<int8_t> sfd_seq;
    std::vector<std::complex<float>> sfd_wf;
    size_t sym = kSym;
    size_t reps = 64;
    int64_t pre = 4096;
    int64_t true_start = 4096;
    int64_t true_sfd = 0;
    size_t n = 0;
    double p_sig = 0.0;

    explicit SfdFixture(const char* mode, size_t reps_ = 64)
        : reps(reps_)
    {
        // Process-wide cached SYNC (Test Architecture v2): identical bytes
        // to the former per-case load_cf32() disk read.
        sync = openuwb::test_common::reference_preamble();
        BOOST_REQUIRE_EQUAL(sync.size(), sym);
        sfd_seq = openuwb::hrp::GetSfdSequence(mode);
        BOOST_REQUIRE_GT(sfd_seq.size(), 0u);
        sfd_wf.assign(sfd_seq.size() * sym, std::complex<float>(0.0f, 0.0f));
        for (size_t i = 0; i < sfd_seq.size(); ++i)
            for (size_t k = 0; k < sym; ++k)
                sfd_wf[i * sym + k] =
                    static_cast<float>(sfd_seq[i]) * sync[k];
        true_sfd = true_start + static_cast<int64_t>(reps * sym);
        n = static_cast<size_t>(true_sfd) + sfd_wf.size() + 4096;
        for (size_t i = 0; i < sym; ++i)
            p_sig += std::norm(sync[i]);
        p_sig /= static_cast<double>(sym);
    }

    // Build a frame with the preamble + SFD.  `flip_symbol >= 0` inverts that
    // (non-zero) SFD symbol, i.e. one anti-phase symbol of the coherent train.
    std::vector<std::complex<float>> make_frame(double snr_db, uint32_t seed,
                                       int flip_symbol = -1) const
    {
        std::vector<std::complex<float>> rx(n, std::complex<float>(0.0f, 0.0f));
        for (size_t i = 0; i < reps; ++i)
            std::copy(sync.begin(), sync.end(),
                      rx.begin() + true_start + static_cast<int64_t>(i * sym));
        std::copy(sfd_wf.begin(), sfd_wf.end(), rx.begin() + true_sfd);
        if (flip_symbol >= 0) {
            size_t nz = 0;
            size_t target = 0;
            for (size_t i = 0; i < sfd_seq.size(); ++i) {
                if (sfd_seq[i] == 0)
                    continue;
                if (static_cast<int>(nz) == flip_symbol) {
                    target = i;
                    break;
                }
                ++nz;
            }
            for (size_t k = 0; k < sym; ++k)
                rx[true_sfd + static_cast<int64_t>(target * sym + k)] =
                    -rx[true_sfd + static_cast<int64_t>(target * sym + k)];
        }
        if (std::isfinite(snr_db)) {
            const double snr_lin = std::pow(10.0, snr_db / 10.0);
            const double p_noise =
                p_sig * (kWorkBandHz / kInBandHz) / snr_lin;
            const float sigma = static_cast<float>(std::sqrt(p_noise / 2.0));
            std::mt19937 rng(seed);
            std::normal_distribution<float> g(0.0f, 1.0f);
            for (auto& v : rx)
                v += std::complex<float>(sigma * g(rng), sigma * g(rng));
        }
        return rx;
    }

    TimingResult make_tr(int64_t start) const
    {
        TimingResult tr;
        tr.preamble_start_sample = start;
        tr.measured_period = static_cast<double>(sym);
        tr.detected_peaks = reps;
        tr.ok = true;
        return tr;
    }
};

openuwb::hrp::rx::DemodConfig make_profile(const SfdFixture& fix, const char* mode)
{
    auto prof = openuwb::hrp::rx::DemodConfig::Default();
    prof.frame.sync_repetitions = fix.reps;
    prof.frame.sfd_mode = mode;
    return prof;
}

struct CapSnapshot {
    std::vector<size_t> caps;
    bool operator==(const CapSnapshot& o) const { return caps == o.caps; }
};

CapSnapshot capacities(const DemodScratch& s)
{
    CapSnapshot snap;
    const auto add = [&snap](size_t c) { snap.caps.push_back(c); };
    add(s.work.capacity());
    add(s.derotated.capacity());
    add(s.energy.capacity());
    add(s.metric.capacity());
    add(s.corr.capacity());
    add(s.soft_chips.capacity());
    add(s.cir_taps.capacity());
    add(s.peaks.capacity());
    add(s.peak_values.capacity());
    add(s.softchip_corr.capacity());
    add(s.sfd_template.capacity());
    add(s.fold_buf.capacity());
    add(s.fold_sup_buf.capacity());
    add(s.timing_fold_cand_metrics.capacity());
    add(s.timing_fold_lag_metrics.capacity());
    add(s.timing_peak_indices.capacity());
    add(s.cir_avg_tail.capacity());
    add(s.cir_phase_rot.capacity());
    add(s.cfo_sym_z.capacity());
    add(s.cfo_coarse_z.capacity());
    add(s.cfo_fft_buf.capacity());
    add(s.cfo_mag_buf.capacity());
    add(s.sfd_folded.capacity());
    add(s.sfd_grid_sym_corr.capacity());
    add(s.sfd_grid_sym_pwr.capacity());
    add(s.sfd_grid_sym_valid.capacity());
    add(s.cached_seq.pcode.capacity());
    add(s.cached_seq.sfd_seq.capacity());
    add(s.cached_seq.sampled_pcode.capacity());
    add(s.cached_seq.ns_sfd_sparse.capacity());
    return snap;
}

} // namespace

// ---------------------------------------------------------------------------
// S1: one flipped (anti-phase) SFD symbol must no longer veto the whole lock.
// At -12 dB the centre-window metric sits in the 0.008..0.08 soft-polarity
// band, so the rescue really exercises check_sfd_polarity_soft().
// ---------------------------------------------------------------------------
BOOST_AUTO_TEST_SUITE(sfd_soft_polarity)

BOOST_AUTO_TEST_CASE(test_sfd_soft_polarity_rescues_single_flipped_symbol)
{
    const SfdFixture fix("4z2", 64);
    const openuwb::hrp::rx::DemodConfig prof = make_profile(fix, "4z2");
    const auto sfd_seq = fix.sfd_seq;

    const auto clean = fix.make_frame(-12.0, 1234u);
    DemodScratch scratch_clean;
    scratch_clean.reserve(clean.size());
    SfdResult sr_clean;
    BOOST_REQUIRE(stage_sfd(clean.data(), clean.size(), prof,
                                  fix.make_tr(fix.true_start), sfd_seq,
                                  fix.sync, sr_clean, scratch_clean));
    BOOST_CHECK_LE(std::llabs(sr_clean.sfd_start_sample - fix.true_sfd), 1);

    // Flip one non-zero 4z2 symbol (there are eight).  A hard all-symbol vote
    // rejects this; the coherent-weighted rule accepts 7/8 at 0.75 >= 0.65.
    const auto flipped = fix.make_frame(-12.0, 1234u, /*flip_symbol=*/0);
    DemodScratch scratch_flip;
    scratch_flip.reserve(flipped.size());
    SfdResult sr_flip;
    BOOST_REQUIRE(stage_sfd(flipped.data(), flipped.size(), prof,
                                  fix.make_tr(fix.true_start), sfd_seq,
                                  fix.sync, sr_flip, scratch_flip));
    BOOST_CHECK_LE(std::llabs(sr_flip.sfd_start_sample - fix.true_sfd), 1);
    // The centre-window metric is below the 0.08 direct floor, so the decision
    // came through the soft polarity check rather than the >=0.08 bypass.
    BOOST_CHECK_LT(sr_flip.metric, 0.08f);
    BOOST_CHECK_GE(sr_flip.metric, kSfdGridPeakFloor);
}

// ---------------------------------------------------------------------------
// S1: shifted-SFD hypotheses must never lock to a wrong sample, and pure noise
// must stay at 0 false alarms.  This unit case runs an 8-window deterministic
// smoke scan (single DemodScratch reused outside the loop); the full
// 200-window scan lives in the sfd_soft_polarity_mc suite below with the
// identical seeds and the identical false_alarms == 0 gate.
// ---------------------------------------------------------------------------
BOOST_AUTO_TEST_CASE(test_sfd_soft_polarity_rejects_shifted_sidelobes_and_noise)
{
    const SfdFixture fix("4z2", 32);
    const openuwb::hrp::rx::DemodConfig prof = make_profile(fix, "4z2");
    const auto sfd_seq = fix.sfd_seq;
    const auto frame = fix.make_frame(-8.0, 77u);

    // Timing hypotheses shifted by +-1..+-7 symbols.  The search may recover
    // the true SFD (offset windows / grid) or fail, but it must never report a
    // sidelobe position.
    for (int shift = -7; shift <= 7; ++shift) {
        if (shift == 0)
            continue;
        const int64_t start =
            fix.true_start + static_cast<int64_t>(shift) *
                                  static_cast<int64_t>(kSym);
        DemodScratch scratch;
        scratch.reserve(frame.size());
        SfdResult sr;
        const bool ok = stage_sfd(
            frame.data(), frame.size(), prof, fix.make_tr(start), sfd_seq,
            fix.sync, sr, scratch);
        if (ok) {
            const int64_t err = std::llabs(sr.sfd_start_sample - fix.true_sfd);
            BOOST_TEST_CONTEXT("shift=" << shift << " err=" << err)
            {
                BOOST_CHECK_LE(err, 2);
            }
        }
    }

    // 8-window deterministic pure-noise smoke: zero false alarms.  The
    // scratch and the noise buffer are allocated/reserved once, outside the
    // loop (the full 200-window tier:mc scan below does the same).
    int false_alarms = 0;
    std::vector<std::complex<float>> noise(fix.n);
    DemodScratch scratch;
    scratch.reserve(noise.size());
    for (int w = 0; w < 8; ++w) {
        openuwb::test_common::fill_awgn(
            noise, 90000u + static_cast<uint32_t>(w));
        SfdResult sr;
        if (stage_sfd(noise.data(), noise.size(), prof,
                            fix.make_tr(fix.true_start), sfd_seq, fix.sync,
                            sr, scratch))
            ++false_alarms;
    }
    BOOST_TEST_MESSAGE("sfd refactor noise smoke false alarms=" << false_alarms);
    BOOST_CHECK_EQUAL(false_alarms, 0);
}

// ---------------------------------------------------------------------------
// S2: a weak (-14 dB) packet whose centre-window metric is below the legacy
// 0.02 floor but above 0.008 must pass in the FIRST window -- no +-1..+-4
// symbol rescan, no discrete grid.
// ---------------------------------------------------------------------------
BOOST_AUTO_TEST_CASE(test_sfd_low_floor_hits_center_window_without_offset_scan)
{
    const SfdFixture fix("4z2", 64);
    const openuwb::hrp::rx::DemodConfig prof = make_profile(fix, "4z2");
    const auto sfd_seq = fix.sfd_seq;
    // -14 dB with this seed puts the locked centre-window metric at ~0.0159,
    // i.e. near the middle of the new [0.008, 0.02) band.
    const auto frame = fix.make_frame(-14.0, 2026u);

    DemodScratch scratch;
    scratch.reserve(frame.size());
    SfdResult sr;
    BOOST_REQUIRE(stage_sfd(frame.data(), frame.size(), prof,
                                  fix.make_tr(fix.true_start), sfd_seq,
                                  fix.sync, sr, scratch));
    BOOST_CHECK_LE(std::llabs(sr.sfd_start_sample - fix.true_sfd), 2);
    BOOST_CHECK_EQUAL(sr.search_windows, 1u);
    // Must sit strictly inside the NEW low-floor band [0.008, 0.02): a value
    // >= 0.02 would also have passed the old floor and would not prove the
    // S2 change; a value < 0.008 could not have passed at all.
    BOOST_TEST_MESSAGE("lowfloor metric=" << sr.metric);
    BOOST_CHECK_GE(sr.metric, kSfdGridPeakFloor);
    BOOST_CHECK_LT(sr.metric, 0.02f);
}

// ---------------------------------------------------------------------------
// S4: rotating disjoint gaps in non-monotonic order (the incremental contract)
// must reproduce one full-range rotation sample by sample.
// ---------------------------------------------------------------------------
BOOST_AUTO_TEST_CASE(test_sfd_incremental_derotate_matches_full_rotation)
{
    openuwb::hrp::rx::DemodConfig prof = openuwb::hrp::rx::DemodConfig::Default();
    constexpr size_t n = 20000;
    std::vector<std::complex<float>> rx(n);
    std::mt19937 rng(5u);
    std::normal_distribution<float> g(0.0f, 1.0f);
    for (auto& v : rx)
        v = std::complex<float>(g(rng), g(rng));

    const double cfo_hz = 50000.0;
    DemodScratch full;
    full.reserve(n);
    uint64_t us = 0;
    uint32_t kernel = 0;
    derotate_cfo_range(rx.data(), n, prof, cfo_hz, 0, n, full, us, kernel);

    // Same total interval, applied as middle -> left gap -> right gap.
    DemodScratch inc;
    inc.reserve(n);
    const size_t lo = 4096, hi = 12288;
    derotate_cfo_range(rx.data(), n, prof, cfo_hz, lo, hi, inc, us, kernel);
    derotate_cfo_range(rx.data(), n, prof, cfo_hz, 0, lo, inc, us, kernel);
    derotate_cfo_range(rx.data(), n, prof, cfo_hz, hi, n, inc, us, kernel);

    BOOST_REQUIRE_EQUAL(full.derotated.size(), n);
    BOOST_REQUIRE_EQUAL(inc.derotated.size(), n);
    float max_err = 0.0f;
    for (size_t i = 0; i < n; ++i)
        max_err = std::max(max_err, std::abs(full.derotated[i] - inc.derotated[i]));
    BOOST_TEST_MESSAGE("incremental derotate max error=" << max_err);
    BOOST_CHECK_LE(max_err, 1e-6f);
}

// ---------------------------------------------------------------------------
// Late acquisition: timing started >36 symbols late, so the true SFD is earlier
// than expected; the (-preamble_repetitions+1 .. -37) backward grid must still
// find it through the new range-aware entry point (no-op callback here).
// ---------------------------------------------------------------------------
BOOST_AUTO_TEST_CASE(test_sfd_late_acquisition_rescue_still_works)
{
    std::vector<std::complex<float>> iq, tmpl;
    BOOST_REQUIRE(load_cf32(golden_dir() + "/window.cfile", iq));
    BOOST_REQUIRE(load_cf32(testdata_path("reference_preamble.bin"), tmpl));

    DemodScratch scratch;
    scratch.reserve(iq.size());
    auto prof = openuwb::hrp::rx::DemodConfig::Default();
    TimingResult tr;
    BOOST_REQUIRE(
        stage_timing(iq.data(), iq.size(), prof, tmpl, 9984, tr, scratch));
    tr.preamble_start_sample += static_cast<int64_t>(45 * openuwb::hrp::kHrpSamplesPerSymbol);

    const auto sfd_seq = openuwb::hrp::GetSfdSequence("ieee");
    SfdResult sr;
    const auto no_rotate = [](size_t, size_t) {};
    BOOST_REQUIRE(stage_sfd(iq.data(), iq.size(), prof, tr, sfd_seq, tmpl,
                                  sr, scratch, no_rotate));
    BOOST_CHECK_EQUAL(sr.sfd_start_sample, int64_t(75008));
    BOOST_CHECK_GE(sr.metric, 0.95f);
}

// ---------------------------------------------------------------------------
// S3: forcing the discrete grid twice must leave every DemodScratch capacity
// unchanged (warm path zero allocation).
// ---------------------------------------------------------------------------
BOOST_AUTO_TEST_CASE(test_sfd_discrete_grid_warm_call_zero_allocation)
{
    const SfdFixture fix("4z2", 32);
    const openuwb::hrp::rx::DemodConfig prof = make_profile(fix, "4z2");
    const auto sfd_seq = fix.sfd_seq;
    // A >4-symbol timing error forces the +/-36 discrete grid (the +/-4 windows
    // miss), so the flat grid scratch is exercised.
    TimingResult tr = fix.make_tr(
        fix.true_start + static_cast<int64_t>(6 * kSym));
    const auto frame = fix.make_frame(-12.0, 909u);

    DemodScratch scratch;
    scratch.reserve(frame.size());
    SfdResult sr;
    const bool first_ok = stage_sfd(frame.data(), frame.size(), prof, tr,
                                          sfd_seq, fix.sync, sr, scratch);
    BOOST_REQUIRE(first_ok);
    BOOST_CHECK_LE(std::llabs(sr.sfd_start_sample - fix.true_sfd), 2);
    // A 6-symbol seed cannot be reached by the +-4-symbol windows, so any
    // count above 1 means the discrete-grid pass actually ran.
    BOOST_CHECK_GE(sr.search_windows, 2u);

    const CapSnapshot before = capacities(scratch);

    SfdResult sr2;
    const bool second_ok = stage_sfd(frame.data(), frame.size(), prof, tr,
                                           sfd_seq, fix.sync, sr2, scratch);
    BOOST_REQUIRE(second_ok);
    BOOST_CHECK_EQUAL(sr2.sfd_start_sample, sr.sfd_start_sample);

    const CapSnapshot after = capacities(scratch);
    BOOST_CHECK(before == after);
}

// ---------------------------------------------------------------------------
// Regression for try2 false-SFD bug: a low-SNR discrete-grid candidate
// inside PHR/Payload (preceded by modulated data rather than coherent SYNC)
// must be rejected by the SYNC-before-SFD physical consistency gate.
// ---------------------------------------------------------------------------
BOOST_AUTO_TEST_CASE(test_sfd_discrete_grid_rejects_payload_false_peak_without_sync)
{
    const SfdFixture fix("4z2", 64);
    const openuwb::hrp::rx::DemodConfig prof = make_profile(fix, "4z2");
    const auto sfd_seq = fix.sfd_seq;

    // Build a frame with SYNC preamble, NO true SFD at true_sfd, randomized
    // +/-1 SYNC-like symbols (simulating modulated PHR/Payload) after
    // true_sfd, and a spurious 4z2 pattern planted at +20 symbols into payload.
    const size_t total_n = static_cast<size_t>(fix.true_sfd) +
                           (20 + fix.sfd_seq.size() + 4) * kSym + 4096;
    std::vector<std::complex<float>> rx(total_n, std::complex<float>(0.0f, 0.0f));
    for (size_t i = 0; i < fix.reps; ++i)
        std::copy(fix.sync.begin(), fix.sync.end(),
                  rx.begin() + fix.true_start + static_cast<int64_t>(i * kSym));

    std::mt19937 rng(4242u);
    for (size_t s = 0; s < 20; ++s) {
        const float sign = (rng() & 1u) ? 1.0f : -1.0f;
        const int64_t off = fix.true_sfd + static_cast<int64_t>(s * kSym);
        for (size_t k = 0; k < kSym; ++k)
            rx[static_cast<size_t>(off) + k] = sign * fix.sync[k];
    }
    const int64_t fake_sfd = fix.true_sfd + static_cast<int64_t>(20 * kSym);
    std::copy(fix.sfd_wf.begin(), fix.sfd_wf.end(), rx.begin() + fake_sfd);

    // Add -12 dB in-band AWGN so the fake SFD sits in the low-SNR discrete-grid
    // regime (< 0.3 threshold) rather than the >= 0.3 high-SNR regime.
    const double snr_lin = std::pow(10.0, -12.0 / 10.0);
    const double p_noise = fix.p_sig * (kWorkBandHz / kInBandHz) / snr_lin;
    const float sigma = static_cast<float>(std::sqrt(p_noise / 2.0));
    std::normal_distribution<float> g(0.0f, 1.0f);
    for (auto& v : rx)
        v += std::complex<float>(sigma * g(rng), sigma * g(rng));

    DemodScratch scratch;
    scratch.reserve(rx.size());
    SfdResult sr;
    BOOST_CHECK(!stage_sfd(rx.data(), rx.size(), prof,
                                 fix.make_tr(fix.true_start), sfd_seq,
                                 fix.sync, sr, scratch));
}

BOOST_AUTO_TEST_SUITE_END()

// ---------------------------------------------------------------------------
// tier:mc -- the original 200-window pure-noise false-alarm scan, unchanged:
// same per-window seeds (90000+w), same unit-variance AWGN draw order, same
// false_alarms == 0 gate.  Only the DemodScratch and the noise buffer are
// hoisted outside the loop (reserved once), which is exactly the long tail
// that made this case cost ~90 s under scalar-debug / ~109 s under ASan+UBSan
// while buying no additional statistics.
// ---------------------------------------------------------------------------
BOOST_AUTO_TEST_SUITE(sfd_soft_polarity_mc)

BOOST_AUTO_TEST_CASE(test_sfd_soft_polarity_mc_noise_200_windows)
{
    const SfdFixture fix("4z2", 32);
    const openuwb::hrp::rx::DemodConfig prof = make_profile(fix, "4z2");
    const auto sfd_seq = fix.sfd_seq;

    int false_alarms = 0;
    std::vector<std::complex<float>> noise(fix.n);
    DemodScratch scratch;
    scratch.reserve(noise.size());
    for (int w = 0; w < 200; ++w) {
        openuwb::test_common::fill_awgn(
            noise, 90000u + static_cast<uint32_t>(w));
        SfdResult sr;
        if (stage_sfd(noise.data(), noise.size(), prof,
                            fix.make_tr(fix.true_start), sfd_seq, fix.sync,
                            sr, scratch))
            ++false_alarms;
    }
    BOOST_TEST_MESSAGE("sfd refactor noise false alarms=" << false_alarms);
    BOOST_CHECK_EQUAL(false_alarms, 0);
}

BOOST_AUTO_TEST_SUITE_END()
