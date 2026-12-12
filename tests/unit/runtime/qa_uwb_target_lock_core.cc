/*
 * QA for the native periodic-target lock core and the LockedBounded
 * synchronization strategy.
 *
 * These are the "math/state" acceptance items of
 * docs/performance/X410_目标周期锁定与随机干扰双路径修改规划_2026-11-15.md §10.1:
 *   - non-integer period and long-horizon drift
 *   - missed slots, out-of-order feedback, stale generations
 *   - same-code false target, low-correlation start SYNC
 *   - integer coordinate and resample group-delay mapping
 *   - LockedBounded really does not fall back to a wide scan
 *   - holdover widening, reacquire, interference classification
 */
#include <boost/test/unit_test.hpp>

#include "sync/timing_sync.h"
#include <openuwb/phy/hrp/common/grid_math.h>
#include <openuwb/phy/hrp/rx/periodic_lock_tracker.h>
#include <openuwb/runtime/core/timed_rx_plan.h>
#include <openuwb/runtime/rx/lock_feedback_queue.h>

#include <cmath>
#include <complex>
#include <cstdint>
#include <limits>
#include <vector>

namespace {

using openuwb::hrp::rx::CandidateClass;
using openuwb::hrp::rx::InterferenceCandidate;
using openuwb::hrp::rx::PeriodicLockConfig;
using openuwb::hrp::rx::PeriodicLockTracker;
using openuwb::hrp::rx::LockState;
using openuwb::hrp::rx::LockObservation;
using openuwb::hrp::rx::TargetSlotOutcome;
using openuwb::hrp::rx::TargetSlotPlan;

constexpr double kFs = 737280000.0;
constexpr double kNominalPeriodS = 5.0e-3;
// The measured live period from the planning document: 4.999864 ms.
constexpr double kTruePeriodS = 4.999864e-3;
constexpr double kTruePeriodSamples = kTruePeriodS * kFs;

openuwb::hrp::rx::PeriodicLockConfig make_config()
{
    openuwb::hrp::rx::PeriodicLockConfig cfg;
    cfg.sample_rate = kFs;
    cfg.nominal_period_s = kNominalPeriodS;
    cfg.verify_observations = 3;
    cfg.holdover_miss_count = 3;
    cfg.reacquire_miss_count = 8;
    cfg.period_observations = 16;
    cfg.residual_limit_samples = 512.0;
    cfg.residual_outlier_count = 3;
    cfg.holdover_guard_growth = 2048;
    cfg.holdover_guard_cap = 32768;
    cfg.feedback_queue_capacity = 64;
    cfg.code_index = 10;
    cfg.preamble_repetitions = 256;
    cfg.sfd_mode = "4z2";
    cfg.require_fcs = true;
    cfg.geometry = openuwb::hrp::rx::target_window_geometry(
        260096, 8128, 21504, 154624, 1024, 36864, 8192);
    // Job buffer for the widest geometry plus the holdover cap.  The QA spans
    // are the raw work-grid numbers, so this is larger than the live app's
    // 450000-sample buffer; only the capacity contract matters here.
    cfg.window_capacity = 600000;
    return cfg;
}

int64_t true_origin(uint64_t k, int64_t t0 = 1000000)
{
    return static_cast<int64_t>(
        std::llround(static_cast<double>(t0) +
                     static_cast<double>(k) * kTruePeriodSamples));
}

openuwb::hrp::rx::LockObservation good_obs(openuwb::hrp::rx::PeriodicLockTracker& lock, uint64_t slot, int64_t origin)
{
    openuwb::hrp::rx::LockObservation o;
    o.packet_id = slot + 1;
    o.schedule_generation = lock.generation();
    o.slot_index = slot;
    o.window_origin = origin - 36864;
    o.predicted_origin = lock.predicted(slot);
    o.observed_origin = origin;
    o.residual = origin - o.predicted_origin;
    o.timing_ok = true;
    o.sfd_ok = true;
    o.phr_ok = true;
    o.fcs_pass = true;
    o.code_index = 10;
    o.preamble_repetitions = 256;
    o.sfd_mode = "4z2";
    o.quality = 0.9f;
    o.from_target_window = true;
    return o;
}

void feed(openuwb::hrp::rx::PeriodicLockTracker& lock, const openuwb::hrp::rx::LockObservation& o)
{
    lock.apply_observation(o);
}

// ---------------------------------------------------------------------------
// Synthetic preamble for the LockedBounded strategy tests.
// ---------------------------------------------------------------------------
std::vector<std::complex<float>> make_real_template(size_t L)
{
    std::vector<std::complex<float>> t(L, std::complex<float>(0.0f, 0.0f));
    const int8_t* code = openuwb::hrp::GetPreambleCode(10);
    const auto sampled = openuwb::hrp::BuildSampledCode(
        code, openuwb::hrp::kHrpIpatovLength);
    for (size_t c = 0; c < sampled.size() && 2 * c < L; ++c) {
        if (sampled[c] != 0)
            t[2 * c] = std::complex<float>(static_cast<float>(sampled[c]), 0.0f);
    }
    return t;
}

std::vector<std::complex<float>> make_preamble_window(
    const std::vector<std::complex<float>>& tmpl,
    size_t start,
    size_t reps,
    size_t n)
{
    std::vector<std::complex<float>> rx(n, std::complex<float>(0.0f, 0.0f));
    const size_t L = tmpl.size();
    for (size_t r = 0; r < reps; ++r) {
        for (size_t k = 0; k < L; ++k) {
            const size_t i = start + r * L + k;
            if (i < n)
                rx[i] = tmpl[k];
        }
    }
    return rx;
}

} // namespace

// ===========================================================================
// 1. Non-integer period + long-horizon drift
// ===========================================================================
BOOST_AUTO_TEST_SUITE(target_lock_core)

BOOST_AUTO_TEST_CASE(lock_acceptance_is_independent_of_payload_crc)
{
    auto cfg = make_config();
    cfg.require_fcs = false;
    PeriodicLockTracker lock(cfg);
    for (unsigned i = 0; i < 4; ++i) {
        auto obs = good_obs(lock, i, true_origin(i));
        obs.phr_ok = obs.fcs_checked = i >= 2;
        obs.fcs_pass = i == 3;
        BOOST_REQUIRE(lock.apply_observation(obs));
    }
    BOOST_CHECK(lock.locked());
    BOOST_CHECK_EQUAL(lock.stats().lock_accepted, 4u);
    BOOST_CHECK_EQUAL(lock.stats().sfd_ok, 4u);
    BOOST_CHECK_EQUAL(lock.stats().fcs_ok, 1u);
    BOOST_CHECK_EQUAL(lock.stats().fcs_failed, 1u);

    cfg.require_fcs = true;
    PeriodicLockTracker strict(cfg);
    auto obs = good_obs(strict, 0, true_origin(0));
    obs.fcs_pass = false;
    BOOST_CHECK(!strict.apply_observation(obs));
    BOOST_CHECK_EQUAL(strict.stats().fcs_failed, 0u);
    BOOST_CHECK_EQUAL(strict.stats().decode_failed, 1u);
}

BOOST_AUTO_TEST_CASE(live_timed_handoff_discounts_only_planned_prefix)
{
    for (uint64_t skip : {12u, 13u, 32u}) {
        auto cfg = make_config();
        cfg.sample_rate = 1250e6;
        PeriodicLockTracker lock(cfg);
        for (uint64_t k = 0; k < 3; ++k)
            feed(lock, good_obs(lock, k, 1000000 + k * 6249994));
        BOOST_REQUIRE(lock.locked());
        const auto first = 2 + skip;
        TargetSlotPlan plan;
        BOOST_REQUIRE(lock.next_plan(lock.predicted(first) - 100000, plan));
        BOOST_REQUIRE_EQUAL(plan.slot_index, first);
        auto obs = good_obs(lock, first, lock.predicted(first));
        BOOST_CHECK(!lock.apply_observation(obs));
        lock.commit_live_timed_plan(plan);
        // A clean first window is accepted, but neither an unissued
        // neighbor nor an acquisition observation may use the exception.
        auto clean = lock;
        BOOST_CHECK(!clean.apply_observation(good_obs(clean, first+1, clean.predicted(first+1))));
        auto blind = obs;
        blind.from_target_window = false;
        BOOST_CHECK(!clean.apply_observation(blind));
        BOOST_REQUIRE(clean.apply_observation(obs));
        BOOST_CHECK_EQUAL(clean.last_valid_origin(), obs.observed_origin);
        BOOST_CHECK(!clean.apply_observation(obs));
        auto bad = obs;
        bad.schedule_generation++;
        BOOST_CHECK(!lock.apply_observation(bad));
        bad = obs;
        bad.observed_origin += 513;
        BOOST_CHECK(!lock.apply_observation(bad));
        bad = obs;
        bad.code_index = 9;
        BOOST_CHECK(!lock.apply_observation(bad));
        bad = obs;
        bad.fcs_pass = false;
        BOOST_CHECK(!lock.apply_observation(bad));
        // The next issued window can still bridge a failed first command.
        BOOST_REQUIRE(lock.next_plan(plan.window_end, plan));
        lock.commit_live_timed_plan(plan);
        BOOST_REQUIRE(lock.apply_observation(good_obs(lock, first + 1, lock.predicted(first + 1))));
        BOOST_CHECK_EQUAL(lock.last_valid_origin(), lock.predicted(first + 1));
        BOOST_CHECK_EQUAL(lock.stats().out_of_grid, 1u);
        for (uint64_t k = first + 12; k < first + 20; ++k) {
            BOOST_REQUIRE(lock.next_plan(lock.predicted(k) - 100000, plan));
            lock.commit_live_timed_plan(plan);
            BOOST_CHECK(!lock.apply_observation(good_obs(lock, k, lock.predicted(k))));
        }
        BOOST_CHECK(lock.state() == LockState::Reacquire);
    }
}

BOOST_AUTO_TEST_CASE(non_integer_period_learns_and_does_not_drift)
{
    auto cfg = make_config();
    cfg.period_observations = 32;
    openuwb::hrp::rx::PeriodicLockTracker lock(cfg);
    BOOST_REQUIRE_EQUAL(static_cast<int>(lock.state()),
                        static_cast<int>(openuwb::hrp::rx::LockState::Acquire));
    BOOST_REQUIRE(!lock.scheduled());

    for (uint64_t k = 0; k < 32; ++k)
        feed(lock, good_obs(lock, k, true_origin(k)));

    BOOST_REQUIRE_EQUAL(static_cast<int>(lock.state()),
                        static_cast<int>(openuwb::hrp::rx::LockState::Locked));
    // The learned period must match the true non-integer period.
    BOOST_CHECK_SMALL(lock.period_samples() - kTruePeriodSamples, 0.05);
    // And the nominal 5 ms must be visibly rejected.
    BOOST_CHECK_GT(std::abs(lock.period_samples() - kNominalPeriodS * kFs), 50.0);

    // Prediction stays usable over a moderate horizon (inside the ±256 ROI).
    BOOST_CHECK_LE(std::abs(lock.predicted(1000) - true_origin(1000)), 64);

    // Over a very long horizon the residual is bounded by the integer
    // quantisation of the observations, and is far better than a cumulative
    // rounded-integer grid (which is what the contract forbids).
    const int64_t learned_err =
        std::abs(lock.predicted(10000) - true_origin(10000));
    const int64_t cumulative =
        1000000 + static_cast<int64_t>(10000) *
                      static_cast<int64_t>(std::llround(kTruePeriodSamples));
    const int64_t cumulative_err = std::abs(cumulative - true_origin(10000));
    const int64_t nominal_err = std::abs(
        1000000 + static_cast<int64_t>(10000) *
                      static_cast<int64_t>(std::llround(kNominalPeriodS * kFs)) -
        true_origin(10000));
    BOOST_CHECK_LT(learned_err, 500);
    BOOST_CHECK_GT(cumulative_err, 2000);
    BOOST_CHECK_GT(nominal_err, 900000);
    BOOST_CHECK_LT(learned_err * 5, cumulative_err);

    const auto st = lock.stats();
    BOOST_CHECK_EQUAL(st.lock_entries, 1u);
    BOOST_CHECK_EQUAL(st.reacquire_entries, 0u);
    BOOST_CHECK_GT(st.period_updates, 0u);
    BOOST_CHECK_GT(st.fcs_ok, 0u);
}

// ===========================================================================
// 2. A single missed slot is still the same grid
// ===========================================================================
BOOST_AUTO_TEST_CASE(missing_slot_does_not_restart_the_period)
{
    openuwb::hrp::rx::PeriodicLockTracker lock(make_config());
    for (uint64_t k = 0; k < 12; ++k) {
        if (k == 4 || k == 5)
            continue; // two consecutive missing packets = one missed slot pair
        feed(lock, good_obs(lock, k, true_origin(k)));
    }
    BOOST_REQUIRE_EQUAL(static_cast<int>(lock.state()),
                        static_cast<int>(openuwb::hrp::rx::LockState::Locked));
    BOOST_CHECK_SMALL(lock.period_samples() - kTruePeriodSamples, 1.0);
    BOOST_CHECK_EQUAL(lock.stats().reacquire_entries, 0u);
    BOOST_CHECK_LE(std::abs(lock.predicted(12) - true_origin(12)), 1);
}

// ===========================================================================
// 3. Out-of-order feedback and duplicate slots
// ===========================================================================
BOOST_AUTO_TEST_CASE(out_of_order_feedback_is_order_independent)
{
    openuwb::hrp::rx::PeriodicLockTracker ordered(make_config());
    openuwb::hrp::rx::PeriodicLockTracker reversed(make_config());
    const uint64_t n = 12;
    for (uint64_t k = 0; k < n; ++k)
        feed(ordered, good_obs(ordered, k, true_origin(k)));
    // Reverse arrival order: worker completion order is NOT air order.
    for (uint64_t i = 0; i < n; ++i) {
        const uint64_t k = n - 1 - i;
        feed(reversed, good_obs(reversed, k, true_origin(k)));
    }
    BOOST_REQUIRE_EQUAL(static_cast<int>(ordered.state()),
                        static_cast<int>(reversed.state()));
    BOOST_CHECK_SMALL(reversed.period_samples() - kTruePeriodSamples, 1.0);
    BOOST_CHECK_LE(std::abs(reversed.predicted(50) - ordered.predicted(50)), 1);

    // A duplicate slot must not move the lock a second time.
    const double before = reversed.period_samples();
    const uint64_t updates_before = reversed.stats().period_updates;
    feed(reversed, good_obs(reversed, 3, true_origin(3)));
    BOOST_CHECK_EQUAL(reversed.stats().period_updates, updates_before);
    BOOST_CHECK_EQUAL(reversed.period_samples(), before);
    BOOST_CHECK_GT(reversed.stats().duplicate_observations, 0u);
}

// ===========================================================================
// 4. Stale generation feedback is ignored
// ===========================================================================
BOOST_AUTO_TEST_CASE(stale_generation_is_rejected)
{
    openuwb::hrp::rx::PeriodicLockTracker lock(make_config());
    for (uint64_t k = 0; k < 6; ++k)
        feed(lock, good_obs(lock, k, true_origin(k)));
    const double period = lock.period_samples();
    const int64_t t0 = std::llround(lock.t0_exact());
    const uint64_t stale_before = lock.stats().stale_observations;

    auto o = good_obs(lock, 6, true_origin(6) + 100000);
    o.schedule_generation = lock.generation() - 1; // old lock
    feed(lock, o);

    BOOST_CHECK_EQUAL(lock.stats().stale_observations, stale_before + 1);
    BOOST_CHECK_EQUAL(lock.period_samples(), period);
    BOOST_CHECK_EQUAL(std::llround(lock.t0_exact()), t0);
}

// ===========================================================================
// 5. Same-code / different-code false target
// ===========================================================================
BOOST_AUTO_TEST_CASE(identity_mismatch_never_moves_the_lock)
{
    openuwb::hrp::rx::PeriodicLockTracker lock(make_config());
    for (uint64_t k = 0; k < 6; ++k)
        feed(lock, good_obs(lock, k, true_origin(k)));
    const double period = lock.period_samples();
    const int64_t t0 = std::llround(lock.t0_exact());
    const uint64_t rejects_before = lock.stats().identity_rejects;

    auto o = good_obs(lock, 6, true_origin(6) + 5000);
    o.code_index = 9; // a different preamble code
    feed(lock, o);

    BOOST_CHECK_EQUAL(lock.stats().identity_rejects, rejects_before + 1);
    BOOST_CHECK_EQUAL(lock.period_samples(), period);
    BOOST_CHECK_EQUAL(std::llround(lock.t0_exact()), t0);

    // FCS failure is also not identity.
    auto f = good_obs(lock, 7, true_origin(7));
    f.fcs_pass = false;
    feed(lock, f);
    BOOST_CHECK_EQUAL(lock.stats().identity_rejects, rejects_before + 2);
    BOOST_CHECK_EQUAL(std::llround(lock.t0_exact()), t0);
}

// ===========================================================================
// 6. Low-correlation start SYNC is a miss, not a timing update
// ===========================================================================
BOOST_AUTO_TEST_CASE(timing_failure_is_a_miss)
{
    openuwb::hrp::rx::PeriodicLockTracker lock(make_config());
    for (uint64_t k = 0; k < 6; ++k)
        feed(lock, good_obs(lock, k, true_origin(k)));
    const int64_t t0 = std::llround(lock.t0_exact());

    auto o = good_obs(lock, 6, true_origin(6));
    o.timing_ok = false;   // startup SYNC below the verification threshold
    o.sfd_ok = false;
    o.observed_origin = -1; // no detection
    feed(lock, o);

    BOOST_CHECK_EQUAL(std::llround(lock.t0_exact()), t0);
    BOOST_CHECK_GT(lock.stats().not_detected, 0u);
}

// ===========================================================================
// 7. Integer coordinate + resample group-delay mapping
// ===========================================================================
BOOST_AUTO_TEST_CASE(native_work_coordinate_mapping_round_trips)
{
    const double gd = 1039.0; // (T-1)/2 for the quality_minorder 65/48 filter
    for (int64_t p = 0; p < 200000; p += 977) {
        const int64_t work = static_cast<int64_t>(
            std::llround((static_cast<double>(p) * 65.0 + gd) / 48.0));
        const int64_t native = openuwb::hrp::map_work_sample_to_native(
            work, 998400000.0, kFs, gd);
        BOOST_CHECK_LE(std::abs(native - p), 1);
    }
}


// ===========================================================================
// 8. LockedBounded never escalates to a wide scan
// ===========================================================================
BOOST_AUTO_TEST_CASE(locked_bounded_never_uses_a_wide_scan)
{
    const size_t L = 1016;
    const size_t reps = 256;
    const size_t start = 5000;
    const size_t n = start + reps * L + 4096;
    const auto tmpl = make_real_template(L);
    const auto rx = make_preamble_window(tmpl, start, reps, n);

    openuwb::hrp::rx::DemodConfig p;
    p.frame.code_index = 10;
    p.frame.sync_repetitions = reps;
    p.frame.sfd_mode = "4z2";
    p.timing.sync_strategy = openuwb::hrp::rx::SyncStrategy::Locked;
    p.timing.locked_roi_samples = 256;

    openuwb::hrp::rx::DemodScratch scratch;
    scratch.reserve(n);

    openuwb::hrp::rx::TimingResult ok;
    // Seed 200 samples off the true origin: inside the ±256 ROI.
    BOOST_REQUIRE(openuwb::hrp::rx::sync_timing(
        rx.data(), n, p, tmpl, int64_t(start) + 200, ok, scratch));
    BOOST_CHECK_EQUAL(scratch.timing_diag.bounded_attempts, 1u);
    BOOST_CHECK_EQUAL(scratch.timing_diag.bounded_success, 1u);
    BOOST_CHECK_EQUAL(scratch.timing_diag.bounded_failures, 0u);
    // The contract: no legacy scan, no backtrack, and the ROI is bounded.
    BOOST_CHECK_EQUAL(scratch.timing_diag.bounded_legacy_scans, 0u);
    BOOST_CHECK_EQUAL(scratch.timing_diag.backtrack_symbols, 0u);
    BOOST_CHECK_EQUAL(scratch.timing_diag.bounded_roi_samples, 256u);
    BOOST_CHECK_LE(std::abs(ok.preamble_start_sample - int64_t(start)), 2);

    // Seed half a SYNC symbol away: no SYNC start lies inside the ±256 ROI, so
    // this is an explicit tracking failure, still with no wide scan.
    openuwb::hrp::rx::TimingResult miss;
    BOOST_CHECK(!openuwb::hrp::rx::sync_timing(
        rx.data(), n, p, tmpl, int64_t(start) + 508, miss, scratch));
    BOOST_CHECK_EQUAL(scratch.timing_diag.bounded_attempts, 1u);
    BOOST_CHECK_EQUAL(scratch.timing_diag.bounded_success, 0u);
    BOOST_CHECK_EQUAL(scratch.timing_diag.bounded_failures, 1u);
    BOOST_CHECK_EQUAL(scratch.timing_diag.bounded_legacy_scans, 0u);

    // The same far seed DOES succeed under the legacy acquisition strategy,
    // which proves the bounded path is genuinely more restrictive rather than
    // broken.
    auto legacy = p;
    legacy.timing.sync_strategy = openuwb::hrp::rx::SyncStrategy::Acquire;
    legacy.timing.search_margin = 40960;
    legacy.timing.max_backtrack_symbols = 40;
    openuwb::hrp::rx::TimingResult acq;
    BOOST_REQUIRE(openuwb::hrp::rx::sync_timing(
        rx.data(), n, legacy, tmpl, int64_t(start) + 508, acq, scratch));
    BOOST_CHECK_EQUAL(scratch.timing_diag.bounded_attempts, 0u);
    BOOST_CHECK_LE(std::abs(acq.preamble_start_sample - int64_t(start)), 2);
}

// ===========================================================================
// 9. Holdover widens the guards and keeps the prediction
// ===========================================================================
BOOST_AUTO_TEST_CASE(holdover_widens_guards_and_keeps_phase)
{
    openuwb::hrp::rx::PeriodicLockTracker lock(make_config());
    for (uint64_t k = 0; k < 8; ++k)
        feed(lock, good_obs(lock, k, true_origin(k)));
    const int64_t t0 = std::llround(lock.t0_exact());
    const double period = lock.period_samples();

    TargetSlotPlan before;
    BOOST_REQUIRE(lock.next_plan(true_origin(8) - 100000, before));
    BOOST_CHECK(!before.widened);

    // Three consecutive target failures -> HOLDOVER.
    for (uint64_t k = 8; k < 8 + 3; ++k) {
        auto o = good_obs(lock, k, true_origin(k));
        o.observed_origin = -1;
        feed(lock, o);
    }
    BOOST_REQUIRE_EQUAL(static_cast<int>(lock.state()),
                        static_cast<int>(openuwb::hrp::rx::LockState::Holdover));
    // The phase/period prediction is untouched by failures.
    BOOST_CHECK_EQUAL(std::llround(lock.t0_exact()), t0);
    BOOST_CHECK_EQUAL(lock.period_samples(), period);

    TargetSlotPlan after;
    BOOST_REQUIRE(lock.next_plan(true_origin(11) - 100000, after));
    BOOST_CHECK(after.widened);
    BOOST_CHECK_GT(after.pre_guard, before.pre_guard);
    BOOST_CHECK_GT(after.post_guard, before.post_guard);
    BOOST_CHECK_EQUAL(after.capture, before.capture);
    BOOST_CHECK_GT(lock.stats().holdover_entries, 0u);
    BOOST_CHECK_GT(lock.stats().holdover_length, 0u);
}

// ===========================================================================
// 10. Sustained failures force REACQUIRE
// ===========================================================================
BOOST_AUTO_TEST_CASE(sustained_failures_reacquire)
{
    openuwb::hrp::rx::PeriodicLockTracker lock(make_config());
    for (uint64_t k = 0; k < 8; ++k)
        feed(lock, good_obs(lock, k, true_origin(k)));
    const uint64_t gen = lock.generation();
    for (uint64_t k = 8; k < 8 + 8; ++k) {
        auto o = good_obs(lock, k, true_origin(k));
        o.observed_origin = -1;
        feed(lock, o);
    }
    BOOST_CHECK_EQUAL(static_cast<int>(lock.state()),
                      static_cast<int>(openuwb::hrp::rx::LockState::Reacquire));
    BOOST_CHECK_GT(lock.generation(), gen);
    BOOST_CHECK_EQUAL(lock.stats().reacquire_entries, 1u);
    BOOST_CHECK(!lock.scheduled());

    // A new identity-valid target packet re-seeds from REACQUIRE.
    feed(lock, good_obs(lock, 0, true_origin(40)));
    BOOST_CHECK(lock.scheduled());
}

// ===========================================================================
// 11. Residual outliers force REACQUIRE
// ===========================================================================
BOOST_AUTO_TEST_CASE(residual_outliers_reacquire)
{
    openuwb::hrp::rx::PeriodicLockTracker lock(make_config());
    for (uint64_t k = 0; k < 8; ++k)
        feed(lock, good_obs(lock, k, true_origin(k)));
    for (uint64_t k = 8; k < 8 + 3; ++k)
        feed(lock, good_obs(lock, k, true_origin(k) + 20000)); // way off grid
    BOOST_CHECK_EQUAL(static_cast<int>(lock.state()),
                      static_cast<int>(openuwb::hrp::rx::LockState::Reacquire));
    BOOST_CHECK_GT(lock.stats().residual_outliers, 0u);
}

// ===========================================================================
// 12. Unexpected gap invalidates the grid
// ===========================================================================
BOOST_AUTO_TEST_CASE(discontinuity_invalidates_the_grid)
{
    openuwb::hrp::rx::PeriodicLockTracker lock(make_config());
    for (uint64_t k = 0; k < 8; ++k)
        feed(lock, good_obs(lock, k, true_origin(k)));
    const uint64_t gen = lock.generation();
    lock.note_time_discontinuity();
    BOOST_CHECK_EQUAL(static_cast<int>(lock.state()),
                      static_cast<int>(openuwb::hrp::rx::LockState::Reacquire));
    BOOST_CHECK_GT(lock.generation(), gen);
    BOOST_CHECK_EQUAL(lock.stats().discontinuity_events, 1u);
    BOOST_CHECK(!lock.scheduled());
}

// ===========================================================================
// 13. Interference classification and target-response dedup
// ===========================================================================
BOOST_AUTO_TEST_CASE(candidate_classification)
{
    openuwb::hrp::rx::PeriodicLockTracker lock(make_config());
    // Before the lock nothing can be called the target's own response.
    InterferenceCandidate c0;
    c0.start_sample = true_origin(0);
    c0.metric = 0.8;
    BOOST_CHECK_EQUAL(static_cast<int>(lock.classify_candidate(c0).cls),
                      static_cast<int>(CandidateClass::Unknown));

    for (uint64_t k = 0; k < 8; ++k)
        feed(lock, good_obs(lock, k, true_origin(k)));

    // Near a slot whose target decode succeeded -> the target's own response.
    InterferenceCandidate near;
    near.start_sample = true_origin(5) + 500;
    near.metric = 0.9;
    BOOST_CHECK_EQUAL(static_cast<int>(lock.classify_candidate(near).cls),
                      static_cast<int>(CandidateClass::TargetAssociated));

    // A confirmed different code is interference even inside the target window.
    InterferenceCandidate other = near;
    other.template_confirmed = true;
    other.code_index = 9;
    BOOST_CHECK_EQUAL(static_cast<int>(lock.classify_candidate(other).cls),
                      static_cast<int>(CandidateClass::Interference));

    // Far from the predicted grid -> interference / unknown, never the target.
    InterferenceCandidate far;
    far.start_sample = true_origin(5) + 200000;
    far.metric = 0.9;
    BOOST_CHECK_EQUAL(static_cast<int>(lock.classify_candidate(far).cls),
                      static_cast<int>(CandidateClass::Unknown));

    // Near a slot whose target decode FAILED stays Unknown: overlapping
    // interference must not be silently discarded.
    auto miss = good_obs(lock, 9, true_origin(9));
    miss.observed_origin = -1;
    feed(lock, miss);
    InterferenceCandidate near_failed;
    near_failed.start_sample = true_origin(9) + 300;
    near_failed.metric = 0.9;
    BOOST_CHECK_EQUAL(static_cast<int>(lock.classify_candidate(near_failed).cls),
                      static_cast<int>(CandidateClass::Unknown));

    const auto st = lock.stats();
    BOOST_CHECK_EQUAL(st.candidates, 5ull);
    BOOST_CHECK_EQUAL(st.candidates_target, 1ull);
    BOOST_CHECK_EQUAL(st.candidates_interference, 1ull);
    BOOST_CHECK_EQUAL(st.candidates_unknown, 3ull);
}

// ===========================================================================
// 14. Bounded feedback queue
// ===========================================================================
BOOST_AUTO_TEST_CASE(feedback_queue_is_bounded)
{
    auto cfg = make_config();
    cfg.feedback_queue_capacity = 4;
    openuwb::hrp::rx::PeriodicLockTracker lock(cfg);
    openuwb::runtime::rx::LockFeedbackQueue queue(cfg.feedback_queue_capacity);
    for (int i = 0; i < 4; ++i)
        BOOST_CHECK(queue.push(good_obs(lock, 0, true_origin(0))));
    BOOST_CHECK(!queue.push(good_obs(lock, 0, true_origin(0))));
    BOOST_CHECK_EQUAL(queue.drain(lock), 1u); // only one can seed
    BOOST_CHECK_EQUAL(lock.stats().queue_full, 1u);
}

// ===========================================================================
// 15. Slot accounting: expected / submitted / dropped / expired
// ===========================================================================
BOOST_AUTO_TEST_CASE(slot_accounting)
{
    openuwb::hrp::rx::PeriodicLockTracker lock(make_config());
    for (uint64_t k = 0; k < 6; ++k)
        feed(lock, good_obs(lock, k, true_origin(k)));

    TargetSlotPlan plan;
    BOOST_REQUIRE(lock.next_plan(true_origin(6) - 200000, plan));
    BOOST_CHECK_EQUAL(plan.generation, lock.generation());
    BOOST_CHECK_EQUAL(plan.predicted_origin, lock.predicted(plan.slot_index));
    BOOST_CHECK_EQUAL(plan.window_start,
                      plan.predicted_origin - int64_t(plan.pre_guard));
    BOOST_CHECK_EQUAL(plan.window_end,
                      plan.predicted_origin + int64_t(plan.capture) +
                          int64_t(plan.post_guard));

    lock.commit_plan(plan);
    BOOST_CHECK_EQUAL(lock.stats().expected_slots, 1u);
    BOOST_CHECK_EQUAL(lock.stats().submitted, 1u);

    lock.note_slot_outcome(plan.slot_index, TargetSlotOutcome::DroppedQueue);
    BOOST_CHECK_EQUAL(lock.stats().dropped_queue, 1u);

    // The same slot must never be planned twice after an abandon.
    lock.abandon_slot(plan.slot_index);
    TargetSlotPlan next;
    BOOST_REQUIRE(lock.next_plan(true_origin(6) - 200000, next));
    BOOST_CHECK_GT(next.slot_index, plan.slot_index);
}

// ===========================================================================
// 16. Runtime pre-guard update (LOCKED shrinks the window, the rest keeps it)
// ===========================================================================
BOOST_AUTO_TEST_CASE(runtime_pre_guard_update_keeps_plan_and_window_consistent)
{
    auto cfg = make_config();
    openuwb::hrp::rx::PeriodicLockTracker lock(cfg);
    const size_t wide = lock.pre_guard();
    BOOST_CHECK_EQUAL(wide, 36864u);
    BOOST_CHECK_EQUAL(lock.window_capacity(), 600000u);

    // Lock on a real grid first: the guard change happens while LOCKED.
    for (uint64_t k = 0; k < 6; ++k)
        feed(lock, good_obs(lock, k, true_origin(k)));
    BOOST_REQUIRE_EQUAL(static_cast<int>(lock.state()),
                        static_cast<int>(openuwb::hrp::rx::LockState::Locked));

    const size_t narrow = 8192;
    BOOST_REQUIRE(lock.set_pre_guard(narrow));
    BOOST_CHECK_EQUAL(lock.pre_guard(), narrow);
    BOOST_CHECK_EQUAL(lock.stats().pre_guard_updates, 1u);

    TargetSlotPlan plan;
    BOOST_REQUIRE(lock.next_plan(true_origin(6) - 200000, plan));
    // The window start, the plan's own guard and the predicted origin must
    // agree: this is the invariant the live scheduler relies on.
    BOOST_CHECK_EQUAL(plan.pre_guard, narrow);
    BOOST_CHECK_EQUAL(plan.window_start,
                      plan.predicted_origin - int64_t(narrow));
    BOOST_CHECK_EQUAL(plan.window_start + int64_t(plan.pre_guard),
                      plan.predicted_origin);
    // The capture/post-guard side is untouched by a guard change.
    BOOST_CHECK_EQUAL(plan.capture, cfg.geometry.capture);
    BOOST_CHECK_EQUAL(plan.post_guard, cfg.geometry.post_guard);
    BOOST_CHECK_EQUAL(plan.window_end,
                      plan.predicted_origin + int64_t(plan.capture) +
                          int64_t(plan.post_guard));
    BOOST_CHECK_LE(static_cast<size_t>(plan.window_end - plan.window_start),
                   lock.window_capacity());
    // plan_for_slot must be the same geometry as next_plan.
    const TargetSlotPlan again = lock.plan_for_slot(plan.slot_index);
    BOOST_CHECK_EQUAL(again.window_start, plan.window_start);
    BOOST_CHECK_EQUAL(again.window_end, plan.window_end);

    // Shrinking moves the window start LATER, so a cursor that already passed
    // the wide start still yields a window that begins at or after it.
    const int64_t cursor = true_origin(6) - 20000;
    TargetSlotPlan near;
    BOOST_REQUIRE(lock.next_plan(cursor, near));
    BOOST_CHECK_GE(near.window_start, cursor);

    // A state change back to the wide guard restores the exact old geometry.
    BOOST_REQUIRE(lock.set_pre_guard(wide));
    BOOST_CHECK_EQUAL(lock.pre_guard(), wide);
    BOOST_CHECK_EQUAL(lock.stats().pre_guard_updates, 2u);
    const TargetSlotPlan restored = lock.plan_for_slot(plan.slot_index);
    BOOST_CHECK_EQUAL(restored.window_start, plan.predicted_origin - int64_t(wide));
    BOOST_CHECK_EQUAL(restored.window_end, plan.window_end);

    // A no-op update is accepted but must not be counted as a change.
    BOOST_CHECK(lock.set_pre_guard(wide));
    BOOST_CHECK_EQUAL(lock.stats().pre_guard_updates, 2u);

    // Holdover widening is added on top of whatever guard is effective, and
    // the widened geometry must still fit the job buffer.
    BOOST_REQUIRE(lock.set_pre_guard(narrow));
    for (uint64_t k = 6; k < 9; ++k) {
        auto miss = good_obs(lock, k, true_origin(k));
        miss.observed_origin = -1;
        feed(lock, miss);
    }
    BOOST_REQUIRE_EQUAL(static_cast<int>(lock.state()),
                        static_cast<int>(openuwb::hrp::rx::LockState::Holdover));
    TargetSlotPlan held;
    BOOST_REQUIRE(lock.next_plan(true_origin(9) - 100000, held));
    BOOST_CHECK(held.widened);
    // Growth is per consecutive miss (3 misses -> 3 * 2048, under the cap).
    BOOST_CHECK_EQUAL(held.pre_guard, narrow + 3 * cfg.holdover_guard_growth);
    BOOST_CHECK_EQUAL(held.window_start,
                      held.predicted_origin - int64_t(held.pre_guard));
    BOOST_CHECK_LE(static_cast<size_t>(held.window_end - held.window_start),
                   lock.window_capacity());
}

// ===========================================================================
// 17. Runtime pre-guard update fails closed outside the job buffer
// ===========================================================================
BOOST_AUTO_TEST_CASE(runtime_pre_guard_update_fails_closed)
{
    auto cfg = make_config();
    openuwb::hrp::rx::PeriodicLockTracker lock(cfg);
    const size_t wide = lock.pre_guard();
    const size_t capture = cfg.geometry.capture;
    const size_t post = cfg.geometry.post_guard;

    // Zero is never a valid guard.
    BOOST_CHECK(!lock.set_pre_guard(0));
    BOOST_CHECK_EQUAL(lock.pre_guard(), wide);
    BOOST_CHECK_EQUAL(lock.stats().pre_guard_updates, 0u);

    // One sample over the job buffer must be refused, not clamped.
    const size_t fits = cfg.window_capacity - capture - post;
    BOOST_REQUIRE(lock.set_pre_guard(fits));
    BOOST_CHECK_EQUAL(lock.pre_guard(), fits);
    BOOST_CHECK(!lock.set_pre_guard(fits + 1));
    BOOST_CHECK_EQUAL(lock.pre_guard(), fits); // unchanged after the refusal
    BOOST_CHECK_EQUAL(lock.stats().pre_guard_updates, 1u);

    // A core without a declared job buffer refuses every update.
    auto unbounded = make_config();
    unbounded.window_capacity = 0;
    openuwb::hrp::rx::PeriodicLockTracker raw(unbounded);
    BOOST_CHECK(!raw.set_pre_guard(8192));
    BOOST_CHECK_EQUAL(raw.pre_guard(), 36864u);

    // A geometry without a capture span is not a window at all.
    auto broken = make_config();
    broken.geometry.capture = 0;
    openuwb::hrp::rx::PeriodicLockTracker invalid(broken);
    BOOST_CHECK(!invalid.set_pre_guard(8192));
}

// ===========================================================================
// 18. The association window does not follow a guard shrink
// ===========================================================================
BOOST_AUTO_TEST_CASE(association_window_is_not_narrowed_by_guard_shrink)
{
    auto cfg = make_config();
    openuwb::hrp::rx::PeriodicLockTracker lock(cfg);
    for (uint64_t k = 0; k < 6; ++k)
        feed(lock, good_obs(lock, k, true_origin(k)));
    BOOST_REQUIRE(lock.set_pre_guard(8192));

    // Schedule slot 6 (outcome Submitted) so association can resolve.
    TargetSlotPlan plan;
    BOOST_REQUIRE(lock.next_plan(true_origin(6) - 200000, plan));
    lock.commit_plan(plan);

    // 20000 samples from the prediction is outside the shrunken 8192 guard but
    // inside the association window captured at construction (36864).  The
    // guard shrink must not reclassify the target's own response.
    InterferenceCandidate near;
    near.start_sample = plan.predicted_origin + 20000;
    near.metric = 0.9;
    const auto v = lock.classify_candidate(near);
    BOOST_CHECK_EQUAL(static_cast<int>(v.cls),
                      static_cast<int>(CandidateClass::TargetAssociated));
    BOOST_CHECK_EQUAL(v.slot_index, plan.slot_index);
    BOOST_CHECK_EQUAL(v.offset_from_target, 20000);

    // Beyond the association window the verdict is still Unknown, not target.
    InterferenceCandidate far;
    far.start_sample = plan.predicted_origin + 40000;
    far.metric = 0.9;
    BOOST_CHECK_EQUAL(static_cast<int>(lock.classify_candidate(far).cls),
                      static_cast<int>(CandidateClass::Unknown));
}

// ===========================================================================
// 19. Off-grid acquire packet in VERIFY must not hijack slot 1 or bias t0
// ===========================================================================
BOOST_AUTO_TEST_CASE(verify_rejects_off_grid_acquire_observation)
{
    openuwb::hrp::rx::PeriodicLockTracker lock(make_config());
    // Seed slot 0 from acquisition.
    auto seed = good_obs(lock, 0, true_origin(0));
    seed.slot_index = std::numeric_limits<uint64_t>::max();
    seed.from_target_window = false;
    feed(lock, seed);
    BOOST_REQUIRE_EQUAL(static_cast<int>(lock.state()),
                        static_cast<int>(openuwb::hrp::rx::LockState::Verify));

    // In-flight 1 ms TX packet at +3 ms (0.6 * 5 ms) rounds to slot 1 via
    // slot_for(), but is 2 ms off the 5 ms prediction.  VERIFY must reject it
    // without polluting slot 1 or triggering reacquire.
    const int64_t three_ms_samples = static_cast<int64_t>(std::llround(3.0e-3 * kFs));
    auto rogue = good_obs(lock, 0, true_origin(0) + three_ms_samples);
    rogue.packet_id = 4;
    rogue.slot_index = std::numeric_limits<uint64_t>::max();
    rogue.from_target_window = false;
    feed(lock, rogue);
    BOOST_CHECK_EQUAL(static_cast<int>(lock.state()),
                      static_cast<int>(openuwb::hrp::rx::LockState::Verify));
    BOOST_CHECK_GT(lock.stats().residual_outliers, 0u);

    // Real target slot 1 and slot 2 complete VERIFY -> LOCKED cleanly.
    feed(lock, good_obs(lock, 1, true_origin(1)));
    feed(lock, good_obs(lock, 2, true_origin(2)));
    BOOST_REQUIRE_EQUAL(static_cast<int>(lock.state()),
                        static_cast<int>(openuwb::hrp::rx::LockState::Locked));
    BOOST_CHECK_LE(std::abs(std::llround(lock.t0_exact()) - true_origin(0)), 1);
    BOOST_CHECK_LE(std::abs(lock.predicted(3) - true_origin(3)), 1);
    BOOST_CHECK_EQUAL(lock.stats().duplicate_observations, 0u);
    BOOST_CHECK_EQUAL(lock.stats().reacquire_entries, 0u);
}

// ===========================================================================
// 20. Poisoned VERIFY seed must exit to REACQUIRE and recover cleanly
// ===========================================================================
BOOST_AUTO_TEST_CASE(verify_poisoned_seed_recovers_via_reacquire)
{
    openuwb::hrp::rx::PeriodicLockTracker lock(make_config());
    // Seed Verify with a false-SFD offset (+19400 samples > residual_limit_samples).
    auto poisoned = good_obs(lock, 0, true_origin(0) + 19400);
    poisoned.slot_index = std::numeric_limits<uint64_t>::max();
    poisoned.from_target_window = false;
    feed(lock, poisoned);
    BOOST_REQUIRE_EQUAL(static_cast<int>(lock.state()),
                        static_cast<int>(openuwb::hrp::rx::LockState::Verify));

    // Three consecutive real periodic packets look like outliers against the
    // poisoned seed and must force REACQUIRE instead of deadlocking in VERIFY.
    for (uint64_t k = 1; k <= 3; ++k) {
        auto obs = good_obs(lock, k, true_origin(k));
        obs.slot_index = std::numeric_limits<uint64_t>::max();
        obs.from_target_window = false;
        feed(lock, obs);
    }
    BOOST_REQUIRE_EQUAL(static_cast<int>(lock.state()),
                        static_cast<int>(openuwb::hrp::rx::LockState::Reacquire));
    BOOST_CHECK_EQUAL(lock.stats().reacquire_entries, 1u);
    BOOST_CHECK_EQUAL(lock.stats().residual_outliers, 3u);

    // Subsequent real packets re-seed and reach LOCKED cleanly.
    for (uint64_t k = 4; k <= 6; ++k) {
        auto obs = good_obs(lock, k, true_origin(k));
        obs.slot_index = std::numeric_limits<uint64_t>::max();
        obs.from_target_window = false;
        feed(lock, obs);
    }
    BOOST_REQUIRE_EQUAL(static_cast<int>(lock.state()),
                        static_cast<int>(openuwb::hrp::rx::LockState::Locked));
    // After re-seeding at true_origin(4) (slot 0 of the new generation),
    // true_origin(10) corresponds to slot 6.
    BOOST_CHECK_LE(std::abs(lock.predicted(6) - true_origin(10)), 2);
}

// ===========================================================================
// 19. Locked residual outliers are rejected without biasing the fit
// ===========================================================================
BOOST_AUTO_TEST_CASE(locked_residual_outlier_rejected_without_biasing_fit)
{
    openuwb::hrp::rx::PeriodicLockTracker lock(make_config());
    for (uint64_t k = 0; k < 8; ++k)
        feed(lock, good_obs(lock, k, true_origin(k)));
    BOOST_REQUIRE_EQUAL(static_cast<int>(lock.state()),
                        static_cast<int>(openuwb::hrp::rx::LockState::Locked));

    const int64_t pred_before_8 = lock.predicted(8);
    const int64_t pred_before_9 = lock.predicted(9);
    const int64_t pred_before_10 = lock.predicted(10);

    // 1st and 2nd outliers (< residual_outlier_count = 3): must be rejected
    // without entering Reacquire and without pulling the predicted grid.
    feed(lock, good_obs(lock, 8, true_origin(8) + 20000));
    BOOST_CHECK_EQUAL(static_cast<int>(lock.state()),
                      static_cast<int>(openuwb::hrp::rx::LockState::Locked));
    BOOST_CHECK_EQUAL(lock.stats().residual_outliers, 1u);
    BOOST_CHECK_EQUAL(lock.predicted(9), pred_before_9);

    feed(lock, good_obs(lock, 9, true_origin(9) + 20000));
    BOOST_CHECK_EQUAL(static_cast<int>(lock.state()),
                      static_cast<int>(openuwb::hrp::rx::LockState::Locked));
    BOOST_CHECK_EQUAL(lock.stats().residual_outliers, 2u);
    BOOST_CHECK_EQUAL(lock.predicted(10), pred_before_10);
    BOOST_CHECK_EQUAL(lock.predicted(8), pred_before_8);

    // A valid on-grid observation resets the consecutive outlier counter.
    feed(lock, good_obs(lock, 10, true_origin(10)));
    BOOST_CHECK_EQUAL(static_cast<int>(lock.state()),
                      static_cast<int>(openuwb::hrp::rx::LockState::Locked));

    // Subsequent 2 outliers still stay Locked; the 3rd triggers Reacquire.
    feed(lock, good_obs(lock, 11, true_origin(11) + 20000));
    feed(lock, good_obs(lock, 12, true_origin(12) + 20000));
    BOOST_CHECK_EQUAL(static_cast<int>(lock.state()),
                      static_cast<int>(openuwb::hrp::rx::LockState::Locked));
    BOOST_CHECK_EQUAL(lock.stats().residual_outliers, 4u);

    feed(lock, good_obs(lock, 13, true_origin(13) + 20000));
    BOOST_CHECK_EQUAL(static_cast<int>(lock.state()),
                      static_cast<int>(openuwb::hrp::rx::LockState::Reacquire));
    BOOST_CHECK_EQUAL(lock.stats().residual_outliers, 5u);
}

BOOST_AUTO_TEST_SUITE_END()
