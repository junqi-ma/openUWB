/* -*- c++ -*-
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Window submission tracker for ContinuousRxEngine (Stage C3b extraction):
 * acquire-candidate deferral/association, continuous-target and timed
 * window submission, EOF flush and cursor sync.  Moved verbatim from
 * continuous_rx_engine.cc's anonymous namespace; the engine keeps the
 * blind-search frontend, ScanGate/lock closure and reporting.
 *
 * Private to lib/runtime/rx (not installed).
 */

#pragma once

#include <openuwb/runtime/rx/continuous_rx_engine.h>
#include <openuwb/runtime/rx/rx_worker_pool.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <iomanip>
#include <limits>
#include <sstream>
#include <utility>
#include <vector>

namespace openuwb {
namespace runtime { namespace rx {

struct PendingSubmit : PacketRequest {
    size_t count = 0;
    double metric = 0.0;
    bool is_candidate = false;
};


struct WindowSubmissionTracker {
    struct AssocPending {
        uint64_t slot;
        int64_t start;
        double metric;
    };
    struct TimedPending : PacketRequest {
        size_t count = 0;
    };

    WindowSubmissionTracker(const ContinuousRxConfig& cfg,
                            ContinuousRxEventSink& sink,
                            ContinuousRxStats& stats,
                            hrp::rx::PeriodicLockTracker& lock,
                            PacketWorkerPool& workers,
                            std::function<bool()> stop)
        : cfg_(cfg), sink_(sink), stats_(stats), lock_(lock), workers_(workers),
          stop_(std::move(stop)), tracked_gen_(lock.generation()),
          pending_guard_(cfg.pre_guard)
    {
    }

    void set_wait_drain(std::function<void()> fn)
    {
        wait_drain_ = std::move(fn);
    }

    uint64_t next_job_id() const { return next_job_id_; }
    uint64_t min_next_slot() const { return min_next_slot_; }

    // ---- acquire path -----------------------------------------------------
    bool has_pending_acquire() const
    {
        return pending_seed_ >= 0 || !pending_.empty();
    }

    int64_t tone_skip_budget(int64_t end, size_t block) const
    {
        int64_t protect = std::numeric_limits<int64_t>::max();
        hrp::rx::TargetSlotPlan plan;
        if (lock_.next_plan(end, plan))
            protect = std::min(protect, plan.window_start);
        if (have_pending_plan_)
            protect = std::min(protect, pending_plan_.window_start);
        if (protect == std::numeric_limits<int64_t>::max())
            return 0;
        const int64_t safe_start = protect - static_cast<int64_t>(block);
        return safe_start > end ? safe_start - end : 0;
    }

    void flush_pending_on_gap()
    {
        if (pending_seed_ >= 0) {
            sink_.result(pending_id_, pending_seed_, "INVALID_GAP", nullptr, 0,
                         false, nullptr,
                         "path=acquire guard=" + std::to_string(pending_guard_));
            ++stats_.cand_invalid_gap;
        }
        pending_seed_ = -1;
        for (const auto& ps : pending_) {
            sink_.result(ps.id, ps.seed, "INVALID_GAP", nullptr, 0, false,
                         nullptr, format_request_tag(ps));
            ++stats_.cand_invalid_gap;
        }
        pending_.clear();
        have_pending_plan_ = false;
    }

    void handle_autocorr_seed(int64_t seed, double metric, int64_t valid_begin,
                              size_t cur_pre_guard)
    {
        ++stats_.acq_seeds;
        const std::string acq_tag =
            "path=acquire guard=" + std::to_string(cur_pre_guard);
        if (lock_.scheduled()) {
            if (!cfg_.acquisition.interference_enabled) {
                ++stats_.unknown;
                ++stats_.autocorr_ignored;
                return;
            }
            ++id_;
            if (seed - int64_t(cur_pre_guard) < valid_begin) {
                sink_.result(id_, seed, "INCOMPLETE_WINDOW", nullptr, 0, false,
                             nullptr, acq_tag);
                ++stats_.cand_incomplete;
                return;
            }
            PendingSubmit ps;
            ps.id = id_;
            ps.seed = seed;
            ps.window_start = seed - int64_t(cur_pre_guard);
            ps.count = cfg_.acquire_window_samples;
            ps.predicted_rel_work =
                std::llround(cur_pre_guard * 65.0 / 48);
            ps.guard = cur_pre_guard;
            ps.generation = lock_.generation();
            ps.metric = metric;
            ps.is_candidate = true;
            if (pending_.size() >= 8) {
                sink_.result(ps.id, ps.seed, "DROPPED_QUEUE", nullptr, 0, false,
                             nullptr, format_request_tag(ps));
                ++stats_.cand_dropped_queue;
            } else {
                pending_.push_back(ps);
                ++stats_.unknown;
            }
            return;
        }

        if (cfg_.clamp_seed_window_to_valid_begin) {
            if (pending_seed_ >= 0)
                return;
            const int64_t ws =
                std::max<int64_t>(valid_begin, seed - int64_t(cur_pre_guard));
            ++id_;
            pending_seed_ = seed;
            pending_id_ = id_;
            pending_window_start_ = ws;
            pending_guard_ = size_t(seed - ws);
            return;
        }

        if (pending_seed_ >= 0) {
            ++id_;
            sink_.result(id_, seed, "OVERLAPPING_CANDIDATE", nullptr, 0, false,
                         nullptr,
                         "path=acquire guard=" + std::to_string(cur_pre_guard));
            ++stats_.cand_overlapping;
        } else if (seed - int64_t(cur_pre_guard) < valid_begin) {
            ++id_;
            sink_.result(id_, seed, "INCOMPLETE_WINDOW", nullptr, 0, false,
                         nullptr, acq_tag);
            ++stats_.cand_incomplete;
        } else {
            ++id_;
            pending_seed_ = seed;
            pending_id_ = id_;
            pending_window_start_ = seed - int64_t(cur_pre_guard);
            pending_guard_ = cur_pre_guard;
        }
    }

    bool submit_ready_acquire_window(
        int64_t end, int64_t valid_begin,
        const MirroredSc16Ring& ring)
    {
        if (pending_seed_ < 0 ||
            end < pending_seed_ - int64_t(pending_guard_) +
                      int64_t(cfg_.acquire_window_samples)) {
            return false;
        }
        const int64_t ws = pending_window_start_;
        PacketRequest req;
        req.id = pending_id_;
        req.seed = pending_seed_;
        req.window_start = ws;
        req.predicted_rel_work = std::llround(
            (static_cast<double>(pending_seed_ - ws) * 65.0 +
             cfg_.predicted_work_group_delay) / 48.0);
        req.guard = pending_guard_;
        req.slot_index = std::numeric_limits<uint64_t>::max();
        req.generation = lock_.generation();
        req.target_slot = false;
        req.feeds_lock = true;
        bool submitted = false;
        if (ws < valid_begin) {
            sink_.result(req.id, req.seed, "HISTORY_OVERRUN", nullptr, 0,
                         false, nullptr, format_request_tag(req));
            ++stats_.cand_overrun;
        } else {
            ++stats_.submit_attempts;
            ++stats_.cand_submit_attempts;
            if (!submit_job(req, cfg_.acquire_window_samples, ring, end)) {
                sink_.result(req.id, req.seed, "DROPPED_QUEUE", nullptr, 0,
                             false, nullptr, format_request_tag(req));
                ++stats_.dropped_queue;
                ++stats_.cand_dropped_queue;
            } else {
                ++stats_.admitted;
                ++stats_.cand_admitted;
                submitted = true;
            }
        }
        pending_seed_ = -1;
        return submitted;
    }

    void submit_ready_deferred_candidates(
        int64_t end, int64_t valid_begin,
        const MirroredSc16Ring& ring)
    {
        if (pending_.empty())
            return;
        std::deque<PendingSubmit> still;
        for (const auto& ps : pending_) {
            if (ps.window_start < valid_begin) {
                sink_.result(ps.id, ps.seed, "HISTORY_OVERRUN", nullptr, 0,
                             false, nullptr, format_request_tag(ps));
                ++stats_.cand_overrun;
                continue;
            }
            if (ps.window_start + int64_t(ps.count) > end) {
                still.push_back(ps);
                continue;
            }
            if (ps.is_candidate) {
                hrp::rx::InterferenceCandidate c;
                c.start_sample = ps.seed;
                c.metric = ps.metric;
                const auto v = lock_.classify_candidate(c);
                if (v.cls == hrp::rx::CandidateClass::TargetAssociated) {
                    ++stats_.dedup;
                    if (assoc_.size() < 256)
                        assoc_.push_back({v.slot_index, ps.seed, ps.metric});
                    continue;
                }
            }
            ++stats_.submit_attempts;
            ++stats_.cand_submit_attempts;
            if (!submit_job(ps, ps.count, ring, end)) {
                sink_.result(ps.id, ps.seed, "DROPPED_QUEUE", nullptr, 0, false,
                             nullptr, format_request_tag(ps));
                ++stats_.dropped_queue;
                ++stats_.cand_dropped_queue;
            } else {
                ++stats_.admitted;
                ++stats_.cand_admitted;
            }
        }
        pending_.swap(still);
    }

    // ---- target paths -----------------------------------------------------
    void submit_continuous_target_windows(
        int64_t end, int64_t valid_begin,
        const MirroredSc16Ring& ring)
    {
        if (cfg_.explicit_slot_cursor) {
            submit_explicit_target_windows(end, valid_begin, ring);
            return;
        }
        if (have_pending_plan_ &&
            pending_plan_.generation != lock_.generation()) {
            have_pending_plan_ = false;
        }
        if (!have_pending_plan_) {
            have_pending_plan_ = lock_.next_plan(end, pending_plan_);
            if (have_pending_plan_)
                pending_slot_ = pending_plan_.slot_index;
        }
        while (have_pending_plan_) {
            hrp::rx::TargetSlotPlan plan = lock_.plan_for_slot(pending_slot_);
            if (plan.window_end > end)
                break;
            have_pending_plan_ = false;
            const size_t count = size_t(plan.window_end - plan.window_start);
            PacketRequest req;
            req.id = ++id_;
            req.seed = plan.predicted_origin;
            req.window_start = plan.window_start;
            req.predicted_rel_work = std::llround(
                (static_cast<double>(plan.predicted_origin - plan.window_start) *
                     65.0 +
                 cfg_.predicted_work_group_delay) / 48.0);
            req.guard = plan.pre_guard;
            req.slot_index = plan.slot_index;
            req.generation = plan.generation;
            req.target_slot = true;
            req.feeds_lock = true;
            if (plan.window_start < valid_begin) {
                sink_.result(req.id, req.seed, "HISTORY_OVERRUN", nullptr, 0,
                             false, nullptr, format_request_tag(req));
                lock_.abandon_slot(plan.slot_index);
                ++stats_.target_expired;
            } else {
                ++stats_.submit_attempts;
                if (!submit_job(req, count, ring, end)) {
                    sink_.result(req.id, req.seed, "DROPPED_QUEUE", nullptr, 0,
                                 false, nullptr, format_request_tag(req));
                    lock_.note_slot_outcome(
                        plan.slot_index, hrp::rx::TargetSlotOutcome::DroppedQueue);
                    ++stats_.target_dropped;
                    ++stats_.dropped_queue;
                } else {
                    lock_.commit_plan(plan);
                    ++stats_.target_slots;
                    ++stats_.admitted;
                }
            }
            have_pending_plan_ = lock_.next_plan(end, pending_plan_);
            if (have_pending_plan_)
                pending_slot_ = pending_plan_.slot_index;
        }
    }

    void submit_explicit_target_windows(
        int64_t end, int64_t valid_begin,
        const MirroredSc16Ring& ring)
    {
        while (lock_.scheduled() &&
               (cfg_.max_windows == 0 ||
                stats_.windows_submitted < cfg_.max_windows)) {
            hrp::rx::TargetSlotPlan plan = lock_.plan_for_slot(min_next_slot_);
            if (plan.window_end > end)
                break;
            if (plan.window_start < valid_begin) {
                lock_.abandon_slot(plan.slot_index);
                ++stats_.target_expired;
                min_next_slot_ = plan.slot_index + 1;
                continue;
            }
            const size_t count = size_t(plan.window_end - plan.window_start);
            PacketRequest req;
            req.seed = plan.predicted_origin;
            req.window_start = plan.window_start;
            req.predicted_rel_work = std::llround(
                (static_cast<double>(plan.predicted_origin - plan.window_start) *
                     65.0 +
                 cfg_.predicted_work_group_delay) / 48.0);
            req.guard = plan.pre_guard;
            req.slot_index = plan.slot_index;
            req.generation = plan.generation;
            req.target_slot = true;
            req.feeds_lock = true;
            if (submit_job(req, count, ring, end)) {
                lock_.commit_plan(plan);
                ++stats_.target_slots;
                min_next_slot_ = plan.slot_index + 1;
                if (cfg_.sync_lock_on_unpaced_replay && !lock_.locked() &&
                    wait_drain_)
                    wait_drain_();
            } else {
                lock_.note_slot_outcome(plan.slot_index,
                                        hrp::rx::TargetSlotOutcome::DroppedQueue);
                ++stats_.target_dropped;
                ++stats_.dropped_queue;
                min_next_slot_ = plan.slot_index + 1;
                if (cfg_.break_on_target_drop)
                    break;
            }
        }
    }

    void submit_timed_windows(
        int64_t end, int64_t valid_begin,
        const MirroredSc16Ring& ring)
    {
        while (!timed_pending_.empty()) {
            const TimedPending tp = timed_pending_.front();
            if (tp.window_start + int64_t(tp.count) > end)
                break;
            timed_pending_.pop_front();
            if (tp.window_start < valid_begin) {
                sink_.result(tp.id, tp.seed, "HISTORY_OVERRUN", nullptr, 0,
                             false, nullptr, format_request_tag(tp));
                if (tp.target_slot)
                    lock_.abandon_slot(tp.slot_index);
                continue;
            }
            ++stats_.submit_attempts;
            if (!submit_job(tp, tp.count, ring, end)) {
                sink_.result(tp.id, tp.seed, "DROPPED_QUEUE", nullptr, 0, false,
                             nullptr, format_request_tag(tp));
                ++stats_.dropped_queue;
                if (tp.target_slot) {
                    lock_.note_slot_outcome(
                        tp.slot_index, hrp::rx::TargetSlotOutcome::DroppedQueue);
                    ++stats_.target_dropped;
                }
            } else {
                ++stats_.admitted;
            }
        }
    }

    void resolve_deferred_associations()
    {
        if (assoc_.empty())
            return;
        std::vector<AssocPending> still;
        for (const auto& a : assoc_) {
            if (!lock_.slot_terminal(a.slot)) {
                still.push_back(a);
                continue;
            }
            if (lock_.slot_succeeded(a.slot)) {
                ++stats_.dedup_confirmed;
            } else {
                ++stats_.dedup_ambiguous;
                std::ostringstream s;
                s << std::fixed << std::setprecision(3)
                  << "INTERFERENCE_AMBIGUOUS slot=" << a.slot
                  << " start=" << a.start << " metric=" << a.metric
                  << " reason=target_slot_failed";
                sink_.info(s.str());
            }
        }
        assoc_.swap(still);
    }

    void flush_pending_at_eof()
    {
        if (pending_seed_ >= 0) {
            sink_.result(pending_id_, pending_seed_, "INCOMPLETE_WINDOW",
                         nullptr, 0, false, nullptr,
                         "path=acquire guard=" +
                             std::to_string(pending_guard_));
            pending_seed_ = -1;
        }
        for (const auto& ps : pending_)
            sink_.result(ps.id, ps.seed, "INCOMPLETE_WINDOW", nullptr, 0, false,
                         nullptr, format_request_tag(ps));
        pending_.clear();
        for (const auto& tp : timed_pending_) {
            sink_.result(tp.id, tp.seed, "INCOMPLETE_WINDOW", nullptr, 0, false,
                         nullptr, format_request_tag(tp));
            if (tp.target_slot)
                lock_.abandon_slot(tp.slot_index);
        }
        timed_pending_.clear();
    }

    // Submit a trailing partial window at EOF when it still covers the whole
    // preamble.  Used by the bistatic radar replay path.
    void eof_flush_partial(int64_t end, int64_t valid_begin,
                           const MirroredSc16Ring& ring)
    {
        const int64_t min_preamble = cfg_.min_preamble_native;

        if (pending_seed_ >= 0 && pending_window_start_ >= valid_begin &&
            end - pending_window_start_ >=
                int64_t(pending_guard_) + min_preamble) {
            const size_t avail = size_t(std::min<int64_t>(
                cfg_.acquire_window_samples, end - pending_window_start_));
            PacketRequest req;
            req.id = pending_id_;
            req.seed = pending_seed_;
            req.window_start = pending_window_start_;
            req.predicted_rel_work = std::llround(
                (static_cast<double>(pending_seed_ - pending_window_start_) *
                     65.0 +
                 cfg_.predicted_work_group_delay) / 48.0);
            req.guard = pending_guard_;
            req.slot_index = std::numeric_limits<uint64_t>::max();
            req.generation = lock_.generation();
            req.target_slot = false;
            req.feeds_lock = true;
            ++stats_.submit_attempts;
            if (submit_job(req, avail, ring, end)) {
                ++stats_.admitted;
                ++stats_.cand_admitted;
            }
            pending_seed_ = -1;
            if (wait_drain_)
                wait_drain_();
        }

        if (lock_.scheduled() &&
            (cfg_.max_windows == 0 ||
             stats_.windows_submitted < cfg_.max_windows)) {
            hrp::rx::TargetSlotPlan plan = lock_.plan_for_slot(min_next_slot_);
            if (plan.window_start >= valid_begin &&
                end - plan.window_start >=
                    int64_t(plan.pre_guard) + min_preamble) {
                const size_t avail = size_t(std::min<int64_t>(
                    plan.window_end - plan.window_start,
                    end - plan.window_start));
                PacketRequest req;
                req.seed = plan.predicted_origin;
                req.window_start = plan.window_start;
                req.predicted_rel_work = std::llround(
                    (static_cast<double>(plan.predicted_origin -
                                         plan.window_start) *
                         65.0 +
                     cfg_.predicted_work_group_delay) / 48.0);
                req.guard = plan.pre_guard;
                req.slot_index = plan.slot_index;
                req.generation = plan.generation;
                req.target_slot = true;
                req.feeds_lock = true;
                if (submit_job(req, avail, ring, end)) {
                    lock_.commit_plan(plan);
                    ++stats_.target_slots;
                    ++min_next_slot_;
                }
            }
        }
    }

    // ---- lock-step helpers (bistatic unpaced replay) ----------------------
    void sync_cursor_after_drain()
    {
        if (lock_.generation() != tracked_gen_) {
            tracked_gen_ = lock_.generation();
            min_next_slot_ = (lock_.state() == hrp::rx::LockState::Verify) ? 1 : 0;
        } else if (lock_.state() == hrp::rx::LockState::Verify &&
                   min_next_slot_ == 0) {
            min_next_slot_ = 1;
        }
    }

    void reset_cursor()
    {
        tracked_gen_ = lock_.generation();
        min_next_slot_ = 0;
    }

    uint64_t min_next_slot() { return min_next_slot_; }
    void advance_min_next_slot() { ++min_next_slot_; }

    // ---- timed queue support ---------------------------------------------
    std::deque<TimedPending>& timed_pending() { return timed_pending_; }

    uint64_t next_report_id() { return ++id_; }

    bool submit_job(const PacketRequest& req, size_t count,
                    const MirroredSc16Ring& ring, int64_t end)
    {
        if (cfg_.max_windows > 0 &&
            stats_.windows_submitted >= cfg_.max_windows)
            return false;
        if (!ring.retains_window(req.window_start,
                                 std::min(count, cfg_.window_capacity), end))
            return false;
        PacketRequest job = req;
        if (cfg_.assign_job_id_on_admit)
            job.id = next_job_id_ + 1;
        bool ok = false;
        if (cfg_.sync_lock_on_unpaced_replay) {
            while (!stop_() &&
                   !(ok = workers_.submit_zero_copy(job, count, ring, end))) {
                workers_.wait_for_free_slot(std::chrono::milliseconds(5));
            }
            if (!ok)
                return false;
        } else {
            ok = workers_.submit_zero_copy(job, count, ring, end);
        }
        if (ok) {
            if (cfg_.assign_job_id_on_admit)
                ++next_job_id_;
            ++stats_.windows_submitted;
        }
        return ok;
    }

    const ContinuousRxConfig& cfg_;
    ContinuousRxEventSink& sink_;
    ContinuousRxStats& stats_;
    hrp::rx::PeriodicLockTracker& lock_;
    PacketWorkerPool& workers_;
    std::function<bool()> stop_;
    std::function<void()> wait_drain_;

    uint64_t id_ = 0;
    uint64_t next_job_id_ = 0;
    uint64_t min_next_slot_ = 0;
    uint64_t tracked_gen_ = 0;

    int64_t pending_seed_ = -1;
    uint64_t pending_id_ = 0;
    int64_t pending_window_start_ = 0;
    size_t pending_guard_ = 0;
    std::deque<PendingSubmit> pending_;
    hrp::rx::TargetSlotPlan pending_plan_{};
    bool have_pending_plan_ = false;
    uint64_t pending_slot_ = 0;
    std::vector<AssocPending> assoc_;
    std::deque<TimedPending> timed_pending_;
};

} // namespace rx
} // namespace runtime
} // namespace openuwb
