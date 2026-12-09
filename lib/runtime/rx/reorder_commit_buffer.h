/* -*- c++ -*-
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * In-order commit (reorder) buffer extracted from ScheduledRxEngine
 * (Stage C3b), plus the per-window IQ dump writer used by its DSP workers.
 *
 * The buffer owns the reorder queue, single-publisher election, buffered
 * counting and the backpressure condition variable.  Lock discipline is
 * explicit: the `*_locked` primitives require the caller to hold
 * `mutex()` (the engine wraps them in its timed ScopedLockWait so lock-wait
 * diagnostics keep their meaning), while `reset()` locks internally.
 * Emission (CIR sink / result callback / retention) stays engine-side via
 * the extracted contiguous prefix batches.
 *
 * `pending_` is indexed relative to `next_commit_id_`, so index 0 is always
 * the next window_id to emit.  Private to lib/runtime/rx (not installed);
 * the engine holds it through a unique_ptr to keep this header out of the
 * public scheduled_rx_engine.h surface.
 */

#pragma once

#include <openuwb/support/condition_variable.h>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace openuwb {
namespace runtime { namespace rx {

template <typename ResultT>
class ReorderCommitBuffer {
public:
    std::mutex& mutex() { return mutex_; }
    support::ConditionVariable& condition() { return cv_; }
    void notify_all() { cv_.notify_all(); }

    // Restart safety: empty queue anchored at window 0 (locks internally).
    void reset()
    {
        std::lock_guard<std::mutex> lk(mutex_);
        next_commit_id_ = 0;
        buffered_count_ = 0;
        publish_in_progress_ = false;
        pending_.clear();
    }

    // Insert `stored` at its window_id slot.  Precondition: mutex() held.
    // Returns false for a duplicate/late window (already committed);
    // otherwise reports the out-of-order span and buffered count (also
    // under the same lock hold, for diagnostics peaks).
    bool insert_locked(std::unique_ptr<ResultT>&& stored, uint64_t window_id,
                       uint64_t& rel_out, size_t& buffered_out)
    {
        if (window_id < next_commit_id_) {
            return false;
        }
        const size_t rel =
            static_cast<size_t>(window_id - next_commit_id_);
        if (pending_.size() <= rel) {
            pending_.resize(rel + 1);
        }
        if (!pending_[rel]) {
            ++buffered_count_;
        }
        pending_[rel] = std::move(stored);
        rel_out = static_cast<uint64_t>(rel);
        buffered_out = buffered_count_;
        return true;
    }

    bool publish_in_progress_locked() const
    {
        return publish_in_progress_;
    }
    void set_publish_in_progress_locked(bool value)
    {
        publish_in_progress_ = value;
    }

    // Move the contiguous in-order prefix into `batch` (cleared by caller
    // reuse pattern: this appends).  Precondition: mutex() held.
    // Returns the number of results flushed (0 when the head is missing).
    size_t take_prefix_locked(
        std::vector<std::unique_ptr<ResultT>>& batch)
    {
        size_t flushed = 0;
        while (flushed < pending_.size() && pending_[flushed]) {
            batch.push_back(std::move(pending_[flushed]));
            ++flushed;
        }
        if (flushed > 0) {
            pending_.erase(
                pending_.begin(),
                pending_.begin() + static_cast<ptrdiff_t>(flushed));
            next_commit_id_ += flushed;
            buffered_count_ = (buffered_count_ >= flushed)
                ? (buffered_count_ - flushed)
                : 0;
        }
        return flushed;
    }

    // Post-join drain: move every still-buffered result (holes skipped,
    // ascending order) into `batch` and reset the queue state.
    // Precondition: mutex() held.
    void flush_remaining_locked(
        std::vector<std::unique_ptr<ResultT>>& batch)
    {
        size_t advanced = 0;
        for (size_t i = 0; i < pending_.size(); ++i) {
            if (!pending_[i]) {
                continue;
            }
            batch.push_back(std::move(pending_[i]));
            advanced = i + 1;
        }
        if (advanced > 0) {
            pending_.erase(
                pending_.begin(),
                pending_.begin() + static_cast<ptrdiff_t>(advanced));
            next_commit_id_ += advanced;
        }
        pending_.clear();
        buffered_count_ = 0;
        publish_in_progress_ = false;
    }

    size_t buffered_count_locked() const { return buffered_count_; }
    uint64_t next_commit_id_locked() const { return next_commit_id_; }

private:
    mutable std::mutex mutex_;
    support::ConditionVariable cv_;
    std::vector<std::unique_ptr<ResultT>> pending_;
    uint64_t next_commit_id_ = 0;
    size_t buffered_count_ = 0;
    bool publish_in_progress_ = false;
};

// Per-window CF32 IQ dump: writes `dir/win_<id>_<tag>.cf32` ("dump" tag
// when empty).  Logs and returns false on open/write/close failure.
bool write_window_iq_dump(const std::string& dir, const std::string& tag,
                          uint64_t window_id,
                          const std::complex<float>* data, size_t n);

} // namespace rx
} // namespace runtime
} // namespace openuwb
