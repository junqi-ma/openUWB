// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <openuwb/phy/hrp/rx/periodic_lock_tracker.h>

#include <cstddef>
#include <deque>
#include <mutex>

namespace openuwb {
namespace runtime {
namespace rx {

/**
 * Bounded mutex-guarded feedback queue bridging worker decode threads and the
 * single-threaded hrp::rx::PeriodicLockTracker scheduler state machine.
 */
class LockFeedbackQueue {
public:
    explicit LockFeedbackQueue(size_t capacity = 256)
        : capacity_(capacity > 0 ? capacity : 1)
    {
    }

    /** Worker-thread safe: enqueue one observation. Returns false when full. */
    bool push(const openuwb::hrp::rx::LockObservation& obs)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.size() >= capacity_) {
            ++dropped_;
            return false;
        }
        queue_.push_back(obs);
        return true;
    }

    /** Scheduler thread: drain and apply all queued observations in order. */
    size_t drain(openuwb::hrp::rx::PeriodicLockTracker& tracker)
    {
        std::deque<openuwb::hrp::rx::LockObservation> local;
        size_t dropped = 0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            local.swap(queue_);
            dropped = dropped_;
            dropped_ = 0;
        }
        for (size_t i = 0; i < dropped; ++i)
            tracker.note_feedback_dropped();
        size_t applied = 0;
        for (const auto& obs : local) {
            if (tracker.apply_observation(obs))
                ++applied;
        }
        return applied;
    }

private:
    size_t capacity_;
    std::mutex mutex_;
    std::deque<openuwb::hrp::rx::LockObservation> queue_;
    size_t dropped_ = 0;
};

} // namespace rx
} // namespace runtime
} // namespace openuwb
