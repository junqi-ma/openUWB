/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Condition variable with a pthread-backed implementation on Linux/macOS.
 *
 * Why not std::condition_variable directly: libstdc++ implements it with
 * an internal futex queue, which ThreadSanitizer cannot intercept.  The
 * unlock/relock hidden inside a futex wait is then invisible to TSan's
 * lock tracking, producing false "double lock" reports and lost
 * happens-before edges on exactly the runtime ready-barrier / slot-pool
 * paths the TSan gate covers (Stage C3a investigation, GCC 11 libtsan +
 * glibc 2.35).  pthread_cond_* waits are intercepted, so lock ownership
 * stays fully modeled.  Other platforms fall back to std::condition_variable.
 *
 * API-compatible subset used by runtime/radio synchronization sites:
 * notify_one/notify_all, wait(lock[, pred]), wait_for(lock, dur[, pred]).
 * Spurious wakeups remain possible, exactly as with std::condition_variable.
 */

#pragma once

#include <chrono>
#include <condition_variable>
#include <mutex>

#if defined(__linux__) || defined(__APPLE__)
#include <pthread.h>
#include <time.h>

#include <cerrno>
#include <cstdint>
#endif

namespace openuwb {
namespace support {

class ConditionVariable {
public:
    ConditionVariable()
    {
#if defined(__linux__)
        pthread_condattr_t attr;
        pthread_condattr_init(&attr);
        pthread_condattr_setclock(&attr, CLOCK_MONOTONIC);
        pthread_cond_init(&cv_, &attr);
        pthread_condattr_destroy(&attr);
#elif defined(__APPLE__)
        // macOS has no pthread_condattr_setclock; the default realtime
        // clock is used and deadlines are expressed against it below.
        pthread_cond_init(&cv_, nullptr);
#endif
    }

    ~ConditionVariable()
    {
#if defined(__linux__) || defined(__APPLE__)
        pthread_cond_destroy(&cv_);
#endif
    }

    ConditionVariable(const ConditionVariable&) = delete;
    ConditionVariable& operator=(const ConditionVariable&) = delete;

    void notify_one()
    {
#if defined(__linux__) || defined(__APPLE__)
        pthread_cond_signal(&cv_);
#else
        cv_.notify_one();
#endif
    }

    void notify_all()
    {
#if defined(__linux__) || defined(__APPLE__)
        pthread_cond_broadcast(&cv_);
#else
        cv_.notify_all();
#endif
    }

    template <typename M>
    void wait(std::unique_lock<M>& lock)
    {
#if defined(__linux__) || defined(__APPLE__)
        pthread_cond_wait(&cv_, lock.mutex()->native_handle());
#else
        cv_.wait(lock);
#endif
    }

    template <typename M, typename Pred>
    void wait(std::unique_lock<M>& lock, Pred pred)
    {
        while (!pred())
            wait(lock);
    }

    template <typename M, typename Rep, typename Period>
    std::cv_status wait_for(std::unique_lock<M>& lock,
                            const std::chrono::duration<Rep, Period>& rel_time)
    {
#if defined(__linux__) || defined(__APPLE__)
        const struct timespec deadline = make_deadline(rel_time);
        const int rc = pthread_cond_timedwait(
            &cv_, lock.mutex()->native_handle(), &deadline);
        return rc == ETIMEDOUT ? std::cv_status::timeout
                               : std::cv_status::no_timeout;
#else
        return cv_.wait_for(lock, rel_time);
#endif
    }

    template <typename M, typename Rep, typename Period, typename Pred>
    bool wait_for(std::unique_lock<M>& lock,
                  const std::chrono::duration<Rep, Period>& rel_time,
                  Pred pred)
    {
#if defined(__linux__) || defined(__APPLE__)
        const struct timespec deadline = make_deadline(rel_time);
        while (!pred()) {
            const int rc = pthread_cond_timedwait(
                &cv_, lock.mutex()->native_handle(), &deadline);
            if (rc == ETIMEDOUT)
                return pred();
        }
        return true;
#else
        return cv_.wait_for(lock, rel_time, std::move(pred));
#endif
    }

private:
#if defined(__linux__) || defined(__APPLE__)
    template <typename Rep, typename Period>
    static struct timespec make_deadline(
        const std::chrono::duration<Rep, Period>& rel_time)
    {
        struct timespec ts {};
#if defined(__linux__)
        clock_gettime(CLOCK_MONOTONIC, &ts);
#else
        clock_gettime(CLOCK_REALTIME, &ts);
#endif
        int64_t ns = static_cast<int64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(rel_time)
                .count());
        if (ns < 0)
            ns = 0;
        ts.tv_sec += static_cast<time_t>(ns / 1000000000LL);
        ts.tv_nsec += static_cast<long>(ns % 1000000000LL);
        if (ts.tv_nsec >= 1000000000L) {
            ts.tv_nsec -= 1000000000L;
            ++ts.tv_sec;
        }
        return ts;
    }

    pthread_cond_t cv_;
#else
    std::condition_variable cv_;
#endif
};

} // namespace support
} // namespace openuwb
