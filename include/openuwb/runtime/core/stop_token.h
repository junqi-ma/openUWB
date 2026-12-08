/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Unified stop contract for the runtime layer.
 *
 * Engines poll a StopToken instead of owning bespoke signal flags or 20 ms
 * watcher threads.  A token can observe either an external async-signal-safe
 * `volatile std::sig_atomic_t` flag, an atomic bool set by another thread, or
 * both.
 */

#pragma once

#include <openuwb/support/api.h>

#include <atomic>
#include <csignal>

namespace openuwb {
namespace runtime {

/// Lightweight, thread-safe stop observation token (external
/// async-signal-safe flag + internal atomic flag).
class UWB_API StopToken {
public:
    StopToken() noexcept = default;
    explicit StopToken(const volatile std::sig_atomic_t* sig_flag) noexcept
        : sig_flag_(sig_flag) {}
    explicit StopToken(const std::atomic<bool>* atomic_flag) noexcept
        : atomic_flag_(atomic_flag) {}
    StopToken(const volatile std::sig_atomic_t* sig_flag,
              const std::atomic<bool>* atomic_flag) noexcept
        : sig_flag_(sig_flag), atomic_flag_(atomic_flag) {}

    bool stop_requested() const noexcept
    {
        if (sig_flag_ != nullptr && *sig_flag_ != 0)
            return true;
        if (atomic_flag_ != nullptr &&
            atomic_flag_->load(std::memory_order_acquire))
            return true;
        return false;
    }

private:
    const volatile std::sig_atomic_t* sig_flag_ = nullptr;
    const std::atomic<bool>* atomic_flag_ = nullptr;
};

/// Process-level SIGINT/SIGTERM RAII guard: the handler only writes a single
/// `volatile std::sig_atomic_t`, so it is strictly async-signal-safe, and the
/// destructor restores the previous signal handlers.
class UWB_API SignalStopGuard {
public:
    SignalStopGuard() noexcept;
    ~SignalStopGuard() noexcept;

    SignalStopGuard(const SignalStopGuard&) = delete;
    SignalStopGuard& operator=(const SignalStopGuard&) = delete;

    StopToken token() const noexcept;
    bool triggered() const noexcept;
    void reset() noexcept;

private:
    static void handle_signal(int sig) noexcept;
    using SignalHandler = void (*)(int);
    SignalHandler prev_sigint_ = nullptr;
    SignalHandler prev_sigterm_ = nullptr;
};

} // namespace runtime
} // namespace openuwb
