/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <openuwb/runtime/core/stop_token.h>

namespace openuwb {
namespace runtime {

namespace {

// The signal handler may touch nothing but this flag.  `sig_atomic_t` is the
// only type guaranteed safe to read/write from an async signal handler.
volatile std::sig_atomic_t g_signal_stop = 0;

} // namespace

void SignalStopGuard::handle_signal(int) noexcept
{
    g_signal_stop = 1;
}

SignalStopGuard::SignalStopGuard() noexcept
{
    g_signal_stop = 0;
    prev_sigint_ = std::signal(SIGINT, &SignalStopGuard::handle_signal);
    prev_sigterm_ = std::signal(SIGTERM, &SignalStopGuard::handle_signal);
}

SignalStopGuard::~SignalStopGuard() noexcept
{
    if (prev_sigint_ != SIG_ERR)
        std::signal(SIGINT, prev_sigint_);
    if (prev_sigterm_ != SIG_ERR)
        std::signal(SIGTERM, prev_sigterm_);
}

StopToken SignalStopGuard::token() const noexcept
{
    return StopToken(&g_signal_stop);
}

bool SignalStopGuard::triggered() const noexcept
{
    return g_signal_stop != 0;
}

void SignalStopGuard::reset() noexcept
{
    g_signal_stop = 0;
}

} // namespace runtime
} // namespace openuwb
