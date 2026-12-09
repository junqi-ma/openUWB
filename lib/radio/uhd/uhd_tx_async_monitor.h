/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Private UHD TX async-metadata monitor (lib/radio/uhd/, UHD-linked only).
 *
 * Single background thread draining tx_streamer::recv_async_msg (100 ms
 * poll, mirroring gr-uhd usrp_sink_impl::async_event_loop) and a bounded
 * ring of classified events.  Both UhdTxBurstSink and UhdTrxEchoBackend
 * share this so the two backends keep one attribution model:
 *
 *  - push() classifies ack/underflow/seq_error/time_error immediately and
 *    appends the event to the bounded ring (oldest dropped, counted);
 *  - wait_pop() pops the oldest event (sink ack matching);
 *  - drain_for() drains everything, copies events whose device ticks match
 *    the burst being collected, and counts the rest as unmatched.
 *
 * This header is an internal implementation detail and is NEVER installed.
 */

#pragma once

#include <openuwb/radio/trx_echo_backend.h>

#include <uhd/stream.hpp>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <thread>

namespace openuwb {
namespace radio {
namespace detail {

class UhdTxAsyncMonitor
{
public:
    struct Event {
        uint32_t event_code = 0;
        size_t channel = 0;
        int64_t tx_ticks = -1; // device ticks from time_spec; -1 = none
    };

    UhdTxAsyncMonitor() = default;
    ~UhdTxAsyncMonitor();

    void start(::uhd::tx_streamer::sptr stream, double rate_hz);
    /// Stop the polling loop and wake waiters (does NOT join).
    void request_stop();
    /// request_stop() + join (idempotent).
    void stop();
    /// Clear the event ring and counters (restart-safe).
    void reset();

    /// Classify + enqueue one event (bounded ring; drop oldest).
    void push(const Event& ev);

    /// Pop the oldest event, waiting up to wait_ms.  Returns false on
    /// timeout or when `stop` is set (the caller distinguishes the two).
    bool wait_pop(uint64_t wait_ms, Event& out,
                  const std::atomic<bool>& stop);

    /// Drain all queued events: classify counters (ack/underflow/seq/time
    /// already counted by push()), copy events matching tx_ticks into
    /// out[0..*n), count the rest as unmatched.  Returns the match count.
    size_t drain_for(int64_t tx_ticks, Event* out, size_t cap);

    TxAsyncCounts counts() const;
    void reset_counts();

private:
    void run();

    static constexpr size_t kMaxEvents = 256;

    ::uhd::tx_streamer::sptr stream_;
    double rate_hz_ = 0.0;
    std::atomic<bool> run_{ false };
    std::thread thread_;
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<Event> events_;
    std::atomic<uint64_t> ack_{ 0 };
    std::atomic<uint64_t> underflow_{ 0 };
    std::atomic<uint64_t> seq_error_{ 0 };
    std::atomic<uint64_t> time_error_{ 0 };
    std::atomic<uint64_t> unmatched_{ 0 };
    std::atomic<uint64_t> dropped_{ 0 };
};

} // namespace detail
} // namespace radio
} // namespace openuwb
