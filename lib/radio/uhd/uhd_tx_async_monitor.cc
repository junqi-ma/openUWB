/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Private UHD TX async-metadata monitor implementation.
 */

#include "uhd_tx_async_monitor.h"

#include <openuwb/radio/uhd_config.h>

#include <uhd/exception.hpp>
#include <uhd/types/metadata.hpp>

#include <chrono>
#include <exception>
#include <utility>

namespace openuwb {
namespace radio {
namespace detail {

UhdTxAsyncMonitor::~UhdTxAsyncMonitor()
{
    stop();
}

void UhdTxAsyncMonitor::start(::uhd::tx_streamer::sptr stream,
                              double rate_hz)
{
    stop();
    stream_ = std::move(stream);
    rate_hz_ = rate_hz;
    if (!stream_)
        return;
    run_.store(true, std::memory_order_release);
    thread_ = std::thread([this]() { run(); });
}

void UhdTxAsyncMonitor::run()
{
    ::uhd::async_metadata_t md;
    while (run_.load(std::memory_order_acquire)) {
        bool got = false;
        try {
            // 100 ms poll, exactly like gr-uhd's async_event_loop.
            got = stream_ && stream_->recv_async_msg(md, 0.1);
        } catch (const std::exception&) {
            // A transient transport error must not kill the monitor; the
            // backend reports the burst failure through its own path.
            got = false;
        }
        if (!got)
            continue;
        Event ev;
        ev.event_code = static_cast<uint32_t>(md.event_code);
        ev.channel = md.channel;
        if (md.has_time_spec) {
            int64_t ticks = -1;
            if (ticks_from_time_parts(md.time_spec.get_full_secs(),
                                      md.time_spec.get_frac_secs(), rate_hz_,
                                      ticks)) {
                ev.tx_ticks = ticks;
            }
        }
        push(ev);
    }
}

void UhdTxAsyncMonitor::request_stop()
{
    run_.store(false, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lk(mutex_);
    }
    cv_.notify_all();
}

void UhdTxAsyncMonitor::stop()
{
    request_stop();
    if (thread_.joinable())
        thread_.join();
}

void UhdTxAsyncMonitor::reset()
{
    {
        std::lock_guard<std::mutex> lk(mutex_);
        events_.clear();
    }
    reset_counts();
}

void UhdTxAsyncMonitor::push(const Event& ev)
{
    const uint32_t code = ev.event_code;
    if (code & kUhdAsyncBurstAck)
        ack_.fetch_add(1, std::memory_order_relaxed);
    if (code & kUhdAsyncTimeError)
        time_error_.fetch_add(1, std::memory_order_relaxed);
    if (code & (kUhdAsyncUnderflow | kUhdAsyncUnderflowInPacket))
        underflow_.fetch_add(1, std::memory_order_relaxed);
    if (code & (kUhdAsyncSeqError | kUhdAsyncSeqErrorInBurst))
        seq_error_.fetch_add(1, std::memory_order_relaxed);

    {
        std::lock_guard<std::mutex> lk(mutex_);
        if (events_.size() >= kMaxEvents) {
            events_.pop_front();
            dropped_.fetch_add(1, std::memory_order_relaxed);
        }
        events_.push_back(ev);
    }
    cv_.notify_all();
}

bool UhdTxAsyncMonitor::wait_pop(uint64_t wait_ms, Event& out,
                                 const std::atomic<bool>& stop)
{
    std::unique_lock<std::mutex> lk(mutex_);
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(wait_ms);
    for (;;) {
        if (!events_.empty()) {
            out = events_.front();
            events_.pop_front();
            return true;
        }
        if (stop.load(std::memory_order_acquire) ||
            !run_.load(std::memory_order_acquire))
            return false;
        if (cv_.wait_until(lk, deadline) == std::cv_status::timeout) {
            if (!events_.empty()) {
                out = events_.front();
                events_.pop_front();
                return true;
            }
            return false;
        }
    }
}

size_t UhdTxAsyncMonitor::drain_for(int64_t tx_ticks, Event* out, size_t cap)
{
    std::lock_guard<std::mutex> lk(mutex_);
    size_t n = 0;
    uint64_t unmatched = 0;
    for (const auto& ev : events_) {
        if (ev.tx_ticks >= 0 && ev.tx_ticks == tx_ticks) {
            if (n < cap) {
                out[n++] = ev;
            } else {
                dropped_.fetch_add(1, std::memory_order_relaxed);
            }
        } else {
            ++unmatched;
        }
    }
    unmatched_.fetch_add(unmatched, std::memory_order_relaxed);
    events_.clear();
    return n;
}

TxAsyncCounts UhdTxAsyncMonitor::counts() const
{
    TxAsyncCounts c;
    c.ack = ack_.load(std::memory_order_relaxed);
    c.underflow = underflow_.load(std::memory_order_relaxed);
    c.seq_error = seq_error_.load(std::memory_order_relaxed);
    c.time_error = time_error_.load(std::memory_order_relaxed);
    c.unmatched = unmatched_.load(std::memory_order_relaxed);
    c.dropped = dropped_.load(std::memory_order_relaxed);
    return c;
}

void UhdTxAsyncMonitor::reset_counts()
{
    ack_.store(0, std::memory_order_relaxed);
    underflow_.store(0, std::memory_order_relaxed);
    seq_error_.store(0, std::memory_order_relaxed);
    time_error_.store(0, std::memory_order_relaxed);
    unmatched_.store(0, std::memory_order_relaxed);
    dropped_.store(0, std::memory_order_relaxed);
}

} // namespace detail
} // namespace radio
} // namespace openuwb
