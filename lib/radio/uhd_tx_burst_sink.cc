/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <openuwb/radio/uhd_tx_burst_sink.h>

#include <uhd/exception.hpp>
#include <uhd/stream.hpp>
#include <uhd/types/metadata.hpp>
#include <uhd/usrp/multi_usrp.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <vector>

namespace openuwb {
namespace radio {

struct UhdTxBurstSink::Impl {
    ::radio::usrp::multi_usrp::sptr dev;
    ::radio::tx_streamer::sptr tx_stream;
    std::array<size_t, radio::kEchoMaxTxChannels> phys_channels = {};
    std::array<double, radio::kEchoMaxTxChannels> actual_freqs = {};
    size_t channel_count = 0;

    struct AsyncEvent {
        uint32_t event_code = 0;
        int64_t tx_ticks = -1;
    };
    static constexpr size_t kMaxAsync = 256;
    std::atomic<bool> async_run{ false };
    std::thread async_thread;
    std::mutex async_mutex;
    std::condition_variable async_cv;
    std::deque<AsyncEvent> async_events;

    std::atomic<uint64_t> ack{ 0 };
    std::atomic<uint64_t> underflow{ 0 };
    std::atomic<uint64_t> seq_error{ 0 };
    std::atomic<uint64_t> time_error{ 0 };
    std::atomic<uint64_t> unmatched{ 0 };
    std::atomic<uint64_t> dropped{ 0 };

    void push_event(const AsyncEvent& ev)
    {
        if (ev.event_code & radio::kUhdAsyncBurstAck)
            ack.fetch_add(1, std::memory_order_relaxed);
        if (ev.event_code & (radio::kUhdAsyncUnderflow | radio::kUhdAsyncUnderflowInPacket))
            underflow.fetch_add(1, std::memory_order_relaxed);
        if (ev.event_code & (radio::kUhdAsyncSeqError | radio::kUhdAsyncSeqErrorInBurst))
            seq_error.fetch_add(1, std::memory_order_relaxed);
        if (ev.event_code & radio::kUhdAsyncTimeError)
            time_error.fetch_add(1, std::memory_order_relaxed);

        std::lock_guard<std::mutex> lk(async_mutex);
        if (async_events.size() >= kMaxAsync) {
            async_events.pop_front();
            dropped.fetch_add(1, std::memory_order_relaxed);
        }
        async_events.push_back(ev);
        async_cv.notify_all();
    }

    void stop_async()
    {
        async_run.store(false, std::memory_order_release);
        if (async_thread.joinable())
            async_thread.join();
    }

    ~Impl() { stop_async(); }
};

UhdTxBurstSink::UhdTxBurstSink(const TxBurstConfig& cfg)
    : cfg_(cfg)
{
    std::string err;
    if (!validate_tx_burst_config(cfg_, &err)) {
        throw std::invalid_argument("Invalid TxBurstConfig: " + err);
    }
}

UhdTxBurstSink::~UhdTxBurstSink()
{
    request_stop();
    if (impl_) {
        impl_->stop_async();
    }
}

bool UhdTxBurstSink::prepare(std::string& error)
{
    error.clear();
    stop_requested_.store(false, std::memory_order_release);
    if (impl_) {
        impl_->stop_async();
        impl_.reset();
    }

    auto impl = std::make_unique<Impl>();
    try {
        impl->dev = ::radio::usrp::multi_usrp::make(cfg_.device_args);
        if (!cfg_.clock_source.empty())
            impl->dev->set_clock_source(cfg_.clock_source);
        if (!cfg_.time_source.empty())
            impl->dev->set_time_source(cfg_.time_source);

        impl->channel_count = cfg_.channels.size();
        std::vector<size_t> ch_vec;
        ch_vec.reserve(impl->channel_count);

        for (size_t i = 0; i < impl->channel_count; ++i) {
            const auto& c = cfg_.channels[i];
            impl->phys_channels[i] = c.channel;
            ch_vec.push_back(c.channel);

            impl->dev->set_tx_rate(cfg_.rate_hz, c.channel);
            const double rb_rate = impl->dev->get_tx_rate(c.channel);
            if (!support::rate_matches_strict(cfg_.rate_hz, rb_rate, cfg_.rate_tol_rel)) {
                std::ostringstream os;
                os << "TX rate mismatch on ch " << c.channel
                   << ": requested=" << cfg_.rate_hz << " actual=" << rb_rate;
                error = os.str();
                return false;
            }
            if (!c.antenna.empty())
                impl->dev->set_tx_antenna(c.antenna, c.channel);
            if (c.gain_db >= 0.0)
                impl->dev->set_tx_gain(c.gain_db, c.channel);
            if (c.center_freq_hz > 0.0)
                impl->dev->set_tx_freq(::radio::tune_request_t(c.center_freq_hz), c.channel);
        }

        ::radio::stream_args_t sa("sc16", "sc16");
        sa.channels = ch_vec;
        impl->tx_stream = impl->dev->get_tx_stream(sa);

        for (size_t i = 0; i < impl->channel_count; ++i) {
            const auto& c = cfg_.channels[i];
            if (c.center_freq_hz > 0.0) {
                impl->dev->set_tx_freq(::radio::tune_request_t(c.center_freq_hz), c.channel);
                const double rb = impl->dev->get_tx_freq(c.channel);
                if (std::abs(rb - c.center_freq_hz) > radio::kUhdTxFreqReadbackTolHz) {
                    std::ostringstream os;
                    os << "TX freq readback mismatch on ch " << c.channel
                       << ": req=" << c.center_freq_hz << " actual=" << rb;
                    error = os.str();
                    return false;
                }
                impl->actual_freqs[i] = rb;
            }
        }

        impl->async_run.store(true, std::memory_order_release);
        impl->async_thread = std::thread([raw = impl.get(), rate = cfg_.rate_hz]() {
            while (raw->async_run.load(std::memory_order_acquire)) {
                ::radio::async_metadata_t md;
                if (raw->tx_stream->recv_async_msg(md, 0.1)) {
                    Impl::AsyncEvent ev;
                    ev.event_code = static_cast<uint32_t>(md.event_code);
                    if (md.has_time_spec) {
                        int64_t ticks = -1;
                        if (radio::ticks_from_time_parts(
                                md.time_spec.get_full_secs(),
                                md.time_spec.get_frac_secs(), rate, ticks)) {
                            ev.tx_ticks = ticks;
                        }
                    }
                    raw->push_event(ev);
                }
            }
        });
    } catch (const std::exception& e) {
        error = radio::make_device_unavailable_error(e.what());
        return false;
    }

    impl_ = std::move(impl);
    return true;
}

radio::BurstStatus UhdTxBurstSink::send_burst(const TxSendRequest& req,
                                           TxSendResult& out)
{
    out = TxSendResult{};
    out.schedule_index = req.schedule_index;
    out.tx_ticks = req.tx_ticks;
    out.samples_requested = req.total_samples;

    if (!impl_ || !impl_->tx_stream) {
        out.status = radio::BurstStatus::BackendError;
        out.error = "UHD TX backend not prepared";
        return out.status;
    }
    if (stop_requested_.load(std::memory_order_acquire)) {
        out.status = radio::BurstStatus::StopDuringIo;
        out.error = "stop requested";
        return out.status;
    }
    if (req.channel_count != impl_->channel_count || req.fragment_count == 0) {
        out.status = radio::BurstStatus::BrokenChain;
        out.error = "channel count mismatch or zero fragments";
        return out.status;
    }

    if (req.channel_count == 0 || req.channel_count > radio::kEchoMaxTxChannels) {
        out.status = radio::BurstStatus::BrokenChain;
        out.error = "invalid channel_count";
        return out.status;
    }
    if (req.fragment_count == 0) {
        out.status = radio::BurstStatus::BrokenChain;
        out.error = "zero fragment_count";
        return out.status;
    }
    const bool use_single_frags = (req.channel_count == 1 && req.fragments != nullptr);
    if (!use_single_frags && !req.multi_fragments) {
        out.status = radio::BurstStatus::BrokenChain;
        out.error = "null fragment array";
        return out.status;
    }

    uint64_t sent_total = 0;
    uint64_t reissues = 0;
    bool burst_started = false;
    std::array<const void*, radio::kEchoMaxTxChannels> ptrs = {};

    auto send_best_effort_eob = [&]() noexcept {
        if (!burst_started)
            return;
        try {
            ::radio::tx_metadata_t eob_md;
            eob_md.start_of_burst = false;
            eob_md.end_of_burst = true;
            eob_md.has_time_spec = false;
            impl_->tx_stream->send(ptrs.data(), 0, eob_md, cfg_.send_timeout_s);
        } catch (...) {
        }
        burst_started = false;
    };

    try {
        for (size_t i = 0; i < req.fragment_count; ++i) {
            const uint64_t count = use_single_frags
                ? req.fragments[i].count
                : req.multi_fragments[i].count;
            if (count == 0) {
                send_best_effort_eob();
                out.status = radio::BurstStatus::BrokenChain;
                out.error = "zero-sample fragment";
                return out.status;
            }
            for (size_t c = 0; c < req.channel_count; ++c) {
                const int16_t* base = use_single_frags
                    ? req.fragments[i].tx_data
                    : req.multi_fragments[i].tx_data[c];
                if (!base) {
                    send_best_effort_eob();
                    out.status = radio::BurstStatus::BrokenChain;
                    out.error = "null fragment tx_data";
                    return out.status;
                }
            }
            uint64_t off = 0;
            while (off < count) {
                if (stop_requested_.load(std::memory_order_acquire)) {
                    send_best_effort_eob();
                    out.status = radio::BurstStatus::StopDuringIo;
                    out.error = "stop requested during send";
                    return out.status;
                }
                ::radio::tx_metadata_t md;
                md.start_of_burst = (i == 0 && off == 0);
                md.end_of_burst = false;
                if (req.timed && i == 0 && off == 0) {
                    int64_t full = 0;
                    double frac = 0.0;
                    if (!radio::time_parts_from_ticks(req.tx_ticks, cfg_.rate_hz, full, frac)) {
                        out.status = radio::BurstStatus::BackendError;
                        out.error = "invalid tx_ticks";
                        return out.status;
                    }
                    md.has_time_spec = true;
                    md.time_spec = ::radio::time_spec_t(static_cast<time_t>(full), frac);
                } else {
                    md.has_time_spec = false;
                }
                for (size_t c = 0; c < req.channel_count; ++c) {
                    const int16_t* base = use_single_frags
                        ? req.fragments[i].tx_data
                        : req.multi_fragments[i].tx_data[c];
                    ptrs[c] = base + 2 * off;
                }
                const size_t want = static_cast<size_t>(count - off);
                const size_t n = impl_->tx_stream->send(
                    ptrs.data(), want, md, cfg_.send_timeout_s);
                if (n == 0) {
                    send_best_effort_eob();
                    out.status = radio::BurstStatus::Timeout;
                    out.error = "UHD tx_stream->send returned 0";
                    return out.status;
                }
                burst_started = true;
                if (n < want)
                    ++reissues;
                off += n;
                sent_total += n;
            }
        }

        // Dedicated zero-length EOB packet (gr-uhd / UhdTrxEchoBackend contract)
        ::radio::tx_metadata_t eob_md;
        eob_md.start_of_burst = false;
        eob_md.end_of_burst = true;
        eob_md.has_time_spec = false;
        impl_->tx_stream->send(ptrs.data(), 0, eob_md, cfg_.send_timeout_s);
        burst_started = false;
    } catch (const std::exception& e) {
        send_best_effort_eob();
        out.status = radio::BurstStatus::BackendError;
        out.error = e.what();
        return out.status;
    }

    out.samples_sent = sent_total;
    out.wire_samples_requested = req.total_samples * req.channel_count;
    out.wire_samples_sent = sent_total * req.channel_count;
    out.reissues = reissues;
    out.status = (reissues > 0) ? radio::BurstStatus::PartialHandled
                                : radio::BurstStatus::Ok;
    return out.status;
}

bool UhdTxBurstSink::wait_burst_ack(uint64_t /*schedule_index*/,
                                  uint64_t wait_ms,
                                  radio::BurstStatus& out_status,
                                  std::string& error)
{
    error.clear();
    if (!impl_) {
        out_status = radio::BurstStatus::BackendError;
        error = "not prepared";
        return true;
    }
    std::unique_lock<std::mutex> lk(impl_->async_mutex);
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(wait_ms);
    while (impl_->async_events.empty()) {
        if (stop_requested_.load(std::memory_order_acquire)) {
            out_status = radio::BurstStatus::StopDuringIo;
            return true;
        }
        if (impl_->async_cv.wait_until(lk, deadline) == std::cv_status::timeout) {
            if (impl_->async_events.empty()) {
                out_status = radio::BurstStatus::Timeout;
                return false;
            }
        }
    }
    const auto ev = impl_->async_events.front();
    impl_->async_events.pop_front();
    std::string note;
    out_status = radio::map_uhd_tx_async_event(ev.event_code, note);
    error = note;
    return true;
}

radio::BurstStatus UhdTxBurstSink::tune_channel(size_t logical_channel,
                                             double hz,
                                             double& actual_hz,
                                             std::string& error)
{
    if (!impl_ || !impl_->dev) {
        error = "not prepared";
        return radio::BurstStatus::BackendError;
    }
    if (logical_channel >= impl_->channel_count) {
        error = "logical_channel out of range";
        return radio::BurstStatus::BackendError;
    }
    try {
        const size_t phys = impl_->phys_channels[logical_channel];
        impl_->dev->set_tx_freq(::radio::tune_request_t(hz), phys);
        actual_hz = impl_->dev->get_tx_freq(phys);
        impl_->actual_freqs[logical_channel] = actual_hz;
        if (std::abs(actual_hz - hz) > radio::kUhdTxFreqReadbackTolHz) {
            error = "TX tune readback out of tolerance";
            return radio::BurstStatus::BackendError;
        }
        return radio::BurstStatus::Ok;
    } catch (const std::exception& e) {
        error = e.what();
        return radio::BurstStatus::BackendError;
    }
}

int64_t UhdTxBurstSink::device_time_ticks() const
{
    if (!impl_ || !impl_->dev)
        return 0;
    try {
        const auto ts = impl_->dev->get_time_now();
        int64_t ticks = 0;
        if (radio::ticks_from_time_parts(
                ts.get_full_secs(), ts.get_frac_secs(), cfg_.rate_hz, ticks)) {
            return ticks;
        }
    } catch (...) {
    }
    return 0;
}

radio::TxAsyncCounts UhdTxBurstSink::tx_async_counts() const
{
    radio::TxAsyncCounts c;
    if (!impl_)
        return c;
    c.ack = impl_->ack.load(std::memory_order_relaxed);
    c.underflow = impl_->underflow.load(std::memory_order_relaxed);
    c.seq_error = impl_->seq_error.load(std::memory_order_relaxed);
    c.time_error = impl_->time_error.load(std::memory_order_relaxed);
    c.unmatched = impl_->unmatched.load(std::memory_order_relaxed);
    c.dropped = impl_->dropped.load(std::memory_order_relaxed);
    return c;
}

void UhdTxBurstSink::request_stop()
{
    stop_requested_.store(true, std::memory_order_release);
    if (impl_) {
        std::lock_guard<std::mutex> lk(impl_->async_mutex);
        impl_->async_run.store(false, std::memory_order_release);
        impl_->async_cv.notify_all();
    }
}

bool UhdTxBurstSink::stop_requested() const
{
    return stop_requested_.load(std::memory_order_acquire);
}

double UhdTxBurstSink::center_freq_hz(size_t logical_channel) const
{
    if (!impl_ || logical_channel >= impl_->channel_count)
        return 0.0;
    return impl_->actual_freqs[logical_channel];
}

} // namespace radio
} // namespace openuwb
