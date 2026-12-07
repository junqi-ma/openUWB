/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <openuwb/radio/uhd_tx_burst_sink.h>

#include "uhd/uhd_device_session.h"
#include "uhd/uhd_tx_async_monitor.h"

#include <uhd/exception.hpp>
#include <uhd/stream.hpp>
#include <uhd/types/metadata.hpp>
#include <uhd/types/time_spec.hpp>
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
#include <utility>
#include <vector>

namespace openuwb {
namespace radio {

struct UhdTxBurstSink::Impl {
    std::shared_ptr<detail::UhdDeviceSession> session;
    ::uhd::tx_streamer::sptr tx_stream;
    std::array<size_t, radio::kEchoMaxTxChannels> phys_channels = {};
    std::array<double, radio::kEchoMaxTxChannels> actual_freqs = {};
    size_t channel_count = 0;
    RadioDeviceCapabilities caps;
    detail::UhdTxAsyncMonitor async;

    ~Impl() { async.stop(); }
};

UhdTxBurstSink::UhdTxBurstSink(const TxBurstConfig& cfg)
    : cfg_(cfg)
{
    std::string err;
    if (!validate_tx_burst_config(cfg_, &err)) {
        throw std::invalid_argument("Invalid TxBurstConfig: " + err);
    }
}

UhdTxBurstSink::UhdTxBurstSink(
    const TxBurstConfig& cfg,
    std::shared_ptr<detail::UhdDeviceSession> session)
    : impl_(std::make_unique<Impl>()), cfg_(cfg)
{
    std::string err;
    if (!validate_tx_burst_config(cfg_, &err)) {
        throw std::invalid_argument("Invalid TxBurstConfig: " + err);
    }
    impl_->session = std::move(session);
}

UhdTxBurstSink::~UhdTxBurstSink()
{
    request_stop();
    if (impl_) {
        impl_->async.stop();
    }
}

bool UhdTxBurstSink::prepare(std::string& error)
{
    error.clear();
    stop_requested_.store(false, std::memory_order_release);

    // Keep a possibly shared session across prepare() restarts.
    std::shared_ptr<detail::UhdDeviceSession> shared;
    if (impl_) {
        shared = impl_->session;
        impl_->async.stop();
        impl_.reset();
    }

    auto impl = std::make_unique<Impl>();
    try {
        if (shared) {
            impl->session = shared;
        } else {
            detail::UhdSessionOptions opts;
            opts.device_args = cfg_.device_args;
            opts.clock_source = cfg_.clock_source;
            opts.time_source = cfg_.time_source;
            impl->session = detail::UhdDeviceSession::make(opts, error);
            if (!impl->session)
                return false;
        }
        auto dev = impl->session->device();

        if (cfg_.master_clock_rate_hz > 0.0 &&
            !impl->session->set_master_clock_rate(
                cfg_.master_clock_rate_hz, /*mboard=*/0, error)) {
            return false;
        }

        impl->channel_count = cfg_.channels.size();
        std::vector<size_t> ch_vec;
        ch_vec.reserve(impl->channel_count);

        for (size_t i = 0; i < impl->channel_count; ++i) {
            const auto& c = cfg_.channels[i];
            impl->phys_channels[i] = c.channel;
            ch_vec.push_back(c.channel);

            double rb_rate = 0.0;
            if (!impl->session->set_tx_rate(
                    cfg_.rate_hz, c.channel, cfg_.rate_tol_rel,
                    cfg_.allow_rate_coercion, error, &rb_rate)) {
                return false;
            }
            if (!c.antenna.empty())
                dev->set_tx_antenna(c.antenna, c.channel);
            if (c.gain_db >= 0.0)
                dev->set_tx_gain(c.gain_db, c.channel);
            if (c.center_freq_hz > 0.0)
                dev->set_tx_freq(::uhd::tune_request_t(c.center_freq_hz),
                                 c.channel);
        }

        ::uhd::stream_args_t sa = impl->session->make_stream_args(
            "sc16", "sc16", ch_vec, cfg_.transport);
        impl->tx_stream = dev->get_tx_stream(sa);
        if (!impl->tx_stream) {
            error = "failed to create SC16 TX streamer";
            return false;
        }

        for (size_t i = 0; i < impl->channel_count; ++i) {
            const auto& c = cfg_.channels[i];
            if (c.center_freq_hz > 0.0) {
                double actual = 0.0;
                if (!impl->session->tune_tx(c.center_freq_hz, c.channel,
                                            radio::kUhdTxFreqReadbackTolHz,
                                            error, &actual)) {
                    return false;
                }
                impl->actual_freqs[i] = actual;
            }
        }

        impl->caps = impl->session->capabilities();
        if (cfg_.device_model != RadioDeviceModel::AutoDetect) {
            impl->caps.model = cfg_.device_model;
            impl->caps.rx_samples_per_cycle =
                default_rx_samples_per_cycle(cfg_.device_model);
        }
        impl->caps.actual_tx_rate_hz =
            impl->session->capabilities().actual_tx_rate_hz;
        impl->caps.tx_max_num_samps =
            impl->tx_stream->get_max_num_samps();

        impl->async.reset();
        impl->async.start(impl->tx_stream, cfg_.rate_hz);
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

    if (req.channel_count == 0 ||
        req.channel_count > radio::kEchoMaxTxChannels) {
        out.status = radio::BurstStatus::BrokenChain;
        out.error = "invalid channel_count";
        return out.status;
    }
    if (req.fragment_count == 0) {
        out.status = radio::BurstStatus::BrokenChain;
        out.error = "zero fragment_count";
        return out.status;
    }
    const bool use_single_frags =
        (req.channel_count == 1 && req.fragments != nullptr);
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
            ::uhd::tx_metadata_t eob_md;
            eob_md.start_of_burst = false;
            eob_md.end_of_burst = true;
            eob_md.has_time_spec = false;
            impl_->tx_stream->send(ptrs.data(), 0, eob_md,
                                   cfg_.send_timeout_s);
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
                ::uhd::tx_metadata_t md;
                md.start_of_burst = (i == 0 && off == 0);
                md.end_of_burst = false;
                if (req.timed && i == 0 && off == 0) {
                    int64_t full = 0;
                    double frac = 0.0;
                    if (!radio::time_parts_from_ticks(
                            req.tx_ticks, cfg_.rate_hz, full, frac)) {
                        out.status = radio::BurstStatus::BackendError;
                        out.error = "invalid tx_ticks";
                        return out.status;
                    }
                    md.has_time_spec = true;
                    md.time_spec =
                        ::uhd::time_spec_t(static_cast<time_t>(full), frac);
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

        // Dedicated zero-length EOB packet (gr-uhd / UhdTrxEchoBackend
        // contract).
        ::uhd::tx_metadata_t eob_md;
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
    detail::UhdTxAsyncMonitor::Event ev;
    if (!impl_->async.wait_pop(wait_ms, ev, stop_requested_)) {
        if (stop_requested_.load(std::memory_order_acquire)) {
            out_status = radio::BurstStatus::StopDuringIo;
            return true;
        }
        out_status = radio::BurstStatus::Timeout;
        return false;
    }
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
    if (!impl_ || !impl_->session) {
        error = "not prepared";
        return radio::BurstStatus::BackendError;
    }
    if (logical_channel >= impl_->channel_count) {
        error = "logical_channel out of range";
        return radio::BurstStatus::BackendError;
    }
    const size_t phys = impl_->phys_channels[logical_channel];
    if (!impl_->session->tune_tx(hz, phys,
                                 radio::kUhdTxFreqReadbackTolHz, error,
                                 &actual_hz)) {
        return radio::BurstStatus::BackendError;
    }
    impl_->actual_freqs[logical_channel] = actual_hz;
    return radio::BurstStatus::Ok;
}

int64_t UhdTxBurstSink::device_time_ticks() const
{
    if (!impl_ || !impl_->session)
        return 0;
    try {
        const auto ts = impl_->session->device()->get_time_now();
        int64_t ticks = 0;
        if (radio::ticks_from_time_parts(ts.get_full_secs(),
                                         ts.get_frac_secs(), cfg_.rate_hz,
                                         ticks)) {
            return ticks;
        }
    } catch (...) {
    }
    return 0;
}

radio::TxAsyncCounts UhdTxBurstSink::tx_async_counts() const
{
    if (!impl_)
        return radio::TxAsyncCounts{};
    return impl_->async.counts();
}

void UhdTxBurstSink::request_stop()
{
    stop_requested_.store(true, std::memory_order_release);
    if (impl_) {
        impl_->async.request_stop();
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

RadioDeviceCapabilities UhdTxBurstSink::capabilities() const
{
    if (!impl_)
        return RadioDeviceCapabilities{};
    return impl_->caps;
}

} // namespace radio
} // namespace openuwb
