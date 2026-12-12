/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * UHD SC16 Direct RX and Multi-Core Stream Pipeline implementation.
 * Bypasses GNU Radio scheduler and PMT/PDU messaging overhead.
 */

#include <openuwb/radio/timed_burst_rx_backend.h>
#include <chrono>
#include <openuwb/radio/uhd_rx_stream_source.h>
#include "x420_rx_clock.h"
#include <openuwb/support/sample_rate.h>
#include <openuwb/support/defaults.h>
#include <openuwb/support/log.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#if defined(UWB_HAVE_UHD) && (UWB_HAVE_UHD)
#include "uhd/uhd_device_session.h"

#include <uhd/exception.hpp>
#include <uhd/stream.hpp>
#include <uhd/types/metadata.hpp>
#include <uhd/types/stream_cmd.hpp>
#include <uhd/usrp/multi_usrp.hpp>
#endif

namespace openuwb {
namespace radio {

// UhdRxStreamSource
// ---------------------------------------------------------------------------
#if defined(UWB_HAVE_UHD) && (UWB_HAVE_UHD)

struct UhdRxStreamSource::Impl {
    std::shared_ptr<detail::UhdDeviceSession> session;
    ::uhd::rx_streamer::sptr rx_stream;
    ::uhd::rx_metadata_t md;
    size_t channel = 0;
    UhdSampleClockTracker clock;
    detail::X420RxClock burst_clock;
    bool x420_clock = false;

    int64_t sample_ticks(const ::uhd::rx_metadata_t& m, size_t count, double rate)
    {
        const auto raw = m.has_time_spec ? m.time_spec.to_ticks(rate) : 0;
        if (!x420_clock) return raw;
        return burst_clock.observe(raw, m.fragment_offset, count,
            m.has_time_spec && !m.out_of_sequence &&
            m.error_code == ::uhd::rx_metadata_t::ERROR_CODE_NONE, m.end_of_burst);
    }
};

bool UhdRxStreamSource::is_supported()
{
    return true;
}

UhdRxStreamSource::UhdRxStreamSource(const UhdDeviceSourceConfig& cfg)
    : cfg_(cfg), eof_(false), actual_rate_(0.0)
{
}

UhdRxStreamSource::UhdRxStreamSource(
    const UhdDeviceSourceConfig& cfg,
    std::shared_ptr<detail::UhdDeviceSession> session)
    : cfg_(cfg), eof_(false), actual_rate_(0.0),
      shared_session_(std::move(session))
{
}

UhdRxStreamSource::~UhdRxStreamSource()
{
    close();
}

bool UhdRxStreamSource::open()
{
    close();
    try {
        impl_ = std::make_unique<Impl>();
        std::string err;
        if (shared_session_) {
            impl_->session = shared_session_;
        } else {
            detail::UhdSessionOptions opts;
            opts.device_args = cfg_.uhd_args;
            if (cfg_.master_clock_rate_hz > 0.0 &&
                support::rate_matches_strict(cfg_.native_rate, support::kNativeRate1250MHz,
                                             support::kUhdReadbackRateRelTol)) {
                ::uhd::device_addr_t args(opts.device_args);
                args["master_clock_rate"] = std::to_string(cfg_.master_clock_rate_hz);
                opts.device_args = args.to_string();
            }
            opts.clock_source = cfg_.uhd_clock_source;
            opts.time_source = cfg_.uhd_time_source;
            impl_->session = detail::UhdDeviceSession::make(opts, err);
            if (!impl_->session) {
                UWB_LOG_ERR("uhd_pipeline",
                            "UhdRxStreamSource: " << err);
                impl_.reset();
                return false;
            }
        }

        auto dev = impl_->session->device();
        if (!cfg_.uhd_subdev.empty()) {
            dev->set_rx_subdev_spec(cfg_.uhd_subdev);
        }
        const size_t channel = cfg_.uhd_channel.empty()
            ? 0 : static_cast<size_t>(std::stoul(cfg_.uhd_channel));
        impl_->channel = channel;

        if (cfg_.master_clock_rate_hz > 0.0 &&
            !support::rate_matches_strict(cfg_.master_clock_rate_hz,
                impl_->session->master_clock_rate(), support::kUhdReadbackRateRelTol) &&
            (!impl_->session->set_master_clock_rate(
                 cfg_.master_clock_rate_hz, /*mboard=*/0, err) ||
             !support::rate_matches_strict(cfg_.master_clock_rate_hz,
                 impl_->session->master_clock_rate(), support::kUhdReadbackRateRelTol))) {
            if (err.empty())
                err = "master clock rate read-back differs from requested rate";
            UWB_LOG_ERR("uhd_pipeline",
                        "UhdRxStreamSource: " << err);
            impl_.reset();
            return false;
        }

        double actual_rate = 0.0;
        if (!impl_->session->set_rx_rate(
                cfg_.native_rate, channel, cfg_.rate_tolerance_rel,
                cfg_.allow_rate_coercion, err, &actual_rate)) {
            UWB_LOG_ERR("uhd_pipeline",
                        "UhdRxStreamSource: " << err);
            impl_.reset();
            return false;
        }
        actual_rate_ = actual_rate;

        if (!impl_->session->tune_rx(cfg_.uhd_center_freq, channel, 0.0,
                                     err)) {
            UWB_LOG_ERR("uhd_pipeline",
                        "UhdRxStreamSource: " << err);
            impl_.reset();
            return false;
        }
        dev->set_rx_gain(cfg_.uhd_gain, channel);
        if (!cfg_.uhd_antenna.empty()) {
            dev->set_rx_antenna(cfg_.uhd_antenna, channel);
        }
        UWB_LOG_INFO("uhd_pipeline",
                     "UHD RX configured: channel="
                         << channel
                         << " antenna=" << dev->get_rx_antenna(channel)
                         << " rate=" << actual_rate_
                         << " frequency=" << dev->get_rx_freq(channel)
                         << " gain=" << dev->get_rx_gain(channel));

        std::vector<size_t> channels;
        if (!cfg_.uhd_channel.empty())
            channels = {channel};
        ::uhd::stream_args_t stream_args = impl_->session->make_stream_args(
            "sc16", "sc16", channels, cfg_.transport);
        impl_->rx_stream = dev->get_rx_stream(stream_args);
        if (!impl_->rx_stream) {
            UWB_LOG_ERR("uhd_pipeline",
                        "UhdRxStreamSource: failed to create SC16 RX streamer");
            impl_.reset();
            return false;
        }

        caps_ = impl_->session->capabilities();
        if (cfg_.device_model != RadioDeviceModel::AutoDetect) {
            caps_.model = cfg_.device_model;
            caps_.rx_samples_per_cycle =
                default_rx_samples_per_cycle(cfg_.device_model);
        }
        caps_.actual_rx_rate_hz = actual_rate_;
        caps_.rx_max_num_samps = impl_->rx_stream->get_max_num_samps();

        // STREAM_MODE_START_CONTINUOUS is deliberately NOT issued here: the
        // pipeline calls start_stream() only after every DSP worker is ready,
        // so the device cannot queue samples behind the barrier.
        eof_ = false;
        impl_->clock = {};
        impl_->x420_clock = caps_.model == RadioDeviceModel::X420 &&
            support::rate_matches_strict(1250e6, actual_rate_, support::kUhdReadbackRateRelTol);
        fatal_.clear();
        return true;
    } catch (const std::exception& e) {
        UWB_LOG_ERR("uhd_pipeline",
                    "UhdRxStreamSource::open failed: " << e.what());
        impl_.reset();
        return false;
    }
}

bool UhdRxStreamSource::start_stream()
{
    if (!impl_ || !impl_->rx_stream) {
        return false;
    }
    try {
        ::uhd::stream_cmd_t cmd(
            ::uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
        cmd.stream_now = true;
        impl_->rx_stream->issue_stream_cmd(cmd);
        return true;
    } catch (const std::exception& e) {
        UWB_LOG_ERR("uhd_pipeline",
                    "UhdRxStreamSource: issue_stream_cmd(START_CONTINUOUS) "
                    "failed: "
                        << e.what());
        return false;
    }
}

void UhdRxStreamSource::close()
{
    if (impl_ && impl_->rx_stream) {
        try {
            ::uhd::stream_cmd_t cmd(
                ::uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
            impl_->rx_stream->issue_stream_cmd(cmd);
        } catch (...) {}
    }
    impl_.reset();
    eof_ = true;
}

size_t UhdRxStreamSource::read_samples(std::complex<int16_t>* dest,
                                       size_t max_samples,
                                       StreamReadMeta& meta)
{
    meta = StreamReadMeta{};
    if (!impl_ || !impl_->rx_stream || max_samples == 0 || !dest) {
        eof_ = true;
        meta.is_eof = true;
        return 0;
    }

    const double timeout = 0.5;
    size_t num_rx =
        impl_->rx_stream->recv(dest, max_samples, impl_->md, timeout, false);

    meta.error_code = static_cast<int>(impl_->md.error_code);
    meta.has_time_spec = impl_->md.has_time_spec;
    if (impl_->md.has_time_spec) {
        meta.time_spec_s = impl_->md.time_spec.get_real_secs();
    }
    using MD = ::uhd::rx_metadata_t;
    const auto& md = impl_->md;
    meta.timeout = md.error_code == MD::ERROR_CODE_TIMEOUT;
    meta.end_of_burst = md.end_of_burst;
    const auto ticks = impl_->sample_ticks(md, num_rx, actual_rate_);
    if (impl_->x420_clock && md.has_time_spec) meta.time_spec_s = ticks / actual_rate_;
    if (!impl_->clock.update(num_rx, md.has_time_spec, ticks,
            md.error_code == MD::ERROR_CODE_OVERFLOW, md.out_of_sequence,
            md.error_code == MD::ERROR_CODE_LATE_COMMAND, meta, &fatal_)) {
        eof_ = meta.is_eof = true;
        return 0;
    }
    return num_rx;
}

double UhdRxStreamSource::actual_rx_rate() const
{
    return actual_rate_ > 0.0 ? actual_rate_ : cfg_.native_rate;
}

// Shares the configured streamer without exposing UHD handles in the API.
class UhdTimedBurstRxBackend final : public ITimedBurstRxBackend {
    UhdRxStreamSource source_;
    std::vector<std::complex<int16_t>> drain_ = std::vector<std::complex<int16_t>>(16384);
public:
    explicit UhdTimedBurstRxBackend(const UhdDeviceSourceConfig& cfg) : source_(cfg) {}
    bool open() override { return source_.open(); }
    void close() override { source_.close(); }
    double actual_rx_rate() const override { return source_.actual_rx_rate(); }
    RadioDeviceCapabilities capabilities() const override { return source_.capabilities(); }
    bool start_continuous(std::string*) override { return source_.start_stream(); }
    bool get_device_time_ticks(int64_t& ticks, std::string* err) const override {
        try {
            ticks = source_.impl_->session->device()->get_time_now().to_ticks(actual_rx_rate());
            return true;
        } catch (const std::exception& e) {
            if (err) *err = e.what();
            return false;
        }
    }
    bool issue_timed_burst(int64_t ticks, size_t count, std::string* err) override {
        const size_t spc = capabilities().rx_samples_per_cycle;
        if (ticks < 0 || !spc || !count || ticks % spc || count % spc) return false;
        try {
            ::uhd::stream_cmd_t cmd(::uhd::stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE);
            cmd.stream_now = false;
            cmd.num_samps = count;
            cmd.time_spec = ::uhd::time_spec_t::from_ticks(ticks, actual_rx_rate());
            source_.impl_->rx_stream->issue_stream_cmd(cmd);
            return true;
        } catch (const std::exception& e) {
            if (err) *err = e.what();
            return false;
        }
    }
    size_t recv_chunk(std::complex<int16_t>* dst, size_t n, double timeout,
                      TimedBurstChunkMeta& m) override {
        using MD = ::uhd::rx_metadata_t;
        MD md;
        auto count = source_.impl_->rx_stream->recv(dst,n,md,timeout,false);
        m = {};
        m.has_time_spec = md.has_time_spec;
        m.start_ticks = source_.impl_->sample_ticks(md, count, actual_rx_rate());
        m.end_of_burst = md.end_of_burst;
        m.error_code = int(md.error_code);
        m.out_of_sequence = md.out_of_sequence;
        m.overflow = md.error_code == MD::ERROR_CODE_OVERFLOW && !md.out_of_sequence;
        m.timeout = md.error_code == MD::ERROR_CODE_TIMEOUT;
        m.late_command = md.error_code == MD::ERROR_CODE_LATE_COMMAND;
        return count;
    }
    bool stop_and_flush(size_t* drained, std::string* err) override {
        try {
            using namespace std::chrono;
            ::uhd::stream_cmd_t cmd(::uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
            source_.impl_->rx_stream->issue_stream_cmd(cmd);
            auto deadline = steady_clock::now()+milliseconds(200);
            if (drained) *drained = 0;
            while (steady_clock::now() < deadline) {
                TimedBurstChunkMeta m;
                auto n = recv_chunk(drain_.data(),drain_.size(),0.005,m);
                if (drained) *drained += n;
                if (!n && m.timeout) return true;
            }
            if (err) *err = "timed RX drain deadline";
        } catch (const std::exception& e) {
            if (err) *err = e.what();
        }
        return false;
    }
};
std::unique_ptr<ITimedBurstRxBackend>
make_uhd_timed_burst_rx_backend(const UhdDeviceSourceConfig& cfg)
{
    return std::make_unique<UhdTimedBurstRxBackend>(cfg);
}

#else // !UWB_HAVE_UHD

std::unique_ptr<ITimedBurstRxBackend>
make_uhd_timed_burst_rx_backend(const UhdDeviceSourceConfig&) { return nullptr; }

struct UhdRxStreamSource::Impl {};

bool UhdRxStreamSource::is_supported()
{
    return false;
}

UhdRxStreamSource::UhdRxStreamSource(const UhdDeviceSourceConfig& cfg)
    : cfg_(cfg), eof_(true), actual_rate_(0.0)
{
}

UhdRxStreamSource::UhdRxStreamSource(
    const UhdDeviceSourceConfig& cfg,
    std::shared_ptr<detail::UhdDeviceSession> session)
    : cfg_(cfg), eof_(true), actual_rate_(0.0),
      shared_session_(std::move(session))
{
}

UhdRxStreamSource::~UhdRxStreamSource() = default;

bool UhdRxStreamSource::open()
{
    return false;
}

bool UhdRxStreamSource::start_stream()
{
    // No UHD support compiled in: nothing can be started, but this is a passive
    // no-op rather than an error, matching the previous "open() already
    // failed" behaviour.
    return true;
}

void UhdRxStreamSource::close()
{
}

size_t UhdRxStreamSource::read_samples(std::complex<int16_t>*,
                                       size_t,
                                       StreamReadMeta& meta)
{
    meta = StreamReadMeta{};
    meta.is_eof = true;
    return 0;
}

double UhdRxStreamSource::actual_rx_rate() const
{
    return actual_rate_;
}

#endif

} // namespace radio
} // namespace openuwb
