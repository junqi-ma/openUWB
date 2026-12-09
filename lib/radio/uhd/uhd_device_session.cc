/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Private UHD device session implementation (UHD-linked only).
 */

#include "uhd_device_session.h"

#include <openuwb/support/sample_rate.h>

#include <uhd/exception.hpp>

#include <chrono>
#include <cmath>
#include <exception>
#include <sstream>
#include <thread>
#include <utility>

namespace openuwb {
namespace radio {
namespace detail {

namespace {

bool is_external_source(const std::string& src)
{
    return src == "external" || src == "gpsdo";
}

std::string uhd_context_error(const std::string& context,
                              const std::exception& e)
{
    std::ostringstream os;
    os << context << ": " << e.what();
    return os.str();
}

} // namespace

UhdDeviceSession::UhdDeviceSession(::uhd::usrp::multi_usrp::sptr dev)
    : dev_(std::move(dev))
{
    refresh_capabilities();
}

std::shared_ptr<UhdDeviceSession>
UhdDeviceSession::make(const UhdSessionOptions& opts, std::string& error)
{
    error.clear();
    ::uhd::usrp::multi_usrp::sptr dev;
    try {
        dev = ::uhd::usrp::multi_usrp::make(opts.device_args);
    } catch (const std::exception& e) {
        error = "device unavailable: " +
                uhd_context_error("multi_usrp::make(" + opts.device_args + ")",
                                  e);
        return nullptr;
    }
    if (!dev) {
        error = "device unavailable: multi_usrp::make returned null";
        return nullptr;
    }
    auto session = std::shared_ptr<UhdDeviceSession>(
        new UhdDeviceSession(std::move(dev)));
    if (!session->configure_clock_sources(opts, error))
        return nullptr;
    return session;
}

bool UhdDeviceSession::configure_clock_sources(const UhdSessionOptions& opts,
                                               std::string& error)
{
    try {
        if (!opts.time_source.empty())
            dev_->set_time_source(opts.time_source, opts.mboard);
        if (!opts.clock_source.empty())
            dev_->set_clock_source(opts.clock_source, opts.mboard);
    } catch (const std::exception& e) {
        error = uhd_context_error("set clock/time source", e);
        return false;
    }
    return wait_ref_locked(opts, error);
}

bool UhdDeviceSession::wait_ref_locked(const UhdSessionOptions& opts,
                                       std::string& error)
{
    if (!is_external_source(opts.clock_source) &&
        !is_external_source(opts.time_source)) {
        return true;
    }
    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::milliseconds(static_cast<int64_t>(
            opts.external_lock_timeout_s * 1000.0));
    for (;;) {
        bool locked = false;
        try {
            auto sensor = dev_->get_mboard_sensor("ref_locked", opts.mboard);
            locked = sensor.to_bool();
        } catch (const std::exception&) {
            // No ref_locked sensor on this device: the lock cannot be
            // verified and must not be treated as a failure.
            return true;
        }
        if (locked) {
            error.clear();
            return true;
        }
        if (std::chrono::steady_clock::now() >= deadline)
            break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    error = "external reference not locked within timeout";
    return false;
}

bool UhdDeviceSession::set_master_clock_rate(double hz, size_t mboard,
                                             std::string& error)
{
    if (!(hz > 0.0))
        return true; // 0 = device default, leave untouched
    try {
        dev_->set_master_clock_rate(hz, mboard);
        caps_.master_clock_rate_hz = dev_->get_master_clock_rate(mboard);
        return true;
    } catch (const std::exception& e) {
        error = uhd_context_error("set_master_clock_rate", e);
        return false;
    }
}

double UhdDeviceSession::master_clock_rate() const
{
    return caps_.master_clock_rate_hz;
}

bool UhdDeviceSession::set_rx_rate(double rate, size_t channel,
                                   double rel_tol, bool allow_coercion,
                                   std::string& error, double* actual)
{
    try {
        dev_->set_rx_rate(rate, channel);
        const double rb = dev_->get_rx_rate(channel);
        caps_.actual_rx_rate_hz = rb;
        if (actual)
            *actual = rb;
        if (!allow_coercion &&
            !support::rate_matches_strict(rate, rb, rel_tol)) {
            std::ostringstream os;
            os << "strict rate readback failed on RX channel " << channel
               << ": requested=" << rate << " readback=" << rb
               << " (silent coercion rejected; rel_tol=" << rel_tol << ")";
            error = os.str();
            return false;
        }
        return true;
    } catch (const std::exception& e) {
        error = uhd_context_error("set_rx_rate", e);
        return false;
    }
}

bool UhdDeviceSession::set_tx_rate(double rate, size_t channel,
                                   double rel_tol, bool allow_coercion,
                                   std::string& error, double* actual)
{
    try {
        dev_->set_tx_rate(rate, channel);
        const double rb = dev_->get_tx_rate(channel);
        caps_.actual_tx_rate_hz = rb;
        if (actual)
            *actual = rb;
        if (!allow_coercion &&
            !support::rate_matches_strict(rate, rb, rel_tol)) {
            std::ostringstream os;
            os << "strict rate readback failed on TX channel " << channel
               << ": requested=" << rate << " readback=" << rb
               << " (silent coercion rejected; rel_tol=" << rel_tol << ")";
            error = os.str();
            return false;
        }
        return true;
    } catch (const std::exception& e) {
        error = uhd_context_error("set_tx_rate", e);
        return false;
    }
}

bool UhdDeviceSession::tune_rx(double hz, size_t channel, double tol_hz,
                               std::string& error, double* actual)
{
    try {
        dev_->set_rx_freq(::uhd::tune_request_t(hz), channel);
        const double rb = dev_->get_rx_freq(channel);
        if (actual)
            *actual = rb;
        if (tol_hz > 0.0 && std::fabs(rb - hz) > tol_hz) {
            std::ostringstream os;
            os << "RX freq readback mismatch on ch " << channel
               << ": req=" << hz << " actual=" << rb << " (tol=" << tol_hz
               << " Hz)";
            error = os.str();
            return false;
        }
        return true;
    } catch (const std::exception& e) {
        error = uhd_context_error("set_rx_freq", e);
        return false;
    }
}

bool UhdDeviceSession::tune_tx(double hz, size_t channel, double tol_hz,
                               std::string& error, double* actual)
{
    try {
        dev_->set_tx_freq(::uhd::tune_request_t(hz), channel);
        const double rb = dev_->get_tx_freq(channel);
        if (actual)
            *actual = rb;
        if (tol_hz > 0.0 && std::fabs(rb - hz) > tol_hz) {
            std::ostringstream os;
            os << "TX freq readback mismatch on ch " << channel
               << ": req=" << hz << " actual=" << rb << " (tol=" << tol_hz
               << " Hz)";
            error = os.str();
            return false;
        }
        return true;
    } catch (const std::exception& e) {
        error = uhd_context_error("set_tx_freq", e);
        return false;
    }
}

double UhdDeviceSession::read_rx_freq(size_t channel) const
{
    try {
        return dev_->get_rx_freq(channel);
    } catch (const std::exception&) {
        return 0.0;
    }
}

double UhdDeviceSession::read_tx_freq(size_t channel) const
{
    try {
        return dev_->get_tx_freq(channel);
    } catch (const std::exception&) {
        return 0.0;
    }
}

::uhd::stream_args_t UhdDeviceSession::make_stream_args(
    const std::string& cpu, const std::string& otw,
    const std::vector<size_t>& channels,
    const RadioTransportTuning& tuning) const
{
    ::uhd::stream_args_t sa(cpu, otw);
    sa.channels = channels;
    if (tuning.spp != 0)
        sa.args["spp"] = std::to_string(tuning.spp);
    if (tuning.recv_frame_size != 0)
        sa.args["recv_frame_size"] = std::to_string(tuning.recv_frame_size);
    if (tuning.num_recv_frames != 0)
        sa.args["num_recv_frames"] = std::to_string(tuning.num_recv_frames);
    if (tuning.send_frame_size != 0)
        sa.args["send_frame_size"] = std::to_string(tuning.send_frame_size);
    if (tuning.num_send_frames != 0)
        sa.args["num_send_frames"] = std::to_string(tuning.num_send_frames);
    return sa;
}

void UhdDeviceSession::refresh_capabilities()
{
    try {
        caps_.product_name = dev_->get_mboard_name();
    } catch (const std::exception&) {
        caps_.product_name.clear();
    }
    caps_.model = detect_radio_device_model(caps_.product_name);
    try {
        caps_.master_clock_rate_hz = dev_->get_master_clock_rate();
    } catch (const std::exception&) {
        caps_.master_clock_rate_hz = 0.0;
    }
    caps_.rx_samples_per_cycle = default_rx_samples_per_cycle(caps_.model);
}

} // namespace detail
} // namespace radio
} // namespace openuwb
