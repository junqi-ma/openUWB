/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Private UHD device session (lib/radio/uhd/, UHD-linked only).
 *
 * Owns exactly one ::uhd::usrp::multi_usrp handle plus the shared
 * clock/time/rate/frequency read-back policy so the RX source, TX sink and
 * TRX echo backend cannot drift apart (and can share one physical device
 * when a future single-board TWR/duplex schedule needs it).  This header
 * is an internal implementation detail and is NEVER installed; the public
 * radio headers stay 100% UHD-free.
 */

#pragma once

#include <openuwb/radio/radio_device_config.h>

#include <uhd/stream.hpp>
#include <uhd/types/tune_request.hpp>
#include <uhd/usrp/multi_usrp.hpp>

#include <memory>
#include <string>
#include <vector>

namespace openuwb {
namespace radio {
namespace detail {

struct UhdSessionOptions {
    std::string device_args;   // empty = UHD default discovery
    std::string clock_source;  // empty = leave untouched
    std::string time_source;   // empty = leave untouched
    size_t mboard = 0;
    double external_lock_timeout_s = 2.0;
};

class UhdDeviceSession
{
public:
    /// Create the device and apply the clock/time sources.  Returns nullptr
    /// with `error` filled on failure (no throw across the radio boundary).
    static std::shared_ptr<UhdDeviceSession>
    make(const UhdSessionOptions& opts, std::string& error);

    explicit UhdDeviceSession(::uhd::usrp::multi_usrp::sptr dev);

    ::uhd::usrp::multi_usrp::sptr device() const { return dev_; }

    /// Set clock/time source and (for external/GPSDO) wait, bounded, for the
    /// reference to lock.  Missing sensors are tolerated (cannot verify).
    bool configure_clock_sources(const UhdSessionOptions& opts,
                                 std::string& error);

    /// Apply an explicit master clock rate (0 = leave device default).
    bool set_master_clock_rate(double hz, size_t mboard, std::string& error);
    double master_clock_rate() const;

    /// Set + read back one direction's sample rate.  With
    /// allow_coercion == false a mismatch beyond rel_tol is a hard failure.
    bool set_rx_rate(double rate, size_t channel, double rel_tol,
                     bool allow_coercion, std::string& error,
                     double* actual = nullptr);
    bool set_tx_rate(double rate, size_t channel, double rel_tol,
                     bool allow_coercion, std::string& error,
                     double* actual = nullptr);

    /// Tune + read back one direction's centre frequency.
    bool tune_rx(double hz, size_t channel, double tol_hz, std::string& error,
                 double* actual = nullptr);
    bool tune_tx(double hz, size_t channel, double tol_hz, std::string& error,
                 double* actual = nullptr);
    double read_rx_freq(size_t channel) const;
    double read_tx_freq(size_t channel) const;

    /// Build stream args, forwarding the non-zero RadioTransportTuning
    /// fields into stream_args.args (spp / frame sizes / counts).
    ::uhd::stream_args_t make_stream_args(
        const std::string& cpu, const std::string& otw,
        const std::vector<size_t>& channels,
        const RadioTransportTuning& tuning) const;

    const RadioDeviceCapabilities& capabilities() const { return caps_; }
    RadioDeviceCapabilities& capabilities() { return caps_; }

    /// Refresh model / product / MCR / samples-per-cycle from the device.
    void refresh_capabilities();

private:
    bool wait_ref_locked(const UhdSessionOptions& opts, std::string& error);

    ::uhd::usrp::multi_usrp::sptr dev_;
    RadioDeviceCapabilities caps_;
};

} // namespace detail
} // namespace radio
} // namespace openuwb
