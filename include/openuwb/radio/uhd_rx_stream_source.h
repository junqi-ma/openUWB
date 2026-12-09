/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * UHD-backed SC16 stream source (radio layer).
 *
 * Split out of <openuwb/runtime/rx/uhd_sc16_pipeline.h> so lib/radio/ does not
 * depend on runtime/ headers.
 */

#pragma once

#include <openuwb/support/api.h>
#include <openuwb/support/sample_rate.h>
#include <openuwb/radio/rx_stream_source.h>

#include <complex>
#include <cstddef>
#include <memory>
#include <string>

namespace openuwb {
namespace radio {

// Private UHD session (defined in lib/radio/uhd/, never installed).  The
// forward declaration lets a caller share one physical device across
// backends without exposing any UHD type through this header.
namespace detail {
class UhdDeviceSession;
} // namespace detail

struct UhdDeviceSourceConfig {
    double native_rate = 998.4e6;
    std::string uhd_args;
    std::string uhd_subdev;
    std::string uhd_channel;
    std::string uhd_antenna;
    double uhd_center_freq = 3993.6e6;
    double uhd_gain = 30.0;
    std::string uhd_clock_source;
    std::string uhd_time_source;
    // Optional multi-device / multi-rate controls.
    double rate_tolerance_rel = support::kUhdReadbackRateRelTol;
    RadioDeviceModel device_model = RadioDeviceModel::AutoDetect;
    double master_clock_rate_hz = 0.0; // 0 = device default
    bool allow_rate_coercion = false;  // false = strict read-back
    RadioTransportTuning transport;
};

class UWB_API UhdRxStreamSource : public IRxStreamSource {
public:
    explicit UhdRxStreamSource(const UhdDeviceSourceConfig& cfg);
    // Share one already-prepared device session (single-board RX+TX).
    UhdRxStreamSource(const UhdDeviceSourceConfig& cfg,
                      std::shared_ptr<detail::UhdDeviceSession> session);
    ~UhdRxStreamSource() override;

    bool open() override;
    void close() override;
    // Issues STREAM_MODE_START_CONTINUOUS.  Split out of open() so the device
    // does not start streaming while the DSP workers are still initialising.
    bool start_stream() override;
    size_t read_samples(std::complex<int16_t>* dest,
                        size_t max_samples,
                        StreamReadMeta& meta) override;
    double actual_rx_rate() const override;
    bool is_eof() const override { return eof_; }
    RadioDeviceCapabilities capabilities() const override { return caps_; }
    static bool is_supported();

private:
    UhdDeviceSourceConfig cfg_;
    bool eof_{false};
    double actual_rate_{0.0};
    RadioDeviceCapabilities caps_;
    std::shared_ptr<detail::UhdDeviceSession> shared_session_;
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace radio
} // namespace openuwb
