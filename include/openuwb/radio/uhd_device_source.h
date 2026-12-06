/* -*- c++ -*- */
/*
 * Copyright 2026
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
#include <openuwb/radio/sc16_stream_source.h>

#include <complex>
#include <cstddef>
#include <memory>
#include <string>

namespace openuwb {
namespace pipeline {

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
};

class UWB_API UhdDeviceSc16Source : public ISc16StreamSource {
public:
    explicit UhdDeviceSc16Source(const UhdDeviceSourceConfig& cfg);
    ~UhdDeviceSc16Source() override;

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
    static bool is_supported();

private:
    UhdDeviceSourceConfig cfg_;
    bool eof_{false};
    double actual_rate_{0.0};
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace pipeline
} // namespace openuwb
