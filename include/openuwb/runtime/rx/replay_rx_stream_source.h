/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * File-backed SC16 replay source for the RX runtime.
 */

#pragma once

#include <openuwb/support/api.h>
#include <openuwb/radio/rx_stream_source.h>

#include <chrono>
#include <complex>
#include <cstdint>
#include <string>

namespace openuwb {
namespace runtime { namespace rx {

// File-backed SC16 source with optional paced replay.  The paced-replay time
// base is anchored by start_stream() (not open()), so a source opened long
// before the worker-ready barrier still streams at the correct rate.
class UWB_API ReplayRxStreamSource : public openuwb::radio::IRxStreamSource {
public:
    ReplayRxStreamSource(const std::string& filepath,
                         double sample_rate,
                         bool paced = false);
    ~ReplayRxStreamSource() override;

    bool open() override;
    // Re-anchors the paced-replay time base.  open() must not start acquisition,
    // and the paced target must be measured from the moment streaming actually
    // begins (the pipeline opens the source long before its ready barrier), so
    // a stale reference time would make the source burst at full speed.
    bool start_stream() override;
    void close() override;
    size_t read_samples(std::complex<int16_t>* dest,
                        size_t max_samples,
                        openuwb::radio::StreamReadMeta& meta) override;
    double actual_rx_rate() const override { return sample_rate_; }
    bool is_eof() const override { return eof_; }

    bool fatal_error(std::string* msg) const override;

private:
    std::string error_;
    std::string filepath_;
    double sample_rate_;
    bool paced_;
    bool eof_{false};
    int64_t current_sample_abs_{0};
    int fd_{-1};
    std::chrono::steady_clock::time_point start_time_;
};

} // namespace rx
} // namespace runtime
} // namespace openuwb
