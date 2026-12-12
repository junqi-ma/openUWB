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

struct UhdSampleClockTracker {
    bool anchored = false;
    int64_t t0_ticks = 0, expected_abs = 0;
    uint64_t no_time_spec_count = 0, negative_jump_count = 0;

    bool update(size_t count, bool timed, int64_t ticks, bool overflow,
                bool sequence, bool late, StreamReadMeta& meta, std::string* fatal)
    {
        meta.has_time_spec = timed;
        meta.time_ticks = ticks;
        meta.overflow = overflow && !sequence;
        meta.out_of_sequence = sequence;
        meta.is_gap = overflow || sequence || late;
        meta.start_sample_abs = expected_abs;
        meta.gap_samples = 0;
        if (!count) return true;
        const auto fail = [&](const char* msg) {
            if (fatal) *fatal = msg;
            return false;
        };
        if (!timed) {
            ++no_time_spec_count;
        } else {
            // Preserve any prefix delivered before the first timestamp.
            if (!anchored) {
                if (ticks < INT64_MIN + expected_abs) return fail("RX epoch underflow");
                t0_ticks = ticks - expected_abs;
                anchored = true;
            }
            if (t0_ticks < 0 && ticks > INT64_MAX + t0_ticks)
                return fail("RX timestamp overflow");
            if (ticks < t0_ticks || ticks - t0_ticks < expected_abs) {
                ++negative_jump_count;
                return fail("RX timestamp moved backwards");
            }
            meta.start_sample_abs = ticks - t0_ticks;
            meta.gap_samples = meta.start_sample_abs - expected_abs;
            meta.is_gap |= meta.gap_samples > 0;
        }
        if (count > uint64_t(INT64_MAX - meta.start_sample_abs))
            return fail("RX sample clock overflow");
        expected_abs = meta.start_sample_abs + count;
        return true;
    }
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
    bool fatal_error(std::string* msg) const override {
        if (msg) *msg = fatal_;
        return !fatal_.empty();
    }
    double actual_rx_rate() const override;
    bool is_eof() const override { return eof_; }
    RadioDeviceCapabilities capabilities() const override { return caps_; }
    static bool is_supported();

private:
    friend class UhdTimedBurstRxBackend;
    std::string fatal_;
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
