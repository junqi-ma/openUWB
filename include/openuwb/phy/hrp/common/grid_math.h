/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Pure schedule/sample-coordinate arithmetic shared by the HRP receiver
 * engines.  Header-only, no I/O, no threads.
 *
 * These three helpers used to live inside dead GNU Radio-era state machines
 * (Qm35AcquisitionTracker, ScheduledWindowCore).  They are pure functions and
 * are kept here so the live scheduler, the scheduled engine and QA can share
 * one implementation.
 */

#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace openuwb {
namespace hrp {

// The 65/48 FIR delay is expressed on the interpolated grid.
inline double rx_delay_65x(size_t taps) noexcept
{
    return taps ? 0.5 * double(taps - 1) : 0.0;
}

inline double rx_work_from_native_65_48(double native, double delay_65x) noexcept
{
    return (native * 65.0 + delay_65x) / 48.0;
}

/**
 * Independent per-slot predicted origin (0-based absolute native sample).
 *
 *   predicted = round(t0_exact + k * period_samples_exact)
 *
 * Evaluating the closed form for every k (instead of accumulating a rounded
 * integer period) is what keeps a non-integer 4.999864 ms capture from
 * drifting.
 */
inline int64_t predicted_slot_sample(double t0_exact,
                                     double period_samples_exact,
                                     uint64_t slot_index)
{
    const double t = t0_exact +
                     static_cast<double>(slot_index) * period_samples_exact;
    return static_cast<int64_t>(std::llround(t));
}

struct SlotWindowBounds {
    int64_t predicted_start = 0;
    int64_t window_start = 0; // inclusive, absolute
    int64_t window_end = 0;   // exclusive, absolute
    size_t capacity = 0;
};

/**
 * Window for schedule index k:
 *   [predicted_start - pre_guard, predicted_start + capture + post_guard)
 * If predicted_start < pre_guard, window_start clamps to 0 and window_end
 * keeps the full capacity so the IQ length stays fixed when possible.
 */
inline SlotWindowBounds compute_slot_window_bounds(
    double t0_exact,
    double period_samples_exact,
    uint64_t slot_index,
    size_t pre_guard,
    size_t capture,
    size_t post_guard)
{
    SlotWindowBounds b;
    b.predicted_start = predicted_slot_sample(
        t0_exact, period_samples_exact, slot_index);
    b.capacity = pre_guard + capture + post_guard;
    const int64_t ideal_start =
        b.predicted_start - static_cast<int64_t>(pre_guard);
    if (ideal_start >= 0) {
        b.window_start = ideal_start;
        b.window_end = b.predicted_start + static_cast<int64_t>(capture) +
                       static_cast<int64_t>(post_guard);
    } else {
        b.window_start = 0;
        b.window_end = static_cast<int64_t>(b.capacity);
    }
    return b;
}

/**
 * Inverse of the PDU 65/48 group-delay map
 *   out = round((in * 65 + gd) / 48)
 *   in  = round((out * 48 - gd) / 65)
 * when obs is 998.4e6 and native is 737.28e6.
 */
inline int64_t map_work_sample_to_native(int64_t work_sample,
                                         double work_rate_hz,
                                         double native_rate_hz,
                                         double resampler_group_delay)
{
    if (work_sample < 0 || work_rate_hz <= 0.0 || native_rate_hz <= 0.0)
        return work_sample;
    if (std::abs(work_rate_hz - native_rate_hz) <=
        1e-6 * std::fmax(work_rate_hz, native_rate_hz))
        return work_sample;

    constexpr double kWorkRate998p4MHz = 998400000.0;
    constexpr double kNativeRate737p28MHz = 737280000.0;
    const bool work_998 =
        std::abs(work_rate_hz - kWorkRate998p4MHz) <=
        1e-6 * kWorkRate998p4MHz;
    const bool nat_737 =
        std::abs(native_rate_hz - kNativeRate737p28MHz) <=
        1e-6 * kNativeRate737p28MHz;
    if (work_998 && nat_737) {
        return static_cast<int64_t>(std::llround(
            (static_cast<double>(work_sample) * 48.0 -
             resampler_group_delay) / 65.0));
    }
    return static_cast<int64_t>(std::llround(
        static_cast<double>(work_sample) * native_rate_hz / work_rate_hz));
}

} // namespace hrp
} // namespace openuwb
