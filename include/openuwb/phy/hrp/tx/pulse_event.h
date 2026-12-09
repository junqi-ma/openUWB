/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Sparse TX pulse events on the 998.4 MS/s work grid.
 *
 * One PulseEvent is one non-zero unit impulse of the BPRF chip sequence.
 * Positions are relative to the packet origin; every impulse is exactly
 * +/-1 and the sparse synthesizer places it at `sample_offset`, never at an
 * interpolated position.  The list views are read-only and owned by the
 * caller (ModScratch or the prefix cache); they stay valid until the next
 * modulation call on that scratch.
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace openuwb {
namespace hrp { namespace tx {

struct PulseEvent {
    uint32_t sample_offset = 0;
    int8_t sign = 1;
};

/// Complete packet event view.  `packet_samples` is the full packet length on
/// the 998.4 MS/s work grid (including any trailing zero region and the pulse
/// shaping tail), NOT the last event offset.
struct PulseEventList {
    const PulseEvent* events = nullptr;
    size_t count = 0;
    size_t packet_samples = 0;
};

/// Split view of a packet's sparse pulse events.  The prefix events point
/// straight into the persistent prefix cache (zero copy) and stay valid until
/// the next modulation call on the same scratch; the dynamic events point into
/// the scratch-owned PHR+payload buffer.  `prefix_generation` is a stable
/// non-zero token for the exact prefix configuration, so a downstream cache can
/// detect a hit without re-hashing the event list.
struct SplitPulseEvents {
    const PulseEvent* prefix_events = nullptr;
    size_t prefix_count = 0;
    const PulseEvent* dynamic_events = nullptr;
    size_t dynamic_count = 0;
    size_t packet_samples = 0;
    uint64_t prefix_generation = 0;
};

} } // namespace hrp::tx
} // namespace openuwb
