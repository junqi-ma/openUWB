/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Shared POD layout for one sparse TX pulse event.
 *
 * This lives in the DSP layer so the sparse synthesizer can consume the
 * pulse list directly without openuwb_dsp depending on openuwb_phy_hrp.
 * openuwb::hrp::tx::PulseEvent is an alias of this type.
 */
#pragma once

#include <cstdint>

namespace openuwb {
namespace hrp { namespace tx {

/// One non-zero unit impulse of the BPRF chip sequence on the 998.4 MS/s
/// work grid.  `sign` is exactly +1 or -1.
struct TxPulseEvent {
    uint32_t sample_offset = 0;
    int8_t sign = 1;
};

} } // namespace hrp::tx
} // namespace openuwb
