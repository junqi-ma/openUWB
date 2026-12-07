/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Pure in-memory description of one TX frame to synthesize.  No file paths,
 * environment variables or runtime scheduling state live here.
 */

#pragma once

#include <openuwb/dsp/sc16_quantize.h>
#include <openuwb/phy/hrp/tx/hrp_mod_core.h>

#include <cstdint>
#include <vector>

namespace openuwb {
namespace hrp {
namespace tx {

struct TxFrameSpec {
    uint64_t seq = 0;
    openuwb::hrp::tx::HrpModConfig mod_cfg;
    std::vector<uint8_t> psdu; // 0..125 bytes (FCS appended by the synthesizer)
    bool append_fcs = true;

    hrp::tx::TxGainMode gain_mode = hrp::tx::TxGainMode::FixedNominal;
    float amplitude_scale = 1.0f;
    float sc16_scale = 0.0f;
    float nominal_peak = 0.0f;

    double digital_cfo_hz = 0.0;          // 0 = off
    int64_t pri_ticks_override = 0;       // <= 0 keeps the global PRI
    double center_freq_hz_override = 0.0; // <= 0 keeps the current frequency
};

} // namespace tx
} // namespace hrp
} // namespace openuwb
