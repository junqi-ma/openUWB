/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Monostatic radar session assembly: TX/Jammer waveform synthesis, RX window
 * sizing and FreqPlan/JamPlan/PeakAlign boundary-hook wiring live here, so the
 * app only selects an ICirSink and (for manual tuning) owns the stdin loop.
 */

#pragma once

#include <openuwb/phy/hrp/tx/waveform_synthesizer.h>
#include <openuwb/runtime/sensing/monostatic_radar_engine.h>
#include <openuwb/runtime/sensing/radar_control.h>

#include <cstddef>
#include <string>

namespace openuwb {
namespace runtime { namespace sensing {

struct MonostaticRadarSessionConfig {
    MonostaticRadarConfig echo_cfg;
    hrp::tx::SynthConfig tx_waveform;
    FreqPlanConfig freq_plan;
    JamPlanConfig jam_plan;
    size_t jam_code = 10;
    float jam_scale = 0.3f;
    PeakAlignConfig peak_align;
};

/// Assemble and run one monostatic radar session.  `custom_backend` keeps the
/// QA injection path (e.g. LoopbackEchoBackend); when null the backend is
/// constructed from `cfg.echo_cfg.backend_kind` and fail-closed on no-UHD.
/// `external_freq_ctrl` lets the app feed manual `--freq-mode manual`
/// commands into the controller the boundary hook uses; when null the session
/// owns a private controller built from `cfg.freq_plan`.
UWB_API bool run_monostatic_radar_session(
    const MonostaticRadarSessionConfig& cfg,
    ICirSink* sink,
    MonostaticRadarStats& stats_out,
    std::string& error,
    radio::ITrxEchoBackend* custom_backend = nullptr,
    FreqPlanController* external_freq_ctrl = nullptr);

} } // namespace runtime::sensing
} // namespace openuwb
