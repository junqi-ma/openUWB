/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once

#include <openuwb/radio/uhd_backend_config.h>
#include <openuwb/runtime/sensing/monostatic_radar_engine.h>
#include <openuwb/runtime/sensing/radar_control.h>
#include <openuwb/phy/hrp/tx/waveform_synthesizer.h>

#include <cstdint>
#include <string>

namespace openuwb {
namespace apps {

struct OpenUwbRadarOptions {
    std::string mode = "monostatic"; // monostatic | bistatic
    openuwb::hrp::tx::WaveformSynthConfig tx_waveform;
    radio::UhdBurstBackendConfig uhd_cfg;
    runtime::sensing::MonostaticEchoConfig echo_cfg;
    runtime::sensing::FreqPlanConfig freq_plan;
    runtime::sensing::JamPlanConfig jam_plan;
    size_t jam_code = 10;
    float jam_scale = 0.3f;
    runtime::sensing::PeakAlignConfig peak_align;
    std::string udp_host;
    uint16_t udp_port = 9999;
    std::string output_prefix;
    std::string replay_file;
    bool use_fake_backend = false;
    bool dry_run = false;
    bool show_help = false;
};

bool parse_openuwb_radar_args(int argc,
                              char** argv,
                              OpenUwbRadarOptions& out,
                              std::string& error);

void print_openuwb_radar_usage(const char* prog);

} // namespace apps
} // namespace openuwb
