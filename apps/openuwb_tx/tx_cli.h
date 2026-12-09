/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#pragma once

#include <openuwb/runtime/tx/tx_engine.h>

#include <string>

namespace openuwb {
namespace apps {

struct OpenUwbTxOptions {
    openuwb::runtime::tx::TxEngineConfig pipeline;
    std::string sink_file;
    bool use_fake_backend = false;
    bool dry_run = false;
    bool show_help = false;

    // Dry-run / logging description of the selected frame source.
    std::string source_kind = "static";
    std::string data_input;
    bool stream_enabled = false;
    bool schedule_enabled = false;
    bool control_stream_enabled = false;
};

bool parse_openuwb_tx_args(int argc,
                           char** argv,
                           OpenUwbTxOptions& out,
                           std::string& error);

void print_openuwb_tx_usage(const char* prog);

} // namespace apps
} // namespace openuwb
