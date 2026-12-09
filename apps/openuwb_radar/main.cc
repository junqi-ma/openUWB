/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "radar_cli.h"
#include "radar_session.h"

#include "../common/app_exit.h"

#include <openuwb/support/log.h>

#include <string>

int main(int argc, char** argv)
{
    openuwb::apps::OpenUwbRadarOptions opts;
    std::string err;
    if (!openuwb::apps::parse_openuwb_radar_args(argc, argv, opts, err)) {
        UWB_LOG_ERR("openuwb_radar", "openuwb_radar error: " << err);
        openuwb::apps::print_openuwb_radar_usage(argv[0]);
        return 1;
    }
    if (opts.show_help) {
        openuwb::apps::print_openuwb_radar_usage(argv[0]);
        return 0;
    }
    return openuwb::apps::run_app_main("radar", [&] {
        return openuwb::apps::run_openuwb_radar(opts);
    });
}
