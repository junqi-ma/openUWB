/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "tx_cli.h"
#include "tx_session.h"

#include "../common/app_exit.h"

#include <openuwb/support/log.h>

#include <string>

int main(int argc, char** argv)
{
    openuwb::apps::OpenUwbTxOptions opts;
    std::string err;
    if (!openuwb::apps::parse_openuwb_tx_args(argc, argv, opts, err)) {
        UWB_LOG_ERR("openuwb_tx", "openuwb_tx error: " << err);
        openuwb::apps::print_openuwb_tx_usage(argv[0]);
        return 1;
    }
    if (opts.show_help) {
        openuwb::apps::print_openuwb_tx_usage(argv[0]);
        return 0;
    }
    return openuwb::apps::run_app_main(
        "tx", [&] { return openuwb::apps::run_openuwb_tx(opts); });
}
