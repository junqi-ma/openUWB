/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "tx_cli.h"
#include "tx_session.h"

#include "../common/app_exit.h"

#include <iostream>
#include <string>

int main(int argc, char** argv)
{
    openuwb::apps::OpenUwbTxOptions opts;
    std::string err;
    if (!openuwb::apps::parse_openuwb_tx_args(argc, argv, opts, err)) {
        std::cerr << "openuwb_tx error: " << err << "\n";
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
