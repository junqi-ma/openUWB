// Native UHD -> production fixed-tone source -> streaming autocorrelation
// acquisition -> bounded packet jobs -> existing C++ demod -> console reporter.
//
// The CLI surface lives in rx_cli.{h,cc}, the stdout telemetry in
// console_reporter.{h,cc}, and the session shell in live_rx_session.{h,cc}.
// The streaming signal chain itself is runtime::rx::ContinuousRxEngine.
// This file is only the process entry point.
#include "console_reporter.h"
#include "rx_cli.h"
#include "live_rx_session.h"

#include "../common/app_exit.h"

int main(int argc, char** argv)
{
    // The shared shell keeps the historical top-level diagnostics: the console
    // script only matches substrings and the exit status, and the "ERROR "
    // prefix is deliberately preserved so existing operator habits survive.
    return openuwb::apps::run_app_main("live", [&] {
        openuwb::apps::LiveRxCli cli =
            openuwb::apps::parse_live_rx_cli(argc, argv);
        if (cli.help) {
            openuwb::apps::print_live_help();
            return 0;
        }
        openuwb::apps::validate_live_rx_config(cli.config);
        return openuwb::apps::run_live_rx(cli.config);
    });
}
