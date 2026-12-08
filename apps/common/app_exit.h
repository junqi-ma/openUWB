/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Shared application shell: one exit-code vocabulary and one exception/log
 * fallback for the three main apps.  Keeping this header-only avoids adding a
 * new library target just for `main()` wrappers.
 */

#pragma once

#include <openuwb/support/log.h>

#include <exception>
#include <utility>

namespace openuwb {
namespace apps {

/// Unified process exit codes for the main application shells.
enum class AppExitCode : int {
    Ok = 0,
    CliError = 1,
    ConfigOrInitError = 2,
    RuntimeError = 3,
    PartialFailure = 4,
};

/// Run `fn` and convert any escaping `std::exception` into the historical
/// `"ERROR ..."` diagnostic plus exit code 2.  The openuwb_rx console contract
/// (`tools/rx/qa_live_dw3000_console.py`) depends on both.
template <typename Fn>
int run_app_main(const char* log_tag, Fn&& fn)
{
    try {
        return static_cast<int>(std::forward<Fn>(fn)());
    } catch (const std::exception& e) {
        // Deliberately kept as the literal "ERROR " prefix: operator habits
        // and the console QA script both match it on stderr.
        UWB_LOG_ERR(log_tag, "ERROR " << e.what());
        return static_cast<int>(AppExitCode::ConfigOrInitError);
    } catch (...) {
        UWB_LOG_ERR(log_tag, "ERROR unknown non-standard exception");
        return static_cast<int>(AppExitCode::ConfigOrInitError);
    }
}

} // namespace apps
} // namespace openuwb
