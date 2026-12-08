/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * One live-receive session: source -> acquisition -> bounded job pool ->
 * demod -> console reporter.  Returns the process exit status.
 */
#pragma once

#include "rx_cli.h"

namespace openuwb {
namespace apps {

int run_live_rx(const LiveRxConfig& cfg);

} // namespace apps
} // namespace openuwb
