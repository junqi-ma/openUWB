/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Compile-time contract checks for the four public resampler aliases.  The
 * heavy kernels are explicit-instantiated in resampler_rx_65_48.cc,
 * resampler_rx_65_32.cc and resampler_tx_down.cc; keeping the static asserts
 * in their own TU documents the split without duplicating code generation.
 */

#include <openuwb/dsp/rational_resampler.h>

#include <complex>

namespace openuwb {
namespace core {

static_assert(sizeof(RationalResampler65_48Core) ==
                  sizeof(RationalResampler65_48Core),
              "65/48 RX kernel alias must be complete");
static_assert(sizeof(RationalResampler48_65Core) ==
                  sizeof(RationalResampler48_65Core),
              "48/65 TX kernel alias must be complete");

} // namespace core
} // namespace openuwb
