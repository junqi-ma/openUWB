/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Private entry for the empirical steady-state L1 cancellation engine used by
 * the unified pipeline.  NOT installed.
 */

#pragma once

#include <openuwb/sic/sic_unified.h>

#include <complex>
#include <cstddef>
#include <cstdint>

namespace openuwb {
namespace sic {
namespace detail {

bool reconstruct_and_subtract_empirical_l1(const std::complex<float>* y,
                                           size_t n,
                                           int64_t obs,
                                           const SicUnifiedChannel& channel,
                                           const SicUnifiedConfig& cfg,
                                           SicUnifiedScratch& scratch,
                                           std::complex<float>* out,
                                           std::complex<float>* i_hat,
                                           SicUnifiedResult& result);

} // namespace detail
} // namespace sic
} // namespace openuwb
