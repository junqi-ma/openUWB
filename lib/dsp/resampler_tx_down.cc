/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Explicit instantiations of the 48/65 and 32/65 TX down-conversion kernels.
 */

#include "resampler_core_impl.h"

namespace openuwb {
namespace core {

template class RationalResamplerLmCore<48, 65>;
template class RationalResamplerLmCore<32, 65>;

} // namespace core
} // namespace openuwb
