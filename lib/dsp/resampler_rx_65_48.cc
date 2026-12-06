/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Explicit instantiation of the 65/48 RX polyphase kernel.
 */

#include "resampler_core_impl.h"

namespace openuwb {
namespace core {

template class RationalResamplerLmCore<65, 48>;

} // namespace core
} // namespace openuwb
