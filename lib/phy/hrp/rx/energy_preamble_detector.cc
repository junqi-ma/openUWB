/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <openuwb/phy/hrp/rx/acq/energy_preamble_detector.h>

namespace openuwb {
namespace core {

template class UwbDetectorStateMachineT<std::complex<float>>;
template class UwbDetectorStateMachineT<std::complex<int16_t>>;

} // namespace core
} // namespace openuwb
