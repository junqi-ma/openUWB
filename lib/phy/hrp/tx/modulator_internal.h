// SPDX-License-Identifier: GPL-3.0-or-later
// Private cross-TU declarations for the modulator split (Stage C1).
// Not installed; included only by modulator*.cc.
#pragma once

#include <openuwb/phy/hrp/tx/modulator.h>

#include <cstddef>
#include <cstdint>

namespace openuwb {
namespace hrp { namespace tx {
namespace detail {

size_t pulse_tail_extra(const PulseSpec& spec);

void bpm_add_pulses(float* y, size_t n_out, size_t chip0, size_t nsym,
                    size_t cpb, size_t cps, const int8_t* spread,
                    const int8_t* g0, const int8_t* g1, const float* taps,
                    size_t n_taps);
void bpm_add_pulse_events_unchecked(PulseEvent* dst, size_t& idx, size_t chip0,
                                  size_t nsym, size_t cpb, size_t cps,
                                  const int8_t* spread, const int8_t* g0,
                                  const int8_t* g1);
float abs_peak(const float* y, size_t n);
bool ensure_prefix(const ModConfig& cfg, const int8_t* sfd, size_t n_sfd,
                   ModScratch& scratch, const float* taps, size_t n_taps);
bool ensure_prefix_events(const ModConfig& cfg, const int8_t* sfd, size_t n_sfd,
                          ModScratch& scratch);

} // namespace detail
} } // namespace hrp::tx
} // namespace openuwb
