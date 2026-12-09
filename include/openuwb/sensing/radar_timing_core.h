/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Monostatic-radar SYNC origin backtrack at 998.4 MS/s.
 *
 * Nominal origin is sfd_start - sync_repetitions * samples_per_symbol.
 * For 4z1/2/3/4 the SFD still follows the last SYNC, so SFD mode /
 * n_sfd_symbols does not change this formula; callers may keep n_sfd_symbols
 * only to assert that the SFD length is known and nonzero.
 *
 * Unlike demod timing backtrack / stage_sfd this does not hunt extra SYNC
 * symbols. Refine is strictly [nominal-margin, nominal+margin], clipped to
 * legal SYNC-template starts, scoring every integer start at full rate.
 *
 * Implementation lives in lib/sensing/radar_timing_core.cc.
 */

#pragma once

#include <openuwb/support/api.h>
#include <openuwb/support/checked_math.h>

#include <complex>
#include <cstddef>
#include <cstdint>

namespace openuwb {
namespace sensing {

enum class TimingStatus : uint8_t { Ok = 0, TimingFailed = 1, InvalidInput = 2 };

struct RadarTimingResult {
    TimingStatus status = TimingStatus::TimingFailed;
    int64_t preamble_start_sample = -1; // 0-based; -1 on failure
    int64_t nominal_preamble_start = -1;
    int64_t sfd_start_sample = -1;
    int64_t refine_lo = 0;
    int64_t refine_hi = -1;
    float metric = 0.f;
    uint32_t refine_correlations = 0;
};

UWB_API int64_t nominal_preamble_start(int64_t sfd_start,
                                       size_t sync_repetitions,
                                       size_t samples_per_symbol);

// rx: 998.4 CF32 window. sync_template: L2-normalized, length == samples_per_symbol.
// HOT PATH: no allocation.
UWB_API bool refine_sync_origin(const std::complex<float>* rx,
                                size_t n,
                                int64_t sfd_start,
                                size_t sync_repetitions,
                                size_t samples_per_symbol,
                                int64_t margin_samples,
                                float threshold,
                                const std::complex<float>* sync_template,
                                size_t sync_len,
                                RadarTimingResult& out);

} // namespace sensing
} // namespace openuwb
