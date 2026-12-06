/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * IEEE 802.15.4a/z HRP air-interface parameters shared by TX and RX.
 *
 * This header is pure protocol vocabulary: no I/O, no hardware, no threads.
 * It will grow the full HrpFrameParams definition in the baseband phase; the
 * code-index / repetition / PSDU validation helpers already live here because
 * both phy_hrp and sic need them.
 */

#pragma once

#include <cstddef>

namespace openuwb {
namespace hrp {

/// HRP baseband work rate (62.4 MHz mean PRF x 16).
inline constexpr double kHrpWorkSampleRateHz = 998400000.0;
inline constexpr double kHrpMeanPrfMHz = 62.4;
inline constexpr size_t kHrpSamplesPerSymbol = 1016;
inline constexpr size_t kHrpSamplesPerChip = 2;
inline constexpr size_t kHrpChipsPerSymbol = 508;
inline constexpr size_t kHrpSpreadingFactor = 4;
inline constexpr size_t kHrpIpatovLength = 127;

/// Largest PSDU the HRP PHR can describe.
inline constexpr size_t kMaxPsduBytes = 127;

/// Preamble repetition counts a padded/cropped BPRF profile may use.
inline constexpr size_t kHrpSyncRepetitions[] = {
    1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048
};

inline bool sync_reps_supported(size_t n)
{
    for (size_t v : kHrpSyncRepetitions) {
        if (n == v)
            return true;
    }
    return false;
}

inline const char* sync_reps_supported_list()
{
    return "1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 1024 or 2048";
}

inline bool is_valid_hrp_code_index(size_t n)
{
    return n >= 9 && n <= 12;
}

} // namespace hrp
} // namespace openuwb
