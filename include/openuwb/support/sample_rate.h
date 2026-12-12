/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Native / work sample-rate vocabulary shared by every layer.
 *
 * The X410 front end streams at one of two native rates that are exact
 * 48/65 and 32/65 decimations of the 998.4 MS/s HRP work rate.  Hardware
 * backends must never silently coerce the requested rate: the helpers below
 * make the supported set explicit and give both the radio layer and the
 * runtime engines one strict comparison.
 */

#pragma once

#include <cmath>
#include <cstdint>

namespace openuwb {
namespace support {

/// HRP baseband work rate (62.4 MHz mean PRF x 16).
inline constexpr double kWorkRate998p4MHz = 998400000.0;
/// X410 default native rate: 998.4e6 * 48 / 65.
inline constexpr double kNativeRate737p28MHz = 737280000.0;
/// X410 CG400 native rate: 998.4e6 * 32 / 65.
inline constexpr double kNativeRate491p52MHz = 491520000.0;
/// X420 native rate supported for offline and continuous RX.
inline constexpr double kNativeRate1250MHz = 1250000000.0;
/// Loose tolerance used for classification / asset lookup.
inline constexpr double kDefaultRateRelTol = 1e-6;
/// Strict tolerance for device rate read-back (any silent coercion fails).
inline constexpr double kUhdReadbackRateRelTol = 1e-9;

enum class NativeRateProfile : uint8_t {
    Rate737p28M = 0,
    Rate491p52M = 1,
    Work998p4M = 2,
    Unknown = 3,
    Rate1250M = 4,
};

inline bool rate_matches_strict(double expected, double actual, double rel_tol)
{
    if (!(rel_tol > 0.0))
        return false;
    if (!std::isfinite(expected) || !std::isfinite(actual))
        return false;
    const double scale = expected > actual ? expected : actual;
    return std::fabs(actual - expected) <= rel_tol * scale;
}

inline bool is_supported_uhd_native_rate(double hz)
{
    return rate_matches_strict(kNativeRate737p28MHz, hz,
                               kUhdReadbackRateRelTol) ||
           rate_matches_strict(kNativeRate491p52MHz, hz,
                               kUhdReadbackRateRelTol);
}

inline NativeRateProfile classify_native_rate(double hz)
{
    if (rate_matches_strict(kNativeRate737p28MHz, hz, kDefaultRateRelTol))
        return NativeRateProfile::Rate737p28M;
    if (rate_matches_strict(kNativeRate491p52MHz, hz, kDefaultRateRelTol))
        return NativeRateProfile::Rate491p52M;
    if (rate_matches_strict(kWorkRate998p4MHz, hz, kDefaultRateRelTol))
        return NativeRateProfile::Work998p4M;
    if (rate_matches_strict(kNativeRate1250MHz, hz, kDefaultRateRelTol))
        return NativeRateProfile::Rate1250M;
    return NativeRateProfile::Unknown;
}

} // namespace support
} // namespace openuwb
