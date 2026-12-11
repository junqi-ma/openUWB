// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "timing_sync.h"

// SPDX-License-Identifier: GPL-3.0-or-later
#include <cmath>
#include <algorithm>
#include <openuwb/phy/hrp/rx/demod_result.h>
#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/phy/hrp/rx/demod_config.h>

namespace openuwb::hrp::rx {


// Low-SNR policy gates: normalized correlation metrics (not dB).
// Validated with code10 / 256 SYNC / 4z2, 0 ppm AWGN replay. See
// docs/performance/低SNR解调计算耗时优化开发报告_2026-11-17.md
// and 低SNR解调与进锁优化开发报告_2026-11-17.md for QA and limits.
inline constexpr float kLockedInnerNarrowRawGate = 0.045f;
inline constexpr float kSfdGridPeakFloor = 0.008f;
inline constexpr double kSfdGridParFloor = 1.5;
// Stage 5 (NS-SFD) relative PAR gate on the +/-8-chip search window (17 lags):
// compares peak normalized correlation power against the mean power outside
// the +/-guard chip mainlobe, replacing the legacy 0.30 absolute floor so
// low-SNR packets that passed Stage 3 are not rejected before PHR/FEC.
inline constexpr double kNsSfdParFloor = 12.0;
inline constexpr size_t kNsSfdParGuard = 2;
inline constexpr size_t kNsSfdParMinBackground = 8;

// ---------------------------------------------------------------------------
// Integer chip-grid admission
//
// The AVX2 soft-chip kernel and the fused CMF both index samples on an exact
// kSamplesPerChip grid, so the real question is not "is samples_per_chip
// exactly 2" but "does the grid drift accumulated across the frame stay inside
// the correlation tolerance".
//
// Physical ceiling.  The longest supported frame is 127 B, whose BPRF payload
// spans 154,624 samples.  One sample of drift over that span is a sample-clock
// offset of 1/154624 = 6.5 ppm; past that the integer grid walks off the
// correlation peak inside a single frame.
//
// Default admission is deliberately tighter: 1.5 ppm = 0.23 samples of drift,
// with 2.3x margin over the best clock measured on hardware (0.66 ppm).  The
// 256-peak period estimator quantises samples_per_chip in ~2 ppm steps, so a
// gate at the physical ceiling would admit a clock whose *measured* offset is
// 3-6 ppm away from zero without any real evidence that the clock is good.
// Callers can widen or tighten it per run through openuwb::hrp::rx::DemodConfig::fused_gate_ppm
// without a rebuild.
//
// Measured on hardware: a 27 ppm clock drifts 4.2 samples across the payload
// and is rejected at every setting; a 0.66 ppm clock drifts 0.10 samples and is
// accepted.  The previous 1e-9 (0.0005 ppm) threshold was three orders of
// magnitude BELOW the estimator noise, so real data could never satisfy it and
// the fused path was unreachable on hardware.
// ---------------------------------------------------------------------------
// Hard ceiling: one sample of drift across the longest frame.
// Default admission (deliberately tighter than the ceiling).
inline constexpr double kIntegerGridMaxClockPpm = 1.5;
inline constexpr double kIntegerGridRelTolerance =
    kIntegerGridMaxClockPpm * 1e-6;
inline constexpr double kIntegerGridMaxDriftSamples =
    kIntegerGridRelTolerance * kMaxFramePayloadSamples;

/** True when `samples_per_chip` sits within `rel_tolerance` of `target`. */
inline bool integer_chip_grid_at(double samples_per_chip, size_t target,
                                 double rel_tolerance)
{
    if (!(samples_per_chip > 0.0) || target == 0 ||
        !(rel_tolerance > 0.0) || !std::isfinite(rel_tolerance))
        return false;
    return std::abs(samples_per_chip - static_cast<double>(target)) /
               samples_per_chip <=
           rel_tolerance;
}

/** Default-tolerance overload (see kIntegerGridMaxClockPpm). */
inline bool integer_chip_grid_at(double samples_per_chip, size_t target)
{
    return integer_chip_grid_at(samples_per_chip, target,
                                kIntegerGridRelTolerance);
}

/** True when `samples_per_chip` sits within tolerance of its nearest integer. */
inline bool integer_chip_grid(double samples_per_chip, double rel_tolerance)
{
    if (!(samples_per_chip > 0.0))
        return false;
    const double nearest = std::round(samples_per_chip);
    if (nearest <= 0.0)
        return false;
    return integer_chip_grid_at(samples_per_chip,
                                static_cast<size_t>(nearest), rel_tolerance);
}

/** Default-tolerance overload (see kIntegerGridMaxClockPpm). */
inline bool integer_chip_grid(double samples_per_chip)
{
    return integer_chip_grid(samples_per_chip, kIntegerGridRelTolerance);
}


} // namespace openuwb::hrp::rx

// SPDX-License-Identifier: GPL-3.0-or-later
#include <functional>
#include <utility>

namespace openuwb::hrp::rx {
// ---------------------------------------------------------------------------
// Stage 3 — SFD timing refinement (R1).
// Selects the best SFD template (from the profile; golden uses IEEE legacy
// SFD #0 = {0,1,0,-1,1,0,0,-1}) and refines the preamble start at full rate.
// For Phase-1 the SFD search is done on the symbol grid: the SFD starts one
// symbol after the last SYNC (i.e. after preamble_repetitions symbols).
// We locate the SFD by correlating the SFD template over a narrow window
// around the expected position, then refine the preamble start.
// ---------------------------------------------------------------------------

// Range-aware variant: before the discrete integer-symbol grid reads a sample
// interval it calls ensure_derotated(lo, hi) so the caller can incrementally
// rotate only the uncovered gaps instead of re-rotating a wide window.  A
// default-constructed callback is a no-op (the caller already rotated every
// interval the search reads), so the narrow ±64 / ±4-symbol windows behave
// exactly as before.
bool locate_sfd(const std::complex<float>* rx,
               size_t n,
               const openuwb::hrp::rx::DemodConfig& profile,
               const TimingResult& timing,
               const std::vector<int8_t>& sfd_sequence,
               const std::vector<std::complex<float>>& template_wf,
               SfdResult& out,
               DemodWorkspace& workspace,
               const std::function<void(size_t, size_t)>& ensure_derotated);

// Backward-compatible 9-parameter form.  The legacy `prepare_grid` callback is
// invoked once, lazily, right before the first discrete-grid pass -- exactly
// where the pre-refactor implementation called it.
bool locate_sfd(const std::complex<float>* rx,
               size_t n,
               const openuwb::hrp::rx::DemodConfig& profile,
               const TimingResult& timing,
               const std::vector<int8_t>& sfd_sequence,
               const std::vector<std::complex<float>>& template_wf,
               SfdResult& out,
               DemodWorkspace& workspace,
               const std::function<void()>& prepare_grid = {});


inline constexpr int64_t kSfdNarrowHalf = 64;
inline constexpr int kSfdSymbolOffsets = 4;
inline constexpr int64_t kSfdGridHalf = 36;

// Computes the absolute sample range [lo, hi) covering the SFD candidates
// and template. The wider discrete grid is only needed on a search miss.
std::pair<size_t, size_t> compute_sfd_search_range(
    size_t n,
    const TimingResult& timing,
    size_t preamble_repetitions,
    size_t sfd_len,
    size_t sym = openuwb::hrp::kHrpSamplesPerSymbol,
    bool include_grid = false);

// ---------------------------------------------------------------------------
// Stage 5 — NS-SFD location in the soft-chip stream (R3).
// Matches MATLAB locateNsSfd: spread = kron(sfd_sequence, spread_code), search
// a +/-8-chip window around expected = preamble_repetitions*chips_per_symbol
// for the best normalized correlation, and gate acceptance by relative peak-to-
// average power ratio (PAR) outside the mainlobe guard instead of a fixed
// absolute threshold.  Golden: start_chip=32512, end_chip=36575, polarity=1,
// correlation=1.0 (chip coordinates, 0-based).
// ---------------------------------------------------------------------------
bool locate_nonstandard_sfd(const std::vector<float>& soft_chips,
                  const openuwb::hrp::rx::DemodConfig& profile,
                  const std::vector<int8_t>& sfd_sequence,
                  size_t chips_per_symbol,
                  NsSfdResult& out,
                  DemodWorkspace& workspace,
                  size_t chip_offset = 0);

} // namespace openuwb::hrp::rx
