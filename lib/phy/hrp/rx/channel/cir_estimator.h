// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <openuwb/phy/hrp/rx/demod_config.h>
#include <openuwb/phy/hrp/rx/demod_result.h>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace openuwb::hrp::rx {

struct WorkSampleProvider;

struct DemodWorkspace;

// Compute the legacy SYNC phase statistic without generating SYNC soft chips.
// Sum corresponding IQ samples across repetitions first, then contract the
// one-symbol sum with the sparse spreading code and CMF. Linearity preserves
// the old statistic, apart from floating-point summation order.
bool sync_phase_gain(const std::complex<float>* rx, size_t n,
                     int64_t base, const std::complex<float>* h,
                     size_t taps, const std::vector<int8_t>& spread,
                     size_t reps, std::vector<std::complex<float>>& sum,
                     std::complex<float>& gain);

// Contract a pre-averaged SYNC tail with the CIR taps and the spreading code,
// producing exactly the statistic sync_phase_gain() returns after its own
// repetition sum.  The tail is the coherent average of the last
// min(32, preamble_repetitions) SYNCs on the 2*508 integer grid, already
// CFO-compensated, so the 32 symbol windows no longer have to be re-read.
bool sync_phase_gain_from_tail(const std::complex<float>* tail,
                               const std::complex<float>* h,
                               size_t taps,
                               const std::vector<int8_t>& spread,
                               std::complex<float>& gain);

// Copies src[0..tap_count) into dst[0..tap_count) and zeroes noise-only taps
// below an adaptive floor estimated from pre-path samples, falling back to
// the weakest quarter. Callers without geometry retain the legacy half-floor.
// always retaining at least `min_keep` strongest taps.  Fail-open: non-finite
// or all-zero input is copied verbatim.
void denoise_cir_taps(const std::complex<float>* src,
                      size_t tap_count,
                      std::complex<float>* dst,
                      float sigma_mult = 6.0f,
                      size_t min_keep = 4,
                      size_t pre_samples = 0,
                      size_t peak_tap = 0);

struct ActiveTapWindow {
    size_t offset = 0;
    size_t count = 0;
};

ActiveTapWindow select_active_tap_window(const std::complex<float>* taps,
                                        size_t tap_count,
                                        size_t pre_samples,
                                        size_t peak_tap,
                                        float sigma_mult = 4.0f);

// Build `phase_bins` CIR templates from `fir_taps`; the output is contiguous,
// out_bank[b*tap_count + m].  bin 0 is a bit-exact copy (integer grid
// untouched); bin b is delayed by +b/phase_bins samples using 4-tap
// Catmull-Rom interpolation with zero padding, then L2-normalised to the
// norm of `fir_taps` (skipped when that norm is zero).  Returns false for a
// null pointer, tap_count == 0, phase_bins == 0 (or an absurd bin count).
bool build_fractional_cir_bank(const std::complex<float>* fir_taps,
                               size_t tap_count,
                               size_t phase_bins,
                               std::complex<float>* out_bank);

// Nearest-sub-sample decomposition of a (possibly negative) fractional sample
// position: int_pos + bin/phase_bins rounds to the nearest 1/phase_bins grid
// point, with correct floor semantics for negative values.  Non-finite input
// or phase_bins == 0 yields (0, 0).
void decompose_sfo_position(double pos_samples,
                                   size_t phase_bins,
                                   int64_t& int_pos,
                                   size_t& bin);

// ---------------------------------------------------------------------------
// Stage 4 — CIR estimation + soft-chip generation (R2).
// Mirrors MATLAB estimateCir + estimateCirAndSoftChips:
//
//   * CIR: coherently average the aligned raw SYNC windows of the LAST
//     cir_repetitions repetitions (skipping the first
//     cir_skip_initial_repetitions), then correlate each of the
//     (pre+post) taps against the code in NATURAL order:
//       values[n] = sum_m avg[n+m] * conj(sampled_code[m]) / code_energy
//     and L2-normalize.  (The template is the sparse sampled code, NOT the
//     pulse-shaped preamble waveform — forward order, not time-reversed.)
//
//   * Soft chips: causal FIR with cirMf = conj(flip(values)) evaluated on the
//     chip grid chipStart = start + (pre+post) - pre - 1, spaced
//     measured_period/chips_per_symbol apart, up to the frame-span budget
//     bounded by the buffer length.  The complex chips are then phase-aligned
//     against the last min(32, preamble_repetitions) SYNCs' spread code, and
//     the real part is normalized by max|real|.
//
// Coordinates are relative to rx, the supplied scheduled/captured window.
// The complete packet entry point rebases the published CIR first-path.  Verified against the MATLAB golden reference: CIR max diff
// ~6e-8, soft-chip stream max diff ~6e-7 (stage_cir.mat / stage_softchips.mat).
// ---------------------------------------------------------------------------

// Standalone CIR estimation stage (runs after SFD, independent of CMF/despreading).
//
// `cfo_hz` is the carrier offset that is STILL PRESENT in `rx`.  When it is
// non-zero, the caller passes the raw, unrotated frame and the rotation is
// folded into the SYNC averaging:
//
//   sum_k r[lo_k + m] e^{-j w (lo_k + m)}
//     = e^{-j w m} * sum_k ( e^{-j w lo_k} * r[lo_k + m] )
//
// The per-SYNC factor is one complex scalar; the per-sample ramp is applied
// once to the ~1053-sample average instead of to the whole preamble.  The
// default (cfo_hz == 0) keeps the legacy path exactly, so callers that already
// hold a derotated frame are unchanged.
bool estimate_cir(const std::complex<float>* rx,
                  size_t n,
                  const openuwb::hrp::rx::DemodConfig& profile,
                  const TimingResult& timing,
                  const std::vector<int8_t>& preamble_code,
                  CirResult& out,
                  DemodWorkspace& workspace,
                  double cfo_hz = 0.0,
                  const WorkSampleProvider* provider = nullptr);

// Soft-chip matched-filter FIR stage consuming a precomputed CIR.
bool filter_softchips_from_cir(const std::complex<float>* rx,
                              size_t n,
                              const openuwb::hrp::rx::DemodConfig& profile,
                              const TimingResult& timing,
                              CirResult& out,
                              DemodWorkspace& workspace,
                              size_t max_chips = 0,
                              size_t begin_chip = 0);

bool estimate_cir_and_softchips(const std::complex<float>* rx,
                         size_t n,
                         const openuwb::hrp::rx::DemodConfig& profile,
                         const TimingResult& timing,
                         const std::vector<int8_t>& preamble_code,
                         CirResult& out,
                         DemodWorkspace& workspace,
                         size_t max_chips = 0,
                         size_t begin_chip = 0);

namespace detail {

// Diagnostic-only replay of the legacy soft-chip FIR, segmented at decoded
// field boundaries.  The production estimate_cir_and_softchips() times the complete
// FIR as one block.  Once the PHR/payload boundaries are known, this helper
// replays the same kernels over disjoint OUTPUT-chip ranges:
//
//   preamble [0, sfd_start)
//   SFD      [sfd_start, phr_start)
//   PHR      [phr_start, payload_start)
//   payload  [payload_start, payload_end)
//   extra    [payload_end, total_chips)
//
// Each output chip belongs to exactly one segment; overlapping input halos are
// not counted twice.  This is an independent diagnostic measurement, not a
// production-accurate per-field attribution, and it must be run outside formal
// timing comparisons.  No per-chip clock calls are made.

struct SoftFirSegments {
    bool valid = false;
    uint64_t preamble_us = 0;
    uint64_t sfd_us = 0;
    uint64_t phr_us = 0;
    uint64_t payload_us = 0;
    uint64_t extra_us = 0;
    size_t preamble_chips = 0;
    size_t sfd_chips = 0;
    size_t phr_chips = 0;
    size_t payload_chips = 0;
    size_t extra_chips = 0;
};

bool diagnose_softchip_fir_segments(
    const std::complex<float>* rx,
    size_t n,
    const std::complex<float>* fir_taps,
    size_t tap_count,
    int64_t chip_start,
    size_t total_chips,
    double samples_per_chip,
    const NsSfdResult& ns_sfd,
    const PhrResult& phr,
    size_t payload_symbols,
    std::vector<std::complex<float>>& work,
    SoftFirSegments& out);

} // namespace detail

} // namespace openuwb::hrp::rx
