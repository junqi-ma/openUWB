// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include "timing_sync.h"

/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Experimental communication-RX CFO derotation kernel.
 *
 * `estimate_and_derotate_cfo` in uwb_demod_core.h used to derotate the entire RX window with
 * four scalar float rotation chains plus one exact sin/cos anchor per
 * 1024-sample block.  std::complex<float> multiply is not vectorized by GCC,
 * so the two full-window rotations (initial fit + SFD-anchored refit) dominate
 * the CFO stage.
 *
 * `derotate_block` keeps that block decomposition and sign convention but
 * replaces the per-sample scalar work with one fused pass per block:
 *
 *     dst[b0 + k] = src[b0 + k] * (table[k] * e^{-j w b0})
 *
 * The block anchor e^{-j w b0} is folded into the table entry **in registers**,
 * so the data array is read once and written once.  The earlier two-pass form
 * (`dst = src * table`, then `dst *= anchor`) touched dst three times per
 * sample; that round trip stayed in L1 because the block is only 8 KiB, but it
 * still cost a second full-width multiply plus a load and a store per sample.
 * Folding the anchor into the table instead of into the data removes that pass
 * without changing the phase origin, the block decomposition or the accuracy
 * budget (see the QA error contract in qa_uwb_cfo_derotate.cc).
 *
 * The 1024-entry table is built once per call (w changes with the frame) from
 * four independent float chains advanced by step^4 = e^{-j 4 w}; each chain is
 * re-anchored from the exact double-precision phase every
 * kCfoTableReanchorHops steps.  The per-block anchor is evaluated from the
 * exact double absolute phase -w*b0 (one sin/cos pair per 1024 samples), so no
 * anchor drift accumulates and the table is never mutated between blocks.
 *
 * Both complex multiplies are elementwise, so the lane mapping cannot change
 * the result: the AVX2 kernel below and an AVX-512 build (which compiles this
 * header with the same -mavx2 baseline) produce bit-identical output.
 *
 * No heap allocation occurs in the block loop (`dst.resize(n)` runs once per
 * call; the table is stack storage).  `n` does not need to be a multiple of
 * 1024: the final block and the n < 1024 case use the same table prefix.
 *
 * Sign convention (identical to the legacy loop): w is
 * 2*pi*cfo_hz/sample_rate [rad/sample] and
 *
 *     dst[i] = src[i] * exp(-j * w * i).
 */


#include <openuwb/phy/hrp/rx/demod_result.h>
#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/phy/hrp/rx/demod_config.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>


namespace openuwb::hrp::rx {

struct WorkSampleProvider;

// Samples per absolute-phase anchor block (same as the legacy rotation).
constexpr std::size_t kCfoDerotateBlock = 1024;
// Four independent float chains advance by step^4; each chain segment is
// re-anchored from the exact double phase every this many chain steps.
constexpr std::size_t kCfoTableReanchorHops = 16;
constexpr std::size_t kCfoChainCount = 4;
// Double-precision block anchor recurrence re-anchor period.  64 blocks is
// 65536 samples; 64 double multiplications drift by < 1e-14.
constexpr std::size_t kCfoAnchorReanchorBlocks = 64;

namespace detail {

// Build table[k] = exp(-j*w*k) for k in [0, kCfoDerotateBlock).
// Four float chains interleave so the compiler gets 4 independent dependency
// chains (the reason the legacy loop also used 4 chains), but each chain is
// restarted from an exact double sin/cos every kCfoTableReanchorHops steps.
void build_cfo_table(std::array<std::complex<float>, kCfoDerotateBlock>& table,
                     double w);

// One block of the fused derotation:
//
//     dst[k] = src[k] * (table[k] * anchor),  anchor = (ar, ai)
//
// for k in [0, len).  `table` already points at the block's first entry, so the
// caller passes `base_table + k_start` and the absolute phase origin stays
// sample 0.
//
// The anchor is folded into the table entry in registers, so `src` is read once
// and `dst` is written once.  Both multiplies are elementwise (no reduction, no
// cross-lane combine), therefore the AVX2 and the scalar form compute each
// output with the same sequence of float operations and an AVX-512 build -- which
// compiles this header with the same -mavx2 baseline -- is bit-identical.
void derotate_block_anchored(std::complex<float>* dst,
                             const std::complex<float>* src,
                             const std::complex<float>* table,
                             std::size_t len,
                             float ar,
                             float ai);

} // namespace detail

// dst[i] = src[i] * exp(-j*w*i) for absolute i in [lo, hi), w in rad/sample.
// Phase origin is strictly sample 0 (not lo). dst may not alias src.
void derotate_range_block(std::complex<float>* dst,
                          const std::complex<float>* src,
                          std::size_t n,
                          std::size_t lo,
                          std::size_t hi,
                          double w);

// dst[i] = src[i] * exp(-j*w*i) for absolute i, w in rad/sample.
// The production CFO derotation kernel.  dst may not alias src.
void derotate_block(std::vector<std::complex<float>>& dst,
                    const std::complex<float>* src,
                    std::size_t n,
                    double w);

// ---------------------------------------------------------------------------
// Stage 2 — CFO estimation + compensation (R1).
// Uses the stable SYNC peaks after the startup transient to fit phase vs time
// linearly; the slope / 2pi is the CFO in Hz.  MATLAB skips up to its first
// 24 peaks while retaining at least 32, controlled here by the separate CFO
// profile fields (not the CIR skip policy). The frame is then derotated by
// exp(-j2pi*f*n/fs) and phase-resolved against the preamble waveform. Golden
// reference: CFO = 0 Hz for the clean baseband signal.
// ---------------------------------------------------------------------------
// Decoupled CFO estimation (Task A1).
// Fits the CFO frequency from SYNC peaks without derotating samples.

bool fit_cfo(const std::complex<float>* rx,
             size_t n,
             const openuwb::hrp::rx::DemodConfig& profile,
             const TimingResult& timing,
             CfoResult& out,
             DemodWorkspace& workspace);

// Decoupled CFO range rotation (Task A1).
// Compensates [lo, hi) where phase origin is strictly sample 0.
void derotate_cfo_range(const std::complex<float>* rx,
                        size_t n,
                        const openuwb::hrp::rx::DemodConfig& profile,
                        double cfo_hz,
                        size_t lo,
                        size_t hi,
                        DemodWorkspace& workspace,
                        uint64_t& rotate_us,
                        uint32_t& rotation_kernel);

bool estimate_and_derotate_cfo(const std::complex<float>* rx,
               size_t n,
               const openuwb::hrp::rx::DemodConfig& profile,
               const TimingResult& timing,
               CfoResult& out,
               DemodWorkspace& workspace);

// ---------------------------------------------------------------------------
// ML CFO estimator (complex-domain periodogram, no phase unwrapping).
//
// Replaces the angle-unwrap + unweighted OLS path for the pipeline stages while
// `fit_cfo()` / `estimate_and_derotate_cfo()` above keep their public signature and behaviour
// for the single-stage QA entry points.
//
// Sampling is decoupled from the timing argmax: the SYNC symbols are sampled on
// a uniform (optionally fractional) grid anchored at `origin_sample`, so
// multipath tap hopping cannot inject phase steps into the estimator.
// ---------------------------------------------------------------------------
struct CfoMlConfig {
    size_t symbol_begin = 0;      // first SYNC symbol index (inclusive)
    size_t symbol_end = 0;        // one past the last SYNC symbol index
    int64_t origin_sample = 0;    // sample of SYNC symbol #0 relative to rx[0]
    double nominal_period = static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol);
    double period_hint = 0.0;     // optional Stage 1 period (decoupled SFO)
    double cfo_hint_hz = 0.0;     // optional Stage 2 CFO (skips the coarse step)
    bool has_cfo_hint = false;
    bool sfo_from_cfo = true;     // mirrors profile.cfo.sfo_from_cfo
    double carrier_freq_hz = 6489.6e6;
    double sample_rate_hz = 998.4e6;
    double max_abs_cfo_hz = 0.0;  // <= 0 searches the full Nyquist band
    double frac_drift_threshold_samples = 0.35;
    double huber_median_scale = 2.5; // <= 0 disables soft clipping
    size_t coarse_window_symbols = 64;
};

struct CfoMlResult {
    bool ok = false;
    double cfo_hz = 0.0;
    double effective_period = 0.0;
    double coherence = 0.0;       // [0, 1]
    double center_phase_rad = 0.0;
    size_t symbols_used = 0;
    bool used_fractional_grid = false;
    bool used_coherence_fallback = false;
};

// Collects [symbol_begin, symbol_end) complex SYNC correlations into `out_z`
// (capacity >= symbol_end - symbol_begin) on a uniform grid of `period_samples`
// anchored at `origin_sample`.  Uses the existing SIMD matched-filter kernels
// only.  Returns the number of contiguously sampled symbols; the index of the
// first sampled symbol is written to `*out_first_symbol` when non-null.
size_t sample_sync_symbols_simd(
    const std::complex<float>* rx,
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const std::vector<std::complex<float>>& template_wf,
    int64_t origin_sample,
    size_t symbol_begin,
    size_t symbol_end,
    double period_samples,
    bool use_fractional_interp,
    DemodWorkspace& workspace,
    std::complex<float>* out_z,
    size_t* out_first_symbol = nullptr,
    const WorkSampleProvider* provider = nullptr);

// ML frequency estimate from an evenly spaced complex symbol sequence
// (zero heap allocation, no phase unwrapping).
bool estimate_cfo_from_symbols_ml(
    const std::complex<float>* z,
    size_t count,
    double symbol_period_samples,
    double sample_rate_hz,
    double max_abs_cfo_hz,
    double huber_median_scale,
    DemodWorkspace& workspace,
    CfoMlResult& out);

// End-to-end two-step adaptive ML CFO estimate: optional coarse centre window
// for the SFO bootstrap, drift-gated integer/fractional grid sampling, and the
// coherence guard for a misleading `period_hint`.
bool estimate_cfo_ml(
    const std::complex<float>* rx,
    size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const std::vector<std::complex<float>>& template_wf,
    const CfoMlConfig& cfg,
    DemodWorkspace& workspace,
    CfoMlResult& out,
    const WorkSampleProvider* provider = nullptr);

} // namespace openuwb::hrp::rx
