// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <openuwb/phy/hrp/rx/detail/stage_timing.h>

/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Experimental communication-RX CFO derotation kernel.
 *
 * `stage_cfo` in uwb_demod_core.h used to derotate the entire RX window with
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
#include <volk/volk.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#if defined(__AVX2__) && defined(__FMA__)
#include <immintrin.h>
#define UWB_RX_CFO_HAVE_AVX2 1
#else
#define UWB_RX_CFO_HAVE_AVX2 0
#endif

namespace openuwb {
namespace hrp { namespace rx {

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
inline void build_cfo_table(std::array<std::complex<float>, kCfoDerotateBlock>& table,
                            double w)
{
    const float step4_r = static_cast<float>(std::cos(-4.0 * w));
    const float step4_i = static_cast<float>(std::sin(-4.0 * w));
    for (std::size_t c = 0; c < kCfoChainCount; ++c) {
        std::size_t k = c;
        while (k < kCfoDerotateBlock) {
            const double phase = -w * static_cast<double>(k);
            float cr = static_cast<float>(std::cos(phase));
            float ci = static_cast<float>(std::sin(phase));
            const std::size_t kend =
                std::min(kCfoDerotateBlock,
                         k + kCfoChainCount * kCfoTableReanchorHops);
            for (; k < kend; k += kCfoChainCount) {
                table[k] = std::complex<float>(cr, ci);
                const float nr = cr * step4_r - ci * step4_i;
                const float ni = cr * step4_i + ci * step4_r;
                cr = nr;
                ci = ni;
            }
        }
    }
}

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

// 4-chain recurrence with 1024-sample block re-anchoring.
// Matches the legacy scalar stage_cfo rotation speed and accuracy, generalized
// to operate on an arbitrary absolute range [lo, hi) where phase origin is sample 0.
void derotate_range_recurrence(std::complex<float>* dst,
                               const std::complex<float>* src,
                               std::size_t n,
                               std::size_t lo,
                               std::size_t hi,
                               double w);

// Scalar reference range derotation.  Phase origin is strictly
// sample 0 (i.e. base sample index has phase -w * i, not treating lo as 0).
// Kept for QA and numerical verification; not used on hot demod paths.
void derotate_range_scalar(std::complex<float>* dst,
                           const std::complex<float>* src,
                           std::size_t n,
                           std::size_t lo,
                           std::size_t hi,
                           double w);

// dst[i] = src[i] * exp(-j*w*i) for absolute i, w in rad/sample.
// Replaces the legacy scalar four-chain rotation in stage_cfo when
// profile.cfo.fast_cfo_rotation is enabled.  dst may not alias src.
void derotate_block(std::vector<std::complex<float>>& dst,
                    const std::complex<float>* src,
                    std::size_t n,
                    double w);

// QA-only independent reference: per-sample double-precision cos/sin and
// double complex multiply, rounded once to float.  Not used on any hot path.
void derotate_reference(std::complex<float>* dst,
                        const std::complex<float>* src,
                        std::size_t n,
                        double w);

// QA-only independent range reference: exact double precision cos/sin over [lo, hi).
void derotate_range_reference(std::complex<float>* dst,
                              const std::complex<float>* src,
                              std::size_t n,
                              std::size_t lo,
                              std::size_t hi,
                              double w);

inline constexpr int64_t kSfdNarrowHalf = 64;
inline constexpr int kSfdSymbolOffsets = 4;
inline constexpr int64_t kSfdGridHalf = 36;

// Computes the absolute sample range [lo, hi) covering the SFD candidates
// and template. The wider discrete grid is only needed on a search miss.
inline std::pair<size_t, size_t> compute_sfd_search_range(
    size_t n,
    const TimingResult& timing,
    size_t preamble_repetitions,
    size_t sfd_len,
    size_t sym = openuwb::hrp::kHrpSamplesPerSymbol,
    bool include_grid = false)
{
    const double period = timing.measured_period > 0.0
        ? timing.measured_period : static_cast<double>(sym);
    const int64_t expected = timing.preamble_start_sample +
        std::llround(static_cast<double>(preamble_repetitions) * period);
    const int64_t half_span = include_grid
        ? std::llround(kSfdGridHalf * period) + kSfdNarrowHalf
        : std::llround(kSfdSymbolOffsets * period) + kSfdNarrowHalf;
    const int64_t lo = std::max<int64_t>(0, expected - half_span);
    const int64_t hi = std::min<int64_t>(
        static_cast<int64_t>(n),
        expected + half_span + static_cast<int64_t>(sfd_len));
    if (hi <= lo)
        return { 0, 0 };
    return { static_cast<size_t>(lo), static_cast<size_t>(hi) };
}

} } // namespace hrp::rx
} // namespace openuwb

/* -*- c++ -*- */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Pure-DSP helpers for residual phase/CFO refinement from the 21-symbol HRP
 * PHR pilot and for a fractional-delay CIR template bank used to track
 * sampling-frequency offset (SFO) on the payload.
 *
 * This header has no GNU Radio, UHD or other in-tree dependency: it only uses
 * the C++ standard library, so it can be unit tested standalone and compiled
 * in scalar-only builds.  Nothing here allocates, touches global state or
 * silently falls back to a different grid.
 *
 * ---------------------------------------------------------------------------
 * 1) PHR phase / residual CFO refinement
 * ---------------------------------------------------------------------------
 *
 * Input contract for `phr_z_win` (IMPORTANT):
 *
 *   phr_z_win[k] is the complex correlation of the WINNING BPM half of PHR
 *   symbol k, exactly as produced by `rxfusion::correlate_phr()` /
 *   `correlate_payload_fused_cfo()` in `Metrics::complex_value`:
 *
 *     - NOT multiplied by `rot` (the frozen preamble phase rotation),
 *     - NOT multiplied by `sfd_polarity`,
 *     - the initial `cfo_w_rad` phase ramp has ALREADY been removed, so the
 *       phase reference is the absolute sample index used by the CFO
 *       derotation (sample 0 of the derotated buffer).
 *
 *   With BPRF polarity p (+1/-1) and PHR data bit g1[k] (0/1) the winning
 *   half carries the BPSK sign `p * (1 - 2*g1[k])`, hence
 *
 *     tilde[k] = (1 - 2*phr_g1[k]) * sfd_polarity * phr_z_win[k]
 *              ~ A_k * exp(+j * theta_res(k)),
 *
 *   where theta_res is the residual signal phase AFTER the preamble rotation
 *   and the initial CFO were removed.  theta_res therefore still contains the
 *   static phase bias and any residual CFO drift.
 *
 * Returned rotation contract:
 *
 *   `rot_at_payload_start` is the rotation in the SAME convention as the
 *   `rot` argument of `correlate_payload()` / `correlate_phr()`, i.e. the
 *   production metric is
 *
 *     signed = polarity * Re(rot * complex_value)
 *
 *   so a positive BPSK symbol is derotated by `rot = exp(-j*theta_res)`.
 *   Consequently
 *
 *     rot_at_payload_start = rot_init * exp(-j * theta_payload)
 *
 *   where theta_payload is the extrapolated residual signal phase at the
 *   payload window start (see below).  Multiplying by `exp(+j*...)` would
 *   rotate the constellation away from the decision axis and double the
 *   static bias angle.  The result is normalised: |rot_at_payload_start| = 1
 *   (to float rounding), so chaining it as the next `rot` never changes the
 *   decision scale.  On rejection the returned rotation is `rot_init`.
 *
 * `delta_cfo_w_rad` is the residual CFO the correlation kernel still has to
 * compensate, in rad/sample.  Sign convention: it is the per-sample phase
 * increment of tilde, so a positive residual CFO (phase of the derotated
 * signal advancing with sample index) yields a POSITIVE value.  Wave 2 adds
 * it to the next kernel's `cfo_w_rad` (the kernel derotates with
 * exp(-j*cfo_w_rad*i)).  To convert to Hz the caller supplies its own sample
 * rate:  delta_cfo_hz = delta_cfo_w_rad * fs / (2*pi).
 *
 * Estimator (21 symbols, nsym >= 4):
 *   coherence   C = |sum tilde| / (sum |tilde| + eps);  C < min_coherence ->
 *               reject (applied = false, rot = rot_init, delta = 0).
 *   symbol step dtheta = arg(sum_{k=0..nsym-2} tilde[k+1]*conj(tilde[k])),
 *               delta = clamp(dtheta / phr_symbol_samples, +-max_delta_w_rad).
 *   the phases are re-referenced to the centre symbol
 *               kc = (nsym-1)/2  (double; for even nsym this is the exact
 *               half-integer midpoint between the two centre symbols),
 *               theta_c = arg(sum_k u[k] * exp(-j*delta*(k-kc)*S)),
 *               u[k] = rot_init_normalised * tilde[k]  (the rot_init frame),
 *               theta_payload = theta_c + delta*d,
 *   with
 *               d = phr_last_to_payload_samples + (nsym-1-kc)*phr_symbol_samples
 *   the exact sample distance from the centre symbol's correlation WINDOW
 *   START to the payload s=0 correlation window start.  `phr_last_to_payload_samples`
 *   is therefore the distance from the LAST PHR symbol window start to the
 *   payload s=0 window start (1024 samples for the 512-chip PHR symbol at
 *   2 samples/chip, with no inter-field gap), not a chip/symbol count.
 *
 * The estimator is deliberately the plain lag-1 phase-difference average from
 * the task specification.  Extrapolating its per-sample slope over d samples
 * multiplies the slope error by d, so the residual CFO accuracy is limited by
 * the pilot SNR: with d ~ 11k samples, a 200 Hz requirement needs a
 * post-despread pilot SNR of roughly 50 dB per symbol.  A least-squares /
 * unwrapped phase regression would reach the same accuracy ~20 dB earlier and
 * is the recommended follow-up for Wave 2; it is not used here so that the
 * branch matches the specified algorithm bit-for-bit in behaviour.
 *
 * Defensive behaviour (all return applied = false, rot = rot_init and never
 * read or write out of bounds): null pointers, nsym < 4, non-finite or
 * non-positive phr_symbol_samples, non-finite phr_last_to_payload_samples,
 * non-finite min_coherence / max_delta_w_rad (or max_delta_w_rad <= 0),
 * non-finite rot_init with zero magnitude, and any non-finite input sample.
 *
 * ---------------------------------------------------------------------------
 * 2) Fractional-delay CIR template bank (8 phase bins)
 * ---------------------------------------------------------------------------
 *
 * `build_fractional_cir_bank()` resamples `fir_taps` (the matched-filter CIR,
 * h[q] = conj(CIR) in the existing convention) onto 8 sub-sample phases.
 * Phase convention: bin b corresponds to a fractional delay delta = b/phase_bins
 * and the output is
 *
 *     out_bank[b][m] = h(m - delta),   delta in [0, 1),
 *
 * i.e. the bank entry is DELAYED by +delta samples, matching the positive
 * offset convention of `decompose_sfo_position()` (int_pos + bin/phase_bins).
 * A received payload whose chips arrive at sample position q + delta is then
 * correlated with window origin q and taps out_bank[bin].
 *
 * bin 0 is a bit-exact copy of `fir_taps` (std::copy, no arithmetic), so the
 * integer grid keeps the verified zero-distortion behaviour.  Every bin is
 * L2-normalised to the same norm as `fir_taps` (skipped when that norm is 0),
 * so switching tabs never changes the soft-metric scale.
 *
 * Interpolation is a 4-tap Catmull-Rom cubic with zero padding outside
 * [0, tap_count); it is a pure function of the taps (no phase of its own).
 * The bank is contiguous: out_bank[b*tap_count + m].
 *
 * `decompose_sfo_position()` splits a fractional sample position into the
 * nearest sub-sample grid point int_pos + bin/phase_bins, rounding to NEAREST
 * (never truncating toward zero).  Negative positions floor correctly, e.g.
 * pos = -0.3 with 8 bins gives int_pos = -1, bin = 6 (-0.25, which is the
 * nearest grid point; -1 + 7/8 = -0.125 would be 0.175 samples away).
 * Non-finite input and phase_bins == 0 return int_pos = 0, bin = 0.
 */


#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace openuwb {
namespace hrp { namespace rx {

PhrPhaseRefineResult refine_phase_cfo_from_phr(
    const std::complex<float>* phr_z_win,
    size_t nsym,
    const int8_t* phr_g1,
    int8_t sfd_polarity,
    std::complex<float> rot_init,
    double phr_symbol_samples,
    double phr_last_to_payload_samples,
    float min_coherence = 0.65f,
    double max_delta_w_rad = 2.5e-5);

// Number of sub-sample phases in the fractional CIR template bank.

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
inline void decompose_sfo_position(double pos_samples,
                                   size_t phase_bins,
                                   int64_t& int_pos,
                                   size_t& bin)
{
    int_pos = 0;
    bin = 0;
    if (phase_bins == 0)
        return;
    if (!std::isfinite(pos_samples))
        return;
    const double p = static_cast<double>(phase_bins);
    // Keep pos*phase_bins inside int64 range (well inside 2^53 as well, so
    // the nearest-grid arithmetic below stays exact).
    if (std::abs(pos_samples) > 9.0e15 / p)
        return;

    const double q = std::floor(pos_samples * p + 0.5); // nearest grid index
    const double base = std::floor(q / p);              // floor, also for q<0
    const double frac = q - base * p;
    int_pos = static_cast<int64_t>(base);
    const double clamped = std::max(0.0, std::min(p - 1.0, frac));
    bin = static_cast<size_t>(clamped);
}

} } // namespace hrp::rx
} // namespace openuwb

// SPDX-License-Identifier: GPL-3.0-or-later

namespace openuwb::hrp::rx {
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
             const openuwb::hrp::rx::HrpDemodConfig& profile,
             const TimingResult& timing,
             CfoResult& out,
             DemodScratch& scratch);

// Decoupled CFO range rotation (Task A1).
// Compensates [lo, hi) where phase origin is strictly sample 0.
void derotate_cfo_range(const std::complex<float>* rx,
                        size_t n,
                        const openuwb::hrp::rx::HrpDemodConfig& profile,
                        double cfo_hz,
                        size_t lo,
                        size_t hi,
                        DemodScratch& scratch,
                        uint64_t& rotate_us,
                        uint32_t& rotation_kernel);

bool stage_cfo(const std::complex<float>* rx,
               size_t n,
               const openuwb::hrp::rx::HrpDemodConfig& profile,
               const TimingResult& timing,
               CfoResult& out,
               DemodScratch& scratch);

// ---------------------------------------------------------------------------
// ML CFO estimator (complex-domain periodogram, no phase unwrapping).
//
// Replaces the angle-unwrap + unweighted OLS path for the pipeline stages while
// `fit_cfo()` / `stage_cfo()` above keep their public signature and behaviour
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
    const openuwb::hrp::rx::HrpDemodConfig& profile,
    const std::vector<std::complex<float>>& template_wf,
    int64_t origin_sample,
    size_t symbol_begin,
    size_t symbol_end,
    double period_samples,
    bool use_fractional_interp,
    DemodScratch& scratch,
    std::complex<float>* out_z,
    size_t* out_first_symbol = nullptr);

// ML frequency estimate from an evenly spaced complex symbol sequence
// (zero heap allocation, no phase unwrapping).
bool estimate_cfo_from_symbols_ml(
    const std::complex<float>* z,
    size_t count,
    double symbol_period_samples,
    double sample_rate_hz,
    double max_abs_cfo_hz,
    double huber_median_scale,
    DemodScratch& scratch,
    CfoMlResult& out);

// End-to-end two-step adaptive ML CFO estimate: optional coarse centre window
// for the SFO bootstrap, drift-gated integer/fractional grid sampling, and the
// coherence guard for a misleading `period_hint`.
bool estimate_cfo_ml(
    const std::complex<float>* rx,
    size_t n,
    const openuwb::hrp::rx::HrpDemodConfig& profile,
    const std::vector<std::complex<float>>& template_wf,
    const CfoMlConfig& cfg,
    DemodScratch& scratch,
    CfoMlResult& out);

} // namespace openuwb::hrp::rx
