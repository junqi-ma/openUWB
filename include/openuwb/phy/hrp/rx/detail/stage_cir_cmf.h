// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <openuwb/phy/hrp/rx/detail/stage_sfd.h>

// SPDX-License-Identifier: GPL-3.0-or-later

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace openuwb::hrp::rx {

struct BpmDecision {
    int8_t position;
    int8_t polarity;
    float position_llr;
};

// Candidates are in hop-major order: [half0, half1] for each hop.
// The chip-stream search starts at a finite sentinel and ignores NaN
// candidates. The fused search initializes each half with its first hop.
inline BpmDecision decide_bpm_symbol(const float* metrics, bool chip_stream)
{
    float magnitude[2] = { std::abs(metrics[0]), std::abs(metrics[1]) };
    float best[2] = { metrics[0], metrics[1] };
    for (int half = 0; half < 2; ++half) {
        if (chip_stream && !(magnitude[half] > -1e30f)) {
            magnitude[half] = -1e30f;
            best[half] = 0.0f;
        }
        const float second = std::abs(metrics[half + 2]);
        if (second > magnitude[half]) {
            magnitude[half] = second;
            best[half] = metrics[half + 2];
        }
    }
    const int8_t position = magnitude[0] >= magnitude[1] ? 0 : 1;
    return { position, static_cast<int8_t>(best[position] < 0.0f),
             magnitude[0] - magnitude[1] };
}

inline float bpm_polarity_llr(const float* metrics)
{
    const float positive = std::max(std::max(metrics[0], metrics[1]),
                                    std::max(metrics[2], metrics[3]));
    const float negative = std::max(std::max(-metrics[0], -metrics[1]),
                                    std::max(-metrics[2], -metrics[3]));
    return positive - negative;
}

} // namespace openuwb::hrp::rx

/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Range planning helpers for the experimental on-demand soft-chip path
 * (profile.rx_softchip_on_demand).
 *
 * Production stage_cir_softchips() budgets the chip stream from
 * profile.frame.max_psdu_bytes (127 by default): about 184758 chips for the default
 * profile, truncated only by the input length n.  A 32-byte PSDU occupies
 * about 67872 chips including the 64-chip tail guard, so roughly 40% of the
 * matched-filter work can be outside the actual packet on a long mixed window.
 *
 * The helpers below are pure arithmetic and allocate nothing.  They do not
 * touch the legacy stage; they only describe how many chips are needed:
 *
 *   * payload_chips_needed()   -- exactly stage_phr::chips_needed()
 *   * legacy_chip_budget()     -- exactly the current n_chips formula
 *   * initial_chip_budget()    -- prefix covering SYNC alignment, NS-SFD + PHR
 *   * final_chip_budget()      -- PHR-derived payload range (plus guard)
 *   * rescale_prefix()         -- two-phase normalization helper
 *
 * The default profile numbers (preamble_repetitions=64, max_psdu_bytes=127)
 * are 184758 legacy chips, 59741 initial chips, and 67872 final chips for a
 * 32-byte PSDU.  The prefix must cover chip 47327 (NS-SFD + PHR end), so the
 * 59741-chip prefix has 12413 chips of headroom for the +/-8-chip NS-SFD
 * search and the phase-alignment SYNC block.
 *
 * Coordinate convention: every chip index is an absolute index into the
 * soft-chip stream produced by stage_cir_softchips*(), i.e. index 0 is
 * chip_start = preamble_start + post - 1.  SFD/PHR/payload coordinates used
 * by final_chip_budget() come from the existing NsSfdResult/PhrResult fields.
 *
 * These functions are diagnostics/planning only: they never read the
 * transmitter's PSDU length.  final_chip_budget() must be called with the
 * length decoded and validated by stage_phr().
 */


#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/phy/hrp/rx/demod_config.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace openuwb {
namespace hrp { namespace rx {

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

// Project a chip range onto the recovered SYNC phase and return its peak
// magnitude so the caller can normalize a prefix or update the full stream.
inline float project_soft_chips(const std::complex<float>* fir,
                                float* chips,
                                size_t count,
                                std::complex<float> rotation)
{
    const float rr = rotation.real();
    const float ri = rotation.imag();
    float peak = 0.0f;
    for (size_t i = 0; i < count; ++i) {
        const float chip = fir[i].real() * rr - fir[i].imag() * ri;
        chips[i] = chip;
        const float mag = chip >= 0.0f ? chip : -chip;
        if (mag > peak)
            peak = mag;
    }
    return peak;
}

// Geometry used by stage_phr()/stage_payload_fcs() (6.81 Mb/s payload).
inline constexpr size_t kPhrSymbols = 21;
inline constexpr size_t kPhrChipsPerSymbol = 512;
inline constexpr size_t kPayloadChipsPerSymbol = 64;
// 802.15.4z NS-SFD is 8 symbols in every profile the RX supports today
// (stage_cir_softchips() hardcodes sfd_symbols = 8).
inline constexpr size_t kSfdSymbols = 8;
// Conservatively large PHR head used by the production budget formula
// (40 symbols x 508 chips; the actual PHR is 21 x 512 chips).
inline constexpr size_t kLegacyPhrHeadSymbols = 40;
// Matches n_guard in stage_cir_softchips().
inline constexpr size_t kLegacyGuardSymbols = 8;
// Matches n_extra in stage_cir_softchips(): 1000 chips per byte of PSDU
// budget above the 12-byte PHR/header allowance.
inline constexpr double kLegacyExtraChipsPerByte = 1000.0;
// Legacy budget safety factor (1.05).
inline constexpr double kLegacyBudgetFactor = 1.05;
// Tail guard added after the PHR-derived payload range.  It absorbs the
// PSDU-length neighbourhood tried by stage_payload_fcs() (the caller already
// budgets psdu_length+2; this is an extra cushion for the final symbol's
// pulse/matched-filter tail).
inline constexpr size_t kFinalGuardChips = 64;
// Same epsilon as stage_cir_softchips(): inv_denom = 1/(max + eps).
inline constexpr float kNormalizationEps = 1e-12f;

// ---------------------------------------------------------------------------
// Chips from the PHR start (SFD end + 1) through the last payload symbol.
// Used by PHR length validation and the final soft-chip budget:
//   psdu_bits = psdu_len*8
//   num_blocks = (psdu_bits + 329) / 330   // RS(63,55) blocks of 330 bits
//   nsym = psdu_bits + 48*num_blocks
//   chips = 21*512 (PHR) + nsym*64 (6.81 Mb/s payload)
// ---------------------------------------------------------------------------
size_t payload_chips_needed(uint32_t psdu_len);

// ---------------------------------------------------------------------------
// Full-stream chip budget. It also caps the initial and final on-demand
// budgets:
//
//   n_shr     = (preamble_repetitions + 8) * 508
//   n_phr_head= 40 * 508
//   n_extra   = ceil((max_psdu_bytes > 12 ? max_psdu_bytes - 12 : 0) * 1000)
//   n_guard   = 8 * 508
//   n_chips   = ceil((n_shr + n_phr_head + n_extra + n_guard) * 1.05)
//
// The double-precision multiplication and ceil are intentional: the floating
// point result is part of the current behaviour (e.g. 159154.8 for a 16-byte
// budget becomes 159155).
// ---------------------------------------------------------------------------
size_t legacy_chip_budget(const openuwb::hrp::rx::HrpDemodConfig& profile);

// ---------------------------------------------------------------------------
// Prefix budget: enough chips for
//   * phase alignment against the last min(32, preamble_repetitions) SYNCs
//     (ends at preamble_repetitions*508),
//   * the 8-symbol NS-SFD (expected at preamble_repetitions*508),
//   * the 21-symbol PHR (starts at SFD end + 1).
// It deliberately reuses the production head/guard geometry (SFD + 40
// "PHR-head" symbols) so the prefix cannot be tighter than what the decoder
// is already assumed to see, then caps at legacy_chip_budget().
//
// Default profile: ceil(1.05 * ((64+8)*508 + 40*508)) = 59741 chips, which
// covers the required 32512 + 4064 + 21*512 = 47328 chips with 12413 spare.
// The formula is >= the required chip index for every preamble_repetitions.
// ---------------------------------------------------------------------------
size_t initial_chip_budget(const openuwb::hrp::rx::HrpDemodConfig& profile);

// ---------------------------------------------------------------------------
// PHR-fusion prefix budget.  The fused PHR kernel consumes raw CFO-compensated
// IQ, so the soft-chip prefix only has to cover the dependencies that still
// read chips:
//   * phase alignment ends at preamble_repetitions * 508 chips;
//   * NS-SFD searches +/-8 chips around that point and spans 8 SFD symbols.
// The worst-case NS-SFD shift is +8 chips, so the last required chip is at
//   expected + 8 + 8*508 - 1.
// The 21 PHR symbols are NOT generated on this path; the fused kernel reads
// them from the same raw IQ.  stage_cir_softchips() maps a chip budget B to
// B-1 generated chips for the production integer grid, so add two entries.
// This is still capped by the legacy budget and is only used when the explicit
// PHR-fusion option is on.
// Default profile: 32512 + 8 + 4064 + 2 = 36586 chips.
// ---------------------------------------------------------------------------
size_t fused_phr_prefix_budget(const openuwb::hrp::rx::HrpDemodConfig& profile);

// ---------------------------------------------------------------------------
// Total chips needed once the PHR has been decoded:
//   sfd_end_chip + 1                      (PHR start)
//   + payload_chips_needed(psdu_length+2) (includes PHR + longest length
//                                          neighbourhood tried by
//                                          stage_payload_fcs)
//   + kFinalGuardChips
// capped by legacy_chip_budget().  sfd_end_chip < 0 returns 0, which always
// triggers the full legacy fallback (the PHR cannot be valid in that case).
//
// The +2 mirrors stage_payload_fcs(), which tries psdu_length, -1, +1, -2, +2
// and rejects candidates above profile.frame.max_psdu_bytes.  Using the validated
// PHR length (never an injected/sidecar length) is mandatory.
//
// Default profile, 32-byte PHR: 36576 + 31232 + 64 = 67872 chips.
// Default profile, 16-byte PHR: 36576 + 23040 + 64 = 59680 chips (smaller
// than the 59741-chip prefix, so the extension is a no-op).
// Default profile, 127-byte PHR: 36576 + 88064 + 64 = 124704 chips.
// ---------------------------------------------------------------------------
size_t final_chip_budget(const openuwb::hrp::rx::HrpDemodConfig& profile,
                         int64_t sfd_end_chip,
                         uint32_t psdu_length);

// ---------------------------------------------------------------------------
// Two-phase normalization.
//
// stage_cir_softchips() normalizes the real rotated chips by 1/(max|r|+eps)
// over the whole generated stream.  The on-demand path must decode NS-SFD and
// PHR before the payload range exists, so the prefix is normalized by its own
// visible maximum.  Once the extension has been generated, every chip must
// share one denominator: multiply the already-normalized prefix by
//
//     (prefix_max + eps) / (final_max + eps)
//
// and the extension chunk by 1/(final_max + eps).  This equals the one-shot
// raw/final_max normalization up to one float rounding per prefix sample.
//
// Contract: final_max >= prefix_max (the caller computes
// final_max = max(prefix_max, extension_max)).  If prefix_max == final_max
// the ratio is exactly 1.0f, so the prefix is left bit-identical; if the
// contract is violated the function is a no-op rather than an amplifier.
// The epsilon matches stage_cir_softchips() and is what makes the two-phase
// result equal the one-shot result including the +1e-12 denominator offset.
// ---------------------------------------------------------------------------
inline void rescale_prefix(std::vector<float>& chips,
                           size_t prefix_count,
                           float prefix_max,
                           float final_max)
{
    if (prefix_count == 0 || !(final_max > prefix_max))
        return;
    const float ratio = (prefix_max + kNormalizationEps) /
                        (final_max + kNormalizationEps);
    for (size_t i = 0; i < prefix_count; ++i)
        chips[i] *= ratio;
}

} } // namespace hrp::rx
} // namespace openuwb

/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Experimental CMF + PN-despreading fusion for the HRP payload and PHR
 * fields.
 *
 * The legacy metric first computes one complex CMF output on every chip of
 * the field and then correlates the chips of each BPM burst with the BPRF
 * spreading sequence:
 *
 *   y[k]        = sum_q h[q] * rx[win(k) + q]          (h = conj(CIR taps))
 *   metric(s,p) = sum_c a[s,c] * Re(rot * y[base(s)+p+c])
 *
 * where p selects one of the four BPM candidates (two hops x two BPM halves):
 *
 *   p = 0  -> hop 0, BPM half 0
 *   p = 1  -> hop 0, BPM half 1
 *   p = 2  -> hop 1, BPM half 0
 *   p = 3  -> hop 1, BPM half 1
 *
 * Both hops and both BPM halves use the SAME spreading segment
 * a[s, 0..burst-1] (bprf_demod() uses `sp[c]` for all four candidates).
 * Exchanging the two sums gives a finite per-symbol template
 *
 *   t[m] = sum_{q + spc*c = m} h[q] * a[s,c],   m = 0 .. len-1
 *   M(s,p) = sum_m t[m] * rx[base(s) + p_offset + m]
 *
 * with len = tap_count + spc * (chips_per_burst - 1).  One template replaces
 * the per-chip FIR plus the burst despread.  Two geometries are provided:
 *
 *   payload   8 chips/burst, 64 chips/symbol, PN scrambler offset 1344,
 *             candidates at chip offsets {0, 32, 8, 40}; 38 taps give the
 *             52-point template of the verified payload fast path.
 *   PHR      64 chips/burst, 512 chips/symbol, PN scrambler offset 0,
 *             candidates at chip offsets {0, 256, 64, 320}; 38 taps give a
 *             164-point template.
 *
 * correlate_payload() and correlate_phr() are thin wrappers over the generic
 * correlate_field().  The payload wrapper keeps the original 52-point fixed
 * kernel and arithmetic order bit-for-bit; other template lengths use a
 * bounds-safe AVX2/FMA dot with a scalar tail.  A common positive
 * normalization scale (the legacy global max|soft|) cancels in the hard BPM
 * decision, so this kernel deliberately returns unnormalized metrics; the
 * caller may apply any positive scale.  Phase rotation and NS-SFD polarity
 * are applied here because the sign of g1 depends on them.
 *
 * This header is pure math: no GNU Radio block, no allocation inside the
 * symbol loop (Scratch owns the template buffer), and no fake/known packet
 * metadata.  Fractional chip grids, RAKE and bypass are rejected by the core
 * integration and keep the legacy path.  Any candidate window that is not
 * fully readable is rejected; the caller retries the legacy stream once and
 * the fused path must not silently truncate a field or zero-pad its tail.
 */



#include <openuwb/dsp/cir_fir_simd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace openuwb {
namespace hrp { namespace rx {
namespace rxfusion {

// Length in complex samples of one fused template:
//   tap_count + samples_per_chip * (chips_per_burst - 1).
inline size_t template_length(size_t tap_count,
                              size_t samples_per_chip,
                              size_t chips_per_burst)
{
    return tap_count + samples_per_chip * (chips_per_burst - 1);
}

// Template construction for one symbol:
//   t[q + samples_per_chip * c] += pn[c] * h[q].
// `pn` points at chips_per_burst spreading chips.  h is the pre-conjugated
// CMF vector (the same `h_conj` used by stage_cir_softchips).
inline void build_template_geometry(std::complex<float>* out,
                                    const std::complex<float>* h,
                                    size_t tap_count,
                                    const int8_t* pn,
                                    size_t chips_per_burst,
                                    size_t samples_per_chip)
{
    const size_t len =
        template_length(tap_count, samples_per_chip, chips_per_burst);
    std::fill(out, out + len, std::complex<float>(0.0f, 0.0f));
#if UWB_CIR_FIR_HAVE_AVX2
    const float* hp = reinterpret_cast<const float*>(h);
    const size_t floats = 2 * tap_count;
    for (size_t c = 0; c < chips_per_burst; ++c) {
        const float sign = (pn[c] < 0) ? -1.0f : 1.0f;
        float* dp = reinterpret_cast<float*>(out + samples_per_chip * c);
        const __m256 vsign = _mm256_set1_ps(sign);
        size_t k = 0;
        for (; k + 8 <= floats; k += 8) {
            const __m256 hv = _mm256_loadu_ps(hp + k);
            const __m256 dv = _mm256_loadu_ps(dp + k);
            _mm256_storeu_ps(dp + k, _mm256_fmadd_ps(vsign, hv, dv));
        }
        for (; k < floats; ++k)
            dp[k] += sign * hp[k];
    }
#else
    for (size_t c = 0; c < chips_per_burst; ++c) {
        const float sign = (pn[c] < 0) ? -1.0f : 1.0f;
        std::complex<float>* dst = out + samples_per_chip * c;
        for (size_t q = 0; q < tap_count; ++q)
            dst[q] += sign * h[q];
    }
#endif
}

// Payload wrapper: eight spreading chips per burst, spc = 2.
inline void build_template(std::complex<float>* out,
                           const std::complex<float>* h,
                           size_t tap_count,
                           const int8_t* pn)
{
    build_template_geometry(out, h, tap_count, pn, kChipsPerBurst,
                            kSamplesPerChip);
}

// Fixed 52-tap complex dot for the production 38-tap CMF (38 + 7*2).
// The template starts at an arbitrary (possibly unaligned) address.
inline std::complex<float>
dot_fixed52(const std::complex<float>* rx_win,
            const std::complex<float>* taps)
{
#if UWB_CIR_FIR_HAVE_AVX2
    const float* xp = reinterpret_cast<const float*>(rx_win);
    const float* hp = reinterpret_cast<const float*>(taps);
    __m256 acc0 = cir_fir::cir_fir_avx2_group4(xp, hp, 0);
    __m256 acc1 = cir_fir::cir_fir_avx2_group4(xp, hp, 8);
    acc0 = _mm256_add_ps(acc0, cir_fir::cir_fir_avx2_group4(xp, hp, 16));
    acc1 = _mm256_add_ps(acc1, cir_fir::cir_fir_avx2_group4(xp, hp, 24));
    acc0 = _mm256_add_ps(acc0, cir_fir::cir_fir_avx2_group4(xp, hp, 32));
    acc1 = _mm256_add_ps(acc1, cir_fir::cir_fir_avx2_group4(xp, hp, 40));
    acc0 = _mm256_add_ps(acc0, cir_fir::cir_fir_avx2_group4(xp, hp, 48));
    acc1 = _mm256_add_ps(acc1, cir_fir::cir_fir_avx2_group4(xp, hp, 56));
    acc0 = _mm256_add_ps(acc0, cir_fir::cir_fir_avx2_group4(xp, hp, 64));
    acc1 = _mm256_add_ps(acc1, cir_fir::cir_fir_avx2_group4(xp, hp, 72));
    acc0 = _mm256_add_ps(acc0, cir_fir::cir_fir_avx2_group4(xp, hp, 80));
    acc1 = _mm256_add_ps(acc1, cir_fir::cir_fir_avx2_group4(xp, hp, 88));
    acc0 = _mm256_add_ps(acc0, cir_fir::cir_fir_avx2_group4(xp, hp, 96));
    const __m256 acc = _mm256_add_ps(acc0, acc1);
    const __m128 lo = _mm256_castps256_ps128(acc);
    const __m128 hi = _mm256_extractf128_ps(acc, 1);
    const __m128 s = _mm_add_ps(lo, hi);
    const __m128 s2 = _mm_add_ps(s, _mm_movehl_ps(s, s));
    return std::complex<float>(_mm_cvtss_f32(s2),
                               _mm_cvtss_f32(_mm_shuffle_ps(s2, s2, 1)));
#else
    return cir_fir::dot_multi_acc8(rx_win, taps, 52);
#endif
}

// Generic complex dot for a template of `len` complex values.  Full groups of
// four complex samples use the AVX2/FMA kernel with two accumulators; the
// remaining 0..3 complex samples use a scalar tail.  Only indices below `len`
// are ever loaded, so a template tail never overreads the IQ window.
inline std::complex<float>
dot_generic(const std::complex<float>* rx_win,
            const std::complex<float>* taps,
            size_t len)
{
#if UWB_CIR_FIR_HAVE_AVX2
    const float* xp = reinterpret_cast<const float*>(rx_win);
    const float* hp = reinterpret_cast<const float*>(taps);
    const size_t groups = len / 4;
    __m256 acc0 = _mm256_setzero_ps();
    __m256 acc1 = _mm256_setzero_ps();
    size_t g = 0;
    // Two groups (8 complex) per iteration; both offsets stay below `groups`.
    for (; g + 2 <= groups; g += 2) {
        acc0 = _mm256_add_ps(
            acc0, cir_fir::cir_fir_avx2_group4(
                      xp, hp, static_cast<int>(8 * g)));
        acc1 = _mm256_add_ps(
            acc1, cir_fir::cir_fir_avx2_group4(
                      xp, hp, static_cast<int>(8 * (g + 1))));
    }
    for (; g < groups; ++g)
        acc0 = _mm256_add_ps(
            acc0, cir_fir::cir_fir_avx2_group4(
                      xp, hp, static_cast<int>(8 * g)));

    const __m256 acc = _mm256_add_ps(acc0, acc1);
    const __m128 lo = _mm256_castps256_ps128(acc);
    const __m128 hi = _mm256_extractf128_ps(acc, 1);
    const __m128 s = _mm_add_ps(lo, hi);
    const __m128 s2 = _mm_add_ps(s, _mm_movehl_ps(s, s));
    float re = _mm_cvtss_f32(s2);
    float im = _mm_cvtss_f32(_mm_shuffle_ps(s2, s2, 1));
    // Scalar tail: no speculative load past len.
    for (size_t i = 4 * groups; i < len; ++i) {
        re += rx_win[i].real() * taps[i].real() -
              rx_win[i].imag() * taps[i].imag();
        im += rx_win[i].real() * taps[i].imag() +
              rx_win[i].imag() * taps[i].real();
    }
    return std::complex<float>(re, im);
#else
    return cir_fir::dot_multi_acc8(rx_win, taps, len);
#endif
}

inline std::complex<float>
dot_template(const std::complex<float>* rx_win,
             const std::complex<float>* taps,
             size_t len)
{
    if (len == 52)
        return dot_fixed52(rx_win, taps);
    return dot_generic(rx_win, taps, len);
}

// ---------------------------------------------------------------------------
// Exact-CFO fused payload helpers.
// ---------------------------------------------------------------------------

// Reject any spreading chip outside {+1,-1}.  A zero must never be silently
// treated as +1, so this check is kept even though production callers derive
// the stream from prepare_fused_payload_pn().  Vectorised over 32 chips; the
// scan is O(symbols*8) bytes and negligible next to the correlation.
inline bool pn_stream_is_pm1(const int8_t* pn, size_t count)
{
#if UWB_CIR_FIR_HAVE_AVX2
    const __m256i one = _mm256_set1_epi8(1);
    const __m256i minus_one = _mm256_set1_epi8(-1);
    size_t i = 0;
    for (; i + 32 <= count; i += 32) {
        const __m256i v =
            _mm256_loadu_si256(reinterpret_cast<const __m256i*>(pn + i));
        const __m256i ok = _mm256_or_si256(_mm256_cmpeq_epi8(v, one),
                                           _mm256_cmpeq_epi8(v, minus_one));
        if (_mm256_movemask_epi8(ok) != -1)
            return false;
    }
    for (; i < count; ++i) {
        if (pn[i] != 1 && pn[i] != -1)
            return false;
    }
    return true;
#else
    for (size_t i = 0; i < count; ++i) {
        if (pn[i] != 1 && pn[i] != -1)
            return false;
    }
    return true;
#endif
}

// dst[q] += (wr + j*wi) * src[q] for q < count.
inline void accumulate_scaled_complex(std::complex<float>* dst,
                                      const std::complex<float>* src,
                                      size_t count,
                                      float wr,
                                      float wi)
{
#if UWB_CIR_FIR_HAVE_AVX2
    const float* sp = reinterpret_cast<const float*>(src);
    float* dp = reinterpret_cast<float*>(dst);
    const __m256 wre = _mm256_set1_ps(wr);
    const __m256 wim = _mm256_set1_ps(wi);
    size_t q = 0;
    for (; q + 4 <= count; q += 4) {
        const __m256 h = _mm256_loadu_ps(sp + 2 * q);
        // [wr*hr - wi*hi, wr*hi + wi*hr, ...]
        const __m256 prod =
            _mm256_fmaddsub_ps(wre, h,
                               _mm256_mul_ps(wim, _mm256_permute_ps(h, 0xB1)));
        _mm256_storeu_ps(dp + 2 * q,
                         _mm256_add_ps(_mm256_loadu_ps(dp + 2 * q), prod));
    }
    for (; q < count; ++q) {
        const float sr = src[q].real();
        const float si = src[q].imag();
        dst[q] += std::complex<float>(wr * sr - wi * si, wr * si + wi * sr);
    }
#else
    for (size_t q = 0; q < count; ++q) {
        const float sr = src[q].real();
        const float si = src[q].imag();
        dst[q] += std::complex<float>(wr * sr - wi * si, wr * si + wi * sr);
    }
#endif
}

// dst[q] = (wr + j*wi) * src[q] for q < count.  dst may not alias src.
inline void scale_complex_copy(std::complex<float>* dst,
                               const std::complex<float>* src,
                               size_t count,
                               float wr,
                               float wi)
{
#if UWB_CIR_FIR_HAVE_AVX2
    const float* sp = reinterpret_cast<const float*>(src);
    float* dp = reinterpret_cast<float*>(dst);
    const __m256 wre = _mm256_set1_ps(wr);
    const __m256 wim = _mm256_set1_ps(wi);
    size_t q = 0;
    for (; q + 4 <= count; q += 4) {
        const __m256 h = _mm256_loadu_ps(sp + 2 * q);
        _mm256_storeu_ps(dp + 2 * q,
                         _mm256_fmaddsub_ps(
                             wre, h,
                             _mm256_mul_ps(wim, _mm256_permute_ps(h, 0xB1))));
    }
    for (; q < count; ++q) {
        const float sr = src[q].real();
        const float si = src[q].imag();
        dst[q] = std::complex<float>(wr * sr - wi * si, wr * si + wi * sr);
    }
#else
    for (size_t q = 0; q < count; ++q) {
        const float sr = src[q].real();
        const float si = src[q].imag();
        dst[q] = std::complex<float>(wr * sr - wi * si, wr * si + wi * sr);
    }
#endif
}

// h_w[q] = h[q] * exp(-j*w*q) and chip_phase[c] = exp(-j*w*2c), c = 0..7.
// Both ramps are accumulated in double and rounded once to float.
inline void build_fused_tap_ramp(std::complex<float>* h_w,
                                 const std::complex<float>* h,
                                 size_t tap_count,
                                 double w,
                                 std::complex<float>* chip_phase)
{
    if (w == 0.0) {
        for (size_t q = 0; q < tap_count; ++q)
            h_w[q] = h[q];
        for (size_t c = 0; c < 8; ++c)
            chip_phase[c] = std::complex<float>(1.0f, 0.0f);
        return;
    }
    const std::complex<double> h_step(std::cos(w), -std::sin(w));
    std::complex<double> hp(1.0, 0.0);
    for (size_t q = 0; q < tap_count; ++q) {
        const double re = static_cast<double>(h[q].real());
        const double im = static_cast<double>(h[q].imag());
        h_w[q] = std::complex<float>(
            static_cast<float>(re * hp.real() - im * hp.imag()),
            static_cast<float>(re * hp.imag() + im * hp.real()));
        hp *= h_step;
    }
    const std::complex<double> c_step(std::cos(2.0 * w), -std::sin(2.0 * w));
    std::complex<double> cp(1.0, 0.0);
    for (size_t c = 0; c < 8; ++c) {
        chip_phase[c] = std::complex<float>(static_cast<float>(cp.real()),
                                            static_cast<float>(cp.imag()));
        cp *= c_step;
    }
}

// Build the 8 lo / 8 hi half templates.  Requires tap_count == kFusedFastTaps
// and h_w/chip_phase from build_fused_tap_ramp().
inline void build_fused_half_lut(std::complex<float>* lut_lo,
                                 std::complex<float>* lut_hi,
                                 const std::complex<float>* h_w,
                                 const std::complex<float>* chip_phase)
{
    constexpr size_t kHalfChips = kChipsPerBurst / 2; // 4
    for (size_t k = 0; k < kFusedHalfTemplates; ++k) {
        std::complex<float>* bl = lut_lo + k * kFusedHalfSpan;
        std::fill(bl, bl + kFusedHalfSpan, std::complex<float>(0.0f, 0.0f));
        for (size_t c = 0; c < kHalfChips; ++c) {
            // Pattern k: chip 0 is +1, bit (c-1) flips chip c.
            const bool flip = (c != 0) && (((k >> (c - 1)) & 1u) != 0);
            const float s = flip ? -1.0f : 1.0f;
            accumulate_scaled_complex(bl + 2 * c, h_w, kFusedFastTaps,
                                      s * chip_phase[c].real(),
                                      s * chip_phase[c].imag());
        }
    }
    // Upper half: same patterns, advanced 8 samples, phase exp(-j*w*8).
    const std::complex<float> hi_phase = chip_phase[kHalfChips];
    for (size_t k = 0; k < kFusedHalfTemplates; ++k) {
        scale_complex_copy(lut_hi + k * kFusedHalfSpan,
                           lut_lo + k * kFusedHalfSpan, kFusedHalfSpan,
                           hi_phase.real(), hi_phase.imag());
    }
}

// tpl[0..51] for one payload symbol from the two half-template indices.
// Signs are exactly +/-1, so they are applied as a sign-bit XOR.
inline void build_fused_symbol_template(std::complex<float>* tpl,
                                        const std::complex<float>* lut_lo,
                                        const std::complex<float>* lut_hi,
                                        size_t idx_lo,
                                        float sign_lo,
                                        size_t idx_hi,
                                        float sign_hi)
{
    const std::complex<float>* lo = lut_lo + idx_lo * kFusedHalfSpan;
    const std::complex<float>* hi = lut_hi + idx_hi * kFusedHalfSpan;
#if UWB_CIR_FIR_HAVE_AVX2
    const __m256 mlo = (sign_lo < 0.0f) ? _mm256_set1_ps(-0.0f)
                                        : _mm256_setzero_ps();
    const __m256 mhi = (sign_hi < 0.0f) ? _mm256_set1_ps(-0.0f)
                                        : _mm256_setzero_ps();
    const float* lop = reinterpret_cast<const float*>(lo);
    const float* hip = reinterpret_cast<const float*>(hi);
    float* tp = reinterpret_cast<float*>(tpl);
    // 0..7 from lo (2 vectors of 4 complex).
    for (size_t v = 0; v < 2; ++v)
        _mm256_storeu_ps(tp + 8 * v,
                         _mm256_xor_ps(_mm256_loadu_ps(lop + 8 * v), mlo));
    // 8..43: lo[8..43] + hi[0..35] (9 vectors).
    for (size_t v = 0; v < 9; ++v)
        _mm256_storeu_ps(
            tp + 16 + 8 * v,
            _mm256_add_ps(_mm256_xor_ps(_mm256_loadu_ps(lop + 16 + 8 * v), mlo),
                          _mm256_xor_ps(_mm256_loadu_ps(hip + 8 * v), mhi)));
    // 44..51 from hi[36..43] (2 vectors).
    for (size_t v = 0; v < 2; ++v)
        _mm256_storeu_ps(tp + 88 + 8 * v,
                         _mm256_xor_ps(_mm256_loadu_ps(hip + 72 + 8 * v), mhi));
#else
    for (size_t u = 0; u < 8; ++u)
        tpl[u] = lo[u] * sign_lo;
    for (size_t u = 8; u < kFusedHalfSpan; ++u)
        tpl[u] = lo[u] * sign_lo + hi[u - 8] * sign_hi;
    for (size_t u = kFusedHalfSpan; u < kFusedFastLen; ++u)
        tpl[u] = hi[u - 8] * sign_hi;
#endif
}

#if UWB_CIR_FIR_HAVE_AVX2
// One complex MAC of four samples against a shared template group.
inline void fused_mac_group(const float* xp,
                            int off,
                            __m256 ht,
                            __m256 hsw,
                            __m256& acc)
{
    const __m256 x = _mm256_loadu_ps(xp + off);
    const __m256 t = _mm256_mul_ps(_mm256_movehdup_ps(x), hsw);
    acc = _mm256_add_ps(acc, _mm256_fmaddsub_ps(_mm256_moveldup_ps(x), ht, t));
}

inline std::complex<float> fused_hsum4(__m256 acc)
{
    const __m128 lo = _mm256_castps256_ps128(acc);
    const __m128 hi = _mm256_extractf128_ps(acc, 1);
    const __m128 s = _mm_add_ps(lo, hi);
    const __m128 s2 = _mm_add_ps(s, _mm_movehl_ps(s, s));
    return std::complex<float>(_mm_cvtss_f32(s2),
                               _mm_cvtss_f32(_mm_shuffle_ps(s2, s2, 1)));
}
#endif

// Four candidates sharing one 52-point template.  52 complex = 13 groups of
// four with no scalar tail; the template group is loaded once per iteration
// and reused by all four windows (two accumulators each to hide FMA latency).
inline void dot4_shared_fixed52(const std::complex<float>* x0,
                                const std::complex<float>* x1,
                                const std::complex<float>* x2,
                                const std::complex<float>* x3,
                                const std::complex<float>* tpl,
                                std::complex<float>* m)
{
#if UWB_CIR_FIR_HAVE_AVX2
    const float* hp = reinterpret_cast<const float*>(tpl);
    const float* xp0 = reinterpret_cast<const float*>(x0);
    const float* xp1 = reinterpret_cast<const float*>(x1);
    const float* xp2 = reinterpret_cast<const float*>(x2);
    const float* xp3 = reinterpret_cast<const float*>(x3);
    const __m256 zero = _mm256_setzero_ps();
    __m256 a0 = zero, a1 = zero, a2 = zero, a3 = zero;
    __m256 b0 = zero, b1 = zero, b2 = zero, b3 = zero;
    for (int g = 0; g < 12; g += 2) {
        const int o0 = 8 * g;
        const int o1 = o0 + 8;
        const __m256 ht0 = _mm256_loadu_ps(hp + o0);
        const __m256 hs0 = _mm256_permute_ps(ht0, 0xB1);
        fused_mac_group(xp0, o0, ht0, hs0, a0);
        fused_mac_group(xp1, o0, ht0, hs0, a1);
        fused_mac_group(xp2, o0, ht0, hs0, a2);
        fused_mac_group(xp3, o0, ht0, hs0, a3);
        const __m256 ht1 = _mm256_loadu_ps(hp + o1);
        const __m256 hs1 = _mm256_permute_ps(ht1, 0xB1);
        fused_mac_group(xp0, o1, ht1, hs1, b0);
        fused_mac_group(xp1, o1, ht1, hs1, b1);
        fused_mac_group(xp2, o1, ht1, hs1, b2);
        fused_mac_group(xp3, o1, ht1, hs1, b3);
    }
    {
        const int o = 96; // group 12 of 13
        const __m256 ht = _mm256_loadu_ps(hp + o);
        const __m256 hs = _mm256_permute_ps(ht, 0xB1);
        fused_mac_group(xp0, o, ht, hs, a0);
        fused_mac_group(xp1, o, ht, hs, a1);
        fused_mac_group(xp2, o, ht, hs, a2);
        fused_mac_group(xp3, o, ht, hs, a3);
    }
    m[0] = fused_hsum4(_mm256_add_ps(a0, b0));
    m[1] = fused_hsum4(_mm256_add_ps(a1, b1));
    m[2] = fused_hsum4(_mm256_add_ps(a2, b2));
    m[3] = fused_hsum4(_mm256_add_ps(a3, b3));
#else
    m[0] = cir_fir::dot_multi_acc8(x0, tpl, kFusedFastLen);
    m[1] = cir_fir::dot_multi_acc8(x1, tpl, kFusedFastLen);
    m[2] = cir_fir::dot_multi_acc8(x2, tpl, kFusedFastLen);
    m[3] = cir_fir::dot_multi_acc8(x3, tpl, kFusedFastLen);
#endif
}

// Two candidates sharing one 52-point template (known-hop payload kernel).
// Same 13 groups of four complex and the same even/odd two-chain reduction as
// dot4_shared_fixed52(), so each output follows the arithmetic path of the
// corresponding column in the 4-candidate kernel and only the two windows
// actually needed are read.  The template group is loaded once per iteration
// and feeds both candidates.  Non-AVX2 platforms fall back to the scalar
// multi-accumulator dot.
inline void dot2_shared_fixed52(const std::complex<float>* x0,
                                const std::complex<float>* x1,
                                const std::complex<float>* tpl,
                                std::complex<float> out[2])
{
#if UWB_CIR_FIR_HAVE_AVX2
    const float* hp = reinterpret_cast<const float*>(tpl);
    const float* xp0 = reinterpret_cast<const float*>(x0);
    const float* xp1 = reinterpret_cast<const float*>(x1);
    const __m256 zero = _mm256_setzero_ps();
    __m256 a0 = zero, a1 = zero;
    __m256 b0 = zero, b1 = zero;
    for (int g = 0; g < 12; g += 2) {
        const int o0 = 8 * g;
        const int o1 = o0 + 8;
        const __m256 ht0 = _mm256_loadu_ps(hp + o0);
        const __m256 hs0 = _mm256_permute_ps(ht0, 0xB1);
        fused_mac_group(xp0, o0, ht0, hs0, a0);
        fused_mac_group(xp1, o0, ht0, hs0, a1);
        const __m256 ht1 = _mm256_loadu_ps(hp + o1);
        const __m256 hs1 = _mm256_permute_ps(ht1, 0xB1);
        fused_mac_group(xp0, o1, ht1, hs1, b0);
        fused_mac_group(xp1, o1, ht1, hs1, b1);
    }
    {
        const int o = 96; // group 12 of 13
        const __m256 ht = _mm256_loadu_ps(hp + o);
        const __m256 hs = _mm256_permute_ps(ht, 0xB1);
        fused_mac_group(xp0, o, ht, hs, a0);
        fused_mac_group(xp1, o, ht, hs, a1);
    }
    out[0] = fused_hsum4(_mm256_add_ps(a0, b0));
    out[1] = fused_hsum4(_mm256_add_ps(a1, b1));
#else
    out[0] = cir_fir::dot_multi_acc8(x0, tpl, kFusedFastLen);
    out[1] = cir_fir::dot_multi_acc8(x1, tpl, kFusedFastLen);
#endif
}

// Generic-length shared-template 2-window complex dot (used by fused PHR where
// `len` varies with CIR tap count).  Loads each 4-complex template group once
// and feeds both candidate windows.
inline void dot2_shared_generic(const std::complex<float>* x0,
                                const std::complex<float>* x1,
                                const std::complex<float>* tpl,
                                size_t len,
                                std::complex<float> out[2])
{
    if (len == kFusedFastLen) {
        dot2_shared_fixed52(x0, x1, tpl, out);
        return;
    }
#if UWB_CIR_FIR_HAVE_AVX2
    const float* hp = reinterpret_cast<const float*>(tpl);
    const float* xp0 = reinterpret_cast<const float*>(x0);
    const float* xp1 = reinterpret_cast<const float*>(x1);
    const size_t groups = len / 4;
    const __m256 zero = _mm256_setzero_ps();
    __m256 a0 = zero, a1 = zero;
    __m256 b0 = zero, b1 = zero;
    size_t g = 0;
    for (; g + 2 <= groups; g += 2) {
        const int o0 = static_cast<int>(8 * g);
        const int o1 = o0 + 8;
        const __m256 ht0 = _mm256_loadu_ps(hp + o0);
        const __m256 hs0 = _mm256_permute_ps(ht0, 0xB1);
        fused_mac_group(xp0, o0, ht0, hs0, a0);
        fused_mac_group(xp1, o0, ht0, hs0, a1);
        const __m256 ht1 = _mm256_loadu_ps(hp + o1);
        const __m256 hs1 = _mm256_permute_ps(ht1, 0xB1);
        fused_mac_group(xp0, o1, ht1, hs1, b0);
        fused_mac_group(xp1, o1, ht1, hs1, b1);
    }
    for (; g < groups; ++g) {
        const int o = static_cast<int>(8 * g);
        const __m256 ht = _mm256_loadu_ps(hp + o);
        const __m256 hs = _mm256_permute_ps(ht, 0xB1);
        fused_mac_group(xp0, o, ht, hs, a0);
        fused_mac_group(xp1, o, ht, hs, a1);
    }
    std::complex<float> r0 = fused_hsum4(_mm256_add_ps(a0, b0));
    std::complex<float> r1 = fused_hsum4(_mm256_add_ps(a1, b1));
    for (size_t i = 4 * groups; i < len; ++i) {
        const float hr = tpl[i].real();
        const float hi = tpl[i].imag();
        r0 += std::complex<float>(x0[i].real() * hr - x0[i].imag() * hi,
                                  x0[i].real() * hi + x0[i].imag() * hr);
        r1 += std::complex<float>(x1[i].real() * hr - x1[i].imag() * hi,
                                  x1[i].real() * hi + x1[i].imag() * hr);
    }
    out[0] = r0;
    out[1] = r1;
#else
    out[0] = cir_fir::dot_multi_acc8(x0, tpl, len);
    out[1] = cir_fir::dot_multi_acc8(x1, tpl, len);
#endif
}

// Window-origin and length validation shared by the payload kernels.  Mirrors
// correlate_field()'s uint64 bounds logic exactly: symbol 0 starts at `base0`,
// the furthest candidate window must end at or before sample n-1.
inline bool payload_window_bounds(size_t n,
                                  size_t tap_count,
                                  int64_t chip_start,
                                  size_t samples_per_chip,
                                  int64_t payload_start,
                                  size_t symbols,
                                  int64_t& base0,
                                  size_t& len)
{
    if (tap_count == 0 || tap_count > kMaxTapCount)
        return false;
    if (samples_per_chip != kSamplesPerChip)
        return false;
    if (chip_start < 0 || payload_start < 0 || symbols == 0)
        return false;
    if (symbols > (static_cast<size_t>(1) << 20))
        return false;
    const int64_t spc = static_cast<int64_t>(samples_per_chip);
    if (payload_start >
        (std::numeric_limits<int64_t>::max() - chip_start) / spc)
        return false;
    const int64_t window0 = chip_start + payload_start * spc;
    base0 = window0 - static_cast<int64_t>(tap_count) + 1;
    if (base0 < 0)
        return false;
    len = template_length(tap_count, samples_per_chip, kChipsPerBurst);
    int64_t max_candidate_offset = 0;
    for (size_t p = 0; p < kCandidateCount; ++p) {
        if (static_cast<int64_t>(kCandidateChipOffset[p]) > max_candidate_offset)
            max_candidate_offset =
                static_cast<int64_t>(kCandidateChipOffset[p]);
    }
    const int64_t last_start_chip =
        static_cast<int64_t>(symbols - 1) *
            static_cast<int64_t>(kChipsPerSymbol) +
        max_candidate_offset;
    const uint64_t add = static_cast<uint64_t>(last_start_chip) *
                             static_cast<uint64_t>(spc) +
                         static_cast<uint64_t>(len) - 1;
    const uint64_t last = static_cast<uint64_t>(base0) + add;
    if (last < static_cast<uint64_t>(base0) || last >= static_cast<uint64_t>(n))
        return false;
    return true;
}

// Copies src[0..tap_count) into dst[0..tap_count) and zeroes noise-only taps
// below an adaptive floor estimated from the weakest half of the taps,
// always retaining at least `min_keep` strongest taps.  Fail-open: non-finite
// or all-zero input is copied verbatim.
void denoise_cir_taps(const std::complex<float>* src,
                      size_t tap_count,
                      std::complex<float>* dst,
                      float sigma_mult = 6.0f,
                      size_t min_keep = 4);

// Correlate all `symbols` symbols of one field against the fused templates.
//
// Inputs:
//   rx                 CFO-compensated IQ, 0-based window coordinates
//   n                  number of readable samples in rx
//   fir_taps           h[q] = conj(normalized CIR values), tap_count entries
//   chip_start         chip-stream origin: sample of chip 0 (preamble_start +
//                      tap_count - cir_pre_samples - 1)
//   samples_per_chip   must be kSamplesPerChip (integer grid only)
//   field_start        chip index of the first symbol of this field
//   pn                 spreading stream, indexed pn[s*chips_per_burst + c]
//   symbols            number of symbols to correlate
//   geometry           burst/symbol lengths and the four candidate offsets
//   polarity           NS-SFD polarity (+1/-1)
//   rot                frozen prefix phase rotation (exp(-j*arg(gain)))
//
// Returns false, leaving Metrics unspecified, if the geometry is unsupported
// or any candidate window is not fully readable.  The caller retries the
// legacy full stream once; the fused path must not silently truncate a field
// or zero-pad its tail.
bool correlate_field(const std::complex<float>* rx,
                     size_t n,
                     const std::complex<float>* fir_taps,
                     size_t tap_count,
                     int64_t chip_start,
                     size_t samples_per_chip,
                     int64_t field_start,
                     const int8_t* pn,
                     size_t symbols,
                     const Geometry& geometry,
                     int8_t polarity,
                     std::complex<float> rot,
                     Metrics& out,
                     Scratch& scratch,
                     Timings* timings = nullptr);

// Payload wrapper.  Signature and arithmetic are unchanged from the verified
// payload fast path: 8 chips/burst, 64 chips/symbol, PN scrambler offset
// 1344, four candidates {0, 32, 8, 40} and the 52-point fixed dot for 38
// taps.
bool correlate_payload(const std::complex<float>* rx,
                       size_t n,
                       const std::complex<float>* fir_taps,
                       size_t tap_count,
                       int64_t chip_start,
                       size_t samples_per_chip,
                       int64_t payload_start,
                       const int8_t* pn,
                       size_t symbols,
                       int8_t polarity,
                       std::complex<float> rot,
                       Metrics& out,
                       Scratch& scratch,
                       Timings* timings = nullptr);

// PHR wrapper: 21 symbols of 64 chips/burst and 512 chips/symbol starting at
// `phr_start` (sfd_end_chip + 1), PN scrambler offset 0.
bool correlate_phr(const std::complex<float>* rx,
                   size_t n,
                   const std::complex<float>* fir_taps,
                   size_t tap_count,
                   int64_t chip_start,
                   size_t samples_per_chip,
                   int64_t phr_start,
                   const int8_t* pn,
                   int8_t polarity,
                   std::complex<float> rot,
                   Metrics& out,
                   Scratch& scratch,
                   Timings* timings = nullptr);

// Exact-CFO fused payload correlation.
//
// Mathematical contract (no approximation): the result is identical to
// derotating the raw buffer first,
//     rx_derot[i] = rx_raw[i] * exp(-j*cfo_w_rad*i),
// and then calling correlate_payload(rx_derot, ...).  Factoring the phase out
// of each window,
//     M(s,p) = exp(-j*w*win(s,p)) * sum_m tpl_w[m] * rx_raw[win(s,p) + m],
// with tpl_w[m] = exp(-j*w*m) * t[m] = sum_c pn[c] * exp(-j*w*2c) * h_w[m-2c]
// and h_w[q] = h[q]*exp(-j*w*q).  The window phase uses a double-precision
// symbol ramp re-anchored every kFusedPhaseAnchor symbols; the four candidate
// offsets contribute four per-packet constants.  38 taps take the 8+8
// half-template LUT and the four-way shared-template AVX2 kernel; any other
// tap count builds the exact per-symbol template and uses dot_generic().
//
// `cfo_w_rad == 0.0` means no derotation (no trig calls at all).  `write_complex
// == false` skips the diagnostic complex buffer entirely; signed_value is
// always written in full.  `validate_pn` keeps the explicit +/-1 check for QA
// and debug callers; production may set it false because
// prepare_fused_payload_pn() only ever emits +/-1.
bool correlate_payload_fused_cfo_impl(
    const std::complex<float>* rx_raw,
    size_t n,
    const std::complex<float>* fir_taps,
    size_t tap_count,
    int64_t chip_start,
    size_t samples_per_chip,
    int64_t payload_start,
    const int8_t* pn,
    size_t symbols,
    int8_t polarity,
    std::complex<float> rot,
    double cfo_w_rad,
    Metrics& out,
    Scratch& scratch,
    Timings* timings,
    bool write_complex,
    bool validate_pn);

// Production entry: always validates the spreading stream.
bool correlate_payload_fused_cfo(
    const std::complex<float>* rx_raw,
    size_t n,
    const std::complex<float>* fir_taps,
    size_t tap_count,
    int64_t chip_start,
    size_t samples_per_chip,
    int64_t payload_start,
    const int8_t* pn,
    size_t symbols,
    int8_t polarity,
    std::complex<float> rot,
    double cfo_w_rad,
    Metrics& out,
    Scratch& scratch,
    Timings* timings = nullptr,
    bool write_complex = false);

// Reproduce bprf_demod()'s hard decision exactly from the four signed
// metrics.  Hop 0 wins a tie against hop 1; BPM half 0 wins a tie against
// half 1.  g1 is the sign of the selected metric (negative -> 1).
void decide_bpm_impl(const Metrics& metrics,
                     std::vector<int8_t>& g0, std::vector<int8_t>& g1,
                     std::vector<float>* llr0, std::vector<float>* llr1);

void decide_bpm(const Metrics& metrics,
                std::vector<int8_t>& g0,
                std::vector<int8_t>& g1);

// Soft-output twin of decide_bpm().  The hard decisions written to g0/g1 are
// bit-identical to decide_bpm() (same tie rules: hop 0 wins a hop tie, BPM
// half 0 wins a half tie, zero is non-negative), and the LLRs reproduce
// bprf_demod_soft()'s convention exactly on the same four signed metrics:
//
//   llr0[s] = |half0| - |half1|                  > 0 favours g0 = 0
//   llr1[s] = max_c(+m[c]) - max_c(-m[c])        > 0 favours g1 = 0
//
// `llr1` is the exact max-log LLR over all four BPM/hop candidates (rather than
// only the winning half's metric): when the two halves have similar magnitude
// and a noisy half flips sign, taking the global +/- max prevents feeding a
// high-confidence wrong polarity into the CL-3 Viterbi.
//
// Because the fused kernel returns unnormalized metrics (the legacy global
// max|soft| scale cancels in the hard decision), the LLRs are on the same
// arbitrary positive scale as the metrics.  A soft-decision Viterbi only
// needs a consistent scale per packet, so no renormalization is applied here.
void decide_bpm_soft(const Metrics& metrics,
                     std::vector<int8_t>& g0, std::vector<int8_t>& g1,
                     std::vector<float>& llr0, std::vector<float>& llr1);

// ---------------------------------------------------------------------------
// Known-hop 2-candidate kernel + symbol-level DD-PLL.
// ---------------------------------------------------------------------------

// Nearest fractional-phase-bin decomposition with correct floor semantics for
// positions on either side of zero:
//   int_pos + bin/phase_bins  ==  round(pos_samples * phase_bins) / phase_bins
// and the residual is always within +/-0.5/phase_bins of pos_samples.
inline bool decompose_frac_position(double pos_samples,
                                    size_t phase_bins,
                                    int64_t& int_pos,
                                    size_t& bin)
{
    if (phase_bins == 0 || !std::isfinite(pos_samples))
        return false;
    const double bins = static_cast<double>(phase_bins);
    const double scaled = pos_samples * bins;
    if (!std::isfinite(scaled) || std::fabs(scaled) > 9.0e15)
        return false;
    const double rounded = std::floor(scaled + 0.5);
    const int64_t n = static_cast<int64_t>(rounded);
    const int64_t ibins = static_cast<int64_t>(phase_bins);
    int64_t q = n / ibins;
    int64_t r = n % ibins;
    if (r < 0) {
        r += ibins;
        --q;
    }
    int_pos = q;
    bin = static_cast<size_t>(r);
    return true;
}

// exp(-j*theta) for one DD-PLL correction step.  With the default gains
// |theta| <= alpha*1 + max_freq_step ~ 0.13 rad, where the truncated series is
// accurate to better than 1e-8; angles that large never happen on the
// production path but still fall back to libm instead of degrading.
inline std::complex<float> ddpll_rot_neg(float theta)
{
    if (std::fabs(theta) <= 0.25f) {
        const float t2 = theta * theta;
        const float c = 1.0f - t2 * (0.5f - t2 * (1.0f / 24.0f));
        const float s =
            theta * (1.0f - t2 * (1.0f / 6.0f - t2 * (1.0f / 120.0f)));
        return std::complex<float>(c, -s);
    }
    return std::complex<float>(std::cos(theta), -std::sin(theta));
}

// Known-hop exact-CFO payload correlation (D-PHY BPM-BPSK, 6.81 Mb/s).
//
// The hop is fully determined by the spreading stream -- the IEEE 802.15.4-2020
// BPRF BPM hop index is `hop = (pn[8*s] < 0) ? 1 : 0`, the same rule the TX
// uses -- so only the two BPM-half candidates of that hop are correlated:
//
//   half 0: rx_raw[win0 + hop*16]        (8 chips at hop*8)
//   half 1: rx_raw[win0 + hop*16 + 64]   (8 chips at hop*8 + 32)
//
// Both windows share one 52-point template built from the same 8+8 half-LUT as
// correlate_payload_fused_cfo(), and dot2_shared_fixed52() reads each template
// group once, so exactly half the IQ traffic of the 4-candidate kernel is
// issued.  The CFO phase uses the same double symbol ramp re-anchored every
// kFusedPhaseAnchor symbols; the per-symbol hop constant exp(-j*w*hop*16)
// anchors it at the true known-hop window origin `win0 + hop*16`, and half 1
// adds exp(-j*w*64).
//
// `samples_per_chip_actual == 2.0 && frac_cir_bank == nullptr` selects the
// integer fast path.  Otherwise `frac_cir_bank[bin*tap_count + q]` supplies a
// per-fractional-phase CIR bank (`frac_phase_bins` entries): the symbol
// position is `base_d + s*64*spc_actual`, split into an integer sample start
// and a nearest phase bin, and the template is drawn from that bin.  The CFO
// phase anchors to the integer window start on this path.  `bin == 0` must be
// the undistorted CIR so an integer grid with a bank reproduces the fast path.
//
// With `pll_cfg.enable == false` the output is the 4-candidate signed metric of
// the known hop: m0 == signed_value[4*s + 2*hop], m1 ==
// signed_value[4*s + 2*hop + 1] (up to float reduction order).  With the PLL
// enabled, rot_cur starts at `rot` and is driven by the normalized BPSK phase
// error of the stronger half; m0/m1 are the real parts after tracking, which
// is the same quantity a genie phase would produce.  In both cases z0/z1 are
// the raw correlations before rot/polarity/PLL (same basis as
// Metrics::complex_value), and polarity is applied only to m0/m1.
//
// Returns false (without reading outside rx_raw) for any null pointer, illegal
// polarity/CFO/rotation/tap count, non-positive or non-finite sample spacing,
// unsupported fractional request, PN chip outside {+1,-1}, zero symbols, or a
// candidate window that is not fully readable.  The caller keeps the legacy /
// 4-candidate fallback; this entry never truncates or zero-pads a field.
bool correlate_payload_known_hop_fused_cfo(
    const std::complex<float>* rx_raw,
    size_t n,
    const std::complex<float>* fir_taps,
    size_t tap_count,
    int64_t chip_start,
    double samples_per_chip_actual,
    int64_t payload_start,
    const int8_t* pn,
    size_t symbols,
    int8_t polarity,
    std::complex<float> rot,
    double cfo_w_rad,
    const DdPllConfig& pll_cfg,
    Metrics2& out,
    Scratch& scratch,
    Timings* timings,
    bool write_complex,
    const std::complex<float>* frac_cir_bank,
    size_t frac_phase_bins);

// Known-hop 2-candidate PHR correlation (64 chips/burst, 512 chips/symbol).
//
// The PHR hop follows the same rule as the payload (`hop = pn[64*s] < 0`).
// The two BPM-half windows are 64 chips (hop offset) and 64 + 256 chips from
// the symbol start, matching candidates 0/1/2/3 of correlate_phr() for the
// known hop.  Only 21 symbols are processed, so the template is built per
// symbol instead of being LUT-cached; m0/m1 are the signed real parts, and z0/
// z1 are ALWAYS filled because Wave 2 needs the 21 complex pilot values for
// PHR frequency/phase refinement and biorthogonal decoding.
bool correlate_phr_known_hop(const std::complex<float>* rx,
                             size_t n,
                             const std::complex<float>* fir_taps,
                             size_t tap_count,
                             int64_t chip_start,
                             size_t samples_per_chip,
                             int64_t phr_start,
                             const int8_t* pn,
                             int8_t polarity,
                             std::complex<float> rot,
                             Metrics2& out,
                             Scratch& scratch,
                             Timings* timings = nullptr);

} // namespace rxfusion
} } // namespace hrp::rx
} // namespace openuwb

/* -*- c++ -*- */
/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Diagnostic-only replay of the legacy soft-chip FIR, segmented at decoded
 * field boundaries.  The production stage_cir_softchips() times the complete
 * FIR as one block.  Once the PHR/payload boundaries are known, this helper
 * replays the same kernels over disjoint OUTPUT-chip ranges:
 *
 *   preamble [0, sfd_start)
 *   SFD      [sfd_start, phr_start)
 *   PHR      [phr_start, payload_start)
 *   payload  [payload_start, payload_end)
 *   extra    [payload_end, total_chips)
 *
 * Each output chip belongs to exactly one segment; overlapping input halos are
 * not counted twice.  This is an independent diagnostic measurement, not a
 * production-accurate per-field attribution, and it must be run outside formal
 * timing comparisons.  No per-chip clock calls are made.
 */


#include <openuwb/dsp/cir_fir_simd.h>
#include <openuwb/phy/hrp/rx/demod_result.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace openuwb {
namespace hrp { namespace rx {
namespace detail {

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

inline bool diagnose_softchip_fir_segments(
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
    SoftFirSegments& out)
{
    out = SoftFirSegments{};
    if (!rx || !fir_taps || tap_count == 0 || tap_count > 64 ||
        chip_start < 0 || total_chips == 0 ||
        !(samples_per_chip > 0.0) || !std::isfinite(samples_per_chip) ||
        !ns_sfd.ok || ns_sfd.sfd_start_chip < 0 ||
        ns_sfd.sfd_end_chip < 0 || !phr.ok)
        return false;

    const int64_t phr_start = ns_sfd.sfd_end_chip + 1;
    const int64_t payload_start =
        phr_start + static_cast<int64_t>(rxfusion::kPhrSymbols) *
                        static_cast<int64_t>(rxfusion::kPhrChipsPerSymbol);
    if (phr_start < 0 || payload_start < 0)
        return false;
    const int64_t payload_end =
        payload_start + static_cast<int64_t>(payload_symbols) *
                            static_cast<int64_t>(rxfusion::kChipsPerSymbol);
    if (payload_end < payload_start)
        return false;

    const int64_t total = static_cast<int64_t>(total_chips);
    auto clip = [&](int64_t value) {
        return std::min<int64_t>(total, std::max<int64_t>(0, value));
    };
    const int64_t b1 = clip(ns_sfd.sfd_start_chip);
    const int64_t b2 = std::max(b1, clip(phr_start));
    const int64_t b3 = std::max(b2, clip(payload_start));
    const int64_t b4 = std::max(b3, clip(payload_end));

    {
        const size_t sum = static_cast<size_t>(b1) +
                           static_cast<size_t>(b2 - b1) +
                           static_cast<size_t>(b3 - b2) +
                           static_cast<size_t>(b4 - b3) +
                           static_cast<size_t>(total - b4);
        if (sum != total_chips)
            return false;
    }

    // The replay mirrors the production edge/main split and kernel choice.
    const int64_t fwd = static_cast<int64_t>(tap_count) - 1;
    const int64_t spc_i = std::max<int64_t>(1, std::llround(samples_per_chip));
    const bool fractional =
        std::abs(samples_per_chip - static_cast<double>(spc_i)) > 1e-9;
    alignas(32) std::complex<float> values_nat[64];
    for (size_t q = 0; q < tap_count; ++q)
        values_nat[q] = std::conj(fir_taps[q]);
    const cir_fir::Kernel fir_k = cir_fir::kDefaultKernel;

    work.resize(total_chips);
    auto scalar_dot = [&](int64_t p) {
        std::complex<float> acc(0.0f, 0.0f);
        for (size_t q = 0; q < tap_count; ++q) {
            const int64_t idx = p - fwd + static_cast<int64_t>(q);
            if (idx >= 0 && idx < static_cast<int64_t>(n))
                acc += fir_taps[q] * rx[static_cast<size_t>(idx)];
        }
        return acc;
    };

    auto run = [&](int64_t lo, int64_t hi, uint64_t& elapsed_us,
                   size_t& chips) {
        chips = static_cast<size_t>(std::max<int64_t>(0, hi - lo));
        if (hi <= lo) {
            elapsed_us = 0;
            return;
        }
        volatile double sink = 0.0;
        const auto t0 = std::chrono::steady_clock::now();
        for (int64_t i = lo; i < hi; ++i) {
            const std::complex<float> value = [&]() {
                if (fractional) {
                    const double pd =
                        static_cast<double>(chip_start) +
                        static_cast<double>(i) * samples_per_chip;
                    const int64_t p0 = static_cast<int64_t>(std::floor(pd));
                    const float frac = static_cast<float>(pd - std::floor(pd));
                    const std::complex<float> y0 = scalar_dot(p0);
                    const std::complex<float> y1 = scalar_dot(p0 + 1);
                    return y0 + frac * (y1 - y0);
                }
                // Guard arithmetic overflow on p
                if (spc_i > 0 &&
                    i > (std::numeric_limits<int64_t>::max() - 1000 - chip_start) /
                            static_cast<int64_t>(spc_i))
                    return scalar_dot(chip_start);
                const int64_t p =
                    chip_start + i * static_cast<int64_t>(spc_i);
                if (p < fwd)
                    return scalar_dot(p);
                const int64_t p_sub_fwd = p - fwd;
                if (static_cast<uint64_t>(p_sub_fwd) >
                    std::numeric_limits<size_t>::max() - tap_count)
                    return scalar_dot(p);
                const size_t win = static_cast<size_t>(p_sub_fwd);
                // Bounded edge calculation: if the FIR window extends past the right
                // IQ bound (win + tap_count > n), safely fall back to scalar_dot()
                // which only accumulates valid in-bounds samples.
                if (win + tap_count > n)
                    return scalar_dot(p);
                if (fir_k == cir_fir::Kernel::Avx2Fixed &&
                    tap_count == cir_fir::kDefaultTapCount)
                    return cir_fir::dot_avx2_fixed38(
                        rx + win, fir_taps, tap_count);
                if (fir_k == cir_fir::Kernel::Volk)
                    return cir_fir::dot_volk(rx + win, values_nat, tap_count);
                return cir_fir::dot_multi_acc8(rx + win, fir_taps, tap_count);
            }();
            work[static_cast<size_t>(i)] = value;
            sink += value.real();
        }
        elapsed_us = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - t0)
                .count());
        if (!std::isfinite(static_cast<double>(sink)))
            elapsed_us = 0; // keep the sink observable; unreachable in practice
    };

    run(0, b1, out.preamble_us, out.preamble_chips);
    run(b1, b2, out.sfd_us, out.sfd_chips);
    run(b2, b3, out.phr_us, out.phr_chips);
    run(b3, b4, out.payload_us, out.payload_chips);
    run(b4, total, out.extra_us, out.extra_chips);
    out.valid = true;
    return true;
}

} // namespace detail
} } // namespace hrp::rx
} // namespace openuwb

// SPDX-License-Identifier: GPL-3.0-or-later
#include <openuwb/dsp/cir_fir_simd.h>
#include <openuwb/phy/hrp/rx/demod_scratch.h>

namespace openuwb::hrp::rx {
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
                  const openuwb::hrp::rx::HrpDemodConfig& profile,
                  const TimingResult& timing,
                  const std::vector<int8_t>& preamble_code,
                  CirResult& out,
                  DemodScratch& scratch,
                  double cfo_hz = 0.0);

// Soft-chip matched-filter FIR stage consuming a precomputed CIR.
bool stage_softchips_from_cir(const std::complex<float>* rx,
                              size_t n,
                              const openuwb::hrp::rx::HrpDemodConfig& profile,
                              const TimingResult& timing,
                              CirResult& out,
                              DemodScratch& scratch,
                              size_t max_chips = 0,
                              size_t begin_chip = 0);

bool stage_cir_softchips(const std::complex<float>* rx,
                         size_t n,
                         const openuwb::hrp::rx::HrpDemodConfig& profile,
                         const TimingResult& timing,
                         const std::vector<int8_t>& preamble_code,
                         CirResult& out,
                         DemodScratch& scratch,
                         size_t max_chips = 0,
                         size_t begin_chip = 0);


} // namespace openuwb::hrp::rx
