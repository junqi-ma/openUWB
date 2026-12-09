// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <algorithm>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>
// The acquisition block kernel is the only SIMD code in this app.  The build
// selects the ISA through UWB_SIMD (see cmake/Modules/UwbSimd.cmake); never add
// -march=native here.  Without UWB_SIMD_HAVE_AVX2 the same kernel compiles to
// the portable scalar path, so -DUWB_SIMD=SCALAR stays buildable.
#include <openuwb/support/api.h>
#include <openuwb/support/simd_config.h>
// No <immintrin.h> here: the AVX2 block kernel lives in
// lib/phy/hrp/rx/delay_autocorr_acquirer.cc (Stage B2).

namespace openuwb::hrp::rx {
// Streaming SC16 acquisition. Caller owns the ring and advances probe only
// through available samples. Ring size must be a power of two; scan receives
// step valid pairs. reset() invalidates all accumulated history after a gap.
// ---------------------------------------------------------------------------
// Streaming delayed-autocorrelation acquisition.
//
//   metric[at] = |sum_{k<span} x[at+k] x*[at+k+lag]|^2
//                / (sum_k |x[at+k]|^2 * sum_k |x[at+k+lag]|^2)
//
// The window is evaluated over EVERY sample of the span: `step` is only the
// granularity of the ring table, not a decimation.  Each `step`-sample block is
// reduced by one AVX2 integer kernel into a complex correlation plus the two
// energies, so the table holds span/step = 3000 block sums (96 KB, L2 resident)
// and the sliding window is maintained by `sum += v - old` in double, which
// keeps the large-window subtraction error bounded.
//
// Seed selection tracks the TOP of the correlation triangle rather than its
// leading edge.  With a 192k window the metric top is flat over exactly one
// SYNC symbol (lag = 750 samples), so the leading-edge crossing plus a fixed
// span/2 shift drifts by more than 100k samples between +10 dB and -12 dB.
// The argmax `peak_at` sits in [start-lag, start]; committing at
// `peak_at + lag/2` centres the seed on the symbol.
struct DelayAutocorrAcquirer {
    static constexpr int64_t lag = 750;
    static constexpr int64_t gap_max = 30000, holdoff_len = 589824;
    // Peak-fall commit.  `fall_frac` is the fraction of the tracked peak that
    // marks "past the top"; `fall_after` is the flat-top escape hatch.  16384
    // is NOT usable: at low SNR the rising ramp has small plateaus that look
    // like a fall and the resulting holdoff masks the true top.
    static constexpr double fall_frac = 0.6;
    static constexpr int64_t fall_after = 65536;
    int64_t step = 64, span = 192000, min_persist = 12000;
    double low_thr = 0.00015, peak_thr = 0.00030;
    struct Pair { double re=0, im=0, e1=0, e2=0; };
    std::vector<Pair> pairs;
    Pair sum{};
    size_t index=0, count=0;
    int64_t probe=0, first=-1, last=-1, holdoff=0, peak_at=-1;
    double peak=0;


    UWB_API DelayAutocorrAcquirer();
    UWB_API void configure(int64_t new_span, int64_t new_step, int64_t new_persist,
                           double new_low, double new_peak);
    UWB_API void reset(int64_t start);

    // Reduce `n` consecutive complex<int16_t> pairs from two contiguous runs:
    //   re += ar*br + ai*bi,  im += ai*br - ar*bi,
    //   e1 += ar*ar + ai*ai,  e2 += br*br + bi*bi.
    // Caller guarantees both runs are non-wrapping.
    //
    // Why integer and not the float form in the plan: measured on the 0.5 s
    // AWGN replay this kernel is what decides whether the frontend fits in the
    // 125 ms budget.  The float version (vpmovsxwd + vcvtdq2ps + 4 FMA per 4
    // samples) needs 92 ms because the int16->float widening convert runs on
    // the single shuffle port (the loads+convert alone cost 50 ms).  vpmaddwd
    // already sums the I/Q pair of every complex sample, so re/e1/e2/im each
    // cost one multiply-add per 4 samples and the inner loop has no convert at
    // all: 66 ms, a 28% cut that the acceptance target needs.
    //
    // Overflow: vpmaddwd sums two int32 products, so a full-scale int16 input
    // would already reach 2^31.  The inputs are therefore shifted right by 3
    // (13 significant bits, |x| <= 4096) and the int32 accumulators are
    // flushed into float every 64 samples, which bounds them at 2.7e8 for any
    // --acq-step.  The metric is a ratio of |sum|^2 over e1*e2, so the uniform
    // scale cancels exactly; the only cost is an 8 LSB quantisation step, i.e.
    // -35.7 dB relative to a 542 LSB packet, which at -12 dB in-band SNR is
    // 55 dB below the noise it is added to.  The >>3 also makes the I/Q sign
    // flip exact (|x| <= 4096), so the int16 == -32768 negation overflow that
    // the float form was chosen to avoid cannot occur.
    UWB_API static Pair block_sum(const std::complex<int16_t>* a,
                                  const std::complex<int16_t>* b, size_t n);

    UWB_API int64_t scan(const std::vector<std::complex<int16_t>>& ring,
                         double* out_metric = nullptr);
};
} // namespace openuwb::hrp::rx
