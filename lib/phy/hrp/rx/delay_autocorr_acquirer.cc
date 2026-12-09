// SPDX-License-Identifier: GPL-3.0-or-later
// DelayAutocorrAcquirer implementation (Stage B2: moved out of the
// installed public header so it carries no <immintrin.h>).

#include "openuwb/phy/hrp/rx/acq/delay_autocorr_acquirer.h"

#include <algorithm>

#if UWB_SIMD_HAVE_AVX2
#include <immintrin.h>
#endif

namespace openuwb::hrp::rx {

DelayAutocorrAcquirer::DelayAutocorrAcquirer() { configure(span, step, min_persist, low_thr, peak_thr); }

void DelayAutocorrAcquirer::configure(int64_t new_span, int64_t new_step, int64_t new_persist,
                           double new_low, double new_peak) {
        span = new_span;
        step = new_step;
        min_persist = new_persist;
        low_thr = new_low;
        peak_thr = new_peak;
        const size_t n_pairs = size_t(span / step);
        pairs.assign(n_pairs, Pair{});
        reset(0);
    }

void DelayAutocorrAcquirer::reset(int64_t start) {
        std::fill(pairs.begin(), pairs.end(), Pair{});
        sum = Pair{};
        index = 0; count = 0;
        probe = start; first = -1; last = -1; holdoff = 0;
        peak = 0.0; peak_at = -1;
    }

DelayAutocorrAcquirer::Pair DelayAutocorrAcquirer::block_sum(const std::complex<int16_t>* a,
                                  const std::complex<int16_t>* b, size_t n) {
        double re = 0.0, im = 0.0, e1 = 0.0, e2 = 0.0;
        size_t i = 0;
#if UWB_SIMD_HAVE_AVX2
        const __m256i swap = _mm256_setr_epi8(
            2,3,0,1, 6,7,4,5, 10,11,8,9, 14,15,12,13,
            2,3,0,1, 6,7,4,5, 10,11,8,9, 14,15,12,13);
        const __m256i sgn = _mm256_setr_epi16(1,-1,1,-1,1,-1,1,-1,
                                              1,-1,1,-1,1,-1,1,-1);
        // Round-to-nearest before the >>3: a plain arithmetic shift truncates
        // towards -inf and leaves a -0.5 LSB DC in the shifted domain, which
        // adds coherently over 192k samples and lifts the measured noise floor
        // by 10.5%.  The saturating add keeps +32767 at +32767 (no wrap into a
        // sign flip) and still rounds -32768 exactly.
        const __m256i four = _mm256_set1_epi16(4);
        __m256 fre = _mm256_setzero_ps(), fim = _mm256_setzero_ps();
        __m256 fe1 = _mm256_setzero_ps(), fe2 = _mm256_setzero_ps();
        // One 8-sample group: 8 complex samples = 16 int16 = one 256-bit load.
        auto group = [&](size_t j, __m256i& gre, __m256i& gim,
                         __m256i& ge1, __m256i& ge2) {
            const __m256i ia = _mm256_srai_epi16(_mm256_adds_epi16(
                _mm256_loadu_si256(reinterpret_cast<const __m256i*>(a + j)), four), 3);
            const __m256i ib = _mm256_srai_epi16(_mm256_adds_epi16(
                _mm256_loadu_si256(reinterpret_cast<const __m256i*>(b + j)), four), 3);
            gre = _mm256_add_epi32(gre, _mm256_madd_epi16(ia, ib));
            ge1 = _mm256_add_epi32(ge1, _mm256_madd_epi16(ia, ia));
            ge2 = _mm256_add_epi32(ge2, _mm256_madd_epi16(ib, ib));
            // swap I/Q of a ([ai,ar]) and negate b's Q ([br,-bi]):
            // ai*br - ar*bi is exactly the conjugate product's imaginary part.
            gim = _mm256_add_epi32(gim, _mm256_madd_epi16(
                _mm256_shuffle_epi8(ia, swap), _mm256_sign_epi16(ib, sgn)));
        };
        for (; i + 64 <= n; i += 64) {
            __m256i gre = _mm256_setzero_si256(), gim = _mm256_setzero_si256();
            __m256i ge1 = _mm256_setzero_si256(), ge2 = _mm256_setzero_si256();
            for (size_t k = 0; k < 64; k += 8) group(i + k, gre, gim, ge1, ge2);
            fre = _mm256_add_ps(fre, _mm256_cvtepi32_ps(gre));
            fim = _mm256_add_ps(fim, _mm256_cvtepi32_ps(gim));
            fe1 = _mm256_add_ps(fe1, _mm256_cvtepi32_ps(ge1));
            fe2 = _mm256_add_ps(fe2, _mm256_cvtepi32_ps(ge2));
        }
        if (i + 8 <= n) {
            // Tail: at most 7 groups, safe in one int32 accumulator.
            __m256i gre = _mm256_setzero_si256(), gim = _mm256_setzero_si256();
            __m256i ge1 = _mm256_setzero_si256(), ge2 = _mm256_setzero_si256();
            for (; i + 8 <= n; i += 8) group(i, gre, gim, ge1, ge2);
            fre = _mm256_add_ps(fre, _mm256_cvtepi32_ps(gre));
            fim = _mm256_add_ps(fim, _mm256_cvtepi32_ps(gim));
            fe1 = _mm256_add_ps(fe1, _mm256_cvtepi32_ps(ge1));
            fe2 = _mm256_add_ps(fe2, _mm256_cvtepi32_ps(ge2));
        }
        // One 4-way reduction for all four sums (three vhaddps).
        const __m256 t0 = _mm256_hadd_ps(fre, fe1);
        const __m256 t1 = _mm256_hadd_ps(fim, fe2);
        const __m256 t2 = _mm256_hadd_ps(t0, t1);
        const __m128 r = _mm_add_ps(_mm256_castps256_ps128(t2),
                                    _mm256_extractf128_ps(t2, 1));
        re = double(_mm_cvtss_f32(r));
        e1 = double(_mm_cvtss_f32(_mm_shuffle_ps(r, r, 0x55)));
        im = double(_mm_cvtss_f32(_mm_shuffle_ps(r, r, 0xAA)));
        e2 = double(_mm_cvtss_f32(_mm_shuffle_ps(r, r, 0xFF)));
#endif
        for (; i < n; ++i) {
            // Same >>3 the SIMD path applies, so a block that mixes both (any
            // --acq-step not a multiple of 8) stays on one scale.
            const double ar = double((int(a[i].real()) + 4) >> 3);
            const double ai = double((int(a[i].imag()) + 4) >> 3);
            const double br = double((int(b[i].real()) + 4) >> 3);
            const double bi = double((int(b[i].imag()) + 4) >> 3);
            re += ar*br + ai*bi;
            im += ai*br - ar*bi;
            e1 += ar*ar + ai*ai;
            e2 += br*br + bi*bi;
        }
        return Pair{re, im, e1, e2};
    }

int64_t DelayAutocorrAcquirer::scan(const std::vector<std::complex<int16_t>>& ring,
                         double* out_metric) {
        const size_t mask = ring.size() - 1;
        const size_t p = size_t(probe) & mask;
        const size_t q = size_t(probe + lag) & mask;
        const size_t n = size_t(step);
        Pair v{};
        if (p + n <= ring.size() && q + n <= ring.size()) {
            v = block_sum(ring.data() + p, ring.data() + q, n);
        } else {
            // Ring wrap: two blocks per 2M-sample ring, so the masked scalar
            // loop is cheaper than splitting into contiguous runs.  It applies
            // the same >>3 as the SIMD kernel so both paths share one scale.
            for (size_t i = 0; i < n; ++i) {
                const auto a = ring[(p + i) & mask];
                const auto b = ring[(q + i) & mask];
                const double ar = double((int(a.real()) + 4) >> 3);
                const double ai = double((int(a.imag()) + 4) >> 3);
                const double br = double((int(b.real()) + 4) >> 3);
                const double bi = double((int(b.imag()) + 4) >> 3);
                v.re += ar*br + ai*bi;
                v.im += ai*br - ar*bi;
                v.e1 += ar*ar + ai*ai;
                v.e2 += br*br + bi*bi;
            }
        }
        const size_t n_pairs = pairs.size();
        auto& old = pairs[index];
        sum.re += v.re-old.re; sum.im += v.im-old.im;
        sum.e1 += v.e1-old.e1; sum.e2 += v.e2-old.e2;
        old=v; index=(index+1==n_pairs)?0:(index+1); count=std::min(n_pairs,count+1);
        const int64_t at = probe-(span-step); probe += step;
        if (count < n_pairs || at < holdoff) return -1;
        // Keep the ratio out of the noise path: a 5.76M-block 0.5 s replay
        // would otherwise pay a serial double divide per block (~19 ms).  The
        // gate, the peak comparison and the fall test are all cross-multiplied
        // against `den`, so the division only runs while a cluster is open.
        const double num = sum.re*sum.re + sum.im*sum.im;
        const double den = std::max(1.0, sum.e1*sum.e2);
        // Commit on the way down, before the cluster state is touched: this
        // also covers a noiseless burst that drops straight to zero (the QA
        // cw_burst fixture goes 1.0 -> 0.0 in one step) and would otherwise
        // never satisfy the `metric >= low_thr` branch.
        if (first >= 0 && at-first >= min_persist && peak > peak_thr &&
            (num <= fall_frac*peak*den || at-peak_at >= fall_after)) {
            // span > 6000: the flat top is one SYNC symbol wide, so centre the
            // seed in it.  The legacy small-window offset is kept for span<=6000.
            const int64_t seed = std::max<int64_t>(
                0, peak_at + ((span > 6000) ? lag/2 : 0));
            const double reported = peak;
            holdoff = seed + holdoff_len;
            first = -1; peak = 0; peak_at = -1;
            if (out_metric) *out_metric = reported;
            return seed;
        }
        if (num >= low_thr*den) {
            if (first < 0 || at-last > gap_max) { first=at; peak=0; peak_at=at; }
            last=at;
            const double metric = num/den;
            if (metric > peak) { peak=metric; peak_at=at; }
        } else if (first >= 0 && at-last > gap_max) { first=-1; peak=0; peak_at=-1; }
        return -1;
    }

} // namespace openuwb::hrp::rx
