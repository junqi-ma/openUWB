// SPDX-License-Identifier: GPL-3.0-or-later
#include <openuwb/dsp/near_unity_resampler.h>
#include <openuwb/support/simd.h>
#include <openuwb/support/simd_config.h>

#include <algorithm>
#include <cstring>
#include <stdexcept>
#include <type_traits>
#if UWB_SIMD_HAVE_AVX2
#include <immintrin.h>
#endif

namespace openuwb::dsp {

template <uint32_t L>
NearUnityResampler<L>::NearUnityResampler(const std::vector<float>& taps)
    : num_taps_(taps.size()), history_((taps.size() + L - 1) / L),
      blocks_per_phase_((history_ + 3) / 4), phases_(L * blocks_per_phase_)
{
    support::simd::require_simd_backend();
    if (taps.empty())
        throw std::invalid_argument("NearUnityResampler requires taps");
    for (size_t p = 0; p < L; ++p) {
        for (size_t index = p; index < taps.size(); index += L) {
            const size_t reverse = history_ - 1 - index / L;
            auto& lanes = phases_[p * blocks_per_phase_ + reverse / 4].values;
            lanes[2 * (reverse % 4)] = taps[index];
            lanes[2 * (reverse % 4) + 1] = taps[index];
        }
    }
#if UWB_SIMD_HAVE_AVX2
    // A vector contains the I/Q coefficient pairs of four adjacent phases.
    output_groups_.resize(L / 4 * history_);
    for (size_t p = 0; p < L; ++p) {
        for (size_t k = 0; k < history_; ++k) {
            const float tap = phases_[p * blocks_per_phase_ + k / 4].values[2 * (k % 4)];
            auto& lanes = output_groups_[p / 4 * history_ + k].values;
            lanes[2 * (p % 4)] = tap;
            lanes[2 * (p % 4) + 1] = tap;
        }
    }
#endif
}

template <uint32_t L>
size_t NearUnityResampler<L>::output_length(size_t n, size_t taps)
{
    return n && taps ? ((n - 1) * L + taps - 1) / (L + 1) + 1 : 0;
}

template <uint32_t L>
size_t NearUnityResampler<L>::output_length(size_t n) const
{
    return output_length(n, num_taps_);
}

template <uint32_t L>
int64_t NearUnityResampler<L>::last_input(size_t m)
{
    return static_cast<int64_t>(m + m / L);
}

template <uint32_t L>
int64_t NearUnityResampler<L>::first_input(size_t lo, size_t history)
{
    return last_input(lo) - static_cast<int64_t>(history - 1);
}

template <uint32_t L>
auto NearUnityResampler<L>::scalar_dot(const Sample* x, const TapBlock* taps,
                                       size_t history) -> Sample
{
    Sample sum{};
    for (size_t k = 0; k < history; ++k)
        sum += x[k] * taps[k / 4].values[2 * (k % 4)];
    return sum;
}

#if UWB_SIMD_HAVE_AVX2
template <uint32_t L>
template <size_t H, class Input>
void NearUnityResampler<L>::process_simd(const Input* x, Sample* y, size_t lo, size_t hi,
                                        float scale) const
{
    constexpr bool sc16 = std::is_same_v<Input, Sc16>;
    const size_t history = H ? H : history_;
    const size_t blocks = (history + 3) / 4;
    const auto gain = _mm256_set1_ps(scale);
    auto load = [&](const Input* input) {
        if constexpr (sc16) {
            const auto packed = _mm_loadu_si128(reinterpret_cast<const __m128i*>(input));
            return _mm256_mul_ps(_mm256_cvtepi32_ps(_mm256_cvtepi16_epi32(packed)), gain);
        } else {
            return _mm256_loadu_ps(reinterpret_cast<const float*>(input));
        }
    };
    auto one = [&](const Input* input, size_t phase, Sample* output) {
        const auto* taps = phases_.data() + phase * blocks;
        auto sum = _mm256_setzero_ps();
        for (size_t i = 0; i < history / 4; ++i)
            sum = _mm256_fmadd_ps(load(input + 4 * i), _mm256_load_ps(taps[i].values.data()), sum);
        if (const size_t rem = history % 4) {
            Input tail[4]{};
            std::memcpy(tail, input + history / 4 * 4, rem * sizeof(Input));
            const auto updated = _mm256_fmadd_ps(load(tail),
                                               _mm256_load_ps(taps[blocks - 1].values.data()), sum);
            const auto indices = _mm256_setr_epi32(0, 0, 1, 1, 2, 2, 3, 3);
            const auto mask = _mm256_cmpgt_epi32(_mm256_set1_epi32(static_cast<int>(rem)), indices);
            sum = _mm256_blendv_ps(sum, updated, _mm256_castsi256_ps(mask));
        }
        const auto pairs = _mm_add_ps(_mm256_castps256_ps128(sum), _mm256_extractf128_ps(sum, 1));
        const auto result = _mm_add_ps(pairs, _mm_movehl_ps(pairs, pairs));
        _mm_storel_epi64(reinterpret_cast<__m128i*>(output), _mm_castps_si128(result));
    };
    auto group = [&](const Input* input, size_t phase, Sample* output) {
        const auto* taps = output_groups_.data() + phase / 4 * history;
        auto a = _mm256_setzero_ps();
        auto b = a;
        auto c = a;
        auto d = a;
        auto update = [&](size_t k, __m256 v, __m256& sum) {
            sum = _mm256_fmadd_ps(v, _mm256_load_ps(taps[k].values.data()), sum);
        };
        auto v0 = load(input);
        size_t k = 0;
        // Loading the next full vector is safe while its first sample
        // belongs to the history of the first output.
        for (; k + 4 < history; k += 4) {
            const auto v4 = load(input + k + 4);
            const auto v2 = _mm256_permute2f128_ps(v0, v4, 0x21);
            update(k, v0, a);
            update(k + 1, _mm256_shuffle_ps(v0, v2, 0x4e), b);
            update(k + 2, v2, c);
            update(k + 3, _mm256_shuffle_ps(v2, v4, 0x4e), d);
            v0 = v4;
        }
        // Each tail load ends inside the history of the fourth output.
        update(k, v0, a);
        if (k + 1 < history)
            update(k + 1, load(input + k + 1), b);
        if (k + 2 < history)
            update(k + 2, load(input + k + 2), c);
        if (k + 3 < history)
            update(k + 3, load(input + k + 3), d);
        // Match the per-output dot product's four-lane reduction.
        _mm256_storeu_ps(reinterpret_cast<float*>(output),
                         _mm256_add_ps(_mm256_add_ps(a, c), _mm256_add_ps(b, d)));
    };

    const size_t origin = lo;
    const auto first = last_input(lo);
    auto input_at = [&](size_t m) { return x + (last_input(m) - first); };
    for (; lo < hi && lo % 4; ++lo)
        one(input_at(lo), lo % L, y + (lo - origin));
    if constexpr (L == 4) {
        for (; hi - lo >= 4; lo += 4)
            group(input_at(lo), 0, y + (lo - origin));
    } else {
        while (hi - lo >= 4) {
            const size_t phase = lo % L;
            const size_t count = std::min((hi - lo) / 4, (L - phase) / 4);
            const auto* input = input_at(lo);
            auto* output = y + (lo - origin);
            for (size_t i = 0; i < count; ++i)
                group(input + 4 * i, phase + 4 * i, output + 4 * i);
            lo += 4 * count;
        }
    }
    for (; lo < hi; ++lo)
        one(input_at(lo), lo % L, y + (lo - origin));
}

template <uint32_t L>
template <class Input>
void NearUnityResampler<L>::dispatch_simd(const Input* x, Sample* y, size_t lo, size_t hi,
                                         float scale) const
{
    switch (history_) {
    case 9: return process_simd<9>(x, y, lo, hi, scale);
    case 10: return process_simd<10>(x, y, lo, hi, scale);
    case 12: return process_simd<12>(x, y, lo, hi, scale);
    case 18: return process_simd<18>(x, y, lo, hi, scale);
    default: return process_simd<0>(x, y, lo, hi, scale);
    }
}
#endif

template <uint32_t L>
void NearUnityResampler<L>::process_padded_range(const Sample* x, Sample* y,
                                                size_t lo, size_t hi) const
{
    if (lo >= hi)
        return;
#if UWB_SIMD_HAVE_AVX2
    if (!scalar_)
        return dispatch_simd(x, y, lo, hi, 1.f);
#endif
    const auto origin = last_input(lo);
    for (; lo < hi; ++lo, ++y) {
        const auto* coefficients = phases_.data() + (lo % L) * blocks_per_phase_;
        *y = scalar_dot(x + (last_input(lo) - origin), coefficients, history_);
    }
}

template <uint32_t L>
void NearUnityResampler<L>::process_range(const Sample* x, size_t n, Sample* y,
                                         size_t lo, size_t hi) const
{
    if (lo >= hi)
        return;
    std::vector<Sample> edge;
    for (; lo < hi;) {
        const auto first = first_input(lo, history_);
        const auto last = last_input(lo);
        if (first >= 0 && static_cast<size_t>(last) < n) {
            // ceil(n * L / (L+1)), expressed without multiplying n by L.
            const auto past = std::min(hi, n - n / (L + 1));
            process_padded_range(x + first, y, lo, past);
            y += past - lo;
            lo = past;
        } else {
            if (edge.empty())
                edge.resize(history_);
            for (size_t k = 0; k < history_; ++k) {
                const auto index = first + static_cast<int64_t>(k);
                edge[k] = index >= 0 && static_cast<size_t>(index) < n ? x[index] : Sample{};
            }
            process_padded_range(edge.data(), y, lo, lo + 1);
            ++y;
            ++lo;
        }
    }
}

template <uint32_t L>
void NearUnityResampler<L>::prepare_scratch(Scratch& scratch) const
{
#if UWB_SIMD_HAVE_AVX2
    if constexpr (L == 4) {
        if (!scalar_) {
            scratch.input.resize(history_);
            return;
        }
    }
#endif
    scratch.input.resize(kBlock + kBlock / L + history_);
}

template <uint32_t L>
void NearUnityResampler<L>::process_range_sc16(const Sc16* x, size_t n, float scale,
                                              Sample* y, size_t lo, size_t hi,
                                              Scratch& scratch) const
{
    if (lo >= hi)
        return;
    // A scratch prepared for the fused kernel can still process one output
    // at a time if the caller subsequently forces the scalar kernel.
    const size_t extra = scratch.input.size() - history_;
    const size_t capacity = 1 + extra - (extra + L) / (L + 1);
    while (lo < hi) {
        const auto first = first_input(lo, history_);
#if UWB_SIMD_HAVE_AVX2
        if constexpr (L == 4) {
            if (!scalar_) {
                const auto past = std::min(hi, n - n / (L + 1));
                if (first >= 0 && lo < past) {
                    dispatch_simd(x + first, y, lo, past, scale);
                    y += past - lo;
                    lo = past;
                    continue;
                }
            }
        }
#endif
        const bool interior = first >= 0 && static_cast<size_t>(last_input(lo)) < n;
        const auto end = interior ? std::min({hi, lo + capacity, n - n / (L + 1)}) : lo + 1;
        const auto last = last_input(end - 1);
        auto* input = scratch.input.data();
        for (auto i = first; i <= last; ++i)
            input[i - first] = i >= 0 && static_cast<size_t>(i) < n
                ? Sample(x[i].real() * scale, x[i].imag() * scale) : Sample{};
        process_padded_range(input, y, lo, end);
        y += end - lo;
        lo = end;
    }
}

template class NearUnityResampler<4>;
template class NearUnityResampler<624>;

} // namespace openuwb::dsp
