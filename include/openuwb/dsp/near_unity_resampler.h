// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <array>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace openuwb::dsp {

// Zero-padded upfirdn for L/(L+1). Output range is indexed in the
// full-window coordinate system, while y points at the first requested sample.
template <uint32_t L>
class NearUnityResampler {
public:
    using Sample = std::complex<float>;
    using Sc16 = std::complex<int16_t>;
    static constexpr uint32_t kInterp = L;
    static constexpr uint32_t kDecim = L + 1;
    static constexpr size_t kBlock = 4096;

    struct Scratch {
        std::vector<Sample> input;
    };

    explicit NearUnityResampler(const std::vector<float>& taps);
    static size_t output_length(size_t n_in, size_t num_taps);
    size_t output_length(size_t n_in) const;
    // Input history used by the FIR kernel.
    size_t taps_per_phase() const noexcept { return history_; }
    static int64_t first_input(size_t lo, size_t taps_per_phase);
    static int64_t last_input(size_t hi_minus_1);

    void process_range(const Sample* x, size_t n_in, Sample* y,
                       size_t lo, size_t hi) const;
    // Reserve scratch once with prepare_scratch before processing SC16.
    void process_range_sc16(const Sc16* x, size_t n_in, float scale,
                            Sample* y, size_t lo, size_t hi, Scratch& scratch) const;
    void prepare_scratch(Scratch& scratch) const;

    // The input points at a padded span beginning at first_input(lo, H).
    void process_padded_range(const Sample* x, Sample* y, size_t lo, size_t hi) const;
    void force_scalar_kernel() noexcept { scalar_ = true; }

private:
    struct alignas(32) TapBlock {
        std::array<float, 8> values{};
    };
    static Sample scalar_dot(const Sample*, const TapBlock*, size_t);
    template <size_t H, class Input>
    void process_simd(const Input* x, Sample* y, size_t lo, size_t hi, float scale) const;
    template <class Input>
    void dispatch_simd(const Input* x, Sample* y, size_t lo, size_t hi, float scale) const;

    size_t num_taps_;
    size_t history_;
    size_t blocks_per_phase_;
    std::vector<TapBlock> phases_;
    std::vector<TapBlock> output_groups_;
    bool scalar_ = false;
};

extern template class NearUnityResampler<4>;
extern template class NearUnityResampler<624>;

} // namespace openuwb::dsp
