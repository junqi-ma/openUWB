// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <openuwb/dsp/near_unity_resampler.h>

namespace openuwb::dsp {

class Resampler1250To998p4 {
public:
    Resampler1250To998p4(const std::vector<float>& stage1_taps,
                         const std::vector<float>& stage2_taps, size_t max_native_samples);

    size_t expected_output_length(size_t n) const;
    // For zero allocation, reserve expected_output_length(max_native_samples)
    // in out before the first call.
    size_t process_window_sc16(const std::complex<int16_t>* iq, size_t n, float scale,
                               std::vector<std::complex<float>>& out);
    // Write only out[lo:hi], clamped to out_len and the mathematical output length.
    size_t process_range_sc16(const std::complex<int16_t>* iq, size_t n, float scale,
                              std::complex<float>* out, size_t out_len, size_t lo, size_t hi);
    size_t range_output_group_size() const noexcept;
    double work_from_native(double n) const noexcept;
    double native_from_work(double w) const noexcept;
    static double work_from_native(double n, size_t stage1_taps,
                                   size_t stage2_taps) noexcept;
    static double work_delay(size_t stage1_taps, size_t stage2_taps) noexcept
    {
        return work_from_native(0.0, stage1_taps, stage2_taps);
    }

private:
    static double map_to_work(double n, double delay1, double delay2) noexcept;
    NearUnityResampler<4> stage1_;
    NearUnityResampler<624> stage2_;
    NearUnityResampler<4>::Scratch scratch_;
    std::vector<std::complex<float>> intermediate_;
    double delay1_;
    double delay2_;
    size_t max_native_samples_;
};

} // namespace openuwb::dsp
