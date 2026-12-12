// SPDX-License-Identifier: GPL-3.0-or-later
#include <openuwb/dsp/resampler_1250_998p4.h>

#include <algorithm>
#include <stdexcept>

namespace openuwb::dsp {
namespace {
using Stage2 = NearUnityResampler<624>;
// One full Stage 2 phase cycle, with about 5 KiB of intermediate samples.
constexpr size_t kBlock = Stage2::kInterp;
}

Resampler1250To998p4::Resampler1250To998p4(const std::vector<float>& stage1_taps,
                                           const std::vector<float>& stage2_taps,
                                           size_t max_native_samples)
    : stage1_(stage1_taps), stage2_(stage2_taps),
      intermediate_(kBlock + kBlock / Stage2::kInterp + stage2_.taps_per_phase()),
      delay1_(0.5 * (stage1_taps.size() - 1)),
      delay2_(0.5 * (stage2_taps.size() - 1)), max_native_samples_(max_native_samples)
{
    stage1_.prepare_scratch(scratch_);
}

size_t Resampler1250To998p4::expected_output_length(size_t n) const
{
    return stage2_.output_length(stage1_.output_length(n));
}

size_t Resampler1250To998p4::process_window_sc16(const std::complex<int16_t>* iq, size_t n,
                                                 float scale, std::vector<std::complex<float>>& out)
{
    if (n > max_native_samples_)
        throw std::length_error("1250 MS/s window exceeds configured capacity");
    const auto length = expected_output_length(n);
    out.resize(length);
    return process_range_sc16(iq, n, scale, out.data(), length, 0, length);
}

size_t Resampler1250To998p4::process_range_sc16(const std::complex<int16_t>* iq, size_t n,
                                                float scale, std::complex<float>* out,
                                                size_t out_len, size_t lo, size_t hi)
{
    if (n > max_native_samples_)
        throw std::length_error("1250 MS/s window exceeds configured capacity");
    const size_t intermediate_length = stage1_.output_length(n);
    hi = std::min({hi, out_len, stage2_.output_length(intermediate_length)});
    if (lo >= hi)
        return 0;
    const auto count = hi - lo;
    while (lo < hi) {
        const auto end = lo + std::min(hi - lo, kBlock);
        const auto first = Stage2::first_input(lo, stage2_.taps_per_phase());
        const auto past = Stage2::last_input(end - 1) + 1;
        const auto valid_first = std::min(past, std::max<int64_t>(first, 0));
        const auto valid_past = std::max(valid_first, std::min<int64_t>(past, intermediate_length));
        auto* span = intermediate_.data();
        std::fill_n(span, valid_first - first, std::complex<float>{});
        stage1_.process_range_sc16(iq, n, scale, span + (valid_first - first),
                                  valid_first, valid_past, scratch_);
        std::fill(span + (valid_past - first), span + (past - first), std::complex<float>{});
        stage2_.process_padded_range(span, out + lo, lo, end);
        lo = end;
    }
    return count;
}

size_t Resampler1250To998p4::range_output_group_size() const noexcept
{
    return 32;
}

double Resampler1250To998p4::work_from_native(double n) const noexcept
{
    return map_to_work(n, delay1_, delay2_);
}

double Resampler1250To998p4::work_from_native(
    double n, size_t stage1_taps, size_t stage2_taps) noexcept
{
    return map_to_work(n, 0.5 * (double(stage1_taps) - 1.0),
                      0.5 * (double(stage2_taps) - 1.0));
}

double Resampler1250To998p4::map_to_work(double n, double delay1, double delay2) noexcept
{
    return (((n * 4 + delay1) / 5) * 624 + delay2) / 625;
}

double Resampler1250To998p4::native_from_work(double w) const noexcept
{
    return (((w * 625 - delay2_) / 624) * 5 - delay1_) / 4;
}

} // namespace openuwb::dsp
