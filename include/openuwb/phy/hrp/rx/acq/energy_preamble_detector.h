/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * HRP energy-gate preamble detector and SC16 preamble verifier.
 *
 * The generic sliding-energy / normalized-correlation math lives in
 * <openuwb/phy/hrp/rx/acq/energy_preamble_detector.h>; this header adds the 802.15.4z frame-shape
 * knowledge (1016-sample symbols, 64 SYNC + 8 SFD symbols) used by the
 * capture/diagnostic path.
 */

#pragma once

#include <openuwb/dsp/sliding_energy.h>
#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/support/defaults.h>
#include <openuwb/support/gr_complex.h>

#include <algorithm>
#include <complex>
#include <cstdint>
#include <limits>
#include <vector>

namespace openuwb {
namespace hrp { namespace rx {

using openuwb::dsp::uwb_coarse_peaks_sc16;
using openuwb::dsp::uwb_full_rate_peak;
using openuwb::dsp::uwb_l2_normalize;
using openuwb::dsp::uwb_template_energy;

class UwbPreambleVerifierSc16 {
public:
    struct Config {
        size_t coarse_decimation = defaults::kDetectorCoarseDecimation;
        size_t coarse_repetitions = defaults::kDetectorCoarseRepetitions;
        size_t coarse_margin = defaults::kDetectorCoarseMargin;
        size_t coarse_stride = 1;
        float coarse_peak_rel = 0.5f;
        float coarse_exist_frac = 0.5f;
        float fine_threshold = defaults::kDetectorFineThreshold;
        float backtrack_threshold = defaults::kDetectorBacktrackThreshold;
        size_t backtrack_radius = defaults::kDetectorBacktrackRadius;
        size_t max_backtrack = defaults::kDetectorMaxBacktrackSymbols;
    };

    struct Result {
        bool confirmed = false;
        size_t start_offset = 0;      // earliest verified SYNC, region coords
        size_t confirmed_offset = 0;  // first strong SYNC (timing seed)
        float detection_metric = 0.0f;
        float start_metric = 0.0f;
        size_t backtracked_symbols = 0;
    };

    UwbPreambleVerifierSc16() = default;

    void configure(const std::vector<std::complex<float>>& known_preamble,
                   const Config& cfg)
    {
        cfg_ = cfg;
        if (cfg_.coarse_decimation == 0)
            cfg_.coarse_decimation = 4;
        if (cfg_.coarse_repetitions == 0)
            cfg_.coarse_repetitions = 1;
        if (cfg_.coarse_stride == 0)
            cfg_.coarse_stride = 1;

        std::vector<std::complex<float>> tmpl = known_preamble;
        uwb_l2_normalize(tmpl);
        template_norm_ = tmpl;
        template_len_ = tmpl.size();
        template_energy_ = uwb_template_energy(tmpl);

        // Same FIR tap construction as the historical UwbDetectorSc16
        // publish_packet path so QA coordinates stay bit-identical.
        std::vector<gr_complex> taps;
        taps.reserve(tmpl.size());
        for (auto it = tmpl.rbegin(); it != tmpl.rend(); ++it)
            taps.push_back(std::conj(*it));
        fir_taps_ = std::move(taps);

        rebuild_decimated_template();
        rebuild_fine_scratch();
        coarse_peaks_.reserve(256);
    }

    void set_coarse_stride(size_t stride)
    {
        cfg_.coarse_stride = stride > 0 ? stride : 1;
        rebuild_fine_scratch();
    }

    size_t coarse_stride() const { return cfg_.coarse_stride; }
    size_t template_length() const { return template_len_; }
    float template_energy() const { return template_energy_; }
    const Config& config() const { return cfg_; }
    const std::vector<std::complex<float>>& template_norm() const
    {
        return template_norm_;
    }

    /**
     * Coarse + fine + backtrack on one buffered energy Region.
     * Coordinates are SYNC-start offsets into `samples` (MATLAB-aligned).
     */
    Result verify(const std::complex<int16_t>* samples,
                  size_t n,
                  size_t candidate_offset)
    {
        Result out;
        if (samples == nullptr || n == 0 || template_len_ == 0)
            return out;

        const size_t preamble_span =
            template_len_ *
            (hrp::kHrpSyncSymbols + hrp::kHrpSfdSymbols + /*margin_syms=*/4);
        const size_t horizon =
            std::max(preamble_span, candidate_offset + preamble_span);
        const size_t coarse_scan_end = std::min(n, horizon);

        float mx = 0.0f;
        uwb_coarse_peaks_sc16(
            samples,
            0,
            coarse_scan_end,
            tmpl_ds_q15_.data(),
            tmpl_imag_ds_q15_.data(),
            tmpl_ds_q15_.size(),
            cfg_.coarse_decimation,
            cfg_.coarse_repetitions,
            sym_ds_,
            cfg_.coarse_peak_rel,
            cfg_.coarse_exist_frac,
            cfg_.coarse_stride,
            sig_ds_sc16_,
            pow_ds_sc16_,
            score_ds_,
            metric_ds_,
            coarse_peaks_,
            &mx);
        if (coarse_peaks_.empty())
            return out;

        const size_t half =
            cfg_.coarse_stride * cfg_.coarse_decimation + cfg_.coarse_margin;
        size_t earliest_start = n;
        float best_metric = 0.0f;
        for (size_t p : coarse_peaks_) {
            if (p >= n || template_len_ > n)
                continue;
            const size_t j0 = (p > half) ? p - half : 0;
            const size_t j1 = std::min(p + half, n - template_len_);
            const size_t len = j1 - j0 + 1;
            const size_t convert_count =
                std::min(n - j0, len + template_len_ - 1);
            if (convert_count < len + template_len_ - 1)
                continue;
            convert_roi(samples + j0, convert_count);

            size_t local_start = n;
            float local_metric = 0.0f;
            if (uwb_full_rate_peak(
                    fine_input_fc32_.data(), convert_count,
                    template_norm_.data(), template_len_, template_energy_,
                    0, len - 1, corr_.data(), winpow_.data(),
                    fine_metric_.data(), &local_start, &local_metric) &&
                local_metric >= cfg_.fine_threshold) {
                earliest_start = j0 + local_start;
                best_metric = local_metric;
                break;
            }
        }
        if (earliest_start >= n || best_metric < cfg_.fine_threshold)
            return out;

        size_t backtracked_symbols = 0;
        float start_metric = best_metric;
        const size_t confirmed_start = earliest_start;
        while (backtracked_symbols < cfg_.max_backtrack &&
               earliest_start >= template_len_) {
            const size_t center = earliest_start - template_len_;
            const size_t radius = cfg_.backtrack_radius;
            const size_t j0 = (center > radius) ? center - radius : 0;
            const size_t j1 = std::min(center + radius, n - template_len_);
            const size_t len = j1 - j0 + 1;
            const size_t convert_count =
                std::min(n - j0, len + template_len_ - 1);
            if (convert_count < len + template_len_ - 1)
                break;
            convert_roi(samples + j0, convert_count);
            size_t local_start = convert_count;
            float local_metric = 0.0f;
            if (!uwb_full_rate_peak(
                    fine_input_fc32_.data(), convert_count,
                    template_norm_.data(), template_len_, template_energy_,
                    0, len - 1, corr_.data(), winpow_.data(),
                    fine_metric_.data(), &local_start, &local_metric) ||
                local_metric < cfg_.backtrack_threshold)
                break;
            earliest_start = j0 + local_start;
            start_metric = local_metric;
            ++backtracked_symbols;
        }

        out.confirmed = true;
        out.start_offset = earliest_start;
        out.confirmed_offset = confirmed_start;
        out.detection_metric = best_metric;
        out.start_metric = start_metric;
        out.backtracked_symbols = backtracked_symbols;
        return out;
    }

    void reserve_coarse(size_t max_region_samples)
    {
        const size_t max_coarse_decimated =
            max_region_samples / std::max<size_t>(cfg_.coarse_decimation, 1) + 1;
        sig_ds_sc16_.reserve(max_coarse_decimated);
        pow_ds_sc16_.reserve(max_coarse_decimated);
        score_ds_.reserve(max_coarse_decimated);
        metric_ds_.reserve(max_coarse_decimated);
    }

private:
    void rebuild_decimated_template()
    {
        const size_t D = cfg_.coarse_decimation;
        const size_t Ld = template_len_ / D;
        sym_ds_ = Ld;
        const auto& taps = fir_taps_; // taps[k] = conj(template[L-1-k])
        std::vector<std::complex<float>> tmpl_ds;
        tmpl_ds.reserve(Ld);
        for (size_t j = 0; j < Ld; ++j) {
            const size_t m = j * D;
            tmpl_ds.push_back(std::conj(taps[template_len_ - 1 - m]));
        }
        uwb_l2_normalize(tmpl_ds);
        tmpl_ds_q15_.resize(Ld);
        tmpl_imag_ds_q15_.resize(Ld);
        for (size_t j = 0; j < Ld; ++j) {
            const auto q15 = [](float value) {
                return static_cast<int16_t>(std::max(
                    -32767.0f, std::min(32767.0f, std::round(value * 32767.0f))));
            };
            tmpl_ds_q15_[j] = { q15(tmpl_ds[j].real()), q15(tmpl_ds[j].imag()) };
            tmpl_imag_ds_q15_[j] = {
                static_cast<int16_t>(-tmpl_ds_q15_[j].imag()),
                tmpl_ds_q15_[j].real()
            };
        }
    }

    void rebuild_fine_scratch()
    {
        const size_t half =
            cfg_.coarse_stride * cfg_.coarse_decimation + cfg_.coarse_margin;
        corr_.resize(2 * half + 1);
        winpow_.resize(2 * half + 1);
        fine_metric_.resize(2 * half + 1);
        fine_input_fc32_.reserve(2 * half + template_len_);
    }

    void convert_roi(const std::complex<int16_t>* src, size_t count)
    {
        fine_input_fc32_.resize(count);
        constexpr float kInvFullScale = 1.0f / 32768.0f;
        for (size_t i = 0; i < count; ++i) {
            fine_input_fc32_[i] = {
                static_cast<float>(src[i].real()) * kInvFullScale,
                static_cast<float>(src[i].imag()) * kInvFullScale
            };
        }
    }

    Config cfg_{};
    // Tap store only: the actual correlations run through the native
    // detector-core kernels (bit-identical to the historical path).  Kept
    // as a plain vector so this header needs no <gnuradio/filter/*> header.
    std::vector<gr_complex> fir_taps_;
    size_t template_len_ = 0;
    size_t sym_ds_ = 0;
    float template_energy_ = 0.0f;
    std::vector<std::complex<float>> template_norm_;
    std::vector<std::complex<int16_t>> tmpl_ds_q15_;
    std::vector<std::complex<int16_t>> tmpl_imag_ds_q15_;
    std::vector<std::complex<int16_t>> sig_ds_sc16_;
    std::vector<uint64_t> pow_ds_sc16_;
    std::vector<float> score_ds_;
    std::vector<float> metric_ds_;
    std::vector<size_t> coarse_peaks_;
    std::vector<std::complex<float>> corr_;
    std::vector<float> winpow_;
    std::vector<float> fine_metric_;
    std::vector<std::complex<float>> fine_input_fc32_;
};


template <typename Sample>
class UwbDetectorStateMachineT {
public:
    struct Region {
        uint64_t start_abs = 0;      // absolute index of samples[0] (incl. pre-trigger)
        size_t candidate_offset = 0; // offset into samples where the gate first crossed
        std::vector<Sample> samples;
    };

    using RegionHandle = size_t;
    static constexpr size_t kRegionPoolSize = 8;
    static constexpr RegionHandle kInvalidRegion = std::numeric_limits<size_t>::max();

    UwbDetectorStateMachineT(size_t pre_trigger = defaults::kDetectorPreTrigger,
                            float energy_threshold =
                                defaults::kDetectorEnergyThreshold,
                            size_t gate_decimation = 100,
                            size_t gate_window = 32,
                            size_t holdoff_decimated = 8,
                            size_t post_trigger_capture = 0)
        : pre_trigger_(pre_trigger),
          gate_decimation_(gate_decimation > 0 ? gate_decimation : 1),
          gate_window_(gate_window > 0 ? gate_window : 1),
          holdoff_decimated_(holdoff_decimated > 0 ? holdoff_decimated : 1),
          post_trigger_capture_(post_trigger_capture),
          neigh_len_(16),
          gate_(gate_window_, energy_threshold),
          pre_ring_(pre_trigger_),
          max_region_samples_(std::max<size_t>(
              pre_trigger_ + std::max<size_t>(post_trigger_capture_, 300000),
              524288))
    {
        for (size_t i = 0; i < kRegionPoolSize; ++i) {
            d_region_pool_[i].samples.reserve(max_region_samples_);
            d_free_regions_[i] = kRegionPoolSize - 1 - i;
        }
        d_free_count_ = kRegionPoolSize;
    }

    void process(const Sample* in, size_t n, uint64_t abs_sample)
    {
        size_t consumed = 0;
        while (consumed < n) {
            if (state_ == SEARCH)
                consumed += process_search(in + consumed, n - consumed,
                                           abs_sample + consumed);
            else if (state_ == IN_REGION)
                consumed += process_region(in + consumed, n - consumed,
                                           abs_sample + consumed);
            else
                consumed += process_capture(in + consumed, n - consumed,
                                            abs_sample + consumed);
        }
    }

    bool region_ready() const { return d_ready_count_ != 0; }

    RegionHandle take_region()
    {
        const RegionHandle handle = d_ready_regions_[d_ready_head_];
        d_ready_head_ = (d_ready_head_ + 1) % kRegionPoolSize;
        --d_ready_count_;
        return handle;
    }

    const Region& region(RegionHandle handle) const { return d_region_pool_[handle]; }

    void release_region(RegionHandle handle)
    {
        if (handle == kInvalidRegion)
            return;
        d_region_pool_[handle].samples.clear();
        std::lock_guard<std::mutex> lock(d_pool_mutex_);
        d_free_regions_[d_free_count_++] = handle;
    }

    uint64_t dropped_regions() const { return d_dropped_regions_; }

    /**
     * Force-close an in-progress region.  Called when the input stream ends so
     * a packet whose tail reaches the end of the stream is still emitted.
     */
    void flush_region()
    {
        if (state_ == IN_REGION) {
            finish_region();
            state_ = SEARCH;
            low_count_ = 0;
        }
    }

    size_t pre_trigger() const { return pre_trigger_; }
    void set_pre_trigger(size_t v)
    {
        pre_trigger_ = v;
        pre_ring_ = RingBufferT<Sample>(pre_trigger_);
        max_region_samples_ = std::max<size_t>(
            pre_trigger_ + std::max<size_t>(post_trigger_capture_, 300000),
            524288);
        for (auto& region : d_region_pool_) {
            if (region.samples.capacity() < max_region_samples_)
                region.samples.reserve(max_region_samples_);
        }
        reset();
    }

    void reset()
    {
        state_ = SEARCH;
        low_count_ = 0;
        gate_.reset();
        pre_ring_.clear();
        d_block_phase_ = 0;
        d_ready_head_ = 0;
        d_ready_tail_ = 0;
        d_ready_count_ = 0;
        d_active_region_ = kInvalidRegion;
        capture_end_abs_ = 0;
        d_dropped_regions_ = 0;
        std::lock_guard<std::mutex> lock(d_pool_mutex_);
        d_free_count_ = 0;
        for (size_t i = 0; i < kRegionPoolSize; ++i) {
            d_region_pool_[i].samples.clear();
            d_free_regions_[d_free_count_++] = kRegionPoolSize - 1 - i;
        }
    }

private:
    // SEARCH is block-oriented: one iteration handles up to a complete
    // D-sample gate block.  Ring maintenance is a bulk memcpy and only the
    // first `neigh_len_` samples of each block enter the energy sum.
    size_t process_search(const Sample* in,
                          size_t n,
                          uint64_t abs_sample)
    {
        size_t consumed = 0;
        while (consumed < n && state_ == SEARCH) {
            const size_t block_left = gate_decimation_ - d_block_phase_;
            const size_t take = std::min(block_left, n - consumed);
            const size_t energy_count =
                (d_block_phase_ < neigh_len_)
                    ? std::min(take, neigh_len_ - d_block_phase_)
                    : 0;
            for (size_t j = 0; j < energy_count; ++j)
                gate_.accumulate(in[consumed + j]);

            pre_ring_.push(in + consumed, take);
            d_block_phase_ += take;
            consumed += take;
            if (d_block_phase_ == gate_decimation_) {
                d_block_phase_ = 0;
                update_gate(abs_sample + consumed - 1);
            }
        }
        return consumed;
    }

    // IN_REGION retains raw IQ in block-sized inserts until the gate remains
    // low for the configured holdoff.
    size_t process_region(const Sample* in,
                          size_t n,
                          uint64_t abs_sample)
    {
        size_t consumed = 0;
        while (consumed < n && state_ == IN_REGION) {
            const size_t block_left = gate_decimation_ - d_block_phase_;
            const size_t take = std::min(block_left, n - consumed);
            const size_t energy_count =
                (d_block_phase_ < neigh_len_)
                    ? std::min(take, neigh_len_ - d_block_phase_)
                    : 0;
            for (size_t j = 0; j < energy_count; ++j)
                gate_.accumulate(in[consumed + j]);

            pre_ring_.push(in + consumed, take);
            if (d_active_region_ != kInvalidRegion) {
                auto& samples = d_region_pool_[d_active_region_].samples;
                if (samples.size() + take <= max_region_samples_) {
                    samples.insert(samples.end(), in + consumed, in + consumed + take);
                } else {
                    const RegionHandle overflow = d_active_region_;
                    d_active_region_ = kInvalidRegion;
                    release_region(overflow);
                    ++d_dropped_regions_;
                }
            }
            d_block_phase_ += take;
            consumed += take;
            if (d_block_phase_ == gate_decimation_) {
                d_block_phase_ = 0;
                update_gate(abs_sample + consumed - 1);
            }
        }
        return consumed;
    }

    // Once the energy gate closes, no more detection math is needed.  Copy in
    // bulk until the conservative trigger-relative horizon is present.  Since
    // packet_start is at or before the delayed energy trigger, this contains
    // every sample through packet_start + post_trigger_capture_.
    size_t process_capture(const Sample* in,
                           size_t n,
                           uint64_t abs_sample)
    {
        if (abs_sample >= capture_end_abs_) {
            finish_region();
            state_ = SEARCH;
            return 0;
        }
        const uint64_t remaining64 = capture_end_abs_ - abs_sample;
        const size_t take = static_cast<size_t>(
            std::min<uint64_t>(remaining64, static_cast<uint64_t>(n)));
        if (d_active_region_ != kInvalidRegion) {
            auto& samples = d_region_pool_[d_active_region_].samples;
            if (samples.size() + take <= max_region_samples_) {
                samples.insert(samples.end(), in, in + take);
            } else {
                const RegionHandle overflow = d_active_region_;
                d_active_region_ = kInvalidRegion;
                release_region(overflow);
                ++d_dropped_regions_;
            }
        }
        if (abs_sample + take >= capture_end_abs_) {
            finish_region();
            state_ = SEARCH;
        }
        return take;
    }

    void update_gate(uint64_t sample)
    {
        const bool above_threshold = gate_.finish_block();
        if (state_ == SEARCH) {
            if (!above_threshold)
                return;

            state_ = IN_REGION;
            d_active_region_ = acquire_region();
            if (d_active_region_ != kInvalidRegion) {
                Region& region = d_region_pool_[d_active_region_];
                region.samples.resize(pre_ring_.logical_size);
                pre_ring_.copy_to(region.samples.data());
                region.candidate_offset = region.samples.size() - 1;
                region.start_abs = (sample >= region.candidate_offset)
                                       ? sample - region.candidate_offset
                                       : 0;
                capture_end_abs_ = sample + 1 + post_trigger_capture_;
            } else {
                ++d_dropped_regions_;
            }
            low_count_ = 0;
            return;
        }

        if (above_threshold) {
            low_count_ = 0;
        } else if (++low_count_ >= holdoff_decimated_) {
            if (post_trigger_capture_ > 0 && sample + 1 < capture_end_abs_) {
                state_ = CAPTURE;
            } else {
                finish_region();
                state_ = SEARCH;
            }
            low_count_ = 0;
        }
    }

    RegionHandle acquire_region()
    {
        std::lock_guard<std::mutex> lock(d_pool_mutex_);
        if (d_free_count_ == 0)
            return kInvalidRegion;
        return d_free_regions_[--d_free_count_];
    }

    void finish_region()
    {
        if (d_active_region_ == kInvalidRegion)
            return;
        if (d_ready_count_ < kRegionPoolSize) {
            d_ready_regions_[d_ready_tail_] = d_active_region_;
            d_ready_tail_ = (d_ready_tail_ + 1) % kRegionPoolSize;
            ++d_ready_count_;
        } else {
            release_region(d_active_region_);
            ++d_dropped_regions_;
        }
        d_active_region_ = kInvalidRegion;
    }

    enum State { SEARCH, IN_REGION, CAPTURE };
    size_t pre_trigger_;
    size_t gate_decimation_;
    size_t gate_window_;
    size_t holdoff_decimated_;
    size_t post_trigger_capture_;
    size_t neigh_len_;   // |x|^2 samples summed per decimated block (16)
    DetectorEnergyGate<Sample> gate_;
    RingBufferT<Sample> pre_ring_;
    size_t max_region_samples_;
    State state_ = SEARCH;
    std::array<Region, kRegionPoolSize> d_region_pool_;
    std::array<RegionHandle, kRegionPoolSize> d_free_regions_{};
    std::array<RegionHandle, kRegionPoolSize> d_ready_regions_{};
    mutable std::mutex d_pool_mutex_;
    size_t d_free_count_ = 0;
    size_t d_ready_head_ = 0;
    size_t d_ready_tail_ = 0;
    size_t d_ready_count_ = 0;
    RegionHandle d_active_region_ = kInvalidRegion;
    uint64_t d_dropped_regions_ = 0;
    size_t d_block_phase_ = 0;
    size_t low_count_ = 0;
    uint64_t capture_end_abs_ = 0;
};

using UwbDetectorStateMachine = UwbDetectorStateMachineT<std::complex<float>>;
using UwbDetectorStateMachineSc16 =
    UwbDetectorStateMachineT<std::complex<int16_t>>;

extern template class UwbDetectorStateMachineT<std::complex<float>>;
extern template class UwbDetectorStateMachineT<std::complex<int16_t>>;

} } // namespace hrp::rx
} // namespace openuwb
