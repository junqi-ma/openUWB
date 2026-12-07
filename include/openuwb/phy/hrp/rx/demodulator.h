// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <openuwb/phy/hrp/rx/demod_scratch.h>
#include <openuwb/phy/hrp/rx/demod_config.h>
#include <openuwb/phy/hrp/rx/demod_result.h>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace openuwb::hrp::rx::core {
// Full-packet entry point. rx uses work-rate samples. predicted_start and
// window_start are absolute work coordinates; stages use window-relative
// coordinates internally. Published origin fields are rebased once; soft-chip
// and local diagnostic positions retain their stage coordinate conventions.
DemodResult demodulate_one(const std::complex<float>* rx, size_t n,
    const openuwb::hrp::rx::HrpDemodConfig& profile, uint64_t packet_id, int64_t predicted_start,
    int64_t window_start, const std::vector<std::complex<float>>& template_wf,
    DemodScratch& scratch);


/// Stateless convenience entry point with the standard burst signature.
inline DemodResult demodulate_burst(
    const std::complex<float>* rx, size_t n,
    const openuwb::hrp::rx::HrpDemodConfig& cfg, uint64_t packet_id,
    int64_t predicted_start, int64_t window_start,
    const std::vector<std::complex<float>>& sync_template,
    DemodScratch& scratch)
{
    return demodulate_one(rx, n, cfg, packet_id, predicted_start, window_start,
                          sync_template, scratch);
}

} // namespace openuwb::hrp::rx::core

namespace openuwb {
namespace hrp {
namespace rx {

/// Stateful single-packet demodulator: owns the config and the preallocated
/// scratch, and exposes the same zero-allocation run() path as the old
/// openuwb::hrp::rx::BurstDemodulator (which it replaces).
class BurstDemodulator {
public:
    struct Options {
        bool fast_sfd;
        bool fast_cfo_rotation;
        bool seed_refine_tail;
        bool softchip_on_demand;
        bool fused_payload_cmf;
        bool fused_phr_cmf;
        bool diagnose_fir_segments;

        Options()
            : fast_sfd(false), fast_cfo_rotation(false), seed_refine_tail(false),
              softchip_on_demand(false), fused_payload_cmf(false),
              fused_phr_cmf(false), diagnose_fir_segments(false)
        {
        }
        Options(bool sfd, bool cfo, bool seed, bool soft,
                bool fused_payload = false, bool fused_phr = false,
                bool diagnose_fir = false)
            : fast_sfd(sfd), fast_cfo_rotation(cfo), seed_refine_tail(seed),
              softchip_on_demand(soft), fused_payload_cmf(fused_payload),
              fused_phr_cmf(fused_phr),
              diagnose_fir_segments(diagnose_fir)
        {
        }

        Options normalized() const
        {
            Options out = *this;
            out.softchip_on_demand = softchip_on_demand ||
                                     fused_payload_cmf || fused_phr_cmf;
            out.fused_payload_cmf = fused_payload_cmf || fused_phr_cmf;
            return out;
        }
    };

    BurstDemodulator(size_t max_samples, size_t code,
                     const Options& options = Options{})
        : capacity_(max_samples),
          profile_(openuwb::hrp::rx::HrpDemodConfig::Default())
    {
        if (max_samples == 0 || code < 9 || code > 12)
            throw std::invalid_argument("unsupported RX capacity/code");
        const Options effective = options.normalized();
        profile_.code_index = code;
        profile_.timing_search_margin = 256;
        profile_.timing_coarse_stride = 1;
        profile_.rx_fast_sfd = effective.fast_sfd;
        profile_.rx_fast_cfo_rotation = effective.fast_cfo_rotation;
        profile_.rx_seed_refine_tail = effective.seed_refine_tail;
        profile_.rx_softchip_on_demand = effective.softchip_on_demand;
        profile_.rx_fused_payload_cmf = effective.fused_payload_cmf;
        profile_.rx_fused_phr_cmf = effective.fused_phr_cmf;
        scratch_.diagnose_fir_segments = effective.diagnose_fir_segments;
        scratch_.reserve(max_samples);
    }

    explicit BurstDemodulator(HrpDemodConfig cfg, size_t max_samples)
        : capacity_(max_samples), profile_(std::move(cfg))
    {
        scratch_.reserve(max_samples);
    }

    const HrpDemodConfig& config() const { return profile_; }
    HrpDemodConfig& config() { return profile_; }
    openuwb::hrp::rx::core::DemodScratch& scratch() { return scratch_; }

    openuwb::hrp::rx::DemodResult run(const std::complex<float>* iq, size_t n,
                           uint64_t packet_id, int64_t seed,
                           const std::vector<std::complex<float>>& sync)
    {
        if (!iq || n == 0 || n > capacity_ || seed < 0 ||
            seed >= static_cast<int64_t>(n) || sync.size() != 1016) {
            openuwb::hrp::rx::DemodResult result;
            result.status = openuwb::hrp::rx::DemodStatus::InvalidInput;
            result.packet_id = packet_id;
            result.predicted_start_sample = seed;
            result.window_start_sample = 0;
            result.input_sample_count = n;
            return result;
        }
        return openuwb::hrp::rx::core::demodulate_one(
            iq, n, profile_, packet_id, seed, 0, sync, scratch_);
    }

    static constexpr bool avx2_enabled() { return UWB_CIR_FIR_HAVE_AVX2 != 0; }
    static constexpr const char* pipeline_name()
    {
        return avx2_enabled() ? "mature_rx_avx2_fma" : "mature_rx_portable";
    }

private:
    size_t capacity_;
    HrpDemodConfig profile_;
    openuwb::hrp::rx::core::DemodScratch scratch_;
};

} // namespace rx
} // namespace hrp
} // namespace openuwb
