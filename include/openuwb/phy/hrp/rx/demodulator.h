// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <openuwb/phy/hrp/rx/demod_diagnostics.h>
#include <openuwb/phy/hrp/rx/demod_scratch.h>
#include <openuwb/phy/hrp/rx/demod_config.h>
#include <openuwb/phy/hrp/rx/demod_result.h>
#include <openuwb/support/simd_config.h>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace openuwb::hrp::rx {
// Materialize [lo, hi) in the caller-owned work window before it is read.
// The callback must be synchronous and non-throwing.
struct WorkSampleProvider {
    void (*ensure_range)(void*, size_t, size_t) noexcept = nullptr;
    void* ctx = nullptr;

    void ensure(size_t lo, size_t hi) const noexcept
    {
        if (ensure_range && lo < hi)
            ensure_range(ctx, lo, hi);
    }
};

// Full-packet entry point. rx uses work-rate samples. predicted_start and
// window_start are absolute work coordinates; stages use window-relative
// coordinates internally. Published origin fields are rebased once; soft-chip
// and local diagnostic positions retain their stage coordinate conventions.
DemodResult demodulate_burst(const std::complex<float>* rx, size_t n,
    const DemodConfig& cfg, uint64_t packet_id, int64_t predicted_start,
    int64_t window_start, const std::vector<std::complex<float>>& sync_template,
    DemodWorkspace& workspace, DemodDiagnostics* diag = nullptr,
    const WorkSampleProvider* provider = nullptr);

// Continue from the preceding demodulation of the same work window using
// the same workspace. Keep the profile settings from the first attempt,
// except for cir.soft_chip_mode. Moving prior reuses its owned CIR buffers.
DemodResult demodulate_burst_from_cir(const std::complex<float>* rx, size_t n,
    const DemodConfig& cfg, int64_t window_start, DemodResult prior,
    DemodWorkspace& workspace, DemodDiagnostics* diag = nullptr,
    const WorkSampleProvider* provider = nullptr);

} // namespace openuwb::hrp::rx

namespace openuwb {
namespace hrp {
namespace rx {

/// Stateful single-packet demodulator: owns the config and the preallocated
/// scratch, and exposes the zero-allocation run() path.
class BurstDemodulator {
public:
    explicit BurstDemodulator(DemodConfig cfg, size_t max_samples)
        : capacity_(max_samples), config_(std::move(cfg))
    {
        scratch_.reserve(max_samples);
    }

    const DemodConfig& config() const { return config_; }
    DemodConfig& config() { return config_; }
    openuwb::hrp::rx::DemodWorkspace& scratch() { return scratch_; }

    openuwb::hrp::rx::DemodResult run(const std::complex<float>* iq, size_t n,
                           uint64_t packet_id, int64_t seed,
                           const std::vector<std::complex<float>>& sync,
                           openuwb::hrp::rx::DemodDiagnostics* diag = nullptr)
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
        return openuwb::hrp::rx::demodulate_burst(
            iq, n, config_, packet_id, seed, 0, sync, scratch_, diag);
    }

    static constexpr bool avx2_enabled() { return UWB_SIMD_HAVE_AVX2 != 0; }
    static constexpr const char* pipeline_name()
    {
        return avx2_enabled() ? "hrp_rx_avx2_fma" : "hrp_rx_portable";
    }

private:
    size_t capacity_;
    DemodConfig config_;
    openuwb::hrp::rx::DemodWorkspace scratch_;
};

} // namespace rx
} // namespace hrp
} // namespace openuwb
