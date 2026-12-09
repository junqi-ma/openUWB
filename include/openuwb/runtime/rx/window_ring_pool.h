/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Lock-free SPSC SC16 window ring pool and SC16 -> CF32 conversion kernels
 * shared by the RX runtime engines.
 */

#pragma once

#include <openuwb/support/api.h>
#include <openuwb/support/simd_config.h>

#include <atomic>
#include <chrono>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace openuwb {
namespace runtime { namespace rx {

enum class SlotState : uint32_t {
    Free = 0,
    Filling = 1,
    Ready = 2,
    Reading = 3
};

// ---------------------------------------------------------------------------
// Conversion kernels
// ---------------------------------------------------------------------------
UWB_API void sc16_to_cf32_scalar(const std::complex<int16_t>* in,
                                 std::complex<float>* out,
                                 size_t n,
                                 float scale = 1.0f / 32768.0f);

UWB_API void sc16_to_cf32_avx2(const std::complex<int16_t>* in,
                               std::complex<float>* out,
                               size_t n,
                               float scale = 1.0f / 32768.0f);

inline void sc16_to_cf32(const std::complex<int16_t>* in,
                         std::complex<float>* out,
                         size_t n,
                         float scale = 1.0f / 32768.0f)
{
#if UWB_SIMD_HAVE_AVX2
    sc16_to_cf32_avx2(in, out, n, scale);
#else
    sc16_to_cf32_scalar(in, out, n, scale);
#endif
}

struct Sc16WindowSlot {
    alignas(64) std::atomic<SlotState> state{SlotState::Free};
    uint64_t window_id = 0;
    int64_t native_start_abs = 0;
    size_t native_count = 0;
    double native_rate = 0.0;
    double work_rate = 0.0;
    std::chrono::steady_clock::time_point push_time;
    std::vector<std::complex<int16_t>> sc16_samples;
};

// ---------------------------------------------------------------------------
// Lock-free SPSC Ring Pool
// ---------------------------------------------------------------------------
class UWB_API Sc16WindowRingPool {
public:
    explicit Sc16WindowRingPool(size_t capacity, size_t slot_sample_capacity);
    ~Sc16WindowRingPool();

    size_t capacity() const { return capacity_; }

    // Producer methods
    Sc16WindowSlot* acquire_filling_slot();
    bool publish_ready_slot(Sc16WindowSlot* slot);
    void abort_filling_slot(Sc16WindowSlot* slot);

    // Consumer methods
    Sc16WindowSlot* acquire_ready_slot();
    void release_reading_slot(Sc16WindowSlot* slot);

private:
    const size_t capacity_;
    const size_t slot_sample_capacity_;
    std::vector<std::unique_ptr<Sc16WindowSlot>> slots_;

    alignas(64) std::atomic<size_t> write_idx_{0};
    alignas(64) std::atomic<size_t> read_idx_{0};
};

} // namespace rx
} // namespace runtime
} // namespace openuwb
