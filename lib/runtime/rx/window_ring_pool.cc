// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * SC16 window ring pool and SC16 -> CF32 conversion kernels for the
 * scheduled RX engine.
 *
 * Split out of scheduled_rx_engine.cc so the lock-free SPSC ring and the
 * conversion kernels can be reviewed and tested independently from the
 * scheduler / worker orchestration.  Behaviour is unchanged.
 */

#include <openuwb/runtime/rx/scheduled_rx_engine.h>

#include <cstddef>
#include <cstdint>
#include <memory>

#if defined(__AVX2__) && defined(__FMA__)
#include <immintrin.h>
#endif

namespace openuwb {
namespace runtime { namespace rx {

// ---------------------------------------------------------------------------
// Conversion kernels
// ---------------------------------------------------------------------------
void sc16_to_cf32_scalar(const std::complex<int16_t>* in,
                         std::complex<float>* out,
                         size_t n,
                         float scale)
{
    for (size_t i = 0; i < n; ++i) {
        out[i] = std::complex<float>(
            static_cast<float>(in[i].real()) * scale,
            static_cast<float>(in[i].imag()) * scale);
    }
}

void sc16_to_cf32_avx2(const std::complex<int16_t>* in,
                       std::complex<float>* out,
                       size_t n,
                       float scale)
{
#if defined(__AVX2__) && defined(__FMA__)
    size_t i = 0;
    const __m256 v_scale = _mm256_set1_ps(scale);

    for (; i + 8 <= n; i += 8) {
        __m128i in_lo = _mm_loadu_si128(reinterpret_cast<const __m128i*>(in + i));
        __m128i in_hi = _mm_loadu_si128(reinterpret_cast<const __m128i*>(in + i + 4));

        __m256i i32_lo = _mm256_cvtepi16_epi32(in_lo);
        __m256i i32_hi = _mm256_cvtepi16_epi32(in_hi);

        __m256 f32_lo = _mm256_cvtepi32_ps(i32_lo);
        __m256 f32_hi = _mm256_cvtepi32_ps(i32_hi);

        __m256 scaled_lo = _mm256_mul_ps(f32_lo, v_scale);
        __m256 scaled_hi = _mm256_mul_ps(f32_hi, v_scale);

        _mm256_storeu_ps(reinterpret_cast<float*>(out + i), scaled_lo);
        _mm256_storeu_ps(reinterpret_cast<float*>(out + i + 4), scaled_hi);
    }

    for (; i < n; ++i) {
        out[i] = std::complex<float>(
            static_cast<float>(in[i].real()) * scale,
            static_cast<float>(in[i].imag()) * scale);
    }
#else
    sc16_to_cf32_scalar(in, out, n, scale);
#endif
}

// ---------------------------------------------------------------------------
// Lock-free SPSC Ring Pool
// ---------------------------------------------------------------------------
Sc16WindowRingPool::Sc16WindowRingPool(size_t capacity, size_t slot_sample_capacity)
    : capacity_(capacity > 0 ? capacity : 1),
      slot_sample_capacity_(slot_sample_capacity)
{
    slots_.reserve(capacity_);
    for (size_t i = 0; i < capacity_; ++i) {
        auto slot = std::make_unique<Sc16WindowSlot>();
        slot->sc16_samples.resize(slot_sample_capacity_);
        slot->state.store(SlotState::Free, std::memory_order_relaxed);
        slots_.push_back(std::move(slot));
    }
}

Sc16WindowRingPool::~Sc16WindowRingPool() = default;

Sc16WindowSlot* Sc16WindowRingPool::acquire_filling_slot()
{
    size_t w = write_idx_.load(std::memory_order_relaxed);
    size_t idx = w % capacity_;
    Sc16WindowSlot* slot = slots_[idx].get();
    if (slot->state.load(std::memory_order_acquire) == SlotState::Free) {
        slot->state.store(SlotState::Filling, std::memory_order_release);
        return slot;
    }
    return nullptr;
}

bool Sc16WindowRingPool::publish_ready_slot(Sc16WindowSlot* slot)
{
    if (!slot) {
        return false;
    }
    if (slot->state.load(std::memory_order_relaxed) != SlotState::Filling) {
        return false;
    }
    slot->state.store(SlotState::Ready, std::memory_order_release);
    write_idx_.fetch_add(1, std::memory_order_release);
    return true;
}

void Sc16WindowRingPool::abort_filling_slot(Sc16WindowSlot* slot)
{
    if (!slot) {
        return;
    }
    if (slot->state.load(std::memory_order_relaxed) == SlotState::Filling) {
        slot->state.store(SlotState::Free, std::memory_order_release);
    }
}

Sc16WindowSlot* Sc16WindowRingPool::acquire_ready_slot()
{
    size_t r = read_idx_.load(std::memory_order_relaxed);
    size_t w = write_idx_.load(std::memory_order_acquire);
    if (r >= w) {
        return nullptr;
    }
    size_t idx = r % capacity_;
    Sc16WindowSlot* slot = slots_[idx].get();
    if (slot->state.load(std::memory_order_acquire) == SlotState::Ready) {
        slot->state.store(SlotState::Reading, std::memory_order_release);
        return slot;
    }
    return nullptr;
}

void Sc16WindowRingPool::release_reading_slot(Sc16WindowSlot* slot)
{
    if (!slot) {
        return;
    }
    slot->state.store(SlotState::Free, std::memory_order_release);
    read_idx_.fetch_add(1, std::memory_order_release);
}

} // namespace rx
} // namespace runtime
} // namespace openuwb
