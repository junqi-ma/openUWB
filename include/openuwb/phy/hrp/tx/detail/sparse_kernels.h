/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * TX real sparse-pulse kernels for the sparse synthesizer.
 *
 * Each consumer accumulates +/-1 sparse impulses with a per-phase composite
 * kernel.  The historical implementations each had a 100% store-to-load
 * forwarding stall (the next impulse's window overlaps the previous 32-byte
 * store), a data-dependent sign branch and one vzeroupper per impulse.  The
 * kernels below keep the sliding window in registers, fold the sign into an
 * xor mask and are bit-identical to the scalar reference.
 *
 * SIC's complex CFO accumulators live in openuwb/sic/sparse_complex_kernels.h;
 * they are not part of this TX-only header.
 *
 * This is a private implementation header: only phy/hrp/tx internals and
 * dedicated single-module QA may include it.
 */
#pragma once

#include <openuwb/support/api.h>
#include <openuwb/phy/hrp/tx/pulse_event.h>

#include <cstddef>
#include <cstdint>

namespace openuwb {
namespace hrp { namespace tx {
namespace detail {

/// Fast (q, r) decomposition of n*L = q*M + r.  For M == 65 the reciprocal
/// magic 66076420 is exact for n*L < 2^28, which covers every supported packet
/// (n < 2^22, L <= 48).
inline void event_qr(uint32_t n, uint32_t L, uint32_t M, int64_t& q_out,
                     uint32_t& r_out) noexcept
{
    const uint64_t x = static_cast<uint64_t>(n) * static_cast<uint64_t>(L);
    if (M == 65) {
        const uint64_t q = (x * 66076420ull) >> 32;
        q_out = static_cast<int64_t>(q);
        r_out = static_cast<uint32_t>(x - q * 65ull);
        return;
    }
    const uint64_t q = x / M;
    q_out = static_cast<int64_t>(q);
    r_out = static_cast<uint32_t>(x - q * M);
}

/// Layout of the TX real composite kernel table.
///
/// The table is `M` rows of `padded_stride` floats; each row is
///   [0 .. 7]                              = 0
///   [8 .. 8 + stride)                     = g_r[0 .. stride)
///   [8 + stride .. 16 + stride)           = 0
/// with padded_stride == stride + 16 and stride a multiple of 16.  The leading
/// and trailing zeros let the sliding-window kernel read an unaligned 88-float
/// window without a boundary branch.
struct SparseRealKernel {
    const float* table = nullptr;
    size_t padded_stride = 0;
    size_t stride = 0;
    uint32_t interp = 48;
    uint32_t decim = 65;
};

/// Add the response of every event whose composite-kernel start q lies in
/// [tile_q, tile_q + tile_len) to the real tile.
///
/// `tile` must be 64-byte aligned and have room for at least
/// `tile_len + stride + 8` floats.  Events whose q is below tile_q are the
/// caller's carry region and must already be present in `tile`; the function
/// only consumes ascending events inside [tile_q, tile_q + tile_len).
/// `use_simd == false` selects the scalar reference (bit-identical).
/// Returns the number of leading events with q < tile_q + tile_len (i.e. the
/// index of the first event at or past the end of this tile).
UWB_API size_t accumulate_real_polyphase_tile(float* tile,
                                              size_t tile_len,
                                              int64_t tile_q,
                                              const SparseRealKernel& kernel,
                                              const PulseEvent* events,
                                              size_t count,
                                              bool use_simd) noexcept;

/// Saturating SC16 accumulator shared by the TX quantizers.  `saturated`
/// counts every sample (I and Q separately) clamped to [-32768, 32767];
/// `non_finite` reports a NaN/Inf input.  Scalar and SIMD produce identical
/// counters and bits.
struct UWB_API Sc16QuantAccum {
    size_t saturated = 0;
    float peak_abs = 0.0f;
    bool non_finite = false;
};

/// Real tile -> interleaved (I, 0) SC16.  The 16-wide AVX2 kernel fixes two
/// historical defects: a saturating sample was counted once even when both
/// lanes saturated (bitwise OR + popcount), and +Inf / finite values >= 2^31
/// escaped the NaN-only check and wrapped through cvtps_epi32.  Rounding is
/// round-to-nearest-even in the float domain before the conversion, exactly
/// matching the scalar `std::nearbyint` reference.
UWB_API void quantize_real_sc16(const float* src,
                                size_t n,
                                float scale,
                                int16_t* out_iq,
                                Sc16QuantAccum& qa,
                                bool use_simd) noexcept;

/// Real tile -> interleaved (I, Q) SC16 after the digital NCO rotation.
/// Same saturation / finiteness / rounding contract as quantize_real_sc16().
UWB_API void quantize_cfo_sc16(const float* src,
                               size_t n,
                               const float* rot_c,
                               const float* rot_i,
                               float scale,
                               int16_t* out_iq,
                               Sc16QuantAccum& qa,
                               bool use_simd) noexcept;

/// Fused digital NCO + SC16 quantizer.  Computes the block-anchored
/// exp(j * omega * (start_index + i)) in registers without materializing
/// rot_c/rot_i scratch buffers.
UWB_API void quantize_cfo_nco_sc16(const float* src,
                                   size_t n,
                                   int64_t start_index,
                                   double omega,
                                   float scale,
                                   int16_t* out_iq,
                                   Sc16QuantAccum& qa,
                                   bool use_simd) noexcept;

} // namespace detail
} } // namespace hrp::tx
} // namespace openuwb
