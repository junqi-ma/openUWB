/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * FNV-1a-64 primitives shared by every domain that needs a content key.
 *
 * The byte order is deliberately explicit per overload because the historical
 * call sites did not all agree: the SYNC/SFD cache keys feed multi-byte values
 * little-endian (host-independent), while the SIC identity hashes mix raw
 * host-endian words (memcpy style).  Both spellings are reproduced here so a
 * migration can keep each key bit-for-bit identical; never "normalise" one to
 * the other without re-baselining the callers' QA.
 *
 * Header-only, stateless, allocation-free, no I/O, no exceptions.
 */

#pragma once

#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace openuwb {
namespace support {

/// FNV-1a-64 offset basis and prime (the canonical 64-bit constants).
inline constexpr uint64_t kFnv1a64Offset = 14695981039346656037ULL;
inline constexpr uint64_t kFnv1a64Prime = 1099511628211ULL;

/// Mixed state after feeding `count` raw bytes of `data`.
inline uint64_t fnv1a64_bytes(uint64_t h, const void* data,
                              size_t count) noexcept
{
    const uint8_t* p = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < count; ++i) {
        h ^= static_cast<uint64_t>(p[i]);
        h *= kFnv1a64Prime;
    }
    return h;
}

/// Feed the four little-endian bytes of `v` (host-independent).  Matches the
/// historical sfdx/demod fnv1a_u32 helper.
inline uint64_t fnv1a64_u32_le(uint64_t h, uint32_t v) noexcept
{
    uint8_t buf[4];
    for (size_t i = 0; i < sizeof(buf); ++i)
        buf[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xffu);
    return fnv1a64_bytes(h, buf, sizeof(buf));
}

/// Feed the eight little-endian bytes of `v` (host-independent).  Matches the
/// historical sfdx/demod fnv1a_u64 helper.
inline uint64_t fnv1a64_u64_le(uint64_t h, uint64_t v) noexcept
{
    uint8_t buf[8];
    for (size_t i = 0; i < sizeof(buf); ++i)
        buf[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xffu);
    return fnv1a64_bytes(h, buf, sizeof(buf));
}

/// Feed the eight raw host-endian bytes of `v`.  This is the SIC identity
/// convention (hash_mix_u64): it hashes the in-memory representation, so the
/// cache keys only have to agree with their own producers.
inline uint64_t fnv1a64_u64(uint64_t h, uint64_t v) noexcept
{
    return fnv1a64_bytes(h, &v, sizeof(v));
}

inline uint64_t fnv1a64_i64(uint64_t h, int64_t v) noexcept
{
    return fnv1a64_u64(h, static_cast<uint64_t>(v));
}

/// Feed the 32-bit IEEE-754 bit pattern of `v`.
inline uint64_t fnv1a64_f32(uint64_t h, float v) noexcept
{
    return fnv1a64_bytes(h, &v, sizeof(v));
}

/// Feed the 64-bit IEEE-754 bit pattern of `v`.
inline uint64_t fnv1a64_f64(uint64_t h, double v) noexcept
{
    return fnv1a64_bytes(h, &v, sizeof(v));
}

/// Feed real then imaginary float words (the SIC complex/template convention).
inline uint64_t fnv1a64_cf32(uint64_t h, std::complex<float> v) noexcept
{
    const float re = v.real();
    const float im = v.imag();
    h = fnv1a64_bytes(h, &re, sizeof(re));
    return fnv1a64_bytes(h, &im, sizeof(im));
}

/// Feed `bytes` bytes of `data` as 8-byte words plus a byte tail.  Matches the
/// historical unified-SIC hash_words64 (unaligned-safe memcpy loads), which is
/// what makes the unified template identity reproduce over a CF32 buffer.
inline uint64_t fnv1a64_word64(uint64_t h, const void* data,
                               size_t bytes) noexcept
{
    const uint8_t* p8 = static_cast<const uint8_t*>(data);
    const size_t n64 = bytes / 8;
    for (size_t i = 0; i < n64; ++i) {
        uint64_t word = 0;
        std::memcpy(&word, p8 + i * 8, sizeof(word));
        h = (h ^ word) * kFnv1a64Prime;
    }
    const uint8_t* tail = p8 + n64 * 8;
    for (size_t i = 0; i < (bytes & 7); ++i)
        h = (h ^ static_cast<uint64_t>(tail[i])) * kFnv1a64Prime;
    return h;
}

} // namespace support
} // namespace openuwb
