/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * CF32 -> SC16 quantization primitive with peak auto-scaling, NaN/Inf
 * fail-closed guard, and saturation counting.
 */
#pragma once

#include <openuwb/support/api.h>

#include <complex>
#include <cstddef>
#include <cstdint>

namespace openuwb {
namespace dsp {

struct Sc16QuantizeStats {
    size_t samples = 0;
    size_t saturated = 0;
    float peak_abs = 0.0f;
    float scale_used = 0.0f;
    bool has_non_finite = false;
};

/// Quantize CF32 samples into complex<int16_t> (interleaved I/Q).
/// If `scale <= 0.0f`, auto-scales using `32767.0f * 0.99f / max(|re|, |im|)`.
/// Returns false (fail-closed) if any non-finite input is encountered or
/// arguments are invalid.
UWB_API bool quantize_cf32_to_sc16(const std::complex<float>* in,
                                   size_t n,
                                   float scale,
                                   std::complex<int16_t>* out,
                                   Sc16QuantizeStats* stats = nullptr);

/// Overload writing directly to interleaved int16_t[2*n] buffer.
UWB_API bool quantize_cf32_to_sc16(const std::complex<float>* in,
                                   size_t n,
                                   float scale,
                                   int16_t* out_iq,
                                   Sc16QuantizeStats* stats = nullptr);

} // namespace dsp
} // namespace openuwb
