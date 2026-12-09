// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <complex>
#include <cstddef>

#include "openuwb/support/api.h"

namespace openuwb { namespace dsp {

// Hand-written replacements for the former external vector kernels.  These are the
// only vector primitives the DSP/PHY/SIC layers may use; their backend is
// selected at compile time by UWB_SIMD (see cmake/Modules/UwbSimd.cmake):
// SCALAR builds compile pure C++ loops, AVX2 builds compile the AVX2/FMA
// kernels in lib/dsp/vec_ops.cc.  The header itself is ISA-neutral so it
// can stay in the installed public surface.

// sum_k a[k] * conj(b[k])   (incl. the former unaligned variant)
UWB_API std::complex<float> conjugate_dot_cf32(const std::complex<float>* a,
                                               const std::complex<float>* b,
                                               std::size_t n);

// out[k] = a[k] * b[k]
UWB_API void mul_cf32(std::complex<float>* out,
                      const std::complex<float>* a,
                      const std::complex<float>* b,
                      std::size_t n);

// out[k] = in[k] * scalar
UWB_API void scale_cf32(std::complex<float>* out,
                        const std::complex<float>* in,
                        std::complex<float> scalar,
                        std::size_t n);

// out[k] = a[k] * scalar
UWB_API void scale_f32(float* out, const float* in, float scalar, std::size_t n);

// out[k] = (float)in[k]
UWB_API void convert_f64_to_f32(float* out, const double* in, std::size_t n);

// out[k] = (re[k], im[k])
UWB_API void interleave_f32_to_cf32(std::complex<float>* out,
                                    const float* re,
                                    const float* im,
                                    std::size_t n);

} } // namespace openuwb::dsp
