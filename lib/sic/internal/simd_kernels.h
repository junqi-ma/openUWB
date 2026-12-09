/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Private SIMD entry points for the openuwb_sic implementation.
 *
 * Every function is implemented ONCE in lib/sic/common/simd_kernels.cc and is
 * gated there by the compile-time UWB_SIMD_HAVE_AVX2 switch from
 * <openuwb/support/simd_config.h>.  There is NO runtime CPUID dispatch and NO
 * __attribute__((target(...))): a scalar-debug build compiles only the scalar
 * reference, an AVX2/AVX-512 build compiles the vector kernel.  This is the
 * single home that replaces the scattered __builtin_cpu_supports("avx2") /
 * target-attribute / bare #if defined(__AVX2__) bodies.
 *
 * NOT installed; never included from public headers, apps or tests.
 */

#pragma once

#include <complex>
#include <cstddef>
#include <cstdint>

namespace openuwb {
namespace sic {
namespace detail {

// Strict finite scan over a complex window (the discrete estimator input gate).
// True <=> every real/imag float is finite.
bool scan_finite_cf(const std::complex<float>* y, size_t count) noexcept;

// dst[i] = src[i] * scale for a complex buffer, returning false (and stopping)
// if any source sample is non-finite.  Safe when src == dst.  Bit-identical to
// the element-wise scalar multiply on the AVX2 path.
bool scale_copy_checked_cf(const std::complex<float>* src,
                           std::complex<float>* dst,
                           size_t count,
                           float scale) noexcept;

// Fused ||y||^2 / ||out||^2 over [start, end) with double accumulation.
void compute_roi_energies_impl(const std::complex<float>* y,
                               const std::complex<float>* out,
                               int64_t start,
                               int64_t end,
                               double& e_y,
                               double& e_out) noexcept;

// Finite scan over the visible complex prefix (empirical L1 input gate).
bool scan_prefix_finite(const std::complex<float>* y, size_t n_cplx) noexcept;

// --- Empirical steady-state L1 kernels (unified/empirical_l1.cc) -----------

// dst[k] += (ar + j*ai) * pk[k] over interleaved complex floats.
void accum_rotated_symbol(const float* pk,
                          float ar,
                          float ai,
                          float* dst,
                          size_t n_cplx) noexcept;

// sum_i a[i] * conj(b[i]) over interleaved complex floats.
void complex_dot_conj(const float* a,
                      const float* b,
                      size_t n_cplx,
                      double& dre_out,
                      double& dim_out) noexcept;

// ||y||^2 and sum y * conj(s_ref) on one SYMBOL segment in one pass.
void measure_symbol_energy_and_dot(const float* pyf,
                                   const float* psf,
                                   size_t len,
                                   double& ey_out,
                                   double& dot_re_out,
                                   double& dot_im_out) noexcept;

// out = y - (kr + j*ki) * s_ref, optionally emitting i_hat, and ||out||^2.
double subtract_scaled_symbol_measure(const float* pyf,
                                      const float* psf,
                                      float kr,
                                      float ki,
                                      size_t len,
                                      float* poutf,
                                      float* pihatf) noexcept;

double subtract_scaled_symbol_measure_no_ihat(const float* pyf,
                                              const float* psf,
                                              float kr,
                                              float ki,
                                              size_t len,
                                              float* poutf) noexcept;

} // namespace detail
} // namespace sic
} // namespace openuwb
