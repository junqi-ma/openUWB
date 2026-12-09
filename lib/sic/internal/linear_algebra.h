/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Private linear-algebra primitives shared by the parametric preamble core
 * (Householder QR + Jacobi cond2 SVD) and the discrete Ridge-LS estimator
 * (Hermitian Jacobi eigenvalues + Cholesky).  Implemented once in
 * lib/sic/common/linear_algebra.cc.  NOT installed.
 */

#pragma once

#include <complex>
#include <cstddef>

namespace openuwb {
namespace sic {
namespace detail {

using la_cd = std::complex<double>;

constexpr size_t kLaMaxPaths = 16;   // kSicMaxPaths
constexpr int kHermitianSweeps = 24;

// Householder QR of A (column-major, M x K) with a single RHS transform in
// place (b <- Q^H b).  v is a length-M workspace.  The upper triangle of A holds
// the factor R on success.  Does NOT report a condition number.
bool qr_factor_rhs(la_cd* A, size_t M, size_t K, la_cd* b, la_cd* v) noexcept;

// Back-substitute R h = b (R upper triangle of column-major A).
bool qr_solve(const la_cd* A, size_t M, size_t K, const la_cd* b,
              la_cd* h) noexcept;

// cond2 of a K x K complex matrix (column-major) by a one-sided complex Jacobi
// SVD.  Returns false for a non-finite or numerically rank-deficient factor.
bool jacobi_cond2(const la_cd* Rin, size_t K, double* cond_out) noexcept;

// One-sided cyclic Hermitian Jacobi eigensolver (eigenvalues only).  `a` is
// row-major K x K Hermitian and is destroyed.
bool hermitian_eigenvalues(la_cd* a, size_t k, double* ev) noexcept;

// Lower Cholesky factor A = L L^H, row-major.  A is not modified.
bool cholesky_lower(const la_cd* a, size_t k, la_cd* l) noexcept;

} // namespace detail
} // namespace sic
} // namespace openuwb
