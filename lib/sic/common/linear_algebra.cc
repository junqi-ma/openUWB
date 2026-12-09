/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Linear-algebra primitives for the SIC domain (implementation).
 *
 *   - Householder QR + RHS transform and triangular solve (parametric gain fit)
 *   - cond2 via one-sided complex Jacobi SVD of the QR factor R
 *   - Hermitian Jacobi eigenvalues + Cholesky (discrete Ridge-LS active fit)
 *
 * All bodies are moved verbatim from the former per-file anonymous namespaces;
 * no arithmetic, ordering or tolerance changed.
 */

#include <openuwb/sic/preamble_sic_core.h>

#include "internal/common_math.h"
#include "internal/linear_algebra.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <limits>

namespace openuwb {
namespace sic {
namespace detail {

bool jacobi_cond2(const la_cd* Rin, size_t K, double* cond_out) noexcept
{
    la_cd M[kLaMaxPaths][kLaMaxPaths];
    for (size_t j = 0; j < K; ++j)
        for (size_t i = 0; i < K; ++i)
            M[i][j] = Rin[j * K + i];
    for (size_t i = 0; i < K; ++i)
        for (size_t j = 0; j < K; ++j)
            if (!std::isfinite(M[i][j].real()) || !std::isfinite(M[i][j].imag()))
                return false;

    constexpr int kMaxSweeps = 50;
    bool converged = false;
    for (int sweep = 0; sweep < kMaxSweeps && !converged; ++sweep) {
        double worst = 0.0;
        for (size_t p = 0; p + 1 < K; ++p) {
            for (size_t q = p + 1; q < K; ++q) {
                double alpha = 0.0, beta = 0.0;
                la_cd gamma(0.0, 0.0);
                for (size_t i = 0; i < K; ++i) {
                    alpha += std::norm(M[i][p]);
                    beta += std::norm(M[i][q]);
                    gamma += std::conj(M[i][p]) * M[i][q];
                }
                const double mu = std::abs(gamma);
                const double scale = std::sqrt(alpha * beta);
                if (scale > 0.0)
                    worst = std::max(worst, mu / scale);
                // Already (numerically) orthogonal, or a zero column: no rotation.
                if (!(mu > 1e-15 * scale))
                    continue;
                const double theta = 0.5 * (beta - alpha);
                const double r = std::hypot(theta, mu);
                const double np = std::hypot(mu, theta + r);
                const double nm = std::hypot(mu, theta - r);
                if (!(np > 0.0) || !(nm > 0.0))
                    continue;
                const la_cd c0 = gamma / np;
                const la_cd c2((theta + r) / np, 0.0);
                const la_cd c1 = gamma / nm;
                const la_cd c3((theta - r) / nm, 0.0);
                for (size_t i = 0; i < K; ++i) {
                    const la_cd gp = M[i][p];
                    const la_cd gq = M[i][q];
                    M[i][p] = gp * c0 + gq * c2;
                    M[i][q] = gp * c1 + gq * c3;
                }
            }
        }
        converged = (worst < 1e-14);
    }

    double smax = 0.0, smin = std::numeric_limits<double>::infinity();
    for (size_t j = 0; j < K; ++j) {
        double nrm = 0.0;
        for (size_t i = 0; i < K; ++i)
            nrm += std::norm(M[i][j]);
        nrm = std::sqrt(nrm);
        if (!std::isfinite(nrm))
            return false;
        smax = std::max(smax, nrm);
        smin = std::min(smin, nrm);
    }
    if (!(smin > 0.0) || !std::isfinite(smax))
        return false;
    if (cond_out)
        *cond_out = smax / smin;
    return true;
}

bool qr_factor_rhs(la_cd* A, size_t M, size_t K, la_cd* b,
                   la_cd* v) noexcept
{
    double* const Ad = reinterpret_cast<double*>(A);
    double* const bd = reinterpret_cast<double*>(b);
    double* const vd = reinterpret_cast<double*>(v);
    for (size_t k = 0; k < K; ++k) {
        const size_t rk = k * M;
        double nrm = 0.0;
        for (size_t i = k; i < M; ++i) {
            const double xr = Ad[2 * (i + rk)];
            const double xi = Ad[2 * (i + rk) + 1];
            nrm += xr * xr + xi * xi;
        }
        nrm = std::sqrt(nrm);
        if (!(nrm > 0.0) || !std::isfinite(nrm))
            return false;
        const double x0r = Ad[2 * (k + rk)];
        const double x0i = Ad[2 * (k + rk) + 1];
        const double ax = std::hypot(x0r, x0i);
        double phr = 1.0, phi = 0.0;
        if (ax > 1e-300) {
            phr = x0r / ax;
            phi = x0i / ax;
        }
        const double alr = -phr * nrm;
        const double ali = -phi * nrm;
        double vn2 = 0.0;
        for (size_t i = k; i < M; ++i) {
            double vr = Ad[2 * (i + rk)];
            double vi = Ad[2 * (i + rk) + 1];
            if (i == k) {
                vr -= alr;
                vi -= ali;
            }
            vd[2 * i] = vr;
            vd[2 * i + 1] = vi;
            vn2 += vr * vr + vi * vi;
        }
        if (!(vn2 > 0.0) || !std::isfinite(vn2))
            return false;
        const double beta = 2.0 / vn2;
        for (size_t j = k; j < K; ++j) {
            const size_t cj = j * M;
            double dr = 0.0, di = 0.0;
            for (size_t i = k; i < M; ++i) {
                const double vr = vd[2 * i];
                const double vi = vd[2 * i + 1];
                const double ar = Ad[2 * (i + cj)];
                const double ai = Ad[2 * (i + cj) + 1];
                dr += vr * ar + vi * ai;
                di += vr * ai - vi * ar;
            }
            const double cr = beta * dr;
            const double ci = beta * di;
            for (size_t i = k; i < M; ++i) {
                const double vr = vd[2 * i];
                const double vi = vd[2 * i + 1];
                Ad[2 * (i + cj)] -= cr * vr - ci * vi;
                Ad[2 * (i + cj) + 1] -= cr * vi + ci * vr;
            }
        }
        double dbr = 0.0, dbi = 0.0;
        for (size_t i = k; i < M; ++i) {
            const double vr = vd[2 * i];
            const double vi = vd[2 * i + 1];
            const double br = bd[2 * i];
            const double bi = bd[2 * i + 1];
            dbr += vr * br + vi * bi;
            dbi += vr * bi - vi * br;
        }
        const double cbr = beta * dbr;
        const double cbi = beta * dbi;
        for (size_t i = k; i < M; ++i) {
            const double vr = vd[2 * i];
            const double vi = vd[2 * i + 1];
            bd[2 * i] -= cbr * vr - cbi * vi;
            bd[2 * i + 1] -= cbr * vi + cbi * vr;
        }
        if (!std::isfinite(Ad[2 * (k + rk)]) ||
            !std::isfinite(Ad[2 * (k + rk) + 1]))
            return false;
    }
    return true;
}

bool qr_solve(const la_cd* A, size_t M, size_t K, const la_cd* b,
              la_cd* h) noexcept
{
    for (size_t ii = K; ii-- > 0;) {
        la_cd s = b[ii];
        for (size_t j = ii + 1; j < K; ++j)
            s -= A[j * M + ii] * h[j];
        const la_cd piv = A[ii * M + ii];
        if (!(std::abs(piv) > 0.0) || !std::isfinite(std::abs(piv)))
            return false;
        h[ii] = s / piv;
    }
    return true;
}

bool hermitian_eigenvalues(la_cd* a, size_t k, double* ev) noexcept
{
    if (!a || !ev || k == 0)
        return false;

    for (int sweep = 0; sweep < kHermitianSweeps; ++sweep) {
        double off2 = 0.0;
        double diag2 = 0.0;
        for (size_t r = 0; r < k; ++r) {
            const double d = a[r * k + r].real();
            diag2 += d * d;
            for (size_t c = r + 1; c < k; ++c)
                off2 += std::norm(a[r * k + c]);
        }
        const double scale = std::sqrt(diag2) + 1.0;
        if (std::sqrt(off2) <= 1e-15 * scale)
            break;

        for (size_t p = 0; p < k; ++p) {
            for (size_t q = p + 1; q < k; ++q) {
                const la_cd apq = a[p * k + q];
                const double ab = std::abs(apq);
                if (ab <= 1e-18 * scale)
                    continue;

                const double phi = std::arg(apq);
                const la_cd phase = std::polar(1.0, phi);
                const la_cd bpp = a[p * k + p];
                const la_cd bqq = a[q * k + q];
                const double tau = (bqq.real() - bpp.real()) / (2.0 * ab);
                double t;
                if (tau >= 0.0)
                    t = 1.0 / (tau + std::sqrt(1.0 + tau * tau));
                else
                    t = -1.0 / (-tau + std::sqrt(1.0 + tau * tau));
                const double c = 1.0 / std::sqrt(1.0 + t * t);
                const double s = t * c;

                for (size_t r = 0; r < k; ++r) {
                    if (r == p || r == q)
                        continue;
                    const la_cd bpk = a[p * k + r];
                    const la_cd bqk = phase * a[q * k + r];
                    const la_cd cpk = c * bpk - s * bqk;
                    const la_cd cqk = s * bpk + c * bqk;
                    a[p * k + r] = cpk;
                    a[r * k + p] = std::conj(cpk);
                    a[q * k + r] = cqk;
                    a[r * k + q] = std::conj(cqk);
                }
                const double app = bpp.real();
                const double aqq = bqq.real();
                a[p * k + p] = la_cd(c * c * app - 2.0 * c * s * ab + s * s * aqq, 0.0);
                a[q * k + q] = la_cd(s * s * app + 2.0 * c * s * ab + c * c * aqq, 0.0);
                a[p * k + q] = la_cd(0.0, 0.0);
                a[q * k + p] = la_cd(0.0, 0.0);
            }
        }
    }

    for (size_t i = 0; i < k; ++i) {
        const double v = a[i * k + i].real();
        if (!std::isfinite(v))
            return false;
        ev[i] = v;
    }
    return true;
}

bool cholesky_lower(const la_cd* a, size_t k, la_cd* l) noexcept
{
    if (!a || !l || k == 0)
        return false;
    std::fill(l, l + k * k, la_cd(0.0, 0.0));
    for (size_t r = 0; r < k; ++r) {
        for (size_t c = 0; c <= r; ++c) {
            la_cd sum = a[r * k + c];
            for (size_t p = 0; p < c; ++p)
                sum -= l[r * k + p] * std::conj(l[c * k + p]);
            if (r == c) {
                const double d = sum.real();
                if (!(d > 0.0) || !std::isfinite(d))
                    return false;
                l[r * k + r] = la_cd(std::sqrt(d), 0.0);
            } else {
                const la_cd pivot = l[c * k + c];
                if (!(std::abs(pivot) > 0.0) || !finite_cd(pivot))
                    return false;
                l[r * k + c] = sum / pivot;
                if (!finite_cd(l[r * k + c]))
                    return false;
            }
        }
    }
    return true;
}

// Public detail:: entry (declared in preamble_sic_core.h): QR + cond2 + solve.
bool qr_cond_solve(std::complex<double>* A, size_t M, size_t K,
                   std::complex<double>* y, std::complex<double>* h,
                   std::complex<double>* work, double* cond)
{
    if (!A || !y || !h || !work || M == 0 || K == 0 || K > kSicMaxPaths)
        return false;

    if (!qr_factor_rhs(A, M, K, y, work))
        return false;

    std::complex<double> R[kSicMaxPaths * kSicMaxPaths];
    for (size_t j = 0; j < K; ++j)
        for (size_t i = 0; i < K; ++i)
            R[j * K + i] = (i <= j) ? A[j * M + i] : std::complex<double>(0.0, 0.0);
    double c2 = 0.0;
    if (!jacobi_cond2(R, K, &c2))
        return false;

    if (!qr_solve(A, M, K, y, h))
        return false;
    if (cond)
        *cond = c2;
    return true;
}

} // namespace detail
} // namespace sic
} // namespace openuwb
