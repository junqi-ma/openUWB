/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Private polyphase fractional-delay + CFO reconstruction primitives shared by
 * the parametric preamble estimate/apply TUs and the full-packet apply TU.
 *
 * The 33-tap Hamming phase rows, the phase selector, the shifted-template
 * builders and the absolute CFO ramps are copied verbatim from the former
 * uwb_preamble_sic_core.cc anonymous namespace so the arithmetic and
 * accumulation order are unchanged.  NOT installed.
 */

#pragma once

#include <openuwb/sic/preamble_sic_core.h>

#include "internal/common_math.h"

#include <volk/volk.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace openuwb {
namespace sic {

using cplx = std::complex<float>;
using dcp = std::complex<double>;

constexpr double kPi = 3.14159265358979323846;
constexpr int kInterpHalf = 16; // core fractional-delay filter half-span
constexpr size_t kInterpTaps = static_cast<size_t>(2 * kInterpHalf + 1);
// Polyphase-upsampled preamble phases.  P >= 20 keeps the delay grid at least
// as fine as the old 0.05-sample frac_refine search grid.
constexpr size_t kPreUpPhases = 32;
// CFO ramp block size (complex samples) and the fixed absolute reconstruction
// block used by apply_model.
constexpr size_t kRotBlock = 1024;
constexpr size_t kReconBlock = 4096;

inline bool finite_cplx(const cplx& v)
{
    return std::isfinite(v.real()) && std::isfinite(v.imag());
}

// Windowed-sinc taps for sub-sample phase ph/kPreUpPhases (DC-normalized, so
// the integer phase is an exact delta).  Defined in polyphase_delay.cc so the
// preamble table builder and the full-packet apply path share one generator.
void build_phase_taps(double* taps, size_t ph);

// Polyphase delay selection for output position `pos`.
struct PhaseSel {
    size_t g = 0;       // first table row
    double alpha = 0.0; // blend weight towards the next phase
    int64_t n0 = 0;     // integer base index into a row
    bool wrap = false;  // g+1 wraps to row 0 evaluated at n0-1
};

inline PhaseSel select_phase(double tau_abs, int64_t pos)
{
    const double ni = std::floor(tau_abs);
    const int64_t n_int = static_cast<int64_t>(ni);
    double fr = tau_abs - ni; // [0,1)
    if (!(fr >= 0.0) || fr >= 1.0)
        fr = 0.0;
    double beta = fr * static_cast<double>(kPreUpPhases);
    if (!(beta >= 0.0))
        beta = 0.0;
    size_t g = static_cast<size_t>(beta);
    if (g >= kPreUpPhases)
        g = kPreUpPhases - 1;
    double alpha = beta - static_cast<double>(g);
    if (alpha < 0.0)
        alpha = 0.0;
    if (alpha > 1.0)
        alpha = 1.0;
    PhaseSel s;
    s.g = g;
    s.alpha = alpha;
    s.n0 = pos - n_int;
    s.wrap = (g + 1 >= kPreUpPhases);
    return s;
}

// dst[m] += coeff * row[base + m] for m in [0,M), skipping out-of-range taps.
inline void axpy_row(dcp* dst, size_t M, const cplx* row, size_t plen,
                     int64_t base, dcp coeff)
{
    if (M == 0 || !row)
        return;
    int64_t m_lo = (base < 0) ? -base : 0;
    int64_t m_hi = static_cast<int64_t>(M);
    const int64_t hi = static_cast<int64_t>(plen) - base;
    if (hi < m_hi)
        m_hi = hi;
    if (m_hi <= m_lo)
        return;
    const cplx* x = row + m_lo + base;
    double* d = reinterpret_cast<double*>(dst + m_lo);
    const float* xf = reinterpret_cast<const float*>(x);
    const double cr = coeff.real();
    const double ci = coeff.imag();
    const int64_t cnt = m_hi - m_lo;
    if (ci == 0.0) {
        const int64_t n2 = 2 * cnt;
        for (int64_t i = 0; i < n2; ++i)
            d[i] += cr * static_cast<double>(xf[i]);
    } else {
        for (int64_t i = 0; i < cnt; ++i) {
            const double xr = static_cast<double>(xf[2 * i]);
            const double xi = static_cast<double>(xf[2 * i + 1]);
            d[2 * i] += cr * xr - ci * xi;
            d[2 * i + 1] += cr * xi + ci * xr;
        }
    }
}

// dst[m] += gain * preamble((w0 + m) - tau_abs), evaluated on the polyphase
// table.  At most two contiguous row AXPYs per delay.
inline void accum_shifted(dcp* dst, size_t M, const cplx* up, size_t plen,
                          int64_t w0, double tau_abs, dcp gain)
{
    if (M == 0 || !up)
        return;
    const PhaseSel s = select_phase(tau_abs, w0);
    axpy_row(dst, M, up + s.g * plen, plen, s.n0, gain * dcp(1.0 - s.alpha, 0.0));
    if (s.alpha != 0.0) {
        if (s.wrap)
            axpy_row(dst, M, up, plen, s.n0 - 1, gain * dcp(s.alpha, 0.0));
        else
            axpy_row(dst, M, up + (s.g + 1) * plen, plen, s.n0,
                     gain * dcp(s.alpha, 0.0));
    }
}

// Column over the absolute window [w0, w0+M): preamble delayed by tau_abs,
// CFO-rotated by the precomputed ramp.
inline void build_column(dcp* col, size_t M, const cplx* up, size_t plen,
                         int64_t w0, double tau_abs, const dcp* rot)
{
    if (M == 0)
        return;
    for (size_t m = 0; m < M; ++m)
        col[m] = dcp(0.0, 0.0);
    accum_shifted(col, M, up, plen, w0, tau_abs, dcp(1.0, 0.0));
    if (rot)
        for (size_t m = 0; m < M; ++m)
            col[m] *= rot[m];
}

// dst[m] = preamble((w0 + m) - tau_abs) as single-precision complex, WITHOUT
// the CFO rotation (the exact float32 twin of build_column(.., rot=nullptr)).
inline void build_shifted_f(cplx* dst, size_t M, const cplx* up, size_t plen,
                            int64_t w0, double tau_abs)
{
    if (M == 0 || !up)
        return;
    const PhaseSel s = select_phase(tau_abs, w0);
    const cplx* const r0 = up + s.g * plen;
    const int64_t n0 = s.n0;
    const int64_t lo0 = std::max<int64_t>(0, -n0);
    const int64_t hi0 = std::min<int64_t>(static_cast<int64_t>(M),
                                          static_cast<int64_t>(plen) - n0);
    const float a0 = static_cast<float>(1.0 - s.alpha);
    const float a1 = static_cast<float>(s.alpha);
    const bool second = (s.alpha != 0.0);
    const cplx* const r1 = s.wrap ? up : up + (s.g + 1) * plen;
    const int64_t b1 = s.wrap ? n0 - 1 : n0;
    const int64_t lo1 = second ? std::max<int64_t>(0, -b1) : 0;
    const int64_t hi1 = second
        ? std::min<int64_t>(static_cast<int64_t>(M),
                            static_cast<int64_t>(plen) - b1)
        : 0;
    const int64_t lo = second ? std::min(lo0, lo1) : lo0;
    int64_t hi = second ? std::max(hi0, hi1) : hi0;
    if (hi < lo)
        hi = lo;
    hi = std::min<int64_t>(hi, static_cast<int64_t>(M));
    for (int64_t m = 0; m < lo; ++m)
        dst[m] = cplx(0.f, 0.f);
    for (int64_t m = hi; m < static_cast<int64_t>(M); ++m)
        dst[m] = cplx(0.f, 0.f);
    if (!second) {
        for (int64_t m = lo0; m < hi0; ++m) {
            const cplx v = r0[n0 + m];
            dst[m] = cplx(a0 * v.real(), a0 * v.imag());
        }
        return;
    }
    const int64_t lb = std::max(lo0, lo1);
    const int64_t hb = std::min(hi0, hi1);
    for (int64_t m = lo; m < lb; ++m) {
        if (m >= lo0 && m < hi0) {
            const cplx v = r0[n0 + m];
            dst[m] = cplx(a0 * v.real(), a0 * v.imag());
        } else if (m >= lo1 && m < hi1) {
            const cplx v = r1[b1 + m];
            dst[m] = cplx(a1 * v.real(), a1 * v.imag());
        } else {
            dst[m] = cplx(0.f, 0.f);
        }
    }
    for (int64_t m = lb; m < hb; ++m) {
        const cplx v0 = r0[n0 + m];
        const cplx v1 = r1[b1 + m];
        dst[m] = cplx(a0 * v0.real() + a1 * v1.real(),
                      a0 * v0.imag() + a1 * v1.imag());
    }
    for (int64_t m = hb; m < hi; ++m) {
        if (m >= lo0 && m < hi0) {
            const cplx v = r0[n0 + m];
            dst[m] = cplx(a0 * v.real(), a0 * v.imag());
        } else if (m >= lo1 && m < hi1) {
            const cplx v = r1[b1 + m];
            dst[m] = cplx(a1 * v.real(), a1 * v.imag());
        } else {
            dst[m] = cplx(0.f, 0.f);
        }
    }
}

// rot[i] = exp(j*w*(idx0+i)); block recurrence with periodic absolute re-anchor.
inline void fill_rot(dcp* rot, size_t count, int64_t idx0, double w)
{
    constexpr size_t kB = 256;
    for (size_t b0 = 0; b0 < count; b0 += kB) {
        const size_t b1 = std::min(count, b0 + kB);
        const double ph0 = w * static_cast<double>(idx0 + static_cast<int64_t>(b0));
        dcp cur(std::cos(ph0), std::sin(ph0));
        const dcp step(std::cos(w), std::sin(w));
        for (size_t i = b0; i < b1; ++i) {
            rot[i] = cur;
            cur *= step;
        }
    }
}

// out[i] = exp(j*w*(p0+i)) where p = abs - phase_reference.  The block grid is
// aligned to multiples of kRotBlock IN p, so a given absolute sample is
// reconstructed bit-identically for every chunking.
inline void fill_rot_f_abs(cplx* out, size_t count, int64_t p0, double w,
                           cplx* base, bool rebuild_base)
{
    if (count == 0 || !out)
        return;
    if (rebuild_base) {
        const dcp step(std::cos(w), std::sin(w));
        dcp cur(1.0, 0.0);
        for (size_t j = 0; j < kRotBlock; ++j) {
            base[j] = cplx(static_cast<float>(cur.real()),
                           static_cast<float>(cur.imag()));
            cur *= step;
        }
    }
    size_t i = 0;
    int64_t p = p0;
    while (i < count) {
        const int64_t b = detail::floor_div(p, static_cast<int64_t>(kRotBlock));
        const size_t j0 =
            static_cast<size_t>(p - b * static_cast<int64_t>(kRotBlock));
        const size_t nb = std::min(kRotBlock - j0, count - i);
        const dcp blk = std::exp(
            dcp(0.0, w * static_cast<double>(b * static_cast<int64_t>(kRotBlock))));
        const cplx bf(static_cast<float>(blk.real()), static_cast<float>(blk.imag()));
        volk_32fc_s32fc_multiply_32fc(reinterpret_cast<lv_32fc_t*>(out + i),
                                      reinterpret_cast<const lv_32fc_t*>(base + j0),
                                      bf, static_cast<unsigned>(nb));
        i += nb;
        p += static_cast<int64_t>(nb);
    }
}

// i_hat over the ABSOLUTE window [lo, lo+len) from a FROZEN model, written to
// `dst` (complex<float>, caller buffer of len samples).  The single
// reconstruction kernel used by estimate (training residual / holdout) and by
// apply (cancellation region).
inline bool reconstruct_region(int64_t lo, size_t len, const SicModel& m,
                               const cplx* up, size_t plen, SicScratch& s,
                               cplx* dst, SicTimings* rot_stats = nullptr)
{
    if (len == 0)
        return true;
    if (!dst || !up || len > s.cap_region || len > s.acc.size() ||
        len > s.rot_f.size() || !(m.sample_rate > 0.0))
        return false;
    s.recon_valid = false;
    std::fill(s.acc.begin(), s.acc.begin() + static_cast<std::ptrdiff_t>(len),
              dcp(0.0, 0.0));
    for (size_t k = 0; k < m.n_paths && k < kSicMaxPaths; ++k) {
        accum_shifted(s.acc.data(), len, up, plen, lo, m.tau_abs[k],
                      dcp(m.gain[k]));
    }
    const double w = 2.0 * kPi * m.cfo_hz / m.sample_rate;
    const bool base_hit = s.opt_rot_base_cache && s.rot_base_valid &&
                          s.rot_base_w == w;
    if (!base_hit) {
        s.rot_base_valid = true;
        s.rot_base_w = w;
    }
    if (rot_stats) {
        if (base_hit)
            ++rot_stats->apply_rot_base_hits;
        else
            ++rot_stats->apply_rot_base_misses;
    }
    fill_rot_f_abs(s.rot_f.data(), len, lo - m.phase_reference_sample, w,
                   s.rot_base.data(), !base_hit);
    volk_64f_convert_32f(reinterpret_cast<float*>(dst),
                         reinterpret_cast<const double*>(s.acc.data()),
                         static_cast<unsigned>(2 * len));
    volk_32fc_x2_multiply_32fc(reinterpret_cast<lv_32fc_t*>(dst),
                               reinterpret_cast<const lv_32fc_t*>(dst),
                               reinterpret_cast<const lv_32fc_t*>(s.rot_f.data()),
                               static_cast<unsigned>(len));
    return true;
}

// Fields that decide every byte build_shifted_f writes, given one template.
struct ShiftGeom {
    size_t g = 0;
    int64_t n0 = 0;
    bool wrap = false;
    bool second = false;
    float a0 = 0.f;
    float a1 = 0.f;
    int64_t lo0 = 0;
    int64_t hi0 = 0;
    int64_t lo1 = 0;
    int64_t hi1 = 0;
};

inline ShiftGeom shift_geom(double tau_abs, int64_t pos, size_t M, size_t plen)
{
    const PhaseSel s = select_phase(tau_abs, pos);
    ShiftGeom c;
    c.g = s.g;
    c.n0 = s.n0;
    c.wrap = s.wrap;
    c.second = (s.alpha != 0.0);
    c.a0 = static_cast<float>(1.0 - s.alpha);
    c.a1 = static_cast<float>(s.alpha);
    c.lo0 = std::max<int64_t>(0, -s.n0);
    c.hi0 = std::min<int64_t>(static_cast<int64_t>(M),
                             static_cast<int64_t>(plen) - s.n0);
    const int64_t b1 = s.wrap ? s.n0 - 1 : s.n0;
    c.lo1 = c.second ? std::max<int64_t>(0, -b1) : 0;
    c.hi1 = c.second
                ? std::min<int64_t>(static_cast<int64_t>(M),
                                   static_cast<int64_t>(plen) - b1)
                : 0;
    return c;
}

inline bool shift_geom_equal(const ShiftGeom& a, const ShiftGeom& b)
{
    if (a.g != b.g || a.n0 != b.n0 || a.wrap != b.wrap || a.second != b.second)
        return false;
    if (std::memcmp(&a.a0, &b.a0, sizeof(float)) != 0)
        return false;
    if (std::memcmp(&a.a1, &b.a1, sizeof(float)) != 0)
        return false;
    return a.lo0 == b.lo0 && a.hi0 == b.hi0 && a.lo1 == b.lo1 && a.hi1 == b.hi1;
}

// Cached column: build_shifted_f(w0=0, tau=rel0+delta).
// Live column:   build_shifted_f(w0=fit_lo, tau=tau_abs+delta).
inline bool self_energy_column_matches(int64_t fit_lo, double rel0,
                                      double tau_abs, double delta, size_t M,
                                      size_t plen)
{
    const ShiftGeom cached = shift_geom(rel0 + delta, /*pos=*/0, M, plen);
    const ShiftGeom live = shift_geom(tau_abs + delta, fit_lo, M, plen);
    return shift_geom_equal(cached, live);
}

// Fill the production self-energy table when it is empty.
void fill_self_energy_table(SicScratch& scratch, const cplx* up, size_t plen);

} // namespace sic
} // namespace openuwb
