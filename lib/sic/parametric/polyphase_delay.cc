/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Polyphase delay table generation, the shared 33-tap Hamming phase generator,
 * the self-energy cache, and the detail:: probes declared in
 * preamble_sic_core.h.  Every body is copied verbatim from the former
 * uwb_preamble_sic_core.cc anonymous namespace.
 */

#include "internal/polyphase_delay.h"

#include <openuwb/sic/preamble_sic_core.h>

#include "openuwb/dsp/vec_ops.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>

namespace openuwb {
namespace sic {

namespace {

inline double sinc_pi(double t)
{
    if (std::abs(t) < 1e-12)
        return 1.0;
    const double p = kPi * t;
    return std::sin(p) / p;
}

} // namespace

void build_phase_taps(double* taps, size_t ph)
{
    const size_t M = kInterpTaps;
    const double tau = static_cast<double>(ph) / static_cast<double>(kPreUpPhases);
    double sum = 0.0;
    for (size_t nn = 0; nn < M; ++nn) {
        const double j = static_cast<double>(nn) - static_cast<double>(kInterpHalf);
        const double w =
            0.54 - 0.46 * std::cos(2.0 * kPi * static_cast<double>(nn) /
                                   static_cast<double>(M - 1));
        const double tap = sinc_pi(j - tau) * w;
        taps[nn] = tap;
        sum += tap;
    }
    if (std::abs(sum) > 1e-12) {
        const double inv = 1.0 / sum;
        for (size_t nn = 0; nn < M; ++nn)
            taps[nn] *= inv;
    }
}

// ||shifted template||^2 of the w0=0 column on the 0.05 grid.
void fill_self_energy_table(SicScratch& scratch, const cplx* up, size_t plen)
{
    if (scratch.self_energy.empty() || scratch.self_energy_m == 0 || !up)
        return;
    if (scratch.self_energy_m > scratch.col_f.size())
        return;
    cplx* colf = scratch.col_f.data();
    const size_t M = scratch.self_energy_m;
    const unsigned np = static_cast<unsigned>(M);
    for (size_t ri = 0; ri < scratch.self_energy_rel_span; ++ri) {
        const double rel0 = static_cast<double>(
            scratch.self_energy_rel_min + static_cast<int64_t>(ri));
        for (int oi = 0; oi <= 20; ++oi) {
            const double delta = -0.5 + 0.05 * static_cast<double>(oi);
            build_shifted_f(colf, M, up, plen, 0, rel0 + delta);
            cplx self(0.f, 0.f);
            self = openuwb::dsp::conjugate_dot_cf32(colf, colf,
                                                     static_cast<std::size_t>(np));
            scratch.self_energy[ri * 21u + static_cast<size_t>(oi)] =
                static_cast<double>(self.real());
        }
    }
    scratch.self_energy_up = up;
    scratch.self_energy_plen = plen;
    scratch.self_energy_template_hash = scratch.template_hash;
    scratch.self_energy_ready = true;
}

namespace detail {

PhaseGeom phase_geom(double tau_abs, int64_t pos)
{
    const PhaseSel s = select_phase(tau_abs, pos);
    PhaseGeom g;
    g.g = s.g;
    g.alpha = s.alpha;
    g.n0 = s.n0;
    g.wrap = s.wrap;
    return g;
}

bool self_energy_geometry_matches(int64_t fit_lo, double rel0, double tau_abs,
                                 double delta, size_t M, size_t plen)
{
    return self_energy_column_matches(fit_lo, rel0, tau_abs, delta, M, plen);
}

bool fill_self_energy_for_test(SicScratch& scratch)
{
    if (!scratch.prepared || !scratch.opt_self_energy || scratch.pre_up.empty())
        return false;
    if (!scratch.self_energy_ready)
        fill_self_energy_table(scratch, scratch.pre_up.data(),
                               scratch.preamble_len);
    return scratch.self_energy_ready &&
           scratch.self_energy_up == scratch.pre_up.data() &&
           scratch.self_energy_plen == scratch.preamble_len &&
           scratch.self_energy_template_hash == scratch.template_hash;
}

bool self_energy_denominator_probe(SicScratch& scratch, int64_t fit_lo,
                                  double tau_abs, int oi, bool* geometry_match,
                                  double* cached, double* live)
{
    if (!geometry_match || !cached || !live)
        return false;
    if (!scratch.self_energy_ready || !scratch.self_energy_up)
        return false;
    if (oi < 0 || oi > 20)
        return false;
    if (scratch.self_energy_m == 0 ||
        scratch.self_energy_m > scratch.col_f.size() ||
        scratch.self_energy_plen == 0)
        return false;
    const double rel = tau_abs - static_cast<double>(fit_lo);
    if (!std::isfinite(rel) || !(rel == std::floor(rel)))
        return false;
    const int64_t rel_i = static_cast<int64_t>(rel);
    const int64_t idx = rel_i - scratch.self_energy_rel_min;
    if (idx < 0 || static_cast<size_t>(idx) >= scratch.self_energy_rel_span)
        return false;
    const double rel0 =
        static_cast<double>(scratch.self_energy_rel_min + idx);
    const double delta = -0.5 + 0.05 * static_cast<double>(oi);
    *geometry_match = self_energy_column_matches(
        fit_lo, rel0, tau_abs, delta, scratch.self_energy_m,
        scratch.self_energy_plen);
    *cached = scratch.self_energy[static_cast<size_t>(idx) * 21u +
                                  static_cast<size_t>(oi)];
    cplx* colf = scratch.col_f.data();
    const size_t M = scratch.self_energy_m;
    build_shifted_f(colf, M, scratch.self_energy_up, scratch.self_energy_plen,
                    fit_lo, tau_abs + delta);
    cplx self(0.f, 0.f);
    self = openuwb::dsp::conjugate_dot_cf32(
        colf, colf, static_cast<std::size_t>(M));
    *live = static_cast<double>(self.real());
    return true;
}

} // namespace detail

} // namespace sic
} // namespace openuwb
