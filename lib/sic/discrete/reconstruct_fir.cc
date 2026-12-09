/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Discrete equivalent CIR full-packet reconstruction: full-waveform FIR path.
 *
 * Bodies moved verbatim from uwb_discrete_cir_reconstruct.cc; the AVX2 scale
 * helper now routes through the central, compile-time-gated
 * detail::scale_copy_checked_cf (no runtime CPUID).
 */

#include <openuwb/support/sample_rate.h>
#include <openuwb/sic/discrete_cir_sic.h>
#include <openuwb/dsp/cfo_rotator.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdlib>
#include <cstring>
#include <limits>

#include "openuwb/dsp/vec_ops.h"

#include "internal/common_math.h"
#include "internal/simd_kernels.h"
#include "reconstruct_shared.h"

namespace openuwb {
namespace sic {
namespace {

using cf = std::complex<float>;
using cd = std::complex<double>;
using Clock = openuwb::timing::Clock;
using dsp::kCfoBlock;

using detail::add_pulse_fragment;
using detail::elapsed_us_f;
using detail::finite_cf;
using detail::floor_div;
using detail::kScaleImagMaxRel;
using detail::kTemplateErrorMaxRel;
using detail::kWorkRateHz;

constexpr double kPi = 3.14159265358979323846;

// Fused complex AXPY for one tap: dst[i] += h * src[i].
//
// This replaces multiply-into-tmp followed by add (two full passes over the
// destination) with a single read/modify/write pass, removing one vector
// write and one vector read per tap.  The scalar float form is deliberate:
// GCC lowers std::complex operator* through a NaN-preserving __mulsc3 call,
// which defeats vectorization, while this component form compiles to packed
// SSE with the project's baseline flags.  The helper stays out of line
// because inlining it into the large apply transaction suppressed the loop
// vectorizer; one call per active tap is negligible against O(N) samples.
// `dst` and `src` live in distinct preallocated scratch buffers, hence
// __restrict; per-sample tap order is unchanged because the caller still
// runs one tap at a time in ascending active order.
void __attribute__((noinline))
fused_axpy(cf* __restrict dst, const cf* __restrict src, cf h, size_t count)
{
    float* __restrict d = reinterpret_cast<float*>(dst);
    const float* __restrict s = reinterpret_cast<const float*>(src);
    const float hr = h.real();
    const float hi = h.imag();
    // No loop-carried dependence: each sample updates only its own two floats.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC ivdep
#endif
    for (size_t i = 0; i < count; ++i) {
        const float sr = s[2 * i];
        const float si = s[2 * i + 1];
        d[2 * i] += hr * sr - hi * si;
        d[2 * i + 1] += hi * sr + hr * si;
    }
}

} // namespace

namespace detail {

// Fail-closed model gate shared by apply and the transactional wrapper.  A
// frozen model is usable only with an integer origin, the matching phase
// anchor, a finite hull strictly shorter than one SYNC period, a finite CFO
// inside Nyquist, a non-empty ACTIVE set that is sorted, inside the hull and
// backed by finite dense taps.  This reads no estimator state.
const char* model_failure(const DiscreteCirModel& m, size_t sps, size_t n)
{
    if (!m.valid || sps < 2)
        return "invalid_model";
    if (m.q < 0 || m.q >= int64_t(n))
        return "invalid_model";
    if (m.phase_reference_sample != m.q)
        return "invalid_model";
    if (m.tap_count == 0 || m.tap_count > kDiscreteCirMaxTaps)
        return "invalid_model";
    if (m.tap_count >= sps)
        return "invalid_model";
    if (m.lag_lo < -int64_t(sps) || m.lag_lo > int64_t(sps))
        return "invalid_model";
    if (m.lag_lo + int64_t(m.tap_count) > int64_t(sps))
        return "invalid_model";
    if (!std::isfinite(m.cfo_hz) || !(std::fabs(m.cfo_hz) < 0.5 * kWorkRateHz))
        return "invalid_model";
    // The dense hull is zero outside the active groups, so every hull entry
    // must be finite even though only the active ones are multiplied.
    for (size_t i = 0; i < m.tap_count; ++i)
        if (!finite_cf(m.taps[i]))
            return "invalid_model";
    if (m.active_count == 0 || m.active_count > kDiscreteCirMaxActive ||
        m.active_count > m.tap_count)
        return "invalid_model";
    for (size_t a = 0; a < m.active_count; ++a) {
        const int64_t lag = int64_t(m.active_lags[a]);
        if (lag < m.lag_lo || lag >= m.lag_lo + int64_t(m.tap_count))
            return "invalid_model";
        if (a && lag <= int64_t(m.active_lags[a - 1]))
            return "invalid_model"; // must be strictly increasing
        if (!finite_cf(m.taps[static_cast<size_t>(lag - m.lag_lo)]))
            return "invalid_model";
    }
    return nullptr;
}

// Capacity contract.  prepare_discrete_cir/reserve own every allocation on
// this path, so an undersized buffer is a hard failure, never a hidden resize.
// `max_packet_samples` is only the estimator's planning bound: the hot call is
// sized by the ACTUAL waveform_n/packet_n, so a stale or zero bound cannot
// reject a waveform that fits the real buffers.
const char* apply_scratch_failure(const DiscreteCirScratch& s,
                                  size_t n,
                                  size_t waveform_n)
{
    if (!s.prepared)
        return "scratch_unprepared";
    if (s.sps == 0 || s.max_window_samples < n)
        return "scratch_capacity";
    if (s.scaled_waveform.size() < waveform_n ||
        s.accumulator.size() < n || s.fir_tmp.size() < n)
        return "scratch_capacity";
    return nullptr;
}

bool apply_discrete_cir_impl(
    const std::complex<float>* y,
    size_t n,
    const std::complex<float>* waveform,
    size_t waveform_n,
    const std::complex<float>* reference_sync,
    size_t sync_n,
    const DiscreteCirModel& model,
    int64_t roi_lo,
    int64_t roi_hi,
    const DiscreteCirApplyOptions& opts,
    DiscreteCirScratch& scratch,
    std::complex<float>* out,
    std::complex<float>* ihat,
    DiscreteCirResult* result,
    const float* real_impulses)
{
    const auto t_apply = Clock::now();
    DiscreteCirResult local;
    DiscreteCirResult& r = result ? *result : local;
    r = DiscreteCirResult();
    auto fail = [&](const char* reason) {
        if (opts.copy_out_on_fail && out && y && n > 0 && out != y)
            std::copy(y, y + n, out);
        if (ihat && ihat != y && ihat != out)
            std::fill(ihat, ihat + n, cf(0.f, 0.f));
        r.committed = false;
        r.reason = reason;
        r.apply_total_us = elapsed_us_f(t_apply);
        return false;
    };

    if (!y || !out || n == 0 || (ihat && (ihat == y || ihat == out)))
        return fail("invalid_buffers");
    if ((!waveform && !real_impulses) || !reference_sync || waveform_n == 0 ||
        sync_n == 0 || waveform_n < sync_n)
        return fail("invalid_buffers");

    const char* sf = apply_scratch_failure(scratch, n, waveform_n);
    if (sf)
        return fail(sf);
    const char* mf = model_failure(model, scratch.sps, n);
    if (mf)
        return fail(mf);
    if (roi_lo < 0 || roi_hi > int64_t(n) || roi_hi <= roi_lo)
        return fail("invalid_roi");
    if (sync_n != scratch.sps)
        return fail("invalid_template");
    if (!opts.transaction_prepared)
        for (size_t i = 0; i < n; ++i)
            if (!finite_cf(y[i]))
                return fail("nonfinite_input");

    if (model.impulse_template != scratch.ipatov_correlation ||
        (real_impulses && !model.impulse_template))
        return fail("template_kind_mismatch");
    if (model.impulse_template) {
        if (scratch.impulse_sync.size() != sync_n)
            return fail("impulse_template_unprepared");
        reference_sync = scratch.impulse_sync.data();
    }

    r.model_id = model.model_id;
    r.q = model.q;
    r.cfo_hz = model.cfo_hz;
    r.tap_count = model.tap_count;
    r.fit_residual = model.fit_residual;
    r.gain_condition = model.gain_condition;

    const int64_t q = model.q;
    const int64_t lo = q + model.lag_lo;
    const int64_t hi = lo + int64_t(model.tap_count) + int64_t(waveform_n);
    r.support_lo = lo;
    r.support_hi = hi;

    const auto t_channel = Clock::now();

    // --- the ONE waveform scale, against the public reference SYNC ----------
    const auto t_scale = Clock::now();
    cf* const scaled = scratch.scaled_waveform.data();
    if (real_impulses) {
        // Private input from modulate_waveform(ImpulseMode::UnitImpulse):
        // validated unit pulse profile + integer BPRF symbols guarantee finite
        // {-1,0,+1} samples. Match the public unit reference without
        // constructing/scaling a complete complex waveform. Absolute amplitude
        // remains in the CIR.
        for (size_t i=0; i<sync_n; ++i)
            if (real_impulses[i] != reference_sync[i].real() ||
                reference_sync[i].imag() != 0.f)
                return fail("template_scale_mismatch");
        r.waveform_scale = 1.0;
    } else {
        cd cross(0.0, 0.0);
        double energy = 0.0, ref_energy = 0.0;
        for (size_t i = 0; i < sync_n; ++i) {
            if (!finite_cf(waveform[i]) || !finite_cf(reference_sync[i]))
                return fail("nonfinite_input");
            // conj(w) * ref, written out to avoid __muldc3 (1024 calls here
            // used to dominate the non-sparse scale stage).
            const double wr = waveform[i].real();
            const double wi = waveform[i].imag();
            const double rr = reference_sync[i].real();
            const double ri = reference_sync[i].imag();
            cross += cd(wr * rr + wi * ri, wr * ri - wi * rr);
            energy += wr * wr + wi * wi;
            ref_energy += rr * rr + ri * ri;
        }
        const cd scale = energy > 0.0 ? cross / energy : cd(0.0, 0.0);
        const double scale_real = scale.real();
        if (!(scale_real > 0.0) || !std::isfinite(scale_real) ||
            !std::isfinite(scale.imag()) ||
            std::fabs(scale.imag()) > kScaleImagMaxRel * scale_real ||
            !(ref_energy > 0.0))
            return fail("template_scale_mismatch");
        double template_error = 0.0;
        const double sr = scale.real();
        const double si = scale.imag();
        for (size_t i = 0; i < sync_n; ++i) {
            const double wr = waveform[i].real();
            const double wi = waveform[i].imag();
            const double pr = wr * sr - wi * si;
            const double pi = wr * si + wi * sr;
            const double dr = pr - reference_sync[i].real();
            const double di = pi - reference_sync[i].imag();
            template_error += dr * dr + di * di;
        }
        if (!std::isfinite(template_error) ||
            template_error > kTemplateErrorMaxRel * ref_energy)
            return fail("template_scale_mismatch");
        // Pre-scale the COMPLETE waveform exactly once.  h already contains the
        // packet amplitude, so the taps are never scaled again.  The AVX2 pass
        // fuses the finite check with the float multiply; it reads src before
        // storing dst, so it also stays correct if the caller handed in the
        // same scratch buffer.
        const float scale_f = static_cast<float>(scale_real);
        const bool finite_input =
            detail::scale_copy_checked_cf(waveform, scaled, waveform_n, scale_f);
        if (!finite_input)
            return fail("nonfinite_input");
        r.waveform_scale = scale_real;
    }
    r.scale_us = elapsed_us_f(t_scale);

    // --- support, optional clipping and consumer ROI ------------------------
    // By default a complete observed packet is mandatory; truncation never
    // clips.  allow_partial_clip opts into reconstructing only the in-window
    // portion (edge interferers in a sliding capture window).
    int64_t clip_lo = lo, clip_hi = hi;
    if (!opts.allow_partial_clip) {
        if (lo < 0 || hi > int64_t(n)) {
            r.channel_us = elapsed_us_f(t_channel);
            return fail("context_truncated");
        }
    } else {
        clip_lo = std::max<int64_t>(0, lo);
        clip_hi = std::min<int64_t>(int64_t(n), hi);
        if (clip_hi <= clip_lo) {
            r.channel_us = elapsed_us_f(t_channel);
            return fail("no_overlap");
        }
    }
    const int64_t sub_lo = std::max(clip_lo, roi_lo);
    const int64_t sub_hi = std::min(clip_hi, roi_hi);
    if (sub_hi <= sub_lo) {
        r.channel_us = elapsed_us_f(t_channel);
        return fail("no_overlap");
    }
    r.sub_lo = sub_lo;
    r.sub_hi = sub_hi;
    const bool clipped = (clip_lo != lo || clip_hi != hi);

    if (ihat) {
        // Diagnostics: zero the mathematical support flanks (everything the
        // rotation below does not write).
        if (clipped) {
            if (clip_lo > 0)
                std::fill(ihat, ihat + clip_lo, cf(0.f, 0.f));
            if (clip_hi < int64_t(n))
                std::fill(ihat + clip_hi, ihat + n, cf(0.f, 0.f));
        } else {
            if (lo > 0)
                std::fill(ihat, ihat + lo, cf(0.f, 0.f));
            if (hi < int64_t(n))
                std::fill(ihat + hi, ihat + n, cf(0.f, 0.f));
        }
    }

    // --- direct O(N * active_count) FIR, tap-major contiguous passes ------
    // Each active tap is one contiguous run over j.  The inner loop is a
    // vectorized fused complex multiply-add with no per-sample bounds branch;
    // the accumulator lives in preallocated scratch, so the hot path never
    // allocates.  Only the active lags contribute (inactive hull taps are 0).
    // The accumulator is indexed relative to clip_lo so a clipped support that
    // extends before sample 0 cannot underflow it.
    const auto t_conv = Clock::now();
    cf* const recon = ihat ? ihat : scratch.fir_tmp.data();
    const int64_t x_n = int64_t(waveform_n);
    const int64_t win_n = clip_hi - clip_lo;
    cf* const acc = scratch.accumulator.data();
    std::fill(acc, acc + win_n, cf(0.f, 0.f));
    const size_t active = model.active_count;
    if (model.impulse_template) {
        // The unit impulse packet is sparse. Add a contiguous response per
        // nonzero impulse, avoiding N * response_width zero multiplications.
        for (int64_t i=0; i<x_n; ++i) {
            const cf impulse = real_impulses ? cf(real_impulses[i],0.f) : scaled[i];
            if (impulse==cf{}) continue;
            const int64_t base=q+i+model.lag_lo;
            if (clipped)
                add_pulse_fragment(acc, clip_lo, base, model.taps.data(),
                                   model.tap_count, impulse, clip_lo, clip_hi);
            else
                fused_axpy(acc+(base-clip_lo),model.taps.data(),impulse,
                           model.tap_count);
        }
    } else for (size_t a = 0; a < active; ++a) {
        const int64_t lag = int64_t(model.active_lags[a]);
        const cf h =
            model.taps[static_cast<size_t>(lag - model.lag_lo)];
        const int64_t j0 = std::max<int64_t>(clip_lo, q + lag);
        const int64_t j1 = std::min<int64_t>(clip_hi, q + lag + x_n);
        if (j1 <= j0)
            continue;
        const cf* const src = scaled + (j0 - q - lag);
        cf* const dst = acc + (j0 - clip_lo);
        fused_axpy(dst, src, h, static_cast<size_t>(j1 - j0));
    }
    r.convolution_us = elapsed_us_f(t_conv);

    // --- block-anchored absolute CFO grid and finite checks -----------------
    const auto t_cfo = Clock::now();
    alignas(32) std::array<cf, kCfoBlock> tmp_block;
    cf* const tmp = tmp_block.data(); // shared scalar-multiply temp
    const double omega = 2.0 * kPi * model.cfo_hz / kWorkRateHz;
    std::array<cf, kCfoBlock> rotation;
    dsp::build_rotation_table_cf32(omega, rotation.data());
    const int64_t anchor = model.phase_reference_sample; // == q by the gate
    dsp::CfoBlockState bstate;
    bstate.step_r = std::cos(omega * double(kCfoBlock));
    bstate.step_i = std::sin(omega * double(kCfoBlock));
    for (int64_t j = clip_lo; j < clip_hi;) {
        const int64_t p = j - anchor;
        const int64_t b = floor_div(p, int64_t(kCfoBlock));
        const size_t j0 = static_cast<size_t>(p - b * int64_t(kCfoBlock));
        const size_t count =
            std::min<size_t>(kCfoBlock - j0, static_cast<size_t>(clip_hi - j));
        if (b != bstate.block)
            bstate.next_block(b, omega);
        const cf block(static_cast<float>(bstate.base_r),
                       static_cast<float>(bstate.base_i));
        const cf* const src = acc + (j - clip_lo);
        const unsigned nrot = static_cast<unsigned>(count);
        openuwb::dsp::scale_cf32(tmp, rotation.data() + j0, block, nrot);
        openuwb::dsp::mul_cf32(recon + j, src, tmp, nrot);
        j += static_cast<int64_t>(count);
    }
    for (int64_t j = clip_lo; j < clip_hi; ++j) {
        if (!finite_cf(recon[j]) || !finite_cf(y[j] - recon[j])) {
            r.cfo_us = elapsed_us_f(t_cfo);
            r.channel_us = elapsed_us_f(t_channel);
            return fail("nonfinite_reconstruction");
        }
    }
    r.cfo_us = elapsed_us_f(t_cfo);
    r.channel_us = elapsed_us_f(t_channel);

    // --- subtract only the consumer ROI ------------------------------------
    const auto t_subtract = Clock::now();
    if (out != y) {
        if (sub_lo > 0)
            std::copy(y, y + sub_lo, out);
        if (sub_hi < int64_t(n))
            std::copy(y + sub_hi, y + n, out + sub_hi);
    }
    // Element-wise out = y - recon.  Routed through the shared D1 element-wise
    // kernels (bit-identical; AVX-512 when the Sync group selects it) instead
    // of a bare loop the compiler only widens to 256 bits.  When ROI energies
    // are requested the fused kernel computes them before out is written, so
    // the result is also correct for out == y (in-place cancellation).
    const size_t sub_count = static_cast<size_t>(sub_hi - sub_lo);
    if (opts.compute_roi_energy) {
        double e_y = 0.0, e_out = 0.0;
        openuwb::hrp::rx::vector_sub3_energy_complex(out + sub_lo, y + sub_lo,
                                                 recon + sub_lo, sub_count,
                                                 e_y, e_out);
        r.roi_energy_valid = true;
        r.roi_e_y = e_y;
        r.roi_e_out = e_out;
    } else {
        openuwb::hrp::rx::vector_sub3_complex(out + sub_lo, y + sub_lo,
                                          recon + sub_lo, sub_count);
    }
    r.subtract_us = elapsed_us_f(t_subtract);

    r.packet_samples = waveform_n;
    r.committed = true;
    r.reason = "committed";
    r.apply_total_us = elapsed_us_f(t_apply);
    return true;
}

} // namespace detail

bool apply_discrete_cir(const std::complex<float>* y, size_t n,
                        const std::complex<float>* waveform, size_t waveform_n,
                        const std::complex<float>* reference_sync, size_t sync_n,
                        const DiscreteCirModel& model, int64_t roi_lo, int64_t roi_hi,
                        DiscreteCirScratch& scratch, std::complex<float>* out,
                        std::complex<float>* ihat, DiscreteCirResult* result)
{
    const DiscreteCirApplyOptions opts;
    return detail::apply_discrete_cir_impl(y,n,waveform,waveform_n,reference_sync,sync_n,
                                  model,roi_lo,roi_hi,opts,scratch,out,ihat,result,
                                  nullptr);
}

} // namespace sic
} // namespace openuwb
