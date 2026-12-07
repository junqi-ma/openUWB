/* SPDX-License-Identifier: GPL-3.0-or-later */
/*
 * Discrete equivalent CIR reconstruction: sparse-pulse path, the B3 SIMD
 * debug override, and the transactional full-packet wrappers.
 *
 * Bodies moved verbatim from uwb_discrete_cir_reconstruct.cc.
 */

#include <openuwb/support/sample_rate.h>
#include <openuwb/sic/discrete_cir_sic.h>
#include <openuwb/dsp/cfo_rotator.h>
#include <openuwb/sic/sparse_complex_kernels.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstdlib>
#include <cstring>
#include <limits>

#include <openuwb/phy/hrp/common/hrp_codec.h>
#include <openuwb/support/kernel_backend.h>
#include <openuwb/support/simd_config.h>
#include <openuwb/support/timing.h>
#include <volk/volk.h>

#include "internal/common_math.h"
#include "reconstruct_shared.h"

namespace openuwb {
namespace sic {

using detail::add_pulse_fragment;
using detail::apply_discrete_cir_impl;
using detail::elapsed_us_f;
using detail::finite_cf;
using detail::kWorkRateHz;
using detail::model_failure;

static std::atomic<int> s_force_disable_b3(-1);

void set_b3_simd_disabled(int disabled)
{
    s_force_disable_b3.store(disabled, std::memory_order_relaxed);
}

bool is_b3_simd_disabled()
{
    return s_force_disable_b3.load(std::memory_order_relaxed) > 0;
}

namespace {

using cf = std::complex<float>;
using cd = std::complex<double>;
using Clock = openuwb::timing::Clock;
using dsp::kCfoBlock;

constexpr double kPi = 3.14159265358979323846;
constexpr size_t kTileSamples = 4096;
constexpr float kTileAmplitudeLimit = 1e20f;

void accumulate_pulses_range(cf* dst, int64_t delta,
                             const openuwb::hrp::tx::PulseEvent* events, size_t count,
                             const cf* taps, size_t tap_count, double cfo_hz,
                             double omega,
                             const std::array<cf, kCfoBlock>& rotation,
                             const cd& block_step, bool disable_simd)
{
    if (count == 0)
        return;
    // The shared openuwb_dsp kernels own scalar/SIMD dispatch (the 20-tap
    // sliding window, generic tap widths, and the scalar reference forced by
    // set_b3_simd_disabled(1)).  An AVX-512 build runs the unified AVX2 kernel:
    // it is bit-identical per element and avoids a second local copy.  For
    // zero CFO both paths reproduce the historical add/sub order exactly.
    if (cfo_hz == 0.0) {
        openuwb::sic::accumulate_complex_zero_cfo(dst, delta, events, count, taps,
                                         tap_count, disable_simd);
        return;
    }
    openuwb::sic::accumulate_complex_cfo(dst, delta, events, count, taps, tap_count,
                                rotation.data(), omega, block_step.real(),
                                block_step.imag(), disable_simd);
}

const char* transaction_scratch_failure(const DiscreteCirScratch& s, size_t n)
{
    if (!s.prepared)
        return "scratch_unprepared";
    if (s.sps == 0 || s.max_window_samples < n)
        return "scratch_capacity";
    // modulate_waveform() is sized by the real buffer length; an empty buffer can
    // never hold a packet.
    if (s.waveform.empty())
        return "scratch_capacity";
    // encode_phr19() resizes its output vector to 19 entries.  Requiring the
    // capacity up front keeps the transactional path allocation-free.
    if (s.expected_phr.capacity() < 19)
        return "scratch_capacity";
    return nullptr;
}

const char* pulse_list_failure(const openuwb::hrp::tx::PulseEventList& p,
                               size_t n,
                               const DiscreteCirScratch& s,
                               size_t sync_n,
                               bool transaction_prepared = false)
{
    if (!s.prepared || s.sps == 0 ||
        sync_n != s.sps || s.impulse_sync.size() != sync_n ||
        s.max_window_samples < n)
        return "scratch_capacity";
    if (!s.sparse_pulse_reconstruct || !s.ipatov_correlation)
        return "sparse_pulse_unprepared";
    if (!p.events || p.count == 0 || p.packet_samples == 0 ||
        p.packet_samples > openuwb::hrp::tx::kMaxHrpTxSamples)
        return "invalid_pulse_list";

    if (transaction_prepared) {
        // Trusted internal transaction: skip full event order/sign scan.
        // Still verify the prefix SYNC match and basic packet bounds.
        size_t first_sync_events = 0;
        for (size_t i = 0; i < p.count; ++i) {
            const openuwb::hrp::tx::PulseEvent& e = p.events[i];
            if (e.sample_offset >= sync_n)
                break;
            const cf expected = s.impulse_sync[e.sample_offset];
            if (expected.imag() != 0.f ||
                expected.real() != static_cast<float>(e.sign))
                return "pulse_template_mismatch";
            ++first_sync_events;
        }
        size_t first_sync_nonzero = 0;
        for (size_t i = 0; i < sync_n; ++i)
            if (s.impulse_sync[i] != cf(0.f, 0.f))
                ++first_sync_nonzero;
        if (first_sync_events != first_sync_nonzero)
            return "pulse_template_mismatch";
        return nullptr;
    }

    uint32_t last = 0;
    size_t first_sync_events = 0;
    for (size_t i = 0; i < p.count; ++i) {
        const openuwb::hrp::tx::PulseEvent& e = p.events[i];
        if (e.sign != 1 && e.sign != -1)
            return "invalid_pulse_list";
        if (e.sample_offset >= p.packet_samples)
            return "invalid_pulse_list";
        if (i && e.sample_offset <= last)
            return "invalid_pulse_list";
        last = e.sample_offset;
        if (e.sample_offset < sync_n) {
            const cf expected = s.impulse_sync[e.sample_offset];
            if (expected.imag() != 0.f ||
                expected.real() != static_cast<float>(e.sign))
                return "pulse_template_mismatch";
            ++first_sync_events;
        }
    }
    size_t first_sync_nonzero = 0;
    for (size_t i = 0; i < sync_n; ++i)
        if (s.impulse_sync[i] != cf(0.f, 0.f))
            ++first_sync_nonzero;
    if (first_sync_events != first_sync_nonzero)
        return "pulse_template_mismatch";
    return nullptr;
}

static bool apply_discrete_cir_pulses_impl(
    const std::complex<float>* y,
    size_t n,
    const openuwb::hrp::tx::PulseEventList& pulses,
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
    bool pulses_validated = false)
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

    const char* pf = pulse_list_failure(pulses, n, scratch, sync_n,
                                        opts.transaction_prepared || pulses_validated);
    if (pf)
        return fail(pf);
    // The two-phase fallback accumulates in scratch.accumulator; keeping the
    // capacity contract here also keeps the whole path allocation-free.
    if (!ihat && scratch.accumulator.size() < n)
        return fail("scratch_capacity");
    const char* mf = model_failure(model, scratch.sps, n);
    if (mf)
        return fail(mf);
    if (!reference_sync || sync_n != scratch.sps ||
        scratch.impulse_sync.size() != sync_n)
        return fail("invalid_template");
    if (!model.impulse_template || !scratch.ipatov_correlation)
        return fail("template_kind_mismatch");
    if (roi_lo < 0 || roi_hi > int64_t(n) || roi_hi <= roi_lo)
        return fail("invalid_roi");

    // Scan y once (also records the amplitude bound that gates the in-place
    // tile path).  A transaction-prepared caller already guaranteed finiteness.
    float max_abs_y = 0.f;
    if (!opts.transaction_prepared) {
        for (size_t i = 0; i < n; ++i) {
            if (!finite_cf(y[i]))
                return fail("nonfinite_input");
            max_abs_y = std::max(max_abs_y, std::abs(y[i]));
        }
    }

    r.model_id = model.model_id;
    r.q = model.q;
    r.cfo_hz = model.cfo_hz;
    r.tap_count = model.tap_count;
    r.fit_residual = model.fit_residual;
    r.gain_condition = model.gain_condition;
    r.pulse_event_count = pulses.count;
    r.pulse_packet_samples = pulses.packet_samples;

    const int64_t q = model.q;
    const size_t tap_count = model.tap_count;
    const int64_t lo = q + model.lag_lo;
    const int64_t hi = lo + int64_t(tap_count) +
                       int64_t(pulses.packet_samples);
    r.support_lo = lo;
    r.support_hi = hi;

    const auto t_channel = Clock::now();

    // --- unit template identity and support/ROI window ---------------------
    const auto t_scale = Clock::now();
    // The pulse list's first SYNC was checked against impulse_sync above; the
    // public reference is intentionally bypassed here, exactly like the unit
    // real path.  Absolute amplitude lives in the frozen CIR.
    r.waveform_scale = 1.0;
    r.scale_us = elapsed_us_f(t_scale);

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

    const double omega = 2.0 * kPi * model.cfo_hz / kWorkRateHz;

    // --- exact per-lag CFO pre-rotation ------------------------------------
    // Source contribution at j = q + m_i + l is
    //   sign_i * exp(j*w*(m_i + l)) * h[l]
    // = (sign_i * exp(j*w*m_i)) * taps_eff[l - lag_lo].
    // With cfo == 0 the taps are used verbatim (bit-identical legacy).
    // Resolve the debug override once, outside the timed phase setup.
    const bool disable_simd = is_b3_simd_disabled();
    const auto t_phase = Clock::now();
    alignas(32) std::array<cf, kDiscreteCirMaxTaps> taps_eff;
    const cf* taps = model.taps.data();
    if (model.cfo_hz != 0.0) {
        // exp(j*w*lag_lo) then a handwritten double recurrence by
        // exp(j*w): two sin/cos pairs replace tap_count cexp() calls.
        const double cw = std::cos(omega);
        const double sw = std::sin(omega);
        const double lag0 = omega * double(model.lag_lo);
        double rr = std::cos(lag0);
        double ri = std::sin(lag0);
        for (size_t d = 0; d < tap_count; ++d) {
            const double tr = model.taps[d].real();
            const double ti = model.taps[d].imag();
            taps_eff[d] = cf(static_cast<float>(tr * rr - ti * ri),
                             static_cast<float>(tr * ri + ti * rr));
            dsp::rotor_mul(rr, ri, cw, sw);
        }
        taps = taps_eff.data();
    }
    std::array<cf, kCfoBlock> rotation;
    cd block_step(1.0, 0.0);
    if (model.cfo_hz != 0.0) {
        block_step = cd(std::cos(omega * double(kCfoBlock)),
                        std::sin(omega * double(kCfoBlock)));
        dsp::build_rotation_table_cf32(omega, rotation.data());
    }
    r.phase_us = elapsed_us_f(t_phase);

    float max_tap_abs = 0.f;
    for (size_t d = 0; d < tap_count; ++d)
        max_tap_abs = std::max(max_tap_abs, std::abs(model.taps[d]));

    // The tile path is safe for in-place use when every sample stays far
    // inside the float range: at most tap_count events touch a sample, so
    // |recon| <= 256 * max_tap_abs.  transaction_prepared callers own the
    // finiteness guarantee for y (the unprepared path just measured it).
    const bool tile_mode = (ihat == nullptr) &&
                           (max_tap_abs <= kTileAmplitudeLimit) &&
                           (opts.transaction_prepared ||
                            max_abs_y <= kTileAmplitudeLimit);

    // Event phase for the cold fragment path.
    auto event_phase = [&](const openuwb::hrp::tx::PulseEvent& e) {
        if (model.cfo_hz == 0.0)
            return cf(static_cast<float>(e.sign), 0.f);
        const double ph = omega * static_cast<double>(e.sample_offset);
        return cf(static_cast<float>(e.sign) * static_cast<float>(std::cos(ph)),
                  static_cast<float>(e.sign) * static_cast<float>(std::sin(ph)));
    };

    double total_ey = 0.0;
    double total_eout = 0.0;

    if (ihat) {
        // --- full-buffer diagnostics: unchanged ihat semantics -------------
        const auto t_zero = Clock::now();
        std::fill(ihat, ihat + n, cf(0.f, 0.f));
        r.zero_us = elapsed_us_f(t_zero);

        const auto t_conv = Clock::now();
        if (clipped) {
            for (size_t i = 0; i < pulses.count; ++i) {
                const openuwb::hrp::tx::PulseEvent& e = pulses.events[i];
                const int64_t pos = lo + int64_t(e.sample_offset);
                if (pos >= clip_hi)
                    break; // events are strictly increasing
                if (pos + int64_t(tap_count) <= clip_lo)
                    continue;
                add_pulse_fragment(ihat, 0, pos, taps, tap_count,
                                   event_phase(e), clip_lo, clip_hi);
            }
        } else {
            accumulate_pulses_range(ihat, lo, pulses.events, pulses.count, taps,
                                    tap_count, model.cfo_hz, omega, rotation,
                                    block_step, disable_simd);
        }
        r.convolution_us = elapsed_us_f(t_conv);
        r.cfo_us = 0.0; // CFO was folded into each pulse; no packet rotation.

        const auto t_check = Clock::now();
        for (int64_t j = clip_lo; j < clip_hi; ++j) {
            if (!finite_cf(ihat[j]) || !finite_cf(y[j] - ihat[j])) {
                r.check_us = elapsed_us_f(t_check);
                r.channel_us = elapsed_us_f(t_channel);
                return fail("nonfinite_reconstruction");
            }
        }
        r.check_us = elapsed_us_f(t_check);
        r.channel_us = elapsed_us_f(t_channel);

        const auto t_subtract = Clock::now();
        if (out != y) {
            if (sub_lo > 0)
                std::copy(y, y + sub_lo, out);
            if (sub_hi < int64_t(n))
                std::copy(y + sub_hi, y + n, out + sub_hi);
        }
        const size_t sub_count = static_cast<size_t>(sub_hi - sub_lo);
        if (opts.compute_roi_energy) {
            openuwb::hrp::rx::vector_sub3_energy_complex(
                out + sub_lo, y + sub_lo, ihat + sub_lo, sub_count, total_ey,
                total_eout);
            r.roi_energy_valid = true;
            r.roi_e_y = total_ey;
            r.roi_e_out = total_eout;
        } else {
            openuwb::hrp::rx::vector_sub3_complex(out + sub_lo, y + sub_lo,
                                              ihat + sub_lo, sub_count);
        }
        r.subtract_us = elapsed_us_f(t_subtract);
    } else if (tile_mode) {
        // --- L1D tiled reconstruction + fused subtract/energy -------------
        // The buffer holds [tile_lo, tile_lo + tile_len) plus the overlap tail
        // that the events of this tile spill into the next one.  The carry
        // copy means every sample receives the same additions in the same
        // (strictly increasing event) order as the full-buffer path, so the
        // result is bit-identical.
        alignas(64) cf tile_buf[kTileSamples + kDiscreteCirMaxTaps];
        const int64_t rel_clip_lo = clip_lo - lo;

        const auto t_zero = Clock::now();
        size_t ev = 0;
        // Skip events whose complete response ends at/before clip_lo.
        while (ev < pulses.count &&
               int64_t(pulses.events[ev].sample_offset) + int64_t(tap_count) <=
                   rel_clip_lo)
            ++ev;
        {
            const size_t first_len = static_cast<size_t>(std::min<int64_t>(
                int64_t(kTileSamples), clip_hi - clip_lo));
            std::fill(tile_buf, tile_buf + first_len + tap_count - 1,
                      cf(0.f, 0.f));
        }
        r.zero_us = elapsed_us_f(t_zero);

        const auto t_conv = Clock::now();
        // Left-clip carry: events starting before clip_lo but whose taps reach
        // into the first tile contribute only their in-window fragments.
        for (; ev < pulses.count; ++ev) {
            const int64_t off = int64_t(pulses.events[ev].sample_offset);
            if (off >= rel_clip_lo)
                break;
            add_pulse_fragment(tile_buf, clip_lo, lo + off, taps, tap_count,
                               event_phase(pulses.events[ev]), clip_lo,
                               clip_hi);
        }

        size_t prev_len = 0;
        bool first_tile = true;
        for (int64_t tile_lo = clip_lo; tile_lo < clip_hi;
             tile_lo += int64_t(kTileSamples)) {
            const size_t tile_len = static_cast<size_t>(std::min<int64_t>(
                int64_t(kTileSamples), clip_hi - tile_lo));
            if (!first_tile) {
                const size_t carry = tap_count - 1;
                if (carry)
                    std::copy(tile_buf + prev_len,
                              tile_buf + prev_len + carry, tile_buf);
                std::fill(tile_buf + carry, tile_buf + tile_len + carry,
                          cf(0.f, 0.f));
            }
            first_tile = false;

            const int64_t rel_end = (tile_lo + int64_t(tile_len)) - lo;
            const size_t ev_begin = ev;
            while (ev < pulses.count &&
                   int64_t(pulses.events[ev].sample_offset) < rel_end)
                ++ev;
            if (ev > ev_begin)
                accumulate_pulses_range(tile_buf, lo - tile_lo,
                                        pulses.events + ev_begin,
                                        ev - ev_begin, taps, tap_count,
                                        model.cfo_hz, omega, rotation,
                                        block_step, disable_simd);

            const int64_t s0 = std::max(tile_lo, sub_lo);
            const int64_t s1 = std::min(tile_lo + int64_t(tile_len), sub_hi);
            if (s1 > s0) {
                double tile_ey = 0.0, tile_eout = 0.0;
                openuwb::hrp::rx::vector_sub3_energy_complex(
                    out + s0, y + s0, tile_buf + (s0 - tile_lo),
                    static_cast<size_t>(s1 - s0), tile_ey, tile_eout);
                total_ey += tile_ey;
                total_eout += tile_eout;
            }
            prev_len = tile_len;
        }
        r.convolution_us = elapsed_us_f(t_conv);
        r.cfo_us = 0.0;
        r.check_us = 0.0;

        // The non-finite flag is the free finite check of the fused pass.
        if (!std::isfinite(total_eout)) {
            r.channel_us = elapsed_us_f(t_channel);
            return fail("nonfinite_reconstruction");
        }
        r.channel_us = elapsed_us_f(t_channel);

        const auto t_subtract = Clock::now();
        if (out != y) {
            if (sub_lo > 0)
                std::copy(y, y + sub_lo, out);
            if (sub_hi < int64_t(n))
                std::copy(y + sub_hi, y + n, out + sub_hi);
        }
        r.subtract_us = elapsed_us_f(t_subtract);
        if (opts.compute_roi_energy) {
            r.roi_energy_valid = true;
            r.roi_e_y = total_ey;
            r.roi_e_out = total_eout;
        }
    } else {
        // --- two-phase scratch.accumulator fallback -----------------------
        // Extreme amplitudes (or an aliasing/capacity corner) never touch the
        // in-place window until every sample has been validated.
        cf* const recon = scratch.accumulator.data();
        const int64_t win_len = clip_hi - clip_lo;
        const auto t_zero = Clock::now();
        std::fill(recon, recon + win_len, cf(0.f, 0.f));
        r.zero_us = elapsed_us_f(t_zero);

        const auto t_conv = Clock::now();
        if (clipped) {
            for (size_t i = 0; i < pulses.count; ++i) {
                const openuwb::hrp::tx::PulseEvent& e = pulses.events[i];
                const int64_t pos = lo + int64_t(e.sample_offset);
                if (pos >= clip_hi)
                    break;
                if (pos + int64_t(tap_count) <= clip_lo)
                    continue;
                add_pulse_fragment(recon, clip_lo, pos, taps, tap_count,
                                   event_phase(e), clip_lo, clip_hi);
            }
        } else {
            accumulate_pulses_range(recon, 0, pulses.events, pulses.count, taps,
                                    tap_count, model.cfo_hz, omega, rotation,
                                    block_step, disable_simd);
        }
        r.convolution_us = elapsed_us_f(t_conv);
        r.cfo_us = 0.0;

        const auto t_check = Clock::now();
        for (int64_t j = clip_lo; j < clip_hi; ++j) {
            const size_t k = static_cast<size_t>(j - clip_lo);
            if (!finite_cf(recon[k]) || !finite_cf(y[j] - recon[k])) {
                r.check_us = elapsed_us_f(t_check);
                r.channel_us = elapsed_us_f(t_channel);
                return fail("nonfinite_reconstruction");
            }
        }
        r.check_us = elapsed_us_f(t_check);
        r.channel_us = elapsed_us_f(t_channel);

        const auto t_subtract = Clock::now();
        if (out != y) {
            if (sub_lo > 0)
                std::copy(y, y + sub_lo, out);
            if (sub_hi < int64_t(n))
                std::copy(y + sub_hi, y + n, out + sub_hi);
        }
        const cf* const sub_recon = recon + (sub_lo - clip_lo);
        const size_t sub_count = static_cast<size_t>(sub_hi - sub_lo);
        if (opts.compute_roi_energy) {
            openuwb::hrp::rx::vector_sub3_energy_complex(
                out + sub_lo, y + sub_lo, sub_recon, sub_count, total_ey,
                total_eout);
            r.roi_energy_valid = true;
            r.roi_e_y = total_ey;
            r.roi_e_out = total_eout;
        } else {
            openuwb::hrp::rx::vector_sub3_complex(out + sub_lo, y + sub_lo,
                                              sub_recon, sub_count);
        }
        r.subtract_us = elapsed_us_f(t_subtract);
    }

    r.packet_samples = pulses.packet_samples;
    r.committed = true;
    r.reason = "committed";
    r.apply_total_us = elapsed_us_f(t_apply);
    return true;
}

} // namespace

bool apply_discrete_cir_pulses(
    const std::complex<float>* y, size_t n, const openuwb::hrp::tx::PulseEventList& pulses,
    const std::complex<float>* reference_sync, size_t sync_n,
    const DiscreteCirModel& model, int64_t roi_lo, int64_t roi_hi,
    DiscreteCirScratch& scratch, std::complex<float>* out,
    std::complex<float>* ihat, DiscreteCirResult* result)
{
    const DiscreteCirApplyOptions opts;
    return apply_discrete_cir_pulses_ex(y, n, pulses, reference_sync, sync_n,
        model, roi_lo, roi_hi, opts, scratch, out, ihat, result);
}

bool apply_discrete_cir_pulses_ex(
    const std::complex<float>* y, size_t n, const openuwb::hrp::tx::PulseEventList& pulses,
    const std::complex<float>* reference_sync, size_t sync_n,
    const DiscreteCirModel& model, int64_t roi_lo, int64_t roi_hi,
    const DiscreteCirApplyOptions& opts, DiscreteCirScratch& scratch,
    std::complex<float>* out, std::complex<float>* ihat,
    DiscreteCirResult* result)
{
    return apply_discrete_cir_pulses_impl(y, n, pulses, reference_sync, sync_n,
        model, roi_lo, roi_hi, opts, scratch, out, ihat, result);
}

DiscreteCirResult fullpacket_cancel_discrete_ex(
    const std::complex<float>* y,
    size_t n,
    const std::vector<uint8_t>& phr_bits,
    const std::vector<uint8_t>& wire_psdu,
    bool fcs_pass,
    const openuwb::hrp::tx::ModConfig& profile,
    const DiscreteCirModel& model,
    const std::complex<float>* reference_sync,
    size_t sync_n,
    int64_t roi_lo,
    int64_t roi_hi,
    const DiscreteCirApplyOptions& opts,
    DiscreteCirScratch& scratch,
    std::complex<float>* out,
    std::complex<float>* ihat)
{
    DiscreteCirResult r;
    const auto t_validate = Clock::now();
    auto fail = [&](const char* reason) {
        if (opts.copy_out_on_fail && out && y && n > 0 && out != y)
            std::copy(y, y + n, out);
        if (ihat && ihat != y && ihat != out)
            std::fill(ihat, ihat + n, cf(0.f, 0.f));
        r.committed = false;
        r.reason = reason;
        r.validate_us = elapsed_us_f(t_validate);
        return r;
    };

    if (!y || !out || n == 0 || (ihat && (ihat == y || ihat == out)))
        return fail("invalid_buffers");

    const char* sf = transaction_scratch_failure(scratch, n);
    if (sf)
        return fail(sf);
    if (!reference_sync || sync_n != scratch.sps)
        return fail("invalid_template");
    if (!fcs_pass)
        return fail("fcs_failed");
    // The Legacy-pulse gate only protects the shaped-waveform path, which
    // needs profile.pulse to remodulate.  The Ipatov path uses the private
    // unit-impulse profile and must not reject a non-Legacy caller profile.
    if (profile.insert_sts || profile.ranging || !profile.sfd_mode ||
        !hrp::is_valid_hrp_code_index(profile.code_index) ||
        !hrp::sync_reps_supported(profile.sync_repetitions) ||
        openuwb::hrp::GetSfdSequence(profile.sfd_mode).empty() ||
        (!model.impulse_template &&
         profile.pulse.shape != openuwb::hrp::tx::PulseShape::Legacy))
        return fail("unsupported_profile");
    // Historical contract for direct callers: only code10 / 64 SYNC / 4z2 is
    // exercised by the frozen full-packet core.  Unified SIC opts in through
    // prepare_discrete_cir(allow_configured_profile) and may use its own
    // validated public profile.
    if (!scratch.allow_configured_profile &&
        (profile.code_index != 10 || profile.sync_repetitions != 64 ||
         std::strcmp(profile.sfd_mode, "4z2") != 0))
        return fail("unsupported_profile");
    if (phr_bits.size() != 19 || wire_psdu.size() < 2 ||
        wire_psdu.size() > hrp::kMaxPsduBytes)
        return fail("invalid_frame_length");
    const size_t crc_len = wire_psdu.size() - 2;
    const uint16_t crc_expected =
        static_cast<uint16_t>(wire_psdu[crc_len]) |
        static_cast<uint16_t>(static_cast<uint16_t>(wire_psdu[crc_len + 1]) << 8);
    if (hrp::codec::crc16_802154(wire_psdu.data(), crc_len) != crc_expected)
        return fail("fcs_failed");
    openuwb::hrp::tx::detail::encode_phr19(wire_psdu.size(),
                              profile.sync_repetitions,
                              profile.ranging,
                              scratch.expected_phr);
    for (size_t i = 0; i < 19; ++i)
        if (phr_bits[i] > 1 ||
            phr_bits[i] != static_cast<uint8_t>(scratch.expected_phr[i]))
            return fail("unsupported_phr");

    const char* mf = model_failure(model, scratch.sps, n);
    if (mf)
        return fail(mf);
    if (roi_lo < 0 || roi_hi > int64_t(n) || roi_hi <= roi_lo)
        return fail("invalid_roi");
    // Sparse SIC experiment trusts the receiver IQ: do not scan the entire
    // window for NaN/Inf. Keep frame/model/bounds validation and the standalone
    // public apply input check. Legacy waveform transactions retain the scan
    // unless the caller already prepared the transaction.
    if (!opts.transaction_prepared &&
        (out == y || !(model.impulse_template && scratch.sparse_pulse_reconstruct)))
        for (size_t i = 0; i < n; ++i)
            if (!finite_cf(y[i]))
                return fail("nonfinite_input");
    r.validate_us = elapsed_us_f(t_validate);

    // Remodulate the decoded wire PSDU once into the scratch packet buffer.
    // The capacity is the REAL buffer length, not the estimator's planning
    // bound, so a stale max_packet_samples cannot reject a fitting packet.
    const auto t_tx = Clock::now();
    if (model.impulse_template != scratch.ipatov_correlation) {
        return fail("template_kind_mismatch");
    }
    const bool real_only = model.impulse_template;
    if (real_only && scratch.sparse_pulse_reconstruct) {
        // Sparse experiment: the decoded packet is generated as positions and
        // signs only.  No real/complex waveform is materialized.
        openuwb::hrp::tx::PulseEventList pulses;
        const bool tx_ok = openuwb::hrp::tx::encode_pulse_events(
            wire_psdu.data(), wire_psdu.size(), scratch.impulse_profile,
            scratch.modulator, scratch.waveform.size(), pulses, openuwb::hrp::tx::ImpulseMode::UnitImpulse);
        if (!tx_ok || pulses.count == 0) {
            r.tx_us = elapsed_us_f(t_tx);
            return fail("tx_failed");
        }
        const double tx_us = elapsed_us_f(t_tx);

        DiscreteCirApplyOptions prepared = opts;
        // Out-of-place callers do not risk corrupting y on a late failure, so
        // they keep the sparse fast path; in-place callers only skip the scan
        // when the caller explicitly prepared the transaction.
        prepared.transaction_prepared = opts.transaction_prepared || (out != y);
        DiscreteCirResult applied;
        apply_discrete_cir_pulses_impl(y, n, pulses, reference_sync, sync_n, model,
                                  roi_lo, roi_hi, prepared, scratch, out, ihat,
                                  &applied, true);
        applied.validate_us = r.validate_us;
        applied.tx_us = tx_us;
        return applied;
    }

    size_t packet_n = 0;
    const bool tx_ok = real_only
        ? openuwb::hrp::tx::modulate_waveform(wire_psdu.data(), wire_psdu.size(),
                                    scratch.impulse_profile, scratch.modulator,
                                                nullptr,
                                    scratch.waveform.size(), packet_n,
                                                openuwb::hrp::tx::ImpulseMode::UnitImpulse)
        : openuwb::hrp::tx::modulate_waveform(wire_psdu.data(), wire_psdu.size(), profile,
                            scratch.modulator, scratch.waveform.data(),
                            scratch.waveform.size(), packet_n);
    if (!tx_ok || packet_n == 0 || packet_n > scratch.waveform.size()) {
        r.tx_us = elapsed_us_f(t_tx);
        return fail("tx_failed");
    }
    const double tx_us = elapsed_us_f(t_tx);

    DiscreteCirResult applied;
    apply_discrete_cir_impl(y,
                       n,
                       real_only ? nullptr : scratch.waveform.data(),
                       packet_n,
                       reference_sync,
                       sync_n,
                       model,
                       roi_lo,
                       roi_hi,
                       opts,
                       scratch,
                       out,
                       ihat,
                       &applied,
                       real_only ? scratch.modulator.iq_re.data() : nullptr);
    // apply() owns channel_us/subtract_us/apply_total_us; the wrapper owns the
    // validation and remodulation stages (never double-counted as children).
    applied.validate_us = r.validate_us;
    applied.tx_us = tx_us;
    return applied;
}

DiscreteCirResult fullpacket_cancel_discrete(
    const std::complex<float>* y,
    size_t n,
    const std::vector<uint8_t>& phr_bits,
    const std::vector<uint8_t>& wire_psdu,
    bool fcs_pass,
    const openuwb::hrp::tx::ModConfig& profile,
    const DiscreteCirModel& model,
    const std::complex<float>* reference_sync,
    size_t sync_n,
    int64_t roi_lo,
    int64_t roi_hi,
    DiscreteCirScratch& scratch,
    std::complex<float>* out,
    std::complex<float>* ihat)
{
    const DiscreteCirApplyOptions opts;
    return fullpacket_cancel_discrete_ex(y, n, phr_bits, wire_psdu, fcs_pass,
                                         profile, model, reference_sync, sync_n,
                                         roi_lo, roi_hi, opts, scratch, out,
                                         ihat);
}

} // namespace sic
} // namespace openuwb
