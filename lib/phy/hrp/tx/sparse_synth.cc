/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Sparse TX waveform synthesizer (openuwb_dsp).
 *
 * Implements include/openuwb/phy/hrp/tx/detail/sparse_synth.h exactly.
 *
 * Math (see the frozen header and
 * docs/独立发射机每帧实时生成与稀疏多相合成架构方案_2026-12-05.md §3.3):
 *
 *   y[m] = sum_k s_k * sum_j p[j] * h(m*M - (n_k+j)*L)
 *
 * with q_k = floor(n_k*L/M), r_k = (n_k*L) mod M and the M real composite
 * kernels
 *
 *   g_r[dm] = sum_j p[j] * h(dm*M - r - j*L)     (h index outside [0,T) -> 0)
 *
 * so that y[q_k + dm] += s_k * g_{r_k}[dm].
 *
 * Design notes that must not regress:
 *   - openuwb_dsp must not include any openuwb/phy header; only pulse taps
 *     and their length cross the interface.
 *   - prepare() owns the kernel/scratch allocations.  synthesize_*() never
 *     allocates apart from out_sc16/tail_sc16 resizing and the first fill of
 *     an LRU snapshot slot.
 *   - No std::complex multiplication and no std::exp/std::polar on the hot
 *     path.
 *   - Scalar and AVX2 kernels are bit-identical.
 *
 * Execution paths:
 *   AutoPeak       full real float buffer -> scan peak -> scale -> quantize.
 *   FixedNominal   L1D 4096-sample tiling with an 8-slot immutable prefix LRU
 *                  and a split output: the prefix SC16 is emitted by
 *                  shared_ptr (zero copy) and only the PHR+payload tail is
 *                  written.
 *   ExplicitScale  as FixedNominal with a caller-provided scale.
 *
 * The prefix snapshot caches the native SC16 output of [0, prefix_N) plus the
 * real float overlap [prefix_N, prefix_N + K_pad).  Snapshots live in a fixed
 * pool behind shared_ptr, so an LRU eviction on the synthesis thread can never
 * invalidate a prefix that a send thread is still transmitting.
 */

#include <openuwb/phy/hrp/tx/detail/sparse_synth.h>

#include <openuwb/dsp/cfo_rotator.h>
#include <openuwb/phy/hrp/tx/detail/sparse_kernels.h>
#include <openuwb/support/simd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <new>
#include <utility>
#include <vector>
#include "sparse_synth_internal.h"
// Stage C1 split of sparse_synth.cc (zero semantic change): see sparse_synth_internal.h.
namespace openuwb {
namespace hrp { namespace tx {
namespace detail {

bool SparseSynth::synthesize_sc16(
    const PulseEvent* events,
    size_t event_count,
    size_t packet_samples,
    const SparseSynthFrameParams& params,
    std::vector<std::complex<int16_t>>& out_sc16,
    SparseSynthStats* stats,
    std::string* error)
{
    using Clock = std::chrono::steady_clock;
    const bool want_clock = (stats != nullptr) ||
                            (impl_ && impl_->profile_enabled);
    Clock::time_point t_begin;
    if (want_clock)
        t_begin = Clock::now();

    SparseSynthStats st{};
    Impl* const sp = impl_.get();
    const bool prof = sp && sp->profile_enabled;
    if (prof)
        sp->prof = SparseSynthProfile{};
    const uint64_t t_setup0 = prof ? profile_ticks() : 0;

    auto fail = [&](const char* msg) -> bool {
        if (error)
            *error = msg;
        if (prof) {
            st.profile = sp->prof;
            st.profiled = true;
        }
        if (stats)
            *stats = st;
        return false;
    };

    if (!impl_ || !impl_->prepared)
        return fail("tx_sparse_synth: not prepared");

    Impl& s = *impl_;

    auto publish = [&]() {
        if (s.profile_enabled) {
            st.profile = s.prof;
            st.profiled = true;
        }
        if (stats)
            *stats = st;
    };

    if (!params.pulse_taps || params.pulse_len < 2 ||
        params.pulse_len > s.max_pulse_taps)
        return fail("tx_sparse_synth: unsupported pulse taps");
    if (event_count > 0 && !events)
        return fail("tx_sparse_synth: null event list");

    if (!params.events_trusted) {
        if (const char* e = s.validate_events(events, event_count,
                                              packet_samples))
            return fail(e);
    }

    st.events = event_count;

    if (packet_samples == 0) {
        out_sc16.resize(0);
        if (want_clock)
            st.synth_us = std::chrono::duration<double, std::micro>(
                              Clock::now() - t_begin)
                              .count();
        publish();
        return true;
    }

    const size_t N = s.native_length(packet_samples);
    if (N > s.max_native)
        return fail("tx_sparse_synth: frame exceeds max_native_samples");
    st.native_samples = N;

    if (params.gain_mode == GainMode::ExplicitScale &&
        !(params.sc16_scale > 0.0f))
        return fail("tx_sparse_synth: ExplicitScale needs sc16_scale > 0");

    if (s.profile_enabled) {
        s.prof.setup_us += s.ticks_to_us(profile_ticks() - t_setup0);
    }

    const uint64_t t_kernel = s.tick();
    if (!s.rebuild_kernel(params.pulse_taps, params.pulse_len))
        return fail("tx_sparse_synth: kernel table capacity exceeded");
    if (s.profile_enabled)
        s.prof.kernel_us += s.ticks_to_us(s.tick() - t_kernel);
    if (s.stride == 0) {
        s.stride = kernel_length_for(s.T, s.L, s.M, params.pulse_len);
        s.padded_stride = s.stride + 16;
    }

    const bool simd =
        (g_sparse_simd_disabled.load(std::memory_order_relaxed) == 0);

    double omega = 0.0;
    if (params.digital_cfo_hz != 0.0) {
        const double fs = s.cfg.native_rate_hz;
        if (!(fs > 0.0))
            return fail("tx_sparse_synth: digital CFO needs native_rate_hz>0");
        omega = 2.0 * kPi * params.digital_cfo_hz / fs;
        if (!std::isfinite(omega))
            return fail("tx_sparse_synth: non-finite digital CFO");
    }

    out_sc16.resize(N);
    int16_t* out_iq = reinterpret_cast<int16_t*>(out_sc16.data());
    Sc16QuantAccum qa;
    size_t prefix_N = 0;
    const size_t prefix_count = std::min(params.prefix_event_count,
                                         event_count);
    const bool want_prefix = params.enable_prefix_snapshot &&
                             prefix_count > 0;

    auto elapsed = [&]() {
        if (want_clock)
            st.synth_us = std::chrono::duration<double, std::micro>(
                              Clock::now() - t_begin)
                              .count();
    };

    // -----------------------------------------------------------------
    // AutoPeak: full real frame buffer, legacy per-frame full scale.
    // -----------------------------------------------------------------
    if (params.gain_mode == GainMode::AutoPeak) {
        const uint64_t t_acc = s.tick();
        s.accumulate_full(events, event_count, N, simd);
        if (s.profile_enabled)
            s.prof.accumulate_us += s.ticks_to_us(s.tick() - t_acc);
        const uint64_t t_pk = s.tick();
        const float peak = s.scan_peak(N);
        if (s.profile_enabled)
            s.prof.scan_peak_us += s.ticks_to_us(s.tick() - t_pk);
        st.peak_abs = peak;
        float scale;
        if (peak > 0.0f)
            scale = 32767.0f * 0.99f * params.amplitude_scale / peak;
        else
            scale = 1.0f;
        if (!std::isfinite(scale))
            return fail("tx_sparse_synth: non-finite AutoPeak scale");
        st.scale_used = scale;

        if (want_prefix) {
            const size_t c = prefix_count;
            if (c < event_count) {
                int64_t q = 0;
                uint32_t r = 0;
                event_qr(events[c].sample_offset, s.L, s.M, q, r);
                prefix_N = static_cast<size_t>(q);
            } else {
                prefix_N = N;
            }
            const std::vector<float>* overlap = nullptr;
            std::shared_ptr<const PrefixSnapshot> snap = s.lookup_prefix(
                events, c, prefix_N, params.prefix_generation, scale,
                params.digital_cfo_hz, &overlap);
            if (snap) {
                if (snap->non_finite) {
                    st.non_finite = true;
                    return fail("tx_sparse_synth: non-finite AutoPeak samples");
                }
                s.join_prefix(*snap, prefix_N, out_sc16);
                const uint64_t t_q = s.tick();
                s.quantize_range(s.native_f32.get() + prefix_N,
                                 N - prefix_N, scale, omega,
                                 static_cast<int64_t>(prefix_N),
                                 out_iq + 2 * prefix_N, qa, simd);
                if (s.profile_enabled)
                    s.prof.quantize_us += s.ticks_to_us(s.tick() - t_q);
                qa.saturated += snap->saturated;
                st.prefix_hit = true;
            } else {
                Sc16QuantAccum qa_prefix;
                Sc16QuantAccum qa_tail;
                const uint64_t t_q = s.tick();
                if (prefix_N > 0)
                    s.quantize_range(s.native_f32.get(), prefix_N, scale, omega,
                                     0, out_iq, qa_prefix, simd);
                if (N > prefix_N)
                    s.quantize_range(s.native_f32.get() + prefix_N,
                                     N - prefix_N, scale, omega,
                                     static_cast<int64_t>(prefix_N),
                                     out_iq + 2 * prefix_N, qa_tail, simd);
                if (s.profile_enabled)
                    s.prof.quantize_us += s.ticks_to_us(s.tick() - t_q);
                qa.saturated = qa_prefix.saturated + qa_tail.saturated;
                qa.peak_abs = std::max(qa_prefix.peak_abs, qa_tail.peak_abs);
                qa.non_finite = qa_prefix.non_finite || qa_tail.non_finite;
                st.prefix_hit = false;
                if (!qa_prefix.non_finite)
                    s.snapshot_from_output(events, c, prefix_N,
                                           params.prefix_generation, scale,
                                           params.digital_cfo_hz,
                                           out_sc16.data(),
                                           qa_prefix.saturated);
            }
        } else {
            const uint64_t t_q = s.tick();
            s.quantize_range(s.native_f32.get(), N, scale, omega, 0, out_iq,
                             qa, simd);
            if (s.profile_enabled)
                s.prof.quantize_us += s.ticks_to_us(s.tick() - t_q);
            st.prefix_hit = false;
        }
        elapsed();
        st.prefix_samples = prefix_N;
        st.saturated = qa.saturated;
        st.non_finite = qa.non_finite;
        if (qa.non_finite)
            return fail("tx_sparse_synth: non-finite AutoPeak samples");
        publish();
        return true;
    }

    // -----------------------------------------------------------------
    // FixedNominal / ExplicitScale.
    // -----------------------------------------------------------------
    float scale = 0.0f;
    bool full_buffer = false;

    if (params.gain_mode == GainMode::FixedNominal) {
        float nominal = params.nominal_peak;
        if (!(nominal > 0.0f))
            nominal = s.cached_nominal_peak;
        if (!(nominal > 0.0f)) {
            const uint64_t t_acc = s.tick();
            s.accumulate_full(events, event_count, N, simd);
            if (s.profile_enabled)
                s.prof.accumulate_us += s.ticks_to_us(s.tick() - t_acc);
            const uint64_t t_pk = s.tick();
            float peak = s.scan_peak(N);
            if (s.profile_enabled)
                s.prof.scan_peak_us += s.ticks_to_us(s.tick() - t_pk);
            if (!(peak > 0.0f))
                peak = 1.0f;
            s.cached_nominal_peak = peak;
            nominal = peak;
            full_buffer = true;
            st.peak_abs = peak;
        }
        const float gain = params.peak_amplitude / nominal;
        scale = 32767.0f * 0.99f * gain * params.amplitude_scale;
    } else {
        scale = params.sc16_scale * params.amplitude_scale;
    }

    if (!std::isfinite(scale))
        return fail("tx_sparse_synth: non-finite output scale");
    st.scale_used = scale;

    if (full_buffer) {
        if (want_prefix) {
            const size_t c = prefix_count;
            int64_t q = 0;
            uint32_t r = 0;
            event_qr(events[c < event_count ? c : 0].sample_offset, s.L, s.M,
                     q, r);
            prefix_N = (c < event_count) ? static_cast<size_t>(q) : N;
            Sc16QuantAccum qa_prefix;
            Sc16QuantAccum qa_tail;
            const uint64_t t_q = s.tick();
            if (prefix_N > 0)
                s.quantize_range(s.native_f32.get(), prefix_N, scale, omega, 0,
                                 out_iq, qa_prefix, simd);
            if (N > prefix_N)
                s.quantize_range(s.native_f32.get() + prefix_N, N - prefix_N,
                                 scale, omega, static_cast<int64_t>(prefix_N),
                                 out_iq + 2 * prefix_N, qa_tail, simd);
            if (s.profile_enabled)
                s.prof.quantize_us += s.ticks_to_us(s.tick() - t_q);
            qa.saturated = qa_prefix.saturated + qa_tail.saturated;
            qa.peak_abs = std::max(qa_prefix.peak_abs, qa_tail.peak_abs);
            qa.non_finite = qa_prefix.non_finite || qa_tail.non_finite;
            st.prefix_hit = false;
            if (!qa_prefix.non_finite)
                s.snapshot_from_output(events, c, prefix_N,
                                       params.prefix_generation, scale,
                                       params.digital_cfo_hz, out_sc16.data(),
                                       qa_prefix.saturated);
        } else {
            const uint64_t t_q = s.tick();
            s.quantize_range(s.native_f32.get(), N, scale, omega, 0, out_iq,
                             qa, simd);
            if (s.profile_enabled)
                s.prof.quantize_us += s.ticks_to_us(s.tick() - t_q);
            st.prefix_hit = false;
        }
    } else if (want_prefix) {
        const size_t c = prefix_count;
        int64_t q = 0;
        uint32_t r = 0;
        event_qr(events[c < event_count ? c : 0].sample_offset, s.L, s.M, q, r);
        prefix_N = (c < event_count) ? static_cast<size_t>(q) : N;

        const std::vector<float>* overlap = nullptr;
        std::shared_ptr<const PrefixSnapshot> snap = s.lookup_prefix(
            events, c, prefix_N, params.prefix_generation, scale,
            params.digital_cfo_hz, &overlap);
        const bool hit = static_cast<bool>(snap);
        if (!snap) {
            snap = s.build_prefix(events, c, prefix_N,
                                  params.prefix_generation, scale, omega,
                                  params.digital_cfo_hz, simd);
            overlap = snap ? &s.prefix_overlap : nullptr;
        }
        if (!snap)
            return fail("tx_sparse_synth: prefix snapshot pool exhausted");
        if (snap->non_finite) {
            st.non_finite = true;
            return fail("tx_sparse_synth: non-finite samples");
        }
        s.join_prefix(*snap, prefix_N, out_sc16);
        s.run_tiles_range(events + c, event_count - c, prefix_N, N,
                          overlap->data(), true, scale, omega,
                          out_iq + 2 * prefix_N, qa, simd);
        qa.saturated += snap->saturated;
        qa.peak_abs = std::max(qa.peak_abs, snap->peak_abs);
        st.prefix_hit = hit;
    } else {
        s.run_tiles_range(events, event_count, 0, N, nullptr, false, scale,
                          omega, out_iq, qa, simd);
        st.prefix_hit = false;
    }

    st.saturated = qa.saturated;
    st.non_finite = qa.non_finite;
    st.prefix_samples = prefix_N;
    if (!full_buffer) {
        st.peak_abs = qa.peak_abs;
    }

    elapsed();

    if (qa.non_finite)
        return fail("tx_sparse_synth: non-finite samples");

    publish();
    return true;
}

bool SparseSynth::synthesize_split_sc16(
    const PulseEvent* prefix_events,
    size_t prefix_count,
    const PulseEvent* dynamic_events,
    size_t dynamic_count,
    size_t packet_samples,
    const SparseSynthFrameParams& params,
    SparseSynthSplitOutput& out,
    SparseSynthStats* stats,
    std::string* error)
{
    using Clock = std::chrono::steady_clock;
    const bool want_clock = (stats != nullptr) ||
                            (impl_ && impl_->profile_enabled);
    Clock::time_point t_begin;
    if (want_clock)
        t_begin = Clock::now();

    SparseSynthStats st{};
    Impl* const sp = impl_.get();
    const bool prof = sp && sp->profile_enabled;
    if (prof)
        sp->prof = SparseSynthProfile{};
    const uint64_t t_setup0 = prof ? profile_ticks() : 0;

    std::vector<std::complex<int16_t>>* const tail_buffer = out.tail_sc16;
    out.prefix_ref.reset();
    out.tail_sc16 = tail_buffer;
    out.total_native_samples = 0;
    out.prefix_samples = 0;

    auto fail = [&](const char* msg) -> bool {
        if (error)
            *error = msg;
        if (prof) {
            st.profile = sp->prof;
            st.profiled = true;
        }
        if (stats)
            *stats = st;
        return false;
    };

    if (!impl_ || !impl_->prepared)
        return fail("tx_sparse_synth: not prepared");
    Impl& s = *impl_;

    auto publish = [&]() {
        if (s.profile_enabled) {
            st.profile = s.prof;
            st.profiled = true;
        }
        if (stats)
            *stats = st;
    };

    if (!params.pulse_taps || params.pulse_len < 2 ||
        params.pulse_len > s.max_pulse_taps)
        return fail("tx_sparse_synth: unsupported pulse taps");
    if ((prefix_count > 0 && !prefix_events) ||
        (dynamic_count > 0 && !dynamic_events))
        return fail("tx_sparse_synth: null event list");
    if (!out.tail_sc16)
        return fail("tx_sparse_synth: null split tail buffer");

    if (!params.events_trusted) {
        if (const char* e =
                s.validate_events(prefix_events, prefix_count, packet_samples))
            return fail(e);
        if (const char* e = s.validate_events(dynamic_events, dynamic_count,
                                              packet_samples))
            return fail(e);
        if (prefix_count > 0 && dynamic_count > 0 &&
            dynamic_events[0].sample_offset <=
                prefix_events[prefix_count - 1].sample_offset)
            return fail("tx_sparse_synth: split events not strictly ordered");
    }

    st.events = prefix_count + dynamic_count;

    if (packet_samples == 0) {
        out.tail_sc16->resize(0);
        out.total_native_samples = 0;
        out.prefix_samples = 0;
        if (want_clock)
            st.synth_us = std::chrono::duration<double, std::micro>(
                              Clock::now() - t_begin)
                              .count();
        publish();
        return true;
    }

    const size_t N = s.native_length(packet_samples);
    if (N > s.max_native)
        return fail("tx_sparse_synth: frame exceeds max_native_samples");
    st.native_samples = N;

    if (params.gain_mode == GainMode::ExplicitScale &&
        !(params.sc16_scale > 0.0f))
        return fail("tx_sparse_synth: ExplicitScale needs sc16_scale > 0");

    if (s.profile_enabled)
        s.prof.setup_us += s.ticks_to_us(profile_ticks() - t_setup0);

    const uint64_t t_kernel = s.tick();
    if (!s.rebuild_kernel(params.pulse_taps, params.pulse_len))
        return fail("tx_sparse_synth: kernel table capacity exceeded");
    if (s.profile_enabled)
        s.prof.kernel_us += s.ticks_to_us(s.tick() - t_kernel);
    if (s.stride == 0) {
        s.stride = kernel_length_for(s.T, s.L, s.M, params.pulse_len);
        s.padded_stride = s.stride + 16;
    }

    const bool simd =
        (g_sparse_simd_disabled.load(std::memory_order_relaxed) == 0);

    double omega = 0.0;
    if (params.digital_cfo_hz != 0.0) {
        const double fs = s.cfg.native_rate_hz;
        if (!(fs > 0.0))
            return fail("tx_sparse_synth: digital CFO needs native_rate_hz>0");
        omega = 2.0 * kPi * params.digital_cfo_hz / fs;
        if (!std::isfinite(omega))
            return fail("tx_sparse_synth: non-finite digital CFO");
    }

    size_t prefix_N = N;
    if (dynamic_count > 0) {
        int64_t q = 0;
        uint32_t r = 0;
        event_qr(dynamic_events[0].sample_offset, s.L, s.M, q, r);
        prefix_N = static_cast<size_t>(q);
    }
    if (prefix_N > N)
        prefix_N = N;

    // -----------------------------------------------------------------
    // AutoPeak and the one-time nominal measure need the whole frame peak, so
    // they fall back to a full contiguous synthesis (prefix_ref stays null and
    // the tail holds the complete waveform).  A snapshot is still seeded for
    // the following frames.
    // -----------------------------------------------------------------
    if (params.gain_mode == GainMode::AutoPeak ||
        (params.gain_mode == GainMode::FixedNominal &&
         !(params.nominal_peak > 0.0f) && !(s.cached_nominal_peak > 0.0f))) {
        std::vector<PulseEvent>& merged = s.merge_buf;
        merged.clear();
        merged.reserve(prefix_count + dynamic_count);
        if (prefix_count)
            merged.insert(merged.end(), prefix_events,
                          prefix_events + prefix_count);
        if (dynamic_count)
            merged.insert(merged.end(), dynamic_events,
                          dynamic_events + dynamic_count);
        const bool ok = synthesize_sc16(merged.data(), merged.size(),
                                        packet_samples, params,
                                        *out.tail_sc16, stats, error);
        if (!ok)
            return false;
        out.prefix_ref.reset();
        out.total_native_samples = out.tail_sc16->size();
        out.prefix_samples = 0;
        return true;
    }

    // -----------------------------------------------------------------
    // FixedNominal / ExplicitScale split path.
    // -----------------------------------------------------------------
    float scale = 0.0f;
    if (params.gain_mode == GainMode::FixedNominal) {
        float nominal = params.nominal_peak;
        if (!(nominal > 0.0f))
            nominal = s.cached_nominal_peak;
        const float gain = params.peak_amplitude / nominal;
        scale = 32767.0f * 0.99f * gain * params.amplitude_scale;
    } else {
        scale = params.sc16_scale * params.amplitude_scale;
    }
    if (!std::isfinite(scale))
        return fail("tx_sparse_synth: non-finite output scale");
    st.scale_used = scale;

    Sc16QuantAccum qa;
    std::shared_ptr<const PrefixSnapshot> prefix_ref;
    const std::vector<float>* overlap = nullptr;

    if (prefix_count > 0 && prefix_N > 0 && params.enable_prefix_snapshot) {
        prefix_ref = s.lookup_prefix(prefix_events, prefix_count, prefix_N,
                                     params.prefix_generation, scale,
                                     params.digital_cfo_hz, &overlap);
        if (prefix_ref) {
            st.prefix_hit = true;
        } else {
            st.prefix_hit = false;
            prefix_ref = s.build_prefix(prefix_events, prefix_count, prefix_N,
                                        params.prefix_generation, scale, omega,
                                        params.digital_cfo_hz, simd);
            overlap = prefix_ref ? &s.prefix_overlap : nullptr;
        }
        if (!prefix_ref)
            return fail("tx_sparse_synth: prefix snapshot pool exhausted");
        if (prefix_ref->non_finite) {
            st.non_finite = true;
            return fail("tx_sparse_synth: non-finite samples");
        }
    }

    out.tail_sc16->resize(N - prefix_N);
    int16_t* tail_iq = reinterpret_cast<int16_t*>(out.tail_sc16->data());

    if (prefix_ref) {
        s.run_tiles_range(dynamic_events, dynamic_count, prefix_N, N,
                          overlap->data(), true, scale, omega, tail_iq, qa,
                          simd);
        st.peak_abs = std::max(prefix_ref->peak_abs, qa.peak_abs);
        qa.saturated += prefix_ref->saturated;
    } else {
        // No prefix to reference: synthesize the whole frame into the tail so
        // the caller's scatter-gather path still works.
        std::vector<PulseEvent>& merged = s.merge_buf;
        merged.clear();
        if (prefix_count)
            merged.insert(merged.end(), prefix_events,
                          prefix_events + prefix_count);
        if (dynamic_count)
            merged.insert(merged.end(), dynamic_events,
                          dynamic_events + dynamic_count);
        out.tail_sc16->resize(N);
        const bool ok = synthesize_sc16(merged.data(), merged.size(),
                                        packet_samples, params,
                                        *out.tail_sc16, stats, error);
        if (!ok)
            return false;
        out.total_native_samples = N;
        out.prefix_samples = 0;
        return true;
    }

    st.saturated = qa.saturated;
    st.non_finite = qa.non_finite;
    st.prefix_samples = prefix_N;
    if (want_clock)
        st.synth_us =
            std::chrono::duration<double, std::micro>(Clock::now() - t_begin)
                .count();

    out.prefix_ref = std::move(prefix_ref);
    out.total_native_samples = N;
    out.prefix_samples = prefix_N;

    if (qa.non_finite)
        return fail("tx_sparse_synth: non-finite samples");

    publish();
    return true;
}

} // namespace detail
} } // namespace hrp::tx
} // namespace openuwb
