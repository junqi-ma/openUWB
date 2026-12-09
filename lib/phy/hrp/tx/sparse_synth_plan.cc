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

std::atomic<int> g_sparse_simd_disabled{ 0 };

// ===========================================================================

SparseSynth::SparseSynth()
    : impl_(std::make_unique<Impl>())
{
}

SparseSynth::~SparseSynth() = default;

SparseSynth::SparseSynth(SparseSynth&&) noexcept = default;
SparseSynth& SparseSynth::operator=(SparseSynth&&) noexcept = default;

bool SparseSynth::prepare(const SparseSynthConfig& cfg,
                            size_t max_native_samples,
                            std::string& error)
{
    if (!impl_)
        impl_ = std::make_unique<Impl>();

    if (cfg.interp == 0 || cfg.decim == 0) {
        error = "tx_sparse_synth: interp and decim must be non-zero";
        return false;
    }
    if (cfg.resampler_taps.empty()) {
        error = "tx_sparse_synth: empty resampler taps";
        return false;
    }
    if (cfg.max_pulse_taps < 2) {
        error = "tx_sparse_synth: max_pulse_taps must be >= 2";
        return false;
    }
    if (max_native_samples == 0) {
        error = "tx_sparse_synth: max_native_samples must be non-zero";
        return false;
    }

    Impl& s = *impl_;
    s.cfg = cfg;
    s.L = cfg.interp;
    s.M = cfg.decim;
    s.T = cfg.resampler_taps.size();
    s.max_pulse_taps = cfg.max_pulse_taps;
    s.max_native = max_native_samples;

    // Opt-in per-stage profiling.  Keep the hot path untouched unless asked.
    // The baseband layer never reads the environment; the caller passes the
    // explicit SparseSynthConfig::enable_stage_profile switch.
    s.profile_enabled = cfg.enable_stage_profile;
    if (s.profile_enabled) {
        // Calibrate rdtsc against steady_clock once (~2 ms), prepare() only.
        using CalClock = std::chrono::steady_clock;
        const auto c0 = CalClock::now();
        const uint64_t t0 = profile_ticks();
        while (std::chrono::duration<double>(CalClock::now() - c0).count() <
               0.002) {
        }
        const uint64_t t1 = profile_ticks();
        const double secs =
            std::chrono::duration<double>(CalClock::now() - c0).count();
        if (t1 > t0 && secs > 0.0)
            s.ticks_per_us = static_cast<double>(t1 - t0) / (secs * 1.0e6);
        if (!(s.ticks_per_us > 0.0))
            s.profile_enabled = false;
    }
    s.prof = SparseSynthProfile{};

    s.table_capacity_pad =
        kernel_length_for(s.T, s.L, s.M, s.max_pulse_taps) + 16;
    s.stride = 0;
    s.padded_stride = 0;
    s.kernel_gen = 0;
    s.pulse_cache_len = 0;

    try {
        s.table.assign(static_cast<size_t>(s.M) * s.table_capacity_pad, 0.0f);
        s.pulse_cache.assign(s.max_pulse_taps, 0.0f);
        s.rot_c.assign(kTileSamples, 0.0f);
        s.rot_i.assign(kTileSamples, 0.0f);
        s.prefix_overlap.assign(s.table_capacity_pad, 0.0f);
        s.merge_buf.reserve(s.max_native / 2 + 16);

        if (!s.native_f32.allocate(max_native_samples + s.table_capacity_pad +
                                   16))
            throw std::bad_alloc();
        if (!s.tile.allocate(kTileSamples + s.table_capacity_pad + 16))
            throw std::bad_alloc();

        s.pool = std::make_shared<Impl::SnapshotPool>();
        s.pool->init(kSnapshotPool);
    } catch (const std::bad_alloc&) {
        s.prepared = false;
        error = "tx_sparse_synth: allocation failed";
        return false;
    }

    for (auto& e : s.prefix_lru)
        e = Impl::PrefixEntry{};
    s.prefix_clock = 0;
    s.cached_nominal_peak = 0.0f;
    s.prepared = true;
    return true;
}

bool SparseSynth::supports_pulse(size_t pulse_len) const
{
    if (!impl_ || !impl_->prepared)
        return false;
    return pulse_len >= 2 && pulse_len <= impl_->max_pulse_taps;
}

void SparseSynth::invalidate_prefix_snapshot()
{
    if (!impl_)
        return;
    for (auto& e : impl_->prefix_lru)
        e = Impl::PrefixEntry{};
    impl_->prefix_clock = 0;
}

void SparseSynth::set_nominal_peak(float peak)
{
    if (!impl_)
        return;
    impl_->cached_nominal_peak = peak;
    invalidate_prefix_snapshot();
}

bool SparseSynth::prepared() const
{
    return impl_ && impl_->prepared;
}

size_t SparseSynth::max_native_samples() const
{
    return impl_ ? impl_->max_native : 0;
}

size_t SparseSynth::kernel_length() const
{
    return (impl_ && impl_->prepared) ? impl_->stride : 0;
}

uint32_t SparseSynth::interp() const
{
    return impl_ ? impl_->L : 0;
}

uint32_t SparseSynth::decim() const
{
    return impl_ ? impl_->M : 0;
}

void set_sparse_simd_disabled(int disabled)
{
    g_sparse_simd_disabled.store(disabled, std::memory_order_relaxed);
}

bool is_sparse_simd_disabled()
{
    return g_sparse_simd_disabled.load(std::memory_order_relaxed) != 0;
}

} // namespace detail
} } // namespace hrp::tx
} // namespace openuwb
