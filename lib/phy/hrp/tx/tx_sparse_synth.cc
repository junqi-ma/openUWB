/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Sparse TX waveform synthesizer (openuwb_dsp).
 *
 * Implements include/openuwb/phy/hrp/tx/tx_sparse_synth.h exactly.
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

#include <openuwb/phy/hrp/tx/tx_sparse_synth.h>

#include <openuwb/dsp/cfo_rotator.h>
#include <openuwb/phy/hrp/tx/sparse_pulse_kernels.h>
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

namespace openuwb {
namespace dsp {

namespace {

std::atomic<int> g_tx_sparse_simd_disabled{ 0 };

constexpr size_t kTileSamples = 4096;
constexpr size_t kRealWindowPad = 8;  // leading zero floats in each kernel row
constexpr size_t kKernelPad = 16;     // kernel length is padded to 16 floats
constexpr size_t kPrefixLruSlots = 8;
constexpr size_t kSnapshotPool = 40;  // >= LRU slots + max in-flight slots
constexpr double kPi = 3.14159265358979323846;

// Cheap opt-in profiling clock.  rdtsc keeps the per-tile instrumentation down
// to a few cycles; the non-x86 fallback simply leaves profiling disabled.
inline uint64_t profile_ticks() noexcept
{
#if defined(__x86_64__) || defined(__i386__)
    return __builtin_ia32_rdtsc();
#else
    return 0;
#endif
}

inline size_t kernel_length_for(size_t T, size_t L, size_t M, size_t P) noexcept
{
    // K_max = floor((T-1 + (M-1) + (P-1)*L) / M) + 1
    const int64_t num = static_cast<int64_t>(T) - 1 +
                        (static_cast<int64_t>(M) - 1) +
                        static_cast<int64_t>(P - 1) * static_cast<int64_t>(L);
    int64_t k = (num < 0) ? 0 : (num / static_cast<int64_t>(M)) + 1;
    if (k < 1)
        k = 1;
    return static_cast<size_t>((k + static_cast<int64_t>(kKernelPad) - 1) /
                               static_cast<int64_t>(kKernelPad)) *
           kKernelPad;
}

// 64-byte aligned float scratch.  std::vector is only 16-byte aligned on
// glibc; the sliding-window kernel wants cache-line aligned tiles.
struct AlignedFloats {
    std::unique_ptr<float, void (*)(void*)> data{ nullptr, &std::free };
    size_t size = 0;

    bool allocate(size_t n)
    {
        void* p = nullptr;
        if (::posix_memalign(&p, 64, n * sizeof(float)) != 0)
            return false;
        data.reset(static_cast<float*>(p));
        size = n;
        return true;
    }
    float* get() const noexcept { return data.get(); }
};

} // namespace

// ===========================================================================
// Impl
// ===========================================================================
struct TxSparseSynth::Impl {
    TxSparseSynthConfig cfg;
    bool prepared = false;
    size_t max_native = 0;

    // Opt-in per-stage profiling (UWB_TX_SPARSE_PROFILE=1).
    bool profile_enabled = false;
    double ticks_per_us = 0.0;
    TxSparseSynthProfile prof;

    inline uint64_t tick() const noexcept
    {
        return profile_enabled ? profile_ticks() : 0;
    }
    inline double ticks_to_us(uint64_t d) const noexcept
    {
        return ticks_per_us > 0.0 ? static_cast<double>(d) / ticks_per_us
                                  : 0.0;
    }

    uint32_t L = 48;
    uint32_t M = 65;
    size_t T = 0;
    size_t max_pulse_taps = 0;

    // Composite kernel table: M rows of `padded_stride` floats with
    // [0..7] = 0, g_r[0..stride) at offset 8, [8+stride..16+stride) = 0.
    std::vector<float> table;
    size_t stride = 0;
    size_t padded_stride = 0;
    size_t table_capacity_pad = 0; // max padded_stride
    uint64_t kernel_gen = 0;
    std::vector<float> pulse_cache; // max_pulse_taps floats
    size_t pulse_cache_len = 0;

    // Hot-path scratch.
    AlignedFloats native_f32; // max_native + table_capacity_pad + 16
    AlignedFloats tile;       // kTileSamples + table_capacity_pad + 16
    std::vector<float> rot_c; // kTileSamples
    std::vector<float> rot_i; // kTileSamples
    std::vector<TxPulseEvent> merge_buf; // AutoPeak split fallback

    SparseRealKernel kernel_view() const noexcept
    {
        SparseRealKernel v;
        v.table = table.data();
        v.padded_stride = padded_stride;
        v.stride = stride;
        v.interp = L;
        v.decim = M;
        return v;
    }

    // -----------------------------------------------------------------
    // Immutable prefix snapshot pool.  Owned by a shared_ptr so an in-flight
    // snapshot can safely outlive TxSparseSynth / openuwb::hrp::tx::WaveformSynthesizer without
    // dangling `this` in the deleter.
    // -----------------------------------------------------------------
    struct SnapshotPool {
        std::vector<TxPrefixSnapshot> storage;
        std::unique_ptr<std::atomic<uint8_t>[]> free_flags;
        size_t cap = 0;

        void init(size_t n)
        {
            cap = n;
            storage.resize(n);
            free_flags.reset(new std::atomic<uint8_t>[n]);
            for (size_t i = 0; i < n; ++i)
                free_flags[i].store(1, std::memory_order_relaxed);
        }

        TxPrefixSnapshot* acquire() noexcept
        {
            for (size_t i = 0; i < cap; ++i) {
                uint8_t expected = 1;
                if (free_flags[i].compare_exchange_strong(
                        expected, 0, std::memory_order_acq_rel)) {
                    return &storage[i];
                }
            }
            return nullptr;
        }

        void release(TxPrefixSnapshot* p) noexcept
        {
            if (!p || p < storage.data() || p >= storage.data() + cap)
                return;
            const size_t i = static_cast<size_t>(p - storage.data());
            free_flags[i].store(1, std::memory_order_release);
        }
    };
    std::shared_ptr<SnapshotPool> pool;

    TxPrefixSnapshot* pool_acquire() noexcept
    {
        return pool ? pool->acquire() : nullptr;
    }

    std::shared_ptr<const TxPrefixSnapshot> pool_wrap(TxPrefixSnapshot* p)
    {
        std::shared_ptr<SnapshotPool> owner = pool;
        return std::shared_ptr<const TxPrefixSnapshot>(
            p, [owner = std::move(owner)](const TxPrefixSnapshot* q) {
                if (owner)
                    owner->release(const_cast<TxPrefixSnapshot*>(q));
            });
    }

    struct PrefixEntry {
        bool valid = false;
        uint64_t generation = 0;
        float scale = 0.0f;
        double cfo = 0.0;
        uint64_t kernel_generation = 0;
        size_t prefix_samples = 0;
        uint64_t last_used = 0;
        std::shared_ptr<const TxPrefixSnapshot> snap;
        std::vector<float> overlap;              // stride floats
        std::vector<TxPulseEvent> key_events;    // generation == 0 exact key
    };
    PrefixEntry prefix_lru[kPrefixLruSlots];
    uint64_t prefix_clock = 0;
    std::vector<float> prefix_overlap; // stride floats scratch

    float cached_nominal_peak = 0.0f;

    bool rebuild_kernel(const float* taps, size_t pulse_len)
    {
        const size_t klen = kernel_length_for(T, L, M, pulse_len);
        const size_t padded = klen + 16;
        if (padded > table_capacity_pad)
            return false;
        if (pulse_cache_len == pulse_len &&
            std::memcmp(pulse_cache.data(), taps, pulse_len * sizeof(float)) ==
                0) {
            if (stride == 0) {
                stride = klen;
                padded_stride = padded;
            }
            return true;
        }

        // g_r[dm] = sum_j p[j] * h(dm*M - r - j*L), accumulated in double.
        const size_t Tt = T;
        for (uint32_t r = 0; r < M; ++r) {
            float* row = table.data() + static_cast<size_t>(r) * padded;
            std::memset(row, 0, padded * sizeof(float));
            float* g = row + kRealWindowPad;
            for (size_t dm = 0; dm < klen; ++dm) {
                double acc = 0.0;
                const int64_t base = static_cast<int64_t>(dm) *
                                         static_cast<int64_t>(M) -
                                     static_cast<int64_t>(r);
                for (size_t j = 0; j < pulse_len; ++j) {
                    const int64_t idx =
                        base - static_cast<int64_t>(j) * static_cast<int64_t>(L);
                    if (idx >= 0 && idx < static_cast<int64_t>(Tt))
                        acc += static_cast<double>(taps[j]) *
                               static_cast<double>(cfg.resampler_taps[
                                   static_cast<size_t>(idx)]);
                }
                g[dm] = static_cast<float>(acc);
            }
        }
        std::copy(taps, taps + pulse_len, pulse_cache.begin());
        pulse_cache_len = pulse_len;
        stride = klen;
        padded_stride = padded;
        ++kernel_gen;
        return true;
    }

    // -----------------------------------------------------------------
    // Event validation
    // -----------------------------------------------------------------
    const char* validate_events(const TxPulseEvent* events,
                                size_t count,
                                size_t packet_samples) const
    {
        uint32_t last = 0;
        for (size_t k = 0; k < count; ++k) {
            const int8_t sgn = events[k].sign;
            if (sgn != 1 && sgn != -1)
                return "tx_sparse_synth: event sign must be +1/-1";
            if (events[k].sample_offset >= packet_samples)
                return "tx_sparse_synth: event offset out of packet";
            if (k && events[k].sample_offset <= last)
                return "tx_sparse_synth: events not strictly increasing";
            last = events[k].sample_offset;
        }
        return nullptr;
    }

    size_t native_length(size_t packet_samples) const noexcept
    {
        const int64_t num = (static_cast<int64_t>(packet_samples) - 1) *
                                static_cast<int64_t>(L) +
                            static_cast<int64_t>(T);
        const int64_t N64 = (num <= 0)
                                ? 0
                                : (num + static_cast<int64_t>(M) - 1) /
                                      static_cast<int64_t>(M);
        return static_cast<size_t>(N64);
    }

    // -----------------------------------------------------------------
    // Full-frame real accumulation into native_f32[0..N) (AutoPeak and the
    // one-time FixedNominal nominal-peak measurement).
    // -----------------------------------------------------------------
    void accumulate_full(const TxPulseEvent* events,
                         size_t count,
                         size_t N,
                         bool simd)
    {
        float* buf = native_f32.get();
        std::fill(buf, buf + N + padded_stride + 16, 0.0f);
        accumulate_real_polyphase_tile(buf, N, 0, kernel_view(), events, count,
                                       simd);
    }

    float scan_peak(size_t n) const
    {
        const float* buf = native_f32.get();
        float p = 0.0f;
        for (size_t i = 0; i < n; ++i) {
            const float a = std::fabs(buf[i]);
            if (a > p)
                p = a;
        }
        return p;
    }

    // Quantize a real range, chunked so the NCO rotation table never exceeds
    // kTileSamples.  `global_index` is the native sample index of src[0].
    void quantize_range(const float* src,
                        size_t n,
                        float scale,
                        double omega,
                        int64_t global_index,
                        int16_t* out_iq,
                        Sc16QuantAccum& qa,
                        bool simd)
    {
        if (omega == 0.0) {
            quantize_real_sc16(src, n, scale, out_iq, qa, simd);
            return;
        }
        quantize_cfo_nco_sc16(src, n, global_index, omega, scale, out_iq, qa,
                              simd);
    }

    // -----------------------------------------------------------------
    // Tiled accumulation + fused quantization over native samples
    // [begin, end).  Output samples are written at out_iq[2*(pos-begin)].
    // `has_seed` injects the prefix overlap at the first tile.
    // -----------------------------------------------------------------
    void run_tiles_range(const TxPulseEvent* events,
                         size_t count,
                         size_t begin,
                         size_t end,
                         const float* seed,
                         bool has_seed,
                         float scale,
                         double omega,
                         int16_t* out_iq,
                         Sc16QuantAccum& qa,
                         bool simd)
    {
        const size_t carry = stride > 0 ? stride - 1 : 0;
        size_t pos = begin;
        size_t first = 0;
        size_t prev_len = 0;
        bool first_tile = true;
        float* buf = tile.get();
        const SparseRealKernel view = kernel_view();

        while (pos < end) {
            const size_t tile_len = std::min(kTileSamples, end - pos);

            if (first_tile && has_seed) {
                std::memcpy(buf, seed, stride * sizeof(float));
                std::memset(buf + stride, 0,
                            (tile_len + padded_stride - stride) *
                                sizeof(float));
            } else if (first_tile) {
                std::memset(buf, 0,
                            (tile_len + padded_stride) * sizeof(float));
            } else {
                if (carry)
                    std::memcpy(buf, buf + prev_len,
                                carry * sizeof(float));
                std::memset(buf + carry, 0,
                            (tile_len + padded_stride - carry) *
                                sizeof(float));
            }

            const uint64_t t_accum = tick();

            if (first_tile) {
                while (first < count) {
                    int64_t q = 0;
                    uint32_t r = 0;
                    event_qr(events[first].sample_offset, L, M, q, r);
                    if (q >= static_cast<int64_t>(pos))
                        break;
                    ++first;
                }
            }

            first += accumulate_real_polyphase_tile(
                buf, tile_len, static_cast<int64_t>(pos), view, events + first,
                count - first, simd);

            const uint64_t t_quant = tick();
            if (omega == 0.0) {
                quantize_real_sc16(buf, tile_len, scale,
                                   out_iq + 2 * (pos - begin), qa, simd);
            } else {
                quantize_cfo_nco_sc16(buf, tile_len, static_cast<int64_t>(pos),
                                      omega, scale, out_iq + 2 * (pos - begin),
                                      qa, simd);
            }
            const uint64_t t_end = tick();
            if (profile_enabled) {
                prof.accumulate_us += ticks_to_us(t_quant - t_accum);
                prof.quantize_us += ticks_to_us(t_end - t_quant);
            }
            prev_len = tile_len;
            pos += tile_len;
            first_tile = false;
        }
    }

    // Response of prefix events that spills into [prefix_N, prefix_N+stride).
    void compute_prefix_overlap(const TxPulseEvent* events,
                                size_t prefix_count,
                                size_t prefix_N,
                                std::vector<float>& out)
    {
        out.assign(padded_stride, 0.0f);
        for (size_t k = 0; k < prefix_count; ++k) {
            int64_t q = 0;
            uint32_t r = 0;
            event_qr(events[k].sample_offset, L, M, q, r);
            if (q + static_cast<int64_t>(stride) <=
                static_cast<int64_t>(prefix_N))
                continue;
            const int64_t off = q - static_cast<int64_t>(prefix_N);
            if (off >= static_cast<int64_t>(stride))
                continue;
            const size_t dm_lo = (off < 0) ? static_cast<size_t>(-off) : 0u;
            if (dm_lo >= stride)
                continue;
            const float* row = table.data() + static_cast<size_t>(r) *
                                   padded_stride + kRealWindowPad;
            const float sign = events[k].sign > 0 ? 1.0f : -1.0f;
            float* dst = out.data() + off;
            for (size_t j = dm_lo; j < stride; ++j)
                dst[j] += sign * row[j];
        }
    }

    // -----------------------------------------------------------------
    // Prefix LRU
    // -----------------------------------------------------------------
    bool prefix_key_events_equal(const PrefixEntry& e,
                                 const TxPulseEvent* events,
                                 size_t count) const
    {
        if (e.key_events.size() != count)
            return false;
        for (size_t i = 0; i < count; ++i) {
            if (e.key_events[i].sample_offset != events[i].sample_offset ||
                e.key_events[i].sign != events[i].sign) {
                return false;
            }
        }
        return true;
    }

    std::shared_ptr<const TxPrefixSnapshot> lookup_prefix(
        const TxPulseEvent* events,
        size_t count,
        size_t prefix_N,
        uint64_t generation,
        float scale,
        double cfo,
        const std::vector<float>** overlap_out)
    {
        for (size_t i = 0; i < kPrefixLruSlots; ++i) {
            PrefixEntry& e = prefix_lru[i];
            if (!e.valid)
                continue;
            if (e.prefix_samples != prefix_N)
                continue;
            if (e.scale != scale || e.cfo != cfo ||
                e.kernel_generation != kernel_gen)
                continue;
            if (generation != 0) {
                if (e.generation != generation)
                    continue;
            } else {
                if (e.generation != 0 ||
                    !prefix_key_events_equal(e, events, count))
                    continue;
            }
            e.last_used = ++prefix_clock;
            *overlap_out = &e.overlap;
            return e.snap;
        }
        return nullptr;
    }

    void store_prefix(
        const TxPulseEvent* events,
        size_t count,
        size_t prefix_N,
        uint64_t generation,
        float scale,
        double cfo,
        std::shared_ptr<const TxPrefixSnapshot> snap,
        const std::vector<float>& overlap)
    {
        size_t slot = 0;
        bool found = false;
        for (size_t i = 0; i < kPrefixLruSlots; ++i) {
            if (!prefix_lru[i].valid) {
                slot = i;
                found = true;
                break;
            }
        }
        if (!found) {
            uint64_t oldest = std::numeric_limits<uint64_t>::max();
            for (size_t i = 0; i < kPrefixLruSlots; ++i) {
                if (prefix_lru[i].last_used < oldest) {
                    oldest = prefix_lru[i].last_used;
                    slot = i;
                }
            }
        }
        PrefixEntry& e = prefix_lru[slot];
        e.valid = true;
        e.generation = generation;
        e.scale = scale;
        e.cfo = cfo;
        e.kernel_generation = kernel_gen;
        e.prefix_samples = prefix_N;
        e.last_used = ++prefix_clock;
        e.snap = std::move(snap);
        e.overlap = overlap;
        if (generation == 0)
            e.key_events.assign(events, events + count);
        else
            e.key_events.clear();
    }

    // Build a fresh immutable prefix snapshot by accumulating/quantizing
    // [0, prefix_N) and computing the overlap tail.
    std::shared_ptr<const TxPrefixSnapshot> build_prefix(
        const TxPulseEvent* events,
        size_t count,
        size_t prefix_N,
        uint64_t generation,
        float scale,
        double omega,
        double cfo,
        bool simd)
    {
        TxPrefixSnapshot* raw = pool_acquire();
        if (!raw) {
            // The pool is shorter than the in-flight bound; treat as a miss
            // without caching instead of corrupting memory.
            return nullptr;
        }
        const uint64_t t0 = tick();
        raw->sc16.resize(prefix_N);
        Sc16QuantAccum qa;
        int16_t* iq = reinterpret_cast<int16_t*>(raw->sc16.data());
        run_tiles_range(events, count, 0, prefix_N, nullptr, false, scale,
                        omega, iq, qa, simd);
        compute_prefix_overlap(events, count, prefix_N, prefix_overlap);
        raw->prefix_samples = prefix_N;
        raw->saturated = qa.saturated;
        raw->peak_abs = qa.peak_abs;
        raw->non_finite = qa.non_finite;
        raw->key_hash = generation;
        std::shared_ptr<const TxPrefixSnapshot> snap = pool_wrap(raw);
        if (!qa.non_finite)
            store_prefix(events, count, prefix_N, generation, scale, cfo, snap,
                         prefix_overlap);
        if (profile_enabled)
            prof.prefix_refresh_us += ticks_to_us(tick() - t0);
        return snap;
    }

    // Cache an already-quantized prefix region of out_sc16 (AutoPeak path).
    std::shared_ptr<const TxPrefixSnapshot> snapshot_from_output(
        const TxPulseEvent* events,
        size_t count,
        size_t prefix_N,
        uint64_t generation,
        float scale,
        double cfo,
        const std::complex<int16_t>* out_sc16,
        size_t prefix_saturated)
    {
        TxPrefixSnapshot* raw = pool_acquire();
        if (!raw)
            return nullptr;
        const uint64_t t0 = tick();
        raw->sc16.assign(out_sc16, out_sc16 + prefix_N);
        compute_prefix_overlap(events, count, prefix_N, prefix_overlap);
        raw->prefix_samples = prefix_N;
        raw->saturated = prefix_saturated;
        raw->non_finite = false;
        raw->key_hash = generation;
        int peak_i = 0;
        for (size_t i = 0; i < prefix_N; ++i) {
            peak_i = std::max(peak_i,
                              std::abs(static_cast<int>(out_sc16[i].real())));
            peak_i = std::max(peak_i,
                              std::abs(static_cast<int>(out_sc16[i].imag())));
        }
        raw->peak_abs = scale > 0.0f ? static_cast<float>(peak_i) / scale
                                     : 0.0f;
        std::shared_ptr<const TxPrefixSnapshot> snap = pool_wrap(raw);
        store_prefix(events, count, prefix_N, generation, scale, cfo, snap,
                     prefix_overlap);
        if (profile_enabled)
            prof.prefix_refresh_us += ticks_to_us(tick() - t0);
        return snap;
    }

    // Splice a cached prefix into the contiguous SC16 output.
    void join_prefix(const TxPrefixSnapshot& snap,
                     size_t prefix_N,
                     std::vector<std::complex<int16_t>>& out)
    {
        const uint64_t t_cp = tick();
        std::memcpy(out.data(), snap.sc16.data(),
                    prefix_N * sizeof(std::complex<int16_t>));
        if (profile_enabled)
            prof.prefix_copy_us += ticks_to_us(tick() - t_cp);
    }
};

// ===========================================================================
// Public interface
// ===========================================================================

TxSparseSynth::TxSparseSynth()
    : impl_(std::make_unique<Impl>())
{
}

TxSparseSynth::~TxSparseSynth() = default;

TxSparseSynth::TxSparseSynth(TxSparseSynth&&) noexcept = default;
TxSparseSynth& TxSparseSynth::operator=(TxSparseSynth&&) noexcept = default;

bool TxSparseSynth::prepare(const TxSparseSynthConfig& cfg,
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
    if (const char* env = std::getenv("UWB_TX_SPARSE_PROFILE")) {
        const std::string v(env);
        s.profile_enabled =
            !(v.empty() || v == "0" || v == "no" || v == "false" ||
              v == "off");
    }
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
    s.prof = TxSparseSynthProfile{};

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

bool TxSparseSynth::supports_pulse(size_t pulse_len) const
{
    if (!impl_ || !impl_->prepared)
        return false;
    return pulse_len >= 2 && pulse_len <= impl_->max_pulse_taps;
}

bool TxSparseSynth::synthesize_sc16(
    const TxPulseEvent* events,
    size_t event_count,
    size_t packet_samples,
    const TxSparseSynthFrameParams& params,
    std::vector<std::complex<int16_t>>& out_sc16,
    TxSparseSynthStats* stats,
    std::string* error)
{
    using Clock = std::chrono::steady_clock;
    const bool want_clock = (stats != nullptr) ||
                            (impl_ && impl_->profile_enabled);
    Clock::time_point t_begin;
    if (want_clock)
        t_begin = Clock::now();

    TxSparseSynthStats st{};
    Impl* const sp = impl_.get();
    const bool prof = sp && sp->profile_enabled;
    if (prof)
        sp->prof = TxSparseSynthProfile{};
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

    if (params.gain_mode == TxGainMode::ExplicitScale &&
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
        (g_tx_sparse_simd_disabled.load(std::memory_order_relaxed) == 0);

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
    if (params.gain_mode == TxGainMode::AutoPeak) {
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
            std::shared_ptr<const TxPrefixSnapshot> snap = s.lookup_prefix(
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

    if (params.gain_mode == TxGainMode::FixedNominal) {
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
        std::shared_ptr<const TxPrefixSnapshot> snap = s.lookup_prefix(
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

bool TxSparseSynth::synthesize_split_sc16(
    const TxPulseEvent* prefix_events,
    size_t prefix_count,
    const TxPulseEvent* dynamic_events,
    size_t dynamic_count,
    size_t packet_samples,
    const TxSparseSynthFrameParams& params,
    TxSparseSynthSplitOutput& out,
    TxSparseSynthStats* stats,
    std::string* error)
{
    using Clock = std::chrono::steady_clock;
    const bool want_clock = (stats != nullptr) ||
                            (impl_ && impl_->profile_enabled);
    Clock::time_point t_begin;
    if (want_clock)
        t_begin = Clock::now();

    TxSparseSynthStats st{};
    Impl* const sp = impl_.get();
    const bool prof = sp && sp->profile_enabled;
    if (prof)
        sp->prof = TxSparseSynthProfile{};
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

    if (params.gain_mode == TxGainMode::ExplicitScale &&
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
        (g_tx_sparse_simd_disabled.load(std::memory_order_relaxed) == 0);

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
    if (params.gain_mode == TxGainMode::AutoPeak ||
        (params.gain_mode == TxGainMode::FixedNominal &&
         !(params.nominal_peak > 0.0f) && !(s.cached_nominal_peak > 0.0f))) {
        std::vector<TxPulseEvent>& merged = s.merge_buf;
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
    if (params.gain_mode == TxGainMode::FixedNominal) {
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
    std::shared_ptr<const TxPrefixSnapshot> prefix_ref;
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
        std::vector<TxPulseEvent>& merged = s.merge_buf;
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

void TxSparseSynth::invalidate_prefix_snapshot()
{
    if (!impl_)
        return;
    for (auto& e : impl_->prefix_lru)
        e = Impl::PrefixEntry{};
    impl_->prefix_clock = 0;
}

void TxSparseSynth::set_nominal_peak(float peak)
{
    if (!impl_)
        return;
    impl_->cached_nominal_peak = peak;
    invalidate_prefix_snapshot();
}

bool TxSparseSynth::prepared() const
{
    return impl_ && impl_->prepared;
}

size_t TxSparseSynth::max_native_samples() const
{
    return impl_ ? impl_->max_native : 0;
}

size_t TxSparseSynth::kernel_length() const
{
    return (impl_ && impl_->prepared) ? impl_->stride : 0;
}

uint32_t TxSparseSynth::interp() const
{
    return impl_ ? impl_->L : 0;
}

uint32_t TxSparseSynth::decim() const
{
    return impl_ ? impl_->M : 0;
}

void set_tx_sparse_simd_disabled(int disabled)
{
    g_tx_sparse_simd_disabled.store(disabled, std::memory_order_relaxed);
}

bool is_tx_sparse_simd_disabled()
{
    return g_tx_sparse_simd_disabled.load(std::memory_order_relaxed) != 0;
}

} // namespace dsp
} // namespace openuwb
