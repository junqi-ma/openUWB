// SPDX-License-Identifier: GPL-3.0-or-later
// Private complete-type definition of SparseSynth::Impl for the Stage C1
// sparse_synth split. Not installed; included only by sparse_synth*.cc.
#pragma once

#include <openuwb/phy/hrp/tx/detail/sparse_synth.h>
#include <openuwb/phy/hrp/tx/detail/sparse_kernels.h>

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
namespace hrp { namespace tx {
namespace detail {

extern std::atomic<int> g_sparse_simd_disabled;

inline constexpr size_t kTileSamples = 4096;
inline constexpr size_t kRealWindowPad = 8;  // leading zero floats in each kernel row
inline constexpr size_t kKernelPad = 16;     // kernel length is padded to 16 floats
inline constexpr size_t kPrefixLruSlots = 8;
inline constexpr size_t kSnapshotPool = 40;  // >= LRU slots + max in-flight slots
inline constexpr double kPi = 3.14159265358979323846;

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

// ===========================================================================
// Impl
// ===========================================================================
struct SparseSynth::Impl {
    SparseSynthConfig cfg;
    bool prepared = false;
    size_t max_native = 0;

    // Opt-in per-stage profiling (UWB_TX_SPARSE_PROFILE=1).
    bool profile_enabled = false;
    double ticks_per_us = 0.0;
    SparseSynthProfile prof;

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
    std::vector<PulseEvent> merge_buf; // AutoPeak split fallback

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
    // snapshot can safely outlive SparseSynth / openuwb::hrp::tx::WaveformSynthesizer without
    // dangling `this` in the deleter.
    // -----------------------------------------------------------------
    struct SnapshotPool {
        std::vector<PrefixSnapshot> storage;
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

        PrefixSnapshot* acquire() noexcept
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

        void release(PrefixSnapshot* p) noexcept
        {
            if (!p || p < storage.data() || p >= storage.data() + cap)
                return;
            const size_t i = static_cast<size_t>(p - storage.data());
            free_flags[i].store(1, std::memory_order_release);
        }
    };
    std::shared_ptr<SnapshotPool> pool;

    PrefixSnapshot* pool_acquire() noexcept
    {
        return pool ? pool->acquire() : nullptr;
    }

    std::shared_ptr<const PrefixSnapshot> pool_wrap(PrefixSnapshot* p)
    {
        std::shared_ptr<SnapshotPool> owner = pool;
        return std::shared_ptr<const PrefixSnapshot>(
            p, [owner = std::move(owner)](const PrefixSnapshot* q) {
                if (owner)
                    owner->release(const_cast<PrefixSnapshot*>(q));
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
        std::shared_ptr<const PrefixSnapshot> snap;
        std::vector<float> overlap;              // stride floats
        std::vector<PulseEvent> key_events;    // generation == 0 exact key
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
    const char* validate_events(const PulseEvent* events,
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
    void accumulate_full(const PulseEvent* events,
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
    void run_tiles_range(const PulseEvent* events,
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
    void compute_prefix_overlap(const PulseEvent* events,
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
                                 const PulseEvent* events,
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

    std::shared_ptr<const PrefixSnapshot> lookup_prefix(
        const PulseEvent* events,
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
        const PulseEvent* events,
        size_t count,
        size_t prefix_N,
        uint64_t generation,
        float scale,
        double cfo,
        std::shared_ptr<const PrefixSnapshot> snap,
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
    std::shared_ptr<const PrefixSnapshot> build_prefix(
        const PulseEvent* events,
        size_t count,
        size_t prefix_N,
        uint64_t generation,
        float scale,
        double omega,
        double cfo,
        bool simd)
    {
        PrefixSnapshot* raw = pool_acquire();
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
        std::shared_ptr<const PrefixSnapshot> snap = pool_wrap(raw);
        if (!qa.non_finite)
            store_prefix(events, count, prefix_N, generation, scale, cfo, snap,
                         prefix_overlap);
        if (profile_enabled)
            prof.prefix_refresh_us += ticks_to_us(tick() - t0);
        return snap;
    }

    // Cache an already-quantized prefix region of out_sc16 (AutoPeak path).
    std::shared_ptr<const PrefixSnapshot> snapshot_from_output(
        const PulseEvent* events,
        size_t count,
        size_t prefix_N,
        uint64_t generation,
        float scale,
        double cfo,
        const std::complex<int16_t>* out_sc16,
        size_t prefix_saturated)
    {
        PrefixSnapshot* raw = pool_acquire();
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
        std::shared_ptr<const PrefixSnapshot> snap = pool_wrap(raw);
        store_prefix(events, count, prefix_N, generation, scale, cfo, snap,
                     prefix_overlap);
        if (profile_enabled)
            prof.prefix_refresh_us += ticks_to_us(tick() - t0);
        return snap;
    }

    // Splice a cached prefix into the contiguous SC16 output.
    void join_prefix(const PrefixSnapshot& snap,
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

} // namespace detail
} } // namespace hrp::tx
} // namespace openuwb
