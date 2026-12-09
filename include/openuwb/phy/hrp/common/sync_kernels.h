/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Experimental RX fast-path helpers: SFD template caching and the
 * SFD-anchored first-SYNC refine radius.  Header-only and GNU-Radio-runtime
 * independent, mirroring uwb_demod_core.h.
 *
 * Every helper is opt-in through openuwb::hrp::rx::DemodConfig.  With the experimental flags
 * disabled the callers keep the legacy algorithms unchanged.
 *
 * Threading: the cache lives in DemodScratch, which is per worker.  Nothing
 * here is shared between workers or allocated per candidate.
 */

#pragma once

#include <openuwb/dsp/sliding_energy.h> // openuwb::dsp::uwb_l2_normalize
#include <openuwb/dsp/simd_kernels_avx512.h> // phase-2 wide kernels
#include <openuwb/support/api.h>              // UWB_API
#include <openuwb/support/hash.h>             // openuwb::support::fnv1a64_*
#include <openuwb/support/kernel_backend.h>   // per-group backend policy
#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/support/simd_config.h>      // UWB_SIMD_HAVE_AVX2

// No <immintrin.h> here: the AVX2 kernels are implemented in
// lib/phy/hrp/common/sync_kernels.cc (Stage B2).

#include <algorithm>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

// The hand-written AVX2 kernels in this file are gated directly by the
// compile-time UWB_SIMD_HAVE_AVX2 switch (no runtime CPUID dispatch and no
// per-function target attributes), so UWB_SIMD=SCALAR really is a scalar
// build for the kernels this file owns.  (UWB_SIMD=AVX512 keeps the AVX2
// reference: the two must coexist in one binary for the paired A/B runs.)

namespace openuwb {
namespace hrp { namespace rx {

using openuwb::dsp::conjugate_dot;

// ---------------------------------------------------------------------------
// Pre-duplicated real-valued SYNC template for AVX2 fast dot product.
// In IEEE 802.15.4z baseband, the pulse-shaped SYNC sequence is purely real.
// Storing [t0, t0, t1, t1, t2, t2, ...] allows direct FMA with interleaved
// complex rx [re0, im0, re1, im1, ...] without unpacking or cross-multiplies.
// ---------------------------------------------------------------------------
struct RealSyncTemplate {
    uint64_t key = 0;
    bool is_real = false;
    size_t length = 0;
    std::vector<float> taps_dup;
    float energy = 0.0f;

    void reset()
    {
        key = 0;
        is_real = false;
        length = 0;
        taps_dup.clear();
        energy = 0.0f;
    }
};

void build_real_sync_template(const std::vector<std::complex<float>>& template_wf,
                              RealSyncTemplate& out);

// FNV-1a over the template's raw float words.  Only a content key is needed,
// so hashing one 32-bit word per real/imag component (2 per complex) is
// sufficient and much cheaper than a byte-wise hash on the hot path.  Letting
// the caller skip a rebuild also avoids the L2 normalize + duplicate copy on
// the sparse path entirely.
inline uint64_t real_sync_template_key(
    const std::vector<std::complex<float>>& template_wf)
{
    static_assert(sizeof(float) == 4, "template key assumes 32-bit float");
    uint64_t h = openuwb::support::kFnv1a64Offset;
    for (const std::complex<float>& v : template_wf) {
        const float parts[2] = { v.real(), v.imag() };
        uint32_t bits[2];
        std::memcpy(bits, parts, sizeof(bits));
        h = (h ^ static_cast<uint64_t>(bits[0])) *
            openuwb::support::kFnv1a64Prime;
        h = (h ^ static_cast<uint64_t>(bits[1])) *
            openuwb::support::kFnv1a64Prime;
    }
    return h;
}

inline void ensure_real_sync_template(
    const std::vector<std::complex<float>>& template_wf,
    RealSyncTemplate& out)
{
    const uint64_t key = real_sync_template_key(template_wf);
    if (key == out.key && out.length == template_wf.size())
        return;
    build_real_sync_template(template_wf, out);
    out.key = key;
}

// Compile-time capability query (no runtime CPUID): true exactly when this
// build carries the AVX2/FMA backend.  Callers keep their existing dispatch
// shape; the compiler folds the branch away.
constexpr bool has_avx2_fma() noexcept { return UWB_SIMD_HAVE_AVX2 != 0; }

UWB_API void real_template_dot_4lag_avx2(const std::complex<float>* rx,
                                        const float* taps_dup,
                                        size_t L,
                                        std::complex<float> out[4]);

UWB_API std::complex<float> real_template_dot_single_avx2(const std::complex<float>* rx,
                                                         const float* taps_dup,
                                                         size_t L);

UWB_API void real_template_dot_4lag(const std::complex<float>* rx,
                                   const float* taps_dup,
                                   size_t L,
                                   std::complex<float> out[4]);

UWB_API std::complex<float> real_template_dot_single(const std::complex<float>* rx,
                                                    const float* taps_dup,
                                                    size_t L);

UWB_API void sfd_real_dot_4lag_avx2(const std::complex<float>* rx,
                                   const float* taps_dup,
                                   size_t sym,
                                   const int8_t* sfd_seq,
                                   size_t sfd_len,
                                   float sfd_scale,
                                   std::complex<float> out[4]);

UWB_API void sfd_real_dot_4lag(const std::complex<float>* rx,
                              const float* taps_dup,
                              size_t sym,
                              const int8_t* sfd_seq,
                              size_t sfd_len,
                              float sfd_scale,
                              std::complex<float> out[4]);

UWB_API std::complex<float> sfd_real_dot_single(const std::complex<float>* rx,
                                               const float* taps_dup,
                                               size_t sym,
                                               const int8_t* sfd_seq,
                                               size_t sfd_len,
                                               float sfd_scale);

UWB_API void vector_accumulate_complex_avx2(std::complex<float>* dst,
                                           const std::complex<float>* src,
                                           size_t count);

UWB_API void vector_sub_complex_avx2(std::complex<float>* dst,
                                    const std::complex<float>* src,
                                    size_t count);

UWB_API void vector_scale_complex_avx2(std::complex<float>* dst,
                                      float scale,
                                      size_t count);

// ---------------------------------------------------------------------------
// Phase-2 backend dispatch.
//
// resolve_backend() consults the diagnostic override first, then the measured
// per-group default policy, then what the build/CPU can actually run.  It is a
// plain out-of-line call (one relaxed atomic load), so it is only used at
// batch boundaries: once per 8-lag dot, once per whole fold, once per whole
// vector op -- never per tap, chip or sample.
// ---------------------------------------------------------------------------
inline bool use_avx512(const openuwb::support::simd::KernelGroup group)
{
#if UWB_SIMD_HAVE_AVX512
    // The wide translation unit only exists in an AVX-512 build, so the call
    // sites below are compiled out otherwise (no dangling link reference).
    return openuwb::support::simd::resolve_backend(group) ==
           openuwb::support::simd::Backend::Avx512;
#else
    (void)group;
    return false;
#endif
}

// Eight consecutive lags in one call.  With the AVX-512 backend this is a
// single wide kernel (-37% per lag, bit-identical); otherwise it is two
// unchanged AVX2 4-lag calls, so the fallback is exactly the legacy math.
UWB_API void real_template_dot_8lag(const std::complex<float>* rx,
                                   const float* taps_dup,
                                   size_t L,
                                   std::complex<float> out[8]);

void vector_accumulate_complex(std::complex<float>* dst,
                               const std::complex<float>* src,
                               size_t count);

void vector_accumulate_complex_dual(std::complex<float>* dst0,
                                    std::complex<float>* dst1,
                                    const std::complex<float>* src,
                                    size_t count);

void vector_add3_complex(std::complex<float>* dst,
                         const std::complex<float>* a,
                         const std::complex<float>* b,
                         size_t count);

void vector_sub_complex(std::complex<float>* dst,
                        const std::complex<float>* src,
                        size_t count);

// dst = a - b (three-operand form).  Used by the SIC transactional
// subtraction, which cannot use the in-place kernel because out may not alias
// the received buffer.  Element-wise, so widening is transparent.
void vector_sub3_complex(std::complex<float>* dst,
                         const std::complex<float>* a,
                         const std::complex<float>* b,
                         size_t count);

// Fused dst = a - b with double-precision energy accumulation:
//   e_a   += sum |a[i]|^2   (read before dst is overwritten)
//   e_dst += sum |dst[i]|^2
// Supports dst == a in place.  `dst[i]` is bit-identical to vector_sub3_complex
// (no FMA reassociation), and NaN/Inf propagate into the energies so a caller
// can detect a non-finite reconstruction with std::isfinite(e_dst).  The
// output references are overwritten on entry.  Used by the SIC transactional
// subtraction so the ROI energies cost no second pass over the buffers.
UWB_API void vector_sub3_energy_complex(std::complex<float>* dst,
                                        const std::complex<float>* a,
                                        const std::complex<float>* b,
                                        size_t count,
                                        double& e_a,
                                        double& e_dst);

UWB_API void fold_sfd_window_avx2(const std::complex<float>* rx_base,
                                 size_t sym, const int8_t* sfd_seq,
                                 size_t sfd_len, size_t fold_len,
                                 std::complex<float>* out);

void fold_sfd_window(const std::complex<float>* rx_base,
                     size_t sym,
                     const int8_t* sfd_seq,
                     size_t sfd_len,
                     size_t fold_len,
                     std::complex<float>* out);

UWB_API void vector_accumulate_scaled_complex_avx2(std::complex<float>* dst,
                                                  const std::complex<float>* src,
                                                  float c, float s, size_t count);

UWB_API void vector_mul_complex_avx2(std::complex<float>* dst,
                                    const std::complex<float>* mul,
                                    size_t count);

void vector_accumulate_scaled_complex(std::complex<float>* dst,
                                      const std::complex<float>* src,
                                      std::complex<float> alpha,
                                      size_t count);

void vector_accumulate_scaled_complex_dual(std::complex<float>* dst0,
                                           std::complex<float>* dst1,
                                           const std::complex<float>* src,
                                           std::complex<float> alpha,
                                           size_t count);

void vector_mul_complex(std::complex<float>* dst,
                        const std::complex<float>* mul,
                        size_t count);

// dst[i] = exp(-j*w*i), i < count, using the same 4-chain / 1024-sample
// re-anchoring as derotate_range_recurrence().  Used by the fused CIR
// estimator, which applies the per-sample phase once outside the SYNC loop.
void build_rotation_ramp(double w, size_t count,
                         std::complex<float>* table);

void vector_scale_complex(std::complex<float>* dst,
                          float scale,
                          size_t count);

// ---------------------------------------------------------------------------
// Cache key for the normalized SFD template.
//
// Covers, in order: template length, every template sample's raw float bit
// pattern, SFD sequence length, and the int8 SFD values.  It deliberately does
// NOT look at DemodScratch work/corr contents or at any pointer identity, so a
// cached template stays valid across jobs and scratch reallocations.
//
// Callers must also require a non-empty cached template before reuse: a key of
// 0 is also the "never built" state.
// ---------------------------------------------------------------------------
uint64_t
sfd_template_key(const std::vector<std::complex<float>>& template_wf,
                 const std::vector<int8_t>& sfd_sequence);

// ---------------------------------------------------------------------------
// Build the normalized SFD waveform: kron(sfd_sequence, template_wf), then
// L2-normalize.  This reproduces the legacy stage_sfd construction exactly,
// including its per-symbol length of openuwb::hrp::kHrpSamplesPerSymbol samples (the legacy
// loop reads template_wf[0..openuwb::hrp::kHrpSamplesPerSymbol), not template_wf.size()).
//
// May allocate (a cache miss only).  On invalid input the output is cleared so
// callers can fail closed; the cache key must only be committed when the
// output is non-empty.
// ---------------------------------------------------------------------------
void
build_sfd_template(const std::vector<std::complex<float>>& template_wf,
                   const std::vector<int8_t>& sfd_sequence,
                   std::vector<std::complex<float>>& out);

// ---------------------------------------------------------------------------
// Half-width of the first seeded SYNC refine.
//
// configured_radius == 0 keeps the legacy max(256, timing_coarse_stride)
// behaviour; a nonzero configured radius is the opt-in narrow search and is
// clamped to at least 1 sample.  Mirrors the legacy integer promotion exactly
// so the fallback radius is unchanged.
// ---------------------------------------------------------------------------
inline int64_t seed_refine_radius(size_t configured_radius, size_t stride)
{
    if (configured_radius != 0)
        return std::max<int64_t>(1, static_cast<int64_t>(configured_radius));
    return std::max<int64_t>(256, static_cast<int64_t>(stride));
}



// SPDX-License-Identifier: GPL-3.0-or-later



struct SparseCirEntry {
    size_t pos = 0;      // sample index in [0, 1016), always even: 2 * j
    int8_t sign = 0;     // +1 or -1
};

// Compact, L1-resident offset tables.  Offsets are FLOAT offsets (twice the
// complex sample index), exactly what the wide kernels index with.  A ternary
// HRP code has at most 127 non-zero chips, so 128 entries are enough for every
// profile; the build clamps instead of overflowing.
inline constexpr size_t kMaxSparseCirOffsets = 128;

struct SparseCirTemplate {
    uint64_t key = 0;
    std::vector<SparseCirEntry> entries;
    // Kept for compatibility with callers that still read the vectors.
    std::vector<size_t> pos_offsets;
    std::vector<size_t> neg_offsets;
    // Hot-path tables: one 64-byte cache line each, no vector indirection.
    alignas(64) uint16_t pos_off[kMaxSparseCirOffsets] = {};
    alignas(64) uint16_t neg_off[kMaxSparseCirOffsets] = {};
    uint16_t pos_count = 0;
    uint16_t neg_count = 0;
    float code_energy = 0.0f;

    void reset()
    {
        key = 0;
        entries.clear();
        pos_offsets.clear();
        neg_offsets.clear();
        pos_count = 0;
        neg_count = 0;
        code_energy = 0.0f;
    }
};

inline uint64_t cir_template_key(const int8_t* code, size_t code_len)
{
    return openuwb::support::fnv1a64_bytes(
        openuwb::support::kFnv1a64Offset, code, code_len);
}

void build_sparse_cir_template(const int8_t* code,
                               size_t code_len,
                               SparseCirTemplate& tmpl);

// Single-lag dot.  The template is fixed for the whole scan, so the sign
// sequence is the SAME on every call and the branch predictor learns it; a
// branchless `sign * x` instead adds two float multiplies per tap and measured
// ~20% slower in the live wide-window coarse scan (18.7k calls x 127 taps).
inline std::complex<float> sparse_ternary_dot_single(
    const std::complex<float>* rx,
    const SparseCirTemplate& tmpl)
{
    std::complex<float> acc(0.0f, 0.0f);
    for (const auto& e : tmpl.entries) {
        const std::complex<float>& s = rx[e.pos];
        if (e.sign > 0)
            acc += s;
        else
            acc -= s;
    }
    return acc;
}

UWB_API void sparse_ternary_dot_8lag_avx2(const std::complex<float>* rx,
                                         const SparseCirTemplate& tmpl,
                                         std::complex<float> out[8]);

UWB_API void sparse_ternary_dot_8lag(
    const std::complex<float>* rx,
    const SparseCirTemplate& tmpl,
    std::complex<float> out[8]);

UWB_API void sparse_ternary_dot_4lag_avx2(const std::complex<float>* rx,
                                         const SparseCirTemplate& tmpl,
                                         std::complex<float> out[4]);

UWB_API void sparse_ternary_dot_16lag_avx2(const std::complex<float>* rx,
                                          const SparseCirTemplate& tmpl,
                                          std::complex<float> out[16]);

UWB_API void sparse_ternary_dot_4lag(const std::complex<float>* rx,
                                    const SparseCirTemplate& tmpl,
                                    std::complex<float> out[4]);

UWB_API void sparse_ternary_dot_16lag(const std::complex<float>* rx,
                                     const SparseCirTemplate& tmpl,
                                     std::complex<float> out[16]);

UWB_API void sparse_ternary_dot_32lag(const std::complex<float>* rx,
                                     const SparseCirTemplate& tmpl,
                                     std::complex<float> out[32]);

inline void ensure_sparse_cir_template(const int8_t* code,
                                       size_t code_len,
                                       SparseCirTemplate& tmpl)
{
    if (tmpl.key != cir_template_key(code, code_len))
        build_sparse_cir_template(code, code_len, tmpl);
}

void build_half_rate_sparse_template(const SparseCirTemplate& full,
                                     SparseCirTemplate& half);

// Rebuild only when the full-template key changed.  stride=2 acquisition runs
// once per candidate, so this removes a hot-path rebuild/allocation.
inline void ensure_half_rate_sparse_template(const SparseCirTemplate& full,
                                             SparseCirTemplate& half)
{
    if (half.key != (full.key ^ 0x9e3779b97f4a7c15ULL) ||
        half.pos_count != full.pos_count || half.neg_count != full.neg_count)
        build_half_rate_sparse_template(full, half);
}

inline void pack_even_complex(const std::complex<float>* src,
                              size_t even_count,
                              std::complex<float>* dst)
{
#if UWB_SIMD_HAVE_AVX512
    if (use_avx512(openuwb::support::simd::KernelGroup::Sync)) {
        openuwb::dsp::avx512::pack_even_complex(src, even_count, dst);
        return;
    }
#endif
    for (size_t i = 0; i < even_count; ++i)
        dst[i] = src[2 * i];
}

// ---------------------------------------------------------------------------
// MF-4: (r * code) * p factorization of the dense pulse-shaped SYNC template.
//
// The dense template is, by construction, the ternary Ipatov code convolved
// with the TX pulse p (see add_sync_symbol / kPulse48):
//     template[k] = sum_c code[c] * p[k - 8*c]
// so correlation with the dense template factors exactly:
//     r * template = (r * code) * p        [associativity]
// The first part is the existing 64-entry sparse add/sub kernel; the second is
// a short real FIR. This recovers the pulse-matched gain of the 1016-tap
// template (the sparse path only samples one point per pulse, losing ~2.7 dB)
// while keeping the sparse kernel's throughput.
//
// Only the first `nt` taps of p can be taken from the template without
// contamination: pulses are 8 samples apart, so template[base + 8] already
// contains the next chip. `nt` is clamped to 8 and to whatever the last code
// offset allows, which keeps every c[m] read inside the caller's L-sample
// contract. The omitted tail carries ~0.3% of the template energy
// (kPulse48: 99.7% in the first 8 taps), i.e. <0.02 dB.
// ---------------------------------------------------------------------------
struct ShapedSparseTemplate {
    static constexpr size_t kMaxPulse = 8;
    SparseCirTemplate code;
    float pulse[kMaxPulse] = {};
    uint8_t nt = 0;
    float energy = 0.0f; // sum |template|^2 (the dense normalizer)
    uint64_t key = 0;
    bool valid = false;

    void reset()
    {
        code.reset();
        nt = 0;
        energy = 0.0f;
        key = 0;
        valid = false;
    }
};

// FNV-1a over the template words, matching the real-template key style.
inline uint64_t shaped_template_key(const std::complex<float>* tmpl, size_t len)
{
    uint64_t h = openuwb::support::kFnv1a64Offset;
    for (size_t k = 0; k < len; ++k) {
        const float parts[2] = { tmpl[k].real(), tmpl[k].imag() };
        uint32_t bits[2];
        std::memcpy(bits, parts, sizeof(bits));
        h = (h ^ static_cast<uint64_t>(bits[0])) *
            openuwb::support::kFnv1a64Prime;
        h = (h ^ static_cast<uint64_t>(bits[1])) *
            openuwb::support::kFnv1a64Prime;
    }
    return h;
}

// Build (or reject) the factorized form. The gate is a reconstruction check:
// a template that is not code*p (e.g. a different pulse or a non-real
// waveform) leaves `valid == false`, and the caller keeps its old path.
bool build_shaped_sparse_template(const std::complex<float>* tmpl,
                                  size_t len,
                                  const SparseCirTemplate& code,
                                  ShapedSparseTemplate& out);

// Cache: rebuild only when the template contents or the code change.
const ShapedSparseTemplate* ensure_shaped_sparse_template(
    const std::complex<float>* tmpl, size_t len,
    const SparseCirTemplate& code, ShapedSparseTemplate& out);

// c[0..7] then the short real FIR. The 8-lag kernel needs rx[0 .. last+7],
// which is exactly inside the L-sample contract (L - last >= nt).
inline std::complex<float> shaped_ternary_dot_single(
    const std::complex<float>* rx,
    const ShapedSparseTemplate& tmpl)
{
    std::complex<float> c[8];
    sparse_ternary_dot_8lag(rx, tmpl.code, c);
    std::complex<float> acc(0.0f, 0.0f);
    for (size_t k = 0; k < tmpl.nt; ++k)
        acc += tmpl.pulse[k] * c[k];
    return acc;
}

// Four CONSECUTIVE lags from ONE 16-lag sparse batch plus four short pulse FIRs.
// This is the batched companion of shaped_ternary_dot_single(): the 16-lag
// kernel is called once and the same sparse sums feed all four outputs, so the
// sparse reduction is not recomputed per lag.
//
// Semantics (the fractional CFO grid relies on this):
//   out[j] == shaped_ternary_dot_single(rx + j, tmpl) for j in [0, 4),
//   identical up to float accumulation order (~1e-6).
//
// Bounds contract, both halves of it:
//   * Template side: ShapedSparseTemplate::kMaxPulse == 8 and
//     build_shaped_sparse_template() never stores nt > kMaxPulse, so the FIR
//     reads at most c[j + k] with j + k <= 3 + 7 = 10 < 16.  The 16-lag output
//     block is therefore always wide enough and no lag is truncated.
//   * Caller side: `rx` must have at least max_code_sample_offset + 16 valid
//     complex samples, because a 16-lag kernel reads lag 15 of every sparse
//     offset.  That is up to 8 samples more than the 4 x single-lag form needs
//     (which reads max_code_sample_offset + 8): callers near the end of the
//     frame must fall back to four shaped_ternary_dot_single() calls instead.
inline void shaped_ternary_dot_4lag(const std::complex<float>* rx,
                                    const ShapedSparseTemplate& tmpl,
                                    std::complex<float> out[4])
{
    static_assert(ShapedSparseTemplate::kMaxPulse + 4 <= 16,
                  "4 lags x pulse FIR must stay inside the 16-lag block");
    std::complex<float> c[16];
    sparse_ternary_dot_16lag(rx, tmpl.code, c);
    const size_t nt = tmpl.nt;
    for (size_t j = 0; j < 4; ++j) {
        std::complex<float> acc(0.0f, 0.0f);
        for (size_t k = 0; k < nt; ++k)
            acc += tmpl.pulse[k] * c[j + k];
        out[j] = acc;
    }
}

// Contiguous lags: one 32-lag sparse batch plus (nt-1) scalar tail lags, then
// the FIR. Calling the kernel once per output lag would recompute the same
// sparse sums 8 times; sharing them across the block is where the speedup is.
template <typename Visit>
inline void shaped_visit_lags(const std::complex<float>* rx, size_t lag_count,
                              const ShapedSparseTemplate& tmpl, Visit& visit)
{
    constexpr size_t kBatch = 32;
    const size_t nt = tmpl.nt;
    std::complex<float> c[kBatch + ShapedSparseTemplate::kMaxPulse];
    size_t lag = 0;
    for (; lag + kBatch <= lag_count; lag += kBatch) {
        sparse_ternary_dot_32lag(rx + lag, tmpl.code, c);
        for (size_t k = 1; k < nt; ++k)
            c[kBatch - 1 + k] = sparse_ternary_dot_single(
                rx + lag + kBatch - 1 + k, tmpl.code);
        for (size_t j = 0; j < kBatch; ++j) {
            std::complex<float> acc(0.0f, 0.0f);
            for (size_t k = 0; k < nt; ++k)
                acc += tmpl.pulse[k] * c[j + k];
            visit(lag + j, acc, true);
        }
    }
    for (; lag < lag_count; ++lag)
        visit(lag, shaped_ternary_dot_single(rx + lag, tmpl), false);
}

// A non-owning view over a single SYNC symbol template. Sparse batches and
// their scalar tails deliberately retain their respective accumulation orders.

void correlate_cir_sparse_raw(const std::complex<float>* corr,
                              const SparseCirTemplate& tmpl,
                              size_t tap_count,
                              std::complex<float>* values);

void correlate_cir_sparse(const std::complex<float>* corr,
                          const SparseCirTemplate& tmpl,
                          size_t tap_count,
                          std::complex<float>* values);

void correlate_cir_sparse(const std::complex<float>* corr,
                          const SparseCirTemplate& tmpl,
                          size_t tap_count,
                          std::vector<std::complex<float>>& values);

} } // namespace hrp::rx
} // namespace openuwb
