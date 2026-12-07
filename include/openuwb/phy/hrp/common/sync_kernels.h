/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Experimental RX fast-path helpers: SFD template caching and the
 * SFD-anchored first-SYNC refine radius.  Header-only and GNU-Radio-runtime
 * independent, mirroring uwb_demod_core.h.
 *
 * Every helper is opt-in through openuwb::hrp::rx::HrpDemodConfig.  With the experimental flags
 * disabled the callers keep the legacy algorithms unchanged.
 *
 * Threading: the cache lives in DemodScratch, which is per worker.  Nothing
 * here is shared between workers or allocated per candidate.
 */

#pragma once

#include <openuwb/dsp/sliding_energy.h> // openuwb::dsp::uwb_l2_normalize
#include <openuwb/dsp/simd_kernels_avx512.h> // phase-2 wide kernels
#include <openuwb/support/api.h>              // UWB_API
#include <openuwb/support/kernel_backend.h>   // per-group backend policy
#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/support/simd_config.h>      // UWB_SIMD_HAVE_AVX2

#include <volk/volk.h>
#if defined(__x86_64__) || defined(_M_X64)
#include <immintrin.h>
#endif

#include <algorithm>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

// The hand-written AVX2 kernels in this file are gated by the compile-time
// backend, so UWB_SIMD=SCALAR really is a scalar build for the kernels this
// file owns.  (UWB_SIMD=AVX512 keeps the AVX2 reference: the two must coexist
// in one binary for the paired A/B runs.)
#if (defined(__x86_64__) || defined(_M_X64)) && \
    (defined(__GNUC__) || defined(__clang__)) && UWB_SIMD_HAVE_AVX2
#define UWB_RXOPT_HAVE_AVX2 1
#else
#define UWB_RXOPT_HAVE_AVX2 0
#endif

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
    uint64_t h = 14695981039346656037ULL;
    for (const std::complex<float>& v : template_wf) {
        const float parts[2] = { v.real(), v.imag() };
        uint32_t bits[2];
        std::memcpy(bits, parts, sizeof(bits));
        h = (h ^ static_cast<uint64_t>(bits[0])) * 1099511628211ULL;
        h = (h ^ static_cast<uint64_t>(bits[1])) * 1099511628211ULL;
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

#if UWB_RXOPT_HAVE_AVX2
inline bool has_avx2_fma()
{
    static const bool s_has =
        __builtin_cpu_supports("avx2") && __builtin_cpu_supports("fma");
    return s_has;
}

__attribute__((target("avx2,fma")))
inline void real_template_dot_4lag_avx2(const std::complex<float>* rx,
                                        const float* taps_dup,
                                        size_t L,
                                        std::complex<float> out[4])
{
    if (L == 0 || L > 65536) {
        out[0] = out[1] = out[2] = out[3] = std::complex<float>(0.f, 0.f);
        return;
    }
    const float* rx0 = reinterpret_cast<const float*>(rx);
    const float* rx1 = reinterpret_cast<const float*>(rx + 1);
    const float* rx2 = reinterpret_cast<const float*>(rx + 2);
    const float* rx3 = reinterpret_cast<const float*>(rx + 3);
    __m256 a0 = _mm256_setzero_ps();
    __m256 a1 = _mm256_setzero_ps();
    __m256 a2 = _mm256_setzero_ps();
    __m256 a3 = _mm256_setzero_ps();

    size_t k = 0;
    const size_t limit = L & ~size_t(3);
    for (; k < limit; k += 4) {
        __m256 t0 = _mm256_loadu_ps(taps_dup + 2 * k);
        __m256 r0 = _mm256_loadu_ps(rx0 + 2 * k);
        __m256 r1 = _mm256_loadu_ps(rx1 + 2 * k);
        __m256 r2 = _mm256_loadu_ps(rx2 + 2 * k);
        __m256 r3 = _mm256_loadu_ps(rx3 + 2 * k);

        a0 = _mm256_fmadd_ps(r0, t0, a0);
        a1 = _mm256_fmadd_ps(r1, t0, a1);
        a2 = _mm256_fmadd_ps(r2, t0, a2);
        a3 = _mm256_fmadd_ps(r3, t0, a3);
    }

    alignas(32) float tmp0[8], tmp1[8], tmp2[8], tmp3[8];
    _mm256_storeu_ps(tmp0, a0);
    _mm256_storeu_ps(tmp1, a1);
    _mm256_storeu_ps(tmp2, a2);
    _mm256_storeu_ps(tmp3, a3);

    float s0_re = tmp0[0] + tmp0[2] + tmp0[4] + tmp0[6];
    float s0_im = tmp0[1] + tmp0[3] + tmp0[5] + tmp0[7];
    float s1_re = tmp1[0] + tmp1[2] + tmp1[4] + tmp1[6];
    float s1_im = tmp1[1] + tmp1[3] + tmp1[5] + tmp1[7];
    float s2_re = tmp2[0] + tmp2[2] + tmp2[4] + tmp2[6];
    float s2_im = tmp2[1] + tmp2[3] + tmp2[5] + tmp2[7];
    float s3_re = tmp3[0] + tmp3[2] + tmp3[4] + tmp3[6];
    float s3_im = tmp3[1] + tmp3[3] + tmp3[5] + tmp3[7];

    for (; k < L; ++k) {
        float t = taps_dup[2 * k];
        s0_re += rx0[2 * k] * t; s0_im += rx0[2 * k + 1] * t;
        s1_re += rx1[2 * k] * t; s1_im += rx1[2 * k + 1] * t;
        s2_re += rx2[2 * k] * t; s2_im += rx2[2 * k + 1] * t;
        s3_re += rx3[2 * k] * t; s3_im += rx3[2 * k + 1] * t;
    }
    out[0] = std::complex<float>(s0_re, s0_im);
    out[1] = std::complex<float>(s1_re, s1_im);
    out[2] = std::complex<float>(s2_re, s2_im);
    out[3] = std::complex<float>(s3_re, s3_im);
}

__attribute__((target("avx2,fma")))
inline std::complex<float> real_template_dot_single_avx2(const std::complex<float>* rx,
                                                         const float* taps_dup,
                                                         size_t L)
{
    if (L == 0 || L > 65536)
        return std::complex<float>(0.f, 0.f);
    const float* rx0 = reinterpret_cast<const float*>(rx);
    __m256 a0 = _mm256_setzero_ps();
    size_t k = 0;
    const size_t limit = L & ~size_t(3);
    for (; k < limit; k += 4) {
        __m256 t0 = _mm256_loadu_ps(taps_dup + 2 * k);
        __m256 r0 = _mm256_loadu_ps(rx0 + 2 * k);
        a0 = _mm256_fmadd_ps(r0, t0, a0);
    }
    alignas(32) float tmp0[8];
    _mm256_storeu_ps(tmp0, a0);
    float s0_re = tmp0[0] + tmp0[2] + tmp0[4] + tmp0[6];
    float s0_im = tmp0[1] + tmp0[3] + tmp0[5] + tmp0[7];
    for (; k < L; ++k) {
        float t = taps_dup[2 * k];
        s0_re += rx0[2 * k] * t;
        s0_im += rx0[2 * k + 1] * t;
    }
    return std::complex<float>(s0_re, s0_im);
}
#endif

inline void real_template_dot_4lag(const std::complex<float>* rx,
                                   const float* taps_dup,
                                   size_t L,
                                   std::complex<float> out[4])
{
#if UWB_RXOPT_HAVE_AVX2
    if (has_avx2_fma()) {
        real_template_dot_4lag_avx2(rx, taps_dup, L, out);
        return;
    }
#endif
    out[0] = out[1] = out[2] = out[3] = std::complex<float>(0.f, 0.f);
    // Same length contract as the AVX2 kernel: an out-of-range L is a caller
    // bug, and the reference must not read past the buffer to report it.
    if (L == 0 || L > 65536)
        return;
    const float* r = reinterpret_cast<const float*>(rx);
    float r0 = 0.f, i0 = 0.f, r1 = 0.f, i1 = 0.f;
    float r2 = 0.f, i2 = 0.f, r3 = 0.f, i3 = 0.f;
    for (size_t k = 0; k < L; ++k) {
        const float t = taps_dup[2 * k];
        const float* rk = r + 2 * k;
        r0 += rk[0] * t; i0 += rk[1] * t;
        r1 += rk[2] * t; i1 += rk[3] * t;
        r2 += rk[4] * t; i2 += rk[5] * t;
        r3 += rk[6] * t; i3 += rk[7] * t;
    }
    out[0] = std::complex<float>(r0, i0);
    out[1] = std::complex<float>(r1, i1);
    out[2] = std::complex<float>(r2, i2);
    out[3] = std::complex<float>(r3, i3);
}

inline std::complex<float> real_template_dot_single(const std::complex<float>* rx,
                                                    const float* taps_dup,
                                                    size_t L)
{
#if UWB_RXOPT_HAVE_AVX2
    if (has_avx2_fma()) {
        return real_template_dot_single_avx2(rx, taps_dup, L);
    }
#endif
    if (L == 0 || L > 65536)
        return std::complex<float>(0.f, 0.f);
    const float* r = reinterpret_cast<const float*>(rx);
    float re = 0.f, im = 0.f;
    for (size_t k = 0; k < L; ++k) {
        const float t = taps_dup[2 * k];
        re += r[2 * k] * t;
        im += r[2 * k + 1] * t;
    }
    return std::complex<float>(re, im);
}

#if UWB_RXOPT_HAVE_AVX2
__attribute__((target("avx2,fma")))
inline void sfd_real_dot_4lag_avx2(const std::complex<float>* rx,
                                   const float* taps_dup,
                                   size_t sym,
                                   const int8_t* sfd_seq,
                                   size_t sfd_len,
                                   float sfd_scale,
                                   std::complex<float> out[4])
{
    out[0] = out[1] = out[2] = out[3] = std::complex<float>(0.0f, 0.0f);
    if (!rx || !taps_dup || !sfd_seq || sym == 0 || sfd_len == 0)
        return;

    for (size_t i = 0; i < sfd_len; ++i) {
        const int8_t s = sfd_seq[i];
        if (s == 0)
            continue;
        std::complex<float> sym_dots[4];
        real_template_dot_4lag_avx2(rx + i * sym, taps_dup, sym, sym_dots);
        if (s > 0) {
            out[0] += sym_dots[0];
            out[1] += sym_dots[1];
            out[2] += sym_dots[2];
            out[3] += sym_dots[3];
        } else {
            out[0] -= sym_dots[0];
            out[1] -= sym_dots[1];
            out[2] -= sym_dots[2];
            out[3] -= sym_dots[3];
        }
    }
    out[0] *= sfd_scale;
    out[1] *= sfd_scale;
    out[2] *= sfd_scale;
    out[3] *= sfd_scale;
}
#endif

inline void sfd_real_dot_4lag(const std::complex<float>* rx,
                              const float* taps_dup,
                              size_t sym,
                              const int8_t* sfd_seq,
                              size_t sfd_len,
                              float sfd_scale,
                              std::complex<float> out[4])
{
#if UWB_RXOPT_HAVE_AVX2
    if (has_avx2_fma()) {
        sfd_real_dot_4lag_avx2(rx, taps_dup, sym, sfd_seq, sfd_len, sfd_scale, out);
        return;
    }
#endif
    out[0] = out[1] = out[2] = out[3] = std::complex<float>(0.0f, 0.0f);
    if (!rx || !taps_dup || !sfd_seq || sym == 0 || sfd_len == 0)
        return;

    for (size_t i = 0; i < sfd_len; ++i) {
        const int8_t s = sfd_seq[i];
        if (s == 0)
            continue;
        std::complex<float> sym_dots[4];
        real_template_dot_4lag(rx + i * sym, taps_dup, sym, sym_dots);
        if (s > 0) {
            out[0] += sym_dots[0];
            out[1] += sym_dots[1];
            out[2] += sym_dots[2];
            out[3] += sym_dots[3];
        } else {
            out[0] -= sym_dots[0];
            out[1] -= sym_dots[1];
            out[2] -= sym_dots[2];
            out[3] -= sym_dots[3];
        }
    }
    out[0] *= sfd_scale;
    out[1] *= sfd_scale;
    out[2] *= sfd_scale;
    out[3] *= sfd_scale;
}

inline std::complex<float> sfd_real_dot_single(const std::complex<float>* rx,
                                               const float* taps_dup,
                                               size_t sym,
                                               const int8_t* sfd_seq,
                                               size_t sfd_len,
                                               float sfd_scale)
{
    std::complex<float> acc(0.0f, 0.0f);
    if (!rx || !taps_dup || !sfd_seq || sym == 0 || sfd_len == 0)
        return acc;

    for (size_t i = 0; i < sfd_len; ++i) {
        const int8_t s = sfd_seq[i];
        if (s == 0)
            continue;
        const std::complex<float> sym_dot =
            real_template_dot_single(rx + i * sym, taps_dup, sym);
        acc += (s > 0 ? sym_dot : -sym_dot);
    }
    return acc * sfd_scale;
}

#if UWB_RXOPT_HAVE_AVX2
__attribute__((target("avx2")))
inline void vector_accumulate_complex_avx2(std::complex<float>* dst,
                                           const std::complex<float>* src,
                                           size_t count)
{
    float* d = reinterpret_cast<float*>(dst);
    const float* s = reinterpret_cast<const float*>(src);
    const size_t num_floats = 2 * count;
    size_t i = 0;
    const size_t limit = num_floats & ~size_t(7);
    for (; i < limit; i += 8) {
        __m256 vd = _mm256_loadu_ps(d + i);
        __m256 vs = _mm256_loadu_ps(s + i);
        _mm256_storeu_ps(d + i, _mm256_add_ps(vd, vs));
    }
    for (; i < num_floats; ++i) {
        d[i] += s[i];
    }
}

__attribute__((target("avx2")))
inline void vector_sub_complex_avx2(std::complex<float>* dst,
                                    const std::complex<float>* src,
                                    size_t count)
{
    float* d = reinterpret_cast<float*>(dst);
    const float* s = reinterpret_cast<const float*>(src);
    const size_t num_floats = 2 * count;
    size_t i = 0;
    const size_t limit = num_floats & ~size_t(7);
    for (; i < limit; i += 8) {
        __m256 vd = _mm256_loadu_ps(d + i);
        __m256 vs = _mm256_loadu_ps(s + i);
        _mm256_storeu_ps(d + i, _mm256_sub_ps(vd, vs));
    }
    for (; i < num_floats; ++i) {
        d[i] -= s[i];
    }
}

__attribute__((target("avx2")))
inline void vector_scale_complex_avx2(std::complex<float>* dst,
                                      float scale,
                                      size_t count)
{
    float* d = reinterpret_cast<float*>(dst);
    const size_t num_floats = 2 * count;
    size_t i = 0;
    const size_t limit = num_floats & ~size_t(7);
    __m256 vs = _mm256_set1_ps(scale);
    for (; i < limit; i += 8) {
        __m256 vd = _mm256_loadu_ps(d + i);
        _mm256_storeu_ps(d + i, _mm256_mul_ps(vd, vs));
    }
    for (; i < num_floats; ++i) {
        d[i] *= scale;
    }
}
#endif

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
inline void real_template_dot_8lag(const std::complex<float>* rx,
                                   const float* taps_dup,
                                   size_t L,
                                   std::complex<float> out[8])
{
#if UWB_SIMD_HAVE_AVX512
    if (use_avx512(openuwb::support::simd::KernelGroup::Sync)) {
        openuwb::dsp::avx512::real_template_dot_8lag(rx, taps_dup, L,
                                                            out);
        return;
    }
#endif
    real_template_dot_4lag(rx, taps_dup, L, out);
    real_template_dot_4lag(rx + 4, taps_dup, L, out + 4);
}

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

#if UWB_RXOPT_HAVE_AVX2
__attribute__((target("avx2")))
inline void fold_sfd_window_avx2(const std::complex<float>* rx_base,
                                 size_t sym, const int8_t* sfd_seq,
                                 size_t sfd_len, size_t fold_len,
                                 std::complex<float>* out)
{
    // Single pass: load every non-zero SFD symbol for the current chunk, add
    // them into one register pair in symbol order, store once.  The per-element
    // association is the legacy one, hence bit-identical output.
    size_t idx[8];
    int8_t sg[8];
    bool have_out = false;
    for (size_t chunk = 0; chunk < sfd_len; chunk += 8) {
        const size_t chunk_end = std::min(chunk + 8, sfd_len);
        size_t cnt = 0;
        for (size_t i = chunk; i < chunk_end; ++i) {
            if (sfd_seq[i] == 0)
                continue;
            idx[cnt] = i;
            sg[cnt] = sfd_seq[i];
            ++cnt;
        }
        if (cnt == 0)
            continue;
        const bool first_chunk = !have_out;
        size_t k = 0;
        const size_t limit = fold_len & ~size_t(3);
        for (; k < limit; k += 4) {
            size_t j = 0;
            __m256 acc;
            if (first_chunk) {
                const __m256 v = _mm256_loadu_ps(reinterpret_cast<const float*>(
                    rx_base + idx[0] * sym + k));
                acc = (sg[0] == 1) ? v : _mm256_sub_ps(_mm256_setzero_ps(), v);
                j = 1;
            } else {
                acc = _mm256_loadu_ps(reinterpret_cast<const float*>(out + k));
            }
            for (; j < cnt; ++j) {
                const __m256 v = _mm256_loadu_ps(reinterpret_cast<const float*>(
                    rx_base + idx[j] * sym + k));
                acc = (sg[j] == 1) ? _mm256_add_ps(acc, v)
                                   : _mm256_sub_ps(acc, v);
            }
            _mm256_storeu_ps(reinterpret_cast<float*>(out + k), acc);
        }
        for (; k < fold_len; ++k) {
            size_t j = 0;
            std::complex<float> acc;
            if (first_chunk) {
                const std::complex<float> v = rx_base[idx[0] * sym + k];
                acc = (sg[0] == 1) ? v : std::complex<float>(0.f, 0.f) - v;
                j = 1;
            } else {
                acc = out[k];
            }
            for (; j < cnt; ++j) {
                const std::complex<float> v = rx_base[idx[j] * sym + k];
                acc = (sg[j] == 1) ? acc + v : acc - v;
            }
            out[k] = acc;
        }
        have_out = true;
    }
    if (!have_out)
        std::fill(out, out + fold_len, std::complex<float>(0.0f, 0.0f));
}
#endif

void fold_sfd_window(const std::complex<float>* rx_base,
                     size_t sym,
                     const int8_t* sfd_seq,
                     size_t sfd_len,
                     size_t fold_len,
                     std::complex<float>* out);

#if UWB_RXOPT_HAVE_AVX2
__attribute__((target("avx2")))
inline void vector_accumulate_scaled_complex_avx2(std::complex<float>* dst,
                                                  const std::complex<float>* src,
                                                  float c, float s, size_t count)
{
    const __m256 vc = _mm256_set1_ps(c);
    const __m256 vs = _mm256_set1_ps(s);
    size_t j = 0;
    const size_t limit8 = count & ~size_t(7);
    for (; j < limit8; j += 8) {
        const __m256 v0 =
            _mm256_loadu_ps(reinterpret_cast<const float*>(src + j));
        const __m256 v1 =
            _mm256_loadu_ps(reinterpret_cast<const float*>(src + j + 4));
        const __m256 sw0 = _mm256_permute_ps(v0, 0xB1);
        const __m256 sw1 = _mm256_permute_ps(v1, 0xB1);
        const __m256 rot0 = _mm256_addsub_ps(_mm256_mul_ps(v0, vc),
                                             _mm256_mul_ps(sw0, vs));
        const __m256 rot1 = _mm256_addsub_ps(_mm256_mul_ps(v1, vc),
                                             _mm256_mul_ps(sw1, vs));
        const __m256 d0 =
            _mm256_loadu_ps(reinterpret_cast<const float*>(dst + j));
        const __m256 d1 =
            _mm256_loadu_ps(reinterpret_cast<const float*>(dst + j + 4));
        _mm256_storeu_ps(reinterpret_cast<float*>(dst + j),
                         _mm256_add_ps(d0, rot0));
        _mm256_storeu_ps(reinterpret_cast<float*>(dst + j + 4),
                         _mm256_add_ps(d1, rot1));
    }
    for (; j + 4 <= count; j += 4) {
        const __m256 v =
            _mm256_loadu_ps(reinterpret_cast<const float*>(src + j));
        const __m256 sw = _mm256_permute_ps(v, 0xB1);
        const __m256 rot = _mm256_addsub_ps(_mm256_mul_ps(v, vc),
                                            _mm256_mul_ps(sw, vs));
        const __m256 d =
            _mm256_loadu_ps(reinterpret_cast<const float*>(dst + j));
        _mm256_storeu_ps(reinterpret_cast<float*>(dst + j),
                         _mm256_add_ps(d, rot));
    }
    for (; j < count; ++j) {
        const auto v = src[j];
        dst[j] += std::complex<float>(c * v.real() - s * v.imag(),
                                      s * v.real() + c * v.imag());
    }
}

__attribute__((target("avx2")))
inline void vector_mul_complex_avx2(std::complex<float>* dst,
                                    const std::complex<float>* mul,
                                    size_t count)
{
    size_t j = 0;
    const size_t limit8 = count & ~size_t(7);
    for (; j < limit8; j += 8) {
        const __m256 v0 =
            _mm256_loadu_ps(reinterpret_cast<const float*>(dst + j));
        const __m256 v1 =
            _mm256_loadu_ps(reinterpret_cast<const float*>(dst + j + 4));
        const __m256 b0 =
            _mm256_loadu_ps(reinterpret_cast<const float*>(mul + j));
        const __m256 b1 =
            _mm256_loadu_ps(reinterpret_cast<const float*>(mul + j + 4));
        const __m256 br0 = _mm256_moveldup_ps(b0);
        const __m256 bi0 = _mm256_movehdup_ps(b0);
        const __m256 br1 = _mm256_moveldup_ps(b1);
        const __m256 bi1 = _mm256_movehdup_ps(b1);
        const __m256 prod0 = _mm256_addsub_ps(
            _mm256_mul_ps(v0, br0),
            _mm256_mul_ps(_mm256_permute_ps(v0, 0xB1), bi0));
        const __m256 prod1 = _mm256_addsub_ps(
            _mm256_mul_ps(v1, br1),
            _mm256_mul_ps(_mm256_permute_ps(v1, 0xB1), bi1));
        _mm256_storeu_ps(reinterpret_cast<float*>(dst + j), prod0);
        _mm256_storeu_ps(reinterpret_cast<float*>(dst + j + 4), prod1);
    }
    for (; j + 4 <= count; j += 4) {
        const __m256 v =
            _mm256_loadu_ps(reinterpret_cast<const float*>(dst + j));
        const __m256 b =
            _mm256_loadu_ps(reinterpret_cast<const float*>(mul + j));
        const __m256 br = _mm256_moveldup_ps(b);
        const __m256 bi = _mm256_movehdup_ps(b);
        const __m256 prod = _mm256_addsub_ps(
            _mm256_mul_ps(v, br), _mm256_mul_ps(_mm256_permute_ps(v, 0xB1), bi));
        _mm256_storeu_ps(reinterpret_cast<float*>(dst + j), prod);
    }
    for (; j < count; ++j)
        dst[j] *= mul[j];
}
#endif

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

namespace detail {

// FNV-1a (64-bit).  Multi-byte values are fed little-endian so the key is
// reproducible across hosts and does not depend on struct padding.
inline constexpr uint64_t kFnvOffsetBasis = 14695981039346656037ULL;
inline constexpr uint64_t kFnvPrime = 1099511628211ULL;

inline uint64_t fnv1a_bytes(uint64_t h, const void* data, size_t count)
{
    const uint8_t* p = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < count; ++i) {
        h ^= static_cast<uint64_t>(p[i]);
        h *= kFnvPrime;
    }
    return h;
}

inline uint64_t fnv1a_u32(uint64_t h, uint32_t v)
{
    uint8_t buf[4];
    for (size_t i = 0; i < sizeof(buf); ++i)
        buf[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xffu);
    return fnv1a_bytes(h, buf, sizeof(buf));
}

inline uint64_t fnv1a_u64(uint64_t h, uint64_t v)
{
    uint8_t buf[8];
    for (size_t i = 0; i < sizeof(buf); ++i)
        buf[i] = static_cast<uint8_t>((v >> (8 * i)) & 0xffu);
    return fnv1a_bytes(h, buf, sizeof(buf));
}

} // namespace detail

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
    uint64_t h = 14695981039346656037ULL;
    for (size_t i = 0; i < code_len; ++i) {
        h ^= static_cast<uint8_t>(code[i]);
        h *= 1099511628211ULL;
    }
    return h;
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

#if UWB_RXOPT_HAVE_AVX2
__attribute__((target("avx2,fma")))
inline void sparse_ternary_dot_8lag_avx2(const std::complex<float>* rx,
                                         const SparseCirTemplate& tmpl,
                                         std::complex<float> out[8])
{
    const float* rx_f = reinterpret_cast<const float*>(rx);
    __m256 p0 = _mm256_setzero_ps();
    __m256 p1 = _mm256_setzero_ps();
    for (size_t i = 0; i < tmpl.pos_count; ++i) {
        const size_t off = tmpl.pos_off[i];
        p0 = _mm256_add_ps(p0, _mm256_loadu_ps(rx_f + off));
        p1 = _mm256_add_ps(p1, _mm256_loadu_ps(rx_f + off + 8));
    }
    __m256 n0 = _mm256_setzero_ps();
    __m256 n1 = _mm256_setzero_ps();
    for (size_t i = 0; i < tmpl.neg_count; ++i) {
        const size_t off = tmpl.neg_off[i];
        n0 = _mm256_add_ps(n0, _mm256_loadu_ps(rx_f + off));
        n1 = _mm256_add_ps(n1, _mm256_loadu_ps(rx_f + off + 8));
    }
    _mm256_storeu_ps(reinterpret_cast<float*>(out), _mm256_sub_ps(p0, n0));
    _mm256_storeu_ps(reinterpret_cast<float*>(out + 4), _mm256_sub_ps(p1, n1));
}
#endif

inline void sparse_ternary_dot_8lag(
    const std::complex<float>* rx,
    const SparseCirTemplate& tmpl,
    std::complex<float> out[8])
{
#if UWB_RXOPT_HAVE_AVX2
    if (has_avx2_fma()) {
        sparse_ternary_dot_8lag_avx2(rx, tmpl, out);
        return;
    }
#endif
    for (int m = 0; m < 8; ++m)
        out[m] = std::complex<float>(0.0f, 0.0f);
    for (const auto& e : tmpl.entries) {
        const size_t p = e.pos;
        if (e.sign > 0) {
            for (int m = 0; m < 8; ++m)
                out[m] += rx[p + m];
        } else {
            for (int m = 0; m < 8; ++m)
                out[m] -= rx[p + m];
        }
    }
}

#if UWB_RXOPT_HAVE_AVX2
__attribute__((target("avx2,fma")))
inline void sparse_ternary_dot_4lag_avx2(const std::complex<float>* rx,
                                         const SparseCirTemplate& tmpl,
                                         std::complex<float> out[4])
{
    const float* rx_f = reinterpret_cast<const float*>(rx);
    __m256 p = _mm256_setzero_ps();
    for (size_t i = 0; i < tmpl.pos_count; ++i)
        p = _mm256_add_ps(p, _mm256_loadu_ps(rx_f + tmpl.pos_off[i]));
    __m256 n = _mm256_setzero_ps();
    for (size_t i = 0; i < tmpl.neg_count; ++i)
        n = _mm256_add_ps(n, _mm256_loadu_ps(rx_f + tmpl.neg_off[i]));
    _mm256_storeu_ps(reinterpret_cast<float*>(out), _mm256_sub_ps(p, n));
}

__attribute__((target("avx2,fma")))
inline void sparse_ternary_dot_16lag_avx2(const std::complex<float>* rx,
                                          const SparseCirTemplate& tmpl,
                                          std::complex<float> out[16])
{
    const float* rx_f = reinterpret_cast<const float*>(rx);
    __m256 p0 = _mm256_setzero_ps();
    __m256 p1 = _mm256_setzero_ps();
    __m256 p2 = _mm256_setzero_ps();
    __m256 p3 = _mm256_setzero_ps();
    for (size_t i = 0; i < tmpl.pos_count; ++i) {
        const size_t off = tmpl.pos_off[i];
        p0 = _mm256_add_ps(p0, _mm256_loadu_ps(rx_f + off));
        p1 = _mm256_add_ps(p1, _mm256_loadu_ps(rx_f + off + 8));
        p2 = _mm256_add_ps(p2, _mm256_loadu_ps(rx_f + off + 16));
        p3 = _mm256_add_ps(p3, _mm256_loadu_ps(rx_f + off + 24));
    }
    __m256 n0 = _mm256_setzero_ps();
    __m256 n1 = _mm256_setzero_ps();
    __m256 n2 = _mm256_setzero_ps();
    __m256 n3 = _mm256_setzero_ps();
    for (size_t i = 0; i < tmpl.neg_count; ++i) {
        const size_t off = tmpl.neg_off[i];
        n0 = _mm256_add_ps(n0, _mm256_loadu_ps(rx_f + off));
        n1 = _mm256_add_ps(n1, _mm256_loadu_ps(rx_f + off + 8));
        n2 = _mm256_add_ps(n2, _mm256_loadu_ps(rx_f + off + 16));
        n3 = _mm256_add_ps(n3, _mm256_loadu_ps(rx_f + off + 24));
    }
    float* o = reinterpret_cast<float*>(out);
    _mm256_storeu_ps(o + 0, _mm256_sub_ps(p0, n0));
    _mm256_storeu_ps(o + 8, _mm256_sub_ps(p1, n1));
    _mm256_storeu_ps(o + 16, _mm256_sub_ps(p2, n2));
    _mm256_storeu_ps(o + 24, _mm256_sub_ps(p3, n3));
}
#endif

inline void sparse_ternary_dot_4lag(const std::complex<float>* rx,
                                    const SparseCirTemplate& tmpl,
                                    std::complex<float> out[4])
{
#if UWB_RXOPT_HAVE_AVX2
    if (has_avx2_fma()) {
        sparse_ternary_dot_4lag_avx2(rx, tmpl, out);
        return;
    }
#endif
    for (int m = 0; m < 4; ++m)
        out[m] = sparse_ternary_dot_single(rx + m, tmpl);
}

inline void sparse_ternary_dot_16lag(const std::complex<float>* rx,
                                     const SparseCirTemplate& tmpl,
                                     std::complex<float> out[16])
{
#if UWB_SIMD_HAVE_AVX512
    if (use_avx512(openuwb::support::simd::KernelGroup::Sync)) {
        openuwb::dsp::avx512::sparse_ternary_dot_16lag(
            rx, tmpl.pos_off, tmpl.pos_count, tmpl.neg_off, tmpl.neg_count,
            out);
        return;
    }
#endif
#if UWB_RXOPT_HAVE_AVX2
    if (has_avx2_fma()) {
        sparse_ternary_dot_16lag_avx2(rx, tmpl, out);
        return;
    }
#endif
    sparse_ternary_dot_8lag(rx, tmpl, out);
    sparse_ternary_dot_8lag(rx + 8, tmpl, out + 8);
}

inline void sparse_ternary_dot_32lag(const std::complex<float>* rx,
                                     const SparseCirTemplate& tmpl,
                                     std::complex<float> out[32])
{
#if UWB_SIMD_HAVE_AVX512
    if (use_avx512(openuwb::support::simd::KernelGroup::Sync)) {
        openuwb::dsp::avx512::sparse_ternary_dot_32lag(
            rx, tmpl.pos_off, tmpl.pos_count, tmpl.neg_off, tmpl.neg_count,
            out);
        return;
    }
#endif
    sparse_ternary_dot_16lag(rx, tmpl, out);
    sparse_ternary_dot_16lag(rx + 16, tmpl, out + 16);
}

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
    uint64_t h = 14695981039346656037ULL;
    for (size_t k = 0; k < len; ++k) {
        const float parts[2] = { tmpl[k].real(), tmpl[k].imag() };
        uint32_t bits[2];
        std::memcpy(bits, parts, sizeof(bits));
        h = (h ^ static_cast<uint64_t>(bits[0])) * 1099511628211ULL;
        h = (h ^ static_cast<uint64_t>(bits[1])) * 1099511628211ULL;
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
