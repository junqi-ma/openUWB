// SPDX-License-Identifier: GPL-3.0-or-later
// Out-of-line sync kernel implementations (Stage B2: moved from the
// installed public header sync_kernels.h, which carried <immintrin.h>).

#include "openuwb/phy/hrp/common/sync_kernels.h"

#if UWB_SIMD_HAVE_AVX2
#include <immintrin.h>
#endif

namespace openuwb {
namespace hrp { namespace rx {

#if UWB_SIMD_HAVE_AVX2
void real_template_dot_4lag_avx2(const std::complex<float>* rx,
                                        const float* taps_dup,
                                        size_t L,
                                        std::complex<float> out[4]) {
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
#endif // UWB_SIMD_HAVE_AVX2

#if UWB_SIMD_HAVE_AVX2
std::complex<float> real_template_dot_single_avx2(const std::complex<float>* rx,
                                                         const float* taps_dup,
                                                         size_t L) {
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
#endif // UWB_SIMD_HAVE_AVX2

void real_template_dot_4lag(const std::complex<float>* rx,
                                   const float* taps_dup,
                                   size_t L,
                                   std::complex<float> out[4]) {
#if UWB_SIMD_HAVE_AVX2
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

std::complex<float> real_template_dot_single(const std::complex<float>* rx,
                                                    const float* taps_dup,
                                                    size_t L) {
#if UWB_SIMD_HAVE_AVX2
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

#if UWB_SIMD_HAVE_AVX2
void sfd_real_dot_4lag_avx2(const std::complex<float>* rx,
                                   const float* taps_dup,
                                   size_t sym,
                                   const int8_t* sfd_seq,
                                   size_t sfd_len,
                                   float sfd_scale,
                                   std::complex<float> out[4]) {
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
#endif // UWB_SIMD_HAVE_AVX2

void sfd_real_dot_4lag(const std::complex<float>* rx,
                              const float* taps_dup,
                              size_t sym,
                              const int8_t* sfd_seq,
                              size_t sfd_len,
                              float sfd_scale,
                              std::complex<float> out[4]) {
#if UWB_SIMD_HAVE_AVX2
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

std::complex<float> sfd_real_dot_single(const std::complex<float>* rx,
                                               const float* taps_dup,
                                               size_t sym,
                                               const int8_t* sfd_seq,
                                               size_t sfd_len,
                                               float sfd_scale) {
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

#if UWB_SIMD_HAVE_AVX2
void vector_accumulate_complex_avx2(std::complex<float>* dst,
                                           const std::complex<float>* src,
                                           size_t count) {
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
#endif // UWB_SIMD_HAVE_AVX2

#if UWB_SIMD_HAVE_AVX2
void vector_sub_complex_avx2(std::complex<float>* dst,
                                    const std::complex<float>* src,
                                    size_t count) {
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
#endif // UWB_SIMD_HAVE_AVX2

#if UWB_SIMD_HAVE_AVX2
void vector_scale_complex_avx2(std::complex<float>* dst,
                                      float scale,
                                      size_t count) {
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
#endif // UWB_SIMD_HAVE_AVX2

void real_template_dot_8lag(const std::complex<float>* rx,
                                   const float* taps_dup,
                                   size_t L,
                                   std::complex<float> out[8]) {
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

#if UWB_SIMD_HAVE_AVX2
void fold_sfd_window_avx2(const std::complex<float>* rx_base,
                                 size_t sym, const int8_t* sfd_seq,
                                 size_t sfd_len, size_t fold_len,
                                 std::complex<float>* out) {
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
#endif // UWB_SIMD_HAVE_AVX2

#if UWB_SIMD_HAVE_AVX2
void vector_accumulate_scaled_complex_avx2(std::complex<float>* dst,
                                                  const std::complex<float>* src,
                                                  float c, float s, size_t count) {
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
#endif // UWB_SIMD_HAVE_AVX2

#if UWB_SIMD_HAVE_AVX2
void vector_mul_complex_avx2(std::complex<float>* dst,
                                    const std::complex<float>* mul,
                                    size_t count) {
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
#endif // UWB_SIMD_HAVE_AVX2

#if UWB_SIMD_HAVE_AVX2
void sparse_ternary_dot_8lag_avx2(const std::complex<float>* rx,
                                         const SparseCirTemplate& tmpl,
                                         std::complex<float> out[8]) {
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
#endif // UWB_SIMD_HAVE_AVX2

void sparse_ternary_dot_8lag(
    const std::complex<float>* rx,
    const SparseCirTemplate& tmpl,
    std::complex<float> out[8]) {
#if UWB_SIMD_HAVE_AVX2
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

#if UWB_SIMD_HAVE_AVX2
void sparse_ternary_dot_4lag_avx2(const std::complex<float>* rx,
                                         const SparseCirTemplate& tmpl,
                                         std::complex<float> out[4]) {
    const float* rx_f = reinterpret_cast<const float*>(rx);
    __m256 p = _mm256_setzero_ps();
    for (size_t i = 0; i < tmpl.pos_count; ++i)
        p = _mm256_add_ps(p, _mm256_loadu_ps(rx_f + tmpl.pos_off[i]));
    __m256 n = _mm256_setzero_ps();
    for (size_t i = 0; i < tmpl.neg_count; ++i)
        n = _mm256_add_ps(n, _mm256_loadu_ps(rx_f + tmpl.neg_off[i]));
    _mm256_storeu_ps(reinterpret_cast<float*>(out), _mm256_sub_ps(p, n));
}
#endif // UWB_SIMD_HAVE_AVX2

#if UWB_SIMD_HAVE_AVX2
void sparse_ternary_dot_16lag_avx2(const std::complex<float>* rx,
                                          const SparseCirTemplate& tmpl,
                                          std::complex<float> out[16]) {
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
#endif // UWB_SIMD_HAVE_AVX2

void sparse_ternary_dot_4lag(const std::complex<float>* rx,
                                    const SparseCirTemplate& tmpl,
                                    std::complex<float> out[4]) {
#if UWB_SIMD_HAVE_AVX2
    if (has_avx2_fma()) {
        sparse_ternary_dot_4lag_avx2(rx, tmpl, out);
        return;
    }
#endif
    for (int m = 0; m < 4; ++m)
        out[m] = sparse_ternary_dot_single(rx + m, tmpl);
}

void sparse_ternary_dot_16lag(const std::complex<float>* rx,
                                     const SparseCirTemplate& tmpl,
                                     std::complex<float> out[16]) {
#if UWB_SIMD_HAVE_AVX512
    if (use_avx512(openuwb::support::simd::KernelGroup::Sync)) {
        openuwb::dsp::avx512::sparse_ternary_dot_16lag(
            rx, tmpl.pos_off, tmpl.pos_count, tmpl.neg_off, tmpl.neg_count,
            out);
        return;
    }
#endif
#if UWB_SIMD_HAVE_AVX2
    if (has_avx2_fma()) {
        sparse_ternary_dot_16lag_avx2(rx, tmpl, out);
        return;
    }
#endif
    sparse_ternary_dot_8lag(rx, tmpl, out);
    sparse_ternary_dot_8lag(rx + 8, tmpl, out + 8);
}

void sparse_ternary_dot_32lag(const std::complex<float>* rx,
                                     const SparseCirTemplate& tmpl,
                                     std::complex<float> out[32]) {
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

} } // namespace hrp::rx
} // namespace openuwb
