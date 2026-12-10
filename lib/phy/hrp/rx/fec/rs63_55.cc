// SPDX-License-Identifier: GPL-3.0-or-later


// Implementations for the BPRF/CL-3 FEC and RS(63,55) stages.
// The header (demod_fec.h) keeps only declarations and the inline kernels.
#include "frame_decoder.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <utility>
#include <vector>


// Stage C1 split of stage_fec.cc: stage_fec_rs TU (zero semantic change).
namespace openuwb::hrp::rx::detail {
namespace {

inline bool rs_zero_syndromes(const int* syndromes)
{
    for (int i = 0; i < 8; ++i)
        if (syndromes[i] != 0)
            return false;
    return true;
}

} // namespace

void rs_syndromes(const int* r63, int* S8)
{
    for (int i = 1; i <= 8; ++i) {
        const int ai = rs_gf_alpha_pow(i);
        int s = 0;
        for (int j = 62; j >= 0; --j)
            s = rs_gf_mul(s, ai) ^ (r63[j] & 0x3f);
        S8[i - 1] = s;
    }
}

int rs_berlekamp_massey_len(const int* S, int count, int* Lambda /* len >= 9 */)
{
    int C[9] = { 1, 0, 0, 0, 0, 0, 0, 0, 0 };
    int B[9] = { 1, 0, 0, 0, 0, 0, 0, 0, 0 };
    int L = 0;
    int m = 1;
    int b = 1;
    for (int n = 0; n < count; ++n) {
        int delta = S[n];
        for (int i = 1; i <= L; ++i)
            delta ^= rs_gf_mul(C[i], S[n - i]);
        if (delta == 0) {
            ++m;
        } else {
            int T[9];
            for (int i = 0; i < 9; ++i)
                T[i] = C[i];
            const int scale = rs_gf_mul(delta, rs_gf_inv(b));
            for (int i = 0; i < 9 - m; ++i)
                C[i + m] ^= rs_gf_mul(scale, B[i]);
            if (2 * L <= n) {
                L = n + 1 - L;
                for (int i = 0; i < 9; ++i)
                    B[i] = T[i];
                b = delta;
                m = 1;
            } else {
                ++m;
            }
        }
    }
    for (int i = 0; i < 9; ++i)
        Lambda[i] = C[i];
    return L;
}

int rs_berlekamp_massey(const int* S8, int* Lambda /* len >= 9 */)
{
    return rs_berlekamp_massey_len(S8, 8, Lambda);
}

int rs_chien_search(const int* Lambda, int L, int* err_pos /* <=4 */)
{
    int nerr = 0;
    for (int j = 0; j < 63; ++j) {
        const int xinv = rs_gf_alpha_inv_pow(j); // alpha^{-j}
        int v = Lambda[L] & 0x3f;
        for (int i = L - 1; i >= 0; --i)
            v = rs_gf_mul(v, xinv) ^ (Lambda[i] & 0x3f);
        if (v == 0) {
            if (nerr < 4)
                err_pos[nerr] = j;
            ++nerr;
        }
    }
    return nerr;
}

void rs_forney(const int* S8, const int* Lambda, int L,
               const int* err_pos, int nerr, int* err_val)
{
    int Omega[8] = {};
    for (int i = 0; i < 8; ++i) {
        int o = 0;
        for (int j = 0; j <= L && j <= i; ++j)
            o ^= rs_gf_mul(Lambda[j], S8[i - j]);
        Omega[i] = o;
    }
    for (int k = 0; k < nerr; ++k) {
        const int j = err_pos[k];
        const int Xinv = rs_gf_alpha_inv_pow(j);
        // num = Omega(X^{-1}) by Horner over Omega[0..7].
        int num = Omega[7] & 0x3f;
        for (int i = 6; i >= 0; --i)
            num = rs_gf_mul(num, Xinv) ^ (Omega[i] & 0x3f);
        // Lambda' in char 2: only odd powers, Lambda_i * x^{i-1}
        // = sum_k Lambda_{1+2k} (X^{-2})^k, evaluated by Horner in X^{-2}.
        const int x2 = rs_gf_mul(Xinv, Xinv);
        const int last_odd = (L & 1) ? L : L - 1;
        int den = 0;
        for (int i = last_odd; i >= 1; i -= 2)
            den = rs_gf_mul(den, x2) ^ (Lambda[i] & 0x3f);
        err_val[k] = den ? rs_gf_mul(num, rs_gf_inv(den)) : 0;
    }
}

bool rs_apply_corrections(int* symbols, const int* syndromes,
                          const int* locator, int degree,
                          const int* positions, int count)
{
    int corrections[8] = {};
    rs_forney(syndromes, locator, degree, positions, count, corrections);
    for (int i = 0; i < count; ++i)
        symbols[positions[i]] ^= corrections[i];
    int check[8];
    rs_syndromes(symbols, check);
    return rs_zero_syndromes(check);
}

void expand_rs_codeword(const int8_t* coded, size_t data_bits, int8_t* block)
{
    const size_t pad = 330 - data_bits;
    std::fill_n(block, pad, int8_t{0});
    for (size_t i = 0; i < data_bits + 48; ++i)
        block[pad + i] = static_cast<int8_t>(coded[i] & 1);
}

bool rs_decode_block(const int8_t* coded378, int8_t* data330)
{
    int r[63];
    rs_bits_to_syms(coded378, r);

    int S[8];
    rs_syndromes(r, S);
    if (!rs_zero_syndromes(S)) {
        int Lambda[9] = {};
        const int L = rs_berlekamp_massey(S, Lambda);
        if (L <= 0 || L > 4)
            return false;
        int err_pos[4] = {};
        const int nerr = rs_chien_search(Lambda, L, err_pos);
        if (nerr != L)
            return false;
        if (!rs_apply_corrections(r, S, Lambda, L, err_pos, nerr))
            return false;
    }

    rs_syms_to_bits(r, 55, data330);
    return true;
}

bool rs_decode_stream(const std::vector<int8_t>& coded,
                      size_t data_bits,
                      std::vector<int8_t>& data_out)
{
    data_out.clear();
    data_out.reserve(data_bits);
    if (data_bits == 0)
        return true;

    const size_t num_blocks = (data_bits + 329) / 330;
    size_t coded_off = 0;
    size_t data_off = 0;
    for (size_t b = 0; b < num_blocks; ++b) {
        const size_t this_data =
            std::min<size_t>(330, data_bits - data_off);
        const size_t this_coded = this_data + 48;
        if (coded_off + this_coded > coded.size())
            return false;

        int8_t block378[378];
        expand_rs_codeword(coded.data() + coded_off, this_data, block378);
        const size_t data_start = 330 - this_data;
        int8_t data330[330];
        if (!rs_decode_block(block378, data330))
            return false;

        for (size_t i = 0; i < this_data; ++i)
            data_out.push_back(data330[data_start + i]);

        coded_off += this_coded;
        data_off += this_data;
    }
    return data_out.size() == data_bits;
}

bool rs_decode_block_erasures(const int8_t* coded378,
                              const int* eras_pos,
                              int v,
                              int8_t* data330)
{
    if (v <= 0 || v > 8)
        return rs_decode_block(coded378, data330);
    int r[63];
    rs_bits_to_syms(coded378, r);
    int S[8];
    rs_syndromes(r, S);
    if (rs_zero_syndromes(S)) {
        rs_syms_to_bits(r, 55, data330);
        return true;
    }

    int Gamma[9] = { 1, 0, 0, 0, 0, 0, 0, 0, 0 };
    for (int m = 0; m < v; ++m) {
        const int a = rs_gf_pow(2, eras_pos[m]);
        for (int d = m + 1; d >= 1; --d)
            Gamma[d] ^= rs_gf_mul(Gamma[d - 1], a);
    }
    const int rem = 8 - v;
    int T[8] = {};
    for (int k = 0; k < rem; ++k) {
        int val = 0;
        for (int j = 0; j <= v; ++j)
            val ^= rs_gf_mul(Gamma[j], S[v + k - j]);
        T[k] = val;
    }
    int C[9] = {};
    const int Le = rs_berlekamp_massey_len(T, rem, C);
    // Full-erasure (v = 8) leaves no residual parity checks, so the block is
    // decodable only when Berlekamp-Massey finds no further error locator.
    if (v == 8 && Le != 0)
        return false;
    if (2 * Le + v > 8)
        return false;
    int err_pos[4] = {};
    int nerr = 0;
    if (Le > 0) {
        nerr = rs_chien_search(C, Le, err_pos);
        if (nerr != Le)
            return false;
    }
    int Psi[9] = {};
    for (int i = 0; i <= v; ++i)
        for (int j = 0; j <= Le; ++j)
            if (i + j <= 8)
                Psi[i + j] ^= rs_gf_mul(Gamma[i], C[j]);
    int all_pos[8] = {};
    int n_tot = 0;
    for (int i = 0; i < v; ++i)
        all_pos[n_tot++] = eras_pos[i];
    for (int i = 0; i < nerr; ++i) {
        for (int j = 0; j < v; ++j)
            if (err_pos[i] == eras_pos[j])
                return false;
        all_pos[n_tot++] = err_pos[i];
    }
    if (!rs_apply_corrections(r, S, Psi, Le + v, all_pos, n_tot))
        return false;
    rs_syms_to_bits(r, 55, data330);
    return true;
}

} // namespace openuwb::hrp::rx::detail
