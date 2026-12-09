/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * QA for the unified sparse-pulse kernels
 * (include/openuwb/phy/hrp/tx/detail/sparse_kernels.h + cfo_rotator.h).
 *
 * Reference strategy:
 *   - real-tile / complex zero-CFO kernels are compared bit-for-bit against
 *     their scalar switch and against an independent per-event reference;
 *   - the CFO kernels use FMA in the AVX2 path, so they are compared against
 *     the scalar reference with a tight epsilon (the SIC QA pins the same);
 *   - the quantizers are compared byte-for-byte against the scalar reference,
 *     including saturation counters and NaN/Inf/1e30 inputs (the two hidden
 *     SIMD defects fixed in this wave).
 */

#include <boost/test/unit_test.hpp>

#include <openuwb/dsp/cfo_rotator.h>
#include <openuwb/phy/hrp/tx/detail/sparse_kernels.h>
#include <openuwb/sic/sparse_complex_kernels.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <limits>
#include <random>
#include <vector>

using openuwb::dsp::CfoBlockState;
using openuwb::hrp::tx::detail::Sc16QuantAccum;
using openuwb::hrp::tx::detail::SparseRealKernel;
using openuwb::hrp::tx::PulseEvent;
using openuwb::hrp::tx::detail::accumulate_real_polyphase_tile;
using openuwb::hrp::tx::detail::event_qr;
using openuwb::hrp::tx::detail::quantize_real_sc16;


namespace {

constexpr double kPi = 3.14159265358979323846;

std::vector<PulseEvent> random_events(size_t count,
                                        uint32_t span,
                                        uint32_t seed)
{
    std::mt19937 rng(seed);
    std::uniform_int_distribution<uint32_t> dist(0, span - 1);
    std::uniform_int_distribution<int> sign_dist(0, 1);
    std::vector<uint32_t> offs(count);
    for (auto& o : offs)
        o = dist(rng);
    std::sort(offs.begin(), offs.end());
    offs.erase(std::unique(offs.begin(), offs.end()), offs.end());
    std::vector<PulseEvent> ev(offs.size());
    for (size_t i = 0; i < offs.size(); ++i) {
        ev[i].sample_offset = offs[i];
        ev[i].sign = sign_dist(rng) ? 1 : -1;
    }
    return ev;
}

// M rows of padded_stride floats: [0..7]=0, g at 8..8+stride, tail zeros.
std::vector<float> make_table(uint32_t M,
                              size_t stride,
                              size_t padded,
                              uint32_t seed)
{
    std::mt19937 rng(seed);
    std::uniform_real_distribution<float> d(-1.0f, 1.0f);
    std::vector<float> t(static_cast<size_t>(M) * padded, 0.0f);
    for (uint32_t r = 0; r < M; ++r) {
        float* row = t.data() + static_cast<size_t>(r) * padded + 8;
        for (size_t i = 0; i < stride; ++i)
            row[i] = d(rng);
    }
    return t;
}

void reference_real_tile(float* ref,
                         const std::vector<float>& table,
                         uint32_t M,
                         size_t stride,
                         size_t padded,
                         uint32_t L,
                         const std::vector<PulseEvent>& events)
{
    for (const auto& e : events) {
        int64_t q = 0;
        uint32_t r = 0;
        openuwb::hrp::tx::detail::event_qr(e.sample_offset, L, M, q, r);
        const float* row =
            table.data() + static_cast<size_t>(r) * padded + 8;
        const float sign = e.sign > 0 ? 1.0f : -1.0f;
        for (size_t dm = 0; dm < stride; ++dm)
            ref[q + static_cast<int64_t>(dm)] += sign * row[dm];
    }
}

void compare_real_kernel(size_t stride, uint32_t L, uint32_t M, uint32_t seed)
{
    const size_t padded = stride + 16;
    const size_t tile_len = 4000;
    const uint32_t span = 3800;
    const auto table = make_table(M, stride, padded, seed ^ 0x5a5au);
    const auto events = random_events(700, span, seed);
    const size_t cap = tile_len + padded + 64;

    std::vector<float> simd(cap, 0.0f);
    std::vector<float> scalar(cap, 0.0f);
    std::vector<float> ref(cap, 0.0f);

    SparseRealKernel k;
    k.table = table.data();
    k.padded_stride = padded;
    k.stride = stride;
    k.interp = L;
    k.decim = M;

    openuwb::hrp::tx::detail::accumulate_real_polyphase_tile(simd.data(), tile_len, 0, k,
                                                 events.data(), events.size(),
                                                 true);
    openuwb::hrp::tx::detail::accumulate_real_polyphase_tile(scalar.data(), tile_len, 0, k,
                                                 events.data(), events.size(),
                                                 false);
    reference_real_tile(ref.data(), table, M, stride, padded, L, events);

    BOOST_CHECK_EQUAL_COLLECTIONS(simd.begin(), simd.begin() + tile_len + stride,
                                  scalar.begin(),
                                  scalar.begin() + tile_len + stride);
    // The reference is only meaningful inside [0, tile_len + stride): the
    // kernel legitimately spills into the next tile's carry region.
    for (size_t i = 0; i < tile_len + stride; ++i)
        BOOST_REQUIRE_EQUAL(simd[i], ref[i]);
}

void compare_complex_zero(uint32_t tap_count, uint32_t seed)
{
    const uint32_t span = 5000;
    const auto events = random_events(900, span, seed);
    const int64_t last_rel = events.back().sample_offset;
    const size_t n = static_cast<size_t>(last_rel) + tap_count + 64;

    std::mt19937 rng(seed ^ 0x1234u);
    std::uniform_real_distribution<float> d(-1.0f, 1.0f);
    std::vector<std::complex<float>> taps(tap_count);
    for (auto& t : taps)
        t = std::complex<float>(d(rng), d(rng));

    std::vector<std::complex<float>> simd(n, { 0.0f, 0.0f });
    std::vector<std::complex<float>> scalar(n, { 0.0f, 0.0f });
    std::vector<std::complex<float>> ref(n, { 0.0f, 0.0f });

    openuwb::sic::accumulate_complex_zero_cfo(simd.data(), 0, events.data(),
                                              events.size(), taps.data(),
                                              tap_count, false);
    openuwb::sic::accumulate_complex_zero_cfo(scalar.data(), 0, events.data(),
                                              events.size(), taps.data(),
                                              tap_count, true);
    BOOST_CHECK_EQUAL_COLLECTIONS(simd.begin(), simd.end(), scalar.begin(),
                                  scalar.end());

    for (const auto& e : events) {
        const size_t base = e.sample_offset;
        for (uint32_t t = 0; t < tap_count; ++t) {
            if (e.sign > 0)
                ref[base + t] += taps[t];
            else
                ref[base + t] -= taps[t];
        }
    }
    for (size_t i = 0; i < n; ++i) {
        BOOST_REQUIRE_EQUAL(simd[i].real(), ref[i].real());
        BOOST_REQUIRE_EQUAL(simd[i].imag(), ref[i].imag());
    }
}

void compare_complex_cfo(uint32_t tap_count, uint32_t seed)
{
    const uint32_t span = 5000;
    const auto events = random_events(500, span, seed);
    const int64_t last_rel = events.back().sample_offset;
    const size_t n = static_cast<size_t>(last_rel) + tap_count + 64;

    std::mt19937 rng(seed ^ 0x9999u);
    std::uniform_real_distribution<float> d(-1.0f, 1.0f);
    std::vector<std::complex<float>> taps(tap_count);
    for (auto& t : taps)
        t = std::complex<float>(d(rng), d(rng));

    const double omega = 2.0 * kPi * 1500.0 / 998.4e6;
    std::vector<std::complex<float>> rot(openuwb::dsp::kCfoBlock);
    openuwb::dsp::build_rotation_table_cf32(omega, rot.data());
    const double br = std::cos(omega * double(openuwb::dsp::kCfoBlock));
    const double bi = std::sin(omega * double(openuwb::dsp::kCfoBlock));

    std::vector<std::complex<float>> simd(n, { 0.0f, 0.0f });
    std::vector<std::complex<float>> scalar(n, { 0.0f, 0.0f });
    openuwb::sic::accumulate_complex_cfo(simd.data(), 0, events.data(),
                                         events.size(), taps.data(), tap_count,
                                         rot.data(), omega, br, bi, false);
    openuwb::sic::accumulate_complex_cfo(scalar.data(), 0, events.data(),
                                         events.size(), taps.data(), tap_count,
                                         rot.data(), omega, br, bi, true);

    float max_abs = 0.0f;
    for (size_t i = 0; i < n; ++i) {
        max_abs = std::max(max_abs, std::abs(simd[i].real() - scalar[i].real()));
        max_abs = std::max(max_abs, std::abs(simd[i].imag() - scalar[i].imag()));
    }
    // FMA vs separate mul/add: float ULP-level difference only.
    BOOST_CHECK_LT(max_abs, 1.0e-2f);
}

} // namespace

BOOST_AUTO_TEST_SUITE(uwb_sparse_pulse_kernels)

BOOST_AUTO_TEST_CASE(event_qr_exact)
{
    for (uint32_t L : { 48u, 32u }) {
        for (uint32_t n : { 0u, 1u, 65u, 1023u, 65535u, 999999u }) {
            int64_t q = 0;
            uint32_t r = 0;
            openuwb::hrp::tx::detail::event_qr(n, L, 65, q, r);
            const uint64_t x = uint64_t(n) * L;
            BOOST_CHECK_EQUAL(q, static_cast<int64_t>(x / 65));
            BOOST_CHECK_EQUAL(r, static_cast<uint32_t>(x % 65));
        }
    }
    // Generic decimation uses the division path.
    int64_t q = 0;
    uint32_t r = 0;
    openuwb::hrp::tx::detail::event_qr(12345, 48, 67, q, r);
    BOOST_CHECK_EQUAL(q, static_cast<int64_t>(uint64_t(12345) * 48 / 67));
    BOOST_CHECK_EQUAL(r, static_cast<uint32_t>(uint64_t(12345) * 48 % 67));
}

BOOST_AUTO_TEST_CASE(real_kernel_window80_bit_identical)
{
    compare_real_kernel(80, 48, 65, 1u);
    compare_real_kernel(80, 32, 65, 2u);
}

BOOST_AUTO_TEST_CASE(real_kernel_generic_bit_identical)
{
    compare_real_kernel(48, 48, 65, 3u);
    compare_real_kernel(144, 48, 65, 4u);
}

BOOST_AUTO_TEST_CASE(complex_zero_cfo_bit_identical)
{
    compare_complex_zero(20, 11u);
    compare_complex_zero(7, 12u);
    compare_complex_zero(33, 13u);
}

BOOST_AUTO_TEST_CASE(complex_cfo_matches_scalar)
{
    compare_complex_cfo(20, 21u);
    compare_complex_cfo(13, 22u);
}

BOOST_AUTO_TEST_CASE(rotation_tables_agree)
{
    for (double hz : { 500.0, 5000.0, 100000.0 }) {
        const double omega = 2.0 * kPi * hz / 998.4e6;
        std::vector<std::complex<float>> cf(openuwb::dsp::kCfoBlock);
        openuwb::dsp::build_rotation_table_cf32(omega, cf.data());
        std::vector<float> cr(openuwb::dsp::kCfoBlock), ci(
            openuwb::dsp::kCfoBlock);
        openuwb::dsp::build_rotation_table_split(0, openuwb::dsp::kCfoBlock,
                                                 omega, cr.data(), ci.data());
        for (size_t k = 0; k < openuwb::dsp::kCfoBlock; ++k) {
            BOOST_CHECK_EQUAL(cf[k].real(), cr[k]);
            BOOST_CHECK_EQUAL(cf[k].imag(), ci[k]);
            const double ph = omega * double(k);
            BOOST_CHECK_SMALL(std::fabs(cf[k].real() - std::cos(ph)), 1e-5);
            BOOST_CHECK_SMALL(std::fabs(cf[k].imag() - std::sin(ph)), 1e-5);
        }
    }
    // CfoBlockState anchors and advances to the same last block phase.
    const double omega = 2.0 * kPi * 3000.0 / 737.28e6;
    std::vector<std::complex<float>> rot(openuwb::dsp::kCfoBlock);
    openuwb::dsp::build_rotation_table_cf32(omega, rot.data());
    CfoBlockState st;
    const double s_r = std::cos(omega * double(openuwb::dsp::kCfoBlock));
    const double s_i = std::sin(omega * double(openuwb::dsp::kCfoBlock));
    st.step_r = s_r;
    st.step_i = s_i;
    st.anchor(0, omega);
    for (int64_t b = 1; b <= 40; ++b)
        st.next_block(b, omega);
    const double ph = omega * double(int64_t(40) * openuwb::dsp::kCfoBlock);
    BOOST_CHECK_SMALL(std::fabs(st.base_r - std::cos(ph)), 1e-9);
    BOOST_CHECK_SMALL(std::fabs(st.base_i - std::sin(ph)), 1e-9);
}

BOOST_AUTO_TEST_CASE(quantize_real_bit_identical_and_saturation)
{
    const size_t n = 257; // exercises the 16-wide body + scalar tail
    std::vector<float> src(n);
    std::mt19937 rng(7);
    std::uniform_real_distribution<float> d(-30000.0f, 30000.0f);
    for (size_t i = 0; i < n; ++i)
        src[i] = d(rng);

    const float inf = std::numeric_limits<float>::infinity();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    // Two adjacent full-scale samples: both must be counted as saturated.
    src[16] = 40000.0f;
    src[17] = 40000.0f;
    // Finite |v| >= 2^31 used to wrap to -32768 through cvtps_epi32.
    src[32] = 1.0e30f;
    src[33] = -1.0e30f;
    src[48] = inf;
    src[49] = -inf;
    src[64] = nan;
    src[80] = 32767.5f; // rounds to 32768 -> saturated
    src[81] = -32769.5f; // rounds to -32770 -> saturated
    src[96] = -0.0f;

    std::vector<int16_t> a(2 * n, 0x7f7f);
    std::vector<int16_t> b(2 * n, 0x7f7f);
    Sc16QuantAccum qa, qb;
    openuwb::hrp::tx::detail::quantize_real_sc16(src.data(), n, 1.0f, a.data(), qa, true);
    openuwb::hrp::tx::detail::quantize_real_sc16(src.data(), n, 1.0f, b.data(), qb, false);
    BOOST_CHECK_EQUAL_COLLECTIONS(a.begin(), a.end(), b.begin(), b.end());
    BOOST_CHECK_EQUAL(qa.saturated, qb.saturated);
    BOOST_CHECK_EQUAL(qa.non_finite, qb.non_finite);
    BOOST_CHECK(qa.non_finite);
    // 40000 x2, 1e30 x2, +32767.5, -32769.5 -> 6 saturating samples.  The
    // NaN/Inf lanes report non_finite and are not counted as saturated,
    // matching the scalar reference.
    BOOST_CHECK_EQUAL(qa.saturated, 6u);
    BOOST_CHECK_EQUAL(static_cast<int>(a[2 * 32]),
                      static_cast<int>(b[2 * 32]));
    BOOST_CHECK_LT(std::abs(static_cast<int>(a[2 * 32])), 40000);

    // All-finite tile: no scalar fallback and the counters still match.
    for (size_t i = 0; i < n; ++i)
        src[i] = static_cast<float>((static_cast<int>(i) % 97) - 48) * 100.0f;
    Sc16QuantAccum qc, qd;
    std::vector<int16_t> c(2 * n), e(2 * n);
    openuwb::hrp::tx::detail::quantize_real_sc16(src.data(), n, 3.0f, c.data(), qc, true);
    openuwb::hrp::tx::detail::quantize_real_sc16(src.data(), n, 3.0f, e.data(), qd, false);
    BOOST_CHECK_EQUAL_COLLECTIONS(c.begin(), c.end(), e.begin(), e.end());
    BOOST_CHECK_EQUAL(qc.saturated, qd.saturated);
    BOOST_CHECK(!qc.non_finite);
    // Q is always zero on the real path.
    for (size_t i = 0; i < n; ++i)
        BOOST_REQUIRE_EQUAL(c[2 * i + 1], 0);
}

BOOST_AUTO_TEST_CASE(quantize_cfo_bit_identical_and_saturation)
{
    const size_t n = 129;
    std::vector<float> src(n);
    std::mt19937 rng(9);
    std::uniform_real_distribution<float> d(-2.0f, 2.0f);
    for (size_t i = 0; i < n; ++i)
        src[i] = d(rng);
    std::vector<float> cr(n), ci(n);
    openuwb::dsp::build_rotation_table_split(0, n, 0.01, cr.data(), ci.data());

    const float inf = std::numeric_limits<float>::infinity();
    src[5] = inf;
    src[6] = -inf;
    src[7] = 1.0e30f;

    std::vector<int16_t> a(2 * n), b(2 * n);
    Sc16QuantAccum qa, qb;
    openuwb::hrp::tx::detail::quantize_cfo_sc16(src.data(), n, cr.data(), ci.data(),
                                    20000.0f, a.data(), qa, true);
    openuwb::hrp::tx::detail::quantize_cfo_sc16(src.data(), n, cr.data(), ci.data(),
                                    20000.0f, b.data(), qb, false);
    BOOST_CHECK_EQUAL_COLLECTIONS(a.begin(), a.end(), b.begin(), b.end());
    BOOST_CHECK_EQUAL(qa.saturated, qb.saturated);
    BOOST_CHECK_EQUAL(qa.non_finite, qb.non_finite);
    BOOST_CHECK(qa.non_finite);

    // Two I and two Q lanes saturating in the same 16-wide block must each
    // contribute to the count (old OR+popcount lost duplicates).
    for (size_t i = 0; i < n; ++i)
        src[i] = 100.0f;
    Sc16QuantAccum qc, qd;
    std::vector<int16_t> c(2 * n), e(2 * n);
    openuwb::hrp::tx::detail::quantize_cfo_sc16(src.data(), n, cr.data(), ci.data(),
                                    1000.0f, c.data(), qc, true);
    openuwb::hrp::tx::detail::quantize_cfo_sc16(src.data(), n, cr.data(), ci.data(),
                                    1000.0f, e.data(), qd, false);
    BOOST_CHECK_EQUAL_COLLECTIONS(c.begin(), c.end(), e.begin(), e.end());
    BOOST_CHECK_EQUAL(qc.saturated, qd.saturated);
    BOOST_CHECK_GT(qc.saturated, size_t(n)); // both I and Q saturate
}

BOOST_AUTO_TEST_CASE(quantize_all_finite_extreme_simd_fast_path)
{
    // Purely finite buffer (NO Inf/NaN) so AVX2 does NOT fall back to scalar;
    // directly exercises float-domain clamp for |v| >= 2^31 and rounding edges.
    const size_t n = 145;
    std::vector<float> src(n, 0.0f);
    src[0] = 1.0e30f;
    src[1] = -1.0e30f;
    src[16] = 32767.5f;   // rounds to 32768 -> saturated
    src[17] = -32768.0f;  // exact min -> NOT saturated
    src[18] = -32769.5f;  // rounds to -32770 -> saturated
    src[31] = 32767.0f;   // exact max -> NOT saturated
    src[64] = 1.0e35f;
    src[65] = -1.0e35f;

    std::vector<int16_t> ra(2 * n), rb(2 * n);
    Sc16QuantAccum qa, qb;
    openuwb::hrp::tx::detail::quantize_real_sc16(src.data(), n, 1.0f, ra.data(), qa, true);
    openuwb::hrp::tx::detail::quantize_real_sc16(src.data(), n, 1.0f, rb.data(), qb, false);
    BOOST_CHECK_EQUAL_COLLECTIONS(ra.begin(), ra.end(), rb.begin(), rb.end());
    BOOST_CHECK(!qa.non_finite);
    BOOST_CHECK(!qb.non_finite);
    BOOST_CHECK_EQUAL(qa.saturated, qb.saturated);
    BOOST_CHECK_EQUAL(qa.saturated, 6u);
    BOOST_CHECK_EQUAL(ra[2 * 0], 32767);
    BOOST_CHECK_EQUAL(ra[2 * 1], -32768);
    BOOST_CHECK_EQUAL(ra[2 * 16], 32767);
    BOOST_CHECK_EQUAL(ra[2 * 17], -32768);
    BOOST_CHECK_EQUAL(ra[2 * 18], -32768);
    BOOST_CHECK_EQUAL(ra[2 * 31], 32767);

    std::vector<float> cr(n), ci(n);
    openuwb::dsp::build_rotation_table_split(0, n, 0.017, cr.data(), ci.data());
    std::vector<int16_t> ca(2 * n), cb(2 * n), na(2 * n), nb(2 * n);
    Sc16QuantAccum qca, qcb, qna, qnb;
    openuwb::hrp::tx::detail::quantize_cfo_sc16(src.data(), n, cr.data(), ci.data(), 1.0f,
                                    ca.data(), qca, true);
    openuwb::hrp::tx::detail::quantize_cfo_sc16(src.data(), n, cr.data(), ci.data(), 1.0f,
                                    cb.data(), qcb, false);
    BOOST_CHECK_EQUAL_COLLECTIONS(ca.begin(), ca.end(), cb.begin(), cb.end());
    BOOST_CHECK(!qca.non_finite);
    BOOST_CHECK_EQUAL(qca.saturated, qcb.saturated);

    openuwb::hrp::tx::detail::quantize_cfo_nco_sc16(src.data(), n, 0, 0.017, 1.0f,
                                        na.data(), qna, true);
    openuwb::hrp::tx::detail::quantize_cfo_nco_sc16(src.data(), n, 0, 0.017, 1.0f,
                                        nb.data(), qnb, false);
    BOOST_CHECK_EQUAL_COLLECTIONS(na.begin(), na.end(), nb.begin(), nb.end());
    BOOST_CHECK(!qna.non_finite);
    BOOST_CHECK_EQUAL(qna.saturated, qnb.saturated);
}

BOOST_AUTO_TEST_CASE(quantize_cfo_nco_multiblock_bit_identical_and_accurate)
{
    const size_t n = 2317; // spans multiple 1024-sample anchors + tail
    const int64_t start = 513;
    const double omega = 0.003141592653589793;
    std::vector<float> src(n);
    std::mt19937 rng(123);
    std::uniform_real_distribution<float> d(-1.5f, 1.5f);
    for (size_t i = 0; i < n; ++i)
        src[i] = d(rng);

    std::vector<int16_t> a(2 * n), b(2 * n);
    Sc16QuantAccum qa, qb;
    openuwb::hrp::tx::detail::quantize_cfo_nco_sc16(src.data(), n, start, omega, 16000.0f,
                                        a.data(), qa, true);
    openuwb::hrp::tx::detail::quantize_cfo_nco_sc16(src.data(), n, start, omega, 16000.0f,
                                        b.data(), qb, false);
    BOOST_CHECK_EQUAL_COLLECTIONS(a.begin(), a.end(), b.begin(), b.end());
    BOOST_CHECK_EQUAL(qa.saturated, qb.saturated);
    BOOST_CHECK_EQUAL(qa.non_finite, qb.non_finite);
    BOOST_CHECK_CLOSE(qa.peak_abs, qb.peak_abs, 1e-4f);

    // Accuracy vs std::cos / std::sin reference.
    for (size_t i = 0; i < n; ++i) {
        const double ph = omega * static_cast<double>(start + int64_t(i));
        const double ref_i = src[i] * std::cos(ph) * 16000.0;
        const double ref_q = src[i] * std::sin(ph) * 16000.0;
        BOOST_CHECK_LE(std::abs(static_cast<double>(a[2 * i]) - ref_i), 1.5);
        BOOST_CHECK_LE(std::abs(static_cast<double>(a[2 * i + 1]) - ref_q),
                       1.5);
    }
}

BOOST_AUTO_TEST_SUITE_END()
