/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <boost/test/unit_test.hpp>

#include <openuwb/dsp/sc16_quantize.h>

#include <cmath>
#include <complex>
#include <limits>
#include <vector>

using namespace openuwb::dsp;

BOOST_AUTO_TEST_SUITE(sc16_quantize)

BOOST_AUTO_TEST_CASE(auto_scale_and_saturation_counts)
{
    std::vector<std::complex<float>> in = {
        {0.5f, -0.25f},
        {-1.0f, 0.0f},
        {0.25f, 0.75f},
    };
    std::vector<std::complex<int16_t>> out(in.size());
    Sc16QuantizeStats st;
    BOOST_REQUIRE(quantize_cf32_to_sc16(in.data(), in.size(), 0.0f, out.data(), &st));
    BOOST_CHECK_EQUAL(st.samples, 3u);
    BOOST_CHECK_EQUAL(st.saturated, 0u);
    BOOST_CHECK(!st.has_non_finite);
    BOOST_CHECK_CLOSE(st.peak_abs, 1.0f, 1e-5);
    BOOST_CHECK_EQUAL(out[1].real(), -32439); // -round(32767 * 0.99)
    BOOST_CHECK_EQUAL(out[1].imag(), 0);

    // Explicit scale that forces saturation
    BOOST_REQUIRE(quantize_cf32_to_sc16(in.data(), in.size(), 40000.0f, out.data(), &st));
    BOOST_CHECK_EQUAL(out[1].real(), -32768);
    BOOST_CHECK_EQUAL(st.saturated, 1u);
}

BOOST_AUTO_TEST_CASE(non_finite_fails_closed_and_zeros_work)
{
    std::vector<std::complex<float>> bad = {
        {0.1f, 0.2f},
        {std::numeric_limits<float>::quiet_NaN(), 0.0f},
    };
    std::vector<std::complex<int16_t>> out(2);
    Sc16QuantizeStats st;
    BOOST_CHECK(!quantize_cf32_to_sc16(bad.data(), bad.size(), 0.0f, out.data(), &st));
    BOOST_CHECK(st.has_non_finite);

    std::vector<std::complex<float>> zeros(4, {0.0f, 0.0f});
    out.resize(4);
    BOOST_REQUIRE(quantize_cf32_to_sc16(zeros.data(), zeros.size(), 0.0f, out.data(), &st));
    BOOST_CHECK_CLOSE(st.scale_used, 1.0f, 1e-6);
    for (const auto& s : out) {
        BOOST_CHECK_EQUAL(s.real(), 0);
        BOOST_CHECK_EQUAL(s.imag(), 0);
    }
}

BOOST_AUTO_TEST_CASE(large_positive_saturates_to_positive_max)
{
    std::vector<std::complex<float>> in = {
        {1.0e20f, -1.0e20f},
        {50000.0f, -50000.0f},
    };
    std::vector<std::complex<int16_t>> out(in.size());
    Sc16QuantizeStats st;
    BOOST_REQUIRE(quantize_cf32_to_sc16(in.data(), in.size(), 1.0f, out.data(), &st));
    BOOST_CHECK_EQUAL(out[0].real(), 32767);
    BOOST_CHECK_EQUAL(out[0].imag(), -32768);
    BOOST_CHECK_EQUAL(out[1].real(), 32767);
    BOOST_CHECK_EQUAL(out[1].imag(), -32768);
    BOOST_CHECK_EQUAL(st.saturated, 4u);
}

BOOST_AUTO_TEST_SUITE_END()
