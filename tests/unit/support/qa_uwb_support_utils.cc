/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Unit tests for the pure openuwb::support utilities added by the 2026-12-08
 * support cleanup: the FNV-1a-64 hash family, the checked integer / finite
 * predicates, and the CLI parse / JSON escape helpers.
 *
 * The hash vectors are the published FNV-1a-64 values and independently
 * computed byte-order vectors, so a byte-order or prime regression fails
 * loudly even though the production cache keys are only compared to
 * themselves.
 */

#include <boost/test/unit_test.hpp>

#include <openuwb/support/checked_math.h>
#include <openuwb/support/hash.h>
#include <openuwb/support/parse.h>

#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

namespace {

namespace sup = ::openuwb::support;

} // namespace

BOOST_AUTO_TEST_SUITE(support_utils)

BOOST_AUTO_TEST_CASE(test_fnv1a64_known_vectors)
{
    const uint64_t off = sup::kFnv1a64Offset;

    // Published FNV-1a-64 test vectors.
    BOOST_CHECK_EQUAL(sup::fnv1a64_bytes(off, "", 0), 0xcbf29ce484222325ULL);
    BOOST_CHECK_EQUAL(sup::fnv1a64_bytes(off, "a", 1), 0xaf63dc4c8601ec8cULL);
    BOOST_CHECK_EQUAL(sup::fnv1a64_bytes(off, "foobar", 6),
                      0x85944171f73967e8ULL);

    // The empty string is the offset basis: a "never built" key of 0 stays
    // distinguishable from any real content key.
    BOOST_CHECK_EQUAL(sup::kFnv1a64Prime, 1099511628211ULL);
}

BOOST_AUTO_TEST_CASE(test_fnv1a64_little_endian_helpers)
{
    const uint64_t off = sup::kFnv1a64Offset;

    // Independently computed over the explicit little-endian byte streams.
    BOOST_CHECK_EQUAL(sup::fnv1a64_u32_le(off, 0x01020304u),
                      0xb345225e3644edb5ULL);
    BOOST_CHECK_EQUAL(sup::fnv1a64_u64_le(off, 0x0102030405060708ULL),
                      0x0c6d4496e17859d5ULL);

    const uint8_t u32_le[4] = { 0x04, 0x03, 0x02, 0x01 };
    BOOST_CHECK_EQUAL(sup::fnv1a64_u32_le(off, 0x01020304u),
                      sup::fnv1a64_bytes(off, u32_le, sizeof(u32_le)));

    const uint8_t u64_le[8] = { 0x08, 0x07, 0x06, 0x05,
                                0x04, 0x03, 0x02, 0x01 };
    BOOST_CHECK_EQUAL(sup::fnv1a64_u64_le(off, 0x0102030405060708ULL),
                      sup::fnv1a64_bytes(off, u64_le, sizeof(u64_le)));

    // A 32-bit payload must not collide with the same value zero-extended to
    // 64 bits: the byte counts (and therefore the keys) differ.
    BOOST_CHECK(sup::fnv1a64_u32_le(off, 7u) !=
                sup::fnv1a64_u64_le(off, 7u));

    // The raw host-endian helper is the SIC historical key; on a little-endian
    // host it must agree with the explicit LE spelling of the same value.
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
    BOOST_CHECK_EQUAL(sup::fnv1a64_u64(off, 0x1122334455667788ULL),
                      sup::fnv1a64_u64_le(off, 0x1122334455667788ULL));
#endif
}

BOOST_AUTO_TEST_CASE(test_fnv1a64_word64_and_float_bits)
{
    const uint64_t off = sup::kFnv1a64Offset;

    // 8-byte word stride plus a 4-byte tail (independently computed).
    const uint8_t data[12] = { 0x08, 0x07, 0x06, 0x05, 0x04, 0x03,
                               0x02, 0x01, 0xaa, 0xbb, 0xcc, 0xdd };
    BOOST_CHECK_EQUAL(sup::fnv1a64_word64(off, data, sizeof(data)),
                      0x32ea86cef22baf4fULL);

    // Zero bytes: the word loop and the tail loop are both skipped.
    BOOST_CHECK_EQUAL(sup::fnv1a64_word64(off, data, 0), off);

    // The float/double helpers feed the raw IEEE-754 bit pattern.
    const float f = 1.5f;
    BOOST_CHECK_EQUAL(sup::fnv1a64_f32(off, f),
                      sup::fnv1a64_bytes(off, &f, sizeof(f)));
    const double d = -2.25;
    BOOST_CHECK_EQUAL(sup::fnv1a64_f64(off, d),
                      sup::fnv1a64_bytes(off, &d, sizeof(d)));

    // Complex == real then imag, in that order.
    const std::complex<float> c(1.5f, -0.5f);
    uint64_t expected = sup::fnv1a64_f32(off, c.real());
    expected = sup::fnv1a64_f32(expected, c.imag());
    BOOST_CHECK_EQUAL(sup::fnv1a64_cf32(off, c), expected);
}

BOOST_AUTO_TEST_CASE(test_checked_i64_bounds)
{
    const int64_t i64max = std::numeric_limits<int64_t>::max();
    const int64_t i64min = std::numeric_limits<int64_t>::min();
    int64_t out = 0;

    BOOST_CHECK(sup::checked_i64_from_size(
        static_cast<size_t>(i64max), out));
    BOOST_CHECK_EQUAL(out, i64max);
    BOOST_CHECK(!sup::checked_i64_from_size(
        static_cast<size_t>(i64max) + 1u, out));

    BOOST_CHECK(sup::checked_i64_from_u64(
        static_cast<uint64_t>(i64max), out));
    BOOST_CHECK_EQUAL(out, i64max);
    BOOST_CHECK(!sup::checked_i64_from_u64(
        static_cast<uint64_t>(i64max) + 1u, out));

    BOOST_CHECK(sup::checked_i64_mul(3, 4, out));
    BOOST_CHECK_EQUAL(out, 12);
    BOOST_CHECK(sup::checked_i64_mul(0, i64min, out));
    BOOST_CHECK_EQUAL(out, 0);
    BOOST_CHECK(!sup::checked_i64_mul(i64max, 2, out));
    BOOST_CHECK(!sup::checked_i64_mul(i64min, -1, out));
    BOOST_CHECK(sup::checked_i64_mul(i64min, 1, out));
    BOOST_CHECK_EQUAL(out, i64min);

    BOOST_CHECK(sup::checked_i64_add(i64max - 1, 1, out));
    BOOST_CHECK_EQUAL(out, i64max);
    BOOST_CHECK(!sup::checked_i64_add(i64max, 1, out));
    BOOST_CHECK(sup::checked_i64_add(i64min + 1, -1, out));
    BOOST_CHECK_EQUAL(out, i64min);
    BOOST_CHECK(!sup::checked_i64_add(i64min, -1, out));

    BOOST_CHECK(sup::checked_i64_sub(i64min + 1, 1, out));
    BOOST_CHECK_EQUAL(out, i64min);
    BOOST_CHECK(!sup::checked_i64_sub(i64min, 1, out));
    BOOST_CHECK(!sup::checked_i64_sub(i64max, -1, out));
}

BOOST_AUTO_TEST_CASE(test_floor_div_all_sign_quadrants)
{
    // Truncation towards zero would give 3 / -3 / -3 / 3 here; floor division
    // must round towards negative infinity.
    BOOST_CHECK_EQUAL(sup::floor_div(7, 2), int64_t(3));
    BOOST_CHECK_EQUAL(sup::floor_div(-7, 2), int64_t(-4));
    BOOST_CHECK_EQUAL(sup::floor_div(7, -2), int64_t(-4));
    BOOST_CHECK_EQUAL(sup::floor_div(-7, -2), int64_t(3));

    // Exact divisions are unchanged by either rounding rule.
    BOOST_CHECK_EQUAL(sup::floor_div(6, 3), int64_t(2));
    BOOST_CHECK_EQUAL(sup::floor_div(-6, 3), int64_t(-2));
    BOOST_CHECK_EQUAL(sup::floor_div(0, -5), int64_t(0));
}

BOOST_AUTO_TEST_CASE(test_is_finite_complex)
{
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();

    BOOST_CHECK(sup::is_finite_complex(std::complex<float>(1.0f, -2.0f)));
    BOOST_CHECK(!sup::is_finite_complex(std::complex<float>(nan, 0.0f)));
    BOOST_CHECK(!sup::is_finite_complex(std::complex<float>(0.0f, nan)));
    BOOST_CHECK(!sup::is_finite_complex(std::complex<float>(inf, 1.0f)));

    const double dnan = std::numeric_limits<double>::quiet_NaN();
    const double dinf = std::numeric_limits<double>::infinity();
    BOOST_CHECK(sup::is_finite_complex(std::complex<double>(3.0, 4.0)));
    BOOST_CHECK(!sup::is_finite_complex(std::complex<double>(dnan, 0.0)));
    BOOST_CHECK(!sup::is_finite_complex(std::complex<double>(0.0, -dinf)));
}

BOOST_AUTO_TEST_CASE(test_parse_double_strict)
{
    double v = 0.0;

    BOOST_CHECK(sup::parse_double("1.5", v));
    BOOST_CHECK_EQUAL(v, 1.5);
    BOOST_CHECK(sup::parse_double("-2.25e3", v));
    BOOST_CHECK_EQUAL(v, -2250.0);

    BOOST_CHECK(!sup::parse_double("", v));
    BOOST_CHECK(!sup::parse_double("1.5x", v));
    BOOST_CHECK(!sup::parse_double("1.5 ", v));
    BOOST_CHECK(!sup::parse_double("nan", v));
    BOOST_CHECK(!sup::parse_double("inf", v));
    BOOST_CHECK(!sup::parse_double("1e999", v));
}

BOOST_AUTO_TEST_CASE(test_parse_u64_strict)
{
    uint64_t v = 0;

    BOOST_CHECK(sup::parse_u64("42", v));
    BOOST_CHECK_EQUAL(v, uint64_t(42));
    BOOST_CHECK(sup::parse_u64("18446744073709551615", v));
    BOOST_CHECK_EQUAL(v, std::numeric_limits<uint64_t>::max());

    BOOST_CHECK(!sup::parse_u64("", v));
    BOOST_CHECK(!sup::parse_u64("-1", v));
    BOOST_CHECK(!sup::parse_u64("18446744073709551616", v));
    BOOST_CHECK(!sup::parse_u64("12x", v));
    BOOST_CHECK(!sup::parse_u64("42 ", v));
}

BOOST_AUTO_TEST_CASE(test_parse_i64_strict)
{
    int64_t v = 0;

    BOOST_CHECK(sup::parse_i64("-9223372036854775808", v));
    BOOST_CHECK_EQUAL(v, std::numeric_limits<int64_t>::min());
    BOOST_CHECK(sup::parse_i64("9223372036854775807", v));
    BOOST_CHECK_EQUAL(v, std::numeric_limits<int64_t>::max());

    BOOST_CHECK(!sup::parse_i64("", v));
    BOOST_CHECK(!sup::parse_i64("9223372036854775808", v));
    BOOST_CHECK(!sup::parse_i64("12a", v));
    BOOST_CHECK(!sup::parse_i64("-", v));
}

BOOST_AUTO_TEST_CASE(test_split_csv_trims_and_skips_empty)
{
    const auto trimmed = sup::split_csv("9, 10 ,11");
    BOOST_REQUIRE_EQUAL(trimmed.size(), size_t(3));
    BOOST_CHECK_EQUAL(trimmed[0], "9");
    BOOST_CHECK_EQUAL(trimmed[1], "10");
    BOOST_CHECK_EQUAL(trimmed[2], "11");

    const auto sparse = sup::split_csv("a,,b,");
    BOOST_REQUIRE_EQUAL(sparse.size(), size_t(2));
    BOOST_CHECK_EQUAL(sparse[0], "a");
    BOOST_CHECK_EQUAL(sparse[1], "b");

    BOOST_CHECK(sup::split_csv("").empty());
    BOOST_CHECK(sup::split_csv(" , ").empty());
}

BOOST_AUTO_TEST_CASE(test_parse_hex_bytes)
{
    std::vector<uint8_t> bytes;
    std::string error;

    BOOST_REQUIRE(sup::parse_hex_bytes("AA BB", bytes, error));
    BOOST_REQUIRE_EQUAL(bytes.size(), size_t(2));
    BOOST_CHECK_EQUAL(bytes[0], uint8_t(0xAA));
    BOOST_CHECK_EQUAL(bytes[1], uint8_t(0xBB));

    BOOST_REQUIRE(sup::parse_hex_bytes("aa:bb-cc", bytes, error));
    BOOST_REQUIRE_EQUAL(bytes.size(), size_t(3));
    BOOST_CHECK_EQUAL(bytes[2], uint8_t(0xCC));

    error.clear();
    BOOST_CHECK(!sup::parse_hex_bytes("ABC", bytes, error));
    BOOST_CHECK(!error.empty());

    error.clear();
    BOOST_CHECK(!sup::parse_hex_bytes("ZZ", bytes, error));
    BOOST_CHECK(!error.empty());

    BOOST_REQUIRE(sup::parse_hex_bytes("", bytes, error));
    BOOST_CHECK(bytes.empty());
}

BOOST_AUTO_TEST_CASE(test_json_escape)
{
    BOOST_CHECK_EQUAL(sup::json_escape("a\"b\\c"), "a\\\"b\\\\c");
    BOOST_CHECK_EQUAL(sup::json_escape("line\nnext"), "line\\nnext");
    BOOST_CHECK_EQUAL(sup::json_escape("tab\there"), "tab\\there");

    std::string controls;
    controls.push_back('\b');
    controls.push_back('\f');
    controls.push_back('\r');
    BOOST_CHECK_EQUAL(sup::json_escape(controls), "\\b\\f\\r");

    std::string low;
    low.push_back('\x01');
    BOOST_CHECK_EQUAL(sup::json_escape(low), "\\u0001");

    BOOST_CHECK_EQUAL(sup::json_escape("plain"), "plain");
}

BOOST_AUTO_TEST_SUITE_END()
