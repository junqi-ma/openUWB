/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Unit tests for openuwb::support::Result<T, Error> (Stage C2): value/error
 * alternatives, factories, value_or fallback, void specialisation, generic
 * error types and Error::with_context layering.
 */

#include <boost/test/unit_test.hpp>

#include <openuwb/support/result.h>

#include <string>
#include <utility>

namespace {

namespace sup = ::openuwb::support;

enum class CustomError { None, BadThing };

} // namespace

BOOST_AUTO_TEST_SUITE(support_result)

BOOST_AUTO_TEST_CASE(test_ok_carries_value)
{
    const auto r = sup::Result<int>::Ok(42);
    BOOST_CHECK(r.has_value());
    BOOST_CHECK(static_cast<bool>(r));
    BOOST_CHECK_EQUAL(r.value(), 42);
    BOOST_CHECK_EQUAL(r.value_or(-1), 42);
}

BOOST_AUTO_TEST_CASE(test_err_carries_code_and_message)
{
    const auto r = sup::Result<int>::Err(sup::ErrorCode::ResourceNotFound,
                                         "taps_realtime_eq16.txt");
    BOOST_CHECK(!r.has_value());
    BOOST_CHECK(!static_cast<bool>(r));
    BOOST_CHECK_EQUAL(r.value_or(-1), -1);
    BOOST_CHECK(r.error().code == sup::ErrorCode::ResourceNotFound);
    BOOST_CHECK_EQUAL(r.error().message, "taps_realtime_eq16.txt");
    BOOST_CHECK_EQUAL(std::string(sup::error_code_name(r.error().code)),
                      "ResourceNotFound");
}

BOOST_AUTO_TEST_CASE(test_err_from_error_object)
{
    const sup::Error e(sup::ErrorCode::InvalidConfig, "bad lead");
    const auto r = sup::Result<std::string>::Err(e);
    BOOST_CHECK(r.error().code == sup::ErrorCode::InvalidConfig);
    BOOST_CHECK_EQUAL(r.value_or("fallback"), "fallback");
}

BOOST_AUTO_TEST_CASE(test_void_result)
{
    const auto ok = sup::Result<void>::Ok();
    BOOST_CHECK(ok.has_value());
    const auto bad = sup::Result<void>::Err(sup::ErrorCode::Timeout, "late");
    BOOST_CHECK(!bad.has_value());
    BOOST_CHECK(bad.error().code == sup::ErrorCode::Timeout);
}

BOOST_AUTO_TEST_CASE(test_with_context_layers_prefixes)
{
    const sup::Error base(sup::ErrorCode::IoError, "cannot open file");
    BOOST_CHECK_EQUAL(base.with_context("").message, "cannot open file");
    const sup::Error ctx = base.with_context("load taps");
    BOOST_CHECK_EQUAL(ctx.message, "load taps: cannot open file");
    BOOST_CHECK(ctx.code == sup::ErrorCode::IoError);
}

BOOST_AUTO_TEST_CASE(test_generic_error_type)
{
    const auto r = sup::Result<int, CustomError>::Err(CustomError::BadThing);
    BOOST_CHECK(!r.has_value());
    BOOST_CHECK(r.error() == CustomError::BadThing);
    auto ok = sup::Result<int, CustomError>::Ok(7);
    BOOST_CHECK_EQUAL(std::move(ok).value(), 7);
}

BOOST_AUTO_TEST_CASE(test_error_code_names_cover_all_codes)
{
    const sup::ErrorCode codes[] = {
        sup::ErrorCode::InvalidArgument, sup::ErrorCode::InvalidConfig,
        sup::ErrorCode::ResourceNotFound, sup::ErrorCode::IoError,
        sup::ErrorCode::DeviceError, sup::ErrorCode::Timeout,
        sup::ErrorCode::Unsupported, sup::ErrorCode::InternalError,
    };
    for (const sup::ErrorCode c : codes) {
        BOOST_CHECK(sup::error_code_name(c) != nullptr);
        BOOST_CHECK(std::string(sup::error_code_name(c)) != "Unknown");
    }
}

BOOST_AUTO_TEST_SUITE_END()
