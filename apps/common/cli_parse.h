/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Shared CLI parsing helpers for the main apps.  The strict primitives live in
 * <openuwb/support/parse.h>; this header adds the argv null guard, size_t
 * narrowing/range checks and the two call styles the apps use:
 *   - bool-returning helpers (tx/radar) that keep a free-form `error` string;
 *   - require_* helpers (rx) that throw std::runtime_error with a stable
 *     "invalid ..." message for the top-level `run_app_main` handler.
 */

#pragma once

#include <openuwb/support/parse.h>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace openuwb {
namespace apps {

namespace cli_detail {

inline std::string text_or_null(const char* text)
{
    return text != nullptr ? std::string(text) : std::string("(null)");
}

} // namespace cli_detail

/// Strict double parse with an argv null guard.
inline bool cli_parse_double(const char* text, double& out)
{
    return text != nullptr && openuwb::support::parse_double(text, out);
}

/// Strict unsigned parse with an argv null guard.
inline bool cli_parse_u64(const char* text, uint64_t& out)
{
    return text != nullptr && openuwb::support::parse_u64(text, out);
}

/// Strict signed parse with an argv null guard.
inline bool cli_parse_i64(const char* text, int64_t& out)
{
    return text != nullptr && openuwb::support::parse_i64(text, out);
}

/// Strict size_t parse: rejects a sign and anything above SIZE_MAX.
inline bool cli_parse_size(const char* text, size_t& out)
{
    uint64_t value = 0;
    if (!cli_parse_u64(text, value) ||
        value > static_cast<uint64_t>(std::numeric_limits<size_t>::max())) {
        return false;
    }
    out = static_cast<size_t>(value);
    return true;
}

/// Number parse for the throwing (rx) call style.
inline double cli_require_double(const std::string& key, const char* text)
{
    double value = 0.0;
    if (!cli_parse_double(text, value))
        throw std::runtime_error("invalid number for " + key + ": " +
                                 cli_detail::text_or_null(text));
    return value;
}

/// Unsigned parse for the throwing (rx) call style.
inline uint64_t cli_require_u64(const std::string& key, const char* text)
{
    uint64_t value = 0;
    if (!cli_parse_u64(text, value))
        throw std::runtime_error("invalid integer for " + key + ": " +
                                 cli_detail::text_or_null(text));
    return value;
}

/// Signed parse for the throwing (rx) call style.
inline int64_t cli_require_i64(const std::string& key, const char* text)
{
    int64_t value = 0;
    if (!cli_parse_i64(text, value))
        throw std::runtime_error("invalid integer for " + key + ": " +
                                 cli_detail::text_or_null(text));
    return value;
}

/// size_t parse for the throwing (rx) call style.
inline size_t cli_require_size(const std::string& key, const char* text)
{
    size_t value = 0;
    if (!cli_parse_size(text, value))
        throw std::runtime_error("invalid integer for " + key + ": " +
                                 cli_detail::text_or_null(text));
    return value;
}

/// Parse a comma-separated size_t list, rejecting empty lists and elements
/// outside [lo, hi].  Matches the historical tx `--*-seq` behaviour: the
/// offending token is named in `error`.
inline bool cli_parse_size_list(const std::string& text,
                                std::vector<size_t>& out,
                                std::string& error,
                                size_t lo,
                                size_t hi)
{
    out.clear();
    for (const auto& tok : openuwb::support::split_csv(text)) {
        uint64_t value = 0;
        if (!openuwb::support::parse_u64(tok, value) ||
            value < static_cast<uint64_t>(lo) ||
            value > static_cast<uint64_t>(hi) ||
            value > static_cast<uint64_t>(std::numeric_limits<size_t>::max())) {
            error = "invalid list element: " + tok;
            return false;
        }
        out.push_back(static_cast<size_t>(value));
    }
    if (out.empty()) {
        error = "empty list";
        return false;
    }
    return true;
}

/// Parse a comma-separated double list, rejecting empty lists, non-finite
/// values and (optionally) non-positive values.
inline bool cli_parse_double_list(const std::string& text,
                                  std::vector<double>& out,
                                  std::string& error,
                                  bool require_positive)
{
    out.clear();
    for (const auto& tok : openuwb::support::split_csv(text)) {
        double value = 0.0;
        if (!openuwb::support::parse_double(tok, value) ||
            (require_positive && !(value > 0.0))) {
            error = "invalid list element: " + tok;
            return false;
        }
        out.push_back(value);
    }
    if (out.empty()) {
        error = "empty list";
        return false;
    }
    return true;
}

} // namespace apps
} // namespace openuwb
