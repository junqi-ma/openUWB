/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Pure command-line text helpers shared by the apps: strict numeric parsing,
 * CSV splitting and JSON string escaping.  They used to be copied into each
 * CLI translation unit; the definitions here are the union of those copies
 * with the stricter failure modes the plan called for (overflow rejection,
 * empty-segment skipping).
 *
 * Header-only, standard C++17 only.  No I/O, no global state and no
 * exceptions escape: every numeric parser returns an explicit bool.
 */

#pragma once

#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <string>
#include <string_view>
#include <vector>

namespace openuwb {
namespace support {

namespace detail {

constexpr std::string_view kAsciiSpace = " \t\n\v\f\r";

} // namespace detail

/// Strict whole-string decimal double parse.  Rejects an empty string,
/// trailing garbage, an out-of-range exponent and any non-finite result
/// (NaN / +/-Inf are never valid CLI numbers).  Leading whitespace is still
/// accepted by strtod, matching the historical helpers.
inline bool parse_double(std::string_view text, double& out) noexcept
{
    if (text.empty())
        return false;
    const std::string tmp(text);
    errno = 0;
    char* end = nullptr;
    const double v = std::strtod(tmp.c_str(), &end);
    if (end == nullptr || end == tmp.c_str() || *end != '\0')
        return false;
    if (errno == ERANGE || !std::isfinite(v))
        return false;
    out = v;
    return true;
}

/// Strict whole-string decimal unsigned parse.  Rejects an empty string, an
/// explicit '-' sign (strtoull would wrap it), trailing characters and
/// ERANGE overflow.
inline bool parse_u64(std::string_view text, uint64_t& out) noexcept
{
    if (text.empty())
        return false;
    const size_t first = text.find_first_not_of(detail::kAsciiSpace);
    if (first == std::string_view::npos || text[first] == '-')
        return false;
    const std::string tmp(text);
    errno = 0;
    char* end = nullptr;
    const unsigned long long v = std::strtoull(tmp.c_str(), &end, 10);
    if (end == nullptr || end == tmp.c_str() || *end != '\0')
        return false;
    if (errno == ERANGE)
        return false;
    out = static_cast<uint64_t>(v);
    return true;
}

/// Strict whole-string decimal signed parse.  Rejects an empty string,
/// trailing characters and ERANGE overflow.
inline bool parse_i64(std::string_view text, int64_t& out) noexcept
{
    if (text.empty())
        return false;
    const std::string tmp(text);
    errno = 0;
    char* end = nullptr;
    const long long v = std::strtoll(tmp.c_str(), &end, 10);
    if (end == nullptr || end == tmp.c_str() || *end != '\0')
        return false;
    if (errno == ERANGE)
        return false;
    out = static_cast<int64_t>(v);
    return true;
}

/// Split on ',' and trim ASCII whitespace from both ends of every segment.
/// Empty segments ("" / "a,,b" / trailing comma) are skipped.  The returned
/// strings are always trimmed.
inline std::vector<std::string> split_csv(std::string_view text)
{
    std::vector<std::string> out;
    size_t start = 0;
    for (;;) {
        const size_t comma = text.find(',', start);
        const size_t end =
            comma == std::string_view::npos ? text.size() : comma;
        const std::string_view seg = text.substr(start, end - start);
        const size_t b = seg.find_first_not_of(detail::kAsciiSpace);
        if (b != std::string_view::npos) {
            const size_t e = seg.find_last_not_of(detail::kAsciiSpace);
            out.emplace_back(seg.substr(b, e - b + 1));
        }
        if (comma == std::string_view::npos)
            break;
        start = comma + 1;
    }
    return out;
}

namespace detail {

inline int hex_nibble(char c) noexcept
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    return -1;
}

} // namespace detail

/// Parse an even-length hex byte string.  ' ', ':' and '-' separators are
/// ignored (the historical --psdu-hex contract); any other non-hex character
/// or an odd digit count fails with a message in `error`.
inline bool parse_hex_bytes(std::string_view hex, std::vector<uint8_t>& out,
                            std::string& error)
{
    std::string clean;
    clean.reserve(hex.size());
    for (char c : hex) {
        if (c == ' ' || c == ':' || c == '-')
            continue;
        clean.push_back(c);
    }
    if (clean.size() % 2 != 0) {
        error = "--psdu-hex must have an even number of hex digits";
        return false;
    }
    out.clear();
    for (size_t i = 0; i < clean.size(); i += 2) {
        const int hi = detail::hex_nibble(clean[i]);
        const int lo = detail::hex_nibble(clean[i + 1]);
        if (hi < 0 || lo < 0) {
            error = "invalid hex byte in --psdu-hex: " + clean.substr(i, 2);
            return false;
        }
        out.push_back(static_cast<uint8_t>((hi << 4) | lo));
    }
    return true;
}

/// Escape `text` for a JSON string body (the surrounding quotes are NOT
/// added).  The double quote and the backslash are escaped, the control
/// characters use their short JSON escapes, and any remaining byte below
/// 0x20 becomes \u00XX.
inline std::string json_escape(std::string_view text)
{
    std::string out;
    out.reserve(text.size() + 8);
    for (char c : text) {
        switch (c) {
        case '"':
            out += "\\\"";
            break;
        case '\\':
            out += "\\\\";
            break;
        case '\b':
            out += "\\b";
            break;
        case '\f':
            out += "\\f";
            break;
        case '\n':
            out += "\\n";
            break;
        case '\r':
            out += "\\r";
            break;
        case '\t':
            out += "\\t";
            break;
        default:
            if (static_cast<unsigned char>(c) < 0x20) {
                static constexpr char kHex[] = "0123456789abcdef";
                const unsigned u =
                    static_cast<unsigned>(static_cast<unsigned char>(c));
                out += "\\u00";
                out += kHex[(u >> 4) & 0xf];
                out += kHex[u & 0xf];
            } else {
                out += c;
            }
        }
    }
    return out;
}

} // namespace support
} // namespace openuwb
