/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <openuwb/runtime/core/resource_locator.h>

#include <openuwb/support/sample_rate.h>

#include <cstdlib>
#include <fstream>

namespace openuwb {
namespace runtime {

namespace {

bool file_exists(const std::string& path)
{
    std::ifstream f(path, std::ios::binary);
    return static_cast<bool>(f);
}

std::vector<std::string> search_roots(const std::string& explicit_dir)
{
    std::vector<std::string> roots;
    if (!explicit_dir.empty())
        roots.push_back(explicit_dir);
    if (const char* env = std::getenv("UWB_RESOURCE_DIR")) {
        if (*env)
            roots.push_back(env);
    }
    if (const char* env = std::getenv("UWB_TESTDATA_DIR")) {
        if (*env)
            roots.push_back(env);
    }
#ifdef UWB_INSTALL_RESOURCE_DIR
    roots.push_back(UWB_INSTALL_RESOURCE_DIR);
#endif
#ifdef UWB_SOURCE_DATA_DIR
    roots.push_back(UWB_SOURCE_DATA_DIR);
#endif
#ifdef UWB_TESTDATA_DIR
    roots.push_back(UWB_TESTDATA_DIR);
#endif
    roots.push_back("data");
    roots.push_back("../data");
    roots.push_back("../../data");
    roots.push_back("../../../data");
    roots.push_back("testdata");
    roots.push_back("../testdata");
    roots.push_back("../../testdata");
    roots.push_back("../../../testdata");
    return roots;
}

} // namespace

std::string resolve_resource_file(
    const std::vector<std::string>& relative_candidates,
    const std::string& explicit_dir)
{
    // An explicit path to an existing file wins outright.
    for (const auto& rel : relative_candidates) {
        if (!rel.empty() && file_exists(rel))
            return rel;
    }
    for (const auto& root : search_roots(explicit_dir)) {
        for (const auto& rel : relative_candidates) {
            const std::string cand = root + "/" + rel;
            if (file_exists(cand))
                return cand;
        }
    }
    return {};
}

std::string resolve_tx_resampler_taps(double native_rate_hz,
                                      const std::string& explicit_dir)
{
    const bool cg400 = support::rate_matches_strict(
        support::kNativeRate491p52MHz, native_rate_hz,
        support::kUhdReadbackRateRelTol);
    const std::string fname = cg400 ? "tx_32_65.f32" : "tx_48_65.f32";
    return resolve_resource_file(
        { "resampler_tx/" + fname, "twr/m2a/taps/" + fname, fname },
        explicit_dir);
}

std::string resolve_rx_resampler_taps(double native_rate_hz,
                                      const std::string& profile,
                                      const std::string& explicit_dir)
{
    const bool cg400 = support::rate_matches_strict(
        support::kNativeRate491p52MHz, native_rate_hz,
        support::kUhdReadbackRateRelTol);
    const std::string dir = cg400 ? "resampler_65_32" : "resampler_65_48";
    const std::string prof = profile.empty() ? "eq16" : profile;
    return resolve_resource_file(
        { dir + "/taps_" + prof + ".txt",
          dir + "/taps_quality_minorder.txt",
          dir + "/taps_quality.txt" },
        explicit_dir);
}

} // namespace runtime
} // namespace openuwb
