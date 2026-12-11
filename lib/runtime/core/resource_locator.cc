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
#if defined(__linux__)
#include <climits>
#include <unistd.h>
#elif defined(__APPLE__)
#include <mach-o/dyld.h>
#include <vector>
#endif

namespace openuwb {
namespace runtime {

namespace {

bool file_exists(const std::string& path)
{
    std::ifstream f(path, std::ios::binary);
    return static_cast<bool>(f);
}

std::string executable_dir()
{
    std::string exe_path;
#if defined(__linux__)
    char buf[PATH_MAX];
    const ssize_t len = ::readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (len > 0) {
        buf[len] = '\0';
        exe_path.assign(buf, static_cast<size_t>(len));
    }
#elif defined(__APPLE__)
    uint32_t size = 0;
    (void)::_NSGetExecutablePath(nullptr, &size);
    if (size > 0) {
        std::vector<char> buf(size);
        if (::_NSGetExecutablePath(buf.data(), &size) == 0)
            exe_path.assign(buf.data());
    }
#endif
    const size_t slash = exe_path.find_last_of('/');
    if (slash == std::string::npos)
        return {};
    if (slash == 0)
        return "/";
    return exe_path.substr(0, slash);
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
    const std::string exe_dir = executable_dir();
    if (!exe_dir.empty()) {
        roots.push_back(exe_dir + "/../share/openuwb");
        roots.push_back(exe_dir + "/share/openuwb");
        roots.push_back(exe_dir + "/data");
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

support::Result<std::string> try_resolve_resource_file(
    const std::vector<std::string>& relative_candidates,
    const std::string& explicit_dir)
{
    // An explicit path to an existing file wins outright.
    for (const auto& rel : relative_candidates) {
        if (!rel.empty() && file_exists(rel))
            return support::Result<std::string>::Ok(rel);
    }
    for (const auto& root : search_roots(explicit_dir)) {
        for (const auto& rel : relative_candidates) {
            const std::string cand = root + "/" + rel;
            if (file_exists(cand))
                return support::Result<std::string>::Ok(cand);
        }
    }
    std::string message = "resource not found";
    if (!relative_candidates.empty())
        message += ": " + relative_candidates.front();
    return support::Result<std::string>::Err(
        support::ErrorCode::ResourceNotFound, message);
}

std::string resolve_resource_file(
    const std::vector<std::string>& relative_candidates,
    const std::string& explicit_dir)
{
    return try_resolve_resource_file(relative_candidates, explicit_dir)
        .value_or(std::string{});
}

support::Result<RxResampler1250TapPaths> try_resolve_rx_resampler_1250_taps(
    const std::string& profile, const std::string& explicit_dir)
{
    using Result = support::Result<RxResampler1250TapPaths>;
    if (profile != "eq16" && profile != "wide")
        return Result::Err(support::ErrorCode::InvalidConfig,
                           "unknown 1250 MS/s RX taps profile: " + profile);

    for (const auto& root : search_roots(explicit_dir)) {
        const auto directory = root + "/resampler_1250_998p4/";
        RxResampler1250TapPaths paths{directory + "stage1_4_5_" + profile + ".f32",
                                      directory + "stage2_624_625.f32"};
        if (file_exists(paths.stage1) && file_exists(paths.stage2))
            return Result::Ok(std::move(paths));
    }
    return Result::Err(support::ErrorCode::ResourceNotFound,
                       "1250 MS/s RX taps pair not found for profile " + profile);
}

support::Result<std::string> try_resolve_tx_resampler_taps(
    double native_rate_hz, const std::string& explicit_dir)
{
    const bool cg400 = support::rate_matches_strict(
        support::kNativeRate491p52MHz, native_rate_hz,
        support::kUhdReadbackRateRelTol);
    const bool cg500 = support::rate_matches_strict(
        support::kNativeRate737p28MHz, native_rate_hz,
        support::kUhdReadbackRateRelTol);
    if (!cg400 && !cg500) {
        return support::Result<std::string>::Err(
            support::ErrorCode::InvalidConfig,
            "unsupported native sample rate for resampler taps: " +
                std::to_string(native_rate_hz) +
                " Hz (expected 491.52 MS/s or 737.28 MS/s)");
    }
    const std::string fname = cg400 ? "tx_32_65.f32" : "tx_48_65.f32";
    return try_resolve_resource_file(
        { "resampler_tx/" + fname, fname }, explicit_dir);
}

std::string resolve_tx_resampler_taps(double native_rate_hz,
                                      const std::string& explicit_dir)
{
    return try_resolve_tx_resampler_taps(native_rate_hz, explicit_dir)
        .value_or(std::string{});
}

support::Result<std::string> try_resolve_rx_resampler_taps(
    double native_rate_hz, const std::string& profile,
    const std::string& explicit_dir, bool allow_fallback)
{
    const bool cg400 = support::rate_matches_strict(
        support::kNativeRate491p52MHz, native_rate_hz,
        support::kUhdReadbackRateRelTol);
    const bool cg500 = support::rate_matches_strict(
        support::kNativeRate737p28MHz, native_rate_hz,
        support::kUhdReadbackRateRelTol);
    if (!cg400 && !cg500) {
        return support::Result<std::string>::Err(
            support::ErrorCode::InvalidConfig,
            "unsupported native sample rate for resampler taps: " +
                std::to_string(native_rate_hz) +
                " Hz (expected 491.52 MS/s or 737.28 MS/s)");
    }
    const std::string dir = cg400 ? "resampler_65_32" : "resampler_65_48";
    const std::string prof = profile.empty() ? "eq16" : profile;

    // Complete operator-facing profile -> file mapping.  Spelling out the
    // legacy names is load-bearing: the old code built
    // "taps_" + profile + ".txt", so `eq16` missed
    // `taps_realtime_eq16.txt` and silently fell back to the quality taps.
    std::string fname;
    if (prof == "quality")
        fname = "taps_quality_minorder.txt";
    else if (prof == "eq32")
        fname = "taps_quality_eq32.txt";
    else if (prof == "realtime")
        fname = "taps_realtime_minorder.txt";
    else if (prof == "eq16")
        fname = "taps_realtime_eq16.txt";
    else if (prof == "ch250_eq16" || prof == "ch250_eq24" ||
             prof == "ch250_eq32" || prof == "ch250_eq48")
        fname = "taps_" + prof + ".txt";

    if (!fname.empty())
        return try_resolve_resource_file({ dir + "/" + fname }, explicit_dir);

    if (!allow_fallback) {
        return support::Result<std::string>::Err(
            support::ErrorCode::InvalidConfig,
            "unknown RX resampler taps profile: " + prof);
    }

    return try_resolve_resource_file(
        { dir + "/taps_" + prof + ".txt",
          dir + "/taps_quality_minorder.txt",
          dir + "/taps_quality.txt" },
        explicit_dir);
}

std::string resolve_rx_resampler_taps(double native_rate_hz,
                                      const std::string& profile,
                                      const std::string& explicit_dir,
                                      bool allow_fallback)
{
    return try_resolve_rx_resampler_taps(native_rate_hz, profile,
                                         explicit_dir, allow_fallback)
        .value_or(std::string{});
}

} // namespace runtime
} // namespace openuwb
