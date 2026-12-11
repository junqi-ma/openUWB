/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Central resource locator for runtime-layer assets (resampler taps,
 * reference preamble templates, captures).
 *
 * Search order is fixed and shared by every engine:
 *   explicit path / --res-dir
 *   $UWB_RESOURCE_DIR
 *   $UWB_TESTDATA_DIR
 *   compile-time UWB_INSTALL_RESOURCE_DIR
 *   compile-time UWB_SOURCE_DATA_DIR
 *   compile-time UWB_TESTDATA_DIR
 *   ./data, ../data, ... and ./testdata, ../testdata, ...
 *
 * File and environment access is allowed here (runtime layer); the baseband
 * libraries receive the loaded buffers as plain memory.
 */

#pragma once

#include <openuwb/support/api.h>
#include <openuwb/support/result.h>

#include <fstream>
#include <string>
#include <type_traits>
#include <vector>

namespace openuwb {
namespace runtime {

/// Resolve the first existing file among `relative_candidates` under the
/// standard search roots.  Returns an empty string when nothing exists.
UWB_API std::string resolve_resource_file(
    const std::vector<std::string>& relative_candidates,
    const std::string& explicit_dir = std::string());

/// Result-returning form of `resolve_resource_file`: ResourceNotFound when
/// no candidate exists under any search root (the empty-string sentinel of
/// the legacy form cannot distinguish "missing" from other failures).
UWB_API support::Result<std::string> try_resolve_resource_file(
    const std::vector<std::string>& relative_candidates,
    const std::string& explicit_dir = std::string());

/// TX resampler taps (48/65 for 737.28 MS/s, 32/65 for 491.52 MS/s).
UWB_API std::string resolve_tx_resampler_taps(
    double native_rate_hz, const std::string& explicit_dir = std::string());

/// Result-returning form of `resolve_tx_resampler_taps`.
UWB_API support::Result<std::string> try_resolve_tx_resampler_taps(
    double native_rate_hz, const std::string& explicit_dir = std::string());

/// RX resampler taps for the 65/48 (or 65/32) kernel.  `profile` names the
/// taps set (default "eq16"); the complete operator-facing mapping is
/// `quality`, `eq32`, `realtime`, `eq16` and `ch250_eq16/24/32/48`.
///
/// `allow_fallback == true` keeps the historical behaviour for unknown
/// profiles: try `taps_<profile>.txt`, then `taps_quality_minorder.txt` /
/// `taps_quality.txt`.  `allow_fallback == false` is fail-closed: an unknown
/// profile resolves to an empty string instead of silently using a different
/// tap set.
UWB_API std::string resolve_rx_resampler_taps(
    double native_rate_hz, const std::string& profile = "eq16",
    const std::string& explicit_dir = std::string(),
    bool allow_fallback = true);

/// Result-returning form of `resolve_rx_resampler_taps`.  Distinguishes the
/// two legacy empty-string causes: an unknown profile with
/// `allow_fallback == false` is InvalidConfig; anything the fallback search
/// still cannot find is ResourceNotFound.
UWB_API support::Result<std::string> try_resolve_rx_resampler_taps(
    double native_rate_hz, const std::string& profile = "eq16",
    const std::string& explicit_dir = std::string(),
    bool allow_fallback = true);

struct RxResampler1250TapPaths {
    std::string stage1;
    std::string stage2;
};

/// Resolve both offline RX filters under the same resource root.
UWB_API support::Result<RxResampler1250TapPaths> try_resolve_rx_resampler_1250_taps(
    const std::string& profile = "eq16", const std::string& explicit_dir = {});

/// Read a whole binary file into a typed vector.  Rejects empty files and
/// sizes that are not a multiple of sizeof(T).
template <typename T>
bool load_binary_vector(const std::string& path, std::vector<T>& out,
                        std::string& error)
{
    static_assert(std::is_trivially_copyable<T>::value,
                  "load_binary_vector requires a trivially copyable type");
    out.clear();
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) {
        error = "cannot open resource file: " + path;
        return false;
    }
    const auto bytes = f.tellg();
    if (bytes <= 0 || static_cast<size_t>(bytes) % sizeof(T) != 0) {
        error = "invalid resource file size: " + path;
        return false;
    }
    out.resize(static_cast<size_t>(bytes) / sizeof(T));
    f.seekg(0);
    if (!f.read(reinterpret_cast<char*>(out.data()), bytes)) {
        error = "failed reading resource file: " + path;
        out.clear();
        return false;
    }
    return true;
}

/// Result-returning form of `load_binary_vector`: IoError carries the same
/// message the legacy overload writes into its `error` out-parameter.
template <typename T>
support::Result<std::vector<T>> try_load_binary_vector(
    const std::string& path)
{
    static_assert(std::is_trivially_copyable<T>::value,
                  "try_load_binary_vector requires a trivially copyable type");
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) {
        return support::Result<std::vector<T>>::Err(
            support::ErrorCode::IoError,
            "cannot open resource file: " + path);
    }
    const auto bytes = f.tellg();
    if (bytes <= 0 || static_cast<size_t>(bytes) % sizeof(T) != 0) {
        return support::Result<std::vector<T>>::Err(
            support::ErrorCode::IoError,
            "invalid resource file size: " + path);
    }
    std::vector<T> out(static_cast<size_t>(bytes) / sizeof(T));
    f.seekg(0);
    if (!f.read(reinterpret_cast<char*>(out.data()), bytes)) {
        return support::Result<std::vector<T>>::Err(
            support::ErrorCode::IoError,
            "failed reading resource file: " + path);
    }
    return support::Result<std::vector<T>>::Ok(std::move(out));
}

} // namespace runtime
} // namespace openuwb
