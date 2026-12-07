/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Monostatic-radar integrator at 998.4 MS/s:
 *   RX window + predicted SFD
 *     → if use_predicted_timing: skip SFD/timing gates
 *     → else search_sfd → refine_sync_origin
 *     → estimate_radar_cir at predicted SYNC origin
 *     → CIR success ? Ok (raw+norm taps) : CirFailed
 *
 * Failure: tap_count=0. Do not return seed-only CIR. Failed-stage sample
 * indices stay -1. Do not copy predicted SFD/origin into success fields.
 *
 * sfd_search_margin=64 is a software default, not a hardware freeze.
 * peak_tap is argmax(|raw|) on the estimateCir grid, not physical zero range.
 *
 * HOT PATH (radar_cir_one): no heap allocation / no vector growth.
 *
 * Implementation lives in lib/sensing/radar_cir_core.cc.
 */

#pragma once

#include <openuwb/support/api.h>
#include <openuwb/sensing/radar_sfd_core.h>
#include <openuwb/sensing/radar_timing_core.h>
#include <openuwb/sensing/radar_cir_estimator.h>
#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/phy/hrp/rx/demod_config.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

namespace openuwb {
namespace sensing {

enum class RadarCirStatus : uint8_t {
    Ok = 0,
    SfdFailed = 1,
    TimingFailed = 2,
    CirFailed = 3,
    InvalidInput = 4
};

struct RadarCirConfig {
    size_t code_index = 9;
    size_t sync_repetitions = 64;
    size_t samples_per_symbol = 1016;
    const char* sfd_mode = "4z2";
    uint32_t tx_profile_id = 0;     // 0 = unspecified; nonzero must match prepare
    int64_t sfd_search_margin = 64; // software default; NOT a hardware freeze
    int64_t sync_refine_margin = 8;
    float sfd_threshold = 0.3f;
    float sync_refine_threshold = 0.3f;
    size_t cir_pre = 16;
    size_t cir_post = 100;
    size_t cir_skip_initial = 10;
    size_t cir_repetitions = 54; // used as min(this, reps-skip)
    // Timed monostatic TX/RX: SFD is a constant offset from the scheduled
    // echo.  When true, do not search SFD or refine SYNC; CIR uses the
    // predicted origin.  Default false keeps the communication-style gate.
    bool use_predicted_timing = false;
};

// Immutable identity captured at prepare(). radar_cir_one rejects any
// runtime config that disagrees with this profile.
struct PreparedRadarProfile {
    bool ready = false;
    size_t code_index = 0;
    char sfd_mode[16] = {};
    size_t n_sfd_symbols = 0;
    size_t sync_repetitions = 0;
    size_t samples_per_symbol = 0;
    uint32_t tx_profile_id = 0;
    size_t max_pre = 0;
    size_t max_post = 0;
};

struct RadarCirResult {
    RadarCirStatus status = RadarCirStatus::InvalidInput;
    int64_t sfd_start_sample = -1;         // RX-detected SFD; -1 if SFD failed
    int64_t preamble_start_sample = -1;    // RX-refined SYNC origin; -1 if timing failed
    int64_t cir_origin_sample = -1;        // TX-time origin used as CIR delay axis
    int64_t predicted_sfd_start = -1;
    float sfd_metric = 0.f;
    float sync_metric = 0.f;
    size_t tap_count = 0;
    size_t peak_tap = 0;
    float peak_abs = 0.f;
    float raw_l2_norm = 0.f;
    size_t valid_repetitions = 0;
};

struct RadarCirCoreScratch {
    RadarSfdScratch sfd;
    RadarCirScratch cir;
    std::vector<std::complex<float>> sync_template; // L2-normalized, length sps
    PreparedRadarProfile prepared;
};

namespace detail {

inline bool radar_sfd_mode_known(const char* sfd_mode)
{
    if (!sfd_mode || sfd_mode[0] == '\0')
        return false;
    return std::strcmp(sfd_mode, "4z2") == 0 ||
           std::strcmp(sfd_mode, "4z1") == 0 ||
           std::strcmp(sfd_mode, "4z3") == 0 ||
           std::strcmp(sfd_mode, "4z4") == 0 ||
           std::strcmp(sfd_mode, "decawave") == 0 ||
           std::strcmp(sfd_mode, "ieee") == 0;
}

inline void reset_radar_cir_core_scratch(RadarCirCoreScratch& scratch)
{
    scratch.sfd = RadarSfdScratch{};
    scratch.cir = RadarCirScratch{};
    scratch.sync_template.clear();
    scratch.prepared = PreparedRadarProfile{};
}

inline bool finite_positive(float x)
{
    return std::isfinite(x) && (x > 0.0f);
}

inline bool copy_sfd_mode(const char* src, char* dst, size_t dst_len)
{
    if (!src || !dst || dst_len == 0)
        return false;
    size_t n = 0;
    while (src[n] != '\0') {
        if (n + 1 >= dst_len)
            return false;
        ++n;
    }
    for (size_t i = 0; i < n; ++i)
        dst[i] = src[i];
    dst[n] = '\0';
    return true;
}

inline bool profile_matches(const PreparedRadarProfile& p,
                            const RadarCirConfig& cfg)
{
    if (!p.ready || !cfg.sfd_mode)
        return false;
    if (p.code_index != cfg.code_index)
        return false;
    if (p.sync_repetitions != cfg.sync_repetitions)
        return false;
    if (p.samples_per_symbol != cfg.samples_per_symbol)
        return false;
    if (std::strcmp(p.sfd_mode, cfg.sfd_mode) != 0)
        return false;
    if (p.tx_profile_id != cfg.tx_profile_id)
        return false;
    if (cfg.cir_pre > p.max_pre || cfg.cir_post > p.max_post)
        return false;
    return true;
}

inline void zero_cir_taps(RadarCirScratch& cir)
{
    if (!cir.raw_taps.empty())
        std::fill(cir.raw_taps.begin(), cir.raw_taps.end(),
                  std::complex<float>(0.f, 0.f));
    if (!cir.norm_taps.empty())
        std::fill(cir.norm_taps.begin(), cir.norm_taps.end(),
                  std::complex<float>(0.f, 0.f));
}

} // namespace detail

// May allocate. Call at init / when the TX packet profile changes.
// Identity (code, SFD, SYNC length, sps, tx_profile_id) is frozen here;
// radar_cir_one rejects any runtime config that disagrees.
UWB_API bool prepare_radar_cir_core(const RadarCirConfig& cfg,
                                    const std::complex<float>* sync_pulse_shaped,
                                    size_t sync_len,
                                    size_t max_pre,
                                    size_t max_post,
                                    RadarCirCoreScratch& scratch);

// HOT PATH: no heap alloc / no vector growth.
UWB_API bool radar_cir_one(const std::complex<float>* rx,
                           size_t n,
                           int64_t predicted_sfd_start,
                           const RadarCirConfig& cfg,
                           RadarCirCoreScratch& scratch,
                           RadarCirResult& out);

UWB_API openuwb::cir::CirRecord make_cir_record(
    const RadarCirResult& res,
    const RadarCirScratch& scratch,
    size_t pre_samples,
    size_t post_samples,
    int64_t cir_axis_origin,
    uint64_t seq_id = 0,
    openuwb::cir::CirSourceMode mode = openuwb::cir::CirSourceMode::MonostaticRadar) noexcept;

} // namespace sensing
} // namespace openuwb
