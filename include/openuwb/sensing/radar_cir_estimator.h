/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Monostatic-radar CIR estimator at 998.4 MS/s.
 *
 * Ports MATLAB +uwbdecoder/estimateCir.m and testdata/uwb_radar
 * local_estimate_cir (0-based).  Input is a known preamble origin; output
 * is complex raw CIR plus L2-normalized CIR.  Not a GNU Radio block.
 *
 * Implementation lives in lib/sensing/radar_cir_estimator.cc.
 */

#pragma once

#include <openuwb/support/api.h>
#include <openuwb/phy/hrp/common/cir_record.h>
#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/phy/hrp/rx/demod_config.h>
#include <openuwb/phy/hrp/common/sync_cir_core.h>
#include <openuwb/dsp/sliding_energy.h>
#include <openuwb/sensing/radar_timing_core.h>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

namespace openuwb {
namespace sensing {

enum class CirStatus : uint8_t { Ok = 0, CirFailed = 1, InvalidInput = 2 };

struct RadarCirEstimate {
    CirStatus status = CirStatus::CirFailed;
    size_t tap_count = 0;
    size_t peak_tap = 0;     // 0-based on CIR grid
    float peak_abs = 0.f;    // |raw| at peak
    float raw_l2_norm = 0.f;
    size_t valid_repetitions = 0;
    size_t first_repetition = 0;
};

struct RadarCirScratch {
    std::vector<std::complex<float>> sampled_code; // 1016
    // Non-zero sampled-code entries in ascending sample order.  HRP codes
    // contain one non-zero chip sample followed by seven exact zeros, so
    // per-repetition CIR must not rescan all 1016 entries for every tap.
    // Prepared once; the hot path only reads these vectors.
    std::vector<size_t> active_code_indices;
    std::vector<std::complex<float>> active_code_values;
    float code_energy = 0.f;
    std::vector<std::complex<float>> avg;          // capacity >= wlen
    std::vector<std::complex<float>> raw_taps;     // capacity >= tap_count
    std::vector<std::complex<float>> norm_taps;    // capacity >= tap_count

    // May allocate. Call from prepare, never from estimate_radar_cir.
    void reserve(size_t code_len, size_t max_taps)
    {
        sampled_code.reserve(code_len);
        active_code_indices.reserve(code_len);
        active_code_values.reserve(code_len);
        const size_t max_wlen = code_len + max_taps - 1;
        avg.reserve(max_wlen);
        raw_taps.reserve(max_taps);
        norm_taps.reserve(max_taps);
    }
};

namespace detail {

inline bool cir_add_overflow(size_t a, size_t b)
{
    return b > std::numeric_limits<size_t>::max() - a;
}

inline void cir_fail(RadarCirEstimate& out, CirStatus status)
{
    out = RadarCirEstimate{};
    out.status = status;
}

inline bool cir_fail_status(RadarCirEstimate& out, CirStatus status)
{
    cir_fail(out, status);
    return false;
}

} // namespace detail

// May allocate. Builds 1016 sampled_code + code_energy; sizes avg/raw/norm for max_pre+max_post.
UWB_API bool prepare_radar_cir_code(const int8_t* hrp_code,
                                    size_t code_len,
                                    size_t max_pre,
                                    size_t max_post,
                                    RadarCirScratch& scratch);

// HOT PATH: no alloc. Taps written to scratch.raw_taps/norm_taps [0, tap_count).
// On failure: out.tap_count=0; do not present leftover taps as a result.
UWB_API bool estimate_radar_cir(const std::complex<float>* rx,
                                size_t n,
                                int64_t preamble_start,
                                size_t samples_per_symbol,
                                size_t pre,
                                size_t post,
                                size_t skip_initial,
                                size_t max_repetitions,
                                size_t preamble_repetitions,
                                RadarCirEstimate& out,
                                RadarCirScratch& scratch);

// HOT PATH: estimate one absolute SYNC repetition without averaging.  This
// shares the prepared code and fixed scratch buffers with estimate_radar_cir;
// callers must consume/copy the taps before the next call.  No allocation or
// vector growth occurs here.
UWB_API bool estimate_radar_cir_repetition(
    const std::complex<float>* rx,
    size_t n,
    int64_t preamble_start,
    size_t samples_per_symbol,
    size_t pre,
    size_t post,
    size_t repetition_index,
    size_t preamble_repetitions,
    RadarCirEstimate& out,
    RadarCirScratch& scratch);

UWB_API openuwb::cir::CirRecord make_cir_record(
    const RadarCirEstimate& est,
    const RadarCirScratch& scratch,
    size_t pre_samples,
    size_t post_samples,
    int64_t cir_axis_origin,
    uint64_t seq_id = 0,
    openuwb::cir::CirSourceMode mode = openuwb::cir::CirSourceMode::MonostaticRadar) noexcept;

} // namespace sensing
} // namespace openuwb
