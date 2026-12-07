/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Header-only monostatic-radar CIR estimator at 998.4 MS/s.
 *
 * Ports MATLAB +uwbdecoder/estimateCir.m and testdata/uwb_radar
 * local_estimate_cir (0-based).  Input is a known preamble origin; output
 * is complex raw CIR plus L2-normalized CIR.  Not a GNU Radio block.
 */

#pragma once

#include <openuwb/phy/hrp/common/cir_record.h>
#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/phy/hrp/rx/demod_config.h>
#include <openuwb/phy/hrp/common/sync_cir_core.h>
#include <openuwb/dsp/sliding_energy.h>
#include <openuwb/sensing/radar_timing_core.h>

#include <algorithm>
#include <cmath>
#include <complex>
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
inline bool prepare_radar_cir_code(const int8_t* hrp_code,
                                   size_t code_len,
                                   size_t max_pre,
                                   size_t max_post,
                                   RadarCirScratch& scratch)
{
    scratch.sampled_code.clear();
    scratch.active_code_indices.clear();
    scratch.active_code_values.clear();
    scratch.code_energy = 0.f;

    if (!hrp_code || code_len == 0)
        return false;
    if (openuwb::hrp::kHrpSpreadingFactor > 0 &&
        code_len > std::numeric_limits<size_t>::max() / openuwb::hrp::kHrpSpreadingFactor)
        return false;
    if (detail::cir_add_overflow(max_pre, max_post))
        return false;

    const std::vector<int8_t> spread =
        openuwb::hrp::BuildSampledCode(hrp_code, code_len);
    if (spread.empty())
        return false;
    if (openuwb::hrp::kHrpSamplesPerChip > 0 &&
        spread.size() >
            std::numeric_limits<size_t>::max() / openuwb::hrp::kHrpSamplesPerChip)
        return false;

    const size_t sampled_len = spread.size() * openuwb::hrp::kHrpSamplesPerChip;
    const size_t max_taps = max_pre + max_post;
    size_t max_wlen = 0;
    if (max_taps == 0) {
        if (sampled_len == 0)
            return false;
        max_wlen = sampled_len - 1;
    } else {
        if (sampled_len > std::numeric_limits<size_t>::max() - (max_taps - 1))
            return false;
        max_wlen = sampled_len + max_taps - 1;
    }

    scratch.reserve(sampled_len, max_taps);
    scratch.sampled_code.assign(sampled_len, std::complex<float>(0.f, 0.f));
    for (size_t j = 0; j < spread.size(); ++j) {
        const float v = static_cast<float>(spread[j]);
        if (!std::isfinite(v)) {
            scratch.sampled_code.clear();
            scratch.code_energy = 0.f;
            return false;
        }
        scratch.sampled_code[j * openuwb::hrp::kHrpSamplesPerChip] =
            std::complex<float>(v, 0.f);
    }

    float energy = 0.f;
    for (size_t m = 0; m < sampled_len; ++m) {
        energy += std::norm(scratch.sampled_code[m]);
        if (scratch.sampled_code[m] != std::complex<float>(0.f, 0.f)) {
            scratch.active_code_indices.push_back(m);
            scratch.active_code_values.push_back(scratch.sampled_code[m]);
        }
    }
    if (!(energy > 0.f) || !std::isfinite(energy)) {
        scratch.sampled_code.clear();
        scratch.active_code_indices.clear();
        scratch.active_code_values.clear();
        scratch.code_energy = 0.f;
        return false;
    }
    scratch.code_energy = energy;

    scratch.avg.assign(max_wlen, std::complex<float>(0.f, 0.f));
    scratch.raw_taps.assign(max_taps, std::complex<float>(0.f, 0.f));
    scratch.norm_taps.assign(max_taps, std::complex<float>(0.f, 0.f));
    return true;
}

// HOT PATH: no alloc. Taps written to scratch.raw_taps/norm_taps [0, tap_count).
// On failure: out.tap_count=0; do not present leftover taps as a result.
inline bool estimate_radar_cir(const std::complex<float>* rx,
                               size_t n,
                               int64_t preamble_start,
                               size_t samples_per_symbol,
                               size_t pre,
                               size_t post,
                               size_t skip_initial,
                               size_t max_repetitions,
                               size_t preamble_repetitions,
                               RadarCirEstimate& out,
                               RadarCirScratch& scratch)
{
    detail::cir_fail(out, CirStatus::InvalidInput);

    if (!rx || n == 0 || preamble_start < 0 || samples_per_symbol == 0 ||
        scratch.sampled_code.empty() || !(scratch.code_energy > 0.f) ||
        !std::isfinite(scratch.code_energy) ||
        scratch.active_code_indices.empty() ||
        scratch.active_code_indices.size() != scratch.active_code_values.size())
        return false;
    if (detail::cir_add_overflow(pre, post))
        return false;

    const size_t tap_count = pre + post;
    if (tap_count == 0 ||
        tap_count > scratch.raw_taps.size() ||
        tap_count > scratch.norm_taps.size() ||
        tap_count > scratch.raw_taps.capacity() ||
        tap_count > scratch.norm_taps.capacity())
        return false;

    const size_t code_len = scratch.sampled_code.size();
    if (code_len > std::numeric_limits<size_t>::max() - (tap_count - 1))
        return false;
    const size_t wlen = code_len + tap_count - 1;
    if (wlen > scratch.avg.size() || wlen > scratch.avg.capacity())
        return false;

    if (skip_initial >= preamble_repetitions || max_repetitions == 0)
        return false;

    openuwb::cir::SyncCirRequest req;
    req.cir_axis_origin = preamble_start;
    req.samples_per_symbol = static_cast<double>(samples_per_symbol);
    req.total_repetitions = preamble_repetitions;
    req.skip_initial = skip_initial;
    req.max_repetitions = max_repetitions;
    req.pre = pre;
    req.post = post;
    req.single_repetition = false;

    openuwb::cir::SyncCirCodeView cview;
    cview.sampled_code_len = code_len;
    cview.active_code_indices = scratch.active_code_indices.data();
    cview.active_code_values = scratch.active_code_values.data();
    cview.active_count = scratch.active_code_indices.size();
    cview.code_energy = scratch.code_energy;

    openuwb::cir::SyncCirBuffers bufs;
    bufs.avg = scratch.avg.data();
    bufs.avg_cap = scratch.avg.size();
    bufs.raw_taps = scratch.raw_taps.data();
    bufs.raw_cap = scratch.raw_taps.size();
    bufs.norm_taps = scratch.norm_taps.data();
    bufs.norm_cap = scratch.norm_taps.size();

    openuwb::cir::SyncCirOutput sout;
    const bool ok = openuwb::cir::estimate_sync_cir_buffers(
        rx, n, req, cview, bufs, sout);
    if (!ok || sout.status != openuwb::cir::CirStatus::Ok) {
        return detail::cir_fail_status(
            out,
            (sout.status == openuwb::cir::CirStatus::CirFailed)
                ? CirStatus::CirFailed
                : CirStatus::InvalidInput);
    }

    out.status = CirStatus::Ok;
    out.tap_count = sout.tap_count;
    out.peak_tap = sout.peak_tap;
    out.peak_abs = sout.peak_abs;
    out.raw_l2_norm = sout.raw_l2_norm;
    out.valid_repetitions = sout.valid_repetitions;
    out.first_repetition = sout.first_repetition;
    return true;
}

// HOT PATH: estimate one absolute SYNC repetition without averaging.  This
// shares the prepared code and fixed scratch buffers with estimate_radar_cir;
// callers must consume/copy the taps before the next call.  No allocation or
// vector growth occurs here.
inline bool estimate_radar_cir_repetition(
    const std::complex<float>* rx,
    size_t n,
    int64_t preamble_start,
    size_t samples_per_symbol,
    size_t pre,
    size_t post,
    size_t repetition_index,
    size_t preamble_repetitions,
    RadarCirEstimate& out,
    RadarCirScratch& scratch)
{
    detail::cir_fail(out, CirStatus::InvalidInput);
    if (!rx || n == 0 || preamble_start < 0 || samples_per_symbol == 0 ||
        repetition_index >= preamble_repetitions ||
        scratch.sampled_code.empty() || !(scratch.code_energy > 0.f) ||
        !std::isfinite(scratch.code_energy) ||
        scratch.active_code_indices.empty() ||
        scratch.active_code_indices.size() != scratch.active_code_values.size() ||
        detail::cir_add_overflow(pre, post))
        return false;

    const size_t tap_count = pre + post;
    const size_t code_len = scratch.sampled_code.size();
    if (tap_count == 0 || tap_count > scratch.raw_taps.size() ||
        tap_count > scratch.norm_taps.size() ||
        code_len > std::numeric_limits<size_t>::max() - (tap_count - 1))
        return false;

    openuwb::cir::SyncCirRequest req;
    req.cir_axis_origin = preamble_start;
    req.samples_per_symbol = static_cast<double>(samples_per_symbol);
    req.total_repetitions = preamble_repetitions;
    req.pre = pre;
    req.post = post;
    req.single_repetition = true;
    req.repetition_index = repetition_index;

    openuwb::cir::SyncCirCodeView cview;
    cview.sampled_code_len = code_len;
    cview.active_code_indices = scratch.active_code_indices.data();
    cview.active_code_values = scratch.active_code_values.data();
    cview.active_count = scratch.active_code_indices.size();
    cview.code_energy = scratch.code_energy;

    openuwb::cir::SyncCirBuffers bufs;
    bufs.avg = scratch.avg.data();
    bufs.avg_cap = scratch.avg.size();
    bufs.raw_taps = scratch.raw_taps.data();
    bufs.raw_cap = scratch.raw_taps.size();
    bufs.norm_taps = scratch.norm_taps.data();
    bufs.norm_cap = scratch.norm_taps.size();

    openuwb::cir::SyncCirOutput sout;
    const bool ok = openuwb::cir::estimate_sync_cir_buffers(
        rx, n, req, cview, bufs, sout);
    if (!ok || sout.status != openuwb::cir::CirStatus::Ok) {
        return detail::cir_fail_status(
            out,
            (sout.status == openuwb::cir::CirStatus::CirFailed)
                ? CirStatus::CirFailed
                : CirStatus::InvalidInput);
    }

    out.status = CirStatus::Ok;
    out.tap_count = sout.tap_count;
    out.peak_tap = sout.peak_tap;
    out.peak_abs = sout.peak_abs;
    out.raw_l2_norm = sout.raw_l2_norm;
    out.valid_repetitions = sout.valid_repetitions;
    out.first_repetition = sout.first_repetition;
    return true;
}

inline openuwb::cir::CirRecord make_cir_record(
    const RadarCirEstimate& est,
    const RadarCirScratch& scratch,
    size_t pre_samples,
    size_t post_samples,
    int64_t cir_axis_origin,
    uint64_t seq_id = 0,
    openuwb::cir::CirSourceMode mode = openuwb::cir::CirSourceMode::MonostaticRadar) noexcept
{
    openuwb::cir::CirRecord rec;
    rec.source_mode = mode;
    rec.seq_id = seq_id;
    rec.pre_samples = pre_samples;
    rec.post_samples = post_samples;
    rec.cir_axis_origin = cir_axis_origin;
    switch (est.status) {
    case CirStatus::Ok:
        rec.status = openuwb::cir::CirStatus::Ok;
        break;
    case CirStatus::CirFailed:
        rec.status = openuwb::cir::CirStatus::CirFailed;
        break;
    case CirStatus::InvalidInput:
        rec.status = openuwb::cir::CirStatus::InvalidInput;
        break;
    }
    if (est.status == CirStatus::Ok && est.tap_count > 0 &&
        est.tap_count <= scratch.raw_taps.size() &&
        est.tap_count <= scratch.norm_taps.size()) {
        rec.raw_taps = scratch.raw_taps.data();
        rec.norm_taps = scratch.norm_taps.data();
        rec.tap_count = est.tap_count;
    }
    rec.peak_tap = est.peak_tap;
    rec.peak_abs = est.peak_abs;
    rec.raw_l2_norm = est.raw_l2_norm;
    rec.valid_repetitions = est.valid_repetitions;
    rec.first_repetition = est.first_repetition;
    return rec;
}

} // namespace sensing
} // namespace openuwb
