/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Monostatic-radar SFD search at 998.4 MS/s.
 *
 * Unlike openuwb::hrp::rx::stage_sfd this does not take TimingResult, does not
 * hunt ±1..±4 extra symbols, and does not realloc a correlation buffer.
 * The caller supplies a predicted SFD start (known TX time) and a margin;
 * only integer starts in the clipped [predicted-margin, predicted+margin]
 * window are scored.
 *
 * Implementation lives in lib/sensing/radar_sfd_core.cc.
 */

#pragma once

#include <openuwb/support/api.h>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace openuwb {
namespace sensing {

enum class SfdStatus : uint8_t { Ok = 0, SfdFailed = 1, InvalidInput = 2 };

struct RadarSfdScratch {
    std::vector<std::complex<float>> sfd_template; // L2-normalized

    // Only used by prepare_sfd_template, never by search_sfd.
    void reserve(size_t sfd_len) { sfd_template.reserve(sfd_len); }
};

struct RadarSfdResult {
    SfdStatus status = SfdStatus::SfdFailed;
    int64_t sfd_start_sample = -1; // 0-based; -1 on failure
    int64_t predicted_start_sample = -1;
    int64_t search_lo = 0;
    int64_t search_hi = -1;
    float metric = 0.f;
    uint32_t coarse_correlations = 0;
    uint32_t fine_correlations = 0;
};

// May allocate. Call once at init / when the SFD template changes.
UWB_API bool prepare_sfd_template(const int8_t* sfd_sequence,
                                  size_t n_sfd_symbols,
                                  const std::complex<float>* sync_template,
                                  size_t sync_len,
                                  RadarSfdScratch& scratch);

// HOT PATH: no heap allocation / no vector growth.
// Success only if best metric >= threshold; then sfd_start_sample = best j.
// On failure never writes predicted_start into sfd_start_sample.
UWB_API bool search_sfd(const std::complex<float>* rx,
                        size_t n,
                        int64_t predicted_start,
                        int64_t margin_samples,
                        float threshold,
                        RadarSfdResult& out,
                        const RadarSfdScratch& scratch);

} // namespace sensing
} // namespace openuwb
