/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Allocation-free shared complex CIR estimation kernel at 998.4 MS/s.
 * Uses sparse non-zero ternary Ipatov code correlation for both averaged
 * and single-repetition complex CIR estimation.
 */
#pragma once

#include <openuwb/support/api.h>
#include <openuwb/phy/hrp/common/cir_record.h>
#include <openuwb/phy/hrp/common/frame_params.h>
#include <openuwb/phy/hrp/rx/demod_config.h>

#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace openuwb {
namespace cir {

struct PreparedSyncCode {
    std::vector<std::complex<float>> sampled_code; // 1016 samples
    std::vector<size_t> active_code_indices;
    std::vector<std::complex<float>> active_code_values;
    float code_energy = 0.0f;
};

struct SyncCirCodeView {
    size_t sampled_code_len = 0;
    const size_t* active_code_indices = nullptr;
    const std::complex<float>* active_code_values = nullptr;
    size_t active_count = 0;
    float code_energy = 0.0f;
};

struct SyncCirBuffers {
    std::complex<float>* avg = nullptr;
    size_t avg_cap = 0;
    std::complex<float>* raw_taps = nullptr;
    size_t raw_cap = 0;
    std::complex<float>* norm_taps = nullptr;
    size_t norm_cap = 0;
};

struct SyncCirRequest {
    int64_t cir_axis_origin = -1;
    double samples_per_symbol = static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol);
    size_t total_repetitions = 64;
    size_t skip_initial = 10;
    size_t max_repetitions = 54;
    size_t pre = 16;
    size_t post = 100;
    bool single_repetition = false;
    size_t repetition_index = 0;
    double cfo_hz = 0.0;
    double sample_rate_hz = openuwb::hrp::kHrpWorkSampleRateHz;
};

struct UWB_API SyncCirScratch {
    std::vector<std::complex<float>> avg;
    std::vector<std::complex<float>> raw_taps;
    std::vector<std::complex<float>> norm_taps;

    void reserve(size_t code_len, size_t max_taps);
};

struct UWB_API SyncCirOutput {
    CirStatus status = CirStatus::InvalidInput;
    size_t tap_count = 0;
    size_t pre = 0;
    size_t post = 0;
    size_t peak_tap = 0;
    float peak_abs = 0.0f;
    float raw_l2_norm = 0.0f;
    size_t valid_repetitions = 0;
    size_t first_repetition = 0;

    CirRecord to_cir_record(const SyncCirScratch& scratch,
                            CirSourceMode mode = CirSourceMode::MonostaticRadar,
                            uint64_t seq_id = 0) const noexcept;
};

/// Prepare sparse ternary code representation. May allocate.
UWB_API bool prepare_sync_cir_code(const int8_t* hrp_code,
                                   size_t code_len,
                                   PreparedSyncCode& out);

/// Hot-path complex CIR estimator over non-owning caller buffers. Zero heap allocations.
UWB_API bool estimate_sync_cir_buffers(const std::complex<float>* rx,
                                       size_t n,
                                       const SyncCirRequest& req,
                                       const SyncCirCodeView& code,
                                       SyncCirBuffers& bufs,
                                       SyncCirOutput& out);

/// Hot-path complex CIR estimator. Performs zero heap allocations.
UWB_API bool estimate_sync_cir(const std::complex<float>* rx,
                               size_t n,
                               const SyncCirRequest& req,
                               const PreparedSyncCode& code,
                               SyncCirScratch& scratch,
                               SyncCirOutput& out);

} // namespace cir
} // namespace openuwb
