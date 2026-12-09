/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Unified complex CIR record contract shared across RX demodulation and
 * Radar/Sensing pipelines.
 *
 * All standard CIR outputs carry complex raw_taps (scaled by code_energy,
 * preserving amplitude and phase) and L2-normalized complex norm_taps, with
 * the three physical origins (detected SYNC, CIR delay axis, CFO phase ref)
 * tracked separately.
 */
#pragma once

#include <complex>
#include <cstddef>
#include <cstdint>

namespace openuwb {
namespace cir {

enum class CirStatus : uint8_t {
    Ok = 0,
    SfdFailed = 1,
    TimingFailed = 2,
    CirFailed = 3,
    InvalidInput = 4,
};

enum class CirSourceMode : uint8_t {
    CommRx = 0,
    MonostaticRadar = 1,
    BistaticSensing = 2,
};

/// Non-owning read-only view of one complex CIR record.
/// Underlying tap buffers are owned by worker scratch or an output slot.
struct CirRecord {
    // 1. Complex CIR taps (standard complex output)
    const std::complex<float>* raw_taps = nullptr;
    const std::complex<float>* norm_taps = nullptr;
    size_t tap_count = 0;
    size_t pre_samples = 0;
    size_t post_samples = 0;

    // 2. Quality & statistics
    CirStatus status = CirStatus::InvalidInput;
    size_t peak_tap = 0;
    float peak_abs = 0.0f;
    float raw_l2_norm = 0.0f;
    size_t valid_repetitions = 0;
    size_t first_repetition = 0;
    uint16_t repetition_index = 0xFFFF; // 0xFFFF = averaged across repetitions
    uint16_t repetition_count = 0;

    // 3. Explicitly separated physical origins
    int64_t detected_sync_origin = -1; // -1 when predicted timing is used
    int64_t cir_axis_origin = -1;      // zero-delay axis reference (TX predicted or RX detected)
    int64_t phase_ref_sample = -1;     // CFO derotation reference (-1 if uncompensated)
    double cfo_hz = 0.0;
    double samples_per_symbol = 1016.0;

    // 4. Frame / pulse & RF metadata
    CirSourceMode source_mode = CirSourceMode::MonostaticRadar;
    uint64_t seq_id = 0;               // pulse_id (Radar) or packet_id (RX)
    double center_freq_hz = 0.0;
    double freq_offset_hz = 0.0;
    int64_t rx_time_ticks = -1;
    float sfd_metric = 0.0f;
    uint32_t estimator_us = 0;

    // 5. Optional dual-TX jammer collision diagnostics (0 when unused)
    int32_t jam_delay_native = 0;
    uint16_t jam_overlap_reps = 0;
    uint16_t sense_preamble_reps = 0;
    uint16_t jam_preamble_reps = 0;
    uint8_t overlap_side = 0;          // 0=none, 1=lead, 2=lag, 3=aligned
};

} // namespace cir
} // namespace openuwb
