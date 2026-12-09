/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Complex sparse-pulse accumulators used by the SIC discrete-CIR
 * reconstruction and the unified SIC core.
 *
 * Each event at `events[i].sample_offset` contributes
 * `sign * taps[d]` (zero-CFO) or a block-anchored CFO rotation of the taps to
 * `dst[delta + sample_offset + d]` for d in [0, tap_count).  The kernels are
 * bit-identical to the scalar reference for every supported tap count, and are
 * shared by the AVX2 / scalar builds via openuwb_sic.
 *
 * The TX real kernels live in
 * openuwb/phy/hrp/tx/detail/sparse_kernels.h; these complex CFO kernels used
 * to live there too and were moved to openuwb::sic because only SIC consumes
 * them.
 */
#pragma once

#include <openuwb/support/api.h>
#include <openuwb/phy/hrp/tx/pulse_event.h>

#include <complex>
#include <cstddef>
#include <cstdint>

namespace openuwb {
namespace sic {

/// Complex sparse accumulation for SIC (zero digital CFO).
UWB_API void accumulate_complex_zero_cfo(std::complex<float>* dst,
                                         int64_t delta,
                                         const openuwb::hrp::tx::PulseEvent* events,
                                         size_t count,
                                         const std::complex<float>* taps,
                                         size_t tap_count,
                                         bool disable_simd) noexcept;

/// Complex sparse accumulation with a block-anchored CFO.  The per-event
/// phase is exp(j * omega * (block*1024 + (offset & 1023))) combined with the
/// sign; `rot_1024[k] = exp(j*omega*k)` and `(block_step_r, block_step_i)` is
/// exp(j*omega*1024) for the recurrence.
UWB_API void accumulate_complex_cfo(std::complex<float>* dst,
                                    int64_t delta,
                                    const openuwb::hrp::tx::PulseEvent* events,
                                    size_t count,
                                    const std::complex<float>* taps,
                                    size_t tap_count,
                                    const std::complex<float>* rot_1024,
                                    double omega,
                                    double block_step_r,
                                    double block_step_i,
                                    bool disable_simd) noexcept;

} // namespace sic
} // namespace openuwb
