// SPDX-License-Identifier: GPL-3.0-or-later
// Private cross-TU types/declarations for the demodulator split (Stage C1).
// Not installed; included only by demodulator*.cc.
#pragma once

#include "internal/execution_plan.h"

#include <openuwb/phy/hrp/rx/demodulator.h>

#include <chrono>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace openuwb::hrp::rx::demodulator_detail {

struct StageClock {
    std::chrono::steady_clock::time_point t_prev = std::chrono::steady_clock::now();

    void lap(uint64_t& dst, uint64_t& total_us) {
        const auto now = std::chrono::steady_clock::now();
        dst = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(now - t_prev)
                .count());
        total_us += dst;
        t_prev = now;
    }

    void add_elapsed(uint64_t& dst, uint64_t& total_us) {
        const auto now = std::chrono::steady_clock::now();
        const uint64_t dt = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(now - t_prev)
                .count());
        dst += dt;
        total_us += dt;
        t_prev = now;
    }
};

struct RotationStepResult {
    uint64_t rotate_us = 0;
    uint32_t kernel = 0;
};

struct SyncBootstrapState {
    size_t sfd_len = 0;
    CfoResult stage2_cfo;
    DerotatedSpan predicted_span;
    DerotatedSpan derotated_span;
    const WorkSampleProvider* provider = nullptr;
};

struct SfdAnchorConfig {
    size_t full_repetitions = 0;
    int64_t bootstrap_sfd_start = 0;
    double period_hint = 0.0;
    size_t template_len = 0;
};

bool run_initial_cfo_and_bootstrap_sfd(
    const std::complex<float>* rx, size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const std::vector<std::complex<float>>& template_wf, StageClock& clock,
    DemodWorkspace& workspace, DemodResult& res, SyncBootstrapState& sync_state);
bool anchor_and_verify_final_sfd(
    const std::complex<float>* rx, size_t n,
    const openuwb::hrp::rx::DemodConfig& profile,
    const std::vector<std::complex<float>>& template_wf,
    SyncBootstrapState& sync_state, StageClock& clock,
    DemodWorkspace& workspace, DemodResult& res);
void ensure_prefix_rotation(const std::complex<float>* rx, size_t n,
    const DemodConfig& profile, SyncBootstrapState& sync_state,
    DemodWorkspace& workspace, DemodResult& res);

void maybe_diagnose_fir(const openuwb::hrp::rx::DemodConfig& profile, size_t n,
                        DemodWorkspace& workspace, DemodResult& res);

} // namespace openuwb::hrp::rx::demodulator_detail
