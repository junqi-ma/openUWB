// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once

#include <cstdint>

namespace openuwb::hrp::rx {

struct DemodDiagnostics;
struct DemodResult;
struct DemodWorkspace;
struct PayloadSubTimers;

// Called exactly once on each pipeline exit. Stages use window-local sample
// positions; only the fields historically published as absolute are rebased.
// Soft-chip positions and other local diagnostic fields are left unchanged.
void finalize_demod_result(DemodResult& res, const PayloadSubTimers& payload_sub,
                                   int64_t window_start,
                                   const DemodWorkspace* workspace = nullptr,
                                   DemodDiagnostics* diag = nullptr);

} // namespace openuwb::hrp::rx
