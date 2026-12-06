/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Worker thread affinity and startup-barrier vocabulary shared by the
 * runtime engines.  No signal processing lives here.
 */

#pragma once

#include <openuwb/support/api.h>

#include <cstddef>
#include <string>
#include <vector>

namespace openuwb {
namespace runtime {

enum class WorkerReadyState {
    Pending = 0,
    Ready = 1,
    Failed = 2,
};

struct WorkerReadyInfo {
    WorkerReadyState state = WorkerReadyState::Pending;
    bool affinity_requested = false;
    bool affinity_applied = false;
    int cpu_core = -1;
    std::string error;
};

/// True when this build can pin threads (Linux pthread_setaffinity_np).
UWB_API bool thread_affinity_supported();

/// Pin the calling thread to `cpu_core`.  Returns false and fills `error`
/// when the affinity could not be applied; `cpu_core < 0` means "no pin".
UWB_API bool apply_worker_affinity(int cpu_core, std::string* error = nullptr);

} // namespace runtime
} // namespace openuwb
