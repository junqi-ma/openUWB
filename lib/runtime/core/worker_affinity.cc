/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <openuwb/runtime/core/worker_affinity.h>

#if defined(__linux__)
#include <pthread.h>
#include <sched.h>
#endif

namespace openuwb {
namespace runtime {

bool thread_affinity_supported()
{
#if defined(__linux__)
    return true;
#else
    return false;
#endif
}

bool apply_worker_affinity(int cpu_core, std::string* error)
{
    if (cpu_core < 0)
        return true;
#if defined(__linux__)
    if (cpu_core >= CPU_SETSIZE) {
        if (error)
            *error = "affinity core index out of range";
        return false;
    }
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu_core, &set);
    const int rc = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
    if (rc != 0) {
        if (error)
            *error = "pthread_setaffinity_np failed";
        return false;
    }
    return true;
#else
    // Graceful degradation off Linux (Stage C2): report the unsupported
    // pin through `error` so callers can log and continue unpinned
    // instead of treating the launch as fatal.
    if (error)
        *error = "thread affinity is not supported on this platform";
    return false;
#endif
}

} // namespace runtime
} // namespace openuwb
