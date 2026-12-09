/* -*- c++ -*-
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Shared helpers for the ScheduledRxEngine translation units (Stage C3b):
 * lock-wait timing, peak counters and the Phase-C resampler experiment
 * selector.  Private to lib/runtime/rx (not installed).
 */

#pragma once

#include <openuwb/support/timing.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>

namespace openuwb {
namespace runtime { namespace rx {

// openuwb::timing::elapsed_ns is the single library-wide implementation now
// (identical duration_cast<nanoseconds> truncation to the historical local
// helper it replaces); re-expose it here so the accumulator call sites below
// keep their exact spelling.
using openuwb::timing::elapsed_ns;

// Measures how long a mutex acquisition actually blocked and accumulates it as
// nanoseconds.  With wait_ns == nullptr this is a plain std::lock_guard, so the
// disabled path costs one predictable branch.
class ScopedLockWait {
public:
    ScopedLockWait(std::mutex& m, std::atomic<uint64_t>* wait_ns)
        : mutex_(m), wait_ns_(wait_ns)
    {
        if (!wait_ns_) {
            mutex_.lock();
            return;
        }
        const auto t0 = std::chrono::steady_clock::now();
        mutex_.lock();
        wait_ns_->fetch_add(elapsed_ns(t0, std::chrono::steady_clock::now()),
                            std::memory_order_relaxed);
    }

    ~ScopedLockWait() { mutex_.unlock(); }

    ScopedLockWait(const ScopedLockWait&) = delete;
    ScopedLockWait& operator=(const ScopedLockWait&) = delete;

private:
    std::mutex& mutex_;
    std::atomic<uint64_t>* wait_ns_;
};

// Peak tracker.  Compare-exchange (not load/store) because several DSP workers
// can contribute to the same peak counter concurrently.
inline void note_peak(std::atomic<uint64_t>& peak, uint64_t value)
{
    uint64_t cur = peak.load(std::memory_order_relaxed);
    while (value > cur &&
           !peak.compare_exchange_weak(
               cur, value, std::memory_order_relaxed, std::memory_order_relaxed)) {
    }
}

// ---------------------------------------------------------------------------
// Phase-C resampler kernel experiment selector
// ---------------------------------------------------------------------------
// These are switches on HOW the 65 outputs are computed inside the resampler
// core, never on WHAT is computed; every non-"none" variant must remain
// bit-identical to the default kernel.  The selector is validated once in
// initialize() and re-parsed (cheaply) by each worker.
enum class ResamplerExperiment {
    None,
    FixedPhase,
    Invalid
};

// "convert_cache" and "both" (the C2 candidate and its combination with C1)
// were measured, NOT retained and REMOVED in the 2026-11-15 native cleanup;
// they now parse as Invalid so callers fail closed with an explicit message
// instead of being silently accepted.
inline ResamplerExperiment parse_resampler_experiment(const std::string& name)
{
    if (name.empty() || name == "none") {
        return ResamplerExperiment::None;
    }
    if (name == "fixed_phase") {
        return ResamplerExperiment::FixedPhase;
    }
    return ResamplerExperiment::Invalid;
}

inline const char* resampler_experiment_name(ResamplerExperiment exp)
{
    switch (exp) {
    case ResamplerExperiment::FixedPhase:
        return "fixed_phase";
    case ResamplerExperiment::None:
    case ResamplerExperiment::Invalid:
        break;
    }
    return "none";
}

// Apply the already-validated experiment to one worker's private core.  With
// the default "none" no setter is called, so the default path stays
// instruction-for-instruction identical to the pre-experiment pipeline.
template <typename ResamplerCore>
void apply_resampler_experiment(ResamplerCore& core, bool fixed_phase)
{
    if (fixed_phase) {
        core.set_fixed_phase_schedule(true);
    }
}


} // namespace rx
} // namespace runtime
} // namespace openuwb
