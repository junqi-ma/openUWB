/* -*- c++ -*-
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Shared RX stream-source assembly for the two runtime RX engines
 * (Stage C3b): custom injection, file replay (paced/unpaced), device-timed
 * replay and the UHD device source, plus the optional fixed-tone
 * cancellation decorator.  Both engines differed only in default tone
 * enable, block sizing and which kinds they offered; those become explicit
 * parameters here so the construction order lives in exactly one place.
 *
 * This header is private to lib/runtime/rx (not installed).  Control-plane
 * failures are reported as support::Result; ownership of the raw
 * timed/tone pointers stays with the returned assembly.
 */

#pragma once

#include <openuwb/radio/rx_stream_source.h>
#include <openuwb/radio/uhd_rx_stream_source.h>
#include <openuwb/runtime/core/timed_rx_plan.h>
#include <openuwb/runtime/rx/timed_replay_source.h>
#include <openuwb/runtime/rx/tone_cancel_source.h>
#include <openuwb/support/result.h>

#include <memory>
#include <string>

namespace openuwb {
namespace runtime { namespace rx {

enum class RxAssemblyKind {
    Replay,
    TimedUhd,
    TimedReplay,
    UhdDevice,
};

struct RxStreamAssemblyParams {
    // Injected source wins over `kind` (test/app custom sources).
    std::unique_ptr<radio::IRxStreamSource> custom_source;
    RxAssemblyKind kind = RxAssemblyKind::UhdDevice;
    std::string replay_file;
    double native_rate_hz = 0.0;
    bool paced_replay = false;
    radio::UhdDeviceSourceConfig uhd{};
    double acquire_ms = 15;
    TimedRxPlanConfig timed_plan{}; // sample_rate patched to native_rate_hz

    bool tone_enable = false;
    double tone_frequency_hz = 0.0;
    double tone_period_s = 0.0;
    double tone_training_s = 0.0;
    bool tone_set_crossfade = false;
    size_t tone_crossfade_samples = 0;
    size_t tone_block_samples = 0;
    size_t tone_queue_blocks = 0;
};

struct RxStreamAssembly {
    std::unique_ptr<radio::IRxStreamSource> source;
    // Non-owning views into `source` (valid while the assembly lives).
    FixedToneCancelSc16Source* tone_source = nullptr;
    TimedReplaySc16Source* timed_source = nullptr;
};

support::Result<RxStreamAssembly> assemble_rx_stream(
    RxStreamAssemblyParams&& params);

} // namespace rx
} // namespace runtime
} // namespace openuwb
