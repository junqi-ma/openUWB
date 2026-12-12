/* -*- c++ -*-
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <openuwb/runtime/rx/timed_uhd_rx_source.h>
#include "rx_stream_assembly.h"

#include <openuwb/runtime/rx/replay_rx_stream_source.h>

namespace openuwb {
namespace runtime { namespace rx {

support::Result<RxStreamAssembly> assemble_rx_stream(
    RxStreamAssemblyParams&& params)
{
    RxStreamAssembly out;
    std::unique_ptr<radio::IRxStreamSource> inner;

    if (params.custom_source) {
        inner = std::move(params.custom_source);
    } else if (params.kind == RxAssemblyKind::TimedUhd) {
        params.uhd.native_rate = params.native_rate_hz;
        auto backend = radio::make_uhd_timed_burst_rx_backend(params.uhd);
        if (!backend)
            return support::Result<RxStreamAssembly>::Err(
                support::ErrorCode::InvalidConfig, "timed RX requires a UHD build");
        inner = std::make_unique<TimedUhdRxStreamSource>(
            std::move(backend), params.timed_plan, params.acquire_ms);
    } else if (params.kind == RxAssemblyKind::TimedReplay) {
        params.timed_plan.sample_rate = params.native_rate_hz;
        auto timed = std::make_unique<TimedReplaySc16Source>(
            params.replay_file, params.native_rate_hz, params.timed_plan);
        out.timed_source = timed.get();
        inner = std::move(timed);
    } else if (params.kind == RxAssemblyKind::Replay) {
        inner = std::make_unique<ReplayRxStreamSource>(
            params.replay_file, params.native_rate_hz, params.paced_replay);
    } else if (params.kind == RxAssemblyKind::UhdDevice) {
        auto uhd = params.uhd;
        uhd.native_rate = params.native_rate_hz;
        inner = std::make_unique<radio::UhdRxStreamSource>(uhd);
    } else {
        return support::Result<RxStreamAssembly>::Err(
            support::ErrorCode::InvalidConfig,
            "unknown RX stream assembly kind");
    }

    if (!params.tone_enable) {
        out.source = std::move(inner);
        return support::Result<RxStreamAssembly>::Ok(std::move(out));
    }

    openuwb::dsp::FixedToneCancelConfig tone_cfg;
    tone_cfg.enable = true;
    tone_cfg.sample_rate = params.native_rate_hz;
    tone_cfg.tone_frequency_hz = params.tone_frequency_hz;
    tone_cfg.period_s = params.tone_period_s;
    tone_cfg.training_s = params.tone_training_s;
    if (params.tone_set_crossfade)
        tone_cfg.crossfade_samples = params.tone_crossfade_samples;
    auto stage = std::make_unique<FixedToneCancelSc16Source>(
        std::move(inner), tone_cfg, params.tone_block_samples,
        params.tone_queue_blocks);
    out.tone_source = stage.get();
    out.source = std::move(stage);
    return support::Result<RxStreamAssembly>::Ok(std::move(out));
}

} // namespace rx
} // namespace runtime
} // namespace openuwb
