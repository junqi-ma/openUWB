/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "tx_session.h"

#include "../common/app_exit.h"

#include <openuwb/runtime/core/stop_token.h>
#include <openuwb/support/log.h>
#include <openuwb/support/parse.h>

#include <cstdlib>
#include <iomanip>
#include <iostream>

namespace openuwb {
namespace apps {

namespace {

int print_dry_run_json(const OpenUwbTxOptions& opts)
{
    const auto& b = opts.pipeline.burst;
    const auto& wf = opts.pipeline.waveform;
    const char* backend_name = !opts.sink_file.empty()
        ? "file_sink"
        : (opts.use_fake_backend ? "fake" : "uhd");
    const char* gain_name = "auto";
    if (wf.sc16_scale > 0.0f)
        gain_name = "explicit";
    std::cout << std::fixed << std::setprecision(1)
              << "{\n"
              << "  \"app\": \"openuwb_tx\",\n"
              << "  \"dry_run\": true,\n"
              << "  \"backend\": \"" << backend_name << "\",\n"
              << "  \"source\": \""
              << openuwb::support::json_escape(opts.source_kind) << "\",\n"
              << "  \"rate_hz\": " << b.rate_hz << ",\n"
              << "  \"timed_mode\": " << (b.timed_mode ? "true" : "false") << ",\n"
              << "  \"code_index\": " << wf.mod_cfg.code_index << ",\n"
              << "  \"sync_repetitions\": " << wf.mod_cfg.sync_repetitions << ",\n"
              << "  \"sfd_mode\": \""
              << openuwb::support::json_escape(wf.mod_cfg.sfd_mode) << "\",\n"
              << "  \"psdu_bytes\": " << wf.psdu.size() << ",\n"
              << "  \"pri_ticks\": " << opts.pipeline.scheduler.pri_num << ",\n"
              << "  \"max_pulses\": " << opts.pipeline.max_pulses << ",\n"
              << "  \"slot_depth\": " << opts.pipeline.slot_depth << ",\n"
              << "  \"synth_workers\": " << opts.pipeline.synth_workers << ",\n"
              << "  \"sparse_synth\": "
              << (opts.pipeline.enable_sparse_synth ? "true" : "false")
              << ",\n"
              << "  \"stream_enabled\": "
              << (opts.stream_enabled ? "true" : "false") << ",\n"
              << "  \"schedule_enabled\": "
              << (opts.schedule_enabled ? "true" : "false") << ",\n"
              << "  \"control_stream_enabled\": "
              << (opts.control_stream_enabled ? "true" : "false") << ",\n"
              << "  \"data_input\": \""
              << openuwb::support::json_escape(opts.data_input) << "\",\n"
              << "  \"gain_mode_default\": \""
              << openuwb::support::json_escape(gain_name) << "\"\n"
              << "}\n";
    return static_cast<int>(AppExitCode::Ok);
}

} // namespace

int run_openuwb_tx(const OpenUwbTxOptions& opts)
{
    if (opts.dry_run) {
        return print_dry_run_json(opts);
    }

    openuwb::runtime::SignalStopGuard guard;
    openuwb::runtime::tx::TxEngineConfig cfg = opts.pipeline;
    cfg.backend_kind = !opts.sink_file.empty()
        ? openuwb::runtime::tx::TxBackendKind::FileSink
        : (opts.use_fake_backend ? openuwb::runtime::tx::TxBackendKind::Fake
                                 : openuwb::runtime::tx::TxBackendKind::Uhd);
    cfg.sink_file = opts.sink_file;
    cfg.stop_token = guard.token();

    openuwb::runtime::tx::TxEngine pipeline(cfg);

    openuwb::runtime::tx::TxEngineStats stats;
    std::string err;
    const bool ok = pipeline.run(stats, err);

    if (!ok) {
        UWB_LOG_ERR("openuwb_tx", "openuwb_tx failed: " << err);
        return static_cast<int>(AppExitCode::RuntimeError);
    }

    std::cout << std::fixed << std::setprecision(3)
              << "TX_DONE pulses_sent=" << stats.pulses_sent
              << " pulses_failed=" << stats.pulses_failed
              << " skipped_slots=" << stats.skipped_slots
              << " late_commands=" << stats.late_commands
              << " burst_samples=" << stats.burst_samples
              << " total_samples_sent=" << stats.total_samples_sent
              << " elapsed_s=" << stats.elapsed_s
              << " ack=" << stats.tx_async.ack
              << " underflow=" << stats.tx_async.underflow
              << " time_error=" << stats.tx_async.time_error
              << " frames_generated=" << stats.frames_generated
              << " frames_skipped=" << stats.frames_skipped
              << " frames_fallback_legacy=" << stats.frames_fallback_legacy
              << " prefix_snapshot_hits=" << stats.prefix_snapshot_hits
              << " tunes=" << stats.tunes
              << " synth_us_total=" << stats.synth_us_total
              << " synth_us_max=" << stats.synth_us_max
              << "\n";

    if (std::getenv("UWB_TX_SPARSE_PROFILE")) {
        const auto& p = stats.profile_total;
        std::cout << std::fixed << std::setprecision(3)
                  << "TX_PROFILE frames=" << stats.frames_generated
                  << " build_us_total=" << stats.build_us_total
                  << " event_gen_us_total=" << stats.event_gen_us_total
                  << " events_total=" << stats.events_total
                  << " prefix_samples_total=" << stats.prefix_samples_total
                  << " setup_us_total=" << p.setup_us
                  << " kernel_us_total=" << p.kernel_us
                  << " accumulate_us_total=" << p.accumulate_us
                  << " quantize_us_total=" << p.quantize_us
                  << " scan_peak_us_total=" << p.scan_peak_us
                  << " prefix_copy_us_total=" << p.prefix_copy_us
                  << " prefix_refresh_us_total=" << p.prefix_refresh_us
                  << "\n";
    }
    return (stats.pulses_failed == 0)
        ? static_cast<int>(AppExitCode::Ok)
        : static_cast<int>(AppExitCode::PartialFailure);
}

} // namespace apps
} // namespace openuwb
