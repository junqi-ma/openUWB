/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "tx_session.h"

#include <openuwb/radio/fake_tx_burst_sink.h>
#include <openuwb/radio/file_tx_burst_sink.h>
#ifdef UWB_HAVE_UHD
#include <openuwb/radio/uhd_tx_burst_sink.h>
#endif

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <thread>

namespace openuwb {
namespace apps {

namespace {

volatile std::sig_atomic_t g_tx_signal_stop = 0;

void on_tx_signal(int)
{
    g_tx_signal_stop = 1;
}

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
              << "  \"source\": \"" << opts.source_kind << "\",\n"
              << "  \"rate_hz\": " << b.rate_hz << ",\n"
              << "  \"timed_mode\": " << (b.timed_mode ? "true" : "false") << ",\n"
              << "  \"code_index\": " << wf.mod_cfg.code_index << ",\n"
              << "  \"sync_repetitions\": " << wf.mod_cfg.sync_repetitions << ",\n"
              << "  \"sfd_mode\": \"" << wf.mod_cfg.sfd_mode << "\",\n"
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
              << "  \"data_input\": \"" << opts.data_input << "\",\n"
              << "  \"gain_mode_default\": \"" << gain_name << "\"\n"
              << "}\n";
    return 0;
}

} // namespace

int run_openuwb_tx(const OpenUwbTxOptions& opts)
{
    if (opts.dry_run) {
        return print_dry_run_json(opts);
    }

    std::unique_ptr<openuwb::radio::ITxBurstSink> backend_owner;
    openuwb::radio::FileTxBurstSink* file_sink = nullptr;

    if (!opts.sink_file.empty()) {
        openuwb::radio::FileTxBurstSink::Config fcfg;
        fcfg.output_sc16_path = opts.sink_file;
        fcfg.rate_hz = opts.pipeline.burst.rate_hz;
        fcfg.center_freq_hz = opts.pipeline.burst.channels[0].center_freq_hz;
        auto fsink = std::make_unique<openuwb::radio::FileTxBurstSink>(fcfg);
        file_sink = fsink.get();
        backend_owner = std::move(fsink);
    } else if (opts.use_fake_backend) {
        openuwb::radio::FakeTxBurstSink::Config fcfg;
        fcfg.device_time_start = 0;
        fcfg.device_time_auto_advance = opts.pipeline.scheduler.pri_num;
        fcfg.channel_count = opts.pipeline.burst.channels.size();
        backend_owner = std::make_unique<openuwb::radio::FakeTxBurstSink>(fcfg);
    } else {
#ifdef UWB_HAVE_UHD
        backend_owner = std::make_unique<openuwb::radio::UhdTxBurstSink>(opts.pipeline.burst);
#else
        std::cerr << "openuwb_tx: UHD support is disabled in this build; "
                  << "use --sink-file, --fake-backend, or --dry-run.\n";
        return 2;
#endif
    }

    openuwb::runtime::tx::TxEngine pipeline(opts.pipeline, *backend_owner);
    g_tx_signal_stop = 0;
    std::signal(SIGINT, on_tx_signal);
    std::signal(SIGTERM, on_tx_signal);

    std::atomic<bool> watcher_done{ false };
    std::thread signal_watcher([&]() {
        while (!watcher_done.load(std::memory_order_acquire)) {
            if (g_tx_signal_stop != 0) {
                pipeline.request_stop();
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    });

    openuwb::runtime::tx::TxEngineStats stats;
    std::string err;
    const bool ok = pipeline.run(stats, err);
    watcher_done.store(true, std::memory_order_release);
    if (signal_watcher.joinable()) {
        signal_watcher.join();
    }

    if (file_sink) {
        file_sink->finalize();
    }

    if (!ok) {
        std::cerr << "openuwb_tx failed: " << err << "\n";
        return 3;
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
    return (stats.pulses_failed == 0) ? 0 : 4;
}

} // namespace apps
} // namespace openuwb
