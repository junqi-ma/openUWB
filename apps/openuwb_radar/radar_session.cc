/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "radar_session.h"

#include "../common/app_exit.h"

#include <openuwb/runtime/core/stop_token.h>
#include <openuwb/runtime/rx/cir_sink.h>
#include <openuwb/runtime/sensing/bistatic_radar_engine.h>
#include <openuwb/runtime/sensing/monostatic_radar_session.h>
#include <openuwb/support/log.h>
#include <openuwb/support/parse.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <iomanip>
#include <iostream>
#include <memory>
#include <optional>
#include <poll.h>
#include <thread>
#include <unistd.h>

namespace openuwb {
namespace apps {

namespace {

int print_radar_dry_run(const OpenUwbRadarOptions& opts)
{
    const char* backend = opts.use_fake_backend ? "fake" : "uhd";
    const char* cir_origin =
        opts.echo_cfg.cir_origin == runtime::sensing::MonostaticCirOrigin::FirstPath
            ? "first-path"
            : "tx";
    std::cout << std::fixed << std::setprecision(1)
              << "{\n"
              << "  \"app\": \"openuwb_radar\",\n"
              << "  \"dry_run\": true,\n"
              << "  \"mode\": \"" << support::json_escape(opts.mode) << "\",\n"
              << "  \"backend\": \"" << support::json_escape(backend) << "\",\n"
              << "  \"native_rate_hz\": " << opts.echo_cfg.native_rate_hz << ",\n"
              << "  \"center_freq_hz\": " << opts.echo_cfg.center_freq_hz << ",\n"
              << "  \"code_index\": " << opts.echo_cfg.radar_cfg.code_index << ",\n"
              << "  \"sync_repetitions\": " << opts.echo_cfg.radar_cfg.sync_repetitions << ",\n"
              << "  \"rx_window_samples\": " << opts.echo_cfg.rx_window_samples << ",\n"
              << "  \"cir_origin\": \"" << support::json_escape(cir_origin) << "\",\n"
              << "  \"pri_ticks\": " << opts.echo_cfg.scheduler.pri_num << "\n"
              << "}\n";
    return static_cast<int>(AppExitCode::Ok);
}

} // namespace

int run_openuwb_radar(const OpenUwbRadarOptions& opts)
{
    if (opts.dry_run)
        return print_radar_dry_run(opts);

    runtime::SignalStopGuard guard;

    std::string err;
    runtime::rx::MultiCirSink multi_sink;
    std::unique_ptr<runtime::rx::Ucr5UdpCirSink> udp_sink;
    std::unique_ptr<runtime::rx::FileCirSink> file_sink;

    if (!opts.udp_host.empty()) {
        udp_sink = std::make_unique<runtime::rx::Ucr5UdpCirSink>(
            opts.udp_host, opts.udp_port);
        if (!udp_sink->open(err)) {
            UWB_LOG_ERR("openuwb_radar",
                        "openuwb_radar UDP sink error: " << err);
            return static_cast<int>(AppExitCode::ConfigOrInitError);
        }
        multi_sink.add_sink(udp_sink.get());
    }
    if (!opts.output_prefix.empty()) {
        file_sink = std::make_unique<runtime::rx::FileCirSink>(opts.output_prefix);
        if (!file_sink->open(err)) {
            UWB_LOG_ERR("openuwb_radar",
                        "openuwb_radar file sink error: " << err);
            return static_cast<int>(AppExitCode::ConfigOrInitError);
        }
        multi_sink.add_sink(file_sink.get());
    }

    if (opts.mode == "bistatic") {
        runtime::sensing::BistaticRadarConfig bcfg;
        bcfg.replay_file = opts.replay_file;
        bcfg.paced_replay = false;
        bcfg.native_rate_hz = opts.echo_cfg.native_rate_hz;
        bcfg.center_freq_hz = opts.echo_cfg.center_freq_hz;
        bcfg.rx_taps_path = opts.echo_cfg.rx_taps_path;
        bcfg.resource_dir = opts.echo_cfg.resource_dir;
        bcfg.uhd_args = opts.echo_cfg.uhd_cfg.device_args;
        bcfg.uhd_channel = std::to_string(opts.echo_cfg.uhd_cfg.rx_channel);
        bcfg.uhd_antenna = opts.echo_cfg.uhd_cfg.rx_antenna;
        bcfg.uhd_gain = opts.echo_cfg.uhd_cfg.rx_gain_db;
        bcfg.uhd_clock_source = opts.echo_cfg.uhd_cfg.clock_source;
        bcfg.uhd_time_source = opts.echo_cfg.uhd_cfg.time_source;
        bcfg.radar_cfg = opts.echo_cfg.radar_cfg;
        bcfg.nominal_period_s =
            static_cast<double>(opts.echo_cfg.scheduler.pri_num) /
            opts.echo_cfg.native_rate_hz;
        bcfg.decode_payload = opts.echo_cfg.decode_payload;
        bcfg.lock_require_fcs = opts.echo_cfg.decode_payload;
        bcfg.max_psdu_bytes = bcfg.decode_payload
            ? std::max<size_t>(127, opts.tx_waveform.psdu.size() + 2)
            : 0;
        bcfg.sic_enable = opts.echo_cfg.sic_enable;
        bcfg.sic_cfg = opts.echo_cfg.sic_cfg;
        bcfg.sic_code_index = opts.echo_cfg.sic_code_index;
        bcfg.sic_sync_reps = opts.echo_cfg.sic_sync_reps;
        bcfg.sic_sfd_mode = opts.echo_cfg.sic_sfd_mode;
        bcfg.pool_capacity = opts.echo_cfg.pool_capacity;
        bcfg.dsp_workers = opts.echo_cfg.dsp_workers;
        bcfg.max_pulses = opts.echo_cfg.max_pulses;
        bcfg.duration_s = opts.echo_cfg.duration_s;
        bcfg.stop_token = guard.token();

        runtime::sensing::BistaticRadarEngine bistatic_pipe(bcfg, &multi_sink);

        runtime::sensing::BistaticRadarStats bstats;
        const bool ok = bistatic_pipe.run(bstats, err);

        if (udp_sink)
            udp_sink->close();
        if (file_sink)
            file_sink->close();

        if (!ok) {
            UWB_LOG_ERR("openuwb_radar",
                        "openuwb_radar bistatic failed: " << err);
            return static_cast<int>(AppExitCode::RuntimeError);
        }

        std::cout << std::fixed << std::setprecision(3)
                  << "RADAR_BISTATIC_DONE seeds=" << bstats.acq_seeds
                  << " submitted=" << bstats.windows_submitted
                  << " completed=" << bstats.windows_completed
                  << " cir_ok=" << bstats.cir_ok
                  << " cir_fail=" << bstats.cir_fail
                  << " demod_ok=" << bstats.demod_ok
                  << " fcs_ok=" << bstats.demod_fcs_ok
                  << " demod_fail=" << bstats.demod_fail
                  << " lock_state=" << openuwb::hrp::rx::lock_state_name(bstats.final_lock_state)
                  << " lock_entries=" << bstats.lock_entries
                  << " period_ppm=" << bstats.learned_period_ppm
                  << " dropped=" << bstats.dropped_admission
                  << " elapsed_s=" << bstats.elapsed_s
                  << "\n";
        return (bstats.windows_completed > 0 && bstats.cir_ok == 0)
            ? static_cast<int>(AppExitCode::PartialFailure)
            : static_cast<int>(AppExitCode::Ok);
    }

    runtime::sensing::MonostaticRadarSessionConfig scfg;
    scfg.echo_cfg = opts.echo_cfg;
    scfg.tx_waveform = opts.tx_waveform;
    scfg.freq_plan = opts.freq_plan;
    scfg.jam_plan = opts.jam_plan;
    scfg.jam_code = opts.jam_code;
    scfg.jam_scale = opts.jam_scale;
    scfg.peak_align = opts.peak_align;
    scfg.echo_cfg.backend_kind = opts.use_fake_backend
        ? runtime::sensing::RadarBackendKind::Fake
        : runtime::sensing::RadarBackendKind::Uhd;
    scfg.echo_cfg.stop_token = guard.token();

    std::atomic<bool> manual_stop{ false };
    std::thread manual_thread;
    std::optional<runtime::sensing::FreqPlanController> freq_ctrl;
    if (opts.freq_plan.mode == "manual") {
        freq_ctrl.emplace(opts.freq_plan);
        manual_thread = std::thread([&]() {
            std::string pending_line;
            char buf[256];
            while (!manual_stop.load(std::memory_order_acquire)) {
                struct pollfd pfd{};
                pfd.fd = STDIN_FILENO;
                pfd.events = POLLIN;
                const int rc = ::poll(&pfd, 1, 100);
                if (rc < 0) {
                    if (errno == EINTR)
                        continue;
                    break;
                }
                if (rc == 0)
                    continue;
                if ((pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) &&
                    !(pfd.revents & POLLIN)) {
                    break;
                }
                if (pfd.revents & POLLIN) {
                    const ssize_t nr = ::read(STDIN_FILENO, buf, sizeof(buf));
                    if (nr <= 0) {
                        if (nr < 0 && errno == EINTR)
                            continue;
                        break;
                    }
                    pending_line.append(buf, static_cast<size_t>(nr));
                    size_t nl = std::string::npos;
                    bool should_exit = false;
                    while ((nl = pending_line.find('\n')) != std::string::npos) {
                        std::string line = pending_line.substr(0, nl);
                        pending_line.erase(0, nl + 1);
                        while (!line.empty() &&
                               (line.back() == '\r' ||
                                std::isspace(static_cast<unsigned char>(line.back())))) {
                            line.pop_back();
                        }
                        size_t lead = 0;
                        while (lead < line.size() &&
                               std::isspace(static_cast<unsigned char>(line[lead]))) {
                            ++lead;
                        }
                        if (lead > 0)
                            line.erase(0, lead);
                        if (line.empty())
                            continue;
                        std::string cmd_err;
                        freq_ctrl->push_manual_command(line, cmd_err);
                        if (line == "q" || line == "quit" || line == "exit") {
                            should_exit = true;
                            break;
                        }
                    }
                    if (should_exit)
                        break;
                }
            }
        });
    }

    runtime::sensing::MonostaticRadarStats stats;
    const bool ok = runtime::sensing::run_monostatic_radar_session(
        scfg, &multi_sink, stats, err, /*custom_backend=*/nullptr,
        freq_ctrl ? &*freq_ctrl : nullptr);

    manual_stop.store(true, std::memory_order_release);
    if (manual_thread.joinable())
        manual_thread.join();

    if (udp_sink)
        udp_sink->close();
    if (file_sink)
        file_sink->close();

    if (!ok) {
        UWB_LOG_ERR("openuwb_radar", "openuwb_radar failed: " << err);
        return static_cast<int>(AppExitCode::RuntimeError);
    }

    std::cout << std::fixed << std::setprecision(3)
              << "RADAR_DONE bursts=" << stats.bursts_attempted
              << " echo_ok=" << stats.echo_ok
              << " echo_fail=" << stats.echo_fail
              << " cir_ok=" << stats.cir_ok
              << " cir_fail=" << stats.cir_fail
              << " demod_ok=" << stats.demod_ok
              << " fcs_ok=" << stats.demod_fcs_ok
              << " demod_fail=" << stats.demod_fail
              << " dropped=" << stats.dropped_admission
              << " elapsed_s=" << stats.elapsed_s
              << "\n";
    return (stats.echo_fail == 0)
        ? static_cast<int>(AppExitCode::Ok)
        : static_cast<int>(AppExitCode::PartialFailure);
}

} // namespace apps
} // namespace openuwb
