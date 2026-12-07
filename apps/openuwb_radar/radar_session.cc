/* -*- c++ -*- */
/*
 * Copyright 2026
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "radar_session.h"

#include <openuwb/radio/fake_trx_echo_backend.h>
#include <openuwb/runtime/sensing/bistatic_radar_engine.h>
#include <openuwb/runtime/rx/cir_sink.h>
#include <openuwb/phy/hrp/tx/waveform_synthesizer.h>
#include <openuwb/runtime/core/resource_locator.h>
#ifdef UWB_HAVE_UHD
#include <openuwb/radio/uhd_trx_echo_backend.h>
#endif

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <memory>
#include <poll.h>
#include <thread>
#include <unistd.h>

namespace openuwb {
namespace apps {

namespace {

std::atomic<runtime::sensing::MonostaticRadarEngine*> g_active_radar_pipe{ nullptr };
std::atomic<runtime::sensing::BistaticRadarEngine*> g_active_bistatic_pipe{ nullptr };

void on_radar_signal(int)
{
    if (auto* p = g_active_radar_pipe.load(std::memory_order_acquire))
        p->request_stop();
    if (auto* b = g_active_bistatic_pipe.load(std::memory_order_acquire))
        b->request_stop();
}

int print_radar_dry_run(const OpenUwbRadarOptions& opts)
{
    const char* backend = opts.use_fake_backend ? "fake" : "uhd";
    std::cout << std::fixed << std::setprecision(1)
              << "{\n"
              << "  \"app\": \"openuwb_radar\",\n"
              << "  \"dry_run\": true,\n"
              << "  \"mode\": \"" << opts.mode << "\",\n"
              << "  \"backend\": \"" << backend << "\",\n"
              << "  \"native_rate_hz\": " << opts.echo_cfg.native_rate_hz << ",\n"
              << "  \"center_freq_hz\": " << opts.echo_cfg.center_freq_hz << ",\n"
              << "  \"code_index\": " << opts.echo_cfg.radar_cfg.code_index << ",\n"
              << "  \"sync_repetitions\": " << opts.echo_cfg.radar_cfg.sync_repetitions << ",\n"
              << "  \"rx_window_samples\": " << opts.echo_cfg.rx_window_samples << ",\n"
              << "  \"cir_origin\": \""
              << (opts.echo_cfg.cir_origin == runtime::sensing::MonostaticCirOrigin::FirstPath
                      ? "first-path"
                      : "tx")
              << "\",\n"
              << "  \"pri_ticks\": " << opts.echo_cfg.scheduler.pri_num << "\n"
              << "}\n";
    return 0;
}

} // namespace

int run_openuwb_radar(const OpenUwbRadarOptions& opts)
{
    if (opts.dry_run)
        return print_radar_dry_run(opts);

    std::string err;
    runtime::rx::MultiCirSink multi_sink;
    std::unique_ptr<runtime::rx::Ucr5UdpCirSink> udp_sink;
    std::unique_ptr<runtime::rx::FileCirSink> file_sink;

    if (!opts.udp_host.empty()) {
        udp_sink = std::make_unique<runtime::rx::Ucr5UdpCirSink>(
            opts.udp_host, opts.udp_port);
        if (!udp_sink->open(err)) {
            std::cerr << "openuwb_radar UDP sink error: " << err << "\n";
            return 2;
        }
        multi_sink.add_sink(udp_sink.get());
    }
    if (!opts.output_prefix.empty()) {
        file_sink = std::make_unique<runtime::rx::FileCirSink>(opts.output_prefix);
        if (!file_sink->open(err)) {
            std::cerr << "openuwb_radar file sink error: " << err << "\n";
            return 2;
        }
        multi_sink.add_sink(file_sink.get());
    }

    if (opts.mode == "bistatic") {
#ifndef UWB_HAVE_UHD
        if (opts.replay_file.empty()) {
            std::cerr << "openuwb_radar bistatic: UHD disabled and --replay is empty (fail-closed).\n";
            return 2;
        }
#endif
        runtime::sensing::BistaticRadarConfig bcfg;
        bcfg.replay_file = opts.replay_file;
        bcfg.paced_replay = false;
        bcfg.native_rate_hz = opts.echo_cfg.native_rate_hz;
        bcfg.center_freq_hz = opts.echo_cfg.center_freq_hz;
        bcfg.rx_taps_path = opts.echo_cfg.rx_taps_path;
        bcfg.resource_dir = opts.echo_cfg.resource_dir;
        bcfg.uhd_args = opts.uhd_cfg.device_args;
        bcfg.uhd_channel = std::to_string(opts.uhd_cfg.rx_channel);
        bcfg.uhd_antenna = opts.uhd_cfg.rx_antenna;
        bcfg.uhd_gain = opts.uhd_cfg.rx_gain_db;
        bcfg.uhd_clock_source = opts.uhd_cfg.clock_source;
        bcfg.uhd_time_source = opts.uhd_cfg.time_source;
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

        runtime::sensing::BistaticRadarEngine bistatic_pipe(bcfg, &multi_sink);
        g_active_bistatic_pipe.store(&bistatic_pipe, std::memory_order_release);
        std::signal(SIGINT, on_radar_signal);
        std::signal(SIGTERM, on_radar_signal);

        runtime::sensing::BistaticRadarStats bstats;
        const bool ok = bistatic_pipe.run(bstats, err);
        g_active_bistatic_pipe.store(nullptr, std::memory_order_release);

        if (udp_sink)
            udp_sink->close();
        if (file_sink)
            file_sink->close();

        if (!ok) {
            std::cerr << "openuwb_radar bistatic failed: " << err << "\n";
            return 3;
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
        return (bstats.windows_completed > 0 && bstats.cir_ok == 0) ? 4 : 0;
    }

        hrp::tx::SynthConfig wf_cfg = opts.tx_waveform;
    if (wf_cfg.resampler_taps.empty()) {
        const std::string taps_path = runtime::resolve_tx_resampler_taps(
            wf_cfg.native_rate_hz, opts.echo_cfg.resource_dir);
        if (taps_path.empty() ||
            !runtime::load_binary_vector(taps_path, wf_cfg.resampler_taps, err)) {
            std::cerr << "openuwb_radar waveform taps error: "
                      << (err.empty() ? "cannot locate TX resampler taps" : err)
                      << "\n";
            return 3;
        }
    }
    hrp::tx::WaveformSynthesizer wf_builder(wf_cfg);
    if (!wf_builder.prepare(err)) {
        std::cerr << "openuwb_radar waveform prepare error: " << err << "\n";
        return 3;
    }
    std::vector<std::complex<int16_t>> tx_wave;
    dsp::Sc16QuantizeStats tx_qstats{};
    if (!wf_builder.synthesize_default(tx_wave, &tx_qstats, &err)) {
        std::cerr << "openuwb_radar waveform build error: " << err << "\n";
        return 3;
    }

    std::unique_ptr<runtime::sensing::JamPlanController> jam_ctrl;
    if (opts.jam_plan.enable) {
        openuwb::hrp::tx::SynthConfig jwf = wf_cfg;
        jwf.mod_cfg.code_index = opts.jam_code;
        std::vector<std::complex<int16_t>> jam_wave;
        if (opts.jam_scale == 0.0) {
            jwf.sc16_scale = 0.0f;
            openuwb::hrp::tx::WaveformSynthesizer jbuilder(jwf);
            if (!jbuilder.prepare(err)) {
                std::cerr << "openuwb_radar jammer prepare error: " << err << "\n";
                return 3;
            }
            if (!jbuilder.synthesize_default(jam_wave, nullptr, &err)) {
                std::cerr << "openuwb_radar jammer build error: " << err << "\n";
                return 3;
            }
            std::fill(jam_wave.begin(), jam_wave.end(),
                      std::complex<int16_t>{ 0, 0 });
        } else if (tx_qstats.scale_used > 0.0f) {
            jwf.sc16_scale =
                tx_qstats.scale_used * static_cast<float>(opts.jam_scale);
            openuwb::hrp::tx::WaveformSynthesizer jbuilder(jwf);
            if (!jbuilder.prepare(err)) {
                std::cerr << "openuwb_radar jammer prepare error: " << err << "\n";
                return 3;
            }
            if (!jbuilder.synthesize_default(jam_wave, nullptr, &err)) {
                std::cerr << "openuwb_radar jammer build error: " << err << "\n";
                return 3;
            }
        } else {
            jwf.sc16_scale = 0.0f;
            openuwb::hrp::tx::WaveformSynthesizer jbuilder(jwf);
            if (!jbuilder.prepare(err)) {
                std::cerr << "openuwb_radar jammer prepare error: " << err << "\n";
                return 3;
            }
            dsp::Sc16QuantizeStats jam_qstats{};
            if (!jbuilder.synthesize_default(jam_wave, &jam_qstats, &err)) {
                std::cerr << "openuwb_radar jammer build error: " << err << "\n";
                return 3;
            }
            if (std::abs(opts.jam_scale - 1.0) > 1e-6 &&
                jam_qstats.scale_used > 0.0f) {
                jwf.sc16_scale =
                    jam_qstats.scale_used * static_cast<float>(opts.jam_scale);
                openuwb::hrp::tx::WaveformSynthesizer jbuilder_scaled(jwf);
                if (!jbuilder_scaled.prepare(err) ||
                    !jbuilder_scaled.synthesize_default(jam_wave, nullptr, &err)) {
                    std::cerr << "openuwb_radar jammer build error: " << err << "\n";
                    return 3;
                }
            }
        }
        jam_ctrl = std::make_unique<runtime::sensing::JamPlanController>(
            opts.jam_plan, tx_wave, jam_wave);
        if (!jam_ctrl->prepare(err)) {
            std::cerr << "openuwb_radar jammer layout error: " << err << "\n";
            return 3;
        }
    }

    auto echo_cfg = opts.echo_cfg;
    if (jam_ctrl && jam_ctrl->phys_tx_len_native() > tx_wave.size()) {
        echo_cfg.rx_window_samples +=
            static_cast<size_t>(jam_ctrl->phys_tx_len_native() - tx_wave.size());
    }
    const size_t effective_tx_len = std::max<size_t>(
        tx_wave.size(),
        jam_ctrl ? static_cast<size_t>(jam_ctrl->phys_tx_len_native()) : 0);
    const size_t min_rx_window = static_cast<size_t>(
        echo_cfg.scheduler.pre_guard_ticks) + effective_tx_len + 4096;
    if (echo_cfg.rx_window_samples < min_rx_window) {
        echo_cfg.rx_window_samples = min_rx_window;
    }

    std::unique_ptr<radio::ITrxEchoBackend> backend;
    if (opts.use_fake_backend) {
        radio::FakeTrxEchoBackend::Config fcfg;
        fcfg.device_time_start = 0;
        fcfg.device_time_auto_advance = opts.echo_cfg.scheduler.pri_num;
        backend = std::make_unique<radio::FakeTrxEchoBackend>(fcfg);
    } else {
#ifdef UWB_HAVE_UHD
        backend = std::make_unique<radio::UhdTrxEchoBackend>(opts.uhd_cfg);
#else
        std::cerr << "openuwb_radar: UHD disabled in this build; use --fake-backend or --dry-run.\n";
        return 2;
#endif
    }

    runtime::sensing::MonostaticRadarEngine pipeline(
        echo_cfg, *backend, &multi_sink);

    runtime::sensing::PeakAlignController peak_align(
        opts.peak_align, opts.echo_cfg.cal_delay_native);
    if (opts.peak_align.enable) {
        multi_sink.add_sink(&peak_align);
    }

    runtime::sensing::FreqPlanController freq_ctrl(opts.freq_plan);
    double tuned_center_freq_hz = echo_cfg.center_freq_hz;

    if (opts.freq_plan.mode != "fixed" || opts.jam_plan.enable ||
        opts.peak_align.enable) {
        pipeline.set_boundary_hook([&](uint64_t schedule_index,
                                       radio::ITrxEchoBackend& bkend,
                                       runtime::sensing::RadarBurstMeta& meta,
                                       radio::TxCommand& tx_cmd,
                                       std::string& hook_err) -> bool {
            if (opts.peak_align.enable) {
                meta.cal_delay_native = peak_align.cal_delay_native();
            }
            if (opts.freq_plan.mode != "fixed") {
                double target_hz = tuned_center_freq_hz;
                if (!freq_ctrl.target_for_pulse(schedule_index, target_hz)) {
                    pipeline.request_stop();
                    return false;
                }
                if (std::abs(target_hz - tuned_center_freq_hz) > 0.5) {
                    if (bkend.tune(target_hz, hook_err) != radio::BurstStatus::Ok)
                        return false;
                    tuned_center_freq_hz = target_hz;
                }
                meta.center_freq_hz = tuned_center_freq_hz;
            }
            if (jam_ctrl) {
                if (!jam_ctrl->on_burst_boundary(
                        schedule_index, bkend, meta, tx_cmd, hook_err)) {
                    return false;
                }
            }
            return true;
        });
    }
    g_active_radar_pipe.store(&pipeline, std::memory_order_release);
    std::signal(SIGINT, on_radar_signal);
    std::signal(SIGTERM, on_radar_signal);

    std::atomic<bool> manual_stop{ false };
    std::thread manual_thread;
    if (opts.freq_plan.mode == "manual") {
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
                        freq_ctrl.push_manual_command(line, cmd_err);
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
    const bool ok = pipeline.run(tx_wave, stats, err);
    manual_stop.store(true, std::memory_order_release);
    if (manual_thread.joinable())
        manual_thread.join();
    g_active_radar_pipe.store(nullptr, std::memory_order_release);

    if (udp_sink)
        udp_sink->close();
    if (file_sink)
        file_sink->close();

    if (!ok) {
        std::cerr << "openuwb_radar failed: " << err << "\n";
        return 3;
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
    return (stats.echo_fail == 0) ? 0 : 4;
}

} // namespace apps
} // namespace openuwb
