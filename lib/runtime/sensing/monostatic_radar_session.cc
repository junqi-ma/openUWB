/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Monostatic radar session assembly: TX/Jammer waveform synthesis, RX window
 * sizing and the FreqPlan/JamPlan/PeakAlign boundary-hook wiring absorbed
 * from apps/openuwb_radar/radar_session.cc.
 */

#include <openuwb/runtime/sensing/monostatic_radar_session.h>

#include <openuwb/dsp/sc16_quantize.h>
#include <openuwb/phy/hrp/tx/waveform_synthesizer.h>
#include <openuwb/radio/fake_trx_echo_backend.h>
#include <openuwb/runtime/core/resource_locator.h>
#include <openuwb/runtime/rx/cir_sink.h>
#if defined(UWB_HAVE_UHD) && (UWB_HAVE_UHD)
#include <openuwb/radio/uhd_trx_echo_backend.h>
#endif

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace openuwb {
namespace runtime { namespace sensing {

bool run_monostatic_radar_session(
    const MonostaticRadarSessionConfig& cfg,
    ICirSink* sink,
    MonostaticRadarStats& stats_out,
    std::string& error,
    radio::ITrxEchoBackend* custom_backend,
    FreqPlanController* external_freq_ctrl)
{
    stats_out = MonostaticRadarStats{};
    error.clear();

    // 1. TX resampler taps (same resolution/loading as the app waveform path).
    hrp::tx::SynthConfig wf_cfg = cfg.tx_waveform;
    if (wf_cfg.resampler_taps.empty()) {
        const std::string taps_path = runtime::resolve_tx_resampler_taps(
            wf_cfg.native_rate_hz, cfg.echo_cfg.resource_dir);
        if (taps_path.empty() ||
            !runtime::load_binary_vector(taps_path, wf_cfg.resampler_taps,
                                         error)) {
            if (error.empty())
                error = "cannot locate TX resampler taps";
            return false;
        }
    }

    // 2. Sense (TX) waveform.
    hrp::tx::WaveformSynthesizer wf_builder(wf_cfg);
    if (!wf_builder.prepare(error))
        return false;
    std::vector<std::complex<int16_t>> tx_wave;
    dsp::Sc16QuantizeStats tx_qstats{};
    if (!wf_builder.synthesize_default(tx_wave, &tx_qstats, &error))
        return false;

    // 3. Jammer waveform (three scaling branches mirrored from the app).
    std::unique_ptr<JamPlanController> jam_ctrl;
    if (cfg.jam_plan.enable) {
        hrp::tx::SynthConfig jwf = wf_cfg;
        jwf.mod_cfg.code_index = cfg.jam_code;
        std::vector<std::complex<int16_t>> jam_wave;
        if (cfg.jam_scale == 0.0) {
            jwf.sc16_scale = 0.0f;
            hrp::tx::WaveformSynthesizer jbuilder(jwf);
            if (!jbuilder.prepare(error))
                return false;
            if (!jbuilder.synthesize_default(jam_wave, nullptr, &error))
                return false;
            std::fill(jam_wave.begin(), jam_wave.end(),
                      std::complex<int16_t>{ 0, 0 });
        } else if (tx_qstats.scale_used > 0.0f) {
            jwf.sc16_scale =
                tx_qstats.scale_used * static_cast<float>(cfg.jam_scale);
            hrp::tx::WaveformSynthesizer jbuilder(jwf);
            if (!jbuilder.prepare(error))
                return false;
            if (!jbuilder.synthesize_default(jam_wave, nullptr, &error))
                return false;
        } else {
            jwf.sc16_scale = 0.0f;
            hrp::tx::WaveformSynthesizer jbuilder(jwf);
            if (!jbuilder.prepare(error))
                return false;
            dsp::Sc16QuantizeStats jam_qstats{};
            if (!jbuilder.synthesize_default(jam_wave, &jam_qstats, &error))
                return false;
            if (std::abs(cfg.jam_scale - 1.0) > 1e-6 &&
                jam_qstats.scale_used > 0.0f) {
                jwf.sc16_scale = jam_qstats.scale_used *
                                 static_cast<float>(cfg.jam_scale);
                hrp::tx::WaveformSynthesizer jbuilder_scaled(jwf);
                if (!jbuilder_scaled.prepare(error) ||
                    !jbuilder_scaled.synthesize_default(jam_wave, nullptr,
                                                        &error))
                    return false;
            }
        }
        jam_ctrl = std::make_unique<JamPlanController>(
            cfg.jam_plan, tx_wave, jam_wave);
        if (!jam_ctrl->prepare(error))
            return false;
    }

    // 4. RX window must cover the sense TX plus the jammer's physical TX.
    MonostaticRadarConfig echo_cfg = cfg.echo_cfg;
    if (jam_ctrl && jam_ctrl->phys_tx_len_native() > tx_wave.size()) {
        echo_cfg.rx_window_samples +=
            static_cast<size_t>(jam_ctrl->phys_tx_len_native() - tx_wave.size());
    }
    const size_t effective_tx_len = std::max<size_t>(
        tx_wave.size(),
        jam_ctrl ? static_cast<size_t>(jam_ctrl->phys_tx_len_native()) : 0);
    const size_t min_rx_window = static_cast<size_t>(
        echo_cfg.scheduler.pre_guard_ticks) + effective_tx_len + 4096;
    if (echo_cfg.rx_window_samples < min_rx_window)
        echo_cfg.rx_window_samples = min_rx_window;

    // 5. Backend: injected (QA) or owned (flattened backend_kind selection).
    std::unique_ptr<radio::ITrxEchoBackend> owned_backend;
    radio::ITrxEchoBackend* backend = custom_backend;
    if (backend == nullptr) {
        if (echo_cfg.backend_kind == RadarBackendKind::Fake) {
            radio::FakeTrxEchoBackend::Config fcfg;
            fcfg.device_time_start = 0;
            fcfg.device_time_auto_advance =
                (echo_cfg.fake_auto_advance_ticks > 0)
                    ? echo_cfg.fake_auto_advance_ticks
                    : echo_cfg.scheduler.pri_num;
            owned_backend =
                std::make_unique<radio::FakeTrxEchoBackend>(fcfg);
        } else {
#if defined(UWB_HAVE_UHD) && (UWB_HAVE_UHD)
            owned_backend =
                std::make_unique<radio::UhdTrxEchoBackend>(echo_cfg.uhd_cfg);
#else
            error = "UHD support is disabled in this build "
                    "(use the fake backend or a replay file)";
            return false;
#endif
        }
        backend = owned_backend.get();
    }

    // 6. PeakAlign feed + sink fan-out (never mutate the caller's sink).
    PeakAlignController peak_align(
        cfg.peak_align, cfg.echo_cfg.cal_delay_native);
    runtime::rx::MultiCirSink fanout;
    ICirSink* engine_sink = nullptr;
    if (sink != nullptr || cfg.peak_align.enable) {
        if (sink != nullptr)
            fanout.add_sink(sink);
        if (cfg.peak_align.enable)
            fanout.add_sink(&peak_align);
        engine_sink = &fanout;
    }

    // 7. Frequency plan controller (external when the app owns a manual loop).
    std::unique_ptr<FreqPlanController> owned_freq_ctrl;
    FreqPlanController* freq_ctrl = external_freq_ctrl;
    if (freq_ctrl == nullptr) {
        owned_freq_ctrl = std::make_unique<FreqPlanController>(cfg.freq_plan);
        freq_ctrl = owned_freq_ctrl.get();
    }
    double tuned_center_freq_hz = echo_cfg.center_freq_hz;

    // 8. Run with the joint boundary hook.
    MonostaticRadarEngine engine(echo_cfg, *backend, engine_sink);
    if (cfg.freq_plan.mode != "fixed" || cfg.jam_plan.enable ||
        cfg.peak_align.enable) {
        engine.set_boundary_hook(
            [&](uint64_t schedule_index,
                radio::ITrxEchoBackend& bkend,
                RadarBurstMeta& meta,
                radio::TxCommand& tx_cmd,
                std::string& hook_err) -> bool {
                if (cfg.peak_align.enable) {
                    meta.cal_delay_native = peak_align.cal_delay_native();
                }
                if (cfg.freq_plan.mode != "fixed") {
                    double target_hz = tuned_center_freq_hz;
                    if (!freq_ctrl->target_for_pulse(schedule_index, target_hz)) {
                        engine.request_stop();
                        return false;
                    }
                    if (std::abs(target_hz - tuned_center_freq_hz) > 0.5) {
                        if (bkend.tune(target_hz, hook_err) !=
                            radio::BurstStatus::Ok)
                            return false;
                        tuned_center_freq_hz = target_hz;
                    }
                    meta.center_freq_hz = tuned_center_freq_hz;
                }
                if (jam_ctrl) {
                    if (!jam_ctrl->on_burst_boundary(
                            schedule_index, bkend, meta, tx_cmd, hook_err))
                        return false;
                }
                return true;
            });
    }

    return engine.run(tx_wave, stats_out, error);
}

} } // namespace runtime::sensing
} // namespace openuwb
