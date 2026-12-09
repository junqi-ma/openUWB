/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * UHD SC16 Direct RX and Multi-Core Stream Pipeline implementation.
 * Bypasses GNU Radio scheduler and PMT/PDU messaging overhead.
 */

#include <openuwb/runtime/rx/scheduled_rx_engine.h>
#include <openuwb/runtime/rx/tone_cancel_source.h>
#include "rx_stream_assembly.h"
#include "reorder_commit_buffer.h"
#include <openuwb/dsp/sliding_energy.h>
#include <openuwb/dsp/rational_resampler.h>
#include <openuwb/dsp/resample_window.h>
#include <openuwb/phy/hrp/common/sync_cir_core.h>
#include <openuwb/phy/hrp/rx/demodulator.h>
#include <openuwb/phy/hrp/tx/modulator.h>
#include <openuwb/support/defaults.h>
#include <openuwb/support/log.h>
#include <openuwb/support/timing.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#if defined(__linux__)
#include <pthread.h>
#include <sched.h>
#endif

#ifndef UWB_TESTDATA_DIR
#define UWB_TESTDATA_DIR "testdata"
#endif

#include "scheduled_rx_internal.h"

namespace openuwb {
namespace runtime { namespace rx {

namespace {

std::string find_testdata_file(const std::string& rel)
{
    const char* prefixes[] = {
        "",
        "testdata/",
        "../testdata/",
        "../../testdata/",
        "../../../testdata/",
        UWB_TESTDATA_DIR "/",
    };
    for (const char* p : prefixes) {
        std::string cand = std::string(p) + rel;
        std::ifstream f(cand, std::ios::binary);
        if (f.good()) {
            return cand;
        }
    }
    return "";
}

std::vector<float> load_taps_f32(const std::string& rel)
{
    std::string path = find_testdata_file(rel);
    if (path.empty()) {
        return {};
    }
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) return {};
    auto bytes = static_cast<size_t>(f.tellg());
    if (bytes == 0 || bytes % sizeof(float) != 0) return {};
    f.seekg(0);
    std::vector<float> taps(bytes / sizeof(float));
    f.read(reinterpret_cast<char*>(taps.data()), static_cast<std::streamsize>(bytes));
    return taps;
}

std::vector<std::complex<float>> load_cf32_file(const std::string& rel)
{
    std::string path = find_testdata_file(rel);
    if (path.empty()) {
        return {};
    }
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) return {};
    auto bytes = static_cast<size_t>(f.tellg());
    if (bytes == 0 || bytes % sizeof(std::complex<float>) != 0) return {};
    f.seekg(0);
    std::vector<std::complex<float>> data(bytes / sizeof(std::complex<float>));
    f.read(reinterpret_cast<char*>(data.data()), static_cast<std::streamsize>(bytes));
    return data;
}

// Load one shaped SYNC waveform (1016 samples) from the shared test data.
// The returned vector is always exactly 1016 samples long; each DSP worker
// calls this to obtain its own private copy (contract C4: no shared state).
// `override_path` (when non-empty) is loaded verbatim and must already hold
// one SYNC symbol on the 998.4 MS/s work grid.
void load_sync_pulse_template(std::vector<std::complex<float>>& tmpl,
                              const std::string& override_path = std::string())
{
    if (!override_path.empty()) {
        tmpl.clear();
        std::ifstream f(override_path, std::ios::binary | std::ios::ate);
        if (f) {
            const auto bytes = static_cast<size_t>(f.tellg());
            if (bytes % sizeof(std::complex<float>) == 0) {
                f.seekg(0);
                tmpl.resize(bytes / sizeof(std::complex<float>));
                f.read(reinterpret_cast<char*>(tmpl.data()),
                       static_cast<std::streamsize>(bytes));
            }
        }
        if (tmpl.size() >= 1016) {
            tmpl.resize(1016);
            return;
        }
        tmpl.assign(1016, std::complex<float>(1.0f, 0.0f));
        return;
    }
    tmpl = load_cf32_file("reference_preamble.bin");
    if (tmpl.empty()) {
        tmpl = load_cf32_file("uwb_radar/tx_998p4.cf32");
    }
    if (tmpl.size() >= 1016) {
        tmpl.resize(1016);
    } else {
        tmpl.assign(1016, std::complex<float>(1.0f, 0.0f));
    }
}

// Resolve the resampler tap file for a profile, falling back to the two
// historical defaults exactly like the single-consumer implementation did.
std::vector<float> load_resampler_taps(const std::string& dir,
                                       const std::string& profile)
{
    auto taps = load_taps_f32(dir + "/taps_" + profile + ".txt");
    if (taps.empty()) {
        taps = load_taps_f32(dir + "/taps_quality_minorder.txt");
    }
    if (taps.empty()) {
        taps = load_taps_f32(dir + "/taps_quality.txt");
    }
    return taps;
}

std::vector<std::complex<float>> build_normalized_sync_template(
    size_t code_index,
    const char* sfd_mode)
{
    openuwb::hrp::tx::ModConfig mcfg;
    mcfg.code_index = code_index;
    mcfg.sync_repetitions = 1;
    mcfg.sfd_mode = (sfd_mode && *sfd_mode) ? sfd_mode : "4z2";
    openuwb::hrp::tx::ModScratch mscratch;
    mscratch.reserve(1, 32 * 1016);
    std::vector<std::complex<float>> prefix(32 * 1016);
    size_t prefix_n = 0;
    if (!openuwb::hrp::tx::modulate_prefix_waveform(
            mcfg, mscratch, prefix.data(), prefix.size(), prefix_n) ||
        prefix_n < openuwb::hrp::kHrpSamplesPerSymbol) {
        throw std::runtime_error(
            "failed to synthesize SYNC template for ScheduledRxEngine demod");
    }
    std::vector<std::complex<float>> tmpl(
        prefix.begin(),
        prefix.begin() + static_cast<std::ptrdiff_t>(openuwb::hrp::kHrpSamplesPerSymbol));
    openuwb::dsp::uwb_l2_normalize(tmpl);
    return tmpl;
}

std::vector<std::complex<float>> build_sic_sync_template(
    size_t code_index,
    const char* sfd_mode)
{
    openuwb::hrp::tx::ModConfig mcfg;
    mcfg.code_index = code_index;
    mcfg.sync_repetitions = 1;
    mcfg.sfd_mode = (sfd_mode && *sfd_mode) ? sfd_mode : "4z2";
    mcfg.peak_amplitude = 0.8f;
    openuwb::hrp::tx::ModScratch mscratch;
    mscratch.reserve(1, 32 * 1016);
    std::vector<std::complex<float>> prefix(32 * 1016);
    size_t prefix_n = 0;
    if (!openuwb::hrp::tx::modulate_prefix_waveform(
            mcfg, mscratch, prefix.data(), prefix.size(), prefix_n) ||
        prefix_n < openuwb::hrp::kHrpSamplesPerSymbol) {
        throw std::runtime_error(
            "failed to synthesize SIC SYNC template for ScheduledRxEngine");
    }
    return std::vector<std::complex<float>>(
        prefix.begin(),
        prefix.begin() + static_cast<std::ptrdiff_t>(openuwb::hrp::kHrpSamplesPerSymbol));
}

} // namespace

void ScheduledRxEngine::dsp_consumer_loop(int worker_id)
{
    // ------------------------------------------------------------------
    // A2: affinity first, then every allocation / template load / scratch
    // preparation, then publish Ready.  The RX thread does not read a single
    // sample before this thread is ready.
    // ------------------------------------------------------------------
    // Contract §1.4: explicit list wins, otherwise derive cpu_core_dsp + w,
    // otherwise stay unpinned.
    int affinity_target = -1;
    if (static_cast<size_t>(worker_id) < cfg_.cpu_cores_dsp.size()) {
        affinity_target = cfg_.cpu_cores_dsp[static_cast<size_t>(worker_id)];
    } else if (cfg_.cpu_core_dsp >= 0) {
        affinity_target = cfg_.cpu_core_dsp + worker_id;
    }
    // Shared affinity path (Stage C3b): never report a silent success --
    // the recorded outcome lets callers see when the requested isolation
    // is not in effect; off Linux this degrades to unpinned + logged.
    {
        const std::string desc =
            "dsp worker " + std::to_string(worker_id);
        const ThreadAffinityResult affinity = apply_named_thread_affinity(
            affinity_target, "uhd_pipeline", desc.c_str(), true);
        barrier_.publish_affinity(worker_id, affinity.requested,
                                  affinity.applied, affinity.cpu_core);
    }

    // Contract C1: this thread is the only consumer of its own ring pool and
    // never touches another worker's pool.  Contract C4: every piece of DSP
    // state below is a function-local object owned by this worker, so there is
    // zero shared write and zero false sharing between workers.
    Sc16WindowRingPool* my_pool = pools_[static_cast<size_t>(worker_id)].get();

    const size_t native_capacity = cfg_.native_window_capacity();
    const bool need_resample = (std::abs(cfg_.native_rate - cfg_.work_rate) > 1e3);

    // Phase-C experiment selector: initialize() already validated and
    // normalised cfg_.resampler_experiment.  Resolved once per worker; with the
    // default "none" no setter is called below, so the default path stays
    // instruction-for-instruction identical.
    const ResamplerExperiment resampler_experiment =
        parse_resampler_experiment(cfg_.resampler_experiment);
    const bool exp_fixed_phase =
        (resampler_experiment == ResamplerExperiment::FixedPhase);
    // True once this worker owns a resampler core that received the switch.
    // A worker with no core (native == work, or a rate without a dedicated
    // kernel) reports "none" because nothing was actually applied.
    bool experiment_applied_to_core = false;

    std::unique_ptr<openuwb::dsp::RationalResampler65_48Core> resamp_65_48;
    std::unique_ptr<openuwb::dsp::RationalResampler65_32Core> resamp_65_32;
    size_t work_capacity = native_capacity;

    std::vector<std::complex<float>> cf32_native;
    std::vector<std::complex<float>> cf32_work;
    std::vector<std::complex<float>> sic_out;
    std::vector<std::complex<float>> sic_ihat;

    sic::SicUnifiedConfig worker_sic_cfg = cfg_.sic_cfg;
    std::string worker_sic_sfd;
    sic::SicUnifiedScratch sic_scratch;
    sic::SicUnifiedTemplates sic_templates;
    std::vector<std::complex<float>> sic_sync_tmpl;
    std::vector<std::complex<float>> sic_preamble_tmpl;

    sensing::RadarCirCoreScratch radar_scratch;
    std::vector<std::complex<float>> radar_sync_tmpl;

    openuwb::hrp::rx::DemodConfig demod_prof = cfg_.demod_profile;
    openuwb::hrp::rx::DemodScratch demod_scratch;
    std::vector<std::complex<float>> demod_tmpl;
    cir::PreparedSyncCode sync_code;
    cir::SyncCirScratch sync_cir_scratch;
    bool has_sync_code = false;

    const bool run_sic =
        (cfg_.consumer_mode == ConsumerMode::SicOnly ||
         cfg_.consumer_mode == ConsumerMode::Both ||
         cfg_.consumer_mode == ConsumerMode::SicAndDemod);
    const bool run_legacy_radar =
        (cfg_.consumer_mode == ConsumerMode::SensingCir ||
         cfg_.consumer_mode == ConsumerMode::Both);
    const bool run_demod =
        (cfg_.consumer_mode == ConsumerMode::CommDemod ||
         cfg_.consumer_mode == ConsumerMode::SicAndDemod);

    try {
        // QA-only failure injection point (default empty => no-op, no lock).
        if (cfg_.test_worker_init_hook) {
            cfg_.test_worker_init_hook(worker_id);
        }

        if (need_resample) {
            const std::string profile =
                cfg_.resampler_profile.empty() ? "quality_minorder" : cfg_.resampler_profile;
            if (std::abs(cfg_.native_rate - 737.28e6) < 1e5) {
                auto taps = load_resampler_taps("resampler_65_48", profile);
                if (taps.empty()) {
                    // Historical fallback.  It is a flat boxcar, NOT the designed
                    // 65/48 filter: it doubles the resample cost and destroys the
                    // passband, so every downstream detector fails.  Make the
                    // silent degradation at least visible.
                    UWB_LOG_WARN("uhd_pipeline",
                                 "ScheduledRxEngine: warning: resampler_65_48 profile '"
                                     << profile
                                     << "' taps not found (cwd-dependent); falling back to a "
                                     << "flat " << (65 * 64)
                                     << "-tap placeholder filter, DSP output "
                                     << "will be wrong");
                    taps.resize(65 * 64, 1.0f / 48.0f);
                }
                resamp_65_48 = std::make_unique<openuwb::dsp::RationalResampler65_48Core>(taps);
                // Phase-C experiment switch (default "none" => no call).
                apply_resampler_experiment(*resamp_65_48, exp_fixed_phase);
                if (exp_fixed_phase) {
                    resamp_65_48->set_kernel("transposed");
                }
                experiment_applied_to_core = true;
                work_capacity = openuwb::dsp::RationalResampler65_48Core::expected_output_length(
                    native_capacity, taps.size()) + 256;
            } else if (std::abs(cfg_.native_rate - 491.52e6) < 1e5) {
                auto taps = load_resampler_taps("resampler_65_32", profile);
                if (taps.empty()) {
                    taps.resize(65 * 64, 1.0f / 32.0f);
                }
                resamp_65_32 = std::make_unique<openuwb::dsp::RationalResampler65_32Core>(taps);
                // Phase-C experiment switch (default "none" => no call).
                apply_resampler_experiment(*resamp_65_32, exp_fixed_phase);
                if (exp_fixed_phase) {
                    resamp_65_32->set_kernel("transposed");
                }
                experiment_applied_to_core = true;
                work_capacity = openuwb::dsp::RationalResampler65_32Core::expected_output_length(
                    native_capacity, taps.size()) + 256;
            } else {
                work_capacity = static_cast<size_t>(std::ceil(
                    static_cast<double>(native_capacity) * (cfg_.work_rate / cfg_.native_rate))) + 512;
            }
        }

        cf32_native.assign(native_capacity, std::complex<float>(0.0f, 0.0f));
        cf32_work.assign(work_capacity, std::complex<float>(0.0f, 0.0f));
        sic_out.assign(work_capacity, std::complex<float>(0.0f, 0.0f));
        sic_ihat.assign(work_capacity, std::complex<float>(0.0f, 0.0f));

        if (run_sic) {
            if (cfg_.consumer_mode == ConsumerMode::SicAndDemod &&
                cfg_.sic_sync_template_file.empty()) {
                sic_sync_tmpl = build_sic_sync_template(
                    worker_sic_cfg.comm_code, worker_sic_cfg.sfd_mode);
            } else {
                load_sync_pulse_template(sic_sync_tmpl, cfg_.sic_sync_template_file);
            }

            const size_t sic_reps = std::max<size_t>(1, worker_sic_cfg.sync_reps);
            sic_preamble_tmpl.reserve(sic_reps * sic_sync_tmpl.size());
            for (size_t rep = 0; rep < sic_reps; ++rep) {
                sic_preamble_tmpl.insert(sic_preamble_tmpl.end(),
                                         sic_sync_tmpl.begin(), sic_sync_tmpl.end());
            }

            sic_templates.sync = sic_sync_tmpl.data();
            sic_templates.sync_len = sic_sync_tmpl.size();
            sic_templates.preamble = sic_preamble_tmpl.data();
            sic_templates.preamble_len = sic_preamble_tmpl.size();

            if (cfg_.consumer_mode == ConsumerMode::SicAndDemod) {
                worker_sic_sfd = (worker_sic_cfg.sfd_mode && *worker_sic_cfg.sfd_mode)
                    ? worker_sic_cfg.sfd_mode
                    : "4z2";
                worker_sic_cfg.sfd_mode = worker_sic_sfd.c_str();
                worker_sic_cfg.sync_reps = sic_reps;
                worker_sic_cfg.sample_rate = openuwb::hrp::kHrpWorkSampleRateHz;
                worker_sic_cfg.samples_per_symbol = openuwb::hrp::kHrpSamplesPerSymbol;
                worker_sic_cfg.allow_partial_window_clip = true;
                if (worker_sic_cfg.max_window_samples == 0)
                    worker_sic_cfg.max_window_samples = work_capacity;
                if (worker_sic_cfg.max_packet_samples == 0)
                    worker_sic_cfg.max_packet_samples = work_capacity;
                if (worker_sic_cfg.roi_hi <= worker_sic_cfg.roi_lo) {
                    worker_sic_cfg.roi_lo = 0;
                    worker_sic_cfg.roi_hi = static_cast<int64_t>(worker_sic_cfg.max_window_samples);
                }
                if (worker_sic_cfg.sub_roi_hi <= worker_sic_cfg.sub_roi_lo) {
                    worker_sic_cfg.sub_roi_lo = 0;
                    worker_sic_cfg.sub_roi_hi = static_cast<int64_t>(worker_sic_cfg.max_window_samples);
                }
            }

            prepare_sic_unified(worker_sic_cfg, sic_templates, sic_scratch);
        }

        if (run_legacy_radar) {
            load_sync_pulse_template(radar_sync_tmpl);

            prepare_radar_cir_core(cfg_.radar_cfg, radar_sync_tmpl.data(),
                                   cfg_.radar_cfg.samples_per_symbol,
                                   cfg_.radar_cfg.cir_pre,
                                   cfg_.radar_cfg.cir_post,
                                   radar_scratch);
        }

        if (run_demod) {
            demod_tmpl = build_normalized_sync_template(
                demod_prof.frame.code_index, demod_prof.frame.sfd_mode.c_str());
            demod_scratch.reserve(work_capacity);
            if (demod_prof.cir.pre_samples + demod_prof.cir.post_samples > 64) {
                demod_prof.cir.pre_samples = 8;
                demod_prof.cir.post_samples = 30;
            }
            if (cfg_.cir_sink != nullptr) {
                const int8_t* pcode = openuwb::hrp::GetPreambleCode(demod_prof.frame.code_index);
                if (pcode && cir::prepare_sync_cir_code(
                                 pcode, openuwb::hrp::kHrpIpatovLength, sync_code)) {
                    const size_t want_pre =
                        (cfg_.radar_cfg.cir_pre + cfg_.radar_cfg.cir_post > 0)
                            ? cfg_.radar_cfg.cir_pre
                            : demod_prof.cir.pre_samples;
                    const size_t want_post =
                        (cfg_.radar_cfg.cir_pre + cfg_.radar_cfg.cir_post > 0)
                            ? cfg_.radar_cfg.cir_post
                            : demod_prof.cir.post_samples;
                    sync_cir_scratch.reserve(
                        openuwb::hrp::kHrpSamplesPerSymbol, want_pre + want_post);
                    has_sync_code = true;
                }
            }
        }
    } catch (const std::exception& e) {
        barrier_.publish_state(worker_id, WorkerReadyState::Failed, e.what());
        return;
    } catch (...) {
        barrier_.publish_state(
            worker_id, WorkerReadyState::Failed,
            "unknown exception during worker initialisation");
        return;
    }

    // Everything this worker needs is in place: from here on the RX producer
    // may read the source and hand windows over.
    //
    // Record what this worker ACTUALLY applied before the ready handshake, so
    // applied_resampler_experiment(w) is stable for readers that only
    // synchronise through wait_ready() / wait().
    {
        const std::string applied =
            experiment_applied_to_core
                ? std::string(resampler_experiment_name(resampler_experiment))
                : std::string("none");
        barrier_.set_applied(worker_id, applied);
    }
    barrier_.publish_state(worker_id, WorkerReadyState::Ready, std::string());

    const float scale = (cfg_.scale_mode == Sc16ScaleMode::UnitRange) ? (1.0f / 32768.0f) : 1.0f;

    // B2: one boolean, evaluated once per worker, so the disabled path costs a
    // single predictable test per window.
    const bool dump_enabled = (!cfg_.iq_dump_dir.empty() && cfg_.iq_dump_windows > 0);

    // Idle backoff (Stage C3a): a bounded number of yields absorbs
    // sub-microsecond publish gaps, then the worker sleeps in short
    // slices instead of busy-spinning (which starved the producer and
    // blew up TSan shadow churn/timeouts).  Wake latency stays ~100 us.
    int idle_spins = 0;
    while (true) {
        Sc16WindowSlot* slot = my_pool->acquire_ready_slot();
        if (!slot) {
            // Exit gate is rx_finished_ ONLY.  stop_requested_ must not stop
            // a worker: the RX producer may already be past its own stop
            // check and still admit+publish one more window into this pool.
            // Leaving it unprocessed would break the ledger invariant
            // admitted == completed + failed + invalid_gap_after.
            if (rx_finished_.load(std::memory_order_acquire)) {
                // Double-check after observing the finish flag: the producer
                // publishes slots before setting rx_finished_, but a slot
                // could have been published between our two reads.
                slot = my_pool->acquire_ready_slot();
                if (!slot) {
                    break;
                }
            } else {
                if (++idle_spins < 64) {
                    std::this_thread::yield();
                } else {
                    std::this_thread::sleep_for(
                        std::chrono::microseconds(100));
                }
                continue;
            }
        }
        idle_spins = 0;

        auto t_start = std::chrono::steady_clock::now();
        WindowResult res;
        res.window_id = slot->window_id;
        res.worker_id = worker_id;
        res.native_start_abs = slot->native_start_abs;
        res.native_sample_count = slot->native_count;
        // Same clock reading that commit_result()/queue_us use: the RX thread
        // stored it in the slot right before publishing.
        res.rx_push_time = slot->push_time;
        res.worker_start_time = t_start;
        res.timing.queue_us = std::chrono::duration<double, std::micro>(t_start - slot->push_time).count();

        // 1 & 2. Fused SC16 -> Work Resample or Direct SC16 -> CF32 Convert
        const std::complex<float>* dsp_in = nullptr;
        size_t dsp_n = 0;

        if (need_resample) {
            auto t_resamp_start = std::chrono::steady_clock::now();
            if (resamp_65_48) {
                dsp_n = openuwb::dsp::resample_sc16_window(*resamp_65_48,
                    slot->sc16_samples.data(), slot->native_count, scale, cf32_work);
                dsp_in = cf32_work.data();
            } else if (resamp_65_32) {
                dsp_n = openuwb::dsp::resample_sc16_window(*resamp_65_32,
                    slot->sc16_samples.data(), slot->native_count, scale, cf32_work);
                dsp_in = cf32_work.data();
            } else {
                if (cf32_native.size() < slot->native_count) {
                    cf32_native.resize(slot->native_count);
                }
                sc16_to_cf32(slot->sc16_samples.data(), cf32_native.data(), slot->native_count, scale);
                dsp_in = cf32_native.data();
                dsp_n = slot->native_count;
            }
            auto t_resamp_end = std::chrono::steady_clock::now();
            res.timing.convert_us = 0.0;
            res.timing.resample_us = std::chrono::duration<double, std::micro>(t_resamp_end - t_resamp_start).count();
        } else {
            // Direct SC16 -> CF32 without resampling
            auto t_conv_start = std::chrono::steady_clock::now();
            if (cf32_native.size() < slot->native_count) {
                cf32_native.resize(slot->native_count);
            }
            sc16_to_cf32(slot->sc16_samples.data(), cf32_native.data(), slot->native_count, scale);
            auto t_conv_end = std::chrono::steady_clock::now();
            res.timing.convert_us = std::chrono::duration<double, std::micro>(t_conv_end - t_conv_start).count();
            res.timing.resample_us = 0.0;
            dsp_in = cf32_native.data();
            dsp_n = slot->native_count;
        }

        // 2b. Diagnostic IQ dump (default off): the exact CF32 samples that
        // SIC/radar are about to consume, written before any of that work runs.
        // The dump duration is kept out of every service timer below and is
        // subtracted from e2e_us (it is file I/O, not pipeline work).
        double iq_dump_us = 0.0;
        if (dump_enabled &&
            (cfg_.iq_dump_window_limit == 0 ||
             res.window_id < static_cast<uint64_t>(cfg_.iq_dump_window_limit))) {
            if (iq_dump_started_.fetch_add(1, std::memory_order_relaxed) <
                static_cast<uint64_t>(cfg_.iq_dump_windows)) {
                const auto t_dump = std::chrono::steady_clock::now();
                if (write_iq_dump(res.window_id, dsp_in, dsp_n)) {
                    iq_dump_written_.fetch_add(1, std::memory_order_relaxed);
                }
                iq_dump_us = std::chrono::duration<double, std::micro>(
                                 std::chrono::steady_clock::now() - t_dump)
                                 .count();
            }
        }

        // 3. SIC processing
        if (run_sic) {
            auto t_sic_start = std::chrono::steady_clock::now();
            res.sic_executed = true;

            if (sic_out.size() < dsp_n) {
                sic_out.resize(dsp_n);
            }
            if (sic_ihat.size() < dsp_n) {
                sic_ihat.resize(dsp_n);
            }

            sic::SicUnifiedResult sic_res;
            sic_res.out = sic_out.data();
            sic_res.i_hat = sic_ihat.data();

            sic::SicUnifiedConfig call_cfg = worker_sic_cfg;
            if (cfg_.consumer_mode == ConsumerMode::SicAndDemod) {
                call_cfg.roi_lo = std::max<int64_t>(
                    0, std::min<int64_t>(call_cfg.roi_lo, static_cast<int64_t>(dsp_n)));
                call_cfg.roi_hi = std::min<int64_t>(
                    static_cast<int64_t>(dsp_n), call_cfg.roi_hi);
                if (call_cfg.roi_hi <= call_cfg.roi_lo) {
                    call_cfg.roi_lo = 0;
                    call_cfg.roi_hi = static_cast<int64_t>(dsp_n);
                }
                call_cfg.sub_roi_lo = std::max<int64_t>(
                    0, std::min<int64_t>(call_cfg.sub_roi_lo, static_cast<int64_t>(dsp_n)));
                call_cfg.sub_roi_hi = std::min<int64_t>(
                    static_cast<int64_t>(dsp_n), call_cfg.sub_roi_hi);
                if (call_cfg.sub_roi_hi <= call_cfg.sub_roi_lo) {
                    call_cfg.sub_roi_lo = 0;
                    call_cfg.sub_roi_hi = static_cast<int64_t>(dsp_n);
                }
                call_cfg.observed_end_sample = 0;
            }

            bool sic_ok = sic::sic_process_unified(
                dsp_in, dsp_n, sic_templates, call_cfg, sic_scratch, sic_res);

            auto t_sic_end = std::chrono::steady_clock::now();
            res.timing.sic_us = std::chrono::duration<double, std::micro>(t_sic_end - t_sic_start).count();

            if (sic_ok) {
                res.sic_committed = sic_res.committed;
                res.actual_suppression_db = static_cast<float>(sic_res.suppression_db);
                res.sic_status = sic_res.reason ? sic_res.reason : "";
                if (sic_res.committed) {
                    dsp_in = sic_out.data();
                }
            } else {
                res.sic_status = "sic_process_failed";
            }
        }

        // 4. Sensing CIR / Standard Demodulation processing
        if (run_legacy_radar) {
            auto t_sens_start = std::chrono::steady_clock::now();
            res.radar_executed = true;

            double rate_ratio = cfg_.work_rate / cfg_.native_rate;
            int64_t pred_sfd = static_cast<int64_t>(std::llround(static_cast<double>(cfg_.pre_guard_samples) * rate_ratio)) +
                               static_cast<int64_t>(cfg_.radar_cfg.sync_repetitions * cfg_.radar_cfg.samples_per_symbol);

            sensing::RadarCirResult cir_res;
            bool cir_ok = sensing::radar_cir_one(
                dsp_in, dsp_n, pred_sfd, cfg_.radar_cfg, radar_scratch, cir_res);

            auto t_sens_end = std::chrono::steady_clock::now();
            res.timing.sensing_us = std::chrono::duration<double, std::micro>(t_sens_end - t_sens_start).count();

            if (cir_ok && cir_res.status == sensing::RadarCirStatus::Ok) {
                res.radar_sfd_found = (cir_res.sfd_start_sample >= 0);
                res.radar_peak_metric = cir_res.peak_abs;
                res.radar_detected_start = cir_res.preamble_start_sample;
            } else {
                res.radar_sfd_found = false;
                res.radar_peak_metric = 0.0f;
                res.radar_detected_start = -1;
            }

            if (cfg_.cir_sink != nullptr) {
                res.has_cir_record = true;
                res.cir_pre_samples = cfg_.radar_cfg.cir_pre;
                res.cir_post_samples = cfg_.radar_cfg.cir_post;
                res.cir_axis_origin = cir_res.cir_origin_sample;
                res.cir_detected_sync_origin = cir_res.preamble_start_sample;
                res.cir_samples_per_symbol =
                    static_cast<double>(cfg_.radar_cfg.samples_per_symbol);
                res.cir_estimator_us = static_cast<uint32_t>(res.timing.sensing_us);
                res.demod_sfd_metric = cir_res.sfd_metric;
                if (cir_ok && cir_res.status == sensing::RadarCirStatus::Ok &&
                    cir_res.tap_count > 0 &&
                    cir_res.tap_count <= radar_scratch.cir.raw_taps.size() &&
                    cir_res.tap_count <= radar_scratch.cir.norm_taps.size()) {
                    res.cir_status = cir::CirStatus::Ok;
                    res.cir_peak_tap = cir_res.peak_tap;
                    res.cir_peak_abs = cir_res.peak_abs;
                    res.cir_raw_l2_norm = cir_res.raw_l2_norm;
                    res.cir_valid_repetitions = cir_res.valid_repetitions;
                    res.cir_raw_taps.assign(
                        radar_scratch.cir.raw_taps.begin(),
                        radar_scratch.cir.raw_taps.begin() +
                            static_cast<std::ptrdiff_t>(cir_res.tap_count));
                    res.cir_norm_taps.assign(
                        radar_scratch.cir.norm_taps.begin(),
                        radar_scratch.cir.norm_taps.begin() +
                            static_cast<std::ptrdiff_t>(cir_res.tap_count));
                } else if (cir_res.status == sensing::RadarCirStatus::SfdFailed) {
                    res.cir_status = cir::CirStatus::SfdFailed;
                } else if (cir_res.status == sensing::RadarCirStatus::TimingFailed) {
                    res.cir_status = cir::CirStatus::TimingFailed;
                } else {
                    res.cir_status = cir::CirStatus::CirFailed;
                }
            }
        } else if (run_demod) {
            auto t_sens_start = std::chrono::steady_clock::now();
            res.radar_executed = true;
            res.demod_executed = true;

            const int64_t pred_start =
                (demod_prof.timing.sync_strategy == openuwb::hrp::rx::SyncStrategy::Locked)
                    ? static_cast<int64_t>(std::llround(
                          static_cast<double>(cfg_.pre_guard_samples) *
                          (cfg_.work_rate / cfg_.native_rate)))
                    : -1;

            openuwb::hrp::rx::DemodResult d_res = openuwb::hrp::rx::demodulate_burst(
                dsp_in, dsp_n, demod_prof, res.window_id,
                pred_start, 0, demod_tmpl, demod_scratch);

            res.demod_status = d_res.status;
            res.demod_fcs_pass = (d_res.payload.ok && d_res.payload.fcs_pass);
            res.demod_cfo_hz = d_res.cfo.ok ? d_res.cfo.cfo_hz : 0.0;
            res.demod_sfd_metric = d_res.sfd.metric;
            if (res.demod_fcs_pass) {
                res.demod_psdu = d_res.payload.bytes;
            }

            res.radar_sfd_found = d_res.sfd.ok;
            res.radar_peak_metric = d_res.cir.cir_peak_metric;
            res.radar_detected_start = d_res.timing.preamble_start_sample;

            if (cfg_.cir_sink != nullptr) {
                res.has_cir_record = true;
                res.cir_detected_sync_origin = d_res.timing.preamble_start_sample;
                res.cir_samples_per_symbol =
                    (d_res.timing.measured_period > 0.0)
                        ? d_res.timing.measured_period
                        : static_cast<double>(openuwb::hrp::kHrpSamplesPerSymbol);
                res.cir_estimator_us = static_cast<uint32_t>(d_res.cir.cir_estimate_us);

                const size_t want_pre =
                    (cfg_.radar_cfg.cir_pre + cfg_.radar_cfg.cir_post > 0)
                        ? cfg_.radar_cfg.cir_pre
                        : demod_prof.cir.pre_samples;
                const size_t want_post =
                    (cfg_.radar_cfg.cir_pre + cfg_.radar_cfg.cir_post > 0)
                        ? cfg_.radar_cfg.cir_post
                        : demod_prof.cir.post_samples;
                res.cir_pre_samples = want_pre;
                res.cir_post_samples = want_post;

                if (d_res.cir.ok &&
                    want_pre == demod_prof.cir.pre_samples &&
                    want_post == demod_prof.cir.post_samples &&
                    !d_res.cir.cir_raw_taps.empty() &&
                    d_res.cir.cir_raw_taps.size() == d_res.cir.cir_norm_taps.size()) {
                    res.cir_status = cir::CirStatus::Ok;
                    res.cir_axis_origin = d_res.cir.cir_axis_origin;
                    res.cir_peak_tap = d_res.cir.peak_tap;
                    res.cir_peak_abs = d_res.cir.cir_peak_metric;
                    res.cir_raw_l2_norm = d_res.cir.raw_l2_norm;
                    res.cir_valid_repetitions = d_res.cir.valid_repetitions;
                    res.cir_raw_taps = d_res.cir.cir_raw_taps;
                    res.cir_norm_taps = d_res.cir.cir_norm_taps;
                } else if (has_sync_code &&
                           d_res.timing.ok &&
                           d_res.timing.preamble_start_sample >= 0) {
                    cir::SyncCirRequest req;
                    req.cir_axis_origin = d_res.timing.preamble_start_sample;
                    req.samples_per_symbol = res.cir_samples_per_symbol;
                    req.total_repetitions = demod_prof.frame.sync_repetitions;
                    req.skip_initial = cfg_.radar_cfg.cir_skip_initial;
                    req.max_repetitions = cfg_.radar_cfg.cir_repetitions;
                    req.pre = want_pre;
                    req.post = want_post;
                    req.cfo_hz = res.demod_cfo_hz;
                    req.sample_rate_hz = demod_prof.sample_rate;

                    cir::SyncCirOutput sc_out;
                    if (cir::estimate_sync_cir(
                            dsp_in, dsp_n, req, sync_code, sync_cir_scratch, sc_out) &&
                        sc_out.status == cir::CirStatus::Ok &&
                        sc_out.tap_count > 0) {
                        res.cir_status = cir::CirStatus::Ok;
                        res.cir_axis_origin = req.cir_axis_origin;
                        res.cir_peak_tap = sc_out.peak_tap;
                        res.cir_peak_abs = sc_out.peak_abs;
                        res.cir_raw_l2_norm = sc_out.raw_l2_norm;
                        res.cir_valid_repetitions = sc_out.valid_repetitions;
                        res.cir_raw_taps.assign(
                            sync_cir_scratch.raw_taps.begin(),
                            sync_cir_scratch.raw_taps.begin() +
                                static_cast<std::ptrdiff_t>(sc_out.tap_count));
                        res.cir_norm_taps.assign(
                            sync_cir_scratch.norm_taps.begin(),
                            sync_cir_scratch.norm_taps.begin() +
                                static_cast<std::ptrdiff_t>(sc_out.tap_count));
                    } else {
                        res.cir_status = cir::CirStatus::CirFailed;
                    }
                } else if (d_res.status == openuwb::hrp::rx::DemodStatus::SfdFailed) {
                    res.cir_status = cir::CirStatus::SfdFailed;
                } else if (d_res.status == openuwb::hrp::rx::DemodStatus::TimingFailed) {
                    res.cir_status = cir::CirStatus::TimingFailed;
                } else {
                    res.cir_status = cir::CirStatus::CirFailed;
                }
            }

            auto t_sens_end = std::chrono::steady_clock::now();
            res.timing.sensing_us =
                std::chrono::duration<double, std::micro>(t_sens_end - t_sens_start).count();
        }

        auto t_end = std::chrono::steady_clock::now();
        double e2e_us = std::chrono::duration<double, std::micro>(t_end - t_start).count();
        if (iq_dump_us > 0.0) {
            // The diagnostic dump is not pipeline work: keep it out of e2e_us
            // (sic_us/sensing_us/resample_us/convert_us never included it).
            e2e_us -= iq_dump_us;
            if (e2e_us < 0.0) {
                e2e_us = 0.0;
            }
        }
        res.timing.e2e_us = e2e_us;
        res.worker_end_time = t_end;
        res.state = WindowTerminalState::Completed;

        // Release the slot before committing: the RX producer may refill this
        // ring immediately while this worker is busy ordering the result.
        my_pool->release_reading_slot(slot);

        {
            std::lock_guard<std::mutex> lk(ledger_mutex_);
            ledger_.completed_windows++;
        }

        // Contract §1.3: never hold ledger_mutex_ while committing (no lock
        // nesting); commit_result owns the reorder buffer lock.
        commit_result(worker_id, res);
    }
}

// ---------------------------------------------------------------------------
// In-order result commit (reorder buffer + outside-lock publication)
// ---------------------------------------------------------------------------

} // namespace rx
} // namespace runtime
} // namespace openuwb
