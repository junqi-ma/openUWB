/* -*- c++ -*- */
/*
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * UHD SC16 Direct RX and Multi-Core Stream Pipeline implementation.
 * Bypasses GNU Radio scheduler and PMT/PDU messaging overhead.
 */

#include <openuwb/support/sample_rate.h>
#include <openuwb/runtime/rx/scheduled_rx_engine.h>
#include <openuwb/runtime/rx/tone_cancel_source.h>
#include "rx_stream_assembly.h"
#include "reorder_commit_buffer.h"
#include "scheduled_rx_internal.h"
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

namespace openuwb {
namespace runtime { namespace rx {

using openuwb::radio::UhdRxStreamSource;

namespace {


} // namespace
// ScheduledRxLedger
// ---------------------------------------------------------------------------
bool ScheduledRxLedger::verify_invariants(std::string* err) const
{
    uint64_t expected_offered = admitted_windows + dropped_admission +
                                invalid_gap_before_admission + cancelled_windows;
    if (offered_windows != expected_offered) {
        if (err) {
            *err = "Ledger invariant 1 violated: offered (" +
                   std::to_string(offered_windows) + ") != admitted (" +
                   std::to_string(admitted_windows) + ") + dropped (" +
                   std::to_string(dropped_admission) + ") + invalid_gap_before (" +
                   std::to_string(invalid_gap_before_admission) + ") + cancelled (" +
                   std::to_string(cancelled_windows) + ") [sum=" +
                   std::to_string(expected_offered) + "]";
        }
        return false;
    }
    uint64_t expected_admitted = completed_windows + processing_failed +
                                 invalid_gap_after_admission;
    if (admitted_windows != expected_admitted) {
        if (err) {
            *err = "Ledger invariant 2 violated: admitted (" +
                   std::to_string(admitted_windows) + ") != completed (" +
                   std::to_string(completed_windows) + ") + failed (" +
                   std::to_string(processing_failed) + ") + invalid_gap_after (" +
                   std::to_string(invalid_gap_after_admission) + ") [sum=" +
                   std::to_string(expected_admitted) + "]";
        }
        return false;
    }
    return true;
}

// ---------------------------------------------------------------------------
// ScheduledRxEngine
// ---------------------------------------------------------------------------
ScheduledRxEngine::ScheduledRxEngine(const ScheduledRxConfig& cfg)
    : cfg_(cfg),
      running_(false),
      stop_requested_(false),
      rx_finished_(false)
{
    commit_buffer_ = std::make_unique<ReorderCommitBuffer<WindowResult>>();
}

std::vector<WindowResult> ScheduledRxEngine::results() const
{
    std::lock_guard<std::mutex> lk(commit_buffer_->mutex());
    return results_;
}

ScheduledRxEngine::~ScheduledRxEngine()
{
    stop();
    wait();
}

int ScheduledRxEngine::effective_dsp_workers() const
{
    return cfg_.dsp_workers > 1 ? cfg_.dsp_workers : 1;
}

bool ScheduledRxEngine::initialize(std::unique_ptr<IRxStreamSource> custom_source)
{
    if (support::classify_native_rate(cfg_.native_rate) == support::NativeRateProfile::Rate1250M) {
        UWB_LOG_ERR("uhd_pipeline", "ScheduledRxEngine: 1250 MS/s requires offline RX windows");
        return false;
    }

    const int n_workers = effective_dsp_workers();

    // Fail closed (contract §1.4): an explicit affinity list must describe
    // exactly one core per DSP worker.  Silently degrading (e.g. pinning only
    // the first N workers) would hide a configuration error and destroy the
    // core isolation the caller asked for.
    if (!cfg_.cpu_cores_dsp.empty() &&
        static_cast<int>(cfg_.cpu_cores_dsp.size()) != n_workers) {
        UWB_LOG_ERR("uhd_pipeline",
                    "ScheduledRxEngine: cpu_cores_dsp has "
                        << cfg_.cpu_cores_dsp.size() << " entries but dsp_workers="
                        << n_workers
                        << "; exactly one affinity entry per DSP worker is required");
        return false;
    }

    // Phase-C resampler kernel experiment selector: fail closed and loud.  An
    // unknown value is reported exactly once here (not once per worker) and
    // normalised to the default, so it can never be silently accepted as some
    // other experiment.
    {
        const ResamplerExperiment exp =
            parse_resampler_experiment(cfg_.resampler_experiment);
        if (exp == ResamplerExperiment::Invalid) {
            UWB_LOG_WARN("uhd_pipeline",
                         "ScheduledRxEngine: unknown or removed resampler_experiment '"
                             << cfg_.resampler_experiment
                             << "' (accepted: none|fixed_phase; convert_cache/both were "
                                "removed in the 2026-11-15 native cleanup); "
                                "falling back to 'none'");
        }
        cfg_.resampler_experiment = resampler_experiment_name(exp);
    }

    // Shared stream assembly (Stage C3b): custom/replay/UHD selection plus
    // the opt-in fixed-tone decorator live in rx_stream_assembly.cc.  When
    // the decorator is disabled nothing is wrapped, so the data path stays
    // bit-identical.
    {
        RxStreamAssemblyParams params;
        params.custom_source = std::move(custom_source);
        if (cfg_.source_type == StreamSourceType::Replay) {
            params.kind = RxAssemblyKind::Replay;
        } else if (cfg_.source_type == StreamSourceType::UhdDevice) {
            params.kind = RxAssemblyKind::UhdDevice;
        } else if (!params.custom_source) {
            return false;
        }
        params.replay_file = cfg_.replay_file;
        params.native_rate_hz = cfg_.native_rate;
        params.paced_replay = cfg_.paced_replay;
        params.uhd = cfg_;
        params.tone_enable = cfg_.fixed_tone_cancel_enable;
        params.tone_frequency_hz = cfg_.fixed_tone_cancel_frequency_hz;
        params.tone_period_s = cfg_.fixed_tone_cancel_period_s;
        params.tone_training_s = cfg_.fixed_tone_cancel_training_s;
        params.tone_set_crossfade = true;
        params.tone_crossfade_samples = cfg_.fixed_tone_cancel_crossfade_samples;
        params.tone_block_samples = cfg_.fixed_tone_cancel_block_samples;
        params.tone_queue_blocks = cfg_.fixed_tone_cancel_queue_blocks;
        auto assembled = assemble_rx_stream(std::move(params));
        if (!assembled) {
            UWB_LOG_ERR("uhd_pipeline",
                        "ScheduledRxEngine: stream assembly failed: "
                            << assembled.error().message);
            return false;
        }
        source_ = std::move(assembled.value().source);
        fixed_tone_source_ = assembled.value().tone_source;
    }

    // Contract C1: one lock-free SPSC ring per worker.  pools_[w] is produced
    // only by rx_thread_ and consumed only by dsp_threads_[w], so the
    // single-producer / single-consumer guarantee is preserved per pool.
    const size_t slot_cap = cfg_.native_window_capacity();
    pools_.clear();
    pools_.reserve(static_cast<size_t>(n_workers));
    for (int w = 0; w < n_workers; ++w) {
        pools_.push_back(
            std::make_unique<Sc16WindowRingPool>(cfg_.pool_capacity, slot_cap));
    }

    // Contract C3: burst workers always run the flat single-threaded AVX2
    // macroblock kernel (set_num_workers(1) per worker core); the former
    // resampler_workers config entry was always forced to 1 here and has been
    // REMOVED in the 2026-11-15 native cleanup.

    // Restart safety: the reorder buffer starts empty and anchored at
    // window 0 (shared ReorderCommitBuffer, Stage C3b).
    commit_buffer_->reset();
    {
        std::lock_guard<std::mutex> lk(commit_buffer_->mutex());
        results_.clear();
    }

    // A2: a fresh ready epoch.  Nothing is started here -- initialize() only
    // prepares memory and the source; start() spawns the threads.  The
    // applied-experiment records stay empty until a worker actually applies
    // its switch, so applied_resampler_experiment() reports "empty before
    // start" (shared WorkerReadyBarrier, Stage C3b).
    barrier_.reset(n_workers);

    // B2: make sure the diagnostic IQ dump directory exists before any worker
    // tries to write into it (single-threaded here, so no creation race).
    if (!cfg_.iq_dump_dir.empty() && cfg_.iq_dump_windows > 0) {
        std::error_code ec;
        std::filesystem::create_directories(cfg_.iq_dump_dir, ec);
        if (ec) {
            UWB_LOG_WARN("uhd_pipeline",
                         "ScheduledRxEngine: cannot create iq_dump_dir '"
                             << cfg_.iq_dump_dir << "': " << ec.message()
                             << " (IQ dumps will fail)");
        }
    }

    if (!source_->open()) {
        return false;
    }

    // R2: a successful open() starts a fresh source lifecycle -- it has neither
    // started streaming nor failed yet, and any message from an earlier run on
    // this object is stale.
    source_started_.store(false, std::memory_order_relaxed);
    source_failed_.store(false, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lk(source_error_mutex_);
        source_error_.clear();
    }

    return true;
}

void ScheduledRxEngine::start()
{
    if (running_.exchange(true)) {
        return;
    }

    const int n_workers = effective_dsp_workers();

    // A2: every start() begins a brand-new ready epoch (shared
    // WorkerReadyBarrier, Stage C3b).  The barrier reset and clearing the
    // stop flag happen before any thread of the new epoch exists; a
    // restarted run must not report the previous run's applied experiment
    // before its workers republish.
    stop_requested_.store(false, std::memory_order_relaxed);
    barrier_.reset(n_workers);
    // Reset before any thread is spawned; release/acquire pairing with the
    // producer store and the worker load below.
    rx_finished_.store(false, std::memory_order_relaxed);

    // R2: every start() is a new run epoch for the source too.  Worker readiness
    // is reset above; the source has not started yet and cannot have failed.
    source_started_.store(false, std::memory_order_relaxed);
    source_failed_.store(false, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lk(source_error_mutex_);
        source_error_.clear();
    }

    // Restart safety: drop any thread handles left over from a previous run.
    dsp_threads_.clear();

    rx_thread_ = std::thread(&ScheduledRxEngine::rx_producer_loop, this);
    // Shared affinity path (Stage C3b); the RX thread historically applied
    // its pin silently, so failures are not logged here.
    (void)apply_named_thread_affinity(cfg_.cpu_core_rx, "uhd_pipeline",
                                      "rx thread", false);

    // The DSP workers apply their own affinity so that affinity_requested /
    // affinity_applied can be reported truthfully from the thread that will
    // actually run the DSP work.
    dsp_threads_.reserve(static_cast<size_t>(n_workers));
    for (int w = 0; w < n_workers; ++w) {
        dsp_threads_.emplace_back(&ScheduledRxEngine::dsp_consumer_loop, this, w);
    }
}

void ScheduledRxEngine::stop()
{
    // signal_stop locks briefly before notifying, preventing a lost
    // wake-up when a waiter is between its predicate check and its wait.
    stop_requested_.store(true, std::memory_order_relaxed);
    barrier_.signal_stop();
    {
        std::lock_guard<std::mutex> lk(commit_buffer_->mutex());
    }
    commit_buffer_->notify_all();
    // Unblock a source that waits on its own condition variable (the
    // fixed-tone stage does) so wait() cannot deadlock behind a read.
    if (source_) {
        source_->request_stop();
    }
}

void ScheduledRxEngine::wait()
{
    if (rx_thread_.joinable()) {
        rx_thread_.join();
    }
    for (auto& th : dsp_threads_) {
        if (th.joinable()) {
            th.join();
        }
    }
    dsp_threads_.clear();

    // Safety net: an admitted window must always reach a terminal state, even
    // if the consumer that owned it exited before draining its pool.
    recover_orphaned_windows();

    // Contract §1.3: after every thread has stopped, force out any tail holes
    // left by max_windows / stop() in ascending window_id order.
    flush_pending_results();

    running_ = false;
    // Every ready state is terminal now; release any wait_ready() caller.
    barrier_.notify_all();
    if (source_) {
        // HEAD semantics: wait() closes the source.  A second start() on the
        // same object therefore sees EOF; call initialize() again (it re-opens
        // the source) to run another pass over the input.
        source_->close();
    }
}

// ---------------------------------------------------------------------------
// Ready barrier / failure propagation (A2)
// ---------------------------------------------------------------------------
// R2: ready_ok() answers exactly one question -- did the DSP workers finish
// their readiness barrier?  It deliberately says nothing about the source:
// "all workers ready" stays true even after a source that started later died.
// Callers that gate on overall health must combine it with failed().
// (Barrier mechanics live in WorkerReadyBarrier, Stage C3b.)
bool ScheduledRxEngine::ready_ok() const
{
    return barrier_.ready_ok() && !barrier_.any_failed();
}

// R2: overall failure state.  A worker Failed state and a fatal source error
// are independent facts that both make the run unusable, so failed() reports
// either of them.
bool ScheduledRxEngine::failed() const
{
    if (barrier_.any_failed()) {
        return true;
    }
    return source_failed();
}

std::string ScheduledRxEngine::init_error() const
{
    const std::string worker_error = barrier_.first_failure();
    if (!worker_error.empty()) {
        return worker_error;
    }
    // R2: no worker error -- fall back to a source start/fatal error so
    // init_error() is never silently empty when the run actually failed.
    return source_error();
}

// ---------------------------------------------------------------------------
// R2: source lifecycle (started / failed / error)
//
// start_stream() runs on the RX thread behind the worker-ready barrier, so a
// UHD stream-command failure used to be visible only as a stderr line.  These
// accessors separate "the source never started" from "the source started and
// then failed" and are safe to read after wait() (the RX thread writes the
// message under source_error_mutex_ and publishes source_failed_ with release).
// ---------------------------------------------------------------------------
bool ScheduledRxEngine::source_started() const
{
    return source_started_.load(std::memory_order_acquire);
}

bool ScheduledRxEngine::source_failed() const
{
    return source_failed_.load(std::memory_order_acquire);
}

std::string ScheduledRxEngine::source_error() const
{
    std::lock_guard<std::mutex> lk(source_error_mutex_);
    return source_error_;
}

void ScheduledRxEngine::set_source_error(const std::string& msg)
{
    {
        std::lock_guard<std::mutex> lk(source_error_mutex_);
        // Keep the first (root cause) message; later symptoms must not hide it.
        if (source_error_.empty()) {
            source_error_ = msg;
        }
    }
    source_failed_.store(true, std::memory_order_release);
}

std::string ScheduledRxEngine::applied_resampler_experiment(int worker_id) const
{
    return barrier_.applied(worker_id);
}

bool ScheduledRxEngine::wait_ready(unsigned timeout_ms)
{
    // True only if every worker is Ready and none failed.  A stop that
    // arrived before the workers finished keeping state Pending therefore
    // returns false; a later call (e.g. after wait()) simply observes the
    // final state.
    return barrier_.wait_ready(timeout_ms, &stop_requested_);
}

RxDiagnostics ScheduledRxEngine::rx_diagnostics() const
{
    RxDiagnostics v;
    v.enabled = cfg_.enable_rx_diagnostics;
    v.read_calls = rx_acc_.read_calls.load(std::memory_order_relaxed);
    v.samples_read = rx_acc_.samples_read.load(std::memory_order_relaxed);
    v.bytes_read = rx_acc_.bytes_read.load(std::memory_order_relaxed);
    v.windows_published = rx_acc_.windows_published.load(std::memory_order_relaxed);
    v.windows_dropped = rx_acc_.windows_dropped.load(std::memory_order_relaxed);
    v.slot_copy_bytes = rx_acc_.slot_copy_bytes.load(std::memory_order_relaxed);
    v.stream_buf_resize_count =
        rx_acc_.stream_buf_resize_count.load(std::memory_order_relaxed);
    v.stream_buf_zero_init_bytes =
        rx_acc_.stream_buf_zero_init_bytes.load(std::memory_order_relaxed);
    v.compact_move_bytes = rx_acc_.compact_move_bytes.load(std::memory_order_relaxed);
    v.max_buffered_samples =
        rx_acc_.max_buffered_samples.load(std::memory_order_relaxed);
    v.read_us = 1e-3 * static_cast<double>(rx_acc_.read_ns.load(std::memory_order_relaxed));
    v.assemble_us =
        1e-3 * static_cast<double>(rx_acc_.assemble_ns.load(std::memory_order_relaxed));
    v.slot_copy_us =
        1e-3 * static_cast<double>(rx_acc_.slot_copy_ns.load(std::memory_order_relaxed));
    v.dispatch_us =
        1e-3 * static_cast<double>(rx_acc_.dispatch_ns.load(std::memory_order_relaxed));
    v.ledger_wait_us =
        1e-3 * static_cast<double>(rx_acc_.ledger_wait_ns.load(std::memory_order_relaxed));
    {
        std::lock_guard<std::mutex> lk(diag_mutex_);
        rx_diag_view_ = v;
    }
    return v;
}

CommitDiagnostics ScheduledRxEngine::commit_diagnostics() const
{
    CommitDiagnostics v;
    v.enabled = cfg_.enable_commit_diagnostics;
    v.commit_calls = commit_acc_.commit_calls.load(std::memory_order_relaxed);
    v.results_emitted = commit_acc_.results_emitted.load(std::memory_order_relaxed);
    v.max_out_of_order_span =
        commit_acc_.max_out_of_order_span.load(std::memory_order_relaxed);
    v.max_pending_results =
        commit_acc_.max_pending_results.load(std::memory_order_relaxed);
    v.reorder_backpressure_waits =
        commit_acc_.reorder_backpressure_waits.load(std::memory_order_relaxed);
    v.reorder_overflow_drops =
        commit_acc_.reorder_overflow_drops.load(std::memory_order_relaxed);
    v.lock_wait_us =
        1e-3 * static_cast<double>(commit_acc_.lock_wait_ns.load(std::memory_order_relaxed));
    v.reorder_us =
        1e-3 * static_cast<double>(commit_acc_.reorder_ns.load(std::memory_order_relaxed));
    v.callback_us =
        1e-3 * static_cast<double>(commit_acc_.callback_ns.load(std::memory_order_relaxed));
    {
        std::lock_guard<std::mutex> lk(diag_mutex_);
        commit_diag_view_ = v;
    }
    return v;
}

void ScheduledRxEngine::reset_diagnostics()
{
    auto zero = [](std::atomic<uint64_t>& a) { a.store(0, std::memory_order_relaxed); };

    zero(rx_acc_.read_calls);
    zero(rx_acc_.samples_read);
    zero(rx_acc_.bytes_read);
    zero(rx_acc_.windows_published);
    zero(rx_acc_.windows_dropped);
    zero(rx_acc_.slot_copy_bytes);
    zero(rx_acc_.stream_buf_resize_count);
    zero(rx_acc_.stream_buf_zero_init_bytes);
    zero(rx_acc_.compact_move_bytes);
    zero(rx_acc_.max_buffered_samples);
    zero(rx_acc_.read_ns);
    zero(rx_acc_.assemble_ns);
    zero(rx_acc_.slot_copy_ns);
    zero(rx_acc_.dispatch_ns);
    zero(rx_acc_.ledger_wait_ns);

    zero(commit_acc_.commit_calls);
    zero(commit_acc_.results_emitted);
    zero(commit_acc_.max_out_of_order_span);
    zero(commit_acc_.max_pending_results);
    zero(commit_acc_.reorder_backpressure_waits);
    zero(commit_acc_.reorder_overflow_drops);
    zero(commit_acc_.lock_wait_ns);
    zero(commit_acc_.reorder_ns);
    zero(commit_acc_.callback_ns);

    zero(iq_dump_started_);
    zero(iq_dump_written_);

    {
        std::lock_guard<std::mutex> lk(diag_mutex_);
        rx_diag_view_ = RxDiagnostics{};
        commit_diag_view_ = CommitDiagnostics{};
    }
}

bool ScheduledRxEngine::write_iq_dump(uint64_t window_id,
                                    const std::complex<float>* data,
                                    size_t n) const
{
    // Shared writer (Stage C3b): win_<id>_<tag>.cf32 under cfg_.iq_dump_dir.
    return write_window_iq_dump(cfg_.iq_dump_dir, cfg_.iq_dump_tag,
                                window_id, data, n);
}



} // namespace rx
} // namespace runtime
} // namespace openuwb
