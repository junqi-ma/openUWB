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
#include "reorder_commit_buffer.h"

namespace openuwb {
namespace runtime { namespace rx {
#include "reorder_commit_buffer.h"

void ScheduledRxEngine::recover_orphaned_windows()
{
    for (size_t w = 0; w < pools_.size(); ++w) {
        while (Sc16WindowSlot* slot = pools_[w]->acquire_ready_slot()) {
            WindowResult res;
            res.window_id = slot->window_id;
            res.worker_id = static_cast<int>(w);
            res.native_start_abs = slot->native_start_abs;
            res.native_sample_count = slot->native_count;
            res.rx_push_time = slot->push_time;
            res.state = WindowTerminalState::ProcessingFailed;
            res.sic_status = "orphaned_after_worker_exit";
            pools_[w]->release_reading_slot(slot);
            {
                std::lock_guard<std::mutex> lk(ledger_mutex_);
                ledger_.processing_failed++;
            }
            commit_result(static_cast<int>(w), res);
        }
    }
}

// ---------------------------------------------------------------------------
// Diagnostics
// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// In-order result commit (reorder buffer + outside-lock publication)
// ---------------------------------------------------------------------------
void ScheduledRxEngine::emit_batch_unlocked(
    std::vector<std::unique_ptr<WindowResult>>& batch,
    bool diag,
    std::atomic<uint64_t>* lock_wait_ns)
{
    if (batch.empty()) {
        return;
    }
    uint64_t callback_ns = 0;
    for (auto& item : batch) {
        if (!item) {
            continue;
        }
        if (diag) {
            commit_acc_.results_emitted.fetch_add(1, std::memory_order_relaxed);
        }
        item->commit_time = std::chrono::steady_clock::now();
        if (cfg_.cir_sink != nullptr && item->has_cir_record) {
            cir::CirRecord rec;
            rec.status = item->cir_status;
            rec.source_mode = cfg_.cir_source_mode;
            rec.seq_id = item->window_id;
            rec.pre_samples = item->cir_pre_samples;
            rec.post_samples = item->cir_post_samples;
            rec.cir_axis_origin = item->cir_axis_origin;
            rec.detected_sync_origin = item->cir_detected_sync_origin;
            rec.cfo_hz = item->demod_cfo_hz;
            rec.samples_per_symbol = item->cir_samples_per_symbol;
            rec.center_freq_hz = cfg_.uhd_center_freq;
            rec.rx_time_ticks = item->native_start_abs;
            rec.sfd_metric = item->demod_sfd_metric;
            rec.estimator_us = item->cir_estimator_us;
            rec.repetition_index = 0xFFFF;
            rec.repetition_count = static_cast<uint16_t>(item->cir_valid_repetitions);
            rec.valid_repetitions = item->cir_valid_repetitions;
            if (item->cir_status == cir::CirStatus::Ok &&
                !item->cir_raw_taps.empty() &&
                item->cir_raw_taps.size() == item->cir_norm_taps.size()) {
                rec.raw_taps = item->cir_raw_taps.data();
                rec.norm_taps = item->cir_norm_taps.data();
                rec.tap_count = item->cir_raw_taps.size();
                rec.peak_tap = item->cir_peak_tap;
                rec.peak_abs = item->cir_peak_abs;
                rec.raw_l2_norm = item->cir_raw_l2_norm;
            }
            cfg_.cir_sink->emit(rec);
        }
        if (result_cb_) {
            // Invoked outside the buffer lock by the single active publisher so
            // observers always see strict window_id order without blocking
            // concurrent commit_result() insertions.  *item lives on the heap
            // inside `batch` for the entire callback.
            const auto t_cb = diag ? std::chrono::steady_clock::now()
                                   : std::chrono::steady_clock::time_point{};
            result_cb_(*item);
            const auto t_cb_done = std::chrono::steady_clock::now();
            if (diag) {
                callback_ns += elapsed_ns(t_cb, t_cb_done);
            }
            // Stamped after the callback returned so retained results record
            // the full commit boundary (including callback duration).
            item->commit_time = t_cb_done;
        }
    }
    if (diag && callback_ns > 0) {
        commit_acc_.callback_ns.fetch_add(callback_ns, std::memory_order_relaxed);
    }
    if (cfg_.retain_results) {
        ScopedLockWait lk(commit_buffer_->mutex(), lock_wait_ns);
        const auto t_ret = diag ? std::chrono::steady_clock::now()
                                : std::chrono::steady_clock::time_point{};
        for (auto& item : batch) {
            if (item) {
                results_.push_back(std::move(*item));
            }
        }
        if (diag) {
            commit_acc_.reorder_ns.fetch_add(
                elapsed_ns(t_ret, std::chrono::steady_clock::now()),
                std::memory_order_relaxed);
        }
    }
}

void ScheduledRxEngine::commit_result(int worker_id, const WindowResult& res)
{
    const bool diag = cfg_.enable_commit_diagnostics;
    std::atomic<uint64_t>* lock_wait_ns = diag ? &commit_acc_.lock_wait_ns : nullptr;
    if (diag) {
        commit_acc_.commit_calls.fetch_add(1, std::memory_order_relaxed);
    }

    auto stored = std::make_unique<WindowResult>(res);
    stored->worker_id = worker_id;

    {
        ScopedLockWait lk(commit_buffer_->mutex(), lock_wait_ns);
        const auto t_reorder0 = diag ? std::chrono::steady_clock::now()
                                     : std::chrono::steady_clock::time_point{};
        uint64_t rel = 0;
        size_t buffered_after = 0;
        if (!commit_buffer_->insert_locked(std::move(stored), res.window_id,
                                           rel, buffered_after)) {
            return; // duplicate/late: next in-order id already passed it
        }
        if (diag) {
            note_peak(commit_acc_.max_out_of_order_span, rel);
            note_peak(commit_acc_.max_pending_results,
                      static_cast<uint64_t>(buffered_after));
            commit_acc_.reorder_ns.fetch_add(
                elapsed_ns(t_reorder0, std::chrono::steady_clock::now()),
                std::memory_order_relaxed);
        }
        if (commit_buffer_->publish_in_progress_locked()) {
            return;
        }
        commit_buffer_->set_publish_in_progress_locked(true);
    }

    std::vector<std::unique_ptr<WindowResult>> batch;
    while (true) {
        batch.clear();
        {
            ScopedLockWait lk(commit_buffer_->mutex(), lock_wait_ns);
            const auto t_reorder0 = diag ? std::chrono::steady_clock::now()
                                         : std::chrono::steady_clock::time_point{};
            commit_buffer_->take_prefix_locked(batch);
            if (diag) {
                commit_acc_.reorder_ns.fetch_add(
                    elapsed_ns(t_reorder0, std::chrono::steady_clock::now()),
                    std::memory_order_relaxed);
            }
            if (batch.empty()) {
                commit_buffer_->set_publish_in_progress_locked(false);
                commit_buffer_->notify_all();
                return;
            }
        }
        commit_buffer_->notify_all();
        emit_batch_unlocked(batch, diag, lock_wait_ns);
    }
}

void ScheduledRxEngine::flush_pending_results()
{
    const bool diag = cfg_.enable_commit_diagnostics;
    std::atomic<uint64_t>* lock_wait_ns = diag ? &commit_acc_.lock_wait_ns : nullptr;
    std::vector<std::unique_ptr<WindowResult>> batch;
    {
        ScopedLockWait lk(commit_buffer_->mutex(), lock_wait_ns);
        const auto t_reorder0 = diag ? std::chrono::steady_clock::now()
                                     : std::chrono::steady_clock::time_point{};
        // Contract §1.3: after all threads have joined, force out whatever is
        // still buffered (max_windows tail / stop()) in ascending window_id
        // order.  Holes are windows that never produced a result (cancelled
        // before admission); they are skipped without shifting later results.
        commit_buffer_->flush_remaining_locked(batch);
        if (diag) {
            commit_acc_.reorder_ns.fetch_add(
                elapsed_ns(t_reorder0, std::chrono::steady_clock::now()),
                std::memory_order_relaxed);
        }
    }
    commit_buffer_->notify_all();
    emit_batch_unlocked(batch, diag, lock_wait_ns);
}

} // namespace rx
} // namespace runtime
} // namespace openuwb
