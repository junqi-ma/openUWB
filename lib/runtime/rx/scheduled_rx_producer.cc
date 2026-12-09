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

void ScheduledRxEngine::rx_producer_loop()
{
    // A2 ready barrier: do not touch the source -- and in particular do not let
    // a UHD device start streaming -- until every DSP worker published Ready.
    // A failed worker (or a stop() while waiting) aborts before any read, so
    // nothing was admitted and the ledger stays trivially conserved.
    if (!barrier_.wait_for_workers_ready(&stop_requested_)) {
        rx_finished_.store(true, std::memory_order_release);
        return;
    }
    if (!source_->start_stream()) {
        UWB_LOG_ERR("uhd_pipeline",
                    "ScheduledRxEngine: source start_stream() failed; no windows "
                    "will be produced");
        // R2: a start failure is a fatal run failure, not an empty-but-healthy
        // run.  Ready states stay terminal (workers are untouched); the source
        // failure is what failed()/init_error() now report.
        set_source_error("source start_stream() failed");
        rx_finished_.store(true, std::memory_order_release);
        return;
    }
    // R2: publish "streaming" only after the source accepted the start request.
    source_started_.store(true, std::memory_order_release);

    const bool diag = cfg_.enable_rx_diagnostics;
    std::atomic<uint64_t>* ledger_wait_ns = diag ? &rx_acc_.ledger_wait_ns : nullptr;
    const size_t capacity = cfg_.native_window_capacity();
    const double period_samples = cfg_.period_s * cfg_.native_rate;
    const double t0 = cfg_.schedule_t0;
    const uint64_t max_win = cfg_.max_windows;
    const int n_workers = effective_dsp_workers();

    // ---------------------------------------------------------------------
    // Phase B RX buffering: ONE fixed allocation plus an explicit valid
    // cursor.  The historical code grew/shrunk a vector per read (paying a
    // full value-initialisation of the region the source was about to
    // overwrite) and memmoved the residue with erase().
    //
    // State (all indices are into `storage`, all absolute values are native
    // sample indices on the same axis as cfg_.schedule_t0):
    //   storage           : allocated once, exactly storage_cap samples
    //   valid_begin       : index of the first valid (already read) sample
    //   valid_n           : number of valid samples
    //   valid_start_abs   : absolute index of storage[valid_begin]
    //   read_end_abs      : valid_start_abs + valid_n == absolute read end
    // Nothing outside [valid_begin, valid_begin + valid_n) is ever read or
    // copied: the tail past valid_n is uninitialised scratch space that the
    // source overwrites directly.
    //
    // Sizing formula (documented contract):
    //   read_slice  = kReadChunk                      (>= 1)
    //   reserve     = max(read_slice, ceil(capacity/2))
    //   storage_cap = capacity + 2 * reserve
    // Why that is sufficient: a window needs at most `capacity` samples and
    // one read overshoots by at most read_slice, so the live region never
    // exceeds capacity + read_slice.  storage_cap leaves at least `reserve`
    // samples of headroom even in that worst case, so after one compaction a
    // full read slice always fits: one bounded, low-frequency memmove instead
    // of an erase per window.  Adjacent windows (period >= capacity, the
    // measured production geometry) drop the whole live region every window
    // and therefore never compact at all.
    // ---------------------------------------------------------------------
    const size_t kReadChunk = 16384;
    const size_t read_slice = std::max<size_t>(kReadChunk, 1);
    const size_t reserve = std::max(read_slice, (capacity + 1) / 2);
    const size_t storage_cap = capacity + 2 * reserve;

    std::vector<std::complex<int16_t>> storage(storage_cap);
    if (diag) {
        // Truthful accounting: one allocation that value-initialises the whole
        // storage once per run (the old code did this per read).
        rx_acc_.stream_buf_resize_count.fetch_add(1, std::memory_order_relaxed);
        rx_acc_.stream_buf_zero_init_bytes.fetch_add(
            static_cast<uint64_t>(storage_cap) * sizeof(std::complex<int16_t>),
            std::memory_order_relaxed);
    }

    size_t valid_begin = 0;
    size_t valid_n = 0;
    int64_t valid_start_abs = 0;
    int64_t read_end_abs = 0;
    uint64_t k = 0;

    // R1: the ONE release point.  Drop every live sample strictly before
    // min(limit_abs, read_end_abs) and keep the cursor bookkeeping consistent:
    //   valid_start_abs advances to the first sample that is still needed,
    //   valid_n shrinks by exactly the number of dropped samples,
    //   read_end_abs stays valid_start_abs + valid_n (never past what was read),
    //   valid_begin is rebased to 0 for free when nothing is live any more.
    // limit_abs is always a window start, and window starts are monotone, so
    // nothing that a future window needs is ever dropped.  Callers: once per
    // window and once at the top of EVERY read iteration below.
    auto release_before = [&](int64_t limit_abs) {
        if (limit_abs <= valid_start_abs) {
            return;
        }
        const int64_t keep_from = std::min<int64_t>(limit_abs, read_end_abs);
        if (keep_from <= valid_start_abs) {
            return;
        }
        const size_t drop = static_cast<size_t>(keep_from - valid_start_abs);
        valid_begin += drop;
        valid_n -= drop;
        valid_start_abs = keep_from;
        read_end_abs = valid_start_abs + static_cast<int64_t>(valid_n);
        if (valid_n == 0) {
            // Nothing live: restart at index 0 for free (no move, no copy).
            valid_begin = 0;
        }
    };

    // R1: a source that keeps answering "no samples, not EOF" must not spin
    // this thread forever.  Sixteen consecutive zero-progress reads is far
    // above anything a real source does while catching up (each call is
    // blocking) and still bounds the run.
    constexpr int kMaxZeroProgressReads = 16;

    while (!stop_requested_) {
        if (max_win > 0 && k >= max_win) {
            break;
        }

        int64_t pred_start = static_cast<int64_t>(std::llround(t0 + static_cast<double>(k) * period_samples));
        int64_t win_start = pred_start - static_cast<int64_t>(cfg_.pre_guard_samples);
        if (win_start < 0) {
            win_start = 0;
        }
        int64_t win_end = win_start + static_cast<int64_t>(capacity);

        // Window starts are monotone, so everything strictly before this
        // window's start can be released.  When the source has already been
        // read past win_start (overlap) the surplus is kept.
        //
        // R1 invariant (and the reason a gap larger than the whole buffer is
        // harmless): the live region is released before EVERY read, so it never
        // exceeds `capacity` (plus the current read slice) no matter how far
        // apart the scheduled windows are.  Reading through a gap therefore
        // recycles the same storage slice after slice; it is dropped again at
        // the top of the next iteration, long before `room` can reach 0.
        release_before(win_start);

        bool eof_hit = false;
        bool source_fatal = false;
        int zero_progress_reads = 0;
        while (read_end_abs < win_end && !stop_requested_) {
            // R1: release again on entry to every read iteration.  Without this
            // the gap samples pile up until `room` hits 0 and `to_read` becomes
            // 0, which ReplayRxStreamSource reports as EOF (permanent, wrong) and
            // which makes a zero-progress fake source spin forever.
            release_before(win_start);

            const size_t needed = static_cast<size_t>(win_end - read_end_abs);
            size_t to_read = std::max(read_slice, needed);
            size_t room = storage_cap - (valid_begin + valid_n);
            if (room < to_read && valid_begin > 0) {
                // Compact: move ONLY the live tail that future windows still
                // need, and account for exactly those bytes.
                const size_t moved_bytes =
                    valid_n * sizeof(std::complex<int16_t>);
                std::chrono::steady_clock::time_point t_move{};
                if (diag) {
                    t_move = std::chrono::steady_clock::now();
                }
                if (moved_bytes > 0) {
                    std::memmove(storage.data(), storage.data() + valid_begin, moved_bytes);
                }
                if (diag) {
                    rx_acc_.assemble_ns.fetch_add(
                        elapsed_ns(t_move, std::chrono::steady_clock::now()),
                        std::memory_order_relaxed);
                    rx_acc_.compact_move_bytes.fetch_add(
                        static_cast<uint64_t>(moved_bytes), std::memory_order_relaxed);
                }
                valid_begin = 0;
                room = storage_cap - valid_n;
            }
            if (to_read > room) {
                // Bounded slice: the read loop simply runs another iteration.
                to_read = room;
            }
            if (to_read == 0) {
                // R1: never ask the source for zero samples.  ReplayRxStreamSource
                // treats max_samples == 0 as EOF and latches eof_ forever, so a
                // zero-length "probe" silently truncates a run that still has
                // data.  Reaching this point with the release helper above means
                // a state that must not happen (no room even after compaction);
                // fail loudly instead of pretending the input ended.
                UWB_LOG_ERR("uhd_pipeline",
                            "ScheduledRxEngine: RX storage cannot fit a read for "
                            "window "
                                << k << " (storage_cap=" << storage_cap
                                << " valid_begin=" << valid_begin
                                << " valid_n=" << valid_n << "); aborting the run");
                set_source_error("RX storage produced a zero-length read request");
                source_fatal = true;
                break;
            }

            std::chrono::steady_clock::time_point t_read{};
            if (diag) {
                t_read = std::chrono::steady_clock::now();
            }
            StreamReadMeta meta;
            // Read straight into the uninitialised tail: no value
            // initialisation of the bytes the source is about to write.
            size_t n_read = source_->read_samples(
                storage.data() + valid_begin + valid_n, to_read, meta);
            if (diag) {
                rx_acc_.read_ns.fetch_add(
                    elapsed_ns(t_read, std::chrono::steady_clock::now()),
                    std::memory_order_relaxed);
                rx_acc_.read_calls.fetch_add(1, std::memory_order_relaxed);
                rx_acc_.samples_read.fetch_add(n_read, std::memory_order_relaxed);
                rx_acc_.bytes_read.fetch_add(
                    static_cast<uint64_t>(n_read) * sizeof(std::complex<int16_t>),
                    std::memory_order_relaxed);
            }
            valid_n += n_read;
            read_end_abs += static_cast<int64_t>(n_read);
            if (diag) {
                note_peak(rx_acc_.max_buffered_samples,
                          static_cast<uint64_t>(valid_n));
            }

            {
                ScopedLockWait lk(ledger_mutex_, ledger_wait_ns);
                ledger_.total_samples_received += n_read;
                if (meta.is_gap) {
                    ledger_.read_overflows++;
                }
                if (n_read == 0 && !meta.is_eof) {
                    ledger_.read_timeouts++;
                }
            }

            // R2: a failed source is fatal, never a normal end of input.  Check
            // it before is_eof so a source that reports both (the fatal error
            // that made it return 0) is not silently downgraded to "drained".
            if (source_failed()) {
                source_fatal = true;
                break;
            }
            // A source may also report a fatal error on its own (the
            // fixed-tone stage wraps another source and must not disguise a
            // reader-thread failure as a short read).
            {
                std::string wrapped_error;
                if (source_->fatal_error(&wrapped_error)) {
                    set_source_error(wrapped_error.empty()
                                         ? std::string("stream source reported a fatal error")
                                         : wrapped_error);
                    source_fatal = true;
                    break;
                }
            }
            if (meta.is_eof) {
                eof_hit = true;
                break;
            }
            if (n_read == 0) {
                // R1: bounded tolerance for non-EOF zero-progress reads.
                ++zero_progress_reads;
                if (zero_progress_reads >= kMaxZeroProgressReads) {
                    UWB_LOG_ERR("uhd_pipeline",
                                "ScheduledRxEngine: source made no progress after "
                                    << zero_progress_reads
                                    << " consecutive reads for window " << k
                                    << "; aborting the run");
                    set_source_error(
                        "source returned no samples and no EOF for " +
                        std::to_string(zero_progress_reads) + " consecutive reads");
                    source_fatal = true;
                    break;
                }
                std::this_thread::yield();
            } else {
                zero_progress_reads = 0;
            }
        }

        if (source_fatal) {
            // Offered + cancelled: the window was scheduled but never admitted,
            // and the run stops so the caller sees a failed (non-zero) process
            // instead of a short, seemingly-successful one.
            ScopedLockWait lk(ledger_mutex_, ledger_wait_ns);
            ledger_.offered_windows++;
            ledger_.cancelled_windows++;
            break;
        }

        if (stop_requested_) {
            ScopedLockWait lk(ledger_mutex_, ledger_wait_ns);
            ledger_.offered_windows++;
            ledger_.cancelled_windows++;
            break;
        }

        if (read_end_abs < win_end && eof_hit) {
            ScopedLockWait lk(ledger_mutex_, ledger_wait_ns);
            ledger_.offered_windows++;
            ledger_.cancelled_windows++;
            break;
        }

        // Contract: only already-written samples may be copied out.  This is
        // guaranteed by construction (the read loop only exits once
        // read_end_abs >= win_end, and the cursor never advances past
        // win_start); the explicit check turns a future regression into a loud
        // cancelled window instead of a silent copy out of uninitialised
        // storage.
        if (win_start < valid_start_abs ||
            static_cast<size_t>(win_start - valid_start_abs) + capacity > valid_n) {
            UWB_LOG_ERR("uhd_pipeline",
                        "ScheduledRxEngine: internal RX buffer invariant violated for "
                        "window "
                            << k << " (win_start=" << win_start
                            << " valid_start_abs=" << valid_start_abs
                            << " valid_n=" << valid_n << "); window cancelled");
            ScopedLockWait lk(ledger_mutex_, ledger_wait_ns);
            ledger_.offered_windows++;
            ledger_.cancelled_windows++;
            break;
        }

        {
            ScopedLockWait lk(ledger_mutex_, ledger_wait_ns);
            ledger_.offered_windows++;
        }

        // Bounded reorder window & pre-admission backpressure / overflow drop:
        // keep capacity reserved for the earliest unfinished window
        // (the buffer's next_commit_id_) when out-of-order span or buffered results reach
        // max_reorder_pending_windows.
        if (cfg_.max_reorder_pending_windows > 0) {
            bool drop_for_reorder_limit = false;
            {
                std::unique_lock<std::mutex> lk(commit_buffer_->mutex());
                auto limit_reached = [&]() {
                    const uint64_t next_id =
                        commit_buffer_->next_commit_id_locked();
                    const uint64_t span =
                        (k >= next_id) ? (k - next_id) : 0;
                    return span >= cfg_.max_reorder_pending_windows ||
                           commit_buffer_->buffered_count_locked() >=
                               cfg_.max_reorder_pending_windows;
                };
                if (limit_reached()) {
                    if (cfg_.backpressure_on_reorder_limit) {
                        if (diag || cfg_.enable_commit_diagnostics) {
                            commit_acc_.reorder_backpressure_waits.fetch_add(
                                1, std::memory_order_relaxed);
                        }
                        commit_buffer_->condition().wait(lk, [&]() {
                            return stop_requested_.load(std::memory_order_relaxed) ||
                                   !limit_reached();
                        });
                    } else {
                        drop_for_reorder_limit = true;
                        if (diag || cfg_.enable_commit_diagnostics) {
                            commit_acc_.reorder_overflow_drops.fetch_add(
                                1, std::memory_order_relaxed);
                        }
                    }
                }
            }
            if (stop_requested_.load(std::memory_order_relaxed)) {
                ScopedLockWait lk(ledger_mutex_, ledger_wait_ns);
                ledger_.cancelled_windows++;
                break;
            }
            if (drop_for_reorder_limit) {
                {
                    ScopedLockWait lk(ledger_mutex_, ledger_wait_ns);
                    ledger_.dropped_admission++;
                }
                if (diag) {
                    rx_acc_.windows_dropped.fetch_add(1, std::memory_order_relaxed);
                }
                WindowResult drop_res;
                drop_res.window_id = k;
                drop_res.state = WindowTerminalState::DroppedAdmission;
                drop_res.native_start_abs = win_start;
                drop_res.native_sample_count = capacity;
                drop_res.rx_push_time = std::chrono::steady_clock::now();
                commit_result(-1, drop_res);
                ++k;
                continue;
            }
        }

        // ------------------------------------------------------------------
        // Dispatch (contract §1.2): prefer pools_[k % N], then probe the
        // remaining pools in order.  Only a fully saturated ring set counts
        // as a dropped admission.  rx_thread_ is the sole producer, so every
        // pool stays a strict 1P/1C SPSC ring and no CAS is needed.
        // ------------------------------------------------------------------
        Sc16WindowSlot* slot = nullptr;
        int pool_idx = -1;
        std::chrono::steady_clock::time_point t_probe{};
        if (diag) {
            t_probe = std::chrono::steady_clock::now();
        }
        for (int probe = 0; probe < n_workers; ++probe) {
            const int cand = static_cast<int>(
                (k + static_cast<uint64_t>(probe)) % static_cast<uint64_t>(n_workers));
            Sc16WindowSlot* candidate =
                pools_[static_cast<size_t>(cand)]->acquire_filling_slot();
            if (candidate) {
                slot = candidate;
                pool_idx = cand;
                break;
            }
        }
        if (diag) {
            rx_acc_.dispatch_ns.fetch_add(
                elapsed_ns(t_probe, std::chrono::steady_clock::now()),
                std::memory_order_relaxed);
        }

        if (!slot) {
            {
                ScopedLockWait lk(ledger_mutex_, ledger_wait_ns);
                ledger_.dropped_admission++;
            }
            if (diag) {
                rx_acc_.windows_dropped.fetch_add(1, std::memory_order_relaxed);
            }
            WindowResult drop_res;
            drop_res.window_id = k;
            drop_res.state = WindowTerminalState::DroppedAdmission;
            drop_res.native_start_abs = win_start;
            drop_res.native_sample_count = capacity;
            // Nothing was queued for this window: only rx_push_time is
            // meaningful, the remaining stage stamps stay default.
            drop_res.rx_push_time = std::chrono::steady_clock::now();
            // commit_result() stamps worker_id = -1 for producer-side drops
            // and keeps the drop in window_id order with the DSP results.
            commit_result(-1, drop_res);
        } else {
            {
                ScopedLockWait lk(ledger_mutex_, ledger_wait_ns);
                ledger_.admitted_windows++;
            }
            slot->window_id = k;
            slot->native_start_abs = win_start;
            slot->native_count = capacity;
            slot->native_rate = cfg_.native_rate;
            slot->work_rate = cfg_.work_rate;
            // Single timestamp shared with WindowResult::rx_push_time so
            // queue_us keeps its historical meaning.
            slot->push_time = std::chrono::steady_clock::now();

            std::chrono::steady_clock::time_point t_copy{};
            if (diag) {
                t_copy = std::chrono::steady_clock::now();
            }
            // The window is fully inside the live region: the read loop above
            // stopped only at read_end_abs >= win_end, and release_data()
            // guarantees valid_start_abs <= win_start.  Copy exactly
            // `capacity` samples; nothing uninitialised is ever touched.
            const size_t src_off =
                valid_begin + static_cast<size_t>(win_start - valid_start_abs);
            std::memcpy(slot->sc16_samples.data(), storage.data() + src_off,
                        capacity * sizeof(std::complex<int16_t>));
            if (diag) {
                rx_acc_.slot_copy_ns.fetch_add(
                    elapsed_ns(t_copy, std::chrono::steady_clock::now()),
                    std::memory_order_relaxed);
                rx_acc_.slot_copy_bytes.fetch_add(
                    static_cast<uint64_t>(capacity) * sizeof(std::complex<int16_t>),
                    std::memory_order_relaxed);
            }

            if (diag) {
                t_copy = std::chrono::steady_clock::now();
            }
            // Publish on the pool the slot actually came from.
            pools_[static_cast<size_t>(pool_idx)]->publish_ready_slot(slot);
            if (diag) {
                rx_acc_.dispatch_ns.fetch_add(
                    elapsed_ns(t_copy, std::chrono::steady_clock::now()),
                    std::memory_order_relaxed);
                rx_acc_.windows_published.fetch_add(1, std::memory_order_relaxed);
            }
        }

        // No post-window compaction here any more: the release step at the top
        // of the next iteration drops exactly the samples that window will
        // never need again, and the storage is compacted only when a read
        // would otherwise not fit (counted in compact_move_bytes).

        ++k;
    }

    // Release: everything this producer admitted has already been published
    // to the ring pools, so any worker that observes this flag is guaranteed
    // to see those slots and can drain them before exiting.
    rx_finished_.store(true, std::memory_order_release);
}

} // namespace rx
} // namespace runtime
} // namespace openuwb
