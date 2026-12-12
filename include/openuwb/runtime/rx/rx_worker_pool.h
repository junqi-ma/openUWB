/* -*- c++ -*-
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 *
 * Shared RX worker-pool infrastructure for the two runtime RX engines
 * (Stage C3b), extracted from their duplicated thread-lifecycle code:
 *
 *   - `WorkerReadyBarrier`: the worker ready-state machine (per-worker
 *     WorkerReadyInfo publication, affinity outcome fields, applied
 *     experiment strings, wait_ready / wait-for-workers semantics) that
 *     ScheduledRxEngine used to hand-roll around ready_mutex_/ready_cv_.
 *   - `apply_named_thread_affinity`: one affinity application path on top
 *     of core/worker_affinity.h, with graceful "unsupported platform"
 *     degradation (log-and-continue-unpinned) instead of fatal failure.
 *   - `PacketWorkerPool`: the BoundedSlotPool<PacketJob> worker pool with
 *     per-worker RxBurstProcessor ownership that ContinuousRxEngine used
 *     to keep as a file-local Workers class.
 *
 * All synchronization goes through support::ConditionVariable so TSan
 * lock tracking stays complete (Stage C3a).
 */

#pragma once

#include <openuwb/runtime/core/bounded_slot_pool.h>
#include <openuwb/runtime/core/worker_affinity.h>
#include <openuwb/runtime/rx/rx_burst_processor.h>
#include <openuwb/support/condition_variable.h>

#include <atomic>
#include <chrono>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

namespace openuwb {
namespace runtime { namespace rx {

void remove_rx_dc(std::complex<int16_t>* samples, size_t count);
struct ContinuousRxConfig;
class ContinuousRxEventSink;
class LockFeedbackQueue;

// ---------------------------------------------------------------------------
// WorkerReadyBarrier
// ---------------------------------------------------------------------------
class UWB_API WorkerReadyBarrier {
public:
    WorkerReadyBarrier() = default;

    // (Re)initialise the epoch: `num_workers` Pending slots, empty applied
    // experiment records.  Called from engine initialize()/start() before
    // any thread of the epoch exists.
    void reset(int num_workers);

    // Record affinity outcome fields for one worker (bounds-checked; the
    // worker only fills its own slot, before publishing Ready/Failed).
    void publish_affinity(int worker_id, bool requested, bool applied,
                          int cpu_core);

    // Publish a worker state (+ error string for Failed) and wake waiters.
    void publish_state(int worker_id, WorkerReadyState state,
                       const std::string& error);

    void set_applied(int worker_id, const std::string& value);
    std::string applied(int worker_id) const;

    // Wait until every worker is Ready, any worker Failed, or `stop`
    // (when non-null) fires.  timeout_ms == 0 waits without a deadline.
    // Returns true only when all workers are Ready and none failed.
    bool wait_ready(unsigned timeout_ms,
                    const std::atomic<bool>* stop_requested);
    bool wait_for_workers_ready(const std::atomic<bool>* stop_requested);

    bool ready_ok() const;
    bool any_failed() const;
    // Error string of the first Failed worker (empty when none failed).
    std::string first_failure() const;
    std::vector<WorkerReadyInfo> snapshot() const;

    // Wake all waiters (stop path / post-join release).
    void notify_all();
    // Lock-briefly-then-notify variant used by stop(): prevents a lost
    // wake-up against a waiter between predicate check and wait.
    void signal_stop();

private:
    bool all_ready_locked() const;
    bool any_failed_locked() const;
    bool resolved_locked(const std::atomic<bool>* stop_requested) const;

    mutable std::mutex mutex_;
    support::ConditionVariable cv_;
    std::vector<WorkerReadyInfo> infos_;
    std::vector<std::string> applied_;
};

// ---------------------------------------------------------------------------
// Named thread affinity (shared by RX producer and DSP worker threads)
// ---------------------------------------------------------------------------
struct ThreadAffinityResult {
    bool requested = false;
    bool applied = false;
    int cpu_core = -1;
    std::string error;
};

// Apply `cpu_core` to the calling thread.  cpu_core < 0 means "no pin".
// On failure the result carries the reason; when `log_failures` is set the
// failure (including the unsupported-platform case) is also logged and the
// caller continues unpinned — affinity is an isolation hint, never fatal.
UWB_API ThreadAffinityResult apply_named_thread_affinity(
    int cpu_core, const char* log_tag, const char* thread_desc,
    bool log_failures);

// ---------------------------------------------------------------------------
// PacketWorkerPool (ContinuousRxEngine worker pool)
// ---------------------------------------------------------------------------
class UWB_API MirroredSc16Ring {
public:
    using Sample = std::complex<int16_t>;

    MirroredSc16Ring(size_t ring_size, size_t window_capacity);
    size_t ring_size() const { return ring_size_; }
    size_t mirror_size() const { return buffer_.size() - ring_size_; }
    const Sample* data() const { return buffer_.data(); }

    // Single producer. The caller protects writes against in-flight readers.
    void write_block(int64_t pos, const Sample* src, size_t count);
    Sample* direct_write_view(int64_t pos, size_t count);
    void publish_direct_write(int64_t pos, size_t count);
    const Sample* contiguous_view(int64_t pos, size_t count) const;
    void copy_window(int64_t pos, Sample* dst, size_t count) const;
    bool retains_window(int64_t pos, size_t count, int64_t written) const;

private:
    size_t offset(int64_t pos) const
    {
        return static_cast<size_t>(pos) & (ring_size_ - 1);
    }

    size_t ring_size_;
    std::vector<Sample> buffer_;
};

class UWB_API PacketWorkerPool {
public:
    PacketWorkerPool(const ContinuousRxConfig& cfg,
                     ContinuousRxEventSink& sink,
                     const std::vector<std::complex<float>>& tmpl,
                     LockFeedbackQueue& feedback_queue);
    ~PacketWorkerPool();

    PacketWorkerPool(const PacketWorkerPool&) = delete;
    PacketWorkerPool& operator=(const PacketWorkerPool&) = delete;

    void start();
    void stop();
    size_t backlog() const;
    std::string failure() const;
    bool wait_for_free_slot(std::chrono::milliseconds timeout);
    bool wait_drained_or_timeout(std::chrono::milliseconds timeout);

    // Ring methods are called by the single RX producer. The ring must
    // outlive all submitted jobs.
    [[nodiscard]] bool submit_zero_copy(
        const PacketRequest& req, size_t count, const MirroredSc16Ring& ring,
        int64_t written_samples);
    bool submit_snapshot(const PacketRequest&, const std::complex<int16_t>*, size_t);
    int64_t min_active_ring_start() const;
    bool wait_ring_headroom(int64_t required_floor, std::chrono::microseconds timeout);
    bool wait_ring_headroom(int64_t required_floor);

    uint64_t interference_events() const
    {
        return interference_events_.load(std::memory_order_relaxed);
    }
    uint64_t target_dedup() const
    {
        return target_dedup_.load(std::memory_order_relaxed);
    }
    uint64_t completed() const
    {
        return completed_.load(std::memory_order_relaxed);
    }

private:
    static constexpr int64_t no_active_ring = std::numeric_limits<int64_t>::max();
    struct Lease {
        int64_t start, lease_begin_ns, process_begin_ns, release_ns;
    };
    std::vector<std::vector<Lease>> leases_;
    std::vector<size_t> lease_counts_;
    std::chrono::steady_clock::time_point epoch_;
public:
    void set_trace_epoch(std::chrono::steady_clock::time_point epoch) { epoch_ = epoch; }
    void dump_leases() const;
private:
    struct RingJob : PacketJob {
        using PacketJob::PacketJob;
        std::atomic<int64_t> active_ring_start{no_active_ring};
        const MirroredSc16Ring::Sample* ring_view = nullptr;
    };

    void process(size_t worker, RxBurstProcessor& processor, RingJob& job);
    void release_ring(RingJob& job);

    const ContinuousRxConfig& cfg_;
    ContinuousRxEventSink& sink_;
    LockFeedbackQueue& feedback_queue_;
    const std::vector<std::complex<float>>& tmpl_;
    BoundedSlotPool<RingJob> pool_;
    double resample_group_delay_ = 0.0;
    std::atomic<uint64_t> interference_events_{ 0 };
    std::atomic<uint64_t> target_dedup_{ 0 };
    std::atomic<uint64_t> completed_{ 0 };
};

} // namespace rx
} // namespace runtime
} // namespace openuwb
