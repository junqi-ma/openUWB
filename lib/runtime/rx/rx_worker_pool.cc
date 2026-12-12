/* -*- c++ -*-
 * Copyright (c) 2026 OpenUWB Contributors
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include <fstream>
#include <openuwb/runtime/rx/rx_worker_pool.h>

#include <openuwb/phy/hrp/common/grid_math.h>
#include <openuwb/runtime/core/worker_affinity.h>
#include <openuwb/runtime/rx/continuous_rx_engine.h>
#include <openuwb/runtime/rx/lock_feedback_queue.h>
#include <openuwb/support/log.h>
#include <openuwb/support/timing.h>

#include <algorithm>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <utility>

namespace openuwb {
namespace runtime { namespace rx {


// ---------------------------------------------------------------------------
// WorkerReadyBarrier (extracted from ScheduledRxEngine ready helpers)
// ---------------------------------------------------------------------------
void WorkerReadyBarrier::reset(int num_workers)
{
    std::lock_guard<std::mutex> lk(mutex_);
    infos_.assign(static_cast<size_t>(std::max(0, num_workers)),
                  WorkerReadyInfo{});
    applied_.assign(static_cast<size_t>(std::max(0, num_workers)),
                    std::string());
}

void WorkerReadyBarrier::publish_affinity(int worker_id, bool requested,
                                          bool applied, int cpu_core)
{
    std::lock_guard<std::mutex> lk(mutex_);
    if (worker_id < 0 ||
        static_cast<size_t>(worker_id) >= infos_.size())
        return;
    WorkerReadyInfo& info = infos_[static_cast<size_t>(worker_id)];
    info.affinity_requested = requested;
    info.affinity_applied = applied;
    info.cpu_core = cpu_core;
}

void WorkerReadyBarrier::publish_state(int worker_id, WorkerReadyState state,
                                       const std::string& error)
{
    if (worker_id < 0) {
        return;
    }
    {
        std::lock_guard<std::mutex> lk(mutex_);
        if (static_cast<size_t>(worker_id) >= infos_.size()) {
            infos_.resize(static_cast<size_t>(worker_id) + 1);
        }
        WorkerReadyInfo& info = infos_[static_cast<size_t>(worker_id)];
        info.state = state;
        info.error = error;
    }
    cv_.notify_all();
}

void WorkerReadyBarrier::set_applied(int worker_id, const std::string& value)
{
    std::lock_guard<std::mutex> lk(mutex_);
    if (worker_id < 0)
        return;
    if (static_cast<size_t>(worker_id) >= applied_.size())
        applied_.resize(static_cast<size_t>(worker_id) + 1);
    applied_[static_cast<size_t>(worker_id)] = value;
}

std::string WorkerReadyBarrier::applied(int worker_id) const
{
    std::lock_guard<std::mutex> lk(mutex_);
    if (worker_id < 0 ||
        static_cast<size_t>(worker_id) >= applied_.size())
        return std::string();
    return applied_[static_cast<size_t>(worker_id)];
}

bool WorkerReadyBarrier::all_ready_locked() const
{
    if (infos_.empty()) {
        return false;
    }
    for (const auto& info : infos_) {
        if (info.state != WorkerReadyState::Ready) {
            return false;
        }
    }
    return true;
}

bool WorkerReadyBarrier::any_failed_locked() const
{
    for (const auto& info : infos_) {
        if (info.state == WorkerReadyState::Failed) {
            return true;
        }
    }
    return false;
}

bool WorkerReadyBarrier::resolved_locked(
    const std::atomic<bool>* stop_requested) const
{
    return (stop_requested != nullptr &&
            stop_requested->load(std::memory_order_relaxed)) ||
           any_failed_locked() || all_ready_locked();
}

bool WorkerReadyBarrier::wait_ready(unsigned timeout_ms,
                                    const std::atomic<bool>* stop_requested)
{
    std::unique_lock<std::mutex> lk(mutex_);
    auto resolved = [this, stop_requested] {
        return resolved_locked(stop_requested);
    };

    if (timeout_ms == 0) {
        cv_.wait(lk, resolved);
    } else if (!cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms),
                             resolved)) {
        return false; // timeout
    }
    return all_ready_locked() && !any_failed_locked();
}

bool WorkerReadyBarrier::wait_for_workers_ready(
    const std::atomic<bool>* stop_requested)
{
    std::unique_lock<std::mutex> lk(mutex_);
    cv_.wait(lk, [this, stop_requested] {
        return resolved_locked(stop_requested);
    });
    if ((stop_requested != nullptr &&
         stop_requested->load(std::memory_order_relaxed)) ||
        any_failed_locked()) {
        return false;
    }
    return all_ready_locked();
}

bool WorkerReadyBarrier::ready_ok() const
{
    std::lock_guard<std::mutex> lk(mutex_);
    return all_ready_locked();
}

bool WorkerReadyBarrier::any_failed() const
{
    std::lock_guard<std::mutex> lk(mutex_);
    return any_failed_locked();
}

std::string WorkerReadyBarrier::first_failure() const
{
    std::lock_guard<std::mutex> lk(mutex_);
    for (const auto& info : infos_) {
        if (info.state == WorkerReadyState::Failed) {
            return info.error;
        }
    }
    return std::string();
}

std::vector<WorkerReadyInfo> WorkerReadyBarrier::snapshot() const
{
    std::lock_guard<std::mutex> lk(mutex_);
    return infos_;
}

void WorkerReadyBarrier::notify_all()
{
    cv_.notify_all();
}

void WorkerReadyBarrier::signal_stop()
{
    {
        std::lock_guard<std::mutex> lk(mutex_);
    }
    cv_.notify_all();
}

// ---------------------------------------------------------------------------
// Named thread affinity
// ---------------------------------------------------------------------------
ThreadAffinityResult apply_named_thread_affinity(int cpu_core,
                                                 const char* log_tag,
                                                 const char* thread_desc,
                                                 bool log_failures)
{
    ThreadAffinityResult result;
    result.cpu_core = cpu_core;
    if (cpu_core < 0)
        return result;
    result.requested = true;

    std::string error;
    result.applied = apply_worker_affinity(cpu_core, &error);
    if (result.applied)
        return result;

    result.error = error;
    if (log_failures) {
        if (!thread_affinity_supported()) {
            UWB_LOG_WARN(log_tag,
                         "ScheduledRxEngine: " << thread_desc
                             << " affinity to core " << cpu_core
                             << " requested but thread affinity is not "
                                "supported on this platform");
        } else {
            UWB_LOG_WARN(log_tag,
                         "ScheduledRxEngine: " << thread_desc
                             << " affinity to core " << cpu_core
                             << " failed: " << error);
        }
    }
    return result;
}


namespace {

using steady_clock = std::chrono::steady_clock;

hrp::rx::LockObservation build_lock_observation(
    const ContinuousRxConfig& cfg, const PacketRequest& job,
    const openuwb::hrp::rx::DemodResult& r, double group_delay,
    const RxBurstProcessor& processor)
{
    hrp::rx::LockObservation obs;
    obs.packet_id = job.id;
    obs.schedule_generation = job.generation;
    obs.slot_index = job.slot_index;
    obs.window_origin = job.window_start;
    obs.predicted_origin = job.seed;
    obs.timing_ok = r.timing.ok;
    obs.sfd_ok = r.sfd.ok;
    obs.phr_ok = r.phr.ok;
    if (cfg.lock_observation_verify_crc)
        obs.fcs_pass = r.payload.fcs_pass && verify_packet_crc(r.payload.bytes);
    else
        obs.fcs_pass = r.payload.fcs_pass &&
                       (!cfg.lock_observation_require_payload_ok || r.payload.ok);
    obs.code_index = cfg.lock_observation_code_index;
    obs.preamble_repetitions = cfg.lock_observation_preamble_repetitions;
    obs.sfd_mode = cfg.lock_observation_sfd_mode;
    obs.quality = r.timing.metric;
    obs.from_target_window = job.target_slot;
    if (r.timing.ok) {
        obs.observed_origin = job.window_start + (cfg.resampler_stage2_taps.empty()
            ? openuwb::hrp::map_work_sample_to_native(r.timing.preamble_start_sample,
                  cfg.work_rate_hz, cfg.native_rate_hz, group_delay)
            : std::llround(processor.native_from_work(r.timing.preamble_start_sample)));
        obs.residual = obs.observed_origin - job.seed;
    }
    return obs;
}

double thread_cpu_us()
{
    return static_cast<double>(timing::thread_cpu_ns()) / 1e3;
}

} // namespace


// ---------------------------------------------------------------------------
// PacketWorkerPool (extracted from ContinuousRxEngine's file-local Workers)
// ---------------------------------------------------------------------------
MirroredSc16Ring::MirroredSc16Ring(size_t ring_size, size_t window_capacity)
    : ring_size_(ring_size)
{
    if (!ring_size || (ring_size & (ring_size - 1)) != 0)
        throw std::invalid_argument("SC16 history size must be a power of two");
    const size_t mirror = std::min(window_capacity, ring_size);
    if (ring_size > buffer_.max_size() - mirror)
        throw std::length_error("SC16 history and mirror exceed capacity");
    buffer_.resize(ring_size + mirror);
}

MirroredSc16Ring::Sample* MirroredSc16Ring::direct_write_view(
    int64_t pos, size_t count)
{
    const size_t at = offset(pos);
    return count <= ring_size_ - at ? buffer_.data() + at : nullptr;
}

void MirroredSc16Ring::publish_direct_write(int64_t pos, size_t count)
{
    const size_t at = offset(pos);
    if (at < mirror_size())
        std::copy_n(buffer_.data() + at, std::min(count, mirror_size() - at),
                    buffer_.data() + ring_size_ + at);
}

void MirroredSc16Ring::write_block(int64_t pos, const Sample* src, size_t count)
{
    if (count > ring_size_) {
        const size_t skip = count - ring_size_;
        src += skip;
        pos += static_cast<int64_t>(skip);
        count = ring_size_;
    }
    const size_t at = offset(pos);
    const size_t first = std::min(count, ring_size_ - at);
    std::copy_n(src, first, buffer_.data() + at);
    publish_direct_write(pos, first);
    if (count > first) {
        std::copy_n(src + first, count - first, buffer_.data());
        publish_direct_write(0, count - first);
    }
}

const MirroredSc16Ring::Sample* MirroredSc16Ring::contiguous_view(
    int64_t pos, size_t count) const
{
    const size_t at = offset(pos);
    return count <= ring_size_ && count <= buffer_.size() - at
        ? buffer_.data() + at : nullptr;
}

namespace {
void copy_ring_window(const MirroredSc16Ring::Sample* src, size_t size,
                      size_t offset, MirroredSc16Ring::Sample* dst, size_t count)
{
    const size_t first = std::min(count, size - offset);
    std::copy_n(src + offset, first, dst);
    if (count > first)
        std::copy_n(src, count - first, dst + first);
}
}

void MirroredSc16Ring::copy_window(int64_t pos, Sample* dst, size_t count) const
{
    copy_ring_window(data(), ring_size_, offset(pos), dst, count);
}

bool MirroredSc16Ring::retains_window(int64_t pos, size_t count,
                                     int64_t written) const
{
    if (pos > written)
        return false;
    const uint64_t age = static_cast<uint64_t>(written) - static_cast<uint64_t>(pos);
    return count <= age && age <= ring_size_;
}

PacketWorkerPool::PacketWorkerPool(
    const ContinuousRxConfig& cfg, ContinuousRxEventSink& sink,
    const std::vector<std::complex<float>>& tmpl,
    LockFeedbackQueue& feedback_queue)
    : cfg_(cfg), sink_(sink), feedback_queue_(feedback_queue), tmpl_(tmpl),
      pool_(cfg.pool_capacity, std::in_place, cfg.window_capacity)
{
    resample_group_delay_ = cfg.resampler_taps.empty()
        ? 0.0
        : 0.5 * (double(cfg.resampler_taps.size()) - 1.0);
}

PacketWorkerPool::~PacketWorkerPool() { stop(); }

void PacketWorkerPool::dump_leases() const
{
    if (leases_.empty()) return;
    std::ofstream out;
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out.open(cfg_.rx_trace_path + ".leases.csv");
    out << "worker,start,lease_begin_ns,process_begin_ns,release_ns\n";
    for (size_t i=0; i<leases_.size(); ++i) {
        const auto& v = leases_[i];
        const auto end = lease_counts_[i];
        for (size_t j=end-std::min(end,v.size()); j<end; ++j) {
            const auto& r = v[j%v.size()];
            out << i << ',' << r.start << ',' << r.lease_begin_ns << ','
                << r.process_begin_ns << ',' << r.release_ns << '\n';
        }
    }
    out.close();
}

void PacketWorkerPool::start()
{
    const size_t n = std::max<size_t>(1, cfg_.worker_count);
    if (!cfg_.rx_trace_path.empty()) {
        leases_.resize(n);
        lease_counts_.resize(n);
        for (auto& v : leases_)
            v.resize(std::max<size_t>(1, cfg_.rx_trace_capacity / n / 16));
    }
    pool_.start(n, [this](size_t worker,
                          BoundedSlotPool<RingJob>::WorkerLoop& loop) {
        RxBurstProcessor processor = cfg_.resampler_stage2_taps.empty()
            ? RxBurstProcessor(cfg_.resampler_taps, tmpl_, cfg_.window_capacity, cfg_.sic_options)
            : RxBurstProcessor(cfg_.resampler_taps, cfg_.resampler_stage2_taps,
                               tmpl_, cfg_.window_capacity);
        loop.run([&](RingJob& job) { process(worker, processor, job); });
    });
}

void PacketWorkerPool::stop() { pool_.stop(); }

size_t PacketWorkerPool::backlog() const { return pool_.backlog(); }

std::string PacketWorkerPool::failure() const { return pool_.failure(); }

bool PacketWorkerPool::wait_for_free_slot(std::chrono::milliseconds timeout)
{
    return pool_.wait_for_free_slot(timeout);
}

bool PacketWorkerPool::wait_drained_or_timeout(
    std::chrono::milliseconds timeout)
{
    return pool_.wait_drained_or_timeout(timeout);
}

bool PacketWorkerPool::submit_zero_copy(
    const PacketRequest& req, size_t count, const MirroredSc16Ring& ring,
    int64_t written_samples)
{
    count = std::min(count, cfg_.window_capacity);
    if (!ring.retains_window(req.window_start, count, written_samples))
        return false;
    const uint64_t age = static_cast<uint64_t>(written_samples) -
                         static_cast<uint64_t>(req.window_start);
    return pool_.submit([&](RingJob& job) {
        job.ring_view = nullptr;
        static_cast<PacketRequest&>(job) = req;
        job.count = count;
        job.ready = steady_clock::now();
        if (count && ring.ring_size() / 4 >= cfg_.window_capacity &&
            age <= ring.ring_size() / 2) {
            job.ring_view = ring.contiguous_view(req.window_start, count);
        }
        if (job.ring_view) {
            job.active_ring_start.store(req.window_start, std::memory_order_release);
        } else if (count) {
            ring.copy_window(req.window_start, job.iq.data(), count);
        }
    });
}

bool PacketWorkerPool::submit_snapshot(const PacketRequest& req,
                                       const std::complex<int16_t>* data, size_t count)
{
    if (count > cfg_.window_capacity) return false;
    return pool_.submit([&](RingJob& job) {
        job.ring_view = nullptr;
        static_cast<PacketRequest&>(job) = req;
        job.ready = steady_clock::now();
        job.count = count;
        std::copy_n(data, count, job.iq.data());
    });
}

int64_t PacketWorkerPool::min_active_ring_start() const
{
    int64_t earliest = no_active_ring;
    pool_.visit_slots([&](const RingJob& job) {
        earliest = std::min(earliest,
                            job.active_ring_start.load(std::memory_order_acquire));
    });
    return earliest;
}

bool PacketWorkerPool::wait_ring_headroom(int64_t floor, std::chrono::microseconds timeout)
{
    return pool_.wait_for_state([&] { return min_active_ring_start() >= floor; }, timeout);
}

bool PacketWorkerPool::wait_ring_headroom(int64_t required_floor)
{
    const auto ready = [&] { return min_active_ring_start() >= required_floor; };
    return ready() || pool_.wait_for_state(ready);
}

void PacketWorkerPool::release_ring(RingJob& job)
{
    if (!job.ring_view)
        return;
    job.ring_view = nullptr;
    // Synchronize with the producer's last scan before overwriting samples.
    pool_.publish_state([&] {
        job.active_ring_start.store(no_active_ring, std::memory_order_release);
    });
}

void PacketWorkerPool::process(size_t worker,
                               RxBurstProcessor& processor, RingJob& job)
    {
        const auto compute_start = steady_clock::now();
        try {
            const double cpu_start = thread_cpu_us();
            PacketCost cost;
            cost.worker = worker;
            cost.queue_us = timing::elapsed_us_f(job.ready, compute_start);
            const bool bounded = job.target_slot && cfg_.use_locked_profile;
            const auto& profile =
                bounded ? cfg_.locked_profile : cfg_.acquire_profile;
            const auto release = [&] {
                const bool record = job.ring_view && !leases_.empty();
                release_ring(job);
                if (record) {
                    const auto ns = [&](auto t) {
                        return std::chrono::duration_cast<std::chrono::nanoseconds>(t-epoch_).count();
                    };
                    auto& v = leases_[worker];
                    v[lease_counts_[worker]++ % v.size()] =
                        {job.window_start, ns(job.ready), ns(compute_start), ns(steady_clock::now())};
                }
            };
            if (job.ring_view && (cfg_.ring_lease_policy == RingLeasePolicy::EarlyCopy ||
                                  cfg_.worker_side_dc_removal)) {
                std::copy_n(job.ring_view, job.count, job.iq.data());
                release();
            }
            if (job.remove_window_dc || (cfg_.worker_side_dc_removal && cfg_.async_acquire_snapshot &&
                !cfg_.sync_lock_on_unpaced_replay && job.target_slot)) {
                if (job.ring_view) {
                    std::copy_n(job.ring_view, job.count, job.iq.data());
                    release();
                }
                for (size_t i=0; i<job.count; i+=cfg_.block_samples)
                    remove_rx_dc(job.iq.data()+i, std::min(cfg_.block_samples, job.count-i));
            }
            const auto* iq = job.ring_view ? job.ring_view : job.iq.data();
            auto processed = processor.process(job, iq, job.count,
                                               profile, cfg_.auto_cir,
                                               static_cast<bool>(cfg_.packet_callback));
            release();
            const auto& r = processed.decoded;
            const bool retry = processed.retried;
            const auto resample_end = processed.resample_end;
            const auto sic_end = processed.sic_end;
            const auto demod_end = processed.demod_end;
            const auto compute_end = processed.compute_end;
            cost.resample_us = timing::elapsed_us_f(compute_start, resample_end);
            cost.sic_us = timing::elapsed_us_f(resample_end, sic_end);
            cost.demod_us = timing::elapsed_us_f(sic_end, demod_end);
            cost.sic_executed = processed.sic_executed;
            cost.sic_level = int(processed.sic_level);
            cost.retry_us =
                retry ? timing::elapsed_us_f(demod_end, compute_end) : 0;
            cost.compute_us = timing::elapsed_us_f(compute_start, compute_end);
            cost.cpu_us = thread_cpu_us() - cpu_start;

            const auto obs = build_lock_observation(
                cfg_, job, r, resample_group_delay_, processor);
            if (job.feeds_lock)
                feedback_queue_.push(obs);

            if (cfg_.packet_callback)
                cfg_.packet_callback(job, processed, processor.last_work_data(),
                                     processor.last_work_len());

            std::ostringstream tag;
            if (r.timing.ok) {
                tag << "start="
                    << obs.observed_origin
                    << ' ';
            }
            tag << format_request_tag(job, true, obs.residual);
            sink_.result(job.id, job.seed, rx_status_name(r.status), &r,
                         timing::elapsed_us_f(job.ready, compute_end) / 1000,
                         retry, &cost, tag.str(), processed.diagnostics);
            if (cfg_.rx_cir_sink && r.cir.ok) {
                const auto cir_rec = openuwb::hrp::rx::make_rx_cir_record(
                    r, job.id, cfg_.cir_center_freq_hz, job.window_start);
                cfg_.rx_cir_sink->emit(cir_rec);
            }
            if (cfg_.report_interference_events && cfg_.lock_fcs_identity &&
                !job.target_slot && r.timing.ok && r.sfd.ok) {
                const bool identity =
                    r.payload.fcs_pass && verify_packet_crc(r.payload.bytes);
                if (!identity) {
                    ++interference_events_;
                    std::ostringstream s;
                    s << std::fixed << std::setprecision(3)
                      << "INTERFERENCE start="
                      << (obs.observed_origin >= 0 ? obs.observed_origin
                                                   : job.seed)
                      << " metric=" << r.timing.metric
                      << " sfd=" << r.sfd.ok
                      << " fcs=" << r.payload.fcs_pass
                      << " reason=identity_mismatch";
                    sink_.info(s.str());
                }
            }
            completed_.fetch_add(1, std::memory_order_relaxed);
        } catch (const std::exception& e) {
            release_ring(job);
            if (!cfg_.catch_worker_exceptions)
                throw;
            sink_.result(job.id, job.seed, "INTERNAL_ERROR", nullptr, 0, false,
                         nullptr, format_request_tag(job));
            sink_.info(std::string("WORKER_ERROR ") + e.what());
        } catch (...) {
            release_ring(job);
            throw;
        }
    }


} // namespace rx
} // namespace runtime
} // namespace openuwb
