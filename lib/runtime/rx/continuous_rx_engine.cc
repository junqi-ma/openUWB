// SPDX-License-Identifier: GPL-3.0-or-later
/*
 * Continuous blind-acquire / periodic-lock receive engine.
 *
 * The streaming loop, acquisition frontend, lock feedback and bounded worker
 * pool were lifted verbatim from apps/openuwb_rx/live_rx_session.cc.  The app
 * keeps only CLI parsing and the console formatter; the radar engine reuses
 * the same loop with a stats/CIR sink.
 */

#include <openuwb/runtime/rx/continuous_rx_engine.h>

#include <openuwb/phy/hrp/common/grid_math.h>
#include <openuwb/phy/hrp/rx/acq/delay_autocorr_acquirer.h>
#include <openuwb/phy/hrp/tx/modulator.h>
#include <openuwb/phy/hrp/tx/pulse.h>
#include <openuwb/runtime/core/bounded_slot_pool.h>
#include <openuwb/runtime/rx/tone_cancel_source.h>
#include <openuwb/runtime/rx/lock_feedback_queue.h>
#include <openuwb/runtime/rx/replay_rx_stream_source.h>
#include <openuwb/runtime/rx/timed_replay_source.h>
#include <openuwb/support/timing.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <deque>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace openuwb {
namespace runtime { namespace rx {

using openuwb::runtime::rx::PacketJob;
using openuwb::runtime::rx::PacketProcessingResult;
using openuwb::runtime::rx::PacketRequest;
using openuwb::runtime::rx::PacketSicOptions;
using openuwb::runtime::rx::RxBurstProcessor;
using openuwb::runtime::rx::make_lock_observation;
using openuwb::runtime::rx::verify_packet_crc;

const char* rx_status_name(openuwb::hrp::rx::DemodStatus s)
{
    static const char* names[] = {
        "OK", "INVALID_INPUT", "TIMING_FAILED", "CFO_FAILED", "SFD_FAILED",
        "PHR_FAILED", "PAYLOAD_FAILED", "FCS_FAILED", "QUEUE_FULL",
        "INTERNAL_ERROR", "CIR_FAILED"};
    const int i = int(s);
    return i >= 0 && i <= 10 ? names[i] : "UNKNOWN";
}

std::string format_request_tag(const PacketRequest& req, bool include_residual,
                               int64_t residual)
{
    std::ostringstream tag;
    if (req.target_slot) {
        tag << "path=target slot=" << req.slot_index
            << " gen=" << req.generation
            << " pred=" << req.seed
            << " win=" << req.window_start
            << " guard=" << req.guard;
        if (include_residual)
            tag << " residual=" << residual;
    } else if (req.slot_index == std::numeric_limits<uint64_t>::max()) {
        tag << "path=acquire guard=" << req.guard;
    } else {
        tag << "path=interference slot=" << req.slot_index
            << " guard=" << req.guard
            << " offset=" << (req.seed - req.window_start);
    }
    return tag.str();
}

support::Result<LiveRxGeometry> try_validate_live_rx_geometry(
    size_t pre_guard, size_t locked_pre_guard, size_t post_guard,
    size_t window_capacity, size_t locked_roi, size_t resampler_taps)
{
    // Packet window on the native grid: 998.4 -> 737.28 MS/s is 48/65.
    const size_t work_span =
        openuwb::hrp::tx::packet_samples_998p4(256, 8, 127);
    const size_t native_span =
        size_t(std::llround(double(work_span) * 48.0 / 65.0)) + 1024;
    if (pre_guard + native_span + post_guard > window_capacity)
        return support::Result<LiveRxGeometry>::Err(
            support::ErrorCode::InvalidArgument,
            "target window geometry exceeds the job buffer");

    const size_t locked_roi_native =
        size_t(std::llround(double(locked_roi) * 48.0 / 65.0));
    const size_t resampler_delay_native =
        resampler_taps == 0
            ? 0
            : size_t(std::llround(0.5 * double(resampler_taps - 1) * 48.0 /
                                  65.0));
    const size_t locked_pre_guard_min =
        locked_roi_native + resampler_delay_native + 1024;
    if (locked_pre_guard < locked_pre_guard_min)
        return support::Result<LiveRxGeometry>::Err(
            support::ErrorCode::InvalidArgument,
            "locked_pre_guard must be >= " +
                std::to_string(locked_pre_guard_min) +
                " (locked ROI " + std::to_string(locked_roi_native) +
                " + resampler group delay " +
                std::to_string(resampler_delay_native) +
                " + 1024 margin native samples)");
    if (locked_pre_guard + native_span + post_guard > window_capacity)
        return support::Result<LiveRxGeometry>::Err(
            support::ErrorCode::InvalidArgument,
            "locked target window geometry exceeds the job buffer");

    return support::Result<LiveRxGeometry>::Ok(
        LiveRxGeometry{ native_span, locked_roi_native,
                        resampler_delay_native, locked_pre_guard_min });
}

LiveRxGeometry validate_live_rx_geometry(
    size_t pre_guard, size_t locked_pre_guard, size_t post_guard,
    size_t window_capacity, size_t locked_roi, size_t resampler_taps)
{
    auto result = try_validate_live_rx_geometry(
        pre_guard, locked_pre_guard, post_guard, window_capacity,
        locked_roi, resampler_taps);
    if (!result)
        throw std::runtime_error(result.error().message);
    return result.value();
}

namespace {

using steady_clock = std::chrono::steady_clock;

hrp::rx::LockObservation build_lock_observation(
    const ContinuousRxConfig& cfg, const PacketRequest& job,
    const openuwb::hrp::rx::DemodResult& r, double group_delay)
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
        obs.observed_origin = job.window_start + openuwb::hrp::map_work_sample_to_native(
            r.timing.preamble_start_sample, cfg.work_rate_hz,
            cfg.native_rate_hz, group_delay);
        obs.residual = obs.observed_origin - job.seed;
    }
    return obs;
}

double thread_cpu_us()
{
    return static_cast<double>(timing::thread_cpu_ns()) / 1e3;
}

struct PendingSubmit : PacketRequest {
    size_t count = 0;
    double metric = 0.0;
    bool is_candidate = false;
};

class Workers
{
public:
    Workers(const ContinuousRxConfig& cfg, ContinuousRxEventSink& sink,
            const std::vector<std::complex<float>>& tmpl,
            LockFeedbackQueue& feedback_queue)
        : cfg_(cfg), sink_(sink), feedback_queue_(feedback_queue), tmpl_(tmpl),
          pool_(cfg.pool_capacity, [cap = cfg.window_capacity] {
              return PacketJob(cap);
          })
    {
        resample_group_delay_ = cfg.resampler_taps.empty()
            ? 0.0
            : 0.5 * (double(cfg.resampler_taps.size()) - 1.0);
    }

    ~Workers() { stop(); }

    void start()
    {
        const size_t n = std::max<size_t>(1, cfg_.worker_count);
        pool_.start(n, [this](size_t worker,
                              BoundedSlotPool<PacketJob>::WorkerLoop& loop) {
            RxBurstProcessor processor(cfg_.resampler_taps, tmpl_,
                                       cfg_.window_capacity,
                                       cfg_.sic_options);
            loop.run([&](PacketJob& job) { process(worker, processor, job); });
        });
    }

    void stop() { pool_.stop(); }
    size_t backlog() const { return pool_.backlog(); }
    std::string failure() const { return pool_.failure(); }
    bool wait_for_free_slot(std::chrono::milliseconds ms)
    {
        return pool_.wait_for_free_slot(ms);
    }
    bool wait_drained_or_timeout(std::chrono::milliseconds ms)
    {
        return pool_.wait_drained_or_timeout(ms);
    }

    [[nodiscard]] bool submit(const PacketRequest& req, size_t count,
                              const std::vector<std::complex<int16_t>>& ring)
    {
        return pool_.submit([&](PacketJob& job) {
            static_cast<PacketRequest&>(job) = req;
            job.count = std::min(count, cfg_.window_capacity);
            job.ready = steady_clock::now();
            if (job.count > 0 && !ring.empty()) {
                const size_t mask = ring.size() - 1;
                const size_t offset = static_cast<size_t>(req.window_start) & mask;
                const size_t first = std::min(job.count, ring.size() - offset);
                std::copy_n(ring.data() + offset, first, job.iq.data());
                if (job.count > first)
                    std::copy_n(ring.data(), job.count - first,
                                job.iq.data() + first);
            }
        });
    }

private:
    void process(size_t worker, RxBurstProcessor& processor, PacketJob& job)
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
            auto processed = processor.process(job, job.iq.data(), job.count,
                                               profile, cfg_.auto_cir);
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
                cfg_, job, r, resample_group_delay_);
            if (job.feeds_lock)
                feedback_queue_.push(obs);

            if (cfg_.packet_callback)
                cfg_.packet_callback(job, processed, processor.last_work_data(),
                                     processor.last_work_len());

            std::ostringstream tag;
            if (r.timing.ok) {
                tag << "start="
                    << (job.window_start +
                        openuwb::hrp::map_work_sample_to_native(
                            r.timing.preamble_start_sample, cfg_.work_rate_hz,
                            cfg_.native_rate_hz, resample_group_delay_))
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
            if (!cfg_.catch_worker_exceptions)
                throw;
            sink_.result(job.id, job.seed, "INTERNAL_ERROR", nullptr, 0, false,
                         nullptr, format_request_tag(job));
            sink_.info(std::string("WORKER_ERROR ") + e.what());
        }
    }

public:
    const ContinuousRxConfig& cfg_;
    ContinuousRxEventSink& sink_;
    LockFeedbackQueue& feedback_queue_;
    const std::vector<std::complex<float>>& tmpl_;
    BoundedSlotPool<PacketJob> pool_;
    double resample_group_delay_ = 0.0;
    std::atomic<uint64_t> interference_events_{0};
    std::atomic<uint64_t> target_dedup_{0};
    std::atomic<uint64_t> completed_{0};
};

struct WindowSubmissionTracker {
    struct AssocPending {
        uint64_t slot;
        int64_t start;
        double metric;
    };
    struct TimedPending : PacketRequest {
        size_t count = 0;
    };

    WindowSubmissionTracker(const ContinuousRxConfig& cfg,
                            ContinuousRxEventSink& sink,
                            ContinuousRxStats& stats,
                            hrp::rx::PeriodicLockTracker& lock,
                            Workers& workers,
                            std::function<bool()> stop)
        : cfg_(cfg), sink_(sink), stats_(stats), lock_(lock), workers_(workers),
          stop_(std::move(stop)), tracked_gen_(lock.generation()),
          pending_guard_(cfg.pre_guard)
    {
    }

    void set_wait_drain(std::function<void()> fn)
    {
        wait_drain_ = std::move(fn);
    }

    uint64_t next_job_id() const { return next_job_id_; }
    uint64_t min_next_slot() const { return min_next_slot_; }

    // ---- acquire path -----------------------------------------------------
    bool has_pending_acquire() const
    {
        return pending_seed_ >= 0 || !pending_.empty();
    }

    int64_t tone_skip_budget(int64_t end, size_t block) const
    {
        int64_t protect = std::numeric_limits<int64_t>::max();
        hrp::rx::TargetSlotPlan plan;
        if (lock_.next_plan(end, plan))
            protect = std::min(protect, plan.window_start);
        if (have_pending_plan_)
            protect = std::min(protect, pending_plan_.window_start);
        if (protect == std::numeric_limits<int64_t>::max())
            return 0;
        const int64_t safe_start = protect - static_cast<int64_t>(block);
        return safe_start > end ? safe_start - end : 0;
    }

    void flush_pending_on_gap()
    {
        if (pending_seed_ >= 0) {
            sink_.result(pending_id_, pending_seed_, "INVALID_GAP", nullptr, 0,
                         false, nullptr,
                         "path=acquire guard=" + std::to_string(pending_guard_));
            ++stats_.cand_invalid_gap;
        }
        pending_seed_ = -1;
        for (const auto& ps : pending_) {
            sink_.result(ps.id, ps.seed, "INVALID_GAP", nullptr, 0, false,
                         nullptr, format_request_tag(ps));
            ++stats_.cand_invalid_gap;
        }
        pending_.clear();
        have_pending_plan_ = false;
    }

    void handle_autocorr_seed(int64_t seed, double metric, int64_t valid_begin,
                              size_t cur_pre_guard)
    {
        ++stats_.acq_seeds;
        const std::string acq_tag =
            "path=acquire guard=" + std::to_string(cur_pre_guard);
        if (lock_.scheduled()) {
            if (!cfg_.acquisition.interference_enabled) {
                ++stats_.unknown;
                ++stats_.autocorr_ignored;
                return;
            }
            ++id_;
            if (seed - int64_t(cur_pre_guard) < valid_begin) {
                sink_.result(id_, seed, "INCOMPLETE_WINDOW", nullptr, 0, false,
                             nullptr, acq_tag);
                ++stats_.cand_incomplete;
                return;
            }
            PendingSubmit ps;
            ps.id = id_;
            ps.seed = seed;
            ps.window_start = seed - int64_t(cur_pre_guard);
            ps.count = cfg_.acquire_window_samples;
            ps.predicted_rel_work =
                std::llround(cur_pre_guard * 65.0 / 48);
            ps.guard = cur_pre_guard;
            ps.generation = lock_.generation();
            ps.metric = metric;
            ps.is_candidate = true;
            if (pending_.size() >= 8) {
                sink_.result(ps.id, ps.seed, "DROPPED_QUEUE", nullptr, 0, false,
                             nullptr, format_request_tag(ps));
                ++stats_.cand_dropped_queue;
            } else {
                pending_.push_back(ps);
                ++stats_.unknown;
            }
            return;
        }

        if (cfg_.clamp_seed_window_to_valid_begin) {
            if (pending_seed_ >= 0)
                return;
            const int64_t ws =
                std::max<int64_t>(valid_begin, seed - int64_t(cur_pre_guard));
            ++id_;
            pending_seed_ = seed;
            pending_id_ = id_;
            pending_window_start_ = ws;
            pending_guard_ = size_t(seed - ws);
            return;
        }

        if (pending_seed_ >= 0) {
            ++id_;
            sink_.result(id_, seed, "OVERLAPPING_CANDIDATE", nullptr, 0, false,
                         nullptr,
                         "path=acquire guard=" + std::to_string(cur_pre_guard));
            ++stats_.cand_overlapping;
        } else if (seed - int64_t(cur_pre_guard) < valid_begin) {
            ++id_;
            sink_.result(id_, seed, "INCOMPLETE_WINDOW", nullptr, 0, false,
                         nullptr, acq_tag);
            ++stats_.cand_incomplete;
        } else {
            ++id_;
            pending_seed_ = seed;
            pending_id_ = id_;
            pending_window_start_ = seed - int64_t(cur_pre_guard);
            pending_guard_ = cur_pre_guard;
        }
    }

    bool submit_ready_acquire_window(
        int64_t end, int64_t valid_begin,
        const std::vector<std::complex<int16_t>>& ring)
    {
        if (pending_seed_ < 0 ||
            end < pending_seed_ - int64_t(pending_guard_) +
                      int64_t(cfg_.acquire_window_samples)) {
            return false;
        }
        const int64_t ws = pending_window_start_;
        PacketRequest req;
        req.id = pending_id_;
        req.seed = pending_seed_;
        req.window_start = ws;
        req.predicted_rel_work = std::llround(
            (static_cast<double>(pending_seed_ - ws) * 65.0 +
             cfg_.predicted_work_group_delay) / 48.0);
        req.guard = pending_guard_;
        req.slot_index = std::numeric_limits<uint64_t>::max();
        req.generation = lock_.generation();
        req.target_slot = false;
        req.feeds_lock = true;
        bool submitted = false;
        if (ws < valid_begin) {
            sink_.result(req.id, req.seed, "HISTORY_OVERRUN", nullptr, 0,
                         false, nullptr, format_request_tag(req));
            ++stats_.cand_overrun;
        } else {
            ++stats_.submit_attempts;
            ++stats_.cand_submit_attempts;
            if (!submit_job(req, cfg_.acquire_window_samples, ring)) {
                sink_.result(req.id, req.seed, "DROPPED_QUEUE", nullptr, 0,
                             false, nullptr, format_request_tag(req));
                ++stats_.dropped_queue;
                ++stats_.cand_dropped_queue;
            } else {
                ++stats_.admitted;
                ++stats_.cand_admitted;
                submitted = true;
            }
        }
        pending_seed_ = -1;
        return submitted;
    }

    void submit_ready_deferred_candidates(
        int64_t end, int64_t valid_begin,
        const std::vector<std::complex<int16_t>>& ring)
    {
        if (pending_.empty())
            return;
        std::deque<PendingSubmit> still;
        for (const auto& ps : pending_) {
            if (ps.window_start < valid_begin) {
                sink_.result(ps.id, ps.seed, "HISTORY_OVERRUN", nullptr, 0,
                             false, nullptr, format_request_tag(ps));
                ++stats_.cand_overrun;
                continue;
            }
            if (ps.window_start + int64_t(ps.count) > end) {
                still.push_back(ps);
                continue;
            }
            if (ps.is_candidate) {
                hrp::rx::InterferenceCandidate c;
                c.start_sample = ps.seed;
                c.metric = ps.metric;
                const auto v = lock_.classify_candidate(c);
                if (v.cls == hrp::rx::CandidateClass::TargetAssociated) {
                    ++stats_.dedup;
                    if (assoc_.size() < 256)
                        assoc_.push_back({v.slot_index, ps.seed, ps.metric});
                    continue;
                }
            }
            ++stats_.submit_attempts;
            ++stats_.cand_submit_attempts;
            if (!submit_job(ps, ps.count, ring)) {
                sink_.result(ps.id, ps.seed, "DROPPED_QUEUE", nullptr, 0, false,
                             nullptr, format_request_tag(ps));
                ++stats_.dropped_queue;
                ++stats_.cand_dropped_queue;
            } else {
                ++stats_.admitted;
                ++stats_.cand_admitted;
            }
        }
        pending_.swap(still);
    }

    // ---- target paths -----------------------------------------------------
    void submit_continuous_target_windows(
        int64_t end, int64_t valid_begin,
        const std::vector<std::complex<int16_t>>& ring)
    {
        if (cfg_.explicit_slot_cursor) {
            submit_explicit_target_windows(end, valid_begin, ring);
            return;
        }
        if (have_pending_plan_ &&
            pending_plan_.generation != lock_.generation()) {
            have_pending_plan_ = false;
        }
        if (!have_pending_plan_) {
            have_pending_plan_ = lock_.next_plan(end, pending_plan_);
            if (have_pending_plan_)
                pending_slot_ = pending_plan_.slot_index;
        }
        while (have_pending_plan_) {
            hrp::rx::TargetSlotPlan plan = lock_.plan_for_slot(pending_slot_);
            if (plan.window_end > end)
                break;
            have_pending_plan_ = false;
            const size_t count = size_t(plan.window_end - plan.window_start);
            PacketRequest req;
            req.id = ++id_;
            req.seed = plan.predicted_origin;
            req.window_start = plan.window_start;
            req.predicted_rel_work = std::llround(
                (static_cast<double>(plan.predicted_origin - plan.window_start) *
                     65.0 +
                 cfg_.predicted_work_group_delay) / 48.0);
            req.guard = plan.pre_guard;
            req.slot_index = plan.slot_index;
            req.generation = plan.generation;
            req.target_slot = true;
            req.feeds_lock = true;
            if (plan.window_start < valid_begin) {
                sink_.result(req.id, req.seed, "HISTORY_OVERRUN", nullptr, 0,
                             false, nullptr, format_request_tag(req));
                lock_.abandon_slot(plan.slot_index);
                ++stats_.target_expired;
            } else {
                ++stats_.submit_attempts;
                if (!submit_job(req, count, ring)) {
                    sink_.result(req.id, req.seed, "DROPPED_QUEUE", nullptr, 0,
                                 false, nullptr, format_request_tag(req));
                    lock_.note_slot_outcome(
                        plan.slot_index, hrp::rx::TargetSlotOutcome::DroppedQueue);
                    ++stats_.target_dropped;
                    ++stats_.dropped_queue;
                } else {
                    lock_.commit_plan(plan);
                    ++stats_.target_slots;
                    ++stats_.admitted;
                }
            }
            have_pending_plan_ = lock_.next_plan(end, pending_plan_);
            if (have_pending_plan_)
                pending_slot_ = pending_plan_.slot_index;
        }
    }

    void submit_explicit_target_windows(
        int64_t end, int64_t valid_begin,
        const std::vector<std::complex<int16_t>>& ring)
    {
        while (lock_.scheduled() &&
               (cfg_.max_windows == 0 ||
                stats_.windows_submitted < cfg_.max_windows)) {
            hrp::rx::TargetSlotPlan plan = lock_.plan_for_slot(min_next_slot_);
            if (plan.window_end > end)
                break;
            if (plan.window_start < valid_begin) {
                lock_.abandon_slot(plan.slot_index);
                ++stats_.target_expired;
                min_next_slot_ = plan.slot_index + 1;
                continue;
            }
            const size_t count = size_t(plan.window_end - plan.window_start);
            PacketRequest req;
            req.seed = plan.predicted_origin;
            req.window_start = plan.window_start;
            req.predicted_rel_work = std::llround(
                (static_cast<double>(plan.predicted_origin - plan.window_start) *
                     65.0 +
                 cfg_.predicted_work_group_delay) / 48.0);
            req.guard = plan.pre_guard;
            req.slot_index = plan.slot_index;
            req.generation = plan.generation;
            req.target_slot = true;
            req.feeds_lock = true;
            if (submit_job(req, count, ring)) {
                lock_.commit_plan(plan);
                ++stats_.target_slots;
                min_next_slot_ = plan.slot_index + 1;
                if (cfg_.sync_lock_on_unpaced_replay && !lock_.locked() &&
                    wait_drain_)
                    wait_drain_();
            } else {
                lock_.note_slot_outcome(plan.slot_index,
                                        hrp::rx::TargetSlotOutcome::DroppedQueue);
                ++stats_.target_dropped;
                ++stats_.dropped_queue;
                min_next_slot_ = plan.slot_index + 1;
                if (cfg_.break_on_target_drop)
                    break;
            }
        }
    }

    void submit_timed_windows(
        int64_t end, int64_t valid_begin,
        const std::vector<std::complex<int16_t>>& ring)
    {
        while (!timed_pending_.empty()) {
            const TimedPending tp = timed_pending_.front();
            if (tp.window_start + int64_t(tp.count) > end)
                break;
            timed_pending_.pop_front();
            if (tp.window_start < valid_begin) {
                sink_.result(tp.id, tp.seed, "HISTORY_OVERRUN", nullptr, 0,
                             false, nullptr, format_request_tag(tp));
                if (tp.target_slot)
                    lock_.abandon_slot(tp.slot_index);
                continue;
            }
            ++stats_.submit_attempts;
            if (!submit_job(tp, tp.count, ring)) {
                sink_.result(tp.id, tp.seed, "DROPPED_QUEUE", nullptr, 0, false,
                             nullptr, format_request_tag(tp));
                ++stats_.dropped_queue;
                if (tp.target_slot) {
                    lock_.note_slot_outcome(
                        tp.slot_index, hrp::rx::TargetSlotOutcome::DroppedQueue);
                    ++stats_.target_dropped;
                }
            } else {
                ++stats_.admitted;
            }
        }
    }

    void resolve_deferred_associations()
    {
        if (assoc_.empty())
            return;
        std::vector<AssocPending> still;
        for (const auto& a : assoc_) {
            if (!lock_.slot_terminal(a.slot)) {
                still.push_back(a);
                continue;
            }
            if (lock_.slot_succeeded(a.slot)) {
                ++stats_.dedup_confirmed;
            } else {
                ++stats_.dedup_ambiguous;
                std::ostringstream s;
                s << std::fixed << std::setprecision(3)
                  << "INTERFERENCE_AMBIGUOUS slot=" << a.slot
                  << " start=" << a.start << " metric=" << a.metric
                  << " reason=target_slot_failed";
                sink_.info(s.str());
            }
        }
        assoc_.swap(still);
    }

    void flush_pending_at_eof()
    {
        if (pending_seed_ >= 0) {
            sink_.result(pending_id_, pending_seed_, "INCOMPLETE_WINDOW",
                         nullptr, 0, false, nullptr,
                         "path=acquire guard=" +
                             std::to_string(pending_guard_));
            pending_seed_ = -1;
        }
        for (const auto& ps : pending_)
            sink_.result(ps.id, ps.seed, "INCOMPLETE_WINDOW", nullptr, 0, false,
                         nullptr, format_request_tag(ps));
        pending_.clear();
        for (const auto& tp : timed_pending_) {
            sink_.result(tp.id, tp.seed, "INCOMPLETE_WINDOW", nullptr, 0, false,
                         nullptr, format_request_tag(tp));
            if (tp.target_slot)
                lock_.abandon_slot(tp.slot_index);
        }
        timed_pending_.clear();
    }

    // Submit a trailing partial window at EOF when it still covers the whole
    // preamble.  Used by the bistatic radar replay path.
    void eof_flush_partial(int64_t end, int64_t valid_begin,
                           const std::vector<std::complex<int16_t>>& ring)
    {
        const int64_t min_preamble = cfg_.min_preamble_native;

        if (pending_seed_ >= 0 && pending_window_start_ >= valid_begin &&
            end - pending_window_start_ >=
                int64_t(pending_guard_) + min_preamble) {
            const size_t avail = size_t(std::min<int64_t>(
                cfg_.acquire_window_samples, end - pending_window_start_));
            PacketRequest req;
            req.id = pending_id_;
            req.seed = pending_seed_;
            req.window_start = pending_window_start_;
            req.predicted_rel_work = std::llround(
                (static_cast<double>(pending_seed_ - pending_window_start_) *
                     65.0 +
                 cfg_.predicted_work_group_delay) / 48.0);
            req.guard = pending_guard_;
            req.slot_index = std::numeric_limits<uint64_t>::max();
            req.generation = lock_.generation();
            req.target_slot = false;
            req.feeds_lock = true;
            ++stats_.submit_attempts;
            if (submit_job(req, avail, ring)) {
                ++stats_.admitted;
                ++stats_.cand_admitted;
            }
            pending_seed_ = -1;
            if (wait_drain_)
                wait_drain_();
        }

        if (lock_.scheduled() &&
            (cfg_.max_windows == 0 ||
             stats_.windows_submitted < cfg_.max_windows)) {
            hrp::rx::TargetSlotPlan plan = lock_.plan_for_slot(min_next_slot_);
            if (plan.window_start >= valid_begin &&
                end - plan.window_start >=
                    int64_t(plan.pre_guard) + min_preamble) {
                const size_t avail = size_t(std::min<int64_t>(
                    plan.window_end - plan.window_start,
                    end - plan.window_start));
                PacketRequest req;
                req.seed = plan.predicted_origin;
                req.window_start = plan.window_start;
                req.predicted_rel_work = std::llround(
                    (static_cast<double>(plan.predicted_origin -
                                         plan.window_start) *
                         65.0 +
                     cfg_.predicted_work_group_delay) / 48.0);
                req.guard = plan.pre_guard;
                req.slot_index = plan.slot_index;
                req.generation = plan.generation;
                req.target_slot = true;
                req.feeds_lock = true;
                if (submit_job(req, avail, ring)) {
                    lock_.commit_plan(plan);
                    ++stats_.target_slots;
                    ++min_next_slot_;
                }
            }
        }
    }

    // ---- lock-step helpers (bistatic unpaced replay) ----------------------
    void sync_cursor_after_drain()
    {
        if (lock_.generation() != tracked_gen_) {
            tracked_gen_ = lock_.generation();
            min_next_slot_ = (lock_.state() == hrp::rx::LockState::Verify) ? 1 : 0;
        } else if (lock_.state() == hrp::rx::LockState::Verify &&
                   min_next_slot_ == 0) {
            min_next_slot_ = 1;
        }
    }

    void reset_cursor()
    {
        tracked_gen_ = lock_.generation();
        min_next_slot_ = 0;
    }

    uint64_t min_next_slot() { return min_next_slot_; }
    void advance_min_next_slot() { ++min_next_slot_; }

    // ---- timed queue support ---------------------------------------------
    std::deque<TimedPending>& timed_pending() { return timed_pending_; }

    uint64_t next_report_id() { return ++id_; }

    bool submit_job(const PacketRequest& req, size_t count,
                    const std::vector<std::complex<int16_t>>& ring)
    {
        if (cfg_.max_windows > 0 &&
            stats_.windows_submitted >= cfg_.max_windows)
            return false;
        PacketRequest job = req;
        if (cfg_.assign_job_id_on_admit)
            job.id = next_job_id_ + 1;
        bool ok = false;
        if (cfg_.sync_lock_on_unpaced_replay) {
            while (!stop_() &&
                   !(ok = workers_.submit(job, count, ring))) {
                workers_.wait_for_free_slot(std::chrono::milliseconds(5));
            }
            if (!ok)
                return false;
        } else {
            ok = workers_.submit(job, count, ring);
        }
        if (ok) {
            if (cfg_.assign_job_id_on_admit)
                ++next_job_id_;
            ++stats_.windows_submitted;
        }
        return ok;
    }

    const ContinuousRxConfig& cfg_;
    ContinuousRxEventSink& sink_;
    ContinuousRxStats& stats_;
    hrp::rx::PeriodicLockTracker& lock_;
    Workers& workers_;
    std::function<bool()> stop_;
    std::function<void()> wait_drain_;

    uint64_t id_ = 0;
    uint64_t next_job_id_ = 0;
    uint64_t min_next_slot_ = 0;
    uint64_t tracked_gen_ = 0;

    int64_t pending_seed_ = -1;
    uint64_t pending_id_ = 0;
    int64_t pending_window_start_ = 0;
    size_t pending_guard_ = 0;
    std::deque<PendingSubmit> pending_;
    hrp::rx::TargetSlotPlan pending_plan_{};
    bool have_pending_plan_ = false;
    uint64_t pending_slot_ = 0;
    std::vector<AssocPending> assoc_;
    std::deque<TimedPending> timed_pending_;
};

} // namespace

ContinuousRxEngine::ContinuousRxEngine(ContinuousRxConfig cfg)
    : cfg_(std::move(cfg))
{
}

void ContinuousRxEngine::request_stop()
{
    stop_requested_.store(true, std::memory_order_release);
}

bool ContinuousRxEngine::stop_requested() const
{
    return stop_requested_.load(std::memory_order_acquire) ||
           cfg_.stop_token.stop_requested();
}

namespace {

bool interrupted(const ContinuousRxConfig& cfg,
                 const std::atomic<bool>& stop)
{
    if (stop.load(std::memory_order_acquire))
        return true;
    if (cfg.interrupted && *cfg.interrupted)
        return true;
    return cfg.stop_token.stop_requested();
}

} // namespace

bool ContinuousRxEngine::run(ContinuousRxEventSink& sink,
                             std::unique_ptr<radio::IRxStreamSource> custom_source)
{
    stats_ = ContinuousRxStats{};
    error_.clear();
    failed_ = false;

    const double fs = cfg_.native_rate_hz;
    const size_t block = cfg_.block_samples;
    const size_t window = cfg_.window_capacity;
    const size_t history_size = cfg_.history_size;
    const size_t pre_guard = cfg_.pre_guard;
    const size_t post_guard = cfg_.post_guard;

    if (cfg_.history_size == 0 || (history_size & (history_size - 1)) != 0)
        throw std::runtime_error("ContinuousRxEngine history_size must be a power of two");
    if (cfg_.window_capacity == 0 || cfg_.block_samples == 0)
        throw std::runtime_error("ContinuousRxEngine window/block must be non-zero");

    // ---- source ----------------------------------------------------------
    std::unique_ptr<radio::IRxStreamSource> inner;
    TimedReplaySc16Source* timed = nullptr;
    if (custom_source) {
        inner = std::move(custom_source);
    } else if (!cfg_.replay_file.empty()) {
        if (cfg_.timed_mode) {
            cfg_.timed_plan.sample_rate = fs;
            auto ts = std::make_unique<TimedReplaySc16Source>(
                cfg_.replay_file, fs, cfg_.timed_plan);
            timed = ts.get();
            inner = std::move(ts);
        } else {
            inner = std::make_unique<runtime::rx::ReplayRxStreamSource>(
                cfg_.replay_file, fs, cfg_.paced_replay);
        }
    } else {
        auto uhd = cfg_.uhd;
        uhd.native_rate = fs;
        inner = std::make_unique<radio::UhdRxStreamSource>(uhd);
    }

    // ---- fixed-tone cancellation -----------------------------------------
    std::unique_ptr<radio::IRxStreamSource> source_owner;
    runtime::rx::FixedToneCancelSc16Source* decorator = nullptr;
    radio::IRxStreamSource* src = nullptr;
    if (!cfg_.tone_enable) {
        source_owner = std::move(inner);
        src = source_owner.get();
    } else {
        openuwb::dsp::FixedToneCancelConfig tone;
        tone.enable = true;
        tone.sample_rate = fs;
        tone.tone_frequency_hz = cfg_.tone_frequency_hz;
        tone.period_s = cfg_.tone_period_s;
        tone.training_s = cfg_.tone_training_s;
        auto dec = std::make_unique<runtime::rx::FixedToneCancelSc16Source>(
            std::move(inner), tone, block, cfg_.tone_raw_blocks);
        decorator = dec.get();
        source_owner = std::move(dec);
        src = decorator;
    }

    const bool tone_window = cfg_.tone_window_policy;
    const auto source_stats = [&]() -> runtime::rx::FixedToneCancelStats {
        if (decorator)
            return decorator->stats();
        runtime::rx::FixedToneCancelStats z{};
        z.source_samples = uint64_t(timed ? timed->delivered_samples() : 0);
        return z;
    };
    const auto emit_tone_messages = [&]() {
        if (cfg_.timed_mode)
            sink.info("TONE_CANCEL disabled reason=timed_burst_training_unscheduled");
        else if (!cfg_.tone_enable)
            sink.info("TONE_CANCEL disabled reason=operator_off");
    };

    // ---- frontend --------------------------------------------------------
    std::vector<std::complex<int16_t>> ring(history_size);
    std::vector<std::complex<int16_t>> incoming(block);
    hrp::rx::DelayAutocorrAcquirer acq;
    acq.configure(cfg_.acquisition.span, cfg_.acquisition.step,
                  cfg_.acquisition.persist, cfg_.acquisition.low,
                  cfg_.acquisition.peak);
    std::unique_ptr<hrp::rx::FoldedPreambleAcquirer> xcorr_acq;
    if (cfg_.acquisition.xcorr) {
        xcorr_acq = std::make_unique<hrp::rx::FoldedPreambleAcquirer>();
        xcorr_acq->configure(cfg_.acquisition.xcorr_config);
    }
    ScanGate autocorr_gate;
    autocorr_gate.enabled = cfg_.acquisition.scan_suspend_when_locked;
    const int64_t autocorr_lookback =
        (cfg_.acquisition.resume_lookback == -1)
            ? (xcorr_acq ? xcorr_acq->required_window_samples()
                         : int64_t(cfg_.acquisition.span)) +
                  int64_t(window)
            : int64_t(cfg_.acquisition.resume_lookback);

    // ---- lock ------------------------------------------------------------
    hrp::rx::PeriodicLockTracker lock(cfg_.lock_config);
    LockFeedbackQueue feedback_queue(cfg_.lock_config.feedback_queue_capacity);
    hrp::rx::LockState last_state = lock.state();

    Workers workers(cfg_, sink, cfg_.sync_template, feedback_queue);
    WindowSubmissionTracker submissions(cfg_, sink, stats_, lock, workers,
                                        [this] {
                                            return interrupted(cfg_, stop_requested_);
                                        });

    size_t cur_pre_guard = lock.pre_guard();
    const auto sync_pre_guard = [&]() {
        const size_t want =
            (lock.state() == hrp::rx::LockState::Locked) ? cfg_.locked_pre_guard
                                                         : pre_guard;
        if (want == cur_pre_guard)
            return;
        if (!lock.set_pre_guard(want))
            throw std::runtime_error(
                "runtime pre_guard update to " + std::to_string(want) +
                " rejected: pre_guard+capture+post_guard exceeds the job buffer "
                "(" + std::to_string(window) + ")");
        cur_pre_guard = want;
        std::ostringstream s;
        s << "PRE_GUARD state=" << hrp::rx::lock_state_name(lock.state())
          << " pre_guard=" << want
          << " window_capacity="
          << (want + cfg_.lock_config.geometry.capture + post_guard);
        sink.info(s.str());
    };

    const auto emit_lock = [&](const char* why) {
        const auto st = lock.stats();
        std::ostringstream s;
        s << std::fixed << std::setprecision(3) << "LOCK state="
          << hrp::rx::lock_state_name(lock.state())
          << " why=" << why << " gen=" << lock.generation()
          << " epoch=" << lock.epoch()
          << " period_samples=" << lock.period_samples()
          << " period_ppm=" << st.period_ppm
          << " t0=" << lock.t0_exact()
          << " last_valid=" << st.last_valid_origin
          << " lock_slots=" << st.lock_slots
          << " holdover_len=" << st.holdover_length;
        sink.info(s.str());
        last_state = lock.state();
    };

    const auto wait_drain_for_lock_step = [&]() {
        if (!cfg_.sync_lock_on_unpaced_replay)
            return;
        while (workers.backlog() > 0 && !interrupted(cfg_, stop_requested_))
            workers.wait_drained_or_timeout(std::chrono::milliseconds(5));
        feedback_queue.drain(lock);
        submissions.sync_cursor_after_drain();
        sync_pre_guard();
    };
    submissions.set_wait_drain(wait_drain_for_lock_step);

    // ---- open & start ----------------------------------------------------
    emit_tone_messages();
    workers.start();
    try {
        if (!src->open())
            throw std::runtime_error(
                "cannot open UHD/replay or tone configuration");
        if (std::abs(src->actual_rx_rate() - fs) > .5)
            throw std::runtime_error("unexpected RX rate");
        if (!src->start_stream())
            throw std::runtime_error("cannot start RX stream");
    } catch (...) {
        workers.stop();
        src->close();
        throw;
    }
    sink.info("STREAM_STARTED native_rate=737280000 tone_hz=-232960000 "
              "period_ms=20 training_ms=0.5");

    const auto started = steady_clock::now();
    auto snapshot_time = started;
    int64_t end = 0, valid_begin = 0;
    bool failed = false;
    int64_t timed_cursor = std::llround(cfg_.timed_t0_s * fs);
    const int64_t nominal_period_samples =
        std::llround(cfg_.lock_config.nominal_period_s * fs);

    // Queue a bounded lookahead of device-timed windows.
    const auto queue_timed_windows = [&]() {
        if (!timed)
            return;
        while (timed->plan_stats().requested <
                   timed->plan_stats().issued + cfg_.timed_plan.max_lookahead &&
               timed_cursor < end + int64_t(4 * nominal_period_samples)) {
            hrp::rx::TargetSlotPlan plan;
            if (lock.next_plan(timed_cursor, plan)) {
                const size_t count = size_t(plan.window_end - plan.window_start);
                if (timed->queue_window(plan.window_start, count,
                                        plan.generation)) {
                    WindowSubmissionTracker::TimedPending tp;
                    tp.id = submissions.next_report_id();
                    tp.seed = plan.predicted_origin;
                    tp.window_start = plan.window_start;
                    tp.predicted_rel_work = std::llround(
                        (static_cast<double>(plan.predicted_origin -
                                             plan.window_start) *
                             65.0 +
                         cfg_.predicted_work_group_delay) / 48.0);
                    tp.guard = plan.pre_guard;
                    tp.slot_index = plan.slot_index;
                    tp.generation = plan.generation;
                    tp.target_slot = true;
                    tp.feeds_lock = true;
                    tp.count = count;
                    submissions.timed_pending().push_back(tp);
                    lock.commit_plan(plan);
                    ++stats_.target_slots;
                } else {
                    lock.note_slot_outcome(
                        plan.slot_index, hrp::rx::TargetSlotOutcome::DroppedQueue);
                    ++stats_.target_dropped;
                }
                timed_cursor = plan.window_end;
            } else {
                const int64_t ws = timed_cursor - int64_t(cur_pre_guard);
                const int64_t win_start = ws < 0 ? 0 : ws;
                if (timed->queue_window(win_start, window, lock.generation())) {
                    WindowSubmissionTracker::TimedPending tp;
                    tp.id = submissions.next_report_id();
                    tp.seed = ws < 0 ? int64_t(cur_pre_guard) : timed_cursor;
                    tp.window_start = win_start;
                    tp.predicted_rel_work = std::llround(
                        (static_cast<double>(tp.seed - tp.window_start) * 65.0 +
                         cfg_.predicted_work_group_delay) / 48.0);
                    tp.guard = cur_pre_guard;
                    tp.slot_index = std::numeric_limits<uint64_t>::max();
                    tp.generation = lock.generation();
                    tp.target_slot = false;
                    tp.feeds_lock = true;
                    tp.count = window;
                    submissions.timed_pending().push_back(tp);
                }
                timed_cursor += nominal_period_samples;
            }
        }
    };
    queue_timed_windows();

    while (!interrupted(cfg_, stop_requested_) &&
           (cfg_.duration_s <= 0.0 ||
            std::chrono::duration<double>(steady_clock::now() - started).count() <
                cfg_.duration_s) &&
           (cfg_.max_windows == 0 || stats_.windows_submitted < cfg_.max_windows)) {
        radio::StreamReadMeta meta;
        const size_t at0 = size_t(end) & (history_size - 1);
        const bool direct = (at0 + block <= history_size);
        std::complex<int16_t>* dst = direct ? ring.data() + at0 : incoming.data();

        bool tone_skipped = false;
        size_t n = 0;
        if (tone_window && decorator && !cfg_.timed_mode &&
            lock.state() == hrp::rx::LockState::Locked &&
            autocorr_gate.suspended && !submissions.has_pending_acquire()) {
            const int64_t budget =
                submissions.tone_skip_budget(end, block);
            if (budget > 0) {
                n = decorator->skip_samples(
                    std::min<size_t>(block, static_cast<size_t>(budget)), meta);
                tone_skipped = (n > 0);
                if (n == 0 && meta.is_gap) {
                    n = src->read_samples(dst, block, meta);
                    tone_skipped = false;
                }
            } else {
                n = src->read_samples(dst, block, meta);
            }
        } else {
            n = src->read_samples(dst, block, meta);
        }

        if (meta.is_gap || (n && meta.start_sample_abs != end)) {
            const bool planned = cfg_.timed_mode;
            if (!planned)
                ++stats_.gaps;
            sink.info(std::string(planned ? "RX_PLANNED_GAP" : "RX_GAP") +
                      " sample=" + std::to_string(meta.start_sample_abs) +
                      " error_code=" + std::to_string(meta.error_code) +
                      " gap_samples=" + std::to_string(meta.gap_samples));
            submissions.flush_pending_on_gap();
            end = meta.start_sample_abs;
            valid_begin = end;
            acq.reset(end);
            if (xcorr_acq)
                xcorr_acq->reset(end);
            if (n && direct && !tone_skipped) {
                const size_t at = size_t(end) & (history_size - 1);
                if (at + n <= history_size) {
                    std::memmove(ring.data() + at, ring.data() + at0,
                                 n * sizeof(std::complex<int16_t>));
                    dst = ring.data() + at;
                } else {
                    std::copy_n(ring.data() + at0, n, incoming.data());
                    dst = incoming.data();
                }
            }
            if (!cfg_.timed_mode)
                lock.note_time_discontinuity();
            submissions.reset_cursor();
        }

        if (n) {
            const auto frontend_start = steady_clock::now();
            const size_t at = size_t(end) & (history_size - 1);
            if (!tone_skipped && dst != ring.data() + at) {
                const size_t first = std::min(n, history_size - at);
                std::copy_n(incoming.data(), first, ring.data() + at);
                std::copy_n(incoming.data() + first, n - first, ring.data());
            }
            end += n;
            valid_begin = tone_skipped
                              ? end
                              : std::max(valid_begin,
                                         end - int64_t(history_size));
            const auto copy_done = steady_clock::now();
            if (!cfg_.timed_mode) {
                const auto gate_action = autocorr_gate.update(
                    lock.scheduled(), end, valid_begin, autocorr_lookback, n);
                if (gate_action.reset) {
                    acq.reset(gate_action.reset_at);
                    if (xcorr_acq)
                        xcorr_acq->reset(gate_action.reset_at);
                }
                if (gate_action.scan) {
                    if (xcorr_acq) {
                        while (xcorr_acq->probe() +
                                   xcorr_acq->required_window_samples() <=
                               end) {
                            double metric = 0.0;
                            const auto seed =
                                xcorr_acq->scan(ring, valid_begin, &metric);
                            if (seed < 0)
                                continue;
                            submissions.handle_autocorr_seed(
                                seed, metric, valid_begin, cur_pre_guard);
                        }
                    } else {
                        while (acq.probe + acq.step - 1 +
                                   hrp::rx::DelayAutocorrAcquirer::lag <
                               end) {
                            double metric = 0.0;
                            const auto seed = acq.scan(ring, &metric);
                            if (seed < 0)
                                continue;
                            submissions.handle_autocorr_seed(
                                seed, metric, valid_begin, cur_pre_guard);
                        }
                    }
                }
                if (submissions.submit_ready_acquire_window(
                        end, valid_begin, ring) &&
                    cfg_.sync_lock_on_unpaced_replay && !lock.locked()) {
                    wait_drain_for_lock_step();
                }
            }
            stats_.frontend_us +=
                timing::elapsed_us_f(frontend_start, steady_clock::now());
            stats_.frontend_copy_us +=
                timing::elapsed_us_f(frontend_start, copy_done);
            stats_.frontend_scan_us +=
                timing::elapsed_us_f(copy_done, steady_clock::now());
            stats_.frontend_samples += n;
        }

        submissions.submit_ready_deferred_candidates(end, valid_begin, ring);

        if (!cfg_.timed_mode) {
            if (cfg_.sync_lock_on_unpaced_replay) {
                feedback_queue.drain(lock);
                submissions.sync_cursor_after_drain();
            }
            sync_pre_guard();
            submissions.submit_continuous_target_windows(end, valid_begin, ring);
        }

        if (cfg_.timed_mode && timed) {
            submissions.submit_timed_windows(end, valid_begin, ring);
            queue_timed_windows();
        }

        feedback_queue.drain(lock);
        submissions.resolve_deferred_associations();
        if (lock.state() != last_state) {
            emit_lock(lock.state() == hrp::rx::LockState::Locked ? "converged"
                      : lock.state() == hrp::rx::LockState::Holdover
                          ? "target_miss"
                      : lock.state() == hrp::rx::LockState::Reacquire
                          ? "grid_invalid"
                          : "seeded");
            sync_pre_guard();
        }
        if (steady_clock::now() - snapshot_time >
            std::chrono::milliseconds(100)) {
            sink.snapshot(source_stats(), stats_.gaps, workers.backlog());
            snapshot_time = steady_clock::now();
        }
        std::string src_error;
        if (src->fatal_error(&src_error)) {
            sink.info("SOURCE_ERROR " + src_error);
            error_ = src_error;
            failed = true;
            break;
        }
        const std::string worker_error = workers.failure();
        if (!worker_error.empty()) {
            sink.info("WORKER_ERROR " + worker_error);
            error_ = worker_error;
            failed = true;
            break;
        }
        if (meta.is_eof || (!n && src->is_eof()))
            break;
    }

    src->close();
    sink.snapshot(source_stats(), stats_.gaps, workers.backlog());

    // EOF partial-window flush (bistatic radar replay).
    if (cfg_.eof_flush_partial && !failed &&
        !interrupted(cfg_, stop_requested_) &&
        (cfg_.max_windows == 0 || stats_.windows_submitted < cfg_.max_windows))
        submissions.eof_flush_partial(end, valid_begin, ring);

    submissions.flush_pending_at_eof();
    workers.stop();
    feedback_queue.drain(lock);
    sink.snapshot(source_stats(), stats_.gaps, workers.backlog());

    const auto st = source_stats();
    std::ostringstream costs;
    costs << std::fixed << std::setprecision(3)
          << "COST_TOTAL frontend_us=" << stats_.frontend_us
          << " frontend_copy_us=" << stats_.frontend_copy_us
          << " frontend_scan_us=" << stats_.frontend_scan_us
          << " acq_seeds=" << stats_.acq_seeds
          << " frontend_samples=" << stats_.frontend_samples
          << " estimate_us=" << st.estimate_us
          << " cancel_us=" << st.cancel_us
          << " cancelled_samples=" << st.cancelled_samples
          << " bypassed_samples=" << st.bypassed_samples
          << " model_updates=" << st.model_updates
          << " model_rejects=" << st.model_rejects
          << " training_windows=" << st.training_windows
          << " reader_us=" << st.reader_us;
    if (tone_window) {
        costs << " tone_skipped_samples=" << st.skipped_samples
              << " tone_skip_us=" << st.skip_us;
    }
    if (xcorr_acq) {
        const auto& xs = xcorr_acq->stats();
        costs << " xcorr_windows=" << xs.windows_scanned
              << " xcorr_stage2=" << xs.stage2_promoted
              << " xcorr_seeds=" << xs.seeds_emitted;
        stats_.xcorr_windows = xs.windows_scanned;
        stats_.xcorr_stage2 = xs.stage2_promoted;
        stats_.xcorr_seeds = xs.seeds_emitted;
    }
    sink.info(costs.str());

    const auto ls = lock.stats();
    {
        std::ostringstream s;
        s << "LOCK_STATS final_state="
          << hrp::rx::lock_state_name(lock.state())
          << " expected_slots=" << ls.expected_slots
          << " submitted=" << ls.submitted
          << " dropped_queue=" << ls.dropped_queue
          << " expired=" << ls.expired
          << " not_detected=" << ls.not_detected
          << " decode_failed=" << ls.decode_failed
          << " fcs_ok=" << ls.fcs_ok
          << " fcs_failed=" << ls.fcs_failed
          << " observations=" << ls.observations
          << " stale=" << ls.stale_observations
          << " duplicate=" << ls.duplicate_observations
          << " identity_rejects=" << ls.identity_rejects
          << " out_of_grid=" << ls.out_of_grid
          << " queue_full=" << ls.queue_full
          << " residual_outliers=" << ls.residual_outliers
          << " lock_entries=" << ls.lock_entries
          << " holdover_entries=" << ls.holdover_entries
          << " reacquire_entries=" << ls.reacquire_entries
          << " discontinuities=" << ls.discontinuity_events
          << " candidates=" << ls.candidates
          << " cand_target=" << ls.candidates_target
          << " cand_interference=" << ls.candidates_interference
          << " cand_unknown=" << ls.candidates_unknown
          << " period_updates=" << ls.period_updates
          << " pre_guard_updates=" << ls.pre_guard_updates
          << " lock_slots=" << ls.lock_slots
          << " period_samples=" << ls.period_samples
          << " period_ppm=" << ls.period_ppm
          << " scheduler_target_slots=" << stats_.target_slots
          << " scheduler_target_dropped=" << stats_.target_dropped
          << " scheduler_target_expired=" << stats_.target_expired
          << " autocorr_dedup=" << stats_.dedup
          << " autocorr_dedup_confirmed=" << stats_.dedup_confirmed
          << " autocorr_dedup_ambiguous=" << stats_.dedup_ambiguous
          << " autocorr_unknown=" << stats_.unknown
          << " interference_events="
          << workers.interference_events_.load()
          << " cand_submit_attempts=" << stats_.cand_submit_attempts
          << " cand_admitted=" << stats_.cand_admitted
          << " cand_dropped_queue=" << stats_.cand_dropped_queue
          << " cand_incomplete=" << stats_.cand_incomplete
          << " cand_overrun=" << stats_.cand_overrun
          << " cand_overlapping=" << stats_.cand_overlapping
          << " cand_invalid_gap=" << stats_.cand_invalid_gap
          << " autocorr_ignored=" << stats_.autocorr_ignored
          << " autocorr_suspend_events=" << autocorr_gate.suspend_events
          << " autocorr_resume_events=" << autocorr_gate.resume_events
          << " autocorr_suspended_samples=" << autocorr_gate.suspended_samples
          << " autocorr_resume_backlog_samples="
          << autocorr_gate.resume_backlog_samples;
        sink.info(s.str());
    }

    if (timed) {
        const auto& ts = timed->plan_stats();
        std::ostringstream s;
        s << "TIMED_PLAN requested=" << ts.requested
          << " issued=" << ts.issued
          << " completed=" << ts.completed
          << " partial=" << ts.partial
          << " timeouts=" << ts.timeouts
          << " late_commands=" << ts.late_commands
          << " overflows=" << ts.overflows
          << " device_time_jumps=" << ts.device_time_jumps
          << " planned_gaps=" << ts.planned_gaps
          << " planned_gap_samples=" << ts.planned_gap_samples
          << " unexpected_gaps=" << ts.unexpected_gaps
          << " unexpected_gap_samples=" << ts.unexpected_gap_samples
          << " cancelled=" << ts.cancelled
          << " request_queue_full=" << ts.request_queue_full
          << " lookahead_blocked=" << ts.lookahead_blocked
          << " alignment_expanded_samples=" << ts.alignment_expanded_samples;
        sink.info(s.str());
        stats_.timed_stats = ts;
        stats_.timed_valid = true;
    }

    // ---- final stats snapshot -------------------------------------------
    stats_.interference_events = workers.interference_events_.load();
    stats_.target_dedup = workers.target_dedup_.load();
    stats_.windows_completed =
        workers.completed_.load(std::memory_order_relaxed);
    stats_.final_lock_state = lock.state();
    stats_.lock_entries = ls.lock_entries;
    stats_.holdover_entries = ls.holdover_entries;
    stats_.reacquire_entries = ls.reacquire_entries;
    stats_.learned_period_samples = ls.period_samples;
    stats_.learned_period_ppm = ls.period_ppm;
    stats_.expected_slots = ls.expected_slots;
    stats_.lock_submitted = ls.submitted;
    stats_.lock_dropped_queue = ls.dropped_queue;
    stats_.expired = ls.expired;
    stats_.not_detected = ls.not_detected;
    stats_.decode_failed = ls.decode_failed;
    stats_.fcs_ok = ls.fcs_ok;
    stats_.fcs_failed = ls.fcs_failed;
    stats_.observations = ls.observations;
    stats_.stale = ls.stale_observations;
    stats_.duplicate = ls.duplicate_observations;
    stats_.identity_rejects = ls.identity_rejects;
    stats_.out_of_grid = ls.out_of_grid;
    stats_.queue_full = ls.queue_full;
    stats_.residual_outliers = ls.residual_outliers;
    stats_.lock_slots = ls.lock_slots;
    stats_.period_updates = ls.period_updates;
    stats_.pre_guard_updates = ls.pre_guard_updates;
    stats_.discontinuity_events = ls.discontinuity_events;
    stats_.candidates = ls.candidates;
    stats_.candidates_target = ls.candidates_target;
    stats_.candidates_interference = ls.candidates_interference;
    stats_.candidates_unknown = ls.candidates_unknown;
    stats_.autocorr_suspend_events = autocorr_gate.suspend_events;
    stats_.autocorr_resume_events = autocorr_gate.resume_events;
    stats_.autocorr_suspended_samples = autocorr_gate.suspended_samples;
    stats_.autocorr_resume_backlog_samples =
        autocorr_gate.resume_backlog_samples;
    stats_.lock_generation = lock.generation();
    stats_.lock_epoch = lock.epoch();
    stats_.period_samples = lock.period_samples();
    stats_.t0_exact = lock.t0_exact();
    stats_.last_valid_origin = ls.last_valid_origin;
    stats_.lock_holdover_length = ls.holdover_length;
    stats_.source_stats = st;
    stats_.elapsed_s =
        std::chrono::duration<double>(steady_clock::now() - started).count();

    RxSubmissionSummary summary;
    summary.acq_seeds = stats_.acq_seeds;
    summary.submit_attempts = stats_.submit_attempts;
    summary.admitted = stats_.admitted;
    summary.dropped_queue = stats_.dropped_queue;
    sink.finish(summary);

    failed_ = failed;
    if (!failed_ && !workers.failure().empty()) {
        error_ = workers.failure();
        failed_ = true;
    }
    return !failed_;
}

} } // namespace runtime::rx
} // namespace openuwb
